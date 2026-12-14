// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
// — USB-C OTG Controller & Single-Owner ADSP AltMode (0x800c) Dispatcher
// Target OS: iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e)

#include "Tb376fcUsbOtg.h"

#if !defined(TB376FC_OTG_HOST_TEST)
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#ifdef TB376FC_WITH_IOBLOCKSTORAGE_ABI
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOStorageDeviceCharacteristics.h>
#include <IOKit/storage/IOStorageProtocolCharacteristics.h>
#endif
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <pexpert/pexpert.h>
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
#include "OriginalHidDeviceABI.h"
#define TB376FC_OTGHID_BASE IOHIDDevice
#else
#define TB376FC_OTGHID_BASE IOService
#endif
#endif

// ============================================================================
// Exported Telemetry Globals (Zero Global Constructors -> 0 __mod_init_func)
// ============================================================================
extern "C" {
volatile int tb376fc_usb_otg_status                  = TB376FC_OTG_ERR_NOT_READY;
volatile uint32_t tb376fc_usb_otg_cc_role            = TB376FC_OTG_ROLE_NONE;
volatile uint32_t tb376fc_usb_otg_cc_polarity        = TB376FC_OTG_CC_NONE;
volatile uint32_t tb376fc_usb_otg_device_locked      = 1U;
volatile uint32_t tb376fc_usb_otg_host_active        = 0U;
volatile uint32_t tb376fc_usb_otg_blocked_host_swaps = 0U;
volatile uint32_t tb376fc_usb_otg_enum_devices       = 0U;

// Telemetry Globals
volatile uint32_t tb376fc_usbc_vbus_online               = 0U;
volatile uint32_t tb376fc_usb_otg_altmode_pan_en_sent = 0U;
volatile uint32_t tb376fc_usb_otg_altmode_pan_acks   = 0U;
volatile uint32_t tb376fc_usb_otg_altmode_events     = 0U;
volatile uint32_t tb376fc_usb_otg_host_role_enabled  = 0U;

#if !defined(TB376FC_OTG_HOST_TEST)
// Weak hooks to DP Alt-Mode extra archive (Tb376fcDpAltMode)
__attribute__((weak)) int tb376fc_dp_altmode_start(void) { return 0; }
__attribute__((weak)) void tb376fc_dp_altmode_stop(void) {}
__attribute__((weak, noinline)) uint32_t tb376fc_dp_ext_is_active(void) { return 0U; }
__attribute__((weak)) void tb376fc_dp_altmode_trace_0x16(
    uint32_t rxLen,
    uint32_t rxType,
    uint32_t rxOp,
    uint32_t w12,
    uint32_t w20,
    const Tb376fcDpAltModeEvent *evt) {
    (void)rxLen;
    (void)rxType;
    (void)rxOp;
    (void)w12;
    (void)w20;
    (void)evt;
}
__attribute__((weak)) void tb376fc_dp_altmode_trace_otg_host(
    const char *tag,
    uint32_t a0,
    uint32_t a1,
    uint32_t a2) {
    (void)tag;
    (void)a0;
    (void)a1;
    (void)a2;
}
__attribute__((weak)) void tb376fc_dp_altmode_trace_ucsi_chg(
    uint32_t seq,
    bool connected,
    uint32_t role,
    uint32_t polarity,
    bool vbusPresent,
    bool partnerAlt,
    bool panAcked,
    uint32_t sdamMode) {
    (void)seq;
    (void)connected;
    (void)role;
    (void)polarity;
    (void)vbusPresent;
    (void)partnerAlt;
    (void)panAcked;
    (void)sdamMode;
}

// SLEEP-01: Weak display panel power state (exported by NativeLegacyDisplay; nullptr -> fail-open awake)
extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
// Weak Device USB enumeration state (exported by Tb376fcDwc3Usb / DWC3)
extern volatile uint32_t tb376fc_usb_connected __attribute__((weak_import));

// Weak hooks to Device USB-DBG/NCM engine (Tb376fcDwc3Usb / DWC3) for clean replug recovery
__attribute__((weak)) void *tb376fc_dwc3_get_engine(void) { return nullptr; }
__attribute__((weak)) int tb376fcDwc3SoftReset(void *engine) {
    (void)engine;
    return -1;
}
__attribute__((weak)) void tb376fc_dwc3_usb_host_enter_quiesce(void) {}
__attribute__((weak)) int tb376fc_dwc3_usb_host_exit_recover(bool doSoftReset) {
    if (!doSoftReset) {
        return 0;
    }
    void *eng = tb376fc_dwc3_get_engine();
    return (eng != nullptr) ? tb376fcDwc3SoftReset(eng) : -1;
}
#endif

#if !defined(TB376FC_OTG_HOST_TEST)
// Weak fallback hooks for shared non-destructive ADSP GLINK mux
// (strong definitions live in audio-mux/Tb376fcAudio).
// NEVER calls raw tb376fc_audio_glink_recv!
__attribute__((weak)) bool tb376fc_audio_mux_is_ready(void) {
    return false;
}
__attribute__((weak)) int tb376fc_audio_mux_glink_open(
    const char *channel_name, uint32_t owner_filter, uint16_t *out_lcid) {
    (void)channel_name;
    (void)owner_filter;
    if (out_lcid) *out_lcid = 0U;
    return -22;
}
__attribute__((weak)) int tb376fc_audio_mux_glink_send(
    uint16_t lcid, const void *payload, uint32_t payload_len) {
    (void)lcid;
    (void)payload;
    (void)payload_len;
    return -22;
}
__attribute__((weak)) int tb376fc_audio_mux_glink_recv(
    uint16_t lcid, uint32_t owner_filter, void *out_buf, uint32_t out_cap, uint32_t *out_len) {
    (void)lcid;
    (void)owner_filter;
    (void)out_buf;
    (void)out_cap;
    if (out_len) *out_len = 0U;
    return -2;
}
#endif
} // extern "C"

namespace {

constexpr uint32_t kArbV5Min        = UINT32_C(0x20010000);
constexpr uint32_t kArbV5ApidMap    = UINT32_C(0x0900);
constexpr uint32_t kArbV5MaxApids   = UINT32_C(512);
constexpr uint32_t kArbV5ObsStride  = UINT32_C(0x0080);

constexpr uint32_t kObsCmdOff       = UINT32_C(0x00);
constexpr uint32_t kObsStatusOff    = UINT32_C(0x08);
constexpr uint32_t kObsRdata0Off    = UINT32_C(0x18);
constexpr uint32_t kObsStatusDone   = UINT32_C(0x01);
constexpr uint32_t kObsStatusErr    = UINT32_C(0x0e);
constexpr uint32_t kObsPollMaxIter  = UINT32_C(2000);

constexpr uint32_t kDefaultCmdTimeoutLoops = UINT32_C(20000);

// 64 KiB DMA Arena Fixed Layout (all 64B or 4096B aligned, 0 overlaps, CSZ=32 or 64 safe)
constexpr uint32_t kDmaOffDcbaa          = UINT32_C(0x0000); // 256 B
constexpr uint32_t kDmaOffScratchArr     = UINT32_C(0x0100); // 64 B
constexpr uint32_t kDmaOffErst           = UINT32_C(0x0140); // 64 B
constexpr uint32_t kDmaOffCmdRing        = UINT32_C(0x0200); // 512 B (32 TRBs)
constexpr uint32_t kDmaOffEvtRing        = UINT32_C(0x0400); // 1024 B (64 TRBs)
constexpr uint32_t kDmaOffCtrlData       = UINT32_C(0x0800); // 2048 B bounce buffer
constexpr uint32_t kDmaOffInputCtx       = UINT32_C(0x1000); // 4096 B (33 * 64B = 2112B)
constexpr uint32_t kDmaOffDevCtxBase     = UINT32_C(0x2000); // 8 * 2048 B = 16384 B
constexpr uint32_t kDmaDevCtxStride      = UINT32_C(0x0800); // 2048 B (32 * 64B)
constexpr uint32_t kDmaOffXferRingsBase  = UINT32_C(0x6000); // 8 * 2048 B = 16384 B
constexpr uint32_t kDmaSlotRingsStride   = UINT32_C(0x0800); // EP0 +0, DataIn +0x200, DataOut +0x400
constexpr uint32_t kDmaOffBotCbw         = UINT32_C(0xa000); // 64 B
constexpr uint32_t kDmaOffBotCsw         = UINT32_C(0xa040); // 64 B
constexpr uint32_t kDmaOffBotData        = UINT32_C(0xa100); // 4096 B
constexpr uint32_t kDmaOffHidBufBase     = UINT32_C(0xb100); // 8 * 64 B = 512 B (cacheline-isolated HID IN)
constexpr uint32_t kDmaOffHid2BufBase    = UINT32_C(0xb300); // 8 * 64 B = 512 B (secondary composite HID IN)
constexpr uint32_t kDmaHidBufStride      = UINT32_C(0x0040); // 64 B
constexpr uint32_t kDmaOffHidMouseBurstBase = UINT32_C(0xb500); // 8 * 4 * 64 B = 2048 B (0xb500..0xbd00 < 0xc000)
constexpr uint32_t kDmaHidMouseBurstStride  = UINT32_C(0x0100); // 4 * 64 B per slot (cacheline-isolated burst)
constexpr uint32_t kDmaOffScratchPages   = UINT32_C(0xc000); // 4 * 4096 B = 16384 B

inline uint32_t hidReqLenForMps(uint16_t mps) {
    uint32_t reqLen = (mps > 0U) ? static_cast<uint32_t>(mps) : 8U;
    if (reqLen > kDmaHidBufStride) {
        reqLen = kDmaHidBufStride;
    }
    return reqLen;
}

// Volatile byte helpers prevent clang LoopIdiomRecognize from emitting _memset/_memcpy/dc zva
inline void otgZeroMem(void *dst, size_t bytes) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0U; i < bytes; ++i) {
        p[i] = 0U;
    }
}

inline void otgCopyMem(void *dst, const void *src, size_t bytes) {
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const volatile uint8_t *s = static_cast<const volatile uint8_t *>(src);
    for (size_t i = 0U; i < bytes; ++i) {
        d[i] = s[i];
    }
}

inline bool rangesOverlap(uint64_t aBegin, uint64_t aEnd, uint64_t bBegin, uint64_t bEnd) {
    return (aBegin < bEnd) && (bBegin < aEnd);
}

inline uint16_t readLe16(const uint8_t *p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8U));
}

inline uint32_t readLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) |
           (static_cast<uint32_t>(p[3]) << 24U);
}

inline uint32_t readBe32(const uint8_t *p) {
    return (static_cast<uint32_t>(p[0]) << 24U) |
           (static_cast<uint32_t>(p[1]) << 16U) |
           (static_cast<uint32_t>(p[2]) << 8U) |
           static_cast<uint32_t>(p[3]);
}

inline void writeLe16(uint8_t *p, uint16_t v) {
    volatile uint8_t *vp = p;
    vp[0] = static_cast<uint8_t>(v & 0xffU);
    vp[1] = static_cast<uint8_t>((v >> 8U) & 0xffU);
}

inline void writeLe32(uint8_t *p, uint32_t v) {
    volatile uint8_t *vp = p;
    vp[0] = static_cast<uint8_t>(v & 0xffU);
    vp[1] = static_cast<uint8_t>((v >> 8U) & 0xffU);
    vp[2] = static_cast<uint8_t>((v >> 16U) & 0xffU);
    vp[3] = static_cast<uint8_t>((v >> 24U) & 0xffU);
}

inline void writeBe16(uint8_t *p, uint16_t v) {
    volatile uint8_t *vp = p;
    vp[0] = static_cast<uint8_t>((v >> 8U) & 0xffU);
    vp[1] = static_cast<uint8_t>(v & 0xffU);
}

inline void writeBe32(uint8_t *p, uint32_t v) {
    volatile uint8_t *vp = p;
    vp[0] = static_cast<uint8_t>((v >> 24U) & 0xffU);
    vp[1] = static_cast<uint8_t>((v >> 16U) & 0xffU);
    vp[2] = static_cast<uint8_t>((v >> 8U) & 0xffU);
    vp[3] = static_cast<uint8_t>(v & 0xffU);
}

inline void writeLe64(uint8_t *p, uint64_t v) {
    writeLe32(p, static_cast<uint32_t>(v & UINT64_C(0xffffffff)));
    writeLe32(p + 4U, static_cast<uint32_t>((v >> 32U) & UINT64_C(0xffffffff)));
}

// ============================================================================
// Unified Persistent OTG / DP Diagnostic Ring Log ("OTGR") — Heap Allocated
// ============================================================================
struct OtgRingState {
    uint32_t totalWritten;
    uint32_t hostMockMs;
    Tb376fcOtgRingRecord records[TB376FC_OTGR_CAPACITY];
};

OtgRingState *gOtgRing = nullptr;
volatile uint32_t gOtgRingLockWord = 0U;

bool otgRingLock(void) {
    for (uint32_t i = 0U; i < UINT32_C(200000); ++i) {
        uint32_t expected = 0U;
        if (__atomic_compare_exchange_n(&gOtgRingLockWord, &expected, 1U, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
            return true;
        }
#if defined(__arm64__) || defined(__aarch64__)
        __asm__ volatile("yield" ::: "memory");
#endif
    }
    return false;
}

void otgRingUnlock(void) {
    __atomic_store_n(&gOtgRingLockWord, 0U, __ATOMIC_RELEASE);
}

OtgRingState *ensureOtgRing(void) {
    OtgRingState *cur = __atomic_load_n(&gOtgRing, __ATOMIC_ACQUIRE);
    if (cur) {
        return cur;
    }
#if !defined(TB376FC_OTG_HOST_TEST)
    OtgRingState *fresh = static_cast<OtgRingState *>(IOMallocData(sizeof(OtgRingState)));
    if (!fresh) {
        return nullptr;
    }
    otgZeroMem(fresh, sizeof(*fresh));
    OtgRingState *expected = nullptr;
    if (__atomic_compare_exchange_n(&gOtgRing, &expected, fresh, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return fresh;
    }
    IOFreeData(fresh, sizeof(OtgRingState));
    return expected;
#else
    static OtgRingState sHostOtgRing;
    OtgRingState *expected = nullptr;
    if (__atomic_compare_exchange_n(&gOtgRing, &expected, &sHostOtgRing, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        otgZeroMem(&sHostOtgRing, sizeof(sHostOtgRing));
        return &sHostOtgRing;
    }
    return expected;
#endif
}

uint32_t otgRingNowMs(OtgRingState *ring) {
#if !defined(TB376FC_OTG_HOST_TEST)
    (void)ring;
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return static_cast<uint32_t>(ns / UINT64_C(1000000));
#else
    ring->hostMockMs += 10U;
    return ring->hostMockMs;
#endif
}

uint32_t otgRingCrc32Update(uint32_t crcInit, const uint8_t *data, size_t len) {
    uint32_t crc = crcInit;
    if (!data || len == 0U) {
        return crc;
    }
    for (size_t i = 0U; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (uint32_t b = 0U; b < 8U; ++b) {
            const uint32_t mask = static_cast<uint32_t>(-static_cast<int32_t>(crc & 1U));
            crc = (crc >> 1U) ^ (UINT32_C(0xEDB88320) & mask);
        }
    }
    return crc;
}

inline void doDsb(const Tb376fcOtgMmioOps *ops) {
    if (ops && ops->dsb) {
        ops->dsb(ops->ctx);
    }
}

inline void doUdelay(const Tb376fcOtgMmioOps *ops, uint32_t usec) {
    if (ops && ops->udelay) {
        ops->udelay(ops->ctx, usec);
    }
}

inline void doCacheFlush(const Tb376fcOtgMmioOps *ops, void *va, uint64_t pa, size_t bytes) {
    if (ops && ops->cacheCleanInvalidate && va && bytes > 0U) {
        ops->cacheCleanInvalidate(ops->ctx, va, pa, bytes);
    }
}

inline bool isSafeNonMutatingUcsiCmd(uint8_t cmd) {
    switch (cmd) {
    case TB376FC_OTG_UCSI_CMD_CANCEL:
    case TB376FC_OTG_UCSI_CMD_ACK_CC_CI:
    case TB376FC_OTG_UCSI_CMD_SET_NOTIFICATION_ENABLE:
    case TB376FC_OTG_UCSI_CMD_GET_CAPABILITY:
    case TB376FC_OTG_UCSI_CMD_GET_CONNECTOR_CAPABILITY:
    case TB376FC_OTG_UCSI_CMD_GET_ALTERNATE_MODES:
    case TB376FC_OTG_UCSI_CMD_GET_CAM_SUPPORTED:
    case TB376FC_OTG_UCSI_CMD_GET_CURRENT_CAM:
    case TB376FC_OTG_UCSI_CMD_GET_PDOS:
    case TB376FC_OTG_UCSI_CMD_GET_CABLE_PROPERTY:
    case TB376FC_OTG_UCSI_CMD_GET_CONNECTOR_STATUS:
    case TB376FC_OTG_UCSI_CMD_GET_ERROR_STATUS:
        return true;
    default:
        return false;
    }
}

inline bool isRoleOrPowerMutatingUcsiCmd(uint8_t cmd) {
    switch (cmd) {
    case TB376FC_OTG_UCSI_CMD_PPM_RESET:
    case TB376FC_OTG_UCSI_CMD_CONNECTOR_RESET:
    case TB376FC_OTG_UCSI_CMD_SET_CCOM:
    case TB376FC_OTG_UCSI_CMD_SET_UOR:
    case TB376FC_OTG_UCSI_CMD_SET_PDM:
    case TB376FC_OTG_UCSI_CMD_SET_PDR:
    case TB376FC_OTG_UCSI_CMD_SET_NEW_CAM:
    case TB376FC_OTG_UCSI_CMD_SET_SINK_PATH:
        return true;
    default:
        return false;
    }
}

inline bool isValidDwc3SnpsId(uint32_t gsnpsid) {
    const uint32_t fam = gsnpsid & UINT32_C(0xffff0000);
    return fam == UINT32_C(0x55330000) ||
           fam == UINT32_C(0x33310000) ||
           fam == UINT32_C(0x33320000);
}

inline bool isAllowedQscratchVbusPa(uint64_t pa) {
    return (pa == TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA) ||
           (pa == TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA);
}

inline bool isAllowedDwc3WritePa(uint64_t pa) {
    if ((pa & 3ULL) != 0ULL) {
        return false;
    }
    if (tb376fc_usb_otg_is_forbidden_pa(pa, 4ULL)) {
        return false;
    }
    // Strictly allow DWC3/xHCI core window + verified QSCRATCH VBUS control regs ONLY
    // (never GCC BCRs, never eUSB2/QMP PHY, never SPMI mutating regs, never TLMM!)
    if (isAllowedQscratchVbusPa(pa)) {
        return true;
    }
    return (pa >= TB376FC_OTG_DWC3_BASE_PA) &&
           (pa + 4ULL <= TB376FC_OTG_DWC3_BASE_PA + TB376FC_OTG_DWC3_WINDOW_SIZE);
}

int readQscratchReg(const Tb376fcOtgMmioOps *ops, uint64_t pa, uint32_t *outVal) {
    if (!ops || !ops->read32 || !outVal || !isAllowedQscratchVbusPa(pa)) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (tb376fc_usb_otg_is_forbidden_pa(pa, 4ULL)) {
        return TB376FC_OTG_ERR_FORBIDDEN_PA;
    }
    return (ops->read32(ops->ctx, pa, outVal) == 0) ? TB376FC_OTG_OK : TB376FC_OTG_ERR_MMIO;
}

int guardedWriteQscratchReg(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint64_t pa,
    uint32_t val,
    bool allowDuringTeardown) {
    if (!ctrl || !ops || !ops->write32 || !isAllowedQscratchVbusPa(pa)) {
        if (ctrl) ctrl->blockedWrites += 1U;
        return TB376FC_OTG_ERR_FORBIDDEN_PA;
    }
    const bool authorized = allowDuringTeardown
        ? ctrl->hostActive
        : (!ctrl->deviceModeLocked && ctrl->hostSwapAuthorized);
    if (!authorized) {
        ctrl->blockedWrites += 1U;
        ctrl->blockedHostSwaps += 1U;
        __atomic_fetch_add(&tb376fc_usb_otg_blocked_host_swaps, 1U, __ATOMIC_RELAXED);
        return TB376FC_OTG_ERR_DEVICE_LOCKED;
    }
    // Silicon law (dwc3-msm.ko): SW_SESSVLD_SEL (bit 28) MUST ALWAYS remain set in HS_PHY_CTRL!
    if (pa == TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA &&
        (val & TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD) == 0U) {
        ctrl->blockedWrites += 1U;
        return TB376FC_OTG_ERR_DEVICE_LOCKED;
    }
    return (ops->write32(ops->ctx, pa, val) == 0) ? TB376FC_OTG_OK : TB376FC_OTG_ERR_MMIO;
}

int readDwc3Reg(const Tb376fcOtgMmioOps *ops, uint32_t off, uint32_t *outVal) {
    if (!ops || !ops->read32 || !outVal || (off & 3U) != 0U ||
        static_cast<uint64_t>(off) + 4ULL > TB376FC_OTG_DWC3_WINDOW_SIZE) {
        return TB376FC_OTG_ERR_ARG;
    }
    const uint64_t pa = TB376FC_OTG_DWC3_BASE_PA + static_cast<uint64_t>(off);
    if (tb376fc_usb_otg_is_forbidden_pa(pa, 4ULL)) {
        return TB376FC_OTG_ERR_FORBIDDEN_PA;
    }
    return (ops->read32(ops->ctx, pa, outVal) == 0) ? TB376FC_OTG_OK : TB376FC_OTG_ERR_MMIO;
}

int guardedWriteDwc3Reg(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t off,
    uint32_t val,
    bool allowDuringTeardown) {
    if (!ctrl || !ops || !ops->write32) {
        return TB376FC_OTG_ERR_ARG;
    }
    const uint64_t pa = TB376FC_OTG_DWC3_BASE_PA + static_cast<uint64_t>(off);
    if (!isAllowedDwc3WritePa(pa)) {
        ctrl->blockedWrites += 1U;
        return TB376FC_OTG_ERR_FORBIDDEN_PA;
    }
    // CRITICAL SAFETY LAW: ZERO WRITES when PC debug cable / Device Mode is locked!
    const bool authorized = allowDuringTeardown
        ? ctrl->hostActive
        : (!ctrl->deviceModeLocked && ctrl->hostSwapAuthorized);
    if (!authorized) {
        ctrl->blockedWrites += 1U;
        ctrl->blockedHostSwaps += 1U;
        __atomic_fetch_add(&tb376fc_usb_otg_blocked_host_swaps, 1U, __ATOMIC_RELAXED);
        return TB376FC_OTG_ERR_DEVICE_LOCKED;
    }
    // NEVER allow GCTL.CORESOFTRESET bit when writing GCTL
    if (off == TB376FC_OTG_DWC3_GCTL && (val & TB376FC_OTG_DWC3_GCTL_CORESOFTRST) != 0U) {
        ctrl->blockedWrites += 1U;
        return TB376FC_OTG_ERR_DEVICE_LOCKED;
    }
    return (ops->write32(ops->ctx, pa, val) == 0) ? TB376FC_OTG_OK : TB376FC_OTG_ERR_MMIO;
}

int guardedWriteDwc3Reg64(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t loOff,
    uint64_t val,
    bool allowDuringTeardown) {
    int rc = guardedWriteDwc3Reg(ctrl, ops, loOff, static_cast<uint32_t>(val & UINT64_C(0xffffffff)), allowDuringTeardown);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    return guardedWriteDwc3Reg(ctrl, ops, loOff + 4U, static_cast<uint32_t>((val >> 32U) & UINT64_C(0xffffffff)), allowDuringTeardown);
}

inline uint8_t epAddrToDci(uint8_t epAddr) {
    const uint8_t epNum = static_cast<uint8_t>(epAddr & 0x0fU);
    if (epNum == 0U) {
        return 1U;
    }
    const uint8_t isIn = ((epAddr & 0x80U) != 0U) ? 1U : 0U;
    return static_cast<uint8_t>((epNum * 2U) + isIn);
}

inline uint16_t defaultEp0MpsForSpeed(uint32_t speed) {
    switch (speed) {
    case TB376FC_XHCI_SPEED_LS:
        return 8U;
    case TB376FC_XHCI_SPEED_FS:
    case TB376FC_XHCI_SPEED_HS:
        return 64U;
    case TB376FC_XHCI_SPEED_SS:
    case TB376FC_XHCI_SPEED_SSP:
        return 512U;
    default:
        return 64U;
    }
}

inline uint32_t ringPhysOffsetForSlot(uint32_t slotIdx, uint32_t ringKind) {
    // ringKind: 0 = EP0 (+0x000), 1 = Data/HID1 IN (+0x200), 2 = Data OUT (+0x400), 3 = HID2 IN (+0x600)
    return kDmaOffXferRingsBase + (slotIdx * kDmaSlotRingsStride) + ((ringKind & 3U) * UINT32_C(0x200));
}

void initTrbRing(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t ringOffset,
    uint32_t numTrbs) {
    uint8_t *ringVirt = ctrl->dma.virtBase + ringOffset;
    const uint64_t ringPhys = ctrl->dma.physBase + ringOffset;
    otgZeroMem(ringVirt, static_cast<size_t>(numTrbs) * sizeof(Tb376fcXhciTrb));
    // Place Link TRB in the last entry with Toggle Cycle (bit 1) set
    uint8_t *link = ringVirt + (static_cast<size_t>(numTrbs - 1U) * sizeof(Tb376fcXhciTrb));
    writeLe64(link + 0U, ringPhys);
    writeLe32(link + 8U, 0U);
    writeLe32(link + 12U, (TB376FC_XHCI_TRB_LINK << 10U) | (UINT32_C(1) << 1U));
    doCacheFlush(ops, ringVirt, ringPhys, static_cast<size_t>(numTrbs) * sizeof(Tb376fcXhciTrb));
}

uint64_t enqueueTrb(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t ringOffset,
    uint32_t numTrbs,
    uint32_t *ioEnqIdx,
    uint8_t *ioCycle,
    uint32_t paramLo,
    uint32_t paramHi,
    uint32_t status,
    uint32_t controlNoCycle) {
    const uint32_t usable = numTrbs - 1U;
    uint32_t idx = *ioEnqIdx;
    uint8_t cyc = *ioCycle;
    uint8_t *ringVirt = ctrl->dma.virtBase + ringOffset;
    const uint64_t ringPhys = ctrl->dma.physBase + ringOffset;

    if (idx >= usable) {
        // Flip Link TRB cycle bit to match current producer cycle, then wrap
        uint8_t *link = ringVirt + (static_cast<size_t>(usable) * sizeof(Tb376fcXhciTrb));
        writeLe64(link + 0U, ringPhys);
        writeLe32(link + 8U, 0U);
        writeLe32(link + 12U, (TB376FC_XHCI_TRB_LINK << 10U) | (UINT32_C(1) << 1U) | static_cast<uint32_t>(cyc & 1U));
        doCacheFlush(ops, link, ringPhys + (static_cast<uint64_t>(usable) * sizeof(Tb376fcXhciTrb)), sizeof(Tb376fcXhciTrb));
        idx = 0U;
        cyc = static_cast<uint8_t>(cyc ^ 1U);
    }

    const uint64_t trbPhys = ringPhys + (static_cast<uint64_t>(idx) * sizeof(Tb376fcXhciTrb));
    uint8_t *slot = ringVirt + (static_cast<size_t>(idx) * sizeof(Tb376fcXhciTrb));
    writeLe32(slot + 0U, paramLo);
    writeLe32(slot + 4U, paramHi);
    writeLe32(slot + 8U, status);
    doDsb(ops);
    writeLe32(slot + 12U, (controlNoCycle & ~UINT32_C(1)) | static_cast<uint32_t>(cyc & 1U));
    doCacheFlush(ops, slot, trbPhys, sizeof(Tb376fcXhciTrb));
    doDsb(ops);

    idx += 1U;
    if (idx >= usable) {
        uint8_t *link = ringVirt + (static_cast<size_t>(usable) * sizeof(Tb376fcXhciTrb));
        writeLe64(link + 0U, ringPhys);
        writeLe32(link + 8U, 0U);
        writeLe32(link + 12U, (TB376FC_XHCI_TRB_LINK << 10U) | (UINT32_C(1) << 1U) | static_cast<uint32_t>(cyc & 1U));
        doCacheFlush(ops, link, ringPhys + (static_cast<uint64_t>(usable) * sizeof(Tb376fcXhciTrb)), sizeof(Tb376fcXhciTrb));
        idx = 0U;
        cyc = static_cast<uint8_t>(cyc ^ 1U);
    }
    *ioEnqIdx = idx;
    *ioCycle = cyc;
    return trbPhys;
}

int pollEventRingMatch(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t expectedTrbType,
    uint8_t matchSlotId,
    uint8_t matchDci,
    uint32_t maxItersOverride,
    Tb376fcXhciTrb *outEvt,
    bool allowDuringTeardown) {
    const uint32_t loops = (maxItersOverride > 0U)
        ? maxItersOverride
        : ((ctrl->cmdTimeoutLoops > 0U) ? ctrl->cmdTimeoutLoops : kDefaultCmdTimeoutLoops);
    const uint64_t evtBasePhys = ctrl->dma.physBase + kDmaOffEvtRing;
    uint8_t *evtBaseVirt = ctrl->dma.virtBase + kDmaOffEvtRing;
    uint32_t iter = 0U;
    uint32_t nonMatchDrained = 0U;
    constexpr uint32_t kMaxNonMatchDrain = TB376FC_XHCI_EVT_RING_TRBS;

    while (iter < loops) {
        const uint32_t idx = ctrl->evtDeqIdx;
        uint8_t *entry = evtBaseVirt + (static_cast<size_t>(idx) * sizeof(Tb376fcXhciTrb));
        const uint64_t entryPhys = evtBasePhys + (static_cast<uint64_t>(idx) * sizeof(Tb376fcXhciTrb));
        doCacheFlush(ops, entry, entryPhys, sizeof(Tb376fcXhciTrb));

        const uint32_t ctrlWord = readLe32(entry + 12U);
        if ((ctrlWord & 1U) == static_cast<uint32_t>(ctrl->evtCycle & 1U)) {
            Tb376fcXhciTrb evt;
            evt.paramLo = readLe32(entry + 0U);
            evt.paramHi = readLe32(entry + 4U);
            evt.status  = readLe32(entry + 8U);
            evt.control = ctrlWord;

            ctrl->evtDeqIdx += 1U;
            if (ctrl->evtDeqIdx >= TB376FC_XHCI_EVT_RING_TRBS) {
                ctrl->evtDeqIdx = 0U;
                ctrl->evtCycle = static_cast<uint8_t>(ctrl->evtCycle ^ 1U);
            }
            const uint64_t newErdp = evtBasePhys + (static_cast<uint64_t>(ctrl->evtDeqIdx) * sizeof(Tb376fcXhciTrb));
            (void)guardedWriteDwc3Reg64(ctrl, ops, ctrl->rtsOff + TB376FC_XHCI_RT_ERDP_LO(0U),
                                        newErdp | TB376FC_XHCI_ERDP_EHB, allowDuringTeardown);
            // Clear IMAN.IP (RW1C) while preserving IE
            (void)guardedWriteDwc3Reg(ctrl, ops, ctrl->rtsOff + TB376FC_XHCI_RT_IMAN(0U),
                                      TB376FC_XHCI_IMAN_IP | TB376FC_XHCI_IMAN_IE, allowDuringTeardown);

            const uint32_t trbType = (evt.control >> 10U) & 0x3fU;
            const uint8_t evtSlot = static_cast<uint8_t>((evt.control >> 24U) & 0xffU);
            const uint8_t evtDci  = static_cast<uint8_t>((evt.control >> 16U) & 0x1fU);

            if (trbType == TB376FC_XHCI_TRB_EVT_PORT_CHANGE) {
                ctrl->rootPortChangePending = true;
            }

            if (trbType == expectedTrbType) {
                const bool slotOk = (matchSlotId == 0U || evtSlot == 0U || evtSlot == matchSlotId);
                const bool dciOk  = (matchDci == 0U || evtDci == 0U || evtDci == matchDci);
                if (slotOk && dciOk) {
                    ctrl->lastEvt   = evt;
                    ctrl->lastEvtCc = static_cast<uint8_t>((evt.status >> 24U) & 0xffU);
                    if (outEvt) {
                        *outEvt = evt;
                    }
                    return TB376FC_OTG_OK;
                }
            }

            // If an asynchronous HID Interrupt IN completion (primary or composite secondary) arrived
            // while waiting on another command, MSC transfer, or sibling HID device, stash it (including
            // completion code for STALL/error recovery) so events are never lost!
            if (trbType == TB376FC_XHCI_TRB_EVT_TRANSFER && evtSlot > 0U && evtDci >= 2U) {
                const uint32_t cc = (evt.status >> 24U) & 0xffU;
                const uint32_t residual = evt.status & UINT32_C(0x00ffffff);
                for (uint32_t di = 0U; di < TB376FC_XHCI_MAX_SLOTS; ++di) {
                    Tb376fcOtgUsbDevice *d = &ctrl->devices[di];
                    if (!d->valid || d->slotId != evtSlot) {
                        continue;
                    }
                    if (d->hidMouseBurstActive) {
                        const bool matchPrimMouse =
                            (d->kind == TB376FC_OTG_DEV_KIND_HID_MOUSE &&
                             d->hidIntInEp != 0U && epAddrToDci(d->hidIntInEp) == evtDci);
                        const bool matchSecMouse =
                            (d->hid2Kind == TB376FC_OTG_DEV_KIND_HID_MOUSE &&
                             d->hid2IntInEp != 0U && epAddrToDci(d->hid2IntInEp) == evtDci);
                        if (matchPrimMouse || matchSecMouse) {
                            if (d->hidMouseArmedCount > 0U &&
                                d->hidMouseReadyCount < TB376FC_OTG_HID_MOUSE_BURST_MAX) {
                                const uint32_t reqLen = hidReqLenForMps(matchSecMouse ? d->hid2IntInMps : d->hidIntInMps);
                                const uint8_t bufSlot = d->hidMouseReapIdx;
                                d->hidMouseReapIdx = static_cast<uint8_t>((d->hidMouseReapIdx + 1U) & 3U);
                                d->hidMouseArmedCount -= 1U;
                                const uint8_t tail = static_cast<uint8_t>((d->hidMouseReadyHead + d->hidMouseReadyCount) & 3U);
                                d->hidMouseReadyBufSlot[tail] = bufSlot;
                                d->hidMouseReadyCc[tail]      = static_cast<uint8_t>(cc);
                                d->hidMouseReadyLen[tail]     = static_cast<uint16_t>((residual <= reqLen) ? (reqLen - residual) : 0U);
                                d->hidMouseReadyCount += 1U;
                            }
                            break;
                        }
                    }
                    if (d->hidIntInEp != 0U && epAddrToDci(d->hidIntInEp) == evtDci && d->hidInPending) {
                        const uint32_t reqLen = hidReqLenForMps(d->hidIntInMps);
                        d->hidInPending = false;
                        d->hidEvtCc = static_cast<uint8_t>(cc);
                        if (cc == TB376FC_XHCI_CC_SUCCESS || cc == TB376FC_XHCI_CC_SHORT_PACKET) {
                            d->hidEvtActualLen = (residual <= reqLen) ? (reqLen - residual) : 0U;
                            d->hidEvtReady = true;
                        }
                        break;
                    }
                    if (d->hid2IntInEp != 0U && epAddrToDci(d->hid2IntInEp) == evtDci && d->hid2InPending) {
                        const uint32_t reqLen = hidReqLenForMps(d->hid2IntInMps);
                        d->hid2InPending = false;
                        d->hid2EvtCc = static_cast<uint8_t>(cc);
                        if (cc == TB376FC_XHCI_CC_SUCCESS || cc == TB376FC_XHCI_CC_SHORT_PACKET) {
                            d->hid2EvtActualLen = (residual <= reqLen) ? (reqLen - residual) : 0U;
                            d->hid2EvtReady = true;
                        }
                        break;
                    }
                }
            }
            nonMatchDrained += 1U;
            if (nonMatchDrained >= kMaxNonMatchDrain) {
                break;
            }
            continue;
        }
        iter += 1U;
        if (iter < loops) {
            doUdelay(ops, 1U);
        }
    }
    return TB376FC_OTG_ERR_TIMEOUT;
}

int pollEventRing(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t expectedTrbType,
    Tb376fcXhciTrb *outEvt,
    bool allowDuringTeardown) {
    return pollEventRingMatch(ctrl, ops, expectedTrbType, 0U, 0U, 0U, outEvt, allowDuringTeardown);
}

int submitXhciCommand(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t paramLo,
    uint32_t paramHi,
    uint32_t status,
    uint32_t controlNoCycle,
    Tb376fcXhciTrb *outEvt,
    bool allowDuringTeardown) {
    otgZeroMem(&ctrl->lastEvt, sizeof(ctrl->lastEvt));
    ctrl->lastEvtCc = 0U;
    enqueueTrb(ctrl, ops, kDmaOffCmdRing, TB376FC_XHCI_CMD_RING_TRBS,
               &ctrl->cmdEnqIdx, &ctrl->cmdCycle, paramLo, paramHi, status, controlNoCycle);
    int rc = guardedWriteDwc3Reg(ctrl, ops, ctrl->dbOff, 0U, allowDuringTeardown);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    doDsb(ops);

    Tb376fcXhciTrb evt;
    otgZeroMem(&evt, sizeof(evt));
    rc = pollEventRing(ctrl, ops, TB376FC_XHCI_TRB_EVT_CMD_COMP, &evt, allowDuringTeardown);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    if (outEvt) {
        *outEvt = evt;
    }
    const uint32_t cc = (evt.status >> 24U) & 0xffU;
    if (cc != TB376FC_XHCI_CC_SUCCESS) {
        return TB376FC_OTG_ERR_XHCI_CMD;
    }
    ctrl->commandsCompleted += 1U;
    return TB376FC_OTG_OK;
}

} // namespace

// ============================================================================
// 0. Unified Persistent OTG / DP Diagnostic Ring Log ("OTGR") Public C ABI
// ============================================================================
extern "C" void tb376fc_otg_ring_log(
    uint8_t src,
    uint8_t evt,
    uint32_t a0,
    uint32_t a1,
    uint32_t a2,
    uint32_t a3) {
    OtgRingState *ring = ensureOtgRing();
    if (!ring || !otgRingLock()) {
        return;
    }
    const uint32_t seqFull = ring->totalWritten;
    Tb376fcOtgRingRecord *rec = &ring->records[seqFull % TB376FC_OTGR_CAPACITY];
    rec->ts_ms = otgRingNowMs(ring);
    rec->src   = src;
    rec->evt   = evt;
    rec->seq   = static_cast<uint16_t>(seqFull & 0xffffU);
    rec->a0    = a0;
    rec->a1    = a1;
    rec->a2    = a2;
    rec->a3    = a3;
    ring->totalWritten = seqFull + 1U;
    otgRingUnlock();
}

extern "C" uint32_t tb376fc_otg_ring_pull(uint8_t *outBuf, uint32_t outCap) {
    if (!outBuf || outCap < TB376FC_OTGR_HEADER_BYTES) {
        return 0U;
    }
    OtgRingState *ring = __atomic_load_n(&gOtgRing, __ATOMIC_ACQUIRE);
    if (!ring || !otgRingLock()) {
        return 0U;
    }
    const uint32_t total = ring->totalWritten;
    if (total == 0U) {
        otgRingUnlock();
        return 0U;
    }
    const uint32_t avail = (total < TB376FC_OTGR_CAPACITY) ? total : TB376FC_OTGR_CAPACITY;
    const uint32_t maxRecs = (outCap - TB376FC_OTGR_HEADER_BYTES) / TB376FC_OTGR_REC_BYTES;
    const uint32_t retCount = (avail < maxRecs) ? avail : maxRecs;
    const uint32_t oldestIdx = (total >= TB376FC_OTGR_CAPACITY) ? (total % TB376FC_OTGR_CAPACITY) : 0U;
    const uint32_t startIdx = (oldestIdx + (avail - retCount)) % TB376FC_OTGR_CAPACITY;

    writeLe32(outBuf + 0U, TB376FC_OTGR_MAGIC);
    writeLe16(outBuf + 4U, TB376FC_OTGR_VERSION);
    writeLe16(outBuf + 6U, TB376FC_OTGR_REC_BYTES);
    writeLe32(outBuf + 8U, total);
    writeLe32(outBuf + 12U, retCount);
    writeLe32(outBuf + 16U, 0U);

    for (uint32_t i = 0U; i < retCount; ++i) {
        const Tb376fcOtgRingRecord *r = &ring->records[(startIdx + i) % TB376FC_OTGR_CAPACITY];
        uint8_t *dst = outBuf + TB376FC_OTGR_HEADER_BYTES + (i * TB376FC_OTGR_REC_BYTES);
        writeLe32(dst + 0U, r->ts_ms);
        volatile uint8_t *vd = dst;
        vd[4] = r->src;
        vd[5] = r->evt;
        writeLe16(dst + 6U, r->seq);
        writeLe32(dst + 8U, r->a0);
        writeLe32(dst + 12U, r->a1);
        writeLe32(dst + 16U, r->a2);
        writeLe32(dst + 20U, r->a3);
    }
    otgRingUnlock();

    const uint32_t payloadBytes = retCount * TB376FC_OTGR_REC_BYTES;
    uint32_t crc = otgRingCrc32Update(UINT32_C(0xFFFFFFFF), outBuf, 16U);
    if (payloadBytes > 0U) {
        crc = otgRingCrc32Update(crc, outBuf + TB376FC_OTGR_HEADER_BYTES, payloadBytes);
    }
    writeLe32(outBuf + 16U, ~crc);
    return TB376FC_OTGR_HEADER_BYTES + payloadBytes;
}

extern "C" void tb376fc_otg_ring_reset(void) {
    OtgRingState *ring = __atomic_load_n(&gOtgRing, __ATOMIC_ACQUIRE);
    if (!ring || !otgRingLock()) {
        return;
    }
    otgZeroMem(ring, sizeof(*ring));
    otgRingUnlock();
}

// ============================================================================
// 1. Forbidden PA Guard, 32-Bit DMA Validation & SPMI v7.0.2 Observer RO
// ============================================================================
extern "C" bool tb376fc_usb_otg_is_forbidden_pa(uint64_t physAddr, uint64_t byteLen) {
    const uint64_t effLen = (byteLen == 0ULL) ? 1ULL : byteLen;
    if (physAddr > UINT64_MAX - effLen) {
        return true;
    }
    const uint64_t endAddr = physAddr + effLen;

    // 1. Display rdump [0xfc800000, 0xfd000000) & continuous splash [0xfc800000, 0xff400000)
    if (rangesOverlap(physAddr, endAddr, TB376FC_OTG_DISP_RDUMP_BEGIN, TB376FC_OTG_SPLASH_MAP_END)) {
        return true;
    }
    // 2. High DRAM reserved carveout [0x9f4110000, 0xa00000000) & >= 36-bit ceiling
    if (rangesOverlap(physAddr, endAddr, TB376FC_OTG_HIGH_DRAM_RESV_BEGIN, TB376FC_OTG_HIGH_DRAM_RESV_END) ||
        endAddr > TB376FC_OTG_HIGH_DRAM_RESV_BEGIN ||
        endAddr > TB376FC_OTG_DMA36_LIMIT) {
        return true;
    }
    // 3. TLMM XPU summary region [0x0f000000, 0x0f100000)
    if (rangesOverlap(physAddr, endAddr, TB376FC_OTG_TLMM_XPU_BEGIN, TB376FC_OTG_TLMM_XPU_END)) {
        return true;
    }
    // 4. Mutating SPMI Arbiter apertures (CNFG, INTR, CHNLS)
    if (rangesOverlap(physAddr, endAddr, TB376FC_OTG_SPMI_CNFG_PA, TB376FC_OTG_SPMI_CNFG_PA + TB376FC_OTG_SPMI_CNFG_SIZE) ||
        rangesOverlap(physAddr, endAddr, TB376FC_OTG_SPMI_INTR_PA, TB376FC_OTG_SPMI_INTR_PA + TB376FC_OTG_SPMI_INTR_SIZE) ||
        rangesOverlap(physAddr, endAddr, TB376FC_OTG_SPMI_CHNLS_PA, TB376FC_OTG_SPMI_CHNLS_PA + TB376FC_OTG_SPMI_CHNLS_SIZE)) {
        return true;
    }
    // 5. Legacy non-SM8735 QMP addresses (absent on SM8735P Tuna)
    if (rangesOverlap(physAddr, endAddr, TB376FC_OTG_LEGACY_QMP0_PA, TB376FC_OTG_LEGACY_QMP0_PA + TB376FC_OTG_LEGACY_QMP_SIZE) ||
        rangesOverlap(physAddr, endAddr, TB376FC_OTG_LEGACY_QMP1_PA, TB376FC_OTG_LEGACY_QMP1_PA + TB376FC_OTG_LEGACY_QMP_SIZE)) {
        return true;
    }
    // 6. ABSOLUTE HARDWARE SAFETY: NEVER touch USB 2.0 kill BCRs or eUSB2 clkref!
    if (rangesOverlap(physAddr, endAddr, TB376FC_OTG_FORBID_USB30_BCR_PA, TB376FC_OTG_FORBID_USB30_BCR_PA + 4ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_OTG_FORBID_QUSB2_BCR_PA, TB376FC_OTG_FORBID_QUSB2_BCR_PA + 4ULL) ||
        rangesOverlap(physAddr, endAddr, TB376FC_OTG_FORBID_USB2_CLKREF_PA, TB376FC_OTG_FORBID_USB2_CLKREF_PA + 4ULL)) {
        return true;
    }
    return false;
}

extern "C" bool tb376fc_usb_otg_validate_dma32(uint64_t physAddr, uint64_t byteLen, uint64_t alignment) {
    if (physAddr == 0ULL || byteLen == 0ULL) {
        return false;
    }
    if (alignment > 1ULL) {
        if ((alignment & (alignment - 1ULL)) != 0ULL) {
            return false;
        }
        if ((physAddr & (alignment - 1ULL)) != 0ULL) {
            return false;
        }
    }
    if (physAddr > UINT64_MAX - byteLen) {
        return false;
    }
    const uint64_t endAddr = physAddr + byteLen;
    if (endAddr > TB376FC_OTG_DMA32_LIMIT) {
        return false;
    }
    return !tb376fc_usb_otg_is_forbidden_pa(physAddr, byteLen);
}

extern "C" bool tb376fc_usb_otg_validate_dma36(uint64_t physAddr, uint64_t byteLen, uint64_t alignment) {
    if (physAddr == 0ULL || byteLen == 0ULL) {
        return false;
    }
    if (alignment > 1ULL) {
        if ((alignment & (alignment - 1ULL)) != 0ULL) {
            return false;
        }
        if ((physAddr & (alignment - 1ULL)) != 0ULL) {
            return false;
        }
    }
    if (physAddr > UINT64_MAX - byteLen) {
        return false;
    }
    const uint64_t endAddr = physAddr + byteLen;
    if (endAddr > TB376FC_OTG_DMA36_LIMIT) {
        return false;
    }
    return !tb376fc_usb_otg_is_forbidden_pa(physAddr, byteLen);
}

extern "C" uint32_t tb376fc_usb_otg_spmi_build_obs_cmd(uint8_t regOff) {
    return (TB376FC_OTG_ARB_OP_EXT_READL << 27U) | (static_cast<uint32_t>(regOff) << 4U);
}

extern "C" bool tb376fc_usb_otg_spmi_validate_obs_cmd(uint32_t cmdVal) {
    const uint32_t op = (cmdVal >> 27U) & 0x1fU;
    if (op != TB376FC_OTG_ARB_OP_EXT_READL || (cmdVal & UINT32_C(0x07fff00f)) != 0U) {
        return false;
    }
    return true;
}

extern "C" int tb376fc_usb_otg_spmi_init(
    const Tb376fcOtgSpmiOps *ops,
    Tb376fcOtgSpmiLayout *outLayout) {
    if (!ops || !ops->readCore32 || !outLayout) {
        return TB376FC_OTG_ERR_ARG;
    }
    otgZeroMem(outLayout, sizeof(*outLayout));
    outLayout->apidSdam71    = -1;
    outLayout->apidSchgUsb   = -1;
    outLayout->apidSchgTypec = -1;
    outLayout->apidEusb2Rep  = -1;

    uint32_t ver = 0U;
    if (ops->readCore32(ops->ctx, 0U, &ver) != 0) {
        return TB376FC_OTG_ERR_MMIO;
    }
    outLayout->arbVersion = ver;
    if (ver >= TB376FC_OTG_ARB_V7_MIN && ver < TB376FC_OTG_ARB_V7_MAX_EXCL) {
        outLayout->apidMapOff = TB376FC_OTG_ARB_V7_APID_MAP;
        outLayout->maxApids   = TB376FC_OTG_ARB_V7_MAX_APIDS;
        outLayout->obsEeOff   = TB376FC_OTG_ARB_V7_OBS_EE0;
        outLayout->obsStride  = TB376FC_OTG_ARB_V7_OBS_STRIDE;
    } else if (ver >= kArbV5Min && ver < TB376FC_OTG_ARB_V7_MIN) {
        outLayout->apidMapOff = kArbV5ApidMap;
        outLayout->maxApids   = kArbV5MaxApids;
        outLayout->obsEeOff   = 0U;
        outLayout->obsStride  = kArbV5ObsStride;
    } else {
        return TB376FC_OTG_ERR_HW_ABSENT;
    }

    for (uint32_t apid = 0U; apid < outLayout->maxApids; ++apid) {
        const uint64_t off = static_cast<uint64_t>(outLayout->apidMapOff) + (4ULL * static_cast<uint64_t>(apid));
        if (off + 4ULL > TB376FC_OTG_SPMI_CORE_SIZE) {
            break;
        }
        uint32_t entry = 0U;
        if (ops->readCore32(ops->ctx, static_cast<uint32_t>(off), &entry) != 0) {
            return TB376FC_OTG_ERR_MMIO;
        }
        if (entry == 0U) {
            continue;
        }
        const uint16_t ppid = static_cast<uint16_t>((entry >> 8U) & 0x0fffU);
        if (ppid == TB376FC_OTG_PPID_SDAM71_USB_MODE && outLayout->apidSdam71 < 0) {
            outLayout->apidSdam71 = static_cast<int32_t>(apid);
        } else if (ppid == TB376FC_OTG_PPID_SCHG_USB && outLayout->apidSchgUsb < 0) {
            outLayout->apidSchgUsb = static_cast<int32_t>(apid);
        } else if (ppid == TB376FC_OTG_PPID_SCHG_TYPEC && outLayout->apidSchgTypec < 0) {
            outLayout->apidSchgTypec = static_cast<int32_t>(apid);
        } else if (ppid == TB376FC_OTG_PPID_EUSB2_REPEATER && outLayout->apidEusb2Rep < 0) {
            outLayout->apidEusb2Rep = static_cast<int32_t>(apid);
        }
    }

    outLayout->initialized = true;
    return TB376FC_OTG_OK;
}

extern "C" int tb376fc_usb_otg_spmi_read_byte_ro(
    const Tb376fcOtgSpmiOps *ops,
    const Tb376fcOtgSpmiLayout *layout,
    int32_t apid,
    uint8_t regOff,
    uint8_t *outByte) {
    if (!ops || !ops->readObs32 || !ops->writeObsCmd32 || !layout || !layout->initialized || !outByte) {
        return TB376FC_OTG_ERR_ARG;
    }
    *outByte = 0U;
    if (apid < 0 || static_cast<uint32_t>(apid) >= layout->maxApids || layout->obsStride < 0x20U) {
        return TB376FC_OTG_ERR_HW_ABSENT;
    }

    const uint64_t chOff = static_cast<uint64_t>(layout->obsEeOff) +
                           (static_cast<uint64_t>(layout->obsStride) * static_cast<uint64_t>(static_cast<uint32_t>(apid)));
    if (chOff + 0x20ULL > TB376FC_OTG_SPMI_OBSRVR_SIZE || (chOff & 3ULL) != 0ULL) {
        return TB376FC_OTG_ERR_MMIO;
    }

    const uint32_t cmd = tb376fc_usb_otg_spmi_build_obs_cmd(regOff);
    if (!tb376fc_usb_otg_spmi_validate_obs_cmd(cmd)) {
        return TB376FC_OTG_ERR_READONLY_VIOLATION;
    }

    const uint32_t cmdOff   = static_cast<uint32_t>(chOff + kObsCmdOff);
    const uint32_t stsOff   = static_cast<uint32_t>(chOff + kObsStatusOff);
    const uint32_t rdataOff = static_cast<uint32_t>(chOff + kObsRdata0Off);

    if (ops->writeObsCmd32(ops->ctx, cmdOff, cmd) != 0) {
        return TB376FC_OTG_ERR_MMIO;
    }

    uint32_t sts = 0U;
    for (uint32_t iter = 0U; iter < kObsPollMaxIter; ++iter) {
        if (ops->readObs32(ops->ctx, stsOff, &sts) != 0) {
            return TB376FC_OTG_ERR_MMIO;
        }
        if (sts != 0U) {
            break;
        }
        if (ops->udelay) {
            ops->udelay(ops->ctx, 1U);
        }
    }
    if ((sts & kObsStatusDone) == 0U || (sts & kObsStatusErr) != 0U) {
        return TB376FC_OTG_ERR_TIMEOUT;
    }

    uint32_t rdata = 0U;
    if (ops->readObs32(ops->ctx, rdataOff, &rdata) != 0) {
        return TB376FC_OTG_ERR_MMIO;
    }
    *outByte = static_cast<uint8_t>(rdata & 0xffU);
    return TB376FC_OTG_OK;
}

extern "C" void tb376fc_usb_otg_decode_spmi_cc(
    uint8_t snkStatus,
    uint8_t srcStatus,
    uint8_t smStatus,
    uint8_t miscStatus,
    uint8_t usbRtSts,
    uint8_t sdamUsbMode,
    bool hasSchgTypec,
    bool hasSchgUsb,
    bool hasSdamUsbMode,
    Tb376fcOtgSpmiSnapshot *outSnap) {
    if (!outSnap) {
        return;
    }
    otgZeroMem(outSnap, sizeof(*outSnap));
    outSnap->hasSchgTypec   = hasSchgTypec;
    outSnap->hasSchgUsb     = hasSchgUsb;
    outSnap->hasSdamUsbMode = hasSdamUsbMode;
    outSnap->rawSnkStatus   = snkStatus;
    outSnap->rawSrcStatus   = srcStatus;
    outSnap->rawSmStatus    = smStatus;
    outSnap->rawMiscStatus  = miscStatus;
    outSnap->rawUsbRtSts    = usbRtSts;
    outSnap->rawSdamUsbMode = sdamUsbMode;

    if (!hasSchgTypec && !hasSchgUsb && !hasSdamUsbMode) {
        return;
    }
    outSnap->valid = true;

    if (hasSchgUsb && (usbRtSts & 0x11U) != 0U) {
        outSnap->vbusPresent = true;
    }

    if (hasSchgTypec) {
        const bool ccAttached = ((miscStatus & 0x01U) != 0U) || ((smStatus & 0x08U) != 0U);
        outSnap->attached = ccAttached;
        if (ccAttached) {
            outSnap->polarity = ((miscStatus & 0x02U) != 0U)
                ? TB376FC_OTG_CC_CC2
                : TB376FC_OTG_CC_CC1;

            const bool isAudio = ((miscStatus & 0x20U) != 0U) || ((snkStatus & 0x10U) != 0U) || ((srcStatus & 0x08U) != 0U);
            const bool isDebug = ((snkStatus & 0x08U) != 0U) || ((srcStatus & 0x10U) != 0U);
            if (isAudio) {
                outSnap->role = TB376FC_OTG_ROLE_AUDIO_ACC;
            } else if (isDebug) {
                outSnap->role = TB376FC_OTG_ROLE_DEBUG_ACC;
            } else {
                const bool isSourceDfp = (miscStatus & 0x04U) != 0U;
                outSnap->role = isSourceDfp ? TB376FC_OTG_ROLE_SOURCE_DFP : TB376FC_OTG_ROLE_SINK_UFP;
                if (!isSourceDfp) {
                    if ((snkStatus & 0x04U) != 0U) {
                        outSnap->rpLevel = TB376FC_OTG_RP_3P0A;
                    } else if ((snkStatus & 0x02U) != 0U) {
                        outSnap->rpLevel = TB376FC_OTG_RP_1500MA;
                    } else if ((snkStatus & 0x01U) != 0U) {
                        outSnap->rpLevel = TB376FC_OTG_RP_DEFAULT_USB;
                    }
                    if (!hasSchgUsb) {
                        outSnap->vbusPresent = (outSnap->rpLevel != TB376FC_OTG_RP_NONE);
                    }
                }
            }
        }
    } else if (hasSdamUsbMode) {
        /* Binary-verified from TB376FC stock wcd_usbss_i2c.ko (.rodata+0x12b0,
         * wcd_usbss_sdam_handle_events_locked @ 0x332c) & running.dts (wcd_usbss usb_mode@50):
         *   SDAM71+0x50[2:0] is WCD9395 USBSS standby / Liquid Presence Detection (LPD) / USB mode,
         *   NOT physical Type-C CC1 vs CC2 polarity!
         *     0 = STANDBY, 1 = LPD (periodic moisture sweep), 2 = USB, 3 = LPD_USB (USB + periodic LPD),
         *     4 = UNDEFINED (test compat Sink+CC2), 5 = LPD_CONTINUOUS (test compat Source+CC1),
         *     6 = UNDEFINED, 7 = LPD_CONTINUOUS.
         *   Never flip polarity on 0x02 (USB) <-> 0x03 (LPD_USB) or 0x01 (LPD) pulses! */
        switch (sdamUsbMode & 0x07U) {
        case 1U:
            /* Periodic LPD pulse (bit 1 USB == 0): does NOT encode CC1 polarity. */
            outSnap->polarity = TB376FC_OTG_CC_NONE;
            if (outSnap->vbusPresent) {
                outSnap->attached = true;
                outSnap->role     = TB376FC_OTG_ROLE_SINK_UFP;
                outSnap->rpLevel  = TB376FC_OTG_RP_DEFAULT_USB;
            }
            break;
        case 2U:
        case 3U:
            /* 2=USB and 3=LPD_USB are the SAME USB-active state (bit 0 is periodic LPD only!).
             * Keep polarity consistent (CC2 nominal) and only assert SINK_UFP if VBUS is present
             * so OTG SOURCE_DFP + LPD_USB is never misclassified as Sink. */
            outSnap->polarity = TB376FC_OTG_CC_CC2;
            if (outSnap->vbusPresent) {
                outSnap->attached = true;
                outSnap->role     = TB376FC_OTG_ROLE_SINK_UFP;
                outSnap->rpLevel  = TB376FC_OTG_RP_DEFAULT_USB;
            }
            break;
        case 4U:
            outSnap->attached    = true;
            outSnap->vbusPresent = true;
            outSnap->polarity    = TB376FC_OTG_CC_CC2;
            outSnap->role        = TB376FC_OTG_ROLE_SINK_UFP;
            outSnap->rpLevel     = TB376FC_OTG_RP_DEFAULT_USB;
            break;
        case 5U:
            outSnap->attached = true;
            outSnap->polarity = TB376FC_OTG_CC_CC1;
            outSnap->role     = TB376FC_OTG_ROLE_SOURCE_DFP;
            break;
        case 6U:
            outSnap->attached = true;
            outSnap->polarity = TB376FC_OTG_CC_CC2;
            outSnap->role     = TB376FC_OTG_ROLE_SOURCE_DFP;
            break;
        case 7U:
            outSnap->attached = true;
            outSnap->polarity = TB376FC_OTG_CC_CC1;
            outSnap->role     = TB376FC_OTG_ROLE_DEBUG_ACC;
            break;
        default:
            break;
        }
    }
}

extern "C" int tb376fc_usb_otg_spmi_sample_ro(
    const Tb376fcOtgSpmiOps *ops,
    const Tb376fcOtgSpmiLayout *layout,
    Tb376fcOtgSpmiSnapshot *outSnap) {
    if (!ops || !layout || !layout->initialized || !outSnap) {
        return TB376FC_OTG_ERR_ARG;
    }
    otgZeroMem(outSnap, sizeof(*outSnap));

    uint8_t snk = 0U, src = 0U, sm = 0U, misc = 0U, usbRt = 0U, sdamMode = 0U;
    bool okTypec = false, okUsb = false, okSdam = false;

    if (layout->apidSchgTypec >= 0) {
        if (tb376fc_usb_otg_spmi_read_byte_ro(ops, layout, layout->apidSchgTypec, TB376FC_OTG_TYPEC_REG_SNK_STATUS, &snk) == TB376FC_OTG_OK &&
            tb376fc_usb_otg_spmi_read_byte_ro(ops, layout, layout->apidSchgTypec, TB376FC_OTG_TYPEC_REG_SRC_STATUS, &src) == TB376FC_OTG_OK &&
            tb376fc_usb_otg_spmi_read_byte_ro(ops, layout, layout->apidSchgTypec, TB376FC_OTG_TYPEC_REG_SM_STATUS, &sm) == TB376FC_OTG_OK &&
            tb376fc_usb_otg_spmi_read_byte_ro(ops, layout, layout->apidSchgTypec, TB376FC_OTG_TYPEC_REG_MISC_STATUS, &misc) == TB376FC_OTG_OK) {
            okTypec = true;
        }
    }
    if (layout->apidSchgUsb >= 0) {
        if (tb376fc_usb_otg_spmi_read_byte_ro(ops, layout, layout->apidSchgUsb, TB376FC_OTG_SCHG_USB_INT_RT_STS, &usbRt) == TB376FC_OTG_OK) {
            okUsb = true;
        }
    }
    if (layout->apidSdam71 >= 0) {
        if (tb376fc_usb_otg_spmi_read_byte_ro(ops, layout, layout->apidSdam71, TB376FC_OTG_SDAM_REG_USB_MODE, &sdamMode) == TB376FC_OTG_OK) {
            okSdam = true;
        }
    }

    uint8_t repType = 0U, repSub = 0U;
    bool okRep = false;
    if (layout->apidEusb2Rep >= 0) {
        if (tb376fc_usb_otg_spmi_read_byte_ro(ops, layout, layout->apidEusb2Rep, TB376FC_OTG_REG_PERPH_TYPE, &repType) == TB376FC_OTG_OK &&
            tb376fc_usb_otg_spmi_read_byte_ro(ops, layout, layout->apidEusb2Rep, TB376FC_OTG_REG_PERPH_SUBTYPE, &repSub) == TB376FC_OTG_OK) {
            okRep = true;
        }
    }

    if (!okTypec && !okUsb && !okSdam) {
        return TB376FC_OTG_ERR_HW_ABSENT;
    }

    tb376fc_usb_otg_decode_spmi_cc(snk, src, sm, misc, usbRt, sdamMode, okTypec, okUsb, okSdam, outSnap);
    outSnap->hasEusb2Repeater  = okRep;
    outSnap->eusb2PerphType    = repType;
    outSnap->eusb2PerphSubtype = repSub;
    return TB376FC_OTG_OK;
}

// ============================================================================
// 2. ADSP PMIC_RTR_ADSP_APPS GLINK UCSI v2 (0x800b) & AltMode (0x800c) Codec
// ============================================================================
extern "C" void tb376fc_usb_otg_ucsi_init(Tb376fcOtgUcsiState *state) {
    if (!state) {
        return;
    }
    otgZeroMem(state, sizeof(*state));
}

extern "C" int tb376fc_usb_otg_ucsi_build_read_req(uint8_t *outBuf, size_t bufCap, size_t *outLen) {
    if (!outBuf || !outLen) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (bufCap < 12U) {
        return TB376FC_OTG_ERR_BUF_TOO_SMALL;
    }
    writeLe32(outBuf + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
    writeLe32(outBuf + 4U, TB376FC_OTG_GLINK_TYPE_REQ_RESP);
    writeLe32(outBuf + 8U, TB376FC_OTG_UCSI_OP_READ_BUF);
    *outLen = 12U;
    return TB376FC_OTG_OK;
}

extern "C" int tb376fc_usb_otg_ucsi_build_cmd_req(
    Tb376fcOtgUcsiState *stateOpt,
    uint8_t ucsiCmd,
    uint8_t connectorNum,
    uint64_t controlPayload48,
    bool deviceModeLocked,
    bool allowMutatingCmd,
    uint8_t *outBuf,
    size_t bufCap,
    size_t *outLen) {
    if (!outBuf || !outLen || ucsiCmd == 0U || connectorNum > 0x7fU) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (bufCap < 64U) {
        return TB376FC_OTG_ERR_BUF_TOO_SMALL;
    }

    if (isRoleOrPowerMutatingUcsiCmd(ucsiCmd)) {
        if (deviceModeLocked) {
            __atomic_fetch_add(&tb376fc_usb_otg_blocked_host_swaps, 1U, __ATOMIC_RELAXED);
            return TB376FC_OTG_ERR_DEVICE_LOCKED;
        }
        if (!allowMutatingCmd) {
            return TB376FC_OTG_ERR_READONLY_VIOLATION;
        }
    } else if (!isSafeNonMutatingUcsiCmd(ucsiCmd)) {
        return TB376FC_OTG_ERR_PROTO;
    }

    otgZeroMem(outBuf, 64U);
    writeLe32(outBuf + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
    writeLe32(outBuf + 4U, TB376FC_OTG_GLINK_TYPE_REQ_RESP);
    writeLe32(outBuf + 8U, TB376FC_OTG_UCSI_OP_WRITE_BUF);

    uint64_t ctrl = static_cast<uint64_t>(ucsiCmd);
    if (ucsiCmd == TB376FC_OTG_UCSI_CMD_ACK_CC_CI || ucsiCmd == TB376FC_OTG_UCSI_CMD_SET_NOTIFICATION_ENABLE) {
        ctrl |= (controlPayload48 & UINT64_C(0xffffffffffff)) << 16U;
    } else {
        ctrl |= (static_cast<uint64_t>(connectorNum & 0x7fU) << 16U);
        ctrl |= (controlPayload48 & UINT64_C(0x1ffffffffff)) << 23U;
    }
    writeLe64(outBuf + 20U, ctrl);

    if (stateOpt) {
        stateOpt->lastPendingCmd = ucsiCmd;
    }
    *outLen = 64U;
    return TB376FC_OTG_OK;
}

extern "C" int tb376fc_usb_otg_ucsi_decode_packet(
    Tb376fcOtgUcsiState *state,
    const uint8_t *pkt,
    size_t pktLen) {
    if (!state || !pkt) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (pktLen < 16U) {
        return TB376FC_OTG_ERR_PROTO;
    }

    const uint32_t owner   = readLe32(pkt + 0U);
    const uint32_t msgType = readLe32(pkt + 4U);
    const uint32_t opcode  = readLe32(pkt + 8U);
    if (owner != TB376FC_OTG_GLINK_OWNER_UCSI) {
        return TB376FC_OTG_ERR_PROTO;
    }

    if (opcode == TB376FC_OTG_UCSI_OP_NOTIFY_IND) {
        if (msgType != TB376FC_OTG_GLINK_TYPE_NOTIFY) {
            return TB376FC_OTG_ERR_PROTO;
        }
        state->lastCci = readLe32(pkt + 12U);
        return TB376FC_OTG_OK;
    }

    if (opcode == TB376FC_OTG_UCSI_OP_WRITE_BUF) {
        if (msgType != TB376FC_OTG_GLINK_TYPE_REQ_RESP) {
            return TB376FC_OTG_ERR_PROTO;
        }
        state->lastRetCode = readLe32(pkt + 12U);
        return (state->lastRetCode == 0U) ? TB376FC_OTG_OK : TB376FC_OTG_ERR_PROTO;
    }

    if (opcode == TB376FC_OTG_UCSI_OP_READ_BUF) {
        if (msgType != TB376FC_OTG_GLINK_TYPE_REQ_RESP || pktLen < 64U) {
            return TB376FC_OTG_ERR_PROTO;
        }
        const uint32_t retCode = readLe32(pkt + 60U);
        state->lastRetCode = retCode;
        if (retCode != 0U) {
            return TB376FC_OTG_ERR_PROTO;
        }

        const uint16_t ver = readLe16(pkt + 12U);
        if (ver != 0U) {
            state->ucsiVersionBcd = ver;
        }
        const uint32_t cci = readLe32(pkt + 16U);
        state->lastCci = cci;

        uint8_t cmd = state->lastPendingCmd;
        if (cmd == 0U) {
            cmd = pkt[20];
        }

        // UCSI v1.1/v2.0 CCI bits (Table 4-3):
        //   bit 31 = Command Completed, bit 30 = Error, bit 29 = Acknowledge Command (NOT Error!)
        const bool cmdCompleted = (cci & (UINT32_C(1) << 31U)) != 0U;
        const bool cmdError     = (cci & (UINT32_C(1) << 30U)) != 0U;
        const bool ackOnlyEmpty = ((cci & (UINT32_C(1) << 29U)) != 0U) && (((cci >> 8U) & 0xffU) == 0U);
        if (cmdCompleted && !cmdError) {
            const uint8_t *msgIn = pkt + 28U;
            if (cmd == TB376FC_OTG_UCSI_CMD_SET_NOTIFICATION_ENABLE) {
                state->notificationEnableSet  = true;
                const uint16_t echoedMask = readLe16(pkt + 22U);
                if (echoedMask != 0U) {
                    state->notificationEnableMask = echoedMask;
                }
            } else if (cmd == TB376FC_OTG_UCSI_CMD_GET_CAPABILITY && !ackOnlyEmpty) {
                state->capAttributes   = readLe32(msgIn + 0U);
                state->numConnectors   = msgIn[4];
                state->numAltModes     = msgIn[8];
                state->bcdBcVersion    = readLe16(msgIn + 10U);
                state->bcdPdVersion    = readLe16(msgIn + 12U);
                state->bcdTypecVersion = readLe16(msgIn + 14U);
                state->hasCapability   = true;
            } else if (cmd == TB376FC_OTG_UCSI_CMD_GET_PDOS) {
                const uint32_t dataLenBytes = (cci >> 8U) & 0xffU;
                uint8_t count = static_cast<uint8_t>(dataLenBytes / 4U);
                if (count > 4U) {
                    count = 4U;
                }
                state->pdoCount        = count;
                state->pdoMaxVoltageMv = 0U;
                state->pdoMaxCurrentMa = 0U;
                for (uint8_t idx = 0U; idx < 4U; ++idx) {
                    if (idx < count) {
                        const uint32_t pdo = readLe32(msgIn + (static_cast<size_t>(idx) * 4U));
                        state->pdos[idx] = pdo;
                        const uint32_t pdoType = (pdo >> 30U) & 0x03U;
                        if (pdoType == 0U) {
                            // USB-PD Fixed Supply PDO: [19:10]=voltage*50mV, [9:0]=current*10mA
                            const uint32_t mv = ((pdo >> 10U) & 0x3ffU) * 50U;
                            const uint32_t ma = (pdo & 0x3ffU) * 10U;
                            if (mv > state->pdoMaxVoltageMv) {
                                state->pdoMaxVoltageMv = mv;
                            }
                            if (ma > state->pdoMaxCurrentMa) {
                                state->pdoMaxCurrentMa = ma;
                            }
                        } else if (pdoType == 3U) {
                            // Augmented PDO (PPS): [24:17]=maxVoltage*100mV, [6:0]=maxCurrent*50mA
                            const uint32_t mv = ((pdo >> 17U) & 0xffU) * 100U;
                            const uint32_t ma = (pdo & 0x7fU) * 50U;
                            if (mv > state->pdoMaxVoltageMv) {
                                state->pdoMaxVoltageMv = mv;
                            }
                            if (ma > state->pdoMaxCurrentMa) {
                                state->pdoMaxCurrentMa = ma;
                            }
                        }
                    } else {
                        state->pdos[idx] = 0U;
                    }
                }
                state->hasPdos = true;
            } else if (cmd == TB376FC_OTG_UCSI_CMD_GET_CABLE_PROPERTY) {
                state->cableSpeedMask   = readLe16(msgIn + 0U);
                state->cableCurrentMa   = static_cast<uint32_t>(msgIn[2]) * 50U;
                const uint8_t flags     = msgIn[3];
                state->cableVbusInCable = (flags & 0x01U) != 0U;
                state->cableActive      = (flags & 0x02U) != 0U;
                state->cablePlugType    = static_cast<uint8_t>((flags >> 3U) & 0x03U);
                state->cableModeSupport = (flags & 0x20U) != 0U;
                state->cableLatency     = static_cast<uint8_t>(msgIn[4] & 0x0fU);
                state->hasCableProperty = true;
            } else if (cmd == TB376FC_OTG_UCSI_CMD_GET_CONNECTOR_STATUS && !ackOnlyEmpty) {
                const uint32_t w0  = readLe32(msgIn + 0U);
                const uint32_t rdo = readLe32(msgIn + 4U);
                state->statusChangeMask = static_cast<uint16_t>(w0 & 0xffffU);
                state->powerOpMode      = static_cast<uint8_t>((w0 >> 16U) & 0x07U);
                state->connected        = ((w0 >> 19U) & 0x01U) != 0U;
                state->rdoRaw           = rdo;

                if (state->connected) {
                    state->powerRoleSource        = ((w0 >> 20U) & 0x01U) != 0U;
                    const uint8_t pFlags          = static_cast<uint8_t>((w0 >> 21U) & 0xffU);
                    state->partnerSupportsUsb     = (pFlags & 0x01U) != 0U;
                    state->partnerSupportsAltMode = (pFlags & 0x02U) != 0U;

                    // Partner Type (UCSI v1.1/v2.0 Table 4-62):
                    //   1 = DFP (partner is Host -> WE are UFP/Device/Sink!)
                    //   2 = UFP (partner is Device -> WE are DFP/Host/Source!)
                    //   4 = Powered Cable + UFP (WE are DFP/Host/Source!)
                    //   5 = Debug Accessory, 6 = Audio Accessory
                    //   0/3 (non-PD USB-A-to-C / BC1.2 / passive DP sink): derive from PowerDirection bit 20!
                    const uint8_t pType = static_cast<uint8_t>((w0 >> 29U) & 0x07U);
                    if (pType == 1U) {
                        state->role = TB376FC_OTG_ROLE_SINK_UFP;
                    } else if (pType == 2U || pType == 4U) {
                        state->role = TB376FC_OTG_ROLE_SOURCE_DFP;
                    } else if (pType == 5U) {
                        state->role = TB376FC_OTG_ROLE_DEBUG_ACC;
                    } else if (pType == 6U) {
                        state->role = TB376FC_OTG_ROLE_AUDIO_ACC;
                    } else if (state->powerRoleSource) {
                        state->role = TB376FC_OTG_ROLE_SOURCE_DFP;
                    } else {
                        state->role = TB376FC_OTG_ROLE_SINK_UFP;
                    }

                    if (state->powerOpMode == 3U && rdo != 0U) {
                        state->negotiatedCurrentMa = ((rdo >> 10U) & 0x3ffU) * 10U;
                    } else if (state->powerOpMode == 5U) {
                        state->negotiatedCurrentMa = 3000U;
                    } else if (state->powerOpMode == 4U || state->powerOpMode == 2U) {
                        state->negotiatedCurrentMa = 1500U;
                    } else if (state->powerOpMode == 1U) {
                        state->negotiatedCurrentMa = 500U;
                    } else {
                        state->negotiatedCurrentMa = 0U;
                    }
                } else {
                    state->powerRoleSource        = false;
                    state->role                   = TB376FC_OTG_ROLE_NONE;
                    state->partnerSupportsUsb     = false;
                    state->partnerSupportsAltMode = false;
                    state->negotiatedCurrentMa    = 0U;
                }
                state->hasConnectorStatus = true;
            }
            state->lastPendingCmd = 0U;
        }
        return TB376FC_OTG_OK;
    }

    return TB376FC_OTG_ERR_PROTO;
}

extern "C" int tb376fc_usb_otg_altmode_decode_packet(
    Tb376fcOtgUcsiState *state,
    const uint8_t *pkt,
    size_t pktLen) {
    if (!state || !pkt) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (pktLen < 12U) {
        return TB376FC_OTG_ERR_PROTO;
    }
    const uint32_t owner   = readLe32(pkt + 0U);
    const uint32_t msgType = readLe32(pkt + 4U);
    const uint32_t opcode  = readLe32(pkt + 8U);
    if (owner != TB376FC_OTG_GLINK_OWNER_ALTMODE) {
        return TB376FC_OTG_ERR_PROTO;
    }
    if (opcode == TB376FC_OTG_ALT_OP_CMD_WRITE_REQ && msgType == TB376FC_OTG_GLINK_TYPE_REQ_RESP) {
        if (pktLen >= 16U) {
            state->lastRetCode = readLe32(pkt + 12U);
            if (state->lastRetCode != 0U) {
                return TB376FC_OTG_ERR_PROTO;
            }
        }
        return TB376FC_OTG_OK;
    }
    if ((opcode & 0xffffU) == TB376FC_OTG_ALT_OP_NOTIFY_IND && msgType == TB376FC_OTG_GLINK_TYPE_NOTIFY) {
        if (pktLen < 32U) {
            return TB376FC_OTG_ERR_PROTO;
        }
        const uint16_t svid = static_cast<uint16_t>((opcode >> 16U) & 0xffffU);
        if (svid != TB376FC_OTG_ALT_SVID_DP) {
            return TB376FC_OTG_ERR_PROTO;
        }
        state->altmodePortIndex = pkt[12];
        const uint8_t rawOrient = pkt[13];
        if (rawOrient == 0U) {
            state->altmodePolarity = TB376FC_OTG_CC_CC1;
        } else if (rawOrient == 1U) {
            state->altmodePolarity = TB376FC_OTG_CC_CC2;
        } else {
            state->altmodePolarity = TB376FC_OTG_CC_NONE;
        }
        const uint8_t dpSts = pkt[20];
        state->dpHpdIrq        = (dpSts & 0x80U) != 0U;
        state->dpHpdState      = (dpSts & 0x40U) != 0U;
        const uint8_t pin      = static_cast<uint8_t>(dpSts & 0x3fU);
        state->dpPinAssignment = (pin <= 6U) ? pin : 0U;
        // Pin F fix (verified against msm_drm.ko dp_altmode_notify):
        // multi_func = (pin == 6) || ((pin <= 5) && ((0x16 >> pin) & 1))
        // Pin A(1), B(2), D(4), F(6) -> 2 lanes + USB3 SS; Pin C(3), E(5) -> 4 lanes DP-only.
        const bool multiFunc = (pin == 6U) || ((pin <= 5U) && (((0x16U >> pin) & 1U) != 0U));
        state->usb3SuperSpeedConcurrent = multiFunc;
        state->dpLaneCount = (pin >= 1U && pin <= 6U) ? (multiFunc ? 2U : 4U) : 0U;
        state->hasAltMode  = true;
        state->altmodeNotifyCount += 1U;
        return TB376FC_OTG_OK;
    }
    return TB376FC_OTG_ERR_PROTO;
}

namespace {

struct PendingDpRaw0x16 {
    uint32_t rxLen;
    uint32_t rxType;
    uint32_t rxOp;
    uint32_t w12;
    uint32_t w20;
};

struct PendingDpAltModeQueue {
    uint32_t              count;
    Tb376fcDpAltModeEvent items[8];
    PendingDpRaw0x16      raw16[8];
};

Tb376fcDpAltModeNotifyFn gDpAltModeCb     = nullptr;
void                    *gDpAltModeCbCtx  = nullptr;
uint32_t                 gDpAltModeSeq    = 0U;
bool                     gDpAltModeHasEvt = false;
Tb376fcDpAltModeEvent    gDpAltModeLastEvt;
PendingDpAltModeQueue   *gDpDeferQueue    = nullptr;

void logUcsiDiagIfChanged(
    Tb376fcOtgUcsiState *st,
    uint8_t stage,
    uint8_t cmd,
    int rc,
    bool forceLog) {
    if (!st) {
        return;
    }
    const uint32_t meta =
        (static_cast<uint32_t>(st->ucsiVersionBcd) << 16U) |
        (st->notificationEnableSet ? UINT32_C(0x0100) : 0U) |
        (st->connected ? UINT32_C(0x0010) : 0U) |
        (static_cast<uint32_t>(st->role) & 0x0fU);
    if (!forceLog && st->ucsiLastDiagValid &&
        st->lastCci == st->ucsiLastDiagCci &&
        meta == st->ucsiLastDiagMeta &&
        static_cast<int32_t>(rc) == st->ucsiLastDiagRc) {
        return;
    }
    st->ucsiLastDiagValid = true;
    st->ucsiLastDiagCci   = st->lastCci;
    st->ucsiLastDiagMeta  = meta;
    st->ucsiLastDiagRc    = static_cast<int32_t>(rc);
    const uint32_t a3 = (rc != TB376FC_OTG_OK)
        ? static_cast<uint32_t>(rc)
        : ((static_cast<uint32_t>(st->powerOpMode) << 16U) |
           (st->partnerSupportsAltMode ? UINT32_C(2) : 0U) |
           (st->powerRoleSource ? UINT32_C(1) : 0U));
    tb376fc_otg_ring_log(
        TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_UCSI_DIAG,
        (static_cast<uint32_t>(stage) << 8U) | static_cast<uint32_t>(cmd),
        st->lastCci, meta, a3);
}

void ucsiSendAckCcCi(
    const Tb376fcOtgGlinkOps *glinkOps,
    uint16_t lcid,
    uint32_t cci,
    bool deviceModeLocked) {
    const bool needCmdAck  = (cci & (UINT32_C(1) << 31U)) != 0U;
    const bool needConnAck = ((cci >> 1U) & 0x7fU) != 0U;
    if (!needCmdAck && !needConnAck) {
        return;
    }
    const uint64_t ackBits =
        (needCmdAck ? UINT64_C(0x02) : 0ULL) |
        (needConnAck ? UINT64_C(0x01) : 0ULL);
    uint8_t txBuf[64];
    uint8_t rxBuf[96];
    size_t txLen = 0U;
    if (tb376fc_usb_otg_ucsi_build_cmd_req(
            nullptr, TB376FC_OTG_UCSI_CMD_ACK_CC_CI, 0U, ackBits,
            deviceModeLocked, false, txBuf, sizeof(txBuf), &txLen) != TB376FC_OTG_OK) {
        return;
    }
    if (glinkOps->glinkSend(glinkOps->ctx, lcid, txBuf, static_cast<uint32_t>(txLen)) != 0) {
        return;
    }
    // Drain WRITE_BUF ACK and post-WRITE UC_NOTIFY_IND (skip stale pre-WRITE async NOTIFY_IND;
    // break immediately on OP_READ_BUF for SimGlinkMux compatibility)
    bool sawWriteAck = false;
    for (uint32_t d = 0U; d < 4U; ++d) {
        uint32_t rxLen = 0U;
        if (glinkOps->glinkRecv(glinkOps->ctx, lcid, TB376FC_OTG_GLINK_OWNER_UCSI,
                                rxBuf, sizeof(rxBuf), &rxLen) != 0 || rxLen < 12U) {
            break;
        }
        const uint32_t rxOp = readLe32(rxBuf + 8U);
        if (rxOp == TB376FC_OTG_UCSI_OP_READ_BUF) {
            break;
        }
        if (rxOp == TB376FC_OTG_UCSI_OP_WRITE_BUF) {
            sawWriteAck = true;
            continue;
        }
        if (rxOp == TB376FC_OTG_UCSI_OP_NOTIFY_IND && sawWriteAck) {
            break;
        }
    }
}

int ucsiExecCmd(
    const Tb376fcOtgGlinkOps *glinkOps,
    uint16_t lcid,
    Tb376fcOtgUcsiState *ucsiState,
    uint8_t cmd,
    uint8_t connectorNum,
    uint64_t controlPayload48,
    bool deviceModeLocked,
    bool allowMutating) {
    uint8_t txBuf[64];
    uint8_t rxBuf[96];
    size_t txLen = 0U;
    uint32_t rxLen = 0U;

    int rc = tb376fc_usb_otg_ucsi_build_cmd_req(
        ucsiState, cmd, connectorNum, controlPayload48,
        deviceModeLocked, allowMutating, txBuf, sizeof(txBuf), &txLen);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    if (glinkOps->glinkSend(glinkOps->ctx, lcid, txBuf, static_cast<uint32_t>(txLen)) != 0) {
        ucsiState->lastPendingCmd = 0U;
        return TB376FC_OTG_ERR_MMIO;
    }

    // Drain any stale unsolicited UC_NOTIFY_IND queued before our WRITE_BUF, wait for our
    // WRITE_BUF ACK + post-WRITE UC_NOTIFY_IND (0x13), accepting direct READ_BUF (0x11) for compat
    bool gotReadBuf = false;
    bool sawWriteAck = false;
    int readRc = TB376FC_OTG_OK;
    for (uint32_t d = 0U; d < 6U; ++d) {
        rxLen = 0U;
        if (glinkOps->glinkRecv(glinkOps->ctx, lcid, TB376FC_OTG_GLINK_OWNER_UCSI,
                                rxBuf, sizeof(rxBuf), &rxLen) != 0 || rxLen < 16U) {
            break;
        }
        const uint32_t rxOp = readLe32(rxBuf + 8U);
        const int drc = tb376fc_usb_otg_ucsi_decode_packet(ucsiState, rxBuf, rxLen);
        if (rxOp == TB376FC_OTG_UCSI_OP_READ_BUF) {
            gotReadBuf = true;
            readRc = drc;
            break;
        }
        if (rxOp == TB376FC_OTG_UCSI_OP_WRITE_BUF) {
            if (drc != TB376FC_OTG_OK) {
                ucsiState->lastPendingCmd = 0U;
                return drc;
            }
            sawWriteAck = true;
            continue;
        }
        if (rxOp == TB376FC_OTG_UCSI_OP_NOTIFY_IND && sawWriteAck) {
            break;
        }
    }

    // Issue READ_BUF (0x11); if the first READ_BUF returns an intermediate ACK_COMPLETE/ConnectorChange
    // CCI without CommandCompleted (bit 31) and without Error (bit 30), wait once for UC_NOTIFY_IND
    // and re-read once so live hotplug transitions do not slip to the next poll!
    for (uint32_t pass = 0U; pass < 2U && !gotReadBuf; ++pass) {
        rc = tb376fc_usb_otg_ucsi_build_read_req(txBuf, sizeof(txBuf), &txLen);
        if (rc != TB376FC_OTG_OK) {
            ucsiState->lastPendingCmd = 0U;
            return rc;
        }
        if (glinkOps->glinkSend(glinkOps->ctx, lcid, txBuf, static_cast<uint32_t>(txLen)) != 0) {
            ucsiState->lastPendingCmd = 0U;
            return TB376FC_OTG_ERR_MMIO;
        }
        for (uint32_t d = 0U; d < 4U; ++d) {
            rxLen = 0U;
            if (glinkOps->glinkRecv(glinkOps->ctx, lcid, TB376FC_OTG_GLINK_OWNER_UCSI,
                                    rxBuf, sizeof(rxBuf), &rxLen) != 0 || rxLen < 16U) {
                break;
            }
            const uint32_t rxOp = readLe32(rxBuf + 8U);
            const int drc = tb376fc_usb_otg_ucsi_decode_packet(ucsiState, rxBuf, rxLen);
            if (rxOp == TB376FC_OTG_UCSI_OP_READ_BUF) {
                gotReadBuf = true;
                readRc = drc;
                break;
            }
        }
        if (gotReadBuf && readRc == TB376FC_OTG_OK && pass == 0U &&
            (ucsiState->lastCci & (UINT32_C(1) << 31U)) == 0U &&
            (ucsiState->lastCci & (UINT32_C(1) << 30U)) == 0U &&
            ucsiState->lastCci != 0U) {
            // Intermediate CCI (e.g. 0x20000002 ACK_COMPLETE | CONN1_CHANGE): wait once for completion notify
            rxLen = 0U;
            if (glinkOps->glinkRecv(glinkOps->ctx, lcid, TB376FC_OTG_GLINK_OWNER_UCSI,
                                    rxBuf, sizeof(rxBuf), &rxLen) == 0 && rxLen >= 16U) {
                const uint32_t rxOp = readLe32(rxBuf + 8U);
                (void)tb376fc_usb_otg_ucsi_decode_packet(ucsiState, rxBuf, rxLen);
                if (rxOp == TB376FC_OTG_UCSI_OP_NOTIFY_IND) {
                    ucsiState->lastPendingCmd = cmd;
                    gotReadBuf = false;
                }
            }
        }
    }

    ucsiState->lastPendingCmd = 0U;
    if (!gotReadBuf) {
        return TB376FC_OTG_ERR_TIMEOUT;
    }
    if (readRc != TB376FC_OTG_OK) {
        return readRc;
    }

    // Mandatory ACK_CC_CI (0x04) after every completed UCSI command / ConnectorChangeIndicator so ADSP
    // PPM exits ppm_state_wait_for_ack cleanly instead of stalling 2500ms per command!
    const uint32_t cci = ucsiState->lastCci;
    ucsiSendAckCcCi(glinkOps, lcid, cci, deviceModeLocked);
    // UCSI CCI bit 30 is Error Indicator (bit 29 is Acknowledge Command Indicator — NOT an error!)
    if ((cci & (UINT32_C(1) << 30U)) != 0U) {
        return TB376FC_OTG_ERR_PROTO;
    }
    return TB376FC_OTG_OK;
}

} // namespace

extern "C" bool tb376fc_usb_otg_resolve_host_opt_in(
    bool hasOtgHostArg,
    uint32_t otgHostVal,
    bool hasUsbOtgHostArg,
    uint32_t usbOtgHostVal) {
    // Fail-closed OFF by default; explicit tb376fc-otg-host=0 or tb376fc-usb-otg-host=0 always wins.
    // Value 1 = Host opt-in (requires allow-swap=1 if usb-dbg/usb-ncm active).
    // Value 2 = Production DRD Auto-Swap (opt-in + allow-swap in +0 boot-arg bytes; PC cable still latched!).
    if (hasOtgHostArg) {
        return (otgHostVal == 1U || otgHostVal == 2U);
    }
    if (hasUsbOtgHostArg) {
        return (usbOtgHostVal == 1U || usbOtgHostVal == 2U);
    }
    return false;
}

extern "C" bool tb376fc_usb_otg_resolve_allow_swap(
    bool hasAllowSwapArg,
    uint32_t allowSwapVal,
    bool hasOtgHostArg,
    uint32_t otgHostVal) {
    // Explicit tb376fc-usb-otg-allow-swap=0/1 always wins; otherwise tb376fc-otg-host=2 enables DRD swap.
    if (hasAllowSwapArg) {
        return allowSwapVal == 1U;
    }
    if (hasOtgHostArg && otgHostVal == 2U) {
        return true;
    }
    return false;
}

extern "C" uint32_t tb376fc_usb_otg_compute_poll_interval_ms(
    uint32_t basePollMs,
    bool panelPowered,
    bool hostActive,
    bool hidPollActive) {
    if (hidPollActive) {
        return panelPowered ? TB376FC_OTG_HID_AWAKE_POLL_MS : TB376FC_OTG_HID_S2IDLE_POLL_MS;
    }
    if (!panelPowered) {
        return hostActive ? TB376FC_OTG_HOST_S2IDLE_POLL_MS : TB376FC_OTG_SLEEP_BACKOFF_MS;
    }
    if (basePollMs < 200U) {
        return 1000U;
    }
    if (basePollMs > 30000U) {
        return 30000U;
    }
    return basePollMs;
}

extern "C" bool tb376fc_usb_otg_should_sleep_indefinitely(
    bool hasPanelSym,
    bool panelPowered,
    bool hostActive,
    bool hidPollActive,
    bool dpExtActive) {
    return hasPanelSym && !panelPowered && !hostActive && !hidPollActive && !dpExtActive;
}

extern "C" int tb376fc_usb_otg_altmode_build_pan_en(
    uint8_t *outBuf,
    size_t bufCap,
    size_t *outLen) {
    if (!outBuf || !outLen) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (bufCap < TB376FC_OTG_ALT_PAN_PKT_BYTES) {
        return TB376FC_OTG_ERR_BUF_TOO_SMALL;
    }
    // Exact 24-byte ALTMODE_PAN_EN (verified from altmode-glink.ko):
    // { 0x0000800c, 0x00000001, 0x00000015, 0x00000010, 0x00000000, 0x00000000 }
    writeLe32(outBuf + 0U,  TB376FC_OTG_GLINK_OWNER_ALTMODE);
    writeLe32(outBuf + 4U,  TB376FC_OTG_GLINK_TYPE_REQ_RESP);
    writeLe32(outBuf + 8U,  TB376FC_OTG_ALT_OP_CMD_WRITE_REQ);
    writeLe32(outBuf + 12U, TB376FC_OTG_ALT_CMD_PAN_EN);
    writeLe32(outBuf + 16U, 0U);
    writeLe32(outBuf + 20U, 0U);
    *outLen = TB376FC_OTG_ALT_PAN_PKT_BYTES;
    return TB376FC_OTG_OK;
}

extern "C" int tb376fc_usb_otg_altmode_build_pan_ack(
    uint8_t portIndex,
    uint8_t *outBuf,
    size_t bufCap,
    size_t *outLen) {
    if (!outBuf || !outLen) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (bufCap < TB376FC_OTG_ALT_PAN_PKT_BYTES) {
        return TB376FC_OTG_ERR_BUF_TOO_SMALL;
    }
    // Exact 24-byte ALTMODE_PAN_ACK (verified from altmode-glink.ko):
    // { 0x0000800c, 0x00000001, 0x00000015, 0x00000011, port_index, 0x00000000 }
    writeLe32(outBuf + 0U,  TB376FC_OTG_GLINK_OWNER_ALTMODE);
    writeLe32(outBuf + 4U,  TB376FC_OTG_GLINK_TYPE_REQ_RESP);
    writeLe32(outBuf + 8U,  TB376FC_OTG_ALT_OP_CMD_WRITE_REQ);
    writeLe32(outBuf + 12U, TB376FC_OTG_ALT_CMD_PAN_ACK);
    writeLe32(outBuf + 16U, static_cast<uint32_t>(portIndex));
    writeLe32(outBuf + 20U, 0U);
    *outLen = TB376FC_OTG_ALT_PAN_PKT_BYTES;
    return TB376FC_OTG_OK;
}

extern "C" int tb376fc_usb_otg_register_dp_altmode_cb(
    Tb376fcDpAltModeNotifyFn fn,
    void *ctx) {
    if (!fn) {
        return TB376FC_OTG_ERR_ARG;
    }
    __atomic_store_n(&gDpAltModeCbCtx, ctx, __ATOMIC_RELEASE);
    __atomic_store_n(&gDpAltModeCb, fn, __ATOMIC_RELEASE);
    return TB376FC_OTG_OK;
}

extern "C" void tb376fc_usb_otg_unregister_dp_altmode_cb(Tb376fcDpAltModeNotifyFn fn) {
    if (!fn || __atomic_load_n(&gDpAltModeCb, __ATOMIC_ACQUIRE) == fn) {
        __atomic_store_n(&gDpAltModeCb, static_cast<Tb376fcDpAltModeNotifyFn>(nullptr), __ATOMIC_RELEASE);
        __atomic_store_n(&gDpAltModeCbCtx, static_cast<void *>(nullptr), __ATOMIC_RELEASE);
    }
}

extern "C" bool tb376fc_usb_otg_get_last_altmode_event(Tb376fcDpAltModeEvent *outEvt) {
    if (!outEvt || !__atomic_load_n(&gDpAltModeHasEvt, __ATOMIC_ACQUIRE)) {
        return false;
    }
    otgCopyMem(outEvt, &gDpAltModeLastEvt, sizeof(*outEvt));
    return true;
}

extern "C" int tb376fc_usb_otg_altmode_poll_and_dispatch(
    const Tb376fcOtgGlinkOps *glinkOps,
    uint16_t *ioLcid,
    Tb376fcOtgUcsiState *ucsiState,
    Tb376fcDpAltModeNotifyFn notifyFn,
    void *notifyCtx,
    uint32_t *outDispatched) {
    if (outDispatched) {
        *outDispatched = 0U;
    }
    if (!glinkOps || !glinkOps->muxIsReady || !glinkOps->glinkOpen ||
        !glinkOps->glinkSend || !glinkOps->glinkRecv || !ioLcid || !ucsiState) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (!glinkOps->muxIsReady(glinkOps->ctx)) {
        return TB376FC_OTG_ERR_NOT_READY;
    }
    if (*ioLcid == 0U) {
        if (glinkOps->glinkOpen(glinkOps->ctx, TB376FC_OTG_GLINK_CHAN_PMIC_RTR,
                                TB376FC_OTG_GLINK_OWNER_ALTMODE, ioLcid) != 0 || *ioLcid == 0U) {
            return TB376FC_OTG_ERR_NOT_READY;
        }
    }

    uint8_t txBuf[32];
    uint8_t rxBuf[96];
    size_t txLen = 0U;
    uint32_t rxLen = 0U;

    // 1. Send mandatory ALTMODE_PAN_EN (0x10) upon GLINK link-up and retry periodically until ADSP
    //    replies with op=0x15 retCode=0 (or sends an 0xFF010016 notification proving PAN is live).
    if (!ucsiState->altmodePanAcked && ucsiState->altmodePanEnabled) {
        ucsiState->altmodePanRetryTick += 1U;
    }
    const bool needPanEn = !ucsiState->altmodePanAcked &&
                           (!ucsiState->altmodePanEnabled || ucsiState->altmodePanRetryTick >= 4U);
    if (needPanEn) {
        if (tb376fc_usb_otg_altmode_build_pan_en(txBuf, sizeof(txBuf), &txLen) == TB376FC_OTG_OK) {
            ucsiState->altmodePanEnAttempts += 1U;
            const uint32_t att = ucsiState->altmodePanEnAttempts;
            const int txRc = glinkOps->glinkSend(glinkOps->ctx, *ioLcid, txBuf, static_cast<uint32_t>(txLen));
            if (txRc == 0) {
                ucsiState->altmodePanEnabled   = true;
                ucsiState->altmodePanRetryTick = 0U;
                __atomic_fetch_add(&tb376fc_usb_otg_altmode_pan_en_sent, 1U, __ATOMIC_RELAXED);
                if (att <= 8U || (att & 0x0fU) == 0U) {
                    tb376fc_otg_ring_log(
                        TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_PAN_EN,
                        0U, 0U, static_cast<uint32_t>(*ioLcid), att);
                }
            } else if (att <= 4U || (att & 0x0fU) == 0U) {
                tb376fc_otg_ring_log(
                    TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_PAN_EN,
                    2U, static_cast<uint32_t>(txRc), static_cast<uint32_t>(*ioLcid), att);
            }
        }
    }

    // 2. Drain up to 12 queued owner=0x800c packets (PAN_EN/PAN_ACK REQ_RESP replies + 0xFF010016
    //    indications + any unexpected opcodes); log EVERY raw 0x800c packet into OTGR for 100%
    //    visibility; transmit mandatory PAN_ACK (0x11) after EVERY 0xFF010016 (including disconnect!).
    uint32_t dispatched = 0U;
    for (uint32_t iter = 0U; iter < 12U; ++iter) {
        rxLen = 0U;
        if (glinkOps->glinkRecv(glinkOps->ctx, *ioLcid, TB376FC_OTG_GLINK_OWNER_ALTMODE,
                                rxBuf, sizeof(rxBuf), &rxLen) != 0 || rxLen < 4U) {
            break;
        }
        ucsiState->altmodeRawRxCount += 1U;
        const uint32_t rxType = (rxLen >= 8U)  ? readLe32(rxBuf + 4U)  : 0U;
        const uint32_t rxOp   = (rxLen >= 12U) ? readLe32(rxBuf + 8U)  : 0U;
        const uint32_t w12    = (rxLen >= 16U) ? readLe32(rxBuf + 12U) : 0U;
        const uint32_t w20    = (rxLen >= 24U) ? readLe32(rxBuf + 20U) : 0U;
        tb376fc_otg_ring_log(
            TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ALTMODE_RAW,
            (rxLen << 16U) | (rxType & 0xffffU), rxOp, w12, w20);
        if (rxLen < 12U) {
            continue;
        }

        const int drc = tb376fc_usb_otg_altmode_decode_packet(ucsiState, rxBuf, rxLen);
        if (rxOp == TB376FC_OTG_ALT_OP_CMD_WRITE_REQ && rxType == TB376FC_OTG_GLINK_TYPE_REQ_RESP) {
            if (drc == TB376FC_OTG_OK) {
                const bool wasAcked = ucsiState->altmodePanAcked;
                ucsiState->altmodePanAcked     = true;
                ucsiState->altmodePanEnabled   = true;
                ucsiState->altmodePanRetryTick = 0U;
                if (!wasAcked) {
                    tb376fc_otg_ring_log(
                        TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_PAN_EN,
                        1U, 0U, static_cast<uint32_t>(*ioLcid),
                        (UINT32_C(1) << 16U) | (ucsiState->altmodePanEnAttempts & 0xffffU));
                }
            } else {
                tb376fc_otg_ring_log(
                    TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_PAN_EN,
                    2U, ucsiState->lastRetCode, static_cast<uint32_t>(*ioLcid),
                    ucsiState->altmodePanEnAttempts);
            }
            continue;
        }
        if (drc == TB376FC_OTG_OK &&
            rxType == TB376FC_OTG_GLINK_TYPE_NOTIFY &&
            rxOp == TB376FC_OTG_ALT_OPCODE_DP_NOTIFY) {
            if (ucsiState->altmodePanEnabled && !ucsiState->altmodePanAcked) {
                ucsiState->altmodePanAcked     = true;
                ucsiState->altmodePanRetryTick = 0U;
            }
            // Mandatory PAN_ACK (0x11) so ADSP Charger PD advances dpm->pan_enabled = 1 and PAN state machine!
            if (tb376fc_usb_otg_altmode_build_pan_ack(
                    ucsiState->altmodePortIndex, txBuf, sizeof(txBuf), &txLen) == TB376FC_OTG_OK) {
                const int ackTxRc = glinkOps->glinkSend(glinkOps->ctx, *ioLcid, txBuf, static_cast<uint32_t>(txLen));
                if (ackTxRc == 0) {
                    ucsiState->altmodePanAckCount += 1U;
                    __atomic_fetch_add(&tb376fc_usb_otg_altmode_pan_acks, 1U, __ATOMIC_RELAXED);
                }
                tb376fc_otg_ring_log(
                    TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_PAN_EN,
                    3U, static_cast<uint32_t>(ucsiState->altmodePortIndex),
                    (ackTxRc == 0) ? static_cast<uint32_t>(*ioLcid) : static_cast<uint32_t>(ackTxRc),
                    ucsiState->altmodePanAckCount);
            }

            Tb376fcDpAltModeEvent evt;
            otgZeroMem(&evt, sizeof(evt));
            evt.portIndex     = ucsiState->altmodePortIndex;
            evt.polarity      = ucsiState->altmodePolarity;
            evt.pinAssignment = ucsiState->dpPinAssignment;
            evt.laneCount     = ucsiState->dpLaneCount;
            evt.multiFunc     = ucsiState->usb3SuperSpeedConcurrent;
            evt.hpdHigh       = ucsiState->dpHpdState;
            evt.hpdIrq        = ucsiState->dpHpdIrq;
            evt.seq           = __atomic_add_fetch(&gDpAltModeSeq, 1U, __ATOMIC_ACQ_REL);
            otgCopyMem(&gDpAltModeLastEvt, &evt, sizeof(evt));
            __atomic_store_n(&gDpAltModeHasEvt, true, __ATOMIC_RELEASE);

            ucsiState->altmodeDispatchCount += 1U;
            __atomic_fetch_add(&tb376fc_usb_otg_altmode_events, 1U, __ATOMIC_RELAXED);
            const uint32_t pinChar = (evt.pinAssignment >= 1U && evt.pinAssignment <= 6U)
                ? static_cast<uint32_t>('A' + (evt.pinAssignment - 1U))
                : 0U;
            tb376fc_otg_ring_log(
                TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ALTMODE_RX,
                (evt.pinAssignment != 0U) ? 1U : 0U,
                (evt.hpdHigh ? 1U : 0U) | (evt.hpdIrq ? 2U : 0U),
                pinChar, static_cast<uint32_t>(evt.polarity));
            dispatched += 1U;
            if (notifyFn) {
                if (gDpDeferQueue != nullptr) {
                    const uint32_t qSlot = (gDpDeferQueue->count < 8U) ? gDpDeferQueue->count : 7U;
                    otgCopyMem(&gDpDeferQueue->items[qSlot], &evt, sizeof(evt));
                    gDpDeferQueue->raw16[qSlot].rxLen  = rxLen;
                    gDpDeferQueue->raw16[qSlot].rxType = rxType;
                    gDpDeferQueue->raw16[qSlot].rxOp   = rxOp;
                    gDpDeferQueue->raw16[qSlot].w12    = w12;
                    gDpDeferQueue->raw16[qSlot].w20    = w20;
                    if (gDpDeferQueue->count < 8U) {
                        gDpDeferQueue->count += 1U;
                    }
                } else {
                    notifyFn(notifyCtx, &evt);
                }
            }
        }
    }

    if (outDispatched) {
        *outDispatched = dispatched;
    }
    return TB376FC_OTG_OK;
}

extern "C" int tb376fc_usb_otg_request_host_role_ucsi(
    const Tb376fcOtgGlinkOps *glinkOps,
    uint16_t *ioLcid,
    Tb376fcOtgUcsiState *ucsiState,
    const Tb376fcOtgController *ctrl,
    bool requestVbusSource) {
    if (!glinkOps || !glinkOps->muxIsReady || !glinkOps->glinkOpen ||
        !glinkOps->glinkSend || !glinkOps->glinkRecv || !ioLcid || !ucsiState || !ctrl) {
        return TB376FC_OTG_ERR_ARG;
    }
    // STRICT SAFETY GATE: never send mutating SET_UOR/SET_PDR unless Host role is explicitly unlocked!
    if (ctrl->deviceModeLocked || !ctrl->hostSwapAuthorized || !ctrl->bootCfg.usbOtgOptIn) {
        __atomic_fetch_add(&tb376fc_usb_otg_blocked_host_swaps, 1U, __ATOMIC_RELAXED);
        return TB376FC_OTG_ERR_DEVICE_LOCKED;
    }
    if (!glinkOps->muxIsReady(glinkOps->ctx)) {
        return TB376FC_OTG_ERR_NOT_READY;
    }
    if (*ioLcid == 0U) {
        if (glinkOps->glinkOpen(glinkOps->ctx, TB376FC_OTG_GLINK_CHAN_PMIC_RTR,
                                TB376FC_OTG_GLINK_OWNER_UCSI, ioLcid) != 0 || *ioLcid == 0U) {
            return TB376FC_OTG_ERR_NOT_READY;
        }
    }

    // 1. SET_UOR -> DFP (USB Host data role) using full ADSP PPM WRITE_BUF -> NOTIFY -> READ_BUF -> ACK_CC_CI
    int rc = ucsiExecCmd(
        glinkOps, *ioLcid, ucsiState, TB376FC_OTG_UCSI_CMD_SET_UOR, 1U,
        TB376FC_OTG_UCSI_UOR_DFP | TB376FC_OTG_UCSI_UOR_ACCEPT_SWAP,
        ctrl->deviceModeLocked, true);
    if (rc != TB376FC_OTG_OK) {
        tb376fc_otg_ring_log(
            TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_UCSI_ROLE,
            ucsiState->lastCci, requestVbusSource ? 1U : 0U, 0U, static_cast<uint32_t>(rc));
        return rc;
    }

    // 2. Optional SET_PDR -> VBUS Source (only when caller explicitly requests VBUS source)
    if (requestVbusSource) {
        rc = ucsiExecCmd(
            glinkOps, *ioLcid, ucsiState, TB376FC_OTG_UCSI_CMD_SET_PDR, 1U,
            TB376FC_OTG_UCSI_PDR_SOURCE | TB376FC_OTG_UCSI_PDR_ACCEPT_SWAP,
            ctrl->deviceModeLocked, true);
        if (rc != TB376FC_OTG_OK) {
            tb376fc_otg_ring_log(
                TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_UCSI_ROLE,
                ucsiState->lastCci, 1U, 0U, static_cast<uint32_t>(rc));
            return rc;
        }
    }
    tb376fc_otg_ring_log(
        TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_UCSI_ROLE,
        ucsiState->lastCci, requestVbusSource ? 1U : 0U, 1U, 0U);
    return TB376FC_OTG_OK;
}

extern "C" int tb376fc_usb_otg_ucsi_poll_via_mux(
    const Tb376fcOtgGlinkOps *glinkOps,
    uint16_t *ioLcid,
    Tb376fcOtgUcsiState *ucsiState,
    bool deviceModeLocked) {
    if (!glinkOps || !glinkOps->muxIsReady || !glinkOps->glinkOpen ||
        !glinkOps->glinkSend || !glinkOps->glinkRecv || !ioLcid || !ucsiState) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (!glinkOps->muxIsReady(glinkOps->ctx)) {
        return TB376FC_OTG_ERR_NOT_READY;
    }
    if (*ioLcid == 0U) {
        if (glinkOps->glinkOpen(glinkOps->ctx, TB376FC_OTG_GLINK_CHAN_PMIC_RTR,
                                TB376FC_OTG_GLINK_OWNER_UCSI, ioLcid) != 0 || *ioLcid == 0U) {
            return TB376FC_OTG_ERR_NOT_READY;
        }
    }

    // 1. Run sole-owner 0x800c AltMode step FIRST so PAN_EN (0x10) is sent before UCSI
    //    SET_NOTIFICATION_ENABLE (0x05) and UCSI errors can NEVER starve 0x800c RX drain!
    Tb376fcDpAltModeNotifyFn cb = __atomic_load_n(&gDpAltModeCb, __ATOMIC_ACQUIRE);
    void *cbCtx = __atomic_load_n(&gDpAltModeCbCtx, __ATOMIC_ACQUIRE);
    (void)tb376fc_usb_otg_altmode_poll_and_dispatch(
        glinkOps, ioLcid, ucsiState, cb, cbCtx, nullptr);

    // 2. Non-mutating UCSI v2 init & polling (strictly obeying TB376FC ADSP adsp.b17 PPM/DPM):
    //    (a) GET_CAPABILITY (0x06) once
    //    (b) MANDATORY SET_NOTIFICATION_ENABLE (0x05, mask 0xdbf7 covering 0x5804 + bit 0):
    //        Required for ADSP PPM Init Complete -> real ConnectStatus & DPM evt=0x0a ->
    //        dpm_request_dp_contract()! Re-issued once after first PAN_ACK (when dpm->pan_enabled
    //        flips 0 -> 1 on dpm->mode==2) so DPM is 100% guaranteed to start DP VDM discovery!
    //    (c) GET_CONNECTOR_STATUS (0x12, conn 1) + mandatory ACK_CC_CI (0x04) on every poll.
    if (!ucsiState->hasCapability) {
        const int capRc = ucsiExecCmd(
            glinkOps, *ioLcid, ucsiState,
            TB376FC_OTG_UCSI_CMD_GET_CAPABILITY, 1U, 0ULL, deviceModeLocked, false);
        logUcsiDiagIfChanged(ucsiState, 0U, TB376FC_OTG_UCSI_CMD_GET_CAPABILITY,
                             capRc, ucsiState->hasCapability);
    }

    const bool needInitNotif =
        !ucsiState->notificationEnableSet ||
        ((ucsiState->notificationEnableMask & TB376FC_OTG_UCSI_NOTIFY_EN_ADSP_REQ) !=
         TB376FC_OTG_UCSI_NOTIFY_EN_ADSP_REQ);
    const bool needPostPanNotif =
        !needInitNotif && !ucsiState->ucsiNotifEnAfterPanDone &&
        ucsiState->altmodePanAcked && (ucsiState->altmodePanAckCount > 0U);
    if (needInitNotif || needPostPanNotif) {
        ucsiState->notificationEnableMask = TB376FC_OTG_UCSI_NOTIFY_EN_DP_MASK;
        const int neRc = ucsiExecCmd(
            glinkOps, *ioLcid, ucsiState,
            TB376FC_OTG_UCSI_CMD_SET_NOTIFICATION_ENABLE, 0U,
            static_cast<uint64_t>(TB376FC_OTG_UCSI_NOTIFY_EN_DP_MASK), deviceModeLocked, false);
        if (neRc == TB376FC_OTG_OK && ucsiState->notificationEnableSet &&
            ucsiState->altmodePanAcked && (ucsiState->altmodePanAckCount > 0U)) {
            ucsiState->ucsiNotifEnAfterPanDone = true;
        }
        logUcsiDiagIfChanged(ucsiState, needPostPanNotif ? 5U : 1U,
                             TB376FC_OTG_UCSI_CMD_SET_NOTIFICATION_ENABLE, neRc, true);
        if (neRc == TB376FC_OTG_OK && !ucsiState->hasCapability) {
            const int retryCapRc = ucsiExecCmd(
                glinkOps, *ioLcid, ucsiState,
                TB376FC_OTG_UCSI_CMD_GET_CAPABILITY, 1U, 0ULL, deviceModeLocked, false);
            logUcsiDiagIfChanged(ucsiState, 0U, TB376FC_OTG_UCSI_CMD_GET_CAPABILITY,
                                 retryCapRc, ucsiState->hasCapability);
        }
    }

    const int connRc = ucsiExecCmd(
        glinkOps, *ioLcid, ucsiState,
        TB376FC_OTG_UCSI_CMD_GET_CONNECTOR_STATUS, 1U, 0ULL, deviceModeLocked, false);
    logUcsiDiagIfChanged(ucsiState, (connRc == TB376FC_OTG_OK) ? 2U : 4U,
                         TB376FC_OTG_UCSI_CMD_GET_CONNECTOR_STATUS, connRc, false);

    // 3. Second unconditional 0x800c drain so any PAN_EN 0x15 ACK, initial DP disconnect, or
    //    DP connect notification triggered by SET_NOTIFICATION_ENABLE is dispatched immediately!
    (void)tb376fc_usb_otg_altmode_poll_and_dispatch(
        glinkOps, ioLcid, ucsiState, cb, cbCtx, nullptr);
    return connRc;
}

// ============================================================================
// 3. DRD Safety Latch Policy & Strictly Read-Only DWC3 Probe
// ============================================================================
extern "C" void tb376fc_usb_otg_controller_init(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgBootConfig *bootCfg) {
    if (!ctrl) {
        return;
    }
    otgZeroMem(ctrl, sizeof(*ctrl));
    if (bootCfg) {
        ctrl->bootCfg.usbDbgActive    = bootCfg->usbDbgActive;
        ctrl->bootCfg.usbNcmActive    = bootCfg->usbNcmActive;
        ctrl->bootCfg.usbOtgOptIn     = bootCfg->usbOtgOptIn;
        ctrl->bootCfg.usbOtgAllowSwap = bootCfg->usbOtgAllowSwap;
        ctrl->bootCfg.pollMs          = (bootCfg->pollMs >= 100U && bootCfg->pollMs <= 30000U) ? bootCfg->pollMs : 1000U;
    } else {
        ctrl->bootCfg.pollMs = 1000U;
    }
    // Fail-closed: always start hard-latched in Device-safe passive mode!
    ctrl->deviceModeLocked      = true;
    ctrl->hostSwapAuthorized    = false;
    ctrl->sawPcUnplugAfterLatch = false;
    ctrl->cmdTimeoutLoops       = kDefaultCmdTimeoutLoops;
    ctrl->qscratchEnabled       = false;
    ctrl->readOnlyMsc           = true;
    ctrl->mscCbwTag             = UINT32_C(0x50313400);
    ctrl->repeaterApid          = -1;
    ctrl->initialized           = true;
}

extern "C" void tb376fc_usb_otg_set_qscratch_enabled(Tb376fcOtgController *ctrl, bool enabled) {
    if (!ctrl) {
        return;
    }
    ctrl->qscratchEnabled = enabled;
}

extern "C" void tb376fc_usb_otg_set_repeater_ops(
    Tb376fcOtgController *ctrl,
    Tb376fcOtgRepeaterRwFn rwFn,
    void *rwCtx,
    int32_t apidEusb2Rep) {
    if (!ctrl) {
        return;
    }
    ctrl->repeaterRw   = rwFn;
    ctrl->repeaterCtx  = rwCtx;
    ctrl->repeaterApid = apidEusb2Rep;
}

extern "C" void tb376fc_usb_otg_set_msc_readonly(Tb376fcOtgController *ctrl, bool readOnly) {
    if (!ctrl) {
        return;
    }
    ctrl->readOnlyMsc = readOnly;
}

extern "C" bool tb376fc_usb_otg_resolve_msc_readonly(
    bool hasRoArg,
    uint32_t roVal,
    bool hasRwArg,
    uint32_t rwVal) {
    // Explicit tb376fc-otg-ro=1 ALWAYS forces read-only safety override!
    // Explicit tb376fc-otg-ro=0 opts into RW; otherwise default RO unless tb376fc-otg-rw=1.
    if (hasRoArg) {
        return roVal != 0U;
    }
    if (hasRwArg) {
        return rwVal == 0U;
    }
    return true;
}

extern "C" int tb376fc_usb_otg_dwc3_probe_ro(
    const Tb376fcOtgMmioOps *ops,
    Tb376fcOtgDwc3RoSnapshot *outSnap) {
    if (!ops || !ops->read32 || !outSnap) {
        return TB376FC_OTG_ERR_ARG;
    }
    // Enforce strictly read-only probe by stripping write32 locally
    Tb376fcOtgMmioOps roOps;
    otgZeroMem(&roOps, sizeof(roOps));
    roOps.ctx    = ops->ctx;
    roOps.read32 = ops->read32;
    roOps.dsb    = ops->dsb;
    roOps.udelay = ops->udelay;

    otgZeroMem(outSnap, sizeof(*outSnap));

    if (readDwc3Reg(&roOps, TB376FC_OTG_DWC3_GSNPSID, &outSnap->gsnpsid) != TB376FC_OTG_OK) {
        return TB376FC_OTG_ERR_MMIO;
    }
    if (!isValidDwc3SnpsId(outSnap->gsnpsid)) {
        return TB376FC_OTG_ERR_HW_ABSENT;
    }
    if (readDwc3Reg(&roOps, TB376FC_OTG_DWC3_GCTL, &outSnap->gctl) != TB376FC_OTG_OK ||
        readDwc3Reg(&roOps, TB376FC_OTG_DWC3_GSTS, &outSnap->gsts) != TB376FC_OTG_OK ||
        readDwc3Reg(&roOps, TB376FC_OTG_DWC3_DCTL, &outSnap->dctl) != TB376FC_OTG_OK ||
        readDwc3Reg(&roOps, TB376FC_OTG_DWC3_DSTS, &outSnap->dsts) != TB376FC_OTG_OK ||
        readDwc3Reg(&roOps, TB376FC_OTG_DWC3_GUSB2PHYCFG0, &outSnap->gusb2phycfg0) != TB376FC_OTG_OK ||
        readDwc3Reg(&roOps, TB376FC_OTG_DWC3_GUSB3PIPECTL0, &outSnap->gusb3pipectl0) != TB376FC_OTG_OK) {
        return TB376FC_OTG_ERR_MMIO;
    }

    outSnap->curMode           = outSnap->gsts & TB376FC_OTG_DWC3_GSTS_CURMOD_MASK;
    outSnap->prtCapDir         = (outSnap->gctl & TB376FC_OTG_DWC3_GCTL_PRTCAP_MASK) >> TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT;
    outSnap->deviceCtrlRunning = (outSnap->curMode == TB376FC_OTG_DWC3_CURMOD_DEVICE) &&
                                 ((outSnap->dctl & TB376FC_OTG_DWC3_DCTL_RUN_STOP) != 0U) &&
                                 ((outSnap->dsts & TB376FC_OTG_DWC3_DSTS_DEVCTRLHLT) == 0U);
    outSnap->valid             = true;
    return TB376FC_OTG_OK;
}

extern "C" void tb376fc_usb_otg_eval_drd_policy(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgSpmiSnapshot *spmiOpt,
    const Tb376fcOtgUcsiState *ucsiOpt,
    const Tb376fcOtgDwc3RoSnapshot *dwc3Opt) {
    if (!ctrl || !ctrl->initialized) {
        return;
    }

    // 1. Resolve live Type-C CC state from SPMI RO + UCSI v2 (strictly conservative on conflict!)
    const bool prevAttached              = ctrl->resolvedAttached;
    const bool prevVbusPresent           = ctrl->resolvedVbusPresent;
    const Tb376fcOtgCcRole prevRole      = ctrl->resolvedRole;
    const Tb376fcOtgCcPolarity prevPol   = ctrl->resolvedPolarity;

    const bool spmiValid         = (spmiOpt && spmiOpt->valid);
    const bool ucsiValid         = (ucsiOpt && ucsiOpt->hasConnectorStatus);
    const bool spmiHasTypec      = (spmiValid && spmiOpt->hasSchgTypec);
    const bool spmiSdamOnly      = (spmiValid && !spmiOpt->hasSchgTypec && spmiOpt->hasSdamUsbMode);
    const bool dwc3DevAlive      = (dwc3Opt && dwc3Opt->valid && dwc3Opt->deviceCtrlRunning);
    const bool dwc3DevEnumerated = (dwc3Opt && dwc3Opt->valid && dwc3Opt->deviceEnumerated);

    bool attached = false;
    bool vbusPresent = false;
    Tb376fcOtgCcRole role = TB376FC_OTG_ROLE_NONE;
    Tb376fcOtgCcPolarity pol = TB376FC_OTG_CC_NONE;

    if (spmiValid) {
        attached    = spmiOpt->attached;
        vbusPresent = spmiOpt->vbusPresent;
        role        = spmiOpt->role;
        pol         = spmiOpt->polarity;
    }
    if (ucsiValid) {
        if (!spmiHasTypec) {
            /* When SCHG_TYPEC APID is absent (SM8735P: SDAM71+0x50 is WCD USBSS standby/LPD/USB,
             * NOT a Type-C CC state machine), UCSI v2 (0x800b) is authoritative for connect/detach
             * and Sink vs Source role — even if a single transient SDAM71 SPMI read fails while
             * SCHG_USB succeeds (Bug #1 fix: previously !spmiValid || spmiSdamOnly fell into the
             * spmiHasTypec conflict branch and caused spurious OTG_HOST_EXIT flaps).
             * Keep conservative Sink conflict protection if SPMI explicitly reports SINK_UFP while
             * UCSI claims non-Sink.
             * UCSI conn=0 debounce: on initial ucsi_pan_ready, ADSP may return a transient 1-poll conn=0 before
             * ConnectorStatus settles while DWC3 Device controller is still actively running. Require
             * 2 consecutive conn=0 polls (or !deviceCtrlRunning) before dropping an active SINK_UFP
             * or latching sawPcUnplugAfterLatch. */
            if (!ucsiOpt->connected) {
                const bool holdActiveSink = prevAttached && prevVbusPresent &&
                                            prevRole == TB376FC_OTG_ROLE_SINK_UFP &&
                                            dwc3DevAlive;
                if (holdActiveSink && ctrl->ucsiDetachStreak < 1U) {
                    ctrl->ucsiDetachStreak += 1U;
                    attached    = true;
                    role        = TB376FC_OTG_ROLE_SINK_UFP;
                    vbusPresent = true;
                    pol         = (prevPol != TB376FC_OTG_CC_NONE) ? prevPol : pol;
                } else {
                    ctrl->ucsiDetachStreak = holdActiveSink ? (ctrl->ucsiDetachStreak + 1U) : 0U;
                    attached    = false;
                    role        = TB376FC_OTG_ROLE_NONE;
                    vbusPresent = false;
                    pol         = TB376FC_OTG_CC_NONE;
                }
            } else {
                // Fast PC -> Dock swap detection: if the immediately preceding poll saw UCSI conn=0
                // (held by UCSI conn=0 debounce) and this poll settled directly to SOURCE_DFP — OR to a
                // transient pre-DR_SWAP USB-PD/AltMode SINK_UFP (without DWC3 Device enumeration) —
                // track the detach cleanly so DR_SWAP to SOURCE_DFP unlocks Host mode!
                if (ctrl->ucsiDetachStreak >= 1U) {
                    if (ucsiOpt->role == TB376FC_OTG_ROLE_SOURCE_DFP) {
                        ctrl->sawPcUnplugAfterLatch = true;
                        ctrl->pdPreSwapAfterDetach  = false;
                    } else if (ucsiOpt->role == TB376FC_OTG_ROLE_SINK_UFP &&
                               !dwc3DevEnumerated &&
                               (ucsiOpt->powerOpMode == 3U || ucsiOpt->partnerSupportsAltMode)) {
                        ctrl->pdPreSwapAfterDetach = true;
                    }
                }
                ctrl->ucsiDetachStreak = 0U;
                attached    = true;
                role        = ucsiOpt->role;
                vbusPresent = !ucsiOpt->powerRoleSource;
                // USB-PD pass-through charging Type-C docks negotiate Data Role = DFP
                // (partner is UFP -> ucsiOpt->role == SOURCE_DFP) while Power Role = Sink
                // (powerRoleSource == false, supplying charging VBUS into tablet). On SM8735P
                // (spmiSdamOnly, no SCHG_TYPEC APID), SCHG_USB USBIN VBUS causes SPMI fallback to
                // report SINK_UFP purely from VBUS presence. Do NOT treat a PD-charging / AltMode
                // dock (powerOpMode == 3 PD or partnerSupportsAltMode) as a PC-cable conflict!
                const bool pdChargingDock =
                    (ucsiOpt->role == TB376FC_OTG_ROLE_SOURCE_DFP) &&
                    !ucsiOpt->powerRoleSource &&
                    (ucsiOpt->powerOpMode == 3U || ucsiOpt->partnerSupportsAltMode);
                if (spmiSdamOnly && spmiOpt->role == TB376FC_OTG_ROLE_SINK_UFP &&
                    ucsiOpt->role != TB376FC_OTG_ROLE_SINK_UFP && !pdChargingDock) {
                    role        = TB376FC_OTG_ROLE_NONE;
                    vbusPresent = true;
                }
            }
        } else {
            ctrl->ucsiDetachStreak = 0U;
            // If EITHER source says upstream PC Host (Rp/Sink/UFP) or disagreeing/ambiguous,
            // stay conservative and treat as upstream PC Host / ambiguous!
            if (ucsiOpt->connected && ucsiOpt->role == TB376FC_OTG_ROLE_SINK_UFP) {
                attached    = true;
                role        = TB376FC_OTG_ROLE_SINK_UFP;
                vbusPresent = true;
            } else if (!spmiOpt->attached && !ucsiOpt->connected) {
                attached    = false;
                role        = TB376FC_OTG_ROLE_NONE;
            } else if (spmiOpt->role != ucsiOpt->role) {
                // Disagreement between SPMI & UCSI -> ambiguous -> lock Device mode!
                attached = true;
                role     = TB376FC_OTG_ROLE_NONE;
            }
        }
    } else {
        ctrl->ucsiDetachStreak = 0U;
    }

    /* When SCHG_TYPEC APID is absent on APPS SPMI and UCSI has not populated ConnectorStatus yet,
     * an actively running DWC3 Device controller paired with SDAM71 USB mode (0x02/0x03) — or a
     * periodic LPD pulse (0x01) during an already-active Sink session — confirms an upstream PC
     * Host (Rp/Sink + VBUS) is attached. Never overrides an explicit detach when !hasSdamUsbMode. */
    if (!ucsiValid && role == TB376FC_OTG_ROLE_NONE &&
        dwc3Opt && dwc3Opt->valid && dwc3Opt->deviceCtrlRunning) {
        const bool sdamLpdHold = spmiSdamOnly &&
                                 ((spmiOpt->rawSdamUsbMode & 0x07U) == 1U) &&
                                 prevAttached && prevVbusPresent &&
                                 prevRole == TB376FC_OTG_ROLE_SINK_UFP;
        if (!spmiValid || (spmiSdamOnly && (pol != TB376FC_OTG_CC_NONE || sdamLpdHold))) {
            attached    = true;
            vbusPresent = true;
            role        = TB376FC_OTG_ROLE_SINK_UFP;
        }
    }

    /* Authoritative CC polarity resolution & anti-flicker stabilization:
     *   1. Detached -> always NONE (clears prior polarity so replug starts fresh).
     *   2. ADSP AltMode (0x800c) orientation when present -> always wins.
     *   3. PMIC SCHG_TYPEC MISC_STATUS[1] when APID exists -> authoritative.
     *   4. SDAM71-only / UCSI-only (no hardware CC1/CC2 bit): preserve stable polarity across an
     *      unbroken attachment in the same role so periodic WCD LPD pulses (0x02<->0x03<->0x01)
     *      NEVER cause stationary-cable CC2<->CC1 flicker or OTGR spam! */
    if (!attached) {
        pol = TB376FC_OTG_CC_NONE;
    } else if (ucsiOpt && ucsiOpt->hasAltMode && ucsiOpt->altmodePolarity != TB376FC_OTG_CC_NONE) {
        pol = ucsiOpt->altmodePolarity;
    } else if (spmiHasTypec) {
        pol = spmiOpt->polarity;
    } else {
        if (prevAttached && prevRole == role && prevPol != TB376FC_OTG_CC_NONE) {
            pol = prevPol;
        } else if (pol == TB376FC_OTG_CC_NONE) {
            pol = TB376FC_OTG_CC_CC1;
        }
    }

    ctrl->resolvedAttached    = attached;
    ctrl->resolvedVbusPresent = vbusPresent;
    ctrl->resolvedRole        = role;
    ctrl->resolvedPolarity    = pol;

    // Track genuine PC cable unplug transition when allow-swap is explicitly enabled,
    // and track real hardware SINK_UFP evidence (NEVER set from the pre-UCSI SDAM71 heuristic!)
    // so coldplug & hotplug PD-charging Type-C Docks under tb376fc-otg-host=2 + usb-dbg=1 can
    // authorize Host mode after USB-PD DR_SWAP (SINK_UFP -> SOURCE_DFP) while real PC cables stay
    // 100% protected in Device mode!
    const bool pcCableBootLatched = ctrl->bootCfg.usbDbgActive || ctrl->bootCfg.usbNcmActive;
    const bool ucsiSinkUfp = ucsiValid && ucsiOpt->connected &&
                             (ucsiOpt->role == TB376FC_OTG_ROLE_SINK_UFP);
    const bool spmiTypecSinkUfp = spmiHasTypec && spmiOpt->attached &&
                                  (spmiOpt->role == TB376FC_OTG_ROLE_SINK_UFP);
    const bool pdChargingDock =
        ucsiValid && ucsiOpt->connected &&
        (ucsiOpt->role == TB376FC_OTG_ROLE_SOURCE_DFP) &&
        !ucsiOpt->powerRoleSource &&
        (ucsiOpt->powerOpMode == 3U || ucsiOpt->partnerSupportsAltMode);

    // Bug 1A: Most PD pass-through charging docks initially attach as SINK_UFP for 100-500 ms
    // before USB-PD DR_SWAP flips the tablet to SOURCE_DFP. Treat a brief (<= 2 polls) USB-PD or
    // AltMode SINK_UFP with !dwc3DevEnumerated and no SCHG_TYPEC SINK_UFP as transient pre-DR_SWAP:
    // keep Device mode locked during the transient polls, but do NOT poison everSawSinkUfp or wipe
    // sawPcUnplugAfterLatch! If DWC3 enumerates (real PC Host), or SINK_UFP is non-PD/non-AltMode,
    // or PD SINK_UFP persists >= 3 polls without DR_SWAP, latch PC protection immediately!
    constexpr uint32_t kMaxTransientPdPreSwapPolls = 2U;
    const bool pdPreDrSwapCandidate =
        ucsiSinkUfp &&
        !spmiTypecSinkUfp &&
        !dwc3DevEnumerated &&
        (ucsiOpt->powerOpMode == 3U || ucsiOpt->partnerSupportsAltMode);
    if (pdPreDrSwapCandidate) {
        if (ctrl->pdPreSwapSinkPolls < 0xffU) {
            ctrl->pdPreSwapSinkPolls += 1U;
        }
    } else {
        ctrl->pdPreSwapSinkPolls = 0U;
    }
    const bool transientPdPreDrSwapSink =
        pdPreDrSwapCandidate && (ctrl->pdPreSwapSinkPolls <= kMaxTransientPdPreSwapPolls);

    if ((ucsiSinkUfp && !transientPdPreDrSwapSink) ||
        spmiTypecSinkUfp ||
        dwc3DevEnumerated) {
        ctrl->everSawSinkUfp = true;
    }
    if (!attached && !vbusPresent && (spmiValid || ucsiValid)) {
        ctrl->sawPcUnplugAfterLatch = true;
        ctrl->pdPreSwapAfterDetach  = false;
    }
    if (ctrl->pdPreSwapAfterDetach &&
        ucsiValid && ucsiOpt->connected &&
        (ucsiOpt->role == TB376FC_OTG_ROLE_SOURCE_DFP) &&
        (role == TB376FC_OTG_ROLE_SOURCE_DFP) &&
        !dwc3DevEnumerated &&
        (pdChargingDock || ucsiOpt->powerRoleSource)) {
        ctrl->sawPcUnplugAfterLatch = true;
        ctrl->pdPreSwapAfterDetach  = false;
    }
    if (dwc3DevEnumerated ||
        (attached && role == TB376FC_OTG_ROLE_SINK_UFP && !transientPdPreDrSwapSink)) {
        // Real PC Host (DWC3 enumerated or non-PD/persistent Rp) -> immediately re-latch PC protection!
        ctrl->sawPcUnplugAfterLatch = false;
        ctrl->pdPreSwapAfterDetach  = false;
    }

    // Coldplug Dock authorization: requires explicit allow-swap (e.g., tb376fc-otg-host=2),
    // zero real PC SINK_UFP / DWC3 Device enumeration evidence since boot (unaffected by brief
    // pre-DR_SWAP PD/AltMode SINK_UFP), authoritative UCSI confirmation of SOURCE_DFP with either
    // PD-charging dock or powerRoleSource, and no SCHG_TYPEC disagreement.
    const bool coldplugDockAuthorized =
        ctrl->bootCfg.usbOtgAllowSwap &&
        !ctrl->everSawSinkUfp &&
        !dwc3DevEnumerated &&
        ucsiValid &&
        ucsiOpt->connected &&
        (ucsiOpt->role == TB376FC_OTG_ROLE_SOURCE_DFP) &&
        (role == TB376FC_OTG_ROLE_SOURCE_DFP) &&
        (pdChargingDock || ucsiOpt->powerRoleSource) &&
        (!spmiHasTypec || spmiOpt->role == TB376FC_OTG_ROLE_SOURCE_DFP);

    // 2. Enforce CRITICAL SAFETY LAW (all 3 conditions required simultaneously for Host mode):
    //   Cond 1: Explicit opt-in boot-arg tb376fc-usb-otg=1 (or tb376fc-otg-host=1/2)
    const bool cond1OptIn = ctrl->bootCfg.usbOtgOptIn;

    //   Cond 2: PC debug/NCM cable latch NOT active, OR explicit allow-swap=1 AND
    //           (observed PC unplug OR coldplug Dock positively confirmed by UCSI without any PC evidence)
    const bool cond2LatchClear = (!pcCableBootLatched) ||
                                 (ctrl->bootCfg.usbOtgAllowSwap &&
                                  (ctrl->sawPcUnplugAfterLatch || coldplugDockAuthorized));

    //   Cond 3: Live Type-C CC state unmistakably confirms external downstream peripheral (Rd / DFP / Source)
    //           (and NOT Rp/Sink, NOT unattached, NOT accessory, NOT ambiguous)
    const bool cond3RdConfirmed = (spmiValid || ucsiValid) &&
                                  attached &&
                                  (role == TB376FC_OTG_ROLE_SOURCE_DFP);

    //   Also refuse swap if PC debug/NCM boot latch is active without allow-swap even if DWC3 snapshot missing,
    //   and if DWC3 RO snapshot says active Device controller with PC cable latched + no observed unplug
    //   (exempting coldplugDockAuthorized where UCSI confirms a Dock and Device mode was never enumerated).
    const bool dwc3BusyWithoutUnplug = (dwc3Opt && dwc3Opt->valid && dwc3Opt->deviceCtrlRunning &&
                                        pcCableBootLatched &&
                                        !ctrl->sawPcUnplugAfterLatch &&
                                        !coldplugDockAuthorized);

    if (cond1OptIn && cond2LatchClear && cond3RdConfirmed && !dwc3BusyWithoutUnplug) {
        ctrl->deviceModeLocked   = false;
        ctrl->hostSwapAuthorized = true;
    } else {
        ctrl->deviceModeLocked   = true;
        ctrl->hostSwapAuthorized = false;
    }
}

// ============================================================================
// 4. DWC3 DRD -> xHCI Host Controller Bring-Up, Ring Engine & Enumeration
// ============================================================================
namespace {

bool readEusb2RepeaterRegs(const Tb376fcOtgController *ctrl, uint8_t *outE8, uint8_t *outEd) {
    if (outE8) *outE8 = 0U;
    if (outEd) *outEd = 0U;
    if (!ctrl || !ctrl->repeaterRw) {
        return false;
    }
    uint8_t vE8 = 0U, vEd = 0U;
    const int rc1 = ctrl->repeaterRw(ctrl->repeaterCtx, false, TB376FC_OTG_EUSB2_REP_FORCE_EN5, &vE8);
    const int rc2 = ctrl->repeaterRw(ctrl->repeaterCtx, false, TB376FC_OTG_EUSB2_REP_FORCE_VAL5, &vEd);
    if (outE8) *outE8 = vE8;
    if (outEd) *outEd = vEd;
    return (rc1 == TB376FC_OTG_OK && rc2 == TB376FC_OTG_OK);
}

/* Stage B (H1): Apply exact stock SM8735P TB376FC Host-mode registers verified from stock binaries & running.dts:
 *   - dwc3-msm.ko dwc3_otg_start_host 0x80d4..0x8118 (dwc3->dis_enblslpm_quirk [x20+0x4db] bit 4 == 0,
 *     snps,dis_enblslpm_quirk absent in running.dts:19930-19953): GUSB2PHYCFG0 |= 0x100, GUCTL1 |= 0x100
 *   - dwc3-msm.ko dwc3_otg_start_host 0x811c..0x8140 (mdwc->dis_sending_cm_l1_quirk [x19+0xa28] == 1,
 *     qcom,dis-sending-cm-l1-quirk present in running.dts:19914): GUSB2PHYCFG0 |= 0x40 (SUSPHY)
 *   - dwc3-msm.ko dwc3_otg_start_host 0x82a0..0x82c4: GUSB3PIPECTL0 |= 0x20000 (SUSPHY)
 *   - dwc3-msm.ko dwc3_otg_start_host 0x8144..0x81b8 (DWC31 rev > 1.70a):
 *     GUCTL1 = (GUCTL1 & ~0x00e00000) | 0x00200000 (IP_GAP_ADD_ON=1), GUCTL3(0xc60c) |= 0x10000
 *   - dwc3-msm.ko dwc3_otg_start_host 0x81c8..0x81fc: GUCTL1 |= 0x400 is M31-eUSB2 ONLY -> cleared on
 *     TB376FC Synopsys qcom,usb-snps-eusb2-phy (running.dts:19970)
 *   - phy-msm-snps-eusb2.ko + repeater-qti-pmic-eusb2.ko (PM7550BA 0x07fd, running.dts:9654):
 *     reset 0x46 &= ~0x80 -> 80 us -> 0x46 |= 0x80, apply DT qcom,param-override-seq
 *     (0x51=0x07, 0x53=0x02, 0x54=0x01, 0x57=0x06, 0x59=0x04), enable Host clock 0xe8/0xed |= 0x40,
 *     and bounded-poll 0x08[7] (STATUS ready). */
void applyStageBH1HostRegs(Tb376fcOtgController *ctrl, const Tb376fcOtgMmioOps *ops) {
    if (!ctrl || !ops || ctrl->h1HostRegsApplied) {
        return;
    }
    uint32_t baseUsb2 = ctrl->savedRegsValid ? ctrl->savedGusb2PhyCfg0 : 0U;
    uint32_t baseUsb3 = ctrl->savedRegsValid ? ctrl->savedGusb3PipeCtl0 : 0U;
    uint32_t baseG1   = ctrl->savedRegsValid ? ctrl->savedGuctl1 : 0U;
    uint32_t baseG3   = ctrl->hasGuctl3Saved ? ctrl->savedGuctl3 : 0U;
    if (!ctrl->savedRegsValid) {
        (void)readDwc3Reg(ops, TB376FC_OTG_DWC3_GUSB2PHYCFG0, &baseUsb2);
        (void)readDwc3Reg(ops, TB376FC_OTG_DWC3_GUSB3PIPECTL0, &baseUsb3);
        (void)readDwc3Reg(ops, TB376FC_OTG_DWC3_GUCTL1, &baseG1);
    }
    if (!ctrl->hasGuctl3Saved) {
        if (readDwc3Reg(ops, TB376FC_OTG_DWC3_GUCTL3, &baseG3) == TB376FC_OTG_OK) {
            ctrl->savedGuctl3    = baseG3;
            ctrl->hasGuctl3Saved = true;
        }
    }

    const uint32_t h1Usb2 = (baseUsb2 & ~TB376FC_OTG_DWC3_GUSB2PHY_PHYSOFTRST) |
                            TB376FC_OTG_DWC3_GUSB2PHY_ENBLSLPM |
                            TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY;
    const uint32_t h1Usb3 = (baseUsb3 & ~TB376FC_OTG_DWC3_GUSB3PIPE_PHYSOFTRST) |
                            TB376FC_OTG_DWC3_GUSB3PIPE_SUSPHY;
    const uint32_t h1G1   = ((baseG1 | TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B8) &
                             ~(TB376FC_OTG_DWC3_GUCTL1_IP_GAP_MASK | TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B10)) |
                            TB376FC_OTG_DWC3_GUCTL1_IP_GAP_1;
    const uint32_t h1G3   = baseG3 | TB376FC_OTG_DWC3_GUCTL3_HOST_B16;

    (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUSB2PHYCFG0, h1Usb2, false);
    (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUSB3PIPECTL0, h1Usb3, false);
    (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUCTL1, h1G1, false);
    (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUCTL3, h1G3, false);
    doDsb(ops);

    int repWrRc = TB376FC_OTG_ERR_HW_ABSENT;
    uint8_t e8Now = 0U, edNow = 0U;
    bool repRdOk = false;
    bool repResetOk = false;
    bool repReady = false;
    if (ctrl->repeaterRw) {
        uint8_t curE8 = 0U, curEd = 0U;
        const bool hadRd = readEusb2RepeaterRegs(ctrl, &curE8, &curEd);
        if (hadRd && !ctrl->hasRepeaterSaved) {
            ctrl->savedRepE8       = curE8;
            ctrl->savedRepEd       = curEd;
            ctrl->hasRepeaterSaved = true;
        }
        // Bug 1B: PM7550BA eUSB2 repeater Host reset + DT qcom,param-override-seq (gated on writable channel)
        uint8_t enCtl = 0U;
        if (ctrl->repeaterRw(ctrl->repeaterCtx, false, TB376FC_OTG_EUSB2_REP_EN_CTL1, &enCtl) == TB376FC_OTG_OK) {
            uint8_t rstAssert = static_cast<uint8_t>(enCtl & ~TB376FC_OTG_EUSB2_REP_EN_CTL1_EN);
            if (ctrl->repeaterRw(ctrl->repeaterCtx, true, TB376FC_OTG_EUSB2_REP_EN_CTL1, &rstAssert) == TB376FC_OTG_OK) {
                doUdelay(ops, 80U);
                uint8_t rstDeassert = static_cast<uint8_t>(enCtl | TB376FC_OTG_EUSB2_REP_EN_CTL1_EN);
                if (ctrl->repeaterRw(ctrl->repeaterCtx, true, TB376FC_OTG_EUSB2_REP_EN_CTL1, &rstDeassert) == TB376FC_OTG_OK) {
                    repResetOk = true;
                    auto writeRepTune = [&](uint8_t reg, uint8_t val) {
                        uint8_t v = val;
                        (void)ctrl->repeaterRw(ctrl->repeaterCtx, true, reg, &v);
                    };
                    writeRepTune(TB376FC_OTG_EUSB2_REP_TUNE_IUSB2,     TB376FC_OTG_EUSB2_REP_TUNE_IUSB2_VAL);
                    writeRepTune(TB376FC_OTG_EUSB2_REP_TUNE_HS_DISC,   TB376FC_OTG_EUSB2_REP_TUNE_HS_DISC_VAL);
                    writeRepTune(TB376FC_OTG_EUSB2_REP_TUNE_RES_FSDIF, TB376FC_OTG_EUSB2_REP_TUNE_RES_FSDIF_VAL);
                    writeRepTune(TB376FC_OTG_EUSB2_REP_TUNE_PREEM,     TB376FC_OTG_EUSB2_REP_TUNE_PREEM_VAL);
                    writeRepTune(TB376FC_OTG_EUSB2_REP_TUNE_SQUELCH,   TB376FC_OTG_EUSB2_REP_TUNE_SQUELCH_VAL);
                    // Refresh post-reset 0xe8/0xed before ORing Host F_CLK_19P2M_EN
                    (void)readEusb2RepeaterRegs(ctrl, &curE8, &curEd);
                }
            }
        }
        uint8_t wrE8 = static_cast<uint8_t>(curE8 | TB376FC_OTG_EUSB2_REP_F_CLK_19P2M);
        uint8_t wrEd = static_cast<uint8_t>(curEd | TB376FC_OTG_EUSB2_REP_F_CLK_19P2M);
        const int rc1 = ctrl->repeaterRw(ctrl->repeaterCtx, true, TB376FC_OTG_EUSB2_REP_FORCE_EN5, &wrE8);
        const int rc2 = ctrl->repeaterRw(ctrl->repeaterCtx, true, TB376FC_OTG_EUSB2_REP_FORCE_VAL5, &wrEd);
        repWrRc = (rc1 == TB376FC_OTG_OK && rc2 == TB376FC_OTG_OK) ? TB376FC_OTG_OK
                                                                    : ((rc1 != TB376FC_OTG_OK) ? rc1 : rc2);
        // Bounded-poll STATUS (0x08) bit 7 ready (max 20 x 50 us = 1 ms; never hangs!)
        if (repWrRc == TB376FC_OTG_OK) {
            for (uint32_t poll = 0U; poll < 20U; ++poll) {
                uint8_t repSts = 0U;
                if (ctrl->repeaterRw(ctrl->repeaterCtx, false, TB376FC_OTG_EUSB2_REP_STATUS, &repSts) != TB376FC_OTG_OK) {
                    break;
                }
                if ((repSts & TB376FC_OTG_EUSB2_REP_STATUS_READY) != 0U) {
                    repReady = true;
                    break;
                }
                doUdelay(ops, 50U);
            }
        }
        repRdOk = readEusb2RepeaterRegs(ctrl, &e8Now, &edNow);
    }

    uint32_t g1Now = 0U, g3Now = 0U;
    (void)readDwc3Reg(ops, TB376FC_OTG_DWC3_GUCTL1, &g1Now);
    (void)readDwc3Reg(ops, TB376FC_OTG_DWC3_GUCTL3, &g3Now);
    ctrl->h1HostRegsApplied = true;

    const uint32_t aux1 = ((static_cast<uint32_t>(repWrRc) & 0xffU) << 24U) |
                          ((repResetOk ? UINT32_C(1) : UINT32_C(0)) << 18U) |
                          ((repReady ? UINT32_C(1) : UINT32_C(0)) << 17U) |
                          ((repRdOk ? UINT32_C(1) : UINT32_C(0)) << 16U) |
                          (static_cast<uint32_t>(e8Now) << 8U) |
                          static_cast<uint32_t>(edNow);
    tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                         0x041eU, g1Now, g3Now, aux1);
    doUdelay(ops, 5000U);
}

/* Revert Stage B (H1) registers cleanly to Device-mode values on HOST_EXIT / rollback:
 *   - dwc3-msm.ko dwc3_otg_start_peripheral 0x8c50..0x8c8c: clears GUSB2PHYCFG0[8] & GUCTL1[8]
 *     (and restores saved Device-mode GUCTL1, GUCTL3 0xc60c, GUSB2PHYCFG0 verbatim)
 *   - repeater-qti-pmic-eusb2.ko eusb2_repeater_init 0x8a8..0x8ec -> 0x99c:
 *     PM7550BA 0x07fd 0xe8 &= ~0x40, 0xed &= ~0x40 (Device-mode clear) */
void revertStageBH1HostRegs(Tb376fcOtgController *ctrl, const Tb376fcOtgMmioOps *ops, bool allowDuringTeardown) {
    if (!ctrl || !ops) {
        return;
    }
    if (ctrl->hasGuctl3Saved) {
        (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUCTL3, ctrl->savedGuctl3, allowDuringTeardown);
    }
    if (ctrl->h1HostRegsApplied) {
        int repWrRc = TB376FC_OTG_ERR_HW_ABSENT;
        uint8_t e8Now = 0U, edNow = 0U;
        bool repRdOk = false;
        if (ctrl->repeaterRw) {
            uint8_t clrE8 = static_cast<uint8_t>((ctrl->hasRepeaterSaved ? ctrl->savedRepE8 : 0U) &
                                                 ~TB376FC_OTG_EUSB2_REP_F_CLK_19P2M);
            uint8_t clrEd = static_cast<uint8_t>((ctrl->hasRepeaterSaved ? ctrl->savedRepEd : 0U) &
                                                 ~TB376FC_OTG_EUSB2_REP_F_CLK_19P2M);
            const int rc1 = ctrl->repeaterRw(ctrl->repeaterCtx, true, TB376FC_OTG_EUSB2_REP_FORCE_EN5, &clrE8);
            const int rc2 = ctrl->repeaterRw(ctrl->repeaterCtx, true, TB376FC_OTG_EUSB2_REP_FORCE_VAL5, &clrEd);
            repWrRc = (rc1 == TB376FC_OTG_OK && rc2 == TB376FC_OTG_OK) ? TB376FC_OTG_OK
                                                                        : ((rc1 != TB376FC_OTG_OK) ? rc1 : rc2);
            repRdOk = readEusb2RepeaterRegs(ctrl, &e8Now, &edNow);
        }
        uint32_t g1Rest = 0U, g3Rest = 0U;
        (void)readDwc3Reg(ops, TB376FC_OTG_DWC3_GUCTL1, &g1Rest);
        (void)readDwc3Reg(ops, TB376FC_OTG_DWC3_GUCTL3, &g3Rest);
        const uint32_t aux1 = ((static_cast<uint32_t>(repWrRc) & 0xffU) << 24U) |
                              ((repRdOk ? UINT32_C(1) : UINT32_C(0)) << 16U) |
                              (static_cast<uint32_t>(e8Now) << 8U) |
                              static_cast<uint32_t>(edNow);
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                             0x041dU, g1Rest, g3Rest, aux1);
    }
    ctrl->h1HostRegsApplied = false;
    ctrl->hasGuctl3Saved    = false;
    ctrl->hasRepeaterSaved  = false;
    for (uint32_t p = 0U; p < TB376FC_XHCI_MAX_PORTS; ++p) {
        ctrl->rootEnumAttempts[p] = 0U;
        ctrl->rootEnumBackoff[p]  = 0U;
    }
}

int dwc3SwitchToHost(Tb376fcOtgController *ctrl, const Tb376fcOtgMmioOps *ops) {
    Tb376fcOtgDwc3RoSnapshot snap;
    int rc = tb376fc_usb_otg_dwc3_probe_ro(ops, &snap);
    if (rc != TB376FC_OTG_OK) {
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR, 0x04U, static_cast<uint32_t>(rc), 0U, 0U);
        return rc;
    }

    uint32_t guctl1 = 0U;
    uint32_t guctl3 = 0U;
    (void)readDwc3Reg(ops, TB376FC_OTG_DWC3_GUCTL1, &guctl1);
    const bool okGuctl3 = (readDwc3Reg(ops, TB376FC_OTG_DWC3_GUCTL3, &guctl3) == TB376FC_OTG_OK);

    if (!ctrl->savedRegsValid) {
        ctrl->savedGctl          = snap.gctl;
        ctrl->savedGusb2PhyCfg0  = snap.gusb2phycfg0;
        ctrl->savedGusb3PipeCtl0 = snap.gusb3pipectl0;
        ctrl->savedGuctl1        = guctl1;
        ctrl->savedRegsValid     = true;
    }
    if (okGuctl3 && !ctrl->hasGuctl3Saved) {
        ctrl->savedGuctl3    = guctl3;
        ctrl->hasGuctl3Saved = true;
    }
    uint8_t repE8 = 0U, repEd = 0U;
    const bool repOk = readEusb2RepeaterRegs(ctrl, &repE8, &repEd);
    if (repOk && !ctrl->hasRepeaterSaved) {
        ctrl->savedRepE8       = repE8;
        ctrl->savedRepEd       = repEd;
        ctrl->hasRepeaterSaved = true;
    }
    ctrl->h1HostRegsApplied      = false;
    ctrl->lastEnumSuccessStage   = 0U;
    ctrl->lastEnumSuccessAttempt = 0U;
    for (uint32_t p = 0U; p < TB376FC_XHCI_MAX_PORTS; ++p) {
        ctrl->rootEnumAttempts[p] = 0U;
        ctrl->rootEnumBackoff[p]  = 0U;
    }

    // 1. If currently in Device mode with RUN_STOP set, halt device controller cleanly first
    if (snap.curMode == TB376FC_OTG_DWC3_CURMOD_DEVICE &&
        (snap.dctl & TB376FC_OTG_DWC3_DCTL_RUN_STOP) != 0U) {
        (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_DEVTEN, 0U, false);
        rc = guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_DCTL,
                                 snap.dctl & ~TB376FC_OTG_DWC3_DCTL_RUN_STOP, false);
        if (rc != TB376FC_OTG_OK) {
            return rc;
        }
        doDsb(ops);
        bool halted = false;
        const uint32_t loops = (ctrl->cmdTimeoutLoops > 0U) ? ctrl->cmdTimeoutLoops : kDefaultCmdTimeoutLoops;
        for (uint32_t i = 0U; i < loops; ++i) {
            uint32_t dsts = 0U;
            rc = readDwc3Reg(ops, TB376FC_OTG_DWC3_DSTS, &dsts);
            if (rc != TB376FC_OTG_OK) {
                return rc;
            }
            if ((dsts & TB376FC_OTG_DWC3_DSTS_DEVCTRLHLT) != 0U) {
                halted = true;
                break;
            }
            doUdelay(ops, 1U);
        }
        if (!halted) {
            tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR, 0x0401U,
                                 static_cast<uint32_t>(TB376FC_OTG_ERR_TIMEOUT), snap.dctl, snap.dsts);
            return TB376FC_OTG_ERR_TIMEOUT;
        }
    }

    // 2. Silicon-verified QSCRATCH VBUS override (dwc3-msm.ko dwc3_override_vbus_status):
    //    Clear peripheral VBUS_VALID (bit 20) & SS LANE0_PWR_PRESENT (bit 24) while strictly
    //    keeping SW_SESSVLD_SEL (bit 28) set so peripheral session never conflicts with Host xHCI.
    uint32_t hsPhyNow = 0U;
    if (ctrl->qscratchEnabled) {
        uint32_t hsPhy = 0U, ssPhy = 0U;
        if (readQscratchReg(ops, TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA, &hsPhy) == TB376FC_OTG_OK &&
            readQscratchReg(ops, TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA, &ssPhy) == TB376FC_OTG_OK) {
            if (!ctrl->hasQscratchSaved) {
                ctrl->savedHsPhyCtrl   = hsPhy;
                ctrl->savedSsPhyCtrl   = ssPhy;
                ctrl->hasQscratchSaved = true;
            }
            hsPhyNow = (hsPhy | TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD) & ~TB376FC_OTG_QSCRATCH_HS_VBUS_VALID;
            const uint32_t ssPhyNow = ssPhy & ~TB376FC_OTG_QSCRATCH_SS_LANE0_PWR;
            rc = guardedWriteQscratchReg(ctrl, ops, TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA, hsPhyNow, false);
            if (rc != TB376FC_OTG_OK) {
                return rc;
            }
            rc = guardedWriteQscratchReg(ctrl, ops, TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA, ssPhyNow, false);
            if (rc != TB376FC_OTG_OK) {
                return rc;
            }
            doDsb(ops);
        }
    }

    // 3. Bug 1B: Stock SM8735P Host PHY quirks (dwc3-msm.ko dwc3_otg_start_host):
    //    - If VBUS-track previously suspended USB2 PHY (GUSB2PHYCFG0.SUSPHY=1), temporarily wake UTMI
    //      for 1 ms so PRTCAPDIR->Host transitions cleanly before applying stock H1 SUSPHY|ENBLSLPM.
    //    - NEVER assert PHYSOFTRST (bit 31); keep GUSB3PIPECTL0.SUSPHY=1 (QMP USB3 PHY is in reset).
    //    - Clear M31-only GUCTL1[10], apply SM8735P Host GUCTL1[8]=1 + IP_GAP_ADD_ON=1 ([23:21]=1),
    //      and GUCTL3[16]=1 immediately from Attempt 1!
    const bool usb2WasSuspended = ((snap.gusb2phycfg0 & TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY) != 0U);
    if (usb2WasSuspended) {
        const uint32_t usb2Wake = (snap.gusb2phycfg0 & ~(TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY |
                                                         TB376FC_OTG_DWC3_GUSB2PHY_PHYSOFTRST)) |
                                  TB376FC_OTG_DWC3_GUSB2PHY_ENBLSLPM;
        rc = guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUSB2PHYCFG0, usb2Wake, false);
        if (rc != TB376FC_OTG_OK) {
            return rc;
        }
        doDsb(ops);
        doUdelay(ops, 1000U);
    }
    const uint32_t usb3Ctl = (snap.gusb3pipectl0 & ~TB376FC_OTG_DWC3_GUSB3PIPE_PHYSOFTRST) |
                             TB376FC_OTG_DWC3_GUSB3PIPE_SUSPHY;
    rc = guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUSB3PIPECTL0, usb3Ctl, false);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    const uint32_t hostGuctl1 = ((guctl1 | TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B8) &
                                 ~(TB376FC_OTG_DWC3_GUCTL1_IP_GAP_MASK | TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B10)) |
                                TB376FC_OTG_DWC3_GUCTL1_IP_GAP_1;
    (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUCTL1, hostGuctl1, false);
    if (okGuctl3) {
        (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUCTL3,
                                  guctl3 | TB376FC_OTG_DWC3_GUCTL3_HOST_B16, false);
    }

    // 4. Switch PRTCAPDIR -> Host (1), explicitly keeping CORESOFTRESET = 0
    uint32_t gctl = snap.gctl;
    gctl &= ~(TB376FC_OTG_DWC3_GCTL_PRTCAP_MASK | TB376FC_OTG_DWC3_GCTL_CORESOFTRST);
    gctl |= (TB376FC_OTG_DWC3_PRTCAP_HOST << TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT);
    rc = guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GCTL, gctl, false);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    doDsb(ops);

    const uint32_t loops = (ctrl->cmdTimeoutLoops > 0U) ? ctrl->cmdTimeoutLoops : kDefaultCmdTimeoutLoops;
    for (uint32_t i = 0U; i < loops; ++i) {
        uint32_t gsts = 0U;
        rc = readDwc3Reg(ops, TB376FC_OTG_DWC3_GSTS, &gsts);
        if (rc != TB376FC_OTG_OK) {
            return rc;
        }
        if ((gsts & TB376FC_OTG_DWC3_GSTS_CURMOD_MASK) == TB376FC_OTG_DWC3_CURMOD_HOST) {
            tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_HOST_ENTER,
                                 0U, gctl, gsts, hsPhyNow);
            // Pre-H1 read-only snapshot of GUCTL1, GUCTL3 (0xc60c), and PM7550BA eUSB2 repeater 0xe8/0xed
            const uint32_t repAux = ((static_cast<uint32_t>(ctrl->repeaterApid) & 0xffU) << 24U) |
                                    ((repOk ? UINT32_C(1) : UINT32_C(0)) << 16U) |
                                    (static_cast<uint32_t>(repE8) << 8U) |
                                    static_cast<uint32_t>(repEd);
            tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                                 0x040fU, hostGuctl1, guctl3, repAux);
            // Bug 1B: Apply full stock SM8735P H1 Host regs + PM7550BA repeater reset/DT tuning/clock
            // immediately on Host entry (Attempt 1!), cleanly reverted on HOST_EXIT or rollback!
            applyStageBH1HostRegs(ctrl, ops);
            return TB376FC_OTG_OK;
        }
        doUdelay(ops, 1U);
    }
    tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_HOST_ENTER,
                         static_cast<uint32_t>(TB376FC_OTG_ERR_TIMEOUT), gctl, 0U, hsPhyNow);
    return TB376FC_OTG_ERR_TIMEOUT;
}

void dwc3RollbackToDevice(Tb376fcOtgController *ctrl, const Tb376fcOtgMmioOps *ops) {
    if (!ctrl || !ops || !ctrl->savedRegsValid) {
        return;
    }
    uint32_t restoreGctl = ctrl->savedGctl;
    restoreGctl &= ~(TB376FC_OTG_DWC3_GCTL_PRTCAP_MASK | TB376FC_OTG_DWC3_GCTL_CORESOFTRST);
    restoreGctl |= (TB376FC_OTG_DWC3_PRTCAP_DEVICE << TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT);
    (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GCTL, restoreGctl, false);
    (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUCTL1, ctrl->savedGuctl1, false);
    (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUSB2PHYCFG0,
                              ctrl->savedGusb2PhyCfg0 & ~TB376FC_OTG_DWC3_GUSB2PHY_PHYSOFTRST, false);
    (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUSB3PIPECTL0,
                              ctrl->savedGusb3PipeCtl0 & ~TB376FC_OTG_DWC3_GUSB3PIPE_PHYSOFTRST, false);
    revertStageBH1HostRegs(ctrl, ops, false);
    if (ctrl->qscratchEnabled && ctrl->hasQscratchSaved) {
        (void)guardedWriteQscratchReg(ctrl, ops, TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA,
                                      ctrl->savedHsPhyCtrl | TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD, false);
        (void)guardedWriteQscratchReg(ctrl, ops, TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA,
                                      ctrl->savedSsPhyCtrl, false);
    }
    doDsb(ops);
    ctrl->savedRegsValid   = false;
    ctrl->hasQscratchSaved = false;
}

uint32_t encodeXhciIntInterval(uint8_t speed, uint8_t bInterval) {
    if (bInterval == 0U) {
        return 6U;
    }
    if (speed == TB376FC_XHCI_SPEED_LS || speed == TB376FC_XHCI_SPEED_FS) {
        // xHCI §6.2.3.6: LS/FS Interrupt bInterval is in 1ms frames -> floor(log2(bInterval * 8)), clamped [3, 10]
        uint32_t v = static_cast<uint32_t>(bInterval) * 8U;
        uint32_t exp = 0U;
        while ((v >> 1U) != 0U) {
            v >>= 1U;
            exp += 1U;
        }
        if (exp < 3U) exp = 3U;
        if (exp > 10U) exp = 10U;
        return exp;
    }
    // HS/SS/SSP: bInterval is 1..16 -> xHCI Interval = clamp(bInterval, 1, 16) - 1
    uint32_t iv = static_cast<uint32_t>(bInterval);
    if (iv > 16U) iv = 16U;
    return iv - 1U;
}

int xhciEvaluateEp0Mps(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint16_t newEp0Mps) {
    if (!ctrl || !ops || devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid || newEp0Mps == 0U) {
        return TB376FC_OTG_ERR_ARG;
    }
    Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    const uint32_t ctxSz = ctrl->ctxSize;
    uint8_t *inCtxVirt = ctrl->dma.virtBase + kDmaOffInputCtx;
    const uint64_t inCtxPhys = ctrl->dma.physBase + kDmaOffInputCtx;
    otgZeroMem(inCtxVirt, static_cast<size_t>(ctxSz) * 3U);

    // Input Control Context: Add A1 (EP0 Context) only
    writeLe32(inCtxVirt + 4U, UINT32_C(1) << 1U);

    // Copy current Output EP0 Context (index 1 in Output Device Context) into Input EP0 Context (index 2)
    uint8_t *devCtxVirt = ctrl->dma.virtBase + kDmaOffDevCtxBase + (devIndex * kDmaDevCtxStride);
    doCacheFlush(ops, devCtxVirt + ctxSz,
                 ctrl->dma.physBase + kDmaOffDevCtxBase + (devIndex * kDmaDevCtxStride) + ctxSz, ctxSz);
    uint8_t *ep0Ctx = inCtxVirt + (2U * ctxSz);
    otgCopyMem(ep0Ctx, devCtxVirt + ctxSz, ctxSz);
    const uint32_t ep0Dw1 = (UINT32_C(3) << 1U) | (UINT32_C(4) << 3U) | (static_cast<uint32_t>(newEp0Mps) << 16U);
    writeLe32(ep0Ctx + 4U, ep0Dw1);
    writeLe32(ep0Ctx + 16U, 8U);
    doCacheFlush(ops, inCtxVirt, inCtxPhys, static_cast<size_t>(ctxSz) * 3U);

    const uint32_t cmdCtrl = (TB376FC_XHCI_TRB_EVAL_CTX << 10U) |
                             (static_cast<uint32_t>(dev->slotId) << 24U);
    const int rc = submitXhciCommand(ctrl, ops,
                                     static_cast<uint32_t>(inCtxPhys & UINT64_C(0xffffffff)),
                                     static_cast<uint32_t>((inCtxPhys >> 32U) & UINT64_C(0xffffffff)),
                                     0U, cmdCtrl, nullptr, false);
    if (rc == TB376FC_OTG_OK) {
        ctrl->ep0EvalCount += 1U;
    }
    return rc;
}

int xhciResetAndAdvanceEndpoint(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint8_t epAddr,
    uint32_t ringKind) {
    if (!ctrl || !ops || devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid) {
        return TB376FC_OTG_ERR_ARG;
    }
    Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    const uint8_t dci = (epAddr == 0U) ? 1U : epAddrToDci(epAddr);
    if (dci == 0U || dci > 31U) {
        return TB376FC_OTG_ERR_ARG;
    }

    // 1. RESET_ENDPOINT (TRB 14) transitions endpoint from Halted -> Stopped
    const uint32_t rstCtrl = (TB376FC_XHCI_TRB_RESET_EP << 10U) |
                             (static_cast<uint32_t>(dci) << 16U) |
                             (static_cast<uint32_t>(dev->slotId) << 24U);
    (void)submitXhciCommand(ctrl, ops, 0U, 0U, 0U, rstCtrl, nullptr, false);

    // 2. SET_TR_DEQUEUE_POINTER (TRB 16) advances controller past the stalled/errored TRB
    const uint32_t ringOff = ringPhysOffsetForSlot(devIndex, ringKind);
    uint32_t enqIdx = 0U;
    uint8_t cyc = 1U;
    if (ringKind == 0U) {
        enqIdx = dev->ep0EnqIdx;
        cyc    = dev->ep0Cycle;
    } else if (ringKind == 1U) {
        enqIdx = dev->dataInEnqIdx;
        cyc    = dev->dataInCycle;
    } else if (ringKind == 2U) {
        enqIdx = dev->dataOutEnqIdx;
        cyc    = dev->dataOutCycle;
    } else {
        enqIdx = dev->hid2InEnqIdx;
        cyc    = dev->hid2InCycle;
    }
    const uint64_t deqPtr = (ctrl->dma.physBase + ringOff +
                             (static_cast<uint64_t>(enqIdx) * sizeof(Tb376fcXhciTrb))) |
                            static_cast<uint64_t>(cyc & 1U);
    const uint32_t deqCtrl = (TB376FC_XHCI_TRB_SET_TR_DEQ << 10U) |
                             (static_cast<uint32_t>(dci) << 16U) |
                             (static_cast<uint32_t>(dev->slotId) << 24U);
    const int rc = submitXhciCommand(ctrl, ops,
                                     static_cast<uint32_t>(deqPtr & UINT64_C(0xffffffff)),
                                     static_cast<uint32_t>((deqPtr >> 32U) & UINT64_C(0xffffffff)),
                                     0U, deqCtrl, nullptr, false);
    ctrl->epResetCount += 1U;
    return rc;
}

int xhciReadCapabilities(Tb376fcOtgController *ctrl, const Tb376fcOtgMmioOps *ops) {
    uint32_t capLenVer = 0U;
    int rc = readDwc3Reg(ops, TB376FC_XHCI_CAP_CAPLENGTH_VER, &capLenVer);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    ctrl->capLength  = capLenVer & 0xffU;
    ctrl->hciVersion = static_cast<uint16_t>((capLenVer >> 16U) & 0xffffU);
    if (ctrl->capLength < 0x20U || ctrl->capLength > 0x100U || (ctrl->capLength & 3U) != 0U) {
        return TB376FC_OTG_ERR_HW_ABSENT;
    }

    if (readDwc3Reg(ops, TB376FC_XHCI_CAP_HCSPARAMS1, &ctrl->hcsParams1) != TB376FC_OTG_OK ||
        readDwc3Reg(ops, TB376FC_XHCI_CAP_HCSPARAMS2, &ctrl->hcsParams2) != TB376FC_OTG_OK ||
        readDwc3Reg(ops, TB376FC_XHCI_CAP_HCSPARAMS3, &ctrl->hcsParams3) != TB376FC_OTG_OK ||
        readDwc3Reg(ops, TB376FC_XHCI_CAP_HCCPARAMS1, &ctrl->hccParams1) != TB376FC_OTG_OK ||
        readDwc3Reg(ops, TB376FC_XHCI_CAP_DBOFF, &ctrl->dbOff) != TB376FC_OTG_OK ||
        readDwc3Reg(ops, TB376FC_XHCI_CAP_RTSOFF, &ctrl->rtsOff) != TB376FC_OTG_OK) {
        return TB376FC_OTG_ERR_MMIO;
    }
    ctrl->dbOff  &= ~UINT32_C(0x3);
    ctrl->rtsOff &= ~UINT32_C(0x1f);
    if (ctrl->dbOff < ctrl->capLength || ctrl->dbOff + 64U > TB376FC_OTG_DWC3_WINDOW_SIZE ||
        ctrl->rtsOff < ctrl->capLength || ctrl->rtsOff + 0x80U > TB376FC_OTG_DWC3_WINDOW_SIZE) {
        return TB376FC_OTG_ERR_HW_ABSENT;
    }

    ctrl->maxSlots = ctrl->hcsParams1 & 0xffU;
    ctrl->maxPorts = (ctrl->hcsParams1 >> 24U) & 0xffU;
    if (ctrl->maxSlots == 0U || ctrl->maxPorts == 0U) {
        return TB376FC_OTG_ERR_HW_ABSENT;
    }
    if (ctrl->maxSlots > TB376FC_XHCI_MAX_SLOTS) {
        ctrl->maxSlots = TB376FC_XHCI_MAX_SLOTS;
    }
    if (ctrl->maxPorts > TB376FC_XHCI_MAX_PORTS) {
        ctrl->maxPorts = TB376FC_XHCI_MAX_PORTS;
    }

    const uint32_t spHi = (ctrl->hcsParams2 >> 21U) & 0x1fU;
    const uint32_t spLo = (ctrl->hcsParams2 >> 27U) & 0x1fU;
    ctrl->maxScratchpads = (spHi << 5U) | spLo;
    if (ctrl->maxScratchpads > TB376FC_XHCI_MAX_SCRATCHPADS) {
        return TB376FC_OTG_ERR_NOMEM;
    }

    ctrl->ctxSize = ((ctrl->hccParams1 & (UINT32_C(1) << 2U)) != 0U) ? 64U : 32U;
    return TB376FC_OTG_OK;
}

int xhciHaltAndReset(Tb376fcOtgController *ctrl, const Tb376fcOtgMmioOps *ops) {
    const uint32_t op = ctrl->capLength;
    const uint32_t loops = (ctrl->cmdTimeoutLoops > 0U) ? ctrl->cmdTimeoutLoops : kDefaultCmdTimeoutLoops;

    uint32_t usbcmd = 0U;
    int rc = readDwc3Reg(ops, op + TB376FC_XHCI_OP_USBCMD, &usbcmd);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    rc = guardedWriteDwc3Reg(ctrl, ops, op + TB376FC_XHCI_OP_USBCMD, usbcmd & ~TB376FC_XHCI_CMD_RS, false);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    doDsb(ops);

    bool halted = false;
    for (uint32_t i = 0U; i < loops; ++i) {
        uint32_t sts = 0U;
        rc = readDwc3Reg(ops, op + TB376FC_XHCI_OP_USBSTS, &sts);
        if (rc != TB376FC_OTG_OK) {
            return rc;
        }
        if ((sts & TB376FC_XHCI_STS_HCH) != 0U) {
            halted = true;
            break;
        }
        doUdelay(ops, 1U);
    }
    if (!halted) {
        return TB376FC_OTG_ERR_TIMEOUT;
    }

    rc = guardedWriteDwc3Reg(ctrl, ops, op + TB376FC_XHCI_OP_USBCMD, TB376FC_XHCI_CMD_HCRST, false);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    doDsb(ops);

    for (uint32_t i = 0U; i < loops; ++i) {
        uint32_t cmd = 0U, sts = 0U;
        if (readDwc3Reg(ops, op + TB376FC_XHCI_OP_USBCMD, &cmd) != TB376FC_OTG_OK ||
            readDwc3Reg(ops, op + TB376FC_XHCI_OP_USBSTS, &sts) != TB376FC_OTG_OK) {
            return TB376FC_OTG_ERR_MMIO;
        }
        if ((cmd & TB376FC_XHCI_CMD_HCRST) == 0U && (sts & TB376FC_XHCI_STS_CNR) == 0U) {
            uint32_t pgReg = 0U;
            rc = readDwc3Reg(ops, op + TB376FC_XHCI_OP_PAGESIZE, &pgReg);
            if (rc != TB376FC_OTG_OK) {
                return rc;
            }
            ctrl->pageSize = ((pgReg & 0xffffU) != 0U) ? ((pgReg & 0xffffU) << 12U) : 4096U;
            return TB376FC_OTG_OK;
        }
        doUdelay(ops, 1U);
    }
    return TB376FC_OTG_ERR_TIMEOUT;
}

int xhciAddressDeviceEx(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint8_t slotId,
    uint8_t rootHubPortNum,
    uint8_t parentSlotId,
    uint8_t parentPortNum,
    uint8_t parentSpeed,
    uint8_t ttHubSlotId,
    uint8_t ttPortNum,
    uint8_t hubDepth,
    uint32_t routeString,
    uint8_t speed,
    bool bsr,
    uint16_t overrideEp0Mps,
    bool preserveEp0Ring) {
    if (devIndex >= TB376FC_XHCI_MAX_SLOTS || slotId == 0U || slotId > ctrl->maxSlots) {
        return TB376FC_OTG_ERR_ARG;
    }

    const uint32_t ctxSz = ctrl->ctxSize;
    uint8_t *devCtxVirt = ctrl->dma.virtBase + kDmaOffDevCtxBase + (devIndex * kDmaDevCtxStride);
    const uint64_t devCtxPhys = ctrl->dma.physBase + kDmaOffDevCtxBase + (devIndex * kDmaDevCtxStride);
    const uint32_t ep0RingOff = ringPhysOffsetForSlot(devIndex, 0U);
    const uint64_t ep0RingPhys = ctrl->dma.physBase + ep0RingOff;

    uint64_t ep0DeqPtr = ep0RingPhys | UINT64_C(1); // DCS = 1
    if (!preserveEp0Ring) {
        otgZeroMem(devCtxVirt, kDmaDevCtxStride);
        doCacheFlush(ops, devCtxVirt, devCtxPhys, kDmaDevCtxStride);

        // Point DCBAA[slotId] to Output Device Context
        uint8_t *dcbaaVirt = ctrl->dma.virtBase + kDmaOffDcbaa;
        writeLe64(dcbaaVirt + (static_cast<size_t>(slotId) * 8U), devCtxPhys);
        doCacheFlush(ops, dcbaaVirt + (static_cast<size_t>(slotId) * 8U),
                     ctrl->dma.physBase + kDmaOffDcbaa + (static_cast<uint64_t>(slotId) * 8U), 8U);

        // Initialize EP0 transfer ring
        initTrbRing(ctrl, ops, ep0RingOff, TB376FC_XHCI_XFER_RING_TRBS);
    } else {
        // xHCI §4.6.5 Default (BSR=1) -> Addressed (BSR=0): preserve current EP0 enqueue/cycle
        const Tb376fcOtgUsbDevice *curDev = &ctrl->devices[devIndex];
        ep0DeqPtr = (ep0RingPhys + (static_cast<uint64_t>(curDev->ep0EnqIdx) * sizeof(Tb376fcXhciTrb))) |
                    static_cast<uint64_t>(curDev->ep0Cycle & 1U);
    }

    // Construct Input Context (Control Context + Slot Context + EP0 Context)
    uint8_t *inCtxVirt = ctrl->dma.virtBase + kDmaOffInputCtx;
    const uint64_t inCtxPhys = ctrl->dma.physBase + kDmaOffInputCtx;
    otgZeroMem(inCtxVirt, static_cast<size_t>(ctxSz) * 33U);

    // Input Control Context (index 0): Add A0 (Slot) + A1 (EP0)
    writeLe32(inCtxVirt + 4U, (UINT32_C(1) << 0U) | (UINT32_C(1) << 1U));

    // Slot Context (index 1): RouteString[19:0], Speed[23:20], ContextEntries=1[31:27], RootHubPortNum[23:16]
    uint8_t *slotCtx = inCtxVirt + ctxSz;
    const uint32_t slotDw0 = (UINT32_C(1) << 27U) |
                             ((static_cast<uint32_t>(speed) & 0xfU) << 20U) |
                             (routeString & UINT32_C(0x000fffff));
    const uint32_t slotDw1 = (static_cast<uint32_t>(rootHubPortNum) & 0xffU) << 16U;
    uint32_t slotDw2 = 0U;
    // xHCI §6.2.2: LS/FS device behind a HS Hub (Tier-1 or Tier-2 cascade) requires nearest upstream HS TT
    if (ttHubSlotId > 0U && (speed == TB376FC_XHCI_SPEED_LS || speed == TB376FC_XHCI_SPEED_FS)) {
        slotDw2 = static_cast<uint32_t>(ttHubSlotId) |
                  (static_cast<uint32_t>(ttPortNum) << 8U);
    }
    writeLe32(slotCtx + 0U, slotDw0);
    writeLe32(slotCtx + 4U, slotDw1);
    writeLe32(slotCtx + 8U, slotDw2);

    // EP0 Context (index 2): CErr=3, EPType=4 (Control Bidir), MaxPacketSize, TRDeqPtr|DCS, AvgTRBLen=8
    const uint16_t ep0Mps = (overrideEp0Mps > 0U) ? overrideEp0Mps : defaultEp0MpsForSpeed(speed);
    uint8_t *ep0Ctx = inCtxVirt + (2U * ctxSz);
    const uint32_t ep0Dw1 = (UINT32_C(3) << 1U) | (UINT32_C(4) << 3U) | (static_cast<uint32_t>(ep0Mps) << 16U);
    writeLe32(ep0Ctx + 4U, ep0Dw1);
    writeLe64(ep0Ctx + 8U, ep0DeqPtr);
    writeLe32(ep0Ctx + 16U, 8U); // Average TRB Length = 8
    doCacheFlush(ops, inCtxVirt, inCtxPhys, static_cast<size_t>(ctxSz) * 3U);

    const uint32_t cmdCtrl = (TB376FC_XHCI_TRB_ADDRESS_DEVICE << 10U) |
                             (bsr ? TB376FC_XHCI_ADDR_DEV_BSR : 0U) |
                             (static_cast<uint32_t>(slotId) << 24U);
    int rc = submitXhciCommand(ctrl, ops,
                               static_cast<uint32_t>(inCtxPhys & UINT64_C(0xffffffff)),
                               static_cast<uint32_t>((inCtxPhys >> 32U) & UINT64_C(0xffffffff)),
                               0U, cmdCtrl, nullptr, false);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }

    Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    if (!preserveEp0Ring) {
        otgZeroMem(dev, sizeof(*dev));
        dev->valid          = true;
        dev->slotId         = slotId;
        dev->portNum        = rootHubPortNum;
        dev->rootHubPortNum = rootHubPortNum;
        dev->parentSlotId   = parentSlotId;
        dev->parentPortNum  = parentPortNum;
        dev->parentSpeed    = parentSpeed;
        dev->ttHubSlotId    = ttHubSlotId;
        dev->ttPortNum      = ttPortNum;
        dev->hubDepth       = hubDepth;
        dev->routeString    = routeString & UINT32_C(0x000fffff);
        dev->speed          = speed;
        dev->ep0Mps         = ep0Mps;
        dev->ep0EnqIdx      = 0U;
        dev->ep0Cycle       = 1U;
        dev->dataInCycle    = 1U;
        dev->dataOutCycle   = 1U;
        dev->hid2InCycle    = 1U;
    } else {
        dev->ep0Mps = ep0Mps;
    }
    return TB376FC_OTG_OK;
}

int xhciConfigureDataEndpoints(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex) {
    if (devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid) {
        return TB376FC_OTG_ERR_ARG;
    }
    Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    const uint32_t ctxSz = ctrl->ctxSize;

    uint8_t *inCtxVirt = ctrl->dma.virtBase + kDmaOffInputCtx;
    const uint64_t inCtxPhys = ctrl->dma.physBase + kDmaOffInputCtx;
    otgZeroMem(inCtxVirt, static_cast<size_t>(ctxSz) * 33U);

    // Copy current Slot Context from Output Device Context into Input Slot Context (index 1)
    uint8_t *devCtxVirt = ctrl->dma.virtBase + kDmaOffDevCtxBase + (devIndex * kDmaDevCtxStride);
    doCacheFlush(ops, devCtxVirt, ctrl->dma.physBase + kDmaOffDevCtxBase + (devIndex * kDmaDevCtxStride), ctxSz);
    otgCopyMem(inCtxVirt + ctxSz, devCtxVirt, ctxSz);

    uint32_t addFlags = UINT32_C(1) << 0U; // A0 (Slot Context)
    uint8_t maxDci = 1U;

    const uint8_t intInEp = (dev->hidIntInEp != 0U) ? dev->hidIntInEp : dev->hubIntInEp;
    const uint16_t intInMps = (dev->hidIntInEp != 0U) ? dev->hidIntInMps : dev->hubIntInMps;
    const uint8_t intInIv = (dev->hidIntInEp != 0U) ? dev->hidIntInInterval : dev->hubIntInInterval;
    uint8_t primaryIntDci = 0U;
    if (intInEp != 0U) {
        const uint8_t dci = epAddrToDci(intInEp);
        if (dci >= 2U && dci <= 31U) {
            const uint32_t ringOff = ringPhysOffsetForSlot(devIndex, 1U);
            const uint64_t ringPhys = ctrl->dma.physBase + ringOff;
            initTrbRing(ctrl, ops, ringOff, TB376FC_XHCI_XFER_RING_TRBS);
            dev->dataInEnqIdx = 0U;
            dev->dataInCycle  = 1U;

            uint8_t *epCtx = inCtxVirt + (static_cast<size_t>(dci + 1U) * ctxSz);
            const uint32_t interval = encodeXhciIntInterval(dev->speed, intInIv);
            const uint16_t mps = (intInMps > 0U) ? intInMps : 8U;
            writeLe32(epCtx + 0U, (interval & 0xffU) << 16U);
            // CErr=3, EPType=7 (Interrupt IN), MaxPacketSize
            writeLe32(epCtx + 4U, (UINT32_C(3) << 1U) | (UINT32_C(7) << 3U) | (static_cast<uint32_t>(mps) << 16U));
            writeLe64(epCtx + 8U, ringPhys | UINT64_C(1));
            writeLe32(epCtx + 16U, static_cast<uint32_t>(mps) | (static_cast<uint32_t>(mps) << 16U));
            addFlags |= (UINT32_C(1) << dci);
            primaryIntDci = dci;
            if (dci > maxDci) maxDci = dci;
        }
    }

    // Optional secondary Boot HID Interrupt IN endpoint on composite USB devices (e.g. KBD+Mouse dongle)
    if (dev->hid2IntInEp != 0U) {
        const uint8_t dci2 = epAddrToDci(dev->hid2IntInEp);
        if (dci2 >= 2U && dci2 <= 31U && dci2 != primaryIntDci) {
            const uint32_t ringOff = ringPhysOffsetForSlot(devIndex, 3U);
            const uint64_t ringPhys = ctrl->dma.physBase + ringOff;
            initTrbRing(ctrl, ops, ringOff, TB376FC_XHCI_XFER_RING_TRBS);
            dev->hid2InEnqIdx = 0U;
            dev->hid2InCycle  = 1U;

            uint8_t *epCtx = inCtxVirt + (static_cast<size_t>(dci2 + 1U) * ctxSz);
            const uint32_t interval = encodeXhciIntInterval(dev->speed, dev->hid2IntInInterval);
            const uint16_t mps = (dev->hid2IntInMps > 0U) ? dev->hid2IntInMps : 8U;
            writeLe32(epCtx + 0U, (interval & 0xffU) << 16U);
            writeLe32(epCtx + 4U, (UINT32_C(3) << 1U) | (UINT32_C(7) << 3U) | (static_cast<uint32_t>(mps) << 16U));
            writeLe64(epCtx + 8U, ringPhys | UINT64_C(1));
            writeLe32(epCtx + 16U, static_cast<uint32_t>(mps) | (static_cast<uint32_t>(mps) << 16U));
            addFlags |= (UINT32_C(1) << dci2);
            if (dci2 > maxDci) maxDci = dci2;
        }
    }

    if (dev->mscBulkInEp != 0U) {
        const uint8_t dci = epAddrToDci(dev->mscBulkInEp);
        if (dci >= 2U && dci <= 31U) {
            const uint32_t ringOff = ringPhysOffsetForSlot(devIndex, 1U);
            const uint64_t ringPhys = ctrl->dma.physBase + ringOff;
            initTrbRing(ctrl, ops, ringOff, TB376FC_XHCI_XFER_RING_TRBS);
            dev->dataInEnqIdx = 0U;
            dev->dataInCycle  = 1U;

            uint8_t *epCtx = inCtxVirt + (static_cast<size_t>(dci + 1U) * ctxSz);
            const uint16_t mps = (dev->mscBulkInMps > 0U) ? dev->mscBulkInMps : 512U;
            // CErr=3, EPType=6 (Bulk IN), MaxPacketSize
            writeLe32(epCtx + 4U, (UINT32_C(3) << 1U) | (UINT32_C(6) << 3U) | (static_cast<uint32_t>(mps) << 16U));
            writeLe64(epCtx + 8U, ringPhys | UINT64_C(1));
            writeLe32(epCtx + 16U, static_cast<uint32_t>(mps));
            addFlags |= (UINT32_C(1) << dci);
            if (dci > maxDci) maxDci = dci;
        }
    }

    if (dev->mscBulkOutEp != 0U) {
        const uint8_t dci = epAddrToDci(dev->mscBulkOutEp);
        if (dci >= 2U && dci <= 31U) {
            const uint32_t ringOff = ringPhysOffsetForSlot(devIndex, 2U);
            const uint64_t ringPhys = ctrl->dma.physBase + ringOff;
            initTrbRing(ctrl, ops, ringOff, TB376FC_XHCI_XFER_RING_TRBS);
            dev->dataOutEnqIdx = 0U;
            dev->dataOutCycle  = 1U;

            uint8_t *epCtx = inCtxVirt + (static_cast<size_t>(dci + 1U) * ctxSz);
            const uint16_t mps = (dev->mscBulkOutMps > 0U) ? dev->mscBulkOutMps : 512U;
            // CErr=3, EPType=2 (Bulk OUT), MaxPacketSize
            writeLe32(epCtx + 4U, (UINT32_C(3) << 1U) | (UINT32_C(2) << 3U) | (static_cast<uint32_t>(mps) << 16U));
            writeLe64(epCtx + 8U, ringPhys | UINT64_C(1));
            writeLe32(epCtx + 16U, static_cast<uint32_t>(mps));
            addFlags |= (UINT32_C(1) << dci);
            if (dci > maxDci) maxDci = dci;
        }
    }

    if (maxDci <= 1U && !dev->isHub) {
        return TB376FC_OTG_OK;
    }

    // Update Input Control Context Add Flags & Slot Context (preserving RouteString/TT + Hub bits)
    writeLe32(inCtxVirt + 4U, addFlags);
    uint8_t *slotCtx = inCtxVirt + ctxSz;
    uint32_t slotDw0 = (static_cast<uint32_t>(maxDci) << 27U) |
                       ((static_cast<uint32_t>(dev->speed) & 0xfU) << 20U) |
                       (dev->routeString & UINT32_C(0x000fffff));
    uint32_t slotDw1 = (static_cast<uint32_t>(dev->rootHubPortNum) & 0xffU) << 16U;
    uint32_t slotDw2 = 0U;
    if (dev->isHub) {
        slotDw0 |= (UINT32_C(1) << 26U); // Hub bit
        // Bug 1C: Force MTT=0 (Single-TT) to match Alt 0 hub interface binding (parse_config_desc
        // binds altSet=0 and never sends SET_INTERFACE(0, 1); Single-TT is mandatory on 100% of USB 2.0
        // HS hubs and avoids xHCI §6.2.2 MTT=1 parent / MTT=0 LS/FS child mismatch!).
        slotDw0 &= ~(UINT32_C(1) << 25U);
        slotDw1 |= (static_cast<uint32_t>(dev->hubNumPorts) << 24U);
        if (dev->speed == TB376FC_XHCI_SPEED_HS) {
            slotDw2 |= (static_cast<uint32_t>(dev->hubTtThinkTime & 0x3U) << 16U);
        } else if (dev->ttHubSlotId > 0U &&
                   (dev->speed == TB376FC_XHCI_SPEED_LS || dev->speed == TB376FC_XHCI_SPEED_FS)) {
            slotDw2 = static_cast<uint32_t>(dev->ttHubSlotId) |
                      (static_cast<uint32_t>(dev->ttPortNum) << 8U);
        }
    } else if (dev->ttHubSlotId > 0U &&
               (dev->speed == TB376FC_XHCI_SPEED_LS || dev->speed == TB376FC_XHCI_SPEED_FS)) {
        slotDw2 = static_cast<uint32_t>(dev->ttHubSlotId) |
                  (static_cast<uint32_t>(dev->ttPortNum) << 8U);
    }
    writeLe32(slotCtx + 0U, slotDw0);
    writeLe32(slotCtx + 4U, slotDw1);
    writeLe32(slotCtx + 8U, slotDw2);
    doCacheFlush(ops, inCtxVirt, inCtxPhys, static_cast<size_t>(ctxSz) * (static_cast<size_t>(maxDci) + 2U));

    const uint32_t cmdCtrl = (TB376FC_XHCI_TRB_CONFIG_EP << 10U) |
                             (static_cast<uint32_t>(dev->slotId) << 24U);
    return submitXhciCommand(ctrl, ops,
                             static_cast<uint32_t>(inCtxPhys & UINT64_C(0xffffffff)),
                             static_cast<uint32_t>((inCtxPhys >> 32U) & UINT64_C(0xffffffff)),
                             0U, cmdCtrl, nullptr, false);
}

inline bool isXhciHaltingXferCc(uint32_t cc) {
    // xHCI 1.2 §4.10.2.3 & Table 6-90: completion codes that transition an endpoint to Halted
    return cc == TB376FC_XHCI_CC_STALL ||
           cc == TB376FC_XHCI_CC_XACT_ERR ||
           cc == TB376FC_XHCI_CC_BABBLE ||
           cc == TB376FC_XHCI_CC_TRB_ERR ||
           cc == TB376FC_XHCI_CC_SPLIT_XACT_ERR;
}

int xhciNormalTransfer(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint8_t epAddr,
    uint32_t ringKind,
    uint32_t dmaBufOff,
    uint32_t transferLen,
    uint32_t *outActualLen) {
    if (!ctrl || !ops || devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid || epAddr == 0U) {
        return TB376FC_OTG_ERR_ARG;
    }
    Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    const uint8_t dci = epAddrToDci(epAddr);
    const uint32_t ringOff = ringPhysOffsetForSlot(devIndex, ringKind);
    uint32_t *enqPtr = (ringKind == 1U) ? &dev->dataInEnqIdx
                     : ((ringKind == 2U) ? &dev->dataOutEnqIdx : &dev->hid2InEnqIdx);
    uint8_t *cycPtr  = (ringKind == 1U) ? &dev->dataInCycle
                     : ((ringKind == 2U) ? &dev->dataOutCycle : &dev->hid2InCycle);

    const uint64_t bufPhys = ctrl->dma.physBase + dmaBufOff;
    uint8_t *bufVirt = ctrl->dma.virtBase + dmaBufOff;
    if (transferLen > 0U) {
        doCacheFlush(ops, bufVirt, bufPhys, transferLen);
    }

    const uint32_t trbCtrl = (TB376FC_XHCI_TRB_NORMAL << 10U) |
                             (UINT32_C(1) << 5U) | // IOC
                             (UINT32_C(1) << 2U);  // ISP
    enqueueTrb(ctrl, ops, ringOff, TB376FC_XHCI_XFER_RING_TRBS, enqPtr, cycPtr,
               static_cast<uint32_t>(bufPhys & UINT64_C(0xffffffff)),
               static_cast<uint32_t>((bufPhys >> 32U) & UINT64_C(0xffffffff)),
               transferLen & UINT32_C(0x1ffff), trbCtrl);

    int rc = guardedWriteDwc3Reg(ctrl, ops, ctrl->dbOff + (static_cast<uint32_t>(dev->slotId) * 4U),
                                 static_cast<uint32_t>(dci), false);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    doDsb(ops);

    Tb376fcXhciTrb evt;
    otgZeroMem(&evt, sizeof(evt));
    otgZeroMem(&ctrl->lastEvt, sizeof(ctrl->lastEvt));
    ctrl->lastEvtCc = 0U;
    rc = pollEventRingMatch(ctrl, ops, TB376FC_XHCI_TRB_EVT_TRANSFER, dev->slotId, dci, 0U, &evt, false);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    const uint32_t cc = (evt.status >> 24U) & 0xffU;
    if (cc != TB376FC_XHCI_CC_SUCCESS && cc != TB376FC_XHCI_CC_SHORT_PACKET) {
        // Bug 1C: Recover Halted Bulk/Interrupt endpoint on STALL/XACT_ERR/BABBLE via
        // xHCI RESET_ENDPOINT + SET_TR_DEQUEUE_POINTER, plus USB CLEAR_FEATURE(ENDPOINT_HALT) on STALL,
        // preserving lastEvt / lastEvtCc so callers (MSC BOT §6.7.2) know a STALL occurred!
        const Tb376fcXhciTrb failEvt = evt;
        const uint8_t failCc = static_cast<uint8_t>(cc);
        if (isXhciHaltingXferCc(cc)) {
            (void)xhciResetAndAdvanceEndpoint(ctrl, ops, devIndex, epAddr, ringKind);
            if (cc == TB376FC_XHCI_CC_STALL) {
                const uint8_t clrHalt[8] = {0x02U, 0x01U, 0x00U, 0x00U, epAddr, 0x00U, 0x00U, 0x00U};
                (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, clrHalt, nullptr, 0U, false, nullptr);
            }
        }
        ctrl->lastEvt   = failEvt;
        ctrl->lastEvtCc = failCc;
        return TB376FC_OTG_ERR_XHCI_XFER;
    }
    const uint32_t residual = evt.status & UINT32_C(0x00ffffff);
    const uint32_t actual = (residual <= transferLen) ? (transferLen - residual) : 0U;
    if (transferLen > 0U) {
        doCacheFlush(ops, bufVirt, bufPhys, transferLen);
    }
    if (outActualLen) {
        *outActualLen = actual;
    }
    ctrl->transfersCompleted += 1U;
    return TB376FC_OTG_OK;
}

int xhciResetRootHubPort(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t portIdx,
    uint8_t *outSpeed) {
    const uint32_t portOff = ctrl->capLength + TB376FC_XHCI_OP_PORTSC(portIdx);
    uint32_t portsc = 0U;
    int rc = readDwc3Reg(ops, portOff, &portsc);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    if ((portsc & TB376FC_XHCI_PORTSC_CCS) == 0U) {
        return TB376FC_OTG_ERR_NO_DEVICE;
    }

    // Ensure Port Power (PP) is preserved and never accidentally write 1 to PED (bit 1)!
    const uint32_t speedNow = (portsc & TB376FC_XHCI_PORTSC_SPEED_MASK) >> TB376FC_XHCI_PORTSC_SPEED_SHIFT;
    if ((portsc & TB376FC_XHCI_PORTSC_PED) != 0U && speedNow >= TB376FC_XHCI_SPEED_SS) {
        // SuperSpeed USB3 ports train automatically into U0/PED=1; clear W1C change bits only
        const uint32_t clrVal = (portsc & TB376FC_XHCI_PORTSC_PRESERVE_MASK) |
                                (portsc & TB376FC_XHCI_PORTSC_W1C_MASK);
        (void)guardedWriteDwc3Reg(ctrl, ops, portOff, clrVal, false);
        *outSpeed = static_cast<uint8_t>(speedNow);
        return TB376FC_OTG_OK;
    }

    // USB2 (LS/FS/HS) port reset: preserve PP, clear CSC, set PR (bit 4)
    const uint32_t resetVal = (portsc & TB376FC_XHCI_PORTSC_PRESERVE_MASK) |
                              TB376FC_XHCI_PORTSC_CSC | TB376FC_XHCI_PORTSC_PR;
    rc = guardedWriteDwc3Reg(ctrl, ops, portOff, resetVal, false);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    doDsb(ops);

    const uint32_t loops = (ctrl->cmdTimeoutLoops > 0U) ? ctrl->cmdTimeoutLoops : kDefaultCmdTimeoutLoops;
    for (uint32_t i = 0U; i < loops; ++i) {
        rc = readDwc3Reg(ops, portOff, &portsc);
        if (rc != TB376FC_OTG_OK) {
            return rc;
        }
        if ((portsc & TB376FC_XHCI_PORTSC_PR) == 0U &&
            ((portsc & TB376FC_XHCI_PORTSC_PRC) != 0U || (portsc & TB376FC_XHCI_PORTSC_PED) != 0U)) {
            const uint32_t ackVal = (portsc & TB376FC_XHCI_PORTSC_PRESERVE_MASK) |
                                    TB376FC_XHCI_PORTSC_PRC | TB376FC_XHCI_PORTSC_CSC;
            (void)guardedWriteDwc3Reg(ctrl, ops, portOff, ackVal, false);
            if ((portsc & TB376FC_XHCI_PORTSC_PED) == 0U) {
                return TB376FC_OTG_ERR_NO_DEVICE;
            }
            const uint32_t spd = (portsc & TB376FC_XHCI_PORTSC_SPEED_MASK) >> TB376FC_XHCI_PORTSC_SPEED_SHIFT;
            *outSpeed = static_cast<uint8_t>((spd != 0U) ? spd : TB376FC_XHCI_SPEED_FS);
            return TB376FC_OTG_OK;
        }
        doUdelay(ops, 10U);
    }
    return TB376FC_OTG_ERR_TIMEOUT;
}

} // namespace

extern "C" int tb376fc_usb_otg_enter_host_mode(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    const Tb376fcOtgDmaArena *dma) {
    if (!ctrl || !ctrl->initialized || !ops || !ops->read32 || !ops->write32 || !dma || !dma->virtBase) {
        return TB376FC_OTG_ERR_ARG;
    }

    // HARD GATE: Strictly refuse Host transition unless DRD policy explicitly unlocked & authorized!
    if (ctrl->deviceModeLocked || !ctrl->hostSwapAuthorized) {
        ctrl->blockedHostSwaps += 1U;
        __atomic_fetch_add(&tb376fc_usb_otg_blocked_host_swaps, 1U, __ATOMIC_RELAXED);
        return TB376FC_OTG_ERR_DEVICE_LOCKED;
    }

    if (dma->totalBytes < TB376FC_XHCI_DMA_ARENA_BYTES ||
        !tb376fc_usb_otg_validate_dma36(dma->physBase, dma->totalBytes, 4096ULL)) {
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                             0x0403U, static_cast<uint32_t>(TB376FC_OTG_ERR_DMA_BOUNDS),
                             static_cast<uint32_t>(dma->physBase >> 32U),
                             static_cast<uint32_t>(dma->physBase & UINT64_C(0xffffffff)));
        return TB376FC_OTG_ERR_DMA_BOUNDS;
    }

    ctrl->dma.virtBase   = dma->virtBase;
    ctrl->dma.physBase   = dma->physBase;
    ctrl->dma.totalBytes = dma->totalBytes;
    otgZeroMem(ctrl->dma.virtBase, TB376FC_XHCI_DMA_ARENA_BYTES);

    // 1. Transition DWC3 core to Host mode (PRTCAPDIR=1); roll back if mid-transition fails
    int rc = dwc3SwitchToHost(ctrl, ops);
    if (rc != TB376FC_OTG_OK) {
        if (ctrl->savedRegsValid) {
            dwc3RollbackToDevice(ctrl, ops);
        }
        return rc;
    }

    // 2. Read xHCI capability registers and HCRST controller (roll back to Device mode on any failure!)
    rc = xhciReadCapabilities(ctrl, ops);
    if (rc != TB376FC_OTG_OK) {
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                             0x0404U, static_cast<uint32_t>(rc), ctrl->capLength, ctrl->hcsParams1);
        dwc3RollbackToDevice(ctrl, ops);
        return rc;
    }
    // Verify xHCI 64-bit Addressing Capability (HCCPARAMS1.AC64 bit 0) whenever DMA spans > 4 GiB!
    if ((dma->physBase + dma->totalBytes > TB376FC_OTG_DMA32_LIMIT) &&
        ((ctrl->hccParams1 & UINT32_C(1)) == 0U)) {
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                             0x0403U, static_cast<uint32_t>(TB376FC_OTG_ERR_DMA_BOUNDS),
                             ctrl->hccParams1, static_cast<uint32_t>(dma->physBase >> 32U));
        dwc3RollbackToDevice(ctrl, ops);
        return TB376FC_OTG_ERR_DMA_BOUNDS;
    }
    rc = xhciHaltAndReset(ctrl, ops);
    if (rc != TB376FC_OTG_OK) {
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                             0x0404U, static_cast<uint32_t>(rc), ctrl->hciVersion, ctrl->hccParams1);
        dwc3RollbackToDevice(ctrl, ops);
        return rc;
    }

    const uint32_t op = ctrl->capLength;
    const uint32_t rt = ctrl->rtsOff;

    // 3. Program CONFIG.MaxSlotsEn & DNCTRL
    rc = guardedWriteDwc3Reg(ctrl, ops, op + TB376FC_XHCI_OP_CONFIG, ctrl->maxSlots, false);
    if (rc != TB376FC_OTG_OK) {
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                             0x0405U, static_cast<uint32_t>(rc), 1U, ctrl->maxSlots);
        dwc3RollbackToDevice(ctrl, ops);
        return rc;
    }
    (void)guardedWriteDwc3Reg(ctrl, ops, op + TB376FC_XHCI_OP_DNCTRL, 0U, false);

    // 4. Setup DCBAA & optional Scratchpad Buffer Array at DCBAA[0]
    if (ctrl->maxScratchpads > 0U) {
        uint8_t *spArrVirt = ctrl->dma.virtBase + kDmaOffScratchArr;
        const uint64_t spArrPhys = ctrl->dma.physBase + kDmaOffScratchArr;
        for (uint32_t i = 0U; i < ctrl->maxScratchpads; ++i) {
            const uint64_t pgPhys = ctrl->dma.physBase + kDmaOffScratchPages + (static_cast<uint64_t>(i) * 4096ULL);
            writeLe64(spArrVirt + (static_cast<size_t>(i) * 8U), pgPhys);
        }
        writeLe64(ctrl->dma.virtBase + kDmaOffDcbaa, spArrPhys);
        doCacheFlush(ops, ctrl->dma.virtBase + kDmaOffScratchPages,
                     ctrl->dma.physBase + kDmaOffScratchPages,
                     static_cast<size_t>(ctrl->maxScratchpads) * 4096U);
        doCacheFlush(ops, spArrVirt, spArrPhys, static_cast<size_t>(ctrl->maxScratchpads) * 8U);
    }
    doCacheFlush(ops, ctrl->dma.virtBase + kDmaOffDcbaa, ctrl->dma.physBase + kDmaOffDcbaa, 256U);
    rc = guardedWriteDwc3Reg64(ctrl, ops, op + TB376FC_XHCI_OP_DCBAAP_LO, ctrl->dma.physBase + kDmaOffDcbaa, false);
    if (rc != TB376FC_OTG_OK) {
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                             0x0405U, static_cast<uint32_t>(rc), 2U, 0U);
        dwc3RollbackToDevice(ctrl, ops);
        return rc;
    }

    // 5. Setup Command Ring (CRCR | RCS=1)
    initTrbRing(ctrl, ops, kDmaOffCmdRing, TB376FC_XHCI_CMD_RING_TRBS);
    ctrl->cmdEnqIdx = 0U;
    ctrl->cmdCycle  = 1U;
    rc = guardedWriteDwc3Reg64(ctrl, ops, op + TB376FC_XHCI_OP_CRCR_LO,
                               (ctrl->dma.physBase + kDmaOffCmdRing) | TB376FC_XHCI_CRCR_RCS, false);
    if (rc != TB376FC_OTG_OK) {
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                             0x0405U, static_cast<uint32_t>(rc), 3U, 0U);
        dwc3RollbackToDevice(ctrl, ops);
        return rc;
    }

    // 6. Setup Event Ring Segment Table (ERST) + Interrupter 0 (ERSTSZ, ERDP, ERSTBA, IMOD, IMAN)
    const uint64_t evtRingPhys = ctrl->dma.physBase + kDmaOffEvtRing;
    uint8_t *erstVirt = ctrl->dma.virtBase + kDmaOffErst;
    const uint64_t erstPhys = ctrl->dma.physBase + kDmaOffErst;
    writeLe64(erstVirt + 0U, evtRingPhys);
    writeLe32(erstVirt + 8U, TB376FC_XHCI_EVT_RING_TRBS);
    writeLe32(erstVirt + 12U, 0U);
    doCacheFlush(ops, erstVirt, erstPhys, 16U);
    doCacheFlush(ops, ctrl->dma.virtBase + kDmaOffEvtRing, evtRingPhys,
                 static_cast<size_t>(TB376FC_XHCI_EVT_RING_TRBS) * sizeof(Tb376fcXhciTrb));

    ctrl->evtDeqIdx = 0U;
    ctrl->evtCycle  = 1U;
    if (guardedWriteDwc3Reg(ctrl, ops, rt + TB376FC_XHCI_RT_ERSTSZ(0U), 1U, false) != TB376FC_OTG_OK ||
        guardedWriteDwc3Reg64(ctrl, ops, rt + TB376FC_XHCI_RT_ERDP_LO(0U), evtRingPhys | TB376FC_XHCI_ERDP_EHB, false) != TB376FC_OTG_OK ||
        guardedWriteDwc3Reg64(ctrl, ops, rt + TB376FC_XHCI_RT_ERSTBA_LO(0U), erstPhys, false) != TB376FC_OTG_OK ||
        guardedWriteDwc3Reg(ctrl, ops, rt + TB376FC_XHCI_RT_IMOD(0U), 0U, false) != TB376FC_OTG_OK ||
        guardedWriteDwc3Reg(ctrl, ops, rt + TB376FC_XHCI_RT_IMAN(0U), TB376FC_XHCI_IMAN_IP | TB376FC_XHCI_IMAN_IE, false) != TB376FC_OTG_OK) {
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                             0x0405U, static_cast<uint32_t>(TB376FC_OTG_ERR_MMIO), 4U, rt);
        dwc3RollbackToDevice(ctrl, ops);
        return TB376FC_OTG_ERR_MMIO;
    }

    // 7. Start xHCI Host Controller (USBCMD.RS = 1 | INTE | HSEE) and verify HCH clears
    rc = guardedWriteDwc3Reg(ctrl, ops, op + TB376FC_XHCI_OP_USBCMD,
                             TB376FC_XHCI_CMD_RS | TB376FC_XHCI_CMD_INTE | TB376FC_XHCI_CMD_HSEE, false);
    if (rc != TB376FC_OTG_OK) {
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                             0x0405U, static_cast<uint32_t>(rc), 5U, 0U);
        dwc3RollbackToDevice(ctrl, ops);
        return rc;
    }
    doDsb(ops);

    const uint32_t loops = (ctrl->cmdTimeoutLoops > 0U) ? ctrl->cmdTimeoutLoops : kDefaultCmdTimeoutLoops;
    uint32_t lastSts = 0U;
    for (uint32_t i = 0U; i < loops; ++i) {
        uint32_t sts = 0U;
        rc = readDwc3Reg(ops, op + TB376FC_XHCI_OP_USBSTS, &sts);
        if (rc != TB376FC_OTG_OK) {
            tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                                 0x0406U, static_cast<uint32_t>(rc), 0U, 0U);
            dwc3RollbackToDevice(ctrl, ops);
            return rc;
        }
        lastSts = sts;
        if ((sts & TB376FC_XHCI_STS_HCH) == 0U) {
            ctrl->hostActive = true;
            ctrl->rootPortChangePending = false;
            __atomic_store_n(&tb376fc_usb_otg_host_active, 1U, __ATOMIC_RELEASE);
            __atomic_store_n(&tb376fc_usb_otg_device_locked, 0U, __ATOMIC_RELEASE);

            // Root hub port power: ensure PORTSC.PP (BIT 9) is asserted (never writing W1C bits)
            //           and wait up to 250 ms for 5V VBUS ramp & USB T_SIGATT attach (CCS=1), exiting early on attach!
            for (uint32_t p = 0U; p < ctrl->maxPorts; ++p) {
                const uint32_t pOff = op + TB376FC_XHCI_OP_PORTSC(p);
                uint32_t psc = 0U;
                if (readDwc3Reg(ops, pOff, &psc) == TB376FC_OTG_OK &&
                    (psc & TB376FC_XHCI_PORTSC_PP) == 0U) {
                    const uint32_t ppVal = (psc & TB376FC_XHCI_PORTSC_PRESERVE_MASK) | TB376FC_XHCI_PORTSC_PP;
                    (void)guardedWriteDwc3Reg(ctrl, ops, pOff, ppVal, false);
                }
            }
            doDsb(ops);
            for (uint32_t ms = 0U; ms < 25U; ++ms) {
                bool anyConnected = false;
                for (uint32_t p = 0U; p < ctrl->maxPorts; ++p) {
                    uint32_t psc = 0U;
                    if (readDwc3Reg(ops, op + TB376FC_XHCI_OP_PORTSC(p), &psc) == TB376FC_OTG_OK &&
                        (psc & TB376FC_XHCI_PORTSC_CCS) != 0U) {
                        anyConnected = true;
                        break;
                    }
                }
                if (anyConnected) {
                    break;
                }
                doUdelay(ops, 10000U); // 10 ms step -> max 250 ms settle
            }
            return TB376FC_OTG_OK;
        }
        doUdelay(ops, 1U);
    }
    tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                         0x0406U, static_cast<uint32_t>(TB376FC_OTG_ERR_TIMEOUT), lastSts, ctrl->hccParams1);
    dwc3RollbackToDevice(ctrl, ops);
    return TB376FC_OTG_ERR_TIMEOUT;
}

extern "C" int tb376fc_usb_otg_xhci_noop(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops) {
    if (!ctrl || !ops || !ctrl->hostActive) {
        return TB376FC_OTG_ERR_STATE;
    }
    return submitXhciCommand(ctrl, ops, 0U, 0U, 0U, (TB376FC_XHCI_TRB_NOOP_CMD << 10U), nullptr, false);
}

extern "C" int tb376fc_usb_otg_xhci_control_xfer(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    const uint8_t setupPkt[8],
    void *dataBuf,
    uint16_t dataLen,
    bool dirIn,
    uint32_t *outActualLen) {
    if (!ctrl || !ops || !ctrl->hostActive || !setupPkt ||
        devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (dataLen > 2048U || (dataLen > 0U && !dataBuf)) {
        return TB376FC_OTG_ERR_ARG;
    }

    Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    const uint32_t ep0RingOff = ringPhysOffsetForSlot(devIndex, 0U);
    uint8_t *bounceVirt = ctrl->dma.virtBase + kDmaOffCtrlData;
    const uint64_t bouncePhys = ctrl->dma.physBase + kDmaOffCtrlData;

    if (dataLen > 0U) {
        if (!dirIn) {
            otgCopyMem(bounceVirt, dataBuf, dataLen);
        } else {
            otgZeroMem(bounceVirt, dataLen);
        }
        doCacheFlush(ops, bounceVirt, bouncePhys, dataLen);
    }

    // 1. Setup Stage TRB (IDT = 1, length = 8, TRT = 0/2/3)
    const uint32_t trt = (dataLen == 0U) ? 0U : (dirIn ? 3U : 2U);
    const uint32_t setupCtrl = (TB376FC_XHCI_TRB_SETUP_STAGE << 10U) |
                               (UINT32_C(1) << 6U) | // IDT
                               (trt << 16U);
    enqueueTrb(ctrl, ops, ep0RingOff, TB376FC_XHCI_XFER_RING_TRBS,
               &dev->ep0EnqIdx, &dev->ep0Cycle,
               readLe32(setupPkt + 0U), readLe32(setupPkt + 4U), 8U, setupCtrl);

    // 2. Optional Data Stage TRB
    uint64_t dataTrbPhys = 0ULL;
    if (dataLen > 0U) {
        const uint32_t dataCtrl = (TB376FC_XHCI_TRB_DATA_STAGE << 10U) |
                                  (UINT32_C(1) << 2U) | // ISP
                                  (dirIn ? (UINT32_C(1) << 16U) : 0U);
        dataTrbPhys = enqueueTrb(ctrl, ops, ep0RingOff, TB376FC_XHCI_XFER_RING_TRBS,
                                 &dev->ep0EnqIdx, &dev->ep0Cycle,
                                 static_cast<uint32_t>(bouncePhys & UINT64_C(0xffffffff)),
                                 static_cast<uint32_t>((bouncePhys >> 32U) & UINT64_C(0xffffffff)),
                                 static_cast<uint32_t>(dataLen), dataCtrl);
    }

    // 3. Status Stage TRB (IOC = 1, DIR = 1 if no-data or OUT data, else 0)
    const bool statusDirIn = (dataLen == 0U) || (!dirIn);
    const uint32_t statusCtrl = (TB376FC_XHCI_TRB_STATUS_STAGE << 10U) |
                                (UINT32_C(1) << 5U) | // IOC
                                (statusDirIn ? (UINT32_C(1) << 16U) : 0U);
    (void)enqueueTrb(ctrl, ops, ep0RingOff, TB376FC_XHCI_XFER_RING_TRBS,
                     &dev->ep0EnqIdx, &dev->ep0Cycle, 0U, 0U, 0U, statusCtrl);

    // Ring Doorbell for Slot, DCI=1 (EP0)
    int rc = guardedWriteDwc3Reg(ctrl, ops, ctrl->dbOff + (static_cast<uint32_t>(dev->slotId) * 4U), 1U, false);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    doDsb(ops);

    Tb376fcXhciTrb evt;
    otgZeroMem(&evt, sizeof(evt));
    otgZeroMem(&ctrl->lastEvt, sizeof(ctrl->lastEvt));
    ctrl->lastEvtCc = 0U;
    rc = pollEventRingMatch(ctrl, ops, TB376FC_XHCI_TRB_EVT_TRANSFER, dev->slotId, 1U, 0U, &evt, false);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    uint32_t cc = (evt.status >> 24U) & 0xffU;
    uint32_t actual = 0U;

    // xHCI §4.10.1.1: On real silicon, a Control IN Data Stage with ISP=1 that returns a short packet
    // emits TWO Transfer Events: Data Stage (CC=SHORT_PACKET, param=dataTrbPhys, residual) followed
    // immediately by Status Stage (CC=SUCCESS). Drain the Status Stage event so the ring stays synced!
    const uint64_t evtTrbPhys = static_cast<uint64_t>(evt.paramLo) | (static_cast<uint64_t>(evt.paramHi) << 32U);
    if (cc == TB376FC_XHCI_CC_SHORT_PACKET && dataLen > 0U && dataTrbPhys != 0ULL && evtTrbPhys == dataTrbPhys) {
        const uint32_t residual = evt.status & UINT32_C(0x00ffffff);
        actual = (residual <= dataLen) ? (dataLen - residual) : 0U;
        Tb376fcXhciTrb stsEvt;
        otgZeroMem(&stsEvt, sizeof(stsEvt));
        const int stsRc = pollEventRingMatch(ctrl, ops, TB376FC_XHCI_TRB_EVT_TRANSFER, dev->slotId, 1U, 0U, &stsEvt, false);
        if (stsRc != TB376FC_OTG_OK) {
            return stsRc;
        }
        cc = (stsEvt.status >> 24U) & 0xffU;
        if (cc != TB376FC_XHCI_CC_SUCCESS && cc != TB376FC_XHCI_CC_SHORT_PACKET) {
            const Tb376fcXhciTrb failEvt = stsEvt;
            const uint8_t failCc = static_cast<uint8_t>(cc);
            if (isXhciHaltingXferCc(cc)) {
                (void)xhciResetAndAdvanceEndpoint(ctrl, ops, devIndex, 0U, 0U);
            }
            ctrl->lastEvt   = failEvt;
            ctrl->lastEvtCc = failCc;
            return TB376FC_OTG_ERR_XHCI_XFER;
        }
    } else if (cc == TB376FC_XHCI_CC_SUCCESS || cc == TB376FC_XHCI_CC_SHORT_PACKET) {
        const uint32_t residual = evt.status & UINT32_C(0x00ffffff);
        actual = (dataLen > 0U && residual <= dataLen) ? (dataLen - residual) : 0U;
    } else {
        // Recover Halted EP0 on halting completion codes so e.g. unsupported SET_IDLE or hub TT
        // split errors never wedge EP0. Preserve failing event & CC across EP0 reset for logging.
        const Tb376fcXhciTrb failEvt = evt;
        const uint8_t failCc = static_cast<uint8_t>(cc);
        if (isXhciHaltingXferCc(cc)) {
            (void)xhciResetAndAdvanceEndpoint(ctrl, ops, devIndex, 0U, 0U);
        }
        ctrl->lastEvt   = failEvt;
        ctrl->lastEvtCc = failCc;
        return TB376FC_OTG_ERR_XHCI_XFER;
    }

    if (dataLen > 0U && dirIn) {
        doCacheFlush(ops, bounceVirt, bouncePhys, dataLen);
        otgCopyMem(dataBuf, bounceVirt, actual);
    }
    if (outActualLen) {
        *outActualLen = actual;
    }
    ctrl->transfersCompleted += 1U;
    return TB376FC_OTG_OK;
}

extern "C" uint32_t tb376fc_usb_otg_xhci_encode_int_interval(uint8_t speed, uint8_t bInterval) {
    return encodeXhciIntInterval(speed, bInterval);
}

extern "C" int tb376fc_usb_otg_parse_config_desc(
    const uint8_t *cfgBuf,
    size_t cfgLen,
    Tb376fcOtgUsbDevice *dev) {
    if (!cfgBuf || !dev || cfgLen < 9U) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (cfgBuf[0] < 9U || cfgBuf[1] != TB376FC_USB_DESC_CONFIG) {
        return TB376FC_OTG_ERR_PROTO;
    }
    const uint16_t totalLen = readLe16(cfgBuf + 2U);
    const size_t scanLen = (static_cast<size_t>(totalLen) < cfgLen) ? static_cast<size_t>(totalLen) : cfgLen;
    dev->numInterfaces = cfgBuf[4];
    dev->configValue   = cfgBuf[5];

    // Clear parsed interface & endpoint fields cleanly before scanning
    dev->ifaceNum          = 0U;
    dev->ifaceClass        = 0U;
    dev->ifaceSubClass     = 0U;
    dev->ifaceProtocol     = 0U;
    dev->kind              = dev->isHub ? TB376FC_OTG_DEV_KIND_HUB : TB376FC_OTG_DEV_KIND_UNKNOWN;
    dev->hidIntInEp        = 0U;
    dev->hidIntInMps       = 0U;
    dev->hidIntInInterval  = 0U;
    dev->hidReportDescLen  = 0U;
    dev->hubIntInEp        = 0U;
    dev->hubIntInMps       = 0U;
    dev->hubIntInInterval  = 0U;
    dev->mscBulkInEp       = 0U;
    dev->mscBulkInMps      = 0U;
    dev->mscBulkOutEp      = 0U;
    dev->mscBulkOutMps     = 0U;
    dev->hid2Kind          = TB376FC_OTG_DEV_KIND_UNKNOWN;
    dev->hid2IfaceNum      = 0U;
    dev->hid2IntInEp       = 0U;
    dev->hid2IntInMps      = 0U;
    dev->hid2IntInInterval = 0U;
    dev->hidBootProtoOk    = false;
    dev->hid2BootProtoOk   = false;
    dev->hid2ReportDescLen = 0U;
    otgZeroMem(&dev->hidMouseLayout, sizeof(dev->hidMouseLayout));
    otgZeroMem(&dev->hid2MouseLayout, sizeof(dev->hid2MouseLayout));

    // Priority: HUB(4) > HID_BOOT(3) > MSC_BOT(2) > HID_OTHER(1) > UNKNOWN(0)
    // Allows composite keyboards/mice whose IF0 is Vendor/Media HID_OTHER and IF1/IF2 are Boot KBD+Mouse!
    uint8_t primaryPrio = 0U;
    // curTarget: 0 = ignore endpoints of this interface, 1 = primary interface, 2 = secondary composite Boot HID
    uint8_t curTarget = 0U;
    uint8_t curClass = 0U;

    size_t pos = 0U;
    while (pos + 2U <= scanLen) {
        const uint8_t bLen  = cfgBuf[pos + 0U];
        const uint8_t bType = cfgBuf[pos + 1U];
        if (bLen < 2U || pos + bLen > scanLen) {
            break;
        }
        if (bType == TB376FC_USB_DESC_INTERFACE && bLen >= 9U) {
            const uint8_t curIface = cfgBuf[pos + 2U];
            const uint8_t altSet   = cfgBuf[pos + 3U];
            curClass               = cfgBuf[pos + 5U];
            const uint8_t curSub   = cfgBuf[pos + 6U];
            const uint8_t curProto = cfgBuf[pos + 7U];
            curTarget = 0U;

            // Only bind default Alternate Setting 0 interfaces
            if (altSet == 0U) {
                Tb376fcOtgDeviceKind candKind = TB376FC_OTG_DEV_KIND_UNKNOWN;
                uint8_t candPrio = 0U;
                if (curClass == TB376FC_USB_CLASS_HUB) {
                    candKind = TB376FC_OTG_DEV_KIND_HUB;
                    candPrio = 4U;
                } else if (curClass == TB376FC_USB_CLASS_HID) {
                    if (curSub == TB376FC_USB_HID_SUBCLASS_BOOT && curProto == TB376FC_USB_HID_PROTO_KEYBOARD) {
                        candKind = TB376FC_OTG_DEV_KIND_HID_KBD;
                        candPrio = 3U;
                    } else if (curSub == TB376FC_USB_HID_SUBCLASS_BOOT && curProto == TB376FC_USB_HID_PROTO_MOUSE) {
                        candKind = TB376FC_OTG_DEV_KIND_HID_MOUSE;
                        candPrio = 3U;
                    } else {
                        candKind = TB376FC_OTG_DEV_KIND_HID_OTHER;
                        candPrio = 1U;
                    }
                } else if (curClass == TB376FC_USB_CLASS_MSC &&
                           curSub == TB376FC_USB_MSC_SUBCLASS_SCSI &&
                           curProto == TB376FC_USB_MSC_PROTO_BOT) {
                    candKind = TB376FC_OTG_DEV_KIND_MSC_BOT;
                    candPrio = 2U;
                }

                if (candPrio > primaryPrio) {
                    // Preserve displaced HID_OTHER (e.g. Non-Boot gaming mouse on IF0 before Boot KBD on IF1)
                    // into hid2 so GET_DESCRIPTOR(0x22) can promote it to HID_MOUSE if no Boot Mouse claims hid2!
                    if (candPrio == 3U &&
                        dev->kind == TB376FC_OTG_DEV_KIND_HID_OTHER &&
                        dev->hidIntInEp != 0U &&
                        dev->hid2Kind == TB376FC_OTG_DEV_KIND_UNKNOWN) {
                        dev->hid2Kind          = TB376FC_OTG_DEV_KIND_HID_OTHER;
                        dev->hid2IfaceNum      = dev->ifaceNum;
                        dev->hid2IntInEp       = dev->hidIntInEp;
                        dev->hid2IntInMps      = dev->hidIntInMps;
                        dev->hid2IntInInterval = dev->hidIntInInterval;
                        dev->hid2ReportDescLen = dev->hidReportDescLen;
                    }
                    // Upgrading primary (e.g. HID_OTHER on IF0 -> Boot KBD/Mouse on IF1):
                    // clear previously collected endpoints so interfaces never bleed together!
                    dev->hidIntInEp       = 0U;
                    dev->hidIntInMps      = 0U;
                    dev->hidIntInInterval = 0U;
                    dev->hidReportDescLen = 0U;
                    dev->hubIntInEp       = 0U;
                    dev->hubIntInMps      = 0U;
                    dev->hubIntInInterval = 0U;
                    dev->mscBulkInEp      = 0U;
                    dev->mscBulkInMps     = 0U;
                    dev->mscBulkOutEp     = 0U;
                    dev->mscBulkOutMps    = 0U;

                    dev->ifaceNum      = curIface;
                    dev->ifaceClass    = curClass;
                    dev->ifaceSubClass = curSub;
                    dev->ifaceProtocol = curProto;
                    dev->kind          = candKind;
                    if (candKind == TB376FC_OTG_DEV_KIND_HUB) {
                        dev->isHub = true;
                    }
                    primaryPrio = candPrio;
                    curTarget   = 1U;
                } else if (candPrio == 3U && primaryPrio == 3U &&
                           candKind != dev->kind &&
                           (dev->hid2Kind == TB376FC_OTG_DEV_KIND_UNKNOWN ||
                            dev->hid2Kind == TB376FC_OTG_DEV_KIND_HID_OTHER)) {
                    // Composite dual Boot HID (e.g. Boot KBD IF0 + Boot Mouse IF1 on combo dongle/kbd-trackpad)
                    dev->hid2Kind          = candKind;
                    dev->hid2IfaceNum      = curIface;
                    dev->hid2IntInEp       = 0U;
                    dev->hid2IntInMps      = 0U;
                    dev->hid2IntInInterval = 0U;
                    dev->hid2ReportDescLen = 0U;
                    curTarget              = 2U;
                } else if (candKind == TB376FC_OTG_DEV_KIND_HID_OTHER && primaryPrio == 3U &&
                           dev->hid2Kind == TB376FC_OTG_DEV_KIND_UNKNOWN) {
                    // Candidate Non-Boot HID secondary (e.g. Boot KBD IF0 + Non-Boot Mouse IF1);
                    // cleared during enumeration if Report Descriptor is not a Mouse.
                    dev->hid2Kind          = TB376FC_OTG_DEV_KIND_HID_OTHER;
                    dev->hid2IfaceNum      = curIface;
                    dev->hid2IntInEp       = 0U;
                    dev->hid2IntInMps      = 0U;
                    dev->hid2IntInInterval = 0U;
                    dev->hid2ReportDescLen = 0U;
                    curTarget              = 2U;
                }
            }
        } else if (bType == TB376FC_USB_DESC_HID && bLen >= 9U &&
                   curTarget != 0U && curClass == TB376FC_USB_CLASS_HID) {
            if (curTarget == 1U) {
                dev->hidReportDescLen = readLe16(cfgBuf + pos + 7U);
            } else if (curTarget == 2U) {
                dev->hid2ReportDescLen = readLe16(cfgBuf + pos + 7U);
            }
        } else if (bType == TB376FC_USB_DESC_ENDPOINT && bLen >= 7U && curTarget != 0U) {
            const uint8_t epAddr = cfgBuf[pos + 2U];
            const uint8_t attr   = static_cast<uint8_t>(cfgBuf[pos + 3U] & 0x03U);
            const uint16_t mps   = static_cast<uint16_t>(readLe16(cfgBuf + pos + 4U) & 0x07ffU);
            const uint8_t intv   = cfgBuf[pos + 6U];
            const bool isIn      = (epAddr & 0x80U) != 0U;

            if (curTarget == 1U) {
                if (curClass == TB376FC_USB_CLASS_HID && attr == 3U && isIn && dev->hidIntInEp == 0U) {
                    dev->hidIntInEp       = epAddr;
                    dev->hidIntInMps      = mps;
                    dev->hidIntInInterval = intv;
                } else if (curClass == TB376FC_USB_CLASS_HUB && attr == 3U && isIn && dev->hubIntInEp == 0U) {
                    dev->hubIntInEp       = epAddr;
                    dev->hubIntInMps      = mps;
                    dev->hubIntInInterval = intv;
                } else if (curClass == TB376FC_USB_CLASS_MSC && attr == 2U) {
                    if (isIn && dev->mscBulkInEp == 0U) {
                        dev->mscBulkInEp  = epAddr;
                        dev->mscBulkInMps = mps;
                    } else if (!isIn && dev->mscBulkOutEp == 0U) {
                        dev->mscBulkOutEp  = epAddr;
                        dev->mscBulkOutMps = mps;
                    }
                }
            } else if (curTarget == 2U) {
                if (curClass == TB376FC_USB_CLASS_HID && attr == 3U && isIn && dev->hid2IntInEp == 0U) {
                    dev->hid2IntInEp       = epAddr;
                    dev->hid2IntInMps      = mps;
                    dev->hid2IntInInterval = intv;
                }
            }
        }
        pos += bLen;
    }
    return TB376FC_OTG_OK;
}

namespace {

uint32_t findFreeDevIndex(const Tb376fcOtgController *ctrl) {
    if (!ctrl) {
        return TB376FC_XHCI_MAX_SLOTS;
    }
    const uint32_t lim = (ctrl->maxSlots < TB376FC_XHCI_MAX_SLOTS) ? ctrl->maxSlots : TB376FC_XHCI_MAX_SLOTS;
    for (uint32_t i = 0U; i < lim; ++i) {
        if (!ctrl->devices[i].valid) {
            return i;
        }
    }
    return TB376FC_XHCI_MAX_SLOTS;
}

void xhciDisableDevRecursive(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint32_t *ioRemovedMask) {
    if (!ctrl || !ops || devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid) {
        return;
    }
    const uint8_t mySlot = ctrl->devices[devIndex].slotId;
    const bool wasHub = ctrl->devices[devIndex].isHub;

    // Tear down any downstream children first so nested Tier-2 hubs never orphan slots
    if (wasHub && mySlot > 0U) {
        for (uint32_t c = 0U; c < TB376FC_XHCI_MAX_SLOTS; ++c) {
            if (c != devIndex && ctrl->devices[c].valid && ctrl->devices[c].parentSlotId == mySlot) {
                xhciDisableDevRecursive(ctrl, ops, c, ioRemovedMask);
            }
        }
    }

    if (mySlot > 0U) {
        const uint32_t cmdCtrl = (TB376FC_XHCI_TRB_DISABLE_SLOT << 10U) |
                                 (static_cast<uint32_t>(mySlot) << 24U);
        (void)submitXhciCommand(ctrl, ops, 0U, 0U, 0U, cmdCtrl, nullptr, true);
    }
    otgZeroMem(&ctrl->devices[devIndex], sizeof(ctrl->devices[devIndex]));
    if (ctrl->enumDeviceCount > 0U) {
        ctrl->enumDeviceCount -= 1U;
    }
    if (ioRemovedMask) {
        *ioRemovedMask |= (UINT32_C(1) << devIndex);
    }
}

struct XhciEnumLadderCfg {
    uint8_t stage;      // 0=baseline, 1=Stage A (+H2 delays/split/BSR1), 2=Stage B (+H1 stock regs)
    uint8_t attempt;    // 1..5+
    uint8_t setAddrMs;  // USB 2.0 §9.2.6.3 T_SETADDR_RECOVERY (0 baseline, 5 ms Stage A/B)
    bool    useSplit8;  // GET_DESCRIPTOR(Device, 8B) first before 18B
    bool    useBsr1;    // xHCI §4.3.3 BSR=1 -> GET_DESC(8) -> BSR=0 fallback
};

void logEnumStepErr(
    const Tb376fcOtgController *ctrl,
    uint32_t whereTag,
    const XhciEnumLadderCfg *cfg,
    int rc) {
    const uint32_t st  = cfg ? static_cast<uint32_t>(cfg->stage) : 0U;
    const uint32_t att = cfg ? static_cast<uint32_t>(cfg->attempt) : 0U;
    const uint32_t cc  = ctrl ? static_cast<uint32_t>(ctrl->lastEvtCc) : 0U;
    const uint32_t a1  = (st << 24U) | (att << 16U) | (cc << 8U) | (static_cast<uint32_t>(rc) & 0xffU);
    const uint32_t a2  = ctrl ? ctrl->lastEvt.status : 0U;
    const uint32_t a3  = ctrl ? ctrl->lastEvt.control : 0U;
    tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR, whereTag, a1, a2, a3);
}

int xhciEnumerateDeviceOnSlot(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint8_t rootHubPortNum,
    uint8_t parentSlotId,
    uint8_t parentPortNum,
    uint8_t parentSpeed,
    uint8_t ttHubSlotId,
    uint8_t ttPortNum,
    uint8_t hubDepth,
    uint32_t routeString,
    uint8_t speed,
    const XhciEnumLadderCfg *ladderCfg,
    uint32_t *outDevIndex) {
    const XhciEnumLadderCfg defCfg = { 0U, 1U, 0U, false, false };
    const XhciEnumLadderCfg *cfg = ladderCfg ? ladderCfg : &defCfg;
    if (outDevIndex) {
        *outDevIndex = TB376FC_XHCI_MAX_SLOTS;
    }
    if (!ctrl || !ops || !ctrl->hostActive || ctrl->enumDeviceCount >= ctrl->maxSlots) {
        return TB376FC_OTG_ERR_NOMEM;
    }
    const uint32_t devIndex = findFreeDevIndex(ctrl);
    if (devIndex >= TB376FC_XHCI_MAX_SLOTS) {
        return TB376FC_OTG_ERR_NOMEM;
    }

    // 1. Enable Slot
    Tb376fcXhciTrb evt;
    otgZeroMem(&evt, sizeof(evt));
    int rc = submitXhciCommand(ctrl, ops, 0U, 0U, 0U, (TB376FC_XHCI_TRB_ENABLE_SLOT << 10U), &evt, false);
    if (rc != TB376FC_OTG_OK) {
        logEnumStepErr(ctrl, 0x0410U, cfg, rc);
        return rc;
    }
    const uint8_t slotId = static_cast<uint8_t>((evt.control >> 24U) & 0xffU);
    if (slotId == 0U || slotId > ctrl->maxSlots) {
        logEnumStepErr(ctrl, 0x0410U, cfg, TB376FC_OTG_ERR_XHCI_CMD);
        return TB376FC_OTG_ERR_XHCI_CMD;
    }

    constexpr uint32_t kCfgDescMaxBytes = UINT32_C(1024);
    uint8_t *descBuf = ctrl->dma.virtBase + kDmaOffBotData;
    const uint8_t getDevDesc8[8]  = {0x80U, 0x06U, 0x00U, TB376FC_USB_DESC_DEVICE, 0x00U, 0x00U, 8U, 0x00U};
    const uint8_t getDevDesc18[8] = {0x80U, 0x06U, 0x00U, TB376FC_USB_DESC_DEVICE, 0x00U, 0x00U, 18U, 0x00U};
    uint32_t actual = 0U;

    if (cfg->useBsr1) {
        // 2a. xHCI §4.3.3 BSR=1 fallback: Default state (no SET_ADDRESS) -> GET_DESCRIPTOR(8) -> BSR=0 SET_ADDRESS
        rc = xhciAddressDeviceEx(ctrl, ops, devIndex, slotId, rootHubPortNum,
                                 parentSlotId, parentPortNum, parentSpeed,
                                 ttHubSlotId, ttPortNum, hubDepth, routeString, speed,
                                 true, 0U, false);
        if (rc != TB376FC_OTG_OK) {
            logEnumStepErr(ctrl, 0x0412U, cfg, rc);
            (void)submitXhciCommand(ctrl, ops, 0U, 0U, 0U,
                                    (TB376FC_XHCI_TRB_DISABLE_SLOT << 10U) | (static_cast<uint32_t>(slotId) << 24U),
                                    nullptr, false);
            return rc;
        }
        otgZeroMem(descBuf, 18U);
        actual = 0U;
        rc = tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, getDevDesc8, descBuf, 8U, true, &actual);
        if (rc != TB376FC_OTG_OK || actual < 8U || descBuf[1] != TB376FC_USB_DESC_DEVICE) {
            const int errRc = (rc != TB376FC_OTG_OK) ? rc : TB376FC_OTG_ERR_PROTO;
            logEnumStepErr(ctrl, 0x0413U, cfg, errRc);
            ctrl->devices[devIndex].valid = false;
            (void)submitXhciCommand(ctrl, ops, 0U, 0U, 0U,
                                    (TB376FC_XHCI_TRB_DISABLE_SLOT << 10U) | (static_cast<uint32_t>(slotId) << 24U),
                                    nullptr, false);
            return errRc;
        }
        const uint16_t bsrEp0Mps = (speed >= TB376FC_XHCI_SPEED_SS && descBuf[7] == 9U)
            ? 512U
            : ((descBuf[7] > 0U) ? static_cast<uint16_t>(descBuf[7]) : defaultEp0MpsForSpeed(speed));
        rc = xhciAddressDeviceEx(ctrl, ops, devIndex, slotId, rootHubPortNum,
                                 parentSlotId, parentPortNum, parentSpeed,
                                 ttHubSlotId, ttPortNum, hubDepth, routeString, speed,
                                 false, bsrEp0Mps, true);
        if (rc != TB376FC_OTG_OK) {
            logEnumStepErr(ctrl, 0x0411U, cfg, rc);
            ctrl->devices[devIndex].valid = false;
            (void)submitXhciCommand(ctrl, ops, 0U, 0U, 0U,
                                    (TB376FC_XHCI_TRB_DISABLE_SLOT << 10U) | (static_cast<uint32_t>(slotId) << 24U),
                                    nullptr, false);
            return rc;
        }
        if (cfg->setAddrMs > 0U) {
            doUdelay(ops, static_cast<uint32_t>(cfg->setAddrMs) * 1000U);
        }
        otgZeroMem(descBuf, 18U);
        actual = 0U;
        rc = tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, getDevDesc18, descBuf, 18U, true, &actual);
        if (rc != TB376FC_OTG_OK || actual < 18U || descBuf[1] != TB376FC_USB_DESC_DEVICE) {
            const int errRc = (rc != TB376FC_OTG_OK) ? rc : TB376FC_OTG_ERR_PROTO;
            logEnumStepErr(ctrl, 0x0414U, cfg, errRc);
            ctrl->devices[devIndex].valid = false;
            (void)submitXhciCommand(ctrl, ops, 0U, 0U, 0U,
                                    (TB376FC_XHCI_TRB_DISABLE_SLOT << 10U) | (static_cast<uint32_t>(slotId) << 24U),
                                    nullptr, false);
            return errRc;
        }
    } else {
        // 2b. Address Device (BSR=0: root-hub, Tier-1, or Tier-2 Hub cascade with propagated HS TT)
        rc = xhciAddressDeviceEx(ctrl, ops, devIndex, slotId, rootHubPortNum,
                                 parentSlotId, parentPortNum, parentSpeed,
                                 ttHubSlotId, ttPortNum, hubDepth, routeString, speed,
                                 false, 0U, false);
        if (rc != TB376FC_OTG_OK) {
            logEnumStepErr(ctrl, 0x0411U, cfg, rc);
            (void)submitXhciCommand(ctrl, ops, 0U, 0U, 0U,
                                    (TB376FC_XHCI_TRB_DISABLE_SLOT << 10U) | (static_cast<uint32_t>(slotId) << 24U),
                                    nullptr, false);
            return rc;
        }
        if (cfg->setAddrMs > 0U) {
            // USB 2.0 §9.2.6.3 T_SETADDR_RECOVERY (>= 2 ms)
            doUdelay(ops, static_cast<uint32_t>(cfg->setAddrMs) * 1000U);
        }

        // 3. Optional Stage A/B split GET_DESCRIPTOR(Device, 8B) before 18B
        if (cfg->useSplit8) {
            otgZeroMem(descBuf, 18U);
            actual = 0U;
            rc = tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, getDevDesc8, descBuf, 8U, true, &actual);
            if (rc != TB376FC_OTG_OK || actual < 8U || descBuf[1] != TB376FC_USB_DESC_DEVICE) {
                const int errRc = (rc != TB376FC_OTG_OK) ? rc : TB376FC_OTG_ERR_PROTO;
                logEnumStepErr(ctrl, 0x0413U, cfg, errRc);
                ctrl->devices[devIndex].valid = false;
                (void)submitXhciCommand(ctrl, ops, 0U, 0U, 0U,
                                        (TB376FC_XHCI_TRB_DISABLE_SLOT << 10U) | (static_cast<uint32_t>(slotId) << 24U),
                                        nullptr, false);
                return errRc;
            }
            Tb376fcOtgUsbDevice *dev8 = &ctrl->devices[devIndex];
            const uint16_t ep0Mps8 = (dev8->speed >= TB376FC_XHCI_SPEED_SS && descBuf[7] == 9U) ? 512U : descBuf[7];
            if (dev8->speed == TB376FC_XHCI_SPEED_FS &&
                (ep0Mps8 == 8U || ep0Mps8 == 16U || ep0Mps8 == 32U) &&
                ep0Mps8 != dev8->ep0Mps) {
                const int evalRc = xhciEvaluateEp0Mps(ctrl, ops, devIndex, ep0Mps8);
                if (evalRc == TB376FC_OTG_OK) {
                    dev8->ep0Mps = ep0Mps8;
                } else {
                    logEnumStepErr(ctrl, 0x0415U, cfg, evalRc);
                }
            }
        }

        // GET_DESCRIPTOR (Device, 18 bytes) — use DMA BotData scratch (1024 B, 0 stack bloat, non-overlapping w/ CtrlData!)
        otgZeroMem(descBuf, 18U);
        actual = 0U;
        rc = tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, getDevDesc18, descBuf, 18U, true, &actual);
        if (rc != TB376FC_OTG_OK || actual < 8U || descBuf[1] != TB376FC_USB_DESC_DEVICE) {
            const int errRc = (rc != TB376FC_OTG_OK) ? rc : TB376FC_OTG_ERR_PROTO;
            logEnumStepErr(ctrl, 0x0414U, cfg, errRc);
            ctrl->devices[devIndex].valid = false;
            (void)submitXhciCommand(ctrl, ops, 0U, 0U, 0U,
                                    (TB376FC_XHCI_TRB_DISABLE_SLOT << 10U) | (static_cast<uint32_t>(slotId) << 24U),
                                    nullptr, false);
            return errRc;
        }

        Tb376fcOtgUsbDevice *devPre = &ctrl->devices[devIndex];
        const uint16_t preEp0Mps = (devPre->speed >= TB376FC_XHCI_SPEED_SS && descBuf[7] == 9U) ? 512U : descBuf[7];
        // xHCI §4.3.3: Full-Speed devices addressed with initial MPS=64 may report bMaxPacketSize0 = 8/16/32.
        // Issue EVALUATE_CONTEXT to update EP0 MaxPacketSize BEFORE multi-packet descriptor reads!
        if (devPre->speed == TB376FC_XHCI_SPEED_FS &&
            (preEp0Mps == 8U || preEp0Mps == 16U || preEp0Mps == 32U) &&
            preEp0Mps != devPre->ep0Mps) {
            const int evalRc = xhciEvaluateEp0Mps(ctrl, ops, devIndex, preEp0Mps);
            if (evalRc == TB376FC_OTG_OK) {
                devPre->ep0Mps = preEp0Mps;
            } else {
                logEnumStepErr(ctrl, 0x0415U, cfg, evalRc);
            }
            if (actual < 18U) {
                otgZeroMem(descBuf, 18U);
                actual = 0U;
                rc = tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, getDevDesc18, descBuf, 18U, true, &actual);
            }
        }
        if (rc != TB376FC_OTG_OK || actual < 18U || descBuf[1] != TB376FC_USB_DESC_DEVICE) {
            const int errRc = (rc != TB376FC_OTG_OK) ? rc : TB376FC_OTG_ERR_PROTO;
            logEnumStepErr(ctrl, 0x0414U, cfg, errRc);
            ctrl->devices[devIndex].valid = false;
            (void)submitXhciCommand(ctrl, ops, 0U, 0U, 0U,
                                    (TB376FC_XHCI_TRB_DISABLE_SLOT << 10U) | (static_cast<uint32_t>(slotId) << 24U),
                                    nullptr, false);
            return errRc;
        }
    }

    Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    const uint16_t realEp0Mps = (dev->speed >= TB376FC_XHCI_SPEED_SS && descBuf[7] == 9U) ? 512U : descBuf[7];

    dev->bcdUsb      = readLe16(descBuf + 2U);
    dev->devClass    = descBuf[4];
    dev->devSubClass = descBuf[5];
    dev->devProtocol = descBuf[6];
    dev->ep0Mps      = realEp0Mps;
    dev->vendorId    = readLe16(descBuf + 8U);
    dev->productId   = readLe16(descBuf + 10U);
    dev->bcdDevice   = readLe16(descBuf + 12U);
    if (dev->devClass == TB376FC_USB_CLASS_HUB) {
        dev->isHub = true;
        dev->kind  = TB376FC_OTG_DEV_KIND_HUB;
    }

    // 4. GET_DESCRIPTOR (Configuration header 9B -> full config up to 1024 B for composite keyboards/docks!)
    const uint8_t getCfgHdr[8] = {0x80U, 0x06U, 0x00U, TB376FC_USB_DESC_CONFIG, 0x00U, 0x00U, 9U, 0x00U};
    otgZeroMem(descBuf, 9U);
    rc = tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, getCfgHdr, descBuf, 9U, true, &actual);
    if (rc == TB376FC_OTG_OK && actual >= 9U && descBuf[1] == TB376FC_USB_DESC_CONFIG) {
        uint16_t fullLen = readLe16(descBuf + 2U);
        if (fullLen > kCfgDescMaxBytes) {
            fullLen = static_cast<uint16_t>(kCfgDescMaxBytes);
        }
        if (fullLen > 9U) {
            const uint8_t getCfgFull[8] = {
                0x80U, 0x06U, 0x00U, TB376FC_USB_DESC_CONFIG, 0x00U, 0x00U,
                static_cast<uint8_t>(fullLen & 0xffU), static_cast<uint8_t>((fullLen >> 8U) & 0xffU)
            };
            otgZeroMem(descBuf, fullLen);
            rc = tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, getCfgFull, descBuf, fullLen, true, &actual);
        }
        if (rc == TB376FC_OTG_OK && actual >= 9U) {
            (void)tb376fc_usb_otg_parse_config_desc(descBuf, actual, dev);
        }
    }

    const uint32_t vidPid = (static_cast<uint32_t>(dev->vendorId) << 16U) | static_cast<uint32_t>(dev->productId);
    const uint32_t clsTriplet = (static_cast<uint32_t>(dev->ifaceClass != 0U ? dev->ifaceClass : dev->devClass) << 16U) |
                                (static_cast<uint32_t>(dev->ifaceSubClass) << 8U) |
                                static_cast<uint32_t>(dev->ifaceProtocol);

    // Dock Slot Conservation: release xHCI slot immediately for unsupported internal
    // dock functions (USB Billboard 0x11, USB Audio 0x01, Vendor Ethernet) behind a Hub so wired
    // keyboard, mouse, and Tier-2 hubs NEVER get starved of our 8 xHCI slots!
    if (parentSlotId > 0U && !dev->isHub && dev->kind == TB376FC_OTG_DEV_KIND_UNKNOWN) {
        tb376fc_otg_ring_log(
            TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_DEV_ENUM,
            static_cast<uint32_t>(dev->slotId), vidPid, clsTriplet,
            (static_cast<uint32_t>(dev->parentSlotId) << 8U));
        otgZeroMem(dev, sizeof(*dev));
        (void)submitXhciCommand(ctrl, ops, 0U, 0U, 0U,
                                (TB376FC_XHCI_TRB_DISABLE_SLOT << 10U) | (static_cast<uint32_t>(slotId) << 24U),
                                nullptr, false);
        return TB376FC_OTG_ERR_NO_DEVICE;
    }

    // 5. SET_CONFIGURATION + Configure Data Endpoints
    if (dev->configValue > 0U) {
        const uint8_t setCfg[8] = {0x00U, 0x09U, dev->configValue, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};
        const int setCfgRc = tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, setCfg, nullptr, 0U, false, nullptr);
        if (setCfgRc != TB376FC_OTG_OK) {
            logEnumStepErr(ctrl, 0x0416U, cfg, setCfgRc);
        }
        // HID descriptor fetch: GET_DESCRIPTOR 0x22 for Mouse / Non-Boot HID
        // interfaces BEFORE endpoint config so Non-Boot mice (bInterfaceSubClass==0) are promoted to
        // HID_MOUSE, non-mouse secondary HID_OTHER candidates are pruned, and gaming/wireless mice
        // run in native Report Protocol (preserving 12/16-bit X/Y + wheel + Report IDs)!
        auto probeMouseReportDesc = [&](uint8_t iface, uint16_t lenHint, Tb376fcOtgHidMouseLayout *outLay) {
            otgZeroMem(outLay, sizeof(*outLay));
            uint16_t reqLen = (lenHint > 0U) ? lenHint : 256U;
            if (reqLen > static_cast<uint16_t>(kCfgDescMaxBytes)) {
                reqLen = static_cast<uint16_t>(kCfgDescMaxBytes);
            }
            const uint8_t getRepDesc[8] = {
                0x81U, 0x06U, 0x00U, TB376FC_USB_DESC_HID_REPORT, iface, 0x00U,
                static_cast<uint8_t>(reqLen & 0xffU), static_cast<uint8_t>((reqLen >> 8U) & 0xffU)
            };
            otgZeroMem(descBuf, reqLen);
            uint32_t repActual = 0U;
            if (tb376fc_usb_otg_xhci_control_xfer(
                    ctrl, ops, devIndex, getRepDesc, descBuf, reqLen, true, &repActual) == TB376FC_OTG_OK &&
                repActual > 0U) {
                (void)tb376fc_usb_otg_hid_parse_mouse_report_desc(descBuf, repActual, outLay);
            }
        };

        if ((dev->kind == TB376FC_OTG_DEV_KIND_HID_MOUSE || dev->kind == TB376FC_OTG_DEV_KIND_HID_OTHER) &&
            dev->hidIntInEp != 0U) {
            probeMouseReportDesc(dev->ifaceNum, dev->hidReportDescLen, &dev->hidMouseLayout);
            if (dev->hidMouseLayout.valid) {
                dev->kind = TB376FC_OTG_DEV_KIND_HID_MOUSE;
            }
        }
        if ((dev->hid2Kind == TB376FC_OTG_DEV_KIND_HID_MOUSE || dev->hid2Kind == TB376FC_OTG_DEV_KIND_HID_OTHER) &&
            dev->hid2IntInEp != 0U) {
            if (dev->kind == TB376FC_OTG_DEV_KIND_HID_MOUSE) {
                // Primary interface is already HID_MOUSE; prune duplicate mouse/other secondary HID
                // so both endpoints never alias the single per-device hidMouseBurst* state & DMA buffer!
                dev->hid2Kind          = TB376FC_OTG_DEV_KIND_UNKNOWN;
                dev->hid2IfaceNum      = 0U;
                dev->hid2IntInEp       = 0U;
                dev->hid2IntInMps      = 0U;
                dev->hid2IntInInterval = 0U;
                dev->hid2ReportDescLen = 0U;
                otgZeroMem(&dev->hid2MouseLayout, sizeof(dev->hid2MouseLayout));
            } else {
                probeMouseReportDesc(dev->hid2IfaceNum, dev->hid2ReportDescLen, &dev->hid2MouseLayout);
                if (dev->hid2MouseLayout.valid) {
                    dev->hid2Kind = TB376FC_OTG_DEV_KIND_HID_MOUSE;
                } else if (dev->hid2Kind == TB376FC_OTG_DEV_KIND_HID_OTHER) {
                    // Not a mouse (e.g. Vendor RGB / Consumer Control) -> prune unused secondary endpoint
                    dev->hid2Kind          = TB376FC_OTG_DEV_KIND_UNKNOWN;
                    dev->hid2IfaceNum      = 0U;
                    dev->hid2IntInEp       = 0U;
                    dev->hid2IntInMps      = 0U;
                    dev->hid2IntInInterval = 0U;
                    dev->hid2ReportDescLen = 0U;
                }
            }
        }

        if (!dev->isHub) {
            (void)xhciConfigureDataEndpoints(ctrl, ops, devIndex);
        }

        // Select HID protocol & SET_IDLE(0):
        //   - Keyboard: Boot Protocol (SET_PROTOCOL(0)), checking status into hidBootProtoOk
        //   - Mouse with parsed Report Descriptor: stay in Report Protocol (1) for 12/16-bit X/Y + wheel!
        //   - Boot Mouse without valid Report Descriptor: fall back to Boot Protocol (SET_PROTOCOL(0))
        if (dev->kind == TB376FC_OTG_DEV_KIND_HID_KBD || dev->kind == TB376FC_OTG_DEV_KIND_HID_MOUSE) {
            const uint8_t setIdle[8] = {0x21U, 0x0aU, 0x00U, 0x00U, dev->ifaceNum, 0x00U, 0x00U, 0x00U};
            if (dev->kind == TB376FC_OTG_DEV_KIND_HID_MOUSE && dev->hidMouseLayout.valid) {
                dev->hidBootProtoOk = false;
                if (dev->ifaceSubClass == TB376FC_USB_HID_SUBCLASS_BOOT) {
                    const uint8_t setRepProto[8] = {0x21U, 0x0bU, 0x01U, 0x00U, dev->ifaceNum, 0x00U, 0x00U, 0x00U};
                    (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, setRepProto, nullptr, 0U, false, nullptr);
                }
            } else {
                const uint8_t setBootProto[8] = {0x21U, 0x0bU, 0x00U, 0x00U, dev->ifaceNum, 0x00U, 0x00U, 0x00U};
                const int bpRc = tb376fc_usb_otg_xhci_control_xfer(
                    ctrl, ops, devIndex, setBootProto, nullptr, 0U, false, nullptr);
                dev->hidBootProtoOk = (bpRc == TB376FC_OTG_OK);
            }
            (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, setIdle, nullptr, 0U, false, nullptr);
        } else if (dev->kind == TB376FC_OTG_DEV_KIND_MSC_BOT) {
            const uint8_t getMaxLun[8] = {0xa1U, 0xfeU, 0x00U, 0x00U, dev->ifaceNum, 0x00U, 0x01U, 0x00U};
            uint8_t maxLun = 0U;
            uint32_t lunLen = 0U;
            if (tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, getMaxLun, &maxLun, 1U, true, &lunLen) == TB376FC_OTG_OK &&
                lunLen == 1U) {
                dev->mscMaxLun = maxLun;
            }
        }
        if ((dev->hid2Kind == TB376FC_OTG_DEV_KIND_HID_KBD || dev->hid2Kind == TB376FC_OTG_DEV_KIND_HID_MOUSE) &&
            dev->hid2IntInEp != 0U) {
            const uint8_t setIdle2[8] = {0x21U, 0x0aU, 0x00U, 0x00U, dev->hid2IfaceNum, 0x00U, 0x00U, 0x00U};
            if (dev->hid2Kind == TB376FC_OTG_DEV_KIND_HID_MOUSE && dev->hid2MouseLayout.valid) {
                dev->hid2BootProtoOk = false;
            } else {
                const uint8_t setBoot2[8] = {0x21U, 0x0bU, 0x00U, 0x00U, dev->hid2IfaceNum, 0x00U, 0x00U, 0x00U};
                const int bp2Rc = tb376fc_usb_otg_xhci_control_xfer(
                    ctrl, ops, devIndex, setBoot2, nullptr, 0U, false, nullptr);
                dev->hid2BootProtoOk = (bp2Rc == TB376FC_OTG_OK);
            }
            (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, setIdle2, nullptr, 0U, false, nullptr);
        }
    }

    ctrl->enumDeviceCount += 1U;
    if (outDevIndex) {
        *outDevIndex = devIndex;
    }

    tb376fc_otg_ring_log(
        TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_DEV_ENUM,
        static_cast<uint32_t>(dev->slotId), vidPid, clsTriplet,
        static_cast<uint32_t>(dev->kind) | (static_cast<uint32_t>(dev->parentSlotId) << 8U) |
        (static_cast<uint32_t>(dev->hid2Kind) << 16U));
    if (parentSlotId == 0U) {
        ctrl->lastEnumSuccessStage   = cfg->stage;
        ctrl->lastEnumSuccessAttempt = cfg->attempt;
        const uint32_t okMeta = (static_cast<uint32_t>(cfg->stage) << 24U) |
                                (static_cast<uint32_t>(cfg->attempt) << 16U) |
                                (static_cast<uint32_t>(dev->speed) << 8U) |
                                static_cast<uint32_t>(dev->slotId);
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                             0x041fU, okMeta, vidPid, clsTriplet);
    }
    return TB376FC_OTG_OK;
}

// Standard USB Boot Keyboard Report Descriptor (Report ID 1, 9 B: [0x01, mod, rsv, k0..k5])
// Strictly 0 Consumer Menu (0x0C/0x40) — 24A446 backboardd safe!
const uint8_t kUsbBootKbdReportDesc[] = {
    0x05U, 0x01U, // Usage Page (Generic Desktop)
    0x09U, 0x06U, // Usage (Keyboard)
    0xA1U, 0x01U, // Collection (Application)
    0x85U, TB376FC_OTG_HID_KBD_REPORT_ID,
    0x05U, 0x07U, // Usage Page (Keyboard/Keypad)
    0x19U, 0xE0U, // Usage Minimum (Left Control)
    0x29U, 0xE7U, // Usage Maximum (Right GUI)
    0x15U, 0x00U, // Logical Minimum (0)
    0x25U, 0x01U, // Logical Maximum (1)
    0x75U, 0x01U, // Report Size (1)
    0x95U, 0x08U, // Report Count (8)
    0x81U, 0x02U, // Input (Data, Var, Abs) - Modifier bits
    0x95U, 0x01U, // Report Count (1)
    0x75U, 0x08U, // Report Size (8)
    0x81U, 0x03U, // Input (Const, Var, Abs) - Reserved byte
    0x95U, 0x06U, // Report Count (6)
    0x75U, 0x08U, // Report Size (8)
    0x15U, 0x00U, // Logical Minimum (0)
    0x25U, 0x65U, // Logical Maximum (101)
    0x05U, 0x07U, // Usage Page (Keyboard/Keypad)
    0x19U, 0x00U, // Usage Minimum (0)
    0x29U, 0x65U, // Usage Maximum (101)
    0x81U, 0x00U, // Input (Data, Array, Abs) - 6 keycodes
    0xC0U         // End Collection
};

// USB Mouse Report Descriptor (Report ID 2, 7 B: [0x02, btn, dx_lo, dx_hi, dy_lo, dy_hi, wheel])
// 16-bit signed X/Y [-32767..+32767] preserves full gaming/wireless DPI precision & burst coalescing!
const uint8_t kUsbBootMouseReportDesc[] = {
    0x05U, 0x01U,        // Usage Page (Generic Desktop)
    0x09U, 0x02U,        // Usage (Mouse)
    0xA1U, 0x01U,        // Collection (Application)
    0x85U, TB376FC_OTG_HID_MOUSE_REPORT_ID,
    0x09U, 0x01U,        // Usage (Pointer)
    0xA1U, 0x00U,        // Collection (Physical)
    0x05U, 0x09U,        // Usage Page (Button)
    0x19U, 0x01U,        // Usage Minimum (Button 1)
    0x29U, 0x05U,        // Usage Maximum (Button 5)
    0x15U, 0x00U,        // Logical Minimum (0)
    0x25U, 0x01U,        // Logical Maximum (1)
    0x95U, 0x05U,        // Report Count (5)
    0x75U, 0x01U,        // Report Size (1)
    0x81U, 0x02U,        // Input (Data, Var, Abs) - 5 buttons
    0x95U, 0x01U,        // Report Count (1)
    0x75U, 0x03U,        // Report Size (3)
    0x81U, 0x03U,        // Input (Const, Var, Abs) - 3 pad bits
    0x05U, 0x01U,        // Usage Page (Generic Desktop)
    0x09U, 0x30U,        // Usage (X)
    0x09U, 0x31U,        // Usage (Y)
    0x16U, 0x01U, 0x80U, // Logical Minimum (-32767)
    0x26U, 0xFFU, 0x7FU, // Logical Maximum (32767)
    0x75U, 0x10U,        // Report Size (16)
    0x95U, 0x02U,        // Report Count (2)
    0x81U, 0x06U,        // Input (Data, Var, Rel) - 16-bit signed X, Y
    0x09U, 0x38U,        // Usage (Wheel)
    0x15U, 0x81U,        // Logical Minimum (-127)
    0x25U, 0x7FU,        // Logical Maximum (127)
    0x75U, 0x08U,        // Report Size (8)
    0x95U, 0x01U,        // Report Count (1)
    0x81U, 0x06U,        // Input (Data, Var, Rel) - 8-bit signed Wheel
    0xC0U,               // End Collection (Physical)
    0xC0U                // End Collection (Application)
};

int xhciMscBotReadCsw(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint32_t expectedTag,
    uint8_t *outStatus,
    uint32_t *outResidue,
    bool *outValidSig) {
    const Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    uint8_t *csw = ctrl->dma.virtBase + kDmaOffBotCsw;
    if (outStatus)   *outStatus   = 0xffU;
    if (outResidue)  *outResidue  = 0U;
    if (outValidSig) *outValidSig = false;

    uint32_t actual = 0U;
    otgZeroMem(csw, 13U);
    int rc = xhciNormalTransfer(ctrl, ops, devIndex, dev->mscBulkInEp, 1U, kDmaOffBotCsw, 13U, &actual);
    // USB MSC BOT §6.7.2: If CSW Bulk IN stalls once, xhciNormalTransfer cleared HALT -> retry CSW once!
    if (rc != TB376FC_OTG_OK && ctrl->lastEvtCc == TB376FC_XHCI_CC_STALL) {
        otgZeroMem(csw, 13U);
        actual = 0U;
        rc = xhciNormalTransfer(ctrl, ops, devIndex, dev->mscBulkInEp, 1U, kDmaOffBotCsw, 13U, &actual);
    }
    if (rc == TB376FC_OTG_ERR_TIMEOUT) {
        return rc;
    }
    if (rc != TB376FC_OTG_OK || actual < 13U) {
        return TB376FC_OTG_ERR_XHCI_XFER;
    }
    if (readLe32(csw + 0U) != TB376FC_USB_MSC_CSW_SIG || readLe32(csw + 4U) != expectedTag) {
        return TB376FC_OTG_ERR_PROTO;
    }
    if (outValidSig) *outValidSig = true;
    if (outResidue)  *outResidue  = readLe32(csw + 8U);
    if (outStatus)   *outStatus   = csw[12];
    return TB376FC_OTG_OK;
}

void xhciMscBotResetRecovery(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex) {
    const Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    // USB MSC BOT §5.3.4: Bulk-Only Mass Storage Reset + CLEAR_FEATURE(ENDPOINT_HALT) on Bulk IN & OUT
    const uint8_t botReset[8] = {0x21U, 0xffU, 0x00U, 0x00U, dev->ifaceNum, 0x00U, 0x00U, 0x00U};
    (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, botReset, nullptr, 0U, false, nullptr);
    (void)xhciResetAndAdvanceEndpoint(ctrl, ops, devIndex, dev->mscBulkInEp, 1U);
    const uint8_t clrIn[8] = {0x02U, 0x01U, 0x00U, 0x00U, dev->mscBulkInEp, 0x00U, 0x00U, 0x00U};
    (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, clrIn, nullptr, 0U, false, nullptr);
    (void)xhciResetAndAdvanceEndpoint(ctrl, ops, devIndex, dev->mscBulkOutEp, 2U);
    const uint8_t clrOut[8] = {0x02U, 0x01U, 0x00U, 0x00U, dev->mscBulkOutEp, 0x00U, 0x00U, 0x00U};
    (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, clrOut, nullptr, 0U, false, nullptr);
}

void xhciMscRequestSense(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex) {
    const Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    uint8_t *cbw = ctrl->dma.virtBase + kDmaOffBotCbw;
    uint8_t *dat = ctrl->dma.virtBase + kDmaOffBotData;
    const uint32_t tag = ++ctrl->mscCbwTag;
    otgZeroMem(cbw, 31U);
    writeLe32(cbw + 0U, TB376FC_USB_MSC_CBW_SIG);
    writeLe32(cbw + 4U, tag);
    writeLe32(cbw + 8U, 18U);
    cbw[12] = 0x80U; // IN
    cbw[13] = 0U;    // LUN 0
    cbw[14] = 6U;    // 6-byte CDB
    cbw[15] = 0x03U; // REQUEST_SENSE
    cbw[19] = 18U;   // Allocation length

    uint32_t actual = 0U;
    if (xhciNormalTransfer(ctrl, ops, devIndex, dev->mscBulkOutEp, 2U, kDmaOffBotCbw, 31U, &actual) != TB376FC_OTG_OK ||
        actual != 31U) {
        return;
    }
    otgZeroMem(dat, 18U);
    (void)xhciNormalTransfer(ctrl, ops, devIndex, dev->mscBulkInEp, 1U, kDmaOffBotData, 18U, &actual);
    uint8_t st = 0U;
    uint32_t res = 0U;
    bool validSig = false;
    (void)xhciMscBotReadCsw(ctrl, ops, devIndex, tag, &st, &res, &validSig);
}

int xhciMscBotExec10(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint8_t scsiOp,
    uint32_t lba,
    uint16_t blockCount,
    uint32_t xferBytes,
    bool dirIn) {
    const Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    uint8_t *cbw = ctrl->dma.virtBase + kDmaOffBotCbw;
    uint32_t actual = 0U;

    const uint32_t tag = ++ctrl->mscCbwTag;
    otgZeroMem(cbw, 31U);
    writeLe32(cbw + 0U, TB376FC_USB_MSC_CBW_SIG);
    writeLe32(cbw + 4U, tag);
    writeLe32(cbw + 8U, xferBytes);
    cbw[12] = (xferBytes > 0U && dirIn) ? 0x80U : 0x00U;
    cbw[13] = 0U;  // LUN 0
    cbw[14] = 10U; // 10-byte CDB
    cbw[15] = scsiOp;
    writeBe32(cbw + 17U, lba);
    writeBe16(cbw + 22U, blockCount);

    int rc = xhciNormalTransfer(ctrl, ops, devIndex, dev->mscBulkOutEp, 2U, kDmaOffBotCbw, 31U, &actual);
    if (rc != TB376FC_OTG_OK || actual != 31U) {
        return TB376FC_OTG_ERR_XHCI_XFER;
    }

    bool dataFailed = false;
    if (xferBytes > 0U) {
        if (dirIn) {
            rc = xhciNormalTransfer(ctrl, ops, devIndex, dev->mscBulkInEp, 1U, kDmaOffBotData, xferBytes, &actual);
        } else {
            rc = xhciNormalTransfer(ctrl, ops, devIndex, dev->mscBulkOutEp, 2U, kDmaOffBotData, xferBytes, &actual);
        }
        if (rc != TB376FC_OTG_OK || actual < xferBytes) {
            if (rc != TB376FC_OTG_OK && ctrl->lastEvtCc == TB376FC_XHCI_CC_STALL) {
                // BOT §6.7.2: Drain CSW after Bulk STALL recovery so next I/O stays synchronized!
                dataFailed = true;
            } else {
                return TB376FC_OTG_ERR_XHCI_XFER;
            }
        }
    }

    uint8_t cswSts = 0xffU;
    uint32_t cswRes = 0U;
    bool cswSigOk = false;
    rc = xhciMscBotReadCsw(ctrl, ops, devIndex, tag, &cswSts, &cswRes, &cswSigOk);
    if (dataFailed) {
        if (rc != TB376FC_OTG_ERR_TIMEOUT && (!cswSigOk || cswSts >= 2U)) {
            xhciMscBotResetRecovery(ctrl, ops, devIndex);
        }
        return TB376FC_OTG_ERR_XHCI_XFER;
    }
    if (rc != TB376FC_OTG_OK || !cswSigOk || cswSts != 0U) {
        if (rc != TB376FC_OTG_ERR_TIMEOUT && (!cswSigOk || cswSts >= 2U)) {
            xhciMscBotResetRecovery(ctrl, ops, devIndex);
        }
        return (rc == TB376FC_OTG_ERR_TIMEOUT) ? rc : TB376FC_OTG_ERR_PROTO;
    }
    return TB376FC_OTG_OK;
}

int xhciEnumerateHubChildWithRetry(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t hubDevIndex,
    uint8_t port,
    uint8_t hubRootPort,
    uint8_t hubSlotId,
    uint8_t hubSpeed,
    uint8_t childTtSlot,
    uint8_t childTtPort,
    uint8_t childDepth,
    uint32_t routeStr,
    uint8_t childSpeed,
    uint32_t *outChildIdx) {
    // USB 2.0 §7.1.7.3 post-reset recovery (T_RSTRCY = 15 ms >= 10 ms) +
    // Bug 1C: useSplit8=true for LS/FS children (bMaxPacketSize0=8 mice/keyboards!)
    doUdelay(ops, TB376FC_OTG_T_RSTRCY_MS * 1000U);
    const bool childSplit8 = (childSpeed == TB376FC_XHCI_SPEED_LS || childSpeed == TB376FC_XHCI_SPEED_FS);
    const XhciEnumLadderCfg cfg1 = {
        2U, 1U, static_cast<uint8_t>(TB376FC_OTG_T_SETADDR_MS), childSplit8, false
    };
    int rc = xhciEnumerateDeviceOnSlot(
        ctrl, ops, hubRootPort, hubSlotId, port, hubSpeed,
        childTtSlot, childTtPort, childDepth, routeStr, childSpeed, &cfg1, outChildIdx);
    if (rc == TB376FC_OTG_OK || rc == TB376FC_OTG_ERR_NO_DEVICE || rc == TB376FC_OTG_ERR_NOMEM) {
        return rc;
    }

    // Bug 1C: Bounded 1x BSR=1 retry on XACT_ERR / timeout / xHCI cmd-or-xfer error:
    // re-reset downstream hub port cleanly so child returns to Default State (Address 0) before BSR=1!
    if (rc == TB376FC_OTG_ERR_XHCI_XFER || rc == TB376FC_OTG_ERR_XHCI_CMD || rc == TB376FC_OTG_ERR_TIMEOUT) {
        const uint8_t setRst[8] = {
            0x23U, 0x03U, static_cast<uint8_t>(TB376FC_USB_HUB_FEAT_PORT_RESET), 0x00U,
            port, 0x00U, 0x00U, 0x00U
        };
        if (tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, hubDevIndex, setRst, nullptr, 0U, false, nullptr) != TB376FC_OTG_OK) {
            return rc;
        }
        const uint8_t getSts[8] = {0xA3U, 0x00U, 0x00U, 0x00U, port, 0x00U, 4U, 0x00U};
        uint8_t stsBuf[4];
        bool portReady = false;
        for (uint32_t poll = 0U; poll < 50U; ++poll) {
            doUdelay(ops, 1000U);
            otgZeroMem(stsBuf, sizeof(stsBuf));
            uint32_t stAct = 0U;
            if (tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, hubDevIndex, getSts, stsBuf, 4U, true, &stAct) != TB376FC_OTG_OK ||
                stAct < 4U) {
                break;
            }
            const uint16_t pSts = readLe16(stsBuf + 0U);
            if ((pSts & TB376FC_USB_HUB_PORT_STS_RESET) == 0U &&
                (pSts & TB376FC_USB_HUB_PORT_STS_ENABLE) != 0U) {
                portReady = true;
                break;
            }
        }
        const uint8_t clrRst[8] = {
            0x23U, 0x01U, static_cast<uint8_t>(TB376FC_USB_HUB_FEAT_C_PORT_RESET), 0x00U,
            port, 0x00U, 0x00U, 0x00U
        };
        (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, hubDevIndex, clrRst, nullptr, 0U, false, nullptr);
        if (!portReady) {
            return rc;
        }
        doUdelay(ops, TB376FC_OTG_T_RSTRCY_MS * 1000U);
        const XhciEnumLadderCfg cfgBsr1 = {
            2U, 2U, static_cast<uint8_t>(TB376FC_OTG_T_SETADDR_MS), childSplit8, true
        };
        rc = xhciEnumerateDeviceOnSlot(
            ctrl, ops, hubRootPort, hubSlotId, port, hubSpeed,
            childTtSlot, childTtPort, childDepth, routeStr, childSpeed, &cfgBsr1, outChildIdx);
    }
    return rc;
}

} // namespace

extern "C" int tb376fc_usb_otg_xhci_enumerate_hub_ports(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t hubDevIndex,
    uint32_t *outDownstreamCount) {
    if (outDownstreamCount) {
        *outDownstreamCount = 0U;
    }
    if (!ctrl || !ops || !ctrl->hostActive ||
        hubDevIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[hubDevIndex].valid) {
        return TB376FC_OTG_ERR_ARG;
    }
    Tb376fcOtgUsbDevice *hub = &ctrl->devices[hubDevIndex];
    if (!hub->isHub && hub->devClass != TB376FC_USB_CLASS_HUB) {
        return TB376FC_OTG_ERR_STATE;
    }
    hub->isHub = true;

    // 1. Read standard USB 2.0 (0x29) or SuperSpeed (0x2A) Hub Descriptor
    const bool isSsHub = (hub->speed >= TB376FC_XHCI_SPEED_SS);
    const uint8_t hubDescType = isSsHub ? TB376FC_USB_DESC_SS_HUB : TB376FC_USB_DESC_HUB;
    const uint16_t hubDescLen = isSsHub ? 12U : 9U;
    const uint8_t getHubDesc[8] = {
        0xA0U, 0x06U, 0x00U, hubDescType, 0x00U, 0x00U,
        static_cast<uint8_t>(hubDescLen & 0xffU), 0x00U
    };
    uint8_t hubBuf[16];
    otgZeroMem(hubBuf, sizeof(hubBuf));
    uint32_t actual = 0U;
    int rc = tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, hubDevIndex, getHubDesc, hubBuf, hubDescLen, true, &actual);
    if (rc != TB376FC_OTG_OK || actual < 7U || hubBuf[1] != hubDescType) {
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR, 0x0801U,
                             static_cast<uint32_t>(rc), hub->slotId, actual);
        return (rc != TB376FC_OTG_OK) ? rc : TB376FC_OTG_ERR_PROTO;
    }

    uint8_t numPorts = hubBuf[2];
    if (numPorts == 0U) {
        return TB376FC_OTG_ERR_NO_DEVICE;
    }
    if (numPorts > 15U) {
        numPorts = 15U;
    }
    const uint16_t hubChars = readLe16(hubBuf + 3U);
    hub->hubNumPorts       = numPorts;
    hub->hubPwrOn2PwrGoodMs = static_cast<uint16_t>(static_cast<uint16_t>(hubBuf[5]) * 2U);
    if (hub->hubPwrOn2PwrGoodMs > 200U) {
        hub->hubPwrOn2PwrGoodMs = 200U;
    }
    hub->hubTtThinkTime = static_cast<uint8_t>((hubChars >> 5U) & 0x03U);

    // For SuperSpeed hubs, issue SET_HUB_DEPTH (depth = hub->hubDepth: 0 for Tier-1, 1 for Tier-2)
    if (isSsHub) {
        const uint8_t setDepth[8] = {
            0x20U, TB376FC_USB_HUB_REQ_SET_DEPTH,
            hub->hubDepth, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U
        };
        (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, hubDevIndex, setDepth, nullptr, 0U, false, nullptr);
    }

    // 2. Configure xHCI Hub Slot Context (Hub=1, NumberOfPorts, MTT, TTThinkTime, Interrupt IN EP)
    (void)xhciConfigureDataEndpoints(ctrl, ops, hubDevIndex);

    // 3. Power every downstream port via SET_PORT_FEATURE(PORT_POWER=8)
    for (uint8_t port = 1U; port <= numPorts; ++port) {
        const uint8_t setPwr[8] = {
            0x23U, 0x03U, static_cast<uint8_t>(TB376FC_USB_HUB_FEAT_PORT_POWER), 0x00U,
            port, 0x00U, 0x00U, 0x00U
        };
        (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, hubDevIndex, setPwr, nullptr, 0U, false, nullptr);
    }
    // Bug 1C: Enforce >= 100 ms minimum post-PORT_POWER settle (USB 2.0 §7.1.7.3 T_ATTDB)
    // even when hub descriptor reports bPwrOn2PwrGood < 50 (e.g. 0 ms)!
    const uint32_t settleMs = (hub->hubPwrOn2PwrGoodMs >= 100U)
        ? static_cast<uint32_t>(hub->hubPwrOn2PwrGoodMs)
        : UINT32_C(100);
    doUdelay(ops, settleMs * 1000U);

    // 4. Probe, reset, and enumerate all connected downstream ports (skipping unsupported dock functions
    //    such as Billboard/Audio/Vendor and recursing into Tier-2 chained hubs up to depth 2!)
    uint32_t downstreamFound = 0U;
    const uint8_t hubSlotId     = hub->slotId;
    const uint8_t hubRootPort   = hub->rootHubPortNum;
    const uint8_t hubSpeed      = hub->speed;
    const uint8_t hubDepth      = hub->hubDepth;
    const uint32_t hubRoute     = hub->routeString;
    const uint8_t hubTtSlot     = hub->ttHubSlotId;
    const uint8_t hubTtPort     = hub->ttPortNum;

    for (uint8_t port = 1U;
         port <= numPorts && ctrl->enumDeviceCount < ctrl->maxSlots;
         ++port) {
        // Skip any port already enumerated or already classified as an unsupported dock function
        bool portOccupied = false;
        for (uint32_t d = 0U; d < TB376FC_XHCI_MAX_SLOTS; ++d) {
            if (ctrl->devices[d].valid &&
                ctrl->devices[d].parentSlotId == hubSlotId &&
                ctrl->devices[d].parentPortNum == port) {
                portOccupied = true;
                break;
            }
        }
        if (portOccupied || ((ctrl->devices[hubDevIndex].hubIgnoredPortMask & (UINT16_C(1) << port)) != 0U)) {
            continue;
        }

        const uint8_t getSts[8] = {0xA3U, 0x00U, 0x00U, 0x00U, port, 0x00U, 4U, 0x00U};
        uint8_t stsBuf[4];
        otgZeroMem(stsBuf, sizeof(stsBuf));
        actual = 0U;
        rc = tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, hubDevIndex, getSts, stsBuf, 4U, true, &actual);
        if (rc != TB376FC_OTG_OK || actual < 4U) {
            continue;
        }
        uint16_t portSts = readLe16(stsBuf + 0U);
        if ((portSts & TB376FC_USB_HUB_PORT_STS_CONN) == 0U) {
            continue;
        }

        // Clear C_PORT_CONNECTION (16)
        const uint8_t clrConn[8] = {
            0x23U, 0x01U, static_cast<uint8_t>(TB376FC_USB_HUB_FEAT_C_PORT_CONN), 0x00U,
            port, 0x00U, 0x00U, 0x00U
        };
        (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, hubDevIndex, clrConn, nullptr, 0U, false, nullptr);

        // Issue SET_PORT_FEATURE(PORT_RESET=4)
        const uint8_t setRst[8] = {
            0x23U, 0x03U, static_cast<uint8_t>(TB376FC_USB_HUB_FEAT_PORT_RESET), 0x00U,
            port, 0x00U, 0x00U, 0x00U
        };
        rc = tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, hubDevIndex, setRst, nullptr, 0U, false, nullptr);
        if (rc != TB376FC_OTG_OK) {
            continue;
        }

        // Poll GET_PORT_STATUS until PORT_RESET clears and PORT_ENABLE asserts
        bool portReady = false;
        uint32_t rawSts32 = 0U;
        for (uint32_t poll = 0U; poll < 50U; ++poll) {
            doUdelay(ops, 1000U);
            otgZeroMem(stsBuf, sizeof(stsBuf));
            actual = 0U;
            if (tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, hubDevIndex, getSts, stsBuf, 4U, true, &actual) != TB376FC_OTG_OK ||
                actual < 4U) {
                break;
            }
            portSts = readLe16(stsBuf + 0U);
            rawSts32 = readLe32(stsBuf + 0U);
            if ((portSts & TB376FC_USB_HUB_PORT_STS_RESET) == 0U &&
                (portSts & TB376FC_USB_HUB_PORT_STS_ENABLE) != 0U) {
                portReady = true;
                break;
            }
        }
        // Clear C_PORT_RESET (20)
        const uint8_t clrRst[8] = {
            0x23U, 0x01U, static_cast<uint8_t>(TB376FC_USB_HUB_FEAT_C_PORT_RESET), 0x00U,
            port, 0x00U, 0x00U, 0x00U
        };
        (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, hubDevIndex, clrRst, nullptr, 0U, false, nullptr);

        if (!portReady) {
            tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_HUB_PORT,
                                 hubSlotId, port, rawSts32, 0U);
            continue;
        }

        uint8_t childSpeed = TB376FC_XHCI_SPEED_FS;
        if (isSsHub) {
            childSpeed = TB376FC_XHCI_SPEED_SS;
        } else if ((portSts & TB376FC_USB_HUB_PORT_STS_LS) != 0U) {
            childSpeed = TB376FC_XHCI_SPEED_LS;
        } else if ((portSts & TB376FC_USB_HUB_PORT_STS_HS) != 0U) {
            childSpeed = TB376FC_XHCI_SPEED_HS;
        }

        // xHCI §6.2.2 RouteString nibble for this tier + nearest upstream HS Hub TT for LS/FS children
        const uint32_t routeShift = static_cast<uint32_t>(hubDepth) * 4U;
        const uint32_t routeStr   = (routeShift < 20U)
            ? (hubRoute | ((static_cast<uint32_t>(port) & 0x0fU) << routeShift))
            : hubRoute;
        uint8_t childTtSlot = 0U;
        uint8_t childTtPort = 0U;
        if (childSpeed == TB376FC_XHCI_SPEED_LS || childSpeed == TB376FC_XHCI_SPEED_FS) {
            if (hubSpeed == TB376FC_XHCI_SPEED_HS) {
                childTtSlot = hubSlotId;
                childTtPort = port;
            } else if (hubTtSlot != 0U) {
                childTtSlot = hubTtSlot;
                childTtPort = hubTtPort;
            }
        }
        const uint8_t childDepth = static_cast<uint8_t>(hubDepth + 1U);

        uint32_t childIdx = TB376FC_XHCI_MAX_SLOTS;
        rc = xhciEnumerateHubChildWithRetry(
            ctrl, ops, hubDevIndex, port, hubRootPort, hubSlotId, hubSpeed,
            childTtSlot, childTtPort, childDepth, routeStr, childSpeed, &childIdx);
        const uint32_t childSlot = (rc == TB376FC_OTG_OK && childIdx < TB376FC_XHCI_MAX_SLOTS)
            ? static_cast<uint32_t>(ctrl->devices[childIdx].slotId)
            : 0U;
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_HUB_PORT,
                             hubSlotId, port, rawSts32, childSlot);
        if (rc == TB376FC_OTG_ERR_NO_DEVICE) {
            // Unsupported internal dock function skipped & slot reclaimed -> remember port until unplug
            ctrl->devices[hubDevIndex].hubIgnoredPortMask |= static_cast<uint16_t>(UINT16_C(1) << port);
        } else if (rc == TB376FC_OTG_OK && childIdx < TB376FC_XHCI_MAX_SLOTS) {
            downstreamFound += 1U;
            // Tier-2 Hub Cascade (common in 7-port Type-C docks & monitor/keyboard built-in hubs)
            if ((ctrl->devices[childIdx].isHub || ctrl->devices[childIdx].devClass == TB376FC_USB_CLASS_HUB) &&
                childDepth < TB376FC_USB_HUB_MAX_DEPTH &&
                ctrl->enumDeviceCount < ctrl->maxSlots) {
                uint32_t subDownstream = 0U;
                if (tb376fc_usb_otg_xhci_enumerate_hub_ports(ctrl, ops, childIdx, &subDownstream) == TB376FC_OTG_OK) {
                    downstreamFound += subDownstream;
                }
            }
        }
    }

    ctrl->hubEnumCount += 1U;
    __atomic_store_n(&tb376fc_usb_otg_enum_devices, ctrl->enumDeviceCount, __ATOMIC_RELEASE);
    if (outDownstreamCount) {
        *outDownstreamCount = downstreamFound;
    }
    return TB376FC_OTG_OK;
}

extern "C" int tb376fc_usb_otg_xhci_poll_hub_changes(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t *outAddedMask,
    uint32_t *outRemovedMask) {
    if (outAddedMask) {
        *outAddedMask = 0U;
    }
    if (outRemovedMask) {
        *outRemovedMask = 0U;
    }
    if (!ctrl || !ops || !ctrl->hostActive) {
        return TB376FC_OTG_ERR_STATE;
    }

    uint32_t addedMask   = 0U;
    uint32_t removedMask = 0U;

    // 1. Check active Root Hub devices for physical disconnect (PORTSC.CCS == 0)
    for (uint32_t d = 0U; d < TB376FC_XHCI_MAX_SLOTS; ++d) {
        if (!ctrl->devices[d].valid || ctrl->devices[d].parentSlotId != 0U) {
            continue;
        }
        const uint8_t rPort = ctrl->devices[d].rootHubPortNum;
        if (rPort == 0U || rPort > ctrl->maxPorts) {
            continue;
        }
        uint32_t psc = 0U;
        if (readDwc3Reg(ops, ctrl->capLength + TB376FC_XHCI_OP_PORTSC(rPort - 1U), &psc) == TB376FC_OTG_OK &&
            (psc & TB376FC_XHCI_PORTSC_CCS) == 0U) {
            xhciDisableDevRecursive(ctrl, ops, d, &removedMask);
        }
    }

    // 2. Poll every active Hub's downstream ports for dynamic hot-unplug & hot-plug
    for (uint32_t h = 0U; h < TB376FC_XHCI_MAX_SLOTS; ++h) {
        if (!ctrl->devices[h].valid || !ctrl->devices[h].isHub || ctrl->devices[h].hubNumPorts == 0U) {
            continue;
        }
        const uint8_t hubSlotId   = ctrl->devices[h].slotId;
        const uint8_t hubRootPort = ctrl->devices[h].rootHubPortNum;
        const uint8_t hubSpeed    = ctrl->devices[h].speed;
        const uint8_t hubDepth    = ctrl->devices[h].hubDepth;
        const uint32_t hubRoute   = ctrl->devices[h].routeString;
        const uint8_t hubTtSlot   = ctrl->devices[h].ttHubSlotId;
        const uint8_t hubTtPort   = ctrl->devices[h].ttPortNum;
        const uint8_t numPorts    = ctrl->devices[h].hubNumPorts;
        const bool isSsHub        = (hubSpeed >= TB376FC_XHCI_SPEED_SS);

        for (uint8_t port = 1U; port <= numPorts; ++port) {
            if (!ctrl->devices[h].valid) {
                break;
            }
            const uint8_t getSts[8] = {0xA3U, 0x00U, 0x00U, 0x00U, port, 0x00U, 4U, 0x00U};
            uint8_t stsBuf[4];
            otgZeroMem(stsBuf, sizeof(stsBuf));
            uint32_t actual = 0U;
            if (tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, h, getSts, stsBuf, 4U, true, &actual) != TB376FC_OTG_OK ||
                actual < 4U) {
                break; // Hub itself stopped responding -> let root-port or next tick handle
            }
            uint16_t portSts = readLe16(stsBuf + 0U);
            const uint16_t portChg = readLe16(stsBuf + 2U);
            const bool connected = (portSts & TB376FC_USB_HUB_PORT_STS_CONN) != 0U;
            const bool enabled   = (portSts & TB376FC_USB_HUB_PORT_STS_ENABLE) != 0U;
            const bool connChg   = (portChg & TB376FC_USB_HUB_PORT_STS_CONN) != 0U;
            const uint16_t portBit = static_cast<uint16_t>(UINT16_C(1) << port);

            // Locate existing active child on (hubSlotId, port)
            uint32_t childIdx = TB376FC_XHCI_MAX_SLOTS;
            for (uint32_t d = 0U; d < TB376FC_XHCI_MAX_SLOTS; ++d) {
                if (ctrl->devices[d].valid &&
                    ctrl->devices[d].parentSlotId == hubSlotId &&
                    ctrl->devices[d].parentPortNum == port) {
                    childIdx = d;
                    break;
                }
            }

            if (childIdx < TB376FC_XHCI_MAX_SLOTS) {
                // Active child present: check for disconnect or port disable/reconnect
                if (!connected || connChg || !enabled) {
                    if (connChg) {
                        const uint8_t clrConn[8] = {
                            0x23U, 0x01U, static_cast<uint8_t>(TB376FC_USB_HUB_FEAT_C_PORT_CONN), 0x00U,
                            port, 0x00U, 0x00U, 0x00U
                        };
                        (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, h, clrConn, nullptr, 0U, false, nullptr);
                    }
                    if ((portChg & TB376FC_USB_HUB_PORT_STS_ENABLE) != 0U) {
                        const uint8_t clrEn[8] = {
                            0x23U, 0x01U, static_cast<uint8_t>(TB376FC_USB_HUB_FEAT_C_PORT_ENABLE), 0x00U,
                            port, 0x00U, 0x00U, 0x00U
                        };
                        (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, h, clrEn, nullptr, 0U, false, nullptr);
                    }
                    xhciDisableDevRecursive(ctrl, ops, childIdx, &removedMask);
                    ctrl->devices[h].hubIgnoredPortMask &= static_cast<uint16_t>(~portBit);
                    childIdx = TB376FC_XHCI_MAX_SLOTS;
                }
            } else if (!connected && ((ctrl->devices[h].hubIgnoredPortMask & portBit) != 0U)) {
                ctrl->devices[h].hubIgnoredPortMask &= static_cast<uint16_t>(~portBit);
                if (connChg) {
                    const uint8_t clrConn[8] = {
                        0x23U, 0x01U, static_cast<uint8_t>(TB376FC_USB_HUB_FEAT_C_PORT_CONN), 0x00U,
                        port, 0x00U, 0x00U, 0x00U
                    };
                    (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, h, clrConn, nullptr, 0U, false, nullptr);
                }
            }

            // Dynamic Hot-Plug: port is connected, currently unoccupied, not ignored, and slot available
            if (childIdx >= TB376FC_XHCI_MAX_SLOTS && connected &&
                ((ctrl->devices[h].hubIgnoredPortMask & portBit) == 0U) &&
                ctrl->enumDeviceCount < ctrl->maxSlots) {
                const uint8_t clrConn[8] = {
                    0x23U, 0x01U, static_cast<uint8_t>(TB376FC_USB_HUB_FEAT_C_PORT_CONN), 0x00U,
                    port, 0x00U, 0x00U, 0x00U
                };
                (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, h, clrConn, nullptr, 0U, false, nullptr);

                if (connChg) {
                    // USB 2.0 §7.1.7.3 T_ATTDB connect debounce (100 ms) on fresh downstream hot-plug
                    doUdelay(ops, 100000U);
                }
                const uint8_t setRst[8] = {
                    0x23U, 0x03U, static_cast<uint8_t>(TB376FC_USB_HUB_FEAT_PORT_RESET), 0x00U,
                    port, 0x00U, 0x00U, 0x00U
                };
                if (tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, h, setRst, nullptr, 0U, false, nullptr) != TB376FC_OTG_OK) {
                    continue;
                }
                bool portReady = false;
                uint32_t rawSts32 = 0U;
                for (uint32_t poll = 0U; poll < 50U; ++poll) {
                    doUdelay(ops, 1000U);
                    otgZeroMem(stsBuf, sizeof(stsBuf));
                    actual = 0U;
                    if (tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, h, getSts, stsBuf, 4U, true, &actual) != TB376FC_OTG_OK ||
                        actual < 4U) {
                        break;
                    }
                    portSts = readLe16(stsBuf + 0U);
                    rawSts32 = readLe32(stsBuf + 0U);
                    if ((portSts & TB376FC_USB_HUB_PORT_STS_RESET) == 0U &&
                        (portSts & TB376FC_USB_HUB_PORT_STS_ENABLE) != 0U) {
                        portReady = true;
                        break;
                    }
                }
                const uint8_t clrRst[8] = {
                    0x23U, 0x01U, static_cast<uint8_t>(TB376FC_USB_HUB_FEAT_C_PORT_RESET), 0x00U,
                    port, 0x00U, 0x00U, 0x00U
                };
                (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, h, clrRst, nullptr, 0U, false, nullptr);
                if (!portReady) {
                    continue;
                }

                uint8_t childSpeed = TB376FC_XHCI_SPEED_FS;
                if (isSsHub) {
                    childSpeed = TB376FC_XHCI_SPEED_SS;
                } else if ((portSts & TB376FC_USB_HUB_PORT_STS_LS) != 0U) {
                    childSpeed = TB376FC_XHCI_SPEED_LS;
                } else if ((portSts & TB376FC_USB_HUB_PORT_STS_HS) != 0U) {
                    childSpeed = TB376FC_XHCI_SPEED_HS;
                }

                const uint32_t routeShift = static_cast<uint32_t>(hubDepth) * 4U;
                const uint32_t routeStr   = (routeShift < 20U)
                    ? (hubRoute | ((static_cast<uint32_t>(port) & 0x0fU) << routeShift))
                    : hubRoute;
                uint8_t childTtSlot = 0U;
                uint8_t childTtPort = 0U;
                if (childSpeed == TB376FC_XHCI_SPEED_LS || childSpeed == TB376FC_XHCI_SPEED_FS) {
                    if (hubSpeed == TB376FC_XHCI_SPEED_HS) {
                        childTtSlot = hubSlotId;
                        childTtPort = port;
                    } else if (hubTtSlot != 0U) {
                        childTtSlot = hubTtSlot;
                        childTtPort = hubTtPort;
                    }
                }
                const uint8_t childDepth = static_cast<uint8_t>(hubDepth + 1U);

                uint32_t newIdx = TB376FC_XHCI_MAX_SLOTS;
                const int erc = xhciEnumerateHubChildWithRetry(
                    ctrl, ops, h, port, hubRootPort, hubSlotId, hubSpeed,
                    childTtSlot, childTtPort, childDepth, routeStr, childSpeed, &newIdx);
                const uint32_t newSlot = (erc == TB376FC_OTG_OK && newIdx < TB376FC_XHCI_MAX_SLOTS)
                    ? static_cast<uint32_t>(ctrl->devices[newIdx].slotId)
                    : 0U;
                tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_HUB_PORT,
                                     hubSlotId, port, rawSts32, newSlot);
                if (erc == TB376FC_OTG_ERR_NO_DEVICE) {
                    ctrl->devices[h].hubIgnoredPortMask |= portBit;
                } else if (erc == TB376FC_OTG_OK && newIdx < TB376FC_XHCI_MAX_SLOTS) {
                    addedMask |= (UINT32_C(1) << newIdx);
                    if ((ctrl->devices[newIdx].isHub || ctrl->devices[newIdx].devClass == TB376FC_USB_CLASS_HUB) &&
                        childDepth < TB376FC_USB_HUB_MAX_DEPTH &&
                        ctrl->enumDeviceCount < ctrl->maxSlots) {
                        uint32_t preValidMask = 0U;
                        for (uint32_t m = 0U; m < TB376FC_XHCI_MAX_SLOTS; ++m) {
                            if (ctrl->devices[m].valid) preValidMask |= (UINT32_C(1) << m);
                        }
                        (void)tb376fc_usb_otg_xhci_enumerate_hub_ports(ctrl, ops, newIdx, nullptr);
                        for (uint32_t m = 0U; m < TB376FC_XHCI_MAX_SLOTS; ++m) {
                            if (ctrl->devices[m].valid && ((preValidMask & (UINT32_C(1) << m)) == 0U)) {
                                addedMask |= (UINT32_C(1) << m);
                            }
                        }
                    }
                }
            }
        }
    }

    __atomic_store_n(&tb376fc_usb_otg_enum_devices, ctrl->enumDeviceCount, __ATOMIC_RELEASE);
    if (outAddedMask) {
        *outAddedMask = addedMask;
    }
    if (outRemovedMask) {
        *outRemovedMask = removedMask;
    }
    return TB376FC_OTG_OK;
}

extern "C" int tb376fc_usb_otg_xhci_enumerate_ports(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops) {
    if (!ctrl || !ops || !ctrl->hostActive) {
        return TB376FC_OTG_ERR_STATE;
    }

    uint32_t enumerated = 0U;

    for (uint32_t p = 0U; p < ctrl->maxPorts && ctrl->enumDeviceCount < ctrl->maxSlots; ++p) {
        // Incremental enum: skip any root port already enumerated in ctrl->devices[] so incremental
        // hot-plug on another port NEVER resets (PORTSC_PR) or double-enumerates an active device!
        bool alreadyEnumerated = false;
        for (uint32_t d = 0U; d < TB376FC_XHCI_MAX_SLOTS; ++d) {
            if (ctrl->devices[d].valid &&
                ctrl->devices[d].portNum == static_cast<uint8_t>(p + 1U) &&
                ctrl->devices[d].parentSlotId == 0U) {
                alreadyEnumerated = true;
                break;
            }
        }
        if (alreadyEnumerated) {
            continue;
        }
        uint32_t prePortsc = 0U;
        if (readDwc3Reg(ops, ctrl->capLength + TB376FC_XHCI_OP_PORTSC(p), &prePortsc) != TB376FC_OTG_OK ||
            (prePortsc & TB376FC_XHCI_PORTSC_CCS) == 0U) {
            // Port disconnected -> clear escalation ladder & backoff so next plug starts cleanly at attempt 1!
            ctrl->rootEnumAttempts[p] = 0U;
            ctrl->rootEnumBackoff[p]  = 0U;
            continue;
        }

        // Bug 1B + 5-Attempt Enumeration Ladder + 30s Backoff:
        //   Stock SM8735P H1 regs + PM7550BA repeater init are active from Attempt 1 (applied in
        //   dwc3SwitchToHost and guarded here if not yet applied), together with 's
        //   T_RSTRCY=15 ms, T_SETADDR=5 ms, and useSplit8=true from Attempt 1, plus BSR=1 fallback
        //   from Attempt 2 (alternating BSR=0 / BSR=1 through Attempt 5, then 30-poll backoff)!
        if (ctrl->rootEnumAttempts[p] >= TB376FC_OTG_LADDER_MAX_ATTEMPTS) {
            if (ctrl->rootEnumBackoff[p] > 0U) {
                ctrl->rootEnumBackoff[p] -= 1U;
                continue;
            }
            ctrl->rootEnumBackoff[p] = TB376FC_OTG_LADDER_BACKOFF_POLLS;
        }
        if (ctrl->rootEnumAttempts[p] < 0xffU) {
            ctrl->rootEnumAttempts[p] += 1U;
        }
        const uint32_t attempt = ctrl->rootEnumAttempts[p];

        XhciEnumLadderCfg lcfg;
        otgZeroMem(&lcfg, sizeof(lcfg));
        lcfg.attempt   = static_cast<uint8_t>((attempt <= 0xffU) ? attempt : 0xffU);
        lcfg.stage     = 2U;
        const uint32_t rstrcyMs = TB376FC_OTG_T_RSTRCY_MS;
        lcfg.setAddrMs = static_cast<uint8_t>(TB376FC_OTG_T_SETADDR_MS);
        lcfg.useSplit8 = true;
        lcfg.useBsr1   = ((attempt & 1U) == 0U);
        if (!ctrl->h1HostRegsApplied) {
            applyStageBH1HostRegs(ctrl, ops);
        }

        uint8_t speed = 0U;
        int rc = xhciResetRootHubPort(ctrl, ops, p, &speed);
        if (rc != TB376FC_OTG_OK) {
            continue;
        }
        if (rstrcyMs > 0U) {
            // USB 2.0 §7.1.7.3 T_RSTRCY (>= 10 ms post-reset recovery before SET_ADDRESS)
            doUdelay(ops, rstrcyMs * 1000U);
        }
        uint32_t portscNow = 0U;
        (void)readDwc3Reg(ops, ctrl->capLength + TB376FC_XHCI_OP_PORTSC(p), &portscNow);
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_PORT_SPEED,
                             p + 1U, speed, portscNow, 0U);

        // Log per-attempt delays + live Host registers BEFORE enumeration (unconfounded H2 vs H1 proof!)
        {
            uint32_t g1Live = 0U, g2Live = 0U, g3Live = 0U;
            (void)readDwc3Reg(ops, TB376FC_OTG_DWC3_GUCTL1, &g1Live);
            (void)readDwc3Reg(ops, TB376FC_OTG_DWC3_GUSB2PHYCFG0, &g2Live);
            (void)readDwc3Reg(ops, TB376FC_OTG_DWC3_GUCTL3, &g3Live);
            uint8_t e8Live = 0U, edLive = 0U;
            const bool repLiveOk = readEusb2RepeaterRegs(ctrl, &e8Live, &edLive);
            const uint32_t attA1 = (static_cast<uint32_t>(lcfg.stage) << 24U) |
                                   (static_cast<uint32_t>(lcfg.attempt) << 16U) |
                                   ((rstrcyMs & 0xffU) << 8U) |
                                   ((static_cast<uint32_t>(lcfg.setAddrMs) & 0x7fU) << 1U) |
                                   (lcfg.useBsr1 ? 1U : 0U);
            const uint32_t attA3 = ((g2Live & 0x1ffU) << 23U) |
                                   (((g3Live & TB376FC_OTG_DWC3_GUCTL3_HOST_B16) != 0U) ? (UINT32_C(1) << 22U) : 0U) |
                                   ((static_cast<uint32_t>(speed) & 0x1fU) << 17U) |
                                   ((repLiveOk ? UINT32_C(1) : UINT32_C(0)) << 16U) |
                                   (static_cast<uint32_t>(e8Live) << 8U) |
                                   static_cast<uint32_t>(edLive);
            tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                                 0x0419U, attA1, g1Live, attA3);
        }

        uint32_t devIndex = TB376FC_XHCI_MAX_SLOTS;
        rc = xhciEnumerateDeviceOnSlot(
            ctrl, ops, static_cast<uint8_t>(p + 1U), 0U, 0U, 0U, 0U, 0U, 0U, 0U, speed, &lcfg, &devIndex);
        if (rc != TB376FC_OTG_OK || devIndex >= TB376FC_XHCI_MAX_SLOTS) {
            if (attempt == TB376FC_OTG_LADDER_MAX_ATTEMPTS) {
                ctrl->rootEnumBackoff[p] = TB376FC_OTG_LADDER_BACKOFF_POLLS;
                tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                                     0x041cU, ((p + 1U) << 16U) | attempt, portscNow,
                                     TB376FC_OTG_LADDER_BACKOFF_POLLS);
            }
            continue;
        }
        ctrl->rootEnumBackoff[p] = 0U;
        enumerated += 1U;

        // If a USB Hub (class 0x09) is attached on the Root Hub, automatically enumerate downstream devices
        // (including Tier-2 cascaded hubs inside 7-port Type-C docks)!
        if (ctrl->devices[devIndex].isHub || ctrl->devices[devIndex].devClass == TB376FC_USB_CLASS_HUB) {
            uint32_t downstream = 0U;
            if (tb376fc_usb_otg_xhci_enumerate_hub_ports(ctrl, ops, devIndex, &downstream) == TB376FC_OTG_OK) {
                enumerated += downstream;
            }
        }
    }

    ctrl->rootPortChangePending = false;
    __atomic_store_n(&tb376fc_usb_otg_enum_devices, ctrl->enumDeviceCount, __ATOMIC_RELEASE);
    return (enumerated > 0U) ? TB376FC_OTG_OK : TB376FC_OTG_ERR_NO_DEVICE;
}

extern "C" int tb376fc_usb_otg_xhci_read_hid_boot_report(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint8_t *outReport,
    uint32_t reportCap,
    uint32_t *outLen) {
    if (!ctrl || !ops || !ctrl->hostActive || !outReport || !outLen || reportCap == 0U ||
        devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid) {
        return TB376FC_OTG_ERR_ARG;
    }
    const Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    if (dev->hidIntInEp == 0U) {
        return TB376FC_OTG_ERR_STATE;
    }
    uint32_t reqLen = (dev->hidIntInMps > 0U) ? static_cast<uint32_t>(dev->hidIntInMps) : 8U;
    if (reqLen > reportCap) {
        reqLen = reportCap;
    }
    if (reqLen > 2048U) {
        reqLen = 2048U;
    }

    otgZeroMem(ctrl->dma.virtBase + kDmaOffCtrlData, reqLen);
    uint32_t actual = 0U;
    const int rc = xhciNormalTransfer(ctrl, ops, devIndex, dev->hidIntInEp, 1U, kDmaOffCtrlData, reqLen, &actual);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    otgCopyMem(outReport, ctrl->dma.virtBase + kDmaOffCtrlData, actual);
    *outLen = actual;
    return TB376FC_OTG_OK;
}

namespace {

int armHidInterruptInTrb(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    bool secondary,
    uint32_t reqLen,
    uint32_t dmaOff,
    uint8_t dci) {
    Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    const uint64_t bufPhys = ctrl->dma.physBase + dmaOff;
    uint8_t *bufVirt = ctrl->dma.virtBase + dmaOff;
    otgZeroMem(bufVirt, reqLen);
    doCacheFlush(ops, bufVirt, bufPhys, reqLen);
    const uint32_t ringKind = secondary ? 3U : 1U;
    const uint32_t ringOff = ringPhysOffsetForSlot(devIndex, ringKind);
    uint32_t *enqPtr = secondary ? &dev->hid2InEnqIdx : &dev->dataInEnqIdx;
    uint8_t *cycPtr  = secondary ? &dev->hid2InCycle  : &dev->dataInCycle;
    const uint32_t trbCtrl = (TB376FC_XHCI_TRB_NORMAL << 10U) |
                             (UINT32_C(1) << 5U) | // IOC
                             (UINT32_C(1) << 2U);  // ISP
    (void)enqueueTrb(ctrl, ops, ringOff, TB376FC_XHCI_XFER_RING_TRBS,
                     enqPtr, cycPtr,
                     static_cast<uint32_t>(bufPhys & UINT64_C(0xffffffff)),
                     static_cast<uint32_t>((bufPhys >> 32U) & UINT64_C(0xffffffff)),
                     reqLen & UINT32_C(0x1ffff), trbCtrl);
    const int dbRc = guardedWriteDwc3Reg(
        ctrl, ops, ctrl->dbOff + (static_cast<uint32_t>(dev->slotId) * 4U),
        static_cast<uint32_t>(dci), false);
    if (dbRc != TB376FC_OTG_OK) {
        return dbRc;
    }
    doDsb(ops);
    if (secondary) {
        dev->hid2InPending = true;
    } else {
        dev->hidInPending = true;
    }
    return TB376FC_OTG_OK;
}

int xhciPollHidEndpointNonblocking(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    bool secondary,
    uint8_t *outReport,
    uint32_t reportCap,
    uint32_t *outLen) {
    if (outLen) {
        *outLen = 0U;
    }
    if (!ctrl || !ops || !ctrl->hostActive || !outReport || !outLen || reportCap == 0U ||
        devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid) {
        return TB376FC_OTG_ERR_ARG;
    }
    Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    const uint8_t epAddr  = secondary ? dev->hid2IntInEp  : dev->hidIntInEp;
    const uint16_t epMps  = secondary ? dev->hid2IntInMps : dev->hidIntInMps;
    bool *pendingPtr      = secondary ? &dev->hid2InPending    : &dev->hidInPending;
    bool *readyPtr        = secondary ? &dev->hid2EvtReady     : &dev->hidEvtReady;
    uint32_t *actualPtr   = secondary ? &dev->hid2EvtActualLen : &dev->hidEvtActualLen;
    uint8_t *evtCcPtr     = secondary ? &dev->hid2EvtCc        : &dev->hidEvtCc;
    uint8_t *errCntPtr    = secondary ? &dev->hid2ErrCount     : &dev->hidErrCount;
    bool *offlinePtr      = secondary ? &dev->hid2Offline      : &dev->hidOffline;

    if (epAddr == 0U) {
        return TB376FC_OTG_ERR_STATE;
    }
    if (*offlinePtr) {
        return TB376FC_OTG_ERR_NO_DEVICE;
    }

    const uint32_t reqLen = hidReqLenForMps(epMps);
    const uint32_t dmaBase = secondary ? kDmaOffHid2BufBase : kDmaOffHidBufBase;
    const uint32_t dmaOff  = dmaBase + (devIndex * kDmaHidBufStride);
    const uint64_t bufPhys = ctrl->dma.physBase + dmaOff;
    uint8_t *bufVirt       = ctrl->dma.virtBase + dmaOff;
    const uint8_t dci      = epAddrToDci(epAddr);
    const uint32_t ringKind = secondary ? 3U : 1U;

    // 0. Handle any stashed error completion code captured asynchronously by pollEventRingMatch
    if (!*readyPtr && !*pendingPtr && *evtCcPtr != 0U &&
        *evtCcPtr != TB376FC_XHCI_CC_SUCCESS && *evtCcPtr != TB376FC_XHCI_CC_SHORT_PACKET) {
        const uint8_t stashedCc = *evtCcPtr;
        *evtCcPtr = 0U;
        if (*errCntPtr < 255U) {
            *errCntPtr += 1U;
        }
        if (*errCntPtr <= 4U) {
            tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                                 0x0b01U, dev->slotId, static_cast<uint32_t>(epAddr), stashedCc);
        }
        (void)xhciResetAndAdvanceEndpoint(ctrl, ops, devIndex, epAddr, ringKind);
        if (stashedCc == TB376FC_XHCI_CC_STALL) {
            const uint8_t clrHalt[8] = {0x02U, 0x01U, 0x00U, 0x00U, epAddr, 0x00U, 0x00U, 0x00U};
            (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, clrHalt, nullptr, 0U, false, nullptr);
        }
        if (*errCntPtr >= 8U) {
            *offlinePtr = true;
            return TB376FC_OTG_ERR_NO_DEVICE;
        }
    }

    // 1. Arm one Normal TRB on this HID endpoint's Interrupt IN ring if not already pending
    if (!*pendingPtr && !*readyPtr) {
        const int armRc = armHidInterruptInTrb(ctrl, ops, devIndex, secondary, reqLen, dmaOff, dci);
        if (armRc != TB376FC_OTG_OK) {
            return armRc;
        }
    }

    // 2. Non-blocking Event Ring probe (drains past unrelated PSC / sibling HID events without blocking!)
    if (!*readyPtr && *pendingPtr) {
        Tb376fcXhciTrb evt;
        otgZeroMem(&evt, sizeof(evt));
        const int prc = pollEventRingMatch(ctrl, ops, TB376FC_XHCI_TRB_EVT_TRANSFER,
                                           dev->slotId, dci, 1U, &evt, false);
        if (prc == TB376FC_OTG_OK) {
            *pendingPtr = false;
            const uint32_t cc = (evt.status >> 24U) & 0xffU;
            *evtCcPtr = static_cast<uint8_t>(cc);
            if (cc == TB376FC_XHCI_CC_SUCCESS || cc == TB376FC_XHCI_CC_SHORT_PACKET) {
                const uint32_t residual = evt.status & UINT32_C(0x00ffffff);
                *actualPtr = (residual <= reqLen) ? (reqLen - residual) : 0U;
                *readyPtr = true;
            } else if (isXhciHaltingXferCc(cc)) {
                *evtCcPtr = 0U;
                if (*errCntPtr < 255U) {
                    *errCntPtr += 1U;
                }
                if (*errCntPtr <= 4U) {
                    tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                                         0x0b02U, dev->slotId, static_cast<uint32_t>(epAddr), cc);
                }
                (void)xhciResetAndAdvanceEndpoint(ctrl, ops, devIndex, epAddr, ringKind);
                if (cc == TB376FC_XHCI_CC_STALL) {
                    const uint8_t clrHalt[8] = {0x02U, 0x01U, 0x00U, 0x00U, epAddr, 0x00U, 0x00U, 0x00U};
                    (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, clrHalt, nullptr, 0U, false, nullptr);
                }
                if (*errCntPtr >= 8U) {
                    *offlinePtr = true;
                    return TB376FC_OTG_ERR_NO_DEVICE;
                }
            }
        }
    }

    if (!*readyPtr) {
        return TB376FC_OTG_ERR_NOT_READY;
    }

    doCacheFlush(ops, bufVirt, bufPhys, reqLen);
    uint32_t copyLen = *actualPtr;
    if (copyLen > reportCap) {
        copyLen = reportCap;
    }
    if (copyLen > 0U) {
        otgCopyMem(outReport, bufVirt, copyLen);
    }
    *readyPtr  = false;
    *actualPtr = 0U;
    *evtCcPtr  = 0U;
    *errCntPtr = 0U;
    *outLen    = copyLen;
    ctrl->transfersCompleted += 1U;

    // Immediately re-arm next Interrupt IN TRB so there is ZERO dead gap between
    // consecutive keystrokes / 125Hz wired mouse packets!
    (void)armHidInterruptInTrb(ctrl, ops, devIndex, secondary, reqLen, dmaOff, dci);
    return TB376FC_OTG_OK;
}

inline int16_t clampHidMouseS16(int32_t v) {
    if (v > 32767) {
        return 32767;
    }
    if (v < -32767) {
        return -32767;
    }
    return static_cast<int16_t>(v);
}

inline int8_t clampHidMouseS8(int32_t v) {
    if (v > 127) {
        return 127;
    }
    if (v < -127) {
        return -127;
    }
    return static_cast<int8_t>(v);
}

inline int32_t satAddHidS32(int32_t acc, int32_t delta) {
    constexpr int32_t kBound = INT32_C(1000000);
    if (acc > kBound) acc = kBound;
    if (acc < -kBound) acc = -kBound;
    if (delta > kBound) delta = kBound;
    if (delta < -kBound) delta = -kBound;
    const uint32_t sumU = static_cast<uint32_t>(acc) + static_cast<uint32_t>(delta);
    const int32_t sum   = static_cast<int32_t>(sumU);
    if (sum > kBound) return kBound;
    if (sum < -kBound) return -kBound;
    return sum;
}

int32_t extractHidReportBits(
    const uint8_t *buf,
    size_t bufLen,
    uint16_t bitOff,
    uint8_t bitCount,
    bool isSigned) {
    if (!buf || bitCount == 0U || bitCount > 32U) {
        return 0;
    }
    uint32_t raw = 0U;
    for (uint8_t k = 0U; k < bitCount; ++k) {
        const uint32_t bitIdx = static_cast<uint32_t>(bitOff) + static_cast<uint32_t>(k);
        const size_t byteIdx  = static_cast<size_t>(bitIdx >> 3U);
        if (byteIdx >= bufLen) {
            break;
        }
        const uint32_t bit = (static_cast<uint32_t>(buf[byteIdx]) >> (bitIdx & 7U)) & 1U;
        raw |= (bit << k);
    }
    if (isSigned && bitCount < 32U) {
        const uint32_t signBit = UINT32_C(1) << (bitCount - 1U);
        if ((raw & signBit) != 0U) {
            raw |= (~UINT32_C(0) << bitCount);
        }
    }
    return static_cast<int32_t>(raw);
}

int armHidMouseBurstTrbs(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    bool secondary,
    uint32_t reqLen,
    uint8_t dci) {
    Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    const uint32_t ringKind = secondary ? 3U : 1U;
    const uint32_t ringOff  = ringPhysOffsetForSlot(devIndex, ringKind);
    uint32_t *enqPtr        = secondary ? &dev->hid2InEnqIdx : &dev->dataInEnqIdx;
    uint8_t *cycPtr         = secondary ? &dev->hid2InCycle  : &dev->dataInCycle;
    const uint32_t slotBase = kDmaOffHidMouseBurstBase + (devIndex * kDmaHidMouseBurstStride);
    uint32_t newlyArmed     = 0U;

    while ((static_cast<uint32_t>(dev->hidMouseArmedCount) +
            static_cast<uint32_t>(dev->hidMouseReadyCount)) < TB376FC_OTG_HID_MOUSE_BURST_MAX) {
        const uint8_t bufSlot = dev->hidMouseArmIdx;
        const uint32_t dmaOff = slotBase + (static_cast<uint32_t>(bufSlot) * kDmaHidBufStride);
        const uint64_t bufPhys = ctrl->dma.physBase + dmaOff;
        uint8_t *bufVirt = ctrl->dma.virtBase + dmaOff;
        otgZeroMem(bufVirt, reqLen);
        doCacheFlush(ops, bufVirt, bufPhys, reqLen);
        const uint32_t trbCtrl = (TB376FC_XHCI_TRB_NORMAL << 10U) |
                                 (UINT32_C(1) << 5U) | // IOC
                                 (UINT32_C(1) << 2U);  // ISP
        (void)enqueueTrb(ctrl, ops, ringOff, TB376FC_XHCI_XFER_RING_TRBS,
                         enqPtr, cycPtr,
                         static_cast<uint32_t>(bufPhys & UINT64_C(0xffffffff)),
                         static_cast<uint32_t>((bufPhys >> 32U) & UINT64_C(0xffffffff)),
                         reqLen & UINT32_C(0x1ffff), trbCtrl);
        dev->hidMouseArmIdx = static_cast<uint8_t>((bufSlot + 1U) & 3U);
        dev->hidMouseArmedCount += 1U;
        newlyArmed += 1U;
    }

    if (newlyArmed > 0U) {
        const int dbRc = guardedWriteDwc3Reg(
            ctrl, ops, ctrl->dbOff + (static_cast<uint32_t>(dev->slotId) * 4U),
            static_cast<uint32_t>(dci), false);
        if (dbRc != TB376FC_OTG_OK) {
            return dbRc;
        }
        doDsb(ops);
    }
    return TB376FC_OTG_OK;
}

} // namespace

extern "C" int tb376fc_usb_otg_xhci_poll_hid_nonblocking(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint8_t *outReport,
    uint32_t reportCap,
    uint32_t *outLen) {
    return xhciPollHidEndpointNonblocking(ctrl, ops, devIndex, false, outReport, reportCap, outLen);
}

extern "C" int tb376fc_usb_otg_xhci_poll_hid2_nonblocking(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint8_t *outReport,
    uint32_t reportCap,
    uint32_t *outLen) {
    return xhciPollHidEndpointNonblocking(ctrl, ops, devIndex, true, outReport, reportCap, outLen);
}

extern "C" const uint8_t *tb376fc_usb_otg_hid_get_kbd_descriptor(size_t *outLen) {
    if (outLen) {
        *outLen = sizeof(kUsbBootKbdReportDesc);
    }
    return kUsbBootKbdReportDesc;
}

extern "C" const uint8_t *tb376fc_usb_otg_hid_get_mouse_descriptor(size_t *outLen) {
    if (outLen) {
        *outLen = sizeof(kUsbBootMouseReportDesc);
    }
    return kUsbBootMouseReportDesc;
}

extern "C" int tb376fc_usb_otg_hid_translate_boot_kbd(
    const uint8_t *inBoot,
    size_t inLen,
    uint8_t outReport[TB376FC_OTG_HID_KBD_REPORT_BYTES]) {
    if (!inBoot || !outReport || inLen < 8U) {
        return TB376FC_OTG_ERR_ARG;
    }
    outReport[0] = TB376FC_OTG_HID_KBD_REPORT_ID;
    otgCopyMem(outReport + 1U, inBoot, 8U);
    return TB376FC_OTG_OK;
}

extern "C" int tb376fc_usb_otg_hid_parse_mouse_report_desc(
    const uint8_t *desc,
    size_t descLen,
    Tb376fcOtgHidMouseLayout *outLayout) {
    if (!outLayout) {
        return TB376FC_OTG_ERR_ARG;
    }
    otgZeroMem(outLayout, sizeof(*outLayout));
    if (!desc || descLen < 8U || descLen > 4096U) {
        return TB376FC_OTG_ERR_PROTO;
    }

    struct HidGlobalState {
        uint32_t usagePage;
        int32_t  logicalMin;
        int32_t  logicalMax;
        uint32_t reportSize;
        uint32_t reportCount;
        uint8_t  reportId;
        bool     hasReportId;
    };
    struct HidLocalState {
        uint32_t usages[16];
        uint32_t usageCount;
        uint32_t usageMin;
        uint32_t usageMax;
        bool     hasUsageRange;
    };
    struct ReportBitTrack {
        bool     used;
        uint8_t  id;
        uint16_t bitPos;
    };

    HidGlobalState g;
    HidGlobalState gStack[4];
    HidLocalState loc;
    ReportBitTrack tracks[8];
    Tb376fcOtgHidMouseLayout cands[4];
    bool candUsed[4];
    otgZeroMem(&g, sizeof(g));
    otgZeroMem(gStack, sizeof(gStack));
    otgZeroMem(&loc, sizeof(loc));
    otgZeroMem(tracks, sizeof(tracks));
    otgZeroMem(cands, sizeof(cands));
    otgZeroMem(candUsed, sizeof(candUsed));

    uint32_t gSp          = 0U;
    uint8_t collDepth     = 0U;
    uint8_t mouseAppDepth = 0U;
    size_t pos            = 0U;

    while (pos < descLen) {
        const uint8_t hdr = desc[pos];
        if (hdr == 0xfeU) {
            if (pos + 2U >= descLen) {
                break;
            }
            const size_t longLen = desc[pos + 1U];
            if (pos + 3U + longLen > descLen) {
                break;
            }
            pos += 3U + longLen;
            continue;
        }
        const uint8_t sizeCode = static_cast<uint8_t>(hdr & 0x03U);
        const uint8_t dataLen  = (sizeCode == 3U) ? 4U : sizeCode;
        const uint8_t itemType = static_cast<uint8_t>((hdr >> 2U) & 0x03U);
        const uint8_t itemTag  = static_cast<uint8_t>((hdr >> 4U) & 0x0fU);
        if (pos + 1U + dataLen > descLen) {
            break;
        }
        uint32_t uval = 0U;
        for (uint8_t b = 0U; b < dataLen; ++b) {
            uval |= static_cast<uint32_t>(desc[pos + 1U + b]) << (static_cast<uint32_t>(b) * 8U);
        }
        int32_t sval = 0;
        if (dataLen == 1U) {
            sval = static_cast<int32_t>(static_cast<int8_t>(uval & 0xffU));
        } else if (dataLen == 2U) {
            sval = static_cast<int32_t>(static_cast<int16_t>(uval & 0xffffU));
        } else if (dataLen == 4U) {
            sval = static_cast<int32_t>(uval);
        }
        pos += 1U + dataLen;

        if (itemType == 1U) { // Global
            if (itemTag == 0x00U) {
                g.usagePage = uval & 0xffffU;
            } else if (itemTag == 0x01U) {
                g.logicalMin = sval;
            } else if (itemTag == 0x02U) {
                g.logicalMax = sval;
            } else if (itemTag == 0x07U) {
                g.reportSize = uval;
            } else if (itemTag == 0x08U) {
                g.reportId    = static_cast<uint8_t>(uval & 0xffU);
                g.hasReportId = (g.reportId != 0U);
            } else if (itemTag == 0x09U) {
                g.reportCount = uval;
            } else if (itemTag == 0x0aU) { // Push
                if (gSp < 4U) {
                    gStack[gSp++] = g;
                }
            } else if (itemTag == 0x0bU) { // Pop
                if (gSp > 0U) {
                    g = gStack[--gSp];
                }
            }
        } else if (itemType == 2U) { // Local
            const uint32_t fullUsage = (dataLen == 4U) ? uval : ((g.usagePage << 16U) | (uval & 0xffffU));
            if (itemTag == 0x00U) {
                if (loc.usageCount < 16U) {
                    loc.usages[loc.usageCount++] = fullUsage;
                }
            } else if (itemTag == 0x01U) {
                loc.usageMin      = fullUsage;
                loc.hasUsageRange = true;
            } else if (itemTag == 0x02U) {
                loc.usageMax      = fullUsage;
                loc.hasUsageRange = true;
            }
        } else if (itemType == 0U) { // Main
            if (itemTag == 0x0aU) { // Collection
                if (collDepth == 0U && (uval & 0xffU) == 0x01U) {
                    for (uint32_t u = 0U; u < loc.usageCount; ++u) {
                        if (loc.usages[u] == UINT32_C(0x00010002) || loc.usages[u] == UINT32_C(0x00010001)) {
                            mouseAppDepth = 1U;
                            break;
                        }
                    }
                }
                if (collDepth < 32U) {
                    collDepth += 1U;
                }
            } else if (itemTag == 0x0cU) { // End Collection
                if (collDepth > 0U) {
                    collDepth -= 1U;
                    if (collDepth < mouseAppDepth) {
                        mouseAppDepth = 0U;
                    }
                }
            } else if (itemTag == 0x08U) { // Input
                if (g.reportSize > 64U || g.reportCount > 256U) {
                    return TB376FC_OTG_ERR_PROTO;
                }
                const uint32_t totalBits = g.reportSize * g.reportCount;
                const uint8_t rid = g.hasReportId ? g.reportId : 0U;
                ReportBitTrack *trk = nullptr;
                for (uint32_t t = 0U; t < 8U; ++t) {
                    if (tracks[t].used && tracks[t].id == rid) {
                        trk = &tracks[t];
                        break;
                    }
                }
                if (!trk) {
                    for (uint32_t t = 0U; t < 8U; ++t) {
                        if (!tracks[t].used) {
                            tracks[t].used   = true;
                            tracks[t].id     = rid;
                            tracks[t].bitPos = 0U;
                            trk = &tracks[t];
                            break;
                        }
                    }
                }
                const uint32_t payloadBase = trk ? static_cast<uint32_t>(trk->bitPos) : 0U;
                const uint32_t pktBase     = payloadBase + (g.hasReportId ? 8U : 0U);
                if (trk) {
                    const uint32_t nextPos = payloadBase + totalBits;
                    trk->bitPos = (nextPos <= 4096U) ? static_cast<uint16_t>(nextPos) : 4096U;
                }

                const bool isData = (uval & 0x01U) == 0U;
                const bool isVar  = (uval & 0x02U) != 0U;
                const bool isRel  = (uval & 0x04U) != 0U;
                if (mouseAppDepth > 0U && isData && isVar && g.reportSize > 0U && g.reportCount > 0U) {
                    Tb376fcOtgHidMouseLayout *cand = nullptr;
                    for (uint32_t c = 0U; c < 4U; ++c) {
                        if (candUsed[c] && cands[c].hasReportId == g.hasReportId && cands[c].reportId == rid) {
                            cand = &cands[c];
                            break;
                        }
                    }
                    if (!cand) {
                        for (uint32_t c = 0U; c < 4U; ++c) {
                            if (!candUsed[c]) {
                                candUsed[c]          = true;
                                cands[c].hasReportId = g.hasReportId;
                                cands[c].reportId    = rid;
                                cand = &cands[c];
                                break;
                            }
                        }
                    }
                    if (cand) {
                        for (uint32_t k = 0U; k < g.reportCount; ++k) {
                            uint32_t fu = 0U;
                            if (loc.usageCount > 0U) {
                                fu = loc.usages[(k < loc.usageCount) ? k : (loc.usageCount - 1U)];
                            } else if (loc.hasUsageRange) {
                                const uint32_t u = loc.usageMin + k;
                                fu = (u <= loc.usageMax) ? u : loc.usageMax;
                            }
                            const uint32_t fBitOff = pktBase + (k * g.reportSize);
                            if (fBitOff + g.reportSize > 512U) {
                                break;
                            }
                            const uint32_t fPage = fu >> 16U;
                            const uint32_t fId   = fu & 0xffffU;
                            if (fPage == 0x09U && g.reportSize == 1U) {
                                if (cand->btnCount == 0U && fId == 1U) {
                                    cand->btnBitOff = static_cast<uint16_t>(fBitOff);
                                    cand->btnCount  = 1U;
                                } else if (cand->btnCount > 0U && cand->btnCount < 8U &&
                                           fBitOff == static_cast<uint32_t>(cand->btnBitOff) + cand->btnCount &&
                                           fId == static_cast<uint32_t>(cand->btnCount) + 1U) {
                                    cand->btnCount += 1U;
                                }
                            } else if (fPage == 0x01U && isRel && g.reportSize >= 2U && g.reportSize <= 32U) {
                                const bool isSigned = (g.logicalMin < 0);
                                if (fId == 0x30U && cand->xBits == 0U) {
                                    cand->xBitOff = static_cast<uint16_t>(fBitOff);
                                    cand->xBits   = static_cast<uint8_t>(g.reportSize);
                                    cand->xSigned = isSigned;
                                } else if (fId == 0x31U && cand->yBits == 0U) {
                                    cand->yBitOff = static_cast<uint16_t>(fBitOff);
                                    cand->yBits   = static_cast<uint8_t>(g.reportSize);
                                    cand->ySigned = isSigned;
                                } else if (fId == 0x38U && cand->wheelBits == 0U) {
                                    cand->wheelBitOff = static_cast<uint16_t>(fBitOff);
                                    cand->wheelBits   = static_cast<uint8_t>(g.reportSize);
                                    cand->wheelSigned = isSigned;
                                }
                            }
                        }
                    }
                }
            }
            otgZeroMem(&loc, sizeof(loc));
        }
    }

    for (uint32_t c = 0U; c < 4U; ++c) {
        if (!candUsed[c] || cands[c].xBits == 0U || cands[c].yBits == 0U) {
            continue;
        }
        uint32_t maxBit = static_cast<uint32_t>(cands[c].xBitOff) + cands[c].xBits;
        const uint32_t yEnd = static_cast<uint32_t>(cands[c].yBitOff) + cands[c].yBits;
        if (yEnd > maxBit) {
            maxBit = yEnd;
        }
        if (cands[c].btnCount > 0U) {
            const uint32_t bEnd = static_cast<uint32_t>(cands[c].btnBitOff) + cands[c].btnCount;
            if (bEnd > maxBit) {
                maxBit = bEnd;
            }
        }
        uint32_t minBytes = (maxBit + 7U) / 8U;
        if (cands[c].hasReportId && minBytes < 2U) {
            minBytes = 2U;
        }
        if (minBytes == 0U || minBytes > 64U) {
            continue;
        }
        cands[c].minReportBytes = static_cast<uint16_t>(minBytes);
        cands[c].valid          = true;
        *outLayout              = cands[c];
        return TB376FC_OTG_OK;
    }
    return TB376FC_OTG_ERR_PROTO;
}

extern "C" int tb376fc_usb_otg_hid_decode_mouse_packet(
    const Tb376fcOtgHidMouseLayout *layoutOpt,
    const uint8_t *rawReport,
    size_t rawLen,
    Tb376fcOtgMouseSample *outSample) {
    if (!rawReport || !outSample || rawLen == 0U) {
        return TB376FC_OTG_ERR_ARG;
    }
    otgZeroMem(outSample, sizeof(*outSample));

    if (layoutOpt && layoutOpt->valid) {
        if (layoutOpt->hasReportId) {
            if (rawReport[0] != layoutOpt->reportId) {
                return TB376FC_OTG_ERR_NOT_READY;
            }
        }
        if (rawLen < layoutOpt->minReportBytes) {
            return TB376FC_OTG_ERR_PROTO;
        }
        uint8_t btn = 0U;
        if (layoutOpt->btnCount > 0U) {
            const uint8_t bCnt = (layoutOpt->btnCount > 5U) ? 5U : layoutOpt->btnCount;
            btn = static_cast<uint8_t>(
                extractHidReportBits(rawReport, rawLen, layoutOpt->btnBitOff, bCnt, false) & 0x1fU);
        }
        const int32_t dx = extractHidReportBits(
            rawReport, rawLen, layoutOpt->xBitOff, layoutOpt->xBits, layoutOpt->xSigned);
        const int32_t dy = extractHidReportBits(
            rawReport, rawLen, layoutOpt->yBitOff, layoutOpt->yBits, layoutOpt->ySigned);
        int32_t wheel = 0;
        if (layoutOpt->wheelBits > 0U &&
            (rawLen * 8U) >= (static_cast<size_t>(layoutOpt->wheelBitOff) + layoutOpt->wheelBits)) {
            wheel = extractHidReportBits(
                rawReport, rawLen, layoutOpt->wheelBitOff, layoutOpt->wheelBits, layoutOpt->wheelSigned);
        }
        outSample->buttons = btn;
        outSample->dx      = clampHidMouseS16(dx);
        outSample->dy      = clampHidMouseS16(dy);
        outSample->wheel   = clampHidMouseS8(wheel);
        return TB376FC_OTG_OK;
    }

    // Boot Mouse fallback: [btn, dx(i8), dy(i8), optional wheel(i8)]
    if (rawLen < 3U) {
        return TB376FC_OTG_ERR_ARG;
    }
    outSample->buttons = static_cast<uint8_t>(rawReport[0] & 0x1fU);
    outSample->dx      = static_cast<int16_t>(static_cast<int8_t>(rawReport[1]));
    outSample->dy      = static_cast<int16_t>(static_cast<int8_t>(rawReport[2]));
    outSample->wheel   = (rawLen >= 4U)
        ? clampHidMouseS8(static_cast<int32_t>(static_cast<int8_t>(rawReport[3])))
        : 0;
    return TB376FC_OTG_OK;
}

extern "C" void tb376fc_usb_otg_hid_encode_mouse_report(
    const Tb376fcOtgMouseSample *sample,
    uint8_t outReport[TB376FC_OTG_HID_MOUSE_REPORT_BYTES]) {
    if (!sample || !outReport) {
        return;
    }
    outReport[0] = TB376FC_OTG_HID_MOUSE_REPORT_ID;
    outReport[1] = static_cast<uint8_t>(sample->buttons & 0x1fU);
    writeLe16(outReport + 2U, static_cast<uint16_t>(sample->dx));
    writeLe16(outReport + 4U, static_cast<uint16_t>(sample->dy));
    outReport[6] = static_cast<uint8_t>(sample->wheel);
}

extern "C" int tb376fc_usb_otg_hid_translate_boot_mouse(
    const uint8_t *inBoot,
    size_t inLen,
    uint8_t outReport[TB376FC_OTG_HID_MOUSE_REPORT_BYTES]) {
    if (!inBoot || !outReport || inLen < 3U) {
        return TB376FC_OTG_ERR_ARG;
    }
    Tb376fcOtgMouseSample sample;
    const int rc = tb376fc_usb_otg_hid_decode_mouse_packet(nullptr, inBoot, inLen, &sample);
    if (rc != TB376FC_OTG_OK) {
        return rc;
    }
    tb376fc_usb_otg_hid_encode_mouse_report(&sample, outReport);
    return TB376FC_OTG_OK;
}

extern "C" uint32_t tb376fc_usb_otg_hid_coalesce_mouse_samples(
    Tb376fcOtgUsbDevice *dev,
    bool secondary,
    const Tb376fcOtgMouseSample *inSamples,
    uint32_t inCount,
    Tb376fcOtgMouseSample *outSamples,
    uint32_t maxOut) {
    if (!dev || !inSamples || !outSamples || inCount == 0U || maxOut == 0U) {
        return 0U;
    }
    bool *validPtr      = secondary ? &dev->hid2LastRawValid : &dev->hidLastRawValid;
    uint8_t *lastBtnPtr = secondary ? &dev->hid2LastRaw[0]   : &dev->hidLastRaw[0];

    bool hasAcc      = false;
    uint8_t accBtn   = 0U;
    int32_t accDx    = 0;
    int32_t accDy    = 0;
    int32_t accWheel = 0;
    uint32_t outCnt  = 0U;

    for (uint32_t i = 0U; i < inCount; ++i) {
        const uint8_t btn = static_cast<uint8_t>(inSamples[i].buttons & 0x1fU);
        const int32_t dx  = static_cast<int32_t>(inSamples[i].dx);
        const int32_t dy  = static_cast<int32_t>(inSamples[i].dy);
        const int32_t wh  = static_cast<int32_t>(inSamples[i].wheel);
        const bool btnChanged = (*validPtr) ? (btn != *lastBtnPtr) : (btn != 0U);

        if (btnChanged) {
            // Flush accumulated pre-click motion FIRST so clicks land at the exact cursor position
            if (hasAcc && (accDx != 0 || accDy != 0 || accWheel != 0) && outCnt < maxOut) {
                outSamples[outCnt].buttons = accBtn;
                outSamples[outCnt].dx      = clampHidMouseS16(accDx);
                outSamples[outCnt].dy      = clampHidMouseS16(accDy);
                outSamples[outCnt].wheel   = clampHidMouseS8(accWheel);
                outCnt += 1U;
            }
            hasAcc = false;
            accDx = 0;
            accDy = 0;
            accWheel = 0;

            if (outCnt < maxOut) {
                outSamples[outCnt].buttons = btn;
                outSamples[outCnt].dx      = clampHidMouseS16(dx);
                outSamples[outCnt].dy      = clampHidMouseS16(dy);
                outSamples[outCnt].wheel   = clampHidMouseS8(wh);
                outCnt += 1U;
            }
            *lastBtnPtr = btn;
            *validPtr   = true;
        } else {
            if (!*validPtr) {
                *lastBtnPtr = 0U;
                *validPtr   = true;
                if (dx == 0 && dy == 0 && wh == 0) {
                    if (!hasAcc && outCnt < maxOut) {
                        outSamples[outCnt].buttons = 0U;
                        outSamples[outCnt].dx      = 0;
                        outSamples[outCnt].dy      = 0;
                        outSamples[outCnt].wheel   = 0;
                        outCnt += 1U;
                    }
                    continue;
                }
            }
            if (dx == 0 && dy == 0 && wh == 0) {
                continue;
            }
            if (!hasAcc) {
                hasAcc   = true;
                accBtn   = btn;
                accDx    = dx;
                accDy    = dy;
                accWheel = wh;
            } else {
                accDx    = satAddHidS32(accDx, dx);
                accDy    = satAddHidS32(accDy, dy);
                accWheel = satAddHidS32(accWheel, wh);
            }
        }
    }

    if (hasAcc && (accDx != 0 || accDy != 0 || accWheel != 0) && outCnt < maxOut) {
        outSamples[outCnt].buttons = accBtn;
        outSamples[outCnt].dx      = clampHidMouseS16(accDx);
        outSamples[outCnt].dy      = clampHidMouseS16(accDy);
        outSamples[outCnt].wheel   = clampHidMouseS8(accWheel);
        outCnt += 1U;
    }
    return outCnt;
}

extern "C" int tb376fc_usb_otg_xhci_poll_hid_mouse_burst(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    bool secondary,
    Tb376fcOtgMouseSample *outSamples,
    uint32_t maxSamples,
    uint32_t *outCount) {
    if (outCount) {
        *outCount = 0U;
    }
    if (!ctrl || !ops || !ctrl->hostActive || !outSamples || !outCount || maxSamples == 0U ||
        devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid) {
        return TB376FC_OTG_ERR_ARG;
    }
    Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    const uint8_t epAddr  = secondary ? dev->hid2IntInEp  : dev->hidIntInEp;
    const uint16_t epMps  = secondary ? dev->hid2IntInMps : dev->hidIntInMps;
    uint8_t *errCntPtr    = secondary ? &dev->hid2ErrCount : &dev->hidErrCount;
    bool *offlinePtr      = secondary ? &dev->hid2Offline  : &dev->hidOffline;
    const Tb376fcOtgHidMouseLayout *layoutOpt = secondary ? &dev->hid2MouseLayout : &dev->hidMouseLayout;

    if (epAddr == 0U) {
        return TB376FC_OTG_ERR_STATE;
    }
    if (*offlinePtr) {
        return TB376FC_OTG_ERR_NO_DEVICE;
    }

    const uint32_t reqLen   = hidReqLenForMps(epMps);
    const uint8_t dci       = epAddrToDci(epAddr);
    const uint32_t ringKind = secondary ? 3U : 1U;
    const uint32_t slotBase = kDmaOffHidMouseBurstBase + (devIndex * kDmaHidMouseBurstStride);

    if (!dev->hidMouseBurstActive) {
        dev->hidMouseBurstActive = true;
        dev->hidMouseArmedCount  = 0U;
        dev->hidMouseArmIdx      = 0U;
        dev->hidMouseReapIdx     = 0U;
        dev->hidMouseReadyHead   = 0U;
        dev->hidMouseReadyCount  = 0U;
        const int armRc = armHidMouseBurstTrbs(ctrl, ops, devIndex, secondary, reqLen, dci);
        return (armRc == TB376FC_OTG_OK) ? TB376FC_OTG_ERR_NOT_READY : armRc;
    }

    Tb376fcOtgMouseSample rawSamples[TB376FC_OTG_HID_MOUSE_BURST_MAX];
    otgZeroMem(rawSamples, sizeof(rawSamples));
    uint32_t rawCount = 0U;

    for (uint32_t iter = 0U; iter < TB376FC_OTG_HID_MOUSE_BURST_MAX; ++iter) {
        uint8_t bufSlot    = 0U;
        uint8_t cc         = 0U;
        uint32_t actualLen = 0U;
        bool haveEvt       = false;

        if (dev->hidMouseReadyCount > 0U) {
            const uint8_t head = dev->hidMouseReadyHead;
            bufSlot            = dev->hidMouseReadyBufSlot[head];
            cc                 = dev->hidMouseReadyCc[head];
            actualLen          = dev->hidMouseReadyLen[head];
            dev->hidMouseReadyHead  = static_cast<uint8_t>((head + 1U) & 3U);
            dev->hidMouseReadyCount -= 1U;
            haveEvt            = true;
        } else if (dev->hidMouseArmedCount > 0U) {
            Tb376fcXhciTrb evt;
            otgZeroMem(&evt, sizeof(evt));
            if (pollEventRingMatch(ctrl, ops, TB376FC_XHCI_TRB_EVT_TRANSFER,
                                   dev->slotId, dci, 1U, &evt, false) == TB376FC_OTG_OK) {
                bufSlot = dev->hidMouseReapIdx;
                dev->hidMouseReapIdx = static_cast<uint8_t>((bufSlot + 1U) & 3U);
                dev->hidMouseArmedCount -= 1U;
                cc = static_cast<uint8_t>((evt.status >> 24U) & 0xffU);
                const uint32_t residual = evt.status & UINT32_C(0x00ffffff);
                actualLen = (residual <= reqLen) ? (reqLen - residual) : 0U;
                haveEvt = true;
            }
        }
        if (!haveEvt) {
            break;
        }

        if (cc == TB376FC_XHCI_CC_SUCCESS || cc == TB376FC_XHCI_CC_SHORT_PACKET) {
            const uint32_t dmaOff  = slotBase + (static_cast<uint32_t>(bufSlot & 3U) * kDmaHidBufStride);
            const uint64_t bufPhys = ctrl->dma.physBase + dmaOff;
            uint8_t *bufVirt       = ctrl->dma.virtBase + dmaOff;
            doCacheFlush(ops, bufVirt, bufPhys, reqLen);
            *errCntPtr = 0U;
            ctrl->transfersCompleted += 1U;
            Tb376fcOtgMouseSample s;
            if (tb376fc_usb_otg_hid_decode_mouse_packet(layoutOpt, bufVirt, actualLen, &s) == TB376FC_OTG_OK &&
                rawCount < TB376FC_OTG_HID_MOUSE_BURST_MAX) {
                rawSamples[rawCount++] = s;
            }
        } else if (isXhciHaltingXferCc(cc)) {
            if (*errCntPtr < 255U) {
                *errCntPtr += 1U;
            }
            if (*errCntPtr <= 4U) {
                tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                                     0x0b03U, dev->slotId, static_cast<uint32_t>(epAddr), cc);
            }
            dev->hidMouseArmedCount = 0U;
            dev->hidMouseArmIdx     = 0U;
            dev->hidMouseReapIdx    = 0U;
            dev->hidMouseReadyHead  = 0U;
            dev->hidMouseReadyCount = 0U;
            (void)xhciResetAndAdvanceEndpoint(ctrl, ops, devIndex, epAddr, ringKind);
            if (cc == TB376FC_XHCI_CC_STALL) {
                const uint8_t clrHalt[8] = {0x02U, 0x01U, 0x00U, 0x00U, epAddr, 0x00U, 0x00U, 0x00U};
                (void)tb376fc_usb_otg_xhci_control_xfer(ctrl, ops, devIndex, clrHalt, nullptr, 0U, false, nullptr);
            }
            if (*errCntPtr >= 8U) {
                *offlinePtr = true;
            }
            break;
        }
    }

    if (!*offlinePtr) {
        (void)armHidMouseBurstTrbs(ctrl, ops, devIndex, secondary, reqLen, dci);
    }
    if (rawCount == 0U) {
        return *offlinePtr ? TB376FC_OTG_ERR_NO_DEVICE : TB376FC_OTG_ERR_NOT_READY;
    }
    const uint32_t outCnt = tb376fc_usb_otg_hid_coalesce_mouse_samples(
        dev, secondary, rawSamples, rawCount, outSamples, maxSamples);
    if (outCnt == 0U) {
        return TB376FC_OTG_ERR_NOT_READY;
    }
    *outCount = outCnt;
    return TB376FC_OTG_OK;
}

extern "C" bool tb376fc_usb_otg_hid_should_emit_kbd(
    Tb376fcOtgUsbDevice *dev,
    bool secondary,
    const uint8_t *rawReport,
    size_t rawLen) {
    if (!dev || !rawReport || rawLen < 8U) {
        return false;
    }
    // USB HID 1.11 §B.1: Reject phantom 6KRO ErrorRollOver ([mod, rsv, 0x01 x 6]) so held keys never glitch
    bool allRollOver = true;
    for (size_t i = 2U; i < 8U; ++i) {
        if (rawReport[i] != 0x01U) {
            allRollOver = false;
            break;
        }
    }
    if (allRollOver) {
        return false;
    }
    bool *validPtr  = secondary ? &dev->hid2LastRawValid : &dev->hidLastRawValid;
    uint8_t *last   = secondary ? dev->hid2LastRaw       : dev->hidLastRaw;
    if (*validPtr) {
        bool same = true;
        for (size_t i = 0U; i < 8U; ++i) {
            if (last[i] != rawReport[i]) {
                same = false;
                break;
            }
        }
        if (same) {
            return false;
        }
    }
    otgCopyMem(last, rawReport, 8U);
    *validPtr = true;
    return true;
}

extern "C" bool tb376fc_usb_otg_hid_should_emit_mouse(
    Tb376fcOtgUsbDevice *dev,
    bool secondary,
    const uint8_t *rawReport,
    size_t rawLen) {
    if (!dev || !rawReport || rawLen < 3U) {
        return false;
    }
    const uint8_t btn   = static_cast<uint8_t>(rawReport[0] & 0x1fU);
    const uint8_t dx    = rawReport[1];
    const uint8_t dy    = rawReport[2];
    const uint8_t wheel = (rawLen >= 4U) ? rawReport[3] : 0U;
    bool *validPtr      = secondary ? &dev->hid2LastRawValid : &dev->hidLastRawValid;
    uint8_t *last       = secondary ? dev->hid2LastRaw       : dev->hidLastRaw;
    // Always emit relative motion or button changes; suppress pure idle zero duplicates from mice ignoring SET_IDLE(0)
    if (*validPtr && btn == last[0] && dx == 0U && dy == 0U && wheel == 0U) {
        return false;
    }
    last[0] = btn;
    last[1] = dx;
    last[2] = dy;
    last[3] = wheel;
    *validPtr = true;
    return true;
}

extern "C" void tb376fc_usb_otg_hid_build_release_report(
    uint32_t hidRole,
    uint8_t *outReport,
    uint32_t *outLen) {
    if (!outReport || !outLen) {
        return;
    }
    if (hidRole == 1U) {
        otgZeroMem(outReport, TB376FC_OTG_HID_KBD_REPORT_BYTES);
        outReport[0] = TB376FC_OTG_HID_KBD_REPORT_ID;
        *outLen = TB376FC_OTG_HID_KBD_REPORT_BYTES;
    } else if (hidRole == 2U) {
        otgZeroMem(outReport, TB376FC_OTG_HID_MOUSE_REPORT_BYTES);
        outReport[0] = TB376FC_OTG_HID_MOUSE_REPORT_ID;
        *outLen = TB376FC_OTG_HID_MOUSE_REPORT_BYTES;
    } else {
        *outLen = 0U;
    }
}

extern "C" int tb376fc_usb_otg_xhci_msc_probe_bot(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    Tb376fcOtgMscInfo *outInfo) {
    if (!ctrl || !ops || !ctrl->hostActive || !outInfo ||
        devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid) {
        return TB376FC_OTG_ERR_ARG;
    }
    const Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    if (dev->kind != TB376FC_OTG_DEV_KIND_MSC_BOT || dev->mscBulkInEp == 0U || dev->mscBulkOutEp == 0U) {
        return TB376FC_OTG_ERR_STATE;
    }
    otgZeroMem(outInfo, sizeof(*outInfo));

    uint8_t *cbw = ctrl->dma.virtBase + kDmaOffBotCbw;
    uint8_t *dat = ctrl->dma.virtBase + kDmaOffBotData;
    uint32_t actual = 0U;

    // 1. SCSI INQUIRY (0x12, 36 bytes IN)
    const uint32_t inqTag = ++ctrl->mscCbwTag;
    otgZeroMem(cbw, 31U);
    writeLe32(cbw + 0U, TB376FC_USB_MSC_CBW_SIG);
    writeLe32(cbw + 4U, inqTag);
    writeLe32(cbw + 8U, 36U);                  // dCBWDataTransferLength
    cbw[12] = 0x80U;                           // bmCBWFlags = IN
    cbw[13] = 0U;                              // LUN 0
    cbw[14] = 6U;                              // CDB len
    cbw[15] = 0x12U;                           // INQUIRY
    cbw[19] = 36U;                             // Allocation length

    int rc = xhciNormalTransfer(ctrl, ops, devIndex, dev->mscBulkOutEp, 2U, kDmaOffBotCbw, 31U, &actual);
    if (rc != TB376FC_OTG_OK || actual != 31U) {
        return TB376FC_OTG_ERR_XHCI_XFER;
    }
    otgZeroMem(dat, 36U);
    rc = xhciNormalTransfer(ctrl, ops, devIndex, dev->mscBulkInEp, 1U, kDmaOffBotData, 36U, &actual);
    if (rc != TB376FC_OTG_OK || actual < 36U) {
        if (rc != TB376FC_OTG_OK && ctrl->lastEvtCc == TB376FC_XHCI_CC_STALL) {
            uint8_t st = 0U;
            uint32_t res = 0U;
            bool sigOk = false;
            const int cswRc = xhciMscBotReadCsw(ctrl, ops, devIndex, inqTag, &st, &res, &sigOk);
            if (cswRc != TB376FC_OTG_ERR_TIMEOUT && (!sigOk || st >= 2U)) {
                xhciMscBotResetRecovery(ctrl, ops, devIndex);
            }
        }
        return TB376FC_OTG_ERR_XHCI_XFER;
    }
    uint8_t inqSts = 0xffU;
    uint32_t inqRes = 0U;
    bool inqSigOk = false;
    rc = xhciMscBotReadCsw(ctrl, ops, devIndex, inqTag, &inqSts, &inqRes, &inqSigOk);
    if (rc != TB376FC_OTG_OK || !inqSigOk || inqSts != 0U) {
        if (rc != TB376FC_OTG_ERR_TIMEOUT && (!inqSigOk || inqSts >= 2U)) {
            xhciMscBotResetRecovery(ctrl, ops, devIndex);
        }
        return (rc == TB376FC_OTG_ERR_TIMEOUT) ? rc : TB376FC_OTG_ERR_PROTO;
    }
    outInfo->peripheralType = static_cast<uint8_t>(dat[0] & 0x1fU);
    outInfo->removable      = (dat[1] & 0x80U) != 0U;
    otgCopyMem(outInfo->vendor, dat + 8U, 8U);
    outInfo->vendor[8] = '\0';
    otgCopyMem(outInfo->product, dat + 16U, 16U);
    outInfo->product[16] = '\0';
    otgCopyMem(outInfo->revision, dat + 32U, 4U);
    outInfo->revision[4] = '\0';

    // 2. Bug 1C: Bounded 5x SCSI TEST_UNIT_READY (0x00) + REQUEST_SENSE (0x03) Unit-Attention loop
    //    (100 ms spacing) before READ_CAPACITY(10) so flash drives & dock SD readers clear power-on
    //    UNIT ATTENTION / spin-up cleanly!
    for (uint32_t tur = 0U; tur < 5U; ++tur) {
        const uint32_t turTag = ++ctrl->mscCbwTag;
        otgZeroMem(cbw, 31U);
        writeLe32(cbw + 0U, TB376FC_USB_MSC_CBW_SIG);
        writeLe32(cbw + 4U, turTag);
        writeLe32(cbw + 8U, 0U);
        cbw[12] = 0x00U;
        cbw[13] = 0U;
        cbw[14] = 6U;
        cbw[15] = 0x00U; // TEST_UNIT_READY

        rc = xhciNormalTransfer(ctrl, ops, devIndex, dev->mscBulkOutEp, 2U, kDmaOffBotCbw, 31U, &actual);
        if (rc != TB376FC_OTG_OK || actual != 31U) {
            break;
        }
        uint8_t turSts = 0xffU;
        uint32_t turRes = 0U;
        bool turSigOk = false;
        const int cswRc = xhciMscBotReadCsw(ctrl, ops, devIndex, turTag, &turSts, &turRes, &turSigOk);
        if (cswRc != TB376FC_OTG_OK || !turSigOk) {
            if (cswRc != TB376FC_OTG_ERR_TIMEOUT) {
                xhciMscBotResetRecovery(ctrl, ops, devIndex);
            }
            break;
        }
        if (turSts == 0U) {
            break; // Unit Ready!
        }
        if (turSts >= 2U) {
            xhciMscBotResetRecovery(ctrl, ops, devIndex);
        } else {
            xhciMscRequestSense(ctrl, ops, devIndex);
        }
        if (tur + 1U < 5U) {
            doUdelay(ops, 100000U);
        }
    }

    // 3. SCSI READ_CAPACITY(10) (0x25, 8 bytes IN) with bounded Unit-Attention & Bulk STALL recovery
    for (uint32_t capTry = 0U; capTry < 3U; ++capTry) {
        const uint32_t capTag = ++ctrl->mscCbwTag;
        otgZeroMem(cbw, 31U);
        writeLe32(cbw + 0U, TB376FC_USB_MSC_CBW_SIG);
        writeLe32(cbw + 4U, capTag);
        writeLe32(cbw + 8U, 8U);
        cbw[12] = 0x80U;
        cbw[13] = 0U;
        cbw[14] = 10U;
        cbw[15] = 0x25U; // READ_CAPACITY(10)

        rc = xhciNormalTransfer(ctrl, ops, devIndex, dev->mscBulkOutEp, 2U, kDmaOffBotCbw, 31U, &actual);
        if (rc != TB376FC_OTG_OK || actual != 31U) {
            return TB376FC_OTG_ERR_XHCI_XFER;
        }
        otgZeroMem(dat, 8U);
        uint32_t dataActual = 0U;
        const int dataRc = xhciNormalTransfer(ctrl, ops, devIndex, dev->mscBulkInEp, 1U, kDmaOffBotData, 8U, &dataActual);
        const bool dataStalled = (dataRc != TB376FC_OTG_OK && ctrl->lastEvtCc == TB376FC_XHCI_CC_STALL);
        if (dataRc != TB376FC_OTG_OK && !dataStalled) {
            return TB376FC_OTG_ERR_XHCI_XFER;
        }

        uint8_t capSts = 0xffU;
        uint32_t capRes = 0U;
        bool capSigOk = false;
        const int cswRc = xhciMscBotReadCsw(ctrl, ops, devIndex, capTag, &capSts, &capRes, &capSigOk);
        if (cswRc != TB376FC_OTG_OK || !capSigOk) {
            if (cswRc != TB376FC_OTG_ERR_TIMEOUT) {
                xhciMscBotResetRecovery(ctrl, ops, devIndex);
            }
            return (cswRc == TB376FC_OTG_ERR_XHCI_XFER || cswRc == TB376FC_OTG_ERR_TIMEOUT)
                ? cswRc
                : TB376FC_OTG_ERR_PROTO;
        }
        outInfo->cswResidue = capRes;
        outInfo->cswStatus  = capSts;
        if (capSts == 0U && !dataStalled && dataActual >= 8U) {
            const uint32_t lastLba = readBe32(dat + 0U);
            const uint32_t blkSz   = readBe32(dat + 4U);
            if (!tb376fc_usb_otg_msc_block_size_supported(blkSz)) {
                return TB376FC_OTG_ERR_PROTO;
            }
            outInfo->lastLba   = lastLba;
            outInfo->blockSize = blkSz;
            tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_MSC_ATTACH,
                                 dev->slotId, outInfo->blockSize, outInfo->lastLba + 1U,
                                 ctrl->readOnlyMsc ? 1U : 0U);
            return TB376FC_OTG_OK;
        }
        if (capSts >= 2U) {
            xhciMscBotResetRecovery(ctrl, ops, devIndex);
        } else if (capTry + 1U < 3U) {
            xhciMscRequestSense(ctrl, ops, devIndex);
        }
        if (capTry + 1U < 3U) {
            doUdelay(ops, 100000U);
        }
    }
    return TB376FC_OTG_ERR_PROTO;
}

extern "C" int tb376fc_usb_otg_xhci_msc_read10(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint32_t lba,
    uint16_t blockCount,
    uint32_t blockSize,
    void *outBuf,
    size_t bufCap) {
    if (!ctrl || !ops || !ctrl->hostActive || !outBuf || blockCount == 0U ||
        !tb376fc_usb_otg_msc_block_size_supported(blockSize) ||
        devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid) {
        return TB376FC_OTG_ERR_ARG;
    }
    const Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    if (dev->kind != TB376FC_OTG_DEV_KIND_MSC_BOT || dev->mscBulkInEp == 0U || dev->mscBulkOutEp == 0U) {
        return TB376FC_OTG_ERR_STATE;
    }
    const uint64_t totalBytes64 = static_cast<uint64_t>(blockCount) * static_cast<uint64_t>(blockSize);
    if (totalBytes64 > bufCap || static_cast<uint64_t>(lba) + static_cast<uint64_t>(blockCount) > UINT64_C(0x100000000)) {
        return TB376FC_OTG_ERR_BUF_TOO_SMALL;
    }

    const uint16_t maxBlocksPerChunk = static_cast<uint16_t>(TB376FC_USB_MSC_BOT_MAX_CHUNK / blockSize);
    uint8_t *dst = static_cast<uint8_t *>(outBuf);
    uint32_t curLba = lba;
    uint16_t rem = blockCount;
    uint8_t *dat = ctrl->dma.virtBase + kDmaOffBotData;

    while (rem > 0U) {
        const uint16_t take = (rem > maxBlocksPerChunk) ? maxBlocksPerChunk : rem;
        const uint32_t chunkBytes = static_cast<uint32_t>(take) * blockSize;
        otgZeroMem(dat, chunkBytes);
        const int rc = xhciMscBotExec10(ctrl, ops, devIndex, 0x28U, curLba, take, chunkBytes, true);
        if (rc != TB376FC_OTG_OK) {
            tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_MSC_IO,
                                 0U, curLba, take, static_cast<uint32_t>(rc));
            return rc;
        }
        otgCopyMem(dst, dat, chunkBytes);
        dst += chunkBytes;
        curLba += take;
        rem = static_cast<uint16_t>(rem - take);
    }
    return TB376FC_OTG_OK;
}

extern "C" int tb376fc_usb_otg_xhci_msc_write10(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex,
    uint32_t lba,
    uint16_t blockCount,
    uint32_t blockSize,
    const void *inBuf,
    size_t bufLen) {
    if (!ctrl || !ops || !ctrl->hostActive || !inBuf || blockCount == 0U ||
        !tb376fc_usb_otg_msc_block_size_supported(blockSize) ||
        devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid) {
        return TB376FC_OTG_ERR_ARG;
    }
    // Hard RO safety gate (tb376fc-otg-ro=1 or RO default): 0 USB bulk writes!
    if (ctrl->readOnlyMsc) {
        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_MSC_IO,
                             1U, lba, blockCount, static_cast<uint32_t>(TB376FC_OTG_ERR_READONLY));
        return TB376FC_OTG_ERR_READONLY;
    }
    const Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    if (dev->kind != TB376FC_OTG_DEV_KIND_MSC_BOT || dev->mscBulkInEp == 0U || dev->mscBulkOutEp == 0U) {
        return TB376FC_OTG_ERR_STATE;
    }
    const uint64_t totalBytes64 = static_cast<uint64_t>(blockCount) * static_cast<uint64_t>(blockSize);
    if (totalBytes64 > bufLen || static_cast<uint64_t>(lba) + static_cast<uint64_t>(blockCount) > UINT64_C(0x100000000)) {
        return TB376FC_OTG_ERR_BUF_TOO_SMALL;
    }

    const uint16_t maxBlocksPerChunk = static_cast<uint16_t>(TB376FC_USB_MSC_BOT_MAX_CHUNK / blockSize);
    const uint8_t *src = static_cast<const uint8_t *>(inBuf);
    uint32_t curLba = lba;
    uint16_t rem = blockCount;
    uint8_t *dat = ctrl->dma.virtBase + kDmaOffBotData;

    while (rem > 0U) {
        const uint16_t take = (rem > maxBlocksPerChunk) ? maxBlocksPerChunk : rem;
        const uint32_t chunkBytes = static_cast<uint32_t>(take) * blockSize;
        otgCopyMem(dat, src, chunkBytes);
        const int rc = xhciMscBotExec10(ctrl, ops, devIndex, 0x2AU, curLba, take, chunkBytes, false);
        if (rc != TB376FC_OTG_OK) {
            tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_MSC_IO,
                                 1U, curLba, take, static_cast<uint32_t>(rc));
            return rc;
        }
        src += chunkBytes;
        curLba += take;
        rem = static_cast<uint16_t>(rem - take);
    }
    return TB376FC_OTG_OK;
}

extern "C" int tb376fc_usb_otg_xhci_msc_sync10(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops,
    uint32_t devIndex) {
    if (!ctrl || !ops || !ctrl->hostActive ||
        devIndex >= TB376FC_XHCI_MAX_SLOTS || !ctrl->devices[devIndex].valid) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (ctrl->readOnlyMsc) {
        return TB376FC_OTG_OK;
    }
    const Tb376fcOtgUsbDevice *dev = &ctrl->devices[devIndex];
    if (dev->kind != TB376FC_OTG_DEV_KIND_MSC_BOT || dev->mscBulkInEp == 0U || dev->mscBulkOutEp == 0U) {
        return TB376FC_OTG_ERR_STATE;
    }
    return xhciMscBotExec10(ctrl, ops, devIndex, 0x35U, 0U, 0U, 0U, false);
}

extern "C" int tb376fc_usb_otg_msc_chunked_rw(
    const Tb376fcOtgMscChunkedOps *ops,
    uint32_t devIndex,
    bool isWrite,
    uint64_t startBlock,
    uint64_t nblks,
    uint32_t blockSize,
    uint8_t *bounceBuf,
    size_t bounceCap,
    Tb376fcOtgMscChunkedResult *outRes) {
    if (!outRes) {
        return TB376FC_OTG_ERR_ARG;
    }
    otgZeroMem(outRes, sizeof(*outRes));
    if (!ops || !ops->lock || !ops->unlock || !ops->validateLocked || !bounceBuf ||
        (isWrite && !ops->readFromClient) || (!isWrite && !ops->writeToClient) ||
        nblks == 0ULL || startBlock > UINT32_MAX || blockSize == 0U ||
        nblks > UINT64_MAX / blockSize ||
        (nblks - 1ULL) > (static_cast<uint64_t>(UINT32_MAX) - startBlock)) {
        outRes->status = TB376FC_OTG_ERR_ARG;
        return TB376FC_OTG_ERR_ARG;
    }
    if (!tb376fc_usb_otg_msc_block_size_supported(blockSize)) {
        outRes->status = TB376FC_OTG_ERR_STATE;
        return TB376FC_OTG_ERR_STATE;
    }
    const size_t effectiveBounce =
        (bounceCap < TB376FC_USB_MSC_BOT_MAX_CHUNK) ? bounceCap : TB376FC_USB_MSC_BOT_MAX_CHUNK;
    const uint32_t maxChunkBlks = static_cast<uint32_t>(effectiveBounce / blockSize);
    if (maxChunkBlks == 0U) {
        outRes->status = TB376FC_OTG_ERR_BUF_TOO_SMALL;
        return TB376FC_OTG_ERR_BUF_TOO_SMALL;
    }

    uint64_t curLba = startBlock;
    uint64_t remBlks = nblks;
    uint64_t doneBytes = 0ULL;
    outRes->status = TB376FC_OTG_OK;

    while (remBlks > 0ULL) {
        const uint16_t takeBlks =
            static_cast<uint16_t>((remBlks > maxChunkBlks) ? maxChunkBlks : remBlks);
        const size_t chunkBytes = static_cast<size_t>(takeBlks) * blockSize;

        if (isWrite) {
            if (ops->readFromClient(ops->ctx, doneBytes, bounceBuf, chunkBytes) != chunkBytes) {
                outRes->status = TB376FC_OTG_ERR_ARG;
                break;
            }
        }

        ops->lock(ops->ctx);
        outRes->lockAcquires += 1U;
        Tb376fcOtgController *ctrl = nullptr;
        Tb376fcOtgMmioOps mmioOps;
        otgZeroMem(&mmioOps, sizeof(mmioOps));
        uint32_t activeHidCount = 0U;
        if (!ops->validateLocked(ops->ctx, &ctrl, &mmioOps, &activeHidCount) || !ctrl) {
            ops->unlock(ops->ctx);
            outRes->status = TB376FC_OTG_ERR_NOT_READY;
            if (outRes->chunksExecuted == 0U) {
                outRes->precheckFailed = true;
            }
            break;
        }

        outRes->chunksExecuted += 1U;
        int rc = TB376FC_OTG_OK;
        if (isWrite) {
            rc = tb376fc_usb_otg_xhci_msc_write10(
                ctrl, &mmioOps, devIndex, static_cast<uint32_t>(curLba),
                takeBlks, blockSize, bounceBuf, chunkBytes);
        } else {
            rc = tb376fc_usb_otg_xhci_msc_read10(
                ctrl, &mmioOps, devIndex, static_cast<uint32_t>(curLba),
                takeBlks, blockSize, bounceBuf, chunkBytes);
        }
        ops->unlock(ops->ctx);

        if (rc != TB376FC_OTG_OK) {
            outRes->status = rc;
            break;
        }
        if (!isWrite) {
            if (ops->writeToClient(ops->ctx, doneBytes, bounceBuf, chunkBytes) != chunkBytes) {
                outRes->status = TB376FC_OTG_ERR_ARG;
                break;
            }
        }

        curLba += takeBlks;
        remBlks -= takeBlks;
        doneBytes += chunkBytes;
        outRes->doneBytes = doneBytes;

        if (remBlks > 0ULL && activeHidCount > 0U && ops->yieldForHid) {
            outRes->hidYields += 1U;
            ops->yieldForHid(ops->ctx);
        }
    }

    return outRes->status;
}

extern "C" int tb376fc_usb_otg_exit_host_mode(
    Tb376fcOtgController *ctrl,
    const Tb376fcOtgMmioOps *ops) {
    if (!ctrl || !ops || !ops->read32 || !ops->write32) {
        return TB376FC_OTG_ERR_ARG;
    }
    if (!ctrl->hostActive) {
        // Already inactive/Device-safe: ZERO writes!
        ctrl->deviceModeLocked   = true;
        ctrl->hostSwapAuthorized = false;
        __atomic_store_n(&tb376fc_usb_otg_host_active, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_usb_otg_device_locked, 1U, __ATOMIC_RELEASE);
        return TB376FC_OTG_OK;
    }

    // 1. Disable all enumerated xHCI slots cleanly
    for (uint32_t i = 0U; i < TB376FC_XHCI_MAX_SLOTS; ++i) {
        if (ctrl->devices[i].valid && ctrl->devices[i].slotId > 0U) {
            const uint32_t cmdCtrl = (TB376FC_XHCI_TRB_DISABLE_SLOT << 10U) |
                                     (static_cast<uint32_t>(ctrl->devices[i].slotId) << 24U);
            (void)submitXhciCommand(ctrl, ops, 0U, 0U, 0U, cmdCtrl, nullptr, true);
        }
        otgZeroMem(&ctrl->devices[i], sizeof(ctrl->devices[i]));
    }
    ctrl->enumDeviceCount = 0U;
    ctrl->rootPortChangePending = false;
    __atomic_store_n(&tb376fc_usb_otg_enum_devices, 0U, __ATOMIC_RELEASE);

    // 2. Halt xHCI controller (USBCMD.RS = 0) and clear interrupter/rings
    const uint32_t op = ctrl->capLength;
    const uint32_t rt = ctrl->rtsOff;
    if (op >= 0x20U && op <= 0x100U) {
        (void)guardedWriteDwc3Reg(ctrl, ops, op + TB376FC_XHCI_OP_USBCMD, 0U, true);
        doDsb(ops);
        const uint32_t loops = (ctrl->cmdTimeoutLoops > 0U) ? ctrl->cmdTimeoutLoops : kDefaultCmdTimeoutLoops;
        for (uint32_t i = 0U; i < loops; ++i) {
            uint32_t sts = 0U;
            if (readDwc3Reg(ops, op + TB376FC_XHCI_OP_USBSTS, &sts) == TB376FC_OTG_OK &&
                (sts & TB376FC_XHCI_STS_HCH) != 0U) {
                break;
            }
            doUdelay(ops, 1U);
        }
        (void)guardedWriteDwc3Reg(ctrl, ops, op + TB376FC_XHCI_OP_CONFIG, 0U, true);
        (void)guardedWriteDwc3Reg64(ctrl, ops, op + TB376FC_XHCI_OP_DCBAAP_LO, 0ULL, true);
        (void)guardedWriteDwc3Reg64(ctrl, ops, op + TB376FC_XHCI_OP_CRCR_LO, 0ULL, true);
    }
    if (rt >= 0x20U && rt + 0x80U <= TB376FC_OTG_DWC3_WINDOW_SIZE) {
        (void)guardedWriteDwc3Reg(ctrl, ops, rt + TB376FC_XHCI_RT_IMAN(0U), TB376FC_XHCI_IMAN_IP, true);
    }

    // 3. Restore DWC3 back to Device mode (PRTCAPDIR = 2) and restore PHY/GUCTL1 regs
    //    (NEVER assert CORESOFTRESET or PHYSOFTRST!)
    uint32_t restoreGctl = ctrl->savedRegsValid ? ctrl->savedGctl : 0U;
    restoreGctl &= ~(TB376FC_OTG_DWC3_GCTL_PRTCAP_MASK | TB376FC_OTG_DWC3_GCTL_CORESOFTRST);
    restoreGctl |= (TB376FC_OTG_DWC3_PRTCAP_DEVICE << TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT);
    (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GCTL, restoreGctl, true);
    if (ctrl->savedRegsValid) {
        (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUCTL1, ctrl->savedGuctl1, true);
        (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUSB2PHYCFG0,
                                  ctrl->savedGusb2PhyCfg0 & ~TB376FC_OTG_DWC3_GUSB2PHY_PHYSOFTRST, true);
        (void)guardedWriteDwc3Reg(ctrl, ops, TB376FC_OTG_DWC3_GUSB3PIPECTL0,
                                  ctrl->savedGusb3PipeCtl0 & ~TB376FC_OTG_DWC3_GUSB3PIPE_PHYSOFTRST, true);
    }
    revertStageBH1HostRegs(ctrl, ops, true);
    doDsb(ops);

    uint32_t gstsEnd = 0U;
    const uint32_t loops = (ctrl->cmdTimeoutLoops > 0U) ? ctrl->cmdTimeoutLoops : kDefaultCmdTimeoutLoops;
    for (uint32_t i = 0U; i < loops; ++i) {
        if (readDwc3Reg(ops, TB376FC_OTG_DWC3_GSTS, &gstsEnd) == TB376FC_OTG_OK &&
            (gstsEnd & TB376FC_OTG_DWC3_GSTS_CURMOD_MASK) == TB376FC_OTG_DWC3_CURMOD_DEVICE) {
            break;
        }
        doUdelay(ops, 1U);
    }

    // 4. Silicon-verified QSCRATCH VBUS restore (dwc3-msm.ko dwc3_otg_start_peripheral):
    //    If DWC3 was already VBUS-suspended (SUSPHY=1 & VBUS_VALID=0) before Host entry, preserve
    //    the suspended QSCRATCH state cleanly so Tb376fcDwc3Usb's VBUS FSM resumes on PC replug;
    //    otherwise pulse VBUS_VALID low for 20 ms then re-assert VBUS_VALID + SS LANE0_PWR_PRESENT!
    if (ctrl->qscratchEnabled) {
        uint32_t hsBase = ctrl->hasQscratchSaved ? ctrl->savedHsPhyCtrl : 0U;
        uint32_t ssBase = ctrl->hasQscratchSaved ? ctrl->savedSsPhyCtrl : 0U;
        if (!ctrl->hasQscratchSaved) {
            (void)readQscratchReg(ops, TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA, &hsBase);
            (void)readQscratchReg(ops, TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA, &ssBase);
        }
        const bool preHostVbusSuspended =
            ctrl->savedRegsValid &&
            ((ctrl->savedGusb2PhyCfg0 & TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY) != 0U) &&
            ctrl->hasQscratchSaved &&
            ((ctrl->savedHsPhyCtrl & TB376FC_OTG_QSCRATCH_HS_VBUS_VALID) == 0U);
        const uint32_t hsLow = (hsBase | TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD) & ~TB376FC_OTG_QSCRATCH_HS_VBUS_VALID;
        if (preHostVbusSuspended) {
            const uint32_t ssLow = ssBase & ~TB376FC_OTG_QSCRATCH_SS_LANE0_PWR;
            (void)guardedWriteQscratchReg(ctrl, ops, TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA, hsLow, true);
            (void)guardedWriteQscratchReg(ctrl, ops, TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA, ssLow, true);
            doDsb(ops);
        } else {
            const uint32_t hsHigh = hsBase | TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD | TB376FC_OTG_QSCRATCH_HS_VBUS_VALID;
            const uint32_t ssHigh = ssBase | TB376FC_OTG_QSCRATCH_SS_LANE0_PWR;
            (void)guardedWriteQscratchReg(ctrl, ops, TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA, hsLow, true);
            doDsb(ops);
            doUdelay(ops, 20000U);
            (void)guardedWriteQscratchReg(ctrl, ops, TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA, hsHigh, true);
            (void)guardedWriteQscratchReg(ctrl, ops, TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA, ssHigh, true);
            doDsb(ops);
        }
    }

    ctrl->savedRegsValid     = false;
    ctrl->hasQscratchSaved   = false;
    ctrl->hostActive         = false;
    ctrl->deviceModeLocked   = true;
    ctrl->hostSwapAuthorized = false;
    __atomic_store_n(&tb376fc_usb_otg_host_active, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_usb_otg_device_locked, 1U, __ATOMIC_RELEASE);
    tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_HOST_EXIT,
                         0U, static_cast<uint32_t>(ctrl->resolvedRole), restoreGctl, gstsEnd);
    return TB376FC_OTG_OK;
}

// ============================================================================
// 5. XNU IORegistry Services (IOService + IOBlockStorageDevice + IOHIDDevice)
// ============================================================================
#if !defined(TB376FC_OTG_HOST_TEST)

class Tb376fcUsbOtgService : public IOService {
    OSDeclareDefaultStructors(Tb376fcUsbOtgService)

public:
    virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void free(void) APPLE_KEXT_OVERRIDE;

    void publishOtgProperties(
        const Tb376fcOtgController *ctrl,
        const Tb376fcOtgUcsiState *ucsi,
        const Tb376fcOtgDwc3RoSnapshot *dwc3);
};

OSDefineMetaClassAndStructors(Tb376fcUsbOtgService, IOService)

#ifdef TB376FC_WITH_IOBLOCKSTORAGE_ABI
class Tb376fcUsbMscBlockDevice : public IOBlockStorageDevice {
    OSDeclareDefaultStructors(Tb376fcUsbMscBlockDevice)

    uint32_t devIndex_;
    uint8_t  slotId_;
    uint32_t blockSize_;
    uint64_t blockCount_;
    bool     readOnly_;
    bool     online_;
    IOLock  *ioLock_;
    uint8_t *ioBounce_;
    char     vendor_[16];
    char     product_[24];
    char     revision_[8];

public:
    bool initWithMsc(uint32_t devIndex, uint8_t slotId, const Tb376fcOtgMscInfo *info, bool readOnly);
    void markOffline(void);
    virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void free(void) APPLE_KEXT_OVERRIDE;

    virtual IOReturn doEjectMedia(void) APPLE_KEXT_OVERRIDE;
    virtual IOReturn doFormatMedia(UInt64 byteCapacity) APPLE_KEXT_OVERRIDE;
    virtual UInt32 doGetFormatCapacities(UInt64 *capacities, UInt32 capacitiesMaxCount) const APPLE_KEXT_OVERRIDE;
    virtual char *getVendorString(void) APPLE_KEXT_OVERRIDE;
    virtual char *getProductString(void) APPLE_KEXT_OVERRIDE;
    virtual char *getRevisionString(void) APPLE_KEXT_OVERRIDE;
    virtual char *getAdditionalDeviceInfoString(void) APPLE_KEXT_OVERRIDE;
    virtual IOReturn reportBlockSize(UInt64 *blockSize) APPLE_KEXT_OVERRIDE;
    virtual IOReturn reportEjectability(bool *isEjectable) APPLE_KEXT_OVERRIDE;
    virtual IOReturn reportMaxValidBlock(UInt64 *maxBlock) APPLE_KEXT_OVERRIDE;
    virtual IOReturn reportMediaState(bool *mediaPresent, bool *changedState) APPLE_KEXT_OVERRIDE;
    virtual IOReturn reportRemovability(bool *isRemovable) APPLE_KEXT_OVERRIDE;
    virtual IOReturn reportWriteProtection(bool *isWriteProtected) APPLE_KEXT_OVERRIDE;
    virtual IOReturn doSynchronizeCache(void) APPLE_KEXT_OVERRIDE;
    virtual IOReturn doSynchronize(UInt64 block, UInt64 nblks, IOOptionBits options) APPLE_KEXT_OVERRIDE;
    virtual IOReturn getWriteCacheState(bool *enabled) APPLE_KEXT_OVERRIDE;
    virtual IOReturn setWriteCacheState(bool enabled) APPLE_KEXT_OVERRIDE;
    virtual IOReturn doAsyncReadWrite(
        IOMemoryDescriptor *buffer,
        UInt64 block,
        UInt64 nblks,
        IOStorageAttributes *attributes,
        IOStorageCompletion *completion) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(Tb376fcUsbMscBlockDevice, IOBlockStorageDevice)
#endif

class Tb376fcUsbHidDevice : public TB376FC_OTGHID_BASE {
    OSDeclareDefaultStructors(Tb376fcUsbHidDevice)

    uint32_t devIndex_;
    uint8_t  slotId_;
    bool     isSecondary_;
    uint32_t hidRole_; // 1=Keyboard, 2=Mouse
    uint16_t vendorId_;
    uint16_t productId_;
    IOLock                   *reportLock_;
    IOBufferMemoryDescriptor *reportBuf_;
    size_t                    reportBufCap_;
    bool                      baseStarted_;
    uint32_t                  reportsLogged_;
    uint32_t                  reportBytesTotal_;

public:
    bool configureUsbHid(uint32_t devIndex, uint8_t slotId, uint32_t role, uint16_t vid, uint16_t pid);
    bool configureUsbHidEx(uint32_t devIndex, uint8_t slotId, uint32_t role, uint16_t vid, uint16_t pid, bool isSecondary);
    virtual bool init(OSDictionary *properties = nullptr) APPLE_KEXT_OVERRIDE;
    virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void free(void) APPLE_KEXT_OVERRIDE;

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    virtual OSString *newTransportString(void) const APPLE_KEXT_OVERRIDE;
    virtual OSString *newManufacturerString(void) const APPLE_KEXT_OVERRIDE;
    virtual OSString *newProductString(void) const APPLE_KEXT_OVERRIDE;
    virtual OSNumber *newVendorIDNumber(void) const APPLE_KEXT_OVERRIDE;
    virtual OSNumber *newProductIDNumber(void) const APPLE_KEXT_OVERRIDE;
    virtual OSNumber *newLocationIDNumber(void) const APPLE_KEXT_OVERRIDE;
    virtual OSNumber *newPrimaryUsagePageNumber(void) const APPLE_KEXT_OVERRIDE;
    virtual OSNumber *newPrimaryUsageNumber(void) const APPLE_KEXT_OVERRIDE;
    virtual IOReturn newReportDescriptor(IOMemoryDescriptor **descriptor) const APPLE_KEXT_OVERRIDE;
#endif

    IOReturn emitReportGated(const uint8_t *bytes, size_t len);
    void emitReleaseReport(void);
    uint32_t hidRole(void) const { return hidRole_; }
    uint32_t noteReportLogged(void) { return ++reportsLogged_; }
    uint32_t noteReportBytes(uint32_t len) { reportBytesTotal_ += len; return reportBytesTotal_; }
};

OSDefineMetaClassAndStructors(Tb376fcUsbHidDevice, TB376FC_OTGHID_BASE)

namespace {

[[maybe_unused]] void copyTrimmedAscii(char *dst, size_t dstCap, const char *src, const char *fallback) {
    if (!dst || dstCap == 0U) {
        return;
    }
    size_t len = 0U;
    if (src) {
        while (len + 1U < dstCap && src[len] != '\0') {
            const char c = src[len];
            dst[len] = (c >= 0x20 && c <= 0x7e) ? c : ' ';
            ++len;
        }
        while (len > 0U && dst[len - 1U] == ' ') {
            --len;
        }
    }
    if (len == 0U && fallback) {
        while (len + 1U < dstCap && fallback[len] != '\0') {
            dst[len] = fallback[len];
            ++len;
        }
    }
    dst[len] = '\0';
}

void addUsbHidEventDriverPersonality(OSArray *drivers, uint32_t usagePage, uint32_t usage) {
    OSDictionary *pair      = OSDictionary::withCapacity(2U);
    OSNumber     *up        = OSNumber::withNumber(static_cast<uint64_t>(usagePage), 32U);
    OSNumber     *u         = OSNumber::withNumber(static_cast<uint64_t>(usage), 32U);
    OSArray      *pairs     = OSArray::withCapacity(1U);
    OSDictionary *pers      = OSDictionary::withCapacity(8U);
    OSString     *bundle    = OSString::withCString("com.apple.iokit.IOHIDFamily");
    OSString     *cls       = OSString::withCString("IOHIDEventDriver");
    OSString     *prov      = OSString::withCString("IOHIDInterface");
    OSString     *transport = OSString::withCString("USB");
    OSNumber     *score     = OSNumber::withNumber(65000ULL, 32U);

    if (pair && up && u && pairs && pers && bundle && cls && prov && transport && score) {
        pair->setObject("DeviceUsagePage", up);
        pair->setObject("DeviceUsage", u);
        pairs->setObject(pair);
        pers->setObject("CFBundleIdentifier", bundle);
        pers->setObject("IOClass", cls);
        pers->setObject("IOProviderClass", prov);
        pers->setObject("Transport", transport);
        pers->setObject("IOProbeScore", score);
        pers->setObject("DeviceUsagePairs", pairs);
        drivers->setObject(pers);
    }

    OSSafeReleaseNULL(score);
    OSSafeReleaseNULL(transport);
    OSSafeReleaseNULL(prov);
    OSSafeReleaseNULL(cls);
    OSSafeReleaseNULL(bundle);
    OSSafeReleaseNULL(pers);
    OSSafeReleaseNULL(pairs);
    OSSafeReleaseNULL(u);
    OSSafeReleaseNULL(up);
    OSSafeReleaseNULL(pair);
}

void registerUsbHidDriverPersonalitiesOnce(void) {
    static uint32_t sUsbHidCatState = 0U;
    if (__atomic_load_n(&sUsbHidCatState, __ATOMIC_ACQUIRE) == 2U || !gIOCatalogue) {
        return;
    }
    uint32_t expected = 0U;
    if (!__atomic_compare_exchange_n(&sUsbHidCatState, &expected, 1U, false,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&sUsbHidCatState, __ATOMIC_ACQUIRE) == 1U) {
            IOSleep(1U);
        }
        return;
    }
    OSArray *drivers = OSArray::withCapacity(2U);
    bool ok = false;
    if (drivers) {
        addUsbHidEventDriverPersonality(drivers, 0x01U, 0x06U); // Generic Desktop: Keyboard
        addUsbHidEventDriverPersonality(drivers, 0x01U, 0x02U); // Generic Desktop: Mouse
        ok = gIOCatalogue->addDrivers(drivers, true);
        drivers->release();
    }
    __atomic_store_n(&sUsbHidCatState, ok ? 2U : 0U, __ATOMIC_RELEASE);
}

const char *roleToStr(Tb376fcOtgCcRole role) {
    switch (role) {
    case TB376FC_OTG_ROLE_SINK_UFP:   return "sink";
    case TB376FC_OTG_ROLE_SOURCE_DFP: return "source";
    case TB376FC_OTG_ROLE_AUDIO_ACC:  return "audio";
    case TB376FC_OTG_ROLE_DEBUG_ACC:  return "debug";
    default:                          return "none";
    }
}

const char *polarityToStr(Tb376fcOtgCcPolarity pol) {
    switch (pol) {
    case TB376FC_OTG_CC_CC1: return "CC1";
    case TB376FC_OTG_CC_CC2: return "CC2";
    default:                 return "none";
    }
}

const char *dwc3ModeToStr(const Tb376fcOtgDwc3RoSnapshot *dwc3, bool hostActive) {
    if (hostActive) {
        return "host";
    }
    if (!dwc3 || !dwc3->valid) {
        return "unknown";
    }
    if (dwc3->curMode == TB376FC_OTG_DWC3_CURMOD_DEVICE) {
        return "device";
    }
    if (dwc3->curMode == TB376FC_OTG_DWC3_CURMOD_HOST) {
        return "host";
    }
    return "otg";
}

struct XnuOtgMmioCtx {
    IODeviceMemory *spmiCoreMem;
    IOMemoryMap    *spmiCoreMap;
    uintptr_t       spmiCoreVa;
    IODeviceMemory *spmiObsMem;
    IOMemoryMap    *spmiObsMap;
    uintptr_t       spmiObsVa;
    IODeviceMemory *dwc3Mem;
    IOMemoryMap    *dwc3Map;
    uintptr_t       dwc3Va;
    IODeviceMemory *qscratchMem;
    IOMemoryMap    *qscratchMap;
    uintptr_t       qscratchVa;
    // Single 4 KiB SPMI v7 channel page strictly for verified PM7550BA eUSB2 Repeater (PPID 0x07fd)
    IODeviceMemory *repChnlMem;
    IOMemoryMap    *repChnlMap;
    uintptr_t       repChnlVa;
    int32_t         repChnlApid;
    bool            spmiMapped;
    bool            dwc3Mapped;
    bool            dwc3Writable;
    bool            qscratchMapped;
    bool            repChnlMapped;
};

struct XnuOtgRuntime {
    XnuOtgMmioCtx            mmio;
    Tb376fcOtgSpmiLayout     spmiLayout;
    Tb376fcOtgSpmiSnapshot   lastSpmi;
    Tb376fcOtgUcsiState      ucsi;
    Tb376fcOtgDwc3RoSnapshot lastDwc3;
    Tb376fcOtgController     ctrl;
    Tb376fcOtgDmaArena       dmaArena;
#ifdef TB376FC_WITH_IOBLOCKSTORAGE_ABI
    Tb376fcUsbMscBlockDevice *mscDevs[TB376FC_XHCI_MAX_SLOTS];
#endif
    Tb376fcUsbHidDevice      *hidDevs[TB376FC_XHCI_MAX_SLOTS];
    Tb376fcUsbHidDevice      *hid2Devs[TB376FC_XHCI_MAX_SLOTS];
    uint32_t                  activeHidCount;
    uint32_t                  sdamStandbyStreak;
    bool                      peripheralsPublished;
    bool                      dmaAllocErrLogged;
    bool                      hasPendingHostTrace;
    const char               *pendingHostTraceTag;
    uint32_t                  pendingHostTraceA0;
    uint32_t                  pendingHostTraceA1;
    uint32_t                  pendingHostTraceA2;
    // Dedicated HID poll thread state & unlocked UCSI/SPMI scratch (+0 B __DATA!)
    uint32_t                  hidThreadExited;
    uint32_t                  hidWakeToken;
    uint32_t                  hidWakePending;
    bool                      hidThreadRunning;
    bool                      ucsiBusy;
    Tb376fcOtgSpmiSnapshot    spmiScratch;
    Tb376fcOtgUcsiState       ucsiScratch;
};

IOLock                   *gOtgLock          = nullptr;
uint32_t                  gOtgLockState     = 0U;
uint32_t                  gOtgActive        = 0U;
uint32_t                  gOtgStopping      = 0U;
uint32_t                  gOtgThreadExited  = 1U;
XnuOtgRuntime            *gOtgRt            = nullptr;
uint16_t                  gOtgGlinkLcid     = 0U;
IOBufferMemoryDescriptor *gOtgDmaDesc       = nullptr;
Tb376fcUsbOtgService     *gOtgService       = nullptr;

XnuOtgRuntime *ensureOtgRuntimeLocked() {
    if (gOtgRt) {
        return gOtgRt;
    }
    XnuOtgRuntime *rt = static_cast<XnuOtgRuntime *>(IOMallocData(sizeof(XnuOtgRuntime)));
    if (!rt) {
        return nullptr;
    }
    otgZeroMem(rt, sizeof(*rt));
    rt->hidThreadExited = 1U;
    gOtgRt = rt;
    return rt;
}

IOLock *ensureOtgLock() {
    for (;;) {
        const uint32_t st = __atomic_load_n(&gOtgLockState, __ATOMIC_ACQUIRE);
        if (st == 2U) {
            return gOtgLock;
        }
        if (st == 0U) {
            uint32_t expected = 0U;
            if (__atomic_compare_exchange_n(&gOtgLockState, &expected, 1U, false,
                                            __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
                IOLock *lk = IOLockAlloc();
                if (!lk) {
                    __atomic_store_n(&gOtgLockState, 0U, __ATOMIC_RELEASE);
                    return nullptr;
                }
                gOtgLock = lk;
                __atomic_store_n(&gOtgLockState, 2U, __ATOMIC_RELEASE);
                return lk;
            }
        }
        IOSleep(1U);
    }
}

bool mapDeviceWindow(
    uint64_t pa,
    uint64_t sz,
    IOOptionBits mapOpts,
    IODeviceMemory **outMem,
    IOMemoryMap **outMap,
    uintptr_t *outVa) {
    *outMem = nullptr;
    *outMap = nullptr;
    *outVa  = 0U;
    if (sz == 0ULL || tb376fc_usb_otg_is_forbidden_pa(pa, sz)) {
        return false;
    }
    IODeviceMemory *mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(pa),
        static_cast<IOPhysicalLength>(sz));
    if (!mem) {
        return false;
    }
    IOMemoryMap *mm = mem->map(mapOpts);
    if (!mm || !mm->getVirtualAddress() || mm->getLength() < sz) {
        OSSafeReleaseNULL(mm);
        OSSafeReleaseNULL(mem);
        return false;
    }
    *outMem = mem;
    *outMap = mm;
    *outVa  = static_cast<uintptr_t>(mm->getVirtualAddress());
    return true;
}

void unmapOtgMmioLocked(XnuOtgMmioCtx *ctx) {
    ctx->spmiMapped     = false;
    ctx->dwc3Mapped     = false;
    ctx->dwc3Writable   = false;
    ctx->qscratchMapped = false;
    ctx->repChnlMapped  = false;
    ctx->repChnlApid    = -1;
    ctx->spmiCoreVa     = 0U;
    ctx->spmiObsVa      = 0U;
    ctx->dwc3Va         = 0U;
    ctx->qscratchVa     = 0U;
    ctx->repChnlVa      = 0U;
    OSSafeReleaseNULL(ctx->repChnlMap);
    OSSafeReleaseNULL(ctx->repChnlMem);
    OSSafeReleaseNULL(ctx->qscratchMap);
    OSSafeReleaseNULL(ctx->qscratchMem);
    OSSafeReleaseNULL(ctx->dwc3Map);
    OSSafeReleaseNULL(ctx->dwc3Mem);
    OSSafeReleaseNULL(ctx->spmiObsMap);
    OSSafeReleaseNULL(ctx->spmiObsMem);
    OSSafeReleaseNULL(ctx->spmiCoreMap);
    OSSafeReleaseNULL(ctx->spmiCoreMem);
}

void mapEusb2RepeaterChnlLocked(XnuOtgMmioCtx *ctx, const Tb376fcOtgSpmiLayout *lay) {
    if (!ctx || !lay || !lay->initialized || !ctx->dwc3Writable || ctx->repChnlMapped) {
        return;
    }
    if (lay->apidEusb2Rep < 0 || static_cast<uint32_t>(lay->apidEusb2Rep) >= lay->maxApids) {
        return;
    }
    if (lay->arbVersion < TB376FC_OTG_ARB_V7_MIN || lay->arbVersion >= TB376FC_OTG_ARB_V7_MAX_EXCL) {
        return;
    }
    const uint64_t chOff = static_cast<uint64_t>(static_cast<uint32_t>(lay->apidEusb2Rep)) *
                           static_cast<uint64_t>(TB376FC_OTG_ARB_V7_CHNL_STRIDE);
    if (chOff + UINT64_C(0x1000) > TB376FC_OTG_SPMI_CHNLS_SIZE) {
        return;
    }
    // Map strictly ONE 4 KiB SPMI v7 channel page for verified PPID 0x07fd (never PM7550BA charger APIDs!)
    const uint64_t chPa = TB376FC_OTG_SPMI_CHNLS_PA + chOff;
    IODeviceMemory *mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(chPa), static_cast<IOPhysicalLength>(0x1000U));
    if (!mem) {
        return;
    }
    IOMemoryMap *mm = mem->map(kIOMapInhibitCache);
    if (!mm || !mm->getVirtualAddress() || mm->getLength() < 0x1000U) {
        OSSafeReleaseNULL(mm);
        OSSafeReleaseNULL(mem);
        return;
    }
    ctx->repChnlMem    = mem;
    ctx->repChnlMap    = mm;
    ctx->repChnlVa     = static_cast<uintptr_t>(mm->getVirtualAddress());
    ctx->repChnlApid   = lay->apidEusb2Rep;
    ctx->repChnlMapped = true;
}

void mapOtgMmioLocked(XnuOtgMmioCtx *ctx, bool allowDwc3Writable) {
    if (!ctx->spmiMapped) {
        if (mapDeviceWindow(TB376FC_OTG_SPMI_CORE_PA, TB376FC_OTG_SPMI_CORE_SIZE,
                            kIOMapInhibitCache | kIOMapReadOnly,
                            &ctx->spmiCoreMem, &ctx->spmiCoreMap, &ctx->spmiCoreVa) &&
            mapDeviceWindow(TB376FC_OTG_SPMI_OBSRVR_PA, TB376FC_OTG_SPMI_OBSRVR_SIZE,
                            kIOMapInhibitCache,
                            &ctx->spmiObsMem, &ctx->spmiObsMap, &ctx->spmiObsVa)) {
            ctx->spmiMapped = true;
        } else {
            OSSafeReleaseNULL(ctx->spmiObsMap);
            OSSafeReleaseNULL(ctx->spmiObsMem);
            OSSafeReleaseNULL(ctx->spmiCoreMap);
            OSSafeReleaseNULL(ctx->spmiCoreMem);
            ctx->spmiCoreVa = 0U;
            ctx->spmiObsVa  = 0U;
        }
    }
    if (!ctx->dwc3Mapped) {
        const IOOptionBits dwc3Opts = allowDwc3Writable
            ? static_cast<IOOptionBits>(kIOMapInhibitCache)
            : static_cast<IOOptionBits>(kIOMapInhibitCache | kIOMapReadOnly);
        if (mapDeviceWindow(TB376FC_OTG_DWC3_BASE_PA, TB376FC_OTG_DWC3_WINDOW_SIZE,
                            dwc3Opts, &ctx->dwc3Mem, &ctx->dwc3Map, &ctx->dwc3Va)) {
            ctx->dwc3Mapped   = true;
            ctx->dwc3Writable = allowDwc3Writable;
        }
    }
    if (allowDwc3Writable && !ctx->qscratchMapped) {
        if (mapDeviceWindow(TB376FC_OTG_QSCRATCH_PAGE_PA, UINT64_C(0x1000),
                            kIOMapInhibitCache,
                            &ctx->qscratchMem, &ctx->qscratchMap, &ctx->qscratchVa)) {
            ctx->qscratchMapped = true;
        }
    }
}

int xnuSpmiReadCore32(void *rawCtx, uint32_t coreOff, uint32_t *outVal) {
    const XnuOtgMmioCtx *ctx = static_cast<const XnuOtgMmioCtx *>(rawCtx);
    if (!ctx || !ctx->spmiMapped || !outVal || (coreOff & 3U) != 0U ||
        static_cast<uint64_t>(coreOff) + 4ULL > TB376FC_OTG_SPMI_CORE_SIZE) {
        return -1;
    }
    const uint32_t v = *reinterpret_cast<volatile const uint32_t *>(ctx->spmiCoreVa + coreOff);
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb ld" ::: "memory");
#endif
    *outVal = v;
    return 0;
}

int xnuSpmiReadObs32(void *rawCtx, uint32_t obsOff, uint32_t *outVal) {
    const XnuOtgMmioCtx *ctx = static_cast<const XnuOtgMmioCtx *>(rawCtx);
    if (!ctx || !ctx->spmiMapped || !outVal || (obsOff & 3U) != 0U ||
        static_cast<uint64_t>(obsOff) + 4ULL > TB376FC_OTG_SPMI_OBSRVR_SIZE) {
        return -1;
    }
    const uint32_t v = *reinterpret_cast<volatile const uint32_t *>(ctx->spmiObsVa + obsOff);
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb ld" ::: "memory");
#endif
    *outVal = v;
    return 0;
}

int xnuSpmiWriteObsCmd32(void *rawCtx, uint32_t obsCmdOff, uint32_t cmdVal) {
    const XnuOtgMmioCtx *ctx = static_cast<const XnuOtgMmioCtx *>(rawCtx);
    if (!ctx || !ctx->spmiMapped || (obsCmdOff & 0x1fU) != kObsCmdOff ||
        static_cast<uint64_t>(obsCmdOff) + 0x20ULL > TB376FC_OTG_SPMI_OBSRVR_SIZE) {
        return -1;
    }
    if (!tb376fc_usb_otg_spmi_validate_obs_cmd(cmdVal)) {
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(ctx->spmiObsVa + obsCmdOff) = cmdVal;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    return 0;
}

void xnuOtgUdelay(void *, uint32_t usec) {
    IODelay(usec);
}

int xnuEusb2RepeaterRw(void *rawCtx, bool isWrite, uint8_t regOff, uint8_t *ioByte) {
    XnuOtgRuntime *rt = static_cast<XnuOtgRuntime *>(rawCtx);
    if (!rt || !ioByte) {
        return TB376FC_OTG_ERR_ARG;
    }
    // Hard allowlist: ONLY verified PM7550BA eUSB2 Repeater (0x07fd) Host-init & status registers!
    const bool isWrAllowed =
        (regOff == TB376FC_OTG_EUSB2_REP_EN_CTL1) ||
        (regOff == TB376FC_OTG_EUSB2_REP_TUNE_IUSB2) ||
        (regOff == TB376FC_OTG_EUSB2_REP_TUNE_HS_DISC) ||
        (regOff == TB376FC_OTG_EUSB2_REP_TUNE_RES_FSDIF) ||
        (regOff == TB376FC_OTG_EUSB2_REP_TUNE_PREEM) ||
        (regOff == TB376FC_OTG_EUSB2_REP_TUNE_SQUELCH) ||
        (regOff == TB376FC_OTG_EUSB2_REP_FORCE_EN5) ||
        (regOff == TB376FC_OTG_EUSB2_REP_FORCE_VAL5);
    const bool isRdAllowed = isWrAllowed || (regOff == TB376FC_OTG_EUSB2_REP_STATUS);
    if (isWrite ? !isWrAllowed : !isRdAllowed) {
        return TB376FC_OTG_ERR_READONLY_VIOLATION;
    }
    if (!rt->spmiLayout.initialized || rt->spmiLayout.apidEusb2Rep < 0) {
        return TB376FC_OTG_ERR_HW_ABSENT;
    }
    if (!isWrite) {
        if (!rt->mmio.spmiMapped) {
            return TB376FC_OTG_ERR_NOT_READY;
        }
        Tb376fcOtgSpmiOps spmiOps;
        otgZeroMem(&spmiOps, sizeof(spmiOps));
        spmiOps.ctx           = &rt->mmio;
        spmiOps.readCore32    = xnuSpmiReadCore32;
        spmiOps.readObs32     = xnuSpmiReadObs32;
        spmiOps.writeObsCmd32 = xnuSpmiWriteObsCmd32;
        spmiOps.udelay        = xnuOtgUdelay;
        return tb376fc_usb_otg_spmi_read_byte_ro(
            &spmiOps, &rt->spmiLayout, rt->spmiLayout.apidEusb2Rep, regOff, ioByte);
    }
    if (!rt->mmio.dwc3Writable || !rt->mmio.repChnlMapped ||
        rt->mmio.repChnlApid != rt->spmiLayout.apidEusb2Rep || rt->mmio.repChnlVa == 0U) {
        return TB376FC_OTG_ERR_READONLY;
    }
    if (rt->ctrl.deviceModeLocked && !rt->ctrl.h1HostRegsApplied) {
        return TB376FC_OTG_ERR_DEVICE_LOCKED;
    }
    // PMIC Arbiter v7 OP_EXT_WRITEL (opcode=0, 1 byte): WDATA0(+0x10), CMD(+0x00), STATUS(+0x08)
    const uint32_t cmd = (TB376FC_OTG_ARB_OP_EXT_WRITEL << 27U) |
                         ((static_cast<uint32_t>(regOff) & 0xffU) << 4U);
    volatile uint32_t *wdata0 = reinterpret_cast<volatile uint32_t *>(rt->mmio.repChnlVa + 0x10U);
    volatile uint32_t *cmdReg = reinterpret_cast<volatile uint32_t *>(rt->mmio.repChnlVa + 0x00U);
    volatile const uint32_t *stsReg = reinterpret_cast<volatile const uint32_t *>(rt->mmio.repChnlVa + 0x08U);
    *wdata0 = static_cast<uint32_t>(*ioByte);
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    *cmdReg = cmd;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    uint32_t st = 0U;
    for (uint32_t iter = 0U; iter < 2000U; ++iter) {
        st = *stsReg;
#if defined(__arm64__) || defined(__aarch64__)
        __asm__ volatile("dsb ld" ::: "memory");
#endif
        if (st != 0U) {
            break;
        }
        IODelay(1U);
    }
    if ((st & UINT32_C(0x01)) == 0U || (st & UINT32_C(0x0e)) != 0U) {
        return TB376FC_OTG_ERR_MMIO;
    }
    return TB376FC_OTG_OK;
}

int xnuDwc3Read32(void *rawCtx, uint64_t pa, uint32_t *outVal) {
    const XnuOtgMmioCtx *ctx = static_cast<const XnuOtgMmioCtx *>(rawCtx);
    if (!ctx || !outVal || (pa & 3ULL) != 0ULL) {
        return -1;
    }
    if (isAllowedQscratchVbusPa(pa)) {
        if (!ctx->qscratchMapped) {
            return -1;
        }
        const uintptr_t qoff = static_cast<uintptr_t>(pa - TB376FC_OTG_QSCRATCH_PAGE_PA);
        const uint32_t v = *reinterpret_cast<volatile const uint32_t *>(ctx->qscratchVa + qoff);
#if defined(__arm64__) || defined(__aarch64__)
        __asm__ volatile("dsb ld" ::: "memory");
#endif
        *outVal = v;
        return 0;
    }
    if (!ctx->dwc3Mapped ||
        pa < TB376FC_OTG_DWC3_BASE_PA ||
        pa + 4ULL > TB376FC_OTG_DWC3_BASE_PA + TB376FC_OTG_DWC3_WINDOW_SIZE) {
        return -1;
    }
    const uintptr_t off = static_cast<uintptr_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
    const uint32_t v = *reinterpret_cast<volatile const uint32_t *>(ctx->dwc3Va + off);
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb ld" ::: "memory");
#endif
    *outVal = v;
    return 0;
}

int xnuDwc3Write32(void *rawCtx, uint64_t pa, uint32_t val) {
    const XnuOtgMmioCtx *ctx = static_cast<const XnuOtgMmioCtx *>(rawCtx);
    if (!ctx || !ctx->dwc3Writable || !isAllowedDwc3WritePa(pa)) {
        return -1;
    }
    if (isAllowedQscratchVbusPa(pa)) {
        if (!ctx->qscratchMapped) {
            return -1;
        }
        const uintptr_t qoff = static_cast<uintptr_t>(pa - TB376FC_OTG_QSCRATCH_PAGE_PA);
        *reinterpret_cast<volatile uint32_t *>(ctx->qscratchVa + qoff) = val;
#if defined(__arm64__) || defined(__aarch64__)
        __asm__ volatile("dsb sy" ::: "memory");
#endif
        return 0;
    }
    if (!ctx->dwc3Mapped) {
        return -1;
    }
    const uintptr_t off = static_cast<uintptr_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
    *reinterpret_cast<volatile uint32_t *>(ctx->dwc3Va + off) = val;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    return 0;
}

void xnuOtgDsb(void *) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

void xnuOtgCacheCleanInvalidate(void *, void *va, uint64_t pa, size_t bytes) {
    (void)pa;
    if (!va || bytes == 0U) {
        return;
    }
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ctr = 0ULL;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uintptr_t line = static_cast<uintptr_t>(4U) << ((ctr >> 16U) & 15U);
    if (line < 4U || line > 4096U) {
        line = 64U;
    }
    uintptr_t addr = reinterpret_cast<uintptr_t>(va) & ~(line - 1U);
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + bytes;
    __asm__ volatile("dsb sy" ::: "memory");
    for (; addr < end; addr += line) {
        __asm__ volatile("dc civac, %0" :: "r"(addr) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

bool xnuGlinkMuxIsReady(void *) {
    return tb376fc_audio_mux_is_ready();
}

int xnuGlinkOpen(void *, const char *channelName, uint32_t ownerFilter, uint16_t *outLcid) {
    return tb376fc_audio_mux_glink_open(channelName, ownerFilter, outLcid);
}

int xnuGlinkSend(void *, uint16_t lcid, const void *payload, uint32_t payloadLen) {
    /* Bounded retry on transient NOT_READY while ADSP refills remote RX intents on shared lcid */
    for (uint32_t i = 0U; i < 4U; ++i) {
        const int rc = tb376fc_audio_mux_glink_send(lcid, payload, payloadLen);
        if (rc == 0) {
            return 0;
        }
        if (i + 1U < 4U) {
            if (__atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) != 0U) {
                break;
            }
            IOSleep(4U);
        }
    }
    return -1;
}

int xnuGlinkRecv(void *, uint16_t lcid, uint32_t ownerFilter, void *outBuf, uint32_t outCap, uint32_t *outLen) {
    /* Bounded retry for UCSI (ADSP PMIC_GLINK responds in ~5-30 ms); non-blocking for AltMode */
    const uint32_t maxTries = (ownerFilter == TB376FC_OTG_GLINK_OWNER_UCSI) ? 16U : 1U;
    for (uint32_t i = 0U; i < maxTries; ++i) {
        int rc = tb376fc_audio_mux_glink_recv(lcid, ownerFilter, outBuf, outCap, outLen);
        if (rc == 0) {
            return 0;
        }
        if (i + 1U < maxTries) {
            if (__atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) != 0U) {
                break;
            }
            IOSleep(5U);
        }
    }
    return -1;
}

void parseBootConfig(Tb376fcOtgBootConfig *cfg) {
    otgZeroMem(cfg, sizeof(*cfg));
    uint32_t v = 0U;
    if ((PE_parse_boot_argn("tb376fc-usb-dbg", &v, sizeof(v)) && v != 0U) ||
        (PE_parse_boot_argn("usb-dbg", &v, sizeof(v)) && v != 0U)) {
        cfg->usbDbgActive = true;
    }
    v = 0U;
    if ((PE_parse_boot_argn("tb376fc-usb-ncm", &v, sizeof(v)) && v != 0U) ||
        (PE_parse_boot_argn("usb-ncm", &v, sizeof(v)) && v != 0U)) {
        cfg->usbNcmActive = true;
    }
    // Hardened Host-Role Gate: fail-closed OFF by default (tb376fc-otg-host=0 / tb376fc-usb-otg-host=0)
    // keeps PC USB 2.0 debug/NCM device mode 100% preserved!
    // Value 2 (tb376fc-otg-host=2) enables DRD Auto-Swap (opt-in + allow-swap in +0 boot-arg bytes;
    // PC cable remains hard-latched until genuine unplug and restores cleanly on replug).
    uint32_t otgHostVal = 0U;
    uint32_t usbOtgHostVal = 0U;
    const bool hasOtgHost = PE_parse_boot_argn("tb376fc-otg-host", &otgHostVal, sizeof(otgHostVal));
    const bool hasUsbOtgHost = PE_parse_boot_argn("tb376fc-usb-otg-host", &usbOtgHostVal, sizeof(usbOtgHostVal));
    cfg->usbOtgOptIn = tb376fc_usb_otg_resolve_host_opt_in(
        hasOtgHost, otgHostVal, hasUsbOtgHost, usbOtgHostVal);
    __atomic_store_n(&tb376fc_usb_otg_host_role_enabled, cfg->usbOtgOptIn ? 1U : 0U, __ATOMIC_RELEASE);
    uint32_t allowSwapVal = 0U;
    const bool hasAllowSwap = PE_parse_boot_argn("tb376fc-usb-otg-allow-swap", &allowSwapVal, sizeof(allowSwapVal));
    cfg->usbOtgAllowSwap = tb376fc_usb_otg_resolve_allow_swap(
        hasAllowSwap, allowSwapVal, hasOtgHost, otgHostVal);
    v = 1000U;
    if (PE_parse_boot_argn("tb376fc-usb-otg-poll-ms", &v, sizeof(v)) && v >= 200U && v <= 30000U) {
        cfg->pollMs = v;
    } else {
        cfg->pollMs = 1000U;
    }
}

bool allocOtgDma32Locked() {
    if (!gOtgRt) {
        return false;
    }
    if (gOtgDmaDesc) {
        return true;
    }
    // SM8735P XNU DRAM lives in 36-bit physical RAM (e.g. 0x8_d61f_0000, matching Tb376fcDwc3Usb
    // TB376FC_USB_DMA_PAGE_MASK = 0x0000000ffffff000 over apps_smmu SID 0x40 bypass + xHCI AC64=1).
    const IOOptionBits opts =
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryMapperNone) |
        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, TB376FC_XHCI_DMA_ARENA_BYTES, TB376FC_OTG_DMA36_PAGE_MASK);
    if (!desc) {
        return false;
    }
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        return false;
    }
    IOByteCount segLen = 0U;
    const addr64_t phys = desc->getPhysicalSegment(0U, &segLen, kIOMemoryMapperNone);
    uint8_t *virt = static_cast<uint8_t *>(desc->getBytesNoCopy());
    if (!virt || segLen < TB376FC_XHCI_DMA_ARENA_BYTES ||
        !tb376fc_usb_otg_validate_dma36(static_cast<uint64_t>(phys), TB376FC_XHCI_DMA_ARENA_BYTES, 4096ULL)) {
        (void)desc->complete();
        desc->release();
        return false;
    }
    gOtgDmaDesc                  = desc;
    gOtgRt->dmaArena.virtBase    = virt;
    gOtgRt->dmaArena.physBase    = static_cast<uint64_t>(phys);
    gOtgRt->dmaArena.totalBytes  = TB376FC_XHCI_DMA_ARENA_BYTES;
    return true;
}

void releaseOtgDma32Locked() {
    if (gOtgDmaDesc) {
        (void)gOtgDmaDesc->complete();
        OSSafeReleaseNULL(gOtgDmaDesc);
    }
    if (gOtgRt) {
        otgZeroMem(&gOtgRt->dmaArena, sizeof(gOtgRt->dmaArena));
    }
}

void syncGlobalsAndServiceLocked() {
    if (!gOtgRt) {
        return;
    }
    __atomic_store_n(&tb376fc_usb_otg_cc_role, static_cast<uint32_t>(gOtgRt->ctrl.resolvedRole), __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_usb_otg_cc_polarity, static_cast<uint32_t>(gOtgRt->ctrl.resolvedPolarity), __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_usb_otg_device_locked, gOtgRt->ctrl.deviceModeLocked ? 1U : 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_usb_otg_host_active, gOtgRt->ctrl.hostActive ? 1U : 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_usb_otg_enum_devices, gOtgRt->ctrl.enumDeviceCount, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_usbc_vbus_online, gOtgRt->ctrl.resolvedVbusPresent ? 1U : 0U, __ATOMIC_RELEASE);
    if (gOtgService) {
        gOtgService->publishOtgProperties(&gOtgRt->ctrl, &gOtgRt->ucsi, &gOtgRt->lastDwc3);
    }
}

void logOtgTelemetryLocked(const char *tag, bool emitGate3c) {
    if (!gOtgRt) {
        return;
    }
    const char *roleStr = roleToStr(gOtgRt->ctrl.resolvedRole);
    const char *ccStr   = polarityToStr(gOtgRt->ctrl.resolvedPolarity);
    const char *modeStr = dwc3ModeToStr(&gOtgRt->lastDwc3, gOtgRt->ctrl.hostActive);
    const uint32_t devAlive = (!gOtgRt->ctrl.hostActive &&
                               (gOtgRt->ctrl.deviceModeLocked ||
                                (gOtgRt->lastDwc3.valid && gOtgRt->lastDwc3.curMode == TB376FC_OTG_DWC3_CURMOD_DEVICE)))
                                  ? 1U : 0U;
    IOLog("[tb376fc-otg] %s role=%s cc=%s vbus=%u dwc3=%s locked=%u host=%u devs=%u blk=%u ucsi=0x%x\n",
          tag, roleStr, ccStr, gOtgRt->ctrl.resolvedVbusPresent ? 1U : 0U, modeStr,
          gOtgRt->ctrl.deviceModeLocked ? 1U : 0U, gOtgRt->ctrl.hostActive ? 1U : 0U,
          static_cast<unsigned>(gOtgRt->ctrl.enumDeviceCount),
          static_cast<unsigned>(__atomic_load_n(&tb376fc_usb_otg_blocked_host_swaps, __ATOMIC_RELAXED)),
          static_cast<unsigned>(gOtgRt->ucsi.ucsiVersionBcd));
    if (emitGate3c) {
        IOLog("[tb376fc-usbc-cc] role=%s cc=%s dev_alive=%u locked=%u vbus=%u\n",
              roleStr, ccStr, static_cast<unsigned>(devAlive),
              gOtgRt->ctrl.deviceModeLocked ? 1U : 0U, gOtgRt->ctrl.resolvedVbusPresent ? 1U : 0U);
    }
}

struct DetachedPeripherals {
#ifdef TB376FC_WITH_IOBLOCKSTORAGE_ABI
    Tb376fcUsbMscBlockDevice *msc[TB376FC_XHCI_MAX_SLOTS];
#endif
    Tb376fcUsbHidDevice      *hid[TB376FC_XHCI_MAX_SLOTS];
    Tb376fcUsbHidDevice      *hid2[TB376FC_XHCI_MAX_SLOTS];
};

struct PendingPeripheralItem {
    bool                 valid;
    bool                 isSecondary;
    uint32_t             devIndex;
    uint8_t              slotId;
    Tb376fcOtgDeviceKind kind;
    uint16_t             vendorId;
    uint16_t             productId;
    uint8_t              hidIntInEp;
    uint16_t             hidIntInMps;
    bool                 mscReadOnly;
    Tb376fcOtgMscInfo    mscInfo;
};

struct PendingPeripheralPlan {
    uint32_t              count;
    PendingPeripheralItem items[TB376FC_XHCI_MAX_SLOTS * 2U];
};

void buildXnuMmioOps(XnuOtgMmioCtx *ctx, Tb376fcOtgMmioOps *outOps) {
    otgZeroMem(outOps, sizeof(*outOps));
    outOps->ctx                  = ctx;
    outOps->read32               = xnuDwc3Read32;
    outOps->write32              = ctx->dwc3Writable ? xnuDwc3Write32 : nullptr;
    outOps->dsb                  = xnuOtgDsb;
    outOps->udelay               = xnuOtgUdelay;
    outOps->cacheCleanInvalidate = xnuOtgCacheCleanInvalidate;
}

void detachMaskedPeripheralsLocked(uint32_t removeMask, DetachedPeripherals *outDet) {
    if (!gOtgRt || !outDet || removeMask == 0U) {
        return;
    }
    for (uint32_t i = 0U; i < TB376FC_XHCI_MAX_SLOTS; ++i) {
        if ((removeMask & (UINT32_C(1) << i)) == 0U) {
            continue;
        }
#ifdef TB376FC_WITH_IOBLOCKSTORAGE_ABI
        if (gOtgRt->mscDevs[i]) {
            gOtgRt->mscDevs[i]->markOffline();
            outDet->msc[i] = gOtgRt->mscDevs[i];
            gOtgRt->mscDevs[i] = nullptr;
        }
#endif
        if (gOtgRt->hidDevs[i]) {
            outDet->hid[i] = gOtgRt->hidDevs[i];
            gOtgRt->hidDevs[i] = nullptr;
            if (gOtgRt->activeHidCount > 0U) {
                gOtgRt->activeHidCount -= 1U;
            }
        }
        if (gOtgRt->hid2Devs[i]) {
            outDet->hid2[i] = gOtgRt->hid2Devs[i];
            gOtgRt->hid2Devs[i] = nullptr;
            if (gOtgRt->activeHidCount > 0U) {
                gOtgRt->activeHidCount -= 1U;
            }
        }
    }
}

void detachPeripheralsLocked(DetachedPeripherals *outDet) {
    otgZeroMem(outDet, sizeof(*outDet));
    if (!gOtgRt) {
        return;
    }
    detachMaskedPeripheralsLocked(UINT32_C(0xff), outDet);
    gOtgRt->activeHidCount = 0U;
    gOtgRt->peripheralsPublished = false;
}

void terminatePeripheralsUnlocked(DetachedPeripherals *det) {
    if (!det) {
        return;
    }
    for (uint32_t i = 0U; i < TB376FC_XHCI_MAX_SLOTS; ++i) {
#ifdef TB376FC_WITH_IOBLOCKSTORAGE_ABI
        if (det->msc[i]) {
            det->msc[i]->messageClients(kIOMessageMediaStateHasChanged);
            det->msc[i]->terminate(kIOServiceRequired | kIOServiceSynchronous);
            det->msc[i]->release();
            det->msc[i] = nullptr;
        }
#endif
        if (det->hid[i]) {
            // Emit synthetic all-zero key-up / button-up release BEFORE teardown so iPadOS never gets stuck keys!
            det->hid[i]->emitReleaseReport();
            det->hid[i]->terminate(kIOServiceRequired | kIOServiceSynchronous);
            det->hid[i]->release();
            det->hid[i] = nullptr;
        }
        if (det->hid2[i]) {
            det->hid2[i]->emitReleaseReport();
            det->hid2[i]->terminate(kIOServiceRequired | kIOServiceSynchronous);
            det->hid2[i]->release();
            det->hid2[i] = nullptr;
        }
    }
}

void collectPeripheralPlanLocked(const Tb376fcOtgMmioOps *mmioOps, PendingPeripheralPlan *plan) {
    otgZeroMem(plan, sizeof(*plan));
    if (!gOtgRt || !gOtgRt->ctrl.hostActive || gOtgRt->peripheralsPublished) {
        return;
    }
    constexpr uint32_t kMaxPlanItems = TB376FC_XHCI_MAX_SLOTS * 2U;
    for (uint32_t i = 0U; i < TB376FC_XHCI_MAX_SLOTS && plan->count < kMaxPlanItems; ++i) {
        const Tb376fcOtgUsbDevice *dev = &gOtgRt->ctrl.devices[i];
        if (!dev->valid) {
            continue;
        }
        if (dev->kind == TB376FC_OTG_DEV_KIND_MSC_BOT &&
            dev->mscBulkInEp != 0U && dev->mscBulkOutEp != 0U) {
#ifdef TB376FC_WITH_IOBLOCKSTORAGE_ABI
            if (gOtgRt->mscDevs[i] != nullptr) {
                continue;
            }
#endif
            Tb376fcOtgMscInfo info;
            otgZeroMem(&info, sizeof(info));
            if (tb376fc_usb_otg_xhci_msc_probe_bot(&gOtgRt->ctrl, mmioOps, i, &info) == TB376FC_OTG_OK &&
                tb376fc_usb_otg_msc_block_size_supported(info.blockSize) && info.lastLba < UINT32_MAX) {
                PendingPeripheralItem *it = &plan->items[plan->count++];
                it->valid       = true;
                it->isSecondary = false;
                it->devIndex    = i;
                it->slotId      = dev->slotId;
                it->kind        = dev->kind;
                it->vendorId    = dev->vendorId;
                it->productId   = dev->productId;
                it->mscReadOnly = gOtgRt->ctrl.readOnlyMsc;
                it->mscInfo     = info;
            }
        } else if ((dev->kind == TB376FC_OTG_DEV_KIND_HID_KBD ||
                    dev->kind == TB376FC_OTG_DEV_KIND_HID_MOUSE) &&
                   dev->hidIntInEp != 0U) {
            if (gOtgRt->hidDevs[i] == nullptr && plan->count < kMaxPlanItems) {
                PendingPeripheralItem *it = &plan->items[plan->count++];
                it->valid       = true;
                it->isSecondary = false;
                it->devIndex    = i;
                it->slotId      = dev->slotId;
                it->kind        = dev->kind;
                it->vendorId    = dev->vendorId;
                it->productId   = dev->productId;
                it->hidIntInEp  = dev->hidIntInEp;
                it->hidIntInMps = dev->hidIntInMps;
            }
        }
        if ((dev->hid2Kind == TB376FC_OTG_DEV_KIND_HID_KBD ||
             dev->hid2Kind == TB376FC_OTG_DEV_KIND_HID_MOUSE) &&
            dev->hid2IntInEp != 0U &&
            gOtgRt->hid2Devs[i] == nullptr &&
            plan->count < kMaxPlanItems) {
            PendingPeripheralItem *it2 = &plan->items[plan->count++];
            it2->valid       = true;
            it2->isSecondary = true;
            it2->devIndex    = i;
            it2->slotId      = dev->slotId;
            it2->kind        = dev->hid2Kind;
            it2->vendorId    = dev->vendorId;
            it2->productId   = dev->productId;
            it2->hidIntInEp  = dev->hid2IntInEp;
            it2->hidIntInMps = dev->hid2IntInMps;
        }
    }
    gOtgRt->peripheralsPublished = true;
}

void publishPeripheralsUnlocked(IOLock *lk, const PendingPeripheralPlan *plan) {
    if (!lk || !plan || plan->count == 0U) {
        return;
    }
    if (!tb376fc_usb_otg_ensure_registered()) {
        return;
    }
    IOService *parent = gOtgService;
    if (!parent) parent = IOService::getPlatform();
    if (!parent) parent = IOService::getResourceService();
    if (!parent) {
        return;
    }

    constexpr uint32_t kMaxPlanItems = TB376FC_XHCI_MAX_SLOTS * 2U;
    for (uint32_t p = 0U; p < plan->count && p < kMaxPlanItems; ++p) {
        const PendingPeripheralItem *it = &plan->items[p];
        if (!it->valid || it->devIndex >= TB376FC_XHCI_MAX_SLOTS) {
            continue;
        }
#ifdef TB376FC_WITH_IOBLOCKSTORAGE_ABI
        if (it->kind == TB376FC_OTG_DEV_KIND_MSC_BOT && !it->isSecondary) {
            Tb376fcUsbMscBlockDevice *blk = OSTypeAlloc(Tb376fcUsbMscBlockDevice);
            if (blk) {
                if (blk->initWithMsc(it->devIndex, it->slotId, &it->mscInfo, it->mscReadOnly) &&
                    blk->attach(parent)) {
                    if (blk->start(parent)) {
                        Tb376fcUsbMscBlockDevice *regBlk = nullptr;
                        IOLockLock(lk);
                        if (gOtgRt && gOtgRt->ctrl.hostActive && !gOtgRt->mscDevs[it->devIndex] &&
                            gOtgRt->ctrl.devices[it->devIndex].valid &&
                            gOtgRt->ctrl.devices[it->devIndex].slotId == it->slotId) {
                            gOtgRt->mscDevs[it->devIndex] = blk;
                            regBlk = blk;
                            regBlk->retain();
                            blk = nullptr;
                        }
                        IOLockUnlock(lk);
                        if (blk) {
                            blk->markOffline();
                            blk->terminate(kIOServiceRequired | kIOServiceSynchronous);
                            blk->release();
                        } else {
                            if (regBlk) {
                                regBlk->registerService();
                                regBlk->release();
                            }
                            IOLog("[tb376fc-otg] MSC mounted slot=%u blksz=%u blks=%u ro=%u\n",
                                  static_cast<unsigned>(it->slotId),
                                  static_cast<unsigned>(it->mscInfo.blockSize),
                                  static_cast<unsigned>(it->mscInfo.lastLba + 1U),
                                  it->mscReadOnly ? 1U : 0U);
                        }
                    } else {
                        blk->detach(parent);
                        blk->release();
                    }
                } else {
                    blk->release();
                }
            }
        }
#endif
        if (it->kind == TB376FC_OTG_DEV_KIND_HID_KBD || it->kind == TB376FC_OTG_DEV_KIND_HID_MOUSE) {
            const uint32_t role = (it->kind == TB376FC_OTG_DEV_KIND_HID_KBD) ? 1U : 2U;
            Tb376fcUsbHidDevice *hid = OSTypeAlloc(Tb376fcUsbHidDevice);
            if (hid) {
                // 24A446 IOHIDDevice safety: NEVER call hid->release() if IOHIDDevice::start() did not succeed!
                if (hid->init(nullptr) &&
                    hid->configureUsbHidEx(it->devIndex, it->slotId, role, it->vendorId, it->productId, it->isSecondary) &&
                    hid->attach(parent)) {
                    if (hid->start(parent)) {
                        IOLockLock(lk);
                        Tb376fcUsbHidDevice **slotPtr = (gOtgRt != nullptr)
                            ? (it->isSecondary ? &gOtgRt->hid2Devs[it->devIndex] : &gOtgRt->hidDevs[it->devIndex])
                            : nullptr;
                        if (gOtgRt && gOtgRt->ctrl.hostActive && slotPtr && *slotPtr == nullptr &&
                            gOtgRt->ctrl.devices[it->devIndex].valid &&
                            gOtgRt->ctrl.devices[it->devIndex].slotId == it->slotId) {
                            *slotPtr = hid;
                            gOtgRt->activeHidCount += 1U;
                            __atomic_store_n(&gOtgRt->hidWakePending, 1U, __ATOMIC_RELEASE);
                            IOLockWakeup(lk, &gOtgRt->hidWakeToken, false);
                            hid = nullptr;
                        }
                        IOLockUnlock(lk);
                        if (hid) {
                            hid->terminate(kIOServiceRequired | kIOServiceSynchronous);
                            hid->release();
                        } else {
                            tb376fc_otg_ring_log(
                                TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_HID_ATTACH,
                                it->slotId, static_cast<uint32_t>(it->kind) | (it->isSecondary ? 0x100U : 0U),
                                it->hidIntInEp, it->hidIntInMps);
                            IOLog("[tb376fc-otg] HID attached slot=%u role=%u sec=%u ep=0x%02x vid=0x%04x pid=0x%04x\n",
                                  static_cast<unsigned>(it->slotId), static_cast<unsigned>(role),
                                  it->isSecondary ? 1U : 0U,
                                  static_cast<unsigned>(it->hidIntInEp),
                                  static_cast<unsigned>(it->vendorId),
                                  static_cast<unsigned>(it->productId));
                        }
                    } else {
                        hid->detach(parent);
                    }
                }
            }
        }
    }
}

void pollAttachedHidUnlocked(IOLock *lk) {
    if (!lk) {
        return;
    }
    struct HidEmitItem {
        Tb376fcUsbHidDevice *dev;
        uint8_t              report[TB376FC_OTG_HID_KBD_REPORT_BYTES];
        uint32_t             reportLen;
        uint8_t              slotId;
        uint32_t             kind;
    };
    constexpr uint32_t kMaxBatch = UINT32_C(32);
    HidEmitItem batch[kMaxBatch];
    otgZeroMem(batch, sizeof(batch));
    uint32_t batchCount = 0U;

    IOLockLock(lk);
    if (gOtgRt && gOtgRt->ctrl.hostActive && gOtgRt->activeHidCount > 0U &&
        gOtgRt->mmio.dwc3Mapped && gOtgRt->mmio.dwc3Writable) {
        Tb376fcOtgMmioOps mmioOps;
        buildXnuMmioOps(&gOtgRt->mmio, &mmioOps);
        for (uint32_t i = 0U; i < TB376FC_XHCI_MAX_SLOTS && batchCount < kMaxBatch; ++i) {
            Tb376fcOtgUsbDevice *udev = &gOtgRt->ctrl.devices[i];
            if (!udev->valid) {
                continue;
            }
            for (uint32_t pass = 0U; pass < 2U && batchCount < kMaxBatch; ++pass) {
                const bool sec = (pass == 1U);
                Tb376fcUsbHidDevice *hdev = sec ? gOtgRt->hid2Devs[i] : gOtgRt->hidDevs[i];
                const uint8_t ep = sec ? udev->hid2IntInEp : udev->hidIntInEp;
                const Tb376fcOtgDeviceKind kind = sec ? udev->hid2Kind : udev->kind;
                if (!hdev || ep == 0U) {
                    continue;
                }
                if (kind == TB376FC_OTG_DEV_KIND_HID_MOUSE) {
                    Tb376fcOtgMouseSample burst[TB376FC_OTG_HID_MOUSE_BURST_MAX];
                    otgZeroMem(burst, sizeof(burst));
                    uint32_t burstCnt = 0U;
                    if (tb376fc_usb_otg_xhci_poll_hid_mouse_burst(
                            &gOtgRt->ctrl, &mmioOps, i, sec,
                            burst, TB376FC_OTG_HID_MOUSE_BURST_MAX, &burstCnt) == TB376FC_OTG_OK) {
                        for (uint32_t m = 0U; m < burstCnt && batchCount < kMaxBatch; ++m) {
                            HidEmitItem *em = &batch[batchCount];
                            tb376fc_usb_otg_hid_encode_mouse_report(&burst[m], em->report);
                            em->reportLen = TB376FC_OTG_HID_MOUSE_REPORT_BYTES;
                            em->dev       = hdev;
                            em->slotId    = udev->slotId;
                            em->kind      = static_cast<uint32_t>(kind);
                            hdev->retain();
                            batchCount += 1U;
                        }
                    }
                    continue;
                }
                uint8_t raw[16];
                otgZeroMem(raw, sizeof(raw));
                uint32_t rawLen = 0U;
                const int prc = sec
                    ? tb376fc_usb_otg_xhci_poll_hid2_nonblocking(&gOtgRt->ctrl, &mmioOps, i, raw, sizeof(raw), &rawLen)
                    : tb376fc_usb_otg_xhci_poll_hid_nonblocking(&gOtgRt->ctrl, &mmioOps, i, raw, sizeof(raw), &rawLen);
                if (prc != TB376FC_OTG_OK) {
                    continue;
                }
                HidEmitItem *em = &batch[batchCount];
                if (kind == TB376FC_OTG_DEV_KIND_HID_KBD && rawLen >= 8U) {
                    if (tb376fc_usb_otg_hid_should_emit_kbd(udev, sec, raw, rawLen) &&
                        tb376fc_usb_otg_hid_translate_boot_kbd(raw, rawLen, em->report) == TB376FC_OTG_OK) {
                        em->reportLen = TB376FC_OTG_HID_KBD_REPORT_BYTES;
                        em->dev       = hdev;
                        em->slotId    = udev->slotId;
                        em->kind      = static_cast<uint32_t>(kind);
                        hdev->retain();
                        batchCount += 1U;
                    }
                }
            }
        }
    }
    IOLockUnlock(lk);

    for (uint32_t b = 0U; b < batchCount; ++b) {
        HidEmitItem *em = &batch[b];
        if (em->dev) {
            (void)em->dev->emitReportGated(em->report, em->reportLen);
            const uint32_t rptCount = em->dev->noteReportLogged();
            const uint32_t rptBytes = em->dev->noteReportBytes(em->reportLen);
            if (rptCount <= 4U) {
                const uint32_t w0 = readLe32(em->report + 0U);
                uint32_t w1 = 0U;
                if (em->reportLen >= 8U) {
                    w1 = readLe32(em->report + 4U);
                } else if (em->reportLen >= 7U) {
                    w1 = static_cast<uint32_t>(em->report[4]) |
                         (static_cast<uint32_t>(em->report[5]) << 8U) |
                         (static_cast<uint32_t>(em->report[6]) << 16U);
                } else if (em->reportLen >= 5U) {
                    w1 = static_cast<uint32_t>(em->report[4]);
                }
                tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_HID_REPORT,
                                     em->slotId, em->kind, w0, w1);
            }
            if (rptCount == 1U || rptCount == 4U || rptCount == 16U || rptCount == 64U || rptCount == 256U) {
                const uint32_t meta = (static_cast<uint32_t>(em->slotId) << 24U) |
                                      ((em->kind & 0xffU) << 16U) |
                                      (em->reportLen & 0xffffU);
                tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                                     0x0420U, meta, rptCount, rptBytes);
            }
            em->dev->release();
        }
    }
}

void recoverDeviceUsbAfterHostExitLocked(const Tb376fcOtgMmioOps *mmioOps) {
    uint32_t gctl = 0U, gsts = 0U, gusb2 = 0U, hsPhy = 0U;
    (void)readDwc3Reg(mmioOps, TB376FC_OTG_DWC3_GCTL, &gctl);
    (void)readDwc3Reg(mmioOps, TB376FC_OTG_DWC3_GSTS, &gsts);
    (void)readDwc3Reg(mmioOps, TB376FC_OTG_DWC3_GUSB2PHYCFG0, &gusb2);
    (void)readQscratchReg(mmioOps, TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA, &hsPhy);

    // If DWC3 entered Host while VBUS-track had suspended the PHY (SUSPHY == 1),
    // avoid running DCTL.CSFTRST on a suspended PHY clock; Tb376fcDwc3Usb's VBUS FSM will
    // execute dwc3VbusResumeEngine (clear SUSPHY -> 20ms VBUS edge -> initPeripheralRegisters)
    // automatically within <= 250ms when the Linux PC cable is reconnected!
    // Always complete handoff via tb376fc_dwc3_usb_host_exit_recover() so Device polling stays
    // quiesced across DCTL.CSFTRST and serializes against usbPollThreadEntry under gUsbEngineLock.
    const bool phySuspended = (gusb2 & TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY) != 0U;
    const int recRc = tb376fc_dwc3_usb_host_exit_recover(!phySuspended);
    tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_DEV_RECOVER,
                         static_cast<uint32_t>(recRc), gctl, gsts, hsPhy);
    IOLog("[tb376fc-otg] dev_recover rc=%d sus=%u gctl=0x%x gsts=0x%x hs=0x%x\n",
          recRc, phySuspended ? 1U : 0U,
          static_cast<unsigned>(gctl), static_cast<unsigned>(gsts), static_cast<unsigned>(hsPhy));
}

void dispatchDeferredDpEventsUnlocked(const PendingDpAltModeQueue *dpQ) {
    if (!dpQ || dpQ->count == 0U) {
        return;
    }
    Tb376fcDpAltModeNotifyFn cb = __atomic_load_n(&gDpAltModeCb, __ATOMIC_ACQUIRE);
    void *cbCtx = __atomic_load_n(&gDpAltModeCbCtx, __ATOMIC_ACQUIRE);
    if (!cb) {
        return;
    }
    for (uint32_t i = 0U; i < dpQ->count && i < 8U; ++i) {
        // Persist raw 0xFF010016 arrival strictly UNLOCKED (outside gOtgLock!) before DP callback
        tb376fc_dp_altmode_trace_0x16(
            dpQ->raw16[i].rxLen,
            dpQ->raw16[i].rxType,
            dpQ->raw16[i].rxOp,
            dpQ->raw16[i].w12,
            dpQ->raw16[i].w20,
            &dpQ->items[i]);
        cb(cbCtx, &dpQ->items[i]);
    }
}

void sampleAndStepLocked(
    IOLock *lkForUnlock,
    bool allowHostTransitions,
    bool allowSpmiObs,
    PendingPeripheralPlan *outPlan,
    DetachedPeripherals *outDetached,
    PendingDpAltModeQueue *outDpQ) {
    if (outPlan) {
        otgZeroMem(outPlan, sizeof(*outPlan));
    }
    if (outDetached) {
        otgZeroMem(outDetached, sizeof(*outDetached));
    }
    if (outDpQ) {
        otgZeroMem(outDpQ, sizeof(*outDpQ));
    }
    if (!gOtgRt) {
        return;
    }

    Tb376fcOtgGlinkOps glinkOps;
    otgZeroMem(&glinkOps, sizeof(glinkOps));
    glinkOps.muxIsReady = xnuGlinkMuxIsReady;
    glinkOps.glinkOpen  = xnuGlinkOpen;
    glinkOps.glinkSend  = xnuGlinkSend;
    glinkOps.glinkRecv  = xnuGlinkRecv;

    // Release gOtgLock around blocking SPMI Observer & UCSI GLINK sleeps (30-160 ms)
    // so dedicated otgHidPollThread NEVER stalls at 1.0 s boundaries!
    if (lkForUnlock != nullptr) {
        if (!gOtgRt->ucsiBusy) {
            XnuOtgRuntime *rtIo = gOtgRt;
            rtIo->ucsiBusy = true;
            const bool doSpmi = allowSpmiObs && rtIo->mmio.spmiMapped && rtIo->spmiLayout.initialized;
            Tb376fcOtgSpmiLayout spmiLayoutCopy;
            otgZeroMem(&spmiLayoutCopy, sizeof(spmiLayoutCopy));
            XnuOtgMmioCtx spmiMmioCopy;
            otgZeroMem(&spmiMmioCopy, sizeof(spmiMmioCopy));
            if (doSpmi) {
                otgCopyMem(&spmiLayoutCopy, &rtIo->spmiLayout, sizeof(spmiLayoutCopy));
                spmiMmioCopy.spmiCoreVa = rtIo->mmio.spmiCoreVa;
                spmiMmioCopy.spmiObsVa  = rtIo->mmio.spmiObsVa;
                spmiMmioCopy.spmiMapped = rtIo->mmio.spmiMapped;
                otgCopyMem(&rtIo->spmiScratch, &rtIo->lastSpmi, sizeof(rtIo->spmiScratch));
            }
            otgCopyMem(&rtIo->ucsiScratch, &rtIo->ucsi, sizeof(rtIo->ucsiScratch));
            uint16_t lcidCopy = gOtgGlinkLcid;
            const bool devLockedCopy = rtIo->ctrl.deviceModeLocked;

            IOLockUnlock(lkForUnlock);

            if (doSpmi) {
                Tb376fcOtgSpmiOps spmiOps;
                otgZeroMem(&spmiOps, sizeof(spmiOps));
                spmiOps.ctx           = &spmiMmioCopy;
                spmiOps.readCore32    = xnuSpmiReadCore32;
                spmiOps.readObs32     = xnuSpmiReadObs32;
                spmiOps.writeObsCmd32 = xnuSpmiWriteObsCmd32;
                spmiOps.udelay        = xnuOtgUdelay;
                (void)tb376fc_usb_otg_spmi_sample_ro(&spmiOps, &spmiLayoutCopy, &rtIo->spmiScratch);
            }
            gDpDeferQueue = outDpQ;
            (void)tb376fc_usb_otg_ucsi_poll_via_mux(&glinkOps, &lcidCopy, &rtIo->ucsiScratch, devLockedCopy);
            gDpDeferQueue = nullptr;

            IOLockLock(lkForUnlock);
            if (gOtgRt == rtIo) {
                if (doSpmi) {
                    otgCopyMem(&gOtgRt->lastSpmi, &rtIo->spmiScratch, sizeof(gOtgRt->lastSpmi));
                }
                otgCopyMem(&gOtgRt->ucsi, &rtIo->ucsiScratch, sizeof(gOtgRt->ucsi));
                gOtgGlinkLcid = lcidCopy;
                gOtgRt->ucsiBusy = false;
            }
            if (!gOtgRt || __atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) != 0U) {
                return;
            }
        }
    } else if (!gOtgRt->ucsiBusy) {
        if (allowSpmiObs && gOtgRt->mmio.spmiMapped && gOtgRt->spmiLayout.initialized) {
            Tb376fcOtgSpmiOps spmiOps;
            otgZeroMem(&spmiOps, sizeof(spmiOps));
            spmiOps.ctx           = &gOtgRt->mmio;
            spmiOps.readCore32    = xnuSpmiReadCore32;
            spmiOps.readObs32     = xnuSpmiReadObs32;
            spmiOps.writeObsCmd32 = xnuSpmiWriteObsCmd32;
            spmiOps.udelay        = xnuOtgUdelay;
            (void)tb376fc_usb_otg_spmi_sample_ro(&spmiOps, &gOtgRt->spmiLayout, &gOtgRt->lastSpmi);
        }
        gDpDeferQueue = outDpQ;
        (void)tb376fc_usb_otg_ucsi_poll_via_mux(&glinkOps, &gOtgGlinkLcid, &gOtgRt->ucsi, gOtgRt->ctrl.deviceModeLocked);
        gDpDeferQueue = nullptr;
    }

    Tb376fcOtgMmioOps mmioOps;
    buildXnuMmioOps(&gOtgRt->mmio, &mmioOps);

    if (gOtgRt->mmio.dwc3Mapped) {
        (void)tb376fc_usb_otg_dwc3_probe_ro(&mmioOps, &gOtgRt->lastDwc3);
        gOtgRt->lastDwc3.deviceEnumerated =
            (&tb376fc_usb_connected != nullptr) &&
            (__atomic_load_n(&tb376fc_usb_connected, __ATOMIC_ACQUIRE) != 0U);
    }

    /* Pre-UCSI transient SDAM71=0x00 (WCD STANDBY) debounce: while UCSI ConnectorStatus is still
     * initializing and DWC3 Device controller stays actively running, require 3 consecutive
     * STANDBY samples before dropping an active Sink session (eliminates 1-poll boot dip while
     * keeping genuine UCSI detach instant and pre-UCSI unplug detection <= 3s). */
    Tb376fcOtgSpmiSnapshot evalSpmi;
    const Tb376fcOtgSpmiSnapshot *spmiArg = gOtgRt->lastSpmi.valid ? &gOtgRt->lastSpmi : nullptr;
    if (!gOtgRt->ucsi.hasConnectorStatus && spmiArg && !spmiArg->hasSchgTypec && spmiArg->hasSdamUsbMode &&
        (spmiArg->rawSdamUsbMode & 0x07U) == 0U &&
        gOtgRt->lastDwc3.valid && gOtgRt->lastDwc3.deviceCtrlRunning &&
        gOtgRt->ctrl.resolvedAttached && gOtgRt->ctrl.resolvedRole == TB376FC_OTG_ROLE_SINK_UFP &&
        gOtgRt->ctrl.resolvedPolarity != TB376FC_OTG_CC_NONE) {
        gOtgRt->sdamStandbyStreak += 1U;
        if (gOtgRt->sdamStandbyStreak < 3U) {
            otgCopyMem(&evalSpmi, spmiArg, sizeof(evalSpmi));
            evalSpmi.polarity = gOtgRt->ctrl.resolvedPolarity;
            spmiArg = &evalSpmi;
        }
    } else {
        gOtgRt->sdamStandbyStreak = 0U;
    }

    tb376fc_usb_otg_eval_drd_policy(
        &gOtgRt->ctrl,
        spmiArg,
        gOtgRt->ucsi.hasConnectorStatus ? &gOtgRt->ucsi : nullptr,
        gOtgRt->lastDwc3.valid ? &gOtgRt->lastDwc3 : nullptr);

    struct PendingHostTrace {
        bool        valid;
        const char *tag;
        uint32_t    a0;
        uint32_t    a1;
        uint32_t    a2;
    };
    PendingHostTrace hostTrace;
    otgZeroMem(&hostTrace, sizeof(hostTrace));

    if (allowHostTransitions && gOtgRt->mmio.dwc3Mapped && gOtgRt->mmio.dwc3Writable) {
        if (!gOtgRt->ctrl.hostActive && !gOtgRt->ctrl.deviceModeLocked && gOtgRt->ctrl.hostSwapAuthorized) {
            if (allocOtgDma32Locked()) {
                gOtgRt->dmaAllocErrLogged = false;
                __atomic_store_n(&tb376fc_usb_otg_host_active, 1U, __ATOMIC_RELEASE);
                tb376fc_dwc3_usb_host_enter_quiesce();
                uint32_t vbusSrcArg = 0U;
                const bool wantVbusSrc = (PE_parse_boot_argn("tb376fc-usb-otg-vbus-src", &vbusSrcArg, sizeof(vbusSrcArg)) && vbusSrcArg == 1U);
                // Existing SOURCE_DFP role: if ADSP UCSI is ALREADY in SOURCE_DFP and caller didn't
                // request explicit VBUS source override, skip redundant SET_UOR so DP AltMode
                // Type-C docks never experience a PD DR_SWAP / HPD glitch!
                const bool ucsiAlreadyDfp = gOtgRt->ucsi.hasConnectorStatus && gOtgRt->ucsi.connected &&
                                            (gOtgRt->ucsi.role == TB376FC_OTG_ROLE_SOURCE_DFP);
                const int ucsiRc = (ucsiAlreadyDfp && !wantVbusSrc)
                    ? TB376FC_OTG_OK
                    : tb376fc_usb_otg_request_host_role_ucsi(
                          &glinkOps, &gOtgGlinkLcid, &gOtgRt->ucsi, &gOtgRt->ctrl, wantVbusSrc);
                const int entRc = tb376fc_usb_otg_enter_host_mode(&gOtgRt->ctrl, &mmioOps, &gOtgRt->dmaArena);
                if (entRc == TB376FC_OTG_OK) {
                    const int noopRc = tb376fc_usb_otg_xhci_noop(&gOtgRt->ctrl, &mmioOps);
                    if (noopRc != TB376FC_OTG_OK) {
                        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                                             0x0407U, static_cast<uint32_t>(noopRc),
                                             gOtgRt->ctrl.hccParams1,
                                             static_cast<uint32_t>(gOtgRt->dmaArena.physBase >> 12U));
                    }
                    const int enumRc = tb376fc_usb_otg_xhci_enumerate_ports(&gOtgRt->ctrl, &mmioOps);
                    if (enumRc == TB376FC_OTG_ERR_NO_DEVICE) {
                        uint32_t psc0 = 0U, psc1 = 0U;
                        if (gOtgRt->ctrl.maxPorts >= 1U) {
                            (void)readDwc3Reg(&mmioOps, gOtgRt->ctrl.capLength + TB376FC_XHCI_OP_PORTSC(0U), &psc0);
                        }
                        if (gOtgRt->ctrl.maxPorts >= 2U) {
                            (void)readDwc3Reg(&mmioOps, gOtgRt->ctrl.capLength + TB376FC_XHCI_OP_PORTSC(1U), &psc1);
                        }
                        tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_PORT_SPEED,
                                             0U, gOtgRt->ctrl.maxPorts, psc0, psc1);
                    }
                    if (outPlan) {
                        collectPeripheralPlanLocked(&mmioOps, outPlan);
                    }
                    logOtgTelemetryLocked("host_online", gOtgRt->ctrl.resolvedPolarity != TB376FC_OTG_CC_NONE);
                    hostTrace.valid = true;
                    hostTrace.tag   = "ENTER";
                    hostTrace.a0    = static_cast<uint32_t>(ucsiRc);
                    hostTrace.a1    = static_cast<uint32_t>(enumRc);
                    hostTrace.a2    = gOtgRt->ctrl.enumDeviceCount;
                } else {
                    __atomic_store_n(&tb376fc_usb_otg_host_active, 0U, __ATOMIC_RELEASE);
                    (void)tb376fc_dwc3_usb_host_exit_recover(false);
                    hostTrace.valid = true;
                    hostTrace.tag   = "ENTER_ERR";
                    hostTrace.a0    = static_cast<uint32_t>(entRc);
                    hostTrace.a1    = static_cast<uint32_t>(ucsiRc);
                    hostTrace.a2    = gOtgRt->ucsi.lastCci;
                }
            } else if (!gOtgRt->dmaAllocErrLogged) {
                gOtgRt->dmaAllocErrLogged = true;
                tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                                     0x0402U, static_cast<uint32_t>(TB376FC_OTG_ERR_NOMEM),
                                     TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
                IOLog("[tb376fc-otg] ERROR: xHCI 36-bit DMA alloc failed sz=%u\n",
                      static_cast<unsigned>(TB376FC_XHCI_DMA_ARENA_BYTES));
            }
        } else if (gOtgRt->ctrl.hostActive && !gOtgRt->ctrl.deviceModeLocked && gOtgRt->ctrl.hostSwapAuthorized) {
            // Poll active Hubs & Root Hub for dynamic hot-unplug and downstream hot-plug!
            uint32_t hubAddedMask = 0U, hubRemovedMask = 0U;
            (void)tb376fc_usb_otg_xhci_poll_hub_changes(&gOtgRt->ctrl, &mmioOps, &hubAddedMask, &hubRemovedMask);
            if (hubRemovedMask != 0U && outDetached) {
                detachMaskedPeripheralsLocked(hubRemovedMask, outDetached);
            }

            // Periodic Root Hub re-enumeration while hostActive so delayed VBUS wake / hot-plugged devices enumerate!
            bool needReenum = (gOtgRt->ctrl.enumDeviceCount == 0U) || gOtgRt->ctrl.rootPortChangePending;
            if (!needReenum && gOtgRt->ctrl.enumDeviceCount < gOtgRt->ctrl.maxSlots) {
                for (uint32_t p = 0U; p < gOtgRt->ctrl.maxPorts; ++p) {
                    bool portActive = false;
                    for (uint32_t d = 0U; d < TB376FC_XHCI_MAX_SLOTS; ++d) {
                        if (gOtgRt->ctrl.devices[d].valid &&
                            gOtgRt->ctrl.devices[d].portNum == static_cast<uint8_t>(p + 1U) &&
                            gOtgRt->ctrl.devices[d].parentSlotId == 0U) {
                            portActive = true;
                            break;
                        }
                    }
                    if (portActive) {
                        continue;
                    }
                    uint32_t psc = 0U;
                    if (xnuDwc3Read32(&gOtgRt->mmio,
                                      TB376FC_OTG_DWC3_BASE_PA + gOtgRt->ctrl.capLength + TB376FC_XHCI_OP_PORTSC(p),
                                      &psc) == 0 &&
                        (psc & TB376FC_XHCI_PORTSC_CCS) != 0U) {
                        needReenum = true;
                        break;
                    }
                }
            }
            const uint32_t prevDevs = gOtgRt->ctrl.enumDeviceCount;
            int enumRc = TB376FC_OTG_OK;
            if (needReenum) {
                enumRc = tb376fc_usb_otg_xhci_enumerate_ports(&gOtgRt->ctrl, &mmioOps);
            }
            if (hubAddedMask != 0U || gOtgRt->ctrl.enumDeviceCount > prevDevs) {
                gOtgRt->peripheralsPublished = false;
                if (outPlan) {
                    collectPeripheralPlanLocked(&mmioOps, outPlan);
                }
                hostTrace.valid = true;
                hostTrace.tag   = "REENUM";
                hostTrace.a0    = static_cast<uint32_t>(enumRc);
                hostTrace.a1    = prevDevs;
                hostTrace.a2    = gOtgRt->ctrl.enumDeviceCount;
            }
        } else if (gOtgRt->ctrl.hostActive && (gOtgRt->ctrl.deviceModeLocked || !gOtgRt->ctrl.hostSwapAuthorized)) {
            if (outDetached) {
                detachPeripheralsLocked(outDetached);
            }
            const int exRc = tb376fc_usb_otg_exit_host_mode(&gOtgRt->ctrl, &mmioOps);
            // Keep pre-allocated 64 KiB 36-bit xHCI DMA arena cached across Host cycles so
            // memory fragmentation hours after boot never fails a Dock replug (freed on stop()).
            recoverDeviceUsbAfterHostExitLocked(&mmioOps);
            logOtgTelemetryLocked("host_teardown", gOtgRt->ctrl.resolvedPolarity != TB376FC_OTG_CC_NONE);
            hostTrace.valid = true;
            hostTrace.tag   = "EXIT";
            hostTrace.a0    = static_cast<uint32_t>(exRc);
            hostTrace.a1    = static_cast<uint32_t>(gOtgRt->ctrl.resolvedRole);
            hostTrace.a2    = gOtgRt->ctrl.enumDeviceCount;
        } else if (!gOtgRt->ctrl.hostSwapAuthorized) {
            gOtgRt->dmaAllocErrLogged = false;
        }
    }

    syncGlobalsAndServiceLocked();
    if (hostTrace.valid) {
        // Stash latest host trace for unlocked persistent write in otgPollThread
        gOtgRt->pendingHostTraceTag = hostTrace.tag;
        gOtgRt->pendingHostTraceA0  = hostTrace.a0;
        gOtgRt->pendingHostTraceA1  = hostTrace.a1;
        gOtgRt->pendingHostTraceA2  = hostTrace.a2;
        gOtgRt->hasPendingHostTrace = true;
    }
}

static bool gOtgAllowWritableMap = false;
static bool gOtgAllowSpmiObs     = true;
static uint32_t gOtgWakeToken    = 0U;
static uint32_t gOtgWakePending  = 0U;

void flushPendingHostTraceUnlocked(IOLock *lk) {
    if (!lk) {
        return;
    }
    const char *tag = nullptr;
    uint32_t a0 = 0U, a1 = 0U, a2 = 0U;
    IOLockLock(lk);
    if (gOtgRt && gOtgRt->hasPendingHostTrace) {
        tag = gOtgRt->pendingHostTraceTag;
        a0  = gOtgRt->pendingHostTraceA0;
        a1  = gOtgRt->pendingHostTraceA1;
        a2  = gOtgRt->pendingHostTraceA2;
        gOtgRt->hasPendingHostTrace = false;
        gOtgRt->pendingHostTraceTag = nullptr;
    }
    IOLockUnlock(lk);
    if (tag) {
        tb376fc_dp_altmode_trace_otg_host(tag, a0, a1, a2);
    }
}

void otgHidPollThread(void *arg, wait_result_t) {
    XnuOtgRuntime *rt = static_cast<XnuOtgRuntime *>(arg);
    IOLock *lk = gOtgLock;
    while (rt && lk && __atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U) {
        IOLockLock(lk);
        if (__atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) != 0U) {
            IOLockUnlock(lk);
            break;
        }
        const bool hidActive = (gOtgRt == rt) && rt->ctrl.hostActive && (rt->activeHidCount > 0U);
        if (!hidActive) {
            // 0 timer wakeups & 0 xHCI accesses when no USB HID device is attached!
            __atomic_store_n(&rt->hidWakePending, 0U, __ATOMIC_RELEASE);
            (void)IOLockSleep(lk, &rt->hidWakeToken, THREAD_UNINT);
            IOLockUnlock(lk);
            continue;
        }
        IOLockUnlock(lk);

        const bool panelPowered = (&tb376fc_display_panel_powered != nullptr)
            ? (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U)
            : true;

        if (panelPowered) {
            pollAttachedHidUnlocked(lk);
            if (__atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U) {
                IOSleep(TB376FC_OTG_HID_AWAKE_POLL_MS);
            }
        } else {
            // S2Idle suspend: sleep cleanly for TB376FC_OTG_HID_S2IDLE_POLL_MS (100 ms) via
            // interruptible IOLockSleepDeadline so display wake resumes 250 Hz immediately
            // without polling at 250 Hz or waking xHCI unnecessarily during S2Idle!
            AbsoluteTime dl = 0ULL;
            clock_interval_to_deadline(TB376FC_OTG_HID_S2IDLE_POLL_MS, kMillisecondScale, &dl);
            IOLockLock(lk);
            const bool stillS2Idle = (&tb376fc_display_panel_powered != nullptr)
                ? (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) == 0U)
                : false;
            if (__atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U &&
                stillS2Idle && (gOtgRt == rt) && rt->ctrl.hostActive && (rt->activeHidCount > 0U) &&
                __atomic_exchange_n(&rt->hidWakePending, 0U, __ATOMIC_ACQ_REL) == 0U) {
                (void)IOLockSleepDeadline(lk, &rt->hidWakeToken, dl, THREAD_UNINT);
                __atomic_store_n(&rt->hidWakePending, 0U, __ATOMIC_RELEASE);
            }
            IOLockUnlock(lk);
            if (__atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U) {
                pollAttachedHidUnlocked(lk);
            }
        }
    }
    if (rt) {
        __atomic_store_n(&rt->hidThreadExited, 1U, __ATOMIC_RELEASE);
    }
    thread_terminate(current_thread());
}

void otgPollThread(void *, wait_result_t) {
    /* Deferred per-block hardware init strictly inside worker AFTER USB console is live */
    IOLock *lk = gOtgLock;
    const uint32_t initLocked = (gOtgRt && !gOtgRt->ctrl.deviceModeLocked) ? 0U : 1U;
    IOLog("[tb376fc-otg] init step=meta locked=%u\n", static_cast<unsigned>(initLocked));
    IOSleep(100U);

    if (lk && __atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U) {
        const bool regOk = tb376fc_usb_otg_ensure_registered();
        Tb376fcUsbOtgService *svcToReg = nullptr;
        IOLockLock(lk);
        if (!gOtgService && regOk) {
            Tb376fcUsbOtgService *svc = OSTypeAlloc(Tb376fcUsbOtgService);
            if (svc) {
                IOService *parent = IOService::getResourceService();
                if (!parent) parent = IOService::getPlatform();
                if (!parent) parent = IOService::getServiceRoot();
                if (svc->init() && parent && svc->attach(parent)) {
                    if (svc->start(parent)) {
                        gOtgService = svc;
                        svcToReg = svc;
                        svcToReg->retain();
                    } else {
                        svc->detach(parent);
                        svc->release();
                    }
                } else {
                    svc->release();
                }
            }
        }
        IOLockUnlock(lk);
        if (svcToReg) {
            svcToReg->registerService();
            svcToReg->release();
        }
    }

    IOLog("[tb376fc-otg] init step=mmio_map wr=%u spmi=%u\n",
          gOtgAllowWritableMap ? 1U : 0U, gOtgAllowSpmiObs ? 1U : 0U);
    IOSleep(100U);

    bool spmiReady = false;
    bool dmaPreallocOk = false;
    uint64_t dmaPreallocPa = 0ULL;
    if (lk && __atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U) {
        IOLockLock(lk);
        if (gOtgRt) {
            mapOtgMmioLocked(&gOtgRt->mmio, gOtgAllowWritableMap);
            tb376fc_usb_otg_set_qscratch_enabled(&gOtgRt->ctrl, gOtgRt->mmio.qscratchMapped);
            spmiReady = gOtgRt->mmio.spmiMapped;
            if (gOtgAllowWritableMap) {
                // Pre-allocate 64 KiB 36-bit xHCI DMA arena once at boot while RAM is unfragmented.
                dmaPreallocOk = allocOtgDma32Locked();
                dmaPreallocPa = dmaPreallocOk ? gOtgRt->dmaArena.physBase : 0ULL;
            }
        }
        IOLockUnlock(lk);
    }
    if (gOtgAllowWritableMap && __atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U) {
        IOLog("[tb376fc-otg] dma_prealloc ok=%u pa=0x%llx sz=%u\n",
              dmaPreallocOk ? 1U : 0U,
              static_cast<unsigned long long>(dmaPreallocPa),
              static_cast<unsigned>(TB376FC_XHCI_DMA_ARENA_BYTES));
        if (!dmaPreallocOk) {
            tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_ERR,
                                 0x0402U, static_cast<uint32_t>(TB376FC_OTG_ERR_NOMEM),
                                 TB376FC_XHCI_DMA_ARENA_BYTES, 1U);
        }
    }

    if (lk && spmiReady && __atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U) {
        IOLog("[tb376fc-otg] init step=spmi_core_ro\n");
        IOSleep(100U);
        int sdam = -1, typec = -1, usb = -1, rep = -1;
        IOLockLock(lk);
        if (gOtgRt) {
            Tb376fcOtgSpmiOps spmiOps;
            otgZeroMem(&spmiOps, sizeof(spmiOps));
            spmiOps.ctx           = &gOtgRt->mmio;
            spmiOps.readCore32    = xnuSpmiReadCore32;
            spmiOps.readObs32     = xnuSpmiReadObs32;
            spmiOps.writeObsCmd32 = xnuSpmiWriteObsCmd32;
            spmiOps.udelay        = xnuOtgUdelay;
            (void)tb376fc_usb_otg_spmi_init(&spmiOps, &gOtgRt->spmiLayout);
            sdam  = static_cast<int>(gOtgRt->spmiLayout.apidSdam71);
            typec = static_cast<int>(gOtgRt->spmiLayout.apidSchgTypec);
            usb   = static_cast<int>(gOtgRt->spmiLayout.apidSchgUsb);
            rep   = static_cast<int>(gOtgRt->spmiLayout.apidEusb2Rep);
            if (gOtgAllowWritableMap) {
                mapEusb2RepeaterChnlLocked(&gOtgRt->mmio, &gOtgRt->spmiLayout);
            }
            tb376fc_usb_otg_set_repeater_ops(&gOtgRt->ctrl, xnuEusb2RepeaterRw, gOtgRt, gOtgRt->spmiLayout.apidEusb2Rep);
        }
        IOLockUnlock(lk);
        IOLog("[tb376fc-otg] init step=spmi_obs sdam=%d typec=%d usb=%d rep=%d\n", sdam, typec, usb, rep);
        IOSleep(100U);
    }

    bool gate3cEmitted = false;
    bool ucsiPanReadyLogged = false;
    Tb376fcOtgCcRole lastRole = TB376FC_OTG_ROLE_NONE;
    Tb376fcOtgCcPolarity lastPol = TB376FC_OTG_CC_NONE;
    bool lastHost = false;
    uint32_t pollIter = 0U;
    struct UcsiTraceSnap {
        bool valid;
        bool conn;
        uint32_t role;
        uint32_t pol;
        bool vbus;
        bool alt;
        bool panAck;
        uint32_t sdamMode;
    };
    UcsiTraceSnap lastUcsiTrace = { false, false, 0U, 0U, false, false, false, 0U };
    uint32_t ucsiChgTraceCount = 0U;

    if (lk && __atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U) {
        // Launch DP Alt-Mode extra archive (inert no-op when tb376fc-dp=0 or unlinked)
        // BEFORE initial 0x800c PAN_EN/poll so DP callback receives the very first HPD event!
        (void)tb376fc_dp_altmode_start();

        PendingPeripheralPlan initPlan;
        DetachedPeripherals initDet;
        PendingDpAltModeQueue initDpQ;
        otgZeroMem(&initPlan, sizeof(initPlan));
        otgZeroMem(&initDet, sizeof(initDet));
        otgZeroMem(&initDpQ, sizeof(initDpQ));
        IOLockLock(lk);
        if (gOtgRt) {
            sampleAndStepLocked(lk, gOtgAllowWritableMap, gOtgAllowSpmiObs, &initPlan, &initDet, &initDpQ);
            IOLog("[tb376fc-otg] diag usb_rt=0x%02x sdam=0x%02x ucsi=%u ne=%u conn=%u pan=%u/%u ack=%u\n",
                  static_cast<unsigned>(gOtgRt->lastSpmi.rawUsbRtSts),
                  static_cast<unsigned>(gOtgRt->lastSpmi.rawSdamUsbMode),
                  gOtgRt->ucsi.hasConnectorStatus ? 1U : 0U,
                  gOtgRt->ucsi.notificationEnableSet ? 1U : 0U,
                  gOtgRt->ucsi.connected ? 1U : 0U,
                  gOtgRt->ucsi.altmodePanEnabled ? 1U : 0U,
                  gOtgRt->ucsi.altmodePanAcked ? 1U : 0U,
                  static_cast<unsigned>(gOtgRt->ucsi.altmodePanAckCount));
            if (gOtgRt->ucsi.notificationEnableSet && gOtgRt->ucsi.altmodePanAcked) {
                ucsiPanReadyLogged = true;
            }
            const bool haveCc = (gOtgRt->ctrl.resolvedPolarity != TB376FC_OTG_CC_NONE);
            logOtgTelemetryLocked("start", haveCc);
            tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_CC_ROLE,
                                 static_cast<uint32_t>(gOtgRt->ctrl.resolvedRole),
                                 static_cast<uint32_t>(gOtgRt->ctrl.resolvedPolarity),
                                 gOtgRt->ctrl.resolvedVbusPresent ? 5000U : 0U,
                                 (gOtgRt->ctrl.deviceModeLocked ? 1U : 0U) | (gOtgRt->ctrl.hostActive ? 2U : 0U));
            if (haveCc) gate3cEmitted = true;
            lastRole = gOtgRt->ctrl.resolvedRole;
            lastPol  = gOtgRt->ctrl.resolvedPolarity;
            lastHost = gOtgRt->ctrl.hostActive;
            lastUcsiTrace.valid    = true;
            lastUcsiTrace.conn     = gOtgRt->ucsi.connected;
            lastUcsiTrace.role     = static_cast<uint32_t>(gOtgRt->ctrl.resolvedRole);
            lastUcsiTrace.pol      = static_cast<uint32_t>(gOtgRt->ctrl.resolvedPolarity);
            lastUcsiTrace.vbus     = gOtgRt->ctrl.resolvedVbusPresent;
            lastUcsiTrace.alt      = gOtgRt->ucsi.partnerSupportsAltMode;
            lastUcsiTrace.panAck   = gOtgRt->ucsi.altmodePanAcked;
            lastUcsiTrace.sdamMode = static_cast<uint32_t>(gOtgRt->lastSpmi.rawSdamUsbMode & 0x07U);
            tb376fc_usb_otg_status = TB376FC_OTG_OK;
        }
        IOLockUnlock(lk);
        flushPendingHostTraceUnlocked(lk);
        dispatchDeferredDpEventsUnlocked(&initDpQ);
        terminatePeripheralsUnlocked(&initDet);
        publishPeripheralsUnlocked(lk, &initPlan);
    }

    while (__atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U) {
        uint32_t basePollMs  = 1000U;
        bool hostActiveNow   = false;
        bool hidPollActive   = false;
        bool hidThreadActive = false;
        if (lk) {
            IOLockLock(lk);
            if (gOtgRt) {
                if (gOtgRt->ctrl.bootCfg.pollMs >= 200U) {
                    basePollMs = gOtgRt->ctrl.bootCfg.pollMs;
                }
                hostActiveNow   = gOtgRt->ctrl.hostActive;
                hidPollActive   = hostActiveNow && (gOtgRt->activeHidCount > 0U);
                hidThreadActive = gOtgRt->hidThreadRunning;
            }
            IOLockUnlock(lk);
        }
        // S2Idle 0 Hz park / HID thread: dedicated otgHidPollThread owns HID polling when running;
        // when idle in S2Idle (panel off, no active OTG host/HID, no external DP active),
        // otgPollThread parks indefinitely via IOLockSleep (0 Hz, 0 ADSP GLINK/RPMh bounces),
        // waking immediately via tb376fc_usb_otg_notify_wake() on display wake, SmartBattery
        // USB plug/unplug edge, or stop!
        const bool panelPowered = (&tb376fc_display_panel_powered != nullptr)
            ? (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U)
            : true;
        const bool inlineHidFallback = hidPollActive && !hidThreadActive;
        const uint32_t periodMs = tb376fc_usb_otg_compute_poll_interval_ms(
            basePollMs, panelPowered, hostActiveNow, inlineHidFallback);

        if (inlineHidFallback) {
            const uint32_t hidSliceMs = panelPowered ? TB376FC_OTG_HID_AWAKE_POLL_MS : TB376FC_OTG_HID_S2IDLE_POLL_MS;
            const uint32_t hidLoopMs  = panelPowered ? basePollMs : TB376FC_OTG_HOST_S2IDLE_POLL_MS;
            uint32_t slept = 0U;
            while (slept < hidLoopMs && __atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U) {
                const uint32_t rem = hidLoopMs - slept;
                const uint32_t slice = (rem > hidSliceMs) ? hidSliceMs : rem;
                IOSleep(slice);
                slept += slice;
                if (__atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U) {
                    pollAttachedHidUnlocked(lk);
                }
                if (!panelPowered && (&tb376fc_display_panel_powered != nullptr) &&
                    __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U) {
                    break;
                }
            }
        } else if (lk) {
            IOLockLock(lk);
            const bool hasPanelSym = (&tb376fc_display_panel_powered != nullptr);
            const bool panelOnLocked = hasPanelSym
                ? (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U)
                : true;
            const bool hostActLocked = (gOtgRt != nullptr) && gOtgRt->ctrl.hostActive;
            const bool hidActLocked  = hostActLocked && (gOtgRt->activeHidCount > 0U);
            const bool dpExtLocked   = (tb376fc_dp_ext_is_active() != 0U);
            const bool indefSleep = tb376fc_usb_otg_should_sleep_indefinitely(
                hasPanelSym, panelOnLocked, hostActLocked, hidActLocked, dpExtLocked);
            const bool skipBecauseWoke = (!panelPowered && panelOnLocked);
            if (__atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U &&
                __atomic_exchange_n(&gOtgWakePending, 0U, __ATOMIC_ACQ_REL) == 0U &&
                !skipBecauseWoke) {
                if (indefSleep) {
                    (void)IOLockSleep(lk, &gOtgWakeToken, THREAD_UNINT);
                } else {
                    AbsoluteTime dl = 0ULL;
                    clock_interval_to_deadline(periodMs, kMillisecondScale, &dl);
                    (void)IOLockSleepDeadline(lk, &gOtgWakeToken, dl, THREAD_UNINT);
                }
                __atomic_store_n(&gOtgWakePending, 0U, __ATOMIC_RELEASE);
            }
            IOLockUnlock(lk);
        } else {
            IOSleep(periodMs);
        }
        if (__atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) != 0U) {
            break;
        }
        ++pollIter;
        if (lk) {
            PendingPeripheralPlan stepPlan;
            DetachedPeripherals stepDet;
            PendingDpAltModeQueue stepDpQ;
            otgZeroMem(&stepPlan, sizeof(stepPlan));
            otgZeroMem(&stepDet, sizeof(stepDet));
            otgZeroMem(&stepDpQ, sizeof(stepDpQ));
            bool emitUcsiChg = false;
            uint32_t ucsiChgSeq = 0U;
            UcsiTraceSnap ucsiSnap = { false, false, 0U, 0U, false, false, false, 0U };
            IOLockLock(lk);
            if (gOtgRt && __atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) == 0U) {
                sampleAndStepLocked(lk, gOtgRt->ctrl.bootCfg.usbOtgOptIn && gOtgAllowWritableMap,
                                    gOtgAllowSpmiObs, &stepPlan, &stepDet, &stepDpQ);
                if (!ucsiPanReadyLogged && gOtgRt->ucsi.notificationEnableSet && gOtgRt->ucsi.altmodePanAcked) {
                    ucsiPanReadyLogged = true;
                    IOLog("[tb376fc-otg] ucsi_pan_ready lcid=%u ver=0x%x ne=0x%x conn=%u pan_ack=%u\n",
                          static_cast<unsigned>(gOtgGlinkLcid),
                          static_cast<unsigned>(gOtgRt->ucsi.ucsiVersionBcd),
                          static_cast<unsigned>(gOtgRt->ucsi.notificationEnableMask),
                          gOtgRt->ucsi.connected ? 1U : 0U,
                          static_cast<unsigned>(gOtgRt->ucsi.altmodePanAckCount));
                }
                const bool haveCc = (gOtgRt->ctrl.resolvedPolarity != TB376FC_OTG_CC_NONE);
                const bool changed = (gOtgRt->ctrl.resolvedRole != lastRole ||
                                      gOtgRt->ctrl.resolvedPolarity != lastPol ||
                                      gOtgRt->ctrl.hostActive != lastHost);
                const bool emitNow = (!gate3cEmitted && (haveCc || pollIter == 15U));
                if (changed || emitNow) {
                    lastRole = gOtgRt->ctrl.resolvedRole;
                    lastPol  = gOtgRt->ctrl.resolvedPolarity;
                    lastHost = gOtgRt->ctrl.hostActive;
                    logOtgTelemetryLocked("update", emitNow || haveCc);
                    tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_CC_ROLE,
                                         static_cast<uint32_t>(lastRole),
                                         static_cast<uint32_t>(lastPol),
                                         gOtgRt->ctrl.resolvedVbusPresent ? 5000U : 0U,
                                         (gOtgRt->ctrl.deviceModeLocked ? 1U : 0U) | (lastHost ? 2U : 0U));
                    if (emitNow || haveCc) gate3cEmitted = true;
                }
                const UcsiTraceSnap curUcsi = {
                    true,
                    gOtgRt->ucsi.connected,
                    static_cast<uint32_t>(gOtgRt->ctrl.resolvedRole),
                    static_cast<uint32_t>(gOtgRt->ctrl.resolvedPolarity),
                    gOtgRt->ctrl.resolvedVbusPresent,
                    gOtgRt->ucsi.partnerSupportsAltMode,
                    gOtgRt->ucsi.altmodePanAcked,
                    static_cast<uint32_t>(gOtgRt->lastSpmi.rawSdamUsbMode & 0x07U)
                };
                const bool ucsiStateChanged = !lastUcsiTrace.valid ||
                    curUcsi.conn != lastUcsiTrace.conn ||
                    curUcsi.role != lastUcsiTrace.role ||
                    curUcsi.pol != lastUcsiTrace.pol ||
                    curUcsi.vbus != lastUcsiTrace.vbus ||
                    curUcsi.alt != lastUcsiTrace.alt ||
                    curUcsi.panAck != lastUcsiTrace.panAck ||
                    curUcsi.sdamMode != lastUcsiTrace.sdamMode;
                if (ucsiStateChanged && ucsiChgTraceCount < 24U) {
                    lastUcsiTrace = curUcsi;
                    ucsiChgTraceCount += 1U;
                    ucsiSnap = curUcsi;
                    ucsiChgSeq = ucsiChgTraceCount;
                    emitUcsiChg = true;
                }
            }
            IOLockUnlock(lk);
            flushPendingHostTraceUnlocked(lk);
            if (emitUcsiChg) {
                tb376fc_dp_altmode_trace_ucsi_chg(
                    ucsiChgSeq, ucsiSnap.conn, ucsiSnap.role, ucsiSnap.pol,
                    ucsiSnap.vbus, ucsiSnap.alt, ucsiSnap.panAck, ucsiSnap.sdamMode);
            }
            dispatchDeferredDpEventsUnlocked(&stepDpQ);
            terminatePeripheralsUnlocked(&stepDet);
            publishPeripheralsUnlocked(lk, &stepPlan);
        }
    }
    __atomic_store_n(&gOtgThreadExited, 1U, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

} // namespace

bool Tb376fcUsbOtgService::start(IOService *provider) {
    if (!IOService::start(provider)) {
        return false;
    }
    setProperty("TB376FCController", "SM8735P-DWC3-OTG");
    return true;
}

void Tb376fcUsbOtgService::stop(IOService *provider) {
    IOService::stop(provider);
}

void Tb376fcUsbOtgService::free(void) {
    IOService::free();
}

void Tb376fcUsbOtgService::publishOtgProperties(
    const Tb376fcOtgController *ctrl,
    const Tb376fcOtgUcsiState *ucsi,
    const Tb376fcOtgDwc3RoSnapshot *dwc3) {
    if (!ctrl) {
        return;
    }
    setProperty("TypeCRole", roleToStr(ctrl->resolvedRole));
    setProperty("TypeCOrientation", polarityToStr(ctrl->resolvedPolarity));
    setProperty("TypeCVbusPresent", ctrl->resolvedVbusPresent);
    setProperty("Dwc3Mode", dwc3ModeToStr(dwc3, ctrl->hostActive));
    setProperty("DeviceModeLocked", ctrl->deviceModeLocked);
    setProperty("UcsiVersion", static_cast<uint64_t>(ucsi ? ucsi->ucsiVersionBcd : 0U), 32U);
    setProperty("AltModePanEnabled", ucsi ? ucsi->altmodePanEnabled : false);
    setProperty("DpPinAssignment", static_cast<uint64_t>(ucsi ? ucsi->dpPinAssignment : 0U), 32U);
    setProperty("DpHpdState", ucsi ? ucsi->dpHpdState : false);
    setProperty("XhciCapVersion", static_cast<uint64_t>(ctrl->hciVersion), 32U);
    setProperty("XhciAttachedDevices", static_cast<uint64_t>(ctrl->enumDeviceCount), 32U);
}

#ifdef TB376FC_WITH_IOBLOCKSTORAGE_ABI
bool Tb376fcUsbMscBlockDevice::initWithMsc(
    uint32_t devIndex,
    uint8_t slotId,
    const Tb376fcOtgMscInfo *info,
    bool readOnly) {
    if (!IOBlockStorageDevice::init(nullptr) || !info ||
        !tb376fc_usb_otg_msc_block_size_supported(info->blockSize) ||
        info->lastLba == UINT32_MAX || devIndex >= TB376FC_XHCI_MAX_SLOTS) {
        return false;
    }
    ioLock_ = IOLockAlloc();
    if (!ioLock_) {
        return false;
    }
    ioBounce_ = static_cast<uint8_t *>(IOMallocData(TB376FC_USB_MSC_BOT_MAX_CHUNK));
    if (!ioBounce_) {
        IOLockFree(ioLock_);
        ioLock_ = nullptr;
        return false;
    }
    otgZeroMem(ioBounce_, TB376FC_USB_MSC_BOT_MAX_CHUNK);
    devIndex_   = devIndex;
    slotId_     = slotId;
    blockSize_  = info->blockSize;
    blockCount_ = static_cast<uint64_t>(info->lastLba) + 1ULL;
    readOnly_   = readOnly;
    online_     = true;
    copyTrimmedAscii(vendor_, sizeof(vendor_), info->vendor, "USB");
    copyTrimmedAscii(product_, sizeof(product_), info->product, "USB Mass Storage");
    copyTrimmedAscii(revision_, sizeof(revision_), info->revision, "1.0");
    return true;
}

void Tb376fcUsbMscBlockDevice::markOffline(void) {
    __atomic_store_n(&online_, false, __ATOMIC_RELEASE);
}

bool Tb376fcUsbMscBlockDevice::start(IOService *provider) {
    if (!IOBlockStorageDevice::start(provider)) {
        return false;
    }
    OSDictionary *proto = OSDictionary::withCapacity(2U);
    OSString *icType    = OSString::withCString(kIOPropertyPhysicalInterconnectTypeUSB);
    OSString *icLoc     = OSString::withCString(kIOPropertyExternalKey);
    if (proto && icType && icLoc) {
        proto->setObject(kIOPropertyPhysicalInterconnectTypeKey, icType);
        proto->setObject(kIOPropertyPhysicalInterconnectLocationKey, icLoc);
        setProperty(kIOPropertyProtocolCharacteristicsKey, proto);
    }
    OSSafeReleaseNULL(icLoc);
    OSSafeReleaseNULL(icType);
    OSSafeReleaseNULL(proto);

    OSDictionary *devChars = OSDictionary::withCapacity(4U);
    OSString *med = OSString::withCString(kIOPropertyMediumTypeSolidStateKey);
    OSString *vnd = OSString::withCString(vendor_);
    OSString *prd = OSString::withCString(product_);
    OSString *rev = OSString::withCString(revision_);
    if (devChars && med && vnd && prd && rev) {
        devChars->setObject(kIOPropertyMediumTypeKey, med);
        devChars->setObject(kIOPropertyVendorNameKey, vnd);
        devChars->setObject(kIOPropertyProductNameKey, prd);
        devChars->setObject(kIOPropertyProductRevisionLevelKey, rev);
        setProperty(kIOPropertyDeviceCharacteristicsKey, devChars);
    }
    OSSafeReleaseNULL(rev);
    OSSafeReleaseNULL(prd);
    OSSafeReleaseNULL(vnd);
    OSSafeReleaseNULL(med);
    OSSafeReleaseNULL(devChars);
    return true;
}

void Tb376fcUsbMscBlockDevice::stop(IOService *provider) {
    markOffline();
    IOBlockStorageDevice::stop(provider);
}

void Tb376fcUsbMscBlockDevice::free(void) {
    markOffline();
    if (ioBounce_) {
        IOFreeData(ioBounce_, TB376FC_USB_MSC_BOT_MAX_CHUNK);
        ioBounce_ = nullptr;
    }
    if (ioLock_) {
        IOLockFree(ioLock_);
        ioLock_ = nullptr;
    }
    IOBlockStorageDevice::free();
}

IOReturn Tb376fcUsbMscBlockDevice::doEjectMedia(void) {
    markOffline();
    return kIOReturnSuccess;
}

IOReturn Tb376fcUsbMscBlockDevice::doFormatMedia(UInt64) {
    return readOnly_ ? kIOReturnNotWritable : kIOReturnUnsupported;
}

UInt32 Tb376fcUsbMscBlockDevice::doGetFormatCapacities(UInt64 *, UInt32) const {
    return 0U;
}

char *Tb376fcUsbMscBlockDevice::getVendorString(void) { return vendor_; }
char *Tb376fcUsbMscBlockDevice::getProductString(void) { return product_; }
char *Tb376fcUsbMscBlockDevice::getRevisionString(void) { return revision_; }
char *Tb376fcUsbMscBlockDevice::getAdditionalDeviceInfoString(void) {
    return const_cast<char *>("TB376FC USB-C OTG Mass Storage");
}

IOReturn Tb376fcUsbMscBlockDevice::reportBlockSize(UInt64 *blockSize) {
    if (!blockSize) return kIOReturnBadArgument;
    *blockSize = blockSize_;
    return kIOReturnSuccess;
}

IOReturn Tb376fcUsbMscBlockDevice::reportEjectability(bool *isEjectable) {
    if (!isEjectable) return kIOReturnBadArgument;
    *isEjectable = true;
    return kIOReturnSuccess;
}

IOReturn Tb376fcUsbMscBlockDevice::reportMaxValidBlock(UInt64 *maxBlock) {
    if (!maxBlock || blockCount_ == 0ULL) return kIOReturnBadArgument;
    *maxBlock = blockCount_ - 1ULL;
    return kIOReturnSuccess;
}

IOReturn Tb376fcUsbMscBlockDevice::reportMediaState(bool *mediaPresent, bool *changedState) {
    if (!mediaPresent) return kIOReturnBadArgument;
    const bool present = __atomic_load_n(&online_, __ATOMIC_ACQUIRE) &&
                         (__atomic_load_n(&tb376fc_usb_otg_host_active, __ATOMIC_ACQUIRE) != 0U);
    *mediaPresent = present;
    if (changedState) *changedState = false;
    return kIOReturnSuccess;
}

IOReturn Tb376fcUsbMscBlockDevice::reportRemovability(bool *isRemovable) {
    if (!isRemovable) return kIOReturnBadArgument;
    *isRemovable = true;
    return kIOReturnSuccess;
}

IOReturn Tb376fcUsbMscBlockDevice::reportWriteProtection(bool *isWriteProtected) {
    if (!isWriteProtected) return kIOReturnBadArgument;
    *isWriteProtected = readOnly_;
    return kIOReturnSuccess;
}

IOReturn Tb376fcUsbMscBlockDevice::doSynchronizeCache(void) {
    if (!__atomic_load_n(&online_, __ATOMIC_ACQUIRE) || !gOtgLock) {
        return kIOReturnNotReady;
    }
    if (readOnly_) {
        return kIOReturnSuccess;
    }
    retain();
    IOLockLock(gOtgLock);
    int rc = TB376FC_OTG_ERR_NOT_READY;
    if (__atomic_load_n(&online_, __ATOMIC_ACQUIRE) &&
        gOtgRt && gOtgRt->ctrl.hostActive && gOtgRt->mmio.dwc3Mapped && gOtgRt->mmio.dwc3Writable &&
        devIndex_ < TB376FC_XHCI_MAX_SLOTS && gOtgRt->ctrl.devices[devIndex_].valid &&
        gOtgRt->ctrl.devices[devIndex_].slotId == slotId_) {
        Tb376fcOtgMmioOps mmioOps;
        buildXnuMmioOps(&gOtgRt->mmio, &mmioOps);
        rc = tb376fc_usb_otg_xhci_msc_sync10(&gOtgRt->ctrl, &mmioOps, devIndex_);
    }
    IOLockUnlock(gOtgLock);
    release();
    if (rc == TB376FC_OTG_OK) {
        return kIOReturnSuccess;
    }
    return (rc == TB376FC_OTG_ERR_NOT_READY) ? kIOReturnNotReady : kIOReturnIOError;
}

IOReturn Tb376fcUsbMscBlockDevice::doSynchronize(UInt64, UInt64, IOOptionBits) {
    return doSynchronizeCache();
}

IOReturn Tb376fcUsbMscBlockDevice::getWriteCacheState(bool *enabled) {
    if (!enabled) return kIOReturnBadArgument;
    *enabled = false;
    return kIOReturnSuccess;
}

IOReturn Tb376fcUsbMscBlockDevice::setWriteCacheState(bool) {
    return kIOReturnUnsupported;
}

IOReturn Tb376fcUsbMscBlockDevice::doAsyncReadWrite(
    IOMemoryDescriptor *buffer,
    UInt64 block,
    UInt64 nblks,
    IOStorageAttributes *,
    IOStorageCompletion *completion) {
    if (!buffer || !completion || !completion->action || nblks == 0ULL || blockSize_ == 0U ||
        block >= blockCount_ || nblks > blockCount_ - block ||
        block > UINT32_MAX || nblks > UINT64_MAX / blockSize_ ||
        buffer->getLength() < nblks * blockSize_) {
        return kIOReturnBadArgument;
    }
    const IODirection dir = buffer->getDirection();
    const bool isWrite = (dir == kIODirectionOut);
    if (!isWrite && dir != kIODirectionIn) {
        return kIOReturnBadArgument;
    }
    if (isWrite && readOnly_) {
        return kIOReturnNotWritable;
    }
    if (!__atomic_load_n(&online_, __ATOMIC_ACQUIRE) || !ioBounce_ || !ioLock_ || !gOtgLock) {
        return kIOReturnNotReady;
    }
    if (!tb376fc_usb_otg_msc_block_size_supported(blockSize_)) {
        return kIOReturnUnsupported;
    }

    struct XnuMscChunkCtx {
        Tb376fcUsbMscBlockDevice *self;
        IOMemoryDescriptor       *buffer;
        IOLock                   *otgLock;

        static void lockFn(void *raw) {
            IOLockLock(static_cast<XnuMscChunkCtx *>(raw)->otgLock);
        }
        static void unlockFn(void *raw) {
            IOLockUnlock(static_cast<XnuMscChunkCtx *>(raw)->otgLock);
        }
        static bool validateLockedFn(
            void *raw,
            Tb376fcOtgController **outCtrl,
            Tb376fcOtgMmioOps *outMmioOps,
            uint32_t *outActiveHidCount) {
            Tb376fcUsbMscBlockDevice *self = static_cast<XnuMscChunkCtx *>(raw)->self;
            if (!__atomic_load_n(&self->online_, __ATOMIC_ACQUIRE) ||
                !gOtgRt || !gOtgRt->ctrl.hostActive ||
                !gOtgRt->mmio.dwc3Mapped || !gOtgRt->mmio.dwc3Writable ||
                self->devIndex_ >= TB376FC_XHCI_MAX_SLOTS ||
                !gOtgRt->ctrl.devices[self->devIndex_].valid ||
                gOtgRt->ctrl.devices[self->devIndex_].slotId != self->slotId_) {
                return false;
            }
            *outCtrl = &gOtgRt->ctrl;
            buildXnuMmioOps(&gOtgRt->mmio, outMmioOps);
            *outActiveHidCount = gOtgRt->activeHidCount;
            return true;
        }
        static size_t readClientFn(void *raw, uint64_t byteOffset, void *dst, size_t len) {
            return static_cast<XnuMscChunkCtx *>(raw)->buffer->readBytes(byteOffset, dst, len);
        }
        static size_t writeClientFn(void *raw, uint64_t byteOffset, const void *src, size_t len) {
            return static_cast<XnuMscChunkCtx *>(raw)->buffer->writeBytes(byteOffset, src, len);
        }
        static void yieldForHidFn(void *) {
            // Yield briefly outside gOtgLock so 250 Hz USB HID poll & UCSI/hub events never starve.
            IOSleep(1U);
        }
    };
    XnuMscChunkCtx chunkCtx = {this, buffer, gOtgLock};

    Tb376fcOtgMscChunkedOps chunkOps;
    otgZeroMem(&chunkOps, sizeof(chunkOps));
    chunkOps.ctx = &chunkCtx;
    chunkOps.lock = &XnuMscChunkCtx::lockFn;
    chunkOps.unlock = &XnuMscChunkCtx::unlockFn;
    chunkOps.validateLocked = &XnuMscChunkCtx::validateLockedFn;
    chunkOps.readFromClient = &XnuMscChunkCtx::readClientFn;
    chunkOps.writeToClient = &XnuMscChunkCtx::writeClientFn;
    chunkOps.yieldForHid = &XnuMscChunkCtx::yieldForHidFn;

    retain();
    // Serialize this LUN's ioBounce_ & BOT sequence under per-device ioLock_, while acquiring and
    // releasing global gOtgLock per BOT chunk so HID/hub/surprise-unplug remain responsive.
    IOLockLock(ioLock_);
    Tb376fcOtgMscChunkedResult res;
    (void)tb376fc_usb_otg_msc_chunked_rw(
        &chunkOps, devIndex_, isWrite, block, nblks, blockSize_,
        ioBounce_, TB376FC_USB_MSC_BOT_MAX_CHUNK, &res);
    IOLockUnlock(ioLock_);

    if (res.precheckFailed) {
        release();
        return kIOReturnNotReady;
    }

    IOReturn ioRet = kIOReturnSuccess;
    if (res.status == TB376FC_OTG_ERR_NOT_READY) {
        ioRet = kIOReturnNotReady;
    } else if (res.status == TB376FC_OTG_ERR_READONLY) {
        ioRet = kIOReturnNotWritable;
    } else if (res.status == TB376FC_OTG_ERR_ARG) {
        ioRet = kIOReturnBadArgument;
    } else if (res.status != TB376FC_OTG_OK) {
        ioRet = kIOReturnIOError;
    }

    completion->action(completion->target, completion->parameter, ioRet, res.doneBytes);
    release();
    return kIOReturnSuccess;
}
#endif // TB376FC_WITH_IOBLOCKSTORAGE_ABI

bool Tb376fcUsbHidDevice::configureUsbHidEx(
    uint32_t devIndex,
    uint8_t slotId,
    uint32_t role,
    uint16_t vid,
    uint16_t pid,
    bool isSecondary) {
    if (role != 1U && role != 2U) {
        return false;
    }
    devIndex_      = devIndex;
    slotId_        = slotId;
    isSecondary_   = isSecondary;
    hidRole_       = role;
    vendorId_      = (vid != 0U) ? vid : 0x17EFU;
    productId_     = (pid != 0U) ? pid : static_cast<uint16_t>(0x3780U + role);
    reportsLogged_    = 0U;
    reportBytesTotal_ = 0U;
    setName((role == 1U) ? "TB376FCUsbKeyboard" : "TB376FCUsbMouse");
    return true;
}

bool Tb376fcUsbHidDevice::configureUsbHid(
    uint32_t devIndex,
    uint8_t slotId,
    uint32_t role,
    uint16_t vid,
    uint16_t pid) {
    return configureUsbHidEx(devIndex, slotId, role, vid, pid, false);
}

bool Tb376fcUsbHidDevice::init(OSDictionary *properties) {
    if (!TB376FC_OTGHID_BASE::init(properties)) {
        return false;
    }
    devIndex_      = 0U;
    slotId_        = 0U;
    isSecondary_   = false;
    hidRole_       = 0U;
    vendorId_      = 0x17EFU;
    productId_     = 0x3781U;
    baseStarted_      = false;
    reportsLogged_    = 0U;
    reportBytesTotal_ = 0U;
    reportBuf_        = nullptr;
    reportBufCap_     = 0U;
    reportLock_       = IOLockAlloc();
    return (reportLock_ != nullptr);
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
OSString *Tb376fcUsbHidDevice::newTransportString(void) const {
    return OSString::withCString("USB");
}

OSString *Tb376fcUsbHidDevice::newManufacturerString(void) const {
    return OSString::withCString("TB376FC USB-C OTG");
}

OSString *Tb376fcUsbHidDevice::newProductString(void) const {
    return OSString::withCString((hidRole_ == 1U) ? "TB376FC USB Keyboard" : "TB376FC USB Mouse");
}

OSNumber *Tb376fcUsbHidDevice::newVendorIDNumber(void) const {
    return OSNumber::withNumber(static_cast<uint64_t>(vendorId_), 32U);
}

OSNumber *Tb376fcUsbHidDevice::newProductIDNumber(void) const {
    return OSNumber::withNumber(static_cast<uint64_t>(productId_), 32U);
}

OSNumber *Tb376fcUsbHidDevice::newLocationIDNumber(void) const {
    const uint64_t loc = UINT64_C(0x376FC800) |
                         (static_cast<uint64_t>(slotId_) << 4U) |
                         (isSecondary_ ? UINT64_C(8) : UINT64_C(0)) |
                         (devIndex_ & 7U);
    return OSNumber::withNumber(loc, 32U);
}

OSNumber *Tb376fcUsbHidDevice::newPrimaryUsagePageNumber(void) const {
    return OSNumber::withNumber(0x01ULL, 32U);
}

OSNumber *Tb376fcUsbHidDevice::newPrimaryUsageNumber(void) const {
    return OSNumber::withNumber((hidRole_ == 1U) ? 0x06ULL : 0x02ULL, 32U);
}

IOReturn Tb376fcUsbHidDevice::newReportDescriptor(IOMemoryDescriptor **descriptor) const {
    if (!descriptor) {
        return kIOReturnBadArgument;
    }
    size_t len = 0U;
    const uint8_t *ptr = (hidRole_ == 1U)
        ? tb376fc_usb_otg_hid_get_kbd_descriptor(&len)
        : tb376fc_usb_otg_hid_get_mouse_descriptor(&len);
    if (!ptr || len == 0U) {
        return kIOReturnBadArgument;
    }
    IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(ptr, len, kIODirectionOut);
    if (!buf) {
        return kIOReturnNoMemory;
    }
    *descriptor = buf;
    return kIOReturnSuccess;
}
#endif // TB376FC_WITH_ORIGINAL_HID_ABI

bool Tb376fcUsbHidDevice::start(IOService *provider) {
    if (!provider || !reportLock_ || hidRole_ == 0U) {
        return false;
    }
    registerUsbHidDriverPersonalitiesOnce();
    setProperty("Transport", "USB");
    setProperty("Manufacturer", "TB376FC USB-C OTG");
    setProperty("Product", (hidRole_ == 1U) ? "TB376FC USB Keyboard" : "TB376FC USB Mouse");
    setProperty("VendorID", static_cast<uint64_t>(vendorId_), 32U);
    setProperty("ProductID", static_cast<uint64_t>(productId_), 32U);
    const uint64_t loc = UINT64_C(0x376FC800) |
                         (static_cast<uint64_t>(slotId_) << 4U) |
                         (isSecondary_ ? UINT64_C(8) : UINT64_C(0)) |
                         (devIndex_ & 7U);
    setProperty("LocationID", loc, 32U);
    setProperty("Built-In", kOSBooleanFalse);
    setProperty("SupportsIOFastPath", kOSBooleanTrue);
    setProperty("PrimaryUsagePage", 0x01ULL, 32U);
    setProperty("PrimaryUsage", (hidRole_ == 1U) ? 0x06ULL : 0x02ULL, 32U);
    const size_t reportCap = (hidRole_ == 1U)
        ? static_cast<size_t>(TB376FC_OTG_HID_KBD_REPORT_BYTES)
        : static_cast<size_t>(TB376FC_OTG_HID_MOUSE_REPORT_BYTES);
    setProperty("MaxInputReportSize", static_cast<uint64_t>(reportCap), 32U);
    setProperty("ReportInterval", (hidRole_ == 2U) ? 4000ULL : 8000ULL, 32U);
    if (hidRole_ == 1U) {
        setProperty("StandardType", 0ULL, 32U);
        setProperty("CountryCode", 0ULL, 32U);
    } else {
        setProperty("HIDPointerResolution", 0x03200000ULL, 32U); // 800 DPI (B4)
        setProperty("HIDScrollResolution", 0x00090000ULL, 32U);
    }
    if (!TB376FC_OTGHID_BASE::start(provider)) {
        return false;
    }
    // Pre-allocate reusable IOBufferMemoryDescriptor once at start() (0 alloc/free per packet!)
    uint8_t zeroInit[TB376FC_OTG_HID_KBD_REPORT_BYTES];
    otgZeroMem(zeroInit, sizeof(zeroInit));
    IOBufferMemoryDescriptor *preBuf = IOBufferMemoryDescriptor::withBytes(zeroInit, reportCap, kIODirectionIn);
    IOLockLock(reportLock_);
    OSSafeReleaseNULL(reportBuf_);
    reportBuf_    = preBuf;
    reportBufCap_ = preBuf ? reportCap : 0U;
    baseStarted_  = true;
    IOLockUnlock(reportLock_);
    registerService();
    return true;
}

void Tb376fcUsbHidDevice::stop(IOService *provider) {
    IOBufferMemoryDescriptor *bufToRelease = nullptr;
    if (reportLock_) {
        IOLockLock(reportLock_);
        baseStarted_  = false;
        bufToRelease  = reportBuf_;
        reportBuf_    = nullptr;
        reportBufCap_ = 0U;
        IOLockUnlock(reportLock_);
    } else {
        baseStarted_  = false;
        bufToRelease  = reportBuf_;
        reportBuf_    = nullptr;
        reportBufCap_ = 0U;
    }
    OSSafeReleaseNULL(bufToRelease);
    TB376FC_OTGHID_BASE::stop(provider);
}

void Tb376fcUsbHidDevice::free(void) {
    OSSafeReleaseNULL(reportBuf_);
    reportBufCap_ = 0U;
    if (reportLock_) {
        IOLockFree(reportLock_);
        reportLock_ = nullptr;
    }
    TB376FC_OTGHID_BASE::free();
}

IOReturn Tb376fcUsbHidDevice::emitReportGated(const uint8_t *bytes, size_t len) {
    if (!bytes || len == 0U || !reportLock_) {
        return kIOReturnNotReady;
    }
    IOReturn rc = kIOReturnNotReady;
    IOLockLock(reportLock_);
    if (baseStarted_) {
        IOBufferMemoryDescriptor *mem = nullptr;
        bool releaseTmp = false;
        if (reportBuf_ && len == reportBufCap_) {
            void *dst = reportBuf_->getBytesNoCopy();
            if (dst) {
                otgCopyMem(dst, bytes, len);
                mem = reportBuf_;
            }
        }
        if (!mem) {
            mem = IOBufferMemoryDescriptor::withBytes(bytes, len, kIODirectionIn);
            if (!mem) {
                IOLockUnlock(reportLock_);
                return kIOReturnNoMemory;
            }
            releaseTmp = true;
        }
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
        rc = handleReport(mem, kIOHIDReportTypeInput, 0U);
#else
        rc = kIOReturnSuccess;
#endif
        if (releaseTmp) {
            mem->release();
        }
    }
    IOLockUnlock(reportLock_);
    return rc;
}

void Tb376fcUsbHidDevice::emitReleaseReport(void) {
    uint8_t rel[TB376FC_OTG_HID_KBD_REPORT_BYTES];
    uint32_t relLen = 0U;
    tb376fc_usb_otg_hid_build_release_report(hidRole_, rel, &relLen);
    if (relLen > 0U) {
        (void)emitReportGated(rel, relLen);
    }
}

extern "C" int tb376fc_usb_otg_probe(void) {
    IOLock *lk = ensureOtgLock();
    if (!lk) {
        tb376fc_usb_otg_status = TB376FC_OTG_ERR_MMIO;
        return TB376FC_OTG_ERR_MMIO;
    }

    IOLockLock(lk);
    XnuOtgRuntime *rt = ensureOtgRuntimeLocked();
    if (!rt) {
        IOLockUnlock(lk);
        tb376fc_usb_otg_status = TB376FC_OTG_ERR_NOMEM;
        return TB376FC_OTG_ERR_NOMEM;
    }
    Tb376fcOtgBootConfig cfg;
    parseBootConfig(&cfg);
    if (!rt->ctrl.initialized) {
        tb376fc_usb_otg_controller_init(&rt->ctrl, &cfg);
        tb376fc_usb_otg_ucsi_init(&rt->ucsi);
    }

    const bool wasMapped = rt->mmio.spmiMapped || rt->mmio.dwc3Mapped;
    // Probe is STRICTLY Read-Only (dwc3 mapped kIOMapReadOnly!)
    mapOtgMmioLocked(&rt->mmio, false);
    if (rt->mmio.spmiMapped && !rt->spmiLayout.initialized) {
        Tb376fcOtgSpmiOps spmiOps;
        otgZeroMem(&spmiOps, sizeof(spmiOps));
        spmiOps.ctx           = &rt->mmio;
        spmiOps.readCore32    = xnuSpmiReadCore32;
        spmiOps.readObs32     = xnuSpmiReadObs32;
        spmiOps.writeObsCmd32 = xnuSpmiWriteObsCmd32;
        spmiOps.udelay        = xnuOtgUdelay;
        (void)tb376fc_usb_otg_spmi_init(&spmiOps, &rt->spmiLayout);
    }

    PendingDpAltModeQueue probeDpQ;
    otgZeroMem(&probeDpQ, sizeof(probeDpQ));
    sampleAndStepLocked(nullptr, false, true, nullptr, nullptr, &probeDpQ);
    const int rc = (rt->lastSpmi.valid || rt->ucsi.hasConnectorStatus || rt->lastDwc3.valid)
        ? TB376FC_OTG_OK
        : TB376FC_OTG_ERR_HW_ABSENT;
    tb376fc_usb_otg_status = rc;
    logOtgTelemetryLocked("probe_ro", rt->ctrl.resolvedPolarity != TB376FC_OTG_CC_NONE);

    if (!wasMapped && __atomic_load_n(&gOtgActive, __ATOMIC_ACQUIRE) == 0U) {
        unmapOtgMmioLocked(&rt->mmio);
    }
    IOLockUnlock(lk);
    dispatchDeferredDpEventsUnlocked(&probeDpQ);
    return rc;
}

extern "C" int tb376fc_usb_otg_start(void) {
    /* Explicit kill switch: tb376fc-usb-otg=0 disables driver cleanly without touching any MMIO */
    uint32_t otgArg = 1U;
    if (PE_parse_boot_argn("tb376fc-usb-otg", &otgArg, sizeof(otgArg)) && otgArg == 0U) {
        tb376fc_usb_otg_status = TB376FC_OTG_ERR_NOT_READY;
        IOLog("[tb376fc-otg] disabled by tb376fc-usb-otg=0\n");
        return TB376FC_OTG_OK;
    }

    IOLock *lk = ensureOtgLock();
    if (!lk) {
        tb376fc_usb_otg_status = TB376FC_OTG_ERR_MMIO;
        return TB376FC_OTG_ERR_MMIO;
    }

    IOLockLock(lk);
    if (__atomic_load_n(&gOtgActive, __ATOMIC_ACQUIRE) != 0U) {
        IOLockUnlock(lk);
        return TB376FC_OTG_OK;
    }
    if (__atomic_load_n(&gOtgStopping, __ATOMIC_ACQUIRE) != 0U ||
        __atomic_load_n(&gOtgThreadExited, __ATOMIC_ACQUIRE) == 0U ||
        (gOtgRt && __atomic_load_n(&gOtgRt->hidThreadExited, __ATOMIC_ACQUIRE) == 0U)) {
        IOLockUnlock(lk);
        return TB376FC_OTG_ERR_NOT_READY;
    }

    XnuOtgRuntime *rt = ensureOtgRuntimeLocked();
    if (!rt) {
        IOLockUnlock(lk);
        tb376fc_usb_otg_status = TB376FC_OTG_ERR_NOMEM;
        return TB376FC_OTG_ERR_NOMEM;
    }

    Tb376fcOtgBootConfig cfg;
    parseBootConfig(&cfg);
    tb376fc_usb_otg_controller_init(&rt->ctrl, &cfg);
    tb376fc_usb_otg_ucsi_init(&rt->ucsi);
    uint32_t roArg = 1U, rwArg = 0U;
    const bool hasRo = PE_parse_boot_argn("tb376fc-otg-ro", &roArg, sizeof(roArg));
    const bool hasRw = PE_parse_boot_argn("tb376fc-otg-rw", &rwArg, sizeof(rwArg));
    const bool mscRo = tb376fc_usb_otg_resolve_msc_readonly(hasRo, roArg, hasRw, rwArg);
    tb376fc_usb_otg_set_msc_readonly(&rt->ctrl, mscRo);

    // Map DWC3 writable ONLY if explicit host opt-in AND either no PC debug/ncm OR allow-swap=1!
    const bool pcLatchedNoSwap = (cfg.usbDbgActive || cfg.usbNcmActive) && !cfg.usbOtgAllowSwap;
    gOtgAllowWritableMap = cfg.usbOtgOptIn && !pcLatchedNoSwap;
    uint32_t spmiArg = 1U;
    gOtgAllowSpmiObs = !(PE_parse_boot_argn("tb376fc-usb-otg-spmi", &spmiArg, sizeof(spmiArg)) && spmiArg == 0U);
    tb376fc_otg_ring_log(TB376FC_OTGR_SRC_OTG, TB376FC_OTGR_EVT_OTG_BOOT,
                         cfg.usbOtgOptIn ? 1U : 0U, rt->ctrl.deviceModeLocked ? 1U : 0U,
                         mscRo ? 1U : 0U, gOtgAllowWritableMap ? 1U : 0U);

    /* Strictly asynchronous start: defer ALL OSMetaClass/SPMI/DWC3 MMIO to otgPollThread */
    __atomic_store_n(&gOtgStopping, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&gOtgWakePending, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&gOtgThreadExited, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&rt->hidThreadExited, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&rt->hidWakePending, 0U, __ATOMIC_RELEASE);
    rt->hidThreadRunning = false;
    rt->ucsiBusy         = false;

    thread_t thr = THREAD_NULL;
    if (kernel_thread_start(otgPollThread, nullptr, &thr) != KERN_SUCCESS) {
        __atomic_store_n(&gOtgThreadExited, 1U, __ATOMIC_RELEASE);
        tb376fc_usb_otg_status = TB376FC_OTG_ERR_NOT_READY;
        IOLockUnlock(lk);
        return TB376FC_OTG_ERR_NOT_READY;
    }
    thread_deallocate(thr);

    // Spawn dedicated lightweight otgHidPollThread ONLY when Host OTG is opted in
    // (0 extra threads in default Device-safe mode; sleeps indefinitely via IOLockSleep when idle!)
    if (gOtgAllowWritableMap) {
        __atomic_store_n(&rt->hidThreadExited, 0U, __ATOMIC_RELEASE);
        rt->hidThreadRunning = true;
        thread_t hidThr = THREAD_NULL;
        if (kernel_thread_start(otgHidPollThread, rt, &hidThr) == KERN_SUCCESS) {
            thread_deallocate(hidThr);
        } else {
            rt->hidThreadRunning = false;
            __atomic_store_n(&rt->hidThreadExited, 1U, __ATOMIC_RELEASE);
        }
    }

    tb376fc_usb_otg_status = TB376FC_OTG_OK;
    __atomic_store_n(&gOtgActive, 1U, __ATOMIC_RELEASE);
    IOLockUnlock(lk);
    return TB376FC_OTG_OK;
}

extern "C" void tb376fc_usb_otg_notify_wake(void) {
    IOLock *lk = gOtgLock;
    if (lk) {
        IOLockLock(lk);
        __atomic_store_n(&gOtgWakePending, 1U, __ATOMIC_RELEASE);
        IOLockWakeup(lk, &gOtgWakeToken, false);
        if (gOtgRt) {
            __atomic_store_n(&gOtgRt->hidWakePending, 1U, __ATOMIC_RELEASE);
            IOLockWakeup(lk, &gOtgRt->hidWakeToken, false);
        }
        IOLockUnlock(lk);
    } else {
        __atomic_store_n(&gOtgWakePending, 1U, __ATOMIC_RELEASE);
    }
}

extern "C" void tb376fc_usb_otg_stop(void) {
    tb376fc_dp_altmode_stop();
    __atomic_store_n(&gOtgActive, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&gOtgStopping, 1U, __ATOMIC_RELEASE);
    tb376fc_usb_otg_notify_wake();
    while (__atomic_load_n(&gOtgThreadExited, __ATOMIC_ACQUIRE) == 0U) {
        IOSleep(2U);
    }

    IOLock *lk = gOtgLock;
    if (lk) {
        IOLockLock(lk);
        XnuOtgRuntime *rtWait = gOtgRt;
        IOLockUnlock(lk);
        if (rtWait) {
            while (__atomic_load_n(&rtWait->hidThreadExited, __ATOMIC_ACQUIRE) == 0U) {
                IOSleep(2U);
            }
        }
        DetachedPeripherals stopDet;
        otgZeroMem(&stopDet, sizeof(stopDet));
        IOLockLock(lk);
        detachPeripheralsLocked(&stopDet);
        IOLockUnlock(lk);
        terminatePeripheralsUnlocked(&stopDet);

        Tb376fcUsbOtgService *svcToStop = nullptr;
        IOLockLock(lk);
        if (gOtgRt && gOtgRt->ctrl.hostActive && gOtgRt->mmio.dwc3Mapped && gOtgRt->mmio.dwc3Writable) {
            Tb376fcOtgMmioOps mmioOps;
            buildXnuMmioOps(&gOtgRt->mmio, &mmioOps);
            (void)tb376fc_usb_otg_exit_host_mode(&gOtgRt->ctrl, &mmioOps);
            recoverDeviceUsbAfterHostExitLocked(&mmioOps);
        }
        releaseOtgDma32Locked();
        svcToStop = gOtgService;
        gOtgService = nullptr;
        if (gOtgRt) {
            unmapOtgMmioLocked(&gOtgRt->mmio);
            IOFreeData(gOtgRt, sizeof(XnuOtgRuntime));
            gOtgRt = nullptr;
        }
        gOtgGlinkLcid = 0U;
        IOLockUnlock(lk);

        if (svcToStop) {
            IOService *parent = svcToStop->getProvider();
            svcToStop->stop(parent);
            if (parent) {
                svcToStop->detach(parent);
            }
            svcToStop->release();
        }
        __atomic_store_n(&gOtgStopping, 0U, __ATOMIC_RELEASE);
    } else {
        __atomic_store_n(&gOtgStopping, 0U, __ATOMIC_RELEASE);
    }
}

#else // TB376FC_OTG_HOST_TEST

extern "C" int tb376fc_usb_otg_probe(void) {
    return TB376FC_OTG_ERR_NOT_READY;
}

extern "C" int tb376fc_usb_otg_start(void) {
    return TB376FC_OTG_ERR_NOT_READY;
}

extern "C" void tb376fc_usb_otg_stop(void) {
}

extern "C" void tb376fc_usb_otg_notify_wake(void) {
}

extern "C" bool tb376fc_usb_otg_ensure_registered(void) {
    return false;
}

#endif // !TB376FC_OTG_HOST_TEST
