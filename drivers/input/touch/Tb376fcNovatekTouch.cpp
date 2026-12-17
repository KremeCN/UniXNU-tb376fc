// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo TB376FC (SM8735) Novatek NT36xxx SPI touch driver & HID bridge:
// - Host-testable with -DTB376FC_TOUCH_HOST_TEST=1
// - arm64e-apple-ios27.0 XNU wrapper: tb376fc_novatek_touch_probe() + Tb376fcNovatekTouchService
#ifndef TB376FC_TOUCH_HOST_TEST
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#else
#include <cstdio>
#include <cstring>
#include <new>
#endif

#include "Tb376fcBenchGestures.h"
#include "Tb376fcNovatekTouch.h"
#include "Tb376fcNt36536Protocol.h"
#include "Tb376fcQupGpiSpi.h"
#include "Tb376fcRpmhTcs.h"
#include "Tb376fcStylus.h"
#include "Tb376fcTapWake.h"
#include "Tb376fcTddiLpwg.h"
#include "Tb376fcTouchFilter.h"
extern "C" void tb376fc_bt_hid_inject_kbd(const uint8_t report[9]) __attribute__((weak));

#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
extern "C" {
extern const uint8_t tb376fc_novatek_fw_blob[] __attribute__((weak_import));
extern const uint64_t tb376fc_novatek_fw_bytes __attribute__((weak_import));
extern bool tb376fc_hid_touch_ensure_registered(void);
extern int shared_region_unnest_logging __attribute__((weak_import));
extern volatile uint32_t native_legacy_client_calls __attribute__((weak_import));
extern volatile uint32_t native_legacy_pm_stage __attribute__((weak_import));
extern volatile uint32_t native_legacy_swap_validation_calls __attribute__((weak_import));
extern volatile uint32_t native_legacy_transfer_calls __attribute__((weak_import));
extern volatile uint32_t native_legacy_direct[14] __attribute__((weak_import));
extern volatile uint32_t tb376fc_usb_swipe_req;
extern volatile uint32_t tb376fc_usb_swipe_done;
extern volatile uint32_t tb376fc_prefs_launched;
extern volatile uint32_t tb376fc_bl_level;
struct proc;
extern struct proc *proc_find(int pid) __attribute__((weak_import));
extern int proc_rele(struct proc *p) __attribute__((weak_import));
extern void proc_name(int pid, char *buf, int size) __attribute__((weak_import));
extern void psignal(struct proc *p, int signum) __attribute__((weak_import));
}
#endif

#ifdef TB376FC_TOUCH_HOST_TEST
#ifndef kIOReturnSuccess
using IOReturn = int;
using IOOptionBits = uint32_t;
#define kIOReturnSuccess 0
#define kIOReturnBadArgument (-536870206)
#define kIOReturnNoMemory (-536870211)
#define kIOReturnNotReady (-536870184)
#define kIOReturnIOError (-536870197)
#endif
#endif

// Coherent seqlock snapshot globals matching TB376FC touch HID input conventions.
extern "C" {
volatile uint32_t native_touch_seq = 0U;
volatile uint32_t native_touch_count = 0U;
volatile int native_touch_xs[TB376FC_TOUCH_MAX_FINGERS] = {};
volatile int native_touch_ys[TB376FC_TOUCH_MAX_FINGERS] = {};
volatile int native_touch_ids[TB376FC_TOUCH_MAX_FINGERS] = {};

volatile uint32_t tb376fc_touch_probe_mode = 0U;
volatile int tb376fc_touch_probe_status = -1;
volatile uint32_t tb376fc_touch_spi_protocol = 0U;
volatile uint32_t tb376fc_touch_spi_clk_cfg = 0U;
volatile uint32_t tb376fc_touch_irq_level = 0U;
volatile uint32_t tb376fc_touch_reset_level = 0U;
volatile uint32_t tb376fc_touch_cs_level = 0U;
volatile uint32_t tb376fc_touch_chip_id = 0U;
volatile uint32_t tb376fc_touch_fw_ver = 0U;
volatile uint32_t tb376fc_touch_frames_ok = 0U;
volatile uint32_t tb376fc_touch_frames_err = 0U;
volatile uint32_t tb376fc_touch_hid_reports_sent = 0U;
volatile uint32_t tb376fc_touch_irq_hits = 0U;
volatile uint32_t tb376fc_touch_stuck_guards = 0U;
volatile uint32_t tb376fc_touch_fast_mode = 1U;
volatile uint32_t tb376fc_touch_sleep_suppressed = 0U;
volatile uint32_t tb376fc_touch_tap_wakes = 0U;
// NT36536 TDDI LPWG/DeepSleep + GPIO 176 wake telemetry.
volatile uint32_t tb376fc_touch_lpwg_mode = 0U;
volatile uint32_t tb376fc_touch_lpwg_state = 0U;
volatile uint32_t tb376fc_touch_lpwg_sleeps = 0U;
volatile uint32_t tb376fc_touch_lpwg_wakes = 0U;
volatile uint32_t tb376fc_touch_lpwg_gpio176_irqs = 0U;
volatile uint32_t tb376fc_touch_lpwg_spi_silenced = 0U;
volatile uint32_t tb376fc_touch_lpwg_forbidden_rejects = 0U;
// Active Stylus (Lenovo AP501U) telemetry & lock-free cross-archive state.
volatile uint32_t tb376fc_stylus_enabled = 0U;
volatile uint32_t tb376fc_stylus_abi_ok = 0U;
volatile uint32_t tb376fc_stylus_in_range = 0U;
volatile uint32_t tb376fc_stylus_tip_down = 0U;
volatile uint32_t tb376fc_stylus_frames_sent = 0U;
volatile uint32_t tb376fc_stylus_gestures_sent = 0U;
volatile uint32_t tb376fc_stylus_ble_rx_count = 0U;
volatile uint32_t tb376fc_stylus_docked = 0U;
volatile uint32_t tb376fc_stylus_palm_suppressed = 0U;
volatile uint32_t tb376fc_stylus_battery_pct = 0xFFFFFFFFU;
volatile uint64_t tb376fc_stylus_last_activity_ns = 0ULL;
// Weak fallback for ProMotion 120Hz boost flag & push wakeup (overridden when NativeLegacyDisplay is linked).
__attribute__((weak)) volatile uint32_t tb376fc_promo_boost_req = 0U;
__attribute__((weak)) volatile uint32_t tb376fc_dfps_active_hz = 120U;
__attribute__((weak)) void tb376fc_promo_request_boost(void) {}
extern volatile uint32_t tb376fc_hid2_hall_mask __attribute__((weak_import));
extern uint32_t tb376fc_hid2_smart_cover_open_holdoff_active(void) __attribute__((weak_import));
extern uint32_t tb376fc_display_wake_in_progress(void) __attribute__((weak_import));
// Weak default (=1, powered) overridden by NativeLegacyDisplay 's strong definition when linked.
__attribute__((weak)) volatile uint32_t tb376fc_display_panel_powered = 1U;
// Weak defaults (=0) overridden by NativeLegacyDisplay's strong definitions when linked.
__attribute__((weak)) volatile uint32_t tb376fc_display_dsi_ulps = 0U;
__attribute__((weak)) volatile uint32_t tb376fc_display_dcs_asleep = 0U;
// Weak fallback for Tb376fcSpmiKeys real Power-Button (0x0C/0x30) HID injector.
__attribute__((weak)) int tb376fc_spmi_keys_inject_power(uint32_t holdMs) {
    (void)holdMs;
    return -1;
}
// Weak fallbacks for NativeLegacyDisplay / BacklightService live telemetry checkpoints.
__attribute__((weak)) void tb376fc_display_diag_snapshot(const char *tag) {
    (void)tag;
}
__attribute__((weak)) volatile uint32_t tb376fc_bl_svc_requests = 0U;
__attribute__((weak)) bool tb376fc_fbcap_init(void) { return false; }
__attribute__((weak)) void tb376fc_fbcap_arm_flips(uint32_t tag1, uint32_t dFlips1, uint32_t tag2, uint32_t dFlips2) {
    (void)tag1; (void)dFlips1; (void)tag2; (void)dFlips2;
}
__attribute__((weak)) bool tb376fc_fbcap_capture_now(uint32_t tag) {
    (void)tag; return false;
}
__attribute__((weak)) uint32_t tb376fc_fbcap_finalize(void) { return 0U; }
// Weak fallbacks overridden by standby/EPSS/PerfTrace strong hooks.
__attribute__((weak)) void tb376fc_imu_notify_wake(void) {}
__attribute__((weak)) void tb376fc_hid2_notify_wake(void) {}
__attribute__((weak)) void tb376fc_epss_notify_touch_boost(uint32_t activeContacts) {
    (void)activeContacts;
}
// Weak fallbacks for PerfTrace (overridden by libtb376fc_common.a Tb376fcPerfTrace.c when linked).
__attribute__((weak)) uint32_t tb376fcPerfTraceEnabled(void) { return 0U; }
__attribute__((weak)) void tb376fcPerfTraceRecord(
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux) {
    (void)type;
    (void)pid;
    (void)cpuFlags;
    (void)arg0;
    (void)arg1;
    (void)aux;
}
extern volatile uint64_t tb376fc_audio_frames_tx __attribute__((weak_import));
}

namespace {

inline bool isDisplayPanelPowered() {
#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
    return __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U;
#else
    return true;
#endif
}

inline bool isDisplayDcsAsleep() {
#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
    return __atomic_load_n(&tb376fc_display_dcs_asleep, __ATOMIC_ACQUIRE) != 0U;
#else
    return false;
#endif
}

inline bool isDisplayDsiUlps() {
#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
    return __atomic_load_n(&tb376fc_display_dsi_ulps, __ATOMIC_ACQUIRE) != 0U;
#else
    return false;
#endif
}

[[maybe_unused]] inline bool touchIsDisplayLiveAwake() {
    return tb376fcTddiIsDisplayLiveAwake(
        isDisplayPanelPowered(), isDisplayDcsAsleep(), isDisplayDsiUlps());
}

[[maybe_unused]] inline bool isSmartCoverClosed() {
#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
    if (&tb376fc_hid2_hall_mask == nullptr) return false;
    return (__atomic_load_n(&tb376fc_hid2_hall_mask, __ATOMIC_ACQUIRE) & 1U) != 0U;
#else
    return false;
#endif
}

[[maybe_unused]] inline bool isDisplayWakeInProgress() {
#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
    if (&tb376fc_display_wake_in_progress == nullptr) return false;
    return tb376fc_display_wake_in_progress() != 0U;
#else
    return false;
#endif
}

[[maybe_unused]] inline bool isSmartCoverOpenHoldoffFromSensor() {
#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
    if (&tb376fc_hid2_smart_cover_open_holdoff_active == nullptr) return false;
    return tb376fc_hid2_smart_cover_open_holdoff_active() != 0U;
#else
    return false;
#endif
}

static volatile uint32_t gTb376fcStylusBlePendingMask = 0U;

inline uint64_t touchNowNs() {
#if !defined(TB376FC_TOUCH_HOST_TEST)
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
#else
    return 0ULL;
#endif
}

[[maybe_unused]] inline uint64_t touchNowMs() {
    return touchNowNs() / 1000000ULL;
}

[[maybe_unused]] inline void maybeNotifyPromoBoost() {
#if !defined(TB376FC_TOUCH_HOST_TEST)
    const uint32_t activeHz = __atomic_load_n(&tb376fc_dfps_active_hz, __ATOMIC_RELAXED);
    if (activeHz > 0U && activeHz < 120U) {
        tb376fc_promo_request_boost();
    }
#endif
}

[[maybe_unused]] inline void bumpStylusActivitySeq() {
    uint32_t seq = native_touch_seq;
    if ((seq & 1U) != 0U) {
        seq++;
    }
    __atomic_store_n(&native_touch_seq, seq + 2U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_promo_boost_req, 1U, __ATOMIC_RELEASE);
#if !defined(TB376FC_TOUCH_HOST_TEST)
    if (isDisplayPanelPowered()) {
        tb376fc_epss_notify_touch_boost(1U);
        maybeNotifyPromoBoost();
    }
#endif
}

[[maybe_unused]] inline uint32_t curBacklightLevel() {
#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
    return __atomic_load_n(&tb376fc_bl_level, __ATOMIC_ACQUIRE);
#else
    return 1000U;
#endif
}

[[maybe_unused]] inline uint32_t curBacklightSvcReqs() {
#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
    return __atomic_load_n(&tb376fc_bl_svc_requests, __ATOMIC_ACQUIRE);
#else
    return 0U;
#endif
}

inline void publishSeqlockSnapshot(const Tb376fcTouchMappedFrame &frame) {
    uint32_t seq = __atomic_load_n(&native_touch_seq, __ATOMIC_RELAXED);
    if ((seq & 1U) != 0U) {
        seq++;
    }
    __atomic_store_n(&native_touch_seq, seq + 1U, __ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_ACQ_REL);

    const uint32_t count = (frame.contactCount <= TB376FC_TOUCH_MAX_FINGERS)
                               ? frame.contactCount
                               : TB376FC_TOUCH_MAX_FINGERS;
    native_touch_count = count;
    uint32_t activeDown = 0U;
    for (uint32_t i = 0U; i < TB376FC_TOUCH_MAX_FINGERS; ++i) {
        if (i < count) {
            native_touch_xs[i] = static_cast<int>(frame.contacts[i].x);
            native_touch_ys[i] = static_cast<int>(frame.contacts[i].y);
            native_touch_ids[i] = frame.contacts[i].tipDown
                                      ? static_cast<int>(frame.contacts[i].trackingId)
                                      : 0;
            if (frame.contacts[i].tipDown) {
                activeDown++;
            }
        } else {
            native_touch_xs[i] = 0;
            native_touch_ys[i] = 0;
            native_touch_ids[i] = 0;
        }
    }

    __atomic_store_n(&native_touch_seq, seq + 2U, __ATOMIC_RELEASE);
#if !defined(TB376FC_TOUCH_HOST_TEST)
    if (activeDown > 0U && isDisplayPanelPowered()) {
        __atomic_store_n(&tb376fc_promo_boost_req, 1U, __ATOMIC_RELEASE);
        tb376fc_epss_notify_touch_boost(activeDown);
        maybeNotifyPromoBoost();
    }
#else
    (void)activeDown;
#endif
}

inline void recordProbeTelemetry(const Tb376fcTouchProbeResult &res) {
    tb376fc_touch_probe_status = res.status;
    tb376fc_touch_spi_protocol = res.spiInfo.protocol;
    tb376fc_touch_spi_clk_cfg = res.serMClkCfg;
    tb376fc_touch_irq_level = res.irqGpio.inLevel;
    tb376fc_touch_reset_level = res.resetGpio.inLevel;
    tb376fc_touch_cs_level = res.csGpio.inLevel;
    tb376fc_touch_chip_id = res.chipId24;
    tb376fc_touch_fw_ver = res.fwVersion;
}

#ifndef TB376FC_TOUCH_HOST_TEST

struct MappedMmioWindow {
    uint64_t physBase;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t virt;
};

struct XnuTouchHwContext {
    MappedMmioWindow wrapper;
    MappedMmioWindow se;
    MappedMmioWindow tlmm;
    MappedMmioWindow smmu;
    MappedMmioWindow gcc;
    MappedMmioWindow gpi;
    MappedMmioWindow rpmh;
    int32_t smmuBank;
    uint32_t smmuGlobalPages;
    uint64_t smmuPageSize;
    bool allowControllerWrites;
    bool allowTlmmWrites;
};

bool mapMmioWindow(uint64_t physBase, uint64_t bytes, MappedMmioWindow *out) {
    if (!out) {
        return false;
    }
    out->physBase = physBase;
    out->bytes = bytes;
    out->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(physBase),
        static_cast<IOPhysicalLength>(bytes));
    if (!out->mem) {
        return false;
    }
    out->map = out->mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    if (!out->map) {
        OSSafeReleaseNULL(out->mem);
        return false;
    }
    out->virt = static_cast<uintptr_t>(out->map->getVirtualAddress());
    if (!out->virt || out->map->getLength() < bytes) {
        OSSafeReleaseNULL(out->map);
        OSSafeReleaseNULL(out->mem);
        out->virt = 0;
        return false;
    }
    return true;
}

void unmapMmioWindow(MappedMmioWindow *w) {
    if (!w) {
        return;
    }
    w->virt = 0;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

uint32_t xnuSeRd(void *rawCtx, uint32_t reg) {
    const XnuTouchHwContext *ctx = static_cast<const XnuTouchHwContext *>(rawCtx);
    if (!ctx || !ctx->se.virt || reg > ctx->se.bytes - 4U || (reg & 3U) != 0U) {
        return 0U;
    }
    return *reinterpret_cast<volatile uint32_t *>(ctx->se.virt + static_cast<uintptr_t>(reg));
}

void xnuSeWr(void *rawCtx, uint32_t reg, uint32_t value) {
    const XnuTouchHwContext *ctx = static_cast<const XnuTouchHwContext *>(rawCtx);
    if (!ctx || !ctx->allowControllerWrites || !ctx->se.virt ||
        reg > ctx->se.bytes - 4U || (reg & 3U) != 0U) {
        return;
    }
    *reinterpret_cast<volatile uint32_t *>(ctx->se.virt + static_cast<uintptr_t>(reg)) = value;
}

uint32_t xnuWrapperRd(void *rawCtx, uint32_t reg) {
    const XnuTouchHwContext *ctx = static_cast<const XnuTouchHwContext *>(rawCtx);
    if (!ctx || !ctx->wrapper.virt || reg > ctx->wrapper.bytes - 4U || (reg & 3U) != 0U) {
        return 0U;
    }
    return *reinterpret_cast<volatile uint32_t *>(ctx->wrapper.virt + static_cast<uintptr_t>(reg));
}

void xnuWrapperWr(void *rawCtx, uint32_t reg, uint32_t value) {
    (void)rawCtx;
    (void)reg;
    (void)value;
}

void xnuDelayUs(void *rawCtx, unsigned us) {
    (void)rawCtx;
    IODelay(us);
}

int xnuTlmmRead32(void *rawCtx, uint64_t physAddr, uint32_t *outVal) {
    const XnuTouchHwContext *ctx = static_cast<const XnuTouchHwContext *>(rawCtx);
    if (!ctx || !outVal || !ctx->tlmm.virt ||
        physAddr < TB376FC_TLMM_GPIO_BASE ||
        physAddr > TB376FC_TLMM_GPIO_BASE + TB376FC_TLMM_GPIO_WINDOW_SIZE - 4ULL ||
        (physAddr & 3ULL) != 0ULL) {
        return -1;
    }
    const uint64_t off = physAddr - ctx->tlmm.physBase;
    if (off > ctx->tlmm.bytes - 4ULL) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile uint32_t *>(ctx->tlmm.virt + static_cast<uintptr_t>(off));
    return 0;
}

int xnuTlmmWrite32(void *rawCtx, uint64_t physAddr, uint32_t val) {
    const XnuTouchHwContext *ctx = static_cast<const XnuTouchHwContext *>(rawCtx);
    if (!ctx || !ctx->allowTlmmWrites || !ctx->tlmm.virt ||
        physAddr < TB376FC_TLMM_GPIO_BASE ||
        physAddr > TB376FC_TLMM_GPIO_BASE + TB376FC_TLMM_GPIO_WINDOW_SIZE - 4ULL ||
        (physAddr & 3ULL) != 0ULL) {
        return -1;
    }
    if (!tb376fcTddiIsPermittedDriverTlmmWritePa(physAddr)) {
        __atomic_fetch_add(&tb376fc_touch_lpwg_forbidden_rejects, 1U, __ATOMIC_RELAXED);
        return -1;
    }
    const uint64_t off = physAddr - ctx->tlmm.physBase;
    if (off > ctx->tlmm.bytes - 4ULL) {
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(ctx->tlmm.virt + static_cast<uintptr_t>(off)) = val;
    return 0;
}

void initXnuGeniAndTlmm(XnuTouchHwContext *hw, struct geni_spi *spi, Tb376fcTouchTlmmOps *tlmm) {
    memset(spi, 0, sizeof(*spi));
    spi->se.ctx = hw;
    spi->se.rd = xnuSeRd;
    spi->se.wr = hw->allowControllerWrites ? xnuSeWr : nullptr;
    spi->se.delay_us = xnuDelayUs;
    spi->wrapper.ctx = hw;
    spi->wrapper.rd = xnuWrapperRd;
    spi->wrapper.wr = xnuWrapperWr;
    spi->wrapper.delay_us = xnuDelayUs;
    spi->poll_only = 1;
    spi->poll_limit = 100000U;

    memset(tlmm, 0, sizeof(*tlmm));
    tlmm->ctx = hw;
    tlmm->read32 = xnuTlmmRead32;
    tlmm->write32 = hw->allowTlmmWrites ? xnuTlmmWrite32 : nullptr;
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
constexpr uint64_t kGccBase = 0x00100000ULL;
constexpr uint64_t kGccWindow = 0x00100000ULL;
constexpr uint32_t kGccGpll0EnaOff = 0x52020U;
constexpr uint32_t kGccApcsVote1Off = 0x52008U;
constexpr uint32_t kGccQup1Se4VoteMask = 0x043c0000U;
constexpr uint32_t kGccHaltRegs[5] = {
    0x23000U,  // qupv3_wrap_1_m_ahb_clk
    0x23004U,  // qupv3_wrap_1_s_ahb_clk
    0x23008U,  // qupv3_wrap1_core_clk
    0x2301cU,  // qupv3_wrap1_core_2x_clk
    0x183ccU,  // qupv3_wrap1_s4_clk
};

constexpr uint64_t kAppsSmmuBase = 0x15000000ULL;
constexpr uint64_t kAppsSmmuWindow = 0x00100000ULL;
constexpr uint32_t kTouchSmmuSidSe = 0x00a3U;
constexpr uint32_t kTouchSmmuSidGpi = 0x00b6U;

constexpr uint32_t kSmmuGr0sCR0 = 0x000U;
constexpr uint32_t kSmmuGr0Idr0 = 0x020U;
constexpr uint32_t kSmmuGr0Idr1 = 0x024U;
constexpr uint32_t kSmmuGr0Idr2 = 0x028U;
constexpr uint32_t kSmmuGr0sGFSR = 0x048U;
constexpr uint32_t kSmmuGr0SmrBase = 0x800U;
constexpr uint32_t kSmmuGr0S2crBase = 0xc00U;
constexpr uint32_t kSmmuGr1Cba2rOff = 0x800U;
constexpr uint32_t kSmmuCbSctlrOff = 0x000U;
constexpr uint32_t kSmmuCbFsrOff = 0x058U;
constexpr uint32_t kSmmuCbarS1Bypass = 0x10000U;
constexpr uint32_t kSmmuCba2rVa64 = 0x1U;
constexpr uint32_t kSmmuCbFsrFaultMask = 0xC00001FEU;

constexpr size_t kTouchSpiDmaBytes = 32768U;
constexpr size_t kTouchGpiRingAllocBytes = 4096U;
constexpr uint64_t kTouchSpiDmaPhysMask = ((1ULL << 36) - 1ULL) & ~0xfffULL;

inline void xnuDsbIshst() {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb ishst" ::: "memory");
#endif
}

inline void xnuDsbSy() {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

void xnuDsbIshstCb(void *rawCtx) {
    (void)rawCtx;
    xnuDsbIshst();
}

void xnuDsbSyCb(void *rawCtx) {
    (void)rawCtx;
    xnuDsbSy();
}

uint32_t xnuGpiRd(void *rawCtx, uint32_t reg) {
    const XnuTouchHwContext *ctx = static_cast<const XnuTouchHwContext *>(rawCtx);
    if (!ctx || !ctx->gpi.virt || reg > ctx->gpi.bytes - 4U || (reg & 3U) != 0U) {
        return 0U;
    }
    return *reinterpret_cast<volatile uint32_t *>(ctx->gpi.virt + static_cast<uintptr_t>(reg));
}

void xnuGpiWr(void *rawCtx, uint32_t reg, uint32_t value) {
    const XnuTouchHwContext *ctx = static_cast<const XnuTouchHwContext *>(rawCtx);
    if (!ctx || !ctx->allowControllerWrites || !ctx->gpi.virt ||
        reg > ctx->gpi.bytes - 4U || (reg & 3U) != 0U) {
        return;
    }
    *reinterpret_cast<volatile uint32_t *>(ctx->gpi.virt + static_cast<uintptr_t>(reg)) = value;
}

bool xnuGccRead32(const XnuTouchHwContext *ctx, uint64_t off, uint32_t *outVal) {
    if (!ctx || !outVal || !ctx->gcc.virt ||
        off > ctx->gcc.bytes - 4ULL || (off & 3ULL) != 0ULL) {
        return false;
    }
    *outVal = *reinterpret_cast<volatile uint32_t *>(
        ctx->gcc.virt + static_cast<uintptr_t>(off));
    return true;
}

bool xnuGccWrite32(const XnuTouchHwContext *ctx, uint64_t off, uint32_t val) {
    if (!ctx || !ctx->gcc.virt ||
        off > ctx->gcc.bytes - 4ULL || (off & 3ULL) != 0ULL) {
        return false;
    }
    *reinterpret_cast<volatile uint32_t *>(
        ctx->gcc.virt + static_cast<uintptr_t>(off)) = val;
    return true;
}

uint32_t xnuRpmhRd32(void *rawCtx, uint32_t off) {
    const XnuTouchHwContext *ctx = static_cast<const XnuTouchHwContext *>(rawCtx);
    if (!ctx || !ctx->rpmh.virt || off > ctx->rpmh.bytes - 4U || (off & 3U) != 0U) {
        return 0U;
    }
    return *reinterpret_cast<volatile uint32_t *>(ctx->rpmh.virt + static_cast<uintptr_t>(off));
}

void xnuRpmhWr32(void *rawCtx, uint32_t off, uint32_t val) {
    const XnuTouchHwContext *ctx = static_cast<const XnuTouchHwContext *>(rawCtx);
    if (!ctx || !ctx->allowControllerWrites || !ctx->rpmh.virt ||
        off > ctx->rpmh.bytes - 4U || (off & 3U) != 0U) {
        return;
    }
    *reinterpret_cast<volatile uint32_t *>(ctx->rpmh.virt + static_cast<uintptr_t>(off)) = val;
    xnuDsbSy();
}

void xnuRpmhDelayUs(void *rawCtx, uint32_t us) {
    (void)rawCtx;
    IODelay(us);
}

bool voteTouchQup1RpmhBcm(XnuTouchHwContext *hw) {
    if (!hw) {
        return false;
    }
    if (!hw->rpmh.virt &&
        !mapMmioWindow(TB376FC_APPS_RSC_DRV2_BASE, TB376FC_APPS_RSC_DRV2_SIZE, &hw->rpmh)) {
        IOLog("[tb376fc-touch] step=20a rpmh map 0x17a20000 failed\n");
        return false;
    }
    Tb376fcRpmhIoOps io{};
    io.ctx = hw;
    io.rd32 = xnuRpmhRd32;
    io.wr32 = xnuRpmhWr32;
    io.delayUs = xnuRpmhDelayUs;
    Tb376fcRpmhVoteResult res{};
    const bool ok = tb376fcRpmhVoteQup1Active(&io, &res);
    IOLog("[tb376fc-touch] step=20a rpmh ok=%d id=0x%x v=%u tcs=%u st=%x->%x irq=%x cs=(%x,%x,%x)\n",
          ok ? 1 : 0,
          static_cast<unsigned>(res.rscId),
          static_cast<unsigned>(res.majorVer),
          static_cast<unsigned>(res.chosenTcs),
          static_cast<unsigned>(res.statusBefore),
          static_cast<unsigned>(res.statusAfter),
          static_cast<unsigned>(res.irqStatus),
          static_cast<unsigned>(res.cmdStatus[0]),
          static_cast<unsigned>(res.cmdStatus[1]),
          static_cast<unsigned>(res.cmdStatus[2]));
    return ok;
}

bool enableTouchGccClocks(XnuTouchHwContext *hw) {
    if (!hw) {
        return false;
    }
    if (!hw->gcc.virt && !mapMmioWindow(kGccBase, kGccWindow, &hw->gcc)) {
        IOLog("[tb376fc-touch] ERROR: failed to map GCC 0x00100000\n");
        return false;
    }

    uint32_t gpll0 = 0U;
    uint32_t vote1 = 0U;
    if (!xnuGccRead32(hw, kGccGpll0EnaOff, &gpll0) ||
        !xnuGccRead32(hw, kGccApcsVote1Off, &vote1)) {
        IOLog("[tb376fc-touch] ERROR: failed to read GCC gpll0/vote1\n");
        return false;
    }

    if ((gpll0 & 0x1U) == 0U) {
        if (!xnuGccWrite32(hw, kGccGpll0EnaOff, gpll0 | 0x1U)) {
            return false;
        }
        xnuDsbSy();
    }
    if ((vote1 & kGccQup1Se4VoteMask) != kGccQup1Se4VoteMask) {
        if (!xnuGccWrite32(hw, kGccApcsVote1Off, vote1 | kGccQup1Se4VoteMask)) {
            return false;
        }
        xnuDsbSy();
    }

    uint32_t haltVals[5]{};
    bool allReady = true;
    for (size_t idx = 0U; idx < 5U; ++idx) {
        bool ready = false;
        for (uint32_t poll = 0U; poll < 5000U; ++poll) {
            uint32_t val = 0U;
            if (!xnuGccRead32(hw, kGccHaltRegs[idx], &val)) {
                return false;
            }
            haltVals[idx] = val;
            if ((val & (1U << 31)) == 0U) {
                ready = true;
                break;
            }
            IODelay(1U);
        }
        if (!ready) {
            allReady = false;
        }
    }

    uint32_t postGpll0 = 0U;
    uint32_t postVote1 = 0U;
    uint32_t s4CmdRcgr = 0U;
    uint32_t s4CfgRcgr = 0U;
    uint32_t s4CmdDfsr = 0U;
    (void)xnuGccRead32(hw, kGccGpll0EnaOff, &postGpll0);
    (void)xnuGccRead32(hw, kGccApcsVote1Off, &postVote1);
    (void)xnuGccRead32(hw, 0x183dcU, &s4CmdRcgr);
    (void)xnuGccRead32(hw, 0x183e0U, &s4CfgRcgr);
    (void)xnuGccRead32(hw, 0x183f0U, &s4CmdDfsr);
    IOLog("[tb376fc-touch] step=20b gcc gpll0=0x%08x vote1=0x%08x s4=(%x,%x,%x)\n",
          static_cast<unsigned>(postGpll0),
          static_cast<unsigned>(postVote1),
          static_cast<unsigned>(s4CmdRcgr),
          static_cast<unsigned>(s4CfgRcgr),
          static_cast<unsigned>(s4CmdDfsr));
    IOLog("[tb376fc-touch] step=20c halt=(%x,%x,%x,%x,%x) ok=%d\n",
          static_cast<unsigned>(haltVals[0]),
          static_cast<unsigned>(haltVals[1]),
          static_cast<unsigned>(haltVals[2]),
          static_cast<unsigned>(haltVals[3]),
          static_cast<unsigned>(haltVals[4]),
          allReady ? 1 : 0);
    return allReady;
}

void xnuDmaCacheCleanInval(void *rawCtx, void *va, size_t bytes) {
    (void)rawCtx;
    if (!va || !bytes) {
        return;
    }
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uintptr_t line = static_cast<uintptr_t>(4U) << ((ctr >> 16) & 15U);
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
#else
    (void)bytes;
#endif
}

bool xnuSmmuRead32(const XnuTouchHwContext *ctx, uint64_t off, uint32_t *outVal) {
    if (!ctx || !outVal || !ctx->smmu.virt ||
        off > ctx->smmu.bytes - 4ULL || (off & 3ULL) != 0ULL) {
        return false;
    }
    *outVal = *reinterpret_cast<volatile uint32_t *>(
        ctx->smmu.virt + static_cast<uintptr_t>(off));
    return true;
}

bool xnuSmmuWrite32(const XnuTouchHwContext *ctx, uint64_t off, uint32_t val) {
    if (!ctx || !ctx->smmu.virt ||
        off > ctx->smmu.bytes - 4ULL || (off & 3ULL) != 0ULL) {
        return false;
    }
    *reinterpret_cast<volatile uint32_t *>(
        ctx->smmu.virt + static_cast<uintptr_t>(off)) = val;
    return true;
}

uint32_t smmuDecodeAddrBits(uint32_t code) {
    switch (code & 0xfU) {
        case 0U: return 32U;
        case 1U: return 36U;
        case 2U: return 40U;
        case 3U: return 42U;
        case 4U: return 44U;
        case 5U: return 48U;
        default: return 0U;
    }
}

bool clearSmmuSmrSlot(XnuTouchHwContext *hw, uint32_t slot, uint32_t useExids) {
    if (useExids) {
        if (!xnuSmmuWrite32(hw, kSmmuGr0S2crBase + 4ULL * slot, (2U << 16))) {
            return false;
        }
        xnuDsbSy();
        if (!xnuSmmuWrite32(hw, kSmmuGr0SmrBase + 4ULL * slot, 0U)) {
            return false;
        }
        xnuDsbSy();
        return true;
    }
    if (!xnuSmmuWrite32(hw, kSmmuGr0SmrBase + 4ULL * slot, 0U)) {
        return false;
    }
    xnuDsbSy();
    uint32_t val = 0U;
    if (!xnuSmmuRead32(hw, kSmmuGr0SmrBase + 4ULL * slot, &val) || (val & (1U << 31)) != 0U) {
        IOLog("[tb376fc-touch] ERROR: SMMU failed to clear reused SMR slot=%u\n",
              static_cast<unsigned>(slot));
        return false;
    }
    return true;
}

bool programSmmuSmrSlot(
    XnuTouchHwContext *hw,
    uint32_t slot,
    uint32_t sid,
    uint32_t bank,
    uint32_t useExids) {
    if (useExids) {
        if (!xnuSmmuWrite32(hw, kSmmuGr0S2crBase + 4ULL * slot, bank)) {
            return false;
        }
        xnuDsbSy();
        if (!xnuSmmuWrite32(hw, kSmmuGr0SmrBase + 4ULL * slot, sid)) {
            return false;
        }
        xnuDsbSy();
        if (!xnuSmmuWrite32(hw, kSmmuGr0S2crBase + 4ULL * slot, (1U << 10) | bank)) {
            return false;
        }
    } else {
        if (!xnuSmmuWrite32(hw, kSmmuGr0S2crBase + 4ULL * slot, bank)) {
            return false;
        }
        xnuDsbSy();
        if (!xnuSmmuWrite32(hw, kSmmuGr0SmrBase + 4ULL * slot, (1U << 31) | sid)) {
            return false;
        }
    }
    xnuDsbSy();
    return true;
}

bool configureTouchSmmuBypass(XnuTouchHwContext *hw) {
    if (!hw) {
        return false;
    }
    if (!hw->smmu.virt && !mapMmioWindow(kAppsSmmuBase, kAppsSmmuWindow, &hw->smmu)) {
        IOLog("[tb376fc-touch] ERROR: failed to map Apps SMMU 0x15000000\n");
        return false;
    }

    uint32_t scr0 = 0U, idr0 = 0U, idr1 = 0U, idr2 = 0U, sgfsr = 0U;
    if (!xnuSmmuRead32(hw, kSmmuGr0sCR0, &scr0) ||
        !xnuSmmuRead32(hw, kSmmuGr0Idr0, &idr0) ||
        !xnuSmmuRead32(hw, kSmmuGr0Idr1, &idr1) ||
        !xnuSmmuRead32(hw, kSmmuGr0Idr2, &idr2) ||
        !xnuSmmuRead32(hw, kSmmuGr0sGFSR, &sgfsr)) {
        IOLog("[tb376fc-touch] ERROR: failed to read Apps SMMU global registers\n");
        return false;
    }

    const uint32_t numCb = idr1 & 0xffU;
    const uint32_t numS2Cb = (idr1 >> 16) & 0xffU;
    const uint32_t numSmrg = idr0 & 0xffU;
    const uint32_t exids = (idr0 >> 8) & 1U;
    const uint32_t useExids = (exids != 0U && (scr0 & (1U << 3)) != 0U) ? 1U : 0U;
    const uint32_t sms = (idr0 >> 27) & 1U;
    const uint32_t pageShift = (idr1 & (1U << 31)) ? 16U : 12U;
    const uint64_t pageSize = 1ULL << pageShift;
    const uint32_t globalPages = 1U << (((idr1 >> 28) & 0x7U) + 1U);
    const uint64_t totalBytes = (static_cast<uint64_t>(globalPages) + static_cast<uint64_t>(numCb)) * pageSize;

    const uint32_t iasBits = smmuDecodeAddrBits(idr2 & 0xfU);
    const uint32_t oasBits = smmuDecodeAddrBits((idr2 >> 4) & 0xfU);
    const uint32_t ubsBits = smmuDecodeAddrBits((idr2 >> 8) & 0xfU);

    const bool boundsOk =
        (numCb > 0U) &&
        (numCb <= 255U) &&
        (numS2Cb <= numCb) &&
        (numSmrg > 0U) &&
        (static_cast<uint64_t>(kSmmuGr0S2crBase) + 4ULL * numSmrg <= kAppsSmmuWindow) &&
        (pageSize + static_cast<uint64_t>(kSmmuGr1Cba2rOff) + 4ULL * numCb <=
         static_cast<uint64_t>(globalPages) * pageSize) &&
        (totalBytes <= kAppsSmmuWindow);
    const bool highDramCovered = (iasBits >= 36U) && (oasBits >= 36U) && (ubsBits >= 36U);
    const bool sgfsrClean = (sgfsr == 0U);

    if (!boundsOk || !highDramCovered || sms == 0U || !sgfsrClean) {
        IOLog("[tb376fc-touch] ERROR: SMMU precheck failed bnd=%u dram=%u sms=%u sgfsr=0x%x "
              "cb=%u s2cb=%u smrg=%u\n",
              boundsOk ? 1U : 0U,
              highDramCovered ? 1U : 0U,
              static_cast<unsigned>(sms),
              static_cast<unsigned>(sgfsr),
              static_cast<unsigned>(numCb),
              static_cast<unsigned>(numS2Cb),
              static_cast<unsigned>(numSmrg));
        return false;
    }

    uint8_t bankRefCount[256]{};
    int32_t faultFreeSlots[2]{ -1, -1 };
    int32_t zeroFreeSlots[2]{ -1, -1 };
    uint32_t faultFreeCount = 0U;
    uint32_t zeroFreeCount = 0U;

    int32_t seSmrSlot = -1;
    uint32_t seSmrCount = 0U;
    uint32_t seS2crVal = 0U;
    bool seMaskedOrShared = false;

    int32_t gpiSmrSlot = -1;
    uint32_t gpiSmrCount = 0U;
    uint32_t gpiS2crVal = 0U;
    bool gpiMaskedOrShared = false;

    for (uint32_t i = 0U; i < numSmrg; ++i) {
        uint32_t smr = 0U;
        uint32_t s2cr = 0U;
        if (!xnuSmmuRead32(hw, kSmmuGr0SmrBase + 4ULL * i, &smr) ||
            !xnuSmmuRead32(hw, kSmmuGr0S2crBase + 4ULL * i, &s2cr)) {
            IOLog("[tb376fc-touch] ERROR: SMMU SMR/S2CR read failed at slot=%u\n",
                  static_cast<unsigned>(i));
            return false;
        }
        const bool valid = useExids ? ((s2cr & (1U << 10)) != 0U) : ((smr & (1U << 31)) != 0U);
        const uint32_t mask = useExids ? ((smr >> 16) & 0xffffU) : ((smr >> 16) & 0x7fffU);
        const uint32_t id = useExids ? (smr & 0xffffU) : (smr & 0x7fffU);
        const uint32_t s2crType = (s2cr >> 16) & 0x3U;

        if (valid) {
            const uint32_t cbndx = s2cr & 0xffU;
            if (s2crType == 0U && cbndx < numCb && bankRefCount[cbndx] < 255U) {
                bankRefCount[cbndx] += 1U;
            }
            if (((kTouchSmmuSidSe ^ id) & ~mask) == 0U) {
                if (seSmrCount == 0U) {
                    seSmrSlot = static_cast<int32_t>(i);
                    seS2crVal = s2cr;
                }
                seSmrCount += 1U;
                if (mask != 0U || id != kTouchSmmuSidSe) {
                    seMaskedOrShared = true;
                }
            }
            if (((kTouchSmmuSidGpi ^ id) & ~mask) == 0U) {
                if (gpiSmrCount == 0U) {
                    gpiSmrSlot = static_cast<int32_t>(i);
                    gpiS2crVal = s2cr;
                }
                gpiSmrCount += 1U;
                if (mask != 0U || id != kTouchSmmuSidGpi) {
                    gpiMaskedOrShared = true;
                }
            }
        } else if (i != 0U) {
            // Never touch slot 0 (reserved/owned by UFS SID 0x60)
            if (s2crType == 2U && faultFreeCount < 2U) {
                faultFreeSlots[faultFreeCount++] = static_cast<int32_t>(i);
            } else if (s2cr == 0U && zeroFreeCount < 2U) {
                zeroFreeSlots[zeroFreeCount++] = static_cast<int32_t>(i);
            }
        }
    }

    if (seSmrCount > 1U || seMaskedOrShared || gpiSmrCount > 1U || gpiMaskedOrShared) {
        IOLog("[tb376fc-touch] ERROR: SMMU SID match conflict "
              "(se_cnt=%u se_msk=%u gpi_cnt=%u gpi_msk=%u)\n",
              static_cast<unsigned>(seSmrCount),
              seMaskedOrShared ? 1U : 0U,
              static_cast<unsigned>(gpiSmrCount),
              gpiMaskedOrShared ? 1U : 0U);
        return false;
    }

    auto pickFreeSlot = [&](int32_t excludeSlot) -> int32_t {
        for (uint32_t k = 0U; k < faultFreeCount; ++k) {
            if (faultFreeSlots[k] >= 0 && faultFreeSlots[k] != excludeSlot) {
                return faultFreeSlots[k];
            }
        }
        for (uint32_t k = 0U; k < zeroFreeCount; ++k) {
            if (zeroFreeSlots[k] >= 0 && zeroFreeSlots[k] != excludeSlot) {
                return zeroFreeSlots[k];
            }
        }
        return -1;
    };

    const bool reusedSeSmr = (seSmrCount == 1U);
    const bool reusedGpiSmr = (gpiSmrCount == 1U);
    const int32_t slotSe = reusedSeSmr ? seSmrSlot : pickFreeSlot(-1);
    const int32_t slotGpi = reusedGpiSmr ? gpiSmrSlot : pickFreeSlot(slotSe);

    // Check if an existing exclusive non-zero bank is already bound to SID 0xa3 or 0xb6
    int32_t targetBank = -1;
    bool needBankInit = false;
    if (reusedSeSmr && ((seS2crVal >> 16) & 0x3U) == 0U) {
        const uint32_t b = seS2crVal & 0xffU;
        if (b >= numS2Cb && b < numCb && b != 0U) {
            const bool onlyTouch =
                (bankRefCount[b] == 1U) ||
                (reusedGpiSmr && ((gpiS2crVal >> 16) & 0x3U) == 0U &&
                 (gpiS2crVal & 0xffU) == b && bankRefCount[b] == 2U);
            if (onlyTouch) {
                targetBank = static_cast<int32_t>(b);
            }
        }
    } else if (reusedGpiSmr && ((gpiS2crVal >> 16) & 0x3U) == 0U) {
        const uint32_t b = gpiS2crVal & 0xffU;
        if (b >= numS2Cb && b < numCb && b != 0U && bankRefCount[b] == 1U) {
            targetBank = static_cast<int32_t>(b);
        }
    }

    // Prefer highest unreferenced non-zero bank (e.g. bank 82 on TB376FC) so UFS bank 0 is never touched.
    if (targetBank < 0 && numCb > numS2Cb) {
        uint32_t b = numCb;
        while (b > numS2Cb) {
            --b;
            if (b == 0U || bankRefCount[b] != 0U) {
                continue;
            }
            uint32_t cbar = 0U;
            uint32_t cba2r = 0U;
            uint32_t sctlr = 0U;
            const uint64_t cbOff = (static_cast<uint64_t>(globalPages) + b) * pageSize;
            if (!xnuSmmuRead32(hw, pageSize + 4ULL * b, &cbar) ||
                !xnuSmmuRead32(hw, pageSize + kSmmuGr1Cba2rOff + 4ULL * b, &cba2r) ||
                !xnuSmmuRead32(hw, cbOff + kSmmuCbSctlrOff, &sctlr)) {
                IOLog("[tb376fc-touch] ERROR: SMMU CB read failed at bank=%u\n",
                      static_cast<unsigned>(b));
                return false;
            }
            if (cbar == kSmmuCbarS1Bypass && (cba2r & 1U) != 0U && (sctlr & 1U) == 0U) {
                targetBank = static_cast<int32_t>(b);
                needBankInit = false;
                break;
            }
            if ((sctlr & 1U) == 0U) {
                // On SM8735, idle unreferenced banks (e.g. bank 82, verified sgfsr=0 cbfsr=0x400 in Run 4)
                // carry non-zero default CBAR; require only bankRefCount==0 and MMU disabled (SCTLR.M==0).
                targetBank = static_cast<int32_t>(b);
                needBankInit = true;
                break;
            }
        }
    } else if (targetBank >= 0) {
        uint32_t cbar = 0U, cba2r = 0U, sctlr = 0U;
        const uint32_t b = static_cast<uint32_t>(targetBank);
        const uint64_t cbOff = (static_cast<uint64_t>(globalPages) + b) * pageSize;
        if (!xnuSmmuRead32(hw, pageSize + 4ULL * b, &cbar) ||
            !xnuSmmuRead32(hw, pageSize + kSmmuGr1Cba2rOff + 4ULL * b, &cba2r) ||
            !xnuSmmuRead32(hw, cbOff + kSmmuCbSctlrOff, &sctlr)) {
            return false;
        }
        needBankInit = !(cbar == kSmmuCbarS1Bypass && (cba2r & 1U) != 0U && (sctlr & 1U) == 0U);
    }

    IOLog("[tb376fc-touch] step=23a smmu sid0=0xa3 slot0=%d sid1=0xb6 slot1=%d bank=%d init=%d cb=%u s2cb=%u\n",
          static_cast<int>(slotSe),
          static_cast<int>(slotGpi),
          static_cast<int>(targetBank),
          needBankInit ? 1 : 0,
          static_cast<unsigned>(numCb),
          static_cast<unsigned>(numS2Cb));
    if (slotSe < 0 || slotGpi < 0 || slotSe == slotGpi || targetBank <= 0) {
        IOLog("[tb376fc-touch] ERROR: SMMU no valid slots/bank for SID 0xa3+0xb6 (slot0=%d slot1=%d bank=%d)\n",
              static_cast<int>(slotSe),
              static_cast<int>(slotGpi),
              static_cast<int>(targetBank));
        return false;
    }

    const uint32_t uSlotSe = static_cast<uint32_t>(slotSe);
    const uint32_t uSlotGpi = static_cast<uint32_t>(slotGpi);
    const uint32_t bank = static_cast<uint32_t>(targetBank);
    const uint64_t gr1Base = pageSize;
    const uint64_t cbBase = (static_cast<uint64_t>(globalPages) + bank) * pageSize;

    if (reusedSeSmr && !clearSmmuSmrSlot(hw, uSlotSe, useExids)) {
        return false;
    }
    if (reusedGpiSmr && !clearSmmuSmrSlot(hw, uSlotGpi, useExids)) {
        return false;
    }

    if (needBankInit) {
        if (!xnuSmmuWrite32(hw, cbBase + kSmmuCbSctlrOff, 0U)) {
            return false;
        }
        xnuDsbSy();
        if (!xnuSmmuWrite32(hw, gr1Base + 4ULL * bank, kSmmuCbarS1Bypass) ||
            !xnuSmmuWrite32(hw, gr1Base + kSmmuGr1Cba2rOff + 4ULL * bank, kSmmuCba2rVa64)) {
            return false;
        }
        xnuDsbSy();
    }

    if (!programSmmuSmrSlot(hw, uSlotSe, kTouchSmmuSidSe, bank, useExids) ||
        !programSmmuSmrSlot(hw, uSlotGpi, kTouchSmmuSidGpi, bank, useExids)) {
        return false;
    }

    uint32_t verifyVal = 0U;
    if (!xnuSmmuRead32(hw, cbBase + kSmmuCbSctlrOff, &verifyVal) || (verifyVal & 1U) != 0U ||
        !xnuSmmuRead32(hw, gr1Base + 4ULL * bank, &verifyVal) || verifyVal != kSmmuCbarS1Bypass ||
        !xnuSmmuRead32(hw, gr1Base + kSmmuGr1Cba2rOff + 4ULL * bank, &verifyVal) || (verifyVal & 1U) == 0U) {
        IOLog("[tb376fc-touch] ERROR: SMMU S1 bypass readback mismatch (slot0=%u slot1=%u bank=%u)\n",
              static_cast<unsigned>(uSlotSe),
              static_cast<unsigned>(uSlotGpi),
              static_cast<unsigned>(bank));
        return false;
    }

    uint32_t cbFsr = 0U;
    if (!xnuSmmuRead32(hw, cbBase + kSmmuCbFsrOff, &cbFsr)) {
        return false;
    }
    if ((cbFsr & kSmmuCbFsrFaultMask) != 0U) {
        if (!xnuSmmuWrite32(hw, cbBase + kSmmuCbFsrOff, cbFsr & kSmmuCbFsrFaultMask)) {
            return false;
        }
        xnuDsbSy();
    }

    uint32_t postSgfsr = 0U;
    uint32_t postCbFsr = 0U;
    if (!xnuSmmuRead32(hw, kSmmuGr0sGFSR, &postSgfsr) ||
        !xnuSmmuRead32(hw, cbBase + kSmmuCbFsrOff, &postCbFsr)) {
        return false;
    }
    IOLog("[tb376fc-touch] step=23b smmu sid0=0xa3 slot0=%d sid1=0xb6 slot1=%d bank=%d sgfsr=0x%x cbfsr=0x%x\n",
          static_cast<int>(slotSe),
          static_cast<int>(slotGpi),
          static_cast<int>(targetBank),
          static_cast<unsigned>(postSgfsr),
          static_cast<unsigned>(postCbFsr));
    hw->smmuBank = targetBank;
    hw->smmuGlobalPages = globalPages;
    hw->smmuPageSize = pageSize;
    return (postSgfsr == 0U) && ((postCbFsr & kSmmuCbFsrFaultMask) == 0U);
}

bool allocContiguousSpiDmaBuffer(
    size_t bytes,
    IOBufferMemoryDescriptor **outDesc,
    uint8_t **outVirt,
    uint64_t *outPhys) {
    if (!outDesc || !outVirt || !outPhys || bytes == 0U) {
        return false;
    }
    *outDesc = nullptr;
    *outVirt = nullptr;
    *outPhys = 0ULL;

    const IOOptionBits opts =
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryMapperNone) |
        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, static_cast<mach_vm_size_t>(bytes), kTouchSpiDmaPhysMask);
    if (!desc) {
        return false;
    }
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        return false;
    }
    IOByteCount segLen = 0;
    const addr64_t phys = desc->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    uint8_t *virt = static_cast<uint8_t *>(desc->getBytesNoCopy());
    if (!phys || (phys & 0xfffULL) != 0ULL || segLen < bytes || !virt) {
        (void)desc->complete();
        desc->release();
        return false;
    }
    memset(virt, 0, bytes);
    xnuDmaCacheCleanInval(nullptr, virt, bytes);
    *outDesc = desc;
    *outVirt = virt;
    *outPhys = static_cast<uint64_t>(phys);
    return true;
}

struct XnuTouchBusCtx {
    bool useGpi;
    struct geni_spi *geni;
    Tb376fcQupGpiSpi *gpi;
};

int xnuNtBusXfer(void *rawCtx, const uint8_t *tx, uint8_t *rx, size_t len) {
    XnuTouchBusCtx *ctx = static_cast<XnuTouchBusCtx *>(rawCtx);
    if (!ctx || !tx || len == 0U) {
        return GENI_ERR_PARAM;
    }
    if (ctx->useGpi) {
        if (!ctx->gpi) {
            return TB376FC_GPI_ERR_PARAM;
        }
        return tb376fcGpiSpiTransfer(ctx->gpi, tx, rx, len, 0);
    }
    if (!ctx->geni) {
        return GENI_ERR_PARAM;
    }
    return geni_spi_transfer(ctx->geni, tx, rx, len, 0);
}

void xnuNtDelayUs(void *rawCtx, uint32_t us) {
    (void)rawCtx;
    uint32_t sleepMs = 0U;
    uint32_t spinUs = 0U;
    tb376fcStylusSplitDelayUs(us, &sleepMs, &spinUs);
    if (sleepMs > 0U) {
        IOSleep(sleepMs);
    }
    if (spinUs > 0U) {
        IODelay(spinUs);
    }
}

bool configureActiveTouchTlmm(XnuTouchHwContext *hw) {
    if (!hw || !hw->allowTlmmWrites) {
        return false;
    }
    // QUPv3_1 SE4 (spi4): gpio16..19 -> qup1_se4_l0..l3 (func=1 in pinctrl-tuna, 6 mA -> drv=2, bias-disable -> pull=0).
    // Per pinctrl-msm.ko msm_pinmux_set_mux (0x1b68..0x1b88):
    // preserve upper bits and set bit 12 (EGPIO_ENABLE=1) whenever bit 11 (EGPIO_PRESENT) is set
    // (gpio16 MISO & gpio17 MOSI on SM8735); clearing bit 12 routes those pins away from APPS TLMM/QUP!
    constexpr uint32_t kSpiPinCfg =
        (0U & TB376FC_TLMM_CFG_PULL_MASK) |
        (1U << TB376FC_TLMM_CFG_FUNC_SHIFT) |
        (2U << TB376FC_TLMM_CFG_DRV_SHIFT);
    constexpr uint32_t kPinCfgClearMask =
        TB376FC_TLMM_CFG_PULL_MASK |
        (TB376FC_TLMM_CFG_FUNC_MASK << TB376FC_TLMM_CFG_FUNC_SHIFT) |
        (TB376FC_TLMM_CFG_DRV_MASK << TB376FC_TLMM_CFG_DRV_SHIFT) |
        TB376FC_TLMM_CFG_OE_BIT;
    constexpr uint32_t kEgpioPresentBit = (1U << 11);
    constexpr uint32_t kEgpioEnableBit = (1U << 12);
    constexpr uint32_t kFuncMask = TB376FC_TLMM_CFG_FUNC_MASK << TB376FC_TLMM_CFG_FUNC_SHIFT;
    for (uint32_t gpio = 16U; gpio <= 19U; ++gpio) {
        uint64_t cfgPhys = 0ULL;
        uint32_t curCfg = 0U;
        if (tb376fcTouchTlmmGpioPhysAddr(gpio, TB376FC_TLMM_REG_CFG, &cfgPhys) != TB376FC_TOUCH_OK ||
            xnuTlmmRead32(hw, cfgPhys, &curCfg) != 0) {
            IOLog("[tb376fc-touch] step=21 tlmm read gpio%u failed\n", static_cast<unsigned>(gpio));
            return false;
        }
        uint32_t targetCfg = (curCfg & ~kPinCfgClearMask) | kSpiPinCfg;
        if ((curCfg & kEgpioPresentBit) != 0U) {
            targetCfg |= kEgpioEnableBit;
        }
        const uint32_t curFunc = (curCfg >> TB376FC_TLMM_CFG_FUNC_SHIFT) & TB376FC_TLMM_CFG_FUNC_MASK;
        IOLog("[tb376fc-touch] step=21 gpio%u cfg=0x%08x func=%u oe=%u -> 0x%08x\n",
              static_cast<unsigned>(gpio),
              static_cast<unsigned>(curCfg),
              static_cast<unsigned>(curFunc),
              static_cast<unsigned>((curCfg & TB376FC_TLMM_CFG_OE_BIT) ? 1U : 0U),
              static_cast<unsigned>(targetCfg));
        if (targetCfg != curCfg) {
            if (xnuTlmmWrite32(hw, cfgPhys, targetCfg) != 0) {
                return false;
            }
        }
    }
    // Touch IRQ gpio176: GPIO input (func=0, oe=0), preserving existing bias pull.
    uint64_t irqCfgPhys = 0ULL;
    uint32_t irqCfg = 0U;
    if (tb376fcTouchTlmmGpioPhysAddr(TB376FC_TOUCH_IRQ_GPIO, TB376FC_TLMM_REG_CFG, &irqCfgPhys) != TB376FC_TOUCH_OK ||
        xnuTlmmRead32(hw, irqCfgPhys, &irqCfg) != 0) {
        IOLog("[tb376fc-touch] step=21 tlmm read gpio176 failed\n");
        return false;
    }
    const uint32_t newIrqCfg = irqCfg & ~(kFuncMask | TB376FC_TLMM_CFG_OE_BIT);
    IOLog("[tb376fc-touch] step=21 gpio176 cfg=0x%08x target=0x%08x\n",
          static_cast<unsigned>(irqCfg), static_cast<unsigned>(newIrqCfg));
    if (newIrqCfg != irqCfg) {
        IOLog("[tb376fc-touch] step=22 writing gpio176 cfg=0x%08x\n",
              static_cast<unsigned>(newIrqCfg));
        return xnuTlmmWrite32(hw, irqCfgPhys, newIrqCfg) == 0;
    }
    return true;
}
#endif  // TB376FC_WITH_ORIGINAL_HID_ABI

#ifndef TB376FC_WITH_ORIGINAL_HID_ABI
void logProbeResult(const Tb376fcTouchProbeResult &r) {
    IOLog("[tb376fc-touch] probe status=%d proto=%u fw=0x%08x qup_ver=0x%08x if_dis=0x%x "
          "fifo=(%u x %u) clk_cfg=0x%08x clk_en=%d div=%u clk_sel=%u dma=%u\n",
          r.status,
          static_cast<unsigned>(r.spiInfo.protocol),
          static_cast<unsigned>(r.spiInfo.fw_revision),
          static_cast<unsigned>(r.spiInfo.qup_hw_version),
          static_cast<unsigned>(r.spiInfo.if_disable),
          r.spiInfo.tx_fifo_depth,
          r.spiInfo.fifo_width_bits,
          static_cast<unsigned>(r.serMClkCfg),
          r.clockEnabled,
          static_cast<unsigned>(r.clockDiv),
          static_cast<unsigned>(r.geniClkSel),
          static_cast<unsigned>(r.dmaModeEn));
    IOLog("[tb376fc-touch] gpio irq176=(func=%u pull=%u oe=%u in=%u intr=0x%x) "
          "rst189=(func=%u oe=%u in=%u out=%u) cs19=(func=%u oe=%u in=%u) hall135=(in=%u)\n",
          r.irqGpio.funcSel, r.irqGpio.pull, r.irqGpio.outputEnable, r.irqGpio.inLevel,
          static_cast<unsigned>(r.irqGpio.intrStatus),
          r.resetGpio.funcSel, r.resetGpio.outputEnable, r.resetGpio.inLevel, r.resetGpio.outLevel,
          r.csGpio.funcSel, r.csGpio.outputEnable, r.csGpio.inLevel,
          r.hallGpio.inLevel);
    if (r.spiXferAttempted) {
        IOLog("[tb376fc-touch] ro-spi status=%d cmd=0x%02x id=%02x%02x%02x%02x "
              "fw=%02x%02x%02x%02x blocked=(spi:%u,tlmm:%u,rst:%u)\n",
              r.spiXferStatus,
              static_cast<unsigned>(r.spiReadOnlyCmd),
              r.idBytes[0], r.idBytes[1], r.idBytes[2], r.idBytes[3],
              r.fwStatusBytes[0], r.fwStatusBytes[1], r.fwStatusBytes[2], r.fwStatusBytes[3],
              static_cast<unsigned>(r.spiWriteCmdBlocked),
              static_cast<unsigned>(r.tlmmWriteBlocked),
              static_cast<unsigned>(r.resetAttempted));
    }
}
#endif  // !TB376FC_WITH_ORIGINAL_HID_ABI

void logGate4aProbeBanner(uint32_t probeMode, uint32_t holdSec, const Tb376fcTouchProbeResult &r) {
    IOLog("===== [tb376fc-touch] GATE 4A READ-ONLY PROBE =====\n");
    IOLog("[tb376fc-touch] mode=%u status=%d hold=%us\n",
          static_cast<unsigned>(probeMode),
          r.status,
          static_cast<unsigned>(holdSec));
    IOLog("[tb376fc-touch] se4 proto=%u ver=0x%08x clk_cfg=0x%08x clk_en=%d div=%u clk_sel=%u dma=%u "
          "wrap_ver=0x%08x if_dis=0x%x fifo=(%ux%u)\n",
          static_cast<unsigned>(r.spiInfo.protocol),
          static_cast<unsigned>(r.spiInfo.fw_revision),
          static_cast<unsigned>(r.serMClkCfg),
          r.clockEnabled,
          static_cast<unsigned>(r.clockDiv),
          static_cast<unsigned>(r.geniClkSel),
          static_cast<unsigned>(r.dmaModeEn),
          static_cast<unsigned>(r.spiInfo.qup_hw_version),
          static_cast<unsigned>(r.spiInfo.if_disable),
          r.spiInfo.tx_fifo_depth,
          r.spiInfo.fifo_width_bits);
    IOLog("[tb376fc-touch] tlmm irq176=(cfg=0x%08x in=%u func=%u pull=%u oe=%u intr=0x%x) "
          "rst189=(cfg=0x%08x in=%u out=%u func=%u oe=%u)\n",
          static_cast<unsigned>(r.irqGpio.cfg),
          r.irqGpio.inLevel,
          r.irqGpio.funcSel,
          r.irqGpio.pull,
          r.irqGpio.outputEnable,
          static_cast<unsigned>(r.irqGpio.intrStatus),
          static_cast<unsigned>(r.resetGpio.cfg),
          r.resetGpio.inLevel,
          r.resetGpio.outLevel,
          r.resetGpio.funcSel,
          r.resetGpio.outputEnable);
    IOLog("[tb376fc-touch] tlmm cs19=(cfg=0x%08x in=%u func=%u oe=%u) "
          "hall135=(cfg=0x%08x in=%u func=%u oe=%u)\n",
          static_cast<unsigned>(r.csGpio.cfg),
          r.csGpio.inLevel,
          r.csGpio.funcSel,
          r.csGpio.outputEnable,
          static_cast<unsigned>(r.hallGpio.cfg),
          r.hallGpio.inLevel,
          r.hallGpio.funcSel,
          r.hallGpio.outputEnable);
    if (r.spiXferAttempted) {
        IOLog("[tb376fc-touch] ro-spi status=%d cmd=0x%02x id=%02x%02x%02x%02x "
              "fw=%02x%02x%02x%02x blocked=(spi:%u,tlmm:%u,rst:%u)\n",
              r.spiXferStatus,
              static_cast<unsigned>(r.spiReadOnlyCmd),
              r.idBytes[0], r.idBytes[1], r.idBytes[2], r.idBytes[3],
              r.fwStatusBytes[0], r.fwStatusBytes[1], r.fwStatusBytes[2], r.fwStatusBytes[3],
              static_cast<unsigned>(r.spiWriteCmdBlocked),
              static_cast<unsigned>(r.tlmmWriteBlocked),
              static_cast<unsigned>(r.resetAttempted));
        IOLog("[tb376fc-touch] spi_summary chip_id=0x%06x fw_ver=0x%02x\n",
              static_cast<unsigned>(r.chipId24),
              static_cast<unsigned>(r.fwVersion));
    } else {
        IOLog("[tb376fc-touch] ro-spi skipped (clk_en=%d mode=%u status=%d)\n",
              r.clockEnabled,
              static_cast<unsigned>(probeMode),
              r.status);
    }
}

#endif  // !TB376FC_TOUCH_HOST_TEST

}  // namespace

#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
static void wakeTouchPollIfActive();
#endif

// Strong cross-archive C ABI exports (consumed by ProMotion & BLE HOGP).
extern "C" {

uint32_t tb376fc_touch_stylus_active(void) {
    const uint32_t inRange = __atomic_load_n(&tb376fc_stylus_in_range, __ATOMIC_ACQUIRE);
    const uint64_t lastNs = __atomic_load_n(&tb376fc_stylus_last_activity_ns, __ATOMIC_ACQUIRE);
    return tb376fcStylusIsPromoActive(inRange, lastNs, touchNowNs());
}

uint64_t tb376fc_touch_stylus_last_activity_ns(void) {
    return __atomic_load_n(&tb376fc_stylus_last_activity_ns, __ATOMIC_ACQUIRE);
}

void tb376fc_stylus_inject_ble_gesture(uint8_t gesture_mask) {
    const uint8_t liveAwake = touchIsDisplayLiveAwake() ? 1U : 0U;
    if (tb376fcStylusShouldAcceptBleGesture(gesture_mask, liveAwake) == 0U) {
        return;
    }
    const uint32_t bits = static_cast<uint32_t>(gesture_mask & TB376FC_STYLUS_BLE_MASK_ALL);
    __atomic_fetch_or(&gTb376fcStylusBlePendingMask, bits, __ATOMIC_RELEASE);
    __atomic_fetch_add(&tb376fc_stylus_ble_rx_count, 1U, __ATOMIC_RELAXED);
    const uint64_t nowNs = touchNowNs();
    if (nowNs != 0ULL) {
        __atomic_store_n(&tb376fc_stylus_last_activity_ns, nowNs, __ATOMIC_RELEASE);
    }
    __atomic_store_n(&tb376fc_promo_boost_req, 1U, __ATOMIC_RELEASE);
#if !defined(TB376FC_TOUCH_HOST_TEST)
    if (isDisplayPanelPowered()) {
        maybeNotifyPromoBoost();
    }
#endif
#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
    wakeTouchPollIfActive();
#endif
}

}  // extern "C"

#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
#include <ptrauth.h>
#include "EventDriverEdgeABI.h"
#include "OriginalHidDeviceABI.h"
#define TB376FC_TOUCH_BASE_CLASS IOHIDDevice
class Tb376fcStylusHidDevice;
#elif !defined(TB376FC_TOUCH_HOST_TEST)
#define TB376FC_TOUCH_BASE_CLASS IOService
#endif

#ifndef TB376FC_TOUCH_HOST_TEST

class Tb376fcNovatekTouchService : public TB376FC_TOUCH_BASE_CLASS {
    OSDeclareDefaultStructors(Tb376fcNovatekTouchService)

    XnuTouchHwContext hw_{};
    struct geni_spi spi_{};
    Tb376fcTouchTlmmOps tlmm_{};
    Tb376fcTouchViewportConfig viewport_{};
    IOLock *lock_{nullptr};
    bool hwMapped_{false};
    bool spiReady_{false};
    uint8_t lastHidReport_[TB376FC_TOUCH_HID_REPORT_BYTES]{};

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    Tb376fcNt36536Bus bus_{};
    Tb376fcNt36536FwInfo fwInfo_{};
    Tb376fcQupGpiSpi gpiSpi_{};
    XnuTouchBusCtx busCtx_{};
    bool hasFwInfo_{false};
    IOBufferMemoryDescriptor *evRingDesc_{nullptr};
    IOBufferMemoryDescriptor *txRingDesc_{nullptr};
    IOBufferMemoryDescriptor *rxRingDesc_{nullptr};
    IOBufferMemoryDescriptor *txDmaDesc_{nullptr};
    IOBufferMemoryDescriptor *rxDmaDesc_{nullptr};
    bool useGpiSpi_{false};
    bool gpiArmed_{false};
    bool dmaArmed_{false};
    thread_t pollThread_{nullptr};
    uint32_t stopping_{0U};
    uint32_t pollThreadExited_{1U};
    uint32_t activeCallers_{0U};
    uint8_t lastActiveFingerCount_{0U};
    uint8_t lastContactCount_{0U};
    Tb376fcTouchMappedContact lastContacts_[TB376FC_TOUCH_MAX_FINGERS]{};
    bool diagVerbose_{false};
    bool edgeWrapEnabled_{true};
    bool simMode_{false};
    bool simInjected_{false};
    bool displayUuidSet_{false};
    bool hidStackLogged_{false};
    uint32_t hidStackPolls_{0U};
    uint32_t touchLogCount_{0U};
    uint32_t errLogCount_{0U};
    uint32_t hbCount_{0U};
    uint32_t homeCooldownMs_{0U};
    bool bottomSwipeArmed_{false};
    uint16_t bottomSwipeStartY_{0U};
    uint32_t simPhase_{0U};
    uint32_t simCountdownMs_{0U};
    bool touchFast_{true};
    uint32_t touchIrqPol_{0U};
    uint32_t touchActiveMs_{TB376FC_TOUCH_ACTIVE_POLL_DEFAULT_MS};
    uint32_t touchIrqGate_{1U};
    bool activeIrqLatchArmed_{false};
    bool activeIrqLatchProven_{false};
    uint32_t activeIrqLatchStuck_{0U};
    Tb376fcTouchFilterHoldFilter holdFilter_{};
    Tb376fcTapWakeState tapWake_{};
    bool sdimSynced_{false};
    uint32_t sdimSwapArg_{1U};
    uint32_t holdFilterEnabled_{1U};
    uint32_t mtSelfTestArg_{0U};
    bool mtSelfTestRan_{false};

    // Active Stylus (Lenovo AP501U) state & sibling 0x0D/0x20 device
    Tb376fcStylusHidDevice *stylusDev_{nullptr};
    Tb376fcStylusConfig stylusCfg_{};
    Tb376fcStylusState stylusState_{};
    Tb376fcStylusBtnState stylusBtn_{};
    Tb376fcStylusPalmState stylusPalm_{};
    Tb376fcStylusDockState stylusDock_{};
    bool stylusReinitPending_{false};
    bool stylusDockCmdPending_{false};
    bool stylusWasPanelPowered_{true};
    uint32_t stylusLogCount_{0U};
    uint32_t palmLogCount_{0U};
    uint32_t gestureLogCount_{0U};
    uint32_t msSinceDockPoll_{0U};
    uint64_t lastStylusInitMs_{0ULL};

    // NT36536 TDDI LPWG/DeepSleep + GPIO 176 wake state
    IOLock *pollActiveLock_{nullptr};
    IOLock *lpwgWaitLock_{nullptr};
    uint32_t lpwgWaitPending_{0U};
    uint32_t tddiWakeRequested_{0U};
    uint32_t tddiDispSleepPending_{0U};
    Tb376fcTddiLpwgState tddiLpwg_;
    Tb376fcTddiCoverHoldoffState coverOpenHoldoff_{};

    bool isTouchWakeHoldoffActive(bool coverClosed, uint64_t nowMs) {
        const bool localHoldoff = tb376fcTddiCoverHoldoffTrack(&coverOpenHoldoff_, coverClosed, nowMs);
#if !defined(TB376FC_TOUCH_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
        const bool sensorHoldoff = (&tb376fc_hid2_smart_cover_open_holdoff_active != nullptr)
            ? isSmartCoverOpenHoldoffFromSensor()
            : localHoldoff;
#else
        const bool sensorHoldoff = localHoldoff;
#endif
        return sensorHoldoff || isDisplayWakeInProgress();
    }

    static void pollThreadEntry(void *arg, wait_result_t waitResult);
    void pollLoop();
    void simLoop();
    bool pollActiveEventOnce();
    void runQemuSyntheticTouchSuite();
    void runMultiTouchLiveSelfTest();
    void runAutoloopSwipeSuite(uint32_t profile);
    void trySyncDisplayUuid();
    void syncDisplayUuidAndHidStack(bool forceLog, uint32_t elapsedSec);
    void sendStylusInitCommands(const char *reason, bool blockingSettle = false);
    void sendStylusDockCommand(uint8_t docked);
    void pollStylusDockHalls(uint64_t nowMs);
    void dispatchStylusGestureAction(uint64_t nowTicks, uint64_t nowNs,
                                     const Tb376fcStylusGestureAction &act,
                                     const char *srcTag);
    void drainStylusBleAndTimers(uint64_t nowMs, uint64_t nowTicks, uint64_t nowNs);
    void cancelActiveStylusIfNeeded(const char *reason);
    void cancelContactsForSleepLocked(bool useHidCancelBit);
    Tb376fcTddiHwOps buildTddiHwOps();
    void enterTddiLpwgSleep(const char *reason);
    void exitTddiLpwgSleepLocked(const char *reason);
    void sleepInterruptibleMs(uint32_t ms, bool indefinite = false);
    int reloadFirmwareSpiOnlyLocked(uint8_t *outResetState = nullptr);
    IOReturn emitConsumerReport(uint8_t buttonMask);
    bool quiesceSeDma();
    __attribute__((noinline)) bool bringupActiveHardware();
#endif

    void cleanupHardware();
    void publishHidProperties();

public:
    bool init(OSDictionary *properties = nullptr) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    bool tryBeginExternalCall() {
        if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) {
            return false;
        }
        __atomic_fetch_add(&activeCallers_, 1U, __ATOMIC_ACQ_REL);
        return true;
    }
    void endExternalCall() {
        __atomic_fetch_sub(&activeCallers_, 1U, __ATOMIC_ACQ_REL);
    }
    void setFirmwareInfo(const Tb376fcNt36536FwInfo *fwInfo);
    void onDisplaySleepHook();
    void onDisplayPreResetHook();
    void onDisplayPostResetFwLoadHook();
    void onDisplayWakeHook();
    void wakePollWaiter();
    int tddiSpiWriteCbImpl(uint32_t addr, const uint8_t *data, size_t len);
    int tddiSpiRead8CbImpl(uint32_t addr, uint8_t *outVal);
    int tddiSpiReadEventCbImpl(uint8_t *buf, size_t len);
    int tddiTlmmRead32CbImpl(uint64_t physAddr, uint32_t *outVal);
    int tddiTlmmWrite32CbImpl(uint64_t physAddr, uint32_t val);
    void tddiCancelContactsCbImpl();
    int tddiReloadFwCbImpl();
    OSString *newTransportString() const override;
    OSString *newProductString() const override;
    IOReturn newReportDescriptor(IOMemoryDescriptor **descriptor) const override;
#else
    OSString *newTransportString() const;
    OSString *newProductString() const;
    IOReturn newReportDescriptor(IOMemoryDescriptor **descriptor) const;
#endif

    IOReturn emitHidReport(const Tb376fcTouchMappedFrame &mapped);
    IOReturn emitHidReportEx(const Tb376fcTouchMappedFrame &mapped, uint32_t palmCancelIdMask);
};

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
OSDefineMetaClassAndStructors(Tb376fcNovatekTouchService, IOHIDDevice)
#else
OSDefineMetaClassAndStructors(Tb376fcNovatekTouchService, IOService)
#endif

#if !defined(TB376FC_TOUCH_HOST_TEST)
extern "C" {
extern volatile int tb376fc_dpu_relocate_status __attribute__((weak_import));
extern volatile uint64_t tb376fc_dpu_relocated_pa __attribute__((weak_import));
}
#endif

bool Tb376fcNovatekTouchService::init(OSDictionary *properties) {
    if (!TB376FC_TOUCH_BASE_CLASS::init(properties)) {
        return false;
    }
    viewport_ = tb376fcTouchDefaultViewportConfig();
#if !defined(TB376FC_TOUCH_HOST_TEST)
    {
        PE_Video curVideo{};
        const bool relocatedFullscreen =
            (&tb376fc_dpu_relocate_status != nullptr && &tb376fc_dpu_relocated_pa != nullptr &&
             tb376fc_dpu_relocate_status == 0 && tb376fc_dpu_relocated_pa != 0ULL);
        const bool consoleFullscreen =
            (PE_current_console(&curVideo) == 0 &&
             curVideo.v_width == TB376FC_PANEL_WIDTH &&
             curVideo.v_height == TB376FC_PANEL_HEIGHT);
        if (relocatedFullscreen || consoleFullscreen) {
            viewport_.viewportX = 0U;
            viewport_.viewportY = 0U;
            viewport_.viewportWidth = TB376FC_PANEL_WIDTH;
            viewport_.viewportHeight = TB376FC_PANEL_HEIGHT;
        }
    }
#endif
    memset(lastHidReport_, 0, sizeof(lastHidReport_));
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    memset(&bus_, 0, sizeof(bus_));
    memset(&fwInfo_, 0, sizeof(fwInfo_));
    memset(&gpiSpi_, 0, sizeof(gpiSpi_));
    memset(&busCtx_, 0, sizeof(busCtx_));
    hasFwInfo_ = false;
    evRingDesc_ = nullptr;
    txRingDesc_ = nullptr;
    rxRingDesc_ = nullptr;
    txDmaDesc_ = nullptr;
    rxDmaDesc_ = nullptr;
    useGpiSpi_ = false;
    gpiArmed_ = false;
    dmaArmed_ = false;
    pollThread_ = nullptr;
    stopping_ = 0U;
    pollThreadExited_ = 1U;
    activeCallers_ = 0U;
    lastActiveFingerCount_ = 0U;
    lastContactCount_ = 0U;
    memset(lastContacts_, 0, sizeof(lastContacts_));
    diagVerbose_ = false;
    edgeWrapEnabled_ = true;
    simMode_ = false;
    simInjected_ = false;
    displayUuidSet_ = false;
    hidStackLogged_ = false;
    hidStackPolls_ = 0U;
    touchLogCount_ = 0U;
    errLogCount_ = 0U;
    hbCount_ = 0U;
    homeCooldownMs_ = 0U;
    bottomSwipeArmed_ = false;
    bottomSwipeStartY_ = 0U;
    simPhase_ = 0U;
    simCountdownMs_ = 0U;
    touchActiveMs_ = TB376FC_TOUCH_ACTIVE_POLL_DEFAULT_MS;
    touchIrqGate_ = 1U;
    activeIrqLatchArmed_ = false;
    activeIrqLatchProven_ = false;
    activeIrqLatchStuck_ = 0U;
    memset(&holdFilter_, 0, sizeof(holdFilter_));
    tb376fcTapWakeInit(&tapWake_, TB376FC_TAP_WAKE_SINGLE);
    sdimSynced_ = false;
    sdimSwapArg_ = 1U;
    holdFilterEnabled_ = 1U;
    mtSelfTestArg_ = 0U;
    mtSelfTestRan_ = false;
    stylusDev_ = nullptr;
    stylusCfg_ = tb376fcStylusDefaultConfig();
    tb376fcStylusStateInit(&stylusState_);
    tb376fcStylusBtnInit(&stylusBtn_);
    tb376fcStylusPalmInit(&stylusPalm_);
    tb376fcStylusDockInitUnarmed(&stylusDock_);
    stylusReinitPending_ = false;
    stylusDockCmdPending_ = false;
    stylusWasPanelPowered_ = true;
    stylusLogCount_ = 0U;
    palmLogCount_ = 0U;
    gestureLogCount_ = 0U;
    msSinceDockPoll_ = 0U;
    lastStylusInitMs_ = 0ULL;
    pollActiveLock_ = nullptr;
    lpwgWaitLock_ = nullptr;
    lpwgWaitPending_ = 0U;
    tddiWakeRequested_ = 0U;
    tddiDispSleepPending_ = 0U;
    tb376fcTddiLpwgInit(&tddiLpwg_, TB376FC_TDDI_LPWG_MODE_OFF);
#endif
    return true;
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
void Tb376fcNovatekTouchService::setFirmwareInfo(const Tb376fcNt36536FwInfo *fwInfo) {
    if (fwInfo) {
        fwInfo_ = *fwInfo;
        hasFwInfo_ = true;
    } else {
        memset(&fwInfo_, 0, sizeof(fwInfo_));
        hasFwInfo_ = false;
    }
}
#endif

OSString *Tb376fcNovatekTouchService::newTransportString() const {
    return OSString::withCString("SPI");
}

OSString *Tb376fcNovatekTouchService::newProductString() const {
    return OSString::withCString("TB376FC Novatek Touchscreen");
}

IOReturn Tb376fcNovatekTouchService::newReportDescriptor(IOMemoryDescriptor **descriptor) const {
    if (!descriptor) {
        return kIOReturnBadArgument;
    }
    uint8_t desc[TB376FC_TOUCH_HID_DESC_MAX_BYTES];
    size_t descLen = 0U;
    (void)viewport_;
    // 10-finger Parallel Mode Touch Screen (0x0D/0x04, tr=10, cd=1 via DigitizerCollectionDispatch)
    // with native pre-rotation portrait panel dimensions 174.0x278.0mm (matching display-rotation=270:
    // HID X = screen Y = 174mm, HID Y = screen X = 278mm) and symmetric 0..10000 logical range.
    if (tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
            TB376FC_TOUCH_FILTER_HID_LOG_MAX, TB376FC_TOUCH_FILTER_HID_LOG_MAX,
            TB376FC_TOUCH_FILTER_PHYS_SHORT_01MM, TB376FC_TOUCH_FILTER_PHYS_LONG_01MM,
            TB376FC_TOUCH_MAX_FINGERS,
            desc, sizeof(desc), &descLen) != 0) {
        return kIOReturnBadArgument;
    }
    IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(
        desc, static_cast<vm_size_t>(descLen), kIODirectionOut);
    if (!buf) {
        return kIOReturnNoMemory;
    }
    *descriptor = buf;
    return kIOReturnSuccess;
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
void Tb376fcNovatekTouchService::trySyncDisplayUuid() {
    if (displayUuidSet_) {
        return;
    }
    if (IORegistryEntry *gop = IORegistryEntry::fromPath("/arm-io/gop-display", gIODTPlane)) {
        OSObject *uuid = gop->copyProperty("IOMFBUUID");
        const char *src = "gop-display";
        if (!uuid) {
            if (OSIterator *it = gop->getChildIterator(gIOServicePlane)) {
                while (!uuid) {
                    OSObject *cObj = it->getNextObject();
                    if (!cObj) break;
                    IORegistryEntry *child = OSDynamicCast(IORegistryEntry, cObj);
                    if (!child) continue;
                    uuid = child->copyProperty("IOMFBUUID");
                    if (uuid) {
                        const OSMetaClass *mc = child->getMetaClass();
                        src = (mc && mc->getClassName()) ? mc->getClassName() : "gop-child";
                        break;
                    }
                    if (OSIterator *gIt = child->getChildIterator(gIOServicePlane)) {
                        while (!uuid) {
                            OSObject *gObj = gIt->getNextObject();
                            if (!gObj) break;
                            IORegistryEntry *grand = OSDynamicCast(IORegistryEntry, gObj);
                            if (!grand) continue;
                            uuid = grand->copyProperty("IOMFBUUID");
                            if (uuid) {
                                const OSMetaClass *gMc = grand->getMetaClass();
                                src = (gMc && gMc->getClassName()) ? gMc->getClassName() : "gop-grand";
                                break;
                            }
                        }
                        gIt->release();
                    }
                }
                it->release();
            }
        }
        if (uuid) {
            setProperty("displayUUID", uuid);
            uuid->release();
            displayUuidSet_ = true;
            IOLog("[tb376fc-touch] displayUUID synced from %s\n", src);
        }
        gop->release();
    }
}
#endif

void Tb376fcNovatekTouchService::publishHidProperties() {
    setProperty("Transport", "SPI");
    setProperty("Product", "TB376FC Novatek Touchscreen");
    setProperty("VendorID", static_cast<uint64_t>(0x0603U), 32U);
    setProperty("ProductID", static_cast<uint64_t>(0x3653U), 32U);
    setProperty("Built-In", kOSBooleanTrue);
    setProperty("DisplayIntegrated", kOSBooleanTrue);
    // Verified 24A446 IOHIDEventDriver (0xfffffe000a21620c): Touch Screen (0x0D/0x04) defaults to
    // collectionDispatch=0 unless DigitizerCollectionDispatch=true is visible in parent plane.
    setProperty("DigitizerCollectionDispatch", kOSBooleanTrue);
    setProperty("PrimaryUsagePage", static_cast<uint64_t>(0x0dU), 32U);
    setProperty("PrimaryUsage", static_cast<uint64_t>(0x04U), 32U);
    setProperty("MaxInputReportSize", static_cast<uint64_t>(TB376FC_TOUCH_HID_REPORT_BYTES), 32U);

    uint8_t desc[TB376FC_TOUCH_HID_DESC_MAX_BYTES];
    size_t descLen = 0U;
    if (tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
            TB376FC_TOUCH_FILTER_HID_LOG_MAX, TB376FC_TOUCH_FILTER_HID_LOG_MAX,
            TB376FC_TOUCH_FILTER_PHYS_SHORT_01MM, TB376FC_TOUCH_FILTER_PHYS_LONG_01MM,
            TB376FC_TOUCH_MAX_FINGERS,
            desc, sizeof(desc), &descLen) == 0) {
        OSData *descData = OSData::withBytes(desc, static_cast<unsigned int>(descLen));
        if (descData) {
            setProperty("ReportDescriptor", descData);
            descData->release();
        }
    }

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    trySyncDisplayUuid();
#else
    if (IORegistryEntry *gop = IORegistryEntry::fromPath("/arm-io/gop-display", gIODTPlane)) {
        if (OSObject *uuid = gop->copyProperty("IOMFBUUID")) {
            setProperty("displayUUID", uuid);
            uuid->release();
        }
        gop->release();
    }
#endif
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
extern "C" {
volatile uint32_t tb376fc_edge_wrapper_installed = 0U;
volatile uint32_t tb376fc_edge_events_seen = 0U;
volatile uint32_t tb376fc_edge_marked_count = 0U;
volatile uint32_t tb376fc_mt_events_2f = 0U;
volatile uint32_t tb376fc_mt_events_4f = 0U;
volatile uint32_t tb376fc_mt_max_children = 0U;
volatile uint32_t tb376fc_mt_palm_cancels = 0U;
volatile uint32_t tb376fc_uc_count = 0U;
volatile uint32_t tb376fc_uc_enqueued = 0U;
volatile uint32_t tb376fc_uc_dropped = 0U;
volatile uint32_t tb376fc_uc_last_type = 0U;
volatile uint32_t tb376fc_sim_allow_phase1 = 0U;
volatile uint32_t tb376fc_sim_phase = 0U;
}

namespace {

volatile uint32_t gTb376fcEdgeSwipeActive = 0U;
volatile uint32_t gTb376fcPalmCancelIdMask = 0U;
void *gTb376fcOrigDispatchEvent = nullptr;
void *gTb376fcCopiedEventDriverVtable[kTb376fcEventDriverVtableSlots + 3U]{};
IOService *gTb376fcWrappedDrvObj = nullptr;
void *gTb376fcOrigSignedVtable = nullptr;

static inline uint64_t blendPacDisc(const void *addr, uint16_t disc) {
    return (reinterpret_cast<uint64_t>(addr) & 0x0000ffffffffffffULL) |
           (static_cast<uint64_t>(disc) << 48);
}

static inline void **authObjVtable(void *obj) {
    uint64_t raw = *reinterpret_cast<uint64_t *>(obj);
    const uint64_t mod = blendPacDisc(obj, 0xcda1U);
    uint64_t stripped = 0ULL;
    __asm__ volatile(
        "autda %0, %2\n\t"
        "mov %1, %0\n\t"
        "xpacd %1\n\t"
        : "+r"(raw), "=&r"(stripped)
        : "r"(mod));
    return (raw == stripped && raw != 0ULL) ? reinterpret_cast<void **>(raw) : nullptr;
}

static inline void *signObjVtable(void **vt, void *obj) {
    uint64_t val = reinterpret_cast<uint64_t>(vt);
    const uint64_t mod = blendPacDisc(obj, 0xcda1U);
    __asm__ volatile("pacda %0, %1" : "+r"(val) : "r"(mod));
    return reinterpret_cast<void *>(val);
}

static inline uint64_t authCodePtr(void *signedPtr, const void *slotAddr, uint16_t disc, bool *ok) {
    uint64_t val = reinterpret_cast<uint64_t>(signedPtr);
    const uint64_t mod = blendPacDisc(slotAddr, disc);
    uint64_t stripped = 0ULL;
    __asm__ volatile(
        "autia %0, %2\n\t"
        "mov %1, %0\n\t"
        "xpaci %1\n\t"
        : "+r"(val), "=&r"(stripped)
        : "r"(mod));
    if (ok) {
        *ok = (val == stripped && val != 0ULL);
    }
    return val;
}

static inline void *signCodePtr(uint64_t rawCodeAddr, const void *slotAddr, uint16_t disc) {
    uint64_t val = rawCodeAddr;
    const uint64_t mod = blendPacDisc(slotAddr, disc);
    __asm__ volatile("pacia %0, %1" : "+r"(val) : "r"(mod));
    return reinterpret_cast<void *>(val);
}

static inline uint64_t stripCodePtr(void *fnPtr) {
    uint64_t val = reinterpret_cast<uint64_t>(fnPtr);
    __asm__ volatile("xpaci %0" : "+r"(val));
    return val;
}

static inline uint32_t hidEventGetType(void *ev) {
    void **vt = authObjVtable(ev);
    if (!vt) return 0U;
    bool ok = false;
    const uint64_t fn = authCodePtr(vt[18], &vt[18], 0x8758U, &ok);
    if (!ok) return 0U;
    register void *r0 __asm__("x0") = ev;
    __asm__ volatile("blr %1" : "+r"(r0) : "r"(fn) : "x1", "x2", "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
    return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(r0));
}

static inline OSArray *hidEventGetChildren(void *ev) {
    if (!ev) return nullptr;
    // Verified from 24A446 IOHIDEvent::appendChild (0xfffffff00a1e8930) and free (0xfffffff00a1e6908):
    // _children (OSArray *) is at offset +24 (0x18); slot 16 (+0x80) is getTimeStamp(), not getChildren().
    OSObject *raw = *reinterpret_cast<OSObject **>(static_cast<uint8_t *>(ev) + 24U);
    return raw ? OSDynamicCast(OSArray, raw) : nullptr;
}

static inline int32_t hidEventGetInt(void *ev, uint32_t field) {
    void **vt = authObjVtable(ev);
    if (!vt) return 0;
    bool ok = false;
    const uint64_t fn = authCodePtr(vt[23], &vt[23], 0x02c5U, &ok);
    if (!ok) return 0;
    register void *r0 __asm__("x0") = ev;
    register uint64_t r1 __asm__("x1") = field;
    register uint64_t r2 __asm__("x2") = 0ULL;
    __asm__ volatile("blr %3" : "+r"(r0), "+r"(r1), "+r"(r2) : "r"(fn) : "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
    return static_cast<int32_t>(reinterpret_cast<uintptr_t>(r0));
}

static inline void hidEventSetInt(void *ev, uint32_t field, int32_t value) {
    void **vt = authObjVtable(ev);
    if (!vt) return;
    bool ok = false;
    const uint64_t fn = authCodePtr(vt[24], &vt[24], 0x130eU, &ok);
    if (!ok) return;
    register void *r0 __asm__("x0") = ev;
    register uint64_t r1 __asm__("x1") = field;
    register uint64_t r2 __asm__("x2") = static_cast<uint64_t>(static_cast<int64_t>(value));
    register uint64_t r3 __asm__("x3") = 0ULL;
    __asm__ volatile("blr %4" : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3) : "r"(fn) : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
}

static void markEventFromEdge(void *ev) {
    constexpr uint32_t kFieldEventMask = (11U << 16) | 7U;
    constexpr uint32_t kFieldIsDisplayIntegrated = (11U << 16) | 22U;
    constexpr int32_t kFromEdgeTipBit = 0x800;
    const int32_t mask = hidEventGetInt(ev, kFieldEventMask);
    hidEventSetInt(ev, kFieldEventMask, mask | kFromEdgeTipBit);
    hidEventSetInt(ev, kFieldIsDisplayIntegrated, 1);
}

static void markEventPalmCancelParent(void *ev, bool setParentEventCancel) {
    // 24A446 IOHIDEvent::setIntegerValue (0xfffffe000a1ecc6c):
    // 0xb0007 = EventMask (+0x34), 0xb0018 = ChildEventMask (+0x38), 0x80 = kIOHIDDigitizerEventCancel.
    // Only set parent EventMask |= 0x80 when no active non-palm contacts remain; always propagate
    // ChildEventMask |= 0x80 so UIKit/PencilKit cancels the specific palm child(ren) cleanly.
    constexpr uint32_t kFieldEventMask = TB376FC_HID_FIELD_DIG_EVENT_MASK;
    constexpr uint32_t kFieldChildEventMask = TB376FC_HID_FIELD_DIG_CHILD_EVT_MASK;
    constexpr int32_t kCancelBit = static_cast<int32_t>(TB376FC_HID_DIG_EVT_CANCEL);
    if (setParentEventCancel) {
        const int32_t mask = hidEventGetInt(ev, kFieldEventMask);
        hidEventSetInt(ev, kFieldEventMask, mask | kCancelBit);
    }
    const int32_t cmask = hidEventGetInt(ev, kFieldChildEventMask);
    hidEventSetInt(ev, kFieldChildEventMask, cmask | kCancelBit);
}

static void markEventPalmCancelChild(void *ev) {
    // 24A446 IOHIDEvent::setIntegerValue: 0xb0004 = TransducerType (+0x2c) -> 3 = Hand (Palm),
    // 0xb0007 = EventMask (+0x34) |= 0x80 (Cancel) so UIKit/PencilKit rolls back any uncommitted dot.
    constexpr uint32_t kFieldTransducerType = TB376FC_HID_FIELD_DIG_TRANSDUCER_TYPE;
    constexpr uint32_t kFieldEventMask = TB376FC_HID_FIELD_DIG_EVENT_MASK;
    constexpr int32_t kCancelBit = static_cast<int32_t>(TB376FC_HID_DIG_EVT_CANCEL);
    hidEventSetInt(ev, kFieldTransducerType, TB376FC_HID_DIG_TRANSDUCER_HAND);
    const int32_t mask = hidEventGetInt(ev, kFieldEventMask);
    hidEventSetInt(ev, kFieldEventMask, mask | kCancelBit);
}

static void tb376fcEdgeDispatchEvent(IOService *self, void *event, uint32_t options) {
    if (event != nullptr && hidEventGetType(event) == 11U /* kIOHIDEventTypeDigitizer */) {
        __atomic_fetch_add(&tb376fc_edge_events_seen, 1U, __ATOMIC_RELAXED);
        constexpr uint32_t kFieldIsDisplayIntegrated = (11U << 16) | 22U;
        hidEventSetInt(event, kFieldIsDisplayIntegrated, 1);

        OSArray *children = hidEventGetChildren(event);
        const unsigned int nChildren = children ? children->getCount() : 0U;
        if (nChildren >= 2U) {
            __atomic_fetch_add(&tb376fc_mt_events_2f, 1U, __ATOMIC_RELAXED);
            if (nChildren >= 4U) {
                __atomic_fetch_add(&tb376fc_mt_events_4f, 1U, __ATOMIC_RELAXED);
            }
        }
        uint32_t prevMax = __atomic_load_n(&tb376fc_mt_max_children, __ATOMIC_RELAXED);
        while (nChildren > prevMax &&
               !__atomic_compare_exchange_n(&tb376fc_mt_max_children, &prevMax,
                                            static_cast<uint32_t>(nChildren), false,
                                            __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
        }

        const uint32_t cancelMask = __atomic_load_n(&gTb376fcPalmCancelIdMask, __ATOMIC_ACQUIRE);
        if (cancelMask != 0U) {
            unsigned int cancelledChildren = 0U;
            for (unsigned int i = 0U; i < nChildren; ++i) {
                if (OSObject *ch = children->getObject(i)) {
                    const int32_t cid = hidEventGetInt(ch, TB376FC_HID_FIELD_DIG_INDEX);
                    const bool idMatch =
                        (cid >= 1 && cid <= static_cast<int32_t>(TB376FC_TOUCH_MAX_FINGERS) &&
                         ((cancelMask & (1U << static_cast<uint32_t>(cid - 1))) != 0U));
                    const bool typeIsHand =
                        (hidEventGetInt(ch, TB376FC_HID_FIELD_DIG_TRANSDUCER_TYPE) ==
                         TB376FC_HID_DIG_TRANSDUCER_HAND);
                    if (idMatch || typeIsHand) {
                        markEventPalmCancelChild(ch);
                        cancelledChildren++;
                        __atomic_fetch_add(&tb376fc_mt_palm_cancels, 1U, __ATOMIC_RELAXED);
                    }
                }
            }
            if (cancelledChildren > 0U || nChildren == 0U) {
                const bool anyActiveTouch = (hidEventGetInt(event, TB376FC_HID_FIELD_DIG_TOUCH) != 0);
                markEventPalmCancelParent(event, !anyActiveTouch);
            }
        }
        if (__atomic_load_n(&gTb376fcEdgeSwipeActive, __ATOMIC_ACQUIRE) != 0U) {
            markEventFromEdge(event);
            for (unsigned int i = 0U; i < nChildren; ++i) {
                if (OSObject *ch = children->getObject(i)) {
                    if (hidEventGetInt(ch, TB376FC_HID_FIELD_DIG_TRANSDUCER_TYPE) !=
                        TB376FC_HID_DIG_TRANSDUCER_HAND) {
                        markEventFromEdge(ch);
                    }
                }
            }
            __atomic_fetch_add(&tb376fc_edge_marked_count, 1U, __ATOMIC_RELAXED);
        }
    }
    void *orig = __atomic_load_n(&gTb376fcOrigDispatchEvent, __ATOMIC_ACQUIRE);
    if (orig != nullptr) {
        const uint64_t fn = reinterpret_cast<uint64_t>(orig);
        register void *r0 __asm__("x0") = self;
        register void *r1 __asm__("x1") = event;
        register uint64_t r2 __asm__("x2") = options;
        __asm__ volatile("blr %3" : "+r"(r0), "+r"(r1), "+r"(r2) : "r"(fn) : "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
    }
}

static uint32_t sEdgeWrapInstalling = 0U;

static void installEventDriverEdgeWrapper(IOService *drv) {
    if (!drv || __atomic_load_n(&gTb376fcWrappedDrvObj, __ATOMIC_ACQUIRE) != nullptr) {
        return;
    }
    uint32_t expected = 0U;
    if (!__atomic_compare_exchange_n(
            &sEdgeWrapInstalling, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return;
    }
    if (__atomic_load_n(&gTb376fcWrappedDrvObj, __ATOMIC_ACQUIRE) != nullptr) {
        __atomic_store_n(&sEdgeWrapInstalling, 0U, __ATOMIC_RELEASE);
        return;
    }
    // Strictly verify exact class == IOHIDEventDriver BEFORE touching any PAC-authenticated
    // vtable slots: on real SM8735 (FEAT_FPACCOMBINE), a failed autia/autda raises EC=0x1C
    // synchronously instead of returning a poisoned pointer.
    const OSMetaClass *mc = drv->getMetaClass();
    const char *clsName = mc ? mc->getClassName() : nullptr;
    if (!clsName || strcmp(clsName, "IOHIDEventDriver") != 0) {
        __atomic_store_n(&sEdgeWrapInstalling, 0U, __ATOMIC_RELEASE);
        return;
    }
    void *origSignedVt = *reinterpret_cast<void *volatile *>(drv);
    void **origVt = authObjVtable(drv);
    if (!origVt) {
        __atomic_store_n(&sEdgeWrapInstalling, 0U, __ATOMIC_RELEASE);
        return;
    }
    // Verify slot 198 authenticates with 0x1134 before modifying any vtable pointer.
    bool slotOk = false;
    const uint64_t origDispatch = authCodePtr(
        origVt[kTb376fcEventDriverDispatchSlot],
        &origVt[kTb376fcEventDriverDispatchSlot],
        kTb376fcEventDriverDispatchDiv,
        &slotOk);
    if (!slotOk) {
        __atomic_store_n(&sEdgeWrapInstalling, 0U, __ATOMIC_RELEASE);
        return;
    }
    gTb376fcCopiedEventDriverVtable[0] = nullptr;
    gTb376fcCopiedEventDriverVtable[1] = nullptr;
    void **newVt = &gTb376fcCopiedEventDriverVtable[2];
    for (uint32_t i = 0U; i < kTb376fcEventDriverVtableSlots; ++i) {
        bool ok = false;
        uint64_t rawFn = authCodePtr(origVt[i], &origVt[i], kTb376fcEventDriverVtableDivs[i], &ok);
        if (!ok) {
            __atomic_store_n(&sEdgeWrapInstalling, 0U, __ATOMIC_RELEASE);
            return;  // Fail closed if any vtable slot fails PAC auth.
        }
        if (i == kTb376fcEventDriverDispatchSlot) {
            rawFn = stripCodePtr(reinterpret_cast<void *>(&tb376fcEdgeDispatchEvent));
        }
        newVt[i] = signCodePtr(rawFn, &newVt[i], kTb376fcEventDriverVtableDivs[i]);
    }
    newVt[kTb376fcEventDriverVtableSlots] = nullptr;
    drv->retain();
    __atomic_store_n(&gTb376fcOrigSignedVtable, origSignedVt, __ATOMIC_RELEASE);
    __atomic_store_n(&gTb376fcOrigDispatchEvent, reinterpret_cast<void *>(origDispatch), __ATOMIC_RELEASE);
    // Ensure newVt entries and gTb376fcOrigDispatchEvent are visible across all cores before publishing the vtable pointer.
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(reinterpret_cast<void **>(drv), signObjVtable(newVt, drv), __ATOMIC_RELEASE);
    __atomic_store_n(&gTb376fcWrappedDrvObj, drv, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_edge_wrapper_installed, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&sEdgeWrapInstalling, 0U, __ATOMIC_RELEASE);
}

static void teardownEventDriverEdgeWrapper() {
    uint32_t expected = 0U;
    while (!__atomic_compare_exchange_n(
               &sEdgeWrapInstalling, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        expected = 0U;
        IOSleep(1U);
    }
    IOService *drv = __atomic_exchange_n(&gTb376fcWrappedDrvObj, nullptr, __ATOMIC_ACQ_REL);
    void *origSignedVt = __atomic_exchange_n(&gTb376fcOrigSignedVtable, nullptr, __ATOMIC_ACQ_REL);
    __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&gTb376fcPalmCancelIdMask, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_edge_wrapper_installed, 0U, __ATOMIC_RELEASE);
    if (drv != nullptr) {
        if (origSignedVt != nullptr) {
            __atomic_store_n(reinterpret_cast<void **>(drv), origSignedVt, __ATOMIC_RELEASE);
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
        }
        drv->release();
    }
    __atomic_store_n(&sEdgeWrapInstalling, 0U, __ATOMIC_RELEASE);
}

static void registerNativeTouchScreenEventDriverPersonality() {
    static uint32_t sRegState = 0U;  // 0 = uninitialized, 1 = registering, 2 = registered
    if (__atomic_load_n(&sRegState, __ATOMIC_ACQUIRE) == 2U || !gIOCatalogue) {
        return;
    }
    uint32_t expected = 0U;
    if (!__atomic_compare_exchange_n(
            &sRegState, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return;
    }
    bool added = false;
    OSDictionary *pair = OSDictionary::withCapacity(2U);
    OSNumber *up = OSNumber::withNumber(0x0dULL, 32U);
    OSNumber *u = OSNumber::withNumber(0x04ULL, 32U);
    OSArray *pairs = OSArray::withCapacity(1U);
    OSDictionary *pers = OSDictionary::withCapacity(6U);
    OSString *bundle = OSString::withCString("com.apple.iokit.IOHIDFamily");
    OSString *cls = OSString::withCString("IOHIDEventDriver");
    OSString *prov = OSString::withCString("IOHIDInterface");
    OSNumber *score = OSNumber::withNumber(60000ULL, 32U);
    OSArray *drivers = OSArray::withCapacity(1U);
    if (pair && up && u && pairs && pers && bundle && cls && prov && score && drivers) {
        pair->setObject("DeviceUsagePage", up);
        pair->setObject("DeviceUsage", u);
        pairs->setObject(pair);
        pers->setObject("CFBundleIdentifier", bundle);
        pers->setObject("IOClass", cls);
        pers->setObject("IOProviderClass", prov);
        pers->setObject("IOProbeScore", score);
        pers->setObject("DeviceUsagePairs", pairs);
        drivers->setObject(pers);
        added = gIOCatalogue->addDrivers(drivers, false);
        IOLog("[tb376fc-touch] gIOCatalogue->addDrivers(IOHIDEventDriver 13/4, score=60000) => %u\n",
              added ? 1U : 0U);
    }
    if (drivers) drivers->release();
    if (score) score->release();
    if (prov) prov->release();
    if (cls) cls->release();
    if (bundle) bundle->release();
    if (pers) pers->release();
    if (pairs) pairs->release();
    if (u) u->release();
    if (up) up->release();
    if (pair) pair->release();
    __atomic_store_n(&sRegState, added ? 2U : 0U, __ATOMIC_RELEASE);
}

static inline void *hidEventWithType(uint64_t fn, uint32_t type, uint32_t options) {
    register uint64_t r0 __asm__("x0") = type;
    register uint64_t r1 __asm__("x1") = options;
    __asm__ volatile(
        "blr %2"
        : "+r"(r0), "+r"(r1)
        : "r"(fn)
        : "x2", "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
          "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
    return reinterpret_cast<void *>(r0);
}

static inline void *hidEventGenericGesture(uint64_t fn, uint64_t ts, uint32_t gestureType, uint32_t options) {
    register uint64_t r0 __asm__("x0") = ts;
    register uint64_t r1 __asm__("x1") = gestureType;
    register uint64_t r2 __asm__("x2") = options;
    __asm__ volatile(
        "blr %3"
        : "+r"(r0), "+r"(r1), "+r"(r2)
        : "r"(fn)
        : "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
          "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
    return reinterpret_cast<void *>(r0);
}

static inline void hidEventRelease(void *ev) {
    if (!ev) return;
    void **vt = authObjVtable(ev);
    if (!vt) return;
    bool ok = false;
    const uint64_t fn = authCodePtr(vt[TB376FC_IOHID_EVT_SLOT_RELEASE],
                                    &vt[TB376FC_IOHID_EVT_SLOT_RELEASE],
                                    TB376FC_IOHID_EVT_DIV_RELEASE, &ok);
    if (!ok) return;
    register void *r0 __asm__("x0") = ev;
    __asm__ volatile(
        "blr %1"
        : "+r"(r0)
        : "r"(fn)
        : "x1", "x2", "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
          "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
}

static inline void hidEventAppendChild(void *parent, void *child) {
    if (!parent || !child) return;
    void **vt = authObjVtable(parent);
    if (!vt) return;
    bool ok = false;
    const uint64_t fn = authCodePtr(vt[TB376FC_IOHID_EVT_SLOT_APPEND_CHILD],
                                    &vt[TB376FC_IOHID_EVT_SLOT_APPEND_CHILD],
                                    TB376FC_IOHID_EVT_DIV_APPEND_CHILD, &ok);
    if (!ok) return;
    register void *r0 __asm__("x0") = parent;
    register void *r1 __asm__("x1") = child;
    __asm__ volatile(
        "blr %2"
        : "+r"(r0), "+r"(r1)
        : "r"(fn)
        : "x2", "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
          "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
}

static inline void hidEventSetTimeStamp(void *ev, uint64_t ts) {
    if (!ev) return;
    void **vt = authObjVtable(ev);
    if (!vt) return;
    bool ok = false;
    const uint64_t fn = authCodePtr(vt[TB376FC_IOHID_EVT_SLOT_SET_TIMESTAMP],
                                    &vt[TB376FC_IOHID_EVT_SLOT_SET_TIMESTAMP],
                                    TB376FC_IOHID_EVT_DIV_SET_TIMESTAMP, &ok);
    if (!ok) return;
    register void *r0 __asm__("x0") = ev;
    register uint64_t r1 __asm__("x1") = ts;
    __asm__ volatile(
        "blr %2"
        : "+r"(r0), "+r"(r1)
        : "r"(fn)
        : "x2", "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
          "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
}

static inline void hidEventSetPhase(void *ev, uint8_t phase) {
    if (!ev) return;
    void **vt = authObjVtable(ev);
    if (!vt) return;
    bool ok = false;
    const uint64_t fn = authCodePtr(vt[TB376FC_IOHID_EVT_SLOT_SET_PHASE],
                                    &vt[TB376FC_IOHID_EVT_SLOT_SET_PHASE],
                                    TB376FC_IOHID_EVT_DIV_SET_PHASE, &ok);
    if (!ok) return;
    register void *r0 __asm__("x0") = ev;
    register uint64_t r1 __asm__("x1") = phase;
    __asm__ volatile(
        "blr %2"
        : "+r"(r0), "+r"(r1)
        : "r"(fn)
        : "x2", "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
          "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
}

static inline void hidEventSetFixed(void *ev, uint32_t field, int32_t fixedQ16) {
    if (!ev) return;
    void **vt = authObjVtable(ev);
    if (!vt) return;
    bool ok = false;
    const uint64_t fn = authCodePtr(vt[TB376FC_IOHID_EVT_SLOT_SET_FIXED],
                                    &vt[TB376FC_IOHID_EVT_SLOT_SET_FIXED],
                                    TB376FC_IOHID_EVT_DIV_SET_FIXED, &ok);
    if (!ok) return;
    register void *r0 __asm__("x0") = ev;
    register uint64_t r1 __asm__("x1") = field;
    register uint64_t r2 __asm__("x2") = static_cast<uint64_t>(static_cast<int64_t>(fixedQ16));
    register uint64_t r3 __asm__("x3") = 0ULL;
    __asm__ volatile(
        "blr %4"
        : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3)
        : "r"(fn)
        : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
          "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
}

static inline void hidEventDriverDispatch(IOService *drv, uint64_t fnDispatch, void *ev, uint32_t options) {
    if (!drv || !fnDispatch || !ev) return;
    register void *r0 __asm__("x0") = drv;
    register void *r1 __asm__("x1") = ev;
    register uint64_t r2 __asm__("x2") = options;
    __asm__ volatile(
        "blr %3"
        : "+r"(r0), "+r"(r1), "+r"(r2)
        : "r"(fnDispatch)
        : "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
          "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
}

static void registerStylusEventDriverPersonality() {
    static uint32_t sStylusRegState = 0U;
    if (__atomic_load_n(&sStylusRegState, __ATOMIC_ACQUIRE) == 2U || !gIOCatalogue) {
        return;
    }
    uint32_t expected = 0U;
    if (!__atomic_compare_exchange_n(
            &sStylusRegState, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return;
    }
    bool added = false;
    OSDictionary *pair = OSDictionary::withCapacity(2U);
    OSNumber *up = OSNumber::withNumber(0x0dULL, 32U);
    OSNumber *u = OSNumber::withNumber(0x20ULL, 32U);
    OSArray *pairs = OSArray::withCapacity(1U);
    OSDictionary *pers = OSDictionary::withCapacity(6U);
    OSString *bundle = OSString::withCString("com.apple.iokit.IOHIDFamily");
    OSString *cls = OSString::withCString("IOHIDEventDriver");
    OSString *prov = OSString::withCString("IOHIDInterface");
    OSNumber *score = OSNumber::withNumber(60000ULL, 32U);
    OSArray *drivers = OSArray::withCapacity(1U);
    if (pair && up && u && pairs && pers && bundle && cls && prov && score && drivers) {
        pair->setObject("DeviceUsagePage", up);
        pair->setObject("DeviceUsage", u);
        pairs->setObject(pair);
        pers->setObject("CFBundleIdentifier", bundle);
        pers->setObject("IOClass", cls);
        pers->setObject("IOProviderClass", prov);
        pers->setObject("IOProbeScore", score);
        pers->setObject("DeviceUsagePairs", pairs);
        drivers->setObject(pers);
        added = gIOCatalogue->addDrivers(drivers, false);
        IOLog("[tb376fc-stylus] addDrivers(IOHIDEventDriver 13/32, score=60000) => %u\n",
              added ? 1U : 0U);
    }
    if (drivers) drivers->release();
    if (score) score->release();
    if (prov) prov->release();
    if (cls) cls->release();
    if (bundle) bundle->release();
    if (pers) pers->release();
    if (pairs) pairs->release();
    if (u) u->release();
    if (up) up->release();
    if (pair) pair->release();
    __atomic_store_n(&sStylusRegState, added ? 2U : 0U, __ATOMIC_RELEASE);
}

static OSArray *createStylusUsagePairsArray() {
    OSDictionary *pair = OSDictionary::withCapacity(2U);
    OSNumber *up = OSNumber::withNumber(0x0dULL, 32U);
    OSNumber *u = OSNumber::withNumber(0x20ULL, 32U);
    OSArray *pairs = OSArray::withCapacity(1U);
    if (pair && up && u && pairs) {
        pair->setObject("DeviceUsagePage", up);
        pair->setObject("DeviceUsage", u);
        pairs->setObject(pair);
    } else if (pairs) {
        pairs->release();
        pairs = nullptr;
    }
    if (u) u->release();
    if (up) up->release();
    if (pair) pair->release();
    return pairs;
}

static void applyStylusSurfaceDimensions(IORegistryEntry *entry, uint32_t dispRot) {
    if (!entry) return;
    const uint32_t wFix = (dispRot == 270U || dispRot == 90U)
                              ? TB376FC_TOUCH_FILTER_SDIM_SHORT_FIXED
                              : TB376FC_TOUCH_FILTER_SDIM_LONG_FIXED;
    const uint32_t hFix = (dispRot == 270U || dispRot == 90U)
                              ? TB376FC_TOUCH_FILTER_SDIM_LONG_FIXED
                              : TB376FC_TOUCH_FILTER_SDIM_SHORT_FIXED;
    OSDictionary *sdim = OSDictionary::withCapacity(2U);
    OSNumber *wNum = OSNumber::withNumber(static_cast<uint64_t>(wFix), 32U);
    OSNumber *hNum = OSNumber::withNumber(static_cast<uint64_t>(hFix), 32U);
    if (sdim && wNum && hNum) {
        sdim->setObject("Width", wNum);
        sdim->setObject("Height", hNum);
        entry->setProperty("SurfaceDimensions", sdim);
    }
    if (hNum) hNum->release();
    if (wNum) wNum->release();
    if (sdim) sdim->release();
}

}  // namespace

// Sibling 0x0D/0x20 Active Stylus IOHIDDevice (Path A-Dual): passive IOHIDEventDriver pipe,
// NEVER calls handleReport(); dispatches native 2-level Polar Digitizer & 0x27 GenericGesture directly.
class Tb376fcStylusHidDevice : public IOHIDDevice {
    OSDeclareDefaultStructors(Tb376fcStylusHidDevice)

    IOService *eventDriver_{nullptr};
    uint64_t fnDispatch_{0ULL};
    uint64_t fnWithType_{0ULL};
    uint64_t fnGenericGesture_{0ULL};
    bool abiOk_{false};
    bool driverLogged_{false};
    bool uuidSynced_{false};
    bool sdimSynced_{false};
    bool hoverDefaultSet_{false};
    uint8_t lastBatteryPct_{0xFFU};

public:
    bool init(OSDictionary *properties = nullptr) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;

    OSString *newTransportString() const override;
    OSString *newProductString() const override;
    IOReturn newReportDescriptor(IOMemoryDescriptor **descriptor) const override;

    void publishStylusProperties(OSObject *uuidProp, uint32_t dispRot);
    void syncAndDiscoverEventDriver(OSObject *uuidProp, uint32_t dispRot);
    void updateBatteryPercent(uint8_t pct);
    bool isDriverReady() const { return abiOk_ && eventDriver_ != nullptr; }
    // iPadOS 27 NativeLegacyDisplay does not publish IOMFBUUID (macOS-only #if); backboardd
    // binds displayUUID==nil to mainDisplayUUID automatically, so never stall on uuidSynced_.
    // If an attached IOHIDEventDriver fails the ABI prologue guard, treat sync as terminally
    // complete (fail-closed) so 1 Hz IORegistry churn stops and 0 Hz S2Idle sleep works.
    bool isFullyReady() const {
        return tb376fcStylusIsSyncComplete(
                   eventDriver_ != nullptr ? 1U : 0U,
                   abiOk_ ? 1U : 0U,
                   sdimSynced_ ? 1U : 0U) != 0U;
    }
    bool dispatchDigitizerEvent(uint64_t ts, const Tb376fcStylusHidEvent &ev);
    bool dispatchGenericGesture(uint64_t ts, uint32_t gestureType, int32_t tapCount, uint8_t phase);
};

OSDefineMetaClassAndStructors(Tb376fcStylusHidDevice, IOHIDDevice)

bool Tb376fcStylusHidDevice::init(OSDictionary *properties) {
    if (!IOHIDDevice::init(properties)) {
        return false;
    }
    eventDriver_ = nullptr;
    fnDispatch_ = 0ULL;
    fnWithType_ = 0ULL;
    fnGenericGesture_ = 0ULL;
    abiOk_ = false;
    driverLogged_ = false;
    uuidSynced_ = false;
    sdimSynced_ = false;
    hoverDefaultSet_ = false;
    lastBatteryPct_ = 0xFFU;
    return true;
}

bool Tb376fcStylusHidDevice::start(IOService *provider) {
    return IOHIDDevice::start(provider);
}

void Tb376fcStylusHidDevice::stop(IOService *provider) {
    abiOk_ = false;
    __atomic_store_n(&tb376fc_stylus_abi_ok, 0U, __ATOMIC_RELEASE);
    OSSafeReleaseNULL(eventDriver_);
    IOHIDDevice::stop(provider);
}

void Tb376fcStylusHidDevice::free() {
    OSSafeReleaseNULL(eventDriver_);
    IOHIDDevice::free();
}

OSString *Tb376fcStylusHidDevice::newTransportString() const {
    return OSString::withCString("SPI");
}

OSString *Tb376fcStylusHidDevice::newProductString() const {
    return OSString::withCString("TB376FC Active Stylus");
}

IOReturn Tb376fcStylusHidDevice::newReportDescriptor(IOMemoryDescriptor **descriptor) const {
    if (!descriptor) {
        return kIOReturnBadArgument;
    }
    IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(
        kTb376fcStylusPassiveHidDesc,
        static_cast<vm_size_t>(sizeof(kTb376fcStylusPassiveHidDesc)),
        kIODirectionOut);
    if (!buf) {
        return kIOReturnNoMemory;
    }
    *descriptor = buf;
    return kIOReturnSuccess;
}

void Tb376fcStylusHidDevice::publishStylusProperties(OSObject *uuidProp, uint32_t dispRot) {
    setProperty("Transport", "SPI");
    setProperty("Product", "TB376FC Active Stylus");
    setProperty("VendorID", static_cast<uint64_t>(0x0603U), 32U);
    setProperty("ProductID", static_cast<uint64_t>(0x3654U), 32U);
    setProperty("Built-In", kOSBooleanTrue);
    setProperty("DisplayIntegrated", kOSBooleanTrue);
    setProperty("PrimaryUsagePage", static_cast<uint64_t>(0x0dU), 32U);
    setProperty("PrimaryUsage", static_cast<uint64_t>(0x20U), 32U);
    setProperty("AccurateMaxDigitizerPressureValue",
                static_cast<uint64_t>(TB376FC_STYLUS_MAX_PRESSURE_GRAMS), 32U);
    setProperty("MaxDigitizerPressureValue",
                static_cast<uint64_t>(TB376FC_STYLUS_MAX_PRESSURE_GRAMS), 32U);
    setProperty("MinDigitizerPressureValue", static_cast<uint64_t>(0U), 32U);
    setProperty("MaxHoverHeight", static_cast<uint64_t>(TB376FC_STYLUS_MAX_HOVER_MM), 32U);
    setProperty("HoverDisabled", kOSBooleanFalse);
    setProperty("MaxInputReportSize", static_cast<uint64_t>(8U), 32U);

    if (OSArray *pairs = createStylusUsagePairsArray()) {
        setProperty("DeviceUsagePairs", pairs);
        pairs->release();
    }
    if (OSData *descData = OSData::withBytes(
            kTb376fcStylusPassiveHidDesc,
            static_cast<unsigned int>(sizeof(kTb376fcStylusPassiveHidDesc)))) {
        setProperty("ReportDescriptor", descData);
        descData->release();
    }
    if (uuidProp) {
        setProperty("displayUUID", uuidProp);
    }
    applyStylusSurfaceDimensions(this, dispRot);
}

void Tb376fcStylusHidDevice::syncAndDiscoverEventDriver(OSObject *uuidProp, uint32_t dispRot) {
    if (uuidProp && !uuidSynced_) {
        setProperty("displayUUID", uuidProp);
    }
    if (OSIterator *children = getChildIterator(gIOServicePlane)) {
        while (OSObject *cObj = children->getNextObject()) {
            IORegistryEntry *iface = OSDynamicCast(IORegistryEntry, cObj);
            if (!iface) {
                continue;
            }
            if (uuidProp) {
                iface->setProperty("displayUUID", uuidProp);
            }
            if (OSIterator *grand = iface->getChildIterator(gIOServicePlane)) {
                while (OSObject *gObj = grand->getNextObject()) {
                    const OSMetaClass *gMc = gObj->getMetaClass();
                    const char *gCls = gMc ? gMc->getClassName() : nullptr;
                    if (!gCls || strcmp(gCls, "IOHIDEventDriver") != 0) {
                        continue;
                    }
                    IOService *drvSvc = OSDynamicCast(IOService, gObj);
                    if (!drvSvc) {
                        continue;
                    }
                    // Mirror mandatory 0x0D/0x20 properties onto attached IOHIDEventDriver.
                    drvSvc->setProperty("PrimaryUsagePage", static_cast<uint64_t>(0x0dU), 32U);
                    drvSvc->setProperty("PrimaryUsage", static_cast<uint64_t>(0x20U), 32U);
                    drvSvc->setProperty("Built-In", kOSBooleanTrue);
                    drvSvc->setProperty("DisplayIntegrated", kOSBooleanTrue);
                    drvSvc->setProperty("AccurateMaxDigitizerPressureValue",
                                        static_cast<uint64_t>(TB376FC_STYLUS_MAX_PRESSURE_GRAMS), 32U);
                    drvSvc->setProperty("MaxDigitizerPressureValue",
                                        static_cast<uint64_t>(TB376FC_STYLUS_MAX_PRESSURE_GRAMS), 32U);
                    drvSvc->setProperty("MinDigitizerPressureValue", static_cast<uint64_t>(0U), 32U);
                    drvSvc->setProperty("MaxHoverHeight",
                                        static_cast<uint64_t>(TB376FC_STYLUS_MAX_HOVER_MM), 32U);
                    if (!hoverDefaultSet_) {
                        if (OSObject *existing = drvSvc->copyProperty("HoverDisabled")) {
                            existing->release();
                        } else {
                            drvSvc->setProperty("HoverDisabled", kOSBooleanFalse);
                        }
                        hoverDefaultSet_ = true;
                    }
                    if (OSArray *pairs = createStylusUsagePairsArray()) {
                        drvSvc->setProperty("DeviceUsagePairs", pairs);
                        pairs->release();
                    }
                    if (uuidProp) {
                        drvSvc->setProperty("displayUUID", uuidProp);
                        if (!uuidSynced_) {
                            uuidSynced_ = true;
                            IOLog("[tb376fc-stylus] uuid synced\n");
                        }
                    }
                    if (!sdimSynced_) {
                        applyStylusSurfaceDimensions(drvSvc, dispRot);
                        sdimSynced_ = true;
                    }
                    if (lastBatteryPct_ <= 100U) {
                        drvSvc->setProperty("BatteryPercent", static_cast<uint64_t>(lastBatteryPct_), 32U);
                    }

                    // KASLR-safe runtime resolution + fail-closed BTI+PACIBSP prologue guard.
                    if (!eventDriver_) {
                        void **vt = authObjVtable(drvSvc);
                        bool slotOk = false;
                        uint64_t fnDisp = 0ULL;
                        if (vt) {
                            fnDisp = authCodePtr(
                                vt[kTb376fcEventDriverDispatchSlot],
                                &vt[kTb376fcEventDriverDispatchSlot],
                                kTb376fcEventDriverDispatchDiv,
                                &slotOk);
                        }
                        bool prologOk = false;
                        uint64_t fnWT = 0ULL;
                        uint64_t fnGG = 0ULL;
                        uint32_t wt0 = 0U, wt1 = 0U, gg0 = 0U, gg1 = 0U;
                        if (slotOk && (fnDisp & 3ULL) == 0ULL && fnDisp >= 0xfffffe0000000000ULL) {
                            fnWT = fnDisp + TB376FC_IOHID_EVT_WITH_TYPE_DELTA;
                            fnGG = fnDisp + TB376FC_IOHID_EVT_GENERIC_GESTURE_DELTA;
                            const volatile uint32_t *pWT = reinterpret_cast<const volatile uint32_t *>(fnWT);
                            const volatile uint32_t *pGG = reinterpret_cast<const volatile uint32_t *>(fnGG);
                            wt0 = pWT[0];
                            wt1 = pWT[1];
                            gg0 = pGG[0];
                            gg1 = pGG[1];
                            prologOk = (wt0 == TB376FC_ARM64_INSN_BTI_C &&
                                        wt1 == TB376FC_ARM64_INSN_PACIBSP &&
                                        gg0 == TB376FC_ARM64_INSN_BTI_C &&
                                        gg1 == TB376FC_ARM64_INSN_PACIBSP);
                        }
                        drvSvc->retain();
                        eventDriver_ = drvSvc;
                        if (prologOk) {
                            fnDispatch_ = fnDisp;
                            fnWithType_ = fnWT;
                            fnGenericGesture_ = fnGG;
                            abiOk_ = true;
                            __atomic_store_n(&tb376fc_stylus_abi_ok, 1U, __ATOMIC_RELEASE);
                        } else {
                            abiOk_ = false;
                            __atomic_store_n(&tb376fc_stylus_abi_ok, 0U, __ATOMIC_RELEASE);
                        }
                        if (!driverLogged_) {
                            driverLogged_ = true;
                            IOLog("[tb376fc-stylus] drv attached abi_ok=%u wt=%08x/%08x gg=%08x/%08x uuid=%u\n",
                                  abiOk_ ? 1U : 0U,
                                  static_cast<unsigned>(wt0), static_cast<unsigned>(wt1),
                                  static_cast<unsigned>(gg0), static_cast<unsigned>(gg1),
                                  uuidSynced_ ? 1U : 0U);
                        }
                    }
                }
                grand->release();
            }
        }
        children->release();
    }
}

void Tb376fcStylusHidDevice::updateBatteryPercent(uint8_t pct) {
    if (pct > 100U || pct == lastBatteryPct_) {
        return;
    }
    lastBatteryPct_ = pct;
    __atomic_store_n(&tb376fc_stylus_battery_pct, static_cast<uint32_t>(pct), __ATOMIC_RELEASE);
    setProperty("BatteryPercent", static_cast<uint64_t>(pct), 32U);
    if (eventDriver_) {
        eventDriver_->setProperty("BatteryPercent", static_cast<uint64_t>(pct), 32U);
    }
    IOLog("[tb376fc-stylus] battery=%u%%\n", static_cast<unsigned>(pct));
}

bool Tb376fcStylusHidDevice::dispatchDigitizerEvent(uint64_t ts, const Tb376fcStylusHidEvent &ev) {
    if (!abiOk_ || !eventDriver_ || !ev.emit) {
        return false;
    }
    void *parent = hidEventWithType(fnWithType_, TB376FC_HID_EVT_TYPE_DIGITIZER, 0x01U);
    if (!parent) {
        return false;
    }
    void *child = hidEventWithType(fnWithType_, TB376FC_HID_EVT_TYPE_DIGITIZER, 0x01U);
    if (!child) {
        hidEventRelease(parent);
        return false;
    }

    uint8_t *pData = *reinterpret_cast<uint8_t **>(static_cast<uint8_t *>(parent) + 0x10U);
    uint8_t *cData = *reinterpret_cast<uint8_t **>(static_cast<uint8_t *>(child) + 0x10U);
    if (!pData || !cData ||
        *reinterpret_cast<const uint32_t *>(pData) < 0xa0U ||
        *reinterpret_cast<const uint32_t *>(cData) < 0xa0U) {
        hidEventRelease(child);
        hidEventRelease(parent);
        return false;
    }

    // Parent Digitizer Collection (0x0B)
    hidEventSetTimeStamp(parent, ts);
    *reinterpret_cast<uint32_t *>(pData + 0x08U) |= 1U;  // kIOHIDEventOptionIsAbsolute
    hidEventSetFixed(parent, TB376FC_HID_FIELD_DIG_X, ev.xQ16);
    hidEventSetFixed(parent, TB376FC_HID_FIELD_DIG_Y, ev.yQ16);
    hidEventSetFixed(parent, TB376FC_HID_FIELD_DIG_Z, 0);
    hidEventSetInt(parent, TB376FC_HID_FIELD_DIG_INDEX, 0);
    hidEventSetInt(parent, TB376FC_HID_FIELD_DIG_TRANSDUCER_TYPE, TB376FC_HID_DIG_TRANSDUCER_HAND);
    hidEventSetInt(parent, TB376FC_HID_FIELD_DIG_IDENTITY, 0);
    hidEventSetInt(parent, TB376FC_HID_FIELD_DIG_EVENT_MASK, static_cast<int32_t>(ev.eventMask));
    hidEventSetInt(parent, TB376FC_HID_FIELD_DIG_CHILD_EVT_MASK, static_cast<int32_t>(ev.eventMask));
    hidEventSetInt(parent, TB376FC_HID_FIELD_DIG_RANGE, ev.range ? 1 : 0);
    hidEventSetInt(parent, TB376FC_HID_FIELD_DIG_TOUCH, ev.touch ? 1 : 0);
    hidEventSetInt(parent, TB376FC_HID_FIELD_DIG_DISPLAY_INTEG, 1);
    hidEventSetInt(parent, TB376FC_HID_FIELD_DIG_COLLECTION, 1);

    // Child Stylus Polar Event (0x0B): MUST set orientationType=1 (Polar) BEFORE 0xb000f..0xb0015!
    hidEventSetTimeStamp(child, ts);
    *reinterpret_cast<uint32_t *>(cData + 0x08U) |= 1U;
    *reinterpret_cast<uint32_t *>(cData + 0x58U) = TB376FC_HID_DIG_ORIENTATION_POLAR;
    hidEventSetFixed(child, TB376FC_HID_FIELD_DIG_X, ev.xQ16);
    hidEventSetFixed(child, TB376FC_HID_FIELD_DIG_Y, ev.yQ16);
    hidEventSetFixed(child, TB376FC_HID_FIELD_DIG_Z, ev.zMmQ16);
    hidEventSetInt(child, TB376FC_HID_FIELD_DIG_TRANSDUCER_TYPE, TB376FC_HID_DIG_TRANSDUCER_STYLUS);
    hidEventSetInt(child, TB376FC_HID_FIELD_DIG_INDEX, TB376FC_HID_DIG_STYLUS_INDEX);
    hidEventSetInt(child, TB376FC_HID_FIELD_DIG_IDENTITY, TB376FC_HID_DIG_STYLUS_IDENTITY);
    hidEventSetInt(child, TB376FC_HID_FIELD_DIG_EVENT_MASK, static_cast<int32_t>(ev.eventMask));
    hidEventSetInt(child, TB376FC_HID_FIELD_DIG_BUTTON_MASK, 0);
    hidEventSetInt(child, TB376FC_HID_FIELD_DIG_RANGE, ev.range ? 1 : 0);
    hidEventSetInt(child, TB376FC_HID_FIELD_DIG_TOUCH, ev.touch ? 1 : 0);
    hidEventSetFixed(child, TB376FC_HID_FIELD_DIG_PRESSURE, ev.pressureQ16);
    hidEventSetFixed(child, TB376FC_HID_FIELD_DIG_AUX_PRESSURE, 0);
    hidEventSetFixed(child, TB376FC_HID_FIELD_DIG_TWIST, 0);
    hidEventSetFixed(child, TB376FC_HID_FIELD_DIG_ALTITUDE, ev.altitudeQ16);
    hidEventSetFixed(child, TB376FC_HID_FIELD_DIG_AZIMUTH, ev.azimuthQ16);
    hidEventSetFixed(child, TB376FC_HID_FIELD_DIG_QUALITY, TB376FC_HID_DIG_QUALITY_Q16);
    hidEventSetFixed(child, TB376FC_HID_FIELD_DIG_DENSITY, TB376FC_HID_DIG_DENSITY_Q16);
    hidEventSetFixed(child, TB376FC_HID_FIELD_DIG_MAJOR_RADIUS, TB376FC_HID_DIG_RADIUS_Q16);
    hidEventSetFixed(child, TB376FC_HID_FIELD_DIG_MINOR_RADIUS, TB376FC_HID_DIG_RADIUS_Q16);
    hidEventSetInt(child, TB376FC_HID_FIELD_DIG_DISPLAY_INTEG, 1);
    hidEventSetInt(child, TB376FC_HID_FIELD_DIG_COLLECTION, 0);

    hidEventAppendChild(parent, child);
    hidEventRelease(child);
    hidEventDriverDispatch(eventDriver_, fnDispatch_, parent, 0U);
    hidEventRelease(parent);
    return true;
}

bool Tb376fcStylusHidDevice::dispatchGenericGesture(
    uint64_t ts, uint32_t gestureType, int32_t tapCount, uint8_t phase) {
    if (!abiOk_ || !eventDriver_ || phase == 0U) {
        return false;
    }
    void *ev = hidEventGenericGesture(fnGenericGesture_, ts, gestureType, 0U);
    if (!ev) {
        return false;
    }
    if (gestureType == TB376FC_HID_GESTURE_TYPE_TAP) {
        hidEventSetInt(ev, TB376FC_HID_FIELD_GESTURE_TAP_COUNT, tapCount);
    }
    hidEventSetPhase(ev, phase);
    hidEventDriverDispatch(eventDriver_, fnDispatch_, ev, 0U);
    hidEventRelease(ev);
    return true;
}

IOReturn Tb376fcNovatekTouchService::emitConsumerReport(uint8_t buttonMask) {
    uint8_t report[TB376FC_TOUCH_HID_CONSUMER_BYTES] = {
        TB376FC_TOUCH_HID_CONSUMER_REPORT_ID,
        buttonMask
    };
    IOBufferMemoryDescriptor *reportDesc = IOBufferMemoryDescriptor::withBytes(
        report, static_cast<vm_size_t>(sizeof(report)), kIODirectionOut);
    if (!reportDesc) {
        return kIOReturnNoMemory;
    }
    const IOReturn rc = handleReport(reportDesc, 0U /* kIOHIDReportTypeInput */, 0U);
    reportDesc->release();
    return rc;
}

namespace {
volatile uint32_t gTb376fcTouchDispRot = 0xffffffffU;

static uint32_t queryDisplayRotationCached() {
    const uint32_t cached = __atomic_load_n(&gTb376fcTouchDispRot, __ATOMIC_ACQUIRE);
    if (cached != 0xffffffffU) {
        return cached;
    }
    uint32_t rot = 0U;
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        if (OSObject *obj = chosen->copyProperty("display-rotation")) {
            if (OSData *d = OSDynamicCast(OSData, obj)) {
                if (d->getLength() == 4U && d->getBytesNoCopy() != nullptr) {
                    const uint8_t *b = static_cast<const uint8_t *>(d->getBytesNoCopy());
                    rot = static_cast<uint32_t>(b[0]) |
                          (static_cast<uint32_t>(b[1]) << 8U) |
                          (static_cast<uint32_t>(b[2]) << 16U) |
                          (static_cast<uint32_t>(b[3]) << 24U);
                }
            } else if (OSNumber *n = OSDynamicCast(OSNumber, obj)) {
                rot = n->unsigned32BitValue();
            }
            obj->release();
        }
        chosen->release();
    }
    if (__atomic_load_n(&tb376fc_uc_count, __ATOMIC_ACQUIRE) > 0U || rot != 0U) {
        __atomic_store_n(&gTb376fcTouchDispRot, rot, __ATOMIC_RELEASE);
        IOLog("[tb376fc-touch] display-rotation=%u -> hid_rot_comp=%u\n",
              static_cast<unsigned>(rot),
              static_cast<unsigned>((rot == 270U || rot == 90U) ? rot : 0U));
    }
    return rot;
}

static void publishDeviceTreeApplePencilSupport() {
    // 24A446 UIEditingOverlayViewController::_addInteractions (UIKitCore 0x185d476a0) gates
    // _addPencilInteractions -> PKTextInputInteraction -> PKPencilSqueezeInteraction ->
    // PKPencilSqueezeController on [[UIDevice currentDevice] _supportsPencil] (0x184c75b28),
    // which queries MobileGestalt yhHcB0iH0d1XzPO/CFd3ow (0x1af9f7648 -> 0x1af9eef28):
    // IODeviceTree:/product property "supports-apple-pencil" (4-byte LE uint32 != 0).
    // Runs before IOFindBSDRoot & kern_exec native_gestalt_cache_drop so MobileGestalt
    // caches bit 0x00b1 = 1 on first boot (and leaves /product untouched when tb376fc-stylus=0).
    IORegistryEntry *product = IORegistryEntry::fromPath("/product", gIODTPlane);
    if (!product) {
        IOLog("[tb376fc-stylus] WARN: IODeviceTree:/product missing\n");
        return;
    }
    bool alreadyEnabled = false;
    if (OSObject *existing = product->copyProperty("supports-apple-pencil")) {
        if (OSData *d = OSDynamicCast(OSData, existing)) {
            if (d->getLength() == 4U && d->getBytesNoCopy() != nullptr) {
                const uint8_t *b = static_cast<const uint8_t *>(d->getBytesNoCopy());
                alreadyEnabled = ((b[0] | b[1] | b[2] | b[3]) != 0U);
            }
        } else if (OSNumber *n = OSDynamicCast(OSNumber, existing)) {
            alreadyEnabled = (n->unsigned32BitValue() != 0U);
        }
        existing->release();
    }
    bool ok = alreadyEnabled;
    if (!alreadyEnabled) {
        static const uint8_t kOne[4] = {1U, 0U, 0U, 0U};
        if (OSData *val = OSData::withBytes(kOne, 4U)) {
            ok = product->setProperty("supports-apple-pencil", val);
            val->release();
        }
    }
    product->release();
    IOLog("[tb376fc-stylus] dt /product/supports-apple-pencil=1 ok=%u pre=%u\n",
          ok ? 1U : 0U, alreadyEnabled ? 1U : 0U);
}
}  // namespace

void Tb376fcNovatekTouchService::syncDisplayUuidAndHidStack(bool forceLog, uint32_t elapsedSec) {
    uint32_t ifaceCount = 0U;
    uint32_t drvCount = 0U;
    uint32_t ucCount = 0U;
    uint32_t prePup = 0U;
    uint32_t prePu = 0U;
    uint32_t hasDig = 0U;
    uint32_t collDisp = 0U;
    uint32_t trCount = 0U;
    uint32_t hasSdim = 0U;
    uint64_t evMask = 0ULL;
    uint32_t enqCnt = 0U;
    uint32_t dropCnt = 0U;
    uint32_t lastEvType = 0U;
    const char *ucCls = "none";

    trySyncDisplayUuid();
    OSObject *uuidProp = copyProperty("displayUUID");
    if (OSIterator *children = getChildIterator(gIOServicePlane)) {
        while (OSObject *cObj = children->getNextObject()) {
            IORegistryEntry *iface = OSDynamicCast(IORegistryEntry, cObj);
            if (!iface) {
                continue;
            }
            ifaceCount++;
            if (uuidProp) {
                iface->setProperty("displayUUID", uuidProp);
            }
            if (OSIterator *grandChildren = iface->getChildIterator(gIOServicePlane)) {
                while (OSObject *gObj = grandChildren->getNextObject()) {
                    const OSMetaClass *gMc = gObj->getMetaClass();
                    const char *gCls = gMc ? gMc->getClassName() : nullptr;
                    if (!gCls || strcmp(gCls, "IOHIDEventDriver") != 0) {
                        continue;
                    }
                    IORegistryEntry *drv = OSDynamicCast(IORegistryEntry, gObj);
                    if (!drv) {
                        continue;
                    }
                    drvCount++;
                    if (edgeWrapEnabled_) {
                        if (IOService *drvSvc = OSDynamicCast(IOService, gObj)) {
                            installEventDriverEdgeWrapper(drvSvc);
                        }
                    }
                    if (OSObject *o = drv->copyProperty("PrimaryUsagePage")) {
                        if (OSNumber *n = OSDynamicCast(OSNumber, o)) {
                            prePup = n->unsigned32BitValue();
                        }
                        o->release();
                    }
                    if (OSObject *o = drv->copyProperty("PrimaryUsage")) {
                        if (OSNumber *n = OSDynamicCast(OSNumber, o)) {
                            prePu = n->unsigned32BitValue();
                        }
                        o->release();
                    }
                    if (OSObject *o = drv->copyProperty("SupportedHIDEventMask")) {
                        if (OSNumber *n = OSDynamicCast(OSNumber, o)) {
                            evMask = n->unsigned64BitValue();
                        }
                        o->release();
                    }
                    if (OSObject *o = drv->copyProperty("Digitizer")) {
                        hasDig = 1U;
                        if (OSDictionary *d = OSDynamicCast(OSDictionary, o)) {
                            if (OSObject *cd = d->getObject("collectionDispatch")) {
                                collDisp = (cd == kOSBooleanTrue) ? 1U : 0U;
                            }
                            if (OSArray *tr = OSDynamicCast(OSArray, d->getObject("Transducers"))) {
                                trCount = tr->getCount();
                            }
                        }
                        o->release();
                    }
                    if (OSObject *o = drv->copyProperty("SurfaceDimensions")) {
                        hasSdim = 1U;
                        o->release();
                    }
                    if (OSObject *o = drv->copyProperty("DebugState")) {
                        if (OSDictionary *d = OSDynamicCast(OSDictionary, o)) {
                            if (OSNumber *n = OSDynamicCast(OSNumber, d->getObject("EnqueueEventCount"))) {
                                enqCnt = n->unsigned32BitValue();
                            }
                            if (OSNumber *n = OSDynamicCast(OSNumber, d->getObject("DroppedEventCount"))) {
                                dropCnt = n->unsigned32BitValue();
                            }
                            if (OSNumber *n = OSDynamicCast(OSNumber, d->getObject("LastEventType"))) {
                                lastEvType = n->unsigned32BitValue();
                            }
                        }
                        o->release();
                    }
                    if (OSIterator *ucIt = drv->getChildIterator(gIOServicePlane)) {
                        while (OSObject *uObj = ucIt->getNextObject()) {
                            ucCount++;
                            const char *thisUcCls = nullptr;
                            if (const OSMetaClass *mc = uObj->getMetaClass()) {
                                thisUcCls = mc->getClassName();
                                if (thisUcCls) {
                                    ucCls = thisUcCls;
                                }
                            }
                            if (thisUcCls && strcmp(thisUcCls, "IOHIDEventServiceUserClient") == 0) {
                                // Verified from 24A446 IOHIDEventServiceUserClient::serializeDebugState (0xfffffff00a2224a8):
                                // DebugState in fPropertyTable is IOHIDStateSerialize (not OSDictionary), reading:
                                // +264 (uint32_t) LastEventType, +268 (uint32_t) DroppedEventCount, +280 (uint64_t) EnqueueEventCount.
                                const uint8_t *ucBytes = reinterpret_cast<const uint8_t *>(uObj);
                                const uint64_t uEnq = *reinterpret_cast<const volatile uint64_t *>(ucBytes + 280U);
                                const uint32_t uDrop = *reinterpret_cast<const volatile uint32_t *>(ucBytes + 268U);
                                const uint32_t uType = *reinterpret_cast<const volatile uint32_t *>(ucBytes + 264U);
                                const uint32_t uEnq32 = (uEnq > 0xffffffffULL) ? 0xffffffffU : static_cast<uint32_t>(uEnq);
                                enqCnt += uEnq32;
                                dropCnt += uDrop;
                                if (uType != 0U) {
                                    lastEvType = uType;
                                }
                            }
                        }
                        ucIt->release();
                    }
                    drv->setProperty("PrimaryUsagePage", static_cast<uint64_t>(0x0dU), 32U);
                    drv->setProperty("PrimaryUsage", static_cast<uint64_t>(0x04U), 32U);
                    drv->setProperty("Built-In", kOSBooleanTrue);
                    drv->setProperty("DisplayIntegrated", kOSBooleanTrue);
                    if (uuidProp) {
                        drv->setProperty("displayUUID", uuidProp);
                    }
                    if (!sdimSynced_ && sdimSwapArg_ != 0U) {
                        uint32_t dtRot = 0U;
                        if (IORegistryEntry *chDt = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
                            if (OSObject *rObj = chDt->copyProperty("display-rotation")) {
                                if (OSData *rDat = OSDynamicCast(OSData, rObj)) {
                                    if (rDat->getLength() == 4U && rDat->getBytesNoCopy() != nullptr) {
                                        const uint8_t *rb = static_cast<const uint8_t *>(rDat->getBytesNoCopy());
                                        dtRot = static_cast<uint32_t>(rb[0]) |
                                                (static_cast<uint32_t>(rb[1]) << 8U) |
                                                (static_cast<uint32_t>(rb[2]) << 16U) |
                                                (static_cast<uint32_t>(rb[3]) << 24U);
                                    }
                                } else if (OSNumber *rNum = OSDynamicCast(OSNumber, rObj)) {
                                    dtRot = rNum->unsigned32BitValue();
                                }
                                rObj->release();
                            }
                            chDt->release();
                        }
                        if (dtRot == 270U || dtRot == 90U) {
                            OSDictionary *sdim = OSDictionary::withCapacity(2U);
                            OSNumber *wNum = OSNumber::withNumber(static_cast<uint64_t>(TB376FC_TOUCH_FILTER_SDIM_SHORT_FIXED), 32U);
                            OSNumber *hNum = OSNumber::withNumber(static_cast<uint64_t>(TB376FC_TOUCH_FILTER_SDIM_LONG_FIXED), 32U);
                            if (sdim && wNum && hNum) {
                                sdim->setObject("Width", wNum);
                                sdim->setObject("Height", hNum);
                                drv->setProperty("SurfaceDimensions", sdim);
                                sdimSynced_ = true;
                                IOLog("[tb376fc-touch] sdim rot=%u -> 174x278mm\n", static_cast<unsigned>(dtRot));
                            }
                            if (hNum) hNum->release();
                            if (wNum) wNum->release();
                            if (sdim) sdim->release();
                        }
                    }
                }
                grandChildren->release();
            }
        }
        children->release();
    }
    if (stylusDev_ != nullptr) {
        uint32_t sRot = __atomic_load_n(&gTb376fcTouchDispRot, __ATOMIC_ACQUIRE);
        if (sRot == 0xffffffffU) {
            sRot = 270U;
        }
        // Keep displayUUID unset (nil) on stylus sender: UIKitCore 0x1853ac948 always registers
        // generic-gesture focus with displayUUID=NULL ("<main>"), and backboardd
        // BKTouchDeliveryGenericGestureFocusObserver (0x10003b20c) only maps to "<main>" when
        // [sender displayUUID].length == 0 (while Built-In+DisplayIntegrated binds builtinDisplay).
        stylusDev_->syncAndDiscoverEventDriver(nullptr, sRot);
    }
    if (uuidProp) {
        uuidProp->release();
    }

    tb376fc_uc_count = ucCount;
    tb376fc_uc_enqueued = enqCnt;
    tb376fc_uc_dropped = dropCnt;
    tb376fc_uc_last_type = lastEvType;

    hidStackPolls_++;
    const bool firstLog = (!hidStackLogged_ && (drvCount > 0U || hidStackPolls_ >= 20U));
    if (firstLog) {
        hidStackLogged_ = true;
    }
    if (diagVerbose_ && (firstLog || forceLog)) {
        const uint32_t fbC = (&native_legacy_client_calls != nullptr) ? native_legacy_client_calls : 0U;
        const uint32_t fbPm = (&native_legacy_pm_stage != nullptr) ? native_legacy_pm_stage : 0U;
        const uint32_t fbSw = (&native_legacy_swap_validation_calls != nullptr) ? native_legacy_swap_validation_calls : 0U;
        const uint32_t fbTx = (&native_legacy_transfer_calls != nullptr) ? native_legacy_transfer_calls : 0U;
        IOLog("[tb376fc-touch] hid t=%us drv=%u cd=%u uuid=%u ew=%u uc=%u(%s) pup=%x/%x tr=%u eq=%u/%u/t%u ee=%u/%u mt=(%u,%u,%u,%u) fb=(%u,%u,%u,%u) rpt=%u\n",
              static_cast<unsigned>(elapsedSec),
              static_cast<unsigned>(drvCount),
              static_cast<unsigned>(collDisp),
              static_cast<unsigned>(displayUuidSet_ ? 1U : 0U),
              static_cast<unsigned>(tb376fc_edge_wrapper_installed),
              static_cast<unsigned>(ucCount),
              ucCls,
              static_cast<unsigned>(prePup),
              static_cast<unsigned>(prePu),
              static_cast<unsigned>(trCount),
              static_cast<unsigned>(enqCnt),
              static_cast<unsigned>(dropCnt),
              static_cast<unsigned>(lastEvType),
              static_cast<unsigned>(tb376fc_edge_events_seen),
              static_cast<unsigned>(tb376fc_edge_marked_count),
              static_cast<unsigned>(__atomic_load_n(&tb376fc_mt_max_children, __ATOMIC_RELAXED)),
              static_cast<unsigned>(__atomic_load_n(&tb376fc_mt_events_2f, __ATOMIC_RELAXED)),
              static_cast<unsigned>(__atomic_load_n(&tb376fc_mt_events_4f, __ATOMIC_RELAXED)),
              static_cast<unsigned>(__atomic_load_n(&tb376fc_mt_palm_cancels, __ATOMIC_RELAXED)),
              static_cast<unsigned>(fbC),
              static_cast<unsigned>(fbPm),
              static_cast<unsigned>(fbSw),
              static_cast<unsigned>(fbTx),
              static_cast<unsigned>(tb376fc_touch_hid_reports_sent));
        (void)ifaceCount;
        (void)hasDig;
        (void)hasSdim;
        (void)evMask;
    }
}
#endif

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
namespace {

static int stylusNtBusWriteCb(void *ctx, uint32_t addr, const uint8_t *data, size_t len) {
    Tb376fcNt36536Bus *b = static_cast<Tb376fcNt36536Bus *>(ctx);
    return tb376fcNt36536WriteBytes(b, addr, data, len);
}

static int stylusNtBusRead8Cb(void *ctx, uint32_t addr, uint8_t *outVal) {
    Tb376fcNt36536Bus *b = static_cast<Tb376fcNt36536Bus *>(ctx);
    return tb376fcNt36536ReadReg8(b, addr, outVal);
}

static void stylusNtBusDelayUsCb(void *ctx, uint32_t us) {
    xnuNtDelayUs(ctx, us);
}

}  // namespace

void Tb376fcNovatekTouchService::sendStylusInitCommands(const char *reason, bool blockingSettle) {
    if (!spiReady_ || stylusCfg_.enabled == 0U || tb376fcTddiIsSpiSilenced(&tddiLpwg_)) {
        return;
    }
    if (stylusCfg_.initMode == TB376FC_STYLUS_INIT_SKIP) {
        IOLog("[tb376fc-stylus] host_cmd(%s) skipped (init=0)\n", reason ? reason : "?");
        return;
    }
    uint8_t cmd1[4]{};
    uint8_t cmd2[4]{};
    uint32_t polls1 = 0U;
    uint32_t polls2 = 0U;
    int rc1 = 0;
    int rc2 = 0;
    if (stylusCfg_.initMode == TB376FC_STYLUS_INIT_STOCK) {
        const size_t n1 = tb376fcStylusEncodeSupportPenCmd(0U, cmd1);
        if (lock_) IOLockLock(lock_);
        tb376fcNt36536InvalidatePage(&bus_);
        rc1 = tb376fcStylusSendHostCmd(&bus_, stylusNtBusWriteCb, stylusNtBusRead8Cb,
                                       stylusNtBusDelayUsCb, cmd1, n1, &polls1);
        if (lock_) IOLockUnlock(lock_);
        lastStylusInitMs_ = touchNowMs();
        if (blockingSettle) {
            IOSleep(static_cast<uint32_t>(TB376FC_STYLUS_DOCK_POST_INIT_SETTLE_MS));
        }
        IOLog("[tb376fc-stylus] host_cmd(%s) 7B/00 rc=%d polls=%u\n",
              reason ? reason : "?", rc1, static_cast<unsigned>(polls1));
        return;
    }
    const size_t n1 = tb376fcStylusEncodeSupportPenCmd(1U, cmd1);
    const size_t n2 = tb376fcStylusEncodePenTypeCmd(TB376FC_STYLUS_PEN_TYPE_PICASSO, cmd2);
    if (lock_) IOLockLock(lock_);
    tb376fcNt36536InvalidatePage(&bus_);
    rc1 = tb376fcStylusSendHostCmd(&bus_, stylusNtBusWriteCb, stylusNtBusRead8Cb,
                                   stylusNtBusDelayUsCb, cmd1, n1, &polls1);
    rc2 = tb376fcStylusSendHostCmd(&bus_, stylusNtBusWriteCb, stylusNtBusRead8Cb,
                                   stylusNtBusDelayUsCb, cmd2, n2, &polls2);
    if (lock_) IOLockUnlock(lock_);
    lastStylusInitMs_ = touchNowMs();
    if (blockingSettle) {
        IOSleep(static_cast<uint32_t>(TB376FC_STYLUS_DOCK_POST_INIT_SETTLE_MS));
    }
    IOLog("[tb376fc-stylus] host_cmd(%s) 7B/01 rc=%d(%u) 7B/04/02 rc=%d(%u)\n",
          reason ? reason : "?",
          rc1, static_cast<unsigned>(polls1),
          rc2, static_cast<unsigned>(polls2));
}

void Tb376fcNovatekTouchService::sendStylusDockCommand(uint8_t docked) {
    if (!spiReady_ || stylusCfg_.enabled == 0U || tb376fcTddiIsSpiSilenced(&tddiLpwg_)) {
        return;
    }
    uint8_t cmd[4]{};
    const size_t n = tb376fcStylusEncodeDockCmd(docked, cmd);
    uint32_t polls = 0U;
    if (lock_) IOLockLock(lock_);
    tb376fcNt36536InvalidatePage(&bus_);
    const int rc = tb376fcStylusSendHostCmd(&bus_, stylusNtBusWriteCb, stylusNtBusRead8Cb,
                                            stylusNtBusDelayUsCb, cmd, n, &polls);
    if (lock_) IOLockUnlock(lock_);
    IOLog("[tb376fc-stylus] host_cmd(dock) 7E/%02x rc=%d polls=%u\n",
          static_cast<unsigned>(docked ? 1U : 0U), rc, static_cast<unsigned>(polls));
}

void Tb376fcNovatekTouchService::pollStylusDockHalls(uint64_t nowMs) {
    if (stylusCfg_.enabled == 0U || !hwMapped_ || !hw_.tlmm.virt) {
        return;
    }
    // Strictly READ-ONLY TLMM IN_OUT reads for Pen Hall cluster (GPIO 157/78/129). ZERO writes!
    // SPI 0x7E host command dispatch runs exclusively inside pollActiveLock_ after stylusReinitPending_.
    uint32_t v1 = 1U, v2 = 1U, v3 = 1U;
    if (xnuTlmmRead32(&hw_, TB376FC_STYLUS_HALL_PEN1_PHYS, &v1) != 0 ||
        xnuTlmmRead32(&hw_, TB376FC_STYLUS_HALL_PEN2_PHYS, &v2) != 0 ||
        xnuTlmmRead32(&hw_, TB376FC_STYLUS_HALL_PEN3_PHYS, &v3) != 0) {
        return;
    }
    uint8_t changed = 0U;
    uint8_t stableDocked = 0U;
    uint8_t justArmed = 0U;
    tb376fcStylusDockStepLevels(&stylusDock_, v1, v2, v3, nowMs, &changed, &stableDocked, &justArmed);
    __atomic_store_n(&tb376fc_stylus_docked, static_cast<uint32_t>(stableDocked), __ATOMIC_RELEASE);

    if (justArmed != 0U) {
        IOLog("[tb376fc-stylus] hall dock armed=1 raw=(%u,%u,%u)\n",
              static_cast<unsigned>(v1 & 1U),
              static_cast<unsigned>(v2 & 1U),
              static_cast<unsigned>(v3 & 1U));
    } else if (changed != 0U) {
        IOLog("[tb376fc-stylus] hall dock=%u tr=%u raw=(%u,%u,%u)\n",
              static_cast<unsigned>(stableDocked),
              static_cast<unsigned>(stylusDock_.transitions),
              static_cast<unsigned>(v1 & 1U),
              static_cast<unsigned>(v2 & 1U),
              static_cast<unsigned>(v3 & 1U));
        stylusDockCmdPending_ = true;
    }
}

void Tb376fcNovatekTouchService::dispatchStylusGestureAction(
    uint64_t nowTicks, uint64_t nowNs, const Tb376fcStylusGestureAction &act, const char *srcTag) {
    if (!stylusDev_ || !stylusDev_->isDriverReady()) {
        return;
    }
    const uint64_t nowMs = nowNs / 1000000ULL;
    bool sentAny = false;
    if (act.emitDoubleTap != 0U &&
        !tb376fcStylusIsDoubleTapSuppressedPostInk(&stylusPalm_, stylusState_.tipDown, nowMs)) {
        if (stylusDev_->dispatchGenericGesture(
                nowTicks, TB376FC_HID_GESTURE_TYPE_TAP, 2, TB376FC_HID_PHASE_ENDED)) {
            __atomic_fetch_add(&tb376fc_stylus_gestures_sent, 1U, __ATOMIC_RELAXED);
            sentAny = true;
            if ((!srcTag || srcTag[0] != 'b') && gestureLogCount_ < 64U) {
                gestureLogCount_++;
                IOLog("[tb376fc-stylus] gesture(%s) double-tap sent=%u\n",
                      srcTag ? srcTag : "?", static_cast<unsigned>(tb376fc_stylus_gestures_sent));
            }
        }
    }
    if (act.emitSqueezeBegan != 0U) {
        if (stylusDev_->dispatchGenericGesture(
                nowTicks, TB376FC_HID_GESTURE_TYPE_SQUEEZE, 0, TB376FC_HID_PHASE_BEGAN)) {
            __atomic_fetch_add(&tb376fc_stylus_gestures_sent, 1U, __ATOMIC_RELAXED);
            sentAny = true;
            if ((!srcTag || srcTag[0] != 'b') && gestureLogCount_ < 64U) {
                gestureLogCount_++;
                IOLog("[tb376fc-stylus] gesture(%s) squeeze began sent=%u\n",
                      srcTag ? srcTag : "?", static_cast<unsigned>(tb376fc_stylus_gestures_sent));
            }
        }
    }
    if (act.emitSqueezeEnded != 0U) {
        if (stylusDev_->dispatchGenericGesture(
                nowTicks, TB376FC_HID_GESTURE_TYPE_SQUEEZE, 0, TB376FC_HID_PHASE_ENDED)) {
            __atomic_fetch_add(&tb376fc_stylus_gestures_sent, 1U, __ATOMIC_RELAXED);
            sentAny = true;
            if (gestureLogCount_ < 64U) {
                gestureLogCount_++;
                IOLog("[tb376fc-stylus] gesture(%s) squeeze ended sent=%u\n",
                      srcTag ? srcTag : "?", static_cast<unsigned>(tb376fc_stylus_gestures_sent));
            }
        }
    }
    if (sentAny) {
        __atomic_store_n(&tb376fc_stylus_last_activity_ns, nowNs, __ATOMIC_RELEASE);
        bumpStylusActivitySeq();
    }
}

void Tb376fcNovatekTouchService::drainStylusBleAndTimers(
    uint64_t nowMs, uint64_t nowTicks, uint64_t nowNs) {
    if (stylusCfg_.enabled == 0U || !stylusDev_) {
        return;
    }
    const uint32_t bleMask = stylusDev_->isDriverReady()
        ? __atomic_exchange_n(&gTb376fcStylusBlePendingMask, 0U, __ATOMIC_ACQ_REL)
        : 0U;
    if (bleMask != 0U) {
        Tb376fcStylusGestureAction act{};
        tb376fcStylusBtnStepBle(&stylusBtn_, &stylusCfg_, static_cast<uint8_t>(bleMask), nowMs, &act);
        const uint32_t sentBefore = tb376fc_stylus_gestures_sent;
        dispatchStylusGestureAction(nowTicks, nowNs, act, "ble");
        const uint32_t sentAfter = tb376fc_stylus_gestures_sent;
        if (gestureLogCount_ < 64U) {
            const char *kind = "ignored";
            if (!stylusDev_->isDriverReady()) {
                kind = "no-drv";
            } else if (act.emitSqueezeBegan != 0U) {
                kind = (sentAfter > sentBefore) ? "squeeze" : "squeeze-err";
            } else if (act.emitDoubleTap != 0U) {
                kind = (sentAfter > sentBefore) ? "dbltap" : "dbltap-sup";
            }
            gestureLogCount_++;
            IOLog("[tb376fc-stylus] ble_gesture mask=0x%02x -> %s sent=%u\n",
                  static_cast<unsigned>(bleMask), kind, static_cast<unsigned>(sentAfter));
        }
    }
    Tb376fcStylusGestureAction tickAct{};
    tb376fcStylusBtnTick(&stylusBtn_, nowMs, &tickAct);
    if (tickAct.emitSqueezeEnded != 0U) {
        dispatchStylusGestureAction(nowTicks, nowNs, tickAct, "ble-end");
    }

    // 250 ms inactivity watchdog: guarantees zero stuck hover/ink if an 0xFF SPI exit frame drops.
    Tb376fcStylusHidEvent wdEv{};
    tb376fcStylusCheckWatchdog(&stylusState_, nowMs, &wdEv);
    if (wdEv.emit != 0U) {
        tb376fcStylusPalmSyncStylus(&stylusPalm_, 0U, 0U, nowMs);
        if (stylusDev_->dispatchDigitizerEvent(nowTicks, wdEv)) {
            __atomic_fetch_add(&tb376fc_stylus_frames_sent, 1U, __ATOMIC_RELAXED);
        }
        __atomic_store_n(&tb376fc_stylus_in_range, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_stylus_tip_down, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_stylus_last_activity_ns, nowNs, __ATOMIC_RELEASE);
    }
}

void Tb376fcNovatekTouchService::cancelActiveStylusIfNeeded(const char *reason) {
    if (stylusCfg_.enabled == 0U) {
        return;
    }
    __atomic_store_n(&gTb376fcStylusBlePendingMask, 0U, __ATOMIC_RELEASE);
    const uint64_t nowTicks = mach_absolute_time();
    const uint64_t nowNs = touchNowNs();
    if (stylusState_.inRange != 0U || stylusState_.tipDown != 0U) {
        Tb376fcStylusHidEvent cancelEv{};
        tb376fcStylusCancel(&stylusState_, &cancelEv);
        if (cancelEv.emit != 0U && stylusDev_ && stylusDev_->dispatchDigitizerEvent(nowTicks, cancelEv)) {
            __atomic_fetch_add(&tb376fc_stylus_frames_sent, 1U, __ATOMIC_RELAXED);
            if (stylusLogCount_ < 24U) {
                stylusLogCount_++;
                IOLog("[tb376fc-stylus] cancel(%s) mask=0x%x\n",
                      reason ? reason : "?", static_cast<unsigned>(cancelEv.eventMask));
            }
        }
        __atomic_store_n(&tb376fc_stylus_in_range, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_stylus_tip_down, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_stylus_last_activity_ns, nowNs, __ATOMIC_RELEASE);
    }
    if (stylusBtn_.bleSqueezeActive != 0U || stylusBtn_.spiSqueezeActive != 0U) {
        stylusBtn_.bleSqueezeActive = 0U;
        stylusBtn_.spiSqueezeActive = 0U;
        stylusBtn_.spiPrevDown = 0U;
        if (stylusDev_ && stylusDev_->isDriverReady()) {
            (void)stylusDev_->dispatchGenericGesture(
                nowTicks, TB376FC_HID_GESTURE_TYPE_SQUEEZE, 0, TB376FC_HID_PHASE_ENDED);
        }
    }
    tb376fcStylusPalmReset(&stylusPalm_);
}

namespace {

static int tddiSpiWriteTrampoline(void *ctx, uint32_t addr, const uint8_t *data, size_t len) {
    Tb376fcNovatekTouchService *self = static_cast<Tb376fcNovatekTouchService *>(ctx);
    return self ? self->tddiSpiWriteCbImpl(addr, data, len) : -1;
}

static int tddiSpiRead8Trampoline(void *ctx, uint32_t addr, uint8_t *outVal) {
    Tb376fcNovatekTouchService *self = static_cast<Tb376fcNovatekTouchService *>(ctx);
    return self ? self->tddiSpiRead8CbImpl(addr, outVal) : -1;
}

static int tddiSpiReadEventTrampoline(void *ctx, uint8_t *buf, size_t len) {
    Tb376fcNovatekTouchService *self = static_cast<Tb376fcNovatekTouchService *>(ctx);
    return self ? self->tddiSpiReadEventCbImpl(buf, len) : -1;
}

static int tddiTlmmRead32Trampoline(void *ctx, uint64_t physAddr, uint32_t *outVal) {
    Tb376fcNovatekTouchService *self = static_cast<Tb376fcNovatekTouchService *>(ctx);
    return self ? self->tddiTlmmRead32CbImpl(physAddr, outVal) : -1;
}

static int tddiTlmmWrite32Trampoline(void *ctx, uint64_t physAddr, uint32_t val) {
    Tb376fcNovatekTouchService *self = static_cast<Tb376fcNovatekTouchService *>(ctx);
    return self ? self->tddiTlmmWrite32CbImpl(physAddr, val) : -1;
}

static void tddiSleepMsTrampoline(void *ctx, uint32_t ms) {
    (void)ctx;
    if (ms > 0U) {
        IOSleep(ms);
    }
}

static void tddiCancelContactsTrampoline(void *ctx) {
    Tb376fcNovatekTouchService *self = static_cast<Tb376fcNovatekTouchService *>(ctx);
    if (self) {
        self->tddiCancelContactsCbImpl();
    }
}

static int tddiInjectPowerWakeTrampoline(void *ctx) {
    (void)ctx;
    return tb376fc_spmi_keys_inject_power(40U);
}

static int tddiReloadFwTrampoline(void *ctx) {
    Tb376fcNovatekTouchService *self = static_cast<Tb376fcNovatekTouchService *>(ctx);
    return self ? self->tddiReloadFwCbImpl() : -1;
}

}  // namespace

int Tb376fcNovatekTouchService::tddiSpiWriteCbImpl(uint32_t addr, const uint8_t *data, size_t len) {
    if (!spiReady_ || !data || len == 0U) {
        return -1;
    }
    if (lock_) IOLockLock(lock_);
    tb376fcNt36536InvalidatePage(&bus_);
    const int rc = tb376fcNt36536WriteBytes(&bus_, addr, data, len);
    if (lock_) IOLockUnlock(lock_);
    return (rc == TB376FC_NT36536_OK) ? 0 : rc;
}

int Tb376fcNovatekTouchService::tddiSpiRead8CbImpl(uint32_t addr, uint8_t *outVal) {
    if (!spiReady_ || !outVal) {
        return -1;
    }
    if (lock_) IOLockLock(lock_);
    tb376fcNt36536InvalidatePage(&bus_);
    const int rc = tb376fcNt36536ReadReg8(&bus_, addr, outVal);
    if (lock_) IOLockUnlock(lock_);
    return (rc == TB376FC_NT36536_OK) ? 0 : rc;
}

int Tb376fcNovatekTouchService::tddiSpiReadEventCbImpl(uint8_t *buf, size_t len) {
    if (!spiReady_ || !buf || len < TB376FC_NT36536_EVENT_BUF_BYTES) {
        return -1;
    }
    if (lock_) IOLockLock(lock_);
    tb376fcNt36536InvalidatePage(&bus_);
    const int rc = tb376fcNt36536ReadEventPacket(&bus_, buf, len);
    if (lock_) IOLockUnlock(lock_);
    return (rc == TB376FC_NT36536_OK) ? 0 : rc;
}

int Tb376fcNovatekTouchService::tddiTlmmRead32CbImpl(uint64_t physAddr, uint32_t *outVal) {
    if (!hwMapped_ || !hw_.tlmm.virt || !outVal) {
        return -1;
    }
    return xnuTlmmRead32(&hw_, physAddr, outVal);
}

int Tb376fcNovatekTouchService::tddiTlmmWrite32CbImpl(uint64_t physAddr, uint32_t val) {
    if (!hwMapped_ || !hw_.tlmm.virt || !hw_.allowTlmmWrites) {
        return -1;
    }
    return xnuTlmmWrite32(&hw_, physAddr, val);
}

void Tb376fcNovatekTouchService::tddiCancelContactsCbImpl() {
    cancelContactsForSleepLocked(true);
}

int Tb376fcNovatekTouchService::tddiReloadFwCbImpl() {
    return reloadFirmwareSpiOnlyLocked();
}

void Tb376fcNovatekTouchService::cancelContactsForSleepLocked(bool useHidCancelBit) {
    // Snapshot delivered finger mask BEFORE cancelActiveStylusIfNeeded() resets stylusPalm_,
    // so every delivered multi-touch contact is lifted/cancelled atomically on display sleep.
    const uint32_t deliveredMask = stylusPalm_.deliveredDownMask;
    if (stylusCfg_.enabled != 0U) {
        cancelActiveStylusIfNeeded("sleep");
    }
    if (lastContactCount_ > 0U || lastActiveFingerCount_ > 0U) {
        Tb376fcTouchMappedFrame lift;
        tb376fcTddiZeroBytes(&lift, sizeof(lift));
        uint32_t cancelMask = 0U;
        for (uint8_t p = 0U; p < lastContactCount_ && lift.contactCount < TB376FC_TOUCH_MAX_FINGERS; ++p) {
            const Tb376fcTouchMappedContact &prev = lastContacts_[p];
            if (prev.trackingId < 1U || prev.trackingId > TB376FC_TOUCH_MAX_FINGERS) {
                continue;
            }
            const uint32_t bit = (1U << (prev.trackingId - 1U));
            if (stylusCfg_.enabled != 0U && stylusCfg_.palmMode != 0U) {
                if ((deliveredMask & bit) == 0U) {
                    continue;
                }
            }
            Tb376fcTouchMappedContact &c = lift.contacts[lift.contactCount++];
            c.slot = prev.slot;
            c.trackingId = prev.trackingId;
            c.status = TB376FC_NVT_EVT_RELEASE;
            c.tipDown = 0U;
            c.inSafeViewport = prev.inSafeViewport;
            c.clamped = prev.clamped;
            c.panelX = prev.panelX;
            c.panelY = prev.panelY;
            c.x = prev.x;
            c.y = prev.y;
            c.area = prev.area;
            c.pressure = 0U;
            if (useHidCancelBit) {
                cancelMask |= bit;
            }
        }
        __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
        if (lift.contactCount > 0U) {
            (void)emitHidReportEx(lift, cancelMask);
        }
        tb376fcStylusPalmReset(&stylusPalm_);
        tb376fcTouchFilterFilterReset(&holdFilter_);
        lastContactCount_ = 0U;
        lastActiveFingerCount_ = 0U;
    }
}

Tb376fcTddiHwOps Tb376fcNovatekTouchService::buildTddiHwOps() {
    Tb376fcTddiHwOps ops;
    ops.ctx = this;
    ops.spiWrite = tddiSpiWriteTrampoline;
    ops.spiRead8 = tddiSpiRead8Trampoline;
    ops.spiReadEvent = tddiSpiReadEventTrampoline;
    ops.tlmmRead32 = tddiTlmmRead32Trampoline;
    ops.tlmmWrite32 = tddiTlmmWrite32Trampoline;
    ops.sleepMs = tddiSleepMsTrampoline;
    ops.cancelContacts = tddiCancelContactsTrampoline;
    ops.injectPowerWake = tddiInjectPowerWakeTrampoline;
    ops.reloadFirmware = tddiReloadFwTrampoline;
    return ops;
}

int Tb376fcNovatekTouchService::reloadFirmwareSpiOnlyLocked(uint8_t *outResetState) {
    if (outResetState) {
        *outResetState = 0U;
    }
    if (!spiReady_ || !hasFwInfo_) {
        return -1;
    }
    constexpr size_t kScratchBytes = 16384U;
    uint8_t *scratch = static_cast<uint8_t *>(IOMallocData(kScratchBytes));
    Tb376fcNt36536Diag *diag = static_cast<Tb376fcNt36536Diag *>(
        IOMallocData(sizeof(Tb376fcNt36536Diag)));
    if (!scratch || !diag) {
        if (scratch) IOFreeData(scratch, kScratchBytes);
        if (diag) IOFreeData(diag, sizeof(Tb376fcNt36536Diag));
        return -1;
    }
    tb376fcTddiZeroBytes(scratch, kScratchBytes);
    tb376fcTddiZeroBytes(diag, sizeof(Tb376fcNt36536Diag));

    if (lock_) IOLockLock(lock_);
    bus_.scratchBuf = scratch;
    bus_.scratchBufSize = kScratchBytes;
    const int dlRc = tb376fcNt36536BringupAndDownload(&bus_, &fwInfo_, diag);
    bus_.scratchBuf = nullptr;
    bus_.scratchBufSize = 0U;
    if (lock_) IOLockUnlock(lock_);

    const uint8_t fwVer = diag->fwVer;
    const uint8_t rstSt = diag->resetState;
    IOFreeData(scratch, kScratchBytes);
    IOFreeData(diag, sizeof(Tb376fcNt36536Diag));
    if (outResetState && dlRc == TB376FC_NT36536_OK) {
        *outResetState = rstSt;
    }
    IOLog("[tb376fc-touch-lpwg] spi fw-reload rc=%d fw=0x%02x rst=0x%02x\n",
          dlRc, static_cast<unsigned>(fwVer), static_cast<unsigned>(rstSt));
    return (dlRc == TB376FC_NT36536_OK) ? 0 : dlRc;
}

void Tb376fcNovatekTouchService::enterTddiLpwgSleep(const char *reason) {
    if (tddiLpwg_.mode == TB376FC_TDDI_LPWG_MODE_OFF || !spiReady_ || simMode_ ||
        __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) {
        return;
    }
    bool enteredLpwg = false;
    if (pollActiveLock_) IOLockLock(pollActiveLock_);
    if (tddiLpwg_.state != TB376FC_TDDI_STATE_LPWG &&
        tddiLpwg_.state != TB376FC_TDDI_STATE_DEEP_SLEEP) {
        Tb376fcTddiHwOps ops = buildTddiHwOps();
        const bool tapEn = (tapWake_.mode != TB376FC_TAP_WAKE_OFF);
        const bool covClosed = isSmartCoverClosed();
        const uint64_t nowMs = touchNowMs();
        (void)tb376fcTddiCoverHoldoffTrack(&coverOpenHoldoff_, covClosed, nowMs);
        const int rc = tb376fcTddiEnterSleep(&tddiLpwg_, &ops, tapEn, covClosed, nowMs);
        enteredLpwg = (tddiLpwg_.state == TB376FC_TDDI_STATE_LPWG);
        __atomic_store_n(&tb376fc_touch_lpwg_state, tddiLpwg_.state, __ATOMIC_RELEASE);
        __atomic_store_n(&tb376fc_touch_lpwg_sleeps, tddiLpwg_.sleepEnterCount, __ATOMIC_RELEASE);
        if (tddiLpwg_.forbiddenOpRejects != 0U) {
            __atomic_store_n(&tb376fc_touch_lpwg_forbidden_rejects,
                             tddiLpwg_.forbiddenOpRejects, __ATOMIC_RELEASE);
        }
        IOLog("[tb376fc-touch-lpwg] sleep(%s) cmd=0x%02x st=%u tap=%u cov=%u pen=%u icfg=0x%x rc=%d n=%u\n",
              reason ? reason : "?",
              static_cast<unsigned>(tddiLpwg_.lastSleepCmd),
              static_cast<unsigned>(tddiLpwg_.state),
              tapEn ? 1U : 0U,
              covClosed ? 1U : 0U,
              static_cast<unsigned>(tddiLpwg_.penWakeAcked),
              static_cast<unsigned>(tddiLpwg_.lastArmedIntrCfg),
              rc,
              static_cast<unsigned>(tddiLpwg_.sleepEnterCount));
    }
    if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
    if (enteredLpwg) {
        // Wake pollLoop() so it transitions immediately to 250 ms GPIO 176 LPWG polling
        // even if it entered interruptible sleep during the SLEEP_ENTERING settle window.
        wakePollWaiter();
    }
}

void Tb376fcNovatekTouchService::exitTddiLpwgSleepLocked(const char *reason) {
    if (tddiLpwg_.mode == TB376FC_TDDI_LPWG_MODE_OFF ||
        tddiLpwg_.state == TB376FC_TDDI_STATE_ACTIVE) {
        return;
    }
    Tb376fcTddiHwOps ops = buildTddiHwOps();
    const bool usedDcs = (tddiLpwg_.sawDcsAsleep != 0U);
    const int rc = tb376fcTddiExitSleep(&tddiLpwg_, &ops, usedDcs, touchNowMs());
    __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&gTb376fcStylusBlePendingMask, 0U, __ATOMIC_RELEASE);
    tb376fcStylusPalmReset(&stylusPalm_);
    tb376fcTouchFilterFilterReset(&holdFilter_);
    lastContactCount_ = 0U;
    lastActiveFingerCount_ = 0U;
    if (stylusCfg_.enabled != 0U) {
        stylusReinitPending_ = true;
        stylusWasPanelPowered_ = true;
        if (stylusDock_.armed != 0U && stylusDock_.stableDocked != 0U) {
            stylusDockCmdPending_ = true;
        }
    }
    __atomic_store_n(&tb376fc_touch_lpwg_state, tddiLpwg_.state, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_touch_lpwg_wakes, tddiLpwg_.wakeExitCount, __ATOMIC_RELEASE);
    IOLog("[tb376fc-touch-lpwg] wake(%s) meth=%u rst=0x%02x dcs=%u pr=%u rc=%d n=%u sil=%u irq=%u inv=%u grd=%u h=0x%08x\n",
          reason ? reason : "?",
          static_cast<unsigned>(tddiLpwg_.lastResumeMethod),
          static_cast<unsigned>(tddiLpwg_.lastResetState),
          usedDcs ? 1U : 0U,
          static_cast<unsigned>(tddiLpwg_.postResetSkipReloadCount),
          rc,
          static_cast<unsigned>(tddiLpwg_.wakeExitCount),
          static_cast<unsigned>(tddiLpwg_.spiSilencedTicks),
          static_cast<unsigned>(tddiLpwg_.gpio176IrqCount),
          static_cast<unsigned>(tddiLpwg_.invalidGestureCount),
          static_cast<unsigned>(tddiLpwg_.guardIgnoredCount),
          static_cast<unsigned>(tddiLpwg_.lastInvalidPktHead));
}

void Tb376fcNovatekTouchService::wakePollWaiter() {
    if (!lpwgWaitLock_) {
        return;
    }
    IOLockLock(lpwgWaitLock_);
    __atomic_store_n(&lpwgWaitPending_, 1U, __ATOMIC_RELEASE);
    IOLockWakeup(lpwgWaitLock_, &lpwgWaitPending_, false);
    IOLockUnlock(lpwgWaitLock_);
}

void Tb376fcNovatekTouchService::sleepInterruptibleMs(uint32_t ms, bool indefinite) {
    if (ms == 0U && !indefinite) {
        return;
    }
    if (!lpwgWaitLock_) {
        IOSleep(ms > 0U ? ms : TB376FC_TDDI_DEEP_SLEEP_POLL_MS);
        return;
    }
    IOLockLock(lpwgWaitLock_);
    const bool liveAwakeLocked = touchIsDisplayLiveAwake();
    const bool stillAsleep = !liveAwakeLocked ||
                             (__atomic_load_n(&tddiDispSleepPending_, __ATOMIC_ACQUIRE) != 0U);
    const bool swipePending = (__atomic_load_n(&tb376fc_usb_swipe_req, __ATOMIC_ACQUIRE) != 0U);
    if (__atomic_load_n(&lpwgWaitPending_, __ATOMIC_ACQUIRE) == 0U &&
        __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U &&
        !swipePending &&
        stillAsleep) {
        if (indefinite && !liveAwakeLocked) {
            (void)IOLockSleep(lpwgWaitLock_, &lpwgWaitPending_, THREAD_UNINT);
        } else {
            uint64_t dl = 0ULL;
            clock_interval_to_deadline(ms, kMillisecondScale, &dl);
            (void)IOLockSleepDeadline(lpwgWaitLock_, &lpwgWaitPending_, dl, THREAD_UNINT);
        }
    }
    __atomic_store_n(&lpwgWaitPending_, 0U, __ATOMIC_RELEASE);
    IOLockUnlock(lpwgWaitLock_);
}

void Tb376fcNovatekTouchService::onDisplaySleepHook() {
    if (tddiLpwg_.mode == TB376FC_TDDI_LPWG_MODE_OFF || !spiReady_ || simMode_ ||
        __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) {
        return;
    }
    /* RC6 companion guard: publish disp-owned sleep BEFORE acquiring pollActiveLock_
     * and clear any stale wake token so pollLoop() cannot trigger spurious wake(poll)
     * during the 50 ms enterTddiLpwgSleep("disp") window, the pre-Step-3 gap, or the
     * ~160 ms (dcs_asleep=1, panel_powered=1) ULPS sleep teardown. */
    __atomic_store_n(&tddiWakeRequested_, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tddiDispSleepPending_, 1U, __ATOMIC_RELEASE);
    enterTddiLpwgSleep("disp");
}

void Tb376fcNovatekTouchService::onDisplayPreResetHook() {
    if (tddiLpwg_.mode == TB376FC_TDDI_LPWG_MODE_OFF || !spiReady_ || simMode_ ||
        __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) {
        return;
    }
    __atomic_store_n(&tddiWakeRequested_, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tddiDispSleepPending_, 1U, __ATOMIC_RELEASE);
    if (pollActiveLock_) IOLockLock(pollActiveLock_);
    Tb376fcTddiHwOps ops = buildTddiHwOps();
    (void)tb376fcTddiPreReset(&tddiLpwg_, &ops);
    __atomic_store_n(&tb376fc_touch_lpwg_state, tddiLpwg_.state, __ATOMIC_RELEASE);
    if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
}

void Tb376fcNovatekTouchService::onDisplayPostResetFwLoadHook() {
    if (tddiLpwg_.mode == TB376FC_TDDI_LPWG_MODE_OFF || !spiReady_ || simMode_ ||
        __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) {
        return;
    }
    if (pollActiveLock_) IOLockLock(pollActiveLock_);
    /* Defer the single SPI FW reload until Step 8 (strictly AFTER Display Step 3a 42-cmd on-stream,
     * 0x11 SLPOUT, 0x29 DISPON & Step 4 DSI Video ON) so NT36536 TCON/LHB is live when BOOT_RDY
     * runs (fixes D3A 0xA0 wedge / 7B/01 rc=-3(20) / pen=0 while keeping strictly 1 reload/wake). */
    tb376fcTddiNotePostResetDeferred(&tddiLpwg_);
    if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
}

void Tb376fcNovatekTouchService::onDisplayWakeHook() {
    if (simMode_ || __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) {
        return;
    }
    if (tddiLpwg_.mode != TB376FC_TDDI_LPWG_MODE_OFF) {
        __atomic_store_n(&tddiWakeRequested_, 1U, __ATOMIC_RELEASE);
        __atomic_store_n(&tddiDispSleepPending_, 0U, __ATOMIC_RELEASE);
    }
    wakePollWaiter();
}
#endif

IOReturn Tb376fcNovatekTouchService::emitHidReport(const Tb376fcTouchMappedFrame &mapped) {
    return emitHidReportEx(mapped, 0U);
}

IOReturn Tb376fcNovatekTouchService::emitHidReportEx(
    const Tb376fcTouchMappedFrame &mapped,
    uint32_t palmCancelIdMask) {
    Tb376fcTouchMappedFrame hidFrame = mapped;
    const uint8_t n = (hidFrame.contactCount <= TB376FC_TOUCH_MAX_FINGERS)
                          ? hidFrame.contactCount
                          : static_cast<uint8_t>(TB376FC_TOUCH_MAX_FINGERS);
    Tb376fcTouchFilterHidContact hidContacts[TB376FC_TOUCH_MAX_FINGERS]{};
    uint32_t effectiveCancelMask = 0U;
    uint8_t outCount = 0U;
    uint32_t seenMask = 0U;
    for (uint8_t i = 0U; i < n; ++i) {
        const uint8_t tid = hidFrame.contacts[i].trackingId;
        if (tid < 1U || tid > TB376FC_TOUCH_MAX_FINGERS) {
            continue;
        }
        const uint32_t bit = (1U << (tid - 1U));
        if ((seenMask & bit) != 0U) {
            continue;
        }
        seenMask |= bit;
        const uint8_t isPalmCancel = ((palmCancelIdMask & bit) != 0U) ? 1U : 0U;
        hidContacts[outCount].trackingId = tid;
        hidContacts[outCount].tipDown = isPalmCancel ? 0U : (hidFrame.contacts[i].tipDown ? 1U : 0U);
        hidContacts[outCount].palmCancel = isPalmCancel;
        hidContacts[outCount].reserved = 0U;
        hidContacts[outCount].x = hidFrame.contacts[i].x;
        hidContacts[outCount].y = hidFrame.contacts[i].y;
        if (isPalmCancel != 0U) {
            effectiveCancelMask |= bit;
        }
        outCount++;
    }
    if (outCount == 0U) {
        return kIOReturnSuccess;
    }

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    // Apply adaptive stationary-hold deadband + 24ms keepalive dither + release roll-off guard
    // strictly for single-finger non-palm frames; 2+ finger gestures and palm cancels reset
    // holdFilter_ and pass through with zero dither and zero frame suppression.
    uint8_t keepaliveDither = 0U;
    const int shouldEmit = tb376fcTouchFilterStepMultiTouchHold(
        &holdFilter_,
        holdFilterEnabled_,
        viewport_.viewportWidth,
        viewport_.viewportHeight,
        hidContacts,
        outCount,
        &keepaliveDither);
    if (outCount == 1U && hidFrame.contactCount >= 1U) {
        hidFrame.contacts[0].x = hidContacts[0].x;
        hidFrame.contacts[0].y = hidContacts[0].y;
    }
    publishSeqlockSnapshot(hidFrame);
    if (shouldEmit == 0) {
        return kIOReturnSuccess;
    }

    const uint32_t dispRot = queryDisplayRotationCached();
    const uint32_t vpW = (viewport_.viewportWidth >= 1000U) ? viewport_.viewportWidth : TB376FC_PANEL_WIDTH;
    const uint32_t vpH = (viewport_.viewportHeight >= 1000U) ? viewport_.viewportHeight : TB376FC_PANEL_HEIGHT;
    tb376fcTouchFilterMapContactsToHid(
        hidContacts,
        outCount,
        vpW, vpH, dispRot,
        TB376FC_TOUCH_FILTER_HID_LOG_MAX,
        TB376FC_TOUCH_FILTER_HID_LOG_MAX,
        keepaliveDither);
#else
    (void)effectiveCancelMask;
    publishSeqlockSnapshot(hidFrame);
#endif

    size_t reportLen = 0U;
    if (tb376fcTouchFilterBuildMultiTouchInputReport(
            hidContacts, outCount, lastHidReport_, sizeof(lastHidReport_), &reportLen) != 0) {
        return kIOReturnBadArgument;
    }
    const uint32_t hidReportSeq = tb376fc_touch_hid_reports_sent + 1U;
    tb376fc_touch_hid_reports_sent = hidReportSeq;
    const bool perfTraceOn = (__builtin_expect(tb376fcPerfTraceEnabled() != 0U, 0) != 0);
    if (perfTraceOn) {
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
        const uint8_t edgeNow = (__atomic_load_n(&gTb376fcEdgeSwipeActive, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U;
#else
        const uint8_t edgeNow = 0U;
#endif
        const uint16_t firstX = (hidFrame.contactCount > 0U) ? hidFrame.contacts[0].x : 0U;
        const uint16_t firstY = (hidFrame.contactCount > 0U) ? hidFrame.contacts[0].y : 0U;
        const uint8_t firstStatus = (hidFrame.contactCount > 0U) ? hidFrame.contacts[0].status : 0U;
        tb376fcPerfTraceRecord(
            TB376FC_BENCH_PERF_EVT_TOUCH_REPORT,
            0U,
            0U,
            tb376fcBenchPackTouchArg0(firstX, firstY),
            tb376fcBenchPackTouchArg1(outCount, hidFrame.activeCount, firstStatus, edgeNow),
            static_cast<uint64_t>(hidReportSeq));
    }

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    IOBufferMemoryDescriptor *reportDesc = IOBufferMemoryDescriptor::withBytes(
        lastHidReport_, static_cast<vm_size_t>(reportLen), kIODirectionOut);
    if (!reportDesc) {
        return kIOReturnNoMemory;
    }
    if (effectiveCancelMask != 0U) {
        __atomic_store_n(&gTb376fcPalmCancelIdMask, effectiveCancelMask, __ATOMIC_RELEASE);
    }
    const uint64_t hidT0 = perfTraceOn ? mach_absolute_time() : 0ULL;
    const IOReturn rc = handleReport(reportDesc, 0U /* kIOHIDReportTypeInput */, 0U);
    if (__builtin_expect(perfTraceOn, 0)) {
        static constexpr uint16_t kTb376fcPerfEvtHidDispatch = 2U;
        const uint64_t hidT1 = mach_absolute_time();
        const uint64_t hidTicks = (hidT1 >= hidT0) ? (hidT1 - hidT0) : 0ULL;
        tb376fcPerfTraceRecord(
            kTb376fcPerfEvtHidDispatch,
            0U,
            0U,
            hidReportSeq,
            static_cast<uint32_t>(rc),
            hidTicks);
    }
    if (effectiveCancelMask != 0U) {
        __atomic_store_n(&gTb376fcPalmCancelIdMask, 0U, __ATOMIC_RELEASE);
    }
    reportDesc->release();
    if (rc != kIOReturnSuccess && errLogCount_ < 8U) {
        errLogCount_++;
        IOLog("[tb376fc-touch] WARN: handleReport rc=0x%x len=%u\n",
              static_cast<unsigned>(rc), static_cast<unsigned>(reportLen));
    }
    return rc;
#else
    return kIOReturnSuccess;
#endif
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
bool Tb376fcNovatekTouchService::quiesceSeDma() {
    if (!txDmaDesc_ && !rxDmaDesc_) {
        return true;
    }
    if (!dmaArmed_) {
        if (!hwMapped_ || !hw_.se.virt) {
            return true;
        }
        return (xnuSeRd(&hw_, SE_GENI_STATUS) & GENI_STATUS_M_ACTIVE) == 0U;
    }
    if (!hwMapped_ || !hw_.se.virt || !hw_.allowControllerWrites) {
        return false;
    }

    xnuSeWr(&hw_, SE_IRQ_EN, 0U);
    if ((xnuSeRd(&hw_, SE_GENI_STATUS) & GENI_STATUS_M_ACTIVE) != 0U) {
        bool done = false;
        xnuSeWr(&hw_, SE_GENI_M_CMD_CTRL_REG, GENI_M_CMD_CANCEL);
        for (uint32_t i = 0U; i < 5000U; ++i) {
            const uint32_t st = xnuSeRd(&hw_, SE_GENI_M_IRQ_STATUS);
            if (st != 0U) {
                xnuSeWr(&hw_, SE_GENI_M_IRQ_CLEAR, st);
            }
            if ((st & (GENI_M_CMD_CANCEL_DONE | GENI_M_CMD_DONE)) != 0U &&
                (xnuSeRd(&hw_, SE_GENI_STATUS) & GENI_STATUS_M_ACTIVE) == 0U) {
                done = true;
                break;
            }
            IODelay(1U);
        }
        if (!done) {
            xnuSeWr(&hw_, SE_GENI_M_CMD_CTRL_REG, GENI_M_CMD_ABORT);
            for (uint32_t i = 0U; i < 5000U; ++i) {
                const uint32_t st = xnuSeRd(&hw_, SE_GENI_M_IRQ_STATUS);
                if (st != 0U) {
                    xnuSeWr(&hw_, SE_GENI_M_IRQ_CLEAR, st);
                }
                if ((st & (GENI_M_CMD_ABORT_DONE | GENI_M_CMD_DONE)) != 0U &&
                    (xnuSeRd(&hw_, SE_GENI_STATUS) & GENI_STATUS_M_ACTIVE) == 0U) {
                    break;
                }
                IODelay(1U);
            }
        }
    }

    xnuSeWr(&hw_, SE_GENI_M_IRQ_CLEAR, 0xffffffffU);
    xnuSeWr(&hw_, SE_DMA_TX_IRQ_CLR, 0xffffffffU);
    xnuSeWr(&hw_, SE_DMA_RX_IRQ_CLR, 0xffffffffU);
    xnuDsbSy();
    xnuSeWr(&hw_, SE_DMA_TX_FSM_RST, 1U);
    xnuSeWr(&hw_, SE_DMA_RX_FSM_RST, 1U);

    bool txResetDone = false;
    bool rxResetDone = false;
    bool masterIdle = false;
    for (uint32_t i = 0U; i < 5000U; ++i) {
        if ((xnuSeRd(&hw_, SE_DMA_TX_IRQ_STAT) & GENI_DMA_RESET_DONE) != 0U) {
            txResetDone = true;
        }
        if ((xnuSeRd(&hw_, SE_DMA_RX_IRQ_STAT) & GENI_DMA_RESET_DONE) != 0U) {
            rxResetDone = true;
        }
        masterIdle = (xnuSeRd(&hw_, SE_GENI_STATUS) & GENI_STATUS_M_ACTIVE) == 0U;
        if (txResetDone && rxResetDone && masterIdle) {
            break;
        }
        IODelay(1U);
    }

    xnuSeWr(&hw_, SE_DMA_TX_IRQ_CLR, 0xffffffffU);
    xnuSeWr(&hw_, SE_DMA_RX_IRQ_CLR, 0xffffffffU);
    xnuSeWr(&hw_, SE_GENI_M_IRQ_CLEAR, 0xffffffffU);
    return txResetDone && rxResetDone && masterIdle;
}
#endif

void Tb376fcNovatekTouchService::cleanupHardware() {
    spiReady_ = false;
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    auto releaseDmaDesc = [](IOBufferMemoryDescriptor **desc) {
        if (desc && *desc) {
            (void)(*desc)->complete();
            (*desc)->release();
            *desc = nullptr;
        }
    };

    if (useGpiSpi_) {
        bool gpiQuiesced = true;
        if (gpiArmed_ || (gpiSpi_.gpi.rd32 != nullptr && !gpiSpi_.quiesced)) {
            gpiQuiesced = tb376fcGpiSpiQuiesce(&gpiSpi_);
        }
        if (gpiQuiesced) {
            gpiArmed_ = false;
            releaseDmaDesc(&evRingDesc_);
            releaseDmaDesc(&txRingDesc_);
            releaseDmaDesc(&rxRingDesc_);
            releaseDmaDesc(&txDmaDesc_);
            releaseDmaDesc(&rxDmaDesc_);
        } else {
            IOLog("[tb376fc-touch] ERROR: GPII_0 quiesce failed; retaining DMA rings/buffers\n");
        }
    } else {
        const bool dmaQuiesced = quiesceSeDma();
        memset(&spi_.dma, 0, sizeof(spi_.dma));
        spi_.use_dma = 0;
        if (dmaQuiesced) {
            dmaArmed_ = false;
            releaseDmaDesc(&txDmaDesc_);
            releaseDmaDesc(&rxDmaDesc_);
        } else {
            IOLog("[tb376fc-touch] ERROR: SE-DMA quiesce failed; retaining DMA buffers\n");
        }
    }
#endif
    hw_.allowControllerWrites = false;
    hw_.allowTlmmWrites = false;
    unmapMmioWindow(&hw_.rpmh);
    unmapMmioWindow(&hw_.gpi);
    unmapMmioWindow(&hw_.smmu);
    unmapMmioWindow(&hw_.gcc);
    unmapMmioWindow(&hw_.tlmm);
    unmapMmioWindow(&hw_.se);
    unmapMmioWindow(&hw_.wrapper);
    hwMapped_ = false;
    if (lock_) {
        IOLockFree(lock_);
        lock_ = nullptr;
    }
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    if (pollActiveLock_) {
        IOLockFree(pollActiveLock_);
        pollActiveLock_ = nullptr;
    }
    if (lpwgWaitLock_) {
        IOLockFree(lpwgWaitLock_);
        lpwgWaitLock_ = nullptr;
    }
#endif
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
__attribute__((noinline)) bool Tb376fcNovatekTouchService::bringupActiveHardware() {
    if (!hasFwInfo_) {
        IOLog("[tb376fc-touch] ERROR: missing parsed firmware info\n");
        return false;
    }
    lock_ = IOLockAlloc();
    if (!lock_) {
        return false;
    }
    IOLog("[tb376fc-touch] step=20 mapping QUPv3_1/SE4/TLMM MMIO\n");
    if (!mapMmioWindow(TB376FC_QUPV3_1_WRAPPER_BASE, TB376FC_QUPV3_1_WRAPPER_SIZE, &hw_.wrapper) ||
        !mapMmioWindow(TB376FC_TOUCH_SPI_SE_BASE, TB376FC_TOUCH_SPI_SE_SIZE, &hw_.se) ||
        !mapMmioWindow(TB376FC_TLMM_GPIO_BASE, TB376FC_TLMM_GPIO_WINDOW_SIZE, &hw_.tlmm)) {
        IOLog("[tb376fc-touch] ERROR: failed to map QUPv3_1/SE4/TLMM MMIO windows\n");
        cleanupHardware();
        return false;
    }
    hwMapped_ = true;
    hw_.allowControllerWrites = true;
    hw_.allowTlmmWrites = true;
    initXnuGeniAndTlmm(&hw_, &spi_, &tlmm_);

    // Vote QUP1/CN0/SN0 active BCM clocks on Apps RSC drv@2 before touching GCC/QUP1.
    // Non-fatal if bootloader already voted them, but logged explicitly at step=20a.
    (void)voteTouchQup1RpmhBcm(&hw_);

    if (!enableTouchGccClocks(&hw_)) {
        IOLog("[tb376fc-touch] ERROR: GCC clock enable failed\n");
        cleanupHardware();
        return false;
    }

    if (!configureActiveTouchTlmm(&hw_)) {
        IOLog("[tb376fc-touch] ERROR: TLMM gpio16..19 / gpio176 config failed\n");
        cleanupHardware();
        return false;
    }

    const uint32_t ifDis = xnuSeRd(&hw_, GENI_IF_DISABLE_RO);
    const uint32_t fwRev = xnuSeRd(&hw_, GENI_FW_REVISION_RO);
    const uint32_t clkCfg = xnuSeRd(&hw_, GENI_SER_M_CLK_CFG);
    const uint32_t clkSel = xnuSeRd(&hw_, SE_GENI_CLK_SEL) & 0x7U;
    IOLog("[tb376fc-touch] step=23 se4 fw=0x%08x if_dis=0x%x clk_cfg=0x%08x clk_sel=%u\n",
          static_cast<unsigned>(fwRev),
          static_cast<unsigned>(ifDis),
          static_cast<unsigned>(clkCfg),
          static_cast<unsigned>(clkSel));

    if (!configureTouchSmmuBypass(&hw_)) {
        IOLog("[tb376fc-touch] ERROR: Apps SMMU SID 0xa3+0xb6 S1 bypass setup failed\n");
        cleanupHardware();
        return false;
    }

    uint8_t *txVirt = nullptr;
    uint8_t *rxVirt = nullptr;
    uint64_t txPhys = 0ULL;
    uint64_t rxPhys = 0ULL;
    if (!allocContiguousSpiDmaBuffer(kTouchSpiDmaBytes, &txDmaDesc_, &txVirt, &txPhys) ||
        !allocContiguousSpiDmaBuffer(kTouchSpiDmaBytes, &rxDmaDesc_, &rxVirt, &rxPhys)) {
        IOLog("[tb376fc-touch] ERROR: failed to allocate 32 KiB SPI DMA buffers\n");
        cleanupHardware();
        return false;
    }

    memset(&busCtx_, 0, sizeof(busCtx_));
    if ((ifDis & GENI_FIFO_IF_DISABLE) != 0U) {
        useGpiSpi_ = true;
        if (!mapMmioWindow(TB376FC_GPII0_BASE, TB376FC_GPII0_SIZE, &hw_.gpi)) {
            IOLog("[tb376fc-touch] ERROR: failed to map gpi_dma1 GPII_0 0x00a10000\n");
            cleanupHardware();
            return false;
        }
        uint8_t *evRingVirt = nullptr, *txRingVirt = nullptr, *rxRingVirt = nullptr;
        uint64_t evRingPhys = 0ULL, txRingPhys = 0ULL, rxRingPhys = 0ULL;
        if (!allocContiguousSpiDmaBuffer(kTouchGpiRingAllocBytes, &evRingDesc_, &evRingVirt, &evRingPhys) ||
            !allocContiguousSpiDmaBuffer(kTouchGpiRingAllocBytes, &txRingDesc_, &txRingVirt, &txRingPhys) ||
            !allocContiguousSpiDmaBuffer(kTouchGpiRingAllocBytes, &rxRingDesc_, &rxRingVirt, &rxRingPhys)) {
            IOLog("[tb376fc-touch] ERROR: failed to allocate GPII_0 EV/TX/RX DMA rings\n");
            cleanupHardware();
            return false;
        }

        memset(&gpiSpi_, 0, sizeof(gpiSpi_));
        gpiSpi_.se.ctx = &hw_;
        gpiSpi_.se.rd32 = xnuSeRd;
        gpiSpi_.se.wr32 = xnuSeWr;
        gpiSpi_.se.delayUs = xnuDelayUs;
        gpiSpi_.gpi.ctx = &hw_;
        gpiSpi_.gpi.rd32 = xnuGpiRd;
        gpiSpi_.gpi.wr32 = xnuGpiWr;
        gpiSpi_.gpi.delayUs = xnuDelayUs;
        gpiSpi_.cache.ctx = nullptr;
        gpiSpi_.cache.clean = xnuDmaCacheCleanInval;
        gpiSpi_.cache.cleanInval = xnuDmaCacheCleanInval;
        gpiSpi_.cache.inval = xnuDmaCacheCleanInval;
        gpiSpi_.cache.dsbIshst = xnuDsbIshstCb;
        gpiSpi_.cache.dsbSy = xnuDsbSyCb;

        gpiSpi_.evRingVirt = evRingVirt;
        gpiSpi_.evRingPhys = evRingPhys;
        gpiSpi_.evRingBytes = TB376FC_GPI_EV_RING_BYTES;
        gpiSpi_.txRingVirt = txRingVirt;
        gpiSpi_.txRingPhys = txRingPhys;
        gpiSpi_.txRingBytes = TB376FC_GPI_CH_RING_BYTES;
        gpiSpi_.rxRingVirt = rxRingVirt;
        gpiSpi_.rxRingPhys = rxRingPhys;
        gpiSpi_.rxRingBytes = TB376FC_GPI_CH_RING_BYTES;
        gpiSpi_.txBufVirt = txVirt;
        gpiSpi_.txBufPhys = txPhys;
        gpiSpi_.rxBufVirt = rxVirt;
        gpiSpi_.rxBufPhys = rxPhys;
        gpiSpi_.dmaBufSize = kTouchSpiDmaBytes;

        gpiSpi_.seId = TB376FC_GPI_SE4_ID;
        gpiSpi_.speedHz = TB376FC_NT36536_SPI_MAX_HZ;
        gpiSpi_.sclkHz = TB376FC_TOUCH_SPI_DEFAULT_SCLK;
        gpiSpi_.clkSel = clkSel;
        gpiSpi_.spiMode = 0U;
        gpiSpi_.chipSelect = TB376FC_TOUCH_SPI_CS;
        gpiSpi_.bpw = 8U;
        gpiSpi_.cmdPollLimit = 50000U;
        gpiSpi_.xferPollLimit = 200000U;

        IOLog("[tb376fc-touch] step=24 gpi_spi_init (ev=0x%llx txr=0x%llx rxr=0x%llx tx=0x%llx rx=0x%llx)\n",
              static_cast<unsigned long long>(evRingPhys),
              static_cast<unsigned long long>(txRingPhys),
              static_cast<unsigned long long>(rxRingPhys),
              static_cast<unsigned long long>(txPhys),
              static_cast<unsigned long long>(rxPhys));
        const int gpiRc = tb376fcGpiSpiInit(&gpiSpi_);
        if (gpiRc != TB376FC_GPI_OK) {
            IOLog("[tb376fc-touch] ERROR: GPII_0 GPI SPI init failed (rc=%d proto=%u if_dis=0x%x "
                  "txst=%u rxst=%u evst=%u)\n",
                  gpiRc,
                  static_cast<unsigned>(gpiSpi_.protocol),
                  static_cast<unsigned>(gpiSpi_.ifDisable),
                  static_cast<unsigned>(gpiSpi_.lastTxChState),
                  static_cast<unsigned>(gpiSpi_.lastRxChState),
                  static_cast<unsigned>(gpiSpi_.lastEvChState));
            cleanupHardware();
            return false;
        }
        gpiArmed_ = true;
        busCtx_.useGpi = true;
        busCtx_.gpi = &gpiSpi_;
    } else {
        useGpiSpi_ = false;
        spi_.use_dma = 1;
        spi_.poll_only = 1;
        spi_.poll_limit = 200000U;
        spi_.dma.ctx = nullptr;
        spi_.dma.clean = xnuDmaCacheCleanInval;
        spi_.dma.clean_inval = xnuDmaCacheCleanInval;
        spi_.dma.inval = xnuDmaCacheCleanInval;
        spi_.dma.tx_virt = txVirt;
        spi_.dma.tx_phys = txPhys;
        spi_.dma.rx_virt = rxVirt;
        spi_.dma.rx_phys = rxPhys;
        spi_.dma.size = kTouchSpiDmaBytes;
        dmaArmed_ = true;

        IOLog("[tb376fc-touch] step=24 geni_spi_init/setup/set_clock (se-dma tx=0x%llx rx=0x%llx)\n",
              static_cast<unsigned long long>(txPhys),
              static_cast<unsigned long long>(rxPhys));
        int geniRc = geni_spi_init(&spi_);
        if (geniRc == 0) {
            geniRc = geni_spi_setup(&spi_, 0U /* SPI_MODE_0 */, TB376FC_TOUCH_SPI_CS);
        }
        if (geniRc == 0) {
            geniRc = geni_spi_set_clock(
                &spi_, TB376FC_NT36536_SPI_MAX_HZ, TB376FC_TOUCH_SPI_DEFAULT_SCLK, clkSel);
        }
        if (geniRc != 0) {
            IOLog("[tb376fc-touch] ERROR: GeniSpi DMA init failed (rc=%d use_dma=%d if_dis=0x%x proto=%u)\n",
                  geniRc,
                  spi_.use_dma,
                  static_cast<unsigned>(spi_.info.if_disable),
                  static_cast<unsigned>(spi_.info.protocol));
            cleanupHardware();
            return false;
        }
        busCtx_.useGpi = false;
        busCtx_.geni = &spi_;
    }

    constexpr size_t kScratchBytes = 16384U;
    uint8_t *scratch = static_cast<uint8_t *>(IOMallocZero(kScratchBytes));
    Tb376fcNt36536Diag *diag = static_cast<Tb376fcNt36536Diag *>(
        IOMallocZero(sizeof(Tb376fcNt36536Diag)));
    if (!scratch || !diag) {
        if (scratch) {
            IOFree(scratch, kScratchBytes);
        }
        if (diag) {
            IOFree(diag, sizeof(Tb376fcNt36536Diag));
        }
        cleanupHardware();
        return false;
    }

    memset(&bus_, 0, sizeof(bus_));
    bus_.ctx = &busCtx_;
    bus_.xfer = xnuNtBusXfer;
    bus_.delayUs = xnuNtDelayUs;
    bus_.scratchBuf = scratch;
    bus_.scratchBufSize = kScratchBytes;
    bus_.maxChunk = TB376FC_NT36536_TRANSFER_LEN;

    IOLog("[tb376fc-touch] step=25 tb376fcNt36536BringupAndDownload\n");
    const int dlRc = tb376fcNt36536BringupAndDownload(&bus_, &fwInfo_, diag);
    IOLog("[tb376fc-touch] step=26 download rc=%d id=%02x%02x%02x%02x%02x%02x fw=0x%02x\n",
          dlRc,
          diag->chipId[0], diag->chipId[1], diag->chipId[2],
          diag->chipId[3], diag->chipId[4], diag->chipId[5],
          static_cast<unsigned>(diag->fwVer));
    bus_.scratchBuf = nullptr;
    bus_.scratchBufSize = 0U;
    IOFree(scratch, kScratchBytes);

    tb376fc_touch_spi_protocol = useGpiSpi_ ? gpiSpi_.protocol : spi_.info.protocol;
    tb376fc_touch_spi_clk_cfg = xnuSeRd(&hw_, GENI_SER_M_CLK_CFG);
    tb376fc_touch_chip_id =
        (static_cast<uint32_t>(diag->chipId[3]) << 16) |
        (static_cast<uint32_t>(diag->chipId[4]) << 8) |
        static_cast<uint32_t>(diag->chipId[5]);
    tb376fc_touch_fw_ver = diag->fwVer;
    tb376fc_touch_probe_status = dlRc;

    const bool crcOk = (diag->readIlmCrc == fwInfo_.goldenIlmCrc) &&
                       (diag->readDlmCrc == fwInfo_.goldenDlmCrc);
    if (dlRc != TB376FC_NT36536_OK) {
        IOLog("[tb376fc-touch] active ERROR: dl_rc=%d id=%02x%02x%02x%02x%02x%02x "
              "casc=%u rst=0x%02x bld=%02x%02x fw=0x%02x hdr=%u\n",
              dlRc,
              diag->chipId[0], diag->chipId[1], diag->chipId[2],
              diag->chipId[3], diag->chipId[4], diag->chipId[5],
              static_cast<unsigned>(diag->isCascade),
              static_cast<unsigned>(diag->resetState),
              static_cast<unsigned>(diag->bldCrcStatus[0]),
              static_cast<unsigned>(diag->bldCrcStatus[1]),
              static_cast<unsigned>(diag->fwVer),
              static_cast<unsigned>(diag->headerBytesWritten));
        IOLog("[tb376fc-touch] active CRC: ilm=0x%08x/0x%08x dlm=0x%08x/0x%08x\n",
              static_cast<unsigned>(diag->readIlmCrc),
              static_cast<unsigned>(fwInfo_.goldenIlmCrc),
              static_cast<unsigned>(diag->readDlmCrc),
              static_cast<unsigned>(fwInfo_.goldenDlmCrc));
        if (useGpiSpi_) {
            uint32_t postSgfsr = 0U;
            uint32_t postCbFsr = 0U;
            (void)xnuSmmuRead32(&hw_, kSmmuGr0sGFSR, &postSgfsr);
            if (hw_.smmuBank > 0 && hw_.smmuPageSize != 0ULL) {
                const uint64_t cbOff =
                    (static_cast<uint64_t>(hw_.smmuGlobalPages) + static_cast<uint64_t>(hw_.smmuBank)) *
                    hw_.smmuPageSize;
                (void)xnuSmmuRead32(&hw_, cbOff + kSmmuCbFsrOff, &postCbFsr);
            }
            IOLog("[tb376fc-touch] gpi1 x=%u e=%u r=%u glob=%x err=%x ere=(%02x,%02x,%04x,c%u,l%u)\n",
                  static_cast<unsigned>(gpiSpi_.xferCount),
                  static_cast<unsigned>(gpiSpi_.errCount),
                  static_cast<unsigned>(gpiSpi_.recoveryCount),
                  static_cast<unsigned>(gpiSpi_.lastGlobIrq),
                  static_cast<unsigned>(gpiSpi_.lastErrorLog),
                  static_cast<unsigned>(gpiSpi_.lastEreType),
                  static_cast<unsigned>(gpiSpi_.lastEreCode),
                  static_cast<unsigned>(gpiSpi_.lastEreStatus),
                  static_cast<unsigned>(gpiSpi_.lastEreChid),
                  static_cast<unsigned>(gpiSpi_.lastEreLen));
            IOLog("[tb376fc-touch] gpi2 ch0=(%08x rp=%08x wp=%08x) ch1=(%08x rp=%08x)\n",
                  static_cast<unsigned>(gpiSpi_.snapCh0Cfg),
                  static_cast<unsigned>(gpiSpi_.snapCh0Rp),
                  static_cast<unsigned>(gpiSpi_.snapCh0Wp),
                  static_cast<unsigned>(gpiSpi_.snapCh1Cfg),
                  static_cast<unsigned>(gpiSpi_.snapCh1Rp));
            IOLog("[tb376fc-touch] gpi3 ev=(%08x rp=%08x wp=%08x) tirq=0x%x ieob=0x%x\n",
                  static_cast<unsigned>(gpiSpi_.snapEvCfg),
                  static_cast<unsigned>(gpiSpi_.lastEvWpLsb),
                  static_cast<unsigned>(gpiSpi_.snapEvWp),
                  static_cast<unsigned>(gpiSpi_.snapTypeIrq),
                  static_cast<unsigned>(gpiSpi_.snapSrcIeob));
            IOLog("[tb376fc-touch] gpi4 se=(st=0x%x dma=0x%x gsi=0x%x) smmu=(%x/%x)\n",
                  static_cast<unsigned>(gpiSpi_.snapSeStatus),
                  static_cast<unsigned>(gpiSpi_.snapSeDmaEn),
                  static_cast<unsigned>(gpiSpi_.snapSeGsiEv),
                  static_cast<unsigned>(postSgfsr),
                  static_cast<unsigned>(postCbFsr));
        } else {
            IOLog("[tb376fc-touch] active ERROR spi_snap valid=%d dma_tx=0x%08x dma_rx=0x%08x "
                  "txin=%u rxin=%u irq=0x%08x status=0x%08x\n",
                  spi_.snap_valid,
                  static_cast<unsigned>(spi_.snap_dma_tx),
                  static_cast<unsigned>(spi_.snap_dma_rx),
                  static_cast<unsigned>(spi_.snap_dma_txin),
                  static_cast<unsigned>(spi_.snap_dma_rxin),
                  static_cast<unsigned>(spi_.snap_irq),
                  static_cast<unsigned>(spi_.snap_status));
        }
        IOFree(diag, sizeof(Tb376fcNt36536Diag));
        cleanupHardware();
        return false;
    }

    IOLog("[tb376fc-touch] active: chip_id=%02x%02x%02x%02x%02x%02x casc=%u "
          "fw_ver=0x%02x grid=%ux%u pid=0x%04x crc=%s "
          "(ilm=0x%08x/0x%08x dlm=0x%08x/0x%08x) hid=registered\n",
          diag->chipId[0], diag->chipId[1], diag->chipId[2],
          diag->chipId[3], diag->chipId[4], diag->chipId[5],
          static_cast<unsigned>(diag->isCascade),
          static_cast<unsigned>(diag->fwVer),
          static_cast<unsigned>(diag->xNum),
          static_cast<unsigned>(diag->yNum),
          static_cast<unsigned>(diag->nvtPid),
          crcOk ? "ok" : "mismatch",
          static_cast<unsigned>(diag->readIlmCrc),
          static_cast<unsigned>(fwInfo_.goldenIlmCrc),
          static_cast<unsigned>(diag->readDlmCrc),
          static_cast<unsigned>(fwInfo_.goldenDlmCrc));
    IOFree(diag, sizeof(Tb376fcNt36536Diag));

    spiReady_ = true;
    if (stylusCfg_.enabled != 0U) {
        sendStylusInitCommands("boot", true);
    }
    return true;
}

bool Tb376fcNovatekTouchService::pollActiveEventOnce() {
    if (!spiReady_ || __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U ||
        tb376fcTddiIsSpiSilenced(&tddiLpwg_)) {
        return false;
    }
    uint8_t pktBuf[TB376FC_NT36536_EVENT_BUF_BYTES]{};
    IOLockLock(lock_);
    const int xferRc = tb376fcNt36536ReadEventPacket(&bus_, pktBuf, sizeof(pktBuf));
    IOLockUnlock(lock_);
    if (xferRc != TB376FC_NT36536_OK) {
        tb376fc_touch_frames_err = tb376fc_touch_frames_err + 1U;
        if (diagVerbose_ && errLogCount_ < 4U) {
            errLogCount_++;
            IOLog("[tb376fc-touch] xfer_err rc=%d\n", xferRc);
        }
        return false;
    }

    Tb376fcNt36536EventFrame evt{};
    const int parseRc = tb376fcNt36536ParseEventPacket(pktBuf, sizeof(pktBuf), &evt);
    if (parseRc != TB376FC_NT36536_OK) {
        tb376fc_touch_frames_err = tb376fc_touch_frames_err + 1U;
        if (diagVerbose_ && errLogCount_ < 4U) {
            errLogCount_++;
            IOLog("[tb376fc-touch] pkt_err rc=%d b=%02x%02x%02x%02x%02x%02x c=%02x\n",
                  parseRc,
                  static_cast<unsigned>(pktBuf[1]), static_cast<unsigned>(pktBuf[2]),
                  static_cast<unsigned>(pktBuf[3]), static_cast<unsigned>(pktBuf[4]),
                  static_cast<unsigned>(pktBuf[5]), static_cast<unsigned>(pktBuf[6]),
                  static_cast<unsigned>(pktBuf[65]));
        }
        return false;
    }
    if (evt.packetType == TB376FC_NT36536_PKT_IDLE) {
        if (!touchIsDisplayLiveAwake() && tapWake_.tapActive != 0U) {
            uint32_t durMs = 0U;
            const uint64_t nowMs = touchNowMs();
            const bool covClosed = isSmartCoverClosed();
            const bool wakeHoldoff = isTouchWakeHoldoffActive(covClosed, nowMs);
            if (tb376fcTapWakeStepEx(&tapWake_, false, covClosed, wakeHoldoff, 0U,
                                     tapWake_.downX, tapWake_.downY, nowMs, &durMs)) {
                const int wrc = tb376fc_spmi_keys_inject_power(40U);
                const uint32_t wakes = __atomic_add_fetch(&tb376fc_touch_tap_wakes, 1U, __ATOMIC_RELAXED);
                IOLog("[tb376fc-touch] tap-to-wake mode=%u xy=(%u,%u) dur=%ums wakes=%u rc=%d\n",
                      static_cast<unsigned>(tapWake_.mode),
                      static_cast<unsigned>(tapWake_.downX),
                      static_cast<unsigned>(tapWake_.downY),
                      static_cast<unsigned>(durMs),
                      static_cast<unsigned>(wakes), wrc);
            }
        }
        return true;
    }
    if (evt.packetType != TB376FC_NT36536_PKT_NORMAL) {
        if (evt.packetType == TB376FC_NT36536_PKT_ESD_RESET && stylusCfg_.enabled != 0U) {
            cancelActiveStylusIfNeeded("esd");
            stylusReinitPending_ = true;
        }
        tb376fc_touch_frames_err = tb376fc_touch_frames_err + 1U;
        return false;
    }

    tb376fc_touch_frames_ok = tb376fc_touch_frames_ok + 1U;
    if (!touchIsDisplayLiveAwake()) {
        if (lastContactCount_ > 0U || lastActiveFingerCount_ > 0U) {
            cancelContactsForSleepLocked(true);
        } else if (stylusCfg_.enabled != 0U) {
            cancelActiveStylusIfNeeded("sleep-pkt");
        }
        tb376fc_touch_sleep_suppressed = tb376fc_touch_sleep_suppressed + 1U;
        __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
        tb376fcTouchFilterFilterReset(&holdFilter_);
        lastContactCount_ = 0U;
        lastActiveFingerCount_ = 0U;

        uint8_t activeCnt = 0U;
        uint16_t fx = 0U, fy = 0U;
        const uint8_t nF = (evt.fingerCount <= TB376FC_TOUCH_MAX_FINGERS)
                             ? evt.fingerCount
                             : static_cast<uint8_t>(TB376FC_TOUCH_MAX_FINGERS);
        for (uint8_t i = 0U; i < nF; ++i) {
            const uint8_t st = evt.fingers[i].status;
            if (st == TB376FC_NVT_EVT_ENTER || st == TB376FC_NVT_EVT_MOVE) {
                if (activeCnt == 0U) {
                    fx = evt.fingers[i].dispX;
                    fy = evt.fingers[i].dispY;
                }
                activeCnt++;
            }
        }
        static uint32_t sSleepTouchLog = 0U;
        if (activeCnt != (tapWake_.tapActive ? 1U : 0U) && sSleepTouchLog < 12U) {
            ++sSleepTouchLog;
            IOLog("[tb376fc-touch] sleep-touch a=%u xy=(%u,%u) cov=%u\n",
                  static_cast<unsigned>(activeCnt),
                  static_cast<unsigned>(fx), static_cast<unsigned>(fy),
                  isSmartCoverClosed() ? 1U : 0U);
        }
        uint32_t durMs = 0U;
        const uint64_t tapNowMs = touchNowMs();
        const bool covClosed = isSmartCoverClosed();
        const bool wakeHoldoff = isTouchWakeHoldoffActive(covClosed, tapNowMs);
        if (tb376fcTapWakeStepEx(&tapWake_, false, covClosed, wakeHoldoff, activeCnt,
                                 fx, fy, tapNowMs, &durMs)) {
            const int wrc = tb376fc_spmi_keys_inject_power(40U);
            const uint32_t wakes = __atomic_add_fetch(&tb376fc_touch_tap_wakes, 1U, __ATOMIC_RELAXED);
            IOLog("[tb376fc-touch] tap-to-wake mode=%u xy=(%u,%u) dur=%ums wakes=%u rc=%d\n",
                  static_cast<unsigned>(tapWake_.mode),
                  static_cast<unsigned>(tapWake_.downX),
                  static_cast<unsigned>(tapWake_.downY),
                  static_cast<unsigned>(durMs),
                  static_cast<unsigned>(wakes), wrc);
        }
        return true;
    }

    // Active Stylus decode & direct 0x0D/0x20 dispatch (MUST run BEFORE finger early-return!)
    const uint64_t pktNowTicks = mach_absolute_time();
    const uint64_t pktNowNs = touchNowNs();
    const uint64_t pktNowMs = pktNowNs / 1000000ULL;
    if (stylusCfg_.enabled != 0U) {
        Tb376fcStylusParsedPacket penPkt{};
        const Tb376fcStylusPktKind penKind =
            tb376fcStylusParsePacket(pktBuf, sizeof(pktBuf), &penPkt);
        if (penKind == TB376FC_STYLUS_PKT_COORD ||
            penKind == TB376FC_STYLUS_PKT_EXIT ||
            penKind == TB376FC_STYLUS_PKT_MAC ||
            penKind == TB376FC_STYLUS_PKT_ID ||
            penKind == TB376FC_STYLUS_PKT_OOB) {
            const uint32_t dispRot = queryDisplayRotationCached();
            const bool fullPanel =
                (viewport_.viewportY == 0U && viewport_.viewportHeight >= TB376FC_PANEL_HEIGHT);
            const uint32_t vpW = (viewport_.viewportWidth >= 1000U)
                                     ? viewport_.viewportWidth
                                     : TB376FC_PANEL_WIDTH;
            const uint32_t vpH = (viewport_.viewportHeight >= 1000U)
                                     ? viewport_.viewportHeight
                                     : TB376FC_PANEL_HEIGHT;
            const uint8_t prevRange = stylusState_.inRange;
            const uint8_t prevTip = stylusState_.tipDown;

            Tb376fcStylusHidEvent hidEv{};
            tb376fcStylusStepPacket(&stylusState_, &stylusCfg_, &penPkt,
                                    dispRot, fullPanel, vpW, vpH, viewport_.viewportY,
                                    pktNowMs, pktNowNs, &hidEv);
            if (penPkt.batteryValid != 0U && stylusDev_ != nullptr) {
                stylusDev_->updateBatteryPercent(penPkt.batteryPct);
            }

            __atomic_store_n(&tb376fc_stylus_in_range,
                             static_cast<uint32_t>(stylusState_.inRange), __ATOMIC_RELEASE);
            __atomic_store_n(&tb376fc_stylus_tip_down,
                             static_cast<uint32_t>(stylusState_.tipDown), __ATOMIC_RELEASE);
            // Always sync hover/tip transition timestamps BEFORE finger early-return so 200 ms
            // liftOffTimeoutMs / hoverTimeoutMs grace windows work even on stylus-only strokes!
            tb376fcStylusPalmSyncStylus(&stylusPalm_, stylusState_.inRange, stylusState_.tipDown, pktNowMs);

            if (hidEv.emit != 0U) {
                __atomic_store_n(&tb376fc_stylus_last_activity_ns, pktNowNs, __ATOMIC_RELEASE);
                bumpStylusActivitySeq();
                if (stylusDev_ && stylusDev_->dispatchDigitizerEvent(pktNowTicks, hidEv)) {
                    __atomic_fetch_add(&tb376fc_stylus_frames_sent, 1U, __ATOMIC_RELAXED);
                }
                if ((stylusState_.inRange != prevRange || stylusState_.tipDown != prevTip) &&
                    stylusLogCount_ < 24U) {
                    stylusLogCount_++;
                    IOLog("[tb376fc-stylus] pen r=%u t=%u m=0x%x p=%u d=%u tilt=(%d,%d) xy=(%u,%u)\n",
                          static_cast<unsigned>(hidEv.range),
                          static_cast<unsigned>(hidEv.touch),
                          static_cast<unsigned>(hidEv.eventMask),
                          static_cast<unsigned>(penPkt.pressure),
                          static_cast<unsigned>(penPkt.distance),
                          static_cast<int>(penPkt.tiltX),
                          static_cast<int>(penPkt.tiltY),
                          static_cast<unsigned>(hidEv.dispX),
                          static_cast<unsigned>(hidEv.dispY));
                }
            }
            // Secondary fallback: SPI pktBuf[77] bit 0 barrel button for non-BLE pens.
            if (penKind == TB376FC_STYLUS_PKT_COORD || penKind == TB376FC_STYLUS_PKT_EXIT) {
                Tb376fcStylusGestureAction spiAct{};
                tb376fcStylusBtnStepSpi(&stylusBtn_, &stylusCfg_,
                                        (penKind == TB376FC_STYLUS_PKT_COORD) ? penPkt.barrelBtn1 : 0U,
                                        stylusState_.inRange, pktNowMs, &spiAct);
                dispatchStylusGestureAction(pktNowTicks, pktNowNs, spiAct, "spi");
            }
        }
    }

    if (evt.fingerCount == 0U && lastContactCount_ == 0U) {
        return true;
    }

    Tb376fcTouchMappedFrame mapped{};
    uint32_t currentIdMask = 0U;
    const uint8_t curCount = (evt.fingerCount <= TB376FC_TOUCH_MAX_FINGERS)
                                 ? evt.fingerCount
                                 : static_cast<uint8_t>(TB376FC_TOUCH_MAX_FINGERS);
    for (uint8_t i = 0U; i < curCount; ++i) {
        const Tb376fcNt36536Finger &src = evt.fingers[i];
        if (src.id < 1U || src.id > TB376FC_TOUCH_MAX_FINGERS) {
            continue;
        }
        const uint32_t bit = (1U << (src.id - 1U));
        if ((currentIdMask & bit) != 0U) {
            continue;
        }
        currentIdMask |= bit;
        Tb376fcTouchMappedContact &dst = mapped.contacts[mapped.contactCount++];
        dst.slot = src.slot;
        dst.trackingId = src.id;
        dst.status = src.status;
        dst.tipDown = (src.status == TB376FC_NVT_EVT_ENTER ||
                       src.status == TB376FC_NVT_EVT_MOVE) ? 1U : 0U;
        dst.panelX = src.dispX;
        dst.panelY = src.dispY;
        if (viewport_.viewportY == 0U && viewport_.viewportHeight >= TB376FC_PANEL_HEIGHT) {
            dst.inSafeViewport = 1U;
            dst.clamped = 0U;
            dst.x = src.dispX;
            dst.y = src.dispY;
        } else {
            dst.inSafeViewport = src.inViewport ? 1U : 0U;
            dst.clamped = src.inViewport ? 0U : 1U;
            dst.x = src.viewportX;
            dst.y = src.viewportY;
        }
        dst.area = src.touchMajor;
        dst.pressure = src.pressure;
        if (dst.tipDown != 0U) {
            mapped.activeCount++;
        }
    }

    // Explicitly include lifted fingers (present in previous frame, absent now) with tipDown=0
    // so IOHIDEventDriver reliably emits Touch Up for each lifted Contact Identifier.
    for (uint8_t p = 0U; p < lastContactCount_ && mapped.contactCount < TB376FC_TOUCH_MAX_FINGERS; ++p) {
        const Tb376fcTouchMappedContact &prev = lastContacts_[p];
        if (prev.tipDown == 0U || prev.trackingId == 0U || prev.trackingId > TB376FC_TOUCH_MAX_FINGERS) {
            continue;
        }
        const uint32_t bit = (1U << (prev.trackingId - 1U));
        if ((currentIdMask & bit) == 0U) {
            Tb376fcTouchMappedContact &lifted = mapped.contacts[mapped.contactCount++];
            lifted = prev;
            lifted.status = TB376FC_NVT_EVT_RELEASE;
            lifted.tipDown = 0U;
        }
    }

    // Deterministic Layer-1 Palm Rejection (zero stuck touches, binary-verified 24A446 + NT36536):
    // - Hover/tip + 200ms Apple liftOff/hover grace + NT36536 touchMajor BigPalm (>=28 always, >=18 in 10s session)
    // - 36ms pre-hover roll-in holdback during active 10s stylus session
    // - Unified atomic multi-touch + per-contact palm cancel (Confidence=0 + Hand(3) + Cancel 0x80)
    //   so cancelling a palm never lifts or disrupts concurrent genuine fingertip contacts!
    Tb376fcTouchMappedFrame hidOut{};
    const uint32_t preStepDeliveredMask = stylusPalm_.deliveredDownMask;
    uint32_t palmCancelMask = 0U;
    uint8_t cancelCount = 0U;
    uint32_t palmSupDelta = 0U;
    uint8_t palmDiagId = 0U;
    uint8_t palmDiagArea = 0U;
    if (stylusCfg_.enabled != 0U && stylusCfg_.palmMode != 0U) {
        Tb376fcStylusPalmContact pIn[TB376FC_TOUCH_MAX_FINGERS]{};
        Tb376fcStylusPalmContact pOut[TB376FC_TOUCH_MAX_FINGERS]{};
        const uint8_t pInCount = (mapped.contactCount <= TB376FC_TOUCH_MAX_FINGERS)
                                     ? mapped.contactCount
                                     : static_cast<uint8_t>(TB376FC_TOUCH_MAX_FINGERS);
        for (uint8_t i = 0U; i < pInCount; ++i) {
            pIn[i].trackingId = mapped.contacts[i].trackingId;
            pIn[i].tipDown = mapped.contacts[i].tipDown;
            pIn[i].origIdx = i;
            pIn[i].cancelled = 0U;
            pIn[i].area = (mapped.contacts[i].area <= 255U)
                              ? static_cast<uint8_t>(mapped.contacts[i].area)
                              : 255U;
            pIn[i].reason = TB376FC_STYLUS_PALM_RSN_NONE;
            if (pIn[i].area >= palmDiagArea) {
                palmDiagArea = pIn[i].area;
                palmDiagId = pIn[i].trackingId;
            }
        }
        uint8_t pOutCount = 0U;
        tb376fcStylusPalmFilterStep(&stylusPalm_, &stylusCfg_,
                                    stylusState_.inRange, stylusState_.tipDown, pktNowMs,
                                    pIn, pInCount, pOut, &pOutCount, &palmSupDelta);
        if (palmSupDelta != 0U) {
            __atomic_fetch_add(&tb376fc_stylus_palm_suppressed, palmSupDelta, __ATOMIC_RELAXED);
        }
        for (uint8_t i = 0U; i < pOutCount && hidOut.contactCount < TB376FC_TOUCH_MAX_FINGERS; ++i) {
            Tb376fcTouchMappedContact c = mapped.contacts[pOut[i].origIdx];
            if (pOut[i].cancelled != 0U) {
                c.status = TB376FC_NVT_EVT_RELEASE;
                c.tipDown = 0U;
                if (c.trackingId >= 1U && c.trackingId <= TB376FC_TOUCH_MAX_FINGERS) {
                    palmCancelMask |= (1U << (c.trackingId - 1U));
                }
                cancelCount++;
            } else if (c.tipDown != 0U) {
                hidOut.activeCount++;
            }
            hidOut.contacts[hidOut.contactCount++] = c;
        }
    } else {
        hidOut = mapped;
    }

    const uint8_t prevActive = lastActiveFingerCount_;

    // Track single-finger edge-swipe start BEFORE emitting the HID report so the IOHIDEventDriver
    // dispatchEvent wrapper marks kIOHIDDigitizerEventFromEdgeTip (0x800) synchronously.
    // Multi-finger gestures (activeCount >= 2) never assert FromEdgeTip.
    if (hidOut.activeCount == 0U) {
        if (prevActive == 0U) {
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
        }
    } else if (hidOut.activeCount >= 2U) {
        __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
    } else if (prevActive == 0U) {
        uint32_t isEdge = 0U;
        for (uint8_t i = 0U; i < hidOut.contactCount && i < TB376FC_TOUCH_MAX_FINGERS; ++i) {
            if (hidOut.contacts[i].tipDown != 0U) {
                isEdge = tb376fcTouchFilterIsEdgeStart(hidOut.contacts[i].y, viewport_.viewportHeight) ? 1U : 0U;
                break;
            }
        }
        __atomic_store_n(&gTb376fcEdgeSwipeActive, isEdge, __ATOMIC_RELEASE);
    }

    if (!touchIsDisplayLiveAwake()) {
        if (lastContactCount_ > 0U || lastActiveFingerCount_ > 0U) {
            // Restore pre-step deliveredDownMask: hidOut for this frame was not emitted, so
            // any finger lifted/palm-cancelled by tb376fcStylusPalmFilterStep() above is still
            // down in IOHIDEventDriver and must be cancelled atomically on sleep.
            stylusPalm_.deliveredDownMask = preStepDeliveredMask;
            cancelContactsForSleepLocked(true);
        }
        tb376fc_touch_sleep_suppressed = tb376fc_touch_sleep_suppressed + 1U;
        __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
        tb376fcTouchFilterFilterReset(&holdFilter_);
        tb376fcStylusPalmReset(&stylusPalm_);
        lastContactCount_ = 0U;
        lastActiveFingerCount_ = 0U;
        return true;
    }

    IOReturn hidRc = kIOReturnSuccess;
    if (hidOut.contactCount > 0U) {
        hidRc = emitHidReportEx(hidOut, palmCancelMask);
    }
    if ((palmSupDelta != 0U || cancelCount != 0U) && palmLogCount_ < 16U) {
        palmLogCount_++;
        IOLog("[tb376fc-stylus] palm id=%u area=%u r=%u can=%u sup=%u big=%u def=%u\n",
              static_cast<unsigned>(palmDiagId),
              static_cast<unsigned>(palmDiagArea),
              static_cast<unsigned>(stylusState_.inRange),
              static_cast<unsigned>(stylusPalm_.cancelledCount),
              static_cast<unsigned>(stylusPalm_.suppressedCount),
              static_cast<unsigned>(stylusPalm_.areaRejectedCount),
              static_cast<unsigned>(stylusPalm_.deferRejectedCount));
    }

    if (hidOut.activeCount == 0U) {
        __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
    }

    // Save physically-down contacts for next frame's lift diff (ensures palm FSM always sees physical lifts).
    lastContactCount_ = 0U;
    for (uint8_t i = 0U; i < mapped.contactCount && lastContactCount_ < TB376FC_TOUCH_MAX_FINGERS; ++i) {
        if (mapped.contacts[i].tipDown != 0U) {
            lastContacts_[lastContactCount_++] = mapped.contacts[i];
        }
    }
    lastActiveFingerCount_ = hidOut.activeCount;

    if (diagVerbose_ && (hidOut.activeCount != prevActive) && touchLogCount_ < 12U) {
        touchLogCount_++;
        const uint16_t x0 = (hidOut.contactCount > 0U) ? hidOut.contacts[0].x : 0U;
        const uint16_t y0 = (hidOut.contactCount > 0U) ? hidOut.contacts[0].y : 0U;
        const uint8_t id0 = (hidOut.contactCount > 0U) ? hidOut.contacts[0].trackingId : 0U;
        const uint16_t rx0 = (evt.fingerCount > 0U) ? evt.fingers[0].rawX : 0U;
        const uint16_t ry0 = (evt.fingerCount > 0U) ? evt.fingers[0].rawY : 0U;
        IOLog("[tb376fc-touch] touch a=%u id=%u raw=(%u,%u) xy=(%u,%u) rc=0x%x\n",
              static_cast<unsigned>(hidOut.activeCount),
              static_cast<unsigned>(id0),
              static_cast<unsigned>(rx0),
              static_cast<unsigned>(ry0),
              static_cast<unsigned>(x0),
              static_cast<unsigned>(y0),
              static_cast<unsigned>(hidRc));
    }

    // Do NOT emit Consumer Menu (0x0c/0x40): declaring Menu 0x40 in the HID descriptor causes
    // 24A446 backboardd BKButtonHapticsController::applyDefinitions to stall indefinitely.
    // Bottom-edge unlock uses kIOHIDDigitizerEventFromEdgeTip (0x800) via installEventDriverEdgeWrapper.
    return true;
}

void Tb376fcNovatekTouchService::runQemuSyntheticTouchSuite() {
    IOLog("[tb376fc-touch] sim: injecting bottom-edge swipe-up + lift + mid-screen tap\n");
    __atomic_store_n(&gTb376fcEdgeSwipeActive, 1U, __ATOMIC_RELEASE);
    for (uint32_t step = 0U; step <= 16U; ++step) {
        Tb376fcTouchMappedFrame frame{};
        frame.contactCount = 1U;
        frame.activeCount = (step < 16U) ? 1U : 0U;
        frame.contacts[0].slot = 0U;
        frame.contacts[0].trackingId = 1U;
        frame.contacts[0].status = (step == 0U) ? TB376FC_NVT_EVT_ENTER
                                   : ((step < 16U) ? TB376FC_NVT_EVT_MOVE : TB376FC_NVT_EVT_RELEASE);
        frame.contacts[0].tipDown = (step < 16U) ? 1U : 0U;
        frame.contacts[0].inSafeViewport = 1U;
        frame.contacts[0].x = 1752U;
        frame.contacts[0].y = static_cast<uint16_t>(1580U - (step * 55U));
        frame.contacts[0].area = 12U;
        frame.contacts[0].pressure = 1U;
        (void)emitHidReport(frame);
        IOSleep(16U);
    }
    __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
    IOSleep(200U);

    // Mid-screen tap down + up (non-edge)
    for (uint32_t ph = 0U; ph < 2U; ++ph) {
        Tb376fcTouchMappedFrame frame{};
        frame.contactCount = 1U;
        frame.activeCount = (ph == 0U) ? 1U : 0U;
        frame.contacts[0].slot = 0U;
        frame.contacts[0].trackingId = 2U;
        frame.contacts[0].status = (ph == 0U) ? TB376FC_NVT_EVT_ENTER : TB376FC_NVT_EVT_RELEASE;
        frame.contacts[0].tipDown = (ph == 0U) ? 1U : 0U;
        frame.contacts[0].inSafeViewport = 1U;
        frame.contacts[0].x = 1752U;
        frame.contacts[0].y = 800U;
        frame.contacts[0].area = 12U;
        frame.contacts[0].pressure = 1U;
        (void)emitHidReport(frame);
        IOSleep(32U);
    }
    IOSleep(120U);

    // Home Screen icon region tap down + up (440, 280)
    for (uint32_t ph = 0U; ph < 2U; ++ph) {
        Tb376fcTouchMappedFrame frame{};
        frame.contactCount = 1U;
        frame.activeCount = (ph == 0U) ? 1U : 0U;
        frame.contacts[0].slot = 0U;
        frame.contacts[0].trackingId = 3U;
        frame.contacts[0].status = (ph == 0U) ? TB376FC_NVT_EVT_ENTER : TB376FC_NVT_EVT_RELEASE;
        frame.contacts[0].tipDown = (ph == 0U) ? 1U : 0U;
        frame.contacts[0].inSafeViewport = 1U;
        frame.contacts[0].x = 440U;
        frame.contacts[0].y = 280U;
        frame.contacts[0].area = 12U;
        frame.contacts[0].pressure = 1U;
        (void)emitHidReport(frame);
        IOSleep(32U);
    }
    IOSleep(120U);

    // Home Screen dock region tap down + up (1752, 1460)
    for (uint32_t ph = 0U; ph < 2U; ++ph) {
        Tb376fcTouchMappedFrame frame{};
        frame.contactCount = 1U;
        frame.activeCount = (ph == 0U) ? 1U : 0U;
        frame.contacts[0].slot = 0U;
        frame.contacts[0].trackingId = 4U;
        frame.contacts[0].status = (ph == 0U) ? TB376FC_NVT_EVT_ENTER : TB376FC_NVT_EVT_RELEASE;
        frame.contacts[0].tipDown = (ph == 0U) ? 1U : 0U;
        frame.contacts[0].inSafeViewport = 1U;
        frame.contacts[0].x = 1752U;
        frame.contacts[0].y = 1460U;
        frame.contacts[0].area = 12U;
        frame.contacts[0].pressure = 1U;
        (void)emitHidReport(frame);
        IOSleep(32U);
    }
    syncDisplayUuidAndHidStack(true, 999U);
}

void Tb376fcNovatekTouchService::runMultiTouchLiveSelfTest() {
    // Boot-arg-gated verify-only self-test (tb376fc-touch-mt-selftest=1, fail-closed 0 in prod):
    // Exercises 2-finger pinch + out-of-order lift (2->1->0), 4-finger simultaneous + all-lift (4->0),
    // and mixed per-contact palm cancel (id=1 stays Finger while id=2 cancels as Hand+Cancel) through
    // real 24A446 IOHIDEventDriver::handleDigitizerCollectionReport.
    if (!sdimSynced_ && sdimSwapArg_ != 0U) {
        syncDisplayUuidAndHidStack(false, 999U);
    }
    tb376fcTouchFilterFilterReset(&holdFilter_);
    const uint32_t vpW = (viewport_.viewportWidth >= 1000U) ? viewport_.viewportWidth : TB376FC_PANEL_WIDTH;
    const uint32_t vpH = (viewport_.viewportHeight >= 1000U) ? viewport_.viewportHeight : TB376FC_PANEL_HEIGHT;
    const uint16_t cx = static_cast<uint16_t>(vpW / 2U);
    const uint16_t cy = static_cast<uint16_t>(vpH / 2U);
    auto makeContact = [](uint8_t tid, uint16_t x, uint16_t y, uint8_t evt, bool down) {
        Tb376fcTouchMappedContact c{};
        c.slot = static_cast<uint8_t>(tid - 1U);
        c.trackingId = tid;
        c.status = evt;
        c.tipDown = down ? 1U : 0U;
        c.inSafeViewport = 1U;
        c.x = x;
        c.y = y;
        c.area = 12U;
        c.pressure = down ? 1U : 0U;
        return c;
    };

    const uint32_t ev2Before = __atomic_load_n(&tb376fc_mt_events_2f, __ATOMIC_ACQUIRE);
    const uint32_t ev4Before = __atomic_load_n(&tb376fc_mt_events_4f, __ATOMIC_ACQUIRE);
    const uint32_t canBefore = __atomic_load_n(&tb376fc_mt_palm_cancels, __ATOMIC_ACQUIRE);
    __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);

    auto beginTouchPacer = [](uint32_t stepMs) -> Tb376fcBenchPacer {
        const uint32_t stepUs = tb376fcBenchStepMsToUs(stepMs);
        uint64_t stepTicks = 0ULL;
        nanoseconds_to_absolutetime(static_cast<uint64_t>(stepUs) * 1000ULL, &stepTicks);
        Tb376fcBenchPacer p{};
        tb376fcBenchPacerStart(&p, mach_absolute_time(), stepTicks, stepMs, stepUs);
        return p;
    };
    auto waitTouchPacer = [](Tb376fcBenchPacer &p) {
        uint64_t dl = 0ULL;
        if (tb376fcBenchPacerNextDeadline(&p, mach_absolute_time(), &dl) != 0) {
            clock_delay_until(dl);
        }
    };

    // 1. 2-finger spread + out-of-order lift (2 -> 1 -> 0)
    {
        Tb376fcBenchPacer mtPacer = beginTouchPacer(8U);
        for (uint32_t s = 0U; s <= 5U; ++s) {
            Tb376fcTouchMappedFrame f{};
            const uint16_t dx = static_cast<uint16_t>(120U + (s * 20U));
            const uint8_t ev = (s == 0U) ? TB376FC_NVT_EVT_ENTER : TB376FC_NVT_EVT_MOVE;
            f.contacts[0] = makeContact(1U, static_cast<uint16_t>(cx - dx), cy, ev, true);
            f.contacts[1] = makeContact(2U, static_cast<uint16_t>(cx + dx), cy, ev, true);
            f.contactCount = 2U;
            f.activeCount = 2U;
            (void)emitHidReportEx(f, 0U);
            waitTouchPacer(mtPacer);
        }
        {
            // Lift id=1 while id=2 remains active
            Tb376fcTouchMappedFrame f{};
            f.contacts[0] = makeContact(1U, static_cast<uint16_t>(cx - 220U), cy, TB376FC_NVT_EVT_RELEASE, false);
            f.contacts[1] = makeContact(2U, static_cast<uint16_t>(cx + 230U), cy, TB376FC_NVT_EVT_MOVE, true);
            f.contactCount = 2U;
            f.activeCount = 1U;
            (void)emitHidReportEx(f, 0U);
            waitTouchPacer(mtPacer);
        }
        {
            // Continue id=2 alone, then lift id=2 cleanly
            Tb376fcTouchMappedFrame f{};
            f.contacts[0] = makeContact(2U, static_cast<uint16_t>(cx + 240U), cy, TB376FC_NVT_EVT_MOVE, true);
            f.contactCount = 1U;
            f.activeCount = 1U;
            (void)emitHidReportEx(f, 0U);
            waitTouchPacer(mtPacer);
            f.contacts[0] = makeContact(2U, static_cast<uint16_t>(cx + 240U), cy, TB376FC_NVT_EVT_RELEASE, false);
            f.activeCount = 0U;
            (void)emitHidReportEx(f, 0U);
            IOSleep(16U);
        }
    }

    // 2. 4-finger simultaneous down + move + atomic 4->0 lift
    {
        Tb376fcBenchPacer mtPacer = beginTouchPacer(8U);
        for (uint32_t s = 0U; s <= 4U; ++s) {
            Tb376fcTouchMappedFrame f{};
            const bool down = (s < 4U);
            const uint8_t ev = (s == 0U) ? TB376FC_NVT_EVT_ENTER : (down ? TB376FC_NVT_EVT_MOVE : TB376FC_NVT_EVT_RELEASE);
            const uint16_t dy = static_cast<uint16_t>(s * 12U);
            f.contacts[0] = makeContact(1U, static_cast<uint16_t>(cx - 300U), static_cast<uint16_t>(cy - dy), ev, down);
            f.contacts[1] = makeContact(2U, static_cast<uint16_t>(cx - 100U), static_cast<uint16_t>(cy - dy), ev, down);
            f.contacts[2] = makeContact(3U, static_cast<uint16_t>(cx + 100U), static_cast<uint16_t>(cy - dy), ev, down);
            f.contacts[3] = makeContact(4U, static_cast<uint16_t>(cx + 300U), static_cast<uint16_t>(cy - dy), ev, down);
            f.contactCount = 4U;
            f.activeCount = down ? 4U : 0U;
            (void)emitHidReportEx(f, 0U);
            waitTouchPacer(mtPacer);
        }
    }
    IOSleep(16U);

    // 3. Mixed per-contact palm cancel: id=1 stays active Finger while id=2 cancels as Hand+Cancel
    {
        Tb376fcBenchPacer mtPacer = beginTouchPacer(8U);
        Tb376fcTouchMappedFrame f{};
        f.contacts[0] = makeContact(1U, static_cast<uint16_t>(cx - 160U), cy, TB376FC_NVT_EVT_ENTER, true);
        f.contacts[1] = makeContact(2U, static_cast<uint16_t>(cx + 160U), cy, TB376FC_NVT_EVT_ENTER, true);
        f.contactCount = 2U;
        f.activeCount = 2U;
        (void)emitHidReportEx(f, 0U);
        waitTouchPacer(mtPacer);

        f.contacts[0] = makeContact(1U, static_cast<uint16_t>(cx - 170U), cy, TB376FC_NVT_EVT_MOVE, true);
        f.contacts[1] = makeContact(2U, static_cast<uint16_t>(cx + 160U), cy, TB376FC_NVT_EVT_RELEASE, false);
        f.contactCount = 2U;
        f.activeCount = 1U;
        (void)emitHidReportEx(f, (1U << 1U));  // Cancel ONLY id=2
        waitTouchPacer(mtPacer);

        f.contacts[0] = makeContact(1U, static_cast<uint16_t>(cx - 180U), cy, TB376FC_NVT_EVT_RELEASE, false);
        f.contactCount = 1U;
        f.activeCount = 0U;
        (void)emitHidReportEx(f, 0U);
        waitTouchPacer(mtPacer);
    }

    const uint32_t ev2Delta = __atomic_load_n(&tb376fc_mt_events_2f, __ATOMIC_ACQUIRE) - ev2Before;
    const uint32_t ev4Delta = __atomic_load_n(&tb376fc_mt_events_4f, __ATOMIC_ACQUIRE) - ev4Before;
    const uint32_t canDelta = __atomic_load_n(&tb376fc_mt_palm_cancels, __ATOMIC_ACQUIRE) - canBefore;
    const uint32_t maxCh = __atomic_load_n(&tb376fc_mt_max_children, __ATOMIC_ACQUIRE);
    const bool ok = (maxCh >= 4U && ev2Delta >= 8U && ev4Delta >= 4U && canDelta >= 1U);
    tb376fcTouchFilterFilterReset(&holdFilter_);
    IOLog("[tb376fc-touch] mt_selftest max_ch=%u ev2=%u ev4=%u palm_can=%u rpt=%u result=%s\n",
          static_cast<unsigned>(maxCh),
          static_cast<unsigned>(ev2Delta),
          static_cast<unsigned>(ev4Delta),
          static_cast<unsigned>(canDelta),
          static_cast<unsigned>(tb376fc_touch_hid_reports_sent),
          ok ? "PASS" : "FAIL");
    syncDisplayUuidAndHidStack(true, 999U);
}

void Tb376fcNovatekTouchService::runAutoloopSwipeSuite(uint32_t profile) {
    if (!sdimSynced_ && sdimSwapArg_ != 0U) {
        syncDisplayUuidAndHidStack(false, 999U);
    }
    if (pollActiveLock_) IOLockLock(pollActiveLock_);
    cancelContactsForSleepLocked(true);
    if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
    const uint32_t vpW = (viewport_.viewportWidth >= 1000U) ? viewport_.viewportWidth : TB376FC_PANEL_WIDTH;
    const uint32_t vpH = (viewport_.viewportHeight >= 1000U) ? viewport_.viewportHeight : TB376FC_PANEL_HEIGHT;
    IOLog("[tb376fc-autoloop] swipe START profile=%u vp=%ux%u rpt=%u\n",
          static_cast<unsigned>(profile), static_cast<unsigned>(vpW), static_cast<unsigned>(vpH),
          static_cast<unsigned>(tb376fc_touch_hid_reports_sent));
    uint8_t nextTid = 1U;
    auto emitPt = [&](uint8_t tid, int32_t x, int32_t y, uint8_t evt, bool tipDown) {
        if (x < 0) x = 0;
        if (y < 0) y = 0;
        if (static_cast<uint32_t>(x) >= vpW) x = static_cast<int32_t>(vpW - 1U);
        if (static_cast<uint32_t>(y) >= vpH) y = static_cast<int32_t>(vpH - 1U);
        Tb376fcTouchMappedFrame frame{};
        frame.contactCount = 1U;
        frame.activeCount = tipDown ? 1U : 0U;
        frame.contacts[0].slot = 0U;
        frame.contacts[0].trackingId = tid;
        frame.contacts[0].status = evt;
        frame.contacts[0].tipDown = tipDown ? 1U : 0U;
        frame.contacts[0].inSafeViewport = 1U;
        frame.contacts[0].x = static_cast<uint16_t>(x);
        frame.contacts[0].y = static_cast<uint16_t>(y);
        frame.contacts[0].area = 14U;
        frame.contacts[0].pressure = tipDown ? 1U : 0U;
        if (pollActiveLock_) IOLockLock(pollActiveLock_);
        (void)emitHidReport(frame);
        if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
    };
    auto beginSwipePacer = [](uint32_t stepMs) -> Tb376fcBenchPacer {
        const uint32_t stepUs = tb376fcBenchStepMsToUs(stepMs);
        uint64_t stepTicks = 0ULL;
        nanoseconds_to_absolutetime(static_cast<uint64_t>(stepUs) * 1000ULL, &stepTicks);
        Tb376fcBenchPacer p{};
        tb376fcBenchPacerStart(&p, mach_absolute_time(), stepTicks, stepMs, stepUs);
        return p;
    };
    auto waitSwipePacer = [](Tb376fcBenchPacer &p) {
        uint64_t dl = 0ULL;
        if (tb376fcBenchPacerNextDeadline(&p, mach_absolute_time(), &dl) != 0) {
            clock_delay_until(dl);
        }
    };
    auto emitTap = [&](int32_t tx, int32_t ty) {
        const uint8_t tid = nextTid;
        nextTid = (nextTid >= 9U) ? 1U : static_cast<uint8_t>(nextTid + 1U);
        __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
        Tb376fcBenchPacer pacer = beginSwipePacer(TB376FC_BENCH_STEP_MS);
        emitPt(tid, tx, ty, TB376FC_NVT_EVT_ENTER, true);
        for (uint32_t h = 0U; h < 4U; ++h) {
            waitSwipePacer(pacer);
            emitPt(tid, tx, ty, TB376FC_NVT_EVT_MOVE, true);
        }
        waitSwipePacer(pacer);
        emitPt(tid, tx, ty, TB376FC_NVT_EVT_RELEASE, false);
    };
    auto emitDrag = [&](int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                        uint32_t steps, uint32_t stepMs, bool edgeSwipe) {
        const uint8_t tid = nextTid;
        nextTid = (nextTid >= 9U) ? 1U : static_cast<uint8_t>(nextTid + 1U);
        __atomic_store_n(&gTb376fcEdgeSwipeActive, edgeSwipe ? 1U : 0U, __ATOMIC_RELEASE);
        Tb376fcBenchPacer pacer = beginSwipePacer(stepMs);
        emitPt(tid, x0, y0, TB376FC_NVT_EVT_ENTER, true);
        waitSwipePacer(pacer);
        for (uint32_t s = 1U; s <= steps; ++s) {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            const int32_t xi = x0 + ((x1 - x0) * static_cast<int32_t>(s)) / static_cast<int32_t>(steps);
            const int32_t yi = y0 + ((y1 - y0) * static_cast<int32_t>(s)) / static_cast<int32_t>(steps);
            emitPt(tid, xi, yi, TB376FC_NVT_EVT_MOVE, true);
            waitSwipePacer(pacer);
        }
        emitPt(tid, x1, y1, TB376FC_NVT_EVT_RELEASE, false);
        __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
    };
    auto emitLiveOsc = [&](int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                           int32_t x2, int32_t y2, uint32_t pullSteps,
                           uint32_t oscCycles, uint32_t oscSteps, uint32_t stepMs, bool edgeSwipe) {
        const uint8_t tid = nextTid;
        nextTid = (nextTid >= 9U) ? 1U : static_cast<uint8_t>(nextTid + 1U);
        __atomic_store_n(&gTb376fcEdgeSwipeActive, edgeSwipe ? 1U : 0U, __ATOMIC_RELEASE);
        Tb376fcBenchPacer pacer = beginSwipePacer(stepMs);
        emitPt(tid, x0, y0, TB376FC_NVT_EVT_ENTER, true);
        waitSwipePacer(pacer);
        for (uint32_t s = 1U; s <= pullSteps; ++s) {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            const int32_t xi = x0 + ((x1 - x0) * static_cast<int32_t>(s)) / static_cast<int32_t>(pullSteps);
            const int32_t yi = y0 + ((y1 - y0) * static_cast<int32_t>(s)) / static_cast<int32_t>(pullSteps);
            emitPt(tid, xi, yi, TB376FC_NVT_EVT_MOVE, true);
            waitSwipePacer(pacer);
        }
        for (uint32_t c = 0U; c < oscCycles; ++c) {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            for (uint32_t s = 1U; s <= oscSteps; ++s) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const int32_t xi = x1 + ((x2 - x1) * static_cast<int32_t>(s)) / static_cast<int32_t>(oscSteps);
                const int32_t yi = y1 + ((y2 - y1) * static_cast<int32_t>(s)) / static_cast<int32_t>(oscSteps);
                emitPt(tid, xi, yi, TB376FC_NVT_EVT_MOVE, true);
                waitSwipePacer(pacer);
            }
            for (uint32_t s = 1U; s <= oscSteps; ++s) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const int32_t xi = x2 + ((x1 - x2) * static_cast<int32_t>(s)) / static_cast<int32_t>(oscSteps);
                const int32_t yi = y2 + ((y1 - y2) * static_cast<int32_t>(s)) / static_cast<int32_t>(oscSteps);
                emitPt(tid, xi, yi, TB376FC_NVT_EVT_MOVE, true);
                waitSwipePacer(pacer);
            }
        }
        emitPt(tid, x1, y1, TB376FC_NVT_EVT_RELEASE, false);
        __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
    };
    const int32_t cx = static_cast<int32_t>(vpW / 2U);
    const int32_t cy = static_cast<int32_t>(vpH / 2U);
    const int32_t botY = static_cast<int32_t>(vpH - 24U);
    const int32_t ccX = static_cast<int32_t>(vpW - 180U);
    struct TapCand { int32_t x; int32_t y; };
    // Exact 13" (3504x2190 px = 1752x1095 pt @2x) SpringBoard layout from assembly audit:
    //   Dock slot 0 = Settings (Preferences) at (1206, 2044); Page 0 Row 0 cols = {462,978,1494,2010,2526,3042} y=392;
    //   legacy QEMU/baseline fallback coords retained at tail.
    const TapCand kSettingsCands[] = {
        { 1206, 2044 }, { 2010, 392 }, { 462, 392 }, { 978, 392 },
        { 1494, 392 }, { 2526, 392 }, { 3042, 392 }, { 2227, 295 },
        { 1206, 2010 }, { 1206, 2080 }, { 2227, 225 }, { 2010, 775 },
    };
    auto nowMs = []() -> uint64_t {
        uint64_t ns = 0ULL;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        return ns / 1000000ULL;
    };
    auto curFlips = []() -> uint32_t {
        if (&native_legacy_direct[0] != nullptr) return native_legacy_direct[0];
        if (&native_legacy_transfer_calls != nullptr) return native_legacy_transfer_calls;
        return 0U;
    };
    auto curLatchUs = []() -> uint32_t {
        return (&native_legacy_direct[0] != nullptr) ? native_legacy_direct[5] : 0U;
    };
    auto sleepInterruptible = [&](uint32_t totalMs) {
        uint32_t rem = totalMs;
        while (rem > 0U && __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
            const uint32_t chunk = (rem > 100U) ? 100U : rem;
            IOSleep(chunk);
            rem -= chunk;
        }
    };

    // ========================================================================
    // Performance Benchmark Gesture Profiles (5, 6, 10..15):
    //   Strictly zero screenshots (no fbcap), zero network activity, zero audio.
    //   Emits SCENARIO_MARKER (type=16, arg0=scenarioId, arg1=1 START / 2 END / 3 PHASE)
    //   and TOUCH_REPORT (type=1) via tb376fcPerfTraceRecord().
    // ========================================================================
    if (profile >= TB376FC_BENCH_PROFILE_FULL_SUITE) {
        if (!tb376fcBenchIsSupportedProfile(profile)) {
            IOLog("[tb376fc-bench] unsupported profile=%u (valid: 5, 6, 10..15)\n",
                  static_cast<unsigned>(profile));
            return;
        }
        uint32_t dpuScaleArg = 0U;
        uint32_t dpuScanoutArg = 0U;
        (void)PE_parse_boot_argn("tb376fc-dpu-scale", &dpuScaleArg, sizeof(dpuScaleArg));
        (void)PE_parse_boot_argn("dpu-scanout", &dpuScanoutArg, sizeof(dpuScanoutArg));
        const uint32_t relocReady =
            (&tb376fc_dpu_relocate_status != nullptr && &tb376fc_dpu_relocated_pa != nullptr &&
             tb376fc_dpu_relocate_status == 0 && tb376fc_dpu_relocated_pa != 0ULL)
                ? 1U
                : 0U;
        uint32_t dispW = vpW;
        uint32_t dispH = vpH;
        tb376fcBenchResolveLogicalDisplayDims(
            dpuScaleArg,
            dpuScanoutArg,
            relocReady,
            vpW,
            vpH,
            &dispW,
            &dispH);
        uint32_t fbcapVisualArg = 0U;
        (void)PE_parse_boot_argn("tb376fc-fbcap", &fbcapVisualArg, sizeof(fbcapVisualArg));
        const bool haveBenchFbCap = (fbcapVisualArg != 0U) ? tb376fc_fbcap_init() : false;
        const bool isTvTimedFbCap =
            (haveBenchFbCap && fbcapVisualArg == 2U && profile == TB376FC_BENCH_PROFILE_TODAY_VIEW);
        const uint32_t prefsPre = __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE);
        struct BenchCtx {
            Tb376fcNovatekTouchService *self;
            uint32_t profile;
            uint32_t vpW;
            uint32_t vpH;
            bool haveFbCap;
            uint32_t fbcapMode;
            uint32_t capturedMask;
            bool inTvReturnLeft;
            uint32_t tvRlRep;
            uint32_t tvRlStep;
        };
        BenchCtx bctx{
            this,
            profile,
            vpW,
            vpH,
            haveBenchFbCap,
            isTvTimedFbCap ? 2U : (haveBenchFbCap ? 1U : 0U),
            0U,
            false,
            0U,
            0U
        };
        // Ensure panel is awake and Lock Screen is dismissed before running full suite (outside scenario markers).
        if (!isDisplayPanelPowered()) {
            IOLog("[tb376fc-bench] pre_wake_panel profile=%u\n", static_cast<unsigned>(profile));
            (void)tb376fc_spmi_keys_inject_power(120U);
            sleepInterruptible(1800U);
        }
        if (profile == TB376FC_BENCH_PROFILE_FULL_SUITE ||
            profile == TB376FC_BENCH_PROFILE_PURE_SUITE ||
            isTvTimedFbCap) {
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 28U, 8U, true);
            sleepInterruptible(1600U);
        }
        if (pollActiveLock_) IOLockLock(pollActiveLock_);
        tb376fcTouchFilterFilterReset(&holdFilter_);
        __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
        if (pollActiveLock_) IOLockUnlock(pollActiveLock_);

        Tb376fcBenchOps bops{};
        bops.ctx = &bctx;
        bops.vpW = vpW;
        bops.vpH = vpH;
        bops.dispW = dispW;
        bops.dispH = dispH;
        bops.emitFrame = [](void *rawCtx, const Tb376fcBenchContact *contacts,
                            uint8_t count, uint8_t edgeSwipe) {
            BenchCtx *c = static_cast<BenchCtx *>(rawCtx);
            if (!c || !c->self || !contacts || count == 0U) {
                return;
            }
            Tb376fcTouchMappedFrame frame{};
            const uint8_t n = (count <= TB376FC_TOUCH_MAX_FINGERS)
                                  ? count
                                  : static_cast<uint8_t>(TB376FC_TOUCH_MAX_FINGERS);
            frame.contactCount = n;
            uint8_t active = 0U;
            for (uint8_t i = 0U; i < n; ++i) {
                frame.contacts[i].slot = contacts[i].slot;
                frame.contacts[i].trackingId = contacts[i].trackingId;
                frame.contacts[i].status = contacts[i].status;
                frame.contacts[i].tipDown = contacts[i].tipDown ? 1U : 0U;
                frame.contacts[i].inSafeViewport = 1U;
                frame.contacts[i].x = contacts[i].x;
                frame.contacts[i].y = contacts[i].y;
                frame.contacts[i].area = 14U;
                frame.contacts[i].pressure = contacts[i].tipDown ? 1U : 0U;
                if (contacts[i].tipDown != 0U) {
                    active++;
                }
            }
            frame.activeCount = active;
            if (c->self->pollActiveLock_) IOLockLock(c->self->pollActiveLock_);
            const uint32_t effEdge = (n == 1U && edgeSwipe != 0U) ? 1U : 0U;
            __atomic_store_n(&gTb376fcEdgeSwipeActive, effEdge, __ATOMIC_RELEASE);
            (void)c->self->emitHidReportEx(frame, 0U);
            if (active == 0U) {
                __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
            }
            if (c->self->pollActiveLock_) IOLockUnlock(c->self->pollActiveLock_);
            // Strictly verify-only staggered Today View return_left FBCAP (tb376fc-fbcap=2, profile=12):
            // 1 synchronous capture per unperturbed rep after releasing pollActiveLock_.
            if (c->fbcapMode == 2U && c->inTvReturnLeft) {
                const uint32_t curStep = c->tvRlStep++;
                uint32_t capTag = 0U;
                uint32_t bit = 0U;
                if (c->tvRlRep == 1U && curStep == 5U) {
                    capTag = 71U; bit = (1U << 1U);  // dx~329 px (+42 ms)
                } else if (c->tvRlRep == 2U && curStep == 10U) {
                    capTag = 72U; bit = (1U << 2U);  // dx~659 px (+84 ms)
                } else if (c->tvRlRep == 3U && curStep == 14U) {
                    capTag = 73U; bit = (1U << 3U);  // dx~923 px (+117 ms)
                } else if (c->tvRlRep == 4U && curStep == 21U) {
                    capTag = 74U; bit = (1U << 4U);  // dx~1385 px (+176 ms)
                }
                if (capTag != 0U && (c->capturedMask & bit) == 0U) {
                    c->capturedMask |= bit;
                    IOLog("[tb376fc-bench] tv_fbcap rep=%u step=%u x=%u tag=%u\n",
                          static_cast<unsigned>(c->tvRlRep), static_cast<unsigned>(curStep),
                          static_cast<unsigned>(contacts[0].x), static_cast<unsigned>(capTag));
                    (void)tb376fc_fbcap_capture_now(capTag);
                }
            }
        };
        bops.sleepMs = [](void *rawCtx, uint32_t ms) {
            BenchCtx *c = static_cast<BenchCtx *>(rawCtx);
            uint32_t rem = ms;
            while (rem > 0U && c && c->self &&
                   __atomic_load_n(&c->self->stopping_, __ATOMIC_ACQUIRE) == 0U) {
                const uint32_t chunk = (rem > 100U) ? 100U : rem;
                IOSleep(chunk);
                rem -= chunk;
            }
        };
        bops.shouldStop = [](void *rawCtx) -> int {
            BenchCtx *c = static_cast<BenchCtx *>(rawCtx);
            if (!c || !c->self) {
                return 1;
            }
            return (__atomic_load_n(&c->self->stopping_, __ATOMIC_ACQUIRE) != 0U) ? 1 : 0;
        };
        bops.emitMarker = [](void *rawCtx, uint32_t scenarioId, uint32_t action, uint64_t aux) {
            BenchCtx *c = static_cast<BenchCtx *>(rawCtx);
            if (tb376fcPerfTraceEnabled() != 0U) {
                tb376fcPerfTraceRecord(
                    TB376FC_BENCH_PERF_EVT_SCENARIO_MARKER,
                    0U,
                    0U,
                    scenarioId,
                    action,
                    aux);
            }
            if (action == TB376FC_BENCH_MARKER_START || action == TB376FC_BENCH_MARKER_END) {
                IOLog("[tb376fc-bench] scenario=%u(%s) action=%s profile=%u rpt=%u\n",
                      static_cast<unsigned>(scenarioId),
                      tb376fcBenchScenarioName(scenarioId),
                      (action == TB376FC_BENCH_MARKER_START) ? "START" : "END",
                      c ? static_cast<unsigned>(c->profile) : 0U,
                      static_cast<unsigned>(tb376fc_touch_hid_reports_sent));
            }
            // Strictly opt-in untimed visual verification (tb376fc-fbcap=1|2 only; 0 overhead on timed runs).
            if (c && c->haveFbCap && c->fbcapMode == 1U) {
                uint32_t capTag = 0U;
                uint32_t bit = 0U;
                if (scenarioId == TB376FC_BENCH_SCENARIO_HOME_SWIPE && action == TB376FC_BENCH_MARKER_START) {
                    capTag = 61U; bit = (1U << 0U);
                } else if (scenarioId == TB376FC_BENCH_SCENARIO_CONTROL_CENTER && action == TB376FC_BENCH_MARKER_PHASE &&
                           ((aux >> 8U) & 0xFFU) == TB376FC_BENCH_SUBSTEP_CC_LIVE_SCRUB) {
                    capTag = 62U; bit = (1U << 1U);
                } else if (scenarioId == TB376FC_BENCH_SCENARIO_TODAY_VIEW && action == TB376FC_BENCH_MARKER_PHASE &&
                           ((aux >> 8U) & 0xFFU) == TB376FC_BENCH_SUBSTEP_TODAY_SCRUB) {
                    capTag = 63U; bit = (1U << 2U);
                } else if (scenarioId == TB376FC_BENCH_SCENARIO_MULTITASK_SWITCH && action == TB376FC_BENCH_MARKER_PHASE &&
                           ((aux >> 8U) & 0xFFU) == TB376FC_BENCH_SUBSTEP_MT_SCRUB) {
                    capTag = 64U; bit = (1U << 3U);
                } else if (scenarioId == TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL && action == TB376FC_BENCH_MARKER_START) {
                    capTag = 65U; bit = (1U << 4U);
                } else if (scenarioId == TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL && action == TB376FC_BENCH_MARKER_END) {
                    capTag = 66U; bit = (1U << 5U);
                }
                if (capTag != 0U && (c->capturedMask & bit) == 0U) {
                    c->capturedMask |= bit;
                    (void)tb376fc_fbcap_capture_now(capTag);
                }
            } else if (c && c->haveFbCap && c->fbcapMode == 2U &&
                       scenarioId == TB376FC_BENCH_SCENARIO_TODAY_VIEW) {
                if (action == TB376FC_BENCH_MARKER_PHASE) {
                    const uint8_t ph = tb376fcBenchPhaseFromAux(aux);
                    const uint8_t sub = tb376fcBenchSubstepFromAux(aux);
                    if (sub == TB376FC_BENCH_SUBSTEP_TODAY_FLICK_DOWN && ph == TB376FC_BENCH_PHASE_INERTIA) {
                        if (c->tvRlRep == 0U && (c->capturedMask & (1U << 0U)) == 0U) {
                            c->capturedMask |= (1U << 0U);
                            uint32_t rem = 120U;
                            while (rem > 0U && c->self &&
                                   __atomic_load_n(&c->self->stopping_, __ATOMIC_ACQUIRE) == 0U) {
                                const uint32_t chunk = (rem > 50U) ? 50U : rem;
                                IOSleep(chunk);
                                rem -= chunk;
                            }
                            if (c->self && __atomic_load_n(&c->self->stopping_, __ATOMIC_ACQUIRE) == 0U) {
                                IOLog("[tb376fc-bench] tv_fbcap rep=%u phase=FLICK_DOWN_SETTLED tag=70\n",
                                      static_cast<unsigned>(c->tvRlRep));
                                (void)tb376fc_fbcap_capture_now(70U);  // start (Today View settled before RL_DOWN)
                            }
                        }
                    } else if (sub == TB376FC_BENCH_SUBSTEP_TODAY_RETURN_LEFT && ph == TB376FC_BENCH_PHASE_DOWN) {
                        c->inTvReturnLeft = true;
                        c->tvRlStep = 0U;
                    } else if (sub == TB376FC_BENCH_SUBSTEP_TODAY_RETURN_LEFT &&
                               ph == TB376FC_BENCH_PHASE_TRANSITION) {
                        c->inTvReturnLeft = false;
                        if (c->tvRlRep == 5U && (c->capturedMask & (1U << 5U)) == 0U) {
                            c->capturedMask |= (1U << 5U);
                            IOLog("[tb376fc-bench] tv_fbcap rep=%u phase=RELEASE tag=75\n",
                                  static_cast<unsigned>(c->tvRlRep));
                            (void)tb376fc_fbcap_capture_now(75U);  // release (+293 ms)
                        } else if (c->tvRlRep == 6U && (c->capturedMask & (1U << 6U)) == 0U) {
                            c->capturedMask |= (1U << 6U);
                            uint32_t rem = 170U;
                            while (rem > 0U && c->self &&
                                   __atomic_load_n(&c->self->stopping_, __ATOMIC_ACQUIRE) == 0U) {
                                const uint32_t chunk = (rem > 50U) ? 50U : rem;
                                IOSleep(chunk);
                                rem -= chunk;
                            }
                            if (c->self && __atomic_load_n(&c->self->stopping_, __ATOMIC_ACQUIRE) == 0U) {
                                IOLog("[tb376fc-bench] tv_fbcap rep=%u phase=POSTGAP_463MS tag=77\n",
                                      static_cast<unsigned>(c->tvRlRep));
                                (void)tb376fc_fbcap_capture_now(77U);  // postgap (+463 ms)
                            }
                        }
                        c->tvRlRep += 1U;
                    }
                } else if (action == TB376FC_BENCH_MARKER_END) {
                    c->inTvReturnLeft = false;
                    if (c->tvRlRep == 8U && (c->capturedMask & (1U << 7U)) == 0U) {
                        c->capturedMask |= (1U << 7U);
                        IOLog("[tb376fc-bench] tv_fbcap rep=%u phase=END_620MS tag=76\n",
                              static_cast<unsigned>(c->tvRlRep));
                        (void)tb376fc_fbcap_capture_now(76U);  // end (+620 ms settled)
                    }
                }
            }
        };
        bops.nowTicks = [](void *) -> uint64_t {
            return mach_absolute_time();
        };
        bops.usToTicks = [](void *, uint32_t us) -> uint64_t {
            uint64_t ticks = 0ULL;
            nanoseconds_to_absolutetime(static_cast<uint64_t>(us) * 1000ULL, &ticks);
            return ticks;
        };
        bops.delayUntil = [](void *, uint64_t deadlineTicks) {
            clock_delay_until(deadlineTicks);
        };

        Tb376fcBenchRunStats bstats{};
        const uint64_t tStartMs = nowMs();
        const uint32_t flStart = curFlips();
        if (isTvTimedFbCap && __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
            // Warmup HOME_SWIPE pass (fbcapMode=0 -> 0 captures) matches profile=5 so SpringBoard
            // widgets and Home Page 0 are 100% hydrated before Today View return_left sampling.
            Tb376fcBenchRunStats warmStats{};
            bctx.fbcapMode = 0U;
            (void)tb376fcBenchRunProfile(&bops, TB376FC_BENCH_PROFILE_HOME_SWIPE, &warmStats);
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
                sleepInterruptible(600U);
            }
            bctx.fbcapMode = 2U;
            bctx.inTvReturnLeft = false;
            bctx.tvRlRep = 0U;
            bctx.tvRlStep = 0U;
        }
        const uint32_t benchPasses = isTvTimedFbCap ? 4U : 1U;
        for (uint32_t passIdx = 0U;
             passIdx < benchPasses && __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U;
             ++passIdx) {
            (void)tb376fcBenchRunProfile(&bops, profile, &bstats);
            if (passIdx + 1U < benchPasses &&
                __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
                sleepInterruptible(300U);
            }
        }
        if (haveBenchFbCap) {
            const uint32_t fbBytes = tb376fc_fbcap_finalize();
            IOLog("[tb376fc-bench] fbcap_visual_finalized mask=0x%x bytes=%u\n",
                  static_cast<unsigned>(bctx.capturedMask), static_cast<unsigned>(fbBytes));
        }
        const uint64_t dtMs = (nowMs() > tStartMs) ? (nowMs() - tStartMs) : 1ULL;
        const uint32_t dFlips = curFlips() - flStart;
        const uint32_t prefsPost = __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE);

        if (pollActiveLock_) IOLockLock(pollActiveLock_);
        __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
        tb376fcTouchFilterFilterReset(&holdFilter_);
        if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
        IOLog("[tb376fc-bench] DONE profile=%u disp=%ux%u vp=%ux%u dock0=(%d,%d) scenarios=%u frames=%u mt=%u markers=%u phases=%u paced=%u resync=%u late=%u dt_ms=%u flips=%u digest=0x%016llx sdigest=0x%016llx prefs=%u->%u aborted=%u\n",
              static_cast<unsigned>(profile),
              static_cast<unsigned>(dispW),
              static_cast<unsigned>(dispH),
              static_cast<unsigned>(vpW),
              static_cast<unsigned>(vpH),
              static_cast<int>(bstats.dockSettingsX),
              static_cast<int>(bstats.dockSettingsY),
              static_cast<unsigned>(bstats.scenariosRun),
              static_cast<unsigned>(bstats.framesEmitted),
              static_cast<unsigned>(bstats.multiTouchFrames),
              static_cast<unsigned>(bstats.markersEmitted),
              static_cast<unsigned>(bstats.phaseMarkersEmitted),
              static_cast<unsigned>(bstats.pacedSteps),
              static_cast<unsigned>(bstats.pacerResyncs),
              static_cast<unsigned>(bstats.pacerLateSteps),
              static_cast<unsigned>(dtMs),
              static_cast<unsigned>(dFlips),
              static_cast<unsigned long long>(bstats.coordDigest),
              static_cast<unsigned long long>(bstats.scenarioCoordDigest),
              static_cast<unsigned>(prefsPre),
              static_cast<unsigned>(prefsPost),
              static_cast<unsigned>(bstats.aborted));
        IOLog("[tb376fc-autoloop] swipe DONE profile=%u rpt=%u\n",
              static_cast<unsigned>(profile), static_cast<unsigned>(tb376fc_touch_hid_reports_sent));
        return;
    }

    // ========================================================================
    // Profile 3 (Automated Hardened Verification Suite — ZERO AUDIO TESTS!):
    //   Runs BEFORE Phase 0 unlock so Tag 0 captures Lock Screen wallpaper!
    //     Tag 15: pre_xnu_clean       (automatic Display pre-clean probe if preclean=1)
    //     Tag  0: lock_screen         (pre-unlock Lock Screen wallpaper)
    //     Tag  1: home_static         (4x6 grid + Home wallpaper gutters + Multitask ref)
    //     Tag 19: music_l1_180ms      (Music.app Cold Launch #1 mid-animation +180ms)
    //     Tag 20: music_l1_380ms      (Music.app Cold Launch #1 late-animation +380ms)
    //     Tag 21: music_l1_settled    (Music.app Cold Launch #1 settled +2.5s)
    //     Tag 22: music_l2_180ms      (Music.app Reopen Launch #2 mid-animation +180ms)
    //     Tag 23: music_l2_380ms      (Music.app Reopen Launch #2 late-animation +380ms)
    //     Tag  2: prefs_static_6s     (Settings settled 6.5s -> >=9/10 sidebar icon audit)
    //     Tag  3: prefs_about_scroll  (Settings -> General -> About tap+scroll: 0 freeze + 0 lines)
    //     Tag  4: prefs_wallpaper     (Settings -> Wallpaper right pane update)
    //     Tag  5: prefs_wallpaper_tap (Settings -> Add New Wallpaper gallery)
    //     Tag  6: webkit_google_1     (Live Google Search mid-scroll, independent tab)
    //     Tag  7: webkit_google_2     (Live Google Search second brisk scroll)
    //     Tag  8: webkit_yt_feed      (Live YouTube Home Feed scrolled, independent tab)
    //     Tag  9: webkit_yt_player    (Live YouTube Watch Page 16:9 Player + HUD buttons)
    //     Tag 10: webkit_music163     (Live music.163.com scrolled — exact 169-dash repro!)
    //     Tag 11..13: multitask_t1..3 (3 consecutive realistic bottom drag-and-holds from Safari)
    //     Tag 14,16:  multitask_t4..5 (2 consecutive realistic bottom drag-and-holds from Settings)
    //     Tag 17: cc_bright_rotlock   (Control Center Brightness slider + initial Rotation Lock)
    //     Tag 18: cc_rotlock_toggled  (Control Center right after tapping Rotation Lock)
    //   ZERO taps on Sounds/Ringtone, ZERO Volume slider drags!
    //   Power Sleep/Wake strictly interlocked on tb376fc-audio-hw-mute=1!
    // ========================================================================
    if (profile == 4U) {
        // ====================================================================
        // Profile 4 (Multi-Mode Stage Gate Automation Suite — ZERO AUDIO!):
        //   Selected via `tb376fc-periph-gate=<mode>` (default 1):
        //     mode=1: Gate 0A (Clock 4-State Sync + Flash Detector, Tags 0, 30..36)
        //             + Gate 0B (5x Customize Churn GPU Stress, Tag 37)
        //     mode=2: Gate 1A (Wi-Fi Connect, Tags 40..42)
        //             + Gate 1B (BT Active Pair + Transfer 25s window, Tags 43..44)
        //             + Gate 1C (Live Swap telemetry window)
        //     mode=3: Gates 2 & 3 (Shader Cache Cold/Warm, EPSS/UBWC Tag 45,
        //             Guarded S2Idle Tag 46, IMU/Mic-TX/USB-C CC Tag 47)
        // ====================================================================
        const bool haveFbCap = tb376fc_fbcap_init();
        uint32_t periphGate = 1U;
        (void)PE_parse_boot_argn("tb376fc-periph-gate", &periphGate, sizeof(periphGate));
        IOLog("[tb376fc-autoloop] swipe phase=1_auto_p4_start gate=%u fbcap=%u\n",
              static_cast<unsigned>(periphGate), haveFbCap ? 1U : 0U);
        sleepInterruptible(1800U);

        auto emitLongPress = [&](int32_t lx, int32_t ly, uint32_t holdMs) {
            const uint8_t tid = nextTid;
            nextTid = (nextTid >= 9U) ? 1U : static_cast<uint8_t>(nextTid + 1U);
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
            emitPt(tid, lx, ly, TB376FC_NVT_EVT_ENTER, true);
            const uint32_t ticks = holdMs / 25U;
            for (uint32_t t = 0U; t < ticks; ++t) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const int32_t jit = (t & 1U) ? 1 : 0;
                emitPt(tid, lx + jit, ly, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(25U);
            }
            emitPt(tid, lx, ly, TB376FC_NVT_EVT_RELEASE, false);
        };

        auto emitSlowDrag = [&](int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint32_t steps, uint32_t stepMs) {
            const uint8_t tid = nextTid;
            nextTid = (nextTid >= 9U) ? 1U : static_cast<uint8_t>(nextTid + 1U);
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
            emitPt(tid, x0, y0, TB376FC_NVT_EVT_ENTER, true);
            IOSleep(80U);
            for (uint32_t s = 1U; s <= steps; ++s) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const int32_t xi = x0 + ((x1 - x0) * static_cast<int32_t>(s)) / static_cast<int32_t>(steps);
                const int32_t yi = y0 + ((y1 - y0) * static_cast<int32_t>(s)) / static_cast<int32_t>(steps);
                emitPt(tid, xi, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(stepMs);
            }
            IOSleep(140U);
            emitPt(tid, x1, y1, TB376FC_NVT_EVT_RELEASE, false);
        };

        auto sendKbdKeyP11 = [&](uint8_t mod, uint8_t hidCode) {
            if (&tb376fc_bt_hid_inject_kbd == nullptr) return;
            const uint8_t modOnly[9] = { 0x01U, mod, 0x00U, 0U, 0U, 0U, 0U, 0U, 0U };
            const uint8_t down[9]    = { 0x01U, mod, 0x00U, hidCode, 0U, 0U, 0U, 0U, 0U };
            const uint8_t up[9]      = { 0x01U, 0x00U, 0x00U, 0U, 0U, 0U, 0U, 0U, 0U };
            if (mod != 0U) {
                tb376fc_bt_hid_inject_kbd(modOnly);
                IOSleep(35U);
            }
            tb376fc_bt_hid_inject_kbd(down);
            IOSleep(50U);
            if (mod != 0U) {
                tb376fc_bt_hid_inject_kbd(modOnly);
                IOSleep(35U);
            }
            tb376fc_bt_hid_inject_kbd(up);
            IOSleep(70U);
        };

        auto typeAsciiP11 = [&](const char *s) {
            char prev = '\0';
            for (const char *p = s; *p != '\0'; ++p) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const char c = *p;
                if (c == prev) IOSleep(65U);
                prev = c;
                uint8_t mod = 0x00U;
                uint8_t kc = 0x00U;
                if (c >= 'a' && c <= 'z') kc = static_cast<uint8_t>(0x04U + static_cast<uint8_t>(c - 'a'));
                else if (c >= 'A' && c <= 'Z') { mod = 0x02U; kc = static_cast<uint8_t>(0x04U + static_cast<uint8_t>(c - 'A')); }
                else if (c >= '1' && c <= '9') kc = static_cast<uint8_t>(0x1eU + static_cast<uint8_t>(c - '1'));
                else if (c == '0') kc = 0x27U;
                else if (c == '\n') kc = 0x28U;
                else if (c == ' ') kc = 0x2cU;
                else if (c == '-') kc = 0x2dU;
                else if (c == '.') kc = 0x37U;
                else if (c == '/') kc = 0x38U;
                else if (c == ':') { mod = 0x02U; kc = 0x33U; }
                if (kc != 0x00U) {
                    if (c == '\n') IOSleep(220U);
                    sendKbdKeyP11(mod, kc);
                }
            }
        };

        auto ensureAwake = [&]() {
            if (!isDisplayPanelPowered()) {
                IOLog("[tb376fc-touch-bench] auto_wake_panel\n");
                (void)tb376fc_spmi_keys_inject_power(120U);
                sleepInterruptible(1800U);
            }
        };

        if (periphGate == 1U) {
            // ----------------------------------------------------------------
            // Gate 0A: Lock Screen Clock 4-State Sync + Flash/Jump Detector
            // ----------------------------------------------------------------
            IOLog("[tb376fc-autoloop] swipe phase=auto_clock_4state\n");
            // Wait 4.5s for USB AC "XX% Charged" green battery overlay to fade before capturing Lock Screen!
            sleepInterruptible(4500U);
            ensureAwake();
            // Tag 0: Initial Lock Screen
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(0U);
            sleepInterruptible(200U);

            // Long-press Lock Screen center -> Collections switcher (takes ~3.5-4.0s to zoom out!) -> Tag 30
            emitLongPress(cx, static_cast<int32_t>(vpH / 2U), 1500U);
            sleepInterruptible(4500U);
            ensureAwake();
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(30U);
            sleepInterruptible(200U);

            // Tap Customize pill below active card (exact Boot #5 bbox [1557,1984..1947,2084] center=(1752,2034)!)
            // Exact Boot #6 Customize editor coords: Done=(3403,59), Cancel=(99,59), ResizeHandle=(2543,1104), NO 2-card chooser (pickLock=0)!
            uint32_t custY = 2034U;
            uint32_t doneX = 3403U;
            uint32_t doneY = 59U;
            uint32_t hdlX = 2543U;
            uint32_t hdlY0 = 1104U;
            uint32_t hdlY1 = 620U;
            uint32_t pickLock = 0U;
            (void)PE_parse_boot_argn("tb376fc-bench-cust-y", &custY, sizeof(custY));
            (void)PE_parse_boot_argn("tb376fc-bench-done-x", &doneX, sizeof(doneX));
            (void)PE_parse_boot_argn("tb376fc-bench-done-y", &doneY, sizeof(doneY));
            (void)PE_parse_boot_argn("tb376fc-bench-hdl-x", &hdlX, sizeof(hdlX));
            (void)PE_parse_boot_argn("tb376fc-bench-hdl-y0", &hdlY0, sizeof(hdlY0));
            (void)PE_parse_boot_argn("tb376fc-bench-hdl-y1", &hdlY1, sizeof(hdlY1));
            (void)PE_parse_boot_argn("tb376fc-bench-pick-lock", &pickLock, sizeof(pickLock));

            emitTap(cx, static_cast<int32_t>(custY));
            sleepInterruptible(3800U);
            ensureAwake();
            if (pickLock != 0U) {
                emitTap(1150, static_cast<int32_t>(vpH / 2U));
                sleepInterruptible(2600U);
                ensureAwake();
            }
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(31U);
            sleepInterruptible(200U);

            // Reveal Customize reticle by tapping empty wallpaper below clock, then drag resize handle -> Tag 32
            IOLog("[tb376fc-touch-bench] auto_clk_drag x=%u y=%u->%u\n",
                  static_cast<unsigned>(hdlX), static_cast<unsigned>(hdlY0), static_cast<unsigned>(hdlY1));
            emitTap(cx, 1500);
            sleepInterruptible(900U);
            emitSlowDrag(static_cast<int32_t>(hdlX), static_cast<int32_t>(hdlY0),
                         static_cast<int32_t>(hdlX), static_cast<int32_t>(hdlY1), 36U, 14U);
            sleepInterruptible(1800U);
            ensureAwake();
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(32U);
            sleepInterruptible(200U);

            // Tap Done -> Collections post-drag -> Tag 33
            emitTap(static_cast<int32_t>(doneX), static_cast<int32_t>(doneY));
            sleepInterruptible(3000U);
            ensureAwake();
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(33U);
            sleepInterruptible(200U);

            // Tap active Lock Screen card -> Live Lock Screen post-drag -> Tag 34
            emitTap(cx, static_cast<int32_t>(vpH / 2U));
            sleepInterruptible(2600U);
            ensureAwake();
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(34U);
            sleepInterruptible(200U);

            // Re-enter Collections -> Tap Customize -> Tag 35 (early +300ms flash check!) + Tag 36 (settled +2.6s)
            emitLongPress(cx, static_cast<int32_t>(vpH / 2U), 1500U);
            sleepInterruptible(4200U);
            ensureAwake();
            emitTap(cx, static_cast<int32_t>(custY));
            if (pickLock != 0U) {
                sleepInterruptible(2200U);
                emitTap(1150, static_cast<int32_t>(vpH / 2U));
            }
            sleepInterruptible(1300U);
            ensureAwake();
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(35U);
            sleepInterruptible(2600U);
            ensureAwake();
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(36U);
            sleepInterruptible(200U);

            // ----------------------------------------------------------------
            // Gate 0B: Customize Churn GPU Stress (5 consecutive enter/exit)
            // ----------------------------------------------------------------
            IOLog("[tb376fc-autoloop] swipe phase=auto_cust_churn\n");
            for (uint32_t c = 1U; c <= 5U; ++c) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                ensureAwake();
                emitTap(static_cast<int32_t>(doneX), static_cast<int32_t>(doneY));
                sleepInterruptible(2200U);
                ensureAwake();
                emitTap(cx, static_cast<int32_t>(custY));
                if (pickLock != 0U) {
                    sleepInterruptible(1800U);
                    emitTap(1150, static_cast<int32_t>(vpH / 2U));
                }
                sleepInterruptible(2400U);
                IOLog("[tb376fc-touch-bench] auto_cust_churn cycle=%u/5\n", static_cast<unsigned>(c));
            }
            // Exit Customize -> return to Live Lock Screen -> Tag 37
            ensureAwake();
            emitTap(static_cast<int32_t>(doneX), static_cast<int32_t>(doneY));
            sleepInterruptible(2200U);
            emitTap(cx, static_cast<int32_t>(vpH / 2U));
            sleepInterruptible(1800U);
            ensureAwake();
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(37U);
            sleepInterruptible(200U);
        } else if (periphGate == 2U) {
            // ----------------------------------------------------------------
            // Gate 1A (Wi-Fi Connect) + Gate 1B (BT Pair/Xfer) + Gate 1C (Swap)
            // ----------------------------------------------------------------
            IOLog("[tb376fc-autoloop] swipe phase=auto_wifi_bt_swap\n");
            ensureAwake();
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(0U);
            sleepInterruptible(150U);

            // Unlock Lock Screen
            ensureAwake();
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 40U, 8U, true);
            sleepInterruptible(1800U);
            ensureAwake();
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 36U, 8U, true);
            sleepInterruptible(2200U);
            ensureAwake();

            // Open Settings (Dock[0]) -> optional Wi-Fi + Bluetooth Gate 1A/1B
            uint32_t btOnly = 0U;
            uint32_t btWaitMs = 75000U;
            (void)PE_parse_boot_argn("tb376fc-bench-bt-only", &btOnly, sizeof(btOnly));
            (void)PE_parse_boot_argn("tb376fc-bench-bt-wait-ms", &btWaitMs, sizeof(btWaitMs));
            emitTap(1225, 2044);
            sleepInterruptible(7000U);
            if (btOnly == 0U) {
                emitTap(260, 657);  // Sidebar Wi-Fi row
                IOLog("[tb376fc-touch-bench] auto_wifi_connect target=ap\n");
                sleepInterruptible(6500U);
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(40U);
                sleepInterruptible(200U);

                // Optional tap on scanned SSID row + password entry if tb376fc-bench-wifi-tap-y set
                uint32_t wifiTapY = 0U;
                (void)PE_parse_boot_argn("tb376fc-bench-wifi-tap-y", &wifiTapY, sizeof(wifiTapY));
                if (wifiTapY >= 600U && wifiTapY <= 1800U) {
                    emitTap(1800, static_cast<int32_t>(wifiTapY));
                    sleepInterruptible(2400U);
                    char uiPsk[64];
                    for (uint32_t pi = 0U; pi < 64U; ++pi) uiPsk[pi] = '\0';
                    if (PE_parse_boot_argn("tb376fc-bench-ui-psk", uiPsk, sizeof(uiPsk) - 2U) && uiPsk[0] != '\0') {
                        typeAsciiP11(uiPsk);
                        typeAsciiP11("\n");
                    }
                }
                sleepInterruptible(12000U);  // Wait for WPA2 4-way + DHCP IPv4 on en1
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(41U);
                sleepInterruptible(200U);

                // Open Safari to exercise live HTTPS over en1
                emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
                sleepInterruptible(1200U);
                emitTap(1400, 2044);
                sleepInterruptible(10000U);
                if (&tb376fc_bt_hid_inject_kbd != nullptr) {
                    sendKbdKeyP11(0x08U, 0x17U);
                    sleepInterruptible(1600U);
                    sendKbdKeyP11(0x08U, 0x0fU);
                    sleepInterruptible(700U);
                    sendKbdKeyP11(0x00U, 0x2aU);
                    sleepInterruptible(450U);
                    typeAsciiP11("example.com\n");
                    sleepInterruptible(7000U);
                }
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(42U);
                sleepInterruptible(200U);

                // Return to Settings before Bluetooth
                emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
                sleepInterruptible(1200U);
                emitTap(1225, 2044);
                sleepInterruptible(3000U);
            }
            emitTap(260, 761);  // Sidebar Bluetooth row (below Wi-Fi)
            IOLog("[tb376fc-touch-bench] auto_bt_pair_xfer window=%ums\n", static_cast<unsigned>(btWaitMs));
            sleepInterruptible(6000U);
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(43U);
            if (btWaitMs >= 30000U) {
                uint32_t pairTapMs = 12000U;
                (void)PE_parse_boot_argn("tb376fc-bench-bt-pair-ms", &pairTapMs, sizeof(pairTapMs));
                if (pairTapMs > btWaitMs - 15000U) pairTapMs = btWaitMs - 15000U;
                sleepInterruptible(pairTapMs);
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(48U);  // Live Bluetooth Pairing Request alert
                sleepInterruptible(150U);
                IOLog("[tb376fc-touch-bench] auto_bt_tap_pair xy=1904,1215\n");
                emitTap(1904, 1215);  // Right-side "Pair" button of centered iPadOS UIAlertController
                sleepInterruptible(btWaitMs - pairTapMs);
            } else {
                sleepInterruptible(btWaitMs);
            }
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(44U);
            sleepInterruptible(200U);
        } else if (periphGate == 5U) {
            // ----------------------------------------------------------------
            // Gate 5 (Real-UI Hotfix Suite — VoiceMemos + Settings 10s +
            // Wi-Fi UI Toggle/Scan/Connect + BT iPad-Initiated Tap-to-Pair)
            // ----------------------------------------------------------------
            uint32_t vmEn = 1U;
            uint32_t wifiUi = 1U;
            uint32_t btUi = 1U;
            uint32_t wifiToggle = 0U;
            uint32_t wifiTapY = 0U;
            uint32_t vmContX = 0U;
            uint32_t vmContY = 0U;
            uint32_t vmRecX = 0U;
            uint32_t vmRecY = 0U;
            uint32_t btTapY = 0U;
            uint32_t btForget = 0U;
            uint32_t btForgetY = 0U;
            uint32_t btConfirmX = 1752U;
            uint32_t btConfirmY = 0U;
            uint32_t btPairX = 1904U;
            uint32_t btPairY = 1215U;
            uint32_t btPairMs = 9000U;
            uint32_t btWaitMs = 15000U;
            uint32_t btRowY = 845U;
            uint32_t safariEn = 0U;
            uint32_t respringEn = 0U;
            (void)PE_parse_boot_argn("tb376fc-bench-vm", &vmEn, sizeof(vmEn));
            (void)PE_parse_boot_argn("tb376fc-bench-wifi-ui", &wifiUi, sizeof(wifiUi));
            (void)PE_parse_boot_argn("tb376fc-bench-bt-ui", &btUi, sizeof(btUi));
            (void)PE_parse_boot_argn("tb376fc-bench-wifi-toggle", &wifiToggle, sizeof(wifiToggle));
            (void)PE_parse_boot_argn("tb376fc-bench-wifi-tap-y", &wifiTapY, sizeof(wifiTapY));
            (void)PE_parse_boot_argn("tb376fc-bench-vm-cont-x", &vmContX, sizeof(vmContX));
            (void)PE_parse_boot_argn("tb376fc-bench-vm-cont-y", &vmContY, sizeof(vmContY));
            (void)PE_parse_boot_argn("tb376fc-bench-vm-rec-x", &vmRecX, sizeof(vmRecX));
            (void)PE_parse_boot_argn("tb376fc-bench-vm-rec-y", &vmRecY, sizeof(vmRecY));
            (void)PE_parse_boot_argn("tb376fc-bench-bt-tap-y", &btTapY, sizeof(btTapY));
            (void)PE_parse_boot_argn("tb376fc-bench-bt-forget", &btForget, sizeof(btForget));
            (void)PE_parse_boot_argn("tb376fc-bench-bt-forget-y", &btForgetY, sizeof(btForgetY));
            (void)PE_parse_boot_argn("tb376fc-bench-bt-confirm-x", &btConfirmX, sizeof(btConfirmX));
            (void)PE_parse_boot_argn("tb376fc-bench-bt-confirm-y", &btConfirmY, sizeof(btConfirmY));
            (void)PE_parse_boot_argn("tb376fc-bench-bt-pair-x", &btPairX, sizeof(btPairX));
            (void)PE_parse_boot_argn("tb376fc-bench-bt-pair-y", &btPairY, sizeof(btPairY));
            (void)PE_parse_boot_argn("tb376fc-bench-bt-pair-ms", &btPairMs, sizeof(btPairMs));
            (void)PE_parse_boot_argn("tb376fc-bench-bt-wait-ms", &btWaitMs, sizeof(btWaitMs));
            (void)PE_parse_boot_argn("tb376fc-bench-bt-row-y", &btRowY, sizeof(btRowY));
            (void)PE_parse_boot_argn("tb376fc-bench-safari", &safariEn, sizeof(safariEn));
            (void)PE_parse_boot_argn("tb376fc-bench-respring", &respringEn, sizeof(respringEn));

            IOLog("[tb376fc-autoloop] swipe phase=auto_real_ui vm=%u wifi=%u bt=%u\n",
                  static_cast<unsigned>(vmEn), static_cast<unsigned>(wifiUi), static_cast<unsigned>(btUi));
            ensureAwake();
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 40U, 8U, true);
            sleepInterruptible(1800U);
            ensureAwake();
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 36U, 8U, true);
            sleepInterruptible(2400U);
            ensureAwake();
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(1U);
            sleepInterruptible(200U);

            if (vmEn != 0U) {
                IOLog("[tb376fc-touch-bench] auto_vm_tap xy=2571,751\n");
                emitTap(2571, 751);
                sleepInterruptible(12500U);  // 10.0s wall-clock @ 24MHz
                ensureAwake();
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(50U);
                sleepInterruptible(200U);
                if (vmContX > 0U && vmContY > 0U) {
                    IOLog("[tb376fc-touch-bench] auto_vm_cont_tap xy=%u,%u\n",
                          static_cast<unsigned>(vmContX), static_cast<unsigned>(vmContY));
                    emitTap(static_cast<int32_t>(vmContX), static_cast<int32_t>(vmContY));
                    sleepInterruptible(3500U);
                    ensureAwake();
                    if (haveFbCap) (void)tb376fc_fbcap_capture_now(51U);
                    sleepInterruptible(200U);
                }
                if (vmRecX > 0U && vmRecY > 0U) {
                    IOLog("[tb376fc-touch-bench] auto_vm_rec_tap xy=%u,%u\n",
                          static_cast<unsigned>(vmRecX), static_cast<unsigned>(vmRecY));
                    emitTap(static_cast<int32_t>(vmRecX), static_cast<int32_t>(vmRecY));
                    sleepInterruptible(7500U);  // 6.0s wall-clock recording ambient PCM
                    ensureAwake();
                    if (haveFbCap) (void)tb376fc_fbcap_capture_now(51U);
                    sleepInterruptible(200U);
                    emitTap(static_cast<int32_t>(vmRecX), static_cast<int32_t>(vmRecY));
                    sleepInterruptible(2500U);
                    if (haveFbCap) (void)tb376fc_fbcap_capture_now(59U);
                    sleepInterruptible(200U);
                }
                emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
                sleepInterruptible(2200U);
                ensureAwake();
            }

            if (wifiUi != 0U || btUi != 0U) {
                const uint32_t pr0 = __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE);
                emitTap(1225, 2044);  // Dock Settings
                sleepInterruptible(3000U);
                if (__atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE) == pr0) {
                    IOLog("[tb376fc-touch-bench] auto_settings_retry_unlock\n");
                    ensureAwake();
                    emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 36U, 8U, true);
                    sleepInterruptible(2200U);
                    emitTap(1225, 2044);
                    sleepInterruptible(3000U);
                }
                sleepInterruptible(10000U);  // >= 8s wall-clock for iconservicesagent!
                ensureAwake();
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(52U);
                sleepInterruptible(200U);
            }

            if (btUi != 0U) {
                IOLog("[tb376fc-touch-bench] auto_bt_ui_open row_y=%u\n", static_cast<unsigned>(btRowY));
                emitTap(260, static_cast<int32_t>(btRowY));  // Sidebar Bluetooth (below Ethernet!)
                sleepInterruptible(20000U);  // 16.0s wall-clock discovery scan (Classic Inquiry + LE active scan)
                ensureAwake();
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(56U);
                sleepInterruptible(200U);
                if (btForget != 0U) {
                    IOLog("[tb376fc-touch-bench] auto_bt_info_tap xy=2894,885\n");
                    emitTap(2894, 885);  // Row 1 (i) info button
                    sleepInterruptible(3000U);
                    ensureAwake();
                    if (haveFbCap) (void)tb376fc_fbcap_capture_now(57U);
                    sleepInterruptible(200U);
                    if (btForgetY > 0U) {
                        IOLog("[tb376fc-touch-bench] auto_bt_forget_tap xy=1800,%u\n", static_cast<unsigned>(btForgetY));
                        emitTap(1800, static_cast<int32_t>(btForgetY));
                        sleepInterruptible(2500U);
                        ensureAwake();
                        if (haveFbCap) (void)tb376fc_fbcap_capture_now(58U);
                        sleepInterruptible(200U);
                    }
                    if (btConfirmY > 0U) {
                        IOLog("[tb376fc-touch-bench] auto_bt_confirm_tap xy=%u,%u\n",
                              static_cast<unsigned>(btConfirmX), static_cast<unsigned>(btConfirmY));
                        emitTap(static_cast<int32_t>(btConfirmX), static_cast<int32_t>(btConfirmY));
                        sleepInterruptible(12500U);  // 10.0s wall-clock scan for freshly forgotten peer
                        ensureAwake();
                        if (haveFbCap) (void)tb376fc_fbcap_capture_now(59U);
                        sleepInterruptible(200U);
                    }
                }
                if (btTapY >= 600U && btTapY <= 1950U) {
                    IOLog("[tb376fc-touch-bench] auto_bt_tap_peer xy=1800,%u\n", static_cast<unsigned>(btTapY));
                    emitTap(1800, static_cast<int32_t>(btTapY));
                    sleepInterruptible(btPairMs);
                    ensureAwake();
                    if (haveFbCap) (void)tb376fc_fbcap_capture_now(48U);
                    sleepInterruptible(200U);
                    if (btPairY > 0U) {
                        IOLog("[tb376fc-touch-bench] auto_bt_tap_pair xy=%u,%u\n",
                              static_cast<unsigned>(btPairX), static_cast<unsigned>(btPairY));
                        emitTap(static_cast<int32_t>(btPairX), static_cast<int32_t>(btPairY));
                    }
                    sleepInterruptible(btWaitMs);
                    ensureAwake();
                    if (haveFbCap) (void)tb376fc_fbcap_capture_now(44U);
                    sleepInterruptible(200U);
                } else if (btForget == 0U && btWaitMs > 0U) {
                    sleepInterruptible(btWaitMs);
                    ensureAwake();
                    if (haveFbCap) (void)tb376fc_fbcap_capture_now(58U);
                    sleepInterruptible(200U);
                }
            }

            if (wifiUi != 0U) {
                IOLog("[tb376fc-touch-bench] auto_wifi_ui_open\n");
                emitTap(260, 674);  // Sidebar Wi-Fi
                sleepInterruptible(10000U);  // 8.0s wall-clock
                ensureAwake();
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(53U);
                sleepInterruptible(200U);
                if (wifiToggle != 0U) {
                    IOLog("[tb376fc-touch-bench] auto_wifi_toggle_tap xy=2860,667 n=%u\n",
                          static_cast<unsigned>(wifiToggle));
                    emitTap(2860, 667);  // Exact Wi-Fi toggle switch center (Boot #2 measured)
                    sleepInterruptible(5000U);  // 4.0s wall-clock
                    ensureAwake();
                    if (haveFbCap) (void)tb376fc_fbcap_capture_now(54U);
                    sleepInterruptible(200U);
                    if (wifiToggle >= 2U) {
                        IOLog("[tb376fc-touch-bench] auto_wifi_toggle_on xy=2860,667\n");
                        emitTap(2860, 667);
                        sleepInterruptible(10000U);  // 8.0s wall-clock scan settle
                        ensureAwake();
                    }
                }
                if (wifiTapY >= 600U && wifiTapY <= 1950U) {
                    IOLog("[tb376fc-touch-bench] auto_wifi_ap_tap xy=1800,%u\n", static_cast<unsigned>(wifiTapY));
                    emitTap(1800, static_cast<int32_t>(wifiTapY));
                    sleepInterruptible(4000U);
                    char uiPsk[64];
                    for (uint32_t pi = 0U; pi < 64U; ++pi) uiPsk[pi] = '\0';
                    if (PE_parse_boot_argn("tb376fc-bench-ui-psk", uiPsk, sizeof(uiPsk) - 2U) && uiPsk[0] != '\0') {
                        typeAsciiP11(uiPsk);
                        typeAsciiP11("\n");
                    }
                    sleepInterruptible(18000U);  // 14.4s wall-clock WPA2 + DHCP
                    ensureAwake();
                    if (haveFbCap) (void)tb376fc_fbcap_capture_now(55U);
                    sleepInterruptible(200U);
                }
            }

            if (safariEn != 0U) {
                IOLog("[tb376fc-touch-bench] auto_safari_start\n");
                emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
                sleepInterruptible(1200U);
                emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
                sleepInterruptible(1400U);
                emitTap(1400, 2044);  // Dock[1] Safari
                sleepInterruptible(10000U);
                ensureAwake();
                if (&tb376fc_bt_hid_inject_kbd != nullptr) {
                    sendKbdKeyP11(0x08U, 0x17U);  // Cmd+T
                    sleepInterruptible(2200U);
                    sendKbdKeyP11(0x08U, 0x0fU);  // Cmd+L
                    sleepInterruptible(900U);
                    sendKbdKeyP11(0x00U, 0x2aU);  // Backspace
                    sleepInterruptible(550U);
                    typeAsciiP11("example.com\n");
                    sleepInterruptible(250U);
                    sendKbdKeyP11(0x00U, 0x28U);  // Defensive Return
                    sleepInterruptible(10000U);
                }
                ensureAwake();
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(42U);
                sleepInterruptible(200U);
            }

            if (respringEn != 0U) {
                const uint32_t blPreR = curBacklightLevel();
                const uint32_t reqPreR = curBacklightSvcReqs();
                IOLog("[tb376fc-touch-bench] auto_respring_start bl=%u req=%u\n",
                      static_cast<unsigned>(blPreR), static_cast<unsigned>(reqPreR));
                if (&proc_name != nullptr && &proc_find != nullptr &&
                    &psignal != nullptr && &proc_rele != nullptr) {
                    int killPids[8];
                    uint32_t nKill = 0U;
                    for (int pid = 2; pid < 4096 && nKill < 8U; ++pid) {
                        char pname[32];
                        for (uint32_t ci = 0U; ci < 32U; ++ci) pname[ci] = '\0';
                        proc_name(pid, pname, static_cast<int>(sizeof(pname)));
                        if (strcmp(pname, "backboardd") == 0 || strcmp(pname, "SpringBoard") == 0) {
                            killPids[nKill++] = pid;
                            IOLog("[tb376fc-touch-bench] auto_respring_target pid=%d name=%s\n", pid, pname);
                        }
                    }
                    for (uint32_t ki = 0U; ki < nKill; ++ki) {
                        struct proc *p = proc_find(killPids[ki]);
                        if (p) {
                            psignal(p, 9);
                            proc_rele(p);
                        }
                    }
                }
                sleepInterruptible(22000U);  // 17.6s wall-clock for backboardd + SpringBoard + CoreBrightness!
                ensureAwake();
                emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 40U, 8U, true);
                sleepInterruptible(1800U);
                ensureAwake();
                emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 36U, 8U, true);
                sleepInterruptible(2200U);
                ensureAwake();
                emitDrag(static_cast<int32_t>(vpW - 180U), 20,
                         static_cast<int32_t>(vpW - 180U), 750, 35U, 8U, true);
                sleepInterruptible(1500U);
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(60U);
                sleepInterruptible(150U);
                {
                    const uint32_t blPre = curBacklightLevel();
                    uint32_t blMin = blPre, blMax = blPre;
                    int32_t sliderHitX = -1;
                    const int32_t kBlSliderXs[] = { 3186, 3166, 3210, 3130 };
                    const uint32_t reqPre = curBacklightSvcReqs();
                    for (size_t xi = 0U; xi < (sizeof(kBlSliderXs) / sizeof(kBlSliderXs[0])); ++xi) {
                        if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                        const int32_t sx = kBlSliderXs[xi];
                        const uint32_t r0 = curBacklightSvcReqs();
                        const uint32_t b0 = curBacklightLevel();
                        emitDrag(sx, 620, sx, 770, 24U, 10U, false);
                        sleepInterruptible(350U);
                        const uint32_t bLo = curBacklightLevel();
                        emitDrag(sx, 730, sx, 510, 26U, 10U, false);
                        sleepInterruptible(450U);
                        const uint32_t bHi = curBacklightLevel();
                        const uint32_t bEnd = bHi;
                        const uint32_t r1 = curBacklightSvcReqs();
                        uint32_t lo = b0, hi = b0;
                        if (bLo < lo) lo = bLo;
                        if (bHi < lo) lo = bHi;
                        if (bEnd < lo) lo = bEnd;
                        if (bLo > hi) hi = bLo;
                        if (bHi > hi) hi = bHi;
                        if (bEnd > hi) hi = bEnd;
                        if (lo < blMin) blMin = lo;
                        if (hi > blMax) blMax = hi;
                        if (r1 > r0 || (hi - lo) >= 15U) {
                            sliderHitX = sx;
                            break;
                        }
                    }
                    const uint32_t blPost = curBacklightLevel();
                    const uint32_t reqD = curBacklightSvcReqs() - reqPre;
                    IOLog("[tb376fc-touch-bench] auto_post_respring_bl hit_x=%d pre=%u min=%u max=%u post=%u req_d=%u\n",
                          static_cast<int>(sliderHitX), static_cast<unsigned>(blPre),
                          static_cast<unsigned>(blMin), static_cast<unsigned>(blMax),
                          static_cast<unsigned>(blPost), static_cast<unsigned>(reqD));
                }
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(61U);
                sleepInterruptible(150U);
                emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
                sleepInterruptible(800U);
            }
        } else {
            // ----------------------------------------------------------------
            // Gate 2 & 3: Shader Cache Cold/Warm, EPSS/UBWC, S2Idle, Peripherals
            // ----------------------------------------------------------------
            IOLog("[tb376fc-autoloop] swipe phase=auto_stage2_3\n");
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(0U);
            sleepInterruptible(150U);
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 40U, 8U, true);
            sleepInterruptible(1600U);
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 36U, 8U, true);
            sleepInterruptible(1600U);

            // Launch Music & Settings + scroll burst for Shader Cache + EPSS/DCVS + UBWC check
            emitTap(1478, 1196);
            sleepInterruptible(4500U);
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
            sleepInterruptible(1500U);
            emitTap(1225, 2044);
            sleepInterruptible(5000U);
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(45U);
            sleepInterruptible(200U);

            // Guarded short S2Idle sleep/wake ONLY when tb376fc-audio-hw-mute=1
            uint32_t hwMuteArg = 0U;
            (void)PE_parse_boot_argn("tb376fc-audio-hw-mute", &hwMuteArg, sizeof(hwMuteArg));
            if (hwMuteArg == 1U) {
                (void)tb376fc_spmi_keys_inject_power(120U);
                sleepInterruptible(3500U);
                (void)tb376fc_spmi_keys_inject_power(120U);
                sleepInterruptible(2200U);
            }
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(46U);
            sleepInterruptible(4000U);  // IMU + Mic TX + USB-C CC settle window
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(47U);
            sleepInterruptible(200U);
        }

        if (haveFbCap) (void)tb376fc_fbcap_finalize();
        IOLog("[tb376fc-autoloop] swipe DONE profile=%u rpt=%u\n",
              static_cast<unsigned>(profile), static_cast<unsigned>(tb376fc_touch_hid_reports_sent));
        return;
    }

    if (profile == 3U) {
        const bool haveFbCap = tb376fc_fbcap_init();
        IOLog("[tb376fc-autoloop] swipe phase=1_ui_v3_start fbcap=%u\n", haveFbCap ? 1U : 0U);
        sleepInterruptible(2000U);

        // Calibrated 5-row Landscape iPadOS keyboard centers (measured from Boot #10 frame06)
        auto typeChar = [&](char ch) {
            int32_t kx = -1;
            int32_t ky = -1;
            bool needShift = false;
            switch (ch) {
                case '1': kx = 361;  ky = 1378; break;
                case '2': kx = 602;  ky = 1378; break;
                case '3': kx = 843;  ky = 1378; break;
                case '4': kx = 1084; ky = 1378; break;
                case '5': kx = 1325; ky = 1378; break;
                case '6': kx = 1566; ky = 1378; break;
                case '7': kx = 1807; ky = 1378; break;
                case '8': kx = 2048; ky = 1378; break;
                case '9': kx = 2289; ky = 1378; break;
                case '0': kx = 2530; ky = 1378; break;
                case '-': kx = 2771; ky = 1378; break;
                case '=': kx = 3012; ky = 1378; break;
                case 'q': kx = 491;  ky = 1534; break;
                case 'w': kx = 732;  ky = 1534; break;
                case 'e': kx = 973;  ky = 1534; break;
                case 'r': kx = 1214; ky = 1534; break;
                case 't': kx = 1455; ky = 1534; break;
                case 'y': kx = 1696; ky = 1534; break;
                case 'u': kx = 1937; ky = 1534; break;
                case 'i': kx = 2178; ky = 1534; break;
                case 'o': kx = 2419; ky = 1534; break;
                case 'p': kx = 2660; ky = 1534; break;
                case 'a': kx = 547;  ky = 1710; break;
                case 's': kx = 788;  ky = 1710; break;
                case 'd': kx = 1029; ky = 1710; break;
                case 'f': kx = 1270; ky = 1710; break;
                case 'g': kx = 1511; ky = 1710; break;
                case 'h': kx = 1751; ky = 1710; break;
                case 'j': kx = 1992; ky = 1710; break;
                case 'k': kx = 2233; ky = 1710; break;
                case 'l': kx = 2474; ky = 1710; break;
                case ';': kx = 2715; ky = 1710; break;
                case ':': kx = 2715; ky = 1710; needShift = true; break;
                case '\n': kx = 3295; ky = 1710; break;  // Return / Go key
                case 'z': kx = 667;  ky = 1886; break;
                case 'x': kx = 908;  ky = 1886; break;
                case 'c': kx = 1149; ky = 1886; break;
                case 'v': kx = 1390; ky = 1886; break;
                case 'b': kx = 1631; ky = 1886; break;
                case 'n': kx = 1872; ky = 1886; break;
                case 'm': kx = 2113; ky = 1886; break;
                case ',': kx = 2354; ky = 1886; break;
                case '.': kx = 2595; ky = 1886; break;
                case '/': kx = 2836; ky = 1886; break;
                case '?': kx = 2836; ky = 1886; needShift = true; break;
                case ' ': kx = 1791; ky = 2062; break;
                default: break;
            }
            if (kx < 0) return;
            if (needShift) {
                emitTap(273, 1886);  // LSHIFT
                sleepInterruptible(115U);
            }
            emitTap(kx, ky);
            sleepInterruptible(115U);
        };
        auto typeStr = [&](const char *s) {
            for (const char *p = s; *p != '\0'; ++p) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                typeChar(*p);
            }
        };
        // Hardware-HID keyboard injector via already-running TB376FCBluetoothKeyboard
        // (100% immune to Start Page clicks, collapsed chrome, or hidden on-screen keyboard!)
        // Strict 4-step modifier sequencing + 50ms/70ms cadence so Safari URL bar NEVER drops chars!
        auto sendKbdKey = [&](uint8_t mod, uint8_t hidCode) {
            if (&tb376fc_bt_hid_inject_kbd == nullptr) return;
            const uint8_t modOnly[9] = { 0x01U, mod, 0x00U, 0U, 0U, 0U, 0U, 0U, 0U };
            const uint8_t down[9]    = { 0x01U, mod, 0x00U, hidCode, 0U, 0U, 0U, 0U, 0U };
            const uint8_t up[9]      = { 0x01U, 0x00U, 0x00U, 0U, 0U, 0U, 0U, 0U, 0U };
            if (mod != 0U) {
                tb376fc_bt_hid_inject_kbd(modOnly);
                IOSleep(35U);
            }
            tb376fc_bt_hid_inject_kbd(down);
            IOSleep(50U);
            if (mod != 0U) {
                tb376fc_bt_hid_inject_kbd(modOnly);
                IOSleep(35U);
            }
            tb376fc_bt_hid_inject_kbd(up);
            IOSleep(70U);
        };
        auto typeKbdAscii = [&](const char *s) {
            char prevChar = '\0';
            for (const char *p = s; *p != '\0'; ++p) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const char c = *p;
                if (c == prevChar) {
                    IOSleep(65U);  // Prevent IOHIDEventDriver collapsing rapid identical keys ('oo','ww')
                }
                prevChar = c;
                uint8_t mod = 0x00U;
                uint8_t kc = 0x00U;
                if (c >= 'a' && c <= 'z') {
                    kc = static_cast<uint8_t>(0x04U + static_cast<uint8_t>(c - 'a'));
                } else if (c >= 'A' && c <= 'Z') {
                    mod = 0x02U;  // Left Shift
                    kc = static_cast<uint8_t>(0x04U + static_cast<uint8_t>(c - 'A'));
                } else if (c >= '1' && c <= '9') {
                    kc = static_cast<uint8_t>(0x1eU + static_cast<uint8_t>(c - '1'));
                } else if (c == '0') {
                    kc = 0x27U;
                } else {
                    switch (c) {
                        case '\n': kc = 0x28U; break;
                        case ' ':  kc = 0x2cU; break;
                        case '-':  kc = 0x2dU; break;
                        case '=':  kc = 0x2eU; break;
                        case '+':  mod = 0x02U; kc = 0x2eU; break;
                        case ';':  kc = 0x33U; break;
                        case ':':  mod = 0x02U; kc = 0x33U; break;
                        case '.':  kc = 0x37U; break;
                        case '/':  kc = 0x38U; break;
                        case '?':  mod = 0x02U; kc = 0x38U; break;
                        case '#':  mod = 0x02U; kc = 0x20U; break;
                        case '&':  mod = 0x02U; kc = 0x24U; break;
                        default:   kc = 0x00U; break;
                    }
                }
                if (kc != 0x00U) {
                    if (c == '\n') {
                        IOSleep(250U);  // Let Safari URL field settle before Return submits!
                    }
                    sendKbdKey(mod, kc);
                }
            }
        };
        // Open a clean independent Safari tab via Cmd+T -> Cmd+L -> Backspace -> direct HID URL typing!
        // Guaranteed to work even with collapsed Safari chrome, full tabs, or playing video.
        auto openFreshSafariUrl = [&](const char *urlWithNewline) {
            const bool haveBtKbd = (&tb376fc_bt_hid_inject_kbd != nullptr);
            IOLog("[tb376fc-touch-bench] ui_safari_nav kbd=%u url=%s",
                  haveBtKbd ? 1U : 0U, urlWithNewline);
            if (haveBtKbd) {
                sendKbdKey(0x08U, 0x17U);  // Cmd + T (New Tab + focus URL bar)
                sleepInterruptible(2200U);
                sendKbdKey(0x08U, 0x0fU);  // Cmd + L (Guarantee URL bar focus & select all)
                sleepInterruptible(900U);
                sendKbdKey(0x00U, 0x2aU);  // Backspace (wake URL responder + clear selection before char 0!)
                sleepInterruptible(550U);
                typeKbdAscii(urlWithNewline);
                sleepInterruptible(250U);
                sendKbdKey(0x00U, 0x28U);  // Defensive 2nd Return in case 1st only dismissed autocomplete!
            } else {
                emitDrag(cx, 700, cx, 1180, 14U, 9U, false);
                sleepInterruptible(500U);
                emitTap(3351, 110);
                sleepInterruptible(2000U);
                typeStr(urlWithNewline);
            }
        };
        // Realistic bottom drag-and-hold trial: y=2175 -> 1600 (45.6mm upward, 50*8ms=400ms
        // smooth linear climb + gentle deceleration so ZERO fast-flick Go-Home trigger!),
        // followed by 640ms (80*8ms) hold with realistic +-3px human micro-jitter, then +3px
        // release roll-off (filtered by holdFilter into rock-solid 0px anchor + 24ms keepalives).
        auto runMultitaskTrial = [&](uint32_t trialIdx, uint32_t capTag) {
            IOLog("[tb376fc-autoloop] swipe phase=5_ui_mt_t%u\n", static_cast<unsigned>(trialIdx));
            const uint8_t tid = nextTid;
            nextTid = (nextTid >= 9U) ? 1U : static_cast<uint8_t>(nextTid + 1U);
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 1U, __ATOMIC_RELEASE);
            const int32_t yStart = 2175;
            const int32_t yMid = 1660;
            const int32_t yHold = 1600;
            emitPt(tid, cx, yStart, TB376FC_NVT_EVT_ENTER, true);
            IOSleep(8U);
            // Smooth controlled ascent (35 * 8ms = 280ms, ~14.7 px/8ms = ~920 pt/s, natural thumb speed)
            for (uint32_t s = 1U; s <= 35U; ++s) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const int32_t yi = yStart + ((yMid - yStart) * static_cast<int32_t>(s)) / 35;
                emitPt(tid, cx, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(8U);
            }
            // Gentle deceleration into hold (15 * 8ms = 120ms, 60px -> quadratic ease-out to 0)
            for (uint32_t s = 1U; s <= 15U; ++s) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const int32_t rem = static_cast<int32_t>(15U - s);
                const int32_t yi = yHold + ((yMid - yHold) * rem * rem) / (15 * 15);
                emitPt(tid, cx, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(8U);
            }
            // 640ms (80 * 8ms) hold with realistic +-3px capacitive jitter
            for (uint32_t h = 0U; h < 80U; ++h) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const int32_t dx = static_cast<int32_t>(((h + trialIdx) * 3U) % 7U) - 3;
                const int32_t dy = static_cast<int32_t>(((h + trialIdx) * 5U) % 7U) - 3;
                emitPt(tid, cx + dx, yHold + dy, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(8U);
            }
            emitPt(tid, cx, yHold + 3, TB376FC_NVT_EVT_RELEASE, false);  // Realistic +3px lift roll-off!
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
            sleepInterruptible(850U);
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(capTag);
            sleepInterruptible(200U);
        };
        // Cleanly dismiss either 6-card App Switcher (tap black top gap) or foreground app -> Home
        auto resetToHomeFromMT = [&]() {
            emitTap(1752, 85);  // Dismisses 6-card App Switcher to Home cleanly
            sleepInterruptible(650U);
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
            sleepInterruptible(850U);
        };

        // wake guard: if Lock Screen auto-slept right before profile=3 started, wake cleanly
        if (!isDisplayPanelPowered()) {
            IOLog("[tb376fc-touch-bench] p3_wake_panel\n");
            (void)tb376fc_spmi_keys_inject_power(120U);
            sleepInterruptible(2200U);
        } else {
            emitTap(cx, 1500);
            sleepInterruptible(500U);
        }

        // Tag 0: Pre-unlock Lock Screen wallpaper
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(0U);
        sleepInterruptible(150U);

        // Unlock Lock Screen onto clean Home Screen Page 0
        IOLog("[tb376fc-autoloop] swipe phase=2_ui_unlock\n");
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 40U, 8U, true);
        sleepInterruptible(1600U);
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 36U, 8U, true);
        sleepInterruptible(1600U);

        // Tag 1: Static Home Screen (4x6 grid + Home wallpaper gutters + Multitask ref)
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(1U);
        sleepInterruptible(150U);

        // --------------------------------------------------------------------
        // Test 7 (Hotfix Bug 2): Music.app Launch Animation Black-Line Gate
        //   Exact Home Screen Music.app icon center verified from Boot #22 frame02:
        //     (1478, 1196) (bbox x=1412..1544, y=1140..1252).
        //   Launch #1 (Cold): +650ms (tag 19), +1150ms+ (tag 20), +3.4s settled (tag 21)
        //   Swipe Home + 1.5s -> Launch #2 (Reopen): +380ms (tag 22), +850ms+ (tag 23)
        // --------------------------------------------------------------------
        IOLog("[tb376fc-autoloop] swipe phase=2b_ui_music_launch1\n");
        {
            emitTap(1478, 1196);
            const uint64_t tTap1 = nowMs();
            sleepInterruptible(650U);
            const uint32_t dt1a = static_cast<uint32_t>(nowMs() - tTap1);
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(19U);
            sleepInterruptible(500U);
            const uint32_t dt1b = static_cast<uint32_t>(nowMs() - tTap1);
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(20U);
            sleepInterruptible(2200U);
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(21U);
            IOLog("[tb376fc-touch-bench] ui_music_l1 dt=(%u,%u)ms\n",
                  static_cast<unsigned>(dt1a), static_cast<unsigned>(dt1b));
            sleepInterruptible(150U);

            // Swipe Music cleanly back to Home Screen (2x defensive swipe) + 1.5s settle
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
            sleepInterruptible(900U);
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
            sleepInterruptible(1500U);

            IOLog("[tb376fc-autoloop] swipe phase=2c_ui_music_launch2\n");
            emitTap(1478, 1196);
            const uint64_t tTap2 = nowMs();
            sleepInterruptible(380U);
            const uint32_t dt2a = static_cast<uint32_t>(nowMs() - tTap2);
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(22U);
            sleepInterruptible(450U);
            const uint32_t dt2b = static_cast<uint32_t>(nowMs() - tTap2);
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(23U);
            IOLog("[tb376fc-touch-bench] ui_music_l2 dt=(%u,%u)ms\n",
                  static_cast<unsigned>(dt2a), static_cast<unsigned>(dt2b));
            sleepInterruptible(1200U);

            // Return cleanly to Home Screen Page 0 before Settings (Dock[0])
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
            sleepInterruptible(900U);
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
            sleepInterruptible(1200U);
        }

        // --------------------------------------------------------------------
        // Test 3 & 4: Settings (Preferences) 6.5s Icons + About + Wallpaper
        //             STRICTLY ZERO taps on Sounds / Ringtone!
        // --------------------------------------------------------------------
        IOLog("[tb376fc-autoloop] swipe phase=3_ui_prefs\n");
        const uint32_t pr0 = __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE);
        const uint64_t tPrefsTap = nowMs();
        uint32_t prefsHit = 0U;
        uint32_t prefsExecMs = 0U;
        emitTap(1225, 2044);
        for (uint32_t w = 0U; w < 36U; ++w) {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            IOSleep(50U);
            if (!prefsHit && __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE) > pr0) {
                prefsHit = 1U;
                prefsExecMs = static_cast<uint32_t>(nowMs() - tPrefsTap);
            }
        }
        if (!prefsHit && __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
            const uint64_t tRetry = nowMs();
            emitTap(1206, 2044);
            for (uint32_t w = 0U; w < 36U; ++w) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                IOSleep(50U);
                if (!prefsHit && __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE) > pr0) {
                    prefsHit = 1U;
                    prefsExecMs = static_cast<uint32_t>(nowMs() - tRetry);
                }
            }
        }
        IOLog("[tb376fc-touch-bench] ui_prefs_open hit=%u exec_ms=%u\n",
              static_cast<unsigned>(prefsHit), static_cast<unsigned>(prefsExecMs));
        sleepInterruptible(12500U);  // Total >=10.0s wall-clock @ 24MHz for iconservicesagent lazy-load!
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(2U);
        sleepInterruptible(150U);

        // If tb376fc-wifi-settings=1 or tb376fc-bt-settings=1 (Boot #9 +7B live bring-up):
        //   Tag 3 = Settings -> Wi-Fi (5s scan), Tag 4 = Settings -> Bluetooth (5s scan), Tag 5 = Bluetooth +3.5s!
        // Otherwise (Core ): Tag 3 = General -> About scroll, Tag 4 = Wallpaper, Tag 5 = +Add New Wallpaper!
        uint32_t btSettingsMode = 0U;
        uint32_t wifiSettingsMode = 0U;
        (void)PE_parse_boot_argn("tb376fc-bt-settings", &btSettingsMode, sizeof(btSettingsMode));
        (void)PE_parse_boot_argn("tb376fc-wifi-settings", &wifiSettingsMode, sizeof(wifiSettingsMode));
        if (btSettingsMode != 0U || wifiSettingsMode != 0U) {
            if (wifiSettingsMode != 0U) {
                IOLog("[tb376fc-autoloop] swipe phase=3a_ui_prefs_wifi\n");
                emitTap(260, 657);   // Sidebar[1] Wi-Fi (immediately below Airplane Mode y=553)
                if (wifiSettingsMode >= 2U) {
                    sleepInterruptible(1800U);
                    IOLog("[tb376fc-autoloop] swipe phase=3a_ui_prefs_wifi_toggle\n");
                    emitTap(2859, 667);  // Flip Wi-Fi switch ON (exact Boot #11 frame04 center 2797..2922, 640..695)
                    sleepInterruptible(7000U);  // Let wifid POWER=1 + SCAN_REQ + live SSID list populate!
                } else {
                    sleepInterruptible(5000U);  // Let WCN7750 scan & populate live SSIDs!
                }
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(3U);
                sleepInterruptible(150U);
            } else {
                IOLog("[tb376fc-autoloop] swipe phase=3a_ui_prefs_about\n");
                emitTap(2062, 737);
                sleepInterruptible(2600U);
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(3U);
                sleepInterruptible(150U);
            }
            if (btSettingsMode != 0U) {
                IOLog("[tb376fc-autoloop] swipe phase=3b_ui_prefs_bluetooth\n");
                emitTap(260, (wifiSettingsMode != 0U) ? 761 : 657);  // Bluetooth row (shifts down 1 row when Wi-Fi is present)
                if (btSettingsMode >= 2U) {
                    sleepInterruptible(1800U);
                    IOLog("[tb376fc-autoloop] swipe phase=3b_ui_prefs_bt_toggle\n");
                    emitTap(2859, 635);  // Flip Bluetooth switch ON (exact Boot #11 frame05 center 2797..2922, 608..663)
                    sleepInterruptible(7000U);  // Let bluetoothd + BlueTool + Skywalk uart.sk.bluetooth power ON & scan!
                } else {
                    sleepInterruptible(5000U);  // Let bluetoothd + Orne HCI settle & scan!
                }
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(4U);
                sleepInterruptible(3000U);  // Extra scan settle for discovered BT devices!
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(5U);
                sleepInterruptible(150U);
            } else {
                IOLog("[tb376fc-autoloop] swipe phase=3b_ui_prefs_wifi_rescan\n");
                sleepInterruptible(3500U);
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(4U);
                sleepInterruptible(150U);
                if (haveFbCap) (void)tb376fc_fbcap_capture_now(5U);
                sleepInterruptible(150U);
            }
            // Fast swipe Preferences back to Home Screen (2x defensive swipe, ZERO Sounds/Ringtone taps!)
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
            sleepInterruptible(1200U);
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
            sleepInterruptible(1200U);
        } else {
            IOLog("[tb376fc-autoloop] swipe phase=3a_ui_prefs_about\n");
            emitTap(2062, 737);  // General -> About (exact Boot #5 frame03 center y=737)
            sleepInterruptible(2600U);  // Let About finish push animation completely!
            emitDrag(2062, 1650, 2062, 850, 20U, 9U, false);
            sleepInterruptible(500U);
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(3U);
            sleepInterruptible(150U);

            // Tap Wallpaper (260, 1821) -> verify right pane updates + tap blue "+ Add New Wallpaper" (2061, 1013)!
            IOLog("[tb376fc-autoloop] swipe phase=3b_ui_wallpaper\n");
            emitTap(260, 1821);
            sleepInterruptible(3500U);
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(4U);
            sleepInterruptible(150U);

            emitTap(2061, 1013);  // Blue "+ Add New Wallpaper" pill (exact Boot #6 frame05 bbox 1896..2230, 986..1041)
            sleepInterruptible(4500U);  // Let Add New Wallpaper modal gallery finish loading thumbnails!
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(5U);
            sleepInterruptible(150U);

            // Dismiss Add New Wallpaper modal sheet cleanly via top-left 'X' (368, 140) BEFORE swiping Preferences home!
            emitTap(368, 140);
            sleepInterruptible(900U);
            // Fast swipe Preferences back to Home Screen (2x defensive swipe, ZERO Sounds/Ringtone taps!)
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
            sleepInterruptible(1200U);
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
            sleepInterruptible(1200U);
        }

        // --------------------------------------------------------------------
        // Test 2: Clean Independent Live WebKit Stress (3 Websites over usb0 NAT)
        //   Site 1: Google Search (https://www.google.com/search?q=ipad+pro) -> scroll x2 (tags 6, 7)
        //   Site 2: music.163.com (https://music.163.com/) -> scroll (tag 10, exact 169-dash repro!)
        //   Site 3: YouTube Home Feed (https://www.youtube.com/?hl=en) -> scroll (tag 8)
        //           + tap Col 2 real video (1990, 820) -> Watch Player HUD (tag 9)
        // --------------------------------------------------------------------
        IOLog("[tb376fc-autoloop] swipe phase=4_ui_safari\n");
        emitTap(1400, 2044);  // Dock[1] Safari
        sleepInterruptible(17000U);  // Full cold launch settle before Site 1!

        // Site 1: Live Wikipedia iPad article (ZERO CAPTCHA, ZERO shifted chars, ZERO repeated chars!)
        IOLog("[tb376fc-autoloop] swipe phase=4a_ui_google\n");
        openFreshSafariUrl("en.wikipedia.org/wiki/ipad\n");
        sleepInterruptible(8000U);

        // Scroll 1 (capture Tag 6 MID-SCROLL!)
        {
            const uint8_t tid = nextTid;
            nextTid = (nextTid >= 9U) ? 1U : static_cast<uint8_t>(nextTid + 1U);
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
            emitPt(tid, cx, 1650, TB376FC_NVT_EVT_ENTER, true);
            IOSleep(10U);
            for (uint32_t s = 1U; s <= 20U; ++s) {
                const int32_t yi = 1650 + ((820 - 1650) * static_cast<int32_t>(s)) / 24;
                emitPt(tid, cx, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(10U);
            }
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(6U);
            for (uint32_t s = 21U; s <= 24U; ++s) {
                const int32_t yi = 1650 + ((820 - 1650) * static_cast<int32_t>(s)) / 24;
                emitPt(tid, cx, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(10U);
            }
            emitPt(tid, cx, 820, TB376FC_NVT_EVT_RELEASE, false);
        }
        sleepInterruptible(450U);

        // Scroll 2 (brisk second scroll down -> Tag 7)
        emitDrag(cx, 1750, cx, 650, 22U, 9U, false);
        sleepInterruptible(300U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(7U);
        sleepInterruptible(200U);
        // Tab hygiene: close Site 1 tab cleanly with full settle so Cmd+T never races tab close animation!
        if (&tb376fc_bt_hid_inject_kbd != nullptr) {
            sendKbdKey(0x08U, 0x1aU);  // Cmd + W (close Wikipedia tab)
            sleepInterruptible(1200U);
        }

        // Site 2: Live music.163.com (ZERO shifted chars! Exact 169-dash repro -> Tag 10!)
        IOLog("[tb376fc-autoloop] swipe phase=4c_ui_music163\n");
        openFreshSafariUrl("music.163.com\n");
        sleepInterruptible(7000U);
        emitDrag(cx, 1650, cx, 900, 22U, 10U, false);
        sleepInterruptible(500U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(10U);
        sleepInterruptible(200U);

        // Site 3: Live YouTube Feed + 16:9 Watch Page Player & HUD Buttons (Tags 8, 9)
        //   Uses m.youtube.com (ZERO shifted chars, ZERO repeated chars, defeats watch?v= history!)
        IOLog("[tb376fc-autoloop] swipe phase=4b_ui_youtube\n");
        openFreshSafariUrl("m.youtube.com\n");
        sleepInterruptible(13000U);  // Full hydration & paint of YouTube Feed thumbnails!

        // Capture unscrolled YouTube Home Feed (Tag 8) so Col 2 thumbnail sits deterministically at y=670..1200!
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(8U);
        sleepInterruptible(200U);

        // Tap Column 2 REAL video thumbnail (1990, 875 — dead-center of y=670..1200 with/without top banner!) -> Watch Page -> Tag 9
        emitTap(1990, 875);
        sleepInterruptible(9000U);
        emitTap(1150, 750);   // Reveal YouTube 16:9 player bottom control bar HUD
        sleepInterruptible(500U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(9U);
        sleepInterruptible(200U);

        // Close heavy YouTube tab (4-step Cmd+W) -> returns cleanly to lightweight music.163.com tab
        if (&tb376fc_bt_hid_inject_kbd != nullptr) {
            sendKbdKey(0x08U, 0x1aU);  // Cmd + W
            sleepInterruptible(1800U); // Extra settle so WebKit.GPU finishes YouTube teardown before MT t1
        }

        // --------------------------------------------------------------------
        // Test 5: Multitasking 5-Trial Reliability Check (N/5, target = 5/5!)
        //   Guarantee clean foreground entry before EVERY trial (incl. Trial 1!)
        //   Trials 1..3 from foreground Safari, Tags 11, 12, 13
        //   Trials 4..5 from foreground Files (responsive stock app), Tags 14, 16
        // --------------------------------------------------------------------
        resetToHomeFromMT();
        emitTap(1400, 2044);  // Clean foreground Safari entry before Trial 1
        sleepInterruptible(2400U);
        runMultitaskTrial(1U, 11U);
        resetToHomeFromMT();
        emitTap(1400, 2044);  // Re-enter Safari
        sleepInterruptible(2000U);

        runMultitaskTrial(2U, 12U);
        resetToHomeFromMT();
        emitTap(1400, 2044);  // Re-enter Safari
        sleepInterruptible(2000U);

        runMultitaskTrial(3U, 13U);
        resetToHomeFromMT();
        emitTap(1575, 2044);  // Enter Files (Dock[2], responsive stock app)
        sleepInterruptible(2800U);

        runMultitaskTrial(4U, 14U);
        resetToHomeFromMT();
        emitTap(1575, 2044);  // Re-enter Files
        sleepInterruptible(2000U);

        runMultitaskTrial(5U, 16U);

        // Return cleanly to Home Screen before Control Center check
        resetToHomeFromMT();

        // --------------------------------------------------------------------
        // Test 6: Control Center Brightness + Rotation Lock (ZERO Volume / ZERO Audio!)
        //   Exact proven baseline sequence: pull down CC -> capture Tag 17 immediately ->
        //   runCcBrightnessSlider (starts DOWNWARD 620->770 inside Brightness pill!) ->
        //   tap Rotation Lock (2861, 591) -> capture Tag 18 -> dismiss CC.
        // --------------------------------------------------------------------
        IOLog("[tb376fc-autoloop] swipe phase=6_ui_cc_bl_rot\n");
        emitDrag(static_cast<int32_t>(vpW - 180U), 20,
                 static_cast<int32_t>(vpW - 180U), 750, 35U, 8U, true);
        sleepInterruptible(1400U);
        // Tag 17: Clean open Control Center (Brightness + initial Rotation Lock state)
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(17U);
        sleepInterruptible(150U);
        {
            const uint32_t blPre = curBacklightLevel();
            uint32_t blMin = blPre;
            uint32_t blMax = blPre;
            int32_t sliderHitX = -1;
            const int32_t kBlSliderXs[] = { 3186, 3166, 3210, 3130 };
            const uint32_t reqPre = curBacklightSvcReqs();
            for (size_t xi = 0U; xi < (sizeof(kBlSliderXs) / sizeof(kBlSliderXs[0])); ++xi) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const int32_t sx = kBlSliderXs[xi];
                const uint32_t r0 = curBacklightSvcReqs();
                const uint32_t b0 = curBacklightLevel();
                // Proven baseline Brightness pill drags (NEVER touch Volume x>=3250!):
                // Dim (620 -> 770), Brighten (730 -> 520), Settle ~60% (560 -> 635)
                emitDrag(sx, 620, sx, 770, 24U, 10U, false);
                sleepInterruptible(300U);
                const uint32_t bLo = curBacklightLevel();
                emitDrag(sx, 730, sx, 520, 26U, 10U, false);
                sleepInterruptible(300U);
                const uint32_t bHi = curBacklightLevel();
                emitDrag(sx, 560, sx, 635, 18U, 10U, false);
                sleepInterruptible(300U);
                const uint32_t bEnd = curBacklightLevel();
                const uint32_t r1 = curBacklightSvcReqs();
                uint32_t lo = b0, hi = b0;
                if (bLo < lo) lo = bLo;
                if (bHi < lo) lo = bHi;
                if (bEnd < lo) lo = bEnd;
                if (bLo > hi) hi = bLo;
                if (bHi > hi) hi = bHi;
                if (bEnd > hi) hi = bEnd;
                if (lo < blMin) blMin = lo;
                if (hi > blMax) blMax = hi;
                if (r1 > r0 || (hi - lo) >= 15U) {
                    sliderHitX = sx;
                    break;
                }
            }
            const uint32_t blPost = curBacklightLevel();
            const uint32_t reqPost = curBacklightSvcReqs();
            IOLog("[tb376fc-touch-bench] ui_bl_pre hit_x=%d pre=%u min=%u max=%u post=%u req_d=%u\n",
                  static_cast<int>(sliderHitX), static_cast<unsigned>(blPre),
                  static_cast<unsigned>(blMin), static_cast<unsigned>(blMax),
                  static_cast<unsigned>(blPost), static_cast<unsigned>(reqPost - reqPre));
        }

        // Tap Rotation Lock circle (calibrated 2861, 591 from Boot #1a frame18) -> Tag 18
        emitTap(2861, 591);
        sleepInterruptible(750U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(18U);
        sleepInterruptible(150U);

        // Dismiss Control Center
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
        sleepInterruptible(1200U);
        tb376fc_display_diag_snapshot("ui_pre_sleep");

        // Power Sleep/Wake STRICTLY interlocked on tb376fc-audio-hw-mute=1 (0.000 dB silent!)
        uint32_t hwMuteArg = 0U;
        (void)PE_parse_boot_argn("tb376fc-audio-hw-mute", &hwMuteArg, sizeof(hwMuteArg));
        IOLog("[tb376fc-touch-bench] ui_sleep_gate hw_mute=%u\n", static_cast<unsigned>(hwMuteArg));
        if (hwMuteArg == 1U) {
            IOLog("[tb376fc-autoloop] swipe phase=7_ui_power_sleep\n");
            const int rcSleep = tb376fc_spmi_keys_inject_power(120U);
            uint32_t panelWentOff = 0U;
            for (uint32_t tick = 0U; tick < 12U; ++tick) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                sleepInterruptible(250U);
                if (!isDisplayPanelPowered()) {
                    panelWentOff = 1U;
                }
            }
            IOLog("[tb376fc-touch-bench] ui_sleep rc=%d off=%u bl=%u\n",
                  rcSleep, static_cast<unsigned>(panelWentOff),
                  static_cast<unsigned>(curBacklightLevel()));

            IOLog("[tb376fc-autoloop] swipe phase=8_ui_power_wake\n");
            const int rcWake = tb376fc_spmi_keys_inject_power(120U);
            sleepInterruptible(1800U);
            tb376fc_display_diag_snapshot("ui_post_wake");
            IOLog("[tb376fc-touch-bench] ui_wake rc=%d panel=%u bl=%u\n",
                  rcWake, isDisplayPanelPowered() ? 1U : 0U,
                  static_cast<unsigned>(curBacklightLevel()));
        }

        IOLog("[tb376fc-touch] filter_stats hold_entries=%u ka=%u supp=%u sdim_synced=%u\n",
              static_cast<unsigned>(holdFilter_.holdEntries),
              static_cast<unsigned>(holdFilter_.keepaliveEmits),
              static_cast<unsigned>(holdFilter_.suppressedCount),
              sdimSynced_ ? 1U : 0U);
        if (haveFbCap) (void)tb376fc_fbcap_finalize();
        IOLog("[tb376fc-autoloop] swipe DONE profile=%u rpt=%u\n",
              static_cast<unsigned>(profile), static_cast<unsigned>(tb376fc_touch_hid_reports_sent));
        return;
    }

    // ========================================================================
    // Profile 2 (Real-World Baseline Verification Suite + FBCAP001):
    //   Runs BEFORE Phase 0 unlock so Tag 0 captures Lock Screen wallpaper!
    //     Tag 15: pre_xnu_clean       (emitted automatically by Display probe if preclean=1)
    //     Tag  0: lock_screen         (pre-unlock Lock Screen wallpaper)
    //     Tag  1: home_static         (4x6 grid + Home wallpaper gutters)
    //     Tag  2: prefs_static_6s     (Settings settled 6.5s -> 10-slot sidebar icon audit)
    //     Tag  3: prefs_wallpaper     (Settings -> Wallpaper right pane)
    //     Tag  4: prefs_wallpaper_tap (Settings -> Wallpaper after Add New Wallpaper tap)
    //     Tag  5: prefs_sounds        (Settings -> Sounds right pane)
    //     Tag  6: prefs_ringtone      (Settings -> Sounds -> Ringtone playing >=3.5s audio)
    //     Tag  7: webkit_google_1     (Live Google Search mid-scroll capture)
    //     Tag  8: webkit_google_2     (Live Google Search second brisk scroll capture)
    //     Tag  9: webkit_yt_feed      (Live YouTube Home Feed scrolled capture)
    //     Tag 10: webkit_yt_player    (Live YouTube Watch Page 16:9 Player + HUD buttons)
    //     Tag 11: multitask_hold      (Bottom-edge slow drag + 480ms jitter hold from Safari)
    // ========================================================================
    if (profile == 2U) {
        const bool haveFbCap = tb376fc_fbcap_init();
        IOLog("[tb376fc-autoloop] swipe phase=1_ui_start fbcap=%u\n", haveFbCap ? 1U : 0U);
        sleepInterruptible(2000U);

        // Helper: calibrated iPadOS 5-row Landscape keyboard key typing (from Boot #10 frame06)
        auto typeChar = [&](char ch) {
            int32_t kx = -1;
            int32_t ky = -1;
            bool needShift = false;
            switch (ch) {
                case '1': kx = 361;  ky = 1379; break;
                case '2': kx = 602;  ky = 1379; break;
                case '3': kx = 843;  ky = 1379; break;
                case '4': kx = 1084; ky = 1379; break;
                case '5': kx = 1325; ky = 1379; break;
                case '6': kx = 1566; ky = 1379; break;
                case '7': kx = 1807; ky = 1379; break;
                case '8': kx = 2048; ky = 1379; break;
                case '9': kx = 2289; ky = 1379; break;
                case '0': kx = 2530; ky = 1379; break;
                case '-': kx = 2771; ky = 1379; break;
                case '=': kx = 3012; ky = 1379; break;
                case 'q': kx = 491;  ky = 1535; break;
                case 'w': kx = 732;  ky = 1535; break;
                case 'e': kx = 973;  ky = 1535; break;
                case 'r': kx = 1214; ky = 1535; break;
                case 't': kx = 1455; ky = 1535; break;
                case 'y': kx = 1696; ky = 1535; break;
                case 'u': kx = 1937; ky = 1535; break;
                case 'i': kx = 2178; ky = 1535; break;
                case 'o': kx = 2419; ky = 1535; break;
                case 'p': kx = 2660; ky = 1535; break;
                case 'a': kx = 547;  ky = 1711; break;
                case 's': kx = 788;  ky = 1711; break;
                case 'd': kx = 1029; ky = 1711; break;
                case 'f': kx = 1270; ky = 1711; break;
                case 'g': kx = 1511; ky = 1711; break;
                case 'h': kx = 1752; ky = 1711; break;
                case 'j': kx = 1992; ky = 1711; break;
                case 'k': kx = 2233; ky = 1711; break;
                case 'l': kx = 2474; ky = 1711; break;
                case ';': kx = 2715; ky = 1711; break;
                case ':': kx = 2715; ky = 1711; needShift = true; break;
                case '\n': kx = 3290; ky = 1711; break;  // GO / Return key
                case 'z': kx = 667;  ky = 1887; break;
                case 'x': kx = 908;  ky = 1887; break;
                case 'c': kx = 1149; ky = 1887; break;
                case 'v': kx = 1390; ky = 1887; break;
                case 'b': kx = 1631; ky = 1887; break;
                case 'n': kx = 1872; ky = 1887; break;
                case 'm': kx = 2113; ky = 1887; break;
                case ',': kx = 2354; ky = 1887; break;
                case '.': kx = 2595; ky = 1887; break;
                case '/': kx = 2836; ky = 1887; break;
                case '?': kx = 2836; ky = 1887; needShift = true; break;
                case ' ': kx = 1791; ky = 2063; break;
                default: break;
            }
            if (kx < 0) return;
            if (needShift) {
                emitTap(273, 1887);  // LSHIFT
                sleepInterruptible(110U);
            }
            emitTap(kx, ky);
            sleepInterruptible(110U);
        };
        auto typeStr = [&](const char *s) {
            for (const char *p = s; *p != '\0'; ++p) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                typeChar(*p);
            }
        };

        // Tag 0: Lock Screen BEFORE unlock
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(0U);
        sleepInterruptible(150U);

        // Unlock Lock Screen onto clean Home Screen Page 0
        IOLog("[tb376fc-autoloop] swipe phase=2_ui_unlock\n");
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 40U, 8U, true);
        sleepInterruptible(2200U);
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 36U, 8U, true);
        sleepInterruptible(2200U);

        // Tag 1: Static Home Screen (4x6 grid + Home wallpaper gutters + Multitask ref)
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(1U);
        sleepInterruptible(150U);

        // --------------------------------------------------------------------
        // Test 3: Settings (Preferences) Static 6.5s + 10-Slot Sidebar Icons
        // --------------------------------------------------------------------
        IOLog("[tb376fc-autoloop] swipe phase=3_ui_prefs\n");
        const uint32_t pr0 = __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE);
        const uint64_t tPrefsTap = nowMs();
        uint32_t prefsHit = 0U;
        uint32_t prefsExecMs = 0U;
        emitTap(1225, 2044);
        for (uint32_t w = 0U; w < 36U; ++w) {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            IOSleep(50U);
            if (!prefsHit && __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE) > pr0) {
                prefsHit = 1U;
                prefsExecMs = static_cast<uint32_t>(nowMs() - tPrefsTap);
            }
        }
        if (!prefsHit && __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
            const uint64_t tRetry = nowMs();
            emitTap(1206, 2044);
            for (uint32_t w = 0U; w < 36U; ++w) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                IOSleep(50U);
                if (!prefsHit && __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE) > pr0) {
                    prefsHit = 1U;
                    prefsExecMs = static_cast<uint32_t>(nowMs() - tRetry);
                }
            }
        }
        IOLog("[tb376fc-touch-bench] ui_prefs_open hit=%u exec_ms=%u\n",
              static_cast<unsigned>(prefsHit), static_cast<unsigned>(prefsExecMs));
        // Wait remaining settle time so total >= 6.5s after Preferences tap
        sleepInterruptible(4800U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(2U);
        sleepInterruptible(150U);

        // --------------------------------------------------------------------
        // Test 4: Settings -> Wallpaper -> "Add New Wallpaper"
        // --------------------------------------------------------------------
        IOLog("[tb376fc-autoloop] swipe phase=3a_ui_wallpaper\n");
        emitTap(260, 1821);  // Wallpaper sidebar row (calibrated cy=1821)
        sleepInterruptible(2500U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(3U);
        sleepInterruptible(150U);

        emitTap(2062, 1220);  // Right-pane "Add New Wallpaper" action zone
        sleepInterruptible(2000U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(4U);
        sleepInterruptible(150U);

        // --------------------------------------------------------------------
        // Test 6 Part A: Settings -> Sounds -> Ringtone (>=3.5s live audio)
        // --------------------------------------------------------------------
        IOLog("[tb376fc-autoloop] swipe phase=3b_ui_sounds\n");
        emitTap(260, 2049);  // Sounds sidebar row (calibrated cy=2049)
        sleepInterruptible(2000U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(5U);
        sleepInterruptible(150U);

        IOLog("[tb376fc-autoloop] swipe phase=3c_ui_ringtone\n");
        emitTap(2062, 790);   // Ringtone row in Sounds right pane
        sleepInterruptible(1500U);
        emitTap(2062, 998);   // Pick a Ringtone row -> plays >=3.5s audio
        sleepInterruptible(4000U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(6U);
        sleepInterruptible(200U);

        // Fast swipe Preferences back to Home Screen
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
        sleepInterruptible(1400U);

        // --------------------------------------------------------------------
        // Test 2: Real WebKit Stress — Live Google Search + Live YouTube
        // --------------------------------------------------------------------
        IOLog("[tb376fc-autoloop] swipe phase=4_ui_safari\n");
        emitTap(1400, 2044);  // Dock[1] Safari
        sleepInterruptible(12500U);

        // Part 2a: Google Search Results (fresh tab -> focus address bar -> "ipad pro" + Go -> scroll x2)
        IOLog("[tb376fc-autoloop] swipe phase=4a_ui_google\n");
        emitTap(3351, 110);   // New Tab (+) -> Start Page
        sleepInterruptible(1800U);
        emitTap(1751, 110);   // Guarantee address bar focus + keyboard open
        sleepInterruptible(500U);
        typeStr("ipad pro\n");
        sleepInterruptible(5500U);

        // Scroll 1 (capture Tag 7 MID-SCROLL!)
        {
            const uint8_t tid = nextTid;
            nextTid = (nextTid >= 9U) ? 1U : static_cast<uint8_t>(nextTid + 1U);
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
            emitPt(tid, cx, 1650, TB376FC_NVT_EVT_ENTER, true);
            IOSleep(10U);
            for (uint32_t s = 1U; s <= 20U; ++s) {
                const int32_t yi = 1650 + ((820 - 1650) * static_cast<int32_t>(s)) / 24;
                emitPt(tid, cx, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(10U);
            }
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(7U);
            for (uint32_t s = 21U; s <= 24U; ++s) {
                const int32_t yi = 1650 + ((820 - 1650) * static_cast<int32_t>(s)) / 24;
                emitPt(tid, cx, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(10U);
            }
            emitPt(tid, cx, 820, TB376FC_NVT_EVT_RELEASE, false);
        }
        sleepInterruptible(450U);

        // Scroll 2 (brisk second scroll down -> Tag 8 right after scroll!)
        emitDrag(cx, 1750, cx, 650, 22U, 9U, false);
        sleepInterruptible(250U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(8U);
        sleepInterruptible(200U);

        // Part 2b: Live YouTube Home Feed + Video Player + HUD Buttons
        IOLog("[tb376fc-autoloop] swipe phase=4b_ui_youtube\n");
        emitTap(3351, 110);   // New Tab (+) -> Start Page
        sleepInterruptible(1800U);
        emitTap(1751, 110);   // Guarantee address bar focus + keyboard open
        sleepInterruptible(500U);
        typeStr("youtube.com\n");
        sleepInterruptible(8000U);

        // Scroll YouTube feed slightly & capture Tag 9
        emitDrag(cx, 1650, cx, 950, 22U, 10U, false);
        sleepInterruptible(700U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(9U);
        sleepInterruptible(200U);

        // Tap video thumbnail in top visible grid row -> watch page -> reveal HUD -> Tag 10
        emitTap(1220, 680);
        sleepInterruptible(6500U);
        emitTap(1220, 680);   // Reveal YouTube player controls HUD right before capture
        sleepInterruptible(350U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(10U);
        sleepInterruptible(200U);

        // --------------------------------------------------------------------
        // Test 5: Multitasking App Switcher Bottom Drag-and-Hold (from Safari)
        //   Slow bottom drag y=2175 -> 1520 over ~352ms, then realistic +-3px
        //   micro-jitter hold for 480ms, release, dwell 700ms -> Tag 11.
        // --------------------------------------------------------------------
        IOLog("[tb376fc-autoloop] swipe phase=5_ui_multitask\n");
        {
            const uint8_t tid = nextTid;
            nextTid = (nextTid >= 9U) ? 1U : static_cast<uint8_t>(nextTid + 1U);
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 1U, __ATOMIC_RELEASE);
            const int32_t yStart = 2175;
            const int32_t yHold = 1520;
            emitPt(tid, cx, yStart, TB376FC_NVT_EVT_ENTER, true);
            IOSleep(8U);
            for (uint32_t s = 1U; s <= 44U; ++s) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                // Smooth quadratic ease-out from yStart -> yHold over 44 * 8ms = 352ms
                const int32_t rem = static_cast<int32_t>(44U - s);
                const int32_t yi = yHold + ((yStart - yHold) * rem * rem) / (44 * 44);
                emitPt(tid, cx, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(8U);
            }
            for (uint32_t h = 0U; h < 60U; ++h) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const int32_t dx = static_cast<int32_t>((h * 3U) % 7U) - 3;
                const int32_t dy = static_cast<int32_t>((h * 5U) % 7U) - 3;
                emitPt(tid, cx + dx, yHold + dy, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(8U);
            }
            emitPt(tid, cx, yHold, TB376FC_NVT_EVT_RELEASE, false);
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
        }
        sleepInterruptible(700U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(11U);
        sleepInterruptible(200U);

        // Return cleanly to Home Screen before CC Volume + Power Lock Sound
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
        sleepInterruptible(1200U);

        // --------------------------------------------------------------------
        // Test 6 Part B: Control Center Volume Slider + Power-Button Lock Sound
        // --------------------------------------------------------------------
        IOLog("[tb376fc-autoloop] swipe phase=6a_ui_cc_vol\n");
        emitDrag(static_cast<int32_t>(vpW - 180U), 20,
                 static_cast<int32_t>(vpW - 180U), 750, 35U, 8U, true);
        sleepInterruptible(1200U);
        {
            const uint64_t txPre = (&tb376fc_audio_frames_tx != nullptr)
                ? __atomic_load_n(&tb376fc_audio_frames_tx, __ATOMIC_ACQUIRE) : 0ULL;
            // Calibrated Volume pill center x=3317 (from Boot #10 frame09)
            emitDrag(3317, 740, 3317, 560, 22U, 10U, false);
            sleepInterruptible(500U);
            emitDrag(3317, 560, 3317, 650, 16U, 10U, false);
            sleepInterruptible(500U);
            const uint64_t txPost = (&tb376fc_audio_frames_tx != nullptr)
                ? __atomic_load_n(&tb376fc_audio_frames_tx, __ATOMIC_ACQUIRE) : 0ULL;
            IOLog("[tb376fc-touch-bench] ui_vol_slider tx_pre=%llu tx_post=%llu\n",
                  static_cast<unsigned long long>(txPre), static_cast<unsigned long long>(txPost));
        }
        // Dismiss Control Center
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
        sleepInterruptible(1200U);
        tb376fc_display_diag_snapshot("ui_pre_sleep");

        // Power-Button Sleep -> real ~300ms Lock Sound audio session!
        IOLog("[tb376fc-autoloop] swipe phase=6_ui_power_sleep\n");
        const int rcSleep = tb376fc_spmi_keys_inject_power(120U);
        uint32_t panelWentOff = 0U;
        for (uint32_t tick = 0U; tick < 12U; ++tick) {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            sleepInterruptible(250U);
            if (!isDisplayPanelPowered()) {
                panelWentOff = 1U;
            }
        }
        IOLog("[tb376fc-touch-bench] ui_sleep rc=%d off=%u\n", rcSleep, static_cast<unsigned>(panelWentOff));

        // Power-Button Wake -> ensure clean USB drain & snapshot
        IOLog("[tb376fc-autoloop] swipe phase=7_ui_power_wake\n");
        const int rcWake = tb376fc_spmi_keys_inject_power(120U);
        sleepInterruptible(1800U);
        tb376fc_display_diag_snapshot("ui_post_wake");
        IOLog("[tb376fc-touch-bench] ui_wake rc=%d panel=%u\n",
              rcWake, isDisplayPanelPowered() ? 1U : 0U);

        if (haveFbCap) (void)tb376fc_fbcap_finalize();
        IOLog("[tb376fc-autoloop] swipe DONE profile=%u rpt=%u\n",
              static_cast<unsigned>(profile), static_cast<unsigned>(tb376fc_touch_hid_reports_sent));
        return;
    }

    // ========================================================================
    // Profile 1 (baseline Full-Stack Autonomous Ground-Truth Verification + FBCAP001):
    //   Runs BEFORE Phase 0 unlock so Tag 0 captures Lock Screen wallpaper!
    //     Tag 0: lock_screen          (pre-unlock Lock Screen wallpaper)
    //     Tag 1: home_static          (4x6 grid + Home wallpaper + Home widgets)
    //     Tag 2: today_view           (Today View / 负一屏 widgets)
    //     Tag 3: prefs_open_mid       (Settings cold open zoom +14 flips)
    //     Tag 4: prefs_static_1p8s    (Settings at +1.8s: real table + 0 cacheline holes)
    //     Tag 5: prefs_close_fly      (Settings close fly +7 flips: 0 black/grey dashes)
    //     Tag 6: safari_loaded        (Safari after 12s cold launch)
    //     Tag 7: safari_scroll_drag   (Safari mid-scroll drag: 0 black lines/flicker)
    //     Tag 8: cc_pre_sleep         (Control Center Brightness + Volume pills)
    //     Tag 9: post_sleep_wake_bl   (Post-Sleep/Wake Brightness slider + CC render)
    // ========================================================================
    if (profile == 1U) {
        const bool haveFbCap = tb376fc_fbcap_init();
        IOLog("[tb376fc-autoloop] swipe phase=1_p9_verify_start fbcap=%u\n", haveFbCap ? 1U : 0U);
        sleepInterruptible(3600U);

        // Tag 0: Lock Screen BEFORE unlock
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(0U);
        sleepInterruptible(150U);

        // Unlock Lock Screen onto clean Home Screen Page 0
        IOLog("[tb376fc-autoloop] swipe phase=2_p9_unlock\n");
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 40U, 8U, true);
        sleepInterruptible(2200U);
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 36U, 8U, true);
        sleepInterruptible(2200U);

        // Tag 1: Static Home Screen (4x6 grid + Home wallpaper + Home widgets)
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(1U);
        sleepInterruptible(150U);

        // Tag 2: Today View (负一屏) via rightward swipe on Home Screen
        IOLog("[tb376fc-autoloop] swipe phase=3_p9_today_view\n");
        emitDrag(static_cast<int32_t>(vpW / 5U), cy,
                 static_cast<int32_t>((vpW * 4U) / 5U), cy, 36U, 8U, false);
        sleepInterruptible(4200U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(2U);
        sleepInterruptible(150U);
        // Return cleanly to Home Screen Page 0
        emitDrag(static_cast<int32_t>((vpW * 4U) / 5U), cy,
                 static_cast<int32_t>(vpW / 5U), cy, 36U, 8U, false);
        sleepInterruptible(800U);
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
        sleepInterruptible(900U);

        // Tag 3 (+14 flips mid-zoom open) + Tag 4 (+1.8s static Settings table)
        IOLog("[tb376fc-autoloop] swipe phase=4_p9_prefs\n");
        const uint32_t pr0 = __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE);
        const uint64_t tPrefsTap = nowMs();
        uint32_t prefsHit = 0U;
        uint32_t prefsExecMs = 0U;
        if (haveFbCap) tb376fc_fbcap_arm_flips(3U, 14U, 0U, 0U);
        emitTap(1225, 2044);
        for (uint32_t w = 0U; w < 36U; ++w) {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            IOSleep(50U);
            if (!prefsHit && __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE) > pr0) {
                prefsHit = 1U;
                prefsExecMs = static_cast<uint32_t>(nowMs() - tPrefsTap);
            }
        }
        if (!prefsHit && __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
            const uint64_t tRetry = nowMs();
            if (haveFbCap) tb376fc_fbcap_arm_flips(3U, 14U, 0U, 0U);
            emitTap(1206, 2044);
            for (uint32_t w = 0U; w < 36U; ++w) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                IOSleep(50U);
                if (!prefsHit && __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE) > pr0) {
                    prefsHit = 1U;
                    prefsExecMs = static_cast<uint32_t>(nowMs() - tRetry);
                }
            }
        }
        IOLog("[tb376fc-touch-bench] ui_prefs_open hit=%u exec_ms=%u\n",
              static_cast<unsigned>(prefsHit), static_cast<unsigned>(prefsExecMs));
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(4U);
        // Keep Preferences foreground past exec+5s so thread.c prefs-xray (exec+2s/+5s) always captures t#0!
        sleepInterruptible(prefsHit ? 3600U : 150U);

        // Tag 5 (+7 flips close-fly zoom): interactive swipe-home drag + release
        {
            const uint8_t tid = nextTid;
            nextTid = (nextTid >= 9U) ? 1U : static_cast<uint8_t>(nextTid + 1U);
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 1U, __ATOMIC_RELEASE);
            const int32_t yMid = 1180;
            const int32_t yEnd = static_cast<int32_t>(vpH / 4U);
            emitPt(tid, cx, botY, TB376FC_NVT_EVT_ENTER, true);
            IOSleep(8U);
            for (uint32_t s = 1U; s <= 18U; ++s) {
                const int32_t yi = botY + ((yMid - botY) * static_cast<int32_t>(s)) / 18;
                emitPt(tid, cx, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(8U);
            }
            for (uint32_t h = 0U; h < 4U; ++h) {
                emitPt(tid, cx, yMid, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(8U);
            }
            for (uint32_t s = 1U; s <= 10U; ++s) {
                const int32_t yi = yMid + ((yEnd - yMid) * static_cast<int32_t>(s)) / 10;
                emitPt(tid, cx, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(6U);
            }
            if (haveFbCap) tb376fc_fbcap_arm_flips(5U, 7U, 0U, 0U);
            emitPt(tid, cx, yEnd, TB376FC_NVT_EVT_RELEASE, false);
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
        }
        sleepInterruptible(1500U);

        // Tag 6 (Safari cold-loaded Start Page) + Tag 7 (Safari mid-scroll drag) + Tag 10 (Safari close-fly zoom)
        IOLog("[tb376fc-autoloop] swipe phase=5_p9_safari\n");
        emitTap(1400, 2044);
        sleepInterruptible(11000U);
        // Tap top-right New Tab (+) button (3351, 110) so Safari displays rich bright Start Page even if prior tab hung!
        emitTap(3351, 110);
        sleepInterruptible(2200U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(6U);
        sleepInterruptible(200U);
        {
            const uint8_t tid = nextTid;
            nextTid = (nextTid >= 9U) ? 1U : static_cast<uint8_t>(nextTid + 1U);
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
            emitPt(tid, cx, 1650, TB376FC_NVT_EVT_ENTER, true);
            IOSleep(10U);
            for (uint32_t s = 1U; s <= 24U; ++s) {
                const int32_t yi = 1650 + ((850 - 1650) * static_cast<int32_t>(s)) / 24;
                emitPt(tid, cx, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(10U);
            }
            if (haveFbCap) (void)tb376fc_fbcap_capture_now(7U);
            for (uint32_t s = 1U; s <= 8U; ++s) {
                const int32_t yi = 850 + ((650 - 850) * static_cast<int32_t>(s)) / 8;
                emitPt(tid, cx, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(10U);
            }
            emitPt(tid, cx, 650, TB376FC_NVT_EVT_RELEASE, false);
        }
        sleepInterruptible(400U);
        // Reverse scroll sweep to stress WebKit/GPU scroll path
        emitDrag(cx, 750, cx, 1550, 24U, 10U, false);
        sleepInterruptible(300U);
        // Swipe Safari Home and capture fresh bright-window close-fly zoom (+8 flips) as Tag 10!
        {
            const uint8_t tid = nextTid;
            nextTid = (nextTid >= 9U) ? 1U : static_cast<uint8_t>(nextTid + 1U);
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 1U, __ATOMIC_RELEASE);
            const int32_t yEnd = static_cast<int32_t>(vpH / 4U);
            emitPt(tid, cx, botY, TB376FC_NVT_EVT_ENTER, true);
            IOSleep(7U);
            for (uint32_t s = 1U; s <= 22U; ++s) {
                const int32_t yi = botY + ((yEnd - botY) * static_cast<int32_t>(s)) / 22;
                emitPt(tid, cx, yi, TB376FC_NVT_EVT_MOVE, true);
                IOSleep(7U);
            }
            if (haveFbCap) tb376fc_fbcap_arm_flips(10U, 8U, 0U, 0U);
            emitPt(tid, cx, yEnd, TB376FC_NVT_EVT_RELEASE, false);
            __atomic_store_n(&gTb376fcEdgeSwipeActive, 0U, __ATOMIC_RELEASE);
        }
        sleepInterruptible(1400U);

        // Helper for Control Center Brightness slider test (used both pre-sleep and post-wake!)
        auto runCcBrightnessSlider = [&](const char *tagName) {
            const uint32_t blPre = curBacklightLevel();
            uint32_t blMin = blPre;
            uint32_t blMax = blPre;
            int32_t sliderHitX = -1;
            const int32_t kBlSliderXs[] = { 3186, 3166, 3210, 3130 };
            const uint32_t reqPre = curBacklightSvcReqs();
            for (size_t xi = 0U; xi < (sizeof(kBlSliderXs) / sizeof(kBlSliderXs[0])); ++xi) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const int32_t sx = kBlSliderXs[xi];
                const uint32_t r0 = curBacklightSvcReqs();
                const uint32_t b0 = curBacklightLevel();
                emitDrag(sx, 620, sx, 770, 24U, 10U, false);
                sleepInterruptible(300U);
                const uint32_t bLo = curBacklightLevel();
                emitDrag(sx, 730, sx, 520, 26U, 10U, false);
                sleepInterruptible(300U);
                const uint32_t bHi = curBacklightLevel();
                emitDrag(sx, 560, sx, 635, 18U, 10U, false);
                sleepInterruptible(300U);
                const uint32_t bEnd = curBacklightLevel();
                const uint32_t r1 = curBacklightSvcReqs();
                uint32_t lo = b0, hi = b0;
                if (bLo < lo) lo = bLo;
                if (bHi < lo) lo = bHi;
                if (bEnd < lo) lo = bEnd;
                if (bLo > hi) hi = bLo;
                if (bHi > hi) hi = bHi;
                if (bEnd > hi) hi = bEnd;
                if (lo < blMin) blMin = lo;
                if (hi > blMax) blMax = hi;
                if (r1 > r0 || (hi - lo) >= 15U) {
                    sliderHitX = sx;
                    break;
                }
            }
            const uint32_t blPost = curBacklightLevel();
            const uint32_t reqD = curBacklightSvcReqs() - reqPre;
            IOLog("[tb376fc-touch-bench] %s hit_x=%d pre=%u min=%u max=%u post=%u req_d=%u\n",
                  tagName, sliderHitX, static_cast<unsigned>(blPre), static_cast<unsigned>(blMin),
                  static_cast<unsigned>(blMax), static_cast<unsigned>(blPost),
                  static_cast<unsigned>(reqD));
        };

        // Tag 8: Control Center open -> Brightness slider + gentle low-volume Volume slider
        IOLog("[tb376fc-autoloop] swipe phase=6_p9_cc_sliders\n");
        emitDrag(static_cast<int32_t>(vpW - 180U), 20,
                 static_cast<int32_t>(vpW - 180U), 750, 35U, 8U, true);
        sleepInterruptible(1200U);
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(8U);
        sleepInterruptible(150U);

        runCcBrightnessSlider("p9_bl_pre");

        // Gentle daytime low-volume drag on Volume pill (Col 3 right of Brightness)
        {
            const uint64_t txPre = (&tb376fc_audio_frames_tx != nullptr)
                ? __atomic_load_n(&tb376fc_audio_frames_tx, __ATOMIC_ACQUIRE) : 0ULL;
            const int32_t kVolXs[] = { 3340, 3310 };
            for (size_t vi = 0U; vi < (sizeof(kVolXs) / sizeof(kVolXs[0])); ++vi) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                const int32_t vx = kVolXs[vi];
                emitDrag(vx, 700, vx, 610, 20U, 10U, false);
                sleepInterruptible(350U);
                emitDrag(vx, 610, vx, 720, 20U, 10U, false);
                sleepInterruptible(350U);
            }
            const uint64_t txPost = (&tb376fc_audio_frames_tx != nullptr)
                ? __atomic_load_n(&tb376fc_audio_frames_tx, __ATOMIC_ACQUIRE) : 0ULL;
            IOLog("[tb376fc-touch-bench] ui_vol_slider tx_pre=%llu tx_post=%llu\n",
                  static_cast<unsigned long long>(txPre), static_cast<unsigned long long>(txPost));
        }

        // Dismiss Control Center before Power sleep
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
        sleepInterruptible(1200U);
        tb376fc_display_diag_snapshot("p9_pre_sleep");

        // Real Power-Button Sleep (0x0C/0x30)
        IOLog("[tb376fc-autoloop] swipe phase=7_p9_power_sleep\n");
        const uint32_t blPreSleep = curBacklightLevel();
        const uint64_t sleepStartMs = nowMs();
        const int rcSleep = tb376fc_spmi_keys_inject_power(120U);
        uint32_t panelWentOff = 0U;
        uint32_t sleepLatMs = 0U;
        uint32_t blSleepMin = blPreSleep;
        uint32_t darkPolls = 0U;
        for (uint32_t tick = 0U; tick < 22U; ++tick) {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            sleepInterruptible(250U);
            const bool powered = isDisplayPanelPowered();
            const uint32_t blNow = curBacklightLevel();
            if (blNow < blSleepMin) blSleepMin = blNow;
            if (!powered) {
                if (panelWentOff == 0U) {
                    panelWentOff = 1U;
                    sleepLatMs = static_cast<uint32_t>(nowMs() - sleepStartMs);
                }
                darkPolls++;
                tb376fc_touch_sleep_suppressed = tb376fc_touch_sleep_suppressed + 1U;
            }
        }
        tb376fc_display_diag_snapshot("p9_during_sleep");
        const uint32_t panelEndSleep = isDisplayPanelPowered() ? 1U : 0U;
        const uint32_t blEndSleep = curBacklightLevel();
        IOLog("[tb376fc-touch-bench] ui_sleep rc=%d off=%u lat_ms=%u panel=%u bl_pre=%u bl_min=%u bl_end=%u dark=%u\n",
              rcSleep, static_cast<unsigned>(panelWentOff), static_cast<unsigned>(sleepLatMs),
              static_cast<unsigned>(panelEndSleep), static_cast<unsigned>(blPreSleep),
              static_cast<unsigned>(blSleepMin), static_cast<unsigned>(blEndSleep),
              static_cast<unsigned>(darkPolls));

        // Real Power-Button Wake + Unlock + Post-Wake Brightness Slider Check!
        IOLog("[tb376fc-autoloop] swipe phase=8_p9_power_wake\n");
        const uint32_t flipsAtWake = curFlips();
        const uint64_t wakeStartMs = nowMs();
        const int rcWake = tb376fc_spmi_keys_inject_power(120U);
        uint32_t panelCameOn = 0U;
        uint32_t wakeLatMs = 0U;
        for (uint32_t tick = 0U; tick < 14U; ++tick) {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            sleepInterruptible(250U);
            if (isDisplayPanelPowered()) {
                if (panelCameOn == 0U) {
                    panelCameOn = 1U;
                    wakeLatMs = static_cast<uint32_t>(nowMs() - wakeStartMs);
                }
                if (tick >= 7U) break;
            }
        }
        const uint32_t blAtWake = curBacklightLevel();
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 32U, 8U, true);
        sleepInterruptible(1600U);

        IOLog("[tb376fc-autoloop] swipe phase=9_p9_post_wake_bl\n");
        emitDrag(static_cast<int32_t>(vpW - 180U), 20,
                 static_cast<int32_t>(vpW - 180U), 750, 35U, 8U, true);
        sleepInterruptible(1200U);
        runCcBrightnessSlider("p9_post_wake_bl");
        if (haveFbCap) (void)tb376fc_fbcap_capture_now(9U);
        sleepInterruptible(150U);
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
        sleepInterruptible(800U);

        tb376fc_display_diag_snapshot("p9_post_wake");
        const uint32_t panelEndWake = isDisplayPanelPowered() ? 1U : 0U;
        const uint32_t blPostWake = curBacklightLevel();
        const uint32_t flipsPostWake = curFlips() - flipsAtWake;
        IOLog("[tb376fc-touch-bench] ui_wake rc=%d on=%u lat_ms=%u panel=%u bl_wake=%u bl_post=%u flips_post=%u\n",
              rcWake, static_cast<unsigned>(panelCameOn), static_cast<unsigned>(wakeLatMs),
              static_cast<unsigned>(panelEndWake), static_cast<unsigned>(blAtWake),
              static_cast<unsigned>(blPostWake), static_cast<unsigned>(flipsPostWake));

        if (haveFbCap) (void)tb376fc_fbcap_finalize();
        IOLog("[tb376fc-autoloop] swipe DONE profile=%u rpt=%u\n",
              static_cast<unsigned>(profile), static_cast<unsigned>(tb376fc_touch_hid_reports_sent));
        return;
    }

    // Phase 0: Double bottom-edge swipe-up to guarantee Lock Screen unlock onto clean Home Screen Page 1
    IOLog("[tb376fc-autoloop] swipe phase=0_unlock\n");
    emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 40U, 8U, true);
    sleepInterruptible(2200U);
    emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 36U, 8U, true);
    sleepInterruptible(2200U);

    if (profile == 2U) {
        // ====================================================================
        // Profile 2 (~50s): baseline High-Load Sustained Stress & Blur Torture
        //   1. Open Settings (reusing proven candidate search)
        //   2. 25 rapid full-height scroll sweeps up & down (ptPool torture!)
        //   3. 6 repeated swipe-home / reopen cycles (icon morph & ghosting)
        //   4. 6 Control Center top-right pull-down / swipe-up blur cycles
        //   5. Home Screen pagination drag + clean Home return
        // ====================================================================
        IOLog("[tb376fc-autoloop] swipe phase=1_p2_settings_open\n");
        int32_t hitX = -1, hitY = -1;
        uint64_t hitTapMs = 0ULL, hitLaunchMs = 0ULL;
        const uint32_t preLaunch = __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE);
        auto tryTapPrefs = [&](uint32_t idx, int32_t tx, int32_t ty, uint32_t waitMs) -> bool {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) return false;
            IOLog("[tb376fc-autoloop] tap #%u xy=(%d,%d)\n", static_cast<unsigned>(idx), tx, ty);
            const uint64_t tapMs = nowMs();
            emitTap(tx, ty);
            const uint32_t polls = (waitMs + 49U) / 50U;
            for (uint32_t w = 0U; w < polls; ++w) {
                IOSleep(50U);
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) return false;
                if (__atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE) > preLaunch) {
                    hitX = tx;
                    hitY = ty;
                    hitTapMs = tapMs;
                    hitLaunchMs = nowMs();
                    IOLog("[tb376fc-autoloop] Settings HIT cand=%u xy=(%d,%d)\n",
                          static_cast<unsigned>(idx), hitX, hitY);
                    IOLog("[tb376fc-settings-bench] cold_launch hit_xy=(%d,%d) launch_ms=%u pre_flips=%u\n",
                          hitX, hitY, static_cast<unsigned>(hitLaunchMs - hitTapMs),
                          static_cast<unsigned>(curFlips()));
                    return true;
                }
            }
            return false;
        };
        // Tap exact Dock[0] (1206, 2044) first (wait 1.5s). If Lock Screen was still
        // settling, execute ONE retry unlock swipe + 1.8s settle, then tap (1206, 2044) & (1206, 2030)
        // without machine-gunning unrelated Page-0 apps.
        if (!tryTapPrefs(0U, 1206, 2044, 1500U) && __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
            IOLog("[tb376fc-autoloop] p2_unlock_retry\n");
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 36U, 8U, true);
            sleepInterruptible(1800U);
            if (!tryTapPrefs(1U, 1206, 2044, 1200U)) {
                (void)tryTapPrefs(2U, 1206, 2030, 1200U);
            }
        }
        if (hitX < 0) {
            IOLog("[tb376fc-autoloop] Settings NOT FOUND via Dock[0] retries (pre=%u cur=%u) -> continuing p2 torture\n",
                  static_cast<unsigned>(preLaunch),
                  static_cast<unsigned>(__atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE)));
        } else {
            sleepInterruptible(1600U);
        }

        // Phase 2: 25 rapid full-height scroll sweeps up & down (reproducing human scroll ptPool exhaustion)
        IOLog("[tb376fc-autoloop] swipe phase=2_p2_rapid_scroll_25x\n");
        const uint64_t s0Ms = nowMs();
        const uint32_t s0Flips = curFlips();
        const uint32_t s0Latch = curLatchUs();
        const int32_t scrollTopY = static_cast<int32_t>((vpH * 13U) / 100U);   // ~285
        const int32_t scrollBotY = static_cast<int32_t>((vpH * 87U) / 100U);   // ~1905
        const int32_t detailX = static_cast<int32_t>((vpW * 60U) / 100U);      // ~2102 (detail pane)
        const int32_t sidebarX = static_cast<int32_t>((vpW * 13U) / 100U);     // ~455 (sidebar)
        for (uint32_t sw = 0U; sw < 25U; ++sw) {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            const int32_t sx = ((sw % 5U) == 0U) ? sidebarX : detailX;
            // Rapid full-height scroll UP (finger bottom -> top)
            emitDrag(sx, scrollBotY, sx, scrollTopY, 24U, 8U, false);
            sleepInterruptible(80U);
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            // Rapid full-height scroll DOWN (finger top -> bottom)
            emitDrag(sx, scrollTopY, sx, scrollBotY, 24U, 8U, false);
            sleepInterruptible(80U);
            if (((sw + 1U) % 5U) == 0U) {
                IOLog("[tb376fc-autoloop] p2_scroll sweep=%u/25 flips=%u\n",
                      static_cast<unsigned>(sw + 1U), static_cast<unsigned>(curFlips() - s0Flips));
            }
        }
        const uint64_t sDt = (nowMs() > s0Ms) ? (nowMs() - s0Ms) : 1ULL;
        const uint32_t sDf = curFlips() - s0Flips;
        const uint32_t sDl = curLatchUs() - s0Latch;
        IOLog("[tb376fc-touch-bench] p2_scroll25 sweeps=25 dt_ms=%u flips=%u fps_x10=%u latch_avg_us=%u\n",
              static_cast<unsigned>(sDt), static_cast<unsigned>(sDf),
              static_cast<unsigned>((static_cast<uint64_t>(sDf) * 10000ULL) / sDt),
              static_cast<unsigned>(sDf ? (sDl / sDf) : 0U));

        // Phase 3: 6 repeated swipe-home / reopen cycles (testing icon morph & zero ghosting)
        IOLog("[tb376fc-autoloop] swipe phase=3_p2_home_reopen_6x\n");
        const int32_t reopenX = (hitX >= 0) ? hitX : 1206;
        const int32_t reopenY = (hitY >= 0) ? hitY : 2044;
        const uint64_t m0Ms = nowMs();
        const uint32_t m0Flips = curFlips();
        const uint32_t m0Latch = curLatchUs();
        for (uint32_t cyc = 0U; cyc < 6U; ++cyc) {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 30U, 8U, true);
            sleepInterruptible(850U);
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            emitTap(reopenX, reopenY);
            sleepInterruptible(950U);
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            emitDrag(detailX, static_cast<int32_t>((vpH * 74U) / 100U),
                     detailX, static_cast<int32_t>((vpH * 28U) / 100U), 20U, 8U, false);
            sleepInterruptible(150U);
            IOLog("[tb376fc-autoloop] p2_morph cycle=%u/6 flips=%u\n",
                  static_cast<unsigned>(cyc + 1U), static_cast<unsigned>(curFlips() - m0Flips));
        }
        // Return cleanly to Home Screen after 6th reopen
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 30U, 8U, true);
        sleepInterruptible(800U);
        const uint64_t mDt = (nowMs() > m0Ms) ? (nowMs() - m0Ms) : 1ULL;
        const uint32_t mDf = curFlips() - m0Flips;
        const uint32_t mDl = curLatchUs() - m0Latch;
        IOLog("[tb376fc-touch-bench] p2_morph6 cycles=6 dt_ms=%u flips=%u fps_x10=%u latch_avg_us=%u\n",
              static_cast<unsigned>(mDt), static_cast<unsigned>(mDf),
              static_cast<unsigned>((static_cast<uint64_t>(mDf) * 10000ULL) / mDt),
              static_cast<unsigned>(mDf ? (mDl / mDf) : 0U));

        // Phase 4: 6 Control Center top-right pull-down / swipe-up blur cycles (CABackdropLayer torture)
        IOLog("[tb376fc-autoloop] swipe phase=4_p2_cc_blur_6x\n");
        const uint64_t cc0Ms = nowMs();
        const uint32_t cc0Flips = curFlips();
        const uint32_t cc0Latch = curLatchUs();
        for (uint32_t rep = 0U; rep < 6U; ++rep) {
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            emitLiveOsc(ccX, 20,
                        ccX, static_cast<int32_t>((vpH * 3U) / 5U),
                        ccX, static_cast<int32_t>((vpH * 7U) / 20U),
                        35U, 1U, 30U, 8U, true);
            sleepInterruptible(300U);
            if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 28U, 8U, true);
            sleepInterruptible(550U);
            IOLog("[tb376fc-autoloop] p2_ccblur cycle=%u/6 flips=%u\n",
                  static_cast<unsigned>(rep + 1U), static_cast<unsigned>(curFlips() - cc0Flips));
        }
        const uint64_t ccDt = (nowMs() > cc0Ms) ? (nowMs() - cc0Ms) : 1ULL;
        const uint32_t ccDf = curFlips() - cc0Flips;
        const uint32_t ccDl = curLatchUs() - cc0Latch;
        IOLog("[tb376fc-touch-bench] p2_ccblur6 cycles=6 dt_ms=%u flips=%u fps_x10=%u latch_avg_us=%u\n",
              static_cast<unsigned>(ccDt), static_cast<unsigned>(ccDf),
              static_cast<unsigned>((static_cast<uint64_t>(ccDf) * 10000ULL) / ccDt),
              static_cast<unsigned>(ccDf ? (ccDl / ccDf) : 0U));

        // Phase 5: Home Screen pagination drag + return to Page 1
        IOLog("[tb376fc-autoloop] swipe phase=5_p2_home_drag\n");
        emitLiveOsc(static_cast<int32_t>((vpW * 4U) / 5U), cy,
                    static_cast<int32_t>(vpW / 5U), cy,
                    static_cast<int32_t>((vpW * 4U) / 5U), cy,
                    40U, 2U, 40U, 8U, false);
        sleepInterruptible(350U);
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 30U, 8U, true);
        sleepInterruptible(600U);

        IOLog("[tb376fc-autoloop] swipe DONE profile=%u rpt=%u\n",
              static_cast<unsigned>(profile), static_cast<unsigned>(tb376fc_touch_hid_reports_sent));
        return;
    }

    if (profile == 3U) {
        // ====================================================================
        // Profile 3 (~45-58s): Home Screen Multi-App Launch & Exploration
        //   Systematically taps Dock + Page 1 + Page 2 icon slots to launch
        //   newly unlocked stock iPadOS apps (Calculator, Files, Notes, Clock,
        //   Safari, Photos, Settings, etc.), dwelling 2.5s per launched app
        //   and swiping home cleanly while XNU logs exec/GPU/VFS/crash data.
        // ====================================================================
        IOLog("[tb376fc-autoloop] swipe phase=1_p3_app_explorer\n");
        const uint64_t expStartMs = nowMs();
        const uint32_t expStartFlips = curFlips();
        const uint64_t kMaxExplorerMs = 62000ULL; // keep total profile=3 inside ~45-68s with 1.5s Home settle
        uint32_t totalTapped = 0U;
        uint32_t totalActiveHits = 0U;

        auto probeSlotBatch = [&](const char *zoneName, uint32_t pageId,
                                  const TapCand *slots, size_t count,
                                  uint32_t maxHitsInZone) {
            uint32_t zoneHits = 0U;
            for (size_t i = 0U; i < count; ++i) {
                if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) break;
                if ((nowMs() - expStartMs) >= kMaxExplorerMs) break;
                if (zoneHits >= maxHitsInZone) break;

                const uint32_t fl0 = curFlips();
                const uint32_t pr0 = __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE);
                const uint64_t t0 = nowMs();
                totalTapped++;
                IOLog("[tb376fc-autoloop] p3_tap zone=%s page=%u slot=%u xy=(%d,%d)\n",
                      zoneName, static_cast<unsigned>(pageId), static_cast<unsigned>(i),
                      slots[i].x, slots[i].y);
                emitTap(slots[i].x, slots[i].y);
                // Wait 900ms before measuring df1 (BEFORE any return_home flick) so 10 FPS live Clock icon
                // (~9 flips/900ms) never false-positives, while cold stock-app launches (>=15 flips or prefs hit) trigger cleanly.
                sleepInterruptible(900U);
                const uint32_t df1 = curFlips() - fl0;
                const uint32_t pr1 = __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE);
                if (df1 >= 15U || pr1 > pr0) {
                    // Active app launch detected -> complete full 2.5s dwell and sample dfTot BEFORE return_home flick
                    sleepInterruptible(1600U);
                    const uint32_t dfTot = curFlips() - fl0;
                    const uint32_t dwellMs = static_cast<uint32_t>(nowMs() - t0);
                    zoneHits++;
                    totalActiveHits++;
                    IOLog("[tb376fc-autoloop] p3_app_hit zone=%s page=%u slot=%u xy=(%d,%d) dwell_ms=%u flips=%u\n",
                          zoneName, static_cast<unsigned>(pageId), static_cast<unsigned>(i),
                          slots[i].x, slots[i].y, static_cast<unsigned>(dwellMs),
                          static_cast<unsigned>(dfTot));
                    // Fast bottom-edge flick (22x7ms = 154ms -> high velocity Home dismissal, never Dock hover)
                    // + 1.5s settle so SpringBoard zoom-back finishes cleanly before next tap.
                    emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
                    sleepInterruptible(1500U);
                } else {
                    IOLog("[tb376fc-autoloop] p3_slot_empty zone=%s page=%u slot=%u xy=(%d,%d) flips=%u\n",
                          zoneName, static_cast<unsigned>(pageId), static_cast<unsigned>(i),
                          slots[i].x, slots[i].y, static_cast<unsigned>(df1));
                }
            }
        };

        // 1. Exact 13" (3504x2190 px) 6-icon Dock (nUser=6, nRecent=0, y=2044, stepX=175; App Library at 2298 EXCLUDED!):
        //    [0] Settings, [1] Safari, [2] Files, [3] Notes, [4] Photos, [5] Calculator
        const TapCand kDockSlots[] = {
            { 1206, 2044 }, { 1381, 2044 }, { 1556, 2044 }, { 1731, 2044 }, { 1906, 2044 }, { 2081, 2044 },
        };
        probeSlotBatch("dock", 0U, kDockSlots, sizeof(kDockSlots) / sizeof(kDockSlots[0]), 6U);

        // 2. Exact 13" Home Screen Page 0 6x4 grid (Rows 0..2 = 18 apps; Cols={462,978,1494,2010,2526,3042},
        //    Rows={392,775,1159}, 136x136 icon box;)
        const TapCand kPage1Slots[] = {
            { 462, 392 }, { 978, 392 }, { 1494, 392 }, { 2010, 392 }, { 2526, 392 }, { 3042, 392 },
            { 462, 775 }, { 978, 775 }, { 1494, 775 }, { 2010, 775 }, { 2526, 775 }, { 3042, 775 },
            { 462, 1159 }, { 978, 1159 }, { 1494, 1159 }, { 2010, 1159 }, { 2526, 1159 }, { 3042, 1159 },
        };
        probeSlotBatch("page1", 1U, kPage1Slots, sizeof(kPage1Slots) / sizeof(kPage1Slots[0]), 7U);

        // 3. Swipe left to Home Screen Page 1 and launch additional unlocked stock apps
        if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U && (nowMs() - expStartMs) < kMaxExplorerMs) {
            IOLog("[tb376fc-autoloop] swipe phase=2_p3_page2_turn\n");
            emitDrag(static_cast<int32_t>((vpW * 4U) / 5U), cy,
                     static_cast<int32_t>(vpW / 5U), cy, 35U, 8U, false);
            sleepInterruptible(850U);

            const TapCand kPage2Slots[] = {
                { 462, 392 }, { 978, 392 }, { 1494, 392 }, { 2010, 392 }, { 2526, 392 }, { 3042, 392 },
                { 462, 775 }, { 978, 775 }, { 1494, 775 }, { 2010, 775 }, { 2526, 775 }, { 3042, 775 },
            };
            probeSlotBatch("page2", 2U, kPage2Slots, sizeof(kPage2Slots) / sizeof(kPage2Slots[0]), 4U);

            // Return to Home Screen Page 0 cleanly
            IOLog("[tb376fc-autoloop] swipe phase=3_p3_return_home\n");
            emitDrag(static_cast<int32_t>(vpW / 5U), cy,
                     static_cast<int32_t>((vpW * 4U) / 5U), cy, 35U, 8U, false);
            sleepInterruptible(600U);
            emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 4U), 22U, 7U, true);
            sleepInterruptible(1200U);
        }

        const uint64_t expDt = (nowMs() > expStartMs) ? (nowMs() - expStartMs) : 1ULL;
        const uint32_t expDf = curFlips() - expStartFlips;
        IOLog("[tb376fc-touch-bench] p3_explore tapped=%u active_hits=%u dt_ms=%u flips=%u\n",
              static_cast<unsigned>(totalTapped), static_cast<unsigned>(totalActiveHits),
              static_cast<unsigned>(expDt), static_cast<unsigned>(expDf));
        IOLog("[tb376fc-autoloop] swipe DONE profile=%u rpt=%u\n",
              static_cast<unsigned>(profile), static_cast<unsigned>(tb376fc_touch_hid_reports_sent));
        return;
    }


    // ========================================================================
    // Profile 1 (baseline/baseline compatible baseline):
    //   Phase 1: Settings App cold/warm -> Phase 2: Home drag ->
    //   Phase 3: Spotlight blur -> Phase 4: Control Center blur
    // ========================================================================
    IOLog("[tb376fc-autoloop] swipe phase=1_settings_app\n");
    int32_t hitX = -1, hitY = -1;
    uint64_t hitTapMs = 0ULL, hitLaunchMs = 0ULL;
    const uint32_t preLaunch = __atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE);
    for (size_t ci = 0U; ci < (sizeof(kSettingsCands) / sizeof(kSettingsCands[0])); ++ci) {
        IOLog("[tb376fc-autoloop] tap #%u xy=(%d,%d)\n",
              static_cast<unsigned>(ci), kSettingsCands[ci].x, kSettingsCands[ci].y);
        const uint64_t tapMs = nowMs();
        emitTap(kSettingsCands[ci].x, kSettingsCands[ci].y);
        bool launched = false;
        for (uint32_t w = 0U; w < 18U; ++w) {
            IOSleep(50U);
            if (__atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE) > preLaunch) {
                launched = true;
                hitLaunchMs = nowMs();
                break;
            }
        }
        if (launched) {
            hitX = kSettingsCands[ci].x;
            hitY = kSettingsCands[ci].y;
            hitTapMs = tapMs;
            IOLog("[tb376fc-autoloop] Settings HIT cand=%u xy=(%d,%d)\n",
                  static_cast<unsigned>(ci), hitX, hitY);
            IOLog("[tb376fc-settings-bench] cold_launch hit_xy=(%d,%d) launch_ms=%u pre_flips=%u\n",
                  hitX, hitY, static_cast<unsigned>(hitLaunchMs - hitTapMs),
                  static_cast<unsigned>(curFlips()));
            break;
        }
    }
    if (hitX < 0) {
        IOLog("[tb376fc-autoloop] Settings NOT FOUND via grid candidates (pre=%u cur=%u)\n",
              static_cast<unsigned>(preLaunch),
              static_cast<unsigned>(__atomic_load_n(&tb376fc_prefs_launched, __ATOMIC_ACQUIRE)));
    } else {
        IOSleep(1800U);
        IOLog("[tb376fc-autoloop] Settings SCROLL #1 (cold)\n");
        const uint64_t c0Ms = nowMs();
        const uint32_t c0Flips = curFlips(), c0Latch = curLatchUs();
        emitLiveOsc(420, 1550, 420, 650, 420, 1550, 40U, 2U, 40U, 8U, false);
        IOSleep(250U);
        emitTap(420, 1280);
        IOSleep(500U);
        emitLiveOsc(2100, 1650, 2100, 600, 2100, 1650, 40U, 3U, 40U, 8U, false);
        const uint64_t cDt = (nowMs() > c0Ms) ? (nowMs() - c0Ms) : 1ULL;
        const uint32_t cDf = curFlips() - c0Flips;
        const uint32_t cDl = curLatchUs() - c0Latch;
        IOLog("[tb376fc-settings-bench] cold_scroll dt_ms=%u flips=%u fps_x10=%u latch_avg_us=%u\n",
              static_cast<unsigned>(cDt), static_cast<unsigned>(cDf),
              static_cast<unsigned>((static_cast<uint64_t>(cDf) * 10000ULL) / cDt),
              static_cast<unsigned>(cDf ? (cDl / cDf) : 0U));
        IOSleep(350U);
        IOLog("[tb376fc-autoloop] Settings CLOSE #1\n");
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 35U, 8U, true);
        IOSleep(1400U);
        IOLog("[tb376fc-autoloop] Settings REOPEN #2 xy=(%d,%d)\n", hitX, hitY);
        emitTap(hitX, hitY);
        IOSleep(1400U);
        const uint64_t w0Ms = nowMs();
        const uint32_t w0Flips = curFlips(), w0Latch = curLatchUs();
        emitLiveOsc(420, 1550, 420, 650, 420, 1550, 40U, 3U, 40U, 8U, false);
        const uint64_t wDt = (nowMs() > w0Ms) ? (nowMs() - w0Ms) : 1ULL;
        const uint32_t wDf = curFlips() - w0Flips;
        const uint32_t wDl = curLatchUs() - w0Latch;
        IOLog("[tb376fc-settings-bench] warm_scroll dt_ms=%u flips=%u fps_x10=%u latch_avg_us=%u\n",
              static_cast<unsigned>(wDt), static_cast<unsigned>(wDf),
              static_cast<unsigned>((static_cast<uint64_t>(wDf) * 10000ULL) / wDt),
              static_cast<unsigned>(wDf ? (wDl / wDf) : 0U));
        IOSleep(350U);
        IOLog("[tb376fc-autoloop] Settings CLOSE #2\n");
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 35U, 8U, true);
        IOSleep(1000U);
    }
    // Phase 2: Home Screen horizontal pagination drags (~11s @ 125 Hz)
    IOLog("[tb376fc-autoloop] swipe phase=2_home_drag\n");
    emitLiveOsc(static_cast<int32_t>((vpW * 4U) / 5U), cy,
                static_cast<int32_t>(vpW / 5U), cy,
                static_cast<int32_t>((vpW * 4U) / 5U), cy,
                50U, 4U, 50U, 8U, false);
    IOSleep(400U);
    emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 30U, 8U, true);
    IOSleep(600U);
    // Phase 3: Spotlight pull-down heavy Liquid Glass real-time blur (~12s @ 125 Hz)
    IOLog("[tb376fc-autoloop] swipe phase=3_spotlight_blur\n");
    for (uint32_t rep = 0U; rep < 2U; ++rep) {
        emitLiveOsc(cx, static_cast<int32_t>(vpH / 3U),
                    cx, static_cast<int32_t>((vpH * 3U) / 4U),
                    cx, static_cast<int32_t>((vpH * 9U) / 20U),
                    55U, 4U, 50U, 8U, false);
        IOSleep(350U);
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 30U, 8U, true);
        IOSleep(600U);
    }
    // Phase 4: Control Center top-right pull-down heavy Liquid Glass real-time blur (~12s @ 125 Hz)
    IOLog("[tb376fc-autoloop] swipe phase=4_control_center_blur\n");
    for (uint32_t rep = 0U; rep < 2U; ++rep) {
        emitLiveOsc(ccX, 20,
                    ccX, static_cast<int32_t>((vpH * 3U) / 5U),
                    ccX, static_cast<int32_t>((vpH * 7U) / 20U),
                    55U, 4U, 50U, 8U, true);
        IOSleep(350U);
        emitDrag(cx, botY, cx, static_cast<int32_t>(vpH / 3U), 30U, 8U, true);
        IOSleep(600U);
    }
    IOLog("[tb376fc-autoloop] swipe DONE profile=%u rpt=%u\n",
          static_cast<unsigned>(profile), static_cast<unsigned>(tb376fc_touch_hid_reports_sent));
}

void Tb376fcNovatekTouchService::pollLoop() {
    uint64_t irqInOutPhys = 0ULL;
    const bool haveIrqPhys =
        !simMode_ &&
        (tb376fcTouchTlmmGpioPhysAddr(TB376FC_TOUCH_IRQ_GPIO, TB376FC_TLMM_REG_IN_OUT, &irqInOutPhys) ==
         TB376FC_TOUCH_OK);
    uint32_t prevIrqLevel = (touchIrqPol_ == 0U) ? 1U : 0U;
    if (haveIrqPhys) {
        uint32_t val = 0U;
        if (xnuTlmmRead32(&hw_, irqInOutPhys, &val) == 0) {
            prevIrqLevel = (val & TB376FC_TLMM_IN_BIT) ? 1U : 0U;
        }
        if (touchFast_ && touchIrqGate_ != 0U) {
            if (pollActiveLock_) IOLockLock(pollActiveLock_);
            Tb376fcTddiHwOps latchOps = buildTddiHwOps();
            uint32_t armedCfg = 0U;
            if (tb376fcTddiArmGpio176ActiveLatch(&latchOps, &armedCfg) == TB376FC_TDDI_OK) {
                activeIrqLatchArmed_ = true;
            }
            if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
        }
    }

    auto elapsedUs = [](uint64_t fromTicks, uint64_t toTicks) -> uint64_t {
        if (toTicks <= fromTicks) return 0ULL;
        uint64_t ns = 0ULL;
        absolutetime_to_nanoseconds(toTicks - fromTicks, &ns);
        return ns / 1000ULL;
    };
    uint64_t lastReadTicks = mach_absolute_time();
    uint64_t lastActiveTicks = 0ULL;
    uint32_t irqStuckIdleCount = 0U;
    uint32_t msSinceRead = 0U;
    uint32_t msSinceHidSync = 0U;
    uint32_t msSinceHb = 0U;
    uint32_t totalMs = 0U;
    while (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
        const bool dispLiveAwake = touchIsDisplayLiveAwake();
        const bool dispSleepPending =
            (__atomic_load_n(&tddiDispSleepPending_, __ATOMIC_ACQUIRE) != 0U);
        const bool lpwgEnabled = (tddiLpwg_.mode != TB376FC_TDDI_LPWG_MODE_OFF);
        const bool coverClosed = isSmartCoverClosed();
        const uint64_t loopNowNs = touchNowNs();
        const uint64_t loopNowMs = loopNowNs / 1000000ULL;
        tb376fcTapWakeSyncPower(&tapWake_, dispLiveAwake && !dispSleepPending, loopNowMs);
        if (dispLiveAwake && !dispSleepPending && !stylusWasPanelPowered_ && stylusCfg_.enabled != 0U &&
            (lastStylusInitMs_ == 0ULL || loopNowMs < lastStylusInitMs_ ||
             (loopNowMs - lastStylusInitMs_) >= 250ULL)) {
            stylusReinitPending_ = true;
            // Only resend 7E/01 on resume if pen is actually docked; NT36536 FW defaults undocked
            // after 7B/01 + 7B/04/02, so re-sending 7E/00 on resume causes spurious 20ms ack timeout!
            if (stylusDock_.armed != 0U && stylusDock_.stableDocked != 0U) {
                stylusDockCmdPending_ = true;
            }
        }
        stylusWasPanelPowered_ = (dispLiveAwake && !dispSleepPending);

        // TDDI LPWG/DeepSleep pre-sleep check: snapshot tddiLpwg_ under pollActiveLock_.
        uint8_t tddiStateSnap = TB376FC_TDDI_STATE_ACTIVE;
        bool tddiSpiSilencedSnap = false;
        uint32_t tddiSleepPollMsSnap = TB376FC_TDDI_DEEP_SLEEP_POLL_MS;
        if (lpwgEnabled && !simMode_) {
            if (pollActiveLock_) IOLockLock(pollActiveLock_);
            tddiStateSnap = tddiLpwg_.state;
            tddiSpiSilencedSnap = tb376fcTddiIsSpiSilenced(&tddiLpwg_);
            tddiSleepPollMsSnap = tb376fcTddiSleepPollMs(
                &tddiLpwg_, coverClosed, tapWake_.mode != TB376FC_TAP_WAKE_OFF);
            if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
        }
        if (lpwgEnabled && !simMode_ && !dispLiveAwake &&
            tddiStateSnap == TB376FC_TDDI_STATE_ACTIVE) {
            enterTddiLpwgSleep("poll");
            if (pollActiveLock_) IOLockLock(pollActiveLock_);
            tddiStateSnap = tddiLpwg_.state;
            tddiSpiSilencedSnap = tb376fcTddiIsSpiSilenced(&tddiLpwg_);
            tddiSleepPollMsSnap = tb376fcTddiSleepPollMs(
                &tddiLpwg_, coverClosed, tapWake_.mode != TB376FC_TAP_WAKE_OFF);
            if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
        }

        const bool stylusFast =
            (stylusCfg_.enabled != 0U) &&
            ((stylusState_.inRange != 0U) ||
             (stylusBtn_.bleSqueezeActive != 0U) ||
             (__atomic_load_n(&gTb376fcStylusBlePendingMask, __ATOMIC_ACQUIRE) != 0U));

        uint32_t sleepMs = 4U;
        bool useInterruptibleSleep = false;
        if (simMode_) {
            sleepMs = 20U;
        } else if (lpwgEnabled && (!dispLiveAwake || dispSleepPending || tddiSpiSilencedSnap)) {
            sleepMs = tddiSleepPollMsSnap;
            useInterruptibleSleep = true;
        } else if (!dispLiveAwake) {
            if (tapWake_.mode != TB376FC_TAP_WAKE_OFF && !coverClosed) {
                sleepMs = (tapWake_.tapActive != 0U) ? 4U : 24U;
            } else {
                sleepMs = TB376FC_TDDI_DEEP_SLEEP_POLL_MS;
                useInterruptibleSleep = true;
            }
        } else if (touchFast_) {
            const bool activeInput = (lastContactCount_ > 0U || stylusFast);
            const bool inCooldown = !activeInput && lastActiveTicks != 0ULL &&
                                    elapsedUs(lastActiveTicks, mach_absolute_time()) < 1500000ULL;
            tb376fcTddiComputeActiveCadence(
                touchActiveMs_, activeInput, inCooldown,
                (touchIrqGate_ != 0U && activeIrqLatchArmed_),
                activeIrqLatchProven_, &sleepMs, nullptr);
        }
        uint32_t dt = sleepMs;
        if (useInterruptibleSleep) {
            const bool needBootSync =
                ((!hidStackLogged_ || (!sdimSynced_ && sdimSwapArg_ != 0U) || !displayUuidSet_) &&
                 totalMs <= 45000U) ||
                (stylusDev_ != nullptr && !stylusDev_->isFullyReady());
            const bool hasPanelSym = (&tb376fc_display_panel_powered != nullptr);
            const bool sleepIndef = tb376fcTddiShouldSleepIndefinitely(
                lpwgEnabled, tddiStateSnap, tapWake_.mode != TB376FC_TAP_WAKE_OFF,
                hasPanelSym, dispLiveAwake, needBootSync);
            const uint64_t sleepStartMs = touchNowMs();
            sleepInterruptibleMs(sleepMs, sleepIndef);
            const uint64_t sleepEndMs = touchNowMs();
            const uint64_t actualMs = (sleepEndMs >= sleepStartMs) ? (sleepEndMs - sleepStartMs) : 0ULL;
            dt = (actualMs == 0ULL) ? 1U : ((actualMs > sleepMs) ? sleepMs : static_cast<uint32_t>(actualMs));
        } else {
            IOSleep(sleepMs);
        }
        if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) {
            break;
        }
        msSinceRead += dt;
        msSinceHidSync += dt;
        msSinceHb += dt;
        msSinceDockPoll_ += dt;
        totalMs += dt;
        if (homeCooldownMs_ >= dt) {
            homeCooldownMs_ -= dt;
        } else {
            homeCooldownMs_ = 0U;
        }

        const bool needStylusSync = (stylusDev_ != nullptr && !stylusDev_->isFullyReady());
        const bool needBaseSync = (!hidStackLogged_ || (!sdimSynced_ && sdimSwapArg_ != 0U) || !displayUuidSet_);
        const uint32_t syncPeriodMs = (totalMs <= 45000U) ? 250U : 1000U;
        if (((needBaseSync && totalMs <= 45000U) || needStylusSync) &&
            msSinceHidSync >= syncPeriodMs) {
            msSinceHidSync = 0U;
            syncDisplayUuidAndHidStack(false, totalMs / 1000U);
        } else if (simMode_ && msSinceHidSync >= 500U) {
            msSinceHidSync = 0U;
            syncDisplayUuidAndHidStack(false, totalMs / 1000U);
        }
        if (simMode_ && !simInjected_ &&
            (!edgeWrapEnabled_ || tb376fc_edge_wrapper_installed != 0U) && totalMs >= 1000U) {
            simInjected_ = true;
            runQemuSyntheticTouchSuite();
            syncDisplayUuidAndHidStack(true, totalMs / 1000U);
        }
        const uint32_t curFbTx = (&native_legacy_transfer_calls != nullptr) ? native_legacy_transfer_calls : 0U;
        const uint32_t allowPhase = tb376fc_sim_allow_phase1;
        if (simMode_ && simInjected_ && tb376fc_uc_count > 0U) {
            if (allowPhase > simPhase_) {
                simPhase_ = allowPhase;
                runQemuSyntheticTouchSuite();
                syncDisplayUuidAndHidStack(true, totalMs / 1000U);
                tb376fc_sim_phase = simPhase_;
            } else if (simPhase_ == 0U && curFbTx > 0U) {
                simCountdownMs_ += dt;
                if (simCountdownMs_ >= 60000U) {
                    simPhase_ = 1U;
                    runQemuSyntheticTouchSuite();
                    syncDisplayUuidAndHidStack(true, totalMs / 1000U);
                    tb376fc_sim_phase = 1U;
                }
            }
        }
        if (diagVerbose_ && hbCount_ < 12U && msSinceHb >= 15000U) {
            msSinceHb = 0U;
            hbCount_++;
            syncDisplayUuidAndHidStack(true, totalMs / 1000U);
        }
        if (simMode_) {
            continue;
        }
        const uint32_t swipeReq = __atomic_exchange_n(&tb376fc_usb_swipe_req, 0U, __ATOMIC_ACQ_REL);
        if (swipeReq != 0U) {
            runAutoloopSwipeSuite(swipeReq);
            __atomic_add_fetch(&tb376fc_usb_swipe_done, 1U, __ATOMIC_RELEASE);
            msSinceRead = 0U;
            lastReadTicks = mach_absolute_time();
            continue;
        }
        if (mtSelfTestArg_ != 0U && !mtSelfTestRan_ && touchIsDisplayLiveAwake() &&
            tb376fc_edge_wrapper_installed != 0U && tb376fc_uc_count > 0U && totalMs >= 5000U) {
            mtSelfTestRan_ = true;
            if (pollActiveLock_) IOLockLock(pollActiveLock_);
            runMultiTouchLiveSelfTest();
            if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
            msSinceRead = 0U;
            lastReadTicks = mach_absolute_time();
            continue;
        }

        // Read-only 3-Hall magnetic pen-dock check (GPIO 157/78/129 active-LOW, 50 ms debounce).
        if (stylusCfg_.enabled != 0U && msSinceDockPoll_ >= 24U) {
            msSinceDockPoll_ = 0U;
            pollStylusDockHalls(touchNowMs());
        }

        // NT36536 TDDI LPWG ({0x50,0x13}) / Deep Sleep ({0x50,0x11}) + GPIO 176 wake.
        // Strictly silences periodic SPI polling while asleep; when tb376fc-touch-lpwg=0, falls through to legacy polling.
        if (lpwgEnabled) {
            const bool nowPowered = isDisplayPanelPowered();
            const bool nowDcsAsleep = isDisplayDcsAsleep();
            const bool nowDsiUlps = isDisplayDsiUlps();
            const bool nowLiveAwake = tb376fcTddiIsDisplayLiveAwake(nowPowered, nowDcsAsleep, nowDsiUlps);
            const bool nowDispSleepPending =
                (__atomic_load_n(&tddiDispSleepPending_, __ATOMIC_ACQUIRE) != 0U);
            uint8_t curTddiState = TB376FC_TDDI_STATE_ACTIVE;
            if (pollActiveLock_) IOLockLock(pollActiveLock_);
            curTddiState = tddiLpwg_.state;
            if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
            if (!nowLiveAwake || nowDispSleepPending) {
                if (!nowLiveAwake && curTddiState == TB376FC_TDDI_STATE_ACTIVE) {
                    enterTddiLpwgSleep("poll");
                }
                tb376fc_touch_sleep_suppressed = tb376fc_touch_sleep_suppressed + 1U;
                msSinceRead = 0U;
                if (pollActiveLock_) IOLockLock(pollActiveLock_);
                if (tb376fcTddiIsSpiSilenced(&tddiLpwg_)) {
                    Tb376fcTddiHwOps ops = buildTddiHwOps();
                    const uint8_t irqActLvl = (touchIrqPol_ == 0U) ? 0U : 1U;
                    const uint64_t lpwgNowMs = touchNowMs();
                    const bool covClosed = isSmartCoverClosed();
                    const bool wakeHoldoff = isTouchWakeHoldoffActive(covClosed, lpwgNowMs);
                    bool woke = false;
                    uint8_t gid = 0U;
                    (void)tb376fcTddiStepAsleepEx(
                        &tddiLpwg_, &ops, covClosed, wakeHoldoff, nowDcsAsleep || nowDsiUlps,
                        irqActLvl, lpwgNowMs, &woke, &gid);
                    __atomic_store_n(&tb376fc_touch_lpwg_spi_silenced,
                                     tddiLpwg_.spiSilencedTicks, __ATOMIC_RELEASE);
                    __atomic_store_n(&tb376fc_touch_lpwg_gpio176_irqs,
                                     tddiLpwg_.gpio176IrqCount, __ATOMIC_RELEASE);
                    if (woke) {
                        const uint32_t wakes = __atomic_add_fetch(&tb376fc_touch_tap_wakes, 1U, __ATOMIC_RELAXED);
                        IOLog("[tb376fc-touch-lpwg] gpio176 tap-wake gid=0x%02x wakes=%u irqs=%u sil=%u\n",
                              static_cast<unsigned>(gid),
                              static_cast<unsigned>(wakes),
                              static_cast<unsigned>(tddiLpwg_.gpio176IrqCount),
                              static_cast<unsigned>(tddiLpwg_.spiSilencedTicks));
                    }
                }
                if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
                continue;
            }
            if (curTddiState != TB376FC_TDDI_STATE_ACTIVE) {
                bool didWake = false;
                if (pollActiveLock_) IOLockLock(pollActiveLock_);
                const bool lockedPowered = isDisplayPanelPowered();
                const bool lockedDcsAsleep = isDisplayDcsAsleep();
                const bool lockedDsiUlps = isDisplayDsiUlps();
                const bool lockedDispSleepPending =
                    (__atomic_load_n(&tddiDispSleepPending_, __ATOMIC_ACQUIRE) != 0U);
                const bool lockedDispWakeReq =
                    (__atomic_load_n(&tddiWakeRequested_, __ATOMIC_ACQUIRE) != 0U);
                if (tb376fcTddiShouldPollWake(&tddiLpwg_, lockedPowered, lockedDcsAsleep,
                                              lockedDsiUlps, lockedDispSleepPending,
                                              lockedDispWakeReq)) {
                    const uint32_t dispWake =
                        __atomic_exchange_n(&tddiWakeRequested_, 0U, __ATOMIC_ACQ_REL);
                    exitTddiLpwgSleepLocked(dispWake ? "disp" : "poll");
                    if (haveIrqPhys && touchFast_ && touchIrqGate_ != 0U) {
                        Tb376fcTddiHwOps latchOps = buildTddiHwOps();
                        if (tb376fcTddiArmGpio176ActiveLatch(&latchOps, nullptr) == TB376FC_TDDI_OK) {
                            activeIrqLatchArmed_ = true;
                            activeIrqLatchStuck_ = 0U;
                        }
                    }
                    didWake = true;
                } else if (tddiLpwg_.state != TB376FC_TDDI_STATE_ACTIVE) {
                    if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
                    msSinceRead = 0U;
                    continue;
                }
                if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
                if (didWake) {
                    if (haveIrqPhys) {
                        uint32_t val = 0U;
                        if (xnuTlmmRead32(&hw_, irqInOutPhys, &val) == 0) {
                            prevIrqLevel = (val & TB376FC_TLMM_IN_BIT) ? 1U : 0U;
                        }
                    }
                    lastReadTicks = mach_absolute_time();
                    msSinceRead = 0U;
                    irqStuckIdleCount = 0U;
                }
            }
        } else if (!touchIsDisplayLiveAwake()) {
            // Non-LPWG reset-to-sleep fallback (tb376fc-touch-lpwg=0)
            cancelContactsForSleepLocked(false);
            tb376fc_touch_sleep_suppressed = tb376fc_touch_sleep_suppressed + 1U;
            msSinceRead = 0U;

            const uint64_t nowMs = touchNowMs();
            const bool covClosed = isSmartCoverClosed();
            const bool wakeHoldoff = isTouchWakeHoldoffActive(covClosed, nowMs);
            tb376fcTapWakeSyncPower(&tapWake_, false, nowMs);
            if (tapWake_.mode != TB376FC_TAP_WAKE_OFF && !covClosed && !wakeHoldoff &&
                nowMs >= tapWake_.panelOffSinceMs + TB376FC_TAP_WAKE_POST_SLEEP_GUARD_MS) {
                /* NT36536 GPIO 176 is a sub-ms falling-edge pulse (0x2008), NOT a latched level:
                 * poll SPI directly at 16ms idle / 4ms during active tap (identical to screen-ON pollPeriodUs).
                 * When Smart Cover is CLOSED, this block is skipped (0 SPI traffic, strict cover interlock). */
                (void)pollActiveEventOnce();
            } else {
                tapWake_.tapActive = 0U;
                tapWake_.waitSecondTap = 0U;
            }
            continue;
        }

        if (pollActiveLock_) IOLockLock(pollActiveLock_);
        if (lpwgEnabled && (!touchIsDisplayLiveAwake() ||
                            __atomic_load_n(&tddiDispSleepPending_, __ATOMIC_ACQUIRE) != 0U ||
                            tb376fcTddiIsSpiSilenced(&tddiLpwg_))) {
            if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
            continue;
        }
        if (stylusCfg_.enabled != 0U) {
            if (stylusReinitPending_ && spiReady_) {
                stylusReinitPending_ = false;
                sendStylusInitCommands("resume", false);
            }
            const uint64_t drainTicks = mach_absolute_time();
            const uint64_t drainNs = touchNowNs();
            const uint64_t drainMs = drainNs / 1000000ULL;
            if (tb376fcStylusShouldDispatchDockSpi(
                    stylusDockCmdPending_ ? 1U : 0U,
                    stylusDock_.armed,
                    spiReady_ ? 1U : 0U,
                    touchIsDisplayLiveAwake() ? 1U : 0U,
                    (__atomic_load_n(&tddiDispSleepPending_, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U,
                    tb376fcTddiIsSpiSilenced(&tddiLpwg_) ? 1U : 0U,
                    stylusReinitPending_ ? 1U : 0U,
                    drainMs,
                    lastStylusInitMs_) != 0U) {
                stylusDockCmdPending_ = false;
                sendStylusDockCommand(stylusDock_.stableDocked);
            }
            drainStylusBleAndTimers(drainMs, drainTicks, drainNs);
        }

        uint32_t level = (touchIrqPol_ == 0U) ? 1U : 0U;
        if (haveIrqPhys) {
            uint32_t val = 0U;
            if (xnuTlmmRead32(&hw_, irqInOutPhys, &val) == 0) {
                level = (val & TB376FC_TLMM_IN_BIT) ? 1U : 0U;
            }
        }
        if (touchFast_) {
            bool latchEdge = false;
            if (haveIrqPhys && activeIrqLatchArmed_) {
                uint32_t intrSt = 0U;
                if (xnuTlmmRead32(&hw_, TB376FC_TDDI_GPIO176_INTR_ST_PA, &intrSt) == 0 &&
                    (intrSt & TB376FC_TDDI_TLMM_INTR_STATUS_BIT) != 0U) {
                    (void)xnuTlmmWrite32(&hw_, TB376FC_TDDI_GPIO176_INTR_ST_PA,
                                         TB376FC_TDDI_TLMM_INTR_STATUS_W0C_VAL);
                    latchEdge = true;
                }
            }
            const uint32_t activeLevel = (touchIrqPol_ == 0U) ? 0U : 1U;
            const bool levelActive = haveIrqPhys && (level == activeLevel);
            const bool edgeActive = levelActive && (prevIrqLevel != activeLevel);
            prevIrqLevel = level;
            if (!levelActive) irqStuckIdleCount = 0U;
            if (!latchEdge && !levelActive) activeIrqLatchStuck_ = 0U;
            const bool latchAllowed = latchEdge && (activeIrqLatchStuck_ < 8U);
            const bool irqTriggered = latchAllowed || edgeActive || (levelActive && irqStuckIdleCount < 8U);
            const uint64_t nowTicks = mach_absolute_time();
            const bool activeInput = (lastContactCount_ > 0U || stylusFast);
            const bool inCooldown = !activeInput && lastActiveTicks != 0ULL &&
                                    elapsedUs(lastActiveTicks, nowTicks) < 1500000ULL;
            uint64_t pollPeriodUs = TB376FC_TOUCH_LEGACY_IDLE_US;
            tb376fcTddiComputeActiveCadence(
                touchActiveMs_, activeInput, inCooldown,
                (touchIrqGate_ != 0U && activeIrqLatchArmed_),
                activeIrqLatchProven_, nullptr, &pollPeriodUs);
            if (irqTriggered || elapsedUs(lastReadTicks, nowTicks) >= pollPeriodUs) {
                if (irqTriggered) tb376fc_touch_irq_hits = tb376fc_touch_irq_hits + 1U;
                lastReadTicks = nowTicks;
                msSinceRead = 0U;
                const uint32_t okBefore = tb376fc_touch_frames_ok;
                (void)pollActiveEventOnce();
                if (tb376fc_touch_frames_ok > okBefore) {
                    irqStuckIdleCount = 0U;
                    activeIrqLatchStuck_ = 0U;
                    if (latchEdge) {
                        activeIrqLatchProven_ = true;
                    }
                    if (lastContactCount_ > 0U || stylusState_.inRange != 0U) {
                        lastActiveTicks = nowTicks;
                    }
                } else {
                    if (latchEdge) {
                        if (activeIrqLatchStuck_ < 8U) {
                            activeIrqLatchStuck_++;
                            if (activeIrqLatchStuck_ == 8U) {
                                activeIrqLatchProven_ = false;
                                tb376fc_touch_stuck_guards = tb376fc_touch_stuck_guards + 1U;
                            }
                        }
                    }
                    if (levelActive) {
                        if (irqStuckIdleCount < 8U) {
                            irqStuckIdleCount++;
                            if (irqStuckIdleCount == 8U) {
                                tb376fc_touch_stuck_guards = tb376fc_touch_stuck_guards + 1U;
                            }
                        }
                    }
                }
            }
        } else {
            const bool irqTriggered = (level == 1U && (prevIrqLevel == 0U || lastActiveFingerCount_ > 0U || stylusFast));
            prevIrqLevel = level;
            const uint32_t pollPeriodMs = (lastContactCount_ > 0U || stylusFast) ? 8U : 24U;
            if (irqTriggered || msSinceRead >= pollPeriodMs) {
                msSinceRead = 0U;
                (void)pollActiveEventOnce();
            }
        }
        if (pollActiveLock_) IOLockUnlock(pollActiveLock_);
    }
}

void Tb376fcNovatekTouchService::pollThreadEntry(void *arg, wait_result_t waitResult) {
    (void)waitResult;
    Tb376fcNovatekTouchService *self = static_cast<Tb376fcNovatekTouchService *>(arg);
    if (self) {
        self->pollLoop();
        __atomic_store_n(&self->pollThreadExited_, 1U, __ATOMIC_RELEASE);
        self->release();
    }
    thread_terminate(current_thread());
}
#endif  // TB376FC_WITH_ORIGINAL_HID_ABI

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
static Tb376fcNovatekTouchService *gTouchService = nullptr;
static uint32_t gTouchStartOnce = 0U;
static IOLock *gTouchLifeLock = nullptr;
static uint32_t gTouchLifeLockInit = 0U;

static IOLock *ensureTouchLifeLock() {
    if (__atomic_load_n(&gTouchLifeLockInit, __ATOMIC_ACQUIRE) == 2U) {
        return gTouchLifeLock;
    }
    uint32_t expected = 0U;
    if (__atomic_compare_exchange_n(&gTouchLifeLockInit, &expected, 1U, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        gTouchLifeLock = IOLockAlloc();
        __atomic_store_n(&gTouchLifeLockInit, (gTouchLifeLock != nullptr) ? 2U : 0U, __ATOMIC_RELEASE);
        return gTouchLifeLock;
    }
    while (__atomic_load_n(&gTouchLifeLockInit, __ATOMIC_ACQUIRE) == 1U) {
        IOSleep(1U);
    }
    return gTouchLifeLock;
}

static Tb376fcNovatekTouchService *acquireTouchService() {
    IOLock *lk = ensureTouchLifeLock();
    if (!lk) {
        return nullptr;
    }
    IOLockLock(lk);
    Tb376fcNovatekTouchService *svc = __atomic_load_n(&gTouchService, __ATOMIC_ACQUIRE);
    if (svc && !svc->tryBeginExternalCall()) {
        svc = nullptr;
    }
    IOLockUnlock(lk);
    return svc;
}

static void releaseTouchService(Tb376fcNovatekTouchService *svc) {
    if (!svc) {
        return;
    }
    IOLock *lk = ensureTouchLifeLock();
    if (lk) IOLockLock(lk);
    svc->endExternalCall();
    if (lk) IOLockUnlock(lk);
}
#endif

bool Tb376fcNovatekTouchService::start(IOService *provider) {
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    tb376fc_sim_allow_phase1 = 0U;
    tb376fc_sim_phase = 0U;
    int32_t holdArg = 0;
    if (PE_parse_boot_argn("tb376fc-touch-hold", &holdArg, sizeof(holdArg)) && holdArg > 0) {
        diagVerbose_ = true;
    }
    int32_t edgeWrapArg = 1;
    if (PE_parse_boot_argn("tb376fc-touch-edge-wrap", &edgeWrapArg, sizeof(edgeWrapArg))) {
        edgeWrapEnabled_ = (edgeWrapArg > 0);
    }
    uint32_t fastArg = 1U;
    (void)PE_parse_boot_argn("tb376fc-touch-fast", &fastArg, sizeof(fastArg));
    touchFast_ = (fastArg != 0U);
    tb376fc_touch_fast_mode = touchFast_ ? 1U : 0U;
    uint32_t polArg = 0U;
    (void)PE_parse_boot_argn("tb376fc-touch-irq-pol", &polArg, sizeof(polArg));
    touchIrqPol_ = (polArg != 0U) ? 1U : 0U;
    uint32_t actMs = TB376FC_TOUCH_ACTIVE_POLL_DEFAULT_MS;
    (void)PE_parse_boot_argn("tb376fc-touch-active-ms", &actMs, sizeof(actMs));
    if (actMs < 1U) actMs = 1U;
    uint32_t irqGateArg = 1U;
    (void)PE_parse_boot_argn("tb376fc-touch-irq-gate", &irqGateArg, sizeof(irqGateArg));
    touchIrqGate_ = (irqGateArg != 0U) ? 1U : 0U;
    uint32_t tapWakeArg = TB376FC_TAP_WAKE_SINGLE;
    (void)PE_parse_boot_argn("tb376fc-tap-wake", &tapWakeArg, sizeof(tapWakeArg));
    tb376fcTapWakeInit(&tapWake_, tapWakeArg);
    IOLog("[tb376fc-touch] tap-to-wake mode=%u (1=single 2=double 0=off)\n",
          static_cast<unsigned>(tapWake_.mode));
    // NT36536 TDDI LPWG ({0x50,0x13}) / Deep Sleep ({0x50,0x11}) boot-args.
    uint32_t lpwgArg = 0U;
    const bool hasLpwgArg = PE_parse_boot_argn("tb376fc-touch-lpwg", &lpwgArg, sizeof(lpwgArg));
    uint32_t a1TierArg = 0U;
    const bool hasTierArg = PE_parse_boot_argn("tb376fc-a1-tier", &a1TierArg, sizeof(a1TierArg));
    const uint32_t lpwgMode = tb376fcTddiResolveLpwgMode(hasLpwgArg, lpwgArg, hasTierArg, a1TierArg);
    tb376fcTddiLpwgInit(&tddiLpwg_, lpwgMode);
    __atomic_store_n(&tb376fc_touch_lpwg_mode, tddiLpwg_.mode, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_touch_lpwg_state, tddiLpwg_.state, __ATOMIC_RELEASE);
    IOLog("[tb376fc-touch-lpwg] TDDI lpwg=%u (arg=%u/%u tier=%u/%u tap=%u)\n",
          static_cast<unsigned>(tddiLpwg_.mode),
          hasLpwgArg ? 1U : 0U, static_cast<unsigned>(lpwgArg),
          hasTierArg ? 1U : 0U, static_cast<unsigned>(a1TierArg),
          static_cast<unsigned>(tapWake_.mode));
    if (actMs > 8U) actMs = 8U;
    touchActiveMs_ = actMs;
    uint32_t sdimSwap = 1U;
    (void)PE_parse_boot_argn("tb376fc-touch-sdim-swap", &sdimSwap, sizeof(sdimSwap));
    sdimSwapArg_ = (sdimSwap != 0U) ? 1U : 0U;
    uint32_t hfEn = 1U;
    (void)PE_parse_boot_argn("tb376fc-touch-hold-filter", &hfEn, sizeof(hfEn));
    holdFilterEnabled_ = (hfEn != 0U) ? 1U : 0U;
    uint32_t mtTestArg = 0U;
    (void)PE_parse_boot_argn("tb376fc-touch-mt-selftest", &mtTestArg, sizeof(mtTestArg));
    mtSelfTestArg_ = (mtTestArg != 0U) ? 1U : 0U;
    IOLog("[tb376fc-touch] fast=%u irq_pol=%u act_ms=%u irq_gate=%u sdim_swap=%u hold_flt=%u log_max=%u mt_test=%u\n",
          touchFast_ ? 1U : 0U, static_cast<unsigned>(touchIrqPol_), static_cast<unsigned>(touchActiveMs_),
          static_cast<unsigned>(touchIrqGate_),
          static_cast<unsigned>(sdimSwapArg_), static_cast<unsigned>(holdFilterEnabled_),
          static_cast<unsigned>(TB376FC_TOUCH_FILTER_HID_LOG_MAX),
          static_cast<unsigned>(mtSelfTestArg_));

    // Active Stylus (Lenovo AP501U) boot-args (tb376fc-stylus=0 = instant kill-switch).
    stylusCfg_ = tb376fcStylusDefaultConfig();
    uint32_t stylusArg = stylusCfg_.enabled;
    (void)PE_parse_boot_argn("tb376fc-stylus", &stylusArg, sizeof(stylusArg));
    stylusCfg_.enabled = stylusArg;
    uint32_t stylusInitArg = stylusCfg_.initMode;
    (void)PE_parse_boot_argn("tb376fc-stylus-init", &stylusInitArg, sizeof(stylusInitArg));
    stylusCfg_.initMode = stylusInitArg;
    uint32_t stylusPalmArg = stylusCfg_.palmMode;
    (void)PE_parse_boot_argn("tb376fc-stylus-palm", &stylusPalmArg, sizeof(stylusPalmArg));
    stylusCfg_.palmMode = stylusPalmArg;
    uint32_t stylusBtnArg = stylusCfg_.btnMap;
    (void)PE_parse_boot_argn("tb376fc-stylus-btn-map", &stylusBtnArg, sizeof(stylusBtnArg));
    stylusCfg_.btnMap = stylusBtnArg;
    uint32_t stylusFlipArg = stylusCfg_.tiltFlip;
    (void)PE_parse_boot_argn("tb376fc-stylus-tilt-flip", &stylusFlipArg, sizeof(stylusFlipArg));
    stylusCfg_.tiltFlip = stylusFlipArg;
    uint32_t stylusSqArg = stylusCfg_.spiSqueeze;
    (void)PE_parse_boot_argn("tb376fc-stylus-squeeze", &stylusSqArg, sizeof(stylusSqArg));
    stylusCfg_.spiSqueeze = stylusSqArg;
    uint32_t stylusAreaArg = stylusCfg_.palmAreaHard;
    (void)PE_parse_boot_argn("tb376fc-stylus-palm-area", &stylusAreaArg, sizeof(stylusAreaArg));
    stylusCfg_.palmAreaHard = stylusAreaArg;
    uint32_t stylusSAreaArg = stylusCfg_.palmAreaSession;
    (void)PE_parse_boot_argn("tb376fc-stylus-palm-sarea", &stylusSAreaArg, sizeof(stylusSAreaArg));
    stylusCfg_.palmAreaSession = stylusSAreaArg;
    tb376fcStylusSanitizeConfig(&stylusCfg_);
    __atomic_store_n(&tb376fc_stylus_enabled, stylusCfg_.enabled, __ATOMIC_RELEASE);
    IOLog("[tb376fc-stylus] en=%u init=%u palm=%u pa=%u/%u btn=%u flip=%u sq=%u\n",
          static_cast<unsigned>(stylusCfg_.enabled),
          static_cast<unsigned>(stylusCfg_.initMode),
          static_cast<unsigned>(stylusCfg_.palmMode),
          static_cast<unsigned>(stylusCfg_.palmAreaHard),
          static_cast<unsigned>(stylusCfg_.palmAreaSession),
          static_cast<unsigned>(stylusCfg_.btnMap),
          static_cast<unsigned>(stylusCfg_.tiltFlip),
          static_cast<unsigned>(stylusCfg_.spiSqueeze));

    int32_t simArg = 0;
    int32_t touchArg = 0;
    if ((PE_parse_boot_argn("tb376fc-touch-sim", &simArg, sizeof(simArg)) && simArg > 0) ||
        (PE_parse_boot_argn("tb376fc-touch", &touchArg, sizeof(touchArg)) && touchArg == 2)) {
        simMode_ = true;
        diagVerbose_ = true;
    }
    // Silence noisy DEVELOPMENT vm_shared_region unnest printf spam that slows -v GOP console by ~4x.
    if (&shared_region_unnest_logging != nullptr) {
        shared_region_unnest_logging = 0;
    }
    if (!simMode_) {
        if (!bringupActiveHardware()) {
            return false;
        }
    } else {
        IOLog("[tb376fc-touch] sim=1: skipping SM8735 MMIO/SPI bringup for QEMU HID E2E test\n");
    }
    IOLog("[tb376fc-touch] step=30 registerCatalogue(13/4, score=60000) + publishHidProperties(tr=%u, cd=1, ew=%u)\n",
          static_cast<unsigned>(TB376FC_TOUCH_MAX_FINGERS),
          edgeWrapEnabled_ ? 1U : 0U);
    registerNativeTouchScreenEventDriverPersonality();
    publishHidProperties();
    IOLog("[tb376fc-touch] step=31 IOHIDDevice::start\n");
    if (!TB376FC_TOUCH_BASE_CLASS::start(provider)) {
        IOLog("[tb376fc-touch] ERROR: IOHIDDevice::start failed\n");
        cleanupHardware();
        return false;
    }
    publishHidProperties();
    IOLog("[tb376fc-touch] step=32 alloc locks + stylus + kernel_thread_start\n");

    pollActiveLock_ = IOLockAlloc();
    lpwgWaitLock_ = IOLockAlloc();
    if (!pollActiveLock_ || !lpwgWaitLock_) {
        IOLog("[tb376fc-touch] ERROR: failed to allocate pollActiveLock_/lpwgWaitLock_\n");
        stop(provider);
        return false;
    }

    // Path A-Dual: instantiate sibling 0x0D/0x20 Tb376fcStylusHidDevice alongside 0x0D/0x04 Touch.
    if (stylusCfg_.enabled != 0U) {
        publishDeviceTreeApplePencilSupport();
        registerStylusEventDriverPersonality();
        Tb376fcStylusHidDevice *sdev = OSTypeAlloc(Tb376fcStylusHidDevice);
        if (sdev && sdev->init(nullptr)) {
            const uint32_t initRot = queryDisplayRotationCached();
            const uint32_t effRot = (initRot == 0U) ? 270U : initRot;
            // Keep displayUUID unset (nil) on stylus sender so backboardd routes Squeeze (type=5)
            // to UIKitCore's "<main>" generic-gesture destination (UIKitCore 0x1853ac948).
            sdev->publishStylusProperties(nullptr, effRot);
            const bool sAttached = sdev->attach(provider);
            if (sAttached && sdev->start(provider)) {
                sdev->publishStylusProperties(nullptr, effRot);
                stylusDev_ = sdev;
                IOLog("[tb376fc-stylus] Tb376fcStylusHidDevice (0x0D/0x20) started\n");
            } else {
                IOLog("[tb376fc-stylus] WARN: Tb376fcStylusHidDevice start failed (att=%u)\n",
                      sAttached ? 1U : 0U);
                if (sAttached) {
                    sdev->detach(provider);
                }
                // Never call release() on an unstarted retained-ABI IOHIDDevice subclass.
            }
        } else {
            IOLog("[tb376fc-stylus] WARN: failed to alloc/init Tb376fcStylusHidDevice\n");
        }
    }

    __atomic_store_n(&lpwgWaitPending_, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tddiWakeRequested_, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tddiDispSleepPending_, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&stopping_, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&pollThreadExited_, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&activeCallers_, 0U, __ATOMIC_RELEASE);
    retain();
    if (kernel_thread_start(pollThreadEntry, this, &pollThread_) != KERN_SUCCESS) {
        pollThread_ = nullptr;
        __atomic_store_n(&pollThreadExited_, 1U, __ATOMIC_RELEASE);
        release();
        IOLog("[tb376fc-touch] ERROR: kernel_thread_start failed\n");
        stop(provider);
        return false;
    }
    if (IOLock *lk = ensureTouchLifeLock()) {
        IOLockLock(lk);
        __atomic_store_n(&gTouchService, this, __ATOMIC_RELEASE);
        IOLockUnlock(lk);
    } else {
        __atomic_store_n(&gTouchService, this, __ATOMIC_RELEASE);
    }
    registerService();
    if (stylusDev_) {
        stylusDev_->registerService();
        IOLog("[tb376fc-stylus] Tb376fcStylusHidDevice (0x0D/0x20) registered\n");
    }
    IOLog("[tb376fc-touch] step=33 poll thread running\n");
    return true;
#else
    if (!TB376FC_TOUCH_BASE_CLASS::start(provider)) {
        return false;
    }
    lock_ = IOLockAlloc();
    if (!lock_) {
        return false;
    }
    if (!mapMmioWindow(TB376FC_QUPV3_1_WRAPPER_BASE, TB376FC_QUPV3_1_WRAPPER_SIZE, &hw_.wrapper) ||
        !mapMmioWindow(TB376FC_TOUCH_SPI_SE_BASE, TB376FC_TOUCH_SPI_SE_SIZE, &hw_.se) ||
        !mapMmioWindow(TB376FC_TLMM_GPIO_BASE, TB376FC_TLMM_GPIO_WINDOW_SIZE, &hw_.tlmm)) {
        stop(provider);
        return false;
    }
    hwMapped_ = true;
    hw_.allowControllerWrites = true;
    hw_.allowTlmmWrites = false;
    initXnuGeniAndTlmm(&hw_, &spi_, &tlmm_);

    Tb376fcTouchProbeResult probe{};
    const int probeRc = tb376fcTouchRunReadOnlyProbe(
        &spi_, &tlmm_, 1, TB376FC_TOUCH_SPI_DEFAULT_SCLK, &probe);
    recordProbeTelemetry(probe);
    logProbeResult(probe);
    if (probeRc != TB376FC_TOUCH_OK) {
        stop(provider);
        return false;
    }
    spiReady_ = true;
    publishHidProperties();
    registerService();
    return true;
#endif
}

void Tb376fcNovatekTouchService::stop(IOService *provider) {
    spiReady_ = false;
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    if (IOLock *lk = ensureTouchLifeLock()) {
        IOLockLock(lk);
        if (__atomic_load_n(&gTouchService, __ATOMIC_ACQUIRE) == this) {
            __atomic_store_n(&gTouchService, nullptr, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&stopping_, 1U, __ATOMIC_RELEASE);
        IOLockUnlock(lk);
    } else {
        if (__atomic_load_n(&gTouchService, __ATOMIC_ACQUIRE) == this) {
            __atomic_store_n(&gTouchService, nullptr, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&stopping_, 1U, __ATOMIC_RELEASE);
    }
    wakePollWaiter();
    if (pollThread_) {
        while (__atomic_load_n(&pollThreadExited_, __ATOMIC_ACQUIRE) == 0U) {
            wakePollWaiter();
            IOSleep(1U);
        }
        thread_deallocate(pollThread_);
        pollThread_ = nullptr;
    }
    while (__atomic_load_n(&activeCallers_, __ATOMIC_ACQUIRE) != 0U) {
        IOSleep(1U);
    }
    if (pollActiveLock_) {
        // Defense-in-depth drain before tearing down locks/MMIO.
        IOLockLock(pollActiveLock_);
        IOLockUnlock(pollActiveLock_);
    }
    if (stylusDev_) {
        cancelActiveStylusIfNeeded("stop");
        stylusDev_->stop(provider);
        stylusDev_->detach(provider);
        OSSafeReleaseNULL(stylusDev_);
    }
    teardownEventDriverEdgeWrapper();
#endif
    cleanupHardware();
    TB376FC_TOUCH_BASE_CLASS::stop(provider);
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
static void wakeTouchPollIfActive() {
    if (Tb376fcNovatekTouchService *svc = acquireTouchService()) {
        svc->wakePollWaiter();
        releaseTouchService(svc);
    }
}
#endif

void Tb376fcNovatekTouchService::free() {
    TB376FC_TOUCH_BASE_CLASS::free();
}

extern "C" void tb376fc_touch_on_display_sleep(void) {
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    if (Tb376fcNovatekTouchService *svc = acquireTouchService()) {
        svc->onDisplaySleepHook();
        releaseTouchService(svc);
    }
#endif
}

extern "C" void tb376fc_touch_on_display_pre_reset(void) {
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    if (Tb376fcNovatekTouchService *svc = acquireTouchService()) {
        svc->onDisplayPreResetHook();
        releaseTouchService(svc);
    }
#endif
}

extern "C" void tb376fc_touch_on_display_post_reset_fw_load(void) {
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    if (Tb376fcNovatekTouchService *svc = acquireTouchService()) {
        svc->onDisplayPostResetFwLoadHook();
        releaseTouchService(svc);
    }
#endif
}

extern "C" void tb376fc_touch_on_display_wake(void) {
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    if (Tb376fcNovatekTouchService *svc = acquireTouchService()) {
        svc->onDisplayWakeHook();
        releaseTouchService(svc);
    }
    tb376fc_imu_notify_wake();
    tb376fc_hid2_notify_wake();
#endif
}

extern "C" void tb376fc_touch_wake_poll(void) {
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    wakeTouchPollIfActive();
#endif
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
static void holdAfterTouchStartIfRequested(void) {
    int32_t rawHoldSec = 0;
    (void)PE_parse_boot_argn("tb376fc-touch-hold", &rawHoldSec, sizeof(rawHoldSec));
    if (rawHoldSec <= 0) {
        return;
    }
    const uint32_t holdSec = (rawHoldSec > 15) ? 15U : static_cast<uint32_t>(rawHoldSec);
    IOLog("[tb376fc-touch] holding %us before resuming boot...\n", static_cast<unsigned>(holdSec));
    for (uint32_t s = 0U; s < holdSec; ++s) {
        IOSleep(1000U);
    }
    IOLog("[tb376fc-touch] hold complete, resuming boot\n");
}
#endif

extern "C" void tb376fc_novatek_touch_probe(void) {
    uint32_t probeMode = 0U;
    (void)PE_parse_boot_argn("tb376fc-touch-probe", &probeMode, sizeof(probeMode));
    if (probeMode == 0U) {
        return;
    }

    int32_t rawHoldSec = 0;
    (void)PE_parse_boot_argn("tb376fc-touch-probe-hold", &rawHoldSec, sizeof(rawHoldSec));
    uint32_t holdSec = 0U;
    if (rawHoldSec > 0) {
        holdSec = (rawHoldSec > 30) ? 30U : static_cast<uint32_t>(rawHoldSec);
    }

    tb376fc_touch_probe_mode = probeMode;
    XnuTouchHwContext hw{};
    if (!mapMmioWindow(TB376FC_QUPV3_1_WRAPPER_BASE, TB376FC_QUPV3_1_WRAPPER_SIZE, &hw.wrapper) ||
        !mapMmioWindow(TB376FC_TOUCH_SPI_SE_BASE, TB376FC_TOUCH_SPI_SE_SIZE, &hw.se) ||
        !mapMmioWindow(TB376FC_TLMM_GPIO_BASE, TB376FC_TLMM_GPIO_WINDOW_SIZE, &hw.tlmm)) {
        tb376fc_touch_probe_status = TB376FC_TOUCH_ERR_NODEV;
        IOLog("===== [tb376fc-touch] GATE 4A READ-ONLY PROBE =====\n");
        IOLog("[tb376fc-touch] ERROR: failed to map QUPv3_1/SE4/TLMM MMIO windows\n");
        unmapMmioWindow(&hw.tlmm);
        unmapMmioWindow(&hw.se);
        unmapMmioWindow(&hw.wrapper);
        return;
    }

    // Probe mode 2: pure MMIO inspection only (zero GENI/TLMM writes).
    // Probe mode 1: inspect MMIO first; if clocked SPI SE4, run read-only SPI ID/status query (zero TLMM/reset/SPI-write).
    hw.allowControllerWrites = false;
    hw.allowTlmmWrites = false;
    struct geni_spi spi{};
    Tb376fcTouchTlmmOps tlmm{};
    initXnuGeniAndTlmm(&hw, &spi, &tlmm);

    Tb376fcTouchProbeResult res{};
    int rc = tb376fcTouchInspectHardware(&spi, &tlmm, &res);
    if (rc == TB376FC_TOUCH_OK && probeMode == 1U && res.clockEnabled) {
        hw.allowControllerWrites = true;
        spi.se.wr = xnuSeWr;
        rc = tb376fcTouchRunReadOnlyProbe(&spi, &tlmm, 1, TB376FC_TOUCH_SPI_DEFAULT_SCLK, &res);
    }
    hw.allowControllerWrites = false;
    spi.se.wr = nullptr;

    recordProbeTelemetry(res);
    logGate4aProbeBanner(probeMode, holdSec, res);

    if (holdSec > 0U) {
        uint64_t irqInOutPhys = 0ULL;
        const int addrRc = tb376fcTouchTlmmGpioPhysAddr(
            TB376FC_TOUCH_IRQ_GPIO, TB376FC_TLMM_REG_IN_OUT, &irqInOutPhys);
        uint32_t irqTransitions = 0U;
        uint32_t irqLowSamples = 0U;
        uint32_t irqHighSamples = 0U;
        bool havePrev = (res.irqGpio.valid != 0U);
        uint32_t prevLevel = res.irqGpio.inLevel ? 1U : 0U;
        const uint32_t totalSamples = holdSec * 20U;

        IOLog("[tb376fc-touch] holding %us before IOFindBSDRoot (read-only GPIO176 poll; tap screen to test IRQ)...\n",
              static_cast<unsigned>(holdSec));
        for (uint32_t sample = 0U; sample < totalSamples; ++sample) {
            if (addrRc == TB376FC_TOUCH_OK) {
                uint32_t inOutVal = 0U;
                if (xnuTlmmRead32(&hw, irqInOutPhys, &inOutVal) == 0) {
                    const uint32_t level = (inOutVal & TB376FC_TLMM_IN_BIT) ? 1U : 0U;
                    if (level == 0U) {
                        irqLowSamples++;
                    } else {
                        irqHighSamples++;
                    }
                    if (havePrev && level != prevLevel) {
                        irqTransitions++;
                    }
                    prevLevel = level;
                    havePrev = true;
                }
            }
            IOSleep(50U);
        }
        IOLog("[tb376fc-touch] hold complete: irq_transitions=%u low=%u high=%u\n",
              static_cast<unsigned>(irqTransitions),
              static_cast<unsigned>(irqLowSamples),
              static_cast<unsigned>(irqHighSamples));
        IOLog("===== [tb376fc-touch] RESUMING BOOT =====\n");
    }

    unmapMmioWindow(&hw.tlmm);
    unmapMmioWindow(&hw.se);
    unmapMmioWindow(&hw.wrapper);
}

extern "C" void tb376fc_novatek_touch_start(void) {
    uint32_t touchEnable = 0U;
    (void)PE_parse_boot_argn("tb376fc-touch", &touchEnable, sizeof(touchEnable));
    if (touchEnable == 0U) {
        return;
    }
    uint32_t probeMode = 0U;
    (void)PE_parse_boot_argn("tb376fc-touch-probe", &probeMode, sizeof(probeMode));
    if (probeMode != 0U) {
        IOLog("[tb376fc-touch] skipping active start: tb376fc-touch-probe=%u active\n",
              static_cast<unsigned>(probeMode));
        return;
    }

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    if (__atomic_exchange_n(&gTouchStartOnce, 1U, __ATOMIC_ACQ_REL) != 0U || gTouchService != nullptr) {
        return;
    }
    do {
        const uint8_t *fwBlob = tb376fc_novatek_fw_blob;
        const uint64_t fwBytes = (&tb376fc_novatek_fw_bytes != nullptr) ? tb376fc_novatek_fw_bytes : 0ULL;
        if (!fwBlob || fwBytes == 0ULL) {
            IOLog("[tb376fc-touch] ERROR: embedded Novatek firmware missing (bytes=%llu)\n",
                  static_cast<unsigned long long>(fwBytes));
            break;
        }

        Tb376fcNt36536FwInfo fwInfo{};
        const int parseRc = tb376fcNt36536ParseFirmware(fwBlob, static_cast<size_t>(fwBytes), &fwInfo);
        if (parseRc != TB376FC_NT36536_OK) {
            IOLog("[tb376fc-touch] ERROR: invalid Novatek firmware blob (rc=%d bytes=%llu)\n",
                  parseRc, static_cast<unsigned long long>(fwBytes));
            break;
        }
        IOLog("[tb376fc-touch] step=10 firmware parsed ver=0x%02x ilm=%u dlm=%u\n",
              static_cast<unsigned>(fwInfo.fwVer),
              static_cast<unsigned>(fwInfo.ilmLen),
              static_cast<unsigned>(fwInfo.dlmLen));

        IOLog("[tb376fc-touch] step=11 tb376fc_hid_touch_ensure_registered\n");
        if (!tb376fc_hid_touch_ensure_registered()) {
            IOLog("[tb376fc-touch] ERROR: failed to register Tb376fcNovatekTouchService metaclass\n");
            break;
        }

        IOService *root = IOService::getResourceService();
        if (!root) {
            IOLog("[tb376fc-touch] ERROR: IOResources unavailable\n");
            break;
        }

        IOLog("[tb376fc-touch] step=12 alloc/init Tb376fcNovatekTouchService\n");
        Tb376fcNovatekTouchService *svc = OSTypeAlloc(Tb376fcNovatekTouchService);
        if (!svc || !svc->init(nullptr)) {
            IOLog("[tb376fc-touch] ERROR: failed to allocate/init Tb376fcNovatekTouchService\n");
            break;
        }
        svc->setFirmwareInfo(&fwInfo);
        IOLog("[tb376fc-touch] step=13 attach/start Tb376fcNovatekTouchService\n");
        const bool attached = svc->attach(root);
        if (!attached || !svc->start(root)) {
            IOLog("[tb376fc-touch] ERROR: failed to attach/start Tb376fcNovatekTouchService (attached=%d)\n",
                  attached ? 1 : 0);
            if (attached) {
                svc->detach(root);
            }
            // Never call svc->release() on an unstarted retained-ABI IOHIDDevice subclass;
            // ~IOHIDDevice() panics if IOHIDDevice::start() never completed.
            break;
        }
        // Release creator's OSTypeAlloc reference now that attach(root)+start(root) succeeded;
        // the IORegistry parent retains svc until detach/stop.
        svc->release();
    } while (false);
    holdAfterTouchStartIfRequested();
#else
    IOLog("[tb376fc-touch] ERROR: active start requires IOHIDDevice ABI build\n");
#endif
}

#else  // TB376FC_TOUCH_HOST_TEST

extern "C" int tb376fc_novatek_touch_probe_host(
    struct geni_spi *spi,
    const struct Tb376fcTouchTlmmOps *tlmm,
    int runSpiReadXfer,
    unsigned sclkHz,
    struct Tb376fcTouchProbeResult *outResult) {
    if (!spi || !outResult) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    const int rc = tb376fcTouchRunReadOnlyProbe(spi, tlmm, runSpiReadXfer, sclkHz, outResult);
    recordProbeTelemetry(*outResult);
    return rc;
}

extern "C" int tb376fc_novatek_touch_poll_and_publish_host(
    struct geni_spi *spi,
    const struct Tb376fcTouchViewportConfig *cfg,
    struct Tb376fcTouchMappedFrame *outMapped,
    uint8_t *outHidReport,
    size_t hidReportCap,
    size_t *outHidReportLen) {
    if (!spi || !cfg || !outMapped) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    uint8_t frameBuf[TB376FC_NVT_COORD_FRAME_BYTES] = {};
    uint32_t blocked = 0U;
    int rc = tb376fcTouchSpiReadOnlyXfer(
        spi, TB376FC_NVT_REG_EVENT_BUF, frameBuf, sizeof(frameBuf), 1, &blocked);
    if (rc != TB376FC_TOUCH_OK) {
        tb376fc_touch_frames_err++;
        return rc;
    }
    Tb376fcTouchFrame parsed{};
    rc = tb376fcTouchParseFrame(frameBuf, sizeof(frameBuf), &parsed);
    if (rc != TB376FC_TOUCH_OK) {
        tb376fc_touch_frames_err++;
        return rc;
    }
    rc = tb376fcTouchMapFrame(&parsed, cfg, outMapped);
    if (rc != TB376FC_TOUCH_OK) {
        tb376fc_touch_frames_err++;
        return rc;
    }
    tb376fc_touch_frames_ok++;
    publishSeqlockSnapshot(*outMapped);

    if (outHidReport && outHidReportLen) {
        rc = tb376fcTouchBuildHidInputReport(outMapped, outHidReport, hidReportCap, outHidReportLen);
        if (rc != TB376FC_TOUCH_OK) {
            return rc;
        }
        tb376fc_touch_hid_reports_sent++;
    }
    return TB376FC_TOUCH_OK;
}

#endif  // TB376FC_TOUCH_HOST_TEST
