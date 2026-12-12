// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735) XNU SPMI v7.0.2 physical keys
// IOHIDDevice driver and PSCI SMC shutdown/restart integration:
// - Host-testable with -DTB376FC_KEYS_HOST_TEST=1
// - arm64e-apple-ios27.0 XNU wrapper: tb376fc_spmi_keys_probe(), tb376fc_spmi_keys_start(),
//   and late-registered Tb376fcSpmiKeysService (IOHIDDevice subclass).
// - Strictly read-only SPMI access via Core (0x0c400000 RO) + Observer (0x0c440000 OP_EXT_READL only).
// - Strictly NO Consumer Menu (0x0C/0x40) in HID report descriptor (24A446 backboardd safety).

#ifndef TB376FC_KEYS_HOST_TEST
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
#include <cstring>
#endif

#include "Tb376fcSpmiKeys.h"
#include "Tb376fcStandbyTier1.h"
#include "Tb376fcStandbyAudioPower.h"

#ifndef TB376FC_KEYS_HOST_TEST
extern "C" {
extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
extern volatile uint32_t tb376fc_usb_pwrkey_req __attribute__((weak_import));
/* Weak fallback overridden by strong definition in Tb376fcSensorsAndPeripherals */
__attribute__((weak)) int tb376fc_hid2_poll_standby_hall_gpio(void) {
    return 0;
}
}
#endif

#if !defined(TB376FC_KEYS_HOST_TEST) && defined(TB376FC_WITH_ORIGINAL_HID_ABI)
#include "OriginalHidDeviceABI.h"
#define TB376FC_KEYS_BASE_CLASS IOHIDDevice
extern "C" {
extern bool tb376fc_spmi_keys_ensure_registered(void);
}
#elif !defined(TB376FC_KEYS_HOST_TEST)
#define TB376FC_KEYS_BASE_CLASS IOService
#endif

// Observable telemetry globals and read-only HID Consumer Control descriptor.
// STRICT 24A446 INVARIANT: Usage 0x40 (Consumer Menu) MUST NEVER appear in this descriptor.
extern "C" {
const uint8_t tb376fc_keys_hid_report_descriptor[TB376FC_KEYS_HID_DESC_BYTES] = {
    0x05U, TB376FC_KEYS_HID_USAGE_PAGE_CONSUMER,    // Usage Page (Consumer = 0x0C)
    0x09U, TB376FC_KEYS_HID_USAGE_CONSUMER_CONTROL, // Usage (Consumer Control = 0x01)
    0xa1U, 0x01U,                                   // Collection (Application)
    0x85U, TB376FC_KEYS_HID_REPORT_ID,              //   Report ID (1)
    0x15U, 0x00U,                                   //   Logical Minimum (0)
    0x25U, 0x01U,                                   //   Logical Maximum (1)
    0x75U, 0x01U,                                   //   Report Size (1)
    0x95U, 0x03U,                                   //   Report Count (3)
    0x09U, TB376FC_KEYS_HID_USAGE_POWER,            //   Usage (Power = 0x30)            [bit 0]
    0x09U, TB376FC_KEYS_HID_USAGE_VOL_UP,           //   Usage (Volume Increment = 0xE9) [bit 1]
    0x09U, TB376FC_KEYS_HID_USAGE_VOL_DOWN,         //   Usage (Volume Decrement = 0xEA) [bit 2]
    0x81U, 0x02U,                                   //   Input (Data, Var, Abs)
    0x75U, 0x05U,                                   //   Report Size (5)
    0x95U, 0x01U,                                   //   Report Count (1)
    0x81U, 0x03U,                                   //   Input (Const, Var, Abs)         [bits 3..7 pad]
    0xc0U                                           // End Collection
};

volatile int tb376fc_keys_probe_status = -1;
volatile uint32_t tb376fc_keys_hw_version = 0U;
volatile int32_t tb376fc_keys_pon_apid = -1;
volatile int32_t tb376fc_keys_volup_apid = -1;
volatile uint32_t tb376fc_keys_volup_readable = 0U;
volatile uint32_t tb376fc_keys_last_pon_sts = 0U;
volatile uint32_t tb376fc_keys_last_volup_sts = 0U;
volatile uint32_t tb376fc_keys_pressed_mask = 0U;
volatile uint32_t tb376fc_keys_poll_count = 0U;
volatile uint32_t tb376fc_keys_read_errors = 0U;
volatile uint32_t tb376fc_keys_hid_reports_sent = 0U;
volatile uint32_t tb376fc_keys_psci_installed = 0U;
volatile uint32_t tb376fc_keys_reboot_chord_enabled = 0U;
volatile uint32_t tb376fc_keys_emergency_reboots = 0U;
volatile uint32_t tb376fc_keys_injected_presses = 0U;
}

namespace {

inline void recordProbeTelemetry(const Tb376fcKeysProbeResult &res) {
    tb376fc_keys_probe_status = res.status;
    tb376fc_keys_hw_version = res.hwVersion;
    tb376fc_keys_pon_apid = res.ponApid;
    tb376fc_keys_volup_apid = res.volUpApid;
    tb376fc_keys_volup_readable = res.volUpReadable ? 1U : 0U;
    tb376fc_keys_last_pon_sts = res.ponRtSts;
    tb376fc_keys_last_volup_sts = res.volUpRtSts;
    tb376fc_keys_pressed_mask = res.pressedMask;
}

#ifndef TB376FC_KEYS_HOST_TEST

struct MappedMmioWindow {
    uint64_t physBase;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t virt;
};

struct XnuSpmiHwContext {
    MappedMmioWindow core;
    MappedMmioWindow obsrvr;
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

int xnuSpmiCoreRead32(void *rawCtx, uint32_t offset, uint32_t *outVal) {
    const XnuSpmiHwContext *ctx = static_cast<const XnuSpmiHwContext *>(rawCtx);
    if (!ctx || !outVal || !ctx->core.virt ||
        (offset & 3U) != 0U || offset > ctx->core.bytes - 4U) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile uint32_t *>(ctx->core.virt + static_cast<uintptr_t>(offset));
    return 0;
}

int xnuSpmiObsrvrRead32(void *rawCtx, uint32_t offset, uint32_t *outVal) {
    const XnuSpmiHwContext *ctx = static_cast<const XnuSpmiHwContext *>(rawCtx);
    if (!ctx || !outVal || !ctx->obsrvr.virt ||
        (offset & 3U) != 0U || offset > ctx->obsrvr.bytes - 4U) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile uint32_t *>(ctx->obsrvr.virt + static_cast<uintptr_t>(offset));
    return 0;
}

int xnuSpmiObsrvrWriteCmd32(void *rawCtx, uint32_t offset, uint32_t cmdVal) {
    const XnuSpmiHwContext *ctx = static_cast<const XnuSpmiHwContext *>(rawCtx);
    if (!ctx || !ctx->obsrvr.virt ||
        (offset & 0x1fU) != TB376FC_PMIC_ARB_CMD ||
        offset + 0x20U > ctx->obsrvr.bytes) {
        return -1;
    }
    // Defense-in-depth: strictly enforce OP_EXT_READL (1) single-byte read command only.
    if (tb376fcSpmiValidateObserverReadCmd(cmdVal) != TB376FC_KEYS_OK) {
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(ctx->obsrvr.virt + static_cast<uintptr_t>(offset)) = cmdVal;
    return 0;
}

void xnuSpmiBarrier(void *rawCtx) {
    (void)rawCtx;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

static inline void keysZeroBytes(void *dst, size_t n) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0U; i < n; ++i) {
        p[i] = 0U;
    }
}

void initXnuSpmiOps(XnuSpmiHwContext *hw, Tb376fcSpmiMmioOps *ops) {
    keysZeroBytes(ops, sizeof(*ops));
    ops->ctx = hw;
    ops->coreRead32 = xnuSpmiCoreRead32;
    ops->obsrvrRead32 = xnuSpmiObsrvrRead32;
    ops->obsrvrWriteCmd32 = xnuSpmiObsrvrWriteCmd32;
    ops->barrier = xnuSpmiBarrier;
}

// PSCI 1.0 conduit inspection & SMC/HVC invocation (matches ArmCpu.cpp SMCCC ABI).
volatile uint32_t gPsciUseHvc = 0U;

bool detectPsciConduit(bool *outHvc) {
    if (!outHvc) {
        return false;
    }
    IORegistryEntry *psci = IORegistryEntry::fromPath("/psci", gIODTPlane);
    if (!psci) {
        return false;
    }
    OSData *method = OSDynamicCast(OSData, psci->getProperty("method"));
    bool ok = false;
    if (method && method->getLength() == 4U && memcmp(method->getBytesNoCopy(), "smc", 4U) == 0) {
        *outHvc = false;
        ok = true;
    } else if (method && method->getLength() == 4U && memcmp(method->getBytesNoCopy(), "hvc", 4U) == 0) {
        *outHvc = true;
        ok = true;
    }
    psci->release();
    return ok;
}

uint64_t xnuPsciInvoke(void *rawCtx, uint64_t fnId, uint64_t a1, uint64_t a2, uint64_t a3) {
    (void)rawCtx;
#if defined(__arm64__) || defined(__aarch64__)
    const bool useHvc = (__atomic_load_n(&gPsciUseHvc, __ATOMIC_ACQUIRE) != 0U);
    register uint64_t x0 __asm__("x0") = fnId;
    register uint64_t x1 __asm__("x1") = a1;
    register uint64_t x2 __asm__("x2") = a2;
    register uint64_t x3 __asm__("x3") = a3;
    if (useHvc) {
        __asm__ volatile(
            "hvc #0"
            : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
            :
            : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
              "x12", "x13", "x14", "x15", "x16", "x17", "memory");
    } else {
        __asm__ volatile(
            "smc #0"
            : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
            :
            : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
              "x12", "x13", "x14", "x15", "x16", "x17", "memory");
    }
    return x0;
#else
    (void)fnId;
    (void)a1;
    (void)a2;
    (void)a3;
    return 0ULL;
#endif
}

int xnuPsciHaltRestartCallback(unsigned int type) {
    uint64_t fnId = 0ULL;
    if (!tb376fcPsciActionForPeType(type, &fnId)) {
        return 0;
    }
    Tb376fcPsciOps ops{};
    ops.ctx = nullptr;
    ops.smc = xnuPsciInvoke;
    (void)tb376fcPsciHandleHaltRestart(&ops, type);
#if defined(__arm64__) || defined(__aarch64__)
    // Terminal PSCI calls should never return; park safely if firmware does.
    for (;;) {
        __asm__ volatile("wfe");
    }
#endif
    return 0;
}

[[maybe_unused]] void installPsciHaltRestartIfRequested() {
    int32_t enablePsci = 1;
    (void)PE_parse_boot_argn("tb376fc-psci-reset", &enablePsci, sizeof(enablePsci));
    if (enablePsci == 0) {
        IOLog("[tb376fc-keys] PSCI PE_halt_restart installation skipped (tb376fc-psci-reset=0)\n");
        return;
    }
    bool useHvc = false;
    if (!detectPsciConduit(&useHvc)) {
        IOLog("[tb376fc-keys] WARN: /psci node absent or invalid in ADT; PE_halt_restart not installed\n");
        return;
    }
    __atomic_store_n(&gPsciUseHvc, useHvc ? 1U : 0U, __ATOMIC_RELEASE);

    if (PE_halt_restart != nullptr) {
        IOLog("[tb376fc-keys] PE_halt_restart already installed (%p); preserving existing handler\n",
              reinterpret_cast<const void *>(PE_halt_restart));
        return;
    }
    PE_halt_restart = xnuPsciHaltRestartCallback;
    __atomic_store_n(&tb376fc_keys_psci_installed, 1U, __ATOMIC_RELEASE);
    IOLog("[tb376fc-keys] installed PE_halt_restart via PSCI %s (SYSTEM_OFF=0x84000008, SYSTEM_RESET=0x84000009)\n",
          useHvc ? "HVC" : "SMC");
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
void registerConsumerControlEventDriverPersonality() {
    static uint32_t sRegState = 0U;  // 0 = uninit, 1 = registering, 2 = registered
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
    OSNumber *up = OSNumber::withNumber(
        static_cast<uint64_t>(TB376FC_KEYS_HID_USAGE_PAGE_CONSUMER), 32U);
    OSNumber *u = OSNumber::withNumber(
        static_cast<uint64_t>(TB376FC_KEYS_HID_USAGE_CONSUMER_CONTROL), 32U);
    OSArray *pairs = OSArray::withCapacity(1U);
    OSDictionary *pers = OSDictionary::withCapacity(7U);
    OSString *bundle = OSString::withCString("com.apple.iokit.IOHIDFamily");
    OSString *cls = OSString::withCString("IOHIDEventDriver");
    OSString *prov = OSString::withCString("IOHIDInterface");
    OSString *transport = OSString::withCString("SPMI");
    OSNumber *score = OSNumber::withNumber(60000ULL, 32U);
    OSArray *drivers = OSArray::withCapacity(1U);

    if (pair && up && u && pairs && pers && bundle && cls && prov && transport && score && drivers) {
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
        added = gIOCatalogue->addDrivers(drivers, false);
        IOLog("[tb376fc-keys] gIOCatalogue->addDrivers(IOHIDEventDriver 0x0C/0x01 SPMI, score=60000) => %u\n",
              added ? 1U : 0U);
    }

    if (drivers) drivers->release();
    if (score) score->release();
    if (transport) transport->release();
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
#endif

#endif  // !TB376FC_KEYS_HOST_TEST

}  // namespace

#ifndef TB376FC_KEYS_HOST_TEST

class Tb376fcSpmiKeysService : public TB376FC_KEYS_BASE_CLASS {
    OSDeclareDefaultStructors(Tb376fcSpmiKeysService)

    XnuSpmiHwContext hw_{};
    Tb376fcSpmiMmioOps spmiOps_{};
    Tb376fcSpmiArbiter arb_{};
    Tb376fcKeysStateMachine state_{};
    Tb376fcKeysInjectState inject_{};
    Tb376fcT4KeysInjectGuard injectGuard_{};
    IOLock *lock_{nullptr};
    thread_t pollThread_{nullptr};
    uint32_t stopping_{0U};
    uint32_t pollThreadExited_{1U};
    uint32_t activeCallers_{0U};
    bool hwMapped_{false};

    bool bringupSpmiHardware();
    void cleanupHardware();
    void publishHidProperties();
    IOReturn emitConsumerReport(uint8_t pressedMask);
    static void pollThreadEntry(void *arg, wait_result_t waitResult);
    void pollLoop();

public:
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
    bool init(OSDictionary *properties = nullptr) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;
    int injectKeyMask(uint8_t mask, uint32_t holdMs);

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    OSString *newTransportString() const override;
    OSString *newProductString() const override;
    IOReturn newReportDescriptor(IOMemoryDescriptor **descriptor) const override;
#else
    OSString *newTransportString() const;
    OSString *newProductString() const;
    IOReturn newReportDescriptor(IOMemoryDescriptor **descriptor) const;
#endif
};

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
OSDefineMetaClassAndStructors(Tb376fcSpmiKeysService, IOHIDDevice)
#else
OSDefineMetaClassAndStructors(Tb376fcSpmiKeysService, IOService)
#endif

bool Tb376fcSpmiKeysService::init(OSDictionary *properties) {
    if (!TB376FC_KEYS_BASE_CLASS::init(properties)) {
        return false;
    }
    keysZeroBytes(&hw_, sizeof(hw_));
    keysZeroBytes(&spmiOps_, sizeof(spmiOps_));
    keysZeroBytes(&arb_, sizeof(arb_));
    keysZeroBytes(&state_, sizeof(state_));
    keysZeroBytes(&inject_, sizeof(inject_));
    keysZeroBytes(&injectGuard_, sizeof(injectGuard_));
    lock_ = nullptr;
    pollThread_ = nullptr;
    stopping_ = 0U;
    pollThreadExited_ = 1U;
    activeCallers_ = 0U;
    hwMapped_ = false;
    return true;
}

OSString *Tb376fcSpmiKeysService::newTransportString() const {
    return OSString::withCString("SPMI");
}

OSString *Tb376fcSpmiKeysService::newProductString() const {
    return OSString::withCString("TB376FC SPMI Physical Keys");
}

IOReturn Tb376fcSpmiKeysService::newReportDescriptor(IOMemoryDescriptor **descriptor) const {
    if (!descriptor) {
        return kIOReturnBadArgument;
    }
    if (tb376fcKeysValidateHidReportDescriptor(
            tb376fc_keys_hid_report_descriptor,
            sizeof(tb376fc_keys_hid_report_descriptor)) != TB376FC_KEYS_OK) {
        return kIOReturnBadArgument;
    }
    IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(
        tb376fc_keys_hid_report_descriptor,
        static_cast<vm_size_t>(sizeof(tb376fc_keys_hid_report_descriptor)),
        kIODirectionOut);
    if (!buf) {
        return kIOReturnNoMemory;
    }
    *descriptor = buf;
    return kIOReturnSuccess;
}

void Tb376fcSpmiKeysService::publishHidProperties() {
    setProperty("Transport", "SPMI");
    setProperty("Product", "TB376FC SPMI Physical Keys");
    setProperty("VendorID", static_cast<uint64_t>(0x17efU), 32U);
    setProperty("ProductID", static_cast<uint64_t>(0x376fU), 32U);
    setProperty("Built-In", kOSBooleanTrue);
    setProperty("PrimaryUsagePage",
                static_cast<uint64_t>(TB376FC_KEYS_HID_USAGE_PAGE_CONSUMER), 32U);
    setProperty("PrimaryUsage",
                static_cast<uint64_t>(TB376FC_KEYS_HID_USAGE_CONSUMER_CONTROL), 32U);
    setProperty("MaxInputReportSize",
                static_cast<uint64_t>(TB376FC_KEYS_HID_REPORT_BYTES), 32U);

    if (tb376fcKeysValidateHidReportDescriptor(
            tb376fc_keys_hid_report_descriptor,
            sizeof(tb376fc_keys_hid_report_descriptor)) == TB376FC_KEYS_OK) {
        OSData *descData = OSData::withBytes(
            tb376fc_keys_hid_report_descriptor,
            static_cast<unsigned int>(sizeof(tb376fc_keys_hid_report_descriptor)));
        if (descData) {
            setProperty("ReportDescriptor", descData);
            descData->release();
        }
    }
}

bool Tb376fcSpmiKeysService::bringupSpmiHardware() {
    if (!mapMmioWindow(TB376FC_SPMI_CORE_PHYS_BASE, TB376FC_SPMI_CORE_SIZE, &hw_.core) ||
        !mapMmioWindow(TB376FC_SPMI_OBSRVR_PHYS_BASE, TB376FC_SPMI_OBSRVR_SIZE, &hw_.obsrvr)) {
        IOLog("[tb376fc-keys] ERROR: failed to map SPMI Core/Observer MMIO\n");
        cleanupHardware();
        return false;
    }
    hwMapped_ = true;
    initXnuSpmiOps(&hw_, &spmiOps_);

    uint32_t requireVolUp = 0U;
    (void)PE_parse_boot_argn("tb376fc-keys-require-volup", &requireVolUp, sizeof(requireVolUp));

    uint8_t initialMask = 0U;
    const int rc = tb376fcSpmiKeysInitArbiter(
        &spmiOps_, requireVolUp ? 1 : 0, &arb_, &initialMask);

    Tb376fcKeysProbeResult snap{};
    snap.status = rc;
    snap.hwVersion = arb_.hwVersion;
    snap.ponApid = arb_.ponApid;
    snap.volUpApid = arb_.volUpApid;
    snap.volUpReadable = arb_.volUpReadable;
    snap.ponRtSts = arb_.lastPonRtSts;
    snap.volUpRtSts = arb_.lastVolUpRtSts;
    snap.pressedMask = (rc == TB376FC_KEYS_OK) ? initialMask : 0U;
    snap.readonlyViolationCount = arb_.readonlyViolationCount;
    recordProbeTelemetry(snap);

    if (rc != TB376FC_KEYS_OK) {
        IOLog("[tb376fc-keys] ERROR: SPMI init failed rc=%d ver=0x%08x pon_apid=%d vup_apid=%d\n",
              rc,
              static_cast<unsigned>(arb_.hwVersion),
              static_cast<int>(arb_.ponApid),
              static_cast<int>(arb_.volUpApid));
        cleanupHardware();
        return false;
    }

    Tb376fcKeysDebounceConfig cfg = tb376fcKeysDefaultDebounceConfig();
    uint32_t debounceArg = 0U;
    if (PE_parse_boot_argn("tb376fc-keys-debounce-ms", &debounceArg, sizeof(debounceArg))) {
        if (debounceArg >= 5U && debounceArg <= 250U) {
            cfg.debounceMs = debounceArg;
        }
    }
    uint32_t chordArg = 0U;
    if (PE_parse_boot_argn("tb376fc-keys-reboot-chord", &chordArg, sizeof(chordArg)) &&
        chordArg != 0U) {
        cfg.rebootChordEnabled = 1U;
    }
    uint32_t chordMsArg = 0U;
    if (PE_parse_boot_argn("tb376fc-keys-reboot-chord-ms", &chordMsArg, sizeof(chordMsArg))) {
        if (chordMsArg >= 2000U && chordMsArg <= 30000U) {
            cfg.rebootChordHoldMs = chordMsArg;
        }
    }
    __atomic_store_n(
        &tb376fc_keys_reboot_chord_enabled,
        cfg.rebootChordEnabled ? 1U : 0U,
        __ATOMIC_RELEASE);

    (void)tb376fcKeysStateInit(&state_, initialMask, &cfg);
    IOLog("[tb376fc-keys] SPMI ready ver=0x%08x pon(0x0013)=%d vup(0x018D)=%d(ok=%u) "
          "init_pon=0x%02x init_vup=0x%02x mask=0x%x debounce=%ums chord=%u(%ums)\n",
          static_cast<unsigned>(arb_.hwVersion),
          static_cast<int>(arb_.ponApid),
          static_cast<int>(arb_.volUpApid),
          static_cast<unsigned>(arb_.volUpReadable),
          static_cast<unsigned>(arb_.lastPonRtSts),
          static_cast<unsigned>(arb_.lastVolUpRtSts),
          static_cast<unsigned>(initialMask),
          static_cast<unsigned>(cfg.debounceMs),
          static_cast<unsigned>(cfg.rebootChordEnabled),
          static_cast<unsigned>(cfg.rebootChordHoldMs));
    return true;
}

void Tb376fcSpmiKeysService::cleanupHardware() {
    hwMapped_ = false;
    unmapMmioWindow(&hw_.obsrvr);
    unmapMmioWindow(&hw_.core);
    if (lock_) {
        IOLockFree(lock_);
        lock_ = nullptr;
    }
}

IOReturn Tb376fcSpmiKeysService::emitConsumerReport(uint8_t pressedMask) {
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    uint8_t report[TB376FC_KEYS_HID_REPORT_BYTES] = {};
    size_t reportLen = 0U;
    if (tb376fcKeysBuildHidInputReport(pressedMask, report, sizeof(report), &reportLen) != TB376FC_KEYS_OK) {
        return kIOReturnBadArgument;
    }
    IOBufferMemoryDescriptor *reportDesc = IOBufferMemoryDescriptor::withBytes(
        report, static_cast<vm_size_t>(reportLen), kIODirectionOut);
    if (!reportDesc) {
        return kIOReturnNoMemory;
    }
    const IOReturn rc = handleReport(reportDesc, kIOHIDReportTypeInput, 0U);
    reportDesc->release();
    if (rc == kIOReturnSuccess) {
        __atomic_fetch_add(&tb376fc_keys_hid_reports_sent, 1U, __ATOMIC_RELAXED);
    }
    return rc;
#else
    (void)pressedMask;
    return kIOReturnUnsupported;
#endif
}

static uint32_t gKeysWakePending = 0U;

static uint64_t keysNowMs() {
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_continuous_time(), &ns);
    return ns / 1000000ULL;
}

int Tb376fcSpmiKeysService::injectKeyMask(uint8_t mask, uint32_t holdMs) {
    if (!lock_ || __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) {
        return TB376FC_KEYS_ERR_NOT_READY;
    }
    const uint32_t panelOn = (&tb376fc_display_panel_powered != nullptr)
        ? ((__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U)
        : 1U;
    const uint32_t isPower = ((mask & TB376FC_KEYS_MASK_POWER) != 0U) ? 1U : 0U;
    const uint64_t nowMs = keysNowMs();
    uint32_t cdElapsedMs = 0U;
    int rc = TB376FC_KEYS_OK;
    uint32_t effHold = 0U;
    uint32_t cnt = 0U;

    IOLockLock(lock_);
    if (tb376fc_t4_keys_wake_cooldown_active(&injectGuard_, isPower, panelOn, nowMs, &cdElapsedMs)) {
        rc = TB376FC_T4_KEYS_ERR_WAKE_COOLDOWN;
    } else {
        rc = tb376fcKeysInjectRequest(&inject_, mask, holdMs);
        effHold = inject_.remainingMs;
        cnt = inject_.totalInjections;
        if (rc == TB376FC_KEYS_OK) {
            tb376fc_t4_keys_inject_note_armed(&injectGuard_, isPower, panelOn, nowMs);
            __atomic_store_n(&gKeysWakePending, 1U, __ATOMIC_RELEASE);
            IOLockWakeup(lock_, &gKeysWakePending, false);
        }
    }
    IOLockUnlock(lock_);
    if (rc == TB376FC_T4_KEYS_ERR_WAKE_COOLDOWN) {
        IOLog("[tb376fc-keys] wake-cd skip mask=0x%x dt=%ums\n",
              static_cast<unsigned>(mask),
              static_cast<unsigned>(cdElapsedMs));
    } else if (rc == TB376FC_KEYS_OK) {
        __atomic_store_n(&tb376fc_keys_injected_presses, cnt, __ATOMIC_RELEASE);
        IOLog("[tb376fc-keys] inject mask=0x%x hold=%ums cnt=%u\n",
              static_cast<unsigned>(mask),
              static_cast<unsigned>(effHold),
              static_cast<unsigned>(cnt));
    }
    return rc;
}

void Tb376fcSpmiKeysService::pollLoop() {
    const char *ba = PE_boot_args();
    const uint32_t a1Tier = tb376fc_a1_parse_tier_from_bootargs(ba);
    const uint32_t keysSleepMs = tb376fc_a1_parse_keys_sleep_ms_from_bootargs(ba);
    uint8_t lastRawMask = 0U;
    uint32_t lastInjectActive = 0U;
    uint32_t lastHallPending = 0U;
    while (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
        const uint32_t panelOn = (&tb376fc_display_panel_powered != nullptr)
            ? ((__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U)
            : 1U;
        uint32_t injectRemNow = 0U;
        if (lock_ != nullptr) {
            IOLockLock(lock_);
            injectRemNow = inject_.remainingMs;
            IOLockUnlock(lock_);
        }
        const uint32_t usbReqNow =
            (&tb376fc_usb_pwrkey_req != nullptr &&
             __atomic_load_n(&tb376fc_usb_pwrkey_req, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U;
        const uint32_t effInjectActive =
            (lastInjectActive != 0U || injectRemNow > 0U || usbReqNow != 0U) ? 1U : 0U;
        const uint32_t pendingDeb =
            (state_.pendingMs[0] != 0U || state_.pendingMs[1] != 0U || state_.pendingMs[2] != 0U ||
             state_.stableMask != 0U || state_.chordHoldMs != 0U || lastHallPending != 0U) ? 1U : 0U;
        const uint32_t pollMs = tb376fc_a1_keys_poll_ms_ex(
            a1Tier, panelOn, static_cast<uint32_t>(lastRawMask), effInjectActive, pendingDeb, keysSleepMs);

        bool wokeEarly = false;
        if (pollMs > TB376FC_KEYS_POLL_PERIOD_MS && lock_ != nullptr) {
            uint64_t dl = 0ULL;
            clock_interval_to_deadline(pollMs, kMillisecondScale, &dl);
            IOLockLock(lock_);
            const bool usbReqLocked =
                (&tb376fc_usb_pwrkey_req != nullptr &&
                 __atomic_load_n(&tb376fc_usb_pwrkey_req, __ATOMIC_ACQUIRE) != 0U);
            if (__atomic_exchange_n(&gKeysWakePending, 0U, __ATOMIC_ACQ_REL) == 0U &&
                inject_.remainingMs == 0U &&
                !usbReqLocked &&
                __atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) == 0U) {
                const wait_result_t wr = IOLockSleepDeadline(lock_, &gKeysWakePending, dl, THREAD_UNINT);
                wokeEarly = (wr != THREAD_TIMED_OUT);
            } else {
                wokeEarly = true;
            }
            IOLockUnlock(lock_);
        } else {
            IOSleep(pollMs);
        }
        if (__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE) != 0U) {
            break;
        }
        __atomic_fetch_add(&tb376fc_keys_poll_count, 1U, __ATOMIC_RELAXED);

        uint8_t ponSts = 0U;
        uint8_t volUpSts = 0U;
        uint8_t rawMask = 0U;
        const int rc = tb376fcSpmiKeysSampleRaw(&spmiOps_, &arb_, &ponSts, &volUpSts, &rawMask);
        const bool spmiOk = (rc == TB376FC_KEYS_OK);
        if (!spmiOk) {
            tb376fcKeysStateOnReadError(&state_);
            __atomic_fetch_add(&tb376fc_keys_read_errors, 1U, __ATOMIC_RELAXED);
            rawMask = 0U;
            lastRawMask = 0U;
        } else {
            lastRawMask = rawMask;
        }

        bool usbPwrKeyReq = false;
        if (&tb376fc_usb_pwrkey_req != nullptr &&
            __atomic_exchange_n(&tb376fc_usb_pwrkey_req, 0U, __ATOMIC_ACQ_REL) != 0U) {
            usbPwrKeyReq = (injectKeyMask(TB376FC_KEYS_MASK_POWER, TB376FC_USBDBG_PWRKEY_HOLD_MS) == TB376FC_KEYS_OK);
        }

        const uint32_t panelOnNow = (&tb376fc_display_panel_powered != nullptr)
            ? ((__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U)
            : 1U;

        /* Piggyback read-only TLMM GPIO135 smart-cover polling on the standby keys tick
         * (single standby poll owner, zero extra CPU wakeups). Keep fast polling armed on
         * both PENDING (debounce, open-wake holdoff, or cooldown retry) and CHANGED (open
         * transition just armed the 850 ms open-wake fallback) so standby backoff never
         * overshoots the wake window. */
        bool hallStandbyAct = false;
        if (panelOnNow == 0U) {
            const int hrc = tb376fc_hid2_poll_standby_hall_gpio();
            lastHallPending = (hrc != 0) ? 1U : 0U;
            hallStandbyAct = (hrc != 0);
        } else {
            lastHallPending = 0U;
        }

        const uint64_t consumeNowMs = keysNowMs();
        uint8_t injectMask = 0U;
        if (lock_) {
            IOLockLock(lock_);
            if (panelOnNow != 0U) {
                injectGuard_.has_last_wake_inject = 0U;
            }
            const uint32_t injectDtMs = tb376fc_t4_keys_compute_inject_dt_ms(
                &injectGuard_,
                inject_.remainingMs,
                pollMs,
                wokeEarly ? 1 : 0,
                usbPwrKeyReq ? 1 : 0,
                hallStandbyAct ? 1 : 0,
                consumeNowMs);
            injectMask = tb376fcKeysInjectConsume(&inject_, injectDtMs);
            lastInjectActive = (inject_.remainingMs > 0U || injectMask != 0U) ? 1U : 0U;
            IOLockUnlock(lock_);
        }
        if (!spmiOk && injectMask == 0U) {
            continue;
        }
        const uint8_t effectiveMask = static_cast<uint8_t>((rawMask | injectMask) & TB376FC_KEYS_MASK_ALL);

        if (spmiOk) {
            __atomic_store_n(&tb376fc_keys_last_pon_sts, ponSts, __ATOMIC_RELAXED);
            __atomic_store_n(&tb376fc_keys_last_volup_sts, volUpSts, __ATOMIC_RELAXED);
        }
        __atomic_store_n(&tb376fc_keys_pressed_mask, effectiveMask, __ATOMIC_RELAXED);

        /* RC2: Preserve 2-sample debounce on first press arriving during sleep backoff
         * while guaranteeing newly armed injections always advance cleanly at 10 ms ticks. */
        const uint32_t stateDtMs = tb376fc_t4_keys_compute_state_dt_ms(
            pollMs,
            effectiveMask,
            state_.stableMask,
            injectMask,
            wokeEarly ? 1 : 0,
            usbPwrKeyReq ? 1 : 0,
            hallStandbyAct ? 1 : 0);
        Tb376fcKeysTickEvent ev{};
        if (tb376fcKeysStateUpdate(&state_, effectiveMask, stateDtMs, &ev) != TB376FC_KEYS_OK) {
            continue;
        }

        if (ev.emitHidReport) {
            const IOReturn hidRc = emitConsumerReport(ev.hidReportMask);
            if (hidRc != kIOReturnSuccess) {
                IOLog("[tb376fc-keys] WARN: handleReport mask=0x%x rc=0x%x\n",
                      static_cast<unsigned>(ev.hidReportMask),
                      static_cast<unsigned>(hidRc));
            } else {
                IOLog("[tb376fc-keys] hid emit mask=0x%x inj=0x%x rpt=%u\n",
                      static_cast<unsigned>(ev.hidReportMask),
                      static_cast<unsigned>(injectMask),
                      static_cast<unsigned>(tb376fc_keys_hid_reports_sent));
            }
        }

        if (ev.triggerEmergencyReboot) {
            __atomic_fetch_add(&tb376fc_keys_emergency_reboots, 1U, __ATOMIC_RELAXED);
            IOLog("[tb376fc-keys] EMERGENCY REBOOT CHORD (Power+VolDown >= %ums) -> PSCI SYSTEM_RESET (0x84000009)\n",
                  static_cast<unsigned>(state_.cfg.rebootChordHoldMs));
            Tb376fcPsciOps psciOps{};
            psciOps.ctx = nullptr;
            psciOps.smc = xnuPsciInvoke;
            (void)tb376fcPsciHandleHaltRestart(&psciOps, TB376FC_PE_RESTART_CPU);
        }
    }
}

void Tb376fcSpmiKeysService::pollThreadEntry(void *arg, wait_result_t waitResult) {
    (void)waitResult;
    Tb376fcSpmiKeysService *self = static_cast<Tb376fcSpmiKeysService *>(arg);
    if (self) {
        self->pollLoop();
        __atomic_store_n(&self->pollThreadExited_, 1U, __ATOMIC_RELEASE);
        self->release();
    }
    thread_terminate(current_thread());
}

namespace {
Tb376fcSpmiKeysService *gKeysService = nullptr;
[[maybe_unused]] uint32_t gKeysStartOnce = 0U;
IOLock *gKeysLifeLock = nullptr;
uint32_t gKeysLifeLockInit = 0U;

IOLock *ensureKeysLifeLock() {
    if (__atomic_load_n(&gKeysLifeLockInit, __ATOMIC_ACQUIRE) == 2U) {
        return gKeysLifeLock;
    }
    uint32_t expected = 0U;
    if (__atomic_compare_exchange_n(&gKeysLifeLockInit, &expected, 1U, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        gKeysLifeLock = IOLockAlloc();
        __atomic_store_n(&gKeysLifeLockInit, (gKeysLifeLock != nullptr) ? 2U : 0U, __ATOMIC_RELEASE);
        return gKeysLifeLock;
    }
    while (__atomic_load_n(&gKeysLifeLockInit, __ATOMIC_ACQUIRE) == 1U) {
        IOSleep(1U);
    }
    return gKeysLifeLock;
}

Tb376fcSpmiKeysService *acquireKeysService() {
    IOLock *lk = ensureKeysLifeLock();
    if (!lk) {
        return nullptr;
    }
    IOLockLock(lk);
    Tb376fcSpmiKeysService *svc = __atomic_load_n(&gKeysService, __ATOMIC_ACQUIRE);
    if (svc && !svc->tryBeginExternalCall()) {
        svc = nullptr;
    }
    IOLockUnlock(lk);
    return svc;
}

void releaseKeysService(Tb376fcSpmiKeysService *svc) {
    if (!svc) {
        return;
    }
    IOLock *lk = ensureKeysLifeLock();
    if (lk) IOLockLock(lk);
    svc->endExternalCall();
    if (lk) IOLockUnlock(lk);
}
}  // namespace

bool Tb376fcSpmiKeysService::start(IOService *provider) {
    lock_ = IOLockAlloc();
    if (!lock_) {
        return false;
    }
    if (!bringupSpmiHardware()) {
        return false;
    }

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    registerConsumerControlEventDriverPersonality();
#endif
    publishHidProperties();

    if (!TB376FC_KEYS_BASE_CLASS::start(provider)) {
        IOLog("[tb376fc-keys] ERROR: base start() failed\n");
        cleanupHardware();
        return false;
    }
    publishHidProperties();

    __atomic_store_n(&stopping_, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&pollThreadExited_, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&activeCallers_, 0U, __ATOMIC_RELEASE);
    retain();
    if (kernel_thread_start(pollThreadEntry, this, &pollThread_) != KERN_SUCCESS) {
        pollThread_ = nullptr;
        __atomic_store_n(&pollThreadExited_, 1U, __ATOMIC_RELEASE);
        release();
        IOLog("[tb376fc-keys] ERROR: kernel_thread_start failed\n");
        stop(provider);
        return false;
    }
    if (IOLock *lk = ensureKeysLifeLock()) {
        IOLockLock(lk);
        __atomic_store_n(&gKeysService, this, __ATOMIC_RELEASE);
        IOLockUnlock(lk);
    } else {
        __atomic_store_n(&gKeysService, this, __ATOMIC_RELEASE);
    }
    registerService();
    IOLog("[tb376fc-keys] active Consumer Control (0x0C/0x01) HID service running\n");
    return true;
}

void Tb376fcSpmiKeysService::stop(IOService *provider) {
    if (IOLock *lk = ensureKeysLifeLock()) {
        IOLockLock(lk);
        if (__atomic_load_n(&gKeysService, __ATOMIC_ACQUIRE) == this) {
            __atomic_store_n(&gKeysService, nullptr, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&stopping_, 1U, __ATOMIC_RELEASE);
        IOLockUnlock(lk);
    } else {
        if (__atomic_load_n(&gKeysService, __ATOMIC_ACQUIRE) == this) {
            __atomic_store_n(&gKeysService, nullptr, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&stopping_, 1U, __ATOMIC_RELEASE);
    }
    if (lock_) {
        IOLockLock(lock_);
        __atomic_store_n(&gKeysWakePending, 1U, __ATOMIC_RELEASE);
        IOLockWakeup(lock_, &gKeysWakePending, false);
        IOLockUnlock(lock_);
    }
    if (pollThread_) {
        while (__atomic_load_n(&pollThreadExited_, __ATOMIC_ACQUIRE) == 0U) {
            if (lock_) {
                IOLockLock(lock_);
                __atomic_store_n(&gKeysWakePending, 1U, __ATOMIC_RELEASE);
                IOLockWakeup(lock_, &gKeysWakePending, false);
                IOLockUnlock(lock_);
            }
            IOSleep(1U);
        }
        thread_deallocate(pollThread_);
        pollThread_ = nullptr;
    }
    while (__atomic_load_n(&activeCallers_, __ATOMIC_ACQUIRE) != 0U) {
        IOSleep(1U);
    }
    cleanupHardware();
    TB376FC_KEYS_BASE_CLASS::stop(provider);
}

void Tb376fcSpmiKeysService::free() {
    TB376FC_KEYS_BASE_CLASS::free();
}

extern "C" void tb376fc_spmi_keys_probe(void) {
    uint32_t probeMode = 0U;
    (void)PE_parse_boot_argn("tb376fc-keys-probe", &probeMode, sizeof(probeMode));
    if (probeMode == 0U) {
        return;
    }

    XnuSpmiHwContext hw{};
    if (!mapMmioWindow(TB376FC_SPMI_CORE_PHYS_BASE, TB376FC_SPMI_CORE_SIZE, &hw.core) ||
        !mapMmioWindow(TB376FC_SPMI_OBSRVR_PHYS_BASE, TB376FC_SPMI_OBSRVR_SIZE, &hw.obsrvr)) {
        tb376fc_keys_probe_status = TB376FC_KEYS_ERR_SPMI_IO;
        IOLog("[tb376fc-keys] PROBE ERROR: failed to map SPMI Core/Observer MMIO\n");
        unmapMmioWindow(&hw.obsrvr);
        unmapMmioWindow(&hw.core);
        return;
    }

    Tb376fcSpmiMmioOps ops{};
    initXnuSpmiOps(&hw, &ops);

    Tb376fcKeysProbeResult res{};
    const int rc = tb376fcSpmiKeysRunProbe(&ops, 0, &res);
    recordProbeTelemetry(res);

    IOLog("[tb376fc-keys] READ-ONLY PROBE rc=%d ver=0x%08x pon(0x0013)=%d vup(0x018D)=%d(ok=%u) "
          "pon_sts=0x%02x vup_sts=0x%02x mask=0x%x ro_viol=%u\n",
          rc,
          static_cast<unsigned>(res.hwVersion),
          static_cast<int>(res.ponApid),
          static_cast<int>(res.volUpApid),
          static_cast<unsigned>(res.volUpReadable),
          static_cast<unsigned>(res.ponRtSts),
          static_cast<unsigned>(res.volUpRtSts),
          static_cast<unsigned>(res.pressedMask),
          static_cast<unsigned>(res.readonlyViolationCount));

    unmapMmioWindow(&hw.obsrvr);
    unmapMmioWindow(&hw.core);
}

extern "C" void tb376fc_spmi_keys_start(void) {
    uint32_t keysEnable = 0U;
    (void)PE_parse_boot_argn("tb376fc-keys", &keysEnable, sizeof(keysEnable));
    if (keysEnable == 0U) {
        return;
    }
    uint32_t probeMode = 0U;
    (void)PE_parse_boot_argn("tb376fc-keys-probe", &probeMode, sizeof(probeMode));
    if (probeMode != 0U) {
        IOLog("[tb376fc-keys] skipping active start: tb376fc-keys-probe=%u active\n",
              static_cast<unsigned>(probeMode));
        return;
    }

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    if (__atomic_exchange_n(&gKeysStartOnce, 1U, __ATOMIC_ACQ_REL) != 0U || gKeysService != nullptr) {
        return;
    }
    do {
        installPsciHaltRestartIfRequested();

        if (!tb376fc_spmi_keys_ensure_registered()) {
            IOLog("[tb376fc-keys] ERROR: failed to register Tb376fcSpmiKeysService metaclass\n");
            break;
        }
        IOService *root = IOService::getResourceService();
        if (!root) {
            IOLog("[tb376fc-keys] ERROR: IOResources unavailable\n");
            break;
        }
        Tb376fcSpmiKeysService *svc = OSTypeAlloc(Tb376fcSpmiKeysService);
        if (!svc || !svc->init(nullptr)) {
            IOLog("[tb376fc-keys] ERROR: failed to allocate/init Tb376fcSpmiKeysService\n");
            break;
        }
        const bool attached = svc->attach(root);
        if (!attached || !svc->start(root)) {
            IOLog("[tb376fc-keys] ERROR: failed to attach/start Tb376fcSpmiKeysService (attached=%d)\n",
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
#else
    IOLog("[tb376fc-keys] ERROR: active start requires IOHIDDevice ABI build\n");
#endif
}

extern "C" int tb376fc_spmi_keys_inject_mask(uint8_t mask, uint32_t holdMs) {
    Tb376fcSpmiKeysService *svc = acquireKeysService();
    if (!svc) {
        return TB376FC_KEYS_ERR_NOT_READY;
    }
    const int rc = svc->injectKeyMask(mask, holdMs);
    releaseKeysService(svc);
    return rc;
}

extern "C" int tb376fc_spmi_keys_inject_power(uint32_t holdMs) {
    return tb376fc_spmi_keys_inject_mask(TB376FC_KEYS_MASK_POWER, holdMs);
}

#else  // TB376FC_KEYS_HOST_TEST

extern "C" int tb376fc_spmi_keys_probe_host(
    const struct Tb376fcSpmiMmioOps *ops,
    int requireVolUp,
    struct Tb376fcKeysProbeResult *outResult) {
    if (!ops || !outResult) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    const int rc = tb376fcSpmiKeysRunProbe(ops, requireVolUp, outResult);
    recordProbeTelemetry(*outResult);
    return rc;
}

extern "C" int tb376fc_spmi_keys_poll_step_host(
    const struct Tb376fcSpmiMmioOps *ops,
    struct Tb376fcSpmiArbiter *arb,
    struct Tb376fcKeysStateMachine *sm,
    uint32_t dtMs,
    const struct Tb376fcPsciOps *psciOps,
    struct Tb376fcKeysTickEvent *outEvent,
    uint8_t *outHidReport,
    size_t hidReportCap,
    size_t *outHidReportLen) {
    if (!ops || !arb || !sm || !outEvent) {
        return TB376FC_KEYS_ERR_PARAM;
    }
    if (outHidReportLen) {
        *outHidReportLen = 0U;
    }
    tb376fc_keys_poll_count++;

    uint8_t ponSts = 0U;
    uint8_t volUpSts = 0U;
    uint8_t rawMask = 0U;
    int rc = tb376fcSpmiKeysSampleRaw(ops, arb, &ponSts, &volUpSts, &rawMask);
    if (rc != TB376FC_KEYS_OK) {
        tb376fcKeysStateOnReadError(sm);
        tb376fc_keys_read_errors++;
        std::memset(outEvent, 0, sizeof(*outEvent));
        return rc;
    }

    tb376fc_keys_last_pon_sts = ponSts;
    tb376fc_keys_last_volup_sts = volUpSts;
    tb376fc_keys_pressed_mask = rawMask;

    rc = tb376fcKeysStateUpdate(sm, rawMask, dtMs, outEvent);
    if (rc != TB376FC_KEYS_OK) {
        return rc;
    }

    if (outEvent->emitHidReport) {
        if (outHidReport && outHidReportLen) {
            rc = tb376fcKeysBuildHidInputReport(
                outEvent->hidReportMask, outHidReport, hidReportCap, outHidReportLen);
            if (rc != TB376FC_KEYS_OK) {
                return rc;
            }
        }
        tb376fc_keys_hid_reports_sent++;
    }

    if (outEvent->triggerEmergencyReboot) {
        tb376fc_keys_emergency_reboots++;
        if (psciOps && psciOps->smc) {
            (void)tb376fcPsciHandleHaltRestart(psciOps, TB376FC_PE_RESTART_CPU);
        }
    }
    return TB376FC_KEYS_OK;
}

extern "C" int tb376fc_spmi_keys_psci_halt_restart_host(
    const struct Tb376fcPsciOps *ops,
    unsigned int peType) {
    return tb376fcPsciHandleHaltRestart(ops, peType);
}

#endif  // TB376FC_KEYS_HOST_TEST
