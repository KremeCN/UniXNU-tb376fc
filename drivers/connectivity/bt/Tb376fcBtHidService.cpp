// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC) — Bluetooth HID Service
// 24A446 IOHIDDevice Subclass (207 PAC vtable slots) Injecting Bluetooth Keyboard,
// Consumer Media Keys (strictly 0 Menu 0x0C/0x40), and Relative Mouse/Pointer/Scroll
// Directly Into IOHIDEventDriver -> backboardd / SpringBoard.

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
#include "OriginalHidDeviceABI.h"
#define TB376FC_BTHID_BASE IOHIDDevice
#else
#define TB376FC_BTHID_BASE IOService
#endif

#include "Tb376fcBtHidService.h"

namespace {

inline void btHidLock(IOLock *lk) { IOLockLock(lk); }
inline void btHidUnlock(IOLock *lk) { IOLockUnlock(lk); }

void addBtHidEventDriverPersonality(OSArray *drivers, uint32_t usagePage, uint32_t usage) {
    OSDictionary *pair      = OSDictionary::withCapacity(2U);
    OSNumber     *up        = OSNumber::withNumber(static_cast<uint64_t>(usagePage), 32U);
    OSNumber     *u         = OSNumber::withNumber(static_cast<uint64_t>(usage), 32U);
    OSArray      *pairs     = OSArray::withCapacity(1U);
    OSDictionary *pers      = OSDictionary::withCapacity(8U);
    OSString     *bundle    = OSString::withCString("com.apple.iokit.IOHIDFamily");
    OSString     *cls       = OSString::withCString("IOHIDEventDriver");
    OSString     *prov      = OSString::withCString("IOHIDInterface");
    OSString     *transport = OSString::withCString("Bluetooth");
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

void registerBtHidDriverPersonalitiesOnce() {
    static uint32_t sCatState = 0U;
    if (__atomic_load_n(&sCatState, __ATOMIC_ACQUIRE) == 2U || !gIOCatalogue) return;
    uint32_t expected = 0U;
    if (!__atomic_compare_exchange_n(&sCatState, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&sCatState, __ATOMIC_ACQUIRE) == 1U) {
            IOSleep(1U);
        }
        return;
    }

    OSArray *drivers = OSArray::withCapacity(3U);
    bool ok = false;
    if (drivers) {
        addBtHidEventDriverPersonality(drivers, 0x01U, 0x06U); // Generic Desktop: Keyboard
        addBtHidEventDriverPersonality(drivers, 0x0CU, 0x01U); // Consumer: Consumer Control
        addBtHidEventDriverPersonality(drivers, 0x01U, 0x02U); // Generic Desktop: Mouse
        ok = gIOCatalogue->addDrivers(drivers, true);
        drivers->release();
    }
    __atomic_store_n(&sCatState, ok ? 2U : 0U, __ATOMIC_RELEASE);
}

} // namespace

class Tb376fcBtHidService : public TB376FC_BTHID_BASE {
    OSDeclareDefaultStructors(Tb376fcBtHidService)

    uint32_t role_{0U};
    IOLock  *reportLock_{nullptr};
    bool     baseStarted_{false};

public:
    bool configureRole(uint32_t role);
    bool init(OSDictionary *properties = nullptr) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    OSString *newTransportString() const override;
    OSString *newManufacturerString() const override;
    OSString *newProductString() const override;
    OSNumber *newVendorIDNumber() const override;
    OSNumber *newProductIDNumber() const override;
    OSNumber *newLocationIDNumber() const override;
    OSNumber *newPrimaryUsagePageNumber() const override;
    OSNumber *newPrimaryUsageNumber() const override;
    IOReturn  newReportDescriptor(IOMemoryDescriptor **descriptor) const override;
#endif

    IOReturn emitReportGated(const uint8_t *bytes, size_t len);
};

OSDefineMetaClassAndStructors(Tb376fcBtHidService, TB376FC_BTHID_BASE)

bool Tb376fcBtHidService::configureRole(uint32_t role) {
    if (role != TB376FC_BTHID_ROLE_KEYBOARD && role != TB376FC_BTHID_ROLE_MOUSE) return false;
    role_ = role;
    setName((role == TB376FC_BTHID_ROLE_KEYBOARD) ? "TB376FCBluetoothKeyboard" : "TB376FCBluetoothMouse");
    return true;
}

bool Tb376fcBtHidService::init(OSDictionary *properties) {
    if (!TB376FC_BTHID_BASE::init(properties)) return false;
    role_        = 0U;
    baseStarted_ = false;
    reportLock_  = IOLockAlloc();
    return (reportLock_ != nullptr);
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
OSString *Tb376fcBtHidService::newTransportString() const {
    return OSString::withCString("Bluetooth");
}

OSString *Tb376fcBtHidService::newManufacturerString() const {
    return OSString::withCString("Qualcomm WCN7750 Orne");
}

OSString *Tb376fcBtHidService::newProductString() const {
    return OSString::withCString(
        (role_ == TB376FC_BTHID_ROLE_KEYBOARD) ? "TB376FC Bluetooth Keyboard" : "TB376FC Bluetooth Mouse");
}

OSNumber *Tb376fcBtHidService::newVendorIDNumber() const {
    return OSNumber::withNumber(0x17EFULL, 32U);
}

OSNumber *Tb376fcBtHidService::newProductIDNumber() const {
    return OSNumber::withNumber(0x3770ULL + role_, 32U);
}

OSNumber *Tb376fcBtHidService::newLocationIDNumber() const {
    return OSNumber::withNumber(0x376FC700ULL + role_, 32U);
}

OSNumber *Tb376fcBtHidService::newPrimaryUsagePageNumber() const {
    return OSNumber::withNumber(0x01ULL, 32U);
}

OSNumber *Tb376fcBtHidService::newPrimaryUsageNumber() const {
    return OSNumber::withNumber((role_ == TB376FC_BTHID_ROLE_KEYBOARD) ? 0x06ULL : 0x02ULL, 32U);
}

IOReturn Tb376fcBtHidService::newReportDescriptor(IOMemoryDescriptor **descriptor) const {
    if (!descriptor) return kIOReturnBadArgument;
    const uint8_t *ptr = (role_ == TB376FC_BTHID_ROLE_KEYBOARD)
                         ? tb376fc_bt_eng_kbd_consumer_descriptor
                         : tb376fc_bt_eng_mouse_pointer_descriptor;
    const size_t   len = (role_ == TB376FC_BTHID_ROLE_KEYBOARD)
                         ? TB376FC_BT_ENG_KBD_CONS_DESC_BYTES
                         : TB376FC_BT_ENG_MOUSE_DESC_BYTES;
    if (tb376fc_bt_eng_validate_hid_descriptor(ptr, len) != TB376FC_BT_ENG_OK) {
        return kIOReturnBadArgument;
    }
    IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(ptr, len, kIODirectionOut);
    if (!buf) return kIOReturnNoMemory;
    *descriptor = buf;
    return kIOReturnSuccess;
}
#endif

bool Tb376fcBtHidService::start(IOService *provider) {
    if (!provider || !reportLock_ || role_ == 0U) return false;
    registerBtHidDriverPersonalitiesOnce();

    setProperty("Transport", "Bluetooth");
    setProperty("Manufacturer", "Qualcomm WCN7750 Orne");
    setProperty("Product", (role_ == TB376FC_BTHID_ROLE_KEYBOARD)
                           ? "TB376FC Bluetooth Keyboard"
                           : "TB376FC Bluetooth Mouse");
    setProperty("VendorID", 0x17EFULL, 32U);
    setProperty("ProductID", 0x3770ULL + role_, 32U);
    setProperty("LocationID", 0x376FC700ULL + role_, 32U);
    setProperty("Built-In", kOSBooleanFalse);
    setProperty("SupportsIOFastPath", kOSBooleanTrue);
    setProperty("PrimaryUsagePage", 0x01ULL, 32U);
    setProperty("PrimaryUsage", (role_ == TB376FC_BTHID_ROLE_KEYBOARD) ? 0x06ULL : 0x02ULL, 32U);
    setProperty("MaxInputReportSize", (role_ == TB376FC_BTHID_ROLE_KEYBOARD)
                                      ? static_cast<uint64_t>(TB376FC_BT_ENG_KBD_REPORT_BYTES)
                                      : static_cast<uint64_t>(TB376FC_BT_ENG_MOUSE_REPORT_BYTES), 32U);
    setProperty("ReportInterval", 8000ULL, 32U);

    if (role_ == TB376FC_BTHID_ROLE_KEYBOARD) {
        setProperty("StandardType", 0ULL, 32U);
        setProperty("CountryCode", 0ULL, 32U);
    } else {
        // 400 DPI pointer resolution (400 << 16) + 9-unit scroll resolution (9 << 16) for iPadOS cursor
        setProperty("HIDPointerResolution", 0x01900000ULL, 32U);
        setProperty("HIDScrollResolution", 0x00090000ULL, 32U);
    }

    if (!TB376FC_BTHID_BASE::start(provider)) {
        return false;
    }
    IOLockLock(reportLock_);
    __atomic_store_n(&baseStarted_, true, __ATOMIC_RELEASE);
    IOLockUnlock(reportLock_);
    registerService();
    return true;
}

void Tb376fcBtHidService::stop(IOService *provider) {
    tb376fc_bt_hid_mark_stopped_locked(reportLock_, &baseStarted_, btHidLock, btHidUnlock);
    TB376FC_BTHID_BASE::stop(provider);
}

void Tb376fcBtHidService::free() {
    if (reportLock_) {
        IOLockFree(reportLock_);
        reportLock_ = nullptr;
    }
    TB376FC_BTHID_BASE::free();
}

IOReturn Tb376fcBtHidService::emitReportGated(const uint8_t *bytes, size_t len) {
    if (!bytes || len == 0U || !reportLock_ ||
        !__atomic_load_n(&baseStarted_, __ATOMIC_ACQUIRE)) {
        return kIOReturnNotReady;
    }
    IOBufferMemoryDescriptor *mem = IOBufferMemoryDescriptor::withBytes(bytes, len, kIODirectionIn);
    if (!mem) return kIOReturnNoMemory;
    IOReturn rc = kIOReturnNotReady;
    (void)tb376fc_bt_hid_emit_locked(reportLock_, &baseStarted_, btHidLock, btHidUnlock, [&]() -> int {
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
        rc = handleReport(mem, kIOHIDReportTypeInput, 0U);
#else
        rc = kIOReturnSuccess;
#endif
        return 0;
    });
    mem->release();
    return rc;
}

namespace {

static Tb376fcBtHidService *gBtKbdService   = nullptr;
static Tb376fcBtHidService *gBtMouseService = nullptr;
static IOLock              *gBtHidSvcLock   = nullptr;

IOLock *ensureBtHidSvcLock() {
    IOLock *lk = __atomic_load_n(&gBtHidSvcLock, __ATOMIC_ACQUIRE);
    if (lk) return lk;
    IOLock *fresh = IOLockAlloc();
    if (!fresh) return nullptr;
    IOLock *expected = nullptr;
    if (__atomic_compare_exchange_n(&gBtHidSvcLock, &expected, fresh, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return fresh;
    }
    IOLockFree(fresh);
    return expected;
}

Tb376fcBtHidService *acquireBtHidService(bool isMouse) {
    IOLock *lk = __atomic_load_n(&gBtHidSvcLock, __ATOMIC_ACQUIRE);
    Tb376fcBtHidService *const *slot = isMouse ? &gBtMouseService : &gBtKbdService;
    return tb376fc_bt_hid_acquire_service_locked(lk, slot, btHidLock, btHidUnlock);
}

Tb376fcBtHidService *spawnBtHidRole(IOService *root, uint32_t role) {
    Tb376fcBtHidService *dev = OSTypeAlloc(Tb376fcBtHidService);
    if (!dev) return nullptr;
    // NOTE: Never call dev->release() if IOHIDDevice::start() did not succeed on 24A446!
    if (!dev->init(nullptr) || !dev->configureRole(role)) {
        return nullptr;
    }
    if (!dev->attach(root)) {
        return nullptr;
    }
    if (!dev->start(root)) {
        dev->detach(root);
        return nullptr;
    }
    return dev;
}

} // namespace

extern "C" {

int tb376fc_bt_hid_start_services(void) {
    if (!tb376fc_bt_hid_ensure_registered()) return -1;
    IOLock *lk = ensureBtHidSvcLock();
    if (!lk) return -1;

    IOLockLock(lk);
    if (gBtKbdService != nullptr && gBtMouseService != nullptr) {
        IOLockUnlock(lk);
        return 0;
    }
    IOService *root = IOService::getPlatform();
    if (!root) root = IOService::getResourceService();
    if (!root) {
        IOLockUnlock(lk);
        return -1;
    }
    if (!gBtKbdService)   gBtKbdService   = spawnBtHidRole(root, TB376FC_BTHID_ROLE_KEYBOARD);
    if (!gBtMouseService) gBtMouseService = spawnBtHidRole(root, TB376FC_BTHID_ROLE_MOUSE);
    const bool ok = (gBtKbdService != nullptr && gBtMouseService != nullptr);
    Tb376fcBtHidService *kbdSnap   = gBtKbdService;
    Tb376fcBtHidService *mouseSnap = gBtMouseService;
    IOLockUnlock(lk);

    IOLog("[tb376fc-bt-hid] services started kbd=%p mouse=%p ok=%d\n",
          kbdSnap, mouseSnap, ok ? 1 : 0);
    return ok ? 0 : -1;
}

void tb376fc_bt_hid_stop_services(void) {
    IOLock *lk = __atomic_load_n(&gBtHidSvcLock, __ATOMIC_ACQUIRE);
    if (!lk) return;
    IOLockLock(lk);
    Tb376fcBtHidService *kbd   = gBtKbdService;   gBtKbdService   = nullptr;
    Tb376fcBtHidService *mouse = gBtMouseService; gBtMouseService = nullptr;
    IOLockUnlock(lk);

    if (kbd) {
        kbd->terminate(kIOServiceRequired | kIOServiceSynchronous);
        kbd->release();
    }
    if (mouse) {
        mouse->terminate(kIOServiceRequired | kIOServiceSynchronous);
        mouse->release();
    }
}

void tb376fc_bt_hid_inject_kbd(const uint8_t report[TB376FC_BT_ENG_KBD_REPORT_BYTES]) {
    if (!report) return;
    Tb376fcBtHidService *svc = acquireBtHidService(false);
    if (!svc) return;
    (void)svc->emitReportGated(report, TB376FC_BT_ENG_KBD_REPORT_BYTES);
    svc->release();
}

void tb376fc_bt_hid_inject_mouse(const uint8_t report[TB376FC_BT_ENG_MOUSE_REPORT_BYTES]) {
    if (!report) return;
    Tb376fcBtHidService *svc = acquireBtHidService(true);
    if (!svc) return;
    (void)svc->emitReportGated(report, TB376FC_BT_ENG_MOUSE_REPORT_BYTES);
    svc->release();
}

void tb376fc_bt_hid_inject_consumer(const uint8_t report[TB376FC_BT_ENG_CONS_REPORT_BYTES]) {
    if (!report) return;
    Tb376fcBtHidService *svc = acquireBtHidService(false);
    if (!svc) return;
    (void)svc->emitReportGated(report, TB376FC_BT_ENG_CONS_REPORT_BYTES);
    svc->release();
}

int tb376fc_bt_hid_run_selftest(uint32_t mode) {
    if (tb376fc_bt_hid_start_services() != 0) return -1;
    IOSleep(50U);

    Tb376fcBtHidService *kbd = acquireBtHidService(false);
    Tb376fcBtHidService *mouse = acquireBtHidService(true);
    if (!kbd || !mouse) {
        if (kbd) kbd->release();
        if (mouse) mouse->release();
        return -1;
    }

    // 1. Keyboard + Consumer neutral/Shift tap loopback into IOHIDEventDriver
    const uint8_t kbdDown[9] = { 0x01U, 0x02U, 0x00U, static_cast<uint8_t>((mode >= 2U) ? 0x2CU : 0x00U), 0, 0, 0, 0, 0 };
    const uint8_t kbdUp[9]   = { 0x01U, 0x00U, 0x00U, 0, 0, 0, 0, 0, 0 };
    const uint8_t consUp[2]  = { 0x03U, 0x00U };
    const IOReturn r1 = kbd->emitReportGated(kbdDown, sizeof(kbdDown));
    IOSleep(15U);
    const IOReturn r2 = kbd->emitReportGated(kbdUp, sizeof(kbdUp));
    const IOReturn r3 = kbd->emitReportGated(consUp, sizeof(consUp));

    // 2. Relative Pointer (+6, +4) -> (-6, -4) zero-net cursor loopback into backboardd
    const uint8_t msFwd[8] = { 0x02U, 0x00U, 0x06U, 0x00U, 0x04U, 0x00U, 0x00U, 0x00U };
    const uint8_t msRev[8] = { 0x02U, 0x00U, 0xFAU, 0xFFU, 0xFCU, 0xFFU, 0x00U, 0x00U };
    const IOReturn r4 = mouse->emitReportGated(msFwd, sizeof(msFwd));
    IOSleep(15U);
    const IOReturn r5 = mouse->emitReportGated(msRev, sizeof(msRev));

    mouse->release();
    kbd->release();

    const bool ok = (r1 == kIOReturnSuccess && r2 == kIOReturnSuccess &&
                     r3 == kIOReturnSuccess && r4 == kIOReturnSuccess && r5 == kIOReturnSuccess);
    IOLog("[tb376fc-bt-hid] loopback selftest mode=%u ok=%d rc=(0x%x,0x%x,0x%x,0x%x,0x%x)\n",
          static_cast<unsigned>(mode), ok ? 1 : 0, r1, r2, r3, r4, r5);
    return ok ? 0 : -1;
}

} // extern "C"
