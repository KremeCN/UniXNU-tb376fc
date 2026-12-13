// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * TB376FC Unified Late OSMetaClass Registration Unit
 *
 * All TB376FC IOKit subclasses are compiled with __DATA,__mod_init_func stripped
 * and their static OSMetaClass constructors globalized as __GLOBAL__sub_I_*.
 * This module registers each driver's OSMetaClass on demand after its retained
 * Apple kext superclass (IOHIDFamily, IOStorageFamily, IOAudio2Family,
 * IOMobileFramebufferLegacy, IONVRAMController, IORTC, IOPMPowerSource) has
 * loaded and its gMetaClass identity has been verified.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/nvram/IONVRAMController.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <IOKit/rtc/IORTCController.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <kern/clock.h>
#include <libkern/OSReturn.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/kernel_mach_header.h>
#include <mach/kmod.h>
#include <mach/vm_prot.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern kern_return_t OSKextLoadKextWithIdentifier(const char *identifier);

extern void tb376fc_rtc_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcBacklight.cpp");
extern void tb376fc_pwr_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcSmartBattery.cpp");
extern void tb376fc_hid2_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcSensorsAndPeripherals.cpp");
extern void tb376fc_netstack_uc_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcNetworkStackUserClient.cpp");
extern void tb376fc_spmi_keys_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcSpmiKeys.cpp");
extern void tb376fc_novatek_touch_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcNovatekTouch.cpp");
extern void tb376fc_usb_otg_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcUsbOtg.cpp");
extern void tb376fc_dp_altmode_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcDpAltMode.cpp");
extern void tb376fc_dp_audio_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcDpAudio.cpp");
extern void tb376fc_nvram_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcNvramAndCow.cpp");
extern void m4_block_static_init(void) __asm__("__GLOBAL__sub_I_IOBlockStorageDevice.cpp");
extern void m4_ufs_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcUfsStorage.cpp");
extern void m4_ram_static_init(void) __asm__("__GLOBAL__sub_I_NativeRamBlock.cpp");

extern const uint8_t _IOHIDDevice_gMetaClass[] __asm__("__ZN11IOHIDDevice10gMetaClassE");
extern const uint8_t _IOMobileFramebufferLegacy_gMetaClass[]
    __asm__("__ZN25IOMobileFramebufferLegacy10gMetaClassE");
extern const uint8_t _IOAudio2Device_gMetaClass[] __asm__("__ZN14IOAudio2Device10gMetaClassE");

int tb376fc_rtc_ensure_registered(void);
bool tb376fc_pwr_ensure_registered(void);
int tb376fc_hid2_ensure_registered(void);
int tb376fc_netstack_uc_attach(void);
bool tb376fc_spmi_keys_ensure_registered(void);
bool tb376fc_hid_touch_ensure_registered(void);
bool tb376fc_usb_otg_ensure_registered(void);
bool tb376fc_dp_altmode_ensure_metaclass(void);
bool tb376fc_dp_audio_ensure_metaclass(void);
int tb376fc_nvram_ensure_registered(void);
const OSMetaClass *native_source_storage_parent(void);
bool m4_ufs_storage_registered(void);
bool m4_storage_register(const OSMetaClass *expectedParent,
                         bool storageModuleLoaded,
                         const char *moduleName);
}

bool m4_storage_after_load(kmod_info_t *module, bool started);

namespace {

constexpr uintptr_t kIoStorageFamilyDataParentOffset = 0x1D0u;
constexpr uint32_t kIoBlockStorageDeviceClassSize = 0x90u;

enum : uint32_t {
    kRegIdle       = 0u,
    kRegInProgress = 1u,
    kRegDone       = 2u,
    kRegFailed     = 3u,
};

uint32_t gRtcRegState = kRegIdle;
uint32_t gPwrRegState = kRegIdle;
uint32_t gHid2RegState = kRegIdle;
uint32_t gNetStackUcState = kRegIdle;
uint32_t gNetStackAttached = 0u;
uint32_t gSpmiKeysRegState = kRegIdle;
uint32_t gHidTouchRegState = kRegIdle;
uint32_t gOtgRegState = kRegIdle;
uint32_t gDpMetaRegState = kRegIdle;
uint32_t gDpAudMetaRegState = kRegIdle;
uint32_t gNvramRegState = kRegIdle;

const OSMetaClass *gRetainedStorageParent = nullptr;
uint32_t gStorageRegState = kRegIdle;

/*
 * Serializes late OSMetaClass registration without TOCTOU races:
 *  - returns  1 if registration is already completed (kRegDone),
 *  - returns  0 if permanently failed or a concurrent registrant did not succeed,
 *  - returns -1 if this caller won CAS (kRegIdle -> kRegInProgress) and owns the
 *    critical section (must transition state before returning).
 */
int acquireRegSlot(uint32_t *state, uint32_t waitSleepMs) {
    uint32_t st = __atomic_load_n(state, __ATOMIC_ACQUIRE);
    if (st == kRegDone) {
        return 1;
    }
    if (st == kRegFailed) {
        return 0;
    }
    if (st == kRegInProgress) {
        while ((st = __atomic_load_n(state, __ATOMIC_ACQUIRE)) == kRegInProgress) {
            IOSleep(waitSleepMs);
        }
        return (st == kRegDone) ? 1 : 0;
    }
    uint32_t expected = kRegIdle;
    if (!__atomic_compare_exchange_n(state, &expected, kRegInProgress, false,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while ((st = __atomic_load_n(state, __ATOMIC_ACQUIRE)) == kRegInProgress) {
            IOSleep(waitSleepMs);
        }
        return (st == kRegDone) ? 1 : 0;
    }
    return -1;
}

const OSMetaClass *lookupMeta(const char *name) {
    const OSSymbol *sym = OSSymbol::withCString(name);
    if (!sym) {
        return nullptr;
    }
    const OSMetaClass *meta = OSMetaClass::getMetaClassWithName(sym);
    sym->release();
    return meta;
}

bool waitForKextMeta(const char *kextId, const char *className, uint32_t timeoutMs) {
    if (lookupMeta(className) != nullptr) {
        return true;
    }
    (void)OSKextLoadKextWithIdentifier(kextId);
    uint64_t deadline = 0ULL;
    clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadline);
    while (lookupMeta(className) == nullptr && mach_absolute_time() < deadline) {
        IOSleep(5u);
    }
    return lookupMeta(className) != nullptr;
}

bool onNetworkStackPublished(void *target,
                             void *refCon,
                             IOService *newService,
                             IONotifier *notifier) {
    (void)target;
    (void)refCon;
    (void)notifier;
    if (!newService) {
        return true;
    }
    const bool ok = newService->setProperty("IOUserClientClass", "IONetworkStackUserClient");
    const uint32_t n = __atomic_add_fetch(&gNetStackAttached, 1u, __ATOMIC_RELAXED);
    if (n <= 4u) {
        IOLog("[tb376fc-netstack-uc] attached IOUserClientClass=IONetworkStackUserClient #%u ok=%d\n",
              n, ok ? 1 : 0);
    }
    return true;
}

}  // namespace

extern "C" int tb376fc_rtc_ensure_registered(void) {
    const int slot = acquireRegSlot(&gRtcRegState, 1u);
    if (slot >= 0) {
        return slot;
    }
    if (lookupMeta("Tb376fcPmk8550Rtc") != nullptr) {
        __atomic_store_n(&gRtcRegState, kRegDone, __ATOMIC_RELEASE);
        return 1;
    }
    const OSMetaClass *rtcBase = lookupMeta("IORTC");
    if (!rtcBase) {
        IOLog("[tb376fc-rtc] DEFER: IORTC not loaded yet\n");
        __atomic_store_n(&gRtcRegState, kRegIdle, __ATOMIC_RELEASE);
        return 0;
    }
    if (rtcBase != &IORTC::gMetaClass) {
        IOLog("[tb376fc-rtc] ERROR: IORTC gMetaClass mismatch (%p != %p)\n", rtcBase, &IORTC::gMetaClass);
        __atomic_store_n(&gRtcRegState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gRtcRegState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_rtc_static_init();
    }
    const bool modOk = OSMetaClass::checkModLoad(handle);
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *ourMeta = lookupMeta("Tb376fcPmk8550Rtc");
    if (!modOk || postRc != kOSReturnSuccess || !ourMeta || ourMeta->getSuperClass() != rtcBase) {
        IOLog("[tb376fc-rtc] ERROR: postModLoad failed ok=%d rc=0x%x meta=%p\n",
              modOk ? 1 : 0, static_cast<unsigned>(postRc), ourMeta);
        __atomic_store_n(&gRtcRegState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }
    __atomic_store_n(&gRtcRegState, kRegDone, __ATOMIC_RELEASE);
    return 1;
}

extern "C" bool tb376fc_pwr_ensure_registered(void) {
    const int slot = acquireRegSlot(&gPwrRegState, 1u);
    if (slot >= 0) {
        return slot != 0;
    }
    if (lookupMeta("Tb376fcSmartBattery") != nullptr) {
        __atomic_store_n(&gPwrRegState, kRegDone, __ATOMIC_RELEASE);
        return true;
    }
    const OSMetaClass *pmBase = lookupMeta("IOPMPowerSource");
    if (!pmBase) {
        IOLog("[tb376fc-pwr] DEFER: IOPMPowerSource not loaded yet\n");
        __atomic_store_n(&gPwrRegState, kRegIdle, __ATOMIC_RELEASE);
        return false;
    }
    if (pmBase != &IOPMPowerSource::gMetaClass) {
        IOLog("[tb376fc-pwr] ERROR: IOPMPowerSource gMetaClass mismatch (%p != %p)\n",
              pmBase, &IOPMPowerSource::gMetaClass);
        __atomic_store_n(&gPwrRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gPwrRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_pwr_static_init();
    }
    const bool modOk = OSMetaClass::checkModLoad(handle);
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *ourMeta = lookupMeta("Tb376fcSmartBattery");
    if (!modOk || postRc != kOSReturnSuccess || !ourMeta || ourMeta->getSuperClass() != pmBase) {
        IOLog("[tb376fc-pwr] ERROR: postModLoad failed ok=%d rc=0x%x meta=%p\n",
              modOk ? 1 : 0, static_cast<unsigned>(postRc), ourMeta);
        __atomic_store_n(&gPwrRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }
    __atomic_store_n(&gPwrRegState, kRegDone, __ATOMIC_RELEASE);
    return true;
}

extern "C" int tb376fc_netstack_uc_attach(void) {
    const int slot = acquireRegSlot(&gNetStackUcState, 1u);
    if (slot >= 0) {
        return slot;
    }

    uint32_t enabled = 1u;
    (void)PE_parse_boot_argn("tb376fc-netstack-uc", &enabled, sizeof(enabled));
    if (enabled == 0u) {
        IOLog("[tb376fc-netstack-uc] disabled by boot-arg tb376fc-netstack-uc=0\n");
        __atomic_store_n(&gNetStackUcState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }

    const OSMetaClass *ucBase = lookupMeta("IOUserClient");
    if (!ucBase || ucBase != &IOUserClient::gMetaClass) {
        IOLog("[tb376fc-netstack-uc] ERROR: IOUserClient meta mismatch (%p != %p)\n",
              ucBase, &IOUserClient::gMetaClass);
        __atomic_store_n(&gNetStackUcState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }

    if (lookupMeta("IONetworkStackUserClient") == nullptr) {
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (!handle) {
            __atomic_store_n(&gNetStackUcState, kRegFailed, __ATOMIC_RELEASE);
            return 0;
        }
        if (OSMetaClass::checkModLoad(handle)) {
            tb376fc_netstack_uc_static_init();
        }
        const bool modOk = OSMetaClass::checkModLoad(handle);
        const OSReturn postRc = OSMetaClass::postModLoad(handle);
        const OSMetaClass *ourMeta = lookupMeta("IONetworkStackUserClient");
        if (!modOk || postRc != kOSReturnSuccess || !ourMeta || ourMeta->getSuperClass() != ucBase) {
            IOLog("[tb376fc-netstack-uc] ERROR: postModLoad ok=%d rc=0x%x meta=%p\n",
                  modOk ? 1 : 0, static_cast<unsigned>(postRc), ourMeta);
            __atomic_store_n(&gNetStackUcState, kRegFailed, __ATOMIC_RELEASE);
            return 0;
        }
    }

    OSDictionary *match = IOService::serviceMatching("IONetworkStack");
    if (!match) {
        IOLog("[tb376fc-netstack-uc] ERROR: serviceMatching(IONetworkStack) NULL\n");
        __atomic_store_n(&gNetStackUcState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }
    IONotifier *notifier = IOService::addMatchingNotification(
        gIOPublishNotification, match, onNetworkStackPublished, nullptr, nullptr, 0);
    match->release();
    if (!notifier) {
        IOLog("[tb376fc-netstack-uc] ERROR: addMatchingNotification failed\n");
        __atomic_store_n(&gNetStackUcState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }

    __atomic_store_n(&gNetStackUcState, kRegDone, __ATOMIC_RELEASE);
    return 1;
}

extern "C" int tb376fc_hid2_ensure_registered(void) {
    const int slot = acquireRegSlot(&gHid2RegState, 1u);
    if (slot >= 0) {
        return slot;
    }
    if (lookupMeta("Tb376fcHid2Device") != nullptr) {
        __atomic_store_n(&gHid2RegState, kRegDone, __ATOMIC_RELEASE);
        return 1;
    }

    (void)waitForKextMeta("com.apple.iokit.IOHIDFamily", "IOHIDDevice", 6000u);
    const OSMetaClass *hidBase = lookupMeta("IOHIDDevice");
    const void *expectedMeta = static_cast<const void *>(_IOHIDDevice_gMetaClass);
    if (!hidBase) {
        IOLog("[tb376fc-hid2] DEFER: IOHIDDevice not loaded yet\n");
        __atomic_store_n(&gHid2RegState, kRegIdle, __ATOMIC_RELEASE);
        return 0;
    }
    if (static_cast<const void *>(hidBase) != expectedMeta) {
        IOLog("[tb376fc-hid2] ERROR: IOHIDDevice gMetaClass mismatch (%p != %p)\n", hidBase, expectedMeta);
        __atomic_store_n(&gHid2RegState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gHid2RegState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_hid2_static_init();
    }
    const bool modOk = OSMetaClass::checkModLoad(handle);
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *ourMeta = lookupMeta("Tb376fcHid2Device");
    if (!modOk || postRc != kOSReturnSuccess || !ourMeta || ourMeta->getSuperClass() != hidBase) {
        IOLog("[tb376fc-hid2] ERROR: postModLoad failed ok=%d rc=0x%x meta=%p\n",
              modOk ? 1 : 0, static_cast<unsigned>(postRc), ourMeta);
        __atomic_store_n(&gHid2RegState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }

    __atomic_store_n(&gHid2RegState, kRegDone, __ATOMIC_RELEASE);
    return 1;
}

extern "C" bool tb376fc_spmi_keys_ensure_registered(void) {
    const int slot = acquireRegSlot(&gSpmiKeysRegState, 1u);
    if (slot >= 0) {
        return slot != 0;
    }
    if (lookupMeta("Tb376fcSpmiKeysService") != nullptr) {
        __atomic_store_n(&gSpmiKeysRegState, kRegDone, __ATOMIC_RELEASE);
        return true;
    }

    (void)waitForKextMeta("com.apple.iokit.IOHIDFamily", "IOHIDDevice", 6000u);
    const OSMetaClass *hidBase = lookupMeta("IOHIDDevice");
    const void *expectedMeta = static_cast<const void *>(_IOHIDDevice_gMetaClass);
    if (!hidBase) {
        IOLog("[tb376fc-keys] DEFER: IOHIDDevice not loaded yet\n");
        __atomic_store_n(&gSpmiKeysRegState, kRegIdle, __ATOMIC_RELEASE);
        return false;
    }
    if (static_cast<const void *>(hidBase) != expectedMeta) {
        IOLog("[tb376fc-keys] ERROR: IOHIDDevice gMetaClass mismatch (%p != %p)\n", hidBase, expectedMeta);
        __atomic_store_n(&gSpmiKeysRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gSpmiKeysRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_spmi_keys_static_init();
    }
    const bool modOk = OSMetaClass::checkModLoad(handle);
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *ourMeta = lookupMeta("Tb376fcSpmiKeysService");
    if (!modOk || postRc != kOSReturnSuccess || !ourMeta || ourMeta->getSuperClass() != hidBase) {
        IOLog("[tb376fc-keys] ERROR: postModLoad failed ok=%d rc=0x%x meta=%p\n",
              modOk ? 1 : 0, static_cast<unsigned>(postRc), ourMeta);
        __atomic_store_n(&gSpmiKeysRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }

    __atomic_store_n(&gSpmiKeysRegState, kRegDone, __ATOMIC_RELEASE);
    return true;
}

extern "C" bool tb376fc_hid_touch_ensure_registered(void) {
    const int slot = acquireRegSlot(&gHidTouchRegState, 1u);
    if (slot >= 0) {
        return slot != 0;
    }
    if (lookupMeta("Tb376fcNovatekTouchService") != nullptr) {
        __atomic_store_n(&gHidTouchRegState, kRegDone, __ATOMIC_RELEASE);
        return true;
    }

    (void)waitForKextMeta("com.apple.iokit.IOHIDFamily", "IOHIDDevice", 6000u);
    const OSMetaClass *hidBase = lookupMeta("IOHIDDevice");
    const void *expectedMeta = static_cast<const void *>(_IOHIDDevice_gMetaClass);
    if (!hidBase) {
        IOLog("[tb376fc-touch] DEFER: IOHIDDevice not loaded yet\n");
        __atomic_store_n(&gHidTouchRegState, kRegIdle, __ATOMIC_RELEASE);
        return false;
    }
    if (static_cast<const void *>(hidBase) != expectedMeta) {
        IOLog("[tb376fc-touch] ERROR: IOHIDDevice gMetaClass mismatch (%p != %p)\n", hidBase, expectedMeta);
        __atomic_store_n(&gHidTouchRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gHidTouchRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_novatek_touch_static_init();
    }
    const bool modOk = OSMetaClass::checkModLoad(handle);
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *touchMeta = lookupMeta("Tb376fcNovatekTouchService");
    if (!modOk || postRc != kOSReturnSuccess || !touchMeta || touchMeta->getSuperClass() != hidBase) {
        IOLog("[tb376fc-touch] ERROR: postModLoad failed ok=%d rc=0x%x meta=%p\n",
              modOk ? 1 : 0, static_cast<unsigned>(postRc), touchMeta);
        __atomic_store_n(&gHidTouchRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }

    __atomic_store_n(&gHidTouchRegState, kRegDone, __ATOMIC_RELEASE);
    return true;
}

extern "C" bool tb376fc_usb_otg_ensure_registered(void) {
    const int slot = acquireRegSlot(&gOtgRegState, 5u);
    if (slot >= 0) {
        return slot != 0;
    }
    if (lookupMeta("Tb376fcUsbOtgService") != nullptr &&
        lookupMeta("Tb376fcUsbMscBlockDevice") != nullptr &&
        lookupMeta("Tb376fcUsbHidDevice") != nullptr) {
        __atomic_store_n(&gOtgRegState, kRegDone, __ATOMIC_RELEASE);
        return true;
    }

    const OSMetaClass *svcMeta = lookupMeta("IOService");
    if (!svcMeta || svcMeta != &IOService::gMetaClass) {
        IOLog("[tb376fc-otg] ERROR: IOService meta=%p\n", svcMeta);
        __atomic_store_n(&gOtgRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }

    if (lookupMeta("IOBlockStorageDevice") == nullptr) {
        (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IOStorageFamily");
    }
    if (lookupMeta("IOHIDDevice") == nullptr) {
        (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
    }
    uint64_t deadline = 0ULL;
    clock_interval_to_deadline(12000u, kMillisecondScale, &deadline);
    while ((lookupMeta("UniXNUBlockStorageDevice") == nullptr ||
            lookupMeta("IOBlockStorageDevice") == nullptr ||
            lookupMeta("IOHIDDevice") == nullptr) &&
           mach_absolute_time() < deadline) {
        IOSleep(10u);
    }

    const OSMetaClass *blkBase = lookupMeta("UniXNUBlockStorageDevice");
    const OSMetaClass *hidBase = lookupMeta("IOHIDDevice");
    const void *expHid = static_cast<const void *>(_IOHIDDevice_gMetaClass);
    if (!blkBase || !hidBase) {
        IOLog("[tb376fc-otg] DEFER: bases blk=%p hid=%p not loaded yet\n", blkBase, hidBase);
        __atomic_store_n(&gOtgRegState, kRegIdle, __ATOMIC_RELEASE);
        return false;
    }
    if (blkBase != &IOBlockStorageDevice::gMetaClass ||
        static_cast<const void *>(hidBase) != expHid) {
        IOLog("[tb376fc-otg] ERROR: bases blk=%p hid=%p expHid=%p\n", blkBase, hidBase, expHid);
        __atomic_store_n(&gOtgRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gOtgRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_usb_otg_static_init();
    }
    const bool modOk = OSMetaClass::checkModLoad(handle);
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *otgMeta = lookupMeta("Tb376fcUsbOtgService");
    const OSMetaClass *mscMeta = lookupMeta("Tb376fcUsbMscBlockDevice");
    const OSMetaClass *usbHidMeta = lookupMeta("Tb376fcUsbHidDevice");
    if (!modOk || postRc != kOSReturnSuccess ||
        !otgMeta || otgMeta->getSuperClass() != svcMeta ||
        !mscMeta || mscMeta->getSuperClass() != blkBase ||
        !usbHidMeta || usbHidMeta->getSuperClass() != hidBase) {
        IOLog("[tb376fc-otg] ERROR: postModLoad ok=%d rc=0x%x otg=%p msc=%p hid=%p\n",
              modOk ? 1 : 0, static_cast<unsigned>(postRc), otgMeta, mscMeta, usbHidMeta);
        __atomic_store_n(&gOtgRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }

    __atomic_store_n(&gOtgRegState, kRegDone, __ATOMIC_RELEASE);
    return true;
}

extern "C" bool tb376fc_dp_altmode_ensure_metaclass(void) {
    const int slot = acquireRegSlot(&gDpMetaRegState, 1u);
    if (slot >= 0) {
        return slot != 0;
    }
    if (lookupMeta("Tb376fcExternalDisplay") != nullptr) {
        __atomic_store_n(&gDpMetaRegState, kRegDone, __ATOMIC_RELEASE);
        return true;
    }

    (void)waitForKextMeta("com.apple.iokit.IOMobileGraphicsFamily", "IOMobileFramebufferLegacy", 6000u);
    const OSMetaClass *baseMeta = lookupMeta("IOMobileFramebufferLegacy");
    const void *expBase = static_cast<const void *>(_IOMobileFramebufferLegacy_gMetaClass);
    if (!baseMeta) {
        // Never permanently latch kRegFailed when IOMobileGraphicsFamily has not loaded yet;
        // reset to kRegIdle so subsequent DP hotplug attempts can retry cleanly.
        IOLog("[tb376fc-dp-ext] DEFER: IOMobileFramebufferLegacy not loaded yet\n");
        __atomic_store_n(&gDpMetaRegState, kRegIdle, __ATOMIC_RELEASE);
        return false;
    }
    if (static_cast<const void *>(baseMeta) != expBase) {
        IOLog("[tb376fc-dp-ext] ERR: IOMobileFramebufferLegacy meta %p != %p\n", baseMeta, expBase);
        __atomic_store_n(&gDpMetaRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gDpMetaRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_dp_altmode_static_init();
    }
    const bool modOk = OSMetaClass::checkModLoad(handle);
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *ourMeta = lookupMeta("Tb376fcExternalDisplay");
    if (!modOk || postRc != kOSReturnSuccess || !ourMeta || ourMeta->getSuperClass() != baseMeta) {
        IOLog("[tb376fc-dp-ext] ERR: postModLoad ok=%d rc=0x%x meta=%p\n",
              modOk ? 1 : 0, static_cast<unsigned>(postRc), ourMeta);
        __atomic_store_n(&gDpMetaRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }
    __atomic_store_n(&gDpMetaRegState, kRegDone, __ATOMIC_RELEASE);
    return true;
}

extern "C" bool tb376fc_dp_audio_ensure_metaclass(void) {
    const int slot = acquireRegSlot(&gDpAudMetaRegState, 2u);
    if (slot >= 0) {
        return slot != 0;
    }
    if (lookupMeta("Tb376fcDpAudio2Device") != nullptr) {
        __atomic_store_n(&gDpAudMetaRegState, kRegDone, __ATOMIC_RELEASE);
        return true;
    }

    (void)waitForKextMeta("com.apple.iokit.IOAudio2Family", "IOAudio2Device", 6000u);
    const OSMetaClass *baseMeta = lookupMeta("IOAudio2Device");
    const void *expBase = static_cast<const void *>(_IOAudio2Device_gMetaClass);
    if (!baseMeta) {
        IOLog("[tb376fc-dp-aud] DEFER: IOAudio2Device not loaded yet\n");
        __atomic_store_n(&gDpAudMetaRegState, kRegIdle, __ATOMIC_RELEASE);
        return false;
    }
    if (static_cast<const void *>(baseMeta) != expBase || baseMeta->getClassSize() != 0xe8u) {
        IOLog("[tb376fc-dp-aud] ERR: IOAudio2Device meta %p != %p\n", baseMeta, expBase);
        __atomic_store_n(&gDpAudMetaRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gDpAudMetaRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_dp_audio_static_init();
    }
    const bool modOk = OSMetaClass::checkModLoad(handle);
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *ourMeta = lookupMeta("Tb376fcDpAudio2Device");
    if (!modOk || postRc != kOSReturnSuccess || !ourMeta || ourMeta->getSuperClass() != baseMeta) {
        IOLog("[tb376fc-dp-aud] ERR: postModLoad ok=%d rc=0x%x meta=%p\n",
              modOk ? 1 : 0, static_cast<unsigned>(postRc), ourMeta);
        __atomic_store_n(&gDpAudMetaRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }
    __atomic_store_n(&gDpAudMetaRegState, kRegDone, __ATOMIC_RELEASE);
    return true;
}

extern "C" int tb376fc_nvram_ensure_registered(void) {
    const int slot = acquireRegSlot(&gNvramRegState, 1u);
    if (slot >= 0) {
        return slot;
    }
    if (lookupMeta("Tb376fcNvramController") != nullptr) {
        __atomic_store_n(&gNvramRegState, kRegDone, __ATOMIC_RELEASE);
        return 1;
    }

    const OSMetaClass *nvBase = lookupMeta("IONVRAMController");
    if (!nvBase) {
        IOLog("[tb376fc-nvram] DEFER: IONVRAMController not loaded yet\n");
        __atomic_store_n(&gNvramRegState, kRegIdle, __ATOMIC_RELEASE);
        return 0;
    }
    if (nvBase != &IONVRAMController::gMetaClass) {
        IOLog("[tb376fc-nvram] ERROR: IONVRAMController gMetaClass mismatch (%p != %p)\n",
              nvBase, &IONVRAMController::gMetaClass);
        __atomic_store_n(&gNvramRegState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gNvramRegState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_nvram_static_init();
    }
    const bool modOk = OSMetaClass::checkModLoad(handle);
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *ourMeta = lookupMeta("Tb376fcNvramController");
    if (!modOk || postRc != kOSReturnSuccess || !ourMeta || ourMeta->getSuperClass() != nvBase) {
        IOLog("[tb376fc-nvram] ERROR: postModLoad failed ok=%d rc=0x%x meta=%p\n",
              modOk ? 1 : 0, static_cast<unsigned>(postRc), ourMeta);
        __atomic_store_n(&gNvramRegState, kRegFailed, __ATOMIC_RELEASE);
        return 0;
    }
    __atomic_store_n(&gNvramRegState, kRegDone, __ATOMIC_RELEASE);
    return 1;
}

extern "C" const OSMetaClass *native_source_storage_parent(void) {
    const OSMetaClass *parent = __atomic_load_n(&gRetainedStorageParent, __ATOMIC_ACQUIRE);
    if (__atomic_load_n(&gStorageRegState, __ATOMIC_ACQUIRE) != kRegInProgress || !parent ||
        lookupMeta("IOBlockStorageDevice") != parent) {
        panic("TB376FC UFS storage: invalid late parent resolver state");
    }
    return parent;
}

extern "C" bool m4_ufs_storage_registered(void) {
    return __atomic_load_n(&gStorageRegState, __ATOMIC_ACQUIRE) == kRegDone;
}

extern "C" bool m4_storage_register(const OSMetaClass *expectedParent,
                                    bool storageModuleLoaded,
                                    const char *moduleName) {
    if (!storageModuleLoaded || !moduleName || !*moduleName || !expectedParent) {
        return false;
    }
    uint32_t expected = kRegIdle;
    if (!__atomic_compare_exchange_n(&gStorageRegState, &expected, kRegInProgress, false,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return false;
    }
    if (lookupMeta("IOBlockStorageDevice") != expectedParent ||
        expectedParent->getClassSize() != kIoBlockStorageDeviceClassSize ||
        expectedParent->getSuperClass() != &IOService::gMetaClass ||
        lookupMeta("UniXNUBlockStorageDevice") || lookupMeta("Tb376fcUfsWindowDevice") ||
        lookupMeta("Tb376fcUfsDataWindowDevice") || lookupMeta("NativeRamBlock")) {
        __atomic_store_n(&gStorageRegState, kRegIdle, __ATOMIC_RELEASE);
        return false;
    }
    void *handle = OSMetaClass::preModLoad(moduleName);
    if (!handle) {
        __atomic_store_n(&gStorageRegState, kRegIdle, __ATOMIC_RELEASE);
        return false;
    }
    __atomic_store_n(&gRetainedStorageParent, expectedParent, __ATOMIC_RELEASE);
    m4_block_static_init();
    if (OSMetaClass::checkModLoad(handle)) {
        m4_ufs_static_init();
    }
    if (OSMetaClass::checkModLoad(handle)) {
        m4_ram_static_init();
    }
    const bool good = OSMetaClass::checkModLoad(handle);
    const OSReturn result = OSMetaClass::postModLoad(handle);
    if (!good || result != kOSReturnSuccess || lookupMeta("IOBlockStorageDevice") != expectedParent) {
        __atomic_store_n(&gStorageRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }
    const OSMetaClass *base = lookupMeta("UniXNUBlockStorageDevice");
    const OSMetaClass *ufsWin = lookupMeta("Tb376fcUfsWindowDevice");
    const OSMetaClass *ufsDataWin = lookupMeta("Tb376fcUfsDataWindowDevice");
    const OSMetaClass *ram = lookupMeta("NativeRamBlock");
    if (base != &IOBlockStorageDevice::gMetaClass ||
        base->getSuperClass() != expectedParent ||
        base->getClassSize() != sizeof(IOBlockStorageDevice) ||
        !ufsWin || ufsWin->getSuperClass() != base ||
        !ufsDataWin || ufsDataWin->getSuperClass() != base ||
        !ram || ram->getSuperClass() != base) {
        __atomic_store_n(&gStorageRegState, kRegFailed, __ATOMIC_RELEASE);
        return false;
    }
    __atomic_store_n(&gStorageRegState, kRegDone, __ATOMIC_RELEASE);
    return true;
}

bool m4_storage_after_load(kmod_info_t *module, bool started) {
    if (!module || !started || !module->address ||
        strcmp(module->name, "com.apple.iokit.IOStorageFamily") != 0) {
        return false;
    }
    auto *header = reinterpret_cast<kernel_mach_header_t *>(module->address);
    auto *data = getsegbynamefromheader(header, "__DATA");
    if (!data || !(data->initprot & VM_PROT_READ) || (data->initprot & VM_PROT_EXECUTE)) {
        return false;
    }
    if (data->vmsize < kIoStorageFamilyDataParentOffset + sizeof(OSMetaClass)) {
        return false;
    }
    const auto *parent =
        reinterpret_cast<const OSMetaClass *>(data->vmaddr + kIoStorageFamilyDataParentOffset);
    if (lookupMeta("IOBlockStorageDevice") != parent) {
        return false;
    }
    return m4_storage_register(parent, true, module->name);
}
