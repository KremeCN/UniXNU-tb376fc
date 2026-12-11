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

uint32_t gRtcRegState = 0u;
uint32_t gPwrRegState = 0u;
uint32_t gHid2RegState = 0u;
uint32_t gNetStackUcState = 0u;
uint32_t gNetStackAttached = 0u;
uint32_t gSpmiKeysRegState = 0u;
uint32_t gHidTouchRegState = 0u;
uint32_t gOtgRegState = 0u;
uint32_t gDpMetaRegState = 0u;
uint32_t gDpAudMetaRegState = 0u;
uint32_t gNvramRegState = 0u;

const OSMetaClass *gRetainedStorageParent = nullptr;
uint32_t gStorageRegState = 0u;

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
    const uint32_t st = __atomic_load_n(&gRtcRegState, __ATOMIC_ACQUIRE);
    if (st == 2u) return 1;
    if (st == 3u) return 0;
    if (lookupMeta("Tb376fcPmk8550Rtc") != nullptr) {
        __atomic_store_n(&gRtcRegState, 2u, __ATOMIC_RELEASE);
        return 1;
    }
    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gRtcRegState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gRtcRegState, __ATOMIC_ACQUIRE) == 1u) {
            IOSleep(1u);
        }
        return (__atomic_load_n(&gRtcRegState, __ATOMIC_ACQUIRE) == 2u) ? 1 : 0;
    }
    const OSMetaClass *rtcBase = lookupMeta("IORTC");
    if (!rtcBase || rtcBase != &IORTC::gMetaClass) {
        IOLog("[tb376fc-rtc] ERROR: IORTC gMetaClass mismatch (%p != %p)\n", rtcBase, &IORTC::gMetaClass);
        __atomic_store_n(&gRtcRegState, 3u, __ATOMIC_RELEASE);
        return 0;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gRtcRegState, 3u, __ATOMIC_RELEASE);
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
        __atomic_store_n(&gRtcRegState, 3u, __ATOMIC_RELEASE);
        return 0;
    }
    __atomic_store_n(&gRtcRegState, 2u, __ATOMIC_RELEASE);
    return 1;
}

extern "C" bool tb376fc_pwr_ensure_registered(void) {
    const uint32_t st = __atomic_load_n(&gPwrRegState, __ATOMIC_ACQUIRE);
    if (st == 2u) return true;
    if (st == 3u) return false;
    if (lookupMeta("Tb376fcSmartBattery") != nullptr) {
        __atomic_store_n(&gPwrRegState, 2u, __ATOMIC_RELEASE);
        return true;
    }
    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gPwrRegState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gPwrRegState, __ATOMIC_ACQUIRE) == 1u) {
            IOSleep(1u);
        }
        return __atomic_load_n(&gPwrRegState, __ATOMIC_ACQUIRE) == 2u;
    }
    const OSMetaClass *pmBase = lookupMeta("IOPMPowerSource");
    if (!pmBase || pmBase != &IOPMPowerSource::gMetaClass) {
        IOLog("[tb376fc-pwr] ERROR: IOPMPowerSource gMetaClass mismatch (%p != %p)\n",
              pmBase, &IOPMPowerSource::gMetaClass);
        __atomic_store_n(&gPwrRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gPwrRegState, 3u, __ATOMIC_RELEASE);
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
        __atomic_store_n(&gPwrRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }
    __atomic_store_n(&gPwrRegState, 2u, __ATOMIC_RELEASE);
    return true;
}

extern "C" int tb376fc_netstack_uc_attach(void) {
    const uint32_t st = __atomic_load_n(&gNetStackUcState, __ATOMIC_ACQUIRE);
    if (st == 2u) return 1;
    if (st == 3u) return 0;

    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gNetStackUcState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gNetStackUcState, __ATOMIC_ACQUIRE) == 1u) {
            IOSleep(1u);
        }
        return (__atomic_load_n(&gNetStackUcState, __ATOMIC_ACQUIRE) == 2u) ? 1 : 0;
    }

    uint32_t enabled = 1u;
    (void)PE_parse_boot_argn("tb376fc-netstack-uc", &enabled, sizeof(enabled));
    if (enabled == 0u) {
        IOLog("[tb376fc-netstack-uc] disabled by boot-arg tb376fc-netstack-uc=0\n");
        __atomic_store_n(&gNetStackUcState, 3u, __ATOMIC_RELEASE);
        return 0;
    }

    const OSMetaClass *ucBase = lookupMeta("IOUserClient");
    if (!ucBase || ucBase != &IOUserClient::gMetaClass) {
        IOLog("[tb376fc-netstack-uc] ERROR: IOUserClient meta mismatch (%p != %p)\n",
              ucBase, &IOUserClient::gMetaClass);
        __atomic_store_n(&gNetStackUcState, 3u, __ATOMIC_RELEASE);
        return 0;
    }

    if (lookupMeta("IONetworkStackUserClient") == nullptr) {
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (!handle) {
            __atomic_store_n(&gNetStackUcState, 3u, __ATOMIC_RELEASE);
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
            __atomic_store_n(&gNetStackUcState, 3u, __ATOMIC_RELEASE);
            return 0;
        }
    }

    OSDictionary *match = IOService::serviceMatching("IONetworkStack");
    if (!match) {
        IOLog("[tb376fc-netstack-uc] ERROR: serviceMatching(IONetworkStack) NULL\n");
        __atomic_store_n(&gNetStackUcState, 3u, __ATOMIC_RELEASE);
        return 0;
    }
    IONotifier *notifier = IOService::addMatchingNotification(
        gIOPublishNotification, match, onNetworkStackPublished, nullptr, nullptr, 0);
    match->release();
    if (!notifier) {
        IOLog("[tb376fc-netstack-uc] ERROR: addMatchingNotification failed\n");
        __atomic_store_n(&gNetStackUcState, 3u, __ATOMIC_RELEASE);
        return 0;
    }

    __atomic_store_n(&gNetStackUcState, 2u, __ATOMIC_RELEASE);
    return 1;
}

extern "C" int tb376fc_hid2_ensure_registered(void) {
    const uint32_t st = __atomic_load_n(&gHid2RegState, __ATOMIC_ACQUIRE);
    if (st == 2u) return 1;
    if (st == 3u) return 0;
    if (lookupMeta("Tb376fcHid2Device") != nullptr) {
        __atomic_store_n(&gHid2RegState, 2u, __ATOMIC_RELEASE);
        return 1;
    }

    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gHid2RegState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gHid2RegState, __ATOMIC_ACQUIRE) == 1u) {
            IOSleep(1u);
        }
        return (__atomic_load_n(&gHid2RegState, __ATOMIC_ACQUIRE) == 2u) ? 1 : 0;
    }

    (void)waitForKextMeta("com.apple.iokit.IOHIDFamily", "IOHIDDevice", 6000u);
    const OSMetaClass *hidBase = lookupMeta("IOHIDDevice");
    const void *expectedMeta = static_cast<const void *>(_IOHIDDevice_gMetaClass);
    if (!hidBase || static_cast<const void *>(hidBase) != expectedMeta) {
        IOLog("[tb376fc-hid2] ERROR: IOHIDDevice gMetaClass mismatch (%p != %p)\n", hidBase, expectedMeta);
        __atomic_store_n(&gHid2RegState, 3u, __ATOMIC_RELEASE);
        return 0;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gHid2RegState, 3u, __ATOMIC_RELEASE);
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
        __atomic_store_n(&gHid2RegState, 3u, __ATOMIC_RELEASE);
        return 0;
    }

    __atomic_store_n(&gHid2RegState, 2u, __ATOMIC_RELEASE);
    return 1;
}

extern "C" bool tb376fc_spmi_keys_ensure_registered(void) {
    const uint32_t st = __atomic_load_n(&gSpmiKeysRegState, __ATOMIC_ACQUIRE);
    if (st == 2u) return true;
    if (st == 3u) return false;
    if (lookupMeta("Tb376fcSpmiKeysService") != nullptr) {
        __atomic_store_n(&gSpmiKeysRegState, 2u, __ATOMIC_RELEASE);
        return true;
    }

    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gSpmiKeysRegState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gSpmiKeysRegState, __ATOMIC_ACQUIRE) == 1u) {
            IOSleep(1u);
        }
        return __atomic_load_n(&gSpmiKeysRegState, __ATOMIC_ACQUIRE) == 2u;
    }

    (void)waitForKextMeta("com.apple.iokit.IOHIDFamily", "IOHIDDevice", 6000u);
    const OSMetaClass *hidBase = lookupMeta("IOHIDDevice");
    const void *expectedMeta = static_cast<const void *>(_IOHIDDevice_gMetaClass);
    if (!hidBase || static_cast<const void *>(hidBase) != expectedMeta) {
        IOLog("[tb376fc-keys] ERROR: IOHIDDevice gMetaClass mismatch (%p != %p)\n", hidBase, expectedMeta);
        __atomic_store_n(&gSpmiKeysRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gSpmiKeysRegState, 3u, __ATOMIC_RELEASE);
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
        __atomic_store_n(&gSpmiKeysRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }

    __atomic_store_n(&gSpmiKeysRegState, 2u, __ATOMIC_RELEASE);
    return true;
}

extern "C" bool tb376fc_hid_touch_ensure_registered(void) {
    const uint32_t st = __atomic_load_n(&gHidTouchRegState, __ATOMIC_ACQUIRE);
    if (st == 2u) return true;
    if (st == 3u) return false;
    if (lookupMeta("Tb376fcNovatekTouchService") != nullptr) {
        __atomic_store_n(&gHidTouchRegState, 2u, __ATOMIC_RELEASE);
        return true;
    }

    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gHidTouchRegState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gHidTouchRegState, __ATOMIC_ACQUIRE) == 1u) {
            IOSleep(1u);
        }
        return __atomic_load_n(&gHidTouchRegState, __ATOMIC_ACQUIRE) == 2u;
    }

    (void)waitForKextMeta("com.apple.iokit.IOHIDFamily", "IOHIDDevice", 6000u);
    const OSMetaClass *hidBase = lookupMeta("IOHIDDevice");
    const void *expectedMeta = static_cast<const void *>(_IOHIDDevice_gMetaClass);
    if (!hidBase || static_cast<const void *>(hidBase) != expectedMeta) {
        IOLog("[tb376fc-touch] ERROR: IOHIDDevice gMetaClass mismatch (%p != %p)\n", hidBase, expectedMeta);
        __atomic_store_n(&gHidTouchRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gHidTouchRegState, 3u, __ATOMIC_RELEASE);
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
        __atomic_store_n(&gHidTouchRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }

    __atomic_store_n(&gHidTouchRegState, 2u, __ATOMIC_RELEASE);
    return true;
}

extern "C" bool tb376fc_usb_otg_ensure_registered(void) {
    const uint32_t st = __atomic_load_n(&gOtgRegState, __ATOMIC_ACQUIRE);
    if (st == 2u) return true;
    if (st == 3u) return false;
    if (lookupMeta("Tb376fcUsbOtgService") != nullptr &&
        lookupMeta("Tb376fcUsbMscBlockDevice") != nullptr &&
        lookupMeta("Tb376fcUsbHidDevice") != nullptr) {
        __atomic_store_n(&gOtgRegState, 2u, __ATOMIC_RELEASE);
        return true;
    }

    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gOtgRegState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gOtgRegState, __ATOMIC_ACQUIRE) == 1u) {
            IOSleep(5u);
        }
        return __atomic_load_n(&gOtgRegState, __ATOMIC_ACQUIRE) == 2u;
    }

    const OSMetaClass *svcMeta = lookupMeta("IOService");
    if (!svcMeta || svcMeta != &IOService::gMetaClass) {
        IOLog("[tb376fc-otg] ERROR: IOService meta=%p\n", svcMeta);
        __atomic_store_n(&gOtgRegState, 3u, __ATOMIC_RELEASE);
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
    if (!blkBase || blkBase != &IOBlockStorageDevice::gMetaClass ||
        !hidBase || static_cast<const void *>(hidBase) != expHid) {
        IOLog("[tb376fc-otg] ERROR: bases blk=%p hid=%p expHid=%p\n", blkBase, hidBase, expHid);
        __atomic_store_n(&gOtgRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gOtgRegState, 3u, __ATOMIC_RELEASE);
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
        __atomic_store_n(&gOtgRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }

    __atomic_store_n(&gOtgRegState, 2u, __ATOMIC_RELEASE);
    return true;
}

extern "C" bool tb376fc_dp_altmode_ensure_metaclass(void) {
    const uint32_t st = __atomic_load_n(&gDpMetaRegState, __ATOMIC_ACQUIRE);
    if (st == 2u) return true;
    if (st == 3u) return false;
    if (lookupMeta("Tb376fcExternalDisplay") != nullptr) {
        __atomic_store_n(&gDpMetaRegState, 2u, __ATOMIC_RELEASE);
        return true;
    }

    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gDpMetaRegState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gDpMetaRegState, __ATOMIC_ACQUIRE) == 1u) {
            IOSleep(1u);
        }
        return __atomic_load_n(&gDpMetaRegState, __ATOMIC_ACQUIRE) == 2u;
    }

    const OSMetaClass *baseMeta = lookupMeta("IOMobileFramebufferLegacy");
    const void *expBase = static_cast<const void *>(_IOMobileFramebufferLegacy_gMetaClass);
    if (!baseMeta || static_cast<const void *>(baseMeta) != expBase) {
        IOLog("[tb376fc-dp-ext] ERR: IOMobileFramebufferLegacy meta %p != %p\n", baseMeta, expBase);
        __atomic_store_n(&gDpMetaRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gDpMetaRegState, 3u, __ATOMIC_RELEASE);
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
        __atomic_store_n(&gDpMetaRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }
    __atomic_store_n(&gDpMetaRegState, 2u, __ATOMIC_RELEASE);
    return true;
}

extern "C" bool tb376fc_dp_audio_ensure_metaclass(void) {
    const uint32_t st = __atomic_load_n(&gDpAudMetaRegState, __ATOMIC_ACQUIRE);
    if (st == 2u) return true;
    if (st == 3u) return false;
    if (lookupMeta("Tb376fcDpAudio2Device") != nullptr) {
        __atomic_store_n(&gDpAudMetaRegState, 2u, __ATOMIC_RELEASE);
        return true;
    }

    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gDpAudMetaRegState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gDpAudMetaRegState, __ATOMIC_ACQUIRE) == 1u) {
            IOSleep(2u);
        }
        return __atomic_load_n(&gDpAudMetaRegState, __ATOMIC_ACQUIRE) == 2u;
    }

    (void)waitForKextMeta("com.apple.iokit.IOAudio2Family", "IOAudio2Device", 6000u);
    const OSMetaClass *baseMeta = lookupMeta("IOAudio2Device");
    const void *expBase = static_cast<const void *>(_IOAudio2Device_gMetaClass);
    if (!baseMeta || static_cast<const void *>(baseMeta) != expBase || baseMeta->getClassSize() != 0xe8u) {
        IOLog("[tb376fc-dp-aud] ERR: IOAudio2Device meta %p != %p\n", baseMeta, expBase);
        __atomic_store_n(&gDpAudMetaRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gDpAudMetaRegState, 3u, __ATOMIC_RELEASE);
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
        __atomic_store_n(&gDpAudMetaRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }
    __atomic_store_n(&gDpAudMetaRegState, 2u, __ATOMIC_RELEASE);
    return true;
}

extern "C" int tb376fc_nvram_ensure_registered(void) {
    const uint32_t st = __atomic_load_n(&gNvramRegState, __ATOMIC_ACQUIRE);
    if (st == 2u) return 1;
    if (st == 3u) return 0;
    if (lookupMeta("Tb376fcNvramController") != nullptr) {
        __atomic_store_n(&gNvramRegState, 2u, __ATOMIC_RELEASE);
        return 1;
    }

    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gNvramRegState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gNvramRegState, __ATOMIC_ACQUIRE) == 1u) {
            IOSleep(1u);
        }
        return (__atomic_load_n(&gNvramRegState, __ATOMIC_ACQUIRE) == 2u) ? 1 : 0;
    }

    const OSMetaClass *nvBase = lookupMeta("IONVRAMController");
    if (!nvBase || nvBase != &IONVRAMController::gMetaClass) {
        IOLog("[tb376fc-nvram] ERROR: IONVRAMController gMetaClass mismatch (%p != %p)\n",
              nvBase, &IONVRAMController::gMetaClass);
        __atomic_store_n(&gNvramRegState, 3u, __ATOMIC_RELEASE);
        return 0;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gNvramRegState, 3u, __ATOMIC_RELEASE);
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
        __atomic_store_n(&gNvramRegState, 3u, __ATOMIC_RELEASE);
        return 0;
    }
    __atomic_store_n(&gNvramRegState, 2u, __ATOMIC_RELEASE);
    return 1;
}

extern "C" const OSMetaClass *native_source_storage_parent(void) {
    if (__atomic_load_n(&gStorageRegState, __ATOMIC_ACQUIRE) != 1u || !gRetainedStorageParent ||
        lookupMeta("IOBlockStorageDevice") != gRetainedStorageParent) {
        panic("TB376FC UFS storage: invalid late parent resolver state");
    }
    return gRetainedStorageParent;
}

extern "C" bool m4_ufs_storage_registered(void) {
    return __atomic_load_n(&gStorageRegState, __ATOMIC_ACQUIRE) == 2u;
}

extern "C" bool m4_storage_register(const OSMetaClass *expectedParent,
                                    bool storageModuleLoaded,
                                    const char *moduleName) {
    if (__atomic_load_n(&gStorageRegState, __ATOMIC_ACQUIRE) != 0u || !storageModuleLoaded ||
        !moduleName || !*moduleName || !expectedParent ||
        lookupMeta("IOBlockStorageDevice") != expectedParent ||
        expectedParent->getClassSize() != kIoBlockStorageDeviceClassSize ||
        expectedParent->getSuperClass() != &IOService::gMetaClass ||
        lookupMeta("UniXNUBlockStorageDevice") || lookupMeta("Tb376fcUfsWindowDevice") ||
        lookupMeta("Tb376fcUfsDataWindowDevice") || lookupMeta("NativeRamBlock")) {
        return false;
    }
    void *handle = OSMetaClass::preModLoad(moduleName);
    if (!handle) {
        return false;
    }
    gRetainedStorageParent = expectedParent;
    __atomic_store_n(&gStorageRegState, 1u, __ATOMIC_RELEASE);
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
        __atomic_store_n(&gStorageRegState, 3u, __ATOMIC_RELEASE);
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
        __atomic_store_n(&gStorageRegState, 3u, __ATOMIC_RELEASE);
        return false;
    }
    __atomic_store_n(&gStorageRegState, 2u, __ATOMIC_RELEASE);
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
