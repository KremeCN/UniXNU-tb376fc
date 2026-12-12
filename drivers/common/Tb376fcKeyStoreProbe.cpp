// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * TB376FC AppleKeyStore State Bridge
 *
 * Registers NativeKeyStoreEvents cleanly via OSMetaClass::preModLoad /
 * postModLoad when the `aks` boot-arg is enabled, exposing device identity
 * and telemetry hooks for AppleKeyStore consumers.
 */
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" kmod_info_t g_kernel_kmod_info;
extern "C" void native_keyevents_static_init(void) __asm__("__GLOBAL__sub_I_NativeKeyStoreEvents.cpp");
extern "C" IOService *native_keyevents_allocate(void);

extern "C" {
extern volatile int32_t tb376fc_aks_status;
extern volatile uint32_t tb376fc_aks_opens;
extern volatile uint32_t tb376fc_aks_calls;
extern volatile uint32_t tb376fc_aks_refused;
extern volatile uint32_t tb376fc_aks_last_sel;
extern volatile int32_t tb376fc_aks_last_rc;
void native_keyevents_open_refused(void);
bool native_aks_state_enabled(void);
uint32_t native_aks_lock_state(void);
void native_aks_call(uint32_t selector, int32_t result);
void native_aks_opened(void);
size_t native_aks_device_id(uint8_t *out, size_t capacity);
void tb376fc_keystore_start(void);
}

volatile int32_t tb376fc_aks_status = -1;
volatile uint32_t tb376fc_aks_opens = 0;
volatile uint32_t tb376fc_aks_calls = 0;
volatile uint32_t tb376fc_aks_refused = 0;
volatile uint32_t tb376fc_aks_last_sel = 0;
volatile int32_t tb376fc_aks_last_rc = 0;

extern "C" void native_keyevents_open_refused(void) {
    __atomic_fetch_add(&tb376fc_aks_refused, 1U, __ATOMIC_RELAXED);
}

extern "C" bool native_aks_state_enabled(void) {
    uint32_t enabled = 0;
    if (PE_parse_boot_argn("aks", &enabled, sizeof(enabled))) {
        return enabled != 0U;
    }
    return false;
}

extern "C" uint32_t native_aks_lock_state(void) {
    uint32_t sls = 3U;
    (void)PE_parse_boot_argn("aks-sls", &sls, sizeof(sls));
    return sls;
}

extern "C" void native_aks_opened(void) {
    __atomic_fetch_add(&tb376fc_aks_opens, 1U, __ATOMIC_RELAXED);
}

extern "C" void native_aks_call(uint32_t selector, int32_t result) {
    __atomic_fetch_add(&tb376fc_aks_calls, 1U, __ATOMIC_RELAXED);
    __atomic_store_n(&tb376fc_aks_last_sel, selector, __ATOMIC_RELAXED);
    __atomic_store_n(&tb376fc_aks_last_rc, result, __ATOMIC_RELAXED);
}

extern "C" size_t native_aks_device_id(uint8_t *out, size_t capacity) {
    if (!out || capacity < 8U) {
        return 0U;
    }
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    if (chosen) {
        OSData *uid = OSDynamicCast(OSData, chosen->getProperty("unique-chip-id"));
        if (uid && uid->getLength() > 0U) {
            size_t len = static_cast<size_t>(uid->getLength());
            if (len > capacity) {
                len = capacity;
            }
            const uint8_t *src = static_cast<const uint8_t *>(uid->getBytesNoCopy());
            for (size_t i = 0; i < len; ++i) {
                out[i] = src[i];
            }
            chosen->release();
            return len;
        }
        chosen->release();
    }
    return 0U;
}

extern "C" void tb376fc_keystore_start(void) {
    static bool s_started = false;
    if (s_started) {
        return;
    }
    s_started = true;
    uint32_t aks = 0;
    (void)PE_parse_boot_argn("aks", &aks, sizeof(aks));
    if (aks == 0U) {
        tb376fc_aks_status = 1;
        return;
    }
    if (const OSSymbol *sym = OSSymbol::withCStringNoCopy("AppleKeyStore")) {
        const OSMetaClass *existing = OSMetaClass::getMetaClassWithName(sym);
        sym->release();
        if (existing != nullptr) {
            tb376fc_aks_status = 2;
            return;
        }
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        tb376fc_aks_status = -2;
        return;
    }
    native_keyevents_static_init();
    if (OSMetaClass::postModLoad(handle) != kIOReturnSuccess) {
        tb376fc_aks_status = -3;
        return;
    }
    IOService *provider = IOService::getResourceService();
    if (!provider) {
        tb376fc_aks_status = -4;
        return;
    }
    IOService *svc = native_keyevents_allocate();
    if (!svc) {
        tb376fc_aks_status = -5;
        return;
    }
    if (!svc->init() || !svc->attach(provider)) {
        svc->release();
        tb376fc_aks_status = -6;
        return;
    }
    if (!svc->start(provider)) {
        svc->detach(provider);
        svc->release();
        tb376fc_aks_status = -7;
        return;
    }
    svc->release();
    tb376fc_aks_status = 0;
    IOLog("[tb376fc-aks] AppleKeyStore registered (sls=%u)\n", native_aks_lock_state());
}
