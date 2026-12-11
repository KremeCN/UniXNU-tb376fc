// SPDX-License-Identifier: BSD-2-Clause-Patent
// Late OSMetaClass registration for Tb376fcBtHidService (24A446 IOHIDDevice subclass).
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <libkern/OSReturn.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern kern_return_t OSKextLoadKextWithIdentifier(const char *identifier);
extern void tb376fc_bt_hid_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcBtHidService.cpp");
extern const uint8_t _IOHIDDevice_gMetaClass[] __asm__("__ZN11IOHIDDevice10gMetaClassE");
int tb376fc_bt_hid_ensure_registered(void);
}

namespace {

uint32_t gBtHidRegState = 0U; // 0=uninit, 1=in-progress, 2=ready, 3=failed

const OSMetaClass *lookupBtHidMeta(const char *name) {
    const OSSymbol *sym = OSSymbol::withCString(name);
    if (!sym) return nullptr;
    const OSMetaClass *meta = OSMetaClass::getMetaClassWithName(sym);
    sym->release();
    return meta;
}

} // namespace

extern "C" int tb376fc_bt_hid_ensure_registered(void) {
    const uint32_t st = __atomic_load_n(&gBtHidRegState, __ATOMIC_ACQUIRE);
    if (st == 2U) return 1;
    if (st == 3U) return 0;
    if (lookupBtHidMeta("Tb376fcBtHidService") != nullptr) {
        __atomic_store_n(&gBtHidRegState, 2U, __ATOMIC_RELEASE);
        return 1;
    }

    uint32_t expected = 0U;
    if (!__atomic_compare_exchange_n(&gBtHidRegState, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gBtHidRegState, __ATOMIC_ACQUIRE) == 1U) {
            IOSleep(1U);
        }
        return (__atomic_load_n(&gBtHidRegState, __ATOMIC_ACQUIRE) == 2U) ? 1 : 0;
    }

    if (lookupBtHidMeta("IOHIDDevice") == nullptr) {
        (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
        uint64_t deadline = 0ULL;
        clock_interval_to_deadline(12000U, kMillisecondScale, &deadline);
        while (lookupBtHidMeta("IOHIDDevice") == nullptr && mach_absolute_time() < deadline) {
            IOSleep(2U);
        }
    }

    const OSMetaClass *hidBase = lookupBtHidMeta("IOHIDDevice");
    const void *expectedMeta   = static_cast<const void *>(_IOHIDDevice_gMetaClass);
    if (!hidBase || static_cast<const void *>(hidBase) != expectedMeta) {
        IOLog("[tb376fc-bt-hid] ERROR: IOHIDDevice gMetaClass mismatch (%p != %p)\n", hidBase, expectedMeta);
        __atomic_store_n(&gBtHidRegState, 3U, __ATOMIC_RELEASE);
        return 0;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gBtHidRegState, 3U, __ATOMIC_RELEASE);
        return 0;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_bt_hid_static_init();
    }
    const bool modOk      = OSMetaClass::checkModLoad(handle);
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *ourMeta = lookupBtHidMeta("Tb376fcBtHidService");
    if (!modOk || postRc != kOSReturnSuccess || !ourMeta || ourMeta->getSuperClass() != hidBase) {
        IOLog("[tb376fc-bt-hid] ERROR: postModLoad failed ok=%d rc=0x%x meta=%p\n",
              modOk ? 1 : 0, static_cast<unsigned>(postRc), ourMeta);
        __atomic_store_n(&gBtHidRegState, 3U, __ATOMIC_RELEASE);
        return 0;
    }
    IOLog("[tb376fc-bt-hid] registered Tb376fcBtHidService : IOHIDDevice (%p)\n", ourMeta);
    __atomic_store_n(&gBtHidRegState, 2U, __ATOMIC_RELEASE);
    return 1;
}
