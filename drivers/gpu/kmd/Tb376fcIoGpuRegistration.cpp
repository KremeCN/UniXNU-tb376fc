// SPDX-License-Identifier: MIT
// XNU 24A446 Late OSMetaClass Registration & Fail-Closed Boot Entrypoints
// for Tb376fcIoGpuAccelerator (IOAcceleratorES subclass).
// Zero __DATA,__mod_init_func; zero PE_state writes; strict RO probe precedence.
#include "Tb376fcIoGpuProvider.h"
#include "GeneratedIoGpuAbi24A446.h"

#ifdef KERNEL
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <libkern/OSReturn.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
extern kern_return_t OSKextLoadKextWithIdentifier(const char *identifier);
extern void tb376fc_iogpu_provider_static_init(void)
    __asm__("__GLOBAL__sub_I_Tb376fcIoGpuProvider.cpp");
extern const uint8_t _IOAcceleratorES_gMetaClass[]
    __asm__("__ZN15IOAcceleratorES10gMetaClassE");
extern const uint8_t _IOGPU_gMetaClass[]
    __asm__("__ZN5IOGPU10gMetaClassE");
}

namespace {

uint32_t gGpuProviderRegState = 0U;  // 0=uninit, 1=in-progress, 2=ready, 3=failed
Tb376fcIoGpuProviderState gKernelProviderState{};

const OSMetaClass *lookupMetaClass(const char *name) {
    const OSSymbol *symbol = OSSymbol::withCString(name);
    if (!symbol) {
        return nullptr;
    }
    const OSMetaClass *meta = OSMetaClass::getMetaClassWithName(symbol);
    symbol->release();
    return meta;
}

bool kernelLookupClassReadOnly(void *,
                               const char *className,
                               Tb376fcIoGpuRuntimeClassInfo *outInfo) {
    if (!className || !outInfo) {
        return false;
    }
    const OSMetaClass *meta = lookupMetaClass(className);
    if (!meta) {
        outInfo->present = false;
        outInfo->metaClassAddr = 0ULL;
        outInfo->superMetaClassAddr = 0ULL;
        outInfo->instanceSize = 0U;
        return true;
    }
    const OSMetaClass *superMeta = meta->getSuperClass();
    outInfo->present = true;
    outInfo->metaClassAddr = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(meta));
    outInfo->superMetaClassAddr = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(superMeta));
    outInfo->instanceSize = static_cast<uint32_t>(meta->getClassSize());
    return true;
}

bool kernelLoadIogpuFamily(void *) {
    if (lookupMetaClass("IOAcceleratorES") != nullptr &&
        lookupMetaClass("IOGPU") != nullptr) {
        return true;
    }
    IOLog("[tb376fc-gpu-abi] loading com.apple.iokit.IOGPUFamily\n");
    const kern_return_t rc = OSKextLoadKextWithIdentifier("com.apple.iokit.IOGPUFamily");
    IOLog("[tb376fc-gpu-abi] IOGPUFamily loadRc=0x%x\n", static_cast<unsigned>(rc));
    uint64_t deadline = 0ULL;
    clock_interval_to_deadline(10000U, kMillisecondScale, &deadline);
    while ((lookupMetaClass("IOAcceleratorES") == nullptr ||
            lookupMetaClass("IOGPU") == nullptr) &&
           mach_absolute_time() < deadline) {
        IOSleep(1U);
    }
    return lookupMetaClass("IOAcceleratorES") != nullptr &&
           lookupMetaClass("IOGPU") != nullptr;
}

bool kernelRegisterLateClass(void *) {
    return tb376fc_gpu_provider_ensure_registered();
}

Tb376fcIoGpuMode queryBootArgsMode(void) {
    uint32_t probeArg = 0U;
    uint32_t activeArg = 0U;
    (void)PE_parse_boot_argn(TB376FC_IOGPU_BOOTARG_PROBE, &probeArg, sizeof(probeArg));
    (void)PE_parse_boot_argn(TB376FC_IOGPU_BOOTARG_ACTIVE, &activeArg, sizeof(activeArg));
    return tb376fcIoGpuResolveBootMode(probeArg, activeArg);
}

void publishTelemetry(const Tb376fcIoGpuProviderState &st, int rc) {
    tb376fc_gpu_provider_mode = static_cast<uint32_t>(st.mode);
    tb376fc_gpu_provider_state = static_cast<uint32_t>(st.lifecycle);
    tb376fc_gpu_provider_abi_mask = st.lastReport.mismatchMask;
    tb376fc_gpu_provider_kmd_bound = tb376fcIoGpuIsKmdBound() ? 1U : 0U;
    tb376fc_gpu_provider_status = rc;
}

}  // namespace

extern "C" {

bool tb376fc_gpu_provider_ensure_registered(void) {
    const Tb376fcIoGpuMode mode = queryBootArgsMode();
    if (mode != TB376FC_IOGPU_MODE_ACTIVE) {
        return false;
    }

    const uint32_t state = __atomic_load_n(&gGpuProviderRegState, __ATOMIC_ACQUIRE);
    if (state == 2U) {
        return true;
    }
    if (state == 3U) {
        return false;
    }
    if (lookupMetaClass("Tb376fcIoGpuAccelerator") != nullptr) {
        __atomic_store_n(&gGpuProviderRegState, 2U, __ATOMIC_RELEASE);
        return true;
    }

    uint32_t expected = 0U;
    if (!__atomic_compare_exchange_n(
            &gGpuProviderRegState, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&gGpuProviderRegState, __ATOMIC_ACQUIRE) == 1U) {
            IOSleep(1U);
        }
        return __atomic_load_n(&gGpuProviderRegState, __ATOMIC_ACQUIRE) == 2U;
    }

    if (!kernelLoadIogpuFamily(nullptr)) {
        IOLog("[tb376fc-gpu-abi] ERROR: com.apple.iokit.IOGPUFamily unavailable\n");
        __atomic_store_n(&gGpuProviderRegState, 3U, __ATOMIC_RELEASE);
        return false;
    }

    const OSMetaClass *accelBase = lookupMetaClass("IOAcceleratorES");
    const OSMetaClass *iogpuBase = lookupMetaClass("IOGPU");
    const void *expectedAccel = static_cast<const void *>(_IOAcceleratorES_gMetaClass);
    const void *expectedIoGpu = static_cast<const void *>(_IOGPU_gMetaClass);

    if (!accelBase || !iogpuBase ||
        static_cast<const void *>(accelBase) != expectedAccel ||
        static_cast<const void *>(iogpuBase) != expectedIoGpu ||
        accelBase->getClassSize() != TB376FC_24A446_IOACCELERATOR_ES_SIZE ||
        iogpuBase->getClassSize() != TB376FC_24A446_IOGPU_SIZE ||
        iogpuBase->getSuperClass() != accelBase) {
        IOLog("[tb376fc-gpu-abi] ERROR: 24A446 IOGPUFamily ABI mismatch (accel=%p exp=%p iogpu=%p exp=%p)\n",
              accelBase, expectedAccel, iogpuBase, expectedIoGpu);
        __atomic_store_n(&gGpuProviderRegState, 3U, __ATOMIC_RELEASE);
        return false;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        IOLog("[tb376fc-gpu-abi] ERROR: OSMetaClass::preModLoad failed\n");
        __atomic_store_n(&gGpuProviderRegState, 3U, __ATOMIC_RELEASE);
        return false;
    }
    if (OSMetaClass::checkModLoad(handle)) {
        tb376fc_iogpu_provider_static_init();
    }
    const bool modGood = OSMetaClass::checkModLoad(handle);
    const OSReturn postRc = OSMetaClass::postModLoad(handle);
    const OSMetaClass *childMeta = lookupMetaClass("Tb376fcIoGpuAccelerator");
    if (!modGood || postRc != kOSReturnSuccess || !childMeta ||
        childMeta->getSuperClass() != accelBase) {
        IOLog("[tb376fc-gpu-abi] ERROR: postModLoad failed (good=%d rc=0x%x meta=%p)\n",
              modGood ? 1 : 0, static_cast<unsigned>(postRc), childMeta);
        __atomic_store_n(&gGpuProviderRegState, 3U, __ATOMIC_RELEASE);
        return false;
    }

    __atomic_store_n(&gGpuProviderRegState, 2U, __ATOMIC_RELEASE);
    return true;
}

int tb376fc_gpu_provider_probe(void) {
    const Tb376fcIoGpuMode mode = queryBootArgsMode();
    if (mode != TB376FC_IOGPU_MODE_RO_PROBE) {
        tb376fcIoGpuStateInit(&gKernelProviderState, TB376FC_IOGPU_MODE_OFF);
        publishTelemetry(gKernelProviderState, TB376FC_IOGPU_ERR_DISABLED);
        return TB376FC_IOGPU_ERR_DISABLED;
    }

    tb376fcIoGpuStateInit(&gKernelProviderState, TB376FC_IOGPU_MODE_RO_PROBE);
    Tb376fcIoGpuRuntimeOracle roOracle{};
    roOracle.cookie = nullptr;
    roOracle.lookupClass = kernelLookupClassReadOnly;
    roOracle.verifyVtableDiv = nullptr;
    roOracle.loadIogpuFamily = nullptr;
    roOracle.registerLateClass = nullptr;

    Tb376fcIoGpuKmdOps kmdSnap{};
    const Tb376fcIoGpuKmdOps *kmdPtr =
        (tb376fcIoGpuGetKmdOpsSnapshot(&kmdSnap) == TB376FC_IOGPU_OK) ? &kmdSnap : nullptr;

    Tb376fcIoGpuProbeReport report{};
    const int rc = tb376fcIoGpuStateProbeReadOnly(&gKernelProviderState, &roOracle, kmdPtr, &report);
    publishTelemetry(gKernelProviderState, rc);
    IOLog("[tb376fc-gpu-abi] RO probe done rc=%d present=%d classes=%u mask=0x%x writes=%u\n",
          rc, report.iogpuFamilyPresent ? 1 : 0, report.verifiedClassCount,
          report.mismatchMask, report.writeOpsAttempted);
    return rc;
}

int tb376fc_gpu_provider_start(void) {
    const Tb376fcIoGpuMode mode = queryBootArgsMode();
    if (mode == TB376FC_IOGPU_MODE_RO_PROBE) {
        return tb376fc_gpu_provider_probe();
    }
    if (mode != TB376FC_IOGPU_MODE_ACTIVE) {
        tb376fcIoGpuStateInit(&gKernelProviderState, TB376FC_IOGPU_MODE_OFF);
        publishTelemetry(gKernelProviderState, TB376FC_IOGPU_ERR_DISABLED);
        return TB376FC_IOGPU_ERR_DISABLED;
    }

    tb376fcIoGpuStateInit(&gKernelProviderState, TB376FC_IOGPU_MODE_ACTIVE);
    Tb376fcIoGpuRuntimeOracle activeOracle{};
    activeOracle.cookie = nullptr;
    activeOracle.lookupClass = kernelLookupClassReadOnly;
    activeOracle.verifyVtableDiv = nullptr;
    activeOracle.loadIogpuFamily = kernelLoadIogpuFamily;
    activeOracle.registerLateClass = kernelRegisterLateClass;

    Tb376fcIoGpuKmdOps kmdSnap{};
    const Tb376fcIoGpuKmdOps *kmdPtr =
        (tb376fcIoGpuGetKmdOpsSnapshot(&kmdSnap) == TB376FC_IOGPU_OK) ? &kmdSnap : nullptr;

    Tb376fcIoGpuProbeReport report{};
    const int rc = tb376fcIoGpuStateActivate(&gKernelProviderState, &activeOracle, kmdPtr, &report);
    publishTelemetry(gKernelProviderState, rc);
    IOLog("[tb376fc-gpu-abi] active start rc=%d state=%u registered=%d published=%d\n",
          rc, static_cast<unsigned>(gKernelProviderState.lifecycle),
          gKernelProviderState.lateClassRegistered ? 1 : 0,
          gKernelProviderState.acceleratorPublished ? 1 : 0);
    return rc;
}

int tb376fc_gpu_provider_stop(void) {
    Tb376fcIoGpuKmdOps kmdSnap{};
    const Tb376fcIoGpuKmdOps *kmdPtr =
        (tb376fcIoGpuGetKmdOpsSnapshot(&kmdSnap) == TB376FC_IOGPU_OK) ? &kmdSnap : nullptr;
    const int rc = tb376fcIoGpuStateStop(&gKernelProviderState, kmdPtr);
    publishTelemetry(gKernelProviderState, rc);
    return rc;
}

int tb376fc_gpu_provider_boot_entry(void) {
    const Tb376fcIoGpuMode mode = queryBootArgsMode();
    if (mode == TB376FC_IOGPU_MODE_RO_PROBE) {
        return tb376fc_gpu_provider_probe();
    }
    if (mode == TB376FC_IOGPU_MODE_ACTIVE) {
        return tb376fc_gpu_provider_start();
    }
    tb376fcIoGpuStateInit(&gKernelProviderState, TB376FC_IOGPU_MODE_OFF);
    publishTelemetry(gKernelProviderState, TB376FC_IOGPU_ERR_DISABLED);
    return TB376FC_IOGPU_OK;
}

}  // extern "C"

#endif  // KERNEL
