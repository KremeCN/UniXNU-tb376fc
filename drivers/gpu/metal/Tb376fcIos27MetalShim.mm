// SPDX-License-Identifier: MIT
// iPadOS 27 (24A446, arm64e) adaptation layer for NativeAdrenoMetal on TB376FC (Adreno 825).
// Wraps NativeBridgeMetalFrontend.mm's `native_bridge_metal_open` without modifying upstream sources:
//   1. Installs IOGPUMetalDevice parity selectors onto NativeBridgeMetalDevice (which subclasses
//      _MTLDevice over IOAcceleratorES):
//      - `-acceleratorPort` returns the retained IOAcceleratorES port instead of _MTLDevice's 0;
//      - `-_setDeviceWrapper:` / `-_deviceWrapper` return `wrapper ?: self` so
//        MTLCopyDeviceForRegistryID succeeds;
//      - `-featureProfile` returns 0 so _MTLGetMTLCompilerLLVMVersionForDevice selects the
//        iPadOS 27 default compiler (32023);
//      - IOGPUMetalDevice resource-pool and topology queries answer deterministically.
//   2. Installs fail-closed Metal 4 (MTL4) factory selectors so callers invoking Metal 4 APIs
//      receive a valid non-nil NSError* instead of trapping, and `queryTimestampFrequency` reports
//      Adreno 825's 19.2 MHz counter frequency.
//   3. In `backboardd` (WindowServer), dynamically enables QuartzCore's `CA_DISABLE_DISPLAY_SCALING`
//      via `dlsym(RTLD_DEFAULT, ...)` (zero QuartzCore linkage) so scaled Extended Display canvases
//      are downscaled on Adreno Metal into 1:1 physical scanout surfaces for DPU DMA pipes, and
//      applies opt-in `tb376fc-backdrop-opt=<mask>` compositor/Control Center backdrop optimizations
//      in `backboardd` and `SpringBoard` (zero QuartzCore or ControlCenterUIKit linkage).
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <objc/runtime.h>
#include "Tb376fcBackdropOpt.h"
#include <atomic>
#include <dlfcn.h>
#include <mach-o/dyld.h>
#include <mutex>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>

extern "C" id native_bridge_metal_open_raw(const char *loader, const char *cache, uint64_t registryID,
                                           void (*missing)(const char *, const char *));

@interface Tb376fcMetalWeakBox : NSObject
@property (atomic, weak) id target;
@end

@implementation Tb376fcMetalWeakBox
@end

namespace {

static unsigned gAccelPort = 0;
static const void *const kAccelServiceKey = &kAccelServiceKey;
static const void *const kDeviceWrapperKey = &kDeviceWrapperKey;

static unsigned lookupAcceleratorPort() {
    static std::once_flag once;
    std::call_once(once, [] {
        void *iokit = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_NOW | RTLD_LOCAL);
        if (!iokit) return;
        auto matching = reinterpret_cast<void *(*)(const char *)>(dlsym(iokit, "IOServiceMatching"));
        auto getService = reinterpret_cast<unsigned (*)(unsigned, void *)>(dlsym(iokit, "IOServiceGetMatchingService"));
        if (matching && getService) {
            gAccelPort = getService(0, matching("IOAcceleratorES"));
        }
    });
    return gAccelPort;
}

static unsigned shimAcceleratorPort(id, SEL) { return lookupAcceleratorPort(); }
static void shimSetAcceleratorService(id self, SEL, id service) {
    objc_setAssociatedObject(self, kAccelServiceKey, service, OBJC_ASSOCIATION_RETAIN);
}
static void shimSetDeviceWrapper(id self, SEL, id wrapper) {
    if (!wrapper) {
        objc_setAssociatedObject(self, kDeviceWrapperKey, nil, OBJC_ASSOCIATION_RETAIN);
        return;
    }
    Tb376fcMetalWeakBox *box = [Tb376fcMetalWeakBox new];
    box.target = wrapper;
    objc_setAssociatedObject(self, kDeviceWrapperKey, box, OBJC_ASSOCIATION_RETAIN);
}
static id shimDeviceWrapper(id self, SEL) {
    Tb376fcMetalWeakBox *box = objc_getAssociatedObject(self, kDeviceWrapperKey);
    id w = box.target;
    return w ? w : self;
}

static BOOL shimYes(id, SEL) { return YES; }
static BOOL shimNo(id, SEL) { return NO; }
static uint64_t shimZero64(id, SEL) { return 0; }
static uint32_t shimZero32(id, SEL) { return 0; }
static uint64_t shimCmdBufArgsSize(id, SEL) { return 4096; }
static uint64_t shimTimestampFreq(id, SEL) { return 19200000ULL; }
static void shimNoop(id, SEL) {}

static NSError *makeUnsupportedMtl4Error(SEL cmd) {
    NSString *name = NSStringFromSelector(cmd);
    return [NSError errorWithDomain:@"org.tb376fc.NativeAdrenoMetal"
                               code:1
                           userInfo:@{
                               NSLocalizedDescriptionKey:
                                   [NSString stringWithFormat:@"Metal 4 API %@ is not supported on NativeAdrenoMetal",
                                                              name ?: @"(unknown)"]
                           }];
}

static id shimNil0(id, SEL) { return nil; }
static id shimNil1(id, SEL, id) { return nil; }
static id shimNilSparseBuf(id, SEL, NSUInteger, MTLResourceOptions, NSInteger) { return nil; }
static NSUInteger shimCounterEntrySize(id, SEL, NSInteger) { return 0; }
static id shimRefuseMtl4Error(id, SEL cmd, id, NSError **error) {
    if (error) *error = makeUnsupportedMtl4Error(cmd);
    return nil;
}

static std::atomic<bool> gCcOverlayInstalled{false};
static std::atomic<bool> gCcOverlayProbePending{false};
static std::mutex gCcOverlayLock;

static uint32_t readBackdropOptMask() {
    char buf[2048] = {};
    size_t len = sizeof(buf) - 1u;
    if (sysctlbyname("kern.bootargs", buf, &len, nullptr, 0) != 0 || len == 0u) {
        return kTbBackdropOptNone;
    }
    if (len >= sizeof(buf)) len = sizeof(buf) - 1u;
    buf[len] = '\0';
    return tbMetalParseBackdropOptBootArgs(buf);
}

static bool tryInstallCcOverlayBackdropOpt() {
    if (gCcOverlayInstalled.load(std::memory_order_acquire)) return true;
    std::lock_guard<std::mutex> lock(gCcOverlayLock);
    if (gCcOverlayInstalled.load(std::memory_order_relaxed)) return true;
    Class cls = objc_getClass("CCUIOverlayBackgroundView");
    if (!cls) return false;
    SEL sel = sel_registerName("supportsAdvancedBackdropRendering");
    Method m = class_getInstanceMethod(cls, sel);
    if (!m || !tbMetalIsZeroArgBoolMethodEncoding(method_getTypeEncoding(m))) return false;
    method_setImplementation(m, reinterpret_cast<IMP>(shimNo));
    gCcOverlayInstalled.store(true, std::memory_order_release);
    return true;
}

static void onDyldImageAddedForCcOverlay(const struct mach_header *, intptr_t) {
    if (gCcOverlayInstalled.load(std::memory_order_acquire)) return;
    if (gCcOverlayProbePending.exchange(true, std::memory_order_acq_rel)) return;
    dispatch_async(dispatch_get_main_queue(), ^{
        gCcOverlayProbePending.store(false, std::memory_order_release);
        (void)tryInstallCcOverlayBackdropOpt();
    });
}

static void enableWindowServerAndBackdropOptions() {
    const char *prog = getprogname();
    if (!prog) return;
    const bool isBackboard = (strcmp(prog, "backboardd") == 0);
    const bool isSpringBoard = (strcmp(prog, "SpringBoard") == 0);
    if (!isBackboard && !isSpringBoard) return;

    const uint32_t optMask = readBackdropOptMask();
    const TbMetalBackdropOptAction act = tbMetalResolveBackdropOptActions(prog, optMask);

    if (act.disableDisplayScaling || act.setQuarterBackdropScale || act.setTripleBufferedLatency) {
        TbMetalQuartzCoreDebugCallbacks cb{};
        cb.displayScalingOptName = "CA_DISABLE_DISPLAY_SCALING";
        cb.getOptName = reinterpret_cast<const char *(*)(unsigned int)>(
            dlsym(RTLD_DEFAULT, "CAGetDebugOptionEnvVariableName"));
        cb.setOpt = reinterpret_cast<void (*)(unsigned int, bool)>(
            dlsym(RTLD_DEFAULT, "CASetDebugOption"));
        if (act.setQuarterBackdropScale) {
            cb.getValName = reinterpret_cast<const char *(*)(unsigned int)>(
                dlsym(RTLD_DEFAULT, "CAGetDebugValueEnvVariableName"));
            cb.setValFloat = reinterpret_cast<void (*)(unsigned int, float)>(
                dlsym(RTLD_DEFAULT, "CASetDebugValueFloat"));
        }
        (void)tbMetalApplyQuartzCoreDebugOptions(act, cb);
    }

    if (act.useCcStandardOverlay) {
        if (!tryInstallCcOverlayBackdropOpt()) {
            _dyld_register_func_for_add_image(onDyldImageAddedForCcOverlay);
        }
    }
}

static void installIos27Adaptations(id device) {
    struct ShimMethod {
        const char *name;
        IMP imp;
        const char *types;
        bool overrideBase;
    };

    if (!device) return;
    static std::once_flag once;
    std::call_once(once, [device] {
        (void)lookupAcceleratorPort();
        enableWindowServerAndBackdropOptions();
        Class cls = object_getClass(device);
        if (!cls) return;
        static const ShimMethod kMethods[] = {
            // IOGPUMetalDevice 24A446 parity over _MTLDevice
            {"acceleratorPort", reinterpret_cast<IMP>(shimAcceleratorPort), "I16@0:8", true},
            {"_setAcceleratorService:", reinterpret_cast<IMP>(shimSetAcceleratorService), "v24@0:8@16", false},
            {"_setDeviceWrapper:", reinterpret_cast<IMP>(shimSetDeviceWrapper), "v24@0:8@16", true},
            {"_deviceWrapper", reinterpret_cast<IMP>(shimDeviceWrapper), "@16@0:8", true},
            {"isBuiltIn", reinterpret_cast<IMP>(shimYes), "B16@0:8", false},
            {"supportPriorityBand", reinterpret_cast<IMP>(shimNo), "B16@0:8", false},
            {"supportsBackgroundAppRole", reinterpret_cast<IMP>(shimYes), "B16@0:8", false},
            {"isSlotted", reinterpret_cast<IMP>(shimNo), "B16@0:8", false},
            {"supportsResourceDetachBacking", reinterpret_cast<IMP>(shimNo), "B16@0:8", false},
            {"supportsVertexAmplification", reinterpret_cast<IMP>(shimNo), "B16@0:8", false},
            {"maxTransferRate", reinterpret_cast<IMP>(shimZero64), "Q16@0:8", false},
            {"location", reinterpret_cast<IMP>(shimZero64), "Q16@0:8", false},
            {"locationNumber", reinterpret_cast<IMP>(shimZero64), "Q16@0:8", false},
            {"peerGroupID", reinterpret_cast<IMP>(shimZero64), "Q16@0:8", false},
            {"peerIndex", reinterpret_cast<IMP>(shimZero32), "I16@0:8", false},
            {"peerCount", reinterpret_cast<IMP>(shimZero32), "I16@0:8", false},
            {"hwResourcePoolCount", reinterpret_cast<IMP>(shimZero32), "I16@0:8", false},
            {"cmdBufArgsSize", reinterpret_cast<IMP>(shimCmdBufArgsSize), "Q16@0:8", false},
            {"featureProfile", reinterpret_cast<IMP>(shimZero64), "Q16@0:8", false},
            {"kickCleanupQueue", reinterpret_cast<IMP>(shimNoop), "v16@0:8", false},
            {"updateGPUSelectionProperties", reinterpret_cast<IMP>(shimNoop), "v16@0:8", false},
            {"updateResourcePoolPurgeability", reinterpret_cast<IMP>(shimNoop), "v16@0:8", false},
            {"periodicUpdateResourcePoolPurgeability", reinterpret_cast<IMP>(shimNoop), "v16@0:8", false},
            {"cancelPeriodicUpdateResourcePoolPurgeability", reinterpret_cast<IMP>(shimNoop), "v16@0:8", false},
            // iPadOS 27 Metal 4 (MTL4) fail-closed selectors & Adreno 825 timestamp frequency
            {"queryTimestampFrequency", reinterpret_cast<IMP>(shimTimestampFreq), "Q16@0:8", false},
            {"newCommandAllocator", reinterpret_cast<IMP>(shimNil0), "@16@0:8", false},
            {"newMTL4CommandQueue", reinterpret_cast<IMP>(shimNil0), "@16@0:8", false},
            {"newCommandBuffer", reinterpret_cast<IMP>(shimNil0), "@16@0:8", false},
            {"newPipelineDataSetSerializerWithDescriptor:", reinterpret_cast<IMP>(shimNil1), "@24@0:8@16", false},
            {"functionHandleWithBinaryFunction:", reinterpret_cast<IMP>(shimNil1), "@24@0:8@16", false},
            {"newBufferWithLength:options:placementSparsePageSize:", reinterpret_cast<IMP>(shimNilSparseBuf), "@40@0:8Q16Q24q32", false},
            {"sizeOfCounterHeapEntry:", reinterpret_cast<IMP>(shimCounterEntrySize), "Q24@0:8q16", false},
            {"newCommandAllocatorWithDescriptor:error:", reinterpret_cast<IMP>(shimRefuseMtl4Error), "@32@0:8@16^@24", false},
            {"newMTL4CommandQueueWithDescriptor:error:", reinterpret_cast<IMP>(shimRefuseMtl4Error), "@32@0:8@16^@24", false},
            {"newArgumentTableWithDescriptor:error:", reinterpret_cast<IMP>(shimRefuseMtl4Error), "@32@0:8@16^@24", false},
            {"newTextureViewPoolWithDescriptor:error:", reinterpret_cast<IMP>(shimRefuseMtl4Error), "@32@0:8@16^@24", false},
            {"newCompilerWithDescriptor:error:", reinterpret_cast<IMP>(shimRefuseMtl4Error), "@32@0:8@16^@24", false},
            {"newArchiveWithURL:error:", reinterpret_cast<IMP>(shimRefuseMtl4Error), "@32@0:8@16^@24", false},
            {"newCounterHeapWithDescriptor:error:", reinterpret_cast<IMP>(shimRefuseMtl4Error), "@32@0:8@16^@24", false},
        };
        for (const auto &m : kMethods) {
            SEL sel = sel_registerName(m.name);
            if (m.overrideBase) {
                class_replaceMethod(cls, sel, m.imp, m.types);
            } else if (![cls instancesRespondToSelector:sel]) {
                class_addMethod(cls, sel, m.imp, m.types);
            }
        }
    });
}

} // namespace

extern "C" id native_bridge_metal_open(const char *loader, const char *cache, uint64_t registryID,
                                       void (*missing)(const char *, const char *)) {
    id device = native_bridge_metal_open_raw(loader, cache, registryID, missing);
    installIos27Adaptations(device);
    return device;
}
