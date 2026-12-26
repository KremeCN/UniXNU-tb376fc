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
#import <CoreFoundation/CoreFoundation.h>
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <objc/runtime.h>
#include "Tb376fcBackdropOpt.h"
#include <atomic>
#include <dlfcn.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <mutex>
#include <os/lock.h>
#include <pthread.h>
#include <sched.h>
#if __has_feature(ptrauth_calls)
#include <ptrauth.h>
#endif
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

@protocol Tb376fcCaPresentationModifierGroupLike <NSObject>
- (NSUInteger)count;
- (void *)shmem;
- (void)resetBitMask;
- (void)setUpdatesAsynchronously:(BOOL)flag;
- (void)flush;
- (void)flushWithTransaction;
@end

@protocol Tb376fcCaPresentationModifierLike <NSObject>
- (id)group;
@end

@protocol Tb376fcCaTransactionClassLike <NSObject>
- (unsigned int)currentState;
- (int)currentPhase;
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
static std::atomic<bool> gSbPmGroupSyncInstalled{false};
static std::atomic<bool> gSbPmGroupImageHooked{false};
static std::mutex gSbPmGroupInstallLock;
using CaTxAddCommitHandlerFn = BOOL (*)(__unsafe_unretained id, SEL, __unsafe_unretained id, intptr_t);
using CaLayerAddPmModifierFn = void (*)(__unsafe_unretained id, SEL, __unsafe_unretained id);
using PmModifierWriteFn = void (*)(__unsafe_unretained id, SEL);
using PmGroupMarkWrittenFn = void (*)(__unsafe_unretained id, SEL, size_t);
using PmGroupFlushTargetTimeFn = void (*)(__unsafe_unretained id, SEL, double);
using AnimMgrDisplayLinkTickFn = void (*)(__unsafe_unretained id, SEL, __unsafe_unretained id);
using AnimKitDrainPendingModifiersFn = void (*)(const void *);
static std::atomic<CaTxAddCommitHandlerFn> gOrigCaTxAddCommitHandler{nullptr};
static std::atomic<CaLayerAddPmModifierFn> gOrigCaLayerAddPmModifier{nullptr};
static std::atomic<PmModifierWriteFn> gOrigPmModifierWrite{nullptr};
static std::atomic<PmGroupMarkWrittenFn> gOrigPmGroupMarkWritten{nullptr};
static std::atomic<PmGroupFlushTargetTimeFn> gOrigPmGroupFlushWithTargetTime{nullptr};
static std::atomic<PmGroupFlushTargetTimeFn> gOrigPmGroupFlushWithTxAndTargetTime{nullptr};
static std::atomic<AnimMgrDisplayLinkTickFn> gOrigAnimMgrDisplayLinkTick{nullptr};
static Class gCaTransactionCls = Nil;
static SEL gSelAddCommitHandler = nullptr;
static SEL gSelFlushWithTxAndTargetTime = nullptr;
static os_unfair_lock gSbDirtyGroupsLock = OS_UNFAIR_LOCK_INIT;
static TbMetalDirtyGroupTracker gSbDirtyGroups;
static std::atomic<uint32_t> gSbDirtyGroupsCountHint{0u};
static os_unfair_lock gSbPendingFlipsLock = OS_UNFAIR_LOCK_INIT;
static TbMetalPendingServerFlipTracker gSbPendingFlips;
static std::atomic<uint32_t> gSbPendingFlipsCountHint{0u};
static std::atomic<uint32_t> gSbBgTickActiveCount{0u};
static std::atomic<uint32_t> gSbMainPhase2Depth{0u};
static std::atomic<bool> gSbMainTxActive{false};
static std::atomic<uint64_t> gSbMainTxActiveSinceTicks{0ull};
static std::atomic<const uint32_t *> gSbMainTxLevelPtr{nullptr};
static std::atomic<bool> gSbMainTxLevelProbed{false};
static std::atomic<uint64_t> gSbBgObservedTxStartTicks{0ull};
static std::atomic<const void *> gSbObservedAnimMgr{nullptr};
static std::atomic<AnimKitDrainPendingModifiersFn> gSbAnimKitDrainPendingFn{nullptr};
static std::atomic<uintptr_t> gSbAnimKitPendingOnceAddr{0u};
static std::atomic<uintptr_t> gSbAnimKitPendingArrayAddr{0u};
static bool gSbMainTxWindowOpen = false;
static bool gSbPhase1TailArmed = false;
static bool gSbPhase2ResetArmed = false;
static thread_local uint32_t tSbInTxFlushDepth = 0u;
static std::atomic<uint32_t> gSbPmGroupArmSeq{0u};
static std::atomic<bool> gSbAnimKit24A446Verified{false};
static std::atomic<bool> gDispSyncEnvSeeded{false};
static std::atomic<bool> gDispSyncRetryScheduled{false};

static bool readBootArgsString(char *buf, size_t cap) {
    if (!buf || cap < 2u) return false;
    buf[0] = '\0';
    size_t len = cap - 1u;
    if (sysctlbyname("kern.bootargs", buf, &len, nullptr, 0) != 0 || len == 0u) {
        buf[0] = '\0';
        return false;
    }
    if (len >= cap) len = cap - 1u;
    buf[len] = '\0';
    return true;
}

static uint32_t readBackdropOptMask() {
    char buf[2048] = {};
    if (!readBootArgsString(buf, sizeof(buf))) {
        return kTbBackdropOptNone;
    }
    return tbMetalParseBackdropOptBootArgs(buf);
}

static uint32_t readDispSyncMode() {
    char buf[2048] = {};
    if (!readBootArgsString(buf, sizeof(buf))) {
        return kTbDispSyncModeDefault;
    }
    return tbMetalParseDispSyncBootArgs(buf);
}

static bool shimReadTask(uintptr_t address, void *out, size_t size) {
    if (address == 0u || !out || size == 0u) return false;
    vm_size_t got = 0;
    return vm_read_overwrite(
               mach_task_self(),
               static_cast<vm_address_t>(address),
               static_cast<vm_size_t>(size),
               reinterpret_cast<vm_address_t>(out),
               &got) == KERN_SUCCESS &&
           got == static_cast<vm_size_t>(size);
}

static bool shimWriteTask(uintptr_t address, const void *data, size_t size) {
    if (address == 0u || !data || size == 0u) return false;
    return vm_write(
               mach_task_self(),
               static_cast<vm_address_t>(address),
               reinterpret_cast<vm_offset_t>(const_cast<void *>(data)),
               static_cast<mach_msg_type_number_t>(size)) == KERN_SUCCESS;
}

static uintptr_t stripPacCodePtr(const void *p) {
    if (!p) return 0u;
#if __has_feature(ptrauth_calls)
    return reinterpret_cast<uintptr_t>(ptrauth_strip(p, ptrauth_key_function_pointer));
#else
    return reinterpret_cast<uintptr_t>(p) & 0x0000007FFFFFFFFFULL;
#endif
}

static uintptr_t stripPacDataPtr(uintptr_t v) {
    if (v == 0u) return 0u;
#if __has_feature(ptrauth_calls)
    return reinterpret_cast<uintptr_t>(
        ptrauth_strip(reinterpret_cast<void *>(v), ptrauth_key_process_independent_data));
#else
    return v & 0x0000007FFFFFFFFFULL;
#endif
}

static bool readSharedCacheUuid(uint8_t outUuid[16]) {
    if (!outUuid) return false;
    if (auto getUuid = reinterpret_cast<bool (*)(uint8_t *)>(
            dlsym(RTLD_DEFAULT, "_dyld_get_shared_cache_uuid"))) {
        if (getUuid(outUuid)) {
            return true;
        }
    }
    if (auto getRange = reinterpret_cast<const void *(*)(size_t *)>(
            dlsym(RTLD_DEFAULT, "_dyld_get_shared_cache_range"))) {
        size_t cacheLen = 0u;
        const uintptr_t cacheBase = reinterpret_cast<uintptr_t>(getRange(&cacheLen));
        char magic[16] = {};
        if (cacheBase != 0u && cacheLen >= 0x68u &&
            shimReadTask(cacheBase, magic, sizeof(magic)) &&
            memcmp(magic, "dyld_v1", 7u) == 0 &&
            shimReadTask(cacheBase + 0x58u, outUuid, 16u)) {
            return true;
        }
    }
    return false;
}

static void seedExtendedDisplayTimingsForceOffEnvOnce() {
    if (gDispSyncEnvSeeded.load(std::memory_order_acquire)) return;
    auto getValName = reinterpret_cast<const char *(*)(unsigned int)>(
        dlsym(RTLD_DEFAULT, "CAGetDebugValueEnvVariableName"));
    if (!getValName) return;
    const char *envName = getValName(kTbQcExtendedDisplayTimingsDebugIdx);
    if (envName && envName[0] != '\0') {
        setenv(envName, "2", 1);
        gDispSyncEnvSeeded.store(true, std::memory_order_release);
    }
}

static bool reconcileBackboardDisplayTimingsOnce() {
    const char *prog = getprogname();
    if (!prog || strcmp(prog, "backboardd") != 0) return true;
    if (readDispSyncMode() == kTbDispSyncModeOff) return true;

    seedExtendedDisplayTimingsForceOffEnvOnce();

    void *startSym = dlsym(RTLD_DEFAULT, "CARenderServerStart");
    if (!startSym) {
        return false;
    }
    const uintptr_t strippedStart = stripPacCodePtr(startSym);
    Dl_info info{};
    if (!dladdr(reinterpret_cast<const void *>(strippedStart), &info) || !info.dli_fbase) {
        return false;
    }
    const uintptr_t headerAddr = reinterpret_cast<uintptr_t>(info.dli_fbase);
    uint8_t uuid[16] = {};
    if (!readSharedCacheUuid(uuid)) {
        return false;
    }

    uintptr_t slide = 0u;
    if (!tbMetalVerifyQuartzCore24A446Identity(headerAddr, strippedStart, uuid, &slide)) {
        return true;
    }

    // Trigger QuartzCore's `init_debug` dispatch_once (with envName="2" already in environ)
    // BEFORE writing debug_values[52] and [0x1e7020b04], so a later `CASetDebugOption` call
    // can never clobber debug_values[52] back to 0.0f.
    if (auto getOpt = reinterpret_cast<bool (*)(unsigned int)>(
            dlsym(RTLD_DEFAULT, "CAGetDebugOption"))) {
        (void)getOpt(0u);
    }
    if (auto setValFloat = reinterpret_cast<void (*)(unsigned int, float)>(
            dlsym(RTLD_DEFAULT, "CASetDebugValueFloat"))) {
        setValFloat(kTbQcExtendedDisplayTimingsDebugIdx, kTbQcExtendedDisplayTimingsForceOffFloat);
    }
    const float forceOffVal = kTbQcExtendedDisplayTimingsForceOffFloat;
    const uint8_t zeroFlag = 0u;
    (void)shimWriteTask(static_cast<uintptr_t>(kTbQc24A446DebugVal52Unslid) + slide,
                        &forceOffVal, sizeof(forceOffVal));
    (void)shimWriteTask(static_cast<uintptr_t>(kTbQc24A446ExtTimingsFlagUnslid) + slide,
                        &zeroFlag, sizeof(zeroFlag));

    auto *listLock = reinterpret_cast<os_unfair_lock_t>(
        static_cast<uintptr_t>(kTbQc24A446DisplayListLockUnslid) + slide);
    bool settledWithShmem = false;

    os_unfair_lock_lock(listLock);
    uintptr_t vecAddr = 0u;
    if (shimReadTask(static_cast<uintptr_t>(kTbQc24A446DisplayListUnslid) + slide, &vecAddr, sizeof(vecAddr)) &&
        vecAddr != 0u) {
        uintptr_t bounds[2] = {};
        if (shimReadTask(vecAddr, bounds, sizeof(bounds)) &&
            bounds[0] != 0u && bounds[1] >= bounds[0] &&
            ((bounds[1] - bounds[0]) % sizeof(uintptr_t)) == 0u) {
            const size_t count = (bounds[1] - bounds[0]) / sizeof(uintptr_t);
            if (count <= 16u) {
                for (size_t idx = 0u; idx < count; ++idx) {
                    uintptr_t dispAddr = 0u;
                    if (!shimReadTask(bounds[0] + idx * sizeof(uintptr_t), &dispAddr, sizeof(dispAddr)) ||
                        dispAddr == 0u) {
                        continue;
                    }
                    uintptr_t rawVtable = 0u;
                    if (!shimReadTask(dispAddr, &rawVtable, sizeof(rawVtable))) continue;
                    const uintptr_t vtAddr = stripPacDataPtr(rawVtable);
                    uintptr_t rawSlotA0 = 0u;
                    uintptr_t rawSlot398 = 0u;
                    if (!shimReadTask(vtAddr + kTbQc24A446VtableSlotUsesExtTimings, &rawSlotA0, sizeof(rawSlotA0)) ||
                        !shimReadTask(vtAddr + kTbQc24A446VtableSlotPreferredFrameDur, &rawSlot398, sizeof(rawSlot398))) {
                        continue;
                    }
                    if (!tbMetalVerifyInternalDisplayVtable24A446(
                            slide,
                            stripPacCodePtr(reinterpret_cast<const void *>(rawSlotA0)),
                            stripPacCodePtr(reinterpret_cast<const void *>(rawSlot398)))) {
                        continue;
                    }
                    uint32_t probeFlags = 0u;
                    if (!shimReadTask(dispAddr + kTbQc24A446DispFlagsOffset, &probeFlags, sizeof(probeFlags))) {
                        continue;
                    }
                    auto *flagsPtr = reinterpret_cast<uint32_t *>(dispAddr + kTbQc24A446DispFlagsOffset);
                    const uint32_t prevFlags =
                        __atomic_fetch_and(flagsPtr, ~kTbQc24A446DispFlagExtendedTimings, __ATOMIC_ACQ_REL);
                    const bool clearedBit8Now = (prevFlags & kTbQc24A446DispFlagExtendedTimings) != 0u;

                    auto *timingsLock = reinterpret_cast<os_unfair_lock_t>(
                        dispAddr + kTbQc24A446DispTimingsLockOffset);
                    os_unfair_lock_lock(timingsLock);
                    uintptr_t shmemAddr = 0u;
                    uint8_t shmemProbe[kTbQc24A446TimingsShmemMinBytes] = {};
                    uint8_t *validShmem = nullptr;
                    if (shimReadTask(dispAddr + kTbQc24A446DispTimingsShmemPtrOffset, &shmemAddr, sizeof(shmemAddr)) &&
                        shmemAddr != 0u &&
                        shimReadTask(shmemAddr, shmemProbe, sizeof(shmemProbe))) {
                        validShmem = reinterpret_cast<uint8_t *>(shmemAddr);
                    }
                    auto *initBytePtr = reinterpret_cast<uint8_t *>(
                        dispAddr + kTbQc24A446DispTimingsInitByteOffset);
                    if (tbMetalReconcileDisplayTimingsShmem(validShmem, initBytePtr, clearedBit8Now)) {
                        settledWithShmem = true;
                    }
                    os_unfair_lock_unlock(timingsLock);
                }
            }
        }
    }
    os_unfair_lock_unlock(listLock);
    return settledWithShmem;
}

static void scheduleBackboardDisplayTimingsFollowup(unsigned int attempt) {
    // Reconcile DisplayTimings across early backboardd + SpringBoard startup until
    // shared memory is allocated and settled at 2 quanta / 0 extra latency, then exit.
    if (attempt >= 64u) return;
    int64_t delayMs = 1000;
    if (attempt < 4u) {
        static const int64_t kEarlyMs[4] = {25, 100, 250, 500};
        delayMs = kEarlyMs[attempt];
    } else if (attempt < 24u) {
        delayMs = 500;
    }
    const int64_t delayNs = delayMs * static_cast<int64_t>(NSEC_PER_MSEC);
    dispatch_after(
        dispatch_time(DISPATCH_TIME_NOW, delayNs),
        dispatch_get_global_queue(QOS_CLASS_USER_INTERACTIVE, 0),
        ^{
            const bool settled = reconcileBackboardDisplayTimingsOnce();
            if (!settled || attempt < 16u) {
                scheduleBackboardDisplayTimingsFollowup(attempt + 1u);
            }
        });
}

static void ensureBackboardDisplayTimingsAligned() {
    const char *prog = getprogname();
    if (!prog || strcmp(prog, "backboardd") != 0) return;
    if (readDispSyncMode() == kTbDispSyncModeOff) return;
    (void)reconcileBackboardDisplayTimingsOnce();
    if (!gDispSyncRetryScheduled.exchange(true, std::memory_order_acq_rel)) {
        scheduleBackboardDisplayTimingsFollowup(0u);
    }
}

__attribute__((constructor)) static void tb376fcIos27MetalShimEarlyInit();

struct TbPhase1DepthGuard {
    std::atomic<uint32_t> *counter;
    explicit TbPhase1DepthGuard(std::atomic<uint32_t> *c) : counter(c) {
        counter->fetch_add(1u, std::memory_order_acq_rel);
    }
    ~TbPhase1DepthGuard() {
        counter->fetch_sub(1u, std::memory_order_acq_rel);
    }
};

struct TbThreadLocalDepthGuard {
    uint32_t *depth;
    explicit TbThreadLocalDepthGuard(uint32_t *d) : depth(d) { ++(*depth); }
    ~TbThreadLocalDepthGuard() { --(*depth); }
};

static const mach_timebase_info_data_t &cachedMachTimebase() {
    static mach_timebase_info_data_t sInfo = {0u, 0u};
    static std::once_flag sOnce;
    std::call_once(sOnce, [] {
        (void)mach_timebase_info(&sInfo);
        if (sInfo.numer == 0u || sInfo.denom == 0u) {
            sInfo.numer = 125u;
            sInfo.denom = 3u;
        }
    });
    return sInfo;
}

static uint64_t machTicksToNs(uint64_t ticks) {
    const mach_timebase_info_data_t &tb = cachedMachTimebase();
    return (ticks / tb.denom) * tb.numer + ((ticks % tb.denom) * tb.numer) / tb.denom;
}

static bool isSpringBoardMainTxActiveNow() {
    const bool explicitWin = gSbMainTxActive.load(std::memory_order_acquire);
    const uint32_t *levelPtr = gSbMainTxLevelPtr.load(std::memory_order_acquire);
    const uint32_t rawLevel =
        levelPtr ? __atomic_load_n(levelPtr, __ATOMIC_ACQUIRE) : 0u;
    if (!explicitWin && rawLevel == 0u) {
        if (gSbBgObservedTxStartTicks.load(std::memory_order_relaxed) != 0ull) {
            gSbBgObservedTxStartTicks.store(0ull, std::memory_order_relaxed);
        }
        return false;
    }
    const uint64_t nowTicks = mach_absolute_time();
    if (explicitWin) {
        const uint64_t sinceTicks =
            gSbMainTxActiveSinceTicks.load(std::memory_order_relaxed);
        return tbMetalIsMainTxWindowActiveAt(
            true,
            sinceTicks ? machTicksToNs(sinceTicks) : 0ull,
            machTicksToNs(nowTicks),
            kTbSbMainTxWatchdogCeilingNs);
    }
    uint64_t obs = gSbBgObservedTxStartTicks.load(std::memory_order_relaxed);
    if (obs == 0ull) {
        gSbBgObservedTxStartTicks.store(nowTicks, std::memory_order_relaxed);
        obs = nowTicks;
    }
    return tbMetalIsMainTxWindowActiveAt(
        true,
        machTicksToNs(obs),
        machTicksToNs(nowTicks),
        kTbSbImplicitTxWatchdogCeilingNs);
}

static void maybeBindSpringBoardMainTxLevelPtrOnMain(uint32_t callerTxState) {
    if (pthread_main_np() == 0 ||
        gSbMainTxLevelProbed.load(std::memory_order_acquire)) {
        return;
    }
    gSbMainTxLevelProbed.store(true, std::memory_order_release);

    void *startSym = dlsym(RTLD_DEFAULT, "CARenderServerStart");
    if (!startSym) return;
    const uintptr_t strippedStart = stripPacCodePtr(startSym);
    Dl_info qcInfo{};
    uint8_t uuid[16] = {};
    uintptr_t qcSlide = 0u;
    if (!dladdr(reinterpret_cast<const void *>(strippedStart), &qcInfo) ||
        !qcInfo.dli_fbase ||
        !readSharedCacheUuid(uuid) ||
        !tbMetalVerifyQuartzCore24A446Identity(
            reinterpret_cast<uintptr_t>(qcInfo.dli_fbase),
            strippedStart,
            uuid,
            &qcSlide)) {
        return;
    }

    uintptr_t tpidrro = 0u;
#if defined(__aarch64__)
    __asm__ volatile("mrs %0, TPIDRRO_EL0" : "=r"(tpidrro));
#endif
    const uintptr_t tsdBase = tpidrro & ~static_cast<uintptr_t>(7u);
    uintptr_t txAddr = 0u;
    uintptr_t sharedAddr = 0u;
    uint32_t sharedLevel = 0u;
    if (tsdBase == 0u ||
        !shimReadTask(tsdBase + kTbQc24A446TsdSlotTransactionOffset, &txAddr, sizeof(txAddr)) ||
        !shimReadTask(txAddr + kTbQc24A446TxPrivPtrOffset, &sharedAddr, sizeof(sharedAddr)) ||
        !shimReadTask(sharedAddr, &sharedLevel, sizeof(sharedLevel)) ||
        !tbMetalVerifyMainTxSharedAddress(txAddr, sharedAddr, callerTxState, sharedLevel)) {
        return;
    }
    gSbMainTxLevelPtr.store(
        reinterpret_cast<const uint32_t *>(sharedAddr), std::memory_order_release);
}

static void maybeDrainSpringBoardPendingMainModifiers() {
    if (pthread_main_np() == 0 ||
        !gSbAnimKit24A446Verified.load(std::memory_order_acquire)) {
        return;
    }
    AnimKitDrainPendingModifiersFn drainFn =
        gSbAnimKitDrainPendingFn.load(std::memory_order_acquire);
    const void *animMgr = gSbObservedAnimMgr.load(std::memory_order_acquire);
    const uintptr_t onceAddr = gSbAnimKitPendingOnceAddr.load(std::memory_order_acquire);
    if (!drainFn || !animMgr || onceAddr == 0u) {
        return;
    }
    int64_t onceVal = 0;
    if (!shimReadTask(onceAddr, &onceVal, sizeof(onceVal)) || onceVal != -1) {
        return;
    }
    const uintptr_t arrayAddr = gSbAnimKitPendingArrayAddr.load(std::memory_order_acquire);
    if (arrayAddr != 0u) {
        uintptr_t storagePtr = 0u;
        uint64_t pendingCount = 0ull;
        if (shimReadTask(arrayAddr, &storagePtr, sizeof(storagePtr)) &&
            storagePtr != 0u &&
            shimReadTask(storagePtr + 0x10u, &pendingCount, sizeof(pendingCount)) &&
            pendingCount == 0ull) {
            return;
        }
    }
    drainFn(animMgr);
}

static uint32_t *readPmGroupShmemCtl(__unsafe_unretained id grp) {
    if (!grp) return nullptr;
    const void *shmemObj =
        [static_cast<id<Tb376fcCaPresentationModifierGroupLike>>(grp) shmem];
    return tbMetalExtractPmGroupShmemCtl(shmemObj);
}

static void releaseRetiredPendingGroups(const void *const *retired, size_t count) {
    for (size_t i = 0u; i < count; ++i) {
        if (retired[i]) {
            CFRelease(retired[i]);
        }
    }
}

static bool hasSpringBoardPendingServerFlipNow() {
    if (gSbPendingFlipsCountHint.load(std::memory_order_acquire) == 0u) {
        return false;
    }
    const uint64_t nowNs = machTicksToNs(mach_absolute_time());
    const void *retired[TbMetalPendingServerFlipTracker::kMaxPendingGroups] = {};
    size_t retiredCount = 0u;
    bool hasAny = false;
    os_unfair_lock_lock(&gSbPendingFlipsLock);
    retiredCount = gSbPendingFlips.sweepCompleted(
        nowNs, retired, TbMetalPendingServerFlipTracker::kMaxPendingGroups);
    const size_t rem = gSbPendingFlips.size();
    gSbPendingFlipsCountHint.store(static_cast<uint32_t>(rem), std::memory_order_release);
    hasAny = (rem > 0u);
    os_unfair_lock_unlock(&gSbPendingFlipsLock);
    releaseRetiredPendingGroups(retired, retiredCount);
    return hasAny;
}

static bool querySpringBoardGroupPendingServerFlip(
    const void *rawGroup,
    bool *outCommitted = nullptr) {
    if (!rawGroup || gSbPendingFlipsCountHint.load(std::memory_order_acquire) == 0u) {
        return false;
    }
    const uint64_t nowNs = machTicksToNs(mach_absolute_time());
    const void *retired[TbMetalPendingServerFlipTracker::kMaxPendingGroups] = {};
    size_t retiredCount = 0u;
    bool isPending = false;
    os_unfair_lock_lock(&gSbPendingFlipsLock);
    retiredCount = gSbPendingFlips.sweepCompleted(
        nowNs, retired, TbMetalPendingServerFlipTracker::kMaxPendingGroups);
    gSbPendingFlipsCountHint.store(
        static_cast<uint32_t>(gSbPendingFlips.size()), std::memory_order_release);
    isPending = gSbPendingFlips.containsGroup(rawGroup, outCommitted);
    os_unfair_lock_unlock(&gSbPendingFlipsLock);
    releaseRetiredPendingGroups(retired, retiredCount);
    return isPending;
}

static bool waitOrCheckSpringBoardGroupPendingServerFlip(const void *rawGrp) {
    if (!rawGrp || gSbPendingFlipsCountHint.load(std::memory_order_acquire) == 0u) {
        return false;
    }
    bool isCommitted = false;
    if (!querySpringBoardGroupPendingServerFlip(rawGrp, &isCommitted)) {
        return false;
    }
    if (isCommitted && pthread_main_np() != 0) {
        const uint64_t startNs = machTicksToNs(mach_absolute_time());
        while (querySpringBoardGroupPendingServerFlip(rawGrp, &isCommitted)) {
            if (!isCommitted ||
                (machTicksToNs(mach_absolute_time()) - startNs) >=
                    kTbSbServerFlipMainWaitMaxNs) {
                return true;
            }
            sched_yield();
        }
        return false;
    }
    return true;
}

static void armSpringBoardPendingServerFlip(
    const void *rawGroup,
    const uint32_t *ctl,
    uint32_t preReadSlot,
    uint32_t preWriteSlot) {
    if (!rawGroup || !ctl) return;
    const uint64_t nowNs = machTicksToNs(mach_absolute_time());
    const void *retired[TbMetalPendingServerFlipTracker::kMaxPendingGroups] = {};
    size_t retiredCount = 0u;
    os_unfair_lock_lock(&gSbPendingFlipsLock);
    retiredCount = gSbPendingFlips.sweepCompleted(
        nowNs, retired, TbMetalPendingServerFlipTracker::kMaxPendingGroups);
    const bool inserted = gSbPendingFlips.armPending(
        rawGroup, &ctl[0], &ctl[1], preReadSlot, preWriteSlot, nowNs);
    if (inserted) {
        CFRetain(rawGroup);
    }
    gSbPendingFlipsCountHint.store(
        static_cast<uint32_t>(gSbPendingFlips.size()), std::memory_order_release);
    os_unfair_lock_unlock(&gSbPendingFlipsLock);
    releaseRetiredPendingGroups(retired, retiredCount);
}

static void markSpringBoardPendingServerFlipsCommitted() {
    if (gSbPendingFlipsCountHint.load(std::memory_order_acquire) == 0u) {
        return;
    }
    const uint64_t nowNs = machTicksToNs(mach_absolute_time());
    const void *retired[TbMetalPendingServerFlipTracker::kMaxPendingGroups] = {};
    size_t retiredCount = 0u;
    os_unfair_lock_lock(&gSbPendingFlipsLock);
    retiredCount = gSbPendingFlips.sweepCompleted(
        nowNs, retired, TbMetalPendingServerFlipTracker::kMaxPendingGroups);
    gSbPendingFlips.markAllCommitted(nowNs);
    gSbPendingFlipsCountHint.store(
        static_cast<uint32_t>(gSbPendingFlips.size()), std::memory_order_release);
    os_unfair_lock_unlock(&gSbPendingFlipsLock);
    releaseRetiredPendingGroups(retired, retiredCount);
}

static void recordSpringBoardDirtyPmGroup(const void *rawPtr) {
    if (!rawPtr) return;
    os_unfair_lock_lock(&gSbDirtyGroupsLock);
    if (gSbDirtyGroups.recordDirty(rawPtr)) {
        CFRetain(rawPtr);
        gSbDirtyGroupsCountHint.store(
            static_cast<uint32_t>(gSbDirtyGroups.size()), std::memory_order_release);
    }
    os_unfair_lock_unlock(&gSbDirtyGroupsLock);
}

static void clearSpringBoardDirtyPmGroup(const void *rawPtr) {
    if (!rawPtr || gSbDirtyGroupsCountHint.load(std::memory_order_acquire) == 0u) {
        return;
    }
    bool removed = false;
    os_unfair_lock_lock(&gSbDirtyGroupsLock);
    removed = gSbDirtyGroups.clearDirty(rawPtr);
    if (removed) {
        gSbDirtyGroupsCountHint.store(
            static_cast<uint32_t>(gSbDirtyGroups.size()), std::memory_order_release);
    }
    os_unfair_lock_unlock(&gSbDirtyGroupsLock);
    if (removed) {
        CFRelease(rawPtr);
    }
}

static void coalesceSpringBoardPendingPmGroupFlush(
    __unsafe_unretained id self,
    double targetTime) {
    if (!self) return;
    id<Tb376fcCaPresentationModifierGroupLike> grp =
        static_cast<id<Tb376fcCaPresentationModifierGroupLike>>(self);
    if (uint32_t *ctl = readPmGroupShmemCtl(self)) {
        const uint32_t cnt = static_cast<uint32_t>([grp count]);
        __atomic_store_n(&ctl[3], cnt, __ATOMIC_RELEASE);
        if (targetTime > 0.0) {
            const uint32_t wSlot = __atomic_load_n(&ctl[1], __ATOMIC_ACQUIRE) & 1u;
            auto *times = reinterpret_cast<double *>(&ctl[4]);
            times[wSlot] = targetTime;
        }
    }
    [grp resetBitMask];
    clearSpringBoardDirtyPmGroup((__bridge const void *)self);
}

static void drainSpringBoardDirtyPmGroupsCommon(bool transactional) {
    if (gSbDirtyGroupsCountHint.load(std::memory_order_acquire) == 0u) {
        return;
    }

    const void *batch[32] = {};
    for (;;) {
        size_t popped = 0u;
        os_unfair_lock_lock(&gSbDirtyGroupsLock);
        popped = gSbDirtyGroups.drain(batch, sizeof(batch) / sizeof(batch[0]));
        gSbDirtyGroupsCountHint.store(
            static_cast<uint32_t>(gSbDirtyGroups.size()), std::memory_order_release);
        os_unfair_lock_unlock(&gSbDirtyGroupsLock);

        if (popped == 0u) {
            break;
        }
        for (size_t i = 0u; i < popped; ++i) {
            const void *rawPtr = batch[i];
            if (!rawPtr) continue;
            id obj = (__bridge id)const_cast<void *>(rawPtr);
            id<Tb376fcCaPresentationModifierGroupLike> grp =
                static_cast<id<Tb376fcCaPresentationModifierGroupLike>>(obj);
            if ([grp count] > 0u) {
                if (transactional) {
                    [grp setUpdatesAsynchronously:NO];
                    [grp flushWithTransaction];
                } else if (querySpringBoardGroupPendingServerFlip(rawPtr)) {
                    coalesceSpringBoardPendingPmGroupFlush(obj, 0.0);
                } else {
                    [grp setUpdatesAsynchronously:YES];
                    [grp flush];
                }
            }
            CFRelease(rawPtr);
        }
    }
}

static void drainSpringBoardDirtyPmGroupsInPhase1() {
    if (pthread_main_np() != 0) {
        gSbPhase1TailArmed = false;
        if (gSbMainTxWindowOpen) {
            gSbMainTxActiveSinceTicks.store(mach_absolute_time(), std::memory_order_relaxed);
        }
        if (gSbBgTickActiveCount.load(std::memory_order_acquire) != 0u) {
            const uint64_t spinStartNs = machTicksToNs(mach_absolute_time());
            while (gSbBgTickActiveCount.load(std::memory_order_acquire) != 0u) {
                if ((machTicksToNs(mach_absolute_time()) - spinStartNs) >= kTbSbBgTickDrainSpinMaxNs) {
                    break;
                }
                sched_yield();
            }
        }
    }
    maybeDrainSpringBoardPendingMainModifiers();
    drainSpringBoardDirtyPmGroupsCommon(true);
}

static void onSpringBoardMainTxPhase2PostCommit() {
    TbPhase1DepthGuard p2Guard(&gSbMainPhase2Depth);
    if (pthread_main_np() != 0) {
        gSbPhase2ResetArmed = false;
        gSbPhase1TailArmed = false;
        gSbMainTxWindowOpen = false;
    }
    markSpringBoardPendingServerFlipsCommitted();
    gSbBgObservedTxStartTicks.store(0ull, std::memory_order_relaxed);
    gSbMainTxActive.store(false, std::memory_order_release);
    if (gSbDirtyGroupsCountHint.load(std::memory_order_acquire) != 0u) {
        drainSpringBoardDirtyPmGroupsCommon(false);
    }
}

static BOOL armSpringBoardPhase1TailBlock(
    CaTxAddCommitHandlerFn origFn,
    __unsafe_unretained id receiver,
    SEL cmd) {
    // Capture a non-constant scalar so Clang emits a runtime-signed stack block
    // (`_NSConcreteStackBlock` + `pacda`/`pacia`) copied onto the heap by QuartzCore's
    // `_Block_copy`, avoiding static `__DATA_CONST` global-block chained fixups.
    const uint32_t armToken =
        gSbPmGroupArmSeq.fetch_add(1u, std::memory_order_relaxed) + 1u;
    void (^tailBlock)(void) = ^{
        if (armToken != 0u) {
            drainSpringBoardDirtyPmGroupsInPhase1();
        }
    };
    return origFn(receiver, cmd, tailBlock, 1);
}

static BOOL armSpringBoardPhase2ResetBlock(
    CaTxAddCommitHandlerFn origFn,
    __unsafe_unretained id receiver,
    SEL cmd) {
    const uint32_t armToken =
        gSbPmGroupArmSeq.fetch_add(1u, std::memory_order_relaxed) + 1u;
    void (^resetBlock)(void) = ^{
        if (armToken != 0u) {
            onSpringBoardMainTxPhase2PostCommit();
        }
    };
    return origFn(receiver, cmd, resetBlock, 2);
}

static bool armSpringBoardMainTxCallbacksOnMain() {
    if (pthread_main_np() == 0) return false;
    if (gSbMainPhase2Depth.load(std::memory_order_relaxed) != 0u) return false;
    CaTxAddCommitHandlerFn origAdd = gOrigCaTxAddCommitHandler.load(std::memory_order_acquire);
    Class txCls = gCaTransactionCls;
    SEL selAdd = gSelAddCommitHandler;
    if (!origAdd || !txCls || !selAdd) return false;

    id<Tb376fcCaTransactionClassLike> txMeta =
        static_cast<id<Tb376fcCaTransactionClassLike>>(static_cast<id>(txCls));
    const uint32_t curState = [txMeta currentState];
    maybeBindSpringBoardMainTxLevelPtrOnMain(curState);
    if (curState == 0u) {
        return false;
    }
    const int32_t curPhase = [txMeta currentPhase];
    if (!gSbPhase2ResetArmed) {
        if (!tbMetalCanArmPhase2CommitHandler(curState, curPhase)) {
            return false;
        }
        if (!armSpringBoardPhase2ResetBlock(origAdd, txCls, selAdd)) {
            return false;
        }
        gSbPhase2ResetArmed = true;
    }
    if (!gSbPhase1TailArmed &&
        tbMetalCanArmPhase1CommitHandler(curState, curPhase)) {
        if (armSpringBoardPhase1TailBlock(origAdd, txCls, selAdd)) {
            gSbPhase1TailArmed = true;
        }
    }
    if (!gSbMainTxWindowOpen) {
        gSbMainTxActiveSinceTicks.store(mach_absolute_time(), std::memory_order_relaxed);
        gSbMainTxActive.store(true, std::memory_order_release);
        gSbMainTxWindowOpen = true;
    }
    return true;
}

static void recordObservedSpringBoardAnimMgrOnce(__unsafe_unretained id animMgr) {
    if (!animMgr || gSbObservedAnimMgr.load(std::memory_order_acquire) != nullptr) {
        return;
    }
    const void *rawMgr = (__bridge const void *)animMgr;
    if (!rawMgr) return;
    CFRetain(rawMgr);
    const void *expected = nullptr;
    if (!gSbObservedAnimMgr.compare_exchange_strong(
            expected, rawMgr, std::memory_order_acq_rel)) {
        CFRelease(rawMgr);
    }
}

static void shimInProcessAnimMgrDisplayLinkTick(
    __unsafe_unretained id self,
    SEL cmd,
    __unsafe_unretained id displayLink) {
    AnimMgrDisplayLinkTickFn origFn =
        gOrigAnimMgrDisplayLinkTick.load(std::memory_order_acquire);
    if (!origFn) return;
    recordObservedSpringBoardAnimMgrOnce(self);
    if (pthread_main_np() != 0) {
        origFn(self, cmd, displayLink);
        return;
    }
    if (isSpringBoardMainTxActiveNow() || hasSpringBoardPendingServerFlipNow()) {
        return;
    }
    TbPhase1DepthGuard bgActiveGuard(&gSbBgTickActiveCount);
    if (isSpringBoardMainTxActiveNow() || hasSpringBoardPendingServerFlipNow()) {
        return;
    }
    origFn(self, cmd, displayLink);
}

static BOOL shimCaTransactionAddCommitHandler(
    __unsafe_unretained id self,
    SEL cmd,
    __unsafe_unretained id rawBlock,
    intptr_t phase) {
    CaTxAddCommitHandlerFn origFn = gOrigCaTxAddCommitHandler.load(std::memory_order_acquire);
    if (!origFn) return NO;
    if (!rawBlock || pthread_main_np() == 0 || static_cast<int32_t>(phase) != 1) {
        return origFn(self, cmd, rawBlock, phase);
    }

    // QuartzCore's commit-handler lists are LIFO-prepended (`0x1843f8960`), so
    // registering our Phase-1 tail block and Phase-2 post-commit reset block FIRST
    // places each at `next == NULL` (the very end of Phase 1 and Phase 2) with
    // zero wrapper-block allocation around the caller's handler.
    if (!gSbPhase1TailArmed || !gSbPhase2ResetArmed) {
        (void)armSpringBoardMainTxCallbacksOnMain();
    } else if (gSbMainTxWindowOpen) {
        gSbMainTxActiveSinceTicks.store(mach_absolute_time(), std::memory_order_relaxed);
    }
    return origFn(self, cmd, rawBlock, phase);
}

static void shimCaLayerAddPresentationModifier(
    __unsafe_unretained id self,
    SEL cmd,
    __unsafe_unretained id mod) {
    CaLayerAddPmModifierFn origFn =
        gOrigCaLayerAddPmModifier.load(std::memory_order_acquire);
    if (!origFn) return;
    origFn(self, cmd, mod);
    if (!mod || pthread_main_np() == 0) return;

    id grp = [static_cast<id<Tb376fcCaPresentationModifierLike>>(mod) group];
    if (!grp) return;
    recordSpringBoardDirtyPmGroup((__bridge const void *)grp);
    if (!gSbPhase1TailArmed || !gSbPhase2ResetArmed) {
        (void)armSpringBoardMainTxCallbacksOnMain();
    } else if (gSbMainTxWindowOpen) {
        gSbMainTxActiveSinceTicks.store(mach_absolute_time(), std::memory_order_relaxed);
    }
}

static void shimPmModifierWrite(
    __unsafe_unretained id self,
    SEL cmd) {
    PmModifierWriteFn origFn = gOrigPmModifierWrite.load(std::memory_order_acquire);
    if (!origFn) return;
    if (self && pthread_main_np() != 0 &&
        gSbPendingFlipsCountHint.load(std::memory_order_acquire) != 0u) {
        id grp = [static_cast<id<Tb376fcCaPresentationModifierLike>>(self) group];
        (void)waitOrCheckSpringBoardGroupPendingServerFlip((__bridge const void *)grp);
    }
    origFn(self, cmd);
}

static void shimPmGroupMarkWritten(
    __unsafe_unretained id self,
    SEL cmd,
    size_t slot) {
    PmGroupMarkWrittenFn origFn = gOrigPmGroupMarkWritten.load(std::memory_order_acquire);
    if (!origFn) return;
    origFn(self, cmd, slot);
    if (!self || pthread_main_np() == 0) return;

    recordSpringBoardDirtyPmGroup((__bridge const void *)self);
    if (!gSbPhase1TailArmed || !gSbPhase2ResetArmed) {
        (void)armSpringBoardMainTxCallbacksOnMain();
    } else if (gSbMainTxWindowOpen) {
        gSbMainTxActiveSinceTicks.store(mach_absolute_time(), std::memory_order_relaxed);
    }
}

static void shimPmGroupFlushWithTxAndTargetTime(
    __unsafe_unretained id self,
    SEL cmd,
    double targetTime) {
    PmGroupFlushTargetTimeFn origFn =
        gOrigPmGroupFlushWithTxAndTargetTime.load(std::memory_order_acquire);
    if (!origFn) return;
    if (!self) {
        origFn(self, cmd, targetTime);
        return;
    }
    const void *rawSelf = (__bridge const void *)self;
    if (tSbInTxFlushDepth == 0u && pthread_main_np() == 0 &&
        (isSpringBoardMainTxActiveNow() || hasSpringBoardPendingServerFlipNow())) {
        return;
    }
    if (waitOrCheckSpringBoardGroupPendingServerFlip(rawSelf)) {
        coalesceSpringBoardPendingPmGroupFlush(self, targetTime);
        return;
    }

    uint32_t *ctl = readPmGroupShmemCtl(self);
    const uint32_t preRead = ctl ? (__atomic_load_n(&ctl[0], __ATOMIC_ACQUIRE) & 1u) : 0u;
    const uint32_t preWrite = ctl ? (__atomic_load_n(&ctl[1], __ATOMIC_ACQUIRE) & 1u) : 0u;

    [static_cast<id<Tb376fcCaPresentationModifierGroupLike>>(self)
        setUpdatesAsynchronously:NO];
    {
        TbThreadLocalDepthGuard recGuard(&tSbInTxFlushDepth);
        origFn(self, cmd, targetTime);
    }

    if (!ctl) {
        ctl = readPmGroupShmemCtl(self);
    }
    if (ctl) {
        const uint32_t postWrite = __atomic_load_n(&ctl[1], __ATOMIC_ACQUIRE) & 1u;
        if (postWrite == preWrite) {
            armSpringBoardPendingServerFlip(rawSelf, ctl, preRead, preWrite);
        }
    }
    clearSpringBoardDirtyPmGroup(rawSelf);
}

static void shimPmGroupFlushWithTargetTime(
    __unsafe_unretained id self,
    SEL cmd,
    double targetTime) {
    PmGroupFlushTargetTimeFn origFn =
        gOrigPmGroupFlushWithTargetTime.load(std::memory_order_acquire);
    if (!origFn) return;
    if (!self) {
        origFn(self, cmd, targetTime);
        return;
    }

    const void *rawSelf = (__bridge const void *)self;
    const bool isMain = (pthread_main_np() != 0);
    uint32_t callerTxState = 0u;
    if (isMain && gCaTransactionCls) {
        id<Tb376fcCaTransactionClassLike> txMeta =
            static_cast<id<Tb376fcCaTransactionClassLike>>(static_cast<id>(gCaTransactionCls));
        callerTxState = [txMeta currentState];
    }
    const bool offMainBlocked =
        !isMain && (isSpringBoardMainTxActiveNow() || hasSpringBoardPendingServerFlipNow());
    const TbMetalPmFlushRoute route = tbMetalClassifyPmGroupTargetTimeFlush(
        tSbInTxFlushDepth > 0u,
        isMain,
        offMainBlocked,
        callerTxState);

    if (route == TbMetalPmFlushRoute::DeferToMainPhase1) {
        return;
    }
    if (route == TbMetalPmFlushRoute::UpgradeToTransaction &&
        gSelFlushWithTxAndTargetTime != nullptr &&
        gOrigPmGroupFlushWithTxAndTargetTime.load(std::memory_order_acquire) != nullptr) {
        shimPmGroupFlushWithTxAndTargetTime(self, gSelFlushWithTxAndTargetTime, targetTime);
        return;
    }
    if (tSbInTxFlushDepth == 0u && waitOrCheckSpringBoardGroupPendingServerFlip(rawSelf)) {
        coalesceSpringBoardPendingPmGroupFlush(self, targetTime);
        return;
    }

    if (tSbInTxFlushDepth == 0u) {
        [static_cast<id<Tb376fcCaPresentationModifierGroupLike>>(self)
            setUpdatesAsynchronously:YES];
    }
    origFn(self, cmd, targetTime);
    clearSpringBoardDirtyPmGroup(rawSelf);
}

static bool tryInstallSpringBoardPmGroupSync() {
    if (gSbPmGroupSyncInstalled.load(std::memory_order_acquire)) return true;
    std::lock_guard<std::mutex> lock(gSbPmGroupInstallLock);
    if (gSbPmGroupSyncInstalled.load(std::memory_order_relaxed)) return true;

    Class txCls = objc_getClass("CATransaction");
    Class layerCls = objc_getClass("CALayer");
    Class pmModCls = objc_getClass("CAPresentationModifier");
    Class pmGroupCls = objc_getClass("CAPresentationModifierGroup");
    Class animMgrCls = objc_getClass("_TtC12AnimationKit25InProcessAnimationManager");
    if (!txCls || !layerCls || !pmModCls || !pmGroupCls || !animMgrCls) {
        return false;
    }
    // Force Swift/ObjC runtime realization of InProcessAnimationManager before
    // inspecting its direct instance method list.
    (void)[static_cast<id>(animMgrCls) class];

    SEL selAddCommit = sel_registerName("addCommitHandler:forPhase:");
    SEL selCurState = sel_registerName("currentState");
    SEL selCurPhase = sel_registerName("currentPhase");
    SEL selAddPmMod = sel_registerName("addPresentationModifier:");
    SEL selModGroup = sel_registerName("group");
    SEL selModWrite = sel_registerName("write");
    SEL selMarkWritten = sel_registerName("markWritten:");
    SEL selCount = sel_registerName("count");
    SEL selShmem = sel_registerName("shmem");
    SEL selResetBitMask = sel_registerName("resetBitMask");
    SEL selSetUpdatesAsync = sel_registerName("setUpdatesAsynchronously:");
    SEL selFlush = sel_registerName("flush");
    SEL selFlushTx = sel_registerName("flushWithTransaction");
    SEL selFlushTargetTime = sel_registerName("flushWithTargetTime:");
    SEL selFlushTxTargetTime = sel_registerName("flushWithTransactionAndTargetTime:");

    Method mAddCommit = class_getClassMethod(txCls, selAddCommit);
    Method mCurState = class_getClassMethod(txCls, selCurState);
    Method mCurPhase = class_getClassMethod(txCls, selCurPhase);
    Method mAddPmMod = class_getInstanceMethod(layerCls, selAddPmMod);
    Method mModGroup = class_getInstanceMethod(pmModCls, selModGroup);
    Method mModWrite = class_getInstanceMethod(pmModCls, selModWrite);
    Method mMarkWritten = class_getInstanceMethod(pmGroupCls, selMarkWritten);
    Method mCount = class_getInstanceMethod(pmGroupCls, selCount);
    Method mShmem = class_getInstanceMethod(pmGroupCls, selShmem);
    Method mResetBitMask = class_getInstanceMethod(pmGroupCls, selResetBitMask);
    Method mSetUpdatesAsync = class_getInstanceMethod(pmGroupCls, selSetUpdatesAsync);
    Method mFlush = class_getInstanceMethod(pmGroupCls, selFlush);
    Method mFlushTx = class_getInstanceMethod(pmGroupCls, selFlushTx);
    Method mFlushTargetTime = class_getInstanceMethod(pmGroupCls, selFlushTargetTime);
    Method mFlushTxTargetTime = class_getInstanceMethod(pmGroupCls, selFlushTxTargetTime);

    if (!mAddCommit || !mCurState || !mCurPhase ||
        !mAddPmMod || !mModGroup || !mModWrite ||
        !mMarkWritten || !mCount || !mShmem || !mResetBitMask ||
        !mSetUpdatesAsync || !mFlush || !mFlushTx || !mFlushTargetTime || !mFlushTxTargetTime) {
        return false;
    }
    if (!tbMetalIsAddCommitHandlerMethodEncoding(method_getTypeEncoding(mAddCommit))) {
        return false;
    }
    if (!tbMetalIsZeroArgInt32MethodEncoding(method_getTypeEncoding(mCurState)) ||
        !tbMetalIsZeroArgInt32MethodEncoding(method_getTypeEncoding(mCurPhase))) {
        return false;
    }
    if (!tbMetalIsVoidOneObjArgMethodEncoding(method_getTypeEncoding(mAddPmMod)) ||
        !tbMetalIsObjZeroArgMethodEncoding(method_getTypeEncoding(mModGroup)) ||
        !tbMetalIsVoidZeroArgMethodEncoding(method_getTypeEncoding(mModWrite))) {
        return false;
    }
    if (!tbMetalIsVoidUintArgMethodEncoding(method_getTypeEncoding(mMarkWritten)) ||
        !tbMetalIsZeroArgUintMethodEncoding(method_getTypeEncoding(mCount)) ||
        !tbMetalIsPtrZeroArgMethodEncoding(method_getTypeEncoding(mShmem)) ||
        !tbMetalIsVoidZeroArgMethodEncoding(method_getTypeEncoding(mResetBitMask)) ||
        !tbMetalIsVoidBoolArgMethodEncoding(method_getTypeEncoding(mSetUpdatesAsync)) ||
        !tbMetalIsVoidZeroArgMethodEncoding(method_getTypeEncoding(mFlush)) ||
        !tbMetalIsVoidZeroArgMethodEncoding(method_getTypeEncoding(mFlushTx)) ||
        !tbMetalIsVoidDoubleArgMethodEncoding(method_getTypeEncoding(mFlushTargetTime)) ||
        !tbMetalIsVoidDoubleArgMethodEncoding(method_getTypeEncoding(mFlushTxTargetTime))) {
        return false;
    }

    unsigned int animMethodCount = 0u;
    Method *animMethods = class_copyMethodList(animMgrCls, &animMethodCount);
    Method mAnimDisplayLinkTick = nullptr;
    unsigned int matchingTickCount = 0u;
    if (animMethods) {
        for (unsigned int i = 0u; i < animMethodCount; ++i) {
            Method cand = animMethods[i];
            if (cand && tbMetalIsVoidOneObjArgMethodEncoding(method_getTypeEncoding(cand))) {
                mAnimDisplayLinkTick = cand;
                ++matchingTickCount;
            }
        }
        free(animMethods);
    }
    if (matchingTickCount != 1u || !mAnimDisplayLinkTick) {
        return false;
    }

    IMP prevAddCommit = method_getImplementation(mAddCommit);
    IMP prevAddPmMod = method_getImplementation(mAddPmMod);
    IMP prevModWrite = method_getImplementation(mModWrite);
    IMP prevMarkWritten = method_getImplementation(mMarkWritten);
    IMP prevFlushTargetTime = method_getImplementation(mFlushTargetTime);
    IMP prevFlushTxTargetTime = method_getImplementation(mFlushTxTargetTime);
    IMP prevAnimTick = method_getImplementation(mAnimDisplayLinkTick);
    if (!prevAddCommit || !prevAddPmMod || !prevModWrite ||
        !prevMarkWritten || !prevFlushTargetTime || !prevFlushTxTargetTime || !prevAnimTick ||
        prevAddCommit == reinterpret_cast<IMP>(shimCaTransactionAddCommitHandler) ||
        prevAddPmMod == reinterpret_cast<IMP>(shimCaLayerAddPresentationModifier) ||
        prevModWrite == reinterpret_cast<IMP>(shimPmModifierWrite) ||
        prevMarkWritten == reinterpret_cast<IMP>(shimPmGroupMarkWritten) ||
        prevFlushTargetTime == reinterpret_cast<IMP>(shimPmGroupFlushWithTargetTime) ||
        prevFlushTxTargetTime == reinterpret_cast<IMP>(shimPmGroupFlushWithTxAndTargetTime) ||
        prevAnimTick == reinterpret_cast<IMP>(shimInProcessAnimMgrDisplayLinkTick)) {
        return false;
    }

    const uintptr_t strippedAnimTick = stripPacCodePtr(reinterpret_cast<const void *>(prevAnimTick));
    Dl_info akInfo{};
    uint8_t akUuid[16] = {};
    uintptr_t akSlide = 0u;
    const bool akVerified =
        strippedAnimTick != 0u &&
        dladdr(reinterpret_cast<const void *>(strippedAnimTick), &akInfo) != 0 &&
        akInfo.dli_fbase != nullptr &&
        readSharedCacheUuid(akUuid) &&
        tbMetalVerifyAnimationKit24A446Identity(
            reinterpret_cast<uintptr_t>(akInfo.dli_fbase),
            strippedAnimTick,
            class_getInstanceSize(animMgrCls),
            akUuid,
            &akSlide);
    if (akVerified) {
        const uintptr_t drainAddr =
            static_cast<uintptr_t>(kTbAk24A446DrainPendingModifiersUnslid) + akSlide;
        uint64_t prologueWords = 0ull;
        if (shimReadTask(drainAddr, &prologueWords, sizeof(prologueWords)) &&
            tbMetalVerifyAnimKitDrainPrologue(prologueWords)) {
            void *signedDrainPtr = reinterpret_cast<void *>(drainAddr);
#if __has_feature(ptrauth_calls)
            signedDrainPtr = ptrauth_sign_unauthenticated(
                signedDrainPtr, ptrauth_key_function_pointer, 0);
#endif
            gSbAnimKitPendingOnceAddr.store(
                static_cast<uintptr_t>(kTbAk24A446PendingQueueOnceUnslid) + akSlide,
                std::memory_order_release);
            gSbAnimKitPendingArrayAddr.store(
                static_cast<uintptr_t>(kTbAk24A446PendingQueueArrayUnslid) + akSlide,
                std::memory_order_release);
            gSbAnimKitDrainPendingFn.store(
                reinterpret_cast<AnimKitDrainPendingModifiersFn>(signedDrainPtr),
                std::memory_order_release);
            gSbAnimKit24A446Verified.store(true, std::memory_order_release);
        }
    }

    gCaTransactionCls = txCls;
    gSelAddCommitHandler = selAddCommit;
    gSelFlushWithTxAndTargetTime = selFlushTxTargetTime;
    gOrigCaTxAddCommitHandler.store(
        reinterpret_cast<CaTxAddCommitHandlerFn>(prevAddCommit), std::memory_order_release);
    gOrigCaLayerAddPmModifier.store(
        reinterpret_cast<CaLayerAddPmModifierFn>(prevAddPmMod), std::memory_order_release);
    gOrigPmModifierWrite.store(
        reinterpret_cast<PmModifierWriteFn>(prevModWrite), std::memory_order_release);
    gOrigPmGroupMarkWritten.store(
        reinterpret_cast<PmGroupMarkWrittenFn>(prevMarkWritten), std::memory_order_release);
    gOrigPmGroupFlushWithTargetTime.store(
        reinterpret_cast<PmGroupFlushTargetTimeFn>(prevFlushTargetTime), std::memory_order_release);
    gOrigPmGroupFlushWithTxAndTargetTime.store(
        reinterpret_cast<PmGroupFlushTargetTimeFn>(prevFlushTxTargetTime), std::memory_order_release);
    gOrigAnimMgrDisplayLinkTick.store(
        reinterpret_cast<AnimMgrDisplayLinkTickFn>(prevAnimTick), std::memory_order_release);

    (void)method_setImplementation(
        mAnimDisplayLinkTick, reinterpret_cast<IMP>(shimInProcessAnimMgrDisplayLinkTick));
    (void)method_setImplementation(
        mAddCommit, reinterpret_cast<IMP>(shimCaTransactionAddCommitHandler));
    (void)method_setImplementation(
        mAddPmMod, reinterpret_cast<IMP>(shimCaLayerAddPresentationModifier));
    (void)method_setImplementation(
        mModWrite, reinterpret_cast<IMP>(shimPmModifierWrite));
    (void)method_setImplementation(
        mMarkWritten, reinterpret_cast<IMP>(shimPmGroupMarkWritten));
    (void)method_setImplementation(
        mFlushTxTargetTime, reinterpret_cast<IMP>(shimPmGroupFlushWithTxAndTargetTime));
    (void)method_setImplementation(
        mFlushTargetTime, reinterpret_cast<IMP>(shimPmGroupFlushWithTargetTime));

    gSbPmGroupSyncInstalled.store(true, std::memory_order_release);
    return true;
}

static void onDyldImageAddedForSbPmGroupSync(const struct mach_header *, intptr_t) {
    if (gSbPmGroupSyncInstalled.load(std::memory_order_acquire)) return;
    (void)tryInstallSpringBoardPmGroupSync();
}

static void ensureSpringBoardPmGroupSyncAligned() {
    const char *prog = getprogname();
    if (!prog || strcmp(prog, "SpringBoard") != 0) return;
    if (readDispSyncMode() == kTbDispSyncModeOff) return;
    if (!tryInstallSpringBoardPmGroupSync()) {
        if (!gSbPmGroupImageHooked.exchange(true, std::memory_order_acq_rel)) {
            _dyld_register_func_for_add_image(onDyldImageAddedForSbPmGroupSync);
        }
    }
}

__attribute__((constructor)) static void tb376fcIos27MetalShimEarlyInit() {
    ensureBackboardDisplayTimingsAligned();
    ensureSpringBoardPmGroupSyncAligned();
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

    if (isBackboard && readDispSyncMode() != kTbDispSyncModeOff) {
        seedExtendedDisplayTimingsForceOffEnvOnce();
    }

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

    if (isBackboard) {
        ensureBackboardDisplayTimingsAligned();
    } else if (isSpringBoard) {
        ensureSpringBoardPmGroupSyncAligned();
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
