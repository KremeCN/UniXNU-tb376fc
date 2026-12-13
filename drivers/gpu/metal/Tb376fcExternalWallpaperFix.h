// SPDX-License-Identifier: MIT
// External Display wallpaper snapshot retry fix for PaperBoardUI on iPadOS 27 (24A446).
//
// Root cause:
//   When a non-mirroring external display is attached, -[PBUIPosterVariantViewController
//   snapshotIfNeeded:reason:] sets _isSnapshotting = YES before calling
//   _prepareFauxExternalScene (which launches the poster extension asynchronously).
//   Because the faux scene is not yet ready on the initial attempt, snapshotIfNeeded:reason:
//   calls -_scheduleSnapshotIfNeeded: ("scheduling new snapshot because faux <variant>
//   external scene is not ready") while _isSnapshotting is STILL YES, and clears
//   _isSnapshotting = NO only after -_scheduleSnapshotIfNeeded: returns.
//   -_scheduleSnapshotIfNeeded: drops all requests while _isSnapshotting is YES, and
//   _prepareFauxExternalScene's completion block only stores _fauxExternalScene without
//   scheduling a retry — leaving external display wallpaper snapshots deadlocked (black
//   external wallpaper over _SBWallpaperWindow's blackColor backdrop) and leaking the
//   unused faux poster scene.
//
// Fix:
//   Intercept -[PBUIPosterVariantViewController _scheduleSnapshotIfNeeded:] in SpringBoard.
//   When called re-entrantly while isSnapshotting == YES specifically for a not-ready faux
//   external scene, defer a bounded, coalesced retry onto the main queue after _isSnapshotting
//   clears, and reset the per-controller retry budget whenever -_snapshotScene:completion:
//   begins a real capture.
#pragma once

#include <cctype>
#include <cstdint>
#include <cstring>

struct TbExtWallpaperRetryState {
    uint32_t consecutiveRetries = 0U;
    bool timerPending = false;
};

struct TbExtWallpaperRetryDecision {
    bool shouldDefer = false;
    uint32_t delayMs = 0U;
};

static constexpr uint32_t kTbExtWallpaperMaxRetries = 20U;
static constexpr uint32_t kTbExtWallpaperInitialDelayMs = 250U;
static constexpr uint32_t kTbExtWallpaperBackoffDelayMs = 500U;

static inline bool tbExtWallpaperContainsAsciiCI(const char *haystack, const char *needle) {
    if (!haystack || !needle || !needle[0]) return false;
    const size_t needleLen = std::strlen(needle);
    for (const char *p = haystack; *p; ++p) {
        size_t i = 0U;
        while (i < needleLen && p[i] != '\0' &&
               std::tolower(static_cast<unsigned char>(p[i])) ==
                   std::tolower(static_cast<unsigned char>(needle[i]))) {
            ++i;
        }
        if (i == needleLen) return true;
    }
    return false;
}

static inline bool tbExtWallpaperIsFauxSceneNotReadyReason(const char *reason) {
    if (!reason || !reason[0]) return false;
    return tbExtWallpaperContainsAsciiCI(reason, "faux") &&
           tbExtWallpaperContainsAsciiCI(reason, "not ready");
}

static inline TbExtWallpaperRetryDecision tbExtWallpaperOnScheduleAttempt(
    TbExtWallpaperRetryState &state,
    bool isSnapshotting,
    const char *reason) {
    if (!isSnapshotting || !tbExtWallpaperIsFauxSceneNotReadyReason(reason)) {
        return TbExtWallpaperRetryDecision{false, 0U};
    }
    if (state.timerPending || state.consecutiveRetries >= kTbExtWallpaperMaxRetries) {
        return TbExtWallpaperRetryDecision{false, 0U};
    }
    const uint32_t attempt = state.consecutiveRetries;
    state.consecutiveRetries += 1U;
    state.timerPending = true;
    const uint32_t delayMs = (attempt == 0U) ? kTbExtWallpaperInitialDelayMs : kTbExtWallpaperBackoffDelayMs;
    return TbExtWallpaperRetryDecision{true, delayMs};
}

static inline void tbExtWallpaperOnTimerFired(TbExtWallpaperRetryState &state) {
    state.timerPending = false;
}

static inline void tbExtWallpaperOnSnapshotStarted(TbExtWallpaperRetryState &state) {
    state.consecutiveRetries = 0U;
    state.timerPending = false;
}

#ifdef __OBJC__

#import <Foundation/Foundation.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <atomic>

static IMP gTbExtWpOrigScheduleSnapshot = nullptr;
static IMP gTbExtWpOrigSnapshotScene = nullptr;
static const void *const kTbExtWpRetryBoxKey = &kTbExtWpRetryBoxKey;

static TbExtWallpaperRetryState *tbExtWpRetryStateForController(id controller, bool create) {
    if (!controller) return nullptr;
    NSMutableData *box = objc_getAssociatedObject(controller, kTbExtWpRetryBoxKey);
    if (!box) {
        if (!create) return nullptr;
        TbExtWallpaperRetryState initial{};
        box = [NSMutableData dataWithBytes:&initial length:sizeof(initial)];
        if (!box) return nullptr;
        objc_setAssociatedObject(controller, kTbExtWpRetryBoxKey, box, OBJC_ASSOCIATION_RETAIN_NONATOMIC);
    }
    return (box.length == sizeof(TbExtWallpaperRetryState))
               ? static_cast<TbExtWallpaperRetryState *>(box.mutableBytes)
               : nullptr;
}

static void tbExtWpScheduleSnapshotIfNeeded(id self, SEL _cmd, id reason) {
    bool shouldDefer = false;
    uint32_t delayMs = 0U;
    if (self && [self respondsToSelector:sel_registerName("isSnapshotting")]) {
        const BOOL isSnapshotting = ((BOOL (*)(id, SEL))objc_msgSend)(self, sel_registerName("isSnapshotting"));
        const char *reasonUtf8 = [reason isKindOfClass:[NSString class]] ? [(NSString *)reason UTF8String] : nullptr;
        if (isSnapshotting && reasonUtf8) {
            if (TbExtWallpaperRetryState *state = tbExtWpRetryStateForController(self, true)) {
                const TbExtWallpaperRetryDecision dec =
                    tbExtWallpaperOnScheduleAttempt(*state, true, reasonUtf8);
                shouldDefer = dec.shouldDefer;
                delayMs = dec.delayMs;
            }
        }
    }

    if (IMP orig = __atomic_load_n(&gTbExtWpOrigScheduleSnapshot, __ATOMIC_ACQUIRE)) {
        ((void (*)(id, SEL, id))orig)(self, _cmd, reason);
    }

    if (shouldDefer) {
        __weak id weakSelf = self;
        NSString *reasonCopy = [reason isKindOfClass:[NSString class]] ? [(NSString *)reason copy] : nil;
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, static_cast<int64_t>(delayMs) * NSEC_PER_MSEC),
                       dispatch_get_main_queue(), ^{
            id strongSelf = weakSelf;
            if (!strongSelf) return;
            if (TbExtWallpaperRetryState *state = tbExtWpRetryStateForController(strongSelf, false)) {
                tbExtWallpaperOnTimerFired(*state);
            }
            if ([strongSelf respondsToSelector:sel_registerName("isSnapshotting")] &&
                ((BOOL (*)(id, SEL))objc_msgSend)(strongSelf, sel_registerName("isSnapshotting"))) {
                return;
            }
            ((void (*)(id, SEL, id))objc_msgSend)(
                strongSelf, sel_registerName("_scheduleSnapshotIfNeeded:"), reasonCopy ?: @"faux external scene retry");
        });
    }
}

static void tbExtWpSnapshotSceneCompletion(id self, SEL _cmd, id scene, id completion) {
    if (TbExtWallpaperRetryState *state = tbExtWpRetryStateForController(self, false)) {
        tbExtWallpaperOnSnapshotStarted(*state);
    }
    if (IMP orig = __atomic_load_n(&gTbExtWpOrigSnapshotScene, __ATOMIC_ACQUIRE)) {
        ((void (*)(id, SEL, id, id))orig)(self, _cmd, scene, completion);
    }
}

static void tbExtWallpaperInstallSnapshotRetryFix() {
    static std::atomic<bool> installed{false};
    if (installed.exchange(true, std::memory_order_acq_rel)) return;
    Class cls = objc_getClass("PBUIPosterVariantViewController");
    if (!cls) return;

    auto swizzleOwn = [](Class targetCls, SEL sel, IMP newImp, IMP *outOrig) {
        Method m = class_getInstanceMethod(targetCls, sel);
        if (!m) return;
        Class superCls = class_getSuperclass(targetCls);
        if (superCls && class_getInstanceMethod(superCls, sel) == m) return;
        IMP orig = method_getImplementation(m);
        if (!orig || orig == newImp) return;
        if (outOrig) __atomic_store_n(outOrig, orig, __ATOMIC_RELEASE);
        method_setImplementation(m, newImp);
    };

    swizzleOwn(cls, sel_registerName("_scheduleSnapshotIfNeeded:"),
               reinterpret_cast<IMP>(tbExtWpScheduleSnapshotIfNeeded), &gTbExtWpOrigScheduleSnapshot);
    swizzleOwn(cls, sel_registerName("_snapshotScene:completion:"),
               reinterpret_cast<IMP>(tbExtWpSnapshotSceneCompletion), &gTbExtWpOrigSnapshotScene);
}

#endif // __OBJC__
