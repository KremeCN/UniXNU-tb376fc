// SPDX-License-Identifier: MIT
// Compositor encode pipeline and targeted backdrop optimization helpers for
// NativeAdrenoMetal on TB376FC (Adreno 825, iPadOS 27).
//
// Pure ISO C++17 header (zero Apple/Objective-C framework dependencies) so
// every policy invariant, hash structure, boot-arg parser, and QuartzCore
// debug-option dispatcher can be exhaustively verified under host ASan+UBSan.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

// ============================================================================
// 1. 2-way Set-Associative Resource Ownership Memo (2 KiB pointer array)
// ============================================================================
// Replaces the 256-slot direct-mapped memo on NBCommandBuffer with a 128-set,
// 2-way set-associative Fibonacci-hashed table of identical pointer footprint.
// Heavy compositor frames (Control Center, App Switcher) reference 80-150
// distinct buffers/textures/samplers/pipelines per command buffer; 2-way
// associativity eliminates birthday-paradox conflict thrashing into
// [_resourceOwners addObject:].
struct TbMetalOwnMemo {
    static constexpr size_t kSets = 128u;
    static constexpr size_t kWays = 2u;
    static constexpr size_t kSlots = kSets * kWays;

    const void *ways[kSets][kWays] = {};
    uint8_t mru[kSets] = {};

    inline void clear() {
        std::memset(ways, 0, sizeof(ways));
        std::memset(mru, 0, sizeof(mru));
    }

    static inline size_t setIndex(const void *p) {
        const uint64_t k = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(p)) >> 4;
        // 64-bit Knuth / Fibonacci multiplier (floor(2^64 / phi)), top 7 bits -> [0, 127].
        return static_cast<size_t>((k * 11400714819323198485ULL) >> 57);
    }

    // Returns true on cache hit (or nullptr, which needs no ownership retention).
    // On miss, inserts p into an empty way or the LRU way of its set and returns false.
    inline bool hitOrInsert(const void *p) {
        if (!p) return true;
        const size_t set = setIndex(p);
        if (ways[set][0] == p) {
            mru[set] = 0u;
            return true;
        }
        if (ways[set][1] == p) {
            mru[set] = 1u;
            return true;
        }
        uint8_t victim;
        if (!ways[set][0]) {
            victim = 0u;
        } else if (!ways[set][1]) {
            victim = 1u;
        } else {
            victim = static_cast<uint8_t>(mru[set] ^ 1u);
        }
        ways[set][victim] = p;
        mru[set] = victim;
        return false;
    }
};

// ============================================================================
// 2. Non-Blocking commitAndWaitUntilSubmitted Policy (RenderServer Internal CBs)
// ============================================================================
// QuartzCore's CA::OGL::MetalContext::flush() calls [cb commitAndWaitUntilSubmitted]
// between intermediate offscreen passes (e.g. Control Center backdrop/blur CB1)
// and the final display composite pass (CB2). Waiting synchronously on CB1's
// EncodeThread + Vulkan submit + KMD ring write stalls com.apple.coreanimation
// before CB2 encoding can even begin.
//
// Deferring waitUntilScheduledRaw is strictly FIFO-safe ONLY when all invariants
// hold:
//   - Process is backboardd (RenderServer) with async EncodeThread active;
//   - Command buffer has zero external visibility: no nativePresentation, no
//     presentDrawable, no external writes, no written IOSurfaces or wrapped
//     buffers, no registered scheduledHandlers, and no local encode failure.
// All subsequent CBs from backboardd enter the same single-consumer FIFO
// EncodeThread -> VkQueue -> KMD RB0, and the final scanout CB2 (which writes
// an IOSurface and sets nativePresentation) still drains and waits for RB0
// before IOMFB swap validation. Explicit waitUntilScheduled/waitUntilCompleted
// calls also drain synchronously.
struct TbMetalSubmitWaitContext {
    bool isRenderServer = false;
    bool encodeThreadEnabled = false;
    bool hasNativePresentation = false;
    bool hasPresentDrawables = false;
    bool hasExternalWrite = false;
    bool hasWrittenSurfaces = false;
    bool hasWrittenWrappedBuffers = false;
    bool hasScheduledHandlers = false;
    bool failedLocally = false;
};

static inline bool tbMetalShouldDeferSubmittedWait(const TbMetalSubmitWaitContext &ctx) {
    return ctx.isRenderServer &&
           ctx.encodeThreadEnabled &&
           !ctx.hasNativePresentation &&
           !ctx.hasPresentDrawables &&
           !ctx.hasExternalWrite &&
           !ctx.hasWrittenSurfaces &&
           !ctx.hasWrittenWrappedBuffers &&
           !ctx.hasScheduledHandlers &&
           !ctx.failedLocally;
}

// ============================================================================
// 3. Lock-Free Unchanged-Seed Fast-Skip for Cacheable IOSurfaces
// ============================================================================
// In backboardd, dozens of sampled app/wallpaper/widget IOSurfaces are cacheable
// (cacheKind == 1) with an unchanged nonzero IOSurfaceGetSeed() across frames.
// Checking the backing NBBuffer's atomic last-cleaned seed before touching
// IOSurfaceGetBaseAddress/AllocSize/ID, sorting, or acquiring gSurfaceSeedLock
// preserves exact coherence invariants while eliminating per-commit lock/sort
// overhead. The atomic seed is cleared to 0 on replaceRegion:, GPU write
// (afterGpu == true), or when surfaceId == 0.
static constexpr size_t kTbSurfaceCleanFastSkipClientMinBytes = 4u * 1024u * 1024u;

struct TbMetalSurfaceCleanQuery {
    bool afterGpu = false;
    bool isRenderServer = false;
    uint8_t cacheKind = 0u;
    uint32_t currentSeed = 0u;
    uint32_t lastCleanedSeed = 0u;
    size_t alignedBytes = 0u;
};

static inline bool tbMetalCanFastSkipCleanedSurface(const TbMetalSurfaceCleanQuery &q) {
    if (q.afterGpu || q.cacheKind != 1u || q.alignedBytes == 0u ||
        q.currentSeed == 0u || q.currentSeed != q.lastCleanedSeed) {
        return false;
    }
    if (q.isRenderServer) return true;
    return q.alignedBytes > kTbSurfaceCleanFastSkipClientMinBytes;
}

// ============================================================================
// 4. EncodeThread Burst Drain Bound
// ============================================================================
// Drains consecutive ready EncodeBatches under a single @autoreleasepool and
// OwnedWord turnstile lease, eliminating redundant seq_cst wake/clear cycles
// and maintaining uninterrupted RT priority donation during multi-batch CB
// bursts. Always exits immediately when a batch carries a drainSignal so
// encodeDrain() callers wake with zero added latency.
static constexpr uint32_t kTbEncodeBurstMaxBatches = 16u;

static inline bool tbMetalShouldContinueEncodeBurst(
    uint32_t drainedCount,
    bool batchHadDrainSignal,
    bool queueHasNext) {
    return !batchHadDrainSignal && queueHasNext && drainedCount < kTbEncodeBurstMaxBatches;
}

// ============================================================================
// 5. Targeted Control Center & Compositor Backdrop Optimization Policy
// ============================================================================
// Controlled by a single clean opt-in boot argument for A/B verification:
//   tb376fc-backdrop-opt=<mask>   (default: 0 = stock visual behavior)
//
// Bitmask flags:
//   0x01  Control Center standard overlay material (SpringBoard): routes
//         -[CCUIOverlayBackgroundView supportsAdvancedBackdropRendering] to NO
//         so Control Center uses Apple's built-in overlayBackground.materialrecipe
//         MTMaterialView with built-in backdrop scale adjustment instead of the
//         full-resolution gaussianBlur(radius=110) mask layer + oversized (+400 px)
//         variableBlur fragment mipmap pyramid. Keeps all Control Center tiles,
//         sliders, glyphs, and foreground UI at native 3504x2190.
//   0x02  Quarter-scale backdrop captures (backboardd): sets QuartzCore
//         CA_BACKDROP_SCALE=4 (0.25x backdrop offscreen scale) via dynamic dlsym
//         while keeping all foreground text/UI crisp at native 3504x2190.
//   0x04  Triple-buffered compositor latency (backboardd): enables QuartzCore
//         CA_FORCE_TRIPLE_BUFFERED_LATENCY via dynamic dlsym so IOMFBDisplay
//         overlaps next-frame compositor encode with active scanout latch across
//         NativeLegacyDisplay's multi-slot pending swap queue.
static constexpr uint32_t kTbBackdropOptNone = 0u;
static constexpr uint32_t kTbBackdropOptCcStandardOverlay = 1u << 0;
static constexpr uint32_t kTbBackdropOptQuarterScale = 1u << 1;
static constexpr uint32_t kTbBackdropOptTripleBuffer = 1u << 2;
static constexpr uint32_t kTbBackdropOptValidMask =
    kTbBackdropOptCcStandardOverlay |
    kTbBackdropOptQuarterScale |
    kTbBackdropOptTripleBuffer;
static constexpr float kTbBackdropScaleQuarterDivisor = 4.0f;

static inline bool tbMetalIsSpace(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

static inline bool tbMetalParseStrictU32(const char *s, size_t len, uint32_t *outVal) {
    if (!s || !outVal || len == 0u) return false;
    uint32_t base = 10u;
    size_t i = 0u;
    if (len >= 2u && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        base = 16u;
        i = 2u;
        if (i == len) return false;
    }
    uint64_t acc = 0u;
    for (; i < len; ++i) {
        const char ch = s[i];
        uint32_t digit = 0u;
        if (ch >= '0' && ch <= '9') {
            digit = static_cast<uint32_t>(ch - '0');
        } else if (base == 16u && ch >= 'a' && ch <= 'f') {
            digit = 10u + static_cast<uint32_t>(ch - 'a');
        } else if (base == 16u && ch >= 'A' && ch <= 'F') {
            digit = 10u + static_cast<uint32_t>(ch - 'A');
        } else {
            return false;
        }
        acc = acc * base + digit;
        if (acc > 0xFFFFFFFFULL) return false;
    }
    *outVal = static_cast<uint32_t>(acc);
    return true;
}

// Parses whitespace-delimited `tb376fc-backdrop-opt=<mask>` from kern.bootargs.
// Fails closed to 0 if absent, malformed, or containing bits outside ValidMask.
static inline uint32_t tbMetalParseBackdropOptBootArgs(const char *bootArgs) {
    if (!bootArgs) return kTbBackdropOptNone;
    static constexpr const char kPrefix[] = "tb376fc-backdrop-opt=";
    static constexpr size_t kPrefixLen = sizeof(kPrefix) - 1u;

    uint32_t result = kTbBackdropOptNone;
    const char *p = bootArgs;
    while (*p) {
        while (*p && tbMetalIsSpace(*p)) ++p;
        if (!*p) break;
        const char *tokStart = p;
        while (*p && !tbMetalIsSpace(*p)) ++p;
        const size_t tokLen = static_cast<size_t>(p - tokStart);
        if (tokLen >= kPrefixLen && std::memcmp(tokStart, kPrefix, kPrefixLen) == 0) {
            uint32_t parsed = 0u;
            if (!tbMetalParseStrictU32(tokStart + kPrefixLen, tokLen - kPrefixLen, &parsed) ||
                (parsed & ~kTbBackdropOptValidMask) != 0u) {
                return kTbBackdropOptNone;
            }
            result = parsed;
        }
    }
    return result;
}

struct TbMetalBackdropOptAction {
    bool disableDisplayScaling = false;
    bool setQuarterBackdropScale = false;
    bool setTripleBufferedLatency = false;
    bool useCcStandardOverlay = false;
};

static inline TbMetalBackdropOptAction tbMetalResolveBackdropOptActions(
    const char *progName,
    uint32_t optMask) {
    TbMetalBackdropOptAction act{};
    if (!progName) return act;
    const uint32_t safeMask = optMask & kTbBackdropOptValidMask;
    if (std::strcmp(progName, "backboardd") == 0) {
        act.disableDisplayScaling = true;
        act.setQuarterBackdropScale = (safeMask & kTbBackdropOptQuarterScale) != 0u;
        act.setTripleBufferedLatency = (safeMask & kTbBackdropOptTripleBuffer) != 0u;
    } else if (std::strcmp(progName, "SpringBoard") == 0) {
        act.useCcStandardOverlay = (safeMask & kTbBackdropOptCcStandardOverlay) != 0u;
    }
    return act;
}

static constexpr uint32_t kTbQcAppliedDisplayScaling = 1u << 0;
static constexpr uint32_t kTbQcAppliedQuarterScale = 1u << 1;
static constexpr uint32_t kTbQcAppliedTripleBuffer = 1u << 2;

struct TbMetalQuartzCoreDebugCallbacks {
    const char *(*getOptName)(unsigned int) = nullptr;
    void (*setOpt)(unsigned int, bool) = nullptr;
    const char *(*getValName)(unsigned int) = nullptr;
    void (*setValFloat)(unsigned int, float) = nullptr;
    const char *displayScalingOptName = "CA_DISABLE_DISPLAY_SCALING";
};

// Dynamically applies requested QuartzCore debug options/values through
// dlsym-resolved callbacks (zero QuartzCore linkage). Returns bitmask of
// kTbQcApplied* flags indicating which settings were located and applied.
static inline uint32_t tbMetalApplyQuartzCoreDebugOptions(
    const TbMetalBackdropOptAction &act,
    const TbMetalQuartzCoreDebugCallbacks &cb) {
    uint32_t applied = 0u;
    static constexpr unsigned int kMaxDebugEntries = 1024u;
    const char *dispOptName = cb.displayScalingOptName ? cb.displayScalingOptName : "CA_DISABLE_DISPLAY_SCALING";

    const bool needDispScale = act.disableDisplayScaling;
    const bool needTriple = act.setTripleBufferedLatency;
    if ((needDispScale || needTriple) && cb.getOptName && cb.setOpt) {
        bool doneDisp = !needDispScale;
        bool doneTriple = !needTriple;
        for (unsigned int i = 0u; i < kMaxDebugEntries && (!doneDisp || !doneTriple); ++i) {
            const char *name = cb.getOptName(i);
            if (!name) break;
            if (!doneDisp && std::strcmp(name, dispOptName) == 0) {
                cb.setOpt(i, true);
                applied |= kTbQcAppliedDisplayScaling;
                doneDisp = true;
            } else if (!doneTriple && std::strcmp(name, "CA_FORCE_TRIPLE_BUFFERED_LATENCY") == 0) {
                cb.setOpt(i, true);
                applied |= kTbQcAppliedTripleBuffer;
                doneTriple = true;
            }
        }
    }

    if (act.setQuarterBackdropScale && cb.getValName && cb.setValFloat) {
        for (unsigned int i = 0u; i < kMaxDebugEntries; ++i) {
            const char *name = cb.getValName(i);
            if (!name) break;
            if (std::strcmp(name, "CA_BACKDROP_SCALE") == 0) {
                cb.setValFloat(i, kTbBackdropScaleQuarterDivisor);
                applied |= kTbQcAppliedQuarterScale;
                break;
            }
        }
    }

    return applied;
}

// Fail-closed ObjC method signature validator for BOOL-returning zero-arg
// selectors (`B16@0:8` on arm64e or `c...` on legacy BOOL encodings).
static inline bool tbMetalIsZeroArgBoolMethodEncoding(const char *typeEncoding) {
    if (!typeEncoding) return false;
    return typeEncoding[0] == 'B' || typeEncoding[0] == 'c';
}
