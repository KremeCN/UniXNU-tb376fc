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

// Fail-closed ObjC method signature validator for void-returning two-object-arg
// selectors such as `-[CALayer addAnimation:forKey:]` (`v32@0:8@16@24`).
static inline bool tbMetalIsEncodingDigit(char c) {
    return c >= '0' && c <= '9';
}

static inline bool tbMetalIsEncodingQualifier(char c) {
    return c == 'r' || c == 'n' || c == 'N' || c == 'o' || c == 'O' || c == 'R' || c == 'V';
}

static inline const char *tbMetalSkipEncodingQualifiers(const char *p) {
    while (p && tbMetalIsEncodingQualifier(*p)) {
        ++p;
    }
    return p;
}

static inline bool tbMetalIsIntEncodingType(char c) {
    return c == 'i' || c == 'I' || c == 'q' || c == 'Q' || c == 'l' || c == 'L';
}

// Matches `- (void)foo` (`v16@0:8` or `Vv16@0:8`): void return, receiver `@`, selector `:`, zero extra args.
static inline bool tbMetalIsVoidZeroArgMethodEncoding(const char *typeEncoding) {
    if (!typeEncoding) return false;
    const char *p = tbMetalSkipEncodingQualifiers(typeEncoding);
    if (*p != 'v') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != '@') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != ':') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    return *p == '\0';
}

// Matches `- (void)foo:(NSUInteger)arg` (`v24@0:8Q16`): void return, `@`, `:`, single integer arg.
static inline bool tbMetalIsVoidUintArgMethodEncoding(const char *typeEncoding) {
    if (!typeEncoding) return false;
    const char *p = tbMetalSkipEncodingQualifiers(typeEncoding);
    if (*p != 'v') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != '@') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != ':') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    p = tbMetalSkipEncodingQualifiers(p);
    if (!tbMetalIsIntEncodingType(*p)) return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    return *p == '\0';
}

// Matches `- (void)foo:(BOOL)flag` (`v20@0:8B16` / `v20@0:8c16`).
static inline bool tbMetalIsVoidBoolArgMethodEncoding(const char *typeEncoding) {
    if (!typeEncoding) return false;
    const char *p = tbMetalSkipEncodingQualifiers(typeEncoding);
    if (*p != 'v') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != '@') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != ':') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    p = tbMetalSkipEncodingQualifiers(p);
    if (*p != 'B' && *p != 'c') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    return *p == '\0';
}

// Matches `- (void)foo:(CFTimeInterval)t` (`v24@0:8d16`).
static inline bool tbMetalIsVoidDoubleArgMethodEncoding(const char *typeEncoding) {
    if (!typeEncoding) return false;
    const char *p = tbMetalSkipEncodingQualifiers(typeEncoding);
    if (*p != 'v') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != '@') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != ':') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    p = tbMetalSkipEncodingQualifiers(p);
    if (*p != 'd') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    return *p == '\0';
}

// Matches `- (void)foo:(id)obj` (`v24@0:8@16`), excluding block parameters (`@?`).
static inline bool tbMetalIsVoidOneObjArgMethodEncoding(const char *typeEncoding) {
    if (!typeEncoding) return false;
    const char *p = tbMetalSkipEncodingQualifiers(typeEncoding);
    if (*p != 'v') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != '@') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != ':') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    p = tbMetalSkipEncodingQualifiers(p);
    if (*p != '@') return false;
    ++p;
    if (*p == '?') return false;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    return *p == '\0';
}

// Matches `- (id)actionForKey:(NSString *)key` (`@24@0:8@16`), excluding block types (`@?`).
static inline bool tbMetalIsObjOneObjArgMethodEncoding(const char *typeEncoding) {
    if (!typeEncoding) return false;
    const char *p = tbMetalSkipEncodingQualifiers(typeEncoding);
    if (*p != '@') return false;
    ++p;
    if (*p == '?') return false;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != '@') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != ':') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    p = tbMetalSkipEncodingQualifiers(p);
    if (*p != '@') return false;
    ++p;
    if (*p == '?') return false;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    return *p == '\0';
}

// Matches `- (id)group` (`@16@0:8`), excluding block return (`@?`).
static inline bool tbMetalIsObjZeroArgMethodEncoding(const char *typeEncoding) {
    if (!typeEncoding) return false;
    const char *p = tbMetalSkipEncodingQualifiers(typeEncoding);
    if (*p != '@') return false;
    ++p;
    if (*p == '?') return false;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != '@') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != ':') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    return *p == '\0';
}

// Matches `- (void *)shmem` / `- (struct Shmem *)shmem` (`^v16@0:8`, `^{Shmem=...}16@0:8`).
static inline bool tbMetalIsPtrZeroArgMethodEncoding(const char *typeEncoding) {
    if (!typeEncoding) return false;
    const char *p = tbMetalSkipEncodingQualifiers(typeEncoding);
    if (*p != '^') return false;
    while (*p == '^') ++p;
    p = tbMetalSkipEncodingQualifiers(p);
    if (*p == '{' || *p == '(' || *p == '[') {
        const char openCh = *p;
        const char closeCh = (openCh == '{') ? '}' : ((openCh == '(') ? ')' : ']');
        uint32_t depth = 1u;
        ++p;
        while (*p != '\0' && depth > 0u) {
            if (*p == openCh) {
                ++depth;
            } else if (*p == closeCh) {
                --depth;
            }
            ++p;
        }
        if (depth != 0u) return false;
    } else if (*p != '\0' && *p != '@' && *p != ':' && !tbMetalIsEncodingDigit(*p)) {
        ++p;
    } else {
        return false;
    }
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != '@') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != ':') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    return *p == '\0';
}

// Matches `+ (int)currentPhase` / `+ (unsigned int)currentState` (`i16@0:8`, `I16@0:8`, `q16@0:8`, `Q16@0:8`).
static inline bool tbMetalIsZeroArgInt32MethodEncoding(const char *typeEncoding) {
    if (!typeEncoding) return false;
    const char *p = tbMetalSkipEncodingQualifiers(typeEncoding);
    if (!tbMetalIsIntEncodingType(*p) && *p != 'B' && *p != 'c') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != '@') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != ':') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    return *p == '\0';
}

// Matches `- (NSUInteger)count` (`Q16@0:8` / `I16@0:8`).
static inline bool tbMetalIsZeroArgUintMethodEncoding(const char *typeEncoding) {
    if (!typeEncoding) return false;
    const char *p = tbMetalSkipEncodingQualifiers(typeEncoding);
    if (!tbMetalIsIntEncodingType(*p)) return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != '@') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != ':') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    return *p == '\0';
}

// Matches `+[CATransaction addCommitHandler:(void(^)(void))block forPhase:(CATransactionPhase)phase]`
// (`v32@0:8@?16i24`, `B32@0:8@?16i24`, `v32@0:8@?<v@?>16i24`, `B32@0:8@?16q24`, `c32@0:8@16i24`, etc.).
static inline bool tbMetalIsAddCommitHandlerMethodEncoding(const char *typeEncoding) {
    if (!typeEncoding) return false;
    const char *p = tbMetalSkipEncodingQualifiers(typeEncoding);
    if (*p != 'v' && *p != 'B' && *p != 'c') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != '@') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    if (*p != ':') return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    p = tbMetalSkipEncodingQualifiers(p);
    if (*p != '@') return false;
    ++p;
    if (*p == '?') {
        ++p;
        if (*p == '<') {
            uint32_t depth = 1u;
            ++p;
            while (*p != '\0' && depth > 0u) {
                if (*p == '<') {
                    ++depth;
                } else if (*p == '>') {
                    --depth;
                }
                ++p;
            }
            if (depth != 0u) return false;
        }
    }
    while (tbMetalIsEncodingDigit(*p)) ++p;
    p = tbMetalSkipEncodingQualifiers(p);
    if (!tbMetalIsIntEncodingType(*p)) return false;
    ++p;
    while (tbMetalIsEncodingDigit(*p)) ++p;
    return *p == '\0';
}

// ============================================================================
// 6. CAPresentationModifierGroup Phase-1 Commit Flush Alignment Policy
// ============================================================================
// On 120 Hz ProMotion displays, UIKit / AnimationKit drives fluid spring
// transitions (such as SpringBoard's Home-to-App-Switcher entry) by mutating
// CALayer model properties to their final settled destination in the active
// CATransaction and attaching additive/absolute CAPresentationModifier instances
// backed by a CAPresentationModifierGroup shared-memory ring.
//
// During CATransaction Phase 1 (Pre-Commit), AnimationKit's InProcessAnimationManager
// commit handler creates new CAPresentationModifierGroup instances (or writes
// retargeted initial offsets via `-[CAPresentationModifier setValue:velocity:]`
// -> `-[CAPresentationModifierGroup markWritten:]`), writing initial values into
// the pending write slot while leaving `shmem->active_count == 0` (or leaving the
// previous read slot active). When an animation's preferred frame-rate step
// fraction on a 120 Hz display is `< 1.0` (e.g., 60 Hz / 80 Hz spring step
// `0.5` / `0.667`), AnimationKit returns from its Phase-1 commit handler without
// calling `-[CAPresentationModifierGroup flushWithTransactionAndTargetTime:]`.
// Microseconds later, `CA::Context::commit_transaction` serializes the final
// CALayer model coordinates to `CARenderServer`, which observes `active_count == 0`
// (or stale read-slot offsets) for 1-2 frames and composites the raw destination
// card geometry before the next display-link tick flips the modifier shmem slot.
//
// Tracking groups dirtied via `-markWritten:` on the main-thread transaction
// path, clearing them automatically on `-resetBitMask` whenever AnimationKit
// flushes them itself, and draining any remaining unflushed groups via
// `-[CAPresentationModifierGroup flushWithTransaction]` at the tail of Phase 1
// (strictly before `CA::Transaction::commit` harvests transaction commands and
// serializes layers) guarantees atomic Frame-0 presentation-modifier visibility.

// Returns true iff `CA::Transaction`'s current phase (`[tx->priv + 0x38]`) permits
// registering a `forPhase:1` commit handler without warning or exception
// (`CA::Transaction` phase-rank table allows `forPhase:1` when `currentPhase` is
// -1, 0, 2, 3, or 4, regardless of whether the transaction is implicit or explicit).
static inline bool tbMetalCanArmPhase1ForCurrentPhase(int32_t txCurrentPhase) {
    return txCurrentPhase == -1 ||
           txCurrentPhase == 0 ||
           txCurrentPhase == 2 ||
           txCurrentPhase == 3 ||
           txCurrentPhase == 4;
}

// Returns true iff an explicit or pushed transaction is active (`currentState != 0`)
// and its current phase permits registering `forPhase:1`.
static inline bool tbMetalCanArmPhase1CommitHandler(
    uint32_t txCurrentState,
    int32_t txCurrentPhase) {
    if (txCurrentState == 0u) {
        return false;
    }
    return tbMetalCanArmPhase1ForCurrentPhase(txCurrentPhase);
}

// Returns true iff `CA::Transaction`'s current phase (`[tx->priv + 0x38]`) permits
// registering a `forPhase:2` (post-commit) handler without warning or exception
// (`CA::Transaction` phase-rank table allows `forPhase:2` when `currentPhase` is
// -1, 4, 0, 3, or 1, and rejects when already in Phase 2 or Phase 5).
static inline bool tbMetalCanArmPhase2ForCurrentPhase(int32_t txCurrentPhase) {
    return txCurrentPhase == -1 ||
           txCurrentPhase == 4 ||
           txCurrentPhase == 0 ||
           txCurrentPhase == 3 ||
           txCurrentPhase == 1;
}

static inline bool tbMetalCanArmPhase2CommitHandler(
    uint32_t txCurrentState,
    int32_t txCurrentPhase) {
    if (txCurrentState == 0u) {
        return false;
    }
    return tbMetalCanArmPhase2ForCurrentPhase(txCurrentPhase);
}

// Two-tier main-thread CATransaction deferral ceilings for serializing AnimationKit's
// background InProcessAnimationManager CADisplayLink tick:
//   - Explicit animation transaction window (`kTbSbMainTxWatchdogCeilingNs = 500 ms`):
//     once main thread registers a Phase-1 commit handler or writes presentation
//     modifiers, InProcessAnimationManager already holds retargeted springs coupled
//     to uncommitted CALayer model coordinates (including 100-150 ms App Switcher
//     dismiss/layout commits) and must stay deferred until Phase-2 post-commit +
//     CARenderServer shmem flip, while still bounded against abandoned transactions.
//   - Implicit non-animation transaction observation (`kTbSbImplicitTxWatchdogCeilingNs = 64 ms`):
//     when main thread has `CA::Transaction::Shared::level > 0` before touching presentation
//     modifiers or Phase-1 animation handlers, defer up to 64 ms (covering pre-animation UIKit
//     layout before `[UIView animate...]` arms Phase 1) and fail open beyond 64 ms so
//     pure non-animation stalls cannot freeze unrelated 120 Hz background springs.
static constexpr uint64_t kTbSbMainTxWatchdogCeilingNs = 500000000ULL;
static constexpr uint64_t kTbSbImplicitTxWatchdogCeilingNs = 64000000ULL;
static constexpr uint64_t kTbSbBgTickDrainSpinMaxNs = 500000ULL;
static constexpr uint64_t kTbSbPendingServerFlipPostCommitTimeoutNs = 16000000ULL;
static constexpr uint64_t kTbSbPendingServerFlipPreCommitTimeoutNs = 500000000ULL;
static constexpr uint64_t kTbSbServerFlipMainWaitMaxNs = 2500000ULL;

static constexpr size_t kTbQcPmShmemByteSizeOffset = 0x10u;
static constexpr size_t kTbQcPmShmemCtlPtrOffset = 0x18u;
static constexpr size_t kTbQcPmShmemMinByteSize = 0x28u;

// Validates a `CA::Render::Shmem` wrapper returned by `-[CAPresentationModifierGroup shmem]`
// (`[shmem + 0x10]` = mapped byte size >= 0x28, `[shmem + 0x18]` = 4-byte-aligned `ctl` header)
// matching `CA::Render::Shmem::flush` (`0x1845804a0`).
static inline uint32_t *tbMetalExtractPmGroupShmemCtl(const void *shmemObj) {
    if (!shmemObj) {
        return nullptr;
    }
    const auto *bytes = static_cast<const uint8_t *>(shmemObj);
    size_t byteSize = 0u;
    uint32_t *ctl = nullptr;
    std::memcpy(&byteSize, bytes + kTbQcPmShmemByteSizeOffset, sizeof(byteSize));
    std::memcpy(&ctl, bytes + kTbQcPmShmemCtlPtrOffset, sizeof(ctl));
    if (byteSize < kTbQcPmShmemMinByteSize || !ctl ||
        (reinterpret_cast<uintptr_t>(ctl) & 0x3u) != 0u) {
        return nullptr;
    }
    return ctl;
}

// Tracks `CAPresentationModifierGroup` instances that enqueued a transactional
// `0x1b`/`0x24` shared-memory slot flip (`flushWithTransactionAndTargetTime:` with
// `_localContextId != 0`), where client `ctl[1]` (`write_slot`) remains unchanged
// until `CARenderServer` executes `CA::Render::Shmem::flush` (`0x1845804a0`, which
// unconditionally toggles `ctl[1] ^= 1` and publishes `ctl[0] = (ctl[0] & ~1) | ctl[1]`
// via `casal`). Deferring background ticks and coalescing intra-window flushes until
// `CARenderServer`'s atomic `ctl[0]`/`ctl[1]` flip lands prevents pre-flipping `ctl[1]`
// on the client and causing `0x1845804a0` to XOR-1 double-toggle back to the stale slot.
struct TbMetalPendingServerFlipEntry {
    const void *groupPtr = nullptr;
    const uint32_t *ctl0Ptr = nullptr;
    const uint32_t *writeSlotPtr = nullptr;
    uint32_t expectedReadSlot = 0u;
    uint32_t expectedWriteSlot = 0u;
    uint64_t armedNs = 0ULL;
    uint64_t postCommitNs = 0ULL;
    bool committed = false;
};

struct TbMetalPendingServerFlipTracker {
    static constexpr size_t kMaxPendingGroups = 32u;
    TbMetalPendingServerFlipEntry entries[kMaxPendingGroups] = {};
    size_t count = 0u;

    static inline bool isEntrySatisfiedOrExpired(
        const TbMetalPendingServerFlipEntry &e,
        uint64_t nowNs) {
        if (!e.groupPtr || !e.ctl0Ptr || !e.writeSlotPtr) {
            return true;
        }
        const uint32_t curReadSlot = __atomic_load_n(e.ctl0Ptr, __ATOMIC_ACQUIRE) & 1u;
        const uint32_t curWriteSlot = __atomic_load_n(e.writeSlotPtr, __ATOMIC_ACQUIRE) & 1u;
        if (curReadSlot == e.expectedReadSlot || curWriteSlot == e.expectedWriteSlot) {
            return true;
        }
        if (e.committed) {
            if (e.postCommitNs != 0ULL && nowNs > e.postCommitNs &&
                (nowNs - e.postCommitNs) > kTbSbPendingServerFlipPostCommitTimeoutNs) {
                return true;
            }
        } else if (e.armedNs != 0ULL && nowNs > e.armedNs &&
                   (nowNs - e.armedNs) > kTbSbPendingServerFlipPreCommitTimeoutNs) {
            return true;
        }
        return false;
    }

    // Sweeps entries whose server flip landed in shared memory or whose safety timeout
    // expired, writing retired `groupPtr`s into `outRetired` so caller can release +1
    // retains outside the lock.
    size_t sweepCompleted(uint64_t nowNs, const void **outRetired, size_t maxRetired) {
        size_t retiredCount = 0u;
        size_t dst = 0u;
        for (size_t i = 0u; i < count; ++i) {
            if (isEntrySatisfiedOrExpired(entries[i], nowNs)) {
                if (outRetired && retiredCount < maxRetired && entries[i].groupPtr) {
                    outRetired[retiredCount++] = entries[i].groupPtr;
                }
            } else {
                if (dst != i) {
                    entries[dst] = entries[i];
                }
                ++dst;
            }
        }
        for (size_t i = dst; i < count; ++i) {
            entries[i] = TbMetalPendingServerFlipEntry{};
        }
        count = dst;
        return retiredCount;
    }

    // Registers an in-flight server flip expecting `(preReadSlot ^ 1, preWriteSlot ^ 1)`.
    // Returns true iff newly inserted (caller acquires +1 retain), false if null, already
    // present (updated in place with zero extra retain), or at capacity.
    bool armPending(
        const void *groupPtr,
        const uint32_t *ctl0Ptr,
        const uint32_t *writeSlotPtr,
        uint32_t preReadSlot,
        uint32_t preWriteSlot,
        uint64_t nowNs) {
        if (!groupPtr || !ctl0Ptr || !writeSlotPtr) {
            return false;
        }
        const uint32_t expRead = (preReadSlot & 1u) ^ 1u;
        const uint32_t expWrite = (preWriteSlot & 1u) ^ 1u;
        for (size_t i = 0u; i < count; ++i) {
            if (entries[i].groupPtr == groupPtr) {
                entries[i].ctl0Ptr = ctl0Ptr;
                entries[i].writeSlotPtr = writeSlotPtr;
                entries[i].expectedReadSlot = expRead;
                entries[i].expectedWriteSlot = expWrite;
                entries[i].armedNs = nowNs;
                entries[i].postCommitNs = 0ULL;
                entries[i].committed = false;
                return false;
            }
        }
        if (count >= kMaxPendingGroups) {
            return false;
        }
        TbMetalPendingServerFlipEntry &e = entries[count++];
        e.groupPtr = groupPtr;
        e.ctl0Ptr = ctl0Ptr;
        e.writeSlotPtr = writeSlotPtr;
        e.expectedReadSlot = expRead;
        e.expectedWriteSlot = expWrite;
        e.armedNs = nowNs;
        e.postCommitNs = 0ULL;
        e.committed = false;
        return true;
    }

    void markAllCommitted(uint64_t nowNs) {
        for (size_t i = 0u; i < count; ++i) {
            if (!entries[i].committed) {
                entries[i].committed = true;
                entries[i].postCommitNs = nowNs;
            }
        }
    }

    bool containsGroup(const void *groupPtr, bool *outCommitted = nullptr) const {
        if (!groupPtr) {
            return false;
        }
        for (size_t i = 0u; i < count; ++i) {
            if (entries[i].groupPtr == groupPtr) {
                if (outCommitted) {
                    *outCommitted = entries[i].committed;
                }
                return true;
            }
        }
        return false;
    }

    size_t size() const { return count; }
};

static inline bool tbMetalIsMainTxWindowActiveAt(
    bool activeFlag,
    uint64_t sinceNs,
    uint64_t nowNs,
    uint64_t ceilingNs = kTbSbMainTxWatchdogCeilingNs) {
    if (!activeFlag) {
        return false;
    }
    if (sinceNs != 0ULL && nowNs > sinceNs &&
        (nowNs - sinceNs) > ceilingNs) {
        return false;
    }
    return true;
}

enum class TbMetalPmFlushRoute : uint8_t {
    PassthroughClear = 0u,
    DeferToMainPhase1 = 1u,
    UpgradeToTransaction = 2u,
};

// Classifies `-[CAPresentationModifierGroup flushWithTargetTime:]` calls in SpringBoard:
//   - Recursive fallback from `flushWithTransactionAndTargetTime:` (`_localContextId == 0`)
//     always passes through once and clears dirty tracking (zero recursion).
//   - Off-main-thread flushes while an uncommitted main-thread CATransaction window is open
//     defer shmem slot flip until main-thread Phase-1/post-commit drain so retargeted
//     modifiers never apply one frame early onto pre-commit CALayer model geometry.
//   - Main-thread flushes inside an active CATransaction (`callerTxState != 0`) upgrade to
//     `flushWithTransactionAndTargetTime:` so `0x1b` flips shmem atomically with layer commit.
static inline TbMetalPmFlushRoute tbMetalClassifyPmGroupTargetTimeFlush(
    bool inRecursiveTxFlush,
    bool isMainThread,
    bool mainTxWindowActive,
    uint32_t callerTxState) {
    if (inRecursiveTxFlush) {
        return TbMetalPmFlushRoute::PassthroughClear;
    }
    if (!isMainThread && mainTxWindowActive) {
        return TbMetalPmFlushRoute::DeferToMainPhase1;
    }
    if (isMainThread && callerTxState != 0u) {
        return TbMetalPmFlushRoute::UpgradeToTransaction;
    }
    return TbMetalPmFlushRoute::PassthroughClear;
}

struct TbMetalDirtyGroupTracker {
    static constexpr size_t kMaxTrackedGroups = 128u;
    const void *entries[kMaxTrackedGroups] = {};
    size_t count = 0u;

    // Inserts `groupPtr` in FIFO order if not already tracked.
    // Returns true iff newly inserted (caller acquires +1 retain), false if null,
    // already present, or at capacity.
    bool recordDirty(const void *groupPtr) {
        if (!groupPtr) return false;
        for (size_t i = 0u; i < count; ++i) {
            if (entries[i] == groupPtr) {
                return false;
            }
        }
        if (count >= kMaxTrackedGroups) {
            return false;
        }
        entries[count++] = groupPtr;
        return true;
    }

    // Removes `groupPtr` if tracked, preserving FIFO order of remaining groups.
    // Returns true iff removed (caller releases +1 retain).
    bool clearDirty(const void *groupPtr) {
        if (!groupPtr || count == 0u) return false;
        for (size_t i = 0u; i < count; ++i) {
            if (entries[i] == groupPtr) {
                for (size_t j = i + 1u; j < count; ++j) {
                    entries[j - 1u] = entries[j];
                }
                entries[--count] = nullptr;
                return true;
            }
        }
        return false;
    }

    // Pops up to `maxOut` tracked pointers in FIFO order into `outBuf`.
    size_t drain(const void **outBuf, size_t maxOut) {
        if (!outBuf || maxOut == 0u || count == 0u) return 0u;
        const size_t n = (count < maxOut) ? count : maxOut;
        for (size_t i = 0u; i < n; ++i) {
            outBuf[i] = entries[i];
        }
        const size_t rem = count - n;
        for (size_t i = 0u; i < rem; ++i) {
            entries[i] = entries[i + n];
        }
        for (size_t i = rem; i < count; ++i) {
            entries[i] = nullptr;
        }
        count = rem;
        return n;
    }

    size_t size() const { return count; }
};

// ============================================================================
// 7. Compositor Client-Server 2-Quanta Frame Target Alignment Policy
// ============================================================================
// On iPadOS 27 (24A446), AppleInternalDisplay defaults to setting bit 8
// (`0x100`, `uses_extended_display_timings`) in `[disp + 0x2a8]` while keeping
// bit 4 (`0x10`, `SupportsPerseus` 120 Hz 2-quanta hardware minimum duration).
// When bit 8 is set without Apple MFB hardware timing queues:
//   - `preferred_frame_duration()` (`vtable +0x398`) returns 4 quanta (16.67 ms)
//     while `CARenderServer` (`DisplayTimer::thread_loop`) steps at 2 quanta
//     (8.33 ms, evaluating committed transactions at `T_eval = V_{k+1}`);
//   - `DisplayTimings` shared memory `[shmem + 0x08]` adds +8.33 ms extra client
//     latency (`200,000` ticks @ 24 MHz), causing implicit `_UIUpdate` /
//     `CADisplayLink` transitions (such as Home-to-App-Switcher entry) to stamp
//     `anim.beginTime = targetTimestamp = V_{k+2}` while `CARenderServer`
//     evaluates Frame 0 at `T_eval = V_{k+1} < anim.beginTime`, exposing one
//     un-animated model-layer frame before fly-in begins.
//
// Controlled by `tb376fc-disp-sync=<mode>` (default: 1 = enabled; 0 = disabled
// stock behavior for A/B verification):
//   - Forces QuartzCore float debug value 52 (`0x1e7021090`) to `2.0f` (tri-state
//     force-off in `0x1844eecec`) and clears `[0x1e7020b04] = 0`;
//   - Clears bit 8 (`0x100`) on verified live `AppleInternalDisplay` instances
//     while preserving bit 4 (`0x10`, 120 Hz 2-quanta `SupportsPerseus`);
//   - Reconciles `[shmem + 0x08] = 0` and any idle 4-quanta cached duration in
//     `[shmem + 0x34/+0x38] -> 2` under the `[shmem + 0x1c]` seqlock so client
//     `targetTimestamp` and server `T_eval` align identically to `V_{k+1}` at
//     full 120 Hz.
static constexpr uint32_t kTbDispSyncModeOff = 0u;
static constexpr uint32_t kTbDispSyncModeDefault = 1u;
static constexpr uint32_t kTbDispSyncModeMax = 3u;

static constexpr unsigned int kTbQcExtendedDisplayTimingsDebugIdx = 52u;
static constexpr float kTbQcExtendedDisplayTimingsForceOffFloat = 2.0f;

static constexpr uint64_t kTbQc24A446TextUnslidBase = 0x1843e7000ULL;
static constexpr uint64_t kTbQc24A446RenderServerStartUnslid = 0x1846dce88ULL;
static constexpr uint64_t kTbQc24A446UsesExtTimingsFnUnslid = 0x1843f09e4ULL;
static constexpr uint64_t kTbQc24A446PreferredFrameDurFnUnslid = 0x1844ee6ecULL;
static constexpr uint64_t kTbQc24A446AltPreferredFrameDurFnUnslid = 0x1844ef6f4ULL;
static constexpr uint64_t kTbQc24A446DebugVal52Unslid = 0x1e7021090ULL;
static constexpr uint64_t kTbQc24A446ExtTimingsFlagUnslid = 0x1e7020b04ULL;
static constexpr uint64_t kTbQc24A446DisplayListUnslid = 0x1e3fd8e90ULL;
static constexpr uint64_t kTbQc24A446DisplayListLockUnslid = 0x1e3fd8ec8ULL;

static constexpr size_t kTbQc24A446DispFlagsOffset = 0x2a8u;
static constexpr uint32_t kTbQc24A446DispFlagSupportsPerseus = 0x10u;
static constexpr uint32_t kTbQc24A446DispFlagExtendedTimings = 0x100u;
static constexpr size_t kTbQc24A446DispTimingsLockOffset = 0x66f0u;
static constexpr size_t kTbQc24A446DispTimingsInitByteOffset = 0x66f4u;
static constexpr size_t kTbQc24A446DispTimingsShmemPtrOffset = 0x6700u;
static constexpr size_t kTbQc24A446DispIdleQuantaGateOffset = 0x6b60u;
static constexpr size_t kTbQc24A446VtableSlotUsesExtTimings = 0xa0u;
static constexpr size_t kTbQc24A446VtableSlotPreferredFrameDur = 0x398u;
static constexpr size_t kTbQc24A446TimingsShmemMinBytes = 0x58u;

// Expected iPadOS 27.0.1 (24A446, iPad17,x) dyld_shared_cache UUID.
static constexpr uint8_t kTbQc24A446ExpectedUuid[16] = {
    0xCEu, 0x33u, 0xB2u, 0xBAu, 0x2Eu, 0xBBu, 0x3Bu, 0x58u,
    0xA0u, 0x4Eu, 0x19u, 0x53u, 0xE1u, 0x21u, 0x12u, 0xAEu,
};

// iPadOS 27.0.1 (24A446) AnimationKit.InProcessAnimationManager binary identity
// and 24-byte ExecutionModeStorage (`[mgr + 0x10]`) layout:
//   +0x10: uint8_t pendingFlushesWithTransaction (0 = false, 1 = true, 2 = .none)
//   +0x11: uint8_t pendingIsBackground           (0 = .mainThread, 1 = .background)
//   +0x12: uint8_t activeFlushesWithTransaction  (0 = false, 1 = true)
//   +0x13: uint8_t activeIsBackground            (0 = .mainThread, 1 = .background)
//   +0x14: os_unfair_lock                        (protects +0x10..+0x13)
// Switching SpringBoard's per-display InProcessAnimationManager to Apple's native
// `.mainThread(flushesWithTransaction: false)` mode runs its 120 Hz CADisplayLink
// on `[NSRunLoop mainRunLoop]` (`NSRunLoopCommonModes`), ensuring `createModifier`
// attaches `CAPresentationModifier` synchronously (`pthread_main_np() == 1`) and
// preventing background-thread ticks from preempting mid-layout switcher commits.
static constexpr uint64_t kTbAk24A446TextUnslidBase = 0x19f131000ULL;
static constexpr uint64_t kTbAk24A446DisplayLinkFireImpUnslid = 0x19f140af8ULL;
static constexpr uint64_t kTbAk24A446DrainPendingModifiersUnslid = 0x19f150a44ULL;
static constexpr uint64_t kTbAk24A446PendingQueueOnceUnslid = 0x1e7067400ULL;
static constexpr uint64_t kTbAk24A446PendingQueueArrayUnslid = 0x1e706ab18ULL;
static constexpr uint64_t kTbAk24A446DrainPendingPrologueWords = 0xd101c3ffd503237fULL;
static constexpr size_t kTbAk24A446AnimMgrMinInstanceSize = 0x1e0u;
static constexpr size_t kTbAk24A446AnimMgrExecModeStorageOffset = 0x10u;
static constexpr size_t kTbAk24A446ExecModeStorageMinBytes = 0x18u;
static constexpr size_t kTbAk24A446ExecModePendingFlushTxOffset = 0x10u;
static constexpr size_t kTbAk24A446ExecModePendingBgOffset = 0x11u;
static constexpr size_t kTbAk24A446ExecModeActiveFlushTxOffset = 0x12u;
static constexpr size_t kTbAk24A446ExecModeActiveBgOffset = 0x13u;
static constexpr size_t kTbAk24A446ExecModeLockOffset = 0x14u;
static constexpr uint8_t kTbAk24A446ExecModePendingNone = 2u;

static constexpr size_t kTbQc24A446TsdSlotTransactionOffset = 0x240u;
static constexpr size_t kTbQc24A446TxPrivPtrOffset = 0x78u;
static constexpr size_t kTbQc24A446TxInlinePrivOffset = 0x88u;

// Validates QuartzCore 24A446 main-thread `CA::Transaction` (`[TPIDRRO_EL0 + 0x240]`)
// inline `Shared` block invariant (`[tx + 0x78] == tx + 0x88`, where `[shared + 0x0]`
// is the atomic `uint32_t level` maintained via `ldaddal` at `0x1843fa23c`).
static inline bool tbMetalVerifyMainTxSharedAddress(
    uintptr_t txAddr,
    uintptr_t sharedAddr,
    uint32_t callerTxState,
    uint32_t sharedLevel) {
    if (txAddr == 0u || (txAddr & 0x7u) != 0u) {
        return false;
    }
    if (sharedAddr != txAddr + kTbQc24A446TxInlinePrivOffset) {
        return false;
    }
    return (callerTxState != 0u) == (sharedLevel != 0u);
}

static inline bool tbMetalVerifyAnimKitDrainPrologue(uint64_t firstEightBytes) {
    return firstEightBytes == kTbAk24A446DrainPendingPrologueWords;
}

static inline bool tbMetalVerifyAnimationKit24A446Identity(
    uintptr_t machHeaderAddr,
    uintptr_t strippedDisplayLinkFireImp,
    size_t instanceSize,
    const uint8_t uuid[16],
    uintptr_t *outSlide) {
    if (!uuid || !outSlide ||
        instanceSize < kTbAk24A446AnimMgrMinInstanceSize ||
        machHeaderAddr < kTbAk24A446TextUnslidBase ||
        strippedDisplayLinkFireImp < machHeaderAddr) {
        return false;
    }
    if (std::memcmp(uuid, kTbQc24A446ExpectedUuid, sizeof(kTbQc24A446ExpectedUuid)) != 0) {
        return false;
    }
    const uint64_t expectedImpOffset =
        kTbAk24A446DisplayLinkFireImpUnslid - kTbAk24A446TextUnslidBase;
    if (static_cast<uint64_t>(strippedDisplayLinkFireImp - machHeaderAddr) != expectedImpOffset) {
        return false;
    }
    *outSlide = machHeaderAddr - static_cast<uintptr_t>(kTbAk24A446TextUnslidBase);
    return true;
}

static inline bool tbMetalValidateAnimMgrExecModeBytes(const uint8_t *cfgBytes) {
    if (!cfgBytes) return false;
    return cfgBytes[kTbAk24A446ExecModePendingFlushTxOffset] <= kTbAk24A446ExecModePendingNone &&
           cfgBytes[kTbAk24A446ExecModePendingBgOffset] <= 1u &&
           cfgBytes[kTbAk24A446ExecModeActiveFlushTxOffset] <= 1u &&
           cfgBytes[kTbAk24A446ExecModeActiveBgOffset] <= 1u;
}

// Reconciles `InProcessAnimationManager`'s 24-byte `ExecutionModeStorage` block
// (caller holds `os_unfair_lock` at `+0x14`) toward `.mainThread(flushesWithTransaction: false)`:
//   - When `displayLinkIdle == true`, writes active `+0x12 = 0, +0x13 = 0` immediately
//     and clears pending `+0x10 = 2 (.none), +0x11 = 0`.
//   - When `displayLinkIdle == false` (active background tick in flight) and active
//     mode is not yet `.mainThread(flushesWithTransaction: false)`, queues pending
//     `+0x10 = 0, +0x11 = 0` so `InProcessAnimationManager`'s own displayLink-stop
//     handler (`0x19f145610`) promotes it atomically on the next idle transition.
// Returns true iff `cfgBytes` passed structural validation and is now active or queued
// for `.mainThread(flushesWithTransaction: false)`.
static inline bool tbMetalReconcileAnimMgrMainThreadMode(
    uint8_t *cfgBytes,
    bool displayLinkIdle) {
    if (!tbMetalValidateAnimMgrExecModeBytes(cfgBytes)) {
        return false;
    }
    if (displayLinkIdle) {
        cfgBytes[kTbAk24A446ExecModeActiveFlushTxOffset] = 0u;
        cfgBytes[kTbAk24A446ExecModeActiveBgOffset] = 0u;
        cfgBytes[kTbAk24A446ExecModePendingFlushTxOffset] = kTbAk24A446ExecModePendingNone;
        cfgBytes[kTbAk24A446ExecModePendingBgOffset] = 0u;
        return true;
    }
    const bool alreadyActiveMain =
        (cfgBytes[kTbAk24A446ExecModeActiveFlushTxOffset] == 0u) &&
        (cfgBytes[kTbAk24A446ExecModeActiveBgOffset] == 0u);
    if (alreadyActiveMain) {
        if (cfgBytes[kTbAk24A446ExecModePendingFlushTxOffset] != kTbAk24A446ExecModePendingNone &&
            (cfgBytes[kTbAk24A446ExecModePendingFlushTxOffset] != 0u ||
             cfgBytes[kTbAk24A446ExecModePendingBgOffset] != 0u)) {
            cfgBytes[kTbAk24A446ExecModePendingFlushTxOffset] = kTbAk24A446ExecModePendingNone;
            cfgBytes[kTbAk24A446ExecModePendingBgOffset] = 0u;
        }
        return true;
    }
    cfgBytes[kTbAk24A446ExecModePendingFlushTxOffset] = 0u;
    cfgBytes[kTbAk24A446ExecModePendingBgOffset] = 0u;
    return true;
}

// Parses whitespace-delimited `tb376fc-disp-sync=<mode>` from kern.bootargs.
// Defaults to `kTbDispSyncModeDefault` (1) when absent; returns 0 when explicitly
// set to 0 or if malformed/out-of-range (fail-closed to stock behavior).
static inline uint32_t tbMetalParseDispSyncBootArgs(const char *bootArgs) {
    if (!bootArgs) return kTbDispSyncModeDefault;
    static constexpr const char kPrefix[] = "tb376fc-disp-sync=";
    static constexpr size_t kPrefixLen = sizeof(kPrefix) - 1u;

    uint32_t result = kTbDispSyncModeDefault;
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
                parsed > kTbDispSyncModeMax) {
                return kTbDispSyncModeOff;
            }
            result = parsed;
        }
    }
    return result;
}

static inline bool tbMetalVerifyQuartzCore24A446Identity(
    uintptr_t machHeaderAddr,
    uintptr_t strippedRenderServerStart,
    const uint8_t uuid[16],
    uintptr_t *outSlide) {
    if (!uuid || !outSlide || machHeaderAddr < kTbQc24A446TextUnslidBase ||
        strippedRenderServerStart < machHeaderAddr) {
        return false;
    }
    if (std::memcmp(uuid, kTbQc24A446ExpectedUuid, sizeof(kTbQc24A446ExpectedUuid)) != 0) {
        return false;
    }
    const uint64_t expectedSymOffset =
        kTbQc24A446RenderServerStartUnslid - kTbQc24A446TextUnslidBase;
    if (static_cast<uint64_t>(strippedRenderServerStart - machHeaderAddr) != expectedSymOffset) {
        return false;
    }
    *outSlide = machHeaderAddr - static_cast<uintptr_t>(kTbQc24A446TextUnslidBase);
    return true;
}

static inline bool tbMetalVerifyInternalDisplayVtable24A446(
    uintptr_t slide,
    uintptr_t strippedSlotUsesExtTimings,
    uintptr_t strippedSlotPreferredFrameDur) {
    if (strippedSlotUsesExtTimings !=
        (static_cast<uintptr_t>(kTbQc24A446UsesExtTimingsFnUnslid) + slide)) {
        return false;
    }
    return strippedSlotPreferredFrameDur ==
               (static_cast<uintptr_t>(kTbQc24A446PreferredFrameDurFnUnslid) + slide) ||
           strippedSlotPreferredFrameDur ==
               (static_cast<uintptr_t>(kTbQc24A446AltPreferredFrameDurFnUnslid) + slide);
}

// Reconciles an active 88-byte DisplayTimings shared-memory block under
// `disp + 0x66f0` lock: clears `extra_client_latency_ticks` (`+0x08`) to 0,
// resets `disp[+0x66f4]` when uninitialized or dirty so `0x1843f9ba8`
// re-validates cleanly, and updates any cached 4-quanta preferred interval
// (`+0x34` / `+0x38`) to 2 quanta under the odd/even seqlock at `+0x1c`.
static inline bool tbMetalReconcileDisplayTimingsShmem(
    uint8_t *shmemBytes,
    uint8_t *dispInitByte66f4,
    bool forceResetInitByte = false) {
    if (!shmemBytes) {
        if (dispInitByte66f4) {
            __atomic_store_n(dispInitByte66f4, static_cast<uint8_t>(0u), __ATOMIC_RELEASE);
        }
        return false;
    }
    auto *extraLatencyPtr = reinterpret_cast<uint64_t *>(shmemBytes + 0x08u);
    auto *seqLockPtr = reinterpret_cast<uint32_t *>(shmemBytes + 0x1cu);
    auto *durSlot0Ptr = reinterpret_cast<uint32_t *>(shmemBytes + 0x34u);
    auto *durSlot1Ptr = reinterpret_cast<uint32_t *>(shmemBytes + 0x38u);

    const uint64_t prevExtra = __atomic_load_n(extraLatencyPtr, __ATOMIC_ACQUIRE);
    if (prevExtra != 0ULL || forceResetInitByte) {
        if (dispInitByte66f4) {
            __atomic_store_n(dispInitByte66f4, static_cast<uint8_t>(0u), __ATOMIC_RELEASE);
        }
        __atomic_store_n(extraLatencyPtr, 0ULL, __ATOMIC_RELEASE);
    }

    const uint32_t d0 = __atomic_load_n(durSlot0Ptr, __ATOMIC_ACQUIRE);
    const uint32_t d1 = __atomic_load_n(durSlot1Ptr, __ATOMIC_ACQUIRE);
    if (d0 == 4u || d1 == 4u) {
        const uint32_t oldSeq = __atomic_fetch_add(seqLockPtr, 1u, __ATOMIC_ACQ_REL);
        if (d0 == 4u) {
            __atomic_store_n(durSlot0Ptr, 2u, __ATOMIC_RELEASE);
        }
        if (d1 == 4u) {
            __atomic_store_n(durSlot1Ptr, 2u, __ATOMIC_RELEASE);
        }
        __atomic_store_n(seqLockPtr, oldSeq + 2u, __ATOMIC_RELEASE);
    }
    return true;
}
