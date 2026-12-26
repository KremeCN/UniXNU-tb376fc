// SPDX-License-Identifier: MIT
// Standalone host ASan+UBSan verification suite for Tb376fcBackdropOpt.h:
//   1. TbMetalOwnMemo 2-way set-associative Fibonacci hash, LRU & conflict reduction
//   2. tbMetalShouldDeferSubmittedWait exhaustive 512-state FIFO safety matrix
//   3. tbMetalCanFastSkipCleanedSurface coherence, threshold & invalidation matrix
//   4. tbMetalShouldContinueEncodeBurst bound & drainSignal zero-latency wake
//   5. tbMetalParseBackdropOptBootArgs strict whitespace/fail-closed parser
//   6. Process gating, mock QuartzCore debug-option dispatcher & ObjC encoding check

#include "Tb376fcBackdropOpt.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace {

static int gChecks = 0;

#define CHECK(cond)                                                                           \
    do {                                                                                      \
        ++gChecks;                                                                            \
        if (!(cond)) {                                                                        \
            std::fprintf(stderr, "FAIL at %s:%d: %s\n", __FILE__, __LINE__, #cond);           \
            std::exit(1);                                                                     \
        }                                                                                     \
    } while (0)

// ============================================================================
// Suite 1: TbMetalOwnMemo 2-way Fibonacci ownership memo
// ============================================================================
static void testOwnMemo() {
    TbMetalOwnMemo memo;

    // nullptr never occupies a slot and always counts as a hit.
    CHECK(memo.hitOrInsert(nullptr));
    CHECK(memo.hitOrInsert(nullptr));

    // Basic miss -> hit transition.
    const void *p0 = reinterpret_cast<const void *>(static_cast<uintptr_t>(0x100001000ULL));
    CHECK(!memo.hitOrInsert(p0));
    CHECK(memo.hitOrInsert(p0));

    // Find three distinct 16-byte-aligned pointers mapping to the exact same set.
    const size_t targetSet = TbMetalOwnMemo::setIndex(p0);
    std::vector<const void *> sameSet;
    sameSet.push_back(p0);
    for (uintptr_t addr = 0x100001010ULL; sameSet.size() < 3u && addr < 0x100100000ULL; addr += 16u) {
        const void *cand = reinterpret_cast<const void *>(addr);
        if (TbMetalOwnMemo::setIndex(cand) == targetSet) {
            sameSet.push_back(cand);
        }
    }
    CHECK(sameSet.size() == 3u);
    const void *a = sameSet[0];
    const void *b = sameSet[1];
    const void *c = sameSet[2];

    // 2-way associativity holds both a and b simultaneously without thrashing.
    memo.clear();
    CHECK(!memo.hitOrInsert(a));
    CHECK(!memo.hitOrInsert(b));
    CHECK(memo.hitOrInsert(a));
    CHECK(memo.hitOrInsert(b));

    // Touch a -> makes a MRU and b LRU; inserting c must evict b (not a).
    CHECK(memo.hitOrInsert(a));
    CHECK(!memo.hitOrInsert(c));
    CHECK(memo.hitOrInsert(a));
    CHECK(memo.hitOrInsert(c));
    CHECK(!memo.hitOrInsert(b)); // b was evicted and now re-inserted (evicting a since c was MRU).
    CHECK(memo.hitOrInsert(b));
    CHECK(memo.hitOrInsert(c));

    // clear() wipes all ways cleanly.
    memo.clear();
    CHECK(!memo.hitOrInsert(a));
    CHECK(!memo.hitOrInsert(b));

    // Compositor workload conflict-miss comparison: 120 distinct heap-like pointers
    // (16-byte aligned with realistic stride patterns) accessed 10 times each.
    std::vector<const void *> workingSet;
    workingSet.reserve(120u);
    for (size_t i = 0; i < 120u; ++i) {
        // Realistic ObjC malloc zone addresses across multiple 4 KiB pages.
        const uintptr_t addr = 0x130000000ULL + (i * 0x1000ULL) + ((i * 0x30ULL) & 0xFF0ULL);
        workingSet.push_back(reinterpret_cast<const void *>(addr));
    }

    // Legacy 1-way direct-mapped memo: idx = ((k >> 4) ^ (k >> 12)) & 255
    const void *legacySlots[256] = {};
    size_t legacyRepeatMisses = 0u;
    size_t twoWayRepeatMisses = 0u;
    memo.clear();

    for (size_t pass = 0; pass < 10u; ++pass) {
        for (const void *ptr : workingSet) {
            const uintptr_t k = reinterpret_cast<uintptr_t>(ptr);
            const size_t legacyIdx = ((k >> 4) ^ (k >> 12)) & 255u;
            const bool legacyHit = (legacySlots[legacyIdx] == ptr);
            if (!legacyHit) {
                legacySlots[legacyIdx] = ptr;
                if (pass > 0u) ++legacyRepeatMisses;
            }
            const bool twoWayHit = memo.hitOrInsert(ptr);
            if (!twoWayHit && pass > 0u) {
                ++twoWayRepeatMisses;
            }
        }
    }
    const size_t totalRepeatLookups = 9u * workingSet.size();
    CHECK(twoWayRepeatMisses < legacyRepeatMisses);
    CHECK(twoWayRepeatMisses * 20u < totalRepeatLookups); // < 5% repeat miss rate
}

// ============================================================================
// Suite 2: tbMetalShouldDeferSubmittedWait exhaustive 512-state matrix
// ============================================================================
static void testDeferSubmittedWait() {
    // Default struct fails closed.
    const TbMetalSubmitWaitContext def{};
    CHECK(!tbMetalShouldDeferSubmittedWait(def));

    size_t trueCount = 0u;
    for (uint32_t mask = 0u; mask < (1u << 9); ++mask) {
        TbMetalSubmitWaitContext ctx{};
        ctx.isRenderServer = (mask & (1u << 0)) != 0u;
        ctx.encodeThreadEnabled = (mask & (1u << 1)) != 0u;
        ctx.hasNativePresentation = (mask & (1u << 2)) != 0u;
        ctx.hasPresentDrawables = (mask & (1u << 3)) != 0u;
        ctx.hasExternalWrite = (mask & (1u << 4)) != 0u;
        ctx.hasWrittenSurfaces = (mask & (1u << 5)) != 0u;
        ctx.hasWrittenWrappedBuffers = (mask & (1u << 6)) != 0u;
        ctx.hasScheduledHandlers = (mask & (1u << 7)) != 0u;
        ctx.failedLocally = (mask & (1u << 8)) != 0u;

        const bool expected = (mask == 0x003u); // ONLY bits 0 and 1 set, all 7 blockers clear
        const bool got = tbMetalShouldDeferSubmittedWait(ctx);
        CHECK(got == expected);
        if (got) ++trueCount;
    }
    CHECK(trueCount == 1u);
}

// ============================================================================
// Suite 3: tbMetalCanFastSkipCleanedSurface matrix
// ============================================================================
static void testFastSkipCleanedSurface() {
    const TbMetalSurfaceCleanQuery def{};
    CHECK(!tbMetalCanFastSkipCleanedSurface(def));

    // RenderServer cacheable unchanged nonzero seed -> skip for both small and large surfaces.
    CHECK(tbMetalCanFastSkipCleanedSurface({false, true, 1u, 42u, 42u, 4096u}));
    CHECK(tbMetalCanFastSkipCleanedSurface({false, true, 1u, 42u, 42u, 4u * 1024u * 1024u}));
    CHECK(tbMetalCanFastSkipCleanedSurface({false, true, 1u, 0xFFFFFFFFu, 0xFFFFFFFFu, 32u * 1024u * 1024u}));

    // Client process respects the > 4 MiB threshold.
    CHECK(!tbMetalCanFastSkipCleanedSurface({false, false, 1u, 42u, 42u, 4096u}));
    CHECK(!tbMetalCanFastSkipCleanedSurface({false, false, 1u, 42u, 42u, kTbSurfaceCleanFastSkipClientMinBytes}));
    CHECK(tbMetalCanFastSkipCleanedSurface({false, false, 1u, 42u, 42u, kTbSurfaceCleanFastSkipClientMinBytes + 4096u}));

    // Must never fast-skip when afterGpu == true.
    CHECK(!tbMetalCanFastSkipCleanedSurface({true, true, 1u, 42u, 42u, 32u * 1024u * 1024u}));
    CHECK(!tbMetalCanFastSkipCleanedSurface({true, false, 1u, 42u, 42u, 32u * 1024u * 1024u}));

    // Must never fast-skip for unknown (0) or WriteCombine (2, handled separately) or bogus (3) cacheKind.
    CHECK(!tbMetalCanFastSkipCleanedSurface({false, true, 0u, 42u, 42u, 32u * 1024u * 1024u}));
    CHECK(!tbMetalCanFastSkipCleanedSurface({false, true, 2u, 42u, 42u, 32u * 1024u * 1024u}));
    CHECK(!tbMetalCanFastSkipCleanedSurface({false, true, 3u, 42u, 42u, 32u * 1024u * 1024u}));

    // Must never fast-skip on zero size, zero seed, invalidated seed (0), or bumped seed.
    CHECK(!tbMetalCanFastSkipCleanedSurface({false, true, 1u, 42u, 42u, 0u}));
    CHECK(!tbMetalCanFastSkipCleanedSurface({false, true, 1u, 0u, 0u, 65536u}));
    CHECK(!tbMetalCanFastSkipCleanedSurface({false, true, 1u, 42u, 0u, 65536u}));
    CHECK(!tbMetalCanFastSkipCleanedSurface({false, true, 1u, 43u, 42u, 65536u}));
    CHECK(!tbMetalCanFastSkipCleanedSurface({false, true, 1u, 0u, 0xFFFFFFFFu, 65536u}));
    CHECK(!tbMetalCanFastSkipCleanedSurface({false, true, 1u, 1u, 0xFFFFFFFFu, 65536u}));
}

// ============================================================================
// Suite 4: tbMetalShouldContinueEncodeBurst bound & drainSignal wake
// ============================================================================
static void testEncodeBurstBound() {
    // Drain signal ALWAYS terminates burst immediately for zero added wake latency.
    for (uint32_t n = 0u; n <= 20u; ++n) {
        CHECK(!tbMetalShouldContinueEncodeBurst(n, true, true));
        CHECK(!tbMetalShouldContinueEncodeBurst(n, true, false));
    }
    // Empty queue ALWAYS terminates burst.
    for (uint32_t n = 0u; n <= 20u; ++n) {
        CHECK(!tbMetalShouldContinueEncodeBurst(n, false, false));
    }
    // Ready queue without drainSignal continues strictly up to kTbEncodeBurstMaxBatches.
    for (uint32_t n = 0u; n < kTbEncodeBurstMaxBatches; ++n) {
        CHECK(tbMetalShouldContinueEncodeBurst(n, false, true));
    }
    CHECK(!tbMetalShouldContinueEncodeBurst(kTbEncodeBurstMaxBatches, false, true));
    CHECK(!tbMetalShouldContinueEncodeBurst(kTbEncodeBurstMaxBatches + 1u, false, true));
    CHECK(!tbMetalShouldContinueEncodeBurst(UINT32_MAX, false, true));
}

// ============================================================================
// Suite 5: tbMetalParseBackdropOptBootArgs strict fail-closed parser
// ============================================================================
static void testBackdropOptBootArgs() {
    // Absent / empty -> default 0.
    CHECK(tbMetalParseBackdropOptBootArgs(nullptr) == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("   \t\r\n  ") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("debug=0x144 serial=3 keepsyms=1") == 0u);

    // Valid decimal 0..7 and hex 0x0..0x7.
    for (uint32_t v = 0u; v <= kTbBackdropOptValidMask; ++v) {
        char dec[64];
        char hexLower[64];
        char hexUpper[64];
        std::snprintf(dec, sizeof(dec), "debug=0x144 tb376fc-backdrop-opt=%u serial=3", v);
        std::snprintf(hexLower, sizeof(hexLower), "\ttb376fc-backdrop-opt=0x%x\n", v);
        std::snprintf(hexUpper, sizeof(hexUpper), "tb376fc-backdrop-opt=0X%X", v);
        CHECK(tbMetalParseBackdropOptBootArgs(dec) == v);
        CHECK(tbMetalParseBackdropOptBootArgs(hexLower) == v);
        CHECK(tbMetalParseBackdropOptBootArgs(hexUpper) == v);
    }

    // Last valid occurrence wins when repeated.
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=1 tb376fc-backdrop-opt=5") == 5u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=7 tb376fc-backdrop-opt=0") == 0u);

    // Substring / prefix mismatches are ignored (do NOT match).
    CHECK(tbMetalParseBackdropOptBootArgs("xtb376fc-backdrop-opt=7") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("foo_tb376fc-backdrop-opt=3") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt-extra=3") == 0u);

    // Malformed or out-of-range tokens fail closed to 0 (even after an earlier valid token).
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=0x") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=8") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=0x8") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=255") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=0x100000000") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=-1") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=+1") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=1abc") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=3,4") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=3 tb376fc-backdrop-opt=bad") == 0u);
    CHECK(tbMetalParseBackdropOptBootArgs("tb376fc-backdrop-opt=3 tb376fc-backdrop-opt=9") == 0u);
}

// ============================================================================
// Suite 6: Process gating, mock QuartzCore dispatcher & ObjC encoding check
// ============================================================================
struct MockQcState {
    bool dispScalingSet = false;
    unsigned int dispScalingIdx = 9999u;
    bool tripleBufSet = false;
    unsigned int tripleBufIdx = 9999u;
    bool backdropScaleSet = false;
    unsigned int backdropScaleIdx = 9999u;
    float backdropScaleVal = 0.0f;
    unsigned int optSetCalls = 0u;
    unsigned int valSetCalls = 0u;
    bool omitTripleBuf = false;
    bool omitBackdropScale = false;
};

static MockQcState *gMockQc = nullptr;

static const char *mockGetOptName(unsigned int i) {
    if (i == 17u) return "CA_DISABLE_DISPLAY_SCALING";
    if (i == 200u) return (gMockQc && gMockQc->omitTripleBuf) ? "CA_OTHER_OPT" : "CA_FORCE_TRIPLE_BUFFERED_LATENCY";
    if (i < 260u) return "CA_UNUSED_OPT";
    return nullptr;
}

static void mockSetOpt(unsigned int i, bool val) {
    if (!gMockQc) return;
    ++gMockQc->optSetCalls;
    if (i == 17u) {
        gMockQc->dispScalingSet = val;
        gMockQc->dispScalingIdx = i;
    } else if (i == 200u) {
        gMockQc->tripleBufSet = val;
        gMockQc->tripleBufIdx = i;
    }
}

static const char *mockGetValName(unsigned int i) {
    if (i == 3u) return (gMockQc && gMockQc->omitBackdropScale) ? "CA_OTHER_VAL" : "CA_BACKDROP_SCALE";
    if (i < 96u) return "CA_UNUSED_VAL";
    return nullptr;
}

static void mockSetValFloat(unsigned int i, float val) {
    if (!gMockQc) return;
    ++gMockQc->valSetCalls;
    if (i == 3u) {
        gMockQc->backdropScaleSet = true;
        gMockQc->backdropScaleIdx = i;
        gMockQc->backdropScaleVal = val;
    }
}

static void testProcessGatingAndDispatcher() {
    // Non-system apps never activate any compositor/CC backdrop optimization.
    for (const char *prog : {static_cast<const char *>(nullptr), "", "Safari", "Preferences", "backboardd2", "SpringBoardHelper"}) {
        const TbMetalBackdropOptAction act = tbMetalResolveBackdropOptActions(prog, 0xFFFFFFFFu);
        CHECK(!act.disableDisplayScaling);
        CHECK(!act.setQuarterBackdropScale);
        CHECK(!act.setTripleBufferedLatency);
        CHECK(!act.useCcStandardOverlay);
    }

    // backboardd with mask 0: preserves stock CA_DISABLE_DISPLAY_SCALING only.
    {
        const TbMetalBackdropOptAction act = tbMetalResolveBackdropOptActions("backboardd", kTbBackdropOptNone);
        CHECK(act.disableDisplayScaling);
        CHECK(!act.setQuarterBackdropScale);
        CHECK(!act.setTripleBufferedLatency);
        CHECK(!act.useCcStandardOverlay);
    }

    // backboardd with full mask 0x7: activates quarter-scale + triple-buffer, NEVER SpringBoard CC hook.
    {
        const TbMetalBackdropOptAction act = tbMetalResolveBackdropOptActions("backboardd", kTbBackdropOptValidMask);
        CHECK(act.disableDisplayScaling);
        CHECK(act.setQuarterBackdropScale);
        CHECK(act.setTripleBufferedLatency);
        CHECK(!act.useCcStandardOverlay);

        // Null callbacks fail closed cleanly.
        const TbMetalQuartzCoreDebugCallbacks emptyCb{};
        CHECK(tbMetalApplyQuartzCoreDebugOptions(act, emptyCb) == 0u);

        // Full mock QuartzCore table applies all three at exact indices.
        MockQcState st{};
        gMockQc = &st;
        TbMetalQuartzCoreDebugCallbacks cb{mockGetOptName, mockSetOpt, mockGetValName, mockSetValFloat};
        const uint32_t applied = tbMetalApplyQuartzCoreDebugOptions(act, cb);
        CHECK(applied == (kTbQcAppliedDisplayScaling | kTbQcAppliedQuarterScale | kTbQcAppliedTripleBuffer));
        CHECK(st.dispScalingSet && st.dispScalingIdx == 17u);
        CHECK(st.tripleBufSet && st.tripleBufIdx == 200u);
        CHECK(st.backdropScaleSet && st.backdropScaleIdx == 3u);
        CHECK(std::fabs(st.backdropScaleVal - kTbBackdropScaleQuarterDivisor) < 1e-6f);
        CHECK(st.optSetCalls == 2u);
        CHECK(st.valSetCalls == 1u);

        // Missing optional entries fail closed gracefully without touching unrelated indices.
        MockQcState partial{};
        partial.omitTripleBuf = true;
        partial.omitBackdropScale = true;
        gMockQc = &partial;
        const uint32_t appliedPartial = tbMetalApplyQuartzCoreDebugOptions(act, cb);
        CHECK(appliedPartial == kTbQcAppliedDisplayScaling);
        CHECK(partial.dispScalingSet && !partial.tripleBufSet && !partial.backdropScaleSet);
        CHECK(partial.optSetCalls == 1u);
        CHECK(partial.valSetCalls == 0u);
        gMockQc = nullptr;
    }

    // SpringBoard with mask 0: no-op.
    {
        const TbMetalBackdropOptAction act = tbMetalResolveBackdropOptActions("SpringBoard", kTbBackdropOptNone);
        CHECK(!act.disableDisplayScaling);
        CHECK(!act.setQuarterBackdropScale);
        CHECK(!act.setTripleBufferedLatency);
        CHECK(!act.useCcStandardOverlay);
    }

    // SpringBoard with mask 0x7: ONLY useCcStandardOverlay (never mutates QuartzCore options).
    {
        const TbMetalBackdropOptAction act = tbMetalResolveBackdropOptActions("SpringBoard", kTbBackdropOptValidMask);
        CHECK(!act.disableDisplayScaling);
        CHECK(!act.setQuarterBackdropScale);
        CHECK(!act.setTripleBufferedLatency);
        CHECK(act.useCcStandardOverlay);

        MockQcState st{};
        gMockQc = &st;
        TbMetalQuartzCoreDebugCallbacks cb{mockGetOptName, mockSetOpt, mockGetValName, mockSetValFloat};
        CHECK(tbMetalApplyQuartzCoreDebugOptions(act, cb) == 0u);
        CHECK(st.optSetCalls == 0u && st.valSetCalls == 0u);
        gMockQc = nullptr;
    }

    // ObjC BOOL method type encoding validation.
    CHECK(tbMetalIsZeroArgBoolMethodEncoding("B16@0:8"));
    CHECK(tbMetalIsZeroArgBoolMethodEncoding("c16@0:8"));
    CHECK(!tbMetalIsZeroArgBoolMethodEncoding(nullptr));
    CHECK(!tbMetalIsZeroArgBoolMethodEncoding(""));
    CHECK(!tbMetalIsZeroArgBoolMethodEncoding("v16@0:8"));
    CHECK(!tbMetalIsZeroArgBoolMethodEncoding("@16@0:8"));
    CHECK(!tbMetalIsZeroArgBoolMethodEncoding("q16@0:8"));
    CHECK(!tbMetalIsZeroArgBoolMethodEncoding("d16@0:8"));

    // ObjC method type-encoding validators for CAPresentationModifierGroup & CATransaction hooks.
    CHECK(tbMetalIsVoidZeroArgMethodEncoding("v16@0:8"));
    CHECK(tbMetalIsVoidZeroArgMethodEncoding("v@:"));
    CHECK(!tbMetalIsVoidZeroArgMethodEncoding(nullptr));
    CHECK(!tbMetalIsVoidZeroArgMethodEncoding(""));
    CHECK(!tbMetalIsVoidZeroArgMethodEncoding("v24@0:8Q16"));
    CHECK(!tbMetalIsVoidZeroArgMethodEncoding("v24@0:8@16"));
    CHECK(!tbMetalIsVoidZeroArgMethodEncoding("B16@0:8"));

    CHECK(tbMetalIsVoidUintArgMethodEncoding("v24@0:8Q16"));
    CHECK(tbMetalIsVoidUintArgMethodEncoding("v24@0:8I16"));
    CHECK(tbMetalIsVoidUintArgMethodEncoding("v@:Q"));
    CHECK(!tbMetalIsVoidUintArgMethodEncoding(nullptr));
    CHECK(!tbMetalIsVoidUintArgMethodEncoding("v16@0:8"));
    CHECK(!tbMetalIsVoidUintArgMethodEncoding("v24@0:8@16"));
    CHECK(!tbMetalIsVoidUintArgMethodEncoding("v32@0:8Q16Q24"));
    CHECK(!tbMetalIsVoidUintArgMethodEncoding("Q24@0:8Q16"));

    CHECK(tbMetalIsZeroArgInt32MethodEncoding("i16@0:8"));
    CHECK(tbMetalIsZeroArgInt32MethodEncoding("I16@0:8"));
    CHECK(tbMetalIsZeroArgInt32MethodEncoding("q16@0:8"));
    CHECK(tbMetalIsZeroArgInt32MethodEncoding("Q16@0:8"));
    CHECK(tbMetalIsZeroArgInt32MethodEncoding("i@:"));
    CHECK(!tbMetalIsZeroArgInt32MethodEncoding(nullptr));
    CHECK(!tbMetalIsZeroArgInt32MethodEncoding("@16@0:8"));
    CHECK(!tbMetalIsZeroArgInt32MethodEncoding("v16@0:8"));
    CHECK(!tbMetalIsZeroArgInt32MethodEncoding("i24@0:8i16"));

    CHECK(tbMetalIsZeroArgUintMethodEncoding("Q16@0:8"));
    CHECK(tbMetalIsZeroArgUintMethodEncoding("I16@0:8"));
    CHECK(tbMetalIsZeroArgUintMethodEncoding("q16@0:8"));
    CHECK(!tbMetalIsZeroArgUintMethodEncoding(nullptr));
    CHECK(!tbMetalIsZeroArgUintMethodEncoding("v16@0:8"));
    CHECK(!tbMetalIsZeroArgUintMethodEncoding("@16@0:8"));
    CHECK(!tbMetalIsZeroArgUintMethodEncoding("Q24@0:8Q16"));

    CHECK(tbMetalIsAddCommitHandlerMethodEncoding("v32@0:8@?16i24"));
    CHECK(tbMetalIsAddCommitHandlerMethodEncoding("v32@0:8@?<v@?>16i24"));
    CHECK(tbMetalIsAddCommitHandlerMethodEncoding("v32@0:8@?16q24"));
    CHECK(tbMetalIsAddCommitHandlerMethodEncoding("B32@0:8@?16i24"));
    CHECK(tbMetalIsAddCommitHandlerMethodEncoding("B32@0:8@?<v@?>16i24"));
    CHECK(tbMetalIsAddCommitHandlerMethodEncoding("B32@0:8@?<v@?@>16q24"));
    CHECK(tbMetalIsAddCommitHandlerMethodEncoding("B32@0:8@?16q24"));
    CHECK(tbMetalIsAddCommitHandlerMethodEncoding("c32@0:8@16i24"));
    CHECK(tbMetalIsAddCommitHandlerMethodEncoding("B@:@?i"));
    CHECK(!tbMetalIsAddCommitHandlerMethodEncoding(nullptr));
    CHECK(!tbMetalIsAddCommitHandlerMethodEncoding(""));
    CHECK(!tbMetalIsAddCommitHandlerMethodEncoding("B32@0:8@?<v@?16i24"));
    CHECK(!tbMetalIsAddCommitHandlerMethodEncoding("@32@0:8@?16i24"));
    CHECK(!tbMetalIsAddCommitHandlerMethodEncoding("B24@0:8@?16"));
    CHECK(!tbMetalIsAddCommitHandlerMethodEncoding("B32@0:8@?16@24"));
    CHECK(!tbMetalIsAddCommitHandlerMethodEncoding("B40@0:8@?16i24i32"));

    // Additional ObjC method type-encoding validators for SpringBoard animation sync.
    CHECK(tbMetalIsVoidBoolArgMethodEncoding("v20@0:8B16"));
    CHECK(tbMetalIsVoidBoolArgMethodEncoding("v20@0:8c16"));
    CHECK(tbMetalIsVoidBoolArgMethodEncoding("v@:B"));
    CHECK(!tbMetalIsVoidBoolArgMethodEncoding(nullptr));
    CHECK(!tbMetalIsVoidBoolArgMethodEncoding("v16@0:8"));
    CHECK(!tbMetalIsVoidBoolArgMethodEncoding("v24@0:8i16"));
    CHECK(!tbMetalIsVoidBoolArgMethodEncoding("B20@0:8B16"));

    CHECK(tbMetalIsVoidDoubleArgMethodEncoding("v24@0:8d16"));
    CHECK(tbMetalIsVoidDoubleArgMethodEncoding("v@:d"));
    CHECK(!tbMetalIsVoidDoubleArgMethodEncoding(nullptr));
    CHECK(!tbMetalIsVoidDoubleArgMethodEncoding("v16@0:8"));
    CHECK(!tbMetalIsVoidDoubleArgMethodEncoding("v24@0:8f16"));
    CHECK(!tbMetalIsVoidDoubleArgMethodEncoding("v24@0:8Q16"));
    CHECK(!tbMetalIsVoidDoubleArgMethodEncoding("d24@0:8d16"));

    CHECK(tbMetalIsVoidOneObjArgMethodEncoding("v24@0:8@16"));
    CHECK(tbMetalIsVoidOneObjArgMethodEncoding("v@:@"));
    CHECK(!tbMetalIsVoidOneObjArgMethodEncoding(nullptr));
    CHECK(!tbMetalIsVoidOneObjArgMethodEncoding("v16@0:8"));
    CHECK(!tbMetalIsVoidOneObjArgMethodEncoding("v24@0:8@?16"));
    CHECK(!tbMetalIsVoidOneObjArgMethodEncoding("v32@0:8@16@24"));
    CHECK(!tbMetalIsVoidOneObjArgMethodEncoding("@24@0:8@16"));

    CHECK(tbMetalIsObjOneObjArgMethodEncoding("@24@0:8@16"));
    CHECK(tbMetalIsObjOneObjArgMethodEncoding("@@:@"));
    CHECK(!tbMetalIsObjOneObjArgMethodEncoding(nullptr));
    CHECK(!tbMetalIsObjOneObjArgMethodEncoding("v24@0:8@16"));
    CHECK(!tbMetalIsObjOneObjArgMethodEncoding("@?24@0:8@16"));
    CHECK(!tbMetalIsObjOneObjArgMethodEncoding("@24@0:8@?16"));
    CHECK(!tbMetalIsObjOneObjArgMethodEncoding("@32@0:8@16@24"));

    CHECK(tbMetalIsObjZeroArgMethodEncoding("@16@0:8"));
    CHECK(tbMetalIsObjZeroArgMethodEncoding("@@:"));
    CHECK(!tbMetalIsObjZeroArgMethodEncoding(nullptr));
    CHECK(!tbMetalIsObjZeroArgMethodEncoding("@?16@0:8"));
    CHECK(!tbMetalIsObjZeroArgMethodEncoding("v16@0:8"));
    CHECK(!tbMetalIsObjZeroArgMethodEncoding("@24@0:8@16"));

    CHECK(tbMetalIsPtrZeroArgMethodEncoding("^v16@0:8"));
    CHECK(!tbMetalIsPtrZeroArgMethodEncoding("^@0:8")); // missing pointed-to type before '@'
    CHECK(tbMetalIsPtrZeroArgMethodEncoding("^v@:"));
    CHECK(tbMetalIsPtrZeroArgMethodEncoding("^{Shmem=^^?{Atomic={?=i}}Q^v}16@0:8"));
    CHECK(tbMetalIsPtrZeroArgMethodEncoding("r^{Shmem=}16@0:8"));
    CHECK(tbMetalIsPtrZeroArgMethodEncoding("^^v16@0:8"));
    CHECK(!tbMetalIsPtrZeroArgMethodEncoding(nullptr));
    CHECK(!tbMetalIsPtrZeroArgMethodEncoding(""));
    CHECK(!tbMetalIsPtrZeroArgMethodEncoding("@16@0:8"));
    CHECK(!tbMetalIsPtrZeroArgMethodEncoding("v16@0:8"));
    CHECK(!tbMetalIsPtrZeroArgMethodEncoding("^{Shmem=16@0:8"));
    CHECK(!tbMetalIsPtrZeroArgMethodEncoding("^v24@0:8Q16"));
}

// ============================================================================
// Suite 8: CAPresentationModifierGroup Phase-1 commit flush policy & tracker
// ============================================================================
static void testPmGroupPhase1FlushTracker() {
    // Phase-1 commit handler arming matrix against QuartzCore 24A446 phase-rank table.
    CHECK(tbMetalCanArmPhase1ForCurrentPhase(-1));
    CHECK(tbMetalCanArmPhase1ForCurrentPhase(0));
    CHECK(tbMetalCanArmPhase1ForCurrentPhase(2));
    CHECK(tbMetalCanArmPhase1ForCurrentPhase(3));
    CHECK(tbMetalCanArmPhase1ForCurrentPhase(4));
    CHECK(!tbMetalCanArmPhase1ForCurrentPhase(1));
    CHECK(!tbMetalCanArmPhase1ForCurrentPhase(5));
    CHECK(!tbMetalCanArmPhase1ForCurrentPhase(-2));
    CHECK(!tbMetalCanArmPhase1ForCurrentPhase(6));

    for (int32_t ph = -3; ph <= 8; ++ph) {
        CHECK(!tbMetalCanArmPhase1CommitHandler(0u, ph));
        CHECK(!tbMetalCanArmPhase2CommitHandler(0u, ph));
    }
    for (uint32_t st : {1u, 2u, 3u, 0x1Fu}) {
        CHECK(tbMetalCanArmPhase1CommitHandler(st, -1));
        CHECK(tbMetalCanArmPhase1CommitHandler(st, 0));
        CHECK(tbMetalCanArmPhase1CommitHandler(st, 2));
        CHECK(tbMetalCanArmPhase1CommitHandler(st, 3));
        CHECK(tbMetalCanArmPhase1CommitHandler(st, 4));
        // Already in Phase 1, post-cleanup Phase 5, or invalid phases must NOT arm Phase 1.
        CHECK(!tbMetalCanArmPhase1CommitHandler(st, 1));
        CHECK(!tbMetalCanArmPhase1CommitHandler(st, 5));
        CHECK(!tbMetalCanArmPhase1CommitHandler(st, -2));
        CHECK(!tbMetalCanArmPhase1CommitHandler(st, 6));

        // Phase 2 (post-commit) is valid in phases -1, 4, 0, 3, and 1, rejected in 2 and 5.
        CHECK(tbMetalCanArmPhase2CommitHandler(st, -1));
        CHECK(tbMetalCanArmPhase2CommitHandler(st, 4));
        CHECK(tbMetalCanArmPhase2CommitHandler(st, 0));
        CHECK(tbMetalCanArmPhase2CommitHandler(st, 3));
        CHECK(tbMetalCanArmPhase2CommitHandler(st, 1));
        CHECK(!tbMetalCanArmPhase2CommitHandler(st, 2));
        CHECK(!tbMetalCanArmPhase2CommitHandler(st, 5));
        CHECK(!tbMetalCanArmPhase2CommitHandler(st, -2));
        CHECK(!tbMetalCanArmPhase2CommitHandler(st, 6));
    }

    // Main-thread transaction window watchdog ceiling & modifier flush classification matrix.
    CHECK(!tbMetalIsMainTxWindowActiveAt(false, 1000ULL, 2000ULL));
    CHECK(tbMetalIsMainTxWindowActiveAt(true, 0ULL, 500000000ULL));
    CHECK(tbMetalIsMainTxWindowActiveAt(true, 1000ULL, 1000ULL + kTbSbMainTxWatchdogCeilingNs));
    CHECK(!tbMetalIsMainTxWindowActiveAt(true, 1000ULL, 1000ULL + kTbSbMainTxWatchdogCeilingNs + 1ULL));

    // Recursive fallback from flushWithTransactionAndTargetTime: (_localContextId == 0)
    // always passes through once without recursing.
    for (bool isMain : {false, true}) {
        for (bool winActive : {false, true}) {
            for (uint32_t txSt : {0u, 1u}) {
                CHECK(tbMetalClassifyPmGroupTargetTimeFlush(true, isMain, winActive, txSt) ==
                      TbMetalPmFlushRoute::PassthroughClear);
            }
        }
    }
    // Off-main-thread flushes defer during an active main-thread transaction window,
    // and pass through normally when main thread is idle.
    CHECK(tbMetalClassifyPmGroupTargetTimeFlush(false, false, true, 0u) ==
          TbMetalPmFlushRoute::DeferToMainPhase1);
    CHECK(tbMetalClassifyPmGroupTargetTimeFlush(false, false, true, 1u) ==
          TbMetalPmFlushRoute::DeferToMainPhase1);
    CHECK(tbMetalClassifyPmGroupTargetTimeFlush(false, false, false, 0u) ==
          TbMetalPmFlushRoute::PassthroughClear);
    CHECK(tbMetalClassifyPmGroupTargetTimeFlush(false, false, false, 1u) ==
          TbMetalPmFlushRoute::PassthroughClear);
    // Main-thread flushes upgrade to transactional 0x1b when inside an active CATransaction.
    CHECK(tbMetalClassifyPmGroupTargetTimeFlush(false, true, true, 1u) ==
          TbMetalPmFlushRoute::UpgradeToTransaction);
    CHECK(tbMetalClassifyPmGroupTargetTimeFlush(false, true, false, 1u) ==
          TbMetalPmFlushRoute::UpgradeToTransaction);
    CHECK(tbMetalClassifyPmGroupTargetTimeFlush(false, true, false, 0u) ==
          TbMetalPmFlushRoute::PassthroughClear);

    // Dirty group tracker: deduplication, resetBitMask self-flush clear, FIFO drain, re-dirty.
    TbMetalDirtyGroupTracker tr{};
    CHECK(tr.size() == 0u);
    CHECK(!tr.recordDirty(nullptr));
    CHECK(!tr.clearDirty(nullptr));

    const uint8_t dummyObjs[140] = {};
    const void *g0 = &dummyObjs[0];
    const void *g1 = &dummyObjs[1];
    const void *g2 = &dummyObjs[2];
    const void *g3 = &dummyObjs[3];

    // Multiple markWritten: calls on the same group only retain/insert once.
    CHECK(tr.recordDirty(g0));
    CHECK(!tr.recordDirty(g0));
    CHECK(tr.recordDirty(g1));
    CHECK(tr.recordDirty(g2));
    CHECK(!tr.recordDirty(g1));
    CHECK(tr.size() == 3u);

    // When AnimationKit flushes g1 itself (w22 == 1 -> resetBitMask), g1 is cleared
    // while preserving exact FIFO order of remaining unflushed groups (g0, g2).
    CHECK(tr.clearDirty(g1));
    CHECK(!tr.clearDirty(g1));
    CHECK(!tr.clearDirty(g3));
    CHECK(tr.size() == 2u);

    // Re-dirtying g1 appends it after g2.
    CHECK(tr.recordDirty(g1));
    CHECK(tr.size() == 3u);

    const void *out[2] = {};
    CHECK(tr.drain(nullptr, 2u) == 0u);
    CHECK(tr.drain(out, 0u) == 0u);
    CHECK(tr.drain(out, 2u) == 2u);
    CHECK(out[0] == g0 && out[1] == g2);
    CHECK(tr.size() == 1u);

    // Simulated recursive resetBitMask during [g0 flushWithTransaction] after g0 was drained:
    // clearDirty(g0) must return false so caller never double-releases!
    CHECK(!tr.clearDirty(g0));

    CHECK(tr.drain(out, 2u) == 1u);
    CHECK(out[0] == g1);
    CHECK(tr.size() == 0u);
    CHECK(tr.drain(out, 2u) == 0u);

    // Capacity bound: fills cleanly up to kMaxTrackedGroups (128) and fails closed beyond it.
    for (size_t i = 0u; i < TbMetalDirtyGroupTracker::kMaxTrackedGroups; ++i) {
        CHECK(tr.recordDirty(&dummyObjs[i]));
    }
    CHECK(tr.size() == TbMetalDirtyGroupTracker::kMaxTrackedGroups);
    CHECK(!tr.recordDirty(&dummyObjs[TbMetalDirtyGroupTracker::kMaxTrackedGroups]));
    CHECK(!tr.recordDirty(&dummyObjs[0]));

    const void *allOut[TbMetalDirtyGroupTracker::kMaxTrackedGroups] = {};
    CHECK(tr.drain(allOut, TbMetalDirtyGroupTracker::kMaxTrackedGroups) ==
          TbMetalDirtyGroupTracker::kMaxTrackedGroups);
    for (size_t i = 0u; i < TbMetalDirtyGroupTracker::kMaxTrackedGroups; ++i) {
        CHECK(allOut[i] == &dummyObjs[i]);
    }
    CHECK(tr.size() == 0u);

    // CA::Render::Shmem header validator (`+0x10` byteSize >= 0x28, `+0x18` 4-byte-aligned ctl*).
    CHECK(tbMetalExtractPmGroupShmemCtl(nullptr) == nullptr);
    alignas(8) uint32_t ctlWordsA[10] = {0x40000000u, 0u, 0u, 4u};
    alignas(8) uint32_t ctlWordsB[10] = {0x40000001u, 1u, 0u, 2u};
    alignas(8) uint8_t fakeShmem[0x28] = {};
    size_t shmemByteSize = 0x28u;
    uint32_t *ctlPtr = ctlWordsA;
    std::memcpy(fakeShmem + kTbQcPmShmemByteSizeOffset, &shmemByteSize, sizeof(shmemByteSize));
    std::memcpy(fakeShmem + kTbQcPmShmemCtlPtrOffset, &ctlPtr, sizeof(ctlPtr));
    CHECK(tbMetalExtractPmGroupShmemCtl(fakeShmem) == ctlWordsA);

    size_t shortSize = 0x27u;
    std::memcpy(fakeShmem + kTbQcPmShmemByteSizeOffset, &shortSize, sizeof(shortSize));
    CHECK(tbMetalExtractPmGroupShmemCtl(fakeShmem) == nullptr);
    std::memcpy(fakeShmem + kTbQcPmShmemByteSizeOffset, &shmemByteSize, sizeof(shmemByteSize));

    uint32_t *misalignedCtl = reinterpret_cast<uint32_t *>(reinterpret_cast<uintptr_t>(ctlWordsA) + 2u);
    std::memcpy(fakeShmem + kTbQcPmShmemCtlPtrOffset, &misalignedCtl, sizeof(misalignedCtl));
    CHECK(tbMetalExtractPmGroupShmemCtl(fakeShmem) == nullptr);

    // PendingServerFlipTracker: prevents post-Phase-2 / pre-CARenderServer background pre-flip
    // (`0x1845804a0` XOR-1 double-toggle) and intra-window duplicate `0x1b` commands.
    TbMetalPendingServerFlipTracker pf{};
    const void *retired[TbMetalPendingServerFlipTracker::kMaxPendingGroups] = {};
    CHECK(pf.size() == 0u);
    CHECK(!pf.armPending(nullptr, &ctlWordsA[0], &ctlWordsA[1], 0u, 0u, 1000ULL));
    CHECK(!pf.armPending(g0, nullptr, &ctlWordsA[1], 0u, 0u, 1000ULL));
    CHECK(!pf.armPending(g0, &ctlWordsA[0], nullptr, 0u, 0u, 1000ULL));

    // Step 1: Main-thread Phase-1 `flushWithTransactionAndTargetTime:` with `_localContextId != 0`
    // enqueues `0x1b` without flipping `ctl[1]` (stays 0) or `ctl[0] & 1` (stays 0).
    ctlWordsA[0] = 0x40000000u; // bit 30 (!async) | read_slot 0
    ctlWordsA[1] = 0u;          // write_slot 0
    CHECK(pf.armPending(g0, &ctlWordsA[0], &ctlWordsA[1], 0u, 0u, 1000000ULL));
    CHECK(pf.size() == 1u);
    bool isCommitted = true;
    CHECK(pf.containsGroup(g0, &isCommitted) && !isCommitted);

    // Intra-transaction second flush re-arms in place with false return (zero extra CFRetain!).
    CHECK(!pf.armPending(g0, &ctlWordsA[0], &ctlWordsA[1], 0u, 0u, 1100000ULL));
    CHECK(pf.size() == 1u);
    CHECK(pf.sweepCompleted(1500000ULL, retired, pf.kMaxPendingGroups) == 0u);
    CHECK(pf.size() == 1u); // still pending -> blocks background CADisplayLink tick!

    // Step 2: Phase-2 post-commit marks `g0` committed (`t = 2.0 ms`), `CARenderServer` hasn't decoded
    // Mach message yet at `t = 3.2 ms` -> MUST still remain pending and block `.background` tick!
    pf.markAllCommitted(2000000ULL);
    CHECK(pf.containsGroup(g0, &isCommitted) && isCommitted);
    CHECK(pf.sweepCompleted(3200000ULL, retired, pf.kMaxPendingGroups) == 0u);
    CHECK(pf.size() == 1u);

    // Step 3: Simulated `CARenderServer` executes `CA::Render::Shmem::flush` (`0x1845804a0`):
    // `ctl[1] = !ctl[1]` (0 -> 1); `ctl[0] = (ctl[0] & 0x7ffffffeu) | ctl[1]` (0 -> 1).
    ctlWordsA[1] = 1u;
    ctlWordsA[0] = (ctlWordsA[0] & 0x7FFFFFFEu) | ctlWordsA[1];
    CHECK(pf.sweepCompleted(3500000ULL, retired, pf.kMaxPendingGroups) == 1u);
    CHECK(retired[0] == g0);
    CHECK(pf.size() == 0u);
    CHECK(!pf.containsGroup(g0));

    // Step 4: Detached / offscreen context safety timeout after Phase-2 commit (> 16 ms)
    // and pre-commit watchdog (> 500 ms) retire cleanly with balanced retain/release.
    ctlWordsB[0] = 0x40000001u; // read_slot = 1 -> expects 0
    ctlWordsB[1] = 1u;          // write_slot = 1 -> expects 0
    CHECK(pf.armPending(g1, &ctlWordsB[0], &ctlWordsB[1], 1u, 1u, 10000000ULL));
    pf.markAllCommitted(12000000ULL);
    // At +16.0 ms exactly: still pending.
    CHECK(pf.sweepCompleted(12000000ULL + kTbSbPendingServerFlipPostCommitTimeoutNs,
                            retired, pf.kMaxPendingGroups) == 0u);
    CHECK(pf.size() == 1u);
    // At +16.0 ms + 1 ns: retired cleanly without hanging `.background` ticks!
    CHECK(pf.sweepCompleted(12000000ULL + kTbSbPendingServerFlipPostCommitTimeoutNs + 1ULL,
                            retired, pf.kMaxPendingGroups) == 1u);
    CHECK(retired[0] == g1);
    CHECK(pf.size() == 0u);

    // Pre-commit 500 ms safety bound + full 32-slot capacity & balanced sweep.
    size_t retainedCount = 0u;
    alignas(8) uint32_t manyCtl[40][2] = {};
    for (size_t i = 0u; i < TbMetalPendingServerFlipTracker::kMaxPendingGroups; ++i) {
        manyCtl[i][0] = static_cast<uint32_t>(i & 1u);
        manyCtl[i][1] = static_cast<uint32_t>(i & 1u);
        if (pf.armPending(&dummyObjs[i], &manyCtl[i][0], &manyCtl[i][1],
                          manyCtl[i][0], manyCtl[i][1], 5000ULL)) {
            ++retainedCount;
        }
    }
    CHECK(retainedCount == TbMetalPendingServerFlipTracker::kMaxPendingGroups);
    CHECK(pf.size() == TbMetalPendingServerFlipTracker::kMaxPendingGroups);
    // 33rd group fails closed without overflowing.
    CHECK(!pf.armPending(&dummyObjs[32], &manyCtl[32][0], &manyCtl[32][1], 0u, 0u, 5000ULL));
    // Flip even indices via simulated server flip, let odd indices expire via 500 ms pre-commit watchdog.
    for (size_t i = 0u; i < TbMetalPendingServerFlipTracker::kMaxPendingGroups; i += 2u) {
        manyCtl[i][1] ^= 1u;
        manyCtl[i][0] ^= 1u;
    }
    CHECK(pf.sweepCompleted(6000ULL, retired, pf.kMaxPendingGroups) == 16u);
    retainedCount -= 16u;
    CHECK(pf.size() == 16u);
    CHECK(pf.sweepCompleted(5000ULL + kTbSbPendingServerFlipPreCommitTimeoutNs + 1ULL,
                            retired, pf.kMaxPendingGroups) == 16u);
    retainedCount -= 16u;
    CHECK(retainedCount == 0u);
    CHECK(pf.size() == 0u);
}

// ============================================================================
// Suite 7: 2-quanta client-server display sync parser, identity & shmem seqlock
// ============================================================================
static void testDispSyncPolicyAndShmemReconcile() {
    // Default when absent -> 1 (kTbDispSyncModeDefault).
    CHECK(tbMetalParseDispSyncBootArgs(nullptr) == kTbDispSyncModeDefault);
    CHECK(tbMetalParseDispSyncBootArgs("") == kTbDispSyncModeDefault);
    CHECK(tbMetalParseDispSyncBootArgs("serial=0 vsync=120 fb-bgra=1") == kTbDispSyncModeDefault);

    // Explicit 0..3 decimal and hex values.
    CHECK(tbMetalParseDispSyncBootArgs("tb376fc-disp-sync=0") == 0u);
    CHECK(tbMetalParseDispSyncBootArgs("serial=0 tb376fc-disp-sync=1 vsync=120") == 1u);
    CHECK(tbMetalParseDispSyncBootArgs("tb376fc-disp-sync=2") == 2u);
    CHECK(tbMetalParseDispSyncBootArgs("tb376fc-disp-sync=0x3") == 3u);
    // Last token wins.
    CHECK(tbMetalParseDispSyncBootArgs("tb376fc-disp-sync=0 tb376fc-disp-sync=1") == 1u);
    CHECK(tbMetalParseDispSyncBootArgs("tb376fc-disp-sync=1 tb376fc-disp-sync=0") == 0u);
    // Prefix/substring non-matches keep default 1.
    CHECK(tbMetalParseDispSyncBootArgs("xtb376fc-disp-sync=0") == kTbDispSyncModeDefault);
    CHECK(tbMetalParseDispSyncBootArgs("tb376fc-disp-sync-extra=0") == kTbDispSyncModeDefault);
    // Malformed or out-of-range values fail closed to 0.
    CHECK(tbMetalParseDispSyncBootArgs("tb376fc-disp-sync=") == 0u);
    CHECK(tbMetalParseDispSyncBootArgs("tb376fc-disp-sync=4") == 0u);
    CHECK(tbMetalParseDispSyncBootArgs("tb376fc-disp-sync=bad") == 0u);
    CHECK(tbMetalParseDispSyncBootArgs("tb376fc-disp-sync=1 tb376fc-disp-sync=99") == 0u);

    // QuartzCore 24A446 Mach-O UUID + symbol offset identity check.
    const uintptr_t slide = 0x14000000ULL;
    const uintptr_t mhAddr = static_cast<uintptr_t>(kTbQc24A446TextUnslidBase) + slide;
    const uintptr_t startAddr = static_cast<uintptr_t>(kTbQc24A446RenderServerStartUnslid) + slide;
    uintptr_t outSlide = 0u;
    CHECK(tbMetalVerifyQuartzCore24A446Identity(mhAddr, startAddr, kTbQc24A446ExpectedUuid, &outSlide));
    CHECK(outSlide == slide);

    uint8_t wrongUuid[16];
    std::memcpy(wrongUuid, kTbQc24A446ExpectedUuid, sizeof(wrongUuid));
    wrongUuid[15] ^= 0x01u;
    CHECK(!tbMetalVerifyQuartzCore24A446Identity(mhAddr, startAddr, wrongUuid, &outSlide));
    CHECK(!tbMetalVerifyQuartzCore24A446Identity(mhAddr, startAddr + 4u, kTbQc24A446ExpectedUuid, &outSlide));
    CHECK(!tbMetalVerifyQuartzCore24A446Identity(mhAddr, mhAddr - 4u, kTbQc24A446ExpectedUuid, &outSlide));
    CHECK(!tbMetalVerifyQuartzCore24A446Identity(0x1000u, 0x1000u + 0x2f5e88u, kTbQc24A446ExpectedUuid, &outSlide));
    CHECK(!tbMetalVerifyQuartzCore24A446Identity(mhAddr, startAddr, nullptr, &outSlide));
    CHECK(!tbMetalVerifyQuartzCore24A446Identity(mhAddr, startAddr, kTbQc24A446ExpectedUuid, nullptr));

    // AppleInternalDisplay & IOMFBDisplay subclass vtable slot verification (+0xa0 and +0x398).
    const uintptr_t slotA0 = static_cast<uintptr_t>(kTbQc24A446UsesExtTimingsFnUnslid) + slide;
    const uintptr_t slot398 = static_cast<uintptr_t>(kTbQc24A446PreferredFrameDurFnUnslid) + slide;
    const uintptr_t slot398Alt = static_cast<uintptr_t>(kTbQc24A446AltPreferredFrameDurFnUnslid) + slide;
    CHECK(tbMetalVerifyInternalDisplayVtable24A446(slide, slotA0, slot398));
    CHECK(tbMetalVerifyInternalDisplayVtable24A446(slide, slotA0, slot398Alt));
    CHECK(!tbMetalVerifyInternalDisplayVtable24A446(slide, slotA0 + 4u, slot398));
    CHECK(!tbMetalVerifyInternalDisplayVtable24A446(slide, slotA0, slot398 + 4u));
    CHECK(!tbMetalVerifyInternalDisplayVtable24A446(slide, slotA0, slot398Alt + 4u));

    // DisplayTimings shared-memory reconciliation & seqlock protocol.
    alignas(8) uint8_t shmem[kTbQc24A446TimingsShmemMinBytes] = {};
    uint8_t initByte = 1u;
    // Null shmem still resets initByte cleanly and returns false (not yet settled).
    CHECK(!tbMetalReconcileDisplayTimingsShmem(nullptr, &initByte));
    CHECK(initByte == 0u);

    // Populate shmem with 1-frame extra latency (200,000 ticks) + 4-quanta cached durations.
    initByte = 1u;
    *reinterpret_cast<uint64_t *>(shmem + 0x08u) = 200000ULL;
    *reinterpret_cast<uint32_t *>(shmem + 0x1cu) = 10u;
    *reinterpret_cast<uint32_t *>(shmem + 0x34u) = 4u;
    *reinterpret_cast<uint32_t *>(shmem + 0x38u) = 4u;
    CHECK(tbMetalReconcileDisplayTimingsShmem(shmem, &initByte));
    CHECK(initByte == 0u);
    CHECK(*reinterpret_cast<uint64_t *>(shmem + 0x08u) == 0ULL);
    CHECK(*reinterpret_cast<uint32_t *>(shmem + 0x34u) == 2u);
    CHECK(*reinterpret_cast<uint32_t *>(shmem + 0x38u) == 2u);
    CHECK(*reinterpret_cast<uint32_t *>(shmem + 0x1cu) == 12u); // even seqlock bumped by +2

    // Steady-state re-check when extra_client_latency_ticks == 0 and quanta == 2 avoids dirtying initByte.
    initByte = 1u;
    CHECK(tbMetalReconcileDisplayTimingsShmem(shmem, &initByte, false));
    CHECK(initByte == 1u);
    CHECK(*reinterpret_cast<uint32_t *>(shmem + 0x1cu) == 12u);

    // Explicit forceResetInitByte resets initByte even when shmem[+0x08] was already 0.
    CHECK(tbMetalReconcileDisplayTimingsShmem(shmem, &initByte, true));
    CHECK(initByte == 0u);

    // AnimationKit 24A446 identity & InProcessAnimationManager ExecutionModeStorage reconcile.
    const uintptr_t akHeader = static_cast<uintptr_t>(kTbAk24A446TextUnslidBase) + slide;
    const uintptr_t akFireImp = static_cast<uintptr_t>(kTbAk24A446DisplayLinkFireImpUnslid) + slide;
    uintptr_t outAkSlide = 0u;
    CHECK(tbMetalVerifyAnimationKit24A446Identity(
        akHeader, akFireImp, kTbAk24A446AnimMgrMinInstanceSize, kTbQc24A446ExpectedUuid, &outAkSlide));
    CHECK(outAkSlide == slide);
    CHECK(!tbMetalVerifyAnimationKit24A446Identity(
        akHeader, akFireImp, kTbAk24A446AnimMgrMinInstanceSize - 8u, kTbQc24A446ExpectedUuid, &outAkSlide));
    CHECK(!tbMetalVerifyAnimationKit24A446Identity(
        akHeader, akFireImp + 4u, kTbAk24A446AnimMgrMinInstanceSize, kTbQc24A446ExpectedUuid, &outAkSlide));
    CHECK(!tbMetalVerifyAnimationKit24A446Identity(
        akHeader, akHeader - 4u, kTbAk24A446AnimMgrMinInstanceSize, kTbQc24A446ExpectedUuid, &outAkSlide));
    CHECK(!tbMetalVerifyAnimationKit24A446Identity(
        akHeader, akFireImp, kTbAk24A446AnimMgrMinInstanceSize, wrongUuid, &outAkSlide));
    CHECK(!tbMetalVerifyAnimationKit24A446Identity(
        akHeader, akFireImp, kTbAk24A446AnimMgrMinInstanceSize, nullptr, &outAkSlide));
    CHECK(!tbMetalVerifyAnimationKit24A446Identity(
        akHeader, akFireImp, kTbAk24A446AnimMgrMinInstanceSize, kTbQc24A446ExpectedUuid, nullptr));

    CHECK(!tbMetalValidateAnimMgrExecModeBytes(nullptr));
    CHECK(!tbMetalReconcileAnimMgrMainThreadMode(nullptr, false));
    CHECK(!tbMetalReconcileAnimMgrMainThreadMode(nullptr, true));

    alignas(8) uint8_t cfg[kTbAk24A446ExecModeStorageMinBytes] = {};
    // Stock UIKit per-display initial state: pending = .none (2, 0), active = .background(false) (0, 1).
    cfg[kTbAk24A446ExecModePendingFlushTxOffset] = kTbAk24A446ExecModePendingNone;
    cfg[kTbAk24A446ExecModePendingBgOffset] = 0u;
    cfg[kTbAk24A446ExecModeActiveFlushTxOffset] = 0u;
    cfg[kTbAk24A446ExecModeActiveBgOffset] = 1u;

    // Busy tick queues pending .mainThread(flushesWithTransaction: false) without mutating active mid-tick.
    CHECK(tbMetalReconcileAnimMgrMainThreadMode(cfg, false));
    CHECK(cfg[kTbAk24A446ExecModePendingFlushTxOffset] == 0u);
    CHECK(cfg[kTbAk24A446ExecModePendingBgOffset] == 0u);
    CHECK(cfg[kTbAk24A446ExecModeActiveFlushTxOffset] == 0u);
    CHECK(cfg[kTbAk24A446ExecModeActiveBgOffset] == 1u);

    // Idle transition promotes active directly to .mainThread(flushesWithTransaction: false) and clears pending.
    CHECK(tbMetalReconcileAnimMgrMainThreadMode(cfg, true));
    CHECK(cfg[kTbAk24A446ExecModePendingFlushTxOffset] == kTbAk24A446ExecModePendingNone);
    CHECK(cfg[kTbAk24A446ExecModePendingBgOffset] == 0u);
    CHECK(cfg[kTbAk24A446ExecModeActiveFlushTxOffset] == 0u);
    CHECK(cfg[kTbAk24A446ExecModeActiveBgOffset] == 0u);

    // If already active .mainThread(false), an unexpected pending background switch is cancelled cleanly.
    cfg[kTbAk24A446ExecModePendingFlushTxOffset] = 0u;
    cfg[kTbAk24A446ExecModePendingBgOffset] = 1u;
    CHECK(tbMetalReconcileAnimMgrMainThreadMode(cfg, false));
    CHECK(cfg[kTbAk24A446ExecModePendingFlushTxOffset] == kTbAk24A446ExecModePendingNone);
    CHECK(cfg[kTbAk24A446ExecModePendingBgOffset] == 0u);

    // Out-of-range enum byte fails closed without mutating memory.
    cfg[kTbAk24A446ExecModeActiveBgOffset] = 3u;
    CHECK(!tbMetalValidateAnimMgrExecModeBytes(cfg));
    CHECK(!tbMetalReconcileAnimMgrMainThreadMode(cfg, true));
    CHECK(cfg[kTbAk24A446ExecModeActiveBgOffset] == 3u);

    // QuartzCore 24A446 inline CA::Transaction::Shared (+0x88), two-tier transaction watchdog,
    // and AnimationKit drain prologue checks.
    CHECK(kTbSbMainTxWatchdogCeilingNs == 500000000ULL);
    CHECK(kTbSbImplicitTxWatchdogCeilingNs == 64000000ULL);
    CHECK(kTbSbPendingServerFlipPreCommitTimeoutNs == 500000000ULL);
    // Explicit animation transaction window stays active across 150 ms App Switcher dismiss commits
    // and expires cleanly only past 500 ms.
    CHECK(!tbMetalIsMainTxWindowActiveAt(false, 1000ULL, 2000ULL, kTbSbMainTxWatchdogCeilingNs));
    CHECK(tbMetalIsMainTxWindowActiveAt(true, 1000ULL, 1000ULL + 150000000ULL, kTbSbMainTxWatchdogCeilingNs));
    CHECK(tbMetalIsMainTxWindowActiveAt(true, 1000ULL, 1000ULL + kTbSbMainTxWatchdogCeilingNs, kTbSbMainTxWatchdogCeilingNs));
    CHECK(!tbMetalIsMainTxWindowActiveAt(true, 1000ULL, 1000ULL + kTbSbMainTxWatchdogCeilingNs + 1ULL, kTbSbMainTxWatchdogCeilingNs));
    // Implicit non-animation transaction fails open past 64 ms while protecting <64 ms pre-animation layout.
    CHECK(tbMetalIsMainTxWindowActiveAt(true, 1000ULL, 1000ULL + 32000000ULL, kTbSbImplicitTxWatchdogCeilingNs));
    CHECK(tbMetalIsMainTxWindowActiveAt(true, 1000ULL, 1000ULL + kTbSbImplicitTxWatchdogCeilingNs, kTbSbImplicitTxWatchdogCeilingNs));
    CHECK(!tbMetalIsMainTxWindowActiveAt(true, 1000ULL, 1000ULL + kTbSbImplicitTxWatchdogCeilingNs + 1ULL, kTbSbImplicitTxWatchdogCeilingNs));
    CHECK(tbMetalVerifyMainTxSharedAddress(0x120000000ULL, 0x120000088ULL, 0u, 0u));
    CHECK(tbMetalVerifyMainTxSharedAddress(0x120000000ULL, 0x120000088ULL, 2u, 1u));
    CHECK(!tbMetalVerifyMainTxSharedAddress(0u, 0x88ULL, 0u, 0u));
    CHECK(!tbMetalVerifyMainTxSharedAddress(0x120000004ULL, 0x12000008cULL, 0u, 0u));
    CHECK(!tbMetalVerifyMainTxSharedAddress(0x120000000ULL, 0x120000090ULL, 0u, 0u));
    CHECK(!tbMetalVerifyMainTxSharedAddress(0x120000000ULL, 0x120000088ULL, 0u, 1u));
    CHECK(!tbMetalVerifyMainTxSharedAddress(0x120000000ULL, 0x120000088ULL, 1u, 0u));

    CHECK(tbMetalVerifyAnimKitDrainPrologue(kTbAk24A446DrainPendingPrologueWords));
    CHECK(!tbMetalVerifyAnimKitDrainPrologue(0ULL));
    CHECK(!tbMetalVerifyAnimKitDrainPrologue(kTbAk24A446DrainPendingPrologueWords ^ 0x4ULL));
}

} // namespace

int main() {
    testOwnMemo();
    testDeferSubmittedWait();
    testFastSkipCleanedSurface();
    testEncodeBurstBound();
    testBackdropOptBootArgs();
    testProcessGatingAndDispatcher();
    testDispSyncPolicyAndShmemReconcile();
    testPmGroupPhase1FlushTracker();
    std::printf("PASS: test_backdrop_opt (8 suites, %d checks)\n", gChecks);
    return 0;
}
