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
}

} // namespace

int main() {
    testOwnMemo();
    testDeferSubmittedWait();
    testFastSkipCleanedSurface();
    testEncodeBurstBound();
    testBackdropOptBootArgs();
    testProcessGatingAndDispatcher();
    std::printf("PASS: test_backdrop_opt (6 suites, %d checks)\n", gChecks);
    return 0;
}
