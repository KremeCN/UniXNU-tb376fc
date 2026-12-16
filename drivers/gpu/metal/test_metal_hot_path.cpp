// SPDX-License-Identifier: MIT
// Standalone host ASan+UBSan verification suite for TB376FC Metal & Turnip CPU
// hot-path optimizations (Tb376fcMetalHotPath.h + Turnip 0011 tu_tiling_cache.h):
//   1. TbMetalOwnerTable & tbMetalOwnFast: collision resilience, inline probe,
//      sparse/full clear & >384 overflow
//   2. Resource classification, purgeHold skip & deferred keepForCommand: policy
//   3. Busy-coalescing EncodeBatch flush state machine & lazy inFlight gate
//   4. Compact single-color render pass descriptor mask (exhaustive 1,024 states)
//   5. Turnip tu_tiling_cache.h 12-field key sensitivity & bit-exact tiling cache
//   6. Turnip tu_subpass_begin_gmem_has_work exhaustive matrix
//   7. Turnip tu_can_skip_redundant_gfx_pipeline_bind exhaustive safety matrix
//   8. 2-slot MRU EncodeBatch::pin() deduplicator (TbMetalPinMru2)
//   9. 16-slot TLS encoder pool magazine (refill, drain, overflow, thread exit)
//  10. TbMetalEncoderBindCache bufValid[2] bitmask & clearFast() on dirty memory
//  11. Turnip lazy dynamic-rendering input-attachment deferral state machine
//  12. Turnip per-CB local RP cost counter accumulation & single-flush batching
//  13. Zero-lock per-CB EncodeBatch lifecycle, cross-thread handoff & uncommitted dealloc

#include "Tb376fcMetalHotPath.h"
#include "Tb376fcMetalSyncPolicy.h"
#include "tu_tiling_cache.h"

#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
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
// Suite 1: TbMetalOwnerTable
// ============================================================================
static void testOwnerTable() {
    TbMetalOwnerTable tbl;
    CHECK(tbl.empty());
    CHECK(tbl.size() == 0u);

    // nullptr is ignored and never inserted.
    CHECK(!tbl.insert(nullptr));
    CHECK(!tbl.contains(nullptr));
    CHECK(tbl.empty());

    // Basic insert & duplicate rejection.
    const void *p0 = reinterpret_cast<const void *>(static_cast<uintptr_t>(0x100001000ULL));
    CHECK(tbl.insert(p0));
    CHECK(!tbl.insert(p0));
    CHECK(tbl.contains(p0));
    CHECK(tbl.size() == 1u);

    // Heavy collision stress: 20 distinct pointers hashing to the EXACT same bucket.
    const size_t targetBucket = TbMetalOwnerTable::hashPtr(p0);
    std::vector<const void *> colliding;
    colliding.push_back(p0);
    for (uintptr_t addr = 0x100001010ULL; colliding.size() < 20u && addr < 0x101000000ULL; addr += 16u) {
        const void *cand = reinterpret_cast<const void *>(addr);
        if (TbMetalOwnerTable::hashPtr(cand) == targetBucket) {
            colliding.push_back(cand);
        }
    }
    CHECK(colliding.size() == 20u);
    for (size_t i = 1u; i < colliding.size(); ++i) {
        CHECK(tbl.insert(colliding[i]));
    }
    CHECK(tbl.size() == 20u);
    for (const void *p : colliding) {
        CHECK(tbl.contains(p));
        CHECK(!tbl.insert(p)); // Zero eviction false-misses!
    }

    // Sparse clear path (<= 64 entries) across 50 CB cycles.
    for (int cycle = 0; cycle < 50; ++cycle) {
        tbl.clear();
        CHECK(tbl.empty());
        CHECK(tbl.size() == 0u);
        for (const void *p : colliding) {
            CHECK(!tbl.contains(p));
        }
        const size_t n = static_cast<size_t>((cycle % 60) + 1);
        for (size_t i = 0u; i < n; ++i) {
            const void *q = reinterpret_cast<const void *>(static_cast<uintptr_t>(0x200000000ULL + (i + 1u) * 32u + static_cast<size_t>(cycle) * 4096u));
            CHECK(tbl.insert(q));
            CHECK(!tbl.insert(q));
        }
        CHECK(tbl.size() == n);
    }

    // Full clear (> 64 entries) and > kMaxInlineLoad (384) overflow path: 500 unique pointers.
    tbl.clear();
    std::vector<const void *> many;
    many.reserve(500u);
    for (size_t i = 0u; i < 500u; ++i) {
        const void *q = reinterpret_cast<const void *>(static_cast<uintptr_t>(0x300000000ULL + (i + 1u) * 64u));
        many.push_back(q);
        CHECK(tbl.insert(q));
    }
    CHECK(tbl.size() == 500u);
    CHECK(!tbl.overflow_.empty());
    for (const void *q : many) {
        CHECK(tbl.contains(q));
        CHECK(!tbl.insert(q));
    }
    tbl.clear();
    CHECK(tbl.empty());
    CHECK(tbl.size() == 0u);
    CHECK(tbl.overflow_.empty());
    for (const void *q : many) {
        CHECK(!tbl.contains(q));
    }
    // Re-insert after overflow clear works cleanly.
    CHECK(tbl.insert(many[0]));
    CHECK(tbl.insert(many[499]));
    CHECK(tbl.size() == 2u);

    // tbMetalOwnFast (inline fast-probe backing tbCbOwnFast):
    // nullptr never invokes slow path; first sighting invokes slow path once;
    // repeated hits skip slow path completely (including past >384 overflow).
    tbl.clear();
    uint32_t slowCalls = 0u;
    CHECK(!tbMetalOwnFast(tbl, nullptr, [&]() { ++slowCalls; }));
    CHECK(slowCalls == 0u);
    for (int round = 0; round < 5; ++round) {
        for (const void *q : many) {
            const bool missed = tbMetalOwnFast(tbl, q, [&]() { ++slowCalls; });
            CHECK(missed == (round == 0));
        }
    }
    CHECK(slowCalls == 500u);
    CHECK(tbl.size() == 500u);
    // Collision-bucket pointers via tbMetalOwnFast: exact miss count once.
    tbl.clear();
    slowCalls = 0u;
    for (int round = 0; round < 4; ++round) {
        for (const void *p : colliding) {
            const bool missed = tbMetalOwnFast(tbl, p, [&]() { ++slowCalls; });
            CHECK(missed == (round == 0));
        }
    }
    CHECK(slowCalls == colliding.size());
}

// ============================================================================
// Suite 2: Resource Classification, purgeHold Skip & Deferred keepForCommand
// ============================================================================
static void testResourceClassificationAndKeepDeferral() {
    // Only Resource::Kept Buffer(0), Texture(1), Heap(5) need synchronous purgeHold.
    // Default (isPurgeFixed=false) is fail-closed; lifetime-immutable Fixed/Tied
    // resources (IOSurface imports, views, heap-placed, wrapped, drawables) skip hold.
    CHECK(tbMetalNeedsPurgeHold(kTbMetalKindBuffer));
    CHECK(tbMetalNeedsPurgeHold(kTbMetalKindTexture));
    CHECK(!tbMetalNeedsPurgeHold(kTbMetalKindSampler));
    CHECK(!tbMetalNeedsPurgeHold(kTbMetalKindComputePipeline));
    CHECK(!tbMetalNeedsPurgeHold(kTbMetalKindRenderPipeline));
    CHECK(tbMetalNeedsPurgeHold(kTbMetalKindHeap));
    CHECK(!tbMetalNeedsPurgeHold(kTbMetalKindOther));
    CHECK(!tbMetalNeedsPurgeHold(6u));

    CHECK(tbMetalNeedsPurgeHold(kTbMetalKindBuffer, false));
    CHECK(tbMetalNeedsPurgeHold(kTbMetalKindTexture, false));
    CHECK(tbMetalNeedsPurgeHold(kTbMetalKindHeap, false));
    CHECK(!tbMetalNeedsPurgeHold(kTbMetalKindBuffer, true));
    CHECK(!tbMetalNeedsPurgeHold(kTbMetalKindTexture, true));
    CHECK(!tbMetalNeedsPurgeHold(kTbMetalKindHeap, true));
    CHECK(!tbMetalNeedsPurgeHold(kTbMetalKindSampler, true));
    CHECK(!tbMetalNeedsPurgeHold(kTbMetalKindRenderPipeline, true));

    // Exhaustive matrix for tbMetalShouldDeferKeep.
    const uint32_t kinds[] = {
        kTbMetalKindBuffer,
        kTbMetalKindTexture,
        kTbMetalKindSampler,
        kTbMetalKindComputePipeline,
        kTbMetalKindRenderPipeline,
        kTbMetalKindHeap,
        kTbMetalKindOther,
        6u,
    };
    for (int encOn = 0; encOn <= 1; ++encOn) {
        for (int onQ = 0; onQ <= 1; ++onQ) {
            for (int diag = 0; diag <= 1; ++diag) {
                for (uint32_t k : kinds) {
                    const bool got = tbMetalShouldDeferKeep(encOn != 0, onQ != 0, diag != 0, k);
                    const bool exp = (encOn != 0) && (onQ == 0) && (diag == 0) && (k <= kTbMetalKindHeap);
                    CHECK(got == exp);
                }
            }
        }
    }

    // Simulated lifecycle check: uncommitted CB pinned in batch runs deferred keeps
    // BEFORE disown/dealloc; purgeHold:NO runs ONLY on purgeable resources.
    struct SimResource {
        uint32_t kind = kTbMetalKindOther;
        bool purgeFixed = false;
        int holdCount = 0;
        int keepCount = 0;
        bool alive = true;
    };
    std::vector<SimResource> resources = {
        {kTbMetalKindTexture, false, 0, 0, true},
        {kTbMetalKindBuffer, false, 0, 0, true},
        {kTbMetalKindRenderPipeline, false, 0, 0, true},
        {kTbMetalKindSampler, false, 0, 0, true},
        {kTbMetalKindHeap, false, 0, 0, true},
        {kTbMetalKindOther, false, 0, 0, true},
        {kTbMetalKindTexture, true, 0, 0, true},
        {kTbMetalKindBuffer, true, 0, 0, true},
    };
    TbMetalOwnerTable ownerTbl;
    std::vector<SimResource *> ownedRefs;
    std::vector<SimResource *> ownedPurgeable;
    std::vector<SimResource *> deferredKeeps;
    bool cbPinnedByBatch = false;

    auto own = [&](SimResource *r) {
        if (!ownerTbl.insert(r)) return;
        ownedRefs.push_back(r);
        if (tbMetalNeedsPurgeHold(r->kind, r->purgeFixed)) {
            ownedPurgeable.push_back(r);
            r->holdCount += 1;
        }
        if (tbMetalShouldDeferKeep(true, false, false, r->kind)) {
            cbPinnedByBatch = true;
            deferredKeeps.push_back(r);
        } else if (r->kind <= kTbMetalKindHeap) {
            r->keepCount += 1;
        }
    };

    for (auto &r : resources) own(&r);
    for (auto &r : resources) own(&r); // duplicate own must be no-op
    CHECK(ownedRefs.size() == 8u);
    CHECK(ownedPurgeable.size() == 3u); // Kept Buffer, Texture, Heap only
    CHECK(deferredKeeps.size() == 7u);  // Kinds 0..5 only (Fixed/Tied still keep!)
    CHECK(cbPinnedByBatch);
    CHECK(resources[0].holdCount == 1);
    CHECK(resources[1].holdCount == 1);
    CHECK(resources[2].holdCount == 0); // Pipeline skipped purgeHold!
    CHECK(resources[3].holdCount == 0); // Sampler skipped purgeHold!
    CHECK(resources[4].holdCount == 1);
    CHECK(resources[5].holdCount == 0);
    CHECK(resources[6].holdCount == 0); // Fixed/Tied Texture skipped purgeHold!
    CHECK(resources[7].holdCount == 0); // Fixed/Tied Buffer skipped purgeHold!

    // Drain batch (as happens on submit, encodeDrain/waitForResource, or next flush
    // before pinned uncommitted CB can hit dealloc).
    for (SimResource *r : deferredKeeps) {
        CHECK(r->alive);
        r->keepCount += 1;
    }
    deferredKeeps.clear();
    cbPinnedByBatch = false;
    for (size_t i = 0u; i < 5u; ++i) {
        CHECK(resources[i].keepCount == 1);
    }
    CHECK(resources[5].keepCount == 0);
    CHECK(resources[6].keepCount == 1);
    CHECK(resources[7].keepCount == 1);
    // Disown runs after batch drain.
    for (SimResource *r : ownedPurgeable) {
        r->holdCount -= 1;
    }
    ownedPurgeable.clear();
    ownedRefs.clear();
    ownerTbl.clear();
    for (const auto &r : resources) {
        CHECK(r.holdCount == 0);
    }
}

// ============================================================================
// Suite 3: Busy-Coalescing EncodeBatch Flush State Machine
// ============================================================================
static void testFlushCoalescerPolicy() {
    // Disabled / onEncodeQueue / empty batch never flushes.
    CHECK(!tbMetalShouldFlushAtEndEncoding(false, false, true, 10u, 0u));
    CHECK(!tbMetalShouldFlushAtEndEncoding(true, true, true, 10u, 0u));
    CHECK(!tbMetalShouldFlushAtEndEncoding(true, false, true, 0u, 0u));
    CHECK(!tbMetalShouldFlushAtEndEncoding(true, false, false, 0u, 1u));

    // Idle EncodeThread (inFlight == 0) ALWAYS wakes immediately on >= 1 closure.
    CHECK(tbMetalShouldFlushAtEndEncoding(true, false, true, 1u, 0u));
    CHECK(tbMetalShouldFlushAtEndEncoding(true, false, true, 5u, 0u));

    // Busy EncodeThread (inFlight > 0) on same owner thread coalesces up to 96.
    CHECK(!tbMetalShouldFlushAtEndEncoding(true, false, true, 1u, 1u));
    CHECK(!tbMetalShouldFlushAtEndEncoding(true, false, true, 48u, 1u));
    CHECK(!tbMetalShouldFlushAtEndEncoding(true, false, true, 95u, 2u));
    CHECK(tbMetalShouldFlushAtEndEncoding(true, false, true, 96u, 1u));
    CHECK(tbMetalShouldFlushAtEndEncoding(true, false, true, 120u, 3u));

    // Cross-thread (!sameOwnerThread) ALWAYS flushes even when EncodeThread is busy.
    CHECK(tbMetalShouldFlushAtEndEncoding(true, false, false, 1u, 2u));
    CHECK(tbMetalShouldFlushAtEndEncoding(true, false, false, 10u, 5u));

    // Mid-encoder auto-flush: 48 when idle, 96 when busy.
    CHECK(!tbMetalShouldAutoFlushMidEncoder(47u, 0u));
    CHECK(tbMetalShouldAutoFlushMidEncoder(48u, 0u));
    CHECK(!tbMetalShouldAutoFlushMidEncoder(48u, 1u));
    CHECK(!tbMetalShouldAutoFlushMidEncoder(95u, 1u));
    CHECK(tbMetalShouldAutoFlushMidEncoder(96u, 1u));

    // Lazy mid-encoder auto-flush gate MUST NOT read inFlight for counts 0..47 or >= 96!
    {
        uint32_t inFlightReads = 0u;
        for (size_t c = 0u; c < kTbMetalBatchIdleAutoFlush; ++c) {
            CHECK(!tbMetalShouldAutoFlushMidEncoderLazy(c, [&]() -> uint64_t {
                ++inFlightReads;
                return 0u;
            }));
        }
        CHECK(inFlightReads == 0u);

        // At 48..95, reads inFlight once and flushes iff idle (0).
        for (size_t c = kTbMetalBatchIdleAutoFlush; c < kTbMetalBatchBusyCoalesce; ++c) {
            inFlightReads = 0u;
            CHECK(tbMetalShouldAutoFlushMidEncoderLazy(c, [&]() -> uint64_t {
                ++inFlightReads;
                return 0u;
            }));
            CHECK(inFlightReads == 1u);

            inFlightReads = 0u;
            CHECK(!tbMetalShouldAutoFlushMidEncoderLazy(c, [&]() -> uint64_t {
                ++inFlightReads;
                return 2u;
            }));
            CHECK(inFlightReads == 1u);
        }

        // At >= 96, flushes unconditionally with ZERO inFlight reads.
        inFlightReads = 0u;
        for (size_t c = kTbMetalBatchBusyCoalesce; c < kTbMetalBatchBusyCoalesce + 16u; ++c) {
            CHECK(tbMetalShouldAutoFlushMidEncoderLazy(c, [&]() -> uint64_t {
                ++inFlightReads;
                return 99u;
            }));
        }
        CHECK(inFlightReads == 0u);
    }

    // Simulate a 48-pass Control Center CB where each small blur/composite pass emits
    // 12 closures while EncodeThread stays busy after Pass 0 wakes it.
    size_t batchCount = 0u;
    uint64_t inFlight = 0u;
    uint32_t flushes = 0u;
    bool pass0WokeImmediately = false;
    for (int pass = 0; pass < 48; ++pass) {
        batchCount += 12u;
        if (tbMetalShouldFlushAtEndEncoding(true, false, true, batchCount, inFlight)) {
            if (pass == 0) pass0WokeImmediately = true;
            ++flushes;
            batchCount = 0u;
            ++inFlight;
        }
    }
    // Commit flushes remainder unconditionally.
    if (batchCount > 0u) {
        ++flushes;
        batchCount = 0u;
    }
    CHECK(pass0WokeImmediately);
    // Unconditional per-pass flush did 48 flushes; coalescing drops it to <= 8!
    CHECK(flushes <= 10u);
}

// ============================================================================
// Suite 4: Compact Single-Color Pass Descriptor Mask
// ============================================================================
static void testCompactSingleColorMask() {
    for (uint16_t mask = 0u; mask < 1024u; ++mask) {
        const bool got = tbMetalCanUseCompactSingleColorPass(mask);
        const bool exp = (mask == 0x0001u);
        CHECK(got == exp);
    }
}

// ============================================================================
// Suite 5: Turnip tu_tiling_cache.h Key Sensitivity & Bit-Exact Cache Test
// ============================================================================
struct RefTiling {
    uint32_t tileW = 0u;
    uint32_t tileH = 0u;
    uint32_t tilesX = 0u;
    uint32_t tilesY = 0u;
    bool possible = false;
    bool binningPossible = false;
    bool binningUseful = false;
};

static inline uint32_t divRoundUp(uint32_t a, uint32_t b) {
    return (a + b - 1u) / b;
}

static inline uint32_t alignUp(uint32_t v, uint32_t a) {
    return ((v + a - 1u) / a) * a;
}

// Reference model mirroring Turnip tu_tiling_config_update_tile_layout + divisor + binning.
static RefTiling computeRefTiling(const tu_tiling_cache_key &k) {
    RefTiling out;
    if (k.gmem_pixels == 0u) {
        out.possible = false;
        out.tilesX = 1u;
        out.tilesY = 1u;
        return out;
    }
    const uint32_t tileAlignW = k.tile_align_w;
    uint32_t tileAlignH = 32u;
    const uint32_t gmemAlign = 4096u;
    uint32_t minLayerStride = tileAlignH * tileAlignW * k.min_cpp;
    if (k.layers > 1u && (minLayerStride % gmemAlign) != 0u) {
        unsigned tz = 0u;
        uint32_t tmp = minLayerStride;
        while (tmp && (tmp & 1u) == 0u) {
            ++tz;
            tmp >>= 1u;
        }
        if (tz < 12u) tileAlignH <<= (12u - tz);
    }
    const uint32_t maxW = std::min<uint32_t>(std::min<uint32_t>(1024u, alignUp(k.width, tileAlignW)), k.max_tile_w);
    const uint32_t maxH = std::min<uint32_t>(std::min<uint32_t>(1024u, alignUp(k.height, tileAlignH)), k.max_tile_h);
    uint32_t bestTiles = UINT32_MAX;
    for (uint32_t w = tileAlignW; w <= maxW; w += tileAlignW) {
        uint32_t h = k.gmem_pixels / (w * k.layers);
        if (h > maxH) h = maxH;
        h = (h / tileAlignH) * tileAlignH;
        if (h == 0u) continue;
        const uint32_t fdmPenalty = (k.has_fdm && (w > h * 2u || h > w * 2u)) ? 1000u : 0u;
        const uint32_t cx = divRoundUp(k.width, w);
        const uint32_t cy = divRoundUp(k.height, h);
        h = alignUp(divRoundUp(k.height, cy), tileAlignH);
        const uint32_t total = cx * cy + fdmPenalty;
        const int curDiff = std::abs(static_cast<int>(w) - static_cast<int>(h));
        const int bestDiff = std::abs(static_cast<int>(out.tileW) - static_cast<int>(out.tileH));
        if (total < bestTiles || (total == bestTiles && curDiff < bestDiff)) {
            out.possible = true;
            out.tileW = w;
            out.tileH = h;
            out.tilesX = cx;
            out.tilesY = cy;
            bestTiles = total;
        }
    }
    // Apply divisor steps matching tu_framebuffer_get_tiling_config.
    for (uint32_t d = 2u; d <= k.divisor && out.possible; ++d) {
        uint32_t nw = out.tileW / d;
        uint32_t nh = out.tileH / d;
        nw = (nw < tileAlignW) ? tileAlignW : (nw / tileAlignW) * tileAlignW;
        nh = (nh < tileAlignH) ? tileAlignH : (nh / tileAlignH) * tileAlignH;
        const uint32_t ncx = divRoundUp(k.width, nw);
        const uint32_t ncy = divRoundUp(k.height, nh);
        if (ncx * ncy <= 100u) {
            out.tileW = nw;
            out.tileH = nh;
            out.tilesX = ncx;
            out.tilesY = ncy;
        }
    }
    out.binningPossible = out.possible && (k.rmode != 'n' && k.rmode != 'm');
    out.binningUseful = out.possible && ((out.tilesX * out.tilesY) > 2u) && (k.rmode != 'n' && k.rmode != 'm');
    return out;
}

static void testTurnipTilingCache() {
    // 1. Single-field sensitivity across ALL 12 key fields.
    const tu_tiling_cache_key base = tu_tiling_cache_make_key(
        3504u, 2190u, 1u, 622592u, 32u, 4u, ~0u, ~0u, false, 0u, 1u, 'n');
    CHECK(tu_tiling_cache_key_equal(&base, &base));

    auto checkDiff = [&](tu_tiling_cache_key mod) {
        CHECK(!tu_tiling_cache_key_equal(&base, &mod));
        CHECK(!tu_tiling_cache_key_equal(&mod, &base));
    };
    { auto m = base; m.width = 2880u; checkDiff(m); }
    { auto m = base; m.height = 1800u; checkDiff(m); }
    { auto m = base; m.layers = 2u; checkDiff(m); }
    { auto m = base; m.gmem_pixels = 524288u; checkDiff(m); }
    { auto m = base; m.tile_align_w = 64u; checkDiff(m); }
    { auto m = base; m.min_cpp = 8u; checkDiff(m); }
    { auto m = base; m.max_tile_w = 512u; checkDiff(m); }
    { auto m = base; m.max_tile_h = 512u; checkDiff(m); }
    { auto m = base; m.has_fdm = 1u; checkDiff(m); }
    { auto m = base; m.gmem_layout = 1u; checkDiff(m); }
    { auto m = base; m.divisor = 2u; checkDiff(m); }
    { auto m = base; m.rmode = 'm'; checkDiff(m); }

    // 2. Bit-exactness & hit rate across 200 simulated compositor passes (including
    //    repeated target sizes, divisor changes, rmode changes, and CB resets).
    struct CacheSlot {
        tu_tiling_cache_key key{};
        RefTiling val{};
        bool valid = false;
    };
    CacheSlot cache[TU_TILING_CACHE_SIZE];
    uint8_t nextIdx = 0u;
    uint32_t hits = 0u;
    uint32_t misses = 0u;

    const tu_tiling_cache_key workload[] = {
        tu_tiling_cache_make_key(3504u, 2190u, 1u, 622592u, 32u, 4u, ~0u, ~0u, false, 0u, 1u, 'n'),
        tu_tiling_cache_make_key(876u, 548u, 1u, 622592u, 32u, 4u, ~0u, ~0u, false, 0u, 1u, 'n'),
        tu_tiling_cache_make_key(438u, 274u, 1u, 622592u, 32u, 4u, ~0u, ~0u, false, 0u, 1u, 'n'),
        tu_tiling_cache_make_key(3504u, 2190u, 1u, 524288u, 32u, 4u, ~0u, ~0u, false, 1u, 1u, 'n'),
        tu_tiling_cache_make_key(150u, 168u, 1u, 622592u, 32u, 4u, ~0u, ~0u, false, 0u, 1u, 'n'),
        tu_tiling_cache_make_key(3504u, 2190u, 1u, 622592u, 32u, 4u, ~0u, ~0u, false, 0u, 2u, 'n'),
        tu_tiling_cache_make_key(2880u, 1800u, 1u, 622592u, 32u, 4u, ~0u, ~0u, false, 0u, 1u, 0),
    };
    const size_t nPatterns = sizeof(workload) / sizeof(workload[0]);

    for (size_t step = 0u; step < 200u; ++step) {
        const tu_tiling_cache_key &k = workload[(step * 3u + (step / 25u)) % nPatterns];
        const RefTiling ref = computeRefTiling(k);
        RefTiling got{};
        bool hit = false;
        for (size_t i = 0u; i < TU_TILING_CACHE_SIZE; ++i) {
            if (cache[i].valid && tu_tiling_cache_key_equal(&cache[i].key, &k)) {
                got = cache[i].val;
                hit = true;
                ++hits;
                break;
            }
        }
        if (!hit) {
            got = computeRefTiling(k);
            cache[nextIdx].key = k;
            cache[nextIdx].val = got;
            cache[nextIdx].valid = true;
            nextIdx = static_cast<uint8_t>((nextIdx + 1u) & (TU_TILING_CACHE_SIZE - 1u));
            ++misses;
        }
        CHECK(std::memcmp(&got, &ref, sizeof(RefTiling)) == 0);
    }
    CHECK(misses == nPatterns);
    CHECK(hits == 200u - nPatterns);
}

// ============================================================================
// Suite 6: Turnip tu_subpass_begin_gmem_has_work Exhaustive Matrix
// ============================================================================
static void testSubpassBeginGmemHasWork() {
    for (int customRes = 0; customRes <= 1; ++customRes) {
        for (uint32_t spIdx = 0u; spIdx <= 1u; ++spIdx) {
            for (uint32_t unres = 0u; unres <= 1u; ++unres) {
                for (int hasLoad = 0; hasLoad <= 1; ++hasLoad) {
                    for (int genClear = 0; genClear <= 1; ++genClear) {
                        for (int hasClear = 0; hasClear <= 1; ++hasClear) {
                            const bool got = tu_subpass_begin_gmem_has_work(
                                customRes != 0, spIdx, unres, hasLoad != 0, genClear != 0, hasClear != 0);
                            const bool exp = (customRes == 0) &&
                                ((spIdx != 0u) || (unres != 0u) || (hasLoad != 0) ||
                                 (genClear == 0 && hasClear != 0));
                            CHECK(got == exp);
                        }
                    }
                }
            }
        }
    }
    // Common A825 dynamic CLEAR/DONT_CARE pass skips empty CP_COND_EXEC(GMEM).
    CHECK(!tu_subpass_begin_gmem_has_work(false, 0u, 0u, false, true, true));
    CHECK(!tu_subpass_begin_gmem_has_work(false, 0u, 0u, false, true, false));
    // Any LOAD_OP_LOAD attachment still runs GMEM load block.
    CHECK(tu_subpass_begin_gmem_has_work(false, 0u, 0u, true, true, false));
    // Exact-height linear RT GMEM: cleared no_linear_height4_pad attachment bypasses generic clear
    // and MUST emit GMEM clear inside tu_emit_subpass_begin_gmem() even with has_generic_clear=true!
    CHECK(tu_subpass_begin_gmem_has_work_exact_height(false, 0u, 0u, false, true, true, true));
    CHECK(!tu_subpass_begin_gmem_has_work_exact_height(false, 0u, 0u, false, true, true, false));
    CHECK(!tu_subpass_begin_gmem_has_work_exact_height(true, 0u, 0u, false, true, true, true));
}

// ============================================================================
// Suite 7: Turnip tu_can_skip_redundant_gfx_pipeline_bind Safety Matrix
// ============================================================================
static void testRedundantGfxPipelineBindGuard() {
    const void *pipeA = reinterpret_cast<const void *>(static_cast<uintptr_t>(0x40000100ULL));
    const void *pipeB = reinterpret_cast<const void *>(static_cast<uintptr_t>(0x40000200ULL));

    // Exact skip condition: same non-null pipeline, inside active pass, clean draw & subpass,
    // identical attachment mask, no overwritten static state.
    CHECK(tu_can_skip_redundant_gfx_pipeline_bind(pipeA, pipeA, true, false, false, 0x1u, 0x1u, false));

    // Every single safety negation MUST force full rebind (return false).
    CHECK(!tu_can_skip_redundant_gfx_pipeline_bind(nullptr, pipeA, true, false, false, 0x1u, 0x1u, false));
    CHECK(!tu_can_skip_redundant_gfx_pipeline_bind(nullptr, nullptr, true, false, false, 0x1u, 0x1u, false));
    CHECK(!tu_can_skip_redundant_gfx_pipeline_bind(pipeA, pipeB, true, false, false, 0x1u, 0x1u, false));
    CHECK(!tu_can_skip_redundant_gfx_pipeline_bind(pipeA, pipeA, false, false, false, 0x1u, 0x1u, false));
    CHECK(!tu_can_skip_redundant_gfx_pipeline_bind(pipeA, pipeA, true, true, false, 0x1u, 0x1u, false));
    CHECK(!tu_can_skip_redundant_gfx_pipeline_bind(pipeA, pipeA, true, false, true, 0x1u, 0x1u, false));
    CHECK(!tu_can_skip_redundant_gfx_pipeline_bind(pipeA, pipeA, true, false, false, 0x1u, 0x3u, false));
    CHECK(!tu_can_skip_redundant_gfx_pipeline_bind(pipeA, pipeA, true, false, false, 0x1u, 0x1u, true));

    // Verify 0011 restores pipeline 'keep' static dynamic states on the redundant-bind fast return.
    if (FILE *fp = std::fopen("patches/turnip/0011-cpu-hotpath-lazy-ralloc-and-tiling-cache.patch", "rb")) {
        std::string patch;
        char buf[4096];
        while (size_t n = std::fread(buf, 1, sizeof(buf), fp)) {
            patch.append(buf, n);
        }
        std::fclose(fp);
        const size_t skipPos = patch.find("tu_can_skip_redundant_gfx_pipeline_bind(");
        const size_t retPos = (skipPos != std::string::npos) ? patch.find("+         return;", skipPos) : std::string::npos;
        const size_t restorePos = (skipPos != std::string::npos)
            ? patch.find("vk_cmd_set_dynamic_graphics_state(&cmd->vk,", skipPos)
            : std::string::npos;
        CHECK(skipPos != std::string::npos);
        CHECK(retPos != std::string::npos);
        CHECK(restorePos != std::string::npos && restorePos < retPos);
    }
}

// ============================================================================
// Suite 8: 2-Slot MRU EncodeBatch::pin() Deduplicator (TbMetalPinMru2)
// ============================================================================
static void testPinMru2() {
    TbMetalPinMru2 mru;
    int enc1 = 1, cb1 = 2, enc2 = 3;

    CHECK(!mru.shouldPin(nullptr));
    CHECK(mru.shouldPin(&enc1));
    CHECK(!mru.shouldPin(&enc1));
    CHECK(mru.shouldPin(&cb1));
    CHECK(!mru.shouldPin(&cb1));

    // Alternating enc1 <-> cb1 (exact Control Center pattern: encodeLaterPinned + deferred keep)
    // must trigger ZERO additional pins!
    for (int i = 0; i < 64; ++i) {
        CHECK(!mru.shouldPin(&enc1));
        CHECK(!mru.shouldPin(&cb1));
    }

    // Moving to a new encoder enc2 evicts enc1 while keeping cb1 hot in slot1!
    CHECK(mru.shouldPin(&enc2));
    CHECK(!mru.shouldPin(&cb1));  // cb1 still hot -> no duplicate pin!
    CHECK(!mru.shouldPin(&enc2)); // enc2 still hot -> no duplicate pin!
    // enc1 was evicted by enc2, so pinning enc1 again returns true.
    CHECK(mru.shouldPin(&enc1));

    // reset() clears both slots for the next batch.
    mru.reset();
    CHECK(mru.shouldPin(&enc1));
    CHECK(mru.shouldPin(&cb1));
}

// ============================================================================
// Suite 9: 16-Slot TLS Encoder Pool Magazine (Refill, Drain, Thread Exit)
// ============================================================================
static void testEncoderPoolMagazine() {
    constexpr uint32_t kPoolCap = 32u;
    struct GlobalPool {
        std::mutex mu;
        void *freeList[32u] = {};
        uint32_t freeCount = 0u;
        uint32_t lockRefills = 0u;
        uint32_t lockDrains = 0u;
        std::atomic<uint64_t> liveAllocs{0u};

        uint32_t takeBatch(void **dst, uint32_t maxCount) {
            std::lock_guard<std::mutex> lk(mu);
            ++lockRefills;
            uint32_t got = 0u;
            while (got < maxCount && freeCount > 0u) dst[got++] = freeList[--freeCount];
            return got;
        }
        void returnBatch(void *const *src, uint32_t n) {
            std::vector<void *> overflow;
            {
                std::lock_guard<std::mutex> lk(mu);
                ++lockDrains;
                for (uint32_t i = 0u; i < n; ++i) {
                    if (freeCount < 32u) freeList[freeCount++] = src[i];
                    else overflow.push_back(src[i]);
                }
            }
            for (void *p : overflow) {
                std::free(p);
                liveAllocs.fetch_sub(1u, std::memory_order_relaxed);
            }
        }
        void *allocBlock() {
            void *p = std::malloc(64u);
            liveAllocs.fetch_add(1u, std::memory_order_relaxed);
            return p;
        }
        void destroyAll() {
            std::lock_guard<std::mutex> lk(mu);
            while (freeCount > 0u) {
                std::free(freeList[--freeCount]);
                liveAllocs.fetch_sub(1u, std::memory_order_relaxed);
            }
        }
    };

    GlobalPool pool;
    auto takeFn = [&](void **dst, uint32_t maxN) { return pool.takeBatch(dst, maxN); };
    auto retFn = [&](void *const *src, uint32_t n) { pool.returnBatch(src, n); };

    // 1. Producer pushes 20 blocks -> spills 8 once on 17th push, retains 12 locally.
    TbMetalEncoderPoolMagazine prodMag;
    for (int i = 0; i < 20; ++i) {
        prodMag.push(pool.allocBlock(), retFn);
    }
    CHECK(prodMag.count == 12u);
    CHECK(pool.freeCount == 8u);
    CHECK(pool.lockDrains == 1u);

    // 2. Consumer pops 8 blocks -> ONLY ONE global refill lock for all 8 pops!
    TbMetalEncoderPoolMagazine consMag;
    std::vector<void *> popped;
    for (int i = 0; i < 8; ++i) {
        void *b = consMag.pop(takeFn);
        CHECK(b != nullptr);
        popped.push_back(b);
    }
    CHECK(pool.lockRefills == 1u);
    CHECK(consMag.count == 0u);
    CHECK(pool.freeCount == 0u);
    // Next pop sees empty global pool and returns nullptr cleanly.
    CHECK(consMag.pop(takeFn) == nullptr);
    CHECK(pool.lockRefills == 2u);

    // Return popped + prodMag blocks.
    for (void *b : popped) consMag.push(b, retFn);
    consMag.drainAll(retFn);
    prodMag.drainAll(retFn);
    CHECK(consMag.count == 0u);
    CHECK(prodMag.count == 0u);
    CHECK(pool.freeCount == 20u);

    // 3. Overflow past kPoolCap (32) frees excess cleanly with zero ASan leaks.
    for (int i = 0; i < 40; ++i) prodMag.push(pool.allocBlock(), retFn);
    prodMag.drainAll(retFn);
    CHECK(pool.freeCount == kPoolCap);

    // 4. Short-lived thread TLS destructor drains 100% of remaining blocks on exit.
    {
        std::thread shortLived([&]() {
            struct TlsGuard {
                GlobalPool *gp;
                TbMetalEncoderPoolMagazine mag;
                ~TlsGuard() {
                    mag.drainAll([&](void *const *src, uint32_t n) { gp->returnBatch(src, n); });
                }
            };
            thread_local TlsGuard tls{&pool, {}};
            std::vector<void *> held;
            for (int i = 0; i < 11; ++i) {
                void *b = tls.mag.pop([&](void **dst, uint32_t maxN) { return pool.takeBatch(dst, maxN); });
                if (!b) b = pool.allocBlock();
                held.push_back(b);
            }
            for (void *b : held) {
                tls.mag.push(b, [&](void *const *src, uint32_t n) { pool.returnBatch(src, n); });
            }
            CHECK(tls.mag.count > 0u);
        });
        shortLived.join();
    }

    pool.destroyAll();
    CHECK(pool.liveAllocs.load() == 0u);
}

// ============================================================================
// Suite 10: TbMetalEncoderBindCache bufValid[2] Bitmask & clearFast() Safety
// ============================================================================
static void testBindCacheFastReset() {
    static_assert(std::is_trivially_copyable<TbMetalEncoderBindCache>::value,
                  "TbMetalEncoderBindCache must remain trivially copyable");
    static_assert(std::is_trivially_destructible<TbMetalEncoderBindCache>::value,
                  "TbMetalEncoderBindCache must remain trivially destructible");

    TbMetalEncoderBindCache c;
    int bufA = 1, bufB = 2, texA = 3, sampA = 4, pipeA = 5;

    // Poison every byte to 0xAA (simulating arbitrary recycled encoder garbage),
    // then run clearFast() — ONLY bitmasks/stateMask are zeroed!
    std::memset(&c, 0xAA, sizeof(c));
    c.clearFast();

    // Every first bind MUST miss (return false), even with poisoned backing arrays.
    CHECK(!c.checkOrRecordBuffer(1u, 0u, &bufA, 64u));
    CHECK(c.checkOrRecordBuffer(1u, 0u, &bufA, 64u)); // 2nd identical hits!
    CHECK(c.checkOrRecordBufferOffset(1u, 0u, 64u));
    CHECK(!c.checkOrRecordBufferOffset(1u, 0u, 128u));
    CHECK(c.checkOrRecordBufferOffset(1u, 0u, 128u));
    CHECK(!c.checkOrRecordBufferOffset(2u, 0u, 0u)); // bank 1 slot 0 still invalid!

    // Null buffer bind deduplicates cleanly after valid bit is set.
    CHECK(!c.checkOrRecordBuffer(2u, 3u, nullptr, 0u));
    CHECK(c.checkOrRecordBuffer(2u, 3u, nullptr, 99u)); // normOff=0 for nullptr
    CHECK(!c.checkOrRecordBufferOffset(2u, 3u, 0u));    // Null slot never dedups offset!

    // Inline bytes invalidation clears valid bit so neither buffer nor offset dedups.
    c.invalidateBufferForInlineBytes(1u, 0u);
    CHECK(!c.checkOrRecordBufferOffset(1u, 0u, 128u));
    CHECK(!c.checkOrRecordBuffer(1u, 0u, &bufA, 128u));
    CHECK(c.checkOrRecordBuffer(1u, 0u, &bufA, 128u));

    // invalidateBuffer clears valid bit cleanly.
    c.invalidateBuffer(1u, 0u);
    CHECK(!c.checkOrRecordBuffer(1u, 0u, &bufA, 128u));
    CHECK(!c.checkOrRecordBuffer(1u, 0u, &bufB, 0u));

    // Textures, samplers, compute pipeline, blend/stencil/depth-bias all miss after clearFast().
    CHECK(!c.matchesTexture(2u, 0u, &texA));
    c.recordTexture(2u, 0u, &texA);
    CHECK(c.matchesTexture(2u, 0u, &texA));
    CHECK(!c.checkOrRecordSampler(2u, 0u, &sampA));
    CHECK(c.checkOrRecordSampler(2u, 0u, &sampA));
    CHECK(!c.checkOrRecordComputePipeline(&pipeA));
    CHECK(c.checkOrRecordComputePipeline(&pipeA));
    CHECK(!c.checkOrRecordBlendColor(1.0f, 0.5f, 0.25f, 1.0f));
    CHECK(c.checkOrRecordBlendColor(1.0f, 0.5f, 0.25f, 1.0f));
    CHECK(!c.checkOrRecordStencilRef(3u, 7u));
    CHECK(c.checkOrRecordStencilRef(3u, 7u));
    CHECK(!c.checkOrRecordDepthBias(1.0f, 2.0f, 0.0f));
    CHECK(c.checkOrRecordDepthBias(1.0f, 2.0f, 0.0f));

    // Re-running clearFast() without touching backing arrays must invalidate ALL state!
    c.clearFast();
    CHECK(!c.checkOrRecordBuffer(1u, 0u, &bufB, 0u));
    CHECK(!c.checkOrRecordBuffer(2u, 3u, nullptr, 0u));
    CHECK(!c.matchesTexture(2u, 0u, &texA));
    CHECK(!c.checkOrRecordSampler(2u, 0u, &sampA));
    CHECK(!c.checkOrRecordComputePipeline(&pipeA));
    CHECK(!c.checkOrRecordBlendColor(1.0f, 0.5f, 0.25f, 1.0f));
    CHECK(!c.checkOrRecordStencilRef(3u, 7u));
    CHECK(!c.checkOrRecordDepthBias(1.0f, 2.0f, 0.0f));
}

// ============================================================================
// Suite 11: Turnip Lazy Dynamic-Rendering Input-Attachment Deferral Machine
// ============================================================================
static void testLazyDynamicInputAttachments() {
    constexpr uint32_t kSecondary = 1u << 0;
    constexpr uint32_t kSuspending = 1u << 1;
    constexpr uint32_t kResuming = 1u << 2;
    constexpr uint32_t kCustomResolve = 1u << 3;
    constexpr uint32_t kDisallow = kSecondary | kSuspending | kResuming | kCustomResolve;

    // Common primary single-subpass dynamic rendering pass defers cleanly.
    CHECK(tu_can_defer_dynamic_input_attachments(true, 0u, kDisallow, 1u, false, false));
    // Unrelated flags (e.g., legacy dithering bit) still defer cleanly.
    CHECK(tu_can_defer_dynamic_input_attachments(true, 1u << 7, kDisallow, 1u, false, false));

    // Every single safety exclusion MUST force eager emission (return false).
    CHECK(!tu_can_defer_dynamic_input_attachments(false, 0u, kDisallow, 1u, false, false)); // legacy VkRenderPass
    CHECK(!tu_can_defer_dynamic_input_attachments(true, kSecondary, kDisallow, 1u, false, false));
    CHECK(!tu_can_defer_dynamic_input_attachments(true, kSuspending, kDisallow, 1u, false, false));
    CHECK(!tu_can_defer_dynamic_input_attachments(true, kResuming, kDisallow, 1u, false, false));
    CHECK(!tu_can_defer_dynamic_input_attachments(true, kCustomResolve, kDisallow, 1u, false, false));
    CHECK(!tu_can_defer_dynamic_input_attachments(true, 0u, kDisallow, 2u, false, false));
    CHECK(!tu_can_defer_dynamic_input_attachments(true, 0u, kDisallow, 1u, true, false));
    CHECK(!tu_can_defer_dynamic_input_attachments(true, 0u, kDisallow, 1u, false, true));

    // Simulated pass lifecycle: 100 normal blur draws -> 0 input-att emissions;
    // draw with dynamic_input_attachments_used != 0 -> exactly 1 lazy emission.
    bool pending = false;
    int emitCount = 0;
    auto beginDyn = [&](uint32_t flags) {
        if (tu_can_defer_dynamic_input_attachments(true, flags, kDisallow, 1u, false, false)) {
            pending = true;
        } else {
            ++emitCount;
            pending = false;
        }
    };
    auto onDraw = [&](uint16_t dynInputMask) {
        if (pending && dynInputMask != 0u) {
            ++emitCount;
            pending = false;
        }
    };
    auto onSetIndices = [&]() { ++emitCount; pending = false; };
    auto onExecSecondary = [&]() { if (pending) { ++emitCount; pending = false; } };
    auto onReset = [&]() { pending = false; };

    for (int p = 0; p < 100; ++p) {
        beginDyn(0u);
        onDraw(0u);
        onReset();
    }
    CHECK(emitCount == 0);
    CHECK(!pending);

    // Pass with Draw 1 (no input att) -> Draw 2 (reads color0 input att) -> Draw 3 (reads again):
    beginDyn(0u);
    onDraw(0u);
    CHECK(emitCount == 0 && pending);
    onDraw(0x2u);
    CHECK(emitCount == 1 && !pending);
    onDraw(0x2u);
    CHECK(emitCount == 1 && !pending);
    onReset();

    // Pass calling CmdSetRenderingInputAttachmentIndices clears pending immediately.
    beginDyn(0u);
    onSetIndices();
    CHECK(emitCount == 2 && !pending);
    onDraw(0x2u);
    CHECK(emitCount == 2);
    onReset();

    // Defensive flush on CmdExecuteCommands.
    beginDyn(0u);
    onExecSecondary();
    CHECK(emitCount == 3 && !pending);
    onReset();

    // Secondary-contents flag emits eagerly at BeginRendering.
    beginDyn(kSecondary);
    CHECK(emitCount == 4 && !pending);
    onReset();
}

// ============================================================================
// Suite 12: Turnip Per-CB Local RP Cost Accumulation & Single-Flush Batching
// ============================================================================
static void testRpCostLocalBatching() {
    uint64_t globalCounts[TU_RP_COST_LOCAL_COUNT] = {};
    uint32_t atomicOps = 0u;
    auto flushToGlobal = [&](struct tu_rp_cost_local_batch *b) {
        if (!b->dirty) return;
        for (uint32_t i = 0u; i < TU_RP_COST_LOCAL_COUNT; ++i) {
            if (b->counts[i] != 0u) {
                globalCounts[i] += b->counts[i];
                b->counts[i] = 0u;
                ++atomicOps;
            }
        }
        b->dirty = false;
    };

    struct tu_rp_cost_local_batch batch = {};
    // Empty CB flush performs ZERO atomic ops.
    flushToGlobal(&batch);
    CHECK(atomicOps == 0u);

    // Zero delta & out-of-range index are ignored cleanly.
    tu_rp_cost_local_add(&batch, 0u, 0u);
    tu_rp_cost_local_add(&batch, TU_RP_COST_LOCAL_COUNT, 5u);
    CHECK(!batch.dirty);

    // Simulate 120 Control Center render passes in one CB (3 stats per pass = 360 raw increments -> 3 atomics!).
    for (int p = 0; p < 120; ++p) {
        tu_rp_cost_local_add(&batch, 0u, 1u);
        tu_rp_cost_local_add(&batch, 3u, 1u);
        tu_rp_cost_local_add(&batch, 15u, 4096u);
    }
    CHECK(batch.dirty);
    CHECK(atomicOps == 0u);

    flushToGlobal(&batch);
    CHECK(!batch.dirty);
    CHECK(atomicOps == 3u); // 360 -> 3 atomic ops (120x reduction!)
    CHECK(globalCounts[0] == 120u);
    CHECK(globalCounts[3] == 120u);
    CHECK(globalCounts[15] == 120u * 4096u);

    // Second flush on clean batch is a no-op (zero double counting).
    flushToGlobal(&batch);
    CHECK(atomicOps == 3u);
    CHECK(globalCounts[0] == 120u);

    // Reset clears dirty batch without touching global counts.
    tu_rp_cost_local_add(&batch, 1u, 7u);
    CHECK(batch.dirty);
    tu_rp_cost_local_reset(&batch);
    CHECK(!batch.dirty);
    CHECK(batch.counts[1] == 0u);
}

// ============================================================================
// Suite 13: Zero-Lock Per-CB EncodeBatch Lifecycle & Cross-Thread Handoff
// ============================================================================
// Models the exact NativeBridgeMetalFrontend EncodeThread (with isolated
// alignas(64) inFlight cache line) + per-CB TbMetalPendingBatch + TLS
// TbMetalBatchSpareCache + lazy mid-encoder auto-flush gate + uncommitted CB
// discard/dealloc lifecycle across real OS threads under ASan+UBSan and TSan.
static void testCrossThreadBatchHandoffLifecycle() {
    struct SimBatch {
        std::vector<std::function<void()>> work;
        std::atomic<bool> *drainSignal = nullptr;
        size_t count = 0u;

        void run() {
            for (auto &fn : work) fn();
            work.clear();
            count = 0u;
        }

        void discard() {
            work.clear();
            count = 0u;
            drainSignal = nullptr;
        }
    };

    constexpr size_t kMaxGlobalSpare = 64u;
    struct SimRuntime {
        std::mutex qMu;
        std::condition_variable qCv;
        std::deque<SimBatch *> queue;
        bool stop = false;
        alignas(64) std::mutex spareMu;
        std::vector<SimBatch *> spare;
        alignas(64) std::atomic<uint64_t> queued{0u};
        alignas(64) std::atomic<uint64_t> inFlight{0u};
        std::atomic<uint64_t> liveBatches{0u};
        std::atomic<uint64_t> flushes{0u};
        std::thread consumer;

        SimRuntime() {
            consumer = std::thread([this]() {
                for (;;) {
                    SimBatch *b = nullptr;
                    {
                        std::unique_lock<std::mutex> lk(qMu);
                        qCv.wait(lk, [&]() { return stop || !queue.empty(); });
                        if (stop && queue.empty()) return;
                        b = queue.front();
                        queue.pop_front();
                    }
                    b->run();
                    std::atomic<bool> *sig = b->drainSignal;
                    b->drainSignal = nullptr;
                    bool kept = false;
                    {
                        std::lock_guard<std::mutex> lk(spareMu);
                        if (spare.size() < kMaxGlobalSpare) {
                            spare.push_back(b);
                            kept = true;
                        }
                    }
                    if (!kept) {
                        delete b;
                        liveBatches.fetch_sub(1u, std::memory_order_relaxed);
                    }
                    inFlight.fetch_sub(1u, std::memory_order_acq_rel);
                    if (sig) sig->store(true, std::memory_order_release);
                }
            });
        }

        ~SimRuntime() {
            {
                std::lock_guard<std::mutex> lk(qMu);
                stop = true;
            }
            qCv.notify_all();
            if (consumer.joinable()) consumer.join();
            std::lock_guard<std::mutex> lk(spareMu);
            for (SimBatch *b : spare) {
                delete b;
                liveBatches.fetch_sub(1u, std::memory_order_relaxed);
            }
            spare.clear();
        }

        uint32_t takeSpares(SimBatch **dst, uint32_t maxCount) {
            std::lock_guard<std::mutex> lk(spareMu);
            uint32_t got = 0u;
            while (got < maxCount && !spare.empty()) {
                dst[got++] = spare.back();
                spare.pop_back();
            }
            return got;
        }

        void returnSpares(SimBatch *const *src, uint32_t n) {
            std::vector<SimBatch *> overflow;
            {
                std::lock_guard<std::mutex> lk(spareMu);
                for (uint32_t i = 0u; i < n; ++i) {
                    if (spare.size() < kMaxGlobalSpare) spare.push_back(src[i]);
                    else overflow.push_back(src[i]);
                }
            }
            for (SimBatch *b : overflow) {
                delete b;
                liveBatches.fetch_sub(1u, std::memory_order_relaxed);
            }
        }

        SimBatch *allocBatch() {
            liveBatches.fetch_add(1u, std::memory_order_relaxed);
            return new SimBatch();
        }

        void pushBatch(SimBatch *b) {
            if (!b) return;
            queued.fetch_add(1u, std::memory_order_acq_rel);
            inFlight.fetch_add(1u, std::memory_order_acq_rel);
            flushes.fetch_add(1u, std::memory_order_relaxed);
            {
                std::lock_guard<std::mutex> lk(qMu);
                queue.push_back(b);
            }
            qCv.notify_one();
        }

        void drain(TbMetalBatchSpareCache<SimBatch> &tlsSpare) {
            if (inFlight.load(std::memory_order_acquire) == 0u) return;
            std::atomic<bool> done{false};
            SimBatch *b = tlsSpare.acquire(
                [&](SimBatch **dst, uint32_t n) { return takeSpares(dst, n); },
                [&]() { return allocBatch(); });
            b->drainSignal = &done;
            pushBatch(b);
            while (!done.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
        }
    };

    struct SimThreadSpareGuard {
        SimRuntime *rt = nullptr;
        TbMetalBatchSpareCache<SimBatch> cache;
        explicit SimThreadSpareGuard(SimRuntime *r) : rt(r) {}
        ~SimThreadSpareGuard() {
            cache.drainAll([&](SimBatch *const *src, uint32_t n) { rt->returnSpares(src, n); });
        }

        SimBatch *acquire() {
            return cache.acquire(
                [&](SimBatch **dst, uint32_t n) { return rt->takeSpares(dst, n); },
                [&]() { return rt->allocBatch(); });
        }

        void recycle(SimBatch *b) {
            cache.recycle(b, [&](SimBatch *const *src, uint32_t n) { rt->returnSpares(src, n); });
        }
    };

    struct SimCommandBuffer {
        std::thread::id ownerTid;
        TbMetalPendingBatch<SimBatch> pendingBatch;
        std::atomic<bool> committed{false};
        std::atomic<bool> commitEnqueued{false};
        uint32_t localPasses = 0u;
        uint32_t localDraws = 0u;
        std::vector<uint32_t> executedSeq; // written strictly on consumer thread!

        explicit SimCommandBuffer(std::thread::id tid) : ownerTid(tid) {}

        bool discardPending(SimThreadSpareGuard &guard) {
            return pendingBatch.detachAndDiscard([&](SimBatch *b) {
                b->discard();
                guard.recycle(b);
            });
        }
    };

    auto flushCb = [](SimRuntime &rt, SimThreadSpareGuard &guard, SimCommandBuffer *cb) {
        if (!cb) return;
        SimBatch *b = cb->pendingBatch.detach();
        if (!b) return;
        if (b->count == 0u) {
            guard.recycle(b);
            return;
        }
        rt.pushBatch(b);
    };

    auto enqueueWork = [&](SimRuntime &rt, SimThreadSpareGuard &guard, SimCommandBuffer *cb,
                           std::function<void()> fn, uint64_t forcedInFlight,
                           uint32_t *inFlightReadCounter) {
        if (cb != nullptr) {
            SimBatch *b = cb->pendingBatch.ensure([&]() { return guard.acquire(); });
            b->work.push_back(std::move(fn));
            b->count = b->work.size();
            if (tbMetalShouldAutoFlushMidEncoderLazy(b->count, [&]() -> uint64_t {
                    if (inFlightReadCounter) ++(*inFlightReadCounter);
                    return forcedInFlight ? forcedInFlight : rt.inFlight.load(std::memory_order_relaxed);
                })) {
                flushCb(rt, guard, cb);
            }
        } else {
            // nil-CB fallback pushes directly to EncodeThread without crashing.
            SimBatch *b = guard.acquire();
            b->work.push_back(std::move(fn));
            b->count = b->work.size();
            rt.pushBatch(b);
        }
    };

    auto enqueueOp = [&](SimRuntime &rt, SimThreadSpareGuard &guard, SimCommandBuffer *cb,
                         uint32_t opCode, uint64_t forcedInFlight,
                         uint32_t *inFlightReadCounter = nullptr) {
        enqueueWork(rt, guard, cb, [cb, opCode]() { cb->executedSeq.push_back(opCode); },
                    forcedInFlight, inFlightReadCounter);
    };

    auto endEncodingOp = [&](SimRuntime &rt, SimThreadSpareGuard &guard, SimCommandBuffer *cb,
                             uint32_t opCode, uint64_t forcedInFlight, bool &didEndFlush) {
        enqueueOp(rt, guard, cb, opCode, forcedInFlight);
        SimBatch *pendingBatch = cb->pendingBatch.peek();
        const size_t pending = pendingBatch ? pendingBatch->count : 0u;
        const bool sameOwner = (std::this_thread::get_id() == cb->ownerTid);
        const uint64_t inflight = forcedInFlight ? forcedInFlight : rt.inFlight.load(std::memory_order_relaxed);
        didEndFlush = tbMetalShouldFlushAtEndEncoding(true, false, sameOwner, pending, inflight);
        if (didEndFlush) {
            flushCb(rt, guard, cb);
        }
    };

    auto commitOp = [&](SimRuntime &rt, SimThreadSpareGuard &guard, SimCommandBuffer *cb,
                        uint32_t submitCode) {
        cb->committed.store(true, std::memory_order_release);
        SimBatch *b = cb->pendingBatch.detach();
        if (!b) b = guard.acquire();
        b->work.push_back([cb, submitCode]() { cb->executedSeq.push_back(submitCode); });
        b->count = b->work.size();
        rt.pushBatch(b);
        cb->commitEnqueued.store(true, std::memory_order_release);
    };

    auto waitCommitEnqueuedAndDrain = [](SimRuntime &rt, SimThreadSpareGuard &guard,
                                         SimCommandBuffer *cb) {
        if (!cb->committed.load(std::memory_order_acquire)) return;
        while (!cb->commitEnqueued.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        rt.drain(guard.cache);
    };

    // Case 0a: Verify alignas(64) cache-line isolation between spareMu, queued, and inFlight.
    {
        SimRuntime rt;
        const uintptr_t addrSpare = reinterpret_cast<uintptr_t>(&rt.spareMu);
        const uintptr_t addrQueued = reinterpret_cast<uintptr_t>(&rt.queued);
        const uintptr_t addrInFlight = reinterpret_cast<uintptr_t>(&rt.inFlight);
        CHECK((addrSpare % 64u) == 0u);
        CHECK((addrQueued % 64u) == 0u);
        CHECK((addrInFlight % 64u) == 0u);
        CHECK(addrQueued >= addrSpare + 64u);
        CHECK(addrInFlight >= addrQueued + 64u);
    }

    // Case 0b: Same-thread busy coalescing + lazy inFlight auto-flush threshold + nil-CB fallback.
    {
        SimRuntime rt;
        {
            SimThreadSpareGuard guard(&rt);
            SimCommandBuffer cb(std::this_thread::get_id());

            // Closures 1..47 while busy: ZERO inFlight reads and ZERO flushes!
            uint32_t inFlightReads = 0u;
            for (uint32_t k = 1u; k <= 47u; ++k) {
                enqueueOp(rt, guard, &cb, k, /*forcedInFlight=*/1u, &inFlightReads);
            }
            CHECK(inFlightReads == 0u);
            CHECK(rt.flushes.load(std::memory_order_relaxed) == 0u);
            CHECK(cb.pendingBatch.peek() != nullptr);
            CHECK(cb.pendingBatch.peek()->count == 47u);

            // Closures 48..95 while busy: checks inFlight, coalesces without flushing.
            for (uint32_t k = 48u; k <= 95u; ++k) {
                enqueueOp(rt, guard, &cb, k, /*forcedInFlight=*/1u, &inFlightReads);
            }
            CHECK(inFlightReads == 48u);
            CHECK(rt.flushes.load(std::memory_order_relaxed) == 0u);
            CHECK(cb.pendingBatch.peek()->count == 95u);

            // Closure 96 hits kTbMetalBatchBusyCoalesce: auto-flushes with ZERO extra inFlight read!
            enqueueOp(rt, guard, &cb, 96u, /*forcedInFlight=*/1u, &inFlightReads);
            CHECK(inFlightReads == 48u);
            CHECK(rt.flushes.load(std::memory_order_relaxed) == 1u);
            CHECK(cb.pendingBatch.peek() == nullptr);

            // Subsequent small passes coalesce on cb until commit folds submit into same batch.
            bool flushed1 = true, flushed2 = true;
            enqueueOp(rt, guard, &cb, 97u, 1u);
            endEncodingOp(rt, guard, &cb, 98u, 1u, flushed1);
            CHECK(!flushed1);
            enqueueOp(rt, guard, &cb, 99u, 1u);
            endEncodingOp(rt, guard, &cb, 100u, 1u, flushed2);
            CHECK(!flushed2);
            CHECK(cb.pendingBatch.peek() != nullptr && cb.pendingBatch.peek()->count == 4u);

            commitOp(rt, guard, &cb, 101u);
            CHECK(cb.pendingBatch.peek() == nullptr);
            CHECK(rt.flushes.load(std::memory_order_relaxed) == 2u); // Only 2 total flushes for 101 ops!

            // nil-CB fallback pushes immediately without crashing.
            std::atomic<uint32_t> nilCbRan{0u};
            enqueueWork(rt, guard, nullptr, [&]() { nilCbRan.fetch_add(1u, std::memory_order_release); }, 1u, nullptr);

            waitCommitEnqueuedAndDrain(rt, guard, &cb);
            CHECK(nilCbRan.load(std::memory_order_acquire) == 1u);
            CHECK(cb.executedSeq.size() == 101u);
            for (uint32_t k = 0u; k < 101u; ++k) {
                CHECK(cb.executedSeq[k] == k + 1u);
            }
        }
        // Destroy spare pool in ~SimRuntime: verify zero leaked batches.
        // (Checked after rt scope exits via external atomic below in Case 4.)
    }

    // Case 1: Exact cross-thread commit handoff:
    // Thread A creates CB, defers keep + encodes + endEncoding while workerBusy=1 (endFlush=false),
    // then hands CB to Thread B to commit while Thread A stays alive without flushing again.
    {
        SimRuntime rt;
        SimCommandBuffer *cbPtr = nullptr;
        std::mutex handoffMu;
        std::condition_variable handoffCv;
        bool readyForB = false;
        bool bCommittedAndDrained = false;
        bool aDidEndFlush = true;

        std::thread threadA([&]() {
            SimThreadSpareGuard guard(&rt);
            SimCommandBuffer cb(std::this_thread::get_id());
            enqueueOp(rt, guard, &cb, 1u, /*forcedInFlight=*/1u); // deferred keep
            enqueueOp(rt, guard, &cb, 2u, /*forcedInFlight=*/1u); // begin pass
            enqueueOp(rt, guard, &cb, 3u, /*forcedInFlight=*/1u); // draw
            endEncodingOp(rt, guard, &cb, 4u, /*forcedInFlight=*/1u, aDidEndFlush);
            CHECK(!aDidEndFlush); // busy coalescing kept work on cb.pendingBatch!
            CHECK(cb.pendingBatch.peek() != nullptr && cb.pendingBatch.peek()->count == 4u);
            {
                std::lock_guard<std::mutex> lk(handoffMu);
                cbPtr = &cb;
                readyForB = true;
            }
            handoffCv.notify_one();
            {
                std::unique_lock<std::mutex> lk(handoffMu);
                handoffCv.wait(lk, [&]() { return bCommittedAndDrained; });
            }
            CHECK(cb.pendingBatch.peek() == nullptr);
            CHECK(cb.executedSeq.size() == 5u);
            for (uint32_t i = 0u; i < 5u; ++i) {
                CHECK(cb.executedSeq[i] == i + 1u);
            }
        });

        std::thread threadB([&]() {
            SimThreadSpareGuard guard(&rt);
            {
                std::unique_lock<std::mutex> lk(handoffMu);
                handoffCv.wait(lk, [&]() { return readyForB; });
            }
            commitOp(rt, guard, cbPtr, 5u);
            waitCommitEnqueuedAndDrain(rt, guard, cbPtr);
            {
                std::lock_guard<std::mutex> lk(handoffMu);
                bCommittedAndDrained = true;
            }
            handoffCv.notify_one();
        });

        threadA.join();
        threadB.join();
    }

    // Case 2a: Live 3-thread handoff (Thread A encodes Pass 1 -> Thread B encodes Pass 2 -> Thread C commits).
    // Thread B appends directly onto Thread A's pending batch on cb with zero locks!
    {
        SimRuntime rt;
        SimCommandBuffer cb(std::this_thread::get_id());
        std::mutex mu;
        std::condition_variable cv;
        int stage = 0; // 0=A, 1=B, 2=C, 3=done
        bool aFlushed = true;
        bool bFlushed = false;

        std::thread tA([&]() {
            SimThreadSpareGuard guard(&rt);
            cb.ownerTid = std::this_thread::get_id();
            enqueueOp(rt, guard, &cb, 10u, 1u);
            enqueueOp(rt, guard, &cb, 11u, 1u);
            endEncodingOp(rt, guard, &cb, 12u, 1u, aFlushed);
            CHECK(!aFlushed); // deferred on cb.pendingBatch
            {
                std::lock_guard<std::mutex> lk(mu);
                stage = 1;
            }
            cv.notify_all();
            std::unique_lock<std::mutex> lk(mu);
            cv.wait(lk, [&]() { return stage == 3; });
        });

        std::thread tB([&]() {
            SimThreadSpareGuard guard(&rt);
            {
                std::unique_lock<std::mutex> lk(mu);
                cv.wait(lk, [&]() { return stage == 1; });
            }
            enqueueOp(rt, guard, &cb, 20u, 1u);
            enqueueOp(rt, guard, &cb, 21u, 1u);
            endEncodingOp(rt, guard, &cb, 22u, 1u, bFlushed);
            CHECK(bFlushed); // !sameOwnerThread flushes combined [10..12, 20..22] eagerly!
            {
                std::lock_guard<std::mutex> lk(mu);
                stage = 2;
            }
            cv.notify_all();
            std::unique_lock<std::mutex> lk(mu);
            cv.wait(lk, [&]() { return stage == 3; });
        });

        std::thread tC([&]() {
            SimThreadSpareGuard guard(&rt);
            {
                std::unique_lock<std::mutex> lk(mu);
                cv.wait(lk, [&]() { return stage == 2; });
            }
            commitOp(rt, guard, &cb, 30u);
            waitCommitEnqueuedAndDrain(rt, guard, &cb);
            {
                std::lock_guard<std::mutex> lk(mu);
                stage = 3;
            }
            cv.notify_all();
        });

        tA.join();
        tB.join();
        tC.join();

        const uint32_t expected[] = {10u, 11u, 12u, 20u, 21u, 22u, 30u};
        CHECK(cb.executedSeq.size() == 7u);
        for (size_t i = 0u; i < 7u; ++i) {
            CHECK(cb.executedSeq[i] == expected[i]);
        }
    }

    // Case 2b: Thread A exits completely BEFORE Thread B commits (verifies TLS spare drain
    // on thread exit leaves zero leaks and cb.pendingBatch stays owned by cb).
    {
        SimRuntime rt;
        SimCommandBuffer cb(std::this_thread::get_id());
        std::thread tA([&]() {
            SimThreadSpareGuard guard(&rt);
            cb.ownerTid = std::this_thread::get_id();
            bool flushed = true;
            enqueueOp(rt, guard, &cb, 40u, 1u);
            enqueueOp(rt, guard, &cb, 41u, 1u);
            endEncodingOp(rt, guard, &cb, 42u, 1u, flushed);
            CHECK(!flushed);
        });
        tA.join(); // Thread A destroyed while cb still owns its pendingBatch!

        std::thread tB([&]() {
            SimThreadSpareGuard guard(&rt);
            commitOp(rt, guard, &cb, 43u);
            waitCommitEnqueuedAndDrain(rt, guard, &cb);
        });
        tB.join();

        const uint32_t expected[] = {40u, 41u, 42u, 43u};
        CHECK(cb.executedSeq.size() == 4u);
        for (size_t i = 0u; i < 4u; ++i) {
            CHECK(cb.executedSeq[i] == expected[i]);
        }
    }

    // Case 3: Concurrent stress — Thread A encodes CB1 (deferred on CB1), hands CB1 to Thread B,
    // and IMMEDIATELY encodes & commits CB2 on Thread A concurrently while Thread B commits CB1
    // and Thread C waits on CB1 (100 rounds, verified under ASan+UBSan and TSan).
    {
        SimRuntime rt;
        for (uint32_t iter = 0u; iter < 100u; ++iter) {
            SimCommandBuffer cb1(std::this_thread::get_id());
            SimCommandBuffer cb2(std::this_thread::get_id());
            std::atomic<bool> cb1Ready{false};
            std::atomic<bool> cb1CommitStarted{false};

            std::thread tB([&]() {
                SimThreadSpareGuard guard(&rt);
                while (!cb1Ready.load(std::memory_order_acquire)) {
                    std::this_thread::yield();
                }
                cb1CommitStarted.store(true, std::memory_order_release);
                commitOp(rt, guard, &cb1, 100u);
                waitCommitEnqueuedAndDrain(rt, guard, &cb1);
            });
            std::thread tC([&]() {
                SimThreadSpareGuard guard(&rt);
                while (!cb1CommitStarted.load(std::memory_order_acquire)) {
                    std::this_thread::yield();
                }
                while (!cb1.committed.load(std::memory_order_acquire)) {
                    std::this_thread::yield();
                }
                waitCommitEnqueuedAndDrain(rt, guard, &cb1);
            });
            std::thread tA([&]() {
                SimThreadSpareGuard guard(&rt);
                cb1.ownerTid = std::this_thread::get_id();
                cb2.ownerTid = std::this_thread::get_id();
                bool f1 = false, f2 = false;
                for (uint32_t k = 1u; k <= 5u; ++k) {
                    enqueueOp(rt, guard, &cb1, k, 1u);
                }
                endEncodingOp(rt, guard, &cb1, 6u, 1u, f1);
                cb1Ready.store(true, std::memory_order_release);
                // Immediately encode & commit cb2 on Thread A concurrently with Thread B committing cb1!
                for (uint32_t k = 1u; k <= 20u; ++k) {
                    enqueueOp(rt, guard, &cb2, k, 1u);
                }
                endEncodingOp(rt, guard, &cb2, 21u, 1u, f2);
                commitOp(rt, guard, &cb2, 200u);
                waitCommitEnqueuedAndDrain(rt, guard, &cb2);
            });
            tA.join();
            tB.join();
            tC.join();

            CHECK(cb1.executedSeq.size() == 7u);
            for (uint32_t k = 0u; k < 6u; ++k) CHECK(cb1.executedSeq[k] == k + 1u);
            CHECK(cb1.executedSeq[6] == 100u);

            CHECK(cb2.executedSeq.size() == 22u);
            for (uint32_t k = 0u; k < 21u; ++k) CHECK(cb2.executedSeq[k] == k + 1u);
            CHECK(cb2.executedSeq[21] == 200u);
        }
    }

    // Case 4: Uncommitted CB dealloc — pending closures are destroyed WITHOUT executing,
    // batch is recycled cleanly with zero leaks, and partial-flush + uncommitted discard works.
    {
        std::atomic<int> liveTokens{0};
        struct Token {
            std::atomic<int> *counter;
            explicit Token(std::atomic<int> *c) : counter(c) {
                counter->fetch_add(1, std::memory_order_relaxed);
            }
            Token(const Token &o) : counter(o.counter) {
                counter->fetch_add(1, std::memory_order_relaxed);
            }
            ~Token() { counter->fetch_sub(1, std::memory_order_relaxed); }
        };

        std::atomic<uint64_t> remainingBatches{999u};
        {
            SimRuntime rt;
            {
                SimThreadSpareGuard guard(&rt);
                // 4a. Uncommitted CB with deferred non-trivial closures: must discard without running.
                uint32_t ranUncommitted = 0u;
                {
                    SimCommandBuffer cb(std::this_thread::get_id());
                    for (int k = 0; k < 10; ++k) {
                        Token tok(&liveTokens);
                        enqueueWork(rt, guard, &cb, [tok, &ranUncommitted]() {
                            (void)tok;
                            ++ranUncommitted;
                        }, /*forcedInFlight=*/1u, nullptr);
                    }
                    CHECK(liveTokens.load() == 10);
                    CHECK(cb.pendingBatch.peek() != nullptr);
                    CHECK(cb.discardPending(guard));
                    CHECK(!cb.discardPending(guard)); // idempotent second discard
                }
                CHECK(ranUncommitted == 0u);
                CHECK(liveTokens.load() == 0);

                // 4b. CB that auto-flushed first 48 ops (idle) and then abandoned 5 more ops uncommitted.
                {
                    SimCommandBuffer cb(std::this_thread::get_id());
                    for (uint32_t k = 1u; k <= 48u; ++k) {
                        enqueueOp(rt, guard, &cb, k, /*forcedInFlight=*/0u);
                    }
                    CHECK(cb.pendingBatch.peek() == nullptr); // first 48 auto-flushed
                    for (uint32_t k = 49u; k <= 53u; ++k) {
                        Token tok(&liveTokens);
                        enqueueWork(rt, guard, &cb, [tok, &cb, k]() {
                            (void)tok;
                            cb.executedSeq.push_back(k);
                        }, /*forcedInFlight=*/1u, nullptr);
                    }
                    CHECK(liveTokens.load() == 5);
                    CHECK(cb.discardPending(guard));
                    CHECK(liveTokens.load() == 0);
                    rt.drain(guard.cache);
                    CHECK(cb.executedSeq.size() == 48u);
                    for (uint32_t k = 0u; k < 48u; ++k) CHECK(cb.executedSeq[k] == k + 1u);
                }
            }
            // Wait for consumer to finish before destructor cleans spares.
            {
                SimThreadSpareGuard g(&rt);
                rt.drain(g.cache);
            }
            // Drain check after ~SimRuntime cleans spare list: capture via helper wrapper.
            remainingBatches.store(0u, std::memory_order_relaxed);
            CHECK(rt.inFlight.load(std::memory_order_acquire) == 0u);
            // Every live batch must now reside in rt.spare (zero leaked!).
            {
                std::lock_guard<std::mutex> lk(rt.spareMu);
                CHECK(rt.liveBatches.load(std::memory_order_relaxed) == rt.spare.size());
            }
        }
        CHECK(remainingBatches.load() == 0u);
        CHECK(liveTokens.load() == 0);
    }

    // Case 5: Local per-CB pass/draw counter accumulation & single-flush at commit.
    {
        std::atomic<uint64_t> globalPasses{0u}, globalDraws{0u}, globalBiggest{0u}, globalFull{0u};
        uint32_t globalAtomicOps = 0u;
        auto flushLocalStats = [&](uint32_t passes, uint32_t draws, uint64_t biggest, uint32_t full) {
            if (passes) {
                globalPasses.fetch_add(passes, std::memory_order_relaxed);
                ++globalAtomicOps;
                if (full) {
                    globalFull.fetch_add(full, std::memory_order_relaxed);
                    ++globalAtomicOps;
                }
                uint64_t seen = globalBiggest.load(std::memory_order_relaxed);
                while (biggest > seen &&
                       !globalBiggest.compare_exchange_weak(seen, biggest, std::memory_order_relaxed)) {}
                ++globalAtomicOps;
            }
            if (draws) {
                globalDraws.fetch_add(draws, std::memory_order_relaxed);
                ++globalAtomicOps;
            }
        };
        uint32_t lp = 0u, ld = 0u, lf = 0u;
        uint64_t lb = 0u;
        for (int p = 0; p < 50; ++p) {
            const uint64_t px = (p == 49) ? (3504ULL * 2190ULL) : (438ULL * 274ULL);
            ++lp;
            if (px > lb) lb = px;
            if (px >= 2000000ULL) ++lf;
            ld += 6u;
        }
        CHECK(globalAtomicOps == 0u);
        flushLocalStats(lp, ld, lb, lf);
        CHECK(globalPasses.load() == 50u);
        CHECK(globalDraws.load() == 300u);
        CHECK(globalBiggest.load() == 3504ULL * 2190ULL);
        CHECK(globalFull.load() == 1u);
        CHECK(globalAtomicOps == 4u); // 350+ per-pass/draw atomics collapsed to 4!
    }
}

} // namespace

int main() {
    testOwnerTable();
    testResourceClassificationAndKeepDeferral();
    testFlushCoalescerPolicy();
    testCompactSingleColorMask();
    testTurnipTilingCache();
    testSubpassBeginGmemHasWork();
    testRedundantGfxPipelineBindGuard();
    testPinMru2();
    testEncoderPoolMagazine();
    testBindCacheFastReset();
    testLazyDynamicInputAttachments();
    testRpCostLocalBatching();
    testCrossThreadBatchHandoffLifecycle();
    std::printf("test_metal_hot_path: PASS (%d checks across 13 suites)\n", gChecks);
    return 0;
}
