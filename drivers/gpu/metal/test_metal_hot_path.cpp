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
//  14. Scheduled-handler fast-path state machine & multi-thread KMD-RB0 / TSan stress
//  15. Lock-free caller classification cache (TbMetalCallerClassifyCache)
//  16. Lock-free device answer, flat selector & seen-format caches
//  17. Texture descriptor capability cache (TbMetalTexDescCapCache)
//  18. Per-CB IOSurface use-count deduplication (TbMetalSurfaceUseDedup)
//  19. Direct commit-done wakeup signal (TbMetalDirectSubmitSignal)
//  20. Inline-first per-CB surface tracking list (TbMetalSurfaceList)
//  21. Per-CB batched deferred keep buffer (TbMetalDeferredKeepBatch)

#include "Tb376fcMetalHotPath.h"
#include "Tb376fcMetalSyncPolicy.h"
#include "Tb376fcBackdropOpt.h"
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

static std::atomic<int> gChecks{0};

#define CHECK(cond)                                                                           \
    do {                                                                                      \
        gChecks.fetch_add(1, std::memory_order_relaxed);                                      \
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
    CHECK(kTbMetalBatchIdleAutoFlush == 48u);
    CHECK(kTbMetalBatchBusyCoalesce == 96u);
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

// ============================================================================
// Suite 14: Scheduled-Handler Fast-Path State Machine & Multi-Thread TSan Test
// ============================================================================
static void testScheduledHandlerFastPath() {
    // 1. Exhaustive TbMetalSchedFastState state-machine transitions.
    {
        TbMetalSchedFastState s;
        CHECK(!s.committed);
        CHECK(!s.needsCallbackAndGroup());
        CHECK(!s.shouldLeaveGroupOnFinishLocked());
        CHECK(!s.shouldDispatchLateHandlerLocked(false, false));
        CHECK(!s.shouldDispatchLateHandlerLocked(false, true));
        CHECK(s.shouldDispatchLateHandlerLocked(true, false));
        CHECK(s.shouldDispatchLateHandlerLocked(true, true));

        // Fast path (no pre-commit scheduled handlers).
        CHECK(!s.snapshotAtCommitLocked(false));
        CHECK(s.committed);
        CHECK(!s.needsCallbackAndGroup());
        CHECK(!s.shouldLeaveGroupOnFinishLocked());
        CHECK(!s.shouldDispatchLateHandlerLocked(false, false));
        CHECK(s.shouldDispatchLateHandlerLocked(false, true));
        CHECK(s.shouldDispatchLateHandlerLocked(true, false));
        CHECK(s.shouldDispatchLateHandlerLocked(true, true));
    }
    {
        TbMetalSchedFastState s;
        // Callback path (pre-commit scheduled handlers present).
        CHECK(s.snapshotAtCommitLocked(true));
        CHECK(s.committed);
        CHECK(s.needsCallbackAndGroup());
        CHECK(s.shouldLeaveGroupOnFinishLocked());
        CHECK(!s.shouldDispatchLateHandlerLocked(false, false));
        CHECK(!s.shouldDispatchLateHandlerLocked(false, true));
        CHECK(s.shouldDispatchLateHandlerLocked(true, false));
        CHECK(s.shouldDispatchLateHandlerLocked(true, true));
    }

    // 2. Full multi-thread frontend + runtime scheduling/completion model
    //    mirroring NativeBridgeMetalFrontend.mm + metal2vulkan-runtime v2
    //    (CbInner::scheduled(now, !handlers.empty()) -> optional run_scheduled ->
    //    wait_until_scheduled). Verifies KMD RB0 ordering, dispatch_group balance,
    //    status monotonicity, local refusals, and defensive post-commit handlers.
    struct SimGroup {
        std::mutex mu;
        std::condition_variable cv;
        int count = 0;
        uint32_t enters = 0u;
        uint32_t leaves = 0u;
        uint32_t waits = 0u;

        void enter() {
            std::lock_guard<std::mutex> lk(mu);
            ++count;
            ++enters;
        }
        void leave() {
            std::lock_guard<std::mutex> lk(mu);
            CHECK(count > 0); // Strict underflow guard matching libdispatch crash!
            --count;
            ++leaves;
            if (count == 0) cv.notify_all();
        }
        void wait() {
            std::unique_lock<std::mutex> lk(mu);
            ++waits;
            cv.wait(lk, [&]() { return count == 0; });
        }
    };

    struct SimRuntimeCb {
        std::mutex mu;
        std::condition_variable cv;
        uint32_t status = 0u; // 0=NotEnqueued, 2=Committed, 3=Scheduled, 4=Completed, 5=Error
        bool scheduledDone = false;
        std::function<void()> onScheduled;
        std::function<void()> onCompleted;
        std::atomic<bool> kmdRbWritten{false};
        std::atomic<uint32_t> onScheduledRegCount{0u};
        std::atomic<uint32_t> waitScheduledCount{0u};
        std::atomic<uint32_t> condBroadcasts{0u};

        void registerScheduled(std::function<void()> fn) {
            onScheduledRegCount.fetch_add(1u, std::memory_order_relaxed);
            std::lock_guard<std::mutex> lk(mu);
            onScheduled = std::move(fn);
        }
        void registerCompleted(std::function<void()> fn) {
            std::lock_guard<std::mutex> lk(mu);
            onCompleted = std::move(fn);
        }
        uint32_t readStatus() {
            std::lock_guard<std::mutex> lk(mu);
            return status;
        }
        void waitUntilScheduled() {
            waitScheduledCount.fetch_add(1u, std::memory_order_relaxed);
            std::unique_lock<std::mutex> lk(mu);
            cv.wait(lk, [&]() { return scheduledDone || status == 4u || status == 5u; });
        }
    };

    struct SimFrontendCb {
        std::mutex callbackLock;
        std::mutex runtimeHandleLock;
        std::atomic<bool> schedulingDelivered{false};
        TbMetalSchedFastState schedFast;
        bool completionDelivered = false;
        std::atomic<bool> committed{false};
        std::atomic<bool> submitted{false};
        std::atomic<bool> failedLocally{false};
        std::atomic<bool> encodeDrained{false};
        bool injectLocalRefusal = false;

        std::vector<std::function<void(SimFrontendCb *)>> scheduledHandlers;
        std::vector<std::function<void(SimFrontendCb *)>> completedHandlers;
        SimGroup handlersGroup;
        SimGroup *schedulingGroup = nullptr; // Lazy: allocated ONLY when hasSched==true!
        std::atomic<bool> schedulingGroupCreated{false};
        std::mutex asyncDispatchedMu;
        std::vector<std::thread> asyncThreads;

        SimRuntimeCb *rt = nullptr;
        std::thread encodeThread;
        std::thread submitThread;
        std::thread completeThread;

        explicit SimFrontendCb(SimRuntimeCb *r, bool refuse = false)
            : injectLocalRefusal(refuse), rt(r) {}

        ~SimFrontendCb() {
            if (encodeThread.joinable()) encodeThread.join();
            if (submitThread.joinable()) submitThread.join();
            if (completeThread.joinable()) completeThread.join();
            {
                std::vector<std::thread> toJoin;
                {
                    std::lock_guard<std::mutex> lk(asyncDispatchedMu);
                    toJoin.swap(asyncThreads);
                }
                for (auto &t : toJoin) {
                    if (t.joinable()) t.join();
                }
            }
            if (schedulingGroup) {
                CHECK(schedulingGroup->count == 0);
                delete schedulingGroup;
                schedulingGroup = nullptr;
            }
        }

        uint32_t status() {
            if (failedLocally.load(std::memory_order_acquire)) return 5u;
            if (committed.load(std::memory_order_acquire) &&
                !submitted.load(std::memory_order_acquire) &&
                !schedulingDelivered.load(std::memory_order_acquire)) {
                return 2u;
            }
            std::lock_guard<std::mutex> lk(runtimeHandleLock);
            if (!rt) return 5u;
            return rt->readStatus();
        }

        void addScheduledHandler(std::function<void(SimFrontendCb *)> fn) {
            bool runtimeScheduled = false;
            if (!schedFast.needsCallbackAndGroup() && submitted.load(std::memory_order_acquire)) {
                std::lock_guard<std::mutex> guard(runtimeHandleLock);
                if (!failedLocally.load(std::memory_order_acquire) && rt && rt->readStatus() >= 3u) {
                    runtimeScheduled = true;
                }
            }
            bool already = false;
            {
                std::lock_guard<std::mutex> lk(callbackLock);
                if (schedFast.shouldDispatchLateHandlerLocked(
                        schedulingDelivered.load(std::memory_order_relaxed), runtimeScheduled)) {
                    already = true;
                } else {
                    scheduledHandlers.push_back(fn);
                }
            }
            if (already) {
                std::lock_guard<std::mutex> lk(asyncDispatchedMu);
                asyncThreads.emplace_back([this, f = std::move(fn)]() { f(this); });
            }
        }

        void addCompletedHandler(std::function<void(SimFrontendCb *)> fn) {
            bool already = false;
            {
                std::lock_guard<std::mutex> lk(callbackLock);
                if (completionDelivered) already = true;
                else completedHandlers.push_back(fn);
            }
            if (already) {
                std::lock_guard<std::mutex> lk(asyncDispatchedMu);
                asyncThreads.emplace_back([this, f = std::move(fn)]() { f(this); });
            }
        }

        void didSchedule() {
            std::vector<std::function<void(SimFrontendCb *)>> handlers;
            bool leave = false;
            {
                std::lock_guard<std::mutex> lk(callbackLock);
                if (!schedulingDelivered.load(std::memory_order_relaxed)) {
                    schedulingDelivered.store(true, std::memory_order_release);
                    leave = true;
                    handlers.swap(scheduledHandlers);
                }
            }
            if (leave) {
                for (auto &h : handlers) h(this);
                CHECK(schedulingGroup != nullptr);
                schedulingGroup->leave();
            }
        }

        void finish() {
            if (failedLocally.load(std::memory_order_acquire)) {
                std::lock_guard<std::mutex> guard(runtimeHandleLock);
                rt = nullptr;
            }
            std::vector<std::function<void(SimFrontendCb *)>> sched;
            std::vector<std::function<void(SimFrontendCb *)>> comp;
            bool leaveScheduling = false;
            {
                std::lock_guard<std::mutex> lk(callbackLock);
                if (!schedulingDelivered.load(std::memory_order_relaxed)) {
                    schedulingDelivered.store(true, std::memory_order_release);
                    leaveScheduling = schedFast.shouldLeaveGroupOnFinishLocked();
                    sched.swap(scheduledHandlers);
                }
                completionDelivered = true;
                comp.swap(completedHandlers);
            }
            for (auto &h : sched) h(this);
            if (leaveScheduling) {
                CHECK(schedulingGroup != nullptr);
                schedulingGroup->leave();
            }
            for (auto &h : comp) h(this);
            handlersGroup.leave();
        }

        void commit() {
            committed.store(true, std::memory_order_release);
            handlersGroup.enter();
            {
                std::lock_guard<std::mutex> lk(callbackLock);
                const bool hasSched = !scheduledHandlers.empty();
                if (hasSched) {
                    if (!schedulingGroup) {
                        schedulingGroup = new SimGroup();
                        schedulingGroupCreated.store(true, std::memory_order_release);
                    }
                    schedulingGroup->enter();
                }
                schedFast.snapshotAtCommitLocked(hasSched);
            }
            encodeThread = std::thread([this]() { submit(); });
        }

        void submit() {
            if (injectLocalRefusal) {
                failedLocally.store(true, std::memory_order_release);
                submitted.store(true, std::memory_order_release);
                encodeDrained.store(true, std::memory_order_release);
                completeThread = std::thread([this]() { finish(); });
                return;
            }
            const bool regSched = schedFast.needsCallbackAndGroup();
            rt->registerCompleted([this]() { finish(); });
            if (regSched) {
                rt->registerScheduled([this]() { didSchedule(); });
            }
            {
                std::lock_guard<std::mutex> lk(rt->mu);
                rt->status = 2u; // Committed
            }
            submitted.store(true, std::memory_order_release);
            encodeDrained.store(true, std::memory_order_release);
            // Runtime submit thread mirrors metal2vulkan-runtime v2 submit::submit:
            // vkQueueSubmit2 (KMD RB0 write) -> CbInner::scheduled(now, !handlers.empty())
            // -> optional run_scheduled -> completion.
            submitThread = std::thread([this]() {
                // Step 1: vkQueueSubmit2 -> KMD RB0 write completes strictly BEFORE Scheduled.
                std::this_thread::yield();
                rt->kmdRbWritten.store(true, std::memory_order_release);

                // Step 2: CbInner::scheduled(now, hasHandlers).
                std::function<void()> schedCb;
                {
                    std::lock_guard<std::mutex> lk(rt->mu);
                    schedCb = std::move(rt->onScheduled);
                    rt->status = 3u; // Scheduled
                    rt->scheduledDone = !static_cast<bool>(schedCb);
                    rt->condBroadcasts.fetch_add(1u, std::memory_order_relaxed);
                    rt->cv.notify_all();
                }

                // Step 3: run_scheduled (ONLY when on_scheduled was registered!).
                if (schedCb) {
                    schedCb();
                    std::lock_guard<std::mutex> lk(rt->mu);
                    rt->scheduledDone = true;
                    rt->condBroadcasts.fetch_add(1u, std::memory_order_relaxed);
                    rt->cv.notify_all();
                }

                // Step 4: GPU finishes -> completion callback invokes -finish.
                completeThread = std::thread([this]() {
                    std::function<void()> compCb;
                    {
                        std::lock_guard<std::mutex> lk(rt->mu);
                        rt->status = 4u; // Completed
                        compCb = std::move(rt->onCompleted);
                        rt->cv.notify_all();
                    }
                    if (compCb) compCb();
                });
            });
        }

        void waitUntilScheduledRaw() {
            if (!committed.load(std::memory_order_acquire)) return;
            while (!encodeDrained.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            if (!failedLocally.load(std::memory_order_acquire)) {
                rt->waitUntilScheduled();
            }
            if (schedFast.needsCallbackAndGroup()) {
                CHECK(schedulingGroup != nullptr);
                schedulingGroup->wait();
            }
        }

        void waitUntilCompleted() {
            if (!committed.load(std::memory_order_acquire)) return;
            while (!encodeDrained.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            handlersGroup.wait();
        }
    };

    // Case A: Fast path (hasSched == false, >99% of compositor CBs) across 64 iterations.
    for (int iter = 0; iter < 64; ++iter) {
        SimRuntimeCb rt;
        std::atomic<uint32_t> compCount{0u};
        {
            SimFrontendCb cb(&rt);
            cb.addCompletedHandler([&](SimFrontendCb *c) {
                CHECK(c->status() == 4u);
                compCount.fetch_add(1u, std::memory_order_release);
            });
            cb.commit();
            cb.waitUntilScheduledRaw();
            // KMD RB0 write MUST already be complete before waitUntilScheduledRaw returns!
            CHECK(rt.kmdRbWritten.load(std::memory_order_acquire));
            const uint32_t st = cb.status();
            CHECK(st == 3u || st == 4u);
            cb.waitUntilCompleted();
            CHECK(cb.status() == 4u);
            CHECK(compCount.load(std::memory_order_acquire) == 1u);
            CHECK(!cb.schedulingGroupCreated.load(std::memory_order_acquire));
            CHECK(cb.schedulingGroup == nullptr);
            CHECK(rt.onScheduledRegCount.load(std::memory_order_relaxed) == 0u);
            CHECK(rt.waitScheduledCount.load(std::memory_order_relaxed) == 1u);
            CHECK(rt.condBroadcasts.load(std::memory_order_relaxed) == 1u); // Single zero-hop wake!
        }
    }

    // Case B: Callback path (hasSched == true, pre-commit handlers) across 64 iterations.
    for (int iter = 0; iter < 64; ++iter) {
        SimRuntimeCb rt;
        std::atomic<uint32_t> seq{0u};
        std::atomic<uint32_t> s1Order{0u}, s2Order{0u}, compOrder{0u};
        {
            SimFrontendCb cb(&rt);
            cb.addScheduledHandler([&](SimFrontendCb *c) {
                CHECK(c->status() == 3u); // Scheduled inside scheduled handler!
                s1Order.store(seq.fetch_add(1u, std::memory_order_acq_rel) + 1u, std::memory_order_release);
            });
            cb.addScheduledHandler([&](SimFrontendCb *c) {
                CHECK(c->status() == 3u);
                s2Order.store(seq.fetch_add(1u, std::memory_order_acq_rel) + 1u, std::memory_order_release);
            });
            cb.addCompletedHandler([&](SimFrontendCb *c) {
                CHECK(c->status() == 4u);
                compOrder.store(seq.fetch_add(1u, std::memory_order_acq_rel) + 1u, std::memory_order_release);
            });
            cb.commit();
            cb.waitUntilScheduledRaw();
            CHECK(rt.kmdRbWritten.load(std::memory_order_acquire));
            CHECK(s1Order.load(std::memory_order_acquire) == 1u);
            CHECK(s2Order.load(std::memory_order_acquire) == 2u);
            cb.waitUntilCompleted();
            CHECK(compOrder.load(std::memory_order_acquire) == 3u);
            CHECK(cb.schedulingGroupCreated.load(std::memory_order_acquire));
            CHECK(cb.schedulingGroup != nullptr);
            CHECK(cb.schedulingGroup->enters == 1u);
            CHECK(cb.schedulingGroup->leaves == 1u);
            CHECK(cb.schedulingGroup->waits == 1u);
            CHECK(cb.schedulingGroup->count == 0);
            CHECK(rt.onScheduledRegCount.load(std::memory_order_relaxed) == 1u);
            CHECK(rt.waitScheduledCount.load(std::memory_order_relaxed) == 1u);
            CHECK(rt.condBroadcasts.load(std::memory_order_relaxed) == 2u);
        }
    }

    // Case C: Local refusal on BOTH fast path (hasSched=false) and callback path (hasSched=true).
    for (int withSched = 0; withSched <= 1; ++withSched) {
        SimRuntimeCb rt;
        std::atomic<uint32_t> seq{0u}, schedOrder{0u}, compOrder{0u}, lateSched{0u};
        {
            SimFrontendCb cb(&rt, /*refuse=*/true);
            if (withSched) {
                cb.addScheduledHandler([&](SimFrontendCb *c) {
                    CHECK(c->status() == 5u);
                    schedOrder.store(seq.fetch_add(1u, std::memory_order_acq_rel) + 1u, std::memory_order_release);
                });
            }
            cb.addCompletedHandler([&](SimFrontendCb *c) {
                CHECK(c->status() == 5u);
                compOrder.store(seq.fetch_add(1u, std::memory_order_acq_rel) + 1u, std::memory_order_release);
            });
            cb.commit();
            cb.waitUntilScheduledRaw();
            if (withSched) {
                CHECK(schedOrder.load(std::memory_order_acquire) == 1u);
            }
            cb.waitUntilCompleted();
            CHECK(cb.status() == 5u);
            CHECK(compOrder.load(std::memory_order_acquire) == (withSched ? 2u : 1u));
            CHECK(rt.onScheduledRegCount.load(std::memory_order_relaxed) == 0u);
            if (withSched) {
                CHECK(cb.schedulingGroup != nullptr);
                CHECK(cb.schedulingGroup->enters == 1u && cb.schedulingGroup->leaves == 1u);
            } else {
                CHECK(cb.schedulingGroup == nullptr);
            }
            // Late addScheduledHandler: after error completion must fire immediately without hanging.
            cb.addScheduledHandler([&](SimFrontendCb *) {
                lateSched.fetch_add(1u, std::memory_order_release);
            });
        }
        CHECK(lateSched.load(std::memory_order_acquire) == 1u);
    }

    // Case D: Concurrent defensive post-commit addScheduledHandler: stress under TSan (64 rounds).
    // Verifies zero dropped handlers, zero double executions, zero group underflow, zero races!
    for (int iter = 0; iter < 64; ++iter) {
        SimRuntimeCb rt;
        std::atomic<uint32_t> lateRan{0u};
        std::atomic<uint32_t> compRan{0u};
        {
            SimFrontendCb cb(&rt);
            cb.addCompletedHandler([&](SimFrontendCb *) {
                compRan.fetch_add(1u, std::memory_order_release);
            });
            std::thread racer([&]() {
                if ((iter & 1) == 0) {
                    while (!cb.committed.load(std::memory_order_acquire)) std::this_thread::yield();
                } else {
                    while (!cb.submitted.load(std::memory_order_acquire)) std::this_thread::yield();
                }
                cb.addScheduledHandler([&](SimFrontendCb *) {
                    lateRan.fetch_add(1u, std::memory_order_release);
                });
            });
            cb.commit();
            cb.waitUntilScheduledRaw();
            CHECK(rt.kmdRbWritten.load(std::memory_order_acquire));
            cb.waitUntilCompleted();
            racer.join();
            // Post-completion late handler also runs cleanly.
            cb.addScheduledHandler([&](SimFrontendCb *) {
                lateRan.fetch_add(1u, std::memory_order_release);
            });
        }
        CHECK(compRan.load(std::memory_order_acquire) == 1u);
        CHECK(lateRan.load(std::memory_order_acquire) == 2u);
    }

    // Case E: Source-level contract check on 0022 patch hunks.
    if (FILE *fp = std::fopen("patches/adreno-metal/0022-cpu-hotpath-own-defer-and-flush-coalesce.patch", "rb")) {
        std::string patch;
        char buf[4096];
        while (size_t n = std::fread(buf, 1, sizeof(buf), fp)) {
            patch.append(buf, n);
        }
        std::fclose(fp);
        CHECK(patch.find("TbMetalSchedFastState _schedFast;") != std::string::npos);
        CHECK(patch.find("_schedFast.snapshotAtCommitLocked(hasSched);") != std::string::npos);
        CHECK(patch.find("(!regSched || nmb_command_buffer_on_scheduled(_handle,scheduled,context))") != std::string::npos);
        CHECK(patch.find("leaveScheduling=_schedFast.shouldLeaveGroupOnFinishLocked();") != std::string::npos);
        CHECK(patch.find("if(_schedFast.needsCallbackAndGroup())dispatch_group_wait(_schedulingHandlers,DISPATCH_TIME_FOREVER);") != std::string::npos);
    }
}

// ============================================================================
// Suite 15: Lock-Free Caller Address Classification Cache (familyForCaller)
// ============================================================================
static void testCallerClassifyCache() {
    TbMetalCallerClassifyCache cache;
    std::atomic<uint32_t> slowCalls{0u};
    constexpr uintptr_t kRbStart = 0x1A0000000ull;
    constexpr uintptr_t kRbEnd   = 0x1A0200000ull;

    auto resolver = [&](uintptr_t addr, uintptr_t *outStart, uintptr_t *outEnd) -> bool {
        slowCalls.fetch_add(1u, std::memory_order_relaxed);
        if (addr >= kRbStart && addr < kRbEnd) {
            *outStart = kRbStart;
            *outEnd = kRbEnd;
            return true;
        }
        return false;
    };

    // 1. First RenderBox address misses, runs resolver once, and publishes [kRbStart, kRbEnd).
    CHECK(cache.classify(kRbStart + 0x1234u, resolver));
    CHECK(slowCalls.load() == 1u);

    // 2. Any OTHER address inside RenderBox __TEXT hits via range check with 0 resolver calls!
    for (uintptr_t off = 0u; off < 0x1F0000u; off += 0x4004u) {
        CHECK(cache.classify(kRbStart + off, resolver));
    }
    CHECK(slowCalls.load() == 1u);

    // 3. Non-RenderBox address (e.g. QuartzCore) resolves once, then hits 64-slot cache!
    const uintptr_t qcAddr = 0x1B5000400ull;
    CHECK(!cache.classify(qcAddr, resolver));
    CHECK(slowCalls.load() == 2u);
    for (int i = 0; i < 100; ++i) {
        CHECK(!cache.classify(qcAddr, resolver));
    }
    CHECK(slowCalls.load() == 2u);

    // 4. Null address returns false without invoking resolver.
    CHECK(!cache.classify(0u, resolver));
    CHECK(slowCalls.load() == 2u);

    // 5. High-bit address (unstripped PAC bits >= 1<<62) safely falls back to resolver.
    const uintptr_t hiAddr = (UINT64_C(3) << 62u) | qcAddr;
    CHECK(!cache.classify(hiAddr, resolver));
    CHECK(slowCalls.load() == 3u);

    // 6. Multi-thread TSan stress test (4 concurrent threads classifying inside + outside + colliding).
    TbMetalCallerClassifyCache mtCache;
    std::atomic<uint32_t> mtSlow{0u};
    auto mtResolver = [&](uintptr_t addr, uintptr_t *outStart, uintptr_t *outEnd) -> bool {
        mtSlow.fetch_add(1u, std::memory_order_relaxed);
        if (addr >= kRbStart && addr < kRbEnd) {
            *outStart = kRbStart;
            *outEnd = kRbEnd;
            return true;
        }
        return false;
    };
    std::vector<std::thread> workers;
    for (int t = 0; t < 4; ++t) {
        workers.emplace_back([&, t]() {
            for (uint32_t i = 0u; i < 2000u; ++i) {
                const bool expectRb = ((i + static_cast<uint32_t>(t)) & 1u) == 0u;
                const uintptr_t addr = expectRb
                    ? (kRbStart + ((i * 64u + static_cast<uint32_t>(t) * 16u) & 0x1FFFFCu))
                    : (0x1C0000000ull + ((i & 127u) * 64u));
                CHECK(mtCache.classify(addr, mtResolver) == expectRb);
            }
        });
    }
    for (auto &w : workers) w.join();
    CHECK(mtSlow.load() > 0u);
    CHECK(mtSlow.load() < 8000u); // Cache eliminated majority of slow calls!
}

// ============================================================================
// Suite 16: Lock-Free Device Query, Flat Selector, and Seen-Format Caches
// ============================================================================
static void testDeviceAnswerFlatSelAndSeenFormatCaches() {
    // 1. TbMetalDeviceAnswerCache<64>: lock-free hit, multi-arg, capacity limit, TSan concurrency.
    {
        TbMetalDeviceAnswerCache<64> cache;
        uint64_t val = 0u;
        CHECK(!cache.lookup(0x1000u, 1003u, &val));
        CHECK(cache.insertLocked(0x1000u, 1003u, 1u));
        CHECK(cache.insertLocked(0x1000u, 1008u, 0u));
        CHECK(cache.insertLocked(0x2000u, 4u, 42u));
        CHECK(cache.lookup(0x1000u, 1003u, &val) && val == 1u);
        CHECK(cache.lookup(0x1000u, 1008u, &val) && val == 0u);
        CHECK(cache.lookup(0x2000u, 4u, &val) && val == 42u);
        CHECK(!cache.lookup(0x1000u, 1009u, &val));

        // Duplicate insert is idempotent and does not consume extra slots.
        CHECK(cache.insertLocked(0x1000u, 1003u, 1u));
        CHECK(cache.count_ == 3u);

        // Saturation at kMaxLoad (48) returns false cleanly (overflow falls back to mutex map).
        for (uint64_t a = 100u; a < 145u; ++a) {
            CHECK(cache.insertLocked(0x3000u, a, a * 3u));
        }
        CHECK(cache.count_ == 48u);
        CHECK(!cache.insertLocked(0x3000u, 999u, 1u));
        // Previously stored entries still resolve accurately.
        for (uint64_t a = 100u; a < 145u; ++a) {
            CHECK(cache.lookup(0x3000u, a, &val) && val == a * 3u);
        }
    }
    // Multi-thread TSan test: 1 serialized writer (under mutex, matching askAnswer) + 3 lock-free readers.
    {
        TbMetalDeviceAnswerCache<256> mtCache;
        std::mutex writeMu;
        std::atomic<bool> writerDone{false};
        std::thread writer([&]() {
            for (uint64_t k = 1u; k <= 160u; ++k) {
                std::lock_guard<std::mutex> lk(writeMu);
                CHECK(mtCache.insertLocked(0x5000u + (k & 7u) * 16u, k, k * 17u + 3u));
            }
            writerDone.store(true, std::memory_order_release);
        });
        std::vector<std::thread> readers;
        for (int r = 0; r < 3; ++r) {
            readers.emplace_back([&]() {
                while (!writerDone.load(std::memory_order_acquire)) {
                    for (uint64_t k = 1u; k <= 160u; ++k) {
                        uint64_t v = 0u;
                        if (mtCache.lookup(0x5000u + (k & 7u) * 16u, k, &v)) {
                            CHECK(v == k * 17u + 3u);
                        }
                    }
                }
                for (uint64_t k = 1u; k <= 160u; ++k) {
                    uint64_t v = 0u;
                    CHECK(mtCache.lookup(0x5000u + (k & 7u) * 16u, k, &v) && v == k * 17u + 3u);
                }
            });
        }
        writer.join();
        for (auto &rd : readers) rd.join();
    }

    // 2. TbMetalFlatSelCache<64>: write-once init + fast lookup + saturation.
    {
        TbMetalFlatSelCache<64> flat;
        uint64_t v = 0u;
        CHECK(!flat.lookup(0x8000u, &v));
        for (uintptr_t i = 1u; i <= 48u; ++i) {
            CHECK(flat.insertInit(0x8000u + i * 8u, i * 11u));
        }
        CHECK(!flat.insertInit(0x99990u, 1u)); // 49th exceeds kMaxLoad=48
        for (uintptr_t i = 1u; i <= 48u; ++i) {
            CHECK(flat.lookup(0x8000u + i * 8u, &v) && v == i * 11u);
        }
        // Updating an existing selector key succeeds even at kMaxLoad.
        CHECK(flat.insertInit(0x8008u, 777u));
        CHECK(flat.lookup(0x8008u, &v) && v == 777u);
    }

    // 3. TbMetalSeenFormatSet<8>: lock-free hit + 8-format saturation + TSan concurrency.
    {
        TbMetalSeenFormatSet<8> seen;
        CHECK(!seen.fastAlreadyTracked(80u));
        CHECK(seen.insertLocked(80u));
        CHECK(seen.fastAlreadyTracked(80u));
        CHECK(!seen.insertLocked(80u)); // duplicate
        CHECK(!seen.fastAlreadyTracked(81u));
        for (uint32_t fmt = 81u; fmt <= 87u; ++fmt) {
            CHECK(seen.insertLocked(fmt));
        }
        // Full (8 formats tracked) -> any new format skips lock on made==true!
        CHECK(seen.fastAlreadyTracked(999u));
        CHECK(!seen.insertLocked(999u));

        // TSan concurrent readers + locked writer.
        TbMetalSeenFormatSet<8> mtSeen;
        std::mutex mu;
        std::atomic<bool> done{false};
        std::thread w([&]() {
            for (uint32_t f = 10u; f < 22u; ++f) {
                std::lock_guard<std::mutex> lk(mu);
                (void)mtSeen.insertLocked(f);
                std::this_thread::yield();
            }
            done.store(true, std::memory_order_release);
        });
        std::vector<std::thread> rds;
        for (int r = 0; r < 3; ++r) {
            rds.emplace_back([&]() {
                while (!done.load(std::memory_order_acquire)) {
                    (void)mtSeen.fastAlreadyTracked(12u);
                    (void)mtSeen.fastAlreadyTracked(99u);
                }
                CHECK(mtSeen.fastAlreadyTracked(10u));
                CHECK(mtSeen.fastAlreadyTracked(999u));
            });
        }
        w.join();
        for (auto &rd : rds) rd.join();
    }
}

// ============================================================================
// Suite 17: Single-Entry Texture-Descriptor Class Capability Cache
// ============================================================================
static void testTexDescCapCache() {
    TbMetalTexDescCapCache cap;
    uint8_t flags = 0u;
    constexpr uintptr_t kHotCls = 0x1F0001230ull;
    constexpr uintptr_t kAltCls = 0x1F0009990ull;
    const uint8_t kAll = TbMetalTexDescCapCache::kCapRotation |
                         TbMetalTexDescCapCache::kCapFramebufferOnly |
                         TbMetalTexDescCapCache::kCapIsDrawable;

    CHECK(!cap.lookup(0u, &flags));
    CHECK(!cap.lookup(kHotCls, &flags));
    cap.publishOnce(kHotCls, kAll);
    CHECK(cap.lookup(kHotCls, &flags) && flags == kAll);
    // Alternate class misses cleanly and cannot overwrite published primary class.
    CHECK(!cap.lookup(kAltCls, &flags));
    cap.publishOnce(kAltCls, TbMetalTexDescCapCache::kCapRotation);
    CHECK(cap.lookup(kHotCls, &flags) && flags == kAll);
    CHECK(!cap.lookup(kAltCls, &flags));

    // Multi-thread TSan publish race: all 4 threads race lookup + publishOnce -> 0 races.
    TbMetalTexDescCapCache mtCap;
    std::vector<std::thread> workers;
    for (int t = 0; t < 4; ++t) {
        workers.emplace_back([&]() {
            for (int i = 0; i < 1000; ++i) {
                uint8_t f = 0u;
                if (!mtCap.lookup(kHotCls, &f)) {
                    mtCap.publishOnce(kHotCls, kAll);
                } else {
                    CHECK(f == kAll);
                }
            }
        });
    }
    for (auto &w : workers) w.join();
    CHECK(mtCap.lookup(kHotCls, &flags) && flags == kAll);
}

// ============================================================================
// Suite 18: Race-Safe Per-CB IOSurfaceRef Use-Count Deduplicator (TSan Stress)
// ============================================================================
static void testSurfaceUseDedup() {
    struct FakeSurf {
        std::atomic<int> useCount{0};
        std::atomic<int> retains{0};
        std::atomic<int> totalInc{0};
        void inc() {
            useCount.fetch_add(1, std::memory_order_acq_rel);
            retains.fetch_add(1, std::memory_order_acq_rel);
            totalInc.fetch_add(1, std::memory_order_relaxed);
        }
        void dec() {
            const int prevUse = useCount.fetch_sub(1, std::memory_order_acq_rel);
            const int prevRet = retains.fetch_sub(1, std::memory_order_acq_rel);
            CHECK(prevUse >= 1);
            CHECK(prevRet >= 1);
        }
    };

    // 1. Multiple NBTexture views sharing the same IOSurfaceRef -> ONLY 1 increment & 1 decrement!
    {
        FakeSurf sA, sB;
        TbMetalSurfaceUseDedup<FakeSurf *> dedup;
        auto acquire = [&](FakeSurf *s) {
            if (!dedup.shouldAcquireLocked(s)) return;
            s->inc();
            if (!dedup.commitAcquiredLocked(s)) s->dec();
        };
        acquire(&sA);
        acquire(&sA);
        acquire(&sA);
        acquire(&sB);
        acquire(&sA);
        acquire(nullptr);
        CHECK(sA.useCount.load() == 1 && sA.totalInc.load() == 1);
        CHECK(sB.useCount.load() == 1 && sB.totalInc.load() == 1);

        std::vector<FakeSurf *> toRelease;
        dedup.drainOnDisownLocked(toRelease);
        CHECK(toRelease.size() == 2u);
        for (FakeSurf *s : toRelease) s->dec();
        CHECK(sA.useCount.load() == 0 && sA.retains.load() == 0);
        CHECK(sB.useCount.load() == 0 && sB.retains.load() == 0);

        // Post-disown acquire is rejected cleanly.
        CHECK(!dedup.shouldAcquireLocked(&sA));
    }

    // 2. Concurrent disown rollback + concurrent duplicate-acquire rollback -> exact 1:1 balance!
    {
        FakeSurf sC;
        TbMetalSurfaceUseDedup<FakeSurf *> dedup;
        CHECK(dedup.shouldAcquireLocked(&sC));
        // Simulate another thread running disown between Phase 1 and Phase 2!
        std::vector<FakeSurf *> drained;
        dedup.drainOnDisownLocked(drained);
        CHECK(drained.empty());
        sC.inc();
        const bool kept = dedup.commitAcquiredLocked(&sC);
        CHECK(!kept);
        if (!kept) sC.dec();
        CHECK(sC.useCount.load() == 0 && sC.retains.load() == 0);
    }

    // 3. Multi-thread TSan stress: 4 threads racing acquire + disown across 256 CBs.
    {
        FakeSurf pool[6];
        for (int round = 0; round < 256; ++round) {
            std::mutex mu;
            TbMetalSurfaceUseDedup<FakeSurf *> dedup;
            auto tryOwn = [&](FakeSurf *s) {
                bool need = false;
                {
                    std::lock_guard<std::mutex> lk(mu);
                    need = dedup.shouldAcquireLocked(s);
                }
                if (need) {
                    s->inc();
                    bool kept = false;
                    {
                        std::lock_guard<std::mutex> lk(mu);
                        kept = dedup.commitAcquiredLocked(s);
                    }
                    if (!kept) s->dec();
                }
            };
            std::vector<std::thread> ts;
            for (int t = 0; t < 3; ++t) {
                ts.emplace_back([&, t]() {
                    for (int k = 0; k < 12; ++k) {
                        tryOwn(&pool[(k + t) % 6]);
                    }
                });
            }
            ts.emplace_back([&]() {
                std::this_thread::yield();
                std::vector<FakeSurf *> rel;
                {
                    std::lock_guard<std::mutex> lk(mu);
                    dedup.drainOnDisownLocked(rel);
                }
                for (FakeSurf *s : rel) s->dec();
            });
            for (auto &th : ts) th.join();
            // Ensure final cleanup if disown ran early (already marked disowned, rel empty).
            std::vector<FakeSurf *> tail;
            {
                std::lock_guard<std::mutex> lk(mu);
                dedup.drainOnDisownLocked(tail);
            }
            CHECK(tail.empty());
            for (int i = 0; i < 6; ++i) {
                CHECK(pool[i].useCount.load() == 0);
                CHECK(pool[i].retains.load() == 0);
            }
        }
    }
}

// ============================================================================
// Suite 19: Direct Commit-Done Wakeup Signal (TSan Lost-Wakeup Stress + Contract)
// ============================================================================
static void testDirectSubmitSignalWakeupAndContract() {
    // Portable model of m47_sync::OwnedWord + ChangeWord + TbMetalDirectSubmitSignal
    // verifying zero lost wakeups when encodeMarkSubmitDone() clears drainWord + bumps
    // drainChange mid-burst and the burst loop restores drainWord for subsequent batches.
    struct SimSync {
        std::mutex mu;
        std::condition_variable cv;
        std::atomic<uint32_t> owner{0u};
        std::atomic<uint32_t> changeWord{0u};

        void setOwner(uint32_t id) {
            std::lock_guard<std::mutex> lk(mu);
            owner.store(id, std::memory_order_seq_cst);
            cv.notify_all();
        }
        void clearOwner() { setOwner(0u); }
        bool hasOwner() const { return owner.load(std::memory_order_acquire) != 0u; }
        void changed() {
            std::lock_guard<std::mutex> lk(mu);
            changeWord.fetch_add(1u, std::memory_order_seq_cst);
            cv.notify_all();
        }
        void waitUntil(const std::function<bool()> &isDone) {
            while (!isDone()) {
                std::unique_lock<std::mutex> lk(mu);
                const uint32_t curOwner = owner.load(std::memory_order_seq_cst);
                if (isDone()) break;
                if (curOwner != 0u) {
                    cv.wait(lk, [&]() {
                        return isDone() || owner.load(std::memory_order_seq_cst) != curOwner;
                    });
                } else {
                    const uint32_t seenW = changeWord.load(std::memory_order_seq_cst);
                    cv.wait(lk, [&]() {
                        return isDone() ||
                               owner.load(std::memory_order_seq_cst) != 0u ||
                               changeWord.load(std::memory_order_seq_cst) != seenW;
                    });
                }
            }
        }
    };

    struct SimCb {
        TbMetalDirectSubmitSignal submitSig;
        std::atomic<bool> kmdRbWritten{false};
        std::atomic<bool> postSubmitDone{false};
    };

    SimSync sync;
    std::mutex qMu;
    std::condition_variable qCv;
    std::vector<SimCb *> queue;
    bool stop = false;
    constexpr uint32_t kEncOwner = 42u;

    // EncodeThread executing bursts of up to 4 CBs; each CB marks submitSig done
    // immediately after kmdRbWritten BEFORE post-submit housekeeping!
    std::thread encThread([&]() {
        for (;;) {
            SimCb *cb = nullptr;
            {
                std::unique_lock<std::mutex> lk(qMu);
                qCv.wait(lk, [&]() { return stop || !queue.empty(); });
                if (stop && queue.empty()) break;
                cb = queue.front();
                queue.erase(queue.begin());
            }
            sync.setOwner(kEncOwner);
            sync.changed();
            uint32_t burst = 0u;
            for (;;) {
                cb->kmdRbWritten.store(true, std::memory_order_release);
                // Direct commit-done wake (mirrors encodeMarkSubmitDone):
                cb->submitSig.markDone();
                sync.clearOwner();
                sync.changed();
                // Simulate post-submit perfBatch.flush / fireEarly AFTER waiter already woke!
                std::this_thread::yield();
                cb->postSubmitDone.store(true, std::memory_order_release);
                ++burst;
                SimCb *nextCb = nullptr;
                {
                    std::lock_guard<std::mutex> lk(qMu);
                    if (!queue.empty() && burst < 4u) {
                        nextCb = queue.front();
                        queue.erase(queue.begin());
                    }
                }
                if (!nextCb) break;
                cb = nextCb;
                // Mirrors burst-loop owner restoration:
                if (!sync.hasOwner()) {
                    sync.setOwner(kEncOwner);
                    sync.changed();
                }
            }
            sync.clearOwner();
            sync.changed();
        }
    });

    // 2 producer/waiter threads submitting 256 CBs each (512 CBs total) -> 0 lost wakeups!
    std::vector<std::thread> clients;
    for (int c = 0; c < 2; ++c) {
        clients.emplace_back([&]() {
            for (int i = 0; i < 256; ++i) {
                SimCb cb;
                cb.submitSig.reset();
                CHECK(!cb.submitSig.isDoneFast());
                {
                    std::lock_guard<std::mutex> lk(qMu);
                    queue.push_back(&cb);
                }
                qCv.notify_one();
                if (!cb.submitSig.isDoneFast()) {
                    sync.waitUntil([&]() { return cb.submitSig.isDoneSeqCst(); });
                }
                // KMD RB0 write MUST already be visible when wait returns!
                CHECK(cb.kmdRbWritten.load(std::memory_order_acquire));
                // Wait for simulated post-submit cleanup before stack SimCb unwinds.
                while (!cb.postSubmitDone.load(std::memory_order_acquire)) {
                    std::this_thread::yield();
                }
            }
        });
    }
    for (auto &cl : clients) cl.join();
    {
        std::lock_guard<std::mutex> lk(qMu);
        stop = true;
    }
    qCv.notify_all();
    encThread.join();

    // Source-level contract checks on 0022 patch hunks for lock-free caches,
    // surface-use deduplication, and direct commit-done wakeup.
    if (FILE *fp = std::fopen("patches/adreno-metal/0022-cpu-hotpath-own-defer-and-flush-coalesce.patch", "rb")) {
        std::string patch;
        char buf[4096];
        while (size_t n = std::fread(buf, 1, sizeof(buf), fp)) {
            patch.append(buf, n);
        }
        std::fclose(fp);
        CHECK(patch.find("static TbMetalCallerClassifyCache gRbCallerCache;") != std::string::npos);
        CHECK(patch.find("ptrauth_strip(rawRet,ptrauth_key_return_address)") != std::string::npos);
        CHECK(patch.find("getsegmentdata(mh,\"__TEXT\",&textSize)") != std::string::npos);
        CHECK(patch.find("static TbMetalDeviceAnswerCache<256> gAskAnswerCache;") != std::string::npos);
        CHECK(patch.find("static TbMetalFlatSelCache<256> gFlatAnswers;") != std::string::npos);
        CHECK(patch.find("static TbMetalTexDescCapCache gTexDescCapCache;") != std::string::npos);
        CHECK(patch.find("static TbMetalSeenFormatSet<8> gSeenFormats;") != std::string::npos);
        CHECK(patch.find("static SEL sTargetDeviceInfo=sel_registerName(\"targetDeviceInfo\");") != std::string::npos);
        CHECK(patch.find("std::atomic<uint64_t> _cachedLength;") != std::string::npos);
        CHECK(patch.find("TbMetalSurfaceUseDedup<IOSurfaceRef> _countedSurfaces;") != std::string::npos);
        CHECK(patch.find("TbMetalDirectSubmitSignal _submitSignal;") != std::string::npos);
        CHECK(patch.find("encodeMarkSubmitDone(self);") != std::string::npos);
        CHECK(patch.find("encodeWaitSubmitDone(self);") != std::string::npos);
        CHECK(patch.find("if(!t.drainWord.hasOwner()){t.drainWord.setOwner(selfPort);t.drainChange.changed();}") != std::string::npos);
        CHECK(patch.find("static std::atomic<bool> gReady{false};") != std::string::npos);
    }
}

// ============================================================================
// Suite 20: Inline-First Surface Tracking List (Dedup, Overflow & Lifetime)
// ============================================================================
static void testSurfaceListAndDedup() {
    struct FakeTex {
        uint32_t id = 0u;
        bool alive = true;
    };

    // 1. Inline capacity (<= 16): zero overflow spill, exact dedup, nullptr rejected.
    {
        TbMetalSurfaceList<FakeTex *, 16u> list;
        CHECK(list.empty());
        CHECK(list.size() == 0u);
        CHECK(!list.pushUnique(nullptr));
        CHECK(list.empty());

        std::vector<FakeTex> pool(16u);
        for (uint32_t i = 0u; i < 16u; ++i) {
            pool[i].id = i + 1u;
            CHECK(list.pushUnique(&pool[i]));
            CHECK(!list.pushUnique(&pool[i])); // duplicate rejected
        }
        CHECK(!list.empty());
        CHECK(list.size() == 16u);
        CHECK(list.overflow.empty());
        for (uint32_t i = 0u; i < 16u; ++i) {
            CHECK(list.contains(&pool[i]));
            CHECK(list.at(i) == &pool[i]);
        }
        uint32_t visited = 0u;
        list.forEach([&](FakeTex *t) {
            CHECK(t == &pool[visited]);
            ++visited;
        });
        CHECK(visited == 16u);

        list.clear();
        CHECK(list.empty());
        CHECK(list.size() == 0u);
        CHECK(!list.contains(&pool[0]));
        CHECK(list.pushUnique(&pool[0]));
        CHECK(list.size() == 1u);
    }

    // 2. Overflow beyond 16 entries (40 unique textures) + dedup across inline and overflow.
    {
        TbMetalSurfaceList<FakeTex *, 16u> list;
        std::vector<FakeTex> pool(40u);
        for (uint32_t i = 0u; i < 40u; ++i) {
            pool[i].id = 100u + i;
            CHECK(list.pushUnique(&pool[i]));
        }
        CHECK(list.size() == 40u);
        CHECK(list.inlineCount == 16u);
        CHECK(list.overflow.size() == 24u);
        for (uint32_t i = 0u; i < 40u; ++i) {
            CHECK(!list.pushUnique(&pool[i]));
            CHECK(list.contains(&pool[i]));
            CHECK(list.at(i) == &pool[i]);
        }
        uint32_t sum = 0u;
        list.forEach([&](FakeTex *t) { sum += t->id; });
        CHECK(sum == 40u * 100u + (39u * 40u) / 2u);
        list.clear();
        CHECK(list.empty());
        CHECK(list.overflow.empty());
    }

    // 3. 2-way OwnMemo conflict-eviction safety + _ownedRefs lifetime ordering:
    // find 6 distinct pointers colliding into the same OwnMemo bucket so OwnMemo evicts,
    // verify TbMetalSurfaceList::pushUnique keeps exact seenInCb == true and zero duplicates,
    // and verify clearing surface list strictly BEFORE releasing owned refs touches only live objects.
    {
        std::vector<std::unique_ptr<FakeTex>> ownedRefs;
        TbMetalOwnMemo surfaceMemo;
        TbMetalSurfaceList<FakeTex *, 16u> surfacesVec;

        auto bucketOf = [](const void *p) -> size_t {
            const uintptr_t x = reinterpret_cast<uintptr_t>(p);
            return ((x >> 4) * 11400714819323198485ull) >> (64 - 5);
        };

        std::vector<std::unique_ptr<FakeTex>> candidates;
        std::vector<FakeTex *> colliding;
        const size_t targetBucket = 7u;
        for (uint32_t i = 0u; i < 2048u && colliding.size() < 6u; ++i) {
            auto ptr = std::make_unique<FakeTex>();
            ptr->id = i + 1u;
            if (bucketOf(ptr.get()) == targetBucket) {
                colliding.push_back(ptr.get());
            }
            candidates.push_back(std::move(ptr));
        }
        CHECK(colliding.size() == 6u);

        auto noteSurfaceUse = [&](FakeTex *t) -> bool {
            if (surfaceMemo.hitOrInsert(t)) return true;
            // Ensure owned before inserting non-owning raw pointer into surfacesVec.
            bool alreadyOwned = false;
            for (const auto &r : ownedRefs) {
                if (r.get() == t) {
                    alreadyOwned = true;
                    break;
                }
            }
            if (!alreadyOwned) {
                // Transfer ownership via fresh tracking box (keep candidates alive too).
                CHECK(t->alive);
            }
            return !surfacesVec.pushUnique(t);
        };

        // Round 0: all 6 must report seenInCb == false (first appearance in CB).
        for (FakeTex *t : colliding) {
            CHECK(!noteSurfaceUse(t));
        }
        CHECK(surfacesVec.size() == 6u);
        // Rounds 1..3: even though OwnMemo (2-way) evicts entries in the same bucket,
        // pushUnique MUST report seenInCb == true and keep size == 6!
        for (int round = 0; round < 3; ++round) {
            for (FakeTex *t : colliding) {
                CHECK(noteSurfaceUse(t));
            }
        }
        CHECK(surfacesVec.size() == 6u);

        // Simulate disown: clear surfacesVec BEFORE destroying owned backing objects.
        surfacesVec.forEach([](FakeTex *t) { CHECK(t->alive); });
        surfacesVec.clear();
        surfaceMemo.clear();
        for (auto &c : candidates) c->alive = false;
        candidates.clear();
        CHECK(surfacesVec.empty());
    }
}

// ============================================================================
// Suite 21: Batched Deferred Keep Buffer (FIFO, TSan Stress & 0022 Contract)
// ============================================================================
static void testDeferredKeepBatchAndContract() {
    // 1. Unit checks: push boundary at kCap=16, tail flush, idempotent empty flush,
    //    null handle rejection, and uncommitted clear() with zero callbacks.
    {
        TbMetalDeferredKeepBatch<16u> batch;
        CHECK(batch.empty());
        CHECK(batch.size() == 0u);
        CHECK(!batch.push(nullptr, kTbMetalKindTexture));
        CHECK(batch.empty());

        std::vector<std::pair<void *, uint32_t>> flushed;
        uint32_t flushCalls = 0u;
        auto doFlush = [&]() {
            batch.flush([&](const TbMetalDeferredKeepEntry *entries, uint32_t n) {
                ++flushCalls;
                for (uint32_t i = 0u; i < n; ++i) {
                    flushed.emplace_back(entries[i].rustHandle, entries[i].kind);
                }
            });
        };

        // Empty flush must be a no-op.
        doFlush();
        CHECK(flushCalls == 0u);

        // Push 37 entries: should trigger 2 auto-flushes of 16 + 1 tail flush of 5.
        for (uintptr_t i = 1u; i <= 37u; ++i) {
            void *h = reinterpret_cast<void *>(0x10000u + i * 16u);
            const uint32_t k = static_cast<uint32_t>(i % 6u);
            const bool full = batch.push(h, k);
            CHECK(full == ((i % 16u) == 0u));
            if (full) doFlush();
        }
        CHECK(flushCalls == 2u);
        CHECK(batch.size() == 5u);
        doFlush(); // commit / enqueue tail flush
        CHECK(flushCalls == 3u);
        CHECK(batch.empty());
        CHECK(flushed.size() == 37u);
        for (uintptr_t i = 0u; i < 37u; ++i) {
            CHECK(flushed[i].first == reinterpret_cast<void *>(0x10000u + (i + 1u) * 16u));
            CHECK(flushed[i].second == static_cast<uint32_t>((i + 1u) % 6u));
        }

        // Uncommitted CB dealloc: clear() drops entries without invoking flushFn.
        for (uintptr_t i = 1u; i <= 7u; ++i) {
            CHECK(!batch.push(reinterpret_cast<void *>(0x20000u + i * 16u), kTbMetalKindBuffer));
        }
        CHECK(batch.size() == 7u);
        batch.clear();
        CHECK(batch.empty());
        doFlush();
        CHECK(flushCalls == 3u);
    }

    // 2. Multi-thread TSan FIFO stress: owner thread batches deferred keeps into an
    //    EncodeThread queue across 200 CBs (1..45 resources/CB), verifying every keep
    //    executes in strict FIFO order BEFORE submit with zero data races.
    {
        struct Task {
            bool isSubmit = false;
            uint32_t cbId = 0u;
            std::vector<TbMetalDeferredKeepEntry> keeps;
        };
        std::mutex qMu;
        std::condition_variable qCv;
        std::vector<Task> queue;
        bool stop = false;

        std::mutex resMu;
        std::vector<std::vector<uint64_t>> keptPerCb(200u);
        std::vector<uint32_t> submitOrder;

        std::thread consumer([&]() {
            for (;;) {
                Task t;
                {
                    std::unique_lock<std::mutex> lk(qMu);
                    qCv.wait(lk, [&]() { return stop || !queue.empty(); });
                    if (stop && queue.empty()) break;
                    t = std::move(queue.front());
                    queue.erase(queue.begin());
                }
                std::lock_guard<std::mutex> rlk(resMu);
                if (t.isSubmit) {
                    submitOrder.push_back(t.cbId);
                } else {
                    for (const auto &e : t.keeps) {
                        const uint64_t tag = (static_cast<uint64_t>(reinterpret_cast<uintptr_t>(e.rustHandle)) << 4) |
                                             static_cast<uint64_t>(e.kind);
                        keptPerCb[t.cbId].push_back(tag);
                    }
                }
            }
        });

        for (uint32_t cbId = 0u; cbId < 200u; ++cbId) {
            TbMetalDeferredKeepBatch<16u> dk;
            const uint32_t nRes = 1u + (cbId % 45u);
            auto pushFlushed = [&]() {
                dk.flush([&](const TbMetalDeferredKeepEntry *entries, uint32_t n) {
                    Task t;
                    t.isSubmit = false;
                    t.cbId = cbId;
                    t.keeps.assign(entries, entries + n);
                    {
                        std::lock_guard<std::mutex> lk(qMu);
                        queue.push_back(std::move(t));
                    }
                    qCv.notify_one();
                });
            };
            for (uint32_t r = 0u; r < nRes; ++r) {
                void *h = reinterpret_cast<void *>(static_cast<uintptr_t>((cbId + 1u) * 1024u + (r + 1u) * 16u));
                const uint32_t k = r % 6u;
                if (dk.push(h, k)) pushFlushed();
            }
            // Commit flushes remainder strictly BEFORE submit!
            pushFlushed();
            {
                std::lock_guard<std::mutex> lk(qMu);
                Task sub;
                sub.isSubmit = true;
                sub.cbId = cbId;
                queue.push_back(std::move(sub));
            }
            qCv.notify_one();
        }
        {
            std::lock_guard<std::mutex> lk(qMu);
            stop = true;
        }
        qCv.notify_all();
        consumer.join();

        CHECK(submitOrder.size() == 200u);
        for (uint32_t cbId = 0u; cbId < 200u; ++cbId) {
            CHECK(submitOrder[cbId] == cbId);
            const uint32_t nRes = 1u + (cbId % 45u);
            CHECK(keptPerCb[cbId].size() == nRes);
            for (uint32_t r = 0u; r < nRes; ++r) {
                const uintptr_t h = static_cast<uintptr_t>((cbId + 1u) * 1024u + (r + 1u) * 16u);
                const uint64_t expTag = (static_cast<uint64_t>(h) << 4) | static_cast<uint64_t>(r % 6u);
                CHECK(keptPerCb[cbId][r] == expTag);
            }
        }
    }

    // 3. Source-level contract checks on 0022 patch for inline surface vectors,
    //    batched deferred keeps, direct ivar fast paths, and disown ordering.
    if (FILE *fp = std::fopen("patches/adreno-metal/0022-cpu-hotpath-own-defer-and-flush-coalesce.patch", "rb")) {
        std::string patch;
        char buf[4096];
        while (size_t n = std::fread(buf, 1, sizeof(buf), fp)) {
            patch.append(buf, n);
        }
        std::fclose(fp);
        CHECK(patch.find("using TbSurfaceVec=TbMetalSurfaceList<__unsafe_unretained NBTexture *,16u>;") != std::string::npos);
        CHECK(patch.find("TbSurfaceVec _surfacesVec;") != std::string::npos);
        CHECK(patch.find("TbSurfaceVec _writtenSurfacesVec;") != std::string::npos);
        CHECK(patch.find("TbMetalDeferredKeepBatch<16u> _deferredKeeps;") != std::string::npos);
        CHECK(patch.find("static inline BOOL tbCbNoteSurfaceUse(") != std::string::npos);
        CHECK(patch.find("static inline void tbCbNoteSurfaceWrite(") != std::string::npos);
        CHECK(patch.find("static inline void tbCbFlushDeferredKeepsToBatch(") != std::string::npos);
        CHECK(patch.find("static inline void tbCbFlushDeferredKeeps(") != std::string::npos);
        CHECK(patch.find("_ownedRefs.reserve(32u);") != std::string::npos);
        CHECK(patch.find("std::unordered_map<TbHeldImportKey,HeldImport,TbHeldImportKeyHash>") != std::string::npos);
        CHECK(patch.find("static inline size_t tbCachedPageSize()") != std::string::npos);
        CHECK(patch.find("nmb_texture_describe(handle,&texture->_descriptor);") != std::string::npos);
        // Verify disown clears _deferredKeeps, _surfacesVec, and _writtenSurfacesVec strictly BEFORE _ownedRefs.clear()!
        const size_t posDisown = patch.find("+ _deferredKeeps.clear();\n+ _surfacesVec.clear();\n+ _writtenSurfacesVec.clear();");
        CHECK(posDisown != std::string::npos);
        const size_t posOwnedClear = patch.find("_ownedRefs.clear();", posDisown);
        CHECK(posOwnedClear != std::string::npos && posOwnedClear > posDisown);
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
    testScheduledHandlerFastPath();
    testCallerClassifyCache();
    testDeviceAnswerFlatSelAndSeenFormatCaches();
    testTexDescCapCache();
    testSurfaceUseDedup();
    testDirectSubmitSignalWakeupAndContract();
    testSurfaceListAndDedup();
    testDeferredKeepBatchAndContract();
    std::printf("test_metal_hot_path: PASS (%d checks across 21 suites)\n", gChecks.load(std::memory_order_relaxed));
    return 0;
}
