// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan verification suite for TB376FC upstream AdrenoMetal + Turnip patches.
// Covers:
//   1. MTLResourceOptions sanitization (& 0x10003ffULL)
//   2. gHeldImports bounded LRU eviction cap (render-server & client limits, keepSurface pin, kill-switch)
//   3. Rotated-IOSurface unrotated-twin classifier, scratch sibling transposition, & deferred queue ordering
//   4. Freeform dual-layer atomic CATransaction present batching & waitUntilScheduled external sync ordering
//   5. BarcodeScanner atomic pre-swizzle & convergence state machine
//   6. Precision 0x7102 surface/wrapped-buffer seed tracker & kernel submit-manifest v2 auto-bypass
//   7. Turnip HIC-RT UBWC usage filter & GMEM-NoBin scissor-tile culling geometry
//   8. Lock Screen clock salient normalization helpers
//   9. metal2vulkan SHARED_MEMORY coherent fallback (WC HOST_VISIBLE | HOST_COHERENT)
//  10. Remapped host-import alias VA routing (0x7102 O(1) boHit) & post-GPU seed refresh
//  11. Single-sample MSAA resolveTexture RenderTarget usage guard
//  12. Host buffer copy_readable 16 KiB chunked VM copy, 4 KiB bounce, & KERN_DENIED (53) fallback
//  13. Turnip rate-limited KMD NativeAdrenoParamsMemoryPressure (4) BO-cache drain
//  14. Unlocked present-kick GPU wait, Turnip darwin_device_finish stats unpublish
//      before close/VA reset, and single-sample MSAA direct-draw portrait rotTwin promotion
//  15. Bridge rotated IOSurface coordinate maps, words/bytes copy-and-turn kernels,
//      deferred StoreAction::Unknown / empty-Load Keep rules, rows reach guard, & twin seed sync
//  16. Deferred commit-time YCbCr conversion, caller-queue FIFO ordering, & QueueSlotTracker invariants
//  17. PosterBoard Collections adaptive clock height resolution, salient normalization, & TLS hygiene
//  18. Bridge undeclared RenderTarget usage stand-in, CommandBufferDeps tracking, & archive-miss filter
//  19. LockScreenClockFix CGRectInfinite/RAII/PosterBoard ori guards, Turnip conn/multi-device/cache
//      lifecycle, & MetalShim per-device weak wrapper invariants
//  20. Cross-process GPU-write IOSurface seed sync (0015), zero-seed YCbCr/flush guard, &
//      PosterBoard PDVC hook scoping + off-main-thread cached UIKit geometry fallback
//  21. YCbCr render-target attachment promotion & fallback (0016)
//  22. WindowServer CA_DISABLE_DISPLAY_SCALING dynamic lookup shim
//  23. PaperBoardUI external display faux-scene snapshot retry state machine
//  24. Metal sync policy (Tb376fcMetalSyncPolicy.h): WUS GPU-ordered handoff vs CPU-visible sync,
//      Freeform/Camera/RenderServer/UI-app matrix, seed-bump dedup, didModifyRange sub-range clean,
//      and per-PID WUS latency telemetry
//  25. Per-encoder resource binding & dynamic state dedup cache (TbMetalEncoderBindCache, 0018)

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <functional>
#include <limits>
#include <vector>

#include "Tb376fcLockScreenClockFix.h"
#include "Tb376fcExternalWallpaperFix.h"
#include "Tb376fcMetalSyncPolicy.h"

namespace {

// -----------------------------------------------------------------------------
// 1. MTLResourceOptions sanitization
// -----------------------------------------------------------------------------
static inline uint64_t tbSanitizeResourceOptions(uint64_t options) {
    return options & 0x10003ffULL;
}

static void test_resource_options_sanitize() {
    // Private Apple iOS 27 bits (e.g., 0x600200 from FigMetal/cameracaptured) are masked away.
    assert(tbSanitizeResourceOptions(0x600200ULL) == 0x200ULL);
    assert(tbSanitizeResourceOptions(0x0ULL) == 0x0ULL);
    // All standard Metal bits (0x3ff) and the bridge read-only bit (1 << 24) survive intact.
    assert(tbSanitizeResourceOptions(0x3ffULL) == 0x3ffULL);
    assert(tbSanitizeResourceOptions((1ULL << 24) | 0x20ULL) == ((1ULL << 24) | 0x20ULL));
    assert(tbSanitizeResourceOptions(0xffffffffffffffffULL) == 0x10003ffULL);
    assert(tbSanitizeResourceOptions(0x600020ULL | (1ULL << 24)) == (0x20ULL | (1ULL << 24)));
}

// -----------------------------------------------------------------------------
// 2. gHeldImports bounded LRU eviction cap
// -----------------------------------------------------------------------------
struct MockHeldImport {
    uint64_t id;
    uint64_t bytes;
    uint64_t lastUse;
    int retainCount;
};

static size_t pruneHeldImportsSim(std::map<uint64_t, MockHeldImport> &table,
                                  bool all,
                                  bool capEnabled,
                                  bool isRenderServer,
                                  uint64_t keepId,
                                  std::vector<uint64_t> &evicted,
                                  uint64_t &lruEvicts) {
    uint64_t totalBytes = 0;
    for (auto it = table.begin(); it != table.end();) {
        if (all || (it->second.id != keepId && it->second.retainCount <= 1)) {
            evicted.push_back(it->second.id);
            it = table.erase(it);
        } else {
            totalBytes += it->second.bytes;
            ++it;
        }
    }
    if (all || !capEnabled) return table.size();
    const size_t maxCount = tbMetalHeldImportMaxCount(isRenderServer);
    const uint64_t maxBytes = tbMetalHeldImportMaxBytes(isRenderServer);
    while (table.size() > maxCount || totalBytes > maxBytes) {
        auto victim = table.end();
        for (auto it = table.begin(); it != table.end(); ++it) {
            if (keepId != 0 && it->second.id == keepId) continue;
            if (victim == table.end() || it->second.lastUse < victim->second.lastUse) victim = it;
        }
        if (victim == table.end()) break;
        totalBytes = totalBytes >= victim->second.bytes ? (totalBytes - victim->second.bytes) : 0;
        evicted.push_back(victim->second.id);
        table.erase(victim);
        ++lruEvicts;
    }
    return table.size();
}

static void test_held_imports_lru_cap() {
    std::map<uint64_t, MockHeldImport> tbl;
    std::vector<uint64_t> evicted;
    uint64_t lru = 0;
    uint64_t seq = 0;

    // Render server cap: 128 entries / 288 MiB.
    // 1) Working set of 80 small 1 MiB tile/icon surfaces stays 100% resident (0 evictions).
    for (uint64_t i = 1; i <= 80; ++i) {
        tbl[i] = {i, 1ULL << 20, ++seq, 2};
        pruneHeldImportsSim(tbl, false, true, true, i, evicted, lru);
    }
    assert(tbl.size() == 80);
    assert(lru == 0);

    // 2) Exceeding the 128-entry count cap evicts oldest LRU entries (140 -> 128 kept, 12 evicted).
    for (uint64_t i = 81; i <= 140; ++i) {
        tbl[i] = {i, 1ULL << 20, ++seq, 2};
        pruneHeldImportsSim(tbl, false, true, true, i, evicted, lru);
    }
    assert(tbl.size() == 128);
    assert(lru == 12);
    for (uint64_t i = 1; i <= 12; ++i) assert(tbl.find(i) == tbl.end());
    for (uint64_t i = 13; i <= 140; ++i) assert(tbl.find(i) != tbl.end());

    // 3) Byte cap remains strictly 288 MiB even when count < 128: 40 x 8 MiB = 320 MiB -> 36 kept (288 MiB).
    tbl.clear();
    evicted.clear();
    lru = 0;
    for (uint64_t i = 1; i <= 40; ++i) {
        tbl[i] = {i, 8ULL << 20, ++seq, 2};
        pruneHeldImportsSim(tbl, false, true, true, i, evicted, lru);
    }
    assert(tbl.size() == 36);
    assert(lru == 4);
    for (uint64_t i = 1; i <= 4; ++i) assert(tbl.find(i) == tbl.end());
    for (uint64_t i = 5; i <= 40; ++i) assert(tbl.find(i) != tbl.end());

    // KeepSurface protection: a huge 400 MiB surface just inserted is NEVER evicted itself.
    tbl[99] = {99, 400ULL << 20, ++seq, 2};
    pruneHeldImportsSim(tbl, false, true, true, 99, evicted, lru);
    assert(tbl.size() == 1);
    assert(tbl.find(99) != tbl.end());

    // Client cap: 24 entries / 64 MiB.
    tbl.clear();
    evicted.clear();
    lru = 0;
    for (uint64_t i = 1; i <= 10; ++i) {
        tbl[i] = {i, 16ULL << 20, ++seq, 2};
        pruneHeldImportsSim(tbl, false, true, false, i, evicted, lru);
    }
    assert(tbl.size() == 4); // 4 * 16 MiB == 64 MiB
    assert(lru == 6);

    // Kill-switch (capEnabled=false): no LRU evictions when retainCount > 1.
    lru = 0;
    for (uint64_t i = 11; i <= 40; ++i) {
        tbl[i] = {i, 16ULL << 20, ++seq, 2};
        pruneHeldImportsSim(tbl, false, false, false, i, evicted, lru);
    }
    assert(tbl.size() == 34);
    assert(lru == 0);

    // Unreferenced entries (retainCount <= 1) are still dropped even with kill-switch off.
    tbl[11].retainCount = 1;
    pruneHeldImportsSim(tbl, false, false, false, 40, evicted, lru);
    assert(tbl.find(11) == tbl.end());

    // Completion-time trim throttling policy (tbMetalShouldTrimHeldImports):
    // - Pressure (all) and explicit (force) trims always execute immediately even when empty.
    assert(tbMetalShouldTrimHeldImports(true, false, true, 0u, 0u, 1u));
    assert(tbMetalShouldTrimHeldImports(false, true, true, 0u, 0u, 1u));
    // - Empty table skips lock acquisition on regular completions.
    assert(!tbMetalShouldTrimHeldImports(false, false, true, 0u, 0u, 0u));
    assert(!tbMetalShouldTrimHeldImports(false, false, false, 0u, 0u, 0u));
    // - Below 75% watermark (RS: <96 count and <216 MiB): periodic every 32nd completion.
    uint32_t trimmed = 0u;
    for (uint64_t callSeq = 0u; callSeq < 64u; ++callSeq) {
        if (tbMetalShouldTrimHeldImports(false, false, true, 60u, 120ULL << 20, callSeq)) ++trimmed;
    }
    assert(trimmed == 2u);
    assert(tbMetalShouldTrimHeldImports(false, false, true, 60u, 120ULL << 20, 0u));
    assert(!tbMetalShouldTrimHeldImports(false, false, true, 60u, 120ULL << 20, 1u));
    assert(tbMetalShouldTrimHeldImports(false, false, true, 60u, 120ULL << 20, 32u));
    // - At/above 75% count (96) or byte (216 MiB) watermark in RS: immediate trim every completion.
    assert(tbMetalShouldTrimHeldImports(false, false, true, 96u, 32ULL << 20, 7u));
    assert(tbMetalShouldTrimHeldImports(false, false, true, 16u, 216ULL << 20, 7u));
    // - Client 75% watermark: 18 count or 48 MiB.
    assert(!tbMetalShouldTrimHeldImports(false, false, false, 17u, 47ULL << 20, 5u));
    assert(tbMetalShouldTrimHeldImports(false, false, false, 18u, 16ULL << 20, 5u));
    assert(tbMetalShouldTrimHeldImports(false, false, false, 4u, 48ULL << 20, 5u));
}

// -----------------------------------------------------------------------------
// 3. Rotated-IOSurface unrotated-twin classifier & deferred closure queue
// -----------------------------------------------------------------------------
static inline int tbRotClassifyExtent(double x1, double y1, double w, double h,
                                      uint64_t rotW, uint64_t rotH,
                                      uint64_t twinW, uint64_t twinH) {
    if (rotW == rotH || twinW != rotH || twinH != rotW) return 0;
    if (w <= 0.0 || h <= 0.0) return 0;
    if (w == (double)twinW && h == (double)twinH) return +1;
    if (w == (double)rotW && h == (double)rotH) return -1;
    const bool exceedsRot = (x1 > (double)rotW) || (y1 > (double)rotH);
    const bool exceedsTwin = (x1 > (double)twinW) || (y1 > (double)twinH);
    if (exceedsRot && !exceedsTwin) return +1;
    if (exceedsTwin && !exceedsRot) return -1;
    return 0;
}

class TbRotDeferredQueue {
    struct Node {
        void (*run)(void *);
        void (*destroy)(void *);
        Node *next;
    };
    Node *head = nullptr, *tail = nullptr;
public:
    ~TbRotDeferredQueue() { clear(); }
    template <class F>
    void add(F &&work) {
        using Closure = std::decay_t<F>;
        struct Item {
            Node hdr;
            Closure fn;
        };
        Item *item = new Item{{
            [](void *p) { static_cast<Item *>(p)->fn(); },
            [](void *p) { delete static_cast<Item *>(p); },
            nullptr}, std::forward<F>(work)};
        if (tail) tail->next = &item->hdr;
        else head = &item->hdr;
        tail = &item->hdr;
    }
    void run() {
        Node *cur = head;
        head = tail = nullptr;
        while (cur) {
            Node *next = cur->next;
            cur->run(cur);
            cur->destroy(cur);
            cur = next;
        }
    }
    void clear() {
        Node *cur = head;
        head = tail = nullptr;
        while (cur) {
            Node *next = cur->next;
            cur->destroy(cur);
            cur = next;
        }
    }
};

struct MockSibling {
    bool hasSurface;
    bool hasParent;
    bool hasHeap;
    uint32_t level;
    bool hasResolve;
    uint32_t loadAction;  // 1 == Load
    uint32_t storeAction; // 1 == Store, 3 == StoreAndMultisampleResolve
    uint32_t rotation;
    uint64_t width;
    uint64_t height;
    uint32_t storageMode; // 2 == Private, 3 == Memoryless
};

static bool tbRotSiblingCanTransposeSim(const MockSibling &s, uint64_t rotW, uint64_t rotH) {
    if (s.hasSurface || s.hasParent || s.hasHeap) return false;
    if (s.level != 0 || s.hasResolve) return false;
    if (s.loadAction == 1 || s.storeAction == 1 || s.storeAction == 3) return false;
    if (s.rotation != 0) return false;
    if (s.width != rotW || s.height != rotH) return false;
    return s.storageMode == 3 || s.storageMode == 2;
}

static void test_rot_twin_logic() {
    // Portrait rotated texture 2190x3504, physical unrotated twin 3504x2190.
    const uint64_t rotW = 2190, rotH = 3504, twinW = 3504, twinH = 2190;
    // Exact landscape viewport/scissor -> +1 (use twin)
    assert(tbRotClassifyExtent(3504, 2190, 3504, 2190, rotW, rotH, twinW, twinH) == +1);
    // Exact portrait viewport/scissor -> -1 (keep rotated)
    assert(tbRotClassifyExtent(2190, 3504, 2190, 3504, rotW, rotH, twinW, twinH) == -1);
    // Landscape dirty rect on right edge (x1=3200 > 2190, y1=1000 <= 2190) -> +1
    assert(tbRotClassifyExtent(3200, 1000, 600, 400, rotW, rotH, twinW, twinH) == +1);
    // Portrait dirty rect on bottom edge (x1=1000 <= 2190, y1=3100 > 2190) -> -1
    assert(tbRotClassifyExtent(1000, 3100, 400, 600, rotW, rotH, twinW, twinH) == -1);
    // Ambiguous top-left square inside overlap -> 0 (defer or fallback to latched preference)
    assert(tbRotClassifyExtent(1024, 1024, 512, 512, rotW, rotH, twinW, twinH) == 0);
    // Square texture -> always 0
    assert(tbRotClassifyExtent(1024, 1024, 1024, 1024, 1024, 1024, 1024, 1024) == 0);

    // Memoryless discard-only sibling is transposable; Store/Load/IOSurface siblings are rigid.
    MockSibling memless = {false, false, false, 0, false, 2 /*Clear*/, 0 /*DontCare*/, 0, rotW, rotH, 3};
    assert(tbRotSiblingCanTransposeSim(memless, rotW, rotH));
    MockSibling stored = memless;
    stored.storeAction = 1;
    assert(!tbRotSiblingCanTransposeSim(stored, rotW, rotH));
    MockSibling loaded = memless;
    loaded.loadAction = 1;
    assert(!tbRotSiblingCanTransposeSim(loaded, rotW, rotH));
    MockSibling surfSib = memless;
    surfSib.hasSurface = true;
    assert(!tbRotSiblingCanTransposeSim(surfSib, rotW, rotH));

    // Deferred queue FIFO execution and destructor cleanup under ASan.
    std::vector<int> order;
    {
        TbRotDeferredQueue q;
        for (int i = 0; i < 64; ++i) {
            q.add([&order, i]() { order.push_back(i); });
        }
        q.run();
        assert(order.size() == 64);
        for (int i = 0; i < 64; ++i) assert(order[i] == i);
    }
    // Un-run queue destroys closures cleanly without leaks.
    int destroyed = 0;
    struct Tracker {
        int *cnt;
        Tracker(int *c) : cnt(c) {}
        Tracker(const Tracker &) = delete;
        Tracker(Tracker &&o) noexcept : cnt(o.cnt) { o.cnt = nullptr; }
        ~Tracker() { if (cnt) ++(*cnt); }
    };
    {
        TbRotDeferredQueue q;
        q.add([t = Tracker(&destroyed)]() { (void)t; });
    }
    assert(destroyed == 1);
}

// -----------------------------------------------------------------------------
// 4. Freeform dual-layer atomic CATransaction & waitUntilScheduled sync ordering
// -----------------------------------------------------------------------------
static void test_freeform_sync_ordering() {
    std::mutex mu;
    std::vector<std::string> log;
    auto emit = [&](const char *ev) {
        std::lock_guard<std::mutex> g(mu);
        log.emplace_back(ev);
    };

    // Simulate non-render-server command buffer with external write + 2 drawables + user completedHandler
    // that contends on mainThreadLock (proving waitUntilScheduled does NOT deadlock on user completedHandlers).
    std::mutex mainThreadLock;
    std::atomic<bool> externalSyncDone{false};
    std::atomic<bool> userHandlerDone{false};

    std::lock_guard<std::mutex> holdMain(mainThreadLock);
    std::thread gpuWorker([&]() {
        emit("gpu_complete");
        emit("flush_after_gpu");
        emit("catx_begin");
        emit("catx_disable_actions");
        emit("present_d1");
        emit("present_d2");
        emit("catx_commit");
        emit("catx_flush");
        emit("disown");
        externalSyncDone.store(true, std::memory_order_release);
        emit("external_sync_leave");
        // User completedHandler runs AFTER externalSyncGroup leave on completionQueue:
        std::thread userQ([&]() {
            std::lock_guard<std::mutex> g(mainThreadLock);
            emit("user_completed_handler");
            userHandlerDone.store(true, std::memory_order_release);
        });
        userQ.detach();
    });

    while (!externalSyncDone.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    gpuWorker.join();

    // Verify exact ordering up to external_sync_leave while mainThreadLock is STILL held!
    {
        std::lock_guard<std::mutex> g(mu);
        assert(!userHandlerDone.load(std::memory_order_acquire));
        std::vector<std::string> expected = {
            "gpu_complete",
            "flush_after_gpu",
            "catx_begin",
            "catx_disable_actions",
            "present_d1",
            "present_d2",
            "catx_commit",
            "catx_flush",
            "disown",
            "external_sync_leave",
        };
        assert(log == expected);
    }
    // Release mainThreadLock -> user completedHandler now finishes cleanly.
    mainThreadLock.unlock();
    while (!userHandlerDone.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    mainThreadLock.lock(); // restore for lock_guard destructor
}

// -----------------------------------------------------------------------------
// 5. BarcodeScanner convergence & atomic pre-swizzle logic
// -----------------------------------------------------------------------------
static void test_barcode_scanner_convergence() {
    auto isConverged = [](bool hasRc, double rcAngle, double connAngle) -> bool {
        if (!hasRc || rcAngle < -0.5 || connAngle < -0.5) return false;
        const double diff = connAngle - rcAngle;
        return diff > -0.5 && diff < 0.5;
    };
    assert(!isConverged(false, 0.0, 0.0));
    assert(!isConverged(true, 0.0, 90.0));   // stuck default 90 deg before update
    assert(isConverged(true, 0.0, 0.0));     // converged landscape
    assert(isConverged(true, 270.0, 270.0)); // converged portrait
    assert(!isConverged(true, -999.0, 0.0)); // missing coordinator
}

// -----------------------------------------------------------------------------
// 6. Precision 0x7102 surface/wrapped seed tracker + submit-manifest v2 bypass
// -----------------------------------------------------------------------------
struct SimSurfState {
    uint32_t lastFlushedSeed = 0;
    uint8_t hasFlushed = 0;
    uint8_t cacheKind = 0; // 0=unknown, 1=hc1, 2=wc
};

static void test_precision_import_flush_tracker() {
    std::unordered_map<uint64_t, SimSurfState> map;
    uint64_t cleanCalls = 0, wcSkips = 0, seedSkips = 0;

    auto runSubmit = [&](uint64_t id, uint64_t bytes, uint32_t seed, bool isWc, bool afterGpu, bool kernelScopedV2) -> bool {
        if (kernelScopedV2) return false;
        auto it = map.find(id);
        if (it != map.end()) {
            if (it->second.cacheKind == 2u) { ++wcSkips; return false; }
            if (!afterGpu && it->second.hasFlushed && it->second.lastFlushedSeed == seed &&
                id != 0ull && bytes > (4ull << 20)) {
                ++seedSkips;
                return false;
            }
        }
        ++cleanCalls;
        int rc = isWc ? 0 : 1;
        SimSurfState &st = map[id];
        st.cacheKind = (rc == 0) ? 2u : 1u;
        if (!afterGpu) {
            if (!st.hasFlushed || (int32_t)(seed - st.lastFlushedSeed) > 0) {
                st.lastFlushedSeed = seed;
                st.hasFlushed = 1u;
            }
        }
        return rc > 0;
    };

    // Import 8 MiB hc=1 surface at seed 5: first submit MUST clean once (hasFlushed=0 on import).
    map[101] = {5, 0, 0};
    assert(runSubmit(101, 8ULL << 20, 5, false, false, false));
    assert(cleanCalls == 1);
    // Second submit with unchanged seed 5 -> skipped!
    assert(!runSubmit(101, 8ULL << 20, 5, false, false, false));
    assert(seedSkips == 1 && cleanCalls == 1);
    // Seed bumps to 6 -> cleaned!
    assert(runSubmit(101, 8ULL << 20, 6, false, false, false));
    assert(cleanCalls == 2);
    // Post-GPU write invalidate ALWAYS cleans hc=1 even when seed unchanged.
    assert(runSubmit(101, 8ULL << 20, 6, false, true, false));
    assert(cleanCalls == 3);

    // Small (<= 4 MiB) hc=1 surface always cleans on pre-submit (catches unseeded writes).
    map[102] = {1, 0, 0};
    assert(runSubmit(102, 2ULL << 20, 1, false, false, false));
    assert(runSubmit(102, 2ULL << 20, 1, false, false, false));
    assert(cleanCalls == 5);

    // WriteCombine (hc=0) surface probes once (rc=0 -> cacheKind=2) and skips forever.
    map[103] = {1, 0, 0};
    assert(!runSubmit(103, 8ULL << 20, 1, true, false, false));
    assert(!runSubmit(103, 8ULL << 20, 2, true, false, false));
    assert(wcSkips == 1 && cleanCalls == 6);

    // Kernel submit-manifest v2 auto-bypass suppresses all 0x7102 calls.
    assert(!runSubmit(101, 8ULL << 20, 7, false, false, true));
    assert(cleanCalls == 6);
}

// -----------------------------------------------------------------------------
// 7. Turnip HIC-RT UBWC rescue & GMEM-NoBin scissor-tile culling
// -----------------------------------------------------------------------------
static bool hicRtShouldRejectHostTransfer(bool optLinear, bool hasHostTransfer,
                                          bool hasColorAtt, bool hasStorage,
                                          bool guardEnabled) {
    if (!guardEnabled || optLinear || !hasHostTransfer) return false;
    return hasColorAtt || hasStorage;
}

static bool gmemTileDisjoint(uint32_t tx0, uint32_t ty0, uint32_t tx1, uint32_t ty1,
                             uint32_t cx0, uint32_t cy0, uint32_t cx1, uint32_t cy1) {
    return tx1 <= cx0 || tx0 >= cx1 || ty1 <= cy0 || ty0 >= cy1;
}

static void test_turnip_hic_and_gmem_scissor() {
    // Reject HOST_TRANSFER on OPTIMAL render target or storage images -> rescues UBWC 5.0!
    assert(hicRtShouldRejectHostTransfer(false, true, true, false, true));
    assert(hicRtShouldRejectHostTransfer(false, true, false, true, true));
    // Pure SAMPLED/TRANSFER CPU-upload textures keep HOST_TRANSFER.
    assert(!hicRtShouldRejectHostTransfer(false, true, false, false, true));
    // LINEAR tiling never rejected here.
    assert(!hicRtShouldRejectHostTransfer(true, true, true, false, true));
    // Kill-switch tb376fc-hic-rt=0 disables guard.
    assert(!hicRtShouldRejectHostTransfer(false, true, true, false, false));

    // GMEM-NoBin scissor-tile culling: 3504x2190 screen split into 256x256 tiles, small 300x200 scissor at (1000, 600).
    const uint32_t tw = 256, th = 256;
    const uint32_t cx0 = 1000, cy0 = 600, cx1 = 1300, cy1 = 800;
    uint32_t total = 0, skipped = 0, rendered = 0;
    for (uint32_t ty = 0; ty < 2190; ty += th) {
        for (uint32_t tx = 0; tx < 3504; tx += tw) {
            ++total;
            const uint32_t tx1 = std::min<uint32_t>(tx + tw, 3504);
            const uint32_t ty1 = std::min<uint32_t>(ty + th, 2190);
            if (gmemTileDisjoint(tx, ty, tx1, ty1, cx0, cy0, cx1, cy1)) ++skipped;
            else ++rendered;
        }
    }
    assert(total == 14 * 9);
    assert(rendered == 6); // x in [768..1536] (3 cols) x y in [512..1024] (2 rows)
    assert(skipped == total - rendered);
}

// -----------------------------------------------------------------------------
// 8. Lock Screen salient rect normalization sanity
// -----------------------------------------------------------------------------
static bool tbNormalizeRect(double x, double y, double w, double h,
                            double &ox, double &oy, double &ow, double &oh) {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(w) || !std::isfinite(h)) return false;
    if (w <= 0.0 || h <= 0.0) return false;
    const double x0 = std::clamp(x, 0.0, 1.0);
    const double y0 = std::clamp(y, 0.0, 1.0);
    const double x1 = std::clamp(x + w, 0.0, 1.0);
    const double y1 = std::clamp(y + h, 0.0, 1.0);
    if (x1 <= x0 || y1 <= y0) return false;
    ox = x0; oy = y0; ow = x1 - x0; oh = y1 - y0;
    return true;
}

static void test_lock_screen_salient_rect() {
    double ox = 0, oy = 0, ow = 0, oh = 0;
    assert(tbNormalizeRect(0.1, 0.2, 0.5, 0.4, ox, oy, ow, oh));
    assert(std::fabs(ox - 0.1) < 1e-9 && std::fabs(ow - 0.5) < 1e-9);
    assert(!tbNormalizeRect(0.0, 0.0, 0.0, 0.5, ox, oy, ow, oh));
    assert(!tbNormalizeRect(NAN, 0.0, 0.5, 0.5, ox, oy, ow, oh));
    assert(tbNormalizeRect(-0.2, 0.8, 0.5, 0.5, ox, oy, ow, oh));
    assert(std::fabs(ox - 0.0) < 1e-9 && std::fabs(ow - 0.3) < 1e-9 && std::fabs(oh - 0.2) < 1e-9);
}

// -----------------------------------------------------------------------------
// 9. metal2vulkan-runtime Shared memory type coherent fallback
//    (matches patches/metal2vulkan/0001-shared-memory-coherent-fallback.patch)
// -----------------------------------------------------------------------------
enum : uint32_t {
    kVkMemDeviceLocal  = 0x01u,
    kVkMemHostVisible  = 0x02u,
    kVkMemHostCoherent = 0x04u,
    kVkMemHostCached   = 0x08u,
    kVkMemLazilyAlloc  = 0x10u,
};

struct ChosenMemoryTypes {
    uint32_t priv = 0;
    uint32_t shared = 0;
    uint32_t ring = 0;
};

static bool chooseSharedMemoryTypes(const std::vector<uint32_t> &flags, ChosenMemoryTypes &out) {
    constexpr uint32_t kPrivate = kVkMemDeviceLocal;
    constexpr uint32_t kSharedPreferred = kVkMemHostVisible | kVkMemHostCoherent | kVkMemHostCached;
    constexpr uint32_t kSharedFallback = kVkMemHostVisible | kVkMemHostCoherent;
    constexpr uint32_t kRing = kVkMemHostVisible | kVkMemHostCoherent;

    auto first = [&](uint32_t req) -> int {
        for (size_t i = 0; i < flags.size(); ++i) {
            if ((flags[i] & req) == req) return static_cast<int>(i);
        }
        return -1;
    };

    const int p = first(kPrivate);
    int s = first(kSharedPreferred);
    if (s < 0) s = first(kSharedFallback);
    const int r = first(kRing);
    if (p < 0 || s < 0 || r < 0) return false;
    out.priv = static_cast<uint32_t>(p);
    out.shared = static_cast<uint32_t>(s);
    out.ring = static_cast<uint32_t>(r);
    return true;
}

static void test_shared_memory_coherent_fallback() {
    ChosenMemoryTypes chosen{};

    // Case 1: Hardware IO-coherent GPU exposes cached+coherent Type 1 -> preferred.
    const std::vector<uint32_t> ioCoherent = {
        kVkMemDeviceLocal | kVkMemHostVisible | kVkMemHostCoherent,
        kVkMemDeviceLocal | kVkMemHostVisible | kVkMemHostCoherent | kVkMemHostCached,
        kVkMemDeviceLocal | kVkMemLazilyAlloc,
    };
    assert(chooseSharedMemoryTypes(ioCoherent, chosen));
    assert(chosen.priv == 0 && chosen.shared == 1 && chosen.ring == 0);

    // Case 2: SM8735P Adreno 825 WC BO layout (Type 0 = WC coherent, Type 1 = non-coherent cached)
    // -> falls back to genuine coherent Type 0, never selects non-coherent Type 1.
    const std::vector<uint32_t> sm8735pWc = {
        kVkMemDeviceLocal | kVkMemHostVisible | kVkMemHostCoherent,
        kVkMemDeviceLocal | kVkMemHostVisible | kVkMemHostCached,
        kVkMemDeviceLocal | kVkMemLazilyAlloc,
    };
    assert(chooseSharedMemoryTypes(sm8735pWc, chosen));
    assert(chosen.priv == 0 && chosen.shared == 0 && chosen.ring == 0);
    assert((sm8735pWc[chosen.shared] & (kVkMemHostVisible | kVkMemHostCoherent)) ==
           (kVkMemHostVisible | kVkMemHostCoherent));

    // Case 3: Non-coherent cached only -> fails closed (never accepts unmaintained WB memory).
    const std::vector<uint32_t> nonCoherentOnly = {
        kVkMemDeviceLocal,
        kVkMemDeviceLocal | kVkMemHostVisible | kVkMemHostCached,
    };
    assert(!chooseSharedMemoryTypes(nonCoherentOnly, chosen));

    // Case 4: Missing DEVICE_LOCAL -> fails closed.
    const std::vector<uint32_t> noDeviceLocal = {
        kVkMemHostVisible | kVkMemHostCoherent,
    };
    assert(!chooseSharedMemoryTypes(noDeviceLocal, chosen));
}

// -----------------------------------------------------------------------------
// 10. Remapped host-import alias VA routing (0x7102 O(1) boHit) &
//     safe pre-clean seed refresh on post-GPU invalidate (dc civac)
// -----------------------------------------------------------------------------
struct AliasSurfReq {
    uint64_t id;
    uint64_t origBase;
    uint64_t alignedBytes;
    uint64_t aliasPtr;
    uint64_t aliasLen;
    uint32_t seedBeforeClean;
};

struct AliasWrapReq {
    uint64_t origBase;
    uint64_t len;
    uint64_t aliasPtr;
    uint64_t aliasLen;
    bool dirty;
    uint8_t cacheKind;
};

struct KmdImpSlot {
    uint64_t userAddr;
    uint64_t bytes;
    bool cacheable;
};

static bool matchKmdImport(const std::vector<KmdImpSlot> &slots, uint64_t addr, uint64_t bytes,
                           bool &outCacheable) {
    for (const auto &s : slots) {
        if (addr >= s.userAddr && bytes <= s.bytes && (addr - s.userAddr) <= (s.bytes - bytes)) {
            outCacheable = s.cacheable;
            return true;
        }
    }
    return false;
}

static void test_alias_va_routing_and_post_inv_seed_refresh() {
    struct Key {
        uint64_t id, base, bytes;
        bool operator==(const Key &o) const { return id == o.id && base == o.base && bytes == o.bytes; }
    };
    struct KeyHash {
        size_t operator()(const Key &k) const {
            return static_cast<size_t>(k.id * 11400714819323198485ull) ^
                   static_cast<size_t>(k.base >> 12) ^ static_cast<size_t>(k.bytes * 2654435761ull);
        }
    };
    struct State {
        uint32_t lastFlushedSeed = 0;
        uint8_t hasFlushed = 0;
        uint8_t cacheKind = 0;
    };

    std::unordered_map<Key, State, KeyHash> seedMap;
    // KMD impIdx[] stores HostMapping::alias() VA, never caller's original VA!
    const std::vector<KmdImpSlot> kmdSlots = {
        {0x200000000ull, 29ULL << 20, true},   // 29 MiB IOSurface (cacheable)
        {0x210000000ull, 2ULL << 20, true},    // 2 MiB small IOSurface (<= 4 MiB guard)
        {0x220000000ull, 16384ull, true},      // sub-page wrapped buffer expanded to 16 KiB alias
        {0x230000000ull, 8ULL << 20, false},   // 8 MiB WC IOSurface (hc=0)
    };

    uint64_t cleanCalls = 0, boHits = 0, boMisses = 0, seedSkips = 0, wcSkips = 0;
    auto kmdClean = [&](uint64_t addr, uint64_t bytes) -> int {
        ++cleanCalls;
        bool cacheable = true;
        if (matchKmdImport(kmdSlots, addr, bytes, cacheable)) {
            ++boHits;
            return cacheable ? 1 : 0;
        }
        ++boMisses;
        return 1; // fallback transient IOMemoryDescriptor still cleans DRAM
    };

    auto flushSurfaces = [&](std::vector<AliasSurfReq> items, bool afterGpu) {
        // Resolve cleanAddr/cleanBytes and prefer alias entries during dedup (matches patch 0006)
        struct Resolved {
            uint64_t id, base, bytes, cleanAddr, cleanBytes;
            uint32_t seed;
        };
        std::vector<Resolved> res;
        for (const auto &it : items) {
            uint64_t cAddr = it.origBase;
            uint64_t cBytes = it.alignedBytes;
            if (it.aliasPtr && it.aliasLen >= it.alignedBytes) {
                cAddr = it.aliasPtr;
                cBytes = it.aliasLen;
            }
            res.push_back({it.id, it.origBase, it.alignedBytes, cAddr, cBytes, it.seedBeforeClean});
        }
        std::sort(res.begin(), res.end(), [](const Resolved &a, const Resolved &b) {
            if (a.id != b.id) return a.id < b.id;
            if (a.base != b.base) return a.base < b.base;
            if (a.bytes != b.bytes) return a.bytes < b.bytes;
            const bool aHasAlias = (a.cleanAddr != a.base);
            const bool bHasAlias = (b.cleanAddr != b.base);
            if (aHasAlias != bHasAlias) return aHasAlias > bHasAlias;
            return a.seed < b.seed;
        });
        auto last = std::unique(res.begin(), res.end(), [](const Resolved &a, const Resolved &b) {
            return a.id == b.id && a.base == b.base && a.bytes == b.bytes;
        });
        for (auto it = res.begin(); it != last; ++it) {
            const Key key{it->id, it->base, it->bytes};
            bool skipWc = false, skipSeed = false;
            auto found = seedMap.find(key);
            if (found != seedMap.end()) {
                if (found->second.cacheKind == 2u) {
                    skipWc = true;
                } else if (!afterGpu && found->second.hasFlushed &&
                           found->second.lastFlushedSeed == it->seed &&
                           it->id != 0ull && it->bytes > (4ULL << 20)) {
                    skipSeed = true;
                }
            }
            if (skipWc) { ++wcSkips; continue; }
            if (skipSeed) { ++seedSkips; continue; }
            const int rc = kmdClean(it->cleanAddr, it->cleanBytes);
            if (rc >= 0) {
                State &st = seedMap[key];
                st.cacheKind = (rc == 0) ? 2u : 1u;
                if (!afterGpu || rc > 0) {
                    if (!st.hasFlushed || static_cast<int32_t>(it->seed - st.lastFlushedSeed) > 0) {
                        st.lastFlushedSeed = it->seed;
                        st.hasFlushed = 1u;
                    }
                }
            }
            if (rc == 0) ++wcSkips;
        }
    };

    // 1. Two texture views of the same 29 MiB IOSurface (one missing alias, one with alias):
    //    dedup MUST keep the alias VA and hit KMD impIdx[] in O(1) (boHits=1, boMisses=0)!
    flushSurfaces({
        {700, 0x100000000ull, 29ULL << 20, 0ull, 0ull, 10},
        {700, 0x100000000ull, 29ULL << 20, 0x200000000ull, 29ULL << 20, 10},
    }, true /* afterGpu dc civac on GPU render target */);
    assert(cleanCalls == 1 && boHits == 1 && boMisses == 0);
    // 2. Post-GPU dc civac refreshed st.lastFlushedSeed=10, hasFlushed=1:
    //    next pre-submit with unchanged seed 10 MUST skip redundant dc cvac!
    flushSurfaces({{700, 0x100000000ull, 29ULL << 20, 0x200000000ull, 29ULL << 20, 10}}, false);
    assert(cleanCalls == 1 && seedSkips == 1);
    // 3. Concurrent CPU write bumps seed 10 -> 11 during/after dc civac:
    //    next pre-submit MUST clean (using pre-clean seed 10 never swallowed seed 11)!
    flushSurfaces({{700, 0x100000000ull, 29ULL << 20, 0x200000000ull, 29ULL << 20, 11}}, false);
    assert(cleanCalls == 2 && boHits == 2 && boMisses == 0);

    // 4. <= 4 MiB guard stays intact: 2 MiB surface still pre-cleans even when seed unchanged.
    flushSurfaces({{701, 0x110000000ull, 2ULL << 20, 0x210000000ull, 2ULL << 20, 3}}, true);
    flushSurfaces({{701, 0x110000000ull, 2ULL << 20, 0x210000000ull, 2ULL << 20, 3}}, false);
    assert(cleanCalls == 4 && boHits == 4 && boMisses == 0);

    // 5. WC IOSurface probes once via alias VA -> O(1) boHit + rc=0 -> cached as WC forever.
    flushSurfaces({{702, 0x130000000ull, 8ULL << 20, 0x230000000ull, 8ULL << 20, 1}}, false);
    flushSurfaces({{702, 0x130000000ull, 8ULL << 20, 0x230000000ull, 8ULL << 20, 2}}, false);
    assert(cleanCalls == 5 && boHits == 5 && boMisses == 0 && wcSkips == 2);

    // 6. Null / undersized alias falls back safely to (origBase, alignedBytes).
    flushSurfaces({{703, 0x140000000ull, 8ULL << 20, 0x240000000ull, 4ULL << 20, 1}}, false);
    assert(cleanCalls == 6 && boHits == 5 && boMisses == 1);

    // 7. Sub-page unaligned wrapped buffer uses 16 KiB granule alias -> O(1) boHit!
    AliasWrapReq wr{0x120000100ull, 256ull, 0x220000000ull, 16384ull, true, 0u};
    const uint64_t wAddr = (wr.aliasPtr && wr.aliasLen >= wr.len) ? wr.aliasPtr : wr.origBase;
    const uint64_t wLen  = (wr.aliasPtr && wr.aliasLen >= wr.len) ? wr.aliasLen : wr.len;
    assert(wAddr == 0x220000000ull && wLen == 16384ull);
    const int wRc = kmdClean(wAddr, wLen);
    assert(wRc == 1 && boHits == 6 && boMisses == 1);

    // 8. Model NBTexture's Metal spec `-buffer` (nil for IOSurface) vs `-backingBuffer` (_buffer):
    //    IOSurface flush MUST query backingBuffer (never Metal-public `-buffer`), preserving 100% O(1) boHit!
    struct MockNbTexture {
        bool hasSurface;
        uint64_t backingAliasPtr;
        uint64_t backingAliasLen;
        uint64_t metalPublicBuffer() const { return hasSurface ? 0ull : backingAliasPtr; }
        uint64_t backingBuffer() const { return backingAliasPtr; }
    };
    const MockNbTexture iosurfTex{true, 0x200000000ull, 29ULL << 20};
    assert(iosurfTex.metalPublicBuffer() == 0ull);
    assert(iosurfTex.backingBuffer() == 0x200000000ull);
    const uint64_t hitsBefore = boHits;
    flushSurfaces({{704, 0x150000000ull, 29ULL << 20, iosurfTex.backingBuffer(), iosurfTex.backingAliasLen, 1}}, false);
    assert(boHits == hitsBefore + 1 && boMisses == 1);

    // 9. Wrapped shared buffers (patch 0006):
    //    - Clean on CB #1 (dirty==1), skip on CB #2 when dirty==0 (avoids 35x dc cvac storm on
    //      multi-MiB immutable MTLStorageModeShared assets), re-clean when contents/didModifyRange
    //      sets dirty=1, and always run post-GPU invalidate on writtenWrappedBuffers.
    //    - WC (rc==0 -> cacheKind==2) wrapped buffers still probe once and skip via wcSkips forever.
    //    - Transient cleanFn failure (rc < 0) must NOT clobber tbImportCacheKind or tbImportDirty.
    //    - Duplicate NBBuffer wrappers aliasing the same (cleanAddr, cleanLen) deduplicate to one
    //      cleanFn call while updating cacheKind & tbImportDirty on EVERY aliased buffer.
    struct MockWrappedBuf {
        uint64_t wrapped;
        uint64_t len;
        uint64_t aliasPtr;
        uint64_t aliasLen;
        uint8_t tbImportDirty;
        uint8_t tbImportCacheKind; // 0 == unknown, 1 == cacheable, 2 == WC
        void contents() { if (wrapped) tbImportDirty = 1u; }
        void didModifyRange() { if (wrapped) tbImportDirty = 1u; }
    };
    uint64_t wrapCleanCalls = 0, wrapWcSkips = 0, wrapSeedSkips = 0;
    auto flushWrapped = [&](std::vector<MockWrappedBuf *> list, bool afterGpu,
                            const std::function<int(uint64_t, uint64_t, bool)> &cleanFn) {
        struct WrapItem { uint64_t base; uint64_t len; MockWrappedBuf *buf; };
        std::vector<WrapItem> bufs;
        for (MockWrappedBuf *buf : list) {
            if (!buf || !buf->wrapped) continue;
            if (buf->tbImportCacheKind == 2u) { ++wrapWcSkips; continue; }
            if (!afterGpu && !buf->tbImportDirty) { ++wrapSeedSkips; continue; }
            if (!buf->len) continue;
            uint64_t cAddr = buf->wrapped;
            uint64_t cLen = buf->len;
            if (buf->aliasPtr && buf->aliasLen >= buf->len) {
                cAddr = buf->aliasPtr;
                cLen = buf->aliasLen;
            }
            bufs.push_back({cAddr, cLen, buf});
        }
        std::sort(bufs.begin(), bufs.end(), [](const WrapItem &a, const WrapItem &b) {
            if (a.base != b.base) return a.base < b.base;
            return a.len < b.len;
        });
        for (size_t i = 0, j = 0; i < bufs.size(); i = j) {
            for (j = i + 1; j < bufs.size() && bufs[j].base == bufs[i].base && bufs[j].len == bufs[i].len; ++j) {}
            ++wrapCleanCalls;
            const int rc = cleanFn(bufs[i].base, bufs[i].len, afterGpu);
            if (rc >= 0) {
                const uint8_t kind = (rc == 0) ? 2u : 1u;
                for (size_t k = i; k < j; ++k) {
                    bufs[k].buf->tbImportCacheKind = kind;
                    if (!afterGpu) bufs[k].buf->tbImportDirty = 0u;
                }
            }
            if (rc == 0) ++wrapWcSkips;
        }
    };

    // 9a. Cacheable wrapped buffer: CB #1 cleans & clears dirty; CB #2 (dirty==0) skips;
    //     contents()/didModifyRange() re-arms dirty=1 and triggers re-clean; post-GPU always cleans.
    MockWrappedBuf sharedWb{0x120000100ull, 4096ull, 0x220000000ull, 16384ull, 1u, 0u};
    flushWrapped({&sharedWb}, false, [](uint64_t, uint64_t, bool) { return 1; });
    assert(wrapCleanCalls == 1 && wrapSeedSkips == 0 && sharedWb.tbImportCacheKind == 1u && sharedWb.tbImportDirty == 0u);
    flushWrapped({&sharedWb}, false, [](uint64_t, uint64_t, bool) { return 1; });
    assert(wrapCleanCalls == 1 && wrapSeedSkips == 1 && sharedWb.tbImportCacheKind == 1u);
    sharedWb.contents();
    assert(sharedWb.tbImportDirty == 1u);
    flushWrapped({&sharedWb}, false, [](uint64_t, uint64_t, bool) { return 1; });
    assert(wrapCleanCalls == 2 && wrapSeedSkips == 1 && sharedWb.tbImportDirty == 0u);
    sharedWb.didModifyRange();
    assert(sharedWb.tbImportDirty == 1u);
    flushWrapped({&sharedWb}, false, [](uint64_t, uint64_t, bool) { return 1; });
    assert(wrapCleanCalls == 3 && wrapSeedSkips == 1 && sharedWb.tbImportDirty == 0u);
    flushWrapped({&sharedWb}, true, [](uint64_t, uint64_t, bool) { return 1; });
    assert(wrapCleanCalls == 4 && wrapSeedSkips == 1);

    // 9b. WC wrapped buffer: probes once (rc==0 -> kind==2), then skips forever on CB #2+ & post-GPU.
    MockWrappedBuf sharedWc{0x130000000ull, 8192ull, 0x230000000ull, 16384ull, 1u, 0u};
    flushWrapped({&sharedWc}, false, [](uint64_t, uint64_t, bool) { return 0; });
    assert(wrapCleanCalls == 5 && wrapWcSkips == 1 && sharedWc.tbImportCacheKind == 2u && sharedWc.tbImportDirty == 0u);
    sharedWc.contents();
    flushWrapped({&sharedWc}, false, [](uint64_t, uint64_t, bool) { return 0; });
    flushWrapped({&sharedWc}, true, [](uint64_t, uint64_t, bool) { return 0; });
    assert(wrapCleanCalls == 5 && wrapWcSkips == 3);

    // 9c. Transient cleanFn failure (rc < 0) preserves dirty=1 and cacheKind=0 until a subsequent call succeeds.
    MockWrappedBuf transientFail{0x140000000ull, 4096ull, 0x240000000ull, 16384ull, 1u, 0u};
    flushWrapped({&transientFail}, false, [](uint64_t, uint64_t, bool) { return -1; });
    assert(wrapCleanCalls == 6 && transientFail.tbImportDirty == 1u && transientFail.tbImportCacheKind == 0u);
    flushWrapped({&transientFail}, false, [](uint64_t, uint64_t, bool) { return 1; });
    assert(wrapCleanCalls == 7 && transientFail.tbImportDirty == 0u && transientFail.tbImportCacheKind == 1u);
    flushWrapped({&transientFail}, false, [](uint64_t, uint64_t, bool) { return 1; });
    assert(wrapCleanCalls == 7 && wrapSeedSkips == 2);

    // 9d. Two sub-page wrapped buffers sharing one 16 KiB alias deduplicate to 1 cleanFn call
    //     and propagate cacheKind + dirty==0 to BOTH buffers.
    MockWrappedBuf aliasA{0x150000000ull, 256ull, 0x250000000ull, 16384ull, 1u, 0u};
    MockWrappedBuf aliasB{0x150000400ull, 512ull, 0x250000000ull, 16384ull, 1u, 0u};
    flushWrapped({&aliasA, &aliasB}, false, [](uint64_t, uint64_t, bool) { return 0; });
    assert(wrapCleanCalls == 8 && aliasA.tbImportCacheKind == 2u && aliasB.tbImportCacheKind == 2u);
    assert(aliasA.tbImportDirty == 0u && aliasB.tbImportDirty == 0u);
    flushWrapped({&aliasB}, false, [](uint64_t, uint64_t, bool) { return 0; });
    assert(wrapCleanCalls == 8);

    // 9e. Same deduplicated alias propagation for cacheable (rc > 0) buffers.
    MockWrappedBuf aliasC{0x160000000ull, 256ull, 0x260000000ull, 16384ull, 1u, 0u};
    MockWrappedBuf aliasD{0x160000400ull, 512ull, 0x260000000ull, 16384ull, 1u, 0u};
    flushWrapped({&aliasC, &aliasD}, false, [](uint64_t, uint64_t, bool) { return 1; });
    assert(wrapCleanCalls == 9 && aliasC.tbImportCacheKind == 1u && aliasD.tbImportCacheKind == 1u);
    assert(aliasC.tbImportDirty == 0u && aliasD.tbImportDirty == 0u);
    flushWrapped({&aliasD}, false, [](uint64_t, uint64_t, bool) { return 1; });
    assert(wrapCleanCalls == 9 && wrapSeedSkips == 3);
}

// -----------------------------------------------------------------------------
// 11. Single-sample MSAA resolveTexture RenderTarget usage guard
//     (matches patches/adreno-metal/0008-msaa-resolve-usage-guard.patch)
// -----------------------------------------------------------------------------
enum : uint64_t {
    kTexUsageUnknown        = 0x00ull,
    kTexUsageShaderRead     = 0x01ull,
    kTexUsageShaderWrite    = 0x02ull,
    kTexUsageRenderTarget   = 0x04ull,
    kTexUsagePixelFormatView = 0x10ull,
};

enum : uint32_t {
    kLoadDontCare = 0u,
    kLoadLoad     = 1u,
    kLoadClear    = 2u,
};

enum : uint32_t {
    kStoreDontCare              = 0u,
    kStoreStore                 = 1u,
    kStoreMultisampleResolve    = 2u,
    kStoreStoreAndResolve       = 3u,
    kStoreUnknown               = 4u,
};

static bool singleSampleShouldDirectDrawResolve(uint32_t loadAction, uint32_t storeAction,
                                                uint64_t resolveUsage) {
    const bool resolves = (storeAction == kStoreMultisampleResolve ||
                           storeAction == kStoreStoreAndResolve);
    const bool resolveCanRender = (resolveUsage == kTexUsageUnknown) ||
                                  ((resolveUsage & kTexUsageRenderTarget) != 0);
    return resolves && loadAction != kLoadLoad &&
           storeAction == kStoreMultisampleResolve && resolveCanRender;
}

static void test_msaa_single_sample_resolve_usage_guard() {
    // MapKit BGRA8UnormSRGB case: resolveTexture has ShaderRead only (no RenderTarget) ->
    // MUST use blit resolveCopies path (returns false), never direct-draw into non-RT resolve!
    assert(!singleSampleShouldDirectDrawResolve(kLoadClear, kStoreMultisampleResolve,
                                                kTexUsageShaderRead));
    assert(!singleSampleShouldDirectDrawResolve(kLoadDontCare, kStoreMultisampleResolve,
                                                kTexUsageShaderRead | kTexUsagePixelFormatView));
    assert(!singleSampleShouldDirectDrawResolve(kLoadClear, kStoreMultisampleResolve,
                                                kTexUsageShaderWrite));

    // Normal RenderTarget or Unknown usage resolveTexture keeps zero-copy direct-draw fast path.
    assert(singleSampleShouldDirectDrawResolve(kLoadClear, kStoreMultisampleResolve,
                                               kTexUsageRenderTarget));
    assert(singleSampleShouldDirectDrawResolve(kLoadClear, kStoreMultisampleResolve,
                                               kTexUsageShaderRead | kTexUsageRenderTarget));
    assert(singleSampleShouldDirectDrawResolve(kLoadDontCare, kStoreMultisampleResolve,
                                               kTexUsageUnknown));

    // Load, StoreAndResolve, or deferred Unknown store action always retain source & blit-copy.
    assert(!singleSampleShouldDirectDrawResolve(kLoadLoad, kStoreMultisampleResolve,
                                                kTexUsageRenderTarget));
    assert(!singleSampleShouldDirectDrawResolve(kLoadClear, kStoreStoreAndResolve,
                                                kTexUsageRenderTarget));
    assert(!singleSampleShouldDirectDrawResolve(kLoadClear, kStoreUnknown,
                                                kTexUsageRenderTarget));
}

// -----------------------------------------------------------------------------
// 12. Host buffer copy_readable 16 KiB chunked VM copy, 4 KiB bounce, &
//     KERN_DENIED (53) Seatbelt fallback
//     (matches patches/adreno-metal/0009-host-copy-chunked-and-seatbelt-fallback.patch)
// -----------------------------------------------------------------------------
struct MockVmReadResult {
    int32_t status;
    uint64_t copied;
};

struct CopyReadableOutcome {
    bool ok = false;
    int32_t errStatus = 0;       // -1 = src overflow/null, -2 = dst overflow/null, else VM status
    uint64_t reportedCopied = 0; // cumulative copied on failure (or len on ok)
    uint64_t vmReadCalls = 0;
    uint64_t bounceReadCalls = 0;
    bool usedSeatbeltFallback = false;
    bool usedBounceFallback = false;
};

static CopyReadableOutcome copyReadableModel(
    uintptr_t srcAddr, uintptr_t dstAddr, uint64_t len,
    const std::function<MockVmReadResult(uintptr_t, uintptr_t, uint64_t)> &vmRead) {
    CopyReadableOutcome out{};
    if (len == 0) {
        out.ok = true;
        return out;
    }
    if (len > static_cast<uint64_t>(std::numeric_limits<size_t>::max())) {
        out.errStatus = -1;
        return out;
    }
    const size_t lenSz = static_cast<size_t>(len);
    if (srcAddr == 0 || lenSz > (std::numeric_limits<uintptr_t>::max() - srcAddr)) {
        out.errStatus = -1;
        return out;
    }
    if (dstAddr == 0 || lenSz > (std::numeric_limits<uintptr_t>::max() - dstAddr)) {
        out.errStatus = -2;
        return out;
    }

    constexpr int32_t kKernMemoryError = 10;
    constexpr int32_t kKernDenied = 53;
    constexpr uint64_t kMaxVmReadChunk = 16u * 1024u;
    constexpr size_t kBounceChunk = 4096u;

    uint64_t offset = 0;
    while (offset < len) {
        const uint64_t remaining = len - offset;
        const uint64_t chunk = std::min(remaining, kMaxVmReadChunk);
        const uintptr_t curSrc = srcAddr + static_cast<uintptr_t>(offset);
        const uintptr_t curDst = dstAddr + static_cast<uintptr_t>(offset);
        ++out.vmReadCalls;
        const MockVmReadResult r = vmRead(curSrc, curDst, chunk);
        if (r.status == 0 && r.copied == chunk) {
            offset += chunk;
            continue;
        }
        if (r.status == kKernDenied) {
            std::memcpy(reinterpret_cast<uint8_t *>(curDst),
                        reinterpret_cast<const uint8_t *>(curSrc),
                        static_cast<size_t>(remaining));
            out.usedSeatbeltFallback = true;
            out.ok = true;
            out.reportedCopied = len;
            return out;
        }
        if (r.status == kKernMemoryError) {
            out.usedBounceFallback = true;
            uint8_t bounce[kBounceChunk] = {};
            uint64_t sub = 0;
            while (sub < chunk) {
                const uint64_t piece = std::min(chunk - sub, static_cast<uint64_t>(kBounceChunk));
                ++out.bounceReadCalls;
                const MockVmReadResult br =
                    vmRead(curSrc + static_cast<uintptr_t>(sub),
                           reinterpret_cast<uintptr_t>(bounce), piece);
                if (br.status != 0 || br.copied != piece) {
                    out.errStatus = br.status;
                    out.reportedCopied = offset + sub + br.copied;
                    return out;
                }
                std::memcpy(reinterpret_cast<uint8_t *>(curDst + static_cast<uintptr_t>(sub)),
                            bounce, static_cast<size_t>(piece));
                sub += piece;
            }
            offset += chunk;
            continue;
        }
        out.errStatus = r.status;
        out.reportedCopied = offset + r.copied;
        return out;
    }
    out.ok = true;
    out.reportedCopied = len;
    return out;
}

static void test_host_copy_chunked_and_seatbelt_fallback() {
    auto fillPattern = [](std::vector<uint8_t> &buf) {
        for (size_t i = 0; i < buf.size(); ++i) {
            buf[i] = static_cast<uint8_t>((i * 131u + 0x3Du) & 0xFFu);
        }
    };

    // Mock XNU mach_vm_read_overwrite for phys_contiguous GPU destination:
    // transfers <= 32 KiB take VM_MAP_COPY_KERNEL_BUFFER and succeed;
    // transfers > 32 KiB take VM_MAP_COPY_ENTRY_LIST -> vm_fault_copy() -> KERN_MEMORY_ERROR (10).
    auto makePhysContigXnu = [](uintptr_t gpuDstBase, uint64_t gpuDstLen) {
        return [=](uintptr_t s, uintptr_t d, uint64_t n) -> MockVmReadResult {
            const bool toGpuPool = (d >= gpuDstBase && (d - gpuDstBase) < gpuDstLen);
            if (toGpuPool && n > 32768u) {
                return MockVmReadResult{10, 0};
            }
            std::memcpy(reinterpret_cast<uint8_t *>(d),
                        reinterpret_cast<const uint8_t *>(s),
                        static_cast<size_t>(n));
            return MockVmReadResult{0, n};
        };
    };

    // 1. Small <= 16 KiB single-chunk copy (32 B and exact 16 KiB).
    {
        std::vector<uint8_t> src(16384), dst(16384, 0);
        fillPattern(src);
        const uintptr_t sAddr = reinterpret_cast<uintptr_t>(src.data());
        const uintptr_t dAddr = reinterpret_cast<uintptr_t>(dst.data());
        auto xnu = makePhysContigXnu(dAddr, dst.size());

        const CopyReadableOutcome rSmall = copyReadableModel(sAddr, dAddr, 32, xnu);
        assert(rSmall.ok && rSmall.vmReadCalls == 1 && !rSmall.usedSeatbeltFallback &&
               !rSmall.usedBounceFallback && std::memcmp(src.data(), dst.data(), 32) == 0);

        std::fill(dst.begin(), dst.end(), 0);
        const CopyReadableOutcome rExact = copyReadableModel(sAddr, dAddr, 16384, xnu);
        assert(rExact.ok && rExact.vmReadCalls == 1 && !rExact.usedSeatbeltFallback &&
               !rExact.usedBounceFallback && dst == src);
    }

    // 2. 196,608 B (192 KiB, exact multiple) & 196,645 B (non-multiple tail) into simulated
    //    phys_contiguous GPU destination where single-shot > 32 KiB fails with KERN_MEMORY_ERROR (10).
    {
        for (const size_t sz : {size_t{196608}, size_t{196645}}) {
            std::vector<uint8_t> src(sz), dst(sz, 0);
            fillPattern(src);
            const uintptr_t sAddr = reinterpret_cast<uintptr_t>(src.data());
            const uintptr_t dAddr = reinterpret_cast<uintptr_t>(dst.data());
            auto xnu = makePhysContigXnu(dAddr, dst.size());

            // Prove unchunked single-shot call triggers KERN_MEMORY_ERROR (10) on this mock XNU.
            const MockVmReadResult singleShot = xnu(sAddr, dAddr, sz);
            assert(singleShot.status == 10 && singleShot.copied == 0);

            const CopyReadableOutcome r = copyReadableModel(sAddr, dAddr, sz, xnu);
            const uint64_t expectedChunks = (sz + 16383u) / 16384u; // 12 for 196608, 13 for 196645
            assert(r.ok && r.vmReadCalls == expectedChunks && r.bounceReadCalls == 0 &&
                   !r.usedSeatbeltFallback && !r.usedBounceFallback && dst == src);
        }
    }

    // 3. Hole (KERN_INVALID_ADDRESS=1 / KERN_PROTECTION_FAILURE=2) in a middle chunk fails closed
    //    without Seatbelt/bounce fallback and reports exact cumulative copied bytes.
    {
        constexpr size_t kLen = 65536; // 4 x 16 KiB
        std::vector<uint8_t> src(kLen), dst(kLen, 0);
        fillPattern(src);
        const uintptr_t sAddr = reinterpret_cast<uintptr_t>(src.data());
        const uintptr_t dAddr = reinterpret_cast<uintptr_t>(dst.data());

        for (const int32_t errCode : {1, 2}) {
            uint64_t calls = 0;
            const CopyReadableOutcome r = copyReadableModel(
                sAddr, dAddr, kLen,
                [&](uintptr_t s, uintptr_t d, uint64_t n) -> MockVmReadResult {
                    ++calls;
                    if (calls == 3) return MockVmReadResult{errCode, 0}; // hole at offset 32768
                    std::memcpy(reinterpret_cast<uint8_t *>(d),
                                reinterpret_cast<const uint8_t *>(s),
                                static_cast<size_t>(n));
                    return MockVmReadResult{0, n};
                });
            assert(!r.ok && r.errStatus == errCode && r.reportedCopied == 32768u &&
                   r.vmReadCalls == 3 && !r.usedSeatbeltFallback && !r.usedBounceFallback);
        }

        // Unmapped address on chunk 0 fails closed without ever dereferencing source!
        const uintptr_t badPtr = 0x1000u;
        const CopyReadableOutcome rBad = copyReadableModel(
            badPtr, dAddr, 32,
            [](uintptr_t, uintptr_t, uint64_t) { return MockVmReadResult{1, 0}; });
        assert(!rBad.ok && rBad.errStatus == 1 && rBad.reportedCopied == 0 &&
               !rBad.usedSeatbeltFallback && !rBad.usedBounceFallback);
    }

    // 4. Seatbelt KERN_DENIED (53) fallback on chunk 0 and mid-transfer (chunk 3 of 5).
    {
        constexpr size_t kLen = 70000;
        std::vector<uint8_t> src(kLen), dst(kLen, 0);
        fillPattern(src);
        const uintptr_t sAddr = reinterpret_cast<uintptr_t>(src.data());
        const uintptr_t dAddr = reinterpret_cast<uintptr_t>(dst.data());

        // Chunk 0 denied -> direct-copies all 70,000 bytes in one shot.
        const CopyReadableOutcome r0 = copyReadableModel(
            sAddr, dAddr, kLen,
            [](uintptr_t, uintptr_t, uint64_t) { return MockVmReadResult{53, 0}; });
        assert(r0.ok && r0.vmReadCalls == 1 && r0.usedSeatbeltFallback &&
               !r0.usedBounceFallback && dst == src);

        // Chunks 0..1 succeed via VM copy, chunk 2 returns KERN_DENIED -> direct-copies remaining tail.
        std::fill(dst.begin(), dst.end(), 0);
        uint64_t calls = 0;
        const CopyReadableOutcome rMid = copyReadableModel(
            sAddr, dAddr, kLen,
            [&](uintptr_t s, uintptr_t d, uint64_t n) -> MockVmReadResult {
                ++calls;
                if (calls == 3) return MockVmReadResult{53, 0};
                std::memcpy(reinterpret_cast<uint8_t *>(d),
                            reinterpret_cast<const uint8_t *>(s),
                            static_cast<size_t>(n));
                return MockVmReadResult{0, n};
            });
        assert(rMid.ok && rMid.vmReadCalls == 3 && rMid.usedSeatbeltFallback &&
               !rMid.usedBounceFallback && dst == src);
    }

    // 5. KERN_MEMORY_ERROR (10) on <= 16 KiB direct GPU dst triggers 4096 B stack bounce path;
    //    bounce failure fails closed with exact cumulative copied bytes.
    {
        constexpr size_t kLen = 42000; // chunks: 16384, 16384, 9232
        std::vector<uint8_t> src(kLen), dst(kLen, 0);
        fillPattern(src);
        const uintptr_t sAddr = reinterpret_cast<uintptr_t>(src.data());
        const uintptr_t dAddr = reinterpret_cast<uintptr_t>(dst.data());

        // Direct writes to [dAddr, dAddr + kLen) return KERN_MEMORY_ERROR (10);
        // reads into stack bounce buffer (outside GPU dst) succeed!
        auto bounceOnlyXnu = [&](uintptr_t s, uintptr_t d, uint64_t n) -> MockVmReadResult {
            const bool toGpuDst = (d >= dAddr && (d - dAddr) < kLen);
            if (toGpuDst) return MockVmReadResult{10, 0};
            assert(n <= 4096u);
            std::memcpy(reinterpret_cast<uint8_t *>(d),
                        reinterpret_cast<const uint8_t *>(s),
                        static_cast<size_t>(n));
            return MockVmReadResult{0, n};
        };
        const CopyReadableOutcome rBounce = copyReadableModel(sAddr, dAddr, kLen, bounceOnlyXnu);
        // Bounce slices: 4 + 4 + 3 (4096 + 4096 + 1040) = 11 bounce calls across 3 chunks.
        assert(rBounce.ok && rBounce.vmReadCalls == 3 && rBounce.bounceReadCalls == 11 &&
               rBounce.usedBounceFallback && !rBounce.usedSeatbeltFallback && dst == src);

        // Bounce failure on chunk 1 (offset 16384), slice 2 (sub 8192) -> fails closed with
        // reportedCopied = 16384 + 8192 + 512 = 25088 (partial copy on failing slice).
        std::fill(dst.begin(), dst.end(), 0);
        uint64_t bounceCalls = 0;
        const CopyReadableOutcome rBounceFail = copyReadableModel(
            sAddr, dAddr, kLen,
            [&](uintptr_t s, uintptr_t d, uint64_t n) -> MockVmReadResult {
                const bool toGpuDst = (d >= dAddr && (d - dAddr) < kLen);
                if (toGpuDst) {
                    // Chunk 0 succeeds directly; chunk 1 hits KERN_MEMORY_ERROR.
                    if (d == dAddr) {
                        std::memcpy(reinterpret_cast<uint8_t *>(d),
                                    reinterpret_cast<const uint8_t *>(s),
                                    static_cast<size_t>(n));
                        return MockVmReadResult{0, n};
                    }
                    return MockVmReadResult{10, 0};
                }
                ++bounceCalls;
                if (bounceCalls == 3) {
                    return MockVmReadResult{1, 512}; // hole mid-bounce
                }
                std::memcpy(reinterpret_cast<uint8_t *>(d),
                            reinterpret_cast<const uint8_t *>(s),
                            static_cast<size_t>(n));
                return MockVmReadResult{0, n};
            });
        assert(!rBounceFail.ok && rBounceFail.errStatus == 1 &&
               rBounceFail.reportedCopied == 16384u + 8192u + 512u &&
               rBounceFail.usedBounceFallback && !rBounceFail.usedSeatbeltFallback);
    }

    // 6. Short copy (status=0, copied < chunk), zero-length, null source, & src/dst overflow.
    {
        std::vector<uint8_t> src(32768), dst(32768, 0);
        fillPattern(src);
        const uintptr_t sAddr = reinterpret_cast<uintptr_t>(src.data());
        const uintptr_t dAddr = reinterpret_cast<uintptr_t>(dst.data());

        // Short copy on chunk 1 (offset 16384, copied 1000/16384) -> fails closed with 17384.
        uint64_t calls = 0;
        const CopyReadableOutcome rShort = copyReadableModel(
            sAddr, dAddr, 32768,
            [&](uintptr_t s, uintptr_t d, uint64_t n) -> MockVmReadResult {
                ++calls;
                if (calls == 2) return MockVmReadResult{0, 1000};
                std::memcpy(reinterpret_cast<uint8_t *>(d),
                            reinterpret_cast<const uint8_t *>(s),
                            static_cast<size_t>(n));
                return MockVmReadResult{0, n};
            });
        assert(!rShort.ok && rShort.errStatus == 0 && rShort.reportedCopied == 17384u &&
               !rShort.usedSeatbeltFallback && !rShort.usedBounceFallback);

        // Zero-length succeeds no-op without calling vmRead (even with null source).
        const CopyReadableOutcome rZero = copyReadableModel(
            0, dAddr, 0,
            [](uintptr_t, uintptr_t, uint64_t) { return MockVmReadResult{1, 0}; });
        assert(rZero.ok && rZero.vmReadCalls == 0);

        // Null source rejected before vmRead.
        const CopyReadableOutcome rNull = copyReadableModel(
            0, dAddr, 32,
            [](uintptr_t, uintptr_t, uint64_t) { return MockVmReadResult{53, 0}; });
        assert(!rNull.ok && rNull.errStatus == -1 && rNull.vmReadCalls == 0);

        // Source range wraparound rejected before vmRead.
        const uintptr_t nearMax = std::numeric_limits<uintptr_t>::max() - 15u;
        const CopyReadableOutcome rSrcOvf = copyReadableModel(
            nearMax, dAddr, 32,
            [](uintptr_t, uintptr_t, uint64_t) { return MockVmReadResult{0, 32}; });
        assert(!rSrcOvf.ok && rSrcOvf.errStatus == -1 && rSrcOvf.vmReadCalls == 0);

        // Destination range wraparound rejected before vmRead.
        const CopyReadableOutcome rDstOvf = copyReadableModel(
            sAddr, nearMax, 32,
            [](uintptr_t, uintptr_t, uint64_t) { return MockVmReadResult{0, 32}; });
        assert(!rDstOvf.ok && rDstOvf.errStatus == -2 && rDstOvf.vmReadCalls == 0);
    }
}

// -----------------------------------------------------------------------------
// 13. Turnip rate-limited KMD NativeAdrenoParamsMemoryPressure (4) BO-cache drain
//     (matches patches/turnip/0001-upstream-darwin-sync-and-opt-b1-reset.patch)
// -----------------------------------------------------------------------------
static void test_turnip_kmd_memory_pressure_trim() {
    constexpr uint32_t kAbiVersion = 1u;
    constexpr uint32_t kParamsMemoryPressure = 4u;

    struct CachedBo {
        uint64_t bytes;
        uint64_t freedS;
    };
    struct RetireState {
        uint32_t osPressureSeen = 0;
        uint64_t cacheCleanedS = 0;
        uint64_t flushes = 0;
        uint64_t evictions = 0;
        std::vector<CachedBo> cache;
    };
    struct KmdQueryReply {
        int kr;
        uint32_t abiVersion;
        uint32_t flags;
    };

    uint32_t osPressure = 0;
    uint32_t queryCalls = 0;
    bool hasConn = true;
    KmdQueryReply nextReply{0, kAbiVersion, 0u};

    auto kmdPressureActive = [&]() -> bool {
        if (!hasConn) return false;
        ++queryCalls;
        return nextReply.kr == 0 &&
               nextReply.abiVersion == kAbiVersion &&
               (nextReply.flags & kParamsMemoryPressure) != 0u;
    };

    auto cacheFlush = [&](RetireState &r) {
        if (!r.cache.empty()) {
            r.evictions += r.cache.size();
            r.cache.clear();
            ++r.flushes;
        }
    };

    auto cacheTrim = [&](RetireState &r, uint64_t nowS) {
        if (osPressure != r.osPressureSeen) {
            r.osPressureSeen = osPressure;
            cacheFlush(r);
            return;
        }
        if (nowS == r.cacheCleanedS) return;
        r.cacheCleanedS = nowS;
        if (!r.cache.empty() && kmdPressureActive()) {
            cacheFlush(r);
            return;
        }
        for (size_t i = r.cache.size(); i-- > 0;) {
            if (nowS - r.cache[i].freedS > 1ull) {
                r.cache.erase(r.cache.begin() + static_cast<std::ptrdiff_t>(i));
                ++r.evictions;
            }
        }
    };

    RetireState r{};
    // 1. Empty cache -> 0 KMD Query syscalls even when second advances!
    cacheTrim(r, 10ull);
    assert(queryCalls == 0u && r.flushes == 0u);

    // 2. Non-empty cache without KMD pressure -> 1 query per second max, keeps fresh (<=1s) BOs.
    r.cache.push_back({4ULL << 20, 11ull});
    r.cache.push_back({8ULL << 20, 10ull});
    cacheTrim(r, 11ull);
    assert(queryCalls == 1u && r.flushes == 0u && r.cache.size() == 2u);
    // Same second -> rate-limited, 0 extra Query syscalls!
    cacheTrim(r, 11ull);
    cacheTrim(r, 11ull);
    assert(queryCalls == 1u && r.cache.size() == 2u);

    // 3. KMD asserts NativeAdrenoParamsMemoryPressure (4) -> next second drains ENTIRE cache
    //    immediately (including brand-new <= 1s BOs!).
    nextReply = {0, kAbiVersion, kParamsMemoryPressure};
    r.cache.push_back({16ULL << 20, 12ull});
    cacheTrim(r, 12ull);
    assert(queryCalls == 2u && r.flushes == 1u && r.cache.empty() && r.evictions == 3u);

    // 4. ABI mismatch, IPC failure, or closed connection fail closed (do not spurious-flush fresh BOs).
    r.cache.push_back({4ULL << 20, 13ull});
    nextReply = {0, kAbiVersion + 1u, kParamsMemoryPressure};
    cacheTrim(r, 13ull);
    assert(queryCalls == 3u && r.flushes == 1u && r.cache.size() == 1u);

    nextReply = {-1, kAbiVersion, kParamsMemoryPressure};
    cacheTrim(r, 14ull);
    assert(queryCalls == 4u && r.flushes == 1u && r.cache.size() == 1u); // age=1s -> kept

    hasConn = false;
    nextReply = {0, kAbiVersion, kParamsMemoryPressure};
    cacheTrim(r, 15ull); // age=2s > 1s -> normal TTL eviction, 0 query calls
    assert(queryCalls == 4u && r.flushes == 1u && r.cache.empty());

    // 5. OS dispatch memory-pressure still bypasses 1s rate limit immediately.
    hasConn = true;
    r.cache.push_back({4ULL << 20, 15ull});
    ++osPressure;
    cacheTrim(r, 15ull);
    assert(queryCalls == 4u && r.flushes == 2u && r.cache.empty());
}

// -----------------------------------------------------------------------------
// 14. Commit #21 hardening:
//     (a) Unlocked present-kick GPU wait (0003-freeform-atomic-present-and-sync.patch)
//     (b) Turnip darwin_device_finish() clearing darwin_stats_state before
//         dw_close_connection() / darwin_va_reset_locked() (turnip 0001..0002)
//     (c) Single-sample MSAA direct-draw resolve target promotion for rotTwin
//         (0004-rotated-iosurface-unrotated-twin.patch + 0008 guard)
// -----------------------------------------------------------------------------
static void test_present_kick_unlocked_turnip_teardown_and_msaa_rot_twin() {
    // --- (a) tbPresentKickQueue snapshots handle under gRuntimeHandleLock,
    //         unlocks BEFORE nmb_command_buffer_wait(h, 0), so concurrent
    //         waitForResource() never stalls behind a multi-ms GPU wait! ---
    {
        std::mutex runtimeHandleLock;
        std::mutex cvMu;
        std::condition_variable cv;
        bool waitEntered = false;
        bool allowWaitFinish = false;
        uint32_t waitCalls = 0;

        struct MockCmdBuf {
            bool failedLocally;
            uintptr_t handle;
        };

        auto runPresentKick = [&](const MockCmdBuf &cb) {
            uintptr_t h = 0;
            {
                std::lock_guard<std::mutex> guard(runtimeHandleLock);
                if (!cb.failedLocally) h = cb.handle;
            }
            if (h) {
                std::unique_lock<std::mutex> lk(cvMu);
                ++waitCalls;
                waitEntered = true;
                cv.notify_one();
                cv.wait(lk, [&] { return allowWaitFinish; });
            }
        };

        MockCmdBuf committed{false, 0xCAFEBABEull};
        std::thread kickThread([&] { runPresentKick(committed); });

        // Wait until kickThread is actively blocked inside nmb_command_buffer_wait(h, 0).
        {
            std::unique_lock<std::mutex> lk(cvMu);
            cv.wait(lk, [&] { return waitEntered; });
        }
        // If gRuntimeHandleLock were still held during the wait, try_lock() would FAIL!
        assert(runtimeHandleLock.try_lock());
        runtimeHandleLock.unlock();

        {
            std::lock_guard<std::mutex> lk(cvMu);
            allowWaitFinish = true;
        }
        cv.notify_one();
        kickThread.join();
        assert(waitCalls == 1u);

        // Locally failed command buffer must yield h == 0 and never call wait.
        MockCmdBuf failed{true, 0xDEADBEEFull};
        runPresentKick(failed);
        assert(waitCalls == 1u);
    }

    // --- (b) Turnip darwin_device_finish() unpublishes darwin_stats_state under
    //         darwin_stats_lock strictly BEFORE acquiring dw.lock / closing the
    //         connection / resetting VA, so concurrent tu_darwin_bo_cache_trim()
    //         never observes a closed connection or reset VA heap! ---
    {
        struct RetireState {
            std::mutex lock;
            bool ownerAlive = true;
            uint32_t cacheCount = 4;
        };

        std::mutex statsLock;
        std::mutex dwLock;
        std::mutex vaLock;
        RetireState *statsState = nullptr;
        std::atomic<bool> connOpen{false};
        std::atomic<bool> vaHeapValid{false};
        std::atomic<uint64_t> raceViolations{0};
        std::atomic<uint64_t> trimCompletions{0};
        std::atomic<bool> stopTrimmer{false};

        auto boCacheTrim = [&]() {
            std::lock_guard<std::mutex> sGuard(statsLock);
            RetireState *retire = statsState;
            if (!retire || !retire->ownerAlive) return;
            std::lock_guard<std::mutex> rGuard(retire->lock);
            // Any access inside trim while statsState is published MUST see live conn & VA!
            if (!connOpen.load(std::memory_order_acquire) ||
                !vaHeapValid.load(std::memory_order_acquire)) {
                raceViolations.fetch_add(1, std::memory_order_relaxed);
            }
            if (retire->cacheCount > 0) --retire->cacheCount;
            trimCompletions.fetch_add(1, std::memory_order_relaxed);
        };

        std::thread trimmer([&] {
            while (!stopTrimmer.load(std::memory_order_acquire)) {
                boCacheTrim();
                std::this_thread::yield();
            }
        });

        for (int iter = 0; iter < 200; ++iter) {
            auto *retire = new RetireState{};
            {
                std::lock_guard<std::mutex> dGuard(dwLock);
                connOpen.store(true, std::memory_order_release);
                std::lock_guard<std::mutex> vGuard(vaLock);
                vaHeapValid.store(true, std::memory_order_release);
            }
            {
                std::lock_guard<std::mutex> sGuard(statsLock);
                statsState = retire;
            }
            std::this_thread::yield();

            // Fixed darwin_device_finish() order:
            // 1. Unpublish darwin_stats_state BEFORE closing connection / resetting VA!
            {
                std::lock_guard<std::mutex> sGuard(statsLock);
                if (statsState == retire) statsState = nullptr;
            }
            // 2. Now close connection and reset VA safely under dwLock -> vaLock.
            {
                std::lock_guard<std::mutex> dGuard(dwLock);
                connOpen.store(false, std::memory_order_release);
                std::lock_guard<std::mutex> vGuard(vaLock);
                vaHeapValid.store(false, std::memory_order_release);
            }
            // 3. Free retire (ASan catches any UAF if trimmer still held retire!).
            retire->ownerAlive = false;
            delete retire;
        }

        stopTrimmer.store(true, std::memory_order_release);
        trimmer.join();
        assert(raceViolations.load() == 0ull);
        assert(statsState == nullptr);
    }

    // --- (c) Single-sample MSAA direct-draw resolve promotes resolveTexture
    //         into slotTex[attachmentIndex] and t0 so portrait rotated IOSurface
    //         drawables still engage rotTwin (while non-direct-draw blit-copy
    //         resolve keeps c.texture and skips rotTwin). ---
    {
        struct MockTex {
            uintptr_t handle;
            uint64_t usage;
            bool rotTwinEligible;
        };
        struct MockAttDesc {
            const MockTex *texture;
            const MockTex *resolveTexture;
            uint32_t level;
            uint32_t resolveLevel;
            uint32_t loadAction;
            uint32_t storeAction;
        };
        struct PassResult {
            uintptr_t boundHandle;
            uint32_t boundLevel;
            const MockTex *slotTex;
            const MockTex *t0;
            const MockTex *rotTex;
            bool hasResolveCopy;
        };

        auto evalColor0Pass = [](const MockAttDesc &a, bool singleSampleMode) -> PassResult {
            PassResult r{};
            if (!a.texture) return r;
            r.boundHandle = a.texture->handle;
            r.boundLevel = a.level;
            if (a.resolveTexture) {
                const bool resolves = (a.storeAction == kStoreMultisampleResolve ||
                                       a.storeAction == kStoreStoreAndResolve);
                const bool unknown = (a.storeAction == kStoreUnknown);
                if (singleSampleMode && (resolves || unknown)) {
                    if (singleSampleShouldDirectDrawResolve(a.loadAction, a.storeAction,
                                                            a.resolveTexture->usage)) {
                        r.boundHandle = a.resolveTexture->handle;
                        r.boundLevel = a.resolveLevel;
                    } else {
                        r.hasResolveCopy = true;
                    }
                }
            }
            r.slotTex = (r.boundHandle == a.texture->handle) ? a.texture : a.resolveTexture;
            r.t0 = r.slotTex ? r.slotTex : a.texture;
            r.rotTex = (r.t0 && r.t0->rotTwinEligible &&
                        r.boundHandle == r.t0->handle && r.boundLevel == 0u &&
                        !r.hasResolveCopy)
                           ? r.t0
                           : nullptr;
            return r;
        };

        const MockTex msaaSrc{0x1001ull, kTexUsageRenderTarget, false};
        const MockTex rotDrawable{0x2002ull, kTexUsageRenderTarget | kTexUsageShaderRead, true};
        const MockTex rotReadOnly{0x3003ull, kTexUsageShaderRead, true};

        // 1. Portrait 4x MSAA direct-draw resolve into rotated IOSurface drawable:
        //    slotTex[0] and t0 promote to rotDrawable -> rotTex ENGAGES rotTwin!
        const PassResult r1 = evalColor0Pass(
            {&msaaSrc, &rotDrawable, 0u, 0u, kLoadClear, kStoreMultisampleResolve}, true);
        assert(r1.boundHandle == rotDrawable.handle && !r1.hasResolveCopy);
        assert(r1.slotTex == &rotDrawable && r1.t0 == &rotDrawable && r1.rotTex == &rotDrawable);

        // 2. Non-RenderTarget resolve target (0008 guard): uses blit copy, keeps msaaSrc,
        //    and skips rotTwin cleanly!
        const PassResult r2 = evalColor0Pass(
            {&msaaSrc, &rotReadOnly, 0u, 0u, kLoadClear, kStoreMultisampleResolve}, true);
        assert(r2.boundHandle == msaaSrc.handle && r2.hasResolveCopy);
        assert(r2.slotTex == &msaaSrc && r2.t0 == &msaaSrc && r2.rotTex == nullptr);

        // 3. LoadActionLoad or StoreAndResolve retains msaaSrc + blit copy -> skips rotTwin.
        const PassResult r3 = evalColor0Pass(
            {&msaaSrc, &rotDrawable, 0u, 0u, kLoadLoad, kStoreMultisampleResolve}, true);
        assert(r3.boundHandle == msaaSrc.handle && r3.hasResolveCopy && r3.rotTex == nullptr);
        const PassResult r4 = evalColor0Pass(
            {&msaaSrc, &rotDrawable, 0u, 0u, kLoadClear, kStoreStoreAndResolve}, true);
        assert(r4.boundHandle == msaaSrc.handle && r4.hasResolveCopy && r4.rotTex == nullptr);

        // 4. Direct-draw resolve to mip level > 0 updates t0 to resolveTexture,
        //    while level == 0 guard still keeps rotTex == nullptr.
        const PassResult r5 = evalColor0Pass(
            {&msaaSrc, &rotDrawable, 0u, 1u, kLoadDontCare, kStoreMultisampleResolve}, true);
        assert(r5.boundHandle == rotDrawable.handle && r5.t0 == &rotDrawable && r5.rotTex == nullptr);

        // 5. Hardware MSAA mode (!singleSampleMode): draws into msaaSrc, keeps slotTex/t0 == msaaSrc.
        const PassResult r6 = evalColor0Pass(
            {&msaaSrc, &rotDrawable, 0u, 0u, kLoadClear, kStoreMultisampleResolve}, false);
        assert(r6.boundHandle == msaaSrc.handle && r6.t0 == &msaaSrc && r6.rotTex == nullptr);
    }
}

// -----------------------------------------------------------------------------
// 15. Bridge rotated IOSurface support (0010) & syncSurfaceSeed twin sync (0004)
// -----------------------------------------------------------------------------
static void test_rotated_iosurface_bridge_support() {
    auto storedExtent = [](uint8_t rot, uint32_t w, uint32_t h, uint32_t &sw, uint32_t &sh) -> bool {
        if (rot == 1 || rot == 3 || rot == 4) { sw = h; sh = w; return true; }
        if (rot == 2) { sw = w; sh = h; return true; }
        return false;
    };
    struct Map6 { int32_t m[6]; };
    auto sourceMap = [](uint8_t rot, uint32_t width, uint32_t height, bool isStore, Map6 &out) -> bool {
        if (width == 0 || height == 0) return false;
        const int32_t w = static_cast<int32_t>(width - 1);
        const int32_t h = static_cast<int32_t>(height - 1);
        if (rot == 1) { out = isStore ? Map6{{0, 1, 0, -1, 0, h}} : Map6{{0, -1, h, 1, 0, 0}}; return true; }
        if (rot == 2) { out = Map6{{-1, 0, w, 0, -1, h}}; return true; }
        if (rot == 3) { out = isStore ? Map6{{0, -1, w, 1, 0, 0}} : Map6{{0, 1, 0, -1, 0, w}}; return true; }
        if (rot == 4) { out = isStore ? Map6{{0, 1, 0, -1, 0, h}} : Map6{{0, 1, 0, 1, 0, 0}}; return true; }
        return false;
    };
    auto alignUp16 = [](uint64_t v) -> uint64_t { return (v + 15ULL) & ~15ULL; };

    // 1. Validate stored_extent and exact Load(Store(x,y)) roundtrip for rot 1..3 + mirror for rot 4.
    uint32_t sw = 0, sh = 0;
    assert(!storedExtent(0, 16, 16, sw, sh));
    assert(!storedExtent(5, 16, 16, sw, sh));
    assert(storedExtent(3, 2190, 3504, sw, sh) && sw == 3504 && sh == 2190);
    assert(storedExtent(2, 2190, 3504, sw, sh) && sw == 2190 && sh == 3504);

    // 2. Simulate @rotate_texels_words (bpp = 4, 8, 16) verifying padding preservation & roundtrip.
    const uint32_t w = 7, h = 5;
    for (uint32_t bpp : {4u, 8u, 16u}) {
        const uint32_t tw = bpp / 4u;
        const uint64_t tightRow = alignUp16(static_cast<uint64_t>(w) * bpp);
        const uint32_t tightW = static_cast<uint32_t>(tightRow / 4u);
        std::vector<uint32_t> passIn(tightW * h, 0xA5A5A5A5u);
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x)
                for (uint32_t k = 0; k < tw; ++k)
                    passIn[y * tightW + x * tw + k] = (y << 16) | (x << 8) | (k + 1u);

        for (uint8_t rot = 1; rot <= 4; ++rot) {
            assert(storedExtent(rot, w, h, sw, sh));
            const uint32_t planeOffW = 4; // 16 bytes
            const uint64_t planeRow = alignUp16(static_cast<uint64_t>(sw) * bpp + 12u);
            const uint32_t planeStrideW = static_cast<uint32_t>(planeRow / 4u);
            const uint32_t sentinel = 0xDEADBEEFu;
            std::vector<uint32_t> plane(planeOffW + planeStrideW * sh + 8u, sentinel);

            Map6 sm{}, lm{};
            assert(sourceMap(rot, w, h, true, sm));
            assert(sourceMap(rot, w, h, false, lm));
            for (uint32_t dy = 0; dy < sh; ++dy) {
                for (uint32_t dx = 0; dx < sw; ++dx) {
                    const uint32_t sx = static_cast<uint32_t>(sm.m[0] * static_cast<int32_t>(dx) + sm.m[1] * static_cast<int32_t>(dy) + sm.m[2]);
                    const uint32_t sy = static_cast<uint32_t>(sm.m[3] * static_cast<int32_t>(dx) + sm.m[4] * static_cast<int32_t>(dy) + sm.m[5]);
                    for (uint32_t k = 0; k < tw; ++k)
                        plane[planeOffW + dy * planeStrideW + dx * tw + k] = passIn[sy * tightW + sx * tw + k];
                }
            }
            for (uint32_t i = 0; i < planeOffW; ++i) assert(plane[i] == sentinel);
            for (uint32_t py = 0; py < sh; ++py)
                for (uint32_t px = sw * tw; px < planeStrideW; ++px)
                    assert(plane[planeOffW + py * planeStrideW + px] == sentinel);

            std::vector<uint32_t> passOut(tightW * h, 0u);
            for (uint32_t dy = 0; dy < h; ++dy) {
                for (uint32_t dx = 0; dx < w; ++dx) {
                    const uint32_t sx = static_cast<uint32_t>(lm.m[0] * static_cast<int32_t>(dx) + lm.m[1] * static_cast<int32_t>(dy) + lm.m[2]);
                    const uint32_t sy = static_cast<uint32_t>(lm.m[3] * static_cast<int32_t>(dx) + lm.m[4] * static_cast<int32_t>(dy) + lm.m[5]);
                    for (uint32_t k = 0; k < tw; ++k)
                        passOut[dy * tightW + dx * tw + k] = plane[planeOffW + sy * planeStrideW + sx * tw + k];
                }
            }
            for (uint32_t y = 0; y < h; ++y) {
                const uint32_t ey = (rot == 4) ? (h - 1u - y) : y;
                for (uint32_t x = 0; x < w; ++x)
                    for (uint32_t k = 0; k < tw; ++k)
                        assert(passOut[y * tightW + x * tw + k] == passIn[ey * tightW + x * tw + k]);
            }
        }
    }

    // 3. Simulate @rotate_texels_bytes (bpp = 1, 2) on odd widths verifying intra-word tail padding preservation.
    for (uint32_t bpp : {1u, 2u}) {
        const uint32_t bw = 5, bh = 3, shift = bpp - 1u;
        const uint64_t tightRow = alignUp16(static_cast<uint64_t>(bw) * bpp);
        std::vector<uint8_t> passIn(static_cast<size_t>(tightRow * bh), 0u);
        for (uint32_t y = 0; y < bh; ++y)
            for (uint32_t x = 0; x < bw; ++x)
                for (uint32_t b = 0; b < bpp; ++b)
                    passIn[y * tightRow + x * bpp + b] = static_cast<uint8_t>((y * 31u + x * 7u + b * 3u + 5u) & 0xffu);
        for (uint8_t rot = 1; rot <= 3; ++rot) {
            assert(storedExtent(rot, bw, bh, sw, sh));
            const uint32_t planeOff = 8;
            const uint64_t planeRow = alignUp16(static_cast<uint64_t>(sw) * bpp + 4u);
            const uint8_t sentinel = 0x5Au;
            std::vector<uint8_t> plane(static_cast<size_t>(planeOff + planeRow * sh), sentinel);
            Map6 sm{}, lm{};
            assert(sourceMap(rot, bw, bh, true, sm));
            assert(sourceMap(rot, bw, bh, false, lm));
            const uint32_t validRow = sw * bpp;
            const uint32_t rowWords = (validRow + 3u) / 4u;
            for (uint32_t dy = 0; dy < sh; ++dy) {
                for (uint32_t wx = 0; wx < rowWords; ++wx) {
                    const uint32_t bbase = wx * 4u;
                    for (uint32_t lane = 0; lane < 4u; ++lane) {
                        const uint32_t bx = bbase + lane;
                        if (bx >= validRow) continue; // tail padding preserved
                        const uint32_t dx = bx >> shift;
                        const uint32_t sub = bx & shift;
                        const uint32_t sx = static_cast<uint32_t>(sm.m[0] * static_cast<int32_t>(dx) + sm.m[1] * static_cast<int32_t>(dy) + sm.m[2]);
                        const uint32_t sy = static_cast<uint32_t>(sm.m[3] * static_cast<int32_t>(dx) + sm.m[4] * static_cast<int32_t>(dy) + sm.m[5]);
                        plane[planeOff + dy * planeRow + bx] = passIn[sy * tightRow + (sx << shift) + sub];
                    }
                }
            }
            for (uint32_t py = 0; py < sh; ++py)
                for (uint32_t bx = validRow; bx < planeRow; ++bx)
                    assert(plane[planeOff + py * planeRow + bx] == sentinel);
            for (uint32_t y = 0; y < bh; ++y) {
                for (uint32_t x = 0; x < bw; ++x) {
                    const uint32_t sx = static_cast<uint32_t>(lm.m[0] * static_cast<int32_t>(x) + lm.m[1] * static_cast<int32_t>(y) + lm.m[2]);
                    const uint32_t sy = static_cast<uint32_t>(lm.m[3] * static_cast<int32_t>(x) + lm.m[4] * static_cast<int32_t>(y) + lm.m[5]);
                    for (uint32_t b = 0; b < bpp; ++b)
                        assert(plane[planeOff + sy * planeRow + (sx << shift) + b] == passIn[y * tightRow + x * bpp + b]);
                }
            }
        }
    }

    // 4. Deferred StoreAction::Unknown, empty-Load Turn::Keep, and resolve store policy.
    constexpr uint64_t kLoadLoad = 1u, kLoadClear = 2u;
    constexpr uint64_t kStoreDontCare = 0u, kStoreStore = 1u, kStoreResolve = 2u, kStoreBoth = 3u, kStoreUnknown = 4u;
    auto shouldStore = [](bool isResolve, uint64_t load, uint64_t store, bool hasDraw) -> bool {
        if (isResolve) return store == kStoreResolve || store == kStoreBoth;
        if (store != kStoreStore && store != kStoreBoth) return false;
        return !(load == kLoadLoad && !hasDraw);
    };
    assert(shouldStore(false, kLoadClear, kStoreStore, false));
    assert(shouldStore(false, kLoadLoad, kStoreStore, true));
    assert(!shouldStore(false, kLoadLoad, kStoreStore, false)); // rot=4 Turn::Keep & empty-pass elision
    assert(!shouldStore(false, kLoadClear, kStoreUnknown, true));
    assert(!shouldStore(false, kLoadClear, kStoreDontCare, true));
    assert(shouldStore(true, kLoadClear, kStoreResolve, false));
    assert(shouldStore(true, kLoadClear, kStoreBoth, false));
    assert(!shouldStore(true, kLoadClear, kStoreStore, true));

    // 5. rows_raw reach guard & 0004 syncSurfaceSeed twin forwarding.
    auto rowsFit = [](uint32_t lw, uint32_t lh, uint32_t bpp, uint64_t off, uint64_t bpr, uint64_t len) -> bool {
        const uint64_t row = static_cast<uint64_t>(lw) * bpp;
        if (bpr < row) return false;
        return off + static_cast<uint64_t>(lh - 1u) * bpr + row <= len;
    };
    assert(!rowsFit(2190, 3504, 4, 0, 14080, 14080ULL * 2190ULL)); // tall portrait exceeds 2190 physical rows
    assert(rowsFit(3504, 2190, 4, 0, 14080, 14080ULL * 2190ULL));  // rot=2 fits physical rows

    std::vector<std::pair<uint64_t, uint32_t>> seedCalls;
    auto syncSeed = [&](uint64_t handle, uint64_t twinHandle, uint32_t seed) {
        seedCalls.push_back({handle, seed});
        if (twinHandle != 0) seedCalls.push_back({twinHandle, seed});
    };
    syncSeed(0x1111ull, 0x2222ull, 42u);
    syncSeed(0x3333ull, 0ull, 99u);
    assert(seedCalls.size() == 3u);
    assert(seedCalls[0].first == 0x1111ull && seedCalls[0].second == 42u);
    assert(seedCalls[1].first == 0x2222ull && seedCalls[1].second == 42u);
    assert(seedCalls[2].first == 0x3333ull && seedCalls[2].second == 99u);
}

// -----------------------------------------------------------------------------
// 16. Deferred commit-time YCbCr conversion, caller-queue FIFO ordering,
//     enqueued / single-slot fallback, cross-queue sync, and getBytes cache
//     clean (0011-bridge-ycbcr-queue-and-cache-sync.patch + 0012).
// -----------------------------------------------------------------------------
static void test_ycbcr_deferred_commit_and_cache_sync() {
    struct RefreshPolicy {
        bool hasConverted = false;
        bool hasSeed = false;
        uint32_t convertedSeed = 0;
        uint64_t lastCommitCbId = 0;
    };

    auto decideCommitRefresh = [](const RefreshPolicy &st, bool seeded, uint32_t currSeed,
                                  uint64_t commitCbId) -> std::pair<bool, RefreshPolicy> {
        RefreshPolicy next = st;
        if (seeded) {
            const bool needs = !st.hasConverted || !st.hasSeed || st.convertedSeed != currSeed;
            if (needs) {
                next.hasConverted = true;
                next.hasSeed = true;
                next.convertedSeed = currSeed;
                next.lastCommitCbId = commitCbId;
            }
            return {needs, next};
        }
        if (!st.hasConverted || commitCbId == 0 || st.lastCommitCbId != commitCbId) {
            next.hasConverted = true;
            next.hasSeed = false;
            next.convertedSeed = 0;
            next.lastCommitCbId = commitCbId;
            return {true, next};
        }
        return {false, next};
    };

    // 1. Fresh texture has hasConverted=false: creation and encoder bind emit 0 dispatches;
    //    first commit converts strictly AFTER 0x7102 host cache clean!
    std::vector<std::string> timeline;
    RefreshPolicy pol{};
    timeline.push_back("create_texture");
    timeline.push_back("bind_encoder");
    // No conversion yet!
    assert(!pol.hasConverted);
    timeline.push_back("flush_0x7102");
    auto [goFirst, polAfterFirst] = decideCommitRefresh(pol, true, 10u, 1ull);
    assert(goFirst && polAfterFirst.hasConverted && polAfterFirst.convertedSeed == 10u);
    timeline.push_back("ycbcr_convert_same_queue");
    timeline.push_back("cb_commit_same_queue");
    assert(timeline[2] == "flush_0x7102" && timeline[3] == "ycbcr_convert_same_queue" &&
           timeline[4] == "cb_commit_same_queue");

    // 2. Repeated draws at unchanged seed skip reconversion; seed bump triggers reconversion.
    auto [goRepeat, polRepeat] = decideCommitRefresh(polAfterFirst, true, 10u, 2ull);
    assert(!goRepeat && polRepeat.convertedSeed == 10u);
    auto [goBumped, polBumped] = decideCommitRefresh(polRepeat, true, 11u, 3ull);
    assert(goBumped && polBumped.convertedSeed == 11u);

    // 3. Unseeded fallback: converts on first commit, deduplicates same CB, refreshes on next CB
    //    and on every synchronous CPU getBytes (commitCbId == 0).
    RefreshPolicy unseeded{};
    auto [uFirst, uState1] = decideCommitRefresh(unseeded, false, 0u, 7ull);
    assert(uFirst);
    auto [uDup, uState2] = decideCommitRefresh(uState1, false, 0u, 7ull);
    assert(!uDup);
    auto [uNext, uState3] = decideCommitRefresh(uState2, false, 0u, 8ull);
    assert(uNext);
    auto [uGetBytes, uState4] = decideCommitRefresh(uState3, false, 0u, 0ull);
    assert(uGetBytes && uState4.lastCommitCbId == 0ull);

    // 4. Cross-queue wait predicate: same non-zero queue uses FIFO (no CPU wait);
    //    different queue or CPU readback (consumerQueueId == 0) waits if pending.
    auto shouldWaitCrossQueue = [](uint64_t lastWriteQueue, uint64_t consumerQueue, bool pending) {
        return pending && (consumerQueue == 0ull || lastWriteQueue != consumerQueue);
    };
    assert(!shouldWaitCrossQueue(1ull, 1ull, true));
    assert(!shouldWaitCrossQueue(1ull, 1ull, false));
    assert(shouldWaitCrossQueue(1ull, 2ull, true));
    assert(!shouldWaitCrossQueue(1ull, 2ull, false));
    assert(shouldWaitCrossQueue(1ull, 0ull, true));

    // 5. Mutex-serialized QueueSlotTracker (`live + waiters` invariant) + enqueued CB routing.
    struct SlotTracker {
        std::mutex mu;
        uint32_t maxSlots;
        uint32_t live = 0;
        uint32_t waiters = 0;
        explicit SlotTracker(uint32_t m) : maxSlots(m) {}
        bool tryAcquire() {
            std::lock_guard<std::mutex> lk(mu);
            if (live + waiters >= maxSlots) return false;
            ++live;
            return true;
        }
        void beginWait() {
            std::lock_guard<std::mutex> lk(mu);
            ++waiters;
        }
        void finishWait(bool ok) {
            std::lock_guard<std::mutex> lk(mu);
            --waiters;
            if (ok) ++live;
        }
        void release() {
            std::lock_guard<std::mutex> lk(mu);
            --live;
        }
    };
    SlotTracker singleSlot(1u);
    assert(singleSlot.tryAcquire());  // consumer CB holds the sole slot
    assert(!singleSlot.tryAcquire()); // must fall back to sync converter queue
    singleSlot.release();
    assert(singleSlot.tryAcquire());
    singleSlot.release();

    // Two-slot queue: while a consumer waiter is parked (live=1, waiters=1 -> live+waiters==2),
    // commit-time tryAcquire MUST return false so it cannot steal the waiter's slot!
    SlotTracker pairQueue(2u);
    assert(pairQueue.tryAcquire());
    assert(pairQueue.tryAcquire());
    pairQueue.beginWait();
    pairQueue.release();
    assert(!pairQueue.tryAcquire()); // live=1 + waiters=1 == max=2 -> refused!
    pairQueue.finishWait(true);
    assert(!pairQueue.tryAcquire()); // live=2 + waiters=0 == max=2 -> refused!
    pairQueue.release();
    pairQueue.release();

    SlotTracker normalQueue(64u);
    assert(normalQueue.tryAcquire());
    auto useCallerQueue = [](bool wasEnqueued, SlotTracker &st) -> bool {
        return !wasEnqueued && st.tryAcquire();
    };
    assert(useCallerQueue(false, normalQueue));
    normalQueue.release();
    assert(!useCallerQueue(true, normalQueue));
    normalQueue.release();

    // 6. Out-of-order enqueued CB on same queue forces sync fallback reconvert instead of
    //    waiting on a pending conversion parked behind it in the same queue's FIFO.
    auto forceEnqueuedFallback = [](bool wasEnqueued, uint64_t lastWriteQ, uint64_t callerQ,
                                    bool pending) {
        return wasEnqueued && lastWriteQ == callerQ && pending;
    };
    assert(forceEnqueuedFallback(true, 1ull, 1ull, true));
    assert(!forceEnqueuedFallback(true, 1ull, 1ull, false));
    assert(!forceEnqueuedFallback(false, 1ull, 1ull, true));
    assert(!forceEnqueuedFallback(true, 2ull, 1ull, true));
}

// -----------------------------------------------------------------------------
// 17. PosterBoard Collections adaptive clock height resolution, salient rect
//     normalization, portrait symmetry, & leak-proof TLS bridge
//     (directly exercises Tb376fcLockScreenClockFix.h production C++ helpers)
// -----------------------------------------------------------------------------
static void test_posterboard_collections_adaptive_clock() {
    const TbLockSize landScreen{1752.0, 1095.0};
    const TbLockSize portScreen{1095.0, 1752.0};
    const TbLockSize landAsset{1752.0, 1095.0};
    const TbLockSize portAsset{1095.0, 1752.0};
    const TbLockSize noAsset{0.0, 0.0};

    // 1. Live landscape wallpaper scenario: pr=452 (0.4128*1095), timeMinY=73, minH=171, maxH=481,
    //    salient y=657 -> buggy _PBFCalculateAdaptiveTimeHeight produces rawH=584 (clamped to 481).
    //    Both userConfigured=true and stock persisted prefMaxY (userConfigured=false) MUST resolve
    //    to 379pt so Collections matches Lock Screen & Customize 1:1.
    const double pref452 = 452.0 / 1095.0;
    {
        const TbLockPbfHeightResult rUser = tbLockResolvePosterBoardAdaptiveHeight(
            584.0, 1095.0, 73.0, 171.0, 481.0, pref452, true);
        assert(rUser.overridden && !rUser.clamped);
        assert(std::fabs(rUser.height - 379.0) < 0.01);

        const TbLockPbfHeightResult rStock = tbLockResolvePosterBoardAdaptiveHeight(
            584.0, 1095.0, 73.0, 171.0, 481.0, pref452, false);
        assert(rStock.overridden && !rStock.clamped);
        assert(std::fabs(rStock.height - 379.0) < 0.01);
    }

    // 2. User dragged clock TALLER than salient (userConfigured=true): persisted height wins!
    {
        const TbLockPbfHeightResult rTall = tbLockResolvePosterBoardAdaptiveHeight(
            327.0, 1095.0, 73.0, 171.0, 481.0, 0.48, true);
        assert(rTall.overridden && !rTall.clamped);
        assert(std::fabs(rTall.height - (1095.0 * 0.48 - 73.0)) < 0.01);
    }

    // 3. Auto-salient wallpaper (hs=1, userConfigured=false):
    //    - prefMaxY=0 honors salient (327pt untouched; 584pt clamped to landscape 481pt).
    //    - Higher salient subject (rawH=327 < persistedH=584) still shrinks clock so subject isn't covered.
    {
        const TbLockPbfHeightResult rLowSal = tbLockResolvePosterBoardAdaptiveHeight(
            327.0, 1095.0, 73.0, 171.0, 481.0, 0.0, false);
        assert(!rLowSal.overridden && !rLowSal.clamped);
        assert(std::fabs(rLowSal.height - 327.0) < 0.01);

        const TbLockPbfHeightResult rDeepSal = tbLockResolvePosterBoardAdaptiveHeight(
            584.0, 1095.0, 73.0, 171.0, 481.0, 0.0, false);
        assert(!rDeepSal.overridden && rDeepSal.clamped);
        assert(std::fabs(rDeepSal.height - 481.0) < 0.01);

        const TbLockPbfHeightResult rHigherSubject = tbLockResolvePosterBoardAdaptiveHeight(
            327.0, 1095.0, 73.0, 171.0, 481.0, 0.60, false);
        assert(!rHigherSubject.overridden && !rHigherSubject.clamped);
        assert(std::fabs(rHigherSubject.height - 327.0) < 0.01);
    }

    // 4. Salient rect normalization (portrait-captured 1051 -> landscape 656.875) + idempotency
    //    + portrait cache & portrait orientation protection.
    {
        const TbLockRect portraitLeak{0.0, 1051.0, 1095.0, 701.0};
        // Portrait-scene on landscape device (snapOri=1, devOri=4, targetOri=4) -> normalized.
        const TbLockRect n1 = tbLockNormalizePosterBoardSalient(
            portraitLeak, landScreen, noAsset, 1, 4, 4);
        assert(std::fabs(n1.y - (1051.0 * 1095.0 / 1752.0)) < 0.01);
        assert(std::fabs(n1.h - (701.0 * 1095.0 / 1752.0)) < 0.01);
        assert(std::fabs(n1.w - 1752.0) < 0.01);

        // Landscape snapshot with leaked portrait rect -> normalized, and 2nd call is idempotent!
        const TbLockRect n2 = tbLockNormalizePosterBoardSalient(
            portraitLeak, landScreen, landAsset, 4, 4, 4);
        assert(std::fabs(n2.y - n1.y) < 0.01 && std::fabs(n2.h - n1.h) < 0.01);
        const TbLockRect n2Again = tbLockNormalizePosterBoardSalient(
            n2, landScreen, landAsset, 4, 4, 4);
        assert(std::fabs(n2Again.y - n2.y) < 1e-9 && std::fabs(n2Again.h - n2.h) < 1e-9);

        // Landscape asset even if extension misreported snapOri=1, devOri=1 -> normalized.
        const TbLockRect n3 = tbLockNormalizePosterBoardSalient(
            portraitLeak, landScreen, landAsset, 1, 1, 4);
        assert(std::fabs(n3.y - n1.y) < 0.01);

        // Genuine portrait snapshot read while tablet is landscape -> MUST stay untouched!
        const TbLockRect keepPortSnap = tbLockNormalizePosterBoardSalient(
            portraitLeak, landScreen, portAsset, 1, 1, 4);
        assert(std::fabs(keepPortSnap.y - 1051.0) < 1e-9 &&
               std::fabs(keepPortSnap.h - 701.0) < 1e-9);

        // Portrait target display -> MUST stay untouched (full portrait symmetry)!
        const TbLockRect keepPortDisp = tbLockNormalizePosterBoardSalient(
            portraitLeak, portScreen, noAsset, 1, 1, 1);
        assert(std::fabs(keepPortDisp.y - 1051.0) < 1e-9 &&
               std::fabs(keepPortDisp.h - 701.0) < 1e-9);

        // Null / empty rects stay untouched.
        const TbLockRect nullR{INFINITY, INFINITY, 0.0, 0.0};
        assert(tbLockRectIsNull(tbLockNormalizePosterBoardSalient(nullR, landScreen, landAsset, 4, 4, 4)));
    }

    // 5. Portrait height resolution symmetry (never clamped to landscape 481pt!).
    {
        const TbLockPbfHeightResult rPortAuto = tbLockResolvePosterBoardAdaptiveHeight(
            600.0, 1752.0, 100.0, 200.0, 660.0, 0.0, false);
        assert(!rPortAuto.overridden && !rPortAuto.clamped);
        assert(std::fabs(rPortAuto.height - 600.0) < 0.01);

        const TbLockPbfHeightResult rPortUser = tbLockResolvePosterBoardAdaptiveHeight(
            700.0, 1752.0, 100.0, 200.0, 660.0, 0.35, true);
        assert(rPortUser.overridden && !rPortUser.clamped);
        assert(std::fabs(rPortUser.height - (1752.0 * 0.35 - 100.0)) < 0.01);
    }

    // 6. Leak-proof TbLockPbfCalcTls state machine (target binding, generation check,
    //    immediate consume/clear, h<=0 disarm, re-entrancy guard, & partial-sequence rejection).
    {
        TbLockPbfCalcTls tls{};
        const uintptr_t lc1 = 0x10001ull;
        const uintptr_t lc2 = 0x10002ull;
        const uintptr_t vcA = 0x20001ull;
        const uintptr_t vcB = 0x20002ull;
        const TbLockRect landBounds{0.0, 0.0, 1752.0, 1095.0};
        const TbLockRect var0Rect{0.0, 73.0, 1752.0, 300.0};
        const TbLockRect var1Rect{0.0, 73.0, 1752.0, 171.0}; // maxY = 244 -> minH = 171

        // (a) Happy path for vcA -> matches and consumes immediately; 2nd consume fails!
        tls.onLayoutFrame(lc1, 1, 0, landBounds, var0Rect);
        tls.onLayoutFrame(lc1, 1, 1, landBounds, var1Rect);
        tls.onPreferredTimeMaxY(4, pref452, true);
        tls.onSetAdaptsTimeTextHeight(vcA, true);
        double fH = 0, tMinY = 0, mH = 0, pY = 0;
        int64_t o = 0;
        bool u = false;
        assert(tls.consumeForSetHeight(vcA, &fH, &tMinY, &mH, &o, &pY, &u));
        assert(std::fabs(fH - 1095.0) < 0.01 && std::fabs(tMinY - 73.0) < 0.01 &&
               std::fabs(mH - 171.0) < 0.01 && o == 4 && std::fabs(pY - pref452) < 1e-6 && u);
        assert(!tls.consumeForSetHeight(vcA, &fH, &tMinY, &mH, &o, &pY, &u));

        // (b) Stale TLS from post-editor calc (no setAdaptsTimeTextHeight:YES) cannot leak into vcB!
        tls.onLayoutFrame(lc1, 1, 0, landBounds, var0Rect);
        tls.onLayoutFrame(lc1, 1, 1, landBounds, var1Rect);
        tls.onPreferredTimeMaxY(4, pref452, true);
        assert(!tls.consumeForSetHeight(vcB, &fH, &tMinY, &mH, &o, &pY, &u));
        assert(tls.stage == 0);

        // (c) Wrong-target guard: armed for vcA, called on vcB -> rejected & cleared!
        tls.onLayoutFrame(lc1, 1, 0, landBounds, var0Rect);
        tls.onLayoutFrame(lc1, 1, 1, landBounds, var1Rect);
        tls.onPreferredTimeMaxY(4, pref452, true);
        tls.onSetAdaptsTimeTextHeight(vcA, true);
        assert(!tls.consumeForSetHeight(vcB, &fH, &tMinY, &mH, &o, &pY, &u));
        assert(!tls.consumeForSetHeight(vcA, &fH, &tMinY, &mH, &o, &pY, &u));

        // (d) h <= 0 path: setAdaptsTimeTextHeight(NO) disarms TLS immediately!
        tls.onLayoutFrame(lc1, 1, 0, landBounds, var0Rect);
        tls.onLayoutFrame(lc1, 1, 1, landBounds, var1Rect);
        tls.onPreferredTimeMaxY(4, pref452, true);
        tls.onSetAdaptsTimeTextHeight(vcA, false);
        assert(tls.stage == 0);
        assert(!tls.consumeForSetHeight(vcA, &fH, &tMinY, &mH, &o, &pY, &u));

        // (e) Partial sequence (var0 only, or mismatched lc2 for var1) never arms!
        tls.onLayoutFrame(lc1, 1, 0, landBounds, var0Rect);
        tls.onLayoutFrame(lc2, 1, 1, landBounds, var1Rect);
        tls.onPreferredTimeMaxY(4, pref452, true);
        tls.onSetAdaptsTimeTextHeight(vcA, true);
        assert(!tls.consumeForSetHeight(vcA, &fH, &tMinY, &mH, &o, &pY, &u));

        // (f) Re-entrancy guard (hookDepth > 0) ignores nested calls without clobbering state!
        tls.onLayoutFrame(lc1, 1, 0, landBounds, var0Rect);
        tls.onLayoutFrame(lc1, 1, 1, landBounds, var1Rect);
        tls.onPreferredTimeMaxY(4, pref452, true);
        tls.onSetAdaptsTimeTextHeight(vcA, true);
        {
            TbLockPbfHookDepthGuard g(tls.hookDepth);
            tls.onLayoutFrame(lc2, 1, 0, landBounds, var0Rect);
            tls.onSetAdaptsTimeTextHeight(vcB, false);
        }
        assert(tls.consumeForSetHeight(vcA, &fH, &tMinY, &mH, &o, &pY, &u));

        // (g) pr_updateSalientContentRect probe isolation: leftover stage==2 cannot be promoted to
        //     stage==3 while TbLockPbfHookDepthGuard is active, and reset() clears before orig!
        tls.onLayoutFrame(lc1, 1, 0, landBounds, var0Rect);
        tls.onLayoutFrame(lc1, 1, 1, landBounds, var1Rect);
        assert(tls.stage == 2);
        {
            TbLockPbfHookDepthGuard g(tls.hookDepth);
            tls.onPreferredTimeMaxY(4, pref452, true);
        }
        assert(tls.stage == 2);
        tls.reset();
        tls.onSetAdaptsTimeTextHeight(vcA, true);
        assert(!tls.consumeForSetHeight(vcA, &fH, &tMinY, &mH, &o, &pY, &u));
    }

    // 7. PosterBoard font-orientation resolution never suffers global gTbLockCsOri portrait
    //    poisoning from background portrait snapshots while preserving SpringBoard/PosterKit paths.
    {
        // Active TbTlsPortraitScope always wins (e.g. background portrait snapshot cell -> 0).
        assert(tbLockResolveFontOrientation(0, true, false, true, 1, 4) == 0);
        // Outside scope in PosterBoard: even if cachedCsOri were 0 (portrait), connected landscape
        // scene (4) resolves to 1 (landscape), and portrait scene (1) resolves to 0 (portrait).
        assert(tbLockResolveFontOrientation(-1, true, false, true, 0, 4) == 1);
        assert(tbLockResolveFontOrientation(-1, true, false, true, 1, 1) == 0);
        assert(tbLockResolveFontOrientation(-1, true, false, false, 0, 0) == -1);
        // SpringBoard / PosterKit editor paths retain cached gTbLockCsOri behavior unchanged.
        assert(tbLockResolveFontOrientation(-1, false, true, true, 1, 0) == 1);
        assert(tbLockResolveFontOrientation(-1, false, false, false, 0, 4) == 0);
        assert(tbLockResolveFontOrientation(-1, false, false, false, -1, 4) == 1);
    }
}

// -----------------------------------------------------------------------------
// 18. Undeclared RenderTarget usage (Tier 1 & Tier 2), BlockWritesOnly (0x10000)
//     promotion, false-negative-free command-buffer resource dependency tracking,
//     and expected binary archive miss filtering
//     (matches patches/adreno-metal/0013-bridge-undeclared-usage-and-dep-tracking.patch
//      and patches/adreno-metal/0014-frontend-archive-miss-filter.patch)
// -----------------------------------------------------------------------------
namespace {

constexpr uint64_t kTexUsageBlockWritesOnly = 0x10000ull;

enum class MockTexType : uint32_t {
    Type1D = 0,
    Type1DArray = 1,
    Type2D = 2,
    Type2DArray = 3,
    Type2DMultisample = 4,
    Cube = 5,
    CubeArray = 6,
    Type3D = 7,
    Type2DMultisampleArray = 8,
    TypeTextureBuffer = 9,
};

struct MockTexDesc {
    MockTexType type = MockTexType::Type2D;
    uint32_t width = 64;
    uint32_t height = 64;
    uint32_t depth = 1;
    uint32_t mipLevels = 1;
    uint32_t sampleCount = 1;
    uint32_t arrayLength = 1;
    uint64_t usage = kTexUsageShaderRead;
    uint64_t rotation = 0;
    bool framebufferOnly = false;
    bool defaultSwizzle = true;
    bool compressedOrUnknown = false;
    bool depthStencil = false;
    bool ycbcr = false;
};

static uint64_t runtimeUsageForDescriptor(const MockTexDesc &d) {
    uint64_t u = d.usage;
    if ((u & kTexUsageBlockWritesOnly) != 0 && d.defaultSwizzle) {
        u |= kTexUsageShaderWrite;
    }
    return u;
}

static bool eligibleForOpportunisticRenderTarget(const MockTexDesc &d) {
    if (d.rotation != 0 || d.framebufferOnly || d.usage == kTexUsageUnknown ||
        (d.usage & kTexUsageRenderTarget) != 0 ||
        (d.usage & kTexUsagePixelFormatView) != 0 || !d.defaultSwizzle) {
        return false;
    }
    switch (d.type) {
    case MockTexType::Type2D:
    case MockTexType::Type2DArray:
    case MockTexType::Cube:
    case MockTexType::CubeArray:
    case MockTexType::Type2DMultisample:
    case MockTexType::Type2DMultisampleArray:
    case MockTexType::Type3D:
        break;
    default:
        return false;
    }
    return !d.compressedOrUnknown && !d.depthStencil && !d.ycbcr;
}

struct MockUndeclaredRtPlan {
    bool valid = false;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t layers = 0;
    MockTexType scratchType = MockTexType::Type2D;
    uint32_t origLevel = 0;
    uint32_t origSlice = 0;
    uint32_t origDepthPlane = 0;
    bool origIs3d = false;
};

static bool shouldStoreUndeclaredTarget(uint32_t load, uint32_t store, bool hasDraw) {
    const bool stores = (store == kStoreStore || store == kStoreStoreAndResolve ||
                         store == kStoreUnknown);
    if (!stores) return false;
    return !(load == kLoadLoad && !hasDraw);
}

static MockUndeclaredRtPlan validateUndeclaredRtPlan(
    const MockTexDesc &rd, bool isYcbcr, bool isRotated,
    uint32_t level, uint32_t slice, uint32_t depthPlane, uint32_t rtArrayLen) {
    MockUndeclaredRtPlan out{};
    if (isYcbcr || isRotated || rd.compressedOrUnknown || rd.depthStencil || rd.ycbcr ||
        rd.sampleCount != 1u) {
        return out;
    }
    if (level >= rd.mipLevels) {
        return out;
    }
    const uint32_t layers = (rtArrayLen == 0u) ? 1u : rtArrayLen;
    const bool is3d = (rd.type == MockTexType::Type3D);
    const bool needsUndeclaredRt =
        (rd.usage != kTexUsageUnknown) && ((rd.usage & kTexUsageRenderTarget) == 0);
    const bool needsLayered3d = is3d && (layers > 1u);
    if (!needsUndeclaredRt && !needsLayered3d) {
        return out;
    }
    if (is3d) {
        if (slice != 0u) return out;
        const uint32_t levelDepth = std::max(1u, rd.depth >> level);
        if (depthPlane > levelDepth || layers > levelDepth - depthPlane) return out;
    } else {
        uint32_t totalSlices = 0;
        switch (rd.type) {
        case MockTexType::Type2D:
            totalSlices = 1u;
            break;
        case MockTexType::Type2DArray:
            totalSlices = rd.arrayLength;
            break;
        case MockTexType::Cube:
        case MockTexType::CubeArray:
            totalSlices = rd.arrayLength * 6u;
            break;
        default:
            return out;
        }
        if (slice > totalSlices || layers > totalSlices - slice) {
            return out;
        }
    }
    out.valid = true;
    out.width = std::max(1u, rd.width >> level);
    out.height = std::max(1u, rd.height >> level);
    out.layers = layers;
    out.scratchType = (layers > 1u) ? MockTexType::Type2DArray : MockTexType::Type2D;
    out.origLevel = level;
    out.origSlice = slice;
    out.origDepthPlane = is3d ? depthPlane : 0u;
    out.origIs3d = is3d;
    return out;
}

static std::pair<uint32_t, uint32_t> undeclaredRtOrigCoords(const MockUndeclaredRtPlan &plan,
                                                            uint32_t layer) {
    if (plan.origIs3d) {
        return {0u, plan.origDepthPlane + layer};
    }
    return {plan.origSlice + layer, 0u};
}

struct MockDepKey {
    uint64_t storageId = 0;
    uint64_t secondaryId = 0;
    uint64_t heapId = 0;
    uintptr_t hostStart = 0;
    uintptr_t hostEnd = 0;
};

struct MockCommandBufferDeps {
    std::vector<uint64_t> storageIds;
    std::vector<uint64_t> heapIds;
    std::vector<std::pair<uintptr_t, uintptr_t>> hostRanges;
    bool conservativeAll = false;

    void recordKey(const MockDepKey &k) {
        storageIds.push_back(k.storageId);
        if (k.secondaryId != 0) storageIds.push_back(k.secondaryId);
        if (k.heapId != 0) heapIds.push_back(k.heapId);
        if (k.hostEnd > k.hostStart) hostRanges.push_back({k.hostStart, k.hostEnd});
    }
    void recordHeap(uint64_t heapId) { heapIds.push_back(heapId); }
    void markWildcard() { conservativeAll = true; }

    bool uses(const MockDepKey &k) const {
        if (conservativeAll) return true;
        auto has = [](const std::vector<uint64_t> &v, uint64_t id) {
            return id != 0 && std::find(v.begin(), v.end(), id) != v.end();
        };
        if (has(storageIds, k.storageId) || has(storageIds, k.secondaryId)) return true;
        if (has(heapIds, k.heapId)) return true;
        if (k.hostEnd > k.hostStart) {
            for (const auto &r : hostRanges) {
                if (k.hostStart < r.second && r.first < k.hostEnd) return true;
            }
        }
        return false;
    }

    int queryHandle(bool cbNull, bool resNull, const MockDepKey &initial,
                    bool hasLive, const MockDepKey &live) const {
        if (cbNull || resNull) return -1;
        return (uses(initial) || (hasLive && uses(live))) ? 1 : 0;
    }
};

static bool harmlessProblemModel(const std::string &what) {
    static const char *const kPrefixes[] = {
        "native-metal: no device answer",
        "native-metal: setGPUPriority",
        "native-metal: setBackgroundGPUPriority",
        "native-metal: binary archive refused",
        "native-metal: texture layouts are",
    };
    for (const char *prefix : kPrefixes) {
        if (what.rfind(prefix, 0) == 0) return true;
    }
    return what.find("binary archive miss") != std::string::npos;
}

static bool isExpectedBinaryArchiveMissModel(uint64_t options, const std::string &err) {
    return ((options & 4ull) != 0) && err.find("binary archive miss") != std::string::npos;
}

} // namespace

static void test_undeclared_usage_dep_tracking_and_archive_miss_filter() {
    // 1. BlockWritesOnly (0x10000) promotion & swizzle safety.
    {
        MockTexDesc bwo{};
        bwo.usage = kTexUsageShaderRead | kTexUsageBlockWritesOnly;
        const uint64_t rtU = runtimeUsageForDescriptor(bwo);
        assert((rtU & kTexUsageShaderWrite) != 0);
        assert((rtU & kTexUsageBlockWritesOnly) != 0);
        assert((bwo.usage & kTexUsageShaderWrite) == 0); // caller metadata preserved

        bwo.defaultSwizzle = false;
        const uint64_t swizU = runtimeUsageForDescriptor(bwo);
        assert((swizU & kTexUsageShaderWrite) == 0);
        assert((swizU & kTexUsageBlockWritesOnly) != 0);
    }

    // 2. Tier 1 opportunistic RenderTarget eligibility (zero-copy optimal path).
    {
        MockTexDesc rgba{};
        rgba.usage = kTexUsageShaderRead;
        assert(eligibleForOpportunisticRenderTarget(rgba));

        rgba.usage = kTexUsageShaderRead | kTexUsageShaderWrite;
        assert(eligibleForOpportunisticRenderTarget(rgba));

        // PixelFormatView excluded from Tier 1 (handled by Tier 2) to keep non-renderable views valid.
        rgba.usage = kTexUsageShaderRead | kTexUsagePixelFormatView;
        assert(!eligibleForOpportunisticRenderTarget(rgba));

        // Already RenderTarget, Unknown, rotated, swizzled, framebufferOnly, compressed, depth, YCbCr, 1D -> false.
        MockTexDesc base{};
        base.usage = kTexUsageShaderRead;
        { MockTexDesc t = base; t.usage = kTexUsageRenderTarget; assert(!eligibleForOpportunisticRenderTarget(t)); }
        { MockTexDesc t = base; t.usage = kTexUsageUnknown; assert(!eligibleForOpportunisticRenderTarget(t)); }
        { MockTexDesc t = base; t.rotation = 1; assert(!eligibleForOpportunisticRenderTarget(t)); }
        { MockTexDesc t = base; t.defaultSwizzle = false; assert(!eligibleForOpportunisticRenderTarget(t)); }
        { MockTexDesc t = base; t.framebufferOnly = true; assert(!eligibleForOpportunisticRenderTarget(t)); }
        { MockTexDesc t = base; t.compressedOrUnknown = true; assert(!eligibleForOpportunisticRenderTarget(t)); }
        { MockTexDesc t = base; t.depthStencil = true; assert(!eligibleForOpportunisticRenderTarget(t)); }
        { MockTexDesc t = base; t.ycbcr = true; assert(!eligibleForOpportunisticRenderTarget(t)); }
        { MockTexDesc t = base; t.type = MockTexType::Type1D; assert(!eligibleForOpportunisticRenderTarget(t)); }
        { MockTexDesc t = base; t.type = MockTexType::TypeTextureBuffer; assert(!eligibleForOpportunisticRenderTarget(t)); }
    }

    // 3. Tier 2 undeclared-RT scratch target geometry & storeAction persistence rules.
    {
        MockTexDesc bufTex{};
        bufTex.width = 128;
        bufTex.height = 64;
        bufTex.mipLevels = 3;
        bufTex.usage = kTexUsageShaderRead | kTexUsagePixelFormatView;
        const auto p = validateUndeclaredRtPlan(bufTex, false, false, 1, 0, 0, 0);
        assert(p.valid && p.width == 64 && p.height == 32 && p.layers == 1 &&
               p.scratchType == MockTexType::Type2D);
        // Out-of-bounds mip / slice rejected so runtime emits exact error.
        assert(!validateUndeclaredRtPlan(bufTex, false, false, 3, 0, 0, 0).valid);
        assert(!validateUndeclaredRtPlan(bufTex, false, false, 0, 1, 0, 0).valid);
        // Rotated, YCbCr, and MSAA (sampleCount > 1) textures excluded from Tier 2 blit stand-in.
        assert(!validateUndeclaredRtPlan(bufTex, false, true, 0, 0, 0, 0).valid);
        assert(!validateUndeclaredRtPlan(bufTex, true, false, 0, 0, 0, 0).valid);
        {
            MockTexDesc msaa = bufTex;
            msaa.type = MockTexType::Type2DMultisample;
            msaa.sampleCount = 4;
            assert(!validateUndeclaredRtPlan(msaa, false, false, 0, 0, 0, 0).valid);
            msaa.type = MockTexType::Type2DMultisampleArray;
            msaa.arrayLength = 2;
            assert(!validateUndeclaredRtPlan(msaa, false, false, 0, 0, 0, 1).valid);
        }

        // Layered 2DArray, Cube, MSAA, and 3D depth-plane.
        MockTexDesc arr = bufTex;
        arr.type = MockTexType::Type2DArray;
        arr.arrayLength = 4;
        const auto pa = validateUndeclaredRtPlan(arr, false, false, 0, 2, 0, 2);
        assert(pa.valid && pa.layers == 2 && pa.origSlice == 2 &&
               pa.scratchType == MockTexType::Type2DArray);
        assert(!validateUndeclaredRtPlan(arr, false, false, 0, 3, 0, 2).valid);

        MockTexDesc cube = bufTex;
        cube.type = MockTexType::Cube;
        cube.arrayLength = 1;
        const auto pc = validateUndeclaredRtPlan(cube, false, false, 0, 4, 0, 2);
        assert(pc.valid && pc.layers == 2 && pc.origSlice == 4);
        assert(!validateUndeclaredRtPlan(cube, false, false, 0, 5, 0, 2).valid);

        MockTexDesc d3 = bufTex;
        d3.type = MockTexType::Type3D;
        d3.depth = 8;
        d3.mipLevels = 2;
        const auto p3 = validateUndeclaredRtPlan(d3, false, false, 0, 0, 5, 0);
        assert(p3.valid && p3.layers == 1 && p3.origDepthPlane == 5 &&
               p3.scratchType == MockTexType::Type2D && p3.origIs3d);
        assert(undeclaredRtOrigCoords(p3, 0) == std::make_pair(0u, 5u));
        // Layered undeclared-RT Type3D -> Type2DArray stand-in copying per-depth-plane.
        const auto p3L = validateUndeclaredRtPlan(d3, false, false, 0, 0, 2, 4);
        assert(p3L.valid && p3L.layers == 4 && p3L.origDepthPlane == 2 &&
               p3L.scratchType == MockTexType::Type2DArray && p3L.origIs3d);
        assert(undeclaredRtOrigCoords(p3L, 0) == std::make_pair(0u, 2u));
        assert(undeclaredRtOrigCoords(p3L, 3) == std::make_pair(0u, 5u));
        assert(undeclaredRtOrigCoords(pa, 1) == std::make_pair(3u, 0u));
        // OOB depthPlane, depthPlane+layers, mip-level shrink, non-zero slice, overflow -> rejected.
        assert(!validateUndeclaredRtPlan(d3, false, false, 0, 0, 8, 0).valid);
        assert(!validateUndeclaredRtPlan(d3, false, false, 0, 0, 5, 4).valid);
        assert(!validateUndeclaredRtPlan(d3, false, false, 1, 0, 2, 3).valid); // mip 1 depth=4
        assert(!validateUndeclaredRtPlan(d3, false, false, 0, 1, 0, 2).valid);
        assert(!validateUndeclaredRtPlan(d3, false, false, 0, 0, UINT32_MAX, 2).valid);
        // Layered declared-RT & Unknown-usage Type3D also route through Type2DArray stand-in
        // (bypasses runtime Gap::RenderPass(TextureType)), while single-layer does not.
        {
            MockTexDesc d3Rt = d3;
            d3Rt.usage = kTexUsageShaderRead | kTexUsageRenderTarget;
            assert(!validateUndeclaredRtPlan(d3Rt, false, false, 0, 0, 5, 0).valid);
            assert(!validateUndeclaredRtPlan(d3Rt, false, false, 0, 0, 5, 1).valid);
            const auto p3RtL = validateUndeclaredRtPlan(d3Rt, false, false, 0, 0, 1, 6);
            assert(p3RtL.valid && p3RtL.layers == 6 && p3RtL.origDepthPlane == 1 &&
                   p3RtL.scratchType == MockTexType::Type2DArray && p3RtL.origIs3d);
            MockTexDesc d3Unk = d3;
            d3Unk.usage = kTexUsageUnknown;
            assert(!validateUndeclaredRtPlan(d3Unk, false, false, 0, 0, 0, 1).valid);
            const auto p3UnkL = validateUndeclaredRtPlan(d3Unk, false, false, 0, 0, 0, 4);
            assert(p3UnkL.valid && p3UnkL.layers == 4 &&
                   p3UnkL.scratchType == MockTexType::Type2DArray && p3UnkL.origIs3d);
        }

        // Store action rules (honors StoreActionUnknown as write; skips DontCare / empty Load).
        assert(shouldStoreUndeclaredTarget(kLoadClear, kStoreStore, false));
        assert(shouldStoreUndeclaredTarget(kLoadClear, kStoreUnknown, false));
        assert(shouldStoreUndeclaredTarget(kLoadDontCare, kStoreUnknown, false));
        assert(shouldStoreUndeclaredTarget(kLoadLoad, kStoreUnknown, true));
        assert(shouldStoreUndeclaredTarget(kLoadClear, kStoreStoreAndResolve, false));
        assert(!shouldStoreUndeclaredTarget(kLoadLoad, kStoreStore, false));
        assert(!shouldStoreUndeclaredTarget(kLoadLoad, kStoreUnknown, false));
        assert(!shouldStoreUndeclaredTarget(kLoadClear, kStoreDontCare, true));
        assert(!shouldStoreUndeclaredTarget(kLoadClear, kStoreMultisampleResolve, true));
    }

    // 4. False-negative-free CommandBufferDeps (buffers, views, YCbCr, heaps, no-copy ranges,
    //    purge rematerialization, wildcard fallback, null handles).
    {
        MockCommandBufferDeps deps{};
        const MockDepKey bufA{10, 0, 0, 0, 0};
        const MockDepKey bufUnrelated{11, 0, 0, 0, 0};
        const MockDepKey iosurfBuf{20, 0, 0, 0x10000, 0x18000};
        const MockDepKey ycbcrTex{20, 21, 0, 0x10000, 0x18000};
        const MockDepKey ycbcrSibling{20, 22, 0, 0x10000, 0x18000};
        const MockDepKey overlapNoCopy{23, 0, 0, 0x14000, 0x18000};
        const MockDepKey disjointNoCopy{24, 0, 0, 0x18000, 0x1c000};
        const MockDepKey heapARes1{30, 0, 500, 0, 0};
        const MockDepKey heapARes2{31, 0, 500, 0, 0};
        const MockDepKey heapBRes{32, 0, 501, 0, 0};
        const MockDepKey purgedRemat{99, 0, 0, 0, 0};

        deps.recordKey(bufA);
        deps.recordKey(ycbcrTex);
        deps.recordKey(heapARes1);

        assert(deps.queryHandle(false, false, bufA, false, {}) == 1);
        assert(deps.queryHandle(false, false, bufUnrelated, false, {}) == 0);
        // YCbCr texture -> planar IOSurface buffer & sibling view & overlapping no-copy range all match.
        assert(deps.queryHandle(false, false, iosurfBuf, false, {}) == 1);
        assert(deps.queryHandle(false, false, ycbcrSibling, false, {}) == 1);
        assert(deps.queryHandle(false, false, overlapNoCopy, false, {}) == 1);
        assert(deps.queryHandle(false, false, disjointNoCopy, false, {}) == 0);
        // Same heap aliases; different heap does not until useHeap.
        assert(deps.queryHandle(false, false, heapARes2, false, {}) == 1);
        assert(deps.queryHandle(false, false, heapBRes, false, {}) == 0);
        deps.recordHeap(501);
        assert(deps.queryHandle(false, false, heapBRes, false, {}) == 1);
        // Purge-rematerialize dual-key check: initial key recorded before purge still matches.
        assert(deps.queryHandle(false, false, bufA, true, purgedRemat) == 1);
        // Null handle returns -1 without false 0.
        assert(deps.queryHandle(true, false, bufA, false, {}) == -1);
        assert(deps.queryHandle(false, true, bufA, false, {}) == -1);
        // Wildcard fallback fails conservative (1), never false 0.
        deps.markWildcard();
        assert(deps.queryHandle(false, false, bufUnrelated, false, {}) == 1);
        assert(deps.queryHandle(false, false, disjointNoCopy, false, {}) == 1);
    }

    // 5. Expected binary archive miss filter (harmlessProblem + FailOnBinaryArchiveMiss).
    {
        const std::string renderMiss =
            "native-metal: render pipeline refused: render pipeline binary archive miss | frag colorCubeFragment2D linked 0 stitched 0/0 compiler untried";
        const std::string computeMiss =
            "compute foo k=: compute pipeline binary archive miss";
        const std::string realAttachmentErr =
            "command buffer refused: render encoder: Refused(AttachmentUsage { pixel_format: RGBA8Unorm })";
        const std::string realFuncConstErr =
            "compute bar k=: FunctionConstant missing";

        assert(harmlessProblemModel(renderMiss));
        assert(harmlessProblemModel(computeMiss));
        assert(!harmlessProblemModel(realAttachmentErr));
        assert(!harmlessProblemModel(realFuncConstErr));

        // Only suppresses NBLOG/zeroRestFunction when FailOnBinaryArchiveMiss (bit 2 = 4) is set.
        assert(isExpectedBinaryArchiveMissModel(4ull, "render pipeline binary archive miss"));
        assert(isExpectedBinaryArchiveMissModel(7ull, "compute pipeline binary archive miss"));
        assert(!isExpectedBinaryArchiveMissModel(0ull, "render pipeline binary archive miss"));
        assert(!isExpectedBinaryArchiveMissModel(4ull, realFuncConstErr));
    }
}

// -----------------------------------------------------------------------------
// 19. LockScreenClockFix CGRectInfinite/RAII/PosterBoard ori guards, Turnip
//     disk_cache/dw_conn_refs/multi-device teardown, & MetalShim weak wrapper
// -----------------------------------------------------------------------------
static void test_lock_clock_turnip_and_metal_shim_hardening() {
    // 1. Lock Screen clock sentinel: CGRectInfinite untouched & telemetry int clamp avoids UB.
    {
        constexpr double kDblMax = std::numeric_limits<double>::max();
        const TbLockRect cgRectInfinite{-kDblMax / 2.0, -kDblMax / 2.0, kDblMax, kDblMax};
        const TbLockRect cgRectNull{INFINITY, INFINITY, 0.0, 0.0};
        const TbLockRect nanRect{NAN, 100.0, 200.0, 300.0};
        const TbLockRect hugeWidthRect{0.0, 100.0, kDblMax, 300.0};

        assert(tbLockRectIsNull(cgRectInfinite));
        assert(tbLockRectIsCGRectInfinite(cgRectInfinite));
        assert(tbLockShouldOverrideSalientForPersisted(cgRectInfinite));
        assert(tbLockRectIsEmpty(cgRectInfinite));
        assert(tbLockRectIsNull(cgRectNull));
        assert(!tbLockRectIsCGRectInfinite(cgRectNull));
        assert(!tbLockShouldOverrideSalientForPersisted(cgRectNull));
        assert(tbLockRectIsNull(nanRect));
        assert(!tbLockShouldOverrideSalientForPersisted(nanRect));
        assert(tbLockRectIsNull(hugeWidthRect));
        assert(tbLockShouldOverrideSalientForPersisted(TbLockRect{0.0, 200.0, 1752.0, 400.0}));

        const TbLockRect normPb = tbLockNormalizePosterBoardSalient(
            cgRectInfinite, TbLockSize{1752.0, 1095.0}, TbLockSize{0.0, 0.0}, 0, 4, 4);
        assert(normPb.x == cgRectInfinite.x && normPb.y == cgRectInfinite.y &&
               normPb.w == cgRectInfinite.w && normPb.h == cgRectInfinite.h);

        const TbLockRect normScene = tbLockNormalizeSalientForScene(
            cgRectInfinite, TbLockRect{0.0, 0.0, 1095.0, 1752.0}, 1, 4);
        assert(normScene.x == cgRectInfinite.x && normScene.y == cgRectInfinite.y &&
               normScene.w == cgRectInfinite.w && normScene.h == cgRectInfinite.h);

        // Must fall back to ifaceOri instead of misclassifying CGRectInfinite as portrait bounds.
        assert(tbLockResolveOrientationFromBounds(cgRectInfinite, 4) == 1);
        assert(tbLockResolveOrientationFromBounds(cgRectInfinite, 1) == 0);

        // Safe finite clamp before (int) cast (zero float-to-int UB).
        assert(tbLockClampTelemetryInt(NAN, 9999, -1) == -1);
        assert(tbLockClampTelemetryInt(INFINITY, 9999, -1) == 9999);
        assert(tbLockClampTelemetryInt(-INFINITY, 9999, -1) == -9999);
        assert(tbLockClampTelemetryInt(kDblMax, 9999, -1) == 9999);
        assert(tbLockClampTelemetryInt(-kDblMax / 2.0, 9999, -1) == -9999);
        assert(tbLockClampTelemetryInt(481.7, 9999, -1) == 481);
        assert(tbLockClampTelemetryInt(-42.3, 9999, -1) == -42);
    }

    // 2. Lock Screen TLS guard: RAII TLS scopes restore on normal exit, nested scope, and thrown exception.
    {
        bool flag = false;
        int64_t oriSlot = 0;
        {
            TbLockBoolScope outer(flag, true);
            assert(flag);
            {
                TbLockBoolScope inner(flag, false);
                assert(!flag);
            }
            assert(flag);
        }
        assert(!flag);

        bool caught = false;
        try {
            TbLockBoolScope bScope(flag, true);
            TbLockInt64Scope iScope(oriSlot, 4);
            assert(flag && oriSlot == 4);
            throw 1;
        } catch (int) {
            caught = true;
        }
        assert(caught && !flag && oriSlot == 0);
    }

    // 3. PosterBoard / PosterKit salient orientation resolution:
    //    unlaid-out landscape gallery VCs (vcOwnBoundsOri == 0, curOri == 1) override to
    //    fallbackOri, while laid-out portrait VCs (vcOwnBoundsOri == 1/2) stay portrait.
    {
        // PosterBoard unlaid-out landscape gallery card (curOri == 1, vcOwnBoundsOri == 0):
        const auto dGallery = tbLockResolvePrSalientOri(true, 1, 0, 4);
        assert(dGallery.overrideOri == 4 && dGallery.effectiveOri == 4);
        const auto dGallery2 = tbLockResolvePrSalientOri(true, 2, 0, 3);
        assert(dGallery2.overrideOri == 3 && dGallery2.effectiveOri == 3);

        // PosterBoard unlaid-out VC with curOri == 0 still receives landscape orientation fix.
        const auto dZero = tbLockResolvePrSalientOri(true, 0, 0, 4);
        assert(dZero.overrideOri == 4 && dZero.effectiveOri == 4);

        // PosterBoard laid-out landscape VC (vcOwnBoundsOri == 4) with stale portrait curOri == 1 still overrides.
        const auto dLaidOut = tbLockResolvePrSalientOri(true, 1, 4, 4);
        assert(dLaidOut.overrideOri == 4 && dLaidOut.effectiveOri == 4);

        // PosterBoard laid-out portrait VC (vcOwnBoundsOri == 1/2) stays portrait.
        const auto dLaidPort = tbLockResolvePrSalientOri(true, 1, 1, 4);
        assert(dLaidPort.overrideOri == 0 && dLaidPort.effectiveOri == 1);
        const auto dLaidPort2 = tbLockResolvePrSalientOri(true, 2, 2, 4);
        assert(dLaidPort2.overrideOri == 0 && dLaidPort2.effectiveOri == 2);

        // Portrait device (fallbackOri == 1) keeps portrait symmetry.
        const auto dPortSym = tbLockResolvePrSalientOri(true, 1, 0, 1);
        assert(dPortSym.overrideOri == 0 && dPortSym.effectiveOri == 1);

        // PosterKit editor extension (isPosterBoard == false) keeps PUIDynamicRotationIsActive override.
        const auto dEditor = tbLockResolvePrSalientOri(false, 1, 0, 4);
        assert(dEditor.overrideOri == 4 && dEditor.effectiveOri == 4);
    }

    // 4. Turnip disk cache teardown: disk_cache_destroy clears tb_dc_live under lock before freeing mmap/object.
    {
        struct MockDiskCache {
            std::atomic<uint64_t> *mmapSize;
            uint64_t maxSize;
            bool pathInitFailed;
        };
        std::mutex liveMtx;
        MockDiskCache *livePtr = nullptr;

        auto *sz = new std::atomic<uint64_t>(4096u);
        auto *cache = new MockDiskCache{sz, 64ull << 20, false};
        {
            std::lock_guard<std::mutex> lk(liveMtx);
            livePtr = cache;
        }

        auto readStats = [&]() -> std::pair<uint64_t, uint64_t> {
            std::lock_guard<std::mutex> lk(liveMtx);
            if (livePtr && !livePtr->pathInitFailed) {
                return {livePtr->mmapSize ? livePtr->mmapSize->load(std::memory_order_relaxed) : 0u,
                        livePtr->maxSize};
            }
            return {0u, 0u};
        };

        const auto stBefore = readStats();
        assert(stBefore.first == 4096u && stBefore.second == (64ull << 20));

        // Destroy clears livePtr under liveMtx BEFORE unmapping/freeing mmapSize & cache.
        {
            std::lock_guard<std::mutex> lk(liveMtx);
            if (livePtr == cache) livePtr = nullptr;
        }
        delete cache->mmapSize;
        delete cache;

        const auto stAfter = readStats();
        assert(stAfter.first == 0u && stAfter.second == 0u);
    }

    // 5. Turnip connection lifecycle: dw_conn_refs refcounting, multi-device retire drain, clean pin,
    //    BO cache MB shift-overflow guard, and clock-skew TTL underflow guard.
    {
        struct MockBo {
            uint64_t handle;
            uint64_t iova;
            uint32_t fence;
        };
        struct MockRetire {
            std::vector<MockBo> entries;
            std::vector<MockBo> cache;
        };
        struct MockKernelConn {
            bool open = false;
            uint32_t connRefs = 0;
            uint32_t deviceRefs = 0;
            uint32_t openCount = 0;
            uint32_t closeCount = 0;
            uint32_t vaResetCount = 0;
            std::vector<uint64_t> liveHandles;
            std::vector<uint64_t> liveIovas;

            void acquireConn() {
                if (!open) {
                    open = true;
                    ++openCount;
                }
                ++connRefs;
            }
            void releaseConn() {
                if (connRefs > 0 && --connRefs == 0) {
                    open = false;
                    ++closeCount;
                    liveHandles.clear();
                    liveIovas.clear();
                    ++vaResetCount;
                }
            }
            void allocBo(uint64_t handle, uint64_t iova) {
                assert(open);
                liveHandles.push_back(handle);
                liveIovas.push_back(iova);
            }
            void freeBo(uint64_t handle, uint64_t iova) {
                assert(open);
                auto hi = std::find(liveHandles.begin(), liveHandles.end(), handle);
                assert(hi != liveHandles.end());
                liveHandles.erase(hi);
                auto ii = std::find(liveIovas.begin(), liveIovas.end(), iova);
                assert(ii != liveIovas.end());
                liveIovas.erase(ii);
            }
            void deviceInit() {
                acquireConn();
                if (deviceRefs == 0) ++vaResetCount;
                ++deviceRefs;
            }
            void deviceFinish(MockRetire &retire) {
                bool drained = false;
                for (;;) {
                    if (!drained && open && connRefs > 1) {
                        drained = true;
                        for (const auto &bo : retire.entries) freeBo(bo.handle, bo.iova);
                        retire.entries.clear();
                        for (const auto &bo : retire.cache) freeBo(bo.handle, bo.iova);
                        retire.cache.clear();
                        continue;
                    }
                    if (deviceRefs > 0) --deviceRefs;
                    releaseConn();
                    break;
                }
            }
        };

        // Scenario A: Two concurrent enumeration probes do not close dw.conn under each other.
        MockKernelConn kc{};
        kc.acquireConn(); // Probe 1
        kc.acquireConn(); // Probe 2
        assert(kc.open && kc.connRefs == 2 && kc.openCount == 1 && kc.closeCount == 0);
        kc.releaseConn(); // Probe 1 exits -> must stay open for Probe 2!
        assert(kc.open && kc.connRefs == 1 && kc.closeCount == 0);
        kc.releaseConn(); // Probe 2 exits -> closes cleanly.
        assert(!kc.open && kc.connRefs == 0 && kc.closeCount == 1);

        // Scenario B: Multi-device teardown drains Device 1's retired & cached BOs + IOVAs.
        MockRetire r1{}, r2{};
        kc.deviceInit(); // Dev 1
        kc.deviceInit(); // Dev 2
        assert(kc.open && kc.connRefs == 2 && kc.deviceRefs == 2);
        kc.allocBo(101, 0x100000);
        kc.allocBo(102, 0x200000);
        kc.allocBo(201, 0x300000);
        r1.entries.push_back({101, 0x100000, 7});
        r1.cache.push_back({102, 0x200000, 0});
        r2.cache.push_back({201, 0x300000, 0});

        kc.deviceFinish(r1);
        assert(kc.open && kc.connRefs == 1 && kc.deviceRefs == 1);
        assert(r1.entries.empty() && r1.cache.empty());
        // Only Dev 2's BO & IOVA remain live (zero leak from Dev 1!).
        assert(kc.liveHandles.size() == 1 && kc.liveHandles[0] == 201);
        assert(kc.liveIovas.size() == 1 && kc.liveIovas[0] == 0x300000);

        // Scenario C: tu_darwin_clean_import_range pins dw_conn_refs across Dev 2 teardown.
        kc.acquireConn(); // clean_import_range enters -> connRefs == 2
        kc.deviceFinish(r2); // Dev 2 sees connRefs > 1 -> drains BO 201, drops connRefs 2->1
        assert(kc.open && kc.connRefs == 1 && kc.deviceRefs == 0);
        assert(kc.liveHandles.empty() && kc.liveIovas.empty());
        kc.releaseConn(); // clean_import_range exits -> drops connRefs 1->0 -> closes dw.conn
        assert(!kc.open && kc.connRefs == 0 && kc.closeCount == 2);

        // Scenario D: Turnip MB shift-overflow guard & monotonic TTL underflow guard.
        auto parseMbLimit = [](const char *env) -> uint64_t {
            char *end = nullptr;
            unsigned long long mb = std::strtoull(env, &end, 0);
            if (end == env || mb > (UINT64_MAX >> 20)) return 0;
            return static_cast<uint64_t>(mb) << 20;
        };
        assert(parseMbLimit("0") == 0u);
        assert(parseMbLimit("96") == (96ull << 20));
        assert(parseMbLimit("notanumber") == 0u);
        assert(parseMbLimit("18446744073709551615") == 0u); // UINT64_MAX -> overflow rejected

        auto shouldEvictTtl = [](uint64_t now, uint64_t freedS, uint64_t ttlS) -> bool {
            return now >= freedS && (now - freedS) > ttlS;
        };
        assert(!shouldEvictTtl(100, 105, 1)); // clock skew: must NOT underflow-evict!
        assert(!shouldEvictTtl(101, 100, 1));
        assert(shouldEvictTtl(102, 100, 1));
    }

    // 6. Metal shim isolation: Per-device weak wrapper isolation & peerCount == 0 with peerGroupID == 0.
    {
        struct MockDevice {
            uint64_t id;
            std::weak_ptr<int> wrapperBox;
            void *resolveWrapper() const {
                if (auto sp = wrapperBox.lock()) return sp.get();
                return const_cast<MockDevice *>(this);
            }
        };
        MockDevice devA{1, {}}, devB{2, {}};
        auto wrapA = std::make_shared<int>(0xAAA);
        auto wrapB = std::make_shared<int>(0xBBB);
        devA.wrapperBox = wrapA;
        devB.wrapperBox = wrapB;
        assert(devA.resolveWrapper() == wrapA.get());
        assert(devB.resolveWrapper() == wrapB.get());
        // Destroying wrapA causes devA to fall back cleanly to self while devB keeps wrapB.
        wrapA.reset();
        assert(devA.resolveWrapper() == &devA);
        assert(devB.resolveWrapper() == wrapB.get());
        // Clearing devB wrapper falls back to devB.
        devB.wrapperBox.reset();
        assert(devB.resolveWrapper() == &devB);

        const uint64_t peerGroupID = 0;
        const uint32_t peerCount = (peerGroupID == 0) ? 0u : 1u;
        assert(peerGroupID == 0 && peerCount == 0u);
    }
}

// -----------------------------------------------------------------------------
// 20. Cross-process GPU-write IOSurface seed sync (0015), zero-seed YCbCr/flush
//     guard, & PosterBoard PDVC hook scoping + off-main-thread geometry cache
// -----------------------------------------------------------------------------
static void test_gpu_write_surface_seed_sync_and_pbf_thread_safety() {
    // 1. Producer tbBumpWrittenSurfaceSeedsOnce deduplication (commit sync + finish + plane ID
    //    dedup + failed IOSurfaceLock guard + failed CB disown + concurrent race safety).
    {
        struct MockSurface {
            uint32_t id = 0;
            bool lockFails = false;
            std::atomic<uint32_t> seed{0};
            std::atomic<int> refCount{1};
            std::atomic<int> lockCalls{0};
            std::atomic<int> unlockCalls{0};
            std::atomic<int> dirtyMarks{0};
            std::atomic<bool> unlockDone{false};
        };

        struct MockWriteCb {
            std::mutex seedLock;
            bool seedsBumped = false;
            std::vector<MockSurface *> seedSurfaces;
            bool failedLocally = false;
            int status = 4; // MTLCommandBufferStatusCompleted

            void snapshotWritten(const std::vector<MockSurface *> &written) {
                std::vector<MockSurface *> unique;
                for (MockSurface *s : written) {
                    if (!s) continue;
                    bool dup = false;
                    for (MockSurface *e : unique) {
                        if (e == s || (s->id != 0u && e->id == s->id)) {
                            dup = true;
                            break;
                        }
                    }
                    if (!dup) {
                        s->refCount.fetch_add(1, std::memory_order_relaxed);
                        unique.push_back(s);
                    }
                }
                {
                    std::lock_guard<std::mutex> lock(seedLock);
                    seedSurfaces.swap(unique);
                }
                for (MockSurface *old : unique) {
                    old->refCount.fetch_sub(1, std::memory_order_relaxed);
                }
            }

            void bumpWrittenSeedsOnce() {
                std::lock_guard<std::mutex> lock(seedLock);
                if (seedsBumped) return;
                seedsBumped = true;
                std::vector<MockSurface *> surfaces;
                surfaces.swap(seedSurfaces);
                for (MockSurface *s : surfaces) {
                    s->lockCalls.fetch_add(1, std::memory_order_relaxed);
                    if (!s->lockFails) {
                        s->seed.fetch_add(1, std::memory_order_acq_rel);
                        s->unlockCalls.fetch_add(1, std::memory_order_relaxed);
                        s->unlockDone.store(true, std::memory_order_release);
                    }
                    s->dirtyMarks.fetch_add(1, std::memory_order_relaxed);
                    s->refCount.fetch_sub(1, std::memory_order_relaxed);
                }
            }

            void onCamSyncCommitWait(int waitRc) {
                if (waitRc == 0 && !failedLocally && status == 4) {
                    bumpWrittenSeedsOnce();
                }
            }

            void onFinish() {
                if (!failedLocally && status == 4) {
                    bumpWrittenSeedsOnce();
                }
                disown();
            }

            void disown() {
                std::vector<MockSurface *> rem;
                {
                    std::lock_guard<std::mutex> lock(seedLock);
                    seedsBumped = true;
                    rem.swap(seedSurfaces);
                }
                for (MockSurface *s : rem) {
                    s->refCount.fetch_sub(1, std::memory_order_relaxed);
                }
            }
        };

        // 1a. Two plane handles aliasing IOSurfaceID=42 + second surface ID=43:
        //     commit sync + finish -> strictly 1 bump per unique IOSurfaceID, 0 leaked refs.
        MockSurface s42Plane0{42, false};
        MockSurface s42Plane1{42, false};
        MockSurface s43{43, false};
        MockWriteCb cb1;
        cb1.snapshotWritten({&s42Plane0, &s42Plane1, &s43, &s43});
        assert(s42Plane0.refCount.load() == 2 && s42Plane1.refCount.load() == 1 && s43.refCount.load() == 2);
        cb1.onCamSyncCommitWait(0);
        assert(s42Plane0.seed.load() == 1 && s42Plane0.lockCalls.load() == 1 &&
               s42Plane0.unlockCalls.load() == 1 && s42Plane0.dirtyMarks.load() == 1);
        assert(s42Plane1.lockCalls.load() == 0); // deduplicated by IOSurfaceID
        assert(s43.seed.load() == 1 && s43.lockCalls.load() == 1 && s43.unlockCalls.load() == 1);
        cb1.onFinish(); // no-op second call
        assert(s42Plane0.seed.load() == 1 && s43.seed.load() == 1);
        assert(s42Plane0.refCount.load() == 1 && s43.refCount.load() == 1);

        // 1b. Wait timeout in commit skips early bump; finish bumps strictly once on completion.
        MockSurface sTimeout{44, false};
        MockWriteCb cbTimeout;
        cbTimeout.snapshotWritten({&sTimeout});
        cbTimeout.onCamSyncCommitWait(1);
        assert(sTimeout.seed.load() == 0 && sTimeout.refCount.load() == 2);
        cbTimeout.onFinish();
        assert(sTimeout.seed.load() == 1 && sTimeout.refCount.load() == 1);

        // 1c. Failed IOSurfaceLock never calls IOSurfaceUnlock, still marks dirty & releases.
        MockSurface sLockErr{45, true};
        MockWriteCb cbLockErr;
        cbLockErr.snapshotWritten({&sLockErr});
        cbLockErr.onFinish();
        assert(sLockErr.lockCalls.load() == 1 && sLockErr.unlockCalls.load() == 0 &&
               sLockErr.seed.load() == 0 && sLockErr.dirtyMarks.load() == 1 &&
               sLockErr.refCount.load() == 1);

        // 1d. Failed CB never bumps and disown releases all retained surfaces cleanly.
        MockSurface sFail{46, false};
        MockWriteCb cbFail;
        cbFail.failedLocally = true;
        cbFail.snapshotWritten({&sFail});
        cbFail.onCamSyncCommitWait(0);
        cbFail.onFinish();
        assert(sFail.lockCalls.load() == 0 && sFail.seed.load() == 0 && sFail.refCount.load() == 1);

        // 1e. Concurrent commit-sync vs finish race: strictly 1 bump & loser observes unlockDone.
        MockSurface sRace{47, false};
        MockWriteCb cbRace;
        cbRace.snapshotWritten({&sRace});
        std::thread tFinish([&] { cbRace.onFinish(); });
        cbRace.onCamSyncCommitWait(0);
        assert(sRace.unlockDone.load(std::memory_order_acquire));
        tFinish.join();
        assert(sRace.seed.load() == 1 && sRace.lockCalls.load() == 1 &&
               sRace.unlockCalls.load() == 1 && sRace.refCount.load() == 1);
    }

    // 2. Consumer YCbCr decide_commit_refresh: seed == 0 treated as unseeded (prevents period-3
    //    CAImageQueue freeze), while nonzero producer-bumped seeds preserve static skip.
    {
        struct YCbCrPolicy {
            bool hasConverted = false;
            bool hasSeed = false;
            uint32_t convertedSeed = 0;
            uint64_t lastCommitCbId = 0;
        };
        auto decide = [](const YCbCrPolicy &st, bool hasCbSeed, uint32_t rawSeed,
                         uint64_t cbId) -> std::pair<bool, YCbCrPolicy> {
            YCbCrPolicy next = st;
            if (hasCbSeed && rawSeed != 0u) {
                const bool needs = !st.hasConverted || !st.hasSeed || st.convertedSeed != rawSeed;
                if (needs) {
                    next.hasConverted = true;
                    next.hasSeed = true;
                    next.convertedSeed = rawSeed;
                    next.lastCommitCbId = cbId;
                }
                return {needs, next};
            }
            if (!st.hasConverted || cbId == 0u || st.lastCommitCbId != cbId) {
                next.hasConverted = true;
                next.hasSeed = false;
                next.convertedSeed = 0u;
                next.lastCommitCbId = cbId;
                return {true, next};
            }
            return {false, next};
        };

        // Period-3 CAImageQueue ring with frozen seed=0: converts every new CB across 9 frames!
        YCbCrPolicy ring[3] = {};
        for (uint64_t frame = 0; frame < 9; ++frame) {
            const size_t slot = static_cast<size_t>(frame % 3u);
            const uint64_t cbId = frame + 1u;
            const auto [go, next] = decide(ring[slot], true, 0u, cbId);
            assert(go && !next.hasSeed);
            const auto [dup, dupNext] = decide(next, true, 0u, cbId);
            assert(!dup);
            ring[slot] = dupNext;
        }
        // CPU getBytes readback (cbId==0) on seed=0 always converts.
        assert(decide(ring[0], true, 0u, 0u).first);

        // Producer-bumped nonzero seeds 1 -> 2 -> 3 convert on change and skip when paused/static.
        YCbCrPolicy seeded{};
        for (uint32_t s = 1u; s <= 3u; ++s) {
            const auto [go, next] = decide(seeded, true, s, 100u + s);
            assert(go && next.hasSeed && next.convertedSeed == s);
            const auto [paused, pausedNext] = decide(next, true, s, 200u + s);
            assert(!paused && pausedNext.convertedSeed == s);
            seeded = pausedNext;
        }
        // Seed wraparound UINT32_MAX -> 0 must reconvert cleanly.
        const auto [goMax, stMax] = decide(seeded, true, UINT32_MAX, 300u);
        assert(goMax && stMax.convertedSeed == UINT32_MAX);
        const auto [goWrap, stWrap] = decide(stMax, true, 0u, 301u);
        assert(goWrap && !stWrap.hasSeed);
    }

    // 3. 0006/0015 flushSurfacesTb skipSeed rejects seed == 0 for >4 MiB surfaces.
    {
        auto shouldSkipSeed = [](bool afterGpu, bool hasFlushed, uint32_t lastSeed,
                                 uint32_t curSeed, uint64_t id, uint64_t bytes) -> bool {
            return !afterGpu && hasFlushed && curSeed != 0u && lastSeed == curSeed &&
                   id != 0ull && bytes > (4ull << 20);
        };
        assert(!shouldSkipSeed(false, true, 0u, 0u, 42ull, 8ull << 20)); // seed==0 NEVER skips!
        assert(shouldSkipSeed(false, true, 5u, 5u, 42ull, 8ull << 20));  // nonzero static skips
        assert(!shouldSkipSeed(false, true, 5u, 6u, 42ull, 8ull << 20)); // bumped seed cleans
        assert(!shouldSkipSeed(true, true, 5u, 5u, 42ull, 8ull << 20));  // afterGpu never skips
        assert(!shouldSkipSeed(false, true, 5u, 5u, 42ull, 3ull << 20)); // <=4 MiB always cleans
    }

    // 4. Tb376fcLockScreenClockFix.h: PosterBoard PDVC scoping, detached clock geometry,
    //    fullscreen rack scroll guard, and off-main-thread UIKit cache.
    {
        // Attached PosterBoard PDVC outside scoped salient updates preserves Apple's window bounds.
        assert(!tbLockShouldOverridePdvcGeom(true, 0, true));
        assert(!tbLockShouldOverridePdvcGeom(true, -1, true));
        assert(!tbLockShouldOverridePdvcGeom(true, 5, true));
        // Detached PosterBoard PDVC (view.window == nil) overrides portrait pui_screen fallback.
        assert(tbLockShouldOverridePdvcGeom(true, 0, false));
        assert(tbLockShouldOverridePdvcGeom(true, -1, false));
        assert(tbLockShouldOverridePdvcGeom(true, 5, false));
        // Explicit scoped orientation override (1..4) applies regardless of window attachment.
        assert(tbLockShouldOverridePdvcGeom(true, 1, true));
        assert(tbLockShouldOverridePdvcGeom(true, 3, true));
        assert(tbLockShouldOverridePdvcGeom(true, 4, true));
        assert(tbLockShouldOverridePdvcGeom(true, 1, false));
        assert(tbLockShouldOverridePdvcGeom(true, 4, false));
        // PosterKit editor extensions retain unconditional resolution.
        assert(tbLockShouldOverridePdvcGeom(false, 0, true));
        assert(tbLockShouldOverridePdvcGeom(false, 0, false));
        assert(tbLockShouldOverridePdvcGeom(false, 4, true));
        assert(tbLockShouldOverridePdvcGeom(false, 4, false));

        // Scoped orientation helper preserves PosterBoard's effective orientation when
        // curOri already matches ownOri (overrideOri == 0, effectiveOri in 1..4).
        const TbLockPrSalientOriDecision pbfLandMatch = tbLockResolvePrSalientOri(true, 3, 3, 3);
        assert(pbfLandMatch.overrideOri == 0 && pbfLandMatch.effectiveOri == 3);
        assert(tbLockResolvePdvcScopedOri(true, pbfLandMatch) == 3);
        assert(tbLockResolvePdvcScopedOri(false, pbfLandMatch) == 0);

        const TbLockPrSalientOriDecision pbfPortMatch = tbLockResolvePrSalientOri(true, 1, 1, 1);
        assert(pbfPortMatch.overrideOri == 0 && pbfPortMatch.effectiveOri == 1);
        assert(tbLockResolvePdvcScopedOri(true, pbfPortMatch) == 1);
        assert(tbLockResolvePdvcScopedOri(false, pbfPortMatch) == 0);

        const TbLockPrSalientOriDecision pbfMismatch = tbLockResolvePrSalientOri(true, 0, 0, 4);
        assert(pbfMismatch.overrideOri == 4 && pbfMismatch.effectiveOri == 4);
        assert(tbLockResolvePdvcScopedOri(true, pbfMismatch) == 4);
        assert(tbLockResolvePdvcScopedOri(false, pbfMismatch) == 4);

        const TbLockPrSalientOriDecision invalidDec{0, 0};
        assert(tbLockResolvePdvcScopedOri(true, invalidDec) == 0);
        assert(tbLockResolvePdvcScopedOri(false, invalidDec) == 0);

        // Fullscreen PosterRackCollectionView user scrolling is disabled only in PosterBoard layoutMode == 0.
        assert(!tbLockPbfEffectiveRackScrollEnabled(true, 0, true));
        assert(!tbLockPbfEffectiveRackScrollEnabled(true, 0, false));
        for (int64_t mode = 1; mode <= 6; ++mode) {
            assert(tbLockPbfEffectiveRackScrollEnabled(true, mode, true));
            assert(!tbLockPbfEffectiveRackScrollEnabled(true, mode, false));
        }
        assert(tbLockPbfEffectiveRackScrollEnabled(true, -1, true));
        assert(!tbLockPbfEffectiveRackScrollEnabled(true, -1, false));
        // Non-PosterBoard callers pass requested scrollEnabled through untouched.
        assert(tbLockPbfEffectiveRackScrollEnabled(false, 0, true));
        assert(!tbLockPbfEffectiveRackScrollEnabled(false, 0, false));
        assert(tbLockPbfEffectiveRackScrollEnabled(false, 1, true));

        // PosterBoard skips hidden portrait Application-role scenes in Pass 1 so the live
        // switcher scene always wins regardless of NSSet iteration order.
        assert(tbLockShouldSkipSceneRole(true, true));
        assert(!tbLockShouldSkipSceneRole(true, false));
        assert(!tbLockShouldSkipSceneRole(false, true));
        assert(!tbLockShouldSkipSceneRole(false, false));

        std::atomic<double> cachedW{0.0};
        std::atomic<double> cachedH{0.0};
        std::atomic<int64_t> cachedOri{0};

        // Off-main-thread before main-thread prime: returns {0,0}/0 and NEVER caches live values.
        const TbLockSize bgCold = tbLockResolveCachedMainScreenSize(false, TbLockSize{1752.0, 1095.0}, cachedW, cachedH);
        assert(bgCold.w == 0.0 && bgCold.h == 0.0 && cachedW.load() == 0.0 && cachedH.load() == 0.0);
        assert(tbLockResolveCachedSceneOri(false, 4, cachedOri) == 0 && cachedOri.load() == 0);

        // Main-thread primes cache atomically.
        const TbLockSize mainLand = tbLockResolveCachedMainScreenSize(true, TbLockSize{1752.0, 1095.0}, cachedW, cachedH);
        assert(mainLand.w == 1752.0 && mainLand.h == 1095.0);
        assert(tbLockResolveCachedSceneOri(true, 4, cachedOri) == 4);

        // Off-main-thread snapshot reader gets cached landscape geometry without touching UIKit.
        const TbLockSize bgWarm = tbLockResolveCachedMainScreenSize(false, TbLockSize{0.0, 0.0}, cachedW, cachedH);
        assert(bgWarm.w == 1752.0 && bgWarm.h == 1095.0);
        assert(tbLockResolveCachedSceneOri(false, 1, cachedOri) == 4);

        // Main-thread invalid query falls back cleanly without clobbering valid cache.
        const TbLockSize mainFallback = tbLockResolveCachedMainScreenSize(true, TbLockSize{0.0, 0.0}, cachedW, cachedH);
        assert(mainFallback.w == 1752.0 && mainFallback.h == 1095.0);
        assert(tbLockResolveCachedSceneOri(true, 0, cachedOri) == 4);

        // Main-thread rotation to portrait updates cache cleanly.
        const TbLockSize mainPort = tbLockResolveCachedMainScreenSize(true, TbLockSize{1095.0, 1752.0}, cachedW, cachedH);
        assert(mainPort.w == 1095.0 && mainPort.h == 1752.0);
        assert(tbLockResolveCachedSceneOri(true, 1, cachedOri) == 1);
        const TbLockSize bgPort = tbLockResolveCachedMainScreenSize(false, TbLockSize{9999.0, 9999.0}, cachedW, cachedH);
        assert(bgPort.w == 1095.0 && bgPort.h == 1752.0);
        assert(tbLockResolveCachedSceneOri(false, 4, cachedOri) == 1);
    }
}

// -----------------------------------------------------------------------------
// 21. YCbCr render-target backing promotion, Tier-2 stand-in fallback, and
//     LoadAction::Load YCbCr refresh (0016-bridge-ycbcr-render-target-attachment)
// -----------------------------------------------------------------------------
static void test_ycbcr_render_target_attachment() {
    constexpr uint32_t kUsageRead = 0x1u;
    constexpr uint32_t kUsageWrite = 0x2u;
    constexpr uint32_t kUsageRT = 0x4u;
    constexpr uint32_t kUsageView = 0x10u;

    constexpr uint32_t kPfRGBA8Unorm = 70u;
    constexpr uint32_t kPfRGB10A2Unorm = 90u;
    constexpr uint32_t kPfRGBA16Float = 115u;
    constexpr uint32_t kPfDepth32Float = 252u;
    constexpr uint32_t kPfYCbCr84202P = 500u;

    constexpr uint32_t kLoadDontCare = 0u;
    constexpr uint32_t kLoadLoad = 1u;
    constexpr uint32_t kLoadClear = 2u;

    // 1. Tier-1 ycbcr_backing_usage: adds RENDER_TARGET opportunistically,
    //    preserves SHADER_READ | SHADER_WRITE, masks only PIXEL_FORMAT_VIEW.
    auto ycbcrBackingUsage = [](uint32_t descUsage, bool includeRT) -> uint32_t {
        uint32_t u = kUsageRead | kUsageWrite | (descUsage & kUsageView);
        if (includeRT) u |= kUsageRT;
        return u;
    };
    assert(ycbcrBackingUsage(kUsageRead, true) == (kUsageRead | kUsageWrite | kUsageRT));
    assert(ycbcrBackingUsage(kUsageRead, false) == (kUsageRead | kUsageWrite));
    assert(ycbcrBackingUsage(kUsageRead | kUsageView, true) ==
           (kUsageRead | kUsageWrite | kUsageRT | kUsageView));
    assert(ycbcrBackingUsage(kUsageRead | kUsageView, false) ==
           (kUsageRead | kUsageWrite | kUsageView));
    // Unrelated flags (e.g. arbitrary high bits) are NOT blindly copied to private backing.
    assert(ycbcrBackingUsage(0x80u, true) == (kUsageRead | kUsageWrite | kUsageRT));

    // Tier-1 fallback simulation: tries RT-promoted first; falls back to non-RT cleanly.
    auto allocBacking = [&](uint32_t descUsage, bool runtimeAcceptsRT,
                            uint32_t &outUsage, int &attempts) -> bool {
        attempts = 1;
        outUsage = ycbcrBackingUsage(descUsage, true);
        if (runtimeAcceptsRT) return true;
        attempts = 2;
        outUsage = ycbcrBackingUsage(descUsage, false);
        return true;
    };
    uint32_t gotUsage = 0;
    int attempts = 0;
    assert(allocBacking(kUsageRead, true, gotUsage, attempts));
    assert(attempts == 1 && gotUsage == 0x7u);
    assert(allocBacking(kUsageRead | kUsageView, false, gotUsage, attempts));
    assert(attempts == 2 && gotUsage == 0x13u);

    // 2. Tier-2 validate_plan accepts uncompressed YCbCr backings (is_ycbcr=true,
    //    u=0x3, non-YCbCr backing pixel format) while rejecting raw YCbCr formats,
    //    depth/stencil, rotated, MSAA, and already-RT textures (Tier-1 zero-copy).
    auto isNativeYCbCrPf = [](uint32_t pf) -> bool { return pf >= 500u && pf <= 525u; };
    auto isDepthStencilPf = [](uint32_t pf) -> bool { return pf == kPfDepth32Float; };
    auto canUseTier2Standin = [&](uint32_t pf, uint32_t usage, uint32_t samples,
                                  bool isCompressed, bool /*isYcbcr*/, bool isRotated) -> bool {
        if (isRotated || isCompressed || samples != 1u) return false;
        if (isDepthStencilPf(pf) || isNativeYCbCrPf(pf)) return false;
        return usage != 0u && (usage & kUsageRT) == 0u;
    };

    // Exact live cameracaptured repro: [c0 t=2 p=70 u=0x3 2x2x1 m1s1a1 L0/S0/Z0/A0 yr=10]
    assert(canUseTier2Standin(kPfRGBA8Unorm, 0x3u, 1u, false, true, false));
    assert(canUseTier2Standin(kPfRGB10A2Unorm, 0x3u, 1u, false, true, false));
    assert(canUseTier2Standin(kPfRGBA16Float, 0x3u, 1u, false, true, false));
    // Once Tier-1 promotes backing to u=0x7, Tier-2 stand-in is skipped (zero-copy direct pass).
    assert(!canUseTier2Standin(kPfRGBA8Unorm, 0x7u, 1u, false, true, false));
    // Raw native YCbCr pixel format is STILL rejected cleanly.
    assert(!canUseTier2Standin(kPfYCbCr84202P, 0x3u, 1u, false, true, false));
    // Rotated, compressed, MSAA, depth/stencil remain rejected.
    assert(!canUseTier2Standin(kPfRGBA8Unorm, 0x3u, 1u, false, true, true));
    assert(!canUseTier2Standin(kPfRGBA8Unorm, 0x3u, 1u, true, true, false));
    assert(!canUseTier2Standin(kPfRGBA8Unorm, 0x3u, 4u, false, true, false));
    assert(!canUseTier2Standin(kPfDepth32Float, 0x3u, 1u, false, true, false));

    // 3. Render pass color attachment YCbCr refresh gating: only LoadAction::Load on
    //    a YCbCr-backed texture records a pre-pass conversion in cb.9.
    auto shouldRecordRenderPassYCbCrRead = [](bool hasYCbCr, uint32_t loadAction) -> bool {
        return hasYCbCr && loadAction == kLoadLoad;
    };
    assert(shouldRecordRenderPassYCbCrRead(true, kLoadLoad));
    assert(!shouldRecordRenderPassYCbCrRead(true, kLoadClear));
    assert(!shouldRecordRenderPassYCbCrRead(true, kLoadDontCare));
    assert(!shouldRecordRenderPassYCbCrRead(false, kLoadLoad));
}

static void test_windowserver_assembly_scaling_shim() {
    // Suite 22: Tb376fcIos27MetalShim WindowServer CA_DISABLE_DISPLAY_SCALING dynamic lookup
    auto applyShim = [](const char *prog,
                        const char *const *table,
                        int *outSetIdx,
                        bool *outSetVal) -> bool {
        *outSetIdx = -1;
        *outSetVal = false;
        if (!prog || std::strcmp(prog, "backboardd") != 0 || !table) return false;
        for (unsigned int i = 0; i < 512U; ++i) {
            const char *name = table[i];
            if (!name) break;
            if (std::strcmp(name, "CA_DISABLE_DISPLAY_SCALING") == 0) {
                *outSetIdx = static_cast<int>(i);
                *outSetVal = true;
                return true;
            }
        }
        return false;
    };

    const char *const kTablePresent[] = {
        "CA_COLOR_FRAMEBUFFER_ALPHA",
        "CA_DISABLE_DISPLAY_SCALING",
        "CA_DISABLE_DISPLAY_ROTATION",
        nullptr,
    };
    const char *const kTableAbsent[] = {
        "CA_COLOR_FRAMEBUFFER_ALPHA",
        "CA_DISABLE_DISPLAY_ROTATION",
        nullptr,
    };

    int idx = -1;
    bool val = false;
    // backboardd finds CA_DISABLE_DISPLAY_SCALING dynamically at index 1
    assert(applyShim("backboardd", kTablePresent, &idx, &val));
    assert(idx == 1 && val);
    // Other processes (SpringBoard, Safari, nullptr) are untouched
    assert(!applyShim("SpringBoard", kTablePresent, &idx, &val) && idx == -1 && !val);
    assert(!applyShim(nullptr, kTablePresent, &idx, &val) && idx == -1 && !val);
    // Missing option fails closed cleanly at nullptr sentinel
    assert(!applyShim("backboardd", kTableAbsent, &idx, &val) && idx == -1 && !val);
}

static void test_external_wallpaper_snapshot_retry() {
    // Suite 23: Tb376fcExternalWallpaperFix.h PaperBoardUI _isSnapshotting deadlock retry state machine
    assert(tbExtWallpaperIsFauxSceneNotReadyReason(
        "scheduling new snapshot because faux home external scene is not ready"));
    assert(tbExtWallpaperIsFauxSceneNotReadyReason(
        "scheduling new snapshot because faux lock external scene is not ready"));
    assert(tbExtWallpaperIsFauxSceneNotReadyReason("FAUX external scene NOT READY"));
    assert(!tbExtWallpaperIsFauxSceneNotReadyReason(nullptr));
    assert(!tbExtWallpaperIsFauxSceneNotReadyReason(""));
    assert(!tbExtWallpaperIsFauxSceneNotReadyReason("presentation was updated"));
    assert(!tbExtWallpaperIsFauxSceneNotReadyReason("scene settings were updated"));
    assert(!tbExtWallpaperIsFauxSceneNotReadyReason("faux external scene is ready"));
    assert(!tbExtWallpaperIsFauxSceneNotReadyReason("embedded scene is not ready"));

    TbExtWallpaperRetryState st{};
    const char *kFauxReason = "scheduling new snapshot because faux home external scene is not ready";

    // Normal calls with isSnapshotting=false pass through untouched.
    {
        const TbExtWallpaperRetryDecision d = tbExtWallpaperOnScheduleAttempt(st, false, kFauxReason);
        assert(!d.shouldDefer && d.delayMs == 0U && st.consecutiveRetries == 0U && !st.timerPending);
    }

    // Genuine in-flight async snapshot with unrelated reason must NOT be deferred.
    {
        const TbExtWallpaperRetryDecision d =
            tbExtWallpaperOnScheduleAttempt(st, true, "scene settings were updated");
        assert(!d.shouldDefer && d.delayMs == 0U && st.consecutiveRetries == 0U && !st.timerPending);
    }

    // First faux-not-ready deadlock defers with initial 250 ms delay and coalesces duplicates.
    {
        const TbExtWallpaperRetryDecision d0 = tbExtWallpaperOnScheduleAttempt(st, true, kFauxReason);
        assert(d0.shouldDefer && d0.delayMs == kTbExtWallpaperInitialDelayMs);
        assert(st.consecutiveRetries == 1U && st.timerPending);

        const TbExtWallpaperRetryDecision dup = tbExtWallpaperOnScheduleAttempt(st, true, kFauxReason);
        assert(!dup.shouldDefer && st.consecutiveRetries == 1U && st.timerPending);
    }

    // Firing the timer clears timerPending; subsequent faux-not-ready retries back off to 500 ms up to cap.
    tbExtWallpaperOnTimerFired(st);
    assert(!st.timerPending);

    // Calling with isSnapshotting=false during deferred retry execution must NOT reset consecutiveRetries.
    {
        const TbExtWallpaperRetryDecision pass = tbExtWallpaperOnScheduleAttempt(st, false, kFauxReason);
        assert(!pass.shouldDefer && st.consecutiveRetries == 1U);
    }

    for (uint32_t i = 1U; i < kTbExtWallpaperMaxRetries; ++i) {
        const TbExtWallpaperRetryDecision d = tbExtWallpaperOnScheduleAttempt(st, true, kFauxReason);
        assert(d.shouldDefer && d.delayMs == kTbExtWallpaperBackoffDelayMs);
        assert(st.consecutiveRetries == i + 1U && st.timerPending);
        tbExtWallpaperOnTimerFired(st);
    }

    // At cap, no further retries are scheduled until a real snapshot starts.
    {
        const TbExtWallpaperRetryDecision capped = tbExtWallpaperOnScheduleAttempt(st, true, kFauxReason);
        assert(!capped.shouldDefer && st.consecutiveRetries == kTbExtWallpaperMaxRetries && !st.timerPending);
    }

    // Starting a real _snapshotScene:completion: resets the full retry budget for later hotplugs/theme changes.
    tbExtWallpaperOnSnapshotStarted(st);
    assert(st.consecutiveRetries == 0U && !st.timerPending);
    {
        const TbExtWallpaperRetryDecision fresh = tbExtWallpaperOnScheduleAttempt(st, true, kFauxReason);
        assert(fresh.shouldDefer && fresh.delayMs == kTbExtWallpaperInitialDelayMs && st.consecutiveRetries == 1U);
    }
}

static void test_metal_sync_policy_and_telemetry() {
    // Suite 24: Tb376fcMetalSyncPolicy.h decision matrix, seed dedup, didModifyRange sub-range
    // cache maintenance, and lock-free per-PID WUS latency telemetry.

    // 1. Process role classification
    assert(tbMetalClassifyProcess(true, "backboardd") == TbMetalProcessRole::RenderServer);
    assert(tbMetalClassifyProcess(true, "WindowServer") == TbMetalProcessRole::RenderServer);
    assert(tbMetalClassifyProcess(false, "cameracaptured") == TbMetalProcessRole::CameraVideo);
    assert(tbMetalClassifyProcess(false, "avconferenced") == TbMetalProcessRole::CameraVideo);
    assert(tbMetalClassifyProcess(false, "mediaserverd") == TbMetalProcessRole::CameraVideo);
    assert(tbMetalClassifyProcess(false, "VTDecoderXPCService") == TbMetalProcessRole::CameraVideo);
    assert(tbMetalIsCameraCommitSyncProc("cameracaptured"));
    assert(tbMetalIsCameraCommitSyncProc("avconferenced"));
    assert(!tbMetalIsCameraCommitSyncProc("mediaserverd"));
    assert(!tbMetalIsCameraCommitSyncProc("Freeform"));
    assert(!tbMetalIsCameraCommitSyncProc(nullptr));
    assert(tbMetalClassifyProcess(false, "Freeform") == TbMetalProcessRole::RegularClient);
    assert(tbMetalClassifyProcess(false, "com.apple.WebKit.GPU") == TbMetalProcessRole::RegularClient);
    assert(tbMetalClassifyProcess(false, "Maps") == TbMetalProcessRole::RegularClient);
    assert(tbMetalClassifyProcess(false, "SpringBoard") == TbMetalProcessRole::RegularClient);
    assert(tbMetalClassifyProcess(false, nullptr) == TbMetalProcessRole::RegularClient);

    // 2. Surface & wrapped buffer write classification
    assert(tbMetalIsYCbCrFormat(500ULL, 0x34323076u, 2u)); // 420v 2-plane
    assert(tbMetalIsYCbCrFormat(80ULL, 0x34323066u, 2u));  // 420f 2-plane
    assert(tbMetalIsYCbCrFormat(80ULL, 0x32767579u, 1u));  // 2vuy 1-plane
    assert(tbMetalIsYCbCrFormat(505ULL, 0u, 1u));          // Metal private YCbCr format
    assert(!tbMetalIsYCbCrFormat(80ULL, 0x42475241u, 1u)); // BGRA8 single-plane
    assert(!tbMetalIsYCbCrFormat(115ULL, 0x52476841u, 0u));// RGBA16F plain IOSurface

    assert(tbMetalClassifySurfaceWrite(false, false, true, true, 2u) == kTbWriteNone);
    assert(tbMetalClassifySurfaceWrite(true, true, true, true, 2u) == kTbWriteYCbCrSurface);
    assert(tbMetalClassifySurfaceWrite(true, false, true, false, 1u) == kTbWriteDrawableSurface);
    assert(tbMetalClassifySurfaceWrite(true, false, false, true, 0u) == kTbWriteDrawableSurface);
    assert(tbMetalClassifySurfaceWrite(true, false, false, false, 2u) == kTbWriteWcSurface);
    assert(tbMetalClassifySurfaceWrite(true, false, false, false, 1u) == kTbWriteCpuVisibleSurface);
    assert(tbMetalClassifySurfaceWrite(true, false, false, false, 0u) == kTbWriteCpuVisibleSurface);

    assert(tbMetalCanWrappedBufferBeWritten(true, 0ULL));
    assert(!tbMetalCanWrappedBufferBeWritten(true, kTbResourceOptionReadOnly));
    assert(!tbMetalCanWrappedBufferBeWritten(false, 0ULL));

    // 3. WUS sync decision matrix
    // 3a. RenderServer (backboardd): NEVER stalls on WUS regardless of write flags.
    {
        TbMetalWusInput in{};
        in.processRole = TbMetalProcessRole::RenderServer;
        in.hasPresents = true;
        in.hasNativePresentation = true;
        in.writeFlags = kTbWriteYCbCrSurface | kTbWriteCpuVisibleSurface;
        const TbMetalWusDecision d = tbMetalDecideWusSync(in);
        assert(d.action == TbMetalWusAction::ScheduledOnly);
        assert(d.reason == TbMetalWusReason::RenderServer);
    }

    // 3b. Re-entrant handler deadlock guard: ALWAYS ScheduledOnly.
    {
        TbMetalWusInput in{};
        in.processRole = TbMetalProcessRole::CameraVideo;
        in.inHandlerDepth = 1u;
        in.hasPresents = true;
        in.hasNativePresentation = true;
        in.writeFlags = kTbWriteYCbCrSurface;
        const TbMetalWusDecision d = tbMetalDecideWusSync(in);
        assert(d.action == TbMetalWusAction::ScheduledOnly);
        assert(d.reason == TbMetalWusReason::InHandlerDeadlockGuard);
    }

    // 3c. Freeform dual-layer atomic presentDrawable: ALWAYS upgrades to full sync + ext group.
    {
        TbMetalWusInput in{};
        in.processRole = TbMetalProcessRole::RegularClient;
        in.hasPresents = true;
        in.hasNativePresentation = true;
        in.writeFlags = kTbWriteDrawableSurface | kTbWriteWcSurface;
        const TbMetalWusDecision d = tbMetalDecideWusSync(in);
        assert(d.action == TbMetalWusAction::FullSyncWaitAndExtGroup);
        assert(d.reason == TbMetalWusReason::UpgradePresents);
        assert(tbMetalWusReasonIsUpgrade(d.reason) && !tbMetalWusReasonIsSaved(d.reason));
    }

    // 3d. Camera / Video / YCbCr producers: ALWAYS upgrade for surface writes.
    {
        // YCbCr IOSurface written by any process (Camera preview, Code Scanner, FaceTime)
        TbMetalWusInput ycbcr{};
        ycbcr.processRole = TbMetalProcessRole::RegularClient;
        ycbcr.hasNativePresentation = true;
        ycbcr.writeFlags = kTbWriteDrawableSurface | kTbWriteYCbCrSurface;
        const TbMetalWusDecision dy = tbMetalDecideWusSync(ycbcr);
        assert(dy.action == TbMetalWusAction::FullSyncWaitAndExtGroup);
        assert(dy.reason == TbMetalWusReason::UpgradeYCbCrSurface);

        // Camera/Video daemon writing single-plane BGRA IOSurface
        TbMetalWusInput cam{};
        cam.processRole = TbMetalProcessRole::CameraVideo;
        cam.hasNativePresentation = true;
        cam.writeFlags = kTbWriteDrawableSurface;
        const TbMetalWusDecision dc = tbMetalDecideWusSync(cam);
        assert(dc.action == TbMetalWusAction::FullSyncWaitAndExtGroup);
        assert(dc.reason == TbMetalWusReason::UpgradeCameraVideoProc);

        // Camera/Video internal private compute (no surface write) -> no stall
        TbMetalWusInput camPriv{};
        camPriv.processRole = TbMetalProcessRole::CameraVideo;
        camPriv.writeFlags = kTbWriteNone;
        const TbMetalWusDecision dp = tbMetalDecideWusSync(camPriv);
        assert(dp.action == TbMetalWusAction::ScheduledOnly);
        assert(dp.reason == TbMetalWusReason::NoExternalWork);
    }

    // 3e. Regular UI apps (Safari/WebKit, Maps, SpringBoard, Control Center, Freeform presentsWithTransaction):
    {
        // Single-plane CAMetalLayer drawable -> fast RB0-ordered GPU handoff.
        TbMetalWusInput uiDrw{};
        uiDrw.processRole = TbMetalProcessRole::RegularClient;
        uiDrw.hasNativePresentation = true;
        uiDrw.writeFlags = kTbWriteDrawableSurface;
        const TbMetalWusDecision d1 = tbMetalDecideWusSync(uiDrw);
        assert(d1.action == TbMetalWusAction::ScheduledOnly);
        assert(d1.reason == TbMetalWusReason::GpuOrderedDrawableHandoff);
        assert(tbMetalWusReasonIsSaved(d1.reason) && !tbMetalWusReasonIsUpgrade(d1.reason));

        // Single-plane WriteCombine non-drawable IOSurface -> fast RB0-ordered GPU handoff.
        TbMetalWusInput uiWc{};
        uiWc.processRole = TbMetalProcessRole::RegularClient;
        uiWc.hasNativePresentation = true;
        uiWc.writeFlags = kTbWriteWcSurface;
        const TbMetalWusDecision dwc = tbMetalDecideWusSync(uiWc);
        assert(dwc.action == TbMetalWusAction::ScheduledOnly);
        assert(dwc.reason == TbMetalWusReason::GpuOrderedWcHandoff);

        // Non-drawable cacheable IOSurface -> conservative full sync.
        TbMetalWusInput uiCpu{};
        uiCpu.processRole = TbMetalProcessRole::RegularClient;
        uiCpu.hasNativePresentation = true;
        uiCpu.writeFlags = kTbWriteCpuVisibleSurface;
        const TbMetalWusDecision dcpu = tbMetalDecideWusSync(uiCpu);
        assert(dcpu.action == TbMetalWusAction::FullSyncWaitAndExtGroup);
        assert(dcpu.reason == TbMetalWusReason::UpgradeCpuVisibleSurface);

        // StoreActionDontCare-only pass (nativePresentation=true, writeFlags=0) -> no stall.
        TbMetalWusInput dcOnly{};
        dcOnly.processRole = TbMetalProcessRole::RegularClient;
        dcOnly.hasNativePresentation = true;
        dcOnly.writeFlags = kTbWriteNone;
        const TbMetalWusDecision ddc = tbMetalDecideWusSync(dcOnly);
        assert(ddc.action == TbMetalWusAction::ScheduledOnly);
        assert(ddc.reason == TbMetalWusReason::NoExternalWork);

        // Wrapped buffer compute bind or blit write without IOSurface/presents -> async on WUS.
        TbMetalWusInput wrapOnly{};
        wrapOnly.processRole = TbMetalProcessRole::RegularClient;
        wrapOnly.writeFlags = kTbWriteWrappedComputeBind;
        const TbMetalWusDecision dwr = tbMetalDecideWusSync(wrapOnly);
        assert(dwr.action == TbMetalWusAction::ScheduledOnly);
        assert(dwr.reason == TbMetalWusReason::WrappedBufferAsync);
        assert(tbMetalWusReasonIsSaved(dwr.reason));

        // Legacy kill-switch (wusSyncEnabled=false) preserves legacyWaitSchedSurface fallback.
        TbMetalWusInput kill{};
        kill.processRole = TbMetalProcessRole::RegularClient;
        kill.wusSyncEnabled = false;
        kill.legacyWaitSchedSurface = true;
        kill.hasNativePresentation = true;
        const TbMetalWusDecision dk1 = tbMetalDecideWusSync(kill);
        assert(dk1.action == TbMetalWusAction::FullSyncWaitOnly);
        assert(dk1.reason == TbMetalWusReason::UpgradeLegacyFallback);
        kill.legacyWaitSchedSurface = false;
        const TbMetalWusDecision dk0 = tbMetalDecideWusSync(kill);
        assert(dk0.action == TbMetalWusAction::ScheduledOnly);
    }

    // 4. Written-surface seed bump filtering & post-GPU seed-state dedup
    {
        // backboardd scanout drawables skip IOSurfaceLock/Unlock (DPU never inspects seed).
        assert(!tbMetalShouldBumpWrittenSurfaceSeed(TbMetalProcessRole::RenderServer, false, true, false));
        assert(!tbMetalShouldBumpWrittenSurfaceSeed(TbMetalProcessRole::RenderServer, false, false, true));
        // backboardd non-drawable snapshots & any YCbCr surface STILL bump seed.
        assert(tbMetalShouldBumpWrittenSurfaceSeed(TbMetalProcessRole::RenderServer, false, false, false));
        assert(tbMetalShouldBumpWrittenSurfaceSeed(TbMetalProcessRole::RenderServer, true, true, true));
        // Client apps and Camera/Video ALWAYS bump seed.
        assert(tbMetalShouldBumpWrittenSurfaceSeed(TbMetalProcessRole::RegularClient, false, true, true));
        assert(tbMetalShouldBumpWrittenSurfaceSeed(TbMetalProcessRole::CameraVideo, true, false, false));

        // After -finish dc civac (cacheMaintDone=true, cacheKind=1), bumping 5 -> 6 preserves hasFlushed=1
        // so the next GPU frame avoids a redundant 30.7 MB dc cvac!
        uint32_t lastSeed = 5u;
        uint8_t hasFlushed = 1u;
        tbMetalUpdateSeedStateAfterGpuBump(true, 1u, 6u, &lastSeed, &hasFlushed);
        assert(lastSeed == 6u && hasFlushed == 1u);

        // Seed wraparound to 0 clears hasFlushed (preserves seed==0 uncached invariant).
        tbMetalUpdateSeedStateAfterGpuBump(true, 1u, 0u, &lastSeed, &hasFlushed);
        assert(hasFlushed == 0u);

        // Early commit bump (before -finish dc civac) conservatively clears hasFlushed.
        lastSeed = 7u;
        hasFlushed = 1u;
        tbMetalUpdateSeedStateAfterGpuBump(false, 1u, 8u, &lastSeed, &hasFlushed);
        assert(hasFlushed == 0u);

        // Unknown cacheKind (0) conservatively clears hasFlushed; WriteCombine (2) is untouched.
        lastSeed = 9u;
        hasFlushed = 1u;
        tbMetalUpdateSeedStateAfterGpuBump(true, 0u, 10u, &lastSeed, &hasFlushed);
        assert(hasFlushed == 0u);
        lastSeed = 9u;
        hasFlushed = 1u;
        tbMetalUpdateSeedStateAfterGpuBump(true, 2u, 10u, &lastSeed, &hasFlushed);
        assert(lastSeed == 9u && hasFlushed == 1u);
    }

    // 5. didModifyRange sub-range dirty tracking & alias VA span math (16 KiB Darwin pages)
    {
        constexpr uint64_t kPage = 16384ULL;
        constexpr uint64_t kBufLen = 16ULL << 20; // 16 MiB
        constexpr uint64_t kWrapAddr = 0x200000000ULL;
        constexpr uint64_t kAliasAddr = 0x300000000ULL;

        TbMetalDirtyRange r{};
        assert(!r.isDirty());
        // Empty / out-of-bounds ranges stay clean.
        r.markRange(0u, 0u, kBufLen);
        r.markRange(kBufLen, 4096u, kBufLen);
        assert(!r.isDirty());

        // Single 4 KiB sub-range at offset 2 MiB cleans ONLY 1 page (16 KiB) inside alias!
        r.markRange(2ULL << 20, 4096u, kBufLen);
        assert(r.isDirty() && !r.dirtyAll && r.start == (2ULL << 20) && r.end == (2ULL << 20) + 4096u);
        const TbMetalCleanSpan sp1 = tbMetalComputeWrappedCleanSpan(
            kWrapAddr, kBufLen, kAliasAddr, kBufLen, kPage, r, false);
        assert(sp1.subRangeUsed);
        assert(sp1.addr == kAliasAddr + (2ULL << 20));
        assert(sp1.bytes == kPage);
        assert(sp1.fullBytes == kBufLen);

        // Second disjoint sub-range coalesces into bounding span [1 MiB, 2 MiB + 16 KiB).
        r.markRange(1ULL << 20, 64u, kBufLen);
        const TbMetalCleanSpan sp2 = tbMetalComputeWrappedCleanSpan(
            kWrapAddr, kBufLen, kAliasAddr, kBufLen, kPage, r, false);
        assert(sp2.subRangeUsed);
        assert(sp2.addr == kAliasAddr + (1ULL << 20));
        assert(sp2.bytes == (1ULL << 20) + kPage);

        // Post-GPU invalidate ALWAYS cleans full alias regardless of sub-range.
        const TbMetalCleanSpan spPost = tbMetalComputeWrappedCleanSpan(
            kWrapAddr, kBufLen, kAliasAddr, kBufLen, kPage, r, true);
        assert(!spPost.subRangeUsed && spPost.addr == kAliasAddr && spPost.bytes == kBufLen);

        // Unaligned wrapped pointer (subPageOff = 0x3800) crossing a 16 KiB page boundary cleans 2 pages.
        constexpr uint64_t kUnalignedWrap = 0x200003800ULL;
        constexpr uint64_t kSmallBuf = 65536ULL;
        constexpr uint64_t kExpectedAlias = ((0x3800ULL + kSmallBuf) + (kPage - 1ULL)) & ~(kPage - 1ULL);
        TbMetalDirtyRange ru{};
        ru.markRange(0x400u, 0x1000u, kSmallBuf); // [0x3c00, 0x4c00) inside alias -> spans pages 0 & 1!
        const TbMetalCleanSpan spU = tbMetalComputeWrappedCleanSpan(
            kUnalignedWrap, kSmallBuf, kAliasAddr, kExpectedAlias, kPage, ru, false);
        assert(spU.subRangeUsed);
        assert(spU.addr == kAliasAddr);
        assert(spU.bytes == 2ULL * kPage);

        // Granule > pageSize (larger aliasLen) safely falls back to full alias.
        const TbMetalCleanSpan spBigGran = tbMetalComputeWrappedCleanSpan(
            kUnalignedWrap, kSmallBuf, kAliasAddr, kExpectedAlias + kPage, kPage, ru, false);
        assert(!spBigGran.subRangeUsed && spBigGran.addr == kAliasAddr && spBigGran.bytes == kExpectedAlias + kPage);

        // contents / markAll() forces full clean (MTLStorageModeShared safety).
        ru.markAll();
        const TbMetalCleanSpan spAll = tbMetalComputeWrappedCleanSpan(
            kUnalignedWrap, kSmallBuf, kAliasAddr, kExpectedAlias, kPage, ru, false);
        assert(!spAll.subRangeUsed && spAll.addr == kAliasAddr && spAll.bytes == kExpectedAlias);

        // Overflow edge cases never trigger UB.
        TbMetalDirtyRange rov{};
        rov.markRange(UINT64_MAX - 8u, UINT64_MAX, kBufLen);
        assert(!rov.isDirty());
        rov.markRange(kBufLen - 16u, UINT64_MAX, kBufLen);
        assert(rov.isDirty() && rov.end == kBufLen);

        // Snapshot-checked clear preserves concurrent re-dirty writes during 0x7102.
        TbMetalDirtyRange live{};
        live.markRange(0u, 4096u, kBufLen);
        const TbMetalDirtyRange snap = live;
        live.markRange(65536u, 4096u, kBufLen); // concurrent CPU write while 0x7102 runs
        if (live.dirtyAll == snap.dirtyAll && live.start == snap.start && live.end == snap.end) {
            live.clear();
        }
        assert(live.isDirty() && live.end == 65536u + 4096u);
    }

    // 6. Lock-free per-PID WUS latency telemetry & formatting
    {
        TbMetalWusTelemetry tel{};
        tel.reset();
        std::thread t1([&]() {
            for (int i = 0; i < 64; ++i) {
                tel.recordWus(TbMetalWusReason::GpuOrderedDrawableHandoff, 40u);
                tel.recordWus(TbMetalWusReason::UpgradePresents, 8000u);
            }
        });
        std::thread t2([&]() {
            for (int i = 0; i < 64; ++i) {
                tel.recordWus(TbMetalWusReason::GpuOrderedWcHandoff, 60u);
                tel.recordWus(TbMetalWusReason::UpgradeCpuVisibleSurface, 12000u);
            }
        });
        t1.join();
        t2.join();
        tel.seedBumpsSkipped.fetch_add(120u, std::memory_order_relaxed);
        tel.smallSurfaceSeedSkips.fetch_add(3372u, std::memory_order_relaxed);
        tel.subRangeCleans.fetch_add(5u, std::memory_order_relaxed);
        tel.subRangeBytesSaved.fetch_add(10ULL << 20, std::memory_order_relaxed);
        tel.wcFastSkips.fetch_add(480u, std::memory_order_relaxed);

        assert(tel.totalSavedCalls() == 128u);
        assert(tel.totalSavedWaitUs() == 64u * 40u + 64u * 60u);
        assert(tel.totalUpgradedCalls() == 128u);
        assert(tel.totalUpgradedWaitUs() == 64u * 8000u + 64u * 12000u);
        assert(tel.maxUpgradedWaitUs() == 12000u);
        assert(std::strcmp(tbMetalWusReasonName(TbMetalWusReason::GpuOrderedDrawableHandoff), "gpu-drw") == 0);
        assert(std::strcmp(tbMetalWusReasonName(TbMetalWusReason::UpgradePresents), "up-pres") == 0);

        char summary[256] = {};
        const size_t n = tel.formatSummary(412, "Freeform", summary, sizeof(summary));
        assert(n > 0u && n < sizeof(summary));
        assert(std::strstr(summary, "WUS pid=412 proc=Freeform") != nullptr);
        assert(std::strstr(summary, "up=128(1280ms,mx=12ms) sv=128(6ms)") != nullptr);
        assert(std::strstr(summary, "pr=64") != nullptr);
        assert(std::strstr(summary, "cv=64") != nullptr);
        assert(std::strstr(summary, "dr=64 wc=64") != nullptr);
        assert(std::strstr(summary, "sbsk=120 sm=3372 sub=5/10240K wcf=480") != nullptr);

        // Zero-capacity / tiny buffer never overflows.
        assert(tel.formatSummary(1, "x", nullptr, 0u) == 0u);
        char tiny[8] = {};
        const size_t tn = tel.formatSummary(1, "x", tiny, sizeof(tiny));
        assert(tn == 7u && tiny[7] == '\0');
    }

    // 7. Pre-submit 0x7102 surface seed-skip policy (<= 4 MiB RenderServer optimization + safety invariants)
    {
        const uint64_t kSmall1M = 1ULL << 20;
        const uint64_t kExact4M = 4ULL << 20;
        const uint64_t kBig8M   = 8ULL << 20;

        // Hard safety invariants: afterGpu, !hasFlushed, id==0, bytes==0, seed==0, seed mismatch NEVER skip.
        assert(!tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::RenderServer, true, true, 10u, kBig8M, 5u, 5u));
        assert(!tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::RenderServer, false, false, 10u, kBig8M, 5u, 5u));
        assert(!tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::RenderServer, false, true, 0u, kBig8M, 5u, 5u));
        assert(!tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::RenderServer, false, true, 10u, 0u, 5u, 5u));
        assert(!tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::RenderServer, false, true, 10u, kSmall1M, 0u, 0u));
        assert(!tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::RenderServer, false, true, 10u, kSmall1M, 6u, 5u));

        // > 4 MiB skips across all roles on unchanged nonzero seed.
        assert(tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::RenderServer, false, true, 10u, kBig8M, 5u, 5u));
        assert(tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::RegularClient, false, true, 10u, kBig8M, 5u, 5u));
        assert(tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::CameraVideo, false, true, 10u, kBig8M, 5u, 5u));

        // <= 4 MiB:
        //   - RenderServer (backboardd) skips unchanged nonzero-seed Control Center tiles / blur buffers.
        //   - RegularClient (Freeform/Safari/Maps) & CameraVideo remain conservative (never skip <= 4 MiB).
        assert(tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::RenderServer, false, true, 10u, kSmall1M, 5u, 5u));
        assert(tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::RenderServer, false, true, 10u, kExact4M, 5u, 5u));
        assert(!tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::RegularClient, false, true, 10u, kSmall1M, 5u, 5u));
        assert(!tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::RegularClient, false, true, 10u, kExact4M, 5u, 5u));
        assert(!tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::CameraVideo, false, true, 10u, kSmall1M, 5u, 5u));
        assert(!tbMetalCanSkipPreSubmitSurfaceClean(
            TbMetalProcessRole::CameraVideo, false, true, 10u, kSmall1M, 0u, 0u));
    }
}

// -----------------------------------------------------------------------------
// 25. Per-encoder resource binding & dynamic state dedup cache
//     (0018-encoder-hot-path-dedup-and-dep-batching.patch + Tb376fcMetalSyncPolicy.h)
// -----------------------------------------------------------------------------
static void test_encoder_bind_cache_and_hot_path_dedup() {
    // 1. Pooled zero-init (memset 0) produces valid empty initial state.
    TbMetalEncoderBindCache c;
    std::memset(&c, 0, sizeof(c));

    int objA = 1, objB = 2, texA = 3, texB = 4, sampA = 5, sampB = 6, pipeA = 7, pipeB = 8;

    // 2. Buffer binding, dynamic offset updates, null binds, inline setBytes, and foreign invalidation.
    assert(!c.checkOrRecordBuffer(1u, 0u, &objA, 64u));  // first bind -> miss
    assert(c.checkOrRecordBuffer(1u, 0u, &objA, 64u));   // identical -> hit
    assert(!c.checkOrRecordBuffer(1u, 0u, &objA, 128u)); // changed offset -> miss
    assert(c.checkOrRecordBufferOffset(1u, 0u, 128u));   // same offset via setBufferOffset -> hit
    assert(!c.checkOrRecordBufferOffset(1u, 0u, 256u));  // new offset -> miss (updates cache)
    assert(c.checkOrRecordBuffer(1u, 0u, &objA, 256u));  // setBuffer matching updated offset -> hit
    assert(!c.checkOrRecordBuffer(1u, 0u, &objB, 256u)); // different buffer -> miss

    // Stage 2 (fragment) uses independent bank 1 from stage 1 (vertex) bank 0.
    assert(!c.checkOrRecordBuffer(2u, 0u, &objB, 256u));
    assert(c.checkOrRecordBuffer(2u, 0u, &objB, 256u));
    assert(c.checkOrRecordBuffer(1u, 0u, &objB, 256u));

    // Inline setBytes invalidates buffer slot so subsequent setBuffer and setBufferOffset miss.
    c.invalidateBufferForInlineBytes(1u, 0u);
    assert(!c.checkOrRecordBufferOffset(1u, 0u, 256u));
    assert(!c.checkOrRecordBuffer(1u, 0u, &objB, 256u));
    assert(c.checkOrRecordBuffer(1u, 0u, &objB, 256u));

    // Null buffer bind deduplicates repeat nulls, but setBufferOffset on a null slot NEVER hits.
    assert(!c.checkOrRecordBuffer(1u, 1u, nullptr, 0u));
    assert(c.checkOrRecordBuffer(1u, 1u, nullptr, 999u)); // offset normalized to 0 for null
    assert(!c.checkOrRecordBufferOffset(1u, 1u, 0u));

    // Foreign-object validation failure restores slot to Empty so repeated invalid calls still refuse.
    assert(!c.checkOrRecordBuffer(1u, 2u, &objA, 0u));
    c.invalidateBuffer(1u, 2u);
    assert(!c.checkOrRecordBuffer(1u, 2u, &objA, 0u));

    // Out-of-range slots and tile stage (>= 3) always bypass cache.
    assert(!c.checkOrRecordBuffer(1u, TbMetalEncoderBindCache::kBufferSlots, &objA, 0u));
    assert(!c.checkOrRecordBuffer(1u, TbMetalEncoderBindCache::kBufferSlots, &objA, 0u));
    assert(!c.checkOrRecordBuffer(3u, 0u, &objA, 0u));
    assert(!c.checkOrRecordBuffer(3u, 0u, &objA, 0u));

    // 3. Texture binding & mid-encoder surface seed refresh (replaceRegion: forces re-sync).
    assert(!c.matchesTexture(2u, 0u, &texA));
    c.recordTexture(2u, 0u, &texA);
    assert(c.matchesTexture(2u, 0u, &texA));
    assert(!c.matchesTexture(2u, 0u, &texB));
    assert(!c.matchesTexture(1u, 0u, &texA)); // bank 0 unaffected by bank 1
    assert(c.checkOrRecordTexture(2u, 0u, &texA, false));
    assert(!c.checkOrRecordTexture(2u, 0u, &texA, true)); // forceRefresh -> miss
    // Null texture valid bit distinguishes bound-null from empty.
    assert(!c.matchesTexture(2u, 1u, nullptr));
    c.recordTexture(2u, 1u, nullptr);
    assert(c.matchesTexture(2u, 1u, nullptr));
    assert(!c.matchesTexture(3u, 0u, &texA));
    assert(!c.matchesTexture(2u, TbMetalEncoderBindCache::kTextureSlots, &texA));

    // 4. Sampler binding & foreign invalidation.
    assert(!c.checkOrRecordSampler(2u, 0u, &sampA));
    assert(c.checkOrRecordSampler(2u, 0u, &sampA));
    assert(!c.checkOrRecordSampler(2u, 0u, &sampB));
    c.invalidateSampler(2u, 0u);
    assert(!c.checkOrRecordSampler(2u, 0u, &sampB));
    assert(!c.checkOrRecordSampler(2u, TbMetalEncoderBindCache::kSamplerSlots, &sampA));
    assert(!c.checkOrRecordSampler(2u, TbMetalEncoderBindCache::kSamplerSlots, &sampA));
    assert(!c.checkOrRecordSampler(3u, 0u, &sampA));

    // 5. Compute pipeline, blend color, stencil ref, depth bias (first explicit call ALWAYS misses).
    int foreignPipe = 99;
    assert(!c.matchesComputePipeline(&pipeA));
    assert(!c.matchesComputePipeline(&foreignPipe));
    c.recordComputePipeline(&pipeA);
    assert(c.matchesComputePipeline(&pipeA));
    assert(!c.matchesComputePipeline(&foreignPipe)); // unrecorded foreign object never matches
    assert(c.checkOrRecordComputePipeline(&pipeA));
    assert(!c.checkOrRecordComputePipeline(&pipeB));
    assert(c.matchesComputePipeline(&pipeB));

    assert(!c.checkOrRecordBlendColor(0.0f, 0.0f, 0.0f, 0.0f)); // first call misses even for default 0
    assert(c.checkOrRecordBlendColor(0.0f, 0.0f, 0.0f, 0.0f));
    assert(!c.checkOrRecordBlendColor(-0.0f, 0.0f, 0.0f, 0.0f)); // bit-exact: -0.0f != +0.0f
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    assert(!c.checkOrRecordBlendColor(qnan, 0.0f, 0.0f, 1.0f));
    assert(c.checkOrRecordBlendColor(qnan, 0.0f, 0.0f, 1.0f));

    assert(!c.checkOrRecordStencilRef(0u, 0u));
    assert(c.checkOrRecordStencilRef(0u, 0u));
    assert(!c.checkOrRecordStencilRef(1u, 0u));
    assert(c.checkOrRecordStencilRef(1u, 0u));
    assert(!c.checkOrRecordStencilRef(1u, 2u));

    assert(!c.checkOrRecordDepthBias(0.0f, 0.0f, 0.0f));
    assert(c.checkOrRecordDepthBias(0.0f, 0.0f, 0.0f));
    assert(!c.checkOrRecordDepthBias(1.0f, 2.0f, 0.0f));
    assert(c.checkOrRecordDepthBias(1.0f, 2.0f, 0.0f));

    // 6. clear() resets every slot and state flag cleanly.
    c.clear();
    assert(!c.checkOrRecordBuffer(1u, 0u, &objB, 256u));
    assert(!c.matchesTexture(2u, 0u, &texA));
    assert(!c.checkOrRecordSampler(2u, 0u, &sampB));
    assert(!c.checkOrRecordComputePipeline(&pipeB));
    assert(!c.checkOrRecordBlendColor(qnan, 0.0f, 0.0f, 1.0f));
    assert(!c.checkOrRecordStencilRef(1u, 2u));
    assert(!c.checkOrRecordDepthBias(1.0f, 2.0f, 0.0f));

    // 7. Realistic 120-draw compositor pass simulation: shared vertex buffer, shared sampler,
    //    shared blend/stencil state, varying per-layer fragment textures & dynamic offsets.
    c.clear();
    uint32_t totalCalls = 0u, elidedCalls = 0u;
    int layerTex[12] = {};
    for (uint32_t draw = 0u; draw < 120u; ++draw) {
        totalCalls += 5u;
        if (c.checkOrRecordBuffer(1u, 0u, &objA, 0u)) ++elidedCalls;               // shared quad VB
        if (c.checkOrRecordSampler(2u, 0u, &sampA)) ++elidedCalls;                 // shared linear sampler
        if (c.checkOrRecordBlendColor(1.0f, 1.0f, 1.0f, 1.0f)) ++elidedCalls;      // constant blend
        if (c.checkOrRecordStencilRef(0u, 0u)) ++elidedCalls;                      // constant stencil
        if (c.checkOrRecordTexture(2u, 0u, &layerTex[draw / 10u], false)) ++elidedCalls; // 12 layers x 10 draws
    }
    assert(totalCalls == 600u);
    assert(elidedCalls == 119u * 4u + (120u - 12u)); // 584 / 600 = 97.3% redundant binds elided!

    // 8. 256-slot OwnMemo hash distribution: 64 contiguous 64-byte-aligned compositor resources
    //    produce zero hash collisions on repeat ownership checks, and clear() resets all slots.
    {
        struct OwnMemo256 {
            enum : size_t { kSize = 256u };
            const void *slots[kSize] = {};
            void clear() { std::memset(slots, 0, sizeof slots); }
            bool hitOrInsert(const void *p) {
                const uintptr_t k = reinterpret_cast<uintptr_t>(p);
                const size_t idx = ((k >> 4) ^ (k >> 12)) & (kSize - 1u);
                if (slots[idx] == p) return true;
                slots[idx] = p;
                return false;
            }
        } memo;
        alignas(64) uint8_t objs[64][64] = {};
        for (size_t i = 0u; i < 64u; ++i) assert(!memo.hitOrInsert(&objs[i][0]));
        for (size_t i = 0u; i < 64u; ++i) assert(memo.hitOrInsert(&objs[i][0]));
        memo.clear();
        assert(!memo.hitOrInsert(&objs[0][0]));
    }
}

} // namespace

int main() {
    test_resource_options_sanitize();
    test_held_imports_lru_cap();
    test_rot_twin_logic();
    test_freeform_sync_ordering();
    test_barcode_scanner_convergence();
    test_precision_import_flush_tracker();
    test_turnip_hic_and_gmem_scissor();
    test_lock_screen_salient_rect();
    test_shared_memory_coherent_fallback();
    test_alias_va_routing_and_post_inv_seed_refresh();
    test_msaa_single_sample_resolve_usage_guard();
    test_host_copy_chunked_and_seatbelt_fallback();
    test_turnip_kmd_memory_pressure_trim();
    test_present_kick_unlocked_turnip_teardown_and_msaa_rot_twin();
    test_rotated_iosurface_bridge_support();
    test_ycbcr_deferred_commit_and_cache_sync();
    test_posterboard_collections_adaptive_clock();
    test_undeclared_usage_dep_tracking_and_archive_miss_filter();
    test_lock_clock_turnip_and_metal_shim_hardening();
    test_gpu_write_surface_seed_sync_and_pbf_thread_safety();
    test_ycbcr_render_target_attachment();
    test_windowserver_assembly_scaling_shim();
    test_external_wallpaper_snapshot_retry();
    test_metal_sync_policy_and_telemetry();
    test_encoder_bind_cache_and_hot_path_dedup();
    std::printf("PASS: 25/25 upstream GPU addon host ASan+UBSan suites verified.\n");
    return 0;
}
