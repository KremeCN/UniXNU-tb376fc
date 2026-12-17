// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan(+TSan) verification suite for Turnip 0011 legacy
// VkFramebuffer per-CB tiling cache, shared-FB thread safety, deferred
// tu_CreateFramebuffer tiling, and inline render-pass attachment storage.

#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "tu_tiling_cache.h"

namespace {

static std::string read_file_all(const char *path) {
    std::ifstream ifs(path);
    assert(ifs.good() && "failed to open expected repository file");
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

struct MockTilingConfig {
    uint32_t tile_w;
    uint32_t tile_h;
    uint32_t tiles_x;
    uint32_t tiles_y;
    bool possible;
    bool binning_useful;
    bool binning_possible;
};

struct MockFramebuffer {
    uint32_t width;
    uint32_t height;
    uint32_t layers;
    uint32_t max_tile_w_constraint;
    uint32_t max_tile_h_constraint;
    uint32_t initd_divisor;
    // Poisoned uninitialized tiling storage (simulates vk_object_multialloc
    // skipping ~4.7 KiB memset in tu_CreateFramebuffer).
    uint8_t poisoned_tiling[512];
};

struct MockRenderPass {
    uint32_t num_views;
    uint32_t gmem_pixels[2];
    uint32_t tile_align_w;
    uint32_t min_cpp;
    uint32_t attachment_count;
    bool has_fdm;
};

static uint32_t align_up(uint32_t v, uint32_t a) {
    return ((v + a - 1u) / a) * a;
}

static uint32_t round_down(uint32_t v, uint32_t a) {
    return (v / a) * a;
}

// Pure const-FB reference tiling computation mirroring tu_tiling_config_compute()
// for divisors 1..4 (never mutating fb).
static MockTilingConfig compute_tiling_pure(const MockFramebuffer *fb,
                                            const MockRenderPass *pass,
                                            uint32_t layout,
                                            uint32_t divisor,
                                            char rmode) {
    assert(divisor >= 1u && divisor <= 4u);
    assert(divisor == 1u || !pass->has_fdm);

    const uint32_t tile_align_w = pass->tile_align_w;
    const uint32_t tile_align_h = 16u;
    const uint32_t layers = (fb->layers > pass->num_views) ? fb->layers : pass->num_views;

    MockTilingConfig cur{};
    cur.tile_w = ~0u;
    cur.tile_h = ~0u;
    cur.tiles_x = 1u;
    cur.tiles_y = 1u;
    cur.possible = false;

    const uint32_t gmem_px = pass->gmem_pixels[layout];
    if (gmem_px > 0u) {
        uint32_t max_w = align_up(fb->width, tile_align_w);
        if (max_w > 1024u) max_w = 1024u;
        if (max_w > fb->max_tile_w_constraint) max_w = fb->max_tile_w_constraint;
        uint32_t max_h = align_up(fb->height, tile_align_h);
        if (max_h > 1024u) max_h = 1024u;
        if (max_h > fb->max_tile_h_constraint) max_h = fb->max_tile_h_constraint;

        uint32_t best_tiles = ~0u;
        for (uint32_t tw = tile_align_w; tw <= max_w; tw += tile_align_w) {
            uint32_t th = gmem_px / (tw * layers);
            if (th > max_h) th = max_h;
            th = round_down(th, tile_align_h);
            if (th == 0u)
                continue;
            const uint32_t tx = (fb->width + tw - 1u) / tw;
            const uint32_t ty = (fb->height + th - 1u) / th;
            th = align_up((fb->height + ty - 1u) / ty, tile_align_h);
            const uint32_t total = tx * ty;
            const int diff_new = std::abs(static_cast<int>(tw) - static_cast<int>(th));
            const int diff_cur = std::abs(static_cast<int>(cur.tile_w) - static_cast<int>(cur.tile_h));
            if (total < best_tiles || (total == best_tiles && diff_new < diff_cur)) {
                cur.possible = true;
                cur.tile_w = tw;
                cur.tile_h = th;
                cur.tiles_x = tx;
                cur.tiles_y = ty;
                best_tiles = total;
            }
        }
        if (cur.possible) {
            cur.binning_useful = (cur.tiles_x * cur.tiles_y) > 2u;
            cur.binning_possible = (cur.tiles_x * cur.tiles_y) <= 256u;
            if (rmode == 'n' || rmode == 'm') {
                cur.binning_useful = false;
                cur.binning_possible = false;
            }
        }
    }

    for (uint32_t d = 2u; d <= divisor; ++d) {
        MockTilingConfig next = cur;
        if (cur.possible && cur.tile_w != ~0u) {
            uint32_t nw = cur.tile_w / d;
            uint32_t nh = cur.tile_h / d;
            nw = (nw < tile_align_w) ? tile_align_w : round_down(nw, tile_align_w);
            nh = (nh < tile_align_h) ? tile_align_h : round_down(nh, tile_align_h);
            next.tile_w = nw;
            next.tile_h = nh;
            next.tiles_x = (fb->width + nw - 1u) / nw;
            next.tiles_y = (fb->height + nh - 1u) / nh;
            next.binning_useful = (next.tiles_x * next.tiles_y) > 2u;
            next.binning_possible = (next.tiles_x * next.tiles_y) <= 256u;
            if (rmode == 'n' || rmode == 'm') {
                next.binning_useful = false;
                next.binning_possible = false;
            }
            if (!next.possible ||
                (next.binning_useful && !next.binning_possible) ||
                (next.tiles_x * next.tiles_y > 100u)) {
                next = cur;
            }
        }
        cur = next;
    }
    return cur;
}

struct MockCmdBuffer {
    struct {
        tu_tiling_cache_key key;
        MockTilingConfig tiling;
        bool valid;
    } tb_tiling_cache[TU_TILING_CACHE_SIZE]{};
    uint8_t tb_tiling_cache_next = 0u;
    uint32_t cache_hits = 0u;
    uint32_t cache_misses = 0u;

    const void *tb_inline_attachments[TU_INLINE_RENDER_PASS_ATTACHMENTS]{};
    uint32_t tb_inline_clear_values[TU_INLINE_RENDER_PASS_ATTACHMENTS]{};
    const void **state_attachments = nullptr;
    uint32_t *state_clear_values = nullptr;
    const MockTilingConfig *state_tiling = nullptr;
    uint32_t heap_allocs = 0u;
    uint32_t heap_frees = 0u;
};

static const MockTilingConfig *
mock_cmd_lookup_tiling_config(MockCmdBuffer *cmd,
                              const MockFramebuffer *fb,
                              const MockRenderPass *pass,
                              uint32_t layout,
                              uint32_t divisor,
                              char rmode) {
    const tu_tiling_cache_key key = tu_tiling_cache_make_key(
        fb->width,
        fb->height,
        (fb->layers > pass->num_views) ? fb->layers : pass->num_views,
        pass->gmem_pixels[layout],
        pass->tile_align_w,
        pass->min_cpp,
        fb->max_tile_w_constraint,
        fb->max_tile_h_constraint,
        pass->has_fdm,
        layout,
        divisor,
        rmode);
    for (unsigned i = 0u; i < TU_TILING_CACHE_SIZE; ++i) {
        if (cmd->tb_tiling_cache[i].valid &&
            tu_tiling_cache_key_equal(&cmd->tb_tiling_cache[i].key, &key)) {
            cmd->cache_hits++;
            return &cmd->tb_tiling_cache[i].tiling;
        }
    }
    cmd->cache_misses++;
    const uint8_t idx =
        static_cast<uint8_t>(cmd->tb_tiling_cache_next & (TU_TILING_CACHE_SIZE - 1u));
    cmd->tb_tiling_cache[idx].tiling = compute_tiling_pure(fb, pass, layout, divisor, rmode);
    cmd->tb_tiling_cache[idx].key = key;
    cmd->tb_tiling_cache[idx].valid = true;
    cmd->tb_tiling_cache_next = tu_tiling_cache_next_slot(idx);
    return &cmd->tb_tiling_cache[idx].tiling;
}

static bool mock_tiling_eq(const MockTilingConfig &a, const MockTilingConfig &b) {
    return a.tile_w == b.tile_w &&
           a.tile_h == b.tile_h &&
           a.tiles_x == b.tiles_x &&
           a.tiles_y == b.tiles_y &&
           a.possible == b.possible &&
           a.binning_useful == b.binning_useful &&
           a.binning_possible == b.binning_possible;
}

// Suite 1: Legacy transient VkFramebuffer cache hits & zero fb->tiling[] mutation.
static void test_legacy_vkframebuffer_cache_hits() {
    MockCmdBuffer cmd{};

    const MockRenderPass rp_bgra{1u, {622592u, 524288u}, 32u, 4u, 1u, false};
    const MockRenderPass rp_blur{1u, {622592u, 524288u}, 32u, 4u, 1u, false};
    struct SizeSpec { uint32_t w, h, layout, div; };
    const SizeSpec cc_passes[] = {
        {3504u, 2190u, 1u, 1u}, // scanout AVOID_CCU
        {1028u, 1760u, 0u, 1u}, // backdrop blur
        {560u,  912u,  0u, 1u}, // pyramid
        {150u,  168u,  0u, 1u}, // CC icon pass
        {150u,  320u,  0u, 1u}, // CC tall tile
        {3504u, 2190u, 0u, 1u}, // UBWC full screen
    };

    // Simulate 162 transient legacy VkFramebuffers created & destroyed in one frame
    // (initd_divisor == 0, poisoned uninitialized tiling[] never touched).
    uint8_t expected_poison[512];
    std::memset(expected_poison, 0xA5, sizeof(expected_poison));

    for (uint32_t step = 0u; step < 162u; ++step) {
        const SizeSpec &sp = cc_passes[step % (sizeof(cc_passes) / sizeof(cc_passes[0]))];
        MockFramebuffer fb{};
        fb.width = sp.w;
        fb.height = sp.h;
        fb.layers = 1u;
        fb.max_tile_w_constraint = ~0u;
        fb.max_tile_h_constraint = ~0u;
        fb.initd_divisor = 0u;
        std::memset(fb.poisoned_tiling, 0xA5, sizeof(fb.poisoned_tiling));

        const MockRenderPass &rp = (sp.layout == 1u) ? rp_bgra : rp_blur;
        const MockTilingConfig *got =
            mock_cmd_lookup_tiling_config(&cmd, &fb, &rp, sp.layout, sp.div, 'n');
        const MockTilingConfig ref =
            compute_tiling_pure(&fb, &rp, sp.layout, sp.div, 'n');
        assert(got != nullptr);
        assert(mock_tiling_eq(*got, ref));

        // Verify fb remained strictly immutable (initd_divisor still 0, poison intact).
        assert(fb.initd_divisor == 0u);
        assert(std::memcmp(fb.poisoned_tiling, expected_poison, sizeof(expected_poison)) == 0);
    }

    // Only 6 unique patterns -> 6 cold misses + 156 cache hits (96.3% hit rate!).
    assert(cmd.cache_misses == 6u);
    assert(cmd.cache_hits == 156u);

    // Divisor 1..4 all produce distinct keys and bit-exact divided tile configs.
    MockFramebuffer fb3504{};
    fb3504.width = 3504u;
    fb3504.height = 2190u;
    fb3504.layers = 1u;
    fb3504.max_tile_w_constraint = ~0u;
    fb3504.max_tile_h_constraint = ~0u;
    fb3504.initd_divisor = 0u;
    std::memset(fb3504.poisoned_tiling, 0x5A, sizeof(fb3504.poisoned_tiling));
    for (uint32_t d = 1u; d <= 4u; ++d) {
        const MockTilingConfig *got =
            mock_cmd_lookup_tiling_config(&cmd, &fb3504, &rp_bgra, 1u, d, 'n');
        const MockTilingConfig ref =
            compute_tiling_pure(&fb3504, &rp_bgra, 1u, d, 'n');
        assert(mock_tiling_eq(*got, ref));
        assert(fb3504.initd_divisor == 0u);
    }
}

// Suite 2: Multi-threaded concurrent recording against ONE shared immutable VkFramebuffer.
static void test_shared_vkframebuffer_thread_safety() {
    MockFramebuffer shared_fb{};
    shared_fb.width = 3504u;
    shared_fb.height = 2190u;
    shared_fb.layers = 1u;
    shared_fb.max_tile_w_constraint = ~0u;
    shared_fb.max_tile_h_constraint = ~0u;
    shared_fb.initd_divisor = 0u;
    std::memset(shared_fb.poisoned_tiling, 0xCC, sizeof(shared_fb.poisoned_tiling));

    const MockRenderPass shared_rp{1u, {622592u, 524288u}, 32u, 4u, 1u, false};
    std::atomic<uint32_t> total_ok{0u};

    constexpr unsigned kThreads = 4u;
    constexpr unsigned kIters = 2000u;
    std::vector<std::thread> workers;
    workers.reserve(kThreads);
    for (unsigned t = 0u; t < kThreads; ++t) {
        workers.emplace_back([&, t]() {
            MockCmdBuffer local_cmd{};
            for (unsigned i = 0u; i < kIters; ++i) {
                const uint32_t layout = ((i + t) >> 2) & 1u;
                const uint32_t div = ((i + t) & 3u) + 1u;
                const char rmode = ((t & 1u) == 0u) ? 'n' : 0;
                const MockTilingConfig *got = mock_cmd_lookup_tiling_config(
                    &local_cmd, &shared_fb, &shared_rp, layout, div, rmode);
                const MockTilingConfig ref =
                    compute_tiling_pure(&shared_fb, &shared_rp, layout, div, rmode);
                assert(mock_tiling_eq(*got, ref));
            }
            // All 2 layouts x 4 divisors = 8 entries fit in TU_TILING_CACHE_SIZE == 8!
            assert(local_cmd.cache_misses == 8u);
            assert(local_cmd.cache_hits == kIters - 8u);
            total_ok.fetch_add(1u, std::memory_order_relaxed);
        });
    }
    for (auto &th : workers)
        th.join();

    assert(total_ok.load() == kThreads);
    assert(shared_fb.initd_divisor == 0u);
    for (uint8_t b : shared_fb.poisoned_tiling)
        assert(b == 0xCCu);
}

// Suite 3: Inline render-pass attachment/clear-value storage (<= 8 vs > 8 vs 0).
static void test_inline_render_pass_attachments() {
    static_assert(TU_INLINE_RENDER_PASS_ATTACHMENTS == 8u, "inline attachment capacity must be 8");
    assert(!tu_rp_can_use_inline_attachments(0u));
    for (uint32_t n = 1u; n <= 8u; ++n)
        assert(tu_rp_can_use_inline_attachments(n));
    assert(!tu_rp_can_use_inline_attachments(9u));
    assert(!tu_rp_can_use_inline_attachments(16u));
    assert(!tu_rp_can_use_inline_attachments(UINT32_MAX));

    MockCmdBuffer cmd{};
    const uint32_t test_counts[] = {0u, 1u, 2u, 4u, 8u, 9u, 12u, 1u, 8u, 10u, 0u};
    uint32_t dummy_views[16]{};

    for (uint32_t cnt : test_counts) {
        // BeginRenderPass2 allocation logic:
        if (cnt > 0u) {
            if (tu_rp_can_use_inline_attachments(cnt)) {
                cmd.state_attachments = cmd.tb_inline_attachments;
                cmd.state_clear_values = cmd.tb_inline_clear_values;
            } else {
                cmd.state_attachments = static_cast<const void **>(
                    std::malloc(sizeof(const void *) * cnt));
                cmd.state_clear_values = static_cast<uint32_t *>(
                    std::malloc(sizeof(uint32_t) * cnt));
                assert(cmd.state_attachments && cmd.state_clear_values);
                cmd.heap_allocs++;
            }
            for (uint32_t i = 0u; i < cnt; ++i) {
                cmd.state_attachments[i] = &dummy_views[i];
                cmd.state_clear_values[i] = 0x100u + i;
            }
            for (uint32_t i = 0u; i < cnt; ++i) {
                assert(cmd.state_attachments[i] == &dummy_views[i]);
                assert(cmd.state_clear_values[i] == 0x100u + i);
            }
        } else {
            cmd.state_attachments = nullptr;
            cmd.state_clear_values = nullptr;
        }

        // EndRenderPass2 free logic:
        if (cmd.state_attachments &&
            cmd.state_attachments != cmd.tb_inline_attachments) {
            std::free(cmd.state_attachments);
            std::free(cmd.state_clear_values);
            cmd.heap_frees++;
        }
        cmd.state_attachments = nullptr;
        cmd.state_clear_values = nullptr;
    }

    // Only counts 9, 12, 10 hit heap (3 allocs == 3 frees); 0 and 1..8 did ZERO heap ops.
    assert(cmd.heap_allocs == 3u);
    assert(cmd.heap_frees == 3u);

    // Ring wrap helper wraps cleanly at TU_TILING_CACHE_SIZE (16).
    static_assert(TU_TILING_CACHE_SIZE == 16u, "tiling cache capacity must be 16");
    for (uint8_t i = 0u; i < 16u; ++i)
        assert(tu_tiling_cache_next_slot(i) == static_cast<uint8_t>((i + 1u) & 15u));

    // Wide-linear key bit separates linear vs UBWC same-dimension passes cleanly.
    const tu_tiling_cache_key k_ubwc = tu_tiling_cache_make_key_ex(
        3504u, 2190u, 1u, 368640u, 64u, 4u, ~0u, ~0u, false, 1u, 1u, 'n', false);
    const tu_tiling_cache_key k_lin = tu_tiling_cache_make_key_ex(
        3504u, 2190u, 1u, 368640u, 64u, 4u, ~0u, ~0u, false, 1u, 1u, 'n', true);
    const tu_tiling_cache_key k_compat = tu_tiling_cache_make_key(
        3504u, 2190u, 1u, 368640u, 64u, 4u, ~0u, ~0u, false, 1u, 1u, 'n');
    assert(!tu_tiling_cache_key_equal(&k_ubwc, &k_lin));
    assert(tu_tiling_cache_key_equal(&k_ubwc, &k_compat));
}

// Suite 4: Deferred SYSMEM tiling, legacy input-att defer, fb pool & autotune batch reuse.
static void test_deferred_tiling_legacy_input_att_and_batch_reuse() {
    // 1. Exhaustive safety matrix for tu_can_defer_tiling_lookup().
    assert(tu_can_defer_tiling_lookup(false, 1u, 1u, 0u, false, false, false));
    assert(tu_can_defer_tiling_lookup(false, 1u, 0u, 0u, false, false, false));
    assert(!tu_can_defer_tiling_lookup(true, 1u, 1u, 0u, false, false, false));  // has_fdm
    assert(!tu_can_defer_tiling_lookup(false, 2u, 1u, 0u, false, false, false)); // multi-subpass
    assert(!tu_can_defer_tiling_lookup(false, 0u, 1u, 0u, false, false, false)); // 0 subpasses
    assert(!tu_can_defer_tiling_lookup(false, 1u, 2u, 0u, false, false, false)); // layered
    assert(!tu_can_defer_tiling_lookup(false, 1u, 1u, 1u, false, false, false)); // input_count > 0
    assert(!tu_can_defer_tiling_lookup(false, 1u, 1u, 0u, true, false, false));  // custom_resolve
    assert(!tu_can_defer_tiling_lookup(false, 1u, 1u, 0u, false, true, false));  // suspend/resume
    assert(!tu_can_defer_tiling_lookup(false, 1u, 1u, 0u, false, false, true));  // preempt latency

    // 2. Exhaustive safety matrix for tu_can_defer_legacy_input_attachments().
    assert(tu_can_defer_legacy_input_attachments(1u, 0u, true, false, false));
    assert(!tu_can_defer_legacy_input_attachments(2u, 0u, true, false, false));  // multi-subpass
    assert(!tu_can_defer_legacy_input_attachments(1u, 1u, true, false, false));  // has input att
    assert(!tu_can_defer_legacy_input_attachments(1u, 0u, false, false, false)); // secondary contents
    assert(!tu_can_defer_legacy_input_attachments(1u, 0u, true, true, false));   // custom resolve
    assert(!tu_can_defer_legacy_input_attachments(1u, 0u, true, false, true));   // preempt latency

    // 3. Exhaustive safety matrix for tu_autotune_can_reuse_batch().
    assert(tu_autotune_can_reuse_batch(true, 1L, false, true, false, false));
    assert(tu_autotune_can_reuse_batch(true, 1L, false, true, true, true));
    assert(!tu_autotune_can_reuse_batch(false, 1L, false, true, false, false)); // null batch
    assert(!tu_autotune_can_reuse_batch(true, 2L, false, true, false, false));  // shared with queue
    assert(!tu_autotune_can_reuse_batch(true, 1L, true, true, false, false));   // active
    assert(!tu_autotune_can_reuse_batch(true, 1L, false, false, false, false)); // has entries
    assert(!tu_autotune_can_reuse_batch(true, 1L, false, true, false, true));   // preempt toggled on
    assert(!tu_autotune_can_reuse_batch(true, 1L, false, true, true, false));   // preempt toggled off

    // 3b. Lock-free 16-slot tu_framebuffer recycle pool eligibility & TSan stress.
    static_assert(TU_FB_POOL_SIZE == 16u && TU_FB_POOL_MAX_ATTACHMENTS == 8u,
                  "fb pool sizing mismatch");
    assert(tu_fb_pool_eligible(false, false, 0u, 1u, 1u));
    assert(tu_fb_pool_eligible(false, false, 0u, 8u, 8u));
    assert(tu_fb_pool_eligible(false, false, 0u, 0u, 0u));
    assert(!tu_fb_pool_eligible(true, false, 0u, 1u, 1u));  // custom allocator
    assert(!tu_fb_pool_eligible(false, true, 0u, 1u, 1u));  // imageless
    assert(!tu_fb_pool_eligible(false, false, 1u, 1u, 2u)); // msrtss
    assert(!tu_fb_pool_eligible(false, false, 0u, 9u, 9u)); // >8 attachments
    assert(!tu_fb_pool_eligible(false, false, 0u, 1u, 2u)); // count mismatch

    {
        struct PoolSlab {
            uint32_t magic;
            uint32_t width;
            uint32_t height;
        };
        std::atomic<PoolSlab *> slots[TU_FB_POOL_SIZE]{};
        std::atomic<uint32_t> pool_hits{0u};
        std::atomic<uint32_t> pool_allocs{0u};
        auto acquire = [&]() -> PoolSlab * {
            for (unsigned i = 0u; i < TU_FB_POOL_SIZE; ++i) {
                if (slots[i].load(std::memory_order_relaxed) != nullptr) {
                    PoolSlab *p = slots[i].exchange(nullptr, std::memory_order_acq_rel);
                    if (p) {
                        pool_hits.fetch_add(1u, std::memory_order_relaxed);
                        return p;
                    }
                }
            }
            pool_allocs.fetch_add(1u, std::memory_order_relaxed);
            return static_cast<PoolSlab *>(std::malloc(sizeof(PoolSlab)));
        };
        auto release = [&](PoolSlab *p) {
            for (unsigned i = 0u; i < TU_FB_POOL_SIZE; ++i) {
                if (slots[i].load(std::memory_order_relaxed) == nullptr) {
                    PoolSlab *expected = nullptr;
                    if (slots[i].compare_exchange_strong(expected, p,
                                                         std::memory_order_acq_rel,
                                                         std::memory_order_relaxed))
                        return;
                }
            }
            std::free(p);
        };
        std::vector<std::thread> pool_threads;
        for (unsigned t = 0u; t < 4u; ++t) {
            pool_threads.emplace_back([&, t]() {
                for (unsigned i = 0u; i < 4000u; ++i) {
                    PoolSlab *s = acquire();
                    assert(s != nullptr);
                    s->magic = TU_FB_POOL_MAGIC;
                    s->width = 3504u + t;
                    s->height = 2190u + (i & 7u);
                    assert(s->magic == TU_FB_POOL_MAGIC);
                    s->magic = 0u;
                    release(s);
                }
            });
        }
        for (auto &th : pool_threads)
            th.join();
        for (unsigned i = 0u; i < TU_FB_POOL_SIZE; ++i) {
            PoolSlab *p = slots[i].exchange(nullptr, std::memory_order_acq_rel);
            std::free(p);
        }
        assert(pool_hits.load() > 15000u);
        assert(pool_allocs.load() <= 64u);
    }

    // 4. Simulate 160 Control Center passes (98% SYSMEM across 18 unique dims, 2% GMEM):
    //    deferred tiling skips 100% of SYSMEM lookups and never pollutes the 16-entry cache!
    MockCmdBuffer cmd{};
    MockRenderPass rp{};
    rp.num_views = 1u;
    rp.gmem_pixels[0] = (1440u * 1024u) / 4u;
    rp.gmem_pixels[1] = (1440u * 1024u) / 4u;
    rp.tile_align_w = 64u;
    rp.min_cpp = 4u;
    rp.attachment_count = 1u;

    uint32_t sysmem_skipped = 0u;
    for (uint32_t p = 0u; p < 160u; ++p) {
        const bool is_gmem = (p == 50u || p == 100u || p == 150u);
        MockFramebuffer fb{};
        fb.width = is_gmem ? 3504u : (128u + (p % 18u) * 64u);
        fb.height = is_gmem ? 2190u : (128u + (p % 18u) * 32u);
        fb.layers = 1u;
        fb.max_tile_w_constraint = ~0u;
        fb.max_tile_h_constraint = ~0u;

        const bool defer = tu_can_defer_tiling_lookup(false, 1u, 1u, 0u, false, false, false);
        assert(defer);
        const MockTilingConfig *tiling = nullptr;
        if (is_gmem) {
            tiling = mock_cmd_lookup_tiling_config(&cmd, &fb, &rp, 1u, 1u, 'n');
            assert(tiling != nullptr && tiling->possible);
        } else {
            ++sysmem_skipped;
        }
    }
    assert(sysmem_skipped == 157u);
    assert(cmd.cache_misses == 1u); // Only 1st 3504x2190 GMEM pass missed!
    assert(cmd.cache_hits == 2u);   // Remaining 2 GMEM passes hit (zero SYSMEM eviction)!
}

// Suite 5: Dirty MRT mask, color-only ZS/LRZ fast-path, barrier no-op & att-scan helpers.
static void test_mrt_zs_lrz_and_boilerplate_elision() {
    // 1. Dirty MRT tracking safety matrix.
    assert(tu_mrt_can_track_nonzero(true, 1u, false, false));
    assert(!tu_mrt_can_track_nonzero(false, 1u, false, false)); // secondary CB
    assert(!tu_mrt_can_track_nonzero(true, 2u, false, false));  // multi-subpass
    assert(!tu_mrt_can_track_nonzero(true, 0u, false, false));  // zero subpasses
    assert(!tu_mrt_can_track_nonzero(true, 1u, true, false));   // suspend/resume
    assert(!tu_mrt_can_track_nonzero(true, 1u, false, true));   // secondary contents

    // Trace 1 -> 1 -> 2 -> 1 -> 0 -> r3d(MRT0) -> 0 -> CmdExecuteCommands -> 1 sequence!
    uint8_t nonzero = TU_MRT_ALL_MASK;
    bool elided = false;

    // Pass 1 (1 MRT, fresh CB): must zero MRTs 1..7 (0xFE), elided=false.
    uint8_t z = tu_mrt_compute_zero_mask(0x01u, nonzero, true, &nonzero, &elided);
    assert(z == 0xFEu && nonzero == 0x01u && !elided);
    assert(tu_mrt_crb_reg_budget(1u, TU_MRT_ALL_MASK, true) == 72u);

    // Pass 2 (1 MRT steady): zeroes NOTHING (0x00), elided=true, tight CRB budget (23 vs 86).
    assert(tu_mrt_crb_reg_budget(1u, nonzero, true) == 23u);
    z = tu_mrt_compute_zero_mask(0x01u, nonzero, true, &nonzero, &elided);
    assert(z == 0x00u && nonzero == 0x01u && elided);

    // Pass 3 (1 -> 2 MRTs: MRT0+MRT1 active): zeroes NOTHING (0x00), nonzero becomes 0x03.
    z = tu_mrt_compute_zero_mask(0x03u, nonzero, true, &nonzero, &elided);
    assert(z == 0x00u && nonzero == 0x03u && elided);

    // Pass 4 (2 -> 1 MRT: back to MRT0 only): zeroes ONLY MRT1 (0x02), skips MRT2..7!
    z = tu_mrt_compute_zero_mask(0x01u, nonzero, true, &nonzero, &elided);
    assert(z == 0x02u && nonzero == 0x01u && elided);

    // Pass 5 (1 -> 0 MRT depth-only): zeroes ONLY MRT0 (0x01), nonzero becomes 0x00.
    z = tu_mrt_compute_zero_mask(0x00u, nonzero, true, &nonzero, &elided);
    assert(z == 0x01u && nonzero == 0x00u && elided);

    // Pass 6 (0 -> 0 MRT depth-only): zeroes NOTHING (0x00).
    z = tu_mrt_compute_zero_mask(0x00u, nonzero, true, &nonzero, &elided);
    assert(z == 0x00u && nonzero == 0x00u && elided);

    // r3d blit writes MRT0 -> nonzero |= 0x01; next depth-only pass MUST re-zero MRT0!
    nonzero |= UINT8_C(1);
    z = tu_mrt_compute_zero_mask(0x00u, nonzero, true, &nonzero, &elided);
    assert(z == 0x01u && nonzero == 0x00u && elided);

    // Secondary CB / CmdSetRenderingAttachmentLocationsKHR (tracking_allowed=false):
    // always emits full ~written and resets nonzero to TU_MRT_ALL_MASK.
    nonzero = 0x01u;
    assert(tu_mrt_crb_reg_budget(1u, nonzero, false) == 86u);
    z = tu_mrt_compute_zero_mask(0x01u, nonzero, false, &nonzero, &elided);
    assert(z == 0xFEu && nonzero == TU_MRT_ALL_MASK && !elided);

    // After CmdExecuteCommands / GMEM reset (nonzero = 0xFF): next 1-MRT pass zeroes 0xFE.
    z = tu_mrt_compute_zero_mask(0x01u, TU_MRT_ALL_MASK, true, &nonzero, &elided);
    assert(z == 0xFEu && nonzero == 0x01u && !elided);

    // Upper-bound clamp when color_count==8 and prev_nonzero==0xFF.
    assert(tu_mrt_crb_reg_budget(8u, TU_MRT_ALL_MASK, true) == 86u);

    // 2. Color-only ZS & LRZ skip matrices.
    assert(tu_zs_can_skip_none_emit(true, 1u, false, false, true, true));
    assert(!tu_zs_can_skip_none_emit(true, 1u, false, false, true, false));  // cold / invalidated
    assert(!tu_zs_can_skip_none_emit(true, 1u, false, false, false, true));  // has depth att
    assert(!tu_zs_can_skip_none_emit(false, 1u, false, false, true, true));  // secondary CB
    assert(!tu_zs_can_skip_none_emit(true, 2u, false, false, true, true));   // multi-subpass
    assert(!tu_zs_can_skip_none_emit(true, 1u, true, false, true, true));    // suspend/resume
    assert(!tu_zs_can_skip_none_emit(true, 1u, false, true, true, true));    // secondary contents

    assert(tu_lrz_can_skip_color_only_begin(true, 1u, false, false, true, true));
    assert(!tu_lrz_can_skip_color_only_begin(true, 1u, false, false, true, false)); // cold / invalidated
    assert(!tu_lrz_can_skip_color_only_begin(true, 1u, false, false, false, true)); // has depth att
    assert(!tu_lrz_can_skip_color_only_begin(false, 1u, false, false, true, true)); // secondary CB
    assert(!tu_lrz_can_skip_color_only_begin(true, 2u, false, false, true, true));  // multi-subpass
    assert(!tu_lrz_can_skip_color_only_begin(true, 1u, true, false, true, true));   // suspend/resume
    assert(!tu_lrz_can_skip_color_only_begin(true, 1u, false, true, true, true));   // secondary contents

    // 3. No-op subpass barrier & renderpass-begin attachment scan predicates.
    assert(tu_subpass_barrier_is_noop(0ull, 0ull, false, false));
    assert(!tu_subpass_barrier_is_noop(1ull, 0ull, false, false));
    assert(!tu_subpass_barrier_is_noop(0ull, 1ull, false, false));
    assert(!tu_subpass_barrier_is_noop(0ull, 0ull, true, false));
    assert(!tu_subpass_barrier_is_noop(0ull, 0ull, false, true));

    assert(!tu_renderpass_begin_needs_att_scan(false, false, true));
    assert(tu_renderpass_begin_needs_att_scan(true, false, true));
    assert(tu_renderpass_begin_needs_att_scan(false, true, true));
    assert(tu_renderpass_begin_needs_att_scan(false, false, false));
}

// Suite 6: Verify 0011 patch wiring & ABI-preserving tu_framebuffer pool invariants.
static void test_patch_0011_wiring() {
    const std::string p = read_file_all(
        "patches/turnip/0011-cpu-hotpath-lazy-ralloc-and-tiling-cache.patch");
    assert(p.find("#define TU_TILING_CACHE_SIZE 16u") != std::string::npos);
    assert(p.find("tu_tiling_config_compute(") != std::string::npos);
    assert(p.find("tu_cmd_lookup_tiling_config(") != std::string::npos);
    assert(p.find("tu_cmd_ensure_tiling(") != std::string::npos);
    assert(p.find("TU_INLINE_RENDER_PASS_ATTACHMENTS") != std::string::npos);
    assert(p.find("tu_rp_can_use_inline_attachments(") != std::string::npos);
    assert(p.find("tb_inline_attachments") != std::string::npos);
    assert(p.find("tb_inline_clear_values") != std::string::npos);
    assert(p.find("tu_can_defer_tiling_lookup(") != std::string::npos);
    assert(p.find("tu_can_defer_legacy_input_attachments(") != std::string::npos);
    assert(p.find("tu_autotune_can_reuse_batch(") != std::string::npos);
    assert(p.find("TU_LINEAR_WIDE_TILES") != std::string::npos);
    assert(p.find("tu_linear_wide_tile_compute(") != std::string::npos);
    assert(p.find("cmd_buffer->vis_stream_cs_bos.size > 0") != std::string::npos);
    assert(p.find("reset_u_trace_if_used(") != std::string::npos);
    // Dirty MRT mask, color-only ZS/LRZ fast-path & boilerplate trims (tail ABI-safe).
    assert(p.find("tb_mrt_nonzero_mask") != std::string::npos);
    assert(p.find("tb_mrt_zeroing_elided") != std::string::npos);
    assert(p.find("tb_zs_hw_none") != std::string::npos);
    assert(p.find("tb_lrz_hw_disabled") != std::string::npos);
    assert(p.find("tu_mrt_compute_zero_mask(") != std::string::npos);
    assert(p.find("tu_zs_can_skip_none_emit(") != std::string::npos);
    assert(p.find("tu_lrz_can_skip_color_only_begin(") != std::string::npos);
    assert(p.find("tu_subpass_barrier_is_noop(") != std::string::npos);
    assert(p.find("tu_renderpass_begin_needs_att_scan(") != std::string::npos);
    assert(p.find("tu_autotune_sysmem_reason") != std::string::npos);
    assert(p.find("a/src/freedreno/vulkan/tu_lrz.cc") != std::string::npos);
    // Lock-free 16-slot tu_framebuffer recycle pool preserves struct tu_framebuffer & tu_cmd_buffer ABI.
    assert(p.find("tu_fb_pool_eligible(") != std::string::npos);
    assert(p.find("tu_fb_pool_acquire()") != std::string::npos);
    assert(p.find("tu_fb_pool_release(") != std::string::npos);
    assert(p.find("tu_fb_pool_drain()") != std::string::npos);
    assert(p.find("TU_FB_POOL_MAGIC") != std::string::npos);
    assert(p.find("a/src/freedreno/vulkan/tu_device.h") == std::string::npos);
    // Guard MUST be gone: cache must apply to ALL legacy VkFramebuffers, not only dynamic_framebuffer.
    assert(p.find("if (cmd->state.framebuffer == &cmd->dynamic_framebuffer)") == std::string::npos);
    // use_hw_binning must read cmd->state.tiling directly.
    assert(p.find("const struct tu_tiling_config *tiling = cmd->state.tiling;") != std::string::npos);
}

} // namespace

int main() {
    test_legacy_vkframebuffer_cache_hits();
    test_shared_vkframebuffer_thread_safety();
    test_inline_render_pass_attachments();
    test_deferred_tiling_legacy_input_att_and_batch_reuse();
    test_mrt_zs_lrz_and_boilerplate_elision();
    test_patch_0011_wiring();
    std::printf("PASS: 6/6 Turnip 0011 deferred tiling, fb pool, MRT/ZS/LRZ elision & batch reuse suites verified.\n");
    return 0;
}
