// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan verification suite for Turnip Adreno 825 GMEM-vs-SYSMEM NoBin
// policy, scissor-culled effective-tile estimation, render-pass DRAM traffic
// aggregation, and deferred StoreDontCare depth/stencil state transitions.

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>

#include "tu_gmem_policy.h"
#include "tu_a825_tuning.h"

namespace {

static uint32_t brute_force_surviving_tiles(uint32_t tile_w, uint32_t tile_h,
                                            uint32_t tiles_x, uint32_t tiles_y,
                                            uint32_t max_vp,
                                            bool cull_active,
                                            uint32_t cx1, uint32_t cy1,
                                            uint32_t cx2, uint32_t cy2) {
    uint32_t kept = 0;
    for (uint32_t ty = 0; ty < tiles_y; ++ty) {
        for (uint32_t tx = 0; tx < tiles_x; ++tx) {
            if (cull_active) {
                const uint32_t tx_lo = tile_w * tx;
                const uint32_t ty_lo = tile_h * ty;
                const uint32_t tx_hi = (tx_lo + tile_w < max_vp) ? (tx_lo + tile_w) : max_vp;
                const uint32_t ty_hi = (ty_lo + tile_h < max_vp) ? (ty_lo + tile_h) : max_vp;
                if (tx_hi <= cx1 || tx_lo >= cx2 || ty_hi <= cy1 || ty_lo >= cy2) {
                    continue;
                }
            }
            ++kept;
        }
    }
    return kept;
}

static void test_scissor_clamp_and_effective_tiles() {
    constexpr uint32_t kMaxVp = 16384u;
    constexpr uint32_t kFbW = 3504u;
    constexpr uint32_t kFbH = 2190u;

    // Adreno 825 (992 KiB usable GMEM) tile grids for 3504x2190.
    struct Grid {
        uint32_t tw, th, nx, ny;
    };
    const Grid grids[] = {
        {320u, 736u, 11u, 3u},   // BGRA8 (4 B/px): 33 tiles
        {320u, 384u, 11u, 6u},   // RGBA16F (8 B/px): 66 tiles
        {256u, 320u, 14u, 7u},   // RGBA16F + R32F (12 B/px): 98 tiles
        {320u, 192u, 11u, 12u},  // RGBA16F + R32F + D24S8 / 4xMSAA (16 B/px): 132 tiles
    };

    const uint16_t rects[][4] = {
        {0u, 0u, 1u, 1u},
        {319u, 735u, 320u, 736u},
        {319u, 735u, 321u, 737u}, // Straddles 2x2 tile corner -> 4 tiles
        {0u, 0u, 3504u, 2190u},   // Full screen
        {100u, 200u, 300u, 400u}, // Interior dirty rect
        {3400u, 2100u, 3504u, 2190u},
        {1000u, 0u, 2000u, 2190u},
        {0u, 1000u, 3504u, 1100u},
        {320u, 384u, 640u, 768u}, // Exact single tile on 8 B/px grid
    };

    for (const Grid &g : grids) {
        // Unculled returns full tile count.
        assert(tu_gmem_policy_effective_tiles(g.tw, g.th, g.nx, g.ny, false, 0, 0, 0, 0) == g.nx * g.ny);

        for (const auto &r : rects) {
            uint32_t cx1 = 0, cy1 = 0, cx2 = 0, cy2 = 0;
            const bool ok = tu_gmem_policy_clamp_scissor_box(
                0, 0, kFbW, kFbH, kFbW, kFbH, kMaxVp,
                r[0], r[1], r[2], r[3],
                &cx1, &cy1, &cx2, &cy2);
            assert(ok);
            const uint32_t fast = tu_gmem_policy_effective_tiles(
                g.tw, g.th, g.nx, g.ny, true, cx1, cy1, cx2, cy2);
            const uint32_t ref = brute_force_surviving_tiles(
                g.tw, g.th, g.nx, g.ny, kMaxVp, true, cx1, cy1, cx2, cy2);
            assert(fast == ref);
            assert(fast >= 1u && fast <= g.nx * g.ny);
        }
    }

    // Disjoint scissor vs render area must fail clamp cleanly.
    {
        uint32_t cx1 = 99, cy1 = 99, cx2 = 99, cy2 = 99;
        assert(!tu_gmem_policy_clamp_scissor_box(
            500, 500, 200u, 200u, kFbW, kFbH, kMaxVp,
            0u, 0u, 500u, 500u,
            &cx1, &cy1, &cx2, &cy2));
        // Negative render area offset clamps safely to 0.
        assert(tu_gmem_policy_clamp_scissor_box(
            -64, -32, 200u, 100u, kFbW, kFbH, kMaxVp,
            0u, 0u, 1000u, 1000u,
            &cx1, &cy1, &cx2, &cy2));
        assert(cx1 == 0u && cy1 == 0u && cx2 == 136u && cy2 == 68u);
    }

    // Zero / degenerate / overflow guards.
    assert(tu_gmem_policy_effective_tiles(320u, 736u, 0u, 3u, false, 0, 0, 0, 0) == 0u);
    assert(tu_gmem_policy_effective_tiles(320u, 736u, 11u, 0u, false, 0, 0, 0, 0) == 0u);
    assert(tu_gmem_policy_effective_tiles(0u, 736u, 11u, 3u, true, 0, 0, 100, 100) == 33u);
    assert(tu_gmem_policy_effective_tiles(320u, 736u, 100000u, 100000u, false, 0, 0, 0, 0) ==
           std::numeric_limits<uint32_t>::max());
}

static void test_fast_decision_paths() {
    tu_gmem_policy_fast_input in{};
    in.drawcall_count = 1u;
    in.subpass_count = 1u;
    in.attachment_count = 1u;
    in.samples = 1u;
    in.effective_tiles = 33u;
    in.store = true;

    // 1) Trivial 1-color 1-sample LOAD+STORE with <= 1 draw -> fast SYSMEM regardless of HW binning.
    in.load = true;
    in.hw_binning = true;
    assert(tu_gmem_policy_fast_decision(&in) == TU_GMEM_FAST_SYSMEM_LOAD_STORE);
    in.hw_binning = false;
    assert(tu_gmem_policy_fast_decision(&in) == TU_GMEM_FAST_SYSMEM_LOAD_STORE);
    in.drawcall_count = 0u;
    assert(tu_gmem_policy_fast_decision(&in) == TU_GMEM_FAST_SYSMEM_LOAD_STORE);

    // 2) Single-draw overwrite-only (!load && !clear && store) under NoBin with >= 2 tiles -> fast SYSMEM.
    in.drawcall_count = 1u;
    in.load = false;
    in.clear = false;
    in.hw_binning = false;
    in.effective_tiles = 33u;
    assert(tu_gmem_policy_fast_decision(&in) == TU_GMEM_FAST_SYSMEM_NOBIN_OVERWRITE);

    // Single tile or HW binning active -> defer to normal autotune.
    in.effective_tiles = 1u;
    assert(tu_gmem_policy_fast_decision(&in) == TU_GMEM_FAST_DEFER);
    in.effective_tiles = 33u;
    in.hw_binning = true;
    assert(tu_gmem_policy_fast_decision(&in) == TU_GMEM_FAST_DEFER);
    in.hw_binning = false;

    // 3) Clear+Store must NOT trigger overwrite fast-path (GMEM clear avoids DRAM clear write).
    in.clear = true;
    assert(tu_gmem_policy_fast_decision(&in) == TU_GMEM_FAST_DEFER);
    in.clear = false;

    // 4) Safety guards must ALWAYS defer.
    in.load = true;
    {
        auto t = in; t.prefer_gmem = true;
        assert(tu_gmem_policy_fast_decision(&t) == TU_GMEM_FAST_DEFER);
    }
    {
        auto t = in; t.preempt_optimize = true;
        assert(tu_gmem_policy_fast_decision(&t) == TU_GMEM_FAST_DEFER);
    }
    {
        auto t = in; t.has_fdm = true;
        assert(tu_gmem_policy_fast_decision(&t) == TU_GMEM_FAST_DEFER);
    }
    {
        auto t = in; t.sysmem_single_prim_mode = true;
        assert(tu_gmem_policy_fast_decision(&t) == TU_GMEM_FAST_DEFER);
    }
    {
        auto t = in; t.has_transient_unbacked = true;
        assert(tu_gmem_policy_fast_decision(&t) == TU_GMEM_FAST_DEFER);
    }
    {
        auto t = in; t.samples = 4u;
        assert(tu_gmem_policy_fast_decision(&t) == TU_GMEM_FAST_DEFER);
    }
    {
        auto t = in; t.will_be_resolved = true;
        assert(tu_gmem_policy_fast_decision(&t) == TU_GMEM_FAST_DEFER);
    }
    {
        auto t = in; t.is_depth_stencil = true;
        assert(tu_gmem_policy_fast_decision(&t) == TU_GMEM_FAST_DEFER);
    }
    {
        auto t = in; t.attachment_count = 2u;
        assert(tu_gmem_policy_fast_decision(&t) == TU_GMEM_FAST_DEFER);
    }
    {
        auto t = in; t.subpass_count = 2u;
        assert(tu_gmem_policy_fast_decision(&t) == TU_GMEM_FAST_DEFER);
    }
    {
        auto t = in; t.drawcall_count = 2u;
        assert(tu_gmem_policy_fast_decision(&t) == TU_GMEM_FAST_DEFER);
    }
    assert(tu_gmem_policy_fast_decision(nullptr) == TU_GMEM_FAST_DEFER);
}

static void test_nobin_bandwidth_policy_workloads() {
    constexpr uint64_t kFullPx = 3504ULL * 2190ULL; // 7,673,760 px

    // 1) Control Center BGRA8 Load+Store composite (33 tiles, 20 draws, 1.2x overdraw) -> SYSMEM.
    {
        tu_gmem_policy_bw_input bw{};
        bw.pass_pixel_count = kFullPx;
        bw.gmem_bw_per_pixel = 8u;   // Load (4) + Store (4)
        bw.sysmem_bw_per_pixel = 0u;
        bw.total_draw_call_bw = (kFullPx * 4u * 12u) / 10u; // ~36.8 MB
        bw.effective_tiles = 33u;
        bw.drawcall_count = 20u;
        bw.hw_binning = false;
        bool tipped = false;
        assert(tu_gmem_policy_bandwidth_select_sysmem(&bw, &tipped) == true);
        assert(!tipped); // Upstream already chose SYSMEM here.
    }

    // 2) Control Center BGRA8 heavy overdraw (33 tiles, Clear+Store, 40 draws, 3.5x overdraw) -> GMEM.
    {
        tu_gmem_policy_bw_input bw{};
        bw.pass_pixel_count = kFullPx;
        bw.gmem_bw_per_pixel = 4u;   // Store only (clear is in SRAM)
        bw.sysmem_bw_per_pixel = 4u; // Clear in SYSMEM
        bw.total_draw_call_bw = (kFullPx * 4u * 35u) / 10u; // ~107.4 MB
        bw.effective_tiles = 33u;
        bw.drawcall_count = 40u;
        bw.hw_binning = false;
        bool tipped = false;
        assert(tu_gmem_policy_bandwidth_select_sysmem(&bw, &tipped) == false);
        assert(!tipped);
    }

    // 3) Razor-thin RGBA16F UI quad pass (66 tiles, DontCare+Store, 100 draws, 1.25x overdraw):
    //    HW binning picks GMEM, whereas NoBin tile-reexecution penalty (6.8 MB) flips to SYSMEM!
    {
        tu_gmem_policy_bw_input bw{};
        bw.pass_pixel_count = kFullPx;
        bw.gmem_bw_per_pixel = 8u;   // RGBA16F store only
        bw.sysmem_bw_per_pixel = 0u;
        bw.total_draw_call_bw = (kFullPx * 8u * 125u) / 100u; // ~76.7 MB
        bw.effective_tiles = 66u;
        bw.drawcall_count = 100u;

        bw.hw_binning = true;
        bool tipped_hw = true;
        assert(tu_gmem_policy_bandwidth_select_sysmem(&bw, &tipped_hw) == false);
        assert(!tipped_hw);

        bw.hw_binning = false;
        bool tipped_nobin = false;
        assert(tu_gmem_policy_bandwidth_select_sysmem(&bw, &tipped_nobin) == true);
        assert(tipped_nobin);

        // If scissor-tile culling reduced surviving tiles to 1, NoBin penalty drops to 0 -> stays GMEM!
        bw.effective_tiles = 1u;
        bool tipped_culled = true;
        assert(tu_gmem_policy_bandwidth_select_sysmem(&bw, &tipped_culled) == false);
        assert(!tipped_culled);
    }

    // 4) 4x MSAA BGRA8 resolve with StoreDontCare on MSAA source (132 tiles, 100 draws) -> GMEM!
    //    SYSMEM resolve pays 16+4=20 B/px (~153.5 MB) + draw BW; GMEM pays 4 B/px (~30.7 MB) + ~13.5 MB NoBin penalty.
    {
        tu_gmem_policy_bw_input bw{};
        bw.pass_pixel_count = kFullPx;
        bw.gmem_bw_per_pixel = 4u;    // Only resolved target stored!
        bw.sysmem_bw_per_pixel = 20u; // MSAA read (16) + resolved write (4)
        bw.total_draw_call_bw = kFullPx * 16u; // 1x MSAA draw write (~122.8 MB)
        bw.effective_tiles = 132u;
        bw.drawcall_count = 100u;
        bw.hw_binning = false;
        bool tipped = true;
        assert(tu_gmem_policy_bandwidth_select_sysmem(&bw, &tipped) == false);
        assert(!tipped);
    }

    // 5) Overflow / saturation safety under extreme inputs (zero UB under UBSan).
    {
        assert(tu_gmem_policy_nobin_penalty_bytes(true, 132u, 500u) == 0u);
        assert(tu_gmem_policy_nobin_penalty_bytes(false, 1u, 500u) == 0u);
        assert(tu_gmem_policy_nobin_penalty_bytes(false, 33u, 10u) ==
               33ULL * TU_GMEM_POLICY_NOBIN_TILE_SETUP_BYTES +
               32ULL * 10ULL * TU_GMEM_POLICY_NOBIN_TILE_DRAW_BYTES);
        assert(tu_gmem_policy_nobin_penalty_bytes(false, UINT32_MAX, UINT32_MAX) > 0u);

        tu_gmem_policy_bw_input huge{};
        huge.pass_pixel_count = UINT64_MAX;
        huge.total_draw_call_bw = UINT64_MAX;
        huge.gmem_bw_per_pixel = 64u;
        huge.sysmem_bw_per_pixel = 64u;
        huge.effective_tiles = UINT32_MAX;
        huge.drawcall_count = UINT32_MAX;
        huge.hw_binning = false;
        bool tipped = false;
        (void)tu_gmem_policy_bandwidth_select_sysmem(&huge, &tipped);
    }
}

static void test_render_pass_dram_estimator() {
    constexpr uint64_t kFullPx = 3504ULL * 2190ULL; // 7,673,760 px

    // Full-screen GMEM Load+Store BGRA8 = 2 * 30,695,040 = 61,390,080 B.
    tu_gmem_policy_cost_input ci{};
    ci.pass_pixel_count = kFullPx;
    ci.gmem_bw_per_pixel = 8u;
    ci.sysmem_bw_per_pixel = 0u;
    ci.stored_cpp_sum = 4u;
    ci.total_tiles = 33u;
    ci.effective_tiles = 33u;
    ci.drawcall_count = 10u;
    ci.sysmem = false;
    assert(tu_gmem_policy_estimate_pass_dram_bytes(&ci) == kFullPx * 8ULL);

    // After StoreDontCare demotion (store=false, load=true -> gmem_bw_per_pixel=4): halved!
    ci.gmem_bw_per_pixel = 4u;
    assert(tu_gmem_policy_estimate_pass_dram_bytes(&ci) == kFullPx * 4ULL);

    // Scissor-culled dirty rect surviving 1 of 33 tiles scales GMEM DRAM traffic linearly.
    ci.effective_tiles = 1u;
    assert(tu_gmem_policy_estimate_pass_dram_bytes(&ci) == (kFullPx / 33ULL) * 4ULL);

    // Memoryless/transient attachment in GMEM (gmem_bw_per_pixel = 0) -> 0 DRAM bytes.
    ci.gmem_bw_per_pixel = 0u;
    ci.effective_tiles = 33u;
    assert(tu_gmem_policy_estimate_pass_dram_bytes(&ci) == 0ULL);

    // SYSMEM Clear+Draw -> clear (4 B/px) + 1x draw write (4 B/px) = 8 B/px.
    ci.sysmem = true;
    ci.sysmem_bw_per_pixel = 4u;
    ci.stored_cpp_sum = 4u;
    ci.drawcall_count = 5u;
    assert(tu_gmem_policy_estimate_pass_dram_bytes(&ci) == kFullPx * 8ULL);

    // SYSMEM Clear-only (0 draws) -> clear only (4 B/px).
    ci.drawcall_count = 0u;
    assert(tu_gmem_policy_estimate_pass_dram_bytes(&ci) == kFullPx * 4ULL);

    // Zero pixels and overflow saturation.
    ci.pass_pixel_count = 0u;
    assert(tu_gmem_policy_estimate_pass_dram_bytes(&ci) == 0ULL);
    ci.pass_pixel_count = UINT64_MAX;
    ci.drawcall_count = 1u;
    assert(tu_gmem_policy_estimate_pass_dram_bytes(&ci) == UINT64_MAX);
    ci.sysmem = false;
    ci.gmem_bw_per_pixel = 16u;
    ci.total_tiles = 33u;
    ci.effective_tiles = 11u;
    assert(tu_gmem_policy_estimate_pass_dram_bytes(&ci) == UINT64_MAX);
}

static void test_deferred_ds_store_dontcare_rules() {
    // 1) Packed D24S8: must NEVER drop store if any used component still needs storing.
    {
        tu_ds_dontcare_state st{true, false};
        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_D24_S8, true, true, true, false, &st) == 0u);
        assert(st.store == true);

        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_D24_S8, true, true, false, true, &st) == 0u);
        assert(st.store == true);

        // Both used and both DontCare -> clears store.
        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_D24_S8, true, true, true, true, &st) == 1u);
        assert(st.store == false);

        // Idempotent when already cleared.
        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_D24_S8, true, true, true, true, &st) == 0u);

        // Only depth used + depth DontCare -> safe to clear even when stencil_dontcare == false.
        st = {true, false};
        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_D24_S8, true, false, true, false, &st) == 1u);
        assert(st.store == false);

        // Only stencil used + stencil DontCare -> safe to clear even when depth_dontcare == false.
        st = {true, false};
        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_D24_S8, false, true, false, true, &st) == 1u);
        assert(st.store == false);
    }

    // 2) Separate D32S8: depth and stencil store flags clear independently.
    {
        tu_ds_dontcare_state st{true, true};
        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_D32_S8, true, true, true, false, &st) == 1u);
        assert(st.store == false && st.store_stencil == true);

        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_D32_S8, true, true, false, true, &st) == 1u);
        assert(st.store == false && st.store_stencil == false);

        st = {true, true};
        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_D32_S8, true, true, true, true, &st) == 2u);
        assert(st.store == false && st.store_stencil == false);
    }

    // 3) Stencil-only S8: ignores depth_dontcare, honors stencil_dontcare.
    {
        tu_ds_dontcare_state st{true, false};
        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_S8, false, true, true, false, &st) == 0u);
        assert(st.store == true);
        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_S8, false, true, false, true, &st) == 1u);
        assert(st.store == false);
    }

    // 4) Depth-only (D16/D32F): ignores stencil_dontcare, honors depth_dontcare.
    {
        tu_ds_dontcare_state st{true, false};
        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_DEPTH_ONLY, true, false, false, true, &st) == 0u);
        assert(st.store == true);
        assert(tu_gmem_policy_eval_ds_dontcare(TU_DS_FMT_DEPTH_ONLY, true, false, true, false, &st) == 1u);
        assert(st.store == false);
    }
}

static void test_a825_shader_tuning_and_uuid_salt() {
    // Disabled (fp16_relax == false) preserves exact upstream A825 behavior and salt == 0.
    const tu_a825_shader_tuning off = tu_a825_resolve_shader_tuning(false);
    assert(!off.fp16_relax && off.denorm_preserve_f16 && !off.denorm_ftz_f16);
    assert(!off.vec_frag_out_fp16);
    assert(off.cache_uuid_salt == 0u);

    // Enabled (fp16_relax == true) advertises FTZ instead of denorm-preserve for FP16,
    // enables vector fragment-output FP16 lowering, and bumps cache_uuid_salt to 3
    // (distinct from both upstream 0 and earlier 1 so warm shader caches never collide).
    const tu_a825_shader_tuning on = tu_a825_resolve_shader_tuning(true);
    assert(on.fp16_relax && !on.denorm_preserve_f16 && on.denorm_ftz_f16);
    assert(on.vec_frag_out_fp16);
    assert(on.cache_uuid_salt == (TU_A825_TUNING_FP16_RELAX | TU_A825_TUNING_VEC_FRAG_OUT_FP16));
    assert(on.cache_uuid_salt == 3u);
    assert(on.cache_uuid_salt != off.cache_uuid_salt);
    assert(on.cache_uuid_salt != 1u);
}

static uint32_t f32_to_bits(float v) {
    uint32_t u = 0;
    std::memcpy(&u, &v, sizeof(u));
    return u;
}

static void test_a825_f32_exact_finite_fp16() {
    // Exact signed zeros.
    assert(tu_a825_f32_bits_is_exact_finite_fp16(0x00000000u)); // +0.0f
    assert(tu_a825_f32_bits_is_exact_finite_fp16(0x80000000u)); // -0.0f

    // Common shader constants.
    assert(tu_a825_f32_bits_is_exact_finite_fp16(f32_to_bits(1.0f)));
    assert(tu_a825_f32_bits_is_exact_finite_fp16(f32_to_bits(-1.0f)));
    assert(tu_a825_f32_bits_is_exact_finite_fp16(f32_to_bits(0.5f)));
    assert(tu_a825_f32_bits_is_exact_finite_fp16(f32_to_bits(0.25f)));
    assert(tu_a825_f32_bits_is_exact_finite_fp16(f32_to_bits(255.0f)));
    assert(tu_a825_f32_bits_is_exact_finite_fp16(f32_to_bits(65504.0f)));
    assert(tu_a825_f32_bits_is_exact_finite_fp16(f32_to_bits(-65504.0f)));

    // Exhaustive check across all 61,440 normal finite IEEE-754 binary16 values:
    // every widened value must pass, and any non-zero discarded low mantissa bit must fail.
    for (uint32_t sign = 0u; sign <= 1u; ++sign) {
        for (uint32_t f16_exp = 1u; f16_exp <= 30u; ++f16_exp) {
            const uint32_t f32_exp = f16_exp + 112u; // [113..142] -> [-14..15]
            for (uint32_t f16_mant = 0u; f16_mant < 1024u; ++f16_mant) {
                const uint32_t bits = (sign << 31) | (f32_exp << 23) | (f16_mant << 13);
                assert(tu_a825_f32_bits_is_exact_finite_fp16(bits));
                assert(!tu_a825_f32_bits_is_exact_finite_fp16(bits | 0x1000u));
                assert(!tu_a825_f32_bits_is_exact_finite_fp16(bits | 0x0001u));
            }
        }
    }

    // Must reject Inf, NaN, binary32 subnormals, binary16 subnormals, overflow, and inexact floats.
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(0x7F800000u)); // +Inf
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(0xFF800000u)); // -Inf
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(0x7FC00000u)); // qNaN
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(0x7F800001u)); // sNaN
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(0x00000001u)); // f32 min subnormal
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(0x007FFFFFu)); // f32 max subnormal
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(112u << 23));  // 2^-15 (fp16 subnormal)
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(103u << 23));  // 2^-24 (fp16 min subnormal)
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(f32_to_bits(65536.0f)));
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(f32_to_bits(1.0e20f)));
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(f32_to_bits(0.1f)));
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(f32_to_bits(1.0f / 3.0f)));
    assert(!tu_a825_f32_bits_is_exact_finite_fp16(f32_to_bits(1.0f / 255.0f)));
}

static void test_a825_vec_frag_out_eligibility() {
    tu_vec_frag_out_input base{};
    base.is_fragment = true;
    base.is_color_result = true;
    base.is_float32_src = true;
    base.already_mediump = false;
    base.dual_source_blend = false;
    base.unique_driver_loc = true;
    base.component_offset = 0u;
    base.num_components = 4u;
    base.write_mask = 0xFu;
    base.comp[0] = TU_VEC_FRAG_OUT_COMP_F2F32_FROM_16;
    base.comp[1] = TU_VEC_FRAG_OUT_COMP_F2F32_FROM_16;
    base.comp[2] = TU_VEC_FRAG_OUT_COMP_F2F32_FROM_16;
    base.comp[3] = TU_VEC_FRAG_OUT_COMP_F2F32_FROM_16;

    // Positive cases: full vec4 half4, RGB half3 + exact alpha 1.0, vec2/vec3, RGB write with undef alpha.
    assert(tu_a825_vec_frag_out_eligible(&base));
    {
        auto t = base;
        t.comp[3] = TU_VEC_FRAG_OUT_COMP_EXACT_FP16_CONST;
        assert(tu_a825_vec_frag_out_eligible(&t));
    }
    {
        auto t = base;
        t.num_components = 2u;
        t.write_mask = 0x3u;
        assert(tu_a825_vec_frag_out_eligible(&t));
    }
    {
        auto t = base;
        t.num_components = 3u;
        t.write_mask = 0x7u;
        t.comp[2] = TU_VEC_FRAG_OUT_COMP_EXACT_FP16_CONST;
        assert(tu_a825_vec_frag_out_eligible(&t));
    }
    {
        auto t = base;
        t.write_mask = 0x7u;
        t.comp[3] = TU_VEC_FRAG_OUT_COMP_UNDEF;
        assert(tu_a825_vec_frag_out_eligible(&t));
    }

    // Safety gates: every invalid/unsupported condition must fail closed.
    assert(!tu_a825_vec_frag_out_eligible(nullptr));
    { auto t = base; t.is_fragment = false; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.is_color_result = false; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.is_float32_src = false; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.already_mediump = true; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.dual_source_blend = true; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.unique_driver_loc = false; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.component_offset = 1u; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.num_components = 1u; t.write_mask = 1u; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.num_components = 0u; t.write_mask = 0u; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.num_components = 5u; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.write_mask = 0u; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.num_components = 3u; t.write_mask = 0xFu; assert(!tu_a825_vec_frag_out_eligible(&t)); }

    // All-const output with zero f2f32 components stays untouched.
    {
        auto t = base;
        for (int i = 0; i < 4; ++i) t.comp[i] = TU_VEC_FRAG_OUT_COMP_EXACT_FP16_CONST;
        assert(!tu_a825_vec_frag_out_eligible(&t));
    }
    // Any live OTHER or UNDEF component must reject; unwritten OTHER also rejected conservatively.
    { auto t = base; t.comp[2] = TU_VEC_FRAG_OUT_COMP_OTHER; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.comp[3] = TU_VEC_FRAG_OUT_COMP_UNDEF; assert(!tu_a825_vec_frag_out_eligible(&t)); }
    { auto t = base; t.write_mask = 0x7u; t.comp[3] = TU_VEC_FRAG_OUT_COMP_OTHER; assert(!tu_a825_vec_frag_out_eligible(&t)); }
}

static void test_a825_bo_cache_policy() {
    // Compositor defaults: 256 MiB / 5s under GMEM-NoBin/hybrid/default, 192 MiB / 3s under tum=s; no 32M miss purge.
    const tu_bo_cache_policy comp_n = tu_a825_resolve_bo_cache_policy(true, 'n', false, 0u);
    assert(comp_n.max_bytes == (256ULL << 20) && comp_n.ttl_s == 5u && !comp_n.purge_large_on_32m_miss);

    const tu_bo_cache_policy comp_m = tu_a825_resolve_bo_cache_policy(true, 'm', false, 0u);
    assert(comp_m.max_bytes == (256ULL << 20) && comp_m.ttl_s == 5u && !comp_m.purge_large_on_32m_miss);

    const tu_bo_cache_policy comp_s = tu_a825_resolve_bo_cache_policy(true, 's', false, 0u);
    assert(comp_s.max_bytes == (192ULL << 20) && comp_s.ttl_s == 3u && !comp_s.purge_large_on_32m_miss);

    // Non-compositor client default: 24 MiB / 1s, retains >=4 MiB miss purge.
    const tu_bo_cache_policy cli = tu_a825_resolve_bo_cache_policy(false, 'n', false, 0u);
    assert(cli.max_bytes == (24ULL << 20) && cli.ttl_s == 1u && cli.purge_large_on_32m_miss);

    // Tight compositor cap override (<= 96 MiB) uses 1s TTL + >=4 MiB miss purge.
    const tu_bo_cache_policy tight = tu_a825_resolve_bo_cache_policy(true, 'n', true, 96u);
    assert(tight.max_bytes == (96ULL << 20) && tight.ttl_s == 1u && tight.purge_large_on_32m_miss);

    // Env override clamps safely at 4096 MiB.
    const tu_bo_cache_policy env_ov = tu_a825_resolve_bo_cache_policy(true, 'n', true, 5000u);
    assert(env_ov.max_bytes == (4096ULL << 20) && env_ov.ttl_s == 5u && !env_ov.purge_large_on_32m_miss);

    // Zero cap disables caching cleanly.
    const tu_bo_cache_policy zero = tu_a825_resolve_bo_cache_policy(true, 'n', true, 0u);
    assert(zero.max_bytes == 0u && zero.ttl_s == 1u && zero.purge_large_on_32m_miss);
}

static void test_a825_avoid_ccu_layout_clamp_and_tiling_reuse() {
    constexpr uint32_t kKiB = 1024u;

    // Adreno 825 (Gen8.6.0, 2432 KiB GMEM, 4 CCUs):
    // Depth CCU occupies [992, 1504) KiB below Color CCU [1504, 2016) KiB, so
    // usable_gmem_size_gmem (992 KiB) < color_ccu_offset (1504 KiB).
    // AVOID_CCU must clamp to 992 KiB so attachments never alias active Depth CCU.
    const uint32_t a825_full = tu_gmem_policy_layout_gmem_size(true, 992u * kKiB, 1504u * kKiB);
    const uint32_t a825_avoid = tu_gmem_policy_layout_gmem_size(false, 992u * kKiB, 1504u * kKiB);
    assert(a825_full == 992u * kKiB);
    assert(a825_avoid == 992u * kKiB);
    assert(a825_avoid <= 992u * kKiB && a825_avoid <= 1504u * kKiB);

    // Adreno 750 / 650 (color_ccu_offset < usable_gmem_size_gmem): unchanged upstream behavior.
    assert(tu_gmem_policy_layout_gmem_size(true, 2112u * kKiB, 2016u * kKiB) == 2112u * kKiB);
    assert(tu_gmem_policy_layout_gmem_size(false, 2112u * kKiB, 2016u * kKiB) == 2016u * kKiB);
    assert(tu_gmem_policy_layout_gmem_size(true, 1024u * kKiB, 896u * kKiB) == 1024u * kKiB);
    assert(tu_gmem_policy_layout_gmem_size(false, 1024u * kKiB, 896u * kKiB) == 896u * kKiB);

    // Equal and zero edge cases.
    assert(tu_gmem_policy_layout_gmem_size(false, 512u * kKiB, 512u * kKiB) == 512u * kKiB);
    assert(tu_gmem_policy_layout_gmem_size(false, 0u, 1504u * kKiB) == 0u);
    assert(tu_gmem_policy_layout_gmem_size(false, 992u * kKiB, 0u) == 0u);

    // O(1) AVOID_CCU tiling reuse: only when building AVOID_CCU and budgets match exactly.
    assert(!tu_gmem_policy_can_reuse_full_tiling(false, 253952u, 253952u));
    assert(tu_gmem_policy_can_reuse_full_tiling(true, 253952u, 253952u));
    assert(tu_gmem_policy_can_reuse_full_tiling(true, 0u, 0u));
    assert(!tu_gmem_policy_can_reuse_full_tiling(false, 0u, 0u));
    assert(!tu_gmem_policy_can_reuse_full_tiling(true, 540672u, 516096u));
    assert(!tu_gmem_policy_can_reuse_full_tiling(true, 253952u, 385024u));
}

struct MockRetireRing {
    uint32_t fences[128] = {};
    uint32_t count = 0u;
    uint32_t gpu_fence = 0u;
    uint32_t poll_calls = 0u;
    uint32_t reaped_total = 0u;

    uint32_t reap_locked() {
        uint32_t completed_fence = 0u, pending_fence = 0u;
        bool have_completed = false, have_pending = false;
        uint32_t kept = 0u;
        uint32_t reaped_here = 0u;
        for (uint32_t i = 0u; i < count; ++i) {
            const uint32_t f = fences[i];
            bool ready = true;
            if (f != 0u) {
                if (have_pending && tu_gmem_policy_fence_reached(f, pending_fence)) {
                    ready = false;
                } else if (have_completed && tu_gmem_policy_fence_reached(completed_fence, f)) {
                    ready = true;
                } else {
                    ++poll_calls;
                    const bool done = (gpu_fence != 0u) && tu_gmem_policy_fence_reached(gpu_fence, f);
                    if (!done) {
                        ready = false;
                        if (!have_pending || tu_gmem_policy_fence_reached(pending_fence, f)) {
                            have_pending = true;
                            pending_fence = f;
                        }
                    } else {
                        if (!have_completed || tu_gmem_policy_fence_reached(f, completed_fence)) {
                            have_completed = true;
                            completed_fence = f;
                        }
                    }
                }
            }
            if (ready) {
                ++reaped_here;
                ++reaped_total;
            } else {
                fences[kept++] = f;
            }
        }
        count = kept;
        return reaped_here;
    }

    void bo_finish(uint32_t last_fence) {
        if (count > 0u)
            reap_locked();
        assert(count < 128u);
        fences[count++] = last_fence;
        if (last_fence == 0u)
            reap_locked();
    }
};

static void test_darwin_fifo_fence_monotonic_reap() {
    // 1) Direct modular 32-bit comparison tests including wraparound and half-space limits.
    const uint32_t self_vals[] = {0u, 1u, 42u, 0x7FFFFFFFu, 0x80000000u, 0xFFFFFFFEu, 0xFFFFFFFFu};
    for (uint32_t v : self_vals) {
        assert(tu_gmem_policy_fence_reached(v, v));
    }
    assert(tu_gmem_policy_fence_reached(10u, 9u));
    assert(!tu_gmem_policy_fence_reached(9u, 10u));
    assert(tu_gmem_policy_fence_reached(0x7FFFFFFFu, 0u));
    assert(!tu_gmem_policy_fence_reached(0x80000000u, 0u));
    assert(!tu_gmem_policy_fence_reached(0x80000001u, 0u));
    assert(!tu_gmem_policy_fence_reached(0xFFFFFFFFu, 0u));

    // 32-bit wraparound: 0xFFFFFFFE -> 0xFFFFFFFF -> 1 -> 2.
    assert(tu_gmem_policy_fence_reached(0xFFFFFFFFu, 0xFFFFFFFEu));
    assert(!tu_gmem_policy_fence_reached(0xFFFFFFFEu, 0xFFFFFFFFu));
    assert(tu_gmem_policy_fence_reached(1u, 0xFFFFFFFFu));
    assert(tu_gmem_policy_fence_reached(1u, 0xFFFFFFFEu));
    assert(!tu_gmem_policy_fence_reached(0xFFFFFFFFu, 1u));
    assert(!tu_gmem_policy_fence_reached(0xFFFFFFFEu, 1u));
    assert(tu_gmem_policy_fence_reached(2u, 0xFFFFFFFEu));
    assert(tu_gmem_policy_fence_reached(2u, 1u));
    assert(!tu_gmem_policy_fence_reached(2u, 3u));

    // 2) Strictly ascending FIFO ring with partial completion:
    //    [10, 10, 11, 12, 13, 14, 15, 16] at gpu_fence=11 -> reaps 3, keeps 5, only 3 polls (10, 11, 12).
    {
        MockRetireRing r{};
        const uint32_t seq[] = {10u, 10u, 11u, 12u, 13u, 14u, 15u, 16u};
        for (uint32_t f : seq) r.fences[r.count++] = f;
        r.gpu_fence = 11u;
        assert(r.reap_locked() == 3u);
        assert(r.count == 5u);
        assert(r.fences[0] == 12u && r.fences[4] == 16u);
        assert(r.poll_calls == 3u);
    }

    // 3) All 64 entries in flight across distinct fences: monotonic pruning stops polling after 1st miss!
    {
        MockRetireRing r{};
        for (uint32_t i = 0u; i < 64u; ++i) r.fences[r.count++] = 100u + i;
        r.gpu_fence = 99u;
        assert(r.reap_locked() == 0u);
        assert(r.count == 64u);
        assert(r.poll_calls == 1u);
    }

    // 4) Out-of-order fences + fence==0: tightens both oldest-pending and newest-completed bounds
    //    without any premature release.
    {
        MockRetireRing r{};
        const uint32_t seq[] = {55u, 52u, 50u, 58u, 49u, 51u, 53u, 48u, 0u};
        for (uint32_t f : seq) r.fences[r.count++] = f;
        r.gpu_fence = 50u;
        assert(r.reap_locked() == 4u); // 50, 49, 48, 0
        assert(r.count == 5u);
        const uint32_t expected_kept[] = {55u, 52u, 58u, 51u, 53u};
        for (uint32_t i = 0u; i < 5u; ++i) assert(r.fences[i] == expected_kept[i]);
        // Polled: 55 (pending=55), 52 (pending=52), 50 (completed=50), 51 (pending=51).
        // Pruned: 58 (>=52), 49 (<=50), 53 (>=51), 48 (<=50), 0 (no-fence).
        assert(r.poll_calls == 4u);
    }

    // 5) 32-bit wraparound sweep sequence.
    {
        MockRetireRing r{};
        const uint32_t seq[] = {0xFFFFFFFDu, 0xFFFFFFFEu, 0xFFFFFFFFu, 1u, 2u, 3u};
        for (uint32_t f : seq) r.fences[r.count++] = f;
        r.gpu_fence = 0xFFFFFFFFu;
        assert(r.reap_locked() == 3u);
        assert(r.count == 3u);
        assert(r.fences[0] == 1u && r.fences[1] == 2u && r.fences[2] == 3u);
        assert(r.poll_calls == 4u); // 0xFFFFFFFD, 0xFFFFFFFE, 0xFFFFFFFF, 1 (2 & 3 pruned)

        r.poll_calls = 0u;
        r.gpu_fence = 2u;
        assert(r.reap_locked() == 2u);
        assert(r.count == 1u && r.fences[0] == 3u);
        assert(r.poll_calls == 3u);
    }

    // 6) Single-reap darwin_bo_finish invariants:
    //    - fence == 0 reaps immediately with 0 polls.
    //    - 32 in-flight frees at fence 200 issue 0 polls for #0 and 1 poll each for #1..#31 (31 total vs 64).
    {
        MockRetireRing r{};
        r.gpu_fence = 199u;
        r.bo_finish(0u);
        assert(r.count == 0u && r.reaped_total == 1u && r.poll_calls == 0u);

        for (uint32_t i = 0u; i < 32u; ++i) {
            r.bo_finish(200u);
        }
        assert(r.count == 32u);
        assert(r.poll_calls == 31u);

        // Once GPU reaches 200, next finish reaps all 32 previous BOs in 1 poll and queues the new BO.
        r.poll_calls = 0u;
        r.gpu_fence = 200u;
        r.bo_finish(201u);
        assert(r.count == 1u && r.fences[0] == 201u);
        assert(r.reaped_total == 33u);
        assert(r.poll_calls == 1u);
    }
}

} // namespace

int main() {
    test_scissor_clamp_and_effective_tiles();
    test_fast_decision_paths();
    test_nobin_bandwidth_policy_workloads();
    test_render_pass_dram_estimator();
    test_deferred_ds_store_dontcare_rules();
    test_a825_shader_tuning_and_uuid_salt();
    test_a825_f32_exact_finite_fp16();
    test_a825_vec_frag_out_eligibility();
    test_a825_bo_cache_policy();
    test_a825_avoid_ccu_layout_clamp_and_tiling_reuse();
    test_darwin_fifo_fence_monotonic_reap();
    std::printf("PASS: 11/11 Turnip Adreno 825 GMEM NoBin policy, CCU/reap, FP16/vec-frag-out/BO tuning & StoreDontCare ASan+UBSan suites verified.\n");
    return 0;
}
