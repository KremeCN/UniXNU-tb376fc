// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan verification suite for Turnip Adreno 825 exact-height linear
// RT layout policy (0009), large no-load small-RP autotune gating (0010), and
// AdrenoMetal bandwidth/exact-height wiring (0021).

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

#include "tu_autotune_small_rp_policy.h"
#include "tu_gmem_policy.h"
#include "tu_exact_height_linear.h"

namespace {

static std::string read_file_all(const char *path) {
    std::ifstream ifs(path);
    assert(ifs.good() && "failed to open expected repository file");
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

static tu_exact_height_image_input make_valid_3504x2190_rt_input() {
    tu_exact_height_image_input in{};
    in.env_enabled = true;
    in.env_rt_enabled = true;
    in.has_plane_layouts = true;
    in.is_drm_mod_linear = true;
    in.is_tile_linear = true;
    in.ubwc_enabled = false;
    in.is_host_external = true;
    in.format_ok = true;
    in.is_2d = true;
    in.mip_levels = 1u;
    in.array_layers = 1u;
    in.depth = 1u;
    in.samples = 1u;
    in.plane_count = 1u;
    in.is_depth_stencil = false;
    in.block_width = 1u;
    in.block_height = 1u;
    in.height0 = 2190u; // 2190 % 4 == 2 -> native TB376FC panel height
    in.has_sampled_usage = true;
    in.has_rt_usage = true;
    in.has_disallowed_usage = false;
    in.has_disallowed_create_flags = false;
    return in;
}

static tu_autotune_small_rp_input make_valid_3504x2190_39b_input() {
    tu_autotune_small_rp_input in{};
    in.relax_enabled = true;
    in.tune_small_flag = false;
    in.seen_latency_spike = false;
    in.is_bandwidth_algo = true;
    in.is_profiled_algo = false;
    in.drawcall_count = 4u;
    in.subpass_count = 1u;
    in.attachment_count = 1u;
    in.samples = 1u;
    in.is_depth_stencil = false;
    in.load = false;
    in.store = true;
    in.will_be_resolved = false;
    in.is_linear_non_ubwc = false;
    in.pass_pixel_count = 3504ull * 2190ull;
    return in;
}

static void test_env_parsers() {
    assert(tu_exact_height_parse_env_default_on(nullptr));
    assert(tu_exact_height_parse_env_default_on(""));
    assert(tu_exact_height_parse_env_default_on("1"));
    assert(tu_exact_height_parse_env_default_on("00"));
    assert(!tu_exact_height_parse_env_default_on("0"));

    assert(!tu_exact_height_parse_env_default_off(nullptr));
    assert(!tu_exact_height_parse_env_default_off(""));
    assert(!tu_exact_height_parse_env_default_off("0"));
    assert(!tu_exact_height_parse_env_default_off("10"));
    assert(tu_exact_height_parse_env_default_off("1"));

    assert(tu_autotune_small_rp_parse_env_default_on(nullptr));
    assert(tu_autotune_small_rp_parse_env_default_on("1"));
    assert(!tu_autotune_small_rp_parse_env_default_on("0"));
}

static void test_exact_height_eligibility_matrix() {
    assert(!tu_exact_height_linear_eligible(nullptr));

    // Native 3504x2190 RT (height % 4 == 2) + height % 4 == 1 and 3 all qualify.
    const tu_exact_height_image_input base = make_valid_3504x2190_rt_input();
    assert(tu_exact_height_linear_eligible(&base));

    {
        auto h1 = base;
        h1.height0 = 1097u; // 1097 % 4 == 1
        assert(tu_exact_height_linear_eligible(&h1));
        h1.height0 = 1095u; // 1095 % 4 == 3
        assert(tu_exact_height_linear_eligible(&h1));
    }

    // RT-only (no SAMPLED bit) passes when env_rt_enabled == true, rejected when false.
    {
        auto rt_only = base;
        rt_only.has_sampled_usage = false;
        rt_only.has_rt_usage = true;
        assert(tu_exact_height_linear_eligible(&rt_only));
        rt_only.env_rt_enabled = false;
        assert(!tu_exact_height_linear_eligible(&rt_only));
    }

    // Sampled-only passes even when env_rt_enabled == false.
    {
        auto sampled_only = base;
        sampled_only.env_rt_enabled = false;
        sampled_only.has_sampled_usage = true;
        sampled_only.has_rt_usage = false;
        assert(tu_exact_height_linear_eligible(&sampled_only));
    }

    // Single-field negative checks covering every safety invariant.
    { auto x = base; x.env_enabled = false; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.has_plane_layouts = false; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.is_drm_mod_linear = false; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.is_tile_linear = false; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.ubwc_enabled = true; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.is_host_external = false; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.format_ok = false; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.is_2d = false; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.mip_levels = 2u; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.array_layers = 2u; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.depth = 2u; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.samples = 4u; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.plane_count = 2u; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.is_depth_stencil = true; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.block_width = 4u; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.block_height = 4u; assert(!tu_exact_height_linear_eligible(&x)); }
    // Scaled 2880x1800 (1800 % 4 == 0) is already 4-row aligned -> rejected (no-op).
    { auto x = base; x.height0 = 1800u; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.height0 = 0u; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.has_sampled_usage = false; x.has_rt_usage = false; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.has_disallowed_usage = true; assert(!tu_exact_height_linear_eligible(&x)); }
    { auto x = base; x.has_disallowed_create_flags = true; assert(!tu_exact_height_linear_eligible(&x)); }
}

static void test_sysmem_fallback_vs_gmem_guards() {
    // SYSMEM fallback: force SYSMEM whenever a no_linear_height4_pad attachment is present.
    assert(tu_exact_height_should_force_sysmem(true, false));
    assert(!tu_exact_height_should_force_sysmem(false, false));

    // Exact-height linear RT GMEM (default ON): allow GMEM via hybrid interior BLIT_EVENT
    // + exact-pixel bottom-row load_3d_blit + r2d store_cp_blit.
    assert(!tu_exact_height_should_force_sysmem(true, true));
    assert(!tu_exact_height_should_force_sysmem(false, true));

    // Generic-clear / BLIT_EVENT bypass and unpadded marking remain unconditional.
    assert(tu_exact_height_bypass_generic_clear(true));
    assert(!tu_exact_height_bypass_generic_clear(false));
    assert(tu_exact_height_mark_attachment_unpadded(true));
    assert(!tu_exact_height_mark_attachment_unpadded(false));
}

static void test_small_rp_autotune_relaxation() {
    assert(tu_autotune_small_rp_should_ignore(nullptr));

    // Native 3504x2190 sig=0x39b (4 draws, no-load, stored, 7.67M px) is admitted.
    const tu_autotune_small_rp_input base = make_valid_3504x2190_39b_input();
    assert(!tu_autotune_small_rp_should_ignore(&base));

    // 3 draws and exact 1,000,000 px boundary also admitted.
    {
        auto x = base;
        x.drawcall_count = 3u;
        x.pass_pixel_count = TU_AUTOTUNE_LARGE_NOLOAD_MIN_PIXELS;
        assert(!tu_autotune_small_rp_should_ignore(&x));
    }

    // Every single guard rejects back to SYSMEM when violated.
    { auto x = base; x.relax_enabled = false; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.is_bandwidth_algo = false; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.is_profiled_algo = true; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.drawcall_count = 2u; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.drawcall_count = 1u; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.drawcall_count = 0u; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.subpass_count = 2u; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.attachment_count = 2u; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.samples = 4u; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.is_depth_stencil = true; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.load = true; x.is_linear_non_ubwc = false; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.store = false; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.will_be_resolved = true; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.pass_pixel_count = TU_AUTOTUNE_LARGE_NOLOAD_MIN_PIXELS - 1u; assert(tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.pass_pixel_count = 320ull * 320ull; assert(tu_autotune_small_rp_should_ignore(&x)); }

    // Uncompressed linear (!ubwc) 3-4-draw LOAD+STORE large passes (e.g. Multitask 0x39b) ARE admitted.
    {
        auto lin_load = base;
        lin_load.load = true;
        lin_load.is_linear_non_ubwc = true;
        lin_load.drawcall_count = 3u;
        assert(!tu_autotune_small_rp_should_ignore(&lin_load));
        lin_load.drawcall_count = 4u;
        assert(!tu_autotune_small_rp_should_ignore(&lin_load));
        // Guard checks still apply to linear LOAD+STORE: <3 draws, <1M px, profiled, kill-switch.
        lin_load.drawcall_count = 2u;
        assert(tu_autotune_small_rp_should_ignore(&lin_load));
        lin_load.drawcall_count = 4u;
        lin_load.pass_pixel_count = TU_AUTOTUNE_LARGE_NOLOAD_MIN_PIXELS - 1u;
        assert(tu_autotune_small_rp_should_ignore(&lin_load));
        lin_load.pass_pixel_count = 3504ull * 2190ull;
        lin_load.is_profiled_algo = true;
        assert(tu_autotune_small_rp_should_ignore(&lin_load));
        lin_load.is_profiled_algo = false;
        lin_load.relax_enabled = false;
        assert(tu_autotune_small_rp_should_ignore(&lin_load));
    }

    // Upstream overrides still admit unconditionally.
    { auto x = base; x.drawcall_count = 5u; x.load = true; assert(!tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.drawcall_count = 1u; x.tune_small_flag = true; assert(!tu_autotune_small_rp_should_ignore(&x)); }
    { auto x = base; x.drawcall_count = 1u; x.seen_latency_spike = true; assert(!tu_autotune_small_rp_should_ignore(&x)); }
}

static void test_bandwidth_model_integration_3504_39b() {
    // End-to-end check: 3504x2190 BGRA8 (4 B/px), 4 draws, no-load, store-only, 33 tiles NoBin.
    const tu_autotune_small_rp_input small_in = make_valid_3504x2190_39b_input();
    assert(!tu_autotune_small_rp_should_ignore(&small_in));

    const uint64_t pixels = 3504ull * 2190ull;
    // High overdraw (2.0x coverage -> ~61.4 MB draw BW) => promoted to GMEM.
    tu_gmem_policy_bw_input heavy{};
    heavy.pass_pixel_count = pixels;
    heavy.total_draw_call_bw = pixels * 4ull * 2ull;
    heavy.gmem_bw_per_pixel = 4u;   // store only (no load)
    heavy.sysmem_bw_per_pixel = 0u; // no clear
    heavy.effective_tiles = 33u;
    heavy.drawcall_count = 4u;
    heavy.hw_binning = false;
    bool nobin_tipped = false;
    assert(!tu_gmem_policy_bandwidth_select_sysmem(&heavy, &nobin_tipped));
    assert(!nobin_tipped);

    // Sparse draws (0.8x coverage -> ~24.6 MB draw BW) => safely remains SYSMEM.
    tu_gmem_policy_bw_input sparse = heavy;
    sparse.total_draw_call_bw = (pixels * 4ull * 8ull) / 10ull;
    assert(tu_gmem_policy_bandwidth_select_sysmem(&sparse, &nobin_tipped));
}

static void test_linear_rt_sysmem_rmw_multiplier() {
    // Exact 3/2 multiplier on uncompressed linear RTs; 1.0x on UBWC/disabled/zero; saturating on overflow.
    assert(tu_autotune_adjust_draw_bw_for_linear_rt(0u, true, true) == 0u);
    assert(tu_autotune_adjust_draw_bw_for_linear_rt(1000u, false, true) == 1000u);
    assert(tu_autotune_adjust_draw_bw_for_linear_rt(1000u, true, false) == 1000u);
    assert(tu_autotune_adjust_draw_bw_for_linear_rt(1000u, true, true) == 1500u);
    assert(tu_autotune_adjust_draw_bw_for_linear_rt(std::numeric_limits<uint64_t>::max(), true, true) ==
           std::numeric_limits<uint64_t>::max());

    // 3504x2190 BGRA8 LOAD+STORE (gmem_bw=8 B/px -> 61.4 MB raw GMEM, 33 tiles NoBin).
    const uint64_t pixels = 3504ull * 2190ull;
    tu_gmem_policy_bw_input load_store{};
    load_store.pass_pixel_count = pixels;
    load_store.gmem_bw_per_pixel = 8u;   // LOAD + STORE
    load_store.sysmem_bw_per_pixel = 0u;
    load_store.effective_tiles = 33u;
    load_store.drawcall_count = 4u;
    load_store.hw_binning = false;
    bool nobin_tipped = false;

    // 1.0x full-screen blended draw (8 B/px -> 61.4 MB raw):
    //   - UBWC RT (1.0x): stays SYSMEM (61.4 <= 67.5 + 6.1 + 0.27)
    //   - Uncompressed linear RT (1.5x -> 92.1 MB): promoted to GMEM!
    const uint64_t blend_1x_bw = pixels * 8ull;
    load_store.total_draw_call_bw = tu_autotune_adjust_draw_bw_for_linear_rt(blend_1x_bw, false, true);
    assert(tu_gmem_policy_bandwidth_select_sysmem(&load_store, &nobin_tipped));
    load_store.total_draw_call_bw = tu_autotune_adjust_draw_bw_for_linear_rt(blend_1x_bw, true, true);
    assert(!tu_gmem_policy_bandwidth_select_sysmem(&load_store, &nobin_tipped));

    // Vertical Scroll 0xe33-like 15-draw 0.95x blended linear RT -> promoted to GMEM.
    tu_gmem_policy_bw_input vscroll = load_store;
    vscroll.drawcall_count = 15u;
    vscroll.total_draw_call_bw =
        tu_autotune_adjust_draw_bw_for_linear_rt((pixels * 8ull * 95ull) / 100ull, true, true);
    assert(!tu_gmem_policy_bandwidth_select_sysmem(&vscroll, &nobin_tipped));

    // Sparse Today View 0xaec (0.35x blended) & opaque Vertical Scroll 0xed1 (0.40x opaque) -> stay SYSMEM.
    tu_gmem_policy_bw_input sparse_blend = load_store;
    sparse_blend.drawcall_count = 6u;
    sparse_blend.total_draw_call_bw =
        tu_autotune_adjust_draw_bw_for_linear_rt((pixels * 8ull * 35ull) / 100ull, true, true);
    assert(tu_gmem_policy_bandwidth_select_sysmem(&sparse_blend, &nobin_tipped));

    tu_gmem_policy_bw_input sparse_opaque = load_store;
    sparse_opaque.drawcall_count = 4u;
    sparse_opaque.total_draw_call_bw =
        tu_autotune_adjust_draw_bw_for_linear_rt((pixels * 4ull * 40ull) / 100ull, true, true);
    assert(tu_gmem_policy_bandwidth_select_sysmem(&sparse_opaque, &nobin_tipped));
}

static void test_linear_multidraw_blended_storm_crossover() {
    const uint64_t pixels = 3504ull * 2190ull; // 7,673,760 px -> 30.70 MB BGRA8
    assert(!tu_autotune_is_linear_multidraw_blend_storm(nullptr));
    assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(nullptr) == 0u);

    // Base sig=0xe33-like 3504x2190 BGRA8 LOAD+STORE 14-draw blended uncompressed linear pass.
    tu_autotune_linear_bw_input base{};
    base.total_draw_call_bw = 1000u;
    base.pass_pixel_count = pixels;
    base.drawcall_count = 14u;
    base.drawcall_bw_per_sample_sum = 14u * 8u; // all blended (8 B/px)
    base.single_color_cpp = 4u;
    base.relax_enabled = true;
    base.has_linear_non_ubwc_color_att = true;
    base.is_single_color_load_store = true;

    assert(tu_autotune_is_linear_multidraw_blend_storm(&base));
    assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&base) == 2500u); // exact 5/2 (2.5x)

    // Overflow saturation on 2.5x path.
    {
        auto ov = base;
        ov.total_draw_call_bw = std::numeric_limits<uint64_t>::max();
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&ov) == std::numeric_limits<uint64_t>::max());
        ov.total_draw_call_bw = (std::numeric_limits<uint64_t>::max() / 2ull) + 10ull;
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&ov) == std::numeric_limits<uint64_t>::max());
        ov.total_draw_call_bw = 0u;
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&ov) == 0u);
    }

    // Every single guard must fall back cleanly to 1.5x (linear) or 1.0x (UBWC / disabled).
    {
        auto x = base;
        x.relax_enabled = false;
        assert(!tu_autotune_is_linear_multidraw_blend_storm(&x));
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&x) == 1000u);
    }
    {
        auto x = base;
        x.has_linear_non_ubwc_color_att = false; // UBWC/tiled stays 1.0x
        assert(!tu_autotune_is_linear_multidraw_blend_storm(&x));
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&x) == 1000u);
    }
    {
        auto x = base;
        x.is_single_color_load_store = false; // no-load / multi-att / DS falls back to 1.5x
        assert(!tu_autotune_is_linear_multidraw_blend_storm(&x));
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&x) == 1500u);
    }
    {
        auto x = base;
        x.single_color_cpp = 0u;
        assert(!tu_autotune_is_linear_multidraw_blend_storm(&x));
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&x) == 1500u);
    }
    {
        // < 8 draws (e.g. sig=0x853 drw=3-4, sig=0x7ab drw=3, sig=0xaec drw=6, drw=7) stay 1.5x.
        auto x = base;
        x.drawcall_count = 7u;
        x.drawcall_bw_per_sample_sum = 7u * 8u;
        assert(!tu_autotune_is_linear_multidraw_blend_storm(&x));
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&x) == 1500u);
        x.drawcall_count = 8u;
        x.drawcall_bw_per_sample_sum = 8u * 8u;
        assert(tu_autotune_is_linear_multidraw_blend_storm(&x));
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&x) == 2500u);
    }
    {
        // Small (< 1M px) linear RT stays 1.5x.
        auto x = base;
        x.pass_pixel_count = TU_AUTOTUNE_LARGE_NOLOAD_MIN_PIXELS - 1u;
        assert(!tu_autotune_is_linear_multidraw_blend_storm(&x));
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&x) == 1500u);
    }
    {
        // Pure opaque 14-draw linear pass (4 B/px) and overwhelmingly opaque (13*4 + 1*8 = 60 < 70)
        // stay 1.5x; >= 25% blended (sum >= 1.25 * draws * cpp = 70) qualifies for 2.5x.
        auto x = base;
        x.drawcall_bw_per_sample_sum = 14u * 4u; // 56 (all opaque)
        assert(!tu_autotune_is_linear_multidraw_blend_storm(&x));
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&x) == 1500u);
        x.drawcall_bw_per_sample_sum = 13u * 4u + 8u; // 60 < 70
        assert(!tu_autotune_is_linear_multidraw_blend_storm(&x));
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&x) == 1500u);
        x.drawcall_bw_per_sample_sum = 70u; // exact 1.25 * cpp boundary
        assert(tu_autotune_is_linear_multidraw_blend_storm(&x));
        assert(tu_autotune_adjust_draw_bw_for_linear_rt_ex(&x) == 2500u);
    }
    {
        // Adversarial u32*u32 overflow check on draws * cpp * 5.
        auto x = base;
        x.drawcall_count = std::numeric_limits<uint32_t>::max();
        x.single_color_cpp = std::numeric_limits<uint32_t>::max();
        x.drawcall_bw_per_sample_sum = std::numeric_limits<uint32_t>::max();
        assert(!tu_autotune_is_linear_multidraw_blend_storm(&x));
    }

    // End-to-end 3504x2190 BGRA8 (33 tiles NoBin, 14 draws, LOAD+STORE) bandwidth crossover:
    // raw_gmem = 61,390,080 B, nobin_penalty(33, 14) = 593,920 B, D_eff threshold = 75,692,231 B.
    assert(tu_gmem_policy_nobin_penalty_bytes(false, 33u, 14u) == 593920ull);
    tu_gmem_policy_bw_input gmem_in{};
    gmem_in.pass_pixel_count = pixels;
    gmem_in.gmem_bw_per_pixel = 8u;   // LOAD + STORE
    gmem_in.sysmem_bw_per_pixel = 0u;
    gmem_in.effective_tiles = 33u;
    gmem_in.drawcall_count = 14u;
    gmem_in.hw_binning = false;
    bool nobin_tipped = false;

    auto eval_14_draw = [&](uint32_t mean_bw_per_sample, uint64_t cov_pct, bool linear_non_ubwc) -> bool {
        tu_autotune_linear_bw_input lin = base;
        lin.has_linear_non_ubwc_color_att = linear_non_ubwc;
        lin.drawcall_bw_per_sample_sum = 14u * mean_bw_per_sample;
        lin.total_draw_call_bw = (pixels * static_cast<uint64_t>(mean_bw_per_sample) * cov_pct) / 100ull;
        auto bw = gmem_in;
        bw.total_draw_call_bw = tu_autotune_adjust_draw_bw_for_linear_rt_ex(&lin);
        return tu_gmem_policy_bandwidth_select_sysmem(&bw, &nobin_tipped);
    };

    // sig=0xe33 all-blended (8 B/px): crossover ~49.3% -> 45% SYSMEM, 50%/70%/95% GMEM.
    assert(eval_14_draw(8u, 45ull, true));
    assert(!eval_14_draw(8u, 50ull, true));
    assert(!eval_14_draw(8u, 70ull, true));
    assert(!eval_14_draw(8u, 95ull, true));

    // sig=0xe33 75%-blended (7 B/px): crossover ~56.4% -> 55% SYSMEM, 60% GMEM.
    assert(eval_14_draw(7u, 55ull, true));
    assert(!eval_14_draw(7u, 60ull, true));

    // sig=0xe33 50%-blended (6 B/px): crossover ~65.8% -> 65% SYSMEM, 66% GMEM.
    assert(eval_14_draw(6u, 65ull, true));
    assert(!eval_14_draw(6u, 66ull, true));

    // Sparse passes (sig=0xaae / sig=0xbf0 at 15%-40% coverage) stay SYSMEM even with 14 blended draws.
    assert(eval_14_draw(8u, 15ull, true));
    assert(eval_14_draw(8u, 35ull, true));
    assert(eval_14_draw(8u, 40ull, true));

    // Opaque 14-draw linear pass (4 B/px, even 100% full screen) stays SYSMEM (1.5x only).
    assert(eval_14_draw(4u, 100ull, true));

    // UBWC 14-draw blended pass (95% coverage) stays SYSMEM (1.0x untouched).
    assert(eval_14_draw(8u, 95ull, false));

    // Sparse 3-4-draw linear passes (sig=0x853 / sig=0x7ab / sig=0xed1) stay on 1.5x -> SYSMEM.
    {
        tu_autotune_linear_bw_input lin_sparse = base;
        lin_sparse.drawcall_count = 4u;
        lin_sparse.drawcall_bw_per_sample_sum = 4u * 8u;
        lin_sparse.total_draw_call_bw = (pixels * 8ull * 60ull) / 100ull; // 60% < 81% crossover
        assert(!tu_autotune_is_linear_multidraw_blend_storm(&lin_sparse));
        auto bw = gmem_in;
        bw.drawcall_count = 4u;
        bw.total_draw_call_bw = tu_autotune_adjust_draw_bw_for_linear_rt_ex(&lin_sparse);
        assert(tu_gmem_policy_bandwidth_select_sysmem(&bw, &nobin_tipped));
    }
}

static void test_hybrid_interior_blit_policy() {
    assert(!tu_exact_height_hybrid_linear_blit_eligible(nullptr));

    tu_exact_height_hybrid_input base{};
    base.hybrid_env_enabled = true;
    base.chip_gen = 8u;
    base.has_fdm = false;
    base.per_layer_render_area = false;
    base.no_linear_height4_pad = true;
    base.is_tile_linear = true;
    base.ubwc_enabled = false;
    base.gmem_align_w = 16u;
    base.gmem_align_h = 4u;
    base.width = 3504u;
    base.height = 2190u; // 2190 % 4 == 2, safe_y_max = 2188
    base.cpp = 4u;
    base.pitch = 3504u * 4u; // 14016 B, exact 64B & 16px aligned
    base.ra_x1 = 0u;
    base.ra_y1 = 0u;
    base.ra_x2 = 3504u;
    base.ra_y2 = 2190u;
    assert(tu_exact_height_hybrid_linear_blit_eligible(&base));

    // A7XX is also supported; A6XX is rejected.
    { auto x = base; x.chip_gen = 7u; assert(tu_exact_height_hybrid_linear_blit_eligible(&x)); }
    { auto x = base; x.chip_gen = 6u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }

    // Kill-switch TU_EXPLICIT_LINEAR_HYBRID_BLIT=0 disables hybrid immediately.
    { auto x = base; x.hybrid_env_enabled = false; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }

    // Single-field safety rejections.
    { auto x = base; x.has_fdm = true; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }
    { auto x = base; x.per_layer_render_area = true; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }
    { auto x = base; x.no_linear_height4_pad = false; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }
    { auto x = base; x.is_tile_linear = false; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }
    { auto x = base; x.ubwc_enabled = true; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }
    { auto x = base; x.height = 2188u; x.ra_y2 = 2188u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }
    { auto x = base; x.height = 2u; x.ra_y2 = 2u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }
    { auto x = base; x.gmem_align_w = 0u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }
    { auto x = base; x.gmem_align_w = 12u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }
    { auto x = base; x.gmem_align_h = 0u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }
    { auto x = base; x.gmem_align_h = 3u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&x)); }

    // Horizontal pitch reach check: width=3500 needs ALIGN_POT(3500, 16)*4 = 14016 B.
    {
        auto x = base;
        x.width = 3500u;
        x.ra_x2 = 3500u;
        x.pitch = 3500u * 4u; // 14000 < 14016 -> rejected (would spill into next scanline)
        assert(!tu_exact_height_hybrid_linear_blit_eligible(&x));
        x.pitch = 3504u * 4u; // 14016 >= 14016 -> accepted (reach lands inside row padding)
        assert(tu_exact_height_hybrid_linear_blit_eligible(&x));
    }

    // Partial render areas: aligned interior rect accepted; unaligned interior edges rejected.
    {
        auto x = base;
        x.ra_x1 = 16u;
        x.ra_x2 = 3488u;
        x.ra_y1 = 4u;
        x.ra_y2 = 1472u;
        assert(tu_exact_height_hybrid_linear_blit_eligible(&x));
        { auto b = x; b.ra_x1 = 8u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&b)); }
        { auto b = x; b.ra_x2 = 3496u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&b)); }
        { auto b = x; b.ra_y1 = 2u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&b)); }
        // Unaligned ra_y2 strictly inside surface (< 2190) MUST be rejected so BLIT_EVENT_STORE
        // cannot round ra_y2 up and overwrite rows outside render_area.
        { auto b = x; b.ra_y2 = 1470u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&b)); }
        // Empty or out-of-bounds render area rejected.
        { auto b = x; b.ra_x2 = b.ra_x1; assert(!tu_exact_height_hybrid_linear_blit_eligible(&b)); }
        { auto b = x; b.ra_y2 = b.ra_y1; assert(!tu_exact_height_hybrid_linear_blit_eligible(&b)); }
        { auto b = x; b.ra_x2 = 3520u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&b)); }
        { auto b = x; b.ra_y2 = 2192u; assert(!tu_exact_height_hybrid_linear_blit_eligible(&b)); }
    }

    // Per-tile interior vs bottom-edge classification for 3504x2190 (tile_h = 736, 3 rows):
    // Rows 0 & 1 (22/33 tiles) -> fast BLIT_EVENT_LOAD/STORE; Row 2 (11/33 tiles) -> 3D/A2D fallback.
    assert(tu_exact_height_tile_safe_for_fast_blit(0u, 736u, 2190u, 4u));
    assert(tu_exact_height_tile_safe_for_fast_blit(736u, 1472u, 2190u, 4u));
    assert(!tu_exact_height_tile_safe_for_fast_blit(1472u, 2208u, 2190u, 4u));

    // Exact boundary y_hi == (height0 & ~3u) == 2188 vs 2192 vs unaligned 2190.
    assert(tu_exact_height_tile_safe_for_fast_blit(1472u, 2188u, 2190u, 4u));
    assert(!tu_exact_height_tile_safe_for_fast_blit(1472u, 2192u, 2190u, 4u));
    assert(!tu_exact_height_tile_safe_for_fast_blit(1472u, 2190u, 2190u, 4u));
    assert(!tu_exact_height_tile_safe_for_fast_blit(2u, 736u, 2190u, 4u));
    assert(!tu_exact_height_tile_safe_for_fast_blit(736u, 736u, 2190u, 4u));
    assert(!tu_exact_height_tile_safe_for_fast_blit(1472u, 736u, 2190u, 4u));

    // height0 % 4 == 0 and tiny height0 < 4 boundaries.
    assert(tu_exact_height_tile_safe_for_fast_blit(0u, 2188u, 2188u, 4u));
    assert(!tu_exact_height_tile_safe_for_fast_blit(0u, 2192u, 2188u, 4u));
    assert(!tu_exact_height_tile_safe_for_fast_blit(0u, 4u, 2u, 4u));
    assert(!tu_exact_height_tile_safe_for_fast_blit(0u, 736u, 2190u, 0u));
    assert(!tu_exact_height_tile_safe_for_fast_blit(0u, 736u, 2190u, 3u));
}

static void test_bottom_strip_split_plan() {
    tu_exact_height_strip_plan plan{};
    assert(!tu_exact_height_compute_strip_plan(nullptr, &plan));

    tu_exact_height_hybrid_input base{};
    base.hybrid_env_enabled = true;
    base.chip_gen = 8u;
    base.has_fdm = false;
    base.per_layer_render_area = false;
    base.no_linear_height4_pad = true;
    base.is_tile_linear = true;
    base.ubwc_enabled = false;
    base.gmem_align_w = 16u;
    base.gmem_align_h = 4u;
    base.width = 3504u;
    base.height = 2190u;
    base.cpp = 4u;
    base.pitch = 3504u * 4u;
    base.ra_x1 = 0u;
    base.ra_y1 = 0u;
    base.ra_x2 = 3504u;
    base.ra_y2 = 2190u;
    assert(!tu_exact_height_compute_strip_plan(&base, nullptr));

    // 1. Native 3504x2190 full screen:
    //    fast  = [0..3503] x [0..2187] (4-row aligned, 99.91% of surface, zero overrun)
    //    strip = {0, 2188, 3504, 2}    (exact 2-row bottom strip, disjoint from fast)
    assert(tu_exact_height_compute_strip_plan(&base, &plan));
    assert(plan.has_fast_region);
    assert(plan.fast_x1 == 0u && plan.fast_y1 == 0u);
    assert(plan.fast_x2 == 3503u && plan.fast_y2 == 2187u);
    assert(((plan.fast_y2 + 1u) % 4u) == 0u);
    assert(plan.has_strip_region);
    assert(plan.strip_x == 0u && plan.strip_y == 2188u);
    assert(plan.strip_w == 3504u && plan.strip_h == 2u);
    assert(plan.fast_y2 + 1u == plan.strip_y);
    assert(plan.strip_y + plan.strip_h == 2190u);

    // 2. 4-row-aligned heights (3504x2192, 2880x1800) need NO strip split (use standard fast path).
    {
        auto h2192 = base;
        h2192.height = 2192u;
        h2192.ra_y2 = 2192u;
        assert(!tu_exact_height_compute_strip_plan(&h2192, &plan));
        assert(!plan.has_fast_region && !plan.has_strip_region);
    }
    {
        auto h1800 = base;
        h1800.width = 2880u;
        h1800.height = 1800u;
        h1800.pitch = 2880u * 4u;
        h1800.ra_x2 = 2880u;
        h1800.ra_y2 = 1800u;
        assert(!tu_exact_height_compute_strip_plan(&h1800, &plan));
        assert(!plan.has_fast_region && !plan.has_strip_region);
    }

    // 3. Odd heights: 2189 (mod 4 == 1 -> strip_h=1) and 2191 (mod 4 == 3 -> strip_h=3).
    {
        auto h2189 = base;
        h2189.height = 2189u;
        h2189.ra_y2 = 2189u;
        assert(tu_exact_height_compute_strip_plan(&h2189, &plan));
        assert(plan.has_fast_region && plan.fast_y1 == 0u && plan.fast_y2 == 2187u);
        assert(plan.has_strip_region && plan.strip_y == 2188u && plan.strip_h == 1u);
    }
    {
        auto h2191 = base;
        h2191.height = 2191u;
        h2191.ra_y2 = 2191u;
        assert(tu_exact_height_compute_strip_plan(&h2191, &plan));
        assert(plan.has_fast_region && plan.fast_y1 == 0u && plan.fast_y2 == 2187u);
        assert(plan.has_strip_region && plan.strip_y == 2188u && plan.strip_h == 3u);
    }
    {
        auto h5 = base;
        h5.height = 5u;
        h5.ra_y2 = 5u;
        assert(tu_exact_height_compute_strip_plan(&h5, &plan));
        assert(plan.has_fast_region && plan.fast_y1 == 0u && plan.fast_y2 == 3u);
        assert(plan.has_strip_region && plan.strip_y == 4u && plan.strip_h == 1u);
    }

    // 4. Partial renderArea strictly within aligned interior (ra_y2 <= safe_y_max):
    //    fast region only, ZERO bottom strip emitted.
    {
        auto interior = base;
        interior.ra_x1 = 16u;
        interior.ra_y1 = 4u;
        interior.ra_x2 = 3488u;
        interior.ra_y2 = 1472u;
        assert(tu_exact_height_compute_strip_plan(&interior, &plan));
        assert(plan.has_fast_region);
        assert(plan.fast_x1 == 16u && plan.fast_y1 == 4u);
        assert(plan.fast_x2 == 3487u && plan.fast_y2 == 1471u);
        assert(!plan.has_strip_region);

        interior.ra_y2 = 2188u; // exact safe_y_max boundary
        assert(tu_exact_height_compute_strip_plan(&interior, &plan));
        assert(plan.has_fast_region && plan.fast_y2 == 2187u);
        assert(!plan.has_strip_region);
    }

    // 5. Partial renderArea strictly inside bottom strip (ra_y1 == safe_y_max == 2188):
    //    strip region only, ZERO fast region emitted.
    {
        auto strip_only = base;
        strip_only.ra_y1 = 2188u;
        strip_only.ra_y2 = 2190u;
        assert(tu_exact_height_compute_strip_plan(&strip_only, &plan));
        assert(!plan.has_fast_region);
        assert(plan.has_strip_region);
        assert(plan.strip_x == 0u && plan.strip_y == 2188u);
        assert(plan.strip_w == 3504u && plan.strip_h == 2u);
    }

    // 6. Partial renderArea spanning Row 2 (y = 1472..2190) + padded non-16px width (3500):
    {
        auto row2 = base;
        row2.width = 3500u;
        row2.pitch = 3504u * 4u;
        row2.ra_x1 = 0u;
        row2.ra_y1 = 1472u;
        row2.ra_x2 = 3500u;
        row2.ra_y2 = 2190u;
        assert(tu_exact_height_compute_strip_plan(&row2, &plan));
        assert(plan.has_fast_region);
        assert(plan.fast_x1 == 0u && plan.fast_y1 == 1472u);
        assert(plan.fast_x2 == 3503u && plan.fast_y2 == 2187u);
        assert(plan.has_strip_region);
        assert(plan.strip_x == 0u && plan.strip_y == 2188u);
        assert(plan.strip_w == 3500u && plan.strip_h == 2u);
    }

    // 7. Kill-switch TU_EXPLICIT_LINEAR_HYBRID_BLIT=0 disables split plan cleanly.
    {
        auto off = base;
        off.hybrid_env_enabled = false;
        assert(!tu_exact_height_compute_strip_plan(&off, &plan));
        assert(!plan.has_fast_region && !plan.has_strip_region);
    }
}

static void test_a825_color_ccu_eighth_and_wide_linear_tiling() {
    constexpr uint32_t kKiB = 1024u;

    // 1. Adreno 825 (2432 KiB GMEM, 4 CCUs): VPC=416 KiB, Color=EIGHTH (64 KiB),
    //    Depth=HALF (512 KiB) -> usable GMEM = 1440 KiB, zero CCU overlap.
    tu_a8xx_gmem_ccu_layout lay{};
    assert(tu_a8xx_compute_gmem_ccu_layout(
        2432u * kKiB, 4u, 32u * kKiB, 48u * kKiB, 24u * kKiB, 16u * kKiB, 128u * kKiB, &lay));
    assert(lay.vpc_base == 2016u * kKiB);
    assert(lay.color_ccu_offset == 1952u * kKiB);
    assert(lay.depth_ccu_offset == 1440u * kKiB);
    assert(lay.usable_gmem_bytes == 1440u * kKiB);
    assert(lay.usable_gmem_bytes <= lay.depth_ccu_offset);
    assert(lay.depth_ccu_offset < lay.color_ccu_offset);
    assert(lay.color_ccu_offset < lay.vpc_base);
    // AVOID_CCU layout matches 1440 KiB cleanly with zero CCU alias.
    assert(tu_gmem_policy_layout_gmem_size(true, lay.usable_gmem_bytes, lay.color_ccu_offset) ==
           1440u * kKiB);
    assert(tu_gmem_policy_layout_gmem_size(false, lay.usable_gmem_bytes, lay.color_ccu_offset) ==
           1440u * kKiB);

    // Reject overflowing or unaligned CCU budgets cleanly.
    assert(!tu_a8xx_compute_gmem_ccu_layout(
        2432u * kKiB, 4u, 32u * kKiB, 48u * kKiB, 24u * kKiB, 256u * kKiB, 256u * kKiB, &lay));
    assert(!tu_a8xx_compute_gmem_ccu_layout(
        2432u * kKiB, 4u, 32u * kKiB, 48u * kKiB, 24u * kKiB, 512u, 128u * kKiB, &lay));

    // 2. Native 3504x2190 BGRA8 linear GMEM at 1440 KiB -> 3520x96 (1x23 tiles, 1320 KiB).
    tu_linear_wide_tile_input wide{};
    wide.env_enabled = true;
    wide.chip_gen = 8u;
    wide.has_fdm = false;
    wide.layers = 1u;
    wide.fb_width = 3504u;
    wide.fb_height = 2190u;
    wide.gmem_pixels = (1440u * kKiB) / 4u; // 368,640 px
    wide.tile_align_w = 64u;
    wide.tile_align_h = 32u;
    wide.max_tile_width = 3520u;
    wide.max_tile_height = 2208u;

    tu_linear_wide_tile_result res{};
    assert(tu_linear_wide_tile_compute(&wide, &res));
    assert(res.tile_w == 3520u && res.tile_h == 96u);
    assert(res.tiles_x == 1u && res.tiles_y == 23u);
    assert(res.tile_w * res.tile_h * 4u == 1320u * kKiB);
    assert(res.tile_w * res.tile_h <= wide.gmem_pixels);
    // Verify 22 interior tiles [0..21] are 100% pure BLIT_EVENT and ONLY 1 bottom tile [22]
    // overlaps the 2-scanline bottom strip y = 2188..2189!
    uint32_t fast_tiles = 0u, bottom_tiles = 0u;
    for (uint32_t ty = 0u; ty < res.tiles_y; ++ty) {
        const uint32_t y1 = ty * res.tile_h;
        const uint32_t y2 = y1 + res.tile_h;
        if (tu_exact_height_tile_safe_for_fast_blit(y1, y2, 2190u, 4u))
            ++fast_tiles;
        else
            ++bottom_tiles;
    }
    assert(fast_tiles == 22u && bottom_tiles == 1u);

    // 3. 3504x2190 BGRA8 at 992 KiB fallback -> 3520x64 (1x35 tiles, 880 KiB).
    {
        auto w992 = wide;
        w992.gmem_pixels = (992u * kKiB) / 4u;
        assert(tu_linear_wide_tile_compute(&w992, &res));
        assert(res.tile_w == 3520u && res.tile_h == 64u);
        assert(res.tiles_x == 1u && res.tiles_y == 35u);
        assert(res.tile_w * res.tile_h <= w992.gmem_pixels);
    }

    // 4. 2880x1800 BGRA8 at 1440 KiB -> 2880x128 (1x15 tiles, 1440 KiB exact).
    {
        auto w2880 = wide;
        w2880.fb_width = 2880u;
        w2880.fb_height = 1800u;
        w2880.max_tile_width = 2880u;
        w2880.max_tile_height = 1824u;
        assert(tu_linear_wide_tile_compute(&w2880, &res));
        assert(res.tile_w == 2880u && res.tile_h == 128u);
        assert(res.tiles_x == 1u && res.tiles_y == 15u);
        assert(res.tile_w * res.tile_h <= w2880.gmem_pixels);
    }

    // 5. 3504x2190 RGBA16F (cpp=8, 184,320 px) would need 69 > 64 stripes -> rejects cleanly.
    {
        auto fp16 = wide;
        fp16.gmem_pixels = (1440u * kKiB) / 8u;
        assert(!tu_linear_wide_tile_compute(&fp16, &res));
    }

    // 6. Kill-switch TU_LINEAR_WIDE_TILES=0 & safety gates (chip < 8, FDM, layers > 1, narrow max_w).
    { auto x = wide; x.env_enabled = false; assert(!tu_linear_wide_tile_compute(&x, &res)); }
    { auto x = wide; x.chip_gen = 7u; assert(!tu_linear_wide_tile_compute(&x, &res)); }
    { auto x = wide; x.has_fdm = true; assert(!tu_linear_wide_tile_compute(&x, &res)); }
    { auto x = wide; x.layers = 2u; assert(!tu_linear_wide_tile_compute(&x, &res)); }
    { auto x = wide; x.max_tile_width = 1024u; assert(!tu_linear_wide_tile_compute(&x, &res)); }
    { auto x = wide; x.gmem_pixels = 0u; assert(!tu_linear_wide_tile_compute(&x, &res)); }
}

static void test_patch_markers_and_series() {
    const std::string tu_series = read_file_all("patches/turnip/series");
    assert(tu_series.find("0009-explicit-linear-exact-height.patch") != std::string::npos);
    assert(tu_series.find("0010-autotune-bandwidth-and-small-rp.patch") != std::string::npos);

    const std::string patch_0002 = read_file_all("patches/turnip/0002-a825-hardware-and-smmu-hardening.patch");
    assert(patch_0002.find("info.props.gmem_ccu_color_cache_fraction = CCU_CACHE_SIZE_EIGHTH;") != std::string::npos);
    assert(patch_0002.find("info.props.gmem_per_ccu_color_cache_size = 16 * 1024;") != std::string::npos);
    assert(patch_0002.find("info.props.gmem_ccu_depth_cache_fraction = CCU_CACHE_SIZE_HALF;") != std::string::npos);
    assert(patch_0002.find("info.props.gmem_per_ccu_depth_cache_size = 128 * 1024;") != std::string::npos);

    const std::string patch_0011 = read_file_all("patches/turnip/0011-cpu-hotpath-lazy-ralloc-and-tiling-cache.patch");
    assert(patch_0011.find("TU_LINEAR_WIDE_TILES") != std::string::npos);
    assert(patch_0011.find("tu_linear_wide_tile_compute(") != std::string::npos);

    const std::string patch_exact_h = read_file_all("patches/turnip/0009-explicit-linear-exact-height.patch");
    assert(patch_exact_h.find("tu_image_no_linear_height4_pad") != std::string::npos);
    assert(patch_exact_h.find("tu_exact_height_parse_env_default_on(getenv(\"TU_EXPLICIT_LINEAR_EXACT_HEIGHT_RT_GMEM\"))") != std::string::npos);
    assert(patch_exact_h.find("tu_exact_height_parse_env_default_on(getenv(\"TU_EXPLICIT_LINEAR_HYBRID_BLIT\"))") != std::string::npos);
    assert(patch_exact_h.find("tu_attachment_hybrid_linear_blit_eligible") != std::string::npos);
    assert(patch_exact_h.find("tu_exact_height_tile_safe_for_fast_blit") != std::string::npos);
    assert(patch_exact_h.find("tu_exact_height_compute_strip_plan") != std::string::npos);
    assert(patch_exact_h.find("A6XX_RB_RESOLVE_CNTL_2(.x = strip_plan.fast_x2") != std::string::npos);
    assert(patch_exact_h.find("tu_emit_resolve_group<CHIP>(cmd, cs, resolve_group);") != std::string::npos);
    assert(patch_exact_h.find("FD_CCU_CLEAN_BLIT_CACHE") != std::string::npos);
    assert(patch_exact_h.find("TU_PREDICATE_FAST_STORE") != std::string::npos);
    assert(patch_exact_h.find("TU_PREDICATE_NO_FAST_STORE") != std::string::npos);
    // Adreno 825 exact-height linear RT GMEM correctness guards:
    //   1. store_cp_blit() and store_3d_blit() must invalidate color CCU after cleaning under TU_CMD_CCU_GMEM.
    const size_t inv1 = patch_exact_h.find("tu_emit_event_write<CHIP>(cmd, cs, FD_CCU_INVALIDATE_COLOR);");
    assert(inv1 != std::string::npos);
    const size_t inv2 = patch_exact_h.find("tu_emit_event_write<CHIP>(cmd, cs, FD_CCU_INVALIDATE_COLOR);", inv1 + 1);
    assert(inv2 != std::string::npos);
    //   2. load_3d_blit() must emit WFI on A8XX for color attachments as well as depth/stencil.
    assert(patch_exact_h.find("if (CHIP >= A8XX || vk_format_is_depth_or_stencil(att->format))") != std::string::npos);
    //   3. GMEM clears on A7XX/A8XX must use native tu7_generic_clear_attachment (CLEAR_MODE_GMEM)
    //      and CmdClearAttachments must route to 3D tu_clear_sysmem_attachments (never legacy A6XX clear_gmem_attachment).
    assert(patch_exact_h.find("tu7_generic_clear_attachment(cmd, cs, resolve_group,") != std::string::npos);
    assert(patch_exact_h.find("tu_clear_sysmem_attachments<CHIP>(cmd, attachmentCount, pAttachments,") != std::string::npos);
    assert(patch_exact_h.find("tu6_render_clear_only_tile") == std::string::npos);
    assert(patch_exact_h.find("uint32_t no_linear_height4_pad : 1;") != std::string::npos);

    const std::string patch_autotune = read_file_all("patches/turnip/0010-autotune-bandwidth-and-small-rp.patch");
    assert(patch_autotune.find("tu_autotune_small_rp_should_ignore") != std::string::npos);
    assert(patch_autotune.find("tu_autotune_adjust_draw_bw_for_linear_rt") != std::string::npos);
    assert(patch_autotune.find("tu_autotune_adjust_draw_bw_for_linear_rt_ex") != std::string::npos);
    assert(patch_autotune.find("tu_autotune_is_linear_multidraw_blend_storm") != std::string::npos);
    assert(patch_autotune.find("tu_autotune_has_linear_non_ubwc_color_att") != std::string::npos);
    assert(patch_autotune.find("TU_AUTOTUNE_SMALL_NO_LOAD") != std::string::npos);

    const std::string am_series = read_file_all("patches/adreno-metal/series");
    assert(am_series.find("0021-autotune-bandwidth-and-exact-height-gmem.patch") != std::string::npos);

    const std::string patch_metal = read_file_all("patches/adreno-metal/0021-autotune-bandwidth-and-exact-height-gmem.patch");
    assert(patch_metal.find("setenv(\"TU_AUTOTUNE_ALGO\", \"bandwidth\", 1)") != std::string::npos);
    assert(patch_metal.find("bootArgSet(\"tu-autotune=1\")") != std::string::npos);
    assert(patch_metal.find("bootArgSet(\"tu-linear-exact-h-rt=0\")") != std::string::npos);
    assert(patch_metal.find("setenv(\"TU_EXPLICIT_LINEAR_EXACT_HEIGHT_RT_GMEM\", \"1\", 1)") != std::string::npos);
    assert(patch_metal.find("tb376fc-tu-") == std::string::npos);
}

} // namespace

int main() {
    test_env_parsers();
    test_exact_height_eligibility_matrix();
    test_sysmem_fallback_vs_gmem_guards();
    test_small_rp_autotune_relaxation();
    test_bandwidth_model_integration_3504_39b();
    test_linear_rt_sysmem_rmw_multiplier();
    test_linear_multidraw_blended_storm_crossover();
    test_hybrid_interior_blit_policy();
    test_bottom_strip_split_plan();
    test_a825_color_ccu_eighth_and_wide_linear_tiling();
    test_patch_markers_and_series();
    std::printf("PASS: 11/11 Turnip exact-height linear RT, 2-scanline bottom-strip split, A825 CCU/wide-tile & autotune suites verified.\n");
    return 0;
}
