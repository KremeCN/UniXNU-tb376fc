// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan verification suite for Adreno 825 Turnip execution
// optimizations (fragment FP16/sam.f16/bary.f16 gates, scoped UCHE barrier
// pruning, A8xx double-WFI and GMEM UNDEFINED CCU-clean elision, autotune
// structural prior + steady-state ZPASS_DONE throttle, and Clear+Store
// clear-only tile classification).

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

#include "Tb376fcTurnipCcOptPolicy.h"

namespace {

static uint32_t f32_to_bits(float v) {
    uint32_t b = 0;
    std::memcpy(&b, &v, sizeof(b));
    return b;
}

static void test_shader_tuning_salt() {
    // Upstream / FP16-relax disabled stays 0 regardless of TU_CC_OPT.
    assert(tu_cc_opt_shader_tuning_mask(0u, false) == 0u);
    assert(tu_cc_opt_shader_tuning_mask(0u, true) == 0u);

    // FP16-relax enabled (0x3) with TU_CC_OPT disabled preserves 0x3.
    assert(tu_cc_opt_shader_tuning_mask(3u, false) == 3u);

    // Both enabled sets bit 2 -> 0x7, distinct from 0, 1, and 3.
    const uint32_t mask_on = tu_cc_opt_shader_tuning_mask(3u, true);
    assert(mask_on == (3u | TU_CC_OPT_SHADER_FP16_TEX_ALU));
    assert(mask_on == 7u);
    assert(mask_on != 0u && mask_on != 1u && mask_on != 3u);

    // Bit-0-only base mask also gets bit 2 when cc_opt_enabled.
    assert(tu_cc_opt_shader_tuning_mask(1u, true) == 5u);
    assert(tu_cc_opt_shader_tuning_mask(2u, true) == 2u);
}

static void test_exact_finite_fp16_constants() {
    // +/- 0.0
    assert(tu_cc_opt_f32_bits_is_exact_finite_fp16(0x00000000u));
    assert(tu_cc_opt_f32_bits_is_exact_finite_fp16(0x80000000u));

    // Exact normal FP16 values common in blur / composite shaders.
    const float exact_vals[] = {
        1.0f, -1.0f, 0.5f, -0.5f, 0.25f, 0.125f, 0.0625f, 0.75f,
        2.0f, 4.0f, 255.0f, 65504.0f, -65504.0f,
        1.0f / 16384.0f, // 2^-14: smallest positive normal FP16
        -1.0f / 16384.0f,
        1.0f + 1.0f / 1024.0f, // 1 + 2^-10: exact 10-bit FP16 mantissa
    };
    for (float v : exact_vals) {
        assert(tu_cc_opt_f32_bits_is_exact_finite_fp16(f32_to_bits(v)));
    }

    // Reject Inf, NaN, f32 subnormals, f16 subnormals, overflow, inexact.
    assert(!tu_cc_opt_f32_bits_is_exact_finite_fp16(0x7F800000u)); // +Inf
    assert(!tu_cc_opt_f32_bits_is_exact_finite_fp16(0xFF800000u)); // -Inf
    assert(!tu_cc_opt_f32_bits_is_exact_finite_fp16(0x7FC00000u)); // qNaN
    assert(!tu_cc_opt_f32_bits_is_exact_finite_fp16(0x7F800001u)); // sNaN
    assert(!tu_cc_opt_f32_bits_is_exact_finite_fp16(0x00000001u)); // f32 subnormal
    assert(!tu_cc_opt_f32_bits_is_exact_finite_fp16(0x80400000u)); // -f32 subnormal
    assert(!tu_cc_opt_f32_bits_is_exact_finite_fp16(f32_to_bits(1.0f / 32768.0f))); // f16 subnormal (2^-15)
    assert(!tu_cc_opt_f32_bits_is_exact_finite_fp16(f32_to_bits(65520.0f)));       // overflow (> 65504)
    assert(!tu_cc_opt_f32_bits_is_exact_finite_fp16(f32_to_bits(65536.0f)));       // exp=143
    assert(!tu_cc_opt_f32_bits_is_exact_finite_fp16(f32_to_bits(0.1f)));           // inexact
    assert(!tu_cc_opt_f32_bits_is_exact_finite_fp16(f32_to_bits(1.0f / 3.0f)));    // inexact
    assert(!tu_cc_opt_f32_bits_is_exact_finite_fp16(f32_to_bits(1.0f + 1.0f / 2048.0f))); // 11th bit
}

static void test_fp16_pushdown_and_narrow_arith() {
    const tu_cc_opt_pushdown_op valid_pd[] = {
        TU_CC_OPT_PUSHDOWN_FSAT,
        TU_CC_OPT_PUSHDOWN_FNEG,
        TU_CC_OPT_PUSHDOWN_FABS,
        TU_CC_OPT_PUSHDOWN_FMIN,
        TU_CC_OPT_PUSHDOWN_FMAX,
        TU_CC_OPT_PUSHDOWN_BCSEL,
    };
    for (auto op : valid_pd) {
        assert(tu_cc_opt_fp16_pushdown_eligible(op, true, false, false, true, true));
        assert(!tu_cc_opt_fp16_pushdown_eligible(op, false, false, false, true, true)); // non-FS
        assert(!tu_cc_opt_fp16_pushdown_eligible(op, true, true, false, true, true));   // outer exact
        assert(!tu_cc_opt_fp16_pushdown_eligible(op, true, false, true, true, true));   // inner exact
        assert(!tu_cc_opt_fp16_pushdown_eligible(op, true, false, false, false, true)); // multi-use
        assert(!tu_cc_opt_fp16_pushdown_eligible(op, true, false, false, true, false)); // non-scalar/f32
    }
    assert(!tu_cc_opt_fp16_pushdown_eligible(TU_CC_OPT_PUSHDOWN_OTHER, true, false, false, true, true));

    // Promoted-ALU narrowing: fadd/fmul/ffma.
    assert(!tu_cc_opt_fp16_narrow_arith_eligible(nullptr));

    tu_cc_opt_narrow_arith_input ain{};
    ain.op = TU_CC_OPT_ARITH_FFMA;
    ain.is_fragment = true;
    ain.outer_is_exact = false;
    ain.inner_is_exact = false;
    ain.single_use = true;
    ain.scalar_f32 = true;
    ain.num_srcs = 3u;
    ain.srcs[0] = TU_CC_OPT_SRC_F2F32_FROM_16;
    ain.srcs[1] = TU_CC_OPT_SRC_EXACT_FP16_CONST;
    ain.srcs[2] = TU_CC_OPT_SRC_F2F32_FROM_16;
    assert(tu_cc_opt_fp16_narrow_arith_eligible(&ain));

    // All-16-bit FFMA accepted.
    ain.srcs[1] = TU_CC_OPT_SRC_F2F32_FROM_16;
    assert(tu_cc_opt_fp16_narrow_arith_eligible(&ain));

    // Reject if ANY operand is FP32 non-widened (e.g. UV / inexact weight).
    ain.srcs[1] = TU_CC_OPT_SRC_OTHER;
    assert(!tu_cc_opt_fp16_narrow_arith_eligible(&ain));

    // Reject all-constant (no widened f16 source).
    ain.srcs[0] = TU_CC_OPT_SRC_EXACT_FP16_CONST;
    ain.srcs[1] = TU_CC_OPT_SRC_EXACT_FP16_CONST;
    ain.srcs[2] = TU_CC_OPT_SRC_EXACT_FP16_CONST;
    assert(!tu_cc_opt_fp16_narrow_arith_eligible(&ain));

    // Reject wrong arity, exact flags, multi-use, non-FS, non-scalar.
    ain.srcs[0] = TU_CC_OPT_SRC_F2F32_FROM_16;
    assert(tu_cc_opt_fp16_narrow_arith_eligible(&ain));
    ain.num_srcs = 2u;
    assert(!tu_cc_opt_fp16_narrow_arith_eligible(&ain));
    ain.num_srcs = 3u;
    ain.outer_is_exact = true;
    assert(!tu_cc_opt_fp16_narrow_arith_eligible(&ain));
    ain.outer_is_exact = false;
    ain.inner_is_exact = true;
    assert(!tu_cc_opt_fp16_narrow_arith_eligible(&ain));
    ain.inner_is_exact = false;
    ain.single_use = false;
    assert(!tu_cc_opt_fp16_narrow_arith_eligible(&ain));
    ain.single_use = true;
    ain.is_fragment = false;
    assert(!tu_cc_opt_fp16_narrow_arith_eligible(&ain));

    // Binary fadd/fmul.
    tu_cc_opt_narrow_arith_input bin{};
    bin.op = TU_CC_OPT_ARITH_FMUL;
    bin.is_fragment = true;
    bin.single_use = true;
    bin.scalar_f32 = true;
    bin.num_srcs = 2u;
    bin.srcs[0] = TU_CC_OPT_SRC_F2F32_FROM_16;
    bin.srcs[1] = TU_CC_OPT_SRC_EXACT_FP16_CONST;
    assert(tu_cc_opt_fp16_narrow_arith_eligible(&bin));
    bin.op = TU_CC_OPT_ARITH_FADD;
    assert(tu_cc_opt_fp16_narrow_arith_eligible(&bin));
    bin.op = TU_CC_OPT_ARITH_OTHER;
    assert(!tu_cc_opt_fp16_narrow_arith_eligible(&bin));
}

static void test_sam_f16_and_mediump_input_gates() {
    assert(!tu_cc_opt_tex_f16_eligible(nullptr));
    tu_cc_opt_tex_f16_input tin{};
    tin.is_fragment = true;
    tin.op_supported = true;
    tin.is_sparse = false;
    tin.is_shadow = false;
    tin.is_float32_dest = true;
    tin.has_if_uses = false;
    tin.use_count = 4u;
    tin.all_uses_non_exact_f2f16 = true;
    assert(tu_cc_opt_tex_f16_eligible(&tin));

    // Toggle each safety guard independently.
    { auto x = tin; x.is_fragment = false; assert(!tu_cc_opt_tex_f16_eligible(&x)); }
    { auto x = tin; x.op_supported = false; assert(!tu_cc_opt_tex_f16_eligible(&x)); }
    { auto x = tin; x.is_sparse = true; assert(!tu_cc_opt_tex_f16_eligible(&x)); }
    { auto x = tin; x.is_shadow = true; assert(!tu_cc_opt_tex_f16_eligible(&x)); }
    { auto x = tin; x.is_float32_dest = false; assert(!tu_cc_opt_tex_f16_eligible(&x)); }
    { auto x = tin; x.has_if_uses = true; assert(!tu_cc_opt_tex_f16_eligible(&x)); }
    { auto x = tin; x.use_count = 0u; assert(!tu_cc_opt_tex_f16_eligible(&x)); }
    { auto x = tin; x.all_uses_non_exact_f2f16 = false; assert(!tu_cc_opt_tex_f16_eligible(&x)); }

    assert(!tu_cc_opt_frag_input_mediump_eligible(nullptr));
    tu_cc_opt_frag_in_input fin{};
    fin.is_fragment = true;
    fin.is_interpolated_input = true;
    fin.already_mediump = false;
    fin.is_float32_dest = true;
    fin.is_const_zero_offset = true;
    fin.is_color_or_var_slot = true;
    fin.in_linear_or_perspective_mask = true;
    fin.has_if_uses = false;
    fin.use_count = 4u;
    fin.all_uses_non_exact_f2f16 = true;
    assert(tu_cc_opt_frag_input_mediump_eligible(&fin));

    // Toggle each guard independently (flat, FragCoord/Pos, UV FP32 use, indirect offset, etc.).
    { auto x = fin; x.is_fragment = false; assert(!tu_cc_opt_frag_input_mediump_eligible(&x)); }
    { auto x = fin; x.is_interpolated_input = false; assert(!tu_cc_opt_frag_input_mediump_eligible(&x)); }
    { auto x = fin; x.already_mediump = true; assert(!tu_cc_opt_frag_input_mediump_eligible(&x)); }
    { auto x = fin; x.is_float32_dest = false; assert(!tu_cc_opt_frag_input_mediump_eligible(&x)); }
    { auto x = fin; x.is_const_zero_offset = false; assert(!tu_cc_opt_frag_input_mediump_eligible(&x)); }
    { auto x = fin; x.is_color_or_var_slot = false; assert(!tu_cc_opt_frag_input_mediump_eligible(&x)); }
    { auto x = fin; x.in_linear_or_perspective_mask = false; assert(!tu_cc_opt_frag_input_mediump_eligible(&x)); }
    { auto x = fin; x.has_if_uses = true; assert(!tu_cc_opt_frag_input_mediump_eligible(&x)); }
    { auto x = fin; x.use_count = 0u; assert(!tu_cc_opt_frag_input_mediump_eligible(&x)); }
    { auto x = fin; x.all_uses_non_exact_f2f16 = false; assert(!tu_cc_opt_frag_input_mediump_eligible(&x)); }
}

static void test_barrier_stall_and_flush_elision() {
    // Simulate a 17-IB compositor command buffer (pure texture+blur+composite).
    uint8_t primary = tu_cc_opt_uche_init(true);
    assert(primary == TU_CC_OPT_UCHE_DIRTY_BIT);

    // First inter-pass barrier MUST keep FD_CACHE_CLEAN (cross-CB safety).
    assert(tu_cc_opt_need_ubwc_quirk_cache_clean(true, true, true, true, false, primary));

    // Emitting CACHE_CLEAN inside a render pass does NOT clear dirty bit.
    primary = tu_cc_opt_uche_on_cache_clean_emitted(primary, true);
    assert(primary == TU_CC_OPT_UCHE_DIRTY_BIT);

    // Emitting CACHE_CLEAN outside a render pass clears dirty bit.
    primary = tu_cc_opt_uche_on_cache_clean_emitted(primary, false);
    assert(primary == 0u);

    // Subsequent 16 pure-fragment blur/composite barriers ELIDE ubwc_coherency_quirk clean!
    uint32_t elided = 0u;
    for (uint32_t ib = 1u; ib < 17u; ++ib) {
        assert(!tu_cc_opt_need_ubwc_quirk_cache_clean(true, true, true, true, false, primary));
        ++elided;
    }
    assert(elided == 16u);

    // Kill-switch restores unconditional upstream behavior.
    assert(tu_cc_opt_need_ubwc_quirk_cache_clean(false, true, true, true, false, primary));
    // No quirk or no shader stage never forces clean.
    assert(!tu_cc_opt_need_ubwc_quirk_cache_clean(true, false, true, true, false, TU_CC_OPT_UCHE_DIRTY_BIT));
    assert(!tu_cc_opt_need_ubwc_quirk_cache_clean(true, true, false, true, false, TU_CC_OPT_UCHE_DIRTY_BIT));
    // Barrier inside render pass stays conservatively dirty.
    assert(tu_cc_opt_need_ubwc_quirk_cache_clean(true, true, true, true, true, primary));

    // Secondary CB tracking: clean secondary preserves primary clean state;
    // dirty secondary (compute/SSBO/imageStore) taints primary on merge.
    uint8_t sec_clean = tu_cc_opt_uche_init(false);
    assert(sec_clean == 0u);
    // Barrier recorded inside secondary CB stays conservative.
    assert(tu_cc_opt_need_ubwc_quirk_cache_clean(true, true, true, false, false, sec_clean));
    primary = tu_cc_opt_uche_merge_secondary(primary, sec_clean);
    assert(primary == 0u);

    uint8_t sec_dirty = tu_cc_opt_uche_init(false);
    sec_dirty = tu_cc_opt_uche_on_shader_write(sec_dirty);
    primary = tu_cc_opt_uche_merge_secondary(primary, sec_dirty);
    assert(primary == TU_CC_OPT_UCHE_DIRTY_BIT);
    assert(tu_cc_opt_need_ubwc_quirk_cache_clean(true, true, true, true, false, primary));

    // A8xx post-CCHE double-WFI elision.
    assert(tu_cc_opt_elide_post_cche_wfi(true, 8u, true, false, false, true));
    assert(!tu_cc_opt_elide_post_cche_wfi(false, 8u, true, false, false, true));  // disabled
    assert(!tu_cc_opt_elide_post_cche_wfi(true, 7u, true, false, false, true));   // A7xx
    assert(!tu_cc_opt_elide_post_cche_wfi(true, 6u, true, false, false, true));   // A6xx
    assert(!tu_cc_opt_elide_post_cche_wfi(true, 8u, false, false, false, true));  // no CCHE WFI
    assert(!tu_cc_opt_elide_post_cche_wfi(true, 8u, true, true, false, true));    // RT workaround ran
    assert(!tu_cc_opt_elide_post_cche_wfi(true, 8u, true, false, true, true));    // WAIT_MEM_WRITES between
    assert(!tu_cc_opt_elide_post_cche_wfi(true, 8u, true, false, false, false));  // no WFI requested

    // GMEM oldLayout==UNDEFINED CCU-clean elision.
    assert(tu_cc_opt_elide_undef_ccu_clean(true, true));
    assert(!tu_cc_opt_elide_undef_ccu_clean(true, false));
    assert(!tu_cc_opt_elide_undef_ccu_clean(false, true));
    assert(!tu_cc_opt_elide_undef_ccu_clean(false, false));
}

static void test_autotune_prior_and_steady_throttle() {
    // Draw bucket monotonicity.
    assert(tu_cc_opt_draw_bucket(0u) == 0u);
    assert(tu_cc_opt_draw_bucket(4u) == 0u);
    assert(tu_cc_opt_draw_bucket(5u) == 1u);
    assert(tu_cc_opt_draw_bucket(9u) == 1u);
    assert(tu_cc_opt_draw_bucket(10u) == 2u);
    assert(tu_cc_opt_draw_bucket(23u) == 2u);
    assert(tu_cc_opt_draw_bucket(24u) == 3u);
    assert(tu_cc_opt_draw_bucket(64u) == 4u);

    // Structural signature hash determinism and discrimination.
    assert(tu_cc_opt_hash_rp_signature(nullptr) == 0u);
    tu_cc_opt_rp_signature s1{3504u, 2190u, 1u, 1u, 44u, 6u, tu_cc_opt_draw_bucket(12u)};
    tu_cc_opt_rp_signature s2 = s1;
    const uint64_t h1 = tu_cc_opt_hash_rp_signature(&s1);
    assert(h1 != 0u);
    assert(tu_cc_opt_hash_rp_signature(&s2) == h1);
    s2.width = 2560u;
    assert(tu_cc_opt_hash_rp_signature(&s2) != h1);
    s2 = s1;
    s2.att0_format = 97u; // RGBA16F vs BGRA8
    assert(tu_cc_opt_hash_rp_signature(&s2) != h1);

    // 64-entry structural prior table: cold miss, warm update, EMA convergence, overflow safety.
    tu_cc_opt_prior_table tbl;
    tu_cc_opt_prior_table_init(&tbl);
    assert(tu_cc_opt_prior_table_lookup(&tbl, h1) == 0u);
    assert(tu_cc_opt_prior_table_lookup(nullptr, h1) == 0u);

    tu_cc_opt_prior_table_update(&tbl, h1, 8000000ull);
    assert(tu_cc_opt_prior_table_lookup(&tbl, h1) == 8000000ull);
    tu_cc_opt_prior_table_update(&tbl, h1, 12000000ull);
    // 25% EMA: 8M - 2M + 3M = 9M
    assert(tu_cc_opt_prior_table_lookup(&tbl, h1) == 9000000ull);

    // Cold triple-buffered surface resolves from prior; primary always overrides prior.
    bool used_prior = false;
    assert(tu_cc_opt_resolve_mean_samples(true, 0u, 9000000ull, &used_prior) == 9000000ull);
    assert(used_prior);
    assert(tu_cc_opt_resolve_mean_samples(false, 0u, 9000000ull, &used_prior) == 0u);
    assert(!used_prior);
    assert(tu_cc_opt_resolve_mean_samples(true, 4200000ull, 9000000ull, &used_prior) == 4200000ull);
    assert(!used_prior);

    // Overflow-safe large sample update.
    const uint64_t h_big = tu_cc_opt_hash_rp_signature(&s2);
    tu_cc_opt_prior_table_update(&tbl, h_big, std::numeric_limits<uint64_t>::max() - 3ull);
    tu_cc_opt_prior_table_update(&tbl, h_big, std::numeric_limits<uint64_t>::max() - 3ull);
    assert(tu_cc_opt_prior_table_lookup(&tbl, h_big) > 0u);

    // Decisive margin & draw-count stability checks.
    assert(!tu_cc_opt_bandwidth_is_decisive(0u, 0u));
    assert(tu_cc_opt_bandwidth_is_decisive(0u, 100u));
    assert(tu_cc_opt_bandwidth_is_decisive(200u, 100u));
    assert(tu_cc_opt_bandwidth_is_decisive(100u, 200u));
    assert(!tu_cc_opt_bandwidth_is_decisive(199u, 100u));
    assert(tu_cc_opt_bandwidth_is_decisive(std::numeric_limits<uint64_t>::max(), 1000u));
    assert(!tu_cc_opt_bandwidth_is_decisive(std::numeric_limits<uint64_t>::max(),
                                           std::numeric_limits<uint64_t>::max()));

    assert(!tu_cc_opt_drawcount_stable(0u, 10u));
    assert(!tu_cc_opt_drawcount_stable(10u, 0u));
    assert(tu_cc_opt_drawcount_stable(20u, 20u));
    assert(tu_cc_opt_drawcount_stable(20u, 25u)); // +25%
    assert(tu_cc_opt_drawcount_stable(20u, 15u)); // -25%
    assert(!tu_cc_opt_drawcount_stable(20u, 26u)); // +30%
    assert(!tu_cc_opt_drawcount_stable(20u, 14u)); // -30%

    // Steady-state ZPASS_DONE sampling throttle lifecycle.
    tu_cc_opt_steady_state st{};
    // First 8 samples MUST always sample.
    for (uint32_t i = 0u; i < TU_CC_OPT_STEADY_MIN_SAMPLES; ++i) {
        assert(tu_cc_opt_steady_should_sample(&st, true, true, false, 20u));
        tu_cc_opt_steady_note_decision(&st, 20u, 500000000ull, 100000000ull);
        tu_cc_opt_steady_note_real_sample(&st);
    }

    // Now steady: 15 skipped frames, then 16th re-samples!
    for (uint32_t cycle = 0u; cycle < 2u; ++cycle) {
        for (uint32_t k = 1u; k < TU_CC_OPT_STEADY_STRIDE; ++k) {
            assert(!tu_cc_opt_steady_should_sample(&st, true, true, false, 22u));
        }
        assert(tu_cc_opt_steady_should_sample(&st, true, true, false, 22u));
        tu_cc_opt_steady_note_decision(&st, 22u, 500000000ull, 100000000ull);
    }

    // Draw-count drift (>25%) immediately forces re-sample.
    assert(!tu_cc_opt_steady_should_sample(&st, true, true, false, 22u));
    assert(tu_cc_opt_steady_should_sample(&st, true, true, false, 40u));

    // Non-decisive bandwidth margin immediately forces re-sample.
    tu_cc_opt_steady_note_decision(&st, 40u, 150000000ull, 100000000ull);
    assert(tu_cc_opt_steady_should_sample(&st, true, true, false, 40u));

    // Restore decisive margin, then verify PREEMPT_OPTIMIZE / non-bw / kill-switch force sample.
    tu_cc_opt_steady_note_decision(&st, 40u, 400000000ull, 100000000ull);
    assert(tu_cc_opt_steady_should_sample(&st, false, true, false, 40u));
    assert(tu_cc_opt_steady_should_sample(&st, true, false, false, 40u));
    assert(tu_cc_opt_steady_should_sample(&st, true, true, true, 40u));
    assert(tu_cc_opt_steady_should_sample(nullptr, true, true, false, 40u));
}

static void test_clear_only_tile_fast_path() {
    assert(!tu_cc_opt_clear_only_pass_eligible(nullptr));

    tu_cc_opt_clear_only_input cin{};
    cin.cc_opt_enabled = true;
    cin.scissor_cull_enabled = true;
    cin.has_generic_clear = true;
    cin.chip_gen = 8u;
    cin.hw_binning = false;
    cin.has_fdm = false;
    cin.per_layer_render_area = false;
    cin.subpass_count = 1u;
    cin.num_views = 1u;
    cin.fb_layers = 1u;
    cin.tb_scissor_flags = 2u; // valid union, not disabled
    cin.xfb_used = false;
    cin.has_queries_or_cond_pred = false;
    cin.allow_ib2_skipping = false;
    cin.has_lrz_valid = false;
    cin.has_fsr_attachment = false;
    cin.has_any_load = false;
    cin.has_any_resolve_or_msaa = false;
    cin.has_stored_depth_stencil = false;
    cin.has_stored_color_clear = true;
    cin.has_nonempty_render_area = true;
    cin.has_valid_clamped_box = true;
    assert(tu_cc_opt_clear_only_pass_eligible(&cin));

    // Every single guard must reject when violated.
    { auto x = cin; x.cc_opt_enabled = false; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.scissor_cull_enabled = false; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.has_generic_clear = false; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.chip_gen = 6u; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.hw_binning = true; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.has_fdm = true; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.per_layer_render_area = true; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.subpass_count = 2u; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.num_views = 2u; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.fb_layers = 2u; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.tb_scissor_flags = 3u; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.tb_scissor_flags = 0u; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.xfb_used = true; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.has_queries_or_cond_pred = true; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.allow_ib2_skipping = true; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.has_lrz_valid = true; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.has_fsr_attachment = true; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.has_any_load = true; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.has_any_resolve_or_msaa = true; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.has_stored_depth_stencil = true; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.has_stored_color_clear = false; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.has_nonempty_render_area = false; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }
    { auto x = cin; x.has_valid_clamped_box = false; assert(!tu_cc_opt_clear_only_pass_eligible(&x)); }

    // Tile classification on Adreno 825 3504x2190 RGBA16F grid (320x384 tiles, 11x6 = 66 tiles).
    constexpr uint32_t kTw = 320u, kTh = 384u, kNx = 11u, kNy = 6u, kMaxVp = 16384u;
    // Control Center / modal card occupying [2200, 3400) x [100, 1900):
    // X tiles: 2200/320=6 .. ceil(3400/320)-1=10 -> 5 tiles wide
    // Y tiles: 100/384=0 .. ceil(1900/384)-1=4 -> 5 tiles tall -> 25 full-draw, 41 clear-only!
    uint32_t full_cnt = 0u, clear_cnt = 0u, skip_cnt = 0u;
    for (uint32_t ty = 0u; ty < kNy; ++ty) {
        for (uint32_t tx = 0u; tx < kNx; ++tx) {
            const auto act = tu_cc_opt_classify_tile(
                false, true, kTw, kTh, tx, ty, kMaxVp, 2200u, 100u, 3400u, 1900u);
            if (act == TU_CC_OPT_TILE_FULL_DRAW)
                ++full_cnt;
            else if (act == TU_CC_OPT_TILE_CLEAR_ONLY)
                ++clear_cnt;
            else
                ++skip_cnt;
        }
    }
    assert(full_cnt == 25u);
    assert(clear_cnt == 41u);
    assert(skip_cnt == 0u);

    // Full-skip takes precedence over clear-only if both flags are passed.
    assert(tu_cc_opt_classify_tile(true, true, kTw, kTh, 0u, 0u, kMaxVp, 2200u, 100u, 3400u, 1900u) ==
           TU_CC_OPT_TILE_SKIP);

    // Neither active -> always FULL_DRAW; degenerate/empty box -> always FULL_DRAW.
    assert(tu_cc_opt_classify_tile(false, false, kTw, kTh, 0u, 0u, kMaxVp, 2200u, 100u, 3400u, 1900u) ==
           TU_CC_OPT_TILE_FULL_DRAW);
    assert(tu_cc_opt_classify_tile(false, true, 0u, kTh, 0u, 0u, kMaxVp, 2200u, 100u, 3400u, 1900u) ==
           TU_CC_OPT_TILE_FULL_DRAW);
    assert(tu_cc_opt_classify_tile(false, true, kTw, kTh, 0u, 0u, kMaxVp, 500u, 100u, 500u, 1900u) ==
           TU_CC_OPT_TILE_FULL_DRAW);
}

static void test_patch_embedded_header_identity() {
    const std::string hdr_path = "drivers/gpu/metal/Tb376fcTurnipCcOptPolicy.h";
    const std::string patch_path = "patches/turnip/0008-a825-cc-multitask-execution-opt.patch";

    std::ifstream hf(hdr_path, std::ios::binary);
    assert(hf.good());
    std::ostringstream hss;
    hss << hf.rdbuf();
    const std::string expected = hss.str();
    assert(!expected.empty());

    std::ifstream pf(patch_path, std::ios::binary);
    assert(pf.good());
    std::string line;
    bool in_header = false;
    bool saw_header = false;
    std::string extracted;
    while (std::getline(pf, line)) {
        if (line == "+++ b/src/freedreno/vulkan/tu_cc_opt_policy.h") {
            in_header = true;
            saw_header = true;
            continue;
        }
        if (!in_header)
            continue;
        if (line.rfind("diff --git ", 0) == 0)
            break;
        if (line.rfind("@@ ", 0) == 0)
            continue;
        assert(!line.empty() && line[0] == '+');
        extracted.append(line.substr(1));
        extracted.push_back('\n');
    }
    assert(saw_header);
    assert(extracted == expected);
}

} // namespace

int main() {
    test_shader_tuning_salt();
    test_exact_finite_fp16_constants();
    test_fp16_pushdown_and_narrow_arith();
    test_sam_f16_and_mediump_input_gates();
    test_barrier_stall_and_flush_elision();
    test_autotune_prior_and_steady_throttle();
    test_clear_only_tile_fast_path();
    test_patch_embedded_header_identity();
    std::printf("[PASS] test_turnip_cc_opt: all 8 suites passed (stat_count=%u)\n",
                static_cast<unsigned>(TU_CC_OPT_STAT_COUNT));
    return 0;
}
