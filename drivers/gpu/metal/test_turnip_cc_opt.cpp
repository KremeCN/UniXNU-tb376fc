// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan verification suite for Adreno 825 Turnip execution
// optimizations (fragment FP16/sam.f16/bary.f16 gates, scoped UCHE barrier
// pruning, A8xx double-WFI and GMEM UNDEFINED CCU-clean elision, autotune
// structural prior + steady-state ZPASS_DONE throttle, and Clear+Store
// clear-only tile classification).

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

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
    // Draw bucket monotonicity (fine-grained 5..15 separation: 5..6 / 7..9 / 10..11 / 12..15 / 16..23 / 24..63 / 64+).
    assert(tu_cc_opt_draw_bucket(0u) == 0u);
    assert(tu_cc_opt_draw_bucket(4u) == 0u);
    assert(tu_cc_opt_draw_bucket(5u) == 1u);
    assert(tu_cc_opt_draw_bucket(6u) == 1u);
    assert(tu_cc_opt_draw_bucket(7u) == 2u);
    assert(tu_cc_opt_draw_bucket(9u) == 2u);
    assert(tu_cc_opt_draw_bucket(10u) == 3u);
    assert(tu_cc_opt_draw_bucket(11u) == 3u);
    assert(tu_cc_opt_draw_bucket(12u) == 4u);
    assert(tu_cc_opt_draw_bucket(15u) == 4u);
    assert(tu_cc_opt_draw_bucket(16u) == 5u);
    assert(tu_cc_opt_draw_bucket(23u) == 5u);
    assert(tu_cc_opt_draw_bucket(24u) == 6u);
    assert(tu_cc_opt_draw_bucket(63u) == 6u);
    assert(tu_cc_opt_draw_bucket(64u) == 7u);

    // Draw-bandwidth bucket monotonicity & opaque vs blended discrimination.
    assert(tu_cc_opt_draw_bw_bucket(0u) == 0u);
    assert(tu_cc_opt_draw_bw_bucket(4u) == 1u);   // opaque BGRA8 (4 B/px)
    assert(tu_cc_opt_draw_bw_bucket(5u) == 2u);   // mixed blend+opaque BGRA8
    assert(tu_cc_opt_draw_bw_bucket(7u) == 2u);   // mostly blended BGRA8 (same bucket as pure 8!)
    assert(tu_cc_opt_draw_bw_bucket(8u) == 2u);   // blended BGRA8 (8 B/px)
    assert(tu_cc_opt_draw_bw_bucket(9u) == 3u);
    assert(tu_cc_opt_draw_bw_bucket(16u) == 3u);  // blended RGBA16F (16 B/px)
    assert(tu_cc_opt_draw_bw_bucket(17u) == 4u);  // heavy MRT/DS

    // Structural signature hash determinism and discrimination.
    static_assert(TU_CC_OPT_PRIOR_TABLE_SIZE == 256u, "prior table must have 256 slots");
    static_assert(TU_CC_OPT_PRIOR_TABLE_MASK == 255u, "prior table mask must match 256 slots");
    assert(tu_cc_opt_hash_rp_signature(nullptr) == 0u);
    tu_cc_opt_rp_signature s1{
        3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(12u), 0x12340aecU, tu_cc_opt_draw_bw_bucket(8u)};
    tu_cc_opt_rp_signature s2 = s1;
    const uint64_t h1 = tu_cc_opt_hash_rp_signature(&s1);
    assert(h1 != 0u);
    assert(tu_cc_opt_hash_rp_signature(&s2) == h1);
    s2.width = 2560u;
    assert(tu_cc_opt_hash_rp_signature(&s2) != h1);
    s2 = s1;
    s2.att0_format = 97u; // RGBA16F vs BGRA8
    assert(tu_cc_opt_hash_rp_signature(&s2) != h1);

    // Identical 3504x2190 BGRA8 LOAD+STORE geometry and draw_bucket MUST still
    // separate distinct fragment shaders and opaque vs blended passes so sparse
    // overlays (0x7ab / 0xd7c / 0x1c8) never cross-pollute full-screen glass
    // composites (0x39b / 0xaec / 0xbf0).
    tu_cc_opt_rp_signature s_39b{
        3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(4u), 0xaaaa039bU, tu_cc_opt_draw_bw_bucket(8u)};
    tu_cc_opt_rp_signature s_7ab{
        3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(4u), 0xbbbb07abU, tu_cc_opt_draw_bw_bucket(8u)};
    tu_cc_opt_rp_signature s_aec{
        3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(7u), 0xcccc0aecU, tu_cc_opt_draw_bw_bucket(8u)};
    tu_cc_opt_rp_signature s_d7c{
        3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(7u), 0xdddd0d7cU, tu_cc_opt_draw_bw_bucket(8u)};
    tu_cc_opt_rp_signature s_aec_opaque = s_aec;
    s_aec_opaque.draw_bw_bucket = tu_cc_opt_draw_bw_bucket(4u);

    const uint64_t h_39b = tu_cc_opt_hash_rp_signature(&s_39b);
    const uint64_t h_7ab = tu_cc_opt_hash_rp_signature(&s_7ab);
    const uint64_t h_aec = tu_cc_opt_hash_rp_signature(&s_aec);
    const uint64_t h_d7c = tu_cc_opt_hash_rp_signature(&s_d7c);
    const uint64_t h_aec_op = tu_cc_opt_hash_rp_signature(&s_aec_opaque);
    assert(h_39b != h_7ab);
    assert(h_aec != h_d7c);
    assert(h_aec != h_aec_op);

    // 256-entry structural prior table: cold miss, warm update, EMA convergence,
    // zero cross-pollution across distinct shaders, overflow safety.
    tu_cc_opt_prior_table tbl;
    tu_cc_opt_prior_table_init(&tbl);
    assert(tu_cc_opt_prior_table_lookup(&tbl, h1) == 0u);
    assert(tu_cc_opt_prior_table_lookup(nullptr, h1) == 0u);

    // Train high-overdraw glass composite (0xaec, 25M samples) and verify sparse
    // UI pass in the same draw_bucket (0xd7c) still gets a cold miss (0), not 25M;
    // then train 0xd7c (500K samples) and verify 0xaec is untouched (no reverse pollution!).
    tu_cc_opt_prior_table_update(&tbl, h_aec, 25000000ull);
    assert(tu_cc_opt_prior_table_lookup(&tbl, h_aec) == 25000000ull);
    assert(tu_cc_opt_prior_table_lookup(&tbl, h_d7c) == 0u);
    assert(tu_cc_opt_prior_table_lookup(&tbl, h_aec_op) == 0u);
    tu_cc_opt_prior_table_update(&tbl, h_d7c, 500000ull);
    assert(tu_cc_opt_prior_table_lookup(&tbl, h_d7c) == 500000ull);
    assert(tu_cc_opt_prior_table_lookup(&tbl, h_aec) == 25000000ull);

    // Same check for 0x39b (full-screen 10M) vs 0x7ab (sparse 300K) in draw_bucket 0.
    tu_cc_opt_prior_table_update(&tbl, h_39b, 10000000ull);
    assert(tu_cc_opt_prior_table_lookup(&tbl, h_7ab) == 0u);
    tu_cc_opt_prior_table_update(&tbl, h_7ab, 300000ull);
    assert(tu_cc_opt_prior_table_lookup(&tbl, h_39b) == 10000000ull);
    assert(tu_cc_opt_prior_table_lookup(&tbl, h_7ab) == 300000ull);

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

static void test_linear_scanout_key_isolation_and_stride() {
    static_assert(sizeof(tu_cc_opt_steady_state) == 24u,
                  "tu_cc_opt_steady_state size must remain 24 B");

    // 1. Eligibility matrix for slot-independent linear scanout primary keying.
    assert(!tu_cc_opt_linear_scanout_key_eligible(nullptr));
    tu_cc_opt_linear_scanout_key_input kin{};
    kin.cc_opt_enabled = true;
    kin.bandwidth_algo_only = true;
    kin.has_preempt_key_opt = false;
    kin.is_linear_non_ubwc = true;
    kin.per_layer_render_area = false;
    kin.subpass_count = 1u;
    kin.attachment_count = 1u;
    kin.samples = 1u;
    kin.layers = 1u;
    kin.is_depth_stencil = false;
    kin.store = true;
    kin.will_be_resolved = false;
    kin.fs_hash = 0xCCCC0AECu;
    kin.pass_pixel_count = 3504ull * 2190ull;
    assert(tu_cc_opt_linear_scanout_key_eligible(&kin));

    // Exact 1,000,000 px boundary accepted; 999,999 px rejected.
    {
        auto b = kin;
        b.pass_pixel_count = TU_CC_OPT_LINEAR_SCANOUT_MIN_PIXELS;
        assert(tu_cc_opt_linear_scanout_key_eligible(&b));
        b.pass_pixel_count = TU_CC_OPT_LINEAR_SCANOUT_MIN_PIXELS - 1u;
        assert(!tu_cc_opt_linear_scanout_key_eligible(&b));
    }

    // Every single safety guard rejects independently.
    { auto x = kin; x.cc_opt_enabled = false; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }
    { auto x = kin; x.bandwidth_algo_only = false; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }
    { auto x = kin; x.has_preempt_key_opt = true; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }
    { auto x = kin; x.is_linear_non_ubwc = false; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }
    { auto x = kin; x.per_layer_render_area = true; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }
    { auto x = kin; x.subpass_count = 2u; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }
    { auto x = kin; x.attachment_count = 2u; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }
    { auto x = kin; x.samples = 4u; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }
    { auto x = kin; x.layers = 2u; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }
    { auto x = kin; x.is_depth_stencil = true; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }
    { auto x = kin; x.store = false; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }
    { auto x = kin; x.will_be_resolved = true; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }
    { auto x = kin; x.fs_hash = 0u; assert(!tu_cc_opt_linear_scanout_key_eligible(&x)); }

    // 2. Pass isolation on 3504x2190 linear scanout RT:
    //    sparse sig=0x853 (drw=3-4) and sig=0x7ab (drw=3) MUST NOT collide with
    //    full-screen sig=0xaec (drw=6), sig=0x39b (drw=4), or sig=0xe33 (drw=14).
    assert(tu_cc_opt_hash_linear_scanout_rp_key(nullptr) == 0u);
    const tu_cc_opt_rp_signature sig_853_3{
        3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(3u), 0x11110853u, tu_cc_opt_draw_bw_bucket(8u)};
    const tu_cc_opt_rp_signature sig_853_4{
        3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(4u), 0x11110853u, tu_cc_opt_draw_bw_bucket(8u)};
    const tu_cc_opt_rp_signature sig_7ab_3{
        3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(3u), 0x222207ABu, tu_cc_opt_draw_bw_bucket(8u)};
    const tu_cc_opt_rp_signature sig_39b_4{
        3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(4u), 0x3333039Bu, tu_cc_opt_draw_bw_bucket(8u)};
    const tu_cc_opt_rp_signature sig_aec_6{
        3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(6u), 0x44440AECu, tu_cc_opt_draw_bw_bucket(8u)};
    const tu_cc_opt_rp_signature sig_e33_14{
        3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(14u), 0x55550E33u, tu_cc_opt_draw_bw_bucket(8u)};

    const uint64_t k_853_3 = tu_cc_opt_hash_linear_scanout_rp_key(&sig_853_3);
    const uint64_t k_853_4 = tu_cc_opt_hash_linear_scanout_rp_key(&sig_853_4);
    const uint64_t k_7ab_3 = tu_cc_opt_hash_linear_scanout_rp_key(&sig_7ab_3);
    const uint64_t k_39b_4 = tu_cc_opt_hash_linear_scanout_rp_key(&sig_39b_4);
    const uint64_t k_aec_6 = tu_cc_opt_hash_linear_scanout_rp_key(&sig_aec_6);
    const uint64_t k_e33_14 = tu_cc_opt_hash_linear_scanout_rp_key(&sig_e33_14);

    // Non-zero and domain-separated from structural prior table hash.
    assert(k_aec_6 != 0u);
    assert(k_aec_6 != tu_cc_opt_hash_rp_signature(&sig_aec_6));

    // sig=0x853 stays unified across 3-4 draws (same bucket), isolated from every other shader.
    assert(k_853_3 == k_853_4);
    const std::set<uint64_t> distinct_keys{k_853_3, k_7ab_3, k_39b_4, k_aec_6, k_e33_14};
    assert(distinct_keys.size() == 5u);

    // 3. Triple-buffered swapchain slot sharing: sig=0xaec (drw=6) carries NO attachment IOVA,
    //    so all 3 swapchain slots share ONE primary rp_history key (and tolerate minor draw/blend jitter).
    const tu_cc_opt_rp_signature sig_aec_slot2 = sig_aec_6;
    tu_cc_opt_rp_signature sig_aec_slot3 = sig_aec_6;
    sig_aec_slot3.draw_bucket = tu_cc_opt_draw_bucket(5u);
    sig_aec_slot3.draw_bw_bucket = tu_cc_opt_draw_bw_bucket(7u);
    assert(tu_cc_opt_hash_linear_scanout_rp_key(&sig_aec_slot2) == k_aec_6);
    assert(tu_cc_opt_hash_linear_scanout_rp_key(&sig_aec_slot3) == k_aec_6);

    // 3b. Regression guard: Multitask sparse overlays (0xbf0 d=12, 0xaec d=7) MUST NEVER
    //     collide with full-screen composites (0xbf0 d=10, 0xaec d=6) in linear scanout
    //     rp_history or structural priors, via both fine draw buckets and the small-scissor flag.
    {
        const tu_cc_opt_rp_signature sig_bf0_10{
            3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(10u), 0x66660BF0u, tu_cc_opt_draw_bw_bucket(8u)};
        const tu_cc_opt_rp_signature sig_bf0_12{
            3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(12u), 0x66660BF0u, tu_cc_opt_draw_bw_bucket(8u)};
        assert(sig_bf0_10.draw_bucket != sig_bf0_12.draw_bucket);
        assert(tu_cc_opt_hash_linear_scanout_rp_key(&sig_bf0_10) !=
               tu_cc_opt_hash_linear_scanout_rp_key(&sig_bf0_12));
        assert(tu_cc_opt_hash_rp_signature(&sig_bf0_10) !=
               tu_cc_opt_hash_rp_signature(&sig_bf0_12));

        // 0xbf0 d=7,8,9 remain unified in bucket 2 and isolated from both d=6 and d=10.
        const tu_cc_opt_rp_signature sig_bf0_7{
            3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(7u), 0x66660BF0u, tu_cc_opt_draw_bw_bucket(8u)};
        const tu_cc_opt_rp_signature sig_bf0_9{
            3504u, 2190u, 1u, 1u, 44u, 5u, tu_cc_opt_draw_bucket(9u), 0x66660BF0u, tu_cc_opt_draw_bw_bucket(8u)};
        assert(tu_cc_opt_hash_linear_scanout_rp_key(&sig_bf0_7) ==
               tu_cc_opt_hash_linear_scanout_rp_key(&sig_bf0_9));
        assert(tu_cc_opt_hash_linear_scanout_rp_key(&sig_bf0_7) !=
               tu_cc_opt_hash_linear_scanout_rp_key(&sig_bf0_10));

        // 0xaec d=6 (full-screen) vs 0xaec d=7 (tiny sparse overlay) MUST separate.
        tu_cc_opt_rp_signature sig_aec_7 = sig_aec_6;
        sig_aec_7.draw_bucket = tu_cc_opt_draw_bucket(7u);
        assert(sig_aec_6.draw_bucket != sig_aec_7.draw_bucket);
        assert(tu_cc_opt_hash_linear_scanout_rp_key(&sig_aec_6) !=
               tu_cc_opt_hash_linear_scanout_rp_key(&sig_aec_7));
        assert(tu_cc_opt_hash_rp_signature(&sig_aec_6) !=
               tu_cc_opt_hash_rp_signature(&sig_aec_7));

        // Even with identical shader and draw_bucket, a tiny-scissor (<25% area) pass
        // MUST separate from a full-screen pass via TU_CC_OPT_ATT0_FLAG_SMALL_SCISSOR.
        tu_cc_opt_rp_signature sig_bf0_10_small = sig_bf0_10;
        sig_bf0_10_small.att0_flags |= TU_CC_OPT_ATT0_FLAG_SMALL_SCISSOR;
        assert(tu_cc_opt_hash_linear_scanout_rp_key(&sig_bf0_10_small) !=
               tu_cc_opt_hash_linear_scanout_rp_key(&sig_bf0_10));
        tu_cc_opt_rp_signature sig_aec_6_small = sig_aec_6;
        sig_aec_6_small.att0_flags |= TU_CC_OPT_ATT0_FLAG_SMALL_SCISSOR;
        assert(tu_cc_opt_hash_linear_scanout_rp_key(&sig_aec_6_small) != k_aec_6);

        // Small-scissor coverage classifier (<25% of render area).
        // Valid union (tb_scissor_flags == 2):
        assert(tu_cc_opt_scissor_is_small_coverage(2u, 0u, 0u, 3504u, 2190u, 0u, 0u, 3504u, 100u));     // 4.6% -> small
        assert(tu_cc_opt_scissor_is_small_coverage(2u, 0u, 0u, 3504u, 2190u, 100u, 100u, 500u, 500u));  // 2.1% -> small
        assert(tu_cc_opt_scissor_is_small_coverage(2u, 0u, 0u, 100u, 100u, 0u, 0u, 49u, 50u));          // 2450 < 2500 -> small
        assert(!tu_cc_opt_scissor_is_small_coverage(2u, 0u, 0u, 100u, 100u, 0u, 0u, 50u, 50u));         // 2500 == 25% -> not small
        assert(!tu_cc_opt_scissor_is_small_coverage(2u, 0u, 0u, 3504u, 2190u, 0u, 0u, 3504u, 2190u));   // 100% -> not small
        assert(tu_cc_opt_scissor_is_small_coverage(2u, 0u, 0u, 3504u, 2190u, 4000u, 0u, 4500u, 100u));  // disjoint -> 0% -> small
        // Invalidated (bit 0 set), unset (bit 1 clear), or empty render area -> conservative false.
        assert(!tu_cc_opt_scissor_is_small_coverage(3u, 0u, 0u, 3504u, 2190u, 0u, 0u, 10u, 10u));
        assert(!tu_cc_opt_scissor_is_small_coverage(1u, 0u, 0u, 3504u, 2190u, 0u, 0u, 10u, 10u));
        assert(!tu_cc_opt_scissor_is_small_coverage(0u, 0u, 0u, 3504u, 2190u, 0u, 0u, 10u, 10u));
        assert(!tu_cc_opt_scissor_is_small_coverage(2u, 0u, 0u, 0u, 2190u, 0u, 0u, 10u, 10u));
        assert(!tu_cc_opt_scissor_is_small_coverage(2u, 0u, 0u, 1u, 1u, 0u, 0u, 1u, 1u));
    }

    // Distinct render area, format, load/store flags, or opaque vs blended MUST separate.
    { auto x = sig_aec_6; x.width = 2560u; assert(tu_cc_opt_hash_linear_scanout_rp_key(&x) != k_aec_6); }
    { auto x = sig_aec_6; x.att0_format = 97u; assert(tu_cc_opt_hash_linear_scanout_rp_key(&x) != k_aec_6); }
    { auto x = sig_aec_6; x.att0_flags = 4u; assert(tu_cc_opt_hash_linear_scanout_rp_key(&x) != k_aec_6); }
    { auto x = sig_aec_6; x.draw_bw_bucket = tu_cc_opt_draw_bw_bucket(4u); assert(tu_cc_opt_hash_linear_scanout_rp_key(&x) != k_aec_6); }

    // 4. Steady-state ZPASS_DONE stride tightening:
    //    - Large linear non-UBWC SYSMEM with >=5 draws (sig=0xaec drw=6) -> stride=4.
    //    - Large linear non-UBWC GMEM with >=5 draws -> stride=16.
    //    - Large linear non-UBWC SYSMEM with <5 draws (sig=0x853 drw=3-4) -> stride=16.
    //    - Small / UBWC / tiled SYSMEM with >=5 draws -> stride=16.
    tu_cc_opt_steady_state st_aec{};
    for (uint32_t i = 0u; i < TU_CC_OPT_STEADY_MIN_SAMPLES; ++i) {
        assert(tu_cc_opt_steady_should_sample_for_pass(&st_aec, true, true, false, 6u, true));
        // Decisive low-coverage SYSMEM (10 MB sysmem <= 70 MB gmem).
        tu_cc_opt_steady_note_decision(&st_aec, 6u, 10000000ull, 70000000ull);
        tu_cc_opt_steady_note_real_sample(&st_aec);
    }
    assert(st_aec.last_mode_sysmem == 1u);
    assert(tu_cc_opt_steady_effective_stride(&st_aec, true, 6u) == TU_CC_OPT_STEADY_LINEAR_SYSMEM_STRIDE);
    assert(tu_cc_opt_steady_effective_stride(&st_aec, true, 5u) == TU_CC_OPT_STEADY_LINEAR_SYSMEM_STRIDE);
    assert(tu_cc_opt_steady_effective_stride(&st_aec, true, 4u) == TU_CC_OPT_STEADY_STRIDE);
    assert(tu_cc_opt_steady_effective_stride(&st_aec, true, 3u) == TU_CC_OPT_STEADY_STRIDE);
    assert(tu_cc_opt_steady_effective_stride(&st_aec, false, 6u) == TU_CC_OPT_STEADY_STRIDE);
    assert(tu_cc_opt_steady_effective_stride(nullptr, true, 6u) == TU_CC_OPT_STEADY_STRIDE);

    // Verify 3 skipped frames + 4th re-sample across 2 steady cycles on large linear SYSMEM (drw=6).
    for (uint32_t cycle = 0u; cycle < 2u; ++cycle) {
        for (uint32_t k = 1u; k < TU_CC_OPT_STEADY_LINEAR_SYSMEM_STRIDE; ++k) {
            assert(!tu_cc_opt_steady_should_sample_for_pass(&st_aec, true, true, false, 6u, true));
        }
        assert(tu_cc_opt_steady_should_sample_for_pass(&st_aec, true, true, false, 6u, true));
        tu_cc_opt_steady_note_decision(&st_aec, 6u, 10000000ull, 70000000ull);
    }

    // Coverage ramp breaks decisive 2x margin -> immediately samples every frame until GMEM settles!
    tu_cc_opt_steady_note_decision(&st_aec, 6u, 50000000ull, 72000000ull);
    assert(st_aec.last_decision_decisive == 0u);
    assert(tu_cc_opt_steady_should_sample_for_pass(&st_aec, true, true, false, 6u, true));
    assert(tu_cc_opt_steady_should_sample_for_pass(&st_aec, true, true, false, 6u, true));

    // Once decisively in GMEM (200 MB sysmem > 88 MB gmem): symmetric stride=4
    // stays active on large linear non-UBWC passes (>=5 draws) so GMEM->SYSMEM
    // cooldown transitions adapt within <=4 frames instead of ~100 frames!
    tu_cc_opt_steady_note_decision(&st_aec, 6u, 200000000ull, 88000000ull);
    assert(st_aec.last_mode_sysmem == 0u);
    assert(st_aec.last_decision_decisive == 1u);
    assert(tu_cc_opt_steady_effective_stride(&st_aec, true, 6u) == TU_CC_OPT_STEADY_LINEAR_STRIDE);
    for (uint32_t k = 1u; k < TU_CC_OPT_STEADY_LINEAR_STRIDE; ++k) {
        assert(!tu_cc_opt_steady_should_sample_for_pass(&st_aec, true, true, false, 6u, true));
    }
    assert(tu_cc_opt_steady_should_sample_for_pass(&st_aec, true, true, false, 6u, true));

    // Sparse <5-draw linear GMEM/SYSMEM pass (sig=0x853 drw=3) stays at stride=16!
    tu_cc_opt_steady_state st_853{};
    for (uint32_t i = 0u; i < TU_CC_OPT_STEADY_MIN_SAMPLES; ++i) {
        assert(tu_cc_opt_steady_should_sample_for_pass(&st_853, true, true, false, 3u, true));
        tu_cc_opt_steady_note_decision(&st_853, 3u, 500000ull, 68000000ull);
        tu_cc_opt_steady_note_real_sample(&st_853);
    }
    for (uint32_t k = 1u; k < TU_CC_OPT_STEADY_STRIDE; ++k) {
        assert(!tu_cc_opt_steady_should_sample_for_pass(&st_853, true, true, false, 3u, true));
    }
    assert(tu_cc_opt_steady_should_sample_for_pass(&st_853, true, true, false, 3u, true));

    // Small or UBWC pass with >=5 draws stays at stride=16 in BOTH SYSMEM and GMEM!
    tu_cc_opt_steady_state st_ubwc{};
    for (uint32_t i = 0u; i < TU_CC_OPT_STEADY_MIN_SAMPLES; ++i) {
        assert(tu_cc_opt_steady_should_sample_for_pass(&st_ubwc, true, true, false, 6u, false));
        tu_cc_opt_steady_note_decision(&st_ubwc, 6u, 10000000ull, 70000000ull);
        tu_cc_opt_steady_note_real_sample(&st_ubwc);
    }
    for (uint32_t k = 1u; k < TU_CC_OPT_STEADY_STRIDE; ++k) {
        assert(!tu_cc_opt_steady_should_sample_for_pass(&st_ubwc, true, true, false, 6u, false));
    }
    assert(tu_cc_opt_steady_should_sample_for_pass(&st_ubwc, true, true, false, 6u, false));

    // 5. Regime-shift (>40% sample divergence) & idle-gap (>500 ms) fast-adapt breakout.
    // 5a. Exact 40% divergence boundary & overflow safety.
    assert(!tu_cc_opt_sample_regime_shifted(0u, 10000000u));
    assert(!tu_cc_opt_sample_regime_shifted(100u, 100u));
    assert(!tu_cc_opt_sample_regime_shifted(100u, 140u)); // exact +40%
    assert(tu_cc_opt_sample_regime_shifted(100u, 141u));  // +41% -> shifted
    assert(!tu_cc_opt_sample_regime_shifted(100u, 60u));  // exact -40%
    assert(tu_cc_opt_sample_regime_shifted(100u, 59u));   // -41% -> shifted
    assert(tu_cc_opt_sample_regime_shifted(100u, 0u));    // -100% -> shifted
    assert(!tu_cc_opt_sample_regime_shifted(UINT64_MAX - 10u, UINT64_MAX - 10u));
    assert(tu_cc_opt_sample_regime_shifted(1000u, UINT64_MAX));
    assert(tu_cc_opt_sample_regime_shifted(UINT64_MAX, 1000u));

    // 5b. Exact 500 ms idle-gap boundary & monotonic guard.
    assert(!tu_cc_opt_steady_idle_gap_exceeded(0u, 1000000000ull));
    assert(!tu_cc_opt_steady_idle_gap_exceeded(1000000000ull, 1000000000ull));
    assert(!tu_cc_opt_steady_idle_gap_exceeded(1000000000ull, 500000000ull));
    assert(!tu_cc_opt_steady_idle_gap_exceeded(1000000000ull, 1000000000ull + TU_CC_OPT_STEADY_IDLE_BREAKOUT_NS));
    assert(tu_cc_opt_steady_idle_gap_exceeded(1000000000ull, 1000000000ull + TU_CC_OPT_STEADY_IDLE_BREAKOUT_NS + 1ull));

    // 5c. End-to-end GMEM->SYSMEM cooldown (symmetric stride=4 + >40% fast-adapt alpha=0.5):
    //     full-screen 10M px settling to 2.5M px flips below 5.5M crossover in <=8 passes
    //     (vs ~100 passes with asymmetric stride=16 and alpha=0.1).
    {
        tu_cc_opt_steady_state st{};
        double ema = 10000000.0;
        uint64_t ts = 1000000000ull; // 1.0 s
        for (uint32_t i = 0u; i < TU_CC_OPT_STEADY_MIN_SAMPLES; ++i) {
            ts += 8333333ull; // 120 Hz
            assert(tu_cc_opt_steady_should_sample_for_pass_at(&st, true, true, false, 6u, true, ts));
            tu_cc_opt_steady_note_decision(&st, 6u, 200000000ull, 88000000ull);
            const bool fast = tu_cc_opt_steady_note_real_sample_ex(&st, true, (uint64_t)ema, 10000000u);
            assert(!fast);
        }
        assert(st.last_mode_sysmem == 0u && st.fast_adapt_remaining == 0u);

        uint32_t passes_to_flip = 0u;
        for (uint32_t p = 1u; p <= 20u; ++p) {
            ts += 8333333ull;
            const bool sampled =
                tu_cc_opt_steady_should_sample_for_pass_at(&st, true, true, false, 6u, true, ts);
            if (sampled) {
                const bool fast =
                    tu_cc_opt_steady_note_real_sample_ex(&st, true, (uint64_t)ema, 2500000u);
                const double a = fast ? 0.5 : 0.1;
                ema = (1.0 - a) * ema + a * 2500000.0;
            }
            if (ema <= 5500000.0 && passes_to_flip == 0u) {
                passes_to_flip = p;
                break;
            }
        }
        assert(passes_to_flip > 0u && passes_to_flip <= 6u);
    }

    // 5d. End-to-end >500 ms idle-gap SYSMEM->GMEM breakout:
    //     returning after a 7.2 s gap forces sampling on pass #1 immediately and
    //     fast-adapts alpha=0.5 so pass #2 already crosses into GMEM.
    {
        tu_cc_opt_steady_state st{};
        double ema = 2000000.0;
        uint64_t ts = 2000000000ull;
        for (uint32_t i = 0u; i < TU_CC_OPT_STEADY_MIN_SAMPLES; ++i) {
            ts += 8333333ull;
            assert(tu_cc_opt_steady_should_sample_for_pass_at(&st, true, true, false, 6u, true, ts));
            tu_cc_opt_steady_note_decision(&st, 6u, 15000000ull, 75000000ull);
            assert(!tu_cc_opt_steady_note_real_sample_ex(&st, true, (uint64_t)ema, 2000000u));
        }
        // Skip 1 steady frame (skip_counter == 1, normally would skip 2 more frames).
        ts += 8333333ull;
        assert(!tu_cc_opt_steady_should_sample_for_pass_at(&st, true, true, false, 6u, true, ts));
        assert(st.skip_counter == 1u);

        // 7.2 s idle gap -> MUST break out on the very first frame!
        ts += 7200000000ull;
        assert(tu_cc_opt_steady_should_sample_for_pass_at(&st, true, true, false, 6u, true, ts));
        assert(st.skip_counter == 0u);
        assert(st.fast_adapt_remaining == TU_CC_OPT_STEADY_FAST_ADAPT_SAMPLES);

        // Real sample from pass #1 (12M px vs stale 2M EMA) fast-adapts with alpha=0.5 -> 7M!
        const bool fast1 = tu_cc_opt_steady_note_real_sample_ex(&st, true, (uint64_t)ema, 12000000u);
        assert(fast1);
        ema = 0.5 * ema + 0.5 * 12000000.0;
        assert(ema >= 7000000.0);

        // Next 4 settled samples drain fast_adapt_remaining cleanly back to 0.
        for (uint32_t k = 0u; k < TU_CC_OPT_STEADY_FAST_ADAPT_SAMPLES; ++k) {
            ts += 8333333ull;
            assert(tu_cc_opt_steady_should_sample_for_pass_at(&st, true, true, false, 6u, true, ts));
            assert(tu_cc_opt_steady_note_real_sample_ex(&st, true, (uint64_t)ema, (uint64_t)ema));
        }
        assert(st.fast_adapt_remaining == 0u);
        // Kill-switch disables fast-adapt.
        assert(!tu_cc_opt_steady_note_real_sample_ex(&st, false, 1000u, 10000000u));
        assert(!tu_cc_opt_steady_note_real_sample_ex(nullptr, true, 1000u, 10000000u));
    }

    // 5e. Small / UBWC passes (is_large_linear_non_ubwc == false) MUST stay pinned
    //     at stride=16 without triggering >500 ms idle breakout or >40% fast-adapt
    //     breakout (preventing extra trailing autotune submit-fence IBs on scrolling
    //     UBWC passes while preserving 100% of large-linear breakout behavior).
    {
        tu_cc_opt_steady_state st_small{};
        uint64_t ts = 3000000000ull;
        for (uint32_t i = 0u; i < TU_CC_OPT_STEADY_MIN_SAMPLES; ++i) {
            ts += 8333333ull;
            assert(tu_cc_opt_steady_should_sample_for_pass_at(&st_small, true, true, false, 6u, false, ts));
            tu_cc_opt_steady_note_decision(&st_small, 6u, 500000ull, 20000000ull);
            assert(!tu_cc_opt_steady_note_real_sample_ex(&st_small, true, 100000u, 100000u));
        }
        assert(st_small.last_is_large_linear == 0u);
        assert(st_small.fast_adapt_remaining == 0u);

        // Even a >40% sample swing on a small/UBWC pass MUST NOT arm fast-adapt.
        assert(!tu_cc_opt_steady_note_real_sample_ex(&st_small, true, 100000u, 500000u));
        assert(st_small.fast_adapt_remaining == 0u);

        // Even a 7.2 s idle gap MUST NOT break stride=16 on a small/UBWC pass.
        ts += 7200000000ull;
        for (uint32_t k = 1u; k < TU_CC_OPT_STEADY_STRIDE; ++k) {
            assert(!tu_cc_opt_steady_should_sample_for_pass_at(&st_small, true, true, false, 6u, false, ts));
            ts += 8333333ull;
        }
        assert(tu_cc_opt_steady_should_sample_for_pass_at(&st_small, true, true, false, 6u, false, ts));
        assert(st_small.fast_adapt_remaining == 0u);
    }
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

    // Verify 0008 wires linear scanout primary keying and stride-aware sampling in tu_autotune.cc.
    std::ifstream pf_all(patch_path, std::ios::binary);
    assert(pf_all.good());
    std::ostringstream pss;
    pss << pf_all.rdbuf();
    const std::string patch_text = pss.str();
    assert(patch_text.find("tu_cc_opt_linear_scanout_key_eligible") != std::string::npos);
    assert(patch_text.find("tu_cc_opt_hash_linear_scanout_rp_key") != std::string::npos);
    assert(patch_text.find("tu_cc_opt_steady_should_sample_for_pass") != std::string::npos);
    assert(patch_text.find("tu_cc_opt_scissor_is_small_coverage") != std::string::npos);
    assert(patch_text.find("TU_CC_OPT_ATT0_FLAG_SMALL_SCISSOR") != std::string::npos);
}

// ============================================================================
// Suites 9-14: Per-Render-Pass 19.2 MHz GPU Timestamp Span, Causal Metal CB <->
// KMD Fence Binding (20), and One-Time Per-sig12 IR3 Shader Meta (21) (Patch 0007).
// Mirrors src/freedreno/vulkan/tu_perf_rp_span.h verbatim (verified by Suites 12 & 14).
// ============================================================================
namespace rp_span {

static constexpr uint16_t kEvtRenderPassStats     = 15u;
static constexpr uint16_t kEvtRenderPassGpuSpan   = 18u;
static constexpr uint16_t kEvtMetalCbFenceBind    = 20u;
static constexpr uint16_t kEvtShaderMeta          = 21u;
static constexpr uint32_t kStatusFullBit          = 0x00000001u;
static constexpr uint32_t kStatusGenShift         = 8u;
static constexpr uint32_t kStatusGenMask          = 0x00FFFFFFu;

static constexpr uint16_t kFlagGpuClk             = 0x0020u;
static constexpr uint16_t kRpFlagGmem             = 0x0100u;
static constexpr uint16_t kRpFlagSysmem           = 0x0200u;
static constexpr uint16_t kRpFlagLoad             = 0x0400u;
static constexpr uint16_t kRpFlagStore            = 0x0800u;
static constexpr uint16_t kRpFlagMask             = 0x0F00u;
static constexpr uint16_t kRpFlagUbwcColor        = 0x1000u;
static constexpr uint16_t kRpFlagBlendEn          = 0x2000u;
static constexpr uint16_t kRpFlagHasDepth         = 0x4000u;
static constexpr uint16_t kRpFlagPassFlagsV2      = 0x8000u;
static constexpr uint16_t kRpSpanFlagMask         = 0xFF00u;

static constexpr uint16_t kBindFlagCoalesced      = 0x0100u;
static constexpr uint32_t kCbBindMaxUnique        = 16u;

static constexpr uint16_t kShaderFlagStaticV2     = 0x0080u;
static constexpr uint16_t kShaderFlagGmem         = 0x0100u;
static constexpr uint16_t kShaderFlagHasDepth     = 0x0200u;
static constexpr uint16_t kShaderFlagBlendEn      = 0x0400u;
static constexpr uint16_t kShaderFlagHasSpills    = 0x0800u;
static constexpr uint16_t kShaderFlagLoadOpLoad   = 0x1000u;
static constexpr uint16_t kShaderFlagStoreOpStore = 0x2000u;
static constexpr uint16_t kShaderFlagIsCompute    = 0x4000u;
static constexpr uint16_t kShaderFlagUbwcColor    = 0x8000u;
static constexpr uint16_t kShaderFlagMask         = 0xFF00u;
static constexpr uint16_t kShaderFlagStaticMask   = kShaderFlagHasSpills | kShaderFlagIsCompute;
static constexpr uint32_t kShaderSigBitmapWords   = 64u;
static constexpr uint32_t kShaderDedupSlots       = 1024u;
static constexpr uint32_t kShaderDedupMask        = kShaderDedupSlots - 1u;

static constexpr uint64_t kGpuClkHz               = 19200000ull;
static constexpr uint64_t kTimebaseHz             = 24000000ull;
static constexpr uint32_t kDefaultMinUs           = 150u;
static constexpr uint32_t kMaxValidUs             = 500000u;
static constexpr uint64_t kMaxValidTicks          = 9600000ull;
static constexpr uint32_t kTicks24Max             = 0xFFFFFFu;
static constexpr uint64_t kMaxTsAge24m            = kTimebaseHz * 4ull;
static constexpr uint64_t kStaleSlotAge24m        = kTimebaseHz * 10ull;

static constexpr uint32_t kRingSlots              = 4096u;
static constexpr uint32_t kRingMask               = kRingSlots - 1u;
static constexpr uint32_t kAllocProbeMax          = 64u;
static constexpr uint32_t kReapMaxCbs             = 64u;
static constexpr uint32_t kBindMaxKeys            = 32u;

struct WireEvent {
    uint64_t ts_ticks;
    uint32_t pid;
    uint16_t type;
    uint16_t cpu_flags;
    uint32_t arg0;
    uint32_t arg1;
    uint64_t aux;
};
static_assert(sizeof(WireEvent) == 32u, "PRF1 event must be 32 B");

struct RpGpuMeta {
    uint16_t w16;
    uint16_t h16;
    uint16_t rp_flags;
    uint16_t draws12;
    uint16_t pipeline_sig12;
    uint8_t color_fmt8;
    uint8_t tiles8;
};

enum SlotState : uint8_t {
    kSlotFree      = 0u,
    kSlotRecorded  = 1u,
    kSlotSubmitted = 2u,
};

struct RpGpuSlot {
    uintptr_t cmd_key;
    uint64_t submit_ts_24m;
    uint32_t fence_id;
    uint32_t cb_seq;
    RpGpuMeta meta;
    uint8_t state;
};

struct RpGpuRing {
    uint32_t alloc_cursor;
    uint32_t reap_cursor;
    uint32_t recorded_count;
    uint32_t submitted_count;
    uint32_t next_cb_seq;
    uint64_t dropped_allocs;
    uint64_t ignored_invalid;
    uint64_t reaped_total;
    RpGpuSlot slots[kRingSlots];
};

static inline uint64_t us_to_gpu_ticks_19p2m(uint32_t us) {
    return (static_cast<uint64_t>(us) * 96ull) / 5ull;
}

static inline uint64_t gpu_ticks_19p2m_to_us(uint64_t ticks) {
    const uint64_t sec = ticks / kGpuClkHz;
    const uint64_t rem = ticks % kGpuClkHz;
    return sec * 1000000ull + (rem * 5ull) / 96ull;
}

static inline uint64_t gpu_ticks_19p2m_to_ns(uint64_t ticks) {
    const uint64_t sec = ticks / kGpuClkHz;
    const uint64_t rem = ticks % kGpuClkHz;
    return sec * 1000000000ull + (rem * 625ull) / 12ull;
}

static inline uint32_t parse_rp_min_us(const char *env_val) {
    if (!env_val || env_val[0] == '\0')
        return kDefaultMinUs;
    uint64_t acc = 0ull;
    size_t digits = 0u;
    for (size_t i = 0u; env_val[i] != '\0'; ++i) {
        const char c = env_val[i];
        if (c < '0' || c > '9')
            return kDefaultMinUs;
        acc = acc * 10ull + static_cast<uint64_t>(c - '0');
        ++digits;
        if (acc >= static_cast<uint64_t>(kMaxValidUs)) {
            for (size_t j = i + 1u; env_val[j] != '\0'; ++j) {
                if (env_val[j] < '0' || env_val[j] > '9')
                    return kDefaultMinUs;
            }
            return kMaxValidUs;
        }
    }
    return (digits > 0u) ? static_cast<uint32_t>(acc) : kDefaultMinUs;
}

static inline uint16_t pipeline_sig12(uint32_t shader_hash32) {
    if (shader_hash32 == 0u)
        return 0u;
    uint32_t h = 2166136261u;
    for (unsigned i = 0u; i < 4u; ++i) {
        h ^= (shader_hash32 >> (i * 8u)) & 0xFFu;
        h *= 16777619u;
    }
    const uint16_t sig = static_cast<uint16_t>((h ^ (h >> 12u) ^ (h >> 24u)) & 0xFFFu);
    return (sig == 0u) ? 1u : sig;
}

static inline bool fence_reached(uint32_t observed, uint32_t target) {
    return static_cast<uint32_t>(observed - target) < 0x80000000u;
}

static inline bool span_ticks_valid(uint64_t start_ts, uint64_t end_ts, uint64_t *out_ticks) {
    if (start_ts == 0ull || end_ts == 0ull || end_ts <= start_ts)
        return false;
    const uint64_t dt = end_ts - start_ts;
    if (dt > kMaxValidTicks)
        return false;
    if (out_ticks)
        *out_ticks = dt;
    return true;
}

static inline void pack_span(uint64_t ts_ticks_24m,
                             uint32_t kmd_fence_id,
                             uint64_t gpu_ticks_19p2m,
                             const RpGpuMeta *m,
                             WireEvent *out) {
    const uint32_t ticks24 = (gpu_ticks_19p2m > static_cast<uint64_t>(kTicks24Max))
                                 ? kTicks24Max
                                 : static_cast<uint32_t>(gpu_ticks_19p2m);
    const uint32_t draws12 = (m->draws12 > 0xFFFu) ? 0xFFFu : static_cast<uint32_t>(m->draws12);
    const uint32_t tiles8  = static_cast<uint32_t>(m->tiles8);
    const uint32_t sig12   = static_cast<uint32_t>(m->pipeline_sig12 & 0xFFFu);

    out->ts_ticks  = ts_ticks_24m;
    out->pid       = 0u;
    out->type      = kEvtRenderPassGpuSpan;
    out->cpu_flags = static_cast<uint16_t>((m->rp_flags & kRpSpanFlagMask) | kFlagGpuClk);
    out->arg0      = (static_cast<uint32_t>(m->w16) << 16u) | static_cast<uint32_t>(m->h16);
    out->arg1      = kmd_fence_id;
    out->aux       = static_cast<uint64_t>(ticks24) |
                     (static_cast<uint64_t>(m->color_fmt8) << 24u) |
                     (static_cast<uint64_t>(draws12) << 32u) |
                     (static_cast<uint64_t>(tiles8) << 44u) |
                     (static_cast<uint64_t>(sig12) << 52u);
}

static inline uint32_t unpack_ticks24(uint64_t aux) { return static_cast<uint32_t>(aux & 0xFFFFFFull); }
static inline uint8_t  unpack_fmt8(uint64_t aux)    { return static_cast<uint8_t>((aux >> 24u) & 0xFFull); }
static inline uint16_t unpack_draws12(uint64_t aux) { return static_cast<uint16_t>((aux >> 32u) & 0xFFFull); }
static inline uint8_t  unpack_tiles8(uint64_t aux)  { return static_cast<uint8_t>((aux >> 44u) & 0xFFull); }
static inline uint16_t unpack_sig12(uint64_t aux)   { return static_cast<uint16_t>((aux >> 52u) & 0xFFFull); }

static inline bool ring_alloc(RpGpuRing *ring, uintptr_t cmd_key, const RpGpuMeta *meta, uint32_t *out_idx) {
    if (!ring || !cmd_key || !meta || !out_idx)
        return false;
    if (ring->recorded_count + ring->submitted_count >= kRingSlots) {
        ++ring->dropped_allocs;
        return false;
    }
    const uint32_t base = ring->alloc_cursor & kRingMask;
    for (uint32_t probe = 0u; probe < kAllocProbeMax; ++probe) {
        const uint32_t idx = (base + probe) & kRingMask;
        RpGpuSlot &s = ring->slots[idx];
        if (s.state == kSlotFree) {
            s.cmd_key = cmd_key;
            s.submit_ts_24m = 0ull;
            s.fence_id = 0u;
            s.cb_seq = 0u;
            s.meta = *meta;
            s.state = kSlotRecorded;
            ring->alloc_cursor = (idx + 1u) & kRingMask;
            ++ring->recorded_count;
            *out_idx = idx;
            return true;
        }
    }
    ring->alloc_cursor = (base + kAllocProbeMax) & kRingMask;
    ++ring->dropped_allocs;
    return false;
}

static inline uint32_t ring_discard(RpGpuRing *ring, uintptr_t cmd_key) {
    if (!ring || !cmd_key || ring->recorded_count == 0u)
        return 0u;
    uint32_t discarded = 0u;
    uint32_t seen_rec = 0u;
    const uint32_t total_rec = ring->recorded_count;
    for (uint32_t step = 0u; step < kRingSlots && seen_rec < total_rec; ++step) {
        const uint32_t idx = (ring->alloc_cursor - 1u - step) & kRingMask;
        RpGpuSlot &s = ring->slots[idx];
        if (s.state != kSlotRecorded)
            continue;
        ++seen_rec;
        if (s.cmd_key == cmd_key) {
            s.state = kSlotFree;
            s.cmd_key = 0u;
            s.fence_id = 0u;
            s.cb_seq = 0u;
            --ring->recorded_count;
            ++discarded;
        }
    }
    return discarded;
}

static inline uint32_t ring_bind_submit(RpGpuRing *ring,
                                        const uintptr_t *cmd_keys,
                                        uint32_t cmd_count,
                                        uint32_t fence_id,
                                        uint64_t submit_ts_24m) {
    if (!ring || !cmd_keys || cmd_count == 0u || ring->recorded_count == 0u)
        return 0u;
    if (cmd_count > kBindMaxKeys)
        cmd_count = kBindMaxKeys;
    if (fence_id == 0u) {
        for (uint32_t ci = 0u; ci < cmd_count; ++ci)
            (void)ring_discard(ring, cmd_keys[ci]);
        return 0u;
    }
    uint32_t key_cb_seq[kBindMaxKeys];
    for (uint32_t ci = 0u; ci < cmd_count; ++ci) {
        uint32_t seq = ring->next_cb_seq + 1u;
        if (seq == 0u)
            seq = 1u;
        ring->next_cb_seq = seq;
        key_cb_seq[ci] = seq;
    }
    uint32_t bound = 0u;
    uint32_t seen_rec = 0u;
    const uint32_t total_rec = ring->recorded_count;
    for (uint32_t step = 0u; step < kRingSlots && seen_rec < total_rec; ++step) {
        const uint32_t idx = (ring->alloc_cursor - 1u - step) & kRingMask;
        RpGpuSlot &s = ring->slots[idx];
        if (s.state != kSlotRecorded)
            continue;
        ++seen_rec;
        for (uint32_t ci = 0u; ci < cmd_count; ++ci) {
            if (cmd_keys[ci] != 0u && s.cmd_key == cmd_keys[ci]) {
                s.state = kSlotSubmitted;
                s.fence_id = fence_id;
                s.cb_seq = key_cb_seq[ci];
                s.submit_ts_24m = submit_ts_24m;
                --ring->recorded_count;
                ++ring->submitted_count;
                ++bound;
                break;
            }
        }
    }
    return bound;
}

static inline void emit_top_n(WireEvent *out_events, uint32_t *in_out_count, uint32_t max_out, const WireEvent &ev) {
    if (*in_out_count < max_out) {
        out_events[(*in_out_count)++] = ev;
        return;
    }
    const uint32_t new_ticks = unpack_ticks24(ev.aux);
    uint32_t min_idx = 0u;
    uint32_t min_ticks = unpack_ticks24(out_events[0].aux);
    for (uint32_t i = 1u; i < max_out; ++i) {
        const uint32_t t = unpack_ticks24(out_events[i].aux);
        if (t < min_ticks) {
            min_ticks = t;
            min_idx = i;
        }
    }
    if (new_ticks > min_ticks)
        out_events[min_idx] = ev;
}

static inline uint32_t ring_reap(RpGpuRing *ring,
                                 const volatile uint64_t *gpu_words,
                                 uint32_t completed_fence,
                                 uint64_t now_24m,
                                 uint64_t min_ticks,
                                 WireEvent *out_events,
                                 uint32_t max_out) {
    if (!ring || !gpu_words || !out_events || max_out == 0u || ring->submitted_count == 0u)
        return 0u;
    const uint32_t total_sub = ring->submitted_count;
    uint32_t hw_started_fence = 0u;
    uint32_t seen_sub = 0u;
    for (uint32_t step = 0u; step < kRingSlots && seen_sub < total_sub; ++step) {
        const uint32_t idx = (ring->reap_cursor + step) & kRingMask;
        const RpGpuSlot &s = ring->slots[idx];
        if (s.state != kSlotSubmitted)
            continue;
        ++seen_sub;
        if (s.fence_id != 0u && gpu_words[static_cast<size_t>(idx) * 2u] != 0ull) {
            if (hw_started_fence == 0u ||
                (s.fence_id != hw_started_fence && fence_reached(s.fence_id, hw_started_fence))) {
                hw_started_fence = s.fence_id;
            }
        }
    }

    struct CbFallback {
        uint32_t cb_seq;
        bool emitted_any;
        bool has_best;
        uint64_t best_ticks;
        WireEvent best_ev;
    };
    CbFallback cbs[kReapMaxCbs];
    uint32_t cb_count = 0u;
    uint32_t out_count = 0u;

    seen_sub = 0u;
    for (uint32_t step = 0u; step < kRingSlots && seen_sub < total_sub; ++step) {
        const uint32_t idx = (ring->reap_cursor + step) & kRingMask;
        RpGpuSlot &s = ring->slots[idx];
        if (s.state != kSlotSubmitted)
            continue;
        ++seen_sub;
        const bool kmd_done = (completed_fence != 0u) && (s.fence_id != 0u) &&
                              fence_reached(completed_fence, s.fence_id);
        const bool fifo_done = (hw_started_fence != 0u) && (s.fence_id != 0u) &&
                               (s.fence_id != hw_started_fence) &&
                               fence_reached(hw_started_fence, s.fence_id);
        const bool ready = kmd_done || fifo_done;
        const bool expired = !ready && (s.submit_ts_24m != 0ull) &&
                             (now_24m > s.submit_ts_24m) &&
                             ((now_24m - s.submit_ts_24m) > kStaleSlotAge24m);
        if (!ready && !expired)
            continue;
        if (ready) {
            const uint64_t start_ts = gpu_words[static_cast<size_t>(idx) * 2u];
            const uint64_t end_ts = gpu_words[static_cast<size_t>(idx) * 2u + 1u];
            uint64_t gpu_ticks = 0ull;
            if (span_ticks_valid(start_ts, end_ts, &gpu_ticks)) {
                const uint64_t ev_ts =
                    (s.submit_ts_24m != 0ull && now_24m >= s.submit_ts_24m &&
                     (now_24m - s.submit_ts_24m) <= kMaxTsAge24m)
                        ? s.submit_ts_24m
                        : now_24m;
                WireEvent ev{};
                pack_span(ev_ts, s.fence_id, gpu_ticks, &s.meta, &ev);
                CbFallback *cb = nullptr;
                for (uint32_t ci = 0u; ci < cb_count; ++ci) {
                    if (cbs[ci].cb_seq == s.cb_seq) {
                        cb = &cbs[ci];
                        break;
                    }
                }
                if (!cb && cb_count < kReapMaxCbs) {
                    cb = &cbs[cb_count++];
                    cb->cb_seq = s.cb_seq;
                    cb->emitted_any = false;
                    cb->has_best = false;
                    cb->best_ticks = 0ull;
                }
                if (gpu_ticks >= min_ticks) {
                    if (cb)
                        cb->emitted_any = true;
                    emit_top_n(out_events, &out_count, max_out, ev);
                } else if (cb && !cb->emitted_any && (!cb->has_best || gpu_ticks > cb->best_ticks)) {
                    cb->has_best = true;
                    cb->best_ticks = gpu_ticks;
                    cb->best_ev = ev;
                }
            } else {
                ++ring->ignored_invalid;
            }
        } else {
            ++ring->ignored_invalid;
        }
        s.state = kSlotFree;
        s.cmd_key = 0u;
        s.fence_id = 0u;
        s.cb_seq = 0u;
        s.submit_ts_24m = 0ull;
        --ring->submitted_count;
        ++ring->reaped_total;
    }

    for (uint32_t ci = 0u; ci < cb_count; ++ci) {
        if (!cbs[ci].emitted_any && cbs[ci].has_best)
            emit_top_n(out_events, &out_count, max_out, cbs[ci].best_ev);
    }

    for (uint32_t adv = 0u; adv < kRingSlots; ++adv) {
        if (ring->reap_cursor == ring->alloc_cursor &&
            ring->recorded_count == 0u && ring->submitted_count == 0u)
            break;
        if (ring->slots[ring->reap_cursor].state != kSlotFree)
            break;
        ring->reap_cursor = (ring->reap_cursor + 1u) & kRingMask;
    }
    return out_count;
}

struct CbBindCollector {
    uint32_t unique_ids[kCbBindMaxUnique];
    uint32_t unique_count;
};

static inline void cb_bind_collector_init(CbBindCollector *c) {
    if (!c)
        return;
    c->unique_count = 0u;
}

static inline void cb_bind_collector_add(CbBindCollector *c, uint32_t cb_id) {
    if (!c || cb_id == 0u)
        return;
    for (uint32_t i = 0u; i < c->unique_count; ++i) {
        if (c->unique_ids[i] == cb_id)
            return;
    }
    if (c->unique_count < kCbBindMaxUnique)
        c->unique_ids[c->unique_count++] = cb_id;
}

static inline uint32_t cb_bind_collector_pack(const CbBindCollector *c,
                                              uint64_t ts_ticks_24m,
                                              uint32_t submit_fence,
                                              uint32_t cmdbuf_count,
                                              WireEvent *out_events,
                                              uint32_t max_out) {
    if (!c || submit_fence == 0u || cmdbuf_count == 0u || !out_events || max_out == 0u ||
        c->unique_count == 0u)
        return 0u;
    uint32_t emit_count = c->unique_count;
    if (emit_count > kCbBindMaxUnique)
        emit_count = kCbBindMaxUnique;
    if (emit_count > max_out)
        emit_count = max_out;
    const uint16_t flags = (emit_count > 1u) ? kBindFlagCoalesced : 0u;
    for (uint32_t cb_idx = 0u; cb_idx < emit_count; ++cb_idx) {
        WireEvent &ev = out_events[cb_idx];
        ev.ts_ticks  = ts_ticks_24m;
        ev.pid       = 0u;
        ev.type      = kEvtMetalCbFenceBind;
        ev.cpu_flags = flags;
        ev.arg0      = c->unique_ids[cb_idx];
        ev.arg1      = submit_fence;
        ev.aux       = static_cast<uint64_t>(cmdbuf_count) |
                       (static_cast<uint64_t>(cb_idx & 0xFFFFu) << 32u) |
                       (static_cast<uint64_t>(emit_count & 0xFFFFu) << 48u);
    }
    return emit_count;
}

static inline uint32_t pack_cb_fence_binds(uint64_t ts_ticks_24m,
                                           uint32_t submit_fence,
                                           const uint32_t *cmd_cb_ids,
                                           uint32_t cmdbuf_count,
                                           WireEvent *out_events,
                                           uint32_t max_out) {
    if (submit_fence == 0u || !cmd_cb_ids || cmdbuf_count == 0u || !out_events || max_out == 0u)
        return 0u;
    CbBindCollector col;
    cb_bind_collector_init(&col);
    for (uint32_t i = 0u; i < cmdbuf_count; ++i)
        cb_bind_collector_add(&col, cmd_cb_ids[i]);
    return cb_bind_collector_pack(&col, ts_ticks_24m, submit_fence, cmdbuf_count, out_events, max_out);
}

static inline uint32_t unpack_bind_cmdbuf_count(uint64_t aux) { return static_cast<uint32_t>(aux & 0xFFFFFFFFull); }
static inline uint16_t unpack_bind_cb_idx(uint64_t aux)       { return static_cast<uint16_t>((aux >> 32u) & 0xFFFFull); }
static inline uint16_t unpack_bind_unique_count(uint64_t aux) { return static_cast<uint16_t>((aux >> 48u) & 0xFFFFull); }

static inline uint32_t status_is_full(uint32_t status) {
    return ((status & kStatusFullBit) != 0u) ? 1u : 0u;
}

static inline uint32_t status_capture_gen(uint32_t status) {
    return (status >> kStatusGenShift) & kStatusGenMask;
}

struct ShaderMetaIn {
    uint16_t sig12;
    uint16_t flags;
    uint32_t fs_instrs;
    uint32_t fs_tex_cat5;
    uint32_t fs_max_reg;
    uint32_t fs_max_half_reg;
    uint32_t fs_max_waves;
    uint8_t  color_fmt8;
    uint8_t  shader_hash_lo8;
    uint32_t fs_sstall;
    uint32_t fs_systall;
    uint32_t pvtmem_bytes;
    uint32_t num_samp;
    uint16_t blake3_hash16;
};

static inline void pack_shader_meta(uint64_t ts_ticks_24m, const ShaderMetaIn *in, WireEvent *out) {
    if (!in || !out)
        return;
    const uint32_t sig12      = static_cast<uint32_t>(in->sig12 & 0xFFFu);
    const uint32_t instrs12   = (in->fs_instrs > 0xFFFu) ? 0xFFFu : in->fs_instrs;
    const uint32_t tex8       = (in->fs_tex_cat5 > 0xFFu) ? 0xFFu : in->fs_tex_cat5;
    const uint32_t max_reg8   = (in->fs_max_reg > 0xFFu) ? 0xFFu : in->fs_max_reg;
    const uint32_t max_hreg8  = (in->fs_max_half_reg > 0xFFu) ? 0xFFu : in->fs_max_half_reg;
    const uint32_t max_waves8 = (in->fs_max_waves > 0xFFu) ? 0xFFu : in->fs_max_waves;
    const uint32_t sstall12   = (in->fs_sstall > 0xFFFu) ? 0xFFFu : in->fs_sstall;
    const uint32_t systall12  = (in->fs_systall > 0xFFFu) ? 0xFFFu : in->fs_systall;
    const uint32_t pvt16      = (in->pvtmem_bytes > 0xFFFFu) ? 0xFFFFu : in->pvtmem_bytes;
    const uint32_t samp8      = (in->num_samp > 0xFFu) ? 0xFFu : in->num_samp;

    const bool is_v2 = (in->flags & kShaderFlagStaticV2) != 0u;
    uint16_t flags = is_v2
        ? static_cast<uint16_t>((in->flags & kShaderFlagStaticMask) | kShaderFlagStaticV2)
        : static_cast<uint16_t>(in->flags & kShaderFlagMask);
    if (in->pvtmem_bytes > 0u)
        flags = static_cast<uint16_t>(flags | kShaderFlagHasSpills);
    const uint8_t arg1_hi8 = is_v2 ? in->shader_hash_lo8 : in->color_fmt8;

    out->ts_ticks  = ts_ticks_24m;
    out->pid       = 0u;
    out->type      = kEvtShaderMeta;
    out->cpu_flags = flags;
    out->arg0      = sig12 | (instrs12 << 12u) | (tex8 << 24u);
    out->arg1      = max_reg8 | (max_hreg8 << 8u) | (max_waves8 << 16u) |
                     (static_cast<uint32_t>(arg1_hi8) << 24u);
    out->aux       = static_cast<uint64_t>(sstall12) |
                     (static_cast<uint64_t>(systall12) << 12u) |
                     (static_cast<uint64_t>(pvt16) << 24u) |
                     (static_cast<uint64_t>(samp8) << 40u) |
                     (static_cast<uint64_t>(in->blake3_hash16) << 48u);
}

static inline uint16_t unpack_sm_sig12(uint32_t arg0)         { return static_cast<uint16_t>(arg0 & 0xFFFu); }
static inline uint16_t unpack_sm_instrs(uint32_t arg0)        { return static_cast<uint16_t>((arg0 >> 12u) & 0xFFFu); }
static inline uint8_t  unpack_sm_tex_cat5(uint32_t arg0)      { return static_cast<uint8_t>((arg0 >> 24u) & 0xFFu); }
static inline uint8_t  unpack_sm_max_reg(uint32_t arg1)       { return static_cast<uint8_t>(arg1 & 0xFFu); }
static inline uint8_t  unpack_sm_max_half_reg(uint32_t arg1)  { return static_cast<uint8_t>((arg1 >> 8u) & 0xFFu); }
static inline uint8_t  unpack_sm_max_waves(uint32_t arg1)     { return static_cast<uint8_t>((arg1 >> 16u) & 0xFFu); }
static inline uint8_t  unpack_sm_color_fmt8(uint32_t arg1)    { return static_cast<uint8_t>((arg1 >> 24u) & 0xFFu); }
static inline uint8_t  unpack_sm_hash_lo8(uint32_t arg1)      { return static_cast<uint8_t>((arg1 >> 24u) & 0xFFu); }
static inline uint16_t unpack_sm_sstall(uint64_t aux)         { return static_cast<uint16_t>(aux & 0xFFFull); }
static inline uint16_t unpack_sm_systall(uint64_t aux)        { return static_cast<uint16_t>((aux >> 12u) & 0xFFFull); }
static inline uint16_t unpack_sm_pvtmem(uint64_t aux)         { return static_cast<uint16_t>((aux >> 24u) & 0xFFFFull); }
static inline uint8_t  unpack_sm_num_samp(uint64_t aux)       { return static_cast<uint8_t>((aux >> 40u) & 0xFFull); }
static inline uint16_t unpack_sm_blake3_hash16(uint64_t aux)  { return static_cast<uint16_t>((aux >> 48u) & 0xFFFFull); }
static inline uint32_t unpack_sm_hash24(uint32_t arg1, uint64_t aux) {
    return (static_cast<uint32_t>(unpack_sm_blake3_hash16(aux)) << 8u) |
           static_cast<uint32_t>(unpack_sm_hash_lo8(arg1));
}

struct ShaderDedupSlot {
    uint32_t hash32;
    uint32_t epoch;
};

struct ShaderDedupTable {
    uint32_t epoch;
    uint32_t count;
    uint32_t seen_gen24;
    uint8_t has_seen_gen;
    uint8_t paused;
    ShaderDedupSlot slots[kShaderDedupSlots];
};

static inline void shader_dedup_init(ShaderDedupTable *tbl) {
    if (!tbl)
        return;
    std::memset(tbl, 0, sizeof(*tbl));
    tbl->epoch = 1u;
}

static inline void shader_dedup_invalidate(ShaderDedupTable *tbl) {
    if (!tbl)
        return;
    uint32_t next = tbl->epoch + 1u;
    if (next == 0u) {
        std::memset(tbl->slots, 0, sizeof(tbl->slots));
        next = 1u;
    }
    tbl->epoch = next;
    tbl->count = 0u;
}

static inline bool shader_dedup_apply_status(ShaderDedupTable *tbl, uint32_t status) {
    if (!tbl)
        return false;
    const uint32_t full = status_is_full(status);
    const uint32_t gen24 = status_capture_gen(status);
    if (full == 0u) {
        const bool should_inv = (tbl->paused == 0u) || (tbl->count > 0u);
        tbl->paused = 1u;
        if (should_inv) {
            shader_dedup_invalidate(tbl);
            return true;
        }
        return false;
    }
    const bool was_paused = (tbl->paused != 0u);
    const bool gen_changed = (tbl->has_seen_gen != 0u) && (gen24 != tbl->seen_gen24);
    tbl->paused = 0u;
    tbl->seen_gen24 = gen24;
    tbl->has_seen_gen = 1u;
    if (was_paused || gen_changed) {
        shader_dedup_invalidate(tbl);
        return true;
    }
    return false;
}

static inline bool shader_dedup_claim(ShaderDedupTable *tbl, uint32_t full_hash32) {
    if (!tbl || full_hash32 == 0u || tbl->paused != 0u)
        return false;
    if (tbl->epoch == 0u)
        tbl->epoch = 1u;
    const uint32_t cur_epoch = tbl->epoch;
    const uint32_t base = (full_hash32 * 2654435761u) >> 22u;
    for (uint32_t probe = 0u; probe < kShaderDedupSlots; ++probe) {
        const uint32_t idx = (base + probe) & kShaderDedupMask;
        ShaderDedupSlot &s = tbl->slots[idx];
        if (s.epoch != cur_epoch) {
            s.hash32 = full_hash32;
            s.epoch = cur_epoch;
            ++tbl->count;
            return true;
        }
        if (s.hash32 == full_hash32)
            return false;
    }
    return false;
}

static inline bool shader_sig_bitmap_claim(uint64_t bitmap[kShaderSigBitmapWords], uint16_t sig12) {
    if (!bitmap)
        return false;
    const uint32_t s = static_cast<uint32_t>(sig12 & 0xFFFu);
    const uint32_t word = s >> 6u;
    const uint64_t mask = 1ull << (s & 63u);
    if ((__atomic_load_n(&bitmap[word], __ATOMIC_RELAXED) & mask) != 0ull)
        return false;
    const uint64_t prev = __atomic_fetch_or(&bitmap[word], mask, __ATOMIC_RELAXED);
    return (prev & mask) == 0ull;
}

static inline void shader_sig_bitmap_reset(uint64_t bitmap[kShaderSigBitmapWords]) {
    if (!bitmap)
        return;
    for (uint32_t i = 0u; i < kShaderSigBitmapWords; ++i)
        __atomic_store_n(&bitmap[i], 0ull, __ATOMIC_RELAXED);
}

} // namespace rp_span

static void test_rp_gpu_span_19p2m_ticks_and_env() {
    // Exact 19.2 MHz microsecond -> tick conversions (96/5 ticks per us).
    assert(rp_span::us_to_gpu_ticks_19p2m(0u) == 0ull);
    assert(rp_span::us_to_gpu_ticks_19p2m(150u) == 2880ull);
    assert(rp_span::us_to_gpu_ticks_19p2m(1000u) == 19200ull);
    assert(rp_span::us_to_gpu_ticks_19p2m(500000u) == 9600000ull);

    // Exact 19.2 MHz ticks -> us / ns round-trips + overflow safety for >100 days uptime.
    assert(rp_span::gpu_ticks_19p2m_to_us(2880ull) == 150ull);
    assert(rp_span::gpu_ticks_19p2m_to_ns(2880ull) == 150000ull);
    assert(rp_span::gpu_ticks_19p2m_to_us(19200ull) == 1000ull);
    assert(rp_span::gpu_ticks_19p2m_to_ns(19200ull) == 1000000ull);
    assert(rp_span::gpu_ticks_19p2m_to_us(9600000ull) == 500000ull);
    assert(rp_span::gpu_ticks_19p2m_to_ns(9600000ull) == 500000000ull);
    const uint64_t ticks_100d = rp_span::kGpuClkHz * 86400ull * 100ull;
    assert(rp_span::gpu_ticks_19p2m_to_us(ticks_100d) == 86400ull * 100ull * 1000000ull);
    assert(rp_span::gpu_ticks_19p2m_to_ns(ticks_100d) == 86400ull * 100ull * 1000000000ull);

    // TU_PERF_RP_MIN_US environment parser.
    assert(rp_span::parse_rp_min_us(nullptr) == 150u);
    assert(rp_span::parse_rp_min_us("") == 150u);
    assert(rp_span::parse_rp_min_us("0") == 0u);
    assert(rp_span::parse_rp_min_us("150") == 150u);
    assert(rp_span::parse_rp_min_us("325") == 325u);
    assert(rp_span::parse_rp_min_us("500000") == 500000u);
    assert(rp_span::parse_rp_min_us("9999999") == 500000u);
    assert(rp_span::parse_rp_min_us("-10") == 150u);
    assert(rp_span::parse_rp_min_us("150us") == 150u);
    assert(rp_span::parse_rp_min_us("9999999x") == 150u);
    assert(rp_span::parse_rp_min_us("invalid") == 150u);

    // Span validator rejects zero, backward/equal, and >500 ms bogus spikes.
    uint64_t dt = 0ull;
    assert(!rp_span::span_ticks_valid(0ull, 5000ull, &dt));
    assert(!rp_span::span_ticks_valid(5000ull, 0ull, &dt));
    assert(!rp_span::span_ticks_valid(5000ull, 5000ull, &dt));
    assert(!rp_span::span_ticks_valid(5001ull, 5000ull, &dt));
    assert(!rp_span::span_ticks_valid(1000ull, 1000ull + 9600001ull, &dt));
    assert(rp_span::span_ticks_valid(1000ull, 1001ull, &dt) && dt == 1ull);
    assert(rp_span::span_ticks_valid(1000ull, 1000ull + 9600000ull, &dt) && dt == 9600000ull);
    const uint64_t high_ts = (1ull << 44) + 123456ull;
    assert(rp_span::span_ticks_valid(high_ts, high_ts + 2880ull, &dt) && dt == 2880ull);
}

static void test_rp_gpu_span_wire_packer_and_sig12() {
    // Full field round-trip with realistic Adreno 825 3504x2190 RGBA16F GMEM pass.
    const uint16_t sig = rp_span::pipeline_sig12(0xA1B2C3D4u);
    assert(sig >= 1u && sig <= 0xFFFu);
    assert(rp_span::pipeline_sig12(0xA1B2C3D4u) == sig); // deterministic
    assert(rp_span::pipeline_sig12(0u) == 0u);           // clear-only / no-FS sentinel

    // Spread check across 256 distinct shader hashes (all non-zero, high uniqueness).
    std::set<uint16_t> unique_sigs;
    for (uint32_t i = 1u; i <= 256u; ++i) {
        const uint16_t s = rp_span::pipeline_sig12(i * 2654435761u);
        assert(s >= 1u && s <= 0xFFFu);
        unique_sigs.insert(s);
    }
    assert(unique_sigs.size() >= 230u);

    rp_span::RpGpuMeta m{};
    m.w16 = 3504u;
    m.h16 = 2190u;
    m.rp_flags = static_cast<uint16_t>(rp_span::kRpFlagGmem | rp_span::kRpFlagLoad |
                                       rp_span::kRpFlagStore | rp_span::kRpFlagUbwcColor |
                                       rp_span::kRpFlagBlendEn | rp_span::kRpFlagHasDepth |
                                       rp_span::kRpFlagPassFlagsV2 | 0x00DFu); // low-byte bits must mask off
    m.draws12 = 42u;
    m.pipeline_sig12 = sig;
    m.color_fmt8 = 97u; // VK_FORMAT_R16G16B16A16_SFLOAT
    m.tiles8 = 66u;

    rp_span::WireEvent ev{};
    rp_span::pack_span(0x1122334455667788ull, 0xCAFEBABEu, 57600ull /* 3.0 ms */, &m, &ev);
    assert(ev.ts_ticks == 0x1122334455667788ull);
    assert(ev.pid == 0u);
    assert(ev.type == rp_span::kEvtRenderPassGpuSpan && ev.type != rp_span::kEvtRenderPassStats);
    assert(ev.cpu_flags == static_cast<uint16_t>(rp_span::kRpFlagGmem | rp_span::kRpFlagLoad |
                                                 rp_span::kRpFlagStore | rp_span::kRpFlagUbwcColor |
                                                 rp_span::kRpFlagBlendEn | rp_span::kRpFlagHasDepth |
                                                 rp_span::kRpFlagPassFlagsV2 | rp_span::kFlagGpuClk));
    assert(ev.arg0 == ((3504u << 16u) | 2190u));
    assert(ev.arg1 == 0xCAFEBABEu);
    assert(rp_span::unpack_ticks24(ev.aux) == 57600u);
    assert(rp_span::unpack_fmt8(ev.aux) == 97u);
    assert(rp_span::unpack_draws12(ev.aux) == 42u);
    assert(rp_span::unpack_tiles8(ev.aux) == 66u);
    assert(rp_span::unpack_sig12(ev.aux) == sig);

    // Clamping & zero cross-field bit bleed checks.
    rp_span::RpGpuMeta clamp_m{};
    clamp_m.w16 = 0xFFFFu;
    clamp_m.h16 = 0xFFFFu;
    clamp_m.rp_flags = rp_span::kRpFlagSysmem;
    clamp_m.draws12 = 9000u;           // clamp -> 0xFFF
    clamp_m.pipeline_sig12 = 0xFABC;   // mask  -> 0xABC
    clamp_m.color_fmt8 = 0xFFu;
    clamp_m.tiles8 = 0xFFu;
    rp_span::pack_span(1000ull, 77u, 0x12345678ull /* clamp -> 0xFFFFFF */, &clamp_m, &ev);
    assert(ev.cpu_flags == static_cast<uint16_t>(rp_span::kRpFlagSysmem | rp_span::kFlagGpuClk));
    assert(rp_span::unpack_ticks24(ev.aux) == 0xFFFFFFu);
    assert(rp_span::unpack_fmt8(ev.aux) == 0xFFu);
    assert(rp_span::unpack_draws12(ev.aux) == 0xFFFu);
    assert(rp_span::unpack_tiles8(ev.aux) == 0xFFu);
    assert(rp_span::unpack_sig12(ev.aux) == 0xABCu);

    // Toggle each aux subfield independently to prove zero overlap.
    {
        rp_span::RpGpuMeta z{};
        rp_span::pack_span(0ull, 0u, 0xFFFFFFull, &z, &ev);
        assert(ev.aux == 0x0000000000FFFFFFull);
    }
    {
        rp_span::RpGpuMeta z{};
        z.color_fmt8 = 0xFFu;
        rp_span::pack_span(0ull, 0u, 0ull, &z, &ev);
        assert(ev.aux == 0x00000000FF000000ull);
    }
    {
        rp_span::RpGpuMeta z{};
        z.draws12 = 0xFFFu;
        rp_span::pack_span(0ull, 0u, 0ull, &z, &ev);
        assert(ev.aux == 0x00000FFF00000000ull);
    }
    {
        rp_span::RpGpuMeta z{};
        z.tiles8 = 0xFFu;
        rp_span::pack_span(0ull, 0u, 0ull, &z, &ev);
        assert(ev.aux == 0x000FF00000000000ull);
    }
    {
        rp_span::RpGpuMeta z{};
        z.pipeline_sig12 = 0xFFFu;
        rp_span::pack_span(0ull, 0u, 0ull, &z, &ev);
        assert(ev.aux == 0xFFF0000000000000ull);
    }
}

static void test_rp_gpu_span_threshold_fallback_and_top_n() {
    auto ring = std::make_unique<rp_span::RpGpuRing>();
    std::vector<uint64_t> bo_words(rp_span::kRingSlots * 2u, 0ull);
    const uint64_t min_ticks = rp_span::us_to_gpu_ticks_19p2m(150u); // 2880 ticks
    const uint64_t t_submit = 100000000ull;
    const uint64_t t_now = t_submit + 240000ull; // +10 ms

    // Case 1: Mixed heavy/light CB (50 us, 200 us, 100 us, 500 us) -> emits ONLY 200 us & 500 us.
    const uintptr_t cmd_mixed = 0x1000u;
    const uint64_t mixed_durs[4] = {960ull, 3840ull, 1920ull, 9600ull};
    for (uint32_t i = 0u; i < 4u; ++i) {
        rp_span::RpGpuMeta m{1920u, 1080u, rp_span::kRpFlagGmem, static_cast<uint16_t>(i + 1u),
                             rp_span::pipeline_sig12(100u + i), 44u, 24u};
        uint32_t idx = 0u;
        assert(rp_span::ring_alloc(ring.get(), cmd_mixed, &m, &idx));
        bo_words[idx * 2u] = 500000ull + i * 20000ull;
        bo_words[idx * 2u + 1u] = bo_words[idx * 2u] + mixed_durs[i];
    }
    assert(rp_span::ring_bind_submit(ring.get(), &cmd_mixed, 1u, 10u, t_submit) == 4u);

    // Case 2: Light-only CB (30 us, 120 us, 80 us, 149 us = 2860 ticks) -> emits ONLY single heaviest (2860).
    const uintptr_t cmd_light = 0x2000u;
    const uint64_t light_durs[4] = {576ull, 2304ull, 1536ull, 2860ull};
    for (uint32_t i = 0u; i < 4u; ++i) {
        rp_span::RpGpuMeta m{1280u, 720u, rp_span::kRpFlagSysmem, static_cast<uint16_t>(10u + i),
                             rp_span::pipeline_sig12(200u + i), 37u, 0u};
        uint32_t idx = 0u;
        assert(rp_span::ring_alloc(ring.get(), cmd_light, &m, &idx));
        bo_words[idx * 2u] = 700000ull + i * 10000ull;
        bo_words[idx * 2u + 1u] = bo_words[idx * 2u] + light_durs[i];
    }
    assert(rp_span::ring_bind_submit(ring.get(), &cmd_light, 1u, 11u, t_submit + 1000ull) == 4u);

    // Case 3: CB with 3 bogus timestamps (zero, backward, >500ms) + 1 valid 400 us pass.
    const uintptr_t cmd_dirty = 0x3000u;
    uint32_t dirty_idx[4] = {};
    for (uint32_t i = 0u; i < 4u; ++i) {
        rp_span::RpGpuMeta m{800u, 600u, rp_span::kRpFlagGmem, 5u, 0x123u, 44u, 8u};
        assert(rp_span::ring_alloc(ring.get(), cmd_dirty, &m, &dirty_idx[i]));
    }
    bo_words[dirty_idx[0] * 2u] = 0ull;       bo_words[dirty_idx[0] * 2u + 1u] = 5000ull;      // zero start
    bo_words[dirty_idx[1] * 2u] = 9000ull;    bo_words[dirty_idx[1] * 2u + 1u] = 8000ull;      // backward
    bo_words[dirty_idx[2] * 2u] = 1000ull;    bo_words[dirty_idx[2] * 2u + 1u] = 10000000ull;  // >500 ms
    bo_words[dirty_idx[3] * 2u] = 800000ull;  bo_words[dirty_idx[3] * 2u + 1u] = 807680ull;    // valid 400 us
    assert(rp_span::ring_bind_submit(ring.get(), &cmd_dirty, 1u, 12u, t_submit + 2000ull) == 4u);

    rp_span::WireEvent out[32];
    const uint32_t emitted = rp_span::ring_reap(ring.get(), bo_words.data(), 12u, t_now, min_ticks, out, 32u);
    assert(emitted == 4u); // 2 from mixed + 1 heaviest fallback from light + 1 valid from dirty
    assert(ring->submitted_count == 0u);
    assert(ring->ignored_invalid == 3ull);

    std::vector<uint32_t> got_ticks;
    for (uint32_t i = 0u; i < emitted; ++i) {
        assert(out[i].type == rp_span::kEvtRenderPassGpuSpan);
        assert((out[i].cpu_flags & rp_span::kFlagGpuClk) != 0u);
        got_ticks.push_back(rp_span::unpack_ticks24(out[i].aux));
    }
    std::sort(got_ticks.begin(), got_ticks.end());
    assert(got_ticks == (std::vector<uint32_t>{2860u, 3840u, 7680u, 9600u}));

    // Case 4: Top-N ring budget protection (32 heavy passes into max_out=8 retains exact Top-8).
    const uintptr_t cmd_burst = 0x4000u;
    std::vector<uint32_t> expected_top8;
    for (uint32_t i = 0u; i < 32u; ++i) {
        const uint32_t dur = 3000u + ((i * 17u) % 32u) * 500u;
        expected_top8.push_back(dur);
        rp_span::RpGpuMeta m{3504u, 2190u, rp_span::kRpFlagGmem, 12u, 0x777u, 97u, 66u};
        uint32_t idx = 0u;
        assert(rp_span::ring_alloc(ring.get(), cmd_burst, &m, &idx));
        bo_words[idx * 2u] = 1000000ull + i * 50000ull;
        bo_words[idx * 2u + 1u] = bo_words[idx * 2u] + dur;
    }
    std::sort(expected_top8.begin(), expected_top8.end());
    expected_top8.erase(expected_top8.begin(), expected_top8.end() - 8);
    // Test submit timestamp clamping (>4s old falls back to now_24m).
    const uint64_t stale_submit_ts = 1000ull;
    const uint64_t late_now = stale_submit_ts + rp_span::kMaxTsAge24m + 100ull;
    assert(rp_span::ring_bind_submit(ring.get(), &cmd_burst, 1u, 13u, stale_submit_ts) == 32u);
    rp_span::WireEvent top8_out[8];
    const uint32_t n_top8 = rp_span::ring_reap(ring.get(), bo_words.data(), 13u, late_now, min_ticks, top8_out, 8u);
    assert(n_top8 == 8u);
    std::vector<uint32_t> actual_top8;
    for (uint32_t i = 0u; i < 8u; ++i) {
        assert(top8_out[i].ts_ticks == late_now); // clamped from stale submit_ts
        actual_top8.push_back(rp_span::unpack_ticks24(top8_out[i].aux));
    }
    std::sort(actual_top8.begin(), actual_top8.end());
    assert(actual_top8 == expected_top8);
}

static void test_rp_gpu_span_ring_wrap_fifo_discard_and_patch0007() {
    auto ring = std::make_unique<rp_span::RpGpuRing>();
    std::vector<uint64_t> bo_words(rp_span::kRingSlots * 2u, 0ull);
    const uint64_t min_ticks = rp_span::us_to_gpu_ticks_19p2m(150u);

    // 1. Multi-wrap stress across 10,000 passes (>2.4x full 4096-slot ring wraps) with zero leaks/OOB.
    uint32_t fence = 1u;
    uint64_t ts_24m = 50000000ull;
    uint64_t emitted_total = 0ull;
    for (uint32_t batch = 0u; batch < 1000u; ++batch) {
        const uintptr_t cmd = static_cast<uintptr_t>(0x10000u + (batch % 7u) * 64u);
        for (uint32_t p = 0u; p < 10u; ++p) {
            rp_span::RpGpuMeta m{3504u, 2190u, rp_span::kRpFlagGmem, 8u, 0x321u, 44u, 40u};
            uint32_t idx = 0u;
            assert(rp_span::ring_alloc(ring.get(), cmd, &m, &idx));
            bo_words[idx * 2u] = 2000000ull + batch * 100000ull + p * 4000ull;
            bo_words[idx * 2u + 1u] = bo_words[idx * 2u] + 3200ull;
        }
        assert(rp_span::ring_bind_submit(ring.get(), &cmd, 1u, fence, ts_24m) == 10u);
        rp_span::WireEvent evs[32];
        const uint32_t n = rp_span::ring_reap(ring.get(), bo_words.data(), fence, ts_24m + 10000ull, min_ticks, evs, 32u);
        assert(n == 10u);
        emitted_total += n;
        ++fence;
        ts_24m += 200000ull;
    }
    assert(emitted_total == 10000ull);
    assert(ring->recorded_count == 0u && ring->submitted_count == 0u);
    assert(ring->reaped_total == 10000ull && ring->dropped_allocs == 0ull);

    // 2. Hardware FIFO completion inference (completed_fence == 0) + 32-bit fence wrap (0xFFFFFFFF -> 0x00000001).
    const uintptr_t cmd1 = 0xA000u, cmd2 = 0xB000u;
    uint32_t idx1 = 0u, idx2 = 0u;
    rp_span::RpGpuMeta m1{2560u, 1600u, rp_span::kRpFlagGmem, 6u, 0x111u, 44u, 30u};
    rp_span::RpGpuMeta m2{2560u, 1600u, rp_span::kRpFlagGmem, 9u, 0x222u, 97u, 30u};
    assert(rp_span::ring_alloc(ring.get(), cmd1, &m1, &idx1));
    assert(rp_span::ring_bind_submit(ring.get(), &cmd1, 1u, 0xFFFFFFFFu, ts_24m) == 1u);
    assert(rp_span::ring_alloc(ring.get(), cmd2, &m2, &idx2));
    assert(rp_span::ring_bind_submit(ring.get(), &cmd2, 1u, 0x00000001u, ts_24m + 1000ull) == 1u);

    bo_words[idx1 * 2u] = 9000000ull;
    bo_words[idx1 * 2u + 1u] = 9005000ull;
    bo_words[idx2 * 2u] = 0ull; // fence 1 has not started yet
    bo_words[idx2 * 2u + 1u] = 0ull;
    rp_span::WireEvent fifo_evs[8];
    assert(rp_span::ring_reap(ring.get(), bo_words.data(), 0u, ts_24m + 5000ull, min_ticks, fifo_evs, 8u) == 0u);
    assert(ring->submitted_count == 2u);

    // Now fence 1 starts on GPU -> proves wrapped fence 0xFFFFFFFF completed!
    bo_words[idx2 * 2u] = 9006000ull;
    assert(rp_span::ring_reap(ring.get(), bo_words.data(), 0u, ts_24m + 6000ull, min_ticks, fifo_evs, 8u) == 1u);
    assert(fifo_evs[0].arg1 == 0xFFFFFFFFu);
    assert(rp_span::unpack_ticks24(fifo_evs[0].aux) == 5000u);
    assert(ring->submitted_count == 1u);

    // Finish fence 1 via KMD completed_fence = 1.
    bo_words[idx2 * 2u + 1u] = 9012000ull;
    assert(rp_span::ring_reap(ring.get(), bo_words.data(), 0x00000001u, ts_24m + 9000ull, min_ticks, fifo_evs, 8u) == 1u);
    assert(fifo_evs[0].arg1 == 0x00000001u);
    assert(rp_span::unpack_ticks24(fifo_evs[0].aux) == 6000u);
    assert(ring->submitted_count == 0u);

    // 3. Discard unsubmitted CB + empty submit (fence == 0) + stale hang expiry (>10s).
    const uintptr_t cmd_keep = 0xC000u, cmd_drop = 0xD000u, cmd_empty = 0xE000u;
    uint32_t tmp_idx = 0u;
    assert(rp_span::ring_alloc(ring.get(), cmd_keep, &m1, &tmp_idx));
    assert(rp_span::ring_alloc(ring.get(), cmd_drop, &m1, &tmp_idx));
    assert(rp_span::ring_alloc(ring.get(), cmd_drop, &m1, &tmp_idx));
    assert(rp_span::ring_discard(ring.get(), cmd_drop) == 2u);
    assert(ring->recorded_count == 1u);
    assert(rp_span::ring_alloc(ring.get(), cmd_empty, &m1, &tmp_idx));
    assert(rp_span::ring_bind_submit(ring.get(), &cmd_empty, 1u, 0u, ts_24m) == 0u);
    assert(ring->recorded_count == 1u); // cmd_empty released, cmd_keep preserved
    assert(rp_span::ring_bind_submit(ring.get(), &cmd_keep, 1u, 42u, ts_24m) == 1u);
    // Simulate GPU hang (>10 s elapsed, never completed) -> expired cleanly, never wedges ring!
    const uint64_t after_hang = ts_24m + rp_span::kStaleSlotAge24m + 1000ull;
    assert(rp_span::ring_reap(ring.get(), bo_words.data(), 0u, after_hang, min_ticks, fifo_evs, 8u) == 0u);
    assert(ring->submitted_count == 0u);

    // 4. Full-ring backpressure: 4096 live in-flight slots refuse 4097th without clobbering.
    const uintptr_t cmd_full = 0xF000u;
    for (uint32_t i = 0u; i < rp_span::kRingSlots; ++i) {
        uint32_t idx = 0u;
        assert(rp_span::ring_alloc(ring.get(), cmd_full, &m1, &idx));
    }
    assert(ring->recorded_count == rp_span::kRingSlots);
    uint32_t overflow_idx = 0xDEADu;
    assert(!rp_span::ring_alloc(ring.get(), cmd_full, &m1, &overflow_idx));
    assert(overflow_idx == 0xDEADu);
    assert(ring->dropped_allocs == 1ull);
    assert(rp_span::ring_discard(ring.get(), cmd_full) == rp_span::kRingSlots);
    assert(ring->recorded_count == 0u);

    // 5. Patch 0007 embedded header & Turnip hook integrity check.
    std::ifstream pf("patches/turnip/0007-perf-trace-render-pass-stats.patch", std::ios::binary);
    assert(pf.good());
    std::ostringstream pss;
    pss << pf.rdbuf();
    const std::string p0007 = pss.str();
    assert(p0007.find("+++ b/src/freedreno/vulkan/tu_perf_rp_span.h") != std::string::npos);
    assert(p0007.find("TU_PERF_EVT_RENDER_PASS_GPU_SPAN  UINT16_C(18)") != std::string::npos);
    assert(p0007.find("TU_PERF_RP_GPU_RING_SLOTS         UINT32_C(4096)") != std::string::npos);
    assert(p0007.find("tu_darwin_last_submitted_fence(void)") != std::string::npos);
    assert(p0007.find("dw_tls_last_fence") != std::string::npos);
    assert(p0007.find("tu_darwin_perf_rp_gpu_alloc") != std::string::npos);
    assert(p0007.find("tu_darwin_perf_rp_gpu_on_submit") != std::string::npos);
    assert(p0007.find("tu_darwin_perf_rp_gpu_reap") != std::string::npos);
    assert(p0007.find("tu_darwin_perf_rp_gpu_device_finish") != std::string::npos);
    assert(p0007.find("tu_pass_stamp<CHIP>(&cmd_buffer->cs, perf_stamps)") != std::string::npos);
    assert(p0007.find("tu_pass_stamp<CHIP>(&cmd_buffer->cs, perf_stamps + 8)") != std::string::npos);
}

static void test_cb_fence_bind_collection_dedup_and_packing() {
    rp_span::WireEvent out[rp_span::kCbBindMaxUnique];

    // 1. Single-CB submit: 1 record, coalesced flag clear.
    {
        const uint32_t ids[1] = {42u};
        const uint32_t n = rp_span::pack_cb_fence_binds(
            0x123456789ABCDEF0ull, 777u, ids, 1u, out, rp_span::kCbBindMaxUnique);
        assert(n == 1u);
        assert(out[0].ts_ticks == 0x123456789ABCDEF0ull);
        assert(out[0].pid == 0u);
        assert(out[0].type == rp_span::kEvtMetalCbFenceBind);
        assert(out[0].cpu_flags == 0u);
        assert(out[0].arg0 == 42u);
        assert(out[0].arg1 == 777u);
        assert(rp_span::unpack_bind_cmdbuf_count(out[0].aux) == 1u);
        assert(rp_span::unpack_bind_cb_idx(out[0].aux) == 0u);
        assert(rp_span::unpack_bind_unique_count(out[0].aux) == 1u);
    }

    // 2. Multiple VkCommandBuffers sharing 1 Metal CB (plus zero-ID internal CBs): deduplicated, not coalesced.
    {
        const uint32_t ids[5] = {0u, 99u, 99u, 0u, 99u};
        const uint32_t n = rp_span::pack_cb_fence_binds(
            900000ull, 888u, ids, 5u, out, rp_span::kCbBindMaxUnique);
        assert(n == 1u);
        assert(out[0].cpu_flags == 0u);
        assert(out[0].arg0 == 99u);
        assert(out[0].arg1 == 888u);
        assert(rp_span::unpack_bind_cmdbuf_count(out[0].aux) == 5u);
        assert(rp_span::unpack_bind_cb_idx(out[0].aux) == 0u);
        assert(rp_span::unpack_bind_unique_count(out[0].aux) == 1u);
    }

    // 3. Coalesced multi-CB submit: preserves first-seen order, deduplicates repeats, sets COALESCED flag.
    {
        const uint32_t ids[7] = {0u, 101u, 202u, 101u, 0u, 303u, 202u};
        const uint32_t n = rp_span::pack_cb_fence_binds(
            1234567ull, 999u, ids, 7u, out, rp_span::kCbBindMaxUnique);
        assert(n == 3u);
        const uint32_t expected_ids[3] = {101u, 202u, 303u};
        for (uint32_t i = 0u; i < 3u; ++i) {
            assert(out[i].ts_ticks == 1234567ull);
            assert(out[i].pid == 0u);
            assert(out[i].type == rp_span::kEvtMetalCbFenceBind);
            assert(out[i].cpu_flags == rp_span::kBindFlagCoalesced);
            assert(out[i].arg0 == expected_ids[i]);
            assert(out[i].arg1 == 999u);
            assert(rp_span::unpack_bind_cmdbuf_count(out[i].aux) == 7u);
            assert(rp_span::unpack_bind_cb_idx(out[i].aux) == i);
            assert(rp_span::unpack_bind_unique_count(out[i].aux) == 3u);
        }
    }

    // 4. Zero-CB, zero-fence, zero-count, and null guards emit 0 records.
    {
        const uint32_t zeros[3] = {0u, 0u, 0u};
        const uint32_t valid[1] = {55u};
        assert(rp_span::pack_cb_fence_binds(100ull, 500u, zeros, 3u, out, rp_span::kCbBindMaxUnique) == 0u);
        assert(rp_span::pack_cb_fence_binds(100ull, 0u, valid, 1u, out, rp_span::kCbBindMaxUnique) == 0u);
        assert(rp_span::pack_cb_fence_binds(100ull, 500u, valid, 0u, out, rp_span::kCbBindMaxUnique) == 0u);
        assert(rp_span::pack_cb_fence_binds(100ull, 500u, nullptr, 1u, out, rp_span::kCbBindMaxUnique) == 0u);
        assert(rp_span::pack_cb_fence_binds(100ull, 500u, valid, 1u, nullptr, rp_span::kCbBindMaxUnique) == 0u);
        assert(rp_span::pack_cb_fence_binds(100ull, 500u, valid, 1u, out, 0u) == 0u);
    }

    // 5. >16 unique CB overflow clamping (24 unique CBs clamp cleanly to first 16, zero OOB).
    {
        uint32_t many[24];
        for (uint32_t i = 0u; i < 24u; ++i)
            many[i] = 1001u + i;
        const uint32_t n = rp_span::pack_cb_fence_binds(
            555555ull, 4242u, many, 24u, out, rp_span::kCbBindMaxUnique);
        assert(n == 16u);
        for (uint32_t i = 0u; i < 16u; ++i) {
            assert(out[i].cpu_flags == rp_span::kBindFlagCoalesced);
            assert(out[i].arg0 == 1001u + i);
            assert(out[i].arg1 == 4242u);
            assert(rp_span::unpack_bind_cmdbuf_count(out[i].aux) == 24u);
            assert(rp_span::unpack_bind_cb_idx(out[i].aux) == i);
            assert(rp_span::unpack_bind_unique_count(out[i].aux) == 16u);
        }

        // Smaller max_out cap (4) never writes past out[3].
        rp_span::WireEvent small_out[4];
        const uint32_t n4 = rp_span::pack_cb_fence_binds(555555ull, 4242u, many, 24u, small_out, 4u);
        assert(n4 == 4u);
        for (uint32_t i = 0u; i < 4u; ++i) {
            assert(small_out[i].arg0 == 1001u + i);
            assert(rp_span::unpack_bind_cb_idx(small_out[i].aux) == i);
            assert(rp_span::unpack_bind_unique_count(small_out[i].aux) == 4u);
        }
    }

    // 6. Aux field isolation: large cmdbuf_count (0xFFFFFFFF) cannot bleed into cb_idx/unique_count.
    {
        rp_span::CbBindCollector col;
        rp_span::cb_bind_collector_init(&col);
        rp_span::cb_bind_collector_add(&col, 7u);
        rp_span::cb_bind_collector_add(&col, 8u);
        const uint32_t n = rp_span::cb_bind_collector_pack(
            &col, 1ull, 2u, 0xFFFFFFFFu, out, rp_span::kCbBindMaxUnique);
        assert(n == 2u);
        assert(rp_span::unpack_bind_cmdbuf_count(out[1].aux) == 0xFFFFFFFFu);
        assert(rp_span::unpack_bind_cb_idx(out[1].aux) == 1u);
        assert(rp_span::unpack_bind_unique_count(out[1].aux) == 2u);
    }
}

static void test_shader_meta_packing_clamping_and_dedup_bitmap() {
    // 1. Realistic Adreno 825 fragment shader + RT flags full round-trip (no spills).
    {
        rp_span::ShaderMetaIn sm{};
        sm.sig12 = 0x5A3u;
        sm.flags = static_cast<uint16_t>(rp_span::kShaderFlagGmem | rp_span::kShaderFlagHasDepth |
                                         rp_span::kShaderFlagBlendEn | rp_span::kShaderFlagLoadOpLoad |
                                         rp_span::kShaderFlagStoreOpStore | rp_span::kShaderFlagUbwcColor);
        sm.fs_instrs = 312u;
        sm.fs_tex_cat5 = 18u;
        sm.fs_max_reg = 14u;
        sm.fs_max_half_reg = 8u;
        sm.fs_max_waves = 12u;
        sm.color_fmt8 = 97u; // VK_FORMAT_R16G16B16A16_SFLOAT
        sm.fs_sstall = 44u;
        sm.fs_systall = 128u;
        sm.pvtmem_bytes = 0u;
        sm.num_samp = 6u;
        sm.blake3_hash16 = 0xBEEFu;

        rp_span::WireEvent ev{};
        rp_span::pack_shader_meta(0xAABBCCDDEEFF0011ull, &sm, &ev);
        assert(ev.ts_ticks == 0xAABBCCDDEEFF0011ull);
        assert(ev.pid == 0u);
        assert(ev.type == rp_span::kEvtShaderMeta);
        assert(ev.cpu_flags == sm.flags);
        assert((ev.cpu_flags & rp_span::kShaderFlagHasSpills) == 0u);
        assert((ev.cpu_flags & rp_span::kShaderFlagIsCompute) == 0u);
        assert(rp_span::unpack_sm_sig12(ev.arg0) == 0x5A3u);
        assert(rp_span::unpack_sm_instrs(ev.arg0) == 312u);
        assert(rp_span::unpack_sm_tex_cat5(ev.arg0) == 18u);
        assert(rp_span::unpack_sm_max_reg(ev.arg1) == 14u);
        assert(rp_span::unpack_sm_max_half_reg(ev.arg1) == 8u);
        assert(rp_span::unpack_sm_max_waves(ev.arg1) == 12u);
        assert(rp_span::unpack_sm_color_fmt8(ev.arg1) == 97u);
        assert(rp_span::unpack_sm_sstall(ev.aux) == 44u);
        assert(rp_span::unpack_sm_systall(ev.aux) == 128u);
        assert(rp_span::unpack_sm_pvtmem(ev.aux) == 0u);
        assert(rp_span::unpack_sm_num_samp(ev.aux) == 6u);
        assert(rp_span::unpack_sm_blake3_hash16(ev.aux) == 0xBEEFu);
    }

    // 2. Spills auto-sets HAS_SPILLS flag (0x0800) + clamping on every bounded field + low-byte flag mask.
    {
        rp_span::ShaderMetaIn sm{};
        sm.sig12 = 0xF321u;          // mask  -> 0x321
        sm.flags = 0x407Fu;          // legacy V1 reserved low bits 0x7F masked -> 0x4000 + HAS_SPILLS -> 0x4800
        sm.fs_instrs = 99999u;       // clamp -> 4095
        sm.fs_tex_cat5 = 999u;       // clamp -> 255
        sm.fs_max_reg = 500u;        // clamp -> 255
        sm.fs_max_half_reg = 501u;   // clamp -> 255
        sm.fs_max_waves = 502u;      // clamp -> 255
        sm.color_fmt8 = 44u;         // BGRA8_UNORM
        sm.fs_sstall = 8000u;        // clamp -> 4095
        sm.fs_systall = 9000u;       // clamp -> 4095
        sm.pvtmem_bytes = 123456u;   // clamp -> 65535
        sm.num_samp = 400u;          // clamp -> 255
        sm.blake3_hash16 = 0xCAFEu;

        rp_span::WireEvent ev{};
        rp_span::pack_shader_meta(42ull, &sm, &ev);
        assert(ev.cpu_flags == static_cast<uint16_t>(rp_span::kShaderFlagIsCompute |
                                                     rp_span::kShaderFlagHasSpills));
        assert(rp_span::unpack_sm_sig12(ev.arg0) == 0x321u);
        assert(rp_span::unpack_sm_instrs(ev.arg0) == 0xFFFu);
        assert(rp_span::unpack_sm_tex_cat5(ev.arg0) == 0xFFu);
        assert(rp_span::unpack_sm_max_reg(ev.arg1) == 0xFFu);
        assert(rp_span::unpack_sm_max_half_reg(ev.arg1) == 0xFFu);
        assert(rp_span::unpack_sm_max_waves(ev.arg1) == 0xFFu);
        assert(rp_span::unpack_sm_color_fmt8(ev.arg1) == 44u);
        assert(rp_span::unpack_sm_sstall(ev.aux) == 0xFFFu);
        assert(rp_span::unpack_sm_systall(ev.aux) == 0xFFFu);
        assert(rp_span::unpack_sm_pvtmem(ev.aux) == 0xFFFFu);
        assert(rp_span::unpack_sm_num_samp(ev.aux) == 0xFFu);
        assert(rp_span::unpack_sm_blake3_hash16(ev.aux) == 0xCAFEu);
    }

    // 3. Independent subfield isolation across arg0, arg1, and aux (zero bit bleed).
    {
        rp_span::WireEvent ev{};
        { rp_span::ShaderMetaIn z{}; z.sig12 = 0xFFFu; rp_span::pack_shader_meta(0ull, &z, &ev);
          assert(ev.arg0 == 0x00000FFFu && ev.arg1 == 0u && ev.aux == 0ull); }
        { rp_span::ShaderMetaIn z{}; z.fs_instrs = 0xFFFu; rp_span::pack_shader_meta(0ull, &z, &ev);
          assert(ev.arg0 == 0x00FFF000u && ev.arg1 == 0u && ev.aux == 0ull); }
        { rp_span::ShaderMetaIn z{}; z.fs_tex_cat5 = 0xFFu; rp_span::pack_shader_meta(0ull, &z, &ev);
          assert(ev.arg0 == 0xFF000000u && ev.arg1 == 0u && ev.aux == 0ull); }
        { rp_span::ShaderMetaIn z{}; z.fs_max_reg = 0xFFu; rp_span::pack_shader_meta(0ull, &z, &ev);
          assert(ev.arg0 == 0u && ev.arg1 == 0x000000FFu && ev.aux == 0ull); }
        { rp_span::ShaderMetaIn z{}; z.fs_max_half_reg = 0xFFu; rp_span::pack_shader_meta(0ull, &z, &ev);
          assert(ev.arg0 == 0u && ev.arg1 == 0x0000FF00u && ev.aux == 0ull); }
        { rp_span::ShaderMetaIn z{}; z.fs_max_waves = 0xFFu; rp_span::pack_shader_meta(0ull, &z, &ev);
          assert(ev.arg0 == 0u && ev.arg1 == 0x00FF0000u && ev.aux == 0ull); }
        { rp_span::ShaderMetaIn z{}; z.color_fmt8 = 0xFFu; rp_span::pack_shader_meta(0ull, &z, &ev);
          assert(ev.arg0 == 0u && ev.arg1 == 0xFF000000u && ev.aux == 0ull); }
        { rp_span::ShaderMetaIn z{}; z.fs_sstall = 0xFFFu; rp_span::pack_shader_meta(0ull, &z, &ev);
          assert(ev.arg0 == 0u && ev.arg1 == 0u && ev.aux == 0x0000000000000FFFull); }
        { rp_span::ShaderMetaIn z{}; z.fs_systall = 0xFFFu; rp_span::pack_shader_meta(0ull, &z, &ev);
          assert(ev.arg0 == 0u && ev.arg1 == 0u && ev.aux == 0x0000000000FFF000ull); }
        { rp_span::ShaderMetaIn z{}; z.pvtmem_bytes = 0xFFFFu; rp_span::pack_shader_meta(0ull, &z, &ev);
          assert(ev.arg0 == 0u && ev.arg1 == 0u && ev.aux == 0x000000FFFF000000ull &&
                 ev.cpu_flags == rp_span::kShaderFlagHasSpills); }
        { rp_span::ShaderMetaIn z{}; z.num_samp = 0xFFu; rp_span::pack_shader_meta(0ull, &z, &ev);
          assert(ev.arg0 == 0u && ev.arg1 == 0u && ev.aux == 0x0000FF0000000000ull); }
        { rp_span::ShaderMetaIn z{}; z.blake3_hash16 = 0xFFFFu; rp_span::pack_shader_meta(0ull, &z, &ev);
          assert(ev.arg0 == 0u && ev.arg1 == 0u && ev.aux == 0xFFFF000000000000ull); }
    }

    // 4. Exhaustive 4096-bit atomic dedup bitmap verification (0..4095, word boundaries, reset).
    {
        uint64_t bitmap[rp_span::kShaderSigBitmapWords];
        rp_span::shader_sig_bitmap_reset(bitmap);
        assert(!rp_span::shader_sig_bitmap_claim(nullptr, 1u));

        for (uint16_t s = 0u; s < 4096u; ++s) {
            assert(rp_span::shader_sig_bitmap_claim(bitmap, s));
            assert(!rp_span::shader_sig_bitmap_claim(bitmap, s));
            assert(!rp_span::shader_sig_bitmap_claim(bitmap, static_cast<uint16_t>(s | 0xF000u)));
        }
        for (uint32_t w = 0u; w < rp_span::kShaderSigBitmapWords; ++w)
            assert(bitmap[w] == UINT64_MAX);

        // Reset clears every bit so a fresh capture session can re-emit each unique sig12 once.
        rp_span::shader_sig_bitmap_reset(bitmap);
        for (uint32_t w = 0u; w < rp_span::kShaderSigBitmapWords; ++w)
            assert(bitmap[w] == 0ull);
        assert(rp_span::shader_sig_bitmap_claim(bitmap, 0u));
        assert(rp_span::shader_sig_bitmap_claim(bitmap, 63u));
        assert(rp_span::shader_sig_bitmap_claim(bitmap, 64u));
        assert(rp_span::shader_sig_bitmap_claim(bitmap, 4095u));
        assert(!rp_span::shader_sig_bitmap_claim(bitmap, 63u));
        assert(!rp_span::shader_sig_bitmap_claim(bitmap, 64u));
    }

    // 5. Patch 0007 causal CB-fence bind & shader-meta Turnip hook integrity check.
    std::ifstream pf("patches/turnip/0007-perf-trace-render-pass-stats.patch", std::ios::binary);
    assert(pf.good());
    std::ostringstream pss;
    pss << pf.rdbuf();
    const std::string p0007 = pss.str();
    assert(p0007.find("TU_PERF_EVT_METAL_CB_FENCE_BIND   UINT16_C(20)") != std::string::npos);
    assert(p0007.find("TU_PERF_EVT_SHADER_META           UINT16_C(21)") != std::string::npos);
    assert(p0007.find("TU_PERF_BIND_FLAG_COALESCED       UINT16_C(0x0100)") != std::string::npos);
    assert(p0007.find("TU_PERF_SHADER_FLAG_UBWC_COLOR    UINT16_C(0x8000)") != std::string::npos);
    assert(p0007.find("tu_perf_pack_cb_fence_binds") != std::string::npos);
    assert(p0007.find("tu_perf_pack_shader_meta") != std::string::npos);
    assert(p0007.find("tu_perf_shader_sig_bitmap_claim") != std::string::npos);
    assert(p0007.find("tu_darwin_perf_set_tls_metal_cb(uint32_t cb_id)") != std::string::npos);
    assert(p0007.find("tu_darwin_perf_probe_live(void)") != std::string::npos);
    assert(p0007.find("dw_tls_metal_cb_id") != std::string::npos);
    assert(p0007.find("dw_perf_shader_dedup") != std::string::npos);
    assert(p0007.find("dw_perf_live_paused") != std::string::npos);
    assert(p0007.find("dw_perf_live_active") != std::string::npos);
    assert(p0007.find("TU_PERF_RP_FLAG_PASS_FLAGS_V2     UINT16_C(0x8000)") != std::string::npos);
    assert(p0007.find("TU_PERF_SHADER_FLAG_STATIC_V2     UINT16_C(0x0080)") != std::string::npos);
    assert(p0007.find("tu_perf_shader_dedup_apply_status") != std::string::npos);
    assert(p0007.find("tu_perf_shader_dedup_claim") != std::string::npos);
    assert(p0007.find("tu_darwin_perf_shader_hash_claim") != std::string::npos);
    assert(p0007.find("tu_darwin_perf_sync_live_periodic") != std::string::npos);
    assert(p0007.find("uint32_t tb_perf_metal_cb_id;") != std::string::npos);
    assert(p0007.find("tu_darwin_perf_note_cmd_cb") != std::string::npos);
    assert(p0007.find("tu_darwin_tls_submitted_fence") != std::string::npos);
    assert(p0007.find("+++ b/src/freedreno/vulkan/tu_clear_blit.cc") != std::string::npos);
}

static void test_perf_v2_live_gen_sync_and_sig12_collision() {
    // 1. Construct two distinct 32-bit shader hashes that collide on 12-bit sig12.
    uint32_t hashA = 0u, hashB = 0u;
    uint16_t shared_sig12 = 0u;
    std::vector<uint32_t> seen_for_sig(4096u, 0u);
    for (uint32_t h = 0x10001u; h < 0x30000u; ++h) {
        const uint16_t s = rp_span::pipeline_sig12(h);
        assert(s >= 1u && s <= 0xFFFu);
        if (seen_for_sig[s] != 0u && seen_for_sig[s] != h) {
            hashA = seen_for_sig[s];
            hashB = h;
            shared_sig12 = s;
            break;
        }
        seen_for_sig[s] = h;
    }
    assert(hashA != 0u && hashB != 0u && hashA != hashB);
    assert(rp_span::pipeline_sig12(hashA) == shared_sig12);
    assert(rp_span::pipeline_sig12(hashB) == shared_sig12);

    // 2. Full-hash dedup table emits BOTH colliding shaders (unlike 12-bit bitmap),
    //    deduplicates repeats within Capture 1, and re-emits BOTH across idle-pause
    //    capture_gen24 advances (preventing zero-SHADER_META drops across consecutive captures).
    rp_span::ShaderDedupTable tbl{};
    rp_span::shader_dedup_init(&tbl);
    assert(!rp_span::shader_dedup_claim(&tbl, 0u));

    // Capture 1: KMD 0x7104 returns FULL (bit0=1) | gen=1
    const uint32_t st_cap1 = 1u | (1u << 8u);
    assert(rp_span::status_is_full(st_cap1) == 1u);
    assert(rp_span::status_capture_gen(st_cap1) == 1u);
    assert(!rp_span::shader_dedup_apply_status(&tbl, st_cap1)); // first status observation
    assert(tbl.paused == 0u && tbl.seen_gen24 == 1u);

    assert(rp_span::shader_dedup_claim(&tbl, hashA));  // first time hashA
    assert(rp_span::shader_dedup_claim(&tbl, hashB));  // MUST ALSO CLAIM hashB despite same sig12!
    assert(!rp_span::shader_dedup_claim(&tbl, hashA)); // deduped within Capture 1
    assert(!rp_span::shader_dedup_claim(&tbl, hashB)); // deduped within Capture 1
    assert(tbl.count == 2u);

    // Pack V2 static SHADER_META for both colliding hashes: verify STATIC_V2 (0x0080),
    // per-pass bits stripped, shaderHashLo8 in arg1[31:24], hashHi16 in aux[63:48].
    rp_span::ShaderMetaIn smA{}, smB{};
    smA.sig12 = shared_sig12;
    smA.flags = static_cast<uint16_t>(rp_span::kShaderFlagStaticV2 | rp_span::kShaderFlagGmem |
                                      rp_span::kShaderFlagBlendEn | rp_span::kShaderFlagUbwcColor |
                                      rp_span::kShaderFlagLoadOpLoad | rp_span::kShaderFlagStoreOpStore);
    smA.fs_instrs = 44u;
    smA.fs_tex_cat5 = 1u;
    smA.fs_max_reg = 5u;
    smA.fs_max_waves = 16u;
    smA.color_fmt8 = 44u; // MUST be ignored under STATIC_V2
    smA.shader_hash_lo8 = static_cast<uint8_t>(hashA & 0xFFu);
    smA.blake3_hash16 = static_cast<uint16_t>(hashA >> 16u);

    smB = smA;
    smB.fs_instrs = 348u;
    smB.fs_tex_cat5 = 16u;
    smB.pvtmem_bytes = 256u; // must auto-set HAS_SPILLS (0x0800)
    smB.shader_hash_lo8 = static_cast<uint8_t>(hashB & 0xFFu);
    smB.blake3_hash16 = static_cast<uint16_t>(hashB >> 16u);

    rp_span::WireEvent evA{}, evB{};
    rp_span::pack_shader_meta(1000ull, &smA, &evA);
    rp_span::pack_shader_meta(2000ull, &smB, &evB);
    assert(evA.cpu_flags == rp_span::kShaderFlagStaticV2); // all per-pass bits stripped!
    assert(evB.cpu_flags == static_cast<uint16_t>(rp_span::kShaderFlagStaticV2 | rp_span::kShaderFlagHasSpills));
    assert(rp_span::unpack_sm_sig12(evA.arg0) == shared_sig12);
    assert(rp_span::unpack_sm_sig12(evB.arg0) == shared_sig12);
    assert(rp_span::unpack_sm_hash_lo8(evA.arg1) == static_cast<uint8_t>(hashA & 0xFFu));
    assert(rp_span::unpack_sm_hash_lo8(evB.arg1) == static_cast<uint8_t>(hashB & 0xFFu));
    assert(rp_span::unpack_sm_blake3_hash16(evA.aux) == static_cast<uint16_t>(hashA >> 16u));
    assert(rp_span::unpack_sm_blake3_hash16(evB.aux) == static_cast<uint16_t>(hashB >> 16u));
    assert(rp_span::unpack_sm_hash24(evA.arg1, evA.aux) == (((hashA >> 16u) << 8u) | (hashA & 0xFFu)));
    assert(rp_span::unpack_sm_hash24(evB.arg1, evB.aux) == (((hashB >> 16u) << 8u) | (hashB & 0xFFu)));

    // Idle PRFD -> PRFR -> PRFE pause (Turnip NEVER observed status==0!):
    // Capture 2 directly reports gen=3 -> O(1) invalidation so BOTH shaders re-emit!
    const uint32_t epoch_before = tbl.epoch;
    const uint32_t st_cap2 = 1u | (3u << 8u);
    assert(rp_span::shader_dedup_apply_status(&tbl, st_cap2));
    assert(tbl.epoch == epoch_before + 1u && tbl.count == 0u && tbl.seen_gen24 == 3u);
    assert(rp_span::shader_dedup_claim(&tbl, hashA));
    assert(rp_span::shader_dedup_claim(&tbl, hashB));
    assert(!rp_span::shader_dedup_claim(&tbl, hashA));

    // Same-boot Lean mode switch (PRFL -> status == 0u): pauses & invalidates, blocks claims.
    assert(rp_span::shader_dedup_apply_status(&tbl, 0u));
    assert(tbl.paused == 1u && tbl.count == 0u);
    assert(!rp_span::shader_dedup_claim(&tbl, hashA));
    assert(!rp_span::shader_dedup_claim(&tbl, 0xDEADBEEFu));
    // Repeated status==0u while already paused & empty is a no-op.
    assert(!rp_span::shader_dedup_apply_status(&tbl, 0u));

    // Same-boot resume back to FULL (PRFE -> gen=4): unpauses & re-emits!
    const uint32_t st_cap3 = 1u | (4u << 8u);
    assert(rp_span::shader_dedup_apply_status(&tbl, st_cap3));
    assert(tbl.paused == 0u && tbl.seen_gen24 == 4u && tbl.count == 0u);
    assert(rp_span::shader_dedup_claim(&tbl, hashA));
    assert(rp_span::shader_dedup_claim(&tbl, hashB));

    // Legacy KMD compatibility (gen=0 always: 1 -> 0 -> 1 still invalidates on pause/resume).
    rp_span::ShaderDedupTable leg{};
    rp_span::shader_dedup_init(&leg);
    assert(!rp_span::shader_dedup_apply_status(&leg, 1u));
    assert(rp_span::shader_dedup_claim(&leg, hashA));
    assert(rp_span::shader_dedup_apply_status(&leg, 0u));
    assert(rp_span::shader_dedup_apply_status(&leg, 1u));
    assert(rp_span::shader_dedup_claim(&leg, hashA));

    // 32-bit epoch wrap safety + full 1024-entry saturation safety.
    tbl.epoch = UINT32_MAX;
    rp_span::shader_dedup_invalidate(&tbl);
    assert(tbl.epoch == 1u && tbl.count == 0u);
    for (uint32_t i = 1u; i <= rp_span::kShaderDedupSlots; ++i)
        assert(rp_span::shader_dedup_claim(&tbl, i * 2654435761u | 1u));
    assert(tbl.count == rp_span::kShaderDedupSlots);
    assert(!rp_span::shader_dedup_claim(&tbl, 0xCAFE1234u)); // full table refuses cleanly
    rp_span::shader_dedup_invalidate(&tbl);
    assert(tbl.count == 0u);
    assert(rp_span::shader_dedup_claim(&tbl, 0xCAFE1234u)); // restored in O(1)

    // 3. Verify SYSMEM V2 GPU span carries LOAD | STORE | UBWC | BLEND | DEPTH | PASS_FLAGS_V2.
    rp_span::RpGpuMeta sm_span{};
    sm_span.w16 = 3504u;
    sm_span.h16 = 2190u;
    sm_span.rp_flags = static_cast<uint16_t>(rp_span::kRpFlagSysmem | rp_span::kRpFlagLoad |
                                             rp_span::kRpFlagStore | rp_span::kRpFlagUbwcColor |
                                             rp_span::kRpFlagBlendEn | rp_span::kRpFlagHasDepth |
                                             rp_span::kRpFlagPassFlagsV2);
    sm_span.draws12 = 4u;
    sm_span.pipeline_sig12 = 0x39Bu;
    sm_span.color_fmt8 = 44u;
    sm_span.tiles8 = 0u;
    rp_span::WireEvent sp_ev{};
    rp_span::pack_span(500000ull, 999u, 27000ull, &sm_span, &sp_ev);
    assert(sp_ev.cpu_flags == static_cast<uint16_t>(sm_span.rp_flags | rp_span::kFlagGpuClk));
    assert((sp_ev.cpu_flags & rp_span::kRpFlagSysmem) != 0u);
    assert((sp_ev.cpu_flags & rp_span::kRpFlagLoad) != 0u);
    assert((sp_ev.cpu_flags & rp_span::kRpFlagStore) != 0u);
    assert((sp_ev.cpu_flags & rp_span::kRpFlagPassFlagsV2) != 0u);
    // EVT_RENDER_PASS_STATS (15) mask 0x0F00 must never collide with UBWC/AGGREGATED (0x1000) or V2 (0x8000).
    assert((rp_span::kRpFlagMask & rp_span::kRpFlagUbwcColor) == 0u);
    assert((rp_span::kRpFlagMask & rp_span::kRpFlagPassFlagsV2) == 0u);
    assert((rp_span::kRpFlagMask | rp_span::kRpFlagUbwcColor | rp_span::kRpFlagBlendEn |
            rp_span::kRpFlagHasDepth | rp_span::kRpFlagPassFlagsV2) == rp_span::kRpSpanFlagMask);
}

} // namespace

int main() {
    test_shader_tuning_salt();
    test_exact_finite_fp16_constants();
    test_fp16_pushdown_and_narrow_arith();
    test_sam_f16_and_mediump_input_gates();
    test_barrier_stall_and_flush_elision();
    test_autotune_prior_and_steady_throttle();
    test_linear_scanout_key_isolation_and_stride();
    test_clear_only_tile_fast_path();
    test_patch_embedded_header_identity();
    test_rp_gpu_span_19p2m_ticks_and_env();
    test_rp_gpu_span_wire_packer_and_sig12();
    test_rp_gpu_span_threshold_fallback_and_top_n();
    test_rp_gpu_span_ring_wrap_fifo_discard_and_patch0007();
    test_cb_fence_bind_collection_dedup_and_packing();
    test_shader_meta_packing_clamping_and_dedup_bitmap();
    test_perf_v2_live_gen_sync_and_sig12_collision();
    std::printf("[PASS] test_turnip_cc_opt: all 16 suites passed (stat_count=%u)\n",
                static_cast<unsigned>(TU_CC_OPT_STAT_COUNT));
    return 0;
}
