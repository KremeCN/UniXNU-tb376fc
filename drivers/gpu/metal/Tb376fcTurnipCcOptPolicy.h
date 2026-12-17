/*
 * Copyright (c) 2026 KremeCN and UniXNU-tb376fc Contributors
 * SPDX-License-Identifier: MIT
 *
 * Pure C11/C++17 Adreno 825 (A8xx) Turnip execution-optimization policy
 * helpers for multi-pass fragment blur, compositor Liquid Glass, and deep
 * multi-IB command buffers:
 *   1. Fragment shader FP16 texture-destination / promoted-ALU / mediump-input
 *      eligibility gates and cache UUID tuning salt.
 *   2. Inter-pass barrier optimization state machine:
 *      - Scoped ubwc_coherency_quirk UCHE dirty tracking.
 *      - Back-to-back CCHE_INVALIDATE + WAIT_FOR_IDLE double-WFI elision.
 *      - GMEM-mode oldLayout==UNDEFINED CCU-clean elision.
 *   3. Autotune linear scanout primary history keying, cold-IOVA structural
 *      fallback prior table & steady-state ZPASS_DONE sampling throttle.
 *   4. GMEM-NoBin Clear+Store scissor-disjoint clear-only tile fast path.
 *
 * Self-contained header compiled identically inside Mesa Turnip
 * (src/freedreno/vulkan/tu_cc_opt_policy.h) and host ASan+UBSan unit tests
 * (drivers/gpu/metal/Tb376fcTurnipCcOptPolicy.h).
 */

#ifndef TU_CC_OPT_POLICY_H
#define TU_CC_OPT_POLICY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------
 * 1. Shader Tuning Salt & Fragment FP16 / sam.f16 / Mediump-Input Policy
 * ------------------------------------------------------------------------- */

/* Additional bit mixed into tu_darwin_shader_tuning_mask() and
 * tu_device_get_cache_uuid() when both FP16 relaxation (bit 0) and CC-opt
 * (TU_CC_OPT != 0) are enabled, isolating pipeline cache entries from both
 * upstream (0) and earlier FP16-output-only (3) tuning revisions.
 */
#define TU_CC_OPT_SHADER_FP16_TEX_ALU UINT32_C(1u << 2)

static inline uint32_t
tu_cc_opt_shader_tuning_mask(uint32_t base_mask, bool cc_opt_enabled)
{
   if (cc_opt_enabled && (base_mask & UINT32_C(1)) != 0u)
      return base_mask | TU_CC_OPT_SHADER_FP16_TEX_ALU;
   return base_mask;
}

/* Return true iff an IEEE-754 binary32 bit pattern represents +/-0.0 or a
 * finite normal IEEE-754 binary16 value with zero rounding error.
 * Rejects Inf, NaN, binary32/binary16 subnormals, overflow (> 65504), and
 * inexact mantissas.
 */
static inline bool
tu_cc_opt_f32_bits_is_exact_finite_fp16(uint32_t f32_bits)
{
   const uint32_t exp = (f32_bits >> 23) & UINT32_C(0xFF);
   const uint32_t frac = f32_bits & UINT32_C(0x7FFFFF);
   if (exp == UINT32_C(0xFF))
      return false;
   if (exp == 0u)
      return frac == 0u;
   if (exp < 113u || exp > 142u)
      return false;
   return (frac & UINT32_C(0x1FFF)) == 0u;
}

enum tu_cc_opt_pushdown_op {
   TU_CC_OPT_PUSHDOWN_OTHER = 0,
   TU_CC_OPT_PUSHDOWN_FSAT = 1,
   TU_CC_OPT_PUSHDOWN_FNEG = 2,
   TU_CC_OPT_PUSHDOWN_FABS = 3,
   TU_CC_OPT_PUSHDOWN_FMIN = 4,
   TU_CC_OPT_PUSHDOWN_FMAX = 5,
   TU_CC_OPT_PUSHDOWN_BCSEL = 6,
};

/* Bit-exact IEEE-754 pushdown gate for commuting non-exact f2f16/f2fmp inward
 * across a single-use non-exact scalar float32 op. Exposes f2f16(tex) /
 * f2f16(f2f32(x16)) and allows IR3 to fold sat/neg/abs modifiers into FP16.
 */
static inline bool
tu_cc_opt_fp16_pushdown_eligible(enum tu_cc_opt_pushdown_op op,
                                 bool is_fragment,
                                 bool outer_is_exact,
                                 bool inner_is_exact,
                                 bool single_use,
                                 bool scalar_f32)
{
   if (!is_fragment || outer_is_exact || inner_is_exact || !single_use || !scalar_f32)
      return false;
   switch (op) {
   case TU_CC_OPT_PUSHDOWN_FSAT:
   case TU_CC_OPT_PUSHDOWN_FNEG:
   case TU_CC_OPT_PUSHDOWN_FABS:
   case TU_CC_OPT_PUSHDOWN_FMIN:
   case TU_CC_OPT_PUSHDOWN_FMAX:
   case TU_CC_OPT_PUSHDOWN_BCSEL:
      return true;
   default:
      return false;
   }
}

enum tu_cc_opt_arith_op {
   TU_CC_OPT_ARITH_OTHER = 0,
   TU_CC_OPT_ARITH_FADD = 1,
   TU_CC_OPT_ARITH_FMUL = 2,
   TU_CC_OPT_ARITH_FFMA = 3,
};

enum tu_cc_opt_src_kind {
   TU_CC_OPT_SRC_OTHER = 0,
   TU_CC_OPT_SRC_F2F32_FROM_16 = 1,
   TU_CC_OPT_SRC_EXACT_FP16_CONST = 2,
};

struct tu_cc_opt_narrow_arith_input {
   enum tu_cc_opt_arith_op op;
   bool is_fragment;
   bool outer_is_exact;
   bool inner_is_exact;
   bool single_use;
   bool scalar_f32;
   uint32_t num_srcs;
   enum tu_cc_opt_src_kind srcs[3];
};

/* Eligibility gate for narrowing non-exact f2f16*(op32(f2f32(a16), ...))
 * directly into 16-bit fadd/fmul/ffma on Adreno 825 (eliminating cov.f16f32 +
 * cov.f32f16 mixed-precision stalls and doubling ALU throughput). Requires at
 * least one widened 16-bit operand and every remaining operand to be either
 * widened from 16-bit or an exact finite normal FP16 constant.
 */
static inline bool
tu_cc_opt_fp16_narrow_arith_eligible(const struct tu_cc_opt_narrow_arith_input *in)
{
   if (!in || !in->is_fragment || in->outer_is_exact || in->inner_is_exact ||
       !in->single_use || !in->scalar_f32)
      return false;

   uint32_t expected_srcs = 0u;
   switch (in->op) {
   case TU_CC_OPT_ARITH_FADD:
   case TU_CC_OPT_ARITH_FMUL:
      expected_srcs = 2u;
      break;
   case TU_CC_OPT_ARITH_FFMA:
      expected_srcs = 3u;
      break;
   default:
      return false;
   }
   if (in->num_srcs != expected_srcs)
      return false;

   bool has_f16_src = false;
   for (uint32_t i = 0u; i < expected_srcs; i++) {
      if (in->srcs[i] == TU_CC_OPT_SRC_F2F32_FROM_16) {
         has_f16_src = true;
      } else if (in->srcs[i] != TU_CC_OPT_SRC_EXACT_FP16_CONST) {
         return false;
      }
   }
   return has_f16_src;
}

struct tu_cc_opt_tex_f16_input {
   bool is_fragment;
   bool op_supported;
   bool is_sparse;
   bool is_shadow;
   bool is_float32_dest;
   bool has_if_uses;
   uint32_t use_count;
   bool all_uses_non_exact_f2f16;
};

/* Eligibility gate for direct sam.f16 texture destination lowering in
 * fragment shaders when every use is a non-exact f2f16/f2f16_rtz/f2f16_rtne/
 * f2fmp conversion (unlocking sam.f16 even under RTNE execution modes).
 */
static inline bool
tu_cc_opt_tex_f16_eligible(const struct tu_cc_opt_tex_f16_input *in)
{
   if (!in)
      return false;
   return in->is_fragment &&
          in->op_supported &&
          !in->is_sparse &&
          !in->is_shadow &&
          in->is_float32_dest &&
          !in->has_if_uses &&
          in->use_count > 0u &&
          in->all_uses_non_exact_f2f16;
}

struct tu_cc_opt_frag_in_input {
   bool is_fragment;
   bool is_interpolated_input;
   bool already_mediump;
   bool is_float32_dest;
   bool is_const_zero_offset;
   bool is_color_or_var_slot;
   bool in_linear_or_perspective_mask;
   bool has_if_uses;
   uint32_t use_count;
   bool all_uses_non_exact_f2f16;
};

/* Conservative eligibility gate for marking a non-flat fragment varying load
 * medium_precision so ir3_nir_post_finalize emits bary.f (f16) hr* directly.
 * Rejects flat varyings, system varyings (FragCoord/Pos/Layer/Viewport), and
 * any varying with any FP32 (e.g. UV/coordinate) use.
 */
static inline bool
tu_cc_opt_frag_input_mediump_eligible(const struct tu_cc_opt_frag_in_input *in)
{
   if (!in)
      return false;
   return in->is_fragment &&
          in->is_interpolated_input &&
          !in->already_mediump &&
          in->is_float32_dest &&
          in->is_const_zero_offset &&
          in->is_color_or_var_slot &&
          in->in_linear_or_perspective_mask &&
          !in->has_if_uses &&
          in->use_count > 0u &&
          in->all_uses_non_exact_f2f16;
}

/* -------------------------------------------------------------------------
 * 2. Inter-Pass Barrier Stall & Cache-Flush Elimination Policy
 * ------------------------------------------------------------------------- */

/* Per-command-buffer UCHE write-tracking flags stored in struct tu_cmd_state
 * tail padding (zero ABI layout shift).
 */
#define TU_CC_OPT_UCHE_DIRTY_BIT UINT8_C(1u << 0)

static inline uint8_t
tu_cc_opt_uche_init(bool is_primary_cmd_buffer)
{
   /* Primary CBs begin conservatively dirty in case a prior CB in the queue
    * wrote a UBWC image via shader/compute without an intervening CACHE_CLEAN.
    * Secondary CBs begin clean and merge their dirty bit into the primary CB
    * at vkCmdExecuteCommands(); barriers recorded inside a secondary CB treat
    * UCHE conservatively dirty regardless of this bit.
    */
   return is_primary_cmd_buffer ? TU_CC_OPT_UCHE_DIRTY_BIT : UINT8_C(0);
}

static inline uint8_t
tu_cc_opt_uche_on_shader_write(uint8_t flags)
{
   return (uint8_t)(flags | TU_CC_OPT_UCHE_DIRTY_BIT);
}

static inline uint8_t
tu_cc_opt_uche_on_cache_clean_emitted(uint8_t flags, bool inside_renderpass)
{
   if (inside_renderpass)
      return flags;
   return (uint8_t)(flags & (uint8_t)(~TU_CC_OPT_UCHE_DIRTY_BIT));
}

static inline uint8_t
tu_cc_opt_uche_merge_secondary(uint8_t primary_flags, uint8_t secondary_flags)
{
   return (uint8_t)(primary_flags | secondary_flags);
}

/* Decide whether to emit the ubwc_coherency_quirk forced FD_CACHE_CLEAN on a
 * barrier whose srcStage includes shader stages.
 * When cc_opt_enabled is false, always preserves upstream unconditional clean.
 * When cc_opt_enabled is true, skips the forced clean only for primary CBs
 * outside a render pass whose UCHE dirty bit is clear (no shader/compute UCHE
 * writes since the last emitted FD_CACHE_CLEAN).
 */
static inline bool
tu_cc_opt_need_ubwc_quirk_cache_clean(bool cc_opt_enabled,
                                      bool has_ubwc_coherency_quirk,
                                      bool src_has_shader_stage,
                                      bool is_primary_cmd_buffer,
                                      bool inside_renderpass,
                                      uint8_t uche_flags)
{
   if (!has_ubwc_coherency_quirk || !src_has_shader_stage)
      return false;
   if (!cc_opt_enabled)
      return true;
   if (!is_primary_cmd_buffer || inside_renderpass)
      return true;
   return (uche_flags & TU_CC_OPT_UCHE_DIRTY_BIT) != 0u;
}

/* On A8XX (chip >= 8), CP_CCHE_INVALIDATE is preceded by an unconditional WFI
 * and is itself a synchronous CP register write, with no A7XX RTU workaround
 * between it and the trailing WAIT_FOR_IDLE check. When WAIT_MEM_WRITES is not
 * emitted between them, the second back-to-back WFI is redundant.
 */
static inline bool
tu_cc_opt_elide_post_cche_wfi(bool cc_opt_enabled,
                              uint32_t chip_gen,
                              bool emitted_cche_wfi,
                              bool emitted_rt_workaround,
                              bool has_wait_mem_writes,
                              bool has_wait_for_idle)
{
   return cc_opt_enabled &&
          chip_gen >= 8u &&
          emitted_cche_wfi &&
          !emitted_rt_workaround &&
          !has_wait_mem_writes &&
          has_wait_for_idle;
}

/* When transitioning an image from UNDEFINED/ZERO_INITIALIZED outside a render
 * pass while CCU is already in GMEM mode (gmem == true), CCU was already
 * cleaned and invalidated upon entering GMEM mode; emitting SYSMEM_WRITE keeps
 * downstream cache invalidations while avoiding a redundant FD_CCU_CLEAN_*.
 */
static inline bool
tu_cc_opt_elide_undef_ccu_clean(bool cc_opt_enabled, bool gmem)
{
   return cc_opt_enabled && gmem;
}

/* -------------------------------------------------------------------------
 * 3. Autotune Linear Scanout Keying, Structural Prior & ZPASS_DONE Throttle
 * ------------------------------------------------------------------------- */

#define TU_CC_OPT_PRIOR_TABLE_SIZE             UINT32_C(256)
#define TU_CC_OPT_PRIOR_TABLE_MASK             (TU_CC_OPT_PRIOR_TABLE_SIZE - 1u)
#define TU_CC_OPT_STEADY_MIN_SAMPLES           UINT32_C(8)
#define TU_CC_OPT_STEADY_STRIDE                UINT32_C(16)
#define TU_CC_OPT_STEADY_LINEAR_STRIDE         UINT32_C(4)
#define TU_CC_OPT_STEADY_LINEAR_SYSMEM_STRIDE  TU_CC_OPT_STEADY_LINEAR_STRIDE
#define TU_CC_OPT_STEADY_LINEAR_MIN_DRAWS      UINT32_C(5)
#define TU_CC_OPT_STEADY_MARGIN_NUM            UINT64_C(2)
#define TU_CC_OPT_STEADY_DRIFT_PCT             UINT32_C(25)
#define TU_CC_OPT_STEADY_REGIME_SHIFT_PCT      UINT32_C(40)
#define TU_CC_OPT_STEADY_IDLE_BREAKOUT_NS      UINT64_C(500000000)
#define TU_CC_OPT_STEADY_FAST_ADAPT_SAMPLES    UINT8_C(4)
#define TU_CC_OPT_LINEAR_SCANOUT_MIN_PIXELS    UINT64_C(1000000)
#define TU_CC_OPT_LINEAR_SCANOUT_KEY_DOMAIN    UINT64_C(0xD1B54A32D192ED03)
#define TU_CC_OPT_ATT0_FLAG_SMALL_SCISSOR      UINT32_C(1u << 5)

struct tu_cc_opt_rp_signature {
   uint32_t width;
   uint32_t height;
   uint32_t layers;
   uint32_t attachment_count;
   uint32_t att0_format;
   uint32_t att0_flags;       /* bit0=load, bit1=clear, bit2=store, bit3=stencil_load, bit4=stencil_store, bit5=small_scissor */
   uint32_t draw_bucket;      /* draw-count bucket (fine-grained for 5..15 draws) */
   uint32_t fs_hash;          /* heaviest fragment shader hash (tu_hash32), 0 if none */
   uint32_t draw_bw_bucket;   /* coarse mean drawcall bandwidth-per-sample bucket */
};

/* Fine-grained draw-count bucketing for 5..15 draws (5..6 / 7..9 / 10..11 /
 * 12..15 / 16..23 / 24..63 / 64+) so sparse low-coverage overlays (e.g. d=7
 * or d=12) never share linear scanout rp_history with full-screen passes
 * (e.g. d=6 or d=10) while keeping minor swapchain draw jitter unified.
 */
static inline uint32_t
tu_cc_opt_draw_bucket(uint32_t drawcall_count)
{
   if (drawcall_count < 5u)
      return 0u;
   if (drawcall_count < 7u)
      return 1u;
   if (drawcall_count < 10u)
      return 2u;
   if (drawcall_count < 12u)
      return 3u;
   if (drawcall_count < 16u)
      return 4u;
   if (drawcall_count < 24u)
      return 5u;
   if (drawcall_count < 64u)
      return 6u;
   return 7u;
}

/* Return true iff a valid, non-invalidated draw scissor union covers strictly
 * less than 25% of the render area (e.g. tiny status-bar / corner / indicator
 * overlays). Mixed into att0_flags (TU_CC_OPT_ATT0_FLAG_SMALL_SCISSOR) so tiny
 * sparse passes never pollute full-screen passes sharing the same shader and
 * draw bucket.
 */
static inline bool
tu_cc_opt_scissor_is_small_coverage(uint8_t tb_scissor_flags,
                                    uint32_t ra_x1, uint32_t ra_y1,
                                    uint32_t ra_w, uint32_t ra_h,
                                    uint32_t sc_min_x, uint32_t sc_min_y,
                                    uint32_t sc_max_x, uint32_t sc_max_y)
{
   if ((tb_scissor_flags & UINT8_C(1)) != 0u ||
       (tb_scissor_flags & UINT8_C(2)) == 0u ||
       ra_w == 0u || ra_h == 0u)
      return false;
   const uint64_t ra_x2 = (uint64_t)ra_x1 + (uint64_t)ra_w;
   const uint64_t ra_y2 = (uint64_t)ra_y1 + (uint64_t)ra_h;
   const uint64_t ix1 = ((uint64_t)sc_min_x > (uint64_t)ra_x1) ? (uint64_t)sc_min_x : (uint64_t)ra_x1;
   const uint64_t iy1 = ((uint64_t)sc_min_y > (uint64_t)ra_y1) ? (uint64_t)sc_min_y : (uint64_t)ra_y1;
   const uint64_t ix2 = ((uint64_t)sc_max_x < ra_x2) ? (uint64_t)sc_max_x : ra_x2;
   const uint64_t iy2 = ((uint64_t)sc_max_y < ra_y2) ? (uint64_t)sc_max_y : ra_y2;
   if (ix1 >= ix2 || iy1 >= iy2)
      return true;
   const uint64_t sc_area = (ix2 - ix1) * (iy2 - iy1);
   const uint64_t ra_area = (uint64_t)ra_w * (uint64_t)ra_h;
   return sc_area < (ra_area >> 2);
}

/* Coarse bucket for mean per-sample draw bandwidth (bytes/sample) so opaque
 * (e.g. 4 B/px BGRA8) and blended (e.g. 5..8 B/px BGRA8 RMW) passes never
 * cross-pollute while tolerating minor per-frame opaque/blend draw mix shifts.
 */
static inline uint32_t
tu_cc_opt_draw_bw_bucket(uint32_t mean_bw_per_sample)
{
   if (mean_bw_per_sample == 0u)
      return 0u;
   if (mean_bw_per_sample <= 4u)
      return 1u;
   if (mean_bw_per_sample <= 8u)
      return 2u;
   if (mean_bw_per_sample <= 16u)
      return 3u;
   return 4u;
}

/* SplitMix64-based deterministic hash for IOVA-independent structural RP keys. */
static inline uint64_t
tu_cc_opt_hash_rp_signature(const struct tu_cc_opt_rp_signature *sig)
{
   if (!sig)
      return 0u;
   uint64_t h = UINT64_C(0x9E3779B97F4A7C15);
   const uint64_t words[5] = {
      ((uint64_t)sig->width << 32) | (uint64_t)sig->height,
      ((uint64_t)sig->layers << 32) | (uint64_t)sig->attachment_count,
      ((uint64_t)sig->att0_format << 32) | (uint64_t)sig->att0_flags,
      ((uint64_t)sig->draw_bucket << 32) | (uint64_t)sig->draw_bw_bucket,
      (uint64_t)sig->fs_hash,
   };
   for (uint32_t i = 0u; i < 5u; i++) {
      uint64_t z = h ^ (words[i] + UINT64_C(0x9E3779B97F4A7C15));
      z = (z ^ (z >> 30)) * UINT64_C(0xBF58476D1CE4E5B9);
      z = (z ^ (z >> 27)) * UINT64_C(0x94D049BB133111EB);
      h = z ^ (z >> 31);
   }
   return h ? h : UINT64_C(1);
}

struct tu_cc_opt_linear_scanout_key_input {
   bool cc_opt_enabled;
   bool bandwidth_algo_only;
   bool has_preempt_key_opt;
   bool is_linear_non_ubwc;
   bool per_layer_render_area;
   uint32_t subpass_count;
   uint32_t attachment_count;
   uint32_t samples;
   uint32_t layers;
   bool is_depth_stencil;
   bool store;
   bool will_be_resolved;
   uint32_t fs_hash;
   uint64_t pass_pixel_count;
};

/* Return true iff a render pass should use a slot-independent, pass-discriminated
 * primary rp_history key instead of the upstream per-attachment-IOVA key.
 *
 * Scoped strictly to large (>= 1M px) single-color, 1-sample, 1-layer, stored,
 * non-resolved, uncompressed TILE6_LINEAR (!ubwc) scanout passes in BANDWIDTH
 * autotune mode (without preemption latency key tracking):
 *   1. Isolates sparse passes (distinct fs_hash / draw_bucket / blend bucket)
 *      so they never inherit full-screen sample counts on the same scanout RT.
 *   2. Unifies triple-buffered swapchain slots (distinct attachment IOVAs) into
 *      a single shared rp_history, eliminating cross-slot GMEM/SYSMEM divergence.
 */
static inline bool
tu_cc_opt_linear_scanout_key_eligible(
   const struct tu_cc_opt_linear_scanout_key_input *in)
{
   if (!in)
      return false;
   return in->cc_opt_enabled &&
          in->bandwidth_algo_only &&
          !in->has_preempt_key_opt &&
          in->is_linear_non_ubwc &&
          !in->per_layer_render_area &&
          in->subpass_count == 1u &&
          in->attachment_count == 1u &&
          in->samples == 1u &&
          in->layers == 1u &&
          !in->is_depth_stencil &&
          in->store &&
          !in->will_be_resolved &&
          in->fs_hash != 0u &&
          in->pass_pixel_count >= TU_CC_OPT_LINEAR_SCANOUT_MIN_PIXELS;
}

/* Domain-separated SplitMix64 primary rp_history key hash for large linear
 * non-UBWC scanout passes. Replaces per-swapchain-slot attachment IOVA while
 * discriminating passes by render-area dimensions, format, load/clear/store
 * flags, draw-count bucket, opaque-vs-blended bandwidth bucket, and fs_hash.
 */
static inline uint64_t
tu_cc_opt_hash_linear_scanout_rp_key(const struct tu_cc_opt_rp_signature *sig)
{
   if (!sig)
      return 0u;
   uint64_t h = TU_CC_OPT_LINEAR_SCANOUT_KEY_DOMAIN;
   const uint64_t words[5] = {
      ((uint64_t)sig->width << 32) | (uint64_t)sig->height,
      ((uint64_t)sig->layers << 32) | (uint64_t)sig->attachment_count,
      ((uint64_t)sig->att0_format << 32) | (uint64_t)sig->att0_flags,
      ((uint64_t)sig->draw_bucket << 32) | (uint64_t)sig->draw_bw_bucket,
      (uint64_t)sig->fs_hash,
   };
   for (uint32_t i = 0u; i < 5u; i++) {
      uint64_t z = h ^ (words[i] + UINT64_C(0x9E3779B97F4A7C15));
      z = (z ^ (z >> 30)) * UINT64_C(0xBF58476D1CE4E5B9);
      z = (z ^ (z >> 27)) * UINT64_C(0x94D049BB133111EB);
      h = z ^ (z >> 31);
   }
   return h ? h : UINT64_C(1);
}

struct tu_cc_opt_prior_slot {
   uint64_t sig_hash;
   uint64_t ema_samples;
   uint32_t obs_count;
   uint32_t _pad;
};

struct tu_cc_opt_prior_table {
   struct tu_cc_opt_prior_slot slots[TU_CC_OPT_PRIOR_TABLE_SIZE];
};

static inline void
tu_cc_opt_prior_table_init(struct tu_cc_opt_prior_table *tbl)
{
   if (!tbl)
      return;
   memset(tbl, 0, sizeof(*tbl));
}

static inline void
tu_cc_opt_prior_table_update(struct tu_cc_opt_prior_table *tbl,
                             uint64_t sig_hash,
                             uint64_t samples)
{
   if (!tbl || sig_hash == 0u || samples == 0u)
      return;
   const uint32_t idx = (uint32_t)(sig_hash ^ (sig_hash >> 32)) & TU_CC_OPT_PRIOR_TABLE_MASK;
   struct tu_cc_opt_prior_slot *slot = &tbl->slots[idx];
   if (slot->sig_hash != sig_hash || slot->obs_count == 0u) {
      slot->sig_hash = sig_hash;
      slot->ema_samples = samples;
      slot->obs_count = 1u;
      return;
   }
   /* 25% EMA alpha (overflow-safe integer arithmetic). */
   const uint64_t prev = slot->ema_samples;
   slot->ema_samples = prev - (prev >> 2) + (samples >> 2);
   if (slot->ema_samples == 0u)
      slot->ema_samples = 1u;
   if (slot->obs_count < UINT32_MAX)
      slot->obs_count++;
}

static inline uint64_t
tu_cc_opt_prior_table_lookup(const struct tu_cc_opt_prior_table *tbl,
                             uint64_t sig_hash)
{
   if (!tbl || sig_hash == 0u)
      return 0u;
   const uint32_t idx = (uint32_t)(sig_hash ^ (sig_hash >> 32)) & TU_CC_OPT_PRIOR_TABLE_MASK;
   const struct tu_cc_opt_prior_slot *slot = &tbl->slots[idx];
   if (slot->sig_hash == sig_hash && slot->obs_count > 0u)
      return slot->ema_samples;
   return 0u;
}

/* Resolve effective mean_samples for bandwidth evaluation:
 * uses the primary IOVA-keyed history whenever it has real samples; on a cold
 * miss (primary_mean_samples == 0) falls back to the structural prior.
 */
static inline uint64_t
tu_cc_opt_resolve_mean_samples(bool cc_opt_enabled,
                               uint64_t primary_mean_samples,
                               uint64_t prior_mean_samples,
                               bool *out_used_prior)
{
   if (out_used_prior)
      *out_used_prior = false;
   if (primary_mean_samples > 0u)
      return primary_mean_samples;
   if (cc_opt_enabled && prior_mean_samples > 0u) {
      if (out_used_prior)
         *out_used_prior = true;
      return prior_mean_samples;
   }
   return 0u;
}

struct tu_cc_opt_steady_state {
   uint32_t real_sample_count;
   uint32_t last_drawcall_count;
   uint32_t skip_counter;
   uint8_t  last_decision_decisive;
   uint8_t  last_mode_sysmem;
   uint8_t  fast_adapt_remaining;
   uint8_t  last_is_large_linear;
   uint64_t last_eval_ts_ns;
};

static inline bool
tu_cc_opt_bandwidth_is_decisive(uint64_t sysmem_bw, uint64_t gmem_bw)
{
   const uint64_t lo = (sysmem_bw < gmem_bw) ? sysmem_bw : gmem_bw;
   const uint64_t hi = (sysmem_bw < gmem_bw) ? gmem_bw : sysmem_bw;
   if (hi == 0u)
      return false;
   if (lo == 0u)
      return true;
   /* Decisive iff hi >= 2 * lo (overflow-safe). */
   return (hi / TU_CC_OPT_STEADY_MARGIN_NUM) >= lo;
}

static inline bool
tu_cc_opt_drawcount_stable(uint32_t prev_draws, uint32_t cur_draws)
{
   if (prev_draws == 0u || cur_draws == 0u)
      return false;
   const uint32_t diff = (cur_draws >= prev_draws) ? (cur_draws - prev_draws)
                                                   : (prev_draws - cur_draws);
   return ((uint64_t)diff * UINT64_C(100)) <=
          ((uint64_t)prev_draws * (uint64_t)TU_CC_OPT_STEADY_DRIFT_PCT);
}

/* Return true iff an observed real sample count diverges strictly beyond
 * TU_CC_OPT_STEADY_REGIME_SHIFT_PCT (40%) from the tracked EMA mean,
 * indicating a coverage regime shift (e.g. full-screen swipe settling into a
 * sparse overlay or vice versa). Uses overflow-safe 64-bit integer math.
 */
static inline bool
tu_cc_opt_sample_regime_shifted(uint64_t prev_mean_samples,
                                uint64_t new_samples)
{
   if (prev_mean_samples == 0u)
      return false;
   const uint64_t diff = (new_samples >= prev_mean_samples)
      ? (new_samples - prev_mean_samples)
      : (prev_mean_samples - new_samples);
   /* diff / prev_mean > 40 / 100 <=> diff * 5 > prev_mean * 2. */
   if (diff > (UINT64_MAX / UINT64_C(5)))
      return true;
   if (prev_mean_samples > (UINT64_MAX / UINT64_C(2)))
      return (diff / UINT64_C(2)) > (prev_mean_samples / UINT64_C(5));
   return (diff * UINT64_C(5)) > (prev_mean_samples * UINT64_C(2));
}

/* Return true iff strictly more than TU_CC_OPT_STEADY_IDLE_BREAKOUT_NS
 * (500 ms) elapsed since the previous evaluation of this rp_history, so the
 * next invocation breaks out of steady-state sampling immediately.
 */
static inline bool
tu_cc_opt_steady_idle_gap_exceeded(uint64_t prev_eval_ts_ns,
                                   uint64_t now_ts_ns)
{
   return prev_eval_ts_ns != 0u &&
          now_ts_ns > prev_eval_ts_ns &&
          (now_ts_ns - prev_eval_ts_ns) > TU_CC_OPT_STEADY_IDLE_BREAKOUT_NS;
}

/* Return the steady-state ZPASS_DONE sampling stride for this render pass.
 * Large (>= 1M px) uncompressed linear non-UBWC passes with >= 5 draws use a
 * symmetric tight stride (4 instead of 16) in BOTH GMEM and SYSMEM so rapid
 * coverage ramps and cooldowns are detected within <= 4 frames without adding
 * ZPASS_DONE overhead to small passes, UBWC/tiled passes, or sparse <5-draw
 * passes.
 */
static inline uint32_t
tu_cc_opt_steady_effective_stride(const struct tu_cc_opt_steady_state *st,
                                  bool is_large_linear_non_ubwc,
                                  uint32_t cur_drawcall_count)
{
   if (st &&
       is_large_linear_non_ubwc &&
       cur_drawcall_count >= TU_CC_OPT_STEADY_LINEAR_MIN_DRAWS) {
      return TU_CC_OPT_STEADY_LINEAR_STRIDE;
   }
   return TU_CC_OPT_STEADY_STRIDE;
}

/* Decide whether to attach an autotune rp_entry (emitting ZPASS_DONE events
 * and a trailing submit fence IB) for this render pass invocation.
 * Returns true when GPU sampling should run; false when steady-state sampling
 * can be skipped cleanly (re-sampling 1 in every effective stride frames, or
 * immediately upon >500 ms idle gap, active fast-adapt regime shift, draw-count
 * drift, or non-decisive bandwidth margin).
 */
static inline bool
tu_cc_opt_steady_should_sample_for_pass_at(struct tu_cc_opt_steady_state *st,
                                           bool cc_opt_enabled,
                                           bool bandwidth_algo_only,
                                           bool preempt_optimize_enabled,
                                           uint32_t cur_drawcall_count,
                                           bool is_large_linear_non_ubwc,
                                           uint64_t now_ts_ns)
{
   if (!st || !cc_opt_enabled || !bandwidth_algo_only || preempt_optimize_enabled)
      return true;

   st->last_is_large_linear = is_large_linear_non_ubwc ? UINT8_C(1) : UINT8_C(0);

   const bool idle_breakout =
      is_large_linear_non_ubwc &&
      (now_ts_ns != 0u) &&
      tu_cc_opt_steady_idle_gap_exceeded(st->last_eval_ts_ns, now_ts_ns);
   if (now_ts_ns != 0u)
      st->last_eval_ts_ns = now_ts_ns;

   if (idle_breakout) {
      st->skip_counter = 0u;
      st->fast_adapt_remaining = TU_CC_OPT_STEADY_FAST_ADAPT_SAMPLES;
      return true;
   }

   if ((is_large_linear_non_ubwc && st->fast_adapt_remaining > 0u) ||
       st->real_sample_count < TU_CC_OPT_STEADY_MIN_SAMPLES ||
       st->last_decision_decisive == 0u ||
       !tu_cc_opt_drawcount_stable(st->last_drawcall_count, cur_drawcall_count)) {
      st->skip_counter = 0u;
      return true;
   }

   const uint32_t stride = tu_cc_opt_steady_effective_stride(
      st, is_large_linear_non_ubwc, cur_drawcall_count);
   st->skip_counter++;
   if (st->skip_counter >= stride) {
      st->skip_counter = 0u;
      return true;
   }
   return false;
}

static inline bool
tu_cc_opt_steady_should_sample_for_pass(struct tu_cc_opt_steady_state *st,
                                        bool cc_opt_enabled,
                                        bool bandwidth_algo_only,
                                        bool preempt_optimize_enabled,
                                        uint32_t cur_drawcall_count,
                                        bool is_large_linear_non_ubwc)
{
   return tu_cc_opt_steady_should_sample_for_pass_at(
      st, cc_opt_enabled, bandwidth_algo_only, preempt_optimize_enabled,
      cur_drawcall_count, is_large_linear_non_ubwc, UINT64_C(0));
}

static inline bool
tu_cc_opt_steady_should_sample(struct tu_cc_opt_steady_state *st,
                               bool cc_opt_enabled,
                               bool bandwidth_algo_only,
                               bool preempt_optimize_enabled,
                               uint32_t cur_drawcall_count)
{
   return tu_cc_opt_steady_should_sample_for_pass_at(
      st, cc_opt_enabled, bandwidth_algo_only, preempt_optimize_enabled,
      cur_drawcall_count, false, UINT64_C(0));
}

/* Record arrival of a real GPU ZPASS_DONE sample. Returns true when fast EMA
 * adaptation (alpha = 0.5 instead of 0.1) should be applied for this sample:
 * either a >40% regime shift just occurred (which also resets skip_counter = 0
 * and arms TU_CC_OPT_STEADY_FAST_ADAPT_SAMPLES consecutive stride-1 samples),
 * or an active idle-gap / regime-shift breakout still has remaining fast-adapt
 * samples.
 */
static inline bool
tu_cc_opt_steady_note_real_sample_ex(struct tu_cc_opt_steady_state *st,
                                     bool cc_opt_enabled,
                                     uint64_t prev_mean_samples,
                                     uint64_t new_samples)
{
   if (!st)
      return false;
   if (st->real_sample_count < UINT32_MAX)
      st->real_sample_count++;
   if (!cc_opt_enabled || st->last_is_large_linear == 0u)
      return false;
   if (tu_cc_opt_sample_regime_shifted(prev_mean_samples, new_samples)) {
      st->skip_counter = 0u;
      st->fast_adapt_remaining = TU_CC_OPT_STEADY_FAST_ADAPT_SAMPLES;
      return true;
   }
   if (st->fast_adapt_remaining > 0u) {
      st->fast_adapt_remaining--;
      return true;
   }
   return false;
}

static inline void
tu_cc_opt_steady_note_real_sample(struct tu_cc_opt_steady_state *st)
{
   if (!st)
      return;
   if (st->real_sample_count < UINT32_MAX)
      st->real_sample_count++;
}

static inline void
tu_cc_opt_steady_note_decision(struct tu_cc_opt_steady_state *st,
                               uint32_t drawcall_count,
                               uint64_t sysmem_bw,
                               uint64_t gmem_bw)
{
   if (!st)
      return;
   st->last_drawcall_count = drawcall_count;
   st->last_decision_decisive =
      tu_cc_opt_bandwidth_is_decisive(sysmem_bw, gmem_bw) ? UINT8_C(1) : UINT8_C(0);
   st->last_mode_sysmem = (sysmem_bw <= gmem_bw) ? UINT8_C(1) : UINT8_C(0);
}

/* -------------------------------------------------------------------------
 * 4. GMEM-NoBin Clear+Store Scissor-Disjoint Clear-Only Tile Fast Path
 * ------------------------------------------------------------------------- */

enum tu_cc_opt_tile_action {
   TU_CC_OPT_TILE_FULL_DRAW = 0,
   TU_CC_OPT_TILE_SKIP = 1,
   TU_CC_OPT_TILE_CLEAR_ONLY = 2,
};

struct tu_cc_opt_clear_only_input {
   bool cc_opt_enabled;
   bool scissor_cull_enabled;
   bool has_generic_clear;
   uint32_t chip_gen;
   bool hw_binning;
   bool has_fdm;
   bool per_layer_render_area;
   uint32_t subpass_count;
   uint32_t num_views;
   uint32_t fb_layers;
   uint8_t tb_scissor_flags;
   bool xfb_used;
   bool has_queries_or_cond_pred;
   bool allow_ib2_skipping;
   bool has_lrz_valid;
   bool has_fsr_attachment;
   bool has_any_load;
   bool has_any_resolve_or_msaa;
   bool has_stored_depth_stencil;
   bool has_stored_color_clear;
   bool has_nonempty_render_area;
   bool has_valid_clamped_box;
};

/* Eligibility gate for emitting a lightweight clear+store tile body (skipping
 * draw_cs replay completely) on tiles strictly disjoint from the clamped draw
 * scissor union in Clear+Store GMEM-NoBin color passes.
 */
static inline bool
tu_cc_opt_clear_only_pass_eligible(const struct tu_cc_opt_clear_only_input *in)
{
   if (!in)
      return false;
   return in->cc_opt_enabled &&
          in->scissor_cull_enabled &&
          in->has_generic_clear &&
          in->chip_gen >= 7u &&
          !in->hw_binning &&
          !in->has_fdm &&
          !in->per_layer_render_area &&
          in->subpass_count == 1u &&
          in->num_views <= 1u &&
          in->fb_layers == 1u &&
          (in->tb_scissor_flags & UINT8_C(1)) == 0u &&
          (in->tb_scissor_flags & UINT8_C(2)) != 0u &&
          !in->xfb_used &&
          !in->has_queries_or_cond_pred &&
          !in->allow_ib2_skipping &&
          !in->has_lrz_valid &&
          !in->has_fsr_attachment &&
          !in->has_any_load &&
          !in->has_any_resolve_or_msaa &&
          !in->has_stored_depth_stencil &&
          in->has_stored_color_clear &&
          in->has_nonempty_render_area &&
          in->has_valid_clamped_box;
}

static inline enum tu_cc_opt_tile_action
tu_cc_opt_classify_tile(bool full_skip_active,
                        bool clear_only_active,
                        uint32_t tile_w,
                        uint32_t tile_h,
                        uint32_t tile_x,
                        uint32_t tile_y,
                        uint32_t max_vp,
                        uint32_t cx1,
                        uint32_t cy1,
                        uint32_t cx2,
                        uint32_t cy2)
{
   if (!full_skip_active && !clear_only_active)
      return TU_CC_OPT_TILE_FULL_DRAW;
   if (tile_w == 0u || tile_h == 0u || cx1 >= cx2 || cy1 >= cy2)
      return TU_CC_OPT_TILE_FULL_DRAW;

   const uint64_t tx_lo64 = (uint64_t)tile_w * (uint64_t)tile_x;
   const uint64_t ty_lo64 = (uint64_t)tile_h * (uint64_t)tile_y;
   uint64_t tx_hi64 = tx_lo64 + (uint64_t)tile_w;
   uint64_t ty_hi64 = ty_lo64 + (uint64_t)tile_h;
   if (tx_hi64 > (uint64_t)max_vp)
      tx_hi64 = (uint64_t)max_vp;
   if (ty_hi64 > (uint64_t)max_vp)
      ty_hi64 = (uint64_t)max_vp;

   const bool disjoint =
      (tx_hi64 <= (uint64_t)cx1) || (tx_lo64 >= (uint64_t)cx2) ||
      (ty_hi64 <= (uint64_t)cy1) || (ty_lo64 >= (uint64_t)cy2);
   if (!disjoint)
      return TU_CC_OPT_TILE_FULL_DRAW;

   if (full_skip_active)
      return TU_CC_OPT_TILE_SKIP;
   return TU_CC_OPT_TILE_CLEAR_ONLY;
}

/* -------------------------------------------------------------------------
 * 5. Lock-Free Telemetry Counter Indices (exported via tu_cc_opt_stats)
 * ------------------------------------------------------------------------- */

enum tu_cc_opt_stat_idx {
   TU_CC_OPT_STAT_ENABLED = 0,
   TU_CC_OPT_STAT_SHADER_FP16_PUSHED = 1,
   TU_CC_OPT_STAT_SHADER_FP16_NARROWED = 2,
   TU_CC_OPT_STAT_SHADER_SAM_F16_FOLDED = 3,
   TU_CC_OPT_STAT_SHADER_MEDIUMP_INPUT = 4,
   TU_CC_OPT_STAT_UBWC_CLEAN_ELIDED = 5,
   TU_CC_OPT_STAT_UBWC_CLEAN_KEPT = 6,
   TU_CC_OPT_STAT_CCHE_WFI_ELIDED = 7,
   TU_CC_OPT_STAT_UNDEF_CCU_CLEAN_ELIDED = 8,
   TU_CC_OPT_STAT_AUTOTUNE_PRIOR_HITS = 9,
   TU_CC_OPT_STAT_AUTOTUNE_ZPASS_SKIPPED = 10,
   TU_CC_OPT_STAT_CLEAR_ONLY_TILES = 11,
   TU_CC_OPT_STAT_COUNT = 12,
};

#ifdef __cplusplus
}
#endif

#endif /* TU_CC_OPT_POLICY_H */
