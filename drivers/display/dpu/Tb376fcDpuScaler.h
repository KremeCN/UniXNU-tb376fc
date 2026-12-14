/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / DPU 9.2)
 * Opt-In Hardware QSEED4 (qseed3lite, rev 0x3004) Internal Render Resolution
 * Scaler for Dual-DSI Split-LM (VIG_0 + VIG_1 -> Native 3504x2190 @ 120 Hz).
 *
 * Boot-arg `tb376fc-dpu-scale=<mode>`:
 *   - 0 (default): OFF — native 3504x2190, 0 QSEED4/SW_PIX_EXT writes,
 *                  100% bit-identical to unscaled direct scanout.
 *   - 1 (opt-in) : 2560x1600 -> 3504x2190 (-46.6% pixels, exact 16:10,
 *                  VIG_0/VIG_1 1280x1600 -> 1752x2190, phase_step=0x00176105).
 *   - 2 (opt-in) : 2880x1800 -> 3504x2190 (-32.4% pixels, exact 16:10,
 *                  VIG_0/VIG_1 1440x1800 -> 1752x2190, phase_step=0x001a4d26).
 *   - Any other value fails closed to mode 0 (native 3504x2190).
 *
 * Hardware invariants (verified against stock TB376FC msm_drm.ko, running.dts,
 * and live SM8735P 120 Hz DPU MMIO captures):
 *   - VIG_0 (+0x04000 from MDP base 0x0ae01000) & VIG_1 (+0x06000) share
 *     CTL_0_FLUSH (+0x15018) mask 0x3 (BIT(0) | BIT(1)), latching SSPP,
 *     SW_PIX_EXT, and QSEED4 shadow registers atomically on next VSYNC.
 *   - Live SM8735P SSPP_SRC_OP_MODE (+0x038) sets SW_PIX_EXT_OVERRIDE (BIT(31));
 *     all 9 SW_PIX_EXT registers MUST be updated atomically with SSPP_SRC_SIZE
 *     so SSPP DMA never overfetches past a smaller scaled IOSurface.
 *   - QSEED3_OP_MODE (+0x0a04) is written strictly LAST on each pipe before
 *     CTL_0_FLUSH = 0x3.
 *   - Bilinear filter config (y_rgb_filter_cfg = 3, dir_en = 0, de_en = 0,
 *     lut_flag = 0) requires zero LUT DMA upload.
 *   - Steady-state scaled flips write ONLY SRC0_ADDR, SRC_YSTRIDE0, and
 *     CTL_0_FLUSH = 0x3 (0 extra MMIO writes per flip).
 *
 * Strictly freestanding ISO C11 (-pedantic) + C++17 compatible:
 *   - 0 FP/SIMD (-mgeneral-regs-only safe)
 *   - 0 dynamic allocation, 0 libc builtins
 *   - 0 new NativeLegacyDisplay class members (file-static POD state only)
 */
#ifndef TB376FC_DPU_SCALER_H
#define TB376FC_DPU_SCALER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Physical Panel Geometry & Supported Opt-In Modes
 * ============================================================================ */
#define TB376FC_DPU_SCALER_PHYS_WIDTH             UINT32_C(3504)
#define TB376FC_DPU_SCALER_PHYS_HEIGHT            UINT32_C(2190)
#define TB376FC_DPU_SCALER_PHYS_HALF_WIDTH        UINT32_C(1752)
#define TB376FC_DPU_SCALER_PHYS_STRIDE            UINT32_C(14016) /* 0x36c0 */

#define TB376FC_DPU_SCALER_MODE1_WIDTH            UINT32_C(2560)
#define TB376FC_DPU_SCALER_MODE1_HEIGHT           UINT32_C(1600)
#define TB376FC_DPU_SCALER_MODE1_HALF_WIDTH       UINT32_C(1280)

#define TB376FC_DPU_SCALER_MODE2_WIDTH            UINT32_C(2880)
#define TB376FC_DPU_SCALER_MODE2_HEIGHT           UINT32_C(1800)
#define TB376FC_DPU_SCALER_MODE2_HALF_WIDTH       UINT32_C(1440)

enum {
    TB376FC_DPU_SCALER_MODE_OFF       = 0U,
    TB376FC_DPU_SCALER_MODE_2560X1600 = 1U,
    TB376FC_DPU_SCALER_MODE_2880X1800 = 2U
};

enum {
    TB376FC_DPU_SCALER_HW_UNKNOWN = 0U,
    TB376FC_DPU_SCALER_HW_NATIVE  = 1U,
    TB376FC_DPU_SCALER_HW_SCALED  = 2U
};

/* ============================================================================
 * 2. SM8735P DPU 9.2 VIG_0 / VIG_1 SSPP + SW_PIX_EXT + QSEED4 Register Map
 *    MDP-relative offsets are relative to PA 0x0ae01000 (mapped len 0x8f000).
 * ============================================================================ */
#define TB376FC_DPU_SCALER_VIG0_MDP_OFF           UINT32_C(0x04000) /* PA 0x0ae05000 */
#define TB376FC_DPU_SCALER_VIG1_MDP_OFF           UINT32_C(0x06000) /* PA 0x0ae07000 */
#define TB376FC_DPU_SCALER_CTL0_FLUSH_MDP_OFF     UINT32_C(0x15018) /* PA 0x0ae16018 */
#define TB376FC_DPU_SCALER_CTL0_FLUSH_VIG01_MASK  UINT32_C(0x00000003)

/* SSPP register offsets (relative to VIG_n base) */
#define TB376FC_DPU_SSPP_REG_SRC_SIZE             UINT32_C(0x0000)
#define TB376FC_DPU_SSPP_REG_SRC_IMG_SIZE         UINT32_C(0x0004)
#define TB376FC_DPU_SSPP_REG_SRC_XY               UINT32_C(0x0008)
#define TB376FC_DPU_SSPP_REG_OUT_SIZE             UINT32_C(0x000C)
#define TB376FC_DPU_SSPP_REG_OUT_XY               UINT32_C(0x0010)
#define TB376FC_DPU_SSPP_REG_SRC0_ADDR            UINT32_C(0x0014)
#define TB376FC_DPU_SSPP_REG_SRC_YSTRIDE0         UINT32_C(0x0024)
#define TB376FC_DPU_SSPP_REG_SRC_FORMAT           UINT32_C(0x0030)
#define TB376FC_DPU_SSPP_REG_SRC_OP_MODE          UINT32_C(0x0038)

#define TB376FC_DPU_SSPP_SRC_FORMAT_ALPHA_ENABLE  (UINT32_C(1) << 8)
#define TB376FC_DPU_SSPP_SRC_OP_SW_PIX_EXT_OVR    (UINT32_C(1) << 31)

/* SW_PIX_EXT register offsets (relative to VIG_n base; 9 registers) */
#define TB376FC_DPU_SW_PIX_EXT_C0_LR              UINT32_C(0x0100)
#define TB376FC_DPU_SW_PIX_EXT_C0_TB              UINT32_C(0x0104)
#define TB376FC_DPU_SW_PIX_EXT_C0_REQ_PIXELS      UINT32_C(0x0108)
#define TB376FC_DPU_SW_PIX_EXT_C1C2_LR            UINT32_C(0x0110)
#define TB376FC_DPU_SW_PIX_EXT_C1C2_TB            UINT32_C(0x0114)
#define TB376FC_DPU_SW_PIX_EXT_C1C2_REQ_PIXELS    UINT32_C(0x0118)
#define TB376FC_DPU_SW_PIX_EXT_C3_LR              UINT32_C(0x0120)
#define TB376FC_DPU_SW_PIX_EXT_C3_TB              UINT32_C(0x0124)
#define TB376FC_DPU_SW_PIX_EXT_C3_REQ_PIXELS      UINT32_C(0x0128)

/* QSEED4 (qseed3lite, rev 0x3004) register offsets (relative to VIG_n base; sub-block +0x0a00) */
#define TB376FC_DPU_QSEED_SUBBLK_OFF              UINT32_C(0x0A00)
#define TB376FC_DPU_QSEED_REG_HW_VERSION          UINT32_C(0x0A00)
#define TB376FC_DPU_QSEED_REG_OP_MODE             UINT32_C(0x0A04)
#define TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_H      UINT32_C(0x0A10)
#define TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_V      UINT32_C(0x0A14)
#define TB376FC_DPU_QSEED_REG_PHASE_STEP_UV_H     UINT32_C(0x0A18)
#define TB376FC_DPU_QSEED_REG_PHASE_STEP_UV_V     UINT32_C(0x0A1C)
#define TB376FC_DPU_QSEED_REG_PRELOAD             UINT32_C(0x0A20)
#define TB376FC_DPU_QSEED_REG_SRC_SIZE_Y          UINT32_C(0x0A40)
#define TB376FC_DPU_QSEED_REG_SRC_SIZE_UV         UINT32_C(0x0A44)
#define TB376FC_DPU_QSEED_REG_DST_SIZE            UINT32_C(0x0A48)
#define TB376FC_DPU_QSEED_REG_DE_LPF_BLEND        UINT32_C(0x0A64)
#define TB376FC_DPU_QSEED_REG_PHASE_INIT_Y_H      UINT32_C(0x0A90)
#define TB376FC_DPU_QSEED_REG_PHASE_INIT_Y_V      UINT32_C(0x0A94)
#define TB376FC_DPU_QSEED_REG_PHASE_INIT_UV_H     UINT32_C(0x0A98)
#define TB376FC_DPU_QSEED_REG_PHASE_INIT_UV_V     UINT32_C(0x0A9C)

/* QSEED4 fixed-point and op-mode constants (sde_hw_setup_scaler3 / sde_init_scaler_blk) */
#define TB376FC_DPU_QSEED_PHASE_SHIFT             UINT32_C(21)
#define TB376FC_DPU_QSEED_PHASE_STEP_MASK         UINT32_C(0x00FFFFFF)
#define TB376FC_DPU_QSEED_PHASE_INIT_MASK         UINT32_C(0x001FFFFF)
#define TB376FC_DPU_QSEED_PRELOAD_QSEED4          UINT32_C(0x02040204) /* px=4, py=2 */
#define TB376FC_DPU_QSEED_DE_LPF_BLEND_OFF        UINT32_C(0x3FF00000)
#define TB376FC_DPU_QSEED_OP_MODE_ABL_BYPASS      UINT32_C(0x00004000)
#define TB376FC_DPU_QSEED_OP_MODE_OPAQUE_BILINEAR UINT32_C(0x80034001)
#define TB376FC_DPU_QSEED_OP_MODE_ALPHA_BILINEAR  UINT32_C(0xA0034401)

/* Number of transition registers written per pipe (3 SSPP + 9 SW_PIX_EXT + 14 QSEED4) */
#define TB376FC_DPU_SCALER_TRANSITION_REGS_PER_PIPE UINT32_C(26)

/* ============================================================================
 * 3. Data Structures (Pure C11 POD — Zero C++ Constructors / __mod_init_func)
 * ============================================================================ */
typedef struct Tb376fcDpuScalerPlan {
    uint32_t mode;
    uint32_t src_w;
    uint32_t src_h;
    uint32_t src_half_w;
    uint32_t dst_w;
    uint32_t dst_h;
    uint32_t dst_half_w;
    uint32_t phase_step_h;
    uint32_t phase_step_v;
    uint32_t preload;
    uint32_t de_lpf_blend;
    uint32_t src_size_reg;
    uint32_t src_img_size_reg;
    uint32_t dst_size_reg;
    uint32_t pipe_src_xy[2];
    bool     enabled;
} Tb376fcDpuScalerPlan;

typedef struct Tb376fcDpuScalerPipeRegs {
    /* SSPP programmable source rectangle (3 regs) */
    uint32_t src_size;
    uint32_t src_img_size;
    uint32_t src_xy;
    /* SSPP read-only snapshot metadata */
    uint32_t out_size;
    uint32_t out_xy;
    uint32_t src_format;
    uint32_t src_op_mode;
    /* SW_PIX_EXT (9 regs) */
    uint32_t pe_c0_lr;
    uint32_t pe_c0_tb;
    uint32_t pe_c0_req;
    uint32_t pe_c1c2_lr;
    uint32_t pe_c1c2_tb;
    uint32_t pe_c1c2_req;
    uint32_t pe_c3_lr;
    uint32_t pe_c3_tb;
    uint32_t pe_c3_req;
    /* QSEED4 read-only version + 14 programmable regs */
    uint32_t qseed_hw_version;
    uint32_t qseed_phase_init_y_h;
    uint32_t qseed_phase_init_y_v;
    uint32_t qseed_phase_init_uv_h;
    uint32_t qseed_phase_init_uv_v;
    uint32_t qseed_phase_step_y_h;
    uint32_t qseed_phase_step_y_v;
    uint32_t qseed_phase_step_uv_h;
    uint32_t qseed_phase_step_uv_v;
    uint32_t qseed_preload;
    uint32_t qseed_src_size_y;
    uint32_t qseed_src_size_uv;
    uint32_t qseed_dst_size;
    uint32_t qseed_de_lpf_blend;
    uint32_t qseed_op_mode;
} Tb376fcDpuScalerPipeRegs;

typedef struct Tb376fcDpuScalerMmioOps {
    void *ctx;
    uint32_t (*read32)(void *ctx, uint32_t mdp_off);
    void (*write32)(void *ctx, uint32_t mdp_off, uint32_t val);
} Tb376fcDpuScalerMmioOps;

typedef struct Tb376fcDpuScalerState {
    Tb376fcDpuScalerPlan     plan;
    Tb376fcDpuScalerPipeRegs abl_snap[2];
    uint32_t                 pipe_op_mode_scaled[2];
    uint32_t                 hw_state;
    uint32_t                 programs_scaled;
    uint32_t                 programs_native;
    uint32_t                 wake_invalidations;
    uint32_t                 req_mode;
    uint32_t                 diag_stage;     /* 0=off, 1=planned, 2=fail_plan, 3=fail_direct, 4=fail_snap, 5=ready */
    uint32_t                 diag_fail_pipe;
    uint32_t                 diag_fail_mask;
    bool                     snapshot_valid;
} Tb376fcDpuScalerState;

/* ============================================================================
 * 4. Pure Integer Register & Geometry Helpers
 * ============================================================================ */
static inline uint32_t tb376fc_dpu_scaler_pack_wh(uint32_t w, uint32_t h) {
    return ((h & UINT32_C(0xFFFF)) << 16U) | (w & UINT32_C(0xFFFF));
}

static inline uint32_t tb376fc_dpu_scaler_vig_mdp_off(uint32_t pipe_idx) {
    return (pipe_idx == 0U) ? TB376FC_DPU_SCALER_VIG0_MDP_OFF
                            : TB376FC_DPU_SCALER_VIG1_MDP_OFF;
}

/*
 * Exact 3.21 fixed-point phase step matching QCOM sde_hw_setup_scaler3:
 *   phase_step = floor((src_dim << 21) / dst_dim) & 0x00ffffff
 * Guarantees dst_dim * phase_step <= (src_dim << 21) (zero overfetch).
 */
static inline uint32_t tb376fc_dpu_scaler_phase_step(uint32_t src_dim, uint32_t dst_dim) {
    if (src_dim == 0U || dst_dim == 0U) {
        return 0U;
    }
    return (uint32_t)((((uint64_t)src_dim << TB376FC_DPU_QSEED_PHASE_SHIFT) /
                       (uint64_t)dst_dim) &
                      (uint64_t)TB376FC_DPU_QSEED_PHASE_STEP_MASK);
}

static inline uint32_t tb376fc_dpu_scaler_op_mode_for_format(uint32_t src_format) {
    return ((src_format & TB376FC_DPU_SSPP_SRC_FORMAT_ALPHA_ENABLE) != 0U)
        ? TB376FC_DPU_QSEED_OP_MODE_ALPHA_BILINEAR
        : TB376FC_DPU_QSEED_OP_MODE_OPAQUE_BILINEAR;
}

static inline void tb376fc_dpu_scaler_zero_pipe_regs(Tb376fcDpuScalerPipeRegs *r) {
    if (r == NULL) {
        return;
    }
    r->src_size              = 0U;
    r->src_img_size          = 0U;
    r->src_xy                = 0U;
    r->out_size              = 0U;
    r->out_xy                = 0U;
    r->src_format            = 0U;
    r->src_op_mode           = 0U;
    r->pe_c0_lr              = 0U;
    r->pe_c0_tb              = 0U;
    r->pe_c0_req             = 0U;
    r->pe_c1c2_lr            = 0U;
    r->pe_c1c2_tb            = 0U;
    r->pe_c1c2_req           = 0U;
    r->pe_c3_lr              = 0U;
    r->pe_c3_tb              = 0U;
    r->pe_c3_req             = 0U;
    r->qseed_hw_version      = 0U;
    r->qseed_phase_init_y_h  = 0U;
    r->qseed_phase_init_y_v  = 0U;
    r->qseed_phase_init_uv_h = 0U;
    r->qseed_phase_init_uv_v = 0U;
    r->qseed_phase_step_y_h  = 0U;
    r->qseed_phase_step_y_v  = 0U;
    r->qseed_phase_step_uv_h = 0U;
    r->qseed_phase_step_uv_v = 0U;
    r->qseed_preload         = 0U;
    r->qseed_src_size_y      = 0U;
    r->qseed_src_size_uv     = 0U;
    r->qseed_dst_size        = 0U;
    r->qseed_de_lpf_blend    = 0U;
    r->qseed_op_mode         = 0U;
}

/*
 * Fail-closed plan validator for `tb376fc-dpu-scale=<mode>`.
 * Only activates when ALL invariants hold:
 *   - req_mode is 1 (2560x1600) or 2 (2880x1800)
 *   - dpu_scanout_mode >= 2
 *   - primary_ready is true (primary display + DPU relocation active)
 *   - physical panel is exactly 3504x2190 (split-LM 1752x2190 per pipe)
 * Otherwise fails closed cleanly to mode 0 (native phys_w x phys_h).
 */
static inline bool tb376fc_dpu_scaler_plan_init(
    Tb376fcDpuScalerPlan *plan,
    uint32_t req_mode,
    uint32_t dpu_scanout_mode,
    bool primary_ready,
    uint32_t phys_w,
    uint32_t phys_h) {
    uint32_t src_w = phys_w;
    uint32_t src_h = phys_h;
    uint32_t src_half_w = phys_w / 2U;
    uint32_t dst_half_w = phys_w / 2U;
    uint32_t step_h = 0U;
    uint32_t step_v = 0U;

    if (plan == NULL) {
        return false;
    }

    plan->mode             = TB376FC_DPU_SCALER_MODE_OFF;
    plan->src_w            = phys_w;
    plan->src_h            = phys_h;
    plan->src_half_w       = dst_half_w;
    plan->dst_w            = phys_w;
    plan->dst_h            = phys_h;
    plan->dst_half_w       = dst_half_w;
    plan->phase_step_h     = 0U;
    plan->phase_step_v     = 0U;
    plan->preload          = TB376FC_DPU_QSEED_PRELOAD_QSEED4;
    plan->de_lpf_blend     = TB376FC_DPU_QSEED_DE_LPF_BLEND_OFF;
    plan->src_size_reg     = tb376fc_dpu_scaler_pack_wh(dst_half_w, phys_h);
    plan->src_img_size_reg = tb376fc_dpu_scaler_pack_wh(phys_w, phys_h);
    plan->dst_size_reg     = tb376fc_dpu_scaler_pack_wh(dst_half_w, phys_h);
    plan->pipe_src_xy[0]   = 0U;
    plan->pipe_src_xy[1]   = dst_half_w;
    plan->enabled          = false;

    if (req_mode == TB376FC_DPU_SCALER_MODE_2560X1600) {
        src_w = TB376FC_DPU_SCALER_MODE1_WIDTH;
        src_h = TB376FC_DPU_SCALER_MODE1_HEIGHT;
    } else if (req_mode == TB376FC_DPU_SCALER_MODE_2880X1800) {
        src_w = TB376FC_DPU_SCALER_MODE2_WIDTH;
        src_h = TB376FC_DPU_SCALER_MODE2_HEIGHT;
    } else {
        return false;
    }

    if (!primary_ready || dpu_scanout_mode < 2U) {
        return false;
    }
    if (phys_w != TB376FC_DPU_SCALER_PHYS_WIDTH ||
        phys_h != TB376FC_DPU_SCALER_PHYS_HEIGHT) {
        return false;
    }

    src_half_w = src_w / 2U;
    if ((src_w & 1U) != 0U || src_half_w == 0U || src_h == 0U ||
        src_half_w >= dst_half_w || src_h >= phys_h) {
        return false;
    }
    /* Enforce exact aspect ratio parity (16:10) */
    if (((uint64_t)src_w * (uint64_t)phys_h) != ((uint64_t)phys_w * (uint64_t)src_h)) {
        return false;
    }
    /* Enforce 16-pixel / 64-byte split-LM seam fetch alignment */
    if ((src_half_w & 15U) != 0U) {
        return false;
    }

    step_h = tb376fc_dpu_scaler_phase_step(src_half_w, dst_half_w);
    step_v = tb376fc_dpu_scaler_phase_step(src_h, phys_h);
    if (step_h == 0U || step_h != step_v) {
        return false;
    }

    plan->mode             = req_mode;
    plan->src_w            = src_w;
    plan->src_h            = src_h;
    plan->src_half_w       = src_half_w;
    plan->dst_w            = phys_w;
    plan->dst_h            = phys_h;
    plan->dst_half_w       = dst_half_w;
    plan->phase_step_h     = step_h;
    plan->phase_step_v     = step_v;
    plan->preload          = TB376FC_DPU_QSEED_PRELOAD_QSEED4;
    plan->de_lpf_blend     = TB376FC_DPU_QSEED_DE_LPF_BLEND_OFF;
    plan->src_size_reg     = tb376fc_dpu_scaler_pack_wh(src_half_w, src_h);
    plan->src_img_size_reg = tb376fc_dpu_scaler_pack_wh(src_w, src_h);
    plan->dst_size_reg     = tb376fc_dpu_scaler_pack_wh(dst_half_w, phys_h);
    plan->pipe_src_xy[0]   = 0U;
    plan->pipe_src_xy[1]   = src_half_w;
    plan->enabled          = true;
    return true;
}

static inline bool tb376fc_dpu_scaler_state_init(
    Tb376fcDpuScalerState *st,
    uint32_t req_mode,
    uint32_t dpu_scanout_mode,
    bool primary_ready,
    uint32_t phys_w,
    uint32_t phys_h) {
    if (st == NULL) {
        return false;
    }
    tb376fc_dpu_scaler_zero_pipe_regs(&st->abl_snap[0]);
    tb376fc_dpu_scaler_zero_pipe_regs(&st->abl_snap[1]);
    st->pipe_op_mode_scaled[0] = TB376FC_DPU_QSEED_OP_MODE_OPAQUE_BILINEAR;
    st->pipe_op_mode_scaled[1] = TB376FC_DPU_QSEED_OP_MODE_OPAQUE_BILINEAR;
    st->hw_state               = TB376FC_DPU_SCALER_HW_NATIVE;
    st->programs_scaled        = 0U;
    st->programs_native        = 0U;
    st->wake_invalidations     = 0U;
    st->req_mode               = req_mode;
    st->diag_stage             = 0U;
    st->diag_fail_pipe         = 0U;
    st->diag_fail_mask         = 0U;
    st->snapshot_valid         = false;
    {
        const bool ok = tb376fc_dpu_scaler_plan_init(
            &st->plan, req_mode, dpu_scanout_mode, primary_ready, phys_w, phys_h);
        if (ok) {
            st->diag_stage = 1U;
        } else if (req_mode != TB376FC_DPU_SCALER_MODE_OFF) {
            st->diag_stage = 2U;
        }
        return ok;
    }
}

static inline void tb376fc_dpu_scaler_disable(Tb376fcDpuScalerState *st) {
    uint32_t dst_w = 0U;
    uint32_t dst_h = 0U;
    if (st == NULL) {
        return;
    }
    dst_w = st->plan.dst_w;
    dst_h = st->plan.dst_h;
    (void)tb376fc_dpu_scaler_plan_init(
        &st->plan, TB376FC_DPU_SCALER_MODE_OFF, 0U, false, dst_w, dst_h);
    st->hw_state       = TB376FC_DPU_SCALER_HW_NATIVE;
    st->snapshot_valid = false;
}

/* ============================================================================
 * 5. ABL Snapshot Capture, Scaled Register Builder & Atomic Pipe Programming
 * ============================================================================ */
static inline bool tb376fc_dpu_scaler_capture_snapshot(
    Tb376fcDpuScalerState *st,
    const Tb376fcDpuScalerMmioOps *ops) {
    uint32_t p = 0U;
    if (st == NULL || !st->plan.enabled) {
        return false;
    }
    if (ops == NULL || ops->read32 == NULL) {
        tb376fc_dpu_scaler_disable(st);
        return false;
    }

    for (p = 0U; p < 2U; ++p) {
        const uint32_t base = tb376fc_dpu_scaler_vig_mdp_off(p);
        Tb376fcDpuScalerPipeRegs *r = &st->abl_snap[p];
        const uint32_t expect_xy = (p == 0U) ? 0U : st->plan.dst_half_w;

        r->src_size              = ops->read32(ops->ctx, base + TB376FC_DPU_SSPP_REG_SRC_SIZE);
        r->src_img_size          = ops->read32(ops->ctx, base + TB376FC_DPU_SSPP_REG_SRC_IMG_SIZE);
        r->src_xy                = ops->read32(ops->ctx, base + TB376FC_DPU_SSPP_REG_SRC_XY);
        r->out_size              = ops->read32(ops->ctx, base + TB376FC_DPU_SSPP_REG_OUT_SIZE);
        r->out_xy                = ops->read32(ops->ctx, base + TB376FC_DPU_SSPP_REG_OUT_XY);
        r->src_format            = ops->read32(ops->ctx, base + TB376FC_DPU_SSPP_REG_SRC_FORMAT);
        r->src_op_mode           = ops->read32(ops->ctx, base + TB376FC_DPU_SSPP_REG_SRC_OP_MODE);

        r->pe_c0_lr              = ops->read32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C0_LR);
        r->pe_c0_tb              = ops->read32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C0_TB);
        r->pe_c0_req             = ops->read32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C0_REQ_PIXELS);
        r->pe_c1c2_lr            = ops->read32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C1C2_LR);
        r->pe_c1c2_tb            = ops->read32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C1C2_TB);
        r->pe_c1c2_req           = ops->read32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C1C2_REQ_PIXELS);
        r->pe_c3_lr              = ops->read32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C3_LR);
        r->pe_c3_tb              = ops->read32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C3_TB);
        r->pe_c3_req             = ops->read32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C3_REQ_PIXELS);

        r->qseed_hw_version      = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_HW_VERSION);
        r->qseed_phase_init_y_h  = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_INIT_Y_H);
        r->qseed_phase_init_y_v  = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_INIT_Y_V);
        r->qseed_phase_init_uv_h = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_INIT_UV_H);
        r->qseed_phase_init_uv_v = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_INIT_UV_V);
        r->qseed_phase_step_y_h  = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_H);
        r->qseed_phase_step_y_v  = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_V);
        r->qseed_phase_step_uv_h = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_STEP_UV_H);
        r->qseed_phase_step_uv_v = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_STEP_UV_V);
        r->qseed_preload         = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PRELOAD);
        r->qseed_src_size_y      = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_SRC_SIZE_Y);
        r->qseed_src_size_uv     = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_SRC_SIZE_UV);
        r->qseed_dst_size        = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_DST_SIZE);
        r->qseed_de_lpf_blend    = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_DE_LPF_BLEND);
        r->qseed_op_mode         = ops->read32(ops->ctx, base + TB376FC_DPU_QSEED_REG_OP_MODE);

        uint32_t fail_mask = 0U;
        const bool out_xy_ok = (r->out_xy == 0U) ||
                               ((p == 1U) && (r->out_xy == st->plan.dst_half_w));
        if (r->out_size != st->plan.dst_size_reg) { fail_mask |= UINT32_C(0x01); }
        if (!out_xy_ok)                           { fail_mask |= UINT32_C(0x02); }
        if (r->src_size != st->plan.dst_size_reg) { fail_mask |= UINT32_C(0x04); }
        if (r->src_xy != expect_xy)               { fail_mask |= UINT32_C(0x08); }
        if (r->src_format == 0U || r->src_format == UINT32_C(0xFFFFFFFF)) { fail_mask |= UINT32_C(0x10); }
        if (r->qseed_hw_version == UINT32_C(0xFFFFFFFF)) { fail_mask |= UINT32_C(0x20); }
        if (fail_mask != 0U) {
            st->diag_stage     = 4U;
            st->diag_fail_pipe = p;
            st->diag_fail_mask = fail_mask;
            tb376fc_dpu_scaler_disable(st);
            return false;
        }

        st->pipe_op_mode_scaled[p] = tb376fc_dpu_scaler_op_mode_for_format(r->src_format);
    }

    st->snapshot_valid = true;
    st->diag_stage     = 5U;
    st->hw_state       = TB376FC_DPU_SCALER_HW_NATIVE;
    return true;
}

static inline bool tb376fc_dpu_scaler_build_scaled_pipe_regs(
    const Tb376fcDpuScalerState *st,
    uint32_t pipe_idx,
    Tb376fcDpuScalerPipeRegs *out_regs) {
    if (st == NULL || !st->plan.enabled || pipe_idx >= 2U || out_regs == NULL) {
        return false;
    }

    tb376fc_dpu_scaler_zero_pipe_regs(out_regs);

    out_regs->src_size              = st->plan.src_size_reg;
    out_regs->src_img_size          = st->plan.src_img_size_reg;
    out_regs->src_xy                = st->plan.pipe_src_xy[pipe_idx];
    out_regs->out_size              = st->plan.dst_size_reg;
    out_regs->out_xy                = 0U;
    out_regs->src_format            = st->abl_snap[pipe_idx].src_format;
    out_regs->src_op_mode           = st->abl_snap[pipe_idx].src_op_mode;

    out_regs->pe_c0_lr              = 0U;
    out_regs->pe_c0_tb              = 0U;
    out_regs->pe_c0_req             = st->plan.src_size_reg;
    out_regs->pe_c1c2_lr            = 0U;
    out_regs->pe_c1c2_tb            = 0U;
    out_regs->pe_c1c2_req           = st->plan.src_size_reg;
    out_regs->pe_c3_lr              = 0U;
    out_regs->pe_c3_tb              = 0U;
    out_regs->pe_c3_req             = st->plan.src_size_reg;

    out_regs->qseed_hw_version      = st->abl_snap[pipe_idx].qseed_hw_version;
    out_regs->qseed_phase_init_y_h  = 0U;
    out_regs->qseed_phase_init_y_v  = 0U;
    out_regs->qseed_phase_init_uv_h = 0U;
    out_regs->qseed_phase_init_uv_v = 0U;
    out_regs->qseed_phase_step_y_h  = st->plan.phase_step_h & TB376FC_DPU_QSEED_PHASE_STEP_MASK;
    out_regs->qseed_phase_step_y_v  = st->plan.phase_step_v & TB376FC_DPU_QSEED_PHASE_STEP_MASK;
    out_regs->qseed_phase_step_uv_h = st->plan.phase_step_h & TB376FC_DPU_QSEED_PHASE_STEP_MASK;
    out_regs->qseed_phase_step_uv_v = st->plan.phase_step_v & TB376FC_DPU_QSEED_PHASE_STEP_MASK;
    out_regs->qseed_preload         = st->plan.preload;
    out_regs->qseed_src_size_y      = st->plan.src_size_reg;
    out_regs->qseed_src_size_uv     = st->plan.src_size_reg;
    out_regs->qseed_dst_size        = st->plan.dst_size_reg;
    out_regs->qseed_de_lpf_blend    = st->plan.de_lpf_blend;
    out_regs->qseed_op_mode         = st->pipe_op_mode_scaled[pipe_idx];
    return true;
}

static inline bool tb376fc_dpu_scaler_needs_program(
    const Tb376fcDpuScalerState *st,
    bool want_scaled) {
    uint32_t target = 0U;
    if (st == NULL || !st->plan.enabled || !st->snapshot_valid) {
        return false;
    }
    target = want_scaled ? (uint32_t)TB376FC_DPU_SCALER_HW_SCALED
                         : (uint32_t)TB376FC_DPU_SCALER_HW_NATIVE;
    return st->hw_state != target;
}

/*
 * Program SSPP source rects (3) + SW_PIX_EXT (9) + QSEED4 (14, OP_MODE LAST)
 * for one VIG pipe when transitioning between native and scaled modes or after
 * ULPS wake cache invalidation.
 *
 * Steady-state flips (hw_state already matches want_scaled) and mode=0 (OFF)
 * execute 0 MMIO writes and return false.
 *
 * Caller MUST call this for pipe 0 and pipe 1 inside the VBlank-guarded,
 * IRQ-masked flip window BEFORE CTL_0_FLUSH = 0x3, and call
 * `tb376fc_dpu_scaler_commit_hw_state()` after both pipes + flush are issued.
 */
static inline bool tb376fc_dpu_scaler_program_pipe(
    const Tb376fcDpuScalerState *st,
    const Tb376fcDpuScalerMmioOps *ops,
    uint32_t pipe_idx,
    bool want_scaled) {
    Tb376fcDpuScalerPipeRegs scaled_regs;
    const Tb376fcDpuScalerPipeRegs *src = NULL;
    uint32_t base = 0U;

    if (!tb376fc_dpu_scaler_needs_program(st, want_scaled)) {
        return false;
    }
    if (ops == NULL || ops->write32 == NULL || pipe_idx >= 2U) {
        return false;
    }

    if (want_scaled) {
        if (!tb376fc_dpu_scaler_build_scaled_pipe_regs(st, pipe_idx, &scaled_regs)) {
            return false;
        }
        src = &scaled_regs;
    } else {
        src = &st->abl_snap[pipe_idx];
    }

    base = tb376fc_dpu_scaler_vig_mdp_off(pipe_idx);

    /* 1. SSPP source geometry (3 writes; SSPP_OUT_SIZE / OUT_XY stay untouched) */
    ops->write32(ops->ctx, base + TB376FC_DPU_SSPP_REG_SRC_SIZE,     src->src_size);
    ops->write32(ops->ctx, base + TB376FC_DPU_SSPP_REG_SRC_IMG_SIZE, src->src_img_size);
    ops->write32(ops->ctx, base + TB376FC_DPU_SSPP_REG_SRC_XY,       src->src_xy);

    /* 2. SW_PIX_EXT (9 writes; required when SW_PIX_EXT_OVERRIDE BIT(31)=1) */
    ops->write32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C0_LR,          src->pe_c0_lr);
    ops->write32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C0_TB,          src->pe_c0_tb);
    ops->write32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C0_REQ_PIXELS,  src->pe_c0_req);
    ops->write32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C1C2_LR,        src->pe_c1c2_lr);
    ops->write32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C1C2_TB,        src->pe_c1c2_tb);
    ops->write32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C1C2_REQ_PIXELS,src->pe_c1c2_req);
    ops->write32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C3_LR,          src->pe_c3_lr);
    ops->write32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C3_TB,          src->pe_c3_tb);
    ops->write32(ops->ctx, base + TB376FC_DPU_SW_PIX_EXT_C3_REQ_PIXELS,  src->pe_c3_req);

    /* 3. QSEED4 parameters (13 writes) */
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_INIT_Y_H,  src->qseed_phase_init_y_h);
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_INIT_Y_V,  src->qseed_phase_init_y_v);
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_INIT_UV_H, src->qseed_phase_init_uv_h);
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_INIT_UV_V, src->qseed_phase_init_uv_v);
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_H,  src->qseed_phase_step_y_h);
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_V,  src->qseed_phase_step_y_v);
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_STEP_UV_H, src->qseed_phase_step_uv_h);
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PHASE_STEP_UV_V, src->qseed_phase_step_uv_v);
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_PRELOAD,         src->qseed_preload);
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_SRC_SIZE_Y,      src->qseed_src_size_y);
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_SRC_SIZE_UV,     src->qseed_src_size_uv);
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_DST_SIZE,        src->qseed_dst_size);
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_DE_LPF_BLEND,    src->qseed_de_lpf_blend);

    /* 4. QSEED3_OP_MODE written STRICTLY LAST (14th QSEED4 register) */
    ops->write32(ops->ctx, base + TB376FC_DPU_QSEED_REG_OP_MODE,         src->qseed_op_mode);
    return true;
}

static inline void tb376fc_dpu_scaler_commit_hw_state(
    Tb376fcDpuScalerState *st,
    bool want_scaled) {
    uint32_t target = 0U;
    if (st == NULL || !st->plan.enabled || !st->snapshot_valid) {
        return;
    }
    target = want_scaled ? (uint32_t)TB376FC_DPU_SCALER_HW_SCALED
                         : (uint32_t)TB376FC_DPU_SCALER_HW_NATIVE;
    if (st->hw_state != target) {
        st->hw_state = target;
        if (want_scaled) {
            st->programs_scaled = st->programs_scaled + 1U;
        } else {
            st->programs_native = st->programs_native + 1U;
        }
    }
}

/*
 * Invalidate cached QSEED4 hardware state on ULPS / display power wake so the
 * first post-wake flip atomically reprograms SSPP + SW_PIX_EXT + QSEED4.
 */
static inline void tb376fc_dpu_scaler_invalidate_cache(Tb376fcDpuScalerState *st) {
    if (st == NULL || !st->plan.enabled || !st->snapshot_valid) {
        return;
    }
    st->hw_state = TB376FC_DPU_SCALER_HW_UNKNOWN;
    st->wake_invalidations = st->wake_invalidations + 1U;
}

/* ============================================================================
 * 6. Logical vs Physical Dimension Helpers (PE_Video / Fallback / Snapshot)
 * ============================================================================ */
static inline void tb376fc_dpu_scaler_expected_phys_dims(
    const Tb376fcDpuScalerState *st,
    uint32_t logical_w,
    uint32_t logical_h,
    uint32_t *out_phys_w,
    uint32_t *out_phys_h) {
    const uint32_t pw = (st != NULL && st->plan.enabled) ? st->plan.dst_w : logical_w;
    const uint32_t ph = (st != NULL && st->plan.enabled) ? st->plan.dst_h : logical_h;
    if (out_phys_w != NULL) {
        *out_phys_w = pw;
    }
    if (out_phys_h != NULL) {
        *out_phys_h = ph;
    }
}

static inline bool tb376fc_dpu_scaler_validate_pe_video(
    const Tb376fcDpuScalerState *st,
    uint32_t logical_w,
    uint32_t logical_h,
    uint32_t video_w,
    uint32_t video_h) {
    uint32_t expect_w = 0U;
    uint32_t expect_h = 0U;
    tb376fc_dpu_scaler_expected_phys_dims(st, logical_w, logical_h, &expect_w, &expect_h);
    return (video_w == expect_w) &&
           (video_h == expect_h) &&
           (logical_w > 0U) &&
           (logical_h > 0U) &&
           (logical_w <= video_w) &&
           (logical_h <= video_h);
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_DPU_SCALER_H */
