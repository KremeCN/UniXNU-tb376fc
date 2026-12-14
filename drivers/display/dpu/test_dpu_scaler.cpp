// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 ASan+UBSan unit test suite for SM8735P DPU 9.2 QSEED4
// Opt-In Internal Render Resolution Scaling (`Tb376fcDpuScaler.h`):
//   - Suite 1: Register offsets, phase steps (2560x1600 & 2880x1800), and fail-closed validation
//   - Suite 2: Exact VIG_0/VIG_1 SSPP + SW_PIX_EXT + QSEED4 values (opaque & alpha) + OP_MODE-last order
//   - Suite 3: Full VBlank-guarded atomic flip lifecycle, 0 steady-state overhead, ABL restore & ULPS wake
//   - Suite 4: Touch (Tb376fcTouchFilter.h) & Stylus (Tb376fcStylus.h) accuracy across 0/90/180/270 deg
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <unordered_map>
#include <vector>

#include "Tb376fcDisplayCore.h"
#include "Tb376fcDpuScaler.h"
#include "../../input/touch/Tb376fcStylus.h"
#include "../../input/touch/Tb376fcTouchFilter.h"

namespace {

struct WriteEvent {
    uint32_t off;
    uint32_t val;
    bool irqMasked;
};

struct MockMdp {
    std::unordered_map<uint32_t, uint32_t> regs;
    std::vector<WriteEvent> writes;
    uint32_t readCount = 0U;
    uint32_t curFrame = 100U;
    uint32_t curLine = 400U;
    uint64_t timeUs = 10000ULL;
    bool irqMasked = false;

    uint32_t read32(uint32_t off) {
        ++readCount;
        auto it = regs.find(off);
        return (it != regs.end()) ? it->second : 0U;
    }

    void write32(uint32_t off, uint32_t val) {
        regs[off] = val;
        writes.push_back({ off, val, irqMasked });
    }

    void clearTrace() {
        writes.clear();
        readCount = 0U;
    }
};

static uint32_t mockScalerRead32(void *ctx, uint32_t off) {
    return static_cast<MockMdp *>(ctx)->read32(off);
}

static void mockScalerWrite32(void *ctx, uint32_t off, uint32_t val) {
    static_cast<MockMdp *>(ctx)->write32(off, val);
}

// Seed realistic SM8735P live ABL 3504x2190 split-LM state on VIG_0 and VIG_1,
// including distinct non-zero QSEED4 sentinel values to prove byte-exact restore.
static void seedAblNativeMdp(MockMdp &mdp, uint32_t srcFormat) {
    mdp.regs.clear();
    mdp.clearTrace();
    const uint32_t vigBases[2] = {
        TB376FC_DPU_SCALER_VIG0_MDP_OFF,
        TB376FC_DPU_SCALER_VIG1_MDP_OFF,
    };
    for (uint32_t p = 0U; p < 2U; ++p) {
        const uint32_t b = vigBases[p];
        mdp.regs[b + TB376FC_DPU_SSPP_REG_SRC_SIZE]         = 0x088E06D8U; // 2190 x 1752
        mdp.regs[b + TB376FC_DPU_SSPP_REG_SRC_IMG_SIZE]     = 0x088E0DB0U; // 2190 x 3504
        mdp.regs[b + TB376FC_DPU_SSPP_REG_SRC_XY]           = (p == 0U) ? 0x00000000U : 0x000006D8U;
        mdp.regs[b + TB376FC_DPU_SSPP_REG_OUT_SIZE]         = 0x088E06D8U;
        mdp.regs[b + TB376FC_DPU_SSPP_REG_OUT_XY]           = 0x00000000U;
        mdp.regs[b + TB376FC_DPU_SSPP_REG_SRC0_ADDR]        = 0x80000000U;
        mdp.regs[b + TB376FC_DPU_SSPP_REG_SRC_YSTRIDE0]     = 0x000036C0U;
        mdp.regs[b + TB376FC_DPU_SSPP_REG_SRC_FORMAT]       = srcFormat;
        mdp.regs[b + TB376FC_DPU_SSPP_REG_SRC_OP_MODE]      = TB376FC_DPU_SSPP_SRC_OP_SW_PIX_EXT_OVR;

        mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C0_LR]          = 0x00000000U;
        mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C0_TB]          = 0x00000000U;
        mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C0_REQ_PIXELS]  = 0x088E06D8U;
        mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C1C2_LR]        = 0x00000000U;
        mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C1C2_TB]        = 0x00000000U;
        mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C1C2_REQ_PIXELS]= 0x088E06D8U;
        mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C3_LR]          = 0x00000000U;
        mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C3_TB]          = 0x00000000U;
        mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C3_REQ_PIXELS]  = 0x088E06D8U;

        // Distinct non-zero sentinel QSEED4 registers so byte-exact restore is strictly verified
        const uint32_t tag = (p + 1U) << 12U;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_HW_VERSION]      = 0x30040000U;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_INIT_Y_H]  = 0x00000011U | tag;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_INIT_Y_V]  = 0x00000022U | tag;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_INIT_UV_H] = 0x00000033U | tag;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_INIT_UV_V] = 0x00000044U | tag;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_H]  = 0x00200000U;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_V]  = 0x00200000U;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_STEP_UV_H] = 0x00200000U;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_STEP_UV_V] = 0x00200000U;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_PRELOAD]         = 0x01010101U | tag;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_SRC_SIZE_Y]      = 0x088E06D8U;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_SRC_SIZE_UV]     = 0x088E06D8U;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_DST_SIZE]        = 0x088E06D8U;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_DE_LPF_BLEND]    = 0x12340000U | tag;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_OP_MODE]         = TB376FC_DPU_QSEED_OP_MODE_ABL_BYPASS;
    }
    mdp.regs[TB376FC_DPU_SCALER_CTL0_FLUSH_MDP_OFF] = 0U;
}

struct MockFlipHarness {
    MockMdp *mdp;
    Tb376fcDpuScalerState *scaler;
    bool wantScaled;
};

static bool harnessReadCounters(void *ctx, uint32_t *outFrame, uint32_t *outLine) {
    auto *h = static_cast<MockFlipHarness *>(ctx);
    *outFrame = h->mdp->curFrame;
    *outLine = h->mdp->curLine;
    return true;
}
static uint64_t harnessNowUs(void *ctx) { return static_cast<MockFlipHarness *>(ctx)->mdp->timeUs; }
static void harnessDelayUs(void *ctx, uint32_t us) {
    auto *h = static_cast<MockFlipHarness *>(ctx);
    h->mdp->timeUs += us;
    h->mdp->curLine = (h->mdp->curLine + 1U) % 2440U;
    if (h->mdp->curLine == 0U) {
        h->mdp->curFrame += 1U;
    }
}
static uint32_t harnessIrqMask(void *ctx) {
    auto *h = static_cast<MockFlipHarness *>(ctx);
    const uint32_t prev = h->mdp->irqMasked ? 0U : 1U;
    h->mdp->irqMasked = true;
    return prev;
}
static void harnessIrqRestore(void *ctx, uint32_t prev) {
    static_cast<MockFlipHarness *>(ctx)->mdp->irqMasked = (prev == 0U);
}
static uint32_t harnessReadFrame(void *ctx) {
    return static_cast<MockFlipHarness *>(ctx)->mdp->curFrame;
}
static void harnessWriteVig0(void *ctx, uint32_t iova, uint32_t stride) {
    auto *h = static_cast<MockFlipHarness *>(ctx);
    h->mdp->write32(TB376FC_DPU_SCALER_VIG0_MDP_OFF + TB376FC_DPU_SSPP_REG_SRC0_ADDR, iova);
    h->mdp->write32(TB376FC_DPU_SCALER_VIG0_MDP_OFF + TB376FC_DPU_SSPP_REG_SRC_YSTRIDE0, stride & 0xFFFFU);
    if (h->scaler->plan.enabled) {
        const Tb376fcDpuScalerMmioOps sops = { h->mdp, mockScalerRead32, mockScalerWrite32 };
        (void)tb376fc_dpu_scaler_program_pipe(h->scaler, &sops, 0U, h->wantScaled);
    }
}
static void harnessWriteVig1(void *ctx, uint32_t iova, uint32_t stride) {
    auto *h = static_cast<MockFlipHarness *>(ctx);
    h->mdp->write32(TB376FC_DPU_SCALER_VIG1_MDP_OFF + TB376FC_DPU_SSPP_REG_SRC0_ADDR, iova);
    h->mdp->write32(TB376FC_DPU_SCALER_VIG1_MDP_OFF + TB376FC_DPU_SSPP_REG_SRC_YSTRIDE0, stride & 0xFFFFU);
    if (h->scaler->plan.enabled) {
        const Tb376fcDpuScalerMmioOps sops = { h->mdp, mockScalerRead32, mockScalerWrite32 };
        (void)tb376fc_dpu_scaler_program_pipe(h->scaler, &sops, 1U, h->wantScaled);
    }
}
static void harnessWriteCtlFlush(void *ctx, uint32_t mask) {
    auto *h = static_cast<MockFlipHarness *>(ctx);
    h->mdp->write32(TB376FC_DPU_SCALER_CTL0_FLUSH_MDP_OFF, mask);
}

static void runAtomicFlip(MockMdp &mdp, Tb376fcDpuScalerState &st,
                          uint32_t iova, uint32_t stride, bool wantScaled) {
    MockFlipHarness h = { &mdp, &st, wantScaled && st.plan.enabled };
    const Tb376fcDispFlipOps ops = {
        &h,
        harnessReadCounters,
        harnessNowUs,
        harnessDelayUs,
        harnessIrqMask,
        harnessIrqRestore,
        harnessReadFrame,
        harnessWriteVig0,
        harnessWriteVig1,
        harnessWriteCtlFlush,
    };
    Tb376fcDispFlipDiag diag = {};
    tb376fcDispFlipAtomicWithVblankGuard(
        &ops, iova, stride, 2440U,
        TB376FC_DISP_VBLANK_GUARD_LINES,
        TB376FC_DISP_VBLANK_SPIN_MAX_US,
        &diag);
    if (st.plan.enabled) {
        tb376fc_dpu_scaler_commit_hw_state(&st, h.wantScaled);
    }
}

// ============================================================================
// Suite 1: Exact Register Offsets, Phase Steps & Fail-Closed Plan Validation
// ============================================================================
static void testOffsetsAndPlanValidation() {
    // Verify SM8735P DPU 9.2 MDP-relative & VIG-relative offsets
    assert(TB376FC_DPU_SCALER_VIG0_MDP_OFF == 0x04000U);
    assert(TB376FC_DPU_SCALER_VIG1_MDP_OFF == 0x06000U);
    assert(TB376FC_DPU_SCALER_CTL0_FLUSH_MDP_OFF == 0x15018U);
    assert(TB376FC_DPU_SCALER_CTL0_FLUSH_VIG01_MASK == 0x3U);

    assert(TB376FC_DPU_SSPP_REG_SRC_SIZE == 0x000U);
    assert(TB376FC_DPU_SSPP_REG_SRC_IMG_SIZE == 0x004U);
    assert(TB376FC_DPU_SSPP_REG_SRC_XY == 0x008U);
    assert(TB376FC_DPU_SSPP_REG_OUT_SIZE == 0x00CU);
    assert(TB376FC_DPU_SSPP_REG_OUT_XY == 0x010U);
    assert(TB376FC_DPU_SSPP_REG_SRC0_ADDR == 0x014U);
    assert(TB376FC_DPU_SSPP_REG_SRC_YSTRIDE0 == 0x024U);
    assert(TB376FC_DPU_SSPP_REG_SRC_FORMAT == 0x030U);
    assert(TB376FC_DPU_SSPP_REG_SRC_OP_MODE == 0x038U);

    assert(TB376FC_DPU_SW_PIX_EXT_C0_LR == 0x100U);
    assert(TB376FC_DPU_SW_PIX_EXT_C0_TB == 0x104U);
    assert(TB376FC_DPU_SW_PIX_EXT_C0_REQ_PIXELS == 0x108U);
    assert(TB376FC_DPU_SW_PIX_EXT_C1C2_LR == 0x110U);
    assert(TB376FC_DPU_SW_PIX_EXT_C1C2_TB == 0x114U);
    assert(TB376FC_DPU_SW_PIX_EXT_C1C2_REQ_PIXELS == 0x118U);
    assert(TB376FC_DPU_SW_PIX_EXT_C3_LR == 0x120U);
    assert(TB376FC_DPU_SW_PIX_EXT_C3_TB == 0x124U);
    assert(TB376FC_DPU_SW_PIX_EXT_C3_REQ_PIXELS == 0x128U);

    assert(TB376FC_DPU_QSEED_REG_HW_VERSION == 0x0A00U);
    assert(TB376FC_DPU_QSEED_REG_OP_MODE == 0x0A04U);
    assert(TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_H == 0x0A10U);
    assert(TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_V == 0x0A14U);
    assert(TB376FC_DPU_QSEED_REG_PHASE_STEP_UV_H == 0x0A18U);
    assert(TB376FC_DPU_QSEED_REG_PHASE_STEP_UV_V == 0x0A1CU);
    assert(TB376FC_DPU_QSEED_REG_PRELOAD == 0x0A20U);
    assert(TB376FC_DPU_QSEED_REG_SRC_SIZE_Y == 0x0A40U);
    assert(TB376FC_DPU_QSEED_REG_SRC_SIZE_UV == 0x0A44U);
    assert(TB376FC_DPU_QSEED_REG_DST_SIZE == 0x0A48U);
    assert(TB376FC_DPU_QSEED_REG_DE_LPF_BLEND == 0x0A64U);
    assert(TB376FC_DPU_QSEED_REG_PHASE_INIT_Y_H == 0x0A90U);
    assert(TB376FC_DPU_QSEED_REG_PHASE_INIT_Y_V == 0x0A94U);
    assert(TB376FC_DPU_QSEED_REG_PHASE_INIT_UV_H == 0x0A98U);
    assert(TB376FC_DPU_QSEED_REG_PHASE_INIT_UV_V == 0x0A9CU);

    // Null-safety
    assert(!tb376fc_dpu_scaler_plan_init(nullptr, 1U, 2U, true, 3504U, 2190U));
    assert(!tb376fc_dpu_scaler_state_init(nullptr, 1U, 2U, true, 3504U, 2190U));

    // Mode 0 (default): OFF, native 3504x2190
    Tb376fcDpuScalerPlan plan = {};
    assert(!tb376fc_dpu_scaler_plan_init(&plan, 0U, 2U, true, 3504U, 2190U));
    assert(!plan.enabled && plan.mode == 0U);
    assert(plan.src_w == 3504U && plan.src_h == 2190U && plan.dst_w == 3504U && plan.dst_h == 2190U);

    // Mode 1: 2560x1600 -> 3504x2190 (-46.6% pixels, exact 16:10)
    assert(tb376fc_dpu_scaler_plan_init(&plan, 1U, 2U, true, 3504U, 2190U));
    assert(plan.enabled && plan.mode == TB376FC_DPU_SCALER_MODE_2560X1600);
    assert(plan.src_w == 2560U && plan.src_h == 1600U && plan.src_half_w == 1280U);
    assert(plan.dst_w == 3504U && plan.dst_h == 2190U && plan.dst_half_w == 1752U);
    assert(plan.phase_step_h == 0x00176105U && plan.phase_step_v == 0x00176105U);
    assert(plan.phase_step_h == static_cast<uint32_t>((1280ULL << 21) / 1752ULL));
    assert(plan.phase_step_v == static_cast<uint32_t>((1600ULL << 21) / 2190ULL));
    assert(1752ULL * plan.phase_step_h <= (1280ULL << 21));
    assert(2190ULL * plan.phase_step_v <= (1600ULL << 21));
    assert(plan.src_size_reg == 0x06400500U);
    assert(plan.src_img_size_reg == 0x06400A00U);
    assert(plan.dst_size_reg == 0x088E06D8U);
    assert(plan.pipe_src_xy[0] == 0U && plan.pipe_src_xy[1] == 1280U);
    assert(plan.preload == 0x02040204U && plan.de_lpf_blend == 0x3FF00000U);

    // Mode 2: 2880x1800 -> 3504x2190 (-32.4% pixels, exact 16:10, 32-px / 64-byte aligned half-width)
    assert(tb376fc_dpu_scaler_plan_init(&plan, 2U, 2U, true, 3504U, 2190U));
    assert(plan.enabled && plan.mode == TB376FC_DPU_SCALER_MODE_2880X1800);
    assert(plan.src_w == 2880U && plan.src_h == 1800U && plan.src_half_w == 1440U);
    assert((plan.src_half_w % 32U) == 0U && ((plan.src_half_w * 4U) % 64U) == 0U);
    assert(plan.dst_w == 3504U && plan.dst_h == 2190U && plan.dst_half_w == 1752U);
    assert(plan.phase_step_h == 0x001A4D26U && plan.phase_step_v == 0x001A4D26U);
    assert(plan.phase_step_h == static_cast<uint32_t>((1440ULL << 21) / 1752ULL));
    assert(plan.phase_step_v == static_cast<uint32_t>((1800ULL << 21) / 2190ULL));
    assert(1752ULL * plan.phase_step_h <= (1440ULL << 21));
    assert(2190ULL * plan.phase_step_v <= (1800ULL << 21));
    assert(plan.src_size_reg == 0x070805A0U);
    assert(plan.src_img_size_reg == 0x07080B40U);
    assert(plan.dst_size_reg == 0x088E06D8U);
    assert(plan.pipe_src_xy[0] == 0U && plan.pipe_src_xy[1] == 1440U);
    assert(plan.preload == 0x02040204U && plan.de_lpf_blend == 0x3FF00000U);

    // Fail-closed: invalid modes, dpu-scanout < 2, non-primary, non-3504x2190 panels
    const uint32_t badModes[] = { 3U, 4U, 99U, 0xFFFFFFFFU };
    for (uint32_t m : badModes) {
        assert(!tb376fc_dpu_scaler_plan_init(&plan, m, 2U, true, 3504U, 2190U));
        assert(!plan.enabled && plan.mode == 0U && plan.src_w == 3504U && plan.src_h == 2190U);
    }
    assert(!tb376fc_dpu_scaler_plan_init(&plan, 1U, 0U, true, 3504U, 2190U));
    assert(!tb376fc_dpu_scaler_plan_init(&plan, 1U, 1U, true, 3504U, 2190U));
    assert(!tb376fc_dpu_scaler_plan_init(&plan, 2U, 1U, true, 3504U, 2190U));
    assert(!tb376fc_dpu_scaler_plan_init(&plan, 1U, 2U, false, 3504U, 2190U));
    assert(!tb376fc_dpu_scaler_plan_init(&plan, 2U, 2U, false, 3504U, 2190U));
    assert(!tb376fc_dpu_scaler_plan_init(&plan, 1U, 2U, true, 2560U, 1600U));
    assert(!tb376fc_dpu_scaler_plan_init(&plan, 1U, 2U, true, 3504U, 1590U));
    assert(!tb376fc_dpu_scaler_plan_init(&plan, 2U, 2U, true, 1920U, 1080U));
    assert(!tb376fc_dpu_scaler_plan_init(&plan, 2U, 2U, true, 3840U, 2160U));
    assert(!tb376fc_dpu_scaler_plan_init(&plan, 1U, 2U, true, 0U, 0U));

    // PE_Video logical vs physical validation helper
    Tb376fcDpuScalerState st = {};
    assert(!tb376fc_dpu_scaler_state_init(&st, 0U, 2U, true, 3504U, 2190U));
    assert(tb376fc_dpu_scaler_validate_pe_video(&st, 3504U, 2190U, 3504U, 2190U));
    assert(!tb376fc_dpu_scaler_validate_pe_video(&st, 2560U, 1600U, 3504U, 2190U));

    assert(tb376fc_dpu_scaler_state_init(&st, 1U, 2U, true, 3504U, 2190U));
    assert(tb376fc_dpu_scaler_validate_pe_video(&st, 2560U, 1600U, 3504U, 2190U));
    assert(!tb376fc_dpu_scaler_validate_pe_video(&st, 2560U, 1600U, 2560U, 1600U));
    assert(!tb376fc_dpu_scaler_validate_pe_video(&st, 3505U, 1600U, 3504U, 2190U));

    assert(tb376fc_dpu_scaler_state_init(&st, 2U, 2U, true, 3504U, 2190U));
    assert(tb376fc_dpu_scaler_validate_pe_video(&st, 2880U, 1800U, 3504U, 2190U));
    assert(!tb376fc_dpu_scaler_validate_pe_video(&st, 2880U, 1800U, 2880U, 1800U));
}

// ============================================================================
// Suite 2: Exact VIG_0/VIG_1 Register Values (Opaque & Alpha) + OP_MODE Last
// ============================================================================
static void verifyModePipeProgramming(uint32_t mode, uint32_t srcFormat, uint32_t expectOpMode) {
    MockMdp mdp;
    seedAblNativeMdp(mdp, srcFormat);

    Tb376fcDpuScalerState st = {};
    assert(tb376fc_dpu_scaler_state_init(&st, mode, 2U, true, 3504U, 2190U));
    const Tb376fcDpuScalerMmioOps ops = { &mdp, mockScalerRead32, mockScalerWrite32 };
    assert(tb376fc_dpu_scaler_capture_snapshot(&st, &ops));
    assert(mdp.writes.empty());
    assert(st.snapshot_valid);
    assert(st.pipe_op_mode_scaled[0] == expectOpMode);
    assert(st.pipe_op_mode_scaled[1] == expectOpMode);

    const uint32_t expectSrcSize    = (mode == 1U) ? 0x06400500U : 0x070805A0U;
    const uint32_t expectSrcImgSize = (mode == 1U) ? 0x06400A00U : 0x07080B40U;
    const uint32_t expectVig1Xy     = (mode == 1U) ? 0x00000500U : 0x000005A0U;
    const uint32_t expectPhaseStep  = (mode == 1U) ? 0x00176105U : 0x001A4D26U;

    const uint32_t vigBases[2] = {
        TB376FC_DPU_SCALER_VIG0_MDP_OFF,
        TB376FC_DPU_SCALER_VIG1_MDP_OFF,
    };

    for (uint32_t p = 0U; p < 2U; ++p) {
        mdp.clearTrace();
        assert(tb376fc_dpu_scaler_program_pipe(&st, &ops, p, true));
        assert(mdp.writes.size() == TB376FC_DPU_SCALER_TRANSITION_REGS_PER_PIPE);

        const uint32_t b = vigBases[p];
        // Strictly verify QSEED3_OP_MODE is written LAST
        assert(mdp.writes.back().off == b + TB376FC_DPU_QSEED_REG_OP_MODE);
        assert(mdp.writes.back().val == expectOpMode);

        // Verify read-only / physical-output registers were NEVER written
        for (const auto &ev : mdp.writes) {
            assert(ev.off != b + TB376FC_DPU_SSPP_REG_OUT_SIZE);
            assert(ev.off != b + TB376FC_DPU_SSPP_REG_OUT_XY);
            assert(ev.off != b + TB376FC_DPU_SSPP_REG_SRC_FORMAT);
            assert(ev.off != b + TB376FC_DPU_SSPP_REG_SRC_OP_MODE);
            assert(ev.off != b + TB376FC_DPU_QSEED_REG_HW_VERSION);
        }

        // Verify every single written register value in mock MMIO
        assert(mdp.regs[b + TB376FC_DPU_SSPP_REG_SRC_SIZE]         == expectSrcSize);
        assert(mdp.regs[b + TB376FC_DPU_SSPP_REG_SRC_IMG_SIZE]     == expectSrcImgSize);
        assert(mdp.regs[b + TB376FC_DPU_SSPP_REG_SRC_XY]           == ((p == 0U) ? 0U : expectVig1Xy));
        assert(mdp.regs[b + TB376FC_DPU_SSPP_REG_OUT_SIZE]         == 0x088E06D8U);
        assert(mdp.regs[b + TB376FC_DPU_SSPP_REG_OUT_XY]           == 0U);

        assert(mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C0_LR]          == 0U);
        assert(mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C0_TB]          == 0U);
        assert(mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C0_REQ_PIXELS]  == expectSrcSize);
        assert(mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C1C2_LR]        == 0U);
        assert(mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C1C2_TB]        == 0U);
        assert(mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C1C2_REQ_PIXELS]== expectSrcSize);
        assert(mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C3_LR]          == 0U);
        assert(mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C3_TB]          == 0U);
        assert(mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C3_REQ_PIXELS]  == expectSrcSize);

        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_INIT_Y_H]  == 0U);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_INIT_Y_V]  == 0U);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_INIT_UV_H] == 0U);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_INIT_UV_V] == 0U);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_H]  == expectPhaseStep);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_V]  == expectPhaseStep);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_STEP_UV_H] == expectPhaseStep);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_STEP_UV_V] == expectPhaseStep);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_PRELOAD]         == 0x02040204U);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_SRC_SIZE_Y]      == expectSrcSize);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_SRC_SIZE_UV]     == expectSrcSize);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_DST_SIZE]        == 0x088E06D8U);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_DE_LPF_BLEND]    == 0x3FF00000U);
        assert(mdp.regs[b + TB376FC_DPU_QSEED_REG_OP_MODE]         == expectOpMode);
    }
}

static void testPipeRegisterValuesAndWriteOrder() {
    // Opaque BGRX8888 (live SM8735P SRC_FORMAT = 0x000222ff, BIT(8)=0 -> 0x80034001)
    verifyModePipeProgramming(TB376FC_DPU_SCALER_MODE_2560X1600, 0x000222FFU, 0x80034001U);
    verifyModePipeProgramming(TB376FC_DPU_SCALER_MODE_2880X1800, 0x000222FFU, 0x80034001U);
    // Alpha BGRA8888 (SRC_FORMAT BIT(8)=1 -> 0xa0034401)
    verifyModePipeProgramming(TB376FC_DPU_SCALER_MODE_2560X1600, 0x000223FFU, 0xA0034401U);
    verifyModePipeProgramming(TB376FC_DPU_SCALER_MODE_2880X1800, 0x000223FFU, 0xA0034401U);
}

// ============================================================================
// Suite 3: Full Atomic Flip Lifecycle, Steady-State Overhead, ABL Restore & Wake
// ============================================================================
static void testLifecycleForMode(uint32_t mode) {
    MockMdp mdp;
    seedAblNativeMdp(mdp, 0x000222FFU);
    const auto ablGolden = mdp.regs;

    Tb376fcDpuScalerState st = {};
    assert(tb376fc_dpu_scaler_state_init(&st, mode, 2U, true, 3504U, 2190U));
    const Tb376fcDpuScalerMmioOps sops = { &mdp, mockScalerRead32, mockScalerWrite32 };
    assert(tb376fc_dpu_scaler_capture_snapshot(&st, &sops));
    assert(mdp.writes.empty());
    assert(st.hw_state == TB376FC_DPU_SCALER_HW_NATIVE);

    const uint32_t logicalStride = (mode == 1U) ? (2560U * 4U) : (2880U * 4U);
    const uint32_t expectReqPx   = (mode == 1U) ? 0x06400500U : 0x070805A0U;

    // 1. First scaled direct flip (NATIVE -> SCALED)
    mdp.clearTrace();
    runAtomicFlip(mdp, st, 0x82000000U, logicalStride, true);
    assert(st.hw_state == TB376FC_DPU_SCALER_HW_SCALED);
    assert(st.programs_scaled == 1U && st.programs_native == 0U);
    // 2*(2 addr/stride + 26 scaler/rect/pe) + 1 CTL_0_FLUSH = 57 writes, all IRQ-masked
    assert(mdp.writes.size() == 57U);
    for (const auto &ev : mdp.writes) {
        assert(ev.irqMasked);
    }
    // CTL_0_FLUSH = 0x3 is the final write; VIG_1 QSEED3_OP_MODE is immediately before it!
    assert(mdp.writes[mdp.writes.size() - 1U].off == TB376FC_DPU_SCALER_CTL0_FLUSH_MDP_OFF);
    assert(mdp.writes[mdp.writes.size() - 1U].val == TB376FC_DPU_SCALER_CTL0_FLUSH_VIG01_MASK);
    assert(mdp.writes[mdp.writes.size() - 2U].off ==
           TB376FC_DPU_SCALER_VIG1_MDP_OFF + TB376FC_DPU_QSEED_REG_OP_MODE);
    assert(mdp.writes[27U].off ==
           TB376FC_DPU_SCALER_VIG0_MDP_OFF + TB376FC_DPU_QSEED_REG_OP_MODE);

    // 2. Steady-state scaled direct flips: strictly 0 extra MMIO writes (5 writes total per flip!)
    for (uint32_t i = 0U; i < 8U; ++i) {
        const uint32_t slotIova = 0x82000000U + ((i & 3U) * 0x02000000U);
        mdp.clearTrace();
        runAtomicFlip(mdp, st, slotIova, logicalStride + ((i & 1U) ? 256U : 0U), true);
        assert(mdp.writes.size() == 5U);
        assert(mdp.writes[0].off == TB376FC_DPU_SCALER_VIG0_MDP_OFF + TB376FC_DPU_SSPP_REG_SRC0_ADDR);
        assert(mdp.writes[1].off == TB376FC_DPU_SCALER_VIG0_MDP_OFF + TB376FC_DPU_SSPP_REG_SRC_YSTRIDE0);
        assert(mdp.writes[2].off == TB376FC_DPU_SCALER_VIG1_MDP_OFF + TB376FC_DPU_SSPP_REG_SRC0_ADDR);
        assert(mdp.writes[3].off == TB376FC_DPU_SCALER_VIG1_MDP_OFF + TB376FC_DPU_SSPP_REG_SRC_YSTRIDE0);
        assert(mdp.writes[4].off == TB376FC_DPU_SCALER_CTL0_FLUSH_MDP_OFF);
        assert(mdp.writes[4].val == 0x3U);
    }
    assert(st.programs_scaled == 1U);

    // 3. Fallback RGhA / CPU copy flip into kBootIova with stride=14016 (0x36c0) stays scaled (5 writes!)
    mdp.clearTrace();
    runAtomicFlip(mdp, st, 0x80000000U, TB376FC_DPU_SCALER_PHYS_STRIDE, true);
    assert(mdp.writes.size() == 5U);
    assert(mdp.regs[TB376FC_DPU_SCALER_VIG0_MDP_OFF + TB376FC_DPU_SSPP_REG_SRC0_ADDR] == 0x80000000U);
    assert(mdp.regs[TB376FC_DPU_SCALER_VIG0_MDP_OFF + TB376FC_DPU_SSPP_REG_SRC_YSTRIDE0] == 0x36C0U);
    assert(mdp.regs[TB376FC_DPU_SCALER_VIG0_MDP_OFF + TB376FC_DPU_SW_PIX_EXT_C0_REQ_PIXELS] == expectReqPx);
    assert(st.hw_state == TB376FC_DPU_SCALER_HW_SCALED);

    // 4. Blank swap / directToBoot() restores ABL snapshot byte-for-byte
    mdp.clearTrace();
    runAtomicFlip(mdp, st, 0x80000000U, TB376FC_DPU_SCALER_PHYS_STRIDE, false);
    assert(st.hw_state == TB376FC_DPU_SCALER_HW_NATIVE);
    assert(st.programs_native == 1U);
    assert(mdp.writes.size() == 57U);
    assert(mdp.writes[mdp.writes.size() - 2U].off ==
           TB376FC_DPU_SCALER_VIG1_MDP_OFF + TB376FC_DPU_QSEED_REG_OP_MODE);
    assert(mdp.writes[mdp.writes.size() - 2U].val == TB376FC_DPU_QSEED_OP_MODE_ABL_BYPASS);

    for (const auto &kv : ablGolden) {
        if (kv.first == TB376FC_DPU_SCALER_CTL0_FLUSH_MDP_OFF) {
            continue;
        }
        assert(mdp.regs[kv.first] == kv.second);
    }

    // 5. Repeat native boot flip while already NATIVE -> 0 extra MMIO writes (5 writes)
    mdp.clearTrace();
    runAtomicFlip(mdp, st, 0x80000000U, TB376FC_DPU_SCALER_PHYS_STRIDE, false);
    assert(mdp.writes.size() == 5U);
    assert(st.programs_native == 1U);

    // 6. Resume scaled direct flip (NATIVE -> SCALED)
    mdp.clearTrace();
    runAtomicFlip(mdp, st, 0x84000000U, logicalStride, true);
    assert(mdp.writes.size() == 57U);
    assert(st.programs_scaled == 2U);
    assert(st.hw_state == TB376FC_DPU_SCALER_HW_SCALED);

    // 7. ULPS Sleep / Wake: clobber HW regs to 0, invalidate cache, verify full reprogram on flip #1
    const uint32_t vigBases[2] = {
        TB376FC_DPU_SCALER_VIG0_MDP_OFF,
        TB376FC_DPU_SCALER_VIG1_MDP_OFF,
    };
    for (uint32_t p = 0U; p < 2U; ++p) {
        const uint32_t b = vigBases[p];
        mdp.regs[b + TB376FC_DPU_SSPP_REG_SRC_SIZE] = 0U;
        mdp.regs[b + TB376FC_DPU_SW_PIX_EXT_C0_REQ_PIXELS] = 0U;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_PHASE_STEP_Y_H] = 0U;
        mdp.regs[b + TB376FC_DPU_QSEED_REG_OP_MODE] = 0U;
    }
    tb376fc_dpu_scaler_invalidate_cache(&st);
    assert(st.hw_state == TB376FC_DPU_SCALER_HW_UNKNOWN);
    assert(st.wake_invalidations == 1U);
    assert(tb376fc_dpu_scaler_needs_program(&st, true));
    assert(tb376fc_dpu_scaler_needs_program(&st, false));

    // Trigger VBlank guard danger-window spin (line 2430 >= 2440 - 24) on wake flip too!
    mdp.curLine = 2430U;
    mdp.clearTrace();
    runAtomicFlip(mdp, st, 0x86000000U, logicalStride, true);
    assert(mdp.writes.size() == 57U);
    assert(st.hw_state == TB376FC_DPU_SCALER_HW_SCALED);
    assert(st.programs_scaled == 3U);
    assert(mdp.regs[TB376FC_DPU_SCALER_VIG0_MDP_OFF + TB376FC_DPU_SW_PIX_EXT_C0_REQ_PIXELS] == expectReqPx);
    assert(mdp.regs[TB376FC_DPU_SCALER_VIG1_MDP_OFF + TB376FC_DPU_SW_PIX_EXT_C0_REQ_PIXELS] == expectReqPx);
    assert(mdp.regs[TB376FC_DPU_SCALER_VIG0_MDP_OFF + TB376FC_DPU_QSEED_REG_OP_MODE] == 0x80034001U);
    assert(mdp.regs[TB376FC_DPU_SCALER_VIG1_MDP_OFF + TB376FC_DPU_QSEED_REG_OP_MODE] == 0x80034001U);

    // Second post-wake flip returns to 0 extra MMIO writes
    mdp.curLine = 500U;
    mdp.clearTrace();
    runAtomicFlip(mdp, st, 0x88000000U, logicalStride, true);
    assert(mdp.writes.size() == 5U);
}

static void testMockMmioFlipLifecycle() {
    // 0. Mode 0 (OFF): 0 QSEED4 reads, 0 extra MMIO writes ever
    {
        MockMdp mdp;
        seedAblNativeMdp(mdp, 0x000222FFU);
        Tb376fcDpuScalerState st = {};
        assert(!tb376fc_dpu_scaler_state_init(&st, 0U, 2U, true, 3504U, 2190U));
        const Tb376fcDpuScalerMmioOps sops = { &mdp, mockScalerRead32, mockScalerWrite32 };
        assert(!tb376fc_dpu_scaler_capture_snapshot(&st, &sops));
        assert(mdp.readCount == 0U && mdp.writes.empty());

        for (uint32_t i = 0U; i < 4U; ++i) {
            mdp.clearTrace();
            runAtomicFlip(mdp, st, 0x82000000U + i * 0x02000000U, 14016U, true);
            assert(mdp.writes.size() == 5U);
        }
        tb376fc_dpu_scaler_invalidate_cache(&st);
        assert(st.wake_invalidations == 0U);
    }

    // 1. Mode 1 (2560x1600) and Mode 2 (2880x1800) full lifecycles
    testLifecycleForMode(TB376FC_DPU_SCALER_MODE_2560X1600);
    testLifecycleForMode(TB376FC_DPU_SCALER_MODE_2880X1800);

    // 2. Live SM8735P split-LM VIG_1 OUT_XY == 1752 (0x000006d8) is valid and untouched!
    {
        MockMdp mdp;
        seedAblNativeMdp(mdp, 0x800237FFU);
        mdp.regs[TB376FC_DPU_SCALER_VIG1_MDP_OFF + TB376FC_DPU_SSPP_REG_OUT_XY] = 0x000006D8U;
        Tb376fcDpuScalerState st = {};
        assert(tb376fc_dpu_scaler_state_init(&st, TB376FC_DPU_SCALER_MODE_2880X1800, 2U, true, 3504U, 2190U));
        const Tb376fcDpuScalerMmioOps sops = { &mdp, mockScalerRead32, mockScalerWrite32 };
        assert(tb376fc_dpu_scaler_capture_snapshot(&st, &sops));
        assert(st.plan.enabled && st.snapshot_valid && st.diag_stage == 5U);
        assert(st.abl_snap[1].out_xy == 0x000006D8U);
        assert(tb376fc_dpu_scaler_program_pipe(&st, &sops, 1U, true));
        assert(mdp.regs[TB376FC_DPU_SCALER_VIG1_MDP_OFF + TB376FC_DPU_SSPP_REG_OUT_XY] == 0x000006D8U);
    }

    // 3. Snapshot fail-closed on unexpected ABL state or bus abort (0xFFFFFFFF)
    {
        MockMdp mdp;
        seedAblNativeMdp(mdp, 0x000222FFU);
        mdp.regs[TB376FC_DPU_SCALER_VIG0_MDP_OFF + TB376FC_DPU_SSPP_REG_OUT_SIZE] = 0x06400500U;
        Tb376fcDpuScalerState st = {};
        assert(tb376fc_dpu_scaler_state_init(&st, 1U, 2U, true, 3504U, 2190U));
        const Tb376fcDpuScalerMmioOps sops = { &mdp, mockScalerRead32, mockScalerWrite32 };
        assert(!tb376fc_dpu_scaler_capture_snapshot(&st, &sops));
        assert(!st.plan.enabled && !st.snapshot_valid && mdp.writes.empty());
        assert(st.diag_stage == 4U && st.diag_fail_pipe == 0U && (st.diag_fail_mask & 0x01U) != 0U);
    }
    {
        MockMdp mdp;
        seedAblNativeMdp(mdp, 0x000222FFU);
        mdp.regs[TB376FC_DPU_SCALER_VIG1_MDP_OFF + TB376FC_DPU_SSPP_REG_SRC_XY] = 0x00000500U;
        Tb376fcDpuScalerState st = {};
        assert(tb376fc_dpu_scaler_state_init(&st, 2U, 2U, true, 3504U, 2190U));
        const Tb376fcDpuScalerMmioOps sops = { &mdp, mockScalerRead32, mockScalerWrite32 };
        assert(!tb376fc_dpu_scaler_capture_snapshot(&st, &sops));
        assert(!st.plan.enabled && !st.snapshot_valid && mdp.writes.empty());
    }
    {
        MockMdp mdp;
        seedAblNativeMdp(mdp, 0xFFFFFFFFU);
        Tb376fcDpuScalerState st = {};
        assert(tb376fc_dpu_scaler_state_init(&st, 1U, 2U, true, 3504U, 2190U));
        const Tb376fcDpuScalerMmioOps sops = { &mdp, mockScalerRead32, mockScalerWrite32 };
        assert(!tb376fc_dpu_scaler_capture_snapshot(&st, &sops));
        assert(!st.plan.enabled && !st.snapshot_valid && mdp.writes.empty());
    }
}

// ============================================================================
// Suite 4: Touch & Stylus Normalized Coordinate Accuracy (< 0.5 px) across 0/90/180/270
// ============================================================================
static void backboarddUnrotate(double uHid, double vHid, uint32_t dispRot,
                               double &outUScr, double &outVScr) {
    if (dispRot == 270U) {
        outUScr = vHid;
        outVScr = 1.0 - uHid;
    } else if (dispRot == 90U) {
        outUScr = 1.0 - vHid;
        outVScr = uHid;
    } else if (dispRot == 180U) {
        outUScr = 1.0 - uHid;
        outVScr = 1.0 - vHid;
    } else {
        outUScr = uHid;
        outVScr = vHid;
    }
}

static void testTouchAndStylusInvariance() {
    const uint32_t rotations[4] = { 0U, 90U, 180U, 270U };
    const uint32_t modes[2][2] = {
        { TB376FC_DPU_SCALER_MODE1_WIDTH, TB376FC_DPU_SCALER_MODE1_HEIGHT },
        { TB376FC_DPU_SCALER_MODE2_WIDTH, TB376FC_DPU_SCALER_MODE2_HEIGHT },
    };

    // Representative physical tap positions including corners, edges, center, and VIG0|VIG1 seam (1751, 1752)
    const uint32_t xs[] = { 0U, 1U, 250U, 876U, 1751U, 1752U, 2628U, 3250U, 3502U, 3503U };
    const uint32_t ys[] = { 0U, 1U, 180U, 547U, 1094U, 1095U, 1642U, 2000U, 2188U, 2189U };

    double maxTouchErrPx = 0.0;
    double maxStylus270ErrPx = 0.0;
    double maxStylusAllErrPx = 0.0;

    for (const auto &dim : modes) {
        const uint32_t logW = dim[0];
        const uint32_t logH = dim[1];
        for (uint32_t rot : rotations) {
            for (uint32_t sx : xs) {
                for (uint32_t sy : ys) {
                    // 1. Finger touch via real Tb376fcTouchFilter.h (PE_Video remains 3504x2190!)
                    uint16_t hx = 0U, hy = 0U;
                    tb376fcTouchFilterMapScreenToHid(
                        sx, sy,
                        TB376FC_DPU_SCALER_PHYS_WIDTH, TB376FC_DPU_SCALER_PHYS_HEIGHT,
                        rot,
                        TB376FC_TOUCH_FILTER_HID_LOG_MAX, TB376FC_TOUCH_FILTER_HID_LOG_MAX,
                        &hx, &hy);

                    double uScr = 0.0, vScr = 0.0;
                    backboarddUnrotate(
                        static_cast<double>(hx) / static_cast<double>(TB376FC_TOUCH_FILTER_HID_LOG_MAX),
                        static_cast<double>(hy) / static_cast<double>(TB376FC_TOUCH_FILTER_HID_LOG_MAX),
                        rot, uScr, vScr);

                    const double gotX = uScr * static_cast<double>(logW - 1U);
                    const double gotY = vScr * static_cast<double>(logH - 1U);
                    const double expX = (static_cast<double>(sx) / 3503.0) * static_cast<double>(logW - 1U);
                    const double expY = (static_cast<double>(sy) / 2189.0) * static_cast<double>(logH - 1U);
                    const double errX = std::fabs(gotX - expX);
                    const double errY = std::fabs(gotY - expY);
                    if (errX > maxTouchErrPx) maxTouchErrPx = errX;
                    if (errY > maxTouchErrPx) maxTouchErrPx = errY;
                    assert(errX < 0.5);
                    assert(errY < 0.5);

                    // 2. Apple Pencil / Stylus via real Tb376fcStylus.h
                    // Invert dispX = py = rawY/10, dispY = 2189 - rawX/10
                    const uint16_t rawX = static_cast<uint16_t>((2189U - sy) * 10U + 5U);
                    const uint16_t rawY = static_cast<uint16_t>(sx * 10U + 5U);
                    int32_t xQ16 = 0, yQ16 = 0;
                    uint16_t dispX = 0U, dispY = 0U;
                    tb376fcStylusMapCoordsQ16(
                        rawX, rawY, rot, true,
                        TB376FC_DPU_SCALER_PHYS_WIDTH, TB376FC_DPU_SCALER_PHYS_HEIGHT, 0U,
                        &xQ16, &yQ16, &dispX, &dispY);
                    assert(dispX == sx && dispY == sy);

                    double suScr = 0.0, svScr = 0.0;
                    backboarddUnrotate(
                        static_cast<double>(xQ16) / 65536.0,
                        static_cast<double>(yQ16) / 65536.0,
                        rot, suScr, svScr);
                    const double sGotX = suScr * static_cast<double>(logW - 1U);
                    const double sGotY = svScr * static_cast<double>(logH - 1U);
                    const double sErrX = std::fabs(sGotX - expX);
                    const double sErrY = std::fabs(sGotY - expY);
                    const double sErr = (sErrX > sErrY) ? sErrX : sErrY;
                    if (sErr > maxStylusAllErrPx) maxStylusAllErrPx = sErr;
                    if (rot == 270U && sErr > maxStylus270ErrPx) maxStylus270ErrPx = sErr;
                    assert(sErr < 1.5);
                }
            }
        }
    }

    assert(maxTouchErrPx < 0.5);
    assert(maxStylus270ErrPx < 1.0);
    assert(maxStylusAllErrPx < 1.5);
}

} // namespace

int main() {
    testOffsetsAndPlanValidation();
    testPipeRegisterValuesAndWriteOrder();
    testMockMmioFlipLifecycle();
    testTouchAndStylusInvariance();
    std::printf(
        "[test_dpu_scaler] PASS 4/4 suites "
        "(mode1=2560x1600 step=0x%08x req=0x%08x | mode2=2880x1800 step=0x%08x req=0x%08x)\n",
        static_cast<unsigned>(tb376fc_dpu_scaler_phase_step(1280U, 1752U)),
        static_cast<unsigned>(tb376fc_dpu_scaler_pack_wh(1280U, 1600U)),
        static_cast<unsigned>(tb376fc_dpu_scaler_phase_step(1440U, 1752U)),
        static_cast<unsigned>(tb376fc_dpu_scaler_pack_wh(1440U, 1800U)));
    return 0;
}
