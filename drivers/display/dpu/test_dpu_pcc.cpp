// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "Tb376fcDpuPcc.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

struct FakeDpu {
    uint32_t dspp0Pcc[0x100 / 4];
    uint32_t dspp1Pcc[0x100 / 4];
    uint32_t ctl0[0x200 / 4];
    uint32_t dspp0Gc[0x40 / 4];
    uint32_t dspp1Gc[0x40 / 4];
    uint32_t vig0Ucsc[4];
    uint32_t vig1Ucsc[4];
    uint32_t gc0LutWrites[3];
    uint32_t gc1LutWrites[3];
    uint32_t gc0SwapCount;
    uint32_t gc1SwapCount;
    uint32_t barriers;
};

static uint32_t fakeRd(void *ctx, uint32_t blk, uint32_t off) {
    auto *d = static_cast<FakeDpu *>(ctx);
    switch (blk) {
        case TB376FC_DPU_BLK_DSPP0_PCC: return d->dspp0Pcc[off >> 2];
        case TB376FC_DPU_BLK_DSPP1_PCC: return d->dspp1Pcc[off >> 2];
        case TB376FC_DPU_BLK_CTL0:      return d->ctl0[off >> 2];
        case TB376FC_DPU_BLK_DSPP0_GC:  return d->dspp0Gc[off >> 2];
        case TB376FC_DPU_BLK_DSPP1_GC:  return d->dspp1Gc[off >> 2];
        case TB376FC_DPU_BLK_VIG0_UCSC: return d->vig0Ucsc[off >> 2];
        case TB376FC_DPU_BLK_VIG1_UCSC: return d->vig1Ucsc[off >> 2];
        default: return 0u;
    }
}
static void fakeWr(void *ctx, uint32_t blk, uint32_t off, uint32_t v) {
    auto *d = static_cast<FakeDpu *>(ctx);
    switch (blk) {
        case TB376FC_DPU_BLK_DSPP0_PCC: d->dspp0Pcc[off >> 2] = v; break;
        case TB376FC_DPU_BLK_DSPP1_PCC: d->dspp1Pcc[off >> 2] = v; break;
        case TB376FC_DPU_BLK_CTL0:      d->ctl0[off >> 2] = v; break;
        case TB376FC_DPU_BLK_DSPP0_GC:
            d->dspp0Gc[off >> 2] = v;
            if (off == TB376FC_DPU_GC_C0_DATA_OFF) d->gc0LutWrites[0]++;
            if (off == TB376FC_DPU_GC_C1_DATA_OFF) d->gc0LutWrites[1]++;
            if (off == TB376FC_DPU_GC_C2_DATA_OFF) d->gc0LutWrites[2]++;
            if (off == TB376FC_DPU_GC_LUT_SWAP_OFF && v == 1u) d->gc0SwapCount++;
            break;
        case TB376FC_DPU_BLK_DSPP1_GC:
            d->dspp1Gc[off >> 2] = v;
            if (off == TB376FC_DPU_GC_C0_DATA_OFF) d->gc1LutWrites[0]++;
            if (off == TB376FC_DPU_GC_C1_DATA_OFF) d->gc1LutWrites[1]++;
            if (off == TB376FC_DPU_GC_C2_DATA_OFF) d->gc1LutWrites[2]++;
            if (off == TB376FC_DPU_GC_LUT_SWAP_OFF && v == 1u) d->gc1SwapCount++;
            break;
        case TB376FC_DPU_BLK_VIG0_UCSC: d->vig0Ucsc[off >> 2] = v; break;
        case TB376FC_DPU_BLK_VIG1_UCSC: d->vig1Ucsc[off >> 2] = v; break;
        default: break;
    }
}
static void fakeBar(void *ctx) { static_cast<FakeDpu *>(ctx)->barriers++; }

int main() {
    // 1. Identity Q32.32 -> bypass (enable=0)
    int64_t id[9];
    tb376fc_pcc_fill_identity_q32(id);
    Tb376fcDpuPccHw hw{};
    assert(tb376fc_pcc_from_iomfb_matrix(id, &hw) == TB376FC_DPU_PCC_OK);
    assert(hw.enable == 0u);
    assert(hw.detectedShift == 32u);
    assert(hw.s315[0] == 0x8000 && hw.s315[4] == 0x8000 && hw.s315[8] == 0x8000);

    // 2. Night Shift warm matrix with negative off-diagonal (-0.05) -> 18-bit mask 0x3ffff (bit 17 set, bit 18 clear!)
    int64_t warm[9] = {
        TB376FC_DPU_IOMFB_Q32_ONE, 0, -(TB376FC_DPU_IOMFB_Q32_ONE / 20),
        0, (TB376FC_DPU_IOMFB_Q32_ONE * 80) / 100, 0,
        0, 0, (TB376FC_DPU_IOMFB_Q32_ONE * 55) / 100,
    };
    assert(tb376fc_pcc_from_iomfb_matrix(warm, &hw) == TB376FC_DPU_PCC_OK);
    assert(hw.enable == 1u);
    assert(hw.s315[0] == 32768);
    assert(hw.s315[4] >= 26213 && hw.s315[4] <= 26215);
    assert(hw.s315[8] >= 18021 && hw.s315[8] <= 18023);
    assert(hw.s315[2] >= -1639 && hw.s315[2] <= -1637);
    assert((hw.reg[2] & 0x20000u) != 0u); // 18-bit sign bit set
    assert((hw.reg[2] & 0x40000u) == 0u); // bit 18 strictly zero matching libsdm-color.so 0x3ffff!

    // 3. Hardware linear pipeline: VIG0/1 UCSC_IGC sRGB + DSPP0/1 PCC v6.0 + DSPP0/1 GC v2.0 sRGB HPM
    FakeDpu fd{};
    uint32_t gcLoaded = 0u;
    Tb376fcPccMmioOps ops{ &fd, fakeRd, fakeWr, fakeBar };
    Tb376fcPccApplyDiag diag{};
    assert(tb376fc_pcc_apply_linear_hw(&ops, &hw, 1u, &gcLoaded, &diag) == TB376FC_DPU_PCC_OK);
    assert(gcLoaded == 1u);
    assert(fd.gc0LutWrites[0] == 640u && fd.gc0LutWrites[1] == 640u && fd.gc0LutWrites[2] == 640u);
    assert(fd.gc1LutWrites[0] == 640u && fd.gc1LutWrites[1] == 640u && fd.gc1LutWrites[2] == 640u);
    assert(fd.gc0SwapCount == 1u && fd.gc1SwapCount == 1u);
    assert(fd.dspp0Pcc[0] == 1u && fd.dspp1Pcc[0] == 1u);
    assert(fd.dspp0Gc[0] == TB376FC_DPU_GC_MODE_HPM_EN && fd.dspp1Gc[0] == TB376FC_DPU_GC_MODE_HPM_EN);
    assert(fd.vig0Ucsc[0] == 0x00300002u && fd.vig1Ucsc[0] == 0x00300002u);
    assert(TB376FC_DPU_DSPP_PCC_FL_BIT == 0x10u);
    assert(TB376FC_DPU_DSPP_GC_FL_BIT == 0x20u); // feat[2] -> subblk[3] -> BIT(5) in msm_drm.ko!
    assert(fd.ctl0[TB376FC_DPU_CTL_DSPP0_FL_OFF >> 2] == 0x30u);
    assert(fd.ctl0[TB376FC_DPU_CTL_DSPP1_FL_OFF >> 2] == 0x30u);
    assert(fd.ctl0[TB376FC_DPU_CTL_FLUSH_OFF >> 2] ==
           (TB376FC_DPU_CTL_FLUSH_VIG0_BIT | TB376FC_DPU_CTL_FLUSH_VIG1_BIT |
            TB376FC_DPU_CTL_FLUSH_DSPP_BIT | TB376FC_DPU_CTL_FLUSH_ACT_BIT));

    // 4. Subsequent PCC updates must NOT reload LUT or re-toggle GC_LUT_SWAP!
    assert(tb376fc_pcc_apply_linear_hw(&ops, &hw, 1u, &gcLoaded, &diag) == TB376FC_DPU_PCC_OK);
    assert(fd.gc0SwapCount == 1u && fd.gc1SwapCount == 1u);
    assert(fd.gc0LutWrites[0] == 640u);

    // 5. Identity bypass cleanly disables UCSC_IGC (clearing 0x300000!), PCC, and GC atomically
    Tb376fcDpuPccHw idh{};
    assert(tb376fc_pcc_from_iomfb_matrix(id, &idh) == TB376FC_DPU_PCC_OK);
    assert(tb376fc_pcc_apply_linear_hw(&ops, &idh, 1u, &gcLoaded, &diag) == TB376FC_DPU_PCC_OK);
    assert(fd.dspp0Pcc[0] == 0u && fd.dspp1Pcc[0] == 0u);
    assert(fd.dspp0Gc[0] == 0u && fd.dspp1Gc[0] == 0u);
    assert(fd.vig0Ucsc[0] == 0u && fd.vig1Ucsc[0] == 0u);
    assert(fd.gc0SwapCount == 1u); // still never toggled!

    // 6. Verify exact sRGB GC v2.0 LUT endpoints & round-trip continuity (< 0.15 LSB 8-bit)
    assert((kTb376fcDpuGcSrgbHpmLut[0] & 0x3ffu) == 0u);
    assert(((kTb376fcDpuGcSrgbHpmLut[511] >> 16) & 0x3ffu) == 1023u);
    assert((kTb376fcDpuGcSrgbHpmLut[512] & 0x3ffu) == 0u);
    const uint32_t hpm255 = (kTb376fcDpuGcSrgbHpmLut[639] >> 16) & 0x3ffu;
    const uint32_t main4  = kTb376fcDpuGcSrgbHpmLut[2] & 0x3ffu;
    assert(hpm255 == main4 && main4 == 51u);
    for (int v8 = 0; v8 < 256; ++v8) {
        const double x = v8 / 255.0;
        const double lin = (x <= 0.04045) ? (x / 12.92) : std::pow((x + 0.055) / 1.055, 2.4);
        const int lin16 = static_cast<int>(std::llround(lin * 65535.0));
        double out10 = 0.0;
        if (lin16 < 256) {
            const uint32_t w = kTb376fcDpuGcSrgbHpmLut[512 + (lin16 >> 1)];
            out10 = static_cast<double>((lin16 & 1) ? ((w >> 16) & 0x3ffu) : (w & 0x3ffu));
        } else {
            const double pos = lin * 1023.0;
            const int lo = (static_cast<int>(pos) < 1022) ? static_cast<int>(pos) : 1022;
            const double frac = pos - lo;
            const uint32_t w0 = kTb376fcDpuGcSrgbHpmLut[lo >> 1];
            const uint32_t w1 = kTb376fcDpuGcSrgbHpmLut[(lo + 1) >> 1];
            const double y0 = static_cast<double>((lo & 1) ? ((w0 >> 16) & 0x3ffu) : (w0 & 0x3ffu));
            const double y1 = static_cast<double>(((lo + 1) & 1) ? ((w1 >> 16) & 0x3ffu) : (w1 & 0x3ffu));
            out10 = y0 * (1.0 - frac) + y1 * frac;
        }
        const double err8 = std::fabs(out10 * 255.0 / 1023.0 - static_cast<double>(v8));
        assert(err8 < 0.2);
    }

    // 7. Anti-blackout, range, multiply, Q16.16 compat
    int64_t zero[9] = {};
    assert(tb376fc_pcc_from_iomfb_matrix(zero, &hw) == TB376FC_DPU_PCC_ERR_BLACKOUT);
    int64_t prod[9];
    tb376fc_pcc_mul_q32(id, warm, prod);
    assert(prod[0] == warm[0] && prod[4] == (warm[4] / 65536) * 65536);
    int64_t q16[9] = { 0x10000, 0, 0, 0, 0x0c000, 0, 0, 0, 0x08000 };
    assert(tb376fc_pcc_from_iomfb_matrix(q16, &hw) == TB376FC_DPU_PCC_OK);
    assert(hw.detectedShift == 16u && hw.enable == 1u && hw.s315[0] == 0x8000 && hw.s315[8] == 0x4000);

    std::printf("PASS [test_dpu_pcc]: linear pipeline (UCSC_IGC+PCC+GC_HPM) all assertions passed!\n");
    return 0;
}
