// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 ASan+UBSan unit test suite for DISP-PACING-02
// (`Tb376fcDpuLlcc.h`: DPU APPS_SMMU CB2 + VBIF LLCC/SCID coherency).
#include <cassert>
#include <cstdint>
#include <cstdio>

#include "Tb376fcDpuLlcc.h"

static void testModeNormalization() {
    assert(tb376fc_dpu_llcc_normalize_mode(0U) == TB376FC_DPU_LLCC_MODE_OFF);
    assert(tb376fc_dpu_llcc_normalize_mode(1U) == TB376FC_DPU_LLCC_MODE_STRICT);
    assert(tb376fc_dpu_llcc_normalize_mode(2U) == TB376FC_DPU_LLCC_MODE_FORCE);
    assert(tb376fc_dpu_llcc_normalize_mode(99U) == TB376FC_DPU_LLCC_MODE_FORCE);
}

static void testRegisterBitfields() {
    // CB2 MAIR0 Attr0 check (Tb376fcDpuDisplay.h default = 0x000044ff)
    assert(tb376fc_dpu_llcc_mair0_attr0_is_wbwa(0x000044FFU));
    assert(tb376fc_dpu_llcc_mair0_attr0_is_wbwa(0xF40444FFU));
    assert(!tb376fc_dpu_llcc_mair0_attr0_is_wbwa(0x0000FF44U));
    assert(!tb376fc_dpu_llcc_mair0_attr0_is_wbwa(0x00000000U));

    // CB2 ACTLR RMW preserves upper bits and sets bit 0
    assert(tb376fc_dpu_llcc_compute_actlr(0x00000000U) == 0x00000001U);
    assert(tb376fc_dpu_llcc_compute_actlr(0x00000001U) == 0x00000001U);
    assert(tb376fc_dpu_llcc_compute_actlr(0xABCD0010U) == 0xABCD0011U);

    // VBIF AMEMTYPE_CONF0/1 RMW preserves bit 3 of every nibble and sets low 3 bits = 3
    assert(tb376fc_dpu_llcc_compute_vbif_conf(0x00000000U) == 0x33333333U);
    assert(tb376fc_dpu_llcc_compute_vbif_conf(0x88888888U) == 0xBBBBBBBBU);
    assert(tb376fc_dpu_llcc_compute_vbif_conf(0x87654321U) == 0xB3333333U);
    assert(tb376fc_dpu_llcc_compute_vbif_conf(0x33333333U) == 0x33333333U);

    // Active SM8735P SSPP XIN slot validation: VIG0(0), DMA0(1), VIG1(4), DMA1(5), DMA2(9), DMA3(13), DMA4(14)
    assert(tb376fc_dpu_llcc_vbif_active_ok(0x33333333U, 0x33333333U));
    assert(tb376fc_dpu_llcc_vbif_active_ok(0xBBBBBBBBU, 0xBBBBBBBBU));
    assert(tb376fc_dpu_llcc_vbif_active_ok(0x00330033U, 0x03300030U));
    // Clearing VIG0 (XIN 0), VIG1 (XIN 4), DMA0 (XIN 1), DMA1 (XIN 5), or DMA2/3/4 (XIN 9/13/14) MUST fail
    assert(!tb376fc_dpu_llcc_vbif_active_ok(0x33333330U, 0x33333333U));
    assert(!tb376fc_dpu_llcc_vbif_active_ok(0x33333303U, 0x33333333U));
    assert(!tb376fc_dpu_llcc_vbif_active_ok(0x33303333U, 0x33333333U));
    assert(!tb376fc_dpu_llcc_vbif_active_ok(0x33033333U, 0x33333333U));
    assert(!tb376fc_dpu_llcc_vbif_active_ok(0x33333333U, 0x33333303U));
    assert(!tb376fc_dpu_llcc_vbif_active_ok(0x33333333U, 0x33033333U));
    assert(!tb376fc_dpu_llcc_vbif_active_ok(0x33333333U, 0x30333333U));
}

static void testEnableEvaluation() {
    const uint32_t goodMair = 0x000044FFU;
    const uint32_t badMair  = 0x0000FF44U;
    const uint32_t goodVbif = 0x33333333U;
    const uint32_t zeroVbif = 0x00000000U;

    // Mode 0 (default): ALWAYS disabled even when hardware regs are ideal
    assert(!tb376fc_dpu_llcc_evaluate_enable(0U, goodMair, 1U, true, goodVbif, goodVbif));

    // Mode 1 (strict): enables ONLY when MAIR0 Attr0=0xFF, ACTLR bit0=1, VBIF mapped & all active XIN=3
    assert(tb376fc_dpu_llcc_evaluate_enable(1U, goodMair, 1U, true, goodVbif, goodVbif));
    assert(!tb376fc_dpu_llcc_evaluate_enable(1U, badMair,  1U, true, goodVbif, goodVbif));
    assert(!tb376fc_dpu_llcc_evaluate_enable(1U, goodMair, 0U, true, goodVbif, goodVbif));
    assert(!tb376fc_dpu_llcc_evaluate_enable(1U, goodMair, 1U, false, goodVbif, goodVbif));
    assert(!tb376fc_dpu_llcc_evaluate_enable(1U, goodMair, 1U, true, zeroVbif, goodVbif));
    assert(!tb376fc_dpu_llcc_evaluate_enable(1U, goodMair, 1U, true, goodVbif, zeroVbif));

    // Mode 2 (force): allows TZ-masked ACTLR=0, still strictly requires MAIR0 Attr0=0xFF & VBIF=3
    assert(tb376fc_dpu_llcc_evaluate_enable(2U, goodMair, 0U, true, goodVbif, goodVbif));
    assert(tb376fc_dpu_llcc_evaluate_enable(2U, goodMair, 1U, true, goodVbif, goodVbif));
    assert(!tb376fc_dpu_llcc_evaluate_enable(2U, badMair,  0U, true, goodVbif, goodVbif));
    assert(!tb376fc_dpu_llcc_evaluate_enable(2U, goodMair, 0U, false, goodVbif, goodVbif));
    assert(!tb376fc_dpu_llcc_evaluate_enable(2U, goodMair, 0U, true, zeroVbif, goodVbif));
}

static void testLeafPteAndGpuDowngrade() {
    // Inactive (default): exact legacy NC/OSH leaf + GPU scanout downgrade active
    const uint64_t leafOff = tb376fc_dpu_llcc_select_leaf_pte(false);
    assert(leafOff == UINT64_C(0x00600000000006C7));
    assert(((leafOff >> 2) & 7ULL) == 1ULL);  // AttrIndx=1 (0x44 NC)
    assert(((leafOff >> 8) & 3ULL) == 2ULL);  // SH=2 (OSH)
    assert(tb376fc_dpu_llcc_should_downgrade_gpu_scanout(false));

    // Active (tb376fc-dpu-llcc=1): exact WBWA/ISH leaf + skip GPU scanout NC downgrade
    const uint64_t leafOn = tb376fc_dpu_llcc_select_leaf_pte(true);
    assert(leafOn == UINT64_C(0x00600000000007C3));
    assert(((leafOn >> 2) & 7ULL) == 0ULL);   // AttrIndx=0 (0xFF WBWA)
    assert(((leafOn >> 8) & 3ULL) == 3ULL);   // SH=3 (ISH)
    assert(((leafOn >> 6) & 3ULL) == 3ULL);   // AP=RO+UNPRIV preserved
    assert(((leafOn >> 10) & 1ULL) == 1ULL);  // AF=1 preserved
    assert(((leafOn >> 53) & 3ULL) == 3ULL);  // PXN|UXN preserved
    assert(!tb376fc_dpu_llcc_should_downgrade_gpu_scanout(true));
}

int main() {
    testModeNormalization();
    testRegisterBitfields();
    testEnableEvaluation();
    testLeafPteAndGpuDowngrade();
    std::printf("[test_dpu_llcc] PASS 4/4 suites (leaf_nc=0x%llx leaf_wbwa=0x%llx vbif_stage1=0x%x)\n",
                static_cast<unsigned long long>(TB376FC_DPU_LEAF_NC_OSH),
                static_cast<unsigned long long>(TB376FC_DPU_LEAF_WBWA_ISH),
                static_cast<unsigned>(TB376FC_DPU_VBIF_AMEMTYPE_STAGE1));
    return 0;
}
