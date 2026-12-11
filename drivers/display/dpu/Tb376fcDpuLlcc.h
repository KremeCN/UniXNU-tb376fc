// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * DISP-PACING-02: Pure-logic DPU APPS_SMMU CB2 + VBIF LLCC/SCID Coherency
 * policy & register computation helpers for SM8735P (Tuna / TB376FC).
 *
 * Silicon-verified references (TB376FC Android stock `running.dts`, `arm_smmu.ko`,
 * `qcom_iommu_util.ko`, `msm_drm.ko`, `llcc-qcom.ko`, `Tb376fcDpuDisplay.h`):
 *   - `smmu_sde_unsec` (`iommus = <0x30 0x800 0x02>`) is `dma-coherent`.
 *   - `APPS_SMMU CB2` (`0x15082000`):
 *       +0x04 `CB_ACTLR`: `qcom,actlr = <0x800 0x02 0x01>` -> bit 0 (`0x01`).
 *       +0x38 `CB_MAIR0`: `0x000044ff` -> `Attr0 = 0xFF` (I+O WBWA), `Attr1 = 0x44` (NC).
 *   - `mdss_mdp` `vbif_phys` (`0x0aeb0000`, size `0x2008`):
 *       +0x160 `VBIF_OUT_AXI_AMEMTYPE_CONF0` (XIN 0..7, 4b/slot, low 3b = memtype)
 *       +0x164 `VBIF_OUT_AXI_AMEMTYPE_CONF1` (XIN 8..15, 4b/slot, low 3b = memtype)
 *       `qcom,sde-vbif-memtype-0/1 = <3,3,3,3,3,3,3,3>` (`3` = defer to Stage-1 SMMU).
 *       Active SSPP XIN IDs (`running.dts:23879`):
 *         CONF0: VIG0=0, DMA0=1, VIG1=4, DMA1=5 -> mask 0x00770077, val 0x00330033
 *         CONF1: DMA2=9, DMA3=13, DMA4=14       -> mask 0x07700070, val 0x03300030
 *   - Stage-1 4 KiB leaf PTE (`RO+UNPRIV, AF=1, PXN|UXN`):
 *       NC/OSH:   `0x00600000000006c7` (`AttrIndx=1` -> 0x44 NC, `SH=2` OSH)
 *       WBWA/ISH: `0x00600000000007c3` (`AttrIndx=0` -> 0xFF WBWA, `SH=3` ISH)
 *
 * Strictly freestanding ISO C11 & C++17 compatible (zero kernel headers, +0 B __DATA).
 */
#ifndef TB376FC_DPU_LLCC_H
#define TB376FC_DPU_LLCC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* APPS_SMMU CB2 register offsets */
#define TB376FC_DPU_SMMU_CB_ACTLR_OFF       UINT32_C(0x00000004)
#define TB376FC_DPU_SMMU_CB_MAIR0_OFF       UINT32_C(0x00000038)
#define TB376FC_DPU_SMMU_ACTLR_COH_BIT      UINT32_C(0x00000001)
#define TB376FC_DPU_SMMU_MAIR_WBWA_ATTR     UINT32_C(0x000000FF)

/* MDSS VBIF register base & AMEMTYPE_CONF0/1 offsets (`running.dts:23819,23947`) */
#define TB376FC_DPU_VBIF_BASE_PA            UINT64_C(0x0AEB0000)
#define TB376FC_DPU_VBIF_MAP_BYTES          UINT64_C(0x00001000)
#define TB376FC_DPU_VBIF_AMEMTYPE_CONF0_OFF UINT32_C(0x00000160)
#define TB376FC_DPU_VBIF_AMEMTYPE_CONF1_OFF UINT32_C(0x00000164)

/* Each 4-bit XIN slot uses low 3 bits (`0x7`) for memtype; bit 3 is preserved in RMW. */
#define TB376FC_DPU_VBIF_AMEMTYPE_MASK_ALL  UINT32_C(0x77777777)
#define TB376FC_DPU_VBIF_AMEMTYPE_STAGE1    UINT32_C(0x33333333)

/* Active SM8735P SSPP XIN slots: VIG0(0), DMA0(1), VIG1(4), DMA1(5) in CONF0;
 * DMA2(9 -> slot 1), DMA3(13 -> slot 5), DMA4(14 -> slot 6) in CONF1. */
#define TB376FC_DPU_VBIF_SSPP_CONF0_MASK    UINT32_C(0x00770077)
#define TB376FC_DPU_VBIF_SSPP_CONF0_VAL     UINT32_C(0x00330033)
#define TB376FC_DPU_VBIF_SSPP_CONF1_MASK    UINT32_C(0x07700070)
#define TB376FC_DPU_VBIF_SSPP_CONF1_VAL     UINT32_C(0x03300030)

/* AArch64 Stage-1 4 KiB leaf PTE attributes (RO+UNPRIV, AF=1, PXN|UXN) */
#define TB376FC_DPU_LEAF_NC_OSH             UINT64_C(0x00600000000006C7)
#define TB376FC_DPU_LEAF_WBWA_ISH           UINT64_C(0x00600000000007C3)

/* Boot-arg `tb376fc-dpu-llcc=<mode>` values */
enum {
	TB376FC_DPU_LLCC_MODE_OFF    = 0U, /* Default: RO register log only, NC leaf, GPU downgrade on */
	TB376FC_DPU_LLCC_MODE_STRICT = 1U, /* Opt-in: requires MAIR0 Attr0=0xFF, ACTLR bit0=1, VBIF=3 */
	TB376FC_DPU_LLCC_MODE_FORCE  = 2U  /* Opt-in diag: tolerates TZ-masked ACTLR bit0=0, still requires MAIR0+VBIF */
};

static inline uint32_t
tb376fc_dpu_llcc_normalize_mode(uint32_t raw_boot_arg)
{
	if (raw_boot_arg == 0U) {
		return (uint32_t)TB376FC_DPU_LLCC_MODE_OFF;
	}
	if (raw_boot_arg == 1U) {
		return (uint32_t)TB376FC_DPU_LLCC_MODE_STRICT;
	}
	return (uint32_t)TB376FC_DPU_LLCC_MODE_FORCE;
}

static inline bool
tb376fc_dpu_llcc_mair0_attr0_is_wbwa(uint32_t mair0)
{
	return (mair0 & UINT32_C(0xFF)) == TB376FC_DPU_SMMU_MAIR_WBWA_ATTR;
}

static inline uint32_t
tb376fc_dpu_llcc_compute_actlr(uint32_t old_actlr)
{
	return old_actlr | TB376FC_DPU_SMMU_ACTLR_COH_BIT;
}

/*
 * RMW `VBIF_OUT_AXI_AMEMTYPE_CONF0/1`: sets every XIN slot's 3-bit memtype to
 * `3` (`0b011` = defer to Stage-1 SMMU attributes, matching stock `qcom,sde-vbif-memtype-0/1`)
 * while preserving reserved bit 3 of every nibble.
 */
static inline uint32_t
tb376fc_dpu_llcc_compute_vbif_conf(uint32_t old_conf)
{
	return (old_conf & ~TB376FC_DPU_VBIF_AMEMTYPE_MASK_ALL) | TB376FC_DPU_VBIF_AMEMTYPE_STAGE1;
}

static inline bool
tb376fc_dpu_llcc_vbif_active_ok(uint32_t conf0, uint32_t conf1)
{
	return ((conf0 & TB376FC_DPU_VBIF_SSPP_CONF0_MASK) == TB376FC_DPU_VBIF_SSPP_CONF0_VAL) &&
	       ((conf1 & TB376FC_DPU_VBIF_SSPP_CONF1_MASK) == TB376FC_DPU_VBIF_SSPP_CONF1_VAL);
}

/*
 * Final safety gate deciding whether DPU CB2 direct/ext slots may switch to
 * WBWA/ISH (`0x00600000000007c3`) and skip the GPU scanout NC downgrade.
 */
static inline bool
tb376fc_dpu_llcc_evaluate_enable(
    uint32_t req_mode,
    uint32_t mair0,
    uint32_t actlr_after,
    bool vbif_mapped,
    uint32_t conf0_after,
    uint32_t conf1_after)
{
	uint32_t mode = tb376fc_dpu_llcc_normalize_mode(req_mode);
	if (mode == (uint32_t)TB376FC_DPU_LLCC_MODE_OFF) {
		return false;
	}
	if (!vbif_mapped || !tb376fc_dpu_llcc_mair0_attr0_is_wbwa(mair0)) {
		return false;
	}
	if (!tb376fc_dpu_llcc_vbif_active_ok(conf0_after, conf1_after)) {
		return false;
	}
	if (mode == (uint32_t)TB376FC_DPU_LLCC_MODE_STRICT &&
	    (actlr_after & TB376FC_DPU_SMMU_ACTLR_COH_BIT) == 0U) {
		return false;
	}
	return true;
}

static inline uint64_t
tb376fc_dpu_llcc_select_leaf_pte(bool llcc_active)
{
	return llcc_active ? TB376FC_DPU_LEAF_WBWA_ISH : TB376FC_DPU_LEAF_NC_OSH;
}

static inline bool
tb376fc_dpu_llcc_should_downgrade_gpu_scanout(bool llcc_active)
{
	return !llcc_active;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_DPU_LLCC_H */
