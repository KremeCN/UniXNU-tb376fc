/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Iris 3.3 Hardware Safety, VIDEO_CC Unclocked Barrier,
 * PAS ELF32/ELF64 Loader (PAS_ID=9), and SMMU SID 0x1940/0x1947 Contexts.
 */
#include "Tb376fcVpuInternal.h"
#include "Tb376fcStandbyTier1.h"

using namespace tb376fc_vpu_detail;

extern "C" {

volatile int tb376fc_iris_vpu_status = TB376FC_VPU_ERR_DISABLED;
volatile uint32_t tb376fc_iris_vpu_hw_version = 0u;
volatile uint32_t tb376fc_iris_vpu_fw_booted = 0u;
volatile uint32_t tb376fc_iris_vpu_frames_decoded = 0u;
volatile uint32_t tb376fc_iris_vpu_smmu_faults = 0u;

static bool isTokenDelim(char c) {
    return c == '\0' || c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

static bool findBootArgInt(const char *args, const char *key, int32_t *outVal) {
    if (!args || !key || !outVal) {
        return false;
    }
    size_t klen = 0u;
    while (key[klen] != '\0') {
        ++klen;
    }
    const char *p = args;
    while (*p != '\0') {
        while (*p != '\0' && isTokenDelim(*p)) {
            ++p;
        }
        if (*p == '\0') {
            break;
        }
        bool match = true;
        for (size_t i = 0u; i < klen; ++i) {
            if (p[i] != key[i]) {
                match = false;
                break;
            }
        }
        if (match && p[klen] == '=') {
            const char *v = p + klen + 1u;
            bool neg = false;
            if (*v == '-') {
                neg = true;
                ++v;
            }
            if (*v >= '0' && *v <= '9') {
                int32_t acc = 0;
                while (*v >= '0' && *v <= '9') {
                    acc = acc * 10 + static_cast<int32_t>(*v - '0');
                    ++v;
                }
                if (isTokenDelim(*v)) {
                    *outVal = neg ? -acc : acc;
                    return true;
                }
            }
        }
        while (*p != '\0' && !isTokenDelim(*p)) {
            ++p;
        }
    }
    return false;
}

bool tb376fc_iris_vpu_is_forbidden_pa(uint64_t pa, uint64_t byte_len) {
    if (byte_len == 0ull) {
        return true;
    }
    if (pa > UINT64_MAX - byte_len) {
        return true;
    }
    const uint64_t end = pa + byte_len;
    if (pa < TB376FC_VPU_FORBID_LOW_END || end > TB376FC_VPU_PA_36BIT_LIMIT) {
        return true;
    }
    if (rangesOverlapU64(pa, end, TB376FC_VPU_FORBID0_BASE, TB376FC_VPU_FORBID0_END)) {
        return true;
    }
    if (rangesOverlapU64(pa, end, TB376FC_VPU_FORBID1_BASE, TB376FC_VPU_FORBID1_END)) {
        return true;
    }
    if (rangesOverlapU64(pa, end, TB376FC_VPU_FORBID2_BASE, TB376FC_VPU_FORBID2_END)) {
        return true;
    }
    return false;
}

Tb376fcVpuBootMode tb376fc_iris_vpu_resolve_boot_mode(const char *boot_args) {
    int32_t vpuVal = -1;
    if (findBootArgInt(boot_args, "tb376fc-vpu", &vpuVal)) {
        if (vpuVal <= 0) {
            return TB376FC_VPU_BOOT_OFF;
        }
        if (vpuVal >= 2) {
            return TB376FC_VPU_BOOT_ACTIVE;
        }
        return TB376FC_VPU_BOOT_PASSIVE_RO;
    }
    return TB376FC_VPU_BOOT_PASSIVE_RO;
}

static int safeRead32(const Tb376fcVpuMmioOps *ops, uint64_t pa, uint32_t *outVal) {
    if (!ops || !ops->read32 || !outVal) {
        return TB376FC_VPU_ERR_ARG;
    }
    if (tb376fc_iris_vpu_is_forbidden_pa(pa, 4ull)) {
        return TB376FC_VPU_ERR_FORBIDDEN_PA;
    }
    return (ops->read32(ops->ctx, pa, outVal) == 0) ? TB376FC_VPU_OK : TB376FC_VPU_ERR_MMIO;
}

static int safeWrite32(const Tb376fcVpuMmioOps *ops, uint64_t pa, uint32_t val) {
    if (!ops || !ops->write32) {
        return TB376FC_VPU_ERR_ARG;
    }
    if (!ops->allow_writes) {
        return TB376FC_VPU_ERR_STATE;
    }
    if (tb376fc_iris_vpu_is_forbidden_pa(pa, 4ull)) {
        return TB376FC_VPU_ERR_FORBIDDEN_PA;
    }
    return (ops->write32(ops->ctx, pa, val) == 0) ? TB376FC_VPU_OK : TB376FC_VPU_ERR_MMIO;
}

int tb376fc_iris_vpu_check_clock_gate(
    const Tb376fcVpuMmioOps *ops,
    Tb376fcVpuGateState *out_gate,
    uint32_t *out_reads) {
    if (!ops || !out_gate) {
        return TB376FC_VPU_ERR_ARG;
    }
    vpuZero(out_gate, sizeof(*out_gate));
    uint32_t reads = 0u;
    int rc = safeRead32(ops, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_GDSCR, &out_gate->mvs0c_gdscr);
    if (rc != TB376FC_VPU_OK) return rc;
    ++reads;
    rc = safeRead32(ops, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_GDSCR, &out_gate->mvs0_gdscr);
    if (rc != TB376FC_VPU_OK) return rc;
    ++reads;
    rc = safeRead32(ops, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_CBCR, &out_gate->mvs0c_cbcr);
    if (rc != TB376FC_VPU_OK) return rc;
    ++reads;
    rc = safeRead32(ops, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_CBCR, &out_gate->mvs0_cbcr);
    if (rc != TB376FC_VPU_OK) return rc;
    ++reads;
    if (out_reads) {
        *out_reads += reads;
    }
    /* SM8735P videocc-tuna.ko GDSCs set POLL_CFG_GDSCR (0x00a00005): PWR_ON is bit 31 of CFG_GDSCR (+4)! */
    uint32_t mvs0cCfg = 0u, mvs0Cfg = 0u;
    (void)safeRead32(ops, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0C_CFG_GDSCR, &mvs0cCfg);
    (void)safeRead32(ops, TB376FC_VPU_VIDEO_CC_BASE + TB376FC_VPU_VCC_MVS0_CFG_GDSCR, &mvs0Cfg);
    out_gate->mvs0c_gdsc_on = ((out_gate->mvs0c_gdscr | mvs0cCfg) & TB376FC_VPU_GDSCR_PWR_ON_MASK) != 0u;
    out_gate->mvs0_gdsc_on = ((out_gate->mvs0_gdscr | mvs0Cfg) & TB376FC_VPU_GDSCR_PWR_ON_MASK) != 0u;
    out_gate->mvs0c_clk_on = (out_gate->mvs0c_cbcr & TB376FC_VPU_CBCR_CLK_OFF_MASK) == 0u;
    out_gate->mvs0_clk_on = (out_gate->mvs0_cbcr & TB376FC_VPU_CBCR_CLK_OFF_MASK) == 0u;
    out_gate->all_clocked =
        out_gate->mvs0c_gdsc_on && out_gate->mvs0_gdsc_on &&
        out_gate->mvs0c_clk_on && out_gate->mvs0_clk_on;
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_vcodec_read32(
    const Tb376fcVpuMmioOps *ops,
    uint32_t reg_off,
    uint32_t *out_val) {
    if (!ops || !out_val || (reg_off & 3u) != 0u || reg_off >= TB376FC_VPU_VCODEC_SIZE) {
        return TB376FC_VPU_ERR_ARG;
    }
    Tb376fcVpuGateState gate;
    int rc = tb376fc_iris_vpu_check_clock_gate(ops, &gate, nullptr);
    if (rc != TB376FC_VPU_OK) return rc;
    if (!gate.all_clocked) {
        return TB376FC_VPU_ERR_UNCLOCKED;
    }
    return safeRead32(ops, TB376FC_VPU_VCODEC_BASE + reg_off, out_val);
}

int tb376fc_iris_vpu_vcodec_write32(
    const Tb376fcVpuMmioOps *ops,
    uint32_t reg_off,
    uint32_t val) {
    if (!ops || (reg_off & 3u) != 0u || reg_off >= TB376FC_VPU_VCODEC_SIZE) {
        return TB376FC_VPU_ERR_ARG;
    }
    Tb376fcVpuGateState gate;
    int rc = tb376fc_iris_vpu_check_clock_gate(ops, &gate, nullptr);
    if (rc != TB376FC_VPU_OK) return rc;
    if (!gate.all_clocked) {
        return TB376FC_VPU_ERR_UNCLOCKED;
    }
    return safeWrite32(ops, TB376FC_VPU_VCODEC_BASE + reg_off, val);
}

}  // extern "C"

extern "C" {

static int pollBit32(
    const Tb376fcVpuMmioOps *ops, uint64_t pa, uint32_t mask, uint32_t expect, uint32_t tries) {
    for (uint32_t i = 0u; i < tries; ++i) {
        uint32_t v = 0u;
        int rc = safeRead32(ops, pa, &v);
        if (rc != TB376FC_VPU_OK) return rc;
        if ((v & mask) == expect) return TB376FC_VPU_OK;
        mmioUdelay(ops, 10u);
    }
    return TB376FC_VPU_ERR_TIMEOUT;
}

int tb376fc_iris_vpu_probe_ro(
    Tb376fcVpuBootMode mode,
    const Tb376fcVpuMmioOps *ops,
    Tb376fcVpuProbeReport *out_report) {
    if (!out_report) return TB376FC_VPU_ERR_ARG;
    vpuZero(out_report, sizeof(*out_report));
    out_report->boot_mode = static_cast<uint32_t>(mode);
    if (mode == TB376FC_VPU_BOOT_OFF) {
        out_report->status = TB376FC_VPU_ERR_DISABLED;
        return TB376FC_VPU_ERR_DISABLED;
    }
    if (!ops || !ops->read32) {
        out_report->status = TB376FC_VPU_ERR_ARG;
        return TB376FC_VPU_ERR_ARG;
    }
    int rc = tb376fc_iris_vpu_check_clock_gate(ops, &out_report->gate, &out_report->videocc_reads);
    if (rc != TB376FC_VPU_OK) {
        out_report->status = rc;
        return rc;
    }
    /* Passive RO probe only reads VIDEO_CC GDSC+CBCR; avoid raw SMMU CB stride assumptions */
    out_report->smmu_sgfsr = 0u;
    out_report->smmu_clean = true;
    if (out_report->gate.all_clocked) {
        uint32_t hwv = 0u, intr = 0u, clk = 0u, ctrl = 0u;
        if (safeRead32(ops, TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_REG_WRAPPER_HW_VERSION, &hwv) == TB376FC_VPU_OK &&
            safeRead32(ops, TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_REG_WRAPPER_INTR_STATUS, &intr) == TB376FC_VPU_OK &&
            safeRead32(ops, TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_REG_WRAPPER_CLOCK_CONFIG, &clk) == TB376FC_VPU_OK &&
            safeRead32(ops, TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_REG_CPU_CS_SCIACMDARG1, &ctrl) == TB376FC_VPU_OK) {
            out_report->vcodec_sampled = true;
            out_report->vcodec_reads = 4u;
            out_report->hw_version = hwv;
            out_report->hw_major = (hwv >> 28) & 0xfu;
            out_report->hw_minor = (hwv >> 16) & 0xfffu;
            out_report->hw_step = hwv & 0xffffu;
            out_report->intr_status = intr;
            out_report->clock_config = clk;
            out_report->ctrl_status = ctrl;
        }
    }
    out_report->status = TB376FC_VPU_OK;
    return TB376FC_VPU_OK;
}

static int pollGdscPwrOn(const Tb376fcVpuMmioOps *ops, uint64_t gdscrPa, uint64_t cfgPa, uint32_t tries) {
    for (uint32_t i = 0u; i < tries; ++i) {
        uint32_t g = 0u, c = 0u;
        int rc = safeRead32(ops, gdscrPa, &g);
        if (rc != TB376FC_VPU_OK) return rc;
        (void)safeRead32(ops, cfgPa, &c);
        if (((g | c) & TB376FC_VPU_GDSCR_PWR_ON_MASK) != 0u) return TB376FC_VPU_OK;
        mmioUdelay(ops, 10u);
    }
    return TB376FC_VPU_ERR_TIMEOUT;
}

static void pollGdscPwrOff(const Tb376fcVpuMmioOps *ops, uint64_t gdscrPa, uint64_t cfgPa, uint32_t tries) {
    for (uint32_t i = 0u; i < tries; ++i) {
        uint32_t g = 0u, c = 0u;
        if (safeRead32(ops, gdscrPa, &g) != TB376FC_VPU_OK) return;
        (void)safeRead32(ops, cfgPa, &c);
        if (((g | c) & TB376FC_VPU_GDSCR_PWR_ON_MASK) == 0u) return;
        mmioUdelay(ops, 10u);
    }
}

static void enableCbcrBit0BestEffort(const Tb376fcVpuMmioOps *ops, uint64_t pa) {
    uint32_t cur = 0u;
    if (safeRead32(ops, pa, &cur) == TB376FC_VPU_OK) {
        (void)safeWrite32(ops, pa, (cur & ~TB376FC_VPU_CBCR_ARES_BIT) | TB376FC_VPU_CBCR_CLK_ENABLE);
    }
}

static void rmwBitsBestEffort(const Tb376fcVpuMmioOps *ops, uint64_t pa, uint32_t clearMask, uint32_t setMask) {
    uint32_t cur = 0u;
    if (safeRead32(ops, pa, &cur) == TB376FC_VPU_OK) {
        (void)safeWrite32(ops, pa, (cur & ~clearMask) | setMask);
    }
}

static void pollMaskEqSlow(
    const Tb376fcVpuMmioOps *ops, uint64_t pa, uint32_t mask, uint32_t expect, uint32_t stepUs, uint32_t tries) {
    for (uint32_t i = 0u; i < tries; ++i) {
        uint32_t v = 0u;
        if (safeRead32(ops, pa, &v) != TB376FC_VPU_OK) return;
        if ((v & mask) == expect) return;
        mmioUdelay(ops, stepUs);
    }
}

int tb376fc_iris_vpu_power_up_videocc(const Tb376fcVpuMmioOps *ops) {
    if (!ops || !ops->allow_writes) return TB376FC_VPU_ERR_STATE;
    const uint64_t g = TB376FC_VPU_GCC_BASE;
    const uint64_t b = TB376FC_VPU_VIDEO_CC_BASE;

    /* 1. Exact gcc-tuna.ko video AHB/XO branch clocks (best-effort when GCC mapped in XNU);
     *    keep GCC_VIDEO_AXI0_CBCR gated until after MVS0C GDSC + AXI/MVS0C reset pulse. */
    enableCbcrBit0BestEffort(ops, g + TB376FC_VPU_GCC_VIDEO_AHB_CBCR);
    enableCbcrBit0BestEffort(ops, g + TB376FC_VPU_GCC_VIDEO_XO_CBCR);
    enableCbcrBit0BestEffort(ops, g + TB376FC_VPU_GCC_QMIP_VCODEC_AHB_CBCR);
    enableCbcrBit0BestEffort(ops, g + TB376FC_VPU_GCC_QMIP_V_CPU_AHB_CBCR);
    mmioDsb(ops);

    /* 2. Exact video_cc_tuna_probe always-on CBCRs: AHB (0x80dc), SLEEP (0x8128), XO (0x810c) */
    int rc = safeWrite32(ops, b + TB376FC_VPU_VCC_AHB_CBCR, TB376FC_VPU_CBCR_CLK_ENABLE);
    if (rc != TB376FC_VPU_OK) return rc;
    enableCbcrBit0BestEffort(ops, b + TB376FC_VPU_VCC_SLEEP_CBCR);
    enableCbcrBit0BestEffort(ops, b + TB376FC_VPU_VCC_XO_CBCR);
    mmioDsb(ops);

    /* 3. Exact clk-qcom.ko + videocc-tuna.ko Lucid Evo PLL0 sequence (576 MHz, safe XO fallback if unlocked):
     *    clk_lucid_evo_pll_configure() + _alpha_pll_lucid_evo_enable() -> MVS0_CFG_RCGR = 0x101 (PLL0 / 1). */
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_BASE, 0u);
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_OPMODE, 0u); /* STANDBY */
    mmioDsb(ops);
    mmioUdelay(ops, 5u);

    rc = safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_L_VAL, TB376FC_VPU_VCC_PLL0_L_576MHZ);
    if (rc != TB376FC_VPU_OK) return rc;
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_ALPHA_VAL, 0u);
    rc = safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_CONFIG_CTL, TB376FC_VPU_VCC_PLL0_CFG_CTL_VAL);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_CONFIG_CTL_U, TB376FC_VPU_VCC_PLL0_CFG_CTL_U_VAL);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_CONFIG_CTL_U1, TB376FC_VPU_VCC_PLL0_CFG_CTL_U1_VAL);
    if (rc != TB376FC_VPU_OK) return rc;
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_USER_CTL, TB376FC_VPU_VCC_PLL0_USER_CTL_VAL);
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_USER_CTL_U, TB376FC_VPU_VCC_PLL0_USER_CTL_U_VAL);
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_TEST_CTL, TB376FC_VPU_VCC_PLL0_TEST_CTL_VAL);
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_TEST_CTL_U, TB376FC_VPU_VCC_PLL0_TEST_CTL_U_VAL);
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_TEST_CTL_U1, TB376FC_VPU_VCC_PLL0_TEST_CTL_U1_VAL);
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_TEST_CTL_U2, TB376FC_VPU_VCC_PLL0_TEST_CTL_U2_VAL);
    mmioDsb(ops);

    rc = safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_BASE, TB376FC_VPU_VCC_PLL0_MODE_RESET_N);
    if (rc != TB376FC_VPU_OK) return rc;
    mmioDsb(ops);
    rc = safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_OPMODE, 1u); /* RUN */
    if (rc != TB376FC_VPU_OK) return rc;
    mmioDsb(ops);

    uint32_t rcgCfg = 0u; /* Safe default: bi_tcxo (src=0, always-on 19.2 MHz) */
    if (pollBit32(ops, b + TB376FC_VPU_VCC_PLL0_BASE,
                  TB376FC_VPU_VCC_PLL0_MODE_LOCK_DET, TB376FC_VPU_VCC_PLL0_MODE_LOCK_DET, 500u) == TB376FC_VPU_OK) {
        (void)safeWrite32(
            ops, b + TB376FC_VPU_VCC_PLL0_BASE,
            TB376FC_VPU_VCC_PLL0_MODE_RESET_N | TB376FC_VPU_VCC_PLL0_MODE_OUTCTRL);
        mmioDsb(ops);
        rcgCfg = TB376FC_VPU_RCGR_CFG_PLL0_DIV1;
    } else {
        (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_OPMODE, 0u);
        (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_BASE, 0u);
    }
    rc = safeWrite32(ops, b + TB376FC_VPU_VCC_MVS0_CFG_RCGR, rcgCfg);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = safeWrite32(ops, b + TB376FC_VPU_VCC_MVS0_CMD_RCGR, TB376FC_VPU_RCGR_CMD_UPDATE);
    if (rc != TB376FC_VPU_OK) return rc;
    (void)pollBit32(ops, b + TB376FC_VPU_VCC_MVS0_CMD_RCGR, TB376FC_VPU_RCGR_CMD_UPDATE, 0u, 200u);
    mmioDsb(ops);

    /* 4. Exact msm_video.ko __power_on_iris33 (0x12f64..0x132bc):
     *    enable MVS0C GDSC (iris-ctl), pulse video_axi_reset + video_mvs0c_reset (1 ms),
     *    enable gcc_video_axi0_clk + video_cc_mvs0c_clk, then clear WRAPPER_CORE_PWR_CTRL (0x0b0084)
     *    BEFORE enabling MVS0 GDSC (vcodec) so hardware exits collapsed state cleanly on re-wake. */
    uint32_t v = 0u;
    rc = safeRead32(ops, b + TB376FC_VPU_VCC_MVS0C_GDSCR, &v);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = safeWrite32(ops, b + TB376FC_VPU_VCC_MVS0C_GDSCR, v & ~TB376FC_VPU_GDSCR_SW_COLLAPSE);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = pollGdscPwrOn(ops, b + TB376FC_VPU_VCC_MVS0C_GDSCR, b + TB376FC_VPU_VCC_MVS0C_CFG_GDSCR, 500u);
    if (rc != TB376FC_VPU_OK) return rc;
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_GDSCR, 0u, TB376FC_VPU_GDSCR_RETAIN_FF_ENABLE);

    rmwBitsBestEffort(ops, g + TB376FC_VPU_GCC_VIDEO_AXI0_CBCR, 0u, TB376FC_VPU_CBCR_ARES_BIT);
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_BCR, 0u, TB376FC_VPU_BCR_BLK_ARES);
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_CBCR, 0u, TB376FC_VPU_CBCR_ARES_BIT);
    mmioDsb(ops);
    mmioUdelay(ops, 1000u);
    rmwBitsBestEffort(ops, g + TB376FC_VPU_GCC_VIDEO_AXI0_CBCR, TB376FC_VPU_CBCR_ARES_BIT, 0u);
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_BCR, TB376FC_VPU_BCR_BLK_ARES, 0u);
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_CBCR, TB376FC_VPU_CBCR_ARES_BIT, 0u);
    mmioDsb(ops);
    mmioUdelay(ops, 450u);

    enableCbcrBit0BestEffort(ops, g + TB376FC_VPU_GCC_VIDEO_AXI0_CBCR);
    enableCbcrBit0BestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_SHIFT_CBCR);
    rc = safeRead32(ops, b + TB376FC_VPU_VCC_MVS0C_CBCR, &v);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = safeWrite32(ops, b + TB376FC_VPU_VCC_MVS0C_CBCR,
                     (v & ~TB376FC_VPU_CBCR_ARES_BIT) | TB376FC_VPU_CBCR_CLK_ENABLE |
                     TB376FC_VPU_PC_CBCR_RETAIN_MEM | TB376FC_VPU_PC_CBCR_RETAIN_PERIPH);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = pollBit32(ops, b + TB376FC_VPU_VCC_MVS0C_CBCR, TB376FC_VPU_CBCR_CLK_OFF_MASK, 0u, 500u);
    if (rc != TB376FC_VPU_OK) return rc;
    mmioDsb(ops);

    (void)safeWrite32(ops, TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_REG_WRAPPER_CORE_PWR_CTRL, 0u);
    mmioDsb(ops);

    /* 5. Power on MVS0 GDSC (vcodec, SW mode + POLL_CFG_GDSCR @ 0x8090), enable MVS0 clocks FIRST,
     *    then pulse MVS0_BCR + clocked MVS0_CBCR.ARES + 450 us settle so BOTH DMA (bit 19) and
     *    VSP/CCE synchronous reset stages (bit 7 -> 0x007b07ff) clock cleanly out of reset! */
    rc = safeRead32(ops, b + TB376FC_VPU_VCC_MVS0_GDSCR, &v);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = safeWrite32(ops, b + TB376FC_VPU_VCC_MVS0_GDSCR,
                     v & ~(TB376FC_VPU_GDSCR_SW_COLLAPSE | TB376FC_VPU_GDSCR_HW_CONTROL));
    if (rc != TB376FC_VPU_OK) return rc;
    rc = pollGdscPwrOn(ops, b + TB376FC_VPU_VCC_MVS0_GDSCR, b + TB376FC_VPU_VCC_MVS0_CFG_GDSCR, 500u);
    if (rc != TB376FC_VPU_OK) return rc;
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_GDSCR, 0u, TB376FC_VPU_GDSCR_RETAIN_FF_ENABLE);

    enableCbcrBit0BestEffort(ops, b + TB376FC_VPU_VCC_MVS0_SHIFT_CBCR);
    rc = safeRead32(ops, b + TB376FC_VPU_VCC_MVS0_CBCR, &v);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = safeWrite32(ops, b + TB376FC_VPU_VCC_MVS0_CBCR,
                     (v & ~TB376FC_VPU_CBCR_ARES_BIT) | TB376FC_VPU_CBCR_CLK_ENABLE |
                     TB376FC_VPU_PC_CBCR_RETAIN_MEM | TB376FC_VPU_PC_CBCR_RETAIN_PERIPH);
    if (rc != TB376FC_VPU_OK) return rc;
    rc = pollBit32(ops, b + TB376FC_VPU_VCC_MVS0_CBCR, TB376FC_VPU_CBCR_CLK_OFF_MASK, 0u, 500u);
    if (rc != TB376FC_VPU_OK) return rc;
    mmioDsb(ops);

    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_BCR, 0u, TB376FC_VPU_BCR_BLK_ARES);
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_CBCR, 0u, TB376FC_VPU_CBCR_ARES_BIT);
    mmioDsb(ops);
    mmioUdelay(ops, 1000u);
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_BCR, TB376FC_VPU_BCR_BLK_ARES, 0u);
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_CBCR, TB376FC_VPU_CBCR_ARES_BIT, 0u);
    mmioDsb(ops);
    rc = pollBit32(ops, b + TB376FC_VPU_VCC_MVS0_CBCR, TB376FC_VPU_CBCR_CLK_OFF_MASK, 0u, 500u);
    if (rc != TB376FC_VPU_OK) return rc;
    mmioUdelay(ops, 450u);
    mmioDsb(ops);

    /* Both MVS0C and MVS0 are now clocked: clear VCODEC_SS_IDLE_REQ & NoC LPI latches. */
    rmwBitsBestEffort(ops, TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_PC_REG_VCODEC_IDLE_REQ, 1u, 0u);
    rmwBitsBestEffort(ops, TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_PC_REG_CPU_NOC_LPI_CTRL, 1u, 0u);
    (void)safeWrite32(ops, TB376FC_VPU_VCODEC_BASE + TB376FC_VPU_PC_REG_AON_MVP_LPI_CTRL, 0u);
    mmioDsb(ops);
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_power_down_videocc(const Tb376fcVpuMmioOps *ops) {
    if (!ops || !ops->allow_writes) return TB376FC_VPU_ERR_STATE;
    const uint64_t g = TB376FC_VPU_GCC_BASE;
    const uint64_t b = TB376FC_VPU_VIDEO_CC_BASE;
    const uint64_t vc = TB376FC_VPU_VCODEC_BASE;

    Tb376fcVpuGateState gate;
    const bool gateOk = (tb376fc_iris_vpu_check_clock_gate(ops, &gate, nullptr) == TB376FC_VPU_OK);

    /* Exact msm_video.ko __power_off_iris33 (@0x13754) + __power_off_iris33_controller (@0x14920):
     * NEVER touches shared RPMh rails (mxc.lvl 0x300a0, mmcx.lvl 0x30080, MM0 0x50028)! */
    if (gateOk && gate.mvs0c_gdsc_on && gate.mvs0c_clk_on) {
        /* Step 1 (__power_off_iris33_hardware): quiesce VCODEC + MVP NOC LPI if MVS0 core still ON */
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_GDSCR, TB376FC_VPU_GDSCR_HW_CONTROL, 0u);
        uint32_t pwrStat = 0u;
        if (safeRead32(ops, vc + TB376FC_VPU_PC_REG_CORE_PWR_STAT, &pwrStat) == TB376FC_VPU_OK &&
            (pwrStat & TB376FC_VPU_PC_CORE_PWR_ON_BIT) != 0u &&
            gate.mvs0_gdsc_on && gate.mvs0_clk_on) {
            uint32_t clkCfg = 0u;
            if (safeRead32(ops, vc + TB376FC_VPU_PC_REG_CLOCK_CONFIG, &clkCfg) == TB376FC_VPU_OK && clkCfg != 0u) {
                (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_CLOCK_CONFIG, 0u);
            }
            rmwBitsBestEffort(ops, vc + TB376FC_VPU_PC_REG_VCODEC_IDLE_REQ, 0u, 1u);
            pollMaskEqSlow(ops, vc + TB376FC_VPU_PC_REG_VCODEC_IDLE_STATUS0,
                           TB376FC_VPU_PC_VCODEC_IDLE_BIT, TB376FC_VPU_PC_VCODEC_IDLE_BIT, 200u, 100u);

            /* Exact msm_video.ko __power_off_iris33 (0x13a98..0x13b48):
             * Assert AON_WRAPPER_MVP_NOC_LPI_CONTROL (0x0e0000)=1, sample STATUS (0x0e0004),
             * then ALWAYS clear 0x0e0000=0 BEFORE checking break so the Always-On LPI latch
             * never stays stuck at 1 across MVS0/MVS0C GDSC collapse and re-wake! */
            (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_AON_MVP_LPI_CTRL, 1u);
            uint32_t lpiSt = 0u;
            const bool lpiReadOk =
                (safeRead32(ops, vc + TB376FC_VPU_PC_REG_AON_MVP_LPI_STAT, &lpiSt) == TB376FC_VPU_OK);
            for (uint32_t retry = 0u; lpiReadOk && retry < 1000u; ++retry) {
                (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_AON_MVP_LPI_CTRL, 0u);
                if ((lpiSt & 1u) != 0u || (lpiSt & 6u) == 0u) break;
                mmioUdelay(ops, 15u);
                (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_AON_MVP_LPI_CTRL, 1u);
                mmioUdelay(ops, 15u);
                if (safeRead32(ops, vc + TB376FC_VPU_PC_REG_AON_MVP_LPI_STAT, &lpiSt) != TB376FC_VPU_OK) {
                    (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_AON_MVP_LPI_CTRL, 0u);
                    break;
                }
            }
            (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_AON_MVP_LPI_CTRL, 0u);

            /* Exact msm_video.ko __power_off_iris33 (0x13d54..0x13e5c):
             * Poll Tuna (vpu_ver==2) NoC sideband idle registers (0x13300/04/0c/10) until clear,
             * then pulse CPU_CS_AHB_BRIDGE_SYNC_RESET (0x0a0160): 3 -> 2 -> 0 before MVS0 collapse. */
            for (uint32_t sb = 0u; sb < 100u; ++sb) {
                uint32_t s0 = 0u, s1 = 0u, s2 = 0u, s3 = 0u;
                const bool ok0 = (safeRead32(ops, vc + TB376FC_VPU_REG_NOC_SB_IDLE_0, &s0) == TB376FC_VPU_OK);
                const bool ok1 = (safeRead32(ops, vc + TB376FC_VPU_REG_NOC_SB_IDLE_1, &s1) == TB376FC_VPU_OK);
                const bool ok2 = (safeRead32(ops, vc + TB376FC_VPU_REG_NOC_SB_IDLE_2, &s2) == TB376FC_VPU_OK);
                const bool ok3 = (safeRead32(ops, vc + TB376FC_VPU_REG_NOC_SB_IDLE_3, &s3) == TB376FC_VPU_OK);
                if (!ok0 || !ok1 || !ok2 || !ok3) break;
                const bool busy =
                    ((s0 & (UINT32_C(1) << 15)) != 0u) ||
                    ((s1 & (UINT32_C(1) << 11)) != 0u) ||
                    ((s2 & (UINT32_C(1) << 23)) != 0u) ||
                    ((s3 & (UINT32_C(1) << 13)) != 0u);
                if (!busy) break;
                mmioUdelay(ops, 15u);
            }
            (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_AHB_BRIDGE_SYNC_RST, 3u);
            (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_AHB_BRIDGE_SYNC_RST, 2u);
            (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_AHB_BRIDGE_SYNC_RST, 0u);
        }
        /* Clear RETAIN_FF_ENABLE before collapsing MVS0 GDSC so dirty VCODEC FFs do not survive collapse */
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_GDSCR,
                          TB376FC_VPU_GDSCR_RETAIN_FF_ENABLE | TB376FC_VPU_GDSCR_HW_CONTROL,
                          TB376FC_VPU_GDSCR_SW_COLLAPSE);
        pollGdscPwrOff(ops, b + TB376FC_VPU_VCC_MVS0_GDSCR, b + TB376FC_VPU_VCC_MVS0_CFG_GDSCR, 500u);
        mmioDsb(ops);

        /* Step 2 (__power_off_iris33_controller): X2RPMH disconnect + CPU/Debug NOC LPI + XTSS reset */
        (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_X2RPMH, 3u);
        rmwBitsBestEffort(ops, vc + TB376FC_VPU_PC_REG_CPU_NOC_LPI_CTRL, 0u, 1u);
        pollMaskEqSlow(ops, vc + TB376FC_VPU_PC_REG_CPU_NOC_LPI_STAT, 1u, 1u, 200u, 10u);
        (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_DBG_BRIDGE_CTRL, 0u);
        pollMaskEqSlow(ops, vc + TB376FC_VPU_PC_REG_DBG_BRIDGE_STAT, UINT32_C(0xffffffff), 0u, 200u, 10u);

        (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_TZ_XTSS_CTRL, 3u);
        (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_TZ_XTSS_RESET, 1u);
        (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_TZ_XTSS_RESET, 0u);
        (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_TZ_XTSS_CTRL, 0u);

        /* Clear RETAIN_MEM/PERIPH BEFORE BCR + CBCR ARES resets (msm_video.ko 0x14af8..0x14b6c) */
        const uint32_t retainBits =
            TB376FC_VPU_PC_CBCR_RETAIN_MEM | TB376FC_VPU_PC_CBCR_RETAIN_PERIPH;
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_CBCR, retainBits, 0u);
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_CBCR, retainBits, 0u);
        rmwBitsBestEffort(ops, g + TB376FC_VPU_GCC_VIDEO_AXI0_CBCR, 0u, TB376FC_VPU_CBCR_ARES_BIT);
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_BCR, 0u, TB376FC_VPU_BCR_BLK_ARES);
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_CBCR, 0u, TB376FC_VPU_CBCR_ARES_BIT);
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_BCR, 0u, TB376FC_VPU_BCR_BLK_ARES);
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_CBCR, 0u, TB376FC_VPU_CBCR_ARES_BIT);
        mmioDsb(ops);
        mmioUdelay(ops, 450u);
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_BCR, TB376FC_VPU_BCR_BLK_ARES, 0u);
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_CBCR, TB376FC_VPU_CBCR_ARES_BIT, 0u);
        rmwBitsBestEffort(ops, g + TB376FC_VPU_GCC_VIDEO_AXI0_CBCR, TB376FC_VPU_CBCR_ARES_BIT, 0u);
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_BCR, TB376FC_VPU_BCR_BLK_ARES, 0u);
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_CBCR, TB376FC_VPU_CBCR_ARES_BIT, 0u);
        mmioDsb(ops);
        mmioUdelay(ops, 450u); /* Exact msm_video.ko __power_off_iris33_controller (0x14d40) */

        /* AON Core / XO reset sequence (+0x0e0018 / +0x0e0020 / +0x0e0028 + video_xo_reset) */
        rmwBitsBestEffort(ops, vc + TB376FC_VPU_PC_REG_AON_XO_CTRL1, 0u, 1u);
        rmwBitsBestEffort(ops, vc + TB376FC_VPU_PC_REG_AON_XO_CTRL0, 0u, 1u);
        pollMaskEqSlow(ops, vc + TB376FC_VPU_PC_REG_AON_XO_STAT, 1u, 0u, 1000u, 50u);
        (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_AON_XO_STAT, 2u);
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_XO_CBCR, 0u, TB376FC_VPU_CBCR_ARES_BIT);
        rmwBitsBestEffort(ops, vc + TB376FC_VPU_PC_REG_AON_XO_CTRL0, 1u, 0u);
        mmioUdelay(ops, 90u);
        rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_XO_CBCR, TB376FC_VPU_CBCR_ARES_BIT, 0u);
        (void)safeWrite32(ops, vc + TB376FC_VPU_PC_REG_AON_XO_STAT, 0u);
        rmwBitsBestEffort(ops, vc + TB376FC_VPU_PC_REG_AON_XO_CTRL1, 1u, 0u);
        mmioDsb(ops);
    }

    /* Step 3: Gate MVS0 & MVS0C clocks via RMW (clearing CLK_ENABLE + RETAIN_MEM/PERIPH),
     *         collapse GDSCs, and gate AXI0. */
    const uint32_t cbcrGateClear =
        TB376FC_VPU_CBCR_CLK_ENABLE | TB376FC_VPU_PC_CBCR_RETAIN_MEM | TB376FC_VPU_PC_CBCR_RETAIN_PERIPH;
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_CBCR, cbcrGateClear, 0u);
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_SHIFT_CBCR, TB376FC_VPU_CBCR_CLK_ENABLE, 0u);
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_CBCR, cbcrGateClear, 0u);
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_SHIFT_CBCR, TB376FC_VPU_CBCR_CLK_ENABLE, 0u);
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0_GDSCR,
                      TB376FC_VPU_GDSCR_RETAIN_FF_ENABLE | TB376FC_VPU_GDSCR_HW_CONTROL,
                      TB376FC_VPU_GDSCR_SW_COLLAPSE);
    pollGdscPwrOff(ops, b + TB376FC_VPU_VCC_MVS0_GDSCR, b + TB376FC_VPU_VCC_MVS0_CFG_GDSCR, 500u);
    rmwBitsBestEffort(ops, b + TB376FC_VPU_VCC_MVS0C_GDSCR,
                      TB376FC_VPU_GDSCR_RETAIN_FF_ENABLE | TB376FC_VPU_GDSCR_HW_CONTROL,
                      TB376FC_VPU_GDSCR_SW_COLLAPSE);
    pollGdscPwrOff(ops, b + TB376FC_VPU_VCC_MVS0C_GDSCR, b + TB376FC_VPU_VCC_MVS0C_CFG_GDSCR, 500u);
    rmwBitsBestEffort(ops, g + TB376FC_VPU_GCC_VIDEO_AXI0_CBCR, TB376FC_VPU_CBCR_CLK_ENABLE, 0u);

    /* Step 4: Park MVS0 RCG on bi_tcxo (src=0) and place VIDEO_CC_PLL0 in STANDBY/OFF
     *         matching clk-qcom.ko _alpha_pll_lucid_evo_disable (clear OUTCTRL -> OPMODE=0 -> clear RESET_N).
     *         Keep VIDEO_CC AHB CBCR active so subsequent RO status probes stay bus-safe. */
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_MVS0_CFG_RCGR, 0u);
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_MVS0_CMD_RCGR, TB376FC_VPU_RCGR_CMD_UPDATE);
    (void)pollBit32(ops, b + TB376FC_VPU_VCC_MVS0_CMD_RCGR, TB376FC_VPU_RCGR_CMD_UPDATE, 0u, 200u);
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_BASE, TB376FC_VPU_VCC_PLL0_MODE_RESET_N);
    mmioDsb(ops);
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_OPMODE, 0u);
    (void)safeWrite32(ops, b + TB376FC_VPU_VCC_PLL0_BASE, 0u);
    mmioDsb(ops);
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_smmu_init(
    Tb376fcVpuSmmuContext *ctx,
    uint32_t sid,
    uint32_t bank,
    uint64_t iova_start,
    uint64_t iova_end) {
    if (!ctx || iova_start >= iova_end || (iova_start & 0xfffu) != 0u || (iova_end & 0xfffu) != 0u) {
        return TB376FC_VPU_ERR_ARG;
    }
    if (bank <= 12u || bank == 82u) {
        return TB376FC_VPU_ERR_SMMU; /* Protect display/GPU/locked banks */
    }
    vpuZero(ctx, sizeof(*ctx));
    ctx->sid = sid;
    ctx->bank = bank;
    ctx->iova_start = iova_start;
    ctx->iova_end = iova_end;
    ctx->alloc_cursor = iova_start;
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_smmu_map(
    Tb376fcVpuSmmuContext *ctx,
    uint64_t pa,
    uint64_t bytes,
    uint32_t perm,
    uint64_t *out_iova) {
    if (!ctx || !out_iova || bytes == 0ull || (perm != 1u && perm != 3u)) {
        return TB376FC_VPU_ERR_ARG;
    }
    if ((pa & 0xfffu) != 0u || tb376fc_iris_vpu_is_forbidden_pa(pa, bytes)) {
        return TB376FC_VPU_ERR_FORBIDDEN_PA;
    }
    const uint64_t sz = alignUpU64(bytes, 4096ull);
    if (sz == 0ull || sz > (ctx->iova_end - ctx->iova_start)) {
        return TB376FC_VPU_ERR_NOMEM;
    }
    int slot = -1;
    for (uint32_t i = 0u; i < TB376FC_VPU_SMMU_MAX_MAPPINGS; ++i) {
        if (!ctx->maps[i].active) {
            slot = static_cast<int>(i);
            break;
        }
    }
    if (slot < 0) return TB376FC_VPU_ERR_NOMEM;

    /* 2-pass free-span search so continuous 1080p/4K frame map/unmap cycles wrap & reuse IOVA cleanly. */
    uint64_t foundIova = 0ull;
    bool found = false;
    for (uint32_t pass = 0u; pass < 2u && !found; ++pass) {
        uint64_t cand = (pass == 0u) ? ctx->alloc_cursor : ctx->iova_start;
        if (cand < ctx->iova_start || cand > ctx->iova_end) cand = ctx->iova_start;
        const uint64_t limit = (pass == 0u) ? ctx->iova_end : ctx->alloc_cursor;
        for (uint32_t iter = 0u; iter <= TB376FC_VPU_SMMU_MAX_MAPPINGS; ++iter) {
            if (cand > ctx->iova_end || (ctx->iova_end - cand) < sz) break;
            if (pass == 1u && cand >= limit) break;
            bool overlap = false;
            uint64_t nextCand = cand;
            for (uint32_t i = 0u; i < TB376FC_VPU_SMMU_MAX_MAPPINGS; ++i) {
                if (ctx->maps[i].active &&
                    rangesOverlapU64(cand, cand + sz, ctx->maps[i].iova, ctx->maps[i].iova + ctx->maps[i].bytes)) {
                    const uint64_t endI = alignUpU64(ctx->maps[i].iova + ctx->maps[i].bytes, 4096ull);
                    if (endI > nextCand) nextCand = endI;
                    overlap = true;
                }
            }
            if (!overlap) {
                foundIova = cand;
                found = true;
                break;
            }
            if (nextCand <= cand) break;
            cand = nextCand;
        }
    }
    if (!found) return TB376FC_VPU_ERR_NOMEM;

    ctx->maps[slot].active = true;
    ctx->maps[slot].iova = foundIova;
    ctx->maps[slot].pa = pa;
    ctx->maps[slot].bytes = sz;
    ctx->maps[slot].perm = perm;
    ctx->alloc_cursor = ((foundIova + sz) < ctx->iova_end) ? (foundIova + sz) : ctx->iova_start;
    ctx->active_mappings += 1u;
    *out_iova = foundIova;
    return TB376FC_VPU_OK;
}

int tb376fc_iris_vpu_smmu_unmap(
    Tb376fcVpuSmmuContext *ctx,
    uint64_t iova,
    uint64_t bytes) {
    if (!ctx || bytes == 0ull) return TB376FC_VPU_ERR_ARG;
    const uint64_t sz = alignUpU64(bytes, 4096ull);
    for (uint32_t i = 0u; i < TB376FC_VPU_SMMU_MAX_MAPPINGS; ++i) {
        if (ctx->maps[i].active && ctx->maps[i].iova == iova && ctx->maps[i].bytes == sz) {
            ctx->maps[i].active = false;
            if (ctx->active_mappings > 0u) ctx->active_mappings -= 1u;
            return TB376FC_VPU_OK;
        }
    }
    return TB376FC_VPU_ERR_BOUNDS;
}

int tb376fc_iris_vpu_smmu_check_faults_ro(
    const Tb376fcVpuMmioOps *ops,
    uint32_t bank,
    uint32_t *out_sgfsr,
    uint32_t *out_cb_fsr) {
    if (!ops || !out_sgfsr || !out_cb_fsr || bank >= 128u) return TB376FC_VPU_ERR_ARG;
    uint32_t sgfsr = 0u, fsr = 0u;
    int rc = safeRead32(ops, TB376FC_VPU_SMMU_APPS_BASE + 0x0048ull, &sgfsr);
    if (rc != TB376FC_VPU_OK) return rc;
    const uint64_t cbBase = TB376FC_VPU_SMMU_APPS_BASE + 0x80000ull + (static_cast<uint64_t>(bank) << 12);
    rc = safeRead32(ops, cbBase + 0x0058ull, &fsr);
    if (rc != TB376FC_VPU_OK) return rc;
    *out_sgfsr = sgfsr;
    *out_cb_fsr = fsr;
    return TB376FC_VPU_OK;
}

}  // extern "C"
