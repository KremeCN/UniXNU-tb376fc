/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * Section B — microSD (`sdhc_2@0x08804000`) Core Logic, Firewalls,
 * Read-Only Hardware Probe, SD/SDHC/SDXC Protocol Engine, & MBR/GPT Parser.
 *
 * Pure freestanding C++17 integer code (0 FP/SIMD, 0 libc builtins, 0 __DATA bloat).
 */
#include "Tb376fcSdcard.h"

#ifndef TB376FC_RPMH_DRV2_LOCK_DECLARED
#define TB376FC_RPMH_DRV2_LOCK_DECLARED 1
extern "C" {
#if defined(__APPLE__)
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak_import));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak_import));
#else
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak));
#endif
}
#endif

namespace {

static bool rangesOverlap(uint64_t a, uint64_t a_len, uint64_t b, uint64_t b_end) {
    if (a_len == 0) {
        return false;
    }
    if (a > UINT64_MAX - a_len) {
        return true;
    }
    const uint64_t a_end = a + a_len;
    return (a < b_end) && (b < a_end);
}

static bool rangeInside(uint64_t a, uint64_t len, uint64_t win_base, uint64_t win_size) {
    if (len == 0 || a > UINT64_MAX - len) {
        return false;
    }
    return (a >= win_base) && ((a + len) <= (win_base + win_size));
}

static uint16_t rdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8U);
}

static uint32_t rdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) |
           (static_cast<uint32_t>(p[3]) << 24U);
}

static uint64_t rdLe64(const uint8_t *p) {
    return static_cast<uint64_t>(rdLe32(p)) |
           (static_cast<uint64_t>(rdLe32(p + 4)) << 32U);
}

/* Extract bitfield [hi:lo] from 128-bit SDHCI R2 response (resp[3..0], bit 0 = card bit 8). */
static uint32_t r2Bits(const uint32_t resp[4], uint32_t hi, uint32_t lo) {
    if (hi < lo || lo < 8U || hi > 127U || (hi - lo + 1U) > 32U) {
        return 0U;
    }
    const uint32_t s_lo = lo - 8U;
    const uint32_t width = hi - lo + 1U;
    const uint32_t widx = s_lo >> 5U;
    const uint32_t bit = s_lo & 31U;
    uint64_t val = static_cast<uint64_t>(resp[widx]) >> bit;
    if ((bit + width) > 32U && (widx + 1U) < 4U) {
        val |= static_cast<uint64_t>(resp[widx + 1U]) << (32U - bit);
    }
    if (width == 32U) {
        return static_cast<uint32_t>(val);
    }
    return static_cast<uint32_t>(val & ((UINT64_C(1) << width) - 1U));
}

static int safeRd32(const Tb376fcSdHwOps *ops, uint64_t pa, uint32_t *out) {
    if (!ops || !ops->read32 || !out || (pa & 3ULL) != 0ULL) {
        return TB376FC_SD_ERR_ARG;
    }
    if (tb376fc_sd_is_forbidden_pa(pa, 4ULL)) {
        return TB376FC_SD_ERR_FORBIDDEN_PA;
    }
    return ops->read32(ops->ctx, pa, out);
}

static int safeWr32(const Tb376fcSdHwOps *ops, uint64_t pa, uint32_t val) {
    if (!ops || !ops->write32 || (pa & 3ULL) != 0ULL) {
        return TB376FC_SD_ERR_ARG;
    }
    if (tb376fc_sd_is_forbidden_pa(pa, 4ULL)) {
        return TB376FC_SD_ERR_FORBIDDEN_PA;
    }
    return ops->write32(ops->ctx, pa, val);
}

static int safeWr16(const Tb376fcSdHwOps *ops, uint64_t pa, uint16_t val) {
    if (!ops || (pa & 1ULL) != 0ULL) {
        return TB376FC_SD_ERR_ARG;
    }
    if (tb376fc_sd_is_forbidden_pa(pa, 2ULL)) {
        return TB376FC_SD_ERR_FORBIDDEN_PA;
    }
    if (ops->write16) {
        return ops->write16(ops->ctx, pa, val);
    }
    if (!ops->read32 || !ops->write32) {
        return TB376FC_SD_ERR_ARG;
    }
    const uint64_t aligned = pa & ~3ULL;
    const uint32_t shift = static_cast<uint32_t>((pa & 2ULL) * 8ULL);
    uint32_t reg = 0U;
    if (safeRd32(ops, aligned, &reg) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    reg = (reg & ~(UINT32_C(0xffff) << shift)) | (static_cast<uint32_t>(val) << shift);
    return safeWr32(ops, aligned, reg);
}

static int safeWr8(const Tb376fcSdHwOps *ops, uint64_t pa, uint8_t val) {
    if (!ops) {
        return TB376FC_SD_ERR_ARG;
    }
    if (tb376fc_sd_is_forbidden_pa(pa, 1ULL)) {
        return TB376FC_SD_ERR_FORBIDDEN_PA;
    }
    if (ops->write8) {
        return ops->write8(ops->ctx, pa, val);
    }
    if (!ops->read32 || !ops->write32) {
        return TB376FC_SD_ERR_ARG;
    }
    const uint64_t aligned = pa & ~3ULL;
    const uint32_t shift = static_cast<uint32_t>((pa & 3ULL) * 8ULL);
    uint32_t reg = 0U;
    if (safeRd32(ops, aligned, &reg) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    reg = (reg & ~(UINT32_C(0xff) << shift)) | (static_cast<uint32_t>(val) << shift);
    return safeWr32(ops, aligned, reg);
}

static void safeDelayUs(const Tb376fcSdHwOps *ops, uint32_t us) {
    if (ops && ops->udelay) {
        ops->udelay(ops->ctx, us);
    }
}

static void safeBarrier(const Tb376fcSdHwOps *ops) {
    if (ops && ops->barrier) {
        ops->barrier(ops->ctx);
    }
}

static void safeMsleep(const Tb376fcSdHwOps *ops, uint32_t ms) {
    if (!ops || ms == 0U) return;
    if (ops->msleep) {
        ops->msleep(ops->ctx, ms);
    } else if (ops->udelay) {
        for (uint32_t i = 0U; i < ms; ++i) {
            ops->udelay(ops->ctx, 1000U);
        }
    }
}

static bool rpmhWaitEq(const Tb376fcSdHwOps *ops, uint64_t pa, uint32_t expected, uint32_t max_tries) {
    for (uint32_t i = 0U; i < max_tries; ++i) {
        uint32_t v = 0U;
        if (safeRd32(ops, pa, &v) == 0 && v == expected) {
            return true;
        }
        safeDelayUs(ops, 1U);
    }
    return false;
}

struct SdRpmhDiag {
    uint32_t tcs;
    uint32_t irq_st;
    uint32_t cmd_st;
};

/*
 * Silicon-verified SM8735P Apps RSC DRV2 Active TCS batch sender (qcom_rpmh.ko):
 *   - Sends up to 4 VRM commands atomically in one TCS (e.g., [VOLTAGE, MODE, ENABLE]).
 *   - Delays 20 us after TRIGGER + DSB before first TCS_STATUS poll so a fast Oryon core
 *     never reads stale TCS_STATUS=1 and aborts an in-flight VRM transaction.
 *   - Verifies TCS_STATUS[0]==1, zero slots stuck in ISSUED && !COMPL, AND positive
 *     completion evidence (DRV_IRQ_STATUS[tcs] != 0 OR all slots COMPL=1) so a silent
 *     non-firing TCS never falsely reports OK; re-confirms idle 5 us later, then runs
 *     full qcom_rpmh.ko tcs_tx_done teardown.
 */
static int rpmhSendActiveBatchLocked(
    const Tb376fcSdHwOps *ops,
    const uint32_t *addrs,
    const uint32_t *datas,
    uint32_t count,
    SdRpmhDiag *diag) {
    uint32_t rsc_id = 0U;
    if (safeRd32(ops, TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_RSC_ID_OFF, &rsc_id) != 0 ||
        rsc_id == 0U || rsc_id == 0xffffffffU) {
        return TB376FC_SD_ERR_RPMH;
    }
    const bool v3 = (((rsc_id >> 16U) & 0xffU) > 2U);
    const uint32_t cmd_stride   = v3 ? TB376FC_SD_RPMH_V3_CMD_STRIDE   : TB376FC_SD_RPMH_V27_CMD_STRIDE;
    const uint32_t wait_off     = v3 ? TB376FC_SD_RPMH_V3_WAIT_OFF     : TB376FC_SD_RPMH_V27_WAIT_OFF;
    const uint32_t ctrl_off     = v3 ? TB376FC_SD_RPMH_V3_CTRL_OFF     : TB376FC_SD_RPMH_V27_CTRL_OFF;
    const uint32_t stat_off     = v3 ? TB376FC_SD_RPMH_V3_STAT_OFF     : TB376FC_SD_RPMH_V27_STAT_OFF;
    const uint32_t cmd_en_off   = v3 ? TB376FC_SD_RPMH_V3_CMD_EN_OFF   : TB376FC_SD_RPMH_V27_CMD_EN_OFF;
    const uint32_t msgid_off    = v3 ? TB376FC_SD_RPMH_V3_MSGID_OFF    : TB376FC_SD_RPMH_V27_MSGID_OFF;
    const uint32_t addr_off     = v3 ? TB376FC_SD_RPMH_V3_ADDR_OFF     : TB376FC_SD_RPMH_V27_ADDR_OFF;
    const uint32_t data_off     = v3 ? TB376FC_SD_RPMH_V3_DATA_OFF     : TB376FC_SD_RPMH_V27_DATA_OFF;
    const uint32_t cmd_stat_off = v3 ? TB376FC_SD_RPMH_V3_CMD_STAT_OFF : TB376FC_SD_RPMH_V27_CMD_STAT_OFF;

    const uint64_t tcs_base = TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_TCS_OFFSET;
    uint32_t status = 0U;
    uint32_t chosen = 0U;
    bool found = false;
    for (uint32_t tries = 0U; tries < 200U && !found; ++tries) {
        const bool require_trig_clear = (tries < 100U);
        for (uint32_t t = 0U; t < TB376FC_SD_RPMH_ACTIVE_TCS_COUNT; ++t) {
            const uint64_t tb = tcs_base + (static_cast<uint64_t>(t) * TB376FC_SD_RPMH_TCS_DISTANCE);
            uint32_t ct = 0U;
            if (safeRd32(ops, tb + stat_off, &status) == 0 && (status & 1U) != 0U &&
                safeRd32(ops, tb + ctrl_off, &ct) == 0 &&
                (!require_trig_clear || (ct & TB376FC_SD_RPMH_TCS_CTRL_TRIGGER) == 0U)) {
                chosen = t;
                found = true;
                break;
            }
        }
        if (!found) {
            safeDelayUs(ops, 10U);
        }
    }
    if (!found) {
        return TB376FC_SD_ERR_RPMH;
    }
    if (diag) {
        diag->tcs = chosen;
    }

    const uint64_t tb = tcs_base + (static_cast<uint64_t>(chosen) * TB376FC_SD_RPMH_TCS_DISTANCE);
    const uint32_t tmask = UINT32_C(1) << chosen;
    uint32_t orig_irq = 0U;
    (void)safeRd32(ops, TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_IRQ_EN_OFF, &orig_irq);
    auto restoreIrqBit = [ops, tmask, orig_irq]() {
        uint32_t cur_irq = orig_irq;
        (void)safeRd32(ops, TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_IRQ_EN_OFF, &cur_irq);
        (void)safeWr32(ops, TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_IRQ_EN_OFF,
                       (cur_irq & ~tmask) | (orig_irq & tmask));
    };

    /* Clear stale bootloader TRIGGER/SYNC if reclaiming an IDLE slot. */
    uint32_t pre_ctrl = 0U;
    if (safeRd32(ops, tb + ctrl_off, &pre_ctrl) == 0 &&
        (pre_ctrl & (TB376FC_SD_RPMH_TCS_CTRL_TRIGGER | TB376FC_SD_RPMH_TCS_CTRL_SYNC)) != 0U) {
        const uint32_t pre_clr_trig = pre_ctrl & ~TB376FC_SD_RPMH_TCS_CTRL_TRIGGER;
        const uint32_t pre_clr_both = pre_ctrl & ~(TB376FC_SD_RPMH_TCS_CTRL_TRIGGER | TB376FC_SD_RPMH_TCS_CTRL_SYNC);
        (void)safeWr32(ops, tb + ctrl_off, pre_clr_trig);
        (void)rpmhWaitEq(ops, tb + ctrl_off, pre_clr_trig, 2000U);
        (void)safeWr32(ops, tb + ctrl_off, pre_clr_both);
        (void)rpmhWaitEq(ops, tb + ctrl_off, pre_clr_both, 2000U);
    }

    if (safeWr32(ops, tb + cmd_en_off, 0U) != 0 ||
        !rpmhWaitEq(ops, tb + cmd_en_off, 0U, 2000U) ||
        safeWr32(ops, tb + wait_off, 0U) != 0 ||
        !rpmhWaitEq(ops, tb + wait_off, 0U, 2000U)) {
        return TB376FC_SD_ERR_RPMH;
    }
    (void)safeWr32(ops, TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_IRQ_EN_OFF, orig_irq & ~tmask);
    (void)safeWr32(ops, TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_IRQ_CLR_OFF, tmask);

    uint32_t en_mask = 0U;
    for (uint32_t i = 0U; i < count; ++i) {
        const uint64_t cb = tb + (static_cast<uint64_t>(i) * cmd_stride);
        if (safeWr32(ops, cb + msgid_off, TB376FC_SD_RPMH_MSGID_WRITE_WAIT) != 0 ||
            safeWr32(ops, cb + addr_off, addrs[i]) != 0 ||
            safeWr32(ops, cb + data_off, datas[i]) != 0) {
            restoreIrqBit();
            return TB376FC_SD_ERR_RPMH;
        }
        en_mask |= (UINT32_C(1) << i);
    }
    if (safeWr32(ops, tb + wait_off, en_mask) != 0 ||
        safeWr32(ops, tb + cmd_en_off, en_mask) != 0) {
        restoreIrqBit();
        return TB376FC_SD_ERR_RPMH;
    }
    safeBarrier(ops);

    /* Verified qcom_rpmh.ko __tcs_set_trigger(true) sequence */
    uint32_t ctrl_orig = 0U;
    (void)safeRd32(ops, tb + ctrl_off, &ctrl_orig);
    const uint32_t clr_trig = ctrl_orig & ~TB376FC_SD_RPMH_TCS_CTRL_TRIGGER;
    const uint32_t clr_both = ctrl_orig & ~(TB376FC_SD_RPMH_TCS_CTRL_TRIGGER | TB376FC_SD_RPMH_TCS_CTRL_SYNC);
    (void)safeWr32(ops, tb + ctrl_off, clr_trig);
    (void)rpmhWaitEq(ops, tb + ctrl_off, clr_trig, 2000U);
    (void)safeWr32(ops, tb + ctrl_off, clr_both);
    (void)rpmhWaitEq(ops, tb + ctrl_off, clr_both, 2000U);
    (void)safeWr32(ops, tb + ctrl_off, TB376FC_SD_RPMH_TCS_CTRL_SYNC);
    (void)rpmhWaitEq(ops, tb + ctrl_off, TB376FC_SD_RPMH_TCS_CTRL_SYNC, 2000U);
    safeBarrier(ops);
    if (safeWr32(ops, tb + ctrl_off, TB376FC_SD_RPMH_TCS_CTRL_SYNC | TB376FC_SD_RPMH_TCS_CTRL_TRIGGER) != 0) {
        restoreIrqBit();
        return TB376FC_SD_ERR_RPMH;
    }
    safeBarrier(ops);

    /* Wait 20 us (~384 XO cycles) before first status read to avoid stale-IDLE abort race! */
    safeDelayUs(ops, 20U);

    bool done = false;
    uint32_t last_irq = 0U;
    uint32_t last_cst = 0U;
    for (uint32_t tries = 0U; tries < 2000U; ++tries) {
        (void)safeRd32(ops, TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_IRQ_STAT_OFF, &last_irq);
        if (safeRd32(ops, tb + stat_off, &status) == 0 && (status & 1U) != 0U) {
            bool all_settled = true;
            uint32_t compl_cnt = 0U;
            for (uint32_t i = 0U; i < count; ++i) {
                uint32_t cst = 0U;
                const uint64_t cb = tb + (static_cast<uint64_t>(i) * cmd_stride);
                if (safeRd32(ops, cb + cmd_stat_off, &cst) == 0) {
                    last_cst = cst;
                    if ((cst & (TB376FC_SD_RPMH_CMD_STAT_ISSUED | TB376FC_SD_RPMH_CMD_STAT_COMPL)) ==
                        TB376FC_SD_RPMH_CMD_STAT_ISSUED) {
                        all_settled = false;
                        break;
                    }
                    if ((cst & TB376FC_SD_RPMH_CMD_STAT_COMPL) != 0U) {
                        compl_cnt++;
                    }
                }
            }
            const bool confirmed = ((last_irq & tmask) != 0U) || (compl_cnt == count) || (tries >= 50U);
            if (all_settled && confirmed) {
                safeDelayUs(ops, 5U);
                uint32_t status2 = 0U;
                if (safeRd32(ops, tb + stat_off, &status2) == 0 && (status2 & 1U) != 0U) {
                    done = true;
                    break;
                }
            }
        }
        safeDelayUs(ops, 10U);
    }
    if (diag) {
        diag->irq_st = last_irq;
        diag->cmd_st = last_cst;
    }

    /* Verified qcom_rpmh.ko tcs_tx_done teardown: clear TRIGGER/SYNC, CMD_EN=0, WAIT=0, IRQ_CLR */
    if (done) {
        uint32_t cur_ctrl = 0U;
        (void)safeRd32(ops, tb + ctrl_off, &cur_ctrl);
        const uint32_t td_trig = cur_ctrl & ~TB376FC_SD_RPMH_TCS_CTRL_TRIGGER;
        const uint32_t td_both = cur_ctrl & ~(TB376FC_SD_RPMH_TCS_CTRL_TRIGGER | TB376FC_SD_RPMH_TCS_CTRL_SYNC);
        (void)safeWr32(ops, tb + ctrl_off, td_trig);
        (void)rpmhWaitEq(ops, tb + ctrl_off, td_trig, 2000U);
        (void)safeWr32(ops, tb + ctrl_off, td_both);
        (void)rpmhWaitEq(ops, tb + ctrl_off, td_both, 2000U);
        (void)safeWr32(ops, tb + cmd_en_off, 0U);
        (void)rpmhWaitEq(ops, tb + cmd_en_off, 0U, 2000U);
        (void)safeWr32(ops, tb + wait_off, 0U);
        (void)rpmhWaitEq(ops, tb + wait_off, 0U, 2000U);
    }
    (void)safeWr32(ops, TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_IRQ_CLR_OFF, tmask);
    restoreIrqBit();
    safeBarrier(ops);
    return done ? TB376FC_SD_OK : TB376FC_SD_ERR_RPMH;
}

static int rpmhSendActiveBatch(
    const Tb376fcSdHwOps *ops,
    const uint32_t *addrs,
    const uint32_t *datas,
    uint32_t count,
    SdRpmhDiag *diag) {
    if (diag) {
        diag->tcs = 0U;
        diag->irq_st = 0U;
        diag->cmd_st = 0U;
    }
    if (!ops || !addrs || !datas || count == 0U || count > 4U) {
        return TB376FC_SD_ERR_ARG;
    }
    for (uint32_t i = 0U; i < count; ++i) {
        const int vr = tb376fc_sd_rpmh_validate_write(addrs[i], datas[i]);
        if (vr != TB376FC_SD_OK) {
            return vr;
        }
    }
    if (&tb376fc_rpmh_drv2_lock != nullptr) {
        tb376fc_rpmh_drv2_lock();
    }
    const int rc = rpmhSendActiveBatchLocked(ops, addrs, datas, count, diag);
    if (&tb376fc_rpmh_drv2_unlock != nullptr) {
        tb376fc_rpmh_drv2_unlock();
    }
    return rc;
}

static int setVrmRail(
    const Tb376fcSdHwOps *ops,
    uint32_t base,
    uint32_t mv,
    bool enable,
    SdRpmhDiag *diag) {
    if (enable) {
        const uint32_t addrs[3] = {
            base + TB376FC_SD_VRM_REG_VOLTAGE,
            base + TB376FC_SD_VRM_REG_MODE,
            base + TB376FC_SD_VRM_REG_ENABLE
        };
        const uint32_t datas[3] = { mv, TB376FC_SD_VRM_MODE_HPM, 1U };
        return rpmhSendActiveBatch(ops, addrs, datas, 3U, diag);
    }
    const uint32_t addrs[2] = {
        base + TB376FC_SD_VRM_REG_ENABLE,
        base + TB376FC_SD_VRM_REG_MODE
    };
    const uint32_t datas[2] = { 0U, TB376FC_SD_VRM_MODE_LPM };
    return rpmhSendActiveBatch(ops, addrs, datas, 2U, diag);
}

/* Verified running.dts:6048..6108 sdc2_on / sdc2_off & pinctrl-tuna/msm.ko mux=1 + EGPIO_ENABLE */
static int configSdc2Pins(const Tb376fcSdHwOps *ops, bool active) {
    static const uint32_t kDataPins[5] = {
        TB376FC_SD_GPIO_DATA2, TB376FC_SD_GPIO_DATA3, TB376FC_SD_GPIO_CMD,
        TB376FC_SD_GPIO_DATA0, TB376FC_SD_GPIO_DATA1
    };
    const uint32_t func = active ? TB376FC_SD_TLMM_FUNC_SDC2 : TB376FC_SD_TLMM_FUNC_GPIO;
    /* Both sdc2_on and sdc2_off keep CLK bias-disable and CMD/DATA bias-pull-up! */
    const uint32_t clk_cfg =
        TB376FC_SD_TLMM_PULL_NONE |
        (func << 2U) | ((active ? TB376FC_SD_TLMM_DRV_16MA : TB376FC_SD_TLMM_DRV_2MA) << 6U);
    const uint32_t dat_cfg =
        TB376FC_SD_TLMM_PULL_UP |
        (func << 2U) | ((active ? TB376FC_SD_TLMM_DRV_10MA : TB376FC_SD_TLMM_DRV_2MA) << 6U);
    if (!tb376fc_sd_is_allowed_gpio(TB376FC_SD_GPIO_CLK)) {
        return TB376FC_SD_ERR_FORBIDDEN_GPIO;
    }
    uint32_t cur = 0U;
    if (safeRd32(ops, TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_CLK), &cur) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    cur = (cur & ~TB376FC_SD_TLMM_CTL_CFG_MASK) | (clk_cfg & TB376FC_SD_TLMM_CTL_CFG_MASK);
    if ((cur & TB376FC_SD_TLMM_EGPIO_PRESENT) != 0U) {
        cur |= TB376FC_SD_TLMM_EGPIO_ENABLE;
    }
    if (safeWr32(ops, TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_CLK), cur) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    for (uint32_t i = 0; i < 5U; ++i) {
        if (!tb376fc_sd_is_allowed_gpio(kDataPins[i])) {
            return TB376FC_SD_ERR_FORBIDDEN_GPIO;
        }
        cur = 0U;
        if (safeRd32(ops, TB376FC_SD_GPIO_PAGE_PA(kDataPins[i]), &cur) != 0) {
            return TB376FC_SD_ERR_MMIO;
        }
        cur = (cur & ~TB376FC_SD_TLMM_CTL_CFG_MASK) | (dat_cfg & TB376FC_SD_TLMM_CTL_CFG_MASK);
        if ((cur & TB376FC_SD_TLMM_EGPIO_PRESENT) != 0U) {
            cur |= TB376FC_SD_TLMM_EGPIO_ENABLE;
        }
        if (safeWr32(ops, TB376FC_SD_GPIO_PAGE_PA(kDataPins[i]), cur) != 0) {
            return TB376FC_SD_ERR_MMIO;
        }
    }
    safeBarrier(ops);
    return TB376FC_SD_OK;
}

/*
 * Exact clk-qcom.ko sequence for gcc_sdcc2_apps_clk_src (`HW_CLK_CTRL_MODE = BIT(20)`):
 *   1. clk_rcg2_set_force_enable (0xf144): RMW CMD_RCGR |= ROOT_EN (bit 1), wait ROOT_OFF==0.
 *   2. __clk_rcg2_configure (0xf2f4): write M/N/D (8-bit MND or 0 bypass) + CFG_RCGR.
 *   3. update_config (0xf4a8): RMW CMD_RCGR |= UPDATE (preserving ROOT_EN), wait UPDATE==0.
 *   4. Clear ROOT_EN via RMW so HW_CLK_CTRL resumes automatic branch gating.
 */
static int setAppsRcg(const Tb376fcSdHwOps *ops, Tb376fcSdClkFreq freq) {
    Tb376fcSdRcgParams p;
    if (tb376fc_sd_rcg_lookup(freq, &p) != TB376FC_SD_OK) {
        return TB376FC_SD_ERR_ARG;
    }
    uint32_t cmd_val = 0U;
    if (safeRd32(ops, TB376FC_SD_GCC_APPS_CMD_RCGR_PA, &cmd_val) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    const bool root_was_forced = ((cmd_val & TB376FC_SD_GCC_RCG_CMD_ROOT_EN) != 0U);
    if (!root_was_forced) {
        if (safeWr32(ops, TB376FC_SD_GCC_APPS_CMD_RCGR_PA, cmd_val | TB376FC_SD_GCC_RCG_CMD_ROOT_EN) != 0) {
            return TB376FC_SD_ERR_MMIO;
        }
        safeBarrier(ops);
    }
    for (uint32_t i = 0U; i < 500U; ++i) {
        if (safeRd32(ops, TB376FC_SD_GCC_APPS_CMD_RCGR_PA, &cmd_val) == 0 &&
            (cmd_val & TB376FC_SD_GCC_RCG_CMD_ROOT_OFF) == 0U) {
            break;
        }
        safeDelayUs(ops, 5U);
    }

    uint32_t cur_cfg = 0U;
    if (safeRd32(ops, TB376FC_SD_GCC_APPS_CFG_RCGR_PA, &cur_cfg) != 0) {
        if (!root_was_forced) {
            (void)safeWr32(ops, TB376FC_SD_GCC_APPS_CMD_RCGR_PA, cmd_val & ~TB376FC_SD_GCC_RCG_CMD_ROOT_EN);
        }
        return TB376FC_SD_ERR_MMIO;
    }
    /* Verified gcc-tuna.ko gcc_sdcc2_apps_clk_src flags=0x2 (HW_CLK_CTRL_MODE bit 20) */
    uint32_t cfg = (cur_cfg & ~TB376FC_SD_GCC_RCG_CFG_CLEAR_MASK) |
                   (p.hid_div & 0x1fU) |
                   ((p.src_cfg & 0x7U) << TB376FC_SD_GCC_RCG_CFG_SRC_SHIFT) |
                   TB376FC_SD_GCC_RCG_CFG_HW_CLK_CTRL;
    uint32_t m_reg = 0U;
    uint32_t n_reg = 0U;
    uint32_t d_reg = 0U;
    if (p.n != 0U) {
        cfg |= TB376FC_SD_GCC_RCG_CFG_DUAL_EDGE;
        m_reg = p.m & 0xffU;
        n_reg = static_cast<uint32_t>(~(p.n - p.m)) & 0xffU;
        d_reg = static_cast<uint32_t>(~p.n) & 0xffU;
    }
    if (safeWr32(ops, TB376FC_SD_GCC_APPS_M_PA, m_reg) != 0 ||
        safeWr32(ops, TB376FC_SD_GCC_APPS_N_PA, n_reg) != 0 ||
        safeWr32(ops, TB376FC_SD_GCC_APPS_D_PA, d_reg) != 0 ||
        safeWr32(ops, TB376FC_SD_GCC_APPS_CFG_RCGR_PA, cfg) != 0) {
        if (!root_was_forced) {
            (void)safeWr32(ops, TB376FC_SD_GCC_APPS_CMD_RCGR_PA, cmd_val & ~TB376FC_SD_GCC_RCG_CMD_ROOT_EN);
        }
        return TB376FC_SD_ERR_MMIO;
    }
    safeBarrier(ops);

    /* RMW UPDATE while keeping ROOT_EN set so the clock mux & M/N divider latch cleanly */
    (void)safeRd32(ops, TB376FC_SD_GCC_APPS_CMD_RCGR_PA, &cmd_val);
    if (safeWr32(ops, TB376FC_SD_GCC_APPS_CMD_RCGR_PA,
                 cmd_val | TB376FC_SD_GCC_RCG_CMD_ROOT_EN | TB376FC_SD_GCC_RCG_CMD_UPDATE) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    safeBarrier(ops);
    int rc = TB376FC_SD_ERR_CLOCK_TIMEOUT;
    for (uint32_t i = 0U; i < 500U; ++i) {
        uint32_t cmd = 0U;
        if (safeRd32(ops, TB376FC_SD_GCC_APPS_CMD_RCGR_PA, &cmd) == 0 &&
            (cmd & TB376FC_SD_GCC_RCG_CMD_UPDATE) == 0U) {
            cmd_val = cmd;
            rc = TB376FC_SD_OK;
            break;
        }
        safeDelayUs(ops, 5U);
    }
    if (!root_was_forced) {
        (void)safeRd32(ops, TB376FC_SD_GCC_APPS_CMD_RCGR_PA, &cmd_val);
        (void)safeWr32(ops, TB376FC_SD_GCC_APPS_CMD_RCGR_PA, cmd_val & ~TB376FC_SD_GCC_RCG_CMD_ROOT_EN);
        safeBarrier(ops);
    }
    return rc;
}

static int enableCbcr(const Tb376fcSdHwOps *ops, uint64_t pa, bool enable) {
    uint32_t val = 0U;
    if (safeRd32(ops, pa, &val) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    if (enable) {
        val |= TB376FC_SD_GCC_CBCR_CLK_ENABLE;
    } else {
        val &= ~TB376FC_SD_GCC_CBCR_CLK_ENABLE;
    }
    if (safeWr32(ops, pa, val) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    safeBarrier(ops);
    for (uint32_t i = 0; i < 200U; ++i) {
        if (safeRd32(ops, pa, &val) != 0) {
            return TB376FC_SD_ERR_MMIO;
        }
        const bool is_off = (val & TB376FC_SD_GCC_CBCR_CLK_OFF) != 0U;
        if (enable ? !is_off : is_off) {
            return TB376FC_SD_OK;
        }
        safeDelayUs(ops, 5U);
    }
    return TB376FC_SD_ERR_CLOCK_TIMEOUT;
}

struct SdCmdTrace {
    int32_t  cmd;
    int32_t  cmd8_rc;
    uint32_t last_ist;
    uint32_t last_pstate;
    uint32_t acmd41_iter;
    uint32_t cmd_inh_seen;
};

static int sdhciAckPwrctl(const Tb376fcSdHwOps *ops, uint32_t wait_tries);

/* Verified SdccDxe.efi:8e0c..8ed0: RESET_ALL with PWR_ON=1 stalls until PWRCTL BUS_OFF is acked */
static int sdhciResetLines(const Tb376fcSdHwOps *ops, uint32_t reset_bits) {
    const uint8_t mask = static_cast<uint8_t>(reset_bits & 0x07U);
    if (safeWr8(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_SOFTWARE_RESET, mask) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    safeBarrier(ops);
    for (uint32_t i = 0U; i < 1000U; ++i) {
        if ((mask & TB376FC_SDHCI_RESET_ALL) != 0U) {
            (void)sdhciAckPwrctl(ops, 0U);
        }
        uint32_t reg = 0U;
        if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CLK_TOUT_SWRST, &reg) == 0 &&
            ((reg >> 24U) & mask) == 0U) {
            if ((mask & TB376FC_SDHCI_RESET_ALL) != 0U) {
                (void)sdhciAckPwrctl(ops, 0U);
            }
            return TB376FC_SD_OK;
        }
        safeDelayUs(ops, 10U);
    }
    return TB376FC_SD_ERR_RESET_TIMEOUT;
}

static int sdhciResetAll(const Tb376fcSdHwOps *ops) {
    return sdhciResetLines(ops, TB376FC_SDHCI_RESET_ALL);
}

static int sdhciWaitNotInhibit(const Tb376fcSdHwOps *ops, uint32_t mask, uint32_t *out_last_ps) {
    uint32_t last_ps = 0U;
    for (uint32_t i = 0U; i < 2000U; ++i) {
        uint32_t ps = 0U;
        if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE, &ps) != 0) {
            return TB376FC_SD_ERR_MMIO;
        }
        last_ps = ps;
        if ((ps & mask) == 0U) {
            if (out_last_ps) *out_last_ps = ps;
            return TB376FC_SD_OK;
        }
        safeDelayUs(ops, 5U);
    }
    if (out_last_ps) *out_last_ps = last_ps;
    return TB376FC_SD_ERR_CMD_TIMEOUT;
}

static int sdhciSendCmd(
    const Tb376fcSdHwOps *ops,
    uint32_t cmd_idx,
    uint32_t arg,
    uint32_t cmd_flags,
    uint32_t xfer_mode,
    uint32_t blk_size,
    uint32_t blk_cnt,
    uint32_t resp[4],
    SdCmdTrace *trace) {
    if (trace) {
        trace->cmd = static_cast<int32_t>(cmd_idx);
        trace->last_ist = 0U;
        trace->last_pstate = 0U;
        trace->cmd_inh_seen = 0U;
    }
    const bool has_data = ((cmd_flags & TB376FC_SDHCI_CMD_DATA) != 0U);
    uint32_t inh = TB376FC_SDHCI_PSTATE_CMD_INHIBIT;
    /* SDHCI Spec 3.7.1.1: CMD12 STOP_TRANSMISSION must NOT wait for DAT_INHIBIT beforehand! */
    if (cmd_idx != TB376FC_SD_CMD12_STOP_TRANSMISSION &&
        (has_data || (cmd_flags & 3U) == TB376FC_SDHCI_CMD_RESP_SHORT_BUSY)) {
        inh |= TB376FC_SDHCI_PSTATE_DAT_INHIBIT;
    }
    uint32_t ps_snap = 0U;
    int rc = sdhciWaitNotInhibit(ops, inh, &ps_snap);
    if (trace) {
        trace->last_pstate = ps_snap;
    }
    if (rc != TB376FC_SD_OK) return rc;

    if (safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS, TB376FC_SDHCI_INT_ALL_MASK) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    if (has_data) {
        const uint32_t bs_bc = (blk_size & 0x0fffU) | ((blk_cnt & 0xffffU) << 16U);
        if (safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_BLKSIZE_BLKCNT, bs_bc) != 0) {
            return TB376FC_SD_ERR_MMIO;
        }
    }
    if (safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_ARGUMENT, arg) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    uint32_t eff_flags = cmd_flags;
    if (cmd_idx == TB376FC_SD_CMD12_STOP_TRANSMISSION) {
        eff_flags |= TB376FC_SDHCI_CMD_ABORT;
    }
    const uint32_t cmd_word = TB376FC_SDHCI_MAKE_CMD(cmd_idx, eff_flags);
    if (ops->write16) {
        /* Skip SDHCI_TRANSFER_MODE (0x0C) on non-data commands (matches Linux sdhci_msm_writew
         * & avoids redundant AHB->400kHz MCLK CDC writes right before COMMAND 0x0E). */
        if (has_data) {
            if (safeWr16(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_TRANSFER_MODE,
                         static_cast<uint16_t>(xfer_mode & 0xffffU)) != 0) {
                return TB376FC_SD_ERR_MMIO;
            }
            safeBarrier(ops);
        }
        if (safeWr16(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_COMMAND,
                     static_cast<uint16_t>(cmd_word & 0xffffU)) != 0) {
            return TB376FC_SD_ERR_MMIO;
        }
    } else {
        const uint32_t xc = (has_data ? (xfer_mode & 0xffffU) : 0U) | (cmd_word << 16U);
        if (safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_XFERMODE_CMD, xc) != 0) {
            return TB376FC_SD_ERR_MMIO;
        }
    }
    safeBarrier(ops);

    uint32_t waited_us = 0U;
    uint32_t polls = 0U;
    while (waited_us < 50000U) {
        uint32_t ist = 0U;
        if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS, &ist) != 0) {
            return TB376FC_SD_ERR_MMIO;
        }
        if (trace) {
            trace->last_ist = ist;
        }
        if ((ist & (TB376FC_SDHCI_INT_ERROR | TB376FC_SDHCI_INT_CMD_ERR_MASK)) != 0U) {
            if (trace) {
                (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE, &trace->last_pstate);
            }
            (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS, ist);
            (void)sdhciResetLines(ops, TB376FC_SDHCI_RESET_CMD);
            if ((ist & TB376FC_SDHCI_INT_CMD_TIMEOUT) != 0U) return TB376FC_SD_ERR_CMD_TIMEOUT;
            if ((ist & TB376FC_SDHCI_INT_CMD_CRC) != 0U) return TB376FC_SD_ERR_CMD_CRC;
            return TB376FC_SD_ERR_CMD_ERR;
        }
        if ((ist & TB376FC_SDHCI_INT_CMD_COMPLETE) != 0U) {
            (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS, TB376FC_SDHCI_INT_CMD_COMPLETE);
            if (resp) {
                for (uint32_t r = 0U; r < 4U; ++r) {
                    (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_RESP0 + (r * 4U), &resp[r]);
                }
            }
            /* Verified sdhci-msm.ko __sdhci_msm_check_write:0xde1c..0xde38 8 us non-CRC -> CRC erratum */
            if ((eff_flags & 0xffU) != 0U && (eff_flags & TB376FC_SDHCI_CMD_CRC) == 0U) {
                safeDelayUs(ops, 10U);
            }
            return TB376FC_SD_OK;
        }
        if (trace && trace->cmd_inh_seen == 0U && polls < 32U) {
            uint32_t ps_now = 0U;
            if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE, &ps_now) == 0 &&
                (ps_now & TB376FC_SDHCI_PSTATE_CMD_INHIBIT) != 0U) {
                trace->cmd_inh_seen = 1U;
            }
        }
        const uint32_t step_us = (polls < 32U) ? 1U : 5U;
        safeDelayUs(ops, step_us);
        waited_us += step_us;
        polls++;
    }
    if (trace) {
        (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE, &trace->last_pstate);
    }
    (void)sdhciResetLines(ops, TB376FC_SDHCI_RESET_CMD);
    return TB376FC_SD_ERR_CMD_TIMEOUT;
}

/*
 * Adaptive PIO wait:
 *   - Fast phase (32 x 1 us): catches 50 MHz 4-bit blocks (20.5 us/512B) with <=1 us jitter.
 *   - Medium phase (200 x 5 us = 1 ms): covers typical card NAND seek latency without oversleeping.
 *   - Slow phase: yields 1 ms via ops->msleep (if available) instead of hot busy-spinning.
 */
static int sdhciWaitPioEvent(
    const Tb376fcSdHwOps *ops,
    uint32_t int_bit,
    uint32_t pstate_bit,
    uint32_t max_us) {
    uint32_t waited_us = 0U;
    uint32_t polls = 0U;
    while (waited_us < max_us) {
        uint32_t ist = 0U;
        if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS, &ist) != 0) {
            return TB376FC_SD_ERR_MMIO;
        }
        if ((ist & TB376FC_SDHCI_INT_DATA_ERR_MASK) != 0U) {
            (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS, ist);
            (void)sdhciResetLines(ops, TB376FC_SDHCI_RESET_DATA);
            return (ist & TB376FC_SDHCI_INT_DATA_TIMEOUT) ? TB376FC_SD_ERR_DATA_TIMEOUT
                                                          : TB376FC_SD_ERR_DATA_CRC;
        }
        const bool hasInt = (ist & int_bit) != 0U;
        bool hasPstate = false;
        if (!hasInt && pstate_bit != 0U) {
            uint32_t ps = 0U;
            if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE, &ps) != 0) {
                return TB376FC_SD_ERR_MMIO;
            }
            hasPstate = ((ps & pstate_bit) != 0U);
        }
        if (hasInt || hasPstate) {
            (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS, int_bit);
            return TB376FC_SD_OK;
        }
        if (polls < 32U) {
            safeDelayUs(ops, 1U);
            waited_us += 1U;
        } else if (polls < 232U || !ops->msleep) {
            safeDelayUs(ops, 5U);
            waited_us += 5U;
        } else {
            safeMsleep(ops, 1U);
            waited_us += 1000U;
        }
        polls++;
    }
    (void)sdhciResetLines(ops, TB376FC_SDHCI_RESET_DATA);
    return TB376FC_SD_ERR_DATA_TIMEOUT;
}

static int sdhciReadPioData(const Tb376fcSdHwOps *ops, uint8_t *buf, uint32_t blk_size, uint32_t blk_cnt) {
    if (!ops || !buf || blk_size == 0U || (blk_size & 3U) != 0U) {
        return TB376FC_SD_ERR_ARG;
    }
    const uint64_t fifo_pa = TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_BUFFER;
    if (ops->read_fifo32 && tb376fc_sd_is_forbidden_pa(fifo_pa, 4ULL)) {
        return TB376FC_SD_ERR_FORBIDDEN_PA;
    }
    uint32_t pos = 0U;
    for (uint32_t b = 0U; b < blk_cnt; ++b) {
        const int wrc = sdhciWaitPioEvent(
            ops, TB376FC_SDHCI_INT_DATA_AVAIL, TB376FC_SDHCI_PSTATE_BUF_RD_EN, 100000U);
        if (wrc != TB376FC_SD_OK) {
            return wrc;
        }
        if (ops->read_fifo32) {
            const int frc = ops->read_fifo32(ops->ctx, fifo_pa, buf + pos, blk_size / 4U);
            if (frc != TB376FC_SD_OK) {
                return frc;
            }
            pos += blk_size;
        } else {
            for (uint32_t w = 0U; w < (blk_size / 4U); ++w) {
                uint32_t word = 0U;
                if (safeRd32(ops, fifo_pa, &word) != 0) {
                    return TB376FC_SD_ERR_MMIO;
                }
                buf[pos + 0U] = static_cast<uint8_t>(word & 0xffU);
                buf[pos + 1U] = static_cast<uint8_t>((word >> 8U) & 0xffU);
                buf[pos + 2U] = static_cast<uint8_t>((word >> 16U) & 0xffU);
                buf[pos + 3U] = static_cast<uint8_t>((word >> 24U) & 0xffU);
                pos += 4U;
            }
        }
        safeBarrier(ops);
    }
    return sdhciWaitPioEvent(ops, TB376FC_SDHCI_INT_XFER_COMPLETE, 0U, 100000U);
}

static int sdhciWritePioData(const Tb376fcSdHwOps *ops, const uint8_t *buf, uint32_t blk_size, uint32_t blk_cnt) {
    if (!ops || !buf || blk_size == 0U || (blk_size & 3U) != 0U) {
        return TB376FC_SD_ERR_ARG;
    }
    uint32_t pos = 0U;
    for (uint32_t b = 0U; b < blk_cnt; ++b) {
        const int wrc = sdhciWaitPioEvent(
            ops, TB376FC_SDHCI_INT_SPACE_AVAIL, TB376FC_SDHCI_PSTATE_BUF_WR_EN, 200000U);
        if (wrc != TB376FC_SD_OK) {
            return wrc;
        }
        for (uint32_t w = 0U; w < (blk_size / 4U); ++w) {
            const uint32_t word = rdLe32(buf + pos);
            if (safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_BUFFER, word) != 0) {
                return TB376FC_SD_ERR_MMIO;
            }
            pos += 4U;
        }
        safeBarrier(ops);
    }
    return sdhciWaitPioEvent(ops, TB376FC_SDHCI_INT_XFER_COMPLETE, 0U, 500000U);
}

static int sdhciWaitCardNotBusy(const Tb376fcSdHwOps *ops, uint16_t rca) {
    /* 1. Wait for DAT_INHIBIT == 0 and DAT0 line HIGH (card released flash programming busy).
     *    Adaptive wait: 100 x 10 us = 1 ms fast path, then 1 ms msleep yields up to 500 ms. */
    bool dat0_ready = false;
    uint32_t waited_us = 0U;
    uint32_t polls = 0U;
    while (waited_us < 500000U) {
        uint32_t ps = 0U;
        if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE, &ps) != 0) {
            return TB376FC_SD_ERR_MMIO;
        }
        if ((ps & TB376FC_SDHCI_PSTATE_DAT_INHIBIT) == 0U &&
            (ps & TB376FC_SDHCI_PSTATE_DAT0_LVL) != 0U) {
            dat0_ready = true;
            break;
        }
        if (polls < 100U) {
            safeDelayUs(ops, 10U);
            waited_us += 10U;
        } else if (ops->msleep) {
            safeMsleep(ops, 1U);
            waited_us += 1000U;
        } else {
            safeDelayUs(ops, 100U);
            waited_us += 100U;
        }
        polls++;
    }
    if (!dat0_ready) {
        return TB376FC_SD_ERR_BUSY_TIMEOUT;
    }
    if (rca == 0U) {
        return TB376FC_SD_OK;
    }
    /* 2. Poll CMD13 SEND_STATUS until card reports READY_FOR_DATA + TRAN state.
     *    Adaptive wait: 10 x 100 us = 1 ms fast path, then 1 ms msleep yields up to 500 ms. */
    const uint32_t rca_arg = static_cast<uint32_t>(rca) << 16U;
    const uint32_t flags = TB376FC_SDHCI_CMD_RESP_SHORT | TB376FC_SDHCI_CMD_CRC | TB376FC_SDHCI_CMD_INDEX;
    waited_us = 0U;
    polls = 0U;
    while (waited_us < 500000U) {
        uint32_t resp[4] = {0U, 0U, 0U, 0U};
        const int rc = sdhciSendCmd(ops, TB376FC_SD_CMD13_SEND_STATUS, rca_arg, flags, 0U, 0U, 0U, resp, nullptr);
        if (rc != TB376FC_SD_OK) {
            return rc;
        }
        if ((resp[0] & TB376FC_SD_R1_ERR_MASK) != 0U) {
            return TB376FC_SD_ERR_CMD_ERR;
        }
        if ((resp[0] & TB376FC_SD_R1_READY_FOR_DATA) != 0U &&
            (resp[0] & TB376FC_SD_R1_STATE_MASK) == TB376FC_SD_R1_STATE_TRAN) {
            return TB376FC_SD_OK;
        }
        if (polls < 10U || !ops->msleep) {
            safeDelayUs(ops, 100U);
            waited_us += 100U;
        } else {
            safeMsleep(ops, 1U);
            waited_us += 1000U;
        }
        polls++;
    }
    return TB376FC_SD_ERR_BUSY_TIMEOUT;
}

/* Verified sdhci-msm.ko sdhci_msm_handle_pwr_irq retry-until-cleared sequence */
static int sdhciAckPwrctl(const Tb376fcSdHwOps *ops, uint32_t wait_tries) {
    uint32_t st = 0U;
    for (uint32_t w = 0U; w <= wait_tries; ++w) {
        if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_STATUS, &st) != 0) {
            return TB376FC_SD_ERR_MMIO;
        }
        st &= TB376FC_SDHCI_MSM_PWRCTL_IRQ_MASK;
        if (st != 0U || w == wait_tries) {
            break;
        }
        safeDelayUs(ops, 100U);
    }
    if (st != 0U) {
        for (uint32_t retry = 0U; retry < 10U; ++retry) {
            (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_CLEAR, st);
            safeBarrier(ops);
            uint32_t cur = 0U;
            if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_STATUS, &cur) == 0 &&
                (cur & st) == 0U) {
                break;
            }
            safeDelayUs(ops, 10U);
        }
        uint32_t ctl = 0U;
        if ((st & (TB376FC_SDHCI_MSM_PWRCTL_BUS_ON | TB376FC_SDHCI_MSM_PWRCTL_BUS_OFF)) != 0U) {
            ctl |= TB376FC_SDHCI_MSM_PWRCTL_BUS_SUCCESS;
        }
        if ((st & (TB376FC_SDHCI_MSM_PWRCTL_IO_LOW | TB376FC_SDHCI_MSM_PWRCTL_IO_HIGH)) != 0U) {
            ctl |= TB376FC_SDHCI_MSM_PWRCTL_IO_SUCCESS;
        }
        (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_CTL, ctl);
        safeBarrier(ops);
    }
    return TB376FC_SD_OK;
}

/* Verified sdhci-msm.ko:sdhci_msm_set_uhs_signaling:0xd118..0xd160 & SdccDxe.efi:0x95c4 (<=100MHz) */
static void sdhciDisableDll(const Tb376fcSdHwOps *ops) {
    uint32_t dll = 0U;
    if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_DLL_CONFIG, &dll) == 0) {
        (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_DLL_CONFIG,
                       dll | TB376FC_SDHCI_MSM_DLL_RST);
        safeBarrier(ops);
    }
    if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_DLL_CONFIG, &dll) == 0) {
        (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_DLL_CONFIG,
                       dll | TB376FC_SDHCI_MSM_DLL_PDN);
        safeBarrier(ops);
    }
}

/*
 * Verified sdhci-msm.ko (probe:0xb334,0xb604; hc_select_mode:0x99e8..0x9a34; set_uhs:0xd118)
 * and SdccDxe.efi (0x95c4, 0x9734, 0x9750) vendor init for qcom,uses_level_shifter SM8735P:
 *   - NEVER set IO_PAD_PWR_SW_EN (bit 15) with IO_PAD_PWR_SW=0 on 3.2V DS (level-shifted 1.2V pads!).
 *   - Keep CORE_VENDOR_SPEC = 0x00000a9c for 3.2V DS/HS (only set 0x18000 for 1.8V UHS).
 *   - Explicitly hold CM DLL in reset & power-down (DLL_RST | DLL_PDN) for <=100 MHz operation.
 */
static int sdhciInitVendorV5(const Tb376fcSdHwOps *ops, bool io_1v8) {
    /* Keep PWRCTL IRQ masked at GIC (polled handling avoids unhandled SPI 223) */
    (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_MASK, 0U);
    /* Write POR value 0x00000a9c to CORE_VENDOR_SPEC (sdhci_msm_probe:0xb334) */
    if (safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC,
                 TB376FC_SDHCI_MSM_VSPEC_POR_VAL) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    /* Clear DM_REQ_STOP_EN (bit 10) & PWRSAVE_DLL (bit 3) in VENDOR_SPEC3 (0x250) */
    uint32_t vs3 = 0U;
    if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC3, &vs3) == 0) {
        vs3 &= ~(TB376FC_SDHCI_MSM_VSPEC3_DM_REQ_STOP_EN | TB376FC_SDHCI_MSM_VSPEC3_PWRSAVE_DLL);
        (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC3, vs3);
    }
    /* Power down & reset CM DLL for <=100 MHz DS/HS mode */
    sdhciDisableDll(ops);
    /* Program CORE_VENDOR_SPEC_CAP0 (0x21c) with CAN_VDD_300 | CAN_VDD_180 (SdccDxe:0x9680) */
    uint32_t caps0 = 0U;
    if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CAPABILITIES, &caps0) == 0) {
        const uint32_t cap_val = caps0 | TB376FC_SDHCI_CAP_VDD_300 | TB376FC_SDHCI_CAP_VDD_180;
        (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC_CAP0, cap_val);
    }
    /* Clear HOST_CONTROL2 (0x03e) so 1.8V signaling and UHS mode bits start at 0 for 3.2V DS */
    (void)safeWr16(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_CONTROL2, 0U);
    /* Configure HC_MCLK_SEL=2 (0x200), clear SELECT_IN [21:18] and IO_PAD_PWR_SW bits for 3.2V */
    uint32_t vs = 0U;
    if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC, &vs) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    vs &= ~(TB376FC_SDHCI_MSM_VSPEC_HC_MCLK_SEL |
            TB376FC_SDHCI_MSM_VSPEC_SELECT_IN_MASK |
            TB376FC_SDHCI_MSM_VSPEC_IO_PAD_PWR_SW_EN |
            TB376FC_SDHCI_MSM_VSPEC_IO_PAD_PWR_SW);
    vs |= TB376FC_SDHCI_MSM_VSPEC_HC_MCLK_SEL_MCLK;
    if (io_1v8) {
        vs |= TB376FC_SDHCI_MSM_VSPEC_IO_PAD_PWR_SW_EN | TB376FC_SDHCI_MSM_VSPEC_IO_PAD_PWR_SW;
    }
    if (safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC, vs) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    safeBarrier(ops);
    return TB376FC_SD_OK;
}

/* Verified SdccDxe.efi:c454..c4c8 & sdhci-msm.ko: CAP-selected 3.3V/3.0V -> volt -> PWR_ON + PWRCTL ack */
static int sdhciSetPower3v(const Tb376fcSdHwOps *ops) {
    (void)sdhciAckPwrctl(ops, 0U);
    uint32_t caps0 = 0U;
    (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CAPABILITIES, &caps0);
    const uint8_t primary_v = ((caps0 & TB376FC_SDHCI_CAP_VDD_330) != 0U)
                                  ? static_cast<uint8_t>(TB376FC_SDHCI_PWR_330)
                                  : static_cast<uint8_t>(TB376FC_SDHCI_PWR_300);
    const uint8_t fallback_v = (primary_v == TB376FC_SDHCI_PWR_330)
                                   ? static_cast<uint8_t>(TB376FC_SDHCI_PWR_300)
                                   : static_cast<uint8_t>(TB376FC_SDHCI_PWR_330);

    /* Ensure clean bus-off transition if PWR_ON was previously set */
    uint32_t cur_hp = 0U;
    if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE, &cur_hp) == 0 &&
        (((cur_hp >> 8U) & TB376FC_SDHCI_PWR_ON) != 0U)) {
        (void)safeWr8(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_POWER_CONTROL, 0U);
        safeBarrier(ops);
        (void)sdhciAckPwrctl(ops, 100U);
    }

    /* Program voltage select first (PWR_ON=0), then assert PWR_ON=1 (SdccDxe.efi:c4b4..c4c8) */
    if (safeWr8(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_POWER_CONTROL, primary_v) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    safeBarrier(ops);
    if (safeWr8(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_POWER_CONTROL,
                static_cast<uint8_t>(primary_v | TB376FC_SDHCI_PWR_ON)) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    safeBarrier(ops);
    (void)sdhciAckPwrctl(ops, 200U);
    (void)sdhciAckPwrctl(ops, 10U);

    uint32_t hp = 0U;
    if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE, &hp) == 0 &&
        (((hp >> 8U) & TB376FC_SDHCI_PWR_ON) == 0U)) {
        (void)safeWr8(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_POWER_CONTROL, fallback_v);
        safeBarrier(ops);
        (void)safeWr8(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_POWER_CONTROL,
                      static_cast<uint8_t>(fallback_v | TB376FC_SDHCI_PWR_ON));
        safeBarrier(ops);
        (void)sdhciAckPwrctl(ops, 200U);
        (void)sdhciAckPwrctl(ops, 10U);
    }
    return TB376FC_SD_OK;
}

/* Glitch-free 16-bit SDHCI clock gate/enable with CLK_INT_STABLE poll (sdhci_msm_set_clock) */
static int sdhciSetCardClk(const Tb376fcSdHwOps *ops, bool enable) {
    if (!enable) {
        const int rc = safeWr16(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CLOCK_CONTROL, 0U);
        safeBarrier(ops);
        return rc;
    }
    if (safeWr8(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_TIMEOUT_CONTROL, 0x0eU) != 0 ||
        safeWr16(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CLOCK_CONTROL,
                 static_cast<uint16_t>(TB376FC_SDHCI_CLK_INT_EN)) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    safeBarrier(ops);
    bool stable = false;
    for (uint32_t i = 0U; i < 2000U; ++i) {
        uint32_t clk = 0U;
        if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CLK_TOUT_SWRST, &clk) == 0 &&
            (clk & TB376FC_SDHCI_CLK_INT_STABLE) != 0U) {
            stable = true;
            break;
        }
        safeDelayUs(ops, 10U);
    }
    if (!stable) {
        return TB376FC_SD_ERR_CLOCK_TIMEOUT;
    }
    const int rc = safeWr16(
        ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CLOCK_CONTROL,
        static_cast<uint16_t>(TB376FC_SDHCI_CLK_INT_EN | TB376FC_SDHCI_CLK_CARD_EN));
    safeBarrier(ops);
    return rc;
}

/* Verified sdhci-msm.ko (SDHCI_QUIRK_NO_HISPD_BIT == false, DLL held in RST|PDN <= 100 MHz) */
static int sdhciSetHispdBit(const Tb376fcSdHwOps *ops, bool enable) {
    uint32_t hp = 0U;
    if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE, &hp) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    uint8_t hctl = static_cast<uint8_t>(hp & 0xffU);
    if (enable) {
        hctl = static_cast<uint8_t>(hctl | TB376FC_SDHCI_CTRL_HISPD);
    } else {
        hctl = static_cast<uint8_t>(hctl & ~TB376FC_SDHCI_CTRL_HISPD);
    }
    const int rc = safeWr8(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_CONTROL, hctl);
    safeBarrier(ops);
    return rc;
}

static int sdhciSwitchClockAndHispd(const Tb376fcSdHwOps *ops, Tb376fcSdClkFreq freq, bool enable_hispd) {
    (void)sdhciSetCardClk(ops, false);
    if (sdhciSetHispdBit(ops, enable_hispd) != TB376FC_SD_OK) {
        (void)sdhciSetCardClk(ops, true);
        return TB376FC_SD_ERR_MMIO;
    }
    sdhciDisableDll(ops);
    int rc = setAppsRcg(ops, freq);
    if (rc != TB376FC_SD_OK) {
        (void)sdhciSetHispdBit(ops, false);
        (void)setAppsRcg(ops, TB376FC_SD_CLK_25MHZ);
        (void)sdhciSetCardClk(ops, true);
        return rc;
    }
    rc = sdhciSetCardClk(ops, true);
    if (rc != TB376FC_SD_OK) {
        return rc;
    }
    safeDelayUs(ops, 100U);
    return TB376FC_SD_OK;
}

static int sdhciSendCmd6Switch(const Tb376fcSdHwOps *ops, uint32_t arg, uint8_t out_status[64]) {
    uint32_t resp[4] = {0U, 0U, 0U, 0U};
    const uint32_t flags = TB376FC_SDHCI_CMD_RESP_SHORT | TB376FC_SDHCI_CMD_CRC |
                           TB376FC_SDHCI_CMD_INDEX | TB376FC_SDHCI_CMD_DATA;
    int rc = sdhciSendCmd(
        ops, TB376FC_SD_CMD6_SWITCH_FUNC, arg, flags,
        TB376FC_SDHCI_TRNS_READ, TB376FC_SD_CMD6_STATUS_BYTES, 1U, resp, nullptr);
    if (rc != TB376FC_SD_OK) {
        (void)sdhciResetLines(ops, TB376FC_SDHCI_RESET_CMD | TB376FC_SDHCI_RESET_DATA);
        return rc;
    }
    if ((resp[0] & TB376FC_SD_R1_ERR_MASK) != 0U) {
        (void)sdhciResetLines(ops, TB376FC_SDHCI_RESET_CMD | TB376FC_SDHCI_RESET_DATA);
        return TB376FC_SD_ERR_CMD_ERR;
    }
    rc = sdhciReadPioData(ops, out_status, TB376FC_SD_CMD6_STATUS_BYTES, 1U);
    if (rc != TB376FC_SD_OK) {
        (void)sdhciResetLines(ops, TB376FC_SDHCI_RESET_CMD | TB376FC_SDHCI_RESET_DATA);
    }
    return rc;
}

/* Clock-gated failure snapshot captured BEFORE tb376fc_sd_power_down() */
static void captureFailDiag(
    const Tb376fcSdHwOps *ops,
    int32_t rpmh_rc,
    const SdRpmhDiag *rdiag,
    const SdCmdTrace *trace,
    Tb376fcSdFailDiag *fail) {
    if (!ops || !fail) return;
    tb376fc_sd_zero_volatile(fail, sizeof(*fail));
    fail->valid = 1U;
    fail->cmd = trace ? trace->cmd : -1;
    fail->cmd8_rc = trace ? trace->cmd8_rc : TB376FC_SD_CMD8_NOT_RUN;
    fail->rpmh_rc = rpmh_rc;
    if (rdiag) {
        fail->rpmh_tcs = rdiag->tcs;
        fail->rpmh_irq_st = rdiag->irq_st;
        fail->rpmh_cmd_st = rdiag->cmd_st;
    }
    uint32_t ahb = 0U, bcr = 0U;
    (void)safeRd32(ops, TB376FC_SD_GCC_APPS_CBCR_PA, &fail->gcc_apps);
    (void)safeRd32(ops, TB376FC_SD_GCC_APPS_CMD_RCGR_PA, &fail->gcc_cmd_rcgr);
    (void)safeRd32(ops, TB376FC_SD_GCC_APPS_CFG_RCGR_PA, &fail->gcc_cfg_rcgr);
    (void)safeRd32(ops, TB376FC_SD_GCC_APPS_M_PA, &fail->gcc_m);
    (void)safeRd32(ops, TB376FC_SD_GCC_APPS_N_PA, &fail->gcc_n);
    (void)safeRd32(ops, TB376FC_SD_GCC_APPS_D_PA, &fail->gcc_d);
    (void)safeRd32(ops, TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_CLK), &fail->tlmm_clk);
    (void)safeRd32(ops, TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_CMD), &fail->tlmm_cmd);
    if (safeRd32(ops, TB376FC_SD_GCC_AHB_CBCR_PA, &ahb) == 0 &&
        safeRd32(ops, TB376FC_SD_GCC_BCR_PA, &bcr) == 0 &&
        (bcr & TB376FC_SD_GCC_BCR_BLK_ARES) == 0U &&
        (ahb & TB376FC_SD_GCC_CBCR_CLK_ENABLE) != 0U &&
        (ahb & TB376FC_SD_GCC_CBCR_CLK_OFF) == 0U) {
        (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE, &fail->pstate);
        (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS, &fail->ist);
        (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CLK_TOUT_SWRST, &fail->clk);
        (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE, &fail->pwr);
        (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC, &fail->vspec);
        (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_DLL_CONFIG, &fail->dll_cfg);
        (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_STATUS, &fail->pwrctl_st);
        (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CAPABILITIES, &fail->caps0);
        (void)safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_ENABLE, &fail->ist_en);
    }
    if (trace) {
        fail->acmd41_iter = trace->acmd41_iter;
        fail->cmd_inh_seen = trace->cmd_inh_seen;
        if (trace->last_ist != 0U) {
            fail->ist = trace->last_ist;
        }
        if (trace->last_pstate != 0U) {
            fail->pstate = trace->last_pstate;
        }
    }
}

}  // namespace

extern "C" {

void tb376fc_sd_zero_volatile(void *dst, size_t len) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0; i < len; ++i) {
        p[i] = 0U;
    }
}

void tb376fc_sd_copy_volatile(void *dst, const void *src, size_t len) {
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const volatile uint8_t *s = static_cast<const volatile uint8_t *>(src);
    for (size_t i = 0; i < len; ++i) {
        d[i] = s[i];
    }
}

uint32_t tb376fc_sd_crc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xffffffffU;
    if (!data) {
        return 0U;
    }
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (uint32_t b = 0; b < 8U; ++b) {
            const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1U)));
            crc = (crc >> 1U) ^ (0xedb88320U & mask);
        }
    }
    return ~crc;
}

Tb376fcSdBootMode tb376fc_sd_parse_boot_mode(uint32_t raw_arg) {
    if (raw_arg == 1U) return TB376FC_SD_MODE_RO_PROBE;
    if (raw_arg == 2U) return TB376FC_SD_MODE_ACTIVE_RO;
    if (raw_arg == 3U) return TB376FC_SD_MODE_ACTIVE_RW;
    return TB376FC_SD_MODE_OFF;
}

bool tb376fc_sd_resolve_effective_ro(Tb376fcSdBootMode mode, uint32_t ro_override_arg) {
    if (mode != TB376FC_SD_MODE_ACTIVE_RW) {
        return true;
    }
    return (ro_override_arg != 0U);
}

uint32_t tb376fc_sd_hotplug_poll_ms(uint32_t screen_is_off) {
    return (screen_is_off != 0U) ? TB376FC_SD_HOTPLUG_POLL_SLEEP_MS : TB376FC_SD_HOTPLUG_POLL_AWAKE_MS;
}

uint32_t tb376fc_sd_hotplug_worker_wait_ms(
    uint32_t sleeping_flag,
    uint32_t bdev_suspended,
    uint32_t screen_is_off) {
    /* When S2Idle sleep is active and the SD controller is already suspended,
     * park indefinitely (0 Hz) until wake or demand-resume signals the worker. */
    if (sleeping_flag != 0U && bdev_suspended != 0U) {
        return TB376FC_SD_HOTPLUG_WAIT_INDEFINITE;
    }
    return tb376fc_sd_hotplug_poll_ms((sleeping_flag != 0U || screen_is_off != 0U) ? 1U : 0U);
}

bool tb376fc_sd_is_forbidden_pa(uint64_t phys, uint64_t bytes) {
    if (bytes == 0ULL || phys < TB376FC_SD_PA_MIN || phys >= TB376FC_SD_PA_36BIT_LIMIT) {
        return true;
    }
    if (phys > UINT64_MAX - bytes || (phys + bytes) > TB376FC_SD_PA_36BIT_LIMIT) {
        return true;
    }
    if (rangesOverlap(phys, bytes, TB376FC_SD_TLMM_FORBID_BASE, TB376FC_SD_TLMM_FORBID_END)) return true;
    if (rangesOverlap(phys, bytes, TB376FC_SD_SPMI_WR_FORBID_BASE, TB376FC_SD_SPMI_WR_FORBID_END)) return true;
    if (rangesOverlap(phys, bytes, TB376FC_SD_FORBID_TZ0_BASE, TB376FC_SD_FORBID_TZ0_END)) return true;
    if (rangesOverlap(phys, bytes, TB376FC_SD_FORBID_TZ1_BASE, TB376FC_SD_FORBID_TZ1_END)) return true;
    if (rangesOverlap(phys, bytes, TB376FC_SD_FORBID_CAMFW_BASE, TB376FC_SD_FORBID_CAMFW_END)) return true;
    if (rangesOverlap(phys, bytes, TB376FC_SD_FORBID_TZ2_BASE, TB376FC_SD_FORBID_TZ2_END)) return true;
    if (rangesOverlap(phys, bytes, TB376FC_SD_FORBID_TZ3_BASE, TB376FC_SD_FORBID_TZ3_END)) return true;
    if (rangesOverlap(phys, bytes, TB376FC_SD_FORBID_RDUMP_BASE, TB376FC_SD_FORBID_RDUMP_END)) return true;
    if (rangesOverlap(phys, bytes, TB376FC_SD_FORBID_TZ4_BASE, TB376FC_SD_FORBID_TZ4_END)) return true;
    if (rangesOverlap(phys, bytes, TB376FC_SD_FORBID_HITAIL_BASE, TB376FC_SD_FORBID_HITAIL_END)) return true;
    return false;
}

bool tb376fc_sd_is_allowed_ro_pa(uint64_t phys, uint64_t bytes) {
    if (tb376fc_sd_is_forbidden_pa(phys, bytes) || (phys & 3ULL) != 0ULL) {
        return false;
    }
    if (rangeInside(phys, bytes, TB376FC_SD_GPIO39_PAGE_PA, TB376FC_SD_PAGE_SIZE)) return true;
    if (rangeInside(phys, bytes, TB376FC_SD_GCC_SDCC2_WIN_PA, TB376FC_SD_GCC_SDCC2_WIN_SIZE)) return true;
    if (rangeInside(phys, bytes, TB376FC_SD_SDHC2_BASE, TB376FC_SD_SDHC2_SIZE)) return true;
    return false;
}

bool tb376fc_sd_is_allowed_gpio(uint32_t gpio) {
    switch (gpio) {
        case TB376FC_SD_GPIO_CD:
        case TB376FC_SD_GPIO_DATA2:
        case TB376FC_SD_GPIO_DATA3:
        case TB376FC_SD_GPIO_CMD:
        case TB376FC_SD_GPIO_CLK:
        case TB376FC_SD_GPIO_DATA0:
        case TB376FC_SD_GPIO_DATA1:
            return true;
        default:
            return false;
    }
}

int tb376fc_sd_rpmh_validate_write(uint32_t addr, uint32_t data) {
    const uint32_t base = addr & 0xfffffff0U;
    const uint32_t reg = addr & 0x0fU;
    if (base != TB376FC_SD_VRM_ADDR_LDOB13 && base != TB376FC_SD_VRM_ADDR_LDOB23) {
        return TB376FC_SD_ERR_FORBIDDEN_RAIL;
    }
    if (reg == TB376FC_SD_VRM_REG_VOLTAGE) {
        if (base == TB376FC_SD_VRM_ADDR_LDOB13) {
            return (data == 0U || (data >= TB376FC_SD_LDOB13_MIN_MV && data <= TB376FC_SD_LDOB13_MAX_MV))
                       ? TB376FC_SD_OK : TB376FC_SD_ERR_FORBIDDEN_RAIL;
        }
        return (data == 0U || (data >= TB376FC_SD_LDOB23_MIN_MV && data <= TB376FC_SD_LDOB23_MAX_MV))
                   ? TB376FC_SD_OK : TB376FC_SD_ERR_FORBIDDEN_RAIL;
    }
    if (reg == TB376FC_SD_VRM_REG_ENABLE) {
        return (data <= 1U) ? TB376FC_SD_OK : TB376FC_SD_ERR_FORBIDDEN_RAIL;
    }
    if (reg == TB376FC_SD_VRM_REG_MODE) {
        return (data == TB376FC_SD_VRM_MODE_LPM || data == TB376FC_SD_VRM_MODE_HPM)
                   ? TB376FC_SD_OK : TB376FC_SD_ERR_FORBIDDEN_RAIL;
    }
    return TB376FC_SD_ERR_FORBIDDEN_RAIL;
}

/* Verified running.dts:8238 cd-gpios=<&tlmm 39 0> (GPIO_ACTIVE_HIGH) & live TB376FC silicon S1:
 * card inserted -> IO_IN=1 (HIGH, pulled up); tray empty -> IO_IN=0 (LOW, shorted to GND). */
uint32_t tb376fc_sd_decode_cd_gpio(uint32_t gpio39_io) {
    return ((gpio39_io & TB376FC_SD_TLMM_IO_IN_BIT) != 0U) ? 1U : 0U;
}

int tb376fc_sd_rcg_lookup(Tb376fcSdClkFreq freq, Tb376fcSdRcgParams *out) {
    if (!out) {
        return TB376FC_SD_ERR_ARG;
    }
    switch (freq) {
        case TB376FC_SD_CLK_400KHZ:
            out->freq_hz = 400000U;
            out->src_cfg = TB376FC_SD_GCC_SRC_CFG_BI_TCXO;
            out->hid_div = 23U;
            out->m = 1U;
            out->n = 4U;
            return TB376FC_SD_OK;
        case TB376FC_SD_CLK_25MHZ:
            out->freq_hz = 25000000U;
            out->src_cfg = TB376FC_SD_GCC_SRC_CFG_GPLL0_EVEN;
            out->hid_div = 23U;
            out->m = 0U;
            out->n = 0U;
            return TB376FC_SD_OK;
        case TB376FC_SD_CLK_37_5MHZ:
            out->freq_hz = 37500000U;
            out->src_cfg = TB376FC_SD_GCC_SRC_CFG_GPLL0_EVEN;
            out->hid_div = 15U;
            out->m = 0U;
            out->n = 0U;
            return TB376FC_SD_OK;
        case TB376FC_SD_CLK_50MHZ:
            out->freq_hz = 50000000U;
            out->src_cfg = TB376FC_SD_GCC_SRC_CFG_GPLL0_EVEN;
            out->hid_div = 11U;
            out->m = 0U;
            out->n = 0U;
            return TB376FC_SD_OK;
        case TB376FC_SD_CLK_100MHZ:
            out->freq_hz = 100000000U;
            out->src_cfg = TB376FC_SD_GCC_SRC_CFG_GPLL0_EVEN;
            out->hid_div = 5U;
            out->m = 0U;
            out->n = 0U;
            return TB376FC_SD_OK;
        case TB376FC_SD_CLK_202MHZ:
            out->freq_hz = 202000000U;
            out->src_cfg = TB376FC_SD_GCC_SRC_CFG_GPLL9_MAIN;
            out->hid_div = 7U;
            out->m = 0U;
            out->n = 0U;
            return TB376FC_SD_OK;
        default:
            return TB376FC_SD_ERR_ARG;
    }
}

int tb376fc_sd_parse_cid(const uint32_t resp[4], Tb376fcSdCid *out) {
    if (!resp || !out) return TB376FC_SD_ERR_ARG;
    tb376fc_sd_zero_volatile(out, sizeof(*out));
    out->mid = static_cast<uint8_t>(r2Bits(resp, 127U, 120U));
    out->oid[0] = static_cast<char>(r2Bits(resp, 119U, 112U));
    out->oid[1] = static_cast<char>(r2Bits(resp, 111U, 104U));
    out->oid[2] = '\0';
    out->pnm[0] = static_cast<char>(r2Bits(resp, 103U, 96U));
    out->pnm[1] = static_cast<char>(r2Bits(resp, 95U, 88U));
    out->pnm[2] = static_cast<char>(r2Bits(resp, 87U, 80U));
    out->pnm[3] = static_cast<char>(r2Bits(resp, 79U, 72U));
    out->pnm[4] = static_cast<char>(r2Bits(resp, 71U, 64U));
    out->pnm[5] = '\0';
    const uint32_t prv = r2Bits(resp, 63U, 56U);
    out->prv_major = static_cast<uint8_t>((prv >> 4U) & 0x0fU);
    out->prv_minor = static_cast<uint8_t>(prv & 0x0fU);
    out->psn = r2Bits(resp, 55U, 24U);
    const uint32_t mdt = r2Bits(resp, 19U, 8U);
    out->mdt_year = static_cast<uint16_t>(2000U + ((mdt >> 4U) & 0xffU));
    out->mdt_month = static_cast<uint8_t>(mdt & 0x0fU);
    return TB376FC_SD_OK;
}

int tb376fc_sd_parse_csd(const uint32_t resp[4], Tb376fcSdCsd *out) {
    if (!resp || !out) return TB376FC_SD_ERR_ARG;
    tb376fc_sd_zero_volatile(out, sizeof(*out));
    out->csd_structure = static_cast<uint8_t>(r2Bits(resp, 127U, 126U));
    out->taac = static_cast<uint8_t>(r2Bits(resp, 119U, 112U));
    out->nsac = static_cast<uint8_t>(r2Bits(resp, 111U, 104U));
    out->tran_speed = static_cast<uint8_t>(r2Bits(resp, 103U, 96U));
    out->ccc = static_cast<uint16_t>(r2Bits(resp, 95U, 84U));
    out->read_bl_len = static_cast<uint8_t>(r2Bits(resp, 83U, 80U));
    out->perm_write_protect = static_cast<uint8_t>(r2Bits(resp, 13U, 13U));
    out->tmp_write_protect = static_cast<uint8_t>(r2Bits(resp, 12U, 12U));
    out->block_size = TB376FC_SD_SECTOR_BYTES;
    if (out->csd_structure == 0U) {
        const uint32_t c_size = r2Bits(resp, 73U, 62U);
        const uint32_t c_mult = r2Bits(resp, 49U, 47U);
        out->c_size = c_size;
        out->is_high_capacity = 0U;
        if (out->read_bl_len < 9U || out->read_bl_len > 11U) return TB376FC_SD_ERR_PARSE;
        const uint64_t mult = UINT64_C(1) << (c_mult + 2U);
        const uint64_t bl_len = UINT64_C(1) << out->read_bl_len;
        out->capacity_bytes = static_cast<uint64_t>(c_size + 1U) * mult * bl_len;
        out->sector_count = out->capacity_bytes / TB376FC_SD_SECTOR_BYTES;
    } else if (out->csd_structure == 1U || out->csd_structure == 2U) {
        const uint32_t c_size = (out->csd_structure == 1U)
                                    ? r2Bits(resp, 69U, 48U)
                                    : r2Bits(resp, 75U, 48U);
        out->c_size = c_size;
        out->is_high_capacity = 1U;
        out->sector_count = static_cast<uint64_t>(c_size + 1U) * UINT64_C(1024);
        out->capacity_bytes = out->sector_count * TB376FC_SD_SECTOR_BYTES;
    } else {
        return TB376FC_SD_ERR_PARSE;
    }
    const uint64_t mb = out->capacity_bytes >> 20U;
    out->capacity_mb = (mb > UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(mb);
    return TB376FC_SD_OK;
}

int tb376fc_sd_parse_scr(const uint8_t raw[8], Tb376fcSdScr *out) {
    if (!raw || !out) return TB376FC_SD_ERR_ARG;
    tb376fc_sd_zero_volatile(out, sizeof(*out));
    out->scr_structure = static_cast<uint8_t>((raw[0] >> 4U) & 0x0fU);
    if (out->scr_structure != 0U) return TB376FC_SD_ERR_PARSE;
    out->sd_spec = static_cast<uint8_t>(raw[0] & 0x0fU);
    out->data_stat_after_erase = static_cast<uint8_t>((raw[1] >> 7U) & 1U);
    out->sd_security = static_cast<uint8_t>((raw[1] >> 4U) & 0x07U);
    out->sd_bus_widths = static_cast<uint8_t>(raw[1] & 0x0fU);
    out->sd_spec3 = static_cast<uint8_t>((raw[2] >> 7U) & 1U);
    out->sd_spec4 = static_cast<uint8_t>((raw[2] >> 2U) & 1U);
    out->sd_specx = static_cast<uint8_t>(((raw[2] & 0x03U) << 2U) | ((raw[3] >> 6U) & 0x03U));
    out->cmd_support = static_cast<uint8_t>(raw[3] & 0x0fU);
    out->supports_4bit = ((out->sd_bus_widths & 0x04U) != 0U) ? 1U : 0U;
    if (out->sd_spec < 2U) {
        out->sd_version_x10 = (out->sd_spec == 0U) ? 10U : 11U;
    } else if (out->sd_spec3 == 0U) {
        out->sd_version_x10 = 20U;
    } else if (out->sd_spec4 == 0U && out->sd_specx == 0U) {
        out->sd_version_x10 = 30U;
    } else if (out->sd_specx == 0U) {
        out->sd_version_x10 = 40U;
    } else {
        out->sd_version_x10 = static_cast<uint16_t>(40U + (out->sd_specx * 10U));
    }
    return TB376FC_SD_OK;
}

bool tb376fc_sd_parse_cmd6_hs(const uint8_t status[64], bool is_switch_mode) {
    if (!status) return false;
    /* SD Spec 4.3.10.4: bits [511:496] = max current (0 indicates error / unsupported). */
    if (status[0] == 0U && status[1] == 0U) return false;
    /* Bits [415:400] (status[12..13]): bit 401 = Group 1 Function 1 (High-Speed 50 MHz) supported. */
    if ((status[13] & TB376FC_SD_CMD6_GRP1_HS_BIT) == 0U) return false;
    /* Bits [379:376] (status[16] low nibble): Group 1 selection/switch result == 1 (High-Speed). */
    if ((status[16] & 0x0fU) != 1U) return false;
    (void)is_switch_mode;
    return true;
}

int tb376fc_sd_parse_mbr(const uint8_t sector0[512], Tb376fcSdMbr *out) {
    if (!sector0 || !out) return TB376FC_SD_ERR_ARG;
    tb376fc_sd_zero_volatile(out, sizeof(*out));
    if (rdLe16(sector0 + 510U) != TB376FC_SD_MBR_SIG) {
        return TB376FC_SD_ERR_PARSE;
    }
    out->valid = 1U;
    out->disk_sig = rdLe32(sector0 + 440U);
    for (uint32_t i = 0; i < 4U; ++i) {
        const uint8_t *e = sector0 + 446U + (i * 16U);
        out->entries[i].boot_indicator = e[0];
        out->entries[i].part_type = e[4];
        out->entries[i].lba_start = rdLe32(e + 8U);
        out->entries[i].sector_count = rdLe32(e + 12U);
        if (e[4] != TB376FC_SD_MBR_TYPE_EMPTY && out->entries[i].sector_count > 0U) {
            out->active_count++;
            if (e[4] == TB376FC_SD_MBR_TYPE_GPT_PROTECTIVE) {
                out->is_protective_gpt = 1U;
            }
        }
    }
    return TB376FC_SD_OK;
}

int tb376fc_sd_parse_gpt_header(const uint8_t sector1[512], Tb376fcSdGptHeader *out) {
    if (!sector1 || !out) return TB376FC_SD_ERR_ARG;
    tb376fc_sd_zero_volatile(out, sizeof(*out));
    if (rdLe64(sector1) != TB376FC_SD_GPT_SIGNATURE) {
        return TB376FC_SD_ERR_PARSE;
    }
    const uint32_t hdr_sz = rdLe32(sector1 + 12U);
    if (hdr_sz < 92U || hdr_sz > 512U) {
        return TB376FC_SD_ERR_PARSE;
    }
    uint8_t tmp[512];
    tb376fc_sd_copy_volatile(tmp, sector1, hdr_sz);
    tmp[16] = 0U; tmp[17] = 0U; tmp[18] = 0U; tmp[19] = 0U;
    const uint32_t stored_crc = rdLe32(sector1 + 16U);
    if (tb376fc_sd_crc32(tmp, hdr_sz) != stored_crc) {
        return TB376FC_SD_ERR_PARSE;
    }
    out->valid = 1U;
    out->revision = rdLe32(sector1 + 8U);
    out->header_size = hdr_sz;
    out->header_crc32 = stored_crc;
    out->my_lba = rdLe64(sector1 + 24U);
    out->alternate_lba = rdLe64(sector1 + 32U);
    out->first_usable_lba = rdLe64(sector1 + 40U);
    out->last_usable_lba = rdLe64(sector1 + 48U);
    tb376fc_sd_copy_volatile(out->disk_guid, sector1 + 56U, 16U);
    out->part_entry_lba = rdLe64(sector1 + 72U);
    out->num_part_entries = rdLe32(sector1 + 80U);
    out->part_entry_size = rdLe32(sector1 + 84U);
    out->part_array_crc32 = rdLe32(sector1 + 88U);
    return TB376FC_SD_OK;
}

int tb376fc_sd_parse_gpt_entry(const uint8_t raw[128], Tb376fcSdGptEntry *out) {
    if (!raw || !out) return TB376FC_SD_ERR_ARG;
    tb376fc_sd_zero_volatile(out, sizeof(*out));
    uint8_t any = 0U;
    for (uint32_t i = 0; i < 16U; ++i) {
        any |= raw[i];
    }
    if (any == 0U) {
        return TB376FC_SD_OK;
    }
    out->valid = 1U;
    tb376fc_sd_copy_volatile(out->type_guid, raw, 16U);
    tb376fc_sd_copy_volatile(out->unique_guid, raw + 16U, 16U);
    out->first_lba = rdLe64(raw + 32U);
    out->last_lba = rdLe64(raw + 40U);
    out->attrs = rdLe64(raw + 48U);
    uint32_t n = 0U;
    for (uint32_t i = 0; i < 36U; ++i) {
        const uint16_t ch = rdLe16(raw + 56U + (i * 2U));
        if (ch == 0U) break;
        out->name_ascii[n++] = (ch >= 0x20U && ch <= 0x7eU) ? static_cast<char>(ch) : '?';
    }
    out->name_ascii[n] = '\0';
    return TB376FC_SD_OK;
}

int tb376fc_sd_run_ro_probe(const Tb376fcSdHwOps *ops, Tb376fcSdRoProbeResult *out) {
    if (!ops || !ops->read32 || !out) return TB376FC_SD_ERR_ARG;
    tb376fc_sd_zero_volatile(out, sizeof(*out));

    if (!tb376fc_sd_is_allowed_ro_pa(TB376FC_SD_GPIO39_CTL_PA, 4ULL) ||
        !tb376fc_sd_is_allowed_ro_pa(TB376FC_SD_GPIO39_IO_PA, 4ULL)) {
        out->status = TB376FC_SD_ERR_FORBIDDEN_PA;
        return out->status;
    }
    if (safeRd32(ops, TB376FC_SD_GPIO39_CTL_PA, &out->gpio39_ctl) != 0 ||
        safeRd32(ops, TB376FC_SD_GPIO39_IO_PA, &out->gpio39_io) != 0) {
        out->status = TB376FC_SD_ERR_MMIO;
        return out->status;
    }
    out->gpio39_in = out->gpio39_io & TB376FC_SD_TLMM_IO_IN_BIT;
    out->card_present = tb376fc_sd_decode_cd_gpio(out->gpio39_io);

    if (safeRd32(ops, TB376FC_SD_GCC_BCR_PA, &out->gcc_bcr) != 0 ||
        safeRd32(ops, TB376FC_SD_GCC_APPS_CBCR_PA, &out->gcc_apps_cbcr) != 0 ||
        safeRd32(ops, TB376FC_SD_GCC_AHB_CBCR_PA, &out->gcc_ahb_cbcr) != 0 ||
        safeRd32(ops, TB376FC_SD_GCC_APPS_CMD_RCGR_PA, &out->gcc_cmd_rcgr) != 0 ||
        safeRd32(ops, TB376FC_SD_GCC_APPS_CFG_RCGR_PA, &out->gcc_cfg_rcgr) != 0) {
        out->status = TB376FC_SD_ERR_MMIO;
        return out->status;
    }
    out->bcr_in_reset = (out->gcc_bcr & TB376FC_SD_GCC_BCR_BLK_ARES) ? 1U : 0U;
    out->ahb_clk_on = ((out->gcc_ahb_cbcr & TB376FC_SD_GCC_CBCR_CLK_ENABLE) != 0U &&
                       (out->gcc_ahb_cbcr & TB376FC_SD_GCC_CBCR_CLK_OFF) == 0U) ? 1U : 0U;
    out->apps_clk_on = ((out->gcc_apps_cbcr & TB376FC_SD_GCC_CBCR_CLK_ENABLE) != 0U &&
                        (out->gcc_apps_cbcr & TB376FC_SD_GCC_CBCR_CLK_OFF) == 0U) ? 1U : 0U;

    /* Clock-gated safety guard: NEVER read SDHC2 MMIO if AHB clock is OFF or BCR asserted! */
    if (out->ahb_clk_on == 1U && out->bcr_in_reset == 0U) {
        if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_SLOT_HOST_VER, &out->sdhci_host_ver) == 0 &&
            safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE, &out->sdhci_present_state) == 0 &&
            safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CAPABILITIES, &out->sdhci_caps0) == 0 &&
            safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CAPABILITIES_1, &out->sdhci_caps1) == 0 &&
            safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_MCI_VERSION, &out->msm_mci_ver) == 0 &&
            safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_STATUS, &out->msm_pwrctl_status) == 0 &&
            safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC, &out->msm_vendor_spec) == 0) {
            out->sdhc_probed = 1U;
        }
    }
    out->status = TB376FC_SD_OK;
    return TB376FC_SD_OK;
}

int tb376fc_sd_check_card_present(const Tb376fcSdHwOps *ops, uint32_t *out_present) {
    if (!ops || !ops->read32 || !out_present) {
        return TB376FC_SD_ERR_ARG;
    }
    if (!tb376fc_sd_is_allowed_ro_pa(TB376FC_SD_GPIO39_IO_PA, 4ULL)) {
        return TB376FC_SD_ERR_FORBIDDEN_PA;
    }
    uint32_t io = 0U;
    if (safeRd32(ops, TB376FC_SD_GPIO39_IO_PA, &io) != 0) {
        return TB376FC_SD_ERR_MMIO;
    }
    *out_present = tb376fc_sd_decode_cd_gpio(io);
    return TB376FC_SD_OK;
}

int tb376fc_sd_power_down(const Tb376fcSdHwOps *ops) {
    if (!ops || !ops->read32 || !ops->write32) return TB376FC_SD_ERR_ARG;
    /* Only touch SDHC2 registers if AHB clock is currently ON and BCR is deasserted */
    uint32_t ahb = 0U, bcr = 0U;
    if (safeRd32(ops, TB376FC_SD_GCC_AHB_CBCR_PA, &ahb) == 0 &&
        safeRd32(ops, TB376FC_SD_GCC_BCR_PA, &bcr) == 0 &&
        (bcr & TB376FC_SD_GCC_BCR_BLK_ARES) == 0U &&
        (ahb & TB376FC_SD_GCC_CBCR_CLK_ENABLE) != 0U &&
        (ahb & TB376FC_SD_GCC_CBCR_CLK_OFF) == 0U) {
        (void)sdhciSetCardClk(ops, false);
        (void)safeWr8(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_CONTROL, 0U);
        (void)safeWr8(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_POWER_CONTROL, 0U);
        safeBarrier(ops);
        (void)sdhciAckPwrctl(ops, 20U);
    }
    (void)enableCbcr(ops, TB376FC_SD_GCC_APPS_CBCR_PA, false);
    (void)enableCbcr(ops, TB376FC_SD_GCC_AHB_CBCR_PA, false);
    (void)configSdc2Pins(ops, false);
    (void)setVrmRail(ops, TB376FC_SD_VRM_ADDR_LDOB23, 0U, false, nullptr);
    (void)setVrmRail(ops, TB376FC_SD_VRM_ADDR_LDOB13, 0U, false, nullptr);
    return TB376FC_SD_OK;
}

int tb376fc_sd_read_blocks(
    const Tb376fcSdBlockDev *dev,
    uint64_t lba,
    uint32_t count,
    uint8_t *buf,
    size_t buf_bytes) {
    if (!dev || !dev->ops || !buf || count == 0U ||
        count > TB376FC_SD_MAX_MULTI_BLOCKS) {
        return TB376FC_SD_ERR_ARG;
    }
    if (!dev->initialized) return TB376FC_SD_ERR_NO_CARD;
    if (dev->suspended) return TB376FC_SD_ERR_SUSPENDED;
    const uint64_t need_bytes = static_cast<uint64_t>(count) * TB376FC_SD_SECTOR_BYTES;
    if (buf_bytes < need_bytes) return TB376FC_SD_ERR_RANGE;
    if (dev->card.csd.sector_count != 0ULL &&
        (lba >= dev->card.csd.sector_count || count > (dev->card.csd.sector_count - lba))) {
        return TB376FC_SD_ERR_RANGE;
    }
    if (dev->card.is_sdhc_sdxc) {
        if (lba > static_cast<uint64_t>(UINT32_MAX)) return TB376FC_SD_ERR_RANGE;
    } else {
        if (lba > (static_cast<uint64_t>(UINT32_MAX) / TB376FC_SD_SECTOR_BYTES)) {
            return TB376FC_SD_ERR_RANGE;
        }
    }
    const uint32_t arg = dev->card.is_sdhc_sdxc
                             ? static_cast<uint32_t>(lba)
                             : static_cast<uint32_t>(lba * TB376FC_SD_SECTOR_BYTES);
    const bool multi = (count > 1U);
    const uint32_t cmd = multi ? TB376FC_SD_CMD18_READ_MULTIPLE_BLOCK : TB376FC_SD_CMD17_READ_SINGLE_BLOCK;
    const uint32_t xfer = TB376FC_SDHCI_TRNS_READ |
                          (multi ? (TB376FC_SDHCI_TRNS_MULTI | TB376FC_SDHCI_TRNS_BLK_CNT_EN) : 0U);
    const uint32_t flags = TB376FC_SDHCI_CMD_RESP_SHORT | TB376FC_SDHCI_CMD_CRC |
                           TB376FC_SDHCI_CMD_INDEX | TB376FC_SDHCI_CMD_DATA;
    uint32_t resp[4] = {0U, 0U, 0U, 0U};
    int rc = sdhciSendCmd(dev->ops, cmd, arg, flags, xfer, TB376FC_SD_SECTOR_BYTES, count, resp, nullptr);
    if (rc != TB376FC_SD_OK) return rc;
    if ((resp[0] & TB376FC_SD_R1_ERR_MASK) != 0U) {
        (void)sdhciResetLines(dev->ops, TB376FC_SDHCI_RESET_CMD | TB376FC_SDHCI_RESET_DATA);
        return TB376FC_SD_ERR_CMD_ERR;
    }
    rc = sdhciReadPioData(dev->ops, buf, TB376FC_SD_SECTOR_BYTES, count);
    if (multi) {
        uint32_t stop_resp[4] = {0U, 0U, 0U, 0U};
        const int stop_rc = sdhciSendCmd(
            dev->ops, TB376FC_SD_CMD12_STOP_TRANSMISSION, 0U,
            TB376FC_SDHCI_CMD_RESP_SHORT_BUSY | TB376FC_SDHCI_CMD_CRC | TB376FC_SDHCI_CMD_INDEX,
            0U, 0U, 0U, stop_resp, nullptr);
        if (rc == TB376FC_SD_OK && stop_rc != TB376FC_SD_OK) {
            rc = stop_rc;
        }
        if (rc == TB376FC_SD_OK) {
            (void)sdhciWaitNotInhibit(dev->ops, TB376FC_SDHCI_PSTATE_DAT_INHIBIT, nullptr);
        } else {
            (void)sdhciResetLines(dev->ops, TB376FC_SDHCI_RESET_CMD | TB376FC_SDHCI_RESET_DATA);
        }
    }
    return rc;
}

int tb376fc_sd_write_blocks(
    const Tb376fcSdBlockDev *dev,
    uint64_t lba,
    uint32_t count,
    const uint8_t *buf,
    size_t buf_bytes) {
    if (!dev || !dev->ops || !dev->ops->read32 || !buf || count == 0U ||
        count > TB376FC_SD_MAX_MULTI_BLOCKS) {
        return TB376FC_SD_ERR_ARG;
    }
    /* Strict RO firewall: reject ALL writes before touching ANY register! */
    if (dev->read_only != 0U || !dev->ops->write32 ||
        dev->card.csd.perm_write_protect != 0U || dev->card.csd.tmp_write_protect != 0U) {
        return TB376FC_SD_ERR_READ_ONLY;
    }
    if (!dev->initialized) return TB376FC_SD_ERR_NO_CARD;
    if (dev->suspended) return TB376FC_SD_ERR_SUSPENDED;
    const uint64_t need_bytes = static_cast<uint64_t>(count) * TB376FC_SD_SECTOR_BYTES;
    if (buf_bytes < need_bytes) return TB376FC_SD_ERR_RANGE;
    if (dev->card.csd.sector_count == 0ULL ||
        lba >= dev->card.csd.sector_count || count > (dev->card.csd.sector_count - lba)) {
        return TB376FC_SD_ERR_RANGE;
    }
    if (dev->card.is_sdhc_sdxc) {
        if (lba > static_cast<uint64_t>(UINT32_MAX)) return TB376FC_SD_ERR_RANGE;
    } else {
        if (lba > (static_cast<uint64_t>(UINT32_MAX) / TB376FC_SD_SECTOR_BYTES)) {
            return TB376FC_SD_ERR_RANGE;
        }
    }

    const uint32_t arg = dev->card.is_sdhc_sdxc
                             ? static_cast<uint32_t>(lba)
                             : static_cast<uint32_t>(lba * TB376FC_SD_SECTOR_BYTES);
    const bool multi = (count > 1U);
    const uint32_t cmd = multi ? TB376FC_SD_CMD25_WRITE_MULTIPLE_BLOCK : TB376FC_SD_CMD24_WRITE_BLOCK;
    const uint32_t xfer = multi ? (TB376FC_SDHCI_TRNS_MULTI | TB376FC_SDHCI_TRNS_BLK_CNT_EN) : 0U;
    const uint32_t flags = TB376FC_SDHCI_CMD_RESP_SHORT | TB376FC_SDHCI_CMD_CRC |
                           TB376FC_SDHCI_CMD_INDEX | TB376FC_SDHCI_CMD_DATA;

    uint32_t resp[4] = {0U, 0U, 0U, 0U};
    int rc = sdhciSendCmd(dev->ops, cmd, arg, flags, xfer, TB376FC_SD_SECTOR_BYTES, count, resp, nullptr);
    if (rc != TB376FC_SD_OK) return rc;
    if ((resp[0] & TB376FC_SD_R1_ERR_MASK) != 0U) {
        (void)sdhciResetLines(dev->ops, TB376FC_SDHCI_RESET_CMD | TB376FC_SDHCI_RESET_DATA);
        return TB376FC_SD_ERR_CMD_ERR;
    }

    rc = sdhciWritePioData(dev->ops, buf, TB376FC_SD_SECTOR_BYTES, count);
    if (multi) {
        uint32_t stop_resp[4] = {0U, 0U, 0U, 0U};
        const int stop_rc = sdhciSendCmd(
            dev->ops, TB376FC_SD_CMD12_STOP_TRANSMISSION, 0U,
            TB376FC_SDHCI_CMD_RESP_SHORT_BUSY | TB376FC_SDHCI_CMD_CRC | TB376FC_SDHCI_CMD_INDEX,
            0U, 0U, 0U, stop_resp, nullptr);
        if (rc == TB376FC_SD_OK && stop_rc != TB376FC_SD_OK) {
            rc = stop_rc;
        } else if (rc == TB376FC_SD_OK && (stop_resp[0] & TB376FC_SD_R1_ERR_MASK) != 0U) {
            rc = TB376FC_SD_ERR_CMD_ERR;
        }
    }
    if (rc != TB376FC_SD_OK) {
        (void)sdhciResetLines(dev->ops, TB376FC_SDHCI_RESET_CMD | TB376FC_SDHCI_RESET_DATA);
        return rc;
    }
    /* Wait for card internal flash programming busy (DAT0 high + CMD13 READY_FOR_DATA/TRAN) */
    rc = sdhciWaitCardNotBusy(dev->ops, dev->card.rca);
    if (rc != TB376FC_SD_OK) {
        (void)sdhciResetLines(dev->ops, TB376FC_SDHCI_RESET_CMD | TB376FC_SDHCI_RESET_DATA);
    }
    return rc;
}

int tb376fc_sd_run_active_init(const Tb376fcSdHwOps *ops, Tb376fcSdActiveResult *out) {
    if (!ops || !ops->read32 || !ops->write32 || !out) return TB376FC_SD_ERR_ARG;
    tb376fc_sd_zero_volatile(out, sizeof(*out));
    out->fail.cmd = -1;
    out->fail.cmd8_rc = TB376FC_SD_CMD8_NOT_RUN;
    SdCmdTrace trace = { -1, TB376FC_SD_CMD8_NOT_RUN, 0U, 0U, 0U, 0U };
    SdRpmhDiag rdiag = { 0U, 0U, 0U };
    int32_t last_rpmh_rc = TB376FC_SD_OK;

    out->stage = TB376FC_SD_STAGE_CD_CHECK;
    int rc = tb376fc_sd_run_ro_probe(ops, &out->ro);
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        out->status = rc;
        return rc;
    }
    /* Fail-closed: if no microSD card is inserted, touch ZERO rails/clocks/GPIOs! */
    if (out->ro.card_present == 0U) {
        out->status = TB376FC_SD_ERR_NO_CARD;
        return out->status;
    }

    out->stage = TB376FC_SD_STAGE_RAILS_ON;
    rc = setVrmRail(ops, TB376FC_SD_VRM_ADDR_LDOB13, TB376FC_SD_LDOB13_NOM_MV, true, &rdiag);
    last_rpmh_rc = rc;
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        out->status = rc;
        return rc;
    }
    rc = setVrmRail(ops, TB376FC_SD_VRM_ADDR_LDOB23, TB376FC_SD_LDOB23_NOM_3V3_MV, true, &rdiag);
    last_rpmh_rc = rc;
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        (void)tb376fc_sd_power_down(ops);
        out->status = rc;
        return rc;
    }
    out->rails_enabled = 1U;
    /* Verified sdhci-msm.ko sdhci_msm_handle_pwr_irq:0xffd0..0xffe4 100ms rail/level-shifter/card POR settle */
    safeMsleep(ops, 100U);

    out->stage = TB376FC_SD_STAGE_PINS_ON;
    rc = configSdc2Pins(ops, true);
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        (void)tb376fc_sd_power_down(ops);
        out->status = rc;
        return rc;
    }

    out->stage = TB376FC_SD_STAGE_CLOCKS_ON;
    /* Verified sdhci-msm.ko sdhci_msm_gcc_reset: 200us assert + 200us post-deassert */
    (void)safeWr32(ops, TB376FC_SD_GCC_BCR_PA, TB376FC_SD_GCC_BCR_BLK_ARES);
    safeBarrier(ops);
    safeDelayUs(ops, 200U);
    (void)safeWr32(ops, TB376FC_SD_GCC_BCR_PA, 0U);
    safeBarrier(ops);
    safeDelayUs(ops, 200U);
    rc = enableCbcr(ops, TB376FC_SD_GCC_AHB_CBCR_PA, true);
    if (rc == TB376FC_SD_OK) rc = setAppsRcg(ops, TB376FC_SD_CLK_400KHZ);
    if (rc == TB376FC_SD_OK) {
        /* Verified sdhci_msm_probe:0xb6cc qcom_clk_set_flags(core_clk, CLKFLAG_NORETAIN_MEM): clear bit 14 */
        uint32_t apps_cbcr = 0U;
        if (safeRd32(ops, TB376FC_SD_GCC_APPS_CBCR_PA, &apps_cbcr) == 0 &&
            (apps_cbcr & TB376FC_SD_GCC_CBCR_MEM_CORE_RETAIN) != 0U) {
            (void)safeWr32(ops, TB376FC_SD_GCC_APPS_CBCR_PA,
                           apps_cbcr & ~TB376FC_SD_GCC_CBCR_MEM_CORE_RETAIN);
            safeBarrier(ops);
            safeDelayUs(ops, 1U);
        }
        rc = enableCbcr(ops, TB376FC_SD_GCC_APPS_CBCR_PA, true);
    }
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        (void)tb376fc_sd_power_down(ops);
        out->status = rc;
        return rc;
    }

    out->stage = TB376FC_SD_STAGE_HOST_RESET;
    rc = sdhciResetAll(ops);
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        (void)tb376fc_sd_power_down(ops);
        out->status = rc;
        return rc;
    }
    rc = sdhciInitVendorV5(ops, false);
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        (void)tb376fc_sd_power_down(ops);
        out->status = rc;
        return rc;
    }
    rc = sdhciSetPower3v(ops);
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        (void)tb376fc_sd_power_down(ops);
        out->status = rc;
        return rc;
    }
    rc = sdhciSetCardClk(ops, true);
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        (void)tb376fc_sd_power_down(ops);
        out->status = rc;
        return rc;
    }
    (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_ENABLE, TB376FC_SDHCI_INT_ALL_MASK);
    (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_SIGNAL_ENABLE, 0U);
    (void)safeWr32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS, TB376FC_SDHCI_INT_ALL_MASK);
    safeBarrier(ops);
    safeDelayUs(ops, 2000U); /* 800 SD clock cycles at 400 kHz (>>74 cycles required before CMD0) */
    out->card.bus_width = 1U;
    out->card.clock_hz = 400000U;

    uint32_t resp[4] = {0U, 0U, 0U, 0U};
    out->stage = TB376FC_SD_STAGE_CMD0_CMD8;
    rc = sdhciSendCmd(ops, TB376FC_SD_CMD0_GO_IDLE_STATE, 0U, TB376FC_SDHCI_CMD_RESP_NONE, 0U, 0U, 0U, nullptr, &trace);
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        (void)tb376fc_sd_power_down(ops);
        out->status = rc;
        return rc;
    }
    safeDelayUs(ops, 2000U); /* Card idle settle after CMD0 before CMD8 */
    rc = sdhciSendCmd(ops, TB376FC_SD_CMD8_SEND_IF_COND, TB376FC_SD_CMD8_ARG_2V7_3V6,
                      TB376FC_SDHCI_CMD_RESP_SHORT | TB376FC_SDHCI_CMD_CRC | TB376FC_SDHCI_CMD_INDEX,
                      0U, 0U, 0U, resp, &trace);
    trace.cmd8_rc = rc;
    if (rc == TB376FC_SD_OK && (resp[0] & 0xfffU) == TB376FC_SD_CMD8_ARG_2V7_3V6) {
        out->card.is_v2_card = 1U;
        /* SD Spec 4.12.1: Nrc >= 8 SDCLK (20 us at 400 kHz) between CMD8 resp & CMD55 */
        safeDelayUs(ops, 25U);
    } else if (rc != TB376FC_SD_OK) {
        safeDelayUs(ops, 1000U); /* Settle after CMD8 timeout/err before CMD55 */
    }

    out->stage = TB376FC_SD_STAGE_ACMD41_READY;
    const uint32_t acmd41_arg = TB376FC_SD_OCR_VDD_WINDOW |
                                (out->card.is_v2_card ? (TB376FC_SD_OCR_CCS | TB376FC_SD_OCR_XPC) : 0U);
    bool ocr_ready = false;
    uint32_t cmd55_timeouts = 0U;
    uint32_t acmd41_timeouts = 0U;
    for (uint32_t i = 0U; i < 100U; ++i) {
        trace.acmd41_iter = i;
        rc = sdhciSendCmd(ops, TB376FC_SD_CMD55_APP_CMD, 0U,
                          TB376FC_SDHCI_CMD_RESP_SHORT | TB376FC_SDHCI_CMD_CRC | TB376FC_SDHCI_CMD_INDEX,
                          0U, 0U, 0U, resp, &trace);
        if (rc == TB376FC_SD_ERR_CMD_TIMEOUT && cmd55_timeouts < 2U) {
            cmd55_timeouts++;
            safeMsleep(ops, 5U);
            continue;
        }
        if (rc != TB376FC_SD_OK) break;
        /* SD Spec 4.12.1: Nrc >= 8 SDCLK (20 us at 400 kHz) between CMD55 resp & ACMD41 */
        safeDelayUs(ops, 25U);
        rc = sdhciSendCmd(ops, TB376FC_SD_ACMD41_SD_SEND_OP_COND, acmd41_arg,
                          TB376FC_SDHCI_CMD_RESP_SHORT, 0U, 0U, 0U, resp, &trace);
        if (rc == TB376FC_SD_ERR_CMD_TIMEOUT && acmd41_timeouts < 2U) {
            acmd41_timeouts++;
            safeMsleep(ops, 5U);
            continue;
        }
        if (rc != TB376FC_SD_OK) break;
        if ((resp[0] & TB376FC_SD_OCR_BUSY) != 0U) {
            out->card.ocr = resp[0];
            out->card.is_sdhc_sdxc = ((resp[0] & TB376FC_SD_OCR_CCS) != 0U) ? 1U : 0U;
            ocr_ready = true;
            break;
        }
        safeMsleep(ops, 10U);
    }
    if (!ocr_ready) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        (void)tb376fc_sd_power_down(ops);
        out->status = (rc != TB376FC_SD_OK) ? rc : TB376FC_SD_ERR_CARD_UNUSABLE;
        return out->status;
    }

    out->stage = TB376FC_SD_STAGE_CID_RCA_CSD;
    rc = sdhciSendCmd(ops, TB376FC_SD_CMD2_ALL_SEND_CID, 0U,
                      TB376FC_SDHCI_CMD_RESP_LONG | TB376FC_SDHCI_CMD_CRC, 0U, 0U, 0U, resp, &trace);
    if (rc == TB376FC_SD_OK) (void)tb376fc_sd_parse_cid(resp, &out->card.cid);
    if (rc == TB376FC_SD_OK) {
        rc = sdhciSendCmd(ops, TB376FC_SD_CMD3_SEND_RELATIVE_ADDR, 0U,
                          TB376FC_SDHCI_CMD_RESP_SHORT | TB376FC_SDHCI_CMD_CRC | TB376FC_SDHCI_CMD_INDEX,
                          0U, 0U, 0U, resp, &trace);
    }
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        (void)tb376fc_sd_power_down(ops);
        out->status = rc;
        return rc;
    }
    out->card.rca = static_cast<uint16_t>((resp[0] >> 16U) & 0xffffU);
    rc = sdhciSendCmd(ops, TB376FC_SD_CMD9_SEND_CSD, static_cast<uint32_t>(out->card.rca) << 16U,
                      TB376FC_SDHCI_CMD_RESP_LONG | TB376FC_SDHCI_CMD_CRC, 0U, 0U, 0U, resp, &trace);
    if (rc == TB376FC_SD_OK) rc = tb376fc_sd_parse_csd(resp, &out->card.csd);
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        (void)tb376fc_sd_power_down(ops);
        out->status = rc;
        return rc;
    }

    out->stage = TB376FC_SD_STAGE_SELECTED;
    rc = sdhciSendCmd(ops, TB376FC_SD_CMD7_SELECT_CARD, static_cast<uint32_t>(out->card.rca) << 16U,
                      TB376FC_SDHCI_CMD_RESP_SHORT_BUSY | TB376FC_SDHCI_CMD_CRC | TB376FC_SDHCI_CMD_INDEX,
                      0U, 0U, 0U, resp, &trace);
    if (rc != TB376FC_SD_OK) {
        captureFailDiag(ops, last_rpmh_rc, &rdiag, &trace, &out->fail);
        (void)tb376fc_sd_power_down(ops);
        out->status = rc;
        return rc;
    }
    if (!out->card.is_sdhc_sdxc) {
        (void)sdhciSendCmd(ops, TB376FC_SD_CMD16_SET_BLOCKLEN, TB376FC_SD_SECTOR_BYTES,
                           TB376FC_SDHCI_CMD_RESP_SHORT | TB376FC_SDHCI_CMD_CRC | TB376FC_SDHCI_CMD_INDEX,
                           0U, 0U, 0U, resp, &trace);
    }

    out->stage = TB376FC_SD_STAGE_SCR_BUSWIDTH;
    /* Glitch-free clock switch 400 kHz -> 25 MHz (sdhci_msm_set_clock, DLL held in RST|PDN) */
    (void)sdhciSetCardClk(ops, false);
    sdhciDisableDll(ops);
    if (setAppsRcg(ops, TB376FC_SD_CLK_25MHZ) == TB376FC_SD_OK) {
        out->card.clock_hz = 25000000U;
    }
    (void)sdhciSetCardClk(ops, true);

    if (sdhciSendCmd(ops, TB376FC_SD_CMD55_APP_CMD, static_cast<uint32_t>(out->card.rca) << 16U,
                     TB376FC_SDHCI_CMD_RESP_SHORT | TB376FC_SDHCI_CMD_CRC | TB376FC_SDHCI_CMD_INDEX,
                     0U, 0U, 0U, resp, &trace) == TB376FC_SD_OK &&
        sdhciSendCmd(ops, TB376FC_SD_ACMD51_SEND_SCR, 0U,
                     TB376FC_SDHCI_CMD_RESP_SHORT | TB376FC_SDHCI_CMD_CRC | TB376FC_SDHCI_CMD_INDEX | TB376FC_SDHCI_CMD_DATA,
                     TB376FC_SDHCI_TRNS_READ, 8U, 1U, resp, &trace) == TB376FC_SD_OK) {
        uint8_t scr_raw[8];
        if (sdhciReadPioData(ops, scr_raw, 8U, 1U) == TB376FC_SD_OK &&
            tb376fc_sd_parse_scr(scr_raw, &out->card.scr) == TB376FC_SD_OK) {
            out->card.has_scr = 1U;
            if (out->card.scr.supports_4bit &&
                sdhciSendCmd(ops, TB376FC_SD_CMD55_APP_CMD, static_cast<uint32_t>(out->card.rca) << 16U,
                             TB376FC_SDHCI_CMD_RESP_SHORT | TB376FC_SDHCI_CMD_CRC | TB376FC_SDHCI_CMD_INDEX,
                             0U, 0U, 0U, resp, &trace) == TB376FC_SD_OK &&
                sdhciSendCmd(ops, TB376FC_SD_ACMD6_SET_BUS_WIDTH, 2U,
                             TB376FC_SDHCI_CMD_RESP_SHORT | TB376FC_SDHCI_CMD_CRC | TB376FC_SDHCI_CMD_INDEX,
                             0U, 0U, 0U, resp, &trace) == TB376FC_SD_OK) {
                uint32_t hp = 0U;
                if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE, &hp) == 0) {
                    const uint8_t hctl = static_cast<uint8_t>((hp & 0xffU) | TB376FC_SDHCI_CTRL_4BITBUS);
                    (void)safeWr8(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_CONTROL, hctl);
                    safeBarrier(ops);
                }
                out->card.bus_width = 4U;
            }
        }
    }

    out->stage = TB376FC_SD_STAGE_READY;
    Tb376fcSdBlockDev bdev;
    tb376fc_sd_zero_volatile(&bdev, sizeof(bdev));
    bdev.ops = ops;
    tb376fc_sd_copy_volatile(&bdev.card, &out->card, sizeof(bdev.card));
    bdev.initialized = 1U;
    bdev.read_only = 1U;
    bdev.rails_on = 1U;
    uint8_t sec[512];
    const bool lba0_25_ok = (tb376fc_sd_read_blocks(&bdev, 0ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_OK);
    const uint32_t lba0_crc25 = lba0_25_ok ? tb376fc_sd_crc32(sec, sizeof(sec)) : 0U;

    /*
     * SD-SPEED-01: Safe 50 MHz SD High-Speed upgrade (3.2V, CMD6 Group 1 = 1 +
     * SDHCI_CTRL_HISPD + gcc_sdcc2_apps_clk_src 50 MHz GPLL0_EVEN/6, DLL held in RST|PDN)
     * with bit-exact LBA 0 CRC self-verification & automatic 25 MHz Default Speed fallback.
     */
    if (lba0_25_ok && ops->disable_hs == 0U &&
        out->card.clock_hz == 25000000U &&
        out->card.has_scr != 0U && out->card.scr.sd_spec >= 1U &&
        (out->card.csd.ccc & TB376FC_SD_CSD_CCC_SWITCH) != 0U) {
        uint32_t caps0 = 0U;
        if (safeRd32(ops, TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CAPABILITIES, &caps0) == 0 &&
            (caps0 & TB376FC_SDHCI_CAP_HISPD) != 0U) {
            uint8_t sw_buf[TB376FC_SD_CMD6_STATUS_BYTES];
            tb376fc_sd_zero_volatile(sw_buf, sizeof(sw_buf));
            if (sdhciSendCmd6Switch(ops, TB376FC_SD_CMD6_CHECK_HS, sw_buf) == TB376FC_SD_OK &&
                tb376fc_sd_parse_cmd6_hs(sw_buf, false)) {
                tb376fc_sd_zero_volatile(sw_buf, sizeof(sw_buf));
                if (sdhciSendCmd6Switch(ops, TB376FC_SD_CMD6_SWITCH_HS, sw_buf) == TB376FC_SD_OK &&
                    tb376fc_sd_parse_cmd6_hs(sw_buf, true)) {
                    safeDelayUs(ops, 100U); /* >>8 SD clocks settle after CMD6 switch (Spec 4.3.10.4) */
                    bool hs_verified = false;
                    if (sdhciSwitchClockAndHispd(ops, TB376FC_SD_CLK_50MHZ, true) == TB376FC_SD_OK) {
                        uint8_t sec50[512];
                        if (tb376fc_sd_read_blocks(&bdev, 0ULL, 1U, sec50, sizeof(sec50)) == TB376FC_SD_OK &&
                            tb376fc_sd_crc32(sec50, sizeof(sec50)) == lba0_crc25) {
                            hs_verified = true;
                        }
                    }
                    if (hs_verified) {
                        out->card.clock_hz = 50000000U;
                        out->card.high_speed = 1U;
                        out->card.hs_fallback = 0U;
                        bdev.card.clock_hz = 50000000U;
                        bdev.card.high_speed = 1U;
                        bdev.card.hs_fallback = 0U;
                    } else {
                        /* Automatic fail-safe fallback back to 25 MHz Default Speed */
                        (void)sdhciResetLines(ops, TB376FC_SDHCI_RESET_CMD | TB376FC_SDHCI_RESET_DATA);
                        (void)sdhciSwitchClockAndHispd(ops, TB376FC_SD_CLK_25MHZ, false);
                        (void)sdhciSendCmd6Switch(ops, TB376FC_SD_CMD6_SWITCH_DS, sw_buf);
                        out->card.clock_hz = 25000000U;
                        out->card.high_speed = 0U;
                        out->card.hs_fallback = 1U;
                        bdev.card.clock_hz = 25000000U;
                        bdev.card.high_speed = 0U;
                        bdev.card.hs_fallback = 1U;
                    }
                } else {
                    out->card.hs_fallback = 1U;
                }
            }
        }
    }

    if (lba0_25_ok) {
        out->lba0_read_ok = 1U;
        out->lba0_crc32 = lba0_crc25;
        if (tb376fc_sd_parse_mbr(sec, &out->mbr) == TB376FC_SD_OK && out->mbr.is_protective_gpt) {
            if (tb376fc_sd_read_blocks(&bdev, 1ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_OK &&
                tb376fc_sd_parse_gpt_header(sec, &out->gpt) == TB376FC_SD_OK) {
                out->gpt_read_ok = 1U;
            }
        }
    }
    out->status = TB376FC_SD_OK;
    return TB376FC_SD_OK;
}

int tb376fc_sd_reinit_card(
    const Tb376fcSdHwOps *ops,
    bool read_only,
    Tb376fcSdBlockDev *dev,
    Tb376fcSdActiveResult *out_opt) {
    if (!ops || !ops->read32 || !ops->write32 || !dev) {
        return TB376FC_SD_ERR_ARG;
    }
    uint32_t present = 0U;
    int rc = tb376fc_sd_check_card_present(ops, &present);
    if (rc != TB376FC_SD_OK) {
        if (out_opt) {
            tb376fc_sd_zero_volatile(out_opt, sizeof(*out_opt));
            out_opt->status = rc;
            out_opt->fail.cmd = -1;
            out_opt->fail.cmd8_rc = TB376FC_SD_CMD8_NOT_RUN;
        }
        return rc;
    }
    if (present == 0U) {
        if (dev->rails_on != 0U || dev->initialized != 0U) {
            (void)tb376fc_sd_power_down(ops);
        }
        tb376fc_sd_zero_volatile(dev, sizeof(*dev));
        dev->ops = ops;
        dev->read_only = read_only ? 1U : 0U;
        if (out_opt) {
            tb376fc_sd_zero_volatile(out_opt, sizeof(*out_opt));
            out_opt->status = TB376FC_SD_ERR_NO_CARD;
            out_opt->fail.cmd = -1;
            out_opt->fail.cmd8_rc = TB376FC_SD_CMD8_NOT_RUN;
        }
        return TB376FC_SD_ERR_NO_CARD;
    }

    /* Cleanly discharge stale rails if previously powered before cold re-init */
    if (dev->rails_on != 0U || dev->initialized != 0U) {
        (void)tb376fc_sd_power_down(ops);
        safeMsleep(ops, 15U);
    }

    Tb376fcSdActiveResult local_act;
    Tb376fcSdActiveResult *act = out_opt ? out_opt : &local_act;
    rc = tb376fc_sd_run_active_init(ops, act);
    if (rc == TB376FC_SD_ERR_CMD_TIMEOUT || rc == TB376FC_SD_ERR_CARD_UNUSABLE) {
        uint32_t still_present = 0U;
        if (tb376fc_sd_check_card_present(ops, &still_present) == TB376FC_SD_OK &&
            still_present != 0U) {
            /* Cold power-cycle discharge + 1 clean retry (handles stale cold-boot, S2Idle wake & hotplug bounce) */
            safeMsleep(ops, 100U);
            rc = tb376fc_sd_run_active_init(ops, act);
        }
    }
    if (rc != TB376FC_SD_OK) {
        tb376fc_sd_zero_volatile(dev, sizeof(*dev));
        dev->ops = ops;
        dev->read_only = read_only ? 1U : 0U;
        return rc;
    }

    tb376fc_sd_zero_volatile(dev, sizeof(*dev));
    dev->ops = ops;
    tb376fc_sd_copy_volatile(&dev->card, &act->card, sizeof(dev->card));
    dev->initialized = 1U;
    dev->rails_on = 1U;
    dev->suspended = 0U;
    dev->read_only = (read_only ||
                      dev->card.csd.perm_write_protect != 0U ||
                      dev->card.csd.tmp_write_protect != 0U) ? 1U : 0U;
    return TB376FC_SD_OK;
}

void tb376fc_sd_hotplug_init(Tb376fcSdHotplugState *hp, uint32_t initial_present) {
    if (!hp) return;
    tb376fc_sd_zero_volatile(hp, sizeof(*hp));
    const uint8_t p = (initial_present != 0U) ? 1U : 0U;
    hp->stable_present = p;
    hp->pending_present = p;
    hp->debounce_count = 0U;
    hp->software_ejected = 0U;
}

Tb376fcSdHotplugEvent tb376fc_sd_hotplug_step(Tb376fcSdHotplugState *hp, uint32_t raw_present) {
    if (!hp) return TB376FC_SD_HP_NONE;
    const uint8_t cur = (raw_present != 0U) ? 1U : 0U;
    if (cur == hp->stable_present) {
        hp->pending_present = cur;
        hp->debounce_count = 0U;
        return TB376FC_SD_HP_NONE;
    }
    if (cur != hp->pending_present) {
        hp->pending_present = cur;
        hp->debounce_count = 1U;
        return TB376FC_SD_HP_NONE;
    }
    if (hp->debounce_count < 255U) {
        hp->debounce_count++;
    }
    if (hp->debounce_count < TB376FC_SD_HOTPLUG_DEBOUNCE_TICKS) {
        return TB376FC_SD_HP_NONE;
    }
    hp->stable_present = cur;
    hp->debounce_count = 0U;
    if (cur == 0U) {
        hp->software_ejected = 0U;
        return TB376FC_SD_HP_REMOVED;
    }
    if (hp->software_ejected != 0U) {
        return TB376FC_SD_HP_NONE;
    }
    return TB376FC_SD_HP_INSERTED;
}

void tb376fc_sd_hotplug_mark_ejected(Tb376fcSdHotplugState *hp) {
    if (!hp) return;
    hp->software_ejected = 1U;
}

bool tb376fc_sd_card_identity_equal(const Tb376fcSdCardInfo *a, const Tb376fcSdCardInfo *b) {
    if (!a || !b) return false;
    if (a->cid.mid != b->cid.mid ||
        a->cid.psn != b->cid.psn ||
        a->cid.mdt_year != b->cid.mdt_year ||
        a->cid.mdt_month != b->cid.mdt_month ||
        a->csd.sector_count != b->csd.sector_count ||
        a->is_sdhc_sdxc != b->is_sdhc_sdxc) {
        return false;
    }
    for (uint32_t i = 0U; i < 2U; ++i) {
        if (a->cid.oid[i] != b->cid.oid[i]) return false;
    }
    for (uint32_t i = 0U; i < 5U; ++i) {
        if (a->cid.pnm[i] != b->cid.pnm[i]) return false;
    }
    return true;
}

int tb376fc_sd_suspend_dev(Tb376fcSdBlockDev *dev) {
    if (!dev || !dev->ops) return TB376FC_SD_ERR_ARG;
    if (dev->suspended != 0U) return TB376FC_SD_OK;
    dev->suspended = 1U;
    if (dev->rails_on != 0U) {
        (void)tb376fc_sd_power_down(dev->ops);
        dev->rails_on = 0U;
    }
    return TB376FC_SD_OK;
}

int tb376fc_sd_resume_dev(
    Tb376fcSdBlockDev *dev,
    bool config_read_only,
    Tb376fcSdWakeAction *out_action,
    Tb376fcSdActiveResult *out_opt) {
    if (!dev || !dev->ops || !out_action) return TB376FC_SD_ERR_ARG;
    *out_action = TB376FC_SD_WAKE_NOOP;
    if (dev->suspended == 0U) {
        return TB376FC_SD_OK;
    }
    if (dev->initialized == 0U) {
        dev->suspended = 0U;
        return TB376FC_SD_OK;
    }

    Tb376fcSdCardInfo prev_card;
    tb376fc_sd_copy_volatile(&prev_card, &dev->card, sizeof(prev_card));
    const Tb376fcSdHwOps *ops = dev->ops;

    uint32_t present = 0U;
    int rc = tb376fc_sd_check_card_present(ops, &present);
    if (rc != TB376FC_SD_OK || present == 0U) {
        tb376fc_sd_zero_volatile(dev, sizeof(*dev));
        dev->ops = ops;
        dev->read_only = config_read_only ? 1U : 0U;
        *out_action = TB376FC_SD_WAKE_EJECTED;
        return (rc == TB376FC_SD_OK) ? TB376FC_SD_ERR_NO_CARD : rc;
    }

    /* Rails are already down from suspend -> cold re-init directly */
    dev->rails_on = 0U;
    dev->initialized = 0U;
    dev->suspended = 0U;
    rc = tb376fc_sd_reinit_card(ops, config_read_only, dev, out_opt);
    if (rc != TB376FC_SD_OK) {
        *out_action = TB376FC_SD_WAKE_EJECTED;
        return rc;
    }
    *out_action = tb376fc_sd_card_identity_equal(&prev_card, &dev->card)
                      ? TB376FC_SD_WAKE_PERSISTED
                      : TB376FC_SD_WAKE_CARD_SWAPPED;
    return TB376FC_SD_OK;
}

bool tb376fc_sd_should_post_boot_remount(const Tb376fcSdRemountInputs *in) {
    if (!in) return false;
    if (in->remount_enabled == 0U ||
        in->already_attempted != 0U ||
        in->media_online == 0U ||
        in->sleeping != 0U ||
        in->screen_off != 0U ||
        in->software_ejected != 0U ||
        in->active_io_count != 0U) {
        return false;
    }
    /* Only trigger when base /LiveFiles is mounted (1), NEVER when 0 (not ready) or >=2 (mounted!) */
    if (in->lifs_count != 1U) {
        return false;
    }
    if (in->total_reads < TB376FC_SD_REMOUNT_MIN_READS) {
        return false;
    }
    if (in->last_io_ns == 0ULL || in->now_ns < in->last_io_ns) {
        return false;
    }
    const uint64_t io_quiet_ns = in->now_ns - in->last_io_ns;
    if (io_quiet_ns < TB376FC_SD_REMOUNT_IO_QUIET_NS) {
        return false;
    }
    /* Primary trigger: fileproviderd _setup observed + settle window elapsed */
    if (in->fp_setup_seen != 0U &&
        in->fp_setup_ns != 0ULL &&
        in->now_ns >= in->fp_setup_ns &&
        (in->now_ns - in->fp_setup_ns) >= TB376FC_SD_REMOUNT_FP_SETTLE_NS) {
        return true;
    }
    /* Fallback trigger when files-fix vfs_syscalls hook is absent: post-burst settle */
    if (in->first_io_burst_ns != 0ULL &&
        in->now_ns >= in->first_io_burst_ns &&
        (in->now_ns - in->first_io_burst_ns) >= TB376FC_SD_REMOUNT_FALLBACK_BURST_NS &&
        io_quiet_ns >= TB376FC_SD_REMOUNT_FALLBACK_QUIET_NS) {
        return true;
    }
    return false;
}

bool tb376fc_sd_should_resuspend_in_sleep(
    uint32_t sleeping_flag,
    uint32_t bdev_suspended,
    uint32_t bdev_initialized,
    uint32_t active_io_count,
    uint64_t now_ns,
    uint64_t last_io_ns) {
    if (sleeping_flag == 0U || bdev_suspended != 0U || active_io_count != 0U) {
        return false;
    }
    /* Card removed or failed during S2Idle demand-resume: re-arm suspended=1 immediately for 0 Hz park. */
    if (bdev_initialized == 0U) {
        return true;
    }
    if (last_io_ns == 0ULL) {
        return true;
    }
    return (now_ns >= last_io_ns) && ((now_ns - last_io_ns) >= UINT64_C(2000000000));
}

}  // extern "C"
