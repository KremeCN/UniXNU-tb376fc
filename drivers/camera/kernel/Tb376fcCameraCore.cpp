/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP, Titan 975)
 * (Phase 1 + Phase 2A) — Pure Portable Core Engine.
 *
 * Compiled BOTH into host ASan+UBSan (`test_cam_a7_camera`) AND into arm64e XNU
 * (`Tb376fcCamera` with `-mgeneral-regs-only -fno-builtin -fno-stack-protector`).
 *
 * ZERO FP/SIMD, ZERO dc zva, ZERO libc builtins, ZERO static mutable __DATA!
 */
#include "Tb376fcCamera.h"

extern "C" {
#if defined(__APPLE__)
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak_import));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak_import));
#else
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak));
#endif
}

namespace {

constexpr uint32_t kPollLimitShort  = 2000U;
constexpr uint32_t kPollLimitDma    = 500U;   /* 500 * 1 ms = 500 ms (< 2 s watchdog) */

static bool rangesOverlapU64(uint64_t aStart, uint64_t aEnd, uint64_t bStart, uint64_t bEnd) {
    return (aStart < bEnd) && (bStart < aEnd);
}

static void doBarrier(const Tb376fcCamHwOps *ops) {
    if (ops && ops->barrier) {
        ops->barrier(ops->ctx);
    }
}

static void doUdelay(const Tb376fcCamHwOps *ops, uint32_t us) {
    if (ops && ops->udelay && us > 0U) {
        ops->udelay(ops->ctx, us);
    }
}

static void doMsleep(const Tb376fcCamHwOps *ops, uint32_t ms) {
    if (ops && ops->msleep && ms > 0U) {
        ops->msleep(ops->ctx, ms);
    }
}

static uint64_t doNowNs(const Tb376fcCamHwOps *ops) {
    return (ops && ops->now_ns) ? ops->now_ns(ops->ctx) : 0ULL;
}

static bool doSleepRequested(const Tb376fcCamHwOps *ops) {
    return (ops && ops->sleep_requested) ? ops->sleep_requested(ops->ctx) : false;
}

static void doCheckpoint(const Tb376fcCamHwOps *ops, uint32_t step, uint32_t val) {
    if (ops && ops->checkpoint) {
        ops->checkpoint(ops->ctx, step, val);
    }
}

static int safeRead32(const Tb376fcCamHwOps *ops, uint64_t pa, uint32_t *outVal) {
    if (!ops || !ops->read32 || !outVal || (pa & 3ULL) != 0ULL) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (tb376fc_cam_is_forbidden_pa(pa, 4ULL)) {
        return TB376FC_CAM_ERR_FORBIDDEN_PA;
    }
    return (ops->read32(ops->ctx, pa, outVal) == 0) ? TB376FC_CAM_OK : TB376FC_CAM_ERR_MMIO;
}

static int safeWrite32(const Tb376fcCamHwOps *ops, uint64_t pa, uint32_t val) {
    if (!ops || !ops->write32 || (pa & 3ULL) != 0ULL) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (tb376fc_cam_is_forbidden_pa(pa, 4ULL)) {
        return TB376FC_CAM_ERR_FORBIDDEN_PA;
    }
    return (ops->write32(ops->ctx, pa, val) == 0) ? TB376FC_CAM_OK : TB376FC_CAM_ERR_MMIO;
}

static int checkWatchdogAndSleep(const Tb376fcCamHwOps *ops, uint64_t startNs) {
    if (doSleepRequested(ops)) {
        return TB376FC_CAM_ERR_SLEEP_ABORT;
    }
    if (tb376fc_cam_watchdog_expired(startNs, doNowNs(ops))) {
        return TB376FC_CAM_ERR_WATCHDOG;
    }
    return TB376FC_CAM_OK;
}

static int pollMaskEq(
    const Tb376fcCamHwOps *ops,
    uint64_t pa,
    uint32_t mask,
    uint32_t expect,
    uint32_t tries,
    uint32_t stepUs) {
    for (uint32_t i = 0U; i < tries; ++i) {
        uint32_t v = 0U;
        const int rc = safeRead32(ops, pa, &v);
        if (rc != TB376FC_CAM_OK) {
            return rc;
        }
        if ((v & mask) == expect) {
            return TB376FC_CAM_OK;
        }
        doUdelay(ops, stepUs);
    }
    return TB376FC_CAM_ERR_CLOCK;
}

static int cbcrEnable(const Tb376fcCamHwOps *ops, uint64_t pa) {
    uint32_t v = 0U;
    int rc = safeRead32(ops, pa, &v);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    rc = safeWrite32(ops, pa, v | TB376FC_CAM_CBCR_CLK_ENABLE);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    doBarrier(ops);
    return pollMaskEq(ops, pa, TB376FC_CAM_CBCR_CLK_OFF, 0U, kPollLimitShort, 2U);
}

static int cbcrDisable(const Tb376fcCamHwOps *ops, uint64_t pa) {
    uint32_t v = 0U;
    int rc = safeRead32(ops, pa, &v);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    rc = safeWrite32(ops, pa, v & ~TB376FC_CAM_CBCR_CLK_ENABLE);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    doBarrier(ops);
    return pollMaskEq(ops, pa, TB376FC_CAM_CBCR_CLK_OFF, TB376FC_CAM_CBCR_CLK_OFF, kPollLimitShort, 2U);
}

static int rcg2Configure(
    const Tb376fcCamHwOps *ops,
    uint64_t cmdRcgrPa,
    uint32_t cfgSrcSel,
    uint32_t hidDiv,
    uint32_t m,
    uint32_t n) {
    uint32_t cfg = ((cfgSrcSel & 0x7U) << TB376FC_CAM_RCG_CFG_SRC_SHIFT) | (hidDiv & 0x1fU);
    if (n != 0U) {
        const uint32_t mReg = m & 0xffU;
        const uint32_t nReg = (~(n - m)) & 0xffU;
        const uint32_t dReg = (~n) & 0xffU;
        cfg |= TB376FC_CAM_RCG_CFG_MODE_DUAL_EDGE;
        if (safeWrite32(ops, cmdRcgrPa + 0x08ULL, mReg) != TB376FC_CAM_OK ||
            safeWrite32(ops, cmdRcgrPa + 0x0cULL, nReg) != TB376FC_CAM_OK ||
            safeWrite32(ops, cmdRcgrPa + 0x10ULL, dReg) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_CLOCK;
        }
    }
    if (safeWrite32(ops, cmdRcgrPa + 0x04ULL, cfg) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_CLOCK;
    }
    doBarrier(ops);
    uint32_t cmd = 0U;
    if (safeRead32(ops, cmdRcgrPa, &cmd) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_CLOCK;
    }
    if (safeWrite32(ops, cmdRcgrPa, cmd | TB376FC_CAM_RCG_CMD_UPDATE) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_CLOCK;
    }
    doBarrier(ops);
    return pollMaskEq(ops, cmdRcgrPa, TB376FC_CAM_RCG_CMD_UPDATE, 0U, kPollLimitShort, 2U);
}

static bool rpmhWaitEq(const Tb376fcCamHwOps *ops, uint64_t pa, uint32_t expected, uint32_t maxTries) {
    for (uint32_t i = 0U; i < maxTries; ++i) {
        uint32_t v = 0U;
        if (safeRead32(ops, pa, &v) == TB376FC_CAM_OK && v == expected) {
            return true;
        }
        doUdelay(ops, 1U);
    }
    return false;
}

static volatile uint32_t gCamRpmhDiag = 0U;

extern "C" uint32_t tb376fc_cam_last_rpmh_diag(void) { return gCamRpmhDiag; }

/* Silicon-verified SM8735P Apps RSC DRV2 Active TCS Sender (exact qcom_rpmh.ko sequence):
 *   - Scans all 3 active TCS slots (0..2), preferring slots with BOTH STAT[0]==1 AND CTRL.TRIGGER==0
 *     so we never stomp an in-flight TCS; falls back to STAT[0]==1 after 1 ms for stale bootloader bits.
 *   - Delays 20 us after TRIGGER + DSB before first status read to prevent stale-IDLE abort race.
 *   - Requires BOTH STAT[0]==1 AND no command stuck in (ISSUED && !COMPL) AND positive completion
 *     ((DRV_IRQ_STATUS & tcsMask) != 0 || complCnt == count, or >= 500 us continuous idle fallback),
 *     re-confirms idle 5 us later, then executes full tcs_tx_done teardown. */
static void rpmhRestoreIrqBit(
    const Tb376fcCamHwOps *ops,
    uint64_t irqBase,
    uint32_t tcsMask,
    uint32_t origIrqBit) {
    uint32_t cur = 0U;
    if (safeRead32(ops, irqBase + 0x00ULL, &cur) == TB376FC_CAM_OK) {
        const uint32_t next = (origIrqBit != 0U) ? (cur | tcsMask) : (cur & ~tcsMask);
        (void)safeWrite32(ops, irqBase + 0x00ULL, next);
    }
}

static int rpmhSendActiveBatch(
    const Tb376fcCamHwOps *ops,
    const uint32_t *addrs,
    const uint32_t *datas,
    const bool *waits,
    size_t count) {
    if (!ops || !addrs || !datas || !waits || count == 0U || count > 8U) {
        return TB376FC_CAM_ERR_ARG;
    }
    /* Mandatory firewall: validate EVERY RPMh command before touching RSC MMIO */
    for (size_t i = 0U; i < count; ++i) {
        const int vrc = tb376fc_cam_rpmh_validate_write(addrs[i], datas[i]);
        if (vrc != TB376FC_CAM_OK) {
            return vrc;
        }
    }

    if (tb376fc_rpmh_drv2_lock) {
        tb376fc_rpmh_drv2_lock();
    }

    int rc = TB376FC_CAM_ERR_RPMH;
    uint32_t rscId = 0U;
    if (safeRead32(ops, TB376FC_CAM_RPMH_RSC_BASE, &rscId) != TB376FC_CAM_OK ||
        rscId == 0U || rscId == 0xffffffffU) {
        goto unlock_out;
    }
    {
        const uint32_t major      = (rscId >> 16) & 0xffU;
        const uint32_t cmdStride  = (major > 2U) ? 0x18U : 0x14U;
        const uint32_t waitOff    = (major > 2U) ? 0x20U : 0x10U;
        const uint32_t ctrlOff    = (major > 2U) ? 0x24U : 0x14U;
        const uint32_t statOff    = (major > 2U) ? 0x28U : 0x18U;
        const uint32_t cmdEnOff   = (major > 2U) ? 0x2cU : 0x1cU;
        const uint32_t msgIdOff   = (major > 2U) ? 0x34U : 0x30U;
        const uint32_t addrOff    = (major > 2U) ? 0x38U : 0x34U;
        const uint32_t dataOff    = (major > 2U) ? 0x3cU : 0x38U;
        const uint32_t cmdStatOff = (major > 2U) ? TB376FC_CAM_RPMH_V3_CMD_STAT_OFF : TB376FC_CAM_RPMH_V27_CMD_STAT_OFF;

        uint32_t chosen = 0xffffffffU;
        for (uint32_t tries = 0U; tries < 200U && chosen == 0xffffffffU; ++tries) {
            const bool requireTriggerClear = (tries < 100U);
            for (uint32_t t = 0U; t < TB376FC_CAM_RPMH_ACTIVE_TCS_COUNT; ++t) {
                const uint64_t slotBase = TB376FC_CAM_RPMH_RSC_BASE + TB376FC_CAM_RPMH_TCS_OFFSET +
                                          (static_cast<uint64_t>(t) * TB376FC_CAM_RPMH_TCS_DISTANCE);
                uint32_t st = 0U;
                uint32_t ct = 0U;
                if (safeRead32(ops, slotBase + statOff, &st) == TB376FC_CAM_OK && (st & 0x1U) != 0U) {
                    if (!requireTriggerClear ||
                        (safeRead32(ops, slotBase + ctrlOff, &ct) == TB376FC_CAM_OK &&
                         (ct & TB376FC_CAM_RPMH_TCS_CTRL_TRIGGER) == 0U)) {
                        chosen = t;
                        break;
                    }
                }
            }
            if (chosen == 0xffffffffU) {
                doUdelay(ops, 10U);
            }
        }
        if (chosen == 0xffffffffU) {
            goto unlock_out;
        }

        const uint64_t tcsBase = TB376FC_CAM_RPMH_RSC_BASE + TB376FC_CAM_RPMH_TCS_OFFSET +
                                 (static_cast<uint64_t>(chosen) * TB376FC_CAM_RPMH_TCS_DISTANCE);
        const uint64_t irqBase = TB376FC_CAM_RPMH_RSC_BASE + TB376FC_CAM_RPMH_TCS_OFFSET;
        const uint32_t tcsMask = 1U << chosen;

        if (safeWrite32(ops, tcsBase + cmdEnOff, 0U) != TB376FC_CAM_OK ||
            !rpmhWaitEq(ops, tcsBase + cmdEnOff, 0U, 2000U) ||
            safeWrite32(ops, tcsBase + waitOff, 0U) != TB376FC_CAM_OK ||
            !rpmhWaitEq(ops, tcsBase + waitOff, 0U, 2000U)) {
            goto unlock_out;
        }

        uint32_t origIrqEn = 0U;
        (void)safeRead32(ops, irqBase + 0x00ULL, &origIrqEn);
        const uint32_t origIrqBit = origIrqEn & tcsMask;
        (void)safeWrite32(ops, irqBase + 0x00ULL, origIrqEn & ~tcsMask);
        (void)safeWrite32(ops, irqBase + 0x08ULL, tcsMask);

        uint32_t enMask = 0U;
        uint32_t wtMask = 0U;
        for (size_t i = 0U; i < count; ++i) {
            const uint64_t cBase = tcsBase + (static_cast<uint64_t>(i) * cmdStride);
            const uint32_t msgId = waits[i] ? TB376FC_CAM_RPMH_MSGID_WRITE_WAIT : TB376FC_CAM_RPMH_MSGID_WRITE_FIRE;
            if (safeWrite32(ops, cBase + msgIdOff, msgId) != TB376FC_CAM_OK ||
                safeWrite32(ops, cBase + addrOff, addrs[i]) != TB376FC_CAM_OK ||
                safeWrite32(ops, cBase + dataOff, datas[i]) != TB376FC_CAM_OK) {
                rpmhRestoreIrqBit(ops, irqBase, tcsMask, origIrqBit);
                goto unlock_out;
            }
            enMask |= (1U << i);
            if (waits[i]) {
                wtMask |= (1U << i);
            }
        }
        if (safeWrite32(ops, tcsBase + waitOff, wtMask) != TB376FC_CAM_OK ||
            safeWrite32(ops, tcsBase + cmdEnOff, enMask) != TB376FC_CAM_OK) {
            rpmhRestoreIrqBit(ops, irqBase, tcsMask, origIrqBit);
            goto unlock_out;
        }
        doBarrier(ops);

        /* Exact qcom_rpmh.ko __tcs_set_trigger(true) sequence */
        uint32_t ctrlOrig = 0U;
        (void)safeRead32(ops, tcsBase + ctrlOff, &ctrlOrig);
        const uint32_t clrTrig = ctrlOrig & ~TB376FC_CAM_RPMH_TCS_CTRL_TRIGGER;
        const uint32_t clrBoth = ctrlOrig & ~(TB376FC_CAM_RPMH_TCS_CTRL_TRIGGER | TB376FC_CAM_RPMH_TCS_CTRL_SYNC);
        (void)safeWrite32(ops, tcsBase + ctrlOff, clrTrig);
        (void)rpmhWaitEq(ops, tcsBase + ctrlOff, clrTrig, 2000U);
        (void)safeWrite32(ops, tcsBase + ctrlOff, clrBoth);
        (void)rpmhWaitEq(ops, tcsBase + ctrlOff, clrBoth, 2000U);
        (void)safeWrite32(ops, tcsBase + ctrlOff, TB376FC_CAM_RPMH_TCS_CTRL_SYNC);
        (void)rpmhWaitEq(ops, tcsBase + ctrlOff, TB376FC_CAM_RPMH_TCS_CTRL_SYNC, 2000U);
        doBarrier(ops);
        if (safeWrite32(ops, tcsBase + ctrlOff,
                        TB376FC_CAM_RPMH_TCS_CTRL_SYNC | TB376FC_CAM_RPMH_TCS_CTRL_TRIGGER) != TB376FC_CAM_OK) {
            rpmhRestoreIrqBit(ops, irqBase, tcsMask, origIrqBit);
            goto unlock_out;
        }
        doBarrier(ops);

        /* Wait 20 us (~384 XO cycles) before first status read to avoid stale-IDLE abort race! */
        doUdelay(ops, 20U);

        bool done = false;
        uint32_t lastIrqSt = 0U;
        uint32_t lastComplCnt = 0U;
        for (uint32_t i = 0U; i < 2000U; ++i) {
            uint32_t st = 0U;
            if (safeRead32(ops, tcsBase + statOff, &st) == TB376FC_CAM_OK && (st & 0x1U) != 0U) {
                uint32_t irqSt = 0U;
                (void)safeRead32(ops, irqBase + 0x04ULL, &irqSt);
                lastIrqSt = irqSt;
                bool anyPending = false;
                uint32_t complCnt = 0U;
                for (size_t c = 0U; c < count; ++c) {
                    uint32_t cst = 0U;
                    const uint64_t cBase = tcsBase + (static_cast<uint64_t>(c) * cmdStride);
                    if (safeRead32(ops, cBase + cmdStatOff, &cst) == TB376FC_CAM_OK) {
                        if ((cst & (TB376FC_CAM_RPMH_CMD_STAT_ISSUED | TB376FC_CAM_RPMH_CMD_STAT_COMPL)) ==
                            TB376FC_CAM_RPMH_CMD_STAT_ISSUED) {
                            anyPending = true;
                            break;
                        }
                        if ((cst & TB376FC_CAM_RPMH_CMD_STAT_COMPL) != 0U) {
                            complCnt += 1U;
                        }
                    }
                }
                lastComplCnt = complCnt;
                const bool positiveDone = ((irqSt & tcsMask) != 0U) || (complCnt == static_cast<uint32_t>(count));
                if (!anyPending && (positiveDone || i >= 50U)) {
                    doUdelay(ops, 5U);
                    uint32_t st2 = 0U;
                    if (safeRead32(ops, tcsBase + statOff, &st2) == TB376FC_CAM_OK && (st2 & 0x1U) != 0U) {
                        done = true;
                        break;
                    }
                }
            }
            doUdelay(ops, 10U);
        }

        gCamRpmhDiag =
            ((chosen & 0xfU) << 28) |
            (((lastIrqSt & tcsMask) != 0U) ? (1U << 27) : 0U) |
            ((lastComplCnt & 0x7U) << 24) |
            (addrs[count - 1U] & UINT32_C(0x00ffffff));

        /* Exact qcom_rpmh.ko tcs_tx_done teardown: clear TRIGGER/SYNC, CMD_EN=0, WAIT=0, IRQ_CLR */
        if (done) {
            uint32_t curCtrl = 0U;
            (void)safeRead32(ops, tcsBase + ctrlOff, &curCtrl);
            const uint32_t tdTrig = curCtrl & ~TB376FC_CAM_RPMH_TCS_CTRL_TRIGGER;
            const uint32_t tdBoth = curCtrl & ~(TB376FC_CAM_RPMH_TCS_CTRL_TRIGGER | TB376FC_CAM_RPMH_TCS_CTRL_SYNC);
            (void)safeWrite32(ops, tcsBase + ctrlOff, tdTrig);
            (void)rpmhWaitEq(ops, tcsBase + ctrlOff, tdTrig, 2000U);
            (void)safeWrite32(ops, tcsBase + ctrlOff, tdBoth);
            (void)rpmhWaitEq(ops, tcsBase + ctrlOff, tdBoth, 2000U);
            (void)safeWrite32(ops, tcsBase + cmdEnOff, 0U);
            (void)rpmhWaitEq(ops, tcsBase + cmdEnOff, 0U, 2000U);
            (void)safeWrite32(ops, tcsBase + waitOff, 0U);
            (void)rpmhWaitEq(ops, tcsBase + waitOff, 0U, 2000U);
        }
        (void)safeWrite32(ops, irqBase + 0x08ULL, tcsMask);
        rpmhRestoreIrqBit(ops, irqBase, tcsMask, origIrqBit);
        doBarrier(ops);
        rc = done ? TB376FC_CAM_OK : TB376FC_CAM_ERR_RPMH;
    }

unlock_out:
    if (tb376fc_rpmh_drv2_unlock) {
        tb376fc_rpmh_drv2_unlock();
    }
    return rc;
}

static int voteActiveMmcxCorner(const Tb376fcCamHwOps *ops, Tb376fcCamRailState *rails) {
    if (!ops || !rails) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (rails->mmcx_voted != 0U) {
        return TB376FC_CAM_OK;
    }
    const uint32_t addrs[3] = {
        TB376FC_CAM_ARC_ADDR_MMCX_LVL,
        TB376FC_CAM_ARC_ADDR_MXC_LVL,
        TB376FC_CAM_BCM_ADDR_MM0
    };
    const uint32_t datas[3] = {
        TB376FC_CAM_RPMH_ARC_MMCX_NOM_L1,
        TB376FC_CAM_RPMH_ARC_MXC_NOM_L1,
        TB376FC_CAM_RPMH_BCM_MM0_ACTIVE
    };
    const bool waits[3] = { true, true, true };
    int rc = rpmhSendActiveBatch(ops, addrs, datas, waits, 3U);
    if (rc == TB376FC_CAM_OK) {
        rails->mmcx_voted = 1U;
    }
    return rc;
}

static volatile uint32_t gCamFailStep = 0U;
static volatile uint32_t gCamFailReg  = 0U;

extern "C" uint32_t tb376fc_cam_last_fail_step(void) { return gCamFailStep; }
extern "C" uint32_t tb376fc_cam_last_fail_reg(void)  { return gCamFailReg; }

static int cbcrEnableNoHaltCheck(const Tb376fcCamHwOps *ops, uint64_t pa) {
    uint32_t v = 0U;
    int rc = safeRead32(ops, pa, &v);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    rc = safeWrite32(ops, pa, v | TB376FC_CAM_CBCR_CLK_ENABLE);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    doBarrier(ops);
    doUdelay(ops, 10U);
    return TB376FC_CAM_OK;
}

static int enableGccCameraBridge(const Tb376fcCamHwOps *ops) {
    /* Verified stock gcc-tuna.ko gcc_tuna_probe (0x98..0xe0):
     *   - 0x26004 (GCC_CAMERA_AHB_CBCR) & 0x26034 (GCC_CAMERA_XO_CBCR) are probe keep-alive CBCRs
     *     set via regmap_update_bits(..., 1, 1) with NO CLK_OFF poll! Without 0x26004 & 0x26034,
     *     CAM_CC has no AHB/XO input clock and cam_cc_titan_top_gdsc cannot transition!
     *   - Plus the 5 GCC camera branch CBCRs (BRANCH_HALT_DELAY/VOTED flags: 0x30001 / 0x800001). */
    static const uint32_t kGccOffs[7] = {
        TB376FC_CAM_GCC_CAMERA_AHB_OFF,
        TB376FC_CAM_GCC_CAMERA_XO_OFF,
        TB376FC_CAM_GCC_QMIP_NRT_AHB_OFF,
        TB376FC_CAM_GCC_QMIP_RT_AHB_OFF,
        TB376FC_CAM_GCC_QMIP_CMD_AHB_OFF,
        TB376FC_CAM_GCC_HF_AXI_OFF,
        TB376FC_CAM_GCC_SF_AXI_OFF
    };
    for (size_t i = 0U; i < 7U; ++i) {
        const uint64_t pa = TB376FC_CAM_GCC_CAM_WIN_BASE + kGccOffs[i];
        const int rc = cbcrEnableNoHaltCheck(ops, pa);
        if (rc != TB376FC_CAM_OK) {
            gCamFailStep = 20U + static_cast<uint32_t>(i);
            (void)safeRead32(ops, pa, reinterpret_cast<uint32_t *>(const_cast<uint32_t *>(&gCamFailReg)));
            return rc;
        }
    }
    /* Verified stock gcc_tuna_probe (0x70..0x94): 0x001a0004 (GCC_CAM_BIST_MCLK_AHB_CBCR)!
     * Without this AHB clock, cambistmclkcc@0x01760000 reads all-zeros and MCLK0/1 cannot run! */
    const uint64_t mclkAhbPa = TB376FC_CAM_GCC_MCLK_WIN_BASE + TB376FC_CAM_GCC_MCLK_AHB_OFF;
    const int mrc = cbcrEnableNoHaltCheck(ops, mclkAhbPa);
    if (mrc != TB376FC_CAM_OK) {
        gCamFailStep = 27U;
        (void)safeRead32(ops, mclkAhbPa, const_cast<uint32_t *>(&gCamFailReg));
        return mrc;
    }
    return TB376FC_CAM_OK;
}

static int enableCamCcProbeKeepAlive(const Tb376fcCamHwOps *ops) {
    /* Exact cam_cc_tuna_probe (0x12c..0x1b4) keep-alive CBCRs MUST be enabled BEFORE
     * cam_cc_titan_top_gdsc (0xadf134c) so the GDSC FSM has XO (0x1137c), SLEEP (0x11398),
     * GDSC_CLK (0x113c0), and keep-alive (0x113c4) + core_ahb (0x11360) active! */
    static const uint32_t kProbeKeepRegs[5] = {
        TB376FC_CAM_CAMCC_PROBE_KEEP3_CBCR,
        TB376FC_CAM_CAMCC_PROBE_KEEP2_CBCR,
        TB376FC_CAM_CAMCC_PROBE_KEEP0_CBCR,
        TB376FC_CAM_CAMCC_PROBE_KEEP1_CBCR,
        TB376FC_CAM_CAMCC_CORE_AHB_CBCR
    };
    for (size_t i = 0U; i < 5U; ++i) {
        const uint64_t pa = TB376FC_CAM_CAMCC_BASE + kProbeKeepRegs[i];
        const int rc = cbcrEnableNoHaltCheck(ops, pa);
        if (rc != TB376FC_CAM_OK) {
            gCamFailStep = 25U + static_cast<uint32_t>(i);
            (void)safeRead32(ops, pa, const_cast<uint32_t *>(&gCamFailReg));
            return rc;
        }
    }
    return TB376FC_CAM_OK;
}

static int enableTitanTopGdsc(const Tb376fcCamHwOps *ops) {
    /* Verified stock gdsc-regulator.ko poll_gdsc_status (0x14ec..0x151c) for qcom,support-cfg-gdscr:
     *   - Power ON complete : CFG_GDSCR (+0x04) BIT(16) (0x00010000) == 1 (or legacy GDSCR BIT(31))
     *   - Power OFF complete: CFG_GDSCR (+0x04) BIT(15) (0x00008000) == 1 */
    const uint64_t gdscrPa = TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_GDSCR;
    const uint64_t cfgPa   = TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_CFG_GDSC;
    uint32_t v = 0U;
    int rc = safeRead32(ops, gdscrPa, &v);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    v &= ~(TB376FC_CAM_GDSCR_SW_COLLAPSE | TB376FC_CAM_GDSCR_HW_CONTROL);
    rc = safeWrite32(ops, gdscrPa, v);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    doBarrier(ops);
    (void)safeRead32(ops, gdscrPa, &v);
    doUdelay(ops, 2U);
    for (uint32_t i = 0U; i < kPollLimitShort; ++i) {
        uint32_t g = 0U, c = 0U;
        if (safeRead32(ops, gdscrPa, &g) != TB376FC_CAM_OK ||
            safeRead32(ops, cfgPa, &c) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_MMIO;
        }
        if ((c & UINT32_C(0x00010000)) != 0U || ((g | c) & TB376FC_CAM_GDSCR_PWR_ON) != 0U) {
            if ((g & UINT32_C(0x00000800)) == 0U) {
                (void)safeWrite32(ops, gdscrPa, g | UINT32_C(0x00000800));
                doBarrier(ops);
            }
            doUdelay(ops, 2U);
            return TB376FC_CAM_OK;
        }
        doUdelay(ops, 5U);
    }
    gCamFailStep = 30U;
    (void)safeRead32(ops, cfgPa, const_cast<uint32_t *>(&gCamFailReg));
    return TB376FC_CAM_ERR_GDSC;
}

static int collapseTitanTopGdsc(const Tb376fcCamHwOps *ops) {
    const uint64_t gdscrPa = TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_GDSCR;
    const uint64_t cfgPa   = TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_CFG_GDSC;
    uint32_t v = 0U;
    int rc = safeRead32(ops, gdscrPa, &v);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    v = (v & ~TB376FC_CAM_GDSCR_HW_CONTROL) | TB376FC_CAM_GDSCR_SW_COLLAPSE;
    rc = safeWrite32(ops, gdscrPa, v);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    doBarrier(ops);
    for (uint32_t i = 0U; i < kPollLimitShort; ++i) {
        uint32_t g = 0U, c = 0U;
        if (safeRead32(ops, gdscrPa, &g) != TB376FC_CAM_OK ||
            safeRead32(ops, cfgPa, &c) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_MMIO;
        }
        if ((c & UINT32_C(0x00008000)) != 0U ||
            ((c & UINT32_C(0x00010000)) == 0U && ((g | c) & TB376FC_CAM_GDSCR_PWR_ON) == 0U)) {
            return TB376FC_CAM_OK;
        }
        doUdelay(ops, 5U);
    }
    return TB376FC_CAM_ERR_GDSC;
}

static int configureCamCcPll0(const Tb376fcCamHwOps *ops) {
    const uint64_t b = TB376FC_CAM_CAMCC_BASE;
    uint32_t mode = 0U;
    if (safeRead32(ops, b + TB376FC_CAM_CAMCC_PLL0_MODE, &mode) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_CLOCK;
    }
    if ((mode & TB376FC_CAM_PLL_MODE_LOCK_DET) != 0U &&
        (mode & TB376FC_CAM_PLL_MODE_OUTCTRL) != 0U) {
        /* Always ensure PLLOUT_MAIN | PLLOUT_EVEN | PLLOUT_ODD (bits 2:0) are enabled! */
        uint32_t uctl = 0U;
        if (safeRead32(ops, b + TB376FC_CAM_CAMCC_PLL0_USER_CTL, &uctl) == TB376FC_CAM_OK &&
            (uctl & UINT32_C(0x7)) != UINT32_C(0x7)) {
            (void)safeWrite32(ops, b + TB376FC_CAM_CAMCC_PLL0_USER_CTL, uctl | UINT32_C(0x7));
            doBarrier(ops);
        }
        return TB376FC_CAM_OK;
    }
    /* Exact stock clk-qcom.ko clk_lucid_evo_pll_configure + camcc-tuna.ko cam_cc_pll0_config:
     *   1. Write L (0x4444003e), ALPHA (0x8000), USER_CTL (0x8407 = EVEN_DIV2|ODD_DIV3|MAIN|EVEN|ODD),
     *      USER_CTL_U (0x5), CONFIG_CTL*
     *   2. Assert PLL_MODE = RESET_N | BYPASSNL (0x6)
     *   3. Set PLL_OPMODE = RUN (1)
     *   4. Poll PLL_MODE BIT(31) LOCK_DET == 1
     *   5. Assert PLL_MODE = OUTCTRL | RESET_N | BYPASSNL (0x7) */
    if (safeWrite32(ops, b + TB376FC_CAM_CAMCC_PLL0_L_VAL,        UINT32_C(0x4444003e)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CAMCC_PLL0_ALPHA_VAL,    UINT32_C(0x00008000)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CAMCC_PLL0_USER_CTL,     UINT32_C(0x00008407)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CAMCC_PLL0_USER_CTL_U,   UINT32_C(0x00000005)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CAMCC_PLL0_CONFIG_CTL,   UINT32_C(0x20485699)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CAMCC_PLL0_CONFIG_CTL_U, UINT32_C(0x00182261)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CAMCC_PLL0_CONFIG_CTL_U1,UINT32_C(0x82aa299c)) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_CLOCK;
    }
    doBarrier(ops);
    if (safeWrite32(ops, b + TB376FC_CAM_CAMCC_PLL0_MODE,
                    TB376FC_CAM_PLL_MODE_RESET_N | TB376FC_CAM_PLL_MODE_BYPASSNL) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_CLOCK;
    }
    doBarrier(ops);
    if (safeWrite32(ops, b + TB376FC_CAM_CAMCC_PLL0_OPMODE, TB376FC_CAM_PLL_OPMODE_RUN) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_CLOCK;
    }
    doBarrier(ops);
    const int rc = pollMaskEq(ops, b + TB376FC_CAM_CAMCC_PLL0_MODE,
                              TB376FC_CAM_PLL_MODE_LOCK_DET, TB376FC_CAM_PLL_MODE_LOCK_DET,
                              kPollLimitShort, 5U);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    return safeWrite32(ops, b + TB376FC_CAM_CAMCC_PLL0_MODE,
                       TB376FC_CAM_PLL_MODE_OUTCTRL | TB376FC_CAM_PLL_MODE_RESET_N | TB376FC_CAM_PLL_MODE_BYPASSNL);
}

static int configureMclkPll0(const Tb376fcCamHwOps *ops) {
    const uint64_t b = TB376FC_CAM_MCLKCC_BASE;
    /* Exact cam_bist_mclk_cc_tuna_probe (+0x40f8 keep-alive bit 0) FIRST! */
    (void)cbcrEnableNoHaltCheck(ops, b + UINT32_C(0x40f8));
    uint32_t mode = 0U;
    if (safeRead32(ops, b + TB376FC_CAM_MCLKCC_PLL0_MODE, &mode) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_CLOCK;
    }
    if ((mode & TB376FC_CAM_PLL_MODE_LOCK_DET) != 0U &&
        (mode & TB376FC_CAM_PLL_MODE_OUTCTRL) != 0U) {
        uint32_t uctl = 0U;
        if (safeRead32(ops, b + TB376FC_CAM_MCLKCC_PLL0_USER_CTL, &uctl) == TB376FC_CAM_OK &&
            (uctl & UINT32_C(0x1)) == 0U) {
            (void)safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_USER_CTL, uctl | UINT32_C(0x7));
            doBarrier(ops);
        }
        return TB376FC_CAM_OK;
    }
    /* Exact Rivian Evo PLL0 (cambistmclkcc-tuna.ko + clk_rivian_evo_pll_configure): 960 MHz, USER_CTL=0x1 */
    if (safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_CONFIG_CTL,    UINT32_C(0x10000030)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_CONFIG_CTL_U,  UINT32_C(0x80890263)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_CONFIG_CTL_U1, UINT32_C(0x00000217)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_USER_CTL,      UINT32_C(0x00000001)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_USER_CTL_U,    UINT32_C(0x00000000)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_TEST_CTL,      UINT32_C(0x00000000)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_TEST_CTL_U,    UINT32_C(0x00000001)) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_L_VAL,         UINT32_C(0x00000032)) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_CLOCK;
    }
    doBarrier(ops);
    if (safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_OPMODE, 0U) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_MODE,
                    TB376FC_CAM_PLL_MODE_RESET_N | TB376FC_CAM_PLL_MODE_BYPASSNL) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_CLOCK;
    }
    doBarrier(ops);
    if (safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_OPMODE, TB376FC_CAM_PLL_OPMODE_RUN) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_CLOCK;
    }
    doBarrier(ops);
    const int rc = pollMaskEq(ops, b + TB376FC_CAM_MCLKCC_PLL0_MODE,
                              TB376FC_CAM_PLL_MODE_LOCK_DET, TB376FC_CAM_PLL_MODE_LOCK_DET,
                              kPollLimitShort, 5U);
    if (rc != TB376FC_CAM_OK) {
        gCamFailStep = 55U;
        (void)safeRead32(ops, b + TB376FC_CAM_MCLKCC_PLL0_MODE,
                         const_cast<uint32_t *>(&gCamFailReg));
        return rc;
    }
    (void)safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_USER_CTL, UINT32_C(0x00000007));
    doBarrier(ops);
    if (safeWrite32(ops, b + TB376FC_CAM_MCLKCC_PLL0_MODE,
                    TB376FC_CAM_PLL_MODE_OUTCTRL | TB376FC_CAM_PLL_MODE_RESET_N | TB376FC_CAM_PLL_MODE_BYPASSNL) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_CLOCK;
    }
    return TB376FC_CAM_OK;
}

static int enableCamCcCommonClocks(const Tb376fcCamHwOps *ops) {
    int rc = configureCamCcPll0(ops);
    if (rc != TB376FC_CAM_OK) {
        gCamFailStep = 40U;
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_PLL0_MODE,
                         const_cast<uint32_t *>(&gCamFailReg));
        return rc;
    }
    /* Exact cam_cc_tuna_probe keep-alive bits (regmap_update_bits ONLY, NO CLK_OFF poll!) + core_ahb (BRANCH_HALT_DELAY) */
    static const uint32_t kProbeKeepRegs[5] = {
        TB376FC_CAM_CAMCC_PROBE_KEEP3_CBCR,
        TB376FC_CAM_CAMCC_PROBE_KEEP2_CBCR,
        TB376FC_CAM_CAMCC_PROBE_KEEP0_CBCR,
        TB376FC_CAM_CAMCC_PROBE_KEEP1_CBCR,
        TB376FC_CAM_CAMCC_CORE_AHB_CBCR
    };
    for (size_t i = 0U; i < 5U; ++i) {
        rc = cbcrEnableNoHaltCheck(ops, TB376FC_CAM_CAMCC_BASE + kProbeKeepRegs[i]);
        if (rc != TB376FC_CAM_OK) {
            gCamFailStep = 41U + static_cast<uint32_t>(i);
            return rc;
        }
    }
    /* slow_ahb = 80 MHz (cfg_src=2 -> pll0_out_even 600 MHz, pre_div=14) */
    rc = rcg2Configure(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_SLOW_AHB_RCGR, 2U, 14U, 0U, 0U);
    if (rc != TB376FC_CAM_OK) {
        gCamFailStep = 46U;
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_SLOW_AHB_RCGR,
                         const_cast<uint32_t *>(&gCamFailReg));
        return rc;
    }
    /* fast_ahb = 200 MHz (cfg_src=2 -> pll0_out_even 600 MHz, pre_div=5) */
    rc = rcg2Configure(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_FAST_AHB_RCGR, 2U, 5U, 0U, 0U);
    if (rc != TB376FC_CAM_OK) {
        gCamFailStep = 47U;
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_FAST_AHB_RCGR,
                         const_cast<uint32_t *>(&gCamFailReg));
        return rc;
    }
    static const uint32_t kAhbCbcrs[2] = {
        TB376FC_CAM_CAMCC_TOP_FAST_AHB_CBCR,
        TB376FC_CAM_CAMCC_CAM_TOP_AHB_CBCR
    };
    for (size_t i = 0U; i < 2U; ++i) {
        const uint64_t pa = TB376FC_CAM_CAMCC_BASE + kAhbCbcrs[i];
        rc = cbcrEnable(ops, pa);
        if (rc != TB376FC_CAM_OK) {
            gCamFailStep = 48U + static_cast<uint32_t>(i);
            (void)safeRead32(ops, pa, const_cast<uint32_t *>(&gCamFailReg));
            return rc;
        }
    }
    return TB376FC_CAM_OK;
}

static int enableCci0Clock(const Tb376fcCamHwOps *ops) {
    /* cam_cc_cci_0_clk_src = 37.5 MHz (cfg_src=2 -> 600 MHz, pre_div=31) */
    int rc = rcg2Configure(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CCI0_RCGR, 2U, 31U, 0U, 0U);
    if (rc != TB376FC_CAM_OK) {
        gCamFailStep = 50U;
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CCI0_RCGR,
                         const_cast<uint32_t *>(&gCamFailReg));
        return rc;
    }
    rc = cbcrEnable(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CCI0_CBCR);
    if (rc != TB376FC_CAM_OK) {
        gCamFailStep = 51U;
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CCI0_CBCR,
                         const_cast<uint32_t *>(&gCamFailReg));
    }
    return rc;
}

static int setMclkEnabled(const Tb376fcCamHwOps *ops, uint32_t idx, bool enable) {
    const uint64_t rcgPa  = TB376FC_CAM_MCLKCC_BASE + ((idx == 0U) ? TB376FC_CAM_MCLK0_CMD_RCGR : TB376FC_CAM_MCLK1_CMD_RCGR);
    const uint64_t cbcrPa = TB376FC_CAM_MCLKCC_BASE + ((idx == 0U) ? TB376FC_CAM_MCLK0_CBCR : TB376FC_CAM_MCLK1_CBCR);
    if (!enable) {
        return cbcrDisable(ops, cbcrPa);
    }
    int rc = configureMclkPll0(ops);
    if (rc == TB376FC_CAM_OK) {
        rc = rcg2Configure(ops, rcgPa,
                           TB376FC_CAM_MCLK_24M_CFG_SRC,
                           TB376FC_CAM_MCLK_24M_PRE_DIV,
                           TB376FC_CAM_MCLK_24M_M,
                           TB376FC_CAM_MCLK_24M_N);
        if (rc != TB376FC_CAM_OK) {
            gCamFailStep = 56U + idx;
            (void)safeRead32(ops, rcgPa, const_cast<uint32_t *>(&gCamFailReg));
            return rc;
        }
    } else {
        /* Fallback to exact cambistmclkcc-tuna.ko mclk0_ftbl[0]: 19.2 MHz bi_tcxo (src=0, pre_div=1) */
        rc = rcg2Configure(ops, rcgPa, 0U, 1U, 0U, 0U);
        if (rc != TB376FC_CAM_OK) {
            gCamFailStep = 56U + idx;
            (void)safeRead32(ops, rcgPa, const_cast<uint32_t *>(&gCamFailReg));
            return rc;
        }
    }
    rc = cbcrEnable(ops, cbcrPa);
    if (rc != TB376FC_CAM_OK) {
        gCamFailStep = 58U + idx;
        (void)safeRead32(ops, cbcrPa, const_cast<uint32_t *>(&gCamFailReg));
    }
    return rc;
}

static int cciInitController(const Tb376fcCamHwOps *ops, uint64_t startNs) {
    const uint64_t b = TB376FC_CAM_CCI0_BASE;
    if (safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_MASK_0, TB376FC_CAM_CCI_IRQ_MASK_0_ALL) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_0, TB376FC_CAM_CCI_IRQ_MASK_0_ALL) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_MASK_1, TB376FC_CAM_CCI_IRQ_MASK_1_ALL) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_1, TB376FC_CAM_CCI_IRQ_MASK_1_ALL) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_GLOBAL_CLR, 1U) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CCI_M_READ_BUF_THR(0U), 0x30U) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CCI_M_READ_BUF_THR(1U), 0x30U) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    if (safeWrite32(ops, b + TB376FC_CAM_CCI_RESET_CMD, TB376FC_CAM_CCI_RESET_GLOBAL_VAL) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    doBarrier(ops);
    for (uint32_t i = 0U; i < kPollLimitShort; ++i) {
        const int wrc = checkWatchdogAndSleep(ops, startNs);
        if (wrc != TB376FC_CAM_OK) {
            return wrc;
        }
        uint32_t st0 = 0U;
        if (safeRead32(ops, b + TB376FC_CAM_CCI_IRQ_STATUS_0, &st0) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_MMIO;
        }
        if ((st0 & TB376FC_CAM_CCI_IRQ0_RST_DONE) != 0U) {
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_0, st0);
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_GLOBAL_CLR, 1U);
            return TB376FC_CAM_OK;
        }
        doUdelay(ops, 10U);
    }
    return TB376FC_CAM_ERR_CCI_TIMEOUT;
}

static int cciProgramMasterTiming(const Tb376fcCamHwOps *ops, uint32_t master, Tb376fcCamCciFreqMode freq) {
    /* Exact running.dts values for cci_0_clk_src = 37.5 MHz */
    uint32_t thigh = 0x26U, tlow = 0x38U, tsuSto = 0x28U, tsuSta = 0x28U;
    uint32_t thdDat = 0x16U, thdSta = 0x23U, tbuf = 0x3eU, trdhld = 0x06U, tsp = 0x03U;
    if (freq == TB376FC_CAM_CCI_FREQ_100K) {
        thigh = 0xc9U; tlow = 0xaeU; tsuSto = 0xccU; tsuSta = 0xe7U;
        thdDat = 0x16U; thdSta = 0xa2U; tbuf = 0xe3U; trdhld = 0x06U; tsp = 0x03U;
    } else if (freq == TB376FC_CAM_CCI_FREQ_1M) {
        thigh = 0x10U; tlow = 0x16U; tsuSto = 0x11U; tsuSta = 0x12U;
        thdDat = 0x10U; thdSta = 0x0fU; tbuf = 0x18U; trdhld = 0x03U; tsp = 0x03U;
    }
    const uint64_t b = TB376FC_CAM_CCI0_BASE;
    if (safeWrite32(ops, b + TB376FC_CAM_CCI_M_SCL_CTL(master), (thigh << 16) | tlow) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CCI_M_SDA_CTL_0(master), (tsuSto << 16) | tsuSta) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CCI_M_SDA_CTL_1(master), (thdDat << 16) | thdSta) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CCI_M_SDA_CTL_2(master), tbuf) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CCI_M_MISC_CTL(master), (trdhld << 4) | tsp) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    doBarrier(ops);
    return TB376FC_CAM_OK;
}

static void cciResetMasterQuiet(const Tb376fcCamHwOps *ops, uint32_t master) {
    const uint64_t b = TB376FC_CAM_CCI0_BASE;
    (void)safeWrite32(ops, b + TB376FC_CAM_CCI_HALT_REQ, 1U << master);
    doUdelay(ops, 10U);
    (void)safeWrite32(ops, b + TB376FC_CAM_CCI_RESET_CMD,
                      (master == 0U) ? TB376FC_CAM_CCI_RESET_M0_VAL : TB376FC_CAM_CCI_RESET_M1_VAL);
    doBarrier(ops);
    (void)pollMaskEq(ops, b + TB376FC_CAM_CCI_IRQ_STATUS_0,
                     TB376FC_CAM_CCI_IRQ0_RST_DONE, TB376FC_CAM_CCI_IRQ0_RST_DONE, 200U, 10U);
    (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_0, TB376FC_CAM_CCI_IRQ_MASK_0_ALL);
    (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_1, TB376FC_CAM_CCI_IRQ_MASK_1_ALL);
    (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_GLOBAL_CLR, 1U);
}

static void powerDownRearExact(const Tb376fcCamHwOps *ops, Tb376fcCamRailState *rails) {
    /* spec_a7_camera.md §1.3 Rear OV13B10 exact power-down:
     * RESET=0 (3ms) -> VIO OFF (4ms) -> MCLK0 OFF (1ms) -> VANA(GPIO74)=0 (4ms) -> VDIG OFF (4ms) */
    (void)tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_REAR_RST, 0U);
    doMsleep(ops, 3U);
    (void)tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOG1, false);
    doMsleep(ops, 4U);
    (void)setMclkEnabled(ops, 0U, false);
    doMsleep(ops, 1U);
    (void)tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_REAR_VANA, 0U);
    doMsleep(ops, 4U);
    (void)tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOD3, false);
    (void)tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOB14, false);
    doMsleep(ops, 4U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_MCLK, TB376FC_CAM_TLMM_FUNC_GPIO,
                                  TB376FC_CAM_TLMM_PULL_DOWN, true, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_RST, TB376FC_CAM_TLMM_FUNC_GPIO,
                                  TB376FC_CAM_TLMM_PULL_DOWN, true, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SDA0, TB376FC_CAM_TLMM_FUNC_ALT1,
                                  TB376FC_CAM_TLMM_PULL_DOWN, false, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SCL0, TB376FC_CAM_TLMM_FUNC_ALT1,
                                  TB376FC_CAM_TLMM_PULL_DOWN, false, false, 0U);
}

static void powerDownFrontOv08f10Exact(const Tb376fcCamHwOps *ops, Tb376fcCamRailState *rails) {
    /* spec_a7_camera.md §1.3 Front OV08F10 exact power-down:
     * MCLK1 OFF (0ms) -> RESET=0 (3ms) -> VDIG OFF (4ms) -> VANA(GPIO59)=0 (4ms) -> VIO OFF (4ms) */
    (void)setMclkEnabled(ops, 1U, false);
    (void)tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_RST, 0U);
    doMsleep(ops, 3U);
    (void)tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOD1, false);
    doMsleep(ops, 4U);
    (void)tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_VANA, 0U);
    doMsleep(ops, 4U);
    (void)tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOG1, false);
    doMsleep(ops, 4U);
}

static void powerDownFrontGc08a8Exact(const Tb376fcCamHwOps *ops, Tb376fcCamRailState *rails) {
    /* spec_a7_camera.md §1.3 Front GC08A8 exact power-down:
     * RESET=0 (3ms) -> VANA(GPIO59)=0 (4ms) -> VDIG OFF (4ms) -> VIO OFF (4ms) -> MCLK1 OFF (5ms) */
    (void)tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_RST, 0U);
    doMsleep(ops, 3U);
    (void)tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_VANA, 0U);
    doMsleep(ops, 4U);
    (void)tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOD1, false);
    doMsleep(ops, 4U);
    (void)tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOG1, false);
    doMsleep(ops, 4U);
    (void)setMclkEnabled(ops, 1U, false);
    doMsleep(ops, 5U);
}

static void suspendFrontGpios(const Tb376fcCamHwOps *ops) {
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_MCLK, TB376FC_CAM_TLMM_FUNC_GPIO,
                                  TB376FC_CAM_TLMM_PULL_DOWN, true, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_RST, TB376FC_CAM_TLMM_FUNC_GPIO,
                                  TB376FC_CAM_TLMM_PULL_DOWN, true, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_VANA, TB376FC_CAM_TLMM_FUNC_GPIO,
                                  TB376FC_CAM_TLMM_PULL_DOWN, true, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SDA1, TB376FC_CAM_TLMM_FUNC_ALT1,
                                  TB376FC_CAM_TLMM_PULL_DOWN, false, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SCL1, TB376FC_CAM_TLMM_FUNC_ALT1,
                                  TB376FC_CAM_TLMM_PULL_DOWN, false, false, 0U);
}

static uint32_t smmuDecodeAddrBits(uint32_t code) {
    switch (code & 0x7U) {
        case 0U: return 32U;
        case 1U: return 36U;
        case 2U: return 40U;
        case 3U: return 42U;
        case 4U: return 44U;
        case 5U: return 48U;
        default: return 0U;
    }
}

static int enablePhase2AClocks(const Tb376fcCamHwOps *ops) {
    /* IFE-Lite0 + CSID-Lite0 direct MMIO clocks @ 480 MHz (PLL0 1200 / 2.5: cfg_src=1, hid=4 -> 0x104),
     * matching cphy_rx OL=3 (480 MHz) above Rear OV13B10 pclk=448 MHz (camcc-tuna.ko + spec_a7_camera.md §1.4).
     * Voltage-safe: voteActiveMmcxCorner() already votes MMCX=NOM_L1 (hlvl 6) & MXC=NOM_L1 (hlvl 8) BEFORE this!
     * Note: csi{0,3}phytimer_clk_src stay at 400 MHz (hid=5) so CSIPHY settle_cnt=27 math remains exact. */
    int rc = rcg2Configure(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_RCGR, 1U, 4U, 0U, 0U);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    rc = rcg2Configure(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_CSID_RCGR, 1U, 4U, 0U, 0U);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }

    /* Enable CAMNOC XO/RT_AXI & Titan sleep keep-alive before touching CAM_CRM/CPAS/TPG/IFE-Lite */
    (void)cbcrEnableNoHaltCheck(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CAMNOC_XO_CBCR);
    (void)cbcrEnableNoHaltCheck(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_SLEEP_CBCR);
    (void)cbcrEnableNoHaltCheck(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CAMNOC_RT_AXI_CBCR);

    /* Vote CAM_CRM SW DRV0 ALL THREE states (ACTIVE/SLEEP/WAKE), binary-verified crm-v2.ko + clk-qcom.ko:
     *   - cam_cc_cphy_rx_clk_src (VCD 7): SW DRV0 perf_ol (+0x01fc/+0x0200/+0x0204), 1-indexed OL=3 (480 MHz)
     *   - cam_cc_camnoc_rt_axi_clk_src (node 0): SW DRV0 bw_vote (+0x021c/+0x0220/+0x0224), 0xe0000190 (400 MHz) */
    static const uint32_t kCphyPerfOffs[3] = {
        TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF,
        TB376FC_CAM_CRMC_CPHY_RX_SLEEP_OFF,
        TB376FC_CAM_CRMC_CPHY_RX_WAKE_OFF
    };
    for (size_t i = 0U; i < 3U; ++i) {
        rc = safeWrite32(
            ops,
            TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_OFFSET + kCphyPerfOffs[i],
            TB376FC_CAM_CRMC_CPHY_RX_OL_480M);
        if (rc != TB376FC_CAM_OK) {
            gCamFailStep = 70U;
            return rc;
        }
    }
    static const uint32_t kCamnocBwOffs[3] = {
        TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF,
        TB376FC_CAM_CRMB_CAMNOC_RT_SLEEP_OFF,
        TB376FC_CAM_CRMB_CAMNOC_RT_WAKE_OFF
    };
    for (size_t i = 0U; i < 3U; ++i) {
        rc = safeWrite32(
            ops,
            TB376FC_CAM_CRM_BASE + kCamnocBwOffs[i],
            TB376FC_CAM_CRMB_BW_400M_VOTE);
        if (rc != TB376FC_CAM_OK) {
            gCamFailStep = 71U;
            return rc;
        }
    }
    doBarrier(ops);

    /* Wait bounded (up to 5 ms, non-fatal) for CAM_CRM crm_c VCD7 curr_ol (0x0adce4dc) to settle to OL=3 */
    (void)pollMaskEq(
        ops,
        TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_CURR_OL_OFF,
        UINT32_C(0x7),
        TB376FC_CAM_CRMC_CPHY_RX_OL_480M,
        500U,
        10U);

    static const uint32_t kP2Cbcrs[6] = {
        TB376FC_CAM_CAMCC_IFE_LITE_AHB_CBCR,
        TB376FC_CAM_CAMCC_IFE_LITE_CSID_CBCR,
        TB376FC_CAM_CAMCC_IFE_LITE_CBCR,
        TB376FC_CAM_CAMCC_IFE_LITE_CPHY_CBCR,
        TB376FC_CAM_CAMCC_CAMNOC_RT_IFEL_CB,
        TB376FC_CAM_CAMCC_CSID_CSIPHY_RX_CB
    };
    for (size_t i = 0U; i < 6U; ++i) {
        rc = cbcrEnable(ops, TB376FC_CAM_CAMCC_BASE + kP2Cbcrs[i]);
        if (rc != TB376FC_CAM_OK) {
            gCamFailStep = 72U + static_cast<uint32_t>(i);
            (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + kP2Cbcrs[i],
                             const_cast<uint32_t *>(&gCamFailReg));
            return rc;
        }
    }
    return TB376FC_CAM_OK;
}

static void disablePhase2AClocksQuiet(const Tb376fcCamHwOps *ops, bool releaseCrm) {
    /* Release SW DRV0 CRM ACTIVE/SLEEP/WAKE votes ONLY while GDSC + DRV_AHB are still active (no-op if unmapped) */
    if (releaseCrm) {
        static const uint32_t kCamnocBwOffs[3] = {
            TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF,
            TB376FC_CAM_CRMB_CAMNOC_RT_SLEEP_OFF,
            TB376FC_CAM_CRMB_CAMNOC_RT_WAKE_OFF
        };
        for (size_t i = 0U; i < 3U; ++i) {
            (void)safeWrite32(ops, TB376FC_CAM_CRM_BASE + kCamnocBwOffs[i], TB376FC_CAM_CRMB_BW_ZERO_VOTE);
        }
        static const uint32_t kCphyPerfOffs[3] = {
            TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF,
            TB376FC_CAM_CRMC_CPHY_RX_SLEEP_OFF,
            TB376FC_CAM_CRMC_CPHY_RX_WAKE_OFF
        };
        for (size_t i = 0U; i < 3U; ++i) {
            (void)safeWrite32(ops, TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_OFFSET + kCphyPerfOffs[i], 0U);
        }
        doBarrier(ops);
    }
    static const uint32_t kP2Cbcrs[14] = {
        TB376FC_CAM_CAMCC_CSIPHY3_CBCR,
        TB376FC_CAM_CAMCC_CSI3PHYTIMER_CBCR,
        TB376FC_CAM_CAMCC_CSIPHY0_CBCR,
        TB376FC_CAM_CAMCC_CSI0PHYTIMER_CBCR,
        TB376FC_CAM_CAMCC_CSID_CSIPHY_RX_CB,
        TB376FC_CAM_CAMCC_CAMNOC_RT_IFEL_CB,
        TB376FC_CAM_CAMCC_IFE_LITE_CPHY_CBCR,
        TB376FC_CAM_CAMCC_IFE_LITE_CBCR,
        TB376FC_CAM_CAMCC_IFE_LITE_CSID_CBCR,
        TB376FC_CAM_CAMCC_IFE_LITE_AHB_CBCR,
        TB376FC_CAM_CAMCC_CCI0_CBCR,
        TB376FC_CAM_CAMCC_CAMNOC_RT_AXI_CBCR,
        TB376FC_CAM_CAMCC_CAMNOC_XO_CBCR,
        TB376FC_CAM_CAMCC_TITAN_SLEEP_CBCR
    };
    for (size_t i = 0U; i < 14U; ++i) {
        (void)cbcrDisable(ops, TB376FC_CAM_CAMCC_BASE + kP2Cbcrs[i]);
    }
}

static int enablePhase2BCsiphyClocks(
    const Tb376fcCamHwOps *ops,
    uint32_t timerRcgrOff,
    uint32_t timerCbcrOff,
    uint32_t phyCbcrOff) {
    /* Verified camcc-tuna.ko: cam_cc_csi{0,3}phytimer_clk_src = 400 MHz (PLL0 1200 / 3: cfg_src=1, hid=5 -> 0x105) */
    int rc = rcg2Configure(ops, TB376FC_CAM_CAMCC_BASE + timerRcgrOff, 1U, 5U, 0U, 0U);
    if (rc != TB376FC_CAM_OK) {
        gCamFailStep = 80U;
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + timerRcgrOff,
                         const_cast<uint32_t *>(&gCamFailReg));
        return rc;
    }
    rc = cbcrEnable(ops, TB376FC_CAM_CAMCC_BASE + timerCbcrOff);
    if (rc != TB376FC_CAM_OK) {
        gCamFailStep = 81U;
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + timerCbcrOff,
                         const_cast<uint32_t *>(&gCamFailReg));
        return rc;
    }
    rc = cbcrEnable(ops, TB376FC_CAM_CAMCC_BASE + phyCbcrOff);
    if (rc != TB376FC_CAM_OK) {
        gCamFailStep = 82U;
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + phyCbcrOff,
                         const_cast<uint32_t *>(&gCamFailReg));
        return rc;
    }
    return TB376FC_CAM_OK;
}

static int enablePhase2BCsiphy0Clocks(const Tb376fcCamHwOps *ops) {
    return enablePhase2BCsiphyClocks(
        ops,
        TB376FC_CAM_CAMCC_CSI0PHYTIMER_RCGR,
        TB376FC_CAM_CAMCC_CSI0PHYTIMER_CBCR,
        TB376FC_CAM_CAMCC_CSIPHY0_CBCR);
}

static int enablePhase2BCsiphy3Clocks(const Tb376fcCamHwOps *ops) {
    return enablePhase2BCsiphyClocks(
        ops,
        TB376FC_CAM_CAMCC_CSI3PHYTIMER_RCGR,
        TB376FC_CAM_CAMCC_CSI3PHYTIMER_CBCR,
        TB376FC_CAM_CAMCC_CSIPHY3_CBCR);
}

static void quiesceCsiphyQuiet(const Tb376fcCamHwOps *ops, uint64_t phy) {
    for (uint32_t i = 0U; i < 11U; ++i) {
        (void)safeWrite32(ops, phy + TB376FC_CAM_CSIPHY_REG_IRQ_FIRST + (4ULL * i), 0U);
    }
    (void)safeWrite32(ops, phy + TB376FC_CAM_CSIPHY_REG_RESET, 1U);
    doBarrier(ops);
}

static void quiesceCsiphy0Quiet(const Tb376fcCamHwOps *ops) {
    quiesceCsiphyQuiet(ops, TB376FC_CAM_CSIPHY0_BASE);
}

static int configureCsiphyV221(const Tb376fcCamHwOps *ops, uint64_t phy, uint16_t settleCnt) {
    /* Binary-verified stock camera.ko cam_csiphy_core_cfg (0x174150..0x174158, 0x17523c..0x1755cc):
     *   1. cam_csiphy_reset: 0x1000 = 0x0001 (reset enter) + poll status_regs_2_2_1+0x08 (0x10fc) BIT(7) (500 us x 20 = 10 ms)
     *   2. cam_csiphy_update_lane_selection: RMW 0x1014 |= 0x00d5 (4-lane D-PHY CLK + D0..D3)
     *   3. cam_csiphy_program_common_registers: 0x1084=0, 0x108c=0 (delay), 0x101c=0x7a, 0x1018=0x01
     *   4. cam_csiphy_config_dev: csiphy_2ph_v2_2_1_reg (103 writes) + csiphy_irq_reg_2_2_1 (11 writes, 100 us)
     *   5. cam_csiphy_release_from_reset_state AT THE VERY END: 0x1000 = 0x0002 ONLY (flags=0x10 2ph D-PHY;
     *      NEVER write 0x0000 combo or 0x000e 3-phase C-PHY!) */
    const uint32_t settle = static_cast<uint32_t>(settleCnt & 0xffU);

    /* 1. Reset enter + exact cam_csiphy_core_cfg (0x174158 + 0x175414..0x175434) 0x10fc BIT(7) poll */
    doCheckpoint(ops, 61U, settle);
    if (safeWrite32(ops, phy + TB376FC_CAM_CSIPHY_REG_RESET, TB376FC_CAM_CSIPHY_RESET_ENTER_VAL) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    doBarrier(ops);
    doUdelay(ops, 5U);
    uint32_t rstSt = 0U;
    bool rstReady = false;
    for (uint32_t i = 0U; i < 20U; ++i) {
        if (safeRead32(ops, phy + TB376FC_CAM_CSIPHY_REG_RESET_STATUS, &rstSt) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_MMIO;
        }
        if ((rstSt & TB376FC_CAM_CSIPHY_RESET_DONE_BIT) != 0U) {
            rstReady = true;
            break;
        }
        doUdelay(ops, 500U);
    }
    if (!rstReady) {
        gCamFailStep = 860U;
        gCamFailReg = rstSt;
        return TB376FC_CAM_ERR_MMIO;
    }

    /* 2. 4-lane D-PHY lane enable (RMW 0x1014 |= 0x00d5, cam_csiphy_update_lane_selection @ 0x175d98) */
    doCheckpoint(ops, 62U, rstSt);
    uint32_t curLaneEn = 0U;
    if (safeRead32(ops, phy + TB376FC_CAM_CSIPHY_REG_LANE_EN, &curLaneEn) != TB376FC_CAM_OK ||
        safeWrite32(ops, phy + TB376FC_CAM_CSIPHY_REG_LANE_EN,
                    curLaneEn | TB376FC_CAM_CSIPHY_LANE_EN_4L_DPHY) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    doBarrier(ops);

    /* 3. Common registers */
    if (safeWrite32(ops, phy + TB376FC_CAM_CSIPHY_REG_COMMON_1084, 0x0000U) != TB376FC_CAM_OK ||
        safeWrite32(ops, phy + TB376FC_CAM_CSIPHY_REG_COMMON_108C, 0x0000U) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    doBarrier(ops);
    doUdelay(ops, 5U);
    if (safeWrite32(ops, phy + TB376FC_CAM_CSIPHY_REG_COMMON_101C, 0x007aU) != TB376FC_CAM_OK ||
        safeWrite32(ops, phy + TB376FC_CAM_CSIPHY_REG_COMMON_1018, 0x0001U) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    doBarrier(ops);

    /* 4a. csiphy_2ph_v2_2_1_reg[0..24]: 5-lane bias & power-up (CLK, D0..D3) */
    static const uint32_t kAllLanes[5] = { 0x0e00U, 0x0000U, 0x0400U, 0x0800U, 0x0c00U };
    for (size_t i = 0U; i < 5U; ++i) {
        const uint64_t lb = phy + kAllLanes[i];
        if (safeWrite32(ops, lb + 0x94ULL, 0x00U) != TB376FC_CAM_OK ||
            safeWrite32(ops, lb + 0xa0ULL, 0x00U) != TB376FC_CAM_OK ||
            safeWrite32(ops, lb + 0x90ULL, 0x0fU) != TB376FC_CAM_OK ||
            safeWrite32(ops, lb + 0x98ULL, 0x08U) != TB376FC_CAM_OK ||
            safeWrite32(ops, lb + 0x94ULL, 0x07U) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_MMIO;
        }
        doBarrier(ops);
        doUdelay(ops, 215U);
    }

    /* 4b. csiphy_2ph_v2_2_1_reg[25..38]: Clock lane (0x0e00, 14 writes) */
    static const uint16_t kClkOffs[14] = {
        0x30U, 0x28U, 0x00U, 0x0cU, 0x38U, 0x2cU, 0x34U,
        0x1cU, 0x14U, 0x3cU, 0x04U, 0x20U, 0x08U, 0x10U
    };
    static const uint8_t kClkVals[14] = {
        0x00U, 0x04U, 0x80U, 0xffU, 0x1fU, 0x01U, 0x0fU,
        0x0aU, 0x60U, 0xb8U, 0x0cU, 0x00U, 0x00U /* settle */, 0x52U
    };
    for (size_t i = 0U; i < 14U; ++i) {
        const uint32_t v = (kClkOffs[i] == 0x08U) ? settle : static_cast<uint32_t>(kClkVals[i]);
        if (safeWrite32(ops, phy + 0x0e00ULL + kClkOffs[i], v) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_MMIO;
        }
    }

    /* 4c. csiphy_2ph_v2_2_1_reg[39..86]: Data lanes D0..D3 (12 writes x 4 = 48 writes) */
    static const uint16_t kDataOffs[12] = {
        0x30U, 0x00U, 0x38U, 0x2cU, 0x34U, 0x1cU,
        0x14U, 0x3cU, 0x04U, 0x20U, 0x08U, 0x10U
    };
    static const uint8_t kDataVals[12] = {
        0x00U, 0x8eU, 0xfeU, 0x01U, 0x0fU, 0x0aU,
        0x60U, 0xb8U, 0x0cU, 0x00U, 0x00U /* settle */, 0x52U
    };
    for (size_t lane = 1U; lane < 5U; ++lane) {
        const uint64_t lb = phy + kAllLanes[lane];
        for (size_t i = 0U; i < 12U; ++i) {
            const uint32_t v = (kDataOffs[i] == 0x08U) ? settle : static_cast<uint32_t>(kDataVals[i]);
            if (safeWrite32(ops, lb + kDataOffs[i], v) != TB376FC_CAM_OK) {
                return TB376FC_CAM_ERR_MMIO;
            }
        }
    }

    /* 4d. csiphy_2ph_v2_2_1_reg[87..102]: Skew calibration type=0x40 zeroed (<= 1.5 Gbps/lane, verified 0x1727a0!) */
    static const uint16_t kSkewOffs[4] = { 0x94U, 0x5cU, 0x60U, 0x64U };
    for (size_t lane = 1U; lane < 5U; ++lane) {
        const uint64_t lb = phy + kAllLanes[lane];
        for (size_t i = 0U; i < 4U; ++i) {
            if (safeWrite32(ops, lb + kSkewOffs[i], 0x00U) != TB376FC_CAM_OK) {
                return TB376FC_CAM_ERR_MMIO;
            }
        }
    }

    /* 5. csiphy_irq_reg_2_2_1 (11 writes + 105 us settle) + reset exit */
    doCheckpoint(ops, 63U, 0U);
    static const uint8_t kIrqVals[11] = {
        0xffU, 0xffU, 0xfbU, 0xffU, 0x7fU, 0xffU,
        0xffU, 0xefU, 0xffU, 0xffU, 0xffU
    };
    for (size_t i = 0U; i < 11U; ++i) {
        if (safeWrite32(ops, phy + TB376FC_CAM_CSIPHY_REG_IRQ_FIRST + (4ULL * i), kIrqVals[i]) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_MMIO;
        }
    }
    doBarrier(ops);
    doUdelay(ops, 105U);

    /* 6. Release from reset AT THE VERY END: 2-phase D-PHY non-combo ONLY (0x1000 = 0x0002)! */
    if (safeWrite32(ops, phy + TB376FC_CAM_CSIPHY_REG_RESET, TB376FC_CAM_CSIPHY_RESET_EXIT_2PH) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    doBarrier(ops);
    doUdelay(ops, 5U);
    return TB376FC_CAM_OK;
}

static int configureCsiphy0V221(const Tb376fcCamHwOps *ops, uint16_t settleCnt) {
    return configureCsiphyV221(ops, TB376FC_CAM_CSIPHY0_BASE, settleCnt);
}

/* 16-entry IEEE 802.3 CRC-32 nibble table in __TEXT,__const (0 B __DATA) */
static const uint32_t kCrc32Nib[16] = {
    UINT32_C(0x00000000), UINT32_C(0x1db71064), UINT32_C(0x3b6e20c8), UINT32_C(0x26d930ac),
    UINT32_C(0x76dc4190), UINT32_C(0x6b6b51f4), UINT32_C(0x4db26158), UINT32_C(0x5005713c),
    UINT32_C(0xedb88320), UINT32_C(0xf00f9344), UINT32_C(0xd6d6a3e8), UINT32_C(0xcb61b38c),
    UINT32_C(0x9b64c2b0), UINT32_C(0x86d3d2d4), UINT32_C(0xa00ae278), UINT32_C(0xbdbdf21c)
};

/* Factory-verified Front Sunwin GC08A8 initSettings (265 writes) & res0 3264x2448 (173 writes)
 * decoded verbatim from vendor_a/com.qti.sensormodule.malbec_sunwin_gc08a8.bin (0 B __DATA). */
static const Tb376fcCamReg8Pair kGc08a8InitSettings[265] = {
    { 0x031cU, 0x60U, 0U }, { 0x0337U, 0x04U, 0U }, { 0x0335U, 0x51U, 0U }, { 0x0336U, 0x70U, 0U }, { 0x0383U, 0xbbU, 0U }, { 0x031aU, 0x00U, 0U },
    { 0x0321U, 0x10U, 0U }, { 0x0327U, 0x03U, 0U }, { 0x0325U, 0x40U, 0U }, { 0x0326U, 0x23U, 0U }, { 0x0314U, 0x11U, 0U }, { 0x0315U, 0xd6U, 0U },
    { 0x0316U, 0x01U, 0U }, { 0x0334U, 0x40U, 0U }, { 0x0324U, 0x42U, 0U }, { 0x031cU, 0x00U, 0U }, { 0x031cU, 0x9fU, 0U }, { 0x039aU, 0x43U, 0U },
    { 0x0084U, 0x30U, 0U }, { 0x02b3U, 0x08U, 0U }, { 0x0057U, 0x0cU, 0U }, { 0x05c3U, 0x50U, 0U }, { 0x0311U, 0x90U, 0U }, { 0x05a0U, 0x02U, 0U },
    { 0x0074U, 0x0aU, 0U }, { 0x0059U, 0x11U, 0U }, { 0x0070U, 0x05U, 0U }, { 0x0101U, 0x00U, 0U }, { 0x0344U, 0x00U, 0U }, { 0x0345U, 0x06U, 0U },
    { 0x0346U, 0x00U, 0U }, { 0x0347U, 0x04U, 0U }, { 0x0348U, 0x0cU, 0U }, { 0x0349U, 0xd0U, 0U }, { 0x034aU, 0x09U, 0U }, { 0x034bU, 0x9cU, 0U },
    { 0x0202U, 0x09U, 0U }, { 0x0203U, 0x04U, 0U }, { 0x0340U, 0x09U, 0U }, { 0x0341U, 0xf4U, 0U }, { 0x0342U, 0x07U, 0U }, { 0x0343U, 0x1cU, 0U },
    { 0x0219U, 0x05U, 0U }, { 0x0226U, 0x00U, 0U }, { 0x0227U, 0x28U, 0U }, { 0x0e0aU, 0x00U, 0U }, { 0x0e0bU, 0x00U, 0U }, { 0x0e24U, 0x04U, 0U },
    { 0x0e25U, 0x04U, 0U }, { 0x0e26U, 0x00U, 0U }, { 0x0e27U, 0x10U, 0U }, { 0x0e01U, 0x74U, 0U }, { 0x0e03U, 0x47U, 0U }, { 0x0e04U, 0x33U, 0U },
    { 0x0e05U, 0x44U, 0U }, { 0x0e06U, 0x44U, 0U }, { 0x0e0cU, 0x1eU, 0U }, { 0x0e17U, 0x3aU, 0U }, { 0x0e18U, 0x3cU, 0U }, { 0x0e19U, 0x40U, 0U },
    { 0x0e1aU, 0x42U, 0U }, { 0x0e28U, 0x21U, 0U }, { 0x0e2bU, 0x68U, 0U }, { 0x0e2cU, 0x0dU, 0U }, { 0x0e2dU, 0x08U, 0U }, { 0x0e34U, 0xf4U, 0U },
    { 0x0e35U, 0x44U, 0U }, { 0x0e36U, 0x07U, 0U }, { 0x0e38U, 0x39U, 0U }, { 0x0210U, 0x13U, 0U }, { 0x0218U, 0x00U, 0U }, { 0x0241U, 0x88U, 0U },
    { 0x0e32U, 0x00U, 0U }, { 0x0e33U, 0x18U, 0U }, { 0x0e42U, 0x03U, 0U }, { 0x0e43U, 0x80U, 0U }, { 0x0e44U, 0x04U, 0U }, { 0x0e45U, 0x00U, 0U },
    { 0x0e4fU, 0x04U, 0U }, { 0x057aU, 0x20U, 0U }, { 0x0381U, 0x7cU, 0U }, { 0x0382U, 0x9bU, 0U }, { 0x0384U, 0xfbU, 0U }, { 0x0389U, 0x38U, 0U },
    { 0x038aU, 0x03U, 0U }, { 0x0390U, 0x6aU, 0U }, { 0x0391U, 0x0fU, 0U }, { 0x0392U, 0x60U, 0U }, { 0x0393U, 0xc1U, 0U }, { 0x0396U, 0x3fU, 0U },
    { 0x0398U, 0x22U, 0U }, { 0x031cU, 0x80U, 0U }, { 0x03feU, 0x10U, 0U }, { 0x03feU, 0x00U, 0U }, { 0x031cU, 0x9fU, 0U }, { 0x03feU, 0x00U, 0U },
    { 0x03feU, 0x00U, 0U }, { 0x03feU, 0x00U, 0U }, { 0x03feU, 0x00U, 0U }, { 0x031cU, 0x80U, 0U }, { 0x03feU, 0x10U, 0U }, { 0x03feU, 0x00U, 0U },
    { 0x031cU, 0x9fU, 0U }, { 0x0360U, 0x01U, 0U }, { 0x0360U, 0x00U, 0U }, { 0x0316U, 0x09U, 0U }, { 0x0a67U, 0x80U, 0U }, { 0x0313U, 0x00U, 0U },
    { 0x0a53U, 0x0eU, 0U }, { 0x0a65U, 0x17U, 0U }, { 0x0a68U, 0xa1U, 0U }, { 0x0a58U, 0x00U, 0U }, { 0x0aceU, 0x0cU, 0U }, { 0x00a4U, 0x00U, 0U },
    { 0x00a5U, 0x01U, 0U }, { 0x00a7U, 0x09U, 0U }, { 0x00a8U, 0x9cU, 0U }, { 0x00a9U, 0x0cU, 0U }, { 0x00aaU, 0xd0U, 0U }, { 0x0a8aU, 0x00U, 0U },
    { 0x0a8bU, 0xe0U, 0U }, { 0x0a8cU, 0x13U, 0U }, { 0x0a8dU, 0xe8U, 0U }, { 0x0a90U, 0x0aU, 0U }, { 0x0a91U, 0x10U, 0U }, { 0x0a92U, 0xf8U, 0U },
    { 0x0a71U, 0xf2U, 0U }, { 0x0a72U, 0x12U, 0U }, { 0x0a73U, 0x64U, 0U }, { 0x0a75U, 0x41U, 0U }, { 0x0a70U, 0x07U, 0U }, { 0x0313U, 0x80U, 0U },
    { 0x00a0U, 0x01U, 0U }, { 0x0080U, 0xd2U, 0U }, { 0x0081U, 0x3fU, 0U }, { 0x0087U, 0x51U, 0U }, { 0x0089U, 0x03U, 0U }, { 0x009bU, 0x40U, 0U },
    { 0x0096U, 0x81U, 0U }, { 0x0097U, 0x08U, 0U }, { 0x05a0U, 0x82U, 0U }, { 0x05acU, 0x00U, 0U }, { 0x05adU, 0x01U, 0U }, { 0x05aeU, 0x00U, 0U },
    { 0x0800U, 0x0aU, 0U }, { 0x0801U, 0x14U, 0U }, { 0x0802U, 0x28U, 0U }, { 0x0803U, 0x34U, 0U }, { 0x0804U, 0x0eU, 0U }, { 0x0805U, 0x33U, 0U },
    { 0x0806U, 0x03U, 0U }, { 0x0807U, 0x8aU, 0U }, { 0x0808U, 0x3eU, 0U }, { 0x0809U, 0x00U, 0U }, { 0x080aU, 0x28U, 0U }, { 0x080bU, 0x03U, 0U },
    { 0x080cU, 0x1dU, 0U }, { 0x080dU, 0x03U, 0U }, { 0x080eU, 0x16U, 0U }, { 0x080fU, 0x03U, 0U }, { 0x0810U, 0x10U, 0U }, { 0x0811U, 0x03U, 0U },
    { 0x0812U, 0x00U, 0U }, { 0x0813U, 0x00U, 0U }, { 0x0814U, 0x01U, 0U }, { 0x0815U, 0x00U, 0U }, { 0x0816U, 0x01U, 0U }, { 0x0817U, 0x00U, 0U },
    { 0x0818U, 0x00U, 0U }, { 0x0819U, 0x0aU, 0U }, { 0x081aU, 0x01U, 0U }, { 0x081bU, 0x6cU, 0U }, { 0x081cU, 0x00U, 0U }, { 0x081dU, 0x0bU, 0U },
    { 0x081eU, 0x02U, 0U }, { 0x081fU, 0x00U, 0U }, { 0x0820U, 0x00U, 0U }, { 0x0821U, 0x0cU, 0U }, { 0x0822U, 0x02U, 0U }, { 0x0823U, 0xd9U, 0U },
    { 0x0824U, 0x00U, 0U }, { 0x0825U, 0x0dU, 0U }, { 0x0826U, 0x03U, 0U }, { 0x0827U, 0xf0U, 0U }, { 0x0828U, 0x00U, 0U }, { 0x0829U, 0x0eU, 0U },
    { 0x082aU, 0x05U, 0U }, { 0x082bU, 0x94U, 0U }, { 0x082cU, 0x09U, 0U }, { 0x082dU, 0x6eU, 0U }, { 0x082eU, 0x07U, 0U }, { 0x082fU, 0xe6U, 0U },
    { 0x0830U, 0x10U, 0U }, { 0x0831U, 0x0eU, 0U }, { 0x0832U, 0x0bU, 0U }, { 0x0833U, 0x2cU, 0U }, { 0x0834U, 0x14U, 0U }, { 0x0835U, 0xaeU, 0U },
    { 0x0836U, 0x0fU, 0U }, { 0x0837U, 0xc4U, 0U }, { 0x0838U, 0x18U, 0U }, { 0x0839U, 0x0eU, 0U }, { 0x05acU, 0x01U, 0U }, { 0x059aU, 0x00U, 0U },
    { 0x059bU, 0x00U, 0U }, { 0x059cU, 0x01U, 0U }, { 0x0598U, 0x00U, 0U }, { 0x0597U, 0x14U, 0U }, { 0x05abU, 0x09U, 0U }, { 0x05a4U, 0x02U, 0U },
    { 0x05a3U, 0x05U, 0U }, { 0x05a0U, 0xc2U, 0U }, { 0x0207U, 0xc4U, 0U }, { 0x0208U, 0x01U, 0U }, { 0x0209U, 0x78U, 0U }, { 0x0204U, 0x04U, 0U },
    { 0x0205U, 0x00U, 0U }, { 0x0040U, 0x22U, 0U }, { 0x0041U, 0x20U, 0U }, { 0x0043U, 0x10U, 0U }, { 0x0044U, 0x00U, 0U }, { 0x0046U, 0x08U, 0U },
    { 0x0047U, 0xf0U, 0U }, { 0x0048U, 0x0fU, 0U }, { 0x004bU, 0x0fU, 0U }, { 0x004cU, 0x00U, 0U }, { 0x0050U, 0x5cU, 0U }, { 0x0051U, 0x44U, 0U },
    { 0x005bU, 0x03U, 0U }, { 0x00c0U, 0x00U, 0U }, { 0x00c1U, 0x80U, 0U }, { 0x00c2U, 0x31U, 0U }, { 0x00c3U, 0x00U, 0U }, { 0x0460U, 0x04U, 0U },
    { 0x0462U, 0x08U, 0U }, { 0x0464U, 0x0eU, 0U }, { 0x0466U, 0x0aU, 0U }, { 0x0468U, 0x12U, 0U }, { 0x046aU, 0x12U, 0U }, { 0x046cU, 0x10U, 0U },
    { 0x046eU, 0x0cU, 0U }, { 0x0461U, 0x03U, 0U }, { 0x0463U, 0x03U, 0U }, { 0x0465U, 0x03U, 0U }, { 0x0467U, 0x03U, 0U }, { 0x0469U, 0x04U, 0U },
    { 0x046bU, 0x04U, 0U }, { 0x046dU, 0x04U, 0U }, { 0x046fU, 0x04U, 0U }, { 0x0470U, 0x04U, 0U }, { 0x0472U, 0x10U, 0U }, { 0x0474U, 0x26U, 0U },
    { 0x0476U, 0x38U, 0U }, { 0x0478U, 0x20U, 0U }, { 0x047aU, 0x30U, 0U }, { 0x047cU, 0x38U, 0U }, { 0x047eU, 0x60U, 0U }, { 0x0471U, 0x05U, 0U },
    { 0x0473U, 0x05U, 0U }, { 0x0475U, 0x05U, 0U }, { 0x0477U, 0x05U, 0U }, { 0x0479U, 0x04U, 0U }, { 0x047bU, 0x04U, 0U }, { 0x047dU, 0x04U, 0U },
    { 0x047fU, 0x04U, 0U }
};

static const Tb376fcCamReg8Pair kGc08a8Res0Settings[173] = {
    { 0x031cU, 0x60U, 0U }, { 0x0337U, 0x04U, 0U }, { 0x0335U, 0x51U, 0U }, { 0x0336U, 0x70U, 0U }, { 0x0383U, 0xbbU, 0U }, { 0x031aU, 0x00U, 0U },
    { 0x0321U, 0x10U, 0U }, { 0x0327U, 0x03U, 0U }, { 0x0325U, 0x40U, 0U }, { 0x0326U, 0x23U, 0U }, { 0x0314U, 0x11U, 0U }, { 0x0315U, 0xd6U, 0U },
    { 0x0316U, 0x01U, 0U }, { 0x0334U, 0x40U, 0U }, { 0x0324U, 0x42U, 0U }, { 0x031cU, 0x00U, 0U }, { 0x031cU, 0x9fU, 0U }, { 0x0344U, 0x00U, 0U },
    { 0x0345U, 0x06U, 0U }, { 0x0346U, 0x00U, 0U }, { 0x0347U, 0x04U, 0U }, { 0x0348U, 0x0cU, 0U }, { 0x0349U, 0xd0U, 0U }, { 0x034aU, 0x09U, 0U },
    { 0x034bU, 0x9cU, 0U }, { 0x0202U, 0x09U, 0U }, { 0x0203U, 0x04U, 0U }, { 0x0340U, 0x09U, 0U }, { 0x0341U, 0xf4U, 0U }, { 0x0342U, 0x07U, 0U },
    { 0x0343U, 0x1cU, 0U }, { 0x0226U, 0x00U, 0U }, { 0x0227U, 0x28U, 0U }, { 0x0e38U, 0x39U, 0U }, { 0x0210U, 0x13U, 0U }, { 0x0218U, 0x00U, 0U },
    { 0x0241U, 0x88U, 0U }, { 0x0392U, 0x60U, 0U }, { 0x031cU, 0x80U, 0U }, { 0x03feU, 0x10U, 0U }, { 0x03feU, 0x00U, 0U }, { 0x031cU, 0x9fU, 0U },
    { 0x03feU, 0x00U, 0U }, { 0x03feU, 0x00U, 0U }, { 0x03feU, 0x00U, 0U }, { 0x03feU, 0x00U, 0U }, { 0x031cU, 0x80U, 0U }, { 0x03feU, 0x10U, 0U },
    { 0x03feU, 0x00U, 0U }, { 0x031cU, 0x9fU, 0U }, { 0x00a2U, 0x00U, 0U }, { 0x00a3U, 0x00U, 0U }, { 0x00abU, 0x00U, 0U }, { 0x00acU, 0x00U, 0U },
    { 0x05a0U, 0x82U, 0U }, { 0x05acU, 0x00U, 0U }, { 0x05adU, 0x01U, 0U }, { 0x05aeU, 0x00U, 0U }, { 0x0800U, 0x0aU, 0U }, { 0x0801U, 0x14U, 0U },
    { 0x0802U, 0x28U, 0U }, { 0x0803U, 0x34U, 0U }, { 0x0804U, 0x0eU, 0U }, { 0x0805U, 0x33U, 0U }, { 0x0806U, 0x03U, 0U }, { 0x0807U, 0x8aU, 0U },
    { 0x0808U, 0x3eU, 0U }, { 0x0809U, 0x00U, 0U }, { 0x080aU, 0x28U, 0U }, { 0x080bU, 0x03U, 0U }, { 0x080cU, 0x1dU, 0U }, { 0x080dU, 0x03U, 0U },
    { 0x080eU, 0x16U, 0U }, { 0x080fU, 0x03U, 0U }, { 0x0810U, 0x10U, 0U }, { 0x0811U, 0x03U, 0U }, { 0x0812U, 0x00U, 0U }, { 0x0813U, 0x00U, 0U },
    { 0x0814U, 0x01U, 0U }, { 0x0815U, 0x00U, 0U }, { 0x0816U, 0x01U, 0U }, { 0x0817U, 0x00U, 0U }, { 0x0818U, 0x00U, 0U }, { 0x0819U, 0x0aU, 0U },
    { 0x081aU, 0x01U, 0U }, { 0x081bU, 0x6cU, 0U }, { 0x081cU, 0x00U, 0U }, { 0x081dU, 0x0bU, 0U }, { 0x081eU, 0x02U, 0U }, { 0x081fU, 0x00U, 0U },
    { 0x0820U, 0x00U, 0U }, { 0x0821U, 0x0cU, 0U }, { 0x0822U, 0x02U, 0U }, { 0x0823U, 0xd9U, 0U }, { 0x0824U, 0x00U, 0U }, { 0x0825U, 0x0dU, 0U },
    { 0x0826U, 0x03U, 0U }, { 0x0827U, 0xf0U, 0U }, { 0x0828U, 0x00U, 0U }, { 0x0829U, 0x0eU, 0U }, { 0x082aU, 0x05U, 0U }, { 0x082bU, 0x94U, 0U },
    { 0x082cU, 0x09U, 0U }, { 0x082dU, 0x6eU, 0U }, { 0x082eU, 0x07U, 0U }, { 0x082fU, 0xe6U, 0U }, { 0x0830U, 0x10U, 0U }, { 0x0831U, 0x0eU, 0U },
    { 0x0832U, 0x0bU, 0U }, { 0x0833U, 0x2cU, 0U }, { 0x0834U, 0x14U, 0U }, { 0x0835U, 0xaeU, 0U }, { 0x0836U, 0x0fU, 0U }, { 0x0837U, 0xc4U, 0U },
    { 0x0838U, 0x18U, 0U }, { 0x0839U, 0x0eU, 0U }, { 0x05acU, 0x01U, 0U }, { 0x059aU, 0x00U, 0U }, { 0x059bU, 0x00U, 0U }, { 0x059cU, 0x01U, 0U },
    { 0x0598U, 0x00U, 0U }, { 0x0597U, 0x14U, 0U }, { 0x05abU, 0x09U, 0U }, { 0x05a4U, 0x02U, 0U }, { 0x05a3U, 0x05U, 0U }, { 0x05a0U, 0xc2U, 0U },
    { 0x0207U, 0xc4U, 0U }, { 0x0204U, 0x04U, 0U }, { 0x0205U, 0x00U, 0U }, { 0x0050U, 0x5cU, 0U }, { 0x0051U, 0x44U, 0U }, { 0x009aU, 0x00U, 0U },
    { 0x0351U, 0x00U, 0U }, { 0x0352U, 0x06U, 0U }, { 0x0353U, 0x00U, 0U }, { 0x0354U, 0x08U, 0U }, { 0x034cU, 0x0cU, 0U }, { 0x034dU, 0xc0U, 0U },
    { 0x034eU, 0x09U, 0U }, { 0x034fU, 0x90U, 0U }, { 0x0114U, 0x03U, 0U }, { 0x0180U, 0x67U, 0U }, { 0x0181U, 0xf0U, 0U }, { 0x0185U, 0x01U, 0U },
    { 0x0115U, 0x30U, 0U }, { 0x011bU, 0x12U, 0U }, { 0x011cU, 0x12U, 0U }, { 0x0121U, 0x06U, 0U }, { 0x0122U, 0x06U, 0U }, { 0x0123U, 0x15U, 0U },
    { 0x0124U, 0x01U, 0U }, { 0x0125U, 0x13U, 0U }, { 0x0126U, 0x08U, 0U }, { 0x0129U, 0x06U, 0U }, { 0x012aU, 0x08U, 0U }, { 0x012bU, 0x08U, 0U },
    { 0x0a73U, 0x60U, 0U }, { 0x0a70U, 0x11U, 0U }, { 0x0313U, 0x80U, 0U }, { 0x0affU, 0x00U, 0U }, { 0x0affU, 0x00U, 0U }, { 0x0affU, 0x00U, 0U },
    { 0x0affU, 0x00U, 0U }, { 0x0affU, 0x00U, 0U }, { 0x0affU, 0x00U, 0U }, { 0x0affU, 0x00U, 0U }, { 0x0affU, 0x00U, 0U }, { 0x0a70U, 0x00U, 0U },
    { 0x00a4U, 0x80U, 0U }, { 0x0316U, 0x01U, 0U }, { 0x0a67U, 0x00U, 0U }, { 0x0084U, 0x10U, 0U }, { 0x0102U, 0x09U, 0U }
};

/* Factory-verified Rear Q-Tech OV13B10 initSettings (129 writes; [0]=0x0103 SW_RESET + 5 ms delay),
 * TXD 0x0D43 init delta patch (4 writes), & res0 4208x3120 30fps RAW10 (44 writes) decoded verbatim
 * from vendor_a/com.qti.sensormodule.malbec_{qtech,txd}_ov13b10.bin (0 B __DATA). */
static const Tb376fcCamReg8Pair kOv13b10QtechInitSettings[129] = {
    { 0x0103U, 0x01U, 0U }, { 0x0303U, 0x01U, 0U }, { 0x0305U, 0x46U, 0U }, { 0x0321U, 0x00U, 0U }, { 0x0323U, 0x04U, 0U }, { 0x0324U, 0x01U, 0U },
    { 0x0325U, 0x51U, 0U }, { 0x0326U, 0x81U, 0U }, { 0x0327U, 0x05U, 0U }, { 0x3012U, 0x07U, 0U }, { 0x3013U, 0x32U, 0U }, { 0x3107U, 0x23U, 0U },
    { 0x3501U, 0x0cU, 0U }, { 0x3502U, 0x10U, 0U }, { 0x3504U, 0x08U, 0U }, { 0x3508U, 0x07U, 0U }, { 0x3509U, 0xc0U, 0U }, { 0x3600U, 0x16U, 0U },
    { 0x3601U, 0x54U, 0U }, { 0x3612U, 0x4eU, 0U }, { 0x3620U, 0x00U, 0U }, { 0x3621U, 0x28U, 0U }, { 0x3622U, 0xe6U, 0U }, { 0x3623U, 0x00U, 0U },
    { 0x3662U, 0x92U, 0U }, { 0x3666U, 0xbbU, 0U }, { 0x3667U, 0x44U, 0U }, { 0x366eU, 0xffU, 0U }, { 0x366fU, 0xf3U, 0U }, { 0x3675U, 0x44U, 0U },
    { 0x3676U, 0x00U, 0U }, { 0x367fU, 0xe9U, 0U }, { 0x3681U, 0x32U, 0U }, { 0x3682U, 0x1fU, 0U }, { 0x3683U, 0x0bU, 0U }, { 0x3684U, 0x0bU, 0U },
    { 0x3704U, 0x0fU, 0U }, { 0x3706U, 0x40U, 0U }, { 0x3708U, 0x3bU, 0U }, { 0x3709U, 0x72U, 0U }, { 0x370bU, 0xa2U, 0U }, { 0x3714U, 0x24U, 0U },
    { 0x371aU, 0x3eU, 0U }, { 0x3725U, 0x42U, 0U }, { 0x3739U, 0x12U, 0U }, { 0x3767U, 0x00U, 0U }, { 0x377aU, 0x0dU, 0U }, { 0x3789U, 0x18U, 0U },
    { 0x3790U, 0x40U, 0U }, { 0x3791U, 0xa2U, 0U }, { 0x37c2U, 0x04U, 0U }, { 0x37c3U, 0xf1U, 0U }, { 0x37d9U, 0x0cU, 0U }, { 0x37daU, 0x02U, 0U },
    { 0x37dcU, 0x02U, 0U }, { 0x37e1U, 0x04U, 0U }, { 0x37e2U, 0x0aU, 0U }, { 0x3800U, 0x00U, 0U }, { 0x3801U, 0x00U, 0U }, { 0x3802U, 0x00U, 0U },
    { 0x3803U, 0x08U, 0U }, { 0x3804U, 0x10U, 0U }, { 0x3805U, 0x8fU, 0U }, { 0x3806U, 0x0cU, 0U }, { 0x3807U, 0x47U, 0U }, { 0x3808U, 0x10U, 0U },
    { 0x3809U, 0x70U, 0U }, { 0x380aU, 0x0cU, 0U }, { 0x380bU, 0x30U, 0U }, { 0x380cU, 0x04U, 0U }, { 0x380dU, 0x98U, 0U }, { 0x380eU, 0x0cU, 0U },
    { 0x380fU, 0x7cU, 0U }, { 0x3811U, 0x0fU, 0U }, { 0x3813U, 0x08U, 0U }, { 0x3814U, 0x01U, 0U }, { 0x3815U, 0x01U, 0U }, { 0x3816U, 0x01U, 0U },
    { 0x3817U, 0x01U, 0U }, { 0x381fU, 0x08U, 0U }, { 0x3820U, 0x88U, 0U }, { 0x3821U, 0x00U, 0U }, { 0x3822U, 0x04U, 0U }, { 0x382eU, 0xe6U, 0U },
    { 0x3c80U, 0x00U, 0U }, { 0x3c87U, 0x01U, 0U }, { 0x3c8cU, 0x19U, 0U }, { 0x3c8dU, 0x1cU, 0U }, { 0x3ca0U, 0x00U, 0U }, { 0x3ca1U, 0x00U, 0U },
    { 0x3ca2U, 0x00U, 0U }, { 0x3ca3U, 0x00U, 0U }, { 0x3ca4U, 0x50U, 0U }, { 0x3ca5U, 0x11U, 0U }, { 0x3ca6U, 0x01U, 0U }, { 0x3ca7U, 0x00U, 0U },
    { 0x3ca8U, 0x00U, 0U }, { 0x3f02U, 0x2aU, 0U }, { 0x3f03U, 0x10U, 0U }, { 0x4008U, 0x02U, 0U }, { 0x4009U, 0x0fU, 0U }, { 0x400aU, 0x01U, 0U },
    { 0x400bU, 0x19U, 0U }, { 0x4011U, 0x21U, 0U }, { 0x4017U, 0x08U, 0U }, { 0x4019U, 0x04U, 0U }, { 0x401aU, 0x58U, 0U }, { 0x4032U, 0x1eU, 0U },
    { 0x4050U, 0x02U, 0U }, { 0x4051U, 0x09U, 0U }, { 0x405eU, 0x00U, 0U }, { 0x4066U, 0x02U, 0U }, { 0x4501U, 0x00U, 0U }, { 0x4502U, 0x10U, 0U },
    { 0x4505U, 0x00U, 0U }, { 0x4800U, 0x64U, 0U }, { 0x481bU, 0x3eU, 0U }, { 0x481fU, 0x30U, 0U }, { 0x4825U, 0x34U, 0U }, { 0x4837U, 0x0eU, 0U },
    { 0x484bU, 0x01U, 0U }, { 0x4883U, 0x02U, 0U }, { 0x5000U, 0xffU, 0U }, { 0x5001U, 0x0fU, 0U }, { 0x5045U, 0x20U, 0U }, { 0x5046U, 0x20U, 0U },
    { 0x5047U, 0xa4U, 0U }, { 0x5048U, 0x20U, 0U }, { 0x5049U, 0xa4U, 0U }
};

static const Tb376fcCamReg8Pair kOv13b10TxdInitPatch[4] = {
    { 0x0327U, 0x04U, 0U }, { 0x3621U, 0x68U, 0U }, { 0x3622U, 0x66U, 0U }, { 0x3623U, 0x03U, 0U }
};

static const Tb376fcCamReg8Pair kOv13b10Res0Settings[44] = {
    { 0x0305U, 0x46U, 0U }, { 0x0325U, 0x51U, 0U }, { 0x3501U, 0x0cU, 0U }, { 0x3502U, 0x10U, 0U }, { 0x3662U, 0x92U, 0U }, { 0x3714U, 0x24U, 0U },
    { 0x371aU, 0x3eU, 0U }, { 0x3739U, 0x12U, 0U }, { 0x37c2U, 0x04U, 0U }, { 0x37e2U, 0x0aU, 0U }, { 0x37e4U, 0x04U, 0U }, { 0x37d9U, 0x0cU, 0U },
    { 0x3800U, 0x00U, 0U }, { 0x3801U, 0x00U, 0U }, { 0x3802U, 0x00U, 0U }, { 0x3803U, 0x08U, 0U }, { 0x3804U, 0x10U, 0U }, { 0x3805U, 0x8fU, 0U },
    { 0x3806U, 0x0cU, 0U }, { 0x3807U, 0x47U, 0U }, { 0x3808U, 0x10U, 0U }, { 0x3809U, 0x70U, 0U }, { 0x380aU, 0x0cU, 0U }, { 0x380bU, 0x30U, 0U },
    { 0x380cU, 0x04U, 0U }, { 0x380dU, 0x98U, 0U }, { 0x380eU, 0x0cU, 0U }, { 0x380fU, 0x70U, 0U }, { 0x3811U, 0x0fU, 0U }, { 0x3813U, 0x08U, 0U },
    { 0x3814U, 0x01U, 0U }, { 0x3815U, 0x01U, 0U }, { 0x3816U, 0x01U, 0U }, { 0x3817U, 0x01U, 0U }, { 0x3820U, 0x88U, 0U }, { 0x4008U, 0x02U, 0U },
    { 0x4009U, 0x0fU, 0U }, { 0x4050U, 0x02U, 0U }, { 0x4051U, 0x09U, 0U }, { 0x4501U, 0x00U, 0U }, { 0x4505U, 0x00U, 0U }, { 0x4837U, 0x0eU, 0U },
    { 0x5000U, 0xffU, 0U }, { 0x5001U, 0x0fU, 0U }
};

/* Factory-verified Rear OV13B10 res1 16:9 crop delta (4208x2368, malbec_qtech_ov13b10.bin, 0 B __DATA). */
static const Tb376fcCamReg8Pair kOv13b10Res1CropDelta[6] = {
    { 0x3802U, 0x01U, 0U }, { 0x3803U, 0x78U, 0U }, { 0x3806U, 0x0aU, 0U },
    { 0x3807U, 0xd7U, 0U }, { 0x380aU, 0x09U, 0U }, { 0x380bU, 0x40U, 0U }
};

static void camCopyVolatile(void *dst, const void *src, size_t len) {
    if (!dst || !src || len == 0U) {
        return;
    }
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const volatile uint8_t *s = static_cast<const volatile uint8_t *>(src);
    for (size_t i = 0U; i < len; ++i) {
        d[i] = s[i];
    }
}

static int smmuClearSmrSlot(const Tb376fcCamHwOps *ops, uint32_t slot, uint32_t useExids) {
    const uint64_t smrPa  = TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_SMR_BASE + (4ULL * slot);
    const uint64_t s2crPa = TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_S2CR_BASE + (4ULL * slot);
    if (useExids != 0U) {
        if (safeWrite32(ops, s2crPa, (2U << 16)) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_SMMU;
        }
        doBarrier(ops);
        if (safeWrite32(ops, smrPa, 0U) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_SMMU;
        }
        doBarrier(ops);
        return TB376FC_CAM_OK;
    }
    if (safeWrite32(ops, smrPa, 0U) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_SMMU;
    }
    doBarrier(ops);
    (void)safeWrite32(ops, s2crPa, (2U << 16));
    doBarrier(ops);
    return TB376FC_CAM_OK;
}

static int smmuProgramSmrSlot(
    const Tb376fcCamHwOps *ops,
    uint32_t slot,
    uint32_t sid,
    uint32_t bank,
    uint32_t useExids) {
    const uint64_t smrPa  = TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_SMR_BASE + (4ULL * slot);
    const uint64_t s2crPa = TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_S2CR_BASE + (4ULL * slot);
    if (useExids != 0U) {
        if (safeWrite32(ops, s2crPa, bank & 0xffU) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_SMMU;
        }
        doBarrier(ops);
        if (safeWrite32(ops, smrPa, sid & 0xffffU) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_SMMU;
        }
        doBarrier(ops);
        if (safeWrite32(ops, s2crPa, (1U << 10) | (bank & 0xffU)) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_SMMU;
        }
    } else {
        if (safeWrite32(ops, s2crPa, bank & 0xffU) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_SMMU;
        }
        doBarrier(ops);
        if (safeWrite32(ops, smrPa, (1U << 31) | (sid & 0x7fffU)) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_SMMU;
        }
    }
    doBarrier(ops);
    return TB376FC_CAM_OK;
}

static int smmuTlbInvalidateAndSync(const Tb376fcCamHwOps *ops, uint64_t cbBase) {
    if (safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_TLBIALL, 0U) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_SMMU;
    }
    doBarrier(ops);
    if (safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_TLBSYNC, 0U) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_SMMU;
    }
    doBarrier(ops);
    return pollMaskEq(
        ops,
        cbBase + TB376FC_CAM_SMMU_CB_TLBSTATUS,
        TB376FC_CAM_SMMU_TLBSTATUS_SACTIVE,
        0U,
        kPollLimitShort,
        1U) == TB376FC_CAM_OK ? TB376FC_CAM_OK : TB376FC_CAM_ERR_SMMU;
}

static int checkPhaseGuard(
    const Tb376fcCamHwOps *ops,
    uint64_t startNs,
    int32_t *ioPeakDc,
    bool *outThermalTripped,
    bool *outWatchdogTripped) {
    const int wrc = checkWatchdogAndSleep(ops, startNs);
    if (wrc != TB376FC_CAM_OK) {
        if (wrc == TB376FC_CAM_ERR_WATCHDOG && outWatchdogTripped) {
            *outWatchdogTripped = true;
        }
        return wrc;
    }
    int32_t peakDc = 0;
    const int trc = tb376fc_cam_check_thermal_guard(ops, &peakDc);
    if (ioPeakDc && peakDc > *ioPeakDc) {
        *ioPeakDc = peakDc;
    }
    if (trc == TB376FC_CAM_ERR_THERMAL) {
        if (outThermalTripped) {
            *outThermalTripped = true;
        }
        return TB376FC_CAM_ERR_THERMAL;
    }
    return TB376FC_CAM_OK;
}

}  // namespace

/* ============================================================================
 * Pure Helper & Safety Firewall API (extern "C")
 * ============================================================================ */

extern "C" void tb376fc_cam_zero_volatile(void *dst, size_t len) {
    if (!dst || len == 0U) {
        return;
    }
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0U; i < len; ++i) {
        p[i] = 0U;
    }
}

extern "C" Tb376fcCamBootMode tb376fc_cam_parse_boot_mode(uint32_t raw_arg) {
    if (raw_arg == 1U) {
        return TB376FC_CAM_MODE_PHASE1;
    }
    if (raw_arg == 2U) {
        return TB376FC_CAM_MODE_PHASE2A;
    }
    if (raw_arg == 3U) {
        return TB376FC_CAM_MODE_PHASE1_ASYNC;
    }
    if (raw_arg == 4U) {
        return TB376FC_CAM_MODE_PHASE2B;
    }
    if (raw_arg == 5U) {
        return TB376FC_CAM_MODE_PHASE2B_REAR;
    }
    if (raw_arg == 6U) {
        return TB376FC_CAM_MODE_RING_SELFTEST;
    }
    if (raw_arg == 7U) {
        return TB376FC_CAM_MODE_SERVICE;
    }
    return TB376FC_CAM_MODE_OFF;
}

extern "C" bool tb376fc_cam_is_forbidden_pa(uint64_t pa, uint64_t bytes) {
    if (bytes == 0ULL) {
        return true;
    }
    if (pa > UINT64_MAX - bytes) {
        return true;
    }
    const uint64_t end = pa + bytes;
    if (pa < TB376FC_CAM_PA_MIN || end > TB376FC_CAM_PA_36BIT_LIMIT) {
        return true;
    }
    /* Forbidden TLMM gap [0x0f000000, 0x0f100000) (TZ/XPU SError) */
    if (rangesOverlapU64(pa, end, TB376FC_CAM_TLMM_FORBID_BASE, TB376FC_CAM_TLMM_FORBID_END)) {
        return true;
    }
    /* Forbidden SPMI write aperture [0x0c500000, 0x0c900000) (flash/charger protection) */
    if (rangesOverlapU64(pa, end, TB376FC_CAM_SPMI_WR_FORBID_BASE, TB376FC_CAM_SPMI_WR_FORBID_END)) {
        return true;
    }
    /* Forbidden TZ/QTEE/ICP camera_region(0x94f00000, 0x95700000)/disp_rdump/high-tail */
    if (rangesOverlapU64(pa, end, TB376FC_CAM_FORBID_TZ0_BASE, TB376FC_CAM_FORBID_TZ0_END) ||
        rangesOverlapU64(pa, end, TB376FC_CAM_FORBID_TZ1_BASE, TB376FC_CAM_FORBID_TZ1_END) ||
        rangesOverlapU64(pa, end, TB376FC_CAM_FORBID_CAMFW_BASE, TB376FC_CAM_FORBID_CAMFW_END) ||
        rangesOverlapU64(pa, end, TB376FC_CAM_FORBID_TZ2_BASE, TB376FC_CAM_FORBID_TZ2_END) ||
        rangesOverlapU64(pa, end, TB376FC_CAM_FORBID_TZ3_BASE, TB376FC_CAM_FORBID_TZ3_END) ||
        rangesOverlapU64(pa, end, TB376FC_CAM_FORBID_RDUMP_BASE, TB376FC_CAM_FORBID_RDUMP_END) ||
        rangesOverlapU64(pa, end, TB376FC_CAM_FORBID_TZ4_BASE, TB376FC_CAM_FORBID_TZ4_END) ||
        rangesOverlapU64(pa, end, TB376FC_CAM_FORBID_HITAIL_BASE, TB376FC_CAM_FORBID_HITAIL_END)) {
        return true;
    }
    return false;
}

extern "C" bool tb376fc_cam_is_reserved_gpio(uint32_t gpio) {
    /* running.dts qcom,gpios-reserved = <54, 4, 5, 6, 7, 82, 83> */
    switch (gpio) {
        case 4U:
        case 5U:
        case 6U:
        case 7U:
        case 54U:
        case 82U:
        case 83U:
            return true;
        default:
            return false;
    }
}

extern "C" bool tb376fc_cam_is_allowed_gpio(uint32_t gpio) {
    if (tb376fc_cam_is_reserved_gpio(gpio)) {
        return false;
    }
    /* Strict 10-GPIO camera whitelist verified from running.dts */
    switch (gpio) {
        case TB376FC_CAM_GPIO_FRONT_RST:   /* 3  */
        case TB376FC_CAM_GPIO_REAR_RST:    /* 28 */
        case TB376FC_CAM_GPIO_FRONT_VANA:  /* 59 */
        case TB376FC_CAM_GPIO_REAR_MCLK:   /* 64 */
        case TB376FC_CAM_GPIO_FRONT_MCLK:  /* 65 */
        case TB376FC_CAM_GPIO_CCI0_SDA0:   /* 70 */
        case TB376FC_CAM_GPIO_CCI0_SCL0:   /* 71 */
        case TB376FC_CAM_GPIO_CCI0_SDA1:   /* 72 */
        case TB376FC_CAM_GPIO_CCI0_SCL1:   /* 73 */
        case TB376FC_CAM_GPIO_REAR_VANA:   /* 74 */
            return true;
        default:
            return false;
    }
}

extern "C" bool tb376fc_cam_smmu_is_excluded_cb(uint32_t cb, uint32_t num_s2_cb, uint32_t num_cb) {
    if (cb < num_s2_cb || cb >= num_cb) {
        return true;
    }
    /* Cross-track excluded APPS_SMMU CBs:
     * 0=UFS, 2=DPU+DP, 3=USB DWC3, 10=Wi-Fi, 11=Audio+IMU, 12=VPU, 13=TZ/XPU hazard, 82=Touch */
    switch (cb) {
        case 0U:
        case 2U:
        case 3U:
        case 10U:
        case 11U:
        case 12U:
        case 13U:
        case 82U:
            return true;
        default:
            return false;
    }
}

extern "C" int tb376fc_cam_rpmh_validate_write(uint32_t addr, uint32_t data) {
    const uint32_t base = addr & ~UINT32_C(0xff);
    const uint32_t off  = addr & UINT32_C(0xff);

    /* ABSOLUTE FIREWALL: NEVER touch shared PHY rails ldob2 or ldob4! */
    if (base == TB376FC_CAM_VRM_ADDR_LDOB2_SHARED ||
        base == TB376FC_CAM_VRM_ADDR_LDOB4_SHARED ||
        addr == TB376FC_CAM_ARC_ADDR_CX_LVL ||
        addr == TB376FC_CAM_ARC_ADDR_MX_LVL) {
        return TB376FC_CAM_ERR_FORBIDDEN_RAIL;
    }

    /* Shared Display/Camera mmcx.lvl, mxc.lvl, MM0: ONLY non-zero active corner votes allowed;
     * NEVER write 0 (never collapse shared mmcx/mxc/MM0 while internal Dual-DSI is active!). */
    if (addr == TB376FC_CAM_ARC_ADDR_MMCX_LVL) {
        return (data >= 1U && data <= 7U) ? TB376FC_CAM_OK : TB376FC_CAM_ERR_FORBIDDEN_RAIL;
    }
    if (addr == TB376FC_CAM_ARC_ADDR_MXC_LVL) {
        return (data >= 1U && data <= 10U) ? TB376FC_CAM_OK : TB376FC_CAM_ERR_FORBIDDEN_RAIL;
    }
    if (addr == TB376FC_CAM_BCM_ADDR_MM0) {
        return (data != 0U) ? TB376FC_CAM_OK : TB376FC_CAM_ERR_FORBIDDEN_RAIL;
    }

    /* Dedicated camera-only VRM rails with strict voltage caps */
    uint32_t maxMv = 0U;
    if (base == TB376FC_CAM_VRM_ADDR_LDOG1) {
        maxMv = 1980U;
    } else if (base == TB376FC_CAM_VRM_ADDR_LDOD3 || base == TB376FC_CAM_VRM_ADDR_LDOD1) {
        maxMv = 1250U;
    } else if (base == TB376FC_CAM_VRM_ADDR_LDOB14) {
        maxMv = 3000U;
    } else {
        return TB376FC_CAM_ERR_FORBIDDEN_RAIL;
    }

    if (off == TB376FC_CAM_VRM_REG_VOLTAGE) {
        return (data >= 600U && data <= maxMv) ? TB376FC_CAM_OK : TB376FC_CAM_ERR_FORBIDDEN_RAIL;
    }
    if (off == TB376FC_CAM_VRM_REG_ENABLE) {
        return (data <= 1U) ? TB376FC_CAM_OK : TB376FC_CAM_ERR_FORBIDDEN_RAIL;
    }
    if (off == TB376FC_CAM_VRM_REG_MODE) {
        return (data == TB376FC_CAM_VRM_MODE_LPM || data == TB376FC_CAM_VRM_MODE_HPM)
            ? TB376FC_CAM_OK
            : TB376FC_CAM_ERR_FORBIDDEN_RAIL;
    }
    return TB376FC_CAM_ERR_FORBIDDEN_RAIL;
}

extern "C" int tb376fc_cam_rail_set(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    Tb376fcCamRailId rail,
    bool enable) {
    if (!ops || !rails) {
        return TB376FC_CAM_ERR_ARG;
    }

    /* NEVER disable shared rails ldob2 or ldob4! Treat enable as read-only no-op (0 RPMh traffic). */
    if (rail == TB376FC_CAM_RAIL_LDOB2 || rail == TB376FC_CAM_RAIL_LDOB4) {
        if (!enable) {
            rails->shared_rail_rejects += 1U;
            return TB376FC_CAM_ERR_FORBIDDEN_RAIL;
        }
        return TB376FC_CAM_OK;
    }

    uint32_t vrmBase = 0U;
    uint32_t mv = 0U;
    switch (rail) {
        case TB376FC_CAM_RAIL_LDOG1:
            vrmBase = TB376FC_CAM_VRM_ADDR_LDOG1;
            mv = TB376FC_CAM_VRM_MV_VIO;
            if (enable) {
                if (rails->ldog1_refs > 0U) {
                    rails->ldog1_refs += 1U;
                    return TB376FC_CAM_OK;
                }
            } else {
                if (rails->ldog1_refs > 1U) {
                    rails->ldog1_refs -= 1U;
                    return TB376FC_CAM_OK;
                }
            }
            break;
        case TB376FC_CAM_RAIL_LDOD3:
            vrmBase = TB376FC_CAM_VRM_ADDR_LDOD3;
            mv = TB376FC_CAM_VRM_MV_VDIG;
            break;
        case TB376FC_CAM_RAIL_LDOD1:
            vrmBase = TB376FC_CAM_VRM_ADDR_LDOD1;
            mv = TB376FC_CAM_VRM_MV_VDIG;
            break;
        case TB376FC_CAM_RAIL_LDOB14:
            vrmBase = TB376FC_CAM_VRM_ADDR_LDOB14;
            mv = TB376FC_CAM_VRM_MV_VAF;
            break;
        default:
            return TB376FC_CAM_ERR_FORBIDDEN_RAIL;
    }

    int rc = TB376FC_CAM_OK;
    if (enable) {
        /* Exact stock camera.ko cam_soc_util_regulator_enable (0x226a4):
         *   Phase 1: program VOLTAGE + MODE while output FET is still DISABLED so cold rails
         *            (notably ldod1 qcom,init-voltage = 1800 mV -> 1210 mV) settle BEFORE enabling!
         *   Phase 2: after 200 us VRM settle, send ENABLE = 1 in a separate Active TCS transaction. */
        const uint32_t cfgAddrs[2] = {
            vrmBase + TB376FC_CAM_VRM_REG_VOLTAGE,
            vrmBase + TB376FC_CAM_VRM_REG_MODE
        };
        const uint32_t cfgDatas[2] = {
            mv,
            TB376FC_CAM_VRM_MODE_HPM
        };
        const bool cfgWaits[2] = { true, true };
        rc = rpmhSendActiveBatch(ops, cfgAddrs, cfgDatas, cfgWaits, 2U);
        if (rc == TB376FC_CAM_OK) {
            doUdelay(ops, TB376FC_CAM_VRM_PRESET_SETTLE_US);
            const uint32_t enAddr[1] = { vrmBase + TB376FC_CAM_VRM_REG_ENABLE };
            const uint32_t enData[1] = { 1U };
            const bool enWait[1]     = { true };
            rc = rpmhSendActiveBatch(ops, enAddr, enData, enWait, 1U);
        }
    } else {
        const uint32_t addrs[1] = { vrmBase + TB376FC_CAM_VRM_REG_ENABLE };
        const uint32_t datas[1] = { 0U };
        const bool waits[1] = { true };
        rc = rpmhSendActiveBatch(ops, addrs, datas, waits, 1U);
    }

    if (rc != TB376FC_CAM_OK) {
        return rc;
    }

    switch (rail) {
        case TB376FC_CAM_RAIL_LDOG1:
            rails->ldog1_refs = enable ? 1U : 0U;
            break;
        case TB376FC_CAM_RAIL_LDOD3:
            rails->ldod3_on = enable ? 1U : 0U;
            break;
        case TB376FC_CAM_RAIL_LDOD1:
            rails->ldod1_on = enable ? 1U : 0U;
            break;
        case TB376FC_CAM_RAIL_LDOB14:
            rails->ldob14_on = enable ? 1U : 0U;
            break;
        default:
            break;
    }
    return TB376FC_CAM_OK;
}

extern "C" int tb376fc_cam_flash_set_current_ma(Tb376fcCamRailState *rails, uint32_t ma) {
    if (!rails) {
        return TB376FC_CAM_ERR_ARG;
    }
    /* Flash LED pmxr2230_flash@ee00 is PERMANENTLY LOCKED OFF (0 mA)! */
    rails->flash_current_ma = TB376FC_CAM_FLASH_LOCKED_MA;
    if (ma != TB376FC_CAM_FLASH_LOCKED_MA) {
        rails->flash_lockout_rejects += 1U;
        return TB376FC_CAM_ERR_FLASH_LOCKED;
    }
    return TB376FC_CAM_OK;
}

extern "C" bool tb376fc_cam_watchdog_expired(uint64_t start_ns, uint64_t now_ns) {
    if (now_ns < start_ns) {
        return false;
    }
    return (now_ns - start_ns) >= TB376FC_CAM_WATCHDOG_NS;
}

extern "C" int tb376fc_cam_tsens_decode_sn(uint32_t raw_reg, int32_t *out_deci_c) {
    if (!out_deci_c) {
        return TB376FC_CAM_ERR_ARG;
    }
    *out_deci_c = 0;
    if ((raw_reg & TB376FC_CAM_TSENS_SN_VALID_BIT) == 0U) {
        return TB376FC_CAM_ERR_MMIO;
    }
    /* 12-bit signed two's complement deci-degC (matches Tb376fcSmartBattery.cpp) */
    const uint32_t u12 = raw_reg & TB376FC_CAM_TSENS_SN_TEMP_MASK;
    const int32_t deciC = static_cast<int32_t>((u12 ^ 0x800U) - 0x800U);
    if (deciC < -400 || deciC > 2040) {
        return TB376FC_CAM_ERR_MMIO;
    }
    *out_deci_c = deciC;
    return TB376FC_CAM_OK;
}

extern "C" int tb376fc_cam_check_thermal_guard(const Tb376fcCamHwOps *ops, int32_t *out_peak_dc) {
    if (!ops || !ops->read32) {
        return TB376FC_CAM_ERR_ARG;
    }
    int32_t peakDc = -400;
    uint32_t validCount = 0U;

    static const uint32_t kTsensMaxPerCtrl[TB376FC_CAM_TSENS_COUNT] = {8U, 11U, 15U, 5U};
    for (uint32_t c = 0U; c < TB376FC_CAM_TSENS_COUNT; ++c) {
        const uint64_t srotPa = TB376FC_CAM_TSENS0_SROT_BASE + (static_cast<uint64_t>(c) * TB376FC_CAM_TSENS_MAP_SIZE);
        const uint64_t tmPa   = TB376FC_CAM_TSENS0_TM_BASE   + (static_cast<uint64_t>(c) * TB376FC_CAM_TSENS_MAP_SIZE);
        uint32_t ctrl = 0U;
        if (safeRead32(ops, srotPa + TB376FC_CAM_TSENS_SROT_CTRL_OFF, &ctrl) != TB376FC_CAM_OK) {
            continue;
        }
        if ((ctrl & TB376FC_CAM_TSENS_SROT_EN_BIT) == 0U) {
            continue;
        }
        const uint32_t maxS = (kTsensMaxPerCtrl[c] <= TB376FC_CAM_TSENS_MAX_SENSORS)
            ? kTsensMaxPerCtrl[c] : TB376FC_CAM_TSENS_MAX_SENSORS;
        for (uint32_t s = 0U; s < maxS; ++s) {
            uint32_t raw = 0U;
            if (safeRead32(ops, tmPa + TB376FC_CAM_TSENS_TM_SN_STATUS_OFF + (4ULL * s), &raw) != TB376FC_CAM_OK) {
                continue;
            }
            int32_t deciC = 0;
            if (tb376fc_cam_tsens_decode_sn(raw, &deciC) == TB376FC_CAM_OK) {
                validCount += 1U;
                if (deciC > peakDc) {
                    peakDc = deciC;
                }
            }
        }
    }

    if (out_peak_dc) {
        *out_peak_dc = (validCount > 0U) ? peakDc : 0;
    }
    if (validCount > 0U && peakDc >= TB376FC_CAM_THERMAL_CUTOFF_DC) {
        return TB376FC_CAM_ERR_THERMAL;
    }
    return TB376FC_CAM_OK;
}

extern "C" int tb376fc_cam_gpio_config(
    const Tb376fcCamHwOps *ops,
    uint32_t gpio,
    uint32_t func,
    uint32_t pull,
    bool output_en,
    bool i2c_pull,
    uint32_t out_val) {
    if (!ops) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (!tb376fc_cam_is_allowed_gpio(gpio)) {
        return TB376FC_CAM_ERR_FORBIDDEN_GPIO;
    }
    const uint64_t base = TB376FC_CAM_TLMM_SAFE_BASE + (static_cast<uint64_t>(gpio) * TB376FC_CAM_TLMM_GPIO_STRIDE);
    if (base < TB376FC_CAM_TLMM_SAFE_BASE || (base + 8ULL) > TB376FC_CAM_TLMM_SAFE_END) {
        return TB376FC_CAM_ERR_FORBIDDEN_PA;
    }

    /* Drive desired output level BEFORE asserting OE to prevent glitches */
    if (output_en) {
        const uint32_t ioVal = (out_val != 0U) ? TB376FC_CAM_TLMM_IO_OUT_BIT : 0U;
        const int rc = safeWrite32(ops, base + TB376FC_CAM_TLMM_REG_IN_OUT, ioVal);
        if (rc != TB376FC_CAM_OK) {
            return rc;
        }
        doBarrier(ops);
    }

    /* RMW CFG preserving upper bits (BIT(11) EGPIO_PRESENT, BIT(12) EGPIO_ENABLE on SM8735P).
     * Binary-verified running.dts:6781 + pinctrl-msm.ko (0x2150/0x239c): GPIO 3 (CAM_RESET3) is
     * an ADSP-shared EGPIO requiring qcom,apps (BIT(12)=1 when BIT(11)==1) so APPS controls it
     * even after ADSP/SSCRPCD boots at t=16s! */
    uint32_t curCfg = 0U;
    int rc = safeRead32(ops, base + TB376FC_CAM_TLMM_REG_CFG, &curCfg);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    const uint32_t clearMask = UINT32_C(0x3ff) | TB376FC_CAM_TLMM_CFG_I2C_PULL;
    uint32_t newCfg = (curCfg & ~clearMask) |
                      (pull & 0x3U) |
                      ((func & 0xfU) << 2) |
                      ((TB376FC_CAM_TLMM_DRV_2MA & 0x7U) << 6) |
                      (output_en ? TB376FC_CAM_TLMM_CFG_OE : 0U) |
                      (i2c_pull ? TB376FC_CAM_TLMM_CFG_I2C_PULL : 0U);
    if (gpio == TB376FC_CAM_GPIO_FRONT_RST &&
        (curCfg & TB376FC_CAM_TLMM_CFG_EGPIO_PRESENT) != 0U) {
        newCfg |= TB376FC_CAM_TLMM_CFG_EGPIO_ENABLE;
    }
    rc = safeWrite32(ops, base + TB376FC_CAM_TLMM_REG_CFG, newCfg);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    doBarrier(ops);
    return TB376FC_CAM_OK;
}

extern "C" int tb376fc_cam_gpio_set(const Tb376fcCamHwOps *ops, uint32_t gpio, uint32_t out_val) {
    if (!ops) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (!tb376fc_cam_is_allowed_gpio(gpio)) {
        return TB376FC_CAM_ERR_FORBIDDEN_GPIO;
    }
    const uint64_t base = TB376FC_CAM_TLMM_SAFE_BASE + (static_cast<uint64_t>(gpio) * TB376FC_CAM_TLMM_GPIO_STRIDE);
    const uint32_t ioVal = (out_val != 0U) ? TB376FC_CAM_TLMM_IO_OUT_BIT : 0U;
    const int rc = safeWrite32(ops, base + TB376FC_CAM_TLMM_REG_IN_OUT, ioVal);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    doBarrier(ops);
    return TB376FC_CAM_OK;
}

extern "C" int tb376fc_cam_gpio_read_out(const Tb376fcCamHwOps *ops, uint32_t gpio, uint32_t *out_val) {
    if (!ops || !out_val) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (!tb376fc_cam_is_allowed_gpio(gpio)) {
        return TB376FC_CAM_ERR_FORBIDDEN_GPIO;
    }
    const uint64_t base = TB376FC_CAM_TLMM_SAFE_BASE + (static_cast<uint64_t>(gpio) * TB376FC_CAM_TLMM_GPIO_STRIDE);
    uint32_t ioReg = 0U;
    const int rc = safeRead32(ops, base + TB376FC_CAM_TLMM_REG_IN_OUT, &ioReg);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    *out_val = ((ioReg & TB376FC_CAM_TLMM_IO_OUT_BIT) != 0U) ? 1U : 0U;
    return TB376FC_CAM_OK;
}

extern "C" int tb376fc_cam_cci_read_reg16(
    const Tb376fcCamHwOps *ops,
    uint32_t master,
    Tb376fcCamCciFreqMode freq_mode,
    uint8_t sid7,
    uint16_t reg_addr,
    uint16_t *out_val,
    uint64_t start_ns) {
    if (!ops || !out_val || master > 1U || sid7 == 0U || sid7 > 0x7fU) {
        return TB376FC_CAM_ERR_ARG;
    }
    *out_val = 0U;

    int rc = checkWatchdogAndSleep(ops, start_ns);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    rc = cciProgramMasterTiming(ops, master, freq_mode);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }

    const uint64_t b = TB376FC_CAM_CCI0_BASE;
    const uint32_t rdDoneBit = (master == 0U) ? TB376FC_CAM_CCI_IRQ0_M0_RD_DONE : TB376FC_CAM_CCI_IRQ0_M1_RD_DONE;
    const uint32_t nackBit   = (master == 0U) ? TB376FC_CAM_CCI_IRQ1_M0_NACK    : TB376FC_CAM_CCI_IRQ1_M1_NACK;
    const uint32_t err1Mask  = (master == 0U) ? TB376FC_CAM_CCI_IRQ1_M0_ERR_MASK : TB376FC_CAM_CCI_IRQ1_M1_ERR_MASK;

    /* Clear stale IRQ flags before queueing read command */
    (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_0, TB376FC_CAM_CCI_IRQ_MASK_0_ALL);
    (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_1, TB376FC_CAM_CCI_IRQ_MASK_1_ALL);
    (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_GLOBAL_CLR, 1U);

    /* Exact camera.ko cam_cci_read Queue 1 FIFO words for 16-bit big-endian reg -> 2-byte read */
    const uint32_t regHi = static_cast<uint32_t>((reg_addr >> 8) & 0xffU);
    const uint32_t regLo = static_cast<uint32_t>(reg_addr & 0xffU);
    const uint32_t qWords[5] = {
        TB376FC_CAM_CCI_CMD_LOCK,
        TB376FC_CAM_CCI_CMD_SET_PARAM | (static_cast<uint32_t>(sid7) << 4),
        TB376FC_CAM_CCI_CMD_WRITE_DISABLE_P | (2U << 4) | (regHi << 8) | (regLo << 16),
        TB376FC_CAM_CCI_CMD_READ | (2U << 4),
        TB376FC_CAM_CCI_CMD_UNLOCK
    };
    const uint64_t loadPa = b + TB376FC_CAM_CCI_Q_LOAD_DATA(master, 1U);
    for (size_t i = 0U; i < 5U; ++i) {
        rc = safeWrite32(ops, loadPa, qWords[i]);
        if (rc != TB376FC_CAM_OK) {
            return rc;
        }
    }
    doBarrier(ops);

    uint32_t curCnt = 0U;
    rc = safeRead32(ops, b + TB376FC_CAM_CCI_Q_CUR_WORD_CNT(master, 1U), &curCnt);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    const uint32_t execCnt = (curCnt != 0U) ? curCnt : 5U;
    rc = safeWrite32(ops, b + TB376FC_CAM_CCI_Q_EXEC_WORD_CNT(master, 1U), execCnt);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    doBarrier(ops);

    /* Trigger Queue 1: M0 Q1 = bit 1 (0x02), M1 Q1 = bit 3 (0x08) */
    const uint32_t startBit = 1U << (1U | (master << 1));
    rc = safeWrite32(ops, b + TB376FC_CAM_CCI_QUEUE_START, startBit);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    doBarrier(ops);

    for (uint32_t i = 0U; i < kPollLimitShort; ++i) {
        const int wrc = checkWatchdogAndSleep(ops, start_ns);
        if (wrc != TB376FC_CAM_OK) {
            cciResetMasterQuiet(ops, master);
            return wrc;
        }
        uint32_t st0 = 0U;
        uint32_t st1 = 0U;
        if (safeRead32(ops, b + TB376FC_CAM_CCI_IRQ_STATUS_0, &st0) != TB376FC_CAM_OK ||
            safeRead32(ops, b + TB376FC_CAM_CCI_IRQ_STATUS_1, &st1) != TB376FC_CAM_OK) {
            cciResetMasterQuiet(ops, master);
            return TB376FC_CAM_ERR_MMIO;
        }
        if ((st1 & (nackBit | err1Mask)) != 0U || (st0 & TB376FC_CAM_CCI_IRQ0_ERR_MASK) != 0U) {
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_0, st0);
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_1, st1);
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_GLOBAL_CLR, 1U);
            cciResetMasterQuiet(ops, master);
            return TB376FC_CAM_ERR_CCI_NACK;
        }
        if ((st0 & rdDoneBit) != 0U) {
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_0, st0);
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_1, st1);
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_GLOBAL_CLR, 1U);

            uint32_t lvl = 0U;
            uint32_t rawWord = 0U;
            if (safeRead32(ops, b + TB376FC_CAM_CCI_M_READ_BUF_LEVEL(master), &lvl) != TB376FC_CAM_OK ||
                safeRead32(ops, b + TB376FC_CAM_CCI_M_READ_DATA(master), &rawWord) != TB376FC_CAM_OK) {
                return TB376FC_CAM_ERR_MMIO;
            }
            /* Verified stock camera.ko cam_cci_read (0x15bc14..0x15bdd8):
             * READ_BUF_LEVEL returns word count ((num_bytes>>2)+1 == 1 for 2-byte read).
             * In the first 32-bit word popped from READ_DATA, byte 0 is a dummy byte;
             * byte 1 ([15:8]) is sensor MSB and byte 2 ([23:16]) is sensor LSB! */
            if (lvl < 1U) {
                return TB376FC_CAM_ERR_CCI_NACK;
            }
            const uint16_t val16 = static_cast<uint16_t>(
                (((rawWord >> 8) & 0xffU) << 8) | ((rawWord >> 16) & 0xffU));
            *out_val = val16;
            return TB376FC_CAM_OK;
        }
        doUdelay(ops, 50U);
    }

    cciResetMasterQuiet(ops, master);
    return TB376FC_CAM_ERR_CCI_TIMEOUT;
}

extern "C" int tb376fc_cam_force_shutdown_and_audit(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    Tb376fcCamShutdownAudit *out_audit) {
    if (!ops || !rails || !out_audit) {
        return TB376FC_CAM_ERR_ARG;
    }
    tb376fc_cam_zero_volatile(out_audit, sizeof(*out_audit));

    /* 1. Flash LED lockout invariant: always 0 mA */
    rails->flash_current_ma = TB376FC_CAM_FLASH_LOCKED_MA;

    /* 1.5 Ensure GCC AHB keep-alive bridges are un-gated before auditing CAMCC / MCLKCC registers */
    (void)cbcrEnableNoHaltCheck(ops, TB376FC_CAM_GCC_CAM_WIN_BASE + TB376FC_CAM_GCC_CAMERA_AHB_OFF);
    (void)cbcrEnableNoHaltCheck(ops, TB376FC_CAM_GCC_MCLK_WIN_BASE + TB376FC_CAM_GCC_MCLK_AHB_OFF);

    /* 2. If Titan Top GDSC is currently powered ON, stop any active TPG13 / CSID / IFE-Lite0 DMA */
    uint32_t preGdscr = 0U;
    uint32_t preCfgGdscr = 0U;
    const bool gdscReadOk =
        (safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_GDSCR, &preGdscr) == TB376FC_CAM_OK) &&
        (safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_CFG_GDSC, &preCfgGdscr) == TB376FC_CAM_OK);
    const bool gdscWasOn = gdscReadOk &&
        ((((preGdscr | preCfgGdscr) & TB376FC_CAM_GDSCR_PWR_ON) != 0U) ||
         ((preCfgGdscr & UINT32_C(0x00010000)) != 0U));
    if (gdscWasOn) {
        uint32_t cphyCbcr = 0U;
        if (safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_CPHY_CBCR, &cphyCbcr) == TB376FC_CAM_OK &&
            (cphyCbcr & TB376FC_CAM_CBCR_CLK_ENABLE) != 0U &&
            (cphyCbcr & TB376FC_CAM_CBCR_CLK_OFF) == 0U) {
            uint32_t tpgCtrl = 0U;
            if (safeRead32(ops, TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_CTRL, &tpgCtrl) == TB376FC_CAM_OK &&
                tpgCtrl != 0U) {
                (void)safeWrite32(ops, TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_TOP_CLEAR, 0U);
                (void)safeWrite32(ops, TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_CTRL, 0U);
            }
        }
        uint32_t ifelAhbCbcr = 0U;
        if (safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_AHB_CBCR, &ifelAhbCbcr) == TB376FC_CAM_OK &&
            (ifelAhbCbcr & TB376FC_CAM_CBCR_CLK_ENABLE) != 0U &&
            (ifelAhbCbcr & TB376FC_CAM_CBCR_CLK_OFF) == 0U) {
            (void)safeWrite32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_CFG, 0U);
            (void)safeWrite32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RDI0_CTRL, 0U);
            (void)safeWrite32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_CTRL, 0U);
        }
        uint32_t csiphy0Cbcr = 0U;
        if (safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSIPHY0_CBCR, &csiphy0Cbcr) == TB376FC_CAM_OK &&
            (csiphy0Cbcr & TB376FC_CAM_CBCR_CLK_ENABLE) != 0U &&
            (csiphy0Cbcr & TB376FC_CAM_CBCR_CLK_OFF) == 0U) {
            quiesceCsiphy0Quiet(ops);
        }
        uint32_t csiphy3Cbcr = 0U;
        if (safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSIPHY3_CBCR, &csiphy3Cbcr) == TB376FC_CAM_OK &&
            (csiphy3Cbcr & TB376FC_CAM_CBCR_CLK_ENABLE) != 0U &&
            (csiphy3Cbcr & TB376FC_CAM_CBCR_CLK_OFF) == 0U) {
            quiesceCsiphyQuiet(ops, TB376FC_CAM_CSIPHY3_BASE);
        }
        doBarrier(ops);
    }

    /* 3. Force ALL dedicated camera control GPIOs LOW and suspended (never touch reserved GPIOs!) */
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_RST, TB376FC_CAM_TLMM_FUNC_GPIO,
                                  TB376FC_CAM_TLMM_PULL_DOWN, true, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_RST, TB376FC_CAM_TLMM_FUNC_GPIO,
                                  TB376FC_CAM_TLMM_PULL_DOWN, true, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_VANA, TB376FC_CAM_TLMM_FUNC_GPIO,
                                  TB376FC_CAM_TLMM_PULL_DOWN, true, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_VANA, TB376FC_CAM_TLMM_FUNC_GPIO,
                                  TB376FC_CAM_TLMM_PULL_DOWN, true, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_MCLK, TB376FC_CAM_TLMM_FUNC_GPIO,
                                  TB376FC_CAM_TLMM_PULL_DOWN, true, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_MCLK, TB376FC_CAM_TLMM_FUNC_GPIO,
                                  TB376FC_CAM_TLMM_PULL_DOWN, true, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SDA0, TB376FC_CAM_TLMM_FUNC_ALT1,
                                  TB376FC_CAM_TLMM_PULL_DOWN, false, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SCL0, TB376FC_CAM_TLMM_FUNC_ALT1,
                                  TB376FC_CAM_TLMM_PULL_DOWN, false, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SDA1, TB376FC_CAM_TLMM_FUNC_ALT1,
                                  TB376FC_CAM_TLMM_PULL_DOWN, false, false, 0U);
    (void)tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SCL1, TB376FC_CAM_TLMM_FUNC_ALT1,
                                  TB376FC_CAM_TLMM_PULL_DOWN, false, false, 0U);

    /* 4. Gate MCLK0 and MCLK1 OFF */
    (void)setMclkEnabled(ops, 0U, false);
    (void)setMclkEnabled(ops, 1U, false);

    /* 5. Force ALL 4 dedicated camera VRM rails OFF (NEVER touch shared ldob2/ldob4 or force-off mmcx!) */
    rails->ldog1_refs = (rails->ldog1_refs > 1U) ? 1U : rails->ldog1_refs;
    const int rcLdog1  = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOG1, false);
    const int rcLdod3  = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOD3, false);
    const int rcLdod1  = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOD1, false);
    const int rcLdob14 = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOB14, false);
    /* Release software mmcx vote flag without writing 0 to shared Display mmcx.lvl */
    rails->mmcx_voted = 0U;

    /* 6. Release CRM votes (only if GDSC was ON), disable camera block CBCRs, and collapse cam_cc_titan_top_gdsc */
    disablePhase2AClocksQuiet(ops, gdscWasOn);
    (void)collapseTitanTopGdsc(ops);

    /* 7. Full hardware readback shutdown audit */
    uint32_t g74 = 1U, g59 = 1U, g28 = 1U, g3 = 1U;
    const bool g74Ok = (tb376fc_cam_gpio_read_out(ops, TB376FC_CAM_GPIO_REAR_VANA, &g74) == TB376FC_CAM_OK);
    const bool g59Ok = (tb376fc_cam_gpio_read_out(ops, TB376FC_CAM_GPIO_FRONT_VANA, &g59) == TB376FC_CAM_OK);
    const bool g28Ok = (tb376fc_cam_gpio_read_out(ops, TB376FC_CAM_GPIO_REAR_RST, &g28) == TB376FC_CAM_OK);
    const bool g3Ok  = (tb376fc_cam_gpio_read_out(ops, TB376FC_CAM_GPIO_FRONT_RST, &g3) == TB376FC_CAM_OK);

    out_audit->gpio74_low = g74Ok && (g74 == 0U);
    out_audit->gpio59_low = g59Ok && (g59 == 0U);
    out_audit->gpio28_low = g28Ok && (g28 == 0U);
    out_audit->gpio3_low  = g3Ok  && (g3 == 0U);

    uint32_t m0 = 0U, m1 = 0U, gdscr = 0U, cfgGdscr = 0U;
    const bool m0Ok = (safeRead32(ops, TB376FC_CAM_MCLKCC_BASE + TB376FC_CAM_MCLK0_CBCR, &m0) == TB376FC_CAM_OK);
    const bool m1Ok = (safeRead32(ops, TB376FC_CAM_MCLKCC_BASE + TB376FC_CAM_MCLK1_CBCR, &m1) == TB376FC_CAM_OK);
    const bool gOk  = (safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_GDSCR, &gdscr) == TB376FC_CAM_OK);
    const bool cOk  = (safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_CFG_GDSC, &cfgGdscr) == TB376FC_CAM_OK);

    out_audit->mclk0_cbcr_rb = m0;
    out_audit->mclk1_cbcr_rb = m1;
    out_audit->gdscr_rb      = gdscr;
    out_audit->cfg_gdscr_rb  = cfgGdscr;

    out_audit->mclk0_off = m0Ok && ((m0 & TB376FC_CAM_CBCR_CLK_ENABLE) == 0U);
    out_audit->mclk1_off = m1Ok && ((m1 & TB376FC_CAM_CBCR_CLK_ENABLE) == 0U);
    out_audit->gdsc_collapsed =
        gOk && cOk &&
        ((gdscr & TB376FC_CAM_GDSCR_SW_COLLAPSE) != 0U) &&
        ((cfgGdscr & UINT32_C(0x00010000)) == 0U) &&
        (((gdscr | cfgGdscr) & TB376FC_CAM_GDSCR_PWR_ON) == 0U);
    out_audit->dedicated_rails_off =
        (rcLdog1 == TB376FC_CAM_OK) &&
        (rcLdod3 == TB376FC_CAM_OK) &&
        (rcLdod1 == TB376FC_CAM_OK) &&
        (rcLdob14 == TB376FC_CAM_OK) &&
        (rails->ldog1_refs == 0U) &&
        (rails->ldod3_on == 0U) &&
        (rails->ldod1_on == 0U) &&
        (rails->ldob14_on == 0U);
    out_audit->shared_rails_untouched = true;
    out_audit->flash_locked_off = (rails->flash_current_ma == TB376FC_CAM_FLASH_LOCKED_MA);

    out_audit->all_off =
        out_audit->gpio74_low &&
        out_audit->gpio59_low &&
        out_audit->gpio28_low &&
        out_audit->gpio3_low &&
        out_audit->mclk0_off &&
        out_audit->mclk1_off &&
        out_audit->gdsc_collapsed &&
        out_audit->dedicated_rails_off &&
        out_audit->shared_rails_untouched &&
        out_audit->flash_locked_off;

    return out_audit->all_off ? TB376FC_CAM_OK : TB376FC_CAM_ERR_SHUTDOWN_AUDIT;
}

extern "C" int tb376fc_cam_run_phase1_probe(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    Tb376fcCamPhase1Result *out_res) {
    if (!ops || !rails || !out_res) {
        return TB376FC_CAM_ERR_ARG;
    }
    tb376fc_cam_zero_volatile(out_res, sizeof(*out_res));
    rails->flash_current_ma = TB376FC_CAM_FLASH_LOCKED_MA;
    gCamFailStep = 0U;
    gCamFailReg  = 0U;

    const uint64_t startNs = doNowNs(ops);
    int status = checkPhaseGuard(
        ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);

    /* Bring up shared camera clock/GDSC infrastructure (0 CRM/CSIPHY/IFE clocks needed for Phase 1!) */
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 1U, static_cast<uint32_t>(out_res->peak_temp_dc));
        status = voteActiveMmcxCorner(ops, rails);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableGccCameraBridge(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableCamCcProbeKeepAlive(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableTitanTopGdsc(ops);
    }
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 2U, gCamRpmhDiag);
        status = enableCamCcCommonClocks(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableCci0Clock(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = cciInitController(ops, startNs);
        if (status == TB376FC_CAM_ERR_WATCHDOG) {
            out_res->watchdog_tripped = true;
        }
    }

    /* -------- Slot 0: Rear OV13B10 Probe (CCI0 M0, 0x6C / 7-bit 0x36, reg 0x300B) -------- */
    if (status == TB376FC_CAM_OK) {
        status = checkPhaseGuard(
            ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
    }
    if (status == TB376FC_CAM_OK) {
        bool rearPowered = false;
        doCheckpoint(ops, 10U, 0U);
        int rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SDA0, TB376FC_CAM_TLMM_FUNC_ALT1,
                                          TB376FC_CAM_TLMM_PULL_UP, false, true, 0U);
        if (rrc == TB376FC_CAM_OK) {
            rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SCL0, TB376FC_CAM_TLMM_FUNC_ALT1,
                                          TB376FC_CAM_TLMM_PULL_UP, false, true, 0U);
        }
        if (rrc == TB376FC_CAM_OK) {
            rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_MCLK, TB376FC_CAM_TLMM_FUNC_ALT1,
                                          TB376FC_CAM_TLMM_PULL_NONE, false, false, 0U);
        }
        if (rrc == TB376FC_CAM_OK) {
            rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_VANA, TB376FC_CAM_TLMM_FUNC_GPIO,
                                          TB376FC_CAM_TLMM_PULL_NONE, true, false, 0U);
        }
        if (rrc == TB376FC_CAM_OK) {
            /* Exact Rear OV13B10 Power-Up (spec_a7_camera.md §1.3):
             * RESET(28)=0 (1ms) -> MCLK0=24MHz (1ms) -> VANA(74)=1 (4ms)
             * -> VIO(ldog1)=1.8V (4ms) -> VDIG(ldod3)=1.21V (9ms) -> RESET(28)=1 (11ms) */
            rearPowered = true;
            rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_RST, TB376FC_CAM_TLMM_FUNC_GPIO,
                                          TB376FC_CAM_TLMM_PULL_NONE, true, false, 0U);
        }
        if (rrc == TB376FC_CAM_OK) {
            doMsleep(ops, 1U);
            rrc = setMclkEnabled(ops, 0U, true);
        }
        if (rrc == TB376FC_CAM_OK) {
            doCheckpoint(ops, 11U, 0U);
            doMsleep(ops, 1U);
            rrc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_REAR_VANA, 1U);
        }
        if (rrc == TB376FC_CAM_OK) {
            doMsleep(ops, 4U);
            rrc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOG1, true);
        }
        if (rrc == TB376FC_CAM_OK) {
            doCheckpoint(ops, 12U, gCamRpmhDiag);
            doMsleep(ops, 4U);
            rrc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOD3, true);
        }
        if (rrc == TB376FC_CAM_OK) {
            doMsleep(ops, 9U);
            rrc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_REAR_RST, 1U);
        }
        if (rrc == TB376FC_CAM_OK) {
            doMsleep(ops, 11U);
            rrc = checkPhaseGuard(
                ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
        }
        if (rrc == TB376FC_CAM_OK) {
            uint16_t chipId = 0U;
            rrc = tb376fc_cam_cci_read_reg16(
                ops, 0U, TB376FC_CAM_CCI_FREQ_1M,
                TB376FC_CAM_REAR_OV13B10_SID7, TB376FC_CAM_REAR_OV13B10_ID_REG,
                &chipId, startNs);
            if (rrc == TB376FC_CAM_ERR_CCI_NACK || rrc == TB376FC_CAM_ERR_CCI_TIMEOUT) {
                /* Safe single retry at 400 kHz Fast mode before power-down */
                rrc = tb376fc_cam_cci_read_reg16(
                    ops, 0U, TB376FC_CAM_CCI_FREQ_400K,
                    TB376FC_CAM_REAR_OV13B10_SID7, TB376FC_CAM_REAR_OV13B10_ID_REG,
                    &chipId, startNs);
            }
            if (rrc == TB376FC_CAM_OK) {
                out_res->rear_chip_id = chipId;
                if (chipId == TB376FC_CAM_REAR_OV13B10_ID_QTECH ||
                    chipId == TB376FC_CAM_REAR_OV13B10_ID_TXD) {
                    out_res->rear_found = true;
                }
            } else if (rrc == TB376FC_CAM_ERR_WATCHDOG) {
                out_res->watchdog_tripped = true;
                status = rrc;
            } else if (rrc == TB376FC_CAM_ERR_SLEEP_ABORT || rrc == TB376FC_CAM_ERR_THERMAL) {
                status = rrc;
            } else {
                gCamFailStep = 60U;
                gCamFailReg = static_cast<uint32_t>(-rrc);
            }
            doCheckpoint(ops, 13U, static_cast<uint32_t>(chipId));
        } else {
            status = rrc;
        }
        /* IMMEDIATELY execute exact Rear power-down */
        if (rearPowered) {
            powerDownRearExact(ops, rails);
        }
    }

    /* -------- Slot 1: Front Dual-Source Probe (OV08F10 -> clean power-cycle -> GC08A8) -------- */
    if (status == TB376FC_CAM_OK) {
        status = checkPhaseGuard(
            ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
    }
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 20U, 0U);
        int frc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SDA1, TB376FC_CAM_TLMM_FUNC_ALT1,
                                          TB376FC_CAM_TLMM_PULL_UP, false, true, 0U);
        if (frc == TB376FC_CAM_OK) {
            frc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SCL1, TB376FC_CAM_TLMM_FUNC_ALT1,
                                          TB376FC_CAM_TLMM_PULL_UP, false, true, 0U);
        }
        if (frc == TB376FC_CAM_OK) {
            frc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_MCLK, TB376FC_CAM_TLMM_FUNC_ALT1,
                                          TB376FC_CAM_TLMM_PULL_NONE, false, false, 0U);
        }
        if (frc == TB376FC_CAM_OK) {
            frc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_VANA, TB376FC_CAM_TLMM_FUNC_GPIO,
                                          TB376FC_CAM_TLMM_PULL_NONE, true, false, 0U);
        }

        /* Attempt 1: O-Film OV08F10 (0x20 / 7-bit 0x10, reg 0x0001 == 0x0846, 400 kHz) */
        if (frc == TB376FC_CAM_OK) {
            /* Exact OV08F10 Power-Up:
             * RESET(3)=0 (1ms) -> VIO(ldog1) (4ms) -> MCLK1 (1ms)
             * -> VANA(59)=1 (4ms) -> VDIG(ldod1) (9ms) -> RESET(3)=1 (11ms) */
            frc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_RST, TB376FC_CAM_TLMM_FUNC_GPIO,
                                          TB376FC_CAM_TLMM_PULL_NONE, true, false, 0U);
            if (frc == TB376FC_CAM_OK) {
                doMsleep(ops, 1U);
                frc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOG1, true);
            }
            if (frc == TB376FC_CAM_OK) {
                doMsleep(ops, 4U);
                frc = setMclkEnabled(ops, 1U, true);
            }
            if (frc == TB376FC_CAM_OK) {
                doCheckpoint(ops, 21U, gCamRpmhDiag);
                doMsleep(ops, 1U);
                frc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_VANA, 1U);
            }
            if (frc == TB376FC_CAM_OK) {
                uint32_t g3Cfg = 0U;
                (void)safeRead32(ops,
                    TB376FC_CAM_TLMM_SAFE_BASE + (TB376FC_CAM_GPIO_FRONT_RST * TB376FC_CAM_TLMM_GPIO_STRIDE),
                    &g3Cfg);
                doCheckpoint(ops, 22U, g3Cfg);
                doMsleep(ops, 4U);
                frc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOD1, true);
            }
            if (frc == TB376FC_CAM_OK) {
                doMsleep(ops, 9U);
                frc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_RST, 1U);
            }
            if (frc == TB376FC_CAM_OK) {
                doMsleep(ops, 11U);
                frc = checkPhaseGuard(
                    ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
            }
            if (frc == TB376FC_CAM_OK) {
                uint16_t fId = 0U;
                const int r1 = tb376fc_cam_cci_read_reg16(
                    ops, 1U, TB376FC_CAM_CCI_FREQ_400K,
                    TB376FC_CAM_FRONT_OV08F10_SID7, TB376FC_CAM_FRONT_OV08F10_ID_REG,
                    &fId, startNs);
                if (r1 == TB376FC_CAM_OK && fId == TB376FC_CAM_FRONT_OV08F10_ID_EXP) {
                    out_res->front_found = true;
                    out_res->front_chip_id = fId;
                    out_res->front_source = TB376FC_CAM_FRONT_OV08F10;
                } else if (r1 == TB376FC_CAM_ERR_WATCHDOG) {
                    out_res->watchdog_tripped = true;
                    status = r1;
                } else if (r1 == TB376FC_CAM_ERR_SLEEP_ABORT || r1 == TB376FC_CAM_ERR_THERMAL) {
                    status = r1;
                } else {
                    gCamFailStep = 61U;
                    gCamFailReg = (static_cast<uint32_t>(fId) << 16) | static_cast<uint32_t>(-r1);
                }
                doCheckpoint(ops, 23U, (static_cast<uint32_t>(fId) << 16) |
                             ((r1 < 0) ? static_cast<uint32_t>(-r1) : 0U));
            } else {
                status = frc;
            }
            /* IMMEDIATELY execute exact OV08F10 power-down */
            powerDownFrontOv08f10Exact(ops, rails);
        } else {
            status = frc;
        }

        /* Attempt 2 (Fallback): Sunwin GC08A8 (0x62 / 7-bit 0x31, reg 0x03F0 == 0x08A8, 1 MHz / 400 kHz) */
        if (status == TB376FC_CAM_OK && !out_res->front_found) {
            status = checkPhaseGuard(
                ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
        }
        if (status == TB376FC_CAM_OK && !out_res->front_found) {
            out_res->front_fallback_used = true;
            cciResetMasterQuiet(ops, 1U);

            /* Exact GC08A8 Power-Up:
             * RESET(3)=0 (1ms) -> MCLK1 (5ms) -> VIO(ldog1) (4ms)
             * -> VDIG(ldod1) (4ms) -> VANA(59)=1 (4ms) -> RESET(3)=1 (4ms) */
            doCheckpoint(ops, 30U, 0U);
            int grc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_RST, 0U);
            if (grc == TB376FC_CAM_OK) {
                doMsleep(ops, 1U);
                grc = setMclkEnabled(ops, 1U, true);
            }
            if (grc == TB376FC_CAM_OK) {
                doMsleep(ops, 5U);
                grc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOG1, true);
            }
            if (grc == TB376FC_CAM_OK) {
                doCheckpoint(ops, 31U, gCamRpmhDiag);
                doMsleep(ops, 4U);
                grc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOD1, true);
            }
            if (grc == TB376FC_CAM_OK) {
                doCheckpoint(ops, 32U, gCamRpmhDiag);
                doMsleep(ops, 4U);
                grc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_VANA, 1U);
            }
            if (grc == TB376FC_CAM_OK) {
                doMsleep(ops, 4U);
                grc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_RST, 1U);
            }
            if (grc == TB376FC_CAM_OK) {
                doMsleep(ops, 4U);
                grc = checkPhaseGuard(
                    ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
            }
            if (grc == TB376FC_CAM_OK) {
                uint16_t gId = 0U;
                int r2 = tb376fc_cam_cci_read_reg16(
                    ops, 1U, TB376FC_CAM_CCI_FREQ_1M,
                    TB376FC_CAM_FRONT_GC08A8_SID7, TB376FC_CAM_FRONT_GC08A8_ID_REG,
                    &gId, startNs);
                if (r2 == TB376FC_CAM_ERR_CCI_NACK || r2 == TB376FC_CAM_ERR_CCI_TIMEOUT) {
                    r2 = tb376fc_cam_cci_read_reg16(
                        ops, 1U, TB376FC_CAM_CCI_FREQ_400K,
                        TB376FC_CAM_FRONT_GC08A8_SID7, TB376FC_CAM_FRONT_GC08A8_ID_REG,
                        &gId, startNs);
                }
                if (r2 == TB376FC_CAM_OK && gId == TB376FC_CAM_FRONT_GC08A8_ID_EXP) {
                    out_res->front_found = true;
                    out_res->front_chip_id = gId;
                    out_res->front_source = TB376FC_CAM_FRONT_GC08A8;
                } else if (r2 == TB376FC_CAM_ERR_WATCHDOG) {
                    out_res->watchdog_tripped = true;
                    status = r2;
                } else if (r2 == TB376FC_CAM_ERR_SLEEP_ABORT || r2 == TB376FC_CAM_ERR_THERMAL) {
                    status = r2;
                } else {
                    gCamFailStep = 62U;
                    gCamFailReg = (static_cast<uint32_t>(gId) << 16) | static_cast<uint32_t>(-r2);
                }
                doCheckpoint(ops, 33U, static_cast<uint32_t>(gId));
            } else {
                status = grc;
            }
            /* IMMEDIATELY execute exact GC08A8 power-down */
            doCheckpoint(ops, 34U, 0U);
            powerDownFrontGc08a8Exact(ops, rails);
        }

        suspendFrontGpios(ops);
    }

    /* MANDATORY: Always force full shutdown & readback audit before returning! */
    doCheckpoint(ops, 40U,
                 (out_res->rear_found ? UINT32_C(0x10000) : 0U) |
                 static_cast<uint32_t>(out_res->front_chip_id));
    const int auditRc = tb376fc_cam_force_shutdown_and_audit(ops, rails, &out_res->shutdown);
    if (status == TB376FC_CAM_OK) {
        if (auditRc != TB376FC_CAM_OK) {
            status = auditRc;
        } else if (!out_res->rear_found || !out_res->front_found) {
            status = TB376FC_CAM_ERR_ID_MISMATCH;
        }
    }
    if (status == TB376FC_CAM_ERR_WATCHDOG) {
        out_res->watchdog_tripped = true;
    } else if (status == TB376FC_CAM_ERR_THERMAL) {
        out_res->thermal_tripped = true;
    }
    out_res->status = status;
    return status;
}


/* ============================================================================
 * Phase 2A: Dynamic NS APPS_SMMU Discovery (3-Level 4K LPAE) + TPG13 RDI DMA
 * ============================================================================ */

static int smmuDiscoverAndBindImpl(
    const Tb376fcCamHwOps *ops,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint32_t iova_base,
    uint64_t dma_buf_pa,
    const uint64_t *page_pas,
    size_t num_pages_in,
    Tb376fcCamSmmuBinding *out_bind) {
    if (!ops || !pt_pool_va || !out_bind || num_pages_in == 0U) {
        return TB376FC_CAM_ERR_ARG;
    }
    tb376fc_cam_zero_volatile(out_bind, sizeof(*out_bind));
    out_bind->smr_slot = -1;
    out_bind->cb_index = -1;

    /* Strict 4K alignment, 32-bit IOVA non-wrap, and forbidden-PA checks */
    if ((pt_pool_pa & 0xfffULL) != 0ULL ||
        (!page_pas && (dma_buf_pa & 0xfffULL) != 0ULL) ||
        (iova_base & 0xfffU) != 0U ||
        pt_pool_bytes < (3U * 4096U)) {
        return TB376FC_CAM_ERR_ARG;
    }
    const uint64_t alignedBytes = static_cast<uint64_t>(num_pages_in) * 4096ULL;
    if (static_cast<uint64_t>(iova_base) + alignedBytes > UINT64_C(0x100000000)) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (tb376fc_cam_is_forbidden_pa(pt_pool_pa, static_cast<uint64_t>(pt_pool_bytes))) {
        return TB376FC_CAM_ERR_FORBIDDEN_PA;
    }
    if (page_pas != nullptr) {
        for (size_t p = 0U; p < num_pages_in; ++p) {
            if ((page_pas[p] & 0xfffULL) != 0ULL) {
                return TB376FC_CAM_ERR_ARG;
            }
            if (tb376fc_cam_is_forbidden_pa(page_pas[p], 4096ULL)) {
                return TB376FC_CAM_ERR_FORBIDDEN_PA;
            }
        }
    } else if (tb376fc_cam_is_forbidden_pa(dma_buf_pa, alignedBytes)) {
        return TB376FC_CAM_ERR_FORBIDDEN_PA;
    }

    uint32_t scr0 = 0U, idr0 = 0U, idr1 = 0U, idr2 = 0U, sgfsr = 0U;
    if (safeRead32(ops, TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_sCR0, &scr0) != TB376FC_CAM_OK ||
        safeRead32(ops, TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_IDR0, &idr0) != TB376FC_CAM_OK ||
        safeRead32(ops, TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_IDR1, &idr1) != TB376FC_CAM_OK ||
        safeRead32(ops, TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_IDR2, &idr2) != TB376FC_CAM_OK ||
        safeRead32(ops, TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_sGFSR, &sgfsr) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_SMMU;
    }

    const uint32_t numCb       = idr1 & 0xffU;
    const uint32_t numS2Cb     = (idr1 >> 16) & 0xffU;
    const uint32_t numSmrg     = idr0 & 0xffU;
    const uint32_t exids       = (idr0 >> 8) & 1U;
    const uint32_t useExids    = (exids != 0U && (scr0 & (1U << 3)) != 0U) ? 1U : 0U;
    const uint32_t sms         = (idr0 >> 27) & 1U;
    const uint32_t pageShift   = ((idr1 & (1U << 31)) != 0U) ? 16U : 12U;
    const uint64_t pageSize    = 1ULL << pageShift;
    const uint32_t globalPages = 1U << (((idr1 >> 28) & 0x7U) + 1U);
    const uint64_t totalBytes  = (static_cast<uint64_t>(globalPages) + static_cast<uint64_t>(numCb)) * pageSize;

    const uint32_t iasBits = smmuDecodeAddrBits(idr2 & 0xfU);
    const uint32_t oasBits = smmuDecodeAddrBits((idr2 >> 4) & 0xfU);
    const uint32_t ubsBits = smmuDecodeAddrBits((idr2 >> 8) & 0xfU);

    const bool boundsOk =
        (numCb > 0U) && (numCb <= 255U) && (numS2Cb <= numCb) && (numSmrg > 0U) &&
        (static_cast<uint64_t>(TB376FC_CAM_SMMU_GR0_S2CR_BASE) + (4ULL * numSmrg) <= TB376FC_CAM_APPS_SMMU_SIZE) &&
        (pageSize + static_cast<uint64_t>(TB376FC_CAM_SMMU_GR1_CBA2R_BASE) + (4ULL * numCb) <=
         static_cast<uint64_t>(globalPages) * pageSize) &&
        (totalBytes <= TB376FC_CAM_APPS_SMMU_SIZE);

    if (!boundsOk || sms == 0U || sgfsr != 0U || iasBits < 36U || oasBits < 36U || ubsBits < 36U) {
        return TB376FC_CAM_ERR_SMMU;
    }

    uint8_t bankRefCount[256];
    tb376fc_cam_zero_volatile(bankRefCount, sizeof(bankRefCount));

    int32_t faultFreeSlot = -1;
    int32_t zeroFreeSlot  = -1;
    int32_t matchedSlot   = -1;
    uint32_t matchedCount = 0U;
    bool maskedOrShared   = false;

    for (uint32_t i = 0U; i < numSmrg; ++i) {
        uint32_t smr = 0U;
        uint32_t s2cr = 0U;
        if (safeRead32(ops, TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_SMR_BASE + (4ULL * i), &smr) != TB376FC_CAM_OK ||
            safeRead32(ops, TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_S2CR_BASE + (4ULL * i), &s2cr) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_SMMU;
        }
        const bool valid       = (useExids != 0U) ? ((s2cr & (1U << 10)) != 0U) : ((smr & (1U << 31)) != 0U);
        const uint32_t mask    = (useExids != 0U) ? ((smr >> 16) & 0xffffU) : ((smr >> 16) & 0x7fffU);
        const uint32_t id      = (useExids != 0U) ? (smr & 0xffffU) : (smr & 0x7fffU);
        const uint32_t s2Type  = (s2cr >> 16) & 0x3U;

        if (valid) {
            const uint32_t cbndx = s2cr & 0xffU;
            if (s2Type == 0U && cbndx < numCb && bankRefCount[cbndx] < 255U) {
                bankRefCount[cbndx] += 1U;
            }
            if (((TB376FC_CAM_SMMU_SID_IFE ^ id) & ~mask) == 0U) {
                if (matchedCount == 0U) {
                    matchedSlot = static_cast<int32_t>(i);
                }
                matchedCount += 1U;
                if (mask != TB376FC_CAM_SMMU_SID_MASK || id != TB376FC_CAM_SMMU_SID_IFE) {
                    maskedOrShared = true;
                }
            }
        } else if (i != 0U) {
            /* Never touch slot 0 (UFS SID 0x60) */
            if (s2Type == 2U && faultFreeSlot < 0) {
                faultFreeSlot = static_cast<int32_t>(i);
            } else if (s2cr == 0U && zeroFreeSlot < 0) {
                zeroFreeSlot = static_cast<int32_t>(i);
            }
        }
    }

    if (matchedCount > 1U || maskedOrShared || matchedSlot == 0) {
        return TB376FC_CAM_ERR_SMMU;
    }
    const bool reusedSmr = (matchedCount == 1U);
    const int32_t chosenSlot = reusedSmr ? matchedSlot : ((faultFreeSlot >= 0) ? faultFreeSlot : zeroFreeSlot);
    if (chosenSlot <= 0) {
        return TB376FC_CAM_ERR_SMMU;
    }

    /* Dynamically discover an unoccupied NS CB, strictly excluding {0,2,3,10,11,12,13,82},
     * with RO CBAR / CBA2R / CB_SCTLR / CB_FSR accessibility verification! */
    const uint64_t gr1Base = TB376FC_CAM_APPS_SMMU_BASE + pageSize;
    int32_t chosenBank = -1;
    uint32_t origCbar  = 0U;
    uint32_t b = numCb;
    while (b > numS2Cb) {
        --b;
        if (tb376fc_cam_smmu_is_excluded_cb(b, numS2Cb, numCb) || bankRefCount[b] != 0U) {
            continue;
        }
        const uint64_t cbBase = TB376FC_CAM_APPS_SMMU_BASE + ((static_cast<uint64_t>(globalPages) + b) * pageSize);
        uint32_t cbar = 0U, cba2r = 0U, sctlr = 0U, cbfsr = 0U;
        if (safeRead32(ops, gr1Base + TB376FC_CAM_SMMU_GR1_CBAR_BASE + (4ULL * b), &cbar) != TB376FC_CAM_OK ||
            safeRead32(ops, gr1Base + TB376FC_CAM_SMMU_GR1_CBA2R_BASE + (4ULL * b), &cba2r) != TB376FC_CAM_OK ||
            safeRead32(ops, cbBase + TB376FC_CAM_SMMU_CB_SCTLR, &sctlr) != TB376FC_CAM_OK ||
            safeRead32(ops, cbBase + TB376FC_CAM_SMMU_CB_FSR, &cbfsr) != TB376FC_CAM_OK) {
            continue;
        }
        if (cbar == 0xffffffffU || (sctlr & 1U) != 0U ||
            (cbfsr & TB376FC_CAM_SMMU_CB_FSR_FAULT_MASK) != 0U) {
            continue;
        }
        chosenBank = static_cast<int32_t>(b);
        origCbar   = cbar;
        break;
    }
    if (chosenBank < 0) {
        return TB376FC_CAM_ERR_SMMU;
    }

    /* Build 3-level 4K LPAE Stage-1 page tables (T0SZ=32: L1[0..3] -> L2[0..511] -> L3[0..511]) */
    const uint32_t maxPtPages = static_cast<uint32_t>(pt_pool_bytes / 4096U);
    tb376fc_cam_zero_volatile(pt_pool_va, pt_pool_bytes);

    uint8_t *ptBytes = static_cast<uint8_t *>(pt_pool_va);
    uint64_t *l1Tab  = reinterpret_cast<uint64_t *>(ptBytes);
    uint32_t nextPtPage = 1U;

    const uint64_t numPages = static_cast<uint64_t>(num_pages_in);
    for (uint64_t p = 0ULL; p < numPages; ++p) {
        const uint64_t curIova = static_cast<uint64_t>(iova_base) + (p * 4096ULL);
        const uint64_t curPa   = (page_pas != nullptr) ? page_pas[p] : (dma_buf_pa + (p * 4096ULL));
        const uint32_t l1Idx   = static_cast<uint32_t>((curIova >> 30) & 0x3ULL);
        const uint32_t l2Idx   = static_cast<uint32_t>((curIova >> 21) & 0x1ffULL);
        const uint32_t l3Idx   = static_cast<uint32_t>((curIova >> 12) & 0x1ffULL);

        uint64_t l2Pa = l1Tab[l1Idx] & UINT64_C(0x0000fffffffff000);
        uint64_t *l2Tab = nullptr;
        if ((l1Tab[l1Idx] & 0x3ULL) == 0ULL) {
            if (nextPtPage >= maxPtPages) {
                return TB376FC_CAM_ERR_NOMEM;
            }
            l2Pa = pt_pool_pa + (static_cast<uint64_t>(nextPtPage) * 4096ULL);
            l2Tab = reinterpret_cast<uint64_t *>(ptBytes + (static_cast<size_t>(nextPtPage) * 4096U));
            l1Tab[l1Idx] = l2Pa | TB376FC_CAM_LPAE_TABLE_DESC;
            nextPtPage += 1U;
        } else {
            const size_t l2Off = static_cast<size_t>(l2Pa - pt_pool_pa);
            l2Tab = reinterpret_cast<uint64_t *>(ptBytes + l2Off);
        }

        uint64_t l3Pa = l2Tab[l2Idx] & UINT64_C(0x0000fffffffff000);
        uint64_t *l3Tab = nullptr;
        if ((l2Tab[l2Idx] & 0x3ULL) == 0ULL) {
            if (nextPtPage >= maxPtPages) {
                return TB376FC_CAM_ERR_NOMEM;
            }
            l3Pa = pt_pool_pa + (static_cast<uint64_t>(nextPtPage) * 4096ULL);
            l3Tab = reinterpret_cast<uint64_t *>(ptBytes + (static_cast<size_t>(nextPtPage) * 4096U));
            l2Tab[l2Idx] = l3Pa | TB376FC_CAM_LPAE_TABLE_DESC;
            nextPtPage += 1U;
        } else {
            const size_t l3Off = static_cast<size_t>(l3Pa - pt_pool_pa);
            l3Tab = reinterpret_cast<uint64_t *>(ptBytes + l3Off);
        }

        l3Tab[l3Idx] = (curPa & UINT64_C(0x0000fffffffff000)) | TB376FC_CAM_LPAE_PAGE_DESC;
    }

    if (ops->cache_clean) {
        ops->cache_clean(ops->ctx, pt_pool_va, static_cast<size_t>(nextPtPage) * 4096U);
    }
    doBarrier(ops);

    const uint32_t uBank  = static_cast<uint32_t>(chosenBank);
    const uint32_t uSlot  = static_cast<uint32_t>(chosenSlot);
    const uint64_t cbBase = TB376FC_CAM_APPS_SMMU_BASE + ((static_cast<uint64_t>(globalPages) + uBank) * pageSize);

    if (reusedSmr && smmuClearSmrSlot(ops, uSlot, useExids) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_SMMU;
    }

    const uint32_t cbarTarget =
        ((origCbar & TB376FC_CAM_SMMU_CBAR_TYPE_MASK) == TB376FC_CAM_SMMU_CBAR_TYPE_S1)
            ? origCbar
            : TB376FC_CAM_SMMU_CBAR_MEMATTR_NORMAL;
    const uint32_t ttbrLo = static_cast<uint32_t>(pt_pool_pa & 0xffffffffULL);
    const uint32_t ttbrHi = static_cast<uint32_t>((pt_pool_pa >> 32) & 0xffffULL);

    if (safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_SCTLR, 0U) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_SMMU;
    }
    doBarrier(ops);

    if (safeWrite32(ops, gr1Base + TB376FC_CAM_SMMU_GR1_CBA2R_BASE + (4ULL * uBank), TB376FC_CAM_SMMU_CBA2R_VA64) != TB376FC_CAM_OK ||
        safeWrite32(ops, gr1Base + TB376FC_CAM_SMMU_GR1_CBAR_BASE + (4ULL * uBank), cbarTarget) != TB376FC_CAM_OK ||
        safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_TTBR0_LO, ttbrLo) != TB376FC_CAM_OK ||
        safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_TTBR0_HI, ttbrHi) != TB376FC_CAM_OK ||
        safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_TCR, TB376FC_CAM_SMMU_TCR_32BIT_4K) != TB376FC_CAM_OK ||
        safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_TCR2, TB376FC_CAM_SMMU_TCR2_36BIT_PA) != TB376FC_CAM_OK ||
        safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_MAIR0, TB376FC_CAM_SMMU_MAIR0_VAL) != TB376FC_CAM_OK ||
        safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_MAIR1, 0U) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_SMMU;
    }
    /* Match stock SM8735P running.dts qcom,actlr=<0x1c00 0x00 0x01> dma-coherent hint (best-effort RMW) */
    uint32_t curActlr = 0U;
    if (safeRead32(ops, cbBase + TB376FC_CAM_SMMU_CB_ACTLR, &curActlr) == TB376FC_CAM_OK) {
        (void)safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_ACTLR, curActlr | TB376FC_CAM_SMMU_CB_ACTLR_COH_BIT);
    }
    doBarrier(ops);

    if (smmuTlbInvalidateAndSync(ops, cbBase) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_SMMU;
    }
    if (safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_FSR, 0xffffffffU) != TB376FC_CAM_OK ||
        safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_SCTLR, TB376FC_CAM_SMMU_SCTLR_ENABLE) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_SMMU;
    }
    doBarrier(ops);

    if (smmuProgramSmrSlot(ops, uSlot, TB376FC_CAM_SMMU_SID_IFE, uBank, useExids) != TB376FC_CAM_OK) {
        (void)safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_SCTLR, 0U);
        return TB376FC_CAM_ERR_SMMU;
    }

    uint32_t postFsr = 0U;
    uint32_t postSgfsr = 0U;
    (void)safeRead32(ops, cbBase + TB376FC_CAM_SMMU_CB_FSR, &postFsr);
    (void)safeRead32(ops, TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_sGFSR, &postSgfsr);

    out_bind->valid        = true;
    out_bind->num_cb       = numCb;
    out_bind->num_s2_cb    = numS2Cb;
    out_bind->num_smrg     = numSmrg;
    out_bind->use_exids    = useExids;
    out_bind->global_pages = globalPages;
    out_bind->page_size    = pageSize;
    out_bind->smr_slot     = chosenSlot;
    out_bind->cb_index     = chosenBank;
    out_bind->orig_cbar    = origCbar;
    out_bind->cb_fsr       = postFsr;
    out_bind->sgfsr        = postSgfsr;

    if ((postFsr & TB376FC_CAM_SMMU_CB_FSR_FAULT_MASK) != 0U || postSgfsr != 0U) {
        (void)tb376fc_cam_smmu_unbind(ops, out_bind);
        return TB376FC_CAM_ERR_SMMU;
    }
    return TB376FC_CAM_OK;
}

extern "C" int tb376fc_cam_smmu_discover_and_bind(
    const Tb376fcCamHwOps *ops,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint32_t iova_base,
    uint64_t dma_buf_pa,
    size_t dma_buf_bytes,
    Tb376fcCamSmmuBinding *out_bind) {
    if (dma_buf_bytes == 0U) {
        return TB376FC_CAM_ERR_ARG;
    }
    const size_t numPages = static_cast<size_t>((static_cast<uint64_t>(dma_buf_bytes) + 0xfffULL) >> 12);
    return smmuDiscoverAndBindImpl(
        ops, pt_pool_va, pt_pool_pa, pt_pool_bytes,
        iova_base, dma_buf_pa, nullptr, numPages, out_bind);
}

extern "C" int tb376fc_cam_smmu_discover_and_bind_pages(
    const Tb376fcCamHwOps *ops,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint32_t iova_base,
    const uint64_t *page_pas,
    size_t num_pages,
    Tb376fcCamSmmuBinding *out_bind) {
    if (!page_pas || num_pages == 0U) {
        return TB376FC_CAM_ERR_ARG;
    }
    return smmuDiscoverAndBindImpl(
        ops, pt_pool_va, pt_pool_pa, pt_pool_bytes,
        iova_base, 0ULL, page_pas, num_pages, out_bind);
}

extern "C" int tb376fc_cam_smmu_unbind(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamSmmuBinding *bind) {
    if (!ops || !bind) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (!bind->valid || bind->smr_slot <= 0 || bind->cb_index < 0) {
        bind->valid = false;
        return TB376FC_CAM_OK;
    }
    const uint32_t uBank  = static_cast<uint32_t>(bind->cb_index);
    const uint32_t uSlot  = static_cast<uint32_t>(bind->smr_slot);
    const uint64_t gr1Base = TB376FC_CAM_APPS_SMMU_BASE + bind->page_size;
    const uint64_t cbBase  = TB376FC_CAM_APPS_SMMU_BASE +
                             ((static_cast<uint64_t>(bind->global_pages) + uBank) * bind->page_size);

    /* Read final CB_FSR / sGFSR before disabling */
    (void)safeRead32(ops, cbBase + TB376FC_CAM_SMMU_CB_FSR, &bind->cb_fsr);
    (void)safeRead32(ops, TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_sGFSR, &bind->sgfsr);

    (void)smmuClearSmrSlot(ops, uSlot, bind->use_exids);
    (void)safeWrite32(ops, cbBase + TB376FC_CAM_SMMU_CB_SCTLR, 0U);
    doBarrier(ops);
    (void)smmuTlbInvalidateAndSync(ops, cbBase);
    /* QSMMU-500 Iron Law (proven SM8735P Rev5): NEVER write CBAR.TYPE=0 (Stage-2)
     * from NS-EL1, which traps to TZ/Hyp and resets SoC! Only restore if orig_cbar was S1. */
    if ((bind->orig_cbar & TB376FC_CAM_SMMU_CBAR_TYPE_MASK) == TB376FC_CAM_SMMU_CBAR_TYPE_S1) {
        (void)safeWrite32(ops, gr1Base + TB376FC_CAM_SMMU_GR1_CBAR_BASE + (4ULL * uBank), bind->orig_cbar);
        doBarrier(ops);
    }

    bind->valid = false;
    return TB376FC_CAM_OK;
}

extern "C" void tb376fc_cam_compute_frame_stats(
    const uint8_t *buf,
    size_t len,
    Tb376fcCamFrameStats *out_stats) {
    if (!out_stats) {
        return;
    }
    tb376fc_cam_zero_volatile(out_stats, sizeof(*out_stats));
    if (!buf || len == 0U) {
        return;
    }
    uint32_t crc = 0xffffffffU;
    uint32_t nonzero = 0U;
    uint32_t hist[8];
    tb376fc_cam_zero_volatile(hist, sizeof(hist));

    for (size_t i = 0U; i < len; ++i) {
        const uint8_t b = buf[i];
        if (b != 0U) {
            nonzero += 1U;
        }
        hist[b >> 5] += 1U;
        crc ^= static_cast<uint32_t>(b);
        for (uint32_t bit = 0U; bit < 8U; ++bit) {
            const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1U)));
            crc = (crc >> 1) ^ (UINT32_C(0xedb88320) & mask);
        }
    }

    out_stats->crc32         = crc ^ 0xffffffffU;
    out_stats->nonzero_bytes = nonzero;
    out_stats->total_bytes   = static_cast<uint32_t>(len);
    for (uint32_t i = 0U; i < 8U; ++i) {
        out_stats->hist8[i] = hist[i];
    }
}

extern "C" int tb376fc_cam_run_phase2a_tpg(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint8_t *dma_buf_va,
    uint64_t dma_buf_pa,
    size_t dma_buf_bytes,
    Tb376fcCamPhase2AResult *out_res) {
    if (!ops || !rails || !pt_pool_va || !dma_buf_va || !out_res ||
        dma_buf_bytes < TB376FC_CAM_TPG_FRAME_BYTES) {
        return TB376FC_CAM_ERR_ARG;
    }
    tb376fc_cam_zero_volatile(out_res, sizeof(*out_res));
    gCamFailStep = 0U;
    gCamFailReg  = 0U;
    out_res->smmu.smr_slot = -1;
    out_res->smmu.cb_index = -1;
    rails->flash_current_ma = TB376FC_CAM_FLASH_LOCKED_MA;

    if (tb376fc_cam_is_forbidden_pa(pt_pool_pa, static_cast<uint64_t>(pt_pool_bytes)) ||
        tb376fc_cam_is_forbidden_pa(dma_buf_pa, static_cast<uint64_t>(dma_buf_bytes))) {
        out_res->status = TB376FC_CAM_ERR_FORBIDDEN_PA;
        return TB376FC_CAM_ERR_FORBIDDEN_PA;
    }

    const uint64_t startNs = doNowNs(ops);
    int status = checkPhaseGuard(
        ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);

    /* Zero DMA target buffer cleanly (0 libc builtins) & clean to PoC */
    if (status == TB376FC_CAM_OK) {
        tb376fc_cam_zero_volatile(dma_buf_va, TB376FC_CAM_TPG_FRAME_BYTES);
        if (ops->cache_clean) {
            ops->cache_clean(ops->ctx, dma_buf_va, TB376FC_CAM_TPG_FRAME_BYTES);
        }
        doBarrier(ops);
    }

    /* Bring up clocks, GDSC, CRM votes, and dynamic NS SMMU CB */
    bool gdscEnabled = false;
    bool ifeClocksEnabled = false;
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 1U, 0U);
        status = voteActiveMmcxCorner(ops, rails);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableGccCameraBridge(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableCamCcProbeKeepAlive(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableTitanTopGdsc(ops);
        if (status == TB376FC_CAM_OK) {
            gdscEnabled = true;
        }
    }
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 2U, 0U);
        status = enableCamCcCommonClocks(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enablePhase2AClocks(ops);
        if (status == TB376FC_CAM_OK) {
            ifeClocksEnabled = true;
        }
    }
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 3U, 0U);
        status = tb376fc_cam_smmu_discover_and_bind(
            ops,
            pt_pool_va, pt_pool_pa, pt_pool_bytes,
            TB376FC_CAM_SMMU_IOVA_BASE, dma_buf_pa, dma_buf_bytes,
            &out_res->smmu);
    }

    if (status == TB376FC_CAM_OK) {
        status = checkPhaseGuard(
            ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
    }

    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 4U, static_cast<uint32_t>(out_res->smmu.cb_index));
        /* Read HW versions (Titan 975 routes TPG0 via CSID CSI2_RX_CFG0[30:27], not CPAS_TPG_MUX_SEL) */
        (void)safeRead32(ops, TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_HW_VERSION, &out_res->tpg_hw_ver);
        (void)safeRead32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_HW_VERSION, &out_res->csid_hw_ver);
        (void)safeRead32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_HW_VERSION, &out_res->vfe_hw_ver);
    }

    /* Reset & configure CSID-Lite0 -> IFE-Lite0 Bus-WR WM0 */
    if (status == TB376FC_CAM_OK) {
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        if (safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_MASK, 0x1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0xffffffffU) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_RST_CFG, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_RST_STROBES, 1U) != TB376FC_CAM_OK) {
            status = TB376FC_CAM_ERR_MMIO;
        } else {
            doBarrier(ops);
            (void)pollMaskEq(ops, b + TB376FC_CAM_CSID_TOP_IRQ_STATUS, 0x1U, 0x1U, kPollLimitShort, 5U);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U);

            /* Unmask CSID RX, RDI0, and BUF_DONE IRQs (VFE-Lite0 WM0 comp_grp BUF_DONE routes to CSID +0x008c!) */
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_CLEAR, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_MASK, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_MASK, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_MASK, 0xffffffffU);

            /* Verified camera.ko Titan 975 CSID-Lite0 (cam_ife_csid_ver2_start @ 0x91728..0x91b2c):
             *   - Write RDI0_CFG0 WITHOUT PATH_EN first, SKIP RDI0_CFG1 (+0x0510, flag 0x2f8 bit 5 set),
             *     then enable BIT(31) PATH_EN in RDI0_CFG0, then write RDI0_TIMESTAMP_CFG = 0x9. */
            const uint32_t rxCfg0      = TB376FC_CAM_CSID_RX_CFG0_TPG0_4L; /* 0x18032103 */
            const uint32_t rxCfg1      = TB376FC_CAM_CSID_RX_CFG1_ECC_EN;  /* 0x00000041 */
            const uint32_t rdiCfg0Base = (TB376FC_CAM_MIPI_DT_RAW10 << 16) | (0U << 22) |
                                         (0xfU << 12) | (0x2U << 8) | (1U << 6); /* 0x002bf240 */
            const uint32_t rdiCfg0En   = TB376FC_CAM_CSID_RDI0_CFG0_PATH_EN | rdiCfg0Base; /* 0x802bf240 */
            if (safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG0, rxCfg0) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG1, rxCfg1) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0Base) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0En) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_TIMESTAMP_CFG, 0x9U) != TB376FC_CAM_OK) {
                status = TB376FC_CAM_ERR_MMIO;
            }
        }
    }

    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 5U, out_res->vfe_hw_ver);
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        /* Verified vfe_lite98x_bus_hw_info + running.dts expanded_memory:
         *   WM0_IMAGE_ADDR (0x1704) = IOVA >> 8, WM0_ADDR_LSB (0x1770) = IOVA & 0xff,
         *   WM0_FRAME_INCR (0x1708) = FRAME_BYTES >> 8, WM0_IMAGE_CFG_0 = (H<<16)|width_words,
         *   WM0_IRQ_SUBS_PER/PAT = 0x1730/0x1734, MMU_PREFETCH = 0x1760/0x1764, SYS_CACHE = 0x177c. */
        const uint32_t imgCfg0   = (TB376FC_CAM_TPG_HEIGHT_PX << 16) | TB376FC_CAM_TPG_WM0_WIDTH_WORDS; /* 0x01e00032 */
        const uint32_t wm0AddrHi = TB376FC_CAM_SMMU_IOVA_BASE >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;        /* 0x00100000 */
        const uint32_t wm0AddrLo = TB376FC_CAM_SMMU_IOVA_BASE & UINT32_C(0xff);                         /* 0x00000000 */
        const uint32_t wm0Incr   = TB376FC_CAM_TPG_FRAME_BYTES >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;       /* 0x000005dc */
        if (safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, 0xffffffffU) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CMD, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_MASK_0, 0xffffffffU) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_ADDR, wm0AddrHi) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_LSB, wm0AddrLo) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_FRAME_INCR, wm0Incr) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0, imgCfg0) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_1, 0U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2, TB376FC_CAM_TPG_STRIDE_BYTES) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_PACKER_CFG, 0U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PER, 0U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PAT, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_CFG, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_MAX, 0xffffffffU) != TB376FC_CAM_OK) {
            status = TB376FC_CAM_ERR_MMIO;
        }
        if (status == TB376FC_CAM_OK &&
            (safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_CFG, 1U) != TB376FC_CAM_OK ||
             safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_SYS_CACHE_CFG, TB376FC_CAM_VFE_WM0_SYS_CACHE_VAL) != TB376FC_CAM_OK ||
             safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CTRL, 1U) != TB376FC_CAM_OK ||
             safeWrite32(ops, b + TB376FC_CAM_CSID_REG_UPDATE_CMD, TB376FC_CAM_CSID_RDI0_RUP_AUP_MASK) != TB376FC_CAM_OK)) {
            status = TB376FC_CAM_ERR_MMIO;
        }
        doBarrier(ops);
    }

    /* Configure & start CAM_TPG13 (tpg104: 640x480 MIPI RAW10 DT=0x2B color-bars, exact two-strobe start) */
    bool dmaDone = false;
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 6U, out_res->tpg_hw_ver);
        const uint64_t t = TB376FC_CAM_TPG13_BASE;
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        const uint32_t dt0Cfg0 = (TB376FC_CAM_TPG_WIDTH_PX << 16) | TB376FC_CAM_TPG_HEIGHT_PX;
        const uint32_t dt0Cfg1 = TB376FC_CAM_MIPI_DT_RAW10;
        const uint32_t dt0Cfg2 = TB376FC_CAM_TPG_DT0_CFG2_RAW10_CBAR; /* (2<<28)|8 = 0x20000008 (RAW10) */
        const uint32_t tpgCtrl = (UINT32_C(0xa) << 16) | (3U << 4);   /* 1 VC, 4 lanes D-PHY */
        /* Exact tpg_hw_v_1_4_reset + configure_vc (10-bit LUT0..2, VC0_COLOR_BARS_CFG=0x55010000) +
         * configure_dt_v3 + configure_global_configs TWO-STROBE TOP_CLEAR handshake (0x16b60c..0x16b6b4):
         *   TOP_CLEAR=0x10 -> TOP_CLEAR=0x00 -> poll TOP_IRQ_STATUS BIT(1) (RUP/DONE) -> clear -> TOP_CLEAR=0x10 */
        if (safeWrite32(ops, t + TB376FC_CAM_TPG_CTRL, 0U) != TB376FC_CAM_OK ||
            safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_MASK, 0U) != TB376FC_CAM_OK ||
            safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_CLEAR, 0x3U) != TB376FC_CAM_OK ||
            safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_CMD, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_CLEAR, 1U) != TB376FC_CAM_OK) {
            status = TB376FC_CAM_ERR_MMIO;
        }
        if (status == TB376FC_CAM_OK) {
            doBarrier(ops);
            (void)pollMaskEq(ops, t + TB376FC_CAM_TPG_TOP_IRQ_STATUS, 0x1U, 0x1U, 100U, 5U);
            (void)safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_CLEAR, 0x3U);
            (void)safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_CMD, 1U);
            if (safeWrite32(ops, t + TB376FC_CAM_TPG_COLOR_BAR_CFG0, UINT32_C(0x05400540)) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_COLOR_BAR_CFG1, UINT32_C(0x0a950540)) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_COLOR_BAR_CFG2, UINT32_C(0x0a950a95)) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_COLOR_BARS_CFG, TB376FC_CAM_TPG_VC0_CBAR_10BIT) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_HBI_CFG, 0x100U) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_VBI_CFG, 0x100U) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_THROTTLE, 0U) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_LFSR_SEED, UINT32_C(0x12345678)) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_CFG0, 0U) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_DT0_CFG0, dt0Cfg0) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_DT0_CFG1, dt0Cfg1) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_DT0_CFG2, dt0Cfg2) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_MASK, 0x3U) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_CTRL, tpgCtrl) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_CLEAR, TB376FC_CAM_TPG_TOP_CLEAR_EN_BIT) != TB376FC_CAM_OK) {
                status = TB376FC_CAM_ERR_MMIO;
            }
        }
        if (status == TB376FC_CAM_OK) {
            doBarrier(ops);
            if (safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_CLEAR, 0U) != TB376FC_CAM_OK) {
                status = TB376FC_CAM_ERR_MMIO;
            } else {
                doBarrier(ops);
                (void)pollMaskEq(ops, t + TB376FC_CAM_TPG_TOP_IRQ_STATUS,
                                 TB376FC_CAM_TPG_IRQ_DONE_BIT, TB376FC_CAM_TPG_IRQ_DONE_BIT,
                                 2000U, 5U);
                (void)safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_CLEAR, 0x3U);
                (void)safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_CMD, 1U);
                doBarrier(ops);
                if (safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_CLEAR,
                                TB376FC_CAM_TPG_TOP_CLEAR_EN_BIT) != TB376FC_CAM_OK) {
                    status = TB376FC_CAM_ERR_MMIO;
                }
            }
        }
        doBarrier(ops);

        if (status == TB376FC_CAM_OK) {
            doCheckpoint(ops, 7U, 0U);
            for (uint32_t i = 0U; i < kPollLimitDma; ++i) {
                if ((i & 0xfU) == 0U) {
                    const int grc = checkPhaseGuard(
                        ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
                    if (grc != TB376FC_CAM_OK) {
                        status = grc;
                        break;
                    }
                } else {
                    const int wrc = checkWatchdogAndSleep(ops, startNs);
                    if (wrc != TB376FC_CAM_OK) {
                        if (wrc == TB376FC_CAM_ERR_WATCHDOG) {
                            out_res->watchdog_tripped = true;
                        }
                        status = wrc;
                        break;
                    }
                }
                uint32_t bdSt = 0U, busSt0 = 0U;
                if (safeRead32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS, &bdSt) != TB376FC_CAM_OK ||
                    safeRead32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0, &busSt0) != TB376FC_CAM_OK) {
                    status = TB376FC_CAM_ERR_MMIO;
                    break;
                }
                if ((bdSt & TB376FC_CAM_CSID_WM0_BUF_DONE_MASK) != 0U) {
                    out_res->csid_buf_done_irq = bdSt;
                    out_res->vfe_bus_irq0      = busSt0;
                    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, bdSt);
                    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U);
                    if (busSt0 != 0U) {
                        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, busSt0);
                        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CMD, 1U);
                    }
                    dmaDone = true;
                    break;
                }
                doMsleep(ops, 1U);
            }
            if (status == TB376FC_CAM_OK && !dmaDone) {
                status = TB376FC_CAM_ERR_DMA_TIMEOUT;
            }
        }
    }

    /* Snapshot TPG13 / CSID-Lite0 / VFE-Lite0 / WM0 diagnostics BEFORE stopping (ONLY when GDSC + IFE clocks ON!) */
    doCheckpoint(ops, 8U, dmaDone ? 1U : static_cast<uint32_t>(-status));
    if (gdscEnabled && ifeClocksEnabled) {
        const uint64_t t = TB376FC_CAM_TPG13_BASE;
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        (void)safeRead32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_STATUS, &out_res->tpg_irq_status);
        (void)safeRead32(ops, b + TB376FC_CAM_CSID_RX_IRQ_STATUS, &out_res->csid_rx_irq);
        (void)safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS, &out_res->csid_rdi0_irq);
        if (out_res->csid_buf_done_irq == 0U) {
            (void)safeRead32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS, &out_res->csid_buf_done_irq);
        }
        if (out_res->vfe_bus_irq0 == 0U) {
            (void)safeRead32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0, &out_res->vfe_bus_irq0);
        }
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_CFG, &out_res->wm0_cfg_rb);
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_ADDR, &out_res->wm0_addr_rb);
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0, &out_res->wm0_addr_status);
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS2, &out_res->wm0_fifo_cnt);
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3, &out_res->wm0_cur_addr);
        (void)safeRead32(ops, TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRM_COMMON_EN_OFF, &out_res->crm_en_rb);
        (void)safeRead32(ops, TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_CURR_OL_OFF, &out_res->crm_ol_rb);
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CPHY_RX_RCGR + 4ULL, &out_res->cphy_rcgr_rb);
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CAMNOC_RT_AXI_RCGR + 4ULL, &out_res->camnoc_rcgr_rb);

        (void)safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_CLEAR, 0U);
        (void)safeWrite32(ops, t + TB376FC_CAM_TPG_CTRL, 0U);
        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_CFG, 0U);
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CTRL, 0U);
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_CTRL, 0U);
        doBarrier(ops);
    }

    /* Unbind SMMU (captures final CB_FSR & sGFSR before clearing SMR/CB) */
    doCheckpoint(ops, 9U, 0U);
    if (out_res->smmu.valid) {
        (void)tb376fc_cam_smmu_unbind(ops, &out_res->smmu);
        out_res->smmu_fsr_clean =
            ((out_res->smmu.cb_fsr & TB376FC_CAM_SMMU_CB_FSR_FAULT_MASK) == 0U) &&
            (out_res->smmu.sgfsr == 0U);
    }

    /* Invalidate DMA buffer cache & compute deterministic CRC-32 + 8-bin histogram */
    if (dmaDone) {
        if (ops->cache_inval) {
            ops->cache_inval(ops->ctx, dma_buf_va, TB376FC_CAM_TPG_FRAME_BYTES);
        }
        doBarrier(ops);
        tb376fc_cam_compute_frame_stats(dma_buf_va, TB376FC_CAM_TPG_FRAME_BYTES, &out_res->frame);
    }

    /* MANDATORY: Full dedicated rail/clock/GDSC shutdown & audit */
    const int auditRc = tb376fc_cam_force_shutdown_and_audit(ops, rails, &out_res->shutdown);
    if (status == TB376FC_CAM_OK) {
        if (!out_res->smmu_fsr_clean) {
            status = TB376FC_CAM_ERR_SMMU;
        } else if (out_res->frame.nonzero_bytes == 0U) {
            status = TB376FC_CAM_ERR_DMA_TIMEOUT;
        } else if (auditRc != TB376FC_CAM_OK) {
            status = auditRc;
        }
    }
    out_res->status = status;
    return status;
}

/* ============================================================================
 * Phase 2B: Front Sunwin GC08A8 -> CSIPHY0 v2.2.1 -> CSID-Lite0 -> IFE-Lite0 RDI0
 * ============================================================================ */

extern "C" uint16_t tb376fc_cam_csiphy_calc_settle_cnt(uint64_t timer_clk_hz, uint64_t data_rate_bps) {
    /* Exact camera.ko cam_csiphy_get_settle_count (@0x173170) integer formula */
    if (timer_clk_hz == 0ULL || data_rate_bps == 0ULL) {
        return 0U;
    }
    const uint64_t tNs = (UINT64_C(6000000000) / data_rate_bps) + UINT64_C(85);
    const uint64_t prod = tNs * timer_clk_hz;
    if (prod < UINT64_C(11000000000)) {
        return 0U;
    }
    const uint64_t cnt = (prod / UINT64_C(1000000000)) - UINT64_C(10);
    return static_cast<uint16_t>((cnt > 0xffffULL) ? 0xffffULL : cnt);
}

static int cciWriteTableImpl(
    const Tb376fcCamHwOps *ops,
    uint32_t master,
    Tb376fcCamCciFreqMode freq_mode,
    uint8_t sid7,
    const Tb376fcCamReg8Pair *pairs,
    size_t count,
    uint64_t start_ns,
    bool ignore_abort,
    uint32_t poll_limit,
    uint32_t *out_written) {
    if (out_written) {
        *out_written = 0U;
    }
    if (!ops || master > 1U || sid7 == 0U || sid7 > 0x7fU || (count > 0U && !pairs)) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (count == 0U) {
        return TB376FC_CAM_OK;
    }
    if (!ignore_abort) {
        const int wrc = checkWatchdogAndSleep(ops, start_ns);
        if (wrc != TB376FC_CAM_OK) {
            return wrc;
        }
    }
    int rc = cciProgramMasterTiming(ops, master, freq_mode);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }

    const uint64_t b = TB376FC_CAM_CCI0_BASE;
    const uint32_t repDoneBit = (master == 0U)
        ? TB376FC_CAM_CCI_IRQ0_M0_Q0_REP_DONE
        : TB376FC_CAM_CCI_IRQ0_M1_Q0_REP_DONE;
    const uint32_t nackBit   = (master == 0U) ? TB376FC_CAM_CCI_IRQ1_M0_NACK     : TB376FC_CAM_CCI_IRQ1_M1_NACK;
    const uint32_t err1Mask  = (master == 0U) ? TB376FC_CAM_CCI_IRQ1_M0_ERR_MASK : TB376FC_CAM_CCI_IRQ1_M1_ERR_MASK;
    const uint32_t startBit  = 1U << (master << 1); /* M0 Q0 = BIT(0), M1 Q0 = BIT(2) */
    const uint64_t loadPa    = b + TB376FC_CAM_CCI_Q_LOAD_DATA(master, 0U);
    const uint64_t curCntPa  = b + TB376FC_CAM_CCI_Q_CUR_WORD_CNT(master, 0U);
    const uint64_t execCntPa = b + TB376FC_CAM_CCI_Q_EXEC_WORD_CNT(master, 0U);

    uint32_t written = 0U;
    uint32_t reportId = 1U;
    size_t idx = 0U;

    while (idx < count) {
        if (!ignore_abort) {
            const int wrc = checkWatchdogAndSleep(ops, start_ns);
            if (wrc != TB376FC_CAM_OK) {
                if (out_written) {
                    *out_written = written;
                }
                return wrc;
            }
        }
        const size_t rem = count - idx;
        const size_t batch = (rem > 16U) ? 16U : rem;

        /* Clear stale IRQ flags before queueing Q0 write batch */
        (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_0, TB376FC_CAM_CCI_IRQ_MASK_0_ALL);
        (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_1, TB376FC_CAM_CCI_IRQ_MASK_1_ALL);
        (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_GLOBAL_CLR, 1U);

        /* Exact camera.ko Q0 write batch: LOCK, SET_PARAM(sid7), N x WRITE(0x9,len=3), UNLOCK, REPORT_EN */
        if (safeWrite32(ops, loadPa, TB376FC_CAM_CCI_CMD_LOCK) != TB376FC_CAM_OK ||
            safeWrite32(ops, loadPa, TB376FC_CAM_CCI_CMD_SET_PARAM | (static_cast<uint32_t>(sid7) << 4)) != TB376FC_CAM_OK) {
            if (out_written) {
                *out_written = written;
            }
            return TB376FC_CAM_ERR_MMIO;
        }
        for (size_t k = 0U; k < batch; ++k) {
            const uint32_t regHi = static_cast<uint32_t>((pairs[idx + k].reg >> 8) & 0xffU);
            const uint32_t regLo = static_cast<uint32_t>(pairs[idx + k].reg & 0xffU);
            const uint32_t val8  = static_cast<uint32_t>(pairs[idx + k].val);
            const uint32_t wWord = TB376FC_CAM_CCI_CMD_WRITE |
                                   (3U << 4) |
                                   (regHi << 8) |
                                   (regLo << 16) |
                                   (val8 << 24);
            if (safeWrite32(ops, loadPa, wWord) != TB376FC_CAM_OK) {
                if (out_written) {
                    *out_written = written;
                }
                return TB376FC_CAM_ERR_MMIO;
            }
        }
        /* Exact camera.ko cam_cci_transfer_end (0x1601b0..0x1601c4): REPORT_EN BEFORE UNLOCK! */
        const uint32_t repWord = TB376FC_CAM_CCI_CMD_REPORT_EN | ((reportId & 0xfU) << 4);
        if (safeWrite32(ops, loadPa, repWord) != TB376FC_CAM_OK ||
            safeWrite32(ops, loadPa, TB376FC_CAM_CCI_CMD_UNLOCK) != TB376FC_CAM_OK) {
            if (out_written) {
                *out_written = written;
            }
            return TB376FC_CAM_ERR_MMIO;
        }
        doBarrier(ops);

        uint32_t curCnt = 0U;
        if (safeRead32(ops, curCntPa, &curCnt) != TB376FC_CAM_OK) {
            if (out_written) {
                *out_written = written;
            }
            return TB376FC_CAM_ERR_MMIO;
        }
        const uint32_t execCnt = (curCnt != 0U) ? curCnt : static_cast<uint32_t>(batch + 4U);
        if (safeWrite32(ops, execCntPa, execCnt) != TB376FC_CAM_OK) {
            if (out_written) {
                *out_written = written;
            }
            return TB376FC_CAM_ERR_MMIO;
        }
        doBarrier(ops);

        if (safeWrite32(ops, b + TB376FC_CAM_CCI_QUEUE_START, startBit) != TB376FC_CAM_OK) {
            if (out_written) {
                *out_written = written;
            }
            return TB376FC_CAM_ERR_MMIO;
        }
        doBarrier(ops);

        bool batchDone = false;
        const uint32_t maxPolls = (poll_limit > 0U) ? poll_limit : kPollLimitShort;
        for (uint32_t poll = 0U; poll < maxPolls; ++poll) {
            if (!ignore_abort) {
                const int wrc = checkWatchdogAndSleep(ops, start_ns);
                if (wrc != TB376FC_CAM_OK) {
                    cciResetMasterQuiet(ops, master);
                    if (out_written) {
                        *out_written = written;
                    }
                    return wrc;
                }
            }
            uint32_t st0 = 0U;
            uint32_t st1 = 0U;
            if (safeRead32(ops, b + TB376FC_CAM_CCI_IRQ_STATUS_0, &st0) != TB376FC_CAM_OK ||
                safeRead32(ops, b + TB376FC_CAM_CCI_IRQ_STATUS_1, &st1) != TB376FC_CAM_OK) {
                cciResetMasterQuiet(ops, master);
                if (out_written) {
                    *out_written = written;
                }
                return TB376FC_CAM_ERR_MMIO;
            }
            if ((st1 & (nackBit | err1Mask)) != 0U || (st0 & TB376FC_CAM_CCI_IRQ0_ERR_MASK) != 0U) {
                (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_0, st0);
                (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_1, st1);
                (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_GLOBAL_CLR, 1U);
                cciResetMasterQuiet(ops, master);
                if (out_written) {
                    *out_written = written;
                }
                return TB376FC_CAM_ERR_CCI_NACK;
            }
            if ((st0 & repDoneBit) != 0U) {
                (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_0, st0);
                (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_1, st1);
                (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_GLOBAL_CLR, 1U);
                batchDone = true;
                break;
            }
            doUdelay(ops, 50U);
        }
        if (!batchDone) {
            cciResetMasterQuiet(ops, master);
            if (out_written) {
                *out_written = written;
            }
            return TB376FC_CAM_ERR_CCI_TIMEOUT;
        }
        written += static_cast<uint32_t>(batch);
        reportId = (reportId + 1U) & 0xfU;
        if (reportId == 0U) {
            reportId = 1U;
        }
        idx += batch;
    }

    if (out_written) {
        *out_written = written;
    }
    return TB376FC_CAM_OK;
}

static int cciExecRawWriteBatch(
    const Tb376fcCamHwOps *ops,
    uint32_t master,
    Tb376fcCamCciFreqMode freq_mode,
    uint8_t sid7,
    const uint32_t *write_words,
    size_t count,
    uint64_t start_ns,
    bool ignore_abort,
    uint32_t poll_limit) {
    if (!ops || master > 1U || sid7 == 0U || sid7 > 0x7fU || count == 0U || count > 16U || !write_words) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (!ignore_abort) {
        const int wrc = checkWatchdogAndSleep(ops, start_ns);
        if (wrc != TB376FC_CAM_OK) {
            return wrc;
        }
    }
    const int trc = cciProgramMasterTiming(ops, master, freq_mode);
    if (trc != TB376FC_CAM_OK) {
        return trc;
    }

    const uint64_t b = TB376FC_CAM_CCI0_BASE;
    const uint32_t repDoneBit = (master == 0U)
        ? TB376FC_CAM_CCI_IRQ0_M0_Q0_REP_DONE
        : TB376FC_CAM_CCI_IRQ0_M1_Q0_REP_DONE;
    const uint32_t nackBit   = (master == 0U) ? TB376FC_CAM_CCI_IRQ1_M0_NACK     : TB376FC_CAM_CCI_IRQ1_M1_NACK;
    const uint32_t err1Mask  = (master == 0U) ? TB376FC_CAM_CCI_IRQ1_M0_ERR_MASK : TB376FC_CAM_CCI_IRQ1_M1_ERR_MASK;
    const uint32_t startBit  = 1U << (master << 1);
    const uint64_t loadPa    = b + TB376FC_CAM_CCI_Q_LOAD_DATA(master, 0U);
    const uint64_t curCntPa  = b + TB376FC_CAM_CCI_Q_CUR_WORD_CNT(master, 0U);
    const uint64_t execCntPa = b + TB376FC_CAM_CCI_Q_EXEC_WORD_CNT(master, 0U);

    (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_0, TB376FC_CAM_CCI_IRQ_MASK_0_ALL);
    (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_1, TB376FC_CAM_CCI_IRQ_MASK_1_ALL);
    (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_GLOBAL_CLR, 1U);

    if (safeWrite32(ops, loadPa, TB376FC_CAM_CCI_CMD_LOCK) != TB376FC_CAM_OK ||
        safeWrite32(ops, loadPa, TB376FC_CAM_CCI_CMD_SET_PARAM | (static_cast<uint32_t>(sid7) << 4)) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    for (size_t k = 0U; k < count; ++k) {
        if (safeWrite32(ops, loadPa, write_words[k]) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_MMIO;
        }
    }
    if (safeWrite32(ops, loadPa, TB376FC_CAM_CCI_CMD_REPORT_EN | (UINT32_C(1) << 4)) != TB376FC_CAM_OK ||
        safeWrite32(ops, loadPa, TB376FC_CAM_CCI_CMD_UNLOCK) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    doBarrier(ops);

    uint32_t curCnt = 0U;
    if (safeRead32(ops, curCntPa, &curCnt) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    const uint32_t execCnt = (curCnt != 0U) ? curCnt : static_cast<uint32_t>(count + 4U);
    if (safeWrite32(ops, execCntPa, execCnt) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CCI_QUEUE_START, startBit) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    doBarrier(ops);

    const uint32_t maxPolls = (poll_limit > 0U) ? poll_limit : kPollLimitShort;
    for (uint32_t poll = 0U; poll < maxPolls; ++poll) {
        if (!ignore_abort) {
            const int wrc = checkWatchdogAndSleep(ops, start_ns);
            if (wrc != TB376FC_CAM_OK) {
                cciResetMasterQuiet(ops, master);
                return wrc;
            }
        }
        uint32_t st0 = 0U, st1 = 0U;
        if (safeRead32(ops, b + TB376FC_CAM_CCI_IRQ_STATUS_0, &st0) != TB376FC_CAM_OK ||
            safeRead32(ops, b + TB376FC_CAM_CCI_IRQ_STATUS_1, &st1) != TB376FC_CAM_OK) {
            cciResetMasterQuiet(ops, master);
            return TB376FC_CAM_ERR_MMIO;
        }
        if ((st1 & (nackBit | err1Mask)) != 0U || (st0 & TB376FC_CAM_CCI_IRQ0_ERR_MASK) != 0U) {
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_0, st0);
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_1, st1);
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_GLOBAL_CLR, 1U);
            cciResetMasterQuiet(ops, master);
            return TB376FC_CAM_ERR_CCI_NACK;
        }
        if ((st0 & repDoneBit) != 0U) {
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_0, st0);
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_CLEAR_1, st1);
            (void)safeWrite32(ops, b + TB376FC_CAM_CCI_IRQ_GLOBAL_CLR, 1U);
            return TB376FC_CAM_OK;
        }
        doUdelay(ops, 50U);
    }
    cciResetMasterQuiet(ops, master);
    return TB376FC_CAM_ERR_CCI_TIMEOUT;
}

static inline uint32_t cciPackWriteReg8Val8(uint8_t reg8, uint8_t val8) {
    return TB376FC_CAM_CCI_CMD_WRITE |
           (UINT32_C(2) << 4) |
           (static_cast<uint32_t>(reg8) << 8) |
           (static_cast<uint32_t>(val8) << 16);
}

static inline uint32_t cciPackWriteReg8Val16Be(uint8_t reg8, uint16_t val16) {
    return TB376FC_CAM_CCI_CMD_WRITE |
           (UINT32_C(3) << 4) |
           (static_cast<uint32_t>(reg8) << 8) |
           (static_cast<uint32_t>((val16 >> 8) & 0xffU) << 16) |
           (static_cast<uint32_t>(val16 & 0xffU) << 24);
}

/* Best-effort Rear OV13B10 GT9772 VCM power-up, stock 4-reg init, and default focus (~1.0 m).
 * Binary-verified stock sequence: ldob14 ON (2.80 V) -> 10 ms -> 0x0b=0x50 (+1 ms) ->
 * 0x02=0x02, 0x06=0x00, 0x07=0x08 -> 0x03=[dac>>8, dac&0xff]. Non-fatal on NACK. */
static void vcmGt9772InitAndFocus(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    Tb376fcCamStreamCtx *ctx,
    uint64_t start_ns) {
    if (!ops || !rails || !ctx) {
        return;
    }
    if (tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOB14, true) != TB376FC_CAM_OK) {
        return;
    }
    ctx->vcm_powered = true;
    ctx->vcm_ready   = false;
    ctx->vcm_dac     = 0U;
    doMsleep(ops, 10U); /* Stock GT9772 power-on settle before I2C */

    const uint32_t wAdv[1] = {
        cciPackWriteReg8Val8(TB376FC_CAM_VCM_GT9772_REG_ADV, UINT8_C(0x50))
    };
    int vrc = cciExecRawWriteBatch(
        ops, 0U, ctx->active_cci_freq, TB376FC_CAM_VCM_GT9772_SID7,
        wAdv, 1U, start_ns, false, 160U);
    if (vrc == TB376FC_CAM_OK) {
        doUdelay(ops, 1000U); /* Mandatory 1 ms delay after 0x0b=0x50 */
        const uint32_t wInit[3] = {
            cciPackWriteReg8Val8(TB376FC_CAM_VCM_GT9772_REG_CTRL, UINT8_C(0x02)),
            cciPackWriteReg8Val8(TB376FC_CAM_VCM_GT9772_REG_MODE, UINT8_C(0x00)),
            cciPackWriteReg8Val8(TB376FC_CAM_VCM_GT9772_REG_TSRC, UINT8_C(0x08))
        };
        vrc = cciExecRawWriteBatch(
            ops, 0U, ctx->active_cci_freq, TB376FC_CAM_VCM_GT9772_SID7,
            wInit, 3U, start_ns, false, 160U);
    }
    if (vrc == TB376FC_CAM_OK) {
        const uint16_t initDac = TB376FC_CAM_VCM_GT9772_DAC_DEFAULT;
        const uint32_t wDac[1] = {
            cciPackWriteReg8Val16Be(TB376FC_CAM_VCM_GT9772_REG_DAC, static_cast<uint16_t>(initDac & 0x03ffU))
        };
        vrc = cciExecRawWriteBatch(
            ops, 0U, ctx->active_cci_freq, TB376FC_CAM_VCM_GT9772_SID7,
            wDac, 1U, start_ns, false, 160U);
        if (vrc == TB376FC_CAM_OK) {
            ctx->vcm_ready = true;
            ctx->vcm_dac   = initDac;
            ctx->i2c_writes_sent += 5U;
            return;
        }
    }
    /* Non-fatal fallback: release ldob14 cleanly if GT9772 NACKed */
    (void)tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOB14, false);
    ctx->vcm_powered = false;
    ctx->vcm_ready   = false;
    ctx->vcm_dac     = 0U;
}

static void vcmGt9772ParkAndPowerOff(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    Tb376fcCamStreamCtx *ctx) {
    if (!ops || !rails || !ctx || !ctx->vcm_powered) {
        return;
    }
    if (ctx->vcm_ready && ctx->vcm_dac > 0U) {
        const uint16_t midDac = static_cast<uint16_t>(ctx->vcm_dac >> 1);
        const uint32_t wMid[1] = {
            cciPackWriteReg8Val16Be(TB376FC_CAM_VCM_GT9772_REG_DAC, static_cast<uint16_t>(midDac & 0x03ffU))
        };
        (void)cciExecRawWriteBatch(
            ops, 0U, ctx->active_cci_freq, TB376FC_CAM_VCM_GT9772_SID7,
            wMid, 1U, ctx->open_ns, true, 160U);
        doMsleep(ops, 2U);
        const uint32_t wZero[1] = {
            cciPackWriteReg8Val16Be(TB376FC_CAM_VCM_GT9772_REG_DAC, 0U)
        };
        (void)cciExecRawWriteBatch(
            ops, 0U, ctx->active_cci_freq, TB376FC_CAM_VCM_GT9772_SID7,
            wZero, 1U, ctx->open_ns, true, 160U);
        doMsleep(ops, 2U);
    }
    (void)tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOB14, false);
    doMsleep(ops, 1U);
    ctx->vcm_powered = false;
    ctx->vcm_ready   = false;
    ctx->vcm_dac     = 0U;
}

extern "C" int tb376fc_cam_cci_write_reg16_table(
    const Tb376fcCamHwOps *ops,
    uint32_t master,
    Tb376fcCamCciFreqMode freq_mode,
    uint8_t sid7,
    const Tb376fcCamReg8Pair *pairs,
    size_t count,
    uint64_t start_ns,
    uint32_t *out_written) {
    return cciWriteTableImpl(ops, master, freq_mode, sid7, pairs, count, start_ns, false, kPollLimitShort, out_written);
}

extern "C" void tb376fc_cam_compute_raw10_stats(
    const uint8_t *buf,
    uint32_t width_px,
    uint32_t height_px,
    uint32_t stride_bytes,
    Tb376fcCamRaw10Stats *out_stats) {
    if (!out_stats) {
        return;
    }
    tb376fc_cam_zero_volatile(out_stats, sizeof(*out_stats));
    if (!buf || width_px < 4U || height_px == 0U) {
        return;
    }
    const uint32_t groupsPerRow = width_px >> 2;
    const uint32_t activeBytesPerRow = groupsPerRow * 5U;
    if (stride_bytes < activeBytesPerRow) {
        return;
    }
    const size_t totalBytes = static_cast<size_t>(height_px) * static_cast<size_t>(stride_bytes);
    uint32_t crc = 0xffffffffU;
    uint32_t nonzeroBytes = 0U;
    uint32_t nonzeroPixels = 0U;
    uint32_t minLuma = 1023U;
    uint32_t maxLuma = 0U;
    uint64_t sumLuma = 0ULL;
    uint32_t hist[8];
    tb376fc_cam_zero_volatile(hist, sizeof(hist));

    for (uint32_t y = 0U; y < height_px; ++y) {
        const uint8_t *row = buf + (static_cast<size_t>(y) * static_cast<size_t>(stride_bytes));
        for (uint32_t x = 0U; x < stride_bytes; ++x) {
            const uint8_t byteVal = row[x];
            if (byteVal != 0U) {
                nonzeroBytes += 1U;
            }
            crc ^= static_cast<uint32_t>(byteVal);
            crc = (crc >> 4) ^ kCrc32Nib[crc & 0xfU];
            crc = (crc >> 4) ^ kCrc32Nib[crc & 0xfU];
        }
        for (uint32_t g = 0U; g < groupsPerRow; ++g) {
            const uint8_t *p = row + (g * 5U);
            const uint32_t b4 = static_cast<uint32_t>(p[4]);
            const uint32_t px[4] = {
                (static_cast<uint32_t>(p[0]) << 2) | ((b4 >> 0) & 3U),
                (static_cast<uint32_t>(p[1]) << 2) | ((b4 >> 2) & 3U),
                (static_cast<uint32_t>(p[2]) << 2) | ((b4 >> 4) & 3U),
                (static_cast<uint32_t>(p[3]) << 2) | ((b4 >> 6) & 3U)
            };
            for (uint32_t k = 0U; k < 4U; ++k) {
                const uint32_t v = px[k];
                if (v != 0U) {
                    nonzeroPixels += 1U;
                }
                if (v < minLuma) {
                    minLuma = v;
                }
                if (v > maxLuma) {
                    maxLuma = v;
                }
                sumLuma += static_cast<uint64_t>(v);
                hist[(v >> 7) & 7U] += 1U;
            }
        }
    }

    const uint32_t totalPixels = groupsPerRow * 4U * height_px;
    out_stats->crc32          = crc ^ 0xffffffffU;
    out_stats->nonzero_bytes  = nonzeroBytes;
    out_stats->total_bytes    = static_cast<uint32_t>(totalBytes);
    out_stats->nonzero_pixels = nonzeroPixels;
    out_stats->total_pixels   = totalPixels;
    out_stats->min_luma       = (totalPixels > 0U) ? static_cast<uint16_t>(minLuma) : 0U;
    out_stats->max_luma       = (totalPixels > 0U) ? static_cast<uint16_t>(maxLuma) : 0U;
    out_stats->mean_luma      = (totalPixels > 0U) ? static_cast<uint16_t>(sumLuma / totalPixels) : 0U;
    for (uint32_t i = 0U; i < 8U; ++i) {
        out_stats->hist8[i] = hist[i];
    }
}

extern "C" int tb376fc_cam_run_phase2b_gc08a8(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint8_t *dma_buf_va,
    uint64_t dma_buf_pa,
    const uint64_t *dma_page_pas,
    size_t dma_buf_bytes,
    bool enable_color_bar,
    Tb376fcCamPhase2BResult *out_res) {
    if (!ops || !rails || !pt_pool_va || !dma_buf_va || !out_res ||
        dma_buf_bytes < TB376FC_CAM_GC08A8_FRAME_BYTES) {
        return TB376FC_CAM_ERR_ARG;
    }
    tb376fc_cam_zero_volatile(out_res, sizeof(*out_res));
    gCamFailStep = 0U;
    gCamFailReg  = 0U;
    out_res->smmu.smr_slot = -1;
    out_res->smmu.cb_index = -1;
    out_res->color_bar_enabled = enable_color_bar;
    rails->flash_current_ma = TB376FC_CAM_FLASH_LOCKED_MA;

    const size_t numPages = static_cast<size_t>((static_cast<uint64_t>(dma_buf_bytes) + 0xfffULL) >> 12);
    if (tb376fc_cam_is_forbidden_pa(pt_pool_pa, static_cast<uint64_t>(pt_pool_bytes))) {
        out_res->status = TB376FC_CAM_ERR_FORBIDDEN_PA;
        return TB376FC_CAM_ERR_FORBIDDEN_PA;
    }
    if (dma_page_pas != nullptr) {
        for (size_t p = 0U; p < numPages; ++p) {
            if ((dma_page_pas[p] & 0xfffULL) != 0ULL) {
                out_res->status = TB376FC_CAM_ERR_ARG;
                return TB376FC_CAM_ERR_ARG;
            }
            if (tb376fc_cam_is_forbidden_pa(dma_page_pas[p], 4096ULL)) {
                out_res->status = TB376FC_CAM_ERR_FORBIDDEN_PA;
                return TB376FC_CAM_ERR_FORBIDDEN_PA;
            }
        }
    } else if (tb376fc_cam_is_forbidden_pa(dma_buf_pa, static_cast<uint64_t>(dma_buf_bytes))) {
        out_res->status = TB376FC_CAM_ERR_FORBIDDEN_PA;
        return TB376FC_CAM_ERR_FORBIDDEN_PA;
    }

    const uint64_t startNs = doNowNs(ops);
    int status = checkPhaseGuard(
        ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);

    /* 1. Zero RAW10 DMA target buffer & clean to PoC */
    if (status == TB376FC_CAM_OK) {
        tb376fc_cam_zero_volatile(dma_buf_va, TB376FC_CAM_GC08A8_FRAME_BYTES);
        if (ops->cache_clean) {
            ops->cache_clean(ops->ctx, dma_buf_va, TB376FC_CAM_GC08A8_FRAME_BYTES);
        }
        doBarrier(ops);
    }

    /* 2. Power/clocks (Sensor-First, matching stock camera.ko):
     *    MMCX corner -> GCC -> CAMCC keep-alive -> Titan GDSC -> common + CCI0 ONLY first;
     *    defer Phase2A (IFE/CSID/CAM_CRM) + CSIPHY0 clocks until AFTER sensor chip ID == 0x08A8! */
    bool gdscEnabled = false;
    bool ifeClocksEnabled = false;
    bool csiphyEnabled = false;
    bool sensorPowered = false;
    bool streamOnSent = false;
    Tb376fcCamCciFreqMode activeCciFreq = TB376FC_CAM_CCI_FREQ_1M;

    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 1U, enable_color_bar ? 1U : 0U);
        status = voteActiveMmcxCorner(ops, rails);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableGccCameraBridge(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableCamCcProbeKeepAlive(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableTitanTopGdsc(ops);
        if (status == TB376FC_CAM_OK) {
            gdscEnabled = true;
        }
    }
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 2U, gCamRpmhDiag);
        status = enableCamCcCommonClocks(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableCci0Clock(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = cciInitController(ops, startNs);
    }

    /* 3. Power up Front Sunwin GC08A8 (LP-11 standby, 2-step VRM LDOD1 + EGPIO BIT(12)) & verify 0x03F0 == 0x08A8 */
    if (status == TB376FC_CAM_OK) {
        status = checkPhaseGuard(
            ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
    }
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 4U, 0U);
        int grc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SDA1, TB376FC_CAM_TLMM_FUNC_ALT1,
                                          TB376FC_CAM_TLMM_PULL_UP, false, true, 0U);
        if (grc == TB376FC_CAM_OK) {
            grc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SCL1, TB376FC_CAM_TLMM_FUNC_ALT1,
                                          TB376FC_CAM_TLMM_PULL_UP, false, true, 0U);
        }
        if (grc == TB376FC_CAM_OK) {
            grc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_MCLK, TB376FC_CAM_TLMM_FUNC_ALT1,
                                          TB376FC_CAM_TLMM_PULL_NONE, false, false, 0U);
        }
        if (grc == TB376FC_CAM_OK) {
            grc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_VANA, TB376FC_CAM_TLMM_FUNC_GPIO,
                                          TB376FC_CAM_TLMM_PULL_NONE, true, false, 0U);
        }
        if (grc == TB376FC_CAM_OK) {
            sensorPowered = true;
            /* Exact GC08A8 Power-Up: RESET=0 (1ms) -> MCLK1 (5ms) -> VIO (4ms) -> VDIG (4ms) -> VANA (4ms) -> RESET=1 (4ms) */
            grc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_RST, TB376FC_CAM_TLMM_FUNC_GPIO,
                                          TB376FC_CAM_TLMM_PULL_NONE, true, false, 0U);
        }
        if (grc == TB376FC_CAM_OK) {
            doCheckpoint(ops, 41U, 0U);
            doMsleep(ops, 1U);
            grc = setMclkEnabled(ops, 1U, true);
        }
        if (grc == TB376FC_CAM_OK) {
            doCheckpoint(ops, 42U, 0U);
            doMsleep(ops, 5U);
            grc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOG1, true);
        }
        if (grc == TB376FC_CAM_OK) {
            doCheckpoint(ops, 43U, gCamRpmhDiag);
            doMsleep(ops, 4U);
            grc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOD1, true);
        }
        if (grc == TB376FC_CAM_OK) {
            doCheckpoint(ops, 44U, gCamRpmhDiag);
            doMsleep(ops, 4U);
            grc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_VANA, 1U);
        }
        if (grc == TB376FC_CAM_OK) {
            doMsleep(ops, 4U);
            grc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_RST, 1U);
        }
        if (grc == TB376FC_CAM_OK) {
            doMsleep(ops, 4U);
            grc = checkPhaseGuard(
                ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
        }
        if (grc == TB376FC_CAM_OK) {
            doCheckpoint(ops, 45U, 0U);
            uint16_t chipId = 0U;
            grc = tb376fc_cam_cci_read_reg16(
                ops, 1U, TB376FC_CAM_CCI_FREQ_1M,
                TB376FC_CAM_FRONT_GC08A8_SID7, TB376FC_CAM_FRONT_GC08A8_ID_REG,
                &chipId, startNs);
            if (grc == TB376FC_CAM_ERR_CCI_NACK || grc == TB376FC_CAM_ERR_CCI_TIMEOUT) {
                activeCciFreq = TB376FC_CAM_CCI_FREQ_400K;
                grc = tb376fc_cam_cci_read_reg16(
                    ops, 1U, TB376FC_CAM_CCI_FREQ_400K,
                    TB376FC_CAM_FRONT_GC08A8_SID7, TB376FC_CAM_FRONT_GC08A8_ID_REG,
                    &chipId, startNs);
            }
            if (grc == TB376FC_CAM_OK) {
                out_res->sensor_chip_id = chipId;
                if (chipId != TB376FC_CAM_FRONT_GC08A8_ID_EXP) {
                    gCamFailStep = 83U;
                    gCamFailReg = chipId;
                    grc = TB376FC_CAM_ERR_ID_MISMATCH;
                }
            } else {
                gCamFailStep = 84U;
                gCamFailReg = static_cast<uint32_t>(-grc);
            }
        }
        status = grc;
    }

    /* 3b. ONLY AFTER sensor 0x08A8 verified alive on CCI0: enable IFE-Lite0/CSID-Lite0/CAM_CRM + CSIPHY0 clocks! */
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 3U, static_cast<uint32_t>(out_res->sensor_chip_id));
        status = enablePhase2AClocks(ops);
        if (status == TB376FC_CAM_OK) {
            ifeClocksEnabled = true;
        }
    }
    if (status == TB376FC_CAM_OK) {
        status = enablePhase2BCsiphy0Clocks(ops);
        if (status == TB376FC_CAM_OK) {
            csiphyEnabled = true;
        }
    }

    /* 4. Bind dynamic NS SMMU CB (e.g. CB81 with Stage-1 CBAR guard) for 9.53 MiB RAW10 buffer */
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 5U, static_cast<uint32_t>(out_res->sensor_chip_id));
        if (dma_page_pas != nullptr) {
            status = tb376fc_cam_smmu_discover_and_bind_pages(
                ops, pt_pool_va, pt_pool_pa, pt_pool_bytes,
                TB376FC_CAM_SMMU_IOVA_BASE, dma_page_pas, numPages,
                &out_res->smmu);
        } else {
            status = tb376fc_cam_smmu_discover_and_bind(
                ops, pt_pool_va, pt_pool_pa, pt_pool_bytes,
                TB376FC_CAM_SMMU_IOVA_BASE, dma_buf_pa, dma_buf_bytes,
                &out_res->smmu);
        }
        if (status != TB376FC_CAM_OK) {
            gCamFailStep = 85U;
            gCamFailReg = static_cast<uint32_t>(-status);
        }
    }

    /* 5. Arm MIPI receiver BEFORE sensor streams (LP-11 requirement):
     *    CSIPHY0 v2.2.1 (103 entries, settle=27, reset-exit 0x0002 at end) -> CSID-Lite0 (0x00132103) -> IFE-Lite0 WM0 (0x099000ff) */
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 6U, static_cast<uint32_t>(out_res->smmu.cb_index));
        const uint16_t settle = tb376fc_cam_csiphy_calc_settle_cnt(
            TB376FC_CAM_CSIPHY0_TIMER_HZ, TB376FC_CAM_GC08A8_DATA_RATE_BPS);
        out_res->settle_cnt = settle;
        status = configureCsiphy0V221(ops, settle);
        if (status != TB376FC_CAM_OK && gCamFailStep == 0U) {
            gCamFailStep = 86U;
        }
    }

    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 7U, static_cast<uint32_t>(out_res->settle_cnt));
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        (void)safeRead32(ops, b + TB376FC_CAM_CSID_HW_VERSION, &out_res->csid_hw_ver);
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_HW_VERSION, &out_res->vfe_hw_ver);

        if (safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_MASK, 0x1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0xffffffffU) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_RST_CFG, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_RST_STROBES, 1U) != TB376FC_CAM_OK) {
            status = TB376FC_CAM_ERR_MMIO;
            gCamFailStep = 87U;
        } else {
            doBarrier(ops);
            (void)pollMaskEq(ops, b + TB376FC_CAM_CSID_TOP_IRQ_STATUS, 0x1U, 0x1U, kPollLimitShort, 5U);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U);

            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_CLEAR, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_MASK, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_MASK, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_MASK, 0xffffffffU);

            /* Verified camera.ko Titan 975 CSID-Lite0 RX0 -> CSIPHY0 (phy_sel=1 -> 0x00132103, TPG=0):
             *   Write RDI0_CFG0 WITHOUT PATH_EN first, SKIP RDI0_CFG1 (+0x0510), then enable PATH_EN! */
            const uint32_t rxCfg0      = TB376FC_CAM_CSID_RX_CFG0_PHY0_4L; /* 0x00132103 */
            const uint32_t rxCfg1      = TB376FC_CAM_CSID_RX_CFG1_ECC_EN;  /* 0x00000041 */
            const uint32_t rdiCfg0Base = (TB376FC_CAM_MIPI_DT_RAW10 << 16) | (0U << 22) |
                                         (0xfU << 12) | (0x2U << 8) | (1U << 6); /* 0x002bf240 */
            const uint32_t rdiCfg0En   = TB376FC_CAM_CSID_RDI0_CFG0_PATH_EN | rdiCfg0Base; /* 0x802bf240 */
            if (safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG0, rxCfg0) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG1, rxCfg1) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0Base) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0En) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_TIMESTAMP_CFG, 0x9U) != TB376FC_CAM_OK) {
                status = TB376FC_CAM_ERR_MMIO;
                gCamFailStep = 88U;
            }
        }
    }

    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 8U, out_res->vfe_hw_ver);
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        /* Front GC08A8 3264x2448 RAW10: expanded_memory (IOVA>>8, FRAME_BYTES>>8=0x9867),
         * stride=4080 B (255 bus words), WM0_IMAGE_CFG_0 = 0x099000ff, verified vfe_lite98x_bus_hw_info */
        const uint32_t wm0AddrHi = TB376FC_CAM_SMMU_IOVA_BASE >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        const uint32_t wm0AddrLo = TB376FC_CAM_SMMU_IOVA_BASE & UINT32_C(0xff);
        const uint32_t wm0Incr   = TB376FC_CAM_GC08A8_FRAME_BYTES >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        if (safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, 0xffffffffU) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CMD, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_MASK_0, 0xffffffffU) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_ADDR, wm0AddrHi) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_LSB, wm0AddrLo) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_FRAME_INCR, wm0Incr) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0, TB376FC_CAM_GC08A8_WM0_IMG_CFG0) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_1, 0U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2, TB376FC_CAM_GC08A8_STRIDE_BYTES) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_PACKER_CFG, 0U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PER, 0U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PAT, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_CFG, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_MAX, 0xffffffffU) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_CFG, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_SYS_CACHE_CFG, TB376FC_CAM_VFE_WM0_SYS_CACHE_VAL) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CTRL, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_REG_UPDATE_CMD, TB376FC_CAM_CSID_RDI0_RUP_AUP_MASK) != TB376FC_CAM_OK) {
            status = TB376FC_CAM_ERR_MMIO;
            gCamFailStep = 89U;
        }
        doBarrier(ops);
    }

    /* 6. Write factory GC08A8 initSettings (265) + res0 (173) + color-bar toggle + STREAM_ON over CCI0 M1 Q0 */
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 9U, static_cast<uint32_t>(activeCciFreq));
        uint32_t nw = 0U;
        status = tb376fc_cam_cci_write_reg16_table(
            ops, 1U, activeCciFreq, TB376FC_CAM_FRONT_GC08A8_SID7,
            kGc08a8InitSettings, 265U, startNs, &nw);
        out_res->i2c_writes_sent += nw;
        if (status != TB376FC_CAM_OK) {
            gCamFailStep = 90U;
            gCamFailReg = out_res->i2c_writes_sent;
        }
    }
    if (status == TB376FC_CAM_OK) {
        uint32_t nw = 0U;
        status = tb376fc_cam_cci_write_reg16_table(
            ops, 1U, activeCciFreq, TB376FC_CAM_FRONT_GC08A8_SID7,
            kGc08a8Res0Settings, 173U, startNs, &nw);
        out_res->i2c_writes_sent += nw;
        if (status != TB376FC_CAM_OK) {
            gCamFailStep = 91U;
            gCamFailReg = out_res->i2c_writes_sent;
        }
    }
    if (status == TB376FC_CAM_OK) {
        const Tb376fcCamReg8Pair cbarAndStart[2] = {
            { TB376FC_CAM_FRONT_GC08A8_REG_CBAR, static_cast<uint8_t>(enable_color_bar ? 0x01U : 0x00U), 0U },
            { TB376FC_CAM_FRONT_GC08A8_REG_STREAM, UINT8_C(0x01), 0U }
        };
        uint32_t nw = 0U;
        status = tb376fc_cam_cci_write_reg16_table(
            ops, 1U, activeCciFreq, TB376FC_CAM_FRONT_GC08A8_SID7,
            cbarAndStart, 2U, startNs, &nw);
        out_res->i2c_writes_sent += nw;
        if (status == TB376FC_CAM_OK) {
            streamOnSent = true;
            out_res->stream_on_sent = true;
        } else {
            gCamFailStep = 92U;
            gCamFailReg = static_cast<uint32_t>(-status);
        }
    }

    /* 7. Poll IFE-Lite0 WM0_BUF_DONE (expect first 30 fps RAW10 frame within ~35-100 ms) */
    bool dmaDone = false;
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 10U, out_res->i2c_writes_sent);
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        for (uint32_t i = 0U; i < kPollLimitDma; ++i) {
            if ((i & 0xfU) == 0U) {
                const int grc = checkPhaseGuard(
                    ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
                if (grc != TB376FC_CAM_OK) {
                    status = grc;
                    break;
                }
            } else {
                const int wrc = checkWatchdogAndSleep(ops, startNs);
                if (wrc != TB376FC_CAM_OK) {
                    if (wrc == TB376FC_CAM_ERR_WATCHDOG) {
                        out_res->watchdog_tripped = true;
                    }
                    status = wrc;
                    break;
                }
            }
            uint32_t bdSt = 0U, busSt0 = 0U;
            if (safeRead32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS, &bdSt) != TB376FC_CAM_OK ||
                safeRead32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0, &busSt0) != TB376FC_CAM_OK) {
                status = TB376FC_CAM_ERR_MMIO;
                break;
            }
            if ((bdSt & TB376FC_CAM_CSID_WM0_BUF_DONE_MASK) != 0U) {
                out_res->csid_buf_done_irq = bdSt;
                out_res->vfe_irq0          = busSt0;
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, bdSt);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U);
                if (busSt0 != 0U) {
                    (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, busSt0);
                    (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CMD, 1U);
                }
                dmaDone = true;
                break;
            }
            doMsleep(ops, 1U);
        }
        if (status == TB376FC_CAM_OK && !dmaDone) {
            gCamFailStep = 93U;
            status = TB376FC_CAM_ERR_DMA_TIMEOUT;
        }
    }

    /* 8. Snapshot CSIPHY0 / CSID-Lite0 / VFE-Lite0 diagnostics BEFORE teardown (ONLY when clocks ON!) */
    doCheckpoint(ops, 11U, dmaDone ? 1U : static_cast<uint32_t>(-status));
    if (gdscEnabled && ifeClocksEnabled) {
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        (void)safeRead32(ops, b + TB376FC_CAM_CSID_RX_IRQ_STATUS, &out_res->csid_rx_irq);
        (void)safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS, &out_res->csid_rdi0_irq);
        if (out_res->csid_buf_done_irq == 0U) {
            (void)safeRead32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS, &out_res->csid_buf_done_irq);
        }
        if (out_res->vfe_irq0 == 0U) {
            (void)safeRead32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0, &out_res->vfe_irq0);
        }
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0, &out_res->wm0_addr_status);
        (void)safeRead32(ops, TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRM_COMMON_EN_OFF, &out_res->crm_en_rb);
        (void)safeRead32(ops, TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_CURR_OL_OFF, &out_res->crm_ol_rb);
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CPHY_RX_RCGR + 4ULL, &out_res->cphy_rcgr_rb);
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CAMNOC_RT_AXI_RCGR + 4ULL, &out_res->camnoc_rcgr_rb);
        if (csiphyEnabled) {
            (void)safeRead32(ops, TB376FC_CAM_CSIPHY0_BASE + TB376FC_CAM_CSIPHY_REG_STATUS_0, &out_res->csiphy_status[0]);
            (void)safeRead32(ops, TB376FC_CAM_CSIPHY0_BASE + TB376FC_CAM_CSIPHY_REG_STATUS_1, &out_res->csiphy_status[1]);
            (void)safeRead32(ops, TB376FC_CAM_CSIPHY0_BASE + TB376FC_CAM_CSIPHY_REG_STATUS_2, &out_res->csiphy_status[2]);
        }
    }

    /* 9. MANDATORY CLEAN TEARDOWN ORDER:
     *    streamOff (0x0100=0x00) -> 5 ms -> stop WM0/RDI0/CSID -> reset CSIPHY0 -> unbind SMMU -> powerDown GC08A8 -> force audit */
    if (streamOnSent) {
        const Tb376fcCamReg8Pair stopPair[1] = {
            { TB376FC_CAM_FRONT_GC08A8_REG_STREAM, UINT8_C(0x00), 0U }
        };
        uint32_t nw = 0U;
        if (cciWriteTableImpl(
                ops, 1U, activeCciFreq, TB376FC_CAM_FRONT_GC08A8_SID7,
                stopPair, 1U, startNs, true, kPollLimitShort, &nw) == TB376FC_CAM_OK && nw == 1U) {
            out_res->stream_off_sent = true;
            out_res->i2c_writes_sent += 1U;
        }
        doMsleep(ops, 5U);
    }

    if (gdscEnabled && ifeClocksEnabled) {
        (void)safeWrite32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_CFG, 0U);
        (void)safeWrite32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RDI0_CTRL, 0U);
        (void)safeWrite32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_CTRL, 0U);
        if (csiphyEnabled) {
            quiesceCsiphy0Quiet(ops);
        }
        doBarrier(ops);
    }

    if (out_res->smmu.valid) {
        (void)tb376fc_cam_smmu_unbind(ops, &out_res->smmu);
        out_res->smmu_fsr_clean =
            ((out_res->smmu.cb_fsr & TB376FC_CAM_SMMU_CB_FSR_FAULT_MASK) == 0U) &&
            (out_res->smmu.sgfsr == 0U);
    }

    if (sensorPowered) {
        powerDownFrontGc08a8Exact(ops, rails);
        suspendFrontGpios(ops);
    }

    doCheckpoint(ops, 12U, 0U);
    const int auditRc = tb376fc_cam_force_shutdown_and_audit(ops, rails, &out_res->shutdown);

    /* 10. Invalidate DMA buffer cache & compute RAW10 pixel/luma/CRC-32 stats (hardware is now OFF!) */
    if (dmaDone) {
        if (ops->cache_inval) {
            ops->cache_inval(ops->ctx, dma_buf_va, TB376FC_CAM_GC08A8_FRAME_BYTES);
        }
        doBarrier(ops);
        tb376fc_cam_compute_raw10_stats(
            dma_buf_va,
            TB376FC_CAM_GC08A8_WIDTH_PX,
            TB376FC_CAM_GC08A8_HEIGHT_PX,
            TB376FC_CAM_GC08A8_STRIDE_BYTES,
            &out_res->frame);
    }

    if (status == TB376FC_CAM_OK) {
        if (!out_res->smmu_fsr_clean) {
            status = TB376FC_CAM_ERR_SMMU;
        } else if (out_res->frame.nonzero_pixels == 0U) {
            status = TB376FC_CAM_ERR_DMA_TIMEOUT;
        } else if (auditRc != TB376FC_CAM_OK) {
            status = auditRc;
        }
    }
    if (status == TB376FC_CAM_ERR_WATCHDOG) {
        out_res->watchdog_tripped = true;
    } else if (status == TB376FC_CAM_ERR_THERMAL) {
        out_res->thermal_tripped = true;
    }
    out_res->status = status;
    return status;
}


extern "C" int tb376fc_cam_run_phase2b_ov13b10(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint8_t *dma_buf_va,
    uint64_t dma_buf_pa,
    const uint64_t *dma_page_pas,
    size_t dma_buf_bytes,
    bool enable_color_bar,
    Tb376fcCamPhase2BResult *out_res) {
    if (!ops || !rails || !pt_pool_va || !dma_buf_va || !out_res ||
        dma_buf_bytes < TB376FC_CAM_OV13B10_FRAME_BYTES) {
        return TB376FC_CAM_ERR_ARG;
    }
    tb376fc_cam_zero_volatile(out_res, sizeof(*out_res));
    gCamFailStep = 0U;
    gCamFailReg  = 0U;
    out_res->smmu.smr_slot = -1;
    out_res->smmu.cb_index = -1;
    out_res->color_bar_enabled = enable_color_bar;
    rails->flash_current_ma = TB376FC_CAM_FLASH_LOCKED_MA;

    const size_t numPages = static_cast<size_t>((static_cast<uint64_t>(dma_buf_bytes) + 0xfffULL) >> 12);
    if (tb376fc_cam_is_forbidden_pa(pt_pool_pa, static_cast<uint64_t>(pt_pool_bytes))) {
        out_res->status = TB376FC_CAM_ERR_FORBIDDEN_PA;
        return TB376FC_CAM_ERR_FORBIDDEN_PA;
    }
    if (dma_page_pas != nullptr) {
        for (size_t p = 0U; p < numPages; ++p) {
            if ((dma_page_pas[p] & 0xfffULL) != 0ULL) {
                out_res->status = TB376FC_CAM_ERR_ARG;
                return TB376FC_CAM_ERR_ARG;
            }
            if (tb376fc_cam_is_forbidden_pa(dma_page_pas[p], 4096ULL)) {
                out_res->status = TB376FC_CAM_ERR_FORBIDDEN_PA;
                return TB376FC_CAM_ERR_FORBIDDEN_PA;
            }
        }
    } else if (tb376fc_cam_is_forbidden_pa(dma_buf_pa, static_cast<uint64_t>(dma_buf_bytes))) {
        out_res->status = TB376FC_CAM_ERR_FORBIDDEN_PA;
        return TB376FC_CAM_ERR_FORBIDDEN_PA;
    }

    const uint64_t startNs = doNowNs(ops);
    int status = checkPhaseGuard(
        ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);

    /* 1. Zero 13MP RAW10 DMA target buffer (16,423,680 B) & clean to PoC */
    if (status == TB376FC_CAM_OK) {
        tb376fc_cam_zero_volatile(dma_buf_va, TB376FC_CAM_OV13B10_FRAME_BYTES);
        if (ops->cache_clean) {
            ops->cache_clean(ops->ctx, dma_buf_va, TB376FC_CAM_OV13B10_FRAME_BYTES);
        }
        doBarrier(ops);
    }

    /* 2. Power/clocks (Sensor-First, matching stock camera.ko):
     *    MMCX corner -> GCC -> CAMCC keep-alive -> Titan GDSC -> common + CCI0 ONLY first;
     *    defer Phase2A (IFE/CSID/CAM_CRM) + CSIPHY3 clocks until AFTER OV13B10 chip ID == 0x0D42/0x0D43! */
    bool gdscEnabled = false;
    bool ifeClocksEnabled = false;
    bool csiphyEnabled = false;
    bool sensorPowered = false;
    bool streamOnSent = false;
    Tb376fcCamCciFreqMode activeCciFreq = TB376FC_CAM_CCI_FREQ_1M;

    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 1U, enable_color_bar ? 1U : 0U);
        status = voteActiveMmcxCorner(ops, rails);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableGccCameraBridge(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableCamCcProbeKeepAlive(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableTitanTopGdsc(ops);
        if (status == TB376FC_CAM_OK) {
            gdscEnabled = true;
        }
    }
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 2U, gCamRpmhDiag);
        status = enableCamCcCommonClocks(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableCci0Clock(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = cciInitController(ops, startNs);
    }

    /* 3. Power up Rear OV13B10 (LP-11 standby, exact proven cam=3 sequence) & verify 0x300B == 0x0D42/0x0D43 */
    if (status == TB376FC_CAM_OK) {
        status = checkPhaseGuard(
            ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
    }
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 4U, 0U);
        int rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SDA0, TB376FC_CAM_TLMM_FUNC_ALT1,
                                          TB376FC_CAM_TLMM_PULL_UP, false, true, 0U);
        if (rrc == TB376FC_CAM_OK) {
            rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SCL0, TB376FC_CAM_TLMM_FUNC_ALT1,
                                          TB376FC_CAM_TLMM_PULL_UP, false, true, 0U);
        }
        if (rrc == TB376FC_CAM_OK) {
            rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_MCLK, TB376FC_CAM_TLMM_FUNC_ALT1,
                                          TB376FC_CAM_TLMM_PULL_NONE, false, false, 0U);
        }
        if (rrc == TB376FC_CAM_OK) {
            rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_VANA, TB376FC_CAM_TLMM_FUNC_GPIO,
                                          TB376FC_CAM_TLMM_PULL_NONE, true, false, 0U);
        }
        if (rrc == TB376FC_CAM_OK) {
            sensorPowered = true;
            /* Exact Rear OV13B10 Power-Up:
             * RESET(28)=0 (1ms) -> MCLK0=24MHz (1ms) -> VANA(74)=1 (4ms)
             * -> VIO(ldog1)=1.8V (4ms) -> VDIG(ldod3)=1.21V (9ms) -> RESET(28)=1 (11ms) */
            rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_RST, TB376FC_CAM_TLMM_FUNC_GPIO,
                                          TB376FC_CAM_TLMM_PULL_NONE, true, false, 0U);
        }
        if (rrc == TB376FC_CAM_OK) {
            doCheckpoint(ops, 41U, 0U);
            doMsleep(ops, 1U);
            rrc = setMclkEnabled(ops, 0U, true);
        }
        if (rrc == TB376FC_CAM_OK) {
            doCheckpoint(ops, 42U, 0U);
            doMsleep(ops, 1U);
            rrc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_REAR_VANA, 1U);
        }
        if (rrc == TB376FC_CAM_OK) {
            doCheckpoint(ops, 43U, gCamRpmhDiag);
            doMsleep(ops, 4U);
            rrc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOG1, true);
        }
        if (rrc == TB376FC_CAM_OK) {
            doCheckpoint(ops, 44U, gCamRpmhDiag);
            doMsleep(ops, 4U);
            rrc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOD3, true);
        }
        if (rrc == TB376FC_CAM_OK) {
            doMsleep(ops, 9U);
            rrc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_REAR_RST, 1U);
        }
        if (rrc == TB376FC_CAM_OK) {
            doMsleep(ops, 11U);
            rrc = checkPhaseGuard(
                ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
        }
        if (rrc == TB376FC_CAM_OK) {
            doCheckpoint(ops, 45U, 0U);
            uint16_t chipId = 0U;
            rrc = tb376fc_cam_cci_read_reg16(
                ops, 0U, TB376FC_CAM_CCI_FREQ_1M,
                TB376FC_CAM_REAR_OV13B10_SID7, TB376FC_CAM_REAR_OV13B10_ID_REG,
                &chipId, startNs);
            if (rrc == TB376FC_CAM_ERR_CCI_NACK || rrc == TB376FC_CAM_ERR_CCI_TIMEOUT) {
                activeCciFreq = TB376FC_CAM_CCI_FREQ_400K;
                rrc = tb376fc_cam_cci_read_reg16(
                    ops, 0U, TB376FC_CAM_CCI_FREQ_400K,
                    TB376FC_CAM_REAR_OV13B10_SID7, TB376FC_CAM_REAR_OV13B10_ID_REG,
                    &chipId, startNs);
            }
            if (rrc == TB376FC_CAM_OK) {
                out_res->sensor_chip_id = chipId;
                if (chipId != TB376FC_CAM_REAR_OV13B10_ID_QTECH &&
                    chipId != TB376FC_CAM_REAR_OV13B10_ID_TXD) {
                    gCamFailStep = 83U;
                    gCamFailReg = chipId;
                    rrc = TB376FC_CAM_ERR_ID_MISMATCH;
                }
            } else {
                gCamFailStep = 84U;
                gCamFailReg = static_cast<uint32_t>(-rrc);
            }
        }
        status = rrc;
    }

    /* 3a. Configure Rear OV13B10 WHILE IN STANDBY (0x0100=0x00) AND BEFORE arming CSIPHY3/CSID/VFE!
     *     Exact stock CamX / MIPI CSI-2 §5.5 order:
     *       0x0103=0x01 (SW_RESET) -> 5 ms -> 128 init (+4 TXD) -> 44 res0 -> 0x5080 (cbar) -> 2 ms LP-11 settle.
     *     Sending 0x0103=0x01 AFTER CSIPHY3/CSID/WM0 were armed collapses MIPI lanes out of LP-11 while the
     *     receiver is live, desyncing CSID-Lite0 RDI0 (0x0cc0: SOL/EOL without SOF/EPOCH -> 0 active px)! */
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 46U, static_cast<uint32_t>(activeCciFreq));
        uint32_t nw = 0U;
        status = tb376fc_cam_cci_write_reg16_table(
            ops, 0U, activeCciFreq, TB376FC_CAM_REAR_OV13B10_SID7,
            &kOv13b10QtechInitSettings[0], 1U, startNs, &nw);
        out_res->i2c_writes_sent += nw;
        if (status == TB376FC_CAM_OK) {
            doMsleep(ops, 5U);
            nw = 0U;
            status = tb376fc_cam_cci_write_reg16_table(
                ops, 0U, activeCciFreq, TB376FC_CAM_REAR_OV13B10_SID7,
                &kOv13b10QtechInitSettings[1], 128U, startNs, &nw);
            out_res->i2c_writes_sent += nw;
        }
        if (status != TB376FC_CAM_OK) {
            gCamFailStep = 90U;
            gCamFailReg = out_res->i2c_writes_sent;
        }
    }
    if (status == TB376FC_CAM_OK && out_res->sensor_chip_id == TB376FC_CAM_REAR_OV13B10_ID_TXD) {
        uint32_t nw = 0U;
        status = tb376fc_cam_cci_write_reg16_table(
            ops, 0U, activeCciFreq, TB376FC_CAM_REAR_OV13B10_SID7,
            kOv13b10TxdInitPatch, 4U, startNs, &nw);
        out_res->i2c_writes_sent += nw;
        if (status != TB376FC_CAM_OK) {
            gCamFailStep = 90U;
            gCamFailReg = out_res->i2c_writes_sent;
        }
    }
    if (status == TB376FC_CAM_OK) {
        uint32_t nw = 0U;
        status = tb376fc_cam_cci_write_reg16_table(
            ops, 0U, activeCciFreq, TB376FC_CAM_REAR_OV13B10_SID7,
            kOv13b10Res0Settings, 44U, startNs, &nw);
        out_res->i2c_writes_sent += nw;
        if (status != TB376FC_CAM_OK) {
            gCamFailStep = 91U;
            gCamFailReg = out_res->i2c_writes_sent;
        }
    }
    if (status == TB376FC_CAM_OK) {
        /* Switch OV13B10 MIPI_CTRL00 (0x4800) from gated clock (0x64) to continuous free-running clock
         * during active streaming while keeping LP-11 in standby (0x04, matching live-proven GC08A8),
         * so CSIPHY3 never clips the 4-byte FS short packet on a clock-lane LP-11->HS wake! */
        const Tb376fcCamReg8Pair standbyCtrl[2] = {
            { TB376FC_CAM_REAR_OV13B10_REG_MIPI00, TB376FC_CAM_REAR_OV13B10_MIPI_CONT, 0U },
            {
                TB376FC_CAM_REAR_OV13B10_REG_CBAR,
                static_cast<uint8_t>(enable_color_bar ? TB376FC_CAM_REAR_OV13B10_CBAR_ON : TB376FC_CAM_REAR_OV13B10_CBAR_OFF),
                0U
            }
        };
        uint32_t nw = 0U;
        status = tb376fc_cam_cci_write_reg16_table(
            ops, 0U, activeCciFreq, TB376FC_CAM_REAR_OV13B10_SID7,
            standbyCtrl, 2U, startNs, &nw);
        out_res->i2c_writes_sent += nw;
        if (status != TB376FC_CAM_OK) {
            gCamFailStep = 91U;
            gCamFailReg = static_cast<uint32_t>(-status);
        } else {
            /* Allow OV13B10 PLL + MIPI TX pads (0x4800=0x04, standby 0x0100=0x00) to settle into steady LP-11 */
            doMsleep(ops, 2U);
        }
    }

    /* 3b. ONLY AFTER Rear OV13B10 verified & configured in LP-11 standby: enable IFE/CSID/CAM_CRM + CSIPHY3 clocks! */
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 3U, static_cast<uint32_t>(out_res->sensor_chip_id));
        status = enablePhase2AClocks(ops);
        if (status == TB376FC_CAM_OK) {
            ifeClocksEnabled = true;
        }
    }
    if (status == TB376FC_CAM_OK) {
        status = enablePhase2BCsiphy3Clocks(ops);
        if (status == TB376FC_CAM_OK) {
            csiphyEnabled = true;
        }
    }

    /* 4. Bind dynamic NS SMMU CB for 15.67 MiB (4,012 x 4K pages; 1 L1 + 1 L2 + 8 L3 = 10/16 PT pages) */
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 5U, static_cast<uint32_t>(out_res->sensor_chip_id));
        if (dma_page_pas != nullptr) {
            status = tb376fc_cam_smmu_discover_and_bind_pages(
                ops, pt_pool_va, pt_pool_pa, pt_pool_bytes,
                TB376FC_CAM_SMMU_IOVA_BASE, dma_page_pas, numPages,
                &out_res->smmu);
        } else {
            status = tb376fc_cam_smmu_discover_and_bind(
                ops, pt_pool_va, pt_pool_pa, pt_pool_bytes,
                TB376FC_CAM_SMMU_IOVA_BASE, dma_buf_pa, dma_buf_bytes,
                &out_res->smmu);
        }
        if (status != TB376FC_CAM_OK) {
            gCamFailStep = 85U;
            gCamFailReg = static_cast<uint32_t>(-status);
        }
    }

    /* 5. Arm MIPI receiver against steady LP-11 BEFORE sensor streams:
     *    CSIPHY3 v2.2.1 (0x0adaf000, 103 entries, factory settle=27 = 92.5 ns > 90.36 ns MIPI min, reset-exit 0x0002)
     *    -> CSID-Lite0 (phy_sel=4 -> 0x00432103 + RDI0_FMT_MEAS_CFG |= 0x0c)
     *    -> IFE-Lite0 WM0 (0x0c300149, stride=5264) */
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 6U, static_cast<uint32_t>(out_res->smmu.cb_index));
        const uint16_t settle = static_cast<uint16_t>(TB376FC_CAM_OV13B10_SETTLE_FACTORY);
        out_res->settle_cnt = settle;
        status = configureCsiphyV221(ops, TB376FC_CAM_CSIPHY3_BASE, settle);
        if (status != TB376FC_CAM_OK && gCamFailStep == 0U) {
            gCamFailStep = 86U;
        }
    }

    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 7U, static_cast<uint32_t>(out_res->settle_cnt));
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        (void)safeRead32(ops, b + TB376FC_CAM_CSID_HW_VERSION, &out_res->csid_hw_ver);
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_HW_VERSION, &out_res->vfe_hw_ver);

        if (safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_MASK, 0x1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0xffffffffU) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_RST_CFG, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_RST_STROBES, 1U) != TB376FC_CAM_OK) {
            status = TB376FC_CAM_ERR_MMIO;
            gCamFailStep = 87U;
        } else {
            doBarrier(ops);
            (void)pollMaskEq(ops, b + TB376FC_CAM_CSID_TOP_IRQ_STATUS, 0x1U, 0x1U, kPollLimitShort, 5U);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U);

            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_CLEAR, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_MASK, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_MASK, 0xffffffffU);
            (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_MASK, 0xffffffffU);

            /* Verified camera.ko Titan 975 CSID-Lite0 RX0 -> CSIPHY3 (phy_sel=4 -> 0x00432103, TPG=0):
             *   Write RDI0_CFG0 WITHOUT PATH_EN first (including BIT(1) format_measure_en per 975 cmn+0x0b8=1
             *   & cam_ife_csid_ver2_start 0x916b8!), SKIP RDI0_CFG1 (+0x0510), enable PATH_EN,
             *   write RDI0_TIMESTAMP_CFG = 0x9, and enable RDI0_FMT_MEAS_CFG (+0x0580 |= 0x0c, camera.ko 0x91b44). */
            const uint32_t rxCfg0      = TB376FC_CAM_CSID_RX_CFG0_PHY3_4L; /* 0x00432103 */
            const uint32_t rxCfg1      = TB376FC_CAM_CSID_RX_CFG1_ECC_EN;  /* 0x00000041 */
            const uint32_t rdiCfg0Base = (TB376FC_CAM_MIPI_DT_RAW10 << 16) | (0U << 22) |
                                         (0xfU << 12) | (0x2U << 8) | (1U << 6) |
                                         TB376FC_CAM_CSID_RDI0_CFG0_FMT_MEAS; /* 0x002bf242 */
            const uint32_t rdiCfg0En   = TB376FC_CAM_CSID_RDI0_CFG0_PATH_EN | rdiCfg0Base; /* 0x802bf242 */
            uint32_t fmCfg = 0U;
            if (safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG0, rxCfg0) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG1, rxCfg1) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0Base) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0En) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_TIMESTAMP_CFG, 0x9U) != TB376FC_CAM_OK ||
                safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_FMT_MEAS_CFG, &fmCfg) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_FMT_MEAS_CFG,
                            fmCfg | TB376FC_CAM_CSID_RDI0_FMT_MEAS_EN) != TB376FC_CAM_OK) {
                status = TB376FC_CAM_ERR_MMIO;
                gCamFailStep = 88U;
            }
        }
    }

    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 8U, out_res->vfe_hw_ver);
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        /* Rear OV13B10 4208x3120 RAW10: expanded_memory (IOVA>>8, FRAME_BYTES>>8=0xfa9b),
         * stride=5264 B (329 bus words, 16B aligned per camera.ko), WM0_IMAGE_CFG_0 = 0x0c300149 */
        const uint32_t wm0AddrHi = TB376FC_CAM_SMMU_IOVA_BASE >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        const uint32_t wm0AddrLo = TB376FC_CAM_SMMU_IOVA_BASE & UINT32_C(0xff);
        const uint32_t wm0Incr   = TB376FC_CAM_OV13B10_FRAME_BYTES >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        if (safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, 0xffffffffU) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CMD, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_MASK_0, 0xffffffffU) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_ADDR, wm0AddrHi) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_LSB, wm0AddrLo) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_FRAME_INCR, wm0Incr) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0, TB376FC_CAM_OV13B10_WM0_IMG_CFG0) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_1, 0U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2, TB376FC_CAM_OV13B10_STRIDE_BYTES) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_PACKER_CFG, 0U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PER, 0U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PAT, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_CFG, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_MAX, 0xffffffffU) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_CFG, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_SYS_CACHE_CFG, TB376FC_CAM_VFE_WM0_SYS_CACHE_VAL) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CTRL, 1U) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_REG_UPDATE_CMD, TB376FC_CAM_CSID_RDI0_RUP_AUP_MASK) != TB376FC_CAM_OK) {
            status = TB376FC_CAM_ERR_MMIO;
            gCamFailStep = 89U;
        }
        doBarrier(ops);
    }

    /* 6. Clear all stale CSID & VFE IRQs (and ZERO sticky CSID *_IRQ_CLEAR masks after IRQ_CMD=1 so
     *    subsequent IRQ_CMD strobes NEVER wipe RX/RDI0 telemetry!), then write ONLY STREAM_ON (0x0100=0x01)! */
    if (status == TB376FC_CAM_OK) {
        doCheckpoint(ops, 9U, out_res->i2c_writes_sent);
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0xffffffffU);
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, 0xffffffffU);
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_CLEAR, 0xffffffffU);
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR, 0xffffffffU);
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U);
        /* Zero sticky CSID *_IRQ_CLEAR registers immediately after IRQ_CMD=1! */
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0U);
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_CLEAR, 0U);
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR, 0U);
        /* cam_ife_csid_lite_880_buf_done_irq_reg_info has global_clear_offset=0 -> direct clear write */
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, 0xffffffffU);
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, 0U);
        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, 0xffffffffU);
        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CMD, 1U);
        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, 0U);
        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_TOP_IRQ_CLEAR_0, 0xffffffffU);
        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_TOP_IRQ_CLEAR_1, 0xffffffffU);
        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_TOP_IRQ_CMD, 1U);
        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_TOP_IRQ_CLEAR_0, 0U);
        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_TOP_IRQ_CLEAR_1, 0U);
        doBarrier(ops);

        const Tb376fcCamReg8Pair streamOnOnly[1] = {
            { TB376FC_CAM_REAR_OV13B10_REG_STREAM, UINT8_C(0x01), 0U }
        };
        uint32_t nw = 0U;
        status = tb376fc_cam_cci_write_reg16_table(
            ops, 0U, activeCciFreq, TB376FC_CAM_REAR_OV13B10_SID7,
            streamOnOnly, 1U, startNs, &nw);
        out_res->i2c_writes_sent += nw;
        if (status == TB376FC_CAM_OK) {
            streamOnSent = true;
            out_res->stream_on_sent = true;
        } else {
            gCamFailStep = 92U;
            gCamFailReg = static_cast<uint32_t>(-status);
        }
    }

    /* 7. Poll TRUE hardware full-frame completion (up to 500 ms = ~15 OV13B10 frames):
     *    - NEVER trust CSID_BUF_DONE_IRQ_STATUS (+0x008c) alone (sticky phantom 0x2 at t=0ms).
     *    - Snapshot RX/RDI0/FMT_MEAS BEFORE any clear write (zeroing RX/TOP clear masks first!).
     *    - If Frame 0 fires CAMIF_EOF while DDR sample is still 0 (empty startup frame or AUP
     *      latched on first SOF), re-arm WM0_IMAGE_ADDR + RUP|AUP and clear ONLY CAMIF_EOF (BIT 3)
     *      to capture up to 3 frames cleanly within kPollLimitDma! */
    bool dmaDone = false;
    const uint32_t wm0BaseAddr = TB376FC_CAM_SMMU_IOVA_BASE >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
    const uint32_t wm0EndAddr =
        (TB376FC_CAM_SMMU_IOVA_BASE + TB376FC_CAM_OV13B10_FRAME_BYTES) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
    uint32_t wm0CurHwm = wm0BaseAddr;
    uint32_t eofCount  = 0U;
    if (status == TB376FC_CAM_OK) {
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        const size_t midOff = (TB376FC_CAM_OV13B10_FRAME_BYTES / 2U) & ~static_cast<size_t>(0xfffU);
        for (uint32_t i = 0U; i < kPollLimitDma; ++i) {
            if ((i & 0xfU) == 0U) {
                const int grc = checkPhaseGuard(
                    ops, startNs, &out_res->peak_temp_dc, &out_res->thermal_tripped, &out_res->watchdog_tripped);
                if (grc != TB376FC_CAM_OK) {
                    status = grc;
                    break;
                }
            } else {
                const int wrc = checkWatchdogAndSleep(ops, startNs);
                if (wrc != TB376FC_CAM_OK) {
                    if (wrc == TB376FC_CAM_ERR_WATCHDOG) {
                        out_res->watchdog_tripped = true;
                    }
                    status = wrc;
                    break;
                }
            }
            uint32_t rxSt = 0U, rdi0St = 0U, bdSt = 0U, busSt0 = 0U, wma3 = 0U;
            if (safeRead32(ops, b + TB376FC_CAM_CSID_RX_IRQ_STATUS, &rxSt) != TB376FC_CAM_OK ||
                safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS, &rdi0St) != TB376FC_CAM_OK ||
                safeRead32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS, &bdSt) != TB376FC_CAM_OK ||
                safeRead32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0, &busSt0) != TB376FC_CAM_OK ||
                safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3, &wma3) != TB376FC_CAM_OK) {
                status = TB376FC_CAM_ERR_MMIO;
                break;
            }
            if (wma3 > wm0CurHwm) {
                wm0CurHwm = wma3;
            }
            const bool camifEof   = ((rdi0St & TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF) != 0U);
            const bool wmFrameEnd = (((bdSt & TB376FC_CAM_CSID_WM0_BUF_DONE_MASK) != 0U) &&
                                     (wma3 >= wm0EndAddr));
            if (camifEof || wmFrameEnd) {
                /* Wait 3 ms for final AXI write bursts, then snapshot RX/RDI0/FMT_MEAS BEFORE any clear! */
                doMsleep(ops, 3U);
                (void)safeRead32(ops, b + TB376FC_CAM_CSID_RX_IRQ_STATUS, &rxSt);
                (void)safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS, &rdi0St);
                (void)safeRead32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS, &bdSt);
                (void)safeRead32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0, &busSt0);
                (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3, &wma3);
                if (wma3 > wm0CurHwm) {
                    wm0CurHwm = wma3;
                }
                out_res->csid_rx_irq       |= rxSt;
                out_res->csid_rdi0_irq     |= rdi0St;
                out_res->csid_buf_done_irq  = bdSt;
                out_res->vfe_irq0          |= busSt0;
                uint32_t fm1 = 0U, fm2 = 0U;
                (void)safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_FMT_MEAS1, &fm1);
                (void)safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_FMT_MEAS2, &fm2);
                if (fm1 != 0U) {
                    out_res->rdi0_fmt_meas1 = fm1;
                }
                if (fm2 != 0U) {
                    out_res->rdi0_fmt_meas2 = fm2;
                }

                /* Sample start + middle 4K pages of DDR buffer to detect non-zero pixels */
                bool sawPixels = false;
                if (ops->cache_inval) {
                    ops->cache_inval(ops->ctx, dma_buf_va, 4096U);
                    ops->cache_inval(ops->ctx, dma_buf_va + midOff, 4096U);
                }
                doBarrier(ops);
                for (size_t k = 0U; k < 4096U; ++k) {
                    if (dma_buf_va[k] != 0U || dma_buf_va[midOff + k] != 0U) {
                        sawPixels = true;
                        break;
                    }
                }

                if (sawPixels || wmFrameEnd || eofCount >= 2U) {
                    out_res->dma_poll_ms = i;
                    if (bdSt != 0U) {
                        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, bdSt);
                        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, 0U);
                    }
                    if (busSt0 != 0U) {
                        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, busSt0);
                        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CMD, 1U);
                        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, 0U);
                    }
                    dmaDone = true;
                    break;
                }

                /* Frame 0/1 EOF had 0 pixels in DDR: re-arm WM0 address + RUP|AUP & clear ONLY CAMIF_EOF! */
                eofCount += 1U;
                (void)safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_ADDR, wm0BaseAddr);
                (void)safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_LSB, 0U);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_REG_UPDATE_CMD, TB376FC_CAM_CSID_RDI0_RUP_AUP_MASK);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0U);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, 0U);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_CLEAR, 0U);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR, TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR, 0U);
                doBarrier(ops);
            }
            doMsleep(ops, 1U);
        }
        if (status == TB376FC_CAM_OK && !dmaDone) {
            out_res->dma_poll_ms = kPollLimitDma;
            gCamFailStep = 93U;
            status = TB376FC_CAM_ERR_DMA_TIMEOUT;
        }
    }

    /* 8. Snapshot CSIPHY3 / CSID-Lite0 / RDI0_FMT_MEAS1..2 / VFE-Lite0 WM0 + Bus Violation + OV13B10 0x0100/0x4800
     *    IMMEDIATELY BEFORE checkpoint sleep & teardown (ONLY when GDSC + IFE clocks ON!) */
    if (gdscEnabled && ifeClocksEnabled) {
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        uint32_t rxSnap = 0U, rdi0Snap = 0U, fm1Snap = 0U, fm2Snap = 0U, busSnap = 0U;
        (void)safeRead32(ops, b + TB376FC_CAM_CSID_RX_IRQ_STATUS, &rxSnap);
        (void)safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS, &rdi0Snap);
        (void)safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_FMT_MEAS1, &fm1Snap);
        (void)safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_FMT_MEAS2, &fm2Snap);
        out_res->csid_rx_irq   |= rxSnap;
        out_res->csid_rdi0_irq |= rdi0Snap;
        if (out_res->rdi0_fmt_meas1 == 0U) {
            out_res->rdi0_fmt_meas1 = fm1Snap;
        }
        if (out_res->rdi0_fmt_meas2 == 0U) {
            out_res->rdi0_fmt_meas2 = fm2Snap;
        }
        if (out_res->csid_buf_done_irq == 0U) {
            (void)safeRead32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS, &out_res->csid_buf_done_irq);
        }
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0, &busSnap);
        out_res->vfe_irq0 |= busSnap;
        uint32_t busViol = 0U, imgViol = 0U, curAddr = 0U;
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_BUS_VIOL_STATUS, &busViol);
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_BUS_IMG_VIOL_STATUS, &imgViol);
        out_res->vfe_bus_viol = (busViol & 0xffffU) | ((imgViol & 0xffffU) << 16);
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0, &out_res->wm0_addr_status);
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS1, &out_res->wm0_addr_status1);
        (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3, &curAddr);
        out_res->wm0_cur_addr = (curAddr > wm0CurHwm) ? curAddr : wm0CurHwm;
        (void)safeRead32(ops, TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRM_COMMON_EN_OFF, &out_res->crm_en_rb);
        (void)safeRead32(ops, TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_CURR_OL_OFF, &out_res->crm_ol_rb);
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CPHY_RX_RCGR + 4ULL, &out_res->cphy_rcgr_rb);
        (void)safeRead32(ops, TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CAMNOC_RT_AXI_RCGR + 4ULL, &out_res->camnoc_rcgr_rb);
        if (csiphyEnabled) {
            (void)safeRead32(ops, TB376FC_CAM_CSIPHY3_BASE + TB376FC_CAM_CSIPHY_REG_STATUS_0, &out_res->csiphy_status[0]);
            (void)safeRead32(ops, TB376FC_CAM_CSIPHY3_BASE + TB376FC_CAM_CSIPHY_REG_STATUS_1, &out_res->csiphy_status[1]);
            (void)safeRead32(ops, TB376FC_CAM_CSIPHY3_BASE + TB376FC_CAM_CSIPHY_REG_STATUS_2, &out_res->csiphy_status[2]);
        }
        if (streamOnSent) {
            uint16_t r0100 = 0U, r4800 = 0U;
            (void)tb376fc_cam_cci_read_reg16(
                ops, 0U, activeCciFreq, TB376FC_CAM_REAR_OV13B10_SID7,
                TB376FC_CAM_REAR_OV13B10_REG_STREAM, &r0100, startNs);
            (void)tb376fc_cam_cci_read_reg16(
                ops, 0U, activeCciFreq, TB376FC_CAM_REAR_OV13B10_SID7,
                TB376FC_CAM_REAR_OV13B10_REG_MIPI00, &r4800, startNs);
            out_res->sensor_ctrl_rb =
                (static_cast<uint32_t>((r0100 >> 8) & 0xffU) << 8) |
                static_cast<uint32_t>((r4800 >> 8) & 0xffU);
        }
    }
    if (streamOnSent) {
        doCheckpoint(ops, 10U, out_res->i2c_writes_sent);
    }
    doCheckpoint(ops, 11U, dmaDone ? 1U : static_cast<uint32_t>(-status));

    /* 9. MANDATORY CLEAN TEARDOWN ORDER:
     *    streamOff (0x0100=0x00) -> 5 ms -> stop WM0/RDI0/CSID -> reset CSIPHY3 -> unbind SMMU -> powerDown Rear -> force audit */
    if (streamOnSent) {
        const Tb376fcCamReg8Pair stopPair[1] = {
            { TB376FC_CAM_REAR_OV13B10_REG_STREAM, UINT8_C(0x00), 0U }
        };
        uint32_t nw = 0U;
        if (cciWriteTableImpl(
                ops, 0U, activeCciFreq, TB376FC_CAM_REAR_OV13B10_SID7,
                stopPair, 1U, startNs, true, kPollLimitShort, &nw) == TB376FC_CAM_OK && nw == 1U) {
            out_res->stream_off_sent = true;
            out_res->i2c_writes_sent += 1U;
        }
        doMsleep(ops, 5U);
    }

    if (gdscEnabled && ifeClocksEnabled) {
        (void)safeWrite32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_CFG, 0U);
        (void)safeWrite32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RDI0_CTRL, 0U);
        (void)safeWrite32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_CTRL, 0U);
        if (csiphyEnabled) {
            quiesceCsiphyQuiet(ops, TB376FC_CAM_CSIPHY3_BASE);
        }
        doBarrier(ops);
    }

    if (out_res->smmu.valid) {
        (void)tb376fc_cam_smmu_unbind(ops, &out_res->smmu);
        out_res->smmu_fsr_clean =
            ((out_res->smmu.cb_fsr & TB376FC_CAM_SMMU_CB_FSR_FAULT_MASK) == 0U) &&
            (out_res->smmu.sgfsr == 0U);
    }

    if (sensorPowered) {
        powerDownRearExact(ops, rails);
    }

    doCheckpoint(ops, 12U, 0U);
    const int auditRc = tb376fc_cam_force_shutdown_and_audit(ops, rails, &out_res->shutdown);

    /* 10. Invalidate DMA buffer cache & compute 13MP RAW10 pixel/luma/CRC-32 stats (hardware is now OFF!) */
    if (dmaDone || (out_res->wm0_cur_addr != 0U && out_res->wm0_cur_addr != wm0BaseAddr)) {
        if (ops->cache_inval) {
            ops->cache_inval(ops->ctx, dma_buf_va, TB376FC_CAM_OV13B10_FRAME_BYTES);
        }
        doBarrier(ops);
        tb376fc_cam_compute_raw10_stats(
            dma_buf_va,
            TB376FC_CAM_OV13B10_WIDTH_PX,
            TB376FC_CAM_OV13B10_HEIGHT_PX,
            TB376FC_CAM_OV13B10_STRIDE_BYTES,
            &out_res->frame);
    }

    if (status == TB376FC_CAM_OK) {
        if (!out_res->smmu_fsr_clean) {
            status = TB376FC_CAM_ERR_SMMU;
        } else if (out_res->frame.nonzero_pixels == 0U) {
            status = TB376FC_CAM_ERR_DMA_TIMEOUT;
        } else if (auditRc != TB376FC_CAM_OK) {
            status = auditRc;
        }
    }
    if (status == TB376FC_CAM_ERR_WATCHDOG) {
        out_res->watchdog_tripped = true;
    } else if (status == TB376FC_CAM_ERR_THERMAL) {
        out_res->thermal_tripped = true;
    }
    out_res->status = status;
    return status;
}

/* ============================================================================
 * 4-Buffer Continuous IFE-Lite0 RDI Stream Ring & Self-Test Engine
 * ============================================================================ */

namespace {

static uint32_t camCalcPtPoolBytesForPayloadPages(size_t payloadPages) {
    /* 1 L1 + 1 L2 + ceil(payloadPages / 512) L3 + 2 spare pages, rounded to 16 KiB */
    const uint32_t l3Pages = static_cast<uint32_t>((payloadPages + 511U) / 512U);
    uint32_t totalPages = 4U + l3Pages;
    totalPages = (totalPages + 3U) & ~3U;
    uint32_t bytes = totalPages * 4096U;
    if (bytes < TB376FC_CAM_SMMU_PT_POOL_BYTES) {
        bytes = TB376FC_CAM_SMMU_PT_POOL_BYTES;
    }
    if (bytes > TB376FC_CAM_RING_PT_POOL_MAX_BYTES) {
        bytes = TB376FC_CAM_RING_PT_POOL_MAX_BYTES;
    }
    return bytes;
}

static void streamClearAllIrqsZeroSticky(const Tb376fcCamHwOps *ops) {
    const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0xffffffffU);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, 0xffffffffU);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_CLEAR, 0xffffffffU);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR, 0xffffffffU);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U);
    /* Zero sticky CSID *_IRQ_CLEAR masks immediately after IRQ_CMD=1 */
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0U);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_CLEAR, 0U);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR, 0U);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, 0xffffffffU);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, 0U);
    (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, 0xffffffffU);
    (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CMD, 1U);
    (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, 0U);
    (void)safeWrite32(ops, b + TB376FC_CAM_VFE_TOP_IRQ_CLEAR_0, 0xffffffffU);
    (void)safeWrite32(ops, b + TB376FC_CAM_VFE_TOP_IRQ_CLEAR_1, 0xffffffffU);
    (void)safeWrite32(ops, b + TB376FC_CAM_VFE_TOP_IRQ_CMD, 1U);
    (void)safeWrite32(ops, b + TB376FC_CAM_VFE_TOP_IRQ_CLEAR_0, 0U);
    (void)safeWrite32(ops, b + TB376FC_CAM_VFE_TOP_IRQ_CLEAR_1, 0U);
    doBarrier(ops);
}

static void streamMarkSlotBusy(const Tb376fcCamHwOps *ops, const Tb376fcCamStreamCtx *ctx, uint32_t slotIdx) {
    if (!ctx || ctx->ring_va == nullptr) {
        return;
    }
    const uint32_t idx = slotIdx % TB376FC_CAM_IPC_RING_SLOTS;
    Tb376fcCamIpcRingHeader *hdr = reinterpret_cast<Tb376fcCamIpcRingHeader *>(ctx->ring_va);
    if ((hdr->slot_gen[idx] & 1U) == 0U) {
        hdr->slot_gen[idx] += 1U; /* odd = active DMA in progress */
        doBarrier(ops);
    }
}

static uint64_t streamIncFramesDropped(Tb376fcCamStreamCtx *ctx) {
    const uint64_t nextDrop = __atomic_load_n(&ctx->frames_dropped, __ATOMIC_RELAXED) + 1ULL;
    __atomic_store_n(&ctx->frames_dropped, nextDrop, __ATOMIC_RELEASE);
    if (ctx->ring_va != nullptr) {
        Tb376fcCamIpcRingHeader *hdr = reinterpret_cast<Tb376fcCamIpcRingHeader *>(ctx->ring_va);
        hdr->frames_dropped = nextDrop;
    }
    return nextDrop;
}

static int streamArmWm0Slot(
    const Tb376fcCamHwOps *ops,
    const Tb376fcCamStreamCtx *ctx,
    uint32_t slotIdx,
    bool markOddNow = false) {
    const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
    const uint32_t idx = slotIdx % TB376FC_CAM_IPC_RING_SLOTS;
    if (markOddNow) {
        streamMarkSlotBusy(ops, ctx, idx);
    }
    const uint32_t iova = ctx->slot_iovas[idx];
    const uint32_t addrHi = iova >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
    const uint32_t addrLo = iova & UINT32_C(0xff);
    if (safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_ADDR, addrHi) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_LSB, addrLo) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CSID_REG_UPDATE_CMD, TB376FC_CAM_CSID_RDI0_RUP_AUP_MASK) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    doBarrier(ops);
    return TB376FC_CAM_OK;
}

static void streamClearCsidBits(
    const Tb376fcCamHwOps *ops,
    uint32_t rdiBits,
    uint32_t bdBits,
    uint32_t rxBits) {
    const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0U);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, bdBits);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_CLEAR, rxBits);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR, rdiBits);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U);
    /* Zero sticky CSID *_IRQ_CLEAR masks immediately after IRQ_CMD=1 */
    if (bdBits != 0U) {
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR, 0U);
    }
    if (rxBits != 0U) {
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_CLEAR, 0U);
    }
    if (rdiBits != 0U) {
        (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR, 0U);
    }
    doBarrier(ops);
}

static int streamReadSmmuFsr(const Tb376fcCamHwOps *ops, const Tb376fcCamStreamCtx *ctx, uint32_t *outFsr) {
    if (!outFsr) {
        return TB376FC_CAM_ERR_ARG;
    }
    *outFsr = 0U;
    if (!ctx->smmu.valid || ctx->smmu.cb_index < 0) {
        return TB376FC_CAM_OK;
    }
    const uint64_t cbBase = TB376FC_CAM_APPS_SMMU_BASE +
        ((static_cast<uint64_t>(ctx->smmu.global_pages) + static_cast<uint64_t>(ctx->smmu.cb_index)) *
         ctx->smmu.page_size);
    uint32_t fsr = 0U;
    const int rc = safeRead32(ops, cbBase + TB376FC_CAM_SMMU_CB_FSR, &fsr);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    *outFsr = fsr;
    return ((fsr & TB376FC_CAM_SMMU_CB_FSR_FAULT_MASK) == 0U) ? TB376FC_CAM_OK : TB376FC_CAM_ERR_SMMU;
}

static uint32_t streamExpLinesToUs(uint32_t lines, uint32_t lineTimeNs) {
    if (lines == 0U || lineTimeNs == 0U) {
        return 0U;
    }
    return static_cast<uint32_t>((static_cast<uint64_t>(lines) * static_cast<uint64_t>(lineTimeNs)) / UINT64_C(1000));
}

}  // namespace

extern "C" int tb376fc_cam_ipc_resolve_mode(
    const Tb376fcCamIpcModeReq *req,
    Tb376fcCamIpcModeResp *out_resp,
    uint32_t *out_pt_pool_bytes) {
    if (!req || !out_resp) {
        return TB376FC_CAM_ERR_ARG;
    }
    tb376fc_cam_zero_volatile(out_resp, sizeof(*out_resp));
    out_resp->abi_version = TB376FC_CAM_IPC_ABI_VERSION;

    if (req->abi_version != 0U && req->abi_version != TB376FC_CAM_IPC_ABI_VERSION) {
        out_resp->status = TB376FC_CAM_ERR_ARG;
        return TB376FC_CAM_ERR_ARG;
    }
    if (req->sensor_slot > TB376FC_CAM_SLOT_TPG ||
        req->mode_id > TB376FC_CAM_MODE_CROP_16X9) {
        out_resp->status = TB376FC_CAM_ERR_ARG;
        return TB376FC_CAM_ERR_ARG;
    }
    const uint32_t fps = (req->fps_num == 15U) ? 15U : 30U;
    const uint32_t allowedFlags = req->flags & TB376FC_CAM_IPC_FLAG_COLOR_BAR;

    Tb376fcCamIpcModeDesc *m = &out_resp->mode;
    m->sensor_slot  = req->sensor_slot;
    m->mode_id      = req->mode_id;
    m->pixel_format = TB376FC_CAM_PIXFMT_MIPI_RAW10;
    /* Verified against TB376FC stock vendor_a sensormodule bins + camera.qcom.so TranslateColorFilterArrangement LUT:
     *   - Rear OV13B10 (Q-Tech/TXD): colorFilterArrangement=1 -> LUT[0]=3 -> ANDROID_BGGR (3)
     *   - Front Sunwin GC08A8:       colorFilterArrangement=4 -> LUT[3]=0 -> ANDROID_RGGB (0)
     *   - TPG13 synthetic color bar: RGGB (0). */
    m->bayer_order  = (req->sensor_slot == TB376FC_CAM_SLOT_REAR)
        ? TB376FC_CAM_BAYER_BGGR
        : TB376FC_CAM_BAYER_RGGB;
    m->fps_num      = fps;
    m->fps_den      = 1U;
    m->black_level  = TB376FC_CAM_IPC_BLACK_LEVEL_RAW10;
    m->white_level  = TB376FC_CAM_IPC_WHITE_LEVEL_RAW10;
    m->flags        = allowedFlags;

    uint32_t slotStride = 0U;
    if (req->sensor_slot == TB376FC_CAM_SLOT_FRONT) {
        m->mode_id              = TB376FC_CAM_MODE_FULL_4X3;
        m->raw_width            = TB376FC_CAM_IPC_FRONT_RAW_W;
        m->raw_height           = TB376FC_CAM_IPC_FRONT_RAW_H;
        m->raw_stride           = TB376FC_CAM_IPC_FRONT_RAW_STRIDE;
        m->raw_frame_bytes      = TB376FC_CAM_IPC_FRONT_FRAME_BYTES;
        m->preferred_out_width  = TB376FC_CAM_IPC_FRONT_OUT_W;
        m->preferred_out_height = TB376FC_CAM_IPC_FRONT_OUT_H;
        m->sensor_roll_deg      = 270U;
        slotStride              = TB376FC_CAM_IPC_FRONT_SLOT_STRIDE;
        out_resp->sensor_id     = TB376FC_CAM_IPC_SENSOR_ID_GC08A8;
    } else if (req->sensor_slot == TB376FC_CAM_SLOT_REAR) {
        m->raw_width       = TB376FC_CAM_IPC_REAR_RAW_W;
        m->raw_stride      = TB376FC_CAM_IPC_REAR_RAW_STRIDE;
        m->sensor_roll_deg = 90U;
        out_resp->sensor_id = TB376FC_CAM_IPC_SENSOR_ID_OV13B10_QTECH;
        if (req->mode_id == TB376FC_CAM_MODE_CROP_16X9) {
            m->raw_height           = TB376FC_CAM_IPC_REAR_16X9_RAW_H;
            m->raw_frame_bytes      = TB376FC_CAM_IPC_REAR_16X9_BYTES;
            m->preferred_out_width  = TB376FC_CAM_IPC_REAR_16X9_OUT_W;
            m->preferred_out_height = TB376FC_CAM_IPC_REAR_16X9_OUT_H;
            slotStride              = TB376FC_CAM_IPC_REAR_16X9_SLOT;
        } else {
            m->raw_height           = TB376FC_CAM_IPC_REAR_4X3_RAW_H;
            m->raw_frame_bytes      = TB376FC_CAM_IPC_REAR_4X3_BYTES;
            m->preferred_out_width  = TB376FC_CAM_IPC_REAR_4X3_OUT_W;
            m->preferred_out_height = TB376FC_CAM_IPC_REAR_4X3_OUT_H;
            slotStride              = TB376FC_CAM_IPC_REAR_4X3_SLOT;
        }
    } else {
        m->mode_id              = TB376FC_CAM_MODE_FULL_4X3;
        m->raw_width            = TB376FC_CAM_IPC_TPG_RAW_W;
        m->raw_height           = TB376FC_CAM_IPC_TPG_RAW_H;
        m->raw_stride           = TB376FC_CAM_IPC_TPG_RAW_STRIDE;
        m->raw_frame_bytes      = TB376FC_CAM_IPC_TPG_FRAME_BYTES;
        m->preferred_out_width  = TB376FC_CAM_IPC_TPG_RAW_W;
        m->preferred_out_height = TB376FC_CAM_IPC_TPG_RAW_H;
        m->sensor_roll_deg      = 0U;
        slotStride              = TB376FC_CAM_IPC_TPG_SLOT_STRIDE;
        out_resp->sensor_id     = TB376FC_CAM_IPC_SENSOR_ID_TPG13;
    }

    const uint32_t payloadTotal = slotStride * TB376FC_CAM_IPC_RING_SLOTS;
    out_resp->slot_count        = TB376FC_CAM_IPC_RING_SLOTS;
    out_resp->header_bytes      = TB376FC_CAM_IPC_RING_HEADER_BYTES;
    out_resp->slot_stride_bytes = slotStride;
    out_resp->ring_total_bytes  = TB376FC_CAM_IPC_RING_HEADER_BYTES + payloadTotal;
    out_resp->status            = TB376FC_CAM_OK;

    if (out_pt_pool_bytes) {
        *out_pt_pool_bytes = camCalcPtPoolBytesForPayloadPages(static_cast<size_t>(payloadTotal >> 12));
    }
    return TB376FC_CAM_OK;
}

extern "C" int tb376fc_cam_validate_mode_layout(
    const Tb376fcCamIpcModeResp *resp,
    uint32_t req_pt_pool_bytes,
    size_t avail_ring_bytes,
    size_t avail_pt_bytes) {
    if (!resp) {
        return TB376FC_CAM_ERR_ARG;
    }
    const Tb376fcCamIpcModeDesc *m = &resp->mode;
    if (m->raw_width < 4U || m->raw_height < 2U ||
        (m->raw_width & 3U) != 0U || (m->raw_height & 1U) != 0U) {
        return TB376FC_CAM_ERR_ARG;
    }
    const uint64_t minRowBytes = (static_cast<uint64_t>(m->raw_width) * UINT64_C(5)) / UINT64_C(4);
    const uint64_t minStride = (minRowBytes + UINT64_C(15)) & ~UINT64_C(15);
    if (static_cast<uint64_t>(m->raw_stride) < minStride ||
        (m->raw_stride & 15U) != 0U) {
        return TB376FC_CAM_ERR_ARG;
    }
    /* VFE-Lite0 WM0_IMAGE_CFG_0 encodes width in 16-byte bus words [15:0] and height [31:16]. */
    if ((m->raw_stride >> 4) > UINT32_C(0xffff) || m->raw_height > UINT32_C(0xffff)) {
        return TB376FC_CAM_ERR_ARG;
    }
    const uint64_t frameBytes = static_cast<uint64_t>(m->raw_stride) * static_cast<uint64_t>(m->raw_height);
    if (frameBytes == 0ULL || frameBytes > UINT32_MAX ||
        static_cast<uint32_t>(frameBytes) != m->raw_frame_bytes) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (resp->slot_count != TB376FC_CAM_IPC_RING_SLOTS ||
        resp->header_bytes != TB376FC_CAM_IPC_RING_HEADER_BYTES) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (resp->slot_stride_bytes < m->raw_frame_bytes ||
        (resp->slot_stride_bytes & UINT32_C(0x3fff)) != 0U) {
        return TB376FC_CAM_ERR_ARG;
    }
    const uint64_t ringTotal = static_cast<uint64_t>(resp->header_bytes) +
        (static_cast<uint64_t>(resp->slot_count) * static_cast<uint64_t>(resp->slot_stride_bytes));
    if (ringTotal > UINT32_MAX || static_cast<uint32_t>(ringTotal) != resp->ring_total_bytes) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (req_pt_pool_bytes == 0U ||
        req_pt_pool_bytes > TB376FC_CAM_RING_PT_POOL_MAX_BYTES ||
        (req_pt_pool_bytes & UINT32_C(0xfff)) != 0U) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (avail_ring_bytes < static_cast<size_t>(resp->ring_total_bytes) ||
        (avail_ring_bytes & static_cast<size_t>(0xfffU)) != 0U ||
        avail_pt_bytes < static_cast<size_t>(req_pt_pool_bytes)) {
        return TB376FC_CAM_ERR_ARG;
    }
    return TB376FC_CAM_OK;
}

extern "C" int tb376fc_cam_ipc_select_mode_for_ring(
    uint32_t sensor_slot,
    uint32_t requested_mode_id,
    uint32_t fps_num,
    uint32_t flags,
    size_t avail_ring_bytes,
    size_t avail_pt_bytes,
    Tb376fcCamIpcModeResp *out_resp,
    uint32_t *out_pt_pool_bytes,
    bool *out_fell_back) {
    if (!out_resp) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (out_fell_back) {
        *out_fell_back = false;
    }

    Tb376fcCamIpcModeReq req;
    tb376fc_cam_zero_volatile(&req, sizeof(req));
    req.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
    req.sensor_slot = sensor_slot;
    req.mode_id     = requested_mode_id;
    req.fps_num     = fps_num;
    req.flags       = flags;

    uint32_t ptBytes = 0U;
    int rc = tb376fc_cam_ipc_resolve_mode(&req, out_resp, &ptBytes);
    if (rc != TB376FC_CAM_OK) {
        return rc;
    }
    if (tb376fc_cam_validate_mode_layout(out_resp, ptBytes, avail_ring_bytes, avail_pt_bytes) == TB376FC_CAM_OK) {
        if (out_pt_pool_bytes) {
            *out_pt_pool_bytes = ptBytes;
        }
        return TB376FC_CAM_OK;
    }

    /* Fallback: if Rear full-sensor 4208x3120 (16.4 MB/slot, 98.6 MB ring) exceeds caller's
     * available ring/PT capacity, step down cleanly to verified Rear 4208x2368 16:9 crop
     * (12.47 MB/slot, 74.8 MB ring, 152 KiB SMMU PT pool). */
    if (sensor_slot == TB376FC_CAM_SLOT_REAR && requested_mode_id == TB376FC_CAM_MODE_FULL_4X3) {
        req.mode_id = TB376FC_CAM_MODE_CROP_16X9;
        uint32_t fbPt = 0U;
        Tb376fcCamIpcModeResp fbResp;
        rc = tb376fc_cam_ipc_resolve_mode(&req, &fbResp, &fbPt);
        if (rc == TB376FC_CAM_OK &&
            tb376fc_cam_validate_mode_layout(&fbResp, fbPt, avail_ring_bytes, avail_pt_bytes) == TB376FC_CAM_OK) {
            camCopyVolatile(out_resp, &fbResp, sizeof(fbResp));
            if (out_pt_pool_bytes) {
                *out_pt_pool_bytes = fbPt;
            }
            if (out_fell_back) {
                *out_fell_back = true;
            }
            return TB376FC_CAM_OK;
        }
    }

    out_resp->status = TB376FC_CAM_ERR_ARG;
    return TB376FC_CAM_ERR_ARG;
}

extern "C" void tb376fc_cam_ipc_default_ae_for_slot(
    uint32_t sensor_slot,
    uint32_t *out_exp_lines,
    uint32_t *out_gain_x256) {
    uint32_t exp  = TB376FC_CAM_GC08A8_DEFAULT_EXP;
    uint32_t gain = TB376FC_CAM_GC08A8_DEFAULT_GAIN;
    if (sensor_slot == TB376FC_CAM_SLOT_REAR) {
        exp  = TB376FC_CAM_OV13B10_DEFAULT_EXP;
        gain = TB376FC_CAM_OV13B10_DEFAULT_GAIN;
    } else if (sensor_slot == TB376FC_CAM_SLOT_TPG) {
        exp  = 480U;
        gain = 256U;
    }
    if (out_exp_lines) {
        *out_exp_lines = exp;
    }
    if (out_gain_x256) {
        *out_gain_x256 = gain;
    }
}

extern "C" void tb376fc_cam_ipc_stage_pending_ae(
    const Tb376fcCamIpcAeGainResp *clamped,
    uint32_t req_flags,
    Tb376fcCamIpcAeGainReq *out_pending) {
    if (!clamped || !out_pending) {
        return;
    }
    tb376fc_cam_zero_volatile(out_pending, sizeof(*out_pending));
    out_pending->abi_version    = TB376FC_CAM_IPC_ABI_VERSION;
    out_pending->exposure_lines = clamped->applied_exposure_lines;
    out_pending->exposure_us    = 0U;
    out_pending->gain_x256      = clamped->applied_gain_x256;
    out_pending->flags          = req_flags;
}

extern "C" int tb376fc_cam_ipc_clamp_ae_gain(
    uint32_t sensor_slot,
    uint32_t cur_exp_lines,
    uint32_t cur_gain_x256,
    uint32_t vts_lines,
    const Tb376fcCamIpcAeGainReq *req,
    Tb376fcCamIpcAeGainResp *out_resp) {
    if (!req || !out_resp || sensor_slot > TB376FC_CAM_SLOT_TPG) {
        return TB376FC_CAM_ERR_ARG;
    }
    tb376fc_cam_zero_volatile(out_resp, sizeof(*out_resp));
    out_resp->abi_version = TB376FC_CAM_IPC_ABI_VERSION;
    if (req->abi_version != 0U && req->abi_version != TB376FC_CAM_IPC_ABI_VERSION) {
        out_resp->status = TB376FC_CAM_ERR_ARG;
        return TB376FC_CAM_ERR_ARG;
    }

    uint32_t minExp = TB376FC_CAM_GC08A8_MIN_EXP;
    uint32_t maxExp = TB376FC_CAM_GC08A8_MAX_EXP;
    uint32_t minGain = TB376FC_CAM_GC08A8_MIN_GAIN_X256;
    uint32_t maxGain = TB376FC_CAM_GC08A8_MAX_GAIN_X256;
    uint32_t lineNs = TB376FC_CAM_GC08A8_LINE_TIME_NS;
    uint32_t vts = vts_lines;

    if (sensor_slot == TB376FC_CAM_SLOT_REAR) {
        minExp  = TB376FC_CAM_OV13B10_MIN_EXP;
        minGain = TB376FC_CAM_OV13B10_MIN_GAIN_X256;
        maxGain = TB376FC_CAM_OV13B10_MAX_GAIN_X256;
        lineNs  = TB376FC_CAM_OV13B10_LINE_TIME_NS;
        if (vts < TB376FC_CAM_OV13B10_VTS_30FPS) {
            vts = TB376FC_CAM_OV13B10_VTS_30FPS;
        }
        maxExp = (vts > 8U) ? (vts - 8U) : minExp;
    } else if (sensor_slot == TB376FC_CAM_SLOT_FRONT) {
        if (vts < TB376FC_CAM_GC08A8_VTS_30FPS) {
            vts = TB376FC_CAM_GC08A8_VTS_30FPS;
        }
        maxExp = (vts > 16U) ? (vts - 16U) : minExp;
    } else {
        vts    = 512U;
        minExp = 4U;
        maxExp = 496U;
        lineNs = 65104U;
    }

    uint32_t exp = cur_exp_lines;
    if (req->exposure_lines != 0U) {
        exp = req->exposure_lines;
    } else if (req->exposure_us != 0U) {
        const uint64_t num = (static_cast<uint64_t>(req->exposure_us) * UINT64_C(1000)) + (lineNs / 2U);
        const uint64_t q = num / static_cast<uint64_t>(lineNs);
        exp = (q > UINT64_C(0x00ffffff)) ? UINT32_C(0x00ffffff) : static_cast<uint32_t>(q);
    }
    if (exp < minExp) {
        exp = minExp;
    }
    if (exp > maxExp) {
        exp = maxExp;
    }

    uint32_t gain = (req->gain_x256 != 0U) ? req->gain_x256 : cur_gain_x256;
    if (gain < minGain) {
        gain = minGain;
    }
    if (gain > maxGain) {
        gain = maxGain;
    }

    out_resp->status                 = TB376FC_CAM_OK;
    out_resp->applied_exposure_lines = exp;
    out_resp->applied_exposure_us    = streamExpLinesToUs(exp, lineNs);
    out_resp->applied_gain_x256      = gain;
    out_resp->min_exposure_lines     = minExp;
    out_resp->max_exposure_lines     = maxExp;
    out_resp->min_gain_x256          = minGain;
    out_resp->max_gain_x256          = maxGain;
    out_resp->line_time_ns           = lineNs;
    out_resp->vts_lines              = vts;
    return TB376FC_CAM_OK;
}

extern "C" void tb376fc_cam_stream_touch_activity(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamStreamCtx *ctx) {
    if (!ops || !ctx) {
        return;
    }
    const uint64_t nowNs = doNowNs(ops);
    const uint64_t curNs = __atomic_load_n(&ctx->last_activity_ns, __ATOMIC_RELAXED);
    if (nowNs >= curNs) {
        __atomic_store_n(&ctx->last_activity_ns, nowNs, __ATOMIC_RELEASE);
    }
}

extern "C" int tb376fc_cam_stream_open(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    const Tb376fcCamIpcOpenReq *req,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint8_t *ring_va,
    uint64_t ring_pa,
    const uint64_t *ring_page_pas,
    size_t ring_bytes,
    Tb376fcCamStreamCtx *ctx) {
    if (!ops || !rails || !req || !pt_pool_va || !ring_va || !ctx) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (ctx->active) {
        return TB376FC_CAM_ERR_BUSY;
    }

    Tb376fcCamIpcModeReq mreq;
    tb376fc_cam_zero_volatile(&mreq, sizeof(mreq));
    mreq.abi_version = req->abi_version;
    mreq.sensor_slot = req->sensor_slot;
    mreq.mode_id     = req->mode_id;
    mreq.fps_num     = req->fps_num;
    mreq.flags       = req->flags;

    Tb376fcCamIpcModeResp mresp;
    uint32_t needPtBytes = 0U;
    int status = tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &needPtBytes);
    if (status != TB376FC_CAM_OK) {
        return status;
    }
    status = tb376fc_cam_validate_mode_layout(&mresp, needPtBytes, ring_bytes, pt_pool_bytes);
    if (status != TB376FC_CAM_OK) {
        return status;
    }

    tb376fc_cam_zero_volatile(ctx, sizeof(*ctx));
    gCamFailStep = 0U;
    gCamFailReg  = 0U;
    ctx->smmu.smr_slot = -1;
    ctx->smmu.cb_index = -1;
    ctx->ring_va = ring_va;
    ctx->slot_stride_bytes = mresp.slot_stride_bytes;
    ctx->ring_total_bytes  = mresp.ring_total_bytes;
    camCopyVolatile(&ctx->mode, &mresp.mode, sizeof(ctx->mode));
    rails->flash_current_ma = TB376FC_CAM_FLASH_LOCKED_MA;

    /* Validate PT pool & every 4K page of the ring against forbidden PAs */
    if (tb376fc_cam_is_forbidden_pa(pt_pool_pa, static_cast<uint64_t>(pt_pool_bytes))) {
        ctx->last_error = TB376FC_CAM_ERR_FORBIDDEN_PA;
        return TB376FC_CAM_ERR_FORBIDDEN_PA;
    }
    const size_t totalPages = static_cast<size_t>(mresp.ring_total_bytes >> 12);
    const size_t hdrPages   = static_cast<size_t>(TB376FC_CAM_IPC_RING_HEADER_BYTES >> 12); /* 4 x 4K */
    const size_t payloadPages = totalPages - hdrPages;
    if (ring_page_pas != nullptr) {
        for (size_t p = 0U; p < totalPages; ++p) {
            if ((ring_page_pas[p] & 0xfffULL) != 0ULL) {
                ctx->last_error = TB376FC_CAM_ERR_ARG;
                return TB376FC_CAM_ERR_ARG;
            }
            if (tb376fc_cam_is_forbidden_pa(ring_page_pas[p], 4096ULL)) {
                ctx->last_error = TB376FC_CAM_ERR_FORBIDDEN_PA;
                return TB376FC_CAM_ERR_FORBIDDEN_PA;
            }
        }
    } else if (tb376fc_cam_is_forbidden_pa(ring_pa, static_cast<uint64_t>(mresp.ring_total_bytes))) {
        ctx->last_error = TB376FC_CAM_ERR_FORBIDDEN_PA;
        return TB376FC_CAM_ERR_FORBIDDEN_PA;
    }

    const uint64_t startNs = doNowNs(ops);
    ctx->open_ns          = startNs;
    ctx->last_frame_ns    = startNs;
    ctx->last_activity_ns = startNs;
    ctx->last_thermal_ns  = startNs;
    ctx->active_cci_freq  = TB376FC_CAM_CCI_FREQ_1M;

    status = checkPhaseGuard(
        ops, startNs, &ctx->peak_temp_dc, &ctx->thermal_tripped, &ctx->watchdog_tripped);
    if (status != TB376FC_CAM_OK) {
        ctx->last_error = status;
        return status;
    }

    /* Setup slot offsets (VA) & IOVAs (ONLY payload slots mapped in SMMU; header page stays unmapped!) */
    for (uint32_t s = 0U; s < TB376FC_CAM_IPC_RING_SLOTS; ++s) {
        ctx->slot_offsets[s] = TB376FC_CAM_IPC_RING_HEADER_BYTES + (s * ctx->slot_stride_bytes);
        ctx->slot_iovas[s]   = TB376FC_CAM_SMMU_IOVA_BASE + (s * ctx->slot_stride_bytes);
    }

    /* Initialize 16 KiB RingHeader + zero/clean first & middle 4K sample pages of every slot */
    tb376fc_cam_zero_volatile(ring_va, TB376FC_CAM_IPC_RING_HEADER_BYTES);
    Tb376fcCamIpcRingHeader *hdr = reinterpret_cast<Tb376fcCamIpcRingHeader *>(ring_va);
    hdr->magic             = TB376FC_CAM_IPC_RING_MAGIC;
    hdr->abi_version       = TB376FC_CAM_IPC_ABI_VERSION;
    hdr->slot_count        = TB376FC_CAM_IPC_RING_SLOTS;
    hdr->header_bytes      = TB376FC_CAM_IPC_RING_HEADER_BYTES;
    hdr->slot_stride_bytes = ctx->slot_stride_bytes;
    hdr->ring_total_bytes  = ctx->ring_total_bytes;
    hdr->active_state      = TB376FC_CAM_RING_STATE_CLOSED;
    camCopyVolatile(&hdr->mode, &ctx->mode, sizeof(hdr->mode));

    const size_t midOff = (ctx->mode.raw_frame_bytes / 2U) & ~static_cast<size_t>(0xfffU);
    for (uint32_t s = 0U; s < TB376FC_CAM_IPC_RING_SLOTS; ++s) {
        uint8_t *sva = ring_va + ctx->slot_offsets[s];
        tb376fc_cam_zero_volatile(sva, 4096U);
        if (midOff >= 4096U && (midOff + 4096U) <= ctx->mode.raw_frame_bytes) {
            tb376fc_cam_zero_volatile(sva + midOff, 4096U);
        }
        /* PoC-clean the ENTIRE slot ONCE at open so zero-filled dirty CPU cache lines
         * can never be evicted/written back on top of subsequent IFE-Lite0 WM0 DMA writes. */
        if (ops->cache_clean) {
            ops->cache_clean(ops->ctx, sva, ctx->mode.raw_frame_bytes);
        }
    }
    doBarrier(ops);

    /* Bring up shared CAMSS clocks + Titan Top GDSC */
    if (status == TB376FC_CAM_OK) {
        status = voteActiveMmcxCorner(ops, rails);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableGccCameraBridge(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableCamCcProbeKeepAlive(ops);
    }
    if (status == TB376FC_CAM_OK) {
        status = enableTitanTopGdsc(ops);
        if (status == TB376FC_CAM_OK) {
            ctx->gdsc_enabled = true;
        }
    }
    if (status == TB376FC_CAM_OK) {
        status = enableCamCcCommonClocks(ops);
    }

    const bool enableColorBar = ((ctx->mode.flags & TB376FC_CAM_IPC_FLAG_COLOR_BAR) != 0U);
    const bool fps15 = (ctx->mode.fps_num == 15U);

    if (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_TPG) {
        /* ---------- TPG13 Synthetic 4-Buffer Ring (0 sensor rails/MCLK) ---------- */
        ctx->sensor_chip_id     = TB376FC_CAM_IPC_SENSOR_ID_TPG13;
        ctx->vts_lines          = 512U;
        ctx->line_time_ns       = 65104U;
        ctx->cur_exposure_lines = 480U;
        ctx->cur_gain_x256      = 256U;

        if (status == TB376FC_CAM_OK) {
            status = enablePhase2AClocks(ops);
            if (status == TB376FC_CAM_OK) {
                ctx->ife_clocks_enabled = true;
            }
        }
        if (status == TB376FC_CAM_OK) {
            if (ring_page_pas != nullptr) {
                status = tb376fc_cam_smmu_discover_and_bind_pages(
                    ops, pt_pool_va, pt_pool_pa, pt_pool_bytes,
                    TB376FC_CAM_SMMU_IOVA_BASE, ring_page_pas + hdrPages, payloadPages,
                    &ctx->smmu);
            } else {
                status = tb376fc_cam_smmu_discover_and_bind(
                    ops, pt_pool_va, pt_pool_pa, pt_pool_bytes,
                    TB376FC_CAM_SMMU_IOVA_BASE, ring_pa + TB376FC_CAM_IPC_RING_HEADER_BYTES,
                    payloadPages * 4096U, &ctx->smmu);
            }
        }
        if (status == TB376FC_CAM_OK) {
            const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
            (void)safeRead32(ops, b + TB376FC_CAM_CSID_HW_VERSION, &ctx->csid_hw_ver);
            (void)safeRead32(ops, b + TB376FC_CAM_VFE_HW_VERSION, &ctx->vfe_hw_ver);
            (void)safeWrite32(ops, b + TB376FC_CAM_VFE_GLOBAL_RESET_CMD, 1U);
            doBarrier(ops);
            doUdelay(ops, 100U);
            if (safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_MASK, 0x1U) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0xffffffffU) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RST_CFG, 1U) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RST_STROBES, 1U) != TB376FC_CAM_OK) {
                status = TB376FC_CAM_ERR_MMIO;
            } else {
                doBarrier(ops);
                (void)pollMaskEq(ops, b + TB376FC_CAM_CSID_TOP_IRQ_STATUS, 0x1U, 0x1U, kPollLimitShort, 5U);
                streamClearAllIrqsZeroSticky(ops);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_MASK, 0xffffffffU);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_MASK, 0xffffffffU);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_MASK, 0xffffffffU);
                const uint32_t rdiCfg0Base = (TB376FC_CAM_MIPI_DT_RAW10 << 16) | (0xfU << 12) | (0x2U << 8) | (1U << 6);
                const uint32_t rdiCfg0En   = TB376FC_CAM_CSID_RDI0_CFG0_PATH_EN | rdiCfg0Base;
                const uint32_t imgCfg0     = (TB376FC_CAM_TPG_HEIGHT_PX << 16) | TB376FC_CAM_TPG_WM0_WIDTH_WORDS;
                const uint32_t wm0Incr     = TB376FC_CAM_TPG_FRAME_BYTES >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
                if (safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG0, TB376FC_CAM_CSID_RX_CFG0_TPG0_4L) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG1, TB376FC_CAM_CSID_RX_CFG1_ECC_EN) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0Base) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0En) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_TIMESTAMP_CFG, 0x9U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_MASK_0, 0xffffffffU) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_FRAME_INCR, wm0Incr) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0, imgCfg0) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_1, 0U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2, TB376FC_CAM_TPG_STRIDE_BYTES) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_PACKER_CFG, 0U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PER, 0U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PAT, 1U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_CFG, 1U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_MAX, 0xffffffffU) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_CFG, 1U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_SYS_CACHE_CFG, TB376FC_CAM_VFE_WM0_SYS_CACHE_VAL) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CTRL, 1U) != TB376FC_CAM_OK) {
                    status = TB376FC_CAM_ERR_MMIO;
                } else {
                    status = streamArmWm0Slot(ops, ctx, 0U, true);
                }
            }
        }
        if (status == TB376FC_CAM_OK) {
            const uint64_t t = TB376FC_CAM_TPG13_BASE;
            const uint32_t dt0Cfg0 = (TB376FC_CAM_TPG_WIDTH_PX << 16) | TB376FC_CAM_TPG_HEIGHT_PX;
            const uint32_t tpgCtrl = (UINT32_C(0xa) << 16) | (3U << 4);
            if (safeWrite32(ops, t + TB376FC_CAM_TPG_CTRL, 0U) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_MASK, 0U) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_CLEAR, 0x3U) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_CMD, 1U) != TB376FC_CAM_OK ||
                safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_CLEAR, 1U) != TB376FC_CAM_OK) {
                status = TB376FC_CAM_ERR_MMIO;
            } else {
                doBarrier(ops);
                (void)pollMaskEq(ops, t + TB376FC_CAM_TPG_TOP_IRQ_STATUS, 0x1U, 0x1U, 100U, 5U);
                (void)safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_CLEAR, 0x3U);
                (void)safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_CMD, 1U);
                if (safeWrite32(ops, t + TB376FC_CAM_TPG_COLOR_BAR_CFG0, UINT32_C(0x05400540)) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_COLOR_BAR_CFG1, UINT32_C(0x0a950540)) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_COLOR_BAR_CFG2, UINT32_C(0x0a950a95)) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_COLOR_BARS_CFG, TB376FC_CAM_TPG_VC0_CBAR_10BIT) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_HBI_CFG, 0x100U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_VBI_CFG, 0x100U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_THROTTLE, 0U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_LFSR_SEED, UINT32_C(0x12345678)) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_CFG0, 0U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_DT0_CFG0, dt0Cfg0) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_DT0_CFG1, TB376FC_CAM_MIPI_DT_RAW10) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_VC0_DT0_CFG2, TB376FC_CAM_TPG_DT0_CFG2_RAW10_CBAR) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_MASK, 0x3U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_CTRL, tpgCtrl) != TB376FC_CAM_OK ||
                    safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_CLEAR, TB376FC_CAM_TPG_TOP_CLEAR_EN_BIT) != TB376FC_CAM_OK) {
                    status = TB376FC_CAM_ERR_MMIO;
                } else {
                    doBarrier(ops);
                    (void)safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_CLEAR, 0U);
                    doBarrier(ops);
                    (void)pollMaskEq(ops, t + TB376FC_CAM_TPG_TOP_IRQ_STATUS,
                                     TB376FC_CAM_TPG_IRQ_DONE_BIT, TB376FC_CAM_TPG_IRQ_DONE_BIT, 2000U, 5U);
                    (void)safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_CLEAR, 0x3U);
                    (void)safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_IRQ_CMD, 1U);
                    doBarrier(ops);
                    if (safeWrite32(ops, t + TB376FC_CAM_TPG_TOP_CLEAR, TB376FC_CAM_TPG_TOP_CLEAR_EN_BIT) != TB376FC_CAM_OK) {
                        status = TB376FC_CAM_ERR_MMIO;
                    } else {
                        ctx->tpg_running = true;
                        doBarrier(ops);
                    }
                }
            }
        }
    } else if (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_FRONT) {
        /* ---------- Front 8MP GC08A8 Continuous 4-Buffer Ring ---------- */
        ctx->vts_lines          = fps15 ? (TB376FC_CAM_GC08A8_VTS_30FPS * 2U) : TB376FC_CAM_GC08A8_VTS_30FPS;
        ctx->line_time_ns       = TB376FC_CAM_GC08A8_LINE_TIME_NS;
        ctx->cur_exposure_lines = TB376FC_CAM_GC08A8_DEFAULT_EXP;
        ctx->cur_gain_x256      = TB376FC_CAM_GC08A8_DEFAULT_GAIN;

        if (status == TB376FC_CAM_OK) {
            status = enableCci0Clock(ops);
        }
        if (status == TB376FC_CAM_OK) {
            status = cciInitController(ops, startNs);
        }
        if (status == TB376FC_CAM_OK) {
            int grc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SDA1, TB376FC_CAM_TLMM_FUNC_ALT1,
                                              TB376FC_CAM_TLMM_PULL_UP, false, true, 0U);
            if (grc == TB376FC_CAM_OK) {
                grc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SCL1, TB376FC_CAM_TLMM_FUNC_ALT1,
                                              TB376FC_CAM_TLMM_PULL_UP, false, true, 0U);
            }
            if (grc == TB376FC_CAM_OK) {
                grc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_MCLK, TB376FC_CAM_TLMM_FUNC_ALT1,
                                              TB376FC_CAM_TLMM_PULL_NONE, false, false, 0U);
            }
            if (grc == TB376FC_CAM_OK) {
                grc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_VANA, TB376FC_CAM_TLMM_FUNC_GPIO,
                                              TB376FC_CAM_TLMM_PULL_NONE, true, false, 0U);
            }
            if (grc == TB376FC_CAM_OK) {
                ctx->sensor_powered = true;
                grc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_FRONT_RST, TB376FC_CAM_TLMM_FUNC_GPIO,
                                              TB376FC_CAM_TLMM_PULL_NONE, true, false, 0U);
            }
            if (grc == TB376FC_CAM_OK) {
                doMsleep(ops, 1U);
                grc = setMclkEnabled(ops, 1U, true);
            }
            if (grc == TB376FC_CAM_OK) {
                doMsleep(ops, 5U);
                grc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOG1, true);
            }
            if (grc == TB376FC_CAM_OK) {
                doMsleep(ops, 4U);
                grc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOD1, true);
            }
            if (grc == TB376FC_CAM_OK) {
                doMsleep(ops, 4U);
                grc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_VANA, 1U);
            }
            if (grc == TB376FC_CAM_OK) {
                doMsleep(ops, 4U);
                grc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_FRONT_RST, 1U);
            }
            if (grc == TB376FC_CAM_OK) {
                doMsleep(ops, 4U);
                uint16_t chipId = 0U;
                grc = tb376fc_cam_cci_read_reg16(
                    ops, 1U, TB376FC_CAM_CCI_FREQ_1M,
                    TB376FC_CAM_FRONT_GC08A8_SID7, TB376FC_CAM_FRONT_GC08A8_ID_REG,
                    &chipId, startNs);
                if (grc == TB376FC_CAM_ERR_CCI_NACK || grc == TB376FC_CAM_ERR_CCI_TIMEOUT) {
                    ctx->active_cci_freq = TB376FC_CAM_CCI_FREQ_400K;
                    grc = tb376fc_cam_cci_read_reg16(
                        ops, 1U, TB376FC_CAM_CCI_FREQ_400K,
                        TB376FC_CAM_FRONT_GC08A8_SID7, TB376FC_CAM_FRONT_GC08A8_ID_REG,
                        &chipId, startNs);
                }
                if (grc == TB376FC_CAM_OK) {
                    ctx->sensor_chip_id = chipId;
                    if (chipId != TB376FC_CAM_FRONT_GC08A8_ID_EXP) {
                        grc = TB376FC_CAM_ERR_ID_MISMATCH;
                    }
                }
            }
            status = grc;
        }
        if (status == TB376FC_CAM_OK) {
            status = enablePhase2AClocks(ops);
            if (status == TB376FC_CAM_OK) {
                ctx->ife_clocks_enabled = true;
            }
        }
        if (status == TB376FC_CAM_OK) {
            status = enablePhase2BCsiphy0Clocks(ops);
            if (status == TB376FC_CAM_OK) {
                ctx->csiphy_enabled = true;
            }
        }
        if (status == TB376FC_CAM_OK) {
            if (ring_page_pas != nullptr) {
                status = tb376fc_cam_smmu_discover_and_bind_pages(
                    ops, pt_pool_va, pt_pool_pa, pt_pool_bytes,
                    TB376FC_CAM_SMMU_IOVA_BASE, ring_page_pas + hdrPages, payloadPages,
                    &ctx->smmu);
            } else {
                status = tb376fc_cam_smmu_discover_and_bind(
                    ops, pt_pool_va, pt_pool_pa, pt_pool_bytes,
                    TB376FC_CAM_SMMU_IOVA_BASE, ring_pa + TB376FC_CAM_IPC_RING_HEADER_BYTES,
                    payloadPages * 4096U, &ctx->smmu);
            }
        }
        if (status == TB376FC_CAM_OK) {
            const uint16_t settle = tb376fc_cam_csiphy_calc_settle_cnt(
                TB376FC_CAM_CSIPHY0_TIMER_HZ, TB376FC_CAM_GC08A8_DATA_RATE_BPS);
            ctx->settle_cnt = settle;
            status = configureCsiphy0V221(ops, settle);
        }
        if (status == TB376FC_CAM_OK) {
            const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
            (void)safeRead32(ops, b + TB376FC_CAM_CSID_HW_VERSION, &ctx->csid_hw_ver);
            (void)safeRead32(ops, b + TB376FC_CAM_VFE_HW_VERSION, &ctx->vfe_hw_ver);
            /* Reset VFE-Lite0 bus/WM0 state before CSID reset so stale state cannot survive across sessions. */
            (void)safeWrite32(ops, b + TB376FC_CAM_VFE_GLOBAL_RESET_CMD, 1U);
            doBarrier(ops);
            doUdelay(ops, 100U);
            if (safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_MASK, 0x1U) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0xffffffffU) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RST_CFG, 1U) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RST_STROBES, 1U) != TB376FC_CAM_OK) {
                status = TB376FC_CAM_ERR_MMIO;
            } else {
                doBarrier(ops);
                (void)pollMaskEq(ops, b + TB376FC_CAM_CSID_TOP_IRQ_STATUS, 0x1U, 0x1U, kPollLimitShort, 5U);
                streamClearAllIrqsZeroSticky(ops);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_MASK, 0xffffffffU);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_MASK, 0xffffffffU);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_MASK, 0xffffffffU);
                const uint32_t rdiCfg0Base = (TB376FC_CAM_MIPI_DT_RAW10 << 16) | (0xfU << 12) | (0x2U << 8) | (1U << 6);
                const uint32_t rdiCfg0En   = TB376FC_CAM_CSID_RDI0_CFG0_PATH_EN | rdiCfg0Base;
                const uint32_t wm0Incr     = TB376FC_CAM_GC08A8_FRAME_BYTES >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
                if (safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG0, TB376FC_CAM_CSID_RX_CFG0_PHY0_4L) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG1, TB376FC_CAM_CSID_RX_CFG1_ECC_EN) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0Base) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0En) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_TIMESTAMP_CFG, 0x9U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_MASK_0, 0xffffffffU) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_FRAME_INCR, wm0Incr) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0, TB376FC_CAM_GC08A8_WM0_IMG_CFG0) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_1, 0U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2, TB376FC_CAM_GC08A8_STRIDE_BYTES) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_PACKER_CFG, 0U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PER, 0U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PAT, 1U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_CFG, 1U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_MAX, 0xffffffffU) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_CFG, 1U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_SYS_CACHE_CFG, TB376FC_CAM_VFE_WM0_SYS_CACHE_VAL) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CTRL, 1U) != TB376FC_CAM_OK) {
                    status = TB376FC_CAM_ERR_MMIO;
                } else {
                    status = streamArmWm0Slot(ops, ctx, 0U, true);
                }
            }
        }
        if (status == TB376FC_CAM_OK) {
            uint32_t nw = 0U;
            status = tb376fc_cam_cci_write_reg16_table(
                ops, 1U, ctx->active_cci_freq, TB376FC_CAM_FRONT_GC08A8_SID7,
                kGc08a8InitSettings, 265U, startNs, &nw);
            ctx->i2c_writes_sent += nw;
        }
        if (status == TB376FC_CAM_OK) {
            uint32_t nw = 0U;
            status = tb376fc_cam_cci_write_reg16_table(
                ops, 1U, ctx->active_cci_freq, TB376FC_CAM_FRONT_GC08A8_SID7,
                kGc08a8Res0Settings, 173U, startNs, &nw);
            ctx->i2c_writes_sent += nw;
        }
        if (status == TB376FC_CAM_OK && fps15) {
            const Tb376fcCamReg8Pair vts15[2] = {
                { TB376FC_CAM_GC08A8_REG_VTS_HI, static_cast<uint8_t>((ctx->vts_lines >> 8) & 0xffU), 0U },
                { TB376FC_CAM_GC08A8_REG_VTS_LO, static_cast<uint8_t>(ctx->vts_lines & 0xffU), 0U }
            };
            uint32_t nw = 0U;
            status = tb376fc_cam_cci_write_reg16_table(
                ops, 1U, ctx->active_cci_freq, TB376FC_CAM_FRONT_GC08A8_SID7,
                vts15, 2U, startNs, &nw);
            ctx->i2c_writes_sent += nw;
        }
        if (status == TB376FC_CAM_OK) {
            streamClearAllIrqsZeroSticky(ops);
            const uint32_t initGainReg = TB376FC_CAM_GC08A8_DEFAULT_GAIN << 2;
            const Tb376fcCamReg8Pair cbarAndStart[4] = {
                { TB376FC_CAM_GC08A8_REG_GAIN_HI, static_cast<uint8_t>((initGainReg >> 8) & 0xffU), 0U },
                { TB376FC_CAM_GC08A8_REG_GAIN_LO, static_cast<uint8_t>(initGainReg & 0xffU), 0U },
                { TB376FC_CAM_FRONT_GC08A8_REG_CBAR, static_cast<uint8_t>(enableColorBar ? 0x01U : 0x00U), 0U },
                { TB376FC_CAM_FRONT_GC08A8_REG_STREAM, UINT8_C(0x01), 0U }
            };
            uint32_t nw = 0U;
            status = tb376fc_cam_cci_write_reg16_table(
                ops, 1U, ctx->active_cci_freq, TB376FC_CAM_FRONT_GC08A8_SID7,
                cbarAndStart, 4U, startNs, &nw);
            ctx->i2c_writes_sent += nw;
            if (status == TB376FC_CAM_OK) {
                ctx->stream_on_sent = true;
            }
        }
    } else {
        /* ---------- Rear 13MP OV13B10 Continuous 4-Buffer Ring (Mode 0 4:3 or Mode 1 16:9) ---------- */
        ctx->vts_lines          = fps15 ? (TB376FC_CAM_OV13B10_VTS_30FPS * 2U) : TB376FC_CAM_OV13B10_VTS_30FPS;
        ctx->line_time_ns       = TB376FC_CAM_OV13B10_LINE_TIME_NS;
        ctx->cur_exposure_lines = TB376FC_CAM_OV13B10_DEFAULT_EXP;
        ctx->cur_gain_x256      = TB376FC_CAM_OV13B10_DEFAULT_GAIN;

        if (status == TB376FC_CAM_OK) {
            status = enableCci0Clock(ops);
        }
        if (status == TB376FC_CAM_OK) {
            status = cciInitController(ops, startNs);
        }
        if (status == TB376FC_CAM_OK) {
            int rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SDA0, TB376FC_CAM_TLMM_FUNC_ALT1,
                                              TB376FC_CAM_TLMM_PULL_UP, false, true, 0U);
            if (rrc == TB376FC_CAM_OK) {
                rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_CCI0_SCL0, TB376FC_CAM_TLMM_FUNC_ALT1,
                                              TB376FC_CAM_TLMM_PULL_UP, false, true, 0U);
            }
            if (rrc == TB376FC_CAM_OK) {
                rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_MCLK, TB376FC_CAM_TLMM_FUNC_ALT1,
                                              TB376FC_CAM_TLMM_PULL_NONE, false, false, 0U);
            }
            if (rrc == TB376FC_CAM_OK) {
                rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_VANA, TB376FC_CAM_TLMM_FUNC_GPIO,
                                              TB376FC_CAM_TLMM_PULL_NONE, true, false, 0U);
            }
            if (rrc == TB376FC_CAM_OK) {
                ctx->sensor_powered = true;
                rrc = tb376fc_cam_gpio_config(ops, TB376FC_CAM_GPIO_REAR_RST, TB376FC_CAM_TLMM_FUNC_GPIO,
                                              TB376FC_CAM_TLMM_PULL_NONE, true, false, 0U);
            }
            if (rrc == TB376FC_CAM_OK) {
                doMsleep(ops, 1U);
                rrc = setMclkEnabled(ops, 0U, true);
            }
            if (rrc == TB376FC_CAM_OK) {
                doMsleep(ops, 1U);
                rrc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_REAR_VANA, 1U);
            }
            if (rrc == TB376FC_CAM_OK) {
                doMsleep(ops, 4U);
                rrc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOG1, true);
            }
            if (rrc == TB376FC_CAM_OK) {
                doMsleep(ops, 4U);
                rrc = tb376fc_cam_rail_set(ops, rails, TB376FC_CAM_RAIL_LDOD3, true);
            }
            if (rrc == TB376FC_CAM_OK) {
                doMsleep(ops, 9U);
                rrc = tb376fc_cam_gpio_set(ops, TB376FC_CAM_GPIO_REAR_RST, 1U);
            }
            if (rrc == TB376FC_CAM_OK) {
                doMsleep(ops, 11U);
                uint16_t chipId = 0U;
                rrc = tb376fc_cam_cci_read_reg16(
                    ops, 0U, TB376FC_CAM_CCI_FREQ_1M,
                    TB376FC_CAM_REAR_OV13B10_SID7, TB376FC_CAM_REAR_OV13B10_ID_REG,
                    &chipId, startNs);
                if (rrc == TB376FC_CAM_ERR_CCI_NACK || rrc == TB376FC_CAM_ERR_CCI_TIMEOUT) {
                    ctx->active_cci_freq = TB376FC_CAM_CCI_FREQ_400K;
                    rrc = tb376fc_cam_cci_read_reg16(
                        ops, 0U, TB376FC_CAM_CCI_FREQ_400K,
                        TB376FC_CAM_REAR_OV13B10_SID7, TB376FC_CAM_REAR_OV13B10_ID_REG,
                        &chipId, startNs);
                }
                if (rrc == TB376FC_CAM_OK) {
                    ctx->sensor_chip_id = chipId;
                    if (chipId != TB376FC_CAM_REAR_OV13B10_ID_QTECH &&
                        chipId != TB376FC_CAM_REAR_OV13B10_ID_TXD) {
                        rrc = TB376FC_CAM_ERR_ID_MISMATCH;
                    }
                }
            }
            status = rrc;
        }
        /* Configure Rear OV13B10 in LP-11 standby BEFORE arming CSIPHY3/CSID/VFE! */
        if (status == TB376FC_CAM_OK) {
            uint32_t nw = 0U;
            status = tb376fc_cam_cci_write_reg16_table(
                ops, 0U, ctx->active_cci_freq, TB376FC_CAM_REAR_OV13B10_SID7,
                &kOv13b10QtechInitSettings[0], 1U, startNs, &nw);
            ctx->i2c_writes_sent += nw;
            if (status == TB376FC_CAM_OK) {
                doMsleep(ops, 5U);
                nw = 0U;
                status = tb376fc_cam_cci_write_reg16_table(
                    ops, 0U, ctx->active_cci_freq, TB376FC_CAM_REAR_OV13B10_SID7,
                    &kOv13b10QtechInitSettings[1], 128U, startNs, &nw);
                ctx->i2c_writes_sent += nw;
            }
        }
        if (status == TB376FC_CAM_OK && ctx->sensor_chip_id == TB376FC_CAM_REAR_OV13B10_ID_TXD) {
            uint32_t nw = 0U;
            status = tb376fc_cam_cci_write_reg16_table(
                ops, 0U, ctx->active_cci_freq, TB376FC_CAM_REAR_OV13B10_SID7,
                kOv13b10TxdInitPatch, 4U, startNs, &nw);
            ctx->i2c_writes_sent += nw;
        }
        if (status == TB376FC_CAM_OK) {
            uint32_t nw = 0U;
            status = tb376fc_cam_cci_write_reg16_table(
                ops, 0U, ctx->active_cci_freq, TB376FC_CAM_REAR_OV13B10_SID7,
                kOv13b10Res0Settings, 44U, startNs, &nw);
            ctx->i2c_writes_sent += nw;
        }
        if (status == TB376FC_CAM_OK && ctx->mode.mode_id == TB376FC_CAM_MODE_CROP_16X9) {
            uint32_t nw = 0U;
            status = tb376fc_cam_cci_write_reg16_table(
                ops, 0U, ctx->active_cci_freq, TB376FC_CAM_REAR_OV13B10_SID7,
                kOv13b10Res1CropDelta, 6U, startNs, &nw);
            ctx->i2c_writes_sent += nw;
        }
        if (status == TB376FC_CAM_OK && fps15) {
            const Tb376fcCamReg8Pair vts15[2] = {
                { TB376FC_CAM_OV13B10_REG_VTS_HI, static_cast<uint8_t>((ctx->vts_lines >> 8) & 0xffU), 0U },
                { TB376FC_CAM_OV13B10_REG_VTS_LO, static_cast<uint8_t>(ctx->vts_lines & 0xffU), 0U }
            };
            uint32_t nw = 0U;
            status = tb376fc_cam_cci_write_reg16_table(
                ops, 0U, ctx->active_cci_freq, TB376FC_CAM_REAR_OV13B10_SID7,
                vts15, 2U, startNs, &nw);
            ctx->i2c_writes_sent += nw;
        }
        if (status == TB376FC_CAM_OK) {
            const Tb376fcCamReg8Pair standbyCtrl[2] = {
                { TB376FC_CAM_REAR_OV13B10_REG_MIPI00, TB376FC_CAM_REAR_OV13B10_MIPI_CONT, 0U },
                {
                    TB376FC_CAM_REAR_OV13B10_REG_CBAR,
                    static_cast<uint8_t>(enableColorBar ? TB376FC_CAM_REAR_OV13B10_CBAR_ON : TB376FC_CAM_REAR_OV13B10_CBAR_OFF),
                    0U
                }
            };
            uint32_t nw = 0U;
            status = tb376fc_cam_cci_write_reg16_table(
                ops, 0U, ctx->active_cci_freq, TB376FC_CAM_REAR_OV13B10_SID7,
                standbyCtrl, 2U, startNs, &nw);
            ctx->i2c_writes_sent += nw;
            if (status == TB376FC_CAM_OK) {
                doMsleep(ops, 2U);
                /* Power & initialize Rear GT9772 VCM actuator (ldob14 2.80 V, CCI0 M0 0x0C, DAC=243) */
                vcmGt9772InitAndFocus(ops, rails, ctx, startNs);
            }
        }
        if (status == TB376FC_CAM_OK) {
            status = enablePhase2AClocks(ops);
            if (status == TB376FC_CAM_OK) {
                ctx->ife_clocks_enabled = true;
            }
        }
        if (status == TB376FC_CAM_OK) {
            status = enablePhase2BCsiphy3Clocks(ops);
            if (status == TB376FC_CAM_OK) {
                ctx->csiphy_enabled = true;
            }
        }
        if (status == TB376FC_CAM_OK) {
            if (ring_page_pas != nullptr) {
                status = tb376fc_cam_smmu_discover_and_bind_pages(
                    ops, pt_pool_va, pt_pool_pa, pt_pool_bytes,
                    TB376FC_CAM_SMMU_IOVA_BASE, ring_page_pas + hdrPages, payloadPages,
                    &ctx->smmu);
            } else {
                status = tb376fc_cam_smmu_discover_and_bind(
                    ops, pt_pool_va, pt_pool_pa, pt_pool_bytes,
                    TB376FC_CAM_SMMU_IOVA_BASE, ring_pa + TB376FC_CAM_IPC_RING_HEADER_BYTES,
                    payloadPages * 4096U, &ctx->smmu);
            }
        }
        if (status == TB376FC_CAM_OK) {
            ctx->settle_cnt = static_cast<uint16_t>(TB376FC_CAM_OV13B10_SETTLE_FACTORY);
            status = configureCsiphyV221(ops, TB376FC_CAM_CSIPHY3_BASE, ctx->settle_cnt);
        }
        if (status == TB376FC_CAM_OK) {
            const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
            (void)safeRead32(ops, b + TB376FC_CAM_CSID_HW_VERSION, &ctx->csid_hw_ver);
            (void)safeRead32(ops, b + TB376FC_CAM_VFE_HW_VERSION, &ctx->vfe_hw_ver);
            /* Reset VFE-Lite0 bus/WM0 state before CSID reset so stale state cannot survive across sessions. */
            (void)safeWrite32(ops, b + TB376FC_CAM_VFE_GLOBAL_RESET_CMD, 1U);
            doBarrier(ops);
            doUdelay(ops, 100U);
            if (safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_MASK, 0x1U) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0xffffffffU) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RST_CFG, 1U) != TB376FC_CAM_OK ||
                safeWrite32(ops, b + TB376FC_CAM_CSID_RST_STROBES, 1U) != TB376FC_CAM_OK) {
                status = TB376FC_CAM_ERR_MMIO;
            } else {
                doBarrier(ops);
                (void)pollMaskEq(ops, b + TB376FC_CAM_CSID_TOP_IRQ_STATUS, 0x1U, 0x1U, kPollLimitShort, 5U);
                streamClearAllIrqsZeroSticky(ops);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_MASK, 0xffffffffU);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_MASK, 0xffffffffU);
                (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_MASK, 0xffffffffU);

                const uint32_t rdiCfg0Base = (TB376FC_CAM_MIPI_DT_RAW10 << 16) | (0xfU << 12) |
                                             (0x2U << 8) | (1U << 6) | TB376FC_CAM_CSID_RDI0_CFG0_FMT_MEAS;
                const uint32_t rdiCfg0En   = TB376FC_CAM_CSID_RDI0_CFG0_PATH_EN | rdiCfg0Base;
                const uint32_t imgCfg0 = (ctx->mode.mode_id == TB376FC_CAM_MODE_CROP_16X9)
                    ? TB376FC_CAM_OV13B10_16X9_IMG_CFG0
                    : TB376FC_CAM_OV13B10_WM0_IMG_CFG0;
                const uint32_t wm0Incr = ctx->mode.raw_frame_bytes >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
                uint32_t fmCfg = 0U;
                if (safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG0, TB376FC_CAM_CSID_RX_CFG0_PHY3_4L) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG1, TB376FC_CAM_CSID_RX_CFG1_ECC_EN) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0Base) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0En) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_TIMESTAMP_CFG, 0x9U) != TB376FC_CAM_OK ||
                    safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_FMT_MEAS_CFG, &fmCfg) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_FMT_MEAS_CFG,
                                fmCfg | TB376FC_CAM_CSID_RDI0_FMT_MEAS_EN) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_MASK_0, 0xffffffffU) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_FRAME_INCR, wm0Incr) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0, imgCfg0) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_1, 0U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2, TB376FC_CAM_OV13B10_STRIDE_BYTES) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_PACKER_CFG, 0U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PER, 0U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PAT, 1U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_CFG, 1U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_MAX, 0xffffffffU) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_CFG, 1U) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_SYS_CACHE_CFG, TB376FC_CAM_VFE_WM0_SYS_CACHE_VAL) != TB376FC_CAM_OK ||
                    safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CTRL, 1U) != TB376FC_CAM_OK) {
                    status = TB376FC_CAM_ERR_MMIO;
                } else {
                    status = streamArmWm0Slot(ops, ctx, 0U, true);
                }
            }
        }
        if (status == TB376FC_CAM_OK) {
            streamClearAllIrqsZeroSticky(ops);
            const Tb376fcCamReg8Pair streamOnOnly[1] = {
                { TB376FC_CAM_REAR_OV13B10_REG_STREAM, UINT8_C(0x01), 0U }
            };
            uint32_t nw = 0U;
            status = tb376fc_cam_cci_write_reg16_table(
                ops, 0U, ctx->active_cci_freq, TB376FC_CAM_REAR_OV13B10_SID7,
                streamOnOnly, 1U, startNs, &nw);
            ctx->i2c_writes_sent += nw;
            if (status == TB376FC_CAM_OK) {
                ctx->stream_on_sent = true;
            }
        }
    }

    if (status != TB376FC_CAM_OK) {
        Tb376fcCamShutdownAudit failAudit;
        tb376fc_cam_zero_volatile(&failAudit, sizeof(failAudit));
        ctx->last_error = status;
        (void)tb376fc_cam_stream_close(ops, rails, ctx, &failAudit);
        return status;
    }

    ctx->active           = true;
    ctx->write_slot       = 0U;
    ctx->next_armed_slot  = 0U;
    ctx->vbi_eof_consumed = false;
    ctx->last_frame_ns    = doNowNs(ops);
    ctx->last_activity_ns = ctx->last_frame_ns;
    hdr->active_state    = TB376FC_CAM_RING_STATE_STREAMING;
    hdr->last_error      = 0;
    doBarrier(ops);
    return TB376FC_CAM_OK;
}

extern "C" bool tb376fc_cam_soft_rec_should_trigger(
    uint32_t sensor_slot,
    bool camif_sof,
    bool frame_done,
    uint32_t img_viol,
    uint32_t rx_st,
    uint64_t now_ns,
    uint64_t last_frame_ns,
    uint32_t soft_rec_total,
    uint32_t soft_rec_win_cnt,
    uint64_t soft_rec_win_start_ns,
    uint64_t soft_rec_last_ns) {
    if (sensor_slot == TB376FC_CAM_SLOT_TPG || camif_sof || frame_done) {
        return false;
    }
    if (soft_rec_total >= TB376FC_CAM_SOFT_REC_MAX_PER_STREAM) {
        return false;
    }
    const uint64_t stallNs = (now_ns >= last_frame_ns) ? (now_ns - last_frame_ns) : 0ULL;
    if (stallNs >= TB376FC_CAM_RING_STALL_TIMEOUT_NS) {
        return false;
    }
    const bool stallElapsed = (stallNs >= TB376FC_CAM_SOFT_REC_STALL_NS);
    const bool violTrigger  = stallElapsed && (img_viol != 0U);
    const bool stallTrigger = stallElapsed && (rx_st != 0U);
    if (!violTrigger && !stallTrigger) {
        return false;
    }
    if (soft_rec_total > 0U &&
        now_ns >= soft_rec_last_ns &&
        (now_ns - soft_rec_last_ns) < TB376FC_CAM_SOFT_REC_COOLDOWN_NS) {
        return false;
    }
    if (soft_rec_win_cnt >= TB376FC_CAM_SOFT_REC_MAX_PER_SEC &&
        now_ns >= soft_rec_win_start_ns &&
        (now_ns - soft_rec_win_start_ns) < TB376FC_CAM_SOFT_REC_WINDOW_NS) {
        return false;
    }
    return true;
}

static int streamSoftRecoverCsidWm0(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamStreamCtx *ctx,
    uint32_t rdi0St,
    uint32_t busViol,
    uint32_t imgViol,
    uint32_t wma3,
    uint64_t nowNs) {
    const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
    const uint32_t s = ctx->write_slot % TB376FC_CAM_IPC_RING_SLOTS;

    (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0, &ctx->last_wma0);
    (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS2, &ctx->last_wma2);

    if (ctx->soft_rec_win_cnt == 0U ||
        nowNs < ctx->soft_rec_win_start_ns ||
        (nowNs - ctx->soft_rec_win_start_ns) >= TB376FC_CAM_SOFT_REC_WINDOW_NS) {
        ctx->soft_rec_win_start_ns = nowNs;
        ctx->soft_rec_win_cnt      = 1U;
    } else {
        ctx->soft_rec_win_cnt += 1U;
    }
    ctx->soft_rec_total       += 1U;
    ctx->soft_rec_last_ns      = nowNs;
    ctx->soft_rec_last_reason  = (imgViol != 0U)
        ? TB376FC_CAM_SOFT_REC_REASON_IMG_VIOL
        : TB376FC_CAM_SOFT_REC_REASON_RX_STALL;
    ctx->soft_rec_last_rdi0    = rdi0St;
    ctx->soft_rec_last_viol    = (imgViol << 16) | (busViol & 0xffffU);
    ctx->soft_rec_last_wma3    = wma3;
    ctx->soft_rec_pending_log  = 1U;

    /* 1. Quiesce WM0 + RDI0 before resetting VFE-Lite0 + CSID-Lite0 (never touch sensor/VCM/SMMU/clocks!). */
    (void)safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_CFG, 0U);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CTRL, 0U);
    doBarrier(ops);
    doUdelay(ops, 50U);

    /* 2. Bounded (< 5 ms) VFE-Lite0 + CSID-Lite0 reset matching stream_open(). */
    (void)safeWrite32(ops, b + TB376FC_CAM_VFE_GLOBAL_RESET_CMD, 1U);
    doBarrier(ops);
    doUdelay(ops, 100U);
    if (safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_MASK, 0x1U) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CSID_TOP_IRQ_CLEAR, 0xffffffffU) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CSID_IRQ_CMD, 1U) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CSID_RST_CFG, 1U) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CSID_RST_STROBES, 1U) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    doBarrier(ops);
    (void)pollMaskEq(ops, b + TB376FC_CAM_CSID_TOP_IRQ_STATUS, 0x1U, 0x1U, kPollLimitShort, 5U);
    streamClearAllIrqsZeroSticky(ops);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_MASK, 0xffffffffU);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RX_IRQ_MASK, 0xffffffffU);
    (void)safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_MASK, 0xffffffffU);

    /* 3. Reprogram CSID-Lite0 RX + RDI0 + VFE-Lite0 WM0 (skipping RDI0_CFG1 per verified camera.ko Titan 975). */
    const bool isFront = (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_FRONT);
    const uint32_t rxCfg0 = isFront
        ? TB376FC_CAM_CSID_RX_CFG0_PHY0_4L
        : TB376FC_CAM_CSID_RX_CFG0_PHY3_4L;
    const uint32_t rdiCfg0Base = (TB376FC_CAM_MIPI_DT_RAW10 << 16) | (0xfU << 12) | (0x2U << 8) | (1U << 6) |
        (isFront ? 0U : TB376FC_CAM_CSID_RDI0_CFG0_FMT_MEAS);
    const uint32_t rdiCfg0En = TB376FC_CAM_CSID_RDI0_CFG0_PATH_EN | rdiCfg0Base;
    const uint32_t imgCfg0 = isFront
        ? TB376FC_CAM_GC08A8_WM0_IMG_CFG0
        : ((ctx->mode.mode_id == TB376FC_CAM_MODE_CROP_16X9)
               ? TB376FC_CAM_OV13B10_16X9_IMG_CFG0
               : TB376FC_CAM_OV13B10_WM0_IMG_CFG0);
    const uint32_t stride  = isFront ? TB376FC_CAM_GC08A8_STRIDE_BYTES : TB376FC_CAM_OV13B10_STRIDE_BYTES;
    const uint32_t wm0Incr = ctx->mode.raw_frame_bytes >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;

    if (safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG0, rxCfg0) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CSID_CSI2_RX_CFG1, TB376FC_CAM_CSID_RX_CFG1_ECC_EN) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0Base) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CFG0, rdiCfg0En) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_TIMESTAMP_CFG, 0x9U) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }
    if (!isFront) {
        uint32_t fmCfg = 0U;
        if (safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_FMT_MEAS_CFG, &fmCfg) != TB376FC_CAM_OK ||
            safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_FMT_MEAS_CFG,
                        fmCfg | TB376FC_CAM_CSID_RDI0_FMT_MEAS_EN) != TB376FC_CAM_OK) {
            return TB376FC_CAM_ERR_MMIO;
        }
    }
    if (safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_MASK_0, 0xffffffffU) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_FRAME_INCR, wm0Incr) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0, imgCfg0) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_1, 0U) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2, stride) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_PACKER_CFG, 0U) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PER, 0U) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PAT, 1U) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_CFG, 1U) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_MAX, 0xffffffffU) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_CFG, 1U) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_VFE_WM0_SYS_CACHE_CFG, TB376FC_CAM_VFE_WM0_SYS_CACHE_VAL) != TB376FC_CAM_OK ||
        safeWrite32(ops, b + TB376FC_CAM_CSID_RDI0_CTRL, 1U) != TB376FC_CAM_OK) {
        return TB376FC_CAM_ERR_MMIO;
    }

    /* 4. Re-arm detached write_slot[s] (slot_gen[s] odd) for RESUME_AT_FRAME_BOUNDARY.
     *    NEVER reset ctx->last_frame_ns so the hard 1.5 s err=-17 watchdog stays exact on persistent faults! */
    const int arc = streamArmWm0Slot(ops, ctx, s, true);
    if (arc != TB376FC_CAM_OK) {
        return arc;
    }
    ctx->next_armed_slot     = s;
    ctx->vbi_eof_consumed    = false;
    ctx->dropped_before_next = true;
    (void)streamIncFramesDropped(ctx);
    ctx->rdi0_sticky_cleared = false;
    return TB376FC_CAM_OK;
}

extern "C" int tb376fc_cam_stream_poll_step(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamStreamCtx *ctx,
    bool *out_frame_ready,
    Tb376fcCamIpcFrameMeta *out_meta) {
    if (out_frame_ready) {
        *out_frame_ready = false;
    }
    if (!ops || !ctx || !ctx->active || !ctx->ring_va) {
        return TB376FC_CAM_ERR_STATE;
    }

    const uint64_t nowNs = doNowNs(ops);
    if (doSleepRequested(ops)) {
        ctx->last_error = TB376FC_CAM_ERR_SLEEP_ABORT;
        return TB376FC_CAM_ERR_SLEEP_ABORT;
    }

    /* Hard 2.0 s idle timeout watchdog (client stopped dequeuing or interacting) */
    const uint64_t actNs = __atomic_load_n(&ctx->last_activity_ns, __ATOMIC_ACQUIRE);
    if (tb376fc_cam_watchdog_expired(actNs, nowNs)) {
        ctx->watchdog_tripped = true;
        ctx->last_error = TB376FC_CAM_ERR_WATCHDOG;
        return TB376FC_CAM_ERR_WATCHDOG;
    }

    /* Periodic TSENS thermal guard (every 250 ms): track instantaneous temp with hysteresis
     * for 15fps warn (85.0 degC set / 80.0 degC clear) and 95.0 degC hard cutoff. */
    if (nowNs < ctx->last_thermal_ns || (nowNs - ctx->last_thermal_ns) >= UINT64_C(250000000)) {
        ctx->last_thermal_ns = nowNs;
        int32_t curDc = 0;
        const int trc = tb376fc_cam_check_thermal_guard(ops, &curDc);
        ctx->cur_temp_dc = curDc;
        if (curDc > ctx->peak_temp_dc) {
            ctx->peak_temp_dc = curDc;
        }
        if (curDc >= TB376FC_CAM_THERMAL_WARN_DC) {
            ctx->thermal_warn_active = true;
        } else if (curDc <= TB376FC_CAM_THERMAL_WARN_CLR_DC) {
            ctx->thermal_warn_active = false;
        }
        if (trc == TB376FC_CAM_ERR_THERMAL) {
            ctx->thermal_tripped = true;
            ctx->last_error = TB376FC_CAM_ERR_THERMAL;
            return TB376FC_CAM_ERR_THERMAL;
        }
    }

    /* Check APPS_SMMU CB_FSR clean invariant */
    uint32_t curFsr = 0U;
    const int smmuRc = streamReadSmmuFsr(ops, ctx, &curFsr);
    ctx->last_smmu_fsr = curFsr;
    if (smmuRc != TB376FC_CAM_OK) {
        ctx->last_error = smmuRc;
        return smmuRc;
    }

    const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
    uint32_t rdi0St = 0U, rxSt = 0U, bdSt = 0U, busSt0 = 0U, wma3 = 0U, busViol = 0U, imgViol = 0U;
    if (safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS, &rdi0St) != TB376FC_CAM_OK ||
        safeRead32(ops, b + TB376FC_CAM_CSID_RX_IRQ_STATUS, &rxSt) != TB376FC_CAM_OK ||
        safeRead32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS, &bdSt) != TB376FC_CAM_OK ||
        safeRead32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0, &busSt0) != TB376FC_CAM_OK ||
        safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3, &wma3) != TB376FC_CAM_OK) {
        ctx->last_error = TB376FC_CAM_ERR_MMIO;
        return TB376FC_CAM_ERR_MMIO;
    }
    (void)safeRead32(ops, b + TB376FC_CAM_VFE_BUS_VIOL_STATUS, &busViol);
    (void)safeRead32(ops, b + TB376FC_CAM_VFE_BUS_IMG_VIOL_STATUS, &imgViol);
    ctx->last_rdi0_st  = rdi0St;
    ctx->last_rx_st    = rxSt;
    ctx->last_bd_st    = bdSt;
    ctx->last_bus_st0  = busSt0;
    ctx->last_wma3     = wma3;
    ctx->last_bus_viol = (imgViol << 16) | (busViol & 0xffffU);

    const uint32_t s = ctx->write_slot % TB376FC_CAM_IPC_RING_SLOTS;
    const uint32_t slotStartAddr = ctx->slot_iovas[s] >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
    const uint32_t slotEndAddr =
        (ctx->slot_iovas[s] + ctx->mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;

    /* Phase-locked WM0 double-buffered ring state machine:
     *   - write_slot      = slot HW is currently DMAing into (latched at last SOF).
     *   - next_armed_slot = slot currently programmed in WM0 shadow + RUP (latches at next SOF).
     * Both write_slot and next_armed_slot are marked ODD before HW RUP so there is a 0 us
     * post-SOF blind window while still leaving 4 full free slots (133 ms) of consumer headroom. */
    const bool camifSof = ((rdi0St & TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF) != 0U);
    bool camifEof       = ((rdi0St & TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF) != 0U);
    bool wmFrameEnd     =
        ((bdSt & TB376FC_CAM_CSID_WM0_BUF_DONE_MASK) != 0U) &&
        (wma3 >= slotEndAddr) &&
        (wma3 <= (slotEndAddr + 0x100U));
    /* Bug 2B fix: if Frame N already completed in VBI via wmFrameEnd before CAMIF_EOF asserted,
     * absorb Frame N's trailing CAMIF_EOF — including when Frame N+1's CAMIF_SOF also arrived
     * during the ~1.3 ms VBI window (< 15 ms since Frame N). Clearing local camifEof lets the
     * overlapped CAMIF_SOF flow cleanly into the camifSof && !camifEof pre-arm path with 0 drops! */
    if (ctx->mode.sensor_slot != TB376FC_CAM_SLOT_TPG &&
        ctx->vbi_eof_consumed && camifEof && !wmFrameEnd &&
        (!camifSof || (nowNs >= ctx->last_frame_ns &&
                       (nowNs - ctx->last_frame_ns) < UINT64_C(15000000)))) {
        ctx->vbi_eof_consumed = false;
        camifEof = false;
        if (!camifSof) {
            streamClearCsidBits(ops, TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF, 0U, rxSt);
            return TB376FC_CAM_OK;
        }
        streamClearCsidBits(ops, TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF, 0U, 0U);
    }
    if (camifSof) {
        ctx->vbi_eof_consumed = false;
        ctx->last_sof_ns = nowNs;
        streamMarkSlotBusy(ops, ctx, s);
    }
    if (ctx->mode.sensor_slot != TB376FC_CAM_SLOT_TPG &&
        camifSof && !camifEof) {
        if (ctx->next_armed_slot == s) {
            const uint32_t nextSlot = (s + 1U) % TB376FC_CAM_IPC_RING_SLOTS;
            const int arc = streamArmWm0Slot(ops, ctx, nextSlot, true);
            if (arc != TB376FC_CAM_OK) {
                ctx->last_error = arc;
                return arc;
            }
            ctx->next_armed_slot = nextSlot;
        }
        /* Clear any stale CSID_BUF_DONE bit at CAMIF_SOF so a late BUF_DONE from Frame N-1
         * can NEVER stay latched into Frame N and cause premature wmFrameEnd! */
        streamClearCsidBits(ops, TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF,
                            bdSt & TB376FC_CAM_CSID_WM0_BUF_DONE_MASK, rxSt);
        /* Also enforce stall timeout on SOF-only bursts (e.g. truncated frame / RDI0 overflow
         * where CAMIF_SOF keeps firing without CAMIF_EOF or wmFrameEnd). */
        if (nowNs >= ctx->last_frame_ns &&
            (nowNs - ctx->last_frame_ns) >= TB376FC_CAM_RING_STALL_TIMEOUT_NS) {
            (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0, &ctx->last_wma0);
            (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS2, &ctx->last_wma2);
            ctx->last_error = TB376FC_CAM_ERR_DMA_TIMEOUT;
            return TB376FC_CAM_ERR_DMA_TIMEOUT;
        }
        return TB376FC_CAM_OK;
    }

    const bool frameDone = (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_TPG)
        ? (((bdSt & TB376FC_CAM_CSID_WM0_BUF_DONE_MASK) != 0U) || camifEof)
        : (camifEof || wmFrameEnd);

    if (!frameDone) {
        /* Check per-frame hardware stall guard FIRST so a hard 1.5 s timeout is never masked! */
        if (nowNs >= ctx->last_frame_ns &&
            (nowNs - ctx->last_frame_ns) >= TB376FC_CAM_RING_STALL_TIMEOUT_NS) {
            (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0, &ctx->last_wma0);
            (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS2, &ctx->last_wma2);
            ctx->last_error = TB376FC_CAM_ERR_DMA_TIMEOUT;
            return TB376FC_CAM_ERR_DMA_TIMEOUT;
        }
        /* Bounded (<5 ms) in-kernel CSID-Lite0 + WM0 soft re-arm ONLY after >=150 ms
         * actual frame stall with WM0 image-size violation or active MIPI RX (<=2/s, <=8/stream). */
        if (tb376fc_cam_soft_rec_should_trigger(
                ctx->mode.sensor_slot,
                camifSof,
                frameDone,
                imgViol,
                rxSt,
                nowNs,
                ctx->last_frame_ns,
                ctx->soft_rec_total,
                ctx->soft_rec_win_cnt,
                ctx->soft_rec_win_start_ns,
                ctx->soft_rec_last_ns)) {
            const int srRc = streamSoftRecoverCsidWm0(ops, ctx, rdi0St, busViol, imgViol, wma3, nowNs);
            if (srRc != TB376FC_CAM_OK) {
                ctx->last_error = srRc;
                return srRc;
            }
            return TB376FC_CAM_OK;
        }
        /* Clear transient RX IRQ status bits if set so they never accumulate. */
        if (rxSt != 0U) {
            streamClearCsidBits(ops, 0U, 0U, rxSt);
        }
        return TB376FC_CAM_OK;
    }

    /* 1. Lock down HW/SW slot transition & clear completion IRQs (including BUF_DONE via IRQ_CMD=1!)
     *    BEFORE any cache_inval or sleep! */
    if (busSt0 != 0U) {
        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, busSt0);
        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CMD, 1U);
        (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, 0U);
    }

    if (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_TPG) {
        const uint32_t rdiClr = rdi0St & (TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF | TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF);
        streamClearCsidBits(ops, rdiClr, bdSt, rxSt);
        const uint32_t nextSlot = (s + 1U) % TB376FC_CAM_IPC_RING_SLOTS;
        const int arc = streamArmWm0Slot(ops, ctx, nextSlot, true);
        if (arc != TB376FC_CAM_OK) {
            ctx->last_error = arc;
            return arc;
        }
        ctx->next_armed_slot = nextSlot;
        ctx->write_slot      = nextSlot;
    } else if (camifSof) {
        /* Both CAMIF_EOF (Frame N) and CAMIF_SOF (Frame N+1) fired before this poll.
         * HW has ALREADY latched ctx->next_armed_slot for Frame N+1! */
        if (ctx->next_armed_slot == s) {
            /* Self-healing drop: HW already started overwriting slot[s] with Frame N+1.
             * Do NOT publish slot[s]; arm (s+1) for Frame N+2 and keep write_slot=s. */
            const uint32_t nextSlot = (s + 1U) % TB376FC_CAM_IPC_RING_SLOTS;
            const int arc = streamArmWm0Slot(ops, ctx, nextSlot, true);
            if (arc != TB376FC_CAM_OK) {
                ctx->last_error = arc;
                return arc;
            }
            ctx->next_armed_slot     = nextSlot;
            (void)streamIncFramesDropped(ctx);
            ctx->dropped_before_next = true;
            streamClearCsidBits(ops, TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF | TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF,
                                bdSt, rxSt);
            return TB376FC_CAM_OK;
        }
        /* slot[s] is completely safe: HW is now writing Frame N+1 into hwNow != s!
         * Mark hwNow busy NOW (just entered), advance write_slot = hwNow, pre-arm (hwNow + 1) odd. */
        const uint32_t hwNow = ctx->next_armed_slot % TB376FC_CAM_IPC_RING_SLOTS;
        const uint32_t next2 = (hwNow + 1U) % TB376FC_CAM_IPC_RING_SLOTS;
        streamMarkSlotBusy(ops, ctx, hwNow);
        const int arc = streamArmWm0Slot(ops, ctx, next2, true);
        if (arc != TB376FC_CAM_OK) {
            ctx->last_error = arc;
            return arc;
        }
        ctx->write_slot      = hwNow;
        ctx->next_armed_slot = next2;
        streamClearCsidBits(ops, TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF | TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF,
                            bdSt, rxSt);
    } else {
        /* Caught EOF/wmFrameEnd cleanly inside VBI (before Frame N+1's SOF).
         * Always clear CAMIF_EOF + rxSt now; if AXI drain loop will run (!wmFrameEnd && non-TPG),
         * defer clearing bdSt until AFTER the drain loop so a pre-existing WM0_BUF_DONE bit is
         * never wiped before the drain check reads it (VBI busy-spin fix). */
        const bool deferBdClear = (ctx->mode.sensor_slot != TB376FC_CAM_SLOT_TPG && !wmFrameEnd);
        streamClearCsidBits(ops, TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF, deferBdClear ? 0U : bdSt, rxSt);
        if (ctx->next_armed_slot == s) {
            /* Missed Frame N's SOF: arm nextSlot immediately (odd) BEFORE any cache op! */
            const uint32_t nextSlot = (s + 1U) % TB376FC_CAM_IPC_RING_SLOTS;
            const int arc = streamArmWm0Slot(ops, ctx, nextSlot, true);
            if (arc != TB376FC_CAM_OK) {
                ctx->last_error = arc;
                return arc;
            }
            ctx->next_armed_slot = nextSlot;
            /* Verify SOF did not race our RUP during the tiny VBI window! */
            uint32_t postRdi0 = 0U;
            if (safeRead32(ops, b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS, &postRdi0) == TB376FC_CAM_OK &&
                (postRdi0 & TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF) != 0U) {
                /* Inspect WM0 active/current addresses to see whether HW already latched
                 * nextSlot (our RUP beat SOF -> advance write_slot=nextSlot and immediately
                 * pre-arm next2 so HW/SW never desync or stall RDI0) or re-latched slot[s]
                 * (SOF beat our RUP -> keep write_slot=s with pending nextSlot RUP). */
                uint32_t postWma0 = 0U, postWma3 = 0U;
                (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0, &postWma0);
                (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3, &postWma3);
                const uint32_t nextStart = ctx->slot_iovas[nextSlot] >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
                const uint32_t nextEnd =
                    (ctx->slot_iovas[nextSlot] + ctx->mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
                const bool hwLatchedNext =
                    (nextStart != 0U) &&
                    ((postWma0 == nextStart) ||
                     (postWma3 >= nextStart && postWma3 <= nextEnd));
                if (hwLatchedNext) {
                    const uint32_t next2 = (nextSlot + 1U) % TB376FC_CAM_IPC_RING_SLOTS;
                    streamMarkSlotBusy(ops, ctx, nextSlot);
                    const int arc2 = streamArmWm0Slot(ops, ctx, next2, true);
                    if (arc2 != TB376FC_CAM_OK) {
                        ctx->last_error = arc2;
                        return arc2;
                    }
                    ctx->write_slot      = nextSlot;
                    ctx->next_armed_slot = next2;
                    ctx->last_wma0       = postWma0;
                    ctx->last_wma3       = postWma3;
                }
                (void)streamIncFramesDropped(ctx);
                ctx->dropped_before_next = true;
                ctx->last_sof_ns         = nowNs;
                ctx->vbi_eof_consumed    = false;
                streamClearCsidBits(ops, TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF, deferBdClear ? bdSt : 0U, 0U);
                return TB376FC_CAM_OK;
            }
            ctx->write_slot = nextSlot;
            streamMarkSlotBusy(ops, ctx, nextSlot);
        } else {
            /* Normal SOF-pre-armed path: next_armed_slot was already latched in shadow ~31 ms ago. */
            const uint32_t hwNext = ctx->next_armed_slot % TB376FC_CAM_IPC_RING_SLOTS;
            ctx->write_slot = hwNext;
            streamMarkSlotBusy(ops, ctx, hwNext);
        }
        /* If wmFrameEnd beat CAMIF_EOF inside VBI, arm single-shot trailing CAMIF_EOF filter. */
        ctx->vbi_eof_consumed = (wmFrameEnd && !camifEof);
    }

    /* Bounded AXI drain wait when CAMIF_EOF beat WM0_BUF_DONE (100 us steps up to 1.0 ms,
     * strictly < GC08A8's 1.3 ms VBI so we never busy-spin across CAMIF_SOF(N+1)):
     * latch seenBd across initial + post-udelay reads, exit immediately on slot completion or
     * slot wrap (postWma3 < slotStartAddr || postWma3 > slotEndAddr + 0x100U), then clear
     * deferred/newly-latched CSID_BUF_DONE & VFE_BUS_IRQ BEFORE dc ivac & publishing so:
     *   (1) bottom rows finish draining to DRAM before CPU cache invalidation, and
     *   (2) late BUF_DONE cannot stay latched into Frame N+1 and trigger premature wmFrameEnd! */
    if (ctx->mode.sensor_slot != TB376FC_CAM_SLOT_TPG && !wmFrameEnd) {
        uint32_t postBd = bdSt;
        uint32_t seenBd = bdSt & TB376FC_CAM_CSID_WM0_BUF_DONE_MASK;
        uint32_t postWma3 = wma3;
        bool drained = false;
        if (!camifSof) {
            for (uint32_t drainIter = 0U; ; ++drainIter) {
                if (seenBd != 0U && postWma3 >= slotEndAddr && postWma3 <= (slotEndAddr + 0x100U)) {
                    drained = true;
                    break;
                }
                if (postWma3 < slotStartAddr || postWma3 > (slotEndAddr + 0x100U)) {
                    /* Exited slot (wrap s=5->0) or empty startup (wma3==0): stop spinning (0 us),
                     * and ONLY promote drained if WM0 genuinely completed a frame (seenBd && postWma3!=0)
                     * so Rear startup_empty_eof (wma3==0, bdSt==0) keeps wmFrameEnd==false! */
                    if (seenBd != 0U && postWma3 != 0U) {
                        drained = true;
                    }
                    break;
                }
                if (drainIter >= 10U) {
                    break;
                }
                doUdelay(ops, 100U);
                (void)safeRead32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS, &postBd);
                seenBd |= (postBd & TB376FC_CAM_CSID_WM0_BUF_DONE_MASK);
                (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3, &postWma3);
            }
        } else if (postWma3 > slotStartAddr && postWma3 < slotEndAddr) {
            for (uint32_t drainIter = 0U; ; ++drainIter) {
                if (postWma3 >= slotEndAddr || postWma3 < slotStartAddr) {
                    drained = true;
                    break;
                }
                if (drainIter >= 10U) {
                    break;
                }
                doUdelay(ops, 100U);
                (void)safeRead32(ops, b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS, &postBd);
                seenBd |= (postBd & TB376FC_CAM_CSID_WM0_BUF_DONE_MASK);
                (void)safeRead32(ops, b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3, &postWma3);
            }
        }
        ctx->last_bd_st = postBd;
        ctx->last_wma3  = postWma3;
        const uint32_t clearBd = (camifSof ? 0U : bdSt) |
                                 (postBd & TB376FC_CAM_CSID_WM0_BUF_DONE_MASK) |
                                 seenBd;
        if (clearBd != 0U) {
            streamClearCsidBits(ops, 0U, clearBd, 0U);
        }
        uint32_t postBusSt0 = 0U;
        if (safeRead32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0, &postBusSt0) == TB376FC_CAM_OK &&
            postBusSt0 != 0U) {
            (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, postBusSt0);
            (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CMD, 1U);
            (void)safeWrite32(ops, b + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0, 0U);
        }
        if (drained) {
            wmFrameEnd = true;
        } else if (postWma3 > slotStartAddr && postWma3 < slotEndAddr) {
            /* Unfinished AXI drain after 1.0 ms cap: WM0 is strictly mid-slot
             * (slotStartAddr < postWma3 < slotEndAddr), so drop without dc ivac or
             * publishing torn bottom rows to userspace. Note: on real SM8735P VFE-Lite0,
             * WM0_ADDR_STATUS3 holds slotStartAddr throughout VBI until next CAMIF_SOF
             * (critical for Rear OV13B10 8.54 ms VBI), so postWma3 == slotStartAddr is
             * a normal completed frame after the 1.0 ms AXI drain cushion! */
            (void)streamIncFramesDropped(ctx);
            ctx->dropped_before_next = true;
            return TB376FC_CAM_OK;
        }
    }

    uint8_t *slotVa = ctx->ring_va + ctx->slot_offsets[s];

    /* 2. Invalidate-only (dc ivac) of completed detached RAW10 slot BEFORE reading/publishing */
    if (ops->cache_inval) {
        ops->cache_inval(ops->ctx, slotVa, ctx->mode.raw_frame_bytes);
    }
    doBarrier(ops);

    /* Rear OV13B10 startup empty-Frame-0 guard (HW/SW phase is already cleanly advanced!) */
    if (ctx->seq == 0ULL &&
        ctx->mode.sensor_slot == TB376FC_CAM_SLOT_REAR &&
        !wmFrameEnd &&
        ctx->startup_empty_eof < 2U) {
        const size_t midOff = (ctx->mode.raw_frame_bytes / 2U) & ~static_cast<size_t>(0xfffU);
        bool sawPx = false;
        for (size_t k = 0U; k < 4096U; ++k) {
            if (slotVa[k] != 0U ||
                (midOff >= 4096U && (midOff + k) < ctx->mode.raw_frame_bytes && slotVa[midOff + k] != 0U)) {
                sawPx = true;
                break;
            }
        }
        if (!sawPx) {
            ctx->startup_empty_eof += 1U;
            (void)streamIncFramesDropped(ctx);
            return TB376FC_CAM_OK;
        }
    }

    /* Re-verify SMMU CB_FSR clean after completed frame DMA */
    const int postSmmuRc = streamReadSmmuFsr(ops, ctx, &curFsr);
    ctx->last_smmu_fsr = curFsr;
    if (postSmmuRc != TB376FC_CAM_OK) {
        __atomic_store_n(&ctx->last_error, postSmmuRc, __ATOMIC_RELEASE);
        return postSmmuRc;
    }

    /* Build & publish FrameMeta into shared RingHeader with odd/even slot_gen fence */
    ctx->seq += 1ULL;
    const uint64_t nextCaptured = __atomic_load_n(&ctx->frames_captured, __ATOMIC_RELAXED) + 1ULL;
    __atomic_store_n(&ctx->frames_captured, nextCaptured, __ATOMIC_RELEASE);
    ctx->slots_written_mask |= (1U << s);
    /* Clear non-SOF/EOF sticky upper RDI0 IRQ bits ONCE after Frame 0/1 (or post soft-rec)
     * so any subsequent uc err-hw / uc soft-rec isolates the exact stalled-frame error bits! */
    if (!ctx->rdi0_sticky_cleared) {
        const uint32_t upperRdi0 = rdi0St &
            ~(TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF | TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF);
        if (upperRdi0 != 0U) {
            streamClearCsidBits(ops, upperRdi0, 0U, 0U);
        }
        ctx->rdi0_sticky_cleared = true;
    }
    const uint64_t frameTsNs = doNowNs(ops);
    ctx->last_frame_ns = frameTsNs;

    uint32_t frameFlags = ctx->mode.flags & TB376FC_CAM_IPC_FLAG_COLOR_BAR;
    if (ctx->ae_applied_flag != 0U) {
        frameFlags |= TB376FC_CAM_IPC_FLAG_AE_UPDATED;
        ctx->ae_applied_flag = 0U;
    }
    if (ctx->focus_applied_flag != 0U) {
        frameFlags |= TB376FC_CAM_IPC_FLAG_FOCUS_UPDATED;
        ctx->focus_applied_flag = 0U;
    }
    if (ctx->dropped_before_next) {
        frameFlags |= TB376FC_CAM_IPC_FLAG_DROPPED_BEFORE;
        ctx->dropped_before_next = false;
    }
    if (ctx->thermal_warn_active) {
        frameFlags |= TB376FC_CAM_IPC_FLAG_THERMAL_WARN;
    }

    const uint32_t curExp = __atomic_load_n(&ctx->cur_exposure_lines, __ATOMIC_ACQUIRE);
    const uint32_t curGain = __atomic_load_n(&ctx->cur_gain_x256, __ATOMIC_ACQUIRE);
    const uint64_t curDropped = __atomic_load_n(&ctx->frames_dropped, __ATOMIC_ACQUIRE);

    Tb376fcCamIpcFrameMeta meta;
    tb376fc_cam_zero_volatile(&meta, sizeof(meta));
    meta.magic          = TB376FC_CAM_IPC_FRAME_MAGIC;
    meta.abi_version    = TB376FC_CAM_IPC_ABI_VERSION;
    meta.seq            = ctx->seq;
    meta.timestamp_ns   = frameTsNs;
    meta.slot_index     = s;
    meta.slot_offset    = ctx->slot_offsets[s];
    meta.payload_bytes  = ctx->mode.raw_frame_bytes;
    meta.raw_stride     = ctx->mode.raw_stride;
    meta.raw_width      = ctx->mode.raw_width;
    meta.raw_height     = ctx->mode.raw_height;
    meta.exposure_lines = curExp;
    meta.exposure_us    = streamExpLinesToUs(curExp, ctx->line_time_ns);
    meta.gain_x256      = curGain;
    meta.sensor_id      = ctx->sensor_chip_id;
    meta.sensor_slot    = static_cast<uint16_t>(ctx->mode.sensor_slot);
    meta.bayer_order    = ctx->mode.bayer_order;
    meta.flags          = frameFlags;
    meta.dropped_frames = static_cast<uint32_t>(curDropped);
    meta.temp_deci_c    = (ctx->cur_temp_dc != 0) ? ctx->cur_temp_dc : ctx->peak_temp_dc;
    meta.smmu_fsr       = ctx->last_smmu_fsr;
    meta.line_time_ns   = ctx->line_time_ns;
    meta.black_level    = ctx->mode.black_level;

    Tb376fcCamIpcRingHeader *hdr = reinterpret_cast<Tb376fcCamIpcRingHeader *>(ctx->ring_va);
    if ((hdr->slot_gen[s] & 1U) == 0U) {
        hdr->slot_gen[s] += 1U; /* odd = updating */
        doBarrier(ops);
    }
    camCopyVolatile(&hdr->slots[s], &meta, sizeof(meta));
    hdr->latest_slot     = s;
    hdr->frames_captured = nextCaptured;
    hdr->frames_dropped  = curDropped;
    hdr->latest_seq      = ctx->seq;
    doBarrier(ops);
    hdr->slot_gen[s] += 1U; /* even = stable */
    doBarrier(ops);

    if (out_meta) {
        camCopyVolatile(out_meta, &meta, sizeof(meta));
    }
    if (out_frame_ready) {
        *out_frame_ready = true;
    }
    return TB376FC_CAM_OK;
}

extern "C" int tb376fc_cam_stream_apply_ae_gain(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamStreamCtx *ctx,
    const Tb376fcCamIpcAeGainReq *req,
    Tb376fcCamIpcAeGainResp *out_resp) {
    if (!ops || !ctx || !req || !out_resp) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (!ctx->active) {
        return TB376FC_CAM_ERR_STATE;
    }

    const int crc = tb376fc_cam_ipc_clamp_ae_gain(
        ctx->mode.sensor_slot,
        ctx->cur_exposure_lines,
        ctx->cur_gain_x256,
        ctx->vts_lines,
        req,
        out_resp);
    if (crc != TB376FC_CAM_OK) {
        return crc;
    }

    const uint32_t exp  = out_resp->applied_exposure_lines;
    const uint32_t gain = out_resp->applied_gain_x256;
    const uint64_t nowNs = doNowNs(ops);
    int wrc = TB376FC_CAM_OK;

    const uint32_t kAeCciMaxPolls = 160U; /* <= 8 ms cap so live AE CCI never crosses VBI */
    if (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_FRONT) {
        const uint32_t gcGainReg = gain << 2; /* 1.0x=256 -> 0x0400, 16.0x=4096 -> 0x4000 */
        const Tb376fcCamReg8Pair aePairs[6] = {
            { TB376FC_CAM_GC08A8_REG_GROUP_HOLD, UINT8_C(0x01), 0U },
            { TB376FC_CAM_GC08A8_REG_EXP_HI,     static_cast<uint8_t>((exp >> 8) & 0xffU), 0U },
            { TB376FC_CAM_GC08A8_REG_EXP_LO,     static_cast<uint8_t>(exp & 0xffU), 0U },
            { TB376FC_CAM_GC08A8_REG_GAIN_HI,    static_cast<uint8_t>((gcGainReg >> 8) & 0xffU), 0U },
            { TB376FC_CAM_GC08A8_REG_GAIN_LO,    static_cast<uint8_t>(gcGainReg & 0xffU), 0U },
            { TB376FC_CAM_GC08A8_REG_GROUP_HOLD, UINT8_C(0x00), 0U }
        };
        uint32_t nw = 0U;
        wrc = cciWriteTableImpl(
            ops, 1U, ctx->active_cci_freq, TB376FC_CAM_FRONT_GC08A8_SID7,
            aePairs, 6U, nowNs, false, kAeCciMaxPolls, &nw);
        ctx->i2c_writes_sent += nw;
        if (wrc != TB376FC_CAM_OK) {
            /* Best-effort GROUP_HOLD release so a transient CCI NACK never wedges sensor frames. */
            const Tb376fcCamReg8Pair rel[1] = { { TB376FC_CAM_GC08A8_REG_GROUP_HOLD, UINT8_C(0x00), 0U } };
            uint32_t rnw = 0U;
            (void)cciWriteTableImpl(ops, 1U, ctx->active_cci_freq, TB376FC_CAM_FRONT_GC08A8_SID7,
                                    rel, 1U, nowNs, true, kAeCciMaxPolls, &rnw);
        }
    } else if (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_REAR) {
        /* Factory com.qti.sensor.malbec_ov13b10.so (FillExposureSettings @ 0x63e8..0x64c4):
         * write analog gain threshold tuning reg 0x37c9 (0x64 if gain < 1.5x else 0x60) inside GROUP_HOLD. */
        const uint8_t againTune = (gain < TB376FC_CAM_OV13B10_AGAIN_TUNE_THR)
            ? TB376FC_CAM_OV13B10_AGAIN_TUNE_LO
            : TB376FC_CAM_OV13B10_AGAIN_TUNE_HI;
        const Tb376fcCamReg8Pair aePairs[9] = {
            { TB376FC_CAM_OV13B10_REG_GROUP_HOLD, UINT8_C(0x00), 0U },
            { TB376FC_CAM_OV13B10_REG_EXP_2,      static_cast<uint8_t>((exp >> 16) & 0xffU), 0U },
            { TB376FC_CAM_OV13B10_REG_EXP_1,      static_cast<uint8_t>((exp >> 8) & 0xffU), 0U },
            { TB376FC_CAM_OV13B10_REG_EXP_0,      static_cast<uint8_t>(exp & 0xffU), 0U },
            { TB376FC_CAM_OV13B10_REG_GAIN_HI,    static_cast<uint8_t>((gain >> 8) & 0x1fU), 0U },
            { TB376FC_CAM_OV13B10_REG_GAIN_LO,    static_cast<uint8_t>(gain & 0xffU), 0U },
            { TB376FC_CAM_OV13B10_REG_AGAIN_TUNE, againTune, 0U },
            { TB376FC_CAM_OV13B10_REG_GROUP_HOLD, UINT8_C(0x10), 0U },
            { TB376FC_CAM_OV13B10_REG_GROUP_HOLD, UINT8_C(0xa0), 0U }
        };
        uint32_t nw = 0U;
        wrc = cciWriteTableImpl(
            ops, 0U, ctx->active_cci_freq, TB376FC_CAM_REAR_OV13B10_SID7,
            aePairs, 9U, nowNs, false, kAeCciMaxPolls, &nw);
        ctx->i2c_writes_sent += nw;
        if (wrc != TB376FC_CAM_OK) {
            const Tb376fcCamReg8Pair rel[1] = { { TB376FC_CAM_OV13B10_REG_GROUP_HOLD, UINT8_C(0x10), 0U } };
            uint32_t rnw = 0U;
            (void)cciWriteTableImpl(ops, 0U, ctx->active_cci_freq, TB376FC_CAM_REAR_OV13B10_SID7,
                                    rel, 1U, nowNs, true, kAeCciMaxPolls, &rnw);
        }
    }

    if (wrc != TB376FC_CAM_OK) {
        out_resp->status = wrc;
        return wrc;
    }

    __atomic_store_n(&ctx->cur_exposure_lines, exp, __ATOMIC_RELEASE);
    __atomic_store_n(&ctx->cur_gain_x256, gain, __ATOMIC_RELEASE);
    ctx->ae_applied_flag = 1U;
    tb376fc_cam_stream_touch_activity(ops, ctx);
    out_resp->status = TB376FC_CAM_OK;
    return TB376FC_CAM_OK;
}

extern "C" uint16_t tb376fc_cam_vcm_clamp_dac(int32_t raw_dac) {
    if (raw_dac <= 0) {
        return 0U;
    }
    if (raw_dac >= static_cast<int32_t>(TB376FC_CAM_VCM_GT9772_DAC_MAX)) {
        return TB376FC_CAM_VCM_GT9772_DAC_MAX;
    }
    return static_cast<uint16_t>(raw_dac);
}

extern "C" uint16_t tb376fc_cam_vcm_slew_step(uint16_t cur_dac, uint16_t target_dac, uint16_t max_step) {
    const uint16_t cur = tb376fc_cam_vcm_clamp_dac(static_cast<int32_t>(cur_dac));
    const uint16_t tgt = tb376fc_cam_vcm_clamp_dac(static_cast<int32_t>(target_dac));
    if (max_step == 0U || cur == tgt) {
        return tgt;
    }
    if (tgt > cur) {
        const uint16_t diff = static_cast<uint16_t>(tgt - cur);
        return (diff <= max_step) ? tgt : static_cast<uint16_t>(cur + max_step);
    }
    const uint16_t diff = static_cast<uint16_t>(cur - tgt);
    return (diff <= max_step) ? tgt : static_cast<uint16_t>(cur - max_step);
}

extern "C" int tb376fc_cam_stream_set_focus_dac(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamStreamCtx *ctx,
    uint16_t dac) {
    if (!ops || !ctx) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (!ctx->active || ctx->mode.sensor_slot != TB376FC_CAM_SLOT_REAR || !ctx->vcm_ready) {
        return TB376FC_CAM_ERR_STATE;
    }
    const uint16_t clamped = tb376fc_cam_vcm_clamp_dac(static_cast<int32_t>(dac));
    const uint32_t wDac[1] = {
        cciPackWriteReg8Val16Be(TB376FC_CAM_VCM_GT9772_REG_DAC, static_cast<uint16_t>(clamped & 0x03ffU))
    };
    const int rc = cciExecRawWriteBatch(
        ops, 0U, ctx->active_cci_freq, TB376FC_CAM_VCM_GT9772_SID7,
        wDac, 1U, doNowNs(ops), false, 160U);
    if (rc == TB376FC_CAM_OK) {
        __atomic_store_n(&ctx->vcm_dac, clamped, __ATOMIC_RELEASE);
        ctx->focus_applied_flag = 1U;
        ctx->i2c_writes_sent += 1U;
        tb376fc_cam_stream_touch_activity(ops, ctx);
    }
    return rc;
}

extern "C" int tb376fc_cam_stream_set_focus_dac_slew(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamStreamCtx *ctx,
    uint16_t target_dac,
    uint16_t max_step,
    uint32_t step_delay_us) {
    if (!ops || !ctx) {
        return TB376FC_CAM_ERR_ARG;
    }
    if (!ctx->active || ctx->mode.sensor_slot != TB376FC_CAM_SLOT_REAR || !ctx->vcm_ready) {
        return TB376FC_CAM_ERR_STATE;
    }
    const uint16_t target = tb376fc_cam_vcm_clamp_dac(static_cast<int32_t>(target_dac));
    uint16_t cur = tb376fc_cam_vcm_clamp_dac(
        static_cast<int32_t>(__atomic_load_n(&ctx->vcm_dac, __ATOMIC_ACQUIRE)));
    if (max_step == 0U || cur == target) {
        return tb376fc_cam_stream_set_focus_dac(ops, ctx, target);
    }
    const uint32_t boundedDelayUs = (step_delay_us > 2000U) ? 2000U : step_delay_us;
    for (uint32_t iter = 0U; iter < 1024U; ++iter) {
        const uint16_t next = tb376fc_cam_vcm_slew_step(cur, target, max_step);
        const int rc = tb376fc_cam_stream_set_focus_dac(ops, ctx, next);
        if (rc != TB376FC_CAM_OK) {
            return rc;
        }
        cur = next;
        if (cur == target) {
            return TB376FC_CAM_OK;
        }
        if (boundedDelayUs > 0U) {
            doUdelay(ops, boundedDelayUs);
        }
    }
    return TB376FC_CAM_OK;
}

extern "C" bool tb376fc_cam_should_unmap_user_ring(Tb376fcCamTeardownOrigin origin) {
    switch (origin) {
        case TB376FC_CAM_TEARDOWN_CLIENT_CLOSE:
        case TB376FC_CAM_TEARDOWN_SEL_CLOSE:
        case TB376FC_CAM_TEARDOWN_OPEN_ROLLBACK:
            return true;
        case TB376FC_CAM_TEARDOWN_ASYNC_SLEEP:
        case TB376FC_CAM_TEARDOWN_ASYNC_WORKER:
        default:
            return false;
    }
}

extern "C" void tb376fc_cam_stream_mark_teardown_origin(
    Tb376fcCamStreamCtx *ctx,
    void *ring_va,
    Tb376fcCamTeardownOrigin origin,
    int *inout_stream_error) {
    if (origin != TB376FC_CAM_TEARDOWN_ASYNC_SLEEP) {
        return;
    }
    if (inout_stream_error && *inout_stream_error == TB376FC_CAM_OK) {
        *inout_stream_error = TB376FC_CAM_ERR_SLEEP_ABORT;
    }
    if (ctx) {
        int expErr = TB376FC_CAM_OK;
        (void)__atomic_compare_exchange_n(
            &ctx->last_error, &expErr, TB376FC_CAM_ERR_SLEEP_ABORT,
            false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
    }
    void *hdrPtr = ring_va ? ring_va : (ctx ? static_cast<void *>(ctx->ring_va) : nullptr);
    if (hdrPtr != nullptr) {
        Tb376fcCamIpcRingHeader *hdr = reinterpret_cast<Tb376fcCamIpcRingHeader *>(hdrPtr);
        if (__atomic_load_n(&hdr->last_error, __ATOMIC_ACQUIRE) == TB376FC_CAM_OK) {
            __atomic_store_n(&hdr->last_error, TB376FC_CAM_ERR_SLEEP_ABORT, __ATOMIC_RELEASE);
        }
    }
}

extern "C" int tb376fc_cam_stream_close(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    Tb376fcCamStreamCtx *ctx,
    Tb376fcCamShutdownAudit *out_audit) {
    if (!ops || !rails || !ctx || !out_audit) {
        return TB376FC_CAM_ERR_ARG;
    }
    tb376fc_cam_zero_volatile(out_audit, sizeof(*out_audit));

    /* 1. Stop sensor streaming first (ignore_abort=true so teardown always runs cleanly) */
    if (ctx->stream_on_sent) {
        const uint16_t streamReg = (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_REAR)
            ? TB376FC_CAM_REAR_OV13B10_REG_STREAM
            : TB376FC_CAM_FRONT_GC08A8_REG_STREAM;
        const Tb376fcCamReg8Pair stopPair[1] = {
            { streamReg, UINT8_C(0x00), 0U }
        };
        const uint32_t master = (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_REAR) ? 0U : 1U;
        const uint8_t  sid7   = (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_REAR)
            ? TB376FC_CAM_REAR_OV13B10_SID7
            : TB376FC_CAM_FRONT_GC08A8_SID7;
        uint32_t nw = 0U;
        (void)cciWriteTableImpl(
            ops, master, ctx->active_cci_freq, sid7,
            stopPair, 1U, ctx->open_ns, true, kPollLimitShort, &nw);
        ctx->i2c_writes_sent += nw;
        ctx->stream_on_sent = false;
        doMsleep(ops, 5U);
    }

    /* 2. Stop TPG13 / WM0 / RDI0 / CSID / CSIPHY while clocks + GDSC are still ON */
    if (ctx->gdsc_enabled && ctx->ife_clocks_enabled) {
        if (ctx->tpg_running) {
            (void)safeWrite32(ops, TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_TOP_CLEAR, 0U);
            (void)safeWrite32(ops, TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_CTRL, 0U);
            ctx->tpg_running = false;
        }
        (void)safeWrite32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_CFG, 0U);
        (void)safeWrite32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RDI0_CTRL, 0U);
        (void)safeWrite32(ops, TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_CTRL, 0U);
        if (ctx->csiphy_enabled) {
            if (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_REAR) {
                quiesceCsiphyQuiet(ops, TB376FC_CAM_CSIPHY3_BASE);
            } else {
                quiesceCsiphy0Quiet(ops);
            }
            ctx->csiphy_enabled = false;
        }
        doBarrier(ops);
    }

    /* 3. Unbind APPS_SMMU CB & snapshot final CB_FSR before releasing pages */
    if (ctx->smmu.valid) {
        (void)tb376fc_cam_smmu_unbind(ops, &ctx->smmu);
        ctx->last_smmu_fsr = ctx->smmu.cb_fsr;
    }

    /* 4. Park Rear GT9772 VCM smoothly (ldob14 OFF) & execute exact sensor-specific power-down sequence */
    if (ctx->vcm_powered) {
        vcmGt9772ParkAndPowerOff(ops, rails, ctx);
    }
    if (ctx->sensor_powered) {
        if (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_REAR) {
            powerDownRearExact(ops, rails);
        } else if (ctx->mode.sensor_slot == TB376FC_CAM_SLOT_FRONT) {
            powerDownFrontGc08a8Exact(ops, rails);
            suspendFrontGpios(ops);
        }
        ctx->sensor_powered = false;
    }

    /* 5. Mandatory full shutdown & readback audit (0 mW idle, NEVER touches shared ldob2/ldob4!) */
    const int auditRc = tb376fc_cam_force_shutdown_and_audit(ops, rails, out_audit);
    ctx->gdsc_enabled       = false;
    ctx->ife_clocks_enabled = false;
    ctx->active             = false;

    if (ctx->ring_va != nullptr) {
        Tb376fcCamIpcRingHeader *hdr = reinterpret_cast<Tb376fcCamIpcRingHeader *>(ctx->ring_va);
        __atomic_store_n(&hdr->last_error, ctx->last_error, __ATOMIC_RELEASE);
        doBarrier(ops);
        __atomic_store_n(
            &hdr->active_state,
            (ctx->last_error != TB376FC_CAM_OK)
                ? TB376FC_CAM_RING_STATE_ERROR
                : TB376FC_CAM_RING_STATE_CLOSED,
            __ATOMIC_RELEASE);
        doBarrier(ops);
        ctx->ring_va = nullptr;
    }

    return auditRc;
}

extern "C" int tb376fc_cam_run_ring_selftest(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    const Tb376fcCamIpcOpenReq *req,
    uint32_t target_frames,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint8_t *ring_va,
    uint64_t ring_pa,
    const uint64_t *ring_page_pas,
    size_t ring_bytes,
    Tb376fcCamRingSelftestResult *out_res) {
    if (!ops || !rails || !req || !pt_pool_va || !ring_va || !out_res || target_frames == 0U) {
        return TB376FC_CAM_ERR_ARG;
    }
    tb376fc_cam_zero_volatile(out_res, sizeof(*out_res));
    out_res->smmu_cb       = -1;
    out_res->target_frames = target_frames;
    out_res->sensor_slot   = static_cast<uint16_t>(req->sensor_slot);

    Tb376fcCamStreamCtx ctx;
    tb376fc_cam_zero_volatile(&ctx, sizeof(ctx));

    const uint64_t testStartNs = doNowNs(ops);
    int status = tb376fc_cam_stream_open(
        ops, rails, req,
        pt_pool_va, pt_pool_pa, pt_pool_bytes,
        ring_va, ring_pa, ring_page_pas, ring_bytes,
        &ctx);

    out_res->sensor_chip_id = ctx.sensor_chip_id;
    out_res->smmu_cb        = ctx.smmu.cb_index;
    out_res->peak_temp_dc   = ctx.peak_temp_dc;
    out_res->thermal_tripped  = ctx.thermal_tripped;
    out_res->watchdog_tripped = ctx.watchdog_tripped;

    if (status != TB376FC_CAM_OK) {
        (void)tb376fc_cam_force_shutdown_and_audit(ops, rails, &out_res->shutdown);
        out_res->status = status;
        return status;
    }

    uint64_t prevSeq = 0ULL;
    uint32_t lastSlot = 0U;
    uint32_t maxPolls = target_frames * 80U;
    if (maxPolls < 400U) {
        maxPolls = 400U;
    }
    if (maxPolls > 12000U) {
        maxPolls = 12000U;
    }

    for (uint32_t poll = 0U; poll < maxPolls && ctx.frames_captured < target_frames; ++poll) {
        const uint64_t nowNs = doNowNs(ops);
        if (nowNs >= testStartNs && (nowNs - testStartNs) >= TB376FC_CAM_RING_SELFTEST_CAP_NS) {
            status = TB376FC_CAM_ERR_WATCHDOG;
            ctx.watchdog_tripped = true;
            break;
        }
        bool ready = false;
        Tb376fcCamIpcFrameMeta meta;
        tb376fc_cam_zero_volatile(&meta, sizeof(meta));
        const int prc = tb376fc_cam_stream_poll_step(ops, &ctx, &ready, &meta);
        if (prc != TB376FC_CAM_OK) {
            status = prc;
            break;
        }
        if (ready) {
            /* Consumer dequeued frame: refresh idle watchdog activity timestamp! */
            tb376fc_cam_stream_touch_activity(ops, &ctx);
            if (meta.seq != (prevSeq + 1ULL)) {
                status = TB376FC_CAM_ERR_STATE;
                break;
            }
            prevSeq  = meta.seq;
            lastSlot = meta.slot_index % TB376FC_CAM_IPC_RING_SLOTS;
            if (meta.seq == 1ULL) {
                /* Compute first-frame CRC on sample/full buffer */
                Tb376fcCamRaw10Stats firstSt;
                tb376fc_cam_compute_raw10_stats(
                    ring_va + meta.slot_offset,
                    meta.raw_width,
                    meta.raw_height,
                    meta.raw_stride,
                    &firstSt);
                out_res->first_frame_crc32 = firstSt.crc32;
            }
        } else {
            doMsleep(ops, 1U);
        }
    }

    if (status == TB376FC_CAM_OK && ctx.frames_captured < target_frames) {
        status = TB376FC_CAM_ERR_DMA_TIMEOUT;
    }

    const uint64_t testEndNs = doNowNs(ops);
    out_res->frames_captured    = static_cast<uint32_t>(ctx.frames_captured);
    out_res->frames_dropped     = static_cast<uint32_t>(ctx.frames_dropped);
    out_res->slots_written_mask = ctx.slots_written_mask;
    out_res->peak_temp_dc       = ctx.peak_temp_dc;
    out_res->thermal_tripped    = ctx.thermal_tripped;
    out_res->watchdog_tripped   = ctx.watchdog_tripped;
    out_res->elapsed_ms         = (testEndNs >= testStartNs)
        ? static_cast<uint32_t>((testEndNs - testStartNs) / UINT64_C(1000000))
        : 0U;

    const int closeRc = tb376fc_cam_stream_close(ops, rails, &ctx, &out_res->shutdown);
    out_res->smmu_fsr       = ctx.smmu.cb_fsr;
    out_res->smmu_fsr_clean =
        ((ctx.smmu.cb_fsr & TB376FC_CAM_SMMU_CB_FSR_FAULT_MASK) == 0U) &&
        (ctx.smmu.sgfsr == 0U);

    /* Compute last-frame RAW10 stats AFTER hardware is cleanly powered OFF! */
    if (out_res->frames_captured > 0U) {
        Tb376fcCamRaw10Stats lastSt;
        tb376fc_cam_compute_raw10_stats(
            ring_va + ctx.slot_offsets[lastSlot],
            ctx.mode.raw_width,
            ctx.mode.raw_height,
            ctx.mode.raw_stride,
            &lastSt);
        out_res->last_frame_crc32 = lastSt.crc32;
        out_res->last_frame_nzpx  = lastSt.nonzero_pixels;
        out_res->last_min_luma    = lastSt.min_luma;
        out_res->last_mean_luma   = lastSt.mean_luma;
        out_res->last_max_luma    = lastSt.max_luma;
    }

    if (status == TB376FC_CAM_OK) {
        const uint32_t wantMask = (target_frames >= TB376FC_CAM_IPC_RING_SLOTS)
            ? ((UINT32_C(1) << TB376FC_CAM_IPC_RING_SLOTS) - 1U)
            : ((UINT32_C(1) << target_frames) - 1U);
        if (!out_res->smmu_fsr_clean) {
            status = TB376FC_CAM_ERR_SMMU;
        } else if ((out_res->slots_written_mask & wantMask) != wantMask) {
            status = TB376FC_CAM_ERR_STATE;
        } else if (out_res->last_frame_nzpx == 0U) {
            status = TB376FC_CAM_ERR_DMA_TIMEOUT;
        } else if (closeRc != TB376FC_CAM_OK) {
            status = closeRc;
        }
    }

    out_res->status = status;
    return status;
}
