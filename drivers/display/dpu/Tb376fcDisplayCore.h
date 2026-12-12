// SPDX-License-Identifier: BSD-2-Clause-Patent
// Track P9 Display, Backlight Resilience & Early Boot Core for Lenovo Xiaoxin Pad Pro 13 (TB376FC / SM8735P).
// Dual-mode header (arm64e XNU kernel -mgeneral-regs-only -fno-builtin AND host C++17 ASan+UBSan).
//
// Builds on proven P8 120 Hz DPU/DFPS/RPMh/Boot-Clean core and adds P9 Issue #6b fixes:
//   - Eliminates inBootAutoDimRamp downward-drag deadlock + tracks DisplayBrightnessSliderPosition
//   - Enforces non-zero IODisplayParameters["brightness"]["value"] across sleep/respring
//   - Self-heals panelPowered desync & handles backboardd/SpringBoard respring client reopen
//   - Hardens dual-I2C AW99706 GENI SE2/SE9 with CANCEL->ABORT recovery & bounded retry
#ifndef TB376FC_DISPLAY_CORE_H
#define TB376FC_DISPLAY_CORE_H
#ifndef TB376FC_DISPLAY_CORE_H
#define TB376FC_DISPLAY_CORE_H
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef TB376FC_RPMH_DRV2_LOCK_DECLARED
#define TB376FC_RPMH_DRV2_LOCK_DECLARED 1
#if defined(__APPLE__)
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak_import));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak_import));
#else
extern void tb376fc_rpmh_drv2_lock(void) __attribute__((weak));
extern void tb376fc_rpmh_drv2_unlock(void) __attribute__((weak));
#endif
#endif

// ============================================================================
// 0. Iron-Law Physical Memory Safety:
//    - disp_rdump_region / tz_rdump_region [0xfc800000, 0xfd000000)
//    - High-DRAM firmware reserved region  [0x9f4110000, 0xa00000000)
// ============================================================================
#define TB376FC_DISP_DISP_RDUMP_BASE          UINT64_C(0x00000000fc800000)
#define TB376FC_DISP_DISP_RDUMP_END           UINT64_C(0x00000000fd000000)
#define TB376FC_DISP_HIGH_RESV_BASE           UINT64_C(0x00000009f4110000)
#define TB376FC_DISP_HIGH_RESV_END            UINT64_C(0x0000000a00000000)

static inline bool tb376fcDispOverlapsRange(uint64_t pa, uint64_t len, uint64_t rBase, uint64_t rEnd) {
    if (len == 0ULL) {
        return false;
    }
    const uint64_t end = (pa <= (UINT64_MAX - len)) ? (pa + len) : UINT64_MAX;
    return (pa < rEnd) && (end > rBase);
}

static inline bool tb376fcDispIsForbiddenPhysRange(uint64_t pa, uint64_t len) {
    return tb376fcDispOverlapsRange(pa, len, TB376FC_DISP_DISP_RDUMP_BASE, TB376FC_DISP_DISP_RDUMP_END) ||
           tb376fcDispOverlapsRange(pa, len, TB376FC_DISP_HIGH_RESV_BASE, TB376FC_DISP_HIGH_RESV_END);
}
#define TB376FC_DISP_DISP_OPAQUE_BLACK_BGRA   UINT32_C(0xff000000)

static inline void tb376fcDispDsbSy(void) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

static inline void tb376fcDispDsbLd(void) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb ld" ::: "memory");
#endif
}

static inline void tb376fcDispDsbSt(void) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb st" ::: "memory");
#endif
}

static inline bool tb376fcDispDispOverlapsRdump(uint64_t physAddr, uint64_t bytes) {
    if (bytes == 0ULL) {
        return true;
    }
    if (bytes - 1ULL > UINT64_MAX - physAddr) {
        return true;
    }
    const uint64_t end = physAddr + bytes;
    return (physAddr < TB376FC_DISP_DISP_RDUMP_END) && (end > TB376FC_DISP_DISP_RDUMP_BASE);
}

static inline bool tb376fcDispDispIsSafeFbRange(uint64_t physAddr, uint64_t bytes) {
    if (physAddr == 0ULL || bytes == 0ULL) {
        return false;
    }
    if (bytes - 1ULL > UINT64_MAX - physAddr) {
        return false;
    }
    return !tb376fcDispDispOverlapsRdump(physAddr, bytes);
}

// ============================================================================
// 1. Pillar 1A: Active-Only RPMh Display Floor Voter (apps_rsc-drv-2 @ 0x17a20000)
//    Completely independent of GPU GMU's RSC DRV so GPU DCVS idle drops
//    (bw=3) can NEVER starve 120 Hz Dual-DSI display scanout.
// ============================================================================
#define TB376FC_DISP_APPS_RSC_DRV2_PA         UINT64_C(0x0000000017a20000)
#define TB376FC_DISP_APPS_RSC_DRV2_SIZE       UINT64_C(0x0000000000010000)
#define TB376FC_DISP_APPS_RSC_TCS_OFFSET      UINT32_C(0x00000d00)
#define TB376FC_DISP_APPS_RSC_TCS_DISTANCE    UINT32_C(0x000002a0)
#define TB376FC_DISP_APPS_RSC_ACTIVE_COUNT    UINT32_C(2)

#define TB376FC_DISP_RPMH_MSGID_WRITE_WAIT    UINT32_C(0x00010108)
#define TB376FC_DISP_RPMH_MSGID_WRITE_FIRE    UINT32_C(0x00010008)
#define TB376FC_DISP_RPMH_TCS_CTRL_SYNC_MODE  (UINT32_C(1) << 16)
#define TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER    (UINT32_C(1) << 24)
#define TB376FC_DISP_RPMH_CMD_STAT_ISSUED     (UINT32_C(1) << 8)
#define TB376FC_DISP_RPMH_CMD_STAT_COMPL      (UINT32_C(1) << 16)

// Verified SM8735 cmd-db.txt ARC voltage corners:
//   mmcx.lvl (0x30080): hlvl 6 = 0x0140 (320 = NOM_L1, required for 600 MHz MDP_CLK)
//   mx.lvl   (0x30010): hlvl 9 = 0x0180 (384 = TURBO >= 320, also matches Audio P7 MX_LVL=9)
#define TB376FC_DISP_CMDDB_ARC_MX_LVL         UINT32_C(0x00030010)
#define TB376FC_DISP_CMDDB_ARC_MMCX_LVL       UINT32_C(0x00030080)
#define TB376FC_DISP_RPMH_ARC_MMCX_NOM_L1     UINT32_C(6)
#define TB376FC_DISP_RPMH_ARC_MX_TURBO        UINT32_C(9)

// Verified SM8735 cmd-db.txt Slave BCM addresses (ascending VCD: 0 -> 1 -> 4)
#define TB376FC_DISP_CMDDB_BCM_MC0            UINT32_C(0x00050000) // VCD 0, unit=4800000, w=16, ch=4, bw=4
#define TB376FC_DISP_CMDDB_BCM_SH0            UINT32_C(0x00050004) // VCD 1, unit=4800000, w=64, ch=4, bw=16
#define TB376FC_DISP_CMDDB_BCM_MM0            UINT32_C(0x00050028) // VCD 4, unit=2350000, w=64, ch=2, bw=32

#define TB376FC_DISP_BCM_COMMIT_BIT           (UINT32_C(1) << 30)
#define TB376FC_DISP_BCM_VALID_BIT            (UINT32_C(1) << 29)
#define TB376FC_DISP_BCM_VOTE_X_SHIFT         UINT32_C(14)
#define TB376FC_DISP_BCM_VOTE_MAX             UINT32_C(0x00003fff)

// Live Android 16 120 Hz display interconnect floor (disp_crm_hw_2 AB + SW floor IB)
#define TB376FC_DISP_DISP_FLOOR_AB_KBPS       UINT64_C(6672982)
#define TB376FC_DISP_DISP_FLOOR_IB_KBPS       UINT64_C(2500000)

struct Tb376fcDispMmioOps {
    void *ctx;
    uint32_t (*rd32)(void *ctx, uint32_t off);
    void (*wr32)(void *ctx, uint32_t off, uint32_t val);
    void (*delayUs)(void *ctx, uint32_t us);
};

struct Tb376fcDispRpmhCmd {
    uint32_t addr;
    uint32_t data;
    bool wait;
};

struct Tb376fcDispRpmhRegs {
    uint32_t tcsBase;
    uint32_t tcsDistance;
    uint32_t cmdStride;
    uint32_t irqEnable;
    uint32_t irqStatus;
    uint32_t irqClear;
    uint32_t waitForCmpl;
    uint32_t control;
    uint32_t status;
    uint32_t cmdEnable;
    uint32_t cmdMsgid;
    uint32_t cmdAddr;
    uint32_t cmdData;
    uint32_t cmdStatus;
};

struct Tb376fcDispRpmhFloorResult {
    uint32_t rscId;
    uint32_t majorVer;
    uint32_t chosenTcsArc;
    uint32_t chosenTcsBcm;
    uint32_t mc0Word;
    uint32_t sh0Word;
    uint32_t mm0Word;
    bool arcOk;
    bool bcmOk;
    bool ok;
};

static inline uint32_t tb376fcDispScaleBcmVoteCeil(
    uint64_t bwKbps,
    uint32_t bcmWidth,
    uint32_t nodeDenom,
    uint32_t unit) {
    if (bwKbps == 0ULL || bcmWidth == 0U || nodeDenom == 0U || unit == 0U) {
        return 0U;
    }
    const uint64_t scaled = (bwKbps * (uint64_t)bcmWidth + (uint64_t)(nodeDenom - 1U)) / (uint64_t)nodeDenom;
    const uint64_t num = scaled * UINT64_C(1000);
    const uint64_t vote = (num + (uint64_t)(unit - 1U)) / (uint64_t)unit;
    if (vote == 0ULL) {
        return 1U;
    }
    if (vote >= (uint64_t)TB376FC_DISP_BCM_VOTE_MAX) {
        return TB376FC_DISP_BCM_VOTE_MAX;
    }
    return (uint32_t)vote;
}

static inline uint32_t tb376fcDispEncodeBcmWord(uint32_t voteX, uint32_t voteY, bool commit) {
    const uint32_t x = (voteX > TB376FC_DISP_BCM_VOTE_MAX) ? TB376FC_DISP_BCM_VOTE_MAX : voteX;
    const uint32_t y = (voteY > TB376FC_DISP_BCM_VOTE_MAX) ? TB376FC_DISP_BCM_VOTE_MAX : voteY;
    uint32_t w = commit ? TB376FC_DISP_BCM_COMMIT_BIT : 0U;
    if (x != 0U || y != 0U) {
        w |= TB376FC_DISP_BCM_VALID_BIT;
    }
    w |= (x << TB376FC_DISP_BCM_VOTE_X_SHIFT) | y;
    return w;
}

static inline void tb376fcDispRpmhSelectLayout(
    uint32_t rscId,
    uint32_t tcsBase,
    uint32_t tcsDistance,
    struct Tb376fcDispRpmhRegs *out) {
    const uint32_t major = (rscId >> 16) & 0xffU;
    out->tcsBase = tcsBase;
    out->tcsDistance = tcsDistance ? tcsDistance : TB376FC_DISP_APPS_RSC_TCS_DISTANCE;
    out->irqEnable = 0x000U;
    out->irqStatus = 0x004U;
    out->irqClear = 0x008U;
    if (major > 2U) {
        // SM8735 RSC v3.0 (qcom_rpmh.ko rpmh_rsc_reg_offset_ver_3_0)
        out->cmdStride = 0x018U;
        out->waitForCmpl = 0x020U;
        out->control = 0x024U;
        out->status = 0x028U;
        out->cmdEnable = 0x02cU;
        out->cmdMsgid = 0x034U;
        out->cmdAddr = 0x038U;
        out->cmdData = 0x03cU;
        out->cmdStatus = 0x040U;
    } else {
        // RSC v2.7 fallback
        out->cmdStride = 0x014U;
        out->waitForCmpl = 0x010U;
        out->control = 0x014U;
        out->status = 0x018U;
        out->cmdEnable = 0x01cU;
        out->cmdMsgid = 0x030U;
        out->cmdAddr = 0x034U;
        out->cmdData = 0x038U;
        out->cmdStatus = 0x03cU;
    }
}

static inline uint32_t tb376fcDispRpmhTcsReg(
    const struct Tb376fcDispRpmhRegs *r,
    uint32_t tcsIdx,
    uint32_t regOff) {
    return r->tcsBase + (tcsIdx * r->tcsDistance) + regOff;
}

static inline uint32_t tb376fcDispRpmhCmdReg(
    const struct Tb376fcDispRpmhRegs *r,
    uint32_t tcsIdx,
    uint32_t cmdIdx,
    uint32_t regOff) {
    return r->tcsBase + (tcsIdx * r->tcsDistance) + (cmdIdx * r->cmdStride) + regOff;
}

static inline bool tb376fcDispWaitRegEq(
    const struct Tb376fcDispMmioOps *io,
    uint32_t off,
    uint32_t expected,
    uint32_t limit) {
    for (uint32_t i = 0U; i < limit; ++i) {
        if (io->rd32(io->ctx, off) == expected) {
            return true;
        }
        if (io->delayUs != NULL) {
            io->delayUs(io->ctx, 1U);
        }
    }
    return false;
}

static inline bool tb376fcDispRpmhSendActiveTcsLocked(
    const struct Tb376fcDispMmioOps *io,
    const struct Tb376fcDispRpmhCmd *cmds,
    size_t cmdCount,
    uint32_t pollLimit,
    uint32_t *outChosenTcs,
    uint32_t *outRscId) {
    const uint32_t limit = pollLimit ? pollLimit : 50000U;
    const uint32_t rscId = io->rd32(io->ctx, 0x0U);
    if (outRscId != NULL) {
        *outRscId = rscId;
    }
    if (rscId == 0U || rscId == 0xffffffffU) {
        return false;
    }

    struct Tb376fcDispRpmhRegs r;
    tb376fcDispRpmhSelectLayout(rscId, TB376FC_DISP_APPS_RSC_TCS_OFFSET, TB376FC_DISP_APPS_RSC_TCS_DISTANCE, &r);

    // Bounded retry to find an idle active-only TCS (coexists cleanly with Wi-Fi / Audio / Touch):
    // require IDLE && TRIGGER==0 initially, then allow reclaiming an IDLE slot with stale TRIGGER=1.
    uint32_t chosen = 0xffffffffU;
    const uint32_t findLimit = (limit < 500U) ? limit : 500U;
    const uint32_t requireClearLimit = ((findLimit / 2U) < 100U) ? (findLimit / 2U) : 100U;
    for (uint32_t attempt = 0U; attempt < findLimit && chosen == 0xffffffffU; ++attempt) {
        const bool requireTriggerClear = (attempt < requireClearLimit);
        for (uint32_t t = 0U; t < TB376FC_DISP_APPS_RSC_ACTIVE_COUNT; ++t) {
            const uint32_t st = io->rd32(io->ctx, tb376fcDispRpmhTcsReg(&r, t, r.status));
            const uint32_t ct = io->rd32(io->ctx, tb376fcDispRpmhTcsReg(&r, t, r.control));
            if ((st & 0x1U) != 0U &&
                (!requireTriggerClear || (ct & TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER) == 0U)) {
                chosen = t;
                break;
            }
        }
        if (chosen == 0xffffffffU && io->delayUs != NULL) {
            io->delayUs(io->ctx, 10U);
        }
    }
    if (chosen == 0xffffffffU) {
        return false;
    }
    if (outChosenTcs != NULL) {
        *outChosenTcs = chosen;
    }

    const uint32_t cmdEnReg = tb376fcDispRpmhTcsReg(&r, chosen, r.cmdEnable);
    const uint32_t waitReg = tb376fcDispRpmhTcsReg(&r, chosen, r.waitForCmpl);
    const uint32_t ctrlReg = tb376fcDispRpmhTcsReg(&r, chosen, r.control);
    const uint32_t statReg = tb376fcDispRpmhTcsReg(&r, chosen, r.status);
    const uint32_t irqEnReg = r.tcsBase + r.irqEnable;
    const uint32_t irqStReg = r.tcsBase + r.irqStatus;
    const uint32_t irqClrReg = r.tcsBase + r.irqClear;
    const uint32_t tcsMask = UINT32_C(1) << chosen;
    const uint32_t shortLimit = (limit < 1000U) ? limit : 1000U;

    // Clear stale bootloader TRIGGER/SYNC_MODE if reclaiming an IDLE slot.
    {
        const uint32_t preCtrl = io->rd32(io->ctx, ctrlReg);
        if ((preCtrl & (TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER | TB376FC_DISP_RPMH_TCS_CTRL_SYNC_MODE)) != 0U) {
            const uint32_t preClrTrig = preCtrl & ~TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER;
            const uint32_t preClrBoth = preCtrl & ~(TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER | TB376FC_DISP_RPMH_TCS_CTRL_SYNC_MODE);
            io->wr32(io->ctx, ctrlReg, preClrTrig);
            (void)tb376fcDispWaitRegEq(io, ctrlReg, preClrTrig, shortLimit);
            io->wr32(io->ctx, ctrlReg, preClrBoth);
            (void)tb376fcDispWaitRegEq(io, ctrlReg, preClrBoth, shortLimit);
        }
    }

    io->wr32(io->ctx, cmdEnReg, 0U);
    if (!tb376fcDispWaitRegEq(io, cmdEnReg, 0U, limit)) {
        return false;
    }
    io->wr32(io->ctx, waitReg, 0U);
    if (!tb376fcDispWaitRegEq(io, waitReg, 0U, limit)) {
        return false;
    }

    const uint32_t origIrqEn = io->rd32(io->ctx, irqEnReg);
    io->wr32(io->ctx, irqEnReg, origIrqEn & ~tcsMask);
    io->wr32(io->ctx, irqClrReg, tcsMask);

    uint32_t enableMask = 0U;
    uint32_t waitMask = 0U;
    size_t waitExpected = 0U;
    for (size_t i = 0U; i < cmdCount; ++i) {
        const uint32_t msgId = cmds[i].wait ? TB376FC_DISP_RPMH_MSGID_WRITE_WAIT : TB376FC_DISP_RPMH_MSGID_WRITE_FIRE;
        io->wr32(io->ctx, tb376fcDispRpmhCmdReg(&r, chosen, (uint32_t)i, r.cmdMsgid), msgId);
        io->wr32(io->ctx, tb376fcDispRpmhCmdReg(&r, chosen, (uint32_t)i, r.cmdAddr), cmds[i].addr);
        io->wr32(io->ctx, tb376fcDispRpmhCmdReg(&r, chosen, (uint32_t)i, r.cmdData), cmds[i].data);
        enableMask |= (UINT32_C(1) << i);
        if (cmds[i].wait) {
            waitMask |= (UINT32_C(1) << i);
            waitExpected += 1U;
        }
    }
    io->wr32(io->ctx, waitReg, waitMask);
    io->wr32(io->ctx, cmdEnReg, enableMask);
    tb376fcDispDsbSy();

    const uint32_t ctrlOrig = io->rd32(io->ctx, ctrlReg);
    const uint32_t ctrlNoTrig = ctrlOrig & ~TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER;
    io->wr32(io->ctx, ctrlReg, ctrlNoTrig);
    if (!tb376fcDispWaitRegEq(io, ctrlReg, ctrlNoTrig, limit)) {
        const uint32_t curIrq = io->rd32(io->ctx, irqEnReg);
        io->wr32(io->ctx, irqEnReg, (curIrq & ~tcsMask) | (origIrqEn & tcsMask));
        return false;
    }
    const uint32_t ctrlClean = ctrlOrig & ~(TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER | TB376FC_DISP_RPMH_TCS_CTRL_SYNC_MODE);
    io->wr32(io->ctx, ctrlReg, ctrlClean);
    if (!tb376fcDispWaitRegEq(io, ctrlReg, ctrlClean, limit)) {
        const uint32_t curIrq = io->rd32(io->ctx, irqEnReg);
        io->wr32(io->ctx, irqEnReg, (curIrq & ~tcsMask) | (origIrqEn & tcsMask));
        return false;
    }
    io->wr32(io->ctx, ctrlReg, TB376FC_DISP_RPMH_TCS_CTRL_SYNC_MODE);
    if (!tb376fcDispWaitRegEq(io, ctrlReg, TB376FC_DISP_RPMH_TCS_CTRL_SYNC_MODE, limit)) {
        const uint32_t curIrq = io->rd32(io->ctx, irqEnReg);
        io->wr32(io->ctx, irqEnReg, (curIrq & ~tcsMask) | (origIrqEn & tcsMask));
        return false;
    }
    tb376fcDispDsbSy();
    io->wr32(io->ctx, ctrlReg, TB376FC_DISP_RPMH_TCS_CTRL_SYNC_MODE | TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER);
    tb376fcDispDsbSy();

    // Mandatory 20 us post-TRIGGER delay (~384 XO cycles) before first TCS_STATUS poll so fast
    // Oryon cores never read stale TCS_STATUS[0]==1 IDLE and abort an in-flight transaction.
    if (io->delayUs != NULL) {
        io->delayUs(io->ctx, 20U);
    }

    const uint32_t fallbackTries = (limit > 50U) ? 50U : (limit / 2U);
    bool done = false;
    for (uint32_t i = 0U; i < limit; ++i) {
        const uint32_t irqSt = io->rd32(io->ctx, irqStReg);
        const uint32_t stAfter = io->rd32(io->ctx, statReg);
        if ((stAfter & 0x1U) != 0U) {
            bool allSettled = true;
            size_t complCnt = 0U;
            for (size_t c = 0U; c < cmdCount; ++c) {
                if (!cmds[c].wait) {
                    /* Fire-and-forget (MSG_WRITE_FIRE, MSG_RESP_REQ=0): SM8735P RSC v3.0
                     * sets ISSUED=1 on dispatch and never sets COMPL=1 because no ack is requested. */
                    continue;
                }
                const uint32_t cst = io->rd32(io->ctx, tb376fcDispRpmhCmdReg(&r, chosen, (uint32_t)c, r.cmdStatus));
                if ((cst & (TB376FC_DISP_RPMH_CMD_STAT_ISSUED | TB376FC_DISP_RPMH_CMD_STAT_COMPL)) ==
                    TB376FC_DISP_RPMH_CMD_STAT_ISSUED) {
                    allSettled = false;
                    break;
                }
                if ((cst & TB376FC_DISP_RPMH_CMD_STAT_COMPL) != 0U) {
                    complCnt += 1U;
                }
            }
            // Require positive completion evidence (DRV_IRQ_STATUS[tcs] != 0 OR all wait-flagged
            // slots COMPL=1, with bounded fallback after >= 500 us / 50 polls) plus double-read IDLE.
            const bool allWaitCompl = (waitExpected > 0U) && (complCnt == waitExpected);
            const bool confirmed = ((irqSt & tcsMask) != 0U) || allWaitCompl || (i >= fallbackTries);
            if (allSettled && confirmed) {
                if (io->delayUs != NULL) {
                    io->delayUs(io->ctx, 5U);
                }
                if ((io->rd32(io->ctx, statReg) & 0x1U) != 0U) {
                    done = true;
                    break;
                }
            }
        }
        if (io->delayUs != NULL) {
            io->delayUs(io->ctx, 10U);
        }
    }
    if (done) {
        const uint32_t curCtrl = io->rd32(io->ctx, ctrlReg);
        const uint32_t tdTrig = curCtrl & ~TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER;
        const uint32_t tdBoth = curCtrl & ~(TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER | TB376FC_DISP_RPMH_TCS_CTRL_SYNC_MODE);
        io->wr32(io->ctx, ctrlReg, tdTrig);
        (void)tb376fcDispWaitRegEq(io, ctrlReg, tdTrig, shortLimit);
        io->wr32(io->ctx, ctrlReg, tdBoth);
        (void)tb376fcDispWaitRegEq(io, ctrlReg, tdBoth, shortLimit);
        io->wr32(io->ctx, cmdEnReg, 0U);
        (void)tb376fcDispWaitRegEq(io, cmdEnReg, 0U, shortLimit);
        io->wr32(io->ctx, waitReg, 0U);
        (void)tb376fcDispWaitRegEq(io, waitReg, 0U, shortLimit);
    }
    io->wr32(io->ctx, irqClrReg, tcsMask);
    {
        const uint32_t curIrqEn = io->rd32(io->ctx, irqEnReg);
        io->wr32(io->ctx, irqEnReg, (curIrqEn & ~tcsMask) | (origIrqEn & tcsMask));
    }
    tb376fcDispDsbSy();
    return done;
}

static inline bool tb376fcDispRpmhSendActiveTcs(
    const struct Tb376fcDispMmioOps *io,
    const struct Tb376fcDispRpmhCmd *cmds,
    size_t cmdCount,
    uint32_t pollLimit,
    uint32_t *outChosenTcs,
    uint32_t *outRscId) {
    if (outChosenTcs != NULL) {
        *outChosenTcs = 0xffffffffU;
    }
    if (outRscId != NULL) {
        *outRscId = 0U;
    }
    if (io == NULL || io->rd32 == NULL || io->wr32 == NULL ||
        cmds == NULL || cmdCount == 0U || cmdCount > 16U) {
        return false;
    }
    if (&tb376fc_rpmh_drv2_lock != NULL) {
        tb376fc_rpmh_drv2_lock();
    }
    const bool done = tb376fcDispRpmhSendActiveTcsLocked(
        io, cmds, cmdCount, pollLimit, outChosenTcs, outRscId);
    if (&tb376fc_rpmh_drv2_unlock != NULL) {
        tb376fc_rpmh_drv2_unlock();
    }
    return done;
}

static inline bool tb376fcDispVoteDisplayRpmhFloor(
    const struct Tb376fcDispMmioOps *rscIo,
    uint64_t abKbps,
    uint64_t ibKbps,
    uint32_t pollLimit,
    struct Tb376fcDispRpmhFloorResult *outRes) {
    struct Tb376fcDispRpmhFloorResult local;
    local.rscId = 0U;
    local.majorVer = 0U;
    local.chosenTcsArc = 0xffffffffU;
    local.chosenTcsBcm = 0xffffffffU;
    local.mc0Word = 0U;
    local.sh0Word = 0U;
    local.mm0Word = 0U;
    local.arcOk = false;
    local.bcmOk = false;
    local.ok = false;

    const uint64_t effAb = abKbps ? abKbps : TB376FC_DISP_DISP_FLOOR_AB_KBPS;
    const uint64_t effIb = ibKbps ? ibKbps : TB376FC_DISP_DISP_FLOOR_IB_KBPS;

    // Exact SM8735 cmd-db BCM scaling:
    //   MC0 (0x50000): unit=4800000, width=16, avgDenom=4*4=16,  peakDenom=4
    //   SH0 (0x50004): unit=4800000, width=64, avgDenom=4*16=64, peakDenom=16
    //   MM0 (0x50028): unit=2350000, width=64, avgDenom=2*32=64, peakDenom=32
    const uint32_t mc0X = tb376fcDispScaleBcmVoteCeil(effAb, 16U, 16U, 4800000U);
    const uint32_t mc0Y = tb376fcDispScaleBcmVoteCeil(effIb, 16U,  4U, 4800000U);
    const uint32_t sh0X = tb376fcDispScaleBcmVoteCeil(effAb, 64U, 64U, 4800000U);
    const uint32_t sh0Y = tb376fcDispScaleBcmVoteCeil(effIb, 64U, 16U, 4800000U);
    const uint32_t mm0X = tb376fcDispScaleBcmVoteCeil(effAb, 64U, 64U, 2350000U);
    const uint32_t mm0Y = tb376fcDispScaleBcmVoteCeil(effIb, 64U, 32U, 2350000U);

    local.mc0Word = tb376fcDispEncodeBcmWord(mc0X, mc0Y, true);
    local.sh0Word = tb376fcDispEncodeBcmWord(sh0X, sh0Y, true);
    local.mm0Word = tb376fcDispEncodeBcmWord(mm0X, mm0Y, true);

    // Batch 1: ARC voltage corners BEFORE raising MDP_CLK to 600 MHz
    const struct Tb376fcDispRpmhCmd arcCmds[2] = {
        { TB376FC_DISP_CMDDB_ARC_MMCX_LVL, TB376FC_DISP_RPMH_ARC_MMCX_NOM_L1, true },
        { TB376FC_DISP_CMDDB_ARC_MX_LVL,   TB376FC_DISP_RPMH_ARC_MX_TURBO,    true },
    };
    local.arcOk = tb376fcDispRpmhSendActiveTcs(rscIo, arcCmds, 2U, pollLimit, &local.chosenTcsArc, &local.rscId);
    local.majorVer = (local.rscId >> 16) & 0xffU;

    // Batch 2: BCM Display Interconnect Floor (ascending VCD 0 -> 1 -> 4, all committed)
    const struct Tb376fcDispRpmhCmd bcmCmds[3] = {
        { TB376FC_DISP_CMDDB_BCM_MC0, local.mc0Word, true },
        { TB376FC_DISP_CMDDB_BCM_SH0, local.sh0Word, true },
        { TB376FC_DISP_CMDDB_BCM_MM0, local.mm0Word, true },
    };
    uint32_t rscId2 = 0U;
    local.bcmOk = tb376fcDispRpmhSendActiveTcs(rscIo, bcmCmds, 3U, pollLimit, &local.chosenTcsBcm, &rscId2);
    if (local.rscId == 0U) {
        local.rscId = rscId2;
        local.majorVer = (local.rscId >> 16) & 0xffU;
    }
    local.ok = local.arcOk && local.bcmOk;
    if (outRes != NULL) {
        *outRes = local;
    }
    return local.ok;
}

// ============================================================================
// 2. Pillar 1B: DISP_CC_PLL0 (1800 MHz LUCID_EVO) & DISP_CC_MDSS_MDP_CLK (600 MHz)
//    Exact offsets verified from stock SM8735 dispcc-tuna.ko + clk-qcom.ko!
// ============================================================================
#define TB376FC_DISP_DISPCC_BASE_PA           UINT64_C(0x000000000af00000)
#define TB376FC_DISP_DISPCC_SIZE              UINT64_C(0x0000000000010000)

// LUCID_EVO offsets from clk_alpha_pll_regs + 0xfa (disp_cc_pll0 @ 0x0af00000):
#define TB376FC_DISP_PLL0_MODE_OFF            UINT32_C(0x0000)
#define TB376FC_DISP_PLL0_OPMODE_OFF          UINT32_C(0x0004)
#define TB376FC_DISP_PLL0_STATE_OFF           UINT32_C(0x0008)
#define TB376FC_DISP_PLL0_L_VAL_OFF           UINT32_C(0x0010)
#define TB376FC_DISP_PLL0_ALPHA_VAL_OFF       UINT32_C(0x0014)

#define TB376FC_DISP_PLL_MODE_OUTCTRL         (UINT32_C(1) << 0)
#define TB376FC_DISP_PLL_MODE_RESET_N         (UINT32_C(1) << 2)
#define TB376FC_DISP_PLL_MODE_ACK_LATCH       (UINT32_C(1) << 13)
#define TB376FC_DISP_PLL_MODE_LATCH_INPUT     (UINT32_C(1) << 14)
#define TB376FC_DISP_PLL_MODE_LOCK_DET        (UINT32_C(1) << 31)
#define TB376FC_DISP_PLL_OPMODE_RUN           UINT32_C(1)

// 19.2 MHz * (0x5d + 0xc000 / 0x10000) = 19.2 * 93.75 = 1800.0 MHz; / 3.0 = 600 MHz
#define TB376FC_DISP_PLL0_TARGET_L_1800M      UINT32_C(0x005d)
#define TB376FC_DISP_PLL0_TARGET_ALPHA_1800M  UINT32_C(0x0000c000)
#define TB376FC_DISP_PLL0_MIN_TARGET_VCO_KHZ  UINT32_C(1790000)

#define TB376FC_DISP_DISPCC_MDP_CBCR_OFF      UINT32_C(0x8010)
#define TB376FC_DISP_DISPCC_MDP_CMD_RCGR_OFF  UINT32_C(0x8150)
#define TB376FC_DISP_DISPCC_MDP_CFG_RCGR_OFF  UINT32_C(0x8154)
#define TB376FC_DISP_RCG_CMD_UPDATE_BIT       UINT32_C(1)
#define TB376FC_DISP_RCG_SRC_DIV_MASK         UINT32_C(0x0000371f) // MODE[13:12] | SRC_SEL[10:8] | SRC_DIV[4:0]
#define TB376FC_DISP_RCG_MDP_PLL0_DIV3        UINT32_C(0x00000105) // mode=bypass(0), src=1 (PLL0), pre_div=5 (div=3.0)

struct Tb376fcDispMdpClkResult {
    uint32_t cbcr;
    uint32_t pll0ModePre;
    uint32_t pll0ModePost;
    uint32_t pll0Opmode;
    uint32_t pll0LPre;
    uint32_t pll0LPost;
    uint32_t pll0AlphaPre;
    uint32_t pll0AlphaPost;
    uint32_t vcoPreKhz;
    uint32_t vcoPostKhz;
    uint32_t cfgPre;
    uint32_t cfgPost;
    bool pllSlewed;
    bool rcgUpdated;
    bool ok;
};

static inline uint32_t tb376fcDispCalcLucidEvoVcoKhz(uint32_t lValReg, uint32_t alphaValReg) {
    const uint64_t l = (uint64_t)(lValReg & 0xffffU);
    const uint64_t a = (uint64_t)(alphaValReg & 0xffffU);
    const uint64_t khz = (l * UINT64_C(19200)) + ((a * UINT64_C(19200)) >> 16);
    return (khz > UINT64_C(0xffffffff)) ? 0xffffffffU : (uint32_t)khz;
}

static inline bool tb376fcDispConfigureMdpClk600Mhz(
    const struct Tb376fcDispMmioOps *dispccIo,
    bool arcVoltageReady,
    uint32_t pollLimitUs,
    struct Tb376fcDispMdpClkResult *outRes) {
    struct Tb376fcDispMdpClkResult r;
    r.cbcr = 0U;
    r.pll0ModePre = 0U;
    r.pll0ModePost = 0U;
    r.pll0Opmode = 0U;
    r.pll0LPre = 0U;
    r.pll0LPost = 0U;
    r.pll0AlphaPre = 0U;
    r.pll0AlphaPost = 0U;
    r.vcoPreKhz = 0U;
    r.vcoPostKhz = 0U;
    r.cfgPre = 0U;
    r.cfgPost = 0U;
    r.pllSlewed = false;
    r.rcgUpdated = false;
    r.ok = false;

    if (dispccIo == NULL || dispccIo->rd32 == NULL || dispccIo->wr32 == NULL) {
        if (outRes != NULL) {
            *outRes = r;
        }
        return false;
    }

    const uint32_t limit = pollLimitUs ? pollLimitUs : 500U;
    r.cbcr = dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_DISPCC_MDP_CBCR_OFF);
    r.pll0ModePre = dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_PLL0_MODE_OFF);
    r.pll0Opmode = dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_PLL0_OPMODE_OFF);
    r.pll0LPre = dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_PLL0_L_VAL_OFF);
    r.pll0AlphaPre = dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_PLL0_ALPHA_VAL_OFF);
    r.vcoPreKhz = tb376fcDispCalcLucidEvoVcoKhz(r.pll0LPre, r.pll0AlphaPre);
    r.cfgPre = dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_DISPCC_MDP_CFG_RCGR_OFF);

    r.pll0ModePost = r.pll0ModePre;
    r.pll0LPost = r.pll0LPre;
    r.pll0AlphaPost = r.pll0AlphaPre;
    r.vcoPostKhz = r.vcoPreKhz;
    r.cfgPost = r.cfgPre;

    // Require active MDP clock branch (CLK_OFF == 0)
    if ((r.cbcr & (UINT32_C(1) << 31)) != 0U) {
        if (outRes != NULL) {
            *outRes = r;
        }
        return false;
    }

    const uint32_t runningMask = TB376FC_DISP_PLL_MODE_LOCK_DET | TB376FC_DISP_PLL_MODE_RESET_N | TB376FC_DISP_PLL_MODE_OUTCTRL;
    const bool pll0Running = ((r.pll0ModePre & runningMask) == runningMask) &&
                             ((r.pll0Opmode & TB376FC_DISP_PLL_OPMODE_RUN) != 0U);
    if (!pll0Running) {
        if (outRes != NULL) {
            *outRes = r;
        }
        return false;
    }

    // Step 1: Glitch-free LUCID_EVO dynamic slew (exact clk-qcom.ko alpha_pll_lucid_5lpe_set_rate)
    if (r.vcoPreKhz < TB376FC_DISP_PLL0_MIN_TARGET_VCO_KHZ) {
        if (!arcVoltageReady) {
            // NEVER overclock PLL0 without confirmed mmcx.lvl >= NOM_L1 & mx.lvl >= NOM_L1!
            if (outRes != NULL) {
                *outRes = r;
            }
            return false;
        }
        const uint32_t newLVal = (r.pll0LPre & 0xffff0000U) | TB376FC_DISP_PLL0_TARGET_L_1800M;
        dispccIo->wr32(dispccIo->ctx, TB376FC_DISP_PLL0_L_VAL_OFF, newLVal);
        dispccIo->wr32(dispccIo->ctx, TB376FC_DISP_PLL0_ALPHA_VAL_OFF, TB376FC_DISP_PLL0_TARGET_ALPHA_1800M);

        // Set LATCH_INPUT (BIT 14) and wait for ACK_LATCH (BIT 13)
        const uint32_t latchedMode = r.pll0ModePre | TB376FC_DISP_PLL_MODE_LATCH_INPUT;
        dispccIo->wr32(dispccIo->ctx, TB376FC_DISP_PLL0_MODE_OFF, latchedMode);
        bool acked = false;
        for (uint32_t i = 0U; i < limit; ++i) {
            if (dispccIo->delayUs != NULL) {
                dispccIo->delayUs(dispccIo->ctx, 1U);
            }
            if ((dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_PLL0_MODE_OFF) & TB376FC_DISP_PLL_MODE_ACK_LATCH) != 0U) {
                acked = true;
                break;
            }
        }
        // Always clear LATCH_INPUT cleanly
        dispccIo->wr32(dispccIo->ctx, TB376FC_DISP_PLL0_MODE_OFF, latchedMode & ~TB376FC_DISP_PLL_MODE_LATCH_INPUT);
        if (!acked) {
            r.pll0ModePost = dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_PLL0_MODE_OFF);
            if (outRes != NULL) {
                *outRes = r;
            }
            return false;
        }
        // Wait for PLL_LOCK_DET (BIT 31)
        bool locked = false;
        for (uint32_t i = 0U; i < limit; ++i) {
            const uint32_t m = dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_PLL0_MODE_OFF);
            if ((m & TB376FC_DISP_PLL_MODE_LOCK_DET) != 0U) {
                locked = true;
                r.pll0ModePost = m;
                break;
            }
            if (dispccIo->delayUs != NULL) {
                dispccIo->delayUs(dispccIo->ctx, 1U);
            }
        }
        if (dispccIo->delayUs != NULL) {
            dispccIo->delayUs(dispccIo->ctx, 2U);
        }
        r.pll0LPost = dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_PLL0_L_VAL_OFF);
        r.pll0AlphaPost = dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_PLL0_ALPHA_VAL_OFF);
        r.vcoPostKhz = tb376fcDispCalcLucidEvoVcoKhz(r.pll0LPost, r.pll0AlphaPost);
        r.pllSlewed = locked && (r.vcoPostKhz >= TB376FC_DISP_PLL0_MIN_TARGET_VCO_KHZ);
        if (!r.pllSlewed) {
            if (outRes != NULL) {
                *outRes = r;
            }
            return false;
        }
    }

    // Step 2: Ensure MDP_CLK_SRC selects PLL0 (src=1) with pre_div=5 (div=3.0 => 600 MHz)
    if ((r.cfgPre & TB376FC_DISP_RCG_SRC_DIV_MASK) != TB376FC_DISP_RCG_MDP_PLL0_DIV3) {
        if (!arcVoltageReady) {
            // NEVER raise MDP_CLK to 600 MHz without confirmed mmcx.lvl/mx.lvl corner!
            if (outRes != NULL) {
                *outRes = r;
            }
            return false;
        }
        const uint32_t targetCfg = (r.cfgPre & ~TB376FC_DISP_RCG_SRC_DIV_MASK) | TB376FC_DISP_RCG_MDP_PLL0_DIV3;
        dispccIo->wr32(dispccIo->ctx, TB376FC_DISP_DISPCC_MDP_CFG_RCGR_OFF, targetCfg);
        const uint32_t cmd = dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_DISPCC_MDP_CMD_RCGR_OFF);
        dispccIo->wr32(dispccIo->ctx, TB376FC_DISP_DISPCC_MDP_CMD_RCGR_OFF, cmd | TB376FC_DISP_RCG_CMD_UPDATE_BIT);
        bool updated = false;
        for (uint32_t i = 0U; i < limit; ++i) {
            if ((dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_DISPCC_MDP_CMD_RCGR_OFF) & TB376FC_DISP_RCG_CMD_UPDATE_BIT) == 0U) {
                updated = true;
                break;
            }
            if (dispccIo->delayUs != NULL) {
                dispccIo->delayUs(dispccIo->ctx, 1U);
            }
        }
        r.cfgPost = dispccIo->rd32(dispccIo->ctx, TB376FC_DISP_DISPCC_MDP_CFG_RCGR_OFF);
        r.rcgUpdated = updated;
        if (!updated) {
            if (outRes != NULL) {
                *outRes = r;
            }
            return false;
        }
    }

    r.ok = (r.vcoPostKhz >= TB376FC_DISP_PLL0_MIN_TARGET_VCO_KHZ) &&
           ((r.cfgPost & TB376FC_DISP_RCG_SRC_DIV_MASK) == TB376FC_DISP_RCG_MDP_PLL0_DIV3);
    if (outRes != NULL) {
        *outRes = r;
    }
    return r.ok;
}

// ============================================================================
// 3. Pillar 1C: SM8735P DPU 9.2 SSPP VIG0/VIG1 QoS LUTs & CDP Control
//    CRITICAL: +0xa4 is CURRENT_SRC0_ADDR (live IOVA!), NEVER write +0xa4!
//    Verified real offsets from msm_drm.ko + live Android 16 120 Hz dump:
//      +0x060 DANGER_LUT    = 0x0000ffff
//      +0x064 SAFE_LUT      = 0x0000fff0
//      +0x06c QOS_CTRL      = 0x00000001
//      +0x074 CREQ_LUT_0    = 0x44556666
//      +0x078 CREQ_LUT_1    = 0x00112233
//      +0x134 CDP_CNTL_REC0 = 0x0000000f
//      +0x13c CDP_CNTL_REC1 = 0x0000000f
// ============================================================================
#define TB376FC_DISP_SSPP_VIG0_PA             UINT64_C(0x000000000ae05000)
#define TB376FC_DISP_SSPP_VIG1_PA             UINT64_C(0x000000000ae07000)

#define TB376FC_DISP_SSPP_DANGER_LUT_OFF      UINT32_C(0x0060)
#define TB376FC_DISP_SSPP_SAFE_LUT_OFF        UINT32_C(0x0064)
#define TB376FC_DISP_SSPP_QOS_CTRL_OFF        UINT32_C(0x006c)
#define TB376FC_DISP_SSPP_CREQ_LUT_0_OFF      UINT32_C(0x0074)
#define TB376FC_DISP_SSPP_CREQ_LUT_1_OFF      UINT32_C(0x0078)
#define TB376FC_DISP_SSPP_CDP_CNTL_REC0_OFF   UINT32_C(0x0134)
#define TB376FC_DISP_SSPP_CDP_CNTL_REC1_OFF   UINT32_C(0x013c)

#define TB376FC_DISP_SSPP_DANGER_LUT_VAL      UINT32_C(0x0000ffff)
#define TB376FC_DISP_SSPP_SAFE_LUT_VAL        UINT32_C(0x0000fff0)
#define TB376FC_DISP_SSPP_QOS_CTRL_VAL        UINT32_C(0x00000001)
#define TB376FC_DISP_SSPP_CREQ_LUT_0_VAL      UINT32_C(0x44556666)
#define TB376FC_DISP_SSPP_CREQ_LUT_1_VAL      UINT32_C(0x00112233)
#define TB376FC_DISP_SSPP_CDP_CNTL_VAL        UINT32_C(0x0000000f)

struct Tb376fcDispSsppQosSnap {
    uint32_t dangerPre;
    uint32_t safePre;
    uint32_t qosCtrlPre;
    uint32_t creq0Pre;
    uint32_t creq1Pre;
    uint32_t cdp0Pre;
    uint32_t cdp1Pre;
    uint32_t dangerPost;
    uint32_t safePost;
    uint32_t qosCtrlPost;
    uint32_t creq0Post;
    uint32_t creq1Post;
    uint32_t cdp0Post;
    uint32_t cdp1Post;
    bool ok;
};

static inline bool tb376fcDispProgramSsppQosAndCdp(
    const struct Tb376fcDispMmioOps *pipeIo,
    struct Tb376fcDispSsppQosSnap *outSnap) {
    struct Tb376fcDispSsppQosSnap s;
    s.dangerPre = 0U; s.safePre = 0U; s.qosCtrlPre = 0U;
    s.creq0Pre = 0U; s.creq1Pre = 0U; s.cdp0Pre = 0U; s.cdp1Pre = 0U;
    s.dangerPost = 0U; s.safePost = 0U; s.qosCtrlPost = 0U;
    s.creq0Post = 0U; s.creq1Post = 0U; s.cdp0Post = 0U; s.cdp1Post = 0U;
    s.ok = false;

    if (pipeIo == NULL || pipeIo->rd32 == NULL || pipeIo->wr32 == NULL) {
        if (outSnap != NULL) {
            *outSnap = s;
        }
        return false;
    }

    s.dangerPre  = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_DANGER_LUT_OFF);
    s.safePre    = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_SAFE_LUT_OFF);
    s.qosCtrlPre = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_QOS_CTRL_OFF);
    s.creq0Pre   = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_CREQ_LUT_0_OFF);
    s.creq1Pre   = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_CREQ_LUT_1_OFF);
    s.cdp0Pre    = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_CDP_CNTL_REC0_OFF);
    s.cdp1Pre    = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_CDP_CNTL_REC1_OFF);

    pipeIo->wr32(pipeIo->ctx, TB376FC_DISP_SSPP_DANGER_LUT_OFF,    TB376FC_DISP_SSPP_DANGER_LUT_VAL);
    pipeIo->wr32(pipeIo->ctx, TB376FC_DISP_SSPP_SAFE_LUT_OFF,      TB376FC_DISP_SSPP_SAFE_LUT_VAL);
    pipeIo->wr32(pipeIo->ctx, TB376FC_DISP_SSPP_CREQ_LUT_0_OFF,    TB376FC_DISP_SSPP_CREQ_LUT_0_VAL);
    pipeIo->wr32(pipeIo->ctx, TB376FC_DISP_SSPP_CREQ_LUT_1_OFF,    TB376FC_DISP_SSPP_CREQ_LUT_1_VAL);
    pipeIo->wr32(pipeIo->ctx, TB376FC_DISP_SSPP_QOS_CTRL_OFF,      TB376FC_DISP_SSPP_QOS_CTRL_VAL);
    pipeIo->wr32(pipeIo->ctx, TB376FC_DISP_SSPP_CDP_CNTL_REC0_OFF, TB376FC_DISP_SSPP_CDP_CNTL_VAL);
    pipeIo->wr32(pipeIo->ctx, TB376FC_DISP_SSPP_CDP_CNTL_REC1_OFF, TB376FC_DISP_SSPP_CDP_CNTL_VAL);

    s.dangerPost  = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_DANGER_LUT_OFF);
    s.safePost    = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_SAFE_LUT_OFF);
    s.qosCtrlPost = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_QOS_CTRL_OFF);
    s.creq0Post   = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_CREQ_LUT_0_OFF);
    s.creq1Post   = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_CREQ_LUT_1_OFF);
    s.cdp0Post    = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_CDP_CNTL_REC0_OFF);
    s.cdp1Post    = pipeIo->rd32(pipeIo->ctx, TB376FC_DISP_SSPP_CDP_CNTL_REC1_OFF);

    s.ok = (s.dangerPost == TB376FC_DISP_SSPP_DANGER_LUT_VAL) &&
           (s.safePost == TB376FC_DISP_SSPP_SAFE_LUT_VAL) &&
           (s.creq0Post == TB376FC_DISP_SSPP_CREQ_LUT_0_VAL) &&
           (s.creq1Post == TB376FC_DISP_SSPP_CREQ_LUT_1_VAL) &&
           ((s.qosCtrlPost & TB376FC_DISP_SSPP_QOS_CTRL_VAL) != 0U) &&
           (s.cdp0Post == TB376FC_DISP_SSPP_CDP_CNTL_VAL);
    if (outSnap != NULL) {
        *outSnap = s;
    }
    return s.ok;
}

// ============================================================================
// 4. Pillar 1D & 1E: INTF1/INTF2 120 Hz Exact Android 16 Parity + Underrun Tracker
// ============================================================================
#define TB376FC_DISP_INTF_CONFIG_OFF          UINT32_C(0x0004)
#define TB376FC_DISP_INTF_VSYNC_PERIOD_F0_OFF UINT32_C(0x000c)
#define TB376FC_DISP_INTF_FRAME_COUNT_OFF     UINT32_C(0x00ac)
#define TB376FC_DISP_INTF_LINE_COUNT_OFF      UINT32_C(0x00b0)
#define TB376FC_DISP_INTF_PROG_FETCH_OFF      UINT32_C(0x0170)
#define TB376FC_DISP_INTF_INTR_EN_OFF         UINT32_C(0x01c0)
#define TB376FC_DISP_INTF_INTR_STATUS_OFF     UINT32_C(0x01c4)
#define TB376FC_DISP_INTF_INTR_CLEAR_OFF      UINT32_C(0x01c8)
#define TB376FC_DISP_INTF_UNDERRUN_LINE_OFF   UINT32_C(0x0268)
#define TB376FC_DISP_INTF_PROG_DR_START_OFF   UINT32_C(0x0420)

#define TB376FC_DISP_INTF_CFG_PROG_FETCH_BIT  (UINT32_C(1) << 31)
#define TB376FC_DISP_INTF_INTR_UNDERRUN_BIT   UINT32_C(0x00000001)
#define TB376FC_DISP_INTF_RESET_COUNTER_BIT   (UINT32_C(1) << 31)
#define TB376FC_DISP_INTF_UNDERRUN_NONE       UINT32_C(0xffffffff)

// Exact live Android 16 120 Hz vs 60 Hz values:
#define TB376FC_DISP_DSI_TOT_120HZ            UINT32_C(0x0987026f)
#define TB376FC_DISP_DSI_TOT_60HZ             UINT32_C(0x130f026f)
#define TB376FC_DISP_INTF_VP_120HZ            UINT32_C(0x00173b80)
#define TB376FC_DISP_INTF_VP_60HZ             UINT32_C(0x002e7700)
#define TB376FC_DISP_INTF_PFS_120HZ           UINT32_C(0x00173911) // 0x173b80 - 0x270 + 1
#define TB376FC_DISP_INTF_PFS_60HZ            UINT32_C(0x002e7491) // 0x2e7700 - 0x270 + 1
#define TB376FC_DISP_INTF_DR_120HZ            UINT32_C(0x00000987) // 2440 - 1
#define TB376FC_DISP_INTF_DR_60HZ             UINT32_C(0x0000130f) // 4880 - 1

struct Tb376fcDispUnderrunTracker {
    uint32_t preClearUfln[2];
    uint32_t preClearIntr[2];
    uint32_t clearSnapUfln[2];
    uint32_t lastSeenUfln[2];
    uint32_t postUfln[2];
    uint32_t rawUfln[2];
    uint32_t lastIntr[2];
    uint32_t postCount[2];
    bool initialized;
};

static inline void tb376fcDispUnderrunClearAtSettle(
    const struct Tb376fcDispMmioOps *intf1Io,
    const struct Tb376fcDispMmioOps *intf2Io,
    void (*sleepMs)(void *ctx, uint32_t ms),
    void *sleepCtx,
    struct Tb376fcDispUnderrunTracker *tr) {
    if (tr == NULL || intf1Io == NULL || intf2Io == NULL ||
        intf1Io->rd32 == NULL || intf1Io->wr32 == NULL ||
        intf2Io->rd32 == NULL || intf2Io->wr32 == NULL) {
        return;
    }
    const struct Tb376fcDispMmioOps *ios[2] = { intf1Io, intf2Io };
    for (unsigned i = 0U; i < 2U; ++i) {
        tr->preClearUfln[i] = ios[i]->rd32(ios[i]->ctx, TB376FC_DISP_INTF_UNDERRUN_LINE_OFF);
        tr->preClearIntr[i] = ios[i]->rd32(ios[i]->ctx, TB376FC_DISP_INTF_INTR_STATUS_OFF);
        // W1C sticky INTF_UNDERRUN interrupt status + reset INTF counter (sde_hw_intf_reset_counter)
        ios[i]->wr32(ios[i]->ctx, TB376FC_DISP_INTF_INTR_CLEAR_OFF, TB376FC_DISP_INTF_INTR_UNDERRUN_BIT);
        ios[i]->wr32(ios[i]->ctx, TB376FC_DISP_INTF_LINE_COUNT_OFF, TB376FC_DISP_INTF_RESET_COUNTER_BIT);
    }
    if (sleepMs != NULL) {
        sleepMs(sleepCtx, 10U);
    }
    for (unsigned i = 0U; i < 2U; ++i) {
        // Clear any settle-boundary status bit once after 1 frame, then snapshot post-clear baseline
        ios[i]->wr32(ios[i]->ctx, TB376FC_DISP_INTF_INTR_CLEAR_OFF, TB376FC_DISP_INTF_INTR_UNDERRUN_BIT);
        const uint32_t snap = ios[i]->rd32(ios[i]->ctx, TB376FC_DISP_INTF_UNDERRUN_LINE_OFF);
        tr->clearSnapUfln[i] = snap;
        tr->lastSeenUfln[i] = snap;
        tr->rawUfln[i] = snap;
        tr->postUfln[i] = TB376FC_DISP_INTF_UNDERRUN_NONE; // 0xffffffff until any post-clear underrun occurs
        tr->lastIntr[i] = ios[i]->rd32(ios[i]->ctx, TB376FC_DISP_INTF_INTR_STATUS_OFF);
        tr->postCount[i] = 0U;
    }
    tr->initialized = true;
}

// Live post-clear underrun poll (safe during active scanout: NEVER writes INTF_LINE_COUNT!).
// Returns true iff at least one NEW underrun was observed since the previous poll.
static inline bool tb376fcDispUnderrunPollLive(
    const struct Tb376fcDispMmioOps *intf1Io,
    const struct Tb376fcDispMmioOps *intf2Io,
    struct Tb376fcDispUnderrunTracker *tr) {
    if (tr == NULL || !tr->initialized || intf1Io == NULL || intf2Io == NULL ||
        intf1Io->rd32 == NULL || intf1Io->wr32 == NULL ||
        intf2Io->rd32 == NULL || intf2Io->wr32 == NULL) {
        return false;
    }
    const struct Tb376fcDispMmioOps *ios[2] = { intf1Io, intf2Io };
    bool anyNew = false;
    for (unsigned i = 0U; i < 2U; ++i) {
        const uint32_t intrSt = ios[i]->rd32(ios[i]->ctx, TB376FC_DISP_INTF_INTR_STATUS_OFF);
        const uint32_t ufln = ios[i]->rd32(ios[i]->ctx, TB376FC_DISP_INTF_UNDERRUN_LINE_OFF);
        tr->lastIntr[i] = intrSt;
        tr->rawUfln[i] = ufln;

        const bool intrUf = (intrSt & TB376FC_DISP_INTF_INTR_UNDERRUN_BIT) != 0U;
        const bool lineChanged = (ufln != TB376FC_DISP_INTF_UNDERRUN_NONE) && (ufln != tr->lastSeenUfln[i]);
        if (intrUf || lineChanged) {
            tr->postCount[i] = tr->postCount[i] + 1U;
            tr->postUfln[i] = ufln;
            tr->lastSeenUfln[i] = ufln;
            if (intrUf) {
                ios[i]->wr32(ios[i]->ctx, TB376FC_DISP_INTF_INTR_CLEAR_OFF, TB376FC_DISP_INTF_INTR_UNDERRUN_BIT);
            }
            anyNew = true;
        }
    }
    return anyNew;
}

// ============================================================================
// 5. Pillar 2: Multi-Pass Blur Fence Selection & VBlank-Guarded Atomic flip()
// ============================================================================
// Never prematurely lock to an older validateSwap fence snapshot!
// Capture the latest compositor `submitted` fence when kickOnce() actually
// evaluates the swap for scanout (monotonically >= any validate-time floor).
static inline uint32_t tb376fcDispSelectSwapFenceTarget(
    uint32_t latestSubmitted,
    bool hasValFloor,
    uint32_t valFloor,
    bool *outCaughtLatePass) {
    if (outCaughtLatePass != NULL) {
        *outCaughtLatePass = false;
    }
    if (hasValFloor && (int32_t)(valFloor - latestSubmitted) > 0) {
        return valFloor;
    }
    if (hasValFloor && (int32_t)(latestSubmitted - valFloor) > 0) {
        if (outCaughtLatePass != NULL) {
            *outCaughtLatePass = true;
        }
    }
    return latestSubmitted;
}

/* DISP-PACING-03: 24 lines @ 3.415 us/line (Pure-VFP 120/60/30 Hz) = 81.96 us < 100 us spin cap,
 * eliminating the 50% spin-timeout rate seen with 48 lines (164 us > 100 us) while guarding TE/VBlank! */
#define TB376FC_DISP_VBLANK_GUARD_LINES       UINT32_C(24)
#define TB376FC_DISP_VBLANK_SPIN_STEP_US      UINT32_C(2)
#define TB376FC_DISP_VBLANK_SPIN_MAX_US       UINT32_C(100)

struct Tb376fcDispFlipOps {
    void *ctx;
    bool (*readCounters)(void *ctx, uint32_t *outFrame, uint32_t *outLine);
    uint64_t (*nowUs)(void *ctx);
    void (*delayUs)(void *ctx, uint32_t us);
    uint32_t (*irqMask)(void *ctx);
    void (*irqRestore)(void *ctx, uint32_t prevIrq);
    uint32_t (*readIntf1FrameCount)(void *ctx);
    void (*writeVig0)(void *ctx, uint32_t iova, uint32_t stride);
    void (*writeVig1)(void *ctx, uint32_t iova, uint32_t stride);
    void (*writeCtlFlush)(void *ctx, uint32_t mask);
};

struct Tb376fcDispFlipDiag {
    uint32_t entryLine;
    uint32_t exitLine;
    uint32_t spinUs;
    uint32_t postSpinPreFrame;
    bool spun;
    bool timedOut;
};

static inline void tb376fcDispFlipAtomicWithVblankGuard(
    const struct Tb376fcDispFlipOps *ops,
    uint32_t iova,
    uint32_t stride,
    uint32_t hwVtotal,
    uint32_t guardLines,
    uint32_t maxSpinUs,
    struct Tb376fcDispFlipDiag *outDiag) {
    struct Tb376fcDispFlipDiag d;
    d.entryLine = 0U;
    d.exitLine = 0U;
    d.spinUs = 0U;
    d.postSpinPreFrame = 0U;
    d.spun = false;
    d.timedOut = false;

    if (ops == NULL || ops->writeVig0 == NULL || ops->writeVig1 == NULL || ops->writeCtlFlush == NULL) {
        if (outDiag != NULL) {
            *outDiag = d;
        }
        return;
    }

    // 1. Bounded VBlank danger-window spin (IRQs ENABLED) when curLine >= hwVtotal - guardLines
    if (hwVtotal > (guardLines * 2U) && ops->readCounters != NULL && ops->nowUs != NULL) {
        const uint32_t dangerStart = hwVtotal - guardLines;
        uint32_t curFrame = 0U, curLine = 0U;
        if (ops->readCounters(ops->ctx, &curFrame, &curLine)) {
            d.entryLine = curLine;
            d.exitLine = curLine;
            if (curLine >= dangerStart) {
                d.spun = true;
                const uint64_t t0 = ops->nowUs(ops->ctx);
                uint64_t elapsed = 0ULL;
                while (curLine >= dangerStart && elapsed < (uint64_t)maxSpinUs) {
                    if (ops->delayUs != NULL) {
                        ops->delayUs(ops->ctx, TB376FC_DISP_VBLANK_SPIN_STEP_US);
                    }
                    const uint64_t t1 = ops->nowUs(ops->ctx);
                    elapsed = (t1 >= t0) ? (t1 - t0) : (uint64_t)maxSpinUs;
                    if (!ops->readCounters(ops->ctx, &curFrame, &curLine)) {
                        break;
                    }
                }
                d.exitLine = curLine;
                d.spinUs = (elapsed > UINT64_C(0xffffffff)) ? 0xffffffffU : (uint32_t)elapsed;
                if (curLine >= dangerStart) {
                    d.timedOut = true;
                }
            }
        }
    }

    // 2. IRQ-masked atomic capture of pre-flip INTF1 frame counter + VIG0 + VIG1 + CTL0_FLUSH
    uint32_t prevIrq = 0U;
    if (ops->irqMask != NULL) {
        prevIrq = ops->irqMask(ops->ctx);
    }
    if (ops->readIntf1FrameCount != NULL) {
        d.postSpinPreFrame = ops->readIntf1FrameCount(ops->ctx);
    }
    ops->writeVig0(ops->ctx, iova, stride & 0xffffU);
    ops->writeVig1(ops->ctx, iova, stride & 0xffffU);
    tb376fcDispDsbSy();
    ops->writeCtlFlush(ops->ctx, 0x3U);
    tb376fcDispDsbSy();
    if (ops->irqRestore != NULL) {
        ops->irqRestore(ops->ctx, prevIrq);
    }

    if (outDiag != NULL) {
        *outDiag = d;
    }
}

// ============================================================================
// 6. Pillar 3: Early-Boot Safe Opaque-Black Framebuffer Clear
//    Volatile general-register 32-bit stores (0 FP/SIMD, 0 dc zva, WC-safe)
//    with strict [0xfc800000, 0xfd000000) disp_rdump_region rejection.
// ============================================================================
static inline bool tb376fcDispFillOpaqueBlack(
    volatile void *dst,
    uint64_t dstPhysBase,
    uint64_t dstBytes,
    uint64_t rowBytes,
    uint32_t width,
    uint32_t height) {
    if (dst == NULL || width == 0U || height == 0U || (rowBytes & 3ULL) != 0ULL) {
        return false;
    }
    if (!tb376fcDispDispIsSafeFbRange(dstPhysBase, dstBytes)) {
        return false;
    }
    const uint64_t minRow = (uint64_t)width * 4ULL;
    if (rowBytes < minRow || (uint64_t)(height - 1U) > (UINT64_MAX - minRow) / rowBytes) {
        return false;
    }
    const uint64_t needed = (uint64_t)(height - 1U) * rowBytes + minRow;
    if (needed > dstBytes) {
        return false;
    }

    volatile uint8_t *base = (volatile uint8_t *)dst;
    for (uint32_t y = 0U; y < height; ++y) {
        volatile uint32_t *row = (volatile uint32_t *)(base + ((uint64_t)y * rowBytes));
        for (uint32_t x = 0U; x < width; ++x) {
            row[x] = TB376FC_DISP_DISP_OPAQUE_BLACK_BGRA;
        }
    }
    tb376fcDispDsbSy();
    return true;
}

// ============================================================================
// 7. Unified Backlight Power / Fade-Guard / Coalescing Coordinator
//    Eliminates:
//      (a) CoreBrightness sleep fade-to-10 clobbering user restore brightness
//      (b) Trailing CoreBrightness ticks re-lighting a sleeping panel
//      (c) Redundant identical-level AW99706 dual-I2C writes (Boot 153 L1208-1209)
//      (d) Per-8ms IORegistry IODisplayParameters allocation churn during drags
// ============================================================================
#define TB376FC_DISP_BL_DEFAULT_LEVEL         UINT32_C(1372)
#define TB376FC_DISP_BL_FADE_FLOOR_LEVEL      UINT32_C(10)
#define TB376FC_DISP_BL_MAX_LEVEL             UINT32_C(4095)
#define TB376FC_DISP_BL_MAX_NITS              UINT32_C(600)
#define TB376FC_DISP_BL_BOOT_FLOOR_MIN        UINT32_C(1228)        // ~180 nits
#define TB376FC_DISP_BL_BOOT_FLOOR_MAX        UINT32_C(1500)        // ~220 nits
#define TB376FC_DISP_BL_FADE_STEP_MAX_GAP_NS  UINT64_C(350000000)   // 350 ms
#define TB376FC_DISP_BL_FADE_SLEEP_WINDOW_NS  UINT64_C(2500000000)  // 2.5 s
#define TB376FC_DISP_BL_SLEEP_TRAIL_GUARD_NS  UINT64_C(500000000)   // 500 ms
#define TB376FC_DISP_BL_PUB_COALESCE_NS       UINT64_C(50000000)    // 50 ms
#define TB376FC_DISP_BL_PUB_DELTA_IMMEDIATE   UINT32_C(64)
#define TB376FC_DISP_BL_BOOT_RAMP_GAP_NS      UINT64_C(350000000)   // 350 ms
#define TB376FC_DISP_BL_TOUCH_ACTIVE_WIN_NS   UINT64_C(2500000000)  // 2.5 s

// P9 Issue #6b hardening constants
#define TB376FC_DISP_BL_MIN_PUBLISH_LEVEL     UINT32_C(14)          // >= 2.05 nits -> non-zero slider
#define TB376FC_DISP_BL_RAMP_BREAK_JUMP_DELTA UINT32_C(32)          // sudden touch-drag jump breaks boot ramp
#define TB376FC_DISP_BL_SLIDER_GRACE_NS       UINT64_C(3000000000)  // 3.0 s post-init before touchless sliderPos unlock
#define TB376FC_DISP_DISP_RESPRING_HEAL_NS    UINT64_C(2000000000)  // 2.0 s after sleep before post-reopen swap heals power

// SLEEP-BL-FLASH-01 / Soft wake backlight hold + bounded 800 ms fallback
// Holds 0->1 panel wake at hw=14 (~2.05 nits, > 0 for s2idle_cycle_validate) while publishing
// savedRestoreLevel to IODisplayParameters, eliminating the brief bright hw=640/959 flash before
// CoreBrightness ramps 14 -> 79 -> target (800 ms clears sync SDCard + SPI touch reload + CB IPC
// while staying strictly below 1500 ms TB376FC_DISP_BL_WAKE_RESTORE_GUARD_NS).
#define TB376FC_DISP_BL_WAKE_HOLD_LEVEL       TB376FC_DISP_BL_MIN_PUBLISH_LEVEL
#define TB376FC_DISP_BL_WAKE_FALLBACK_MS      UINT32_C(800)
#define TB376FC_DISP_BL_WAKE_RESTORE_GUARD_NS UINT64_C(1500000000) // 1.5 s quick-resleep mid-ramp guard

// Exact integer-only (0 FP/SIMD) inverse of the 21-point perceptual marketing
// table (2..600 nits) used by CoreBrightness when reading
// IODisplayParameters["brightness"]["value"] at boot/open.
// Prevents the raw-PWM vs perceptual-slider mismatch that caused CoreBrightness
// to interpret raw AW99706 level=1372 (201 nits) as slider=0.335 (56.6 nits -> 386).
static inline uint32_t tb376fcDispBlLevelToSlider(uint32_t level) {
    static const uint32_t kMarketingNits[21] = {
        2U,   3U,   6U,   11U,  19U,  30U,  44U,
        62U,  82U,  106U, 134U, 165U, 200U, 238U,
        280U, 326U, 375U, 428U, 484U, 541U, 600U
    };
    if (level == 0U) {
        return 0U;
    }
    if (level >= TB376FC_DISP_BL_MAX_LEVEL) {
        return TB376FC_DISP_BL_MAX_LEVEL;
    }
    const uint64_t targetNits16 =
        (((uint64_t)level * (uint64_t)TB376FC_DISP_BL_MAX_NITS * UINT64_C(65536)) +
         (uint64_t)(TB376FC_DISP_BL_MAX_LEVEL / 2U)) /
        (uint64_t)TB376FC_DISP_BL_MAX_LEVEL;
    if (targetNits16 <= ((uint64_t)kMarketingNits[0] << 16)) {
        return 0U;
    }
    for (uint32_t i = 0U; i < 20U; ++i) {
        const uint64_t lo16 = (uint64_t)kMarketingNits[i] << 16;
        const uint64_t hi16 = (uint64_t)kMarketingNits[i + 1U] << 16;
        if (targetNits16 <= hi16) {
            const uint64_t den = hi16 - lo16;
            const uint64_t num = (targetNits16 > lo16) ? (targetNits16 - lo16) : 0ULL;
            const uint64_t posDen = ((uint64_t)i * den) + num;
            const uint64_t denom20 = UINT64_C(20) * den;
            const uint64_t slider =
                ((posDen * (uint64_t)TB376FC_DISP_BL_MAX_LEVEL) + (denom20 / 2ULL)) / denom20;
            return (slider > TB376FC_DISP_BL_MAX_LEVEL) ? TB376FC_DISP_BL_MAX_LEVEL : (uint32_t)slider;
        }
    }
    return TB376FC_DISP_BL_MAX_LEVEL;
}

// P9: CoreBrightness _DisplayCreateWithCapabilitiesAndID reads
// IODisplayParameters["brightness"]["value"] ONCE on backboardd boot/respring;
// if it ever reads 0, CoreBrightness latches displayOn=0 & backlightPowered=0
// and stalls brightness factor fades. Clamp published slider to >= 1.
static inline uint32_t tb376fcDispBlLevelToSafeSlider(uint32_t level) {
    const uint32_t s = tb376fcDispBlLevelToSlider(level);
    return (s == 0U) ? 1U : s;
}

static inline uint32_t tb376fcDispBlDefaultBootFloor(uint32_t initialLevel) {
    if (initialLevel < TB376FC_DISP_BL_BOOT_FLOOR_MIN) {
        return TB376FC_DISP_BL_BOOT_FLOOR_MIN;
    }
    if (initialLevel > TB376FC_DISP_BL_BOOT_FLOOR_MAX) {
        return TB376FC_DISP_BL_BOOT_FLOOR_MAX;
    }
    return initialLevel;
}

struct Tb376fcDispBacklightCoord {
    bool     initialized;
    bool     panelPowered;
    bool     inDownwardFade;
    bool     hasPublished;
    bool     bootAutoDimGuard;
    bool     userControlTaken;
    bool     inBootAutoDimRamp;
    bool     hasSliderPos;
    bool     i2cDirty;
    uint32_t hwLevel;
    uint32_t logicalLevel;
    uint32_t preFadeUserLevel;
    uint32_t savedRestoreLevel;
    uint32_t pendingWakeLevel;
    uint32_t lastPublishedLevel;
    uint32_t bootFloorLevel;
    uint32_t lastRawRequested;
    uint32_t lastSeenTouchSeq;
    uint32_t liveTouchHits;
    uint32_t lastSliderPos;
    uint64_t initNs;
    uint64_t lastRequestNs;
    uint64_t fadeStartNs;
    uint64_t lastPowerOffNs;
    uint64_t lastPublishNs;
    uint64_t lastTouchMoveNs;
    uint32_t hwWrites;
    uint32_t hwSkippedNoop;
    uint32_t hwSuppressedOff;
    uint32_t pubCount;
    uint32_t pubCoalesced;
    uint32_t powerSleeps;
    uint32_t powerWakes;
    uint32_t bootFloorClamped;
    uint32_t sliderPosChanges;
    uint32_t clientReopens;
    uint32_t powerDesyncHeals;
    uint32_t i2cErrors;
    bool     wakeSoftRampEnabled;
    bool     wakeHoldPending;
    uint32_t wakeHoldGen;
    uint32_t wakeFallbackLevel;
    uint64_t lastWakeNs;
    uint32_t wakeFallbacksApplied;
};

struct Tb376fcDispBlAction {
    bool     doHwWrite;
    bool     doPublishParams;
    bool     clampedByBootFloor;
    bool     notifyPoweredOn;
    bool     armWakeFallback;
    uint32_t hwTargetLevel;
    uint32_t publishLevel;
    uint32_t wakeFallbackGen;
    uint32_t wakeFallbackTarget;
};

static inline uint32_t tb376fcDispBlAbsDiff(uint32_t a, uint32_t b) {
    return (a >= b) ? (a - b) : (b - a);
}

static inline uint32_t tb376fcDispBlSafePublishLevel(
    const struct Tb376fcDispBacklightCoord *c,
    uint32_t candidateLevel) {
    uint32_t lvl = candidateLevel;
    if (lvl == 0U && c != NULL) {
        lvl = (c->savedRestoreLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL)
            ? c->savedRestoreLevel
            : TB376FC_DISP_BL_DEFAULT_LEVEL;
    }
    if (lvl < TB376FC_DISP_BL_MIN_PUBLISH_LEVEL) {
        lvl = (candidateLevel == 0U) ? TB376FC_DISP_BL_DEFAULT_LEVEL : TB376FC_DISP_BL_MIN_PUBLISH_LEVEL;
    }
    if (lvl > TB376FC_DISP_BL_MAX_LEVEL) {
        lvl = TB376FC_DISP_BL_MAX_LEVEL;
    }
    return lvl;
}

static inline void tb376fcDispBlInit(
    struct Tb376fcDispBacklightCoord *c,
    uint32_t initialLevel,
    uint64_t nowNs) {
    if (c == NULL) {
        return;
    }
    const uint32_t initLvl = (initialLevel > TB376FC_DISP_BL_MAX_LEVEL)
        ? TB376FC_DISP_BL_MAX_LEVEL
        : ((initialLevel > 0U) ? initialLevel : TB376FC_DISP_BL_DEFAULT_LEVEL);
    c->initialized = true;
    c->panelPowered = true;
    c->inDownwardFade = false;
    c->hasPublished = false;
    c->bootAutoDimGuard = false;
    c->userControlTaken = false;
    c->inBootAutoDimRamp = false;
    c->hasSliderPos = false;
    c->i2cDirty = false;
    c->hwLevel = initLvl;
    c->logicalLevel = initLvl;
    c->preFadeUserLevel = (initLvl > TB376FC_DISP_BL_FADE_FLOOR_LEVEL) ? initLvl : TB376FC_DISP_BL_DEFAULT_LEVEL;
    c->savedRestoreLevel = c->preFadeUserLevel;
    c->pendingWakeLevel = 0U;
    c->lastPublishedLevel = initLvl;
    c->bootFloorLevel = 0U;
    c->lastRawRequested = initLvl;
    c->lastSeenTouchSeq = 0U;
    c->liveTouchHits = 0U;
    c->lastSliderPos = 0U;
    c->initNs = nowNs;
    c->lastRequestNs = nowNs;
    c->fadeStartNs = 0ULL;
    c->lastPowerOffNs = 0ULL;
    c->lastPublishNs = nowNs;
    c->lastTouchMoveNs = 0ULL;
    c->hwWrites = 0U;
    c->hwSkippedNoop = 0U;
    c->hwSuppressedOff = 0U;
    c->pubCount = 0U;
    c->pubCoalesced = 0U;
    c->powerSleeps = 0U;
    c->powerWakes = 0U;
    c->bootFloorClamped = 0U;
    c->sliderPosChanges = 0U;
    c->clientReopens = 0U;
    c->powerDesyncHeals = 0U;
    c->i2cErrors = 0U;
    c->wakeSoftRampEnabled = true;
    c->wakeHoldPending = false;
    c->wakeHoldGen = 0U;
    c->wakeFallbackLevel = 0U;
    c->lastWakeNs = 0ULL;
    c->wakeFallbacksApplied = 0U;
}

static inline void tb376fcDispBlSetWakeSoftRamp(
    struct Tb376fcDispBacklightCoord *c,
    bool enabled) {
    if (c == NULL || !c->initialized) {
        return;
    }
    c->wakeSoftRampEnabled = enabled;
    if (!enabled) {
        c->wakeHoldPending = false;
        c->wakeHoldGen += 1U;
        c->wakeFallbackLevel = 0U;
    }
}

static inline void tb376fcDispBlEnableBootAutoDimGuard(
    struct Tb376fcDispBacklightCoord *c,
    uint32_t bootFloorLevel,
    uint32_t curTouchSeq) {
    if (c == NULL || !c->initialized) {
        return;
    }
    if (bootFloorLevel > TB376FC_DISP_BL_MAX_LEVEL) {
        bootFloorLevel = TB376FC_DISP_BL_MAX_LEVEL;
    }
    c->bootFloorLevel = bootFloorLevel;
    c->bootAutoDimGuard = (bootFloorLevel > 0U);
    c->userControlTaken = false;
    c->inBootAutoDimRamp = false;
    c->lastSeenTouchSeq = curTouchSeq;
    c->liveTouchHits = 0U;
    c->lastTouchMoveNs = 0ULL;
    if (c->bootAutoDimGuard && c->savedRestoreLevel < bootFloorLevel) {
        c->savedRestoreLevel = bootFloorLevel;
    }
    if (c->bootAutoDimGuard && c->preFadeUserLevel < bootFloorLevel) {
        c->preFadeUserLevel = bootFloorLevel;
    }
}

static inline bool tb376fcDispBlShouldPublish(
    const struct Tb376fcDispBacklightCoord *c,
    uint32_t level,
    uint64_t nowNs,
    bool force) {
    if (force || !c->hasPublished) {
        return true;
    }
    if (level == c->lastPublishedLevel) {
        return false;
    }
    if (level == 0U || c->lastPublishedLevel == 0U) {
        return true;
    }
    if (tb376fcDispBlAbsDiff(level, c->lastPublishedLevel) >= TB376FC_DISP_BL_PUB_DELTA_IMMEDIATE) {
        return true;
    }
    if (nowNs >= c->lastPublishNs && (nowNs - c->lastPublishNs) >= TB376FC_DISP_BL_PUB_COALESCE_NS) {
        return true;
    }
    return false;
}

// Standalone DisplayBrightnessSliderPosition update (when CoreBrightness sets
// slider position in a dictionary without brightness-nits).
static inline bool tb376fcDispBlOnSliderPosition(
    struct Tb376fcDispBacklightCoord *c,
    uint32_t sliderPos,
    uint64_t nowNs,
    uint32_t curTouchSeq) {
    if (c == NULL || !c->initialized) {
        return false;
    }
    const bool touchMoved = (curTouchSeq != c->lastSeenTouchSeq);
    if (!c->hasSliderPos) {
        c->hasSliderPos = true;
        c->lastSliderPos = sliderPos;
        return false;
    }
    if (sliderPos == c->lastSliderPos) {
        return false;
    }
    c->lastSliderPos = sliderPos;
    c->sliderPosChanges += 1U;
    if (c->bootAutoDimGuard && !c->userControlTaken) {
        const bool pastGrace = (nowNs >= c->initNs) && ((nowNs - c->initNs) >= TB376FC_DISP_BL_SLIDER_GRACE_NS);
        if (touchMoved || pastGrace) {
            c->userControlTaken = true;
            c->inBootAutoDimRamp = false;
            c->liveTouchHits = 2U;
            c->lastSeenTouchSeq = curTouchSeq;
            return true;
        }
    }
    return false;
}

static inline void tb376fcDispBlOnSetRequestEx(
    struct Tb376fcDispBacklightCoord *c,
    uint32_t rawLevel,
    bool livePanelPowered,
    uint64_t nowNs,
    uint32_t curTouchSeq,
    bool hasSliderPosArg,
    uint32_t sliderPosArg,
    struct Tb376fcDispBlAction *outAct) {
    struct Tb376fcDispBlAction act;
    act.doHwWrite = false;
    act.doPublishParams = false;
    act.clampedByBootFloor = false;
    act.notifyPoweredOn = false;
    act.armWakeFallback = false;
    act.hwTargetLevel = rawLevel;
    act.publishLevel = rawLevel;
    act.wakeFallbackGen = 0U;
    act.wakeFallbackTarget = 0U;
    if (c == NULL || !c->initialized) {
        if (outAct != NULL) {
            *outAct = act;
        }
        return;
    }
    if (rawLevel > TB376FC_DISP_BL_MAX_LEVEL) {
        rawLevel = TB376FC_DISP_BL_MAX_LEVEL;
    }

    // Self-heal coordinator panelPowered if live hardware ground truth is ON!
    // Prevents permanent post-respring / ordering-race blackout of the slider.
    if (livePanelPowered && !c->panelPowered) {
        c->panelPowered = true;
        c->powerDesyncHeals += 1U;
        c->inDownwardFade = false;
        c->inBootAutoDimRamp = false;
    }

    const bool effectivePowered = livePanelPowered && c->panelPowered;
    if (!effectivePowered) {
        // Panel is sleeping: NEVER touch AW99706 I2C hardware!
        c->hwSuppressedOff += 1U;
        c->lastRawRequested = rawLevel;
        c->lastSeenTouchSeq = curTouchSeq;
        if (hasSliderPosArg) {
            c->hasSliderPos = true;
            c->lastSliderPos = sliderPosArg;
        }
        c->logicalLevel = rawLevel;
        c->lastRequestNs = nowNs;
        // Ignore trailing sleep-fade ticks right after power-off; only cache deliberate later wake prep.
        if (rawLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL &&
            nowNs >= c->lastPowerOffNs &&
            (nowNs - c->lastPowerOffNs) >= TB376FC_DISP_BL_SLEEP_TRAIL_GUARD_NS) {
            if (!c->bootAutoDimGuard || c->userControlTaken || rawLevel >= c->bootFloorLevel) {
                c->pendingWakeLevel = rawLevel;
            }
        }
        if (outAct != NULL) {
            *outAct = act;
        }
        return;
    }

    const uint64_t gapNs = (nowNs >= c->lastRequestNs) ? (nowNs - c->lastRequestNs) : 0ULL;
    const uint32_t prevRaw = c->lastRawRequested;
    const bool touchMovedAtReq = (curTouchSeq != c->lastSeenTouchSeq);
    uint32_t clampedLevel = rawLevel;

    bool sliderPosChanged = false;
    if (hasSliderPosArg) {
        if (!c->hasSliderPos) {
            c->hasSliderPos = true;
            c->lastSliderPos = sliderPosArg;
        } else if (sliderPosArg != c->lastSliderPos) {
            c->lastSliderPos = sliderPosArg;
            c->sliderPosChanges += 1U;
            sliderPosChanged = true;
        }
    }

    // P9 Hardened Boot/Wake Auto-Dim Guard:
    // - Keeps untouched boot/wake stale-pref ramps (386->40 or 22->40) crisp at ~201 nits
    //   EVEN if user swipes the Lock Screen during the smooth ramp (small delta, sliderPos unchanged).
    // - Immediately unlocks full 1..4095 control on:
    //   (a) Any DisplayBrightnessSliderPosition change (CC drag/tap, Settings, keyboard), OR
    //   (b) Live touch-correlated drag above bootFloor, OR
    //   (c) 2 live touch hits after ramp settles OR breaking ramp via sudden slider jump (>= 32)!
    if (c->bootAutoDimGuard && !c->userControlTaken) {
        const bool touchMoved = (curTouchSeq != c->lastSeenTouchSeq);
        const bool pastGrace = (nowNs >= c->initNs) && ((nowNs - c->initNs) >= TB376FC_DISP_BL_SLIDER_GRACE_NS);
        if (gapNs >= TB376FC_DISP_BL_BOOT_RAMP_GAP_NS) {
            c->inBootAutoDimRamp = false;
        }
        if (c->liveTouchHits > 0U &&
            (nowNs < c->lastTouchMoveNs ||
             (nowNs - c->lastTouchMoveNs) > TB376FC_DISP_BL_TOUCH_ACTIVE_WIN_NS)) {
            c->liveTouchHits = 0U;
        }
        if (sliderPosChanged && (touchMoved || rawLevel > c->bootFloorLevel || pastGrace)) {
            c->userControlTaken = true;
            c->inBootAutoDimRamp = false;
            c->liveTouchHits = 2U;
        }
        if (touchMoved) {
            c->lastSeenTouchSeq = curTouchSeq;
            const uint32_t rawDelta = tb376fcDispBlAbsDiff(rawLevel, prevRaw);
            const bool suddenUserJump = (rawLevel > 0U) && (rawDelta >= TB376FC_DISP_BL_RAMP_BREAK_JUMP_DELTA);
            if (suddenUserJump || rawLevel > c->bootFloorLevel) {
                c->inBootAutoDimRamp = false;
            }
            if (!c->inBootAutoDimRamp && rawLevel > 0U) {
                if (rawLevel > c->bootFloorLevel) {
                    c->userControlTaken = true;
                    c->liveTouchHits = 2U;
                } else {
                    c->liveTouchHits += 1U;
                    c->lastTouchMoveNs = nowNs;
                    if (c->liveTouchHits >= 2U) {
                        c->userControlTaken = true;
                    }
                }
            }
        } else if (!c->userControlTaken && rawLevel > 0U && rawLevel < c->bootFloorLevel) {
            const bool activeTouchBurst = (c->liveTouchHits > 0U) &&
                (nowNs >= c->lastTouchMoveNs) &&
                ((nowNs - c->lastTouchMoveNs) <= TB376FC_DISP_BL_TOUCH_ACTIVE_WIN_NS);
            if (!activeTouchBurst) {
                c->inBootAutoDimRamp = true;
            }
        }

        if (!c->userControlTaken && rawLevel > 0U && rawLevel < c->bootFloorLevel) {
            clampedLevel = c->bootFloorLevel;
            act.clampedByBootFloor = true;
            c->bootFloorClamped += 1U;
        }
    } else {
        c->lastSeenTouchSeq = curTouchSeq;
    }
    c->lastRawRequested = rawLevel;

    // SLEEP-BL-FLASH-01: Any non-zero CoreBrightness request while awake cancels
    // the bounded wake-hold fallback immediately (and skips redundant hw=14 I2C write).
    if (c->wakeHoldPending && clampedLevel > 0U) {
        c->wakeHoldPending = false;
        c->wakeHoldGen += 1U;
    }
    if ((touchMovedAtReq && sliderPosChanged) ||
        (c->wakeFallbackLevel > 0U && clampedLevel >= c->wakeFallbackLevel)) {
        // Explicit user touch+slider move or CoreBrightness finished ramping up -> release restore guard.
        c->wakeFallbackLevel = 0U;
    }
    const bool inWakeRestoreGuard =
        (c->wakeFallbackLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL) &&
        (c->lastWakeNs > 0ULL) &&
        (nowNs >= c->lastWakeNs) &&
        ((nowNs - c->lastWakeNs) <= TB376FC_DISP_BL_WAKE_RESTORE_GUARD_NS);
    if (!inWakeRestoreGuard && c->wakeFallbackLevel > 0U && !c->wakeHoldPending) {
        c->wakeFallbackLevel = 0U;
    }

    const uint32_t prevLogical = c->logicalLevel;
    if (clampedLevel > prevLogical) {
        c->inDownwardFade = false;
        if (clampedLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL) {
            const uint32_t effRestore =
                (inWakeRestoreGuard && clampedLevel < c->wakeFallbackLevel)
                    ? c->wakeFallbackLevel
                    : clampedLevel;
            c->preFadeUserLevel = effRestore;
            c->savedRestoreLevel = effRestore;
        }
    } else if (clampedLevel < prevLogical) {
        if (!c->inDownwardFade) {
            if (prevLogical > TB376FC_DISP_BL_FADE_FLOOR_LEVEL) {
                const uint32_t effPreFade =
                    (inWakeRestoreGuard && prevLogical < c->wakeFallbackLevel)
                        ? c->wakeFallbackLevel
                        : prevLogical;
                c->preFadeUserLevel = effPreFade;
            }
            c->inDownwardFade = true;
            c->fadeStartNs = nowNs;
        } else if (gapNs >= TB376FC_DISP_BL_FADE_STEP_MAX_GAP_NS &&
                   prevLogical > TB376FC_DISP_BL_FADE_FLOOR_LEVEL) {
            // Distinct user adjustment after settling -> refresh pre-fade baseline.
            const uint32_t effPreFade =
                (inWakeRestoreGuard && prevLogical < c->wakeFallbackLevel)
                    ? c->wakeFallbackLevel
                    : prevLogical;
            c->preFadeUserLevel = effPreFade;
            c->fadeStartNs = nowNs;
        }
    } else if (gapNs >= TB376FC_DISP_BL_FADE_STEP_MAX_GAP_NS &&
               clampedLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL) {
        c->inDownwardFade = false;
        const uint32_t effRestore =
            (inWakeRestoreGuard && clampedLevel < c->wakeFallbackLevel)
                ? c->wakeFallbackLevel
                : clampedLevel;
        c->preFadeUserLevel = effRestore;
        c->savedRestoreLevel = effRestore;
    }

    c->logicalLevel = clampedLevel;
    c->lastRequestNs = nowNs;

    if (clampedLevel == c->hwLevel && !c->i2cDirty) {
        c->hwSkippedNoop += 1U;
        act.doHwWrite = false;
    } else {
        act.doHwWrite = true;
        act.hwTargetLevel = clampedLevel;
    }

    // Never publish 0 into IODisplayParameters["brightness"]["value"]!
    act.publishLevel = tb376fcDispBlSafePublishLevel(c, clampedLevel);
    act.doPublishParams = tb376fcDispBlShouldPublish(c, act.publishLevel, nowNs, false);
    if (!act.doPublishParams && act.publishLevel != c->lastPublishedLevel) {
        c->pubCoalesced += 1U;
    }
    if (outAct != NULL) {
        *outAct = act;
    }
}

static inline void tb376fcDispBlOnSetRequestWithTouch(
    struct Tb376fcDispBacklightCoord *c,
    uint32_t rawLevel,
    bool livePanelPowered,
    uint64_t nowNs,
    uint32_t curTouchSeq,
    struct Tb376fcDispBlAction *outAct) {
    tb376fcDispBlOnSetRequestEx(
        c, rawLevel, livePanelPowered, nowNs, curTouchSeq, false, 0U, outAct);
}

static inline void tb376fcDispBlOnSetRequest(
    struct Tb376fcDispBacklightCoord *c,
    uint32_t clampedLevel,
    bool livePanelPowered,
    uint64_t nowNs,
    struct Tb376fcDispBlAction *outAct) {
    tb376fcDispBlOnSetRequestEx(
        c,
        clampedLevel,
        livePanelPowered,
        nowNs,
        (c != NULL) ? c->lastSeenTouchSeq : 0U,
        false,
        0U,
        outAct);
}

static inline void tb376fcDispBlOnPowerChangeWithTouch(
    struct Tb376fcDispBacklightCoord *c,
    uint32_t active,
    uint64_t nowNs,
    uint32_t curTouchSeq,
    struct Tb376fcDispBlAction *outAct) {
    struct Tb376fcDispBlAction act;
    act.doHwWrite = false;
    act.doPublishParams = false;
    act.clampedByBootFloor = false;
    act.notifyPoweredOn = false;
    act.armWakeFallback = false;
    act.hwTargetLevel = 0U;
    act.publishLevel = 0U;
    act.wakeFallbackGen = 0U;
    act.wakeFallbackTarget = 0U;
    if (c == NULL || !c->initialized) {
        if (outAct != NULL) {
            *outAct = act;
        }
        return;
    }

    // Sync touch sequence across power transitions so pre-sleep Home/Lock touches
    // never count as post-wake brightness slider drags.
    c->lastSeenTouchSeq = curTouchSeq;
    c->liveTouchHits = 0U;
    c->inBootAutoDimRamp = false;

    if (active == 0U) {
        const bool wasPowered = c->panelPowered;
        c->panelPowered = false;
        c->lastPowerOffNs = nowNs;
        c->wakeHoldPending = false;
        c->wakeHoldGen += 1U;
        if (wasPowered) {
            c->powerSleeps += 1U;
            // Protect user brightness against CoreBrightness sleep fade-to-10/0!
            const bool recentDownFade = c->inDownwardFade &&
                (nowNs >= c->fadeStartNs) &&
                ((nowNs - c->fadeStartNs) <= TB376FC_DISP_BL_FADE_SLEEP_WINDOW_NS);
            const bool inWakeRestoreGuard =
                (c->wakeFallbackLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL) &&
                (c->lastWakeNs > 0ULL) &&
                (nowNs >= c->lastWakeNs) &&
                ((nowNs - c->lastWakeNs) <= TB376FC_DISP_BL_WAKE_RESTORE_GUARD_NS);
            uint32_t restore = c->savedRestoreLevel;
            if (c->logicalLevel <= TB376FC_DISP_BL_FADE_FLOOR_LEVEL ||
                (recentDownFade && c->preFadeUserLevel > c->logicalLevel)) {
                if (c->preFadeUserLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL) {
                    restore = c->preFadeUserLevel;
                }
            } else if (c->logicalLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL) {
                restore = c->logicalLevel;
            }
            if (inWakeRestoreGuard && restore < c->wakeFallbackLevel) {
                restore = c->wakeFallbackLevel;
            }
            if (restore <= TB376FC_DISP_BL_FADE_FLOOR_LEVEL) {
                restore = TB376FC_DISP_BL_DEFAULT_LEVEL;
            }
            if (c->bootAutoDimGuard && !c->userControlTaken && restore < c->bootFloorLevel) {
                restore = c->bootFloorLevel;
            }
            c->savedRestoreLevel = restore;
            c->pendingWakeLevel = 0U;
            c->wakeFallbackLevel = 0U;
        }
        c->inDownwardFade = false;
        act.hwTargetLevel = 0U;
        // P9: Keep IODisplayParameters["brightness"]["value"] NON-ZERO (savedRestoreLevel)
        // during sleep so a backboardd respring never reads 0 and latches displayOn=0!
        act.publishLevel = tb376fcDispBlSafePublishLevel(c, c->savedRestoreLevel);
        if (c->hwLevel != 0U || c->i2cDirty) {
            act.doHwWrite = true;
        } else {
            c->hwSkippedNoop += 1U;
        }
        act.doPublishParams = tb376fcDispBlShouldPublish(c, act.publishLevel, nowNs, false);
    } else {
        const bool wasPowered = c->panelPowered;
        c->panelPowered = true;
        c->inDownwardFade = false;
        if (wasPowered && c->hwLevel > 0U && !c->i2cDirty) {
            // Already awake & lit (e.g. initial boot requestPowerChange(1)) -> clean no-op!
            c->hwSkippedNoop += 1U;
            act.doHwWrite = false;
            act.doPublishParams = false;
            act.notifyPoweredOn = true;
            act.hwTargetLevel = c->hwLevel;
            act.publishLevel = tb376fcDispBlSafePublishLevel(c, c->hwLevel);
        } else {
            if (!wasPowered) {
                c->powerWakes += 1U;
            }
            uint32_t target = (c->pendingWakeLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL)
                ? c->pendingWakeLevel
                : ((c->savedRestoreLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL)
                    ? c->savedRestoreLevel
                    : TB376FC_DISP_BL_DEFAULT_LEVEL);
            if (c->bootAutoDimGuard && !c->userControlTaken && target < c->bootFloorLevel) {
                target = c->bootFloorLevel;
            }
            c->pendingWakeLevel = 0U;
            c->preFadeUserLevel = target;
            c->savedRestoreLevel = target;
            c->lastRequestNs = nowNs;
            c->lastWakeNs = nowNs;
            act.publishLevel = tb376fcDispBlSafePublishLevel(c, target);

            // SLEEP-BL-FLASH-01: On 0->1 wake with soft-ramp enabled, hold initial hardware
            // backlight at hw=14 (~2.05 nits, >0) and arm a bounded fallback (800 ms) to `target` so
            // CoreBrightness's 14->79->target fade-in has zero bright hw=target pre-flash.
            const bool useSoftWakeHold =
                (!wasPowered) &&
                c->wakeSoftRampEnabled &&
                (c->userControlTaken || !c->bootAutoDimGuard) &&
                (target > TB376FC_DISP_BL_WAKE_HOLD_LEVEL);
            if (useSoftWakeHold) {
                c->logicalLevel = TB376FC_DISP_BL_WAKE_HOLD_LEVEL;
                c->wakeHoldPending = true;
                c->wakeHoldGen += 1U;
                c->wakeFallbackLevel = target;
                act.hwTargetLevel = TB376FC_DISP_BL_WAKE_HOLD_LEVEL;
                act.armWakeFallback = true;
                act.wakeFallbackGen = c->wakeHoldGen;
                act.wakeFallbackTarget = target;
            } else {
                c->logicalLevel = target;
                c->wakeHoldPending = false;
                c->wakeHoldGen += 1U;
                c->wakeFallbackLevel = 0U;
                act.hwTargetLevel = target;
            }
            // Always force fresh AW99706 I2C sync on 0->1 wake or dirty I2C state!
            act.doHwWrite = (!wasPowered) || (c->hwLevel != act.hwTargetLevel) || c->i2cDirty;
            if (!act.doHwWrite) {
                c->hwSkippedNoop += 1U;
            }
            act.doPublishParams = true;
            act.notifyPoweredOn = true;
        }
    }
    if (outAct != NULL) {
        *outAct = act;
    }
}

static inline void tb376fcDispBlOnPowerChange(
    struct Tb376fcDispBacklightCoord *c,
    uint32_t active,
    uint64_t nowNs,
    struct Tb376fcDispBlAction *outAct) {
    tb376fcDispBlOnPowerChangeWithTouch(
        c,
        active,
        nowNs,
        (c != NULL) ? c->lastSeenTouchSeq : 0U,
        outAct);
}

// P9 Respring / Display Client Reopen Handler:
// Invoked when backboardd opens a fresh IOMobileFramebufferUserClient (boot or respring).
// Clears transient fade/ramp latches, guarantees non-zero IODisplayParameters, heals
// panelPowered desync if panel is live, and signals kIOMessageDeviceHasPoweredOn.
static inline void tb376fcDispBlOnClientReopen(
    struct Tb376fcDispBacklightCoord *c,
    bool livePanelPowered,
    uint64_t nowNs,
    uint32_t curTouchSeq,
    struct Tb376fcDispBlAction *outAct) {
    struct Tb376fcDispBlAction act;
    act.doHwWrite = false;
    act.doPublishParams = false;
    act.clampedByBootFloor = false;
    act.notifyPoweredOn = false;
    act.armWakeFallback = false;
    act.hwTargetLevel = 0U;
    act.publishLevel = TB376FC_DISP_BL_DEFAULT_LEVEL;
    act.wakeFallbackGen = 0U;
    act.wakeFallbackTarget = 0U;
    if (c == NULL || !c->initialized) {
        if (outAct != NULL) {
            *outAct = act;
        }
        return;
    }

    c->clientReopens += 1U;
    c->inDownwardFade = false;
    c->inBootAutoDimRamp = false;
    c->liveTouchHits = 0U;
    c->hasSliderPos = false;
    c->lastSeenTouchSeq = curTouchSeq;
    c->wakeHoldPending = false;
    c->wakeHoldGen += 1U;
    c->wakeFallbackLevel = 0U;
    // Post-boot respring (>= 30s after init) permanently releases bootAutoDimGuard
    // so CoreBrightness / Control Center sliders have immediate 1..4095 authority on 1st drag.
    if (nowNs >= c->initNs && (nowNs - c->initNs) >= UINT64_C(30000000000)) {
        c->userControlTaken = true;
    }

    if (livePanelPowered) {
        if (!c->panelPowered) {
            c->panelPowered = true;
            c->powerDesyncHeals += 1U;
        }
        const uint32_t activeLvl = (c->hwLevel > 0U)
            ? c->hwLevel
            : ((c->savedRestoreLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL)
                ? c->savedRestoreLevel
                : TB376FC_DISP_BL_DEFAULT_LEVEL);
        act.publishLevel = tb376fcDispBlSafePublishLevel(c, activeLvl);
        act.doPublishParams = true;
        act.notifyPoweredOn = true;
        if (c->hwLevel == 0U || c->i2cDirty) {
            act.doHwWrite = true;
            act.hwTargetLevel = act.publishLevel;
            c->logicalLevel = act.publishLevel;
            c->preFadeUserLevel = act.publishLevel;
            c->savedRestoreLevel = act.publishLevel;
        } else {
            act.hwTargetLevel = c->hwLevel;
        }
    } else {
        // Panel is currently dark during respring: still keep IODisplayParameters
        // non-zero so the new backboardd does NOT latch displayOn=0 on startup!
        act.publishLevel = tb376fcDispBlSafePublishLevel(c, c->savedRestoreLevel);
        act.doPublishParams = true;
        act.notifyPoweredOn = false;
    }

    (void)nowNs;
    if (outAct != NULL) {
        *outAct = act;
    }
}

// SLEEP-BL-FLASH-01: Bounded 800 ms fallback if CoreBrightness does not
// drive backlight after a soft-held 0->1 wake (e.g. s2idle selftest / stalled CB).
// Strictly generation-tagged & panelPowered-gated so it NEVER lights a sleeping panel.
static inline void tb376fcDispBlOnWakeFallback(
    struct Tb376fcDispBacklightCoord *c,
    uint32_t expectedGen,
    uint64_t nowNs,
    struct Tb376fcDispBlAction *outAct) {
    struct Tb376fcDispBlAction act;
    act.doHwWrite = false;
    act.doPublishParams = false;
    act.clampedByBootFloor = false;
    act.notifyPoweredOn = false;
    act.armWakeFallback = false;
    act.hwTargetLevel = 0U;
    act.publishLevel = TB376FC_DISP_BL_DEFAULT_LEVEL;
    act.wakeFallbackGen = 0U;
    act.wakeFallbackTarget = 0U;
    if (c == NULL || !c->initialized) {
        if (outAct != NULL) {
            *outAct = act;
        }
        return;
    }
    if (!c->panelPowered || !c->wakeHoldPending || c->wakeHoldGen != expectedGen) {
        if (outAct != NULL) {
            *outAct = act;
        }
        return;
    }
    uint32_t target = (c->wakeFallbackLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL)
        ? c->wakeFallbackLevel
        : ((c->savedRestoreLevel > TB376FC_DISP_BL_FADE_FLOOR_LEVEL)
            ? c->savedRestoreLevel
            : TB376FC_DISP_BL_DEFAULT_LEVEL);
    if (target > TB376FC_DISP_BL_MAX_LEVEL) {
        target = TB376FC_DISP_BL_MAX_LEVEL;
    }
    c->wakeHoldPending = false;
    c->wakeHoldGen += 1U;
    c->wakeFallbackLevel = 0U;
    c->logicalLevel = target;
    c->preFadeUserLevel = target;
    c->savedRestoreLevel = target;
    c->lastRequestNs = nowNs;
    c->wakeFallbacksApplied += 1U;
    act.hwTargetLevel = target;
    act.publishLevel = tb376fcDispBlSafePublishLevel(c, target);
    act.doHwWrite = (c->hwLevel != target) || c->i2cDirty;
    if (!act.doHwWrite) {
        c->hwSkippedNoop += 1U;
    }
    act.doPublishParams = tb376fcDispBlShouldPublish(c, act.publishLevel, nowNs, false);
    if (outAct != NULL) {
        *outAct = act;
    }
}

static inline void tb376fcDispBlCommit(
    struct Tb376fcDispBacklightCoord *c,
    const struct Tb376fcDispBlAction *act,
    bool hwWriteOk,
    uint64_t nowNs) {
    if (c == NULL || act == NULL) {
        return;
    }
    if (act->doHwWrite) {
        if (hwWriteOk) {
            c->hwLevel = act->hwTargetLevel;
            c->hwWrites += 1U;
            c->i2cDirty = false;
        } else {
            c->i2cDirty = true;
            c->i2cErrors += 1U;
        }
    }
    if (act->doPublishParams) {
        c->lastPublishedLevel = act->publishLevel;
        c->lastPublishNs = nowNs;
        c->hasPublished = true;
        c->pubCount += 1U;
    }
}

// ============================================================================
// 8. P9 Respring Panel-Power Auto-Heal & GENI I2C Bus Recovery / Retry Engine
// ============================================================================
static inline bool tb376fcDispShouldAutoHealPowerOnSwap(
    bool isNonBlankSurface,
    bool livePanelPowered,
    bool clientOpenedSinceSleep,
    uint64_t nowNs,
    uint64_t lastPowerOffNs) {
    if (!isNonBlankSurface || livePanelPowered || !clientOpenedSinceSleep) {
        return false;
    }
    if (lastPowerOffNs == 0ULL) {
        return true;
    }
    return (nowNs >= lastPowerOffNs) &&
           ((nowNs - lastPowerOffNs) >= TB376FC_DISP_DISP_RESPRING_HEAL_NS);
}

#define TB376FC_DISP_GENI_STATUS_OFF          UINT32_C(0x040)
#define TB376FC_DISP_GENI_SER_M_CLK_CFG_OFF   UINT32_C(0x048)
#define TB376FC_DISP_GENI_M_CMD_CTRL_OFF      UINT32_C(0x604)
#define TB376FC_DISP_GENI_M_IRQ_STATUS_OFF    UINT32_C(0x610)
#define TB376FC_DISP_GENI_M_IRQ_CLEAR_OFF     UINT32_C(0x618)

#define TB376FC_DISP_GENI_M_CMD_ACTIVE        UINT32_C(1u << 0)
#define TB376FC_DISP_GENI_M_CMD_ABORT         UINT32_C(1u << 1)
#define TB376FC_DISP_GENI_M_CMD_CANCEL        UINT32_C(1u << 2)
#define TB376FC_DISP_GENI_M_IRQ_CMD_CANCEL    UINT32_C(1u << 4)
#define TB376FC_DISP_GENI_M_IRQ_CMD_ABORT     UINT32_C(1u << 5)
#define TB376FC_DISP_GENI_M_IRQ_ERR_MASK \
    (UINT32_C(1u << 10) | UINT32_C(1u << 12) | UINT32_C(1u << 13) | \
     UINT32_C(1u << 1)  | UINT32_C(1u << 2)  | UINT32_C(1u << 3))

struct Tb376fcDispGeniRecoveryOps {
    void *ctx;
    int (*read32)(void *ctx, uint64_t pa, uint32_t *outVal);
    int (*write32)(void *ctx, uint64_t pa, uint32_t val);
    void (*udelay)(void *ctx, uint32_t us);
    void (*dsb)(void *ctx);
};

struct Tb376fcDispGeniBusDiag {
    uint32_t geniStatusBefore;
    uint32_t geniStatusAfter;
    uint32_t serMClkCfg;
    uint32_t irqStatusBefore;
    bool     cancelIssued;
    bool     abortIssued;
    bool     idleAfter;
};

static inline int tb376fcDispGeniI2cRecoverBus(
    const struct Tb376fcDispGeniRecoveryOps *ops,
    uint64_t seBase,
    struct Tb376fcDispGeniBusDiag *outDiag) {
    struct Tb376fcDispGeniBusDiag d;
    d.geniStatusBefore = 0U;
    d.geniStatusAfter = 0U;
    d.serMClkCfg = 0U;
    d.irqStatusBefore = 0U;
    d.cancelIssued = false;
    d.abortIssued = false;
    d.idleAfter = false;

    if (ops == NULL || ops->read32 == NULL || ops->write32 == NULL) {
        if (outDiag != NULL) *outDiag = d;
        return -1;
    }
    if (tb376fcDispIsForbiddenPhysRange(seBase, UINT64_C(0x4000))) {
        if (outDiag != NULL) *outDiag = d;
        return -5;
    }

    if (ops->read32(ops->ctx, seBase + TB376FC_DISP_GENI_STATUS_OFF, &d.geniStatusBefore) != 0 ||
        ops->read32(ops->ctx, seBase + TB376FC_DISP_GENI_SER_M_CLK_CFG_OFF, &d.serMClkCfg) != 0 ||
        ops->read32(ops->ctx, seBase + TB376FC_DISP_GENI_M_IRQ_STATUS_OFF, &d.irqStatusBefore) != 0) {
        if (outDiag != NULL) *outDiag = d;
        return -2;
    }

    const bool cmdActive = ((d.geniStatusBefore & TB376FC_DISP_GENI_M_CMD_ACTIVE) != 0U);
    const bool hasErrIrq = ((d.irqStatusBefore & TB376FC_DISP_GENI_M_IRQ_ERR_MASK) != 0U);

    if (cmdActive || hasErrIrq) {
        d.cancelIssued = true;
        (void)ops->write32(ops->ctx, seBase + TB376FC_DISP_GENI_M_CMD_CTRL_OFF, TB376FC_DISP_GENI_M_CMD_CANCEL);
        if (ops->dsb != NULL) ops->dsb(ops->ctx);
        for (uint32_t i = 0U; i < 200U; ++i) {
            uint32_t irq = 0U;
            uint32_t st = 0U;
            if (ops->read32(ops->ctx, seBase + TB376FC_DISP_GENI_M_IRQ_STATUS_OFF, &irq) != 0 ||
                ops->read32(ops->ctx, seBase + TB376FC_DISP_GENI_STATUS_OFF, &st) != 0) {
                break;
            }
            if ((irq & TB376FC_DISP_GENI_M_IRQ_CMD_CANCEL) != 0U || (st & TB376FC_DISP_GENI_M_CMD_ACTIVE) == 0U) {
                break;
            }
            if (ops->udelay != NULL) ops->udelay(ops->ctx, 10U);
        }
        (void)ops->write32(ops->ctx, seBase + TB376FC_DISP_GENI_M_IRQ_CLEAR_OFF, UINT32_C(0xffffffff));
        if (ops->dsb != NULL) ops->dsb(ops->ctx);

        uint32_t stAfterCancel = 0U;
        if (ops->read32(ops->ctx, seBase + TB376FC_DISP_GENI_STATUS_OFF, &stAfterCancel) == 0 &&
            (stAfterCancel & TB376FC_DISP_GENI_M_CMD_ACTIVE) != 0U) {
            d.abortIssued = true;
            (void)ops->write32(ops->ctx, seBase + TB376FC_DISP_GENI_M_CMD_CTRL_OFF, TB376FC_DISP_GENI_M_CMD_ABORT);
            if (ops->dsb != NULL) ops->dsb(ops->ctx);
            for (uint32_t i = 0U; i < 200U; ++i) {
                uint32_t irq = 0U;
                uint32_t st = 0U;
                if (ops->read32(ops->ctx, seBase + TB376FC_DISP_GENI_M_IRQ_STATUS_OFF, &irq) != 0 ||
                    ops->read32(ops->ctx, seBase + TB376FC_DISP_GENI_STATUS_OFF, &st) != 0) {
                    break;
                }
                if ((irq & TB376FC_DISP_GENI_M_IRQ_CMD_ABORT) != 0U || (st & TB376FC_DISP_GENI_M_CMD_ACTIVE) == 0U) {
                    break;
                }
                if (ops->udelay != NULL) ops->udelay(ops->ctx, 10U);
            }
        }
    }

    (void)ops->write32(ops->ctx, seBase + TB376FC_DISP_GENI_M_IRQ_CLEAR_OFF, UINT32_C(0xffffffff));
    if (ops->dsb != NULL) ops->dsb(ops->ctx);
    (void)ops->read32(ops->ctx, seBase + TB376FC_DISP_GENI_STATUS_OFF, &d.geniStatusAfter);
    d.idleAfter = ((d.geniStatusAfter & TB376FC_DISP_GENI_M_CMD_ACTIVE) == 0U);
    if (outDiag != NULL) {
        *outDiag = d;
    }
    return d.idleAfter ? 0 : -18;
}

static inline int tb376fcDispBacklightWriteWithRetry(
    uint32_t level,
    void *ctx,
    int (*writeFn)(void *ctx, uint32_t lvl),
    void (*recoverFn)(void *ctx),
    void (*delayFn)(void *ctx, uint32_t us),
    uint32_t maxRetries,
    uint32_t *outAttempts,
    uint32_t *outRecoveries) {
    uint32_t attempts = 0U;
    uint32_t recoveries = 0U;
    if (writeFn == NULL) {
        if (outAttempts != NULL) *outAttempts = 0U;
        if (outRecoveries != NULL) *outRecoveries = 0U;
        return -1;
    }
    int rc = 0;
    for (uint32_t attempt = 0U; attempt <= maxRetries; ++attempt) {
        attempts += 1U;
        rc = writeFn(ctx, level);
        if (rc == 0) {
            break;
        }
        if (attempt < maxRetries) {
            recoveries += 1U;
            if (recoverFn != NULL) {
                recoverFn(ctx);
            }
            if (delayFn != NULL) {
                delayFn(ctx, 200U);
            }
        }
    }
    if (outAttempts != NULL) *outAttempts = attempts;
    if (outRecoveries != NULL) *outRecoveries = recoveries;
    return rc;
}

// ============================================================================
// 11. P9 Boot Logo Rotation & Aspect-Ratio Guard
//     Prevents double-squashing the Apple boot logo into a tall/skinny ("瘦长")
//     proportion when /chosen/display-rotation is 90 or 270 (landscape native
//     rendering where ProgressUI already draws a 1:1 aspect Apple Logo), AND
//     verifies the actual rendered core logo bounding box is horizontally
//     stretched (W/H > 1.15) before applying the 2190/3504 unsquash transform.
// ============================================================================
static inline bool tb376fcDispBootLogoShouldSkipForRotation(uint32_t dtDisplayRotation) {
    const uint32_t norm = dtDisplayRotation % 360U;
    return (norm == 90U || norm == 270U);
}

static inline bool tb376fcDispBootLogoBboxNeedsUnsquash(uint32_t bboxW, uint32_t bboxH) {
    if (bboxW == 0U || bboxH == 0U) {
        return false;
    }
    // Normal Apple Logo W/H is ~0.82..0.90; stretched 3504/2190 ("很扁") is ~1.32..1.45.
    // Only unsquash when genuinely stretched wider than 1.15 * height.
    return ((uint64_t)bboxW * UINT64_C(100)) > ((uint64_t)bboxH * UINT64_C(115));
}

static inline bool tb376fcDispBootLogoMeasureCoreBbox(
    const uint32_t *scratch,
    int32_t srcW,
    int32_t srcH,
    int32_t syMin,
    int32_t cy,
    uint32_t *outBboxW,
    uint32_t *outBboxH) {
    if (outBboxW != NULL) *outBboxW = 0U;
    if (outBboxH != NULL) *outBboxH = 0U;
    if (scratch == NULL || srcW <= 0 || srcH <= 0) {
        return false;
    }
    // Restrict vertical band to [cy - 260, cy + 170] so a wide horizontal
    // progress bar below the Apple Logo (y > cy + 170) cannot skew bboxW.
    const int32_t coreYMin = cy - 260;
    const int32_t coreYMax = cy + 170;
    int32_t minX = srcW;
    int32_t maxX = -1;
    int32_t minY = srcH;
    int32_t maxY = -1;
    for (int32_t row = 0; row < srcH; ++row) {
        const int32_t absY = syMin + row;
        if (absY < coreYMin || absY > coreYMax) {
            continue;
        }
        const uint32_t *line = scratch + (size_t)row * (size_t)srcW;
        for (int32_t col = 0; col < srcW; ++col) {
            if ((line[col] & UINT32_C(0x00ffffff)) != 0U) {
                if (col < minX) minX = col;
                if (col > maxX) maxX = col;
                if (row < minY) minY = row;
                if (row > maxY) maxY = row;
            }
        }
    }
    if (maxX < minX || maxY < minY) {
        return false;
    }
    if (outBboxW != NULL) *outBboxW = (uint32_t)(maxX - minX + 1);
    if (outBboxH != NULL) *outBboxH = (uint32_t)(maxY - minY + 1);
    return true;
}

// ============================================================================
// 12. Hardware-Scanline 2-Stage DPU Latch Timer Schedule
//     Uses live INTF1 scanline (`curLine`), calibrated `latchLine`, `vtotal`,
//     and active refresh period (`periodUs`) to take a single coarse sleep to
//     600 us before `latchLine`, then poll at 100 us inside the final approach
//     and 300 us post-edge jitter window (~90% fewer Display IOWorkLoop timer
//     wakeups per flip with exact 100 us calibrateHwLatch() precision).
// ============================================================================
#define TB376FC_DISP_LATCH_FINE_POLL_US        UINT32_C(100)
#define TB376FC_DISP_LATCH_LEAD_US             UINT32_C(600)
#define TB376FC_DISP_LATCH_COARSE_MIN_REM_US   UINT32_C(800)
#define TB376FC_DISP_LATCH_GUARD_MARGIN_US     UINT32_C(800)
#define TB376FC_DISP_LATCH_POST_EDGE_FINE_US   UINT32_C(300)

static inline uint32_t tb376fcDispComputeLatchNextDelayUs(
    uint32_t curLine,
    uint32_t latchLine,
    uint32_t vtotal,
    uint32_t periodUs,
    bool calibrated) {
    if (!calibrated || vtotal == 0U ||
        periodUs <= (TB376FC_DISP_LATCH_COARSE_MIN_REM_US + TB376FC_DISP_LATCH_POST_EDGE_FINE_US) ||
        curLine >= vtotal || latchLine >= vtotal) {
        return TB376FC_DISP_LATCH_FINE_POLL_US;
    }
    const uint32_t remLines = (latchLine >= curLine)
        ? (latchLine - curLine)
        : (vtotal - (curLine - latchLine));
    const uint64_t remUs64 = ((uint64_t)remLines * (uint64_t)periodUs) / (uint64_t)vtotal;
    if (remUs64 <= (uint64_t)TB376FC_DISP_LATCH_COARSE_MIN_REM_US) {
        return TB376FC_DISP_LATCH_FINE_POLL_US;
    }
    if (remUs64 > (uint64_t)(periodUs - TB376FC_DISP_LATCH_POST_EDGE_FINE_US)) {
        return TB376FC_DISP_LATCH_FINE_POLL_US;
    }
    uint64_t sleepUs = remUs64 - (uint64_t)TB376FC_DISP_LATCH_LEAD_US;
    const uint64_t maxSleepUs = (uint64_t)(periodUs - TB376FC_DISP_LATCH_GUARD_MARGIN_US);
    if (sleepUs > maxSleepUs) {
        sleepUs = maxSleepUs;
    }
    if (sleepUs < (uint64_t)TB376FC_DISP_LATCH_FINE_POLL_US) {
        return TB376FC_DISP_LATCH_FINE_POLL_US;
    }
    return (uint32_t)sleepUs;
}

// ============================================================================
// 13. Verify-Only Framebuffer Capture Sysctl (`kern.tb376fc_fbcap_snap`) Policy
//     Strictly gated on BOTH `tb376fc-fbcap=1` AND `tb376fc-e2e-probe=1`.
// ============================================================================
#define TB376FC_DISP_FBCAP_CMD_INVALID   0U
#define TB376FC_DISP_FBCAP_CMD_INIT      1U
#define TB376FC_DISP_FBCAP_CMD_FINALIZE  2U
#define TB376FC_DISP_FBCAP_CMD_CAPTURE   3U

static inline bool tb376fcDispFbCapSysctlAllowed(uint32_t fbcapArg, uint32_t e2eProbeArg) {
    return (fbcapArg == 1U) && (e2eProbeArg == 1U);
}

static inline uint32_t tb376fcDispFbCapSysctlDecodeCmd(int32_t rawCmd, uint32_t *outTag) {
    if (outTag != NULL) {
        *outTag = 0U;
    }
    if (rawCmd == -1) {
        return TB376FC_DISP_FBCAP_CMD_INIT;
    }
    if (rawCmd == -2) {
        return TB376FC_DISP_FBCAP_CMD_FINALIZE;
    }
    if (rawCmd >= 0 && rawCmd <= 255) {
        if (outTag != NULL) {
            *outTag = (uint32_t)rawCmd;
        }
        return TB376FC_DISP_FBCAP_CMD_CAPTURE;
    }
    return TB376FC_DISP_FBCAP_CMD_INVALID;
}

#ifdef __cplusplus
}
#endif

#endif // TB376FC_DISPLAY_CORE_H
