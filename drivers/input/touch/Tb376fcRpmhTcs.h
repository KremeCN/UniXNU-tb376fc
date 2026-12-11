// SPDX-License-Identifier: BSD-2-Clause-Patent
// Minimal polling Qualcomm SM8735 Apps RSC (drv@2 @ 0x17a20000) RPMh TCS helper
// for voting QUPv3_1 interconnect/core BCM resources (QUP1=0x50044, CN0=0x50030, SN0=0x50010).
// Register layout and trigger sequence verified against vendor qcom_rpmh.ko (RSC v3.0 / v2.7).
#ifndef TB376FC_RPMH_TCS_H
#define TB376FC_RPMH_TCS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TB376FC_APPS_RSC_DRV2_BASE          0x17a20000ULL
#define TB376FC_APPS_RSC_DRV2_SIZE          0x00010000ULL
#define TB376FC_APPS_RSC_DRV2_TCS_OFFSET    0x00000d00U
#define TB376FC_APPS_RSC_DRV2_TCS_DISTANCE  0x000002a0U

// cmd-db verified BCM addresses & active votes captured on TB376FC Android (apps_rsc-drv-2)
#define TB376FC_RPMH_BCM_ADDR_QUP1          0x00050044U
#define TB376FC_RPMH_BCM_ADDR_CN0           0x00050030U
#define TB376FC_RPMH_BCM_ADDR_SN0           0x00050010U

#define TB376FC_RPMH_BCM_DATA_QUP1_ACTIVE   0x627d89f6U
#define TB376FC_RPMH_BCM_DATA_CN0_ACTIVE    0x20000001U
#define TB376FC_RPMH_BCM_DATA_SN0_ACTIVE    0x62204aafU

#define TB376FC_RPMH_MSGID_WRITE_WAIT       0x00010108U
#define TB376FC_RPMH_MSGID_WRITE_FIRE       0x00010008U

#define TB376FC_RPMH_TCS_CTRL_SYNC_MODE     (1U << 16)
#define TB376FC_RPMH_TCS_CTRL_TRIGGER       (1U << 24)

#define TB376FC_RPMH_MAX_CMDS_PER_TCS       16U
#define TB376FC_RPMH_DEFAULT_POLL_LIMIT     100000U

struct Tb376fcRpmhIoOps {
    void *ctx;
    uint32_t (*rd32)(void *ctx, uint32_t off);
    void (*wr32)(void *ctx, uint32_t off, uint32_t val);
    void (*delayUs)(void *ctx, uint32_t us);
};

struct Tb376fcRpmhCmd {
    uint32_t addr;
    uint32_t data;
    bool wait;
};

struct Tb376fcRpmhRegs {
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

struct Tb376fcRpmhVoteResult {
    uint32_t rscId;
    uint32_t majorVer;
    uint32_t chosenTcs;
    uint32_t statusBefore;
    uint32_t statusAfter;
    uint32_t irqStatus;
    uint32_t cmdStatus[3];
    bool ok;
};

static inline void tb376fcRpmhSelectRegLayout(
    uint32_t rscId,
    uint32_t tcsBase,
    uint32_t tcsDistance,
    struct Tb376fcRpmhRegs *out) {
    const uint32_t major = (rscId >> 16) & 0xffU;
    out->tcsBase = tcsBase;
    out->tcsDistance = tcsDistance ? tcsDistance : TB376FC_APPS_RSC_DRV2_TCS_DISTANCE;
    out->irqEnable = 0x000U;
    out->irqStatus = 0x004U;
    out->irqClear = 0x008U;
    if (major > 2U) {
        // qcom_rpmh.ko rpmh_rsc_reg_offset_ver_3_0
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
        // qcom_rpmh.ko rpmh_rsc_reg_offset_ver_2_7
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

static inline uint32_t tb376fcRpmhTcsReg(
    const struct Tb376fcRpmhRegs *r,
    uint32_t tcsIdx,
    uint32_t regOff) {
    return r->tcsBase + (tcsIdx * r->tcsDistance) + regOff;
}

static inline uint32_t tb376fcRpmhCmdReg(
    const struct Tb376fcRpmhRegs *r,
    uint32_t tcsIdx,
    uint32_t cmdIdx,
    uint32_t regOff) {
    return r->tcsBase + (tcsIdx * r->tcsDistance) + (cmdIdx * r->cmdStride) + regOff;
}

static inline bool tb376fcRpmhWaitRegEq(
    const struct Tb376fcRpmhIoOps *io,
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

static inline bool tb376fcRpmhSendActiveTcs(
    const struct Tb376fcRpmhIoOps *io,
    uint32_t tcsBase,
    uint32_t tcsDistance,
    uint32_t activeTcsCount,
    const struct Tb376fcRpmhCmd *cmds,
    size_t cmdCount,
    uint32_t pollLimit,
    struct Tb376fcRpmhVoteResult *outRes) {
    if (outRes != NULL) {
        outRes->rscId = 0U;
        outRes->majorVer = 0U;
        outRes->chosenTcs = 0xffffffffU;
        outRes->statusBefore = 0U;
        outRes->statusAfter = 0U;
        outRes->irqStatus = 0U;
        outRes->cmdStatus[0] = 0U;
        outRes->cmdStatus[1] = 0U;
        outRes->cmdStatus[2] = 0U;
        outRes->ok = false;
    }
    if (io == NULL || io->rd32 == NULL || io->wr32 == NULL ||
        cmds == NULL || cmdCount == 0U || cmdCount > TB376FC_RPMH_MAX_CMDS_PER_TCS ||
        activeTcsCount == 0U || activeTcsCount > 8U) {
        return false;
    }

    const uint32_t limit = pollLimit ? pollLimit : TB376FC_RPMH_DEFAULT_POLL_LIMIT;
    const uint32_t rscId = io->rd32(io->ctx, 0x0U);
    if (rscId == 0U || rscId == 0xffffffffU) {
        if (outRes != NULL) {
            outRes->rscId = rscId;
        }
        return false;
    }

    struct Tb376fcRpmhRegs r;
    tb376fcRpmhSelectRegLayout(rscId, tcsBase, tcsDistance, &r);
    if (outRes != NULL) {
        outRes->rscId = rscId;
        outRes->majorVer = (rscId >> 16) & 0xffU;
    }

    // Pick first idle active-only TCS (status bit 0 == 1 means controller idle/free)
    uint32_t chosen = 0xffffffffU;
    uint32_t stBefore = 0U;
    for (uint32_t t = 0U; t < activeTcsCount; ++t) {
        const uint32_t st = io->rd32(io->ctx, tb376fcRpmhTcsReg(&r, t, r.status));
        if ((st & 0x1U) != 0U) {
            chosen = t;
            stBefore = st;
            break;
        }
    }
    if (chosen == 0xffffffffU) {
        return false;
    }
    if (outRes != NULL) {
        outRes->chosenTcs = chosen;
        outRes->statusBefore = stBefore;
    }

    const uint32_t cmdEnReg = tb376fcRpmhTcsReg(&r, chosen, r.cmdEnable);
    const uint32_t waitReg = tb376fcRpmhTcsReg(&r, chosen, r.waitForCmpl);
    const uint32_t ctrlReg = tb376fcRpmhTcsReg(&r, chosen, r.control);
    const uint32_t statReg = tb376fcRpmhTcsReg(&r, chosen, r.status);
    const uint32_t irqEnReg = r.tcsBase + r.irqEnable;
    const uint32_t irqStReg = r.tcsBase + r.irqStatus;
    const uint32_t irqClrReg = r.tcsBase + r.irqClear;
    const uint32_t tcsMask = 1U << chosen;

    // Step 1: Clear CMD_ENABLE & WAIT_FOR_CMPL (matches rpmh_rsc_send_data)
    io->wr32(io->ctx, cmdEnReg, 0U);
    if (!tb376fcRpmhWaitRegEq(io, cmdEnReg, 0U, limit)) {
        return false;
    }
    io->wr32(io->ctx, waitReg, 0U);
    if (!tb376fcRpmhWaitRegEq(io, waitReg, 0U, limit)) {
        return false;
    }

    // Mask GIC interrupt for this TCS during polling and clear any stale completion bit
    const uint32_t origIrqEn = io->rd32(io->ctx, irqEnReg);
    io->wr32(io->ctx, irqEnReg, origIrqEn & ~tcsMask);
    io->wr32(io->ctx, irqClrReg, tcsMask);

    // Step 2: Program MSGID / ADDR / DATA for each command (matches __tcs_buffer_write)
    uint32_t enableMask = 0U;
    uint32_t waitMask = 0U;
    for (size_t i = 0U; i < cmdCount; ++i) {
        const uint32_t msgId = cmds[i].wait ? TB376FC_RPMH_MSGID_WRITE_WAIT : TB376FC_RPMH_MSGID_WRITE_FIRE;
        io->wr32(io->ctx, tb376fcRpmhCmdReg(&r, chosen, (uint32_t)i, r.cmdMsgid), msgId);
        io->wr32(io->ctx, tb376fcRpmhCmdReg(&r, chosen, (uint32_t)i, r.cmdAddr), cmds[i].addr);
        io->wr32(io->ctx, tb376fcRpmhCmdReg(&r, chosen, (uint32_t)i, r.cmdData), cmds[i].data);
        enableMask |= (1U << i);
        if (cmds[i].wait) {
            waitMask |= (1U << i);
        }
    }
    io->wr32(io->ctx, waitReg, waitMask);
    io->wr32(io->ctx, cmdEnReg, enableMask);

    // Step 3: Trigger TCS cleanly (matches __tcs_set_trigger: clear TRIGGER -> clear SYNC+TRIGGER -> set SYNC -> set SYNC|TRIGGER)
    const uint32_t ctrlOrig = io->rd32(io->ctx, ctrlReg);
    const uint32_t ctrlNoTrig = ctrlOrig & ~TB376FC_RPMH_TCS_CTRL_TRIGGER;
    io->wr32(io->ctx, ctrlReg, ctrlNoTrig);
    if (!tb376fcRpmhWaitRegEq(io, ctrlReg, ctrlNoTrig, limit)) {
        return false;
    }
    const uint32_t ctrlClean = ctrlOrig & ~(TB376FC_RPMH_TCS_CTRL_TRIGGER | TB376FC_RPMH_TCS_CTRL_SYNC_MODE);
    io->wr32(io->ctx, ctrlReg, ctrlClean);
    if (!tb376fcRpmhWaitRegEq(io, ctrlReg, ctrlClean, limit)) {
        return false;
    }
    io->wr32(io->ctx, ctrlReg, TB376FC_RPMH_TCS_CTRL_SYNC_MODE);
    if (!tb376fcRpmhWaitRegEq(io, ctrlReg, TB376FC_RPMH_TCS_CTRL_SYNC_MODE, limit)) {
        return false;
    }
    io->wr32(io->ctx, ctrlReg, TB376FC_RPMH_TCS_CTRL_SYNC_MODE | TB376FC_RPMH_TCS_CTRL_TRIGGER);

    // Step 4: Poll until TCS completes (status bit 0 returns to 1 or IRQ status latches)
    bool done = false;
    uint32_t stAfter = 0U;
    uint32_t irqSt = 0U;
    for (uint32_t i = 0U; i < limit; ++i) {
        stAfter = io->rd32(io->ctx, statReg);
        irqSt = io->rd32(io->ctx, irqStReg);
        if ((irqSt & tcsMask) != 0U || (stAfter & 0x1U) != 0U) {
            // Confirm controller idle before releasing TCS
            if ((stAfter & 0x1U) != 0U) {
                done = true;
                break;
            }
        }
        if (io->delayUs != NULL) {
            io->delayUs(io->ctx, 1U);
        }
    }

    if ((irqSt & tcsMask) != 0U) {
        io->wr32(io->ctx, irqClrReg, tcsMask);
    }

    if (outRes != NULL) {
        outRes->statusAfter = stAfter;
        outRes->irqStatus = irqSt;
        for (size_t i = 0U; i < cmdCount && i < 3U; ++i) {
            outRes->cmdStatus[i] = io->rd32(io->ctx, tb376fcRpmhCmdReg(&r, chosen, (uint32_t)i, r.cmdStatus));
        }
    }

    // Clear CMD_ENABLE after completion so the TCS slot stays clean
    if (done) {
        io->wr32(io->ctx, cmdEnReg, 0U);
        (void)tb376fcRpmhWaitRegEq(io, cmdEnReg, 0U, 1000U);
    }
    io->wr32(io->ctx, irqEnReg, origIrqEn);

    if (outRes != NULL) {
        outRes->ok = done;
    }
    return done;
}

static inline bool tb376fcRpmhVoteQup1Active(
    const struct Tb376fcRpmhIoOps *io,
    struct Tb376fcRpmhVoteResult *outRes) {
    const struct Tb376fcRpmhCmd cmds[3] = {
        { TB376FC_RPMH_BCM_ADDR_QUP1, TB376FC_RPMH_BCM_DATA_QUP1_ACTIVE, true },
        { TB376FC_RPMH_BCM_ADDR_CN0,  TB376FC_RPMH_BCM_DATA_CN0_ACTIVE,  false },
        { TB376FC_RPMH_BCM_ADDR_SN0,  TB376FC_RPMH_BCM_DATA_SN0_ACTIVE,  true },
    };
    return tb376fcRpmhSendActiveTcs(
        io,
        TB376FC_APPS_RSC_DRV2_TCS_OFFSET,
        TB376FC_APPS_RSC_DRV2_TCS_DISTANCE,
        2U,  // qcom,tcs-config active-only count = 2 (TCS 0..1)
        cmds,
        3U,
        TB376FC_RPMH_DEFAULT_POLL_LIMIT,
        outRes);
}

#ifdef __cplusplus
}
#endif

#endif  // TB376FC_RPMH_TCS_H
