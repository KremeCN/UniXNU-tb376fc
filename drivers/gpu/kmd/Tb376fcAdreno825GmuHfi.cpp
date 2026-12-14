// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adreno 825 (Gen8.6.0 / SM8735) TrustZone SCM + GMU HFI Startup & GX Clock Enable (v8)
// Silicon-verified GMU HFI startup sequence + shared ARM SMCCC SMC64 invoker for PAS.
#include "Tb376fcAdreno825Internal.h"
#include <string.h>
#include <pexpert/pexpert.h>

namespace {

static const uint16_t kGfxArcLvls[12] = {
    0x000u, 0x038u, 0x040u, 0x080u, 0x0c0u, 0x0e0u,
    0x100u, 0x140u, 0x180u, 0x190u, 0x1a0u, 0x1b0u,
};
static const uint16_t kMxArcLvls[13] = {
    0x000u, 0x010u, 0x038u, 0x040u, 0x080u, 0x0c0u, 0x0e0u,
    0x100u, 0x140u, 0x180u, 0x1a0u, 0x1b0u, 0x1c0u,
};
static const uint16_t kCxArcLvls[10] = {
    0x000u, 0x010u, 0x040u, 0x080u, 0x0c0u,
    0x100u, 0x140u, 0x180u, 0x1a0u, 0x1b0u,
};

static_assert(kA825OppCount == 12u, "Adreno 825 GMU HFI perf table has 12 slots (0=off, 1..11=OPP)");
static_assert(kA825OppTable[6].khz == 763000u && kA825OppTable[6].vlvl == 0x100u,
              "OPP 6 must match 763 MHz / vlvl 0x100 (NOM_L1)");
static_assert(kA825OppTable[7].khz == 873000u && kA825OppTable[7].vlvl == 0x140u,
              "OPP 7 must match 873 MHz / vlvl 0x140 (NOM_L2)");

static const uint32_t kDdrKbps[12] = {
    0x0000000u, 0x00bebc2u, 0x0209a8eu, 0x050a524u,
    0x05caf6au, 0x065ce03u, 0x07cb163u, 0x0a3140cu,
    0x0bdf5c2u, 0x0dbb3e5u, 0x0fbc520u, 0x11bc718u,
};

static uint32_t arcIdx(const uint16_t *tbl, uint32_t n, uint16_t lvl) {
    for (uint32_t i = 0u; i < n; ++i) {
        if (tbl[i] >= lvl) return i;
    }
    return n - 1u;
}

static uint32_t gHfiSeq = 0u;

static int hfiSendWait(uint32_t msgId, uint32_t *words, uint32_t dwords, uint32_t *outErr) {
    if (!words || dwords == 0u || dwords > 200u) return -1;
    uint8_t *hfiBase = gA825.gmuBuf.virt + 0xb0000u;
    volatile uint32_t *hfiW = reinterpret_cast<volatile uint32_t *>(hfiBase);
    volatile uint32_t *cmdHdr = hfiW + 6u;
    volatile uint32_t *msgHdr = hfiW + 18u;
    volatile uint32_t *cmdData = hfiW + (0x0350u >> 2);
    volatile uint32_t *msgData = hfiW + (0x1350u >> 2);
    const uintptr_t g = gA825.gpuSubsys.virt;

    a825DcacheCleanInv(hfiBase, 0x100u);
    uint32_t wr = cmdHdr[11];
    const uint32_t rd = cmdHdr[10];
    const uint32_t qSz = 0x400u;
    const uint32_t padded = (dwords + 3u) & ~3u;
    const uint32_t freeW = (rd - wr - 1u) & (qSz - 1u);
    if (wr >= qSz || freeW < padded) return -2;

    gHfiSeq = (gHfiSeq % 0xfffu) + 1u;
    const uint32_t seq = gHfiSeq;
    words[0] = (seq << 20) | ((dwords & 0xffu) << 8) | (msgId & 0xffu);

    for (uint32_t i = 0u; i < dwords; ++i) {
        cmdData[wr] = words[i];
        wr = (wr + 1u) & (qSz - 1u);
    }
    for (uint32_t i = dwords; i < padded; ++i) {
        cmdData[wr] = UINT32_C(0xfafafafa);
        wr = (wr + 1u) & (qSz - 1u);
    }
    a825DcacheCleanInv(hfiBase + 0x0340u, 0x1040u);
    cmdHdr[11] = wr;
    a825DcacheCleanInv(hfiBase, 0x100u);

    a825GpuWr(g, 0x1f994u, 1u);

    const uint32_t maxPolls = kA825HfiFastPollCount + kA825HfiSlowPollCount;
    for (uint32_t poll = 0u; poll < maxPolls; ++poll) {
        const uint32_t intr = a825GpuRd(g, 0x1f992u);
        if ((intr & 1u) != 0u) a825GpuWr(g, 0x1f991u, 1u);
        a825DcacheCleanInv(hfiBase, 0x100u);
        uint32_t mrd = msgHdr[10];
        const uint32_t mwr = msgHdr[11];
        if (mrd == mwr) {
            const uint32_t dUs = tb376fcA825HfiPollDelayUs(poll);
            if (dUs >= 1000u) IOSleep(dUs / 1000u);
            else if (dUs > 0u) IODelay(dUs);
            continue;
        }
        a825DcacheCleanInv(hfiBase + 0x1340u, 0x1040u);
        while (mrd != mwr) {
            if (mrd >= qSz) return -3;
            const uint32_t rHdr = msgData[mrd];
            const uint32_t rCnt = (rHdr >> 8) & 0xffu;
            if (rCnt < 1u || rCnt > 32u) return -4;
            uint32_t pkt[32] A825_UNINIT;
            for (uint32_t i = 0u; i < rCnt; ++i) {
                pkt[i] = msgData[(mrd + i) & (qSz - 1u)];
            }
            mrd = (mrd + ((rCnt + 3u) & ~3u)) & (qSz - 1u);
            msgHdr[10] = mrd;
            a825DcacheCleanInv(hfiBase, 0x100u);

            const uint32_t rId = rHdr & 0xffu;
            const uint32_t rType = (rHdr >> 16) & 0xfu;
            if (rId == 100u && rCnt >= 2u) {
                if (outErr) *outErr = pkt[1];
                continue;
            }
            if ((rType == 1u || rId == 126u) && rCnt >= 3u) {
                if ((pkt[1] >> 20) == seq) {
                    if (pkt[2] != 0u) {
                        if (outErr) *outErr = pkt[2];
                        return -5;
                    }
                    return 0;
                }
            }
        }
    }
    return -6;
}

// Stock msm_kgsl.ko gen8_gmu_power_off: HFI_H2F_MSG_PREPARE_SLUMBER (msg_id=33, 3 dwords: {hdr, bw, freq})
// Preserves upper 16-bit AB encoding (0xffff0000 when AB disabled per adreno_gmu_bus_ab_quantize(0))!
static int a825HfiSendPrepareSlumber(uint32_t bwIdx, uint32_t perfLvl, uint32_t *outFwErr) {
    if (!gA825.started || !gA825.gxOn || !gA825.hfiLock || gA825.ifpc.cxCollapsed) return -10;
    if (perfLvl < 1u) perfLvl = 1u;
    if (perfLvl > 11u) perfLvl = 11u;
    uint32_t ib = bwIdx & 0xffu;
    if (ib > 11u) ib = 11u;
    const uint32_t packedBw = (bwIdx & ~0xffu) | ib;
    uint32_t msg[3] = { 0u, packedBw, perfLvl };
    IOLockLock(gA825.hfiLock);
    const int rc = hfiSendWait(kA825HfiMsgPrepareSlumber, msg, 3u, outFwErr);
    IOLockUnlock(gA825.hfiLock);
    return rc;
}

}  // namespace

int64_t a825SmcInvokeRaw(
    void *cookie,
    uint64_t x0, uint64_t x1, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, uint64_t x6,
    uint64_t *outRes1, uint64_t *outRes2, uint64_t *outX6) {
    (void)cookie;
    register uint64_t r0 __asm__("x0") = x0;
    register uint64_t r1 __asm__("x1") = x1;
    register uint64_t r2 __asm__("x2") = x2;
    register uint64_t r3 __asm__("x3") = x3;
    register uint64_t r4 __asm__("x4") = x4;
    register uint64_t r5 __asm__("x5") = x5;
    register uint64_t r6 __asm__("x6") = x6;
    __asm__ volatile(
        "dsb sy\n\t"
        "smc #0\n\t"
        "dsb sy\n\t"
        : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3), "+r"(r4), "+r"(r5), "+r"(r6)
        :
        : "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
    if (outRes1) *outRes1 = r1;
    if (outRes2) *outRes2 = r2;
    if (outX6) *outX6 = r6;
    return static_cast<int64_t>(r0);
}

void a825SmcDelayUs(void *cookie, uint32_t delayUs) {
    (void)cookie;
    if (delayUs == 0u) return;
    if (delayUs >= 1000u) IOSleep((delayUs + 999u) / 1000u);
    else IODelay(delayUs);
}

int64_t a825ScmGpuInitRegs(uint32_t reqMask) {
    return tb376fcA825SmcCallRetry(
        a825SmcInvokeRaw, nullptr, a825SmcDelayUs, kA825SmcGpuInitRegs, 1u, reqMask, 0u, 0u, nullptr, nullptr);
}

void a825HfiInitTable(volatile uint32_t *hfiW, uint32_t kHfi) {
    hfiW[0] = 0u;
    hfiW[1] = 0xd2u;
    hfiW[2] = 6u;
    hfiW[3] = 0xcu;
    hfiW[4] = 3u;
    hfiW[5] = 3u;
    tb376fcA825ZeroBytes(const_cast<uint32_t *>(hfiW + 6u), 0x330u);
    static const uint32_t kQTypes[3] = { 0x0a00u, 0x0a01u, 0x2802u };
    for (uint32_t q = 0u; q < 3u; ++q) {
        volatile uint32_t *qh = hfiW + 6u + q * 12u;
        qh[0] = 1u;
        qh[1] = kHfi + 0x0350u + q * 0x1000u;
        qh[2] = kQTypes[q];
        qh[3] = 0x0400u;
    }
    gHfiSeq = 0u;
}

bool a825RunGmuHfiBringup(A825GmuHfiDiag *d) {
    tb376fcA825ZeroBytes(d, sizeof(*d));
    const uintptr_t g = gA825.gpuSubsys.virt;
    const bool isWarm = gA825.started;
    d->pwrClkPre = a825GpuRd(g, 0x1f7e8u);
    gA825.gmuPrepSlumberFn = a825HfiSendPrepareSlumber;
    // Note: gA825.ifpc.mode and cold-boot mode2bFlags are initialized once in a825CoreStartLocked
    // BEFORE clocks/GDSC/SCM so Mode 2B preserves ScmBclOk/HubClkOk across bringup & warm reboot!

    uint32_t perf[64] A825_UNINIT;
    tb376fcA825ZeroBytes(perf, sizeof(perf));
    perf[1] = 0u;
    perf[2] = 1u;
    perf[3] = 12u;
    perf[4] = 3u;
    perf[5] = 0u;
    perf[6] = 0xffffffffu;
    perf[7] = 0u;
    for (uint32_t i = 0u; i < 11u; ++i) {
        const Tb376fcA825OppSpec &opp = kA825OppTable[i + 1u];
        const uint32_t gIdx = arcIdx(kGfxArcLvls, 12u, opp.vlvl);
        const uint32_t mIdx = arcIdx(kMxArcLvls, 13u, kGfxArcLvls[gIdx]);
        const uint32_t base = 5u + (i + 1u) * 3u;
        perf[base + 0u] = (static_cast<uint32_t>(kGfxArcLvls[gIdx]) << 16) | (mIdx << 8) | gIdx;
        perf[base + 1u] = UINT32_C(0xffffc000) | ((mIdx & 0x3fu) << 8) | 0xffu;
        perf[base + 2u] = opp.khz;
    }
    const uint32_t gmuOff = 5u + 12u * 3u;
    perf[gmuOff + 0u] = 3u;
    perf[gmuOff + 1u] = 2u;
    perf[gmuOff + 2u] = 0u;
    perf[gmuOff + 3u] = 0u;
    const uint32_t c500 = arcIdx(kCxArcLvls, 10u, 0x040u), m500 = arcIdx(kMxArcLvls, 13u, 0x040u);
    const uint32_t c650 = arcIdx(kCxArcLvls, 10u, 0x080u), m650 = arcIdx(kMxArcLvls, 13u, 0x080u);
    perf[gmuOff + 4u] = (0x0040u << 16) | (m500 << 8) | c500;
    perf[gmuOff + 5u] = 500000u;
    perf[gmuOff + 6u] = (0x0080u << 16) | (m650 << 8) | c650;
    perf[gmuOff + 7u] = 650000u;
    d->rcPerf = hfiSendWait(15u, perf, 49u, &d->fwErr);

    uint32_t bwFix = 1u;
    (void)PE_parse_boot_argn("tb376fc-bw-fix", &bwFix, sizeof(bwFix));
    uint32_t bw[160] A825_UNINIT;
    tb376fcA825ZeroBytes(bw, sizeof(bw));
    bw[1] = 12u; bw[2] = 1u; bw[3] = 3u; bw[4] = 1u; bw[5] = 7u;
    bw[6] = 0x50030u; bw[12] = 0x40000000u;
    bw[18] = bwFix ? 0x60004001u : 0x60000001u; // CN0: gmu_ab=1 -> ab=1, ib=1
    // Stock msm_kgsl.ko gen8_ddr_bcms (.data+0x6388) + live SM8735 cmd-db.txt exact order & buswidths:
    //   [0] SH0 (0x50004): cmd-db width=64, kgsl buswidth=16, unit=4800000 -> ((kbps * 64 / 16) * 1000) / 4800000 (4x!)
    //   [1] MC0 (0x50000): cmd-db width=16, kgsl buswidth=4,  unit=4800000 -> ((kbps * 16 / 4)  * 1000) / 4800000 (4x!)
    //   [2] ACV (0x50068): fixed=1, BIT(2)=0x4 perfmode vote when kbps >= 0x00a3140c (lvl>=7)
    // lvl11 (18,597,656 kbps): vSh = vMc = 15,498 (0x3c8a -> 74.39 GB/s full LPDDR5X-8533!)
    bw[24] = 0x50004u; bw[25] = 0x50000u; bw[26] = 0x50068u;
    for (uint32_t lvl = 0u; lvl < 12u; ++lvl) {
        const uint32_t row = 32u + lvl * 8u;
        const uint32_t kbps = kDdrKbps[lvl];
        if (kbps == 0u) {
            bw[row + 0u] = 0x40000000u;
            bw[row + 1u] = 0x40000000u;
            bw[row + 2u] = 0x40000000u;
        } else {
            const uint64_t pkSh = (((static_cast<uint64_t>(kbps) * 64ull) / 16ull) * 1000ull) / 4800000ull;
            const uint64_t pkMc = (((static_cast<uint64_t>(kbps) * 16ull) / 4ull) * 1000ull) / 4800000ull;
            const uint64_t pk1x = (static_cast<uint64_t>(kbps) * 1000ull) / 4800000ull;
            const uint32_t vSh = (pkSh > 0x3fffu) ? 0x3fffu : (pkSh ? static_cast<uint32_t>(pkSh) : 1u);
            const uint32_t vMc = (bwFix != 0u)
                ? ((pkMc > 0x3fffu) ? 0x3fffu : (pkMc ? static_cast<uint32_t>(pkMc) : 1u))
                : ((pk1x > 0x3fffu) ? 0x3fffu : (pk1x ? static_cast<uint32_t>(pk1x) : 1u));
            const uint32_t acvVote = (kbps >= 0x00a3140cu) ? 0x0004u : 0x0000u;
            bw[row + 0u] = 0x60000000u | (vSh << 14) | vSh;
            bw[row + 1u] = 0x60000000u | (vMc << 14) | vMc;
            bw[row + 2u] = 0x60000000u | acvVote;
        }
    }
    if (!isWarm) {
        IOLog("[tb376fc-gmu-bw] fix=%u (4xMC0) lvl1=(SH0=0x%08x MC0=0x%08x ACV=0x%08x) lvl11=(SH0=0x%08x MC0=0x%08x ACV=0x%08x) CN0=0x%08x\n",
              bwFix, bw[32u + 8u], bw[32u + 9u], bw[32u + 10u],
              bw[32u + 88u], bw[32u + 89u], bw[32u + 90u], bw[18]);
    }
    if (d->rcPerf == 0) d->rcBw = hfiSendWait(3u, bw, 160u, &d->fwErr);

    // Stock msm_kgsl.ko gen8_hfi_start -> gen8_hfi_send_bcl_feature_ctrl (0x5cc34):
    // Mode 2B ONLY, gated on SCM(0xB) success! Must run BEFORE HFI_FEATURE_IFPC & CORE_FW_START.
    if (gA825.ifpc.mode >= kA825IfpcModeCxSlumber &&
        (gA825.ifpc.mode2bFlags & kA825Mode2bFlagScmBclOk) != 0u &&
        d->rcPerf == 0 && d->rcBw == 0) {
        uint32_t bclCmd[4];
        tb376fcA825BuildBclFeatureCtrlWords(kA825DefaultBclData, bclCmd);
        uint32_t bclFwErr = 0u;
        const int bclRc = hfiSendWait(kA825HfiMsgFeatureCtrl, bclCmd, 4u, &bclFwErr);
        if (bclRc == 0 && bclFwErr == 0u) {
            gA825.ifpc.mode2bFlags |= kA825Mode2bFlagHfiBclOk;
        } else {
            gA825.ifpc.mode2bFlags &= static_cast<uint8_t>(~kA825Mode2bFlagHfiBclOk);
            if (!isWarm) {
                IOLog("[tb376fc-gpu-ifpc] HFI FEATURE_CTRL(BCL) rc=%d fw=0x%x\n", bclRc, bclFwErr);
            }
        }
    }

    // Standby Tier-2C (GMU IFPC):
    //   - Mode 1 & Mode 2A: keep 100% byte-identical to live-proven (send HFI_FEATURE_IFPC data=0).
    //   - Mode 2B (tb376fc-gpu-ifpc=3): exact stock msm_kgsl.ko Non-IFPC CX Slumber (idle_level=0)!
    //     gen8_hfi_send_ifpc_feature_ctrl (0x5d0a8..0x5d0b0) skips HFI_FEATURE_IFPC when idle_level!=3,
    //     keeping gen80600_gmu.bin num_states==1 (0x0e72c..0x0e738) so autonomous IFPC (0x11aa0..0x11e74)
    //     is NEVER armed on OOB_GPU_CLEAR and HFI_H2F_MSG_PREPARE_SLUMBER (msg 33 -> 0x0c758 -> 0x0c900 ->
    //     0x125b0 -> 0x0c000(0)) directly collapses GX GDSC (0x03d68024=0x223801) and halts CM3!
    if (gA825.ifpc.mode >= kA825IfpcModeGxOob &&
        gA825.ifpc.mode < kA825IfpcModeCxSlumber &&
        d->rcPerf == 0 && d->rcBw == 0) {
        uint32_t ifpcCmd[4];
        tb376fcA825BuildIfpcFeatureCtrlWords(0u, ifpcCmd);
        uint32_t ifpcFwErr = 0u;
        const int ifpcRc = hfiSendWait(kA825HfiMsgFeatureCtrl, ifpcCmd, 4u, &ifpcFwErr);
        gA825.ifpc.hfiIfpcRc = ifpcRc;
        gA825.ifpc.hfiIfpcFwErr = ifpcFwErr;
        if (ifpcRc != 0 || ifpcFwErr != 0u) {
            IOLog("[tb376fc-gpu-ifpc] HFI FEATURE_CTRL(IFPC) rc=%d fw=0x%x -> fallback mode=0\n",
                  ifpcRc, ifpcFwErr);
            gA825.ifpc.mode = kA825IfpcModeOff;
        }
    } else if (gA825.ifpc.mode >= kA825IfpcModeCxSlumber) {
        gA825.ifpc.hfiIfpcRc = 0;
        gA825.ifpc.hfiIfpcFwErr = 0u;
    }

    uint32_t fwStart[2] = { 0u, 0u };
    if (d->rcPerf == 0 && d->rcBw == 0) d->rcFw = hfiSendWait(14u, fwStart, 2u, &d->fwErr);

    // GMU HFI CRITICAL FIX: struct a6xx_hfi_gx_bw_perf_vote_cmd = {hdr, ack_type=1, freq, bw}!
    // On cold boot: OPP 9 (1050 MHz) + DDR BW 11 (18.6 GB/s). On Mode 2B warm reboot: restore active OPP/BW!
    uint32_t initOpp = 9u;
    uint32_t initBw  = 11u;
    if (isWarm) {
        initOpp = (gA825.ifpc.restoreOpp >= 1u && gA825.ifpc.restoreOpp <= 11u)
            ? gA825.ifpc.restoreOpp : kA825DefaultRestoreOpp;
        initBw = (gA825.ifpc.restoreBw >= 1u && gA825.ifpc.restoreBw <= 11u)
            ? gA825.ifpc.restoreBw : kA825DefaultRestoreBw;
    }
    uint32_t vote[4] = { 0u, 1u, initOpp, initBw };
    if (d->rcPerf == 0 && d->rcBw == 0 && d->rcFw == 0) {
        d->rcVote = hfiSendWait(30u, vote, 4u, &d->fwErr);
        if (d->rcVote != 0) {
            uint32_t fbVote[4] = { 0u, 1u, kA825DefaultRestoreOpp, kA825DefaultRestoreBw };
            d->rcVote = hfiSendWait(30u, fbVote, 4u, &d->fwErr);
        }
    }

    a825GpuWr(g, 0x1f994u, UINT32_C(1) << 30);
    for (uint32_t ms = 0u; ms < 100u; ++ms) {
        if ((a825GpuRd(g, 0x1f992u) & (UINT32_C(1) << 31)) != 0u) {
            a825GpuWr(g, 0x1f991u, UINT32_C(1) << 31);
            // On Mode 2B warm reboot (isWarm==true), defer publishing oobHeld=true until
            // a825InitGxPipelineLocked(true) finishes cleanly (tb376fcA825IfpcEnsureAwake sets it)
            // so SPI 332 IRQ handler / watch threads never touch GX mid-reinit!
            if (!isWarm) {
                __atomic_store_n(&gA825.oobHeld, true, __ATOMIC_RELEASE);
                gA825.ifpc.oobHeld = 1u;
            }
            d->oobOk = true;
            break;
        }
        IOSleep(1);
    }

    uint32_t startMsg[1] = { 0u };
    if (d->rcPerf == 0 && d->rcBw == 0 && d->rcFw == 0 && d->rcVote == 0 && d->oobOk) {
        d->rcStart = hfiSendWait(10u, startMsg, 1u, &d->fwErr);
    }

    for (uint32_t ms = 0u; ms < 100u; ++ms) {
        d->pwrClkPost = a825GpuRd(g, 0x1f7e8u);
        if ((d->pwrClkPost & 0x3u) == 0u) break;
        IOSleep(1);
    }
    if (isWarm) {
        return tb376fcA825WarmHfiBringupOk(
            d->rcPerf, d->rcBw, d->rcFw, d->rcVote, d->oobOk, d->rcStart, d->pwrClkPost);
    }
    return ((d->pwrClkPost & 0x3u) == 0u);
}


// ============================================================================
// Runtime GMU HFI msg_id=30 (GX_BW_PERF_VOTE) + Standby Tier-2C
// Exact struct a6xx_hfi_gx_bw_perf_vote_cmd layout: {hdr, ack_type=1, freq, bw}
// NEVER sends oppIdx=0 on msg_id=30 (clamped >=1); Mode >= 2 allows bwIdx=0 DDR drop!
// ============================================================================
int a825GmuVotePerfBw(uint32_t oppIdx, uint32_t bwIdx, uint32_t *outFwErr) {
    if (!gA825.started || !gA825.gxOn || !gA825.hfiLock || gA825.ifpc.cxCollapsed) return -10;
    if (gA825.ifpc.mode < kA825IfpcModeGxOob && !gA825.oobHeld) return -10;
    if (oppIdx < 1u) oppIdx = 1u;
    if (gA825.ifpc.mode < kA825IfpcModeSlumber && bwIdx < 1u) bwIdx = 1u;
    if (oppIdx > 11u) oppIdx = 11u;
    if (bwIdx > 11u) bwIdx = 11u;
    uint32_t vote[4] = { 0u, 1u, oppIdx, bwIdx };
    IOLockLock(gA825.hfiLock);
    const int rc = hfiSendWait(30u, vote, 4u, outFwErr);
    IOLockUnlock(gA825.hfiLock);
    return rc;
}
