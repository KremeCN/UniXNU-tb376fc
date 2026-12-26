// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adreno 825 GMU IFPC & Standby Tier-2C: Host ASan+UBSan Unit Test Suite
// Tests:
//   1. Boot-arg resolver (tb376fc-gpu-ifpc=0/1/2 + tb376fc-a1-tier=0..4/31/32 + kill-switch override)
//   2. HFI_H2F_MSG_FEATURE_CTRL (msg 11, feature 9 IFPC) encoding
//   3. Gen8.6.0 pwrup_reglist binary packing (1,512 B <= 2,048 B, 81/22/56, 0x08e09 override)
//   4. Hard OOB_GPU clear rejection when activeSubmits>0, rptr!=wptr, bvRptr!=wptr, or recovering
//   5. Mode 0 (kill-switch): exact no-op (zero 0x1f994 writes, zero HFI slumber votes)
//   6. Mode 1 (GX IFPC + guarded OOB_GPU release): 0x1f994 BIT(31)/BIT(30), 0x1f992 ACK, 0x1f991 CLR,
//      0x1f7e8 GX-ON verification, IRQ/GBIF post-wake restore
//   7. Mode 2 (+ HFI opp=0/bwIdx=0 slumber on S2Idle + wake restore before next submit):
//      strict OOB-clear -> opp=0/bw=0 order, wake restore -> OOB-set order, awake->sleep upgrade,
//      graceful fallback when GMU rejects opp=0 or bw=0, ACK/GX-ON timeout safety, 100x stress soak
//   8. WC-safe zero/copy/move memory helpers (aligned, unaligned, overlapping)
#include <atomic>
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "Tb376fcAdreno825Internal.h"

namespace {

struct RegEvent {
    bool isWrite;
    uint32_t reg;
    uint32_t val;
};

struct HfiVoteEvent {
    uint32_t opp;
    uint32_t bw;
};

struct PrepSlumberEvent {
    uint32_t bwIdx;
    uint32_t perfLvl;
};

struct CxCheckpointEvent {
    uint32_t step;
    uint32_t a;
    uint32_t b;
};

struct MockGpuHw {
    uint32_t oobAckDelayPolls = 2u;
    uint32_t oobAckPollCount = 0u;
    bool oobAckNever = false;
    uint32_t gxUpDelayPolls = 1u;
    uint32_t gxUpPollCount = 0u;
    bool gxUpNever = false;
    bool gxCollapsed = false;
    bool atomicOobHeld = true;
    bool oobClearedBeforeRegWrite = false;
    uint32_t rbbmInt0Mask = kA825BitRbbmCpCacheFlushTs;
    uint32_t rbbmInt0Status = kA825BitRbbmCpCacheFlushTs;
    uint32_t gbifScid0 = 0x02492500u;
    uint32_t gbifScid1 = 0x09249249u;
    uint32_t gmuKeepalive = 1u;
    uint32_t gmuPreemptKeepalive = 1u;
    uint32_t gmuAoBusyMask = 0u;
    uint32_t gmuPwrCtrSel0 = 0x19171300u;
    uint32_t gmuPwrCtrSel1 = 0u;
    uint32_t gmuPwrCtrEn = 0u;
    uint32_t gmuIfpcHystVal = 0x80001680u;
    uint32_t gmuBusyDiagVal = 0x00800000u;
    uint32_t tcsmFailSlot = 0u;
    uint32_t tcsmFailVal = 0x00002200u;
    bool loseIrqAndGbifOnCollapse = false;

    bool rejectOppZero = true;   // SM8735P GMU FW rejects oppIdx=0 on msg_id=30!
    bool rejectBwZero = false;
    bool rejectRestoreOnce = false;
    bool rejectAllVotes = false;

    // Mode 2B (CX Slumber + Warm Reboot) mock silicon state:
    bool nonIfpcActiveMode = false;     // Stock idle_level==0: 0x1f7e9 stays 0 until msg 33 collapses GX -> 0xf!
    bool postPrepSlumberGxOff = false;
    uint32_t lowestIdleDelayPolls = 2u;
    uint32_t lowestIdlePolls = 0u;
    bool lowestIdleNever = false;
    bool tcsmNeverReady = false;
    bool rejectPrepSlumber = false;
    uint32_t cm3IdleDelayPolls = 2u;
    uint32_t cm3IdlePolls = 0u;
    bool cm3IdleNever = false;
    uint32_t rsccSleepDelayPolls = 2u;
    uint32_t rsccSleepPolls = 0u;
    bool rsccSleepNever = false;
    uint32_t rsccWakeAckDelayPolls = 2u;
    uint32_t rsccWakeAckPolls = 0u;
    uint32_t rsccSeqBusyDelayPolls = 2u;
    uint32_t rsccSeqBusyPolls = 0u;
    bool rsccWakeNever = false;
    bool gbifHaltNever = false;
    bool gxStuckOnAtStep7 = false;
    bool failWarmOnLatchedGbif = false;
    uint32_t cm3Sysreset = 0u;
    uint32_t gbifHalt = 0u;
    uint32_t gbifHaltAck = 0u;
    bool cxGdscOffSucceeds = true;
    uint32_t cxGdscOffVal = 0x00228801u;
    uint32_t cxHwCtrlOffVal = 0x00000000u;
    bool enableCheckpoints = false;
    bool warmRebootFails = false;
    uint32_t gmuLogStreamVal = 0x12345678u;
    uint32_t cxClksOffCalls = 0u;
    uint32_t warmRebootCalls = 0u;
    uint32_t liveBoCount = 17u;
    uint32_t liveGfxL0 = 1u;
    uint32_t liveGmuL0 = 0u;
    uint32_t liveNextFence = 42u;
    bool sawRsccWakeInReboot = false;
    bool rbbmClkAck = true;
    uint32_t gxClkctlGdscr = 0x00000007u;
    uint32_t gxClkctlCfgGdscr = 0u;

    uint32_t curAperture = 0u;
    uint32_t totalDelayUs = 0u;
    std::vector<RegEvent> regLog;
    std::vector<HfiVoteEvent> voteLog;
    std::vector<PrepSlumberEvent> prepSlumberLog;
    std::vector<CxCheckpointEvent> cpLog;
    std::vector<uint32_t> opOrder;  // 1=OOB_CLEAR, 2=OOB_SET, 3=HFI_SLUMBER, 4=HFI_RESTORE, 5=PREP_SLUMBER, 6=CX_OFF, 7=WARM_REBOOT

    static uint32_t sReadReg(void *ctx, uint32_t reg) {
        auto *m = static_cast<MockGpuHw *>(ctx);
        uint32_t v = 0u;
        if (reg == kA825RegGmu2HostIntrInfo) {
            m->oobAckPollCount++;
            if (!m->oobAckNever && m->oobAckPollCount >= m->oobAckDelayPolls) {
                v = kA825BitOobGpuAck;
            }
        } else if (reg == kA825RegGmuSptpracPwrClkStatus) {
            if (!m->gxCollapsed || (m->gxStuckOnAtStep7 && (m->cm3Sysreset & 1u) != 0u)) {
                v = 0u;
            } else {
                m->gxUpPollCount++;
                if (!m->gxUpNever && m->gxUpPollCount >= m->gxUpDelayPolls) {
                    m->gxCollapsed = false;
                    v = 0u;
                } else {
                    v = 0x3u;
                }
            }
        } else if (reg == kA825RegGmuRpmhPowerState) {
            m->lowestIdlePolls++;
            if (m->lowestIdleNever) {
                v = 2u;  // Transitional/non-idle power state (neither ACTIVE=0 nor IFPC=3)
            } else if (m->nonIfpcActiveMode) {
                v = m->postPrepSlumberGxOff ? 0xfu : 0u;
            } else if (m->lowestIdlePolls >= m->lowestIdleDelayPolls) {
                m->gxCollapsed = true;
                m->gxUpPollCount = 0u;
                m->gxUpNever = true;  // keep GX off while checking lowest idle
                v = 3u;
            } else {
                v = 2u;
            }
        } else if (reg == kA825RegGmuAoCm3Status) {
            m->cm3IdlePolls++;
            if (m->lowestIdleNever) {
                v = m->gmuBusyDiagVal;
            } else {
                v = (!m->cm3IdleNever && m->cm3IdlePolls >= m->cm3IdleDelayPolls) ? 0u : kA825BitGmuCm3Busy;
            }
        } else if (reg == kA825RegGmuPwrCtrSelect0) {
            v = m->gmuPwrCtrSel0;
        } else if (reg == kA825RegGmuPwrCtrSelect1) {
            v = m->gmuPwrCtrSel1;
        } else if (reg == kA825RegGmuAoGpuCxBusyMask) {
            v = m->gmuAoBusyMask;
        } else if (reg == kA825RegGmuPwrColInterFrameHyst) {
            v = m->gmuIfpcHystVal;
        } else if (reg == kA825RegGmuLogStream) {
            v = m->gmuLogStreamVal;
        } else if (reg == kA825RegRsccSleepStatus) {
            m->rsccSleepPolls++;
            v = (!m->rsccSleepNever && m->rsccSleepPolls >= m->rsccSleepDelayPolls) ? kA825BitRsccSleepDone : 0u;
        } else if (reg == kA825RegGmuRsccControlAck) {
            m->rsccWakeAckPolls++;
            v = (!m->rsccWakeNever && m->rsccWakeAckPolls >= m->rsccWakeAckDelayPolls) ? 2u : 0u;
        } else if (reg == kA825RegRsccSeqBusyDrv0) {
            m->rsccSeqBusyPolls++;
            v = (!m->rsccWakeNever && m->rsccSeqBusyPolls >= m->rsccSeqBusyDelayPolls) ? 0u : 1u;
        } else if (reg == kA825RegGmuCm3Sysreset) {
            v = m->cm3Sysreset;
        } else if (reg == kA825RegGbifHalt) {
            v = m->gbifHalt;
        } else if (reg == kA825RegGbifHaltAck) {
            v = m->gbifHaltAck;
        } else if (reg >= 0x1434au && reg <= 0x14932u) {
            static const uint32_t kTcsmRegs[kA825RsccTcsmDrv0Count] = {
                0x1434au, 0x143f2u, 0x1449au, 0x14542u, 0x145eau,
                0x14692u, 0x1473au, 0x147e2u, 0x1488au, 0x14932u
            };
            const bool isFailSlot = (m->tcsmFailSlot < kA825RsccTcsmDrv0Count && reg == kTcsmRegs[m->tcsmFailSlot]);
            v = (m->tcsmNeverReady && isFailSlot) ? m->tcsmFailVal : 1u;
        } else if (reg == kA825RegRbbmInt0Mask) {
            v = m->rbbmInt0Mask;
        } else if (reg == kA825RegRbbmInt0Status) {
            v = m->rbbmInt0Status;
        } else if (reg == kA825RegGbifScid0) {
            v = m->gbifScid0;
        } else if (reg == kA825RegGbifScid1) {
            v = m->gbifScid1;
        } else if (reg == kA825RegRbbmClockStatus) {
            v = m->rbbmClkAck ? 1u : 0u;
        } else if (reg == kA825RegGxClkctlGdscr) {
            v = m->gxClkctlGdscr;
        } else if (reg == kA825RegGxClkctlCfgGdscr) {
            v = m->gxClkctlCfgGdscr;
        } else {
            v = 0xA0000000u | (m->curAperture << 4) | (reg & 0xffffu);
        }
        m->regLog.push_back({false, reg, v});
        return v;
    }

    static void sWriteReg(void *ctx, uint32_t reg, uint32_t val) {
        auto *m = static_cast<MockGpuHw *>(ctx);
        m->regLog.push_back({true, reg, val});
        if (reg == kA825RegCpApertureCntlHost) {
            m->curAperture = val;
        } else if (reg == kA825RegGmuHost2GmuIntrSet) {
            if (val == kA825BitOobGpuClear) {
                // Verify atomic oobHeld was already cleared BEFORE writing BIT(31)!
                m->oobClearedBeforeRegWrite = !m->atomicOobHeld;
                m->gxCollapsed = !m->nonIfpcActiveMode;
                m->oobAckPollCount = 0u;
                m->gxUpPollCount = 0u;
                m->lowestIdlePolls = 0u;
                m->cm3IdlePolls = 0u;
                m->rsccSleepPolls = 0u;
                if (m->loseIrqAndGbifOnCollapse) {
                    m->rbbmInt0Mask = 0u;
                    m->gbifScid0 = 0u;
                }
                m->opOrder.push_back(1u);
            } else if (val == kA825BitOobGpuSet) {
                m->oobAckPollCount = 0u;
                m->gxUpPollCount = 0u;
                m->opOrder.push_back(2u);
            }
        } else if (reg == kA825RegRbbmInt0Mask) {
            m->rbbmInt0Mask = val;
        } else if (reg == kA825RegRbbmIntClearCmd) {
            m->rbbmInt0Status &= ~val;
        } else if (reg == kA825RegGmuPwrColKeepalive) {
            m->gmuKeepalive = val;
        } else if (reg == kA825RegGmuPwrColPreemptKeepalive) {
            m->gmuPreemptKeepalive = val;
        } else if (reg == kA825RegGmuAoGpuCxBusyMask) {
            m->gmuAoBusyMask = val;
        } else if (reg == kA825RegGmuPwrCtrSelect0) {
            m->gmuPwrCtrSel0 = val;
        } else if (reg == kA825RegGmuPwrCtrSelect1) {
            m->gmuPwrCtrSel1 = val;
        } else if (reg == kA825RegGmuBootSlumberOption) {
            m->gmuPwrCtrEn = val;
        } else if (reg == kA825RegGmuCm3Sysreset) {
            m->cm3Sysreset = val;
        } else if (reg == kA825RegGbifHalt) {
            m->gbifHalt = val;
            if (!m->gbifHaltNever) {
                if ((val & 1u) != 0u) m->gbifHaltAck |= 1u;
                if ((val & 2u) != 0u) m->gbifHaltAck |= 2u;
            }
        } else if (reg == kA825RegGbifScid0) {
            m->gbifScid0 = val;
        } else if (reg == kA825RegGbifScid1) {
            m->gbifScid1 = val;
        } else if (reg == kA825RegGxClkctlGdscr) {
            m->gxClkctlGdscr = val;
            if ((val & 1u) == 0u) {
                m->gxClkctlCfgGdscr = (UINT32_C(1) << 16);
                m->gxCollapsed = false;
            } else {
                m->gxClkctlCfgGdscr = (UINT32_C(1) << 15);
                m->gxCollapsed = true;
            }
        }
    }

    static void sDelayUs(void *ctx, uint32_t us) {
        static_cast<MockGpuHw *>(ctx)->totalDelayUs += us;
    }

    static int sHfiVote(void *ctx, uint32_t opp, uint32_t bw, uint32_t *outFwErr) {
        auto *m = static_cast<MockGpuHw *>(ctx);
        m->voteLog.push_back({opp, bw});
        if (opp == 0u || bw == 0u) m->opOrder.push_back(3u);
        else m->opOrder.push_back(4u);
        if (m->rejectAllVotes) {
            if (outFwErr) *outFwErr = 0xdead0001u;
            return -5;
        }
        if (m->rejectOppZero && opp == 0u) {
            if (outFwErr) *outFwErr = 0x12u;
            return 0;
        }
        if (m->rejectBwZero && bw == 0u) {
            if (outFwErr) *outFwErr = 0x13u;
            return 0;
        }
        if (m->rejectRestoreOnce && opp > 0u && bw > 0u) {
            m->rejectRestoreOnce = false;
            if (outFwErr) *outFwErr = 0x14u;
            return -2;
        }
        if (outFwErr) *outFwErr = 0u;
        return 0;
    }

    static void sSetOobAtomic(void *ctx, bool held) {
        static_cast<MockGpuHw *>(ctx)->atomicOobHeld = held;
    }

    static int sHfiPrepSlumber(void *ctx, uint32_t bwIdx, uint32_t perfLvl, uint32_t *outFwErr) {
        auto *m = static_cast<MockGpuHw *>(ctx);
        m->prepSlumberLog.push_back({bwIdx, perfLvl});
        m->opOrder.push_back(5u);
        if (m->rejectPrepSlumber) {
            if (outFwErr) *outFwErr = 0x21u;
            return -5;
        }
        if (m->nonIfpcActiveMode) {
            // Exact gen80600_gmu.bin 0x125b0 -> 0x0c000(0): PREPARE_SLUMBER collapses GX & sets 0x1f7e9=0xf!
            m->postPrepSlumberGxOff = true;
            m->gxCollapsed = true;
            m->gxUpNever = true;
        }
        if (outFwErr) *outFwErr = 0u;
        return 0;
    }

    static bool sCxClksGdscOff(void *ctx, uint32_t *outCxGdsc, uint32_t *outHwCtrl) {
        auto *m = static_cast<MockGpuHw *>(ctx);
        m->cxClksOffCalls++;
        m->opOrder.push_back(6u);
        if (outCxGdsc) *outCxGdsc = m->cxGdscOffVal;
        if (outHwCtrl) *outHwCtrl = m->cxHwCtrlOffVal;
        return m->cxGdscOffSucceeds;
    }

    static void sCxCheckpoint(void *ctx, uint32_t step, uint32_t a, uint32_t b) {
        static_cast<MockGpuHw *>(ctx)->cpLog.push_back({step, a, b});
    }

    static int sWarmRebootGmu(void *ctx) {
        auto *m = static_cast<MockGpuHw *>(ctx);
        m->warmRebootCalls++;
        m->opOrder.push_back(7u);
        if (m->warmRebootFails) return -9;
        // Run real pure-logic RSCC wakeup sequence and confirm BOs/PTs/fences untouched!
        m->rsccWakeAckPolls = 0u;
        m->rsccSeqBusyPolls = 0u;
        auto curOps = m->ops();
        m->sawRsccWakeInReboot = tb376fcA825RsccWakeupSequence(&curOps);
        if (!m->sawRsccWakeInReboot) return -11;
        m->cm3Sysreset = 0u;
        if (m->failWarmOnLatchedGbif &&
            !tb376fcA825VerifyAndClearGbifHalt(&curOps, nullptr, nullptr)) {
            return -10;
        }
        m->gxCollapsed = false;
        m->postPrepSlumberGxOff = false;
        m->gxUpNever = false;
        m->lowestIdlePolls = 0u;
        m->cm3IdlePolls = 0u;
        m->rsccSleepPolls = 0u;
        return 0;
    }

    Tb376fcA825IfpcHwOps ops() {
        return {
            this, sReadReg, sWriteReg, sDelayUs, sHfiVote, sSetOobAtomic,
            sHfiPrepSlumber, sCxClksGdscOff, sWarmRebootGmu,
            enableCheckpoints ? sCxCheckpoint : nullptr
        };
    }
};

uint32_t rdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

void testBootArgResolver() {
    // Implicit tier behavior (no explicit tb376fc-gpu-ifpc)
    assert(tb376fcA825ResolveIfpcMode(false, 0u, 0u) == kA825IfpcModeOff);
    assert(tb376fcA825ResolveIfpcMode(false, 0u, 1u) == kA825IfpcModeOff);
    assert(tb376fcA825ResolveIfpcMode(false, 0u, 2u) == kA825IfpcModeSlumber);
    assert(tb376fcA825ResolveIfpcMode(false, 0u, 3u) == kA825IfpcModeSlumber);
    assert(tb376fcA825ResolveIfpcMode(false, 0u, 4u) == kA825IfpcModeSlumber);
    assert(tb376fcA825ResolveIfpcMode(false, 0u, 31u) == kA825IfpcModeSlumber);
    assert(tb376fcA825ResolveIfpcMode(false, 0u, 32u) == kA825IfpcModeSlumber);
    // Explicit kill-switch ALWAYS overrides tier!
    assert(tb376fcA825ResolveIfpcMode(true, 0u, 2u) == kA825IfpcModeOff);
    assert(tb376fcA825ResolveIfpcMode(true, 0u, 4u) == kA825IfpcModeOff);
    // Explicit mode 1, mode 2A, and strictly opt-in mode 2B (3)
    assert(tb376fcA825ResolveIfpcMode(true, 1u, 0u) == kA825IfpcModeGxOob);
    assert(tb376fcA825ResolveIfpcMode(true, 1u, 2u) == kA825IfpcModeGxOob);
    assert(tb376fcA825ResolveIfpcMode(true, 2u, 0u) == kA825IfpcModeSlumber);
    assert(tb376fcA825ResolveIfpcMode(true, 3u, 0u) == kA825IfpcModeCxSlumber);
    assert(tb376fcA825ResolveIfpcMode(true, 9u, 0u) == kA825IfpcModeCxSlumber);

    uint32_t w[4] = { 99u, 99u, 99u, 99u };
    tb376fcA825BuildIfpcFeatureCtrlWords(0u, w);
    assert(w[0] == 0u && w[1] == 9u && w[2] == 1u && w[3] == 0u);
    assert(kA825DefaultIfpcHyst == 0x1680u);
    tb376fcA825BuildIfpcFeatureCtrlWords(kA825DefaultIfpcHyst, w);
    assert(w[0] == 0u && w[1] == 9u && w[2] == 1u && w[3] == 0x1680u);

    // Standby classifier: panel=0 or s2=3 -> asleep; s2=4 (WAKING) -> immediately awake!
    assert(!tb376fcA825IsStandbyAsleep(1u, 0u));
    assert(tb376fcA825IsStandbyAsleep(0u, 0u));
    assert(tb376fcA825IsStandbyAsleep(1u, 3u));
    assert(tb376fcA825IsStandbyAsleep(0u, 3u));
    assert(!tb376fcA825IsStandbyAsleep(0u, 4u));
    assert(!tb376fcA825IsStandbyAsleep(1u, 4u));
}

void testPwrupReglist() {
    MockGpuHw hw;
    uint8_t smallBuf[512];
    assert(tb376fcA825BuildPwrupReglist(
        smallBuf, sizeof(smallBuf), MockGpuHw::sReadReg, MockGpuHw::sWriteReg, &hw, true, 0x02600000u) == 0u);

    uint8_t buf[kA825PwrupReglistCapBytes];
    for (size_t i = 0u; i < sizeof(buf); ++i) buf[i] = 0xAAu;
    const size_t n = tb376fcA825BuildPwrupReglist(
        buf, sizeof(buf), MockGpuHw::sReadReg, MockGpuHw::sWriteReg, &hw, true, 0x02600000u);
    assert(n == kA825PwrupReglistExpectedBytes);
    assert(n == 1512u && n <= kA825PwrupReglistCapBytes);
    // Lock header zeroed
    assert(rdLe32(buf + 0u) == 0u && rdLe32(buf + 4u) == 0u && rdLe32(buf + 8u) == 0u);
    // Counts: 81 IFPC, 22 dynamic, 56 ext
    assert(buf[12] == 81u);
    assert(buf[13] == 22u);
    const uint16_t extCnt = static_cast<uint16_t>(buf[14] | (static_cast<uint16_t>(buf[15]) << 8));
    assert(extCnt == 56u);
    // Verify aperture was restored to 0 after building
    assert(hw.curAperture == 0u);
    // Verify RB_GC_GMEM_PROTECT (0x08e09) in PIPE_BR (aperture 0x1000) got exact override 0x02600000
    bool foundGmem = false;
    const size_t extOff = 16u + (81u + 22u) * 8u;
    for (uint16_t i = 0u; i < extCnt; ++i) {
        const uint32_t ap = rdLe32(buf + extOff + i * 12u + 0u);
        const uint32_t reg = rdLe32(buf + extOff + i * 12u + 4u);
        const uint32_t val = rdLe32(buf + extOff + i * 12u + 8u);
        assert(ap != (3u << 12));  // LPAC pipe 3 MUST be skipped!
        if (ap == (1u << 12) && reg == kA825RegRbGcGmemProtect) {
            assert(val == 0x02600000u);
            foundGmem = true;
        }
    }
    assert(foundGmem);
}

void testBusyRejectionsAndMode0() {
    MockGpuHw hw;
    auto ops = hw.ops();

    // Direct predicate checks
    assert(!tb376fcA825IfpcCanReleaseOob(0u, true, 0u, 100u, 100u, 100u, false));
    assert(!tb376fcA825IfpcCanReleaseOob(1u, false, 0u, 100u, 100u, 100u, false));
    assert(!tb376fcA825IfpcCanReleaseOob(1u, true, 1u, 100u, 100u, 100u, false));   // activeSubmits > 0!
    assert(!tb376fcA825IfpcCanReleaseOob(2u, true, 5u, 100u, 100u, 100u, false));   // activeSubmits > 0!
    assert(!tb376fcA825IfpcCanReleaseOob(1u, true, 0u, 96u, 100u, 100u, false));    // rptr != wptr!
    assert(!tb376fcA825IfpcCanReleaseOob(1u, true, 0u, 100u, 96u, 100u, false));    // bvRptr != wptr!
    assert(!tb376fcA825IfpcCanReleaseOob(2u, true, 0u, 100u, 100u, 100u, true));    // recovering!
    assert(tb376fcA825IfpcCanReleaseOob(1u, true, 0u, 100u, 100u, 100u, false));
    assert(tb376fcA825IfpcCanReleaseOob(2u, true, 0u, 100u, 100u, 100u, false));

    // Mode 0 kill-switch: NEVER writes 0x1f994 or votes HFI
    Tb376fcA825IfpcState st0{};
    st0.mode = kA825IfpcModeOff;
    st0.oobHeld = 1u;
    assert(tb376fcA825IfpcTryEnterIdle(&st0, &ops, 0u, 10u, 10u, 10u, false, true, 5000u, 5u, 7u, 1u, 3u, nullptr, nullptr)
           == kA825IfpcIdleNoopDisabled);
    assert(st0.oobHeld == 1u && hw.regLog.empty() && hw.voteLog.empty());

    // Mode 2 activeSubmits > 0 MUST reject with ZERO 0x1f994 writes and ZERO HFI votes!
    Tb376fcA825IfpcState st2{};
    st2.mode = kA825IfpcModeSlumber;
    st2.oobHeld = 1u;
    assert(tb376fcA825IfpcTryEnterIdle(&st2, &ops, 1u, 10u, 10u, 10u, false, true, 5000u, 5u, 7u, 1u, 3u, nullptr, nullptr)
           == kA825IfpcIdleRejectActiveSubmits);
    assert(st2.oobHeld == 1u && st2.oobRejectBusyCount == 1u && hw.regLog.empty() && hw.voteLog.empty());

    // Ring rptr != wptr MUST reject!
    assert(tb376fcA825IfpcTryEnterIdle(&st2, &ops, 0u, 8u, 10u, 10u, false, true, 5000u, 5u, 7u, 1u, 3u, nullptr, nullptr)
           == kA825IfpcIdleRejectRingPending);
    assert(st2.oobHeld == 1u && st2.oobRejectBusyCount == 2u && hw.regLog.empty() && hw.voteLog.empty());

    // Ring bvRptr != wptr MUST reject!
    assert(tb376fcA825IfpcTryEnterIdle(&st2, &ops, 0u, 10u, 8u, 10u, false, true, 5000u, 5u, 7u, 1u, 3u, nullptr, nullptr)
           == kA825IfpcIdleRejectRingPending);
    assert(st2.oobHeld == 1u && st2.oobRejectBusyCount == 3u && hw.regLog.empty() && hw.voteLog.empty());

    // Recovering MUST reject!
    assert(tb376fcA825IfpcTryEnterIdle(&st2, &ops, 0u, 10u, 10u, 10u, true, true, 5000u, 5u, 7u, 1u, 3u, nullptr, nullptr)
           == kA825IfpcIdleRejectRecovering);
    assert(st2.oobHeld == 1u && st2.oobRejectBusyCount == 4u && hw.regLog.empty() && hw.voteLog.empty());

    // Grace period not met MUST hold off with zero writes!
    assert(tb376fcA825IfpcTryEnterIdle(&st2, &ops, 0u, 10u, 10u, 10u, false, true, 499u, 5u, 7u, 1u, 3u, nullptr, nullptr)
           == kA825IfpcIdleGracePending);
    assert(tb376fcA825IfpcTryEnterIdle(&st2, &ops, 0u, 10u, 10u, 10u, false, false, 1499u, 5u, 7u, 1u, 3u, nullptr, nullptr)
           == kA825IfpcIdleGracePending);
    assert(st2.oobHeld == 1u && hw.regLog.empty() && hw.voteLog.empty());
}

void testMode1GxIfpcAndOobReleaseWake() {
    MockGpuHw hw;
    hw.loseIrqAndGbifOnCollapse = true;
    hw.oobAckDelayPolls = 3u;
    hw.gxUpDelayPolls = 2u;
    auto ops = hw.ops();

    Tb376fcA825IfpcState st{};
    st.mode = kA825IfpcModeGxOob;
    st.oobHeld = 1u;

    // Enter idle while asleep (500 ms grace): MUST release OOB_GPU via 0x1f994 BIT(31), ZERO HFI slumber votes!
    assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 64u, 64u, 64u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
           == kA825IfpcIdleEnteredOobRelease);
    assert(st.oobHeld == 0u && !hw.atomicOobHeld && hw.oobClearedBeforeRegWrite);
    assert(st.slumberActive == 0u && st.oobReleaseCount == 1u);
    assert(hw.voteLog.empty());
    assert(hw.regLog.size() == 1u && hw.regLog[0].isWrite &&
           hw.regLog[0].reg == 0x1f994u && hw.regLog[0].val == (1u << 31));

    // Re-calling idle while sleeping is a clean no-op
    assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 64u, 64u, 64u, false, true, 2000u, 5u, 7u, 1u, 3u, nullptr, nullptr)
           == kA825IfpcIdleAlreadySleeping);
    assert(hw.regLog.size() == 1u);

    // Wake before MMIO/submit: 0x1f994 BIT(30) -> poll 0x1f992 BIT(31) -> clr 0x1f991 BIT(31) -> poll 0x1f7e8 -> restore IRQ+GBIF!
    hw.regLog.clear();
    assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == 0);
    assert(st.oobHeld == 1u && hw.atomicOobHeld && st.oobWakeCount == 1u);
    assert(st.oobWakeRestoredIrq == 1u && st.oobWakeRestoredGbif == 1u);
    assert(hw.rbbmInt0Mask == kA825BitRbbmCpCacheFlushTs);
    assert(hw.gbifScid0 == 0x02492500u && hw.gbifScid1 == 0x09249249u);
    assert(hw.regLog[0].isWrite && hw.regLog[0].reg == 0x1f994u && hw.regLog[0].val == (1u << 30));
    bool sawAckClr = false;
    for (const auto &e : hw.regLog) {
        if (e.isWrite && e.reg == 0x1f991u && e.val == (1u << 31)) sawAckClr = true;
    }
    assert(sawAckClr);

    // Second EnsureAwake is zero-MMIO fast path
    hw.regLog.clear();
    assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == 0);
    assert(hw.regLog.empty());
}

void testMode2SlumberWakeAndFallbacks() {
    // A. Mode 2A S2Idle: NEVER votes oppIdx=0 on msg_id=30! Votes (idleOppFloor=1, bwIdx=0) while OOB=1,
    //    BEFORE releasing OOB_GPU, with zero GMU reload and clean wake restore!
    {
        MockGpuHw hw;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeSlumber;
        st.oobHeld = 1u;
        uint32_t vOpp = 99u, vBw = 99u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 128u, 128u, 128u, false, true, 500u, 6u, 8u, 1u, 3u, &vOpp, &vBw)
               == kA825IfpcIdleEnteredSlumber);
        assert(st.oobHeld == 0u && st.slumberActive == 1u && st.cxCollapsed == 0u);
        assert(st.slumberOppZeroOk == 0u && st.slumberBwZeroOk == 1u);
        assert(st.slumberFallbackCount == 0u);
        assert(vOpp == 1u && vBw == 0u);
        assert(st.restoreOpp == 6u && st.restoreBw == 8u);
        assert(hw.voteLog.size() == 1u && hw.voteLog[0].opp == 1u && hw.voteLog[0].bw == 0u);
        assert(hw.prepSlumberLog.empty() && hw.cxClksOffCalls == 0u);
        // Exact order: HFI_SLUMBER (3) BEFORE OOB_CLEAR (1) so GMU HFI never fires with OOB_GPU=0!
        assert(hw.opOrder.size() == 2u && hw.opOrder[0] == 3u && hw.opOrder[1] == 1u);

        // Wake before next submit: MUST restore HFI (6,8) FIRST (4), THEN OOB_SET (2)! Zero warm reboot!
        hw.opOrder.clear();
        uint32_t rOpp = 0u, rBw = 0u;
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, &rOpp, &rBw) == 0);
        assert(st.oobHeld == 1u && st.slumberActive == 0u && st.slumberWakeCount == 1u);
        assert(hw.warmRebootCalls == 0u);
        assert(rOpp == 6u && rBw == 8u);
        assert(hw.opOrder.size() == 2u && hw.opOrder[0] == 4u && hw.opOrder[1] == 2u);
        assert(hw.voteLog.size() == 2u && hw.voteLog[1].opp == 6u && hw.voteLog[1].bw == 8u);
    }

    // B. Awake idle OOB release -> later S2Idle in Mode 2A MUST NOT send HFI while OOB_GPU=0!
    {
        MockGpuHw hw;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeSlumber;
        st.oobHeld = 1u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 32u, 32u, 32u, false, false, 1500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredOobRelease);
        assert(st.oobHeld == 0u && st.slumberActive == 0u && hw.voteLog.empty());
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 32u, 32u, 32u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleAlreadySleeping);
        assert(st.oobHeld == 0u && st.slumberActive == 0u && hw.voteLog.empty());
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, false, nullptr, nullptr) == 0);
        assert(st.oobHeld == 1u && st.slumberActive == 0u);
    }

    // C. Graceful fallback when GMU rejects bw=0 -> falls back to (1, 3) + OOB release; transient restore err recovers!
    {
        MockGpuHw hw;
        hw.rejectBwZero = true;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeSlumber;
        st.oobHeld = 1u;
        uint32_t vOpp = 99u, vBw = 99u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 6u, 8u, 1u, 3u, &vOpp, &vBw)
               == kA825IfpcIdleEnteredSlumber);
        assert(vOpp == 1u && vBw == 3u && st.slumberOppZeroOk == 0u && st.slumberBwZeroOk == 0u);
        assert(st.slumberFallbackCount == 1u && st.slumberBlocked == 0u && st.oobHeld == 0u);
        assert(hw.voteLog.size() == 2u && hw.voteLog[0].opp == 1u && hw.voteLog[0].bw == 0u &&
               hw.voteLog[1].opp == 1u && hw.voteLog[1].bw == 3u);
        hw.rejectRestoreOnce = true;
        uint32_t rOpp = 0u, rBw = 0u;
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, &rOpp, &rBw) == 0);
        assert(st.oobHeld == 1u && st.slumberActive == 0u && rOpp == 5u && rBw == 7u);
    }

    // D. All HFI votes rejected -> latches slumberBlocked=1 while still releasing OOB safely!
    {
        MockGpuHw hw;
        hw.rejectAllVotes = true;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeSlumber;
        st.oobHeld = 1u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredOobRelease);
        assert(st.oobHeld == 0u && st.slumberActive == 0u && st.slumberBlocked == 1u);
    }

    // E. OOB ACK timeout & GX power-up timeout MUST fail safely without setting oobHeld=1!
    {
        MockGpuHw hw;
        hw.oobAckNever = true;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeGxOob;
        st.oobHeld = 0u;
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == -9);
        assert(st.oobHeld == 0u && st.oobWakeFails == 1u);
        hw.oobAckNever = false;
        hw.gxCollapsed = true;
        hw.gxUpNever = true;
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == -9);
        assert(st.oobHeld == 0u && st.oobWakeFails == 2u);
    }

    // F. 100x Mode 2A sleep/wake/busy-reject soak
    {
        MockGpuHw hw;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeSlumber;
        st.oobHeld = 1u;
        for (uint32_t c = 0u; c < 100u; ++c) {
            assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 1u, c, c, c, false, true, 1000u, 5u, 7u, 1u, 3u, nullptr, nullptr)
                   == kA825IfpcIdleRejectActiveSubmits);
            assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, c, c, c, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
                   == kA825IfpcIdleEnteredSlumber);
            assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == 0);
        }
        for (const auto &v : hw.voteLog) {
            assert(v.opp >= 1u);  // Mode 2A MUST NEVER vote opp=0 on msg_id=30!
        }
        assert(st.oobRejectBusyCount == 100u);
        assert(st.oobReleaseCount == 100u && st.oobWakeCount == 100u);
        assert(st.slumberEnterCount == 100u && st.slumberWakeCount == 100u);
        assert(st.oobWakeFails == 0u && st.oobHeld == 1u && st.slumberActive == 0u);
    }
}

void testMode2BCxSlumberAndWarmReboot() {
    auto hasRegWrite = [](const std::vector<RegEvent> &log, uint32_t reg, uint32_t val) {
        for (const auto &e : log) {
            if (e.isWrite && e.reg == reg && e.val == val) return true;
        }
        return false;
    };
    auto hasAnyWriteTo = [](const std::vector<RegEvent> &log, uint32_t reg) {
        for (const auto &e : log) {
            if (e.isWrite && e.reg == reg) return true;
        }
        return false;
    };

    // 1. Strict fail-closed gating:
    //    Mode 2B NEVER releases OOB_GPU, masks RBBM IRQ, or arms GX IFPC while AWAKE (isAsleep==false),
    //    and NEVER collapses CX while busy, ring pending, or recovering!
    {
        MockGpuHw hw;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 1u, 10u, 10u, 10u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleRejectActiveSubmits);
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 8u, 10u, 10u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleRejectRingPending);
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 10u, 8u, 10u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleRejectRingPending);
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 10u, 10u, 10u, true, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleRejectRecovering);
        assert(st.cxCollapsed == 0u && hw.prepSlumberLog.empty() && hw.cxClksOffCalls == 0u);

        // Awake boot/UI idle (screen ON, even idleMs >= 1500/5000): MUST hold OOB_GPU=1 with ZERO MMIO!
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 10u, 10u, 10u, false, false, 1500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleGracePending);
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 10u, 10u, 10u, false, false, 5000u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleGracePending);
        assert(st.oobHeld == 1u && hw.atomicOobHeld && st.oobReleaseCount == 0u);
        assert(hw.rbbmInt0Mask == kA825BitRbbmCpCacheFlushTs && hw.gmuAoBusyMask == 0u);
        assert(hw.regLog.empty() && hw.prepSlumberLog.empty() && hw.cxClksOffCalls == 0u);

        // Panel turns off (S2Idle, idleMs >= 500): enters full Mode 2B CX Slumber cleanly!
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 10u, 10u, 10u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredCxSlumber);
        assert(st.cxCollapsed == 1u && st.slumberActive == 1u && st.cxGdscOffConfirmed == 1u);
        assert(st.oobReleaseCount == 1u);
        assert(st.cxEnterCount == 1u && hw.cxClksOffCalls == 1u);
    }

    // 2. Full stock msm_kgsl.ko Steps 1..8 sequence trace + Warm Reboot + BO/PT/Fence preservation!
    {
        MockGpuHw hw;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 64u, 64u, 64u, false, true, 500u, 7u, 9u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredCxSlumber);
        assert(st.oobHeld == 0u && st.cxCollapsed == 1u && st.slumberActive == 1u);
        assert(st.cxGdscOffConfirmed == 1u && st.cxLastFailStep == 0u && st.savedGmuLogStream == 0x12345678u);
        assert(st.cxFailA == 0u && st.cxFailB == 0u && st.cxFailC == 0u && st.cxFailD == 0u);
        // Verify Step 1 S2Idle-only gen8_start GMU CX/AO IFPC regs + RBBM mask/clear + keepalive clear!
        assert(hasRegWrite(hw.regLog, kA825RegGmuPwrCtrSelect1, 0x4u));
        assert(hasRegWrite(hw.regLog, kA825RegGmuAoGpuCxBusyMask, UINT32_C(0xff000000)));
        assert(hasRegWrite(hw.regLog, kA825RegGmuPwrCtrSelect0, UINT32_C(0x19171320)));
        assert(hasRegWrite(hw.regLog, kA825RegGmuBootSlumberOption, 1u));
        // NEVER write unauthorized GMU AO CGC regs (0x23b09..0x23b0b) without GX HWCG!
        assert(!hasAnyWriteTo(hw.regLog, 0x23b09u));
        assert(!hasAnyWriteTo(hw.regLog, 0x23b0au));
        assert(!hasAnyWriteTo(hw.regLog, 0x23b0bu));
        assert(hw.rbbmInt0Mask == 0u && hw.rbbmInt0Status == 0u);
        assert(hw.gmuKeepalive == 0u && hw.gmuPreemptKeepalive == 0u);
        assert(hasRegWrite(hw.regLog, kA825RegRbbmInt0Mask, 0u));
        assert(hasRegWrite(hw.regLog, kA825RegRbbmIntClearCmd, 0xffffffffu));
        assert(hasRegWrite(hw.regLog, kA825RegGmuPwrColKeepalive, 0u));
        assert(hasRegWrite(hw.regLog, kA825RegGmuPwrColPreemptKeepalive, 0u));
        // Exact order: OOB_CLEAR (1) -> PREP_SLUMBER (5) -> CX_OFF (6)
        assert(hw.opOrder.size() == 3u && hw.opOrder[0] == 1u && hw.opOrder[1] == 5u && hw.opOrder[2] == 6u);
        assert(hw.prepSlumberLog.size() == 1u &&
               hw.prepSlumberLog[0].bwIdx == kA825PrepSlumberBwAbDisabled + 1u &&
               hw.prepSlumberLog[0].perfLvl == 1u);
        // Verify exact stock register writes in trace
        assert(hasRegWrite(hw.regLog, kA825RegGmuBootSlumberOption, 0u));
        assert(hasRegWrite(hw.regLog, kA825RegGmuAoFenceCtrl, 0u));
        assert(hasRegWrite(hw.regLog, kA825RegGmuRpmhCtrl, 1u));
        assert(hasRegWrite(hw.regLog, kA825RegGmuCm3Sysreset, 1u));
        assert(hasRegWrite(hw.regLog, kA825RegGmuRsccControlReq, 1u));
        assert(hasRegWrite(hw.regLog, kA825RegGmuRsccControlReq, 0u));
        // Iter 3: Clean CX Slumber (GX off + CM3 in SYSRESET + RSCC asleep + GBIF ack==0)
        // MUST skip gen8_halt_gbif so GBIF_HALT_ACK=0x3 is NOT latched across RETAIN_FF_ENABLE!
        assert(!hasRegWrite(hw.regLog, kA825RegGbifHalt, 1u));
        assert(!hasRegWrite(hw.regLog, kA825RegGbifHalt, 2u));
        assert(hw.gbifHaltAck == 0u);
        assert(hasRegWrite(hw.regLog, kA825RegGmu2HostIntrMask, 0xffffffffu));
        assert(hasRegWrite(hw.regLog, kA825RegGmuAoIntrMask, 0xffffffffu));

        // Re-calling idle while CX collapsed is zero-MMIO no-op
        const size_t logSz = hw.regLog.size();
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 64u, 64u, 64u, false, true, 5000u, 7u, 9u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleAlreadySleeping);
        assert(hw.regLog.size() == logSz);

        // Wake runs warmRebootGmu + RSCC wakeup sequence and preserves BOs, PTs, and fences!
        hw.regLog.clear();
        uint32_t rOpp = 0u, rBw = 0u;
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, &rOpp, &rBw) == 0);
        assert(st.cxCollapsed == 0u && st.slumberActive == 0u && st.oobHeld == 1u && hw.atomicOobHeld);
        assert(st.cxWakeCount == 1u && st.slumberWakeCount == 1u && st.oobWakeCount == 1u);
        assert(rOpp == 7u && rBw == 9u);
        assert(hw.warmRebootCalls == 1u && hw.sawRsccWakeInReboot);
        assert(hasRegWrite(hw.regLog, kA825RegGmuRsccControlReq, 2u));
        assert(hasRegWrite(hw.regLog, kA825RegGmuRsccControlReq, 0u));
        assert(hw.liveBoCount == 17u && hw.liveGfxL0 == 1u && hw.liveGmuL0 == 0u && hw.liveNextFence == 42u);
    }

    // 3. Pre-slumber timeout (Step 2 lowest_idle or Step 3 TCSM): safe abort WITHOUT CX kill,
    //    captures exact cxFailA..D BEFORE latching keepalive=1 + busyMask=0 safety guard,
    //    2x latches slumberBlocked=1, wake restores RBBM IRQ + clears keepalive, and subsequent
    //    S2Idle when slumberBlocked=1 NEVER falls through to unguarded OOB_GPU_CLEAR!
    {
        MockGpuHw hw;
        hw.lowestIdleNever = true;
        hw.gmuBusyDiagVal = 0x00800001u;
        hw.gmuIfpcHystVal = 0x80001680u;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredOobRelease);
        assert(st.cxCollapsed == 0u && st.cxLastFailStep == 2u && st.cxConsecFails == 1u && st.slumberBlocked == 0u);
        assert(st.cxFailA == 2u && st.cxFailB == 0u && st.cxFailC == 0x00800001u && st.cxFailD == 0x80001680u);
        assert(hw.gmuKeepalive == 1u && hw.gmuAoBusyMask == 0u);  // Safety latch armed on Step 2 abort!
        assert(hw.prepSlumberLog.empty() && hw.cxClksOffCalls == 0u);
        // Second failure (Step 3 TCSM timeout on slot 4 with raw 0x2200) latches slumberBlocked=1 cleanly!
        hw.lowestIdleNever = false;
        hw.tcsmNeverReady = true;
        hw.tcsmFailSlot = 4u;
        hw.tcsmFailVal = 0x00002200u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredOobRelease);
        assert(st.cxCollapsed == 0u && st.cxLastFailStep == 3u && st.cxConsecFails == 2u && st.slumberBlocked == 1u);
        assert(st.cxFailA == 4u && st.cxFailB == 0x00002200u && st.cxFailC == 3u && st.cxFailD == 3u);
        assert(hw.gmuKeepalive == 1u && hw.gmuAoBusyMask == 0u);  // Safety latch armed on Step 3 abort!

        // Wake after Step 2/3 fail-closed restores OOB_GPU=1, RBBM IRQ BIT(20), and clears keepalive/busyMask!
        hw.gxUpNever = false;
        hw.regLog.clear();
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == 0);
        assert(st.oobHeld == 1u && hw.atomicOobHeld && st.oobWakeRestoredIrq == 1u);
        assert(hw.rbbmInt0Mask == kA825BitRbbmCpCacheFlushTs);
        assert(hw.gmuKeepalive == 0u && hw.gmuAoBusyMask == 0u);

        // Next S2Idle with slumberBlocked=1 MUST NOT fall through to unguarded OOB_GPU_CLEAR!
        hw.regLog.clear();
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleAlreadySleeping);
        assert(st.oobHeld == 1u && hw.regLog.empty());
    }

    // 4. Post-PREPARE_SLUMBER failures (Steps 4, 5, 6, 7): run stock gen8_gmu_suspend forced-off
    //    fallback (0x23b14=7), capture exact cxFailA..D, latch slumberBlocked=1, and wake STILL recovers cleanly!
    {
        MockGpuHw hw;
        hw.rejectPrepSlumber = true;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredCxSuspendFallback);
        assert(st.cxLastFailStep == 4u && st.cxFailA == static_cast<uint32_t>(-5) && st.cxFailB == 0x21u);
        assert(st.cxCollapsed == 1u && st.slumberBlocked == 1u);
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == 0);
    }
    {
        MockGpuHw hw;
        hw.cm3IdleNever = true;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredCxSuspendFallback);
        assert(st.cxCollapsed == 1u && st.slumberActive == 1u && st.slumberBlocked == 1u);
        assert(st.cxLastFailStep == 5u && st.cxFailA == kA825BitGmuCm3Busy && st.cxSuspendFallbackCount == 1u && hw.cxClksOffCalls == 1u);
        assert(hasRegWrite(hw.regLog, kA825RegGmuAoSuspendCtrl, 7u));
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == 0);
        assert(st.cxCollapsed == 0u && st.oobHeld == 1u && st.cxWakeCount == 1u);
    }
    {
        MockGpuHw hw;
        hw.rsccSleepNever = true;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredCxSuspendFallback);
        assert(st.cxLastFailStep == 6u && (st.cxFailA & kA825BitRsccSleepDone) == 0u);
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == 0);
    }
    {
        MockGpuHw hw;
        hw.gxStuckOnAtStep7 = true;
        hw.gbifHaltNever = true;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredCxSuspendFallback);
        assert(st.cxLastFailStep == 7u && st.cxFailA == 0u);
        assert(hasRegWrite(hw.regLog, kA825RegGbifHalt, 1u));
        assert(hasRegWrite(hw.regLog, kA825RegGbifHalt, 2u));
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == 0);
    }

    // 5. Warm reboot failure fails safely without falsely setting oobHeld=1!
    {
        MockGpuHw hw;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredCxSlumber);
        hw.warmRebootFails = true;
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == -9);
        assert(st.cxCollapsed == 1u && st.oobHeld == 0u && st.oobWakeFails == 1u && st.slumberBlocked == 1u);
        assert(st.cxLastFailStep == 9u && st.cxFailA == static_cast<uint32_t>(-9));
    }

    // 6. 50x Mode 2B CX Slumber / Warm-Reboot soak!
    {
        MockGpuHw hw;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        for (uint32_t c = 0u; c < 50u; ++c) {
            assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 1u, c, c, c, false, true, 1000u, 5u, 7u, 1u, 3u, nullptr, nullptr)
                   == kA825IfpcIdleRejectActiveSubmits);
            assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, c, c, c, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
                   == kA825IfpcIdleEnteredCxSlumber);
            assert(st.cxCollapsed == 1u);
            assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == 0);
            assert(st.cxCollapsed == 0u && st.oobHeld == 1u);
        }
        assert(st.cxEnterCount == 50u && st.cxWakeCount == 50u && st.oobWakeFails == 0u);
        assert(hw.cxClksOffCalls == 50u && hw.warmRebootCalls == 50u);
    }
}

void testWcSafeMemHelpers() {
    alignas(16) uint8_t buf[64];
    for (size_t i = 0u; i < sizeof(buf); ++i) buf[i] = static_cast<uint8_t>(i + 1u);
    tb376fcA825ZeroBytes(buf + 3u, 37u);
    assert(buf[2] == 3u && buf[40] == 41u);
    for (size_t i = 3u; i < 40u; ++i) assert(buf[i] == 0u);

    uint8_t src[33];
    for (size_t i = 0u; i < sizeof(src); ++i) src[i] = static_cast<uint8_t>(0xA0u + i);
    tb376fcA825CopyBytes(buf + 5u, src, sizeof(src));
    for (size_t i = 0u; i < sizeof(src); ++i) assert(buf[5u + i] == src[i]);

    // Overlapping forward move (dst > src)
    tb376fcA825MoveBytes(buf + 9u, buf + 5u, 20u);
    for (size_t i = 0u; i < 20u; ++i) assert(buf[9u + i] == src[i]);
}

void testStandbyPollCoalescingHelpers() {
    // Standby poll coalescing: autoloopControl sleeps 5000 ms whenever asleep (even with loop-timeout>0),
    // and stays 1000 ms unchanged while awake!
    assert(tb376fcA825AutoloopSleepMs(0u, true) == 5000u);
    assert(tb376fcA825AutoloopSleepMs(0u, false) == 1000u);
    assert(tb376fcA825AutoloopSleepMs(120u, true) == 5000u);
    assert(tb376fcA825AutoloopSleepMs(120u, false) == 1000u);
    assert(tb376fcA825AutoloopSleepMs(240u, true) == 5000u);
    assert(tb376fcA825AutoloopSleepMs(240u, false) == 1000u);

    // Bounded loop-timeout helper: preserves 5000 ms asleep / 1000 ms awake cadence,
    // clamps cleanly in the final window before timeoutSec * 1000 ms, and returns 0 once hit.
    assert(tb376fcA825AutoloopBoundedSleepMs(0u, 999999u, true) == 5000u);
    assert(tb376fcA825AutoloopBoundedSleepMs(0u, 999999u, false) == 1000u);
    assert(tb376fcA825AutoloopBoundedSleepMs(240u, 0u, true) == 5000u);
    assert(tb376fcA825AutoloopBoundedSleepMs(240u, 235000u, true) == 5000u);
    assert(tb376fcA825AutoloopBoundedSleepMs(240u, 237500u, true) == 2500u);
    assert(tb376fcA825AutoloopBoundedSleepMs(240u, 239400u, false) == 600u);
    assert(tb376fcA825AutoloopBoundedSleepMs(240u, 240000u, true) == 0u);
    assert(tb376fcA825AutoloopBoundedSleepMs(240u, 250000u, false) == 0u);

    // a825DcvsEntry: 8 ms active/heavy, 20 ms awake idle, 100 ms sleep grace, 2000 ms parked
    assert(tb376fcA825DcvsSleepMs(false, kA825IfpcModeGxOob, true, false, true, 0u) == 8u);
    assert(tb376fcA825DcvsSleepMs(false, kA825IfpcModeGxOob, true, false, false, 50u) == 8u);
    assert(tb376fcA825DcvsSleepMs(false, kA825IfpcModeGxOob, true, false, false, 0u) == 20u);
    assert(tb376fcA825DcvsSleepMs(true, kA825IfpcModeOff, true, false, false, 0u) == 20u);
    assert(tb376fcA825DcvsSleepMs(true, kA825IfpcModeGxOob, true, false, false, 0u) == 100u);
    assert(tb376fcA825DcvsSleepMs(true, kA825IfpcModeGxOob, false, false, false, 0u) == 2000u);
    assert(tb376fcA825DcvsSleepMs(true, kA825IfpcModeSlumber, false, false, false, 0u) == 100u);
    assert(tb376fcA825DcvsSleepMs(true, kA825IfpcModeSlumber, false, true, false, 0u) == 2000u);
    assert(tb376fcA825DcvsSleepMs(true, kA825IfpcModeSlumber, false, true, true, 0u) == 8u);
    assert(tb376fcA825DcvsSleepMs(true, kA825IfpcModeCxSlumber, false, false, false, 0u) == 100u);
    assert(tb376fcA825DcvsSleepMs(true, kA825IfpcModeCxSlumber, false, true, false, 0u) == 2000u);
    assert(tb376fcA825DcvsSleepMs(true, kA825IfpcModeCxSlumber, false, true, true, 0u) == 8u);

    // addonWatchEntry: muted while panel off or S2Idle quiesced; active when awake/waking
    assert(tb376fcA825ShouldLogWatch(1u, 0u));
    assert(tb376fcA825ShouldLogWatch(0u, 4u));
    assert(!tb376fcA825ShouldLogWatch(0u, 0u));
    assert(!tb376fcA825ShouldLogWatch(0u, 3u));
    assert(!tb376fcA825ShouldLogWatch(1u, 3u));
}

void testMode2BStockPreIfpcHelpers() {
    static_assert(sizeof(Tb376fcA825IfpcState) <= 128u, "IFPC state compact budget");

    // 1. Stock BCL HFI FEATURE_CTRL (msg 11, feature 11, enable 1, data=1) & PREPARE_SLUMBER AB=disabled bw
    uint32_t bclW[4] = { 99u, 99u, 99u, 99u };
    tb376fcA825BuildBclFeatureCtrlWords(kA825DefaultBclData, bclW);
    assert(bclW[0] == 0u && bclW[1] == 11u && bclW[2] == 1u && bclW[3] == 1u);
    assert(tb376fcA825EncodePrepareSlumberBw(0u) == UINT32_C(0xffff0000));
    assert(tb376fcA825EncodePrepareSlumberBw(1u) == UINT32_C(0xffff0001));
    assert(tb376fcA825EncodePrepareSlumberBw(0x123u) == UINT32_C(0xffff0023));

    // 2. Stock gen8_enable_ahb_timeout_detection: 0x27810..0x27814 = 0x1b13 (200 MHz hub_clk)
    {
        MockGpuHw hw;
        auto ops = hw.ops();
        tb376fcA825EnableAhbTimeoutDetection(&ops);
        assert(hw.regLog.size() == 5u);
        for (uint32_t i = 0u; i < 5u; ++i) {
            assert(hw.regLog[i].isWrite &&
                   hw.regLog[i].reg == kA825RegGmuAhbTimeoutBase + i &&
                   hw.regLog[i].val == kA825ValGmuAhbTimeout200Mhz);
        }
    }

    // 3. Stock gen8_start paired AO CGC (0x23b09..b) + GX HWCG (0x9a..9f): pass & timeout still clears 0x9a=0
    {
        MockGpuHw hw;
        auto ops = hw.ops();
        assert(tb376fcA825EnableGxHwcg(&ops));
        assert(hw.regLog.size() == 8u);
        assert(hw.regLog[0].isWrite && hw.regLog[0].reg == 0x23b09u && hw.regLog[0].val == 0x20000u);
        assert(hw.regLog[1].isWrite && hw.regLog[1].reg == 0x23b0au && hw.regLog[1].val == 0x10111u);
        assert(hw.regLog[2].isWrite && hw.regLog[2].reg == 0x23b0bu && hw.regLog[2].val == 0x5555u);
        assert(hw.regLog[3].isWrite && hw.regLog[3].reg == 0x0009au && hw.regLog[3].val == 1u);
        assert(hw.regLog[4].isWrite && hw.regLog[4].reg == 0x0009bu && hw.regLog[4].val == 1u);
        assert(hw.regLog[5].isWrite && hw.regLog[5].reg == 0x0009cu && hw.regLog[5].val == 1u);
        assert(!hw.regLog[6].isWrite && hw.regLog[6].reg == 0x0009fu);
        assert(hw.regLog[7].isWrite && hw.regLog[7].reg == 0x0009au && hw.regLog[7].val == 0u);

        hw.regLog.clear();
        hw.rbbmClkAck = false;
        assert(!tb376fcA825EnableGxHwcg(&ops));
        assert(hw.regLog.back().isWrite && hw.regLog.back().reg == 0x0009au && hw.regLog.back().val == 0u);
    }

    // 4. Stock gen8_gmu_suspend GX GDSC collapse: already-off no-op & stuck-on ON->OFF toggle
    {
        MockGpuHw hw;
        hw.gxCollapsed = true;
        hw.gxUpNever = true;
        auto ops = hw.ops();
        assert(tb376fcA825ForceGxGdscCollapse(&ops));
        for (const auto &e : hw.regLog) {
            assert(!e.isWrite);  // Already off -> zero writes to 0x1a009!
        }

        hw.regLog.clear();
        hw.gxCollapsed = false;
        hw.gxClkctlGdscr = 0x00110007u;  // stale wait + HW_CTRL + SW_OVERRIDE + SW_COLLAPSE
        assert(tb376fcA825ForceGxGdscCollapse(&ops));
        bool sawOn = false, sawOff = false;
        for (const auto &e : hw.regLog) {
            if (e.isWrite && e.reg == kA825RegGxClkctlGdscr) {
                if (e.val == kA825GxGdscWaitRetVal) sawOn = true;
                if (e.val == (kA825GxGdscWaitRetVal | 1u)) sawOff = true;
            }
        }
        assert(sawOn && sawOff && hw.gxCollapsed);
    }

    // 5. Mode 2B Step 1 with ScmBclOk writes 0x1fc41=0x2604 AND forced suspend calls GX GDSC before RSCC sleep!
    {
        MockGpuHw hw;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        st.mode2bFlags = kA825Mode2bFlagScmBclOk | kA825Mode2bFlagHfiBclOk |
                         kA825Mode2bFlagGxHwcgOk | kA825Mode2bFlagHubClkOk |
                         kA825Mode2bFlagPwrupPreMe;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 16u, 16u, 16u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredCxSlumber);
        bool sawBclSel1 = false;
        for (const auto &e : hw.regLog) {
            if (e.isWrite && e.reg == kA825RegGmuPwrCtrSelect1 && e.val == kA825ValGmuPwrCtrSelect1Bcl) {
                sawBclSel1 = true;
            }
        }
        assert(sawBclSel1);
        assert(hw.prepSlumberLog.size() == 1u && hw.prepSlumberLog[0].bwIdx == UINT32_C(0xffff0001));
    }
    {
        // Forced suspend path with GX stuck ON (simulate GX coming back ON before suspend fallback):
        MockGpuHw hw;
        hw.rejectPrepSlumber = true;
        auto ops = hw.ops();
        // Custom prepSlumber wrapper that marks GX stuck ON right when Step 4 rejects
        ops.hfiPrepareSlumber = [](void *ctx, uint32_t bw, uint32_t perf, uint32_t *outErr) -> int {
            auto *m = static_cast<MockGpuHw *>(ctx);
            m->lowestIdleNever = true;
            m->gxCollapsed = false;  // GX unexpectedly still ON when Step 4 fails
            return MockGpuHw::sHfiPrepSlumber(ctx, bw, perf, outErr);
        };
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        st.mode2bFlags = kA825Mode2bFlagScmBclOk;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredCxSuspendFallback);
        size_t gxOffIdx = 0u, rsccSleepIdx = 0u;
        for (size_t i = 0u; i < hw.regLog.size(); ++i) {
            if (hw.regLog[i].isWrite && hw.regLog[i].reg == kA825RegGxClkctlGdscr &&
                hw.regLog[i].val == (kA825GxGdscWaitRetVal | 1u)) {
                gxOffIdx = i + 1u;
            }
            if (hw.regLog[i].isWrite && hw.regLog[i].reg == kA825RegGmuRsccControlReq &&
                hw.regLog[i].val == 1u) {
                rsccSleepIdx = i + 1u;
            }
        }
        assert(gxOffIdx > 0u && rsccSleepIdx > gxOffIdx);  // GX GDSC collapsed BEFORE RSCC sleep!
    }
}

void testBoot02PoolScrubberPolicy() {
    static_assert(kA825ScrubPreUiReservePages == 16384u, "pre-UI reserve must be 64 MiB");
    static_assert(kA825ScrubBootUiReservePages == 131072u, "boot-UI reserve must be 512 MiB");
    static_assert(kA825ScrubSleepReservePages == 65536u, "S2Idle sleep reserve must be 256 MiB");
    static_assert(kA825ScrubSteadyReservePages == 98304u, "steady reserve must be 384 MiB");
    size_t reserve = 0u;
    bool allowCold = true;

    // Phase 0 (dyld[1] / cs_native4k / pre-UI, bootTurbo=1, agxOpened=0): 64 MiB reserve, NO cold DRAM saturation!
    assert(tb376fcA825ScrubberPolicy(true, true, false, false, UINT64_C(38000000000), &reserve, &allowCold));
    assert(reserve == kA825ScrubPreUiReservePages && reserve == 16384u && !allowCold);

    // Phase 1 (backboardd/cameracaptured/SpringBoard/PosterBoard launching, bootTurbo=1, agxOpened=1):
    //         512 MiB (131072 pages) reserve gated on agxClientOpened, NO cold DRAM saturation!
    assert(tb376fcA825ScrubberPolicy(true, true, true, false, UINT64_C(85000000000), &reserve, &allowCold));
    assert(reserve == kA825ScrubBootUiReservePages && reserve == 131072u && !allowCold);

    // Phase 2A (SpringBoard clamped bootTurbo=0): releases deferral -> 384 MiB reserve + lazy cold prezero!
    assert(!tb376fcA825ScrubberPolicy(true, false, true, false, UINT64_C(95000000000), &reserve, &allowCold));
    assert(reserve == kA825ScrubSteadyReservePages && reserve == 98304u && allowCold);

    // Phase 2B (120s Mach failsafe even if bootTurbo=1): releases deferral -> 384 MiB + cold prezero!
    assert(!tb376fcA825ScrubberPolicy(true, true, false, false, kA825ScrubBootDeferMaxNs, &reserve, &allowCold));
    assert(reserve == kA825ScrubSteadyReservePages && allowCold);

    // Phase 3 (S2Idle asleep): NEVER runs 125 Hz cold prezero in sleep and keeps 256 MiB sleep cap!
    assert(!tb376fcA825ScrubberPolicy(true, false, true, true, UINT64_C(200000000000), &reserve, &allowCold));
    assert(reserve == kA825ScrubSleepReservePages && reserve == 65536u && !allowCold);

    // Kill-switch (tb376fc-pool-defer=0): immediate 384 MiB + cold prezero
    assert(!tb376fcA825ScrubberPolicy(false, true, false, false, UINT64_C(38000000000), &reserve, &allowCold));
    assert(reserve == kA825ScrubSteadyReservePages && allowCold);
}

void testDispPacing01SmoothGovP14() {
    auto mkIn = [](uint64_t ms, bool touch, bool busy, uint32_t gpuUs, bool launch, int32_t cpuDc, int32_t gpuDc, int32_t pkgDc) {
        Tb376fcA825SmoothGovInput in{};
        in.nowNs = ms * UINT64_C(1000000);
        in.touchActive = touch;
        in.gpuBusy = busy;
        in.recentGpuUs = gpuUs;
        in.launchTurboActive = launch;
        in.tsensValid = true;
        in.tsensCpuDeciC = cpuDc;
        in.tsensGpuDeciC = gpuDc;
        in.tsensMaxDeciC = pkgDc;
        in.idleOppFloor = 1u;
        in.idleBwFloor = 3u;
        return in;
    };

    // 1. Normal SpringBoard/Files interactive temp (cpu=64C, gpu=62C, pk=66C):
    //    MUST NOT thermal-cap! Touch uses cool ActiveEff (t2); launchTurbo unlocks t3; >5400 us frame gets OPP 11!
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};
        auto in = mkIn(1000u, true, true, 7000u, false, 640, 620, 660);
        tb376fcA825EvalSmoothGovP14(&st, &in, 0u, 200u, &out);
        assert(!out.turboThermalBlocked && !out.thermalCapped && !out.gpuThermalCapped && !out.severeThermal);
        assert(out.cpuTier == 2u);  // Cool ActiveEff on touch (reserves t3 for launch/heavy burst!)
        assert(out.tgtOpp == 11u && out.tgtBw == 11u);  // Full OPP 11 at 62/66C!

        auto inLaunch = mkIn(1020u, true, true, 7000u, true, 640, 620, 660);
        tb376fcA825EvalSmoothGovP14(&st, &inLaunch, 0u, 200u, &out);
        assert(!out.turboThermalBlocked && out.cpuTier == 3u && out.tgtOpp == 11u && out.tgtBw == 11u);
    }

    // 2. 70 C pkg ceiling (post-boot): yields CPU t3 -> t2 while cool GPU (<69C GPU, <75C pkg) keeps full OPP 11!
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};
        auto in = mkIn(1000u, true, true, 7000u, true, 650, 660, 700);
        tb376fcA825EvalSmoothGovP14(&st, &in, 0u, 200u, &out);
        assert(out.turboThermalBlocked && !out.thermalCapped && !out.gpuThermalMid && !out.gpuThermalCapped && !out.severeThermal);
        assert(out.cpuTier == 2u);  // ActiveEff (NOT strangled to t1!)
        assert(out.tgtOpp == 11u && out.tgtBw == 11u);  // GPU decoupled from CPU-only 70 C pkg!

        // Hysteresis holds at 67 C, clears at cpu<=61 C && pkg<=65 C
        auto inHold = mkIn(1020u, true, true, 7000u, true, 630, 630, 670);
        tb376fcA825EvalSmoothGovP14(&st, &inHold, 0u, 200u, &out);
        assert(out.turboThermalBlocked);
        auto inClr = mkIn(1040u, true, true, 7000u, true, 610, 610, 650);
        tb376fcA825EvalSmoothGovP14(&st, &inClr, 0u, 200u, &out);
        assert(!out.turboThermalBlocked && out.cpuTier == 3u && out.tgtOpp == 11u);
    }

    // 3. 75 C CPU soft cap & decoupled multi-tier GPU thermal ladder (69/73/74.5/76/77.5 C GPU, 75/77 C pkg)
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};
        // CPU=75C, GPU=60C, pkg=74C: CPU caps t1, GPU stays full OPP 11!
        auto inCpuHotGpuCool = mkIn(1000u, true, true, 7000u, false, 750, 600, 740);
        tb376fcA825EvalSmoothGovP14(&st, &inCpuHotGpuCool, 0u, 200u, &out);
        assert(out.thermalCapped && !out.gpuThermalMid && !out.gpuThermalCapped && !out.severeThermal);
        assert(out.cpuTier == 1u && out.tgtOpp == 11u && out.tgtBw == 11u);

        // pkg=75C (or GPU=69C) -> OPP 10 (1100 MHz, BW 11)
        auto inPkg75 = mkIn(1020u, true, true, 7000u, false, 720, 690, 750);
        tb376fcA825EvalSmoothGovP14(&st, &inPkg75, 0u, 200u, &out);
        assert(out.tgtOpp == 10u && out.tgtBw == 11u);

        // pkg=77C (GPU=69C < 73C) -> OPP 8 (937 MHz, BW 11 on heavy frame)
        auto inPkg77 = mkIn(1040u, true, true, 7000u, false, 720, 690, 770);
        tb376fcA825EvalSmoothGovP14(&st, &inPkg77, 0u, 200u, &out);
        assert(!out.gpuThermalMid && !out.gpuThermalCapped && out.tgtOpp == 8u && out.tgtBw == 11u);

        // GPU=73C -> Tier 1 gpuThermalMid -> OPP 8 (937 MHz, BW 11), NOT OPP 5!
        auto inGpu73 = mkIn(1060u, true, true, 7000u, false, 690, 730, 730);
        tb376fcA825EvalSmoothGovP14(&st, &inGpu73, 0u, 200u, &out);
        assert(out.gpuThermalMid && !out.gpuThermalStep7 && !out.gpuThermalCapped && out.tgtOpp == 8u && out.tgtBw == 11u);

        // GPU=74.5C -> Tier 1b gpuThermalStep7 -> OPP 7 (873 MHz, vlvl 0x140, BW 11)
        auto inGpu745 = mkIn(1070u, true, true, 7000u, false, 690, 745, 745);
        tb376fcA825EvalSmoothGovP14(&st, &inGpu745, 0u, 200u, &out);
        assert(out.gpuThermalMid && out.gpuThermalStep7 && !out.gpuThermalCapped && out.tgtOpp == 7u && out.tgtBw == 11u);

        // GPU=76C -> Tier 2 gpuThermalCapped -> OPP 6 (763 MHz, vlvl 0x100, BW 11 on heavy frames!)
        auto inGpu76 = mkIn(1080u, true, true, 7000u, false, 690, 760, 760);
        tb376fcA825EvalSmoothGovP14(&st, &inGpu76, 0u, 200u, &out);
        assert(out.gpuThermalMid && out.gpuThermalStep7 && out.gpuThermalCapped && !out.gpuThermalStep5 &&
               out.tgtOpp == 6u && out.tgtBw == 11u);

        // GPU=77.5C -> Tier 2b gpuThermalStep5 -> OPP 5 (688 MHz, vlvl 0x0e0, pre-severe cushion!)
        auto inGpu775 = mkIn(1090u, true, true, 7000u, false, 690, 775, 775);
        tb376fcA825EvalSmoothGovP14(&st, &inGpu775, 0u, 200u, &out);
        assert(out.gpuThermalCapped && out.gpuThermalStep5 && !out.severeThermal &&
               out.tgtOpp == 5u && out.tgtBw == 11u);
    }

    // 4. 79 C hard severe thermal ceiling -> GPU <= OPP 3, CPU <= t1, clears <= 74 C
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};
        auto inSev = mkIn(1000u, true, true, 8000u, true, 750, 740, 790);
        tb376fcA825EvalSmoothGovP14(&st, &inSev, 0u, 200u, &out);
        assert(out.severeThermal && out.tgtOpp == 3u && out.tgtBw == 6u && out.cpuTier == 1u);

        auto inClr = mkIn(1020u, true, true, 5500u, false, 690, 690, 740);
        tb376fcA825EvalSmoothGovP14(&st, &inClr, 0u, 200u, &out);
        assert(!out.severeThermal && !out.thermalCapped && !out.gpuThermalMid && !out.gpuThermalCapped && out.tgtOpp == 10u);
    }

    // 5. S2Idle immediate park (s2State 2/3) & 250/500 ms idle ramp-down + coldBootFloor
    {
        Tb376fcA825SmoothGovState st{};
        st.curOpp = 8u;
        st.curBw = 9u;
        Tb376fcA825SmoothGovOutput out{};
        auto inSleep = mkIn(2000u, false, false, 0u, false, 500, 500, 500);
        tb376fcA825EvalSmoothGovP14(&st, &inSleep, 3u, 200u, &out);
        assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == 0u);

        // Idle ramp-down awake: coldBootFloor (flips < 60 && nowNs < 240s) holds CPU t2 while GPU drops to OPP 1
        Tb376fcA825SmoothGovState st2{};
        st2.curOpp = 5u;
        st2.curBw = 7u;
        st2.lastTickNs = UINT64_C(50000000000);
        auto inBootIdle = mkIn(50500u, false, false, 0u, false, 600, 550, 600);
        tb376fcA825EvalSmoothGovP14(&st2, &inBootIdle, 0u, 10u, &out);
        assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == 2u);
        // Post-boot idle (flips >= 60): CPU drops cleanly to t0 Idle
        auto inIdle = mkIn(51000u, false, false, 0u, false, 600, 550, 600);
        tb376fcA825EvalSmoothGovP14(&st2, &inIdle, 0u, 200u, &out);
        assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == 0u);
    }

    // 6. Phase 3: Compositor complexity pre-boost, 800ms heavyHoldMs across 250ms idle,
    //    unconditional >=500ms idle cool & immediate S2Idle park, plus hwctr multi-window carryover!
    {
        assert(!tb376fcA825IsHeavyCompSubmit(false, 32u, 65536ull));
        assert(!tb376fcA825IsHeavyCompSubmit(true, 3u, 4095ull));
        assert(tb376fcA825IsHeavyCompSubmit(true, 4u, 100ull));
        assert(tb376fcA825IsHeavyCompSubmit(true, 1u, 4096ull));

        // 6a. Cold start from OPP 1 (recentGpuUs==0) with heavyCompHint -> instant OPP 10 / BW 11, heavyHoldMs=550!
        Tb376fcA825SmoothGovState st{};
        st.curOpp = 1u;
        st.curBw = 3u;
        st.lastTickNs = UINT64_C(60000000000);
        Tb376fcA825SmoothGovOutput out{};
        auto inHint = mkIn(60020u, false, true, 0u, false, 600, 550, 600);
        inHint.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inHint, 0u, 200u, &out);
        assert(out.tgtOpp == 10u && out.tgtBw == 11u);
        assert(st.heavyHoldMs == kA825GovHeavyHoldMs && kA825GovHeavyHoldMs == 550u);

        // 6b. 300ms idle pause (250..499ms): preserves heavyHoldMs and holds OPP 8 / BW 9 (not OPP 3!)
        auto inPause300 = mkIn(60320u, false, false, 0u, false, 600, 550, 600);
        tb376fcA825EvalSmoothGovP14(&st, &inPause300, 0u, 200u, &out);
        assert(out.tgtOpp == 8u && out.tgtBw == 9u);
        assert(st.heavyHoldMs == 250u);

        // 6c. >=500ms idle pause: unconditionally zeroes heavyHoldMs & cools to OPP 1 / BW 3 (0 S2Idle regression!)
        auto inCool500 = mkIn(60540u, false, false, 0u, false, 600, 550, 600);
        tb376fcA825EvalSmoothGovP14(&st, &inCool500, 0u, 200u, &out);
        assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == 0u);
        assert(st.heavyHoldMs == 0u);

        // 6d. Already at OPP 11 + heavyCompHint -> refreshes heavyHoldMs=550 and holds OPP 11!
        st.curOpp = 11u;
        st.curBw = 11u;
        st.heavyHoldMs = 100u;
        auto inHold11 = mkIn(60560u, false, true, 1000u, false, 620, 600, 620);
        inHold11.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inHold11, 0u, 200u, &out);
        assert(out.tgtOpp == 11u && out.tgtBw == 11u && st.heavyHoldMs == 550u);

        // 6e. Thermal safety: heavyCompHint NEVER bypasses 77C OPP10 or 79C severe cap or S2Idle park!
        auto inPkg77Hint = mkIn(60580u, false, true, 0u, false, 720, 690, 770);
        inPkg77Hint.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inPkg77Hint, 0u, 200u, &out);
        assert(out.tgtOpp == 8u && out.tgtBw == 11u);

        auto inSev79Hint = mkIn(60600u, false, true, 0u, false, 750, 740, 790);
        inSev79Hint.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inSev79Hint, 0u, 200u, &out);
        assert(out.severeThermal && out.tgtOpp == 3u && out.tgtBw == 6u && out.cpuTier == 1u);

        auto inS2Hint = mkIn(60620u, false, true, 0u, false, 500, 500, 500);
        inS2Hint.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inS2Hint, 2u, 200u, &out);
        assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == 0u && st.heavyHoldMs == 0u);

        // 6f. hwctr multi-window carryover (psci4 #13 oob=0 + #14 oob=1 denominator fix)
        uint64_t carryAct = 0ull, outAct = 0ull;
        uint32_t carryBb = 0u, outBb = 0u;
        // Window #13: oobHeld==0 -> accumulate, do NOT consume/reset!
        tb376fcA825HwCtrAccumWindow(1500000ull, 209u, &carryAct, &carryBb);
        tb376fcA825HwCtrConsumeWindow(false, &carryAct, &carryBb, &outAct, &outBb);
        assert(carryAct == 1500000ull && carryBb == 209u);
        // Window #14: oobHeld==1 -> accumulate & consume combined 2884ms / 313 submits, then reset!
        tb376fcA825HwCtrAccumWindow(1384000ull, 104u, &carryAct, &carryBb);
        tb376fcA825HwCtrConsumeWindow(true, &carryAct, &carryBb, &outAct, &outBb);
        assert(outAct == 2884000ull && outBb == 313u);
        assert(carryAct == 0ull && carryBb == 0u);
    }

    // 7. B2 + Boot-only turboBlockPkg relaxation (700 -> 740 dC while bootTurboActive == 1 ONLY),
    //    reverting immediately to 700 dC the instant bootTurboActive == 0 (SpringBoard opens)!
    {
        static_assert(kA825ThmTurboBlockPkgDc == 700, "post-boot turboBlockPkg must be 700 dC");
        static_assert(kA825ThmTurboBlockPkgBootDc == 740, "boot-only turboBlockPkg must be 740 dC");
        static_assert(kA825ThmTurboBlockCpuDc == 660, "CPU turbo block must stay 660 dC");
        static_assert(kA825ThmCpuCapOnDc == 750, "CPU soft cap must be 750 dC");
        static_assert(kA825ThmCpuCapOffDc == 725, "CPU soft cap clear must be 725 dC");
        static_assert(kA825ThmCpuSevereOffDc == 765, "CPU severe clear must be 765 dC");
        static_assert(kA825ThmGpuMidOnDc == 730, "GPU Tier 1 (OPP 8) must engage at 730 dC");
        static_assert(kA825ThmGpuMidOffDc == 700, "GPU Tier 1 must clear at 700 dC");
        static_assert(kA825ThmGpuStep7OnDc == 745, "GPU Tier 1b (OPP 7) must engage at 745 dC");
        static_assert(kA825ThmGpuStep7OffDc == 720, "GPU Tier 1b must clear at 720 dC");
        static_assert(kA825ThmGpuCapOnDc == 760, "GPU Tier 2 (OPP 6) must engage at 760 dC");
        static_assert(kA825ThmGpuCapOffDc == 735, "GPU Tier 2 must clear at 735 dC");
        static_assert(kA825ThmGpuStep5OnDc == 775, "GPU Tier 2b (OPP 5) must engage at 775 dC");
        static_assert(kA825ThmGpuStep5OffDc == 750, "GPU Tier 2b must clear at 750 dC");
        static_assert(kA825ThmSevereOnDc == 790, "Severe cap must be 790 dC (balanced daily thermal envelope)");
        static_assert(kA825ThmSevereOffDc == 740, "Severe cap clear must be 740 dC");

        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};

        // 7a. Boot active (bootTurboActive=1, launchTurboActive=1), cpu=63C, gpu=72C, pkg=72C:
        //     MUST stay on t3 (turboThermalBlocked == false) instead of prematurely dropping to t2!
        auto inBoot72 = mkIn(45000u, false, true, 4000u, true, 630, 720, 720);
        inBoot72.bootTurboActive = true;
        tb376fcA825EvalSmoothGovP14(&st, &inBoot72, 0u, 10u, &out);
        assert(!out.turboThermalBlocked && !out.thermalCapped && !out.severeThermal);
        assert(out.cpuTier == 3u);

        // 7b. Boot active at 73.9 C pkg (cpu=65.9 C): still unblocked (t3)
        auto inBoot739 = mkIn(45020u, false, true, 4000u, true, 659, 739, 739);
        inBoot739.bootTurboActive = true;
        tb376fcA825EvalSmoothGovP14(&st, &inBoot739, 0u, 10u, &out);
        assert(!out.turboThermalBlocked && out.cpuTier == 3u);

        // 7c. Boot active at 74.0 C pkg (cpu=63.0 C): hits relaxed boot ceiling -> drops t3 -> t2!
        auto inBoot740 = mkIn(45040u, false, true, 4000u, true, 630, 735, 740);
        inBoot740.bootTurboActive = true;
        tb376fcA825EvalSmoothGovP14(&st, &inBoot740, 0u, 10u, &out);
        assert(out.turboThermalBlocked && out.cpuTier == 2u);

        // Hysteresis holds blocked at 67.0 C pkg, clears at cpu<=61C && pkg<=65C
        auto inBootHold = mkIn(45060u, false, true, 4000u, true, 630, 670, 670);
        inBootHold.bootTurboActive = true;
        tb376fcA825EvalSmoothGovP14(&st, &inBootHold, 0u, 10u, &out);
        assert(out.turboThermalBlocked && out.cpuTier == 2u);

        auto inBootClr = mkIn(45080u, false, true, 4000u, true, 610, 650, 650);
        inBootClr.bootTurboActive = true;
        tb376fcA825EvalSmoothGovP14(&st, &inBootClr, 0u, 10u, &out);
        assert(!out.turboThermalBlocked && out.cpuTier == 3u);

        // 7d. Instant bootTurboActive drops 1 -> 0 (SpringBoard opens):
        //     70.0 C pkg MUST immediately trip turboThermalBlocked -> t2!
        auto inBootWarm70 = mkIn(45100u, false, true, 4000u, true, 630, 690, 700);
        inBootWarm70.bootTurboActive = true;
        tb376fcA825EvalSmoothGovP14(&st, &inBootWarm70, 0u, 15u, &out);
        assert(!out.turboThermalBlocked && out.cpuTier == 3u);

        auto inPostSb70 = mkIn(45120u, false, true, 4000u, true, 630, 690, 700);
        inPostSb70.bootTurboActive = false;
        tb376fcA825EvalSmoothGovP14(&st, &inPostSb70, 0u, 20u, &out);
        assert(out.turboThermalBlocked && out.cpuTier == 2u);

        // 7e. Hard CPU/severe safety ceilings remain 100% active during bootTurboActive == 1!
        Tb376fcA825SmoothGovState stBootSafe{};
        auto inBootCpu66 = mkIn(46000u, false, true, 4000u, true, 660, 610, 660);
        inBootCpu66.bootTurboActive = true;
        tb376fcA825EvalSmoothGovP14(&stBootSafe, &inBootCpu66, 0u, 10u, &out);
        assert(out.turboThermalBlocked && !out.thermalCapped && out.cpuTier == 2u);

        auto inBootCpu75 = mkIn(46020u, false, true, 4000u, true, 750, 610, 750);
        inBootCpu75.bootTurboActive = true;
        tb376fcA825EvalSmoothGovP14(&stBootSafe, &inBootCpu75, 0u, 10u, &out);
        assert(out.thermalCapped && out.cpuTier == 1u);

        auto inBootSev79 = mkIn(46040u, false, true, 8000u, true, 710, 710, 790);
        inBootSev79.bootTurboActive = true;
        tb376fcA825EvalSmoothGovP14(&stBootSafe, &inBootSev79, 0u, 10u, &out);
        assert(out.severeThermal && out.cpuTier == 1u && out.tgtOpp == 3u && out.tgtBw == 6u);
    }

    // 8. Multi-Tier GPU+CPU Thermal Ladder (FaceTime steady-state, BCS->FT hysteresis, Tier 1/2/Severe, packed cap)
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};

        // 8a. Steady-state (cpu=72C, gpu=69C, pk=75C, heavy 50ms FT frame):
        //     CPU stays t2 (NOT t1!), GPU runs OPP 10 (1100 MHz, BW 11, NOT OPP 5/BW 7!).
        auto inFtSteady = mkIn(100000u, false, true, 50000u, false, 720, 690, 750);
        inFtSteady.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inFtSteady, 0u, 200u, &out);
        assert(!out.thermalCapped && !out.cpuSevereThermal && !out.gpuThermalMid && !out.gpuThermalCapped && !out.severeThermal);
        assert(out.cpuTier == 2u && out.tgtOpp == 10u && out.tgtBw == 11u);
        assert(tb376fcA825PackThermalCapState(out.thermalCapped, out.cpuSevereThermal, out.gpuThermalMid, out.gpuThermalCapped, out.severeThermal) == 0u);

        // 8b. Brief BCS GPU spike to 73.5 C -> latches Tier 1 (OPP 8 / 937 MHz, BW 11), NOT OPP 5!
        auto inBcsSpike = mkIn(100020u, false, true, 50000u, false, 720, 735, 750);
        inBcsSpike.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inBcsSpike, 0u, 200u, &out);
        assert(!out.thermalCapped && !out.cpuSevereThermal && out.gpuThermalMid && !out.gpuThermalCapped && !out.severeThermal);
        assert(out.cpuTier == 2u && out.tgtOpp == 8u && out.tgtBw == 11u);
        const uint32_t pkMid = tb376fcA825PackThermalCapState(out.thermalCapped, out.cpuSevereThermal, out.gpuThermalMid, out.gpuThermalCapped, out.severeThermal);
        assert((pkMid & 0xffu) == 1u && ((pkMid >> 8) & 0xffu) == 0u && ((pkMid >> 16) & 0xffu) == 1u);

        // Hysteresis holds Tier 1 at 71.0 C (> 70.0 C clear), then clears at 70.0 C -> back to OPP 10 / BW 11!
        auto inMidHold = mkIn(100040u, false, true, 50000u, false, 710, 710, 750);
        inMidHold.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inMidHold, 0u, 200u, &out);
        assert(out.gpuThermalMid && out.tgtOpp == 8u && out.tgtBw == 11u);

        auto inMidClr = mkIn(100060u, false, true, 50000u, false, 710, 700, 750);
        inMidClr.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inMidClr, 0u, 200u, &out);
        assert(!out.gpuThermalMid && !out.gpuThermalCapped && out.tgtOpp == 10u && out.tgtBw == 11u);

        // 8c. Sustained GPU heat 76.0 C -> latches Tier 2 (OPP 6 / 763 MHz; preserves BW 11 on heavy DRAM-bound frames!)
        auto inGpu76 = mkIn(100080u, false, true, 50000u, false, 745, 760, 765);
        inGpu76.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inGpu76, 0u, 200u, &out);
        assert(!out.thermalCapped && !out.cpuSevereThermal && out.gpuThermalMid && out.gpuThermalStep7 &&
               out.gpuThermalCapped && !out.gpuThermalStep5 && !out.severeThermal);
        assert(out.cpuTier == 2u && out.tgtOpp == 6u && out.tgtBw == 11u);
        const uint32_t pkT2 = tb376fcA825PackThermalCapState(
            out.thermalCapped, out.cpuSevereThermal, out.gpuThermalMid || out.gpuThermalStep7,
            out.gpuThermalCapped, out.severeThermal, out.gpuThermalCeilOpp);
        assert((pkT2 & 0xffu) == 1u && ((pkT2 >> 8) & 0xffu) == 0u && ((pkT2 >> 16) & 0xffu) == 2u &&
               tb376fcA825ThermalCapOppCeil(pkT2) == 6u);

        // Tier 2 holds OPP 6 at 74.0 C, clears at 73.5 C -> steps to Tier 1b (OPP 7 / BW 11),
        // then clears Tier 1b at 72.0 C -> steps to Tier 1 (OPP 8 / BW 11)!
        auto inT2Hold = mkIn(100100u, false, true, 50000u, false, 730, 740, 750);
        inT2Hold.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inT2Hold, 0u, 200u, &out);
        assert(out.gpuThermalCapped && out.tgtOpp == 6u && out.tgtBw == 11u);

        auto inT2StepUp7 = mkIn(100110u, false, true, 50000u, false, 730, 735, 750);
        inT2StepUp7.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inT2StepUp7, 0u, 200u, &out);
        assert(!out.gpuThermalCapped && out.gpuThermalStep7 && out.gpuThermalMid && out.tgtOpp == 7u && out.tgtBw == 11u);

        auto inT2StepUp = mkIn(100120u, false, true, 50000u, false, 730, 720, 750);
        inT2StepUp.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inT2StepUp, 0u, 200u, &out);
        assert(!out.gpuThermalCapped && !out.gpuThermalStep7 && out.gpuThermalMid && out.tgtOpp == 8u && out.tgtBw == 11u);

        // 8d. CPU 75.0 C -> trips t1 cap, holds at 73.0 C, clears at 72.5 C -> back to t2!
        auto inCpu75 = mkIn(100140u, false, true, 50000u, false, 750, 690, 750);
        tb376fcA825EvalSmoothGovP14(&st, &inCpu75, 0u, 200u, &out);
        assert(out.thermalCapped && !out.cpuSevereThermal && out.cpuTier == 1u && !out.gpuThermalMid && out.tgtOpp == 10u);
        const uint32_t pkCpu = tb376fcA825PackThermalCapState(out.thermalCapped, out.cpuSevereThermal, out.gpuThermalMid, out.gpuThermalCapped, out.severeThermal);
        assert((pkCpu & 0xffu) == 1u && ((pkCpu >> 8) & 0xffu) == 1u && ((pkCpu >> 16) & 0xffu) == 0u);

        auto inCpuHold = mkIn(100160u, false, true, 50000u, false, 730, 690, 730);
        tb376fcA825EvalSmoothGovP14(&st, &inCpuHold, 0u, 200u, &out);
        assert(out.thermalCapped && out.cpuTier == 1u);

        auto inCpuClr = mkIn(100180u, false, true, 50000u, false, 725, 690, 725);
        tb376fcA825EvalSmoothGovP14(&st, &inCpuClr, 0u, 200u, &out);
        assert(!out.thermalCapped && out.cpuTier == 2u);

        // 8e. Hard balanced thermal ceiling: GPU-only 79.0 C triggers gpuSevere (severeThermal) even if pkg==78C!
        auto inGpuSev = mkIn(100200u, true, true, 50000u, true, 700, 790, 780);
        inGpuSev.heavyCompHint = true;
        tb376fcA825EvalSmoothGovP14(&st, &inGpuSev, 0u, 200u, &out);
        assert(out.severeThermal && !out.cpuSevereThermal && out.tgtOpp == 3u && out.tgtBw == 6u && out.cpuTier == 1u);
        const uint32_t pkSev = tb376fcA825PackThermalCapState(out.thermalCapped, out.cpuSevereThermal, out.gpuThermalMid, out.gpuThermalCapped, out.severeThermal);
        assert((pkSev & 0xffu) == 2u && ((pkSev >> 8) & 0xffu) == 0u && ((pkSev >> 16) & 0xffu) == 3u);

        // gpuSevere holds while gpu=75 C (> 74 C), clears at gpu=74 C (even if cpu=75 C / pkg=75 C!)
        auto inSevHold = mkIn(100220u, false, true, 50000u, false, 690, 750, 740);
        tb376fcA825EvalSmoothGovP14(&st, &inSevHold, 0u, 200u, &out);
        assert(out.severeThermal && out.tgtOpp == 3u && out.tgtBw == 6u);

        auto inSevClr = mkIn(100240u, false, true, 50000u, false, 690, 740, 740);
        tb376fcA825EvalSmoothGovP14(&st, &inSevClr, 0u, 200u, &out);
        assert(!out.severeThermal && out.gpuThermalCapped && out.gpuThermalStep7 && out.gpuThermalMid &&
               out.tgtOpp == 6u && out.tgtBw == 11u);

        auto inCapClr = mkIn(100250u, false, true, 50000u, false, 690, 735, 735);
        tb376fcA825EvalSmoothGovP14(&st, &inCapClr, 0u, 200u, &out);
        assert(!out.severeThermal && !out.gpuThermalCapped && out.gpuThermalStep7 && out.gpuThermalMid &&
               out.tgtOpp == 7u && out.tgtBw == 11u);

        // 8f. Decoupled cpuSevere vs gpuSevere:
        //     - cpu=80 C, gpu=69 C, pkg=80 C -> cpuSevere ONLY: CPU hard-capped to t1, GPU stays OPP 8 (937 MHz, BW 11), NOT OPP 3!
        //     - Post-spike cpu=76 C, gpu=69 C, pkg=76 C -> cpuSevere holds until <=74 C, GPU stays OPP 8 / BW 11!
        //     - cpu=80 C, gpu=75 C, pkg=80 C -> cpuSevere + warm GPU (>=74 C) -> GPU steps to OPP 7 (873 MHz, BW 11) + CPU t1!
        //     - cpu=70 C, gpu=79 C, pkg=79 C -> gpuSevere -> GPU hard-capped to OPP 3 (510 MHz, BW 6) + CPU t1!
        {
            Tb376fcA825SmoothGovState st24{};
            Tb376fcA825SmoothGovOutput out24{};

            // CPU-only spike (cpu=80C, gpu=69C, pkg=80C)
            auto inCpu80Gpu69 = mkIn(200000u, false, true, 50000u, false, 800, 690, 800);
            inCpu80Gpu69.heavyCompHint = true;
            tb376fcA825EvalSmoothGovP14(&st24, &inCpu80Gpu69, 0u, 200u, &out24);
            assert(out24.cpuSevereThermal && !out24.severeThermal && out24.thermalCapped);
            assert(out24.cpuTier == 1u && out24.tgtOpp == 8u && out24.tgtBw == 11u);
            const uint32_t pkCpuSev = tb376fcA825PackThermalCapState(
                out24.thermalCapped, out24.cpuSevereThermal, out24.gpuThermalMid, out24.gpuThermalCapped, out24.severeThermal);
            assert((pkCpuSev & 0xffu) == 2u && ((pkCpuSev >> 8) & 0xffu) == 2u && ((pkCpuSev >> 16) & 0xffu) == 0u);

            // Hysteresis hold at cpu=77 C, gpu=69 C, pkg=77 C (still > 76.5 C clear) -> OPP 8 / BW 11, NOT OPP 3!
            auto inCpu77Hold = mkIn(200020u, false, true, 50000u, false, 770, 690, 770);
            inCpu77Hold.heavyCompHint = true;
            tb376fcA825EvalSmoothGovP14(&st24, &inCpu77Hold, 0u, 200u, &out24);
            assert(out24.cpuSevereThermal && !out24.severeThermal);
            assert(out24.cpuTier == 1u && out24.tgtOpp == 8u && out24.tgtBw == 11u);

            // cpu=80 C, gpu=75 C, pkg=80 C -> cpuSevere + gpuD >= 740 -> stair-steps GPU to OPP 7 (873 MHz, BW 11) + CPU t1!
            auto inCpu80Gpu75 = mkIn(200040u, false, true, 50000u, false, 800, 750, 800);
            inCpu80Gpu75.heavyCompHint = true;
            tb376fcA825EvalSmoothGovP14(&st24, &inCpu80Gpu75, 0u, 200u, &out24);
            assert(out24.cpuSevereThermal && !out24.severeThermal && out24.gpuThermalMid &&
                   out24.gpuThermalStep7 && !out24.gpuThermalCapped);
            assert(out24.cpuTier == 1u && out24.tgtOpp == 7u && out24.tgtBw == 11u);
            const uint32_t pkCpuSevWarm = tb376fcA825PackThermalCapState(
                out24.thermalCapped, out24.cpuSevereThermal, out24.gpuThermalMid || out24.gpuThermalStep7,
                out24.gpuThermalCapped, out24.severeThermal, out24.gpuThermalCeilOpp);
            assert((pkCpuSevWarm & 0xffu) == 2u && ((pkCpuSevWarm >> 8) & 0xffu) == 2u &&
                   ((pkCpuSevWarm >> 16) & 0xffu) == 1u && tb376fcA825ThermalCapOppCeil(pkCpuSevWarm) == 7u);

            // Clear cpuSevere at cpu=76.5 C (gpu=69 C -> clears gpuThermalMid & gpuThermalStep7 too -> OPP 10 / BW 11!)
            auto inCpu765Clr = mkIn(200060u, false, true, 50000u, false, 765, 690, 765);
            inCpu765Clr.heavyCompHint = true;
            tb376fcA825EvalSmoothGovP14(&st24, &inCpu765Clr, 0u, 200u, &out24);
            assert(!out24.cpuSevereThermal && !out24.severeThermal && out24.thermalCapped);
            assert(out24.cpuTier == 1u && out24.tgtOpp == 10u && out24.tgtBw == 11u);

            // gpu=79 C, cpu=70 C, pkg=79 C -> gpuSevere -> hard-caps GPU to OPP 3 / BW 6 + CPU t1!
            auto inGpu79Sev = mkIn(200080u, true, true, 50000u, true, 700, 790, 790);
            inGpu79Sev.heavyCompHint = true;
            tb376fcA825EvalSmoothGovP14(&st24, &inGpu79Sev, 0u, 200u, &out24);
            assert(out24.severeThermal && !out24.cpuSevereThermal && !out24.thermalCapped);
            assert(out24.cpuTier == 1u && out24.tgtOpp == 3u && out24.tgtBw == 6u);
            const uint32_t pkGpuSev = tb376fcA825PackThermalCapState(
                out24.thermalCapped, out24.cpuSevereThermal, out24.gpuThermalMid, out24.gpuThermalCapped, out24.severeThermal);
            assert((pkGpuSev & 0xffu) == 2u && ((pkGpuSev >> 8) & 0xffu) == 0u && ((pkGpuSev >> 16) & 0xffu) == 3u);

            // gpu cools to 73 C while cpu=75 C, pkg=75 C -> gpuSevere clears cleanly to OPP 7 (73 > 72 C step7 clear)!
            auto inGpu73ClrCpu75 = mkIn(200100u, false, true, 50000u, false, 750, 730, 750);
            inGpu73ClrCpu75.heavyCompHint = true;
            tb376fcA825EvalSmoothGovP14(&st24, &inGpu73ClrCpu75, 0u, 200u, &out24);
            assert(!out24.severeThermal && !out24.cpuSevereThermal && out24.thermalCapped &&
                   out24.gpuThermalMid && out24.gpuThermalStep7);
            assert(out24.cpuTier == 1u && out24.tgtOpp == 7u && out24.tgtBw == 11u);
        }
    }
}

void testMode2BNonIfpcCxSlumberAndCheckpoints() {
    // 1. Verify gpucc-tuna.ko / clk-qcom.ko PLL0 + GMU 500 MHz RCG constants
    assert(kA825GpuccPll0ModeOff == 0x90000u);
    assert(kA825GpuccPll0OpmodeOff == 0x90004u);
    assert(kA825GpuccPll0LValOff == 0x90010u);
    assert(kA825GpuccPll0AlphaOff == 0x90014u);
    assert(kA825GpuccPll0UserCtlOff == 0x90018u);
    assert(kA825GpuccPll0CfgCtlOff == 0x90020u);
    assert(kA825GpuccPll0TestCtlU2Off == 0x90038u);
    assert(kA825GpuccGmuClkSrcCmdOff == 0x99318u);
    assert(kA825GpuccGmuClkSrcCfgOff == 0x9931cu);
    assert(kA825GpuccGmuClkSrc500MhzCfg == 0x0200u);
    assert(kA825Mode2bFlagGmuClkOk == (1u << 5));

    // 2. Stock Non-IFPC CX Slumber (idle_level==0):
    //    0x1f7e9 stays 0 (GPU_HW_ACTIVE) & GX stays ON after OOB_GPU_CLEAR; Step 2 succeeds immediately,
    //    Step 4 HFI_H2F_MSG_PREPARE_SLUMBER collapses GX (0x1f7e9=0xf, 0x1f7e8=0x3), Steps 5..8 complete,
    //    cxGdsc/hwCtrl are captured safely, and checkpoints fire in exact order {10,11,2,3,4,5,6,7,8}!
    {
        MockGpuHw hw;
        hw.nonIfpcActiveMode = true;
        hw.enableCheckpoints = true;
        hw.cxGdscOffVal = 0x00228801u;
        hw.cxHwCtrlOffVal = 0x00000004u;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        st.mode2bFlags = kA825Mode2bFlagScmBclOk | kA825Mode2bFlagHfiBclOk |
                         kA825Mode2bFlagGxHwcgOk | kA825Mode2bFlagHubClkOk |
                         kA825Mode2bFlagPwrupPreMe | kA825Mode2bFlagGmuClkOk;
        uint32_t outCx = 0u, outHw = 0u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 32u, 32u, 32u, false, true, 500u, 5u, 7u, 1u, 3u,
                                          nullptr, nullptr, &outCx, &outHw)
               == kA825IfpcIdleEnteredCxSlumber);
        assert(st.cxCollapsed == 1u && st.cxGdscOffConfirmed == 1u && st.cxLastFailStep == 0u);
        assert(outCx == 0x00228801u && outHw == 0x00000004u);
        assert(hw.postPrepSlumberGxOff && hw.gxCollapsed);
        static const uint32_t kExpSteps[9] = { 10u, 11u, 2u, 3u, 4u, 5u, 6u, 7u, 8u };
        assert(hw.cpLog.size() == 9u);
        for (size_t i = 0u; i < 9u; ++i) {
            assert(hw.cpLog[i].step == kExpSteps[i]);
        }
        // Step 10/11/2: 0x1f7e9==0, 0x1f7e8==0 (NO autonomous IFPC collapse on OOB_GPU_CLEAR!)
        assert(hw.cpLog[0].a == 0u && hw.cpLog[0].b == 0u);
        assert(hw.cpLog[1].a == 0u && hw.cpLog[1].b == 0u);
        assert(hw.cpLog[2].a == 0u && hw.cpLog[2].b == 0u);
        // Step 4: pRc==0, b == (0xf << 16) | 0x3 (SLUMBER + GX OFF after PREPARE_SLUMBER!)
        assert(hw.cpLog[4].a == 0u && hw.cpLog[4].b == 0x000f0003u);
        // Step 8: captured cxGdsc / hwCtrl
        assert(hw.cpLog[8].a == 0x00228801u && hw.cpLog[8].b == 0x00000004u);

        // Warm wake succeeds cleanly and restores non-IFPC active state!
        assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == 0);
        assert(st.cxCollapsed == 0u && st.oobHeld == 1u && !hw.gxCollapsed && !hw.postPrepSlumberGxOff);
    }

    // 3. Modes 0, 1, and 2A MUST NEVER fire cxCheckpoint even if callback is non-null!
    for (uint32_t m : { kA825IfpcModeOff, kA825IfpcModeGxOob, kA825IfpcModeSlumber }) {
        MockGpuHw hw;
        hw.enableCheckpoints = true;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = m;
        st.oobHeld = 1u;
        (void)tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr);
        assert(hw.cpLog.empty());
    }
}

void testMode2BWarmWakeSecureExitAndAoFence() {
    // 1. tb376fcA825ClearAoFenceBeforeGx: clears latched AO 0x23b10 (FENCE=1 or DROP=2) to ALLOW_MODE (0)
    struct FenceMock {
        uint32_t fenceVal = 2u;
        std::vector<RegEvent> log;
        static uint32_t sRd(void *c, uint32_t reg) {
            auto *m = static_cast<FenceMock *>(c);
            m->log.push_back({false, reg, m->fenceVal});
            assert(reg == kA825RegGmuAoFenceCtrl);
            return m->fenceVal;
        }
        static void sWr(void *c, uint32_t reg, uint32_t val) {
            auto *m = static_cast<FenceMock *>(c);
            m->log.push_back({true, reg, val});
            assert(reg == kA825RegGmuAoFenceCtrl);
            m->fenceVal = val;
        }
    };
    for (uint32_t initFence : { 0u, 1u, 2u }) {
        FenceMock fm;
        fm.fenceVal = initFence;
        Tb376fcA825IfpcHwOps ops{};
        ops.ctx = &fm;
        ops.readReg = FenceMock::sRd;
        ops.writeReg = FenceMock::sWr;
        const uint32_t pre = tb376fcA825ClearAoFenceBeforeGx(&ops);
        assert(pre == initFence && fm.fenceVal == 0u);
        assert(fm.log.size() == 2u && !fm.log[0].isWrite && fm.log[1].isWrite && fm.log[1].val == 0u);
    }

    // 2. tb376fcA825WarmExitSecureMode:
    //    - NEVER touches AHB-secure 0x0F400 (RBBM_SECVID_TRUST_CNTL)!
    //    - Unconditionally encodes CP_SET_SECURE_MODE(0) = {0x70e60001, 0}
    //    - Flushes RB0 BEFORE writing CP_RB_WPTR (0x00807)
    //    - Waits until BOTH rptr==wptr AND (RBBM_STATUS bit 31 == 0) (never exits while busy!)
    struct SecMock {
        uint32_t rptr = 10u;
        uint32_t wptrWritten = 0u;
        uint32_t pollCount = 0u;
        uint32_t rptrReadyAt = 2u;
        uint32_t idleReadyAt = 5u;
        bool flushCalled = false;
        bool flushBeforeWptr = false;
        bool neverRptr = false;
        bool neverIdle = false;
        std::vector<RegEvent> log;

        static uint32_t sRd(void *c, uint32_t reg) {
            auto *m = static_cast<SecMock *>(c);
            assert(reg != 0x0F400u);  // HARD INVARIANT: NEVER read AHB-secure RBBM_SECVID_TRUST_CNTL!
            uint32_t v = 0u;
            if (reg == kA825RegCpRbRptr) {
                if (!m->neverRptr && m->pollCount >= m->rptrReadyAt) {
                    m->rptr = m->wptrWritten;
                }
                v = m->rptr;
            } else if (reg == kA825RegRbbmStatus) {
                const bool idle = !m->neverIdle && (m->pollCount >= m->idleReadyAt);
                v = idle ? 0x00000001u : UINT32_C(0x80000011);
                m->pollCount++;
            }
            m->log.push_back({false, reg, v});
            return v;
        }
        static void sWr(void *c, uint32_t reg, uint32_t val) {
            auto *m = static_cast<SecMock *>(c);
            assert(reg != 0x0F400u);
            if (reg == kA825RegCpRbWptr) {
                m->wptrWritten = val;
                m->flushBeforeWptr = m->flushCalled;
            }
            m->log.push_back({true, reg, val});
        }
        static void sFlush(void *c) {
            static_cast<SecMock *>(c)->flushCalled = true;
        }
        static void sDelay(void *, uint32_t) {}
    };

    // 2a. Normal warm wake (including busy hold AFTER rptr reaches wptr!):
    {
        SecMock sm;
        Tb376fcA825IfpcHwOps ops{};
        ops.ctx = &sm;
        ops.readReg = SecMock::sRd;
        ops.writeReg = SecMock::sWr;
        ops.delayUs = SecMock::sDelay;
        volatile uint32_t rb0[32] = {};
        uint32_t wptr = 10u;
        uint32_t outRptr = 0u, outRbbm = 0u;
        assert(tb376fcA825WarmExitSecureMode(&ops, rb0, 31u, &wptr, true, SecMock::sFlush, &outRptr, &outRbbm));
        assert(wptr == 12u && sm.wptrWritten == 12u);
        assert(rb0[10] == UINT32_C(0x70e60001) && rb0[11] == 0u);
        assert(sm.flushCalled && sm.flushBeforeWptr);
        assert(sm.pollCount == 6u);  // Did NOT exit at poll 2 when rptr==wptr but RBBM_STATUS bit 31 was still 1!
        assert(outRptr == 12u && (outRbbm & kA825BitRbbmStatusBusy) == 0u);
    }

    // 2b. Ring wrap-around across rbMask (wptr=31 -> wraps to 0 -> 1):
    {
        SecMock sm;
        sm.rptr = 31u;
        sm.rptrReadyAt = 0u;
        sm.idleReadyAt = 0u;
        Tb376fcA825IfpcHwOps ops{};
        ops.ctx = &sm;
        ops.readReg = SecMock::sRd;
        ops.writeReg = SecMock::sWr;
        volatile uint32_t rb0[32] = {};
        uint32_t wptr = 31u;
        assert(tb376fcA825WarmExitSecureMode(&ops, rb0, 31u, &wptr, true, SecMock::sFlush));
        assert(wptr == 1u && rb0[31] == UINT32_C(0x70e60001) && rb0[0] == 0u);
    }

    // 2c. Timeout when rptr stalls OR when rptr==wptr but RBBM_STATUS stays busy:
    {
        SecMock sm;
        sm.neverRptr = true;
        Tb376fcA825IfpcHwOps ops{};
        ops.ctx = &sm;
        ops.readReg = SecMock::sRd;
        ops.writeReg = SecMock::sWr;
        volatile uint32_t rb0[32] = {};
        uint32_t wptr = 10u;
        uint32_t outRptr = 99u, outRbbm = 0u;
        assert(!tb376fcA825WarmExitSecureMode(&ops, rb0, 31u, &wptr, true, SecMock::sFlush, &outRptr, &outRbbm));
        assert(outRptr == 10u && (outRbbm & kA825BitRbbmStatusBusy) == 0u);
    }
    {
        SecMock sm;
        sm.rptrReadyAt = 0u;
        sm.neverIdle = true;
        Tb376fcA825IfpcHwOps ops{};
        ops.ctx = &sm;
        ops.readReg = SecMock::sRd;
        ops.writeReg = SecMock::sWr;
        volatile uint32_t rb0[32] = {};
        uint32_t wptr = 10u;
        uint32_t outRptr = 0u, outRbbm = 0u;
        assert(!tb376fcA825WarmExitSecureMode(&ops, rb0, 31u, &wptr, true, SecMock::sFlush, &outRptr, &outRbbm));
        assert(outRptr == 12u && (outRbbm & kA825BitRbbmStatusBusy) != 0u);
    }

    // 2d. zapLoaded==false: clean no-op with zero ring/WPTR writes and zero 0x0F400 accesses:
    {
        SecMock sm;
        sm.idleReadyAt = 0u;
        Tb376fcA825IfpcHwOps ops{};
        ops.ctx = &sm;
        ops.readReg = SecMock::sRd;
        ops.writeReg = SecMock::sWr;
        volatile uint32_t rb0[32] = {};
        uint32_t wptr = 10u;
        assert(tb376fcA825WarmExitSecureMode(&ops, rb0, 31u, &wptr, false, SecMock::sFlush));
        assert(wptr == 10u && !sm.flushCalled && rb0[10] == 0u);
    }

    // 3. Mode 2B Slumber Enter Step 5 writes 0x23b10=0 AFTER CM3 idle poll (0x23b0c) succeeds!
    {
        MockGpuHw hw;
        hw.nonIfpcActiveMode = true;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u, nullptr, nullptr)
               == kA825IfpcIdleEnteredCxSlumber);
        size_t cm3IdleRdIdx = 0u, postIdleFenceWrIdx = 0u;
        for (size_t i = 0u; i < hw.regLog.size(); ++i) {
            if (!hw.regLog[i].isWrite && hw.regLog[i].reg == kA825RegGmuAoCm3Status) {
                cm3IdleRdIdx = i + 1u;
            }
            if (cm3IdleRdIdx > 0u && hw.regLog[i].isWrite &&
                hw.regLog[i].reg == kA825RegGmuAoFenceCtrl && hw.regLog[i].val == 0u) {
                postIdleFenceWrIdx = i + 1u;
            }
        }
        assert(cm3IdleRdIdx > 0u && postIdleFenceWrIdx > cm3IdleRdIdx);
    }
    // 4. Warm-wake SECVID_TSB AHB-secure gate & strict warm HFI bringup verification + diagnostic packing:
    {
        // Only skip 0x0f800..0x0f803 on warm CX wake AFTER ZAP auth (0x0f400==1)!
        assert(tb376fcA825ShouldWriteSecvidTsb(false, false));
        assert(tb376fcA825ShouldWriteSecvidTsb(false, true));
        assert(tb376fcA825ShouldWriteSecvidTsb(true, false));
        assert(!tb376fcA825ShouldWriteSecvidTsb(true, true));

        // Exact stock gen8_start (0x52604..0x52608): build pwrup_reglist ONCE on cold boot,
        // NEVER rebuild on warm CX wake once valid 1512 B buffer is populated!
        assert(tb376fcA825ShouldBuildPwrupReglist(false, false, 0u));
        assert(tb376fcA825ShouldBuildPwrupReglist(false, true, kA825PwrupReglistExpectedBytes));
        assert(tb376fcA825ShouldBuildPwrupReglist(true, false, 0u));
        assert(tb376fcA825ShouldBuildPwrupReglist(true, true, 0u));
        assert(!tb376fcA825ShouldBuildPwrupReglist(true, true, kA825PwrupReglistExpectedBytes));

        // Warm HFI bringup requires ALL 6 HFI/OOB steps + pwrClkPost[1:0]==0
        assert(tb376fcA825WarmHfiBringupOk(0, 0, 0, 0, true, 0, 0u));
        assert(tb376fcA825WarmHfiBringupOk(0, 0, 0, 0, true, 0, 0x100u));
        assert(!tb376fcA825WarmHfiBringupOk(-1, 0, 0, 0, true, 0, 0u));
        assert(!tb376fcA825WarmHfiBringupOk(0, -1, 0, 0, true, 0, 0u));
        assert(!tb376fcA825WarmHfiBringupOk(0, 0, -1, 0, true, 0, 0u));
        assert(!tb376fcA825WarmHfiBringupOk(0, 0, 0, -1, true, 0, 0u));
        assert(!tb376fcA825WarmHfiBringupOk(0, 0, 0, 0, false, 0, 0u));
        assert(!tb376fcA825WarmHfiBringupOk(0, 0, 0, 0, true, -2, 0u));
        assert(!tb376fcA825WarmHfiBringupOk(0, 0, 0, 0, true, 0, 0x3u));

        // Packed cx_st=930 word: healthy == 0x00010000
        assert(tb376fcA825PackWarmHfiDiag(0, 0, 0, 0, true, 0, 0u) == UINT32_C(0x00010000));
        assert(tb376fcA825PackWarmHfiDiag(0, 0, 0, 0, false, -1, 0x3u) == UINT32_C(0x03f00000));
    }

    // 5. GPU-WAKE-BOOST-01: 600 ms OPP10/BW11/turboTier burst on S2Idle wake, thermally bounded & cleared on re-sleep!
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};
        auto mkWake = [](uint64_t ms, bool wake, int32_t cpuDc, int32_t gpuDc, int32_t pkgDc) {
            Tb376fcA825SmoothGovInput in{};
            in.nowNs = ms * UINT64_C(1000000);
            in.wakingFromSleep = wake;
            in.tsensValid = true;
            in.tsensCpuDeciC = cpuDc;
            in.tsensGpuDeciC = gpuDc;
            in.tsensMaxDeciC = pkgDc;
            in.idleOppFloor = 1u;
            in.idleBwFloor = 3u;
            return in;
        };
        // Park in S2Idle sleep first
        auto inSlp = mkWake(1000u, false, 500, 500, 500);
        tb376fcA825EvalSmoothGovP14(&st, &inSlp, 3u, 200u, &out);
        assert(out.tgtOpp == 1u && out.tgtBw == 3u && st.wakeBoostMs == 0u);

        // S2Idle wake at cool temps (55 C) -> immediate OPP 10 / BW 11 / t3 for 600 ms!
        auto inWk = mkWake(1020u, true, 550, 550, 550);
        tb376fcA825EvalSmoothGovP14(&st, &inWk, 0u, 200u, &out);
        assert(out.tgtOpp == 10u && out.tgtBw == 11u && out.cpuTier == 3u);
        assert(st.wakeBoostMs == kA825GovWakeBoostMs);

        // Still boosted at +400 ms (remaining 200 ms)
        auto inMid = mkWake(1420u, false, 550, 550, 550);
        tb376fcA825EvalSmoothGovP14(&st, &inMid, 0u, 200u, &out);
        assert(out.tgtOpp == 10u && out.tgtBw == 11u && st.wakeBoostMs == 200u);

        // Expires cleanly after +200 ms (total 600 ms)
        auto inExp = mkWake(1620u, false, 550, 550, 550);
        tb376fcA825EvalSmoothGovP14(&st, &inExp, 0u, 200u, &out);
        assert(st.wakeBoostMs == 0u);
        auto inPost = mkWake(2140u, false, 550, 550, 550);
        tb376fcA825EvalSmoothGovP14(&st, &inPost, 0u, 200u, &out);
        assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == 0u);

        // Thermal envelope allows wake-boost OPP 10 at 75 C pkg (gpu<73C), strictly caps at 77 C pkg (-> OPP 8/BW 11) & 79 C severe (-> OPP 3, t1)
        auto inWarm75 = mkWake(2980u, true, 700, 700, 750);
        tb376fcA825EvalSmoothGovP14(&st, &inWarm75, 0u, 200u, &out);
        assert(out.tgtOpp == 10u && out.tgtBw == 11u);
        auto inHot = mkWake(3000u, true, 700, 700, 770);
        tb376fcA825EvalSmoothGovP14(&st, &inHot, 0u, 200u, &out);
        assert(out.tgtOpp == 8u && out.tgtBw == 11u);
        auto inSev = mkWake(3020u, true, 750, 740, 790);
        tb376fcA825EvalSmoothGovP14(&st, &inSev, 0u, 200u, &out);
        assert(out.severeThermal && out.tgtOpp == 3u && out.tgtBw == 6u && out.cpuTier == 1u);

        // Re-entering S2Idle immediately clears wakeBoostMs
        auto inReslp = mkWake(3040u, false, 550, 550, 550);
        tb376fcA825EvalSmoothGovP14(&st, &inReslp, 3u, 200u, &out);
        assert(st.wakeBoostMs == 0u && out.tgtOpp == 1u);
    }

    // 6. tb376fcA825VerifyAndClearGbifHalt (stock gen8_gmu_register_config BIT(3) + fail-closed guard):
    {
        struct GbifMock {
            uint32_t ackVal = 0u;
            uint32_t clearAfterPolls = 0u;
            uint32_t pollsAfterClr = 0u;
            bool sawClrBit3 = false;
            bool neverClears = false;
            std::vector<RegEvent> log;
            static uint32_t sRd(void *c, uint32_t reg) {
                auto *m = static_cast<GbifMock *>(c);
                assert(reg == kA825RegGbifHaltAck);
                if (m->sawClrBit3 && !m->neverClears) {
                    m->pollsAfterClr++;
                    if (m->pollsAfterClr >= m->clearAfterPolls) {
                        m->ackVal = 0u;
                    }
                }
                m->log.push_back({false, reg, m->ackVal});
                return m->ackVal;
            }
            static void sWr(void *c, uint32_t reg, uint32_t val) {
                auto *m = static_cast<GbifMock *>(c);
                assert(reg == kA825RegGbifHalt);
                assert(val == kA825ValGbifHaltGen8Clear);  // MUST write BIT(3)=8, NEVER clobber with 0!
                m->sawClrBit3 = true;
                m->log.push_back({true, reg, val});
            }
            static void sDelay(void *, uint32_t) {}
        };
        // 6a. Clean CX+SMMU collapse already reset GBIF_HALT_ACK to 0 -> fast path with 0 writes!
        {
            GbifMock gm;
            gm.ackVal = 0u;
            Tb376fcA825IfpcHwOps ops{};
            ops.ctx = &gm; ops.readReg = GbifMock::sRd; ops.writeReg = GbifMock::sWr; ops.delayUs = GbifMock::sDelay;
            uint32_t pre = 99u, post = 99u;
            assert(tb376fcA825VerifyAndClearGbifHalt(&ops, &pre, &post));
            assert(pre == 0u && post == 0u && !gm.sawClrBit3 && gm.log.size() == 1u);
        }
        // 6b. Latched GBIF_HALT_ACK=0x3 cleared cleanly after BIT(3) write + poll!
        {
            GbifMock gm;
            gm.ackVal = 0x3u;
            gm.clearAfterPolls = 3u;
            Tb376fcA825IfpcHwOps ops{};
            ops.ctx = &gm; ops.readReg = GbifMock::sRd; ops.writeReg = GbifMock::sWr; ops.delayUs = GbifMock::sDelay;
            uint32_t pre = 0u, post = 99u;
            assert(tb376fcA825VerifyAndClearGbifHalt(&ops, &pre, &post));
            assert(pre == 0x3u && post == 0u && gm.sawClrBit3 && gm.pollsAfterClr == 3u);
        }
        // 6c. Permanently latched GBIF_HALT_ACK=0x3 -> MUST fail-closed (false) instead of hanging at 0x00815=1!
        {
            GbifMock gm;
            gm.ackVal = 0x3u;
            gm.neverClears = true;
            Tb376fcA825IfpcHwOps ops{};
            ops.ctx = &gm; ops.readReg = GbifMock::sRd; ops.writeReg = GbifMock::sWr; ops.delayUs = GbifMock::sDelay;
            uint32_t pre = 0u, post = 0u;
            assert(!tb376fcA825VerifyAndClearGbifHalt(&ops, &pre, &post));
            assert(pre == 0x3u && post == 0x3u && gm.sawClrBit3);
        }
    }

    // 7. Iter 2: Stock gpucc-tuna.ko / gcc-tuna.ko / clk-qcom.ko / kgsl_cx_gdsc_event contracts:
    {
        // 7a. __clk_rcg2_configure HW_CLK_CTRL (BIT 20) + reserved bit preservation:
        assert(tb376fcA825BuildRcg2HwCtrlCfg(0x00000000u, kA825GpuccGmuClkSrc500MhzCfg) == UINT32_C(0x00100200));
        assert(tb376fcA825BuildRcg2HwCtrlCfg(0x00000000u, kA825GpuccHubClkSrc200MhzCfg) == UINT32_C(0x00100505));
        assert(tb376fcA825BuildRcg2HwCtrlCfg(0x00100505u, 0u) == UINT32_C(0x00100000));
        assert(tb376fcA825BuildRcg2HwCtrlCfg(0xa500371fu, 0x0505u) == UINT32_C(0xa5100505));

        // 7b. Exact clk_rcg2_enable / clk_rcg2_disable sequence: ROOT_EN=1 -> ROOT_OFF==0 -> CFG|HW_CLK_CTRL -> UPDATE=1 -> UPDATE==0 -> ROOT_EN=0
        struct RcgMock {
            uint32_t cmd = kA825BitRcg2CmdRootOff;  // starts with ROOT_OFF=1
            uint32_t cfg = UINT32_C(0x00100505);
            uint32_t rootPolls = 0u;
            uint32_t updPolls = 0u;
            bool rootStuckOff = false;
            bool updStuck = false;
            std::vector<std::pair<uint64_t, uint32_t>> writes;
            static uint32_t sRd(void *c, uint64_t off) {
                auto *m = static_cast<RcgMock *>(c);
                if (off == kA825GpuccHubClkSrcCmdOff) {
                    if ((m->cmd & kA825BitRcg2CmdRootEn) != 0u && !m->rootStuckOff) {
                        if (++m->rootPolls >= 2u) m->cmd &= ~kA825BitRcg2CmdRootOff;
                    }
                    if ((m->cmd & kA825BitRcg2CmdUpdate) != 0u && !m->updStuck) {
                        if (++m->updPolls >= 2u) m->cmd &= ~kA825BitRcg2CmdUpdate;
                    }
                    return m->cmd;
                }
                assert(off == kA825GpuccHubClkSrcCfgOff);
                return m->cfg;
            }
            static void sWr(void *c, uint64_t off, uint32_t val) {
                auto *m = static_cast<RcgMock *>(c);
                m->writes.push_back({off, val});
                if (off == kA825GpuccHubClkSrcCmdOff) {
                    m->cmd = (m->cmd & kA825BitRcg2CmdRootOff) | (val & ~kA825BitRcg2CmdRootOff);
                } else if (off == kA825GpuccHubClkSrcCfgOff) {
                    m->cfg = val;
                }
            }
            static void sDelay(void *, uint32_t) {}
        };
        {
            RcgMock rm;
            assert(tb376fcA825Rcg2SwitchHwCtrl(
                RcgMock::sRd, RcgMock::sWr, RcgMock::sDelay, &rm,
                kA825GpuccHubClkSrcCmdOff, kA825GpuccHubClkSrcCfgOff, 0u));
            assert(rm.writes.size() == 4u);
            assert(rm.writes[0].first == kA825GpuccHubClkSrcCmdOff && (rm.writes[0].second & kA825BitRcg2CmdRootEn) != 0u);
            assert(rm.writes[1].first == kA825GpuccHubClkSrcCfgOff && rm.writes[1].second == kA825BitRcg2HwClkCtrl);
            assert(rm.writes[2].first == kA825GpuccHubClkSrcCmdOff && (rm.writes[2].second & kA825BitRcg2CmdUpdate) != 0u);
            assert(rm.writes[3].first == kA825GpuccHubClkSrcCmdOff && (rm.writes[3].second & kA825BitRcg2CmdRootEn) == 0u);
            assert(rm.cfg == kA825BitRcg2HwClkCtrl);
        }
        {
            RcgMock rm;
            rm.updStuck = true;
            assert(!tb376fcA825Rcg2SwitchHwCtrl(
                RcgMock::sRd, RcgMock::sWr, RcgMock::sDelay, &rm,
                kA825GpuccHubClkSrcCmdOff, kA825GpuccHubClkSrcCfgOff, kA825GpuccHubClkSrc200MhzCfg));
            // MUST still release ROOT_EN=0 even on UPDATE timeout!
            assert((rm.cmd & kA825BitRcg2CmdRootEn) == 0u);
        }

        // 7c. GPU_CC_CX_CFG_GDSCR (0x99084) BIT(15) power-down completion predicate:
        assert(!tb376fcA825CxGdscPowerDownComplete(0x00000000u));
        assert(!tb376fcA825CxGdscPowerDownComplete(kA825BitCfgGdscrPwrUpComplete));
        assert(tb376fcA825CxGdscPowerDownComplete(kA825BitCfgGdscrPwrDownComplete));

        // 7d. clk_branch2_aon_ops (.disable==NULL) contract: 4 AON clocks NEVER disabled, all branch2 clocks allowed:
        assert(tb376fcA825IsAonBranchClock(true,  kA825GccGpuAxiCbcrOff));
        assert(tb376fcA825IsAonBranchClock(false, kA825GpuccCxGmuCbcrOff));
        assert(tb376fcA825IsAonBranchClock(false, kA825GpuccHubCxIntCbcrOff));
        assert(tb376fcA825IsAonBranchClock(false, kA825GpuccHubAonCbcrOff));
        assert(!tb376fcA825IsAonBranchClock(false, kA825GpuccSmmuCbcrOff));
        assert(!tb376fcA825IsAonBranchClock(false, kA825GpuccCxoCbcrOff));
        assert(!tb376fcA825IsAonBranchClock(false, kA825GpuccAhbCbcrOff));
        assert(!tb376fcA825IsAonBranchClock(true,  kA825GccGpuMemnocCbcrOff));
        assert(!tb376fcA825IsAonBranchClock(true,  kA825GccGpuGpll0CphCbcrOff));
        assert(!tb376fcA825IsAonBranchClock(true,  kA825GccGpuSmmuVoteCbcrOff));
        assert(!tb376fcA825IsAonBranchClock(true,  kA825GccQmipGpuAhbCbcrOff));
    }

    // 8. Iter 3: Clean-slumber GBIF halt skip (RETAIN_FF_ENABLE fix) + unquiesced fallback:
    {
        // 8a. Pure predicate: ALL 4 HW quiescence invariants required (GX 0x3, CM3 reset, RSCC asleep, GBIF ack==0)
        assert(tb376fcA825CanSkipGbifHaltOnCleanSlumber(0x3u, 0x1u, UINT32_C(0x10006), 0x0u));
        assert(tb376fcA825CanSkipGbifHaltOnCleanSlumber(0x3u, 0x1u, UINT32_C(0x10006), 0x8u));
        assert(!tb376fcA825CanSkipGbifHaltOnCleanSlumber(0x0u, 0x1u, UINT32_C(0x10006), 0x0u)); // GX ON
        assert(!tb376fcA825CanSkipGbifHaltOnCleanSlumber(0x1u, 0x1u, UINT32_C(0x10006), 0x0u)); // GX clk still ON
        assert(!tb376fcA825CanSkipGbifHaltOnCleanSlumber(0x2u, 0x1u, UINT32_C(0x10006), 0x0u)); // GX pwr still ON
        assert(!tb376fcA825CanSkipGbifHaltOnCleanSlumber(0x3u, 0x0u, UINT32_C(0x10006), 0x0u)); // CM3 not in reset
        assert(!tb376fcA825CanSkipGbifHaltOnCleanSlumber(0x3u, 0x1u, UINT32_C(0x00006), 0x0u)); // RSCC not asleep
        assert(!tb376fcA825CanSkipGbifHaltOnCleanSlumber(0x3u, 0x1u, UINT32_C(0x10006), 0x1u)); // GBIF client halted
        assert(!tb376fcA825CanSkipGbifHaltOnCleanSlumber(0x3u, 0x1u, UINT32_C(0x10006), 0x2u)); // GBIF arb halted
        assert(!tb376fcA825CanSkipGbifHaltOnCleanSlumber(0x3u, 0x1u, UINT32_C(0x10006), 0x3u)); // GBIF both halted

        // 8b. 3-cycle Non-IFPC CX Slumber + Warm Wake under RETAIN_FF_ENABLE latched-GBIF model:
        //     0x03c45 NEVER receives 1 or 2, cx_st=7 logs a=0x0 b=0x3, 0x03c46 stays 0 across collapse,
        //     and all 3/3 warm wakes pass tb376fcA825VerifyAndClearGbifHalt cleanly!
        MockGpuHw hw;
        hw.nonIfpcActiveMode = true;
        hw.enableCheckpoints = true;
        hw.failWarmOnLatchedGbif = true;
        auto ops = hw.ops();
        Tb376fcA825IfpcState st{};
        st.mode = kA825IfpcModeCxSlumber;
        st.oobHeld = 1u;
        for (uint32_t cyc = 0u; cyc < 3u; ++cyc) {
            hw.cpLog.clear();
            hw.regLog.clear();
            assert(tb376fcA825IfpcTryEnterIdle(&st, &ops, 0u, cyc, cyc, cyc, false, true, 500u, 5u, 7u, 1u, 3u,
                                              nullptr, nullptr)
                   == kA825IfpcIdleEnteredCxSlumber);
            assert(hw.gbifHaltAck == 0u);
            for (const auto &e : hw.regLog) {
                assert(!(e.isWrite && e.reg == kA825RegGbifHalt && (e.val == 1u || e.val == 2u)));
            }
            bool sawStep7Clean = false;
            for (const auto &c : hw.cpLog) {
                if (c.step == 7u) {
                    assert(c.a == 0u && c.b == 0x3u);
                    sawStep7Clean = true;
                }
            }
            assert(sawStep7Clean);
            assert(tb376fcA825IfpcEnsureAwake(&st, &ops, true, nullptr, nullptr) == 0);
            assert(hw.gbifHaltAck == 0u && st.cxCollapsed == 0u && st.oobHeld == 1u);
        }
        assert(st.cxEnterCount == 3u && st.cxWakeCount == 3u && st.slumberFallbackCount == 0u && st.oobWakeFails == 0u);

        // 8c. Dirty/unquiesced path (GX still ON at Step 7): MUST still execute gen8_halt_gbif (0x3c45=1,2,0),
        //     which latches gbifHaltAck=0x3, and warm wake fail-closed guard MUST catch it!
        MockGpuHw dirtyHw;
        dirtyHw.nonIfpcActiveMode = true;
        dirtyHw.gxStuckOnAtStep7 = true;
        dirtyHw.failWarmOnLatchedGbif = true;
        auto dirtyOps = dirtyHw.ops();
        Tb376fcA825IfpcState dirtySt{};
        dirtySt.mode = kA825IfpcModeCxSlumber;
        dirtySt.oobHeld = 1u;
        assert(tb376fcA825IfpcTryEnterIdle(&dirtySt, &dirtyOps, 0u, 0u, 0u, 0u, false, true, 500u, 5u, 7u, 1u, 3u,
                                          nullptr, nullptr)
               == kA825IfpcIdleEnteredCxSlumber);
        bool sawHalt1 = false, sawHalt2 = false, sawHalt0 = false;
        for (const auto &e : dirtyHw.regLog) {
            if (e.isWrite && e.reg == kA825RegGbifHalt) {
                if (e.val == 1u) sawHalt1 = true;
                if (e.val == 2u) sawHalt2 = true;
                if (e.val == 0u) sawHalt0 = true;
            }
        }
        assert(sawHalt1 && sawHalt2 && sawHalt0 && dirtyHw.gbifHaltAck == 0x3u);
        // Because RETAIN_FF_ENABLE retained gbifHaltAck==0x3, fail-closed guard MUST refuse warm wake!
        assert(tb376fcA825IfpcEnsureAwake(&dirtySt, &dirtyOps, true, nullptr, nullptr) == -9);
        assert(dirtySt.slumberBlocked == 1u && dirtySt.oobWakeFails == 1u);
    }

    // 9. PWR1 standby telemetry hook: lock-free sleep/slumber + OPP reporting
    {
        uint8_t opp = 0xAAu;
        // Unstarted -> awake=0, opp=0
        assert(tb376fcA825ComputePwrTelemetry(false, false, 1u, 1u, 5u, &opp) == 0u && opp == 0u);
        // Started + awake (OOB held, no slumber) -> asleep=0, live OPP
        assert(tb376fcA825ComputePwrTelemetry(true, true, 0u, 0u, 5u, &opp) == 0u && opp == 5u);
        assert(tb376fcA825ComputePwrTelemetry(true, true, 0u, 0u, 10u, &opp) == 0u && opp == 10u);
        // Mode 1/2A GX OOB released (IFPC asleep) -> asleep=1, retains floor OPP
        assert(tb376fcA825ComputePwrTelemetry(true, false, 0u, 0u, 1u, &opp) == 1u && opp == 1u);
        // GMU slumber (slumberActive=1) -> asleep=1, opp=0
        assert(tb376fcA825ComputePwrTelemetry(true, false, 1u, 0u, 1u, &opp) == 1u && opp == 0u);
        // CX slumber (cxCollapsed=1) -> asleep=1, opp=0
        assert(tb376fcA825ComputePwrTelemetry(true, false, 0u, 1u, 5u, &opp) == 1u && opp == 0u);
        // Clamp opp > 255 + NULL outOpp safety
        assert(tb376fcA825ComputePwrTelemetry(true, true, 0u, 0u, 300u, &opp) == 0u && opp == 0xFFu);
        assert(tb376fcA825ComputePwrTelemetry(true, false, 1u, 0u, 1u, nullptr) == 1u);
    }

    // 10. GPU hwctr multi-pipe normalization + 48b/64b wrap & GX IFPC reset delta
    {
        // 10a. Normal monotonic delta + oobNow=false preserves prev
        uint64_t prev = 1000ull;
        assert(tb376fcA825HwCtrDelta(2500ull, &prev, false) == 0ull && prev == 1000ull);
        assert(tb376fcA825HwCtrDelta(2500ull, &prev, true) == 1500ull && prev == 2500ull);
        assert(tb376fcA825HwCtrDelta(2500ull, &prev, true) == 0ull && prev == 2500ull);
        // 10b. Genuine 64-bit wrap near UINT64_MAX
        prev = UINT64_MAX - 99ull;
        assert(tb376fcA825HwCtrDelta(500ull, &prev, true) == 600ull && prev == 500ull);
        // 10c. Genuine 48-bit wrap near kA825HwCtrMask48
        prev = kA825HwCtrMask48 - 199ull;
        assert(tb376fcA825HwCtrDelta(300ull, &prev, true) == 500ull && prev == 300ull);
        // 10d. GX IFPC collapse counter reset (cur < prev, not near wrap) -> returns post-reset count
        prev = 500000000ull;
        assert(tb376fcA825HwCtrDelta(120000000ull, &prev, true) == 120000000ull && prev == 120000000ull);
        // 10e. Garbage/uninitialized high-bit values (e.g. 0xFF375C302F7F46F3) fail-closed to 0
        prev = UINT64_C(0xFF375C302F7F46F3);
        assert(tb376fcA825HwCtrDelta(UINT64_C(0xFF375C302F7F46F3), &prev, true) == 0ull);
        prev = 1000ull;
        assert(tb376fcA825HwCtrDelta(UINT64_C(0xFF375C302F7F46F3), &prev, true) == 0ull);
        assert(tb376fcA825HwCtrDelta(5000000ull, &prev, true) == 5000000ull);
        // 10f. Multi-pipe normalized pct() (0..100%, overflow-safe):
        // Live #11: rbbm=774M, uarb=409%*rbbm -> /4 = 100%; stp=140%*rbbm -> /4 = 35%
        assert(tb376fcA825HwCtrPct(1000000ull, 999ull, kA825HwCtrSpPipes) == 0u);
        assert(tb376fcA825HwCtrPct(0ull, 1000000ull, kA825HwCtrSpPipes) == 0u);
        assert(tb376fcA825HwCtrPct(774000000ull * 359ull / 100ull, 774000000ull, kA825HwCtrUchePipes) == 89u);
        assert(tb376fcA825HwCtrPct(774000000ull * 409ull / 100ull, 774000000ull, kA825HwCtrUchePipes) == 100u);
        assert(tb376fcA825HwCtrPct(774000000ull * 140ull / 100ull, 774000000ull, kA825HwCtrSpPipes) == 35u);
        assert(tb376fcA825HwCtrPct(774000000ull * 800ull / 100ull, 774000000ull, kA825HwCtrSpAluPipes) == 50u);
        assert(tb376fcA825HwCtrPct(774000000ull * 2000ull / 100ull, 774000000ull, kA825HwCtrSpAluPipes) == 100u);
        assert(tb376fcA825HwCtrPct(UINT64_MAX - 10ull, UINT64_C(1) << 56, 1u) == 100u);
    }

    // 11. [tb376fc-gpu-cli] bounded 192 B formatter ((2) /):
    //     Strict <= 191 payload chars (-> <= 216 B total IOLog <= 220 B L0 cap), atomic entry rollback, "+N" suffix.
    {
        // 11a. Normal 2-client list fits cleanly with zero "+N" suffix and exact wire format.
        char buf[kA825CliBufBytes];
        size_t pos = 0u;
        uint32_t omitted = 0u;
        bool stopped = false;
        buf[0] = '\0';
        tb376fcA825CliBufAppendEntry(buf, sizeof(buf), &pos, &omitted, &stopped, 2u, "backboardd", 138u, 234ull, 3u, 88ull);
        tb376fcA825CliBufAppendEntry(buf, sizeof(buf), &pos, &omitted, &stopped, 4u, "cameracaptured", 25u, 84ull, 0u, 0ull);
        tb376fcA825CliBufAppendEntry(buf, sizeof(buf), &pos, &omitted, &stopped, 5u, "empty", 0u, 0ull, 0u, 0ull);  // skipped
        tb376fcA825CliBufFinalize(buf, sizeof(buf), &pos, omitted);
        assert(!stopped && omitted == 0u);
        assert(std::string(buf) == "c2(backboardd)=138/234M+3/88M c4(cameracaptured)=25/84M+0/0M");
        assert(pos == std::string(buf).size() && pos <= kA825CliBufBytes - 1u);

        // 11b. Live 10-client boot-storm overflow (previously 278 B -> XNU IOLog truncation merging onto [tb376fc-gpu]):
        //      Must cleanly roll back partial entry, emit "+N" suffix, and keep full formatted IOLog <= 216 B <= 220 B!
        const char *names[10] = {
            "backboardd", "cameracaptured", "iconservicesage", "FitnessWidget", "SpringBoard",
            "MercuryPosterEx", "com.apple.MapKi", "MobileCal", "UVCAssistant", "WidgetRenderer_"
        };
        pos = 0u; omitted = 0u; stopped = false; buf[0] = '\0';
        for (uint32_t ci = 0u; ci < 10u; ++ci) {
            tb376fcA825CliBufAppendEntry(buf, sizeof(buf), &pos, &omitted, &stopped,
                                         ci + 2u, names[ci], 120u + ci, 210ull + ci, 4u, 88ull);
        }
        tb376fcA825CliBufFinalize(buf, sizeof(buf), &pos, omitted);
        const std::string line(buf);
        assert(stopped && omitted >= 4u);
        assert(pos == line.size() && pos <= kA825CliBufBytes - 1u);
        // Must end cleanly with " +<omitted>" and NEVER contain a half-written client entry!
        const std::string wantSuffix = " +" + std::to_string(omitted);
        assert(line.size() >= wantSuffix.size() &&
               line.compare(line.size() - wantSuffix.size(), wantSuffix.size(), wantSuffix) == 0);
        // Verify full IOLog line length for up to is strictly <= 216 B <= 220 B!
        char fullLog[256];
        const int fullLen = std::snprintf(fullLog, sizeof(fullLog), "[tb376fc-gpu-cli] #%u %s\n", 9999u, buf);
        assert(fullLen > 0 && fullLen <= 216 && fullLen <= 220);

        // 11c. Tiny buffer edge case & NULL/empty procName -> "?" fallback, zero OOB writes under ASan.
        char tiny[12];
        pos = 0u; omitted = 0u; stopped = false; tiny[0] = '\0';
        tb376fcA825CliBufAppendEntry(tiny, sizeof(tiny), &pos, &omitted, &stopped, 1u, nullptr, 1u, 2ull, 0u, 0ull);
        tb376fcA825CliBufFinalize(tiny, sizeof(tiny), &pos, omitted);
        assert(stopped && omitted == 1u && std::string(tiny) == "+1" && pos == 2u);
        char single[64];
        pos = 0u; omitted = 0u; stopped = false; single[0] = '\0';
        tb376fcA825CliBufAppendEntry(single, sizeof(single), &pos, &omitted, &stopped, 3u, "", 7u, 16ull, 1u, 4ull);
        tb376fcA825CliBufFinalize(single, sizeof(single), &pos, omitted);
        assert(!stopped && omitted == 0u && std::string(single) == "c3(?)=7/16M+1/4M");
    }

    // 12. xray2 submit-time OPP latching ((2) /):
    //     Retired heavy submit must report its submit-time latched OPP even after DCVS steps down to idle opp=1 / slumber opp=0.
    {
        // Submitted at opp=10 (840 MHz), retired after idle stepdown to opp=1 (264 MHz) -> reports 10, NOT stale 1!
        assert(tb376fcA825ResolveRetiredOpp(10u, 1u) == 10u);
        // Submitted at opp=8 (768 MHz), retired after slumber opp=0 -> reports 8, NOT 0!
        assert(tb376fcA825ResolveRetiredOpp(8u, 0u) == 8u);
        // Submitted at opp=5 (boot floor), retired after boost to opp=11 -> reports actual submit OPP 5!
        assert(tb376fcA825ResolveRetiredOpp(5u, 11u) == 5u);
        // Unlatched / DCVS-disabled (0) -> cleanly falls back to current dcvsOpp.
        assert(tb376fcA825ResolveRetiredOpp(0u, 5u) == 5u);
        assert(tb376fcA825ResolveRetiredOpp(0u, 0u) == 0u);
    }
}

void testOverflowCacheTrim() {
    constexpr uint64_t kSec = UINT64_C(1000000000);
    constexpr uint64_t kMs  = UINT64_C(1000000);
    constexpr uint64_t kMiB = (1ull << 20);
    constexpr uint32_t kHealthyFreeKiB  = kA825OverflowHealthyPoolFreeKiB;       // 512 MiB
    constexpr uint32_t kPressureFreeKiB = kA825OverflowHealthyPoolFreeKiB - 1u;  // 512 MiB - 1 KiB

    // 1. Idle TTL (>= 30 s) eviction while preserving active/recent (< 30 s) slot (even under pool pressure)
    {
        Tb376fcA825OvfSlotView slots[kA825MaxOverflow] = {};
        const uint64_t nowNs = 100ull * kSec;
        // Slot 0: exact 30.000000000 s old -> EVICT
        slots[0] = { 80ull * kMiB, nowNs - kA825OverflowIdleTtlNs, true, true, false, false };
        // Slot 1: 30 s - 1 ns old -> KEEP
        slots[1] = { 64ull * kMiB, nowNs - (kA825OverflowIdleTtlNs - 1ull), true, true, false, false };
        // Slot 2: 45 s old -> EVICT
        slots[2] = { 80ull * kMiB, nowNs - 45ull * kSec, true, false, false, false };
        const uint32_t mask = tb376fcA825SelectOverflowTrimMask(
            slots, kA825MaxOverflow, nowNs, 128u << 10, false);
        assert(mask == ((1u << 0) | (1u << 2)));

        // All slots idle >= 30 s -> even the sole <= 80 MiB warm slot is evicted (0/0M)!
        Tb376fcA825OvfSlotView oneStale[kA825MaxOverflow] = {};
        oneStale[0] = { 64ull * kMiB, 10ull * kSec, true, true, false, false };
        assert(tb376fcA825SelectOverflowTrimMask(
            oneStale, kA825MaxOverflow, 40ull * kSec, kHealthyFreeKiB * 2u, false) == (1u << 0));
    }

    // 2. Pool-healthy (free >= 512 MiB) trim to <= 1 slot / <= 80 MiB
    {
        // 2a. Live backboardd bloat (3 x 80 MiB = 240 MiB, free=1044 MiB): keep newest 80 MiB, evict 2 older (160 MiB)!
        Tb376fcA825OvfSlotView slots[kA825MaxOverflow] = {};
        const uint64_t nowNs = 20ull * kSec;
        slots[0] = { 80ull * kMiB, 10ull * kSec, true, true, false, false };
        slots[1] = { 80ull * kMiB, 12ull * kSec, true, true, false, false };
        slots[2] = { 80ull * kMiB, 14ull * kSec, true, true, false, false };
        const uint32_t mLive = tb376fcA825SelectOverflowTrimMask(
            slots, kA825MaxOverflow, nowNs, 1044u << 10, false);
        assert(mLive == ((1u << 0) | (1u << 1)));

        // 2b. Exact 512 MiB boundary + prewarmed 64 MiB + 80 MiB at identical timestamp: keep 80 MiB, evict 64 MiB!
        Tb376fcA825OvfSlotView prewarm[kA825MaxOverflow] = {};
        prewarm[0] = { 64ull * kMiB, 10ull * kSec, true, true, false, false };
        prewarm[1] = { 80ull * kMiB, 10ull * kSec, true, true, false, false };
        const uint32_t mPre = tb376fcA825SelectOverflowTrimMask(
            prewarm, kA825MaxOverflow, 15ull * kSec, kHealthyFreeKiB, false);
        assert(mPre == (1u << 0));

        // 2c. Clean tie-breaker at identical parkedNs: keep clean slot 1, evict dirty slot 0
        Tb376fcA825OvfSlotView tieClean[kA825MaxOverflow] = {};
        tieClean[0] = { 80ull * kMiB, 10ull * kSec, true, false, false, false };
        tieClean[1] = { 80ull * kMiB, 10ull * kSec, true, true, false, false };
        assert(tb376fcA825SelectOverflowTrimMask(
            tieClean, kA825MaxOverflow, 15ull * kSec, kHealthyFreeKiB, false) == (1u << 0));

        // 2d. Single > 80 MiB slot (128 MiB) when pool healthy -> evicted to 0/0M!
        Tb376fcA825OvfSlotView bigOnly[kA825MaxOverflow] = {};
        bigOnly[0] = { 128ull * kMiB, 10ull * kSec, true, true, false, false };
        assert(tb376fcA825SelectOverflowTrimMask(
            bigOnly, kA825MaxOverflow, 15ull * kSec, 600u << 10, false) == (1u << 0));

        // 2e. 128 MiB (newer) + 64 MiB (older) when pool healthy -> evict 128 MiB, keep 64 MiB (<= 80 MiB)!
        Tb376fcA825OvfSlotView bigAndSmall[kA825MaxOverflow] = {};
        bigAndSmall[0] = { 128ull * kMiB, 14ull * kSec, true, true, false, false };
        bigAndSmall[1] = {  64ull * kMiB, 12ull * kSec, true, true, false, false };
        assert(tb376fcA825SelectOverflowTrimMask(
            bigAndSmall, kA825MaxOverflow, 16ull * kSec, 600u << 10, false) == (1u << 0));

        // 2f. Single warm 80 MiB slot (< 30 s old) when pool healthy -> retained (mask == 0)!
        Tb376fcA825OvfSlotView oneWarm[kA825MaxOverflow] = {};
        oneWarm[3] = { 80ull * kMiB, 12ull * kSec, true, true, false, false };
        assert(tb376fcA825SelectOverflowTrimMask(
            oneWarm, kA825MaxOverflow, 16ull * kSec, 1500u << 10, false) == 0u);
    }

    // 3. Under pool pressure (free < 512 MiB), ALL recent (< 30 s) slots are retained for fast reuse (`h` hits)!
    {
        Tb376fcA825OvfSlotView press[kA825MaxOverflow] = {};
        const uint64_t nowNs = 50ull * kSec;
        press[0] = {  64ull * kMiB, 48ull * kSec, true, true, false, false };
        press[1] = {  80ull * kMiB, 45ull * kSec, true, true, false, false };
        press[2] = {  80ull * kMiB, 40ull * kSec, true, true, false, false };
        press[3] = { 128ull * kMiB, 21ull * kSec, true, true, false, false }; // 29 s < 30 s
        assert(tb376fcA825SelectOverflowTrimMask(
            press, kA825MaxOverflow, nowNs, kPressureFreeKiB, false) == 0u);
        assert(tb376fcA825SelectOverflowTrimMask(
            press, kA825MaxOverflow, nowNs, 0u, false) == 0u);

        // Once slot 3 ages to >= 30 s, ONLY slot 3 is evicted while slots 0..2 stay retained!
        assert(tb376fcA825SelectOverflowTrimMask(
            press, kA825MaxOverflow, 51ull * kSec, kPressureFreeKiB, false) == (1u << 3));
    }

    // 4. S2Idle standby drain, min-dwell protection, orphan skip, and clock-skew safety
    {
        Tb376fcA825OvfSlotView st[kA825MaxOverflow] = {};
        const uint64_t nowNs = 20ull * kSec;
        st[0] = {  64ull * kMiB, 15ull * kSec, true, true, false, false };
        st[1] = {  80ull * kMiB, 18ull * kSec, true, true, false, false };
        st[2] = { 128ull * kMiB, 19ull * kSec, true, false, true, false };  // scrubbing -> orphan in caller
        // Standby drains ALL eligible slots even when poolFreeKiB == 0!
        assert(tb376fcA825SelectOverflowTrimMask(
            st, kA825MaxOverflow, nowNs, 0u, true) == ((1u << 0) | (1u << 1) | (1u << 2)));

        // Min-dwell guard (< 500 ms) protects brand-new slot from concurrent BoFree teardown race!
        Tb376fcA825OvfSlotView fresh[kA825MaxOverflow] = {};
        fresh[0] = { 80ull * kMiB, 10ull * kSec, true, false, false, false };
        assert(tb376fcA825SelectOverflowTrimMask(
            fresh, kA825MaxOverflow, 10ull * kSec + 499ull * kMs, 0u, true) == 0u);
        assert(tb376fcA825SelectOverflowTrimMask(
            fresh, kA825MaxOverflow, 10ull * kSec + 500ull * kMs, 0u, true) == (1u << 0));

        // Clock skew (nowNs < parkedNs) never underflows uint64_t
        assert(tb376fcA825SelectOverflowTrimMask(
            fresh, kA825MaxOverflow, 9ull * kSec, kHealthyFreeKiB * 2u, true) == 0u);

        // Already-orphaned slot is skipped and does NOT steal the warm slot from a live 80 MiB slot!
        Tb376fcA825OvfSlotView withOrph[kA825MaxOverflow] = {};
        withOrph[0] = { 80ull * kMiB, 19ull * kSec, true, false, true, true };   // already orphaned
        withOrph[1] = { 80ull * kMiB, 15ull * kSec, true, true, false, false };  // sole live slot
        assert(tb376fcA825SelectOverflowTrimMask(
            withOrph, kA825MaxOverflow, 20ull * kSec, kHealthyFreeKiB * 2u, false) == 0u);

        // Null / zero inputs
        assert(tb376fcA825SelectOverflowTrimMask(nullptr, kA825MaxOverflow, nowNs, kHealthyFreeKiB, true) == 0u);
        assert(tb376fcA825SelectOverflowTrimMask(st, 0u, nowNs, kHealthyFreeKiB, true) == 0u);
    }

    // 5. Concurrent multi-threaded ASan+UBSan stress test:
    //    Mirrors exact KMD gA825.ovf[] lock discipline across concurrent alloc, free-park (+ BoFree teardown),
    //    background scrubber (zero outside lock + orphan teardown), periodic/standby trim, and client disconnect!
    {
        struct MockDesc {
            uint64_t bytes;
            std::atomic<int> refs{1};
            std::atomic<int> completes{0};
            std::atomic<uint64_t> zeroTouches{0};
            std::atomic<uint32_t> *destroyedCounter;
            uint8_t payload[64];

            MockDesc(uint64_t b, std::atomic<uint32_t> *dc) : bytes(b), destroyedCounter(dc) {
                tb376fcA825ZeroBytes(payload, sizeof(payload));
            }
            void retain() {
                const int prev = refs.fetch_add(1, std::memory_order_acq_rel);
                assert(prev > 0);
            }
            void complete() {
                assert(refs.load(std::memory_order_acquire) > 0);
                const int prev = completes.fetch_add(1, std::memory_order_acq_rel);
                assert(prev == 0);  // ZERO double-complete!
            }
            void release() {
                const int prev = refs.fetch_sub(1, std::memory_order_acq_rel);
                assert(prev > 0);
                if (prev == 1) {
                    assert(completes.load(std::memory_order_acquire) == 1);
                    destroyedCounter->fetch_add(1, std::memory_order_relaxed);
                    delete this;
                }
            }
            void zeroOutsideLock() {
                assert(refs.load(std::memory_order_acquire) > 0);
                // Touch heap payload outside lock so ASan immediately traps any UAF!
                tb376fcA825ZeroBytes(payload, sizeof(payload));
                zeroTouches.fetch_add(1, std::memory_order_relaxed);
            }
        };

        struct MockSlot {
            MockDesc *desc = nullptr;
            uint64_t parkedNs = 0ull;
            uint32_t bytes = 0u;
            uint32_t ownerPid = 0u;
            uint16_t spans = 0u;
            uint16_t ownerClientId = 0u;
            bool clean = false;
            bool scrubbing = false;
            bool orphan = false;
        };

        struct MockKmd {
            std::mutex lock;
            MockSlot ovf[kA825MaxOverflow] = {};
            std::atomic<uint32_t> ovfCount{0};
            std::atomic<uint64_t> ovfBytes{0};
            std::atomic<uint64_t> simNowNs{10ull * UINT64_C(1000000000)};
            std::atomic<uint32_t> poolFreeKiB{256u << 10};
            std::atomic<uint32_t> createdDescs{0};
            std::atomic<uint32_t> destroyedDescs{0};
            std::atomic<uint32_t> perfOvfHits{0};
            std::atomic<uint32_t> perfOvfCleanHits{0};
            std::atomic<uint32_t> perfOvfSyncZero{0};
            std::atomic<uint32_t> perfOvfBgZero{0};
            std::atomic<uint32_t> totalTrimmed{0};
            std::atomic<uint32_t> totalOrphaned{0};
            std::atomic<uint32_t> totalDrained{0};

            void checkInvariantsLocked() const {
                uint32_t cnt = 0u;
                uint64_t sum = 0ull;
                for (uint32_t i = 0u; i < kA825MaxOverflow; ++i) {
                    const MockSlot &s = ovf[i];
                    if (s.desc) {
                        cnt++;
                        sum += static_cast<uint64_t>(s.bytes);
                        assert(!s.orphan || s.scrubbing);
                    } else {
                        assert(!s.scrubbing && !s.orphan && !s.clean && s.bytes == 0u);
                    }
                }
                assert(ovfCount.load(std::memory_order_relaxed) == cnt);
                assert(ovfBytes.load(std::memory_order_relaxed) == sum);
            }

            MockDesc *allocBo(uint32_t cid, uint32_t pid, uint64_t bytes) {
                MockDesc *d = nullptr;
                bool wasClean = false;
                if (ovfCount.load(std::memory_order_relaxed) > 0u) {
                    std::lock_guard<std::mutex> g(lock);
                    checkInvariantsLocked();
                    int picked = -1;
                    bool pickedClean = false;
                    uint64_t pickedNs = 0ull;
                    for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
                        const MockSlot &os = ovf[oi];
                        if (os.desc && !os.scrubbing && !os.orphan &&
                            static_cast<uint64_t>(os.bytes) == bytes &&
                            static_cast<uint32_t>(os.ownerClientId) == cid &&
                            os.ownerPid == pid) {
                            const bool better = (picked < 0) ||
                                                (os.clean && !pickedClean) ||
                                                (os.clean == pickedClean && os.parkedNs > pickedNs);
                            if (better) {
                                picked = static_cast<int>(oi);
                                pickedClean = os.clean;
                                pickedNs = os.parkedNs;
                            }
                        }
                    }
                    if (picked >= 0) {
                        MockSlot &os = ovf[picked];
                        d = os.desc;
                        wasClean = os.clean;
                        os = MockSlot{};
                        ovfCount.store(ovfCount.load(std::memory_order_relaxed) - 1u, std::memory_order_relaxed);
                        const uint64_t curB = ovfBytes.load(std::memory_order_relaxed);
                        assert(curB >= bytes);
                        ovfBytes.store(curB - bytes, std::memory_order_relaxed);
                        perfOvfHits.fetch_add(1u, std::memory_order_relaxed);
                        if (wasClean) perfOvfCleanHits.fetch_add(1u, std::memory_order_relaxed);
                        else perfOvfSyncZero.fetch_add(1u, std::memory_order_relaxed);
                        checkInvariantsLocked();
                    }
                }
                if (d) {
                    if (!wasClean) d->zeroOutsideLock();
                    return d;
                }
                createdDescs.fetch_add(1u, std::memory_order_relaxed);
                return new MockDesc(bytes, &destroyedDescs);
            }

            void freeBo(uint32_t cid, uint32_t pid, MockDesc *d) {
                bool parked = false;
                {
                    std::lock_guard<std::mutex> g(lock);
                    checkInvariantsLocked();
                    const uint32_t curC = ovfCount.load(std::memory_order_relaxed);
                    const uint64_t curB = ovfBytes.load(std::memory_order_relaxed);
                    if (tb376fcA825CanParkOverflow(d->bytes, curC, curB)) {
                        for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
                            if (!ovf[oi].desc) {
                                ovf[oi].desc = d;
                                ovf[oi].parkedNs = simNowNs.load(std::memory_order_relaxed);
                                ovf[oi].bytes = static_cast<uint32_t>(d->bytes);
                                ovf[oi].ownerPid = pid;
                                ovf[oi].spans = static_cast<uint16_t>(d->bytes / 4096ull);
                                ovf[oi].ownerClientId = static_cast<uint16_t>(cid);
                                ovf[oi].clean = false;
                                ovf[oi].scrubbing = false;
                                ovf[oi].orphan = false;
                                ovfCount.store(curC + 1u, std::memory_order_relaxed);
                                ovfBytes.store(curB + d->bytes, std::memory_order_relaxed);
                                d->retain();  // Simulate NativeAdrenoMethodBoFree boDesc retain before teardownDescriptorMappings
                                parked = true;
                                break;
                            }
                        }
                    }
                    checkInvariantsLocked();
                }
                if (parked) {
                    // Simulate BoFree teardownDescriptorMappings(boDesc) + boDesc->release() outside lock!
                    d->release();
                } else {
                    d->complete();
                    d->release();
                }
            }

            bool scrubNext() {
                MockDesc *d = nullptr;
                int picked = -1;
                {
                    std::lock_guard<std::mutex> g(lock);
                    checkInvariantsLocked();
                    for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
                        MockSlot &os = ovf[oi];
                        if (os.desc && !os.clean && !os.scrubbing && !os.orphan) {
                            os.scrubbing = true;
                            d = os.desc;
                            picked = static_cast<int>(oi);
                            break;
                        }
                    }
                    checkInvariantsLocked();
                }
                if (picked < 0 || !d) return false;
                d->zeroOutsideLock();
                MockDesc *orphanDesc = nullptr;
                {
                    std::lock_guard<std::mutex> g(lock);
                    MockSlot &os = ovf[picked];
                    assert(os.scrubbing && os.desc == d);
                    os.scrubbing = false;
                    if (os.orphan) {
                        orphanDesc = os.desc;
                        const uint64_t sb = static_cast<uint64_t>(os.bytes);
                        const uint32_t curC = ovfCount.load(std::memory_order_relaxed);
                        const uint64_t curB = ovfBytes.load(std::memory_order_relaxed);
                        assert(curC > 0u && curB >= sb);
                        ovfCount.store(curC - 1u, std::memory_order_relaxed);
                        ovfBytes.store(curB - sb, std::memory_order_relaxed);
                        os = MockSlot{};
                    } else {
                        os.clean = true;
                        perfOvfBgZero.fetch_add(1u, std::memory_order_relaxed);
                    }
                    checkInvariantsLocked();
                }
                if (orphanDesc) {
                    orphanDesc->complete();
                    orphanDesc->release();
                }
                return true;
            }

            void trim(bool standbyDrain) {
                if (ovfCount.load(std::memory_order_relaxed) == 0u) return;
                MockDesc *toFree[kA825MaxOverflow];
                Tb376fcA825OvfSlotView views[kA825MaxOverflow];
                uint32_t nFree = 0u;
                const uint64_t nowNs = simNowNs.load(std::memory_order_relaxed);
                const uint32_t freeKiB = poolFreeKiB.load(std::memory_order_relaxed);
                {
                    std::lock_guard<std::mutex> g(lock);
                    checkInvariantsLocked();
                    if (ovfCount.load(std::memory_order_relaxed) > 0u) {
                        for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
                            const MockSlot &os = ovf[oi];
                            views[oi] = {
                                static_cast<uint64_t>(os.bytes), os.parkedNs,
                                os.desc != nullptr, os.clean, os.scrubbing, os.orphan
                            };
                        }
                        const uint32_t mask = tb376fcA825SelectOverflowTrimMask(
                            views, kA825MaxOverflow, nowNs, freeKiB, standbyDrain);
                        for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
                            if ((mask & (1u << oi)) == 0u) continue;
                            MockSlot &os = ovf[oi];
                            if (!os.desc || os.orphan) continue;
                            if (os.scrubbing) {
                                os.orphan = true;
                                os.ownerClientId = 0u;
                                os.ownerPid = 0u;
                                totalOrphaned.fetch_add(1u, std::memory_order_relaxed);
                            } else {
                                const uint64_t sb = static_cast<uint64_t>(os.bytes);
                                toFree[nFree++] = os.desc;
                                const uint32_t curC = ovfCount.load(std::memory_order_relaxed);
                                const uint64_t curB = ovfBytes.load(std::memory_order_relaxed);
                                assert(curC > 0u && curB >= sb);
                                ovfCount.store(curC - 1u, std::memory_order_relaxed);
                                ovfBytes.store(curB - sb, std::memory_order_relaxed);
                                os = MockSlot{};
                                totalTrimmed.fetch_add(1u, std::memory_order_relaxed);
                            }
                        }
                    }
                    checkInvariantsLocked();
                }
                for (uint32_t i = 0u; i < nFree; ++i) {
                    toFree[i]->complete();
                    toFree[i]->release();
                }
            }

            void drainClient(uint32_t cid) {
                MockDesc *toFree[kA825MaxOverflow];
                uint32_t nFree = 0u;
                {
                    std::lock_guard<std::mutex> g(lock);
                    checkInvariantsLocked();
                    for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
                        MockSlot &os = ovf[oi];
                        if (os.desc && static_cast<uint32_t>(os.ownerClientId) == cid) {
                            if (os.scrubbing) {
                                os.orphan = true;
                                os.ownerClientId = 0u;
                                os.ownerPid = 0u;
                                totalOrphaned.fetch_add(1u, std::memory_order_relaxed);
                            } else {
                                const uint64_t sb = static_cast<uint64_t>(os.bytes);
                                toFree[nFree++] = os.desc;
                                const uint32_t curC = ovfCount.load(std::memory_order_relaxed);
                                const uint64_t curB = ovfBytes.load(std::memory_order_relaxed);
                                assert(curC > 0u && curB >= sb);
                                ovfCount.store(curC - 1u, std::memory_order_relaxed);
                                ovfBytes.store(curB - sb, std::memory_order_relaxed);
                                os = MockSlot{};
                                totalDrained.fetch_add(1u, std::memory_order_relaxed);
                            }
                        }
                    }
                    checkInvariantsLocked();
                }
                for (uint32_t i = 0u; i < nFree; ++i) {
                    toFree[i]->complete();
                    toFree[i]->release();
                }
            }
        };

        MockKmd kmd;

        // 5a. Deterministic scrubbing-orphan handoff test:
        //     Slot parked -> scrubber begins scrubbing outside lock -> trim marks orphan ->
        //     second trim & client disconnect both skip it -> scrubber finishes & frees exactly once!
        {
            MockDesc *d0 = kmd.allocBo(2u, 100u, 80ull * kMiB);
            kmd.freeBo(2u, 100u, d0);
            assert(kmd.ovfCount.load() == 1u && kmd.ovfBytes.load() == 80ull * kMiB);
            // Begin scrubbing manually (simulates scrubber holding d0 outside lock)
            {
                std::lock_guard<std::mutex> g(kmd.lock);
                assert(kmd.ovf[0].desc == d0 && !kmd.ovf[0].scrubbing && !kmd.ovf[0].orphan);
                kmd.ovf[0].scrubbing = true;
            }
            kmd.simNowNs.fetch_add(40ull * kSec, std::memory_order_relaxed);
            // First trim sees scrubbing==true -> marks orphan=true without decrementing or freeing yet
            kmd.trim(true);
            assert(kmd.ovfCount.load() == 1u && kmd.ovfBytes.load() == 80ull * kMiB);
            assert(kmd.totalOrphaned.load() == 1u && kmd.destroyedDescs.load() == 0u);
            // Second trim & client disconnect MUST skip already-orphaned slot (no double-orphan/double-free!)
            kmd.trim(true);
            kmd.drainClient(2u);
            assert(kmd.ovfCount.load() == 1u && kmd.totalOrphaned.load() == 1u && kmd.destroyedDescs.load() == 0u);
            // Scrubber finishes zeroing outside lock -> observes orphan==true -> detaches & frees once!
            d0->zeroOutsideLock();
            MockDesc *orphDesc = nullptr;
            {
                std::lock_guard<std::mutex> g(kmd.lock);
                assert(kmd.ovf[0].scrubbing && kmd.ovf[0].orphan && kmd.ovf[0].desc == d0);
                kmd.ovf[0].scrubbing = false;
                orphDesc = kmd.ovf[0].desc;
                kmd.ovfCount.store(0u, std::memory_order_relaxed);
                kmd.ovfBytes.store(0ull, std::memory_order_relaxed);
                kmd.ovf[0] = MockSlot{};
                kmd.checkInvariantsLocked();
            }
            orphDesc->complete();
            orphDesc->release();
            assert(kmd.ovfCount.load() == 0u && kmd.ovfBytes.load() == 0ull);
            assert(kmd.createdDescs.load() == 1u && kmd.destroyedDescs.load() == 1u);
        }

        std::atomic<bool> stop{false};

        // Thread 1: Compositor (cid=2, pid=100) rapid alloc/free of 64M / 80M / 128M transient BOs
        std::thread tComp([&]() {
            static const uint64_t kSizes[3] = { 64ull * kMiB, 80ull * kMiB, 128ull * kMiB };
            for (uint32_t iter = 0u; iter < 4000u; ++iter) {
                MockDesc *a = kmd.allocBo(2u, 100u, kSizes[iter % 3u]);
                MockDesc *b = kmd.allocBo(2u, 100u, kSizes[(iter + 1u) % 3u]);
                kmd.freeBo(2u, 100u, a);
                kmd.freeBo(2u, 100u, b);
            }
        });

        // Thread 2: App client (cid=4, pid=200) alloc/free + periodic client disconnect drain!
        std::thread tApp([&]() {
            for (uint32_t iter = 0u; iter < 3000u; ++iter) {
                MockDesc *d = kmd.allocBo(4u, 200u, (iter & 1u) ? (64ull * kMiB) : (80ull * kMiB));
                kmd.freeBo(4u, 200u, d);
                if ((iter % 25u) == 0u) {
                    kmd.drainClient(4u);
                }
            }
            kmd.drainClient(4u);
        });

        // Thread 3: Background scrubber continuously scrubbing parked dirty slots
        std::thread tScrub([&]() {
            while (!stop.load(std::memory_order_acquire)) {
                if (!kmd.scrubNext()) {
                    std::this_thread::yield();
                }
            }
        });

        // Thread 4: DCVS / Standby maintenance advancing monotonic time, toggling pool free, running trim
        std::thread tMaint([&]() {
            uint32_t step = 0u;
            while (!stop.load(std::memory_order_acquire)) {
                ++step;
                // Advance simulated clock by 600 ms..10 s to exercise min-dwell, healthy trim, and 30 s TTL
                kmd.simNowNs.fetch_add((step % 5u == 0u) ? (10ull * kSec) : (600ull * kMs), std::memory_order_relaxed);
                // Alternate between pool pressure (256 MiB < 512 MiB) and pool healthy (1024 MiB >= 512 MiB)
                kmd.poolFreeKiB.store(((step / 4u) % 2u == 0u) ? (256u << 10) : (1024u << 10), std::memory_order_relaxed);
                const bool standby = ((step % 17u) == 0u);
                kmd.trim(standby);
                std::this_thread::yield();
            }
        });

        tComp.join();
        tApp.join();
        stop.store(true, std::memory_order_release);
        tScrub.join();
        tMaint.join();

        // Final standby drain after advancing clock past min-dwell: must cleanly reclaim every remaining slot!
        kmd.simNowNs.fetch_add(40ull * kSec, std::memory_order_relaxed);
        kmd.trim(true);
        while (kmd.scrubNext()) {}
        kmd.drainClient(2u);
        kmd.drainClient(4u);
        {
            std::lock_guard<std::mutex> g(kmd.lock);
            kmd.checkInvariantsLocked();
        }
        assert(kmd.ovfCount.load(std::memory_order_relaxed) == 0u);
        assert(kmd.ovfBytes.load(std::memory_order_relaxed) == 0ull);
        assert(kmd.createdDescs.load(std::memory_order_relaxed) > 0u);
        assert(kmd.createdDescs.load(std::memory_order_relaxed) == kmd.destroyedDescs.load(std::memory_order_relaxed));
        assert(kmd.perfOvfHits.load(std::memory_order_relaxed) > 0u);
        assert(kmd.perfOvfBgZero.load(std::memory_order_relaxed) > 0u);
        assert(kmd.totalTrimmed.load(std::memory_order_relaxed) > 0u);
    }
}

void testF202ColdBootEpssLift() {
    static_assert(kA825EpssBootLiftMaxCpuDc == 680, "boot lift trip ceiling must be 68.0 C (680 dC)");
    static_assert(kA825EpssBootLiftClearCpuDc == 640, "boot lift re-enable hysteresis must be 64.0 C (640 dC)");

    // 1. Predicate truth table with 68.0 C trip / 64.0 C re-enable hysteresis:
    //    epssMode == 1 && tier == 3 (LaunchTurbo) && bootTurboActive &&
    //    (!tsensValid || (wasLiftActive ? cpu < 680 : cpu <= 640)).
    // Early cold boot before first TSENS reading (!tsensValid): allowed while bootTurboActive == 1
    assert(tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, false, 0, false));
    assert(tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, false, 700, false));
    assert(tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, false, 700, true));
    // Active lift (wasLiftActive == true): stays ON below 68.0 C (680 dC), trips OFF at >= 68.0 C
    assert(tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 410, true));
    assert(tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 620, true));
    assert(tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 650, true));
    assert(tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 679, true));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 680, true));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 681, true));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 700, true));
    // Inactive lift (wasLiftActive == false): stays OFF across 64.1..67.9 C deadband (NO ping-pong!),
    // re-enables ONLY once CPU cools to <= 64.0 C (640 dC)!
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 680, false));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 679, false));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 670, false));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 660, false));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 650, false));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 641, false));
    assert(tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 640, false));
    assert(tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 639, false));
    assert(tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, true, true, 410, false));
    // Post-SpringBoard (bootTurboActive == 0): MUST clamp immediately even when ice cold or !tsensValid!
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, false, false, 0, true));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, false, false, 0, false));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, false, true, 400, true));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierLaunchTurbo, false, true, 550, false));
    // Non-t3 tiers (Idle / ThermalCap / ActiveEff): NEVER lifted even while cold & bootTurboActive!
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierIdle, true, true, 410, true));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierThermalCap, true, true, 410, true));
    assert(!tb376fcA825ShouldUseBootEpssLift(1u, kA825CpuTierActiveEff, true, true, 410, true));
    // Disabled / locked epssMode (0 or 2): NEVER lifted
    assert(!tb376fcA825ShouldUseBootEpssLift(0u, kA825CpuTierLaunchTurbo, true, true, 410, true));
    assert(!tb376fcA825ShouldUseBootEpssLift(2u, kA825CpuTierLaunchTurbo, true, true, 410, true));

    // 2. Realistic SM8735P 4-domain EPSS LUT row selection + strict LUT bounds + single-core skip
    // dom0 (Little, max 2016 MHz, post-boot t3=1632 MHz, boot target=1950 MHz)
    const uint32_t d0Mhz[8]   = { 364u, 614u, 979u, 1286u, 1632u, 1804u, 1939u, 2016u };
    const uint32_t d0Cores[8] = {   2u,   2u,   2u,    2u,    2u,    2u,    2u,    2u };
    const uint32_t d0Boot = tb376fcA825PickBootEpssRow(d0Mhz, d0Cores, 8u, 0u, 4u);
    assert(d0Boot == 6u && d0Mhz[d0Boot] == 1939u && d0Boot < 8u);

    // dom0 with single-core-only top row at 1939 MHz -> must skip cores==1 and pick 1804 MHz
    const uint32_t d0CoresSc[8] = { 2u, 2u, 2u, 2u, 2u, 2u, 1u, 1u };
    assert(tb376fcA825PickBootEpssRow(d0Mhz, d0CoresSc, 8u, 0u, 4u) == 5u);

    // dom1 (A720-56, max 2803 MHz, post-boot t3=2323 MHz, boot target=2750 MHz)
    const uint32_t d1Mhz[8]   = { 480u, 787u, 1286u, 1824u, 2323u, 2553u, 2726u, 2803u };
    const uint32_t d1Cores[8] = {   2u,   2u,    2u,    2u,    2u,    2u,    2u,    2u };
    const uint32_t d1Boot = tb376fcA825PickBootEpssRow(d1Mhz, d1Cores, 8u, 1u, 4u);
    assert(d1Boot == 6u && d1Mhz[d1Boot] == 2726u && d1Boot < 8u);

    // dom2 (Prime X4, max 3206 MHz, row N-2=3168 MHz, post-boot t3=2515 MHz, boot target=3150 MHz)
    const uint32_t d2Mhz[9]   = { 480u, 787u, 1363u, 1920u, 2515u, 2803u, 3091u, 3168u, 3206u };
    const uint32_t d2Cores[9] = {   1u,   1u,    1u,    1u,    1u,    1u,    1u,    1u,    1u };
    const uint32_t d2Boot = tb376fcA825PickBootEpssRow(d2Mhz, d2Cores, 9u, 2u, 4u);
    assert(d2Boot == 6u && d2Mhz[d2Boot] == 3091u && d2Boot <= 7u);
    // Even if row N-1 (peak) is <= 3150 MHz, Prime X4 MUST keep 1-step headroom (<= rows - 2)!
    const uint32_t d2LowPeak[4] = { 480u, 2515u, 3014u, 3140u };
    assert(tb376fcA825PickBootEpssRow(d2LowPeak, d2Cores, 4u, 2u, 1u) == 2u);

    // dom3 (A720-24, max 3014 MHz, post-boot t3=2323 MHz, boot target=2950 MHz)
    const uint32_t d3Mhz[8]   = { 480u, 787u, 1286u, 1824u, 2323u, 2668u, 2937u, 3014u };
    const uint32_t d3Cores[8] = {   3u,   3u,    3u,    3u,    3u,    3u,    3u,    3u };
    const uint32_t d3Boot = tb376fcA825PickBootEpssRow(d3Mhz, d3Cores, 8u, 3u, 4u);
    assert(d3Boot == 6u && d3Mhz[d3Boot] == 2937u && d3Boot < 8u);

    // Safety / bounds checks: empty LUT, out-of-range domain, corrupt >3600 MHz row, normal >= boot
    assert(tb376fcA825PickBootEpssRow(nullptr, nullptr, 0u, 0u, 0u) == 0u);
    assert(tb376fcA825PickBootEpssRow(d0Mhz, d0Cores, 0u, 0u, 4u) == 0u);
    assert(tb376fcA825PickBootEpssRow(d0Mhz, d0Cores, 8u, 4u, 4u) == 4u);
    assert(tb376fcA825PickBootEpssRow(d0Mhz, d0Cores, 8u, 4u, 99u) == 7u);
    const uint32_t badMhz[3] = { 480u, 1600u, 4000u };
    assert(tb376fcA825PickBootEpssRow(badMhz, d0Cores, 3u, 0u, 1u) == 1u);
    // Never drop below normalTurboRow even if normalTurboRow exceeds boot target
    assert(tb376fcA825PickBootEpssRow(d0Mhz, d0Cores, 8u, 0u, 7u) == 7u);

    // 3. Domain row selector & simulated cold-boot -> 62 C clamp -> SpringBoard clamp -> post-boot trace
    assert(tb376fcA825SelectEpssDomainRow(4u, 6u, 8u, true) == 6u);
    assert(tb376fcA825SelectEpssDomainRow(4u, 6u, 8u, false) == 4u);
    assert(tb376fcA825SelectEpssDomainRow(4u, 99u, 8u, true) == 4u);  // out-of-bounds bootRow falls back cleanly
    assert(tb376fcA825SelectEpssDomainRow(99u, 99u, 8u, true) == 7u);
    assert(tb376fcA825SelectEpssDomainRow(4u, 6u, 0u, true) == 0u);

    // Simulated a825ApplyCpuEpssTier cache-transition check (verifies tier==3 -> tier==3 lift drop!)
    struct SimEpss {
        uint32_t cpuTier = 0xFFFFFFFFu;
        uint8_t  bootLiftActive = 0u;
        uint32_t curRow[4] = { 0u, 0u, 0u, 0u };
        uint32_t tierRow[4][4] = {
            { 1u, 2u, 3u, 4u }, { 1u, 2u, 3u, 4u }, { 1u, 2u, 3u, 4u }, { 1u, 2u, 3u, 4u }
        };
        uint32_t bootRow[4] = { 6u, 6u, 6u, 6u };
        uint32_t rows[4] = { 8u, 8u, 9u, 8u };
        uint32_t switches = 0u;
        void apply(uint32_t tier, bool bootAct, bool tsValid, int32_t cpuDc) {
            const uint8_t prevLift = bootLiftActive;
            const uint8_t wantLift = tb376fcA825ShouldUseBootEpssLift(
                1u, tier, bootAct, tsValid, cpuDc, prevLift != 0u) ? 1u : 0u;
            if (cpuTier == tier && prevLift == wantLift) return;
            bool ch = false;
            for (uint32_t d = 0u; d < 4u; ++d) {
                const uint32_t tgt = tb376fcA825SelectEpssDomainRow(
                    tierRow[d][tier], bootRow[d], rows[d], wantLift != 0u);
                if (tgt < rows[d] && tgt != curRow[d]) {
                    curRow[d] = tgt;
                    ch = true;
                }
            }
            bootLiftActive = wantLift;
            cpuTier = tier;
            if (ch) switches++;
        }
    } sim;

    // Step A: Early boot init (!tsensValid, bootTurboActive=1, t3) -> programs bootRow=6
    sim.apply(kA825CpuTierLaunchTurbo, true, false, 0);
    assert(sim.bootLiftActive == 1u && sim.curRow[2] == 6u && sim.switches == 1u);
    // Step B: Thermal ramp 41.0 -> 62.0 -> 65.0 -> 67.9 C -> stays on bootRow=6 (0 extra MMIO switches!)
    sim.apply(kA825CpuTierLaunchTurbo, true, true, 410);
    sim.apply(kA825CpuTierLaunchTurbo, true, true, 620);
    sim.apply(kA825CpuTierLaunchTurbo, true, true, 650);
    sim.apply(kA825CpuTierLaunchTurbo, true, true, 679);
    assert(sim.bootLiftActive == 1u && sim.curRow[2] == 6u && sim.switches == 1u);
    // Step C: CPU hits 68.0 C while tier is STILL t3 -> MUST clamp immediately to normal tierRow[3]=4!
    sim.apply(kA825CpuTierLaunchTurbo, true, true, 680);
    assert(sim.bootLiftActive == 0u && sim.curRow[0] == 4u && sim.curRow[1] == 4u &&
           sim.curRow[2] == 4u && sim.curRow[3] == 4u && sim.switches == 2u);
    // Step D: Fluctuate across 65..67.9 C (thermal hysteresis band!) -> MUST NOT ping-pong! (0 extra switches!)
    const int32_t deadbandTemps[] = { 679, 670, 660, 650, 641, 665, 675, 655, 645, 670 };
    for (int32_t t : deadbandTemps) {
        sim.apply(kA825CpuTierLaunchTurbo, true, true, t);
        assert(sim.bootLiftActive == 0u && sim.curRow[2] == 4u && sim.switches == 2u);
    }
    // Step E: Cool to 64.0 C while still booting -> cleanly re-enables bootRow=6
    sim.apply(kA825CpuTierLaunchTurbo, true, true, 640);
    assert(sim.bootLiftActive == 1u && sim.curRow[2] == 6u && sim.switches == 3u);
    // Step F: Warm back into 65..67 C -> stays smoothly on bootRow=6 (0 extra switches!)
    sim.apply(kA825CpuTierLaunchTurbo, true, true, 655);
    sim.apply(kA825CpuTierLaunchTurbo, true, true, 675);
    assert(sim.bootLiftActive == 1u && sim.curRow[2] == 6u && sim.switches == 3u);
    // Step G: SpringBoard opens (bootTurboActive=0) while STILL cold (55.0 C) and STILL t3 (+6s settle)
    //         -> MUST clamp immediately back to normal tierRow[3]=4!
    sim.apply(kA825CpuTierLaunchTurbo, false, true, 550);
    assert(sim.bootLiftActive == 0u && sim.curRow[0] == 4u && sim.curRow[1] == 4u &&
           sim.curRow[2] == 4u && sim.curRow[3] == 4u && sim.switches == 4u);
    // Step H: Post-boot S2Idle t0 -> wake touch burst t3 at 40 C -> stays strictly on post-boot t3=4!
    sim.apply(kA825CpuTierIdle, false, true, 400);
    assert(sim.bootLiftActive == 0u && sim.curRow[2] == 1u);
    sim.apply(kA825CpuTierLaunchTurbo, false, true, 400);
    assert(sim.bootLiftActive == 0u && sim.curRow[2] == 4u);
}

void testDpuScanPa0RingAndOverflow() {
    uint64_t tbl[kA825MaxDpuScanPa0] = {};
    uint32_t cnt = 0u;

    // 1. Null / zero guards
    assert(!tb376fcA825HasDpuScanPa0(nullptr, 1u, 0x900000000ull));
    assert(!tb376fcA825HasDpuScanPa0(tbl, 0u, 0x900000000ull));
    assert(!tb376fcA825HasDpuScanPa0(tbl, 4u, 0ull));
    assert(!tb376fcA825RecordDpuScanPa0(nullptr, &cnt, 0x900000000ull));
    assert(!tb376fcA825RecordDpuScanPa0(tbl, nullptr, 0x900000000ull));
    assert(!tb376fcA825RecordDpuScanPa0(tbl, &cnt, 0ull));
    assert(cnt == 0u);

    // 2. Landscape (3) + Portrait (3) + back-to-Landscape (3) = 9 distinct scanout surfaces!
    //    Old non-evicting 8-slot cap dropped surface #9 forever, stalling gA825.lock at 20 Hz!
    for (uint32_t i = 0u; i < 8u; ++i) {
        const uint64_t pa = 0x880000000ull + (static_cast<uint64_t>(i + 1u) << 25);
        assert(tb376fcA825RecordDpuScanPa0(tbl, &cnt, pa));
        assert(cnt == i + 1u);
        assert(tb376fcA825HasDpuScanPa0(tbl, cnt, pa));
        // Duplicate call MUST fast-return false (no re-downgrade/stall)
        assert(!tb376fcA825RecordDpuScanPa0(tbl, &cnt, pa));
        assert(cnt == i + 1u);
    }

    // 3. 9th surface (back-to-Landscape 3rd buffer) wraps ring slot 0; all 8 latest stay resident & deduped!
    const uint64_t pa9 = 0x880000000ull + (9ull << 25);
    assert(tb376fcA825RecordDpuScanPa0(tbl, &cnt, pa9));
    assert(cnt == 9u);
    assert(tb376fcA825HasDpuScanPa0(tbl, cnt, pa9));
    assert(!tb376fcA825RecordDpuScanPa0(tbl, &cnt, pa9));  // Repeated flips of surface #9 MUST dedup!
    assert(!tb376fcA825HasDpuScanPa0(tbl, cnt, 0x880000000ull + (1ull << 25)));  // Oldest evicted cleanly
    for (uint32_t i = 1u; i < 8u; ++i) {
        const uint64_t pa = 0x880000000ull + (static_cast<uint64_t>(i + 1u) << 25);
        assert(tb376fcA825HasDpuScanPa0(tbl, cnt, pa));
    }

    // 4. Stress 32 rotations (0 OOB accesses under ASan; latest 8 always resident)
    for (uint32_t s = 10u; s <= 40u; ++s) {
        const uint64_t pa = 0x900000000ull + (static_cast<uint64_t>(s) << 25);
        assert(tb376fcA825RecordDpuScanPa0(tbl, &cnt, pa));
        assert(!tb376fcA825RecordDpuScanPa0(tbl, &cnt, pa));
    }
    for (uint32_t s = 33u; s <= 40u; ++s) {
        assert(tb376fcA825HasDpuScanPa0(tbl, cnt, 0x900000000ull + (static_cast<uint64_t>(s) << 25)));
    }

    // 5. UINT32_MAX counter wrap safety (never drops below kA825MaxDpuScanPa0)
    cnt = UINT32_MAX;
    const uint64_t paWrap = 0x980000000ull;
    assert(tb376fcA825RecordDpuScanPa0(tbl, &cnt, paWrap));
    assert(cnt == kA825MaxDpuScanPa0);
    assert(tb376fcA825HasDpuScanPa0(tbl, cnt, paWrap));
    assert(!tb376fcA825RecordDpuScanPa0(tbl, &cnt, paWrap));
}

void testMultiRunPoolPmapWcombGuard() {
    // SIGBUS (EXC_ARM_DA_ALIGN 0x101) regression:
    // Multi-run Tb376fcPoolView (grant->count >= 2) clears DEVICE_PAGER_CONTIGUOUS so XNU vm_fault
    // uses pmap_cache_attributes(pn). Only VM_WIMG_WCOMB (0x06, pmap.o) is safe for dc zva/unaligned!
    assert(tb376fcA825PmapWimgIsWcomb(0x06u));   // VM_WIMG_WCOMB
    assert(tb376fcA825PmapWimgIsWcomb(0x46u));   // VM_WIMG_WCOMB + non-WIMG high attr bit
    assert(!tb376fcA825PmapWimgIsWcomb(0x07u));  // VM_WIMG_IO (stale pmap.o -> Device-nGnRnE SIGBUS!)
    assert(!tb376fcA825PmapWimgIsWcomb(0x02u));  // VM_WIMG_COPYBACK
    assert(!tb376fcA825PmapWimgIsWcomb(0x12u));  // VM_WIMG_INNERWBACK
    assert(!tb376fcA825PmapWimgIsWcomb(0x0bu));  // VM_WIMG_WTHRU
    assert(!tb376fcA825PmapWimgIsWcomb(0x16u));  // VM_WIMG_RT
    assert(!tb376fcA825PmapWimgIsWcomb(0x26u));  // VM_WIMG_POSTED_COMBINED_REORDERED (Device-GRE SIGBUS!)
    assert(!tb376fcA825PmapWimgIsWcomb(0x27u));  // VM_WIMG_POSTED
    assert(!tb376fcA825PmapWimgIsWcomb(0x2eu));  // VM_WIMG_POSTED_REORDERED
    assert(!tb376fcA825PmapWimgIsWcomb(0x00u));
    assert(!tb376fcA825PmapWimgIsWcomb(0xffffffffu));

    // runCount == 0 always rejected
    assert(!tb376fcA825PoolRunsAllowed(0u, false));
    assert(!tb376fcA825PoolRunsAllowed(0u, true));

    // Single-run (grant->count == 1) sets DEVICE_PAGER_CONTIGUOUS -> safe on both pmap.o and pmap.o
    assert(tb376fcA825PoolRunsAllowed(1u, false));
    assert(tb376fcA825PoolRunsAllowed(1u, true));

    // Multi-run (grant->count >= 2) MUST fail-closed when pmapWcombOk == false (stale pmap.o),
    // and be permitted when pmapWcombOk == true (pmap.o verified VM_WIMG_WCOMB across all ranges).
    const uint32_t multiRuns[] = { 2u, 3u, 4u, 8u, 64u, 1024u, UINT32_MAX };
    for (uint32_t r : multiRuns) {
        assert(!tb376fcA825PoolRunsAllowed(r, false));
        assert(tb376fcA825PoolRunsAllowed(r, true));
    }
}

void testWave5cPoolBeforeOvfPriority() {
    constexpr uint64_t MiB = UINT64_C(1) << 20;
    constexpr uint64_t kHeadroom = kA825OverflowPreferPoolHeadroomBytes;
    assert(kHeadroom == 128ull * MiB);

    // 1. Exact threshold checks for 64 MiB and 80 MiB backboardd/cameracaptured transients
    assert(tb376fc_a825_ovf_should_prefer_pool(208ull * MiB, 80ull * MiB));       // exact 80 + 128 MiB -> prefer pool
    assert(tb376fc_a825_ovf_should_prefer_pool(473ull * MiB, 80ull * MiB));       // R8A #11 steady FaceTime -> prefer pool!
    assert(!tb376fc_a825_ovf_should_prefer_pool(208ull * MiB - 1ull, 80ull * MiB)); // 1 B below -> reuse ovf
    assert(!tb376fc_a825_ovf_should_prefer_pool(44ull * MiB, 80ull * MiB));       // R8A L2087 low pool -> reuse ovf
    assert(!tb376fc_a825_ovf_should_prefer_pool(0ull, 80ull * MiB));

    assert(tb376fc_a825_ovf_should_prefer_pool(192ull * MiB, 64ull * MiB));       // exact 64 + 128 MiB -> prefer pool
    assert(!tb376fc_a825_ovf_should_prefer_pool(192ull * MiB - 4096ull, 64ull * MiB));

    // 2. Zero and uint64_t overflow boundary safety
    assert(!tb376fc_a825_ovf_should_prefer_pool(UINT64_MAX, 0ull));
    assert(!tb376fc_a825_ovf_should_prefer_pool(UINT64_MAX, UINT64_MAX));
    assert(!tb376fc_a825_ovf_should_prefer_pool(UINT64_MAX, UINT64_MAX - kHeadroom + 1ull));
    assert(tb376fc_a825_ovf_should_prefer_pool(UINT64_MAX, UINT64_MAX - kHeadroom));

    // 3. End-to-end drain timeline: once pool recovers to 473 MiB (< 512 MiB healthy floor,
    //    >= 80 + 128 MiB), 80 MiB allocs prefer pool -> parked ovf slots stop resetting parkedNs
    //    -> after 30 s idle TTL, Pass 1 of tb376fcA825SelectOverflowTrimMask evicts ALL 4 slots!
    assert(tb376fc_a825_ovf_should_prefer_pool(473ull * MiB, 80ull * MiB));
    Tb376fcA825OvfSlotView slots[4] = {};
    const uint64_t tPark = UINT64_C(100000000000);
    for (uint32_t i = 0u; i < 4u; ++i) {
        slots[i] = { (i < 2u ? 80ull : 64ull) * MiB, tPark, true, true, false, false };
    }
    const uint32_t free473KiB = 473u << 10;
    assert(tb376fcA825SelectOverflowTrimMask(slots, 4u, tPark + UINT64_C(29000000000), free473KiB, false) == 0u);
    assert(tb376fcA825SelectOverflowTrimMask(slots, 4u, tPark + kA825OverflowIdleTtlNs, free473KiB, false) == 0xFu);
}

void testSecondaryOpenTurnipWait() {
    constexpr uint64_t kSec = UINT64_C(1000000000);
    constexpr uint64_t kMs  = UINT64_C(1000000);

    // 1. Turnip smoke-done marker classification
    assert(tb376fcA825IsTurnipDoneMarker(0x6fffu));
    assert(tb376fcA825IsTurnipDoneMarker(0x6ffeu));
    assert(tb376fcA825IsTurnipDoneMarker(0x6802u));
    assert(tb376fcA825IsTurnipDoneMarker(0x6803u));
    assert(!tb376fcA825IsTurnipDoneMarker(0x6800u));
    assert(!tb376fcA825IsTurnipDoneMarker(0x6801u));
    assert(!tb376fcA825IsTurnipDoneMarker(0x6814u));
    assert(!tb376fcA825IsTurnipDoneMarker(0x6c01u));
    assert(!tb376fcA825IsTurnipDoneMarker(0x7000u));
    assert(!tb376fcA825IsTurnipDoneMarker(0x0000u));

    // 2. Deadline math: min(waitStart + 5s, agxPublish + 15s), overflow-safe
    const uint64_t pub = 4ull * kSec;
    assert(tb376fcA825SecondaryOpenDeadlineNs(pub + 6ull * kSec, pub) == pub + 11ull * kSec);  // 5s caller cap
    assert(tb376fcA825SecondaryOpenDeadlineNs(pub + 10ull * kSec, pub) == pub + 15ull * kSec); // exact tie
    assert(tb376fcA825SecondaryOpenDeadlineNs(pub + 13ull * kSec, pub) == pub + 15ull * kSec); // 15s publish cap (2s left)
    assert(tb376fcA825SecondaryOpenDeadlineNs(pub + 16ull * kSec, pub) == pub + 15ull * kSec); // already past cap
    assert(tb376fcA825SecondaryOpenDeadlineNs(pub + 20ull * kSec, 0ull) == pub + 25ull * kSec); // publish==0 fallback
    assert(tb376fcA825SecondaryOpenDeadlineNs(UINT64_MAX - 10ull, 0ull) == UINT64_MAX);
    assert(tb376fcA825SecondaryOpenDeadlineNs(UINT64_MAX - 10ull, UINT64_MAX - 5ull) == UINT64_MAX);

    // 3. Sleep-ms rounding & bounds
    assert(tb376fcA825SecondaryOpenSleepMs(1000ull, 1000ull) == 0u);
    assert(tb376fcA825SecondaryOpenSleepMs(1001ull, 1000ull) == 0u);
    assert(tb376fcA825SecondaryOpenSleepMs(0ull, 1ull) == 1u);
    assert(tb376fcA825SecondaryOpenSleepMs(0ull, 999999ull) == 1u);
    assert(tb376fcA825SecondaryOpenSleepMs(0ull, 1000000ull) == 1u);
    assert(tb376fcA825SecondaryOpenSleepMs(0ull, 1000001ull) == 2u);
    assert(tb376fcA825SecondaryOpenSleepMs(0ull, 5ull * kSec) == 5000u);
    assert(tb376fcA825SecondaryOpenSleepMs(0ull, 20ull * kSec) == 5000u);
    assert(tb376fcA825SecondaryOpenSleepMs(0ull, UINT64_MAX) == 5000u);

    // 4. Deterministic state machine: already done -> immediate no-sleep pass
    {
        bool done = true;
        uint32_t sleeps = 0u, wakes = 0u;
        const auto r = tb376fcA825WaitForTurnipSmokeLocked(
            &done, pub,
            [&]() { return pub + 6ull * kSec; },
            [&](uint32_t) { ++sleeps; },
            [&]() { ++wakes; });
        assert(!r.waited && r.smokeDone && !r.forcedTimeout && r.waitedMs == 0ull);
        assert(sleeps == 0u && wakes == 0u && done);
    }

    // 5. Deterministic state machine: spurious wake @ +10ms, then Turnip 0x6802 @ +42ms
    {
        bool done = false;
        uint64_t fakeNow = pub + 6ull * kSec;
        uint32_t sleeps = 0u, wakes = 0u;
        std::vector<uint32_t> sleepReq;
        const auto r = tb376fcA825WaitForTurnipSmokeLocked(
            &done, pub,
            [&]() { return fakeNow; },
            [&](uint32_t ms) {
                sleepReq.push_back(ms);
                ++sleeps;
                if (sleeps == 1u) {
                    fakeNow += 10ull * kMs; // spurious wakeup, done still false
                } else {
                    fakeNow += 32ull * kMs; // compositor completed Turnip smoke
                    done = true;
                }
            },
            [&]() { ++wakes; });
        assert(r.waited && r.smokeDone && !r.forcedTimeout && r.waitedMs == 42ull);
        assert(sleeps == 2u && wakes == 0u && done);
        assert(sleepReq.size() == 2u && sleepReq[0] == 5000u && sleepReq[1] == 4990u);
    }

    // 6. Deterministic state machine: 5s per-caller timeout fallback sets done=true & wakes all
    {
        bool done = false;
        uint64_t fakeNow = pub + 6ull * kSec;
        uint32_t sleeps = 0u, wakes = 0u;
        const auto r = tb376fcA825WaitForTurnipSmokeLocked(
            &done, pub,
            [&]() { return fakeNow; },
            [&](uint32_t ms) {
                assert(ms == 5000u);
                ++sleeps;
                fakeNow += static_cast<uint64_t>(ms) * kMs;
            },
            [&]() { ++wakes; });
        assert(r.waited && !r.smokeDone && r.forcedTimeout && r.waitedMs == 5000ull);
        assert(sleeps == 1u && wakes == 1u && done);
    }

    // 7. Deterministic state machine: late arrival (+13s) capped by 15s post-publish deadline (2s wait)
    {
        bool done = false;
        uint64_t fakeNow = pub + 13ull * kSec;
        uint32_t sleeps = 0u, wakes = 0u;
        const auto r = tb376fcA825WaitForTurnipSmokeLocked(
            &done, pub,
            [&]() { return fakeNow; },
            [&](uint32_t ms) {
                assert(ms == 2000u);
                ++sleeps;
                fakeNow += static_cast<uint64_t>(ms) * kMs;
            },
            [&]() { ++wakes; });
        assert(r.waited && !r.smokeDone && r.forcedTimeout && r.waitedMs == 2000ull);
        assert(sleeps == 1u && wakes == 1u && done);
    }

    // 8. Deterministic state machine: arrival past 15s post-publish cap -> immediate fallback (0 sleeps)
    {
        bool done = false;
        uint32_t sleeps = 0u, wakes = 0u;
        const auto r = tb376fcA825WaitForTurnipSmokeLocked(
            &done, pub,
            [&]() { return pub + 16ull * kSec; },
            [&](uint32_t) { ++sleeps; },
            [&]() { ++wakes; });
        assert(!r.waited && !r.smokeDone && r.forcedTimeout && r.waitedMs == 0ull);
        assert(sleeps == 0u && wakes == 1u && done);
    }

    // 9. Real multi-threaded ASan+UBSan concurrency test:
    //    Two early secondary clients (cameracaptured + mediaserverd) block cleanly on gMarkerLock
    //    without deadlock while compositor (backboardd) acquires lock, logs non-done markers,
    //    then posts 0x6802 -> sets turnipDone=true + notify_all -> BOTH wake & open cleanly!
    {
        std::mutex markerLk;
        std::condition_variable cv;
        bool turnipDone = false;
        std::atomic<uint32_t> sleepingWaiters{0u};
        const auto tBase = std::chrono::steady_clock::now();
        auto monoNs = [&]() -> uint64_t {
            const auto d = std::chrono::steady_clock::now() - tBase;
            return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(d).count()) + 10ull * kSec;
        };
        const uint64_t agxPubNs = monoNs();

        Tb376fcA825SecondaryWaitResult resCam{}, resMedia{};
        auto runSecondary = [&](Tb376fcA825SecondaryWaitResult *out) {
            std::unique_lock<std::mutex> lk(markerLk);
            *out = tb376fcA825WaitForTurnipSmokeLocked(
                &turnipDone,
                agxPubNs,
                monoNs,
                [&](uint32_t sleepMs) {
                    sleepingWaiters.fetch_add(1u, std::memory_order_acq_rel);
                    cv.wait_for(lk, std::chrono::milliseconds(sleepMs));
                },
                [&]() { cv.notify_all(); });
        };

        std::thread tCam(runSecondary, &resCam);
        std::thread tMedia(runSecondary, &resMedia);

        // Wait until both secondary threads have entered wait_for (proving lock is released!)
        while (sleepingWaiters.load(std::memory_order_acquire) < 2u) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        // Simulate backboardd sending non-terminal markers (0x6800, 0x6814) then 0x6802!
        {
            std::lock_guard<std::mutex> lk(markerLk);
            assert(!tb376fcA825IsTurnipDoneMarker(0x6800u));
            assert(!tb376fcA825IsTurnipDoneMarker(0x6814u));
            assert(!turnipDone);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        {
            std::lock_guard<std::mutex> lk(markerLk);
            if (tb376fcA825IsTurnipDoneMarker(0x6802u) && !turnipDone) {
                turnipDone = true;
                cv.notify_all();
            }
        }

        tCam.join();
        tMedia.join();
        assert(turnipDone);
        assert(resCam.waited && resCam.smokeDone && !resCam.forcedTimeout && resCam.waitedMs >= 15ull);
        assert(resMedia.waited && resMedia.smokeDone && !resMedia.forcedTimeout && resMedia.waitedMs >= 15ull);
    }

    // 10. Real multi-threaded timeout fallback test (no compositor -> ~60 ms publish-cap expiry)
    {
        std::mutex markerLk;
        std::condition_variable cv;
        bool turnipDone = false;
        uint32_t timeoutWakes = 0u;
        const auto tBase = std::chrono::steady_clock::now();
        auto monoNs = [&]() -> uint64_t {
            const auto d = std::chrono::steady_clock::now() - tBase;
            return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(d).count()) + 20ull * kSec;
        };
        // Set agxPublishNs such that agxPublishNs + 15s == now + 60ms
        const uint64_t agxPubNs = monoNs() + 60ull * kMs - kA825SecondaryOpenPublishCapNs;

        std::unique_lock<std::mutex> lk(markerLk);
        const auto r = tb376fcA825WaitForTurnipSmokeLocked(
            &turnipDone,
            agxPubNs,
            monoNs,
            [&](uint32_t sleepMs) {
                assert(sleepMs >= 1u && sleepMs <= 70u);
                cv.wait_for(lk, std::chrono::milliseconds(sleepMs));
            },
            [&]() {
                ++timeoutWakes;
                cv.notify_all();
            });
        assert(turnipDone);
        assert(r.waited && !r.smokeDone && r.forcedTimeout && r.waitedMs >= 50ull && r.waitedMs < 1000ull);
        assert(timeoutWakes == 1u);
    }
}

void testCamPaceAndTier2Bw11() {
    static constexpr uint64_t kMs = UINT64_C(1000000);
    static_assert(kA825CamPaceActiveWindowNs == 250ull * kMs, "camPace active window must be 250 ms");
    static_assert(kA825CamPaceWaitTimeoutMs == 45u, "camPace bounded wait must be 45 ms");

    // 1. Camera-Active Compositor Submit Pacing (tb376fcA825ShouldPaceCompSubmit):
    //    - Active camera (lastBgSubmitNs within 250 ms) + compositor IB submit + unretired prevFence -> true!
    const uint64_t bgNs = 10000ull * kMs;
    assert(tb376fcA825ShouldPaceCompSubmit(true, true, 12u, bgNs + 33ull * kMs, bgNs, 5520u, 5519u));
    //    - Exact 250 ms boundary -> true; 250 ms + 1 ns -> false (idle UI fast-path!)
    assert(tb376fcA825ShouldPaceCompSubmit(true, true, 12u, bgNs + 250ull * kMs, bgNs, 5520u, 5519u));
    assert(!tb376fcA825ShouldPaceCompSubmit(true, true, 12u, bgNs + 250ull * kMs + 1ull, bgNs, 5520u, 5519u));
    //    - Kill-switch tb376fc-gpu-cam-pace=0 -> false!
    assert(!tb376fcA825ShouldPaceCompSubmit(false, true, 12u, bgNs + 10ull * kMs, bgNs, 5520u, 5519u));
    //    - Non-compositor submit (cameracaptured/avconferenced) NEVER paced!
    assert(!tb376fcA825ShouldPaceCompSubmit(true, false, 4u, bgNs + 10ull * kMs, bgNs, 5520u, 5519u));
    //    - 0-IB NOP/fence-only submit NEVER paced!
    assert(!tb376fcA825ShouldPaceCompSubmit(true, true, 0u, bgNs + 10ull * kMs, bgNs, 5520u, 5519u));
    //    - Zero prevCompFence or zero lastBgSubmitNs -> false!
    assert(!tb376fcA825ShouldPaceCompSubmit(true, true, 12u, bgNs + 10ull * kMs, bgNs, 0u, 5519u));
    assert(!tb376fcA825ShouldPaceCompSubmit(true, true, 12u, bgNs + 10ull * kMs, 0ull, 5520u, 5519u));
    //    - Monotonic clock skew guard (nowNs < lastBgSubmitNs) -> false (no underflow!)
    assert(!tb376fcA825ShouldPaceCompSubmit(true, true, 12u, bgNs - 1ull, bgNs, 5520u, 5519u));
    //    - Already retired prevCompFence (obs == prev or obs > prev) -> false!
    assert(!tb376fcA825ShouldPaceCompSubmit(true, true, 12u, bgNs + 10ull * kMs, bgNs, 5520u, 5520u));
    assert(!tb376fcA825ShouldPaceCompSubmit(true, true, 12u, bgNs + 10ull * kMs, bgNs, 5520u, 5523u));
    //    - 32-bit fence wrap-around safety (signed difference!)
    assert(tb376fcA825ShouldPaceCompSubmit(true, true, 12u, bgNs + 10ull * kMs, bgNs, 2u, 0xFFFFFFFEu));
    assert(!tb376fcA825ShouldPaceCompSubmit(true, true, 12u, bgNs + 10ull * kMs, bgNs, 0xFFFFFFFEu, 2u));

    // 2. Tier-2 GPU Thermal Cap BW 11 Preservation (OPP 5 / 688 MHz):
    //    Heavy DRAM-bound backboardd (~957 MB/frame) retains BW 11 across sustained ticks at gpu=81 C
    //    AND at cpu=84 C / gpu=80 C, while light frames still drop to BW 7 and gpu=83 C still enforces OPP 3 / BW 6!
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};
        auto mk = [&](uint64_t ms, uint32_t gpuUs, bool heavy, int32_t cD, int32_t gD, int32_t pD) {
            Tb376fcA825SmoothGovInput in{};
            in.nowNs = ms * kMs;
            in.gpuBusy = true;
            in.recentGpuUs = gpuUs;
            in.heavyCompHint = heavy;
            in.tsensValid = true;
            in.tsensCpuDeciC = cD;
            in.tsensGpuDeciC = gD;
            in.tsensMaxDeciC = pD;
            in.idleOppFloor = 1u;
            in.idleBwFloor = 3u;
            return in;
        };

        // Sustained 5 ticks at gpu=76 C (heavy FaceTime compositor) -> MUST hold OPP 6 / BW 11 every single tick!
        for (uint64_t tick = 0u; tick < 5u; ++tick) {
            const auto in = mk(1000u + tick * 20u, 24000u, true, 740, 760, 760);
            tb376fcA825EvalSmoothGovP14(&st, &in, 0u, 200u, &out);
            assert(out.gpuThermalCapped && !out.gpuThermalStep5 && !out.severeThermal);
            assert(out.tgtOpp == 6u && out.tgtBw == 11u && out.cpuTier == 2u);
        }

        // Transient light tick at gpu=76 C holds steady OPP 6 / BW 11 (zero HFI vote storm),
        // then sustained light frames (rollingBusyUs decay + 550 ms hold) drop cleanly
        // to cool OPP 5 / BW 7 (no wasted DDR power!).
        {
            const auto inLight = mk(1100u, 1500u, false, 740, 760, 760);
            tb376fcA825EvalSmoothGovP14(&st, &inLight, 0u, 200u, &out);
            assert(out.gpuThermalCapped && !out.severeThermal);
            assert(out.tgtOpp == 6u && out.tgtBw == 11u);
            for (uint64_t step = 1u; step <= 80u; ++step) {
                const auto inSustLight = mk(1100u + step * 20u, 1500u, false, 740, 760, 760);
                tb376fcA825EvalSmoothGovP14(&st, &inSustLight, 0u, 200u, &out);
            }
            assert(out.gpuThermalCapped && !out.severeThermal);
            assert(out.tgtOpp == 5u && out.tgtBw == 7u);
        }

        // cpu=80 C, gpu=75 C, pkg=80 C -> OPP 7 (873 MHz) / BW 11 + CPU t1; gpu=79 C -> OPP 3 / BW 6!
        {
            Tb376fcA825SmoothGovState stFt{};
            for (uint64_t tick = 0u; tick < 3u; ++tick) {
                const auto inFt = mk(2000u + tick * 20u, 24000u, true, 800, 750, 800);
                tb376fcA825EvalSmoothGovP14(&stFt, &inFt, 0u, 200u, &out);
                assert(out.cpuSevereThermal && out.gpuThermalStep7 && !out.severeThermal);
                assert(out.tgtOpp == 7u && out.tgtBw == 11u && out.cpuTier == 1u);
            }
            // Balanced hard severe envelope: gpu=79 C MUST hard-cap to OPP 3 / BW 6 + CPU t1!
            const auto inSev = mk(2060u, 24000u, true, 730, 790, 790);
            tb376fcA825EvalSmoothGovP14(&stFt, &inSev, 0u, 200u, &out);
            assert(out.severeThermal && out.tgtOpp == 3u && out.tgtBw == 6u && out.cpuTier == 1u);
        }
    }
}

void testTouchActiveIdGuard() {
    // 1. Null / zero / bounds-clamp checks
    assert(tb376fcA825CountActiveTouches(0u, nullptr, 10u) == 0u);
    assert(tb376fcA825CountActiveTouches(3u, nullptr, 10u) == 0u);
    const int fullIds[10] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10 };
    assert(tb376fcA825CountActiveTouches(10u, fullIds, 0u) == 0u);
    assert(tb376fcA825CountActiveTouches(99u, fullIds, 10u) == 10u);
    assert(tb376fcA825CountActiveTouches(10u, fullIds, 4u) == 4u);

    // 2. Novatek finger-up / palm-cancel regression: native_touch_count == 1 with ids[0] == 0
    const int liftedIds[10] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    assert(tb376fcA825CountActiveTouches(1u, liftedIds, kA825MaxTouchSlots) == 0u);
    assert(tb376fcA825CountActiveTouches(4u, liftedIds, kA825MaxTouchSlots) == 0u);

    // 3. Multi-touch partial lift: slot 0 lifted (id=0), slot 1 still down (id=2)
    const int partialIds[10] = { 0, 2, 0, 0, 0, 0, 0, 0, 0, 0 };
    assert(tb376fcA825CountActiveTouches(2u, partialIds, kA825MaxTouchSlots) == 1u);

    // 4. Touch-activity predicate: down, stationary hold, stylus seq bump, and post-lift idle
    assert(tb376fcA825IsTouchActive(12u, 10u, 1u));   // touch-down
    assert(tb376fcA825IsTouchActive(12u, 12u, 1u));   // stationary finger hold
    assert(tb376fcA825IsTouchActive(14u, 12u, 0u));   // stylus activity or lift-edge seq tick
    assert(!tb376fcA825IsTouchActive(14u, 14u, 0u));  // post-lift idle (count=1, ids={0})

    // 5. End-to-end DCVS + awake Mode 2A IFPC sequence across Novatek finger-up
    Tb376fcA825SmoothGovState gov{};
    gov.curOpp = 5u;
    gov.curBw = 7u;
    Tb376fcA825SmoothGovOutput govOut{};
    Tb376fcA825IfpcState ifpc{};
    ifpc.mode = kA825IfpcModeSlumber;
    ifpc.oobHeld = 1u;
    MockGpuHw hw{};
    hw.atomicOobHeld = true;
    auto ops = hw.ops();

    auto step = [&](uint64_t tMs, uint32_t curSeq, uint32_t &lastSeq,
                    uint32_t rawCnt, const int *ids, uint32_t &ifpcIdleMs, uint32_t dtMs) {
        const uint32_t act = tb376fcA825CountActiveTouches(rawCnt, ids, kA825MaxTouchSlots);
        const bool tAct = tb376fcA825IsTouchActive(curSeq, lastSeq, act);
        lastSeq = curSeq;
        Tb376fcA825SmoothGovInput in{};
        in.nowNs = tMs * UINT64_C(1000000);
        in.touchActive = tAct;
        in.gpuBusy = false;
        in.tsensValid = true;
        in.tsensMaxDeciC = 480;
        in.tsensCpuDeciC = 480;
        in.tsensGpuDeciC = 460;
        in.idleOppFloor = 1u;
        in.idleBwFloor = 3u;
        tb376fcA825EvalSmoothGovP14(&gov, &in, 0u, 200u, &govOut);
        if (tAct) {
            ifpcIdleMs = 0u;
            if (!ifpc.oobHeld) {
                uint32_t rOpp = 0u, rBw = 0u;
                assert(tb376fcA825IfpcEnsureAwake(&ifpc, &ops, true, &rOpp, &rBw) == 0);
            }
        } else {
            ifpcIdleMs += dtMs;
            if (ifpcIdleMs >= kA825IfpcIdleGraceAwakeMs && ifpc.oobHeld) {
                uint32_t vOpp = govOut.tgtOpp, vBw = govOut.tgtBw;
                const auto rc = tb376fcA825IfpcTryEnterIdle(
                    &ifpc, &ops, 0u, 10u, 10u, 10u, false, false, ifpcIdleMs,
                    govOut.tgtOpp, govOut.tgtBw, 1u, 3u, &vOpp, &vBw);
                assert(rc == kA825IfpcIdleEnteredOobRelease);
            }
        }
    };

    const int downIds[10] = { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    uint32_t lastSeq = 10u;
    uint32_t ifpcIdleMs = 0u;

    // Touch down + stationary hold at cool temps climbs to balanced OPP 8 / BW 11 and holds OOB_GPU=1
    step(1000u, 12u, lastSeq, 1u, downIds, ifpcIdleMs, 20u);
    assert(govOut.tgtOpp == 8u && govOut.tgtBw == 11u && ifpc.oobHeld == 1u);
    step(1020u, 12u, lastSeq, 1u, downIds, ifpcIdleMs, 20u);
    assert(govOut.tgtOpp == 8u && govOut.tgtBw == 11u && ifpc.oobHeld == 1u);

    // Novatek finger-up: seq advances to 14, rawCount stays 1, ids[0] becomes 0
    step(1040u, 14u, lastSeq, 1u, liftedIds, ifpcIdleMs, 20u);
    assert(govOut.tgtOpp == 8u && ifpcIdleMs == 0u);  // lift-edge tick stays active

    // Subsequent awake idle ticks with stale native_touch_count == 1, ids[0] == 0:
    // transitions down cleanly at 250..499 ms (OPP 8 / BW 9), cools unconditionally to OPP 1 / BW 3
    // at >= 500 ms, and releases OOB_GPU after awake IFPC grace!
    for (uint32_t t = 1060u; t <= 1300u; t += 20u) {
        step(t, 14u, lastSeq, 1u, liftedIds, ifpcIdleMs, 20u);
    }
    assert(govOut.tgtOpp == 8u && govOut.tgtBw == 9u && ifpc.oobHeld == 1u);

    for (uint32_t t = 1320u; t <= 1560u; t += 20u) {
        step(t, 14u, lastSeq, 1u, liftedIds, ifpcIdleMs, 20u);
    }
    assert(govOut.tgtOpp == 1u && govOut.tgtBw == 3u && govOut.cpuTier == 0u && ifpc.oobHeld == 1u);

    for (uint32_t t = 1580u; t <= 2600u; t += 20u) {
        step(t, 14u, lastSeq, 1u, liftedIds, ifpcIdleMs, 20u);
    }
    assert(ifpc.oobHeld == 0u && !hw.atomicOobHeld && ifpc.oobReleaseCount == 1u);

    // Next touch-down wakes GPU immediately and boosts back to OPP 8 / BW 11
    step(2620u, 16u, lastSeq, 1u, downIds, ifpcIdleMs, 20u);
    assert(ifpc.oobHeld == 1u && hw.atomicOobHeld && govOut.tgtOpp == 8u && govOut.tgtBw == 11u && ifpcIdleMs == 0u);
}

void testAppExecCpuLaunchBoost() {
    Tb376fcA825SmoothGovState st{};
    Tb376fcA825SmoothGovOutput out{};

    auto mkIn = [](uint64_t ms, uint32_t execSeq, int32_t cpuDc, int32_t gpuDc, int32_t pkgDc) {
        Tb376fcA825SmoothGovInput in{};
        in.nowNs = ms * 1000000ull;
        in.tsensValid = true;
        in.tsensCpuDeciC = cpuDc;
        in.tsensGpuDeciC = gpuDc;
        in.tsensMaxDeciC = pkgDc;
        in.idleOppFloor = 1u;
        in.idleBwFloor = 3u;
        in.appExecSeq = execSeq;
        return in;
    };

    // Baseline idle (post-boot, GPU idle > 500 ms) drops CPU to t0 and GPU to OPP 1
    Tb376fcA825SmoothGovInput in0 = mkIn(300000ull, 0u, 450, 440, 460);
    tb376fcA825EvalSmoothGovP14(&st, &in0, 0u, 200u, &out);
    Tb376fcA825SmoothGovInput in1 = mkIn(300500ull, 0u, 450, 440, 460);
    tb376fcA825EvalSmoothGovP14(&st, &in1, 0u, 200u, &out);
    assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == 0u && st.appExecBoostMs == 0u);

    // Stock app execve() (e.g. Preferences cold launch) while GPU stays idle:
    // CPU jumps immediately to t3 (LaunchTurbo) while GPU remains at OPP 1 / BW 3!
    Tb376fcA825SmoothGovInput inExec = mkIn(300520ull, 1u, 450, 440, 460);
    tb376fcA825EvalSmoothGovP14(&st, &inExec, 0u, 200u, &out);
    assert(st.lastAppExecSeq == 1u && st.appExecBoostMs == kA825GovAppExecBoostMs);
    assert(out.cpuTier == 3u && out.tgtOpp == 1u && out.tgtBw == 3u);

    // Hold across 4000 ms of GPU-idle CPU-bound startup (t3 when cool)
    uint64_t curMs = 300520ull;
    for (uint32_t step = 0u; step < 8u; ++step) {
        curMs += 500ull;
        Tb376fcA825SmoothGovInput inHold = mkIn(curMs, 1u, 480, 440, 480);
        tb376fcA825EvalSmoothGovP14(&st, &inHold, 0u, 200u, &out);
        assert(out.cpuTier == 3u && out.tgtOpp == 1u && out.tgtBw == 3u);
    }
    assert(st.appExecBoostMs == 500u);

    // Thermal guard still strictly bounds app-exec boost:
    //   CPU >= 72 C -> turboThermalBlocked -> t2 (ActiveEff); CPU >= 80 C -> t1 (ThermalCap)
    curMs += 200ull;
    Tb376fcA825SmoothGovInput inWarm = mkIn(curMs, 1u, 730, 500, 730);
    tb376fcA825EvalSmoothGovP14(&st, &inWarm, 0u, 200u, &out);
    assert(out.turboThermalBlocked && out.cpuTier == 2u && out.tgtOpp == 1u);

    curMs += 200ull;
    Tb376fcA825SmoothGovInput inHot = mkIn(curMs, 1u, 805, 500, 805);
    tb376fcA825EvalSmoothGovP14(&st, &inHot, 0u, 200u, &out);
    assert(out.thermalCapped && out.cpuTier == 1u && out.tgtOpp == 1u);

    // After 4500 ms total elapsed, boost expires and CPU returns to t0 IDLE
    curMs += 200ull;
    Tb376fcA825SmoothGovInput inExp = mkIn(curMs, 1u, 450, 440, 460);
    tb376fcA825EvalSmoothGovP14(&st, &inExp, 0u, 200u, &out);
    assert(st.appExecBoostMs == 0u);
    curMs += 20ull;
    Tb376fcA825SmoothGovInput inPost = mkIn(curMs, 1u, 450, 440, 460);
    tb376fcA825EvalSmoothGovP14(&st, &inPost, 0u, 200u, &out);
    assert(out.cpuTier == 0u && out.tgtOpp == 1u && out.tgtBw == 3u);

    // S2Idle immediately clears active app-exec boost AND absorbs background execs during sleep
    curMs += 20ull;
    Tb376fcA825SmoothGovInput inExec2 = mkIn(curMs, 2u, 450, 440, 460);
    tb376fcA825EvalSmoothGovP14(&st, &inExec2, 0u, 200u, &out);
    assert(out.cpuTier == 3u && st.appExecBoostMs == kA825GovAppExecBoostMs);

    curMs += 20ull;
    Tb376fcA825SmoothGovInput inSleep = mkIn(curMs, 3u, 450, 440, 460);
    tb376fcA825EvalSmoothGovP14(&st, &inSleep, 2u, 200u, &out);
    assert(out.cpuTier == 0u && out.tgtOpp == 1u && st.appExecBoostMs == 0u && st.lastAppExecSeq == 3u);

    // Waking later without a new exec does NOT replay the sleep-absorbed exec
    curMs += 500ull;
    Tb376fcA825SmoothGovInput inAwakeNoExec = mkIn(curMs, 3u, 450, 440, 460);
    tb376fcA825EvalSmoothGovP14(&st, &inAwakeNoExec, 0u, 200u, &out);
    assert(st.appExecBoostMs == 0u && out.cpuTier == 0u && out.tgtOpp == 1u);
}

void testAppExecWarmGraceAndPeakDieGuard() {
    static_assert(kA825GovAppExecWarmGraceMs == 1500u, "warm app-launch grace must be 1500 ms");
    static_assert(kA825GovAppExecWarmCooldownMs == 8000u, "warm app-launch cooldown must be 8000 ms");
    static_assert(kA825ThmAppExecGraceMaxCpuDc == 775, "warm grace CPU ceiling must be 775 dC");
    static_assert(kA825ThmAppExecGraceMaxGpuDc == 750, "warm grace GPU ceiling must be 750 dC");
    static_assert(kA825ThmPeakDieGuardCpuDc == 780, "peak-die guard CPU ceiling must be 780 dC");
    static_assert(kA825ThmCpuCapOnDc == 750, "CPU soft cap engage must remain 750 dC");
    static_assert(kA825ThmCpuCapOffDc == 725, "CPU soft cap release must remain 725 dC");
    static_assert(kA825ThmCpuHardReliefOnDc == 825, "CPU hard relief engage must be 825 dC");
    static_assert(kA825ThmCpuHardReliefOffDc == 805, "CPU hard relief release must be 805 dC");
    static_assert(kA825ThmSevereOnDc == 790, "GPU severe ladder must remain 790 dC");

    auto mkIn = [](uint64_t ms, uint32_t execSeq, bool gpuBusy, bool bootTurbo, bool launchTurbo,
                   int32_t cpuDc, int32_t gpuDc, int32_t pkgDc) {
        Tb376fcA825SmoothGovInput in{};
        in.nowNs = ms * 1000000ull;
        in.gpuBusy = gpuBusy;
        in.bootTurboActive = bootTurbo;
        in.launchTurboActive = launchTurbo;
        in.tsensValid = true;
        in.tsensCpuDeciC = cpuDc;
        in.tsensGpuDeciC = gpuDc;
        in.tsensMaxDeciC = pkgDc;
        in.idleOppFloor = 1u;
        in.idleBwFloor = 3u;
        in.appExecSeq = execSeq;
        return in;
    };

    // 1. Active warm grace when GPU idle & cpu < 77.5 C && gpu < 75.0 C; strict <= 1500 ms cutoff!
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};

        // Latch soft thermalCapped at 75.5 C, then settle warm at 74.5 C CPU / 72.0 C GPU while idle
        auto inHeat = mkIn(400000ull, 0u, true, false, false, 755, 720, 755);
        tb376fcA825EvalSmoothGovP14(&st, &inHeat, 0u, 200u, &out);
        assert(out.thermalCapped && !out.cpuSevereThermal && !out.severeThermal && out.cpuTier == 1u);

        auto inIdle1 = mkIn(400500ull, 0u, false, false, false, 745, 720, 745);
        tb376fcA825EvalSmoothGovP14(&st, &inIdle1, 0u, 200u, &out);
        assert(out.thermalCapped && out.cpuTier == 0u && out.tgtOpp == 1u);

        // App execve() fires while warm & GPU idle: grants t2 (1824 MHz, NEVER t3), GPU stays OPP 1
        auto inExec = mkIn(400520ull, 1u, false, false, false, 745, 720, 745);
        tb376fcA825EvalSmoothGovP14(&st, &inExec, 0u, 200u, &out);
        assert(out.thermalCapped && out.cpuTier == 2u && out.tgtOpp == 1u && out.tgtBw == 3u);
        assert(st.appExecWarmGraceMs == kA825GovAppExecWarmGraceMs);
        assert(st.appExecWarmCooldownMs == kA825GovAppExecWarmCooldownMs);

        // Upper inclusive safe boundary (77.4 C CPU, 74.9 C GPU) inside 1500 ms -> still t2!
        auto inEdge = mkIn(401020ull, 1u, false, false, false, 774, 749, 774);
        tb376fcA825EvalSmoothGovP14(&st, &inEdge, 0u, 200u, &out);
        assert(out.thermalCapped && out.cpuTier == 2u && st.appExecWarmGraceMs == 1000u);

        // At +1480 ms elapsed (graceMs = 20 ms remaining): still t2
        auto inAlmostEnd1 = mkIn(401520ull, 1u, false, false, false, 750, 725, 750);
        tb376fcA825EvalSmoothGovP14(&st, &inAlmostEnd1, 0u, 200u, &out);
        assert(out.cpuTier == 2u && st.appExecWarmGraceMs == 500u);
        auto inAlmostEnd2 = mkIn(402000ull, 1u, false, false, false, 750, 725, 750);
        tb376fcA825EvalSmoothGovP14(&st, &inAlmostEnd2, 0u, 200u, &out);
        assert(out.cpuTier == 2u && st.appExecWarmGraceMs == 20u);

        // At +1500 ms elapsed (graceMs = 0): cut off immediately to t1 even while appExecBoostMs > 0!
        auto inCutoff = mkIn(402020ull, 1u, false, false, false, 750, 725, 750);
        tb376fcA825EvalSmoothGovP14(&st, &inCutoff, 0u, 200u, &out);
        assert(st.appExecWarmGraceMs == 0u && st.appExecBoostMs > 0u);
        assert(out.thermalCapped && out.cpuTier == 1u && out.tgtOpp == 1u);
    }

    // 2. Hard gate rejections: gpuBusy, cpu >= 77.5 C, gpu >= 75.0 C, cpuSevere, severeThermal, !tsensValid, bootTurbo
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};
        auto inHeat = mkIn(500000ull, 0u, true, false, false, 755, 720, 755);
        tb376fcA825EvalSmoothGovP14(&st, &inHeat, 0u, 200u, &out);
        assert(out.thermalCapped);

        // 2a. Blocked when gpuBusy == true; resumes t2 once GPU goes idle inside 1500 ms window
        auto inBusy = mkIn(500020ull, 1u, true, false, false, 750, 720, 750);
        tb376fcA825EvalSmoothGovP14(&st, &inBusy, 0u, 200u, &out);
        assert(out.cpuTier == 1u && st.appExecWarmGraceMs == kA825GovAppExecWarmGraceMs);

        auto inIdleOk = mkIn(500120ull, 1u, false, false, false, 750, 720, 750);
        tb376fcA825EvalSmoothGovP14(&st, &inIdleOk, 0u, 200u, &out);
        assert(out.cpuTier == 2u && st.appExecWarmCooldownMs == kA825GovAppExecWarmCooldownMs);

        // 2b. Blocked at cpu == 77.5 C (775 dC)
        auto inCpu775 = mkIn(500140ull, 1u, false, false, false, 775, 720, 775);
        tb376fcA825EvalSmoothGovP14(&st, &inCpu775, 0u, 200u, &out);
        assert(out.cpuTier == 1u);

        // 2c. Blocked at gpu == 75.0 C (750 dC)
        auto inGpu750 = mkIn(500160ull, 1u, false, false, false, 745, 750, 750);
        tb376fcA825EvalSmoothGovP14(&st, &inGpu750, 0u, 200u, &out);
        assert(out.cpuTier == 1u);

        // 2d. Fail-closed when !tsensValid
        auto inInvalid = mkIn(500180ull, 1u, false, false, false, 745, 720, 745);
        inInvalid.tsensValid = false;
        tb376fcA825EvalSmoothGovP14(&st, &inInvalid, 0u, 200u, &out);
        assert(out.cpuTier == 1u);

        // 2e. Blocked when cpuSevereThermal is latched (79.0 C -> cools to 77.0 C > 76.5 C clear)
        auto inCpuSev = mkIn(500200ull, 1u, false, false, false, 790, 720, 790);
        tb376fcA825EvalSmoothGovP14(&st, &inCpuSev, 0u, 200u, &out);
        assert(out.cpuSevereThermal && out.cpuTier == 1u);
        auto inCpuSevHold = mkIn(500220ull, 1u, false, false, false, 770, 720, 770);
        tb376fcA825EvalSmoothGovP14(&st, &inCpuSevHold, 0u, 200u, &out);
        assert(out.cpuSevereThermal && out.cpuTier == 1u);

        // 2f. Blocked when severeThermal (79.0 C GPU) is latched (never raises 79 C GPU ladder)
        Tb376fcA825SmoothGovState stSev{};
        auto inGpuSev = mkIn(510000ull, 0u, true, false, false, 755, 790, 790);
        tb376fcA825EvalSmoothGovP14(&stSev, &inGpuSev, 0u, 200u, &out);
        assert(out.severeThermal && out.tgtOpp == 3u && out.cpuTier == 1u);
        auto inGpuSevExec = mkIn(510020ull, 1u, false, false, false, 745, 745, 745);
        tb376fcA825EvalSmoothGovP14(&stSev, &inGpuSevExec, 0u, 200u, &out);
        assert(out.severeThermal && out.cpuTier == 1u && out.tgtOpp <= 3u);

        // 2g. Blocked while bootTurboActive == true
        Tb376fcA825SmoothGovState stBoot{};
        auto inBootWarm = mkIn(520000ull, 0u, true, true, true, 755, 720, 755);
        tb376fcA825EvalSmoothGovP14(&stBoot, &inBootWarm, 0u, 10u, &out);
        assert(out.thermalCapped && out.cpuTier == 1u);
        auto inBootExec = mkIn(520020ull, 1u, false, true, true, 755, 720, 755);
        tb376fcA825EvalSmoothGovP14(&stBoot, &inBootExec, 0u, 10u, &out);
        assert(stBoot.appExecWarmGraceMs == 0u && out.cpuTier == 1u);
    }

    // 3. Anti-retrigger cooldown (8000 ms): continuous exec bursts CANNOT pin t2 past 1500 ms!
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};
        auto inHeat = mkIn(600000ull, 0u, true, false, false, 755, 720, 755);
        tb376fcA825EvalSmoothGovP14(&st, &inHeat, 0u, 200u, &out);
        assert(out.thermalCapped);

        // t = 0: execSeq = 1 grants t2 and arms 8000 ms cooldown
        uint64_t tMs = 600020ull;
        uint32_t seq = 1u;
        auto in0 = mkIn(tMs, seq, false, false, false, 745, 720, 745);
        tb376fcA825EvalSmoothGovP14(&st, &in0, 0u, 200u, &out);
        assert(out.cpuTier == 2u && st.appExecWarmCooldownMs == 8000u);

        // Continuous new execve() every 300 ms across 7800 ms:
        // t = 300..1200 ms -> remaining initial grace only (never reset);
        // t = 1500..7800 ms -> strictly clamped to t1 despite repeated execSeq increments!
        for (uint32_t elapsed = 300u; elapsed <= 7800u; elapsed += 300u) {
            tMs += 300ull;
            ++seq;
            auto inBurst = mkIn(tMs, seq, false, false, false, 745, 720, 745);
            tb376fcA825EvalSmoothGovP14(&st, &inBurst, 0u, 200u, &out);
            if (elapsed < kA825GovAppExecWarmGraceMs) {
                assert(out.cpuTier == 2u);
            } else {
                assert(st.appExecWarmGraceMs == 0u && out.cpuTier == 1u);
            }
        }

        // At t = 8000 ms (cooldown reaches 0): next launch cleanly re-arms bounded t2 grace!
        tMs += 200ull;
        ++seq;
        auto inRearm = mkIn(tMs, seq, false, false, false, 745, 720, 745);
        tb376fcA825EvalSmoothGovP14(&st, &inRearm, 0u, 200u, &out);
        assert(out.cpuTier == 2u && st.appExecWarmGraceMs == kA825GovAppExecWarmGraceMs);
        assert(st.appExecWarmCooldownMs == kA825GovAppExecWarmCooldownMs);

        // S2Idle clears active grace immediately while preserving non-zero cooldown bound
        tMs += 20ull;
        auto inSleep = mkIn(tMs, seq, false, false, false, 745, 720, 745);
        tb376fcA825EvalSmoothGovP14(&st, &inSleep, 3u, 200u, &out);
        assert(st.appExecWarmGraceMs == 0u && st.appExecWarmCooldownMs > 0u && out.cpuTier == 0u);
    }

    // 4. Cold launch does NOT consume warm-grace cooldown!
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};
        auto inColdExec = mkIn(700000ull, 1u, false, false, false, 550, 500, 550);
        tb376fcA825EvalSmoothGovP14(&st, &inColdExec, 0u, 200u, &out);
        assert(!out.thermalCapped && out.cpuTier == 3u && st.appExecWarmCooldownMs == 0u);

        // 2s later device warms to 75.5 C; next app launch immediately gets warm t2 grace
        auto inWarm = mkIn(702000ull, 1u, true, false, false, 755, 720, 755);
        tb376fcA825EvalSmoothGovP14(&st, &inWarm, 0u, 200u, &out);
        assert(out.thermalCapped && out.cpuTier == 1u && st.appExecWarmCooldownMs == 0u);

        auto inWarmExec = mkIn(702020ull, 2u, false, false, false, 755, 720, 755);
        tb376fcA825EvalSmoothGovP14(&st, &inWarmExec, 0u, 200u, &out);
        assert(out.thermalCapped && out.cpuTier == 2u && st.appExecWarmCooldownMs == kA825GovAppExecWarmCooldownMs);
    }

    // 5. >= 78.0 C Peak-Die Guard: cold boot (< 78 C) 100% untouched; >= 78.0 C unconditionally clamps t1!
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};

        // Cold boot (bootTurboActive=1, cpu=63.0 C): full t3 + boot lift untouched
        auto inBootCold = mkIn(20000ull, 0u, false, true, true, 630, 520, 630);
        tb376fcA825EvalSmoothGovP14(&st, &inBootCold, 0u, 10u, &out);
        assert(!out.thermalCapped && out.cpuTier == 3u);
        assert(tb376fcA825ShouldUseBootEpssLift(1u, out.cpuTier, true, true, 630, false));

        // Boot tail / post-SpringBoard peak-die hit at 78.0 C (even with launchTurbo + wakeBoost + exec):
        // unconditionally clamped to t1 (where Prime X4 dom2 runs at its 480 MHz LUT floor) & boot lift OFF!
        auto inPeak78 = mkIn(20500ull, 1u, false, false, true, 780, 730, 780);
        inPeak78.wakingFromSleep = true;
        tb376fcA825EvalSmoothGovP14(&st, &inPeak78, 0u, 120u, &out);
        assert(out.thermalCapped && !out.cpuHardThermalRelief && out.cpuTier == 1u);
        assert(!tb376fcA825ShouldUseBootEpssLift(1u, out.cpuTier, false, true, 780, true));
        assert(!tb376fcA825ShouldUseBootEpssLift(1u, 3u, true, true, 780, true));
    }

    // 6. >= 82.5 C Hard CPU Thermal Relief (t1 -> t0, clear <= 80.5 C):
    //    Zero triggers at <= 82.4 C (steady-state untouched), immediate t0 step at >= 82.5 C
    //    (both with normal GPU and simultaneous >= 79 C GPU severe), clean 2.0 C hysteresis!
    {
        Tb376fcA825SmoothGovState st{};
        Tb376fcA825SmoothGovOutput out{};

        // 82.4 C: steady-state boundary stays at t1 (never engages t0 relief)
        auto in824 = mkIn(800000ull, 0u, true, false, false, 824, 740, 824);
        in824.touchActive = true;
        in824.recentGpuUs = 7000u;
        tb376fcA825EvalSmoothGovP14(&st, &in824, 0u, 200u, &out);
        assert(out.thermalCapped && out.cpuSevereThermal && !out.cpuHardThermalRelief);
        assert(out.cpuTier == 1u && out.tgtOpp == 7u);

        // 82.5 C: engages cpuHardThermalRelief -> drops 5x Big 1401 -> 787 MHz (t0), GPU ladder untouched!
        auto in825 = mkIn(800100ull, 0u, true, false, false, 825, 740, 825);
        in825.touchActive = true;
        in825.recentGpuUs = 7000u;
        tb376fcA825EvalSmoothGovP14(&st, &in825, 0u, 200u, &out);
        assert(out.cpuHardThermalRelief && out.cpuTier == 0u && out.tgtOpp == 7u);

        // Simultaneous GPU severe (>= 79 C) + CPU >= 82.5 C STILL drops CPU to t0 AND GPU to OPP 3 / BW 6!
        auto inBothSev = mkIn(800200ull, 0u, true, false, false, 832, 795, 832);
        inBothSev.touchActive = true;
        inBothSev.recentGpuUs = 7000u;
        tb376fcA825EvalSmoothGovP14(&st, &inBothSev, 0u, 200u, &out);
        assert(out.severeThermal && out.cpuHardThermalRelief);
        assert(out.cpuTier == 0u && out.tgtOpp == 3u && out.tgtBw == 6u);

        // Hysteresis holds t0 through 82.0, 81.2, 80.6 C (even after GPU severe clears at 74 C!)
        for (int32_t cDc : { 820, 812, 806 }) {
            auto inHold = mkIn(800300ull + static_cast<uint64_t>(830 - cDc) * 10ull, 0u, true, false, false, cDc, 735, cDc);
            inHold.touchActive = true;
            inHold.recentGpuUs = 7000u;
            tb376fcA825EvalSmoothGovP14(&st, &inHold, 0u, 200u, &out);
            assert(out.cpuHardThermalRelief && out.cpuTier == 0u);
        }

        // Cool to <= 80.5 C: releases hard relief cleanly back to t1 (1401 MHz 5-Big)!
        auto inRel = mkIn(800600ull, 0u, true, false, false, 805, 735, 805);
        inRel.touchActive = true;
        inRel.recentGpuUs = 7000u;
        tb376fcA825EvalSmoothGovP14(&st, &inRel, 0u, 200u, &out);
        assert(!out.cpuHardThermalRelief && out.cpuSevereThermal && out.thermalCapped);
        assert(out.cpuTier == 1u);
    }
}

void testMetal120HzTuning() {
    static constexpr uint64_t kMs = UINT64_C(1000000);

    // 1. Live-calibrated heavy compositor & bg Metal pre-boost predicates (boot2-audit.ts.log)
    static_assert(kA825GovHeavyCompMinIbs == 4u, "heavy comp IB threshold must be 4");
    static_assert(kA825GovHeavyCompMinDwords == 4096u, "heavy comp dword threshold must be 4096");
    static_assert(kA825GovHeavyBgMinIbs == 4u, "heavy bg IB threshold must be 4");
    static_assert(kA825GovHeavyBgMinDwords == 8192u, "heavy bg dword threshold must be 8192");
    static_assert(kA825GovBgPreboostSeedUs == 3200u, "bg pre-boost seed must be 3200 us");
    static_assert(kA825GovBgFeedMinUs == 3500u, "bg DCVS feed floor must be 3500 us");

    // Live Maps (#11: ib=3 dw=4379), Freeform (#12: ib=4 dw=4811), Photos (#13: ib=4 dw=7487)
    assert(tb376fcA825IsHeavyCompSubmit(true, 3u, 4379ull));
    assert(tb376fcA825IsHeavyCompSubmit(true, 4u, 4811ull));
    assert(tb376fcA825IsHeavyCompSubmit(true, 4u, 7487ull));
    // Light idle / gentle SpringBoard frames stay below pre-boost threshold
    assert(!tb376fcA825IsHeavyCompSubmit(true, 2u, 2334ull));
    assert(!tb376fcA825IsHeavyCompSubmit(true, 3u, 2754ull));
    assert(!tb376fcA825IsHeavyCompSubmit(false, 4u, 7487ull));

    // Heavy bg submit detection & retired bg DCVS feed gating
    assert(!tb376fcA825IsHeavyBgSubmit(3u, 8191ull));
    assert(tb376fcA825IsHeavyBgSubmit(4u, 1ull));
    assert(tb376fcA825IsHeavyBgSubmit(1u, 8192ull));
    assert(!tb376fcA825BgRetireFeedsDcvs(0u));
    assert(!tb376fcA825BgRetireFeedsDcvs(2000u));
    assert(!tb376fcA825BgRetireFeedsDcvs(3499u));
    assert(tb376fcA825BgRetireFeedsDcvs(3500u));
    assert(tb376fcA825BgRetireFeedsDcvs(15779u));
    assert(tb376fcA825BgRetireFeedsDcvs(204677u));

    // Submit-time DCVS wake predicate (unified 120 Hz budget + touch + thermal ceiling)
    assert(tb376fcA825ShouldWakeDcvsOnSubmit(1u, 2u, 0u, 0u, false, false, false, 11u));
    assert(tb376fcA825ShouldWakeDcvsOnSubmit(5u, 0u, 0u, 0u, false, false, false, 11u));
    assert(tb376fcA825ShouldWakeDcvsOnSubmit(5u, 2u, 0u, 0u, true, false, false, 11u));
    assert(tb376fcA825ShouldWakeDcvsOnSubmit(8u, 2u, 0u, 0u, true, false, false, 11u));
    assert(!tb376fcA825ShouldWakeDcvsOnSubmit(10u, 2u, 0u, 0u, true, false, false, 11u));
    assert(tb376fcA825ShouldWakeDcvsOnSubmit(5u, 2u, 0u, 0u, false, true, false, 11u));
    assert(!tb376fcA825ShouldWakeDcvsOnSubmit(8u, 2u, 0u, 0u, false, true, false, 11u));
    assert(tb376fcA825ShouldWakeDcvsOnSubmit(5u, 2u, 2201u, 0u, false, false, false, 11u));
    assert(!tb376fcA825ShouldWakeDcvsOnSubmit(5u, 2u, 2200u, 0u, false, false, false, 11u));
    assert(tb376fcA825ShouldWakeDcvsOnSubmit(8u, 2u, 3201u, 0u, false, false, false, 11u));
    assert(tb376fcA825ShouldWakeDcvsOnSubmit(10u, 2u, 5401u, 0u, false, false, false, 11u));
    assert(!tb376fcA825ShouldWakeDcvsOnSubmit(11u, 2u, 9000u, 9000u, true, true, true, 11u));

    // 2. Anti-oscillation holdRefreshUs & OPP 8 + BW 11 pairing for 120 Hz Metal workloads
    {
        auto mkIn = [](uint64_t ms, bool touch, bool busy, uint32_t gpuUs, bool heavy,
                       int32_t cD, int32_t gD, int32_t pD) {
            Tb376fcA825SmoothGovInput in{};
            in.nowNs = ms * kMs;
            in.touchActive = touch;
            in.gpuBusy = busy;
            in.recentGpuUs = gpuUs;
            in.heavyCompHint = heavy;
            in.tsensValid = true;
            in.tsensCpuDeciC = cD;
            in.tsensGpuDeciC = gD;
            in.tsensMaxDeciC = pD;
            in.idleOppFloor = 1u;
            in.idleBwFloor = 3u;
            return in;
        };

    // 2a. Mid-tier active frame (>3000 us) jumps to OPP 8 / BW 11 (LPDDR5X-8533), NOT BW 9!
        Tb376fcA825SmoothGovState st{};
        st.curOpp = 5u;
        st.curBw = 7u;
        st.lastTickNs = 10000ull * kMs;
        Tb376fcA825SmoothGovOutput out{};
        auto inMid = mkIn(10020u, false, true, 3200u, false, 640, 620, 660);
        tb376fcA825EvalSmoothGovP14(&st, &inMid, 0u, 200u, &out);
        assert(out.tgtOpp == 8u && out.tgtBw == 11u);

        // 2b. Ramp to OPP 11 on >5400 us frame, then sustain 2.4 s of 3.6 ms frames at OPP 11:
        //     ZERO bang-bang step-downs to OPP 5/BW 7!
        auto inPeak = mkIn(10040u, true, true, 6000u, true, 650, 640, 670);
        tb376fcA825EvalSmoothGovP14(&st, &inPeak, 0u, 200u, &out);
        assert(out.tgtOpp == 11u && out.tgtBw == 11u);
        uint64_t tMs = 10040u;
        for (uint32_t i = 0u; i < 120u; ++i) {
            tMs += 20u;
            auto inSust = mkIn(tMs, false, true, 3600u, false, 650, 640, 670);
            tb376fcA825EvalSmoothGovP14(&st, &inSust, 0u, 200u, &out);
            assert(out.tgtOpp == 11u && out.tgtBw == 11u);
            assert(st.heavyHoldMs == kA825GovHeavyHoldMs);
        }

        // 2c. Load drops to light 1.5 ms frames: holds OPP 11 for 550 ms, steps to OPP 8 / BW 11
        //     for 200 ms, then steps cleanly to OPP 5 / BW 7.
        bool sawStepToOpp8Bw11 = false;
        bool sawStepToOpp5Bw7 = false;
        for (uint32_t i = 0u; i < 90u; ++i) {
            tMs += 20u;
            auto inLight = mkIn(tMs, false, true, 1500u, false, 640, 610, 650);
            tb376fcA825EvalSmoothGovP14(&st, &inLight, 0u, 200u, &out);
            if (out.tgtOpp == 8u) {
                assert(out.tgtBw == 11u);
                sawStepToOpp8Bw11 = true;
            }
            if (out.tgtOpp == 5u) {
                assert(out.tgtBw == 7u);
                sawStepToOpp5Bw7 = true;
            }
        }
        assert(sawStepToOpp8Bw11 && sawStepToOpp5Bw7 && out.tgtOpp == 5u && out.tgtBw == 7u);

        // 2d. >= 500 ms idle still drops unconditionally to OPP 1 / BW 3 / CPU t0!
        tMs += 500u;
        auto inIdle = mkIn(tMs, false, false, 0u, false, 600, 560, 600);
        tb376fcA825EvalSmoothGovP14(&st, &inIdle, 0u, 200u, &out);
        assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == 0u && st.heavyHoldMs == 0u);

        // 2e. Thermal safety invariant holds even under sustained heavy Metal!
        tMs += 20u;
        auto inHot79 = mkIn(tMs, true, true, 15000u, true, 760, 790, 790);
        tb376fcA825EvalSmoothGovP14(&st, &inHot79, 0u, 200u, &out);
        assert(out.severeThermal && out.tgtOpp == 3u && out.tgtBw == 6u && out.cpuTier == 1u);
    }

    // 3. Scoped camPace client matcher (camera/video clients ONLY in default mode=1)
    assert(tb376fcA825IsCamPaceClient("cameracaptured"));
    assert(tb376fcA825IsCamPaceClient("avconferenced"));
    assert(tb376fcA825IsCamPaceClient("UVCAssistant"));
    assert(tb376fcA825IsCamPaceClient("FaceTime"));
    assert(tb376fcA825IsCamPaceClient("Camera"));
    assert(tb376fcA825IsCamPaceClient("BarcodeScanner"));
    assert(tb376fcA825IsCamPaceClient("PhotoBooth"));
    assert(tb376fcA825IsCamPaceClient("Magnifier"));
    assert(tb376fcA825IsCamPaceClient("VTDecoderXPCService"));
    assert(tb376fcA825IsCamPaceClient("VTEncoderXPCService"));
    assert(tb376fcA825IsCamPaceClient("mediaserverd"));

    assert(!tb376fcA825IsCamPaceClient("Maps"));
    assert(!tb376fcA825IsCamPaceClient("Freeform"));
    assert(!tb376fcA825IsCamPaceClient("MobileNotes"));
    assert(!tb376fcA825IsCamPaceClient("Photos"));
    assert(!tb376fcA825IsCamPaceClient("MobileSafari"));
    assert(!tb376fcA825IsCamPaceClient("com.apple.WebKit.WebContent"));
    assert(!tb376fcA825IsCamPaceClient("iconservicesagent"));
    assert(!tb376fcA825IsCamPaceClient("SpringBoard"));
    assert(!tb376fcA825IsCamPaceClient("backboardd"));
    assert(!tb376fcA825IsCamPaceClient(""));
    assert(!tb376fcA825IsCamPaceClient(nullptr));

    // 4. GMU HFI fast-poll schedule: 25 x 20 us = 500 us micro-poll, then 500 x 1 ms fallback, then timeout
    uint64_t fastTotalUs = 0ull;
    uint64_t slowTotalUs = 0ull;
    for (uint32_t i = 0u; i < kA825HfiFastPollCount; ++i) {
        const uint32_t d = tb376fcA825HfiPollDelayUs(i);
        assert(d == 20u);
        fastTotalUs += d;
    }
    assert(fastTotalUs == 500ull);
    for (uint32_t i = kA825HfiFastPollCount; i < kA825HfiFastPollCount + kA825HfiSlowPollCount; ++i) {
        const uint32_t d = tb376fcA825HfiPollDelayUs(i);
        assert(d == 1000u);
        slowTotalUs += d;
    }
    assert(slowTotalUs == 500000ull);
    assert(tb376fcA825HfiPollDelayUs(kA825HfiFastPollCount + kA825HfiSlowPollCount) == 0u);
    assert(tb376fcA825HfiPollDelayUs(UINT32_MAX) == 0u);
}

void testAutoloopZeroHzParkAndDirectWake() {
    // 1. Normal boot (timeoutSec == 0) with dcvsLock -> true 0 Hz indefinite park (both awake & S2Idle)
    {
        const auto pAwake = tb376fcA825AutoloopPlanWait(0u, 0u, false, true);
        const auto pSleep = tb376fcA825AutoloopPlanWait(0u, 123456u, true, true);
        assert(pAwake.kind == kA825AutoloopWaitIndefinite && pAwake.sleepMs == 0u);
        assert(pSleep.kind == kA825AutoloopWaitIndefinite && pSleep.sleepMs == 0u);
    }

    // 2. Timed boot (timeoutSec > 0) with dcvsLock -> exact remaining deadline in ONE IOLockSleepDeadline
    {
        const auto p0 = tb376fcA825AutoloopPlanWait(240u, 0u, true, true);
        assert(p0.kind == kA825AutoloopWaitDeadline && p0.sleepMs == 240000u);
        const auto pMidAwake = tb376fcA825AutoloopPlanWait(240u, 100000u, false, true);
        assert(pMidAwake.kind == kA825AutoloopWaitDeadline && pMidAwake.sleepMs == 140000u);
        const auto pLast = tb376fcA825AutoloopPlanWait(240u, 239999u, true, true);
        assert(pLast.kind == kA825AutoloopWaitDeadline && pLast.sleepMs == 1u);
        const auto pExact = tb376fcA825AutoloopPlanWait(240u, 240000u, true, true);
        assert(pExact.kind == kA825AutoloopWaitNone && pExact.sleepMs == 0u);
        const auto pOver = tb376fcA825AutoloopPlanWait(240u, 500000u, false, true);
        assert(pOver.kind == kA825AutoloopWaitNone && pOver.sleepMs == 0u);
        // 600s max failsafe + overflow saturation guard
        const auto pMax = tb376fcA825AutoloopPlanWait(600u, 500u, true, true);
        assert(pMax.kind == kA825AutoloopWaitDeadline && pMax.sleepMs == 599500u);
        const auto pSat = tb376fcA825AutoloopPlanWait(5000000u, 0u, true, true);
        assert(pSat.kind == kA825AutoloopWaitDeadline && pSat.sleepMs == UINT32_MAX);
    }

    // 3. Lockless fallback (!hasLock) preserves bounded 5000 ms asleep / 1000 ms awake cadence
    {
        const auto pNoLkSleep = tb376fcA825AutoloopPlanWait(0u, 0u, true, false);
        assert(pNoLkSleep.kind == kA825AutoloopWaitDeadline && pNoLkSleep.sleepMs == 5000u);
        const auto pNoLkAwake = tb376fcA825AutoloopPlanWait(0u, 0u, false, false);
        assert(pNoLkAwake.kind == kA825AutoloopWaitDeadline && pNoLkAwake.sleepMs == 1000u);
        const auto pNoLkTo = tb376fcA825AutoloopPlanWait(240u, 237500u, true, false);
        assert(pNoLkTo.kind == kA825AutoloopWaitDeadline && pNoLkTo.sleepMs == 2500u);
        const auto pNoLkCap = tb376fcA825AutoloopPlanWait(240u, 0u, true, false);
        assert(pNoLkCap.kind == kA825AutoloopWaitDeadline && pNoLkCap.sleepMs == 5000u);
    }

    // 4. Zero-lost-wakeup proof: exact lock/predicate/sleep vs store-release/lock/notify protocol
    //    (500 back-to-back iterations exercising both wake-before-park and wake-during-park).
    for (uint32_t iter = 0u; iter < 500u; ++iter) {
        std::mutex lk;
        std::condition_variable cv;
        std::atomic<uint32_t> rebootReq{0u};
        std::atomic<bool> woken{false};

        std::thread autoloopThr([&]() {
            const auto plan = tb376fcA825AutoloopPlanWait(0u, 0u, true, true);
            assert(plan.kind == kA825AutoloopWaitIndefinite);
            std::unique_lock<std::mutex> guard(lk);
            while (rebootReq.load(std::memory_order_acquire) == 0u) {
                cv.wait(guard);
            }
            woken.store(true, std::memory_order_release);
        });

        // Alternate firing immediately (races with lock entry) and after tiny yield (wakes parked thread)
        if ((iter & 1u) != 0u) {
            std::this_thread::yield();
        }
        // Mirror USB RBT1 + tb376fc_a825_wake_autoloop(): store release -> lock -> wakeup -> unlock
        rebootReq.store(1u, std::memory_order_release);
        {
            std::lock_guard<std::mutex> guard(lk);
            cv.notify_all();
        }

        autoloopThr.join();
        assert(woken.load(std::memory_order_acquire));
    }
}

void testDcvsAndWatchZeroHzS2IdlePark() {
    // 1. a825DcvsEntry wait planner: true 0 Hz indefinite park ONLY once IFPC/slumber latched in S2Idle with dcvsLock
    {
        // Awake active/idle/heavy -> always timed deadline (8 ms / 20 ms)
        const auto pAct = tb376fcA825DcvsPlanWait(false, kA825IfpcModeCxSlumber, true, false, true, 0u, true);
        assert(pAct.kind == kA825DcvsWaitDeadline && pAct.sleepMs == 8u);
        const auto pHvy = tb376fcA825DcvsPlanWait(false, kA825IfpcModeCxSlumber, true, false, false, 40u, true);
        assert(pHvy.kind == kA825DcvsWaitDeadline && pHvy.sleepMs == 8u);
        const auto pIdl = tb376fcA825DcvsPlanWait(false, kA825IfpcModeCxSlumber, true, false, false, 0u, true);
        assert(pIdl.kind == kA825DcvsWaitDeadline && pIdl.sleepMs == 20u);

        // S2Idle with IFPC off -> stays 20 ms timed deadline
        const auto pOff = tb376fcA825DcvsPlanWait(true, kA825IfpcModeOff, true, false, false, 0u, true);
        assert(pOff.kind == kA825DcvsWaitDeadline && pOff.sleepMs == 20u);

        // S2Idle during 500 ms IFPC grace (OOB held or slumber not yet latched) -> 100 ms timed grace poll
        const auto pGr1 = tb376fcA825DcvsPlanWait(true, kA825IfpcModeGxOob, true, false, false, 0u, true);
        assert(pGr1.kind == kA825DcvsWaitDeadline && pGr1.sleepMs == 100u);
        const auto pGr2 = tb376fcA825DcvsPlanWait(true, kA825IfpcModeSlumber, false, false, false, 0u, true);
        assert(pGr2.kind == kA825DcvsWaitDeadline && pGr2.sleepMs == 100u);
        const auto pGr3 = tb376fcA825DcvsPlanWait(true, kA825IfpcModeCxSlumber, false, false, false, 0u, true);
        assert(pGr3.kind == kA825DcvsWaitDeadline && pGr3.sleepMs == 100u);

        // S2Idle once IFPC/slumber latched + hasLock -> true 0 Hz indefinite park!
        const auto pPk1 = tb376fcA825DcvsPlanWait(true, kA825IfpcModeGxOob, false, false, false, 0u, true);
        assert(pPk1.kind == kA825DcvsWaitIndefinite && pPk1.sleepMs == 0u);
        const auto pPk2 = tb376fcA825DcvsPlanWait(true, kA825IfpcModeSlumber, false, true, false, 0u, true);
        assert(pPk2.kind == kA825DcvsWaitIndefinite && pPk2.sleepMs == 0u);
        const auto pPk3 = tb376fcA825DcvsPlanWait(true, kA825IfpcModeCxSlumber, false, true, false, 0u, true);
        assert(pPk3.kind == kA825DcvsWaitIndefinite && pPk3.sleepMs == 0u);

        // Active GPU submit during S2Idle immediately exits park -> 8 ms active cadence
        const auto pSub = tb376fcA825DcvsPlanWait(true, kA825IfpcModeCxSlumber, false, true, true, 0u, true);
        assert(pSub.kind == kA825DcvsWaitDeadline && pSub.sleepMs == 8u);

        // Lockless fallback (!hasLock) preserves 2000 ms parked deadline
        const auto pNoLk = tb376fcA825DcvsPlanWait(true, kA825IfpcModeCxSlumber, false, true, false, 0u, false);
        assert(pNoLk.kind == kA825DcvsWaitDeadline && pNoLk.sleepMs == kA825DcvsSleepParkedMs);
    }

    // 2. addonWatchEntry wait planner: 10s/15s awake, true 0 Hz indefinite park in S2Idle with dcvsLock
    {
        const auto w0 = tb376fcA825WatchPlanWait(0u, 1u, 0u, true);
        assert(w0.kind == kA825WatchWaitDeadline && w0.sleepMs == 10000u);
        const auto w1 = tb376fcA825WatchPlanWait(1u, 1u, 0u, true);
        assert(w1.kind == kA825WatchWaitDeadline && w1.sleepMs == 10000u);
        const auto w2 = tb376fcA825WatchPlanWait(2u, 1u, 0u, true);
        assert(w2.kind == kA825WatchWaitDeadline && w2.sleepMs == 15000u);
        const auto wWake = tb376fcA825WatchPlanWait(5u, 0u, 4u, true);
        assert(wWake.kind == kA825WatchWaitDeadline && wWake.sleepMs == 15000u);

        // Panel off or S2Idle quiesced + hasLock -> true 0 Hz indefinite park
        const auto wSlp1 = tb376fcA825WatchPlanWait(3u, 0u, 3u, true);
        assert(wSlp1.kind == kA825WatchWaitIndefinite && wSlp1.sleepMs == 0u);
        const auto wSlp2 = tb376fcA825WatchPlanWait(3u, 0u, 0u, true);
        assert(wSlp2.kind == kA825WatchWaitIndefinite && wSlp2.sleepMs == 0u);
        const auto wSlp3 = tb376fcA825WatchPlanWait(3u, 1u, 3u, true);
        assert(wSlp3.kind == kA825WatchWaitIndefinite && wSlp3.sleepMs == 0u);

        // Lockless fallback (!hasLock) preserves 10s/15s cadence
        const auto wNoLk = tb376fcA825WatchPlanWait(3u, 0u, 3u, false);
        assert(wNoLk.kind == kA825WatchWaitDeadline && wNoLk.sleepMs == 15000u);
    }

    // 3. Zero-lost-wakeup concurrency proof (500 iterations each): DCVS wake (submit / display wake / stop)
    //    and addonWatch wake (display wake / stop) under lock + predicate re-check protocol
    for (uint32_t iter = 0u; iter < 500u; ++iter) {
        std::mutex lk;
        std::condition_variable cvDcvs;
        std::condition_variable cvWatch;
        std::atomic<uint32_t> panelOn{0u};
        std::atomic<uint32_t> s2State{3u};
        std::atomic<uint32_t> submits{10u};
        std::atomic<uint32_t> dcvsWakePending{0u};
        std::atomic<uint32_t> watchWakePending{0u};
        std::atomic<bool> dcvsWoken{false};
        std::atomic<bool> watchWoken{false};

        std::thread dcvsThr([&]() {
            const auto plan = tb376fcA825DcvsPlanWait(true, kA825IfpcModeCxSlumber, false, true, false, 0u, true);
            assert(plan.kind == kA825DcvsWaitIndefinite);
            std::unique_lock<std::mutex> guard(lk);
            while (dcvsWakePending.exchange(0u, std::memory_order_acq_rel) == 0u &&
                   tb376fcA825IsStandbyAsleep(panelOn.load(std::memory_order_acquire),
                                              s2State.load(std::memory_order_acquire)) &&
                   submits.load(std::memory_order_relaxed) == 10u) {
                cvDcvs.wait(guard);
            }
            dcvsWoken.store(true, std::memory_order_release);
        });

        std::thread watchThr([&]() {
            const auto plan = tb376fcA825WatchPlanWait(4u, 0u, 3u, true);
            assert(plan.kind == kA825WatchWaitIndefinite);
            std::unique_lock<std::mutex> guard(lk);
            while (watchWakePending.exchange(0u, std::memory_order_acq_rel) == 0u &&
                   !tb376fcA825ShouldLogWatch(panelOn.load(std::memory_order_acquire),
                                              s2State.load(std::memory_order_acquire))) {
                cvWatch.wait(guard);
            }
            watchWoken.store(true, std::memory_order_release);
        });

        if ((iter & 1u) != 0u) {
            std::this_thread::yield();
        }
        if ((iter % 3u) == 0u) {
            // GPU submit wakes DCVS while display stays asleep; then display wakes watch
            submits.store(11u, std::memory_order_release);
            dcvsWakePending.store(1u, std::memory_order_release);
            {
                std::lock_guard<std::mutex> guard(lk);
                cvDcvs.notify_all();
            }
            panelOn.store(1u, std::memory_order_release);
            s2State.store(0u, std::memory_order_release);
            watchWakePending.store(1u, std::memory_order_release);
            {
                std::lock_guard<std::mutex> guard(lk);
                cvWatch.notify_all();
            }
        } else {
            // Display wake (tb376fc_a825_notify_wake) wakes BOTH DCVS and watch immediately
            panelOn.store(1u, std::memory_order_release);
            s2State.store(0u, std::memory_order_release);
            dcvsWakePending.store(1u, std::memory_order_release);
            watchWakePending.store(1u, std::memory_order_release);
            {
                std::lock_guard<std::mutex> guard(lk);
                cvDcvs.notify_all();
                cvWatch.notify_all();
            }
        }

        dcvsThr.join();
        watchThr.join();
        assert(dcvsWoken.load(std::memory_order_acquire));
        assert(watchWoken.load(std::memory_order_acquire));
    }
}

static void testGpuDcvsResponsiveness() {
    constexpr uint64_t kMs = 1000000ull;

    // 1. Frame busy normalization (pure integer math, boundary & saturation safety)
    assert(tb376fcA825CalcFrameBusyUs(0u, 8u) == 0u);
    assert(tb376fcA825CalcFrameBusyUs(5980u, 8u) == 6228u);   // SpringBoard 2.88ms + backboardd 3.10ms in 8ms tick -> >65% budget
    assert(tb376fcA825CalcFrameBusyUs(8890u, 8u) == 9260u);   // 8.89ms combined in 8ms tick -> saturates >100% budget
    assert(tb376fcA825CalcFrameBusyUs(4000u, 16u) == 2083u);  // Two light 2ms frames across 16ms -> ~25% busy (no false OPP 11)
    assert(tb376fcA825CalcFrameBusyUs(5000u, 0u) == 5208u);   // dtMs=0 clamped to 8ms (no div-by-zero / no spike inflation)
    assert(tb376fcA825CalcFrameBusyUs(0xFFFFFFFFu, 8u) == 1000000u);

    // 2. Thermal cap OPP ceiling decoder & submit/retire wake gating
    assert(tb376fcA825ThermalCapOppCeil(0u) == 11u);
    assert(tb376fcA825ThermalCapOppCeil(tb376fcA825PackThermalCapState(true, false, false, false, false)) == 11u);
    assert(tb376fcA825ThermalCapOppCeil(tb376fcA825PackThermalCapState(false, false, true, false, false)) == 8u);
    assert(tb376fcA825ThermalCapOppCeil(tb376fcA825PackThermalCapState(false, true, false, false, false)) == 8u);
    assert(tb376fcA825ThermalCapOppCeil(tb376fcA825PackThermalCapState(false, false, true, false, false, 7u)) == 7u);
    assert(tb376fcA825ThermalCapOppCeil(tb376fcA825PackThermalCapState(false, false, true, true, false)) == 6u);
    assert(tb376fcA825ThermalCapOppCeil(tb376fcA825PackThermalCapState(false, false, true, true, false, 5u)) == 5u);
    assert(tb376fcA825ThermalCapOppCeil(tb376fcA825PackThermalCapState(false, false, true, true, true)) == 3u);

    // Wakes immediately on touch (<OPP 8), heavyHint (<OPP 10), or multi-submit budget (>5400 us -> OPP 11)
    assert(tb376fcA825ShouldWakeDcvsOnSubmit(5u, 2u, 0u, 0u, false, false, true, 11u));
    assert(!tb376fcA825ShouldWakeDcvsOnSubmit(8u, 2u, 0u, 0u, false, false, true, 11u));
    assert(tb376fcA825ShouldWakeDcvsOnSubmit(8u, 2u, 0u, 0u, true, false, true, 11u));
    assert(!tb376fcA825ShouldWakeDcvsOnSubmit(10u, 2u, 0u, 0u, false, false, true, 11u));
    assert(tb376fcA825ShouldWakeDcvsOnSubmit(10u, 2u, 3000u, 5500u, false, false, false, 11u));
    assert(tb376fcA825ShouldWakeDcvsOnRetire(10u, 3100u, 5980u, 11u));
    // Thermally capped at OPP 8 -> does NOT spam wakes trying to reach OPP 10/11
    assert(!tb376fcA825ShouldWakeDcvsOnSubmit(8u, 2u, 6000u, 9000u, true, true, true, 8u));
    assert(!tb376fcA825ShouldWakeDcvsOnRetire(8u, 6000u, 9000u, 8u));
    // Thermally capped at OPP 8 while currently at OPP 5 -> still wakes to climb 5 -> 8
    assert(tb376fcA825ShouldWakeDcvsOnSubmit(5u, 2u, 0u, 0u, false, false, true, 8u));

    auto mkIn = [](uint64_t ms, bool touch, bool busy, uint32_t maxUs, uint32_t sumUs,
                   bool heavy, int32_t cD, int32_t gD, int32_t pD) {
        Tb376fcA825SmoothGovInput in{};
        in.nowNs = ms * kMs;
        in.touchActive = touch;
        in.gpuBusy = busy;
        in.recentGpuUs = maxUs;
        in.recentGpuSumUs = sumUs;
        in.heavyCompHint = heavy;
        in.tsensValid = true;
        in.tsensCpuDeciC = cD;
        in.tsensGpuDeciC = gD;
        in.tsensMaxDeciC = pD;
        in.idleOppFloor = 1u;
        in.idleBwFloor = 3u;
        return in;
    };

    // 3. Cool touch-down from OPP 5 climbs directly to balanced OPP 8 (937 MHz) / BW 11
    {
        Tb376fcA825SmoothGovState st{};
        st.curOpp = 5u;
        st.curBw = 7u;
        st.lastTickNs = 10000ull * kMs;
        Tb376fcA825SmoothGovOutput out{};
        auto in = mkIn(10008u, true, false, 0u, 0u, false, 450, 350, 450);
        tb376fcA825EvalSmoothGovP14(&st, &in, 0u, 200u, &out);
        assert(out.tgtOpp == 8u && out.tgtBw == 11u && out.cpuTier == 2u);
    }

    // 4. Cool interactive touch scrolling: steady balanced OPP 8 (937 MHz, BW 11),
    //    multi-submit budget ramp to OPP 11, graceful 11 -> 8 decay on light touch,
    //    and 250 ms post-lift gesture inertia hold before clean idle step-down!
    {
        Tb376fcA825SmoothGovState st{};
        st.curOpp = 1u;
        st.curBw = 3u;
        st.lastTickNs = 20000ull * kMs;
        Tb376fcA825SmoothGovOutput out{};
        uint64_t tMs = 20000u;

        // 4a. Finger down from cold idle OPP 1 -> immediate OPP 8 / BW 11 before frame 1 submits
        tMs += 8u;
        auto inTouch = mkIn(tMs, true, false, 0u, 0u, false, 480, 340, 480);
        tb376fcA825EvalSmoothGovP14(&st, &inTouch, 0u, 200u, &out);
        assert(out.tgtOpp == 8u && out.tgtBw == 11u && out.cpuTier == 2u);

        // 4b. 3 seconds of light 2.1 ms active touch scrolling -> steady OPP 8 / BW 11 (zero sawtooth!)
        for (uint32_t i = 0u; i < 375u; ++i) {
            tMs += 8u;
            auto inScroll = mkIn(tMs, true, true, 2100u, 2100u, false, 560, 500, 560);
            tb376fcA825EvalSmoothGovP14(&st, &inScroll, 0u, 200u, &out);
            assert(out.tgtOpp == 8u && out.tgtBw == 11u);
        }

        // 4c. Multi-submit swipe frame: app 2.88 ms + compositor 3.10 ms = 5.98 ms (>65% of 8.33 ms)
        //     ramps immediately to OPP 11 / BW 11 even though max single submit is 3.10 ms!
        tMs += 8u;
        auto inSwipe = mkIn(tMs, true, true, 3100u, 5980u, false, 620, 580, 620);
        tb376fcA825EvalSmoothGovP14(&st, &inSwipe, 0u, 200u, &out);
        assert(out.tgtOpp == 11u && out.tgtBw == 11u);

        // 4d. Load returns to light 1.5 ms while still touching -> after 550 ms hold decays cleanly
        //     from OPP 11 -> OPP 8 / BW 11 (cool interactive touch floor, zero OPP 5 drops!)
        bool steppedToOpp8 = false;
        for (uint32_t i = 0u; i < 120u; ++i) {
            tMs += 8u;
            auto inLightTouch = mkIn(tMs, true, true, 1500u, 1500u, false, 600, 560, 600);
            tb376fcA825EvalSmoothGovP14(&st, &inLightTouch, 0u, 200u, &out);
            assert(out.tgtOpp >= 8u && out.tgtBw == 11u);
            if (out.tgtOpp == 8u) steppedToOpp8 = true;
        }
        assert(steppedToOpp8 && out.tgtOpp == 8u && out.tgtBw == 11u);

        // 4e. Finger lifts during momentum deceleration: holds OPP 8 / BW 11 across 250 ms inertia
        for (uint32_t i = 0u; i < 30u; ++i) {
            tMs += 8u;
            auto inDecel = mkIn(tMs, false, true, 1800u, 1800u, false, 580, 540, 580);
            tb376fcA825EvalSmoothGovP14(&st, &inDecel, 0u, 200u, &out);
            assert(out.tgtOpp == 8u && out.tgtBw == 11u);
        }

        // 4f. Animation stops completely -> >= 500 ms idle drops unconditionally to OPP 1 / BW 3 / CPU t0!
        for (uint32_t i = 0u; i < 30u; ++i) {
            tMs += 20u;
            auto inIdle = mkIn(tMs, false, false, 0u, 0u, false, 520, 480, 520);
            tb376fcA825EvalSmoothGovP14(&st, &inIdle, 0u, 200u, &out);
        }
        assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == 0u);
        assert(st.heavyHoldMs == 0u && st.touchGpuHoldMs == 0u && st.rollingBusyUs == 0u);
    }

    // 5. Balanced thermal ceilings 100% preserved (69/75C, 73/77C, 74.5C, 76C, 77.5C, 79C)
    //    AND zero 125 Hz BW 11 <-> BW 7 HFI vote storm when thermally capped!
    {
        Tb376fcA825SmoothGovState st{};
        st.curOpp = 10u;
        st.curBw = 11u;
        st.lastTickNs = 50000ull * kMs;
        Tb376fcA825SmoothGovOutput out{};
        uint64_t tMs = 50000u;

        // 5a. gpu=69.0 C blocks OPP 11 -> holds OPP 10 / BW 11 even with 9 ms touch frame
        tMs += 8u;
        auto inGpu69 = mkIn(tMs, true, true, 9000u, 9000u, true, 650, 690, 690);
        tb376fcA825EvalSmoothGovP14(&st, &inGpu69, 0u, 200u, &out);
        assert(out.tgtOpp == 10u && out.tgtBw == 11u);

        // 5b. pkg=75.0 C blocks OPP 11 -> holds OPP 10 / BW 11
        tMs += 8u;
        auto inPkg75 = mkIn(tMs, true, true, 9000u, 9000u, true, 730, 670, 750);
        tb376fcA825EvalSmoothGovP14(&st, &inPkg75, 0u, 200u, &out);
        assert(out.tgtOpp == 10u && out.tgtBw == 11u);

        // 5c. gpu=73.0 C trips gpuThermalMid -> hard-clamps <= OPP 8 / BW 11 even on active touch,
        //     and sustained 2 s of light 1.8 ms active-touch frames HOLD OPP 8 / BW 11 (never dip to OPP 5)!
        tMs += 8u;
        auto inGpu73 = mkIn(tMs, true, true, 9000u, 9000u, true, 700, 730, 730);
        tb376fcA825EvalSmoothGovP14(&st, &inGpu73, 0u, 200u, &out);
        assert(out.gpuThermalMid && out.tgtOpp == 8u && out.tgtBw == 11u);
        for (uint32_t i = 0u; i < 250u; ++i) {
            tMs += 8u;
            auto inWarmTouch = mkIn(tMs, true, true, 1800u, 1800u, false, 700, 720, 725);
            tb376fcA825EvalSmoothGovP14(&st, &inWarmTouch, 0u, 200u, &out);
            assert(out.gpuThermalMid && !out.gpuThermalCapped && out.tgtOpp == 8u && out.tgtBw == 11u);
        }

        // 5d. gpu=74.5 C -> OPP 7, gpu=76.0 C -> OPP 6 / BW 11, AND alternating heavy/mid-frame
        //     8 ms ticks keep steady OPP 6 / BW 11 (ZERO 125 Hz BW 11 <-> BW 7 HFI vote storm!),
        //     followed by gpu=77.5 C -> OPP 5 pre-severe cushion before 79.0 C -> OPP 3!
        tMs += 8u;
        auto inGpu745 = mkIn(tMs, true, true, 9000u, 9000u, true, 720, 745, 745);
        tb376fcA825EvalSmoothGovP14(&st, &inGpu745, 0u, 200u, &out);
        assert(out.gpuThermalStep7 && !out.gpuThermalCapped && out.tgtOpp == 7u && out.tgtBw == 11u);

        tMs += 8u;
        auto inGpu76 = mkIn(tMs, true, true, 9000u, 9000u, true, 740, 760, 760);
        tb376fcA825EvalSmoothGovP14(&st, &inGpu76, 0u, 200u, &out);
        assert(out.gpuThermalCapped && !out.gpuThermalStep5 && out.tgtOpp == 6u && out.tgtBw == 11u);
        uint32_t bwFlips = 0u;
        uint32_t prevBw = out.tgtBw;
        for (uint32_t i = 0u; i < 60u; ++i) {
            tMs += 8u;
            const bool retireTick = ((i & 1u) == 0u);
            auto inCapTick = mkIn(tMs, false, true, retireTick ? 7000u : 0u, retireTick ? 7000u : 0u,
                                  retireTick, 740, 745, 750);
            tb376fcA825EvalSmoothGovP14(&st, &inCapTick, 0u, 200u, &out);
            assert(out.gpuThermalCapped && out.tgtOpp == 6u && out.tgtBw == 11u);
            if (out.tgtBw != prevBw) bwFlips++;
            prevBw = out.tgtBw;
        }
        assert(bwFlips == 0u);

        tMs += 8u;
        auto inGpu775 = mkIn(tMs, true, true, 9000u, 9000u, true, 740, 775, 775);
        tb376fcA825EvalSmoothGovP14(&st, &inGpu775, 0u, 200u, &out);
        assert(out.gpuThermalStep5 && !out.severeThermal && out.tgtOpp == 5u && out.tgtBw == 11u);

        // 5e. gpu=79.0 C trips severeThermal -> hard-clamps GPU <= OPP 3 / BW 6 + CPU t1
        tMs += 8u;
        auto inSev79 = mkIn(tMs, true, true, 20000u, 20000u, true, 750, 790, 790);
        tb376fcA825EvalSmoothGovP14(&st, &inSev79, 0u, 200u, &out);
        assert(out.severeThermal && out.tgtOpp == 3u && out.tgtBw == 6u && out.cpuTier == 1u);

        // 5f. S2Idle park overrides everything immediately (even with touch + heavy!)
        tMs += 8u;
        auto inS2 = mkIn(tMs, true, true, 20000u, 20000u, true, 500, 450, 500);
        tb376fcA825EvalSmoothGovP14(&st, &inS2, 2u, 200u, &out);
        assert(out.tgtOpp == 1u && out.tgtBw == 3u && out.cpuTier == 0u);
        assert(st.heavyHoldMs == 0u && st.touchGpuHoldMs == 0u && st.rollingBusyUs == 0u);
    }
}

void testScrubberTouchDeferralAndEmergencyWatermark() {
    static_assert(kA825ScrubberThreadPriority == 20, "scrubber must run at XNU BASEPRI_UTILITY (20)");
    static_assert(kA825ScrubberThreadPriority < 31 && kA825ScrubberThreadPriority > 4,
                  "scrubber priority must be strictly below default/FG UI and above MAXPRI_THROTTLE");
    static_assert(kA825ScrubTouchGraceNs == UINT64_C(500000000), "post-touch grace must be 500 ms");
    static_assert(kA825ScrubEmergencyReservePages == 32768u, "emergency low watermark must be 128 MiB");
    static_assert(kA825ScrubEmergencyCleanKiB == UINT64_C(131072), "emergency low watermark KiB");
    static_assert(kA825ScrubActiveYieldMs == 2u, "active/busy batch yield must be 2 ms");

    const uint64_t k128MiB = UINT64_C(128) << 10;
    const uint64_t k512MiB = UINT64_C(512) << 10;
    const uint64_t kBaseNs = UINT64_C(10000000000);  // 10 s

    // 1. Active touch with healthy clean pool (>= 128 MiB) pauses overflow, Pass 1, and cold pre-zero.
    {
        const auto pExact = tb376fcA825PlanScrubAction(
            /*isAsleep=*/false, /*touchActive=*/true, kBaseNs, kBaseNs,
            k128MiB, k512MiB, /*hasOvf=*/true,
            kA825ScrubSteadyReservePages, /*policyAllowCold=*/true, /*gpuBusy=*/true);
        assert(pExact.touchRecent && pExact.deferForTouch && !pExact.emergencyTouchScrub);
        assert(!pExact.allowOverflow && !pExact.allowUrgent && !pExact.allowColdPrezero);
        assert(pExact.deferSleepMs == kA825ScrubTouchDeferSleepMs);

        const auto pAbundant = tb376fcA825PlanScrubAction(
            false, true, kBaseNs, kBaseNs,
            k512MiB, k512MiB, false,
            kA825ScrubSteadyReservePages, true, false);
        assert(pAbundant.deferForTouch && !pAbundant.allowUrgent && !pAbundant.allowColdPrezero);
        assert(pAbundant.deferSleepMs == kA825ScrubTouchDeferSleepMs);

        // Pool already 100% clean + no overflow during touch -> defer with 0 ms (park indefinitely).
        const auto pClean = tb376fcA825PlanScrubAction(
            false, true, kBaseNs, kBaseNs,
            k512MiB, 0ull, false,
            kA825ScrubSteadyReservePages, true, true);
        assert(pClean.deferForTouch && !pClean.allowUrgent && !pClean.allowColdPrezero);
        assert(pClean.deferSleepMs == 0u);
    }

    // 2. Post-touch-up 500 ms grace window boundary and unsigned-safe timestamp handling.
    {
        const uint64_t t499 = kBaseNs + UINT64_C(499000000);
        const auto p499 = tb376fcA825PlanScrubAction(
            false, false, t499, kBaseNs,
            k512MiB, k512MiB, false,
            kA825ScrubSteadyReservePages, true, false);
        assert(p499.touchRecent && p499.deferForTouch && !p499.allowUrgent && !p499.allowColdPrezero);
        assert(p499.deferSleepMs == kA825ScrubTouchDeferSleepMs);

        const uint64_t t500 = kBaseNs + UINT64_C(500000000);
        const auto p500 = tb376fcA825PlanScrubAction(
            false, false, t500, kBaseNs,
            k512MiB, k512MiB, false,
            kA825ScrubSteadyReservePages, true, false);
        assert(!p500.touchRecent && !p500.deferForTouch);
        assert(p500.allowOverflow && p500.allowUrgent && p500.allowColdPrezero);
        assert(p500.urgentReservePages == kA825ScrubSteadyReservePages);
        assert(p500.batchYieldMs == 0u && p500.coldSleepMs == kA825ScrubColdPrezeroSleepMs);
        assert(p500.deferSleepMs == 0u);

        // lastTouchNs == 0 or nowNs < lastTouchNs must never underflow or stick in touchRecent.
        assert(!tb376fcA825IsRecentWindow(false, kBaseNs, 0ull, kA825ScrubTouchGraceNs));
        assert(!tb376fcA825IsRecentWindow(false, kBaseNs - 1ull, kBaseNs, kA825ScrubTouchGraceNs));
    }

    // 3. Emergency low-watermark (< 128 MiB clean free) during touch scrubs strictly up to 128 MiB
    //    with a 2 ms batch yield and NEVER runs cold pre-zero; stops as soon as clean >= 128 MiB.
    {
        uint64_t cleanKiB = UINT64_C(100) << 10;  // 100 MiB clean
        uint32_t batches = 0u;
        for (uint32_t step = 0u; step < 32u; ++step) {
            const auto p = tb376fcA825PlanScrubAction(
                false, true, kBaseNs + step * UINT64_C(2000000), kBaseNs + step * UINT64_C(2000000),
                cleanKiB, k512MiB, false,
                kA825ScrubSteadyReservePages, true, true);
            if (cleanKiB < k128MiB) {
                assert(p.touchRecent && p.emergencyTouchScrub && !p.deferForTouch);
                assert(p.allowOverflow && p.allowUrgent && !p.allowColdPrezero);
                assert(p.urgentReservePages == kA825ScrubEmergencyReservePages);
                assert(p.batchYieldMs == kA825ScrubActiveYieldMs);
                assert(p.deferSleepMs == 0u);
                cleanKiB += (UINT64_C(2) << 10);  // 2 MiB batch scrubbed
                batches++;
            } else {
                assert(p.touchRecent && p.deferForTouch && !p.emergencyTouchScrub);
                assert(!p.allowUrgent && !p.allowColdPrezero);
                assert(p.deferSleepMs == kA825ScrubTouchDeferSleepMs);
                break;
            }
        }
        assert(batches == 14u && cleanKiB == k128MiB);

        // Pre-UI boot reserve (64 MiB < 128 MiB) must not be inflated to 128 MiB during touch.
        const uint64_t k64MiB = UINT64_C(64) << 10;
        const auto pPreUiOk = tb376fcA825PlanScrubAction(
            false, true, kBaseNs, kBaseNs,
            k64MiB, k512MiB, false,
            kA825ScrubPreUiReservePages, false, false);
        assert(pPreUiOk.deferForTouch && !pPreUiOk.emergencyTouchScrub);

        const auto pPreUiLow = tb376fcA825PlanScrubAction(
            false, true, kBaseNs, kBaseNs,
            k64MiB - 4ull, k512MiB, false,
            kA825ScrubPreUiReservePages, false, false);
        assert(pPreUiLow.emergencyTouchScrub && pPreUiLow.urgentReservePages == kA825ScrubPreUiReservePages);
        assert(pPreUiLow.batchYieldMs == kA825ScrubActiveYieldMs && !pPreUiLow.allowColdPrezero);
    }

    // 4. Non-touch GPU-busy rendering (momentum scroll / video) yields 2 ms on Pass 1
    //    and defers cold-DRAM pre-zero until GPU goes idle.
    {
        const uint64_t tPostTouch = kBaseNs + UINT64_C(1000000000);
        const auto pBusy = tb376fcA825PlanScrubAction(
            false, false, tPostTouch, kBaseNs,
            k512MiB, k512MiB, false,
            kA825ScrubSteadyReservePages, true, /*gpuBusy=*/true);
        assert(!pBusy.touchRecent && !pBusy.deferForTouch);
        assert(pBusy.allowOverflow && pBusy.allowUrgent && !pBusy.allowColdPrezero);
        assert(pBusy.urgentReservePages == kA825ScrubSteadyReservePages);
        assert(pBusy.batchYieldMs == kA825ScrubActiveYieldMs);
        assert(pBusy.deferSleepMs == kA825ScrubBusyColdDeferSleepMs);

        // Once all dirty pages are clean (or boot-defer disallows cold pre-zero), no periodic busy wakeups.
        const auto pBusyClean = tb376fcA825PlanScrubAction(
            false, false, tPostTouch, kBaseNs,
            k512MiB, 0ull, false,
            kA825ScrubSteadyReservePages, true, true);
        assert(!pBusyClean.allowColdPrezero && pBusyClean.deferSleepMs == 0u);

        const auto pBusyBootDef = tb376fcA825PlanScrubAction(
            false, false, tPostTouch, kBaseNs,
            k512MiB, k512MiB, false,
            kA825ScrubBootUiReservePages, false, true);
        assert(!pBusyBootDef.allowColdPrezero && pBusyBootDef.deferSleepMs == 0u);
    }

    // 5. S2Idle standby preserves sleep reserve (256 MiB, no cold pre-zero, 0 defer wakeups).
    {
        const auto pSleep = tb376fcA825PlanScrubAction(
            /*isAsleep=*/true, /*touchActive=*/true, kBaseNs, kBaseNs,
            k512MiB, k512MiB, true,
            kA825ScrubSleepReservePages, false, true);
        assert(!pSleep.deferForTouch && !pSleep.allowColdPrezero);
        assert(pSleep.allowOverflow && pSleep.allowUrgent);
        assert(pSleep.urgentReservePages == kA825ScrubSleepReservePages);
        assert(pSleep.batchYieldMs == 0u && pSleep.deferSleepMs == 0u);
    }
}

static void testDpuLatchGuardPolicyAndConcurrency() {
    static_assert(kA825DpuLatchGuardMaxWaitUs == 40000u,
                  "DPU latch guard max wait must cover 30 Hz frames (33.3 ms)");
    // 1. Exact gate predicate
    assert(tb376fcA825DpuLatchGuardShouldWait(true, true, 1u, true, true));
    assert(tb376fcA825DpuLatchGuardShouldWait(true, true, 8u, true, true));
    assert(!tb376fcA825DpuLatchGuardShouldWait(false, true, 1u, true, true));
    assert(!tb376fcA825DpuLatchGuardShouldWait(true, false, 1u, true, true));
    assert(!tb376fcA825DpuLatchGuardShouldWait(true, true, 0u, true, true));
    assert(!tb376fcA825DpuLatchGuardShouldWait(true, true, 1u, false, true));
    assert(!tb376fcA825DpuLatchGuardShouldWait(true, true, 1u, true, false));

    // 2. Bounded remaining-wait arithmetic
    assert(tb376fcA825DpuLatchGuardRemainingUs(5000ull, 5000ull, 40000u) == 40000u);
    assert(tb376fcA825DpuLatchGuardRemainingUs(5000ull, 4000ull, 40000u) == 40000u);
    assert(tb376fcA825DpuLatchGuardRemainingUs(5000ull, 6500ull, 40000u) == 38500u);
    assert(tb376fcA825DpuLatchGuardRemainingUs(5000ull, 45000ull, 40000u) == 0u);
    assert(tb376fcA825DpuLatchGuardRemainingUs(5000ull, 90000ull, 40000u) == 0u);
    assert(tb376fcA825DpuLatchGuardRemainingUs(5000ull, 5000ull, 0u) == 0u);

    // 3. Zero-lost-wakeup lock+predicate stress across 400 concurrent flip->latch cycles
    for (uint32_t iter = 0u; iter < 400u; ++iter) {
        std::mutex lk;
        std::condition_variable cv;
        std::atomic<uint32_t> latchPending{1u};
        std::atomic<bool> started{true};
        std::atomic<bool> done{false};

        std::thread submitter([&]() {
            std::unique_lock<std::mutex> g(lk);
            while (tb376fcA825DpuLatchGuardShouldWait(
                       true, true, 1u,
                       started.load(std::memory_order_acquire),
                       latchPending.load(std::memory_order_acquire) != 0u)) {
                cv.wait(g);
            }
            done.store(true, std::memory_order_release);
        });

        if ((iter & 1u) != 0u) {
            std::this_thread::yield();
        }
        {
            std::lock_guard<std::mutex> g(lk);
            if ((iter & 3u) == 3u) {
                started.store(false, std::memory_order_release);
            } else {
                latchPending.store(0u, std::memory_order_release);
            }
            cv.notify_all();
        }
        submitter.join();
        assert(done.load(std::memory_order_acquire));
    }

    // 4. Exact shown_surf PM4 scanner: match, 3rd-buffer skip, page-split 64b addr,
    //    23-tile IB2 deduplication, and strict fail-closed on malformed/nested/overflow streams.
    auto pkt4 = [](uint32_t reg, uint32_t cnt) -> uint32_t {
        return (4u << 28) | ((reg & 0x3FFFFu) << 8) | (cnt & 0x7Fu);
    };
    auto pkt7 = [](uint32_t op, uint32_t cnt) -> uint32_t {
        return (7u << 28) | ((op & 0x7Fu) << 16) | (cnt & 0x7FFFu);
    };
    const Tb376fcA825IovaRange shownRng = { 0x104000000ull, 0x104000000ull + 0x01d46000ull, 0u, 0u };
    const uint64_t thirdBufIova = 0x108000000ull;

    // 4a. 3rd-buffer (S2) render pass + CP_MEM_WRITE (0x3D) + 23-tile duplicate IB2 -> 0 hit, 1 unique IB2!
    {
        std::vector<uint32_t> ib1;
        ib1.push_back(pkt7(0x3Du, 3u)); // CP_MEM_WRITE (normal Turnip packet, must NOT fail-closed!)
        ib1.push_back(0x10001000u);
        ib1.push_back(0x00000001u);
        ib1.push_back(0xDEADBEEFu);
        ib1.push_back(pkt4(0x8820u, 3u));
        ib1.push_back(0x1234u);
        ib1.push_back(static_cast<uint32_t>(thirdBufIova & 0xFFFFFFFFull));
        ib1.push_back(static_cast<uint32_t>(thirdBufIova >> 32));
        for (uint32_t tile = 0u; tile < 23u; ++tile) {
            ib1.push_back(pkt7(0x3Fu, 3u)); // CP_INDIRECT_BUFFER -> same draw_cs IB2
            ib1.push_back(0x20001000u);
            ib1.push_back(0x00000001u);
            ib1.push_back(64u);
        }
        Tb376fcA825Pm4ScanCtx ctx{};
        tb376fcA825Pm4ScanInit(&ctx, &shownRng, 1u, true);
        assert(!tb376fcA825Pm4ScanFeed(&ctx, ib1.data(), static_cast<uint32_t>(ib1.size())));
        assert(!tb376fcA825Pm4ScanFinishStream(&ctx));
        assert(!ctx.hit && !ctx.failClosed);
        assert(ctx.childCount == 1u);
        assert(ctx.childIbs[0].iova == 0x120001000ull && ctx.childIbs[0].dwords == 64u);
    }
    // 4a2. CP_MEM_WRITE (0x3D) targeting shown_surf MUST still trigger exact HIT!
    {
        const uint32_t mw[] = {
            pkt7(0x3Du, 3u),
            static_cast<uint32_t>(shownRng.lo & 0xFFFFFFFFull),
            static_cast<uint32_t>(shownRng.lo >> 32),
            0x12345678u,
        };
        Tb376fcA825Pm4ScanCtx ctx{};
        tb376fcA825Pm4ScanInit(&ctx, &shownRng, 1u, true);
        assert(tb376fcA825Pm4ScanFeed(&ctx, mw, 4u) && ctx.hit && !ctx.failClosed);
    }

    // 4b. Direct hit at mid-surface offset (e.g. bottom 2-row strip) split across two 1-dword chunks!
    {
        const uint64_t stripAddr = shownRng.lo + 2188ull * (3504ull * 4ull);
        const uint32_t ib[] = {
            pkt4(0x88f0u, 2u),
            static_cast<uint32_t>(stripAddr & 0xFFFFFFFFull),
            static_cast<uint32_t>(stripAddr >> 32),
        };
        Tb376fcA825Pm4ScanCtx ctx{};
        tb376fcA825Pm4ScanInit(&ctx, &shownRng, 1u, true);
        assert(!tb376fcA825Pm4ScanFeed(&ctx, &ib[0], 2u));  // ends with lo32 at chunk boundary
        assert(tb376fcA825Pm4ScanFeed(&ctx, &ib[2], 1u));   // hi32 in next page -> EXACT HIT!
        assert(ctx.hit && !ctx.failClosed);
    }

    // 4c. Exact boundary check: lo-1 and hi must NOT match; lo and hi-1 MUST match
    {
        const uint64_t cases[4] = { shownRng.lo - 4ull, shownRng.lo, shownRng.hi - 4ull, shownRng.hi };
        const bool expect[4]    = { false,              true,        true,               false };
        for (int c = 0; c < 4; ++c) {
            const uint32_t ib[] = {
                pkt4(0x8820u, 2u),
                static_cast<uint32_t>(cases[c] & 0xFFFFFFFFull),
                static_cast<uint32_t>(cases[c] >> 32),
            };
            Tb376fcA825Pm4ScanCtx ctx{};
            tb376fcA825Pm4ScanInit(&ctx, &shownRng, 1u, false);
            const bool got = tb376fcA825Pm4ScanFeed(&ctx, ib, 3u) || tb376fcA825Pm4ScanFinishStream(&ctx);
            assert(got == expect[c]);
            assert(!ctx.failClosed);
        }
    }

    // 4d. Strict fail-closed cases: nested IB3 inside IB2, unknown pkt type, indirect chain, truncated pkt, >32 IB2s
    {
        // Nested CP_INDIRECT_BUFFER inside IB2 (allowChildIbs=false)
        const uint32_t nested[] = { pkt7(0x3Fu, 3u), 0x30000000u, 1u, 16u };
        Tb376fcA825Pm4ScanCtx ctx{};
        tb376fcA825Pm4ScanInit(&ctx, &shownRng, 1u, false);
        assert(tb376fcA825Pm4ScanFeed(&ctx, nested, 4u) && ctx.hit && ctx.failClosed);
    }
    {
        // Unknown packet type (type 0)
        const uint32_t badHdr[] = { 0x00001234u };
        Tb376fcA825Pm4ScanCtx ctx{};
        tb376fcA825Pm4ScanInit(&ctx, &shownRng, 1u, true);
        assert(tb376fcA825Pm4ScanFeed(&ctx, badHdr, 1u) && ctx.hit && ctx.failClosed);
    }
    {
        // CP_INDIRECT_BUFFER_CHAIN (0x57)
        const uint32_t chain[] = { pkt7(0x57u, 3u), 0x30000000u, 1u, 16u };
        Tb376fcA825Pm4ScanCtx ctx{};
        tb376fcA825Pm4ScanInit(&ctx, &shownRng, 1u, true);
        assert(tb376fcA825Pm4ScanFeed(&ctx, chain, 4u) && ctx.hit && ctx.failClosed);
    }
    {
        // Truncated packet at end of IB
        const uint32_t trunc[] = { pkt4(0x8820u, 4u), 0x1u, 0x2u };
        Tb376fcA825Pm4ScanCtx ctx{};
        tb376fcA825Pm4ScanInit(&ctx, &shownRng, 1u, true);
        assert(!tb376fcA825Pm4ScanFeed(&ctx, trunc, 3u));
        assert(tb376fcA825Pm4ScanFinishStream(&ctx) && ctx.hit && ctx.failClosed);
    }
    {
        // > 32 unique child IB2s -> fail-closed
        std::vector<uint32_t> many;
        for (uint32_t k = 0u; k <= kA825Pm4ScanMaxChildIbs; ++k) {
            many.push_back(pkt7(0x3Fu, 3u));
            many.push_back(0x20000000u + k * 0x1000u);
            many.push_back(1u);
            many.push_back(16u);
        }
        Tb376fcA825Pm4ScanCtx ctx{};
        tb376fcA825Pm4ScanInit(&ctx, &shownRng, 1u, true);
        assert(tb376fcA825Pm4ScanFeed(&ctx, many.data(), static_cast<uint32_t>(many.size())));
        assert(ctx.hit && ctx.failClosed);
    }
    {
        // Empty target list -> fail-closed
        Tb376fcA825Pm4ScanCtx ctx{};
        tb376fcA825Pm4ScanInit(&ctx, nullptr, 0u, true);
        assert(ctx.hit && ctx.failClosed);
    }
}

}  // namespace

int main() {
    testBootArgResolver();
    testPwrupReglist();
    testBusyRejectionsAndMode0();
    testMode1GxIfpcAndOobReleaseWake();
    testMode2SlumberWakeAndFallbacks();
    testMode2BCxSlumberAndWarmReboot();
    testMode2BStockPreIfpcHelpers();
    testMode2BNonIfpcCxSlumberAndCheckpoints();
    testMode2BWarmWakeSecureExitAndAoFence();
    testBoot02PoolScrubberPolicy();
    testDispPacing01SmoothGovP14();
    testWcSafeMemHelpers();
    testStandbyPollCoalescingHelpers();
    testOverflowCacheTrim();
    testF202ColdBootEpssLift();
    testDpuScanPa0RingAndOverflow();
    testMultiRunPoolPmapWcombGuard();
    testWave5cPoolBeforeOvfPriority();
    testSecondaryOpenTurnipWait();
    testCamPaceAndTier2Bw11();
    testTouchActiveIdGuard();
    testAppExecCpuLaunchBoost();
    testAppExecWarmGraceAndPeakDieGuard();
    testMetal120HzTuning();
    testAutoloopZeroHzParkAndDirectWake();
    testDcvsAndWatchZeroHzS2IdlePark();
    testGpuDcvsResponsiveness();
    testScrubberTouchDeferralAndEmergencyWatermark();
    testDpuLatchGuardPolicyAndConcurrency();
    std::printf("PASS: Adreno 825 GPU IFPC (modes 0/1/2A/2B Non-IFPC CX Slumber + Warm-Wake No-SECVID-TSB/HFI-Check/gmuBuf-Zero/cx_st=930..936, GPU-WAKE-BOOST-01, AppExecCpuLaunchBoost, Metal120HzTuning, GpuDcvsResponsiveness, ScrubberTouchDeferral, Autoloop-0Hz-Park+DirectWake, DCVS+Watch-0Hz-S2IdlePark, BOOT-02 512M-BootScrub, Multi-Tier 74/78/81/83C + Decoupled cpuSevere/gpuSevere + Tier2-BW11 + CamPace 250ms/45ms + TouchActiveIdGuard + CPU80/75C + BootPkg78C + PackedCap, OVF-TRIM-30s/512M/S2Idle+Concurrent, Cold-Boot EPSS<68C/64C-Hyst + Autoloop 5s + MultiRun-PMAP-WCOMB + PoolBeforeOvf + SecondaryOpenWait, 100x+50x soak) ASan+UBSan\n");
    return 0;
}
