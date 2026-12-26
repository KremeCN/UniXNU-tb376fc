// SPDX-License-Identifier: BSD-2-Clause-Patent
// Persistent Adreno 825 (Gen8.6.0, SM8735) Production Core Bring-Up (v8):
// - Silicon-verified Adreno 825 core initialization with debug IOSleep stalls removed
// - Clears GBIF_HALT (0x03c45)=0 & RBBM_GBIF_HALT (0x0000a)=0 + readback post-OOB_GPU_SET
// - Programs PIPE_BR RB_LPAC_GMEM_PROTECT (0x08e0a)=0x0c000000 + LPAC GMEM/trap ranges per gen8_start
// - CP_ME_INIT -> TZ PAS (pas_id=13) gen80000_zap.mbn load -> CP_SET_SECURE_MODE(0) ->
//   PIPE_BR RB_GC_GMEM_PROTECT (0x08e09)=0x02600000 -> clear aperture (0x0081c=0)
#include "Tb376fcAdreno825Internal.h"
#include <string.h>

// ============================================================================
// Pure-Core: O(1) L3-Reclaiming SMMU PT Pool, Cool DCVS/EPSS Governor, TSENS v2
// Compiles identically for XNU arm64e kernel and Host ASan+UBSan unit tests.
// ============================================================================

void tb376fcA825PtPoolInit(
    A825PtPool *pool,
    uint64_t *virtBase,
    uint64_t physBase,
    uint32_t totalPages,
    uint16_t *livePteCount,
    uint32_t *parentL2Slot,
    uint32_t *freeNext) {
    if (!pool) return;
    tb376fcA825ZeroBytes(pool, sizeof(*pool));
    pool->virtBase = virtBase;
    pool->physBase = physBase;
    pool->totalPages = totalPages;
    pool->freeHead = kA825PtFreeNone;
    pool->pendingFreeHead = kA825PtFreeNone;
    pool->pendingFreeTail = kA825PtFreeNone;
    pool->livePteCount = livePteCount;
    pool->parentL2Slot = parentL2Slot;
    pool->freeNext = freeNext;
    for (uint32_t i = 0u; i < totalPages; ++i) {
        if (livePteCount) livePteCount[i] = 0u;
        if (parentL2Slot) parentL2Slot[i] = kA825PtFreeNone;
        if (freeNext) freeNext[i] = kA825PtFreeNone;
    }
}

bool tb376fcA825PtPoolAllocPage(A825PtPool *pool, Tb376fcA825PtFlushFn flushFn, uint32_t *outIdx) {
    if (!pool || !pool->virtBase || !outIdx) return false;
    uint32_t idx = kA825PtFreeNone;
    if (pool->freeHead != kA825PtFreeNone) {
        idx = pool->freeHead;
        if (idx >= pool->totalPages || !pool->freeNext) return false;
        pool->freeHead = pool->freeNext[idx];
        pool->freeNext[idx] = kA825PtFreeNone;
        if (pool->freeCount > 0u) pool->freeCount--;
        pool->usedPages++;
        pool->reusedTotal++;
    } else if (pool->bumpPages < pool->totalPages) {
        idx = pool->bumpPages++;
        pool->usedPages++;
    } else {
        return false;
    }
    uint64_t *pg = pool->virtBase + static_cast<size_t>(idx) * 512u;
    for (uint32_t k = 0u; k < 512u; ++k) pg[k] = 0ull;
    if (flushFn) flushFn(pg, 4096u);
    if (pool->livePteCount) pool->livePteCount[idx] = 0u;
    if (pool->parentL2Slot) pool->parentL2Slot[idx] = kA825PtFreeNone;
    *outIdx = idx;
    return true;
}

bool tb376fcA825PtPoolMapRange4k(
    A825PtPool *pool,
    uint32_t l0Idx,
    uint64_t iova,
    uint64_t phys,
    size_t bytes,
    uint32_t attrIdx,
    uint32_t permMode,
    Tb376fcA825PtFlushFn flushFn) {
    if (!pool || !pool->virtBase || l0Idx >= pool->totalPages) return false;
    if (bytes == 0u) return true;
    const uint64_t pages = (bytes + 0xfffu) >> 12;
    const uint64_t sh = (attrIdx == 0u) ? (UINT64_C(3) << 8) : (UINT64_C(2) << 8);
    uint64_t ap = 0ull, xn = 0ull;
    if (permMode == kA825PtPrivRwx) { ap = UINT64_C(0) << 6; xn = UINT64_C(1) << 54; }
    else if (permMode == kA825PtUserRx) { ap = UINT64_C(3) << 6; xn = 0ull; }
    else { ap = UINT64_C(1) << 6; xn = UINT64_C(3) << 53; }
    const uint64_t leaf = UINT64_C(0x3) | (static_cast<uint64_t>(attrIdx & 7u) << 2) | ap | sh | (UINT64_C(1) << 10) | xn;
    uint32_t dirtyL3 = kA825PtFreeNone;
    uint32_t dirtyMin = 512u, dirtyMax = 0u;
    auto flushL3Run = [&]() {
        if (dirtyL3 != kA825PtFreeNone && dirtyMin <= dirtyMax && flushFn) {
            uint64_t *l3 = pool->virtBase + static_cast<size_t>(dirtyL3) * 512u;
            flushFn(&l3[dirtyMin], static_cast<size_t>(dirtyMax - dirtyMin + 1u) * sizeof(uint64_t));
        }
        dirtyL3 = kA825PtFreeNone; dirtyMin = 512u; dirtyMax = 0u;
    };
    for (uint64_t p = 0ull; p < pages; ++p) {
        const uint64_t va = iova + (p << 12), pa = phys + (p << 12);
        const uint32_t ix[4] = {
            static_cast<uint32_t>((va >> 39) & 0x1ffu), static_cast<uint32_t>((va >> 30) & 0x1ffu),
            static_cast<uint32_t>((va >> 21) & 0x1ffu), static_cast<uint32_t>((va >> 12) & 0x1ffu),
        };
        uint32_t cur = l0Idx;
        for (uint32_t lvl = 0u; lvl < 3u; ++lvl) {
            uint64_t *tbl = pool->virtBase + static_cast<size_t>(cur) * 512u;
            const uint64_t d = tbl[ix[lvl]];
            if ((d & 3ull) == 0ull) {
                uint32_t child = 0u;
                if (!tb376fcA825PtPoolAllocPage(pool, flushFn, &child)) { flushL3Run(); return false; }
                if (lvl == 2u && pool->parentL2Slot) {
                    pool->parentL2Slot[child] = (cur << 9) | (ix[2] & 0x1ffu);
                }
                tbl[ix[lvl]] = (pool->physBase + (static_cast<uint64_t>(child) << 12)) | UINT64_C(0x3);
                if (flushFn) flushFn(&tbl[ix[lvl]], sizeof(uint64_t));
                cur = child;
            } else {
                const uint64_t childPhys = d & UINT64_C(0x0000fffffffff000);
                if (childPhys < pool->physBase) { flushL3Run(); return false; }
                const uint64_t diff = (childPhys - pool->physBase) >> 12;
                if (diff >= pool->totalPages) { flushL3Run(); return false; }
                cur = static_cast<uint32_t>(diff);
            }
        }
        if (dirtyL3 != cur) { flushL3Run(); dirtyL3 = cur; }
        uint64_t &pte = pool->virtBase[static_cast<size_t>(cur) * 512u + ix[3]];
        if ((pte & 3ull) == 0ull && pool->livePteCount) {
            pool->livePteCount[cur]++;
        }
        pte = (pa & UINT64_C(0x0000fffffffff000)) | leaf;
        if (ix[3] < dirtyMin) dirtyMin = ix[3];
        if (ix[3] > dirtyMax) dirtyMax = ix[3];
    }
    flushL3Run();
    return true;
}

void tb376fcA825PtPoolUnmapRange4k(
    A825PtPool *pool,
    uint32_t l0Idx,
    uint64_t iova,
    size_t bytes,
    Tb376fcA825PtFlushFn flushFn) {
    if (!pool || !pool->virtBase || l0Idx >= pool->totalPages || bytes == 0u) return;
    const uint64_t pages = (bytes + 0xfffu) >> 12;
    uint32_t dirtyL3 = kA825PtFreeNone;
    uint32_t dirtyMin = 512u, dirtyMax = 0u;
    auto flushL3Run = [&]() {
        if (dirtyL3 != kA825PtFreeNone && dirtyMin <= dirtyMax && flushFn) {
            uint64_t *l3 = pool->virtBase + static_cast<size_t>(dirtyL3) * 512u;
            flushFn(&l3[dirtyMin], static_cast<size_t>(dirtyMax - dirtyMin + 1u) * sizeof(uint64_t));
        }
        dirtyL3 = kA825PtFreeNone; dirtyMin = 512u; dirtyMax = 0u;
    };
    for (uint64_t p = 0ull; p < pages; ++p) {
        const uint64_t va = iova + (p << 12);
        const uint32_t ix[4] = {
            static_cast<uint32_t>((va >> 39) & 0x1ffu), static_cast<uint32_t>((va >> 30) & 0x1ffu),
            static_cast<uint32_t>((va >> 21) & 0x1ffu), static_cast<uint32_t>((va >> 12) & 0x1ffu),
        };
        uint32_t cur = l0Idx;
        bool valid = true;
        uint32_t missLvl = 3u;
        for (uint32_t lvl = 0u; lvl < 3u; ++lvl) {
            const uint64_t d = pool->virtBase[static_cast<size_t>(cur) * 512u + ix[lvl]];
            if ((d & 3ull) == 0ull) { valid = false; missLvl = lvl; break; }
            const uint64_t childPhys = d & UINT64_C(0x0000fffffffff000);
            if (childPhys < pool->physBase) { valid = false; break; }
            const uint64_t diff = (childPhys - pool->physBase) >> 12;
            if (diff >= pool->totalPages) { valid = false; break; }
            cur = static_cast<uint32_t>(diff);
        }
        if (!valid) {
            if (missLvl == 2u) {
                const uint64_t skip = static_cast<uint64_t>(512u - ix[3]);
                const uint64_t rem = pages - p;
                const uint64_t adv = (skip < rem) ? skip : rem;
                if (adv > 1ull) p += (adv - 1ull);
            }
            continue;
        }
        uint64_t &pte = pool->virtBase[static_cast<size_t>(cur) * 512u + ix[3]];
        if ((pte & 3ull) == 0ull) continue;
        if (dirtyL3 != cur) { flushL3Run(); dirtyL3 = cur; }
        pte = 0ull;
        if (ix[3] < dirtyMin) dirtyMin = ix[3];
        if (ix[3] > dirtyMax) dirtyMax = ix[3];
        if (pool->livePteCount && pool->parentL2Slot && pool->freeNext) {
            if (pool->livePteCount[cur] > 0u) pool->livePteCount[cur]--;
            if (pool->livePteCount[cur] == 0u && pool->parentL2Slot[cur] != kA825PtFreeNone) {
                flushL3Run();
                const uint32_t packed = pool->parentL2Slot[cur];
                const uint32_t l2Idx = packed >> 9;
                const uint32_t l2Slot = packed & 0x1ffu;
                if (l2Idx < pool->totalPages) {
                    uint64_t *l2Tbl = pool->virtBase + static_cast<size_t>(l2Idx) * 512u;
                    l2Tbl[l2Slot] = 0ull;
                    if (flushFn) flushFn(&l2Tbl[l2Slot], sizeof(uint64_t));
                }
                pool->parentL2Slot[cur] = kA825PtFreeNone;
                pool->freeNext[cur] = kA825PtFreeNone;
                if (pool->pendingFreeTail != kA825PtFreeNone) {
                    pool->freeNext[pool->pendingFreeTail] = cur;
                } else {
                    pool->pendingFreeHead = cur;
                }
                pool->pendingFreeTail = cur;
                pool->pendingFreeCount++;
                if (pool->usedPages > 0u) pool->usedPages--;
                pool->reclaimedTotal++;
            }
        }
    }
    flushL3Run();
}

uint32_t tb376fcA825PtPoolCommitTlbFlush(A825PtPool *pool) {
    if (!pool || !pool->freeNext || pool->pendingFreeHead == kA825PtFreeNone) return 0u;
    const uint32_t moved = pool->pendingFreeCount;
    pool->freeNext[pool->pendingFreeTail] = pool->freeHead;
    pool->freeHead = pool->pendingFreeHead;
    pool->freeCount += moved;
    pool->pendingFreeHead = kA825PtFreeNone;
    pool->pendingFreeTail = kA825PtFreeNone;
    pool->pendingFreeCount = 0u;
    return moved;
}

bool tb376fcA825DecodeTsensV2(uint32_t rawStatus, int32_t *outDeciC) {
    if (!outDeciC) return false;
    if ((rawStatus & (1u << 21)) == 0u) return false;
    const uint32_t code = rawStatus & 0xfffu;
    const int32_t deciC = ((code & 0x800u) != 0u)
                              ? static_cast<int32_t>(code | ~0xfffu)
                              : static_cast<int32_t>(code);
    if (deciC < -200 || deciC > 1250) return false;
    *outDeciC = deciC;
    return true;
}

uint32_t tb376fcA825PickEpssRow(
    const uint32_t *mhz,
    const uint32_t *cores,
    uint32_t rows,
    uint32_t domainIdx,
    uint32_t targetMhz) {
    if (!mhz || rows == 0u) return 0u;
    uint32_t maxRow = rows - 1u;
    if (domainIdx == 2u && rows >= 2u) {
        maxRow = rows - 2u;  // preserve 1-step thermal headroom below absolute peak on prime core
    }
    uint32_t best = 0u;
    bool foundAny = false;
    for (uint32_t i = 0u; i <= maxRow; ++i) {
        if (domainIdx != 2u && cores && cores[i] == 1u) continue;
        if (!foundAny) { best = i; foundAny = true; }
        if (mhz[i] <= targetMhz) {
            best = i;
        }
    }
    if (!foundAny) {
        for (uint32_t i = 0u; i <= maxRow; ++i) {
            if (mhz[i] <= targetMhz) best = i;
        }
    }
    return best;
}

// Stage 2B: Weak C-ABI hooks overridden by libtb376fc_power.a
// (Tb376fcEpssSmooth.h). Layout parity verified by static_assert in test_gpu_thermal_gov.cpp.
// When unlinked or tb376fc-smooth=0, returns 0 so KMD runs the fallback seamlessly.
extern "C" {
__attribute__((weak)) int tb376fc_epss_eval_governor_v2(void *st, const void *in, void *out) {
    (void)st; (void)in; (void)out;
    return 0;
}
__attribute__((weak)) uint32_t tb376fc_epss_tier_mhz(uint32_t tier, uint32_t domain) {
    (void)tier; (void)domain;
    return 0u;
}
__attribute__((weak)) uint64_t tb376fc_epss_boot_turbo_limit_ns(void) {
    return 0ull;
}
__attribute__((weak)) void tb376fc_epss_tier_lock(void) {}
__attribute__((weak)) void tb376fc_epss_tier_unlock(void) {}
__attribute__((weak)) void tb376fc_epss_trace_freq_change(
    uint32_t cluster,
    uint32_t oppRow,
    uint32_t freqMhz,
    uint32_t prevFreqMhz,
    uint32_t reason,
    uint32_t rampLatUs) {
    (void)cluster; (void)oppRow; (void)freqMhz; (void)prevFreqMhz; (void)reason; (void)rampLatUs;
}
__attribute__((weak)) uint32_t tb376fc_epss_compute_touch_fast_tier(
    uint32_t panelOn,
    uint32_t s2idleState,
    uint32_t activeContacts,
    bool tsensValid,
    int32_t tsensCpuDeciC,
    int32_t tsensMaxDeciC,
    uint32_t packedThermalCapState) {
    (void)panelOn; (void)s2idleState; (void)activeContacts;
    (void)tsensValid; (void)tsensCpuDeciC; (void)tsensMaxDeciC; (void)packedThermalCapState;
    return 0u;
}
__attribute__((weak)) void tb376fc_epss_apply_responsiveness_hooks(
    uint64_t nowNs,
    uint32_t s2idleState,
    bool touchActive,
    bool gpuBusy,
    uint32_t recentGpuUs,
    bool launchTurboActive,
    bool tsensValid,
    int32_t tsensCpuDeciC,
    int32_t tsensGpuDeciC,
    int32_t tsensMaxDeciC,
    bool turboThermalBlocked,
    bool thermalCapped,
    bool cpuSevereThermal,
    bool severeThermal,
    uint32_t *ioCpuTier,
    uint32_t *ioTgtOpp,
    uint32_t *ioTgtBw,
    uint32_t *outReason) {
    (void)nowNs; (void)s2idleState; (void)touchActive; (void)gpuBusy;
    (void)recentGpuUs; (void)launchTurboActive; (void)tsensValid;
    (void)tsensCpuDeciC; (void)tsensGpuDeciC; (void)tsensMaxDeciC;
    (void)turboThermalBlocked; (void)thermalCapped; (void)cpuSevereThermal; (void)severeThermal;
    (void)ioCpuTier; (void)ioTgtOpp; (void)ioTgtBw;
    if (outReason) *outReason = 0u;
}
}

void tb376fcA825EvalGovernor(A825GovState *st, const A825GovInput *in, A825GovOutput *out) {
    if (!st || !in || !out) return;
#if !defined(TB376FC_A825_HOST_TEST)
    if (tb376fc_epss_eval_governor_v2(st, in, out) != 0) return;
#endif
    uint32_t dtMs = 20u;
    if (st->lastTickNs != 0ull && in->nowNs >= st->lastTickNs) {
        const uint64_t rawMs = (in->nowNs - st->lastTickNs) / 1000000ull;
        dtMs = (rawMs > 500ull) ? 500u : static_cast<uint32_t>(rawMs);
    }
    st->lastTickNs = in->nowNs;

    // decoupled SM8735P 3nm on-die TSENS junction thermal protection
    // (calibrated on SM8735P silicon: eliminates 93-97 C boot junction spike & t3<->t1 bang-bang):
    //   - Proactive turbo yield: engage >= 68.0 C (680), clear <= 60.0 C (600) -> t3 steps cleanly to t2 (N3E knee)
    //   - CPU soft cap (backup): engage >= 78.0 C (780), clear <= 70.0 C (700) -> CPU <= ThermalCap (t1)
    //   - GPU soft cap (backup): engage >= 78.0 C (780), clear <= 70.0 C (700) -> GPU <= OPP 5 (688 MHz, BW 7)
    //   - Severe pkg (backup):   engage >= 86.0 C (860), clear <= 78.0 C (780) -> CPU <= ThermalCap, GPU <= OPP 3
    int32_t gpuDeciC = in->tsensMaxDeciC;
    if (in->tsensValid) {
        const int32_t cpuD = (in->tsensCpuDeciC > 0) ? in->tsensCpuDeciC : in->tsensMaxDeciC;
        const int32_t gpuD = (in->tsensGpuDeciC > 0) ? in->tsensGpuDeciC : in->tsensMaxDeciC;
        const int32_t pkgD = (in->tsensMaxDeciC > 0) ? in->tsensMaxDeciC : ((cpuD > gpuD) ? cpuD : gpuD);
        gpuDeciC = gpuD;
        if (cpuD >= 680) st->turboThermalBlocked = true;
        else if (cpuD <= 600) st->turboThermalBlocked = false;
        if (cpuD >= 780) st->thermalCapped = true;
        else if (cpuD <= 700) st->thermalCapped = false;
        if (gpuD >= 780) st->gpuThermalCapped = true;
        else if (gpuD <= 700) st->gpuThermalCapped = false;
        if (pkgD >= 860) st->severeThermal = true;
        else if (pkgD <= 780) st->severeThermal = false;
    }

    const uint32_t idleOpp = (in->idleOppFloor >= 1u && in->idleOppFloor <= 5u) ? in->idleOppFloor : 1u;
    const uint32_t idleBw = (in->idleBwFloor >= 1u && in->idleBwFloor <= 6u) ? in->idleBwFloor : 3u;
    const uint32_t turboTier = st->turboThermalBlocked ? kA825CpuTierActiveEff : kA825CpuTierLaunchTurbo;
    uint32_t tgtOpp = st->curOpp ? st->curOpp : 5u;
    uint32_t tgtBw = st->curBw ? st->curBw : 7u;
    uint32_t cpuTier = kA825CpuTierActiveEff;

    // Treat a freshly retired frame (recentGpuUs > 0) as active so a heavy frame finishing right
    // as touch lifts is never discarded before boosting OPP / refreshing heavyHoldMs!
    const bool active = in->touchActive || in->gpuBusy || (in->recentGpuUs > 0u);
    if (active) {
        st->idleMs = 0u;
        cpuTier = in->launchTurboActive ? turboTier : kA825CpuTierActiveEff;

        // 120 Hz (8333 us) frame-budget protection with 1200 ms monotonic hold & 1-tier step-down:
        //   <= 3600 us (no touch): stay cool at OPP 5 (688 MHz, BW 7)
        //   >  3600 us or active touch: OPP 8  ( 937 MHz, BW 9)
        //   >  5200 us: OPP 10 (1100 MHz, BW 11 = full LPDDR5X-8533)
        //   >  7000 us: OPP 11 (1150 MHz, BW 11, gated to GPU die < 75.0 C)
        uint32_t reqOpp = 5u;
        uint32_t reqBw = 7u;
        if (in->recentGpuUs > 7000u && (!in->tsensValid || gpuDeciC < 750)) {
            reqOpp = 11u; reqBw = 11u;
        } else if (in->recentGpuUs > 5200u) {
            reqOpp = 10u; reqBw = 11u;
        } else if (in->recentGpuUs > 3600u || in->touchActive) {
            reqOpp = 8u; reqBw = 9u;
        }

        const uint32_t holdRefreshUs = (st->curOpp >= 10u) ? 4500u : 3600u;
        if (reqOpp > 5u && reqOpp >= st->curOpp) {
            st->heavyHoldMs = 1200u;
            tgtOpp = reqOpp;
            tgtBw = reqBw;
        } else if (st->curOpp > 5u && in->recentGpuUs > holdRefreshUs) {
            // Still doing heavy work at curOpp (>4.5ms at OPP 10/11 or >3.6ms at OPP 8): hold smoothly!
            st->heavyHoldMs = 1200u;
            tgtOpp = st->curOpp;
            tgtBw = st->curBw;
        } else if (st->curOpp > 5u) {
            if (st->heavyHoldMs > 0u) {
                tgtOpp = st->curOpp;
                tgtBw = st->curBw;
                st->heavyHoldMs = (st->heavyHoldMs > dtMs) ? (st->heavyHoldMs - dtMs) : 0u;
            } else if (st->curOpp > 8u) {
                // Gradual 1-tier active step-down after 1.2s of <= 4.5 ms frames at OPP 10/11
                tgtOpp = 8u;
                tgtBw = 9u;
                st->heavyHoldMs = 400u;
            } else {
                tgtOpp = 5u;
                tgtBw = 7u;
                st->heavyHoldMs = 0u;
            }
        } else {
            tgtOpp = 5u;
            tgtBw = 7u;
            st->heavyHoldMs = 0u;
        }
    } else {
        if (st->idleMs < 60000u) {
            const uint32_t nxt = st->idleMs + dtMs;
            st->idleMs = (nxt > 60000u) ? 60000u : nxt;
        }
        st->heavyHoldMs = (st->heavyHoldMs > dtMs) ? (st->heavyHoldMs - dtMs) : 0u;

        if (st->idleMs >= 1200u) {
            // True idle: GPU ice-cool at OPP 1 (264 MHz, BW 3), CPU Idle (614/787 MHz) unless boot/launch turbo
            st->heavyHoldMs = 0u;
            cpuTier = in->launchTurboActive ? turboTier : kA825CpuTierIdle;
            tgtOpp = idleOpp;
            tgtBw = idleBw;
        } else if (st->idleMs >= 600u) {
            // Animation/gesture ended: step down cleanly to transitional OPP 3 (510 MHz, BW 6)
            st->heavyHoldMs = 0u;
            cpuTier = in->launchTurboActive ? turboTier : kA825CpuTierActiveEff;
            tgtOpp = 3u;
            tgtBw = 6u;
        } else {
            // Brief inter-frame / inter-sweep gap (< 600 ms): preserve boosted OPP while heavyHoldMs > 0!
            cpuTier = in->launchTurboActive ? turboTier : kA825CpuTierActiveEff;
            if (st->heavyHoldMs > 0u && st->curOpp > 5u) {
                tgtOpp = st->curOpp;
                tgtBw = st->curBw;
            } else {
                tgtOpp = (st->curOpp > 5u) ? 5u : (st->curOpp ? st->curOpp : 5u);
                tgtBw = (tgtOpp <= 3u) ? 6u : 7u;
            }
        }
    }

    if (st->severeThermal) {
        if (tgtOpp > 3u) tgtOpp = 3u;
        if (tgtBw > 6u) tgtBw = 6u;
        if (cpuTier > kA825CpuTierThermalCap) cpuTier = kA825CpuTierThermalCap;
    } else {
        if (st->thermalCapped && cpuTier > kA825CpuTierThermalCap) {
            cpuTier = kA825CpuTierThermalCap;
        }
        if (st->gpuThermalCapped) {
            if (tgtOpp > 5u) tgtOpp = 5u;
            if (tgtBw > 7u) tgtBw = 7u;
        } else if (in->tsensValid && gpuDeciC >= 750 && tgtOpp > 10u) {
            // Avoid 0x1b0 max-voltage OPP 11 above 75.0 C GPU die; keep 1100 MHz + full BW 11!
            tgtOpp = 10u;
            tgtBw = 11u;
        }
    }

    st->curOpp = tgtOpp;
    st->curBw = tgtBw;
    out->tgtOpp = tgtOpp;
    out->tgtBw = tgtBw;
    out->cpuTier = cpuTier;
    out->turboThermalBlocked = st->turboThermalBlocked;
    out->thermalCapped = st->thermalCapped;
    out->gpuThermalCapped = st->gpuThermalCapped;
    out->severeThermal = st->severeThermal;
}

uint32_t tb376fcA825CalcImportAttrIdx(
    bool isImport,
    bool isDpuScan,
    uint32_t writeback,
    bool mairLlccPool,
    bool llccImports) {
    // 1. DPU direct-scanout surfaces MUST be NC (attrIdx=1, MAIR 0x44, OSH) for APPS_SMMU CB2.
    if (isDpuScan) return 1u;
    // 2. Explicit writeback=1 (KMD internal CP diagnostic probe only; Turnip always passes 0).
    if (writeback != 0u) return 0u;
    // 3. GPU-pool / pageable-wc / KMD BOs: attrIdx=2 (MAIR 0xF4, LLCC SCID=9 Outer-WBWA) when active.
    if (!isImport) return mairLlccPool ? 2u : 1u;
    // 4. ALL non-scanout imports (BOTH hc=0 WC and hc=1 cacheable DRAM, BOTH ro=1 and ro=0!)
    //    use attrIdx=2 (LLCC Outer-WBWA) when LLCC imports are enabled — NEVER false CPU-DSU attrIdx=0!
    return (llccImports && mairLlccPool) ? 2u : 1u;
}

bool tb376fcA825PageAlignRange(
    uint64_t addr,
    uint64_t bytes,
    uint64_t maxBytes,
    uint64_t *outAddr,
    uint64_t *outBytes) {
    if (!addr || !bytes || !maxBytes || !outAddr || !outBytes) return false;
    if (bytes - 1ull > UINT64_MAX - addr) return false;
    const uint64_t start = addr & ~UINT64_C(4095);
    const uint64_t rawEnd = addr + bytes;
    if (rawEnd > UINT64_MAX - UINT64_C(4095)) return false;
    const uint64_t end = (rawEnd + UINT64_C(4095)) & ~UINT64_C(4095);
    if (end <= start) return false;
    const uint64_t len = end - start;
    if (len > maxBytes) return false;
    *outAddr = start;
    *outBytes = len;
    return true;
}

bool tb376fcA825MatchImportRange(
    uint64_t boUserAddr,
    uint64_t boBytes,
    uint64_t reqAddr,
    uint64_t reqBytes,
    uint64_t *outSubOff) {
    if (!boUserAddr || !boBytes || !reqAddr || !reqBytes) return false;
    if (boBytes - 1ull > UINT64_MAX - boUserAddr) return false;
    if (reqBytes - 1ull > UINT64_MAX - reqAddr) return false;
    if (reqAddr < boUserAddr) return false;
    const uint64_t subOff = reqAddr - boUserAddr;
    if (subOff > boBytes || reqBytes > boBytes - subOff) return false;
    if (outSubOff) *outSubOff = subOff;
    return true;
}

#ifndef TB376FC_A825_HOST_TEST

#include <pexpert/pexpert.h>
#include <kern/clock.h>

A825CoreState gA825{};

namespace {

static inline uint32_t rdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

static inline uint64_t rdCntvct(void) {
    uint64_t v = 0ull;
    __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(v));
    return v;
}

static bool isForbiddenPhys36(uint64_t phys, uint64_t bytes) {
    if (bytes == 0ull || bytes - 1ull > UINT64_MAX - phys) return true;
    if (phys + bytes > kA825Phys36Limit) return true;
    return tb376fcIoGpuIsForbiddenPhysRange(phys, bytes);
}

static bool mapMmioWin(uint64_t phys, uint64_t size, A825MmioWin *out) {
    tb376fcA825ZeroBytes(out, sizeof(*out));
    IOMemoryDescriptor *d = IOMemoryDescriptor::withPhysicalAddress(
        static_cast<IOPhysicalAddress>(phys), static_cast<IOByteCount>(size), kIODirectionInOut);
    if (!d) return false;
    IOMemoryMap *m = d->map(kIOMapInhibitCache);
    if (!m) { d->release(); return false; }
    out->desc = d; out->map = m;
    out->virt = static_cast<uintptr_t>(m->getVirtualAddress());
    out->phys = phys; out->size = size;
    return true;
}

static void unmapMmioWin(A825MmioWin *w) {
    if (!w) return;
    if (w->map) w->map->release();
    if (w->desc) w->desc->release();
    tb376fcA825ZeroBytes(w, sizeof(*w));
}

static void a825PtFlushCb(const void *addr, size_t len) {
    a825DcacheCleanInv(addr, len);
}

static bool ptAllocPage(uint32_t *outIdx) {
    return tb376fcA825PtPoolAllocPage(&gA825.ptPool, a825PtFlushCb, outIdx);
}

static bool enableCbcr(uintptr_t base, uint64_t off, uint32_t *outVal) {
    uint32_t v = a825Rd32(base, off);
    a825Wr32(base, off, v | 1u);
    for (uint32_t k = 0u; k < 2000u; ++k) {
        v = a825Rd32(base, off);
        if ((v & 0x80000000u) == 0u) { *outVal = v; return true; }
        IODelay(5);
    }
    *outVal = v;
    return false;
}

static bool enableGdsc(uintptr_t base, uint64_t off, uint32_t *outVal) {
    uint32_t v = a825Rd32(base, off);
    a825Wr32(base, off, v & ~1u);
    for (uint32_t k = 0u; k < 4000u; ++k) {
        v = a825Rd32(base, off);
        if ((v & 0x80000000u) != 0u) { *outVal = v; return true; }
        IODelay(5);
    }
    *outVal = v;
    return false;
}

static bool disableCbcr(uintptr_t base, uint64_t off, uint32_t *outVal) {
    uint32_t v = a825Rd32(base, off);
    a825Wr32(base, off, v & ~1u);
    for (uint32_t k = 0u; k < 2000u; ++k) {
        v = a825Rd32(base, off);
        if ((v & 0x80000000u) != 0u) { *outVal = v; return true; }
        IODelay(5);
    }
    *outVal = v;
    return false;
}

// Stock gcc-tuna.ko gcc_gpu_gpll0_cph_clk_src (0x71150) has halt_check = 0x810000 (BRANCH_HALT_SKIP):
// set CLK_ENABLE (BIT 0) and delay without polling CLK_OFF (BIT 31).
static void enableCbcrSkip(uintptr_t base, uint64_t off) {
    const uint32_t v = a825Rd32(base, off);
    a825Wr32(base, off, v | 1u);
    IODelay(10);
}

// Stock gpucc-tuna.ko gpu_cc_ahb_clk (0x90bc, BRANCH_HALT_DELAY) & gcc_gpu_gpll0_cph_clk_src
// (0x71150, BRANCH_HALT_SKIP): clear CLK_ENABLE (BIT 0) and delay without polling CLK_OFF (BIT 31).
static void disableCbcrDelay(uintptr_t base, uint64_t off) {
    const uint32_t v = a825Rd32(base, off);
    a825Wr32(base, off, v & ~1u);
    IODelay(10);
}

// Stock clk-qcom.ko clk_branch_toggle (0x107dc..0x10804) for HWCG-capable GCC branches
// (gcc_gpu_gemnoc_gfx_clk 0x71010, gcc_qmip_gpu_ahb_clk 0x71008): if HW_CTL (BIT 1) is set,
// hardware controls clock gating so skip polling CLK_OFF (BIT 31).
static bool disableCbcrHwcg(uintptr_t base, uint64_t off, uint32_t *outVal) {
    const uint32_t v = a825Rd32(base, off);
    a825Wr32(base, off, v & ~1u);
    if ((v & 2u) != 0u) {
        IODelay(10);
        if (outVal) *outVal = a825Rd32(base, off);
        return true;
    }
    return disableCbcr(base, off, outVal);
}

static uint32_t a825MmioRdCb(void *ctx, uint64_t off) {
    return a825Rd32(*static_cast<const uintptr_t *>(ctx), off);
}

static void a825MmioWrCb(void *ctx, uint64_t off, uint32_t val) {
    a825Wr32(*static_cast<const uintptr_t *>(ctx), off, val);
}

static void a825MmioDelayCb(void *, uint32_t us) {
    IODelay(us);
}

static bool enableCxGdscMode2B(uintptr_t g, uint32_t *outVal) {
    // Stock gpucc-tuna.ko + clk-qcom.ko gdsc_enable (0x16214..0x16240) & gdsc_poll_status (0x16428):
    // Configure wait/retain (en_rest=2, en_few=2, clk_dis=8, RETAIN_FF_ENABLE), clear HW_CTRL/SW_OVERRIDE
    // & SW_COLLAPSE, poll gds_hw_ctrl (0x99094) BIT(31) == 1, wait 1 us, then re-assert RETAIN_FF_ENABLE.
    uint32_t v = (a825Rd32(g, kA825GpuccCxGdscOff) & ~(kA825GxGdscWaitRetMask | 1u)) |
                 kA825GpuccCxGdscWaitRetVal;
    a825Wr32(g, kA825GpuccCxGdscOff, v);
    for (uint32_t k = 0u; k < 4000u; ++k) {
        const uint32_t hw = a825Rd32(g, kA825GpuccCxGdscHwCtrlOff);
        if ((hw & 0x80000000u) != 0u) {
            IODelay(1);
            a825Wr32(g, kA825GpuccCxGdscOff, a825Rd32(g, kA825GpuccCxGdscOff) | (UINT32_C(1) << 11));
            *outVal = hw;
            return true;
        }
        IODelay(5);
    }
    *outVal = a825Rd32(g, kA825GpuccCxGdscHwCtrlOff);
    return false;
}

static bool disableCxGdscMode2B(uintptr_t g, uint32_t *outHwCtrl, uint32_t *outCfgGdscr) {
    // Exact stock clk-qcom.ko gdsc_disable/gdsc_toggle_logic (0x15f14..0x15f38, VOTABLE 500 us wait)
    // + msm_kgsl.ko kgsl_cx_gdsc_event (0x98f20..0x99038): set SW_COLLAPSE (BIT 0), wait 500 us,
    // then poll GPU_CC_CX_CFG_GDSCR (0x03d99084) BIT(15) (GDSC_POWER_DOWN_COMPLETE) up to 100 ms!
    const uint32_t v = a825Rd32(g, kA825GpuccCxGdscOff);
    a825Wr32(g, kA825GpuccCxGdscOff, v | 1u);
    IODelay(500);
    bool pwrDownOk = false;
    uint32_t cfg = a825Rd32(g, kA825GpuccCxCfgGdscrOff);
    if (tb376fcA825CxGdscPowerDownComplete(cfg)) {
        pwrDownOk = true;
    } else {
        for (uint32_t k = 0u; k < 1000u; ++k) {
            IODelay(100);
            cfg = a825Rd32(g, kA825GpuccCxCfgGdscrOff);
            if (tb376fcA825CxGdscPowerDownComplete(cfg)) {
                pwrDownOk = true;
                break;
            }
        }
    }
    if (outCfgGdscr) *outCfgGdscr = cfg;
    if (outHwCtrl) *outHwCtrl = a825Rd32(g, kA825GpuccCxGdscHwCtrlOff);
    return pwrDownOk;
}

static bool configHubClk200Mhz(uintptr_t g) {
    // Stock gpucc-tuna.ko gpu_cc_hub_clk_src (0x993ec/0x993f0, HW_CLK_CTRL_MODE):
    // gpll0_out_main (cfg=5) / 3 = 200 MHz via exact clk_rcg2_enable (ROOT_EN + BIT(20) HW_CLK_CTRL)!
    uintptr_t ctx = g;
    return tb376fcA825Rcg2SwitchHwCtrl(
        a825MmioRdCb, a825MmioWrCb, a825MmioDelayCb, &ctx,
        kA825GpuccHubClkSrcCmdOff, kA825GpuccHubClkSrcCfgOff, kA825GpuccHubClkSrc200MhzCfg);
}

// Stock gpucc-tuna.ko (gpu_cc_pll0_config + ftbl_gpu_cc_gmu_clk_src) + clk-qcom.ko
// (clk_lucid_evo_pll_configure + _alpha_pll_lucid_evo_enable, clk_alpha_pll_regs+0xfa):
// Configure/lock gpu_cc_pll0 (1000 MHz VCO -> even /2 = 500 MHz) and switch gpu_cc_gmu_clk_src
// (0x99318/0x9931c, HW_CLK_CTRL_MODE) to 500 MHz (cfg=2, pre_div=1). Mode 2B ONLY.
static bool configGmuClk500Mhz(uintptr_t g) {
    const uint32_t preMode = a825Rd32(g, kA825GpuccPll0ModeOff);
    const uint32_t preOp = a825Rd32(g, kA825GpuccPll0OpmodeOff);
    if ((preMode & UINT32_C(0x80000001)) != UINT32_C(0x80000001) || (preOp & 1u) == 0u) {
        if ((a825Rd32(g, kA825GpuccPll0LValOff) & 0xffffu) == 0u) {
            a825Wr32(g, kA825GpuccPll0UserCtlOff, a825Rd32(g, kA825GpuccPll0UserCtlOff) | 0x7u);
            a825Wr32(g, kA825GpuccPll0ModeOff, preMode & ~0x4u);
            a825Wr32(g, kA825GpuccPll0LValOff,     UINT32_C(0x44440034));
            a825Wr32(g, kA825GpuccPll0AlphaOff,    UINT32_C(0x00001555));
            a825Wr32(g, kA825GpuccPll0CfgCtlOff,   UINT32_C(0x20485699));
            a825Wr32(g, kA825GpuccPll0CfgCtlUOff,  UINT32_C(0x00182261));
            a825Wr32(g, kA825GpuccPll0CfgCtlU1Off, UINT32_C(0x82aa299c));
            a825Wr32(g, kA825GpuccPll0UserCtlOff,  UINT32_C(0x00000407));
            a825Wr32(g, kA825GpuccPll0UserCtlUOff, UINT32_C(0x00000005));
            a825Wr32(g, kA825GpuccPll0TestCtlOff,  UINT32_C(0x00000000));
            a825Wr32(g, kA825GpuccPll0TestCtlUOff, UINT32_C(0x00000003));
            a825Wr32(g, kA825GpuccPll0TestCtlU1Off,UINT32_C(0x00009000));
            a825Wr32(g, kA825GpuccPll0TestCtlU2Off,UINT32_C(0x00000034));
            a825Wr32(g, kA825GpuccPll0ModeOff, a825Rd32(g, kA825GpuccPll0ModeOff) & ~1u);
        }
        a825Wr32(g, kA825GpuccPll0ModeOff, a825Rd32(g, kA825GpuccPll0ModeOff) | 0x4u);
        a825Wr32(g, kA825GpuccPll0OpmodeOff, 1u);
        bool locked = false;
        for (uint32_t k = 0u; k < 400u; ++k) {
            if ((a825Rd32(g, kA825GpuccPll0ModeOff) & UINT32_C(0x80000000)) != 0u) {
                locked = true;
                break;
            }
            IODelay(5);
        }
        if (!locked) return false;
        a825Wr32(g, kA825GpuccPll0ModeOff, a825Rd32(g, kA825GpuccPll0ModeOff) | 1u);
    }
    if ((a825Rd32(g, kA825GpuccPll0ModeOff) & UINT32_C(0x80000001)) != UINT32_C(0x80000001)) {
        return false;
    }
    uintptr_t ctx = g;
    return tb376fcA825Rcg2SwitchHwCtrl(
        a825MmioRdCb, a825MmioWrCb, a825MmioDelayCb, &ctx,
        kA825GpuccGmuClkSrcCmdOff, kA825GpuccGmuClkSrcCfgOff, kA825GpuccGmuClkSrc500MhzCfg);
}

// Stock clk-qcom.ko clk_rcg2_disable (0xc488) + _alpha_pll_lucid_evo_disable (0x94f0..0x952c):
// Park gpu_cc_gmu_clk_src to bi_tcxo (cfg=0) WITH BIT(20) HW_CLK_CTRL + ROOT_EN=0, then PLL0 standby.
static void parkGmuClkAndPll0Standby(uintptr_t g) {
    uintptr_t ctx = g;
    (void)tb376fcA825Rcg2SwitchHwCtrl(
        a825MmioRdCb, a825MmioWrCb, a825MmioDelayCb, &ctx,
        kA825GpuccGmuClkSrcCmdOff, kA825GpuccGmuClkSrcCfgOff, 0u);
    a825Wr32(g, kA825GpuccPll0ModeOff, a825Rd32(g, kA825GpuccPll0ModeOff) & ~1u);
    a825Wr32(g, kA825GpuccPll0OpmodeOff, 0u);
}

// Stock clk-qcom.ko clk_rcg2_disable (0xc488) on gpu_cc_hub_clk_src + gcc_gpu_gpll0_cph_clk_src off:
// Park gpu_cc_hub_clk_src to bi_tcxo (cfg=0) WITH BIT(20) HW_CLK_CTRL + ROOT_EN=0, then gate parent 0x71150.
static void parkHubClkAndGpll0Off(uintptr_t g, uintptr_t gcc) {
    uintptr_t ctx = g;
    (void)tb376fcA825Rcg2SwitchHwCtrl(
        a825MmioRdCb, a825MmioWrCb, a825MmioDelayCb, &ctx,
        kA825GpuccHubClkSrcCmdOff, kA825GpuccHubClkSrcCfgOff, 0u);
    if (gcc && (a825Rd32(gcc, kA825GccGpuGpll0CphCbcrOff) & 1u) != 0u) {
        disableCbcrDelay(gcc, kA825GccGpuGpll0CphCbcrOff);
    }
}

static void configGxGdscWaitRet(uintptr_t g) {
    // Stock gpucc-tuna.ko gx_clkctl_gx_gdsc (0x68024): en_rest=2, en_few=2, clk_dis=15, RETAIN_FF_ENABLE
    // while preserving SW_COLLAPSE (BIT 0) so GMU retains autonomous GX headswitch control.
    const uint32_t v = a825Rd32(g, kA825GxClkctlGdscOff);
    a825Wr32(g, kA825GxClkctlGdscOff, (v & ~kA825GxGdscWaitRetMask) | kA825GxGdscWaitRetVal);
}

static void smmuTlbSync(uint64_t cbOff) {
    a825Wr32(gA825.smmuBase, cbOff + 0x618u, 0u);
    a825Wr32(gA825.smmuBase, cbOff + 0x7f0u, 0xffffffffu);
    for (uint32_t i = 0u; i < 4000u; ++i) {
        if ((a825Rd32(gA825.smmuBase, cbOff + 0x7f4u) & 1u) == 0u) break;
        IODelay(1);
    }
}

static bool smmuProgramBank(uint64_t cbOff, uint32_t bank, uint32_t smrSlot, uint16_t sid, uint16_t asid, uint64_t l0Phys) {
    const uint32_t preCbar = a825Rd32(gA825.smmuBase, gA825.gr1Off + 4u * bank);
    const uint32_t cbar = (preCbar & ~UINT32_C(0x0003f000)) | UINT32_C(0x0001f000);
    const uint32_t tcr2 = (UINT32_C(7) << 15) | (UINT32_C(1) << 4) | UINT32_C(1);
    const uint32_t tcr = UINT32_C(0x80803510);
    const uint64_t ttbr0 = (static_cast<uint64_t>(asid) << 48) | (l0Phys & UINT64_C(0x0000fffffffff000));

    a825Wr32(gA825.smmuBase, cbOff + 0x000u, 0u);
    a825Wr32(gA825.smmuBase, gA825.gr1Off + 0x800u + 4u * bank, 1u);
    a825Wr32(gA825.smmuBase, gA825.gr1Off + 4u * bank, cbar);
    a825Wr32(gA825.smmuBase, cbOff + 0x004u, UINT32_C(0x32b));
    a825Wr32(gA825.smmuBase, cbOff + 0x010u, tcr2);
    a825Wr32(gA825.smmuBase, cbOff + 0x030u, tcr);
    a825Wr32(gA825.smmuBase, cbOff + 0x020u, static_cast<uint32_t>(ttbr0 & 0xffffffffull));
    a825Wr32(gA825.smmuBase, cbOff + 0x024u, static_cast<uint32_t>(ttbr0 >> 32));
    a825Wr32(gA825.smmuBase, cbOff + 0x028u, 0u);
    a825Wr32(gA825.smmuBase, cbOff + 0x02cu, 0u);
    a825Wr32(gA825.smmuBase, cbOff + 0x038u, UINT32_C(0x00f444ff));
    a825Wr32(gA825.smmuBase, cbOff + 0x03cu, 0u);
    a825Wr32(gA825.smmuBase, cbOff + 0x058u, UINT32_C(0xc00001fe));

    a825Wr32(gA825.smmuBase, 0xc00u + 4u * smrSlot, bank & 0xffu);
    a825Wr32(gA825.smmuBase, 0x800u + 4u * smrSlot, UINT32_C(0x80000000) | static_cast<uint32_t>(sid & 0x7fffu));
    smmuTlbSync(cbOff);
    a825Wr32(gA825.smmuBase, cbOff + 0x000u, UINT32_C(0x00000167));
    const uint32_t sctlr = a825Rd32(gA825.smmuBase, cbOff + 0x000u);
    const uint32_t fsr = a825Rd32(gA825.smmuBase, cbOff + 0x058u) & UINT32_C(0xc00001fe);
    return ((sctlr & 1u) != 0u) && (fsr == 0u);
}

static void smmuQuiesceBank(uint64_t cbOff, uint32_t smrSlot) {
    a825Wr32(gA825.smmuBase, 0x800u + 4u * smrSlot, 0u);
    a825Wr32(gA825.smmuBase, cbOff + 0x000u, 0u);
    smmuTlbSync(cbOff);
}

// (Dynamic CPU EPSS + RO TSENS v2.8.0 implemented below with external linkage)

// LLCC v6 Slice Configuration: SM8735 (tuna) 4-bank LLCC v6 slice configuration + activation
// Verified directly from stock vendor_boot_b llcc-qcom.ko (tuna_data + llcc_v6_reg_offset +
// qcom_llcc_cfg_program + llcc_update_act_ctrl) and msm_kgsl.ko gen8_start (0x52250..0x522c0).
//   LLCC_GPU    (usecase 12) -> SCID  9: max_cap=4736 KiB (0x1280), prio=1, fixed=0, bonus=0x00ffffff, wrsc=1, wrsc_cache=1
//   LLCC_GPUHTW (usecase 11) -> SCID 11: max_cap= 256 KiB (0x0100), prio=1, fixed=1, bonus=0x00ffffff, wrsc=0, wrsc_cache=0
static void a825InitLlccLocked(uintptr_t g) {
    uint32_t wantLlcc = 1u;
    (void)PE_parse_boot_argn("tb376fc-llcc", &wantLlcc, sizeof(wantLlcc));
    if (wantLlcc == 0u) {
        IOLog("[tb376fc-llcc] disabled by tb376fc-llcc=0\n");
        return;
    }
    A825MmioWin llcc0{}, bcastOr{}, bcastAnd{};
    if (!mapMmioWin(UINT64_C(0x24800000), UINT64_C(0x00068000), &llcc0) ||
        !mapMmioWin(UINT64_C(0x26800000), UINT64_C(0x00068000), &bcastOr) ||
        !mapMmioWin(UINT64_C(0x26c00000), UINT64_C(0x00010000), &bcastAnd)) {
        IOLog("[tb376fc-llcc] MMIO map failed\n");
        unmapMmioWin(&bcastAnd); unmapMmioWin(&bcastOr); unmapMmioWin(&llcc0);
        return;
    }
    const uint32_t hwInfo = a825Rd32(bcastOr.virt, 0x64000u);
    const uint32_t status0 = a825Rd32(llcc0.virt, 0x6400cu);
    const uint32_t numBanks = status0 >> 28;
    const uint32_t majorGe6 = (hwInfo >> 25);
    if (majorGe6 < 3u || numBanks == 0u || numBanks > 8u) {
        IOLog("[tb376fc-llcc] skip unexpected hw=0x%08x st0=0x%08x banks=%u\n", hwInfo, status0, numBanks);
        unmapMmioWin(&bcastAnd); unmapMmioWin(&bcastOr); unmapMmioWin(&llcc0);
        return;
    }
    auto cfgAndActivate = [&](uint32_t scid, uint32_t maxCapKb, uint32_t prio, uint32_t fixedSz,
                              uint32_t bonusWays, bool wrscEn, bool wrscCacheEn,
                              uint32_t *outPreSt, uint32_t *outPostSt) -> bool {
        const uint64_t attrOff = static_cast<uint64_t>(scid) << 6;
        const uint64_t actOff = static_cast<uint64_t>(scid) << 12;
        *outPreSt = a825Rd32(bcastOr.virt, actOff + 0x4u);
        // LLCC v6 ATTR0..3 per qcom_llcc_cfg_program (0x1334..0x1568):
        a825Wr32(bcastOr.virt, 0x41000u + attrOff, 0u);
        a825Wr32(bcastOr.virt, 0x41008u + attrOff, bonusWays);
        a825Wr32(bcastOr.virt, 0x41010u + attrOff, ((fixedSz & 1u) << 8) | ((prio & 7u) << 12));
        const uint32_t capPerBank = ((maxCapKb << 10) / numBanks) >> 6;
        a825Wr32(bcastOr.virt, 0x41014u + attrOff, capPerBank);
        const uint32_t bit = UINT32_C(1) << (scid & 31u);
        a825Wr32(bcastOr.virt, 0x42000u, a825Rd32(bcastOr.virt, 0x42000u) & ~bit);
        const uint32_t rWrsc = a825Rd32(bcastOr.virt, 0x42080u);
        a825Wr32(bcastOr.virt, 0x42080u, wrscEn ? (rWrsc | bit) : (rWrsc & ~bit));
        const uint32_t rWrscC = a825Rd32(bcastOr.virt, 0x42088u);
        a825Wr32(bcastOr.virt, 0x42088u, wrscCacheEn ? (rWrscC | bit) : (rWrscC & ~bit));
        __asm__ volatile("dsb sy" ::: "memory");
        // Exact llcc_update_act_ctrl(scid, act_ctrl=2, status=2):
        a825Wr32(bcastOr.virt, actOff + 0x0u, 0x3u);
        __asm__ volatile("dsb sy" ::: "memory");
        a825Wr32(bcastOr.virt, actOff + 0x0u, 0x2u);
        __asm__ volatile("dsb sy" ::: "memory");
        bool compOk = false;
        for (uint32_t us = 0u; us < 2000u; ++us) {
            if ((a825Rd32(bcastAnd.virt, actOff + 0x4u) & 0x10u) != 0u) { compOk = true; break; }
            IODelay(1);
        }
        bool actOk = false;
        if (compOk) {
            for (uint32_t us = 0u; us < 2000u; ++us) {
                if ((a825Rd32(bcastOr.virt, actOff + 0x4u) & 0x2u) == 0u) { actOk = true; break; }
                IODelay(1);
            }
        }
        if (compOk && actOk) {
            a825Wr32(bcastOr.virt, actOff + 0x8u, 0x1u);
            __asm__ volatile("dsb sy" ::: "memory");
        }
        *outPostSt = a825Rd32(bcastOr.virt, actOff + 0x4u);
        return compOk && actOk;
    };
    uint32_t pre9 = 0u, post9 = 0u, pre11 = 0u, post11 = 0u;
    const bool ok9 = cfgAndActivate(9u, 4736u, 1u, 0u, 0x00ffffffu, true, true, &pre9, &post9);
    const bool ok11 = cfgAndActivate(11u, 256u, 1u, 1u, 0x00ffffffu, false, false, &pre11, &post11);
    uint32_t gbif0 = 0u, gbif1 = 0u;
    if (ok9) {
        // Exact gen8_start (0x52260..0x5229c) GPU GBIF SCID=9 routing:
        const uint32_t scid = 9u;
        gbif1 = (scid << 24) | (scid << 18) | (scid << 12) | (scid << 6) | scid;
        gbif0 = 0x100u | (scid << 22) | (scid << 16) | (scid << 10);
        a825GpuWr(g, 0x03c02u, gbif1);
        a825GpuWr(g, 0x03c01u, gbif0);
    }
    IOLog("[tb376fc-llcc] hw=0x%08x banks=%u sc9=(pre=0x%x post=0x%x ok=%u) sc11=(pre=0x%x post=0x%x ok=%u) gbif=(0x%08x,0x%08x)\n",
          hwInfo, numBanks, pre9, post9, ok9 ? 1u : 0u, pre11, post11, ok11 ? 1u : 0u,
          a825GpuRd(g, 0x03c01u), a825GpuRd(g, 0x03c02u));
    unmapMmioWin(&bcastAnd); unmapMmioWin(&bcastOr); unmapMmioWin(&llcc0);
}

static bool a825InitGxPipelineLocked(bool isRecovery, bool isWarmCxWake = false) {
    // Production 3D slice init (exact TB376FC gen8_start + TZ PAS zap_id=13):
    const uintptr_t g = gA825.gpuSubsys.virt;
    auto gpuWr64 = [g](uint32_t reg, uint64_t val) {
        a825GpuWr(g, reg, static_cast<uint32_t>(val & 0xffffffffull));
        a825GpuWr(g, reg + 1u, static_cast<uint32_t>(val >> 32));
    };
    auto setPipe = [g](uint32_t pipe) {
        a825GpuWr(g, 0x0081cu, pipe << 12);  // CP_APERTURE_CNTL_HOST
        __asm__ volatile("dsb sy" ::: "memory");
    };
    auto pipeWr = [&](uint32_t pipe, uint32_t reg, uint32_t val) { setPipe(pipe); a825GpuWr(g, reg, val); };

    const bool isMode2B = (gA825.ifpc.mode >= kA825IfpcModeCxSlumber);
    const bool warmStockOrder = isMode2B && isWarmCxWake;
    const bool logWakeCp = warmStockOrder &&
                           ((gA825.ifpc.lastLogMask & (UINT32_C(1) << 15)) == 0u);
    auto wakeCp = [&](uint32_t step, uint32_t a, uint32_t b) {
        if (logWakeCp) {
            IOLog("[tb376fc-gpu-ifpc] cx_st=%u a=0x%x b=0x%x\n", step, a, b);
            // USB-SLEEP-01 polls every 50 ms when display is asleep -> 75 ms flush guarantees
            // zero lost checkpoints on 1st warm wake from 9321..936 (0 ms on wake #2+)!
            IOSleep((step >= 933u || step == 9321u) ? 75u : 15u);
        }
    };
    if (!warmStockOrder) {
        setPipe(0u);
        // Cold boot & Modes 0/1/2: preserve exact live-proven Step A ordering!
        a825GpuWr(g, 0x03c45u, 0u);
        (void)a825GpuRd(g, 0x03c45u);
        a825GpuWr(g, 0x0000au, 0u);
        (void)a825GpuRd(g, 0x0000au);
        a825GpuWr(g, 0x008b6u, UINT32_C(0x007f007f));
        a825GpuWr(g, 0x0f803u, 0u);
        if (isMode2B) {
            // Exact stock msm_kgsl.ko gen8_start (0x5248c..0x524d8)
            a825GpuWr(g, 0x0f800u, UINT32_C(0xf0000000));
            a825GpuWr(g, 0x0f801u, 0u);
            a825GpuWr(g, 0x0f802u, UINT32_C(0x10000000));
        } else {
            a825GpuWr(g, 0x0f800u, 0u);
            a825GpuWr(g, 0x0f801u, 0u);
            a825GpuWr(g, 0x0f802u, 0u);
        }
        a825GpuWr(g, 0x0010bu, UINT32_C(0x00000702));
        gpuWr64(0x00804u, UINT64_C(0x00050000));
        gpuWr64(0x00808u, UINT64_C(0x00050004));
        a825GpuWr(g, 0x00802u, UINT32_C(0x0000020c));
        gpuWr64(0x00800u, UINT64_C(0x00040000));
        gpuWr64(0x00816u, UINT64_C(0x00010000));
        gpuWr64(0x00818u, UINT64_C(0x00030000));
        a825GpuWr(g, 0x00815u, 1u);                                // CP_SQE_CNTL = 1 (unhalt)
        __asm__ volatile("dsb sy" ::: "memory");
        IODelay(50);
    }

    // Step B: GMEM + PIPE_BR RB_LPAC_GMEM_PROTECT (0x08e0a=0x0c000000) + LPAC GMEM + Trap + UBWC 5.0 + kNonCtxt
    // Exact stock gen8_start (0x518e4): write 0x0019e FIRST on warm wake before touching CP_APERTURE_CNTL_HOST.
    a825GpuWr(g, 0x0019eu, 0xffffffffu);                       // RBBM_PERFCTR_GPU_BUSY_MASKED
    const uint64_t gmemBase = UINT64_C(0x0000000004000000);
    const uint64_t trapBase = UINT64_C(0x0001fffffffff000);
    gpuWr64(0x00f08u, gmemBase);                               // UCHE_CCHE_GC_GMEM_RANGE_MIN
    gpuWr64(0x0ae10u, gmemBase);                               // SP_HLSQ_GC_GMEM_RANGE_MIN
    pipeWr(1u, 0x08e0au, UINT32_C(0x0c000000));                // PIPE_BR RB_LPAC_GMEM_PROTECT (msm_kgsl.ko:gen8_start)
    setPipe(0u);
    gpuWr64(0x00f0au, gmemBase);                               // UCHE_CCHE_LPAC_GMEM_RANGE_MIN
    gpuWr64(0x0ae12u, gmemBase);                               // SP_HLSQ_LPAC_GMEM_RANGE_MIN
    gpuWr64(0x00e08u, trapBase);                               // UCHE_TRAP_BASE
    gpuWr64(0x00e06u, trapBase);                               // UCHE_WRITE_THRU_BASE
    if (!warmStockOrder) {
        // Non-stock CCHE trap writes preserved on cold boot / Modes 0..2; omitted on warmStockOrder
        // to match stock msm_kgsl.ko gen8_start (0x519dc..0x51a18) 1:1.
        gpuWr64(0x00f06u, trapBase);                           // CCHE_TRAP_BASE
        gpuWr64(0x00f04u, trapBase);                           // CCHE_WRITE_THRU_BASE
    }
    a825GpuWr(g, 0x00460u, 1u);                                // RBBM_PERFCTR_CNTL
    a825GpuWr(g, 0x00500u, 1u);                                // RBBM_SLICE_PERFCTR_CNTL
    if (isMode2B) {
        // Exact stock gen8_start (0x51a50..0x51a84): BCL-aware 0x1fc41 before UBWC; on warmStockOrder
        // defer 0x23b0e/0x1fc40/0x1fc10 to stock position (0x51fa8..0x51fdc, right after 0x08e50).
        const uint32_t pwrSel1 = ((gA825.ifpc.mode2bFlags & kA825Mode2bFlagScmBclOk) != 0u)
            ? kA825ValGmuPwrCtrSelect1Bcl
            : kA825ValGmuPwrCtrSelect1Base;
        a825GpuWr(g, kA825RegGmuPwrCtrSelect1, pwrSel1);
        if (!warmStockOrder) {
            a825GpuWr(g, kA825RegGmuAoGpuCxBusyMask, UINT32_C(0xff000000));
            const uint32_t pwrSel0 = a825GpuRd(g, kA825RegGmuPwrCtrSelect0);
            a825GpuWr(g, kA825RegGmuPwrCtrSelect0, (pwrSel0 & ~UINT32_C(0xff)) | 0x20u);
            a825GpuWr(g, kA825RegGmuBootSlumberOption, 1u);
        }
    }

    pipeWr(2u, 0x08700u, 0x00000060u);
    pipeWr(1u, 0x08700u, 0x00000060u);
    pipeWr(1u, 0x08e08u, 0x00000006u);
    pipeWr(1u, 0x08f00u, 0x00020006u);
    setPipe(0u);
    a825GpuWr(g, 0x0ae02u, 0x00000026u);
    a825GpuWr(g, 0x0b604u, 0x00000006u);
    // Stock SM8735 gen8_start TPL1_BICUBIC_WEIGHTS_TABLE_0..18 (.rodata+0x2a890):
    static const uint32_t kTpl1Bicubic[19] = {
        0x3fe05ff4u, 0x3fa0ebeeu, 0x3f5193edu, 0x3f0243f0u, 0x00000000u,
        0x3fd093e8u, 0x3f4133dcu, 0x3ea1dfdbu, 0x3e0283e0u, 0x0000ac2bu,
        0x0000f01du, 0x00114412u, 0x0021980au, 0x0051ec05u, 0x0000380eu,
        0x3ff09001u, 0x3fc10bfau, 0x3f9193f7u, 0x3f7227f7u,
    };
    for (uint32_t bi = 0u; bi < 19u; ++bi) a825GpuWr(g, 0x0b607u + bi, kTpl1Bicubic[bi]);
    a825GpuWr(g, 0x00e11u, 0x00000080u);

    struct NonCtxt { uint32_t reg; uint32_t val; uint32_t pipeMask; };
    static const NonCtxt kNonCtxt[] = {
        { 0x00814u, 0x00000101u, 0x1u },
        { 0x08702u, 0x00000800u, 0x6u },
        { 0x09e0au, 0x00000001u, 0x6u },
        { 0x09e0du, 0x10010000u, 0x6u },
        { 0x09e64u, 0x00000002u, 0x6u },
        { 0x09e50u, 0x00000003u, 0x6u },
        { 0x09f20u, 0x00000200u, 0x6u },
        { 0x09e22u, 0x00500000u, 0x6u },
        { 0x09e23u, 0x00500050u, 0x6u },
        { 0x00e12u, 0x010240e0u, 0x1u },
        { 0x00008u, 0x22122212u, 0x1u },
        { 0x08e07u, 0x00000068u, 0x2u },
        { 0x08e09u, 0x02600000u, 0x2u },
        { 0x08f01u, 0x00000007u, 0x2u },
        { 0x08f02u, 0x00004000u, 0x2u },
        { 0x00440u, 0x00000001u, 0x1u },
        { 0x005ecu, 0x00000001u, 0x1u },
        { 0x00010u, 0x00000030u, 0x1u },
        { 0x00011u, 0x00000030u, 0x1u },
        { 0x0009du, 0x00000040u, 0x1u },
        { 0x0ae0fu, 0x0000003fu, 0x1u },
        { 0x0ae08u, 0x44000000u, 0x1u },
        { 0x0ae09u, 0x00c00000u, 0x1u },
        { 0x0ae0au, 0x00300000u, 0x1u },
        { 0x0ae6bu, 0x00000080u, 0x1u },
        { 0x0b600u, 0x10000000u, 0x1u },
        { 0x0b602u, 0x00000724u, 0x1u },
        { 0x00e01u, 0x00080000u, 0x1u },
        { 0x00f01u, 0x00001000u, 0x1u },
        { 0x00f02u, 0x00000800u, 0x1u },
        { 0x00e16u, 0x00000100u, 0x1u },
        { 0x00e10u, 0x00000020u, 0x1u },
        { 0x0a600u, 0x00008000u, 0x6u },
        { 0x0a639u, 0x00500050u, 0x6u },
        { 0x0a63au, 0x00600060u, 0x6u },
        { 0x0a63bu, 0x00200020u, 0x6u },
        { 0x0a63cu, 0x00000020u, 0x6u },
        { 0x09741u, 0x00000001u, 0x6u },
        { 0x00df0u, 0x00000800u, 0x1u },
    };
    for (uint32_t pipe = 0u; pipe <= 2u; ++pipe) {
        setPipe(pipe);
        for (const auto &r : kNonCtxt) {
            if (r.reg == 0x08e09u || r.reg == 0x00814u) continue;
            if ((r.pipeMask & (1u << pipe)) != 0u) a825GpuWr(g, r.reg, r.val);
        }
    }
    setPipe(0u);

    // Step C: 0x00814 + GMEM save/restore + CP_PROTECT=0 + LLCC GBIF SCID=9 + CP_APRIV_CNTL_PIPE
    a825GpuWr(g, 0x00814u, 0x00000101u);
    pipeWr(1u, 0x08e50u, 1u);
    if (warmStockOrder) {
        // Exact stock gen8_start (0x51fa8..0x51fdc): AO busy mask, power-ctr low byte 0x20, boot slumber option
        setPipe(0u);
        a825GpuWr(g, kA825RegGmuAoGpuCxBusyMask, UINT32_C(0xff000000));
        const uint32_t pwrSel0 = a825GpuRd(g, kA825RegGmuPwrCtrSelect0);
        a825GpuWr(g, kA825RegGmuPwrCtrSelect0, (pwrSel0 & ~UINT32_C(0xff)) | 0x20u);
        a825GpuWr(g, kA825RegGmuBootSlumberOption, 1u);
    }
    pipeWr(1u, 0x0084eu, 0u);
    pipeWr(2u, 0x0084eu, 0u);
    setPipe(0u);
    if (!isRecovery) {
        a825InitLlccLocked(g);
    } else {
        const uint32_t scid = 9u;
        const uint32_t gbif1 = (scid << 24) | (scid << 18) | (scid << 12) | (scid << 6) | scid;
        const uint32_t gbif0 = 0x100u | (scid << 22) | (scid << 16) | (scid << 10);
        a825GpuWr(g, 0x03c02u, gbif1);
        a825GpuWr(g, 0x03c01u, gbif0);
    }
    for (uint32_t pipe = 1u; pipe <= 7u; ++pipe) {
        if (pipe == 3u) continue;
        setPipe(pipe);
        a825GpuWr(g, 0x0084du, (pipe == 1u) ? 0x6fu : 0x0fu);
    }
    setPipe(0u);

    // Step D: RBBM hang detect + per-pipe CP int/hwfault masks
    a825GpuWr(g, 0x0002fu, UINT32_C(0x40cfffff));
    a825GpuWr(g, 0x0058fu, UINT32_C(0x40000000));
    for (uint32_t pipe = 1u; pipe <= 7u; ++pipe) {
        if (pipe == 3u) continue;
        setPipe(pipe);
        a825GpuWr(g, 0x008b8u, UINT32_C(0x07e83f7f));
        a825GpuWr(g, 0x008b4u, UINT32_C(0x0000077f));
    }
    setPipe(0u);

    if (warmStockOrder) {
        // Exact stock msm_kgsl.ko gen8_start (0x5247c..0x5251c) tail BEFORE HWCG & pwrup_reglist
        // (while SQE is still halted). NEVER touch AHB-SECURE 0x0f800..0x0f803 (gen8_0_0_ahb_secure_gpu_registers)
        // from NS-EL1 on warm wake after ZAP auth while GX is still in secure mode (0x0f400 == 1)!
        a825GpuWr(g, 0x008b6u, UINT32_C(0x007f007f));
        if (tb376fcA825ShouldWriteSecvidTsb(warmStockOrder, gA825.v8Diag.zapLoaded != 0u)) {
            a825GpuWr(g, 0x0f803u, 0u);
            a825GpuWr(g, 0x0f800u, UINT32_C(0xf0000000));
            a825GpuWr(g, 0x0f801u, 0u);
            a825GpuWr(g, 0x0f802u, UINT32_C(0xfffff000));
        }
        a825GpuWr(g, 0x0010bu, UINT32_C(0x00000702));
        wakeCp(932u, a825GpuRd(g, 0x008b6u), a825GpuRd(g, 0x0010bu));
    }

    // Exact gen8_cp_init_cmds: CP_THREAD_CONTROL(CONCURRENT_BIN_DISABLE) + CP_ME_INIT
    if (isMode2B) {
        // Exact stock gen8_start (0x52520..0x525fc): enable paired AO CGC (0x23b09..b) + GX HWCG (0x9a..9f).
        // Exact stock gen8_start (0x52604..0x52608 -> 0x52afc): build pwrup_reglist ONCE on cold boot
        // (while 0x0f400==0); on warm CX wake reuse the persistent 1512 B DMA buffer at IOVA 0x00050800
        // without re-reading protected GX registers while 0x0f400==1!
        Tb376fcA825IfpcHwOps hwOps{};
        a825IfpcMakeOps(&hwOps);
        const bool hwcgOk = tb376fcA825EnableGxHwcg(&hwOps);
        if (hwcgOk) {
            gA825.ifpc.mode2bFlags |= kA825Mode2bFlagGxHwcgOk;
        } else {
            gA825.ifpc.mode2bFlags &= static_cast<uint8_t>(~kA825Mode2bFlagGxHwcgOk);
        }
        if (warmStockOrder) {
            wakeCp(9321u, hwcgOk ? 1u : 0u, a825GpuRd(g, kA825RegRbbmClockStatus));
        }
        const bool alreadyBuilt = (gA825.ifpc.mode2bFlags & kA825Mode2bFlagPwrupPreMe) != 0u;
        if (tb376fcA825ShouldBuildPwrupReglist(warmStockOrder, alreadyBuilt, gA825.ifpc.pwrupBytes)) {
            auto pwRd = [](void *c, uint32_t reg) -> uint32_t {
                return a825GpuRd(*static_cast<const uintptr_t *>(c), reg);
            };
            auto pwWr = [](void *c, uint32_t reg, uint32_t val) {
                a825GpuWr(*static_cast<const uintptr_t *>(c), reg, val);
                __asm__ volatile("dsb sy" ::: "memory");
            };
            uintptr_t gCtx = g;
            const size_t pwBytes = tb376fcA825BuildPwrupReglist(
                gA825.gfxBuf.virt + 0x40800u, kA825PwrupReglistCapBytes,
                pwRd, pwWr, &gCtx, true, UINT32_C(0x02600000));
            gA825.ifpc.pwrupBytes = static_cast<uint32_t>(pwBytes);
            if (pwBytes == kA825PwrupReglistExpectedBytes) {
                gA825.ifpc.mode2bFlags |= kA825Mode2bFlagPwrupPreMe;
            }
        }
        a825DcacheCleanInv(gA825.gfxBuf.virt + 0x40800u, kA825PwrupReglistCapBytes);
        if (warmStockOrder) {
            // Stock gen8_hwsched_gpu_boot (0x5f8f8 kgsl_mmu_start -> 0x5f97c clear_fsr -> 0x5f9b0..0x5fa2c)
            // + gen8_rb_start (0x52e4c..0x52f20):
            // Reprogram SMMU CB0 & clear any stale global FSR while SQE is halted, keep stock
            // GEN8_GBIF_HALT=BIT(3) (NEVER overwrite with 0!), program RB0 + SQE + AQE bases,
            // verify GBIF_HALT_ACK[1:0]==0 (fail-closed before 0x00815=1!), then unhalt SQE!
            uint32_t preCb0Sctlr = 0u, postCb0Fsr = 0u;
            if (gA825.smmuBase) {
                const uint32_t gfsr = a825Rd32(gA825.smmuBase, 0x048u);
                if (gfsr != 0u) a825Wr32(gA825.smmuBase, 0x048u, gfsr);
                preCb0Sctlr = a825Rd32(gA825.smmuBase, gA825.cb0Off + 0x000u);
                gA825.cb0Ok = smmuProgramBank(
                    gA825.cb0Off, 0u, 0u, 0x0000u, 1u,
                    gA825.ptBuf.phys + (static_cast<uint64_t>(gA825.gfxL0) << 12));
                postCb0Fsr = gA825.cb0Ok
                    ? a825Rd32(gA825.smmuBase, gA825.cb0Off + 0x058u)
                    : UINT32_C(0xdead0000);
            }
            wakeCp(933u, preCb0Sctlr, postCb0Fsr);
            gpuWr64(0x00804u, UINT64_C(0x00050000));
            gpuWr64(0x00808u, UINT64_C(0x00050004));
            a825GpuWr(g, 0x00802u, UINT32_C(0x0000020c));
            gpuWr64(0x00800u, UINT64_C(0x00040000));
            gpuWr64(0x00816u, UINT64_C(0x00010000));
            gpuWr64(0x00818u, UINT64_C(0x00030000));
            gpuWr64(0x0081au, UINT64_C(0x00030000));
            uint32_t preGbifAck = 0u, postGbifAck = 0u;
            const bool gbifOk = tb376fcA825VerifyAndClearGbifHalt(&hwOps, &preGbifAck, &postGbifAck);
            wakeCp(9330u, (preGbifAck << 16) | (postGbifAck & 0xffffu), a825GpuRd(g, kA825RegGbifHalt));
            if (!gbifOk) {
                return false;
            }
            a825GpuWr(g, 0x00815u, 1u);                        // CP_SQE_CNTL = 1 (unhalt, write-only in stock kgsl!)
            __asm__ volatile("dsb sy" ::: "memory");
            IODelay(50);
            // NEVER read 0x00815 (CP_SQE_CNTL is never read anywhere in stock msm_kgsl.ko!):
            wakeCp(9331u, a825GpuRd(g, kA825RegRbbmStatus), a825GpuRd(g, 0x00806u));
        }
    } else {
        tb376fcA825ZeroBytes(gA825.gfxBuf.virt + 0x40800u, kA825PwrupReglistCapBytes);
        a825DcacheCleanInv(gA825.gfxBuf.virt + 0x40800u, kA825PwrupReglistCapBytes);
    }
    gA825.rb0[0] = UINT32_C(0x70970001);
    gA825.rb0[1] = UINT32_C(0x08000000);
    gA825.rb0[2] = UINT32_C(0x70c80007);
    gA825.rb0[3] = UINT32_C(0x0000014b);
    gA825.rb0[4] = UINT32_C(0x00000003);
    gA825.rb0[5] = UINT32_C(0x20000000);
    gA825.rb0[6] = UINT32_C(0x00000002);
    gA825.rb0[7] = UINT32_C(0x00050800);
    gA825.rb0[8] = 0u;
    gA825.rb0[9] = UINT32_C(0x80000000);
    a825DcacheCleanInv(gA825.gfxBuf.virt + 0x30000u, 0x100u);
    a825GpuWr(g, 0x00807u, 10u);
    bool cpInitOk = false;
    uint32_t initRptr = 0u, initBvRptr = 0u, initRbbmSt = 0u;
    for (uint32_t us = 0u; us < 200000u; us += 20u) {
        initRptr = a825GpuRd(g, 0x00806u);
        initBvRptr = a825GpuRd(g, 0x0080au);
        initRbbmSt = a825GpuRd(g, kA825RegRbbmStatus);
        if (initRptr == 10u && (!warmStockOrder || (initRbbmSt & kA825BitRbbmStatusBusy) == 0u)) {
            cpInitOk = true;
            break;
        }
        IODelay(20);
    }
    gA825.rbWptr = 10u;
    wakeCp(934u, initRptr | (cpInitOk ? UINT32_C(0x80000000) : 0u), initRbbmSt);
    if (!isRecovery) {
        IOLog("[tb376fc-a825-kmd] gen8_6_0_cp_init ok=%u rptr=%u/10 bv_rptr=%u rbbm_st=0x%x rbbm_int=0x%x cp_int_g=0x%x cb0_fsr=0x%x\n",
              cpInitOk ? 1u : 0u, initRptr, initBvRptr, a825GpuRd(g, 0x00012u), a825GpuRd(g, 0x0006au),
              a825GpuRd(g, 0x008b5u), a825Rd32(gA825.smmuBase, gA825.cb0Off + 0x58u));
    }
    if (!cpInitOk) {
        return false;
    }

    // Step E: Exit secure mode & restore PIPE_BR RB_GC_GMEM_PROTECT (0x08e09)=0x02600000
    if (!isRecovery) {
        (void)a825LoadZapAndExitSecureLocked();
    } else {
        // Exact stock msm_kgsl.ko gen8_rb_start (0x52fe4..0x53028) & gen8_hwsched_cp_init (0x639bc..0x63a08):
        // 0x0F400 (RBBM_SECVID_TRUST_CNTL) is AHB-SECURE (gen8_0_0_ahb_secure_gpu_registers .rodata+0x2ddc8)
        // and MUST NEVER be read from NS-EL1 while in secure mode! Unconditionally emit CP_SET_SECURE_MODE(0)
        // when zapLoaded!=0 and wait until BOTH rptr==wptr AND RBBM_STATUS bit 31==0.
        Tb376fcA825IfpcHwOps secOps{};
        a825IfpcMakeOps(&secOps);
        auto flushRbCb = [](void *) {
            a825DcacheCleanInv(gA825.gfxBuf.virt + 0x30000u, 0x100u);
        };
        uint32_t secRptr = 0u, secRbbmSt = 0u;
        const bool secOk = tb376fcA825WarmExitSecureMode(
            &secOps, gA825.rb0, kA825RbMask, &gA825.rbWptr,
            gA825.v8Diag.zapLoaded != 0u, flushRbCb, &secRptr, &secRbbmSt);
        wakeCp(935u, secRptr | (secOk ? UINT32_C(0x80000000) : 0u), secRbbmSt);
        if (!secOk) {
            return false;
        }
        gA825.v8Diag.zapSecvidTrustCntl = 0u;
    }
    pipeWr(1u, 0x08e09u, UINT32_C(0x02600000));
    setPipe(0u);
    if (isMode2B) {
        if (!isRecovery) {
            IOLog("[tb376fc-gpu-ifpc] init mode=%u hfi_rc=%d fw=0x%x pwrup=%uB fl=0x%x\n",
                  gA825.ifpc.mode, gA825.ifpc.hfiIfpcRc, gA825.ifpc.hfiIfpcFwErr,
                  gA825.ifpc.pwrupBytes, gA825.ifpc.mode2bFlags);
        }
    } else if (gA825.ifpc.mode >= kA825IfpcModeGxOob) {
        auto pwRd = [](void *c, uint32_t reg) -> uint32_t {
            return a825GpuRd(*static_cast<const uintptr_t *>(c), reg);
        };
        auto pwWr = [](void *c, uint32_t reg, uint32_t val) {
            a825GpuWr(*static_cast<const uintptr_t *>(c), reg, val);
            __asm__ volatile("dsb sy" ::: "memory");
        };
        uintptr_t gCtx = g;
        const size_t pwBytes = tb376fcA825BuildPwrupReglist(
            gA825.gfxBuf.virt + 0x40800u, kA825PwrupReglistCapBytes,
            pwRd, pwWr, &gCtx, true, UINT32_C(0x02600000));
        a825DcacheCleanInv(gA825.gfxBuf.virt + 0x40800u, kA825PwrupReglistCapBytes);
        gA825.ifpc.pwrupBytes = static_cast<uint32_t>(pwBytes);
        if (!isRecovery) {
            IOLog("[tb376fc-gpu-ifpc] init mode=%u hfi_rc=%d fw=0x%x pwrup=%uB\n",
                  gA825.ifpc.mode, gA825.ifpc.hfiIfpcRc, gA825.ifpc.hfiIfpcFwErr, gA825.ifpc.pwrupBytes);
        }
    }
    if (isRecovery && gA825.irqAttached) {
        a825GpuWr(g, 0x00061u, 0xffffffffu);
        a825GpuWr(g, 0x00062u, (1u << 20));
    }
    wakeCp(936u, a825GpuRd(g, kA825RegRbbmStatus),
           gA825.smmuBase ? a825Rd32(gA825.smmuBase, gA825.cb0Off + 0x58u) : 0u);
    return true;
}

static void a825CopyGmuDramSegmentsLocked(void) {
    size_t fwOff = 0u;
    while (fwOff + 16u <= tb376fc_gpu_gmu_bin_len) {
        const uint32_t bAddr = rdLe32(tb376fc_gpu_gmu_bin + fwOff);
        const uint32_t bSize = rdLe32(tb376fc_gpu_gmu_bin + fwOff + 4u);
        const uint8_t *bPay = tb376fc_gpu_gmu_bin + fwOff + 16u;
        fwOff += 16u;
        if (bSize == 0u) continue;
        if (fwOff + bSize > tb376fc_gpu_gmu_bin_len) break;
        if (bAddr >= 0x4000u && bAddr + bSize <= 0x1b000u) {
            tb376fcA825CopyBytes(gA825.gmuBuf.virt + (bAddr - 0x4000u), bPay, bSize);
        }
        fwOff += bSize;
    }
}

static int a825BootGmuCm3AndHfiLocked(int64_t scmRc, uint32_t savedLogStream, A825GmuHfiDiag *outDiag) {
    const uintptr_t g = gA825.gpuSubsys.virt;
    const uint32_t kHfi = UINT32_C(0x60020000), kLog = UINT32_C(0x60010000), kVrb = UINT32_C(0x60030000);
    const uint64_t nowTick = rdCntvct();
    a825GpuWr(g, 0x27880u, static_cast<uint32_t>(nowTick & 0xffffffffull));
    a825GpuWr(g, 0x27881u, static_cast<uint32_t>(nowTick >> 32));
    size_t fwOff = 0u;
    while (fwOff + 16u <= tb376fc_gpu_gmu_bin_len) {
        const uint32_t bAddr = rdLe32(tb376fc_gpu_gmu_bin + fwOff);
        const uint32_t bSize = rdLe32(tb376fc_gpu_gmu_bin + fwOff + 4u);
        const uint8_t *bPay = tb376fc_gpu_gmu_bin + fwOff + 16u;
        fwOff += 16u;
        if (bSize == 0u) continue;
        if (fwOff + bSize > tb376fc_gpu_gmu_bin_len) break;
        if (bAddr < 0x4000u && bAddr + bSize <= 0x4000u) {
            for (uint32_t w = 0u; w < (bSize >> 2); ++w) {
                a825GpuWr(g, 0x1b400u + (bAddr >> 2) + w, rdLe32(bPay + (w << 2)));
            }
        } else if (bAddr >= 0x10004000u && bAddr + bSize <= 0x10008000u) {
            for (uint32_t w = 0u; w < (bSize >> 2); ++w) {
                a825GpuWr(g, 0x1c400u + ((bAddr - 0x10004000u) >> 2) + w, rdLe32(bPay + (w << 2)));
            }
        }
        fwOff += bSize;
    }

    a825GpuWr(g, 0x1f7e9u, 0xfu);
    a825GpuWr(g, 0x1f7edu, 1u);
    a825GpuWr(g, 0x1f7ecu, 1u);
    a825GpuWr(g, 0x1f81cu, 0u);
    a825GpuWr(g, 0x1f801u, 2u);
    a825GpuWr(g, 0x1f985u, kHfi);
    a825GpuWr(g, 0x1f984u, 1u);
    a825GpuWr(g, 0x23b11u, UINT32_C(0x80c808a0));
    a825GpuWr(g, 0x1f82du, UINT32_C(0x4052));
    a825GpuWr(g, 0x03c03u, UINT32_C(0x00071e20));
    a825GpuWr(g, 0x03c04u, UINT32_C(0x00071e20));
    a825GpuWr(g, 0x03c05u, UINT32_C(0x00071e20));
    a825GpuWr(g, 0x03c06u, UINT32_C(0x00071e20));
    a825GpuWr(g, 0x03c00u, UINT32_C(0x20023000));
    a825GpuWr(g, kA825RegGbifHalt, kA825ValGbifHaltGen8Clear);
    a825GpuWr(g, 0x1f9cbu, kVrb);
    a825GpuWr(g, 0x1f9c9u, savedLogStream);
    a825GpuWr(g, 0x1f9cau, UINT32_C(0x08060000));
    a825GpuWr(g, 0x1f9c8u, (kLog & ~0xfffu) | 0xfu);
    a825GpuWr(g, 0x1f40fu, 1u);
    a825GpuWr(g, 0x1f400u, 1u);
    a825GpuWr(g, 0x1f401u, 1u);
    const bool isMode2B = (gA825.ifpc.mode >= kA825IfpcModeCxSlumber);
    const bool wantBclPwrCtr = isMode2B
        ? ((gA825.ifpc.mode2bFlags & kA825Mode2bFlagScmBclOk) != 0u)
        : (scmRc == 0 || gA825.started);
    if (wantBclPwrCtr) {
        const uint32_t v = a825GpuRd(g, 0x1fc40u);
        a825GpuWr(g, 0x1fc40u, (v & 0xffu) | kA825ValGmuPwrCtrSelect0Bcl);
    }
    a825GpuWr(g, 0x1f991u, 0xffffffffu);
    a825GpuWr(g, 0x23b04u, 0xffffffffu);
    a825GpuWr(g, 0x1f800u, 0u);

    bool gmuOk = false;
    for (uint32_t ms = 0u; ms < 400u; ++ms) {
        if ((a825GpuRd(g, 0x1f81cu) & 0x1ffu) == 0x100u) { gmuOk = true; break; }
        IOSleep(1);
    }
    gA825.gmuVer0 = a825GpuRd(g, 0x1d3f8u);
    gA825.gmuVer2 = a825GpuRd(g, 0x1d3fau);
    if (!gmuOk) return -6;

    a825GpuWr(g, 0x1f986u, 1u);
    bool hfiOk = false;
    for (uint32_t ms = 0u; ms < 100u; ++ms) {
        if ((a825GpuRd(g, 0x1f980u) & 1u) != 0u) { hfiOk = true; break; }
        IOSleep(1);
    }
    if (!hfiOk) return -7;

    A825GmuHfiDiag localDiag{};
    A825GmuHfiDiag *d = outDiag ? outDiag : &localDiag;
    const bool gxClkOn = a825RunGmuHfiBringup(d);
    d->scmRc = scmRc;
    return gxClkOn ? 0 : -9;
}

// Mode 2B Step 8: Exact stock gpucc-tuna.ko + gcc-tuna.ko + clk-qcom.ko + msm_kgsl.ko sequence:
//   1. Gate ONLY clk_branch2_ops clocks (0x97000 SMMU, 0x990e4 CXO, 0x990bc AHB delay, GCC 0x71010 GEMNOC).
//      NEVER clear BIT(0) on clk_branch2_aon_ops (.disable==NULL): 0x990d4, 0x990e8, 0x993e8, GCC 0x71158!
//   2. Park BOTH RCG2 roots (gpu_cc_gmu_clk_src + gpu_cc_hub_clk_src) to XO WITH BIT(20) HW_CLK_CTRL + ROOT_EN=0,
//      then put gpu_cc_pll0 into standby and disable GCC 0x71150 (gcc_gpu_gpll0_cph_clk_src).
//   3. Gate any ABL-leftover unused clk_branch2_ops CX/SMMU clocks if currently enabled (BIT 0 == 1).
//   4. Collapse gpu_cc_cx_gdsc (0x99080 |= 1, wait 500 us) and poll GPU_CC_CX_CFG_GDSCR (0x99084) BIT(15)
//      (GDSC_POWER_DOWN_COMPLETE) up to 100 ms (exact stock kgsl_cx_gdsc_event!).
static bool a825GmuCxClksGdscOffLocked(uint32_t *outCxGdsc, uint32_t *outHwCtrl) {
    if (!gA825.gpuSubsys.virt || !gA825.gccVirt) return false;
    const uintptr_t g = gA825.gpuSubsys.virt;
    const uintptr_t gcc = gA825.gccVirt;
    uint32_t tmp = 0u;

    (void)disableCbcr(g, kA825GpuccSmmuCbcrOff, &tmp);
    (void)disableCbcr(g, kA825GpuccCxoCbcrOff, &tmp);
    disableCbcrDelay(g, kA825GpuccAhbCbcrOff);
    (void)disableCbcrHwcg(gcc, kA825GccGpuMemnocCbcrOff, &tmp);
    if ((gA825.ifpc.mode2bFlags & kA825Mode2bFlagGmuClkOk) != 0u) {
        parkGmuClkAndPll0Standby(g);
    }
    if ((gA825.ifpc.mode2bFlags & kA825Mode2bFlagHubClkOk) != 0u) {
        parkHubClkAndGpll0Off(g, gcc);
    }

    // Gate any ABL/UEFI-leftover unused clk_branch2_ops CX/SMMU clocks (Linux clk_disable_unused equivalent):
    uint32_t unusedOnMask = 0u;
    if ((a825Rd32(g, kA825GpuccMemnocGfxCbcrOff) & 1u) != 0u) {
        unusedOnMask |= (1u << 0);
        (void)disableCbcr(g, kA825GpuccMemnocGfxCbcrOff, &tmp);
    }
    if ((a825Rd32(g, kA825GpuccCxAccuShiftCbcrOff) & 1u) != 0u) {
        unusedOnMask |= (1u << 1);
        (void)disableCbcr(g, kA825GpuccCxAccuShiftCbcrOff, &tmp);
    }
    if ((a825Rd32(g, kA825GpuccDpmCbcrOff) & 1u) != 0u) {
        unusedOnMask |= (1u << 2);
        (void)disableCbcr(g, kA825GpuccDpmCbcrOff, &tmp);
    }
    if ((a825Rd32(g, kA825GpuccDemetCbcrOff) & 1u) != 0u) {
        unusedOnMask |= (1u << 3);
        (void)disableCbcr(g, kA825GpuccDemetCbcrOff, &tmp);
    }
    if ((a825Rd32(g, kA825GpuccFreqMeasCbcrOff) & 1u) != 0u) {
        unusedOnMask |= (1u << 4);
        (void)disableCbcr(g, kA825GpuccFreqMeasCbcrOff, &tmp);
    }
    if ((a825Rd32(gcc, kA825GccGpuSmmuVoteCbcrOff) & 1u) != 0u) {
        unusedOnMask |= (1u << 5);
        (void)disableCbcr(gcc, kA825GccGpuSmmuVoteCbcrOff, &tmp);
    }
    if ((a825Rd32(gcc, kA825GccQmipGpuAhbCbcrOff) & 1u) != 0u) {
        unusedOnMask |= (1u << 6);
        (void)disableCbcrHwcg(gcc, kA825GccQmipGpuAhbCbcrOff, &tmp);
    }
    if ((a825Rd32(gcc, kA825GccGpuGpll0DivCphCbcrOff) & 1u) != 0u) {
        unusedOnMask |= (1u << 7);
        disableCbcrDelay(gcc, kA825GccGpuGpll0DivCphCbcrOff);
    }

    uint32_t hwCtrl = 0u, cfgGdscr = 0u;
    const bool gdscOff = disableCxGdscMode2B(g, &hwCtrl, &cfgGdscr);
    if ((gA825.ifpc.lastLogMask & (UINT32_C(1) << 14)) == 0u) {
        IOLog("[tb376fc-gpu-ifpc] cx_st=80 a=0x%x b=0x%x\n", cfgGdscr, unusedOnMask);
        IOSleep(15);
    }
    if (outCxGdsc) *outCxGdsc = a825Rd32(g, kA825GpuccCxGdscOff);
    if (outHwCtrl) *outHwCtrl = hwCtrl;
    return gdscOff;
}

// Mode 2B Wake: Stock msm_kgsl.ko gen8_gmu_boot + SMMU CB0/CB5 re-attach + a825InitGxPipelineLocked(true).
// Preserves 100% of live BOs, ptBuf page tables (gmuL0/gfxL0), and monotonic nextFence/observedFence!
static int a825GmuWarmRebootLocked(void) {
    if (!gA825.started || !gA825.gpuSubsys.virt || !gA825.gccVirt || !gA825.smmuBase ||
        !gA825.gmuBuf.virt || !gA825.gfxBuf.virt || !gA825.ptBuf.virt || !gA825.scratch || !gA825.rb0) {
        return -1;
    }
    const bool logWakeCp = (gA825.ifpc.mode >= kA825IfpcModeCxSlumber) &&
                           ((gA825.ifpc.lastLogMask & (UINT32_C(1) << 15)) == 0u);
    auto wakeCp = [&](uint32_t step, uint32_t a, uint32_t b) {
        if (logWakeCp) {
            IOLog("[tb376fc-gpu-ifpc] cx_st=%u a=0x%x b=0x%x\n", step, a, b);
            IOSleep((step == 94u) ? 75u : 15u);
        }
    };
    const uintptr_t g = gA825.gpuSubsys.virt;
    wakeCp(90u, a825Rd32(g, kA825GpuccCxGdscOff), a825Rd32(g, kA825GpuccCxGdscHwCtrlOff));
    wakeCp(900u, a825Rd32(g, kA825GpuccCxCfgGdscrOff), a825Rd32(g, kA825GxClkctlGdscOff));
    uint32_t tmp = 0u;
    const bool okGem = enableCbcr(gA825.gccVirt, kA825GccGpuMemnocCbcrOff, &tmp);
    const bool okAxi = enableCbcr(gA825.gccVirt, kA825GccGpuAxiCbcrOff, &tmp);
    const bool okCx  = enableCxGdscMode2B(g, &tmp);
    const uint32_t aon[5] = { 0x993a4u, 0x99008u, 0x993a8u, 0x99004u, 0x990ccu };
    for (uint32_t i = 0u; i < 5u; ++i) a825Wr32(g, aon[i], a825Rd32(g, aon[i]) | 1u);
    enableCbcrSkip(gA825.gccVirt, kA825GccGpuGpll0CphCbcrOff);
    if (configHubClk200Mhz(g)) {
        gA825.ifpc.mode2bFlags |= kA825Mode2bFlagHubClkOk;
    } else {
        gA825.ifpc.mode2bFlags &= static_cast<uint8_t>(~kA825Mode2bFlagHubClkOk);
    }
    const bool okAhb  = enableCbcr(g, kA825GpuccAhbCbcrOff, &tmp);
    (void)enableCbcr(g, kA825GpuccCxoCbcrOff, &tmp);
    if (configGmuClk500Mhz(g)) {
        gA825.ifpc.mode2bFlags |= kA825Mode2bFlagGmuClkOk;
    } else {
        gA825.ifpc.mode2bFlags &= static_cast<uint8_t>(~kA825Mode2bFlagGmuClkOk);
    }
    (void)enableCbcr(g, kA825GpuccCxGmuCbcrOff, &tmp);
    (void)enableCbcr(g, kA825GpuccHubCxIntCbcrOff, &tmp);
    (void)enableCbcr(g, kA825GpuccHubAonCbcrOff, &tmp);
    const bool okSmmu = enableCbcr(g, kA825GpuccSmmuCbcrOff, &tmp);
    if (!okGem || !okAxi || !okCx || !okAhb || !okSmmu) return -3;
    configGxGdscWaitRet(g);

    // Re-attach SMMU CB5 (GMU) & CB0 (GFX) directly to preserved gmuL0 / gfxL0 page tables!
    // If full CX+SMMU collapse reset SMMU sCR0.CLIENTPD (bit 0) to 1, clear CLIENTPD before programming banks.
    const uint32_t preScr0 = a825Rd32(gA825.smmuBase, 0x000u);
    if ((preScr0 & 1u) != 0u) {
        a825Wr32(gA825.smmuBase, 0x000u, preScr0 & ~1u);
        __asm__ volatile("dsb sy" ::: "memory");
    }
    const uint32_t preGfsr = a825Rd32(gA825.smmuBase, 0x048u);
    if (preGfsr != 0u) {
        a825Wr32(gA825.smmuBase, 0x048u, preGfsr);
    }
    const bool cb5Ok = smmuProgramBank(
        gA825.cb5Off, 5u, 5u, 0x0005u, 5u, gA825.ptBuf.phys + (static_cast<uint64_t>(gA825.gmuL0) << 12));
    const bool cb0Ok = smmuProgramBank(
        gA825.cb0Off, 0u, 0u, 0x0000u, 1u, gA825.ptBuf.phys + (static_cast<uint64_t>(gA825.gfxL0) << 12));
    gA825.cb5Ok = cb5Ok;
    gA825.cb0Ok = cb0Ok;
    if (!cb5Ok || !cb0Ok) return -5;
    wakeCp(91u, a825GpuRd(g, kA825RegRsccSleepStatus), a825GpuRd(g, kA825RegGmuSptpracPwrClkStatus));
    wakeCp(910u, a825GpuRd(g, kA825RegGbifHaltAck), preScr0);

    // Exact stock gen8_gmu_boot (0x5ae64..0x5ae74): AHB timeout -> CX timer -> RSCC wakeup (NO SCM re-call!)
    Tb376fcA825IfpcHwOps rsccOps{};
    a825IfpcMakeOps(&rsccOps);
    tb376fcA825EnableAhbTimeoutDetection(&rsccOps);
    const uint64_t nowTick = rdCntvct();
    a825GpuWr(g, 0x27880u, static_cast<uint32_t>(nowTick & 0xffffffffull));
    a825GpuWr(g, 0x27881u, static_cast<uint32_t>(nowTick >> 32));
    const bool rsccWakeOk = tb376fcA825RsccWakeupSequence(&rsccOps);
    wakeCp(92u, rsccWakeOk ? 1u : 0u, a825GpuRd(g, kA825RegRsccSeqBusyDrv0));
    if (!rsccWakeOk) return -11;

    // Zero GMU runtime DRAM segments (code/data/BSS/heap/drain 0x00000..0xa0000, HFI 0xb0000..0xb4000,
    // VRB 0xc0000..0xd0000) while preserving the GMU log ring (0xa0000..0xb0000), then reload DRAM
    // segments & HFI queue headers, flush gmuBuf, and boot CM3 + HFI!
    tb376fcA825ZeroBytes(gA825.gmuBuf.virt + 0x00000u, 0xa0000u);
    tb376fcA825ZeroBytes(gA825.gmuBuf.virt + 0xb0000u, 0x04000u);
    tb376fcA825ZeroBytes(gA825.gmuBuf.virt + 0xc0000u, 0x10000u);
    a825CopyGmuDramSegmentsLocked();
    const uint32_t kHfi = UINT32_C(0x60020000);
    volatile uint32_t *hfiW = reinterpret_cast<volatile uint32_t *>(gA825.gmuBuf.virt + 0xb0000u);
    a825HfiInitTable(hfiW, kHfi);
    a825DcacheCleanInv(gA825.gmuBuf.virt, gA825.gmuBuf.size);

    const int64_t warmScmRc = ((gA825.ifpc.mode2bFlags & kA825Mode2bFlagScmBclOk) != 0u) ? 0 : -1;
    A825GmuHfiDiag hfiDiag{};
    const int bootRc = a825BootGmuCm3AndHfiLocked(warmScmRc, gA825.ifpc.savedGmuLogStream, &hfiDiag);
    wakeCp(930u,
           tb376fcA825PackWarmHfiDiag(hfiDiag.rcPerf, hfiDiag.rcBw, hfiDiag.rcFw, hfiDiag.rcVote,
                                      hfiDiag.oobOk, hfiDiag.rcStart, hfiDiag.pwrClkPost),
           hfiDiag.fwErr);
    wakeCp(93u, static_cast<uint32_t>(bootRc), a825GpuRd(g, kA825RegGmuSptpracPwrClkStatus));
    if (bootRc != 0) return bootRc;

    // Clear AO AHB_FENCE_CTRL (0x23b10) BEFORE the first GX MMIO access: gen80600_gmu.bin
    // set_ahb_fence (0x11fa6) skips writing 0x23b10=0 when its reloaded DRAM shadow is already 0!
    Tb376fcA825IfpcHwOps fenceOps{};
    a825IfpcMakeOps(&fenceOps);
    const uint32_t preFence = tb376fcA825ClearAoFenceBeforeGx(&fenceOps);
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t hwId = a825GpuRd(g, 0x00000u);
    wakeCp(931u, hwId, preFence);
    if (hwId != TB376FC_A825_HW_ID) {
        __atomic_store_n(&gA825.oobHeld, false, __ATOMIC_RELEASE);
        gA825.ifpc.oobHeld = 0u;
        return -8;
    }

    // Reset RB0 pointers cleanly while preserving monotonic fence scratch & all live BOs!
    const uint32_t lastFence = (gA825.nextFence > 1u) ? (gA825.nextFence - 1u) : 0u;
    tb376fcA825ZeroBytes(gA825.gfxBuf.virt + 0x30000u, 0x8000u);
    a825DcacheCleanInv(gA825.gfxBuf.virt + 0x30000u, 0x8000u);
    gA825.scratch[0] = 0u;
    gA825.scratch[1] = 0u;
    gA825.scratch[0x40] = lastFence;
    gA825.scratch[0x43] = lastFence;
    a825DcacheCleanInv(gA825.gfxBuf.virt + 0x40000u, 0x200u);
    gA825.lastSubmitClient = 0u;
    gA825.lastSubmitFence = 0u;

    if (!a825InitGxPipelineLocked(true, true)) {
        __atomic_store_n(&gA825.oobHeld, false, __ATOMIC_RELEASE);
        gA825.ifpc.oobHeld = 0u;
        return -10;
    }
    __atomic_store_n(&gA825.hwCtrReady, false, __ATOMIC_RELEASE);
    wakeCp(94u, hwId, a825GpuRd(g, 0x00806u));
    return 0;
}

}  // namespace

bool a825AllocDma(size_t bytes, A825DmaBuf *out) {
    tb376fcA825ZeroBytes(out, sizeof(*out));
    const mach_vm_address_t mask = (UINT64_C(1) << 36) - UINT64_C(0x1000);
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, opts, bytes, mask);
    if (!d) return false;
    if (d->prepare() != kIOReturnSuccess) { d->release(); return false; }
    IOByteCount segLen = 0u;
    const addr64_t phys = d->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
    uint8_t *virt = static_cast<uint8_t *>(d->getBytesNoCopy());
    if (!virt || segLen < bytes || isForbiddenPhys36(static_cast<uint64_t>(phys), bytes)) {
        (void)d->complete(); d->release(); return false;
    }
    tb376fcA825ZeroBytes(virt, bytes);
    a825DcacheCleanInv(virt, bytes);
    out->desc = d; out->virt = virt; out->phys = static_cast<uint64_t>(phys); out->size = bytes;
    return true;
}

void a825FreeDma(A825DmaBuf *b) {
    if (b && b->desc) {
        (void)b->desc->complete();
        b->desc->release();
        tb376fcA825ZeroBytes(b, sizeof(*b));
    }
}

bool a825PtMapRange4k(uint32_t l0Idx, uint64_t iova, uint64_t phys, size_t bytes, uint32_t attrIdx, uint32_t permMode) {
    return tb376fcA825PtPoolMapRange4k(&gA825.ptPool, l0Idx, iova, phys, bytes, attrIdx, permMode, a825PtFlushCb);
}

void a825PtUnmapRange4k(uint32_t l0Idx, uint64_t iova, size_t bytes) {
    tb376fcA825PtPoolUnmapRange4k(&gA825.ptPool, l0Idx, iova, bytes, a825PtFlushCb);
}

void a825SmmuTlbSyncCb0(void) {
    __asm__ volatile("dsb sy" ::: "memory");
    if (gA825.cb0Ok && !gA825.ifpc.cxCollapsed) {
        const uint64_t t0 = mach_absolute_time();
        smmuTlbSync(gA825.cb0Off);
        uint64_t ns = 0ull;
        absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
        gA825.wTlbi++;
        gA825.wTlbiNs += ns;
        const uint32_t us = static_cast<uint32_t>(ns / 1000ull);
        if (us > gA825.wTlbiMaxUs) gA825.wTlbiMaxUs = us;
    }
    (void)tb376fcA825PtPoolCommitTlbFlush(&gA825.ptPool);
}

// ============================================================================
// Dynamic 4-Domain CPU EPSS Governor + Strictly Read-Only TSENS v2.8.0
// (Verified live Android 16 TB376FC hw-facts/android16-thermal-battery.json)
// ============================================================================
void a825ApplyCpuEpssTierWithReason(uint32_t tier, uint32_t reason, uint64_t startTicks);

void a825InitCpuEpssDynamic(void) {
    uint32_t want = 1u;
    (void)PE_parse_boot_argn("tb376fc-epss", &want, sizeof(want));
    gA825.epssMode = want;
    if (want == 0u) {
        IOLog("[tb376fc-epss] disabled by tb376fc-epss=0\n");
        return;
    }
    // Live SM8735 (Tuna): dom0=0x17d91000 (CPU 0-1 little), dom1=0x17d92000 (CPU 5-6 A720),
    //                     dom2=0x17d93000 (CPU 7 X4 prime), dom3=0x17d94000 (CPU 2-4 A720).
    static const uint64_t kDom[4] = { 0x17d91000ull, 0x17d92000ull, 0x17d93000ull, 0x17d94000ull };
    // Target MHz per tier [Idle, ThermalCap, ActiveEff, LaunchTurbo] x 4 domains
    // SM8735P (TSMC N3E) efficiency knee tuning:
    //   - ActiveEff (t2) at ~1.5 / 2.15 / 2.35 / 2.15 GHz runs sustained all-core boot & 120 Hz UI < 75 C!
    //   - LaunchTurbo (t3) at ~1.8 / 2.55 / 2.80 / 2.65 GHz trims ~35% peak voltage-wall power vs 3.01 GHz
    //     and steps proactively t3->t2 at 68 C die (eliminating 93-97 C boot junction spikes & t1 throttling!).
    static const uint32_t kTierMhz[kA825CpuTierCount][4] = {
        {  700u,  800u,  800u,  800u },  // Idle (>= 1.2s): cool low rows ~614-787 MHz
        { 1200u, 1500u, 1600u, 1500u },  // ThermalCap (>= 78 C backup rail): ~1.19-1.48 GHz
        { 1500u, 2150u, 2350u, 2150u },  // ActiveEff (N3E knee: sustained boot + interactive UI)
        { 1800u, 2550u, 2800u, 2650u },  // LaunchTurbo (< 68 C single-thread boot / app-open burst)
    };
    const uint32_t initTier = (want >= 2u) ? kA825CpuTierLaunchTurbo : kA825CpuTierActiveEff;
    uint32_t bootLiftEn = 1u;
    (void)PE_parse_boot_argn("tb376fc-epss-boot-lift", &bootLiftEn, sizeof(bootLiftEn));
    gA825.cpuTier = 0xFFFFFFFFu;
    gA825.epssBootLiftActive = 0u;
    for (uint32_t d = 0u; d < 4u; ++d) {
        A825EpssDomain &dom = gA825.epss[d];
        tb376fcA825ZeroBytes(&dom, sizeof(dom));
        if (!mapMmioWin(kDom[d], 0x1000u, &dom.win)) {
            IOLog("[tb376fc-epss] dom%u map failed\n", d);
            continue;
        }
        const uint32_t en = a825Rd32(dom.win.virt, 0x000u);
        const uint32_t prePs = a825Rd32(dom.win.virt, 0x320u);
        uint32_t rows = 0u, prevL = 0u;
        for (uint32_t i = 0u; i < 40u; ++i) {
            const uint32_t e = a825Rd32(dom.win.virt, 0x100u + 4u * i);
            const uint32_t lv = e & 0xffu;
            if (lv == 0u || (i > 0u && lv == prevL)) break;
            dom.mhz[i] = (lv * 192u) / 10u;
            dom.cores[i] = (e >> 16) & 7u;
            prevL = lv;
            rows = i + 1u;
        }
        if ((en & 1u) == 0u || rows < 2u) {
            IOLog("[tb376fc-epss] dom%u skip en=0x%x rows=%u\n", d, en, rows);
            unmapMmioWin(&dom.win);
            continue;
        }
        dom.rows = rows;
        for (uint32_t t = 0u; t < kA825CpuTierCount; ++t) {
            const uint32_t epssMhz = tb376fc_epss_tier_mhz(t, d);
            const uint32_t wantMhz = (epssMhz != 0u) ? epssMhz : kTierMhz[t][d];
            uint32_t r = tb376fcA825PickEpssRow(dom.mhz, dom.cores, rows, d, wantMhz);
            if (dom.mhz[r] > 3600u) r = 0u;
            dom.tierRow[t] = r;
        }
        const uint32_t normalTurboRow = dom.tierRow[kA825CpuTierLaunchTurbo];
        const uint32_t bootRow = (bootLiftEn != 0u)
            ? tb376fcA825PickBootEpssRow(dom.mhz, dom.cores, rows, d, normalTurboRow)
            : normalTurboRow;
        dom.bootTurboRow = static_cast<uint8_t>((bootRow < rows && bootRow <= 0xFFu) ? bootRow : normalTurboRow);
        dom.curRow = prePs;
        dom.ok = true;
        IOLog("[tb376fc-epss] dom%u mode=%u rows=%u lut=[%u..%uMHz] tiers=(idle=%uM cap=%uM eff=%uM turbo=%uM boot=%uM)\n",
              d, want, rows, dom.mhz[0], dom.mhz[rows - 1u],
              dom.mhz[dom.tierRow[kA825CpuTierIdle]],
              dom.mhz[dom.tierRow[kA825CpuTierThermalCap]],
              dom.mhz[dom.tierRow[kA825CpuTierActiveEff]],
              dom.mhz[dom.tierRow[kA825CpuTierLaunchTurbo]],
              dom.mhz[dom.bootTurboRow]);
    }
    // / Stage 2B: Keep CPU launch turbo cleanly across userspace boot until SpringBoard ready
    // (capped at tb376fc_epss_boot_turbo_limit_ns() = 45s when Stage 2B linked, else 115s fallback).
    if (want == 1u) {
        uint64_t nowNs = 0ull;
        absolutetime_to_nanoseconds(mach_absolute_time(), &nowNs);
        const uint64_t epssLim = tb376fc_epss_boot_turbo_limit_ns();
        const uint64_t bootLimNs = (epssLim != 0ull) ? epssLim : UINT64_C(115000000000);
        __atomic_store_n(&gA825.cpuTurboUntilNs, nowNs + bootLimNs, __ATOMIC_RELEASE);
        __atomic_store_n(&gA825.bootTurboActive, 1u, __ATOMIC_RELEASE);
        a825ApplyCpuEpssTierWithReason(kA825CpuTierLaunchTurbo, 1u /* INIT */, 0ull);
    } else {
        __atomic_store_n(&gA825.bootTurboActive, 0u, __ATOMIC_RELEASE);
        a825ApplyCpuEpssTierWithReason(initTier, 1u /* INIT */, 0ull);
    }
}

void a825ApplyCpuEpssTierWithReason(uint32_t tier, uint32_t reason, uint64_t startTicks) {
    if (gA825.epssMode == 0u || tier >= kA825CpuTierCount) return;
    if (gA825.epssMode >= 2u) tier = kA825CpuTierLaunchTurbo;

    uint32_t recMask = 0u;
    uint32_t recRow[4] = { 0u, 0u, 0u, 0u };
    uint32_t recMhz[4] = { 0u, 0u, 0u, 0u };
    uint32_t recPrevMhz[4] = { 0u, 0u, 0u, 0u };
    uint32_t effReason = reason;
    uint32_t rampLatUs = 0u;

    tb376fc_epss_tier_lock();
    const bool bootAct = (__atomic_load_n(&gA825.bootTurboActive, __ATOMIC_ACQUIRE) != 0u);
    const bool tsValid = __atomic_load_n(&gA825.tsensValid, __ATOMIC_ACQUIRE);
    const int32_t tsCpu = __atomic_load_n(&gA825.tsensCpuDeciC, __ATOMIC_RELAXED);
    const uint8_t prevLift = __atomic_load_n(&gA825.epssBootLiftActive, __ATOMIC_RELAXED);
    const uint8_t wantLift = tb376fcA825ShouldUseBootEpssLift(
        gA825.epssMode, tier, bootAct, tsValid, tsCpu, prevLift != 0u) ? 1u : 0u;
    const uint32_t prevTier = __atomic_load_n(&gA825.cpuTier, __ATOMIC_RELAXED);
    if (prevTier == tier && prevLift == wantLift) {
        tb376fc_epss_tier_unlock();
        return;
    }
    if (effReason == 0u && prevLift != wantLift) {
        effReason = 10u; // TB376FC_EPSS_REASON_BOOT_LIFT
    }
    bool changed = false;
    for (uint32_t d = 0u; d < 4u; ++d) {
        A825EpssDomain &dom = gA825.epss[d];
        if (!dom.ok || !dom.win.virt) continue;
        const uint32_t tgt = tb376fcA825SelectEpssDomainRow(
            dom.tierRow[tier], dom.bootTurboRow, dom.rows, wantLift != 0u);
        if (tgt < dom.rows && tgt != dom.curRow) {
            const uint32_t prevRow = dom.curRow;
            a825Wr32(dom.win.virt, 0x320u, tgt);
            dom.curRow = tgt;
            changed = true;
            recMask |= (1u << d);
            recRow[d] = tgt;
            recMhz[d] = dom.mhz[tgt];
            recPrevMhz[d] = (prevRow < dom.rows) ? dom.mhz[prevRow] : 0u;
        }
    }
    __atomic_store_n(&gA825.epssBootLiftActive, wantLift, __ATOMIC_RELEASE);
    __atomic_store_n(&gA825.cpuTier, tier, __ATOMIC_RELEASE);
    if (changed) __atomic_fetch_add(&gA825.epssSwitches, 1u, __ATOMIC_RELAXED);
    tb376fc_epss_tier_unlock();

    if (recMask != 0u) {
        if (startTicks != 0ull) {
            const uint64_t endTicks = mach_absolute_time();
            if (endTicks > startTicks) {
                uint64_t deltaNs = 0ull;
                absolutetime_to_nanoseconds(endTicks - startTicks, &deltaNs);
                const uint64_t us = deltaNs / 1000ull;
                rampLatUs = (us > 0xFFFFFFFFull) ? 0xFFFFFFFFu : static_cast<uint32_t>(us);
            }
        }
        for (uint32_t d = 0u; d < 4u; ++d) {
            if ((recMask & (1u << d)) != 0u) {
                tb376fc_epss_trace_freq_change(d, recRow[d], recMhz[d], recPrevMhz[d], effReason, rampLatUs);
            }
        }
    }
}

void a825ApplyCpuEpssTier(uint32_t tier) {
    a825ApplyCpuEpssTierWithReason(tier, 0u, 0ull);
}

extern "C" {
extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
extern volatile uint32_t tb376fc_epss_touch_fast_ramps __attribute__((weak_import));

void tb376fc_epss_notify_touch_boost(uint32_t activeContacts) {
    if (activeContacts == 0u) return;
    if (!__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE) || gA825.epssMode == 0u) return;

    const uint32_t panelOn = (&tb376fc_display_panel_powered != nullptr)
        ? __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) : 1u;
    const uint32_t s2State = (&tb376fc_s2idle_current_state != nullptr)
        ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE) : 0u;
    const bool tsValid = __atomic_load_n(&gA825.tsensValid, __ATOMIC_ACQUIRE);
    const int32_t tsCpu = __atomic_load_n(&gA825.tsensCpuDeciC, __ATOMIC_RELAXED);
    const int32_t tsMax = __atomic_load_n(&gA825.tsensMaxDeciC, __ATOMIC_RELAXED);
    const uint32_t packedCap = __atomic_load_n(&gA825.thermalCapped, __ATOMIC_RELAXED);

    const uint32_t wantTier = tb376fc_epss_compute_touch_fast_tier(
        panelOn, s2State, activeContacts, tsValid, tsCpu, tsMax, packedCap);
    if (wantTier == kA825CpuTierIdle) {
        return; // S2Idle / display blanked / unlinked fallback -> never wake!
    }

    const uint32_t curTier = __atomic_load_n(&gA825.cpuTier, __ATOMIC_RELAXED);
    const bool needCpuRamp = (curTier < wantTier);
    const bool needGpuWake = !__atomic_load_n(&gA825.oobHeld, __ATOMIC_ACQUIRE) ||
                             (__atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED) < 5u);
    if (!needCpuRamp && !needGpuWake) {
        return; // Already boosted & GPU awake -> lock-free fast skip!
    }

    if (needCpuRamp) {
        const uint64_t t0 = mach_absolute_time();
        a825ApplyCpuEpssTierWithReason(wantTier, 2u /* TOUCH_BOOST */, t0);
        if (&tb376fc_epss_touch_fast_ramps != nullptr) {
            __atomic_fetch_add(&tb376fc_epss_touch_fast_ramps, 1u, __ATOMIC_RELAXED);
        }
    }
    // Wake DCVS thread immediately (<0.1 ms vs 20 ms idle poll) for GPU/scheduler-pref sync.
    a825WakeDcvs();
}
}

void a825InitTsensRo(void) {
    // Verified live Android 16 SM8735 (TB376FC hw-facts/android16-thermal-battery.json):
    //   tsens0: SROT=0x0c222000 TM=0x0c228000 (s1..3=Prime X4, s4..7=A720)
    //   tsens1: SROT=0x0c223000 TM=0x0c229000 (s1..2=cpuss, s3..8=A720, s9..10=Little)
    //   tsens2: SROT=0x0c224000 TM=0x0c22a000 (s4=ddr-0, s5..10=gpu-0..gpu-5)
    static const uint64_t kSrotPhys[3] = { UINT64_C(0x0c222000), UINT64_C(0x0c223000), UINT64_C(0x0c224000) };
    static const uint64_t kTmPhys[3]   = { UINT64_C(0x0c228000), UINT64_C(0x0c229000), UINT64_C(0x0c22a000) };
    uint32_t okMask = 0u;
    for (uint32_t c = 0u; c < 3u; ++c) {
        A825TsensCtl &t = gA825.tsens[c];
        tb376fcA825ZeroBytes(&t, sizeof(t));
        if (!mapMmioWin(kSrotPhys[c], 0x1000u, &t.srot) || !mapMmioWin(kTmPhys[c], 0x1000u, &t.tm)) {
            unmapMmioWin(&t.tm);
            unmapMmioWin(&t.srot);
            continue;
        }
        t.hwVer = a825Rd32(t.srot.virt, 0x000u);
        const uint32_t ctrl = a825Rd32(t.srot.virt, 0x004u);
        t.ok = ((ctrl & 1u) != 0u);
        if (t.ok) okMask |= (1u << c);
    }
    gA825.tsensReady = (okMask != 0u);
    int32_t cpuD = 0, gpuD = 0, maxD = 0;
    const bool valid = a825SampleTsensRo(&cpuD, &gpuD, &maxD);
    IOLog("[tb376fc-tsens-ro] init okMask=0x%x ver=(0x%x,0x%x,0x%x) valid=%u cpu=%d.%dC gpu=%d.%dC max=%d.%dC\n",
          okMask, gA825.tsens[0].hwVer, gA825.tsens[1].hwVer, gA825.tsens[2].hwVer,
          valid ? 1u : 0u,
          cpuD / 10, (cpuD >= 0 ? (cpuD % 10) : ((-cpuD) % 10)),
          gpuD / 10, (gpuD >= 0 ? (gpuD % 10) : ((-gpuD) % 10)),
          maxD / 10, (maxD >= 0 ? (maxD % 10) : ((-maxD) % 10)));
    // Cold-boot EPSS hot-reboot thermal guard: if initial TSENS is already >= 68.0 C, clamp boot lift immediately!
    if (valid && cpuD >= kA825EpssBootLiftMaxCpuDc &&
        gA825.epssMode == 1u && __atomic_load_n(&gA825.bootTurboActive, __ATOMIC_ACQUIRE) != 0u) {
        a825ApplyCpuEpssTier(kA825CpuTierLaunchTurbo);
    }
}

bool a825SampleTsensRo(int32_t *outCpuDeciC, int32_t *outGpuDeciC, int32_t *outMaxDeciC) {
    if (!__atomic_load_n(&gA825.tsensReady, __ATOMIC_ACQUIRE)) return false;
    bool hasCpu = false, hasGpu = false;
    int32_t cpuMax = -1000, gpuMax = -1000;
    auto pollRange = [](const A825TsensCtl &t, uint32_t sLo, uint32_t sHi, bool &has, int32_t &best) {
        if (!t.ok || !t.tm.virt) return;
        for (uint32_t s = sLo; s <= sHi; ++s) {
            const uint32_t raw = a825Rd32(t.tm.virt, 0x0a0u + 4u * s);
            int32_t dC = 0;
            if (tb376fcA825DecodeTsensV2(raw, &dC)) {
                if (!has || dC > best) { best = dC; has = true; }
            }
        }
    };
    pollRange(gA825.tsens[0], 1u, 7u, hasCpu, cpuMax);    // Prime X4 (1..3) + A720 (4..7)
    pollRange(gA825.tsens[1], 1u, 10u, hasCpu, cpuMax);   // cpuss (1..2) + A720 (3..8) + Little (9..10)
    pollRange(gA825.tsens[2], 5u, 10u, hasGpu, gpuMax);   // gpu-0..gpu-5 (5..10)
    if (!hasCpu && !hasGpu) return false;
    const int32_t effCpu = hasCpu ? cpuMax : gpuMax;
    const int32_t effGpu = hasGpu ? gpuMax : cpuMax;
    const int32_t effMax = (effCpu > effGpu) ? effCpu : effGpu;
    __atomic_store_n(&gA825.tsensCpuDeciC, effCpu, __ATOMIC_RELAXED);
    __atomic_store_n(&gA825.tsensGpuDeciC, effGpu, __ATOMIC_RELAXED);
    __atomic_store_n(&gA825.tsensMaxDeciC, effMax, __ATOMIC_RELAXED);
    const int32_t prevPk = __atomic_load_n(&gA825.tsensPeakDeciC, __ATOMIC_RELAXED);
    if (!gA825.tsensValid || effMax > prevPk) {
        __atomic_store_n(&gA825.tsensPeakDeciC, effMax, __ATOMIC_RELAXED);
    }
    __atomic_store_n(&gA825.tsensValid, true, __ATOMIC_RELEASE);
    if (outCpuDeciC) *outCpuDeciC = effCpu;
    if (outGpuDeciC) *outGpuDeciC = effGpu;
    if (outMaxDeciC) *outMaxDeciC = effMax;
    return true;
}

void a825TeardownEpssAndTsens(void) {
    __atomic_store_n(&gA825.tsensReady, false, __ATOMIC_RELEASE);
    __atomic_store_n(&gA825.tsensValid, false, __ATOMIC_RELEASE);
    __atomic_store_n(&gA825.epssBootLiftActive, 0u, __ATOMIC_RELEASE);
    for (uint32_t c = 0u; c < 3u; ++c) {
        gA825.tsens[c].ok = false;
        unmapMmioWin(&gA825.tsens[c].tm);
        unmapMmioWin(&gA825.tsens[c].srot);
    }
    for (uint32_t d = 0u; d < 4u; ++d) {
        gA825.epss[d].ok = false;
        unmapMmioWin(&gA825.epss[d].win);
    }
}

int a825CoreStartLocked(void) {
    if (gA825.started) return 0;
    if (!gA825.gccVirt || !gA825.rpmhFn) return -1;
    if (!mapMmioWin(UINT64_C(0x221c8000), UINT64_C(0x1000), &gA825.qfprom) ||
        !mapMmioWin(UINT64_C(0x03d00000), UINT64_C(0x000ec000), &gA825.gpuSubsys)) {
        (void)a825CoreStopLocked();
        return -2;
    }
    gA825.speedBin = a825Rd32(gA825.qfprom.virt, 0x138u) & 0x1ffu;

    uint32_t a1Tier = 0u;
    (void)PE_parse_boot_argn("tb376fc-a1-tier", &a1Tier, sizeof(a1Tier));
    uint32_t explicitIfpc = 0u;
    const bool hasExplicitIfpc = PE_parse_boot_argn("tb376fc-gpu-ifpc", &explicitIfpc, sizeof(explicitIfpc));
    tb376fcA825ZeroBytes(&gA825.ifpc, sizeof(gA825.ifpc));
    gA825.ifpc.mode = tb376fcA825ResolveIfpcMode(hasExplicitIfpc, explicitIfpc, a1Tier);
    uint32_t camPace = 1u;
    (void)PE_parse_boot_argn("tb376fc-gpu-cam-pace", &camPace, sizeof(camPace));
    __atomic_store_n(&gA825.camPaceEnabled, (camPace > 2u) ? 2u : static_cast<uint8_t>(camPace), __ATOMIC_RELEASE);
    uint32_t dpuLatchGuard = 1u;
    (void)PE_parse_boot_argn("tb376fc-dpu-latch-guard", &dpuLatchGuard, sizeof(dpuLatchGuard));
    a825DpuLatchGuardInit(dpuLatchGuard);
    __atomic_store_n(&gA825.lastBgSubmitNs, 0ull, __ATOMIC_RELEASE);
    a825SchedInitMode(kA825SchedModeBalanced);
    __atomic_store_n(&gA825.lastFenceIrqTicks, 0ull, __ATOMIC_RELEASE);
    const bool isMode2B = (gA825.ifpc.mode >= kA825IfpcModeCxSlumber);

    const uint32_t arcAddrs[2] = { 0x000300a0u, 0x00030050u };
    const uint32_t arcDatas[2] = { 6u, 2u };
    const bool arcWaits[2] = { true, true };
    (void)gA825.rpmhFn(gA825.rpmhCookie, arcAddrs, arcDatas, arcWaits, 2u);

    uint32_t tmp = 0u;
    const bool okGem = enableCbcr(gA825.gccVirt, 0x71010u, &tmp);
    const bool okAxi = enableCbcr(gA825.gccVirt, 0x71158u, &tmp);
    const bool okCx = isMode2B
        ? enableCxGdscMode2B(gA825.gpuSubsys.virt, &tmp)
        : enableGdsc(gA825.gpuSubsys.virt, 0x99080u, &tmp);
    const uint32_t aon[5] = { 0x993a4u, 0x99008u, 0x993a8u, 0x99004u, 0x990ccu };
    for (uint32_t i = 0u; i < 5u; ++i) a825Wr32(gA825.gpuSubsys.virt, aon[i], a825Rd32(gA825.gpuSubsys.virt, aon[i]) | 1u);
    if (isMode2B) {
        enableCbcrSkip(gA825.gccVirt, kA825GccGpuGpll0CphCbcrOff);
        if (configHubClk200Mhz(gA825.gpuSubsys.virt)) {
            gA825.ifpc.mode2bFlags |= kA825Mode2bFlagHubClkOk;
        }
    }
    const bool okAhb = enableCbcr(gA825.gpuSubsys.virt, 0x990bcu, &tmp);
    (void)enableCbcr(gA825.gpuSubsys.virt, 0x990e4u, &tmp);
    if (isMode2B && configGmuClk500Mhz(gA825.gpuSubsys.virt)) {
        gA825.ifpc.mode2bFlags |= kA825Mode2bFlagGmuClkOk;
    }
    (void)enableCbcr(gA825.gpuSubsys.virt, 0x990d4u, &tmp);
    (void)enableCbcr(gA825.gpuSubsys.virt, 0x990e8u, &tmp);
    (void)enableCbcr(gA825.gpuSubsys.virt, 0x993e8u, &tmp);
    const bool okSmmu = enableCbcr(gA825.gpuSubsys.virt, 0x97000u, &tmp);
    if (!okGem || !okAxi || !okCx || !okAhb || !okSmmu) { (void)a825CoreStopLocked(); return -3; }

    int64_t scmRc = 0;
    if (isMode2B) {
        configGxGdscWaitRet(gA825.gpuSubsys.virt);
        Tb376fcA825IfpcHwOps ahbOps{};
        a825IfpcMakeOps(&ahbOps);
        tb376fcA825EnableAhbTimeoutDetection(&ahbOps);
        // Exact stock gen8_scm_gpu_init_cx_regs (0x52c30): 0xB = BIT(0)|BIT(1)[BCL]|BIT(3) ONCE at cold boot!
        scmRc = a825ScmGpuInitRegs(kA825ScmMaskWithBcl);
        if (scmRc == 0) {
            gA825.ifpc.mode2bFlags |= kA825Mode2bFlagScmBclOk;
        } else {
            const int64_t fbRc = a825ScmGpuInitRegs(kA825ScmMaskBase);
            IOLog("[tb376fc-gpu-ifpc] scm(0xB)=%lld fallback scm(0x9)=%lld\n",
                  static_cast<long long>(scmRc), static_cast<long long>(fbRc));
            scmRc = fbRc;
        }
    } else {
        scmRc = a825ScmGpuInitRegs(kA825ScmMaskBase);
    }

    gA825.smmuBase = gA825.gpuSubsys.virt + 0xa0000u;
    const uint32_t idr1 = a825Rd32(gA825.smmuBase, 0x024u);
    const uint64_t pgSz = ((idr1 & (1u << 31)) != 0u) ? UINT64_C(0x10000) : UINT64_C(0x1000);
    const uint32_t globPg = 1u << (((idr1 >> 28) & 7u) + 1u);
    gA825.gr1Off = pgSz;
    gA825.cb0Off = static_cast<uint64_t>(globPg + 0u) * pgSz;
    gA825.cb5Off = static_cast<uint64_t>(globPg + 5u) * pgSz;

    bool ptBufOk = a825AllocDma(32768u * 1024u, &gA825.ptBuf);
    if (!ptBufOk) {
        IOLog("[tb376fc-a825-kmd] 32MiB ptBuf alloc failed, falling back to 16MiB\n");
        ptBufOk = a825AllocDma(16384u * 1024u, &gA825.ptBuf);
    }
    if (!ptBufOk ||
        !a825AllocDma(1024u * 1024u, &gA825.gmuBuf) ||
        !a825AllocDma(512u * 1024u, &gA825.gfxBuf)) {
        (void)a825CoreStopLocked();
        return -4;
    }

    a825CopyGmuDramSegmentsLocked();
    const uint32_t kHfi = UINT32_C(0x60020000);
    volatile uint32_t *hfiW = reinterpret_cast<volatile uint32_t *>(gA825.gmuBuf.virt + 0xb0000u);
    a825HfiInitTable(hfiW, kHfi);
    if (tb376fc_gpu_sqe_fw_len > 4u) tb376fcA825CopyBytes(gA825.gfxBuf.virt + 0x00000u, tb376fc_gpu_sqe_fw + 4u, tb376fc_gpu_sqe_fw_len - 4u);
    if (tb376fc_gpu_aqe_fw_len > 4u) tb376fcA825CopyBytes(gA825.gfxBuf.virt + 0x20000u, tb376fc_gpu_aqe_fw + 4u, tb376fc_gpu_aqe_fw_len - 4u);
    gA825.rb0 = reinterpret_cast<volatile uint32_t *>(gA825.gfxBuf.virt + 0x30000u);
    gA825.scratch = reinterpret_cast<volatile uint32_t *>(gA825.gfxBuf.virt + 0x40000u);
    gA825.scratch[0] = 0u; gA825.scratch[1] = 0u; gA825.scratch[0x40] = 0u; gA825.scratch[0x43] = 0u;

    const uint32_t ptPages = static_cast<uint32_t>(gA825.ptBuf.size >> 12);
    uint16_t *livePte = static_cast<uint16_t *>(IOMallocZero(sizeof(uint16_t) * ptPages));
    uint32_t *parentL2 = static_cast<uint32_t *>(IOMallocZero(sizeof(uint32_t) * ptPages));
    uint32_t *freeNext = static_cast<uint32_t *>(IOMallocZero(sizeof(uint32_t) * ptPages));
    if (!livePte || !parentL2 || !freeNext) {
        if (livePte) IOFree(livePte, sizeof(uint16_t) * ptPages);
        if (parentL2) IOFree(parentL2, sizeof(uint32_t) * ptPages);
        if (freeNext) IOFree(freeNext, sizeof(uint32_t) * ptPages);
        (void)a825CoreStopLocked();
        return -4;
    }
    tb376fcA825PtPoolInit(
        &gA825.ptPool, reinterpret_cast<uint64_t *>(gA825.ptBuf.virt),
        gA825.ptBuf.phys, ptPages, livePte, parentL2, freeNext);
    bool ptOk = ptAllocPage(&gA825.gmuL0) && ptAllocPage(&gA825.gfxL0);
    ptOk = ptOk && a825PtMapRange4k(gA825.gmuL0, 0x00004000ull, gA825.gmuBuf.phys + 0x00000ull, 0x17000u, 0u, kA825PtPrivRwx);
    ptOk = ptOk && a825PtMapRange4k(gA825.gmuL0, 0x00100000ull, gA825.gmuBuf.phys + 0x20000ull, 0x1d000u, 0u, kA825PtPrivRwx);
    ptOk = ptOk && a825PtMapRange4k(gA825.gmuL0, 0x00200000ull, gA825.gmuBuf.phys + 0x40000ull, 0x20000u, 0u, kA825PtPrivRwx);
    ptOk = ptOk && a825PtMapRange4k(gA825.gmuL0, 0x00300000ull, gA825.gmuBuf.phys + 0x60000ull, 0x26000u, 0u, kA825PtPrivRwx);
    ptOk = ptOk && a825PtMapRange4k(gA825.gmuL0, 0x60000000ull, gA825.gmuBuf.phys + 0x90000ull, 0x02000u, 1u, kA825PtPrivRwx);
    ptOk = ptOk && a825PtMapRange4k(gA825.gmuL0, 0x60010000ull, gA825.gmuBuf.phys + 0xa0000ull, 0x10000u, 1u, kA825PtPrivRwx);
    ptOk = ptOk && a825PtMapRange4k(gA825.gmuL0, 0x60020000ull, gA825.gmuBuf.phys + 0xb0000ull, 0x04000u, 1u, kA825PtPrivRwx);
    ptOk = ptOk && a825PtMapRange4k(gA825.gmuL0, 0x60030000ull, gA825.gmuBuf.phys + 0xc0000ull, 0x10000u, 1u, kA825PtPrivRwx);
    ptOk = ptOk && a825PtMapRange4k(gA825.gfxL0, 0x00010000ull, gA825.gfxBuf.phys + 0x00000ull, 0x1c000u, 0u, kA825PtUserRx);
    ptOk = ptOk && a825PtMapRange4k(gA825.gfxL0, 0x00030000ull, gA825.gfxBuf.phys + 0x20000ull, 0x07000u, 0u, kA825PtUserRx);
    ptOk = ptOk && a825PtMapRange4k(gA825.gfxL0, 0x00040000ull, gA825.gfxBuf.phys + 0x30000ull, 0x08000u, 1u, kA825PtUserRw);
    ptOk = ptOk && a825PtMapRange4k(gA825.gfxL0, 0x00050000ull, gA825.gfxBuf.phys + 0x40000ull, 0x01000u, 1u, kA825PtUserRw);
    // Hotfix-R2/R4b/R6: Map UCHE_TRAP_BASE (0x0001fffffffff000) to dedicated 4K sink page
    ptOk = ptOk && a825PtMapRange4k(gA825.gfxL0, UINT64_C(0x0001fffffffff000), gA825.gfxBuf.phys + 0x41000ull, 0x01000u, 1u, kA825PtUserRw);
    a825DcacheCleanInv(gA825.ptBuf.virt, gA825.ptBuf.size);
    a825DcacheCleanInv(gA825.gmuBuf.virt, gA825.gmuBuf.size);
    a825DcacheCleanInv(gA825.gfxBuf.virt, gA825.gfxBuf.size);

    gA825.cb5Ok = ptOk && smmuProgramBank(gA825.cb5Off, 5u, 5u, 0x0005u, 5u, gA825.ptBuf.phys + (static_cast<uint64_t>(gA825.gmuL0) << 12));
    gA825.cb0Ok = ptOk && smmuProgramBank(gA825.cb0Off, 0u, 0u, 0x0000u, 1u, gA825.ptBuf.phys + (static_cast<uint64_t>(gA825.gfxL0) << 12));
    if (!gA825.cb5Ok || !gA825.cb0Ok) { (void)a825CoreStopLocked(); return -5; }

    gA825.gmuCxClksGdscOffFn = a825GmuCxClksGdscOffLocked;
    gA825.gmuWarmRebootFn = a825GmuWarmRebootLocked;

    A825GmuHfiDiag hfiDiag{};
    const int gmuBootRc = a825BootGmuCm3AndHfiLocked(scmRc, 0u, &hfiDiag);
    if (gmuBootRc == -6 || gmuBootRc == -7) { (void)a825CoreStopLocked(); return gmuBootRc; }
    IOLog("[tb376fc-a825-kmd] GMU HFI scm=%lld perf=%d bw=%d fw=%d vote=%d oob=%u start=%d pwr_clk=(0x%x->0x%x) err=0x%x\n",
          static_cast<long long>(hfiDiag.scmRc), hfiDiag.rcPerf, hfiDiag.rcBw, hfiDiag.rcFw, hfiDiag.rcVote,
          hfiDiag.oobOk ? 1u : 0u, hfiDiag.rcStart, hfiDiag.pwrClkPre, hfiDiag.pwrClkPost, hfiDiag.fwErr);
    if (gmuBootRc != 0) {
        (void)a825CoreStopLocked();
        return -9;
    }
    gA825.gxOn = true;
    gA825.hwId = a825GpuRd(gA825.gpuSubsys.virt, 0x00000u);
    if (gA825.hwId != TB376FC_A825_HW_ID) {
        (void)a825CoreStopLocked();
        return -8;
    }
    const uintptr_t g = gA825.gpuSubsys.virt;
    if (!a825InitGxPipelineLocked(false)) {
        (void)a825CoreStopLocked();
        return -10;
    }

    gA825.nextFence = 1u;
    gA825.observedFence = 0u;
    gA825.nextHandle = 16u;
    uint32_t nextSessionGen = gA825.sessionGen + 1u;
    if (nextSessionGen == 0u) nextSessionGen = 1u;
    gA825.sessionGen = nextSessionGen;
    gA825.started = true;
    IOLog("[tb376fc-a825-kmd] PERSISTENT ONLINE hw=0x%08x bin=0x%03x gmu=(0x%08x,0x%08x) zap=%u/%d secCtrl=0x%08x rptr=%u/%u pt=%u/%u\n",
          gA825.hwId, gA825.speedBin, gA825.gmuVer0, gA825.gmuVer2,
          gA825.v8Diag.zapLoaded, gA825.v8Diag.zapPasStatus, gA825.v8Diag.zapSecvidTrustCntl,
          a825GpuRd(g, 0x00806u), gA825.rbWptr, gA825.ptPool.usedPages, gA825.ptPool.totalPages);
    a825InitCpuEpssDynamic();
    a825InitTsensRo();
    return 0;
}

int a825RecoverGxLocked(void) {
    if (!gA825.started || !gA825.gxOn || !gA825.gpuSubsys.virt || !gA825.gfxBuf.virt || !gA825.scratch || !gA825.rb0) {
        return -1;
    }
    if (gA825.recovering || gA825.recoverCount >= 8u) {
        return -2;
    }
    if (a825EnsureGpuAwakeLocked() != 0) {
        return -3;
    }
    gA825.recovering = true;
    const uintptr_t g = gA825.gpuSubsys.virt;

    // 1. Mask/clear RBBM IRQs, halt SQE and GBIF so all in-flight GX AXI traffic quiesces cleanly
    a825GpuWr(g, 0x00062u, 0u);
    a825GpuWr(g, 0x00061u, 0xffffffffu);
    a825GpuWr(g, 0x00815u, 0u);
    a825GpuWr(g, 0x03c45u, 0x18u);
    a825GpuWr(g, 0x0000au, 1u);
    __asm__ volatile("dsb sy" ::: "memory");
    for (uint32_t us = 0u; us < 5000u; us += 20u) {
        if ((a825GpuRd(g, 0x03c46u) & 0x18u) == 0x18u) break;
        IODelay(20);
    }

    // 2. End any latched SMMU CB0/global fault (preserve live BO page tables!)
    if (gA825.smmuBase && gA825.cb0Ok) {
        const uint32_t sg = a825Rd32(gA825.smmuBase, 0x048u);
        if (sg != 0u) a825Wr32(gA825.smmuBase, 0x048u, sg);
        const uint32_t fsr = a825Rd32(gA825.smmuBase, gA825.cb0Off + 0x58u) & ~UINT32_C(0x600);
        if ((fsr & (1u << 30)) != 0u) {
            a825Wr32(gA825.smmuBase, gA825.cb0Off + 0x08u, 1u);  // CB_RESUME terminate
        }
        if (fsr != 0u) {
            a825Wr32(gA825.smmuBase, gA825.cb0Off + 0x58u, fsr);
        }
        smmuTlbSync(gA825.cb0Off);
    }

    // 3. Soft-reset GX/CP via A8XX_RBBM_SW_RESET_CMD (0x00073) without disturbing GMU/clocks/SMMU
    a825GpuWr(g, 0x00073u, 1u);
    __asm__ volatile("dsb sy" ::: "memory");
    IODelay(100);
    a825GpuWr(g, 0x00073u, 0u);
    __asm__ volatile("dsb sy" ::: "memory");
    IODelay(100);

    // 4. Advance monotonic fence scratch past wedged batch so blocked clients wake immediately
    const uint32_t resumeFence = (gA825.nextFence > 1u) ? (gA825.nextFence - 1u) : 0u;
    tb376fcA825ZeroBytes(gA825.gfxBuf.virt + 0x30000u, 0x8000u);
    a825DcacheCleanInv(gA825.gfxBuf.virt + 0x30000u, 0x8000u);
    gA825.scratch[0] = 0u;
    gA825.scratch[1] = 0u;
    gA825.scratch[0x40] = resumeFence;
    gA825.scratch[0x43] = resumeFence;
    a825DcacheCleanInv(gA825.gfxBuf.virt + 0x40000u, 0x200u);
    gA825.observedFence = resumeFence;
    gA825.lastSubmitClient = 0u;
    gA825.lastSubmitFence = 0u;

    // 5. Re-initialize GX pipeline + CP_ME_INIT + non-secure exit + RBBM IRQ
    const bool ok = a825InitGxPipelineLocked(true);
    __atomic_store_n(&gA825.hwCtrReady, false, __ATOMIC_RELEASE);
    gA825.recoverCount++;
    if (ok) gA825.suspends++;
    gA825.recovering = false;
    IOLog("[tb376fc-a825-kmd] RECOVERY #%u ok=%u rptr=%u/%u sec=0x%x cb0=0x%x fence=%u\n",
          gA825.recoverCount, ok ? 1u : 0u, a825GpuRd(g, 0x00806u), gA825.rbWptr,
          gA825.v8Diag.zapSecvidTrustCntl,
          gA825.smmuBase ? a825Rd32(gA825.smmuBase, gA825.cb0Off + 0x58u) : 0u,
          resumeFence);
    return ok ? 0 : -3;
}

int a825CoreStopLocked(void) {
    // Publish stopped state and quiesce RBBM IRQs BEFORE draining background threads,
    // thread calls, or freeing DMA/MMIO windows so lock-free readers cannot UAF.
    const bool wasStarted = __atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE);
    __atomic_store_n(&gA825.started, false, __ATOMIC_RELEASE);
    __atomic_store_n(&gA825.dcvsEnabled, false, __ATOMIC_RELEASE);
    __atomic_store_n(&gA825.tsensReady, false, __ATOMIC_RELEASE);
    __atomic_store_n(&gA825.tsensValid, false, __ATOMIC_RELEASE);
    if (gA825.gpuSubsys.virt && !gA825.ifpc.cxCollapsed) {
        if (gA825.gxOn && __atomic_load_n(&gA825.oobHeld, __ATOMIC_ACQUIRE)) {
            a825GpuWr(gA825.gpuSubsys.virt, 0x00062u, 0u);
            a825GpuWr(gA825.gpuSubsys.virt, 0x00061u, 0xffffffffu);
            a825GpuWr(gA825.gpuSubsys.virt, 0x00815u, 0u);
            __asm__ volatile("dsb sy" ::: "memory");
        }
        if (__atomic_load_n(&gA825.oobHeld, __ATOMIC_ACQUIRE)) {
            __atomic_store_n(&gA825.oobHeld, false, __ATOMIC_RELEASE);
            gA825.ifpc.oobHeld = 0u;
            a825GpuWr(gA825.gpuSubsys.virt, 0x1f994u, UINT32_C(1) << 31);
            IOSleep(5);
        }
    }
    thread_call_t wakeCall = gA825.fenceWakeCall;
    IOLock *dcvsLk = gA825.dcvsLock;
    IOLock *waitLk = gA825.waitLock;
    const bool needDrain =
        (__atomic_load_n(&gA825.scrubberRunning, __ATOMIC_ACQUIRE) != 0u) ||
        (__atomic_load_n(&gA825.dcvsRunning, __ATOMIC_ACQUIRE) != 0u) ||
        (wakeCall != nullptr) ||
        (wasStarted && waitLk != nullptr) ||
        (__atomic_load_n(&gA825.sched, __ATOMIC_ACQUIRE) != nullptr);
    if (needDrain) {
        if (gA825.lock) IOLockUnlock(gA825.lock);
        a825DpuLatchGuardWakeAll();
        a825SchedResetAndWakeAll(0u);
        if (waitLk) {
            IOLockLock(waitLk);
            IOLockWakeup(waitLk, &gA825.waitLock, false);
            IOLockUnlock(waitLk);
        }
        if (dcvsLk) {
            __atomic_store_n(&gA825.dcvsWakePending, 1u, __ATOMIC_RELEASE);
            IOLockLock(dcvsLk);
            IOLockWakeup(dcvsLk, &gA825.dcvsLock, false);
            IOLockUnlock(dcvsLk);
        }
        __atomic_store_n(&gA825.scrubberStop, 1u, __ATOMIC_RELEASE);
        a825WakeWatch();
        for (uint32_t ms = 0u; ms < 500u && __atomic_load_n(&gA825.dcvsRunning, __ATOMIC_ACQUIRE) != 0u; ++ms) {
            IOSleep(1);
        }
        if (__atomic_load_n(&gA825.scrubberRunning, __ATOMIC_ACQUIRE) != 0u) {
            a825StopScrubber();
        }
        if (wakeCall) {
            (void)thread_call_cancel_wait(wakeCall);
        }
        if (gA825.lock) IOLockLock(gA825.lock);
    }
    for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
        if (gA825.ovf[oi].desc) {
            (void)gA825.ovf[oi].desc->complete();
            gA825.ovf[oi].desc->release();
            tb376fcA825ZeroBytes(&gA825.ovf[oi], sizeof(gA825.ovf[oi]));
        }
    }
    gA825.ovfCount = 0u;
    gA825.ovfBytes = 0ull;
    if (gA825.grave) {
        for (uint32_t i = 0u; i < gA825.graveCount; ++i) {
            if (wasStarted && gA825.cb0Ok && gA825.grave[i].bytes > 0ull) {
                a825PtUnmapRange4k(gA825.gfxL0, gA825.grave[i].iova, static_cast<size_t>(gA825.grave[i].bytes));
            }
            if (gA825.grave[i].desc) {
                (void)gA825.grave[i].desc->complete();
                gA825.grave[i].desc->release();
            }
        }
        gA825.graveCount = 0u;
        gA825.graveBytes = 0ull;
    }
    for (uint32_t i = 0u; i < kV8MaxBos; ++i) {
        if (gA825.bos && gA825.bos[i].inUse) {
            if (gA825.bos[i].mapped) a825PtUnmapRange4k(gA825.gfxL0, gA825.bos[i].iova, static_cast<size_t>(gA825.bos[i].bytes));
            if (gA825.bos[i].desc) { (void)gA825.bos[i].desc->complete(); gA825.bos[i].desc->release(); }
            tb376fcA825ZeroBytes(&gA825.bos[i], sizeof(gA825.bos[i]));
        }
    }
    if (gA825.gpuSubsys.virt) {
        if (!gA825.ifpc.cxCollapsed) {
            a825GpuWr(gA825.gpuSubsys.virt, 0x1f800u, 1u);
            if (gA825.smmuBase) {
                if (gA825.cb0Ok) smmuQuiesceBank(gA825.cb0Off, 0u);
                if (gA825.cb5Ok) smmuQuiesceBank(gA825.cb5Off, 5u);
            }
            a825Wr32(gA825.gpuSubsys.virt, 0x99080u, a825Rd32(gA825.gpuSubsys.virt, 0x99080u) | 1u);
        }
    }
    a825TeardownEpssAndTsens();
    if (gA825.ptPool.totalPages > 0u) {
        const uint32_t n = gA825.ptPool.totalPages;
        if (gA825.ptPool.livePteCount) IOFree(gA825.ptPool.livePteCount, sizeof(uint16_t) * n);
        if (gA825.ptPool.parentL2Slot) IOFree(gA825.ptPool.parentL2Slot, sizeof(uint32_t) * n);
        if (gA825.ptPool.freeNext) IOFree(gA825.ptPool.freeNext, sizeof(uint32_t) * n);
    }
    tb376fcA825ZeroBytes(&gA825.ptPool, sizeof(gA825.ptPool));
    a825FreeDma(&gA825.gfxBuf);
    gA825.rb0 = nullptr;
    gA825.scratch = nullptr;
    a825FreeDma(&gA825.gmuBuf);
    a825FreeDma(&gA825.ptBuf);
    unmapMmioWin(&gA825.gpuSubsys);
    gA825.smmuBase = 0u;
    unmapMmioWin(&gA825.qfprom);
    gA825.started = false; gA825.gxOn = false; gA825.oobHeld = false; gA825.ifpc.oobHeld = 0u; gA825.ifpc.slumberActive = 0u; gA825.ifpc.cxCollapsed = 0u; gA825.cacheCount = 0u; gA825.impCount = 0u; gA825.mappedCount = 0u; gA825.recovering = false;
    gA825.bootTurboActive = 0u; gA825.dcvsWakePending = 0u;
    gA825.compInFlightFence = 0u; gA825.compInFlightSampledFence = 0u; gA825.compInFlightStartNs = 0ull;
    gA825.lastBgSubmitNs = 0ull;
    gA825.cb0Ok = false; gA825.cb5Ok = false; gA825.suspends++;
    return 0;
}

#endif  // !TB376FC_A825_HOST_TEST
