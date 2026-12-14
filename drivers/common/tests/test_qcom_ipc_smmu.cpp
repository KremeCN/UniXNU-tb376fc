/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host ASan+UBSan unit tests for Tb376fcQcomIpcSmmu SMMU, IPCC, GLINK, SMEM & DRV2 RPMh:
 *   1. Partial unmap on an unmapped hole flushes cache + syncs TLB before releasing PT pages.
 *   2. Partial unmap hitting a misaligned 2 MiB block flushes cache + syncs TLB.
 *   3. Failed TLB sync pins emptied PT pages (fail-closed against walk-cache reuse).
 *   4. Unmap failing on the first page skips unnecessary cache clean / TLB sync.
 *   5. Mid-range map_range / alloc_and_map pool exhaustion rolls back prefix PTEs & PT pages.
 *   6. map_4k L3 pool exhaustion cleans up a freshly allocated empty L2 table.
 *   7. Shared DRV2 RPMh leaf lock mutual exclusion & reacquisition across threads.
 *   8. Oryon-safe DRV2 Active TCS hardening & stale-TRIGGER reclaim.
 *   9. VRM single-cmd VOLT -> MODE -> ENABLE sequence & mid-sequence timeout rollback.
 *  10. SMMU program_bank EXIDS=1 and EXIDS=0 S2CR/SMR disable->dsb->write->dsb->enable ordering.
 *  11. IPCC register_route publishes active slot before IRQ unmask & rolls back on error.
 *  12. GLINK poll_rx pops oversized/malformed frames (no FIFO wedge) & rejects uint32 wrap.
 *  13. SMMU alloc_and_map quarantines detached PT pages when tlb_sync fails & drains on recovery.
 *  14. SMEM rejects non-power-of-two / oversized cacheline values cleanly.
 *  15. SMMU bottom-up PT clean order (L3->L2->L1) & program_bank SCTLR disable + fault rollback.
 *  16. GLINK SMEM warm-init syncs local cursors to peer cursors & resets corrupt/OOB pointers.
 *  17. RPMh Active TCS rejects unexecuted wait=true/fire-and-forget commands & clamps fallback_tries>=1.
 *  18. IPCC probe_ro gates RECV_ID on CLEAR_ON_RD==0 & seqlock/reg_lock serializes route updates vs dispatch_rx.
 *  19. GLINK rcid/lcid aliasing, partial-failure state leaks & poll_rx FIFO-size off-by-8 guard.
 *  20. PAS ELF64 metadata_bytes overflow, WAITQ EBUSY curReq preservation & pre-TZ boot_image validation.
 *  21. SMEM legacy TOC uint32 overflow & $TOC ceiling protection.
 *  22. Shared ABI C signatures (void pwr_probe/start, orne_bt_start) & EPSS Row-0 cpu_valid_mask reset.
 */
#include "Tb376fcQcomIpcSmmu.h"
#include "Tb376fcSharedAbi.h"
#include "Tb376fcStandbyTier1.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <type_traits>
#include <vector>

namespace {

static int gFailures = 0;

#define CHECK(cond)                                                             \
    do {                                                                        \
        if (!(cond)) {                                                          \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);\
            gFailures += 1;                                                     \
            return;                                                             \
        }                                                                       \
    } while (0)

struct MockSmmuHw {
    Tb376fcIpc2SmmuDomain *dom;
    uint32_t expectedActiveDuringSync;
    uint32_t cacheCleanCalls;
    uint32_t tlbiallCalls;
    uint32_t tlbsyncCalls;
    uint32_t tlbstatusReads;
    bool failSyncTimeout;
    bool sawPrematurePtFree;
};

static uint64_t cbBaseForDom(const Tb376fcIpc2SmmuDomain *dom) {
    return TB376FC_IPC2_SMMU_APPS_BASE +
        (static_cast<uint64_t>(dom->global_pages_cached) + dom->bank) *
        dom->hw_page_size_cached;
}

static int mockRead32(void *raw, uint64_t pa, uint32_t *outVal) {
    auto *hw = static_cast<MockSmmuHw *>(raw);
    const uint64_t cb = cbBaseForDom(hw->dom);
    if (pa == cb + TB376FC_IPC2_SMMU_CB_TLBSTATUS) {
        hw->tlbstatusReads += 1u;
        if (hw->expectedActiveDuringSync != 0u &&
            hw->dom->active_table_pages != hw->expectedActiveDuringSync) {
            hw->sawPrematurePtFree = true;
        }
        *outVal = hw->failSyncTimeout ? 1u : 0u;
        return TB376FC_IPC2_OK;
    }
    *outVal = 0u;
    return TB376FC_IPC2_OK;
}

static int mockWrite32(void *raw, uint64_t pa, uint32_t /*val*/) {
    auto *hw = static_cast<MockSmmuHw *>(raw);
    const uint64_t cb = cbBaseForDom(hw->dom);
    if (pa == cb + TB376FC_IPC2_SMMU_CB_S1_TLBIALL) {
        hw->tlbiallCalls += 1u;
    } else if (pa == cb + TB376FC_IPC2_SMMU_CB_TLBSYNC) {
        hw->tlbsyncCalls += 1u;
    }
    if (hw->expectedActiveDuringSync != 0u &&
        hw->dom->active_table_pages != hw->expectedActiveDuringSync) {
        hw->sawPrematurePtFree = true;
    }
    return TB376FC_IPC2_OK;
}

static void mockDsb(void * /*raw*/) {}
static void mockUdelay(void * /*raw*/, uint32_t /*usec*/) {}

static void mockCacheClean(void *raw, void * /*va*/, uint64_t /*pa*/, size_t /*bytes*/) {
    auto *hw = static_cast<MockSmmuHw *>(raw);
    hw->cacheCleanCalls += 1u;
    if (hw->expectedActiveDuringSync != 0u &&
        hw->dom->active_table_pages != hw->expectedActiveDuringSync) {
        hw->sawPrematurePtFree = true;
    }
}

static Tb376fcIpc2MmioOps makeMockOps(MockSmmuHw *hw) {
    Tb376fcIpc2MmioOps ops{};
    ops.ctx = hw;
    ops.read32 = mockRead32;
    ops.write32 = mockWrite32;
    ops.dsb = mockDsb;
    ops.udelay = mockUdelay;
    ops.cache_clean = mockCacheClean;
    return ops;
}

static int initTestDomain(Tb376fcIpc2SmmuDomain *dom, void *pool, size_t poolBytes) {
    return tb376fc_ipc2_smmu_domain_init_pcie_qtb(
        dom, pool, UINT64_C(0x900000000), poolBytes, 10, 11);
}

static void testPartialUnmapHoleFlushesAndDefersPtFree() {
    alignas(4096) uint8_t pool[8u * 4096u] = {};
    Tb376fcIpc2SmmuDomain dom{};
    CHECK(initTestDomain(&dom, pool, sizeof(pool)) == TB376FC_IPC2_OK);
    dom.hw_programmed = true;

    const uint64_t iova0 = TB376FC_IPC2_SMMU_WCN_IOVA_START;
    CHECK(tb376fc_ipc2_smmu_map_4k(
              &dom, iova0, UINT64_C(0x900100000),
              TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB) == TB376FC_IPC2_OK);
    CHECK(dom.mapped_4k_pages == 1u);
    CHECK(dom.active_table_pages == 3u);

    MockSmmuHw hw{};
    hw.dom = &dom;
    hw.expectedActiveDuringSync = 3u;
    const Tb376fcIpc2MmioOps ops = makeMockOps(&hw);

    /* Page 0 is mapped; page 1 is an unmapped hole. */
    const int rc = tb376fc_ipc2_smmu_unmap_range(&dom, &ops, iova0, 2u * 4096u);
    CHECK(rc == TB376FC_IPC2_ERR_NOT_FOUND);
    CHECK(hw.cacheCleanCalls == 1u);
    CHECK(hw.tlbiallCalls == 1u);
    CHECK(hw.tlbsyncCalls == 1u);
    CHECK(hw.tlbstatusReads == 1u);
    CHECK(!hw.sawPrematurePtFree);
    CHECK(dom.tlb_sync_count == 1u);
    CHECK(dom.mapped_4k_pages == 0u);
    CHECK(dom.active_table_pages == 1u);

    Tb376fcIpc2SmmuWalkResult walk{};
    CHECK(tb376fc_ipc2_smmu_walk(&dom, iova0, &walk) == TB376FC_IPC2_ERR_NOT_FOUND);
}

static void testPartialUnmapMisaligned2mFlushesAndSyncs() {
    alignas(4096) uint8_t pool[8u * 4096u] = {};
    Tb376fcIpc2SmmuDomain dom{};
    CHECK(initTestDomain(&dom, pool, sizeof(pool)) == TB376FC_IPC2_OK);
    dom.hw_programmed = true;

    const uint64_t iova2m = TB376FC_IPC2_SMMU_WCN_IOVA_START + UINT64_C(0x200000);
    const uint64_t iova4k = iova2m - UINT64_C(0x1000);
    CHECK(tb376fc_ipc2_smmu_map_4k(
              &dom, iova4k, UINT64_C(0x900100000),
              TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB) == TB376FC_IPC2_OK);
    CHECK(tb376fc_ipc2_smmu_map_range(
              &dom, iova2m, UINT64_C(0x900200000), TB376FC_IPC2_SMMU_BLOCK_2M_SIZE,
              TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, true) == TB376FC_IPC2_OK);
    CHECK(dom.mapped_4k_pages == 1u);
    CHECK(dom.mapped_2m_blocks == 1u);
    CHECK(dom.active_table_pages == 3u);

    MockSmmuHw hw{};
    hw.dom = &dom;
    hw.expectedActiveDuringSync = 3u;
    const Tb376fcIpc2MmioOps ops = makeMockOps(&hw);

    /* Unmaps the 4K page before hitting the 2 MiB block with rem == 4 KiB. */
    const int rc = tb376fc_ipc2_smmu_unmap_range(&dom, &ops, iova4k, 2u * 4096u);
    CHECK(rc == TB376FC_IPC2_ERR_BOUNDS);
    CHECK(hw.cacheCleanCalls == 1u);
    CHECK(hw.tlbiallCalls == 1u);
    CHECK(hw.tlbsyncCalls == 1u);
    CHECK(!hw.sawPrematurePtFree);
    CHECK(dom.mapped_4k_pages == 0u);
    CHECK(dom.mapped_2m_blocks == 1u);
    CHECK(dom.active_table_pages == 2u); /* L1 + L2 (2 MiB block still live); L3 freed */
}

static void testUnmapTlbSyncTimeoutPinsPtPages() {
    alignas(4096) uint8_t pool[8u * 4096u] = {};
    Tb376fcIpc2SmmuDomain dom{};
    CHECK(initTestDomain(&dom, pool, sizeof(pool)) == TB376FC_IPC2_OK);
    dom.hw_programmed = true;

    const uint64_t iova0 = TB376FC_IPC2_SMMU_WCN_IOVA_START;
    CHECK(tb376fc_ipc2_smmu_map_4k(
              &dom, iova0, UINT64_C(0x900100000),
              TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB) == TB376FC_IPC2_OK);
    CHECK(dom.active_table_pages == 3u);

    MockSmmuHw hw{};
    hw.dom = &dom;
    hw.expectedActiveDuringSync = 3u;
    hw.failSyncTimeout = true;
    const Tb376fcIpc2MmioOps ops = makeMockOps(&hw);

    const int rc = tb376fc_ipc2_smmu_unmap_range(&dom, &ops, iova0, 4096u);
    CHECK(rc == TB376FC_IPC2_ERR_TIMEOUT);
    CHECK(hw.cacheCleanCalls == 1u);
    CHECK(hw.tlbiallCalls == 1u);
    CHECK(hw.tlbsyncCalls == 1u);
    CHECK(!hw.sawPrematurePtFree);
    /* Fail-closed: emptied L2/L3 pages stay quarantined when TLB sync fails. */
    CHECK(dom.active_table_pages == 3u);
    CHECK(dom.quarantined_pages == 2u);
    CHECK(dom.mapped_4k_pages == 0u);

    /* Next successful tlb_sync drains the quarantine bitmap cleanly (zero pool leak). */
    hw.failSyncTimeout = false;
    hw.expectedActiveDuringSync = 3u;
    CHECK(tb376fc_ipc2_smmu_tlb_sync(&ops, &dom) == TB376FC_IPC2_OK);
    CHECK(!hw.sawPrematurePtFree);
    CHECK(dom.quarantined_pages == 0u);
    CHECK(dom.active_table_pages == 1u);
}

static void testUnmapFirstPageMissingSkipsFlush() {
    alignas(4096) uint8_t pool[8u * 4096u] = {};
    Tb376fcIpc2SmmuDomain dom{};
    CHECK(initTestDomain(&dom, pool, sizeof(pool)) == TB376FC_IPC2_OK);
    dom.hw_programmed = true;

    MockSmmuHw hw{};
    hw.dom = &dom;
    const Tb376fcIpc2MmioOps ops = makeMockOps(&hw);

    const int rc = tb376fc_ipc2_smmu_unmap_range(
        &dom, &ops, TB376FC_IPC2_SMMU_WCN_IOVA_START, 4096u);
    CHECK(rc == TB376FC_IPC2_ERR_NOT_FOUND);
    CHECK(hw.cacheCleanCalls == 0u);
    CHECK(hw.tlbiallCalls == 0u);
    CHECK(hw.tlbsyncCalls == 0u);
}

static void testMapRangeMidExhaustionRollsBackPrefix() {
    /* 3 pages = L1 + one L2 + one L3: enough for one 2 MiB L3 window, not two. */
    alignas(4096) uint8_t pool[3u * 4096u] = {};
    Tb376fcIpc2SmmuDomain dom{};
    CHECK(initTestDomain(&dom, pool, sizeof(pool)) == TB376FC_IPC2_OK);

    /* Straddles a 2 MiB boundary so pages 0..1 use L3 #1 and page 2 exhausts the pool. */
    const uint64_t boundary = TB376FC_IPC2_SMMU_WCN_IOVA_START + UINT64_C(0x200000);
    const uint64_t startIova = boundary - UINT64_C(0x2000);
    const int rc = tb376fc_ipc2_smmu_map_range(
        &dom, startIova, UINT64_C(0x900100000), 4u * 4096u,
        TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, false);
    CHECK(rc == TB376FC_IPC2_ERR_NO_SPACE);
    CHECK(dom.mapped_4k_pages == 0u);
    CHECK(dom.mapped_2m_blocks == 0u);
    CHECK(dom.active_table_pages == 1u);

    for (uint64_t off = 0u; off < 4u * 4096u; off += 4096u) {
        Tb376fcIpc2SmmuWalkResult walk{};
        CHECK(tb376fc_ipc2_smmu_walk(&dom, startIova + off, &walk) == TB376FC_IPC2_ERR_NOT_FOUND);
    }

    /* Prefix was fully reclaimed: mapping just the first 2 pages must now succeed. */
    CHECK(tb376fc_ipc2_smmu_map_range(
              &dom, startIova, UINT64_C(0x900100000), 2u * 4096u,
              TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, false) == TB376FC_IPC2_OK);
    CHECK(dom.mapped_4k_pages == 2u);
    CHECK(dom.active_table_pages == 3u);
    CHECK(tb376fc_ipc2_smmu_unmap_range(&dom, nullptr, startIova, 2u * 4096u) == TB376FC_IPC2_OK);
    CHECK(dom.active_table_pages == 1u);

    /* Same pool exhaustion through alloc_and_map: returns error, out_iova=0, zero leaks. */
    uint64_t outIova = UINT64_C(0xdeadbeef);
    const int allocRc = tb376fc_ipc2_smmu_alloc_and_map(
        &dom, nullptr, UINT64_C(0x900101000), TB376FC_IPC2_SMMU_BLOCK_2M_SIZE + 4096u,
        4096u, TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, &outIova);
    CHECK(allocRc == TB376FC_IPC2_ERR_NO_SPACE);
    CHECK(outIova == 0ull);
    CHECK(dom.mapped_4k_pages == 0u);
    CHECK(dom.active_table_pages == 1u);
}

static void testMap4kL3ExhaustionCleansUpFreshL2() {
    /* 2 pages = L1 + 1 free page: ensureL2 succeeds, ensureL3 fails with ERR_NO_SPACE. */
    alignas(4096) uint8_t pool[2u * 4096u] = {};
    Tb376fcIpc2SmmuDomain dom{};
    CHECK(initTestDomain(&dom, pool, sizeof(pool)) == TB376FC_IPC2_OK);

    const uint64_t iova0 = TB376FC_IPC2_SMMU_WCN_IOVA_START;
    const int rc = tb376fc_ipc2_smmu_map_4k(
        &dom, iova0, UINT64_C(0x900100000),
        TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB);
    CHECK(rc == TB376FC_IPC2_ERR_NO_SPACE);
    CHECK(dom.mapped_4k_pages == 0u);
    CHECK(dom.active_table_pages == 1u);

    const auto *l1 = reinterpret_cast<const uint64_t *>(pool);
    CHECK(l1[(iova0 >> 30) & 0x3ull] == 0ull);
}

static void testRpmhDrv2LockExclusionAndReacquire() {
    std::atomic<uint32_t> inCritical{0u};
    std::atomic<bool> overlapSeen{false};
    uint64_t sharedCounter = 0ull;
    constexpr uint32_t kThreads = 4u;
    constexpr uint32_t kIters = 1500u;

    std::vector<std::thread> workers;
    workers.reserve(kThreads);
    for (uint32_t t = 0u; t < kThreads; ++t) {
        workers.emplace_back([&]() {
            for (uint32_t i = 0u; i < kIters; ++i) {
                tb376fc_rpmh_drv2_lock();
                if (inCritical.fetch_add(1u, std::memory_order_acq_rel) != 0u) {
                    overlapSeen.store(true, std::memory_order_release);
                }
                sharedCounter += 1ull;
                inCritical.fetch_sub(1u, std::memory_order_acq_rel);
                tb376fc_rpmh_drv2_unlock();
            }
        });
    }
    for (auto &w : workers) {
        w.join();
    }
    CHECK(!overlapSeen.load(std::memory_order_acquire));
    CHECK(inCritical.load(std::memory_order_acquire) == 0u);
    CHECK(sharedCounter == static_cast<uint64_t>(kThreads) * kIters);
}

struct MockIpc2RpmhHw {
    uint32_t rscId = 0x00030000u;
    uint32_t irqEn = 0x1fu;
    uint32_t irqSt = 0u;
    uint32_t status[5] = { 1u, 1u, 1u, 1u, 1u };
    uint32_t ctrl[5] = { 0u, 0u, 0u, 0u, 0u };
    uint32_t cmdEn[5] = { 0u, 0u, 0u, 0u, 0u };
    uint32_t waitCmpl[5] = { 0u, 0u, 0u, 0u, 0u };
    uint32_t cmdMsg[5][16] = {};
    uint32_t cmdAddr[5][16] = {};
    uint32_t cmdData[5][16] = {};
    uint32_t cmdStat[5][16] = {};
    uint32_t triggerCount = 0u;
    uint32_t lastTriggeredTcs = 0xffffffffu;
    uint32_t trigCmdEnLog[16] = {};
    uint32_t trigAddrLog[16] = {};
    uint32_t trigDataLog[16] = {};
    uint32_t failTriggerOnCall = 0u;
    bool injectPeerIrqBitOnTrigger = false;
    bool saw20usPostTriggerDelay = false;
    bool sawStatusPollBefore20us = false;
    bool triggeredThisCall = false;
    uint32_t postTriggerDelayUs = 0u;
    uint32_t pollsAfterTrigger = 0u;

    static uint32_t rd32(void *raw, uint32_t off) {
        auto *h = static_cast<MockIpc2RpmhHw *>(raw);
        if (off == 0x000u) return h->rscId;
        if (off == TB376FC_IPC2_RPMH_IRQ_EN_OFF) return h->irqEn;
        if (off == TB376FC_IPC2_RPMH_IRQ_STAT_OFF) return h->irqSt;
        if (off >= TB376FC_IPC2_RPMH_TCS_OFFSET) {
            const uint32_t rel = off - TB376FC_IPC2_RPMH_TCS_OFFSET;
            const uint32_t t = rel / TB376FC_IPC2_RPMH_TCS_DISTANCE;
            const uint32_t r = rel % TB376FC_IPC2_RPMH_TCS_DISTANCE;
            if (t < 5u) {
                if (r == 0x20u) return h->waitCmpl[t];
                if (r == 0x24u) return h->ctrl[t];
                if (r == 0x28u) {
                    if (h->triggeredThisCall && t == h->lastTriggeredTcs) {
                        if (h->postTriggerDelayUs < 20u) {
                            h->sawStatusPollBefore20us = true;
                        }
                        h->pollsAfterTrigger += 1u;
                        if (h->failTriggerOnCall != 0u && h->triggerCount == h->failTriggerOnCall) {
                            return 0u; /* force timeout on target step */
                        }
                        if (h->pollsAfterTrigger >= 2u) {
                            h->status[t] = 1u;
                            h->irqSt |= (1u << t);
                            for (uint32_t c = 0u; c < 16u; ++c) {
                                if ((h->cmdEn[t] & (1u << c)) != 0u) {
                                    /* Match real SM8735P RSC v3.0 silicon: COMPL is ONLY set for
                                     * wait-flagged (MSG_RESP_REQ=1) commands; fire-and-forget stays ISSUED only. */
                                    h->cmdStat[t][c] = TB376FC_IPC2_RPMH_CMD_STAT_ISSUED |
                                        (((h->waitCmpl[t] & (1u << c)) != 0u) ? TB376FC_IPC2_RPMH_CMD_STAT_COMPL : 0u);
                                }
                            }
                        }
                    }
                    return h->status[t];
                }
                if (r == 0x2cu) return h->cmdEn[t];
                if (r >= 0x34u) {
                    const uint32_t c = (r - 0x34u) / 0x18u;
                    const uint32_t f = (r - 0x34u) % 0x18u;
                    if (c < 16u) {
                        if (f == 0x0u) return h->cmdMsg[t][c];
                        if (f == 0x4u) return h->cmdAddr[t][c];
                        if (f == 0x8u) return h->cmdData[t][c];
                        if (f == 0xcu) return h->cmdStat[t][c];
                    }
                }
            }
        }
        return 0u;
    }

    static void wr32(void *raw, uint32_t off, uint32_t val) {
        auto *h = static_cast<MockIpc2RpmhHw *>(raw);
        if (off == TB376FC_IPC2_RPMH_IRQ_EN_OFF) {
            h->irqEn = val;
            return;
        }
        if (off == TB376FC_IPC2_RPMH_IRQ_CLR_OFF) {
            h->irqSt &= ~val;
            return;
        }
        if (off >= TB376FC_IPC2_RPMH_TCS_OFFSET) {
            const uint32_t rel = off - TB376FC_IPC2_RPMH_TCS_OFFSET;
            const uint32_t t = rel / TB376FC_IPC2_RPMH_TCS_DISTANCE;
            const uint32_t r = rel % TB376FC_IPC2_RPMH_TCS_DISTANCE;
            if (t < 5u) {
                if (r == 0x20u) { h->waitCmpl[t] = val; return; }
                if (r == 0x24u) {
                    const uint32_t prev = h->ctrl[t];
                    h->ctrl[t] = val;
                    if ((prev & TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER) == 0u &&
                        (val & TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER) != 0u) {
                        const uint32_t idx = h->triggerCount;
                        h->triggerCount += 1u;
                        h->lastTriggeredTcs = t;
                        h->triggeredThisCall = true;
                        h->postTriggerDelayUs = 0u;
                        h->pollsAfterTrigger = 0u;
                        h->status[t] = 0u;
                        for (uint32_t c = 0u; c < 16u; ++c) {
                            if ((h->cmdEn[t] & (1u << c)) != 0u) {
                                h->cmdStat[t][c] = TB376FC_IPC2_RPMH_CMD_STAT_ISSUED;
                            }
                        }
                        if (idx < 16u) {
                            h->trigCmdEnLog[idx] = h->cmdEn[t];
                            h->trigAddrLog[idx] = h->cmdAddr[t][0];
                            h->trigDataLog[idx] = h->cmdData[t][0];
                        }
                        if (h->injectPeerIrqBitOnTrigger) {
                            /* Simulate another voter toggling bit 0 concurrently in 0x0d00 */
                            h->irqEn |= (1u << 0);
                        }
                    }
                    return;
                }
                if (r == 0x2cu) { h->cmdEn[t] = val; return; }
                if (r >= 0x34u) {
                    const uint32_t c = (r - 0x34u) / 0x18u;
                    const uint32_t f = (r - 0x34u) % 0x18u;
                    if (c < 16u) {
                        if (f == 0x0u) h->cmdMsg[t][c] = val;
                        else if (f == 0x4u) h->cmdAddr[t][c] = val;
                        else if (f == 0x8u) h->cmdData[t][c] = val;
                    }
                }
            }
        }
    }

    static void udelay(void *raw, uint32_t us) {
        auto *h = static_cast<MockIpc2RpmhHw *>(raw);
        if (h->triggeredThisCall) {
            h->postTriggerDelayUs += us;
            if (h->postTriggerDelayUs >= 20u) {
                h->saw20usPostTriggerDelay = true;
            }
        }
    }
};

static void testRpmhDrv2OryonActiveTcsHardening() {
    MockIpc2RpmhHw hw{};
    /* Slot 3 has stale bootloader TRIGGER=1, slot 4 is clean; bit 0 initially clear in irqEn */
    hw.ctrl[3] = TB376FC_IPC2_RPMH_TCS_CTRL_SYNC | TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER;
    hw.irqEn = (1u << 4) | (1u << 3);
    hw.injectPeerIrqBitOnTrigger = true;

    const Tb376fcIpc2RpmhIoOps io = { &hw, MockIpc2RpmhHw::rd32, MockIpc2RpmhHw::wr32, MockIpc2RpmhHw::udelay };
    const uint32_t candTcs[4] = { 3u, 4u, 0u, 1u };
    const Tb376fcIpc2RpmhCmd cmds[2] = {
        { 0x00030000u, 9u, true },
        { 0x00030010u, 9u, true }
    };
    uint32_t chosen = 0xffffffffu;
    CHECK(tb376fc_ipc2_rpmh_send_active_tcs(&io, candTcs, 4u, cmds, 2u, 200u, &chosen));
    CHECK(chosen == 4u);
    CHECK(hw.saw20usPostTriggerDelay);
    CHECK(!hw.sawStatusPollBefore20us);
    CHECK((hw.ctrl[4] & (TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER | TB376FC_IPC2_RPMH_TCS_CTRL_SYNC)) == 0u);
    CHECK(hw.cmdEn[4] == 0u && hw.waitCmpl[4] == 0u);
    /* Masked RMW preserved peer bit 0 AND restored slot 4 bit! */
    CHECK(hw.irqEn == ((1u << 4) | (1u << 3) | (1u << 0)));

    /* Second pass: ALL slots stuck with stale bootloader TRIGGER=1 -> reclaim slot 3 cleanly */
    MockIpc2RpmhHw hwStale{};
    for (uint32_t t = 0u; t < 5u; ++t) {
        hwStale.ctrl[t] = TB376FC_IPC2_RPMH_TCS_CTRL_SYNC | TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER;
    }
    const Tb376fcIpc2RpmhIoOps ioStale = { &hwStale, MockIpc2RpmhHw::rd32, MockIpc2RpmhHw::wr32, MockIpc2RpmhHw::udelay };
    chosen = 0xffffffffu;
    CHECK(tb376fc_ipc2_rpmh_send_active_tcs(&ioStale, candTcs, 4u, cmds, 2u, 200u, &chosen));
    CHECK(chosen == 3u);
    CHECK((hwStale.ctrl[3] & (TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER | TB376FC_IPC2_RPMH_TCS_CTRL_SYNC)) == 0u);
    CHECK(hwStale.cmdEn[3] == 0u && hwStale.waitCmpl[3] == 0u);

    /* Third pass (Audio BCM / Wi-Fi VRM regression): mixed wait=false + wait=true batch MUST
     * succeed when fire-and-forget slots remain ISSUED (COMPL=0) as on real SM8735P RSC v3.0! */
    MockIpc2RpmhHw hwMixed{};
    const Tb376fcIpc2RpmhIoOps ioMixed = {
        &hwMixed, MockIpc2RpmhHw::rd32, MockIpc2RpmhHw::wr32, MockIpc2RpmhHw::udelay
    };
    const Tb376fcIpc2RpmhCmd bcmCmds[4] = {
        { 0x00050020u, 0x60004001u, false },
        { 0x00050010u, 0x62204aafu, false },
        { 0x00050004u, 0x60270005u, false },
        { 0x00050000u, 0x60270005u, true  }
    };
    chosen = 0xffffffffu;
    CHECK(tb376fc_ipc2_rpmh_send_active_tcs(&ioMixed, candTcs, 4u, bcmCmds, 4u, 200u, &chosen));
    CHECK(chosen == 3u);
    CHECK(hwMixed.cmdStat[3][0] == TB376FC_IPC2_RPMH_CMD_STAT_ISSUED);
    CHECK(hwMixed.cmdStat[3][1] == TB376FC_IPC2_RPMH_CMD_STAT_ISSUED);
    CHECK(hwMixed.cmdStat[3][2] == TB376FC_IPC2_RPMH_CMD_STAT_ISSUED);
    CHECK(hwMixed.cmdStat[3][3] == (TB376FC_IPC2_RPMH_CMD_STAT_ISSUED | TB376FC_IPC2_RPMH_CMD_STAT_COMPL));
    CHECK((hwMixed.ctrl[3] & (TB376FC_IPC2_RPMH_TCS_CTRL_TRIGGER | TB376FC_IPC2_RPMH_TCS_CTRL_SYNC)) == 0u);
    CHECK(hwMixed.cmdEn[3] == 0u && hwMixed.waitCmpl[3] == 0u);

    /* Fourth pass: all-fire-and-forget batch (wait_expected==0) still waits for IRQ_STATUS
     * completion and completes cleanly with full teardown. */
    MockIpc2RpmhHw hwFire{};
    const Tb376fcIpc2RpmhIoOps ioFire = {
        &hwFire, MockIpc2RpmhHw::rd32, MockIpc2RpmhHw::wr32, MockIpc2RpmhHw::udelay
    };
    const Tb376fcIpc2RpmhCmd fireCmds[2] = {
        { 0x00050010u, 0x62204aafu, false },
        { 0x00050030u, 0x20000001u, false }
    };
    chosen = 0xffffffffu;
    CHECK(tb376fc_ipc2_rpmh_send_active_tcs(&ioFire, candTcs, 4u, fireCmds, 2u, 200u, &chosen));
    CHECK(chosen == 3u);
    CHECK(hwFire.pollsAfterTrigger >= 2u);
    CHECK(hwFire.cmdStat[3][0] == TB376FC_IPC2_RPMH_CMD_STAT_ISSUED);
    CHECK(hwFire.cmdStat[3][1] == TB376FC_IPC2_RPMH_CMD_STAT_ISSUED);
    CHECK(hwFire.cmdEn[3] == 0u && hwFire.waitCmpl[3] == 0u);
}

static void testRpmhDrv2VrmSingleCmdVoltModeEnable() {
    MockIpc2RpmhHw hw{};
    const Tb376fcIpc2RpmhIoOps io = { &hw, MockIpc2RpmhHw::rd32, MockIpc2RpmhHw::wr32, MockIpc2RpmhHw::udelay };
    const uint32_t candTcs[4] = { 4u, 3u, 1u, 0u };

    const int rc = tb376fc_ipc2_rpmh_vote_vrm_rail(&io, candTcs, 4u, 0x00040f00u, 1200u, 4u, true, 200u);
    CHECK(rc == 0);
    /* Must emit 3 separate 1-cmd Active TCS transactions in VOLT -> MODE -> ENABLE order! */
    CHECK(hw.triggerCount == 3u);
    CHECK(hw.trigCmdEnLog[0] == 0x1u && hw.trigAddrLog[0] == 0x00040f00u && hw.trigDataLog[0] == 1200u);
    CHECK(hw.trigCmdEnLog[1] == 0x1u && hw.trigAddrLog[1] == 0x00040f08u && hw.trigDataLog[1] == 4u);
    CHECK(hw.trigCmdEnLog[2] == 0x1u && hw.trigAddrLog[2] == 0x00040f04u && hw.trigDataLog[2] == 1u);
    CHECK(!hw.sawStatusPollBefore20us);

    /* Mid-sequence MODE timeout returns -8 cleanly without issuing ENABLE */
    MockIpc2RpmhHw hwFail{};
    hwFail.failTriggerOnCall = 2u;
    const Tb376fcIpc2RpmhIoOps ioFail = { &hwFail, MockIpc2RpmhHw::rd32, MockIpc2RpmhHw::wr32, MockIpc2RpmhHw::udelay };
    const int rcFail = tb376fc_ipc2_rpmh_vote_vrm_rail(&ioFail, candTcs, 4u, 0x00041b00u, 1800u, 4u, true, 40u);
    CHECK(rcFail == -8);
    CHECK(hwFail.triggerCount == 2u);
    CHECK(hwFail.irqEn == 0x1fu);
}

struct MockProgramSmmuHw {
    struct Event {
        bool isDsb;
        uint64_t pa;
        uint32_t val;
    };
    bool useExids = true;
    uint32_t smr[128] = {};
    uint32_t s2cr[128] = {};
    uint32_t cbar[TB376FC_IPC2_SMMU_MAX_CB] = {};
    uint32_t cba2r[TB376FC_IPC2_SMMU_MAX_CB] = {};
    uint32_t sctlr[TB376FC_IPC2_SMMU_MAX_CB] = {};
    bool sawStaleActiveWindow = false;
    uint32_t staleSid = 0x1234u;
    uint32_t staleBank = 2u;
    std::vector<Event> log;

    static int rd32(void *raw, uint64_t pa, uint32_t *outVal) {
        auto *h = static_cast<MockProgramSmmuHw *>(raw);
        if (pa < TB376FC_IPC2_SMMU_APPS_BASE ||
            pa >= TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_APPS_SIZE) {
            return -1;
        }
        const uint64_t off = pa - TB376FC_IPC2_SMMU_APPS_BASE;
        if (off == TB376FC_IPC2_SMMU_GR0_SCR0) {
            *outVal = h->useExids ? (1u << 3) : 0u;
            return 0;
        }
        if (off == TB376FC_IPC2_SMMU_GR0_IDR0) {
            *outVal = (1u << 30) | (1u << 27) | (h->useExids ? (1u << 8) : 0u) | 64u;
            return 0;
        }
        if (off == TB376FC_IPC2_SMMU_GR0_IDR1) {
            /* num_pages = 32 (log2=5 -> 5<<28), page_size = 4K (bit 31 = 0), num_cb = 83 */
            *outVal = (5u << 28) | TB376FC_IPC2_SMMU_MAX_CB;
            return 0;
        }
        if (off == TB376FC_IPC2_SMMU_GR0_IDR2) {
            /* IAS=36b (1), OAS=36b (1<<4) */
            *outVal = 1u | (1u << 4);
            return 0;
        }
        if (off == TB376FC_IPC2_SMMU_GR0_SGFSR) {
            *outVal = 0u;
            return 0;
        }
        if (off >= TB376FC_IPC2_SMMU_GR0_SMR_BASE && off < TB376FC_IPC2_SMMU_GR0_SMR_BASE + 512u) {
            *outVal = h->smr[(off - TB376FC_IPC2_SMMU_GR0_SMR_BASE) / 4u];
            return 0;
        }
        if (off >= TB376FC_IPC2_SMMU_GR0_S2CR_BASE && off < TB376FC_IPC2_SMMU_GR0_S2CR_BASE + 512u) {
            *outVal = h->s2cr[(off - TB376FC_IPC2_SMMU_GR0_S2CR_BASE) / 4u];
            return 0;
        }
        if (off >= 4096u && off < 4096u + 4u * TB376FC_IPC2_SMMU_MAX_CB) {
            *outVal = h->cbar[(off - 4096u) / 4u];
            return 0;
        }
        if (off >= 4096u + 0x800u && off < 4096u + 0x800u + 4u * TB376FC_IPC2_SMMU_MAX_CB) {
            *outVal = h->cba2r[(off - 4096u - 0x800u) / 4u];
            return 0;
        }
        *outVal = 0u;
        return 0;
    }

    static int wr32(void *raw, uint64_t pa, uint32_t val) {
        auto *h = static_cast<MockProgramSmmuHw *>(raw);
        h->log.push_back({ false, pa, val });
        const uint64_t off = pa - TB376FC_IPC2_SMMU_APPS_BASE;
        if (off >= TB376FC_IPC2_SMMU_GR0_SMR_BASE && off < TB376FC_IPC2_SMMU_GR0_SMR_BASE + 512u) {
            const uint32_t slot = static_cast<uint32_t>((off - TB376FC_IPC2_SMMU_GR0_SMR_BASE) / 4u);
            h->smr[slot] = val;
            if (!h->useExids && (val & (1u << 31)) != 0u && (h->s2cr[slot] & 0xffu) == h->staleBank) {
                h->sawStaleActiveWindow = true;
            }
        } else if (off >= TB376FC_IPC2_SMMU_GR0_S2CR_BASE && off < TB376FC_IPC2_SMMU_GR0_S2CR_BASE + 512u) {
            const uint32_t slot = static_cast<uint32_t>((off - TB376FC_IPC2_SMMU_GR0_S2CR_BASE) / 4u);
            h->s2cr[slot] = val;
            if (h->useExids && (val & (1u << 10)) != 0u && (h->smr[slot] & 0xffffu) == h->staleSid) {
                h->sawStaleActiveWindow = true;
            }
            if (!h->useExids && (h->smr[slot] & (1u << 31)) != 0u) {
                h->sawStaleActiveWindow = true;
            }
        }
        return 0;
    }

    static void dsb(void *raw) {
        auto *h = static_cast<MockProgramSmmuHw *>(raw);
        h->log.push_back({ true, 0ull, 0u });
    }
};

static void testSmmuProgramBankExidsAndLegacySmrWriteOrder() {
    /* Case 1: EXIDS=1 -> S2CR(EXIDVALID=0) -> DSB -> SMR -> DSB -> S2CR(EXIDVALID=1) -> DSB */
    {
        alignas(4096) uint8_t pool[4u * 4096u] = {};
        Tb376fcIpc2SmmuDomain dom{};
        CHECK(initTestDomain(&dom, pool, sizeof(pool)) == TB376FC_IPC2_OK);

        MockProgramSmmuHw hw{};
        hw.useExids = true;
        hw.smr[10] = hw.staleSid;
        hw.s2cr[10] = (1u << 10) | hw.staleBank;
        hw.smr[11] = hw.staleSid;
        hw.s2cr[11] = (1u << 10) | hw.staleBank;

        Tb376fcIpc2MmioOps ops{};
        ops.ctx = &hw;
        ops.read32 = MockProgramSmmuHw::rd32;
        ops.write32 = MockProgramSmmuHw::wr32;
        ops.dsb = MockProgramSmmuHw::dsb;
        ops.udelay = mockUdelay;

        CHECK(tb376fc_ipc2_smmu_program_bank(&ops, &dom) == TB376FC_IPC2_OK);
        CHECK(dom.hw_programmed);
        CHECK(!hw.sawStaleActiveWindow);

        for (uint32_t slot : { 10u, 11u }) {
            const uint64_t s2crPa = TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_S2CR_BASE + 4ull * slot;
            const uint64_t smrPa = TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_SMR_BASE + 4ull * slot;
            size_t firstS2cr = hw.log.size();
            for (size_t i = 0u; i < hw.log.size(); ++i) {
                if (!hw.log[i].isDsb && hw.log[i].pa == s2crPa) {
                    firstS2cr = i;
                    break;
                }
            }
            CHECK(firstS2cr + 5u < hw.log.size());
            CHECK(hw.log[firstS2cr + 0u].pa == s2crPa && (hw.log[firstS2cr + 0u].val & (1u << 10)) == 0u);
            CHECK(hw.log[firstS2cr + 1u].isDsb);
            CHECK(hw.log[firstS2cr + 2u].pa == smrPa);
            CHECK(hw.log[firstS2cr + 3u].isDsb);
            CHECK(hw.log[firstS2cr + 4u].pa == s2crPa && (hw.log[firstS2cr + 4u].val & (1u << 10)) != 0u);
            CHECK(hw.log[firstS2cr + 5u].isDsb);
        }
    }

    /* Case 2: EXIDS=0 -> SMR(VALID=0) -> DSB -> S2CR -> DSB -> SMR(VALID=1) -> DSB */
    {
        alignas(4096) uint8_t pool[4u * 4096u] = {};
        Tb376fcIpc2SmmuDomain dom{};
        CHECK(initTestDomain(&dom, pool, sizeof(pool)) == TB376FC_IPC2_OK);

        MockProgramSmmuHw hw{};
        hw.useExids = false;
        hw.smr[10] = (1u << 31) | hw.staleSid;
        hw.s2cr[10] = hw.staleBank;
        hw.smr[11] = (1u << 31) | hw.staleSid;
        hw.s2cr[11] = hw.staleBank;

        Tb376fcIpc2MmioOps ops{};
        ops.ctx = &hw;
        ops.read32 = MockProgramSmmuHw::rd32;
        ops.write32 = MockProgramSmmuHw::wr32;
        ops.dsb = MockProgramSmmuHw::dsb;
        ops.udelay = mockUdelay;

        CHECK(tb376fc_ipc2_smmu_program_bank(&ops, &dom) == TB376FC_IPC2_OK);
        CHECK(dom.hw_programmed);
        CHECK(!hw.sawStaleActiveWindow);

        for (uint32_t slot : { 10u, 11u }) {
            const uint64_t s2crPa = TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_S2CR_BASE + 4ull * slot;
            const uint64_t smrPa = TB376FC_IPC2_SMMU_APPS_BASE + TB376FC_IPC2_SMMU_GR0_SMR_BASE + 4ull * slot;
            size_t firstSmr = hw.log.size();
            for (size_t i = 0u; i < hw.log.size(); ++i) {
                if (!hw.log[i].isDsb && hw.log[i].pa == smrPa) {
                    firstSmr = i;
                    break;
                }
            }
            CHECK(firstSmr + 5u < hw.log.size());
            CHECK(hw.log[firstSmr + 0u].pa == smrPa && hw.log[firstSmr + 0u].val == 0u);
            CHECK(hw.log[firstSmr + 1u].isDsb);
            CHECK(hw.log[firstSmr + 2u].pa == s2crPa && (hw.log[firstSmr + 2u].val & 0xffu) == dom.bank);
            CHECK(hw.log[firstSmr + 3u].isDsb);
            CHECK(hw.log[firstSmr + 4u].pa == smrPa && (hw.log[firstSmr + 4u].val & (1u << 31)) != 0u);
            CHECK(hw.log[firstSmr + 5u].isDsb);
        }
    }
}

struct MockIpccHw {
    Tb376fcIpc2IpccDispatcher *disp = nullptr;
    Tb376fcIpc2MmioOps *ops = nullptr;
    uint32_t pendingRecvId = TB376FC_IPC2_IPCC_RECV_NONE;
    bool fireImmediateIrqOnEnable = false;
    bool failEnableWrite = false;
    uint32_t immediateDispatched = 0u;

    static int rd32(void *raw, uint64_t pa, uint32_t *outVal) {
        auto *h = static_cast<MockIpccHw *>(raw);
        if (pa == TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_RECV_ID) {
            *outVal = h->pendingRecvId;
            return 0;
        }
        *outVal = 0u;
        return 0;
    }

    static int wr32(void *raw, uint64_t pa, uint32_t val) {
        auto *h = static_cast<MockIpccHw *>(raw);
        if (pa == TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_RECV_SIG_CLR) {
            if (h->pendingRecvId == val) {
                h->pendingRecvId = TB376FC_IPC2_IPCC_RECV_NONE;
            }
            return 0;
        }
        if (pa == TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_RECV_SIG_EN) {
            if (h->failEnableWrite) {
                return -1;
            }
            if (h->fireImmediateIrqOnEnable && h->disp && h->ops) {
                h->pendingRecvId = val;
                (void)tb376fc_ipc2_ipcc_dispatch_rx(h->disp, h->ops, 4u, &h->immediateDispatched);
            }
            return 0;
        }
        return 0;
    }
};

struct IpccHandlerRecord {
    uint32_t tag = 0u;
    uint32_t calls = 0u;
    uint16_t lastCid = 0u;
    uint16_t lastSid = 0u;
};

static void recordIpccHandlerA(void *ctx, uint16_t cid, uint16_t sid) {
    auto *rec = static_cast<IpccHandlerRecord *>(ctx);
    rec->calls += 1u;
    rec->lastCid = cid;
    rec->lastSid = sid;
}

static void recordIpccHandlerB(void *ctx, uint16_t cid, uint16_t sid) {
    auto *rec = static_cast<IpccHandlerRecord *>(ctx);
    rec->calls += 10u;
    rec->lastCid = cid;
    rec->lastSid = sid;
}

static void testIpccRegisterRoutePublishesBeforeUnmaskAndRollsBack() {
    Tb376fcIpc2IpccDispatcher disp{};
    tb376fc_ipc2_ipcc_dispatcher_init(&disp);

    MockIpccHw hw{};
    Tb376fcIpc2MmioOps ops{};
    ops.ctx = &hw;
    ops.read32 = MockIpccHw::rd32;
    ops.write32 = MockIpccHw::wr32;
    ops.dsb = mockDsb;
    hw.disp = &disp;
    hw.ops = &ops;
    hw.fireImmediateIrqOnEnable = true;

    /* Immediate IRQ during RECV_SIG_EN must hit the already-published route cleanly. */
    IpccHandlerRecord recA{ 0x1111u, 0u, 0u, 0u };
    CHECK(tb376fc_ipc2_ipcc_register_route(
              &disp, &ops, TB376FC_IPC2_IPCC_CLIENT_ADSP, TB376FC_IPC2_IPCC_SIG_GLINK,
              recordIpccHandlerA, &recA) == TB376FC_IPC2_OK);
    CHECK(hw.immediateDispatched == 1u);
    CHECK(disp.handled_irqs == 1u);
    CHECK(disp.unhandled_irqs == 0u);
    CHECK(recA.calls == 1u);
    CHECK(recA.lastCid == TB376FC_IPC2_IPCC_CLIENT_ADSP);
    CHECK(recA.lastSid == TB376FC_IPC2_IPCC_SIG_GLINK);

    /* Fresh route registration failure must roll back active/handler/user_ctx completely. */
    hw.fireImmediateIrqOnEnable = false;
    hw.failEnableWrite = true;
    IpccHandlerRecord recB{ 0x2222u, 0u, 0u, 0u };
    CHECK(tb376fc_ipc2_ipcc_register_route(
              &disp, &ops, TB376FC_IPC2_IPCC_CLIENT_WPSS, TB376FC_IPC2_IPCC_SIG_GLINK,
              recordIpccHandlerB, &recB) == TB376FC_IPC2_ERR_MMIO);
    CHECK(!disp.routes[1].active);
    CHECK(disp.routes[1].handler == nullptr);
    CHECK(disp.routes[1].user_ctx == nullptr);

    /* Updating an existing route must restore the previous handler/ctx if unmask fails. */
    CHECK(tb376fc_ipc2_ipcc_register_route(
              &disp, &ops, TB376FC_IPC2_IPCC_CLIENT_ADSP, TB376FC_IPC2_IPCC_SIG_GLINK,
              recordIpccHandlerB, &recB) == TB376FC_IPC2_ERR_MMIO);
    CHECK(disp.routes[0].active);
    CHECK(disp.routes[0].handler == recordIpccHandlerA);
    CHECK(disp.routes[0].user_ctx == &recA);
    CHECK(disp.routes[0].hit_count == 1u);
}

static void pushRawGlinkTxFrame(
    Tb376fcIpc2GlinkFifo *fifo,
    uint16_t cmd,
    uint16_t cid,
    uint32_t iid,
    uint32_t chunkSize,
    uint32_t leftSize,
    const uint8_t *payload) {
    const uint32_t wireLen = tb376fc_ipc2_glink_align8(16u + chunkSize);
    std::vector<uint8_t> pkt(wireLen, 0u);
    pkt[0] = static_cast<uint8_t>(cmd & 0xffu);
    pkt[1] = static_cast<uint8_t>((cmd >> 8) & 0xffu);
    pkt[2] = static_cast<uint8_t>(cid & 0xffu);
    pkt[3] = static_cast<uint8_t>((cid >> 8) & 0xffu);
    pkt[4] = static_cast<uint8_t>(iid & 0xffu);
    pkt[5] = static_cast<uint8_t>((iid >> 8) & 0xffu);
    pkt[6] = static_cast<uint8_t>((iid >> 16) & 0xffu);
    pkt[7] = static_cast<uint8_t>((iid >> 24) & 0xffu);
    pkt[8] = static_cast<uint8_t>(chunkSize & 0xffu);
    pkt[9] = static_cast<uint8_t>((chunkSize >> 8) & 0xffu);
    pkt[10] = static_cast<uint8_t>((chunkSize >> 16) & 0xffu);
    pkt[11] = static_cast<uint8_t>((chunkSize >> 24) & 0xffu);
    pkt[12] = static_cast<uint8_t>(leftSize & 0xffu);
    pkt[13] = static_cast<uint8_t>((leftSize >> 8) & 0xffu);
    pkt[14] = static_cast<uint8_t>((leftSize >> 16) & 0xffu);
    pkt[15] = static_cast<uint8_t>((leftSize >> 24) & 0xffu);
    if (payload && chunkSize > 0u) {
        std::memcpy(pkt.data() + 16u, payload, chunkSize);
    }
    (void)tb376fc_ipc2_glink_fifo_push(fifo, pkt.data(), wireLen);
}

static void testGlinkPollRxPopsMalformedAndRejectsUint32Wrap() {
    Tb376fcIpc2GlinkDesc desc{};
    alignas(8) uint8_t txBuf[8192] = {};
    alignas(8) uint8_t rxBuf[8192] = {};
    Tb376fcIpc2GlinkTransport xprt{};
    CHECK(tb376fc_ipc2_glink_init_rings(
              &xprt, &desc, txBuf, sizeof(txBuf), rxBuf, sizeof(rxBuf),
              nullptr, TB376FC_IPC2_SMEM_HOST_ADSP,
              TB376FC_IPC2_IPCC_CLIENT_ADSP, TB376FC_IPC2_IPCC_SIG_GLINK, false) == TB376FC_IPC2_OK);
    xprt.channels[0].allocated = true;
    xprt.channels[0].lcid = 1u;
    xprt.channels[0].rcid = 1u;
    std::memcpy(xprt.channels[0].name, "adsp_apps", 10u);

    /* Case A: Oversized multi-fragment TX_DATA (> 4096 B) must pop wireLen and not wedge follow-up packet. */
    std::vector<uint8_t> chunk512(512u, 0x5au);
    const uint8_t goodMsg[4] = { 'G', 'O', 'O', 'D' };
    pushRawGlinkTxFrame(&xprt.rx_fifo, TB376FC_IPC2_GLINK_CMD_TX_DATA, 1u, 10u, 512u, 4096u, chunk512.data());
    pushRawGlinkTxFrame(&xprt.rx_fifo, TB376FC_IPC2_GLINK_CMD_TX_DATA, 1u, 11u, 4u, 0u, goodMsg);

    uint8_t outBuf[64] = {};
    Tb376fcIpc2GlinkEvent ev{};
    CHECK(tb376fc_ipc2_glink_poll_rx(&xprt, outBuf, sizeof(outBuf), &ev) == TB376FC_IPC2_ERR_OVERFLOW);
    CHECK(!xprt.channels[0].reasm_active);
    CHECK(tb376fc_ipc2_glink_poll_rx(&xprt, outBuf, sizeof(outBuf), &ev) == TB376FC_IPC2_OK);
    CHECK(ev.message_complete && ev.message_size == 4u && ev.payload_copied == 4u);
    CHECK(std::memcmp(outBuf, goodMsg, 4u) == 0);

    /* Case B: uint32_t addition wrap in TX_DATA_CONT (256 + 0xffffff80 == 128 mod 2^32) must fail and pop. */
    std::vector<uint8_t> frag1(16u, 0x11u);
    std::vector<uint8_t> wrapFrag(256u, 0x22u);
    const uint8_t afterWrap[10] = { 'A', 'F', 'T', 'E', 'R', '_', 'W', 'R', 'A', 'P' };
    pushRawGlinkTxFrame(&xprt.rx_fifo, TB376FC_IPC2_GLINK_CMD_TX_DATA, 1u, 7u, 16u, 128u, frag1.data());
    pushRawGlinkTxFrame(&xprt.rx_fifo, TB376FC_IPC2_GLINK_CMD_TX_DATA_CONT, 1u, 7u, 256u, UINT32_C(0xffffff80), wrapFrag.data());
    pushRawGlinkTxFrame(&xprt.rx_fifo, TB376FC_IPC2_GLINK_CMD_TX_DATA, 1u, 8u, 10u, 0u, afterWrap);

    CHECK(tb376fc_ipc2_glink_poll_rx(&xprt, outBuf, sizeof(outBuf), &ev) == TB376FC_IPC2_OK);
    CHECK(xprt.channels[0].reasm_active && xprt.channels[0].reasm_expected_left == 128u);
    CHECK(tb376fc_ipc2_glink_poll_rx(&xprt, outBuf, sizeof(outBuf), &ev) == TB376FC_IPC2_ERR_FORMAT);
    CHECK(!xprt.channels[0].reasm_active);
    CHECK(xprt.channels[0].reasm_len == 0u && xprt.channels[0].reasm_expected_left == 0u);
    CHECK(tb376fc_ipc2_glink_poll_rx(&xprt, outBuf, sizeof(outBuf), &ev) == TB376FC_IPC2_OK);
    CHECK(ev.message_complete && ev.message_size == 10u && ev.payload_copied == 10u);
    CHECK(std::memcmp(outBuf, afterWrap, 10u) == 0);
    CHECK(tb376fc_ipc2_glink_fifo_avail_read(&xprt.rx_fifo) == 0u);
}

static void testAllocAndMapRollsBackOnTlbSyncFailure() {
    alignas(4096) uint8_t pool[8u * 4096u] = {};
    Tb376fcIpc2SmmuDomain dom{};
    CHECK(initTestDomain(&dom, pool, sizeof(pool)) == TB376FC_IPC2_OK);
    dom.hw_programmed = true;
    const uint64_t initialCursor = dom.alloc_cursor;

    MockSmmuHw hw{};
    hw.dom = &dom;
    hw.failSyncTimeout = true;
    const Tb376fcIpc2MmioOps ops = makeMockOps(&hw);

    uint64_t outIova = UINT64_C(0xdeadbeef);
    const int rc = tb376fc_ipc2_smmu_alloc_and_map(
        &dom, &ops, UINT64_C(0x900100000), 2u * 4096u, 4096u,
        TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, &outIova);
    CHECK(rc == TB376FC_IPC2_ERR_TIMEOUT);
    CHECK(outIova == 0ull);
    CHECK(dom.mapped_4k_pages == 0u);
    /* Fail-closed against walk-cache UAF: detached L2/L3 stay quarantined while tlb_sync fails. */
    CHECK(dom.active_table_pages == 3u);
    CHECK(dom.quarantined_pages == 2u);
    CHECK(dom.alloc_cursor == initialCursor);
    CHECK(hw.cacheCleanCalls >= 4u);

    Tb376fcIpc2SmmuWalkResult walk{};
    CHECK(tb376fc_ipc2_smmu_walk(&dom, TB376FC_IPC2_SMMU_WCN_IOVA_START, &walk) == TB376FC_IPC2_ERR_NOT_FOUND);

    /* Next alloc after hardware recovers succeeds, reuses IOVA, and drains quarantined pages on tlb_sync! */
    hw.failSyncTimeout = false;
    CHECK(tb376fc_ipc2_smmu_alloc_and_map(
              &dom, &ops, UINT64_C(0x900100000), 2u * 4096u, 4096u,
              TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, &outIova) == TB376FC_IPC2_OK);
    CHECK(outIova == TB376FC_IPC2_SMMU_WCN_IOVA_START);
    CHECK(dom.mapped_4k_pages == 2u);
    CHECK(dom.quarantined_pages == 0u);
    CHECK(dom.active_table_pages == 3u);

    /* Passing ops == nullptr on a live bank must NEVER bypass quarantine. */
    CHECK(tb376fc_ipc2_smmu_unmap_range(&dom, nullptr, outIova, 2u * 4096u) == TB376FC_IPC2_OK);
    CHECK(dom.mapped_4k_pages == 0u);
    CHECK(dom.quarantined_pages == 2u);
    CHECK(dom.active_table_pages == 3u);
    CHECK(tb376fc_ipc2_smmu_tlb_sync(&ops, &dom) == TB376FC_IPC2_OK);
    CHECK(dom.quarantined_pages == 0u);
    CHECK(dom.active_table_pages == 1u);
}

static void putLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
}

static void putLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

static void buildSyntheticSmemV12(std::vector<uint8_t> *smem, uint32_t cacheline) {
    smem->assign(65536u, 0u);
    uint8_t *base = smem->data();
    const uint32_t partOff = 0x4000u;
    const uint32_t partSz = 0x4000u;

    /* $PRT header for APPS <-> ADSP */
    uint8_t *ph = base + partOff;
    putLe32(ph + 0u, TB376FC_IPC2_SMEM_PART_MAGIC);
    putLe16(ph + 4u, TB376FC_IPC2_SMEM_HOST_APPS);
    putLe16(ph + 6u, TB376FC_IPC2_SMEM_HOST_ADSP);
    putLe32(ph + 8u, partSz);
    putLe32(ph + 12u, 32u);
    putLe32(ph + 16u, partSz);

    /* $TOC in final 4 KiB page */
    uint8_t *pt = base + (smem->size() - 4096u);
    putLe32(pt + 0u, TB376FC_IPC2_SMEM_PTABLE_MAGIC);
    putLe32(pt + 4u, 1u);
    putLe32(pt + 8u, 1u);
    uint8_t *ent = pt + TB376FC_IPC2_SMEM_PTABLE_HDR_BYTES;
    putLe32(ent + 0u, partOff);
    putLe32(ent + 4u, partSz);
    putLe32(ent + 8u, 0u);
    putLe16(ent + 12u, TB376FC_IPC2_SMEM_HOST_APPS);
    putLe16(ent + 14u, TB376FC_IPC2_SMEM_HOST_ADSP);
    putLe32(ent + 16u, cacheline);
}

static void testSmemRejectsNonPowerOfTwoCacheline() {
    std::vector<uint8_t> smem;
    for (uint32_t badCl : { 24u, 48u, 100u, 8192u, UINT32_C(0xffffffff) }) {
        buildSyntheticSmemV12(&smem, badCl);
        Tb376fcIpc2SmemPart part{};
        CHECK(tb376fc_ipc2_smem_find_partition(
                  smem.data(), smem.size(), TB376FC_IPC2_SMEM_HOST_APPS, TB376FC_IPC2_SMEM_HOST_ADSP,
                  &part) == TB376FC_IPC2_ERR_FORMAT);
        Tb376fcIpc2SmemSlice slice{};
        CHECK(tb376fc_ipc2_smem_alloc_item(
                  smem.data(), smem.size(), nullptr, TB376FC_IPC2_SMEM_HOST_ADSP,
                  TB376FC_IPC2_SMEM_ITEM_GLINK_DESC, 32u, true, &slice) == TB376FC_IPC2_ERR_NOT_FOUND);
    }

    for (uint32_t goodCl : { 0u, 64u, 128u }) {
        buildSyntheticSmemV12(&smem, goodCl);
        Tb376fcIpc2SmemPart part{};
        CHECK(tb376fc_ipc2_smem_find_partition(
                  smem.data(), smem.size(), TB376FC_IPC2_SMEM_HOST_APPS, TB376FC_IPC2_SMEM_HOST_ADSP,
                  &part) == TB376FC_IPC2_OK);
        CHECK(part.valid && part.cacheline == goodCl);

        Tb376fcIpc2SmemSlice slice{};
        CHECK(tb376fc_ipc2_smem_alloc_item(
                  smem.data(), smem.size(), nullptr, TB376FC_IPC2_SMEM_HOST_ADSP,
                  TB376FC_IPC2_SMEM_ITEM_GLINK_DESC, 32u, true, &slice) == TB376FC_IPC2_OK);
        CHECK(slice.cached && slice.size == 32u && slice.virt != nullptr);
        const uint32_t expectedAlign = (goodCl <= 16u) ? 16u : goodCl;
        CHECK((slice.offset_in_smem % expectedAlign) == 0u);

        Tb376fcIpc2SmemSlice found{};
        CHECK(tb376fc_ipc2_smem_get_item(
                  smem.data(), smem.size(), TB376FC_IPC2_SMEM_HOST_ADSP,
                  TB376FC_IPC2_SMEM_ITEM_GLINK_DESC, &found) == TB376FC_IPC2_OK);
        CHECK(found.offset_in_smem == slice.offset_in_smem && found.size == 32u && found.cached);
    }
}

static void testSmmuBottomUpCleanOrderAndProgramBankSafety() {
    /* Part A: Live alloc_and_map cleans child PT pages bottom-up (L3 -> dsb -> L2 -> dsb -> L1)
     * BEFORE parent table descriptors are ever linked. */
    struct CleanOrderCtx {
        Tb376fcIpc2SmmuDomain *dom = nullptr;
        uint32_t l1Idx = 0u;
        uint32_t l2Idx = 0u;
        std::vector<uint32_t> cleanedPageIdx;
        bool sawParentLinkedEarly = false;

        static int rd32(void *, uint64_t, uint32_t *out) { *out = 0u; return 0; }
        static int wr32(void *, uint64_t, uint32_t) { return 0; }
        static void dsb(void *) {}
        static void udelay(void *, uint32_t) {}
        static void clean(void *raw, void * /*va*/, uint64_t pa, size_t bytes) {
            auto *c = static_cast<CleanOrderCtx *>(raw);
            if (bytes != TB376FC_IPC2_SMMU_PAGE_SIZE || pa < c->dom->pool_phys) {
                return;
            }
            const uint32_t idx = static_cast<uint32_t>((pa - c->dom->pool_phys) / TB376FC_IPC2_SMMU_PAGE_SIZE);
            c->cleanedPageIdx.push_back(idx);
            const auto *l1 = reinterpret_cast<const uint64_t *>(c->dom->pool_virt);
            /* Page 2 = L3, Page 1 = L2, Page 0 = L1. */
            if (idx == 2u) {
                const auto *l2 = reinterpret_cast<const uint64_t *>(
                    static_cast<const uint8_t *>(c->dom->pool_virt) + 4096u);
                if (l2[c->l2Idx] != 0ull || l1[c->l1Idx] != 0ull) {
                    c->sawParentLinkedEarly = true;
                }
            } else if (idx == 1u) {
                if (l1[c->l1Idx] != 0ull) {
                    c->sawParentLinkedEarly = true;
                }
            }
        }
    };

    alignas(4096) uint8_t pool[8u * 4096u] = {};
    Tb376fcIpc2SmmuDomain dom{};
    CHECK(initTestDomain(&dom, pool, sizeof(pool)) == TB376FC_IPC2_OK);
    dom.hw_programmed = true;

    CleanOrderCtx order{};
    order.dom = &dom;
    order.l1Idx = static_cast<uint32_t>((TB376FC_IPC2_SMMU_WCN_IOVA_START >> 30) & 0x3ull);
    order.l2Idx = static_cast<uint32_t>((TB376FC_IPC2_SMMU_WCN_IOVA_START >> 21) & 0x1ffull);
    Tb376fcIpc2MmioOps ops{};
    ops.ctx = &order;
    ops.read32 = CleanOrderCtx::rd32;
    ops.write32 = CleanOrderCtx::wr32;
    ops.dsb = CleanOrderCtx::dsb;
    ops.udelay = CleanOrderCtx::udelay;
    ops.cache_clean = CleanOrderCtx::clean;

    uint64_t outIova = 0ull;
    CHECK(tb376fc_ipc2_smmu_alloc_and_map(
              &dom, &ops, UINT64_C(0x900100000), 4096u, 4096u,
              TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, &outIova) == TB376FC_IPC2_OK);
    CHECK(!order.sawParentLinkedEarly);
    CHECK(order.cleanedPageIdx.size() == 3u);
    CHECK(order.cleanedPageIdx[0] == 2u); /* L3 cleaned first */
    CHECK(order.cleanedPageIdx[1] == 1u); /* L2 cleaned second */
    CHECK(order.cleanedPageIdx[2] == 0u); /* L1 cleaned last */

    /* Part B: program_bank clears CB_SCTLR before mutating live CB regs and disables HW on post-program fault. */
    struct FaultProgramHw {
        MockProgramSmmuHw base{};
        uint32_t cbFsr = 0u;
        bool injectPostFault = false;
        bool sawMutateWhileEnabled = false;
        uint32_t cbSctlr = 1u; /* Start with bank live! */

        static int rd32(void *raw, uint64_t pa, uint32_t *outVal) {
            auto *h = static_cast<FaultProgramHw *>(raw);
            /* MockProgramSmmuHw IDR1 has NUMPAGENDXB=5 -> global_pages = 1<<(5+1) = 64 */
            const uint64_t cb = TB376FC_IPC2_SMMU_APPS_BASE + (64ull + TB376FC_IPC2_SMMU_BANK_PCIE_QTB) * 4096ull;
            if (pa == cb + TB376FC_IPC2_SMMU_CB_SCTLR) {
                *outVal = h->cbSctlr;
                return 0;
            }
            if (pa == cb + TB376FC_IPC2_SMMU_CB_FSR) {
                *outVal = h->cbFsr;
                return 0;
            }
            return MockProgramSmmuHw::rd32(&h->base, pa, outVal);
        }

        static int wr32(void *raw, uint64_t pa, uint32_t val) {
            auto *h = static_cast<FaultProgramHw *>(raw);
            const uint64_t gr1 = TB376FC_IPC2_SMMU_APPS_BASE + 4096ull;
            const uint64_t cb = TB376FC_IPC2_SMMU_APPS_BASE + (64ull + TB376FC_IPC2_SMMU_BANK_PCIE_QTB) * 4096ull;
            if (pa == cb + TB376FC_IPC2_SMMU_CB_SCTLR) {
                h->cbSctlr = val;
                if (h->injectPostFault && (val & 1u) != 0u) {
                    h->cbFsr = (1u << 1); /* TF fault bit */
                }
            } else if (pa == cb + TB376FC_IPC2_SMMU_CB_TTBR0_LO ||
                       pa == cb + TB376FC_IPC2_SMMU_CB_TTBR0_HI ||
                       pa == cb + TB376FC_IPC2_SMMU_CB_TCR ||
                       pa == gr1 + TB376FC_IPC2_SMMU_GR1_CBAR_OFF + 4ull * TB376FC_IPC2_SMMU_BANK_PCIE_QTB ||
                       pa == gr1 + TB376FC_IPC2_SMMU_GR1_CBA2R_OFF + 4ull * TB376FC_IPC2_SMMU_BANK_PCIE_QTB) {
                if ((h->cbSctlr & 1u) != 0u) {
                    h->sawMutateWhileEnabled = true;
                }
            }
            return MockProgramSmmuHw::wr32(&h->base, pa, val);
        }

        static void dsb(void *raw) { MockProgramSmmuHw::dsb(&static_cast<FaultProgramHw *>(raw)->base); }
    };

    alignas(4096) uint8_t pool2[4u * 4096u] = {};
    Tb376fcIpc2SmmuDomain dom2{};
    CHECK(initTestDomain(&dom2, pool2, sizeof(pool2)) == TB376FC_IPC2_OK);
    FaultProgramHw fhw{};
    fhw.base.useExids = true;
    fhw.injectPostFault = true;
    Tb376fcIpc2MmioOps fops{};
    fops.ctx = &fhw;
    fops.read32 = FaultProgramHw::rd32;
    fops.write32 = FaultProgramHw::wr32;
    fops.dsb = FaultProgramHw::dsb;
    fops.udelay = mockUdelay;

    CHECK(tb376fc_ipc2_smmu_program_bank(&fops, &dom2) == TB376FC_IPC2_ERR_SMMU_FAULT);
    CHECK(!fhw.sawMutateWhileEnabled);
    CHECK(!dom2.hw_programmed);
    CHECK(fhw.cbSctlr == 0u);
    CHECK((fhw.base.s2cr[10] & (1u << 10)) == 0u);
    CHECK((fhw.base.s2cr[11] & (1u << 10)) == 0u);
}

static void testGlinkSmemWarmInitPointerSync() {
    std::vector<uint8_t> smem;
    buildSyntheticSmemV12(&smem, 64u);

    /* Pre-allocate Item 478 (desc), Item 479 (TX FIFO), Item 480 (RX FIFO) in APPS<->ADSP partition. */
    Tb376fcIpc2SmemSlice descSl{}, txSl{}, rxSl{};
    CHECK(tb376fc_ipc2_smem_alloc_item(
              smem.data(), smem.size(), nullptr, TB376FC_IPC2_SMEM_HOST_ADSP,
              TB376FC_IPC2_SMEM_ITEM_GLINK_DESC, TB376FC_IPC2_GLINK_SMEM_DESC_BYTES, false, &descSl) == TB376FC_IPC2_OK);
    CHECK(tb376fc_ipc2_smem_alloc_item(
              smem.data(), smem.size(), nullptr, TB376FC_IPC2_SMEM_HOST_ADSP,
              TB376FC_IPC2_SMEM_ITEM_GLINK_FIFO_0, 1024u, false, &txSl) == TB376FC_IPC2_OK);
    CHECK(tb376fc_ipc2_smem_alloc_item(
              smem.data(), smem.size(), nullptr, TB376FC_IPC2_SMEM_HOST_ADSP,
              TB376FC_IPC2_SMEM_ITEM_GLINK_FIFO_1, 1024u, false, &rxSl) == TB376FC_IPC2_OK);

    /* Case 1: Warm reboot / SSR with tx_tail == 8 (previously left avail_write == 0!) and rx_head == 64. */
    auto *desc = static_cast<Tb376fcIpc2GlinkDesc *>(descSl.virt);
    desc->tx_tail = 8u;
    desc->tx_head = 0u;
    desc->rx_head = 64u;
    desc->rx_tail = 0u;

    Tb376fcIpc2GlinkTransport xprt{};
    CHECK(tb376fc_ipc2_glink_init_from_smem(
              &xprt, smem.data(), smem.size(), nullptr,
              TB376FC_IPC2_SMEM_HOST_ADSP, TB376FC_IPC2_IPCC_CLIENT_ADSP,
              TB376FC_IPC2_IPCC_SIG_GLINK, 1024u, false) == TB376FC_IPC2_OK);
    CHECK(desc->tx_head == 8u && desc->tx_tail == 8u);
    CHECK(desc->rx_tail == 64u && desc->rx_head == 64u);
    CHECK(tb376fc_ipc2_glink_fifo_avail_write(&xprt.tx_fifo) == 1024u - 8u);
    CHECK(tb376fc_ipc2_glink_fifo_avail_read(&xprt.rx_fifo) == 0u);
    CHECK(tb376fc_ipc2_glink_send_version(&xprt, 0u) == TB376FC_IPC2_OK);

    /* Case 2: Corrupt / OOB peer pointers reset cleanly to 0 so FIFOs stay valid. */
    desc->tx_tail = 99999u;
    desc->rx_head = 99999u;
    CHECK(tb376fc_ipc2_glink_init_from_smem(
              &xprt, smem.data(), smem.size(), nullptr,
              TB376FC_IPC2_SMEM_HOST_ADSP, TB376FC_IPC2_IPCC_CLIENT_ADSP,
              TB376FC_IPC2_IPCC_SIG_GLINK, 1024u, false) == TB376FC_IPC2_OK);
    CHECK(desc->tx_tail == 0u && desc->tx_head == 0u);
    CHECK(desc->rx_tail == 0u && desc->rx_head == 0u);
    CHECK(tb376fc_ipc2_glink_fifo_avail_write(&xprt.tx_fifo) == 1024u - 8u);
}

static void testRpmhActiveTcsRejectsUnexecutedCommands() {
    struct StuckRpmhHw {
        uint32_t irqEn = 0x1fu;
        uint32_t ctrl = 0u;
        uint32_t cmdEn = 0u;
        uint32_t waitCmpl = 0u;
        uint32_t cmdStatVal = 0u; /* 0 = never started (ISSUED=0, COMPL=0) */
        uint32_t irqSt = 0u;

        static uint32_t rd32(void *raw, uint32_t off) {
            auto *h = static_cast<StuckRpmhHw *>(raw);
            if (off == 0u) return 0x00030000u;
            if (off == TB376FC_IPC2_RPMH_IRQ_EN_OFF) return h->irqEn;
            if (off == TB376FC_IPC2_RPMH_IRQ_STAT_OFF) return h->irqSt;
            if (off >= TB376FC_IPC2_RPMH_TCS_OFFSET) {
                const uint32_t r = (off - TB376FC_IPC2_RPMH_TCS_OFFSET) % TB376FC_IPC2_RPMH_TCS_DISTANCE;
                if (r == 0x20u) return h->waitCmpl;
                if (r == 0x24u) return h->ctrl;
                if (r == 0x28u) return 1u; /* TCS_STATUS.IDLE == 1 even though commands never ran! */
                if (r == 0x2cu) return h->cmdEn;
                if (r >= 0x34u && ((r - 0x34u) % 0x18u) == 0xcu) return h->cmdStatVal;
            }
            return 0u;
        }
        static void wr32(void *raw, uint32_t off, uint32_t val) {
            auto *h = static_cast<StuckRpmhHw *>(raw);
            if (off == TB376FC_IPC2_RPMH_IRQ_EN_OFF) { h->irqEn = val; return; }
            if (off == TB376FC_IPC2_RPMH_IRQ_CLR_OFF) { h->irqSt &= ~val; return; }
            if (off >= TB376FC_IPC2_RPMH_TCS_OFFSET) {
                const uint32_t r = (off - TB376FC_IPC2_RPMH_TCS_OFFSET) % TB376FC_IPC2_RPMH_TCS_DISTANCE;
                if (r == 0x20u) h->waitCmpl = val;
                else if (r == 0x24u) h->ctrl = val;
                else if (r == 0x2cu) h->cmdEn = val;
            }
        }
        static void udelay(void *, uint32_t) {}
    };

    const uint32_t candTcs[1] = { 3u };
    const Tb376fcIpc2RpmhCmd waitCmd[1] = { { 0x00040f00u, 1200u, true } };
    const Tb376fcIpc2RpmhCmd fireCmd[1] = { { 0x00050010u, 0x62204aafu, false } };

    /* Case 1: wait=true with CMD_STATUS==0 must NEVER report false-positive true at fallback_tries. */
    {
        StuckRpmhHw hw{};
        const Tb376fcIpc2RpmhIoOps io = { &hw, StuckRpmhHw::rd32, StuckRpmhHw::wr32, StuckRpmhHw::udelay };
        CHECK(!tb376fc_ipc2_rpmh_send_active_tcs(&io, candTcs, 1u, waitCmd, 1u, 100u, nullptr));
        CHECK(!tb376fc_ipc2_rpmh_send_active_tcs(&io, candTcs, 1u, waitCmd, 1u, 1u, nullptr));
    }
    /* Case 2: wait=false with CMD_STATUS==0 and IRQ_STAT==0 must NEVER report true. */
    {
        StuckRpmhHw hw{};
        const Tb376fcIpc2RpmhIoOps io = { &hw, StuckRpmhHw::rd32, StuckRpmhHw::wr32, StuckRpmhHw::udelay };
        CHECK(!tb376fc_ipc2_rpmh_send_active_tcs(&io, candTcs, 1u, fireCmd, 1u, 100u, nullptr));
    }
    /* Case 3: wait=false with ISSUED=1, IRQ_STAT==0: poll_limit=1 clamps fallback_tries>=1 (fails),
     * while poll_limit=10 succeeds once tries >= fallback_tries. */
    {
        StuckRpmhHw hw{};
        hw.cmdStatVal = TB376FC_IPC2_RPMH_CMD_STAT_ISSUED;
        const Tb376fcIpc2RpmhIoOps io = { &hw, StuckRpmhHw::rd32, StuckRpmhHw::wr32, StuckRpmhHw::udelay };
        CHECK(!tb376fc_ipc2_rpmh_send_active_tcs(&io, candTcs, 1u, fireCmd, 1u, 1u, nullptr));
        CHECK(tb376fc_ipc2_rpmh_send_active_tcs(&io, candTcs, 1u, fireCmd, 1u, 10u, nullptr));
    }
}

static void testIpccProbeRoClearOnRdAndRouteConcurrency() {
    /* Part A: probe_ro skips reading IPCC_REG_RECV_ID when CLEAR_ON_RD is set. */
    struct ProbeIpccHw {
        uint32_t globalCtrl = 0u;
        uint32_t pendingId = 0x00030000u;
        uint32_t recvIdReads = 0u;
        static int rd32(void *raw, uint64_t pa, uint32_t *outVal) {
            auto *h = static_cast<ProbeIpccHw *>(raw);
            const uint32_t off = static_cast<uint32_t>(pa - TB376FC_IPC2_IPCC_BASE);
            if (off == TB376FC_IPC2_IPCC_REG_VERSION) { *outVal = 0x00020a03u; return 0; }
            if (off == TB376FC_IPC2_IPCC_REG_CONFIG) { *outVal = 0x00000010u; return 0; }
            if (off == TB376FC_IPC2_IPCC_REG_GLOBAL_CTRL) { *outVal = h->globalCtrl; return 0; }
            if (off == TB376FC_IPC2_IPCC_REG_RECV_ID) {
                h->recvIdReads += 1u;
                *outVal = h->pendingId;
                if ((h->globalCtrl & TB376FC_IPC2_IPCC_CTRL_CLEAR_ON_RD) != 0u) {
                    h->pendingId = TB376FC_IPC2_IPCC_RECV_NONE;
                }
                return 0;
            }
            *outVal = 0u;
            return 0;
        }
    };

    ProbeIpccHw phw{};
    phw.globalCtrl = TB376FC_IPC2_IPCC_CTRL_CLEAR_ON_RD;
    Tb376fcIpc2MmioOps pops{};
    pops.ctx = &phw;
    pops.read32 = ProbeIpccHw::rd32;
    Tb376fcIpc2IpccProbe rep{};
    CHECK(tb376fc_ipc2_ipcc_probe_ro(&pops, &rep) == TB376FC_IPC2_OK);
    CHECK(rep.present);
    CHECK(phw.recvIdReads == 0u);
    CHECK(phw.pendingId == 0x00030000u);
    CHECK(rep.pending_recv_id == TB376FC_IPC2_IPCC_RECV_NONE);

    phw.globalCtrl = 0u;
    CHECK(tb376fc_ipc2_ipcc_probe_ro(&pops, &rep) == TB376FC_IPC2_OK);
    CHECK(phw.recvIdReads == 1u);
    CHECK(rep.pending_recv_id == 0x00030000u);

    /* Part B: Concurrent register_route updates/rollbacks vs dispatch_rx never tear (handler, ctx). */
    struct StressCtx {
        uint32_t magic;
        std::atomic<uint32_t> *mismatchCount;
        std::atomic<uint32_t> *hits;
    };
    auto handlerA = [](void *raw, uint16_t, uint16_t) {
        auto *c = static_cast<StressCtx *>(raw);
        if (!c || c->magic != 0xAAAA1111u) {
            if (c && c->mismatchCount) c->mismatchCount->fetch_add(1u, std::memory_order_relaxed);
            return;
        }
        c->hits->fetch_add(1u, std::memory_order_relaxed);
    };
    auto handlerB = [](void *raw, uint16_t, uint16_t) {
        auto *c = static_cast<StressCtx *>(raw);
        if (!c || c->magic != 0xBBBB2222u) {
            if (c && c->mismatchCount) c->mismatchCount->fetch_add(1u, std::memory_order_relaxed);
            return;
        }
        c->hits->fetch_add(1u, std::memory_order_relaxed);
    };

    struct StressIpccHw {
        std::atomic<bool> failEn{false};
        static int rd32(void *, uint64_t pa, uint32_t *outVal) {
            if (pa == TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_RECV_ID) {
                *outVal = tb376fc_ipc2_ipcc_encode(TB376FC_IPC2_IPCC_CLIENT_ADSP, TB376FC_IPC2_IPCC_SIG_GLINK);
                return 0;
            }
            *outVal = 0u;
            return 0;
        }
        static int wr32(void *raw, uint64_t pa, uint32_t) {
            auto *h = static_cast<StressIpccHw *>(raw);
            if (pa == TB376FC_IPC2_IPCC_BASE + TB376FC_IPC2_IPCC_REG_RECV_SIG_EN &&
                h->failEn.load(std::memory_order_relaxed)) {
                return -1;
            }
            return 0;
        }
    };

    Tb376fcIpc2IpccDispatcher disp{};
    tb376fc_ipc2_ipcc_dispatcher_init(&disp);
    StressIpccHw shw{};
    Tb376fcIpc2MmioOps sops{};
    sops.ctx = &shw;
    sops.read32 = StressIpccHw::rd32;
    sops.write32 = StressIpccHw::wr32;
    sops.dsb = mockDsb;

    std::atomic<uint32_t> mismatches{0u};
    std::atomic<uint32_t> hits{0u};
    StressCtx ctxA{ 0xAAAA1111u, &mismatches, &hits };
    StressCtx ctxB{ 0xBBBB2222u, &mismatches, &hits };
    CHECK(tb376fc_ipc2_ipcc_register_route(
              &disp, &sops, TB376FC_IPC2_IPCC_CLIENT_ADSP, TB376FC_IPC2_IPCC_SIG_GLINK,
              handlerA, &ctxA) == TB376FC_IPC2_OK);

    std::atomic<bool> readerReady{false};
    std::atomic<bool> stop{false};
    std::thread reader([&]() {
        do {
            readerReady.store(true, std::memory_order_release);
            uint32_t n = 0u;
            (void)tb376fc_ipc2_ipcc_dispatch_rx(&disp, &sops, 2u, &n);
        } while (!stop.load(std::memory_order_acquire));
    });
    while (!readerReady.load(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    std::thread writer1([&]() {
        for (uint32_t i = 0u; i < 1500u; ++i) {
            shw.failEn.store((i % 7u) == 0u, std::memory_order_relaxed);
            (void)tb376fc_ipc2_ipcc_register_route(
                &disp, &sops, TB376FC_IPC2_IPCC_CLIENT_ADSP, TB376FC_IPC2_IPCC_SIG_GLINK,
                (i & 1u) ? handlerB : handlerA, (i & 1u) ? &ctxB : &ctxA);
        }
        shw.failEn.store(false, std::memory_order_relaxed);
    });
    std::thread writer2([&]() {
        for (uint16_t s = 1u; s <= 6u; ++s) {
            (void)tb376fc_ipc2_ipcc_register_route(
                &disp, nullptr, TB376FC_IPC2_IPCC_CLIENT_WPSS, s, handlerB, &ctxB);
        }
    });
    writer1.join();
    writer2.join();
    stop.store(true, std::memory_order_release);
    reader.join();

    CHECK(mismatches.load(std::memory_order_acquire) == 0u);
    CHECK(hits.load(std::memory_order_acquire) > 0u);
    uint32_t activeWpss = 0u;
    for (uint32_t i = 0u; i < TB376FC_IPC2_IPCC_MAX_ROUTES; ++i) {
        if (disp.routes[i].active && disp.routes[i].client_id == TB376FC_IPC2_IPCC_CLIENT_WPSS) {
            activeWpss += 1u;
        }
    }
    CHECK(activeWpss == 6u);
}

static void testGlinkRcidAliasingPartialFailuresAndPollRxBounds() {
    /* Part A: lcid/rcid aliasing in send_rx_intent_req_ack (Ch A lcid=1,rcid=2; Ch B lcid=2,rcid=1). */
    {
        Tb376fcIpc2GlinkDesc desc{};
        alignas(8) uint8_t txBuf[256] = {};
        alignas(8) uint8_t rxBuf[256] = {};
        Tb376fcIpc2GlinkTransport xprt{};
        CHECK(tb376fc_ipc2_glink_init_rings(
                  &xprt, &desc, txBuf, sizeof(txBuf), rxBuf, sizeof(rxBuf),
                  nullptr, TB376FC_IPC2_SMEM_HOST_ADSP,
                  TB376FC_IPC2_IPCC_CLIENT_ADSP, TB376FC_IPC2_IPCC_SIG_GLINK, true) == TB376FC_IPC2_OK);
        xprt.channels[0].allocated = true;
        xprt.channels[0].lcid = 1u;
        xprt.channels[0].rcid = 2u;
        std::memcpy(xprt.channels[0].name, "ch_a", 5u);
        xprt.channels[1].allocated = true;
        xprt.channels[1].lcid = 2u;
        xprt.channels[1].rcid = 1u;
        std::memcpy(xprt.channels[1].name, "ch_b", 5u);

        CHECK(tb376fc_ipc2_glink_send_rx_intent_req_ack(&xprt, 1u, true) == TB376FC_IPC2_OK);
        uint8_t frame[8] = {};
        CHECK(tb376fc_ipc2_glink_fifo_pop(&xprt.tx_fifo, frame, 8u) == TB376FC_IPC2_OK);
        const uint16_t cmd = static_cast<uint16_t>(frame[0] | (frame[1] << 8));
        const uint16_t wireCid = static_cast<uint16_t>(frame[2] | (frame[3] << 8));
        CHECK(cmd == TB376FC_IPC2_GLINK_CMD_RX_INTENT_REQ_ACK);
        CHECK(wireCid == 2u); /* Must target Ch B (rcid=1 -> lcid=2), NOT Ch A (lcid=1)! */

        /* Auto-handshake on CMD_RX_INTENT_REQ(param1=1) must also ACK Ch B with wireCid == 2! */
        uint8_t dummySmem[64] = {};
        xprt.smem_virt = dummySmem;
        xprt.channels[1].local_intents[0] = { 1u, 4096u, true };
        uint8_t reqFrame[8] = {};
        putLe16(reqFrame + 0u, TB376FC_IPC2_GLINK_CMD_RX_INTENT_REQ);
        putLe16(reqFrame + 2u, 1u); /* rcid=1 -> Ch B */
        putLe32(reqFrame + 4u, 256u);
        CHECK(tb376fc_ipc2_glink_fifo_push(&xprt.rx_fifo, reqFrame, 8u) == TB376FC_IPC2_OK);
        Tb376fcIpc2GlinkEvent ev{};
        CHECK(tb376fc_ipc2_glink_poll_rx(&xprt, nullptr, 0u, &ev) == TB376FC_IPC2_OK);
        CHECK(tb376fc_ipc2_glink_fifo_pop(&xprt.tx_fifo, frame, 8u) == TB376FC_IPC2_OK);
        CHECK(static_cast<uint16_t>(frame[0] | (frame[1] << 8)) == TB376FC_IPC2_GLINK_CMD_RX_INTENT_REQ_ACK);
        CHECK(static_cast<uint16_t>(frame[2] | (frame[3] << 8)) == 2u);
    }

    /* Part B: open_channel does not commit local_open on ERR_NO_SPACE; send_tx_data clears intent->in_use
     * once chunk 1 advances *tx_fifo.head even if doorbell kick fails. */
    {
        struct KickFailHw {
            uint32_t kicks = 0u;
            bool failKick = false;
            static int rd32(void *, uint64_t, uint32_t *outVal) {
                *outVal = 0u;
                return 0;
            }
            static int wr32(void *raw, uint64_t, uint32_t) {
                auto *h = static_cast<KickFailHw *>(raw);
                h->kicks += 1u;
                return h->failKick ? -1 : 0;
            }
        };
        KickFailHw khw{};
        Tb376fcIpc2MmioOps kops{};
        kops.ctx = &khw;
        kops.read32 = KickFailHw::rd32;
        kops.write32 = KickFailHw::wr32;
        kops.dsb = mockDsb;

        Tb376fcIpc2GlinkDesc desc{};
        alignas(8) uint8_t txBuf[64] = {};
        alignas(8) uint8_t rxBuf[64] = {};
        Tb376fcIpc2GlinkTransport xprt{};
        CHECK(tb376fc_ipc2_glink_init_rings(
                  &xprt, &desc, txBuf, sizeof(txBuf), rxBuf, sizeof(rxBuf),
                  &kops, TB376FC_IPC2_SMEM_HOST_ADSP,
                  TB376FC_IPC2_IPCC_CLIENT_ADSP, TB376FC_IPC2_IPCC_SIG_GLINK, false) == TB376FC_IPC2_OK);

        /* Fill TX FIFO completely (56 bytes usable) so open_channel fails with ERR_NO_SPACE. */
        uint8_t filler[56] = {};
        CHECK(tb376fc_ipc2_glink_fifo_push(&xprt.tx_fifo, filler, sizeof(filler)) == TB376FC_IPC2_OK);
        uint16_t lcid = 0u;
        CHECK(tb376fc_ipc2_glink_open_channel(&xprt, "adsp_apps", &lcid) == TB376FC_IPC2_ERR_NO_SPACE);
        CHECK(!xprt.channels[0].allocated && !xprt.channels[0].local_open);
        CHECK(xprt.next_lcid == 1u);

        /* Drain TX FIFO, open channel cleanly, add remote intent, then fail kick on chunk 1. */
        CHECK(tb376fc_ipc2_glink_fifo_pop(&xprt.tx_fifo, nullptr, sizeof(filler)) == TB376FC_IPC2_OK);
        CHECK(tb376fc_ipc2_glink_open_channel(&xprt, "adsp_apps", &lcid) == TB376FC_IPC2_OK);
        CHECK(lcid == 1u && xprt.channels[0].local_open);
        CHECK(tb376fc_ipc2_glink_fifo_pop(&xprt.tx_fifo, nullptr, tb376fc_ipc2_glink_fifo_avail_read(&xprt.tx_fifo)) == TB376FC_IPC2_OK);

        xprt.channels[0].remote_intents[0] = { 42u, 64u, true };
        khw.failKick = true;
        const uint8_t msg[16] = { 1u, 2u, 3u, 4u };
        CHECK(tb376fc_ipc2_glink_send_tx_data(&xprt, lcid, msg, sizeof(msg), 8u) == TB376FC_IPC2_ERR_MMIO);
        /* Chunk 1 already advanced *tx_fifo.head so intent 42 MUST be marked consumed (in_use == false). */
        CHECK(!xprt.channels[0].remote_intents[0].in_use);
    }

    /* Part C: LOW poll_rx FIFO-size boundary off-by-8 rejects impossible wireLen (> size - 8) with ERR_FORMAT. */
    {
        Tb376fcIpc2GlinkDesc desc{};
        alignas(8) uint8_t txBuf[64] = {};
        alignas(8) uint8_t rxBuf[64] = {};
        Tb376fcIpc2GlinkTransport xprt{};
        CHECK(tb376fc_ipc2_glink_init_rings(
                  &xprt, &desc, txBuf, sizeof(txBuf), rxBuf, sizeof(rxBuf),
                  nullptr, TB376FC_IPC2_SMEM_HOST_ADSP,
                  TB376FC_IPC2_IPCC_CLIENT_ADSP, TB376FC_IPC2_IPCC_SIG_GLINK, false) == TB376FC_IPC2_OK);

        /* In a 64B ring, max wireLen is 56B (max 6 intent pairs). param2=7 -> wireLen=64 > 56 -> ERR_FORMAT! */
        uint8_t badIntentHdr[8] = {};
        putLe16(badIntentHdr + 0u, TB376FC_IPC2_GLINK_CMD_RX_INTENT);
        putLe16(badIntentHdr + 2u, 1u);
        putLe32(badIntentHdr + 4u, 7u);
        CHECK(tb376fc_ipc2_glink_fifo_push(&xprt.rx_fifo, badIntentHdr, 8u) == TB376FC_IPC2_OK);
        Tb376fcIpc2GlinkEvent ev{};
        CHECK(tb376fc_ipc2_glink_poll_rx(&xprt, nullptr, 0u, &ev) == TB376FC_IPC2_ERR_FORMAT);
        CHECK(tb376fc_ipc2_glink_fifo_pop(&xprt.rx_fifo, nullptr, 8u) == TB376FC_IPC2_OK);

        /* TX_DATA with chunkSize=48 -> wireLen=align8(16+48)=64 > 56 -> ERR_FORMAT (never ERR_NOT_FOUND wedge)! */
        uint8_t badTxHdr[16] = {};
        putLe16(badTxHdr + 0u, TB376FC_IPC2_GLINK_CMD_TX_DATA);
        putLe16(badTxHdr + 2u, 1u);
        putLe32(badTxHdr + 4u, 9u);
        putLe32(badTxHdr + 8u, 48u);
        putLe32(badTxHdr + 12u, 0u);
        CHECK(tb376fc_ipc2_glink_fifo_push(&xprt.rx_fifo, badTxHdr, 16u) == TB376FC_IPC2_OK);
        CHECK(tb376fc_ipc2_glink_poll_rx(&xprt, nullptr, 0u, &ev) == TB376FC_IPC2_ERR_FORMAT);
    }
}

static void putLe64(uint8_t *p, uint64_t v) {
    putLe32(p + 0u, static_cast<uint32_t>(v & 0xffffffffull));
    putLe32(p + 4u, static_cast<uint32_t>((v >> 32) & 0xffffffffull));
}

static void testPasOverflowWaitqEbusyAndPreTzValidation() {
    /* Part A: ELF64 metadata_bytes uint64_t overflow check in parse_elf & extract_metadata. */
    std::vector<uint8_t> elf(512u, 0u);
    elf[0] = 0x7fu; elf[1] = 'E'; elf[2] = 'L'; elf[3] = 'F';
    elf[4] = 2u; /* ELF64 */ elf[5] = 1u; elf[6] = 1u;
    putLe16(elf.data() + 16u, 2u);    /* ET_EXEC */
    putLe64(elf.data() + 32u, 64ull); /* e_phoff */
    putLe16(elf.data() + 52u, 64u);   /* e_ehsize */
    putLe16(elf.data() + 54u, 56u);   /* e_phentsize */
    putLe16(elf.data() + 56u, 2u);    /* e_phnum = 2 (hash + load) */

    /* Phdr 0: hash segment with huge p_filesz that overflows ehdr_bytes + hash_bytes */
    uint8_t *ph0 = elf.data() + 64u;
    putLe32(ph0 + 0u, 0u);
    putLe32(ph0 + 4u, TB376FC_IPC2_QCOM_MDT_TYPE_HASH);
    putLe64(ph0 + 8u, 176ull);
    putLe64(ph0 + 32u, UINT64_MAX - 16ull); /* p_filesz */

    /* Phdr 1: valid loadable segment */
    uint8_t *ph1 = elf.data() + 64u + 56u;
    putLe32(ph1 + 0u, TB376FC_IPC2_ELF_PT_LOAD);
    putLe32(ph1 + 4u, TB376FC_IPC2_QCOM_MDT_RELOCATABLE);
    putLe64(ph1 + 8u, 256ull);
    putLe64(ph1 + 24u, UINT64_C(0x900000000));
    putLe64(ph1 + 32u, 64ull);
    putLe64(ph1 + 40u, 4096ull);
    putLe64(ph1 + 48u, 4096ull);

    Tb376fcIpc2PasImage img{};
    CHECK(tb376fc_ipc2_pas_parse_elf(elf.data(), elf.size(), &img) == TB376FC_IPC2_ERR_OVERFLOW);

    /* Direct extract_metadata guard against hand-crafted overflowing PasImage */
    Tb376fcIpc2PasImage crafted{};
    crafted.ehdr_bytes = 176ull;
    crafted.hash_seg_index = 0;
    crafted.hash_bytes = UINT64_MAX - 16ull;
    crafted.metadata_bytes = crafted.ehdr_bytes + crafted.hash_bytes;
    uint8_t metaOut[256] = {};
    size_t metaLen = 0u;
    CHECK(tb376fc_ipc2_pas_extract_metadata(
              &crafted, elf.data(), elf.size(), nullptr, nullptr,
              metaOut, sizeof(metaOut), &metaLen) == TB376FC_IPC2_ERR_OVERFLOW);

    /* Part B: invokePasSmc preserves WAITQ curReq (WQ_RESUME/WQ_ACK, args[0], session_id) across EBUSY! */
    struct WaitqSmcMock {
        uint32_t step = 0u;
        bool useAck = false;
        bool sawPreservedReq = false;
        static int call(void *raw, const Tb376fcIpc2SmcReq *req, Tb376fcIpc2SmcResp *resp) {
            auto *m = static_cast<WaitqSmcMock *>(raw);
            if (m->step == 0u) {
                m->step = 1u;
                resp->status = m->useAck ? TB376FC_IPC2_SCM_RET_WAITQ_ACK : TB376FC_IPC2_SCM_RET_WAITQ_SLEEP;
                resp->session_id = UINT64_C(0x55aa);
                resp->ret[0] = UINT64_C(0x1111);
                resp->ret[1] = UINT64_C(0x2222);
                return 0;
            }
            const uint32_t expFid = m->useAck ? TB376FC_IPC2_SCM_FID_WQ_ACK : TB376FC_IPC2_SCM_FID_WQ_RESUME;
            const uint64_t expArg = m->useAck ? UINT64_C(0x1111) : UINT64_C(0x2222);
            if (m->step == 1u) {
                m->step = 2u;
                if (req->fid != expFid || req->args[0] != expArg || req->session_id != UINT64_C(0x55aa)) {
                    return -1;
                }
                resp->status = m->useAck ? TB376FC_IPC2_SCM_RET_V2_EBUSY : TB376FC_IPC2_SCM_RET_EBUSY;
                return 0;
            }
            if (req->fid == expFid && req->args[0] == expArg && req->session_id == UINT64_C(0x55aa)) {
                m->sawPreservedReq = true;
            }
            resp->status = TB376FC_IPC2_SCM_RET_OK;
            return 0;
        }
    };

    for (bool useAck : { false, true }) {
        WaitqSmcMock wm{};
        wm.useAck = useAck;
        Tb376fcIpc2SmcOps smc{};
        smc.ctx = &wm;
        smc.call = WaitqSmcMock::call;
        smc.allow_mutating = true;
        CHECK(tb376fc_ipc2_pas_auth_and_reset(&smc, TB376FC_IPC2_PAS_ID_ADSP) == TB376FC_IPC2_OK);
        CHECK(wm.sawPreservedReq);
    }

    /* Part C: LOW pas_boot_image validates slot_tag & read_seg BEFORE mutating TZ! */
    putLe64(ph0 + 32u, 32ull); /* valid hash size */
    /* Shrink elf to exact metadata_bytes (176 + 32 = 208) so it parses as SPLIT_MDT with embedded hash. */
    std::vector<uint8_t> splitMdt(elf.begin(), elf.begin() + 208u);
    struct CountingSmc {
        uint32_t calls = 0u;
        static int call(void *raw, const Tb376fcIpc2SmcReq *, Tb376fcIpc2SmcResp *resp) {
            static_cast<CountingSmc *>(raw)->calls += 1u;
            resp->status = TB376FC_IPC2_SCM_RET_OK;
            return 0;
        }
    };
    CountingSmc csmc{};
    Tb376fcIpc2SmcOps smcOps{};
    smcOps.ctx = &csmc;
    smcOps.call = CountingSmc::call;
    smcOps.allow_mutating = true;

    alignas(4096) uint8_t metaScratch[4096] = {};
    alignas(4096) uint8_t carveout[4096] = {};
    Tb376fcIpc2PasBootParams bp{};
    bp.pas_id = TB376FC_IPC2_PAS_ID_ADSP;
    bp.slot_tag = "_a"; /* invalid slot! */
    bp.fw_buf = splitMdt.data();
    bp.fw_bytes = splitMdt.size();
    bp.meta_scratch_va = metaScratch;
    bp.meta_scratch_pa = UINT64_C(0x900200000);
    bp.meta_scratch_cap = sizeof(metaScratch);
    bp.carveout_va = carveout;
    bp.carveout_pa = UINT64_C(0x900300000);
    bp.carveout_size = sizeof(carveout);
    bp.smc_ops = &smcOps;

    Tb376fcIpc2PasBootResult bres{};
    CHECK(tb376fc_ipc2_pas_boot_image(&bp, &bres) == TB376FC_IPC2_ERR_SLOT_MISMATCH);
    CHECK(csmc.calls == 0u);

    bp.slot_tag = "_b";
    bp.read_seg = nullptr; /* missing split-segment reader! */
    CHECK(tb376fc_ipc2_pas_boot_image(&bp, &bres) == TB376FC_IPC2_ERR_ARG);
    CHECK(csmc.calls == 0u);
}

static void testSmemLegacyTocOverflowAndCeiling() {
    std::vector<uint8_t> smem(32768u, 0u);
    uint8_t *base = smem.data();
    /* Write $TOC magic in final 4 KiB page (with 0 partitions -> legacy global TOC fallback for HOST_GLOBAL). */
    uint8_t *pt = base + (smem.size() - 4096u);
    putLe32(pt + 0u, TB376FC_IPC2_SMEM_PTABLE_MAGIC);
    putLe32(pt + 4u, 1u);
    putLe32(pt + 8u, 0u);

    /* Case 1: size >= 0xfffffff9u must return ERR_OVERFLOW (never wrap alignedSz to 0). */
    putLe32(base + 0xc4u, 0x2200u); /* freeOff */
    putLe32(base + 0xc8u, 0x4000u); /* avail */
    Tb376fcIpc2SmemSlice sl{};
    CHECK(tb376fc_ipc2_smem_alloc_item(
              base, smem.size(), nullptr, TB376FC_IPC2_SMEM_HOST_GLOBAL,
              100u, UINT32_C(0xfffffff9), false, &sl) == TB376FC_IPC2_ERR_OVERFLOW);

    /* Case 2: Allocation crossing into final 4 KiB $TOC page must fail with ERR_NO_SPACE & preserve $TOC! */
    const uint32_t nearTocOff = static_cast<uint32_t>(smem.size() - 4096u - 16u);
    putLe32(base + 0xc4u, nearTocOff);
    putLe32(base + 0xc8u, 4096u);
    CHECK(tb376fc_ipc2_smem_alloc_item(
              base, smem.size(), nullptr, TB376FC_IPC2_SMEM_HOST_GLOBAL,
              101u, 32u, false, &sl) == TB376FC_IPC2_ERR_NO_SPACE);
    CHECK(pt[0] == '$' && pt[1] == 'T' && pt[2] == 'O' && pt[3] == 'C');

    /* Case 3: freeOff inside fixed legacy TOC area (< 0x20d0) rejected cleanly. */
    putLe32(base + 0xc4u, 0x100u);
    putLe32(base + 0xc8u, 0x4000u);
    CHECK(tb376fc_ipc2_smem_alloc_item(
              base, smem.size(), nullptr, TB376FC_IPC2_SMEM_HOST_GLOBAL,
              102u, 32u, false, &sl) == TB376FC_IPC2_ERR_NO_SPACE);

    /* Case 4: Valid legacy allocation inside [0x20d0 .. smem_bytes - 4096) succeeds. */
    putLe32(base + 0xc4u, 0x2200u);
    putLe32(base + 0xc8u, 0x1000u);
    CHECK(tb376fc_ipc2_smem_alloc_item(
              base, smem.size(), nullptr, TB376FC_IPC2_SMEM_HOST_GLOBAL,
              103u, 32u, false, &sl) == TB376FC_IPC2_OK);
    CHECK(sl.offset_in_smem == 0x2200u && sl.size == 32u);
}

static void testEpssRow0MaskResetAndSharedAbiSignatures() {
    /* Compile-time C ABI verification matching Tb376fcSmartBattery.h & Tb376fcBt.h */
    static_assert(std::is_same<decltype(&tb376fc_pwr_probe), void (*)(void)>::value,
                  "tb376fc_pwr_probe must return void");
    static_assert(std::is_same<decltype(&tb376fc_pwr_start), void (*)(void)>::value,
                  "tb376fc_pwr_start must return void");
    static_assert(std::is_same<decltype(&tb376fc_orne_bt_start), int (*)(void)>::value,
                  "tb376fc_orne_bt_start must return int");

    /* EPSS Row-0 planner: cpu_valid_mask must reset cleanly across sleep cycles. */
    Tb376fcEpssRow0State st{};
    tb376fc_epss_row0_init(&st, 1U);

    const uint32_t enCycle1[4] = { 1U, 1U, 1U, 1U };
    const uint32_t lut0[4] = { 0x10U, 0x10U, 0x10U, 0x10U };
    const uint32_t curRow1[4] = { 5U, 6U, 7U, 8U };
    uint32_t cpuWriteMask = 0U;
    uint32_t l3Write = 0U;
    CHECK(tb376fc_epss_row0_plan_drop(&st, enCycle1, lut0, curRow1, 1U, 0x10U, 3U, &cpuWriteMask, &l3Write) == 1);
    CHECK(cpuWriteMask == 0xfU);
    CHECK(st.cpu_valid_mask == 0xfU);
    CHECK(l3Write == 1U);

    uint32_t outRows[4] = {};
    uint32_t outL3Row = 0U;
    CHECK(tb376fc_epss_row0_plan_restore(&st, outRows, &cpuWriteMask, &outL3Row, &l3Write) == 1);
    CHECK(cpuWriteMask == 0xfU && l3Write == 1U && outL3Row == 3U);

    /* Cycle 2: domains 2 & 3 disabled -> cpu_valid_mask MUST be 0x3 (never retain stale bits 2/3)! */
    const uint32_t enCycle2[4] = { 1U, 1U, 0U, 0U };
    const uint32_t curRow2[4] = { 4U, 5U, 0U, 0U };
    CHECK(tb376fc_epss_row0_plan_drop(&st, enCycle2, lut0, curRow2, 0U, 0x10U, 0U, &cpuWriteMask, &l3Write) == 1);
    CHECK(cpuWriteMask == 0x3U);
    CHECK(st.cpu_valid_mask == 0x3U);
    CHECK(l3Write == 0U);
    CHECK(tb376fc_epss_row0_plan_restore(&st, outRows, &cpuWriteMask, &outL3Row, &l3Write) == 1);
    CHECK(cpuWriteMask == 0x3U && l3Write == 0U);
    CHECK(outRows[0] == 4U && outRows[1] == 5U);
}

static void testGlinkOpenKickFailCommitsLcidAndSmmuTlbSyncCleansDirtyPt() {
    /* Part A: GLINK open_channel preserves lcid, next_lcid, and local_open if tx_kick fails after FIFO commit. */
    {
        struct KickControlHw {
            bool failKick = false;
            uint32_t kicks = 0u;
            static int rd32(void *, uint64_t, uint32_t *outVal) {
                *outVal = 0u;
                return 0;
            }
            static int wr32(void *raw, uint64_t, uint32_t) {
                auto *h = static_cast<KickControlHw *>(raw);
                h->kicks += 1u;
                return h->failKick ? -1 : 0;
            }
        };
        KickControlHw khw{};
        khw.failKick = true;
        Tb376fcIpc2MmioOps kops{};
        kops.ctx = &khw;
        kops.read32 = KickControlHw::rd32;
        kops.write32 = KickControlHw::wr32;
        kops.dsb = mockDsb;

        Tb376fcIpc2GlinkDesc desc{};
        alignas(8) uint8_t txBuf[256] = {};
        alignas(8) uint8_t rxBuf[256] = {};
        Tb376fcIpc2GlinkTransport xprt{};
        CHECK(tb376fc_ipc2_glink_init_rings(
                  &xprt, &desc, txBuf, sizeof(txBuf), rxBuf, sizeof(rxBuf),
                  &kops, TB376FC_IPC2_SMEM_HOST_ADSP,
                  TB376FC_IPC2_IPCC_CLIENT_ADSP, TB376FC_IPC2_IPCC_SIG_GLINK, false) == TB376FC_IPC2_OK);

        const uint32_t headBefore = *xprt.tx_fifo.head;
        uint16_t lcid1 = 0u;
        const int rc = tb376fc_ipc2_glink_open_channel(&xprt, "kick_fail_ch", &lcid1);
        CHECK(rc == TB376FC_IPC2_ERR_MMIO);
        CHECK(*xprt.tx_fifo.head != headBefore);
        CHECK(lcid1 == 1u);
        CHECK(xprt.channels[0].allocated && xprt.channels[0].lcid == 1u);
        CHECK(xprt.channels[0].local_open && !xprt.channels[0].local_open_acked);
        CHECK(xprt.next_lcid == 2u);

        /* Second open after kick recovers MUST allocate lcid=2 (never collide with lcid=1). */
        khw.failKick = false;
        uint16_t lcid2 = 0u;
        CHECK(tb376fc_ipc2_glink_open_channel(&xprt, "second_ch", &lcid2) == TB376FC_IPC2_OK);
        CHECK(lcid2 == 2u && xprt.next_lcid == 3u);
        CHECK(xprt.channels[1].lcid == 2u && xprt.channels[1].local_open);

        /* Peer CMD_OPEN_ACK(lcid=1) matches kick_fail_ch cleanly. */
        uint8_t ackFrame[8] = {};
        putLe16(ackFrame + 0u, TB376FC_IPC2_GLINK_CMD_OPEN_ACK);
        putLe16(ackFrame + 2u, 1u);
        CHECK(tb376fc_ipc2_glink_fifo_push(&xprt.rx_fifo, ackFrame, 8u) == TB376FC_IPC2_OK);
        Tb376fcIpc2GlinkEvent ev{};
        CHECK(tb376fc_ipc2_glink_poll_rx(&xprt, nullptr, 0u, &ev) == TB376FC_IPC2_OK);
        CHECK(ev.cmd == TB376FC_IPC2_GLINK_CMD_OPEN_ACK && ev.cid == 1u);
        CHECK(xprt.channels[0].local_open_acked && !xprt.channels[1].local_open_acked);
    }

    /* Part B: SMMU unmap_range(dom, nullptr, ...) marks pt_cache_dirty and subsequent tlb_sync()
     * flushes dom->pool_virt + DSB strictly BEFORE CB_S1_TLBIALL and quarantine release. */
    {
        struct TlbCleanOrderHw {
            Tb376fcIpc2SmmuDomain *dom = nullptr;
            uint32_t seq = 0u;
            uint32_t lastFullCleanSeq = 0u;
            uint32_t firstDsbAfterCleanSeq = 0u;
            uint32_t firstTlbiallSeq = 0u;

            static int rd32(void *, uint64_t, uint32_t *outVal) {
                *outVal = 0u;
                return 0;
            }
            static int wr32(void *raw, uint64_t pa, uint32_t) {
                auto *h = static_cast<TlbCleanOrderHw *>(raw);
                const uint64_t cbBase = TB376FC_IPC2_SMMU_APPS_BASE +
                    (static_cast<uint64_t>(h->dom->global_pages_cached) + h->dom->bank) *
                    h->dom->hw_page_size_cached;
                if (pa == cbBase + TB376FC_IPC2_SMMU_CB_S1_TLBIALL && h->firstTlbiallSeq == 0u) {
                    h->firstTlbiallSeq = ++h->seq;
                }
                return 0;
            }
            static void dsb(void *raw) {
                auto *h = static_cast<TlbCleanOrderHw *>(raw);
                const uint32_t s = ++h->seq;
                if (h->lastFullCleanSeq > 0u && h->firstDsbAfterCleanSeq == 0u) {
                    h->firstDsbAfterCleanSeq = s;
                }
            }
            static void udelay(void *, uint32_t) {}
            static void clean(void *raw, void *va, uint64_t pa, size_t bytes) {
                auto *h = static_cast<TlbCleanOrderHw *>(raw);
                if (va == h->dom->pool_virt && pa == h->dom->pool_phys && bytes == h->dom->pool_bytes) {
                    h->lastFullCleanSeq = ++h->seq;
                }
            }
        };

        alignas(4096) uint8_t pool[8u * 4096u] = {};
        Tb376fcIpc2SmmuDomain dom{};
        CHECK(initTestDomain(&dom, pool, sizeof(pool)) == TB376FC_IPC2_OK);
        dom.hw_programmed = true;

        TlbCleanOrderHw hw{};
        hw.dom = &dom;
        Tb376fcIpc2MmioOps ops{};
        ops.ctx = &hw;
        ops.read32 = TlbCleanOrderHw::rd32;
        ops.write32 = TlbCleanOrderHw::wr32;
        ops.dsb = TlbCleanOrderHw::dsb;
        ops.udelay = TlbCleanOrderHw::udelay;
        ops.cache_clean = TlbCleanOrderHw::clean;

        uint64_t iova1 = 0ull;
        CHECK(tb376fc_ipc2_smmu_alloc_and_map(
                  &dom, &ops, UINT64_C(0x900100000), 4096u, 4096u,
                  TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, &iova1) == TB376FC_IPC2_OK);
        CHECK(!dom.pt_cache_dirty && dom.quarantined_pages == 0u);

        /* Unmap with ops == nullptr on live bank: must set pt_cache_dirty and quarantine L2/L3. */
        CHECK(tb376fc_ipc2_smmu_unmap_range(&dom, nullptr, iova1, 4096u) == TB376FC_IPC2_OK);
        CHECK(dom.pt_cache_dirty && dom.quarantined_pages == 2u && dom.active_table_pages == 3u);

        hw.seq = 0u;
        hw.lastFullCleanSeq = 0u;
        hw.firstDsbAfterCleanSeq = 0u;
        hw.firstTlbiallSeq = 0u;

        /* Direct tlb_sync() MUST clean full PT pool + DSB strictly BEFORE CB_S1_TLBIALL, then release. */
        CHECK(tb376fc_ipc2_smmu_tlb_sync(&ops, &dom) == TB376FC_IPC2_OK);
        CHECK(!dom.pt_cache_dirty && dom.quarantined_pages == 0u && dom.active_table_pages == 1u);
        CHECK(hw.lastFullCleanSeq > 0u);
        CHECK(hw.firstDsbAfterCleanSeq > hw.lastFullCleanSeq);
        CHECK(hw.firstTlbiallSeq > hw.firstDsbAfterCleanSeq);
    }
}

}  // namespace

int main() {
    testPartialUnmapHoleFlushesAndDefersPtFree();
    testPartialUnmapMisaligned2mFlushesAndSyncs();
    testUnmapTlbSyncTimeoutPinsPtPages();
    testUnmapFirstPageMissingSkipsFlush();
    testMapRangeMidExhaustionRollsBackPrefix();
    testMap4kL3ExhaustionCleansUpFreshL2();
    testRpmhDrv2LockExclusionAndReacquire();
    testRpmhDrv2OryonActiveTcsHardening();
    testRpmhDrv2VrmSingleCmdVoltModeEnable();
    testSmmuProgramBankExidsAndLegacySmrWriteOrder();
    testIpccRegisterRoutePublishesBeforeUnmaskAndRollsBack();
    testGlinkPollRxPopsMalformedAndRejectsUint32Wrap();
    testAllocAndMapRollsBackOnTlbSyncFailure();
    testSmemRejectsNonPowerOfTwoCacheline();
    testSmmuBottomUpCleanOrderAndProgramBankSafety();
    testGlinkSmemWarmInitPointerSync();
    testRpmhActiveTcsRejectsUnexecutedCommands();
    testIpccProbeRoClearOnRdAndRouteConcurrency();
    testGlinkRcidAliasingPartialFailuresAndPollRxBounds();
    testPasOverflowWaitqEbusyAndPreTzValidation();
    testSmemLegacyTocOverflowAndCeiling();
    testEpssRow0MaskResetAndSharedAbiSignatures();
    testGlinkOpenKickFailCommitsLcidAndSmmuTlbSyncCleansDirtyPt();

    if (gFailures != 0) {
        std::fprintf(stderr, "FAILED: %d check(s)\n", gFailures);
        return 1;
    }
    std::printf("PASS: 23/23 Tb376fcQcomIpcSmmu SMMU, IPCC, GLINK, SMEM, PAS, RPMh, ABI & EPSS tests\n");
    return 0;
}
