/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host ASan+UBSan unit tests for Tb376fcQcomIpcSmmu SMMU page-table manager:
 *   1. Partial unmap on an unmapped hole flushes cache + syncs TLB before releasing PT pages.
 *   2. Partial unmap hitting a misaligned 2 MiB block flushes cache + syncs TLB.
 *   3. Failed TLB sync pins emptied PT pages (fail-closed against walk-cache reuse).
 *   4. Unmap failing on the first page skips unnecessary cache clean / TLB sync.
 *   5. Mid-range map_range / alloc_and_map pool exhaustion rolls back prefix PTEs & PT pages.
 *   6. map_4k L3 pool exhaustion cleans up a freshly allocated empty L2 table.
 */
#include "Tb376fcQcomIpcSmmu.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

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
    /* Fail-closed: emptied L2/L3 pages stay reserved when TLB sync fails. */
    CHECK(dom.active_table_pages == 3u);
    CHECK(dom.mapped_4k_pages == 0u);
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

}  // namespace

int main() {
    testPartialUnmapHoleFlushesAndDefersPtFree();
    testPartialUnmapMisaligned2mFlushesAndSyncs();
    testUnmapTlbSyncTimeoutPinsPtPages();
    testUnmapFirstPageMissingSkipsFlush();
    testMapRangeMidExhaustionRollsBackPrefix();
    testMap4kL3ExhaustionCleansUpFreshL2();

    if (gFailures != 0) {
        std::fprintf(stderr, "FAILED: %d check(s)\n", gFailures);
        return 1;
    }
    std::printf("PASS: 6/6 Tb376fcQcomIpcSmmu SMMU rollback & unmap TLB-sync tests\n");
    return 0;
}
