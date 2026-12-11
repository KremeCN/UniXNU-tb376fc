// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "Tb376fcAdreno825Internal.h"

static uint64_t gFlushCalls = 0;
static void mockFlush(const void *, size_t len) {
    assert(len > 0);
    gFlushCalls++;
}

static bool walkPte(const A825PtPool &pool, uint32_t l0, uint64_t va, uint64_t *outPte) {
    const uint32_t ix[4] = {
        static_cast<uint32_t>((va >> 39) & 0x1ffu),
        static_cast<uint32_t>((va >> 30) & 0x1ffu),
        static_cast<uint32_t>((va >> 21) & 0x1ffu),
        static_cast<uint32_t>((va >> 12) & 0x1ffu),
    };
    uint32_t cur = l0;
    for (uint32_t lvl = 0; lvl < 3; ++lvl) {
        const uint64_t d = pool.virtBase[static_cast<size_t>(cur) * 512u + ix[lvl]];
        if ((d & 3ull) == 0ull) return false;
        cur = static_cast<uint32_t>(((d & UINT64_C(0x0000fffffffff000)) - pool.physBase) >> 12);
        assert(cur < pool.totalPages);
    }
    const uint64_t leaf = pool.virtBase[static_cast<size_t>(cur) * 512u + ix[3]];
    if ((leaf & 3ull) == 0ull) return false;
    if (outPte) *outPte = leaf;
    return true;
}

static void assertInvariant(const A825PtPool &p) {
    assert(p.usedPages + p.freeCount + p.pendingFreeCount == p.bumpPages);
    assert(p.bumpPages <= p.totalPages);
}

int main() {
    constexpr uint32_t kPages = 8192u; // 32 MiB PT pool
    std::vector<uint64_t> backing(static_cast<size_t>(kPages) * 512u, 0xDEADBEEFCAFEBABEULL);
    std::vector<uint16_t> livePte(kPages, 0);
    std::vector<uint32_t> parentL2(kPages, 0);
    std::vector<uint32_t> freeNext(kPages, 0);

    A825PtPool pool{};
    tb376fcA825PtPoolInit(&pool, backing.data(), UINT64_C(0x900000000), kPages,
                          livePte.data(), parentL2.data(), freeNext.data());
    assertInvariant(pool);

    uint32_t gfxL0 = 0;
    assert(tb376fcA825PtPoolAllocPage(&pool, mockFlush, &gfxL0));
    assert(gfxL0 == 0 && pool.usedPages == 1u);

    // 1. In-place attribute downgrade (simulating tb376fc_a825_mark_dpu_scanout_pa):
    //    MUST NOT double-count livePteCount!
    const uint64_t scanVa = UINT64_C(0x10000000);
    const size_t scanBytes = 4u * 1024u * 1024u; // 2 L3 tables (1024 pages)
    assert(tb376fcA825PtPoolMapRange4k(&pool, gfxL0, scanVa, UINT64_C(0x880000000), scanBytes, 2u, kA825PtUserRw, mockFlush));
    const uint32_t usedAfterFirst = pool.usedPages;
    // Remap in-place with attrIdx=1 (NC):
    assert(tb376fcA825PtPoolMapRange4k(&pool, gfxL0, scanVa, UINT64_C(0x880000000), scanBytes, 1u, kA825PtUserRw, mockFlush));
    assert(pool.usedPages == usedAfterFirst);
    uint64_t pte = 0;
    assert(walkPte(pool, gfxL0, scanVa, &pte) && ((pte >> 2) & 7u) == 1u);
    // Unmap must reclaim BOTH L3 pages completely!
    tb376fcA825PtPoolUnmapRange4k(&pool, gfxL0, scanVa, scanBytes, mockFlush);
    assert(pool.pendingFreeCount == 2u);
    assert(pool.freeCount == 0u); // STILL quarantined before TLBI commit!
    assert(tb376fcA825PtPoolCommitTlbFlush(&pool) == 2u);
    assert(pool.pendingFreeCount == 0u && pool.freeCount == 2u);
    assert(pool.reclaimedTotal == 2u);
    assert(!walkPte(pool, gfxL0, scanVa, &pte));
    assertInvariant(pool);

    // 2. Partial L3 unmap (two adjacent 1 MiB BOs sharing one 2 MiB L3 table):
    //    Reclaims ONLY when BOTH halves are unmapped!
    const uint64_t shareVa = UINT64_C(0x12000000);
    assert(tb376fcA825PtPoolMapRange4k(&pool, gfxL0, shareVa, UINT64_C(0x890000000), 1u << 20, 2u, kA825PtUserRw, mockFlush));
    assert(tb376fcA825PtPoolMapRange4k(&pool, gfxL0, shareVa + (1u << 20), UINT64_C(0x890100000), 1u << 20, 2u, kA825PtUserRw, mockFlush));
    const uint32_t recBefore = pool.reclaimedTotal;
    tb376fcA825PtPoolUnmapRange4k(&pool, gfxL0, shareVa, 1u << 20, mockFlush);
    assert(pool.reclaimedTotal == recBefore); // still 256 live PTEs in L3!
    assert(walkPte(pool, gfxL0, shareVa + (1u << 20), &pte));
    tb376fcA825PtPoolUnmapRange4k(&pool, gfxL0, shareVa + (1u << 20), 1u << 20, mockFlush);
    assert(pool.reclaimedTotal == recBefore + 1u);
    assert(tb376fcA825PtPoolCommitTlbFlush(&pool) == 1u);
    assertInvariant(pool);

    // 3. Mandatory Stress Gate: Map & Unmap > 32 GiB cumulative VA across 50,000 cycles!
    //    Uses a 64-slot ring of active BOs sliding monotonically across a 64 GiB VA range
    //    (which would exhaust monotonic 4096-page and 8192-page pools by 4x without reclamation!).
    constexpr uint32_t kCycles = 50000u;
    constexpr uint32_t kActiveSlots = 32u;
    struct ActiveBo { uint64_t va; size_t sz; bool live; };
    ActiveBo ring[kActiveSlots]{};
    static const size_t kSizes[6] = {
        4096u, 65536u, 512u * 1024u, 1024u * 1024u, 2048u * 1024u, 4096u * 1024u
    };
    uint64_t nextVa = UINT64_C(0x0000000100000000); // 4 GiB base, sliding through > 40 GiB VA
    uint64_t cumBytes = 0;
    uint32_t peakUsed = 0;
    uint32_t peakBump = 0;
    for (uint32_t c = 0; c < kCycles; ++c) {
        const uint32_t slot = c % kActiveSlots;
        if (ring[slot].live) {
            tb376fcA825PtPoolUnmapRange4k(&pool, gfxL0, ring[slot].va, ring[slot].sz, mockFlush);
            tb376fcA825PtPoolCommitTlbFlush(&pool);
            ring[slot].live = false;
        }
        const size_t sz = kSizes[c % 6u];
        // Intentionally mix 2 MiB-aligned and cross-2 MiB-boundary VAs!
        const uint64_t va = nextVa + ((c & 3u) == 1u ? 0x1fc000ull : 0ull);
        nextVa += (sz < (2u << 20)) ? (2u << 20) : ((sz + 0x1fffffu) & ~UINT64_C(0x1fffff));
        const uint64_t pa = UINT64_C(0x880000000) + ((static_cast<uint64_t>(c) * 4096ull) & 0x0fffffffull);
        const bool ok = tb376fcA825PtPoolMapRange4k(&pool, gfxL0, va, pa, sz, 2u, kA825PtUserRw, mockFlush);
        assert(ok);
        ring[slot] = { va, sz, true };
        cumBytes += sz;
        if (pool.usedPages > peakUsed) peakUsed = pool.usedPages;
        if (pool.bumpPages > peakBump) peakBump = pool.bumpPages;
        assert(pool.usedPages < 512u); // MUST stay bounded far below 8192!
        assertInvariant(pool);
    }
    // Drain all remaining active BOs
    for (uint32_t s = 0; s < kActiveSlots; ++s) {
        if (ring[s].live) {
            tb376fcA825PtPoolUnmapRange4k(&pool, gfxL0, ring[s].va, ring[s].sz, mockFlush);
            tb376fcA825PtPoolCommitTlbFlush(&pool);
            ring[s].live = false;
        }
    }
    assertInvariant(pool);
    assert(cumBytes >= (UINT64_C(32) << 30));
    assert(pool.reclaimedTotal >= 45000u);
    assert(pool.reusedTotal >= 45000u);
    assert(peakBump < 512u);
    // Zero L3 pages remain live after full drain (every allocated page in pool is L0/L1/L2)
    for (uint32_t i = 0; i < pool.bumpPages; ++i) {
        assert(livePte[i] == 0u);
        assert(parentL2[i] == kA825PtFreeNone);
    }
    std::printf(
        "PASS: ptPool 50000 cycles cum=%.2fGiB peakUsed=%u/%u peakBump=%u reclaimed=%u reused=%u free=%u flushes=%llu\n",
        static_cast<double>(cumBytes) / static_cast<double>(UINT64_C(1) << 30),
        peakUsed, kPages, peakBump, pool.reclaimedTotal, pool.reusedTotal, pool.freeCount,
        static_cast<unsigned long long>(gFlushCalls));
    return 0;
}
