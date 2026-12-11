// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstdint>
#include <cstdio>
#include "Tb376fcAdreno825Internal.h"

int main() {
    // 1. All 64 client VA windows: valid, pairwise disjoint, never overlap GMEM or UCHE_TRAP_BASE!
    uint64_t starts[64]{}, sizes[64]{};
    uint64_t badS = 0, badZ = 0;
    assert(!tb376fcA825ClientVaWindow(0u, &badS, &badZ));
    assert(!tb376fcA825ClientVaWindow(65u, &badS, &badZ));
    for (uint32_t cid = 1u; cid <= 64u; ++cid) {
        assert(tb376fcA825ClientVaWindow(cid, &starts[cid - 1u], &sizes[cid - 1u]));
        const uint64_t lo = starts[cid - 1u];
        const uint64_t hi = lo + sizes[cid - 1u];
        assert(lo >= UINT64_C(0x10000000));
        assert(hi > lo);
        // Must never overlap GMEM [0x04000000, 0x04400000) or UCHE_TRAP_BASE [0x1fffffffff000, 0x200000000000)
        assert(!(lo < UINT64_C(0x04400000) && UINT64_C(0x04000000) < hi));
        assert(!(lo < UINT64_C(0x0002000000000000) && UINT64_C(0x0001fffffffff000) < hi));
        // Valid BO at start and end of client's own window
        assert(tb376fcA825CheckClientBoMapIova(cid, lo, 4096u) == TB376FC_A825_OK);
        assert(tb376fcA825CheckClientBoMapIova(cid, hi - 4096u, 4096u) == TB376FC_A825_OK);
        // Overflow past end of client's window MUST fail
        assert(tb376fcA825CheckClientBoMapIova(cid, hi - 4096u, 8192u) == TB376FC_A825_ERR_BOUNDS);
        for (uint32_t j = 0u; j + 1u < cid; ++j) {
            const uint64_t olo = starts[j];
            const uint64_t ohi = olo + sizes[j];
            assert(!(lo < ohi && olo < hi));
        }
    }

    // 2. Exact Customize-churn cross-client collision MUST be rejected!
    //    Client 2 trying to map into Client 1's window (stale physical_device->va_start bug)
    assert(tb376fcA825CheckClientBoMapIova(2u, starts[0], 0x10000u) == TB376FC_A825_ERR_BOUNDS);
    assert(tb376fcA825CheckClientBoMapIova(1u, starts[1], 0x10000u) == TB376FC_A825_ERR_BOUNDS);
    //    iova == 0, UCHE_TRAP_BASE, GMEM MUST all be rejected!
    assert(tb376fcA825CheckBoMapIova(0ull, 4096u) == TB376FC_A825_ERR_ARG);
    assert(tb376fcA825CheckBoMapIova(UINT64_C(0x0001fffffffff000), 4096u) == TB376FC_A825_ERR_BOUNDS);
    assert(tb376fcA825CheckBoMapIova(UINT64_C(0x04000000), 4096u) == TB376FC_A825_ERR_BOUNDS);
    assert(tb376fcA825CheckClientBoMapIova(1u, 0ull, 4096u) == TB376FC_A825_ERR_ARG);

    // 3. Submit IB validator: iova==0, zero handle, cross-slot IB, out-of-BO IB MUST fail!
    const uint64_t bo1 = starts[0] + 0x100000ull;
    const uint64_t bo2 = starts[1] + 0x100000ull;
    assert(tb376fcA825CheckSubmitIb(1u, bo1, 0x10000u, 0x1000000001ull, bo1, 64u) == TB376FC_A825_OK);
    assert(tb376fcA825CheckSubmitIb(1u, bo1, 0x10000u, 0x1000000001ull, 0ull, 64u) == TB376FC_A825_ERR_ARG);
    assert(tb376fcA825CheckSubmitIb(1u, bo1, 0x10000u, 0ull, bo1, 64u) == TB376FC_A825_ERR_ARG);
    assert(tb376fcA825CheckSubmitIb(1u, bo1, 0x10000u, 0x1000000001ull, bo1 + 0x10000u, 4u) == TB376FC_A825_ERR_BOUNDS);
    assert(tb376fcA825CheckSubmitIb(1u, bo2, 0x10000u, 0x1000000001ull, bo2, 64u) == TB376FC_A825_ERR_BOUNDS);
    assert(tb376fcA825CheckSubmitIb(0u, 0ull, 0ull, 0ull, 0x150000ull, 16u) == TB376FC_A825_OK);
    assert(tb376fcA825CheckSubmitIb(0u, 0ull, 0ull, 0ull, 0ull, 16u) == TB376FC_A825_ERR_ARG);

    // 4. Fault recovery decision predicate
    // Clean short Vulkan poll -> NEVER reset!
    assert(!tb376fcA825ShouldRecoverFault(16u, 100u, 120u, 0u, 0u, 0u, 0x400u));
    // Clean ring that already caught up -> NEVER reset!
    assert(!tb376fcA825ShouldRecoverFault(1000u, 120u, 120u, 0u, 0u, 0u, 0x400u));
    // Live freeze signature: SWFAULTBV (0x20000), BV OPCODEERROR (0x100), CB0 TF (0x402) -> RECOVER!
    assert(tb376fcA825ShouldRecoverFault(1000u, 7465u, 2612u, 0x20000u, 0u, 0x100u, 0x402u));
    assert(tb376fcA825ShouldRecoverFault(16u, 100u, 120u, 0u, 0u, 0u, 0x402u));
    assert(tb376fcA825ShouldRecoverFault(1000u, 100u, 120u, 0u, 0u, 0u, 0x400u));

    std::printf("PASS: Stage 0C KMD Guard (64 disjoint VA windows, UCHE_TRAP skip, cross-slot/iova0 reject, fault-recovery gate) ASan+UBSan\n");
    return 0;
}
