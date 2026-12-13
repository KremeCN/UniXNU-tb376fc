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

    // 5. Fence wait timeout clamp: UINT64_MAX & 32-bit-multiple huge ns MUST clamp to 5000 ms (never wrap to 0 ms!)
    assert(tb376fcA825ClampWaitTimeoutMs(0ull) == 0u);
    assert(tb376fcA825ClampWaitTimeoutMs(1ull) == 1u);
    assert(tb376fcA825ClampWaitTimeoutMs(1000000ull) == 1u);
    assert(tb376fcA825ClampWaitTimeoutMs(1000001ull) == 2u);
    assert(tb376fcA825ClampWaitTimeoutMs(UINT64_C(4999999999)) == 5000u);
    assert(tb376fcA825ClampWaitTimeoutMs(UINT64_C(5000000000)) == 5000u);
    assert(tb376fcA825ClampWaitTimeoutMs(UINT64_C(0x100000000) * UINT64_C(1000000)) == 5000u);
    assert(tb376fcA825ClampWaitTimeoutMs(UINT64_MAX) == 5000u);

    // 6. Wrap-safe fence predicates & handle-verified busyClean decrement guard
    assert(!tb376fcA825FenceNeedsWait(10u, 0u));
    assert(!tb376fcA825FenceNeedsWait(10u, 10u));
    assert(!tb376fcA825FenceNeedsWait(11u, 10u));
    assert(tb376fcA825FenceNeedsWait(9u, 10u));
    assert(tb376fcA825FenceNeedsWait(0xFFFFFFFFu, 1u));
    assert(!tb376fcA825FenceNeedsWait(1u, 0xFFFFFFFFu));
    assert(tb376fcA825FenceReached(10u, 0u));
    assert(tb376fcA825FenceReached(10u, 10u));
    assert(!tb376fcA825FenceReached(0xFFFFFFFFu, 1u));
    assert(tb376fcA825FenceReached(1u, 0xFFFFFFFFu));
    assert(!tb376fcA825FenceIsNewer(10u, 10u));
    assert(tb376fcA825FenceIsNewer(11u, 10u));
    assert(!tb376fcA825FenceIsNewer(9u, 10u));
    assert(tb376fcA825FenceIsNewer(1u, 0xFFFFFFFFu));
    assert(!tb376fcA825FenceIsNewer(0xFFFFFFFFu, 1u));
    assert(tb376fcA825FenceUnretired(10u, 10u) == 0u);
    assert(tb376fcA825FenceUnretired(11u, 10u) == 0u);
    assert(tb376fcA825FenceUnretired(0xFFFFFFFEu, 2u) == 4u);
    assert(tb376fcA825FenceUnretired(2u, 0xFFFFFFFEu) == 0u);
    assert(tb376fcA825CanDecrementBusyClean(true, 0x100000001ull, 0x100000001ull, 1u));
    assert(!tb376fcA825CanDecrementBusyClean(false, 0x100000001ull, 0x100000001ull, 1u));
    assert(!tb376fcA825CanDecrementBusyClean(true, 0x200000001ull, 0x100000001ull, 1u));
    assert(!tb376fcA825CanDecrementBusyClean(true, 0x100000001ull, 0x100000001ull, 0u));

    // 6b. Dekker cache-export entry clears cacheReady BEFORE observing pullBusy
    {
        volatile uint32_t ready = 4096u;
        volatile uint32_t busy = 0u;
        assert(tb376fcA825CacheExportBegin(&ready, &busy));
        assert(ready == 0u);
        ready = 4096u;
        busy = 1u;
        assert(!tb376fcA825CacheExportBegin(&ready, &busy));
        assert(ready == 0u);
        assert(!tb376fcA825CacheExportBegin(nullptr, &busy));
        assert(!tb376fcA825CacheExportBegin(&ready, nullptr));
    }

    // 7. Scanout present request validator: reject 32-bit width*4 wrap, oversized dims, and unbounded reqBytes
    uint64_t srcBytes = 0ull;
    assert(tb376fcA825ValidatePresentRequest(
               0x100000ull, 3504u, 2190u, 3504u * 4u, 0ull,
               3504u, 2190u, TB376FC_A825_MAX_BO_BYTES, &srcBytes) == TB376FC_A825_OK);
    assert(srcBytes == static_cast<uint64_t>(3504u) * 2190u * 4ull);
    // 32-bit width*4 wrap: 0x40000001 * 4 wraps to 4 in uint32_t -> MUST be rejected!
    assert(tb376fcA825ValidatePresentRequest(
               0x100000ull, 0x40000001u, 1u, 16u, 0ull,
               0xFFFFFFFFu, 2190u, TB376FC_A825_MAX_BO_BYTES, &srcBytes) == TB376FC_A825_ERR_ARG);
    // Oversized dimensions beyond scanout bounds MUST be rejected!
    assert(tb376fcA825ValidatePresentRequest(
               0x100000ull, 3505u, 2190u, 3505u * 4u, 0ull,
               3504u, 2190u, TB376FC_A825_MAX_BO_BYTES, &srcBytes) == TB376FC_A825_ERR_ARG);
    // Unbounded reqBytes (> maxSrcBytes) MUST be rejected!
    assert(tb376fcA825ValidatePresentRequest(
               0x100000ull, 64u, 64u, 256u, TB376FC_A825_MAX_BO_BYTES + 4096ull,
               3504u, 2190u, TB376FC_A825_MAX_BO_BYTES, &srcBytes) == TB376FC_A825_ERR_BOUNDS);
    assert(tb376fcA825ValidatePresentRequest(
               0ull, 64u, 64u, 256u, 0ull,
               3504u, 2190u, TB376FC_A825_MAX_BO_BYTES, &srcBytes) == TB376FC_A825_ERR_ARG);

    // 8. AGXAccelerator NativeSandboxGrantProcess allowlist (16-char proc_selfname parity)
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "UVCAssistant"));
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "cameracaptured"));
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "Camera"));
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "Photo Booth"));
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "PhotoBooth"));
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "Magnifier"));
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "BarcodeScanner"));
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "VTEncoderXPCService"));
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "VTDecoderXPCService"));
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "mediaserverd"));
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "avconferenced"));
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "backboardd"));
    assert(tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "SpringBoard"));
    assert(!tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "UVC"));
    assert(!tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "UVCAssistant2"));
    assert(!tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "Camera2"));
    assert(!tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, "UnknownDaemon"));
    assert(!tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, ""));
    assert(!tb376fcA825SandboxGrantAllowsProc(kTb376fcA825NativeSandboxGrantProcesses, nullptr));
    assert(!tb376fcA825SandboxGrantAllowsProc(nullptr, "UVCAssistant"));

    // 9. wait_fence timeout teardown guard: never dereference unmapped smmuBase / freed gfxBuf or scratch
    volatile uint32_t dummyScratch = 0u;
    uint8_t dummyGfx = 0u;
    assert(tb376fcA825WaitFenceTimeoutCanInspect(true, 0x1000u, &dummyGfx, &dummyScratch));
    assert(!tb376fcA825WaitFenceTimeoutCanInspect(false, 0x1000u, &dummyGfx, &dummyScratch));
    assert(!tb376fcA825WaitFenceTimeoutCanInspect(true, 0u, &dummyGfx, &dummyScratch));
    assert(!tb376fcA825WaitFenceTimeoutCanInspect(true, 0x1000u, nullptr, &dummyScratch));
    assert(!tb376fcA825WaitFenceTimeoutCanInspect(true, 0x1000u, &dummyGfx, nullptr));

    std::printf("PASS: KMD Guard (64 disjoint VA windows, UCHE_TRAP skip, cross-slot/iova0 reject, fault-recovery gate, timeout clamp, busyClean/fence/present/sandbox-grant/teardown guards) ASan+UBSan\n");
    return 0;
}
