// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstdint>
#include <cstdio>
#include "Tb376fcAdreno825Internal.h"

// Mirror of exact pmap_batch_set_cache_attributes_internal Pass-1 predicate (arm/memory_types.h)
static bool pmap_batch_needs_flush(unsigned prev, unsigned next) {
    constexpr unsigned COPYBACK   = 0x02u; // VM_WIMG_DEFAULT == VM_WIMG_COPYBACK
    constexpr unsigned INNERWBACK = 0x12u;
    constexpr unsigned WTHRU      = 0x0bu;
    constexpr unsigned RT         = 0x16u;
    if (next == RT && prev != RT) return true;
    if (prev != next) {
        if (prev == COPYBACK) return true;
        if (prev == INNERWBACK && next != COPYBACK) return true;
        if (prev == WTHRU && next != COPYBACK && next != INNERWBACK) return true;
    }
    return false;
}

int main() {
    // 1. Exhaustive attribute index matrix for tb376fcA825CalcImportAttrIdx
    for (int isImp = 0; isImp <= 1; ++isImp) {
        for (int isScan = 0; isScan <= 1; ++isScan) {
            for (uint32_t wb = 0; wb <= 1; ++wb) {
                for (int mPool = 0; mPool <= 1; ++mPool) {
                    for (int lImp = 0; lImp <= 1; ++lImp) {
                        const uint32_t a = tb376fcA825CalcImportAttrIdx(
                            isImp != 0, isScan != 0, wb, mPool != 0, lImp != 0);
                        if (isScan) {
                            assert(a == 1u);
                        } else if (wb != 0u) {
                            assert(a == 0u);
                        } else if (!isImp) {
                            assert(a == (mPool ? 2u : 1u));
                        } else {
                            assert(a != 0u);
                            assert(a == ((mPool && lImp) ? 2u : 1u));
                        }
                    }
                }
            }
        }
    }

    // 2. tb376fcA825PageAlignRange & MatchImportRange
    uint64_t aAddr = 0, aBytes = 0, subOff = 9999u;
    const uint64_t maxBo = UINT64_C(256) << 20;
    assert(tb376fcA825PageAlignRange(0x100000000ULL, 30695424ULL, maxBo, &aAddr, &aBytes));
    assert(aAddr == 0x100000000ULL && aBytes == 30695424ULL);
    assert(tb376fcA825PageAlignRange(0x100000fffULL, 2ULL, maxBo, &aAddr, &aBytes));
    assert(aAddr == 0x100000000ULL && aBytes == 8192ULL);
    assert(!tb376fcA825PageAlignRange(UINT64_MAX - 100ULL, 200ULL, maxBo, &aAddr, &aBytes));
    assert(tb376fcA825MatchImportRange(0x200000000ULL, 0x100000ULL, 0x200010000ULL, 0x20000ULL, &subOff));
    assert(subOff == 0x10000ULL);
    assert(!tb376fcA825MatchImportRange(0x200000000ULL, 0x100000ULL, 0x2000f0000ULL, 0x20000ULL, &subOff));

    // 3. pmap_batch_set_cache_attributes_internal WIMG transition truth table
    constexpr unsigned DEFAULT    = 0x02u;
    constexpr unsigned INNERWBACK = 0x12u;
    constexpr unsigned WTHRU      = 0x0bu;
    constexpr unsigned WCOMB      = 0x06u;
    constexpr unsigned IO         = 0x07u;
    constexpr unsigned POSTED     = 0x27u;
    constexpr unsigned RT         = 0x16u;
    // WebKit IOSurface allocation: WB -> WCOMB MUST flush!
    assert(pmap_batch_needs_flush(DEFAULT, WCOMB));
    assert(pmap_batch_needs_flush(DEFAULT, IO));
    assert(pmap_batch_needs_flush(DEFAULT, POSTED));
    assert(pmap_batch_needs_flush(DEFAULT, RT));
    assert(pmap_batch_needs_flush(INNERWBACK, WCOMB));
    assert(pmap_batch_needs_flush(WTHRU, WCOMB));
    // No-op & return-to-WB MUST NOT waste flushes!
    assert(!pmap_batch_needs_flush(DEFAULT, DEFAULT));
    assert(!pmap_batch_needs_flush(WCOMB, WCOMB));
    assert(!pmap_batch_needs_flush(WCOMB, DEFAULT));
    assert(!pmap_batch_needs_flush(IO, DEFAULT));
    assert(!pmap_batch_needs_flush(WTHRU, DEFAULT));
    assert(!pmap_batch_needs_flush(WTHRU, INNERWBACK));
    assert(!pmap_batch_needs_flush(INNERWBACK, DEFAULT));

    // 4. Graveyard reap safety (never unmap in-flight or two-phase reserved BO) & wait_fence fault gate
    assert(!tb376fcA825GraveEntryCanReap(true, 4688u, 4689u, true));   // in-flight while started -> MUST NOT unmap!
    assert(tb376fcA825GraveEntryCanReap(true, 4689u, 4689u, true));    // retired + committed -> safe to unmap!
    assert(tb376fcA825GraveEntryCanReap(true, 4695u, 4689u, true));    // past retired + committed -> safe!
    assert(tb376fcA825GraveEntryCanReap(true, 1u, 0xFFFFFFFFu, true)); // wrap-safe retired -> safe!
    assert(!tb376fcA825GraveEntryCanReap(true, 0xFFFFFFFFu, 1u, true));// wrap-safe in-flight -> MUST NOT unmap!
    assert(tb376fcA825GraveEntryCanReap(false, 4688u, 4689u, true));   // shutdown teardown + committed -> safe!
    // Two-phase reserved entry (hasDesc=false) MUST NEVER be reaped before commit attaches desc!
    assert(!tb376fcA825GraveEntryCanReap(true, 4689u, 4689u, false));
    assert(!tb376fcA825GraveEntryCanReap(true, 9999u, 4689u, false));
    assert(!tb376fcA825GraveEntryCanReap(false, 9999u, 4689u, false));

    // Two-phase graveyard range overlap checks (prevents concurrent BoMap from reusing reserved IOVA)
    assert(tb376fcA825GraveRangeOverlaps(0x20000000ull, 0x10000ull, 0x20000000ull, 0x10000ull));
    assert(tb376fcA825GraveRangeOverlaps(0x20000000ull, 0x10000ull, 0x2000f000ull, 0x10000ull));
    assert(!tb376fcA825GraveRangeOverlaps(0x20000000ull, 0x10000ull, 0x20010000ull, 0x10000ull));
    assert(!tb376fcA825GraveRangeOverlaps(0x20010000ull, 0x10000ull, 0x20000000ull, 0x10000ull));
    assert(!tb376fcA825GraveRangeOverlaps(0x20000000ull, 0ull, 0x20000000ull, 0x10000ull));
    assert(tb376fcA825GraveRangeOverlaps(UINT64_MAX - 0x100ull, 0x1000ull, 0x20000000ull, 0x1000ull));

    // Deferred graveyard commit FSM: saturation reap+retry, full fence wait, and never-unmap-unretired pin gate
    assert(tb376fcA825DecideGraveCommit(false, true, true, 512u, 512u, false, false) == kA825GraveCommitCompleteOnly);
    assert(tb376fcA825DecideGraveCommit(false, false, false, 0u, 512u, false, false) == kA825GraveCommitCompleteOnly);
    assert(tb376fcA825DecideGraveCommit(true, false, true, 512u, 512u, false, false) == kA825GraveCommitUnmapRelease);
    assert(tb376fcA825DecideGraveCommit(true, true, true, 512u, 512u, false, false) == kA825GraveCommitAttachReserved);
    assert(tb376fcA825DecideGraveCommit(true, true, false, 511u, 512u, false, false) == kA825GraveCommitInsertDirect);
    assert(tb376fcA825DecideGraveCommit(true, true, false, 512u, 512u, false, false) == kA825GraveCommitReapAndRetry);
    assert(tb376fcA825DecideGraveCommit(true, true, false, 511u, 512u, true, false) == kA825GraveCommitInsertDirect);
    assert(tb376fcA825DecideGraveCommit(true, true, false, 512u, 512u, true, false) == kA825GraveCommitWaitFullFence);
    assert(tb376fcA825DecideGraveCommit(true, false, false, 512u, 512u, true, true) == kA825GraveCommitUnmapRelease);
    assert(tb376fcA825DecideGraveCommit(true, true, false, 511u, 512u, true, true) == kA825GraveCommitInsertDirect);
    assert(tb376fcA825DecideGraveCommit(true, true, false, 512u, 512u, true, true) == kA825GraveCommitPinUnretired);
    // Session-generation & vanished-reservation guard across GPU stop+restart:
    // - Matching session with live reserved slot behaves normally (attach or unmap).
    assert(tb376fcA825DecideGraveCommitForSession(true, 2u, 2u, 7u, true, true, 10u, 512u, false, false) == kA825GraveCommitAttachReserved);
    assert(tb376fcA825DecideGraveCommitForSession(true, 2u, 2u, 7u, false, true, 10u, 512u, false, false) == kA825GraveCommitUnmapRelease);
    // - Stop+restart (sessionGen advanced 1 -> 2): NEVER unmap or insert into new session's gfxL0/grave[]!
    assert(tb376fcA825DecideGraveCommitForSession(true, 2u, 1u, 7u, false, false, 0u, 512u, false, false) == kA825GraveCommitCompleteOnly);
    assert(tb376fcA825DecideGraveCommitForSession(true, 2u, 1u, 7u, true, false, 0u, 512u, false, false) == kA825GraveCommitCompleteOnly);
    assert(tb376fcA825DecideGraveCommitForSession(true, 2u, 1u, 0u, false, false, 0u, 512u, false, false) == kA825GraveCommitCompleteOnly);
    assert(tb376fcA825DecideGraveCommitForSession(true, 2u, 1u, 0u, true, false, 0u, 512u, false, false) == kA825GraveCommitCompleteOnly);
    // - Vanished reserved slot (graveToken != 0 && !hasReservedSlot) ALWAYS completes without touching gfxL0/grave[].
    assert(tb376fcA825DecideGraveCommitForSession(true, 2u, 2u, 7u, false, false, 0u, 512u, false, false) == kA825GraveCommitCompleteOnly);
    assert(tb376fcA825DecideGraveCommitForSession(true, 2u, 2u, 7u, true, false, 0u, 512u, false, false) == kA825GraveCommitCompleteOnly);
    auto isRealFenceFault = [](uint32_t timeoutMs, uint32_t cb0Fsr) -> bool {
        return (timeoutMs >= 1000u) || ((cb0Fsr & ~0x400u) != 0u);
    };
    assert(!isRealFenceFault(16u, 0x400u));      // bounded 16ms Vulkan poll, clean SMMU -> NOT a fault!
    assert(!isRealFenceFault(250u, 0x400u));     // bounded 250ms poll, clean SMMU -> NOT a fault!
    assert(isRealFenceFault(1000u, 0x400u));     // >= 1s genuine hang -> real fault!
    assert(isRealFenceFault(16u, 0x402u));       // real SMMU translation fault even on short wait -> real fault!

    // 5. Bug 3: Overflow cache caps (8 slots, 16..128 MiB single, <= 512 MiB total) & low-pool graveyard reap
    static_assert(kA825MaxOverflow == 8u, "expected 8 overflow slots");
    static_assert(kA825OverflowMaxSingleBytes == (128ull << 20), "expected 128 MiB single overflow cap");
    static_assert(kA825OverflowMaxTotalBytes == (512ull << 20), "expected 512 MiB total overflow cap");
    assert(!tb376fcA825CanParkOverflow(15ull << 20, 0u, 0ull));            // < 16 MiB rejected
    assert(tb376fcA825CanParkOverflow(16ull << 20, 0u, 0ull));             // 16 MiB min accepted
    assert(tb376fcA825CanParkOverflow(64ull << 20, 0u, 0ull));             // 64 MiB prewarm accepted
    assert(tb376fcA825CanParkOverflow(80ull << 20, 1u, 64ull << 20));      // 80 MiB prewarm accepted
    assert(tb376fcA825CanParkOverflow(128ull << 20, 3u, 384ull << 20));    // exact 512 MiB total accepted
    assert(!tb376fcA825CanParkOverflow(128ull << 20, 4u, 385ull << 20));   // > 512 MiB total rejected
    assert(!tb376fcA825CanParkOverflow(129ull << 20, 0u, 0ull));           // > 128 MiB single rejected
    assert(!tb376fcA825CanParkOverflow(64ull << 20, 8u, 256ull << 20));    // slot cap 8 rejected
    assert(!tb376fcA825CanParkOverflow(64ull << 20, 0u, UINT64_MAX - 10)); // uint64 overflow-safe
    assert(!tb376fcA825ShouldReapGraveInline(1u, true, 0u, 0ull, 21u << 10));         // empty graveyard
    assert(!tb376fcA825ShouldReapGraveInline(1u, true, 4u, 16ull << 20, 500u << 10)); // healthy pool -> defer to IRQ
    assert(tb376fcA825ShouldReapGraveInline(1u, true, 1u, 4ull << 20, 127u << 10));   // tight pool < 128 MiB -> reap inline!
    assert(!tb376fcA825ShouldReapGraveInline(1u, true, 1u, 4ull << 20, 128u << 10));  // exact 128 MiB -> defer
    assert(tb376fcA825ShouldReapGraveInline(1u, true, 32u, 4ull << 20, 500u << 10));  // high count -> reap inline
    assert(tb376fcA825ShouldReapGraveInline(1u, true, 1u, 64ull << 20, 500u << 10));  // high bytes -> reap inline

    // 6. NativeAdrenoABI Query MemoryPressure hysteresis + RequireUncached BoMap probe
    // Hard SM8735P invariant: ImportRwCoherent (128) MUST NEVER be advertised!
    const uint32_t qNoPress = tb376fcA825BuildQueryFlags(false);
    const uint32_t qPress   = tb376fcA825BuildQueryFlags(true);
    assert(qNoPress == (kA825AbiParamsHostImport | kA825AbiParamsImportUncachedProbe));
    assert(qPress == (kA825AbiParamsHostImport | kA825AbiParamsMemoryPressure | kA825AbiParamsImportUncachedProbe));
    assert((qNoPress & kA825AbiParamsImportRwCoherent) == 0u);
    assert((qPress & kA825AbiParamsImportRwCoherent) == 0u);

    // 2-bit pool pressure state machine (2686 MiB total pool -> low < 256 MiB, clear >= 384 MiB)
    constexpr uint32_t kPoolTotKiB = 2686u << 10;
    uint8_t pSt = 0u;
    // Healthy pool stays clear
    pSt = tb376fcA825StepPoolPressure(pSt, true, kPoolTotKiB, 1500u << 10, false, false);
    assert(pSt == 0u);
    // Exact 256 MiB boundary stays clear
    pSt = tb376fcA825StepPoolPressure(pSt, true, kPoolTotKiB, 256u << 10, false, false);
    assert(pSt == 0u);
    // Dropping below 256 MiB asserts LowWater
    pSt = tb376fcA825StepPoolPressure(pSt, true, kPoolTotKiB, 255u << 10, false, false);
    assert(pSt == kA825PressureBitLowWater);
    // Hysteresis holds between 256 MiB and 383 MiB even after successful alloc
    pSt = tb376fcA825StepPoolPressure(pSt, true, kPoolTotKiB, 300u << 10, false, true);
    assert(pSt == kA825PressureBitLowWater);
    pSt = tb376fcA825StepPoolPressure(pSt, true, kPoolTotKiB, 383u << 10, false, false);
    assert(pSt == kA825PressureBitLowWater);
    // Reaching 384 MiB clears LowWater immediately on Query
    pSt = tb376fcA825StepPoolPressure(pSt, true, kPoolTotKiB, 384u << 10, false, false);
    assert(pSt == 0u);
    // Fragmentation fallback at high free (500 MiB) sets Fallback latch and holds across Query until alloc succeeds
    pSt = tb376fcA825StepPoolPressure(pSt, true, kPoolTotKiB, 500u << 10, true, false);
    assert(pSt == kA825PressureBitFallback);
    pSt = tb376fcA825StepPoolPressure(pSt, true, kPoolTotKiB, 500u << 10, false, false);
    assert(pSt == kA825PressureBitFallback);
    pSt = tb376fcA825StepPoolPressure(pSt, true, kPoolTotKiB, 500u << 10, false, true);
    assert(pSt == 0u);
    // Combined exhaustion fallback at 10 MiB sets both bits; alloc success at 200 MiB clears Fallback only
    pSt = tb376fcA825StepPoolPressure(0u, true, kPoolTotKiB, 10u << 10, true, false);
    assert(pSt == (kA825PressureBitLowWater | kA825PressureBitFallback));
    pSt = tb376fcA825StepPoolPressure(pSt, true, kPoolTotKiB, 200u << 10, false, true);
    assert(pSt == kA825PressureBitLowWater);
    pSt = tb376fcA825StepPoolPressure(pSt, true, kPoolTotKiB, 400u << 10, false, false);
    assert(pSt == 0u);
    // Small pool clamp (128 MiB -> clear=64 MiB, low=32 MiB) and disabled pool behavior
    assert(tb376fcA825StepPoolPressure(0u, true, 128u << 10, 31u << 10, false, false) == kA825PressureBitLowWater);
    assert(tb376fcA825StepPoolPressure(kA825PressureBitLowWater, true, 128u << 10, 64u << 10, false, false) == 0u);
    assert(tb376fcA825StepPoolPressure(kA825PressureBitLowWater, false, 0u, 0u, false, false) == 0u);
    assert(tb376fcA825StepPoolPressure(0u, false, 0u, 0u, true, false) == kA825PressureBitFallback);
    assert(tb376fcA825StepPoolPressure(kA825PressureBitFallback, false, 0u, 0u, false, true) == 0u);

    // BoMap request validation & NativeAdrenoMapFlagRequireUncached probe matrix
    assert(tb376fcA825ValidateBoMapRequest(1u, 0u, 2u, 0u) == kA825BoMapProbeOk);
    assert(tb376fcA825ValidateBoMapRequest(3u, 0u, 2u, 0u) == kA825BoMapProbeOk);
    assert(tb376fcA825ValidateBoMapRequest(3u, 1u, 3u, 0u) == kA825BoMapProbeOk);
    assert(tb376fcA825ValidateBoMapRequest(0u, 0u, 2u, 0u) == kA825BoMapProbeBadArg);
    assert(tb376fcA825ValidateBoMapRequest(2u, 0u, 2u, 0u) == kA825BoMapProbeBadArg);
    assert(tb376fcA825ValidateBoMapRequest(4u, 0u, 2u, 0u) == kA825BoMapProbeBadArg);
    assert(tb376fcA825ValidateBoMapRequest(3u, 2u, 2u, 0u) == kA825BoMapProbeBadArg);
    assert(tb376fcA825ValidateBoMapRequest(3u, 0u, 0u, 0u) == kA825BoMapProbeBadArg);
    assert(tb376fcA825ValidateBoMapRequest(3u, 0u, 1u, 0u) == kA825BoMapProbeBadArg);
    assert(tb376fcA825ValidateBoMapRequest(3u, 0u, 4u, 0u) == kA825BoMapProbeBadArg);
    assert(tb376fcA825ValidateBoMapRequest(3u, 0u, 2u, 2u) == kA825BoMapProbeBadArg);
    assert(tb376fcA825ValidateBoMapRequest(3u, 0u, 2u, 0xffu) == kA825BoMapProbeBadArg);

    // RequireUncached probe: succeeds iff imported RW non-coherent outer-shareable AND ownerUncached==true
    assert(tb376fcA825CheckBoMapRequireUncached(true, false, true, 3u, 0u, 2u, kA825AbiMapFlagRequireUncached) == kA825BoMapProbeOk);
    assert(tb376fcA825CheckBoMapRequireUncached(true, false, false, 3u, 0u, 2u, kA825AbiMapFlagRequireUncached) == kA825BoMapProbeUnsupported);
    assert(tb376fcA825CheckBoMapRequireUncached(false, false, true, 3u, 0u, 2u, kA825AbiMapFlagRequireUncached) == kA825BoMapProbeBadArg);
    assert(tb376fcA825CheckBoMapRequireUncached(true, true, true, 3u, 0u, 2u, kA825AbiMapFlagRequireUncached) == kA825BoMapProbeBadArg);
    assert(tb376fcA825CheckBoMapRequireUncached(true, false, true, 1u, 0u, 2u, kA825AbiMapFlagRequireUncached) == kA825BoMapProbeBadArg);
    assert(tb376fcA825CheckBoMapRequireUncached(true, false, true, 3u, 1u, 2u, kA825AbiMapFlagRequireUncached) == kA825BoMapProbeBadArg);
    assert(tb376fcA825CheckBoMapRequireUncached(true, false, true, 3u, 0u, 3u, kA825AbiMapFlagRequireUncached) == kA825BoMapProbeBadArg);
    // Normal map (reserved=0) still passes regardless of ownerUncached / import status
    assert(tb376fcA825CheckBoMapRequireUncached(true, false, false, 3u, 0u, 2u, 0u) == kA825BoMapProbeOk);
    assert(tb376fcA825CheckBoMapRequireUncached(false, false, false, 3u, 0u, 2u, 0u) == kA825BoMapProbeOk);

    // 5. LLCC DPU scanout marker (tb376fc_a825_mark_dpu_scanout_llcc_pa pure-core):
    //    clears hasCacheable so 0x7102 becomes a no-op while preserving GPU PTE attrIdx=2 (WBWA-LLCC)!
    {
        uint64_t scanTbl[kA825MaxDpuScanPa0] = {};
        uint32_t scanCnt = 0u;
        const uint64_t paScan2 = 0x8cca44000ull; // Scanout #2 (30.8 MB, hc=1)
        const uint64_t paScan1 = 0x8cbe65000ull; // Scanout #1 (WCOMB, hc=0)
        const uint64_t paExtDp = 0x8d0000000ull; // External DP NC scanout

        // Invalid (zero / unaligned) PA rejected cleanly
        assert(!tb376fcA825RecordDpuScanLlccPa0(scanTbl, &scanCnt, 0ull));
        assert(!tb376fcA825RecordDpuScanLlccPa0(scanTbl, &scanCnt, paScan2 | 1ull));
        assert(!tb376fcA825RecordDpuScanLlccPa0(scanTbl, &scanCnt, paScan2 | 0x800ull));
        assert(tb376fcA825LookupDpuScanMode(scanTbl, scanCnt, paScan2) == kA825DpuScanNone);
        assert(tb376fcA825LookupDpuScanMode(scanTbl, scanCnt, paScan2 | 1ull) == kA825DpuScanNone);

        // 5a. Import-then-mark on Scanout #2 (hc=1, attr=2):
        //     initially 0x7102 would flush; after LLCC mark, ONE initial flush is requested,
        //     hasCacheable clears, isDpuScanout sets, attrIdx stays 2 (LLCC), and 0x7102 skips!
        bool boHasCacheable = true;
        bool boCacheableDram = true;
        bool boCoherent = false;
        bool boIsDpuScanout = false;
        bool removedCache = false;
        uint32_t mappedAttr = tb376fcA825CalcImportAttrIdx(true, false, 0u, true, true);
        assert(mappedAttr == 2u);
        assert(tb376fcA825CleanImportBoHitNeedsFlush(boHasCacheable));

        assert(tb376fcA825RecordDpuScanLlccPa0(scanTbl, &scanCnt, paScan2));
        assert(scanCnt == 1u);
        assert(!tb376fcA825RecordDpuScanLlccPa0(scanTbl, &scanCnt, paScan2)); // dedup
        assert(tb376fcA825LookupDpuScanMode(scanTbl, scanCnt, paScan2) == kA825DpuScanLlcc);
        assert(!tb376fcA825HasDpuScanPa0(scanTbl, scanCnt, paScan2));        // NOT NC!

        const bool needInitialFlush = tb376fcA825ApplyDpuScanoutLlccToBo(
            &boHasCacheable, &boCacheableDram, &boCoherent, &boIsDpuScanout, &removedCache);
        assert(needInitialFlush);
        assert(removedCache);
        assert(!boHasCacheable && !boCacheableDram && !boCoherent && boIsDpuScanout);
        // Subsequent 0x7102 submits on Scanout #2 are now zero-cost no-ops!
        assert(!tb376fcA825CleanImportBoHitNeedsFlush(boHasCacheable));
        // Remapping Scanout #2 keeps GPU PTE attrIdx=2 (WBWA-LLCC), NEVER downgraded to NC!
        const bool isNcRemap = (tb376fcA825LookupDpuScanMode(scanTbl, scanCnt, paScan2) == kA825DpuScanNc);
        assert(!isNcRemap);
        assert(tb376fcA825CalcImportAttrIdx(true, isNcRemap, 0u, true, true) == 2u);
        assert(mappedAttr == 2u);

        // 5b. Import-then-mark on WCOMB Scanout #1 (hc=0): 0 initial flush needed, attrIdx=2 preserved!
        bool s1Hc = false, s1Cd = false, s1Coh = false, s1Scan = false, s1Rem = true;
        assert(tb376fcA825RecordDpuScanLlccPa0(scanTbl, &scanCnt, paScan1));
        const bool s1Flush = tb376fcA825ApplyDpuScanoutLlccToBo(&s1Hc, &s1Cd, &s1Coh, &s1Scan, &s1Rem);
        assert(!s1Flush && !s1Rem && !s1Hc && !s1Cd && s1Scan);
        assert(!tb376fcA825CleanImportBoHitNeedsFlush(s1Hc));

        // 5c. Mark-then-import (re-imported Scanout #2): import sees kA825DpuScanLlcc -> hc=0, attr=2!
        const Tb376fcA825DpuScanMode reimpMode = tb376fcA825LookupDpuScanMode(scanTbl, scanCnt, paScan2);
        assert(reimpMode == kA825DpuScanLlcc);
        const bool reimpAnyScan = (reimpMode != kA825DpuScanNone);
        const bool reimpHasCacheable = (true && !reimpAnyScan);
        assert(!reimpHasCacheable);
        assert(!tb376fcA825CleanImportBoHitNeedsFlush(reimpHasCacheable));
        assert(tb376fcA825CalcImportAttrIdx(true, reimpMode == kA825DpuScanNc, 0u, true, true) == 2u);

        // 5d. Mixed LLCC + NC (External DP): NC strictly dominates LLCC!
        //     - Marking an LLCC PA as NC upgrades in-place to kA825DpuScanNc (returns true -> PTE downgrade)
        assert(tb376fcA825RecordDpuScanPa0(scanTbl, &scanCnt, paScan2));
        assert(scanCnt == 2u); // upgraded in-place without consuming extra ring slot!
        assert(tb376fcA825LookupDpuScanMode(scanTbl, scanCnt, paScan2) == kA825DpuScanNc);
        assert(tb376fcA825HasDpuScanPa0(scanTbl, scanCnt, paScan2));
        assert(tb376fcA825CalcImportAttrIdx(true, true, 0u, true, true) == 1u);
        //     - Marking an NC PA as LLCC never weakens NC back to LLCC
        assert(tb376fcA825RecordDpuScanPa0(scanTbl, &scanCnt, paExtDp));
        assert(!tb376fcA825RecordDpuScanLlccPa0(scanTbl, &scanCnt, paExtDp));
        assert(tb376fcA825LookupDpuScanMode(scanTbl, scanCnt, paExtDp) == kA825DpuScanNc);

        // 5e. Ring wrap-around + UINT32_MAX counter saturation across mixed LLCC/NC slots
        for (uint32_t k = 0u; k < 24u; ++k) {
            const uint64_t pa = 0x900000000ull + (static_cast<uint64_t>(k) << 25);
            if ((k & 1u) == 0u) {
                assert(tb376fcA825RecordDpuScanLlccPa0(scanTbl, &scanCnt, pa));
                assert(tb376fcA825LookupDpuScanMode(scanTbl, scanCnt, pa) == kA825DpuScanLlcc);
            } else {
                assert(tb376fcA825RecordDpuScanPa0(scanTbl, &scanCnt, pa));
                assert(tb376fcA825LookupDpuScanMode(scanTbl, scanCnt, pa) == kA825DpuScanNc);
            }
        }
        scanCnt = UINT32_MAX;
        const uint64_t paWrapLlcc = 0x980000000ull;
        assert(tb376fcA825RecordDpuScanLlccPa0(scanTbl, &scanCnt, paWrapLlcc));
        assert(scanCnt == kA825MaxDpuScanPa0);
        assert(tb376fcA825LookupDpuScanMode(scanTbl, scanCnt, paWrapLlcc) == kA825DpuScanLlcc);
        assert(!tb376fcA825RecordDpuScanLlccPa0(scanTbl, &scanCnt, paWrapLlcc));
    }

    std::printf("PASS: KMD Coherence(32-case) + RangeAlign + pmap_batch WIMG + Graveyard/Overflow + MemoryPressure/RequireUncached + LlccScanoutMark ASan+UBSan\n");
    return 0;
}
