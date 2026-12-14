// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan Unit Test Suite for Adreno 825 Dependency-Preserving SW
// Priority Scheduler, Inflight Depth Bounder, and KMD PerfTrace Event Packing.
#include "Tb376fcAdreno825Scheduler.h"

#include <atomic>
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <thread>
#include <vector>

namespace {

static Tb376fcA825SchedSubmitReq makeReq(
    uint32_t cid,
    uint64_t qid,
    uint32_t pid,
    uint8_t tier,
    uint32_t depJobId = 0u,
    bool depReqComp = false,
    uint32_t waitFence = 0u,
    uint64_t surfKey = 0ull,
    bool surfWrite = false) {
    Tb376fcA825SchedSubmitReq r{};
    r.clientId = cid;
    r.queueId = qid;
    r.pid = pid;
    r.baseTier = tier;
    r.depJobId = depJobId;
    r.depRequiresCompletion = depReqComp;
    r.waitFence = waitFence;
    r.surfaceKey = surfKey;
    r.surfaceWrite = surfWrite;
    return r;
}

// 1. Wrap-safe 32-bit modular fence arithmetic across 0xFFFFFFFF -> 0x00000001
static void testWrapSafeFenceArithmetic() {
    // Fence 0 always means "no fence / already reached".
    assert(tb376fcA825SchedFenceReached(0u, 0u));
    assert(tb376fcA825SchedFenceReached(0xFFFFFFFFu, 0u));
    assert(!tb376fcA825SchedFenceNeedsWait(0u, 0u));

    // Normal monotonic progression.
    assert(tb376fcA825SchedFenceNeedsWait(9u, 10u));
    assert(tb376fcA825SchedFenceReached(10u, 10u));
    assert(tb376fcA825SchedFenceReached(15u, 10u));
    assert(tb376fcA825SchedFenceNewer(11u, 10u));
    assert(!tb376fcA825SchedFenceNewer(10u, 10u));
    assert(!tb376fcA825SchedFenceNewer(9u, 10u));
    assert(tb376fcA825SchedFenceDistance(15u, 10u) == 5u);
    assert(tb376fcA825SchedFenceDistance(10u, 15u) == 0u);

    // 32-bit wrap boundary skipping 0: 0xFFFFFFFE -> 0xFFFFFFFF -> 1 -> 2.
    assert(tb376fcA825SchedAdvanceFence(0xFFFFFFFEu) == 0xFFFFFFFFu);
    assert(tb376fcA825SchedAdvanceFence(0xFFFFFFFFu) == 1u);
    assert(tb376fcA825SchedAdvanceFence(1u) == 2u);

    assert(tb376fcA825SchedFenceNeedsWait(0xFFFFFFFEu, 0xFFFFFFFFu));
    assert(tb376fcA825SchedFenceNeedsWait(0xFFFFFFFFu, 1u));
    assert(tb376fcA825SchedFenceNeedsWait(0xFFFFFFFEu, 2u));
    assert(tb376fcA825SchedFenceReached(1u, 0xFFFFFFFFu));
    assert(tb376fcA825SchedFenceReached(2u, 0xFFFFFFFEu));
    assert(tb376fcA825SchedFenceNewer(1u, 0xFFFFFFFFu));
    assert(tb376fcA825SchedFenceNewer(3u, 0xFFFFFFFDu));
    assert(!tb376fcA825SchedFenceNewer(0xFFFFFFFDu, 3u));
    assert(tb376fcA825SchedFenceDistance(2u, 0xFFFFFFFEu) == 4u);

    // Scheduler inflight retirement across 32-bit fence wrap!
    Tb376fcA825Scheduler s;
    s.initForMode(kA825SchedModeBalanced);
    s.reset(0xFFFFFFFDu);

    uint32_t j1 = 0u, j2 = 0u, j3 = 0u;
    assert(s.enqueueJob(makeReq(1u, 1u, 100u, kA825SchedTierCompositor), 1000ull, &j1));
    assert(s.enqueueJob(makeReq(1u, 1u, 100u, kA825SchedTierCompositor), 1010ull, &j2));
    assert(s.enqueueJob(makeReq(1u, 1u, 100u, kA825SchedTierCompositor), 1020ull, &j3));

    uint32_t picked = 0u;
    assert(s.admitNext(0xFFFFFFFDu, 1000ull, &picked) && picked == j1);
    assert(s.markDispatched(j1, 0xFFFFFFFEu, 0xFFFFFFFDu, 1000ull));
    assert(s.admitNext(0xFFFFFFFDu, 1010ull, &picked) && picked == j2);
    assert(s.markDispatched(j2, 0xFFFFFFFFu, 0xFFFFFFFDu, 1010ull));
    assert(s.admitNext(0xFFFFFFFDu, 1020ull, &picked) && picked == j3);
    assert(s.markDispatched(j3, 1u, 0xFFFFFFFDu, 1020ull));
    assert(s.inflightCount == 3u);

    // Retire 0xFFFFFFFE -> 2 remain (0xFFFFFFFF, 1).
    assert(s.retireFence(0xFFFFFFFEu, 2000ull) == 1u);
    assert(s.inflightCount == 2u);
    // Retire 0xFFFFFFFF -> 1 remains (1).
    assert(s.retireFence(0xFFFFFFFFu, 2500ull) == 1u);
    assert(s.inflightCount == 1u);
    // Retire 1 (wrapped!) -> 0 remain!
    assert(s.retireFence(1u, 3000ull) == 1u);
    assert(s.inflightCount == 0u);
    assert(s.stats.retiredTotal == 3u);
}

// 2. Client priority classification using prioFg_/prioBg_, GPU role, and process identity
static void testClientPriorityClassification() {
    // Compositor always Tier 0 regardless of explicit priority or role.
    assert(tb376fcA825ClassifyClientTier(true, "backboardd", false, 1u, 3u, kA825GpuRoleUiFocal) == kA825SchedTierCompositor);
    assert(tb376fcA825ClassifyClientTier(false, "backboardd", true, 2u, 2u, kA825GpuRoleBackground) == kA825SchedTierCompositor);
    assert(tb376fcA825ClassifyClientTier(false, "RenderServer", false, 1u, 3u, kA825GpuRoleUnknown) == kA825SchedTierCompositor);

    // Interactive foreground UI & explicit Metal High/NormalHigh foreground priority.
    assert(tb376fcA825ClassifyClientTier(false, "SpringBoard", false, 1u, 3u, kA825GpuRoleUi) == kA825SchedTierInteractiveFg);
    assert(tb376fcA825ClassifyClientTier(false, "Spotlight", false, 1u, 3u, kA825GpuRoleUiFocal) == kA825SchedTierInteractiveFg);
    assert(tb376fcA825ClassifyClientTier(false, "MobileSafari", true, kA825MetalPrioHigh, kA825MetalPrioLow, kA825GpuRoleUiFocal) ==
           kA825SchedTierInteractiveFg);
    assert(tb376fcA825ClassifyClientTier(false, "Freeform", true, kA825MetalPrioNormalHigh, kA825MetalPrioDisabled, kA825GpuRoleUi) ==
           kA825SchedTierInteractiveFg);

    // Same app moved to background GPU role uses prioBg_ -> Background tier!
    assert(tb376fcA825ClassifyClientTier(false, "MobileSafari", true, kA825MetalPrioHigh, kA825MetalPrioLow, kA825GpuRoleBackground) ==
           kA825SchedTierBackground);
    assert(tb376fcA825ClassifyClientTier(false, "Freeform", true, kA825MetalPrioNormalHigh, kA825MetalPrioDisabled, kA825GpuRoleUtility) ==
           kA825SchedTierBackground);
    assert(tb376fcA825ClassifyClientTier(false, "Maps", false, 1u, 3u, kA825GpuRoleDeny) == kA825SchedTierBackground);

    // Realtime camera / video clients keep RealtimeMedia tier (even in daemon BG role unless Disabled).
    assert(tb376fcA825ClassifyClientTier(false, "cameracaptured", false, 1u, 3u, kA825GpuRoleBackground) == kA825SchedTierRealtimeMedia);
    assert(tb376fcA825ClassifyClientTier(false, "avconferenced", true, kA825MetalPrioNormal, kA825MetalPrioNormal, kA825GpuRoleBackground) ==
           kA825SchedTierRealtimeMedia);
    assert(tb376fcA825ClassifyClientTier(false, "FaceTime", false, 1u, 3u, kA825GpuRoleUiFocal) == kA825SchedTierRealtimeMedia);
    assert(tb376fcA825ClassifyClientTier(false, "VTDecoderXPCServ", false, 1u, 3u, kA825GpuRoleUtility) == kA825SchedTierRealtimeMedia);
    assert(tb376fcA825ClassifyClientTier(false, "cameracaptured", true, kA825MetalPrioNormal, kA825MetalPrioDisabled, kA825GpuRoleBackground) ==
           kA825SchedTierBackground);

    // Standard foreground apps with normal/default priority -> Normal tier.
    assert(tb376fcA825ClassifyClientTier(false, "MobileSafari", false, 1u, 3u, kA825GpuRoleUiFocal) == kA825SchedTierNormal);
    assert(tb376fcA825ClassifyClientTier(false, "Maps", true, kA825MetalPrioNormal, kA825MetalPrioLow, kA825GpuRoleUi) == kA825SchedTierNormal);

    // Known background daemons or explicit Low priority -> Background tier.
    assert(tb376fcA825ClassifyClientTier(false, "mediaanalysisd", false, 1u, 3u, kA825GpuRoleAllow) == kA825SchedTierBackground);
    assert(tb376fcA825ClassifyClientTier(false, "iconservicesagent", false, 1u, 3u, kA825GpuRoleUnknown) == kA825SchedTierBackground);
    assert(tb376fcA825ClassifyClientTier(false, "Photos", true, kA825MetalPrioLow, kA825MetalPrioLow, kA825GpuRoleUi) == kA825SchedTierBackground);
}

// 3. Compositor preemption over queued BG/Normal submits & strict 5-tier ordering
static void testCompositorPreemptionAndFiveTierOrdering() {
    Tb376fcA825Scheduler s;
    s.initForMode(kA825SchedModeBalanced);

    uint32_t bg1 = 0u, bg2 = 0u, norm1 = 0u, rt1 = 0u, fg1 = 0u, comp1 = 0u;
    // Enqueue in reverse priority order: BG -> BG -> Normal -> Realtime -> InteractiveFg.
    assert(s.enqueueJob(makeReq(10u, 1u, 500u, kA825SchedTierBackground), 100ull, &bg1));
    assert(s.enqueueJob(makeReq(11u, 1u, 501u, kA825SchedTierBackground), 110ull, &bg2));

    // GPU is idle: first BG job admits immediately with zero delay.
    uint32_t picked = 0u;
    assert(s.admitNext(0u, 110ull, &picked) && picked == bg1);
    assert(s.markDispatched(bg1, 1u, 0u, 110ull));

    // BG inflight cap (maxBgInflight = 1) holds bg2 in SW queue!
    assert(!s.admitNext(0u, 120ull, &picked));
    assert(s.stats.capThrottles >= 1u);

    // Enqueue Normal, Realtime, InteractiveFg, and Compositor while bg1 is still running.
    assert(s.enqueueJob(makeReq(12u, 1u, 502u, kA825SchedTierNormal), 130ull, &norm1));
    assert(s.enqueueJob(makeReq(13u, 1u, 503u, kA825SchedTierRealtimeMedia), 140ull, &rt1));
    assert(s.enqueueJob(makeReq(14u, 1u, 504u, kA825SchedTierInteractiveFg), 150ull, &fg1));
    assert(s.enqueueJob(makeReq(1u, 1u, 100u, kA825SchedTierCompositor), 160ull, &comp1));

    // Compositor IMMEDIATELY preempts ALL queued jobs and bypasses non-comp cap!
    assert(s.admitNext(0u, 160ull, &picked) && picked == comp1);
    assert(s.stats.compositorPreemptions == 1u);
    assert(s.markDispatched(comp1, 2u, 0u, 160ull));

    // Next eligible (nonComp = 1 < maxFgInflight = 2): InteractiveFg beats Realtime, Normal, BG!
    assert(s.admitNext(0u, 170ull, &picked) && picked == fg1);
    assert(s.markDispatched(fg1, 3u, 0u, 170ull));

    // Now nonComp = 2 == maxFgInflight: rt1, norm1, bg2 wait until bg1 retires.
    assert(!s.admitNext(0u, 180ull, &picked));

    // Retire bg1 (fence 1) -> nonComp drops to 1 -> Realtime beats Normal and BG!
    assert(s.admitNext(1u, 200ull, &picked) && picked == rt1);
    assert(s.markDispatched(rt1, 4u, 1u, 200ull));

    // Retire fg1 (fence 3) -> nonComp drops to 1 -> Normal beats BG!
    assert(s.admitNext(3u, 250ull, &picked) && picked == norm1);
    assert(s.markDispatched(norm1, 5u, 3u, 250ull));

    // Retire rt1 & norm1 (fence 5) -> nonComp drops to 0 -> bg2 finally admits!
    assert(s.admitNext(5u, 300ull, &picked) && picked == bg2);
    assert(s.markDispatched(bg2, 6u, 5u, 300ull));
    assert(s.queuedCount == 0u);
}

// 4. Per-queue FIFO invariance (even when later jobs on the same queue have higher priority!)
static void testPerQueueFifoInvariance() {
    Tb376fcA825Scheduler s;
    s.initForMode(kA825SchedModeBalanced);

    // Fill BG inflight slot with an unrelated BG job on client 99.
    uint32_t filler = 0u;
    assert(s.enqueueJob(makeReq(99u, 1u, 990u, kA825SchedTierBackground), 0ull, &filler));
    uint32_t picked = 0u;
    assert(s.admitNext(0u, 0ull, &picked) && picked == filler);
    assert(s.markDispatched(filler, 1u, 0u, 0ull));

    // Client 7 Queue 3 submits 4 jobs with escalating priorities: BG -> Normal -> Fg -> Compositor.
    uint32_t q1 = 0u, q2 = 0u, q3 = 0u, q4 = 0u;
    assert(s.enqueueJob(makeReq(7u, 3u, 700u, kA825SchedTierBackground), 10ull, &q1));
    assert(s.enqueueJob(makeReq(7u, 3u, 700u, kA825SchedTierNormal), 20ull, &q2));
    assert(s.enqueueJob(makeReq(7u, 3u, 700u, kA825SchedTierInteractiveFg), 30ull, &q3));
    assert(s.enqueueJob(makeReq(7u, 3u, 700u, kA825SchedTierCompositor), 40ull, &q4));

    // q1..q3 MUST have inherited Tier 0 via FIFO PI and MUST drain strictly in q1 -> q2 -> q3 -> q4 order!
    assert(s.admitNext(0u, 50ull, &picked) && picked == q1);
    // While q1 is kAdmitted (in-flight toward RB0 before markDispatched), q2 MUST NOT admit!
    assert(!s.admitNext(0u, 55ull, &picked));
    assert(s.markDispatched(q1, 2u, 0u, 55ull));

    assert(s.admitNext(0u, 60ull, &picked) && picked == q2);
    assert(s.markDispatched(q2, 3u, 0u, 60ull));

    assert(s.admitNext(0u, 70ull, &picked) && picked == q3);
    assert(s.markDispatched(q3, 4u, 0u, 70ull));

    assert(s.admitNext(0u, 80ull, &picked) && picked == q4);
    assert(s.markDispatched(q4, 5u, 0u, 80ull));
    assert(s.queuedCount == 0u);
    assert(s.stats.priorityInheritBoosts >= 3u);
}

// 5. Priority inheritance & deadlock prevention when compositor depends on held-back BG producer
static void testPriorityInheritanceDeadlockPrevention() {
    Tb376fcA825Scheduler s;
    s.initForMode(kA825SchedModeStrictTail);

    // Unrelated BG job fills nonComp cap (maxBgInflight = 1, maxNormalInflight = 1).
    uint32_t bgHold = 0u;
    assert(s.enqueueJob(makeReq(20u, 1u, 200u, kA825SchedTierBackground), 0ull, &bgHold));
    uint32_t picked = 0u;
    assert(s.admitNext(0u, 0ull, &picked) && picked == bgHold);
    assert(s.markDispatched(bgHold, 1u, 0u, 0ull));

    // Producer client 30 (Background) queues two FIFO jobs: p1 -> p2.
    // Both are held back by bgHold occupying the BG inflight cap!
    uint32_t p1 = 0u, p2 = 0u;
    assert(s.enqueueJob(makeReq(30u, 1u, 300u, kA825SchedTierBackground), 100ull, &p1));
    assert(s.enqueueJob(makeReq(30u, 1u, 300u, kA825SchedTierBackground), 110ull, &p2));
    assert(!s.admitNext(0u, 120ull, &picked));  // Cap holds both back while unboosted.

    // Now Compositor submits c1 depending on p2 (with depRequiresCompletion = true)!
    // Without PI + admission inheritance, c1 would deadlock behind bgHold!
    uint32_t c1 = 0u;
    assert(s.enqueueJob(makeReq(1u, 1u, 10u, kA825SchedTierCompositor, p2, true), 150ull, &c1));

    // Verify BOTH p1 and p2 were immediately boosted to Tier 0 and bypass the BG cap!
    assert(s.admitNext(0u, 150ull, &picked) && picked == p1);
    assert(s.markDispatched(p1, 2u, 0u, 150ull));

    assert(s.admitNext(0u, 160ull, &picked) && picked == p2);
    assert(s.markDispatched(p2, 3u, 0u, 160ull));

    // Because depRequiresCompletion == true, c1 waits until fence 3 retires (not fence 2!).
    assert(!s.admitNext(2u, 170ull, &picked));
    // Once fence 3 retires, c1 admits immediately!
    assert(s.admitNext(3u, 200ull, &picked) && picked == c1);
    assert(s.markDispatched(c1, 4u, 3u, 200ull));
    assert(s.queuedCount == 0u);

    // Multi-hop transitive chain across 4 queues:
    // BG(a) -> Normal(b depends on a) -> Realtime(c depends on b) -> Compositor(d depends on c)
    s.reset(10u);
    uint32_t hold2 = 0u;
    assert(s.enqueueJob(makeReq(90u, 1u, 900u, kA825SchedTierBackground), 1000ull, &hold2));
    assert(s.admitNext(10u, 1000ull, &picked) && picked == hold2);
    assert(s.markDispatched(hold2, 11u, 10u, 1000ull));

    uint32_t a = 0u, b = 0u, c = 0u, d = 0u;
    assert(s.enqueueJob(makeReq(41u, 1u, 401u, kA825SchedTierBackground), 1010ull, &a));
    assert(s.enqueueJob(makeReq(42u, 1u, 402u, kA825SchedTierNormal, a, false), 1020ull, &b));
    assert(s.enqueueJob(makeReq(43u, 1u, 403u, kA825SchedTierRealtimeMedia, b, false), 1030ull, &c));
    assert(s.enqueueJob(makeReq(1u, 1u, 10u, kA825SchedTierCompositor, c, false), 1040ull, &d));

    // Entire chain a -> b -> c -> d MUST drain immediately in strict topological order!
    assert(s.admitNext(10u, 1050ull, &picked) && picked == a);
    assert(s.markDispatched(a, 12u, 10u, 1050ull));
    assert(s.admitNext(10u, 1060ull, &picked) && picked == b);
    assert(s.markDispatched(b, 13u, 10u, 1060ull));
    assert(s.admitNext(10u, 1070ull, &picked) && picked == c);
    assert(s.markDispatched(c, 14u, 10u, 1070ull));
    // Retire fence 11 so maxCompInflight (4) has headroom for d (a,b,c took 3 boosted Tier-0 slots).
    assert(s.admitNext(11u, 1080ull, &picked) && picked == d);
    assert(s.markDispatched(d, 15u, 11u, 1080ull));
    assert(s.queuedCount == 0u);

    // Defensive cycle guard: two artificially cyclic depJobIds must terminate cleanly in boostJob!
    s.reset(20u);
    uint32_t cycA = 0u, cycB = 0u;
    assert(s.enqueueJob(makeReq(50u, 1u, 500u, kA825SchedTierBackground), 2000ull, &cycA));
    assert(s.enqueueJob(makeReq(51u, 1u, 501u, kA825SchedTierBackground, cycA), 2010ull, &cycB));
    const int idxA = s.findPendingIdx(cycA);
    assert(idxA >= 0);
    s.pending[idxA].depJobId = cycB;  // Artificial cycle cycA <-> cycB
    const uint32_t boosted = s.boostJob(cycA, kA825SchedTierCompositor, kA825SchedBoostDep);
    assert(boosted == 2u);
}

// 6. Shared IOSurface producer boost & RAW/WAW hazard preservation
static void testSharedSurfaceProducerBoost() {
    Tb376fcA825Scheduler s;
    s.initForMode(kA825SchedModeStrictTail);

    uint32_t picked = 0u;
    uint32_t hold = 0u;
    assert(s.enqueueJob(makeReq(80u, 1u, 800u, kA825SchedTierBackground), 0ull, &hold));
    assert(s.admitNext(0u, 0ull, &picked) && picked == hold);
    assert(s.markDispatched(hold, 1u, 0u, 0ull));

    const uint64_t kSharedSurf = UINT64_C(0x9E0010000);
    uint32_t bgWrite = 0u, compRead = 0u;
    // BG producer queues a write to kSharedSurf (held back by BG cap).
    assert(s.enqueueJob(makeReq(31u, 1u, 310u, kA825SchedTierBackground, 0u, false, 0u, kSharedSurf, true), 50ull, &bgWrite));
    assert(!s.admitNext(0u, 60ull, &picked));

    // Compositor arrives reading kSharedSurf -> MUST boost bgWrite to Tier 0 and wait until bgWrite dispatches!
    assert(s.enqueueJob(makeReq(1u, 1u, 10u, kA825SchedTierCompositor, 0u, false, 0u, kSharedSurf, false), 100ull, &compRead));
    assert(s.admitNext(0u, 100ull, &picked) && picked == bgWrite);
    assert(s.markDispatched(bgWrite, 2u, 0u, 100ull));
    assert(s.admitNext(0u, 110ull, &picked) && picked == compRead);
    assert(s.markDispatched(compRead, 3u, 0u, 110ull));

    // Also verify explicit boostClient() promotes all queued jobs of a producer client.
    uint32_t bgOther = 0u;
    assert(s.enqueueJob(makeReq(32u, 1u, 320u, kA825SchedTierBackground), 200ull, &bgOther));
    assert(!s.admitNext(0u, 210ull, &picked));
    assert(s.boostClient(32u, kA825SchedTierCompositor) == 1u);
    assert(s.admitNext(0u, 220ull, &picked) && picked == bgOther);
    assert(s.markDispatched(bgOther, 4u, 0u, 220ull));
}

// 7. Anti-starvation aging bound under continuous Compositor + FG flood
static void testAntiStarvationAgingBound() {
    Tb376fcA825Scheduler s;
    s.initForMode(kA825SchedModeBalanced);  // ageStepUs=4000, hardDeadlineUs=16000

    uint32_t bgJob = 0u;
    assert(s.enqueueJob(makeReq(50u, 1u, 500u, kA825SchedTierBackground), 0ull, &bgJob));

    uint32_t fence = 1u;
    uint32_t obs = 0u;
    bool bgAdmitted = false;
    uint64_t bgAdmitUs = 0ull;

    // Continuously inject fresh Compositor frames every 2 ms while retiring previous frames.
    for (uint64_t t = 0ull; t <= 24000ull; t += 2000ull) {
        uint32_t compJob = 0u;
        assert(s.enqueueJob(makeReq(1u, 1u, 10u, kA825SchedTierCompositor), t, &compJob));
        uint32_t picked = 0u;
        assert(s.admitNext(obs, t, &picked));
        assert(s.markDispatched(picked, fence, obs, t));
        obs = fence;  // Retire immediately before next 2 ms tick.
        fence = tb376fcA825SchedAdvanceFence(fence);
        if (picked == bgJob) {
            bgAdmitted = true;
            bgAdmitUs = t;
            break;
        }
    }

    assert(bgAdmitted);
    // Must be admitted right when reaching hardDeadlineUs (16 ms), never starving!
    assert(bgAdmitUs == 16000ull);
    assert(s.stats.agingPromotions >= 1u);

    // Verify step-wise aging: BG (tier 4) waits 8 ms -> dynamic tier drops 4 -> 2 (beats Normal tier 3!).
    s.reset(100u);
    uint32_t oldBg = 0u, freshNorm = 0u;
    assert(s.enqueueJob(makeReq(60u, 1u, 600u, kA825SchedTierBackground), 1000ull, &oldBg));
    assert(s.enqueueJob(makeReq(61u, 1u, 601u, kA825SchedTierNormal), 9000ull, &freshNorm));
    uint32_t picked = 0u;
    // At t=9000 us, oldBg waited 8000 us -> 2 steps -> dynTier 2 < freshNorm tier 3!
    assert(s.admitNext(100u, 9000ull, &picked) && picked == oldBg);
    assert(s.markDispatched(oldBg, 101u, 100u, 9000ull));
}

// 8. Bounded inflight depth comparison across FIFO (0), Balanced (1), StrictTail (2)
static void testBoundedInflightDepthModes() {
    auto countNormalAdmitted = [](uint32_t mode) -> uint32_t {
        Tb376fcA825Scheduler s;
        s.initForMode(mode);
        for (uint32_t i = 0u; i < 6u; ++i) {
            uint32_t jid = 0u;
            assert(s.enqueueJob(makeReq(10u + i, 1u, 100u + i, kA825SchedTierNormal), i * 10ull, &jid));
        }
        uint32_t admitted = 0u;
        uint32_t fence = 1u;
        uint32_t picked = 0u;
        while (s.admitNext(0u, 100ull, &picked)) {
            assert(s.markDispatched(picked, fence++, 0u, 100ull));
            admitted++;
        }
        return admitted;
    };

    assert(countNormalAdmitted(kA825SchedModeFifo) == 6u);        // Baseline FIFO dumps all 6 into RB0
    assert(countNormalAdmitted(kA825SchedModeBalanced) == 2u);    // Balanced caps Normal to 2 in RB0
    assert(countNormalAdmitted(kA825SchedModeStrictTail) == 1u);  // StrictTail caps Normal to 1 in RB0

    // Verify Compositor cannot be starved by lower tiers even when maxCompInflight (4) is full:
    Tb376fcA825Scheduler s;
    s.initForMode(kA825SchedModeBalanced);
    uint32_t picked = 0u;
    uint32_t f = 1u;
    for (uint32_t i = 0u; i < 5u; ++i) {
        uint32_t cj = 0u;
        assert(s.enqueueJob(makeReq(1u, 1u + i, 10u, kA825SchedTierCompositor), i * 10ull, &cj));
    }
    for (uint32_t i = 0u; i < 4u; ++i) {
        assert(s.admitNext(0u, 100ull, &picked));
        assert(s.markDispatched(picked, f++, 0u, 100ull));
    }
    // 5th compositor job is queued and ready, blocked only on maxCompInflight (4).
    // A newly arriving BG job MUST NOT sneak into RB0 ahead of the waiting 5th compositor job!
    uint32_t bgSneak = 0u;
    assert(s.enqueueJob(makeReq(40u, 1u, 400u, kA825SchedTierBackground), 110ull, &bgSneak));
    assert(!s.admitNext(0u, 120ull, &picked));
    // Once 1 compositor job retires (fence 1), the 5th compositor job wins ahead of bgSneak!
    assert(s.admitNext(1u, 130ull, &picked) && picked != bgSneak);
}

// 9. Multi-threaded tryAdmitSpecific wakeup ordering, cancelJob, early-retire race & escape hatch
static void testMultiThreadedSpecificAdmitCancelAndEarlyRetire() {
    Tb376fcA825Scheduler s;
    s.initForMode(kA825SchedModeBalanced);

    uint32_t bgId = 0u, compId = 0u;
    assert(s.enqueueJob(makeReq(20u, 1u, 200u, kA825SchedTierBackground), 100ull, &bgId));
    assert(s.enqueueJob(makeReq(1u, 1u, 10u, kA825SchedTierCompositor), 110ull, &compId));

    // Even if BG thread wakes up first on the OS scheduler, tryAdmitSpecific(bgId) MUST refuse!
    assert(!s.tryAdmitSpecific(bgId, 0u, 120ull));
    assert(s.tryAdmitSpecific(compId, 0u, 120ull));
    // Early-retire race: hardware already observed fence 5 before markDispatched runs!
    assert(s.markDispatched(compId, 5u, 5u, 130ull));
    assert(s.inflightCount == 0u);  // Must NOT strand an already-retired fence in inflight[]!

    // Now BG thread wins cleanly.
    assert(s.tryAdmitSpecific(bgId, 5u, 140ull));
    // Cancel an admitted job (e.g. RB0 full or submit validation error) -> frees slot cleanly.
    assert(s.cancelJob(bgId, 5u, 150ull));
    assert(s.queuedCount == 0u && s.admittedCount == 0u && s.stats.canceledTotal == 1u);

    // Force-admit escape hatch & nextWakeDelayUs bounds.
    uint32_t stuckBg = 0u;
    assert(s.enqueueJob(makeReq(21u, 1u, 210u, kA825SchedTierBackground), 1000ull, &stuckBg));
    const uint32_t wakeUs = s.nextWakeDelayUs(stuckBg, 1500ull);
    assert(wakeUs >= 250u && wakeUs <= 2000u);
    assert(s.forceAdmitSpecific(stuckBg, 70000ull));
    assert(s.admittedCount == 1u);
    assert(s.markDispatched(stuckBg, 6u, 5u, 70010ull));
}

// 10. Full pending table guard + 2,000-job randomized soak across 32-bit wrap boundary
static void testCapacityGuardAndRandomizedSoak() {
    Tb376fcA825Scheduler s;
    s.initForMode(kA825SchedModeBalanced);

    // Fill all kA825SchedMaxPending (128) slots; 129th must fail cleanly without OOB.
    for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
        uint32_t jid = 0u;
        assert(s.enqueueJob(makeReq(10u + (i % 16u), i, 1000u + i, kA825SchedTierNormal), i, &jid));
    }
    uint32_t overflowId = 999u;
    assert(!s.enqueueJob(makeReq(99u, 99u, 9999u, kA825SchedTierCompositor), 100ull, &overflowId));
    assert(overflowId == 0u);
    assert(s.queuedCount == kA825SchedMaxPending);

    // Exercise transitive closure across slots >= 64 (verifies multi-word visited bitmap, zero shift UB).
    s.reset(0u);
    uint32_t prevChainId = 0u;
    for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
        uint32_t jid = 0u;
        assert(s.enqueueJob(
            makeReq(77u, 1u, 7700u, kA825SchedTierBackground, prevChainId, false),
            10ull + i,
            &jid));
        prevChainId = jid;
    }
    assert(s.boostBlockingChainForTimeout(prevChainId, 100000ull) == kA825SchedMaxPending);
    for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
        assert(s.pending[i].effectiveTier == kA825SchedTierCompositor);
        assert((s.pending[i].boostFlags & kA825SchedBoostDeadline) != 0u);
    }
    // Second call is idempotent (0 newly boosted/flagged -> prevents wakeup ping-pong).
    assert(s.boostBlockingChainForTimeout(prevChainId, 101000ull) == 0u);

    // Deterministic xorshift32 soak across 2,000 jobs starting right near 32-bit fence wrap!
    s.initForMode(kA825SchedModeStrictTail);
    uint32_t nextFence = 0xFFFFFE00u;
    uint32_t obsFence = 0xFFFFFDFFu;
    s.reset(obsFence);

    uint32_t rng = 0xA8251357u;
    auto nextRand = [&]() -> uint32_t {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        return rng;
    };

    struct JobTrace {
        uint32_t clientId;
        uint64_t queueId;
        uint64_t seq;
        uint32_t depJobId;
        bool dispatched;
        uint32_t hwFence;
    };
    std::vector<JobTrace> jobs;
    jobs.reserve(2048u);
    std::vector<uint32_t> jobIdToIdx;
    jobIdToIdx.resize(4096u, UINT32_MAX);
    uint64_t lastDispatchedSeq[8][2] = {};

    uint64_t nowUs = 0ull;
    uint32_t created = 0u;
    uint32_t dispatched = 0u;
    uint32_t oldestInflightFence = 0u;

    while (dispatched < 2000u) {
        nowUs += 350ull;
        // Enqueue burst while room exists.
        const uint32_t burst = 1u + (nextRand() % 3u);
        for (uint32_t b = 0u; b < burst && created < 2000u && s.queuedCount < 48u; ++b) {
            const uint32_t cid = 1u + (nextRand() % 7u);
            const uint64_t qid = nextRand() % 2u;
            const uint8_t tier = (cid == 1u)
                ? static_cast<uint8_t>(kA825SchedTierCompositor)
                : static_cast<uint8_t>(1u + (nextRand() % 4u));
            uint32_t depId = 0u;
            // Occasionally link a compositor/FG job to a queued BG/Normal job!
            if (tier <= kA825SchedTierInteractiveFg && (nextRand() % 7u) == 0u && s.queuedCount > 0u) {
                for (uint32_t p = 0u; p < kA825SchedMaxPending; ++p) {
                    if (s.pending[p].state == kA825SchedJobQueued &&
                        s.pending[p].clientId != cid &&
                        s.pending[p].baseTier >= kA825SchedTierNormal) {
                        depId = s.pending[p].jobId;
                        break;
                    }
                }
            }
            uint32_t jid = 0u;
            assert(s.enqueueJob(makeReq(cid, qid, cid * 100u, tier, depId, false), nowUs, &jid));
            const int slot = s.findPendingIdx(jid);
            assert(slot >= 0);
            if (jid < jobIdToIdx.size()) {
                jobIdToIdx[jid] = static_cast<uint32_t>(jobs.size());
            }
            jobs.push_back({ cid, qid, s.pending[slot].enqueueSeq, depId, false, 0u });
            created++;
        }

        // Admit all ready jobs allowed by priority & inflight depth cap.
        uint32_t picked = 0u;
        while (s.admitNext(obsFence, nowUs, &picked)) {
            const uint32_t idx = (picked < jobIdToIdx.size()) ? jobIdToIdx[picked] : UINT32_MAX;
            assert(idx < jobs.size());
            JobTrace &tr = jobs[idx];
            // Assert strict per-(clientId, queueId) FIFO invariance!
            assert(tr.seq > lastDispatchedSeq[tr.clientId][tr.queueId]);
            lastDispatchedSeq[tr.clientId][tr.queueId] = tr.seq;
            // Assert explicit dependency was ALREADY dispatched before consumer!
            if (tr.depJobId != 0u && tr.depJobId < jobIdToIdx.size()) {
                const uint32_t depIdx = jobIdToIdx[tr.depJobId];
                assert(depIdx < jobs.size() && jobs[depIdx].dispatched);
            }
            const uint32_t hwF = nextFence;
            nextFence = tb376fcA825SchedAdvanceFence(nextFence);
            assert(s.markDispatched(picked, hwF, obsFence, nowUs));
            tr.dispatched = true;
            tr.hwFence = hwF;
            if (oldestInflightFence == 0u) oldestInflightFence = hwF;
            dispatched++;
            assert(s.inflightCount <= s.config.maxTotalInflight);
        }

        // Retire 1-2 oldest inflight fences to model GPU progress.
        if (s.inflightCount > 0u) {
            uint32_t minF = 0u;
            for (uint32_t i = 0u; i < kA825SchedMaxInflight; ++i) {
                if (!s.inflight[i].active) continue;
                if (minF == 0u || tb376fcA825SchedFenceNewer(minF, s.inflight[i].fence)) {
                    minF = s.inflight[i].fence;
                }
            }
            if (minF != 0u) {
                obsFence = minF;
                (void)s.retireFence(obsFence, nowUs);
            }
        }
    }

    // Drain any remaining inflight fences.
    obsFence = nextFence - 1u;
    if (obsFence == 0u) obsFence = 0xFFFFFFFFu;
    (void)s.retireFence(obsFence, nowUs + 1000ull);
    assert(s.queuedCount == 0u && s.admittedCount == 0u && s.inflightCount == 0u);
    assert(s.stats.dispatchedTotal == 2000u);
    assert(s.stats.retiredTotal == 2000u);
    assert(s.stats.compositorPreemptions > 0u);
    assert(s.stats.priorityInheritBoosts > 0u);
}

// 11. KMD PerfTrace event 6..10 bit-packing & pure-integer clock conversion checks
static void testPerfTraceEventPackingHelpers() {
    // Event 6: KMD_SUBMIT_ENTER
    const uint16_t f6 = tb376fcA825PackSubmitEnterFlags(7u, true, kA825SchedTierCompositor);
    assert((f6 & 0xFu) == 7u);
    assert((f6 & kA825PerfFlagCompositor) != 0u);
    assert(((f6 >> 9) & 0x7u) == 0u);
    const uint32_t a0_6 = tb376fcA825PackSubmitEnterArg0(3u, true, kA825SchedTierCompositor);
    assert((a0_6 & 0xFFFFu) == 3u && ((a0_6 >> 16) & 1u) == 1u && ((a0_6 >> 20) & 7u) == 0u);
    const uint64_t aux6 = tb376fcA825PackSubmitEnterAux(5u, 2u);
    assert((aux6 >> 32) == 5ull && (aux6 & 0xFFFFFFFFull) == 2ull);

    // Event 7: KMD_LOCK_ACQUIRED
    const uint16_t f7 = tb376fcA825PackLockAcqFlags(3u, false);
    assert((f7 & 0xFu) == 3u && (f7 & kA825PerfFlagCompositor) == 0u);
    const uint32_t a0_7 = tb376fcA825PackLockAcqArg0(12u, true);
    assert((a0_7 & 0xFFFFu) == 12u && (a0_7 & (1u << 16)) != 0u);

    // Event 8: KMD_RB_WRITE
    const uint16_t f8 = tb376fcA825PackRbWriteFlags(5u, true, 10u);
    assert((f8 & 0xFu) == 5u && (f8 & kA825PerfFlagCompositor) != 0u && ((f8 >> 12) & 0xFu) == 10u);
    const uint32_t a1_8 = tb376fcA825PackRbWriteArg1(14u, 10u);
    assert((a1_8 & 0xFFFFu) == 14u && (a1_8 >> 16) == 10u);
    const uint64_t aux8 = tb376fcA825PackRbWriteAux(65536ull, 4321u);
    assert((aux8 >> 32) == 65536ull && (aux8 & 0xFFFFFFFFull) == 4321ull);

    // Event 9: GPU_EXEC_SPAN (19.2 MHz clock flag + pure-integer conversion)
    const uint16_t f9 = tb376fcA825PackGpuExecFlags(2u, true);
    assert((f9 & 0xFu) == 2u && (f9 & kA825PerfFlagGpuClk) != 0u && (f9 & kA825PerfFlagCompositor) != 0u);
    assert(tb376fcA825Gpu19m2ToUsClamped(19200ull) == 1000u);       // 1.000 ms
    assert(tb376fcA825Gpu19m2ToUsClamped(19200000ull) == 1000000u); // 1.000 s
    assert(tb376fcA825Gpu19m2ToUsClamped(160000ull) == 8333u);      // 8.333 ms (120 Hz frame)

    // Event 10: FENCE_IRQ (IRQ context flag + 24 MHz delay conversion)
    const uint16_t f10 = tb376fcA825PackFenceIrqFlags(1u);
    assert((f10 & 0xFu) == 1u && (f10 & kA825PerfFlagIrqCtx) != 0u);
    assert(tb376fcA825Ticks24mToUsClamped(24000ull) == 1000u);       // 1.000 ms
    assert(tb376fcA825Ticks24mToUsClamped(UINT64_C(24) * UINT64_C(5000000000)) == UINT32_MAX);
}

// 12. Exact reviewer reproducer (Bug 3a): same (clientId, queueId) Job A Admitted
//     (not yet markDispatched) + Job B hits 60 ms timeout -> NEVER bypasses A!
static void testForceAdmitSameQueueAdmittedReproducer() {
    Tb376fcA825Scheduler s;
    s.initForMode(kA825SchedModeBalanced);

    uint32_t jobA = 0u, jobB = 0u;
    assert(s.enqueueJob(makeReq(7u, 42u, 700u, kA825SchedTierNormal), 1000ull, &jobA));
    assert(s.enqueueJob(makeReq(7u, 42u, 700u, kA825SchedTierNormal), 1100ull, &jobB));

    // Job A is admitted (now outside schedRt->lock waiting on gA825.lock / RB0 write).
    assert(s.tryAdmitSpecific(jobA, 0u, 1100ull));
    const int idxA = s.findPendingIdx(jobA);
    const int idxB = s.findPendingIdx(jobB);
    assert(idxA >= 0 && idxB >= 0);
    assert(s.pending[idxA].state == kA825SchedJobAdmitted);
    assert(s.pending[idxB].state == kA825SchedJobQueued);
    assert(!s.hasPendingOrderingDep(static_cast<uint32_t>(idxA)));
    assert(s.hasPendingOrderingDep(static_cast<uint32_t>(idxB)));

    // Advance 65 ms (> kA825SchedHardEscapeMs = 60 ms): Job B hits hard escape!
    const uint64_t timeoutUs = 1100ull + static_cast<uint64_t>(kA825SchedHardEscapeMs) * 1000ull + 5000ull;
    uint32_t dispatchedBeforeOlder = 0u;
    assert(!s.tryAdmitSpecific(jobB, 0u, timeoutUs));
    if (s.forceAdmitSpecific(jobB, timeoutUs, false)) {
        dispatchedBeforeOlder++;
    }
    if (s.forceAdmitSpecific(jobB, timeoutUs, true)) {
        dispatchedBeforeOlder++;
    }
    assert(dispatchedBeforeOlder == 0u);
    assert(s.pending[idxB].state == kA825SchedJobQueued);

    // Timeout escalation boosts Job A (and B) to Compositor + Deadline without bypassing A!
    const uint64_t piBefore = s.stats.priorityInheritBoosts;
    const uint32_t boosted = s.boostBlockingChainForTimeout(jobB, timeoutUs);
    assert(boosted == 2u);
    assert(s.stats.priorityInheritBoosts == piBefore + 2u);
    assert(s.pending[idxA].effectiveTier == kA825SchedTierCompositor);
    assert((s.pending[idxA].boostFlags & kA825SchedBoostDeadline) != 0u);
    assert(s.pending[idxB].effectiveTier == kA825SchedTierCompositor);
    assert((s.pending[idxB].boostFlags & kA825SchedBoostDeadline) != 0u);
    // Repeated 1 ms retry does not re-trigger wakeups or inflate PI stats.
    assert(s.boostBlockingChainForTimeout(jobB, timeoutUs + 1000ull) == 0u);
    assert(s.stats.priorityInheritBoosts == piBefore + 2u);

    // Still cannot force-admit B until A finishes markDispatched(A).
    assert(!s.forceAdmitSpecific(jobB, timeoutUs + 2000ull, true));

    // A completes RB0 write and calls markDispatched(A) -> B admits cleanly!
    assert(s.markDispatched(jobA, 1u, 0u, timeoutUs + 3000ull));
    assert(!s.hasPendingOrderingDep(static_cast<uint32_t>(s.findPendingIdx(jobB))));
    assert(s.tryAdmitSpecific(jobB, 0u, timeoutUs + 3100ull));
    assert(s.markDispatched(jobB, 2u, 0u, timeoutUs + 3200ull));
    assert(s.queuedCount == 0u && s.admittedCount == 0u);

    // Also verify forceAdmitSpecific(B) DOES bypass inflight cap once A is dispatched!
    s.reset(10u);
    // Fill maxTotalInflight (6) = 2 InteractiveFg (maxFgInflight=2) + 4 Compositor (maxCompInflight=4)
    // so tryAdmitSpecific is strictly cap-blocked for all tiers.
    for (uint32_t i = 0u; i < s.config.maxTotalInflight; ++i) {
        uint32_t fill = 0u;
        const uint8_t fillTier = (i < s.config.maxFgInflight)
            ? static_cast<uint8_t>(kA825SchedTierInteractiveFg)
            : static_cast<uint8_t>(kA825SchedTierCompositor);
        assert(s.enqueueJob(makeReq(1u + i, 100u + i, 10u + i, fillTier), 100ull + i, &fill));
        uint32_t p = 0u;
        assert(s.admitNext(10u, 100ull + i, &p) && p == fill);
        assert(s.markDispatched(fill, 11u + i, 10u, 100ull + i));
    }
    uint32_t cA = 0u, cB = 0u;
    assert(s.enqueueJob(makeReq(8u, 1u, 800u, kA825SchedTierBackground), 200ull, &cA));
    assert(s.enqueueJob(makeReq(8u, 1u, 800u, kA825SchedTierBackground), 210ull, &cB));
    // Both blocked by maxTotalInflight; cB also blocked by cA.
    assert(!s.tryAdmitSpecific(cA, 10u, 70000ull));
    assert(!s.tryAdmitSpecific(cB, 10u, 70000ull));
    assert(!s.forceAdmitSpecific(cB, 70000ull, true));
    // Head cA has no ordering dep -> forceAdmitSpecific(cA) bypasses inflight cap!
    assert(s.forceAdmitSpecific(cA, 70000ull, true));
    // While cA is Admitted, cB is STILL blocked!
    assert(!s.forceAdmitSpecific(cB, 71000ull, true));
    assert(s.markDispatched(cA, 20u, 10u, 71500ull));
    // Once cA is dispatched, cB has no ordering dep -> forceAdmitSpecific(cB) bypasses cap!
    assert(s.forceAdmitSpecific(cB, 72000ull, true));
    assert(s.markDispatched(cB, 21u, 10u, 72500ull));
}

// 13. Multi-job FIFO chain timeout (A Queued -> B Queued -> C times out -> boosts A,
//     never lets C or B pass A) + cross-queue multi-hop dependency chain timeout.
static void testMultiJobFifoChainTimeout() {
    Tb376fcA825Scheduler s;
    s.initForMode(kA825SchedModeStrictTail);

    // Hold BG inflight cap (1) with an unrelated BG job.
    uint32_t hold = 0u, picked = 0u;
    assert(s.enqueueJob(makeReq(90u, 1u, 900u, kA825SchedTierBackground), 0ull, &hold));
    assert(s.admitNext(0u, 0ull, &picked) && picked == hold);
    assert(s.markDispatched(hold, 1u, 0u, 0ull));

    // Queue A -> B -> C on the same (clientId=12, queueId=5), all Background.
    uint32_t jA = 0u, jB = 0u, jC = 0u;
    assert(s.enqueueJob(makeReq(12u, 5u, 1200u, kA825SchedTierBackground), 100ull, &jA));
    assert(s.enqueueJob(makeReq(12u, 5u, 1200u, kA825SchedTierBackground), 110ull, &jB));
    assert(s.enqueueJob(makeReq(12u, 5u, 1200u, kA825SchedTierBackground), 120ull, &jC));

    // All three blocked (A by BG cap, B by A, C by A & B).
    assert(!s.tryAdmitSpecific(jA, 0u, 200ull));
    assert(!s.tryAdmitSpecific(jB, 0u, 200ull));
    assert(!s.tryAdmitSpecific(jC, 0u, 200ull));

    // C hits timeout -> neither C nor B may force-admit ahead of A!
    const uint64_t tTimeout = 65000ull;
    assert(!s.forceAdmitSpecific(jC, tTimeout, true));
    assert(!s.forceAdmitSpecific(jB, tTimeout, true));

    // C escalates blocking chain -> A, B, and C are ALL promoted to Compositor + Deadline.
    assert(s.boostBlockingChainForTimeout(jC, tTimeout) == 3u);
    assert(s.pending[s.findPendingIdx(jA)].effectiveTier == kA825SchedTierCompositor);
    assert((s.pending[s.findPendingIdx(jA)].boostFlags & kA825SchedBoostDeadline) != 0u);
    assert(s.pending[s.findPendingIdx(jB)].effectiveTier == kA825SchedTierCompositor);
    assert(s.pending[s.findPendingIdx(jC)].effectiveTier == kA825SchedTierCompositor);

    // A (now Tier 0) immediately wins normal admission ahead of BG cap!
    // B and C still cannot win or force-admit while A is Queued or Admitted.
    assert(!s.tryAdmitSpecific(jB, 0u, tTimeout));
    assert(!s.tryAdmitSpecific(jC, 0u, tTimeout));
    assert(s.tryAdmitSpecific(jA, 0u, tTimeout));
    assert(!s.tryAdmitSpecific(jB, 0u, tTimeout));
    assert(!s.forceAdmitSpecific(jB, tTimeout, true));
    assert(!s.forceAdmitSpecific(jC, tTimeout, true));

    // Dispatch A -> B admits cleanly; C still blocked until B dispatches!
    assert(s.markDispatched(jA, 2u, 0u, tTimeout + 10ull));
    assert(!s.tryAdmitSpecific(jC, 0u, tTimeout + 20ull));
    assert(!s.forceAdmitSpecific(jC, tTimeout + 20ull, true));
    assert(s.tryAdmitSpecific(jB, 0u, tTimeout + 20ull));
    assert(!s.forceAdmitSpecific(jC, tTimeout + 30ull, true));

    // Dispatch B -> C admits cleanly!
    assert(s.markDispatched(jB, 3u, 0u, tTimeout + 40ull));
    assert(s.tryAdmitSpecific(jC, 0u, tTimeout + 50ull));
    assert(s.markDispatched(jC, 4u, 0u, tTimeout + 60ull));
    assert(s.queuedCount == 0u && s.admittedCount == 0u);
}

// 14. depJobId, surfaceKey RAW/WAW/WAR hazards & waitFence preserved under forceAdmitSpecific()
static void testDepAndSurfaceHazardPreservedUnderForceAdmit() {
    Tb376fcA825Scheduler s;
    s.initForMode(kA825SchedModeStrictTail);

    // Occupy BG inflight slot so unboosted BG producers sit in Queued state.
    uint32_t bgHold = 0u, picked = 0u;
    assert(s.enqueueJob(makeReq(91u, 1u, 910u, kA825SchedTierBackground), 0ull, &bgHold));
    assert(s.admitNext(0u, 0ull, &picked) && picked == bgHold);
    assert(s.markDispatched(bgHold, 1u, 0u, 0ull));

    // (A) Explicit depJobId with depRequiresCompletion = true across queues.
    uint32_t prod = 0u, cons = 0u;
    assert(s.enqueueJob(makeReq(20u, 1u, 200u, kA825SchedTierBackground), 100ull, &prod));
    assert(s.enqueueJob(makeReq(21u, 1u, 201u, kA825SchedTierBackground, prod, true), 110ull, &cons));

    // Producer is Queued -> consumer MUST NOT force-admit even with allowFenceEscape=true.
    assert(!s.forceAdmitSpecific(cons, 70000ull, false));
    assert(!s.forceAdmitSpecific(cons, 70000ull, true));
    // Timeout chain boost promotes producer to Tier 0 + Deadline -> producer admits immediately.
    assert(s.boostBlockingChainForTimeout(cons, 70000ull) == 2u);
    assert(s.pending[s.findPendingIdx(prod)].effectiveTier == kA825SchedTierCompositor);
    assert(s.tryAdmitSpecific(prod, 0u, 70000ull));
    // Producer is Admitted (not dispatched) -> consumer STILL blocked under forceAdmitSpecific.
    assert(!s.forceAdmitSpecific(cons, 71000ull, true));
    // Producer dispatched to fence 2 (inflight), depRequiresCompletion == true -> STILL blocked!
    assert(s.markDispatched(prod, 2u, 0u, 71100ull));
    assert(s.isJobInflight(prod));
    assert(s.hasPendingOrderingDep(static_cast<uint32_t>(s.findPendingIdx(cons))));
    assert(!s.forceAdmitSpecific(cons, 72000ull, true));
    // Retire fence 2 -> consumer now has no ordering dep and admits cleanly!
    assert(s.retireFence(2u, 72500ull) >= 1u);
    assert(!s.hasPendingOrderingDep(static_cast<uint32_t>(s.findPendingIdx(cons))));
    assert(s.tryAdmitSpecific(cons, 2u, 72600ull));
    assert(s.markDispatched(cons, 3u, 2u, 72700ull));

    // (B) Shared surfaceKey hazards: RAW (W->R), WAW (W->W), WAR (R->W), and non-hazard RAR (R->R).
    s.reset(10u);
    assert(s.enqueueJob(makeReq(92u, 1u, 920u, kA825SchedTierBackground), 0ull, &bgHold));
    assert(s.admitNext(10u, 0ull, &picked) && picked == bgHold);
    assert(s.markDispatched(bgHold, 11u, 10u, 0ull));

    const uint64_t kSurf = UINT64_C(0x9E0020000);
    uint32_t sW1 = 0u, sR1 = 0u, sW2 = 0u;
    assert(s.enqueueJob(makeReq(30u, 1u, 300u, kA825SchedTierBackground, 0u, false, 0u, kSurf, true), 100ull, &sW1));
    assert(s.enqueueJob(makeReq(31u, 1u, 301u, kA825SchedTierBackground, 0u, false, 0u, kSurf, false), 110ull, &sR1));
    assert(s.enqueueJob(makeReq(32u, 1u, 302u, kA825SchedTierBackground, 0u, false, 0u, kSurf, true), 120ull, &sW2));

    // RAW (sR1 behind sW1) & WAW/WAR (sW2 behind sW1 and sR1) MUST reject forceAdmitSpecific!
    assert(!s.forceAdmitSpecific(sR1, 70000ull, true));
    assert(!s.forceAdmitSpecific(sW2, 70000ull, true));
    // Timeout boost on sW2 transitively boosts sR1 and sW1!
    assert(s.boostBlockingChainForTimeout(sW2, 70000ull) == 3u);
    assert(s.tryAdmitSpecific(sW1, 10u, 70000ull));
    // While sW1 is Admitted, sR1 and sW2 remain blocked under forceAdmitSpecific!
    assert(!s.forceAdmitSpecific(sR1, 70500ull, true));
    assert(!s.forceAdmitSpecific(sW2, 70500ull, true));
    // Dispatch sW1 -> sR1 unblocks, sW2 still blocked by WAR behind sR1!
    assert(s.markDispatched(sW1, 12u, 10u, 70600ull));
    assert(!s.forceAdmitSpecific(sW2, 70700ull, true));
    assert(s.tryAdmitSpecific(sR1, 10u, 70700ull));
    // While sR1 is Admitted, sW2 is still blocked (WAR)!
    assert(!s.forceAdmitSpecific(sW2, 70800ull, true));
    assert(s.markDispatched(sR1, 13u, 10u, 70900ull));
    // Dispatch sR1 -> sW2 admits cleanly!
    assert(s.tryAdmitSpecific(sW2, 10u, 71000ull));
    assert(s.markDispatched(sW2, 14u, 10u, 71100ull));

    // RAR (two concurrent readers on same surfaceKey, different queues): NOT an ordering hazard!
    uint32_t rA = 0u, rB = 0u;
    assert(s.enqueueJob(makeReq(40u, 1u, 400u, kA825SchedTierCompositor, 0u, false, 0u, kSurf, false), 80000ull, &rA));
    assert(s.enqueueJob(makeReq(41u, 1u, 401u, kA825SchedTierCompositor, 0u, false, 0u, kSurf, false), 80010ull, &rB));
    assert(!s.hasPendingOrderingDep(static_cast<uint32_t>(s.findPendingIdx(rB))));
    assert(s.tryAdmitSpecific(rA, 14u, 80020ull));
    assert(s.tryAdmitSpecific(rB, 14u, 80020ull));
    assert(s.markDispatched(rA, 15u, 14u, 80030ull));
    assert(s.markDispatched(rB, 16u, 14u, 80030ull));

    // (C) Explicit waitFence: respected by default forceAdmitSpecific(), escaped only with allowFenceEscape=true
    //     and NEVER escaped if a same-queue ordering dep exists!
    s.reset(20u);
    uint32_t wfHead = 0u, wfTail = 0u;
    assert(s.enqueueJob(makeReq(50u, 1u, 500u, kA825SchedTierNormal, 0u, false, 25u), 1000ull, &wfHead));
    assert(s.enqueueJob(makeReq(50u, 1u, 500u, kA825SchedTierNormal, 0u, false, 25u), 1010ull, &wfTail));
    assert(!s.forceAdmitSpecific(wfHead, 70000ull, false));  // waitFence 25 > obs 20, allowFenceEscape=false
    assert(!s.forceAdmitSpecific(wfTail, 70000ull, true));   // blocked by wfHead -> NEVER escapes!
    assert(s.forceAdmitSpecific(wfHead, 70000ull, true));    // head + allowFenceEscape=true -> escapes!
    assert(!s.forceAdmitSpecific(wfTail, 70100ull, true));   // wfHead Admitted -> wfTail STILL blocked!
    assert(s.markDispatched(wfHead, 21u, 20u, 70200ull));
    assert(!s.forceAdmitSpecific(wfTail, 70300ull, false));  // waitFence 25 still unreached
    assert(s.retireFence(25u, 70400ull) == 1u);
    assert(s.tryAdmitSpecific(wfTail, 25u, 70500ull));
    assert(s.markDispatched(wfTail, 26u, 25u, 70600ull));
}

// Faithful host model of Tb376fcAdreno825Ops.cpp's 2-phase scheduler + gA825.lock RB0 pipeline.
struct KmdSubmitHarness {
    std::mutex schedMtx;
    std::condition_variable schedCv;
    std::mutex rbMtx;
    Tb376fcA825Scheduler sched;
    uint32_t slotWaiters = 0u;
    std::atomic<bool> started{ true };
    std::atomic<uint32_t> observedFence{ 0u };
    uint32_t nextHwFence = 1u;
    uint32_t hardEscapeMs = kA825SchedHardEscapeMs;
    uint32_t enqueueTimeoutMs = 2000u;
    std::atomic<uint64_t> rbSubmits{ 0ull };
    std::atomic<uint64_t> rbSubmitsAfterStop{ 0ull };
    std::atomic<uint64_t> fifoInversions{ 0ull };
    std::atomic<uint64_t> unscheduledBypasses{ 0ull };

    static constexpr uint32_t kMaxClients = 16u;
    static constexpr uint32_t kMaxQueues = 4u;
    uint64_t lastRbEnqueueSeq[kMaxClients][kMaxQueues] = {};

    static uint64_t nowUs() {
        return static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
    }

    void init(uint32_t mode) {
        std::lock_guard<std::mutex> lk(schedMtx);
        sched.initForMode(mode);
        slotWaiters = 0u;
        started.store(true, std::memory_order_release);
        observedFence.store(0u, std::memory_order_release);
        nextHwFence = 1u;
        rbSubmits.store(0ull, std::memory_order_relaxed);
        rbSubmitsAfterStop.store(0ull, std::memory_order_relaxed);
        fifoInversions.store(0ull, std::memory_order_relaxed);
        unscheduledBypasses.store(0ull, std::memory_order_relaxed);
        for (uint32_t c = 0u; c < kMaxClients; ++c) {
            for (uint32_t q = 0u; q < kMaxQueues; ++q) {
                lastRbEnqueueSeq[c][q] = 0ull;
            }
        }
    }

    void notifyFence(uint32_t obs) {
        observedFence.store(obs, std::memory_order_release);
        std::lock_guard<std::mutex> lk(schedMtx);
        (void)sched.retireFence(obs, nowUs());
        if (sched.queuedCount > 0u || slotWaiters > 0u) {
            schedCv.notify_all();
        }
    }

    void stopGpu(bool callReset) {
        started.store(false, std::memory_order_release);
        std::lock_guard<std::mutex> lk(schedMtx);
        if (callReset) {
            sched.reset(observedFence.load(std::memory_order_acquire));
        }
        schedCv.notify_all();
    }

    int submit(
        const Tb376fcA825SchedSubmitReq &req,
        uint32_t *outFence,
        uint32_t holdBeforeRbUs = 0u,
        uint32_t rbHoldUs = 0u) {
        uint32_t schedJobId = 0u;
        uint64_t jobEnqueueSeq = 0ull;
        {
            std::unique_lock<std::mutex> lk(schedMtx);
            const uint64_t waitStartUs = nowUs();
            const uint64_t enqueueTimeoutUs = static_cast<uint64_t>(enqueueTimeoutMs) * 1000ull;

            bool enqueued = false;
            bool slotWaiterReg = false;
            int failRc = 0;
            uint64_t enterUs = waitStartUs;
            uint64_t prevPi = sched.stats.priorityInheritBoosts;
            for (;;) {
                if (!started.load(std::memory_order_acquire)) {
                    failRc = -1;
                    break;
                }
                const uint64_t curUs = nowUs();
                (void)sched.retireFence(observedFence.load(std::memory_order_acquire), curUs);
                prevPi = sched.stats.priorityInheritBoosts;
                if (sched.enqueueJob(req, curUs, &schedJobId)) {
                    enterUs = curUs;
                    const int slot = sched.findPendingIdx(schedJobId);
                    assert(slot >= 0);
                    jobEnqueueSeq = sched.pending[slot].enqueueSeq;
                    enqueued = true;
                    break;
                }
                if (curUs > waitStartUs && (curUs - waitStartUs) >= enqueueTimeoutUs) {
                    failRc = -7;
                    break;
                }
                if (!slotWaiterReg) {
                    slotWaiters++;
                    slotWaiterReg = true;
                }
                schedCv.wait_for(lk, std::chrono::microseconds(1000));
            }
            if (slotWaiterReg && slotWaiters > 0u) {
                slotWaiters--;
            }
            if (!enqueued) {
                if (sched.queuedCount > 0u || slotWaiters > 0u) {
                    schedCv.notify_all();
                }
                return (failRc != 0) ? failRc : -7;
            }
            if (sched.stats.priorityInheritBoosts > prevPi) {
                schedCv.notify_all();
            }

            bool admitted = false;
            int admitFailRc = 0;
            for (;;) {
                if (!started.load(std::memory_order_acquire)) {
                    (void)sched.cancelJob(schedJobId, sched.lastObservedFence, nowUs());
                    admitFailRc = -1;
                    break;
                }
                if (sched.findPendingIdx(schedJobId) < 0) {
                    admitFailRc = -7;
                    break;
                }
                const uint64_t curUs = nowUs();
                const uint32_t obs = observedFence.load(std::memory_order_acquire);
                if (sched.tryAdmitSpecific(schedJobId, obs, curUs)) {
                    admitted = true;
                    break;
                }
                const bool escaped = (curUs > enterUs) &&
                                     ((curUs - enterUs) >= static_cast<uint64_t>(hardEscapeMs) * 1000ull);
                if (escaped) {
                    if (sched.forceAdmitSpecific(schedJobId, curUs, true)) {
                        admitted = true;
                        break;
                    }
                    const uint32_t boosted = sched.boostBlockingChainForTimeout(schedJobId, curUs);
                    if (boosted > 0u) {
                        schedCv.notify_all();
                    }
                    schedCv.wait_for(lk, std::chrono::microseconds(1000));
                    continue;
                }
                const uint32_t stepUs = sched.nextWakeDelayUs(schedJobId, curUs);
                schedCv.wait_for(lk, std::chrono::microseconds(stepUs));
            }
            if (!admitted) {
                if (sched.queuedCount > 0u || slotWaiters > 0u) {
                    schedCv.notify_all();
                }
                return (admitFailRc != 0) ? admitFailRc : -1;
            }
        }

        if (schedJobId == 0u) {
            unscheduledBypasses.fetch_add(1ull, std::memory_order_relaxed);
        }
        if (holdBeforeRbUs > 0u) {
            std::this_thread::sleep_for(std::chrono::microseconds(holdBeforeRbUs));
        }

        int rc = 0;
        uint32_t assignedFence = 0u;
        {
            std::lock_guard<std::mutex> rbLk(rbMtx);
            if (!started.load(std::memory_order_acquire)) {
                rbSubmitsAfterStop.fetch_add(1ull, std::memory_order_relaxed);
                rc = -1;
            } else {
                if (req.clientId < kMaxClients && req.queueId < kMaxQueues) {
                    if (jobEnqueueSeq <= lastRbEnqueueSeq[req.clientId][req.queueId]) {
                        fifoInversions.fetch_add(1ull, std::memory_order_relaxed);
                    }
                    lastRbEnqueueSeq[req.clientId][req.queueId] = jobEnqueueSeq;
                }
                assignedFence = nextHwFence;
                nextHwFence = tb376fcA825SchedAdvanceFence(nextHwFence);
                rbSubmits.fetch_add(1ull, std::memory_order_relaxed);
                if (rbHoldUs > 0u) {
                    std::this_thread::sleep_for(std::chrono::microseconds(rbHoldUs));
                }
            }
        }
        if (outFence) *outFence = assignedFence;

        {
            std::lock_guard<std::mutex> lk(schedMtx);
            const uint32_t obsPost = started.load(std::memory_order_acquire)
                ? observedFence.load(std::memory_order_acquire)
                : sched.lastObservedFence;
            if (rc == 0) {
                (void)sched.markDispatched(schedJobId, assignedFence, obsPost, nowUs());
            } else {
                (void)sched.cancelJob(schedJobId, obsPost, nowUs());
            }
            if (sched.queuedCount > 0u || slotWaiters > 0u) {
                schedCv.notify_all();
            }
        }
        return rc;
    }
};

// 15. Full pending queue (128 slots): no bypass, immediate slot wakeup, hard backpressure
//     timeout fail-closed (-7 -> kIOReturnBusy), and stopped-GPU teardown cancellation.
static void testFullQueueBackpressureAndStoppedGpuTeardown() {
    KmdSubmitHarness h;
    h.init(kA825SchedModeBalanced);

    // (A) Fill all kA825SchedMaxPending (128) slots; spawn waiter thread; verify it waits
    //     (zero bypass!) and wakes immediately when 1 slot frees via markDispatched().
    std::vector<uint32_t> filledIds;
    filledIds.reserve(kA825SchedMaxPending);
    {
        std::lock_guard<std::mutex> lk(h.schedMtx);
        for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
            uint32_t jid = 0u;
            assert(h.sched.enqueueJob(makeReq(5u, 1u, 500u, kA825SchedTierNormal), 100ull + i, &jid));
            filledIds.push_back(jid);
        }
        // Admit slot 0 so it can be markDispatched to free a slot.
        assert(h.sched.tryAdmitSpecific(filledIds[0], 0u, 500ull));
    }

    std::atomic<bool> waiterDone{ false };
    std::atomic<int> waiterRc{ 999 };
    std::thread slotWaiter([&]() {
        uint32_t f = 0u;
        // Different client/queue so once enqueued it can admit as soon as its turn arrives.
        waiterRc.store(h.submit(makeReq(1u, 1u, 10u, kA825SchedTierCompositor), &f), std::memory_order_release);
        waiterDone.store(true, std::memory_order_release);
    });

    // Wait until slotWaiter is actively parked in Phase 1 (slotWaiters == 1).
    for (uint32_t i = 0u; i < 200u; ++i) {
        {
            std::lock_guard<std::mutex> lk(h.schedMtx);
            if (h.slotWaiters == 1u) break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    {
        std::lock_guard<std::mutex> lk(h.schedMtx);
        assert(h.slotWaiters == 1u);
    }
    assert(!waiterDone.load(std::memory_order_acquire));
    assert(h.rbSubmits.load(std::memory_order_acquire) == 0ull);  // ZERO bypass!

    // Free slot 0 via markDispatched -> wakes slotWaiter immediately!
    {
        std::lock_guard<std::mutex> lk(h.schedMtx);
        assert(h.sched.markDispatched(filledIds[0], 1u, 0u, 1000ull));
        assert(h.slotWaiters == 1u);
        h.schedCv.notify_all();
    }
    slotWaiter.join();
    assert(waiterDone.load(std::memory_order_acquire));
    assert(waiterRc.load(std::memory_order_acquire) == 0);
    assert(h.unscheduledBypasses.load(std::memory_order_acquire) == 0ull);
    assert(h.rbSubmits.load(std::memory_order_acquire) == 1ull);

    // (B) Full-queue hard backpressure timeout: when all 128 slots stay occupied with no
    //     progress, submit MUST fail closed with -7 (kIOReturnBusy) and NEVER bypass!
    h.init(kA825SchedModeBalanced);
    h.enqueueTimeoutMs = 25u;  // Fast deterministic bound for unit test.
    {
        std::lock_guard<std::mutex> lk(h.schedMtx);
        for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
            uint32_t jid = 0u;
            assert(h.sched.enqueueJob(makeReq(6u, 1u, 600u, kA825SchedTierNormal), 100ull + i, &jid));
        }
    }
    uint32_t busyFence = 0u;
    const int busyRc = h.submit(makeReq(6u, 1u, 600u, kA825SchedTierCompositor), &busyFence);
    assert(busyRc == -7);
    assert(h.rbSubmits.load(std::memory_order_acquire) == 0ull);
    assert(h.unscheduledBypasses.load(std::memory_order_acquire) == 0ull);
    assert(h.slotWaiters == 0u);

    // (C) Stopped GPU teardown cleanly cancels queued jobs AND slot waiters without submitting!
    //     Test without pre-reset so threads hit the !started -> cancelJob() path directly.
    h.init(kA825SchedModeStrictTail);
    h.enqueueTimeoutMs = 2000u;
    {
        // Occupy BG inflight slot so spawned BG threads park in Phase 2 (Queued).
        std::lock_guard<std::mutex> lk(h.schedMtx);
        uint32_t blocker = 0u;
        assert(h.sched.enqueueJob(makeReq(9u, 0u, 900u, kA825SchedTierBackground), 0ull, &blocker));
        assert(h.sched.tryAdmitSpecific(blocker, 0u, 0ull));
        assert(h.sched.markDispatched(blocker, 1u, 0u, 0ull));
    }
    constexpr uint32_t kQueuedStopThreads = 6u;
    std::vector<std::thread> stopThreads;
    std::atomic<uint32_t> failClosedCount{ 0u };
    for (uint32_t t = 0u; t < kQueuedStopThreads; ++t) {
        stopThreads.emplace_back([&, t]() {
            uint32_t f = 0u;
            const int rc = h.submit(makeReq(2u + t, 0u, 200u + t, kA825SchedTierBackground), &f);
            if (rc == -1) {
                failClosedCount.fetch_add(1u, std::memory_order_relaxed);
            }
        });
    }
    // Wait until all 6 threads are queued in Phase 2.
    for (uint32_t i = 0u; i < 500u; ++i) {
        {
            std::lock_guard<std::mutex> lk(h.schedMtx);
            if (h.sched.queuedCount == kQueuedStopThreads) break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    {
        std::lock_guard<std::mutex> lk(h.schedMtx);
        assert(h.sched.queuedCount == kQueuedStopThreads);
    }
    h.stopGpu(/*callReset=*/false);
    for (auto &th : stopThreads) th.join();
    assert(failClosedCount.load(std::memory_order_acquire) == kQueuedStopThreads);
    assert(h.rbSubmits.load(std::memory_order_acquire) == 0ull);
    assert(h.rbSubmitsAfterStop.load(std::memory_order_acquire) == 0ull);
    {
        std::lock_guard<std::mutex> lk(h.schedMtx);
        assert(h.sched.queuedCount == 0u && h.sched.admittedCount == 0u);
        assert(h.sched.stats.canceledTotal == kQueuedStopThreads);
    }

    // Also test stopped GPU while a waiter is blocked in Phase 1 (full 128-slot table)!
    h.init(kA825SchedModeBalanced);
    {
        std::lock_guard<std::mutex> lk(h.schedMtx);
        for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
            uint32_t jid = 0u;
            assert(h.sched.enqueueJob(makeReq(3u, 0u, 300u, kA825SchedTierNormal), 100ull + i, &jid));
        }
    }
    std::atomic<int> phase1StopRc{ 999 };
    std::thread phase1Waiter([&]() {
        uint32_t f = 0u;
        phase1StopRc.store(h.submit(makeReq(4u, 0u, 400u, kA825SchedTierNormal), &f), std::memory_order_release);
    });
    for (uint32_t i = 0u; i < 200u; ++i) {
        {
            std::lock_guard<std::mutex> lk(h.schedMtx);
            if (h.slotWaiters == 1u) break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    h.stopGpu(/*callReset=*/true);
    phase1Waiter.join();
    assert(phase1StopRc.load(std::memory_order_acquire) == -1);
    assert(h.rbSubmits.load(std::memory_order_acquire) == 0ull);
    assert(h.slotWaiters == 0u);

    // (D) Multi-threaded exact Bug 3a reproducer: Thread A holds Admitted state across >25 ms
    //     (with hardEscapeMs=10 ms) while Thread B on the SAME (clientId, queueId) hits escape!
    h.init(kA825SchedModeBalanced);
    h.hardEscapeMs = 10u;
    std::atomic<bool> aDone{ false };
    std::thread thA([&]() {
        uint32_t f = 0u;
        const int rc = h.submit(makeReq(4u, 2u, 400u, kA825SchedTierNormal), &f, /*holdBeforeRbUs=*/25000u);
        assert(rc == 0);
        aDone.store(true, std::memory_order_release);
    });
    // Wait until A is Admitted (in-flight between schedMtx and rbMtx).
    for (uint32_t i = 0u; i < 200u; ++i) {
        {
            std::lock_guard<std::mutex> lk(h.schedMtx);
            if (h.sched.admittedCount == 1u) break;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
    std::thread thB([&]() {
        uint32_t f = 0u;
        const int rc = h.submit(makeReq(4u, 2u, 400u, kA825SchedTierNormal), &f);
        assert(rc == 0);
        // B must NEVER complete before A dispatched!
        assert(aDone.load(std::memory_order_acquire) || h.fifoInversions.load(std::memory_order_acquire) == 0ull);
    });
    thA.join();
    thB.join();
    assert(h.fifoInversions.load(std::memory_order_acquire) == 0ull);
    assert(h.rbSubmits.load(std::memory_order_acquire) == 2ull);
}

// 16. Multi-threaded concurrent submit stress test under ASan+UBSan verifying
//     0 FIFO inversions and 0 unscheduled bypasses across 12,000+ ops (including
//     full-queue saturation, shared-queue contention, aging, and escape paths!).
static void testMultiThreadedConcurrentSubmitStress() {
    KmdSubmitHarness h;
    h.init(kA825SchedModeStrictTail);
    h.hardEscapeMs = 15u;       // Exercise timeout escape & chain-boost paths under load.
    h.enqueueTimeoutMs = 5000u; // Generous under ASan+UBSan thread scheduling.

    constexpr uint32_t kNumWorkers = 12u;
    constexpr uint32_t kOpsPerWorker = 1024u;  // 12 * 1024 = 12,288 concurrent submits!
    constexpr uint64_t kExpectedTotal = static_cast<uint64_t>(kNumWorkers) * kOpsPerWorker;

    std::atomic<bool> stopRetirer{ false };
    std::thread retirer([&]() {
        uint32_t lastRetired = 0u;
        while (!stopRetirer.load(std::memory_order_acquire)) {
            uint32_t latestFence = 0u;
            {
                std::lock_guard<std::mutex> rbLk(h.rbMtx);
                latestFence = (h.nextHwFence > 1u) ? (h.nextHwFence - 1u) : 0u;
            }
            if (latestFence != 0u && tb376fcA825SchedFenceNewer(latestFence, lastRetired)) {
                // Retire in small batches so inflight caps actively throttle & queue up work!
                const uint32_t step = lastRetired + 2u;
                lastRetired = tb376fcA825SchedFenceNewer(latestFence, step) ? step : latestFence;
                h.notifyFence(lastRetired);
            }
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    });

    std::vector<std::thread> workers;
    workers.reserve(kNumWorkers);
    for (uint32_t w = 0u; w < kNumWorkers; ++w) {
        workers.emplace_back([&, w]() {
            // Deliberately map multiple threads onto overlapping (clientId, queueId) pairs
            // to maximize same-queue FIFO races alongside cross-tier preemption!
            const uint32_t cid = 1u + (w % 4u);  // client 1..4 (3 threads per client!)
            const uint64_t qid = (w / 4u) % 2u;  // queues 0..1 (overlapping threads on same queue!)
            const uint8_t tier = (cid == 1u)
                ? static_cast<uint8_t>(kA825SchedTierCompositor)
                : static_cast<uint8_t>(1u + (w % 4u));
            for (uint32_t i = 0u; i < kOpsPerWorker; ++i) {
                uint32_t f = 0u;
                const int rc = h.submit(makeReq(cid, qid, cid * 100u + w, tier), &f);
                assert(rc == 0);
                assert(f != 0u);
            }
        });
    }

    for (auto &th : workers) {
        th.join();
    }
    stopRetirer.store(true, std::memory_order_release);
    retirer.join();

    // Final fence drain.
    uint32_t finalFence = 0u;
    {
        std::lock_guard<std::mutex> rbLk(h.rbMtx);
        finalFence = (h.nextHwFence > 1u) ? (h.nextHwFence - 1u) : 0u;
    }
    if (finalFence != 0u) {
        h.notifyFence(finalFence);
    }

    assert(h.fifoInversions.load(std::memory_order_acquire) == 0ull);
    assert(h.unscheduledBypasses.load(std::memory_order_acquire) == 0ull);
    assert(h.rbSubmits.load(std::memory_order_acquire) == kExpectedTotal);
    {
        std::lock_guard<std::mutex> lk(h.schedMtx);
        assert(h.sched.queuedCount == 0u);
        assert(h.sched.admittedCount == 0u);
        assert(h.sched.inflightCount == 0u);
        assert(h.slotWaiters == 0u);
        assert(h.sched.stats.dispatchedTotal == kExpectedTotal);
        assert(h.sched.stats.retiredTotal == kExpectedTotal);
    }

    // Sub-phase B: Full-queue saturation stress under multi-threaded contention!
    // Pin 120/128 pending slots with an unretired waitFence so only 8 free slots remain,
    // then run 16 concurrent submitter threads (2,048 ops) continuously colliding with the
    // 128-slot ceiling (Phase 1 slotWaiters <-> markDispatched wakeup) + shared-queue FIFO!
    h.init(kA825SchedModeBalanced);
    h.hardEscapeMs = 20u;
    h.enqueueTimeoutMs = 5000u;
    std::vector<uint32_t> pinnedIds;
    constexpr uint32_t kPinnedSlots = kA825SchedMaxPending - 8u;
    pinnedIds.reserve(kPinnedSlots);
    {
        std::lock_guard<std::mutex> lk(h.schedMtx);
        for (uint32_t i = 0u; i < kPinnedSlots; ++i) {
            uint32_t jid = 0u;
            // Distinct clientId=99, waitFence=0x70000000 so these 120 jobs stay queued
            // and never block workers' queues, while pinning 120/128 pending table slots!
            assert(h.sched.enqueueJob(
                makeReq(99u, i, 9900u, kA825SchedTierBackground, 0u, false, UINT32_C(0x70000000)),
                100ull + i,
                &jid));
            pinnedIds.push_back(jid);
        }
        assert(h.sched.queuedCount == kPinnedSlots);
    }

    constexpr uint32_t kSatWorkers = 16u;
    constexpr uint32_t kSatOpsPerWorker = 128u;  // 16 * 128 = 2,048 ops competing for 8 slots!
    constexpr uint64_t kSatExpected = static_cast<uint64_t>(kSatWorkers) * kSatOpsPerWorker;

    std::atomic<bool> stopSatRetirer{ false };
    std::thread satRetirer([&]() {
        uint32_t lastRet = 0u;
        while (!stopSatRetirer.load(std::memory_order_acquire)) {
            uint32_t latestF = 0u;
            {
                std::lock_guard<std::mutex> rbLk(h.rbMtx);
                latestF = (h.nextHwFence > 1u) ? (h.nextHwFence - 1u) : 0u;
            }
            if (latestF != 0u && tb376fcA825SchedFenceNewer(latestF, lastRet)) {
                lastRet = latestF;
                h.notifyFence(lastRet);
            }
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    });

    std::vector<std::thread> satWorkers;
    satWorkers.reserve(kSatWorkers);
    for (uint32_t w = 0u; w < kSatWorkers; ++w) {
        satWorkers.emplace_back([&, w]() {
            const uint32_t cid = 1u + (w % 4u);
            const uint64_t qid = (w / 4u) % 2u;
            const uint8_t tier = (cid == 1u)
                ? static_cast<uint8_t>(kA825SchedTierCompositor)
                : static_cast<uint8_t>(1u + (w % 4u));
            for (uint32_t i = 0u; i < kSatOpsPerWorker; ++i) {
                uint32_t f = 0u;
                const int rc = h.submit(makeReq(cid, qid, cid * 100u + w, tier), &f);
                assert(rc == 0);
                assert(f != 0u);
            }
        });
    }
    for (auto &th : satWorkers) th.join();
    stopSatRetirer.store(true, std::memory_order_release);
    satRetirer.join();

    {
        uint32_t finalF = 0u;
        {
            std::lock_guard<std::mutex> rbLk(h.rbMtx);
            finalF = (h.nextHwFence > 1u) ? (h.nextHwFence - 1u) : 0u;
        }
        if (finalF != 0u) h.notifyFence(finalF);
        std::lock_guard<std::mutex> lk(h.schedMtx);
        assert(h.sched.stats.peakPending == kA825SchedMaxPending);
        for (uint32_t jid : pinnedIds) {
            assert(h.sched.cancelJob(jid, finalF, KmdSubmitHarness::nowUs()));
        }
        assert(h.sched.queuedCount == 0u);
        assert(h.sched.admittedCount == 0u);
        assert(h.sched.inflightCount == 0u);
        assert(h.slotWaiters == 0u);
        assert(h.sched.stats.dispatchedTotal == kSatExpected);
        assert(h.sched.stats.retiredTotal == kSatExpected);
        assert(h.sched.stats.canceledTotal == kPinnedSlots);
    }
    assert(h.fifoInversions.load(std::memory_order_acquire) == 0ull);
    assert(h.unscheduledBypasses.load(std::memory_order_acquire) == 0ull);
    assert(h.rbSubmits.load(std::memory_order_acquire) == kSatExpected);
}

}  // namespace

int main() {
    testWrapSafeFenceArithmetic();
    testClientPriorityClassification();
    testCompositorPreemptionAndFiveTierOrdering();
    testPerQueueFifoInvariance();
    testPriorityInheritanceDeadlockPrevention();
    testSharedSurfaceProducerBoost();
    testAntiStarvationAgingBound();
    testBoundedInflightDepthModes();
    testMultiThreadedSpecificAdmitCancelAndEarlyRetire();
    testCapacityGuardAndRandomizedSoak();
    testPerfTraceEventPackingHelpers();
    testForceAdmitSameQueueAdmittedReproducer();
    testMultiJobFifoChainTimeout();
    testDepAndSurfaceHazardPreservedUnderForceAdmit();
    testFullQueueBackpressureAndStoppedGpuTeardown();
    testMultiThreadedConcurrentSubmitStress();
    std::printf(
        "PASS: Adreno 825 KMD SW Priority Scheduler (wrap-safe 32b fences, Metal prio/role classification, "
        "compositor preemption, 5-tier ordering, per-queue FIFO invariance, transitive PI deadlock prevention, "
        "surface RAW/WAW/WAR boost, 16ms anti-starvation aging, FIFO/Balanced/StrictTail inflight caps, "
        "forceAdmit FIFO/dep/surface guards, 128-slot backpressure & teardown cancel, 12288-op MT stress, "
        "KMD perf events 6..10) ASan+UBSan\n");
    return 0;
}
