// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adreno 825 (Gen8.6.0) Dependency-Preserving Software Priority Scheduler &
// Queue Telemetry Helpers.
//
// Pure C++17 freestanding kernel-safe header:
//   - Zero FP/SIMD instructions (-mgeneral-regs-only safe)
//   - Zero heap allocations in the scheduling fast path (fixed slot tables)
//   - Zero libc builtins (explicit byte-copy/zero loops for WC-audited TU parity)
//   - Strict per-(clientId, queueId) FIFO ordering
//   - Transitive priority inheritance over explicit job/fence/surface dependencies
//   - Bounded RB0 inflight depth for non-compositor work + anti-starvation aging
//   - Wrap-safe 32-bit modular fence arithmetic (0xFFFFFFFF -> 0x00000001)
#ifndef TB376FC_ADRENO825_SCHEDULER_H
#define TB376FC_ADRENO825_SCHEDULER_H

#include <stddef.h>
#include <stdint.h>

// ============================================================================
// 1. Constants, Tiers, Modes & Priority/Role Definitions
// ============================================================================
static constexpr uint32_t kA825SchedMaxPending       = 128u;
static constexpr uint32_t kA825SchedMaxInflight      = 32u;
static constexpr uint32_t kA825SchedHardEscapeMs     = 60u;
static constexpr uint32_t kA825SchedEnqueueTimeoutMs = 2000u;
static constexpr uint32_t kA825SchedVisitedWords     = (kA825SchedMaxPending + 63u) / 64u;
static_assert(kA825SchedMaxPending <= 255u, "Pending slot index must fit in uint8_t");

enum Tb376fcA825SchedMode : uint32_t {
    kA825SchedModeFifo       = 0u,  // FIFO passthrough (unit-test baseline reference)
    kA825SchedModeBalanced   = 1u,  // Priority scheduler + balanced non-compositor inflight caps (default)
    kA825SchedModeStrictTail = 2u,  // Priority scheduler + strict normal/background cap (max 1 ahead of compositor)
};

enum Tb376fcA825SchedTier : uint8_t {
    kA825SchedTierCompositor    = 0u,  // backboardd / RenderServer
    kA825SchedTierInteractiveFg = 1u,  // Interactive foreground UI (SpringBoard, Spotlight, High/NormalHigh FG Metal)
    kA825SchedTierRealtimeMedia = 2u,  // Realtime camera / video capture, decode & conferencing
    kA825SchedTierNormal        = 3u,  // Standard foreground app workloads
    kA825SchedTierBackground    = 4u,  // Background / utility / low-priority daemons
    kA825SchedTierCount         = 5u,
};

// Metal MTLGPUPriority numbering (mirrors NativeAdrenoABI.h NativeAdrenoAbiPriority).
enum Tb376fcA825MetalPrio : uint32_t {
    kA825MetalPrioHigh       = 0u,
    kA825MetalPrioNormal     = 1u,
    kA825MetalPrioLow        = 2u,
    kA825MetalPrioDisabled   = 3u,
    kA825MetalPrioNormalHigh = 4u,
    kA825MetalPrioRealTime   = 5u,
};

// Darwin task GPU roles (mirrors XNU sys/resource_private.h PRIO_DARWIN_GPU_*).
enum Tb376fcA825GpuRole : int32_t {
    kA825GpuRoleUnknown    = 0,
    kA825GpuRoleAllow      = 1,
    kA825GpuRoleDeny       = 2,
    kA825GpuRoleBackground = 3,
    kA825GpuRoleUtility    = 4,
    kA825GpuRoleUiNonFocal = 5,
    kA825GpuRoleUi         = 6,
    kA825GpuRoleUiFocal    = 7,
};

// Priority boost provenance flags (bitmask on Tb376fcA825SchedJob.boostFlags).
static constexpr uint8_t kA825SchedBoostDep      = (1u << 0);  // Explicit job/surface dependency PI
static constexpr uint8_t kA825SchedBoostFifo     = (1u << 1);  // Same-queue FIFO predecessor PI
static constexpr uint8_t kA825SchedBoostAging    = (1u << 2);  // Anti-starvation periodic aging
static constexpr uint8_t kA825SchedBoostDeadline = (1u << 3);  // Hard wait-deadline promotion
static constexpr uint8_t kA825SchedBoostWaiter   = (1u << 4);  // External fence/client waiter PI

// Locked PerfTrace event type IDs for KMD submit/queue/IRQ telemetry.
static constexpr uint16_t kA825PerfEvtSubmitEnter  = 6u;
static constexpr uint16_t kA825PerfEvtLockAcquired = 7u;
static constexpr uint16_t kA825PerfEvtRbWrite      = 8u;
static constexpr uint16_t kA825PerfEvtGpuExecSpan  = 9u;
static constexpr uint16_t kA825PerfEvtFenceIrq     = 10u;

static constexpr uint16_t kA825PerfFlagIrqCtx      = UINT16_C(0x0010);
static constexpr uint16_t kA825PerfFlagGpuClk      = UINT16_C(0x0020);
static constexpr uint16_t kA825PerfFlagCompositor  = UINT16_C(0x0100);

// ============================================================================
// 2. Freestanding Helpers & Wrap-Safe 32-Bit Modular Fence Arithmetic
// ============================================================================
static inline void tb376fcA825SchedZeroBytes(void *dst, size_t n) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0u; i < n; ++i) {
        p[i] = 0u;
    }
}

static inline bool tb376fcA825SchedHasPrefix(const char *s, const char *pfx) {
    if (!s || !pfx) return false;
    for (size_t i = 0u; pfx[i] != '\0'; ++i) {
        if (s[i] != pfx[i]) return false;
    }
    return true;
}

// Pure-unsigned wrap-safe 32-bit modular comparisons (zero signed overflow UB).
// Valid for any in-flight window < 2^31 fences; fence 0 means "no fence".
static inline bool tb376fcA825SchedFenceReached(uint32_t observed, uint32_t target) {
    if (target == 0u) return true;
    return static_cast<uint32_t>(observed - target) < UINT32_C(0x80000000);
}

static inline bool tb376fcA825SchedFenceNeedsWait(uint32_t observed, uint32_t target) {
    return !tb376fcA825SchedFenceReached(observed, target);
}

static inline bool tb376fcA825SchedFenceNewer(uint32_t candidate, uint32_t reference) {
    return (candidate != reference) &&
           (static_cast<uint32_t>(candidate - reference) < UINT32_C(0x80000000));
}

static inline uint32_t tb376fcA825SchedFenceDistance(uint32_t newer, uint32_t older) {
    if (!tb376fcA825SchedFenceNewer(newer, older)) return 0u;
    return static_cast<uint32_t>(newer - older);
}

static inline uint32_t tb376fcA825SchedAdvanceFence(uint32_t currentFence) {
    const uint32_t next = currentFence + 1u;
    return (next == 0u) ? 1u : next;
}

// ============================================================================
// 3. Process, GPU Role & Metal Priority Tier Classification
// ============================================================================
static inline bool tb376fcA825SchedIsCompositorProc(const char *procName) {
    if (!procName || procName[0] == '\0') return false;
    return tb376fcA825SchedHasPrefix(procName, "backboardd") ||
           tb376fcA825SchedHasPrefix(procName, "RenderServer");
}

static inline bool tb376fcA825SchedIsInteractiveUiProc(const char *procName) {
    if (!procName || procName[0] == '\0') return false;
    return tb376fcA825SchedHasPrefix(procName, "SpringBoard") ||
           tb376fcA825SchedHasPrefix(procName, "Spotlight") ||
           tb376fcA825SchedHasPrefix(procName, "PosterBoard") ||
           tb376fcA825SchedHasPrefix(procName, "DockFolderViewSe") ||
           tb376fcA825SchedHasPrefix(procName, "ControlCenter");
}

static inline bool tb376fcA825SchedIsRealtimeMediaProc(const char *procName) {
    if (!procName || procName[0] == '\0') return false;
    return tb376fcA825SchedHasPrefix(procName, "cameracaptured") ||
           tb376fcA825SchedHasPrefix(procName, "avconferenced") ||
           tb376fcA825SchedHasPrefix(procName, "UVCAssistant") ||
           tb376fcA825SchedHasPrefix(procName, "FaceTime") ||
           tb376fcA825SchedHasPrefix(procName, "Camera") ||
           tb376fcA825SchedHasPrefix(procName, "BarcodeScanner") ||
           tb376fcA825SchedHasPrefix(procName, "PhotoBooth") ||
           tb376fcA825SchedHasPrefix(procName, "Magnifier") ||
           tb376fcA825SchedHasPrefix(procName, "VTDecoder") ||
           tb376fcA825SchedHasPrefix(procName, "VTEncoder") ||
           tb376fcA825SchedHasPrefix(procName, "mediaserverd");
}

static inline bool tb376fcA825SchedIsBackgroundDaemonProc(const char *procName) {
    if (!procName || procName[0] == '\0') return false;
    return tb376fcA825SchedHasPrefix(procName, "mediaanalysisd") ||
           tb376fcA825SchedHasPrefix(procName, "iconservicesagent") ||
           tb376fcA825SchedHasPrefix(procName, "iconservicesd") ||
           tb376fcA825SchedHasPrefix(procName, "duetexpertd") ||
           tb376fcA825SchedHasPrefix(procName, "searchd") ||
           tb376fcA825SchedHasPrefix(procName, "MTLCompilerService");
}

static inline bool tb376fcA825SchedIsBgRole(int32_t gpuRole) {
    return (gpuRole == kA825GpuRoleDeny) ||
           (gpuRole == kA825GpuRoleBackground) ||
           (gpuRole == kA825GpuRoleUtility);
}

static inline uint32_t tb376fcA825SchedEffectiveMetalPrio(
    bool hasExplicitPriority,
    uint32_t prioFg,
    uint32_t prioBg,
    int32_t gpuRole) {
    const bool bgRole = tb376fcA825SchedIsBgRole(gpuRole);
    if (!hasExplicitPriority) {
        return bgRole ? kA825MetalPrioLow : kA825MetalPrioNormal;
    }
    return bgRole ? prioBg : prioFg;
}

static inline Tb376fcA825SchedTier tb376fcA825ClassifyClientTier(
    bool isCompositor,
    const char *procName,
    bool hasExplicitPriority,
    uint32_t prioFg,
    uint32_t prioBg,
    int32_t gpuRole) {
    if (isCompositor || tb376fcA825SchedIsCompositorProc(procName)) {
        return kA825SchedTierCompositor;
    }

    const bool bgRole = tb376fcA825SchedIsBgRole(gpuRole);
    const uint32_t metalPrio = tb376fcA825SchedEffectiveMetalPrio(
        hasExplicitPriority, prioFg, prioBg, gpuRole);
    const bool isRealtimeProc = tb376fcA825SchedIsRealtimeMediaProc(procName);

    if (bgRole) {
        // System camera/video daemons frequently run under background task roles
        // while actively serving live capture or conferencing.
        if (isRealtimeProc && metalPrio != kA825MetalPrioDisabled) {
            return kA825SchedTierRealtimeMedia;
        }
        if (metalPrio == kA825MetalPrioRealTime) {
            return kA825SchedTierRealtimeMedia;
        }
        return kA825SchedTierBackground;
    }

    if (isRealtimeProc) {
        return kA825SchedTierRealtimeMedia;
    }

    if (metalPrio == kA825MetalPrioLow ||
        metalPrio == kA825MetalPrioDisabled ||
        tb376fcA825SchedIsBackgroundDaemonProc(procName)) {
        return kA825SchedTierBackground;
    }

    if (tb376fcA825SchedIsInteractiveUiProc(procName)) {
        return kA825SchedTierInteractiveFg;
    }

    if (hasExplicitPriority &&
        (metalPrio == kA825MetalPrioHigh ||
         metalPrio == kA825MetalPrioNormalHigh ||
         metalPrio == kA825MetalPrioRealTime)) {
        return kA825SchedTierInteractiveFg;
    }

    if (gpuRole == kA825GpuRoleUiFocal && metalPrio == kA825MetalPrioHigh) {
        return kA825SchedTierInteractiveFg;
    }

    return kA825SchedTierNormal;
}

// ============================================================================
// 4. Scheduler Configuration, Job Records & Telemetry Structures
// ============================================================================
struct Tb376fcA825SchedConfig {
    uint32_t mode;               // Tb376fcA825SchedMode (0=FIFO, 1=Balanced, 2=StrictTail)
    uint32_t maxTotalInflight;   // Hard ceiling across all tiers in RB0 (<= kA825SchedMaxInflight)
    uint32_t maxCompInflight;    // Max compositor/Tier-0 inflight jobs in RB0
    uint32_t maxFgInflight;      // Max non-compositor inflight jobs for InteractiveFg / RealtimeMedia
    uint32_t maxNormalInflight;  // Max non-compositor inflight jobs for Normal
    uint32_t maxBgInflight;      // Max non-compositor inflight jobs for Background
    uint32_t ageStepUs;          // Promote 1 tier per ageStepUs waited (0 disables step aging)
    uint32_t hardDeadlineUs;     // Unconditional promotion to Tier 0 after hardDeadlineUs
};

static inline Tb376fcA825SchedConfig tb376fcA825MakeSchedConfig(uint32_t mode) {
    Tb376fcA825SchedConfig cfg{};
    cfg.mode = (mode > kA825SchedModeStrictTail) ? kA825SchedModeStrictTail : mode;
    cfg.maxTotalInflight = 6u;
    cfg.maxCompInflight = 4u;
    cfg.maxFgInflight = 2u;
    cfg.maxNormalInflight = (cfg.mode >= kA825SchedModeStrictTail) ? 1u : 2u;
    cfg.maxBgInflight = 1u;
    cfg.ageStepUs = 4000u;        // 4 ms per tier step -> BG reaches Tier 0 in 16 ms
    cfg.hardDeadlineUs = 16000u;  // 16 ms guaranteed anti-starvation / IPC-deadlock bound
    return cfg;
}

enum Tb376fcA825SchedJobState : uint8_t {
    kA825SchedJobFree     = 0u,
    kA825SchedJobQueued   = 1u,
    kA825SchedJobAdmitted = 2u,
};

struct Tb376fcA825SchedSubmitReq {
    uint32_t clientId;
    uint64_t queueId;
    uint32_t pid;
    uint8_t  baseTier;
    bool     depRequiresCompletion;
    bool     surfaceWrite;
    uint32_t waitFence;
    uint32_t depJobId;
    uint64_t surfaceKey;
};

struct Tb376fcA825SchedJob {
    uint8_t  state;
    uint8_t  baseTier;
    uint8_t  effectiveTier;
    uint8_t  boostFlags;
    bool     depRequiresCompletion;
    bool     surfaceWrite;
    uint16_t pad0;
    uint32_t jobId;
    uint32_t clientId;
    uint32_t pid;
    uint32_t waitFence;
    uint32_t depJobId;
    uint64_t queueId;
    uint64_t surfaceKey;
    uint64_t enqueueUs;
    uint64_t enqueueSeq;
};

struct Tb376fcA825InflightJob {
    bool     active;
    uint8_t  baseTier;
    uint8_t  effectiveTier;
    bool     surfaceWrite;
    uint32_t fence;
    uint32_t jobId;
    uint32_t clientId;
    uint32_t pid;
    uint64_t queueId;
    uint64_t surfaceKey;
    uint64_t dispatchUs;
};

struct Tb376fcA825SchedStats {
    uint64_t enqueuedTotal;
    uint64_t dispatchedTotal;
    uint64_t retiredTotal;
    uint64_t canceledTotal;
    uint64_t compositorPreemptions;  // Compositor admitted ahead of queued lower-tier work
    uint64_t priorityInheritBoosts;  // Jobs promoted due to dependency / FIFO / waiter PI
    uint64_t agingPromotions;        // Dispatches that relied on aging / deadline promotion
    uint64_t capThrottles;           // Times admission held back by inflight depth cap
    uint64_t maxWaitUs;
    uint32_t peakPending;
    uint32_t peakInflight;
};

// ============================================================================
// 5. Dependency-Preserving Software Priority Scheduler State Machine
// ============================================================================
struct Tb376fcA825Scheduler {
    Tb376fcA825SchedConfig config;
    Tb376fcA825SchedStats  stats;
    uint32_t nextJobId;
    uint32_t lastObservedFence;
    uint32_t lastDispatchedFence;
    uint32_t lastDispatchedPid;
    uint32_t queuedCount;
    uint32_t admittedCount;
    uint32_t inflightCount;
    uint64_t nextEnqueueSeq;
    Tb376fcA825SchedJob    pending[kA825SchedMaxPending];
    Tb376fcA825InflightJob inflight[kA825SchedMaxInflight];

    static inline uint8_t clampTier(uint8_t tier) {
        return (tier < kA825SchedTierCount) ? tier : static_cast<uint8_t>(kA825SchedTierBackground);
    }

    void init(const Tb376fcA825SchedConfig &cfg) {
        tb376fcA825SchedZeroBytes(this, sizeof(*this));
        config = cfg;
        if (config.maxTotalInflight == 0u || config.maxTotalInflight > kA825SchedMaxInflight) {
            config.maxTotalInflight = kA825SchedMaxInflight;
        }
        if (config.maxCompInflight == 0u || config.maxCompInflight > config.maxTotalInflight) {
            config.maxCompInflight = config.maxTotalInflight;
        }
        if (config.maxFgInflight == 0u) config.maxFgInflight = 1u;
        if (config.maxNormalInflight == 0u) config.maxNormalInflight = 1u;
        if (config.maxBgInflight == 0u) config.maxBgInflight = 1u;
        nextJobId = 1u;
        nextEnqueueSeq = 1ull;
    }

    void initForMode(uint32_t mode) {
        init(tb376fcA825MakeSchedConfig(mode));
    }

    void reset(uint32_t observedFence) {
        for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
            tb376fcA825SchedZeroBytes(&pending[i], sizeof(pending[i]));
        }
        for (uint32_t i = 0u; i < kA825SchedMaxInflight; ++i) {
            tb376fcA825SchedZeroBytes(&inflight[i], sizeof(inflight[i]));
        }
        queuedCount = 0u;
        admittedCount = 0u;
        inflightCount = 0u;
        lastObservedFence = observedFence;
        lastDispatchedFence = observedFence;
        lastDispatchedPid = 0u;
    }

    int findPendingIdx(uint32_t jobId) const {
        if (jobId == 0u || (queuedCount == 0u && admittedCount == 0u)) return -1;
        for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
            if (pending[i].state != kA825SchedJobFree && pending[i].jobId == jobId) {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    bool isJobInflight(uint32_t jobId) const {
        if (jobId == 0u || inflightCount == 0u) return false;
        for (uint32_t i = 0u; i < kA825SchedMaxInflight; ++i) {
            if (inflight[i].active && inflight[i].jobId == jobId) {
                return true;
            }
        }
        return false;
    }

    uint8_t computeDynamicTier(const Tb376fcA825SchedJob &job, uint64_t nowUs, bool *outAged = nullptr) const {
        uint8_t tier = job.effectiveTier;
        bool aged = false;
        if (tier > kA825SchedTierCompositor && nowUs > job.enqueueUs) {
            const uint64_t waitedUs = nowUs - job.enqueueUs;
            if (config.hardDeadlineUs > 0u && waitedUs >= static_cast<uint64_t>(config.hardDeadlineUs)) {
                tier = kA825SchedTierCompositor;
                aged = true;
            } else if (config.ageStepUs > 0u) {
                const uint64_t steps = waitedUs / static_cast<uint64_t>(config.ageStepUs);
                if (steps > 0ull) {
                    tier = (steps >= static_cast<uint64_t>(tier))
                        ? static_cast<uint8_t>(kA825SchedTierCompositor)
                        : static_cast<uint8_t>(tier - static_cast<uint8_t>(steps));
                    aged = true;
                }
            }
        }
        if (outAged) *outAged = aged;
        return tier;
    }

    // Iterative, cycle-safe transitive priority inheritance closure.
    // Promotes target pending slot plus all earlier FIFO predecessors on its
    // (clientId, queueId) and any upstream depJobId or surfaceKey writers.
    // When forceFlag is true, also latches boostFlag onto already-promoted slots
    // (used by timeout chain escalation without inflating priorityInheritBoosts).
    uint32_t boostPendingSlotClosure(
        uint32_t rootIdx,
        uint8_t targetTier,
        uint8_t boostFlag,
        bool forceFlag = false) {
        if (rootIdx >= kA825SchedMaxPending || pending[rootIdx].state == kA825SchedJobFree) {
            return 0u;
        }
        const uint8_t goal = clampTier(targetTier);
        uint8_t stack[kA825SchedMaxPending];
        uint32_t sp = 0u;
        uint64_t visited[kA825SchedVisitedWords];
        for (uint32_t w = 0u; w < kA825SchedVisitedWords; ++w) {
            visited[w] = 0ull;
        }
        uint32_t promoted = 0u;

        auto pushIdx = [&](uint32_t idx) {
            if (idx >= kA825SchedMaxPending) return;
            const uint32_t word = idx >> 6;
            const uint64_t bit = UINT64_C(1) << (idx & 63u);
            if ((visited[word] & bit) != 0ull) return;
            if (pending[idx].state == kA825SchedJobFree) return;
            visited[word] |= bit;
            if (sp < kA825SchedMaxPending) {
                stack[sp++] = static_cast<uint8_t>(idx);
            }
        };

        pushIdx(rootIdx);
        while (sp > 0u) {
            const uint32_t idx = static_cast<uint32_t>(stack[--sp]);
            Tb376fcA825SchedJob &j = pending[idx];
            const bool loweredTier = (goal < j.effectiveTier);
            const bool addedFlag = forceFlag && ((j.boostFlags & boostFlag) == 0u);
            if (loweredTier) {
                j.effectiveTier = goal;
                j.boostFlags = static_cast<uint8_t>(j.boostFlags | boostFlag);
                promoted++;
                stats.priorityInheritBoosts++;
            } else if (addedFlag) {
                j.boostFlags = static_cast<uint8_t>(j.boostFlags | boostFlag);
                promoted++;
            }
            // 1. Every earlier job on the same (clientId, queueId) FIFO queue
            //    must run before j -> inherit goal priority to eliminate intra-queue PI.
            for (uint32_t k = 0u; k < kA825SchedMaxPending; ++k) {
                if (k == idx || pending[k].state == kA825SchedJobFree) continue;
                const Tb376fcA825SchedJob &other = pending[k];
                if (other.clientId == j.clientId &&
                    other.queueId == j.queueId &&
                    other.enqueueSeq < j.enqueueSeq) {
                    pushIdx(k);
                }
            }
            // 2. Explicit upstream job dependency.
            if (j.depJobId != 0u) {
                const int depIdx = findPendingIdx(j.depJobId);
                if (depIdx >= 0) {
                    pushIdx(static_cast<uint32_t>(depIdx));
                }
            }
            // 3. Earlier pending jobs touching the same shared surfaceKey.
            if (j.surfaceKey != 0ull) {
                for (uint32_t k = 0u; k < kA825SchedMaxPending; ++k) {
                    if (k == idx || pending[k].state == kA825SchedJobFree) continue;
                    const Tb376fcA825SchedJob &other = pending[k];
                    if (other.surfaceKey == j.surfaceKey &&
                        other.enqueueSeq < j.enqueueSeq &&
                        (other.surfaceWrite || j.surfaceWrite)) {
                        pushIdx(k);
                    }
                }
            }
        }
        return promoted;
    }

    // Timeout escalation for a job that hit kA825SchedHardEscapeMs while blocked
    // behind older pending same-queue/dep/surface work: propagates Compositor
    // tier + Deadline boost flag across the entire blocking chain so the earliest
    // head(s) drain first without breaking FIFO or hazard invariants.
    uint32_t boostBlockingChainForTimeout(uint32_t jobId, uint64_t nowUs) {
        (void)nowUs;
        const int idx = findPendingIdx(jobId);
        if (idx < 0) return 0u;
        uint32_t boosted = boostPendingSlotClosure(
            static_cast<uint32_t>(idx),
            kA825SchedTierCompositor,
            kA825SchedBoostDeadline,
            /*forceFlag=*/true);
        const uint32_t wf = pending[idx].waitFence;
        if (wf != 0u) {
            boosted += boostForFenceWait(wf, kA825SchedTierCompositor);
        }
        return boosted;
    }

    uint32_t boostJob(uint32_t jobId, uint8_t targetTier, uint8_t boostFlag = kA825SchedBoostDep) {
        const int idx = findPendingIdx(jobId);
        if (idx < 0) return 0u;
        return boostPendingSlotClosure(static_cast<uint32_t>(idx), targetTier, boostFlag);
    }

    uint32_t boostClient(uint32_t clientId, uint8_t targetTier, uint8_t boostFlag = kA825SchedBoostWaiter) {
        if (clientId == 0u) return 0u;
        uint32_t total = 0u;
        for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
            if (pending[i].state != kA825SchedJobFree && pending[i].clientId == clientId) {
                total += boostPendingSlotClosure(i, targetTier, boostFlag);
            }
        }
        return total;
    }

    uint32_t boostSurface(uint64_t surfaceKey, uint8_t targetTier, uint8_t boostFlag = kA825SchedBoostDep) {
        if (surfaceKey == 0ull) return 0u;
        uint32_t total = 0u;
        for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
            if (pending[i].state != kA825SchedJobFree && pending[i].surfaceKey == surfaceKey) {
                total += boostPendingSlotClosure(i, targetTier, boostFlag);
            }
        }
        return total;
    }

    // External waiter boost: when a higher-priority caller waits on a fence
    // associated with an inflight job or a known client, promote any queued
    // dependency work that could block the waiter.
    uint32_t boostForFenceWait(uint32_t waitFence, uint8_t waiterTier) {
        if (waitFence == 0u) return 0u;
        const uint8_t goal = clampTier(waiterTier);
        uint32_t total = 0u;
        // If any queued job depends on this fence and is already higher-tier or
        // if an inflight job owns this fence, no queued job is strictly ahead of
        // that fence in RB0; however, if waitFence matches a queued job's ID
        // (or if another queued job holds the same surface), promote it.
        for (uint32_t i = 0u; i < kA825SchedMaxInflight; ++i) {
            if (inflight[i].active && inflight[i].fence == waitFence) {
                if (inflight[i].surfaceKey != 0ull) {
                    total += boostSurface(inflight[i].surfaceKey, goal, kA825SchedBoostWaiter);
                }
                break;
            }
        }
        return total;
    }

    bool enqueueJob(const Tb376fcA825SchedSubmitReq &req, uint64_t nowUs, uint32_t *outJobId) {
        if (outJobId) *outJobId = 0u;
        int freeIdx = -1;
        for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
            if (pending[i].state == kA825SchedJobFree) {
                freeIdx = static_cast<int>(i);
                break;
            }
        }
        if (freeIdx < 0) {
            return false;
        }
        uint32_t jid = nextJobId++;
        if (jid == 0u) jid = nextJobId++;

        const uint8_t tier = clampTier(req.baseTier);
        Tb376fcA825SchedJob &j = pending[freeIdx];
        tb376fcA825SchedZeroBytes(&j, sizeof(j));
        j.state = kA825SchedJobQueued;
        j.baseTier = tier;
        j.effectiveTier = tier;
        j.boostFlags = 0u;
        j.depRequiresCompletion = req.depRequiresCompletion;
        j.surfaceWrite = req.surfaceWrite;
        j.jobId = jid;
        j.clientId = req.clientId;
        j.pid = req.pid;
        j.waitFence = req.waitFence;
        j.depJobId = req.depJobId;
        j.queueId = req.queueId;
        j.surfaceKey = req.surfaceKey;
        j.enqueueUs = nowUs;
        j.enqueueSeq = nextEnqueueSeq++;

        queuedCount++;
        stats.enqueuedTotal++;
        const uint32_t totalPend = queuedCount + admittedCount;
        if (totalPend > stats.peakPending) {
            stats.peakPending = totalPend;
        }

        // Immediately propagate priority inheritance to:
        // 1) Earlier queued jobs on the same (clientId, queueId) FIFO queue
        // 2) Explicit upstream depJobId chain
        // 3) Earlier queued jobs with a RAW/WAW/WAR hazard on surfaceKey
        if (totalPend > 1u) {
            for (uint32_t k = 0u; k < kA825SchedMaxPending; ++k) {
                if (k == static_cast<uint32_t>(freeIdx) || pending[k].state == kA825SchedJobFree) continue;
                const Tb376fcA825SchedJob &other = pending[k];
                if (other.enqueueSeq >= j.enqueueSeq) continue;
                if (other.clientId == j.clientId && other.queueId == j.queueId) {
                    (void)boostPendingSlotClosure(k, j.effectiveTier, kA825SchedBoostFifo);
                } else if (j.surfaceKey != 0ull &&
                           other.surfaceKey == j.surfaceKey &&
                           (other.surfaceWrite || j.surfaceWrite)) {
                    (void)boostPendingSlotClosure(k, j.effectiveTier, kA825SchedBoostDep);
                }
            }
        }
        if (j.depJobId != 0u) {
            (void)boostJob(j.depJobId, j.effectiveTier, kA825SchedBoostDep);
        }

        if (outJobId) *outJobId = jid;
        return true;
    }

    uint32_t retireFence(uint32_t observedFence, uint64_t nowUs) {
        (void)nowUs;
        if (observedFence != 0u && tb376fcA825SchedFenceNewer(observedFence, lastObservedFence)) {
            lastObservedFence = observedFence;
        }
        const uint32_t obs = lastObservedFence;
        if (inflightCount == 0u) return 0u;
        uint32_t retired = 0u;
        for (uint32_t i = 0u; i < kA825SchedMaxInflight; ++i) {
            if (inflight[i].active && tb376fcA825SchedFenceReached(obs, inflight[i].fence)) {
                tb376fcA825SchedZeroBytes(&inflight[i], sizeof(inflight[i]));
                if (inflightCount > 0u) inflightCount--;
                retired++;
                stats.retiredTotal++;
            }
        }
        return retired;
    }

    // Returns true iff pending[idx] MUST NOT be admitted/dispatched yet due to a
    // strict ordering invariant that even timeout escape cannot violate:
    //   (a) Any earlier pending[k] (Queued OR Admitted) on the same (clientId, queueId)
    //   (b) Explicit upstream depJobId still pending (or inflight when depRequiresCompletion)
    //   (c) Any earlier pending[k] (Queued OR Admitted) with a surfaceKey RAW/WAW/WAR hazard
    bool hasPendingOrderingDep(uint32_t idx) const {
        if (idx >= kA825SchedMaxPending || pending[idx].state == kA825SchedJobFree) {
            return false;
        }
        const Tb376fcA825SchedJob &j = pending[idx];
        // (a) Strict per-(clientId, queueId) FIFO head check and
        // (c) Shared-surface RAW/WAW/WAR hazard check across earlier pending jobs.
        if ((queuedCount + admittedCount) > 1u) {
            for (uint32_t k = 0u; k < kA825SchedMaxPending; ++k) {
                if (k == idx || pending[k].state == kA825SchedJobFree) continue;
                const Tb376fcA825SchedJob &other = pending[k];
                if (other.enqueueSeq >= j.enqueueSeq) continue;
                if (other.clientId == j.clientId && other.queueId == j.queueId) {
                    return true;
                }
                if (j.surfaceKey != 0ull &&
                    other.surfaceKey == j.surfaceKey &&
                    (other.surfaceWrite || j.surfaceWrite)) {
                    return true;
                }
            }
        }
        // (b) Explicit upstream SW job dependency.
        if (j.depJobId != 0u) {
            if (findPendingIdx(j.depJobId) >= 0) {
                return true;
            }
            if (j.depRequiresCompletion && isJobInflight(j.depJobId)) {
                return true;
            }
        }
        return false;
    }

    bool isJobDependencyReady(uint32_t idx, uint32_t observedFence) const {
        if (idx >= kA825SchedMaxPending || pending[idx].state == kA825SchedJobFree) {
            return false;
        }
        if (hasPendingOrderingDep(idx)) {
            return false;
        }
        const Tb376fcA825SchedJob &j = pending[idx];
        // Explicit hardware fence wait.
        if (j.waitFence != 0u && tb376fcA825SchedFenceNeedsWait(observedFence, j.waitFence)) {
            return false;
        }
        return true;
    }

    struct InflightCounts {
        uint32_t total;
        uint32_t comp;
        uint32_t nonComp;
    };

    InflightCounts countInflightAndAdmitted(void) const {
        InflightCounts c{ 0u, 0u, 0u };
        if (inflightCount > 0u) {
            for (uint32_t i = 0u; i < kA825SchedMaxInflight; ++i) {
                if (!inflight[i].active) continue;
                c.total++;
                if (inflight[i].effectiveTier == kA825SchedTierCompositor) c.comp++;
                else c.nonComp++;
            }
        }
        if (admittedCount > 0u) {
            for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
                if (pending[i].state != kA825SchedJobAdmitted) continue;
                c.total++;
                if (pending[i].effectiveTier == kA825SchedTierCompositor) c.comp++;
                else c.nonComp++;
            }
        }
        return c;
    }

    bool canAdmitTier(uint8_t dynTier, bool hasReadyCompositor, const InflightCounts &c) const {
        if (c.total >= config.maxTotalInflight) {
            return false;
        }
        if (config.mode == kA825SchedModeFifo) {
            return true;
        }
        if (dynTier == kA825SchedTierCompositor) {
            return c.comp < config.maxCompInflight;
        }
        // Never allow lower-tier work to sneak into RB0 while a ready Tier-0 job
        // (Compositor, PI-boosted producer, or deadline-aged job) is waiting for a slot.
        if (hasReadyCompositor) {
            return false;
        }
        if (dynTier == kA825SchedTierInteractiveFg || dynTier == kA825SchedTierRealtimeMedia) {
            return c.nonComp < config.maxFgInflight;
        }
        if (dynTier == kA825SchedTierNormal) {
            return c.nonComp < config.maxNormalInflight;
        }
        return c.nonComp < config.maxBgInflight;
    }

    // Pure selection query (no state mutation). Picks the highest-priority
    // dependency-ready, cap-admissible job (FIFO by enqueueSeq within a tier).
    bool peekNextEligible(
        uint32_t observedFence,
        uint64_t nowUs,
        uint32_t *outJobId,
        uint8_t *outDynTier = nullptr,
        bool *outCapBlocked = nullptr) const {
        if (outJobId) *outJobId = 0u;
        if (outDynTier) *outDynTier = kA825SchedTierBackground;
        if (outCapBlocked) *outCapBlocked = false;
        if (queuedCount == 0u) return false;

        const uint32_t obs = (observedFence != 0u &&
                              tb376fcA825SchedFenceNewer(observedFence, lastObservedFence))
            ? observedFence : lastObservedFence;
        const InflightCounts c = countInflightAndAdmitted();

        bool hasReadyComp = false;
        bool ready[kA825SchedMaxPending];
        uint8_t dynTier[kA825SchedMaxPending];
        for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
            ready[i] = false;
            dynTier[i] = kA825SchedTierBackground;
            if (pending[i].state != kA825SchedJobQueued) continue;
            if (!isJobDependencyReady(i, obs)) continue;
            ready[i] = true;
            dynTier[i] = (config.mode == kA825SchedModeFifo)
                ? static_cast<uint8_t>(kA825SchedTierCompositor)
                : computeDynamicTier(pending[i], nowUs);
            if (dynTier[i] == kA825SchedTierCompositor) {
                hasReadyComp = true;
            }
        }

        int bestIdx = -1;
        uint8_t bestTier = kA825SchedTierCount;
        uint64_t bestSeq = UINT64_MAX;
        bool anyReadyBlockedByCap = false;

        for (uint32_t i = 0u; i < kA825SchedMaxPending; ++i) {
            if (!ready[i]) continue;
            if (!canAdmitTier(dynTier[i], hasReadyComp, c)) {
                anyReadyBlockedByCap = true;
                continue;
            }
            const bool better = (bestIdx < 0) ||
                                (dynTier[i] < bestTier) ||
                                (dynTier[i] == bestTier && pending[i].enqueueSeq < bestSeq);
            if (better) {
                bestIdx = static_cast<int>(i);
                bestTier = dynTier[i];
                bestSeq = pending[i].enqueueSeq;
            }
        }

        if (bestIdx < 0) {
            if (outCapBlocked) *outCapBlocked = anyReadyBlockedByCap;
            return false;
        }
        if (outJobId) *outJobId = pending[bestIdx].jobId;
        if (outDynTier) *outDynTier = bestTier;
        return true;
    }

    void commitAdmitIdx(uint32_t idx, uint8_t dynTier, uint64_t nowUs) {
        Tb376fcA825SchedJob &j = pending[idx];
        const bool aged = (dynTier < j.effectiveTier);
        if (aged) {
            j.effectiveTier = dynTier;
            const uint64_t waited = (nowUs > j.enqueueUs) ? (nowUs - j.enqueueUs) : 0ull;
            const uint8_t aFlag = (config.hardDeadlineUs > 0u &&
                                   waited >= static_cast<uint64_t>(config.hardDeadlineUs))
                ? kA825SchedBoostDeadline : kA825SchedBoostAging;
            j.boostFlags = static_cast<uint8_t>(j.boostFlags | aFlag);
            stats.agingPromotions++;
        }
        if (j.baseTier == kA825SchedTierCompositor) {
            // Count if compositor bypassed at least one older queued lower-tier job.
            for (uint32_t k = 0u; k < kA825SchedMaxPending; ++k) {
                if (k == idx || pending[k].state != kA825SchedJobQueued) continue;
                if (pending[k].baseTier > kA825SchedTierCompositor &&
                    pending[k].enqueueSeq < j.enqueueSeq) {
                    stats.compositorPreemptions++;
                    break;
                }
            }
        }
        if (nowUs > j.enqueueUs) {
            const uint64_t waitUs = nowUs - j.enqueueUs;
            if (waitUs > stats.maxWaitUs) stats.maxWaitUs = waitUs;
        }
        j.state = kA825SchedJobAdmitted;
        if (queuedCount > 0u) queuedCount--;
        admittedCount++;
    }

    // Pop and admit the next highest-priority eligible job (single-threaded / host-test driver).
    bool admitNext(uint32_t observedFence, uint64_t nowUs, uint32_t *outJobId) {
        if (outJobId) *outJobId = 0u;
        (void)retireFence(observedFence, nowUs);
        uint32_t bestId = 0u;
        uint8_t bestTier = kA825SchedTierBackground;
        bool capBlocked = false;
        if (!peekNextEligible(observedFence, nowUs, &bestId, &bestTier, &capBlocked)) {
            if (capBlocked) stats.capThrottles++;
            return false;
        }
        const int idx = findPendingIdx(bestId);
        if (idx < 0) return false;
        commitAdmitIdx(static_cast<uint32_t>(idx), bestTier, nowUs);
        if (outJobId) *outJobId = bestId;
        return true;
    }

    // Multi-threaded KMD submit-thread admission check: succeeds ONLY if jobId
    // is the exact next winning job in priority + FIFO order!
    bool tryAdmitSpecific(uint32_t jobId, uint32_t observedFence, uint64_t nowUs) {
        (void)retireFence(observedFence, nowUs);
        uint32_t bestId = 0u;
        uint8_t bestTier = kA825SchedTierBackground;
        bool capBlocked = false;
        if (!peekNextEligible(observedFence, nowUs, &bestId, &bestTier, &capBlocked)) {
            if (capBlocked) stats.capThrottles++;
            return false;
        }
        if (bestId != jobId) {
            return false;
        }
        const int idx = findPendingIdx(jobId);
        if (idx < 0 || pending[idx].state != kA825SchedJobQueued) return false;
        commitAdmitIdx(static_cast<uint32_t>(idx), bestTier, nowUs);
        return true;
    }

    // Hard timeout escape hatch: may ONLY bypass inflight cap throttling
    // (canAdmitTier) when no pending ordering dependency exists. NEVER bypasses
    // same-(clientId, queueId) FIFO, pending depJobId, or surfaceKey hazards.
    // Respects explicit waitFence unless allowFenceEscape is explicitly set
    // after a hardware-wedge timeout.
    bool forceAdmitSpecific(uint32_t jobId, uint64_t nowUs, bool allowFenceEscape = false) {
        const int idx = findPendingIdx(jobId);
        if (idx < 0) return false;
        const uint32_t uidx = static_cast<uint32_t>(idx);
        if (pending[uidx].state == kA825SchedJobAdmitted) return true;
        if (pending[uidx].state != kA825SchedJobQueued) return false;
        if (hasPendingOrderingDep(uidx)) {
            return false;
        }
        const Tb376fcA825SchedJob &j = pending[uidx];
        if (!allowFenceEscape &&
            j.waitFence != 0u &&
            tb376fcA825SchedFenceNeedsWait(lastObservedFence, j.waitFence)) {
            return false;
        }
        commitAdmitIdx(uidx, kA825SchedTierCompositor, nowUs);
        return true;
    }

    bool markDispatched(uint32_t jobId, uint32_t hwFence, uint32_t observedFence, uint64_t nowUs) {
        const int idx = findPendingIdx(jobId);
        if (idx < 0 || pending[idx].state != kA825SchedJobAdmitted) {
            return false;
        }
        const Tb376fcA825SchedJob snap = pending[idx];
        tb376fcA825SchedZeroBytes(&pending[idx], sizeof(pending[idx]));
        if (admittedCount > 0u) admittedCount--;

        stats.dispatchedTotal++;
        lastDispatchedFence = hwFence;
        lastDispatchedPid = snap.pid;

        (void)retireFence(observedFence, nowUs);
        const uint32_t obs = lastObservedFence;
        if (hwFence != 0u && tb376fcA825SchedFenceNeedsWait(obs, hwFence)) {
            int slot = -1;
            for (uint32_t i = 0u; i < kA825SchedMaxInflight; ++i) {
                if (!inflight[i].active) {
                    slot = static_cast<int>(i);
                    break;
                }
            }
            if (slot >= 0) {
                Tb376fcA825InflightJob &in = inflight[slot];
                in.active = true;
                in.baseTier = snap.baseTier;
                in.effectiveTier = snap.effectiveTier;
                in.surfaceWrite = snap.surfaceWrite;
                in.fence = hwFence;
                in.jobId = snap.jobId;
                in.clientId = snap.clientId;
                in.pid = snap.pid;
                in.queueId = snap.queueId;
                in.surfaceKey = snap.surfaceKey;
                in.dispatchUs = nowUs;
                inflightCount++;
                if (inflightCount > stats.peakInflight) {
                    stats.peakInflight = inflightCount;
                }
            }
        } else if (hwFence != 0u) {
            // Fence already retired before markDispatched ran.
            stats.retiredTotal++;
        }
        return true;
    }

    bool cancelJob(uint32_t jobId, uint32_t observedFence, uint64_t nowUs) {
        const int idx = findPendingIdx(jobId);
        if (idx < 0) return false;
        if (pending[idx].state == kA825SchedJobQueued && queuedCount > 0u) queuedCount--;
        else if (pending[idx].state == kA825SchedJobAdmitted && admittedCount > 0u) admittedCount--;
        tb376fcA825SchedZeroBytes(&pending[idx], sizeof(pending[idx]));
        stats.canceledTotal++;
        (void)retireFence(observedFence, nowUs);
        return true;
    }

    // Compute bounded wakeup interval (us) until jobId hits its next aging
    // boundary, so a waiting thread wakes promptly even without Fence IRQs.
    uint32_t nextWakeDelayUs(uint32_t jobId, uint64_t nowUs) const {
        static constexpr uint32_t kMinWakeUs = 250u;
        static constexpr uint32_t kMaxWakeUs = 2000u;
        const int idx = findPendingIdx(jobId);
        if (idx < 0 || pending[idx].state != kA825SchedJobQueued) return kMinWakeUs;
        const Tb376fcA825SchedJob &j = pending[idx];
        const uint8_t curTier = computeDynamicTier(j, nowUs);
        if (curTier == kA825SchedTierCompositor) return kMinWakeUs;
        if (config.ageStepUs == 0u) return kMaxWakeUs;
        const uint64_t waited = (nowUs > j.enqueueUs) ? (nowUs - j.enqueueUs) : 0ull;
        const uint64_t rem = static_cast<uint64_t>(config.ageStepUs) -
                             (waited % static_cast<uint64_t>(config.ageStepUs));
        if (rem < kMinWakeUs) return kMinWakeUs;
        if (rem > kMaxWakeUs) return kMaxWakeUs;
        return static_cast<uint32_t>(rem);
    }

    bool hasWork(void) const {
        return (queuedCount > 0u) || (admittedCount > 0u) || (inflightCount > 0u);
    }
};

// ============================================================================
// 6. Pure-Integer KMD PerfTrace Event 6..10 Packing Helpers
// ============================================================================
static inline uint16_t tb376fcA825PackSubmitEnterFlags(uint32_t cpuId, bool isComp, uint8_t tier) {
    return static_cast<uint16_t>(
        (cpuId & 0xFu) |
        (isComp ? kA825PerfFlagCompositor : 0u) |
        ((static_cast<uint32_t>(tier) & 0x7u) << 9));
}

static inline uint32_t tb376fcA825PackSubmitEnterArg0(uint32_t clientId, bool isComp, uint8_t tier) {
    return (clientId & 0xFFFFu) |
           ((isComp ? 1u : 0u) << 16) |
           ((static_cast<uint32_t>(tier) & 0x7u) << 20);
}

static inline uint64_t tb376fcA825PackSubmitEnterAux(uint32_t swPending, uint32_t rb0Inflight) {
    return (static_cast<uint64_t>(swPending) << 32) | static_cast<uint64_t>(rb0Inflight);
}

static inline uint16_t tb376fcA825PackLockAcqFlags(uint32_t cpuId, bool isComp) {
    return static_cast<uint16_t>((cpuId & 0xFu) | (isComp ? kA825PerfFlagCompositor : 0u));
}

static inline uint32_t tb376fcA825PackLockAcqArg0(uint32_t clientId, bool schedWaited) {
    return (clientId & 0xFFFFu) | (schedWaited ? (1u << 16) : 0u);
}

static inline uint16_t tb376fcA825PackRbWriteFlags(uint32_t cpuId, bool isComp, uint32_t gpuOpp) {
    return static_cast<uint16_t>(
        (cpuId & 0xFu) |
        (isComp ? kA825PerfFlagCompositor : 0u) |
        ((gpuOpp & 0xFu) << 12));
}

static inline uint32_t tb376fcA825PackRbWriteArg1(uint32_t ibCount, uint32_t gpuOpp) {
    return (ibCount & 0xFFFFu) | ((gpuOpp & 0xFFFFu) << 16);
}

static inline uint64_t tb376fcA825PackRbWriteAux(uint64_t totalDwords, uint32_t precedingPid) {
    const uint32_t dw32 = (totalDwords > UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(totalDwords);
    return (static_cast<uint64_t>(dw32) << 32) | static_cast<uint64_t>(precedingPid);
}

static inline uint16_t tb376fcA825PackGpuExecFlags(uint32_t cpuId, bool isComp) {
    return static_cast<uint16_t>(
        (cpuId & 0xFu) | kA825PerfFlagGpuClk | (isComp ? kA825PerfFlagCompositor : 0u));
}

static inline uint16_t tb376fcA825PackFenceIrqFlags(uint32_t cpuId) {
    return static_cast<uint16_t>((cpuId & 0xFu) | kA825PerfFlagIrqCtx);
}

static inline uint32_t tb376fcA825Ticks24mToUsClamped(uint64_t ticks24m) {
    const uint64_t us = ticks24m / UINT64_C(24);
    return (us > UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(us);
}

static inline uint32_t tb376fcA825Gpu19m2ToUsClamped(uint64_t gpuTicks19m2) {
    const uint64_t sec = gpuTicks19m2 / UINT64_C(19200000);
    const uint64_t rem = gpuTicks19m2 % UINT64_C(19200000);
    const uint64_t us = sec * UINT64_C(1000000) + (rem * UINT64_C(5)) / UINT64_C(96);
    return (us > UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(us);
}

#endif  // TB376FC_ADRENO825_SCHEDULER_H
