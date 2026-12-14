// SPDX-License-Identifier: BSD-2-Clause-Patent
// Userspace Metal/Turnip PRF1 performance trace event builder & batched emitter for TB376FC.
//
// Design invariants:
//   - Zero production overhead: probed ONCE at device open via Turnip's cached 0x7104 probe.
//     When disabled, isEnabled() is a single relaxed atomic load (0 syscalls, 0 timestamps,
//     0 heap allocations, 0 locks).
//   - Stack-allocated batching: up to 16 x 32-byte PRF1 records (512 B) flushed in a single
//     KMD 0x7104 (kA825MethodPerfEmitBatch) call over Turnip's existing AGXAccelerator client.
//   - Pause/resume safe: when booted with tb376fc-perf-trace=1, transient USB "PRFD" pauses
//     between benchmark runs drop cleanly in KMD (returning accepted=0) WITHOUT permanently
//     latching userspace disabled, so subsequent "PRFE" runs immediately resume capturing.
//   - Pure C++17 header: compiles cleanly in both arm64e Objective-C++ and host ASan+UBSan tests.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

static constexpr uint32_t kTbMetalPerfMethodEmitBatch    = 0x7104u;
static constexpr uint32_t kTbMetalPerfEventBytes         = 32u;
static constexpr uint32_t kTbMetalPerfMaxBatch           = 16u;
static constexpr uint32_t kTbMetalPerfTimebaseHz         = 24000000u;

// Locked PRF1 event types allowed from userspace (drivers/common/Tb376fcPerfTrace.h).
static constexpr uint16_t kTbMetalPerfEvtCommit          = 3u;   // TB376FC_PERF_EVT_METAL_COMMIT
static constexpr uint16_t kTbMetalPerfEvtWusWait         = 4u;   // TB376FC_PERF_EVT_METAL_WUS_WAIT
static constexpr uint16_t kTbMetalPerfEvtM2vEncodeDone   = 5u;   // TB376FC_PERF_EVT_M2V_ENCODE_DONE
static constexpr uint16_t kTbMetalPerfEvtRenderPassStats = 15u;  // TB376FC_PERF_EVT_RENDER_PASS_STATS
static constexpr uint16_t kTbMetalPerfEvtMetalCpuDetail  = 17u;  // TB376FC_PERF_EVT_METAL_CPU_DETAIL
static constexpr uint16_t kTbMetalPerfEvtRenderPassGpu   = 18u;  // TB376FC_PERF_EVT_RENDER_PASS_GPU_SPAN

// RenderPass sub-flags packed into cpuFlags[15:8] (exact match with Tb376fcPerfTrace.h).
static constexpr uint16_t kTbMetalPerfRpFlagGmem         = 0x0100u;
static constexpr uint16_t kTbMetalPerfRpFlagSysmem       = 0x0200u;
static constexpr uint16_t kTbMetalPerfRpFlagLoad         = 0x0400u;
static constexpr uint16_t kTbMetalPerfRpFlagStore        = 0x0800u;

// Metal / M2V sub-flags packed into cpuFlags[15:8] (exact match with Tb376fcPerfTrace.h).
static constexpr uint16_t kTbMetalPerfM2vFlagSplitV2     = 0x0100u; // TB376FC_PERF_M2V_FLAG_SPLIT_V2
static constexpr uint16_t kTbMetalPerfM2vFlagCompositor  = 0x0200u; // TB376FC_PERF_M2V_FLAG_COMPOSITOR
static constexpr uint16_t kTbMetalPerfM2vFlagAsyncEnc    = 0x0400u; // TB376FC_PERF_M2V_FLAG_ASYNC_ENC

// Commit arg1 fallback flags when a command buffer has no written IOSurface ID.
static constexpr uint32_t kTbMetalPerfCommitFlagMarker   = 0x80000000u;
static constexpr uint32_t kTbMetalPerfCommitFlagPresent  = 0x00000001u;
static constexpr uint32_t kTbMetalPerfCommitFlagNative   = 0x00000002u;

// WUS reason sentinel for waitUntilScheduledRaw (commitAndWaitUntilSubmitted).
static constexpr uint8_t  kTbMetalPerfWusReasonRaw       = 0xFEu;

// Exact 32-byte wire layout matching Tb376fcPerfEvent (drivers/common/Tb376fcPerfTrace.h).
struct TbMetalPerfEvent {
    uint64_t tsTicks;   // [0..7]   24 MHz mach_absolute_time()
    uint32_t pid;       // [8..11]  Stamped authoritatively by KMD (0 from userspace)
    uint16_t type;      // [12..13] kTbMetalPerfEvt*
    uint16_t cpuFlags;  // [14..15] [15:8] event sub-flags (e.g. RP_FLAG_*)
    uint32_t arg0;      // [16..19] Event-specific arg0
    uint32_t arg1;      // [20..23] Event-specific arg1
    uint64_t aux;       // [24..31] Event-specific 64-bit aux payload
};
static_assert(sizeof(TbMetalPerfEvent) == kTbMetalPerfEventBytes,
              "TbMetalPerfEvent must be exactly 32 bytes");

static inline uint32_t tbMetalPerfTicks24mToUsClamped(uint64_t ticks) {
    const uint64_t us = ticks / UINT64_C(24);
    return (us > UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(us);
}

static inline uint32_t tbMetalPerfNsToUsClamped(uint64_t ns) {
    const uint64_t us = ns / UINT64_C(1000);
    return (us > UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(us);
}

static inline uint16_t tbMetalPerfPackM2vFlags(
    bool splitV2,
    bool isCompositor,
    bool usedAsync) {
    uint16_t flags = 0u;
    if (splitV2) flags = static_cast<uint16_t>(flags | kTbMetalPerfM2vFlagSplitV2);
    if (isCompositor) flags = static_cast<uint16_t>(flags | kTbMetalPerfM2vFlagCompositor);
    if (usedAsync) flags = static_cast<uint16_t>(flags | kTbMetalPerfM2vFlagAsyncEnc);
    return flags;
}

static inline uint32_t tbMetalPerfPackCommitArg1(
    uint32_t writtenSurfaceId,
    bool hasPresents,
    bool nativePresentation) {
    if (writtenSurfaceId != 0u) {
        return writtenSurfaceId;
    }
    uint32_t flags = 0u;
    if (hasPresents) flags |= kTbMetalPerfCommitFlagPresent;
    if (nativePresentation) flags |= kTbMetalPerfCommitFlagNative;
    return (flags != 0u) ? (kTbMetalPerfCommitFlagMarker | flags) : 0u;
}

static inline uint32_t tbMetalPerfPackWusArg0(
    uint8_t reason,
    uint8_t action,
    uint32_t commitIndex = 0u) {
    return static_cast<uint32_t>(reason) |
           (static_cast<uint32_t>(action) << 8u) |
           ((commitIndex & 0xFFFFu) << 16u);
}

static inline uint32_t tbMetalPerfPackRpDims(uint32_t width, uint32_t height) {
    const uint16_t w = (width > 0xFFFFu) ? 0xFFFFu : static_cast<uint16_t>(width);
    const uint16_t h = (height > 0xFFFFu) ? 0xFFFFu : static_cast<uint16_t>(height);
    return (static_cast<uint32_t>(w) << 16u) | static_cast<uint32_t>(h);
}

static inline uint32_t tbMetalPerfPackRpArg1(uint32_t passIdx, uint32_t colorFmt) {
    return (passIdx & 0xFFFFu) | ((colorFmt & 0xFFFFu) << 16u);
}

static inline uint64_t tbMetalPerfPackRpAux(
    uint32_t drawCalls,
    uint32_t tileCount,
    uint64_t gmemBytes) {
    const uint64_t d = (drawCalls > 0xFFFFu) ? 0xFFFFull : static_cast<uint64_t>(drawCalls);
    const uint64_t t = (tileCount > 0xFFFFu) ? 0xFFFFull : static_cast<uint64_t>(tileCount);
    const uint64_t b = (gmemBytes > UINT32_MAX) ? static_cast<uint64_t>(UINT32_MAX) : gmemBytes;
    return d | (t << 16u) | (b << 32u);
}

static inline TbMetalPerfEvent tbMetalPerfMakeCommitEvent(
    uint64_t tsTicks,
    uint32_t cmdbufSeq,
    uint32_t surfaceOrFlags,
    uint32_t encoderPassCount,
    uint32_t kmdFenceId = 0u,
    uint16_t m2vFlags = 0u) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtCommit;
    ev.cpuFlags = static_cast<uint16_t>(
        m2vFlags & (kTbMetalPerfM2vFlagCompositor | kTbMetalPerfM2vFlagAsyncEnc));
    ev.arg0 = cmdbufSeq;
    ev.arg1 = surfaceOrFlags;
    ev.aux = static_cast<uint64_t>(encoderPassCount) |
             (static_cast<uint64_t>(kmdFenceId) << 32u);
    return ev;
}

static inline TbMetalPerfEvent tbMetalPerfMakeEncodeDoneEvent(
    uint64_t tsTicks,
    uint32_t cmdbufSeq,
    uint64_t encodeTicks) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtM2vEncodeDone;
    ev.cpuFlags = 0u;
    ev.arg0 = cmdbufSeq;
    ev.arg1 = tbMetalPerfTicks24mToUsClamped(encodeTicks);
    ev.aux = encodeTicks;
    return ev;
}

static inline TbMetalPerfEvent tbMetalPerfMakeEncodeDoneSplitEvent(
    uint64_t tsTicks,
    uint32_t cmdbufSeq,
    uint32_t kmdFenceId,
    uint32_t encodeThreadCpuUs,
    uint32_t callerCpuUs,
    bool isCompositor,
    bool usedAsync) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtM2vEncodeDone;
    ev.cpuFlags = tbMetalPerfPackM2vFlags(true, isCompositor, usedAsync);
    ev.arg0 = cmdbufSeq;
    ev.arg1 = kmdFenceId;
    ev.aux = static_cast<uint64_t>(encodeThreadCpuUs) |
             (static_cast<uint64_t>(callerCpuUs) << 32u);
    return ev;
}

static inline TbMetalPerfEvent tbMetalPerfMakeCpuDetailEvent(
    uint64_t tsTicks,
    uint32_t cmdbufSeq,
    uint32_t cbLifetimeUs,
    uint32_t encodeQueueWaitUs,
    uint32_t commitWallUs,
    bool isCompositor,
    bool usedAsync) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtMetalCpuDetail;
    ev.cpuFlags = tbMetalPerfPackM2vFlags(true, isCompositor, usedAsync);
    ev.arg0 = cmdbufSeq;
    ev.arg1 = cbLifetimeUs;
    ev.aux = static_cast<uint64_t>(encodeQueueWaitUs) |
             (static_cast<uint64_t>(commitWallUs) << 32u);
    return ev;
}

static inline TbMetalPerfEvent tbMetalPerfMakeWusWaitEvent(
    uint64_t tsTicks,
    uint8_t reason,
    uint8_t action,
    uint64_t waitTicks,
    uint32_t commitIndex = 0u,
    bool isCompositor = false) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtWusWait;
    ev.cpuFlags = isCompositor ? kTbMetalPerfM2vFlagCompositor : 0u;
    ev.arg0 = tbMetalPerfPackWusArg0(reason, action, commitIndex);
    ev.arg1 = tbMetalPerfTicks24mToUsClamped(waitTicks);
    ev.aux = waitTicks;
    return ev;
}

static inline TbMetalPerfEvent tbMetalPerfMakeRenderPassEvent(
    uint64_t tsTicks,
    uint16_t rpFlags,
    uint32_t width,
    uint32_t height,
    uint32_t passIdx,
    uint32_t colorFmt,
    uint32_t drawCalls,
    uint32_t tileCount,
    uint64_t gmemBytes) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtRenderPassStats;
    ev.cpuFlags = rpFlags;
    ev.arg0 = tbMetalPerfPackRpDims(width, height);
    ev.arg1 = tbMetalPerfPackRpArg1(passIdx, colorFmt);
    ev.aux = tbMetalPerfPackRpAux(drawCalls, tileCount, gmemBytes);
    return ev;
}

using TbMetalPerfEnabledFn = uint32_t (*)(void);
using TbMetalPerfEmitBatchFn = int (*)(const void *events, uint32_t count);
using TbMetalPerfLastFenceFn = uint32_t (*)(void);

struct TbMetalPerfRuntime {
    std::atomic<bool> enabled{false};
    std::atomic<TbMetalPerfEmitBatchFn> emitFn{nullptr};
    std::atomic<TbMetalPerfLastFenceFn> lastFenceFn{nullptr};

    void init(
        TbMetalPerfEnabledFn probeFn,
        TbMetalPerfEmitBatchFn batchFn,
        TbMetalPerfLastFenceFn fenceFn = nullptr) {
        emitFn.store(batchFn, std::memory_order_release);
        lastFenceFn.store(fenceFn, std::memory_order_release);
        const bool on = (probeFn != nullptr && batchFn != nullptr && probeFn() != 0u);
        enabled.store(on, std::memory_order_release);
    }

    void reset() {
        enabled.store(false, std::memory_order_release);
        emitFn.store(nullptr, std::memory_order_release);
        lastFenceFn.store(nullptr, std::memory_order_release);
    }

    inline bool isEnabled() const {
        return __builtin_expect(enabled.load(std::memory_order_relaxed), 0);
    }

    inline uint32_t lastSubmittedFence() const {
        TbMetalPerfLastFenceFn fn = lastFenceFn.load(std::memory_order_acquire);
        return fn ? fn() : 0u;
    }

    int flushBatch(const TbMetalPerfEvent *events, uint32_t count) {
        if (!isEnabled() || !events || count == 0u) {
            return 0;
        }
        TbMetalPerfEmitBatchFn fn = emitFn.load(std::memory_order_acquire);
        if (!fn) {
            enabled.store(false, std::memory_order_release);
            return 0;
        }
        uint32_t sent = 0u;
        while (sent < count) {
            const uint32_t chunk = (count - sent > kTbMetalPerfMaxBatch)
                ? kTbMetalPerfMaxBatch
                : (count - sent);
            const int rc = fn(events + sent, chunk);
            if (rc == 0) {
                // Transient PRFD pause in KMD: drop remaining events without latching
                // disabled so subsequent PRFE runs resume seamlessly on long-lived daemons.
                return static_cast<int>(sent);
            }
            if (rc < 0) {
                return rc;
            }
            sent += chunk;
        }
        return static_cast<int>(sent);
    }
};

// Per-command-buffer split timing accumulator (active encoding CPU vs idle lifetime vs queue wait).
// Caller thread updates createdTicks / activeEncCpuNs / commitTicks / enqueueTicks strictly
// before handoff to EncodeThread (or inline submit), so no locks are required.
struct TbMetalPerfSplitTiming {
    uint64_t commitTs;
    uint32_t callerCpuUs;
    uint32_t encodeThreadCpuUs;
    uint32_t encodeQueueWaitUs;
    uint32_t commitWallUs;
    uint32_t cbLifetimeUs;
};

struct TbMetalPerfCbTiming {
    uint64_t createdTicks = 0ull;
    uint64_t activeEncCpuNs = 0ull;
    uint64_t encStartCpuNs = 0ull;
    uint64_t commitTicks = 0ull;
    uint64_t commitCpuStartNs = 0ull;
    uint64_t enqueueTicks = 0ull;
    uint32_t surfaceArg = 0u;
    bool encActive = false;
    bool commitCpuActive = false;

    inline void onInit(uint64_t nowTicks) {
        createdTicks = nowTicks;
    }

    inline void onEncoderBegin(uint64_t threadCpuNs) {
        if (!encActive) {
            encStartCpuNs = threadCpuNs;
            encActive = true;
        }
    }

    inline void onEncoderEnd(uint64_t threadCpuNs) {
        if (encActive) {
            if (threadCpuNs >= encStartCpuNs) {
                activeEncCpuNs += (threadCpuNs - encStartCpuNs);
            }
            encStartCpuNs = 0ull;
            encActive = false;
        }
    }

    inline void onCommitEnter(uint64_t nowTicks, uint64_t threadCpuNs, uint32_t surfArg) {
        if (encActive) {
            onEncoderEnd(threadCpuNs);
        }
        commitTicks = nowTicks;
        commitCpuStartNs = threadCpuNs;
        commitCpuActive = true;
        surfaceArg = surfArg;
    }

    inline void onBeforeSubmitEnqueue(uint64_t nowTicks, uint64_t threadCpuNs) {
        if (commitCpuActive) {
            if (threadCpuNs >= commitCpuStartNs) {
                activeEncCpuNs += (threadCpuNs - commitCpuStartNs);
            }
            commitCpuStartNs = 0ull;
            commitCpuActive = false;
        }
        enqueueTicks = nowTicks;
    }

    inline TbMetalPerfSplitTiming finalize(
        uint64_t submitEnterTicks,
        uint64_t encDoneTicks,
        uint64_t encodeThreadCpuNs) const {
        TbMetalPerfSplitTiming out{};
        const uint64_t cTs = (commitTicks != 0ull) ? commitTicks : encDoneTicks;
        const uint64_t qTs = (enqueueTicks != 0ull) ? enqueueTicks : cTs;
        out.commitTs = cTs;
        out.callerCpuUs = tbMetalPerfNsToUsClamped(activeEncCpuNs);
        out.encodeThreadCpuUs = tbMetalPerfNsToUsClamped(encodeThreadCpuNs);
        out.encodeQueueWaitUs = (submitEnterTicks >= qTs)
            ? tbMetalPerfTicks24mToUsClamped(submitEnterTicks - qTs)
            : 0u;
        out.commitWallUs = (encDoneTicks >= cTs)
            ? tbMetalPerfTicks24mToUsClamped(encDoneTicks - cTs)
            : 0u;
        out.cbLifetimeUs = (createdTicks != 0ull && encDoneTicks >= createdTicks)
            ? tbMetalPerfTicks24mToUsClamped(encDoneTicks - createdTicks)
            : 0u;
        return out;
    }
};

// Single-writer thread-local EncodeThread CPU accumulator (zero locks, zero heap allocs).
struct TbMetalPerfEncThreadAcc {
    uint64_t batchCpuStartNs = 0ull;
    uint64_t accumCpuNs = 0ull;
    uint64_t lastSubmitCpuNs = 0ull;
    bool batchActive = false;

    inline void onBatchBegin(uint64_t threadCpuNs) {
        batchCpuStartNs = threadCpuNs;
        batchActive = true;
    }

    inline void onBatchEnd(uint64_t threadCpuNs) {
        if (batchActive) {
            if (threadCpuNs >= batchCpuStartNs) {
                accumCpuNs += (threadCpuNs - batchCpuStartNs);
            }
            batchCpuStartNs = 0ull;
            batchActive = false;
        }
    }

    inline uint64_t consumeForSubmit(uint64_t threadCpuNs) {
        if (batchActive) {
            if (threadCpuNs >= batchCpuStartNs) {
                accumCpuNs += (threadCpuNs - batchCpuStartNs);
            }
            batchCpuStartNs = threadCpuNs;
        }
        const uint64_t delta = (accumCpuNs >= lastSubmitCpuNs)
            ? (accumCpuNs - lastSubmitCpuNs)
            : 0ull;
        lastSubmitCpuNs = accumCpuNs;
        return delta;
    }

    inline void resetBatchStartAfterOverhead(uint64_t threadCpuNs) {
        if (batchActive) {
            batchCpuStartNs = threadCpuNs;
        }
    }
};

struct TbMetalPerfMakeEncoderScope {
    TbMetalPerfCbTiming *timing;
    uint64_t (*cpuNsFn)(void);
    bool began;
    bool kept;

    inline TbMetalPerfMakeEncoderScope(
        const TbMetalPerfRuntime &rt,
        TbMetalPerfCbTiming *t,
        uint64_t (*fn)(void))
        : timing(t), cpuNsFn(fn), began(false), kept(false) {
        if (__builtin_expect(rt.isEnabled(), 0) && timing && fn && !timing->encActive) {
            timing->onEncoderBegin(fn());
            began = true;
        }
    }

    inline void commitEncoder() {
        kept = true;
    }

    inline ~TbMetalPerfMakeEncoderScope() {
        if (__builtin_expect(began && !kept, 0)) {
            timing->onEncoderEnd(cpuNsFn());
        }
    }
};

struct TbMetalPerfEndEncoderScope {
    TbMetalPerfCbTiming *timing;
    uint64_t (*cpuNsFn)(void);

    inline TbMetalPerfEndEncoderScope(
        TbMetalPerfCbTiming *t,
        uint64_t (*fn)(void))
        : timing(t), cpuNsFn(fn) {}

    inline ~TbMetalPerfEndEncoderScope() {
        if (__builtin_expect(timing && timing->encActive, 0) && cpuNsFn) {
            timing->onEncoderEnd(cpuNsFn());
        }
    }
};

struct TbMetalPerfBatch {
    TbMetalPerfEvent events[kTbMetalPerfMaxBatch];
    uint32_t count = 0u;

    inline bool push(const TbMetalPerfEvent &ev) {
        if (count >= kTbMetalPerfMaxBatch) {
            return false;
        }
        events[count++] = ev;
        return true;
    }

    inline int flush(TbMetalPerfRuntime &rt) {
        if (count == 0u) {
            return 0;
        }
        const uint32_t n = count;
        count = 0u;
        return rt.flushBatch(events, n);
    }
};
