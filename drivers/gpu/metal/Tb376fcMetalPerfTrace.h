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

// RenderPass sub-flags packed into cpuFlags[15:8] (exact match with Tb376fcPerfTrace.h).
static constexpr uint16_t kTbMetalPerfRpFlagGmem         = 0x0100u;
static constexpr uint16_t kTbMetalPerfRpFlagSysmem       = 0x0200u;
static constexpr uint16_t kTbMetalPerfRpFlagLoad         = 0x0400u;
static constexpr uint16_t kTbMetalPerfRpFlagStore        = 0x0800u;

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

static inline uint32_t tbMetalPerfPackWusArg0(uint8_t reason, uint8_t action) {
    return static_cast<uint32_t>(reason) | (static_cast<uint32_t>(action) << 8u);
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
    uint32_t encoderPassCount) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtCommit;
    ev.cpuFlags = 0u;
    ev.arg0 = cmdbufSeq;
    ev.arg1 = surfaceOrFlags;
    ev.aux = static_cast<uint64_t>(encoderPassCount);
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

static inline TbMetalPerfEvent tbMetalPerfMakeWusWaitEvent(
    uint64_t tsTicks,
    uint8_t reason,
    uint8_t action,
    uint64_t waitTicks) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtWusWait;
    ev.cpuFlags = 0u;
    ev.arg0 = tbMetalPerfPackWusArg0(reason, action);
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

struct TbMetalPerfRuntime {
    std::atomic<bool> enabled{false};
    std::atomic<TbMetalPerfEmitBatchFn> emitFn{nullptr};

    void init(TbMetalPerfEnabledFn probeFn, TbMetalPerfEmitBatchFn batchFn) {
        emitFn.store(batchFn, std::memory_order_release);
        const bool on = (probeFn != nullptr && batchFn != nullptr && probeFn() != 0u);
        enabled.store(on, std::memory_order_release);
    }

    void reset() {
        enabled.store(false, std::memory_order_release);
        emitFn.store(nullptr, std::memory_order_release);
    }

    inline bool isEnabled() const {
        return __builtin_expect(enabled.load(std::memory_order_relaxed), 0);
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
