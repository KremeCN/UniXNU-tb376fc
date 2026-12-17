// SPDX-License-Identifier: BSD-2-Clause-Patent
// Userspace Metal/Turnip PRF1 performance trace event builder & batched emitter for TB376FC.
//
// Design invariants:
//   - Zero production overhead: probed ONCE at device open via Turnip's cached 0x7104 probe.
//     When disabled (production or boot-time Lean mode), isEnabled() is a single relaxed atomic
//     load (0 syscalls, 0 timestamps, 0 thread_info traps, 0 TLS writes, 0 heap allocations, 0 locks).
//   - True dynamic Lean / pause mode: when KMD 0x7104 returns still_enabled=0 (PRFD pause or
//     same-boot PRFL Lean mode), TbMetalPerfRuntime transitions to PAUSED_REPROBE and skips ALL
//     thread_info() calls, clock_gettime_nsec_np(), TLS writes, encoder scopes, and per-CB 0x7104
//     traps, reprobing at most once per 250 ms via tu_darwin_perf_probe_live() on commit.
//   - Per-CB EncodeThread work-owner accounting: EncodeThread attributes CPU/wall ticks to each
//     owning CB ID on work-owner transitions instead of dumping accumulated ticks onto whichever
//     CB submits next; unassigned (cbId==0) and failed/abandoned CB work is never charged to
//     another CB.
//   - Sandbox-safe true per-thread CPU accounting: uses Mach thread_info(THREAD_EXTENDED_INFO)
//     (with THREAD_BASIC_INFO fallback) guarded by thread identity so cross-thread begin/end
//     pairs fall back cleanly to monotonic wall clock (clearing TRUE_THREAD_CPU).
//   - Causal CB <-> KMD fence propagation: TbMetalPerfTlsCbScope stamps Turnip's TLS Metal CB ID
//     via tu_darwin_perf_set_tls_metal_cb() around encoder/commit calls so Turnip binds the exact
//     KMD fence strictly after vkQueueSubmit via EVT_METAL_CB_FENCE_BIND (20).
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
#if defined(__APPLE__)
#include <mach/mach.h>
#include <mach/thread_info.h>
#include <pthread.h>
#include <time.h>
#endif

static constexpr uint32_t kTbMetalPerfMethodEmitBatch    = 0x7104u;
static constexpr uint32_t kTbMetalPerfEventBytes         = 32u;
static constexpr uint32_t kTbMetalPerfMaxBatch           = 16u;
static constexpr uint32_t kTbMetalPerfTimebaseHz         = 24000000u;
static constexpr uint32_t kTbMetalPerfFlagLean           = 0x10u; // TB376FC_PERF_HDR_FLAG_LEAN
static constexpr uint32_t kTbMetalPerfStatusFullBit      = 0x00000001u;
static constexpr uint64_t kTbMetalPerfReprobeIntervalTicks =
    static_cast<uint64_t>(kTbMetalPerfTimebaseHz) / UINT64_C(4); // 250 ms @ 24 MHz

// Locked PRF1 event types allowed from userspace (drivers/common/Tb376fcPerfTrace.h).
static constexpr uint16_t kTbMetalPerfEvtCommit          = 3u;   // TB376FC_PERF_EVT_METAL_COMMIT
static constexpr uint16_t kTbMetalPerfEvtWusWait         = 4u;   // TB376FC_PERF_EVT_METAL_WUS_WAIT
static constexpr uint16_t kTbMetalPerfEvtM2vEncodeDone   = 5u;   // TB376FC_PERF_EVT_M2V_ENCODE_DONE
static constexpr uint16_t kTbMetalPerfEvtRenderPassStats = 15u;  // TB376FC_PERF_EVT_RENDER_PASS_STATS
static constexpr uint16_t kTbMetalPerfEvtMetalCpuDetail  = 17u;  // TB376FC_PERF_EVT_METAL_CPU_DETAIL
static constexpr uint16_t kTbMetalPerfEvtRenderPassGpu   = 18u;  // TB376FC_PERF_EVT_RENDER_PASS_GPU_SPAN
static constexpr uint16_t kTbMetalPerfEvtCbFenceBind     = 20u;  // TB376FC_PERF_EVT_METAL_CB_FENCE_BIND
static constexpr uint16_t kTbMetalPerfEvtShaderMeta      = 21u;  // TB376FC_PERF_EVT_SHADER_META

// RenderPass sub-flags packed into cpuFlags[15:8] (exact match with Tb376fcPerfTrace.h).
static constexpr uint16_t kTbMetalPerfRpFlagGmem         = 0x0100u;
static constexpr uint16_t kTbMetalPerfRpFlagSysmem       = 0x0200u;
static constexpr uint16_t kTbMetalPerfRpFlagLoad         = 0x0400u;
static constexpr uint16_t kTbMetalPerfRpFlagStore        = 0x0800u;
static constexpr uint16_t kTbMetalPerfRpFlagUbwcColor    = 0x1000u; // V2 GPU span per-pass UBWC
static constexpr uint16_t kTbMetalPerfRpFlagBlendEn      = 0x2000u; // V2 GPU span per-pass blend
static constexpr uint16_t kTbMetalPerfRpFlagHasDepth     = 0x4000u; // V2 GPU span per-pass depth
static constexpr uint16_t kTbMetalPerfRpFlagPassFlagsV2  = 0x8000u; // V2 GPU span per-pass flags valid

// Metal / M2V sub-flags packed into cpuFlags[15:8] (exact match with Tb376fcPerfTrace.h).
static constexpr uint16_t kTbMetalPerfM2vFlagSplitV2       = 0x0100u; // TB376FC_PERF_M2V_FLAG_SPLIT_V2
static constexpr uint16_t kTbMetalPerfM2vFlagCompositor    = 0x0200u; // TB376FC_PERF_M2V_FLAG_COMPOSITOR
static constexpr uint16_t kTbMetalPerfM2vFlagAsyncEnc      = 0x0400u; // TB376FC_PERF_M2V_FLAG_ASYNC_ENC
static constexpr uint16_t kTbMetalPerfM2vFlagTrueThreadCpu = 0x0800u; // TB376FC_PERF_M2V_FLAG_TRUE_THREAD_CPU
static constexpr uint16_t kTbMetalPerfM2vFlagWallDetail    = 0x1000u; // TB376FC_PERF_M2V_FLAG_WALL_DETAIL

// Metal CB <-> KMD fence bind sub-flags (exact match with Tb376fcPerfTrace.h).
static constexpr uint16_t kTbMetalPerfBindFlagCoalesced    = 0x0100u; // TB376FC_PERF_BIND_FLAG_COALESCED

// Shader/RT metadata sub-flags (exact match with Tb376fcPerfTrace.h).
static constexpr uint16_t kTbMetalPerfShaderFlagStaticV2     = 0x0080u; // V2 strictly static IR3 metadata
static constexpr uint16_t kTbMetalPerfShaderFlagGmem         = 0x0100u;
static constexpr uint16_t kTbMetalPerfShaderFlagHasDepth     = 0x0200u;
static constexpr uint16_t kTbMetalPerfShaderFlagBlendEn      = 0x0400u;
static constexpr uint16_t kTbMetalPerfShaderFlagHasSpills    = 0x0800u;
static constexpr uint16_t kTbMetalPerfShaderFlagLoadOpLoad   = 0x1000u;
static constexpr uint16_t kTbMetalPerfShaderFlagStoreOpStore = 0x2000u;
static constexpr uint16_t kTbMetalPerfShaderFlagIsCompute    = 0x4000u;
static constexpr uint16_t kTbMetalPerfShaderFlagUbwcColor    = 0x8000u;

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
    uint16_t cpuFlags;  // [14..15] [15:8] event sub-flags (e.g. RP_FLAG_*, M2V_FLAG_*)
    uint32_t arg0;      // [16..19] Event-specific arg0
    uint32_t arg1;      // [20..23] Event-specific arg1
    uint64_t aux;       // [24..31] Event-specific 64-bit aux payload
};
static_assert(sizeof(TbMetalPerfEvent) == kTbMetalPerfEventBytes,
              "TbMetalPerfEvent must be exactly 32 bytes");

static inline uint32_t tbMetalPerfCbId(uint64_t traceNumber) {
    if (traceNumber == 0ull) {
        return 0u;
    }
    const uint32_t id = static_cast<uint32_t>(traceNumber);
    return (id != 0u) ? id : 1u;
}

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
    bool usedAsync,
    bool trueThreadCpu = false,
    bool wallDetail = false) {
    uint16_t flags = 0u;
    if (splitV2) flags = static_cast<uint16_t>(flags | kTbMetalPerfM2vFlagSplitV2);
    if (isCompositor) flags = static_cast<uint16_t>(flags | kTbMetalPerfM2vFlagCompositor);
    if (usedAsync) flags = static_cast<uint16_t>(flags | kTbMetalPerfM2vFlagAsyncEnc);
    if (trueThreadCpu) flags = static_cast<uint16_t>(flags | kTbMetalPerfM2vFlagTrueThreadCpu);
    if (wallDetail) flags = static_cast<uint16_t>(flags | kTbMetalPerfM2vFlagWallDetail);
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
    uint32_t cmdbufSeq = 0u) {
    return static_cast<uint32_t>(reason) |
           (static_cast<uint32_t>(action) << 8u) |
           ((cmdbufSeq & 0xFFFFu) << 16u);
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
    bool usedAsync,
    bool trueThreadCpu = false) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtM2vEncodeDone;
    ev.cpuFlags = tbMetalPerfPackM2vFlags(true, isCompositor, usedAsync, trueThreadCpu, false);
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
    bool usedAsync,
    bool trueThreadCpu = false) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtMetalCpuDetail;
    ev.cpuFlags = tbMetalPerfPackM2vFlags(true, isCompositor, usedAsync, trueThreadCpu, false);
    ev.arg0 = cmdbufSeq;
    ev.arg1 = cbLifetimeUs;
    ev.aux = static_cast<uint64_t>(encodeQueueWaitUs) |
             (static_cast<uint64_t>(commitWallUs) << 32u);
    return ev;
}

static inline TbMetalPerfEvent tbMetalPerfMakeWallDetailEvent(
    uint64_t tsTicks,
    uint32_t cmdbufSeq,
    uint32_t callerWallActiveUs,
    uint32_t encodeThreadWallActiveUs,
    uint32_t callerPreemptOrWaitUs,
    bool isCompositor,
    bool usedAsync,
    bool trueThreadCpu = false) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtMetalCpuDetail;
    ev.cpuFlags = tbMetalPerfPackM2vFlags(true, isCompositor, usedAsync, trueThreadCpu, true);
    ev.arg0 = cmdbufSeq;
    ev.arg1 = callerWallActiveUs;
    ev.aux = static_cast<uint64_t>(encodeThreadWallActiveUs) |
             (static_cast<uint64_t>(callerPreemptOrWaitUs) << 32u);
    return ev;
}

static inline TbMetalPerfEvent tbMetalPerfMakeWusWaitEvent(
    uint64_t tsTicks,
    uint8_t reason,
    uint8_t action,
    uint64_t waitTicks,
    uint32_t cmdbufSeq = 0u,
    bool isCompositor = false) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtWusWait;
    ev.cpuFlags = isCompositor ? kTbMetalPerfM2vFlagCompositor : 0u;
    ev.arg0 = tbMetalPerfPackWusArg0(reason, action, cmdbufSeq);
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

static inline TbMetalPerfEvent tbMetalPerfMakeCbFenceBindEvent(
    uint64_t tsTicks,
    uint32_t metalCbId,
    uint32_t kmdFenceId,
    uint32_t vkCmdBufCount,
    uint16_t cbIndexInSubmit,
    uint16_t uniqueCbCountInSubmit) {
    TbMetalPerfEvent ev{};
    ev.tsTicks = tsTicks;
    ev.pid = 0u;
    ev.type = kTbMetalPerfEvtCbFenceBind;
    ev.cpuFlags = (uniqueCbCountInSubmit > 1u) ? kTbMetalPerfBindFlagCoalesced : 0u;
    ev.arg0 = metalCbId;
    ev.arg1 = kmdFenceId;
    ev.aux = static_cast<uint64_t>(vkCmdBufCount) |
             (static_cast<uint64_t>(cbIndexInSubmit) << 32u) |
             (static_cast<uint64_t>(uniqueCbCountInSubmit) << 48u);
    return ev;
}

// Dual clock sample capturing kernel-accounted per-thread CPU time, monotonic wall time,
// and thread identity so cross-thread start/end pairs never subtract mismatched thread clocks.
struct TbMetalPerfClockSample {
    uint64_t threadCpuNs = 0ull;
    uint64_t wallNs = 0ull;
    bool isTrueThreadCpu = false;
    uint64_t threadId = 0ull;
};

using TbMetalPerfSampleFn = TbMetalPerfClockSample (*)(void);

// Sandbox-safe kernel-accounted per-thread CPU time (user + system, in nanoseconds).
// Uses thread_info(THREAD_EXTENDED_INFO) (which XNU computes in nanoseconds) with fallback to
// THREAD_BASIC_INFO, avoiding SYS_thread_selfusage (CLOCK_THREAD_CPUTIME_ID) under Seatbelt.
#if defined(__APPLE__)
static inline uint64_t tbMetalPerfThreadCpuNsForPort(
    mach_port_t selfThread,
    bool *outIsTrueThreadCpu = nullptr) {
    thread_extended_info_data_t extInfo{};
    mach_msg_type_number_t extCount = THREAD_EXTENDED_INFO_COUNT;
    if (thread_info(selfThread, THREAD_EXTENDED_INFO,
                    reinterpret_cast<thread_info_t>(&extInfo), &extCount) == KERN_SUCCESS) {
        if (outIsTrueThreadCpu) *outIsTrueThreadCpu = true;
        return extInfo.pth_user_time + extInfo.pth_system_time;
    }
    thread_basic_info_data_t basicInfo{};
    mach_msg_type_number_t basicCount = THREAD_BASIC_INFO_COUNT;
    if (thread_info(selfThread, THREAD_BASIC_INFO,
                    reinterpret_cast<thread_info_t>(&basicInfo), &basicCount) == KERN_SUCCESS) {
        if (outIsTrueThreadCpu) *outIsTrueThreadCpu = true;
        return (static_cast<uint64_t>(basicInfo.user_time.seconds) +
                static_cast<uint64_t>(basicInfo.system_time.seconds)) * UINT64_C(1000000000) +
               (static_cast<uint64_t>(basicInfo.user_time.microseconds) +
                static_cast<uint64_t>(basicInfo.system_time.microseconds)) * UINT64_C(1000);
    }
    if (outIsTrueThreadCpu) *outIsTrueThreadCpu = false;
    return 0ull;
}
#endif

static inline uint64_t tbMetalPerfThreadCpuNs(bool *outIsTrueThreadCpu = nullptr) {
#if defined(__APPLE__)
    return tbMetalPerfThreadCpuNsForPort(pthread_mach_thread_np(pthread_self()), outIsTrueThreadCpu);
#else
    if (outIsTrueThreadCpu) *outIsTrueThreadCpu = false;
    return 0ull;
#endif
}

#if defined(__APPLE__)
static inline TbMetalPerfClockSample tbMetalPerfSampleNow() {
    TbMetalPerfClockSample s{};
    const mach_port_t selfThread = pthread_mach_thread_np(pthread_self());
    s.threadId = static_cast<uint64_t>(selfThread);
    s.wallNs = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
    bool ok = false;
    const uint64_t cpuNs = tbMetalPerfThreadCpuNsForPort(selfThread, &ok);
    s.isTrueThreadCpu = ok;
    s.threadCpuNs = ok ? cpuNs : s.wallNs;
    return s;
}

// Zero-trap monotonic wall + thread identity sample (skips Mach thread_info).
// Used per-pass in CB-level CPU sampling mode to avoid 128-320 Mach traps/frame.
static inline TbMetalPerfClockSample tbMetalPerfSampleWallNow() {
    TbMetalPerfClockSample s{};
    s.threadId = static_cast<uint64_t>(pthread_mach_thread_np(pthread_self()));
    s.wallNs = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
    s.threadCpuNs = s.wallNs;
    s.isTrueThreadCpu = false;
    return s;
}
#endif

// Overflow-safe floor(a * b / d) using pure ISO C++17 64-bit arithmetic (-pedantic clean).
static inline uint64_t tbMetalPerfMulDivU64(uint64_t a, uint64_t b, uint64_t d) {
    if (d == 0ull || a == 0ull || b == 0ull) {
        return 0ull;
    }
    if (a <= UINT64_MAX / b) {
        return (a * b) / d;
    }
    // Split a = q * d + r to avoid 64-bit overflow on large nanosecond counters.
    const uint64_t q = a / d;
    const uint64_t r = a % d;
    const uint64_t hi = (b <= UINT64_MAX / (q ? q : 1ull)) ? (q * b) : UINT64_MAX;
    uint64_t lo = 0ull;
    if (r <= UINT64_MAX / b) {
        lo = (r * b) / d;
    } else {
        // Long-division fallback on 64-bit remainder (rare; only for >18s spans).
        const uint64_t bq = b / d;
        const uint64_t br = b % d;
        lo = r * bq + ((r >> 1u) * br) / (d >> 1u ? (d >> 1u) : 1ull);
    }
    return (hi <= UINT64_MAX - lo) ? (hi + lo) : UINT64_MAX;
}

using TbMetalPerfEnabledFn = uint32_t (*)(void);
using TbMetalPerfEmitBatchFn = int (*)(const void *events, uint32_t count);
using TbMetalPerfSetTlsCbFn = uint32_t (*)(uint32_t);
using TbMetalPerfLastFenceFn = uint32_t (*)(void);
using TbMetalPerfNowTicksFn = uint64_t (*)(void);

struct TbMetalPerfRuntime {
    static constexpr uint8_t kStateOff    = 0u; // Prod / boot-off / boot-lean: 0 probes, 0 traps
    static constexpr uint8_t kStatePaused = 1u; // Dynamic PRFD or PRFL lean: 0 thread_info, slow heartbeat
    static constexpr uint8_t kStateActive = 2u; // Full userspace tracing active

    std::atomic<uint8_t> state{kStateOff};
    std::atomic<TbMetalPerfEnabledFn> probeFn{nullptr};
    std::atomic<TbMetalPerfEnabledFn> liveProbeFn{nullptr};
    std::atomic<TbMetalPerfEmitBatchFn> emitFn{nullptr};
    std::atomic<TbMetalPerfSetTlsCbFn> setTlsCbFn{nullptr};
    std::atomic<TbMetalPerfLastFenceFn> lastFenceFn{nullptr};
    std::atomic<uint64_t> nextReprobeTicks{0ull};
    std::atomic<uint64_t> reprobeIntervalTicks{kTbMetalPerfReprobeIntervalTicks};

    static inline bool statusIndicatesFull(uint32_t status) {
        return ((status & kTbMetalPerfStatusFullBit) != 0u) &&
               ((status & kTbMetalPerfFlagLean) == 0u);
    }

    static inline bool statusIndicatesLeanPaused(uint32_t status) {
        return !statusIndicatesFull(status) &&
               (status == 2u || (status & kTbMetalPerfFlagLean) != 0u);
    }

    void init(
        TbMetalPerfEnabledFn initialProbeFn,
        TbMetalPerfEmitBatchFn batchFn,
        TbMetalPerfSetTlsCbFn tlsCbFn = nullptr,
        TbMetalPerfLastFenceFn fenceFn = nullptr,
        TbMetalPerfEnabledFn liveFn = nullptr,
        uint64_t intervalTicks = kTbMetalPerfReprobeIntervalTicks) {
        probeFn.store(initialProbeFn, std::memory_order_release);
        liveProbeFn.store(liveFn, std::memory_order_release);
        emitFn.store(batchFn, std::memory_order_release);
        setTlsCbFn.store(tlsCbFn, std::memory_order_release);
        lastFenceFn.store(fenceFn, std::memory_order_release);
        reprobeIntervalTicks.store(intervalTicks, std::memory_order_release);
        nextReprobeTicks.store(0ull, std::memory_order_release);
        uint8_t nextState = kStateOff;
        if (initialProbeFn != nullptr && batchFn != nullptr) {
            const uint32_t st = initialProbeFn();
            if (statusIndicatesFull(st)) {
                nextState = kStateActive;
            } else if (statusIndicatesLeanPaused(st)) {
                nextState = kStatePaused;
            }
        }
        state.store(nextState, std::memory_order_release);
    }

    void reset() {
        state.store(kStateOff, std::memory_order_release);
        probeFn.store(nullptr, std::memory_order_release);
        liveProbeFn.store(nullptr, std::memory_order_release);
        emitFn.store(nullptr, std::memory_order_release);
        setTlsCbFn.store(nullptr, std::memory_order_release);
        lastFenceFn.store(nullptr, std::memory_order_release);
        nextReprobeTicks.store(0ull, std::memory_order_release);
        reprobeIntervalTicks.store(kTbMetalPerfReprobeIntervalTicks, std::memory_order_release);
    }

    inline uint8_t loadState() const {
        return state.load(std::memory_order_relaxed);
    }

    inline bool isEnabled() const {
        return __builtin_expect(state.load(std::memory_order_relaxed) == kStateActive, 0);
    }

    inline bool isPaused() const {
        return __builtin_expect(state.load(std::memory_order_relaxed) == kStatePaused, 0);
    }

    inline void enterPaused(uint64_t nowTicks) {
        uint8_t expected = kStateActive;
        const uint64_t interval = reprobeIntervalTicks.load(std::memory_order_relaxed);
        const uint64_t due = (nowTicks <= UINT64_MAX - interval) ? (nowTicks + interval) : UINT64_MAX;
        nextReprobeTicks.store(due, std::memory_order_release);
        (void)state.compare_exchange_strong(
            expected, kStatePaused, std::memory_order_acq_rel, std::memory_order_relaxed);
    }

    // Slow heartbeat reprobe while dynamically paused (PRFD / PRFL).
    // In production (kStateOff), never reached; in kStatePaused, probes at most once per
    // reprobeIntervalTicks (default 250 ms) with zero thread_info() traps.
    inline bool maybeReprobe(uint64_t nowTicks) {
        const uint8_t cur = state.load(std::memory_order_relaxed);
        if (cur == kStateActive) {
            return true;
        }
        if (cur != kStatePaused) {
            return false;
        }
        uint64_t due = nextReprobeTicks.load(std::memory_order_relaxed);
        if (due != 0ull && nowTicks < due) {
            return false;
        }
        const uint64_t interval = reprobeIntervalTicks.load(std::memory_order_relaxed);
        const uint64_t nextDue = (nowTicks <= UINT64_MAX - interval) ? (nowTicks + interval) : UINT64_MAX;
        if (!nextReprobeTicks.compare_exchange_strong(
                due, nextDue, std::memory_order_acq_rel, std::memory_order_relaxed)) {
            return state.load(std::memory_order_acquire) == kStateActive;
        }
        TbMetalPerfEnabledFn fn = liveProbeFn.load(std::memory_order_acquire);
        if (!fn) {
            fn = probeFn.load(std::memory_order_acquire);
        }
        if (fn && statusIndicatesFull(fn())) {
            state.store(kStateActive, std::memory_order_release);
            return true;
        }
        return false;
    }

    // Single relaxed atomic load in production (kStateOff -> immediate false, 0 clock/syscall calls).
    inline bool checkEnabledOrReprobe(TbMetalPerfNowTicksFn nowTicksFn) {
        const uint8_t cur = state.load(std::memory_order_relaxed);
        if (__builtin_expect(cur == kStateOff, 1)) {
            return false;
        }
        if (cur == kStateActive) {
            return true;
        }
        return maybeReprobe(nowTicksFn ? nowTicksFn() : 0ull);
    }

    inline uint32_t setTlsMetalCb(uint32_t cbId) const {
        TbMetalPerfSetTlsCbFn fn = setTlsCbFn.load(std::memory_order_acquire);
        return fn ? fn(cbId) : 0u;
    }

    inline uint32_t lastSubmittedFence() const {
        TbMetalPerfLastFenceFn fn = lastFenceFn.load(std::memory_order_acquire);
        return fn ? fn() : 0u;
    }

    int flushBatch(const TbMetalPerfEvent *events, uint32_t count, uint64_t nowTicks = 0ull) {
        if (!isEnabled() || !events || count == 0u) {
            return 0;
        }
        TbMetalPerfEmitBatchFn fn = emitFn.load(std::memory_order_acquire);
        if (!fn) {
            state.store(kStateOff, std::memory_order_release);
            return 0;
        }
        uint32_t sent = 0u;
        while (sent < count) {
            const uint32_t chunk = (count - sent > kTbMetalPerfMaxBatch)
                ? kTbMetalPerfMaxBatch
                : (count - sent);
            const int rc = fn(events + sent, chunk);
            if (rc == 0) {
                // Transient PRFD pause or PRFL Lean mode in KMD: transition to PAUSED_REPROBE
                // so Metal genuinely skips ALL thread_info() calls and per-CB 0x7104 traps
                // until a later slow heartbeat observes PRFE resume.
                enterPaused(nowTicks);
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

// RAII scope setting Turnip's TLS Metal CB ID for causal CB <-> KMD fence correlation.
// When rt.isEnabled() is false (production), executes a single relaxed atomic load and 0 calls.
struct TbMetalPerfTlsCbScope {
    TbMetalPerfSetTlsCbFn fn;
    uint32_t prevCbId;
    bool active;

    inline TbMetalPerfTlsCbScope(const TbMetalPerfRuntime &rt, uint32_t cbId)
        : fn(nullptr), prevCbId(0u), active(false) {
        if (__builtin_expect(rt.isEnabled(), 0) && cbId != 0u) {
            fn = rt.setTlsCbFn.load(std::memory_order_acquire);
            if (fn) {
                prevCbId = fn(cbId);
                active = true;
            }
        }
    }

    TbMetalPerfTlsCbScope(const TbMetalPerfTlsCbScope &) = delete;
    TbMetalPerfTlsCbScope &operator=(const TbMetalPerfTlsCbScope &) = delete;

    inline ~TbMetalPerfTlsCbScope() {
        if (__builtin_expect(active, 0)) {
            (void)fn(prevCbId);
        }
    }
};

// RAII scope stamping the owning Metal CB ID onto the caller's thread-local enqueue slot so
// EncodeBatch::add() records exact work-owner identity per closure (0 = explicitly unassigned).
// When rt.isEnabled() is false (production or Lean/paused), executes a single relaxed load and 0 writes.
struct TbMetalPerfEnqueueOwnerScope {
    uint32_t *slot;
    uint32_t prev;
    bool active;

    inline TbMetalPerfEnqueueOwnerScope(
        const TbMetalPerfRuntime &rt,
        uint32_t *tlsSlot,
        uint32_t cbId)
        : slot(tlsSlot), prev(0u), active(false) {
        if (__builtin_expect(rt.isEnabled(), 0) && tlsSlot != nullptr) {
            prev = *tlsSlot;
            *tlsSlot = cbId;
            active = true;
        }
    }

    TbMetalPerfEnqueueOwnerScope(const TbMetalPerfEnqueueOwnerScope &) = delete;
    TbMetalPerfEnqueueOwnerScope &operator=(const TbMetalPerfEnqueueOwnerScope &) = delete;

    inline ~TbMetalPerfEnqueueOwnerScope() {
        if (__builtin_expect(active, 0)) {
            *slot = prev;
        }
    }
};

// Per-command-buffer split timing summary separating true thread CPU time, active wall time,
// preemption/wait delta, encode queue wait, commit wall time, and idle CB lifetime.
struct TbMetalPerfSplitTiming {
    uint64_t commitTs;
    uint32_t callerCpuUs;
    uint32_t encodeThreadCpuUs;
    uint32_t encodeQueueWaitUs;
    uint32_t commitWallUs;
    uint32_t cbLifetimeUs;
    uint32_t callerWallActiveUs;
    uint32_t encodeThreadWallActiveUs;
    uint32_t callerPreemptOrWaitUs;
    bool isTrueThreadCpu;
};

struct TbMetalPerfCbTiming {
    uint64_t createdTicks = 0ull;
    uint64_t activeEncCpuNs = 0ull;
    uint64_t activeEncWallNs = 0ull;
    uint64_t encStartCpuNs = 0ull;
    uint64_t encStartWallNs = 0ull;
    uint64_t encStartThreadId = 0ull;
    uint64_t commitTicks = 0ull;
    uint64_t commitCpuStartNs = 0ull;
    uint64_t commitWallStartNs = 0ull;
    uint64_t commitStartThreadId = 0ull;
    uint64_t enqueueTicks = 0ull;
    uint64_t cbCpuAnchorNs = 0ull;
    uint64_t cbWallAnchorNs = 0ull;
    uint64_t cbAnchorThreadId = 0ull;
    uint32_t surfaceArg = 0u;
    bool encActive = false;
    bool encStartTrueCpu = false;
    bool commitCpuActive = false;
    bool commitStartTrueCpu = false;
    bool callerTrueThreadCpu = true;
    bool cbCpuMode = false;
    bool hasCbCpuAnchor = false;
    bool cbAnchorTrueCpu = false;
    bool cbAllSameThread = true;

    inline void onInit(uint64_t nowTicks) {
        createdTicks = nowTicks;
    }

    inline void onEncoderBegin(const TbMetalPerfClockSample &s) {
        if (!encActive) {
            encStartCpuNs = s.threadCpuNs;
            encStartWallNs = s.wallNs;
            encStartThreadId = s.threadId;
            encStartTrueCpu = s.isTrueThreadCpu;
            if (!s.isTrueThreadCpu) {
                callerTrueThreadCpu = false;
            }
            encActive = true;
        }
    }

    inline void onEncoderEnd(const TbMetalPerfClockSample &s) {
        if (encActive) {
            const uint64_t wDelta = (s.wallNs >= encStartWallNs)
                ? (s.wallNs - encStartWallNs)
                : 0ull;
            activeEncWallNs += wDelta;
            const bool sameThread = (encStartThreadId == s.threadId);
            if (encStartTrueCpu && s.isTrueThreadCpu && sameThread) {
                if (s.threadCpuNs >= encStartCpuNs) {
                    activeEncCpuNs += (s.threadCpuNs - encStartCpuNs);
                }
            } else {
                callerTrueThreadCpu = false;
                activeEncCpuNs += wDelta;
            }
            encStartCpuNs = 0ull;
            encStartWallNs = 0ull;
            encStartThreadId = 0ull;
            encStartTrueCpu = false;
            encActive = false;
        }
    }

    // CB-level low-observer-effect encoder open: takes a full thread_info()
    // anchor ONLY on the first encoder of the CB; subsequent encoders sample
    // only CLOCK_UPTIME_RAW + threadId (0 Mach traps/pass).
    inline void onEncoderBeginCbLevel(const TbMetalPerfClockSample &s, bool isFullSample) {
        if (encActive) {
            return;
        }
        cbCpuMode = true;
        if (!hasCbCpuAnchor) {
            hasCbCpuAnchor = true;
            cbCpuAnchorNs = s.threadCpuNs;
            cbWallAnchorNs = s.wallNs;
            cbAnchorThreadId = s.threadId;
            cbAnchorTrueCpu = isFullSample && s.isTrueThreadCpu;
            cbAllSameThread = true;
            if (!cbAnchorTrueCpu) {
                callerTrueThreadCpu = false;
            }
        } else if (s.threadId != cbAnchorThreadId) {
            cbAllSameThread = false;
            callerTrueThreadCpu = false;
        }
        encStartWallNs = s.wallNs;
        encStartThreadId = s.threadId;
        encActive = true;
    }

    // Zero-trap encoder close for CB-level mode: accumulates exact active wall
    // and checks thread affinity without calling thread_info().
    inline void onEncoderEndWall(const TbMetalPerfClockSample &s) {
        if (!encActive) {
            return;
        }
        const uint64_t wDelta = (s.wallNs >= encStartWallNs)
            ? (s.wallNs - encStartWallNs)
            : 0ull;
        activeEncWallNs += wDelta;
        if (encStartThreadId != s.threadId ||
            (hasCbCpuAnchor && s.threadId != cbAnchorThreadId)) {
            cbAllSameThread = false;
            callerTrueThreadCpu = false;
        }
        encStartCpuNs = 0ull;
        encStartWallNs = 0ull;
        encStartThreadId = 0ull;
        encStartTrueCpu = false;
        encActive = false;
    }

    inline void onCommitEnter(uint64_t nowTicks, const TbMetalPerfClockSample &s, uint32_t surfArg) {
        if (encActive) {
            if (cbCpuMode) {
                onEncoderEndWall(s);
            } else {
                onEncoderEnd(s);
            }
        }
        commitTicks = nowTicks;
        commitCpuStartNs = s.threadCpuNs;
        commitWallStartNs = s.wallNs;
        commitStartThreadId = s.threadId;
        commitStartTrueCpu = s.isTrueThreadCpu;
        if (cbCpuMode) {
            if (!hasCbCpuAnchor) {
                hasCbCpuAnchor = true;
                cbCpuAnchorNs = s.threadCpuNs;
                cbWallAnchorNs = s.wallNs;
                cbAnchorThreadId = s.threadId;
                cbAnchorTrueCpu = s.isTrueThreadCpu;
                cbAllSameThread = true;
                if (!cbAnchorTrueCpu) {
                    callerTrueThreadCpu = false;
                }
            } else if (s.threadId != cbAnchorThreadId) {
                cbAllSameThread = false;
                callerTrueThreadCpu = false;
            }
        } else if (!s.isTrueThreadCpu) {
            callerTrueThreadCpu = false;
        }
        commitCpuActive = true;
        surfaceArg = surfArg;
    }

    // Zero-trap commit enter when CB-level mode already has its CPU anchor
    // from the first encoder (avoids an extra thread_info() inside -commit).
    inline void onCommitEnterCbLevel(uint64_t nowTicks, const TbMetalPerfClockSample &s, bool isFullSample, uint32_t surfArg) {
        cbCpuMode = true;
        if (encActive) {
            onEncoderEndWall(s);
        }
        commitTicks = nowTicks;
        commitWallStartNs = s.wallNs;
        commitStartThreadId = s.threadId;
        commitStartTrueCpu = isFullSample && s.isTrueThreadCpu;
        if (!hasCbCpuAnchor) {
            hasCbCpuAnchor = true;
            cbCpuAnchorNs = s.threadCpuNs;
            cbWallAnchorNs = s.wallNs;
            cbAnchorThreadId = s.threadId;
            cbAnchorTrueCpu = isFullSample && s.isTrueThreadCpu;
            cbAllSameThread = true;
            if (!cbAnchorTrueCpu) {
                callerTrueThreadCpu = false;
            }
        } else if (s.threadId != cbAnchorThreadId) {
            cbAllSameThread = false;
            callerTrueThreadCpu = false;
        }
        commitCpuActive = true;
        surfaceArg = surfArg;
    }

    inline void onBeforeSubmitEnqueue(uint64_t nowTicks, const TbMetalPerfClockSample &s) {
        if (commitCpuActive) {
            const uint64_t wDelta = (s.wallNs >= commitWallStartNs)
                ? (s.wallNs - commitWallStartNs)
                : 0ull;
            activeEncWallNs += wDelta;
            const bool sameThread = (commitStartThreadId == s.threadId);
            if (cbCpuMode) {
                if (!sameThread || (hasCbCpuAnchor && s.threadId != cbAnchorThreadId)) {
                    cbAllSameThread = false;
                    callerTrueThreadCpu = false;
                }
                if (hasCbCpuAnchor && cbAnchorTrueCpu && s.isTrueThreadCpu && cbAllSameThread) {
                    const uint64_t spanWallNs = (s.wallNs >= cbWallAnchorNs)
                        ? (s.wallNs - cbWallAnchorNs)
                        : 0ull;
                    const uint64_t spanCpuNs = (s.threadCpuNs >= cbCpuAnchorNs)
                        ? (s.threadCpuNs - cbCpuAnchorNs)
                        : 0ull;
                    if (activeEncWallNs == 0ull) {
                        activeEncCpuNs = 0ull;
                    } else if (spanWallNs == 0ull || activeEncWallNs >= spanWallNs) {
                        activeEncCpuNs = spanCpuNs;
                    } else {
                        const uint64_t gapWallNs = spanWallNs - activeEncWallNs;
                        if (gapWallNs <= activeEncWallNs) {
                            // Tight multi-pass CB: split true thread CPU proportionally by active wall.
                            activeEncCpuNs = tbMetalPerfMulDivU64(spanCpuNs, activeEncWallNs, spanWallNs);
                        } else {
                            // Sparse CB with long idle gap: cap active CPU cleanly at active wall.
                            activeEncCpuNs = (spanCpuNs < activeEncWallNs) ? spanCpuNs : activeEncWallNs;
                        }
                    }
                } else {
                    callerTrueThreadCpu = false;
                    activeEncCpuNs = activeEncWallNs;
                }
            } else if (commitStartTrueCpu && s.isTrueThreadCpu && sameThread) {
                if (s.threadCpuNs >= commitCpuStartNs) {
                    activeEncCpuNs += (s.threadCpuNs - commitCpuStartNs);
                }
            } else {
                callerTrueThreadCpu = false;
                activeEncCpuNs += wDelta;
            }
            commitCpuStartNs = 0ull;
            commitWallStartNs = 0ull;
            commitStartThreadId = 0ull;
            commitStartTrueCpu = false;
            commitCpuActive = false;
        }
        enqueueTicks = nowTicks;
    }

    inline TbMetalPerfSplitTiming finalize(
        uint64_t submitEnterTicks,
        uint64_t encDoneTicks,
        uint64_t encodeThreadCpuNs,
        uint64_t encodeThreadWallNs,
        bool encodeTrueThreadCpu) const {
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
        out.callerWallActiveUs = tbMetalPerfNsToUsClamped(activeEncWallNs);
        out.encodeThreadWallActiveUs = tbMetalPerfNsToUsClamped(encodeThreadWallNs);
        out.callerPreemptOrWaitUs = (out.callerWallActiveUs > out.callerCpuUs)
            ? (out.callerWallActiveUs - out.callerCpuUs)
            : 0u;
        out.isTrueThreadCpu = callerTrueThreadCpu && encodeTrueThreadCpu;
        return out;
    }
};

struct TbMetalPerfEncDelta {
    uint64_t cpuNs = 0ull;
    uint64_t wallNs = 0ull;
    bool isTrueThreadCpu = false;
};

static inline TbMetalPerfEncDelta tbMetalPerfDiffSamples(
    const TbMetalPerfClockSample &start,
    const TbMetalPerfClockSample &end) {
    TbMetalPerfEncDelta out{};
    out.wallNs = (end.wallNs >= start.wallNs) ? (end.wallNs - start.wallNs) : 0ull;
    const bool sameThread = (start.threadId == end.threadId);
    out.isTrueThreadCpu = start.isTrueThreadCpu && end.isTrueThreadCpu && sameThread;
    if (out.isTrueThreadCpu) {
        out.cpuNs = (end.threadCpuNs >= start.threadCpuNs)
            ? (end.threadCpuNs - start.threadCpuNs)
            : 0ull;
    } else {
        out.cpuNs = out.wallNs;
    }
    return out;
}

// Single-writer thread-local EncodeThread per-CB CPU + wall accumulator (zero locks, zero heap allocs).
// Attributes EncodeThread CPU/wall ticks strictly to each work-owner CB ID on owner transitions:
//   - Interleaved A/B/A encoding and out-of-order submit (B submits before A) charge A's ticks
//     strictly to A and B's ticks strictly to B.
//   - Unassigned/unknown work (cbId == 0) accumulates in unassigned{Cpu,Wall}Ns and is NEVER
//     charged to any command buffer.
//   - Failed/parked/abandoned submits discard only their own CB's ticks into discarded{Cpu,Wall}Ns
//     without affecting any other live command buffer.
//   - Cross-thread clock mismatches fall back to wall delta and clear isTrueThreadCpu so downstream
//     analysis marks the CB as WALL_CLOCK_FALLBACK.
struct TbMetalPerfEncThreadAcc {
    static constexpr uint32_t kMaxTrackedCbs = 64u;

    struct CbSlot {
        uint32_t cbId = 0u;
        uint64_t cpuNs = 0ull;
        uint64_t wallNs = 0ull;
        uint64_t lastTouchedSeq = 0ull;
        bool allTrueCpu = true;
        bool hasSample = false;
        bool occupied = false;
    };

    CbSlot slots[kMaxTrackedCbs]{};
    uint64_t touchSeq = 0ull;

    uint32_t currentOwnerCbId = 0u;
    uint64_t segCpuStartNs = 0ull;
    uint64_t segWallStartNs = 0ull;
    uint64_t segStartThreadId = 0ull;
    bool batchActive = false;
    bool segStartTrueCpu = false;

    uint64_t unassignedCpuNs = 0ull;
    uint64_t unassignedWallNs = 0ull;
    uint64_t discardedCpuNs = 0ull;
    uint64_t discardedWallNs = 0ull;
    uint32_t evictedCbCount = 0u;

    inline uint32_t activeOwnerCbId() const {
        return currentOwnerCbId;
    }

    inline uint32_t trackedCbCount() const {
        uint32_t n = 0u;
        for (uint32_t i = 0u; i < kMaxTrackedCbs; ++i) {
            if (slots[i].occupied) ++n;
        }
        return n;
    }

    inline CbSlot *findSlot(uint32_t cbId) {
        if (cbId == 0u) return nullptr;
        for (uint32_t i = 0u; i < kMaxTrackedCbs; ++i) {
            if (slots[i].occupied && slots[i].cbId == cbId) {
                return &slots[i];
            }
        }
        return nullptr;
    }

    inline CbSlot *findOrAllocSlot(uint32_t cbId) {
        if (cbId == 0u) return nullptr;
        CbSlot *freeSlot = nullptr;
        CbSlot *oldestSlot = &slots[0];
        for (uint32_t i = 0u; i < kMaxTrackedCbs; ++i) {
            if (slots[i].occupied) {
                if (slots[i].cbId == cbId) {
                    return &slots[i];
                }
                if (slots[i].lastTouchedSeq < oldestSlot->lastTouchedSeq) {
                    oldestSlot = &slots[i];
                }
            } else if (!freeSlot) {
                freeSlot = &slots[i];
            }
        }
        CbSlot *target = freeSlot;
        if (!target) {
            // Table full: evict oldest abandoned CB into discarded stats (NEVER to another CB).
            discardedCpuNs += oldestSlot->cpuNs;
            discardedWallNs += oldestSlot->wallNs;
            ++evictedCbCount;
            target = oldestSlot;
        }
        *target = CbSlot{};
        target->cbId = cbId;
        target->occupied = true;
        target->lastTouchedSeq = ++touchSeq;
        return target;
    }

    inline void flushCurrentSegment(const TbMetalPerfClockSample &s) {
        if (!batchActive) {
            return;
        }
        const uint64_t wDelta = (s.wallNs >= segWallStartNs)
            ? (s.wallNs - segWallStartNs)
            : 0ull;
        const bool sameThread = (segStartThreadId == s.threadId);
        const bool trueCpu = segStartTrueCpu && s.isTrueThreadCpu && sameThread;
        const uint64_t cDelta = trueCpu
            ? ((s.threadCpuNs >= segCpuStartNs) ? (s.threadCpuNs - segCpuStartNs) : 0ull)
            : wDelta;

        if (currentOwnerCbId == 0u) {
            unassignedCpuNs += cDelta;
            unassignedWallNs += wDelta;
        } else if (CbSlot *slot = findOrAllocSlot(currentOwnerCbId)) {
            slot->cpuNs += cDelta;
            slot->wallNs += wDelta;
            if (!trueCpu) {
                slot->allTrueCpu = false;
            }
            slot->hasSample = true;
            slot->lastTouchedSeq = ++touchSeq;
        }
        segCpuStartNs = s.threadCpuNs;
        segWallStartNs = s.wallNs;
        segStartThreadId = s.threadId;
        segStartTrueCpu = s.isTrueThreadCpu;
    }

    inline void onBatchBegin(const TbMetalPerfClockSample &s, uint32_t initialOwnerCbId = 0u) {
        currentOwnerCbId = initialOwnerCbId;
        segCpuStartNs = s.threadCpuNs;
        segWallStartNs = s.wallNs;
        segStartThreadId = s.threadId;
        segStartTrueCpu = s.isTrueThreadCpu;
        batchActive = true;
    }

    inline void switchOwner(uint32_t newOwnerCbId, const TbMetalPerfClockSample &s) {
        if (!batchActive) {
            onBatchBegin(s, newOwnerCbId);
            return;
        }
        if (newOwnerCbId == currentOwnerCbId) {
            return;
        }
        flushCurrentSegment(s);
        currentOwnerCbId = newOwnerCbId;
    }

    inline void onBatchEnd(const TbMetalPerfClockSample &s) {
        if (batchActive) {
            flushCurrentSegment(s);
            currentOwnerCbId = 0u;
            segCpuStartNs = 0ull;
            segWallStartNs = 0ull;
            segStartThreadId = 0ull;
            segStartTrueCpu = false;
            batchActive = false;
        }
    }

    // Closes an active batch when no CB owns the tail segment (e.g. after
    // consumeForSubmit/discardSubmit already flushed the CB), skipping an extra
    // Mach thread_info() trap on unassigned teardown.
    inline void onBatchEndUnassigned() {
        currentOwnerCbId = 0u;
        segCpuStartNs = 0ull;
        segWallStartNs = 0ull;
        segStartThreadId = 0ull;
        segStartTrueCpu = false;
        batchActive = false;
    }

    inline TbMetalPerfEncDelta consumeForSubmit(uint32_t cbId, const TbMetalPerfClockSample &s) {
        if (batchActive) {
            flushCurrentSegment(s);
        }
        currentOwnerCbId = 0u;
        TbMetalPerfEncDelta out{};
        if (CbSlot *slot = findSlot(cbId)) {
            out.cpuNs = slot->cpuNs;
            out.wallNs = slot->wallNs;
            out.isTrueThreadCpu = (slot->hasSample ? slot->allTrueCpu : s.isTrueThreadCpu) &&
                                  s.isTrueThreadCpu;
            *slot = CbSlot{};
        } else {
            out.isTrueThreadCpu = s.isTrueThreadCpu;
        }
        return out;
    }

    inline void discardSubmit(uint32_t cbId, const TbMetalPerfClockSample &s) {
        if (batchActive) {
            flushCurrentSegment(s);
        }
        currentOwnerCbId = 0u;
        if (CbSlot *slot = findSlot(cbId)) {
            discardedCpuNs += slot->cpuNs;
            discardedWallNs += slot->wallNs;
            *slot = CbSlot{};
        }
    }

    inline void abandonCb(uint32_t cbId) {
        if (currentOwnerCbId == cbId) {
            currentOwnerCbId = 0u;
        }
        if (CbSlot *slot = findSlot(cbId)) {
            discardedCpuNs += slot->cpuNs;
            discardedWallNs += slot->wallNs;
            *slot = CbSlot{};
        }
    }

    inline void resetBatchStartAfterOverhead(const TbMetalPerfClockSample &s) {
        if (batchActive) {
            currentOwnerCbId = 0u;
            segCpuStartNs = s.threadCpuNs;
            segWallStartNs = s.wallNs;
            segStartThreadId = s.threadId;
            segStartTrueCpu = s.isTrueThreadCpu;
        }
    }
};

struct TbMetalPerfMakeEncoderScope {
    TbMetalPerfCbTiming *timing;
    TbMetalPerfSampleFn sampleFn;
    TbMetalPerfSampleFn wallSampleFn;
    bool began;
    bool kept;

    inline TbMetalPerfMakeEncoderScope(
        const TbMetalPerfRuntime &rt,
        TbMetalPerfCbTiming *t,
        TbMetalPerfSampleFn fullFn,
        TbMetalPerfSampleFn wallFn = nullptr)
        : timing(t), sampleFn(fullFn), wallSampleFn(wallFn), began(false), kept(false) {
        if (__builtin_expect(rt.isEnabled(), 0) && timing && fullFn && !timing->encActive) {
            if (wallSampleFn != nullptr) {
                if (!timing->hasCbCpuAnchor) {
                    timing->onEncoderBeginCbLevel(sampleFn(), true);
                } else {
                    timing->onEncoderBeginCbLevel(wallSampleFn(), false);
                }
            } else {
                timing->onEncoderBegin(sampleFn());
            }
            began = true;
        }
    }

    inline void commitEncoder() {
        kept = true;
    }

    inline ~TbMetalPerfMakeEncoderScope() {
        if (__builtin_expect(began && !kept, 0)) {
            if (wallSampleFn != nullptr) {
                timing->onEncoderEndWall(wallSampleFn());
            } else {
                timing->onEncoderEnd(sampleFn());
            }
        }
    }
};

struct TbMetalPerfEndEncoderScope {
    TbMetalPerfCbTiming *timing;
    TbMetalPerfSampleFn sampleFn;
    bool wallOnly;

    inline TbMetalPerfEndEncoderScope(
        TbMetalPerfCbTiming *t,
        TbMetalPerfSampleFn fn,
        bool isWallOnly = false)
        : timing(t), sampleFn(fn), wallOnly(isWallOnly) {}

    inline ~TbMetalPerfEndEncoderScope() {
        if (__builtin_expect(timing && timing->encActive, 0) && sampleFn) {
            if (wallOnly || timing->cbCpuMode) {
                timing->onEncoderEndWall(sampleFn());
            } else {
                timing->onEncoderEnd(sampleFn());
            }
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

    inline int flush(TbMetalPerfRuntime &rt, uint64_t nowTicks = 0ull) {
        if (count == 0u) {
            return 0;
        }
        const uint32_t n = count;
        count = 0u;
        return rt.flushBatch(events, n, nowTicks);
    }
};
