// SPDX-License-Identifier: MIT
// Metal synchronization policy, written-surface classification, sub-range cache maintenance,
// and gated per-process waitUntilScheduled latency telemetry for Adreno 825 (TB376FC).
//
// Hardware coherence invariants on TB376FC (SM8735 / Adreno 825):
//   - All processes (backboardd and client apps) submit into a single hardware ring buffer (RB0).
//   - Every RB0 submission epilogue emits CCU_CLEAN_COLOR/DEPTH/RESOLVE + UCHE CACHE_FLUSH7;
//     every cross-client prologue emits CP_WAIT_TIMESTAMP(prevFence) + CP_RESET_CONTEXT_STATE +
//     CACHE_INVALIDATE7.
//   - NativeMetalBridge's schedule_native_presentation() delays wait_until_scheduled() until
//     Turnip's KMD submit returns after writing the batch into RB0 and ringing CP_RB_WPTR.
//
// Consequence:
//   - Single-plane non-YCbCr GPU-to-GPU IOSurface handoffs (CAMetalLayer drawables / framebufferOnly
//     targets / WriteCombine IOSurfaces) are strictly ordered and coherent in RB0 once
//     waitUntilScheduled completes, without stalling the client CPU for full GPU completion.
//   - Command buffers with queued presentDrawable: batches (Freeform dual-layer atomic
//     CATransaction), Camera/Video/YCbCr producers, and non-drawable cacheable IOSurfaces
//     retain synchronous GPU completion + externalSyncGroup wait.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <type_traits>

enum class TbMetalProcessRole : uint8_t {
    RegularClient = 0u,
    RenderServer  = 1u, // backboardd (iPadOS) / WindowServer (macOS)
    CameraVideo   = 2u, // cameracaptured, avconferenced, mediaserverd, VTDecoderXPCService
};

enum TbMetalWriteFlags : uint32_t {
    kTbWriteNone               = 0u,
    kTbWriteDrawableSurface    = 1u << 0, // single-plane non-YCbCr IOSurface with isDrawable || framebufferOnly
    kTbWriteWcSurface          = 1u << 1, // single-plane non-YCbCr IOSurface confirmed WriteCombine (cacheKind == 2)
    kTbWriteCpuVisibleSurface  = 1u << 2, // single-plane non-YCbCr IOSurface neither drawable/fbOnly nor confirmed WC
    kTbWriteYCbCrSurface       = 1u << 3, // multi-plane (>=2) or YCbCr pixel-format IOSurface
    kTbWriteWrappedExplicit    = 1u << 4, // explicit GPU write to wrapped no-copy host buffer (blit / tex-on-wrapped)
    kTbWriteWrappedComputeBind = 1u << 5, // conservative compute-stage bind of writable wrapped host buffer
};

static constexpr uint32_t kTbWriteAnySurfaceMask =
    kTbWriteDrawableSurface | kTbWriteWcSurface | kTbWriteCpuVisibleSurface | kTbWriteYCbCrSurface;

static constexpr uint32_t kTbWriteAnyWrappedMask =
    kTbWriteWrappedExplicit | kTbWriteWrappedComputeBind;

// Bridge-internal read-only resource option bit preserved by tbSanitizeResourceOptions().
static constexpr uint64_t kTbResourceOptionReadOnly = 1ULL << 24;

enum class TbMetalWusAction : uint8_t {
    ScheduledOnly           = 0u, // wait_scheduled + _schedulingHandlers only (no CPU GPU-completion stall)
    FullSyncWaitAndExtGroup = 1u, // nmb_command_buffer_wait + _schedulingHandlers + _externalSyncGroup
    FullSyncWaitOnly        = 2u, // Legacy fallback: wait_scheduled + _schedulingHandlers + nmb_command_buffer_wait
};

enum class TbMetalWusReason : uint8_t {
    RenderServer              = 0u,
    InHandlerDeadlockGuard    = 1u,
    NoExternalWork            = 2u,
    GpuOrderedDrawableHandoff = 3u,
    GpuOrderedWcHandoff       = 4u,
    WrappedBufferAsync        = 5u,
    UpgradePresents           = 6u,
    UpgradeCameraVideoProc    = 7u,
    UpgradeYCbCrSurface       = 8u,
    UpgradeCpuVisibleSurface  = 9u,
    UpgradeLegacyFallback     = 10u,
    Count                     = 11u,
};

struct TbMetalWusInput {
    TbMetalProcessRole processRole = TbMetalProcessRole::RegularClient;
    bool wusSyncEnabled = true;          // TB376FC_WUS_SYNC != 0
    bool legacyWaitSchedSurface = true;  // METAL2VULKAN_WAIT_SCHED_SURFACE != 0
    uint32_t inHandlerDepth = 0u;
    bool hasPresents = false;
    bool hasNativePresentation = false;
    uint32_t writeFlags = kTbWriteNone;
};

struct TbMetalWusDecision {
    TbMetalWusAction action = TbMetalWusAction::ScheduledOnly;
    TbMetalWusReason reason = TbMetalWusReason::NoExternalWork;
};

static inline bool tbMetalIsCameraCommitSyncProc(const char *progName) {
    if (!progName || !progName[0]) return false;
    return std::strcmp(progName, "cameracaptured") == 0 ||
           std::strcmp(progName, "avconferenced") == 0;
}

static inline TbMetalProcessRole tbMetalClassifyProcess(bool isRenderServer, const char *progName) {
    if (isRenderServer) return TbMetalProcessRole::RenderServer;
    if (!progName || !progName[0]) return TbMetalProcessRole::RegularClient;
    if (tbMetalIsCameraCommitSyncProc(progName) ||
        std::strcmp(progName, "mediaserverd") == 0 ||
        std::strcmp(progName, "VTDecoderXPCService") == 0) {
        return TbMetalProcessRole::CameraVideo;
    }
    return TbMetalProcessRole::RegularClient;
}

static inline bool tbMetalIsYCbCrFormat(
    uint64_t metalPixelFormat,
    uint32_t iosurfaceFourCC,
    size_t planeCount) {
    if (planeCount >= 2u) return true;
    // Apple private Metal YCbCr pixel formats (MTLPixelFormatYCBCR* 500..515).
    if (metalPixelFormat >= 500ULL && metalPixelFormat <= 515ULL) return true;
    switch (iosurfaceFourCC) {
        case 0x34323076u: // '420v' (NV12 video range)
        case 0x34323066u: // '420f' (NV12 full range)
        case 0x78343230u: // 'x420' (10-bit 4:2:0 video range)
        case 0x78663230u: // 'xf20' (10-bit 4:2:0 full range)
        case 0x78763230u: // 'xv20'
        case 0x70343230u: // 'p420'
        case 0x32767579u: // '2vuy' (4:2:2 UYVY)
        case 0x79757673u: // 'yuvs' (4:2:2 YUY2)
        case 0x34323276u: // '422v'
        case 0x34323266u: // '422f'
        case 0x34343476u: // '444v'
        case 0x34343466u: // '444f'
            return true;
        default:
            return false;
    }
}

static inline uint32_t tbMetalClassifySurfaceWrite(
    bool hasSurface,
    bool isMultiPlaneOrYCbCr,
    bool isDrawable,
    bool isFramebufferOnly,
    uint8_t cacheKind) {
    if (!hasSurface) return kTbWriteNone;
    if (isMultiPlaneOrYCbCr) return kTbWriteYCbCrSurface;
    if (isDrawable || isFramebufferOnly) return kTbWriteDrawableSurface;
    if (cacheKind == 2u) return kTbWriteWcSurface;
    return kTbWriteCpuVisibleSurface;
}

static inline bool tbMetalCanWrappedBufferBeWritten(bool isWrapped, uint64_t resourceOptions) {
    return isWrapped && ((resourceOptions & kTbResourceOptionReadOnly) == 0ULL);
}

static inline bool tbMetalWusReasonIsUpgrade(TbMetalWusReason reason) {
    const uint8_t r = static_cast<uint8_t>(reason);
    return r >= static_cast<uint8_t>(TbMetalWusReason::UpgradePresents) &&
           r < static_cast<uint8_t>(TbMetalWusReason::Count);
}

static inline bool tbMetalWusReasonIsSaved(TbMetalWusReason reason) {
    return reason == TbMetalWusReason::GpuOrderedDrawableHandoff ||
           reason == TbMetalWusReason::GpuOrderedWcHandoff ||
           reason == TbMetalWusReason::WrappedBufferAsync;
}

static inline const char *tbMetalWusReasonName(TbMetalWusReason reason) {
    switch (reason) {
        case TbMetalWusReason::RenderServer:              return "rs";
        case TbMetalWusReason::InHandlerDeadlockGuard:    return "hdl";
        case TbMetalWusReason::NoExternalWork:            return "none";
        case TbMetalWusReason::GpuOrderedDrawableHandoff: return "gpu-drw";
        case TbMetalWusReason::GpuOrderedWcHandoff:       return "gpu-wc";
        case TbMetalWusReason::WrappedBufferAsync:        return "wrap-async";
        case TbMetalWusReason::UpgradePresents:           return "up-pres";
        case TbMetalWusReason::UpgradeCameraVideoProc:    return "up-cam";
        case TbMetalWusReason::UpgradeYCbCrSurface:       return "up-ycbcr";
        case TbMetalWusReason::UpgradeCpuVisibleSurface:  return "up-cpuvis";
        case TbMetalWusReason::UpgradeLegacyFallback:     return "up-fb";
        default:                                          return "?";
    }
}

static inline TbMetalWusDecision tbMetalDecideWusSync(const TbMetalWusInput &in) {
    if (in.processRole == TbMetalProcessRole::RenderServer) {
        return {TbMetalWusAction::ScheduledOnly, TbMetalWusReason::RenderServer};
    }
    if (in.inHandlerDepth > 0u) {
        return {TbMetalWusAction::ScheduledOnly, TbMetalWusReason::InHandlerDeadlockGuard};
    }

    const bool hasAnyWrite = (in.writeFlags != kTbWriteNone);
    const bool hasAnySurfaceWrite = (in.writeFlags & kTbWriteAnySurfaceMask) != 0u;

    // Explicit legacy kill-switch (tb376fc-wus-sync=0): preserve pre-existing fallback behavior.
    if (!in.wusSyncEnabled) {
        if (in.legacyWaitSchedSurface && in.hasNativePresentation) {
            return {TbMetalWusAction::FullSyncWaitOnly, TbMetalWusReason::UpgradeLegacyFallback};
        }
        return {TbMetalWusAction::ScheduledOnly, TbMetalWusReason::NoExternalWork};
    }

    // Queued presentDrawable: executes inside -finish atomic CATransaction -> always sync.
    if (in.hasPresents) {
        return {TbMetalWusAction::FullSyncWaitAndExtGroup, TbMetalWusReason::UpgradePresents};
    }

    // No written surfaces or wrapped buffers (including StoreActionDontCare-only passes).
    if (!hasAnyWrite) {
        return {TbMetalWusAction::ScheduledOnly, TbMetalWusReason::NoExternalWork};
    }

    // Multi-plane / YCbCr IOSurfaces require post-GPU seed sync and CPU coherence.
    if ((in.writeFlags & kTbWriteYCbCrSurface) != 0u) {
        return {TbMetalWusAction::FullSyncWaitAndExtGroup, TbMetalWusReason::UpgradeYCbCrSurface};
    }

    // Camera/Video daemon IOSurface producers always complete synchronously on WUS.
    if (in.processRole == TbMetalProcessRole::CameraVideo && hasAnySurfaceWrite) {
        return {TbMetalWusAction::FullSyncWaitAndExtGroup, TbMetalWusReason::UpgradeCameraVideoProc};
    }

    // Non-drawable, non-WC cacheable IOSurfaces retain conservative full sync.
    if ((in.writeFlags & kTbWriteCpuVisibleSurface) != 0u) {
        return {TbMetalWusAction::FullSyncWaitAndExtGroup, TbMetalWusReason::UpgradeCpuVisibleSurface};
    }

    // Single-plane non-YCbCr drawable / framebufferOnly / WriteCombine IOSurfaces:
    // RB0 FIFO ordering + CCU/UCHE flush guarantees GPU-to-GPU coherence without CPU stall.
    if ((in.writeFlags & kTbWriteDrawableSurface) != 0u) {
        return {TbMetalWusAction::ScheduledOnly, TbMetalWusReason::GpuOrderedDrawableHandoff};
    }
    if ((in.writeFlags & kTbWriteWcSurface) != 0u) {
        return {TbMetalWusAction::ScheduledOnly, TbMetalWusReason::GpuOrderedWcHandoff};
    }

    // Wrapped host buffers alone do not require WUS completion (Metal requires waitUntilCompleted
    // for CPU readback, and -finish still performs post-GPU dc civac before completed handlers).
    return {TbMetalWusAction::ScheduledOnly, TbMetalWusReason::WrappedBufferAsync};
}

// Determines whether a GPU-written IOSurface requires an IOSurfaceLock/Unlock(0) seed bump.
// Multi-plane / YCbCr surfaces ALWAYS bump (prevents YCbCrConverter stale-seed freeze).
// RenderServer (backboardd) display scanout drawables go straight to DPU scanout hardware
// (which never reads IOSurfaceGetSeed), eliminating 240 IOKit IPC traps/sec at 120 Hz.
static inline bool tbMetalShouldBumpWrittenSurfaceSeed(
    TbMetalProcessRole role,
    bool isMultiPlaneOrYCbCr,
    bool isDrawable,
    bool isFramebufferOnly) {
    if (isMultiPlaneOrYCbCr) return true;
    if (role == TbMetalProcessRole::RenderServer && (isDrawable || isFramebufferOnly)) {
        return false;
    }
    return true;
}

// Determines whether pre-submit 0x7102 D-cache clean (dc cvac) may be skipped for a
// cacheable IOSurface whose kernel seed has not changed since the last clean/invalidate.
// - Seed 0 NEVER skips (protects unseeded cross-process/VPU/Camera CAImageQueue rings).
// - Post-GPU invalidates (afterGpu == true) NEVER skip via seed matching.
// - Surfaces > 4 MiB skip on unchanged nonzero seed across all processes.
// - Surfaces <= 4 MiB skip in RenderServer (backboardd), where imported IOSurfaces come from
//   cross-process producers whose CPU writes advance IOSurfaceGetSeed() (eliminating redundant
//   per-frame 0x7102 cleans on Control Center tiles/icons/backdrop intermediates), while
//   non-RenderServer processes conservatively keep cleaning <= 4 MiB cacheable surfaces.
static constexpr uint64_t kTbLegacySeedSkipMinBytes = 4ULL << 20;

static inline bool tbMetalCanSkipPreSubmitSurfaceClean(
    TbMetalProcessRole role,
    bool afterGpu,
    bool hasFlushed,
    uint64_t surfaceId,
    uint64_t alignedBytes,
    uint32_t currentSeed,
    uint32_t lastFlushedSeed) {
    if (afterGpu || !hasFlushed || surfaceId == 0ULL || alignedBytes == 0ULL ||
        currentSeed == 0u || currentSeed != lastFlushedSeed) {
        return false;
    }
    if (alignedBytes > kTbLegacySeedSkipMinBytes) {
        return true;
    }
    return role == TbMetalProcessRole::RenderServer;
}

// Updates a surface's seed-flush tracking entry after a GPU-write seed bump.
// - When called from -finish AFTER flushSurfacesTb(..., afterGpu=true) already ran dc civac on
//   a cacheable (cacheKind == 1) surface and the post-bump seed is nonzero, advance lastFlushedSeed
//   and keep hasFlushed = 1 so the next GPU frame avoids a redundant full-surface dc cvac (CPU wrote
//   zero bytes; any subsequent CPU IOSurfaceLock or replaceRegion advances the seed or clears hasFlushed).
// - When called early (before -finish cache maintenance) or when postBumpSeed == 0 or cacheKind == 0,
//   conservatively clear hasFlushed = 0. WriteCombine (cacheKind == 2) entries remain untouched.
static inline void tbMetalUpdateSeedStateAfterGpuBump(
    bool afterGpuCacheMaintDone,
    uint8_t cacheKind,
    uint32_t postBumpSeed,
    uint32_t *inOutLastFlushedSeed,
    uint8_t *inOutHasFlushed) {
    if (!inOutLastFlushedSeed || !inOutHasFlushed) return;
    if (cacheKind == 2u) return;
    if (afterGpuCacheMaintDone && cacheKind == 1u && postBumpSeed != 0u) {
        *inOutLastFlushedSeed = postBumpSeed;
        *inOutHasFlushed = 1u;
    } else {
        *inOutHasFlushed = 0u;
    }
}

// Coalesced byte-range dirty tracker for wrapped (newBufferWithBytesNoCopy:) buffers.
// Preserves full-buffer cleaning on contents/replaceRegion/init (MTLStorageModeShared safety)
// while narrowing pre-GPU dc cvac to the coalesced dirty pages when only didModifyRange: was called.
struct TbMetalDirtyRange {
    uint8_t dirtyAll = 0u;
    uint64_t start = 0u;
    uint64_t end = 0u;

    inline void markAll() {
        dirtyAll = 1u;
        start = 0u;
        end = 0u;
    }

    inline void markRange(uint64_t location, uint64_t length, uint64_t bufferLength) {
        if (dirtyAll || length == 0u || bufferLength == 0u || location >= bufferLength) return;
        const uint64_t maxAvail = bufferLength - location;
        const uint64_t clampedLen = (length > maxAvail) ? maxAvail : length;
        const uint64_t rangeEnd = location + clampedLen;
        if (location == 0u && rangeEnd >= bufferLength) {
            markAll();
            return;
        }
        if (start == end) {
            start = location;
            end = rangeEnd;
        } else {
            if (location < start) start = location;
            if (rangeEnd > end) end = rangeEnd;
        }
    }

    inline bool isDirty() const {
        return dirtyAll != 0u || start < end;
    }

    inline void clear() {
        dirtyAll = 0u;
        start = 0u;
        end = 0u;
    }
};

struct TbMetalCleanSpan {
    uint64_t addr = 0u;
    uint64_t bytes = 0u;
    uint64_t fullBytes = 0u;
    bool subRangeUsed = false;
};

static inline TbMetalCleanSpan tbMetalComputeWrappedCleanSpan(
    uint64_t wrappedAddr,
    uint64_t bufferLen,
    uint64_t aliasAddr,
    uint64_t aliasLen,
    uint64_t pageSize,
    const TbMetalDirtyRange &dirty,
    bool afterGpu) {
    TbMetalCleanSpan out{};
    if (bufferLen == 0u || (wrappedAddr == 0u && aliasAddr == 0u)) return out;
    const bool hasAlias = (aliasAddr != 0u && aliasLen >= bufferLen);
    const uint64_t fullAddr = hasAlias ? aliasAddr : wrappedAddr;
    const uint64_t fullLen  = hasAlias ? aliasLen  : bufferLen;
    out.addr = fullAddr;
    out.bytes = fullLen;
    out.fullBytes = fullLen;

    if (afterGpu || dirty.dirtyAll != 0u || dirty.start >= dirty.end) {
        return out;
    }
    if (pageSize == 0u || (pageSize & (pageSize - 1u)) != 0u) {
        return out;
    }
    const uint64_t pageMask = pageSize - 1u;
    const uint64_t subPageOff = wrappedAddr & pageMask;
    if (bufferLen > UINT64_MAX - subPageOff ||
        subPageOff + bufferLen > UINT64_MAX - pageMask) {
        return out;
    }
    const uint64_t expectedPageAliasLen = (subPageOff + bufferLen + pageMask) & ~pageMask;
    if (hasAlias && aliasLen != expectedPageAliasLen) {
        // HostMapping::alias used a granule larger than pageSize; safely clean full alias.
        return out;
    }

    const uint64_t clampedEnd = (dirty.end > bufferLen) ? bufferLen : dirty.end;
    if (dirty.start >= clampedEnd) return out;

    if (hasAlias) {
        const uint64_t rawBegin = subPageOff + dirty.start;
        const uint64_t rawEnd   = subPageOff + clampedEnd;
        const uint64_t alignedBegin = rawBegin & ~pageMask;
        const uint64_t alignedEnd   = (rawEnd + pageMask) & ~pageMask;
        const uint64_t finalEnd = (alignedEnd > aliasLen) ? aliasLen : alignedEnd;
        if (finalEnd <= alignedBegin) return out;
        out.addr = aliasAddr + alignedBegin;
        out.bytes = finalEnd - alignedBegin;
        out.subRangeUsed = (out.bytes < fullLen);
        return out;
    }

    if (dirty.start > UINT64_MAX - wrappedAddr || clampedEnd > UINT64_MAX - wrappedAddr) {
        return out;
    }
    const uint64_t rawAddrBegin = wrappedAddr + dirty.start;
    const uint64_t rawAddrEnd   = wrappedAddr + clampedEnd;
    if (rawAddrEnd > UINT64_MAX - pageMask) return out;
    const uint64_t alignedBegin = rawAddrBegin & ~pageMask;
    const uint64_t alignedEnd   = (rawAddrEnd + pageMask) & ~pageMask;
    if (alignedEnd <= alignedBegin) return out;
    out.addr = alignedBegin;
    out.bytes = alignedEnd - alignedBegin;
    out.subRangeUsed = (out.bytes < fullLen);
    return out;
}

// Lock-free per-process WUS upgrade & cache-sync counters (collected only when diagnostics are enabled).
struct TbMetalWusTelemetry {
    static constexpr size_t kReasonCount = static_cast<size_t>(TbMetalWusReason::Count);

    std::atomic<uint64_t> reasonCount[kReasonCount]{};
    std::atomic<uint64_t> reasonWaitUsTotal[kReasonCount]{};
    std::atomic<uint64_t> reasonWaitUsMax[kReasonCount]{};
    std::atomic<uint64_t> seedBumpsSkipped{0u};
    std::atomic<uint64_t> smallSurfaceSeedSkips{0u};
    std::atomic<uint64_t> subRangeCleans{0u};
    std::atomic<uint64_t> subRangeBytesSaved{0u};
    std::atomic<uint64_t> wcFastSkips{0u};

    static inline void atomicUpdateMax(std::atomic<uint64_t> &slot, uint64_t value) {
        uint64_t cur = slot.load(std::memory_order_relaxed);
        while (value > cur &&
               !slot.compare_exchange_weak(cur, value, std::memory_order_relaxed, std::memory_order_relaxed)) {
        }
    }

    inline void reset() {
        for (size_t i = 0u; i < kReasonCount; ++i) {
            reasonCount[i].store(0u, std::memory_order_relaxed);
            reasonWaitUsTotal[i].store(0u, std::memory_order_relaxed);
            reasonWaitUsMax[i].store(0u, std::memory_order_relaxed);
        }
        seedBumpsSkipped.store(0u, std::memory_order_relaxed);
        smallSurfaceSeedSkips.store(0u, std::memory_order_relaxed);
        subRangeCleans.store(0u, std::memory_order_relaxed);
        subRangeBytesSaved.store(0u, std::memory_order_relaxed);
        wcFastSkips.store(0u, std::memory_order_relaxed);
    }

    inline void recordWus(TbMetalWusReason reason, uint64_t waitUs) {
        const size_t idx = static_cast<size_t>(reason);
        if (idx >= kReasonCount) return;
        reasonCount[idx].fetch_add(1u, std::memory_order_relaxed);
        reasonWaitUsTotal[idx].fetch_add(waitUs, std::memory_order_relaxed);
        atomicUpdateMax(reasonWaitUsMax[idx], waitUs);
    }

    inline uint64_t countOf(TbMetalWusReason reason) const {
        const size_t idx = static_cast<size_t>(reason);
        return (idx < kReasonCount) ? reasonCount[idx].load(std::memory_order_relaxed) : 0u;
    }

    inline uint64_t waitUsTotalOf(TbMetalWusReason reason) const {
        const size_t idx = static_cast<size_t>(reason);
        return (idx < kReasonCount) ? reasonWaitUsTotal[idx].load(std::memory_order_relaxed) : 0u;
    }

    inline uint64_t waitUsMaxOf(TbMetalWusReason reason) const {
        const size_t idx = static_cast<size_t>(reason);
        return (idx < kReasonCount) ? reasonWaitUsMax[idx].load(std::memory_order_relaxed) : 0u;
    }

    inline uint64_t totalUpgradedCalls() const {
        uint64_t n = 0u;
        for (size_t i = static_cast<size_t>(TbMetalWusReason::UpgradePresents); i < kReasonCount; ++i) {
            n += reasonCount[i].load(std::memory_order_relaxed);
        }
        return n;
    }

    inline uint64_t totalUpgradedWaitUs() const {
        uint64_t us = 0u;
        for (size_t i = static_cast<size_t>(TbMetalWusReason::UpgradePresents); i < kReasonCount; ++i) {
            us += reasonWaitUsTotal[i].load(std::memory_order_relaxed);
        }
        return us;
    }

    inline uint64_t maxUpgradedWaitUs() const {
        uint64_t mx = 0u;
        for (size_t i = static_cast<size_t>(TbMetalWusReason::UpgradePresents); i < kReasonCount; ++i) {
            const uint64_t v = reasonWaitUsMax[i].load(std::memory_order_relaxed);
            if (v > mx) mx = v;
        }
        return mx;
    }

    inline uint64_t totalSavedCalls() const {
        return countOf(TbMetalWusReason::GpuOrderedDrawableHandoff) +
               countOf(TbMetalWusReason::GpuOrderedWcHandoff) +
               countOf(TbMetalWusReason::WrappedBufferAsync);
    }

    inline uint64_t totalSavedWaitUs() const {
        return waitUsTotalOf(TbMetalWusReason::GpuOrderedDrawableHandoff) +
               waitUsTotalOf(TbMetalWusReason::GpuOrderedWcHandoff) +
               waitUsTotalOf(TbMetalWusReason::WrappedBufferAsync);
    }

    inline size_t formatSummary(
        int pid,
        const char *procName,
        char *buf,
        size_t cap) const {
        if (!buf || cap == 0u) return 0u;
        const char *pn = (procName && procName[0]) ? procName : "?";
        const int n = std::snprintf(
            buf,
            cap,
            "WUS pid=%d proc=%.20s up=%llu(%llums,mx=%llums) sv=%llu(%llums) "
            "pr=%llu cam=%llu yc=%llu cv=%llu fb=%llu dr=%llu wc=%llu wr=%llu "
            "sbsk=%llu sm=%llu sub=%llu/%lluK wcf=%llu",
            pid,
            pn,
            static_cast<unsigned long long>(totalUpgradedCalls()),
            static_cast<unsigned long long>(totalUpgradedWaitUs() / 1000u),
            static_cast<unsigned long long>(maxUpgradedWaitUs() / 1000u),
            static_cast<unsigned long long>(totalSavedCalls()),
            static_cast<unsigned long long>(totalSavedWaitUs() / 1000u),
            static_cast<unsigned long long>(countOf(TbMetalWusReason::UpgradePresents)),
            static_cast<unsigned long long>(countOf(TbMetalWusReason::UpgradeCameraVideoProc)),
            static_cast<unsigned long long>(countOf(TbMetalWusReason::UpgradeYCbCrSurface)),
            static_cast<unsigned long long>(countOf(TbMetalWusReason::UpgradeCpuVisibleSurface)),
            static_cast<unsigned long long>(countOf(TbMetalWusReason::UpgradeLegacyFallback)),
            static_cast<unsigned long long>(countOf(TbMetalWusReason::GpuOrderedDrawableHandoff)),
            static_cast<unsigned long long>(countOf(TbMetalWusReason::GpuOrderedWcHandoff)),
            static_cast<unsigned long long>(countOf(TbMetalWusReason::WrappedBufferAsync)),
            static_cast<unsigned long long>(seedBumpsSkipped.load(std::memory_order_relaxed)),
            static_cast<unsigned long long>(smallSurfaceSeedSkips.load(std::memory_order_relaxed)),
            static_cast<unsigned long long>(subRangeCleans.load(std::memory_order_relaxed)),
            static_cast<unsigned long long>(subRangeBytesSaved.load(std::memory_order_relaxed) >> 10),
            static_cast<unsigned long long>(wcFastSkips.load(std::memory_order_relaxed)));
        if (n < 0) {
            buf[0] = '\0';
            return 0u;
        }
        return (static_cast<size_t>(n) >= cap) ? (cap - 1u) : static_cast<size_t>(n);
    }
};

// Held IOSurface import cache limits and completion-time trim throttling policy.
// RenderServer keeps up to 128 surfaces (bounded by the unchanged 288 MiB byte cap)
// so Control Center / Today View / Multitask tile working sets avoid count-cap thrashing.
static constexpr size_t   kTbHeldImportMaxCountRS       = 128u;
static constexpr uint64_t kTbHeldImportMaxBytesRS       = 288ULL << 20;
static constexpr size_t   kTbHeldImportMaxCountClient   = 24u;
static constexpr uint64_t kTbHeldImportMaxBytesClient   = 64ULL << 20;
static constexpr uint64_t kTbHeldImportTrimIntervalMask = 31u;

static inline size_t tbMetalHeldImportMaxCount(bool isRenderServer) {
    return isRenderServer ? kTbHeldImportMaxCountRS : kTbHeldImportMaxCountClient;
}

static inline uint64_t tbMetalHeldImportMaxBytes(bool isRenderServer) {
    return isRenderServer ? kTbHeldImportMaxBytesRS : kTbHeldImportMaxBytesClient;
}

// Decides whether completion-time held-import trimming should acquire the import lock and
// sweep dead (retainCount <= 1) or over-cap entries.
// - Memory-pressure and explicit trims (all || force) always execute immediately.
// - Empty tables skip lock acquisition completely.
// - At or above 75% of the count or byte cap, trims execute on every completion.
// - Below watermark, trims run every 32 completions so unreferenced surfaces are reaped
//   promptly without contending with the render-server import path on every frame.
static inline bool tbMetalShouldTrimHeldImports(
    bool all,
    bool force,
    bool isRenderServer,
    size_t heldCount,
    uint64_t heldBytes,
    uint64_t callSeq) {
    if (all || force) return true;
    if (heldCount == 0u) return false;
    const size_t warnCount = (tbMetalHeldImportMaxCount(isRenderServer) * 3u) / 4u;
    const uint64_t warnBytes = (tbMetalHeldImportMaxBytes(isRenderServer) * 3u) / 4u;
    if (heldCount >= warnCount || heldBytes >= warnBytes) return true;
    return (callSeq & kTbHeldImportTrimIntervalMask) == 0u;
}

// Per-encoder, zero-allocation, trivially-destructible resource binding & dynamic state cache.
// Embedded directly inside NBEncoder (all-zeros valid initial state; POD-safe with pooled
// memset-zero construction) to elide redundant sampler/buffer/offset/texture/pipeline/blend/
// stencil/depth-bias FFI calls and EncodeBatch entries within a single Metal pass.
//
// Stage banking:
//   - Compute encoders only use stage 0; render encoders only use stages 1 (vertex), 2 (fragment),
//     and 3 (tile). Within any single encoder, stage 0 and stage 1 are mutually exclusive and
//     share bank 0; stage 2 uses bank 1; stage >= 3 (tile) bypasses the cache.
//   - Every non-null cached pointer was already retained by NBCommandBuffer._resourceOwners on
//     the bind that populated the slot, so pointer reuse (ABA) within the encoder cannot occur.
struct TbMetalEncoderBindCache {
    static constexpr size_t kBanks        = 2u;
    static constexpr size_t kBufferSlots  = 16u;
    static constexpr size_t kTextureSlots = 16u;
    static constexpr size_t kSamplerSlots = 8u;

    static constexpr uint8_t kBufEmpty       = 0u;
    static constexpr uint8_t kBufBound       = 1u;
    static constexpr uint8_t kBufNull        = 2u;
    static constexpr uint8_t kBufInlineBytes = 3u;

    static constexpr uint8_t kStateComputePipeline = 1u << 0;
    static constexpr uint8_t kStateBlendColor      = 1u << 1;
    static constexpr uint8_t kStateStencilRef      = 1u << 2;
    static constexpr uint8_t kStateDepthBias       = 1u << 3;

    const void *bufPtr[kBanks][kBufferSlots];
    uint64_t    bufOff[kBanks][kBufferSlots];
    uint16_t    bufValid[kBanks];
    uint8_t     bufKind[kBanks][kBufferSlots];

    const void *texPtr[kBanks][kTextureSlots];
    uint32_t    texValid[kBanks];

    const void *sampPtr[kBanks][kSamplerSlots];
    uint32_t    sampValid[kBanks];

    const void *computePipeline;
    uint32_t    blendBits[4];
    uint32_t    stencilFront;
    uint32_t    stencilBack;
    uint32_t    depthBiasBits[3];
    uint8_t     stateMask;

    static inline bool stageToBank(uint32_t stage, size_t *outBank) {
        if (stage > 2u) return false;
        *outBank = (stage == 2u) ? 1u : 0u;
        return true;
    }

    static inline uint32_t floatBits(float v) {
        uint32_t bits = 0u;
        std::memcpy(&bits, &v, sizeof bits);
        return bits;
    }

    inline void clear() {
        std::memset(this, 0, sizeof(*this));
    }

    // Fast reset for recycled pooled encoders: resets only the validity bitmasks
    // and dynamic-state mask (24 bytes vs ~1 KiB full memset). Every reader gates
    // slot access on bufValid / texValid / sampValid / stateMask first.
    inline void clearFast() {
        bufValid[0] = 0u;
        bufValid[1] = 0u;
        texValid[0] = 0u;
        texValid[1] = 0u;
        sampValid[0] = 0u;
        sampValid[1] = 0u;
        stateMask = 0u;
    }

    // Returns true if (stage, index) already has the identical buffer binding (redundant call).
    inline bool checkOrRecordBuffer(uint32_t stage, size_t index, const void *ptr, uint64_t offset) {
        size_t bank = 0u;
        if (!stageToBank(stage, &bank) || index >= kBufferSlots) return false;
        const uint16_t bit = static_cast<uint16_t>(1u << index);
        const uint8_t wantKind = ptr ? kBufBound : kBufNull;
        const uint64_t normOff = ptr ? offset : 0u;
        if ((bufValid[bank] & bit) != 0u &&
            bufKind[bank][index] == wantKind &&
            bufPtr[bank][index] == ptr &&
            bufOff[bank][index] == normOff) {
            return true;
        }
        bufValid[bank] |= bit;
        bufKind[bank][index] = wantKind;
        bufPtr[bank][index] = ptr;
        bufOff[bank][index] = normOff;
        return false;
    }

    // Returns true if (stage, index) has a non-null buffer bound at the exact same offset.
    // Slots in Empty, Null, or InlineBytes state are never deduplicated so bridge validation runs.
    inline bool checkOrRecordBufferOffset(uint32_t stage, size_t index, uint64_t offset) {
        size_t bank = 0u;
        if (!stageToBank(stage, &bank) || index >= kBufferSlots) return false;
        const uint16_t bit = static_cast<uint16_t>(1u << index);
        if ((bufValid[bank] & bit) == 0u || bufKind[bank][index] != kBufBound) return false;
        if (bufOff[bank][index] == offset) return true;
        bufOff[bank][index] = offset;
        return false;
    }

    // Marks (stage, index) as overwritten by inline setBytes: so a later setBuffer: cannot hit.
    inline void invalidateBufferForInlineBytes(uint32_t stage, size_t index) {
        size_t bank = 0u;
        if (!stageToBank(stage, &bank) || index >= kBufferSlots) return;
        bufValid[bank] &= static_cast<uint16_t>(~(1u << index));
        bufKind[bank][index] = kBufInlineBytes;
        bufPtr[bank][index] = nullptr;
        bufOff[bank][index] = 0u;
    }

    // Clears (stage, index) back to Empty (used if validation rejects a foreign object).
    inline void invalidateBuffer(uint32_t stage, size_t index) {
        size_t bank = 0u;
        if (!stageToBank(stage, &bank) || index >= kBufferSlots) return;
        bufValid[bank] &= static_cast<uint16_t>(~(1u << index));
        bufKind[bank][index] = kBufEmpty;
        bufPtr[bank][index] = nullptr;
        bufOff[bank][index] = 0u;
    }

    // Returns true if (stage, index) already holds the exact validated texture pointer.
    inline bool matchesTexture(uint32_t stage, size_t index, const void *ptr) const {
        size_t bank = 0u;
        if (!stageToBank(stage, &bank) || index >= kTextureSlots) return false;
        const uint32_t bit = 1u << index;
        return (texValid[bank] & bit) != 0u && texPtr[bank][index] == ptr;
    }

    inline void recordTexture(uint32_t stage, size_t index, const void *ptr) {
        size_t bank = 0u;
        if (!stageToBank(stage, &bank) || index >= kTextureSlots) return;
        texValid[bank] |= (1u << index);
        texPtr[bank][index] = ptr;
    }

    // Returns true if (stage, index) already holds the exact texture pointer and does not need
    // a mid-encoder surface seed refresh (e.g. after replaceRegion: cleared hasSurfaceSeed).
    inline bool checkOrRecordTexture(uint32_t stage, size_t index, const void *ptr, bool forceRefresh) {
        if (!forceRefresh && matchesTexture(stage, index, ptr)) return true;
        recordTexture(stage, index, ptr);
        return false;
    }

    // Returns true if (stage, index) already holds the exact sampler pointer.
    inline bool checkOrRecordSampler(uint32_t stage, size_t index, const void *ptr) {
        size_t bank = 0u;
        if (!stageToBank(stage, &bank) || index >= kSamplerSlots) return false;
        const uint32_t bit = 1u << index;
        if ((sampValid[bank] & bit) != 0u && sampPtr[bank][index] == ptr) {
            return true;
        }
        sampValid[bank] |= bit;
        sampPtr[bank][index] = ptr;
        return false;
    }

    inline void invalidateSampler(uint32_t stage, size_t index) {
        size_t bank = 0u;
        if (!stageToBank(stage, &bank) || index >= kSamplerSlots) return;
        sampValid[bank] &= ~(1u << index);
        sampPtr[bank][index] = nullptr;
    }

    inline bool matchesComputePipeline(const void *ptr) const {
        return (stateMask & kStateComputePipeline) != 0u && computePipeline == ptr;
    }

    inline void recordComputePipeline(const void *ptr) {
        stateMask |= kStateComputePipeline;
        computePipeline = ptr;
    }

    inline bool checkOrRecordComputePipeline(const void *ptr) {
        if (matchesComputePipeline(ptr)) return true;
        recordComputePipeline(ptr);
        return false;
    }

    inline bool checkOrRecordBlendColor(float r, float g, float b, float a) {
        const uint32_t bits[4] = {floatBits(r), floatBits(g), floatBits(b), floatBits(a)};
        if ((stateMask & kStateBlendColor) != 0u &&
            std::memcmp(blendBits, bits, sizeof bits) == 0) {
            return true;
        }
        stateMask |= kStateBlendColor;
        std::memcpy(blendBits, bits, sizeof bits);
        return false;
    }

    inline bool checkOrRecordStencilRef(uint32_t front, uint32_t back) {
        if ((stateMask & kStateStencilRef) != 0u &&
            stencilFront == front && stencilBack == back) {
            return true;
        }
        stateMask |= kStateStencilRef;
        stencilFront = front;
        stencilBack = back;
        return false;
    }

    inline bool checkOrRecordDepthBias(float bias, float slope, float clamp) {
        const uint32_t bits[3] = {floatBits(bias), floatBits(slope), floatBits(clamp)};
        if ((stateMask & kStateDepthBias) != 0u &&
            std::memcmp(depthBiasBits, bits, sizeof bits) == 0) {
            return true;
        }
        stateMask |= kStateDepthBias;
        std::memcpy(depthBiasBits, bits, sizeof bits);
        return false;
    }
};

static_assert(std::is_trivially_copyable<TbMetalEncoderBindCache>::value,
              "TbMetalEncoderBindCache must remain trivially copyable for pooled encoder allocation");
static_assert(std::is_trivially_destructible<TbMetalEncoderBindCache>::value,
              "TbMetalEncoderBindCache must remain trivially destructible for pooled encoder allocation");
