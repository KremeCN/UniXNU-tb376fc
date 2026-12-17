// SPDX-License-Identifier: MIT
// Pure C++17 hot-path data structures and policies for AdrenoMetal CPU overhead
// reduction on TB376FC (SM8735P / Adreno 825):
//   1. TbMetalOwnerTable + tbMetalOwnFast: zero-alloc 512-slot inline
//      open-addressing owner set (replaces NSMutableSet + 2-way OwnMemo on
//      NBCommandBuffer; zero eviction false-misses, inline fast-probe, and
//      sparse clear for small CBs).
//   2. Resource classification & deferred keepForCommand: policy (skips no-op
//      purgeHold: on immutable pipelines/samplers and offloads synchronous Rust
//      nmb_command_buffer_keep + cb.11 mutex from Caller Thread to EncodeThread).
//   3. Busy-coalescing EncodeBatch flush policy & lazy mid-encoder threshold
//      gate (immediate zero-latency wake when EncodeThread is idle; coalesces
//      consecutive small passes up to 96 closures while EncodeThread is busy;
//      avoids cross-core inFlight loads on closures 1..47).
//   4. Compact single-color render pass descriptor predicate.
//   5. 2-slot MRU owner pinning deduplicator (TbMetalPinMru2).
//   6. 16-slot thread-local encoder pool magazine (TbMetalEncoderPoolMagazine).
//   7. Zero-lock per-CB pending EncodeBatch holder & TLS spare batch cache
//      (TbMetalPendingBatch / TbMetalBatchSpareCache).
//   8. Scheduled-handler fast-path state machine (TbMetalSchedFastState):
//      snapshots pre-commit scheduled handlers once at commit so command
//      buffers with zero scheduled handlers skip dispatch_group_create/enter/
//      leave/wait and skip nmb_command_buffer_on_scheduled(), letting the
//      runtime wake wait_until_scheduled() directly after vkQueueSubmit2.
//   9. Lock-free caller classification cache (TbMetalCallerClassifyCache)
//      eliminating per-call dladdr() in supportsFamily: hot paths.
//  10. Lock-free immutable device-answer table (TbMetalDeviceAnswerCache),
//      parameterless selector table (TbMetalFlatSelCache), and seen-format
//      filter (TbMetalSeenFormatSet) eliminating mutex/unordered_map lookups.
//  11. Single-entry texture-descriptor capability cache (TbMetalTexDescCapCache)
//      caching class selector support flags across MTLTextureDescriptor calls.
//  12. Race-safe per-CB IOSurfaceRef use-count deduplicator
//      (TbMetalSurfaceUseDedup) guaranteeing exact 1:1 increment/decrement.
//  13. Per-CB direct submit-completion signal (TbMetalDirectSubmitSignal)
//      allowing waitUntilScheduledRaw to wake right after commit without
//      pushing a redundant empty drain EncodeBatch.
//
// Compiles cleanly in both arm64e Objective-C++ and host ASan+UBSan/TSan -pedantic tests.

#ifndef TB376FC_METAL_HOT_PATH_H
#define TB376FC_METAL_HOT_PATH_H

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

// ============================================================================
// 1. Zero-Alloc Inline Open-Addressing Owner Table (NBCommandBuffer)
// ============================================================================
// Replaces the pair (2-way OwnMemo + NSMutableSet _resourceOwners) in
// NBCommandBuffer. Up to kMaxInlineLoad (384) unique resources live entirely
// inline with ~1.15 average probe length and ZERO heap allocations or ObjC
// hashing overhead. Beyond 384 unique resources in a single CB, spills safely
// into overflow_ while keeping exact set semantics (zero false-negative misses).
//
// When <= kSparseClearMax slots were touched (common for small 2-30 resource
// CBs), clear() resets only the touched indices instead of dirtying all 4 KiB.
struct TbMetalOwnerTable {
    static constexpr size_t kInlineCap = 512u;
    static constexpr size_t kInlineMask = kInlineCap - 1u;
    static constexpr size_t kMaxInlineLoad = 384u; // 75% max load factor
    static constexpr size_t kSparseClearMax = 64u;
    static constexpr uint64_t kFibMul = UINT64_C(11400714819323198485);

    const void *slots_[kInlineCap] = {};
    uint16_t touched_[kSparseClearMax] = {};
    uint32_t inlineCount_ = 0u;
    uint32_t touchedCount_ = 0u;
    std::vector<const void *> overflow_;

    static inline size_t hashPtr(const void *p) {
        const uint64_t k = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(p));
        return static_cast<size_t>(((k >> 4u) * kFibMul) >> 55u) & kInlineMask;
    }

    inline size_t size() const {
        return static_cast<size_t>(inlineCount_) + overflow_.size();
    }

    inline bool empty() const {
        return inlineCount_ == 0u && overflow_.empty();
    }

    inline bool contains(const void *p) const {
        if (!p) return false;
        size_t idx = hashPtr(p);
        for (size_t probes = 0u; probes < kInlineCap; ++probes) {
            const void *cur = slots_[idx];
            if (!cur) break;
            if (cur == p) return true;
            idx = (idx + 1u) & kInlineMask;
        }
        if (!overflow_.empty()) {
            for (const void *cur : overflow_) {
                if (cur == p) return true;
            }
        }
        return false;
    }

    // Inserts p into the set. Returns true iff p was NOT already present.
    // nullptr is ignored and returns false.
    inline bool insert(const void *p) {
        if (!p) return false;
        size_t idx = hashPtr(p);
        for (size_t probes = 0u; probes < kInlineCap; ++probes) {
            const void *cur = slots_[idx];
            if (cur == p) return false;
            if (!cur) {
                if (inlineCount_ < kMaxInlineLoad) {
                    slots_[idx] = p;
                    if (touchedCount_ < kSparseClearMax) {
                        touched_[touchedCount_++] = static_cast<uint16_t>(idx);
                    } else {
                        touchedCount_ = static_cast<uint32_t>(kSparseClearMax + 1u);
                    }
                    ++inlineCount_;
                    return true;
                }
                break;
            }
            idx = (idx + 1u) & kInlineMask;
        }
        for (const void *cur : overflow_) {
            if (cur == p) return false;
        }
        overflow_.push_back(p);
        return true;
    }

    inline void clear() {
        if (inlineCount_ != 0u) {
            if (touchedCount_ <= kSparseClearMax) {
                for (uint32_t i = 0u; i < touchedCount_; ++i) {
                    slots_[touched_[i]] = nullptr;
                }
            } else {
                std::memset(slots_, 0, sizeof(slots_));
            }
            inlineCount_ = 0u;
            touchedCount_ = 0u;
        }
        if (!overflow_.empty()) {
            overflow_.clear();
        }
    }
};

// Fast inline probe for hot encoder resource ownership checks. Probes
// table.insert(resource) inline and invokes onMiss() only on the first
// sighting in a command buffer (~10% of calls), avoiding ObjC dispatch on
// hits. Returns true iff resource was newly inserted (slow path ran).
template <typename MissFn>
static inline bool tbMetalOwnFast(
    TbMetalOwnerTable &table,
    const void *resource,
    MissFn &&onMiss) {
    if (__builtin_expect(!resource, 0)) return false;
    if (__builtin_expect(!table.insert(resource), 1)) return false;
    onMiss();
    return true;
}

// ============================================================================
// 2. Resource Classification & Deferred keepForCommand: Policy
// ============================================================================
// Matches the exact kind codes of nmb_command_buffer_keep(cmd, handle, kind).
enum TbMetalResourceKind : uint32_t {
    kTbMetalKindBuffer = 0u,
    kTbMetalKindTexture = 1u,
    kTbMetalKindSampler = 2u,
    kTbMetalKindComputePipeline = 3u,
    kTbMetalKindRenderPipeline = 4u,
    kTbMetalKindHeap = 5u,
    kTbMetalKindOther = UINT32_MAX,
};

// Only buffers, textures, and heaps backed by Rust Resource::Kept participate
// in purge holds (nmb_*_hold / nmb_*_unhold). Pipelines, samplers, depth-stencil
// states, and lifetime-immutable Resource::Fixed/Tied buffers & textures
// (IOSurface imports, wrapped no-copy buffers, heap-placed resources, views,
// buffer-backed textures, and drawable textures) are unconditionally no-ops in
// NativeMetalPurge.rs (Resource::Fixed(..) => false / no-op) for their entire
// lifetime, with zero race against concurrent setPurgeableState:.
static inline bool tbMetalNeedsPurgeHold(uint32_t kind, bool isPurgeFixed = false) {
    if (isPurgeFixed) return false;
    return kind == kTbMetalKindBuffer ||
           kind == kTbMetalKindTexture ||
           kind == kTbMetalKindHeap;
}

// Deferring nmb_command_buffer_keep onto EncodeThread removes synchronous Rust
// FFI + Cell::slot/cb.11/cb.9/cb.3 mutex locks from Caller Thread and eliminates
// cross-thread contention on cb.11 with EncoderTracking::flush().
// Safe iff async EncodeThread is active, we are on a caller thread (not already
// on EncodeThread), diag mode is off, and the resource has a known FFI kind.
static inline bool tbMetalShouldDeferKeep(
    bool encodeThreadOn,
    bool onEncodeQueue,
    bool diagOn,
    uint32_t kind) {
    return encodeThreadOn && !onEncodeQueue && !diagOn && kind <= kTbMetalKindHeap;
}

// ============================================================================
// 3. Busy-Coalescing EncodeBatch Flush Policy
// ============================================================================
// When EncodeThread is idle (inFlight == 0), flush immediately at endEncoding
// (or mid-pass at 48 closures) so Pass 0 wakes EncodeThread with minimal
// pipelining latency. While EncodeThread is already busy (inFlight > 0),
// coalesce small consecutive passes up to kTbMetalBatchBusyCoalesce (96)
// closures before flushing, keeping per-batch handoff, spare-lock, ARC pin,
// and ulock wake overhead low across high-pass compositor command buffers.
// Cross-thread encoding (!sameOwnerThread) ALWAYS flushes eagerly for low
// handoff latency; cross-thread commit handoff (Thread A creates+ends while
// busy, then hands CB to Thread B to commit or continue encoding) is ordered
// directly via per-CB TbMetalPendingBatch below so no closures are ever
// stranded in a thread-local slot.
static constexpr size_t kTbMetalBatchIdleAutoFlush = 48u;
static constexpr size_t kTbMetalBatchBusyCoalesce = 96u;

static inline bool tbMetalShouldFlushAtEndEncoding(
    bool encodeThreadOn,
    bool onEncodeQueue,
    bool sameOwnerThread,
    size_t batchCount,
    uint64_t encodeInFlight) {
    if (!encodeThreadOn || onEncodeQueue || batchCount == 0u) return false;
    if (!sameOwnerThread) return true;
    if (encodeInFlight == 0u) return true;
    return batchCount >= kTbMetalBatchBusyCoalesce;
}

static inline bool tbMetalShouldAutoFlushMidEncoder(
    size_t batchCount,
    uint64_t encodeInFlight) {
    if (encodeInFlight == 0u) return batchCount >= kTbMetalBatchIdleAutoFlush;
    return batchCount >= kTbMetalBatchBusyCoalesce;
}

// Gated mid-encoder auto-flush predicate: short-circuits without invoking
// readInFlight() for closures 1..47 (and >= 96), avoiding cross-core cache
// line reads of EncodeThread::inFlight on the hot append path.
template <typename InFlightFn>
static inline bool tbMetalShouldAutoFlushMidEncoderLazy(
    size_t batchCount,
    InFlightFn &&readInFlight) {
    if (__builtin_expect(batchCount < kTbMetalBatchIdleAutoFlush, 1)) {
        return false;
    }
    if (batchCount >= kTbMetalBatchBusyCoalesce) {
        return true;
    }
    return readInFlight() == 0u;
}

// ============================================================================
// 4. Compact Single-Color Render Pass Descriptor Predicate
// ============================================================================
// Bitmask: bits 0..7 = colors[0..7], bit 8 = depth, bit 9 = stencil.
// Over 90% of backboardd compositor passes have only color[0] active, letting
// Caller Thread pack a ~176 B compact struct into EncodeBatch instead of
// zeroing and memcpy-ing the full ~1,088 B NmbRenderPassDescriptor.
static constexpr uint16_t kTbMetalPassColor0OnlyMask = 0x0001u;

static inline bool tbMetalCanUseCompactSingleColorPass(uint16_t activeMask) {
    return activeMask == kTbMetalPassColor0OnlyMask;
}

// ============================================================================
// 5. 2-Slot MRU Owner Pinning Deduplicator (EncodeBatch::pin)
// ============================================================================
// Inside a render pass, caller threads interleave encoder closures (pinning
// NBRenderEncoder) and deferred keepForCommand: closures (pinning NBCommandBuffer).
// A 1-slot lastPinned cache ping-pongs on every new resource bind, creating
// redundant ARC objc_retain/objc_release pairs; a 2-slot MRU eliminates 100%
// of that churn while keeping exact batch retention semantics.
struct TbMetalPinMru2 {
    const void *slot0 = nullptr;
    const void *slot1 = nullptr;

    inline bool shouldPin(const void *obj) {
        if (!obj) return false;
        if (obj == slot0) return false;
        if (obj == slot1) {
            slot1 = slot0;
            slot0 = obj;
            return false;
        }
        slot1 = slot0;
        slot0 = obj;
        return true;
    }

    inline void reset() {
        slot0 = nullptr;
        slot1 = nullptr;
    }
};

// ============================================================================
// 6. 16-Slot Thread-Local Encoder Pool Magazine (m47_pool)
// ============================================================================
// Caller Thread allocates NBRenderEncoders and EncodeThread deallocates them
// after running EncodeBatch. A 1-slot TLS cache misses on ~99% of cross-thread
// cycles, hitting os_unfair_lock 200-300x/frame in Control Center. Batching
// refill/drain by kTransferBatch (8) cuts lock acquisitions 8x, and drainAll()
// guarantees zero leaks when a short-lived thread exits.
struct TbMetalEncoderPoolMagazine {
    static constexpr uint32_t kLocalCap = 16u;
    static constexpr uint32_t kTransferBatch = 8u;

    void *slots[kLocalCap] = {};
    uint32_t count = 0u;

    template <class RefillFn>
    inline void *pop(RefillFn &&refillFn) {
        if (count == 0u) {
            const uint32_t got = refillFn(slots, kTransferBatch);
            if (got == 0u) return nullptr;
            count = got;
        }
        return slots[--count];
    }

    template <class DrainFn>
    inline void push(void *block, DrainFn &&drainFn) {
        if (!block) return;
        if (count == kLocalCap) {
            const uint32_t keep = kLocalCap - kTransferBatch;
            drainFn(slots + keep, kTransferBatch);
            count = keep;
        }
        slots[count++] = block;
    }

    template <class DrainFn>
    inline void drainAll(DrainFn &&drainFn) {
        if (count != 0u) {
            drainFn(slots, count);
            count = 0u;
        }
    }
};

// ============================================================================
// 7. Zero-Lock Per-CommandBuffer Pending EncodeBatch & TLS Spare Cache
// ============================================================================
// Stores the unflushed EncodeBatch directly on NBCommandBuffer instead of a
// thread-local slot. Metal forbids concurrent encoding on the same command
// buffer, so hot-path appends read and write the per-CB pointer with ZERO
// locks and ZERO atomic RMWs.
//
// Cross-thread handoff (Thread A encodes & ends while EncodeThread is busy,
// then hands the CB to Thread B to continue encoding or commit) preserves
// exact FIFO order with zero TLS stalls: Thread B's acquire load or acq_rel
// detach() claims Thread A's pending batch directly on the CB and pushes it
// ahead of any later work or submit. Uncommitted command buffers detach and
// discard/recycle their pending batch safely on dealloc with zero leaks.
template <typename BatchT>
struct TbMetalPendingBatch {
    std::atomic<BatchT *> ptr_{nullptr};

    TbMetalPendingBatch() = default;
    TbMetalPendingBatch(const TbMetalPendingBatch &) = delete;
    TbMetalPendingBatch &operator=(const TbMetalPendingBatch &) = delete;

    // Hot-path accessor for the serialized active encoder thread.
    // Acquire load ensures visibility across an external cross-thread handoff
    // (single load-acquire on arm64, zero locks and zero RMW/CAS). Allocates
    // via acquireBatchFn() only on the first closure after init or flush and
    // publishes with release store.
    template <typename AcquireBatchFn>
    inline BatchT *ensure(AcquireBatchFn &&acquireBatchFn) {
        BatchT *b = ptr_.load(std::memory_order_acquire);
        if (__builtin_expect(b == nullptr, 0)) {
            b = acquireBatchFn();
            ptr_.store(b, std::memory_order_release);
        }
        return b;
    }

    inline BatchT *peek() const noexcept {
        return ptr_.load(std::memory_order_acquire);
    }

    // Atomically detaches and returns the pending batch (or nullptr if none).
    // Used on mid-encoder auto-flush, endEncoding flush, commit, enqueue, and
    // uncommitted command-buffer disown/dealloc.
    inline BatchT *detach() noexcept {
        return ptr_.exchange(nullptr, std::memory_order_acq_rel);
    }

    // Detaches any unflushed batch and hands it to discardAndRecycleFn.
    // Returns true iff a pending batch was detached.
    template <typename DiscardAndRecycleFn>
    inline bool detachAndDiscard(DiscardAndRecycleFn &&discardAndRecycleFn) {
        BatchT *b = detach();
        if (!b) return false;
        discardAndRecycleFn(b);
        return true;
    }
};

// Small thread-local spare EncodeBatch cache to amortize EncodeThread::spareLock
// across consecutive batches/command buffers while draining 100% cleanly on
// thread exit.
template <typename BatchT, uint32_t kLocalCap = 4u, uint32_t kRefillBatch = 2u>
struct TbMetalBatchSpareCache {
    static_assert(kLocalCap >= 1u, "kLocalCap must be >= 1");
    static_assert(kRefillBatch + 1u <= kLocalCap, "kRefillBatch + 1 must fit in kLocalCap");

    BatchT *slots[kLocalCap] = {};
    uint32_t count = 0u;

    template <typename RefillFn, typename AllocFn>
    inline BatchT *acquire(RefillFn &&refillFn, AllocFn &&allocFn) {
        if (count > 0u) {
            return slots[--count];
        }
        const uint32_t got = refillFn(slots, kRefillBatch + 1u);
        if (got > 0u) {
            count = got - 1u;
            return slots[count];
        }
        return allocFn();
    }

    template <typename DrainFn>
    inline void recycle(BatchT *b, DrainFn &&drainFn) {
        if (!b) return;
        if (count < kLocalCap) {
            slots[count++] = b;
            return;
        }
        drainFn(&b, 1u);
    }

    template <typename DrainFn>
    inline void drainAll(DrainFn &&drainFn) {
        if (count != 0u) {
            drainFn(slots, count);
            count = 0u;
        }
    }
};

// ============================================================================
// 8. Scheduled-Handler Fast-Path State Machine (NBCommandBuffer)
// ============================================================================
// Over 99% of compositor command buffers register zero scheduled handlers
// before commit. Unconditionally registering nmb_command_buffer_on_scheduled()
// forces the runtime's CbInner::scheduled(now, handlers=true) to leave
// scheduled_done=false, causing a spurious condvar wake/re-sleep in
// wait_until_scheduled(), a C/ObjC callback round-trip into -didSchedule
// (gCommitLock + _callbackLock + empty NSArray copy + dispatch_group_leave),
// and a second condvar broadcast before waitUntilScheduledRaw returns.
//
// Snapshotting hasScheduledHandlers once under _callbackLock at -commit
// (immutable post-commit per Metal spec) lets empty-handler command buffers
// skip _schedulingHandlers group creation/enter/leave/wait and skip
// nmb_command_buffer_on_scheduled(), while still running encodeDrain() +
// nmb_command_buffer_wait_scheduled() to strictly enforce KMD RB0 submission
// before returning. Any pre-commit addScheduledHandler: takes the exact
// existing callback + dispatch_group path, and defensive post-commit calls
// never drop handlers or underflow the dispatch group.
struct TbMetalSchedFastState {
    std::atomic<bool> hasScheduledCallback{false};
    bool committed = false;

    // Called once in -commit while holding _callbackLock.
    // Caller must create and enter _schedulingHandlers (when hasPreCommitHandlers
    // is true) BEFORE calling this method so the release store publishes the
    // initialized, entered group to all lock-free acquire readers.
    inline bool snapshotAtCommitLocked(bool hasPreCommitHandlers) noexcept {
        committed = true;
        hasScheduledCallback.store(hasPreCommitHandlers, std::memory_order_release);
        return hasPreCommitHandlers;
    }

    // Lock-free reader safe after -commit (used in -submit, -waitUntilScheduled*,
    // and -addScheduledHandler: fast check).
    inline bool needsCallbackAndGroup() const noexcept {
        return hasScheduledCallback.load(std::memory_order_acquire);
    }

    // Called in -finish while holding _callbackLock when transitioning
    // _schedulingDelivered from false -> true. Returns true iff -commit entered
    // _schedulingHandlers and therefore -finish must call dispatch_group_leave()
    // exactly once (preventing dispatch_group underflow on fast-path CBs).
    inline bool shouldLeaveGroupOnFinishLocked() const noexcept {
        return hasScheduledCallback.load(std::memory_order_relaxed);
    }

    // Called in -addScheduledHandler: while holding _callbackLock.
    // Returns true iff the handler should dispatch asynchronously immediately:
    //   - scheduling was already delivered (-didSchedule or -finish ran), OR
    //   - defensive post-commit call on a fast-path CB whose runtime status
    //     has already reached Scheduled/Completed/Error.
    // Otherwise the handler is queued into _scheduledHandlers (which -didSchedule
    // runs for callback-path CBs, or -finish drains before completed handlers for
    // defensive pre-schedule post-commit calls).
    inline bool shouldDispatchLateHandlerLocked(
        bool schedulingDelivered,
        bool runtimeAlreadyScheduled) const noexcept {
        if (schedulingDelivered) return true;
        return committed &&
               !hasScheduledCallback.load(std::memory_order_relaxed) &&
               runtimeAlreadyScheduled;
    }
};

// ============================================================================
// 9. Lock-Free Caller Address Classification Cache (familyForCaller)
// ============================================================================
// Eliminates per-call dladdr() under dyld locks when supportsFamily: checks
// whether the caller belongs to RenderBox.framework. Combines a 1-range
// [textStart, textEnd) check (populated once RenderBox is observed) with a
// 64-slot lock-free direct-mapped atomic cache of recent return addresses.
struct TbMetalCallerClassifyCache {
    static constexpr size_t kSlots = 64u;
    static constexpr size_t kMask = kSlots - 1u;
    static constexpr uint64_t kTagShift = 62u;
    static constexpr uint64_t kAddrMask = (UINT64_C(1) << kTagShift) - UINT64_C(1);
    static constexpr uint64_t kTagEmpty = 0u;
    static constexpr uint64_t kTagOther = 1u;
    static constexpr uint64_t kTagMatch = 2u;
    static constexpr uint64_t kFibMul = UINT64_C(11400714819323198485);

    std::atomic<uint8_t> rangeState_{0u}; // 0=empty, 1=publishing, 2=ready
    uintptr_t rangeStart_ = 0u;
    uintptr_t rangeEnd_ = 0u;
    std::atomic<uint64_t> slots_[kSlots];

    TbMetalCallerClassifyCache() {
        for (size_t i = 0u; i < kSlots; ++i) {
            slots_[i].store(0ull, std::memory_order_relaxed);
        }
    }

    static inline size_t slotIndex(uintptr_t addr) noexcept {
        const uint64_t k = static_cast<uint64_t>(addr);
        return static_cast<size_t>(((k >> 2u) * kFibMul) >> 58u) & kMask;
    }

    // Publishes an immutable [start, end) text range once (first valid writer wins).
    inline bool publishRange(uintptr_t start, uintptr_t end) noexcept {
        if (start == 0u || end <= start) return false;
        uint8_t expected = 0u;
        if (!rangeState_.compare_exchange_strong(
                expected, 1u, std::memory_order_acq_rel, std::memory_order_acquire)) {
            return false;
        }
        rangeStart_ = start;
        rangeEnd_ = end;
        rangeState_.store(2u, std::memory_order_release);
        return true;
    }

    // Fast lock-free lookup. Returns:
    //   +1 = hit (matches target framework)
    //    0 = hit (known non-matching caller)
    //   -1 = miss (caller should run slow dladdr fallback and record)
    inline int lookup(uintptr_t addr) const noexcept {
        if (addr == 0u) return 0;
        if (rangeState_.load(std::memory_order_acquire) == 2u) {
            if (addr >= rangeStart_ && addr < rangeEnd_) return 1;
        }
        const uint64_t a64 = static_cast<uint64_t>(addr);
        if ((a64 & ~kAddrMask) != 0ull) return -1;
        const uint64_t entry = slots_[slotIndex(addr)].load(std::memory_order_relaxed);
        const uint64_t tag = entry >> kTagShift;
        if (tag != kTagEmpty && (entry & kAddrMask) == a64) {
            return (tag == kTagMatch) ? 1 : 0;
        }
        return -1;
    }

    inline void record(uintptr_t addr, bool isMatch) noexcept {
        const uint64_t a64 = static_cast<uint64_t>(addr);
        if (a64 == 0ull || (a64 & ~kAddrMask) != 0ull) return;
        const uint64_t packed = ((isMatch ? kTagMatch : kTagOther) << kTagShift) | a64;
        slots_[slotIndex(addr)].store(packed, std::memory_order_relaxed);
    }

    template <typename SlowResolveFn>
    inline bool classify(uintptr_t addr, SlowResolveFn &&slowResolve) noexcept {
        const int hit = lookup(addr);
        if (__builtin_expect(hit >= 0, 1)) return hit != 0;
        uintptr_t foundStart = 0u, foundEnd = 0u;
        const bool isMatch = slowResolve(addr, &foundStart, &foundEnd);
        if (isMatch && foundStart != 0u && foundEnd > foundStart) {
            (void)publishRange(foundStart, foundEnd);
        }
        record(addr, isMatch);
        return isMatch;
    }
};

// ============================================================================
// 10. Lock-Free Device Query & Seen-Format Caches
// ============================================================================
// Lock-free open-addressed immutable (selector, arg) -> value cache for
// parameterized MTLDevice queries (askAnswer). Readers use acquire loads with
// zero locks; misses serialize through the caller's existing slow-path mutex
// so at most one writer ever mutates slots and published entries are immutable.
template <size_t kCap = 256u>
struct TbMetalDeviceAnswerCache {
    static_assert((kCap & (kCap - 1u)) == 0u, "kCap must be power of 2");
    static constexpr size_t kMask = kCap - 1u;
    static constexpr size_t kMaxLoad = (kCap * 3u) / 4u;
    static constexpr uint64_t kFibMul = UINT64_C(11400714819323198485);

    struct Slot {
        std::atomic<uint8_t> state{0u}; // 0=empty, 2=ready
        uintptr_t selKey = 0u;
        uint64_t argKey = 0u;
        uint64_t value = 0u;
    };

    Slot slots_[kCap];
    size_t count_ = 0u;

    static inline size_t hashPair(uintptr_t selKey, uint64_t argKey) noexcept {
        uint64_t x = static_cast<uint64_t>(selKey) ^ (argKey * UINT64_C(0x9E3779B97F4A7C15));
        x ^= x >> 33u;
        x *= kFibMul;
        return static_cast<size_t>(x >> 48u) & kMask;
    }

    inline bool lookup(uintptr_t selKey, uint64_t argKey, uint64_t *outValue) const noexcept {
        size_t idx = hashPair(selKey, argKey);
        for (size_t probes = 0u; probes < kCap; ++probes) {
            const uint8_t st = slots_[idx].state.load(std::memory_order_acquire);
            if (st == 0u) return false;
            if (st == 2u && slots_[idx].selKey == selKey && slots_[idx].argKey == argKey) {
                if (outValue) *outValue = slots_[idx].value;
                return true;
            }
            idx = (idx + 1u) & kMask;
        }
        return false;
    }

    // Must be invoked while holding the caller's single slow-path writer mutex.
    // Returns true if stored (or already present); false if table is at kMaxLoad.
    inline bool insertLocked(uintptr_t selKey, uint64_t argKey, uint64_t value) noexcept {
        size_t idx = hashPair(selKey, argKey);
        for (size_t probes = 0u; probes < kCap; ++probes) {
            const uint8_t st = slots_[idx].state.load(std::memory_order_relaxed);
            if (st == 2u) {
                if (slots_[idx].selKey == selKey && slots_[idx].argKey == argKey) {
                    return true;
                }
            } else if (st == 0u) {
                if (count_ >= kMaxLoad) return false;
                slots_[idx].selKey = selKey;
                slots_[idx].argKey = argKey;
                slots_[idx].value = value;
                slots_[idx].state.store(2u, std::memory_order_release);
                ++count_;
                return true;
            }
            idx = (idx + 1u) & kMask;
        }
        return false;
    }
};

// Open-addressed read-only selector -> uint64_t table populated once during
// installAnswers() so parameterless device getters avoid std::unordered_map
// bucket chasing on hot calls.
template <size_t kCap = 256u>
struct TbMetalFlatSelCache {
    static_assert((kCap & (kCap - 1u)) == 0u, "kCap must be power of 2");
    static constexpr size_t kMask = kCap - 1u;
    static constexpr size_t kMaxLoad = (kCap * 3u) / 4u;
    static constexpr uint64_t kFibMul = UINT64_C(11400714819323198485);

    struct Slot {
        uintptr_t selKey = 0u;
        uint64_t value = 0u;
        bool occupied = false;
    };

    Slot slots_[kCap]{};
    size_t count_ = 0u;

    static inline size_t hashSel(uintptr_t selKey) noexcept {
        const uint64_t k = static_cast<uint64_t>(selKey);
        return static_cast<size_t>(((k >> 3u) * kFibMul) >> 48u) & kMask;
    }

    inline bool insertInit(uintptr_t selKey, uint64_t value) noexcept {
        size_t idx = hashSel(selKey);
        for (size_t probes = 0u; probes < kCap; ++probes) {
            if (!slots_[idx].occupied) {
                if (count_ >= kMaxLoad) return false;
                slots_[idx].selKey = selKey;
                slots_[idx].value = value;
                slots_[idx].occupied = true;
                ++count_;
                return true;
            }
            if (slots_[idx].selKey == selKey) {
                slots_[idx].value = value;
                return true;
            }
            idx = (idx + 1u) & kMask;
        }
        return false;
    }

    inline bool lookup(uintptr_t selKey, uint64_t *outValue) const noexcept {
        size_t idx = hashSel(selKey);
        for (size_t probes = 0u; probes < kCap; ++probes) {
            if (!slots_[idx].occupied) return false;
            if (slots_[idx].selKey == selKey) {
                if (outValue) *outValue = slots_[idx].value;
                return true;
            }
            idx = (idx + 1u) & kMask;
        }
        return false;
    }
};

// Lock-free seen-format filter for noteFormat(): after up to kMaxFormats (8)
// distinct pixel formats are recorded, successful texture creations skip
// acquiring gProblemLock completely (1 acquire load).
template <size_t kMaxFormats = 8u>
struct TbMetalSeenFormatSet {
    std::atomic<uint32_t> count_{0u};
    std::atomic<uint32_t> formats_[kMaxFormats];

    TbMetalSeenFormatSet() {
        for (size_t i = 0u; i < kMaxFormats; ++i) {
            formats_[i].store(0u, std::memory_order_relaxed);
        }
    }

    inline bool fastAlreadyTracked(uint32_t format) const noexcept {
        const uint32_t n = count_.load(std::memory_order_acquire);
        if (__builtin_expect(n >= static_cast<uint32_t>(kMaxFormats), 1)) {
            return true;
        }
        for (uint32_t i = 0u; i < n; ++i) {
            if (formats_[i].load(std::memory_order_relaxed) == format) {
                return true;
            }
        }
        return false;
    }

    // Must be invoked under caller's writer lock (e.g., gProblemLock).
    inline bool insertLocked(uint32_t format) noexcept {
        const uint32_t n = count_.load(std::memory_order_relaxed);
        for (uint32_t i = 0u; i < n && i < static_cast<uint32_t>(kMaxFormats); ++i) {
            if (formats_[i].load(std::memory_order_relaxed) == format) {
                return false;
            }
        }
        if (n >= static_cast<uint32_t>(kMaxFormats)) return false;
        formats_[n].store(format, std::memory_order_relaxed);
        count_.store(n + 1u, std::memory_order_release);
        return true;
    }
};

// ============================================================================
// 11. Single-Entry Texture-Descriptor Class Capability Cache
// ============================================================================
// Caches respondsToSelector: capability bits for the hot MTLTextureDescriptor
// concrete runtime class so textureRotation/textureFlag avoid sel_registerName
// and respondsToSelector: on every texture allocation.
struct TbMetalTexDescCapCache {
    static constexpr uint8_t kCapRotation        = 1u << 0;
    static constexpr uint8_t kCapFramebufferOnly = 1u << 1;
    static constexpr uint8_t kCapIsDrawable      = 1u << 2;

    std::atomic<uint8_t> state_{0u}; // 0=empty, 1=publishing, 2=ready
    uintptr_t clsKey_ = 0u;
    uint8_t flags_ = 0u;

    inline bool lookup(uintptr_t clsKey, uint8_t *outFlags) const noexcept {
        if (clsKey != 0u &&
            state_.load(std::memory_order_acquire) == 2u &&
            clsKey_ == clsKey) {
            if (outFlags) *outFlags = flags_;
            return true;
        }
        return false;
    }

    inline void publishOnce(uintptr_t clsKey, uint8_t flags) noexcept {
        if (clsKey == 0u) return;
        uint8_t expected = 0u;
        if (!state_.compare_exchange_strong(
                expected, 1u, std::memory_order_acq_rel, std::memory_order_acquire)) {
            return;
        }
        clsKey_ = clsKey;
        flags_ = flags;
        state_.store(2u, std::memory_order_release);
    }
};

// ============================================================================
// 12. Race-Safe Per-CB IOSurfaceRef Use-Count Deduplicator
// ============================================================================
// Tracks distinct IOSurfaceRef pointers whose use count was incremented for a
// command buffer, avoiding redundant IOSurfaceIncrementUseCount Mach traps when
// multiple NBTexture views/planes share the same IOSurfaceRef in one CB while
// guaranteeing exact 1:1 IOSurfaceDecrementUseCount on disown or rollback.
template <typename HandleT>
struct TbMetalSurfaceUseDedup {
    std::vector<HandleT> handles;
    bool disowned = false;

    inline bool containsLocked(HandleT h) const noexcept {
        for (const HandleT &existing : handles) {
            if (existing == h) return true;
        }
        return false;
    }

    // Phase 1 (under lock, before calling IOSurfaceIncrementUseCount):
    // Returns true iff caller should proceed to increment use count.
    inline bool shouldAcquireLocked(HandleT h) const noexcept {
        if (!h || disowned) return false;
        return !containsLocked(h);
    }

    // Phase 2 (under lock, after caller incremented use count & retained):
    // Returns true iff ownership was recorded (disown will decrement/release).
    // Returns false iff disowned concurrently or inserted concurrently (caller
    // MUST immediately decrement/release to preserve exact 1:1 balance).
    inline bool commitAcquiredLocked(HandleT h) {
        if (!h || disowned || containsLocked(h)) {
            return false;
        }
        handles.push_back(h);
        return true;
    }

    // Called in disown under lock: marks disowned and swaps out all handles
    // for caller to decrement/release outside the lock.
    inline void drainOnDisownLocked(std::vector<HandleT> &out) noexcept {
        disowned = true;
        out.swap(handles);
    }
};

// ============================================================================
// 13. Direct Per-CB Submit-Completion Signal (waitUntilScheduledRaw fast wake)
// ============================================================================
// Published with seq_cst immediately after nmb_command_buffer_commit() returns
// (or on local refusal / wallpaper park) on EncodeThread, BEFORE PerfTrace
// 0x7104 flushing, fireEarly, or batch recycling. Lets waitUntilScheduled*
// wait directly on the CB without allocating/pushing a second empty drain
// EncodeBatch onto HandoffQueue.
struct TbMetalDirectSubmitSignal {
    std::atomic<bool> done{false};

    inline void reset() noexcept {
        done.store(false, std::memory_order_relaxed);
    }

    inline void markDone() noexcept {
        done.store(true, std::memory_order_seq_cst);
    }

    inline bool isDoneFast() const noexcept {
        return done.load(std::memory_order_acquire);
    }

    inline bool isDoneSeqCst() const noexcept {
        return done.load(std::memory_order_seq_cst);
    }
};

// ============================================================================
// 14. Per-CommandBuffer Batched Deferred Keep Buffer
// ============================================================================
// Coalesces up to kCap (16) deferred nmb_command_buffer_keep(cb, handle, kind)
// calls into a single EncodeBatch closure, cutting indirect closure dispatch
// and EncodeBatch header overhead on both Caller Thread and EncodeThread while
// strictly preserving FIFO ordering before enqueue() / commit() and leaking
// nothing on uncommitted CB dealloc.
struct TbMetalDeferredKeepEntry {
    void *rustHandle;
    uint32_t kind;
};

template <size_t kCap = 16u>
struct TbMetalDeferredKeepBatch {
    static_assert(kCap > 0u, "kCap must be positive");
    TbMetalDeferredKeepEntry entries[kCap]{};
    uint32_t count = 0u;

    inline bool empty() const noexcept { return count == 0u; }
    inline uint32_t size() const noexcept { return count; }

    // Appends one deferred keep entry. Returns true iff the buffer reached kCap
    // and the caller should immediately flush it as one batched closure.
    inline bool push(void *rustHandle, uint32_t kind) noexcept {
        if (!rustHandle || count >= kCap) return count >= kCap;
        entries[count++] = {rustHandle, kind};
        return count >= kCap;
    }

    template <typename FlushFn>
    inline void flush(FlushFn &&flushFn) {
        if (count == 0u) return;
        const uint32_t n = count;
        count = 0u;
        flushFn(entries, n);
    }

    inline void clear() noexcept {
        count = 0u;
    }
};

// ============================================================================
// 15. Inline-First Unique Pointer List for Per-CB Surface Tracking
// ============================================================================
// Replaces per-CB NSMutableSet allocations for _surfaces and _writtenSurfaces
// with a zero-heap-alloc inline array (spilling to std::vector only beyond
// kInlineCap entries). Deduplicates exact pointer identity even when a fast
// 2-way OwnMemo front-end cache suffers a conflict eviction.
// Lifetime invariant: every pointer pushed into this list MUST already be
// strongly retained by the owning command buffer (e.g. via _ownedRefs), and
// clear() MUST run before _ownedRefs is cleared in disown/dealloc.
template <typename PtrT, size_t kInlineCap = 16u>
struct TbMetalSurfaceList {
    static_assert(kInlineCap > 0u, "kInlineCap must be positive");
    PtrT inlineItems[kInlineCap]{};
    uint32_t inlineCount = 0u;
    std::vector<PtrT> overflow;

    inline size_t size() const noexcept {
        return static_cast<size_t>(inlineCount) + overflow.size();
    }

    inline bool empty() const noexcept {
        return inlineCount == 0u && overflow.empty();
    }

    inline bool contains(PtrT ptr) const noexcept {
        for (uint32_t i = 0u; i < inlineCount; ++i) {
            if (inlineItems[i] == ptr) return true;
        }
        for (const PtrT &p : overflow) {
            if (p == ptr) return true;
        }
        return false;
    }

    // Inserts ptr if not already present. Returns true iff newly inserted.
    inline bool pushUnique(PtrT ptr) {
        if (!ptr || contains(ptr)) return false;
        if (inlineCount < kInlineCap) {
            inlineItems[inlineCount++] = ptr;
        } else {
            overflow.push_back(ptr);
        }
        return true;
    }

    inline PtrT at(size_t idx) const noexcept {
        if (idx < inlineCount) return inlineItems[idx];
        return overflow[idx - inlineCount];
    }

    template <typename Fn>
    inline void forEach(Fn &&fn) const {
        for (uint32_t i = 0u; i < inlineCount; ++i) {
            fn(inlineItems[i]);
        }
        for (const PtrT &p : overflow) {
            fn(p);
        }
    }

    inline void clear() noexcept {
        inlineCount = 0u;
        overflow.clear();
    }
};

#endif // TB376FC_METAL_HOT_PATH_H
