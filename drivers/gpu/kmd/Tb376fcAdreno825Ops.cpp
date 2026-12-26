// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB376FC Adreno 825 (Gen8.6.0) KMD Ops v8:
// - 512 BOs up to 256 MiB (supports 29.27 MiB 3504x2190 High-DRAM Scanout BoImport & RGBA16F)
// - Upgraded CCU_CLEAN_COLOR/DEPTH + CCU_RESOLVE_CLEAN + CACHE_FLUSH7 RB0 Epilogue
// - Multi-client BO ownership tracking + GMEM [0x04000000, 0x04400000) collision guard
#include "Tb376fcAdreno825Internal.h"
#include <string.h>

extern "C" vm_offset_t phystokv(uint64_t pa);
extern "C" boolean_t pmap_valid_address(uint64_t physical);
extern "C" unsigned int pmap_cache_attributes(ppnum_t pn);
#include <kern/clock.h>


extern "C" {
extern int cpu_number(void);

__attribute__((weak)) uint32_t tb376fcPerfTraceEnabled(void) {
    return 0u;
}
__attribute__((weak)) uint32_t tb376fcPerfTraceKmdStatus(void) {
    return (tb376fcPerfTraceEnabled() == 1u) ? 1u : 0u;
}

__attribute__((weak)) void tb376fcPerfTraceRecord(
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux) {
    (void)type;
    (void)pid;
    (void)cpuFlags;
    (void)arg0;
    (void)arg1;
    (void)aux;
}
}  // extern "C"

struct A825SchedRuntime {
    IOLock *lock;
    volatile uint32_t activeWork;
    volatile uint32_t pendingSnapshot;
    uint32_t slotWaiters;
    uint32_t clientPrioFg[kV8MaxClients + 1u];
    uint32_t clientPrioBg[kV8MaxClients + 1u];
    uint8_t  clientPrioSet[kV8MaxClients + 1u];
    Tb376fcA825Scheduler sched;
};

static constexpr uint16_t kA825StampFlagComp    = (1u << 0);
static constexpr uint16_t kA825StampFlagRetired = (1u << 1);

namespace {

static bool isForbiddenPhys36V8(uint64_t phys, uint64_t bytes) {
    if (bytes == 0ull || bytes - 1ull > UINT64_MAX - phys) return true;
    if (phys + bytes > kA825Phys36Limit) return true;
    return tb376fcIoGpuIsForbiddenPhysRange(phys, bytes);
}

static void fillCapsLocked(Tb376fcIoGpuKmdCaps *out) {
    tb376fcA825ZeroBytes(out, sizeof(*out));
    out->chipId = TB376FC_A825_CHIP_ID;
    out->speedBin = static_cast<uint16_t>(gA825.speedBin);
    out->oppCount = 11u;
    out->iovaWidthBits = 48u;
    out->smmuBankMask = (1u << 0) | (1u << 5);
    out->gmuFwVersion = (static_cast<uint64_t>(gA825.gmuVer0) << 32) | gA825.gmuVer2;
    out->roHardwareVerified = gA825.started;
    out->cpRingReady = gA825.started && gA825.gxOn && gA825.cb0Ok;
}

static int findBoIdxLocked(uint64_t handle) {
    if (handle == 0ull) return -1;
    const uint32_t rawSlot = static_cast<uint32_t>(handle & 0x3fffull);  // Compact low-32 slotIdx+1 (1..kV8MaxBos)
    if (rawSlot == 0u || rawSlot > kV8MaxBos) return -1;
    const uint32_t i = rawSlot - 1u;
    if (!gA825.bos[i].inUse || gA825.bos[i].handle != handle) return -1;
    return static_cast<int>(i);
}

static int allocBoSlotRoundRobinLocked(void) {
    const uint32_t start = gA825.boSlotCursor % kV8MaxBos;
    for (uint32_t n = 0u; n < kV8MaxBos; ++n) {
        const uint32_t i = (start + n) % kV8MaxBos;
        if (!gA825.bos[i].inUse) {
            gA825.boSlotCursor = (i + 1u) % kV8MaxBos;
            return static_cast<int>(i);
        }
    }
    return -1;
}

static inline uint64_t makeCompactBoHandleLocked(uint32_t slotIdx) {
    uint64_t gen = gA825.nextHandle++;
    if (gen < 16ull || gen >= UINT64_C(0xffffffff)) {
        gen = 16ull;
        gA825.nextHandle = 17ull;
    }
    return (gen << 32) | static_cast<uint64_t>(slotIdx + 1u);
}

static int findBoIdxForClientLocked(uint64_t handle, uint32_t ownerClientId) {
    const int ix = findBoIdxLocked(handle);
    if (ix < 0 || gA825.bos[ix].ownerClientId != ownerClientId) return -1;
    return ix;
}

static inline uint32_t readFenceFastUnlocked(void) {
    a825DcacheCleanInv(gA825.gfxBuf.virt + 0x40100u, 0x40u);
    const uint32_t f = gA825.scratch[0x40];
    uint32_t cur = __atomic_load_n(&gA825.observedFence, __ATOMIC_RELAXED);
    if (tb376fcA825FenceIsNewer(f, cur)) {
        __atomic_store_n(&gA825.observedFence, f, __ATOMIC_RELAXED);
        return f;
    }
    return cur;
}

static uint32_t readObservedFenceLocked(void) {
    if (!gA825.started || !gA825.gfxBuf.virt || !gA825.scratch) {
        return __atomic_load_n(&gA825.observedFence, __ATOMIC_RELAXED);
    }
    return readFenceFastUnlocked();
}

static bool validateDescPhys36(IOMemoryDescriptor *desc, uint64_t bytes, uint32_t *outSpans) {
    uint64_t off = 0ull;
    uint32_t spans = 0u;
    while (off < bytes) {
        IOByteCount segLen = 0u;
        const addr64_t pa = desc->getPhysicalSegment(static_cast<IOByteCount>(off), &segLen, kIOMemoryMapperNone);
        if (!pa || segLen == 0u) return false;
        uint64_t take = static_cast<uint64_t>(segLen);
        if (off + take > bytes) take = bytes - off;
        if ((pa & 4095ull) != 0ull || (take & 4095ull) != 0ull || isForbiddenPhys36V8(static_cast<uint64_t>(pa), take)) return false;
        off += take;
        spans++;
    }
    if (outSpans) *outSpans = spans;
    return spans > 0u;
}

// Range cache maintenance on physical DRAM pages through the kernel direct map (phystokv).
// - invalidate=false: clean-only `dc cvac` to PoC (pushes Cortex-X4/A720 L1/L2/L3 dirty lines
//   to PoC/LLCC so Adreno 825 TPL1/UCHE sees 100% of CPU writes WITHOUT evicting read-hot lines).
// - invalidate=true:  clean+invalidate `dc civac` (for pageable-wc zero-fill purge, RW BoImport,
//   DPU scanout downgrade, and GPU->CPU readback invalidation).
static uint64_t a825MaintPhysDescRange(
    IOMemoryDescriptor *desc,
    uint64_t startOff,
    uint64_t bytes,
    bool skipNonCacheable,
    bool invalidate) {
    if (!desc || bytes == 0ull) return 0ull;
    const uint64_t dLen = static_cast<uint64_t>(desc->getLength());
    if (startOff >= dLen) return 0ull;
    if (bytes > dLen - startOff) bytes = dLen - startOff;
    uint64_t off = startOff;
    const uint64_t endOff = startOff + bytes;
    uint64_t touchedBytes = 0ull;
    uint32_t batch = 0u;
    __asm__ volatile("dsb ish" ::: "memory");
    while (off < endOff) {
        IOByteCount segLen = 0u;
        const addr64_t pa = desc->getPhysicalSegment(static_cast<IOByteCount>(off), &segLen, kIOMemoryMapperNone);
        if (!pa || segLen == 0u) break;
        uint64_t take = static_cast<uint64_t>(segLen);
        if (take > endOff - off) take = endOff - off;
        uint64_t pOff = 0ull;
        while (pOff < take) {
            const uint64_t curPa = static_cast<uint64_t>(pa) + pOff;
            const uint64_t pagePa = curPa & ~UINT64_C(4095);
            const uint64_t inPageOff = curPa & UINT64_C(4095);
            uint64_t chunk = 4096ull - inPageOff;
            if (chunk > take - pOff) chunk = take - pOff;
            if (pmap_valid_address(pagePa)) {
                if (!skipNonCacheable || (pmap_cache_attributes(static_cast<ppnum_t>(pagePa >> 12)) & 0x4u) == 0u) {
                    const vm_offset_t alias = phystokv(pagePa);
                    if (alias) {
                        uintptr_t p = static_cast<uintptr_t>(alias + inPageOff) & ~static_cast<uintptr_t>(63u);
                        const uintptr_t end = static_cast<uintptr_t>(alias + inPageOff + chunk);
                        if (invalidate) {
                            for (; p < end; p += 64u) {
                                __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
                            }
                        } else {
                            for (; p < end; p += 64u) {
                                __asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
                            }
                        }
                        touchedBytes += chunk;
                        if (++batch >= 64u) {
                            __asm__ volatile("dsb sy" ::: "memory");
                            batch = 0u;
                        }
                    }
                }
            }
            pOff += chunk;
        }
        off += take;
    }
    __asm__ volatile("dsb sy" ::: "memory");
    return touchedBytes;
}

// Hotfix-R6: Clean & invalidate physical DRAM pages through the kernel direct map (phystokv).
// Required after d->prepare() on pageable kIOMapWriteCombineCache BOs because XNU's
// vm_object_iopl_request() calls vm_page_zero_fill() -> bzero_phys() (dc zva via cacheable
// phystokv under __ARM_COHERENT_IO__) AFTER vm_page_insert_internal() sets VM_WIMG_WCOMB!
// Without this pass, dirty zero lines in CPU D-cache evict over Turnip's WC writes.
static void a825CleanInvPhysDesc(IOMemoryDescriptor *desc, uint64_t bytes, bool skipNonCacheable) {
    (void)a825MaintPhysDescRange(desc, 0ull, bytes, skipNonCacheable, true);
}

// Hotfix-true when any page is ordinary cacheable DRAM (not device/scanout, not WC/NC).
static bool a825DescHasCacheableDram(IOMemoryDescriptor *desc, uint64_t bytes) {
    uint64_t off = 0ull;
    while (off < bytes) {
        IOByteCount segLen = 0u;
        const addr64_t pa = desc->getPhysicalSegment(static_cast<IOByteCount>(off), &segLen, kIOMemoryMapperNone);
        if (!pa || segLen == 0u) break;
        uint64_t take = static_cast<uint64_t>(segLen);
        if (off + take > bytes) take = bytes - off;
        for (uint64_t pOff = 0ull; pOff < take; pOff += 4096ull) {
            const uint64_t ppa = static_cast<uint64_t>(pa) + pOff;
            if (pmap_valid_address(ppa) && (pmap_cache_attributes(static_cast<ppnum_t>(ppa >> 12)) & 0x4u) == 0u) return true;
        }
        off += take;
    }
    return false;
}

static void a825NoteClean(uint64_t bytes, uint64_t t0) {
    uint64_t ns = 0ull;
    absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
    __atomic_fetch_add(&gA825.perfCleanNs, ns, __ATOMIC_RELAXED);
    __atomic_fetch_add(&gA825.perfCleanBytes, bytes, __ATOMIC_RELAXED);
}

// publish (acquire=false): clean every mapped cacheable import of the client before a submit.
// acquire (acquire=true): clean+invalidate GPU-written cacheable imports whose fence retired.
// Descriptors are retained under gA825.lock and maintained outside it (max 32 per pass).
static void a825CacheListRemoveLocked(uint32_t ix) {
    if (!gA825.bos[ix].cacheableDram || gA825.cacheCount == 0u) return;
    const uint32_t pos = gA825.bos[ix].cachePos;
    if (pos >= gA825.cacheCount || gA825.cacheIdx[pos] != ix) return;
    const uint32_t last = --gA825.cacheCount;
    if (pos != last) {
        const uint16_t mv = gA825.cacheIdx[last];
        gA825.cacheIdx[pos] = mv;
        gA825.bos[mv].cachePos = static_cast<uint16_t>(pos);
    }
}

static void a825ImpListAddLocked(uint32_t ix) {
    if (!gA825.impIdx || gA825.impCount >= kV8MaxBos) return;
    gA825.bos[ix].impPos = static_cast<uint16_t>(gA825.impCount);
    gA825.impIdx[gA825.impCount++] = static_cast<uint16_t>(ix);
}

static void a825ImpListRemoveLocked(uint32_t ix) {
    if (!gA825.impIdx || !gA825.bos[ix].isImport || gA825.impCount == 0u) return;
    const uint32_t pos = gA825.bos[ix].impPos;
    if (pos >= gA825.impCount || gA825.impIdx[pos] != ix) return;
    const uint32_t last = --gA825.impCount;
    if (pos != last) {
        const uint16_t mv = gA825.impIdx[last];
        gA825.impIdx[pos] = mv;
        gA825.bos[mv].impPos = static_cast<uint16_t>(pos);
    }
}

static void a825MappedListAddLocked(uint32_t ix, uint64_t lo, uint64_t bytes, uint32_t cid) {
    if (!gA825.mappedRanges || gA825.mappedCount >= kV8MaxBos || gA825.bos[ix].mappedActive) return;
    const uint32_t pos = gA825.mappedCount++;
    gA825.mappedRanges[pos] = { lo, lo + bytes, static_cast<uint16_t>(ix), 0u, cid };
    gA825.bos[ix].mappedPos = static_cast<uint16_t>(pos);
    gA825.bos[ix].mappedActive = 1u;
}

static void a825MappedListRemoveLocked(uint32_t ix) {
    if (!gA825.mappedRanges || !gA825.bos[ix].mappedActive || gA825.mappedCount == 0u) return;
    const uint32_t pos = gA825.bos[ix].mappedPos;
    gA825.bos[ix].mappedActive = 0u;
    if (pos >= gA825.mappedCount || gA825.mappedRanges[pos].boIdx != ix) return;
    const uint32_t last = --gA825.mappedCount;
    if (pos != last) {
        const A825MappedRange mv = gA825.mappedRanges[last];
        gA825.mappedRanges[pos] = mv;
        gA825.bos[mv.boIdx].mappedPos = static_cast<uint16_t>(pos);
    }
}

static bool a825MappedFindOverlapLocked(uint64_t lo, uint64_t bytes, uint32_t skipBoIdx, uint32_t *outCid, uint16_t *outBoIdx) {
    if (!gA825.mappedRanges || bytes == 0ull || lo > UINT64_MAX - bytes) return false;
    const uint64_t hi = lo + bytes;
    for (uint32_t i = 0u; i < gA825.mappedCount; ++i) {
        const A825MappedRange &r = gA825.mappedRanges[i];
        if (r.boIdx == skipBoIdx) continue;
        if (r.lo < hi && lo < r.hi) {
            if (outCid) *outCid = r.cid;
            if (outBoIdx) *outBoIdx = r.boIdx;
            return true;
        }
    }
    return false;
}

static void a825MaintainClientImports(uint32_t cid, bool acquire) {
    if (cid == 0u || (cid <= kV8MaxClients && __atomic_load_n(&gA825.clientPrecisionFlush[cid], __ATOMIC_ACQUIRE))) {
        return;
    }
    IOMemoryDescriptor *ds[32];
    uint64_t bs[32];
    uint64_t handles[32];
    uint32_t idxs[32];
    uint32_t n = 0u, skipped = 0u;
    IOLockLock(gA825.lock);
    const uint32_t obs = acquire ? readFenceFastUnlocked() : 0u;
    for (uint32_t ci = 0u; ci < gA825.cacheCount; ++ci) {
        const uint32_t ix = gA825.cacheIdx[ci];
        A825BoSlot &b = gA825.bos[ix];
        if (!b.inUse || !b.cacheableDram || !b.desc || b.ownerClientId != cid) continue;
        if (b.bytes > (4u * 1024u * 1024u)) continue;  // skip large display surfaces
        if (gA825.ioCoherent && (b.perms & 2u) == 0u) continue;
        if (acquire && (b.pendFence == 0u || tb376fcA825FenceNeedsWait(obs, b.pendFence))) continue;
        if (!acquire && !b.mapped) continue;
        if (n >= 32u) { ++skipped; continue; }
        if (acquire) b.pendFence = 0u;
        b.busyClean++;
        b.desc->retain(); ds[n] = b.desc; bs[n] = b.bytes; handles[n] = b.handle; idxs[n] = ix; ++n;
    }
    IOLockUnlock(gA825.lock);
    if (skipped) __atomic_fetch_add(&gA825.perfSkip, skipped, __ATOMIC_RELAXED);
    if (n == 0u) return;
    const uint64_t t0 = mach_absolute_time();
    uint64_t tot = 0ull;
    for (uint32_t i = 0u; i < n; ++i) {
        a825CleanInvPhysDesc(ds[i], bs[i], true);
        tot += bs[i];
    }
    IOLockLock(gA825.lock);
    for (uint32_t i = 0u; i < n; ++i) {
        A825BoSlot &b = gA825.bos[idxs[i]];
        if (tb376fcA825CanDecrementBusyClean(b.inUse, b.handle, handles[i], b.busyClean)) {
            b.busyClean--;
        }
    }
    IOLockUnlock(gA825.lock);
    for (uint32_t i = 0u; i < n; ++i) ds[i]->release();
    a825NoteClean(tot, t0);
    __atomic_fetch_add(acquire ? &gA825.perfAcq : &gA825.perfPub, n, __ATOMIC_RELAXED);
}

static inline uint64_t a825NowNs(void) {
    uint64_t ns = 0ull;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}
static inline uint64_t a825NowUs(void) {
    return a825NowNs() / 1000ull;
}
static inline uint32_t a825CpuIdLow4(void) {
    const int c = cpu_number();
    return (c >= 0) ? (static_cast<uint32_t>(c) & 0xFu) : 0u;
}
static uint8_t a825ClassifyClientTierUnlocked(uint32_t ownerClientId, bool isCompSub, int32_t gpuRole) {
    if (isCompSub || ownerClientId == 0u) {
        return static_cast<uint8_t>(kA825SchedTierCompositor);
    }
    const char *pname = (ownerClientId <= kV8MaxClients) ? gA825.clientProcName[ownerClientId] : "";
    bool hasPrio = false;
    uint32_t prioFg = kA825MetalPrioNormal;
    uint32_t prioBg = kA825MetalPrioDisabled;
    A825SchedRuntime *rt = __atomic_load_n(&gA825.sched, __ATOMIC_ACQUIRE);
    if (rt && ownerClientId <= kV8MaxClients) {
        hasPrio = (__atomic_load_n(&rt->clientPrioSet[ownerClientId], __ATOMIC_ACQUIRE) != 0u);
        if (hasPrio) {
            prioFg = __atomic_load_n(&rt->clientPrioFg[ownerClientId], __ATOMIC_RELAXED);
            prioBg = __atomic_load_n(&rt->clientPrioBg[ownerClientId], __ATOMIC_RELAXED);
        }
    }
    return static_cast<uint8_t>(tb376fcA825ClassifyClientTier(
        isCompSub, pname, hasPrio, prioFg, prioBg, gpuRole));
}
static inline void a825AccumRecentGpuSumUs(uint32_t addUs) {
    if (addUs == 0u) return;
    const uint32_t capped = (addUs > 1000000u) ? 1000000u : addUs;
    uint32_t cur = __atomic_load_n(&gA825.recentGpuSumUs, __ATOMIC_RELAXED);
    for (;;) {
        const uint32_t nxt = (cur >= 1000000u - capped) ? 1000000u : (cur + capped);
        if (nxt == cur || __atomic_compare_exchange_n(
                &gA825.recentGpuSumUs, &cur, nxt, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
            break;
        }
    }
}

static void a825RetireStampsLocked(uint32_t obsFence) {
    if (!gA825.gfxBuf.virt || obsFence == 0u) return;
    const uint64_t nowNs = a825NowNs();
    const bool perfOn = (__builtin_expect(tb376fcPerfTraceEnabled() != 0u, 0) != 0);
    const uint32_t cpuId = perfOn ? a825CpuIdLow4() : 0u;
    volatile uint64_t *stBase = reinterpret_cast<volatile uint64_t *>(gA825.gfxBuf.virt + 0x40400u);
    for (uint32_t i = 0u; i < kA825StampSlots; ++i) {
        auto &m = gA825.stampMeta[i];
        if (m.fence == 0u || (m.flags & kA825StampFlagRetired) != 0u) continue;
        if (tb376fcA825SchedFenceNeedsWait(obsFence, m.fence)) continue;
        m.flags = static_cast<uint16_t>(m.flags | kA825StampFlagRetired);
        a825DcacheCleanInv(gA825.gfxBuf.virt + 0x40400u + i * 16u, 16u);
        const uint64_t s0 = stBase[i * 2u];
        const uint64_t s1 = stBase[i * 2u + 1u];
        uint64_t gpuUs = 0ull;
        uint64_t dur19p2 = 0ull;
        bool validSpan = false;
        if (s0 != 0ull && s1 >= s0 && (s1 - s0) < UINT64_C(192000000)) {
            dur19p2 = s1 - s0;
            gpuUs = static_cast<uint64_t>(tb376fcA825Gpu19m2ToUsClamped(dur19p2));
            validSpan = true;
            __atomic_fetch_add(&gA825.xrayStampValid, 1u, __ATOMIC_RELAXED);
        }
        const uint64_t totUs = (nowNs > m.submitNs) ? ((nowNs - m.submitNs) / 1000ull) : 0ull;
        const uint32_t gpuU32 = (gpuUs > 0xFFFFFFFFull) ? 0xFFFFFFFFu : static_cast<uint32_t>(gpuUs);
        const uint32_t totU32 = (totUs > 0xFFFFFFFFull) ? 0xFFFFFFFFu : static_cast<uint32_t>(totUs);
        const bool isComp = ((m.flags & kA825StampFlagComp) != 0u);
        if (perfOn && validSpan) {
            tb376fcPerfTraceRecord(
                kA825PerfEvtGpuExecSpan,
                m.submitPid,
                tb376fcA825PackGpuExecFlags(cpuId, isComp),
                m.fence,
                gpuU32,
                dur19p2);
        }
        if (isComp) {
            gA825.wBbN++;
            gA825.wBbUs += gpuUs;
            if (gpuU32 > 8333u) gA825.wBbSlow8++;
            if (gpuU32 > 16666u) gA825.wBbSlow16++;
            if (gpuU32 > gA825.wBbMaxUs) {
                gA825.wBbMaxUs = gpuU32;
                gA825.wBbMaxOpp = tb376fcA825ResolveRetiredOpp(
                    m.submitOpp, __atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED));
            }
            {
                uint32_t prev = __atomic_load_n(&gA825.recentBbGpuMaxUs, __ATOMIC_RELAXED);
                while (gpuU32 > prev && !__atomic_compare_exchange_n(
                    &gA825.recentBbGpuMaxUs, &prev, gpuU32, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
            }
            if (validSpan && gpuU32 > 0u) {
                a825AccumRecentGpuSumUs(gpuU32);
            }
            gA825.xrayBbSub++;
            gA825.xrayBbGpuUs += gpuUs;
            if (gpuU32 > gA825.xrayBbGpuMaxUs) gA825.xrayBbGpuMaxUs = gpuU32;
            gA825.xrayBbTotUs += totUs;
            if (totU32 > gA825.xrayBbTotMaxUs) gA825.xrayBbTotMaxUs = totU32;
        } else {
            gA825.wBgN++;
            gA825.wBgUs += gpuUs;
            if (gpuU32 > gA825.wBgMaxUs) gA825.wBgMaxUs = gpuU32;
            if (tb376fcA825BgRetireFeedsDcvs(gpuU32)) {
                uint32_t prev = __atomic_load_n(&gA825.recentBbGpuMaxUs, __ATOMIC_RELAXED);
                while (gpuU32 > prev && !__atomic_compare_exchange_n(
                    &gA825.recentBbGpuMaxUs, &prev, gpuU32, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
            }
            if (validSpan && gpuU32 >= kA825GovSumBgMinUs) {
                a825AccumRecentGpuSumUs(gpuU32);
            }
            gA825.xrayBgSub++;
            gA825.xrayBgGpuUs += gpuUs;
            if (gpuU32 > gA825.xrayBgGpuMaxUs) gA825.xrayBgGpuMaxUs = gpuU32;
            gA825.xrayBgTotUs += totUs;
            if (totU32 > gA825.xrayBgTotMaxUs) gA825.xrayBgTotMaxUs = totU32;
        }
    }
}

static int submitIb1Locked(uint32_t ownerClientId, const Tb376fcA825IbDesc *ibs, uint32_t count, uint32_t *outFence) {
    if (!gA825.started || !gA825.gxOn || !gA825.rb0 || !outFence || count > 128u) return -1;
    struct InFlightGuard {
        InFlightGuard() { __atomic_fetch_add(&gA825.ifpc.inFlightSubmitOps, 1u, __ATOMIC_ACQ_REL); }
        ~InFlightGuard() { __atomic_fetch_sub(&gA825.ifpc.inFlightSubmitOps, 1u, __ATOMIC_ACQ_REL); }
    } inFlightGuard;
    for (uint32_t i = 0u; i < count; ++i) {
        if (ibs[i].iova == 0ull) {
            const uint32_t gr = __atomic_add_fetch(&gA825.guardRejects, 1u, __ATOMIC_RELAXED);
            if (gr <= 16u) {
                const char *pn = (ownerClientId <= kV8MaxClients && gA825.clientProcName[ownerClientId][0])
                    ? gA825.clientProcName[ownerClientId] : "kern";
                IOLog("[tb376fc-gpu-guard] reject_iova0 cid=%u(%s) idx=%u hdl=0x%llx dw=%u\n",
                      ownerClientId, pn, i, static_cast<unsigned long long>(ibs[i].handle), ibs[i].dwords);
            }
            return -3;
        }
        if ((ibs[i].iova & 3ull) != 0ull || ibs[i].dwords == 0u || ibs[i].dwords > 0xfffffu) return -3;
        if (ownerClientId != 0u && ibs[i].handle == 0ull) { gA825.dbgBadHandle = 0ull; gA825.dbgBadIdx = i | 0x80000u; return -4; }
        uint64_t boIova = 0ull, boBytes = 0ull;
        if (ibs[i].handle != 0ull) {
            const int ix = findBoIdxForClientLocked(ibs[i].handle, ownerClientId);
            if (ix < 0 || !gA825.bos[ix].mapped || gA825.bos[ix].iova == 0ull) {
                const int any = findBoIdxLocked(ibs[i].handle);
                gA825.dbgBadHandle = ibs[i].handle;
                gA825.dbgBadIdx = (i & 0xffffu) | ((ix >= 0) ? 0x20000u :
                    ((any >= 0) ? (0x40000u | (gA825.bos[any].ownerClientId << 20)) : 0x10000u));
                return -4;
            }
            boIova = gA825.bos[ix].iova;
            boBytes = gA825.bos[ix].bytes;
        }
        if (tb376fcA825CheckSubmitIb(
                ownerClientId, boIova, boBytes, ibs[i].handle, ibs[i].iova, ibs[i].dwords) != TB376FC_A825_OK) {
            const uint32_t gr = __atomic_add_fetch(&gA825.guardRejects, 1u, __ATOMIC_RELAXED);
            if (gr <= 16u) {
                IOLog("[tb376fc-gpu-guard] submit bounds cid=%u idx=%u ib=0x%llx dw=%u bo=0x%llx+0x%llx\n",
                      ownerClientId, i, static_cast<unsigned long long>(ibs[i].iova), ibs[i].dwords,
                      static_cast<unsigned long long>(boIova), static_cast<unsigned long long>(boBytes));
            }
            return -5;
        }
    }
    if (a825EnsureGpuAwakeLocked() != 0) return -8;
    const uint32_t needDwords = count * 4u + 112u;
    const uint32_t curRptr = a825GpuRd(gA825.gpuSubsys.virt, 0x00806u) & kA825RbMask;
    const uint32_t freeDwords = (curRptr - gA825.rbWptr - 1u) & kA825RbMask;
    if (freeDwords < needDwords) return -7;
    const uint32_t obs = readFenceFastUnlocked();
    a825RetireStampsLocked(obs);
    const uint32_t fence = gA825.nextFence++;
    if (gA825.nextFence == 0u) gA825.nextFence = 1u;
    const uint32_t fastMode = gA825.fastSubMode;
    const bool clientChanged = (ownerClientId != gA825.lastSubmitClient && gA825.lastSubmitFence != 0u);
    bool needReset = clientChanged;
    uint32_t submitFlags = 0u;
    if (fastMode >= 1u) {
        if (count == 0u) {
            // Fence-only/NOP submit never touches GPU register state: skip reset & keep lastSubmitClient!
            if (clientChanged) __atomic_fetch_add(&gA825.perfCtxResetSkipNop, 1u, __ATOMIC_RELAXED);
            needReset = false;
        } else if (needReset) {
            submitFlags |= kA825SubmitFlagResetCtx;
            if (static_cast<int32_t>(obs - gA825.lastSubmitFence) < 0) {
                submitFlags |= kA825SubmitFlagWaitPrev;
            } else {
                __atomic_fetch_add(&gA825.perfCtxResetSkipWait, 1u, __ATOMIC_RELAXED);
            }
        }
        // Prior submit epilogue already executed CACHE_FLUSH7 + CACHE_CLEAN; skip redundant prologue flush.
        if (gA825.lastSubmitFence != 0u) {
            submitFlags |= kA825SubmitFlagSkipPrologueFlush;
        }
        if (fastMode >= 2u && !needReset && count > 0u) {
            submitFlags |= kA825SubmitFlagSkipPrologueWfi;
        }
    } else if (needReset) {
        submitFlags |= kA825SubmitFlagResetCtx | kA825SubmitFlagWaitPrev;
    }
    const uint32_t slot = fence & (kA825StampSlots - 1u);
    const uint64_t stampIova = static_cast<uint64_t>(kA825StampBaseIovaLo) + static_cast<uint64_t>(slot) * 16ull;
    volatile uint64_t *stSlot = reinterpret_cast<volatile uint64_t *>(gA825.gfxBuf.virt + 0x40400u + slot * 16u);
    stSlot[0] = 0ull; stSlot[1] = 0ull;
    a825DcacheCleanInv(gA825.gfxBuf.virt + 0x40400u + slot * 16u, 16u);
    const uint32_t compCid = __atomic_load_n(&gA825.compositorClientId, __ATOMIC_ACQUIRE);
    const bool isCompSlot = (ownerClientId != 0u && ownerClientId == compCid);
    const uint32_t submitPid = (ownerClientId != 0u && ownerClientId <= kV8MaxClients)
        ? gA825.clientOwnerPid[ownerClientId] : 0u;
    const uint32_t prevCid = gA825.lastSubmitClient;
    const uint32_t prevFence = gA825.lastSubmitFence;
    const bool prevUnretired = (prevFence != 0u) && tb376fcA825SchedFenceNeedsWait(obs, prevFence);
    const uint32_t precedingPid = (prevUnretired && prevCid != 0u && prevCid <= kV8MaxClients)
        ? gA825.clientOwnerPid[prevCid] : 0u;
    const bool perfOn = (__builtin_expect(tb376fcPerfTraceEnabled() != 0u, 0) != 0);
    uint64_t subDwords = 0ull;
    if ((isCompSlot || perfOn) && count > 0u && ibs) {
        for (uint32_t ii = 0u; ii < count; ++ii) subDwords += static_cast<uint64_t>(ibs[ii].dwords);
    }
    if (isCompSlot) {
        gA825.wBbIbs += count;
        gA825.wBbDwords += subDwords;
        if (tb376fcA825IsHeavyCompSubmit(true, count, subDwords)) {
            __atomic_store_n(&gA825.compHeavyHint, 1u, __ATOMIC_RELEASE);
        }
    }
    const uint64_t subNs = a825NowNs();
    const uint32_t curOpp = __atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED);
    gA825.stampMeta[slot].fence = fence;
    gA825.stampMeta[slot].submitPid = submitPid;
    gA825.stampMeta[slot].submitNs = subNs;
    gA825.stampMeta[slot].flags = isCompSlot ? kA825StampFlagComp : 0u;
    gA825.stampMeta[slot].submitOpp = static_cast<uint16_t>(curOpp & 0xFFFFu);
    gA825.stampMeta[slot].clientId = ownerClientId;
    if (isCompSlot && count > 0u) {
        __atomic_store_n(&gA825.compInFlightStartNs, subNs, __ATOMIC_RELEASE);
        __atomic_store_n(&gA825.compInFlightFence, fence, __ATOMIC_RELEASE);
    }

    const uint32_t prevWptr = gA825.rbWptr;
    const size_t emitted = tb376fcA825EncodeSubmitIb1V2(
        gA825.rb0, kA825RbDwords, &gA825.rbWptr, ibs, count,
        kA825BvFenceIovaLo, kA825FenceIovaLo, fence,
        submitFlags, gA825.lastSubmitFence, stampIova);
    if (emitted == 0u) return -6;
    if (needReset) __atomic_fetch_add(&gA825.perfCtxResets, 1u, __ATOMIC_RELAXED);
    if (fastMode == 0u || count > 0u) {
        gA825.lastSubmitClient = ownerClientId;
        gA825.lastSubmitIbCount = count;
        gA825.lastSubmitIb0Iova = (count > 0u && ibs) ? ibs[0].iova : 0ull;
        gA825.lastSubmitIb0Dwords = (count > 0u && ibs) ? ibs[0].dwords : 0u;
    }
    gA825.lastSubmitFence = fence;

    uint8_t *rbBase = gA825.gfxBuf.virt + 0x30000u;
    const size_t startOff = static_cast<size_t>(prevWptr) * 4u;
    const size_t bytesWritten = emitted * 4u;
    if (startOff + bytesWritten <= 0x8000u) {
        a825DcacheCleanInv(rbBase + startOff, bytesWritten);
    } else {
        const size_t firstPart = 0x8000u - startOff;
        a825DcacheCleanInv(rbBase + startOff, firstPart);
        a825DcacheCleanInv(rbBase, bytesWritten - firstPart);
    }
    a825GpuWr(gA825.gpuSubsys.virt, 0x00807u, gA825.rbWptr);
    if (perfOn) {
        tb376fcPerfTraceRecord(
            kA825PerfEvtRbWrite,
            submitPid,
            tb376fcA825PackRbWriteFlags(a825CpuIdLow4(), isCompSlot, curOpp),
            fence,
            tb376fcA825PackRbWriteArg1(count, curOpp),
            tb376fcA825PackRbWriteAux(subDwords, precedingPid));
    }
    gA825.submits++;
    *outFence = fence;
    return 0;
}

static int bridgeProbeRo(void *, Tb376fcIoGpuKmdCaps *out) {
    if (!out || !gA825.lock) return -1;
    IOLockLock(gA825.lock); fillCapsLocked(out); IOLockUnlock(gA825.lock); return 0;
}
static int bridgeStart(void *, Tb376fcIoGpuKmdCaps *out) {
    if (!out || !gA825.lock) return -1;
    IOLockLock(gA825.lock); const int rc = a825CoreStartLocked(); if (rc == 0) fillCapsLocked(out); IOLockUnlock(gA825.lock); return rc;
}
static int bridgeStop(void *) {
    if (!gA825.lock) return -1;
    IOLockLock(gA825.lock); const int rc = a825CoreStopLocked(); IOLockUnlock(gA825.lock); return rc;
}
static int bridgeSubmitNop(void *, uint32_t *outF) {
    if (!outF || !gA825.lock) return -1;
    IOLockLock(gA825.lock); const int rc = submitIb1Locked(0u, nullptr, 0u, outF); IOLockUnlock(gA825.lock); return rc;
}
static int bridgePollFence(void *, uint32_t tgt, uint32_t *obs) { return tb376fc_a825_wait_fence(tgt, 200u, obs); }

}  // namespace

uint32_t a825RefreshObservedFence(void) {
    return (__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE) && gA825.gfxBuf.virt && gA825.scratch) ? readFenceFastUnlocked() : 0u;
}

// ============================================================================
// NativeAdrenoPool kernel hooks (0 FP/SIMD, bounded KVA)
// ============================================================================
extern "C" {
volatile uint64_t native_adreno_pool_scrubbing[16][2];
}

void *NativeAdrenoPoolMapRange(uint64_t physical, size_t bytes, void **owner) {
    if (!owner || !physical || !bytes || ((physical | bytes) & 4095ull) != 0ull) return nullptr;
    *owner = nullptr;
    return reinterpret_cast<void *>(physical);
}

IOReturn NativeAdrenoPoolScrub(void *mapping, size_t bytes, bool drop_lines) {
    const uint64_t physical = reinterpret_cast<uintptr_t>(mapping);
    if (!physical || !bytes || ((physical | bytes) & 4095ull) != 0ull) return kIOReturnBadArgument;
    IOMemoryDescriptor *run = IOMemoryDescriptor::withPhysicalAddress(
        static_cast<IOPhysicalAddress>(physical), static_cast<IOByteCount>(bytes), kIODirectionInOut);
    if (!run) return kIOReturnNoMemory;
    IOMemoryMap *map = run->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache);
    run->release();
    if (!map) return kIOReturnNoMemory;
    void *const address = reinterpret_cast<void *>(map->getVirtualAddress());
    IOReturn status = (!address || ((reinterpret_cast<uintptr_t>(address) & 4095u) != 0u) || map->getLength() != bytes)
                          ? kIOReturnNoMemory
                          : kIOReturnSuccess;
    if (status == kIOReturnSuccess && drop_lines) {
        uintptr_t p = reinterpret_cast<uintptr_t>(address);
        const uintptr_t end = p + bytes;
        uint32_t pagesDone = 0u;
        __asm__ volatile("dsb sy" ::: "memory");
        while (p < end) {
            const uintptr_t pgEnd = p + 4096u;
            for (; p < pgEnd; p += 64u) {
                __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
            }
            if (++pagesDone >= 64u) {
                __asm__ volatile("dsb sy" ::: "memory");
                pagesDone = 0u;
            }
        }
        __asm__ volatile("dsb sy" ::: "memory");
    }
    if (status == kIOReturnSuccess) {
        volatile uint64_t *const mine = native_adreno_pool_scrubbing[static_cast<unsigned>(cpu_number()) & 15u];
        mine[1] = bytes;
        mine[0] = physical;
        uintptr_t p = reinterpret_cast<uintptr_t>(address);
        const uintptr_t end = p + bytes;
        while (p < end) {
            __asm__ volatile(
                "stp xzr, xzr, [%0, #0]\n\t"
                "stp xzr, xzr, [%0, #16]\n\t"
                "stp xzr, xzr, [%0, #32]\n\t"
                "stp xzr, xzr, [%0, #48]\n\t"
                :
                : "r"(p)
                : "memory");
            p += 64u;
        }
        __asm__ volatile("dsb sy" ::: "memory");
        mine[0] = 0ull;
    }
    map->release();
    return status;
}

// ZERO-GHOSTING: 100% pure-GPR WC zero-fill for pageable-wc overflow BOs (0 FP/SIMD, 0 dc zva, bounded 4 MiB KVA!)
bool a825ZeroDescWc(IOMemoryDescriptor *desc, uint64_t bytes) {
    if (!desc || bytes == 0ull || (bytes & 4095ull) != 0ull) return false;
    static constexpr uint64_t kChunk = (4ull << 20);
    for (uint64_t off = 0ull; off < bytes; ) {
        uint64_t take = bytes - off;
        if (take > kChunk) take = kChunk;
        IOMemoryMap *map = desc->createMappingInTask(
            kernel_task, 0,
            static_cast<IOOptionBits>(kIOMapAnywhere) | static_cast<IOOptionBits>(kIOMapWriteCombineCache),
            static_cast<mach_vm_size_t>(off), static_cast<mach_vm_size_t>(take));
        if (!map) return false;
        const uintptr_t base = static_cast<uintptr_t>(map->getVirtualAddress());
        const size_t len = static_cast<size_t>(map->getLength());
        if (!base || (base & 63u) != 0u || len < static_cast<size_t>(take)) {
            map->release();
            return false;
        }
        uintptr_t p = base;
        const uintptr_t end = base + static_cast<uintptr_t>(take);
        while (p < end) {
            __asm__ volatile(
                "stp xzr, xzr, [%0, #0]\n\t"
                "stp xzr, xzr, [%0, #16]\n\t"
                "stp xzr, xzr, [%0, #32]\n\t"
                "stp xzr, xzr, [%0, #48]\n\t"
                :
                : "r"(p)
                : "memory");
            p += 64u;
        }
        __asm__ volatile("dsb sy" ::: "memory");
        map->release();
        off += take;
    }
    return true;
}

static bool a825UpdatePoolPressure(bool fallbackHit, bool allocSucceeded) {
    const uint32_t totalKiB = __atomic_load_n(&native_adreno_pool_state[1], __ATOMIC_RELAXED);
    const uint32_t freeKiB = __atomic_load_n(&native_adreno_pool_state[2], __ATOMIC_RELAXED);
    uint8_t cur = __atomic_load_n(&gA825.poolPressure, __ATOMIC_ACQUIRE);
    for (;;) {
        const uint8_t next = tb376fcA825StepPoolPressure(
            cur, gA825.poolEnabled, totalKiB, freeKiB, fallbackHit, allocSucceeded);
        if (next == cur ||
            __atomic_compare_exchange_n(
                &gA825.poolPressure, &cur, next, true, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            return next != 0u;
        }
    }
}

bool a825QueryPoolPressure(void) {
    return a825UpdatePoolPressure(false, false);
}

int a825BoAllocForClient(uint64_t bytes, uint32_t alignLog2, uint32_t ownerClientId, uint64_t *outHandle, void **outVirt) {
    if (!outHandle || bytes == 0ull || (bytes & 4095ull) != 0ull || bytes > kV8MaxBoBytes) return -1;
    if (alignLog2 < 12u || alignLog2 > 24u || !gA825.lock) return -2;
    *outHandle = 0ull; if (outVirt) *outVirt = nullptr;

    IOMemoryDescriptor *d = nullptr;
    IOBufferMemoryDescriptor *kd = nullptr;
    bool isPageableUser = false;
    bool isPoolUser = false;
    bool isOvfHit = false;
    bool ovfWasClean = false;
    uint32_t spans = 0u;
    const uint32_t ownerPid = (ownerClientId != 0u && ownerClientId <= kV8MaxClients)
                                  ? __atomic_load_n(&gA825.clientOwnerPid[ownerClientId], __ATOMIC_ACQUIRE)
                                  : 0u;
    const bool poolEligible = !outVirt && (ownerClientId == 0u || gA825.poolEnabled) && NativeAdrenoPoolUsable();
    const bool ovfEligible  = !outVirt && ownerClientId != 0u && ownerPid != 0u &&
                              bytes >= kA825OverflowMinBytes &&
                              __atomic_load_n(&gA825.ovfCount, __ATOMIC_RELAXED) > 0u;
    const uint64_t poolFreeBytes =
        static_cast<uint64_t>(__atomic_load_n(&native_adreno_pool_state[2], __ATOMIC_RELAXED)) << 10;
    const bool preferPool = poolEligible && tb376fc_a825_ovf_should_prefer_pool(poolFreeBytes, bytes);
    static uint32_t gPoolBoLogged = 0u;

    // Zero-ghosting overflow cache: 6-slot same-PID pageable-wc overflow cache — prefers pre-zeroed `clean==1` slots,
    // and synchronously WC-zeroes any `!clean` slot before returning so 0 dirty pixels can ever leak!
    auto tryAllocOvf = [&]() {
        if (d || !ovfEligible) return;
        IOLockLock(gA825.lock);
        int picked = -1;
        bool pickedClean = false;
        uint64_t pickedNs = 0ull;
        for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
            const A825OverflowSlot &os = gA825.ovf[oi];
            if (os.desc && !os.scrubbing && !os.orphan &&
                static_cast<uint64_t>(os.bytes) == bytes &&
                static_cast<uint32_t>(os.ownerClientId) == ownerClientId &&
                os.ownerPid == ownerPid) {
                const bool better = (picked < 0) ||
                                    (os.clean && !pickedClean) ||
                                    (os.clean == pickedClean && os.parkedNs > pickedNs);
                if (better) {
                    picked = static_cast<int>(oi);
                    pickedClean = os.clean;
                    pickedNs = os.parkedNs;
                }
            }
        }
        if (picked >= 0) {
            A825OverflowSlot &os = gA825.ovf[picked];
            d = os.desc;
            spans = os.spans;
            ovfWasClean = os.clean;
            tb376fcA825ZeroBytes(&os, sizeof(os));
            if (gA825.ovfCount > 0u) gA825.ovfCount--;
            if (gA825.ovfBytes >= bytes) gA825.ovfBytes -= bytes;
            else gA825.ovfBytes = 0ull;
            gA825.perfOvfHits++;
            gA825.perfOvfHitKiB += (bytes >> 10);
            if (ovfWasClean) gA825.perfOvfCleanHits++;
            else gA825.perfOvfSyncZero++;
            isPageableUser = true;
            isOvfHit = true;
        }
        IOLockUnlock(gA825.lock);
        if (d && !ovfWasClean) {
            if (!a825ZeroDescWc(d, bytes)) {
                (void)d->complete();
                d->release();
                d = nullptr;
                isPageableUser = false;
                isOvfHit = false;
            }
        }
    };

    auto tryAllocPool = [&]() {
        if (d || !poolEligible) return;
        // ZERO-GHOSTING: NEVER skip zero-fill on dirty pages (background scrubber pre-zeroes `clean==1` pages!).
        const bool allowZeroSkip = false;
        if (gA825.grave && __atomic_load_n(&gA825.graveCount, __ATOMIC_RELAXED) > 0u) {
            const uint32_t freeKiB = __atomic_load_n(&native_adreno_pool_state[2], __ATOMIC_RELAXED);
            if (freeKiB < static_cast<uint32_t>(bytes >> 10) + (256u << 10) ||
                __atomic_load_n(&gA825.graveCount, __ATOMIC_RELAXED) >= 4u ||
                __atomic_load_n(&gA825.graveBytes, __ATOMIC_RELAXED) >= (16ull << 20)) {
                const uint32_t preReap = __atomic_load_n(&gA825.wGraveReap, __ATOMIC_RELAXED);
                a825ReapGraveyard(false);
                const uint32_t postReap = __atomic_load_n(&gA825.wGraveReap, __ATOMIC_RELAXED);
                if (postReap > preReap) {
                    __atomic_fetch_add(&gA825.perfGraveEagerReap, postReap - preReap, __ATOMIC_RELAXED);
                }
            }
        }
        NativeAdrenoPoolGrant *grant = nullptr;
        const bool hasGrave = (gA825.grave && __atomic_load_n(&gA825.graveCount, __ATOMIC_RELAXED) > 0u);
        IOReturn prc = NativeAdrenoPoolAllocateForOwner(
            static_cast<size_t>(bytes), kA825Phys36Limit, true, ownerPid, allowZeroSkip, !hasGrave, &grant);
        if ((prc != kIOReturnSuccess || !grant) && gA825.grave &&
            __atomic_load_n(&gA825.graveCount, __ATOMIC_RELAXED) > 0u) {
            const uint32_t preReap = __atomic_load_n(&gA825.wGraveReap, __ATOMIC_RELAXED);
            a825ReapGraveyard(true);
            const uint32_t postReap = __atomic_load_n(&gA825.wGraveReap, __ATOMIC_RELAXED);
            if (postReap > preReap) {
                __atomic_fetch_add(&gA825.perfGraveEagerReap, postReap - preReap, __ATOMIC_RELAXED);
            }
            prc = NativeAdrenoPoolAllocateForOwner(
                static_cast<size_t>(bytes), kA825Phys36Limit, true, ownerPid, allowZeroSkip, true, &grant);
        }
        if (prc != kIOReturnSuccess || !grant) {
            (void)a825UpdatePoolPressure(true, false);
            const uint32_t fbSeq = __atomic_add_fetch(&gA825.perfPoolFbLog, 1u, __ATOMIC_RELAXED);
            if (fbSeq <= 12u) {
                const char *cname = (ownerClientId <= kV8MaxClients && gA825.clientProcName[ownerClientId][0])
                                        ? gA825.clientProcName[ownerClientId]
                                        : "?";
                IOLog("[tb376fc-a825-bo] pool-fb#%u cid=%u(%s) bytes=%lluKiB free=%uMiB grave=%u(%lluMiB) prc=0x%x\n",
                      fbSeq, ownerClientId, cname, static_cast<unsigned long long>(bytes >> 10),
                      __atomic_load_n(&native_adreno_pool_state[2], __ATOMIC_RELAXED) >> 10,
                      __atomic_load_n(&gA825.graveCount, __ATOMIC_RELAXED),
                      static_cast<unsigned long long>(__atomic_load_n(&gA825.graveBytes, __ATOMIC_RELAXED) >> 20),
                      static_cast<unsigned>(prc));
            }
        }
        if (prc == kIOReturnSuccess && grant) {
            bool runsOk = tb376fcA825PoolRunsAllowed(grant->count, gA825.poolPmapWcombOk);
            if (!runsOk && grant->count > 1u) {
                const uint32_t fbSeq = __atomic_add_fetch(&gA825.perfPoolFbLog, 1u, __ATOMIC_RELAXED);
                if (fbSeq <= 12u) {
                    const char *cname = (ownerClientId <= kV8MaxClients && gA825.clientProcName[ownerClientId][0])
                                            ? gA825.clientProcName[ownerClientId]
                                            : "?";
                    IOLog("[tb376fc-a825-bo] multirun-fb#%u cid=%u(%s) runs=%u bytes=%lluKiB (pmap_wcomb=0)\n",
                          fbSeq, ownerClientId, cname, grant->count,
                          static_cast<unsigned long long>(bytes >> 10));
                }
            }
            for (uint32_t ri = 0u; ri < grant->count && runsOk; ++ri) {
                if (isForbiddenPhys36V8(grant->runs[ri].physical, grant->runs[ri].bytes)) runsOk = false;
            }
            IOMemoryDescriptor *pd = runsOk ? a825CreatePoolViewDesc(grant) : nullptr;
            if (pd) {
                d = pd;
                spans = grant->count;
                isPoolUser = true;
                if (ownerClientId != 0u && __atomic_exchange_n(&gPoolBoLogged, 1u, __ATOMIC_RELAXED) == 0u) {
                    IOLog("[tb376fc-a825-bo] first-user-bo POOL bytes=0x%llx runs=%u pa0=0x%llx\n",
                          static_cast<unsigned long long>(bytes), spans,
                          static_cast<unsigned long long>(grant->runs[0].physical));
                }
            } else {
                NativeAdrenoPoolRelease(grant);
            }
        }
    };

    // When pool has >= (bytes + 128 MiB) free, prefer GPU pool BEFORE gA825.ovf[]
    // so 64/80 MiB transients migrate back out of XNU-DRAM overflow and parked slots age out via 30s TTL;
    // fall back to gA825.ovf[] if pool allocation fails (e.g. fragmentation). Under pool pressure
    // (< bytes + 128 MiB), preserve the fast gA825.ovf[] path first!
    if (preferPool) {
        tryAllocPool();
        tryAllocOvf();
    } else {
        tryAllocOvf();
        tryAllocPool();
    }
    if (!d) {
        if (outVirt) {
            const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
            kd = IOBufferMemoryDescriptor::withOptions(opts, static_cast<vm_size_t>(bytes), 4096u);
            d = kd;
        } else {
            const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                                      static_cast<IOOptionBits>(kIOMemoryMapperNone) |
                                      static_cast<IOOptionBits>(kIOMemoryPageable) |
                                      static_cast<IOOptionBits>(kIOMapWriteCombineCache);
            kd = IOBufferMemoryDescriptor::inTaskWithOptions(nullptr, opts, static_cast<vm_size_t>(bytes), 4096u);
            d = kd;
            isPageableUser = true;
        }
        if (!d) { (void)a825UpdatePoolPressure(true, false); return -3; }
        if (d->prepare() != kIOReturnSuccess) { d->release(); (void)a825UpdatePoolPressure(true, false); return -4; }
        if (!validateDescPhys36(d, bytes, &spans)) { (void)d->complete(); d->release(); return -5; }
    }
    void *kv = nullptr;
    if (isPoolUser || isOvfHit) {
        // Pool pages were already zero-filled (or skipped same-PID); ovfHit pages were already prepared & cache-cleaned for same PID!
    } else if (isPageableUser) {
        a825CleanInvPhysDesc(d, bytes, false);
        static uint32_t gBoLogged = 0u;
        if (__atomic_exchange_n(&gBoLogged, 1u, __ATOMIC_RELAXED) == 0u) {
            IOByteCount seg0 = 0u;
            const addr64_t pa0 = d->getPhysicalSegment(0u, &seg0, kIOMemoryMapperNone);
            const unsigned int wimg = pa0 ? pmap_cache_attributes(static_cast<ppnum_t>(pa0 >> 12)) : 0u;
            IOLog("[tb376fc-a825-bo] first-user-bo pageable-wc bytes=0x%llx spans=%u pa0=0x%llx wimg=0x%x\n",
                  static_cast<unsigned long long>(bytes), spans, static_cast<unsigned long long>(pa0), wimg);
        }
    } else if (kd) {
        kv = kd->getBytesNoCopy();
        if (kv) { tb376fcA825ZeroBytes(kv, static_cast<size_t>(bytes)); a825DcacheCleanInv(kv, static_cast<size_t>(bytes)); }
    }

    IOLockLock(gA825.lock);
    const int slotIdx = allocBoSlotRoundRobinLocked();
    if (slotIdx < 0) { IOLockUnlock(gA825.lock); (void)d->complete(); d->release(); return -6; }
    A825BoSlot &s = gA825.bos[slotIdx];
    tb376fcA825ZeroBytes(&s, sizeof(s));
    s.inUse = true; s.isImport = false; s.readOnly = false; s.isPool = isPoolUser; s.isPageable = isPageableUser;
    s.token = static_cast<uint32_t>(slotIdx + 1u);
    s.ownerClientId = ownerClientId;
    s.handle = makeCompactBoHandleLocked(static_cast<uint32_t>(slotIdx));
    s.bytes = bytes; s.spanCount = spans; s.desc = d;
    if (isPoolUser && ownerClientId <= kV8MaxClients) {
        gA825.clientPoolCount[ownerClientId]++;
        gA825.clientPoolBytes[ownerClientId] += bytes;
    }
    *outHandle = s.handle; if (outVirt) *outVirt = kv;
    IOLockUnlock(gA825.lock);
    if (isPoolUser || !poolEligible) {
        (void)a825UpdatePoolPressure(false, true);
    }
    return 0;
}

int a825BoImportForClient(void *task, uint64_t address, uint64_t bytes, uint32_t ownerClientId, uint64_t *outHandle, uint32_t *outSpanCount) {
    if (!task || !address || (address & 4095ull) != 0ull || bytes == 0ull || (bytes & 4095ull) != 0ull ||
        bytes > kV8MaxBoBytes || !outHandle || !gA825.lock) return -1;
    *outHandle = 0ull; if (outSpanCount) *outSpanCount = 0u;

    const IOOptionBits baseOpts = static_cast<IOOptionBits>(kIOMemoryMapperNone);
    IOMemoryDescriptor *d = IOMemoryDescriptor::withAddressRange(
        static_cast<mach_vm_address_t>(address), static_cast<mach_vm_size_t>(bytes),
        static_cast<IOOptionBits>(kIODirectionInOut) | baseOpts | static_cast<IOOptionBits>(kIOMemoryPersistent),
        static_cast<task_t>(task));
    if (!d) {
        d = IOMemoryDescriptor::withAddressRange(
            static_cast<mach_vm_address_t>(address), static_cast<mach_vm_size_t>(bytes),
            kIODirectionInOut, static_cast<task_t>(task));
    }
    bool readOnly = false;
    if (!d || d->prepare() != kIOReturnSuccess) {
        if (d) { d->release(); d = nullptr; }
        d = IOMemoryDescriptor::withAddressRange(
            static_cast<mach_vm_address_t>(address), static_cast<mach_vm_size_t>(bytes),
            static_cast<IOOptionBits>(kIODirectionOut) | baseOpts | static_cast<IOOptionBits>(kIOMemoryPersistent),
            static_cast<task_t>(task));
        if (!d) {
            d = IOMemoryDescriptor::withAddressRange(
                static_cast<mach_vm_address_t>(address), static_cast<mach_vm_size_t>(bytes),
                kIODirectionOut, static_cast<task_t>(task));
        }
        if (!d || d->prepare() != kIOReturnSuccess) {
            if (d) d->release();
            return -3;
        }
        readOnly = true;
    }
    uint32_t spans = 0u;
    if (!validateDescPhys36(d, bytes, &spans)) { (void)d->complete(); d->release(); return -4; }
    for (uint64_t off = 0ull; off < bytes; ) {
        IOByteCount segLen = 0u;
        const addr64_t pa = d->getPhysicalSegment(static_cast<IOByteCount>(off), &segLen, kIOMemoryMapperNone);
        if (!pa || segLen == 0u) break;
        uint64_t take = static_cast<uint64_t>(segLen);
        if (off + take > bytes) take = bytes - off;
        if (NativeAdrenoPoolContains(static_cast<uint64_t>(pa), take)) { (void)d->complete(); d->release(); return -6; }
        off += take;
    }
    // HW IO coherence: SM8735 bidirectional HW IO coherence (g2c=0x5a5a8251, c2g=0x5a5a8252) proven!
    // Map ALL <= 4 MiB cacheable DRAM imports WB-ISH (attrIdx=0, SH=3) -> 0 cache maintenance!
    // Keep > 4 MiB display IOSurfaces NC (attrIdx=1) for DPU APPS_SMMU CB2 NC direct scanout!
    IOByteCount seg0Len = 0u;
    const uint64_t pa0 = static_cast<uint64_t>(d->getPhysicalSegment(0u, &seg0Len, kIOMemoryMapperNone));
    Tb376fcA825DpuScanMode scanMode = kA825DpuScanNone;
    IOLockLock(gA825.lock);
    scanMode = tb376fcA825LookupDpuScanMode(gA825.dpuScanPa0, gA825.dpuScanPa0Count, pa0);
    IOLockUnlock(gA825.lock);
    const bool isAnyDpuScan = (scanMode != kA825DpuScanNone);

    const bool hasCacheable = a825DescHasCacheableDram(d, bytes);
    // LLCC snoop rule: SM8735P Adreno 825 TPL1/UCHE only snoops LLCC (SCID=9), NEVER Cortex-X4/A720 DSU L1/L2/L3!
    // ALWAYS clean cacheable DRAM imports at BoImport (RO non-scanout: clean-only dc cvac;
    // RW or DPU scanout: clean+inv dc civac) and map via LLCC Outer-WBWA (attrIdx=2).
    const bool coherentImport = false;
    if (hasCacheable) {
        const uint64_t t0 = mach_absolute_time();
        const bool inv = (!readOnly || isAnyDpuScan);
        const uint64_t cln = a825MaintPhysDescRange(d, 0ull, bytes, true, inv);
        uint64_t ns = 0ull;
        absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
        __atomic_fetch_add(&gA825.perfImpCleans, 1u, __ATOMIC_RELAXED);
        __atomic_fetch_add(&gA825.perfImpCleanBytes, cln, __ATOMIC_RELAXED);
        __atomic_fetch_add(&gA825.perfImpCleanNs, ns, __ATOMIC_RELAXED);
    }
    const bool clientPrec = (ownerClientId != 0u && ownerClientId <= kV8MaxClients &&
                             __atomic_load_n(&gA825.clientPrecisionFlush[ownerClientId], __ATOMIC_ACQUIRE));
    const bool cacheableDram = hasCacheable && !readOnly && !isAnyDpuScan && !clientPrec;

    IOLockLock(gA825.lock);
    const int slotIdx = allocBoSlotRoundRobinLocked();
    if (slotIdx < 0) { IOLockUnlock(gA825.lock); (void)d->complete(); d->release(); return -5; }
    A825BoSlot &s = gA825.bos[slotIdx];
    tb376fcA825ZeroBytes(&s, sizeof(s));
    s.inUse = true; s.isImport = true; s.readOnly = readOnly; s.cacheableDram = cacheableDram;
    s.coherentImport = coherentImport; s.hasCacheable = (hasCacheable && !isAnyDpuScan); s.ownerUncached = !hasCacheable; s.isDpuScanout = isAnyDpuScan; s.pa0 = pa0; s.userAddr = address; s.mappedAttr = 0xffu;
    if (cacheableDram) { s.cachePos = static_cast<uint16_t>(gA825.cacheCount); gA825.cacheIdx[gA825.cacheCount++] = static_cast<uint16_t>(slotIdx); }
    a825ImpListAddLocked(static_cast<uint32_t>(slotIdx));
    s.token = static_cast<uint32_t>(slotIdx + 1u);
    s.ownerClientId = ownerClientId;
    s.handle = makeCompactBoHandleLocked(static_cast<uint32_t>(slotIdx));
    s.bytes = bytes; s.spanCount = spans; s.desc = d;
    if (ownerClientId <= kV8MaxClients) {
        gA825.clientImpCount[ownerClientId]++;
        gA825.clientImpBytes[ownerClientId] += bytes;
    }
    *outHandle = s.handle; if (outSpanCount) *outSpanCount = spans;
    IOLockUnlock(gA825.lock);
    return 0;
}

int a825BoMapForClientEx(
    uint64_t handle,
    uint32_t ownerClientId,
    uint64_t iova,
    uint32_t permissions,
    uint32_t writeback,
    uint32_t shareability,
    uint32_t mapFlags) {
    if (!gA825.lock || (iova & 4095ull) != 0ull || iova < TB376FC_A825_VA_START) return -1;
    if (tb376fcA825ValidateBoMapRequest(permissions, writeback, shareability, mapFlags) != kA825BoMapProbeOk) {
        return kA825BoMapProbeBadArg;
    }
    IOLockLock(gA825.lock);
    if (!gA825.started || !gA825.cb0Ok) { IOLockUnlock(gA825.lock); return -2; }
    const int ix = findBoIdxForClientLocked(handle, ownerClientId);
    if (ix < 0 || !gA825.bos[ix].desc) { IOLockUnlock(gA825.lock); return -3; }
    A825BoSlot &s = gA825.bos[ix];
    const int probeRc = tb376fcA825CheckBoMapRequireUncached(
        s.isImport, s.readOnly, s.ownerUncached, permissions, writeback, shareability, mapFlags);
    if (probeRc != kA825BoMapProbeOk) {
        IOLockUnlock(gA825.lock);
        return probeRc;
    }
    const uint64_t mapBytes = s.bytes;
    if (tb376fcA825CheckClientBoMapIova(ownerClientId, iova, mapBytes) != TB376FC_A825_OK) {
        const uint32_t gr = __atomic_add_fetch(&gA825.guardRejects, 1u, __ATOMIC_RELAXED);
        if (gr <= 16u) {
            uint64_t ws = 0ull, wz = 0ull;
            (void)tb376fcA825ClientVaWindow(ownerClientId, &ws, &wz);
            const char *pn = (ownerClientId <= kV8MaxClients && gA825.clientProcName[ownerClientId][0])
                ? gA825.clientProcName[ownerClientId] : "kern";
            IOLog("[tb376fc-gpu-guard] BoMap slot reject cid=%u(%s) iova=0x%llx+0x%llx win=0x%llx\n",
                  ownerClientId, pn, static_cast<unsigned long long>(iova),
                  static_cast<unsigned long long>(mapBytes), static_cast<unsigned long long>(ws));
        }
        IOLockUnlock(gA825.lock);
        return -4;
    }
    // Drain any overlapping graveyard entries (including two-phase reserved detach slots)
    // AND wait for in-flight client work before remapping an already-mapped BO.
    for (uint32_t waitTry = 0u; ; ++waitTry) {
        bool hasOvlp = false;
        bool hasReservedOvlp = false;
        uint32_t waitF = 0u;
        const uint32_t obs = readObservedFenceLocked();
        if (gA825.grave && gA825.graveCount > 0u) {
            for (uint32_t gi = 0u; gi < gA825.graveCount; ++gi) {
                const A825GraveEntry &ge = gA825.grave[gi];
                if (tb376fcA825GraveRangeOverlaps(ge.iova, ge.bytes, iova, mapBytes)) {
                    hasOvlp = true;
                    if (ge.desc == nullptr) hasReservedOvlp = true;
                    if (tb376fcA825FenceNeedsWait(obs, ge.retireFence)) {
                        if (waitF == 0u || static_cast<int32_t>(ge.retireFence - waitF) > 0) waitF = ge.retireFence;
                    }
                }
            }
        }
        if (hasOvlp) {
            const uint32_t maxWaitTries = hasReservedOvlp ? 64u : 8u;
            if (waitTry >= maxWaitTries) { IOLockUnlock(gA825.lock); return -7; }
            IOLockUnlock(gA825.lock);
            if (waitF != 0u) {
                __atomic_fetch_add(&gA825.wGraveOvlp, 1u, __ATOMIC_RELAXED);
                if (tb376fc_a825_wait_fence(waitF, 1000u, nullptr) != 0) return -7;
            } else if (hasReservedOvlp) {
                // Fence already retired; yield briefly while concurrent BoFree finishes teardownDescriptorMappings + commit.
                IOSleep(1);
            }
            a825ReapGraveyard(false);
            IOLockLock(gA825.lock);
            if (!gA825.started || !gA825.cb0Ok) { IOLockUnlock(gA825.lock); return -2; }
            const int ix2 = findBoIdxForClientLocked(handle, ownerClientId);
            if (ix2 < 0 || ix2 != ix || !gA825.bos[ix2].desc || gA825.bos[ix2].bytes != mapBytes) {
                IOLockUnlock(gA825.lock);
                return -3;
            }
            continue;
        }
        if (gA825.bos[ix].mapped && gA825.started && gA825.nextFence > 1u) {
            const uint32_t cLast = (ownerClientId != 0u && ownerClientId <= kV8MaxClients)
                ? __atomic_load_n(&gA825.clientLastFence[ownerClientId], __ATOMIC_ACQUIRE)
                : 0u;
            const uint32_t remapF = cLast ? cLast : (gA825.nextFence - 1u);
            if (tb376fcA825FenceNeedsWait(obs, remapF)) {
                if (waitTry >= 8u) { IOLockUnlock(gA825.lock); return -7; }
                IOLockUnlock(gA825.lock);
                if (tb376fc_a825_wait_fence(remapF, 200u, nullptr) != 0) return -7;
                IOLockLock(gA825.lock);
                if (!gA825.started || !gA825.cb0Ok) { IOLockUnlock(gA825.lock); return -2; }
                const int ix2 = findBoIdxForClientLocked(handle, ownerClientId);
                if (ix2 < 0 || ix2 != ix || !gA825.bos[ix2].desc || gA825.bos[ix2].bytes != mapBytes) {
                    IOLockUnlock(gA825.lock);
                    return -3;
                }
                continue;
            }
        }
        break;
    }
    // Stage 0C: NEVER allow overwriting any other live mapped BO's SMMU PTEs!
    {
        uint32_t hitCid = 0u;
        uint16_t hitBo = 0u;
        if (a825MappedFindOverlapLocked(iova, mapBytes, static_cast<uint32_t>(ix), &hitCid, &hitBo)) {
            const uint32_t gr = __atomic_add_fetch(&gA825.guardRejects, 1u, __ATOMIC_RELAXED);
            if (gr <= 16u) {
                IOLog("[tb376fc-gpu-guard] BoMap overlap cid=%u iova=0x%llx+0x%llx hits cid=%u bo=%u\n",
                      ownerClientId, static_cast<unsigned long long>(iova),
                      static_cast<unsigned long long>(mapBytes), hitCid, static_cast<unsigned>(hitBo));
            }
            IOLockUnlock(gA825.lock);
            return -8;
        }
    }
    const bool wasMapped = s.mapped;
    if (wasMapped) {
        a825MappedListRemoveLocked(static_cast<uint32_t>(ix));
        a825PtUnmapRange4k(gA825.gfxL0, s.iova, static_cast<size_t>(s.bytes));
        a825SmmuTlbSyncCb0();
    }
    const uint32_t effPerms = s.readOnly ? (permissions & ~2u) : permissions;
    const uint32_t permMode = (effPerms == 1u) ? kA825PtUserRx : kA825PtUserRw;
    Tb376fcA825DpuScanMode scanMode = kA825DpuScanNone;
    if (s.isImport && s.pa0 != 0ull) {
        scanMode = tb376fcA825LookupDpuScanMode(gA825.dpuScanPa0, gA825.dpuScanPa0Count, s.pa0);
    }
    const bool isDpuScanNc = (scanMode == kA825DpuScanNc);
    const bool coherentAttr = (!isDpuScanNc && writeback != 0u);
    const uint32_t attrIdx = tb376fcA825CalcImportAttrIdx(
        s.isImport, isDpuScanNc, writeback, gA825.mairLlccPool, gA825.llccImports);
    if (s.isImport && s.bytes > (4u * 1024u * 1024u)) {
        static uint32_t sGt4Log = 0u;
        if (sGt4Log < 24u) {
            ++sGt4Log;
            IOLog("[tb376fc-imp-gt4] #%u cid=%u bytes=%llu pa0=0x%llx hc=%u scan=%u ro=%u perms=0x%x wb=%u coh=%u attr=%u\n",
                  sGt4Log, ownerClientId, static_cast<unsigned long long>(s.bytes),
                  static_cast<unsigned long long>(s.pa0), s.hasCacheable ? 1u : 0u,
                  static_cast<unsigned>(scanMode), s.readOnly ? 1u : 0u, effPerms, writeback,
                  coherentAttr ? 1u : 0u, attrIdx);
        }
    }
    uint64_t off = 0ull;
    bool ok = true;
    while (off < s.bytes && ok) {
        IOByteCount segLen = 0u;
        const addr64_t pa = s.desc->getPhysicalSegment(static_cast<IOByteCount>(off), &segLen, kIOMemoryMapperNone);
        uint64_t take = static_cast<uint64_t>(segLen);
        if (off + take > s.bytes) take = s.bytes - off;
        if (!pa || take == 0ull || (take & 4095ull) != 0ull) { ok = false; break; }
        ok = a825PtMapRange4k(gA825.gfxL0, iova + off, static_cast<uint64_t>(pa), static_cast<size_t>(take), attrIdx, permMode);
        off += take;
    }
    if (!ok) {
        if (off > 0ull) a825PtUnmapRange4k(gA825.gfxL0, iova, static_cast<size_t>(off));
        a825SmmuTlbSyncCb0();
        s.mapped = false;
        s.iova = 0ull;
        IOLockUnlock(gA825.lock);
        return -5;
    }
    __asm__ volatile("dsb sy" ::: "memory");
    if (!wasMapped) {
        __atomic_fetch_add(&gA825.perfFreshMaps, 1u, __ATOMIC_RELAXED);
    }
    s.mapped = true; s.iova = iova; s.perms = effPerms; s.writeback = writeback; s.mappedAttr = static_cast<uint8_t>(attrIdx);
    a825MappedListAddLocked(static_cast<uint32_t>(ix), iova, s.bytes, ownerClientId);
    IOLockUnlock(gA825.lock);
    return 0;
}

int a825BoMapForClient(uint64_t handle, uint32_t ownerClientId, uint64_t iova, uint32_t permissions, uint32_t writeback) {
    return a825BoMapForClientEx(handle, ownerClientId, iova, permissions, writeback, 2u, 0u);
}

static bool a825SilentWaitFence(uint32_t targetFence, uint32_t timeoutMs) {
    if (!gA825.started || !gA825.gfxBuf.virt || !gA825.scratch) return false;
    for (uint32_t sp = 0u; sp < 100u; ++sp) {
        if (tb376fcA825FenceReached(readFenceFastUnlocked(), targetFence)) return true;
        IODelay(10);
    }
    for (uint32_t ms = 0u; ms < timeoutMs; ++ms) {
        IOSleep(1);
        if (!gA825.started) return false;
        if (tb376fcA825FenceReached(readFenceFastUnlocked(), targetFence)) return true;
    }
    return false;
}

extern "C" void tb376fc_a825_mark_dpu_scanout_pa(uint64_t pa0) {
    if (!pa0 || !gA825.lock) return;
    IOMemoryDescriptor *flushDesc = nullptr;
    uint64_t flushBytes = 0ull;
    uint32_t downgraded = 0u;
    uint32_t wasAttr = 0xffu;

    IOLockLock(gA825.lock);
    if (!tb376fcA825RecordDpuScanPa0(gA825.dpuScanPa0, &gA825.dpuScanPa0Count, pa0)) {
        IOLockUnlock(gA825.lock);
        return;
    }
    if (!gA825.started || !gA825.cb0Ok) {
        IOLockUnlock(gA825.lock);
        return;
    }
    // Wait briefly for in-flight GPU work before downgrading PTEs for this scanout surface
    const uint32_t lastF = (gA825.nextFence > 1u) ? (gA825.nextFence - 1u) : 0u;
    if (tb376fcA825FenceNeedsWait(readObservedFenceLocked(), lastF)) {
        IOLockUnlock(gA825.lock);
        (void)a825SilentWaitFence(lastF, 25u);
        IOLockLock(gA825.lock);
        if (!gA825.started || !gA825.cb0Ok) {
            IOLockUnlock(gA825.lock);
            return;
        }
    }
    for (uint32_t i = 0u; i < kV8MaxBos; ++i) {
        A825BoSlot &s = gA825.bos[i];
        if (!s.inUse || !s.isImport || !s.desc || s.pa0 != pa0) continue;
        s.coherentImport = false;
        // DPU scanout BO is downgraded to NC (attr=1) and cleaned+invalidated below; clear
        // hasCacheable so 0x7102 stops wasting ~1s / 24.5 GiB of per-frame dc civac on scanout #2!
        s.hasCacheable = false;
        s.isDpuScanout = true;
        if (s.cacheableDram) {
            a825CacheListRemoveLocked(i);
            s.cacheableDram = false;
        }
        if (s.mapped && s.mappedAttr != 1u) {
            wasAttr = s.mappedAttr;
            const uint32_t permMode = (s.perms == 1u) ? kA825PtUserRx : kA825PtUserRw;
            uint64_t off = 0ull;
            bool ok = true;
            while (off < s.bytes && ok) {
                IOByteCount segLen = 0u;
                const addr64_t pa = s.desc->getPhysicalSegment(static_cast<IOByteCount>(off), &segLen, kIOMemoryMapperNone);
                uint64_t take = static_cast<uint64_t>(segLen);
                if (off + take > s.bytes) take = s.bytes - off;
                if (!pa || take == 0ull || (take & 4095ull) != 0ull) { ok = false; break; }
                ok = a825PtMapRange4k(gA825.gfxL0, s.iova + off, static_cast<uint64_t>(pa), static_cast<size_t>(take), 1u, permMode);
                off += take;
            }
            if (ok) {
                a825SmmuTlbSyncCb0();
                s.mappedAttr = 1u;
                ++downgraded;
                if (!flushDesc) {
                    s.desc->retain();
                    flushDesc = s.desc;
                    flushBytes = s.bytes;
                }
            }
        }
    }
    const uint32_t scanCnt = gA825.dpuScanPa0Count;
    IOLockUnlock(gA825.lock);

    if (flushDesc) {
        a825CleanInvPhysDesc(flushDesc, flushBytes, false);
        flushDesc->release();
    }
    IOLog("[tb376fc-dpu-llcc] scanout#%u pa0=0x%llx downgraded=%u (wasAttr=%u -> 1 NC) flush=%lluB\n",
          scanCnt, static_cast<unsigned long long>(pa0), downgraded, wasAttr,
          static_cast<unsigned long long>(flushBytes));
}

extern "C" bool tb376fc_a825_mark_dpu_scanout_llcc_pa(uint64_t pa0) {
    if (!pa0 || (pa0 & UINT64_C(0xfff)) != 0ull || !gA825.lock) return false;
    IOMemoryDescriptor *flushDesc = nullptr;
    uint64_t flushBytes = 0ull;
    uint32_t marked = 0u;
    uint32_t clearedHc = 0u;
    uint32_t keptAttr = 0xffu;

    IOLockLock(gA825.lock);
    if (!tb376fcA825RecordDpuScanLlccPa0(gA825.dpuScanPa0, &gA825.dpuScanPa0Count, pa0)) {
        IOLockUnlock(gA825.lock);
        return true;
    }
    if (!gA825.started || !gA825.cb0Ok || !gA825.bos) {
        IOLockUnlock(gA825.lock);
        return true;
    }
    bool anyNeedFlush = false;
    for (uint32_t i = 0u; i < kV8MaxBos; ++i) {
        const A825BoSlot &s = gA825.bos[i];
        if (!s.inUse || !s.isImport || !s.desc || s.pa0 != pa0) continue;
        if (s.hasCacheable || s.cacheableDram) {
            anyNeedFlush = true;
            break;
        }
    }
    if (anyNeedFlush) {
        const uint32_t lastF = (gA825.nextFence > 1u) ? (gA825.nextFence - 1u) : 0u;
        if (tb376fcA825FenceNeedsWait(readObservedFenceLocked(), lastF)) {
            IOLockUnlock(gA825.lock);
            (void)a825SilentWaitFence(lastF, 25u);
            IOLockLock(gA825.lock);
            if (!gA825.started || !gA825.cb0Ok || !gA825.bos) {
                IOLockUnlock(gA825.lock);
                return true;
            }
        }
    }
    for (uint32_t i = 0u; i < kV8MaxBos; ++i) {
        A825BoSlot &s = gA825.bos[i];
        if (!s.inUse || !s.isImport || !s.desc || s.pa0 != pa0) continue;
        bool removeCache = false;
        const bool needFlush = tb376fcA825ApplyDpuScanoutLlccToBo(
            &s.hasCacheable, &s.cacheableDram, &s.coherentImport, &s.isDpuScanout, &removeCache);
        if (removeCache) {
            a825CacheListRemoveLocked(i);
        }
        ++marked;
        if (s.mapped) keptAttr = s.mappedAttr;
        // Preserve GPU PTE attr (attrIdx=2 WBWA-LLCC): NEVER downgrade PTEs to NC or call pmap_batch!
        if (needFlush) {
            ++clearedHc;
            if (!flushDesc) {
                s.desc->retain();
                flushDesc = s.desc;
                flushBytes = s.bytes;
            }
        }
    }
    const uint32_t scanCnt = gA825.dpuScanPa0Count;
    IOLockUnlock(gA825.lock);

    if (flushDesc) {
        a825CleanInvPhysDesc(flushDesc, flushBytes, false);
        flushDesc->release();
    }
    IOLog("[tb376fc-dpu-llcc] scanout-llcc#%u pa0=0x%llx marked=%u cleared_hc=%u kept_attr=%u flush=%lluB\n",
          scanCnt, static_cast<unsigned long long>(pa0), marked, clearedHc, keptAttr,
          static_cast<unsigned long long>(flushBytes));
    return true;
}

static IOLock *gA825DpuLatchLock = nullptr;
static volatile uint32_t gA825DpuLatchGuardOn = 1u;
static volatile uint32_t gA825DpuLatchPending = 0u;
static volatile uint32_t gA825DpuLatchEpoch = 0u;
static volatile uint64_t gA825DpuLatchShownPa0 = 0ull;
static volatile uint32_t gA825DpuLatchWaits = 0u;
static volatile uint32_t gA825DpuLatchSkips = 0u;
static volatile uint32_t gA825DpuLatchHits = 0u;
static volatile uint32_t gA825DpuLatchFailClosed = 0u;
static volatile uint32_t gA825DpuLatchLastFcCode = 0u;
static volatile uint32_t gA825DpuLatchTimeouts = 0u;
static volatile uint32_t gA825DpuLatchMaxWaitUs = 0u;
static volatile uint32_t gA825DpuLatchScanMaxUs = 0u;

static IOLock *a825EnsureDpuLatchLock(void) {
    IOLock *cur = __atomic_load_n(&gA825DpuLatchLock, __ATOMIC_ACQUIRE);
    if (cur) return cur;
    IOLock *fresh = IOLockAlloc();
    if (!fresh) return nullptr;
    IOLock *expected = nullptr;
    if (__atomic_compare_exchange_n(
            &gA825DpuLatchLock, &expected, fresh, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return fresh;
    }
    IOLockFree(fresh);
    return expected;
}

void a825DpuLatchGuardInit(uint32_t mode) {
    (void)a825EnsureDpuLatchLock();
    __atomic_store_n(&gA825DpuLatchGuardOn, (mode != 0u) ? 1u : 0u, __ATOMIC_RELEASE);
}

void a825DpuLatchGuardWakeAll(void) {
    IOLock *lk = __atomic_load_n(&gA825DpuLatchLock, __ATOMIC_ACQUIRE);
    if (lk) {
        IOLockLock(lk);
        __atomic_store_n(&gA825DpuLatchShownPa0, 0ull, __ATOMIC_RELEASE);
        __atomic_store_n(&gA825DpuLatchPending, 0u, __ATOMIC_RELEASE);
        IOLockWakeup(lk, const_cast<uint32_t *>(&gA825DpuLatchPending), false);
        IOLockUnlock(lk);
    } else {
        __atomic_store_n(&gA825DpuLatchShownPa0, 0ull, __ATOMIC_RELEASE);
        __atomic_store_n(&gA825DpuLatchPending, 0u, __ATOMIC_RELEASE);
    }
}

extern "C" void tb376fc_a825_set_dpu_latch_pending(bool pending, uint64_t shownPa0) {
    IOLock *lk = __atomic_load_n(&gA825DpuLatchLock, __ATOMIC_ACQUIRE);
    if (!lk) {
        if (pending) {
            __atomic_store_n(&gA825DpuLatchShownPa0, shownPa0, __ATOMIC_RELEASE);
            __atomic_fetch_add(&gA825DpuLatchEpoch, 1u, __ATOMIC_ACQ_REL);
            __atomic_store_n(&gA825DpuLatchPending, 1u, __ATOMIC_RELEASE);
        } else {
            __atomic_store_n(&gA825DpuLatchShownPa0, 0ull, __ATOMIC_RELEASE);
            __atomic_store_n(&gA825DpuLatchPending, 0u, __ATOMIC_RELEASE);
        }
        return;
    }
    IOLockLock(lk);
    if (pending) {
        __atomic_store_n(&gA825DpuLatchShownPa0, shownPa0, __ATOMIC_RELEASE);
        __atomic_fetch_add(&gA825DpuLatchEpoch, 1u, __ATOMIC_ACQ_REL);
        __atomic_store_n(&gA825DpuLatchPending, 1u, __ATOMIC_RELEASE);
    } else {
        __atomic_store_n(&gA825DpuLatchShownPa0, 0ull, __ATOMIC_RELEASE);
        __atomic_store_n(&gA825DpuLatchPending, 0u, __ATOMIC_RELEASE);
        IOLockWakeup(lk, const_cast<uint32_t *>(&gA825DpuLatchPending), false);
    }
    IOLockUnlock(lk);
}

struct A825Pm4MapSlot {
    IOMemoryDescriptor *desc;
    IOMemoryMap *map;
    uintptr_t base;
    uint64_t mapOff;
    uint64_t mapLen;
    bool prepared;

    void clear(void) {
        desc = nullptr;
        map = nullptr;
        base = 0u;
        mapOff = 0ull;
        mapLen = 0ull;
        prepared = false;
    }

    void release(void) {
        if (map) {
            map->release();
            map = nullptr;
        }
        if (desc) {
            if (prepared) (void)desc->complete();
            desc->release();
            desc = nullptr;
        }
        base = 0u;
        mapOff = 0ull;
        mapLen = 0ull;
        prepared = false;
    }
};

struct A825Pm4MapCache {
    static constexpr uint32_t kEntries = 4u;
    A825Pm4MapSlot slots[kEntries];
    uint32_t nextEvict;

    void init(void) {
        for (uint32_t i = 0u; i < kEntries; ++i) slots[i].clear();
        nextEvict = 0u;
    }

    void reset(void) {
        for (uint32_t i = 0u; i < kEntries; ++i) slots[i].release();
        nextEvict = 0u;
    }

    A825Pm4MapSlot *findHit(IOMemoryDescriptor *desc, uint64_t off) {
        for (uint32_t i = 0u; i < kEntries; ++i) {
            A825Pm4MapSlot &s = slots[i];
            if (s.desc == desc && s.map != nullptr &&
                off >= s.mapOff && off < s.mapOff + s.mapLen &&
                ((s.mapOff + s.mapLen) - off) >= 4ull) {
                return &s;
            }
        }
        return nullptr;
    }

    A825Pm4MapSlot *allocSlot(void) {
        for (uint32_t i = 0u; i < kEntries; ++i) {
            if (slots[i].desc == nullptr) return &slots[i];
        }
        const uint32_t victim = nextEvict % kEntries;
        nextEvict = (victim + 1u) % kEntries;
        slots[victim].release();
        return &slots[victim];
    }
};

static bool a825ScanDescRangeForPm4(
    IOMemoryDescriptor *desc,
    uint64_t boOff,
    uint32_t dwords,
    Tb376fcA825Pm4ScanCtx *ctx,
    A825Pm4MapCache *cache) {
    if (!desc || !ctx || !cache || dwords == 0u) return false;
    const uint64_t descLen = static_cast<uint64_t>(desc->getLength());
    const uint64_t totalBytes = static_cast<uint64_t>(dwords) * 4ull;
    if (boOff > descLen || totalBytes > descLen - boOff || (boOff & 3ull) != 0ull) {
        ctx->hit = true;
        ctx->failClosed = true;
        ctx->fcDetail = 0xD101u;
        return true;
    }

    static constexpr uint64_t kWholeBoMapLimit = (1ull << 20);
    static constexpr uint64_t kChunkMapLimit   = (256ull << 10);
    uint32_t burstBuf[128] A825_UNINIT;

    uint64_t curOff = boOff;
    uint64_t remBytes = totalBytes;
    while (remBytes >= 4ull) {
        A825Pm4MapSlot *slot = cache->findHit(desc, curOff);
        if (!slot) {
            slot = cache->allocSlot();
            desc->retain();
            slot->desc = desc;
            if (desc->prepare() != kIOReturnSuccess) {
                slot->release();
                ctx->hit = true;
                ctx->failClosed = true;
                ctx->fcDetail = 0xD100u;
                return true;
            }
            slot->prepared = true;

            uint64_t winOff = 0ull;
            uint64_t winLen = descLen;
            if (descLen > kWholeBoMapLimit) {
                winOff = curOff & ~UINT64_C(4095);
                const uint64_t inPage = curOff & UINT64_C(4095);
                uint64_t want = inPage + remBytes;
                if (want > kChunkMapLimit) want = kChunkMapLimit;
                winLen = (want + 4095ull) & ~UINT64_C(4095);
                if (winLen > descLen - winOff) winLen = descLen - winOff;
            }

            IOMemoryMap *m = desc->createMappingInTask(
                kernel_task, 0,
                static_cast<IOOptionBits>(kIOMapAnywhere) |
                static_cast<IOOptionBits>(kIOMapReadOnly) |
                static_cast<IOOptionBits>(kIOMapWriteCombineCache),
                static_cast<mach_vm_size_t>(winOff),
                static_cast<mach_vm_size_t>(winLen));
            if (!m) {
                m = desc->createMappingInTask(
                    kernel_task, 0,
                    static_cast<IOOptionBits>(kIOMapAnywhere) |
                    static_cast<IOOptionBits>(kIOMapWriteCombineCache),
                    static_cast<mach_vm_size_t>(winOff),
                    static_cast<mach_vm_size_t>(winLen));
            }
            if (!m) {
                m = desc->createMappingInTask(
                    kernel_task, 0,
                    static_cast<IOOptionBits>(kIOMapAnywhere) |
                    static_cast<IOOptionBits>(kIOMapReadOnly) |
                    static_cast<IOOptionBits>(kIOMapDefaultCache),
                    static_cast<mach_vm_size_t>(winOff),
                    static_cast<mach_vm_size_t>(winLen));
            }
            if (!m) {
                slot->release();
                ctx->hit = true;
                ctx->failClosed = true;
                ctx->fcDetail = 0xD210u;
                return true;
            }
            const uintptr_t va = static_cast<uintptr_t>(m->getVirtualAddress());
            const uint64_t ml = static_cast<uint64_t>(m->getLength());
            if (!va || curOff < winOff || ml < (curOff - winOff) + 4ull) {
                m->release();
                slot->release();
                ctx->hit = true;
                ctx->failClosed = true;
                ctx->fcDetail = 0xD211u;
                return true;
            }
            slot->map = m;
            slot->base = va;
            slot->mapOff = winOff;
            slot->mapLen = ml;
            __asm__ volatile("dsb ish" ::: "memory");
        }

        const uint64_t relOff = curOff - slot->mapOff;
        const uint64_t avail = slot->mapLen - relOff;
        uint64_t take = (avail > remBytes) ? remBytes : avail;
        take &= ~UINT64_C(3);
        if (take == 0ull) {
            ctx->hit = true;
            ctx->failClosed = true;
            ctx->fcDetail = 0xD300u;
            return true;
        }
        // Burst-copy up to 512 B (128 dwords) from WC mapping into L1 stack buffer
        // using 64-bit loads when 8-byte aligned to avoid per-dword uncached WC stalls.
        const uintptr_t srcAddr = slot->base + static_cast<uintptr_t>(relOff);
        uint32_t dwsLeft = static_cast<uint32_t>(take >> 2);
        uintptr_t p = srcAddr;
        while (dwsLeft > 0u) {
            const uint32_t chunkDw = (dwsLeft > 128u) ? 128u : dwsLeft;
            uint32_t di = 0u;
            if ((p & 7u) != 0u && chunkDw > 0u) {
                burstBuf[0] = *reinterpret_cast<const uint32_t *>(p);
                p += 4u;
                di = 1u;
            }
            while (di + 2u <= chunkDw) {
                const uint64_t q = *reinterpret_cast<const uint64_t *>(p);
                burstBuf[di] = static_cast<uint32_t>(q);
                burstBuf[di + 1u] = static_cast<uint32_t>(q >> 32);
                p += 8u;
                di += 2u;
            }
            if (di < chunkDw) {
                burstBuf[di] = *reinterpret_cast<const uint32_t *>(p);
                p += 4u;
            }
            if (tb376fcA825Pm4ScanFeed(ctx, burstBuf, chunkDw)) {
                return true;
            }
            dwsLeft -= chunkDw;
        }
        curOff += take;
        remBytes -= take;
    }
    return tb376fcA825Pm4ScanFinishStream(ctx);
}

static void a825RecordDpuLatchScanResult(uint64_t t0Us, uint32_t kind) {
    const uint64_t nowUs = a825NowUs();
    const uint32_t dtUs = (nowUs > t0Us)
        ? static_cast<uint32_t>(((nowUs - t0Us) > UINT32_MAX) ? UINT32_MAX : (nowUs - t0Us)) : 0u;
    uint32_t prevMax = __atomic_load_n(&gA825DpuLatchScanMaxUs, __ATOMIC_RELAXED);
    while (dtUs > prevMax && !__atomic_compare_exchange_n(
        &gA825DpuLatchScanMaxUs, &prevMax, dtUs, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
    uint32_t h = 0u, s = 0u, f = 0u;
    if (kind == 1u) {
        h = __atomic_add_fetch(&gA825DpuLatchHits, 1u, __ATOMIC_RELAXED);
        s = __atomic_load_n(&gA825DpuLatchSkips, __ATOMIC_RELAXED);
        f = __atomic_load_n(&gA825DpuLatchFailClosed, __ATOMIC_RELAXED);
    } else if (kind == 2u) {
        h = __atomic_load_n(&gA825DpuLatchHits, __ATOMIC_RELAXED);
        s = __atomic_add_fetch(&gA825DpuLatchSkips, 1u, __ATOMIC_RELAXED);
        f = __atomic_load_n(&gA825DpuLatchFailClosed, __ATOMIC_RELAXED);
    } else {
        h = __atomic_load_n(&gA825DpuLatchHits, __ATOMIC_RELAXED);
        s = __atomic_load_n(&gA825DpuLatchSkips, __ATOMIC_RELAXED);
        f = __atomic_add_fetch(&gA825DpuLatchFailClosed, 1u, __ATOMIC_RELAXED);
    }
    const uint32_t total = h + s + f;
    if (total <= 4u || (total & 255u) == 0u) {
        IOLog("[tb376fc-dpu-latch-guard] scan#%u waits=%u hits=%u skips=%u fc=%u(0x%x) to=%u max=%uus scanMax=%uus\n",
              total,
              __atomic_load_n(&gA825DpuLatchWaits, __ATOMIC_RELAXED),
              h, s, f,
              __atomic_load_n(&gA825DpuLatchLastFcCode, __ATOMIC_RELAXED),
              __atomic_load_n(&gA825DpuLatchTimeouts, __ATOMIC_RELAXED),
              __atomic_load_n(&gA825DpuLatchMaxWaitUs, __ATOMIC_RELAXED),
              __atomic_load_n(&gA825DpuLatchScanMaxUs, __ATOMIC_RELAXED));
    }
}

static bool a825SubmitMayTargetShownSurface(
    uint32_t ownerClientId,
    const Tb376fcA825IbDesc *ibs,
    uint32_t count,
    uint64_t shownPa0) {
    const uint64_t t0Us = a825NowUs();
    if (shownPa0 == 0ull || !ibs || count == 0u ||
        count > kA825Pm4ScanMaxIb1Ibs || !gA825.lock || !gA825.bos) {
        __atomic_store_n(&gA825DpuLatchLastFcCode, 0x010000u | (count & 0xFFFFu), __ATOMIC_RELAXED);
        a825RecordDpuLatchScanResult(t0Us, 3u);
        return true;
    }
    struct BoundIb {
        IOMemoryDescriptor *desc;
        uint64_t boOff;
        uint32_t dwords;
    };
    Tb376fcA825IovaRange targets[kA825Pm4ScanMaxTargets] A825_UNINIT;
    uint32_t targetCount = 0u;
    Tb376fcA825Pm4ScanCtx scanCtx A825_UNINIT;
    A825Pm4MapCache mapCache A825_UNINIT;
    mapCache.init();

    {
        BoundIb boundIb1[kA825Pm4ScanMaxIb1Ibs] A825_UNINIT;
        uint32_t boundIb1Count = 0u;
        uint32_t totalIb1Dwords = 0u;
        bool snapOk = true;

        IOLockLock(gA825.lock);
        if (!gA825.started) {
            IOLockUnlock(gA825.lock);
            return false;
        }
        auto recordTarget = [&](const A825BoSlot &s) {
            if (!s.inUse || !s.mapped || s.pa0 != shownPa0 || s.iova == 0ull || s.bytes == 0ull) return;
            if (s.iova > UINT64_MAX - s.bytes) return;
            const uint64_t hi = s.iova + s.bytes;
            for (uint32_t t = 0u; t < targetCount; ++t) {
                if (targets[t].lo == s.iova && targets[t].hi == hi) return;
            }
            if (targetCount < kA825Pm4ScanMaxTargets) {
                targets[targetCount].lo = s.iova;
                targets[targetCount].hi = hi;
                targets[targetCount].hi32Lo = 0u;
                targets[targetCount].hi32Hi = 0u;
                ++targetCount;
            }
        };
        if (gA825.impIdx) {
            for (uint32_t ii = 0u; ii < gA825.impCount; ++ii) {
                const uint32_t ix = gA825.impIdx[ii];
                if (ix < kV8MaxBos) recordTarget(gA825.bos[ix]);
            }
        }
        if (targetCount == 0u) {
            for (uint32_t ix = 0u; ix < kV8MaxBos; ++ix) {
                recordTarget(gA825.bos[ix]);
            }
        }
        if (targetCount == 0u) {
            snapOk = false;
        } else {
            for (uint32_t i = 0u; i < count; ++i) {
                if (ibs[i].dwords == 0u || ibs[i].dwords > kA825Pm4ScanMaxIb1Dwords ||
                    totalIb1Dwords > kA825Pm4ScanMaxIb1Dwords - ibs[i].dwords ||
                    (ibs[i].iova & 3ull) != 0ull || ibs[i].handle == 0ull) {
                    snapOk = false;
                    break;
                }
                const int ix = findBoIdxForClientLocked(ibs[i].handle, ownerClientId);
                if (ix < 0 || !gA825.bos[ix].mapped || !gA825.bos[ix].desc) {
                    snapOk = false;
                    break;
                }
                const A825BoSlot &b = gA825.bos[ix];
                const uint64_t ibBytes = static_cast<uint64_t>(ibs[i].dwords) * 4ull;
                if (ibs[i].iova < b.iova || (ibs[i].iova - b.iova) > b.bytes ||
                    ibBytes > b.bytes - (ibs[i].iova - b.iova)) {
                    snapOk = false;
                    break;
                }
                b.desc->retain();
                boundIb1[boundIb1Count++] = { b.desc, ibs[i].iova - b.iova, ibs[i].dwords };
                totalIb1Dwords += ibs[i].dwords;
            }
        }
        IOLockUnlock(gA825.lock);

        if (!snapOk) {
            for (uint32_t i = 0u; i < boundIb1Count; ++i) boundIb1[i].desc->release();
            __atomic_store_n(&gA825DpuLatchLastFcCode,
                             (targetCount == 0u) ? 0x020000u : (0x020100u | (count & 0xFFu)),
                             __ATOMIC_RELAXED);
            a825RecordDpuLatchScanResult(t0Us, 3u);
            return true;
        }

        tb376fcA825Pm4ScanInit(&scanCtx, targets, targetCount, /*allowChildIbs=*/true);
        for (uint32_t i = 0u; i < boundIb1Count; ++i) {
            if (!scanCtx.hit) {
                tb376fcA825Pm4ScanResetStream(&scanCtx, /*allowChildIbs=*/true);
                (void)a825ScanDescRangeForPm4(
                    boundIb1[i].desc, boundIb1[i].boOff, boundIb1[i].dwords, &scanCtx, &mapCache);
            }
            boundIb1[i].desc->release();
        }
    }

    if (scanCtx.hit) {
        mapCache.reset();
        if (scanCtx.failClosed) {
            __atomic_store_n(&gA825DpuLatchLastFcCode, 0x030000u | scanCtx.fcDetail, __ATOMIC_RELAXED);
        }
        a825RecordDpuLatchScanResult(t0Us, scanCtx.failClosed ? 3u : 1u);
        return true;
    }
    if (__atomic_load_n(&gA825DpuLatchPending, __ATOMIC_ACQUIRE) == 0u) {
        mapCache.reset();
        a825RecordDpuLatchScanResult(t0Us, 2u);
        return false;
    }

    if (scanCtx.childCount > 0u) {
        BoundIb boundIb2[kA825Pm4ScanMaxChildIbs] A825_UNINIT;
        uint32_t boundIb2Count = 0u;
        uint32_t totalIb2Dwords = 0u;
        bool ib2SnapOk = true;

        IOLockLock(gA825.lock);
        if (!gA825.started) {
            IOLockUnlock(gA825.lock);
            mapCache.reset();
            return false;
        }
        if (!gA825.mappedRanges) {
            ib2SnapOk = false;
        } else {
            for (uint32_t c = 0u; c < scanCtx.childCount; ++c) {
                const uint64_t ciova = scanCtx.childIbs[c].iova;
                const uint32_t cdw = scanCtx.childIbs[c].dwords;
                if (cdw == 0u || cdw > kA825Pm4ScanMaxIb2Dwords ||
                    totalIb2Dwords > kA825Pm4ScanMaxIb2Dwords - cdw ||
                    (ciova & 3ull) != 0ull) {
                    ib2SnapOk = false;
                    break;
                }
                const uint64_t cbytes = static_cast<uint64_t>(cdw) * 4ull;
                if (ciova > UINT64_MAX - cbytes) {
                    ib2SnapOk = false;
                    break;
                }
                int foundIx = -1;
                for (uint32_t mi = 0u; mi < gA825.mappedCount; ++mi) {
                    const A825MappedRange &mr = gA825.mappedRanges[mi];
                    if (mr.cid == ownerClientId && ciova >= mr.lo && (ciova + cbytes) <= mr.hi &&
                        mr.boIdx < kV8MaxBos) {
                        const A825BoSlot &b = gA825.bos[mr.boIdx];
                        if (b.inUse && b.mapped && b.desc &&
                            ciova >= b.iova && (ciova - b.iova) <= b.bytes &&
                            cbytes <= b.bytes - (ciova - b.iova)) {
                            foundIx = static_cast<int>(mr.boIdx);
                            break;
                        }
                    }
                }
                if (foundIx < 0) {
                    ib2SnapOk = false;
                    break;
                }
                const A825BoSlot &b = gA825.bos[foundIx];
                b.desc->retain();
                boundIb2[boundIb2Count++] = { b.desc, ciova - b.iova, cdw };
                totalIb2Dwords += cdw;
            }
        }
        IOLockUnlock(gA825.lock);

        if (!ib2SnapOk) {
            mapCache.reset();
            for (uint32_t c = 0u; c < boundIb2Count; ++c) boundIb2[c].desc->release();
            __atomic_store_n(&gA825DpuLatchLastFcCode, 0x040000u | (scanCtx.childCount & 0xFFFFu), __ATOMIC_RELAXED);
            a825RecordDpuLatchScanResult(t0Us, 3u);
            return true;
        }
        for (uint32_t c = 0u; c < boundIb2Count; ++c) {
            if (!scanCtx.hit && __atomic_load_n(&gA825DpuLatchPending, __ATOMIC_ACQUIRE) != 0u) {
                tb376fcA825Pm4ScanResetStream(&scanCtx, /*allowChildIbs=*/false);
                (void)a825ScanDescRangeForPm4(
                    boundIb2[c].desc, boundIb2[c].boOff, boundIb2[c].dwords, &scanCtx, &mapCache);
            }
            boundIb2[c].desc->release();
        }
        if (scanCtx.hit) {
            mapCache.reset();
            if (scanCtx.failClosed) {
                __atomic_store_n(&gA825DpuLatchLastFcCode, 0x050000u | scanCtx.fcDetail, __ATOMIC_RELAXED);
            }
            a825RecordDpuLatchScanResult(t0Us, scanCtx.failClosed ? 3u : 1u);
            return true;
        }
    }

    mapCache.reset();
    a825RecordDpuLatchScanResult(t0Us, 2u);
    return false;
}

static void a825WaitDpuLatchCleared(uint32_t targetEpoch) {
    IOLock *lk = a825EnsureDpuLatchLock();
    if (!lk) return;
    const uint64_t t0 = a825NowUs();
    IOLockLock(lk);
    bool waited = false;
    bool timedOut = false;
    while (tb376fcA825DpuLatchGuardShouldWait(
               __atomic_load_n(&gA825DpuLatchGuardOn, __ATOMIC_RELAXED) != 0u,
               true,
               1u,
               __atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE),
               (__atomic_load_n(&gA825DpuLatchPending, __ATOMIC_ACQUIRE) != 0u) &&
                   (__atomic_load_n(&gA825DpuLatchEpoch, __ATOMIC_ACQUIRE) == targetEpoch))) {
        const uint64_t now = a825NowUs();
        const uint32_t remUs = tb376fcA825DpuLatchGuardRemainingUs(t0, now, kA825DpuLatchGuardMaxWaitUs);
        if (remUs == 0u) {
            timedOut = true;
            break;
        }
        waited = true;
        uint64_t dl = 0ull;
        clock_interval_to_deadline(remUs, kMicrosecondScale, &dl);
        (void)IOLockSleepDeadline(lk, const_cast<uint32_t *>(&gA825DpuLatchPending), dl, THREAD_UNINT);
    }
    IOLockUnlock(lk);
    if (waited) {
        const uint64_t now = a825NowUs();
        const uint32_t dtUs = (now > t0)
            ? static_cast<uint32_t>(((now - t0) > UINT32_MAX) ? UINT32_MAX : (now - t0)) : 0u;
        const uint32_t wCnt = __atomic_add_fetch(&gA825DpuLatchWaits, 1u, __ATOMIC_RELAXED);
        if (timedOut) {
            __atomic_fetch_add(&gA825DpuLatchTimeouts, 1u, __ATOMIC_RELAXED);
        }
        uint32_t prevMax = __atomic_load_n(&gA825DpuLatchMaxWaitUs, __ATOMIC_RELAXED);
        while (dtUs > prevMax && !__atomic_compare_exchange_n(
            &gA825DpuLatchMaxWaitUs, &prevMax, dtUs, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
        if (wCnt <= 4u || (wCnt & 255u) == 0u) {
            IOLog("[tb376fc-dpu-latch-guard] waits=%u hits=%u skips=%u fc=%u(0x%x) to=%u max=%uus\n",
                  wCnt,
                  __atomic_load_n(&gA825DpuLatchHits, __ATOMIC_RELAXED),
                  __atomic_load_n(&gA825DpuLatchSkips, __ATOMIC_RELAXED),
                  __atomic_load_n(&gA825DpuLatchFailClosed, __ATOMIC_RELAXED),
                  __atomic_load_n(&gA825DpuLatchLastFcCode, __ATOMIC_RELAXED),
                  __atomic_load_n(&gA825DpuLatchTimeouts, __ATOMIC_RELAXED),
                  __atomic_load_n(&gA825DpuLatchMaxWaitUs, __ATOMIC_RELAXED));
        }
    }
}

void a825ReapGraveyard(bool forceAll) {
    if (!gA825.lock || !gA825.grave) return;
    if (forceAll) {
        uint32_t maxF = 0u;
        IOLockLock(gA825.lock);
        for (uint32_t i = 0u; i < gA825.graveCount; ++i) {
            const uint32_t rf = gA825.grave[i].retireFence;
            if (maxF == 0u || static_cast<int32_t>(rf - maxF) > 0) maxF = rf;
        }
        IOLockUnlock(gA825.lock);
        if (maxF != 0u && gA825.started) (void)tb376fc_a825_wait_fence(maxF, 1500u, nullptr);
    }
    for (;;) {
        IOMemoryDescriptor *toFree[64] A825_UNINIT;
        uint32_t reaped = 0u;
        IOLockLock(gA825.lock);
        if (gA825.graveCount == 0u) { IOLockUnlock(gA825.lock); return; }
        const uint32_t obs = readObservedFenceLocked();
        uint32_t i = 0u;
        while (i < gA825.graveCount && reaped < 64u) {
            const A825GraveEntry &ge = gA825.grave[i];
            if (tb376fcA825GraveEntryCanReap(gA825.started, obs, ge.retireFence, ge.desc != nullptr)) {
                if (gA825.started && gA825.cb0Ok && ge.bytes > 0ull) {
                    a825PtUnmapRange4k(gA825.gfxL0, ge.iova, static_cast<size_t>(ge.bytes));
                }
                toFree[reaped++] = ge.desc;
                if (gA825.graveBytes >= ge.bytes) gA825.graveBytes -= ge.bytes;
                else gA825.graveBytes = 0ull;
                gA825.grave[i] = gA825.grave[--gA825.graveCount];
            } else {
                ++i;
            }
        }
        if (reaped > 0u && gA825.started && gA825.cb0Ok) {
            a825SmmuTlbSyncCb0();
        }
        IOLockUnlock(gA825.lock);
        if (reaped == 0u) return;
        __atomic_fetch_add(&gA825.wGraveReap, reaped, __ATOMIC_RELAXED);
        for (uint32_t k = 0u; k < reaped; ++k) {
            if (toFree[k]) {
                (void)toFree[k]->complete();
                toFree[k]->release();
            }
        }
        if (reaped < 64u) return;
    }
}

int a825BoDetachForClientEx(uint64_t handle, uint32_t ownerClientId, IOMemoryDescriptor **outDesc, A825BoDeferred *outDef) {
    if (outDesc) *outDesc = nullptr;
    if (outDef) tb376fcA825ZeroBytes(outDef, sizeof(*outDef));
    if (!gA825.lock) return -1;
    if (gA825.grave && gA825.graveCount > 0u) a825ReapGraveyard(false);
    IOLockLock(gA825.lock);
    int ix = findBoIdxForClientLocked(handle, ownerClientId);
    if (ix < 0) { IOLockUnlock(gA825.lock); return -2; }
    auto calcLastFenceLocked = [&]() -> uint32_t {
        if (!gA825.started || gA825.nextFence <= 1u) return 0u;
        const uint32_t cLast = (ownerClientId != 0u && ownerClientId <= kV8MaxClients)
            ? __atomic_load_n(&gA825.clientLastFence[ownerClientId], __ATOMIC_ACQUIRE)
            : 0u;
        return cLast ? cLast : (gA825.nextFence - 1u);
    };
    uint32_t fencePasses = 0u;
    uint32_t cleanWaits = 0u;
    for (;;) {
        if (gA825.bos[ix].mapped) {
            uint32_t lastF = calcLastFenceLocked();
            if (tb376fcA825FenceNeedsWait(readObservedFenceLocked(), lastF)) {
                const uint32_t poolFreeKiB = __atomic_load_n(&native_adreno_pool_state[2], __ATOMIC_RELAXED);
                const bool lowPool = (poolFreeKiB < (512u << 10));
                const bool skipDeferBigPool = (lowPool && gA825.bos[ix].isPool && (gA825.bos[ix].bytes >= (8ull << 20))) ||
                                              (gA825.bos[ix].isPageable && (gA825.bos[ix].bytes >= kA825OverflowMinBytes));
                if (gA825.asyncFree && gA825.grave && !skipDeferBigPool &&
                    gA825.bos[ix].busyClean == 0u && !gA825.bos[ix].cacheableDram) {
                    const uint64_t graveByteCap = lowPool ? (16ull << 20) : (256ull << 20);
                    const uint32_t graveCntCap = lowPool ? 16u : kA825MaxGrave;
                    if (gA825.graveCount >= graveCntCap || gA825.graveBytes >= graveByteCap) {
                        IOLockUnlock(gA825.lock);
                        __atomic_fetch_add(&gA825.wGraveForce, 1u, __ATOMIC_RELAXED);
                        a825ReapGraveyard(true);
                        IOLockLock(gA825.lock);
                        ix = findBoIdxForClientLocked(handle, ownerClientId);
                        if (ix < 0) { IOLockUnlock(gA825.lock); return -2; }
                        lastF = calcLastFenceLocked();
                        if (!gA825.bos[ix].mapped || !tb376fcA825FenceNeedsWait(readObservedFenceLocked(), lastF)) {
                            continue;
                        }
                    }
                    if (gA825.graveCount < kA825MaxGrave && gA825.bos[ix].mapped &&
                        gA825.bos[ix].busyClean == 0u && !gA825.bos[ix].cacheableDram) {
                        A825BoSlot &s = gA825.bos[ix];
                        IOMemoryDescriptor *d = s.desc;
                        const uint64_t sIova = s.iova;
                        const uint64_t sBytes = s.bytes;
                        if (s.ownerClientId <= kV8MaxClients) {
                            if (s.isPool) {
                                if (gA825.clientPoolCount[s.ownerClientId] > 0u) gA825.clientPoolCount[s.ownerClientId]--;
                                if (gA825.clientPoolBytes[s.ownerClientId] >= s.bytes) gA825.clientPoolBytes[s.ownerClientId] -= s.bytes;
                                else gA825.clientPoolBytes[s.ownerClientId] = 0ull;
                            } else if (s.isImport) {
                                if (gA825.clientImpCount[s.ownerClientId] > 0u) gA825.clientImpCount[s.ownerClientId]--;
                                if (gA825.clientImpBytes[s.ownerClientId] >= s.bytes) gA825.clientImpBytes[s.ownerClientId] -= s.bytes;
                                else gA825.clientImpBytes[s.ownerClientId] = 0ull;
                            }
                        }
                        a825MappedListRemoveLocked(static_cast<uint32_t>(ix));
                        a825ImpListRemoveLocked(static_cast<uint32_t>(ix));
                        tb376fcA825ZeroBytes(&s, sizeof(s));
                        if (d && outDef && outDesc) {
                            // Reserve the graveyard IOVA slot BEFORE unlocking so concurrent BoMap
                            // always sees the overlap while caller runs teardownDescriptorMappings(d).
                            // desc stays nullptr until a825BoCommitDeferred() so a825ReapGraveyard
                            // cannot complete() d while a client CPU mapping is still open.
                            uint32_t tok = ++gA825.graveTokenSeq;
                            if (tok == 0u) tok = ++gA825.graveTokenSeq;
                            gA825.grave[gA825.graveCount++] = { nullptr, sIova, sBytes, lastF, tok };
                            gA825.graveBytes += sBytes;
                            __atomic_fetch_add(&gA825.wGraveDef, 1u, __ATOMIC_RELAXED);
                            outDef->kind       = kA825BoDeferGraveyard;
                            outDef->fence      = lastF;
                            outDef->graveToken = tok;
                            outDef->sessionGen = gA825.sessionGen;
                            outDef->iova       = sIova;
                            outDef->bytes      = sBytes;
                            *outDesc = d;
                        } else {
                            gA825.grave[gA825.graveCount++] = { d, sIova, sBytes, lastF, 0u };
                            gA825.graveBytes += sBytes;
                            __atomic_fetch_add(&gA825.wGraveDef, 1u, __ATOMIC_RELAXED);
                            if (outDesc && d) { d->retain(); *outDesc = d; }
                        }
                        IOLockUnlock(gA825.lock);
                        return 1;
                    }
                }
                if (fencePasses >= 4u) { IOLockUnlock(gA825.lock); return -9; }
                ++fencePasses;
                IOLockUnlock(gA825.lock);
                if (!a825SilentWaitFence(lastF, skipDeferBigPool ? 50u : 15u)) return -9;
                IOLockLock(gA825.lock);
                ix = findBoIdxForClientLocked(handle, ownerClientId);
                if (ix < 0) { IOLockUnlock(gA825.lock); return -2; }
                continue;
            }
        }
        if (gA825.bos[ix].busyClean > 0u) {
            if (cleanWaits >= 500u) { IOLockUnlock(gA825.lock); return -9; }
            ++cleanWaits;
            IOLockUnlock(gA825.lock);
            IODelay(50);
            IOLockLock(gA825.lock);
            ix = findBoIdxForClientLocked(handle, ownerClientId);
            if (ix < 0) { IOLockUnlock(gA825.lock); return -2; }
            continue;
        }
        break;
    }
    if (gA825.bos[ix].mapped) {
        a825MappedListRemoveLocked(static_cast<uint32_t>(ix));
        a825PtUnmapRange4k(gA825.gfxL0, gA825.bos[ix].iova, static_cast<size_t>(gA825.bos[ix].bytes));
        a825SmmuTlbSyncCb0();
    }
    IOMemoryDescriptor *d = gA825.bos[ix].desc;
    const bool needAcq = gA825.bos[ix].cacheableDram && gA825.bos[ix].pendFence != 0u;
    const uint64_t acqBytes = gA825.bos[ix].bytes;
    bool parkedOvf = false;
    bool deferOvf = false;
    {
        const A825BoSlot &s = gA825.bos[ix];
        if (s.ownerClientId <= kV8MaxClients) {
            if (s.isPool) {
                if (gA825.clientPoolCount[s.ownerClientId] > 0u) gA825.clientPoolCount[s.ownerClientId]--;
                if (gA825.clientPoolBytes[s.ownerClientId] >= s.bytes) gA825.clientPoolBytes[s.ownerClientId] -= s.bytes;
                else gA825.clientPoolBytes[s.ownerClientId] = 0ull;
            } else if (s.isImport) {
                if (gA825.clientImpCount[s.ownerClientId] > 0u) gA825.clientImpCount[s.ownerClientId]--;
                if (gA825.clientImpBytes[s.ownerClientId] >= s.bytes) gA825.clientImpBytes[s.ownerClientId] -= s.bytes;
                else gA825.clientImpBytes[s.ownerClientId] = 0ull;
            }
        }
        // Park [16 MiB, 128 MiB] pageable-wc BOs (<= 8 slots, <= 512 MiB total) as clean=false
        // and wake bg scrubber. When outDef is provided, defer publication to a825BoCommitDeferred()
        // so caller tears down client CPU mappings BEFORE another thread can recycle or scrub d!
        if (d && s.isPageable && !s.isImport && !needAcq &&
            s.ownerClientId != 0u && s.ownerClientId <= kV8MaxClients &&
            tb376fcA825CanParkOverflow(s.bytes, gA825.ovfCount, gA825.ovfBytes)) {
            const uint32_t cPid = gA825.clientOwnerPid[s.ownerClientId];
            if (cPid != 0u) {
                const uint16_t sp16 = (s.spanCount > 0xFFFFu) ? 0xFFFFu : static_cast<uint16_t>(s.spanCount);
                if (outDef && outDesc) {
                    outDef->kind          = kA825BoDeferOverflow;
                    outDef->spanCount     = sp16;
                    outDef->ownerClientId = static_cast<uint16_t>(s.ownerClientId);
                    outDef->ownerPid      = cPid;
                    outDef->sessionGen    = gA825.sessionGen;
                    outDef->bytes         = s.bytes;
                    deferOvf = true;
                } else {
                    for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
                        if (!gA825.ovf[oi].desc) {
                            const uint64_t parkNs = a825NowNs();
                            gA825.ovf[oi] = {
                                d, parkNs, static_cast<uint32_t>(s.bytes), cPid,
                                sp16, static_cast<uint16_t>(s.ownerClientId),
                                false, false, false
                            };
                            gA825.ovfCount++;
                            gA825.ovfBytes += s.bytes;
                            parkedOvf = true;
                            if (outDesc) { d->retain(); *outDesc = d; }
                            break;
                        }
                    }
                }
            }
        }
    }
    a825CacheListRemoveLocked(static_cast<uint32_t>(ix));
    a825ImpListRemoveLocked(static_cast<uint32_t>(ix));
    tb376fcA825ZeroBytes(&gA825.bos[ix], sizeof(gA825.bos[ix]));
    IOLockUnlock(gA825.lock);
    if (deferOvf) {
        *outDesc = d;
        return 1;
    }
    if (parkedOvf) {
        a825WakeScrubber();
        return 1;
    }
    if (needAcq && d) {
        const uint64_t t0 = mach_absolute_time();
        a825CleanInvPhysDesc(d, acqBytes, true);
        a825NoteClean(acqBytes, t0);
        __atomic_fetch_add(&gA825.perfAcq, 1u, __ATOMIC_RELAXED);
    }
    if (outDesc) *outDesc = d;
    else if (d) { (void)d->complete(); d->release(); }
    return 0;
}

void a825BoCommitDeferred(IOMemoryDescriptor *d, const A825BoDeferred *def) {
    if (!d) return;
    if (!def || def->kind == kA825BoDeferNone || !gA825.lock) {
        (void)d->complete();
        d->release();
        return;
    }
    if (def->kind == kA825BoDeferGraveyard) {
        auto findReservedLocked = [&]() -> int {
            if (!gA825.grave || def->graveToken == 0u) return -1;
            for (uint32_t gi = 0u; gi < gA825.graveCount; ++gi) {
                if (gA825.grave[gi].desc == nullptr && gA825.grave[gi].token == def->graveToken) {
                    return static_cast<int>(gi);
                }
            }
            return -1;
        };
        bool didReap = false;
        bool didWait = false;
        IOLockLock(gA825.lock);
        for (;;) {
            const int rIdx = findReservedLocked();
            const bool needsWait = gA825.started &&
                tb376fcA825FenceNeedsWait(readObservedFenceLocked(), def->fence);
            const uint32_t gCnt = gA825.grave ? gA825.graveCount : kA825MaxGrave;
            const A825GraveCommitAction act = tb376fcA825DecideGraveCommitForSession(
                gA825.started, gA825.sessionGen, def->sessionGen, def->graveToken,
                needsWait, (rIdx >= 0), gCnt, kA825MaxGrave, didReap, didWait);
            if (act == kA825GraveCommitCompleteOnly) {
                if (rIdx >= 0 && gA825.grave) {
                    const uint64_t rBytes = gA825.grave[rIdx].bytes;
                    if (gA825.graveBytes >= rBytes) gA825.graveBytes -= rBytes;
                    else gA825.graveBytes = 0ull;
                    gA825.grave[rIdx] = gA825.grave[--gA825.graveCount];
                }
                IOLockUnlock(gA825.lock);
                (void)d->complete();
                d->release();
                return;
            }
            if (act == kA825GraveCommitAttachReserved) {
                gA825.grave[rIdx].desc = d;
                IOLockUnlock(gA825.lock);
                return;
            }
            if (act == kA825GraveCommitInsertDirect) {
                gA825.grave[gA825.graveCount++] = { d, def->iova, def->bytes, def->fence, 0u };
                gA825.graveBytes += def->bytes;
                __atomic_fetch_add(&gA825.wGraveDef, 1u, __ATOMIC_RELAXED);
                IOLockUnlock(gA825.lock);
                return;
            }
            if (act == kA825GraveCommitReapAndRetry) {
                didReap = true;
                IOLockUnlock(gA825.lock);
                __atomic_fetch_add(&gA825.wGraveForce, 1u, __ATOMIC_RELAXED);
                a825ReapGraveyard(true);
                IOLockLock(gA825.lock);
                continue;
            }
            if (act == kA825GraveCommitWaitFullFence) {
                didWait = true;
                IOLockUnlock(gA825.lock);
                const int wRc = tb376fc_a825_wait_fence(def->fence, 1500u, nullptr);
                if (wRc != 0) {
                    a825ReapGraveyard(false);
                }
                IOLockLock(gA825.lock);
                continue;
            }
            if (act == kA825GraveCommitPinUnretired) {
                // Fence did NOT retire even after full wait and graveyard remains full:
                // NEVER unmap SMMU PTEs or release pages of a still-live GPU BO!
                IOLog("[tb376fc-a825-kmd] WARN: deferred BO iova=0x%llx fence=%u unretired after wait; pinning to avoid SMMU fault/UAF\n",
                      static_cast<unsigned long long>(def->iova), def->fence);
                IOLockUnlock(gA825.lock);
                return;
            }
            // kA825GraveCommitUnmapRelease: fence retired -> remove reserved slot, unmap PTEs, release d.
            if (rIdx >= 0 && gA825.grave) {
                const uint64_t rBytes = gA825.grave[rIdx].bytes;
                if (gA825.graveBytes >= rBytes) gA825.graveBytes -= rBytes;
                else gA825.graveBytes = 0ull;
                gA825.grave[rIdx] = gA825.grave[--gA825.graveCount];
            }
            if (gA825.started && gA825.ptBuf.virt && gA825.cb0Ok) {
                a825PtUnmapRange4k(gA825.gfxL0, def->iova, static_cast<size_t>(def->bytes));
                a825SmmuTlbSyncCb0();
            }
            IOLockUnlock(gA825.lock);
            (void)d->complete();
            d->release();
            return;
        }
    }
    if (def->kind == kA825BoDeferOverflow) {
        bool parked = false;
        IOLockLock(gA825.lock);
        if (gA825.started && def->sessionGen == gA825.sessionGen &&
            def->ownerClientId != 0u && def->ownerClientId <= kV8MaxClients &&
            gA825.clientOwnerPid[def->ownerClientId] == def->ownerPid &&
            tb376fcA825CanParkOverflow(def->bytes, gA825.ovfCount, gA825.ovfBytes)) {
            for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
                if (!gA825.ovf[oi].desc) {
                    const uint64_t parkNs = a825NowNs();
                    gA825.ovf[oi] = {
                        d, parkNs, static_cast<uint32_t>(def->bytes), def->ownerPid,
                        def->spanCount, def->ownerClientId,
                        false, false, false
                    };
                    gA825.ovfCount++;
                    gA825.ovfBytes += def->bytes;
                    parked = true;
                    break;
                }
            }
        }
        IOLockUnlock(gA825.lock);
        if (parked) {
            a825WakeScrubber();
            return;
        }
    }
    (void)d->complete();
    d->release();
}

int a825BoDetachForClient(uint64_t handle, uint32_t ownerClientId, IOMemoryDescriptor **outDesc) {
    return a825BoDetachForClientEx(handle, ownerClientId, outDesc, nullptr);
}

void a825OverflowDrainForClient(uint32_t ownerClientId) {
    if (ownerClientId == 0u || !gA825.lock) return;
    IOMemoryDescriptor *toFree[kA825MaxOverflow]{};
    uint32_t n = 0u;
    IOLockLock(gA825.lock);
    for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
        A825OverflowSlot &os = gA825.ovf[oi];
        if (os.desc && os.ownerClientId == ownerClientId) {
            if (os.scrubbing) {
                os.orphan = true;
                os.ownerClientId = 0u;
                os.ownerPid = 0u;
            } else {
                toFree[n++] = os.desc;
                if (gA825.ovfCount > 0u) gA825.ovfCount--;
                if (gA825.ovfBytes >= os.bytes) gA825.ovfBytes -= os.bytes;
                else gA825.ovfBytes = 0ull;
                tb376fcA825ZeroBytes(&os, sizeof(os));
            }
        }
    }
    IOLockUnlock(gA825.lock);
    for (uint32_t i = 0u; i < n; ++i) {
        if (toFree[i]) { (void)toFree[i]->complete(); toFree[i]->release(); }
    }
}

bool a825ScrubNextOverflowSlot(void) {
    if (!gA825.lock) return false;
    IOMemoryDescriptor *d = nullptr;
    uint64_t bytes = 0ull;
    int picked = -1;
    IOLockLock(gA825.lock);
    for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
        A825OverflowSlot &os = gA825.ovf[oi];
        if (os.desc && !os.clean && !os.scrubbing && !os.orphan) {
            os.scrubbing = true;
            d = os.desc;
            bytes = os.bytes;
            picked = static_cast<int>(oi);
            break;
        }
    }
    IOLockUnlock(gA825.lock);
    if (picked < 0 || !d) return false;

    const bool ok = a825ZeroDescWc(d, bytes);
    IOMemoryDescriptor *orphanDesc = nullptr;
    IOLockLock(gA825.lock);
    A825OverflowSlot &os = gA825.ovf[picked];
    os.scrubbing = false;
    if (os.orphan) {
        orphanDesc = os.desc;
        if (gA825.ovfCount > 0u) gA825.ovfCount--;
        if (gA825.ovfBytes >= os.bytes) gA825.ovfBytes -= os.bytes;
        else gA825.ovfBytes = 0ull;
        tb376fcA825ZeroBytes(&os, sizeof(os));
    } else if (ok) {
        os.clean = true;
        __atomic_fetch_add(&gA825.perfOvfBgZero, 1u, __ATOMIC_RELAXED);
    }
    IOLockUnlock(gA825.lock);
    if (orphanDesc) {
        (void)orphanDesc->complete();
        orphanDesc->release();
    }
    return ok;
}

void a825OverflowPrewarmForClient(uint32_t ownerClientId) {
    if (ownerClientId == 0u || ownerClientId > kV8MaxClients || !gA825.lock) return;
    const uint32_t cPid = __atomic_load_n(&gA825.clientOwnerPid[ownerClientId], __ATOMIC_ACQUIRE);
    if (cPid == 0u) return;
    static const uint64_t kPrewarmSizes[2] = { UINT64_C(0x4000000), UINT64_C(0x5000000) };  // 64 MiB + 80 MiB backboardd transients (144 MiB)
    uint32_t added = 0u;
    uint64_t addedBytes = 0ull;
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryMapperNone) |
                              static_cast<IOOptionBits>(kIOMemoryPageable) |
                              static_cast<IOOptionBits>(kIOMapWriteCombineCache);
    for (uint32_t si = 0u; si < 2u; ++si) {
        const uint64_t sz = kPrewarmSizes[si];
        // Skip if already present in cache for this client
        bool exists = false;
        IOLockLock(gA825.lock);
        for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
            if (gA825.ovf[oi].desc && gA825.ovf[oi].bytes == sz && gA825.ovf[oi].ownerClientId == ownerClientId) {
                exists = true;
                break;
            }
        }
        const bool room = (!exists && gA825.clientOwnerPid[ownerClientId] == cPid &&
                           tb376fcA825CanParkOverflow(sz, gA825.ovfCount, gA825.ovfBytes));
        IOLockUnlock(gA825.lock);
        if (!room) continue;
        IOBufferMemoryDescriptor *kd = IOBufferMemoryDescriptor::inTaskWithOptions(nullptr, opts, static_cast<vm_size_t>(sz), 4096u);
        if (!kd) continue;
        uint32_t spans = 0u;
        if (kd->prepare() != kIOReturnSuccess) { kd->release(); continue; }
        if (!validateDescPhys36(kd, sz, &spans)) { (void)kd->complete(); kd->release(); continue; }
        a825CleanInvPhysDesc(kd, sz, false);
        bool parked = false;
        IOLockLock(gA825.lock);
        if (gA825.clientOwnerPid[ownerClientId] == cPid &&
            tb376fcA825CanParkOverflow(sz, gA825.ovfCount, gA825.ovfBytes)) {
            for (uint32_t oi = 0u; oi < kA825MaxOverflow; ++oi) {
                if (!gA825.ovf[oi].desc) {
                    const uint64_t parkNs = a825NowNs();
                    const uint16_t sp16 = (spans > 0xFFFFu) ? 0xFFFFu : static_cast<uint16_t>(spans);
                    gA825.ovf[oi] = {
                        kd, parkNs, static_cast<uint32_t>(sz), cPid,
                        sp16, static_cast<uint16_t>(ownerClientId),
                        true, false, false
                    };
                    gA825.ovfCount++;
                    gA825.ovfBytes += sz;
                    parked = true;
                    break;
                }
            }
        }
        IOLockUnlock(gA825.lock);
        if (parked) {
            added++;
            addedBytes += sz;
        } else {
            (void)kd->complete();
            kd->release();
        }
    }
    if (added > 0u) {
        IOLog("[tb376fc-gpu-ovf] prewarmed cid=%u pid=%u slots=%u bytes=%lluMiB\n",
              ownerClientId, cPid, added, static_cast<unsigned long long>(addedBytes >> 20));
    }
}

bool a825BoDetachNextForClient(uint32_t ownerClientId, IOMemoryDescriptor **outDesc) {
    if (outDesc) *outDesc = nullptr;
    if (ownerClientId == 0u || !gA825.lock) return false;
    IOMemoryDescriptor *d = nullptr;
    IOLockLock(gA825.lock);
    for (uint32_t i = 0u; i < kV8MaxBos; ++i) {
        if (gA825.bos[i].inUse && gA825.bos[i].ownerClientId == ownerClientId) {
            const uint64_t hdl = gA825.bos[i].handle;
            for (uint32_t waitMs = 0u;
                 gA825.bos[i].inUse && gA825.bos[i].handle == hdl &&
                 gA825.bos[i].busyClean > 0u && waitMs < 5000u;
                 ++waitMs) {
                IOLockUnlock(gA825.lock);
                IOSleep(1);
                IOLockLock(gA825.lock);
            }
            if (!gA825.bos[i].inUse || gA825.bos[i].handle != hdl ||
                gA825.bos[i].ownerClientId != ownerClientId) {
                continue;
            }
            const bool stillBusyClean = (gA825.bos[i].busyClean > 0u);
            if (gA825.bos[i].mapped) {
                a825MappedListRemoveLocked(i);
                a825PtUnmapRange4k(gA825.gfxL0, gA825.bos[i].iova, static_cast<size_t>(gA825.bos[i].bytes));
                a825SmmuTlbSyncCb0();
            }
            if (!stillBusyClean) {
                d = gA825.bos[i].desc;
            }
            if (ownerClientId <= kV8MaxClients) {
                if (gA825.bos[i].isPool) {
                    if (gA825.clientPoolCount[ownerClientId] > 0u) gA825.clientPoolCount[ownerClientId]--;
                    if (gA825.clientPoolBytes[ownerClientId] >= gA825.bos[i].bytes) gA825.clientPoolBytes[ownerClientId] -= gA825.bos[i].bytes;
                    else gA825.clientPoolBytes[ownerClientId] = 0ull;
                } else if (gA825.bos[i].isImport) {
                    if (gA825.clientImpCount[ownerClientId] > 0u) gA825.clientImpCount[ownerClientId]--;
                    if (gA825.clientImpBytes[ownerClientId] >= gA825.bos[i].bytes) gA825.clientImpBytes[ownerClientId] -= gA825.bos[i].bytes;
                    else gA825.clientImpBytes[ownerClientId] = 0ull;
                }
            }
            a825CacheListRemoveLocked(i);
            a825ImpListRemoveLocked(i);
            tb376fcA825ZeroBytes(&gA825.bos[i], sizeof(gA825.bos[i]));
            if (stillBusyClean) {
                IOLog("[tb376fc-gpu-err] detachNext skip complete on busyClean BO cid=%u hdl=0x%llx\n",
                      ownerClientId, static_cast<unsigned long long>(hdl));
                continue;
            }
            break;
        }
    }
    IOLockUnlock(gA825.lock);
    if (!d) return false;
    if (outDesc) *outDesc = d;
    else { (void)d->complete(); d->release(); }
    return true;
}

void a825BoReleaseAllForClient(uint32_t ownerClientId) {
    IOMemoryDescriptor *d = nullptr;
    while (a825BoDetachNextForClient(ownerClientId, &d)) {
        if (d) { (void)d->complete(); d->release(); d = nullptr; }
    }
}

int a825BoQueryForClient(uint64_t handle, uint32_t ownerClientId, void **outDesc, void **outVirt, uint64_t *outBytes, uint64_t *outIova, uint32_t *outToken) {
    if (!gA825.lock) return -1;
    IOLockLock(gA825.lock);
    const int ix = findBoIdxForClientLocked(handle, ownerClientId);
    if (ix >= 0) {
        if (outDesc) *outDesc = gA825.bos[ix].desc;
        if (outVirt) {
            void *kv = nullptr;
            if (!gA825.bos[ix].isImport) {
                if (auto *b = OSDynamicCast(IOBufferMemoryDescriptor, gA825.bos[ix].desc)) kv = b->getBytesNoCopy();
            }
            *outVirt = kv;
        }
        if (outBytes) *outBytes = gA825.bos[ix].bytes;
        if (outIova) *outIova = gA825.bos[ix].mapped ? gA825.bos[ix].iova : 0ull;
        if (outToken) *outToken = gA825.bos[ix].token;
    }
    IOLockUnlock(gA825.lock);
    return (ix >= 0) ? 0 : -2;
}

int a825BoFindByTokenForClient(uint32_t token, uint32_t ownerClientId, void **outDesc, uint64_t *outBytes) {
    if (!gA825.lock || token == 0u || token > kV8MaxBos) return -1;
    IOLockLock(gA825.lock);
    const uint32_t ix = token - 1u;
    const bool ok = gA825.bos[ix].inUse && !gA825.bos[ix].isImport &&
                    gA825.bos[ix].token == token && gA825.bos[ix].ownerClientId == ownerClientId &&
                    gA825.bos[ix].desc;
    if (ok) { if (outDesc) *outDesc = gA825.bos[ix].desc; if (outBytes) *outBytes = gA825.bos[ix].bytes; }
    IOLockUnlock(gA825.lock);
    return ok ? 0 : -2;
}

int a825BoRetainByTokenForClient(uint32_t token, uint32_t ownerClientId, IOMemoryDescriptor **outDesc, uint64_t *outBytes) {
    if (!gA825.lock || !outDesc || token == 0u || token > kV8MaxBos) return -1;
    *outDesc = nullptr;
    IOLockLock(gA825.lock);
    const uint32_t ix = token - 1u;
    const bool ok = gA825.bos[ix].inUse && !gA825.bos[ix].isImport &&
                    gA825.bos[ix].token == token && gA825.bos[ix].ownerClientId == ownerClientId &&
                    gA825.bos[ix].desc;
    if (ok) {
        gA825.bos[ix].desc->retain();
        *outDesc = gA825.bos[ix].desc;
        if (outBytes) *outBytes = gA825.bos[ix].bytes;
    }
    IOLockUnlock(gA825.lock);
    return ok ? 0 : -2;
}

int a825BoSetMetaForClient(uint64_t handle, uint32_t ownerClientId, const void *data, uint32_t bytes) {
    if (!gA825.lock || bytes > 64u || (bytes > 0u && !data)) return -1;
    IOLockLock(gA825.lock);
    const int ix = findBoIdxForClientLocked(handle, ownerClientId);
    if (ix >= 0) { gA825.bos[ix].metaLen = bytes; if (bytes > 0u) tb376fcA825CopyBytes(gA825.bos[ix].meta, data, bytes); }
    IOLockUnlock(gA825.lock);
    return (ix >= 0) ? 0 : -2;
}

int a825BoGetMetaForClient(uint64_t handle, uint32_t ownerClientId, void *outData, uint32_t cap, uint32_t *outBytes) {
    if (!gA825.lock || !outBytes) return -1;
    IOLockLock(gA825.lock);
    const int ix = findBoIdxForClientLocked(handle, ownerClientId);
    int rc = -2;
    if (ix >= 0) {
        *outBytes = gA825.bos[ix].metaLen;
        if (gA825.bos[ix].metaLen > cap) rc = -3;
        else { if (gA825.bos[ix].metaLen > 0u && outData) tb376fcA825CopyBytes(outData, gA825.bos[ix].meta, gA825.bos[ix].metaLen); rc = 0; }
    }
    IOLockUnlock(gA825.lock);
    return rc;
}

void a825PublishClientImports(uint32_t ownerClientId) {
    if (gA825.lock && ownerClientId != 0u) a825MaintainClientImports(ownerClientId, false);
}

void a825AcquireClientImports(uint32_t ownerClientId) {
    if (gA825.lock && ownerClientId != 0u) a825MaintainClientImports(ownerClientId, true);
}

int a825CleanImportRangeForClient(
    void *task,
    uint32_t ownerClientId,
    uint64_t addr,
    uint64_t bytes,
    uint32_t flags,
    uint64_t *outCleanedBytes,
    uint32_t *outResultFlags) {
    if (outCleanedBytes) *outCleanedBytes = 0ull;
    if (outResultFlags) *outResultFlags = 0u;
    if (!gA825.lock || ownerClientId == 0u || ownerClientId > kV8MaxClients) return -1;

    if ((flags & kA825CleanFlagRegisterClient) != 0u) {
        __atomic_store_n(&gA825.clientPrecisionFlush[ownerClientId], true, __ATOMIC_RELEASE);
        if (addr == 0ull && bytes == 0ull) return 0;
    }

    uint64_t alignedAddr = 0ull, alignedBytes = 0ull;
    if (!tb376fcA825PageAlignRange(addr, bytes, kV8MaxBoBytes, &alignedAddr, &alignedBytes)) {
        return -2;
    }

    const bool invalidate = (flags & kA825CleanFlagInvalidate) != 0u;
    const bool isWrapped = (flags & kA825CleanFlagWrapped) != 0u;
    IOMemoryDescriptor *boDesc = nullptr;
    uint64_t boSubOff = 0ull;
    uint64_t matchedHandle = 0ull;
    int matchedIx = -1;
    bool boHit = false;
    bool boCacheable = false;

    IOLockLock(gA825.lock);
    if (gA825.impIdx) {
        for (uint32_t ii = 0u; ii < gA825.impCount; ++ii) {
            const uint32_t ix = gA825.impIdx[ii];
            A825BoSlot &s = gA825.bos[ix];
            if (!s.inUse || !s.isImport || !s.desc || s.ownerClientId != ownerClientId || s.userAddr == 0ull) continue;
            if (tb376fcA825MatchImportRange(s.userAddr, s.bytes, alignedAddr, alignedBytes, &boSubOff)) {
                boHit = true;
                boCacheable = s.hasCacheable;
                if (boCacheable) {
                    s.busyClean++;
                    s.desc->retain();
                    boDesc = s.desc;
                    matchedHandle = s.handle;
                    matchedIx = static_cast<int>(ix);
                }
                break;
            }
        }
    }
    IOLockUnlock(gA825.lock);

    if (boHit) {
        __atomic_fetch_add(&gA825.perfSeedBoHits, 1u, __ATOMIC_RELAXED);
        if (!tb376fcA825CleanImportBoHitNeedsFlush(boCacheable)) {
            __atomic_fetch_add(&gA825.perfSeedWcSkips, 1u, __ATOMIC_RELAXED);
            if (outResultFlags) *outResultFlags = kA825CleanResBoHit;
            return 0;
        }
        const uint64_t t0 = mach_absolute_time();
        const uint64_t cln = a825MaintPhysDescRange(boDesc, boSubOff, alignedBytes, true, invalidate);
        uint64_t ns = 0ull;
        absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
        IOLockLock(gA825.lock);
        if (matchedIx >= 0 && gA825.bos[matchedIx].inUse &&
            gA825.bos[matchedIx].handle == matchedHandle &&
            gA825.bos[matchedIx].busyClean > 0u) {
            gA825.bos[matchedIx].busyClean--;
        }
        IOLockUnlock(gA825.lock);
        boDesc->release();
        __atomic_fetch_add(&gA825.perfSeedCleans, 1u, __ATOMIC_RELAXED);
        if (invalidate) __atomic_fetch_add(&gA825.perfSeedInvCleans, 1u, __ATOMIC_RELAXED);
        if (isWrapped) __atomic_fetch_add(&gA825.perfSeedWrapped, 1u, __ATOMIC_RELAXED);
        __atomic_fetch_add(&gA825.perfSeedCleanBytes, cln, __ATOMIC_RELAXED);
        __atomic_fetch_add(&gA825.perfSeedCleanNs, ns, __ATOMIC_RELAXED);
        if (outCleanedBytes) *outCleanedBytes = cln;
        if (outResultFlags) *outResultFlags = kA825CleanResCacheable | kA825CleanResBoHit;
        return 0;
    }

    // Fallback: transient descriptor for owningTask_/current_task() if range wasn't matched in impIdx[]
    if (!task) return -3;
    IOMemoryDescriptor *d = IOMemoryDescriptor::withAddressRange(
        static_cast<mach_vm_address_t>(alignedAddr),
        static_cast<mach_vm_size_t>(alignedBytes),
        static_cast<IOOptionBits>(kIODirectionOut) | static_cast<IOOptionBits>(kIOMemoryMapperNone),
        static_cast<task_t>(task));
    if (!d) return -4;
    if (d->prepare() != kIOReturnSuccess) {
        d->release();
        return -5;
    }
    const bool hasCache = a825DescHasCacheableDram(d, alignedBytes);
    uint64_t cln = 0ull;
    if (hasCache) {
        const uint64_t t0 = mach_absolute_time();
        cln = a825MaintPhysDescRange(d, 0ull, alignedBytes, true, invalidate);
        uint64_t ns = 0ull;
        absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
        __atomic_fetch_add(&gA825.perfSeedCleans, 1u, __ATOMIC_RELAXED);
        if (invalidate) __atomic_fetch_add(&gA825.perfSeedInvCleans, 1u, __ATOMIC_RELAXED);
        if (isWrapped) __atomic_fetch_add(&gA825.perfSeedWrapped, 1u, __ATOMIC_RELAXED);
        __atomic_fetch_add(&gA825.perfSeedCleanBytes, cln, __ATOMIC_RELAXED);
        __atomic_fetch_add(&gA825.perfSeedCleanNs, ns, __ATOMIC_RELAXED);
    } else {
        __atomic_fetch_add(&gA825.perfSeedWcSkips, 1u, __ATOMIC_RELAXED);
    }
    (void)d->complete();
    d->release();
    if (outCleanedBytes) *outCleanedBytes = cln;
    if (outResultFlags) *outResultFlags = hasCache ? kA825CleanResCacheable : 0u;
    return 0;
}

void a825SchedInitMode(uint32_t mode) {
    A825SchedRuntime *rt = __atomic_load_n(&gA825.sched, __ATOMIC_ACQUIRE);
    if (!rt || !rt->lock) return;
    const uint32_t clamped = (mode > kA825SchedModeStrictTail) ? kA825SchedModeStrictTail : mode;
    IOLockLock(rt->lock);
    rt->sched.initForMode(clamped);
    __atomic_store_n(&rt->activeWork, (rt->slotWaiters > 0u) ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&rt->pendingSnapshot, 0u, __ATOMIC_RELEASE);
    IOLockWakeup(rt->lock, &rt->sched, false);
    IOLockUnlock(rt->lock);
}

void a825SchedNotifyFence(uint32_t observedFence) {
    A825SchedRuntime *rt = __atomic_load_n(&gA825.sched, __ATOMIC_ACQUIRE);
    if (!rt || !rt->lock) return;
    if (__atomic_load_n(&rt->activeWork, __ATOMIC_ACQUIRE) == 0u) return;
    IOLockLock(rt->lock);
    (void)rt->sched.retireFence(observedFence, a825NowUs());
    __atomic_store_n(&rt->activeWork,
                     (rt->sched.hasWork() || rt->slotWaiters > 0u) ? 1u : 0u,
                     __ATOMIC_RELEASE);
    __atomic_store_n(&rt->pendingSnapshot, rt->sched.queuedCount, __ATOMIC_RELEASE);
    if (rt->sched.queuedCount > 0u || rt->slotWaiters > 0u) {
        IOLockWakeup(rt->lock, &rt->sched, false);
    }
    IOLockUnlock(rt->lock);
}

void a825SchedResetAndWakeAll(uint32_t observedFence) {
    A825SchedRuntime *rt = __atomic_load_n(&gA825.sched, __ATOMIC_ACQUIRE);
    if (!rt || !rt->lock) return;
    IOLockLock(rt->lock);
    rt->sched.reset(observedFence);
    __atomic_store_n(&rt->activeWork, (rt->slotWaiters > 0u) ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&rt->pendingSnapshot, 0u, __ATOMIC_RELEASE);
    IOLockWakeup(rt->lock, &rt->sched, false);
    IOLockUnlock(rt->lock);
}

void a825SchedSetClientPriority(uint32_t clientId, uint32_t prioFg, uint32_t prioBg) {
    A825SchedRuntime *rt = __atomic_load_n(&gA825.sched, __ATOMIC_ACQUIRE);
    if (!rt || clientId == 0u || clientId > kV8MaxClients) return;
    __atomic_store_n(&rt->clientPrioFg[clientId], prioFg, __ATOMIC_RELAXED);
    __atomic_store_n(&rt->clientPrioBg[clientId], prioBg, __ATOMIC_RELAXED);
    __atomic_store_n(&rt->clientPrioSet[clientId], 1u, __ATOMIC_RELEASE);
}

void a825SchedClearClient(uint32_t clientId) {
    A825SchedRuntime *rt = __atomic_load_n(&gA825.sched, __ATOMIC_ACQUIRE);
    if (!rt || clientId == 0u || clientId > kV8MaxClients) return;
    __atomic_store_n(&rt->clientPrioSet[clientId], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&rt->clientPrioFg[clientId], kA825MetalPrioNormal, __ATOMIC_RELAXED);
    __atomic_store_n(&rt->clientPrioBg[clientId], kA825MetalPrioDisabled, __ATOMIC_RELAXED);
}

void a825SchedBoostForFenceWait(uint32_t callerClientId, int32_t callerGpuRole, uint32_t waitFence) {
    A825SchedRuntime *rt = __atomic_load_n(&gA825.sched, __ATOMIC_ACQUIRE);
    if (!rt || !rt->lock || waitFence == 0u) return;
    if (__atomic_load_n(&rt->activeWork, __ATOMIC_ACQUIRE) == 0u) return;
    const bool isComp = (callerClientId != 0u &&
                         callerClientId == __atomic_load_n(&gA825.compositorClientId, __ATOMIC_ACQUIRE));
    const uint8_t waiterTier = a825ClassifyClientTierUnlocked(callerClientId, isComp, callerGpuRole);
    if (waiterTier >= kA825SchedTierNormal) return;
    IOLockLock(rt->lock);
    const uint32_t boosted = rt->sched.boostForFenceWait(waitFence, waiterTier);
    if (boosted > 0u) {
        IOLockWakeup(rt->lock, &rt->sched, false);
    }
    IOLockUnlock(rt->lock);
}

void a825TryRetireStampsFromIrq(uint32_t obsFence) {
    if (__builtin_expect(tb376fcPerfTraceEnabled() == 0u, 1)) return;
    if (!gA825.lock || !__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE) || obsFence == 0u) return;
    if (IOLockTryLock(gA825.lock)) {
        if (gA825.started && gA825.gfxBuf.virt) {
            a825RetireStampsLocked(obsFence);
        }
        IOLockUnlock(gA825.lock);
    }
}

int a825SubmitIb1ForClientEx(
    uint32_t ownerClientId,
    uint64_t queueId,
    int32_t gpuRole,
    const Tb376fcA825IbDesc *ibs,
    uint32_t count,
    uint32_t *outFence) {
    if (!gA825.lock || !outFence || (count > 0u && !ibs)) return -1;
    const bool isCompSub = (ownerClientId != 0u &&
                            ownerClientId == __atomic_load_n(&gA825.compositorClientId, __ATOMIC_ACQUIRE));
    const uint32_t clientPid = (ownerClientId != 0u && ownerClientId <= kV8MaxClients)
        ? __atomic_load_n(&gA825.clientOwnerPid[ownerClientId], __ATOMIC_ACQUIRE) : 0u;
    A825SchedRuntime *schedRt = __atomic_load_n(&gA825.sched, __ATOMIC_ACQUIRE);
    const bool perfOn = (__builtin_expect(tb376fcPerfTraceEnabled() != 0u, 0) != 0);
    const uint8_t submitTier = a825ClassifyClientTierUnlocked(ownerClientId, isCompSub, gpuRole);

    if (perfOn) {
        const uint32_t obsSnap = (__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE) && gA825.gfxBuf.virt && gA825.scratch)
            ? readFenceFastUnlocked() : 0u;
        const uint32_t nextF = __atomic_load_n(&gA825.nextFence, __ATOMIC_ACQUIRE);
        const uint32_t lastF = (nextF > 1u) ? (nextF - 1u) : 0u;
        const uint32_t rbInflight = tb376fcA825FenceUnretired(obsSnap, lastF);
        const uint32_t swPend = schedRt ? __atomic_load_n(&schedRt->pendingSnapshot, __ATOMIC_RELAXED) : 0u;
        tb376fcPerfTraceRecord(
            kA825PerfEvtSubmitEnter,
            clientPid,
            tb376fcA825PackSubmitEnterFlags(a825CpuIdLow4(), isCompSub, submitTier),
            tb376fcA825PackSubmitEnterArg0(ownerClientId, isCompSub, submitTier),
            rbInflight + swPend,
            tb376fcA825PackSubmitEnterAux(swPend, rbInflight));
    }

    if (ownerClientId != 0u && __atomic_load_n(&gA825.cacheCount, __ATOMIC_RELAXED) > 0u) {
        a825MaintainClientImports(ownerClientId, false);
    }
    // Pre-compute submit IB complexity lock-free so heavy compositor/app Metal submits can wake
    // DCVS BEFORE taking gA825.lock and writing rbWptr (GMU ramps in parallel with RB0 encoding!).
    uint64_t preDwords = 0ull;
    if (count > 0u && ibs) {
        const uint32_t lim = (count > 128u) ? 128u : count;
        for (uint32_t ii = 0u; ii < lim; ++ii) preDwords += static_cast<uint64_t>(ibs[ii].dwords);
    }
    const bool preHeavyComp = isCompSub && count > 0u && tb376fcA825IsHeavyCompSubmit(true, count, preDwords);
    const bool preHeavyBg = (!isCompSub && ownerClientId != 0u && count > 0u) &&
                            tb376fcA825IsHeavyBgSubmit(count, preDwords);
    if (preHeavyComp && gA825.dcvsEnabled) {
        __atomic_store_n(&gA825.compHeavyHint, 1u, __ATOMIC_RELEASE);
        if (__atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED) < 10u) {
            a825WakeDcvs();
        }
    } else if (preHeavyBg && gA825.dcvsEnabled) {
        uint32_t prev = __atomic_load_n(&gA825.recentBbGpuMaxUs, __ATOMIC_RELAXED);
        while (kA825GovBgPreboostSeedUs > prev && !__atomic_compare_exchange_n(
            &gA825.recentBbGpuMaxUs, &prev, kA825GovBgPreboostSeedUs, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
        if (__atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED) < 8u) {
            a825WakeDcvs();
        }
    }
    // Camera-Active Compositor Submit Pacing (lock-free, BEFORE gA825.lock):
    // Track recent real-time camera/video submits (camPace==1 default, or any bg client when camPace==2);
    // while active within 250 ms, pace backboardd to <= 1 in-flight frame in RB0 (bounded 45 ms wait,
    // never fails submit on timeout) so 1.5 ms camera submits slip right between compositor frames
    // without needlessly serializing backboardd behind heavy Maps/Freeform/Notes/Photos app submits.
    // Kill-switch: tb376fc-gpu-cam-pace=0 (off), =1 (camera-scoped default), =2 (legacy all-bg).
    const uint8_t camPaceMode = __atomic_load_n(&gA825.camPaceEnabled, __ATOMIC_RELAXED);
    if (ownerClientId != 0u && !isCompSub && camPaceMode != 0u) {
        bool markCamActive = (camPaceMode >= 2u);
        if (!markCamActive && ownerClientId <= kV8MaxClients) {
            markCamActive = tb376fcA825IsCamPaceClient(gA825.clientProcName[ownerClientId]);
        }
        if (markCamActive) {
            __atomic_store_n(&gA825.lastBgSubmitNs, a825NowNs(), __ATOMIC_RELAXED);
        }
    } else if (isCompSub && count > 0u &&
               camPaceMode != 0u &&
               gA825.started && gA825.gfxBuf.virt && gA825.scratch) {
        const uint64_t lastBgNs = __atomic_load_n(&gA825.lastBgSubmitNs, __ATOMIC_RELAXED);
        if (lastBgNs != 0ull) {
            const uint32_t prevFence = __atomic_load_n(&gA825.compInFlightFence, __ATOMIC_ACQUIRE);
            const uint64_t nowNs = a825NowNs();
            if (prevFence != 0u && nowNs >= lastBgNs && (nowNs - lastBgNs) <= kA825CamPaceActiveWindowNs) {
                const uint32_t obsFence = readFenceFastUnlocked();
                if (tb376fcA825ShouldPaceCompSubmit(true, true, count, nowNs, lastBgNs, prevFence, obsFence)) {
                    (void)tb376fc_a825_wait_fence(prevFence, kA825CamPaceWaitTimeoutMs, nullptr);
                }
            }
        }
    }

    // DPU Early-Retire VBlank Latch Guard (runs strictly BEFORE schedRt->lock and gA825.lock):
    // When Mode 1..3 early-retire releases the previous front buffer before VBlank latch,
    // inspect compositor IB1/IB2 streams for references to the currently scanning-out
    // `shownPa0` GPU IOVA range (strictly fail-closed). Submits targeting the 3rd buffer
    // (S2) or offscreen passes proceed with 0.00 ms wait for full 120 Hz pipelining;
    // submits targeting `shown_surf` wait until latchTick() confirms hardware VBlank latch.
    const bool isCompForLatchGuard = isCompSub ||
        (ownerClientId != 0u && ownerClientId <= kV8MaxClients &&
         tb376fcA825SchedIsCompositorProc(gA825.clientProcName[ownerClientId]));
    for (uint32_t lgAttempt = 0u; lgAttempt < 2u; ++lgAttempt) {
        if (!tb376fcA825DpuLatchGuardShouldWait(
                __atomic_load_n(&gA825DpuLatchGuardOn, __ATOMIC_RELAXED) != 0u,
                isCompForLatchGuard,
                count,
                __atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE),
                __atomic_load_n(&gA825DpuLatchPending, __ATOMIC_ACQUIRE) != 0u)) {
            break;
        }
        const uint32_t snapEpoch = __atomic_load_n(&gA825DpuLatchEpoch, __ATOMIC_ACQUIRE);
        const uint64_t snapShownPa0 = __atomic_load_n(&gA825DpuLatchShownPa0, __ATOMIC_ACQUIRE);
        if (__atomic_load_n(&gA825DpuLatchPending, __ATOMIC_ACQUIRE) == 0u) {
            break;
        }
        if (lgAttempt == 1u ||
            a825SubmitMayTargetShownSurface(ownerClientId, ibs, count, snapShownPa0)) {
            a825WaitDpuLatchCleared(snapEpoch);
            break;
        }
        // Re-check epoch to close any flip->latch->flip ABA transition during scan.
        if (__atomic_load_n(&gA825DpuLatchPending, __ATOMIC_ACQUIRE) == 0u ||
            __atomic_load_n(&gA825DpuLatchEpoch, __ATOMIC_ACQUIRE) == snapEpoch) {
            break;
        }
    }

    // Dependency-preserving SW priority scheduler + inflight depth bounder
    // (runs strictly BEFORE gA825.lock; zero lock inversion, monotonic HW fences).
    uint32_t schedJobId = 0u;
    bool schedWaited = false;
    if (schedRt && schedRt->lock &&
        ownerClientId != 0u && count > 0u &&
        __atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE) && gA825.gfxBuf.virt && gA825.scratch) {
        Tb376fcA825SchedSubmitReq sreq A825_UNINIT;
        tb376fcA825SchedZeroBytes(&sreq, sizeof(sreq));
        sreq.clientId = ownerClientId;
        sreq.queueId = queueId;
        sreq.pid = clientPid;
        sreq.baseTier = submitTier;

        IOLockLock(schedRt->lock);
        const uint64_t waitStartUs = a825NowUs();
        static constexpr uint64_t kSchedEnqueueTimeoutUs =
            static_cast<uint64_t>(kA825SchedEnqueueTimeoutMs) * 1000ull;
        static constexpr uint32_t kSchedSlotWakeUs = 1000u;
        static constexpr uint32_t kSchedEscapeWakeUs = 1000u;

        // Phase 1: Bounded pending-slot acquisition. If all pending slots are
        // full, wait for markDispatched()/cancelJob() to free a slot rather than
        // EVER bypassing the scheduler and jumping ahead of queued work.
        bool enqueued = false;
        bool slotWaiterRegistered = false;
        int schedFailRc = 0;
        uint64_t enterUs = waitStartUs;
        uint64_t prevPiBoosts = schedRt->sched.stats.priorityInheritBoosts;
        for (;;) {
            if (!__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE)) {
                schedFailRc = -1;
                break;
            }
            const uint64_t nowUs = a825NowUs();
            const uint32_t obs = (gA825.gfxBuf.virt && gA825.scratch)
                ? readFenceFastUnlocked() : schedRt->sched.lastObservedFence;
            (void)schedRt->sched.retireFence(obs, nowUs);
            prevPiBoosts = schedRt->sched.stats.priorityInheritBoosts;
            if (schedRt->sched.enqueueJob(sreq, nowUs, &schedJobId)) {
                enterUs = nowUs;
                enqueued = true;
                break;
            }
            if (nowUs > waitStartUs && (nowUs - waitStartUs) >= kSchedEnqueueTimeoutUs) {
                // Hard backpressure timeout: fail closed -> kIOReturnBusy (-7).
                schedFailRc = -7;
                break;
            }
            if (!slotWaiterRegistered) {
                schedRt->slotWaiters++;
                slotWaiterRegistered = true;
            }
            schedWaited = true;
            __atomic_store_n(&schedRt->activeWork, 1u, __ATOMIC_RELEASE);
            uint64_t dl = 0ull;
            clock_interval_to_deadline(kSchedSlotWakeUs, kMicrosecondScale, &dl);
            (void)IOLockSleepDeadline(schedRt->lock, &schedRt->sched, dl, THREAD_UNINT);
        }
        if (slotWaiterRegistered && schedRt->slotWaiters > 0u) {
            schedRt->slotWaiters--;
        }
        if (!enqueued) {
            __atomic_store_n(&schedRt->activeWork,
                             (schedRt->sched.hasWork() || schedRt->slotWaiters > 0u) ? 1u : 0u,
                             __ATOMIC_RELEASE);
            __atomic_store_n(&schedRt->pendingSnapshot, schedRt->sched.queuedCount, __ATOMIC_RELEASE);
            if (schedRt->sched.queuedCount > 0u || schedRt->slotWaiters > 0u) {
                IOLockWakeup(schedRt->lock, &schedRt->sched, false);
            }
            IOLockUnlock(schedRt->lock);
            return (schedFailRc != 0) ? schedFailRc : -7;
        }

        // Phase 2: Priority + strict per-queue FIFO admission loop.
        __atomic_store_n(&schedRt->activeWork, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&schedRt->pendingSnapshot, schedRt->sched.queuedCount, __ATOMIC_RELEASE);
        if (schedRt->sched.stats.priorityInheritBoosts > prevPiBoosts) {
            IOLockWakeup(schedRt->lock, &schedRt->sched, false);
        }
        bool admitted = false;
        int admitFailRc = 0;
        for (;;) {
            if (!__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE)) {
                (void)schedRt->sched.cancelJob(schedJobId, schedRt->sched.lastObservedFence, a825NowUs());
                admitFailRc = -1;
                break;
            }
            if (schedRt->sched.findPendingIdx(schedJobId) < 0) {
                // Purged by concurrent scheduler reset (e.g. GPU recovery);
                // fail closed cleanly instead of bypassing FIFO or spinning.
                admitFailRc = -7;
                break;
            }
            const uint64_t nowUs = a825NowUs();
            const uint32_t obs = (gA825.gfxBuf.virt && gA825.scratch)
                ? readFenceFastUnlocked() : schedRt->sched.lastObservedFence;
            if (schedRt->sched.tryAdmitSpecific(schedJobId, obs, nowUs)) {
                admitted = true;
                break;
            }
            const bool escaped = (nowUs > enterUs) &&
                                 ((nowUs - enterUs) >= static_cast<uint64_t>(kA825SchedHardEscapeMs) * 1000ull);
            if (escaped) {
                if (schedRt->sched.forceAdmitSpecific(schedJobId, nowUs, true)) {
                    admitted = true;
                    break;
                }
                // Blocked by an older pending same-queue/dep/surface job:
                // escalate the blocking chain to Tier 0 + deadline priority,
                // wake the scheduler once on new boost, and wait in 1 ms steps.
                const uint32_t boosted = schedRt->sched.boostBlockingChainForTimeout(schedJobId, nowUs);
                if (boosted > 0u) {
                    IOLockWakeup(schedRt->lock, &schedRt->sched, false);
                }
                schedWaited = true;
                uint64_t dl = 0ull;
                clock_interval_to_deadline(kSchedEscapeWakeUs, kMicrosecondScale, &dl);
                (void)IOLockSleepDeadline(schedRt->lock, &schedRt->sched, dl, THREAD_UNINT);
                continue;
            }
            schedWaited = true;
            const uint32_t stepUs = schedRt->sched.nextWakeDelayUs(schedJobId, nowUs);
            uint64_t dl = 0ull;
            clock_interval_to_deadline(stepUs, kMicrosecondScale, &dl);
            (void)IOLockSleepDeadline(schedRt->lock, &schedRt->sched, dl, THREAD_UNINT);
        }
        __atomic_store_n(&schedRt->activeWork,
                         (schedRt->sched.hasWork() || schedRt->slotWaiters > 0u) ? 1u : 0u,
                         __ATOMIC_RELEASE);
        __atomic_store_n(&schedRt->pendingSnapshot, schedRt->sched.queuedCount, __ATOMIC_RELEASE);
        if (!admitted) {
            if (schedRt->sched.queuedCount > 0u || schedRt->slotWaiters > 0u) {
                IOLockWakeup(schedRt->lock, &schedRt->sched, false);
            }
            IOLockUnlock(schedRt->lock);
            return (admitFailRc != 0) ? admitFailRc : -1;
        }
        IOLockUnlock(schedRt->lock);
    }

    const uint64_t lw0 = mach_absolute_time();
    IOLockLock(gA825.lock);
    const uint64_t lw1 = mach_absolute_time();
    if (isCompSub) {
        uint64_t lwNs = 0ull;
        absolutetime_to_nanoseconds((lw1 >= lw0) ? (lw1 - lw0) : 0ull, &lwNs);
        const uint32_t lwUs = static_cast<uint32_t>(lwNs / 1000ull);
        if (lwUs > gA825.wBbLockMaxUs) gA825.wBbLockMaxUs = lwUs;
        if (lwUs >= 1000u) gA825.wBbLockSlow++;
    }
    if (perfOn) {
        const uint64_t lwTicks = (lw1 >= lw0) ? (lw1 - lw0) : 0ull;
        const uint32_t lwTicks32 = (lwTicks > UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(lwTicks);
        tb376fcPerfTraceRecord(
            kA825PerfEvtLockAcquired,
            clientPid,
            tb376fcA825PackLockAcqFlags(a825CpuIdLow4(), isCompSub),
            tb376fcA825PackLockAcqArg0(ownerClientId, schedWaited),
            lwTicks32,
            lwTicks);
    }
    const int rc = submitIb1Locked(ownerClientId, ibs, count, outFence);
    if (rc == 0 && ownerClientId != 0u && ownerClientId <= kV8MaxClients) {
        const uint32_t f = *outFence;
        __atomic_store_n(&gA825.clientLastFence[ownerClientId], f, __ATOMIC_RELEASE);
        for (uint32_t ci = 0u; ci < gA825.cacheCount; ++ci) {
            A825BoSlot &b = gA825.bos[gA825.cacheIdx[ci]];
            if (b.inUse && b.mapped && b.cacheableDram && b.ownerClientId == ownerClientId && (b.perms & 2u) != 0u) b.pendFence = f;
        }
    }
    const uint32_t gCnt = gA825.graveCount;
    const uint64_t gBytes = gA825.graveBytes;
    IOLockUnlock(gA825.lock);

    if (schedJobId != 0u && schedRt && schedRt->lock) {
        const uint64_t postUs = a825NowUs();
        IOLockLock(schedRt->lock);
        const uint32_t obsPost = (__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE) && gA825.gfxBuf.virt && gA825.scratch)
            ? readFenceFastUnlocked() : schedRt->sched.lastObservedFence;
        if (rc == 0) {
            (void)schedRt->sched.markDispatched(schedJobId, *outFence, obsPost, postUs);
        } else {
            (void)schedRt->sched.cancelJob(schedJobId, obsPost, postUs);
        }
        __atomic_store_n(&schedRt->activeWork,
                         (schedRt->sched.hasWork() || schedRt->slotWaiters > 0u) ? 1u : 0u,
                         __ATOMIC_RELEASE);
        __atomic_store_n(&schedRt->pendingSnapshot, schedRt->sched.queuedCount, __ATOMIC_RELEASE);
        if (schedRt->sched.queuedCount > 0u || schedRt->slotWaiters > 0u) {
            IOLockWakeup(schedRt->lock, &schedRt->sched, false);
        }
        IOLockUnlock(schedRt->lock);
    }
    if (gA825.grave && gCnt > 0u) {
        // Under fastSubMode>=1 with GPU IRQ active, defer routine graveyard TLBI to a825FenceWakeCall
        // off the compositor's submit thread; reap inline under high watermark or tight pool (<128 MiB).
        const uint32_t poolFreeKiB = __atomic_load_n(&native_adreno_pool_state[2], __ATOMIC_RELAXED);
        if (tb376fcA825ShouldReapGraveInline(gA825.fastSubMode, gA825.irqAttached, gCnt, gBytes, poolFreeKiB)) {
            a825ReapGraveyard(false);
        }
    }
    if (rc == 0 && gA825.dcvsEnabled) {
        const uint32_t curOpp = __atomic_load_n(&gA825.dcvsOpp, __ATOMIC_RELAXED);
        const uint32_t recentUs = __atomic_load_n(&gA825.recentBbGpuMaxUs, __ATOMIC_RELAXED);
        const uint32_t recentSumUs = __atomic_load_n(&gA825.recentGpuSumUs, __ATOMIC_RELAXED);
        const uint32_t curCpuTier = __atomic_load_n(&gA825.cpuTier, __ATOMIC_RELAXED);
        const uint8_t heavyHint = __atomic_load_n(&gA825.compHeavyHint, __ATOMIC_ACQUIRE);
        const uint32_t oppCeil = tb376fcA825ThermalCapOppCeil(
            __atomic_load_n(&gA825.thermalCapped, __ATOMIC_RELAXED));
        const bool touchHint = (curOpp < 10u && curOpp < oppCeil) ? a825HasActiveTouchHint() : false;
        if (tb376fcA825ShouldWakeDcvsOnSubmit(
                curOpp, curCpuTier, recentUs, recentSumUs,
                heavyHint != 0u, preHeavyBg, touchHint, oppCeil)) {
            a825WakeDcvs();
        }
    }
    return rc;
}

int a825SubmitIb1ForClient(uint32_t ownerClientId, const Tb376fcA825IbDesc *ibs, uint32_t count, uint32_t *outFence) {
    return a825SubmitIb1ForClientEx(ownerClientId, 0ull, kA825GpuRoleUnknown, ibs, count, outFence);
}

extern "C" {

int tb376fc_a825_register_bridge(uintptr_t gccVirt, void *rpmhCookie, Tb376fcA825RpmhVoteFn rpmhFn) {
    if (!gccVirt || !rpmhFn) return -1;
    if (!gA825.bos) {
        gA825.bos = static_cast<A825BoSlot *>(IOMallocZero(sizeof(A825BoSlot) * kV8MaxBos));
        if (!gA825.bos) return -3;
    }
    if (!gA825.cacheIdx) {
        gA825.cacheIdx = static_cast<uint16_t *>(IOMallocZero(sizeof(uint16_t) * kV8MaxBos));
        if (!gA825.cacheIdx) return -3;
    }
    if (!gA825.impIdx) {
        gA825.impIdx = static_cast<uint16_t *>(IOMallocZero(sizeof(uint16_t) * kV8MaxBos));
        if (!gA825.impIdx) return -3;
    }
    if (!gA825.grave) {
        gA825.grave = static_cast<A825GraveEntry *>(IOMallocZero(sizeof(A825GraveEntry) * kA825MaxGrave));
        if (!gA825.grave) return -3;
    }
    if (!gA825.mappedRanges) {
        gA825.mappedRanges = static_cast<A825MappedRange *>(IOMallocZero(sizeof(A825MappedRange) * kV8MaxBos));
        if (!gA825.mappedRanges) return -3;
    }
    if (!gA825.sched) {
        auto *rt = static_cast<A825SchedRuntime *>(IOMallocZero(sizeof(A825SchedRuntime)));
        if (!rt) return -3;
        rt->lock = IOLockAlloc();
        if (!rt->lock) {
            IOFree(rt, sizeof(A825SchedRuntime));
            return -2;
        }
        for (uint32_t i = 0u; i <= kV8MaxClients; ++i) {
            rt->clientPrioFg[i] = kA825MetalPrioNormal;
            rt->clientPrioBg[i] = kA825MetalPrioDisabled;
            rt->clientPrioSet[i] = 0u;
        }
        rt->sched.initForMode(kA825SchedModeBalanced);
        __atomic_store_n(&gA825.sched, rt, __ATOMIC_RELEASE);
    }
    if (!gA825.lock) { gA825.lock = IOLockAlloc(); if (!gA825.lock) return -2; }
    if (!gA825.waitLock) gA825.waitLock = IOLockAlloc();
    IOLockLock(gA825.lock);
    gA825.gccVirt = gccVirt; gA825.rpmhCookie = rpmhCookie; gA825.rpmhFn = rpmhFn; gA825.bridgeRegistered = true;
    IOLockUnlock(gA825.lock);
    Tb376fcIoGpuKmdOps ops{};
    ops.abiVersion = TB376FC_IOGPU_KMD_BRIDGE_VERSION; ops.structBytes = static_cast<uint32_t>(sizeof(ops));
    ops.cookie = &gA825; ops.probeReadOnly = bridgeProbeRo; ops.startDevice = bridgeStart; ops.stopDevice = bridgeStop;
    ops.queryCaps = bridgeProbeRo; ops.submitNopFence = bridgeSubmitNop; ops.pollFence = bridgePollFence; ops.quiesce = bridgeStop;
    const int rc = tb376fcIoGpuRegisterKmdOps(&ops);
    IOLog("[tb376fc-a825-kmd] registered v8 Turnip+Zap+Scanout C-bridge rc=%d\n", rc);
    return rc;
}

int tb376fc_a825_bo_alloc(uint64_t bytes, uint32_t alignLog2, uint64_t *outHandle, void **outVirt) {
    return a825BoAllocForClient(bytes, alignLog2, 0u, outHandle, outVirt);
}

int tb376fc_a825_bo_import(void *task, uint64_t address, uint64_t bytes, uint64_t *outHandle, uint32_t *outSpanCount) {
    return a825BoImportForClient(task, address, bytes, 0u, outHandle, outSpanCount);
}

int tb376fc_a825_bo_map(uint64_t handle, uint64_t iova, uint32_t permissions, uint32_t writeback) {
    return a825BoMapForClient(handle, 0u, iova, permissions, writeback);
}

int tb376fc_a825_bo_unmap(uint64_t handle) {
    if (!gA825.lock) return -1;
    IOLockLock(gA825.lock);
    const int ix = findBoIdxForClientLocked(handle, 0u);
    if (ix < 0) { IOLockUnlock(gA825.lock); return -2; }
    if (gA825.bos[ix].mapped) {
        a825MappedListRemoveLocked(static_cast<uint32_t>(ix));
        a825PtUnmapRange4k(gA825.gfxL0, gA825.bos[ix].iova, static_cast<size_t>(gA825.bos[ix].bytes));
        a825SmmuTlbSyncCb0();
        gA825.bos[ix].mapped = false; gA825.bos[ix].iova = 0ull;
    }
    IOLockUnlock(gA825.lock);
    return 0;
}

int tb376fc_a825_bo_free(uint64_t handle) {
    return a825BoDetachForClient(handle, 0u, nullptr);
}

}  // extern "C"

extern "C" {

int tb376fc_a825_bo_flush(uint64_t handle) {
    if (!gA825.lock) return -1;
    IOLockLock(gA825.lock);
    const int ix = findBoIdxForClientLocked(handle, 0u);
    if (ix >= 0 && !gA825.bos[ix].isImport && gA825.bos[ix].desc) {
        if (auto *b = OSDynamicCast(IOBufferMemoryDescriptor, gA825.bos[ix].desc)) {
            if (void *kv = b->getBytesNoCopy()) a825DcacheCleanInv(kv, static_cast<size_t>(gA825.bos[ix].bytes));
        }
    }
    IOLockUnlock(gA825.lock);
    return (ix >= 0) ? 0 : -2;
}

int tb376fc_a825_bo_query(uint64_t handle, void **outDesc, void **outVirt, uint64_t *outBytes, uint64_t *outIova, uint32_t *outToken) {
    return a825BoQueryForClient(handle, 0u, outDesc, outVirt, outBytes, outIova, outToken);
}

int tb376fc_a825_bo_find_by_token(uint32_t token, void **outDesc, uint64_t *outBytes) {
    return a825BoFindByTokenForClient(token, 0u, outDesc, outBytes);
}

int tb376fc_a825_bo_set_meta(uint64_t handle, const void *data, uint32_t bytes) {
    return a825BoSetMetaForClient(handle, 0u, data, bytes);
}

int tb376fc_a825_bo_get_meta(uint64_t handle, void *outData, uint32_t cap, uint32_t *outBytes) {
    return a825BoGetMetaForClient(handle, 0u, outData, cap, outBytes);
}

int tb376fc_a825_submit_ib1(const Tb376fcA825IbDesc *ibs, uint32_t count, uint32_t *outFence) {
    return a825SubmitIb1ForClient(0u, ibs, count, outFence);
}

int tb376fc_a825_wait_fence(uint32_t targetFence, uint32_t timeoutMs, uint32_t *outObserved) {
    if (!gA825.lock) return -1;
    if (!__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE) || !gA825.gfxBuf.virt || !gA825.scratch) return -2;
    uint32_t obs = 0u;
    const uint32_t fastSpins = (timeoutMs > 0u) ? 10u : 1u;
    for (uint32_t sp = 0u; sp < fastSpins; ++sp) {
        if (!__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE)) return -2;
        obs = readFenceFastUnlocked();
        if (tb376fcA825FenceReached(obs, targetFence)) { if (outObserved) *outObserved = obs; return 0; }
        if (timeoutMs == 0u) break;
        IODelay(5);
    }
    if (timeoutMs > 0u) {
        uint64_t endDl = 0ull;
        clock_interval_to_deadline(timeoutMs, kMillisecondScale, &endDl);
        for (;;) {
            if (gA825.waitLock) {
                IOLockLock(gA825.waitLock);
                if (!__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE)) {
                    IOLockUnlock(gA825.waitLock);
                    return -2;
                }
                obs = readFenceFastUnlocked();
                if (tb376fcA825FenceReached(obs, targetFence)) {
                    IOLockUnlock(gA825.waitLock);
                    if (outObserved) *outObserved = obs;
                    return 0;
                }
                uint64_t dl = 0ull;
                const uint32_t stepUs = (__atomic_load_n(&gA825.perfFenceIrqs, __ATOMIC_RELAXED) > 0u) ? 5000u : 250u;
                clock_interval_to_deadline(stepUs, kMicrosecondScale, &dl);
                if (dl > endDl) dl = endDl;
                const wait_result_t wr = IOLockSleepDeadline(gA825.waitLock, &gA825.waitLock, dl, THREAD_UNINT);
                IOLockUnlock(gA825.waitLock);
                if (wr == THREAD_AWAKENED) __atomic_fetch_add(&gA825.perfIrqAwake, 1u, __ATOMIC_RELAXED);
                else __atomic_fetch_add(&gA825.perfSleeps, 1u, __ATOMIC_RELAXED);
            } else {
                IOSleep(1);
                __atomic_fetch_add(&gA825.perfSleeps, 1u, __ATOMIC_RELAXED);
            }
            if (!__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE)) return -2;
            obs = readFenceFastUnlocked();
            if (tb376fcA825FenceReached(obs, targetFence)) { if (outObserved) *outObserved = obs; return 0; }
            if (mach_absolute_time() >= endDl) break;
        }
    }
    if (timeoutMs == 0u) {
        if (outObserved) *outObserved = obs;
        return -3;
    }
    IOLockLock(gA825.lock);
    if (!tb376fcA825WaitFenceTimeoutCanInspect(
            gA825.started, gA825.smmuBase, gA825.gfxBuf.virt, gA825.scratch)) {
        IOLockUnlock(gA825.lock);
        if (outObserved) *outObserved = obs;
        return -2;
    }
    const uint32_t cb0 = (!gA825.ifpc.cxCollapsed) ? a825Rd32(gA825.smmuBase, gA825.cb0Off + 0x58u) : 0x400u;
    const bool isRealFault = (timeoutMs >= 1000u) || ((cb0 & ~0x600u) != 0u);
    if (!isRealFault) {
        IOLockUnlock(gA825.lock);
        if (outObserved) *outObserved = obs;
        return -3;
    }
    gA825.faults++;
    const bool awakeOk = (a825EnsureGpuAwakeLocked() == 0 && gA825.oobHeld && !gA825.ifpc.cxCollapsed);
    const uintptr_t g = gA825.gpuSubsys.virt;
    const uint32_t wptrSnap = gA825.rbWptr;
    uint32_t rptr = wptrSnap, bvRptr = wptrSnap, cpIntG = 0u, brHwf = 0u, brInt = 0u, brRem = 0u, bvHwf = 0u, bvInt = 0u, bvRem = 0u;
    uint64_t brIb1 = 0ull, bvIb1 = 0ull;
    if (awakeOk) {
        rptr = a825GpuRd(g, 0x00806u);
        bvRptr = a825GpuRd(g, 0x0080au);
        cpIntG = a825GpuRd(g, 0x008b5u);
        a825GpuWr(g, 0x0081cu, 1u << 12); __asm__ volatile("dsb sy" ::: "memory");
        brHwf = a825GpuRd(g, 0x008b3u);
        brInt = a825GpuRd(g, 0x008b7u);
        brIb1 = static_cast<uint64_t>(a825GpuRd(g, 0x00900u)) |
                (static_cast<uint64_t>(a825GpuRd(g, 0x00901u)) << 32);
        brRem = a825GpuRd(g, 0x00902u);
        a825GpuWr(g, 0x0081cu, 2u << 12); __asm__ volatile("dsb sy" ::: "memory");
        bvHwf = a825GpuRd(g, 0x008b3u);
        bvInt = a825GpuRd(g, 0x008b7u);
        bvIb1 = static_cast<uint64_t>(a825GpuRd(g, 0x00900u)) |
                (static_cast<uint64_t>(a825GpuRd(g, 0x00901u)) << 32);
        bvRem = a825GpuRd(g, 0x00902u);
        a825GpuWr(g, 0x0081cu, 0u); __asm__ volatile("dsb sy" ::: "memory");
    }
    a825DcacheCleanInv(gA825.gfxBuf.virt + 0x40100u, 0x40u);
    const uint32_t bvF = gA825.scratch[0x43];
    const uint64_t cb0Far = (awakeOk && gA825.smmuBase)
        ? (static_cast<uint64_t>(a825Rd32(gA825.smmuBase, gA825.cb0Off + 0x60u)) |
           (static_cast<uint64_t>(a825Rd32(gA825.smmuBase, gA825.cb0Off + 0x64u)) << 32))
        : 0ull;
    const uint32_t cb0Syn = (awakeOk && gA825.smmuBase) ? a825Rd32(gA825.smmuBase, gA825.cb0Off + 0x68u) : 0u;
    const uint32_t sg = (awakeOk && gA825.smmuBase) ? a825Rd32(gA825.smmuBase, 0x048u) : 0u;
    const uint32_t lastCid = gA825.lastSubmitClient;
    const uint64_t lastIb0 = gA825.lastSubmitIb0Iova;
    char lastProc[16] = {};
    if (lastCid <= kV8MaxClients && gA825.clientProcName[lastCid][0]) {
        strlcpy(lastProc, gA825.clientProcName[lastCid], sizeof(lastProc));
    } else {
        strlcpy(lastProc, "kern", sizeof(lastProc));
    }
    bool didRecover = false;
    const uint32_t obsNow = readFenceFastUnlocked();
    if (tb376fcA825FenceNeedsWait(obsNow, targetFence) &&
        tb376fcA825ShouldRecoverFault(timeoutMs, rptr, wptrSnap, cpIntG, brInt, bvInt, cb0) &&
        !gA825.recovering && gA825.recoverCount < 8u) {
        didRecover = (a825RecoverGxLocked() == 0);
        obs = gA825.observedFence;
    }
    IOLockUnlock(gA825.lock);
    if (didRecover && gA825.waitLock) {
        IOLockLock(gA825.waitLock);
        IOLockWakeup(gA825.waitLock, &gA825.waitLock, false);
        IOLockUnlock(gA825.waitLock);
    }
    if (didRecover) {
        a825SchedResetAndWakeAll(obs);
    }
    IOLog("[tb376fc-a825-kmd] FENCE TIMEOUT tgt=%u obs=%u bv=%u rptr=%u/%u w=%u intG=0x%x br=(0x%x,0x%x) bv=(0x%x,0x%x) sg=0x%x cb0=0x%x far=0x%llx syn=0x%x\n",
          targetFence, obs, bvF, rptr, bvRptr, wptrSnap, cpIntG, brHwf, brInt, bvHwf, bvInt, sg, cb0,
          static_cast<unsigned long long>(cb0Far), cb0Syn);
    IOLog("[tb376fc-a825-kmd] FAULT CTX cid=%u(%s) ib0=0x%llx brIb1=0x%llx/%u bvIb1=0x%llx/%u rec=%u\n",
          lastCid, lastProc, static_cast<unsigned long long>(lastIb0),
          static_cast<unsigned long long>(brIb1), brRem,
          static_cast<unsigned long long>(bvIb1), bvRem, didRecover ? 1u : 0u);
    if (outObserved) *outObserved = obs;
    return -3;
}

int tb376fc_a825_read_timestamp(uint64_t *outCpTicks, uint64_t *outCxTicks) {
    const uint64_t cnt = a825RdCntvctEl0();
    if (outCpTicks) *outCpTicks = cnt;
    if (outCxTicks) *outCxTicks = cnt;
    return 0;
}

void tb376fc_a825_get_stats(Tb376fcA825Stats *out) {
    if (!out) return;
    tb376fcA825ZeroBytes(out, sizeof(*out));
    if (!gA825.lock) return;
    IOLockLock(gA825.lock);
    out->started = gA825.started ? 1u : 0u; out->faults = gA825.faults; out->suspends = gA825.suspends;
    out->submits = gA825.submits; out->lastFence = (gA825.nextFence > 1u) ? (gA825.nextFence - 1u) : 0u;
    out->observedFence = gA825.observedFence; out->wptr = gA825.rbWptr; out->hwId = gA825.hwId;
    out->speedBin = gA825.speedBin; out->gmuVer0 = gA825.gmuVer0; out->gmuVer2 = gA825.gmuVer2;
    for (uint32_t i = 0u; i < kV8MaxBos; ++i) {
        if (gA825.bos[i].inUse) { out->boLiveCount++; out->boLiveBytes += gA825.bos[i].bytes; }
    }
    if (gA825.started) {
        if (gA825.oobHeld && !gA825.ifpc.cxCollapsed) {
            out->rptr = a825GpuRd(gA825.gpuSubsys.virt, 0x00806u);
            out->rbbmStatus = a825GpuRd(gA825.gpuSubsys.virt, 0x00012u);
            out->rbbmInt0 = a825GpuRd(gA825.gpuSubsys.virt, 0x0006au);
        } else {
            out->rptr = gA825.rbWptr;
            out->rbbmStatus = 0u;
            out->rbbmInt0 = 0u;
        }
        if (gA825.smmuBase && !gA825.ifpc.cxCollapsed) {
            out->sgfsr = a825Rd32(gA825.smmuBase, 0x048u);
            out->cb0Fsr = a825Rd32(gA825.smmuBase, gA825.cb0Off + 0x58u);
            out->cb5Fsr = a825Rd32(gA825.smmuBase, gA825.cb5Off + 0x58u);
        }
    }
    IOLockUnlock(gA825.lock);
}

void tb376fc_a825_get_v8_diag(Tb376fcA825V8Diag *outDiag) {
    if (!outDiag) return;
    *outDiag = gA825.v8Diag;
}

// Hotfix-R3..R6: Strong fence exports overriding LegacyDisplayWeakDefaults stubs
bool native_adreno_fences_detail(uint32_t *submitted, uint32_t *retired, uint32_t *detail) {
    if (detail) { detail[0] = 0u; detail[1] = 0u; detail[2] = 0u; }
    if (!__atomic_load_n(&gA825.started, __ATOMIC_ACQUIRE) || !gA825.gfxBuf.virt || !gA825.scratch || !submitted || !retired) return false;
    const uint32_t compCid = __atomic_load_n(&gA825.compositorClientId, __ATOMIC_ACQUIRE);
    const uint32_t compF = (compCid != 0u && compCid <= kV8MaxClients)
        ? __atomic_load_n(&gA825.clientLastFence[compCid], __ATOMIC_ACQUIRE) : 0u;
    const uint32_t nextF = __atomic_load_n(&gA825.nextFence, __ATOMIC_ACQUIRE);
    const uint32_t sub = compF ? compF : ((nextF > 1u) ? (nextF - 1u) : 0u);
    const uint32_t obs = readFenceFastUnlocked();
    *submitted = sub;
    *retired = obs;
    if (detail) { detail[0] = sub; detail[1] = obs; detail[2] = 2u; }
    return true;
}

bool native_adreno_fences(uint32_t *submitted, uint32_t *retired) {
    return native_adreno_fences_detail(submitted, retired, nullptr);
}

}  // extern "C"
