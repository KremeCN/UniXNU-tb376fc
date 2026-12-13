// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB376FC Adreno 825 (Gen8.6.0) KMD v8:
// - Exact Gen8 PM4 Packet Encoders (CP_THREAD_CONTROL=0x17, CP_SET_SECURE_MODE=0x66,
//   upgraded CCU_CLEAN_COLOR/DEPTH + CCU_RESOLVE_CLEAN + CACHE_FLUSH7 RB0 epilogue)
// - High-DRAM Scanout Window [0x9e0000000, 0x9e2000000) Validator & Fast Blit
// - 49-Bit 4-Level SMMU 4K Page Table Helper (host & kernel)
// - XNU Kernel Zap PAS Execution + Safe Diagnostic Fallback + GpuScanoutClient Bridge
#include "Tb376fcAdreno825Internal.h"

#include <string.h>

#ifndef TB376FC_A825_HOST_TEST
#include "NativeGOPWire.h"
#include "Tb376fcDpuDisplay.h"
extern "C" IOReturn native_gop_handoff_call(uint32_t op, task_t task, const void *in, size_t inSize, void *out, size_t outSize);
extern "C" IOMemoryDescriptor *native_gop_handoff_memory(void);
#endif

uint32_t tb376fcA825OddParity32(uint32_t v) {
    v ^= v >> 16;
    v ^= v >> 8;
    v ^= v >> 4;
    v &= 0xFu;
    return ((0x9669u >> v) & 1u);
}

uint32_t tb376fcA825Pkt7Hdr(uint32_t opcode, uint32_t cnt) {
    const uint32_t body = (cnt & 0x7FFFu) | ((opcode & 0x7Fu) << 16);
    const uint32_t ocPar = tb376fcA825OddParity32(opcode & 0x7Fu);
    const uint32_t cntPar = tb376fcA825OddParity32(cnt & 0x7FFFu);
    return (7u << 28) | (ocPar << 23) | (cntPar << 15) | body;
}

uint32_t tb376fcA825Pkt4Hdr(uint32_t reg, uint32_t cnt) {
    const uint32_t body = (cnt & 0x7Fu) | ((reg & 0x3FFFFu) << 8);
    const uint32_t rPar = tb376fcA825OddParity32(reg & 0x3FFFFu);
    const uint32_t cPar = tb376fcA825OddParity32(cnt & 0x7Fu);
    return (4u << 28) | (rPar << 27) | (cPar << 7) | body;
}

size_t tb376fcA825EncodeSetSecureMode(uint32_t *outWords, size_t capWords, uint32_t secureMode) {
    if (!outWords || capWords < 2u) {
        return 0u;
    }
    outWords[0] = tb376fcA825Pkt7Hdr(0x66u, 1u); // CP_SET_SECURE_MODE (0x70e60001)
    outWords[1] = secureMode;
    return 2u;
}

size_t tb376fcA825EncodeSubmitIb1V2(
    volatile uint32_t *ringWords,
    uint32_t ringCapDwords,
    uint32_t *inOutWptr,
    const Tb376fcA825IbDesc *ibs,
    uint32_t ibCount,
    uint64_t bvFenceIova,
    uint64_t brFenceIova,
    uint32_t fenceVal,
    uint32_t submitFlags,
    uint32_t prevFence,
    uint64_t stampIova) {
    if (!ringWords || ringCapDwords == 0u || !inOutWptr || (ibCount > 0u && !ibs)) {
        return 0u;
    }
    uint32_t w = *inOutWptr % ringCapDwords;
    size_t n = 0u;
    auto emit = [&](uint32_t val) {
        ringWords[w] = val;
        w = (w + 1u) % ringCapDwords;
        ++n;
    };

    const bool doReset = (submitFlags & kA825SubmitFlagResetCtx) != 0u;
    const bool doWaitPrev = (submitFlags & kA825SubmitFlagWaitPrev) != 0u && prevFence != 0u;
    const bool skipFlush = (submitFlags & kA825SubmitFlagSkipPrologueFlush) != 0u;
    const bool skipWfi = (submitFlags & kA825SubmitFlagSkipPrologueWfi) != 0u;

    // Exact Gen8 framed prologue + decoupled CP_WAIT_TIMESTAMP / CP_RESET_CONTEXT_STATE
    emit(tb376fcA825Pkt7Hdr(0x17u, 1u)); emit(0x80000001u); // CP_THREAD_CONTROL(SYNC_THREADS | BR)
    if (doWaitPrev) {
        emit(tb376fcA825Pkt7Hdr(0x14u, 4u));                // CP_WAIT_TIMESTAMP(brFenceIova, prevFence)
        emit(0u);
        emit(static_cast<uint32_t>(brFenceIova & 0xFFFFFFFFull));
        emit(static_cast<uint32_t>(brFenceIova >> 32));
        emit(prevFence);
    }
    if (doReset) {
        emit(tb376fcA825Pkt7Hdr(0x17u, 1u)); emit(0x80000003u); // CP_THREAD_CONTROL(SYNC_THREADS | BOTH)
        emit(tb376fcA825Pkt7Hdr(0x1Fu, 1u)); emit(0x0000000Fu); // CP_RESET_CONTEXT_STATE(ALL)
        emit(tb376fcA825Pkt7Hdr(0x17u, 1u)); emit(0x80000003u); // CP_THREAD_CONTROL(SYNC_THREADS | BOTH)
        emit(tb376fcA825Pkt7Hdr(0x46u, 1u)); emit(0x26u);       // LRZ_FLUSH_INVALIDATE
        emit(tb376fcA825Pkt7Hdr(0x17u, 1u)); emit(0x80000001u); // CP_THREAD_CONTROL(SYNC_THREADS | BR)
    }
    if (!skipFlush) {
        emit(tb376fcA825Pkt7Hdr(0x46u, 1u)); emit(0x32u);   // CACHE_FLUSH7
    }
    emit(tb376fcA825Pkt7Hdr(0x46u, 1u)); emit(0x33u);       // CACHE_INVALIDATE7
    if (!skipWfi) {
        emit(tb376fcA825Pkt7Hdr(0x26u, 0u));                // CP_WAIT_FOR_IDLE
    }
    if (stampIova != 0ull) {
        // Stamp start: 64-bit A8XX CP_ALWAYS_ON_COUNTER (0x08e7, 19.2 MHz)
        emit(tb376fcA825Pkt7Hdr(0x3Eu, 3u));                // CP_REG_TO_MEM
        emit(0x08e7u | (2u << 18) | (1u << 30));
        emit(static_cast<uint32_t>(stampIova & 0xFFFFFFFFull));
        emit(static_cast<uint32_t>(stampIova >> 32));
    }
    emit(tb376fcA825Pkt7Hdr(0x17u, 1u)); emit(3u);          // CP_THREAD_CONTROL(BOTH)
    emit(tb376fcA825Pkt7Hdr(0x65u, 1u)); emit(0x101u);      // CP_SET_MARKER(IFPC disable)

    if (ibCount == 0u) {
        emit(tb376fcA825Pkt7Hdr(0x10u, 0u));                // CP_NOP(0)
    } else {
        for (uint32_t i = 0u; i < ibCount; ++i) {
            emit(tb376fcA825Pkt7Hdr(0x3Fu, 3u));            // CP_INDIRECT_BUFFER
            emit(static_cast<uint32_t>(ibs[i].iova & 0xFFFFFFFFull));
            emit(static_cast<uint32_t>(ibs[i].iova >> 32));
            emit(ibs[i].dwords);
        }
    }

    // Upgraded Gen8 framed epilogue
    emit(tb376fcA825Pkt7Hdr(0x17u, 1u)); emit(1u);          // CP_THREAD_CONTROL(BR)
    emit(tb376fcA825Pkt7Hdr(0x46u, 1u)); emit(0x21u);       // CCU_CLEAN_COLOR
    emit(tb376fcA825Pkt7Hdr(0x46u, 1u)); emit(0x20u);       // CCU_CLEAN_DEPTH
    emit(tb376fcA825Pkt7Hdr(0x46u, 1u)); emit(0x1Au);       // CCU_RESOLVE_CLEAN
    emit(tb376fcA825Pkt7Hdr(0x46u, 1u)); emit(0x18u);       // CCU_INVALIDATE_DEPTH
    emit(tb376fcA825Pkt7Hdr(0x46u, 1u)); emit(0x19u);       // CCU_INVALIDATE_COLOR

    // BV internal sync fence (WRITE_ENABLED = bit 27)
    emit(tb376fcA825Pkt7Hdr(0x17u, 1u)); emit(2u);          // CP_THREAD_CONTROL(BV)
    emit(tb376fcA825Pkt7Hdr(0x46u, 4u));
    emit(0x31u | (1u << 27));                               // CACHE_CLEAN | WRITE_ENABLED
    emit(static_cast<uint32_t>(bvFenceIova & 0xFFFFFFFFull));
    emit(static_cast<uint32_t>(bvFenceIova >> 32));
    emit(fenceVal);

    // BR waits for BV fence -> flushes UCHE to DRAM -> stamps end -> writes final IRQ fence!
    emit(tb376fcA825Pkt7Hdr(0x17u, 1u)); emit(1u);          // CP_THREAD_CONTROL(BR)
    emit(tb376fcA825Pkt7Hdr(0x14u, 4u));                    // CP_WAIT_TIMESTAMP
    emit(0u);
    emit(static_cast<uint32_t>(bvFenceIova & 0xFFFFFFFFull));
    emit(static_cast<uint32_t>(bvFenceIova >> 32));
    emit(fenceVal);

    emit(tb376fcA825Pkt7Hdr(0x46u, 1u)); emit(0x32u);       // CACHE_FLUSH7
    if (stampIova != 0ull) {
        const uint64_t endIova = stampIova + 8ull;
        emit(tb376fcA825Pkt7Hdr(0x3Eu, 3u));                // CP_REG_TO_MEM
        emit(0x08e7u | (2u << 18) | (1u << 30));
        emit(static_cast<uint32_t>(endIova & 0xFFFFFFFFull));
        emit(static_cast<uint32_t>(endIova >> 32));
    }
    emit(tb376fcA825Pkt7Hdr(0x46u, 4u));
    emit(0x31u | (1u << 27) | (1u << 31));                  // CACHE_CLEAN | WRITE_ENABLED | IRQ
    emit(static_cast<uint32_t>(brFenceIova & 0xFFFFFFFFull));
    emit(static_cast<uint32_t>(brFenceIova >> 32));
    emit(fenceVal);

    emit(tb376fcA825Pkt7Hdr(0x17u, 1u)); emit(3u);          // CP_THREAD_CONTROL(BOTH)
    emit(tb376fcA825Pkt7Hdr(0x65u, 1u)); emit(0x100u);      // CP_SET_MARKER(IFPC enable)

    *inOutWptr = w;
    return n;
}

size_t tb376fcA825EncodeSubmitIb1Ex(
    volatile uint32_t *ringWords,
    uint32_t ringCapDwords,
    uint32_t *inOutWptr,
    const Tb376fcA825IbDesc *ibs,
    uint32_t ibCount,
    uint64_t bvFenceIova,
    uint64_t brFenceIova,
    uint32_t fenceVal,
    bool resetContext,
    uint32_t prevFence,
    uint64_t stampIova) {
    uint32_t flags = 0u;
    if (resetContext && prevFence != 0u) {
        flags |= kA825SubmitFlagResetCtx | kA825SubmitFlagWaitPrev;
    }
    return tb376fcA825EncodeSubmitIb1V2(
        ringWords, ringCapDwords, inOutWptr, ibs, ibCount,
        bvFenceIova, brFenceIova, fenceVal, flags, prevFence, stampIova);
}

size_t tb376fcA825EncodeSubmitIb1(
    volatile uint32_t *ringWords,
    uint32_t ringCapDwords,
    uint32_t *inOutWptr,
    const Tb376fcA825IbDesc *ibs,
    uint32_t ibCount,
    uint64_t bvFenceIova,
    uint64_t brFenceIova,
    uint32_t fenceVal) {
    return tb376fcA825EncodeSubmitIb1Ex(
        ringWords, ringCapDwords, inOutWptr, ibs, ibCount,
        bvFenceIova, brFenceIova, fenceVal, false, 0u, 0ull);
}

int tb376fcA825ValidateScanoutWindow(
    uint64_t physAddr, uint64_t mapBytes, uint32_t width, uint32_t height, uint32_t stride) {
    if (width == 0u || height == 0u ||
        static_cast<uint64_t>(stride) < static_cast<uint64_t>(width) * 4ull ||
        (stride & 3u) != 0u) {
        return TB376FC_A825_ERR_ARG;
    }
    const uint64_t rawBytes = static_cast<uint64_t>(stride) * static_cast<uint64_t>(height);
    const uint64_t minAlignedBytes = (rawBytes + 0xFFFull) & ~0xFFFull;
    if (mapBytes < minAlignedBytes || (mapBytes & 0xFFFull) != 0u || (physAddr & 0xFFFull) != 0u) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    if (tb376fcA825IsForbiddenPhys(physAddr, mapBytes) ||
        physAddr >= kA825Phys36Limit || mapBytes > kA825Phys36Limit - physAddr) {
        return TB376FC_A825_ERR_FORBIDDEN_PA;
    }
    if (physAddr < TB376FC_A825_SCANOUT_WIN_PA ||
        mapBytes > TB376FC_A825_SCANOUT_WIN_LEN ||
        (physAddr - TB376FC_A825_SCANOUT_WIN_PA) > TB376FC_A825_SCANOUT_WIN_LEN - mapBytes) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    return TB376FC_A825_OK;
}

static void volatileCopyScanoutSpan(uint8_t *dst, const uint8_t *src, size_t bytes) {
    size_t i = 0u;
    if ((reinterpret_cast<uintptr_t>(dst) & 3u) == 0u) {
        volatile uint32_t *wDst = reinterpret_cast<volatile uint32_t *>(dst);
        const size_t words = bytes >> 2;
        for (size_t w = 0u; w < words; ++w) {
            const uint8_t *p = src + (w << 2);
            const uint32_t px = static_cast<uint32_t>(p[0]) |
                                (static_cast<uint32_t>(p[1]) << 8) |
                                (static_cast<uint32_t>(p[2]) << 16) |
                                (static_cast<uint32_t>(p[3]) << 24);
            wDst[w] = px;
        }
        i = words << 2;
    }
    volatile uint8_t *bDst = dst;
    for (; i < bytes; ++i) {
        bDst[i] = src[i];
    }
}

int tb376fcA825BlitScanoutRect(
    uint8_t *dstScanout, size_t dstBytes, uint32_t dstWidth, uint32_t dstHeight, uint32_t dstStride,
    const uint8_t *srcPixels, size_t srcBytes, uint32_t srcStride,
    uint32_t rectX, uint32_t rectY, uint32_t rectW, uint32_t rectH) {
    if (!dstScanout || !srcPixels || dstWidth == 0u || dstHeight == 0u ||
        rectW == 0u || rectH == 0u || rectX > dstWidth || rectW > dstWidth - rectX ||
        rectY > dstHeight || rectH > dstHeight - rectY) {
        return TB376FC_A825_ERR_ARG;
    }
    const size_t rowBytes = static_cast<size_t>(rectW) * 4u;
    if (static_cast<size_t>(dstStride) < static_cast<size_t>(dstWidth) * 4u || srcStride < rowBytes) {
        return TB376FC_A825_ERR_ARG;
    }
    const size_t dstNeeded = static_cast<size_t>(rectY + rectH - 1u) * dstStride + static_cast<size_t>(rectX) * 4u + rowBytes;
    const size_t srcNeeded = static_cast<size_t>(rectH - 1u) * srcStride + rowBytes;
    if (dstNeeded > dstBytes || srcNeeded > srcBytes) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    if (rectX == 0u && rectW == dstWidth && srcStride == dstStride) {
        volatileCopyScanoutSpan(
            dstScanout + static_cast<size_t>(rectY) * dstStride,
            srcPixels,
            static_cast<size_t>(rectH) * dstStride);
        return TB376FC_A825_OK;
    }
    for (uint32_t r = 0u; r < rectH; ++r) {
        volatileCopyScanoutSpan(
            dstScanout + static_cast<size_t>(rectY + r) * dstStride + static_cast<size_t>(rectX) * 4u,
            srcPixels + static_cast<size_t>(r) * srcStride,
            rowBytes);
    }
    return TB376FC_A825_OK;
}

namespace {

static uint64_t *ptLookupByPhys(const Tb376fcA825PtArena *arena, uint64_t phys) {
    const uint64_t base = phys & 0x0000FFFFFFFFF000ULL;
    if (base == (arena->l0Phys & 0x0000FFFFFFFFF000ULL)) return arena->l0Virt;
    for (uint32_t i = 0u; i < arena->poolUsed; ++i) {
        if ((arena->poolPhys[i] & 0x0000FFFFFFFFF000ULL) == base) return arena->poolVirts[i];
    }
    return nullptr;
}

static uint64_t *ptEnsureChild(Tb376fcA825PtArena *arena, uint64_t *parentVirt, uint32_t idx) {
    const uint64_t entry = parentVirt[idx];
    if ((entry & 0x3ull) == 0x3ull) return ptLookupByPhys(arena, entry);
    if (arena->poolUsed >= arena->poolCap) return nullptr;
    const uint32_t slot = arena->poolUsed++;
    uint64_t *childVirt = arena->poolVirts[slot];
    const uint64_t childPhys = arena->poolPhys[slot];
    tb376fcA825ZeroBytes(childVirt, 4096u);
    parentVirt[idx] = (childPhys & 0x0000FFFFFFFFF000ULL) | 0x3ull;
    return childVirt;
}

}  // namespace

int tb376fcA825PtMapPage(Tb376fcA825PtArena *arena, uint64_t iova, uint64_t pa, uint32_t perms, uint32_t writeback) {
    if (!arena || !arena->l0Virt || (iova & 0xFFFull) != 0u || (pa & 0xFFFull) != 0u ||
        iova >= 0x0001000000000000ULL || pa >= kA825Phys36Limit || tb376fcA825IsForbiddenPhys(pa, 4096u)) {
        return TB376FC_A825_ERR_ARG;
    }
    uint64_t *l1 = ptEnsureChild(arena, arena->l0Virt, static_cast<uint32_t>((iova >> 39) & 0x1FFu));
    if (!l1) return TB376FC_A825_ERR_NOMEM;
    uint64_t *l2 = ptEnsureChild(arena, l1, static_cast<uint32_t>((iova >> 30) & 0x1FFu));
    if (!l2) return TB376FC_A825_ERR_NOMEM;
    uint64_t *l3 = ptEnsureChild(arena, l2, static_cast<uint32_t>((iova >> 21) & 0x1FFu));
    if (!l3) return TB376FC_A825_ERR_NOMEM;

    const uint64_t attrIdx = writeback ? 0ull : 1ull;
    const uint64_t sh = writeback ? (3ull << 8) : (2ull << 8);
    const uint64_t ap = (perms == 1u) ? (3ull << 6) : (1ull << 6);
    const uint64_t xn = (perms == 1u) ? 0ull : (UINT64_C(3) << 53);
    l3[(iova >> 12) & 0x1FFu] = (pa & 0x0000FFFFFFFFF000ULL) | (attrIdx << 2) | ap | sh | (1ull << 10) | xn | 0x3ull;
    return TB376FC_A825_OK;
}

void tb376fcA825PtUnmapPage(Tb376fcA825PtArena *arena, uint64_t iova) {
    if (!arena || !arena->l0Virt || iova >= 0x0001000000000000ULL) return;
    const uint32_t i0 = static_cast<uint32_t>((iova >> 39) & 0x1FFu);
    if ((arena->l0Virt[i0] & 0x3ull) != 0x3ull) return;
    uint64_t *l1 = ptLookupByPhys(arena, arena->l0Virt[i0]);
    if (!l1) return;
    const uint32_t i1 = static_cast<uint32_t>((iova >> 30) & 0x1FFu);
    if ((l1[i1] & 0x3ull) != 0x3ull) return;
    uint64_t *l2 = ptLookupByPhys(arena, l1[i1]);
    if (!l2) return;
    const uint32_t i2 = static_cast<uint32_t>((iova >> 21) & 0x1FFu);
    if ((l2[i2] & 0x3ull) != 0x3ull) return;
    uint64_t *l3 = ptLookupByPhys(arena, l2[i2]);
    if (l3) l3[(iova >> 12) & 0x1FFu] = 0ull;
}

bool tb376fcA825PtWalk(const Tb376fcA825PtArena *arena, uint64_t iova, uint64_t *outPa, uint64_t *outPte) {
    if (!arena || !arena->l0Virt || iova >= 0x0001000000000000ULL) return false;
    const uint32_t i0 = static_cast<uint32_t>((iova >> 39) & 0x1FFu);
    if ((arena->l0Virt[i0] & 0x3ull) != 0x3ull) return false;
    const uint64_t *l1 = ptLookupByPhys(arena, arena->l0Virt[i0]);
    if (!l1) return false;
    const uint32_t i1 = static_cast<uint32_t>((iova >> 30) & 0x1FFu);
    if ((l1[i1] & 0x3ull) != 0x3ull) return false;
    const uint64_t *l2 = ptLookupByPhys(arena, l1[i1]);
    if (!l2) return false;
    const uint32_t i2 = static_cast<uint32_t>((iova >> 21) & 0x1FFu);
    if ((l2[i2] & 0x3ull) != 0x3ull) return false;
    const uint64_t *l3 = ptLookupByPhys(arena, l2[i2]);
    const uint32_t i3 = static_cast<uint32_t>((iova >> 12) & 0x1FFu);
    if (!l3 || (l3[i3] & 0x3ull) != 0x3ull) return false;
    if (outPa) *outPa = (l3[i3] & 0x0000FFFFFFFFF000ULL) | (iova & 0xFFFull);
    if (outPte) *outPte = l3[i3];
    return true;
}

#ifndef TB376FC_A825_HOST_TEST

namespace {

static void cleanMetaCb(void *, void *va, size_t bytes) {
    a825DcacheCleanInv(va, bytes);
}

static void barrierCarveoutCb(void *, void *va, size_t bytes) {
    if (va && bytes > 0u) {
        a825DcacheCleanInv(va, bytes);
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static IOMemoryDescriptor *sCachedRelocScanoutDesc = nullptr;
static uint64_t sCachedRelocScanoutPa = 0u;

}  // namespace

int a825LoadZapAndExitSecureLocked(void) {
    const uintptr_t g = gA825.gpuSubsys.virt;
    Tb376fcA825ZapPlan plan{};
    int rc = tb376fcA825ZapBuildPlan(
        tb376fc_gpu_zap_mbn, tb376fc_gpu_zap_mbn_len,
        TB376FC_A825_ZAP_CARVEOUT_PA, TB376FC_A825_ZAP_CARVEOUT_LEN, &plan);
    if (rc != TB376FC_A825_OK) {
        gA825.v8Diag.zapPasStatus = rc;
        IOLog("[tb376fc-a825-kmd] zap_pas13 PLAN_ERR rc=%d\n", rc);
        return 0;
    }

    A825DmaBuf metaBuf{};
    const size_t metaCap = (static_cast<size_t>(plan.metadataBytes) + 0xFFFu) & ~static_cast<size_t>(0xFFFu);
    if (!a825AllocDma(metaCap, &metaBuf)) {
        gA825.v8Diag.zapPasStatus = TB376FC_A825_ERR_NOMEM;
        IOLog("[tb376fc-a825-kmd] zap_pas13 NOMEM metaCap=%u\n", static_cast<unsigned>(metaCap));
        return 0;
    }

    const IOOptionBits wcOpts = static_cast<IOOptionBits>(kIOMapAnywhere) | static_cast<IOOptionBits>(kIOMapWriteCombineCache);
    IOMemoryDescriptor *carveDesc = IODeviceMemory::withRange(
        TB376FC_A825_ZAP_CARVEOUT_PA, TB376FC_A825_ZAP_CARVEOUT_LEN);
    IOMemoryMap *carveMap = carveDesc ? carveDesc->map(wcOpts) : nullptr;
    void *carveVirt = carveMap ? reinterpret_cast<void *>(carveMap->getVirtualAddress()) : nullptr;
    if (!carveVirt) {
        if (carveMap) carveMap->release();
        if (carveDesc) carveDesc->release();
        a825FreeDma(&metaBuf);
        gA825.v8Diag.zapPasStatus = TB376FC_A825_ERR_NOMEM;
        IOLog("[tb376fc-a825-kmd] zap_pas13 CARVEOUT_MAP_FAIL pa=0x%llx\n",
              static_cast<unsigned long long>(TB376FC_A825_ZAP_CARVEOUT_PA));
        return 0;
    }

    Tb376fcA825ZapPasOps ops{nullptr, a825SmcInvokeRaw, cleanMetaCb, barrierCarveoutCb, a825SmcDelayUs};
    Tb376fcA825ZapPasResult pasRes{};
    rc = tb376fcA825ZapRunPas(
        tb376fc_gpu_zap_mbn, tb376fc_gpu_zap_mbn_len, &plan,
        TB376FC_A825_ZAP_PAS_ID,
        metaBuf.virt, metaBuf.phys, metaBuf.size,
        carveVirt, TB376FC_A825_ZAP_CARVEOUT_PA, static_cast<size_t>(TB376FC_A825_ZAP_CARVEOUT_LEN),
        &ops, &pasRes);

    carveMap->release();
    carveDesc->release();
    a825FreeDma(&metaBuf);

    gA825.v8Diag.zapPasStatus = pasRes.status;
    gA825.v8Diag.zapInitRc = pasRes.initRc;
    gA825.v8Diag.zapMemSetupRc = pasRes.memSetupRc;
    gA825.v8Diag.zapAuthRc = pasRes.authRc;

    if (rc != TB376FC_A825_OK) {
        gA825.v8Diag.zapSecureExitRc = rc;
        gA825.v8Diag.zapSecvidTrustCntl = a825GpuRd(g, 0x0F400u);
        IOLog("[tb376fc-a825-kmd] zap_pas13 FALLBACK rc=%d init=%d mem=%d auth=%d sd=%u/%d secCtrl=0x%08x (non-panicking)\n",
              rc, pasRes.initRc, pasRes.memSetupRc, pasRes.authRc,
              pasRes.shutdownIssued ? 1u : 0u, pasRes.shutdownRc, gA825.v8Diag.zapSecvidTrustCntl);
        return 0;
    }

    // Emit CP_SET_SECURE_MODE(0) (PKT7 0x66, payload 0 -> 0x70e60001, 0x00000000) on RB0 & wait idle!
    uint32_t pkt[2] = {};
    const size_t nw = tb376fcA825EncodeSetSecureMode(pkt, 2u, 0u);
    for (size_t i = 0u; i < nw; ++i) {
        gA825.rb0[gA825.rbWptr & kA825RbMask] = pkt[i];
        gA825.rbWptr = (gA825.rbWptr + 1u) & kA825RbMask;
    }
    a825DcacheCleanInv(gA825.gfxBuf.virt + 0x30000u, 0x100u);
    a825GpuWr(g, 0x00807u, gA825.rbWptr);

    bool idleOk = false;
    for (uint32_t us = 0u; us < 200000u; us += 20u) {
        const uint32_t rptr = a825GpuRd(g, 0x00806u);
        const uint32_t rbbmSt = a825GpuRd(g, 0x00012u);
        if (rptr == gA825.rbWptr && (rbbmSt & 0x80000000u) == 0u) {
            idleOk = true;
            break;
        }
        IODelay(20);
    }
    gA825.v8Diag.zapSecvidTrustCntl = a825GpuRd(g, 0x0F400u);
    if (!idleOk) {
        gA825.v8Diag.zapSecureExitRc = TB376FC_A825_ERR_TIMEOUT;
        IOLog("[tb376fc-a825-kmd] zap_pas13 SECURE_EXIT_TIMEOUT rptr=%u/%u rbbm_st=0x%x secCtrl=0x%08x\n",
              a825GpuRd(g, 0x00806u), gA825.rbWptr, a825GpuRd(g, 0x00012u), gA825.v8Diag.zapSecvidTrustCntl);
        return 0;
    }
    gA825.v8Diag.zapSecureExitRc = 0;
    gA825.v8Diag.zapLoaded = 1u;
    IOLog("[tb376fc-a825-kmd] zap_pas13 OK memBytes=0x%x retries=%u rptr=%u/%u rbbm_st=0x%x secCtrl=0x%08x\n",
          pasRes.usedMemSetupBytes, pasRes.retries, a825GpuRd(g, 0x00806u), gA825.rbWptr,
          a825GpuRd(g, 0x00012u), gA825.v8Diag.zapSecvidTrustCntl);
    return 0;
}

IOMemoryDescriptor *a825ScanoutHandoffMemory(void) {
    IOMemoryDescriptor *gopDesc = native_gop_handoff_memory();
    if (gopDesc) {
        IOByteCount segLen = 0u;
        const uint64_t pa = gopDesc->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
        const uint64_t totalLen = gopDesc->getLength();
        if ((totalLen & 0x3FFFull) == 0ull &&
            tb376fcA825ValidateScanoutWindow(
                pa, totalLen, TB376FC_A825_SCANOUT_WIDTH, TB376FC_A825_SCANOUT_HEIGHT, TB376FC_A825_SCANOUT_STRIDE) == TB376FC_A825_OK) {
            __atomic_fetch_add(&gA825.v8Diag.scanoutMaps, 1u, __ATOMIC_RELAXED);
            return gopDesc;
        }
        gopDesc->release();
        // Fall through to 16 KiB-aligned relocated scanout descriptor (0x01d48000 inside 32 MiB window)
    }

    const uint64_t relocPa = tb376fc_dpu_relocated_pa;
    if (tb376fcA825ValidateScanoutWindow(
            relocPa, TB376FC_A825_SCANOUT_MAP_LEN,
            TB376FC_A825_SCANOUT_WIDTH, TB376FC_A825_SCANOUT_HEIGHT, TB376FC_A825_SCANOUT_STRIDE) != TB376FC_A825_OK) {
        __atomic_fetch_add(&gA825.v8Diag.scanoutRejected, 1u, __ATOMIC_RELAXED);
        return nullptr;
    }
    if (gA825.lock) IOLockLock(gA825.lock);
    if (sCachedRelocScanoutDesc && sCachedRelocScanoutPa != relocPa) {
        sCachedRelocScanoutDesc->release();
        sCachedRelocScanoutDesc = nullptr;
        sCachedRelocScanoutPa = 0u;
    }
    if (!sCachedRelocScanoutDesc) {
        sCachedRelocScanoutDesc = IODeviceMemory::withRange(relocPa, TB376FC_A825_SCANOUT_MAP_LEN);
        if (sCachedRelocScanoutDesc) sCachedRelocScanoutPa = relocPa;
    }
    IOMemoryDescriptor *d = sCachedRelocScanoutDesc;
    if (d) d->retain();
    if (gA825.lock) IOLockUnlock(gA825.lock);
    if (d) {
        __atomic_fetch_add(&gA825.v8Diag.scanoutMaps, 1u, __ATOMIC_RELAXED);
    }
    return d;
}

IOReturn a825ScanoutHandoffCall(uint32_t op, task_t task, const void *in, size_t inSize, void *out, size_t outSize) {
    const IOReturn gopRc = native_gop_handoff_call(op, task, in, inSize, out, outSize);
    if (gopRc != kIOReturnNotReady) {
        if (gopRc == kIOReturnSuccess) {
            if (op == NGP_METHOD_MODE) __atomic_fetch_add(&gA825.v8Diag.scanoutModeCalls, 1u, __ATOMIC_RELAXED);
            else if (op == NGP_METHOD_PRESENT) __atomic_fetch_add(&gA825.v8Diag.scanoutPresents, 1u, __ATOMIC_RELAXED);
        }
        return gopRc;
    }

    const uint64_t relocPa = tb376fc_dpu_relocated_pa;
    if (tb376fcA825ValidateScanoutWindow(
            relocPa, TB376FC_A825_SCANOUT_MAP_LEN,
            TB376FC_A825_SCANOUT_WIDTH, TB376FC_A825_SCANOUT_HEIGHT, TB376FC_A825_SCANOUT_STRIDE) != TB376FC_A825_OK) {
        return kIOReturnNotReady;
    }

    static volatile uint64_t sSwapSeq = 0u;
    if (op == NGP_METHOD_MODE) {
        if (inSize != 0u || !out || outSize != sizeof(NGPMode)) return kIOReturnBadArgument;
        NGPMode m;
        tb376fcA825ZeroBytes(&m, sizeof(m));
        m.version = NGP_VERSION;
        m.format = NGP_BGRX8888;
        m.width = TB376FC_A825_SCANOUT_WIDTH;
        m.height = TB376FC_A825_SCANOUT_HEIGHT;
        m.stride = TB376FC_A825_SCANOUT_STRIDE;
        m.bytes = TB376FC_A825_SCANOUT_MAP_LEN;
        tb376fcA825CopyBytes(out, &m, sizeof(m));
        __atomic_fetch_add(&gA825.v8Diag.scanoutModeCalls, 1u, __ATOMIC_RELAXED);
        return kIOReturnSuccess;
    }
    if (op == NGP_METHOD_PRESENT) {
        if (!task || !in || inSize != sizeof(NGPPresent) ||
            (outSize != 0u && (!out || outSize != sizeof(NGPTransfer)))) {
            return kIOReturnBadArgument;
        }
        NGPPresent req{};
        tb376fcA825CopyBytes(&req, in, sizeof(req));
        uint64_t srcBytes64 = 0ull;
        if (tb376fcA825ValidatePresentRequest(
                req.address, req.width, req.height, req.stride, req.bytes,
                TB376FC_A825_SCANOUT_WIDTH, TB376FC_A825_SCANOUT_HEIGHT,
                kV8MaxBoBytes, &srcBytes64) != TB376FC_A825_OK) {
            return kIOReturnBadArgument;
        }
        const size_t srcBytes = static_cast<size_t>(srcBytes64);
        IOMemoryDescriptor *srcDesc = IOMemoryDescriptor::withAddressRange(req.address, srcBytes, kIODirectionOut, task);
        if (!srcDesc) return kIOReturnVMError;
        if (srcDesc->prepare(kIODirectionOut) != kIOReturnSuccess) {
            srcDesc->release();
            return kIOReturnVMError;
        }
        const IOOptionBits wcOpts = static_cast<IOOptionBits>(kIOMapAnywhere) | static_cast<IOOptionBits>(kIOMapWriteCombineCache);
        IOMemoryMap *srcMap = srcDesc->map();
        IOMemoryDescriptor *dstDesc = IODeviceMemory::withRange(relocPa, TB376FC_A825_SCANOUT_MAP_LEN);
        IOMemoryMap *dstMap = dstDesc ? dstDesc->map(wcOpts) : nullptr;
        IOReturn st = kIOReturnNoMemory;
        if (srcMap && dstMap) {
            uint8_t *dstVa = reinterpret_cast<uint8_t *>(dstMap->getVirtualAddress());
            const uint8_t *srcVa = reinterpret_cast<const uint8_t *>(srcMap->getVirtualAddress());
            const size_t dstLen = static_cast<size_t>(dstMap->getLength());
            const size_t srcLen = static_cast<size_t>(srcMap->getLength());
            if (dstVa && srcVa &&
                dstLen >= static_cast<size_t>(TB376FC_A825_SCANOUT_MAP_LEN) &&
                srcLen >= srcBytes) {
                const int brc = tb376fcA825BlitScanoutRect(
                    dstVa,
                    static_cast<size_t>(TB376FC_A825_SCANOUT_MAP_LEN),
                    TB376FC_A825_SCANOUT_WIDTH, TB376FC_A825_SCANOUT_HEIGHT, TB376FC_A825_SCANOUT_STRIDE,
                    srcVa,
                    srcLen, req.stride, 0u, 0u, req.width, req.height);
                if (brc == TB376FC_A825_OK) {
                    a825DcacheCleanInv(dstVa, static_cast<size_t>(TB376FC_A825_SCANOUT_MAP_LEN));
                    st = kIOReturnSuccess;
                } else {
                    st = kIOReturnBadArgument;
                }
            } else {
                st = kIOReturnVMError;
            }
        }
        if (dstMap) dstMap->release();
        if (dstDesc) dstDesc->release();
        if (srcMap) srcMap->release();
        srcDesc->complete(kIODirectionOut);
        srcDesc->release();
        if (st == kIOReturnSuccess) {
            const uint64_t seq = __atomic_add_fetch(&sSwapSeq, 1u, __ATOMIC_RELAXED);
            if (out && outSize == sizeof(NGPTransfer)) {
                NGPTransfer tr;
                tb376fcA825ZeroBytes(&tr, sizeof(tr));
                tr.sequence = seq;
                tr.bytes = static_cast<uint64_t>(req.width) * req.height * 4u;
                tb376fcA825CopyBytes(out, &tr, sizeof(tr));
            }
            __atomic_fetch_add(&gA825.v8Diag.scanoutPresents, 1u, __ATOMIC_RELAXED);
        }
        return st;
    }
    if (op == NGP_METHOD_WAIT_SWAP) {
        if (!in || inSize != sizeof(NGPWait) || !out || outSize != sizeof(NGPSwap)) return kIOReturnBadArgument;
        NGPWait w{};
        tb376fcA825CopyBytes(&w, in, sizeof(w));
        const uint32_t sleepMs = (w.timeout_ms > 50u) ? 50u : static_cast<uint32_t>(w.timeout_ms);
        if (sleepMs > 0u) IOSleep(sleepMs);
        return kIOReturnTimeout;
    }
    if (op == NGP_METHOD_COMPLETE_SWAP) {
        if (!in || inSize != sizeof(NGPComplete) || outSize != 0u) return kIOReturnBadArgument;
        __atomic_fetch_add(&gA825.v8Diag.scanoutPresents, 1u, __ATOMIC_RELAXED);
        return kIOReturnSuccess;
    }
    return kIOReturnUnsupported;
}

#endif  // !TB376FC_A825_HOST_TEST
