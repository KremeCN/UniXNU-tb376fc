// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB376FC Adreno 825 (Gen8.6.0, SM8735) KMD v8:
// - Pure-core ELF32/MBN-v7 Zap Shader parser & SM8735 TZ PAS (pas_id=13) loader
// - Volatile word/byte IODeviceMemory staging (0 _bzero / 0 _memmove / 0 dc zva)
// - Full TZ SMC64 INTERRUPTED + WAITQ_SLEEP/WQ_RESUME + WAITQ_ACK + EBUSY + PAS_SHUTDOWN cleanup
// - Pure-core IOVA & IB1 overflow/bounds guards
#include "Tb376fcAdreno825Internal.h"

#include <string.h>

namespace {

static inline uint16_t rdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

static inline uint32_t rdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static inline bool rangesOverlap64(uint64_t a0, uint64_t a1, uint64_t b0, uint64_t b1) {
    return (a0 < b1) && (b0 < a1);
}

static void volatileZeroIoMem(uint8_t *dst, size_t bytes) {
    size_t i = 0u;
    if ((reinterpret_cast<uintptr_t>(dst) & 3u) == 0u) {
        volatile uint32_t *wDst = reinterpret_cast<volatile uint32_t *>(dst);
        const size_t words = bytes >> 2;
        for (size_t w = 0u; w < words; ++w) {
            wDst[w] = 0u;
        }
        i = words << 2;
    }
    volatile uint8_t *bDst = dst;
    for (; i < bytes; ++i) {
        bDst[i] = 0u;
    }
}

static void volatileCopyToIoMem(uint8_t *dst, const uint8_t *src, size_t bytes) {
    size_t i = 0u;
    if ((reinterpret_cast<uintptr_t>(dst) & 3u) == 0u) {
        volatile uint32_t *wDst = reinterpret_cast<volatile uint32_t *>(dst);
        const size_t words = bytes >> 2;
        for (size_t w = 0u; w < words; ++w) {
            wDst[w] = rdLe32(src + (w << 2));
        }
        i = words << 2;
    }
    volatile uint8_t *bDst = dst;
    for (; i < bytes; ++i) {
        bDst[i] = src[i];
    }
}

constexpr uint32_t kElfPtLoad          = 1u;
constexpr uint32_t kQcomMdtTypeMask    = (7u << 24);
constexpr uint32_t kQcomMdtTypeHash    = (2u << 24);
constexpr uint32_t kQcomMdtRelocatable = (1u << 27);

}  // namespace

bool tb376fcA825IsForbiddenPhys(uint64_t physAddr, uint64_t bytes) {
    if (bytes == 0u || physAddr > UINT64_MAX - bytes) {
        return true;
    }
    const uint64_t endAddr = physAddr + bytes;
    if (rangesOverlap64(physAddr, endAddr, kA825ForbiddenRdumpBase, kA825ForbiddenRdumpEnd)) {
        return true;
    }
    if (rangesOverlap64(physAddr, endAddr, kA825ForbiddenHighBase, kA825ForbiddenHighEnd)) {
        return true;
    }
    return false;
}

int tb376fcA825CheckBoMapIova(uint64_t iova, uint64_t bytes) {
    if (bytes == 0u || (bytes & 0xFFFull) != 0u || bytes > TB376FC_A825_MAX_BO_BYTES) {
        return TB376FC_A825_ERR_ARG;
    }
    if (iova == 0ull || (iova & 0xFFFull) != 0u || iova < TB376FC_A825_VA_START) {
        return TB376FC_A825_ERR_ARG;
    }
    const uint64_t vaLimit = TB376FC_A825_VA_START + TB376FC_A825_VA_SIZE;
    if (iova >= vaLimit || bytes > vaLimit - iova) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    if (rangesOverlap64(iova, iova + bytes, UINT64_C(0x04000000), UINT64_C(0x04400000))) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    // Never allow client/test BOs to overwrite the UCHE_TRAP_BASE sink page [0x1fffffffff000, 0x200000000000).
    if (rangesOverlap64(iova, iova + bytes, UINT64_C(0x0001fffffffff000), UINT64_C(0x0002000000000000))) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    return TB376FC_A825_OK;
}

bool tb376fcA825ClientVaWindow(uint32_t ownerClientId, uint64_t *outStart, uint64_t *outSize) {
    if (ownerClientId == 0u || ownerClientId > 64u || !outStart || !outSize) {
        return false;
    }
    const uint32_t slot = ownerClientId - 1u;
    // Skip slot index 31 because [0x1f010000000, 0x2000fe00000) straddles UCHE_TRAP_BASE (0x1fffffffff000).
    const uint32_t effSlot = (slot >= 31u) ? (slot + 1u) : slot;
    *outStart = UINT64_C(0x0000000010000000) + static_cast<uint64_t>(effSlot) * TB376FC_A825_CLIENT_VA_BYTES;
    *outSize = TB376FC_A825_CLIENT_VA_BYTES - UINT64_C(0x00200000);
    return true;
}

int tb376fcA825CheckClientBoMapIova(uint32_t ownerClientId, uint64_t iova, uint64_t bytes) {
    const int baseRc = tb376fcA825CheckBoMapIova(iova, bytes);
    if (baseRc != TB376FC_A825_OK) {
        return baseRc;
    }
    if (ownerClientId == 0u) {
        return TB376FC_A825_OK;
    }
    uint64_t vaStart = 0ull, vaSize = 0ull;
    if (!tb376fcA825ClientVaWindow(ownerClientId, &vaStart, &vaSize)) {
        return TB376FC_A825_ERR_ARG;
    }
    const uint64_t vaEnd = vaStart + vaSize;
    if (iova < vaStart || iova >= vaEnd || bytes > vaEnd - iova) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    return TB376FC_A825_OK;
}

int tb376fcA825CheckIbRangeInBo(uint64_t boIova, uint64_t boBytes, uint64_t ibIova, uint32_t dwords) {
    if (ibIova == 0ull || (ibIova & 3ull) != 0ull || dwords == 0u || dwords > 0xFFFFFu) {
        return TB376FC_A825_ERR_ARG;
    }
    if (boIova == 0ull || boBytes == 0ull || boIova > UINT64_MAX - boBytes) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    const uint64_t ibBytes = static_cast<uint64_t>(dwords) * 4ull;
    if (ibIova < boIova || (ibIova - boIova) > boBytes || ibBytes > boBytes - (ibIova - boIova)) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    return TB376FC_A825_OK;
}

int tb376fcA825CheckSubmitIb(
    uint32_t ownerClientId,
    uint64_t boIova,
    uint64_t boBytes,
    uint64_t ibHandle,
    uint64_t ibIova,
    uint32_t dwords) {
    if (ibIova == 0ull || (ibIova & 3ull) != 0ull || dwords == 0u || dwords > 0xFFFFFu) {
        return TB376FC_A825_ERR_ARG;
    }
    if (ownerClientId != 0u) {
        if (ibHandle == 0ull) {
            return TB376FC_A825_ERR_ARG;
        }
        uint64_t vaStart = 0ull, vaSize = 0ull;
        if (!tb376fcA825ClientVaWindow(ownerClientId, &vaStart, &vaSize)) {
            return TB376FC_A825_ERR_ARG;
        }
        const uint64_t ibBytes = static_cast<uint64_t>(dwords) * 4ull;
        const uint64_t vaEnd = vaStart + vaSize;
        if (ibIova < vaStart || ibIova >= vaEnd || ibBytes > vaEnd - ibIova) {
            return TB376FC_A825_ERR_BOUNDS;
        }
    }
    if (ibHandle != 0ull) {
        return tb376fcA825CheckIbRangeInBo(boIova, boBytes, ibIova, dwords);
    }
    return TB376FC_A825_OK;
}

bool tb376fcA825ShouldRecoverFault(
    uint32_t timeoutMs,
    uint32_t rptr,
    uint32_t wptr,
    uint32_t cpIntG,
    uint32_t brInt,
    uint32_t bvInt,
    uint32_t cb0Fsr) {
    if (cpIntG != 0u || brInt != 0u || bvInt != 0u) {
        return true;
    }
    if ((cb0Fsr & ~UINT32_C(0x600)) != 0u) {
        return true;
    }
    if (timeoutMs >= 1000u && rptr != wptr) {
        return true;
    }
    return false;
}

int tb376fcA825ZapBuildPlan(
    const uint8_t *mbn,
    size_t mbnBytes,
    uint64_t carveoutPhys,
    uint64_t carveoutCapBytes,
    Tb376fcA825ZapPlan *outPlan) {
    if (!mbn || !outPlan || carveoutCapBytes == 0u) {
        return TB376FC_A825_ERR_ARG;
    }
    tb376fcA825ZeroBytes(outPlan, sizeof(*outPlan));
    if ((carveoutPhys & 0xFFFull) != 0u || (carveoutCapBytes & 0xFFFull) != 0u ||
        carveoutPhys >= kA825Phys36Limit || carveoutCapBytes > kA825Phys36Limit - carveoutPhys ||
        tb376fcA825IsForbiddenPhys(carveoutPhys, carveoutCapBytes)) {
        return TB376FC_A825_ERR_FORBIDDEN_PA;
    }
    if (mbnBytes < 52u || mbn[0] != 0x7Fu || mbn[1] != 'E' || mbn[2] != 'L' || mbn[3] != 'F' ||
        mbn[4] != 1u || mbn[5] != 1u) {
        return TB376FC_A825_ERR_ELF_FMT;
    }
    const uint32_t phoff = rdLe32(mbn + 28u);
    const uint16_t phentsize = rdLe16(mbn + 42u);
    const uint16_t phnum = rdLe16(mbn + 44u);
    if (phoff < 52u || phentsize != 32u || phnum < 2u || phnum > 32u) {
        return TB376FC_A825_ERR_ELF_FMT;
    }
    const uint32_t phTableBytes = static_cast<uint32_t>(phnum) * 32u;
    if (phoff > mbnBytes || phTableBytes > mbnBytes - phoff) {
        return TB376FC_A825_ERR_ELF_FMT;
    }
    outPlan->elfHdrBytes = phoff + phTableBytes;

    uint32_t minAddr = 0xFFFFFFFFu;
    uint32_t maxRawEnd = 0u;
    bool haveHash = false;
    for (uint16_t i = 0u; i < phnum; ++i) {
        const uint8_t *ph = mbn + phoff + static_cast<size_t>(i) * 32u;
        const uint32_t pType   = rdLe32(ph + 0u);
        const uint32_t pOffset = rdLe32(ph + 4u);
        const uint32_t pPaddr  = rdLe32(ph + 12u);
        const uint32_t pFilesz = rdLe32(ph + 16u);
        const uint32_t pMemsz  = rdLe32(ph + 20u);
        const uint32_t pFlags  = rdLe32(ph + 24u);
        const uint32_t mdtType = (pFlags & kQcomMdtTypeMask);

        if (mdtType == kQcomMdtTypeHash) {
            if (haveHash || pFilesz == 0u || pOffset > mbnBytes || pFilesz > mbnBytes - pOffset) {
                return TB376FC_A825_ERR_ELF_FMT;
            }
            haveHash = true;
            outPlan->hashOffset = pOffset;
            outPlan->hashBytes = pFilesz;
            continue;
        }
        if (pType != kElfPtLoad || pMemsz == 0u || mdtType == kQcomMdtTypeMask) {
            continue;
        }
        if (pFilesz > pMemsz || pOffset > mbnBytes || pFilesz > mbnBytes - pOffset ||
            pPaddr > 0xFFFFF000u - pMemsz || outPlan->loadSegCount >= kA825ZapMaxLoadSegs) {
            return TB376FC_A825_ERR_ELF_FMT;
        }
        Tb376fcA825ZapSegment &seg = outPlan->loadSegs[outPlan->loadSegCount++];
        seg.fileOffset = pOffset;
        seg.fileBytes  = pFilesz;
        seg.memBytes   = pMemsz;
        seg.paddr      = pPaddr;
        seg.flags      = pFlags;
        if ((pFlags & kQcomMdtRelocatable) != 0u) {
            outPlan->relocatable = true;
        }
        const uint32_t alignedBase = (pPaddr & ~0xFFFu);
        if (alignedBase < minAddr) {
            minAddr = alignedBase;
        }
        const uint32_t endAddr = pPaddr + pMemsz;
        if (endAddr > maxRawEnd) {
            maxRawEnd = endAddr;
        }
    }
    if (!haveHash || outPlan->loadSegCount == 0u || minAddr >= maxRawEnd) {
        return TB376FC_A825_ERR_ELF_FMT;
    }
    if (!outPlan->relocatable && static_cast<uint64_t>(minAddr) != carveoutPhys) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    const uint32_t maxAligned = (maxRawEnd + 0xFFFu) & ~0xFFFu;
    if (maxAligned <= minAddr) {
        return TB376FC_A825_ERR_ELF_FMT;
    }
    outPlan->minAddr = minAddr;
    outPlan->maxAddrAligned = maxAligned;
    outPlan->memSetupBytes = maxAligned - minAddr;
    outPlan->rawLoadSpanBytes = maxRawEnd - minAddr;
    outPlan->metadataBytes = outPlan->elfHdrBytes + outPlan->hashBytes;
    if (outPlan->memSetupBytes > carveoutCapBytes || outPlan->rawLoadSpanBytes > carveoutCapBytes) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    return TB376FC_A825_OK;
}

int tb376fcA825ZapAssembleMetadata(
    const uint8_t *mbn,
    size_t mbnBytes,
    const Tb376fcA825ZapPlan *plan,
    uint8_t *outMeta,
    size_t metaCapBytes,
    size_t *outMetaBytes) {
    if (!mbn || !plan || !outMeta || plan->metadataBytes == 0u) {
        return TB376FC_A825_ERR_ARG;
    }
    if (metaCapBytes < plan->metadataBytes ||
        plan->elfHdrBytes > mbnBytes ||
        plan->hashOffset > mbnBytes ||
        plan->hashBytes > mbnBytes - plan->hashOffset) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    tb376fcA825ZeroBytes(outMeta, metaCapBytes);
    tb376fcA825CopyBytes(outMeta, mbn, plan->elfHdrBytes);
    tb376fcA825CopyBytes(outMeta + plan->elfHdrBytes, mbn + plan->hashOffset, plan->hashBytes);
    if (outMetaBytes) {
        *outMetaBytes = plan->metadataBytes;
    }
    return TB376FC_A825_OK;
}

int tb376fcA825ZapStageCarveout(
    const uint8_t *mbn,
    size_t mbnBytes,
    const Tb376fcA825ZapPlan *plan,
    uint8_t *carveoutVirt,
    size_t carveoutBytes) {
    if (!mbn || !plan || !carveoutVirt || plan->loadSegCount == 0u) {
        return TB376FC_A825_ERR_ARG;
    }
    if (carveoutBytes < plan->memSetupBytes) {
        return TB376FC_A825_ERR_BOUNDS;
    }
    const uint32_t relocBase = plan->relocatable ? plan->minAddr : 0u;
    for (uint32_t i = 0u; i < plan->loadSegCount; ++i) {
        const Tb376fcA825ZapSegment &seg = plan->loadSegs[i];
        if (seg.paddr < relocBase || seg.fileOffset > mbnBytes || seg.fileBytes > mbnBytes - seg.fileOffset) {
            return TB376FC_A825_ERR_ELF_FMT;
        }
        const size_t dstOff = static_cast<size_t>(seg.paddr - relocBase);
        if (dstOff > carveoutBytes || seg.memBytes > carveoutBytes - dstOff) {
            return TB376FC_A825_ERR_BOUNDS;
        }
    }
    volatileZeroIoMem(carveoutVirt, carveoutBytes);
    for (uint32_t i = 0u; i < plan->loadSegCount; ++i) {
        const Tb376fcA825ZapSegment &seg = plan->loadSegs[i];
        const size_t dstOff = static_cast<size_t>(seg.paddr - relocBase);
        if (seg.fileBytes > 0u) {
            volatileCopyToIoMem(carveoutVirt + dstOff, mbn + seg.fileOffset, seg.fileBytes);
        }
    }
    return TB376FC_A825_OK;
}

int64_t tb376fcA825SmcCallRetry(
    Tb376fcA825SmcInvokeFn fn,
    void *cookie,
    Tb376fcA825SmcDelayUsFn delayFn,
    uint64_t fnId,
    uint64_t argInfo,
    uint64_t a0,
    uint64_t a1,
    uint64_t a2,
    uint64_t *outRes1,
    uint32_t *outRetries) {
    if (!fn) {
        return TB376FC_A825_ERR_ARG;
    }
    uint64_t curFn = fnId;
    uint64_t curArgInfo = argInfo;
    uint64_t curA0 = a0;
    uint64_t curA1 = a1;
    uint64_t curA2 = a2;
    uint64_t curX6 = 0u;
    uint32_t retries = 0u;
    for (;;) {
        uint64_t r1 = 0u;
        uint64_t r2 = 0u;
        uint64_t nextX6 = 0u;
        const int64_t st = fn(cookie, curFn, curArgInfo, curA0, curA1, curA2, 0u, curX6, &r1, &r2, &nextX6);
        if (st == 0) {
            if (outRes1) *outRes1 = r1;
            if (outRetries) *outRetries = retries;
            return 0;
        }
        if (retries < kA825SmcMaxRetries) {
            if (st == 1) { // INTERRUPTED
                curX6 = nextX6;
                ++retries;
                continue;
            }
            if (st == 2) { // WAITQ_SLEEP -> ~1ms delay + WQ_RESUME(0x42002402, arginfo=1, a0=x2, x6=session)
                if (delayFn) delayFn(cookie, 1000u);
                curFn = kA825SmcWqResume;
                curArgInfo = 1u;
                curA0 = r2;
                curA1 = 0u;
                curA2 = 0u;
                curX6 = nextX6;
                ++retries;
                continue;
            }
            if (st == 3) { // WAITQ_ACK -> WQ_ACK(0x42002401, arginfo=1, a0=x1, x6=session)
                curFn = kA825SmcWqAck;
                curArgInfo = 1u;
                curA0 = r1;
                curA1 = 0u;
                curA2 = 0u;
                curX6 = nextX6;
                ++retries;
                continue;
            }
            if (st == -6 || st == -12) { // EBUSY / V2_EBUSY -> ~5ms delay + retry original FID
                if (delayFn) delayFn(cookie, 5000u);
                curFn = fnId;
                curArgInfo = argInfo;
                curA0 = a0;
                curA1 = a1;
                curA2 = a2;
                curX6 = 0u;
                ++retries;
                continue;
            }
        }
        if (outRes1) *outRes1 = r1;
        if (outRetries) *outRetries = retries;
        return st;
    }
}

int tb376fcA825ZapRunPas(
    const uint8_t *mbn,
    size_t mbnBytes,
    const Tb376fcA825ZapPlan *plan,
    uint32_t pasId,
    void *metaVirt,
    uint64_t metaPhys,
    size_t metaCapBytes,
    void *carveoutVirt,
    uint64_t carveoutPhys,
    size_t carveoutBytes,
    const Tb376fcA825ZapPasOps *ops,
    Tb376fcA825ZapPasResult *outRes) {
    Tb376fcA825ZapPasResult local{};
    if (!mbn || !plan || !metaVirt || !carveoutVirt || !ops || !ops->smcInvoke) {
        local.status = TB376FC_A825_ERR_ARG;
        if (outRes) *outRes = local;
        return local.status;
    }
    if ((metaPhys & 0xFFFull) != 0u || metaPhys >= kA825Phys36Limit ||
        tb376fcA825IsForbiddenPhys(metaPhys, metaCapBytes) ||
        (carveoutPhys & 0xFFFull) != 0u || carveoutPhys >= kA825Phys36Limit ||
        tb376fcA825IsForbiddenPhys(carveoutPhys, carveoutBytes)) {
        local.status = TB376FC_A825_ERR_FORBIDDEN_PA;
        if (outRes) *outRes = local;
        return local.status;
    }
    size_t metaLen = 0u;
    int rc = tb376fcA825ZapAssembleMetadata(mbn, mbnBytes, plan, static_cast<uint8_t *>(metaVirt), metaCapBytes, &metaLen);
    if (rc != TB376FC_A825_OK) {
        local.status = rc;
        if (outRes) *outRes = local;
        return rc;
    }
    if (ops->cacheCleanMeta) {
        ops->cacheCleanMeta(ops->cookie, metaVirt, metaCapBytes);
    }

    auto issueBestEffortShutdown = [&]() {
        uint32_t sr = 0u;
        const int64_t sdRc = tb376fcA825SmcCallRetry(
            ops->smcInvoke, ops->cookie, ops->delayUs,
            kA825SmcPasShutdown, kA825SmcArgInfoPasAuth, pasId, 0u, 0u, nullptr, &sr);
        local.retries += sr;
        local.shutdownIssued = true;
        local.shutdownRc = static_cast<int32_t>(sdRc);
    };

    uint32_t r = 0u;
    const int64_t initRc = tb376fcA825SmcCallRetry(
        ops->smcInvoke, ops->cookie, ops->delayUs, kA825SmcPasInitImage, kA825SmcArgInfoPasInit,
        pasId, metaPhys, 0u, nullptr, &r);
    local.retries += r;
    local.initRc = static_cast<int32_t>(initRc);
    if (initRc != 0) {
        local.status = TB376FC_A825_ERR_PAS_INIT;
        if (outRes) *outRes = local;
        return local.status;
    }

    uint32_t setupBytes = plan->memSetupBytes;
    int64_t memRc = tb376fcA825SmcCallRetry(
        ops->smcInvoke, ops->cookie, ops->delayUs, kA825SmcPasMemSetup, kA825SmcArgInfoPasMem,
        pasId, carveoutPhys, setupBytes, nullptr, &r);
    local.retries += r;
    if (memRc != 0 && carveoutBytes > setupBytes) {
        setupBytes = static_cast<uint32_t>(carveoutBytes);
        memRc = tb376fcA825SmcCallRetry(
            ops->smcInvoke, ops->cookie, ops->delayUs, kA825SmcPasMemSetup, kA825SmcArgInfoPasMem,
            pasId, carveoutPhys, setupBytes, nullptr, &r);
        local.retries += r;
    }
    local.memSetupRc = static_cast<int32_t>(memRc);
    local.usedMemSetupBytes = setupBytes;
    if (memRc != 0) {
        issueBestEffortShutdown();
        local.status = TB376FC_A825_ERR_PAS_MEM;
        if (outRes) *outRes = local;
        return local.status;
    }

    rc = tb376fcA825ZapStageCarveout(mbn, mbnBytes, plan, static_cast<uint8_t *>(carveoutVirt), carveoutBytes);
    if (rc != TB376FC_A825_OK) {
        issueBestEffortShutdown();
        local.status = rc;
        if (outRes) *outRes = local;
        return rc;
    }
    if (ops->barrierCarveout) {
        ops->barrierCarveout(ops->cookie, carveoutVirt, carveoutBytes);
    }

    const int64_t authRc = tb376fcA825SmcCallRetry(
        ops->smcInvoke, ops->cookie, ops->delayUs, kA825SmcPasAuthAndReset, kA825SmcArgInfoPasAuth,
        pasId, 0u, 0u, nullptr, &r);
    local.retries += r;
    local.authRc = static_cast<int32_t>(authRc);
    if (authRc != 0) {
        issueBestEffortShutdown();
        local.status = TB376FC_A825_ERR_PAS_AUTH;
        if (outRes) *outRes = local;
        return local.status;
    }
    local.status = TB376FC_A825_OK;
    if (outRes) {
        *outRes = local;
    }
    return TB376FC_A825_OK;
}
