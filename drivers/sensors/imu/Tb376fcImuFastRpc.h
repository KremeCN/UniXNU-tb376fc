/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * Lenovo TB376FC (SM8735P) IMU — Minimal ADSP FastRPC (sensorspd) +
 * adsp_listener_next2 Codec + ARM SMMUv2 CB13 3-Level 4K LPAE Helpers.
 * Freestanding, -mgeneral-regs-only, 0 FP/SIMD, 0 libc builtins.
 */
#ifndef TB376FC_IMU_FASTRPC_H
#define TB376FC_IMU_FASTRPC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

namespace tb376fc_imu_frpc {

static constexpr uint32_t kSensorsPd         = 3u;
static constexpr uint64_t kSensorsSidHi      = 4ull; /* DT compute-cb@2 reg=<0x04> */
static constexpr uint64_t kSensorsCtxFlags   = 2ull; /* frpc-adsprpc.ko pd==3 -> |2 */
static constexpr uint32_t kClientPid         = 0x1001u;
static constexpr uint32_t kTidCtrl           = 0x1001u;
static constexpr uint32_t kTidListener       = 0x1002u;

static constexpr uint32_t kHandleRemotectl   = 0u;
static constexpr uint32_t kHandleInitAttach  = 1u;
static constexpr uint32_t kHandleListener    = 3u;
static constexpr uint32_t kHandleListener1   = 7u; /* _const_adsp_listener1_handle */
static constexpr uint32_t kHandleRemotectl1  = 8u; /* _const_remotectl1_handle */

static constexpr uint32_t kScInitAttach      = 0x00010000u; /* m=0, in=1, out=0 */
static constexpr uint32_t kScRemotectlOpen   = 0x00020200u; /* m=0, in=2, out=2 */
static constexpr uint32_t kScRemotectlClose  = 0x01010200u; /* m=1, in=1, out=2 */
static constexpr uint32_t kScRemotectl1Open  = 0x02020200u; /* m=2, in=2, out=2 */
static constexpr uint32_t kScRemotectl1Close = 0x03010200u; /* m=3, in=1, out=2 */
static constexpr uint32_t kScListenerInit2   = 0x03000000u; /* m=3, in=0, out=0 */
static constexpr uint32_t kScListenerNext2   = 0x04020200u; /* m=4, in=2, out=2 */
static constexpr uint32_t kScListenerGetIn2  = 0x05010200u; /* m=5, in=1, out=2 */
static constexpr uint32_t kScListener1Init2  = 0x05000000u; /* m=5, in=0, out=0 */
static constexpr uint32_t kScListener1Next2  = 0x06020200u; /* m=6, in=2, out=2 */
static constexpr uint32_t kScListener1GetIn2 = 0x07010200u; /* m=7, in=1, out=2 */
static constexpr uint32_t kScDefaultRegV0    = 0x00000000u; /* m=0, in=0, out=0 */
static constexpr uint32_t kScDefaultRegV1    = 0x02000000u; /* m=2, in=0, out=0 */

static constexpr uint32_t kSmqMsgBytes       = 40u;
static constexpr uint32_t kSmqRspMinBytes    = 16u;
static constexpr uint32_t kMaxMetaBufs       = 8u;
static constexpr uint32_t kMaxReverseBufs    = 8u;

/* SMMU CB13 constants (apps_smmu@0x15000000, DT compute-cb@2) */
static constexpr uint64_t kSmmuBase          = 0x15000000ull;
static constexpr uint64_t kSmmuSize          = 0x00100000ull;
static constexpr uint32_t kSmmuBankImu       = 13u; /* Free CB (CB0/2/3/10/11/12/82 used) */
static constexpr uint32_t kSmmuSidSns0       = 0x1004u;
static constexpr uint32_t kSmmuMaskSns0      = 0x0080u;
static constexpr uint32_t kSmmuSidSns1       = 0x1044u;
static constexpr uint32_t kSmmuMaskSns1      = 0x0020u;
static constexpr uint32_t kSmmuIovaBase      = 0x81000000u;
static constexpr uint32_t kSmmuDmaBytes      = 0x00040000u; /* 256 KiB (64 x 4K pages) */
static constexpr uint32_t kSmmuPtPoolBytes   = 0x00010000u; /* 64 KiB (16 x 4K pages) */

static inline void zeroMem(void *dst, size_t n) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0u; i < n; ++i) p[i] = 0u;
}

static inline void copyMem(void *dst, const void *src, size_t n) {
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const uint8_t *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0u; i < n; ++i) d[i] = s[i];
}

static inline uint32_t rd32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

static inline uint64_t rd64(const uint8_t *p) {
    return static_cast<uint64_t>(rd32(p)) | (static_cast<uint64_t>(rd32(p + 4u)) << 32);
}

static inline void wr32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

static inline void wr64(uint8_t *p, uint64_t v) {
    wr32(p, static_cast<uint32_t>(v & 0xFFFFFFFFull));
    wr32(p + 4u, static_cast<uint32_t>((v >> 32) & 0xFFFFFFFFull));
}

static inline uint64_t makeSensorsPhys(uint32_t iova32) {
    return (kSensorsSidHi << 32) | static_cast<uint64_t>(iova32);
}

static inline uint64_t makeSensorsCtx(uint64_t seqId) {
    /* Match frpc-adsprpc.ko @ 0x803c..0x972c: bits [5:2] zero, bits [1:0]=2 (pd==3) */
    return (seqId << 6) | kSensorsCtxFlags;
}

static inline uint32_t scMethod(uint32_t sc) { return (sc >> 24) & 0x1Fu; }
static inline uint32_t scInBufs(uint32_t sc) { return (sc >> 16) & 0xFFu; }
static inline uint32_t scOutBufs(uint32_t sc) { return (sc >> 8) & 0xFFu; }

struct BufDesc {
    uint32_t iova32; /* 4K-aligned IOVA for this buffer */
    uint32_t len;    /* Byte length (0 for empty buffer) */
};

/* Build 4K-aligned FastRPC metadata page (exact frpc-adsprpc.ko fastrpc_get_args layout)
 * and 40-byte SMQ wire message for fastrpcglink-apps-dsp. */
static inline bool buildSmqInvoke(
    uint8_t *metaVa,
    uint32_t metaIova32,
    uint32_t pid,
    uint32_t tid,
    uint64_t ctx,
    uint32_t handle,
    uint32_t sc,
    const BufDesc *bufs,
    uint32_t bufCount,
    uint8_t outMsg[kSmqMsgBytes]) {
    if (!metaVa || !outMsg || bufCount > kMaxMetaBufs) return false;
    zeroMem(metaVa, 0x1000u);

    /* Offset 0:      rpra[n]  (16B each: { u64 pv, u64 len })
     * Offset 16*n:   list[n]  (8B each:  { u32 num, u32 pgidx })
     * Offset 24*n:   pages[n] (16B each: { u64 addr, u64 size }) */
    const uint32_t listOff  = 16u * bufCount;
    const uint32_t pagesOff = 24u * bufCount;
    for (uint32_t i = 0u; i < bufCount; ++i) {
        const uint32_t len = bufs ? bufs[i].len : 0u;
        const uint64_t phys = (len != 0u) ? makeSensorsPhys(bufs[i].iova32) : 0ull;
        const uint64_t pgSz = (len != 0u) ? ((static_cast<uint64_t>(len) + 0xFFFull) & ~0xFFFull) : 0ull;
        wr64(metaVa + i * 16u + 0u, phys);
        wr64(metaVa + i * 16u + 8u, static_cast<uint64_t>(len));
        wr32(metaVa + listOff + i * 8u + 0u, (len != 0u) ? 1u : 0u);
        wr32(metaVa + listOff + i * 8u + 4u, i);
        wr64(metaVa + pagesOff + i * 16u + 0u, phys & ~0xFFFull);
        wr64(metaVa + pagesOff + i * 16u + 8u, pgSz);
    }

    /* Match frpc-adsprpc.ko @ 0x8c58 + 0x9758: msg_size = 40*n + 0x1E4, page_size = ALIGN_4K (>= 0x1000 even when n==0!) */
    const uint64_t usedSz = static_cast<uint64_t>(bufCount) * 40ull + 0x1E4ull;
    const uint64_t pageSz = (usedSz + 0xFFFull) & ~0xFFFull;
    wr32(outMsg + 0u,  pid);
    wr32(outMsg + 4u,  tid);
    wr64(outMsg + 8u,  ctx);
    wr32(outMsg + 16u, handle);
    wr32(outMsg + 20u, sc);
    wr64(outMsg + 24u, makeSensorsPhys(metaIova32));
    wr64(outMsg + 32u, pageSz);
    return true;
}

static inline bool parseSmqResponse(
    const uint8_t *rx, uint32_t rxLen, uint64_t *outCtx, int32_t *outRetval) {
    if (!rx || rxLen < kSmqRspMinBytes || !outCtx || !outRetval) return false;
    *outCtx = rd64(rx + 0u);
    *outRetval = static_cast<int32_t>(rd32(rx + 8u));
    return true;
}

/* Unpack adsp_listener_next2 packed inBufs -> input slices + output buffer capacities */
struct UnpackedCall {
    uint32_t inCount;
    uint32_t outCount;
    const uint8_t *inPtr[kMaxReverseBufs];
    uint32_t inLen[kMaxReverseBufs];
    uint32_t outCap[kMaxReverseBufs];
};

static inline bool unpackListenerInBufs(
    uint32_t sc, const uint8_t *buf, uint32_t bufLen, UnpackedCall *out) {
    if (!out) return false;
    zeroMem(out, sizeof(*out));
    const uint32_t nIn = scInBufs(sc);
    const uint32_t nOut = scOutBufs(sc);
    if (nIn > kMaxReverseBufs || nOut > kMaxReverseBufs) return false;
    if ((nIn > 0u || nOut > 0u) && !buf) return false;
    out->inCount = nIn;
    out->outCount = nOut;
    uint32_t pos = 0u;
    for (uint32_t i = 0u; i < nIn; ++i) {
        if (bufLen < 4u || pos > bufLen - 4u) return false;
        const uint32_t l = rd32(buf + pos);
        pos += 4u;
        if (l > 0u) {
            if (pos > UINT32_MAX - 7u) return false;
            pos = (pos + 7u) & ~7u;
            if (pos > bufLen || l > bufLen - pos) return false;
            out->inPtr[i] = buf + pos;
            out->inLen[i] = l;
            pos += l;
        }
    }
    for (uint32_t j = 0u; j < nOut; ++j) {
        if (bufLen < 4u || pos > bufLen - 4u) return false;
        out->outCap[j] = rd32(buf + pos);
        pos += 4u;
    }
    return true;
}

/* Pack adsp_listener_next2 reply outBufs (matches libsdsprpc.so 0x53960 8-byte alignment) */
static inline bool packListenerOutBufs(
    uint32_t outCount,
    const uint8_t *const *outPtrs,
    const uint32_t *outLens,
    uint8_t *dst,
    uint32_t dstCap,
    uint32_t *outTotalLen) {
    if (!dst || !outTotalLen || outCount > kMaxReverseBufs) return false;
    uint32_t pos = 0u;
    for (uint32_t j = 0u; j < outCount; ++j) {
        const uint32_t l = outLens ? outLens[j] : 0u;
        if (dstCap < 4u || pos > dstCap - 4u) return false;
        wr32(dst + pos, l);
        pos += 4u;
        if (l > 0u) {
            if (!outPtrs || !outPtrs[j]) return false;
            if (pos > UINT32_MAX - 7u) return false;
            const uint32_t aligned = (pos + 7u) & ~7u;
            if (aligned > dstCap || l > dstCap - aligned) return false;
            while (pos < aligned) dst[pos++] = 0u;
            copyMem(dst + pos, outPtrs[j], l);
            pos += l;
        }
    }
    *outTotalLen = pos;
    return true;
}

/* Pure-integer 3-level 4K Stage-1 LPAE page table builder for 32-bit IOVA [0x81000000, +bytes) */
static inline bool buildSmmuCb13PageTables(
    void *ptPoolVa, uint64_t ptPoolPa, uint32_t ptPoolBytes,
    uint32_t iovaBase, uint64_t dmaPa, uint32_t dmaBytes) {
    if (!ptPoolVa || ptPoolBytes < 0x3000u || (ptPoolPa & 0xFFFull) != 0ull ||
        (iovaBase & 0xFFFull) != 0u || (dmaPa & 0xFFFull) != 0ull ||
        dmaBytes == 0u || (dmaBytes & 0xFFFull) != 0u || dmaBytes > 0x200000u) {
        return false;
    }
    if (iovaBase > UINT32_MAX - (dmaBytes - 1u)) return false;
    /* Ensure range fits within one 2 MiB L2 block (e.g. 0x81000000..0x81040000) */
    if (((iovaBase + dmaBytes - 1u) >> 21) != (iovaBase >> 21)) return false;
    zeroMem(ptPoolVa, 0x3000u);
    uint64_t *l1 = static_cast<uint64_t *>(ptPoolVa);
    uint64_t *l2 = l1 + 512u;
    uint64_t *l3 = l2 + 512u;
    const uint64_t l2Pa = ptPoolPa + 0x1000ull;
    const uint64_t l3Pa = ptPoolPa + 0x2000ull;
    const uint32_t l1Idx = (iovaBase >> 30) & 0x3u;
    const uint32_t l2Idx = (iovaBase >> 21) & 0x1FFu;
    const uint32_t l3Start = (iovaBase >> 12) & 0x1FFu;
    const uint32_t pages = dmaBytes >> 12;
    /* Table descriptors: type=0b11. Leaf 4K PTE: type=0b11, AttrIdx=0 (WB), AP=0b01 (RW), SH=0b11 (ISH), AF=1, XN=3 */
    l1[l1Idx] = (l2Pa & 0x0000FFFFFFFFF000ull) | 0x3ull;
    l2[l2Idx] = (l3Pa & 0x0000FFFFFFFFF000ull) | 0x3ull;
    const uint64_t leafAttr = 0x3ull | (1ull << 6) | (3ull << 8) | (1ull << 10) | (3ull << 53);
    for (uint32_t p = 0u; p < pages; ++p) {
        const uint64_t pa = dmaPa + (static_cast<uint64_t>(p) << 12);
        l3[l3Start + p] = (pa & 0x0000FFFFFFFFF000ull) | leafAttr;
    }
    return true;
}

static inline uint64_t walkSmmuCb13PageTables(const void *ptPoolVa, uint32_t iova) {
    if (!ptPoolVa) return 0ull;
    const uint64_t *l1 = static_cast<const uint64_t *>(ptPoolVa);
    const uint64_t *l2 = l1 + 512u;
    const uint64_t *l3 = l2 + 512u;
    const uint64_t e1 = l1[(iova >> 30) & 0x3u];
    if ((e1 & 0x3ull) != 0x3ull) return 0ull;
    const uint64_t e2 = l2[(iova >> 21) & 0x1FFu];
    if ((e2 & 0x3ull) != 0x3ull) return 0ull;
    const uint64_t e3 = l3[(iova >> 12) & 0x1FFu];
    if ((e3 & 0x3ull) != 0x3ull) return 0ull;
    return (e3 & 0x0000FFFFFFFFF000ull) | static_cast<uint64_t>(iova & 0xFFFull);
}

}  // namespace tb376fc_imu_frpc

#endif /* TB376FC_IMU_FASTRPC_H */
