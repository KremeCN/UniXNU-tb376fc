/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Internal freestanding helpers for Iris 3.3 VPU driver.
 * Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, 0 WC-unsafe builtins.
 */
#ifndef TB376FC_IRIS_VPU_INTERNAL_H
#define TB376FC_IRIS_VPU_INTERNAL_H

#include "Tb376fcVpu.h"

namespace tb376fc_vpu_detail {

static inline void vpuZero(void *dst, size_t n) {
    uint8_t *base = static_cast<uint8_t *>(dst);
    volatile uint8_t *p = base;
    size_t i = 0u;
    while (i < n && ((reinterpret_cast<uintptr_t>(base + i) & 7u) != 0u)) {
        p[i] = 0u;
        ++i;
    }
    while ((n - i) >= 8u) {
        *reinterpret_cast<volatile uint64_t *>(base + i) = 0ull;
        i += 8u;
    }
    while (i < n) {
        p[i] = 0u;
        ++i;
    }
}

static inline void vpuCopy(void *dst, const void *src, size_t n) {
    uint8_t *db = static_cast<uint8_t *>(dst);
    const uint8_t *sb = static_cast<const uint8_t *>(src);
    volatile uint8_t *d = db;
    const volatile uint8_t *s = sb;
    size_t i = 0u;
    if (((reinterpret_cast<uintptr_t>(db) ^ reinterpret_cast<uintptr_t>(sb)) & 7u) == 0u) {
        while (i < n && ((reinterpret_cast<uintptr_t>(db + i) & 7u) != 0u)) {
            d[i] = s[i];
            ++i;
        }
        while ((n - i) >= 8u) {
            *reinterpret_cast<volatile uint64_t *>(db + i) =
                *reinterpret_cast<const volatile uint64_t *>(sb + i);
            i += 8u;
        }
    }
    while (i < n) {
        d[i] = s[i];
        ++i;
    }
}

static inline uint16_t rdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

static inline uint32_t rdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static inline uint64_t rdLe64(const uint8_t *p) {
    return static_cast<uint64_t>(rdLe32(p)) | (static_cast<uint64_t>(rdLe32(p + 4u)) << 32);
}

static inline void wrLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

static inline void wrLe64(uint8_t *p, uint64_t v) {
    wrLe32(p, static_cast<uint32_t>(v & 0xffffffffu));
    wrLe32(p + 4u, static_cast<uint32_t>(v >> 32));
}

static inline uint32_t alignUpU32(uint32_t v, uint32_t a) {
    if (a <= 1u) {
        return v;
    }
    const uint32_t rem = v % a;
    return (rem == 0u) ? v : (v + (a - rem));
}

static inline uint64_t alignUpU64(uint64_t v, uint64_t a) {
    if (a <= 1ull) {
        return v;
    }
    const uint64_t rem = v % a;
    return (rem == 0ull) ? v : (v + (a - rem));
}

static inline bool rangesOverlapU64(uint64_t a0, uint64_t a1, uint64_t b0, uint64_t b1) {
    return (a0 < b1) && (b0 < a1);
}

static inline void mmioDsb(const Tb376fcVpuMmioOps *ops) {
    if (ops && ops->dsb) {
        ops->dsb(ops->ctx);
    }
}

static inline void mmioUdelay(const Tb376fcVpuMmioOps *ops, uint32_t usec) {
    if (ops && ops->udelay) {
        ops->udelay(ops->ctx, usec);
    }
}

static inline void mmioClean(const Tb376fcVpuMmioOps *ops, void *va, uint64_t pa, size_t n) {
    if (ops && ops->cache_clean) {
        ops->cache_clean(ops->ctx, va, pa, n);
    }
}

static inline void mmioInval(const Tb376fcVpuMmioOps *ops, void *va, uint64_t pa, size_t n) {
    if (ops && ops->cache_invalidate) {
        ops->cache_invalidate(ops->ctx, va, pa, n);
    }
}

}  // namespace tb376fc_vpu_detail

#endif /* TB376FC_IRIS_VPU_INTERNAL_H */
