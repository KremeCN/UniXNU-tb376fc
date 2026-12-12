/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Internal pure-integer general-regs-only helpers shared across WCN7750 Wi-Fi units.
 * Zero FP/SIMD, zero _bzero/_memcpy/dc zva on Normal-NC SMEM/WC, zero __mod_init_func.
 */
#ifndef TB376FC_WCN7750_INTERNAL_H
#define TB376FC_WCN7750_INTERNAL_H

#include "Tb376fcWcn7750.h"

namespace tb376fc_wifi_priv {

static inline void wcnZero(volatile void *dst, size_t n) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0u; i < n; ++i) {
        p[i] = 0u;
    }
}

static inline void wcnCopy(volatile void *dst, const volatile void *src, size_t n) {
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const volatile uint8_t *s = static_cast<const volatile uint8_t *>(src);
    for (size_t i = 0u; i < n; ++i) {
        d[i] = s[i];
    }
}

static inline int wcnCmp(const volatile void *a, const volatile void *b, size_t n) {
    const volatile uint8_t *pa = static_cast<const volatile uint8_t *>(a);
    const volatile uint8_t *pb = static_cast<const volatile uint8_t *>(b);
    for (size_t i = 0u; i < n; ++i) {
        const uint8_t va = pa[i];
        const uint8_t vb = pb[i];
        if (va != vb) {
            return (va < vb) ? -1 : 1;
        }
    }
    return 0;
}

static inline size_t wcnStrLen(const char *s) {
    if (!s) {
        return 0u;
    }
    size_t n = 0u;
    while (s[n] != '\0') {
        ++n;
    }
    return n;
}

static inline uint16_t rdLe16(const volatile uint8_t *p) {
    return static_cast<uint16_t>(p[0]) |
           static_cast<uint16_t>(static_cast<uint16_t>(p[1]) << 8);
}

static inline uint32_t rdLe32(const volatile uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static inline uint64_t rdLe64(const volatile uint8_t *p) {
    return static_cast<uint64_t>(rdLe32(p)) |
           (static_cast<uint64_t>(rdLe32(p + 4u)) << 32);
}

static inline uint16_t rdBe16(const volatile uint8_t *p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) |
                                 static_cast<uint16_t>(p[1]));
}

static inline uint32_t rdBe32(const volatile uint8_t *p) {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

static inline uint64_t rdBe64(const volatile uint8_t *p) {
    return (static_cast<uint64_t>(rdBe32(p)) << 32) |
           static_cast<uint64_t>(rdBe32(p + 4u));
}

static inline void wrLe16(volatile uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
}

static inline void wrLe32(volatile uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

static inline void wrLe64(volatile uint8_t *p, uint64_t v) {
    wrLe32(p, static_cast<uint32_t>(v & 0xffffffffu));
    wrLe32(p + 4u, static_cast<uint32_t>((v >> 32) & 0xffffffffu));
}

static inline void wrBe16(volatile uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[1] = static_cast<uint8_t>(v & 0xffu);
}

static inline void wrBe32(volatile uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>((v >> 24) & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 16) & 0xffu);
    p[2] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[3] = static_cast<uint8_t>(v & 0xffu);
}

static inline void wrBe64(volatile uint8_t *p, uint64_t v) {
    wrBe32(p, static_cast<uint32_t>((v >> 32) & 0xffffffffu));
    wrBe32(p + 4u, static_cast<uint32_t>(v & 0xffffffffu));
}

}  // namespace tb376fc_wifi_priv

extern "C" {
void tb376fc_wifi_hmac_sha1(
    const uint8_t *key,
    size_t key_len,
    const uint8_t *msg,
    size_t msg_len,
    uint8_t out_mac[20]);
void tb376fc_wifi_sha256(const uint8_t *msg, size_t len, uint8_t out_digest[32]);
void tb376fc_wifi_hmac_sha256(
    const uint8_t *key,
    size_t key_len,
    const uint8_t *msg,
    size_t msg_len,
    uint8_t out_mac[32]);
size_t tb376fc_wifi_qrtr_pack_dual(
    uint8_t hdr_ver,
    uint32_t src_node,
    uint32_t src_port,
    uint32_t dst_node,
    uint32_t dst_port,
    uint32_t pkt_type,
    const void *payload,
    size_t payload_len,
    uint8_t *out_buf,
    size_t out_cap);
}

#endif /* TB376FC_WCN7750_INTERNAL_H */
