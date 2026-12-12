/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * WCN7750 Wi-Fi — Pure-Integer WPA2-PSK, WPA3-SAE (NIST P-256), AES-CMAC/KeyWrap & WMI Assoc.
 * Strictly general-regs-only: 0 FP/SIMD, 0 __mod_init_func.
 */

#include "Tb376fcWcn7750Internal.h"

using namespace tb376fc_wifi_priv;

namespace {

static inline uint32_t rotl32(uint32_t x, uint32_t n) {
    return (x << n) | (x >> (32u - n));
}

static inline uint32_t rotr32(uint32_t x, uint32_t n) {
    return (x >> n) | (x << (32u - n));
}

static const uint32_t kSha256K[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
};

static void sha256Compress(uint32_t st[8], const uint8_t blk[64]) {
    uint32_t w[64];
    for (uint32_t i = 0u; i < 16u; ++i) {
        w[i] = rdBe32(blk + i * 4u);
    }
    for (uint32_t i = 16u; i < 64u; ++i) {
        const uint32_t s0 = rotr32(w[i - 15u], 7u) ^ rotr32(w[i - 15u], 18u) ^ (w[i - 15u] >> 3);
        const uint32_t s1 = rotr32(w[i - 2u], 17u) ^ rotr32(w[i - 2u], 19u) ^ (w[i - 2u] >> 10);
        w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
    }
    uint32_t a = st[0], b = st[1], c = st[2], d = st[3];
    uint32_t e = st[4], f = st[5], g = st[6], h = st[7];
    for (uint32_t i = 0u; i < 64u; ++i) {
        const uint32_t S1 = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
        const uint32_t ch = (e & f) ^ ((~e) & g);
        const uint32_t t1 = h + S1 + ch + kSha256K[i] + w[i];
        const uint32_t S0 = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
        const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        const uint32_t t2 = S0 + maj;
        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }
    st[0] += a; st[1] += b; st[2] += c; st[3] += d;
    st[4] += e; st[5] += f; st[6] += g; st[7] += h;
}

static void sha1Compress(uint32_t st[5], const uint8_t blk[64]) {
    uint32_t w[80];
    for (uint32_t i = 0u; i < 16u; ++i) {
        w[i] = rdBe32(blk + i * 4u);
    }
    for (uint32_t i = 16u; i < 80u; ++i) {
        w[i] = rotl32(w[i - 3u] ^ w[i - 8u] ^ w[i - 14u] ^ w[i - 16u], 1u);
    }
    uint32_t a = st[0], b = st[1], c = st[2], d = st[3], e = st[4];
    for (uint32_t i = 0u; i < 80u; ++i) {
        uint32_t f = 0u, k = 0u;
        if (i < 20u) {
            f = (b & c) | ((~b) & d);
            k = 0x5a827999u;
        } else if (i < 40u) {
            f = b ^ c ^ d;
            k = 0x6ed9eba1u;
        } else if (i < 60u) {
            f = (b & c) | (b & d) | (c & d);
            k = 0x8f1bbcdcu;
        } else {
            f = b ^ c ^ d;
            k = 0xca62c1d6u;
        }
        const uint32_t tmp = rotl32(a, 5u) + f + e + k + w[i];
        e = d; d = c; c = rotl32(b, 30u); b = a; a = tmp;
    }
    st[0] += a; st[1] += b; st[2] += c; st[3] += d; st[4] += e;
}

static void sha1TwoChunks(
    const uint8_t *m1, size_t l1,
    const uint8_t *m2, size_t l2,
    uint8_t out20[20]) {
    uint32_t st[5] = { 0x67452301u, 0xefcdab89u, 0x98badcfeu, 0x10325476u, 0xc3d2e1f0u };
    uint8_t blk[64];
    size_t fill = 0u;
    const uint8_t *srcs[2] = { m1, m2 };
    const size_t lens[2] = { l1, l2 };
    for (size_t s = 0u; s < 2u; ++s) {
        for (size_t i = 0u; i < lens[s]; ++i) {
            blk[fill++] = srcs[s][i];
            if (fill == 64u) {
                sha1Compress(st, blk);
                fill = 0u;
            }
        }
    }
    const uint64_t bitLen = static_cast<uint64_t>(l1 + l2) * 8ull;
    blk[fill++] = 0x80u;
    if (fill > 56u) {
        while (fill < 64u) blk[fill++] = 0u;
        sha1Compress(st, blk);
        fill = 0u;
    }
    while (fill < 56u) blk[fill++] = 0u;
    wrBe64(blk + 56u, bitLen);
    sha1Compress(st, blk);
    for (uint32_t i = 0u; i < 5u; ++i) {
        wrBe32(out20 + i * 4u, st[i]);
    }
}

static void hmacSha1(
    const uint8_t *key, size_t key_len,
    const uint8_t *msg, size_t msg_len,
    uint8_t out20[20]) {
    uint8_t kpad[64];
    wcnZero(kpad, sizeof(kpad));
    if (key_len > 64u) {
        sha1TwoChunks(key, key_len, nullptr, 0u, kpad);
    } else if (key_len > 0u) {
        wcnCopy(kpad, key, key_len);
    }
    uint8_t ipad[64], opad[64], inner[20];
    for (size_t i = 0u; i < 64u; ++i) {
        ipad[i] = static_cast<uint8_t>(kpad[i] ^ 0x36u);
        opad[i] = static_cast<uint8_t>(kpad[i] ^ 0x5cu);
    }
    sha1TwoChunks(ipad, 64u, msg, msg_len, inner);
    sha1TwoChunks(opad, 64u, inner, 20u, out20);
}

static void sha256TwoChunks(
    const uint8_t *m1, size_t l1,
    const uint8_t *m2, size_t l2,
    uint8_t out32[32]) {
    uint32_t st[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u
    };
    uint8_t blk[64];
    size_t fill = 0u;
    const uint8_t *srcs[2] = { m1, m2 };
    const size_t lens[2] = { l1, l2 };
    for (size_t s = 0u; s < 2u; ++s) {
        for (size_t i = 0u; i < lens[s]; ++i) {
            blk[fill++] = srcs[s][i];
            if (fill == 64u) {
                sha256Compress(st, blk);
                fill = 0u;
            }
        }
    }
    const uint64_t bitLen = static_cast<uint64_t>(l1 + l2) * 8ull;
    blk[fill++] = 0x80u;
    if (fill > 56u) {
        while (fill < 64u) blk[fill++] = 0u;
        sha256Compress(st, blk);
        fill = 0u;
    }
    while (fill < 56u) blk[fill++] = 0u;
    wrBe64(blk + 56u, bitLen);
    sha256Compress(st, blk);
    for (uint32_t i = 0u; i < 8u; ++i) {
        wrBe32(out32 + i * 4u, st[i]);
    }
}

}  // namespace

extern "C" void tb376fc_wifi_hmac_sha1(
    const uint8_t *key, size_t key_len,
    const uint8_t *msg, size_t msg_len,
    uint8_t out_mac[20]) {
    hmacSha1(key, key_len, msg, msg_len, out_mac);
}

extern "C" void tb376fc_wifi_sha256(const uint8_t *msg, size_t len, uint8_t out_digest[32]) {
    sha256TwoChunks(msg, len, nullptr, 0u, out_digest);
}

extern "C" void tb376fc_wifi_hmac_sha256(
    const uint8_t *key, size_t key_len,
    const uint8_t *msg, size_t msg_len,
    uint8_t out_mac[32]) {
    uint8_t kpad[64];
    wcnZero(kpad, sizeof(kpad));
    if (key_len > 64u) {
        sha256TwoChunks(key, key_len, nullptr, 0u, kpad);
    } else if (key_len > 0u) {
        wcnCopy(kpad, key, key_len);
    }
    uint8_t ipad[64], opad[64], inner[32];
    for (size_t i = 0u; i < 64u; ++i) {
        ipad[i] = static_cast<uint8_t>(kpad[i] ^ 0x36u);
        opad[i] = static_cast<uint8_t>(kpad[i] ^ 0x5cu);
    }
    sha256TwoChunks(ipad, 64u, msg, msg_len, inner);
    sha256TwoChunks(opad, 64u, inner, 32u, out_mac);
}

/* ========================================================================== */
/* 2. WPA2-PSK PBKDF2-SHA1, PTK Derivation, AES-128, KeyUnwrap & AES-CMAC-128 */
/* ========================================================================== */

extern "C" int tb376fc_wifi_wpa2_derive_pmk(
    const char *passphrase,
    size_t passphrase_len,
    const uint8_t *ssid,
    size_t ssid_len,
    uint8_t out_pmk[32]) {
    if (!passphrase || !ssid || !out_pmk || passphrase_len < 8u || passphrase_len > 63u ||
        ssid_len == 0u || ssid_len > 32u) {
        return TB376FC_WIFI_ERR_ARG;
    }
    const uint8_t *pw = reinterpret_cast<const uint8_t *>(passphrase);
    uint8_t salt[36];
    wcnCopy(salt, ssid, ssid_len);
    uint8_t dk[40];
    for (uint32_t block = 1u; block <= 2u; ++block) {
        wrBe32(salt + ssid_len, block);
        uint8_t u[20], t[20];
        hmacSha1(pw, passphrase_len, salt, ssid_len + 4u, u);
        wcnCopy(t, u, 20u);
        for (uint32_t iter = 1u; iter < 4096u; ++iter) {
            hmacSha1(pw, passphrase_len, u, 20u, u);
            for (size_t k = 0u; k < 20u; ++k) {
                t[k] ^= u[k];
            }
        }
        wcnCopy(dk + (block - 1u) * 20u, t, 20u);
    }
    wcnCopy(out_pmk, dk, 32u);
    return TB376FC_WIFI_OK;
}

extern "C" int tb376fc_wifi_wpa_derive_ptk(
    const uint8_t pmk[32],
    const uint8_t aa[6],
    const uint8_t spa[6],
    const uint8_t anonce[32],
    const uint8_t snonce[32],
    bool sha256_kdf,
    uint8_t out_kck[16],
    uint8_t out_kek[16],
    uint8_t out_tk[16]) {
    if (!pmk || !aa || !spa || !anonce || !snonce || !out_kck || !out_kek || !out_tk) {
        return TB376FC_WIFI_ERR_ARG;
    }
    static const char kLabel[] = "Pairwise key expansion";
    const size_t lblLen = sizeof(kLabel) - 1u;
    uint8_t data[76];
    if (wcnCmp(aa, spa, 6u) < 0) {
        wcnCopy(data + 0u, aa, 6u);
        wcnCopy(data + 6u, spa, 6u);
    } else {
        wcnCopy(data + 0u, spa, 6u);
        wcnCopy(data + 6u, aa, 6u);
    }
    if (wcnCmp(anonce, snonce, 32u) < 0) {
        wcnCopy(data + 12u, anonce, 32u);
        wcnCopy(data + 44u, snonce, 32u);
    } else {
        wcnCopy(data + 12u, snonce, 32u);
        wcnCopy(data + 44u, anonce, 32u);
    }

    uint8_t ptk[64];
    if (sha256_kdf) {
        /* IEEE 802.11-2020 KDF-SHA-256-384 (counter LE16 || label || data || length LE16=384) */
        uint8_t msg[2u + 22u + 76u + 2u];
        wcnCopy(msg + 2u, kLabel, lblLen);
        wcnCopy(msg + 2u + lblLen, data, 76u);
        wrLe16(msg + 2u + lblLen + 76u, 384u);
        for (uint16_t ctr = 1u; ctr <= 2u; ++ctr) {
            wrLe16(msg, ctr);
            tb376fc_wifi_hmac_sha256(pmk, 32u, msg, sizeof(msg), ptk + (ctr - 1u) * 32u);
        }
    } else {
        /* IEEE 802.11 PRF-384 (label || 0x00 || data || counter_u8) */
        uint8_t msg[22u + 1u + 76u + 1u];
        wcnCopy(msg, kLabel, lblLen);
        msg[lblLen] = 0u;
        wcnCopy(msg + lblLen + 1u, data, 76u);
        for (uint8_t ctr = 0u; ctr < 3u; ++ctr) {
            msg[lblLen + 1u + 76u] = ctr;
            hmacSha1(pmk, 32u, msg, sizeof(msg), ptk + static_cast<size_t>(ctr) * 20u);
        }
    }
    wcnCopy(out_kck, ptk + 0u, 16u);
    wcnCopy(out_kek, ptk + 16u, 16u);
    wcnCopy(out_tk, ptk + 32u, 16u);
    wcnZero(ptk, sizeof(ptk));
    return TB376FC_WIFI_OK;
}

namespace {

static const uint8_t kAesSbox[256] = {
    0x63u,0x7cu,0x77u,0x7bu,0xf2u,0x6bu,0x6fu,0xc5u,0x30u,0x01u,0x67u,0x2bu,0xfeu,0xd7u,0xabu,0x76u,
    0xcau,0x82u,0xc9u,0x7du,0xfau,0x59u,0x47u,0xf0u,0xadu,0xd4u,0xa2u,0xafu,0x9cu,0xa4u,0x72u,0xc0u,
    0xb7u,0xfdu,0x93u,0x26u,0x36u,0x3fu,0xf7u,0xccu,0x34u,0xa5u,0xe5u,0xf1u,0x71u,0xd8u,0x31u,0x15u,
    0x04u,0xc7u,0x23u,0xc3u,0x18u,0x96u,0x05u,0x9au,0x07u,0x12u,0x80u,0xe2u,0xebu,0x27u,0xb2u,0x75u,
    0x09u,0x83u,0x2cu,0x1au,0x1bu,0x6eu,0x5au,0xa0u,0x52u,0x3bu,0xd6u,0xb3u,0x29u,0xe3u,0x2fu,0x84u,
    0x53u,0xd1u,0x00u,0xedu,0x20u,0xfcu,0xb1u,0x5bu,0x6au,0xcbu,0xbeu,0x39u,0x4au,0x4cu,0x58u,0xcfu,
    0xd0u,0xefu,0xaau,0xfbu,0x43u,0x4du,0x33u,0x85u,0x45u,0xf9u,0x02u,0x7fu,0x50u,0x3cu,0x9fu,0xa8u,
    0x51u,0xa3u,0x40u,0x8fu,0x92u,0x9du,0x38u,0xf5u,0xbcu,0xb6u,0xdau,0x21u,0x10u,0xffu,0xf3u,0xd2u,
    0xcdu,0x0cu,0x13u,0xecu,0x5fu,0x97u,0x44u,0x17u,0xc4u,0xa7u,0x7eu,0x3du,0x64u,0x5du,0x19u,0x73u,
    0x60u,0x81u,0x4fu,0xdcu,0x22u,0x2au,0x90u,0x88u,0x46u,0xeeu,0xb8u,0x14u,0xdeu,0x5eu,0x0bu,0xdbu,
    0xe0u,0x32u,0x3au,0x0au,0x49u,0x06u,0x24u,0x5cu,0xc2u,0xd3u,0xacu,0x62u,0x91u,0x95u,0xe4u,0x79u,
    0xe7u,0xc8u,0x37u,0x6du,0x8du,0xd5u,0x4eu,0xa9u,0x6cu,0x56u,0xf4u,0xeau,0x65u,0x7au,0xaeu,0x08u,
    0xbau,0x78u,0x25u,0x2eu,0x1cu,0xa6u,0xb4u,0xc6u,0xe8u,0xddu,0x74u,0x1fu,0x4bu,0xbdu,0x8bu,0x8au,
    0x70u,0x3eu,0xb5u,0x66u,0x48u,0x03u,0xf6u,0x0eu,0x61u,0x35u,0x57u,0xb9u,0x86u,0xc1u,0x1du,0x9eu,
    0xe1u,0xf8u,0x98u,0x11u,0x69u,0xd9u,0x8eu,0x94u,0x9bu,0x1eu,0x87u,0xe9u,0xceu,0x55u,0x28u,0xdfu,
    0x8cu,0xa1u,0x89u,0x0du,0xbfu,0xe6u,0x42u,0x68u,0x41u,0x99u,0x2du,0x0fu,0xb0u,0x54u,0xbbu,0x16u
};

static const uint8_t kAesInvSbox[256] = {
    0x52u,0x09u,0x6au,0xd5u,0x30u,0x36u,0xa5u,0x38u,0xbfu,0x40u,0xa3u,0x9eu,0x81u,0xf3u,0xd7u,0xfbu,
    0x7cu,0xe3u,0x39u,0x82u,0x9bu,0x2fu,0xffu,0x87u,0x34u,0x8eu,0x43u,0x44u,0xc4u,0xdeu,0xe9u,0xcbu,
    0x54u,0x7bu,0x94u,0x32u,0xa6u,0xc2u,0x23u,0x3du,0xeeu,0x4cu,0x95u,0x0bu,0x42u,0xfau,0xc3u,0x4eu,
    0x08u,0x2eu,0xa1u,0x66u,0x28u,0xd9u,0x24u,0xb2u,0x76u,0x5bu,0xa2u,0x49u,0x6du,0x8bu,0xd1u,0x25u,
    0x72u,0xf8u,0xf6u,0x64u,0x86u,0x68u,0x98u,0x16u,0xd4u,0xa4u,0x5cu,0xccu,0x5du,0x65u,0xb6u,0x92u,
    0x6cu,0x70u,0x48u,0x50u,0xfdu,0xedu,0xb9u,0xdau,0x5eu,0x15u,0x46u,0x57u,0xa7u,0x8du,0x9du,0x84u,
    0x90u,0xd8u,0xabu,0x00u,0x8cu,0xbcu,0xd3u,0x0au,0xf7u,0xe4u,0x58u,0x05u,0xb8u,0xb3u,0x45u,0x06u,
    0xd0u,0x2cu,0x1eu,0x8fu,0xcau,0x3fu,0x0fu,0x02u,0xc1u,0xafu,0xbdu,0x03u,0x01u,0x13u,0x8au,0x6bu,
    0x3au,0x91u,0x11u,0x41u,0x4fu,0x67u,0xdcu,0xeau,0x97u,0xf2u,0xcfu,0xceu,0xf0u,0xb4u,0xe6u,0x73u,
    0x96u,0xacu,0x74u,0x22u,0xe7u,0xadu,0x35u,0x85u,0xe2u,0xf9u,0x37u,0xe8u,0x1cu,0x75u,0xdfu,0x6eu,
    0x47u,0xf1u,0x1au,0x71u,0x1du,0x29u,0xc5u,0x89u,0x6fu,0xb7u,0x62u,0x0eu,0xaau,0x18u,0xbeu,0x1bu,
    0xfcu,0x56u,0x3eu,0x4bu,0xc6u,0xd2u,0x79u,0x20u,0x9au,0xdbu,0xc0u,0xfeu,0x78u,0xcdu,0x5au,0xf4u,
    0x1fu,0xddu,0xa8u,0x33u,0x88u,0x07u,0xc7u,0x31u,0xb1u,0x12u,0x10u,0x59u,0x27u,0x80u,0xecu,0x5fu,
    0x60u,0x51u,0x7fu,0xa9u,0x19u,0xb5u,0x4au,0x0du,0x2du,0xe5u,0x7au,0x9fu,0x93u,0xc9u,0x9cu,0xefu,
    0xa0u,0xe0u,0x3bu,0x4du,0xaeu,0x2au,0xf5u,0xb0u,0xc8u,0xebu,0xbbu,0x3cu,0x83u,0x53u,0x99u,0x61u,
    0x17u,0x2bu,0x04u,0x7eu,0xbau,0x77u,0xd6u,0x26u,0xe1u,0x69u,0x14u,0x63u,0x55u,0x21u,0x0cu,0x7du
};

static inline uint8_t gfMul2(uint8_t x) {
    return static_cast<uint8_t>((x << 1) ^ (((x >> 7) & 1u) * 0x1bu));
}

static inline uint8_t gfMul(uint8_t a, uint8_t b) {
    uint8_t p = 0u;
    for (uint32_t i = 0u; i < 8u; ++i) {
        if ((b & 1u) != 0u) {
            p ^= a;
        }
        a = gfMul2(a);
        b >>= 1;
    }
    return p;
}

static void aes128KeyExpand(const uint8_t key[16], uint8_t rk[176]) {
    static const uint8_t kRcon[10] = { 0x01u,0x02u,0x04u,0x08u,0x10u,0x20u,0x40u,0x80u,0x1bu,0x36u };
    wcnCopy(rk, key, 16u);
    for (uint32_t i = 4u; i < 44u; ++i) {
        uint8_t t[4];
        wcnCopy(t, rk + (i - 1u) * 4u, 4u);
        if ((i & 3u) == 0u) {
            const uint8_t u = t[0];
            t[0] = static_cast<uint8_t>(kAesSbox[t[1]] ^ kRcon[(i / 4u) - 1u]);
            t[1] = kAesSbox[t[2]];
            t[2] = kAesSbox[t[3]];
            t[3] = kAesSbox[u];
        }
        for (uint32_t k = 0u; k < 4u; ++k) {
            rk[i * 4u + k] = static_cast<uint8_t>(rk[(i - 4u) * 4u + k] ^ t[k]);
        }
    }
}

static void aes128EncryptBlock(const uint8_t rk[176], const uint8_t in[16], uint8_t out[16]) {
    uint8_t s[16];
    for (size_t i = 0u; i < 16u; ++i) s[i] = static_cast<uint8_t>(in[i] ^ rk[i]);
    for (uint32_t r = 1u; r <= 10u; ++r) {
        for (size_t i = 0u; i < 16u; ++i) s[i] = kAesSbox[s[i]];
        uint8_t t = s[1]; s[1] = s[5]; s[5] = s[9]; s[9] = s[13]; s[13] = t;
        t = s[2]; s[2] = s[10]; s[10] = t; t = s[6]; s[6] = s[14]; s[14] = t;
        t = s[15]; s[15] = s[11]; s[11] = s[7]; s[7] = s[3]; s[3] = t;
        if (r < 10u) {
            for (size_t c = 0u; c < 4u; ++c) {
                const uint8_t a0 = s[c * 4u + 0u], a1 = s[c * 4u + 1u];
                const uint8_t a2 = s[c * 4u + 2u], a3 = s[c * 4u + 3u];
                const uint8_t xr = static_cast<uint8_t>(a0 ^ a1 ^ a2 ^ a3);
                s[c * 4u + 0u] ^= static_cast<uint8_t>(xr ^ gfMul2(static_cast<uint8_t>(a0 ^ a1)));
                s[c * 4u + 1u] ^= static_cast<uint8_t>(xr ^ gfMul2(static_cast<uint8_t>(a1 ^ a2)));
                s[c * 4u + 2u] ^= static_cast<uint8_t>(xr ^ gfMul2(static_cast<uint8_t>(a2 ^ a3)));
                s[c * 4u + 3u] ^= static_cast<uint8_t>(xr ^ gfMul2(static_cast<uint8_t>(a3 ^ a0)));
            }
        }
        for (size_t i = 0u; i < 16u; ++i) s[i] ^= rk[r * 16u + i];
    }
    wcnCopy(out, s, 16u);
}

static void aes128DecryptBlock(const uint8_t rk[176], const uint8_t in[16], uint8_t out[16]) {
    uint8_t s[16];
    for (size_t i = 0u; i < 16u; ++i) s[i] = static_cast<uint8_t>(in[i] ^ rk[160u + i]);
    for (uint32_t r = 9u;; --r) {
        uint8_t t = s[13]; s[13] = s[9]; s[9] = s[5]; s[5] = s[1]; s[1] = t;
        t = s[2]; s[2] = s[10]; s[10] = t; t = s[6]; s[6] = s[14]; s[14] = t;
        t = s[3]; s[3] = s[7]; s[7] = s[11]; s[11] = s[15]; s[15] = t;
        for (size_t i = 0u; i < 16u; ++i) s[i] = kAesInvSbox[s[i]];
        for (size_t i = 0u; i < 16u; ++i) s[i] ^= rk[r * 16u + i];
        if (r == 0u) break;
        for (size_t c = 0u; c < 4u; ++c) {
            const uint8_t a0 = s[c * 4u + 0u], a1 = s[c * 4u + 1u];
            const uint8_t a2 = s[c * 4u + 2u], a3 = s[c * 4u + 3u];
            s[c * 4u + 0u] = static_cast<uint8_t>(gfMul(a0, 0x0eu) ^ gfMul(a1, 0x0bu) ^ gfMul(a2, 0x0du) ^ gfMul(a3, 0x09u));
            s[c * 4u + 1u] = static_cast<uint8_t>(gfMul(a0, 0x09u) ^ gfMul(a1, 0x0eu) ^ gfMul(a2, 0x0bu) ^ gfMul(a3, 0x0du));
            s[c * 4u + 2u] = static_cast<uint8_t>(gfMul(a0, 0x0du) ^ gfMul(a1, 0x09u) ^ gfMul(a2, 0x0eu) ^ gfMul(a3, 0x0bu));
            s[c * 4u + 3u] = static_cast<uint8_t>(gfMul(a0, 0x0bu) ^ gfMul(a1, 0x0du) ^ gfMul(a2, 0x09u) ^ gfMul(a3, 0x0eu));
        }
    }
    wcnCopy(out, s, 16u);
}

static void cmacDbl128(const uint8_t in[16], uint8_t out[16]) {
    uint8_t carry = 0u;
    for (int i = 15; i >= 0; --i) {
        const uint8_t nextCarry = static_cast<uint8_t>((in[i] >> 7) & 1u);
        out[i] = static_cast<uint8_t>((in[i] << 1) | carry);
        carry = nextCarry;
    }
    if ((in[0] & 0x80u) != 0u) {
        out[15] ^= 0x87u;
    }
}

}  // namespace

extern "C" int tb376fc_wifi_aes_key_unwrap(
    const uint8_t kek[16],
    const uint8_t *wrapped,
    size_t wrapped_len,
    uint8_t *out_plain,
    size_t *out_plain_len) {
    if (!kek || !wrapped || !out_plain || !out_plain_len ||
        wrapped_len < 24u || (wrapped_len & 7u) != 0u || wrapped_len > 264u) {
        return TB376FC_WIFI_ERR_ARG;
    }
    const size_t n = (wrapped_len / 8u) - 1u;
    uint8_t rk[176];
    aes128KeyExpand(kek, rk);
    uint8_t a[8];
    wcnCopy(a, wrapped, 8u);
    uint8_t r[256];
    wcnCopy(r, wrapped + 8u, n * 8u);
    for (int j = 5; j >= 0; --j) {
        for (size_t i = n; i >= 1u; --i) {
            const uint64_t t = static_cast<uint64_t>(n) * static_cast<uint64_t>(j) + i;
            uint8_t blk[16], dec[16];
            wrBe64(blk, rdBe64(a) ^ t);
            wcnCopy(blk + 8u, r + (i - 1u) * 8u, 8u);
            aes128DecryptBlock(rk, blk, dec);
            wcnCopy(a, dec, 8u);
            wcnCopy(r + (i - 1u) * 8u, dec + 8u, 8u);
            wcnZero(blk, sizeof(blk));
            wcnZero(dec, sizeof(dec));
        }
    }
    uint8_t diff = 0u;
    for (size_t i = 0u; i < 8u; ++i) {
        diff |= static_cast<uint8_t>(a[i] ^ 0xa6u);
    }
    wcnZero(rk, sizeof(rk));
    wcnZero(a, sizeof(a));
    if (diff != 0u) {
        wcnZero(r, sizeof(r));
        return TB376FC_WIFI_ERR_AUTH;
    }
    wcnCopy(out_plain, r, n * 8u);
    wcnZero(r, sizeof(r));
    *out_plain_len = n * 8u;
    return TB376FC_WIFI_OK;
}

extern "C" int tb376fc_wifi_aes_cmac_128(
    const uint8_t key[16],
    const uint8_t *msg,
    size_t msg_len,
    uint8_t out_mac[16]) {
    if (!key || (!msg && msg_len > 0u) || !out_mac) {
        return TB376FC_WIFI_ERR_ARG;
    }
    uint8_t rk[176], z[16], l[16], k1[16], k2[16];
    wcnZero(z, 16u);
    aes128KeyExpand(key, rk);
    aes128EncryptBlock(rk, z, l);
    cmacDbl128(l, k1);
    cmacDbl128(k1, k2);

    size_t nBlocks = (msg_len == 0u) ? 1u : ((msg_len + 15u) / 16u);
    const bool complete = (msg_len > 0u) && ((msg_len & 15u) == 0u);

    uint8_t x[16], y[16], mLast[16];
    wcnZero(x, 16u);
    for (size_t b = 0u; b + 1u < nBlocks; ++b) {
        for (size_t i = 0u; i < 16u; ++i) {
            y[i] = static_cast<uint8_t>(x[i] ^ msg[b * 16u + i]);
        }
        aes128EncryptBlock(rk, y, x);
    }
    wcnZero(mLast, 16u);
    const size_t rem = msg_len - (nBlocks - 1u) * 16u;
    if (complete) {
        for (size_t i = 0u; i < 16u; ++i) {
            mLast[i] = static_cast<uint8_t>(msg[(nBlocks - 1u) * 16u + i] ^ k1[i]);
        }
    } else {
        if (rem > 0u) {
            wcnCopy(mLast, msg + (nBlocks - 1u) * 16u, rem);
        }
        mLast[rem] = 0x80u;
        for (size_t i = 0u; i < 16u; ++i) {
            mLast[i] ^= k2[i];
        }
    }
    for (size_t i = 0u; i < 16u; ++i) {
        y[i] = static_cast<uint8_t>(x[i] ^ mLast[i]);
    }
    aes128EncryptBlock(rk, y, out_mac);
    return TB376FC_WIFI_OK;
}

/* ========================================================================== */
/* 3. Pure-Integer NIST P-256 (Group 19) Arithmetic for WPA3-SAE              */
/* ========================================================================== */

namespace {

struct U256 {
    uint32_t w[8]; /* little-endian 32-bit limbs: w[0] is LSW, w[7] is MSW */
};

/* NIST P-256 prime p = 2^256 - 2^224 + 2^192 + 2^96 - 1 */
static const U256 kP256P = {{
    0xffffffffu, 0xffffffffu, 0xffffffffu, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000001u, 0xffffffffu
}};

/* NIST P-256 order n */
static const U256 kP256N = {{
    0xfc632551u, 0xf3b9cac2u, 0xa7179e84u, 0xbce6faadu,
    0xffffffffu, 0xffffffffu, 0x00000000u, 0xffffffffu
}};

/* Curve parameter b */
static const U256 kP256B = {{
    0x27d2604bu, 0x3bce3c3eu, 0xcc53b0f6u, 0x651d06b0u,
    0x769886bcu, 0xb3ebbd55u, 0xaa3a93e7u, 0x5ac635d8u
}};

static void u256FromBe(const uint8_t be[32], U256 *out) {
    for (uint32_t i = 0u; i < 8u; ++i) {
        out->w[7u - i] = rdBe32(be + i * 4u);
    }
}

static void u256ToBe(const U256 *a, uint8_t be[32]) {
    for (uint32_t i = 0u; i < 8u; ++i) {
        wrBe32(be + i * 4u, a->w[7u - i]);
    }
}

static bool u256IsZero(const U256 *a) {
    uint32_t acc = 0u;
    for (uint32_t i = 0u; i < 8u; ++i) acc |= a->w[i];
    return acc == 0u;
}

static int u256Cmp(const U256 *a, const U256 *b) {
    for (int i = 7; i >= 0; --i) {
        if (a->w[i] != b->w[i]) {
            return (a->w[i] < b->w[i]) ? -1 : 1;
        }
    }
    return 0;
}

static uint32_t u256AddRaw(const U256 *a, const U256 *b, U256 *out) {
    uint64_t carry = 0ull;
    for (uint32_t i = 0u; i < 8u; ++i) {
        const uint64_t s = static_cast<uint64_t>(a->w[i]) + b->w[i] + carry;
        out->w[i] = static_cast<uint32_t>(s);
        carry = s >> 32;
    }
    return static_cast<uint32_t>(carry);
}

static uint32_t u256SubRaw(const U256 *a, const U256 *b, U256 *out) {
    uint64_t borrow = 0ull;
    for (uint32_t i = 0u; i < 8u; ++i) {
        const uint64_t av = a->w[i];
        const uint64_t bv = static_cast<uint64_t>(b->w[i]) + borrow;
        out->w[i] = static_cast<uint32_t>(av - bv);
        borrow = (av < bv) ? 1ull : 0ull;
    }
    return static_cast<uint32_t>(borrow);
}

static void modAdd(const U256 *a, const U256 *b, const U256 *mod, U256 *out) {
    U256 sum, sub;
    const uint32_t c = u256AddRaw(a, b, &sum);
    const uint32_t brw = u256SubRaw(&sum, mod, &sub);
    if (c != 0u || brw == 0u) {
        wcnCopy(out, &sub, sizeof(U256));
    } else {
        wcnCopy(out, &sum, sizeof(U256));
    }
}

static void modSub(const U256 *a, const U256 *b, const U256 *mod, U256 *out) {
    U256 diff;
    if (u256SubRaw(a, b, &diff) != 0u) {
        (void)u256AddRaw(&diff, mod, out);
    } else {
        wcnCopy(out, &diff, sizeof(U256));
    }
}

/* Shift-add modular multiplication (0 tables, tiny footprint, 100% GPR-only) */
static void modMul(const U256 *a, const U256 *b, const U256 *mod, U256 *out) {
    U256 res;
    wcnZero(&res, sizeof(res));
    U256 base;
    wcnCopy(&base, a, sizeof(base));
    if (u256Cmp(&base, mod) >= 0) {
        (void)u256SubRaw(&base, mod, &base);
    }
    for (int i = 255; i >= 0; --i) {
        modAdd(&res, &res, mod, &res);
        if (((b->w[i >> 5] >> (i & 31)) & 1u) != 0u) {
            modAdd(&res, &base, mod, &res);
        }
    }
    wcnCopy(out, &res, sizeof(res));
}

static void modExp(const U256 *base, const U256 *exp, const U256 *mod, U256 *out) {
    U256 res;
    wcnZero(&res, sizeof(res));
    res.w[0] = 1u;
    for (int i = 255; i >= 0; --i) {
        modMul(&res, &res, mod, &res);
        if (((exp->w[i >> 5] >> (i & 31)) & 1u) != 0u) {
            modMul(&res, base, mod, &res);
        }
    }
    wcnCopy(out, &res, sizeof(res));
}

static void fpInv(const U256 *a, U256 *out) {
    U256 two = {{ 2u, 0u, 0u, 0u, 0u, 0u, 0u, 0u }};
    U256 pm2;
    (void)u256SubRaw(&kP256P, &two, &pm2);
    modExp(a, &pm2, &kP256P, out);
}

struct P256Pt {
    U256 x;
    U256 y;
    bool inf;
};

static bool p256OnCurve(const P256Pt *pt) {
    if (pt->inf) return false;
    if (u256Cmp(&pt->x, &kP256P) >= 0 || u256Cmp(&pt->y, &kP256P) >= 0) return false;
    U256 lhs, x2, x3, threeX, rhs;
    modMul(&pt->y, &pt->y, &kP256P, &lhs);
    modMul(&pt->x, &pt->x, &kP256P, &x2);
    modMul(&x2, &pt->x, &kP256P, &x3);
    modAdd(&pt->x, &pt->x, &kP256P, &threeX);
    modAdd(&threeX, &pt->x, &kP256P, &threeX);
    modSub(&x3, &threeX, &kP256P, &rhs);
    modAdd(&rhs, &kP256B, &kP256P, &rhs);
    return u256Cmp(&lhs, &rhs) == 0;
}

static void p256Double(const P256Pt *p, P256Pt *out) {
    if (p->inf || u256IsZero(&p->y)) {
        wcnZero(out, sizeof(*out));
        out->inf = true;
        return;
    }
    U256 x2, num, three = {{ 3u,0u,0u,0u,0u,0u,0u,0u }}, den, invDen, lam, lam2, twoX, nx, ny, dx;
    modMul(&p->x, &p->x, &kP256P, &x2);
    modAdd(&x2, &x2, &kP256P, &num);
    modAdd(&num, &x2, &kP256P, &num);
    modSub(&num, &three, &kP256P, &num);
    modAdd(&p->y, &p->y, &kP256P, &den);
    fpInv(&den, &invDen);
    modMul(&num, &invDen, &kP256P, &lam);
    modMul(&lam, &lam, &kP256P, &lam2);
    modAdd(&p->x, &p->x, &kP256P, &twoX);
    modSub(&lam2, &twoX, &kP256P, &nx);
    modSub(&p->x, &nx, &kP256P, &dx);
    modMul(&lam, &dx, &kP256P, &ny);
    modSub(&ny, &p->y, &kP256P, &ny);
    wcnCopy(&out->x, &nx, sizeof(U256));
    wcnCopy(&out->y, &ny, sizeof(U256));
    out->inf = false;
}

static void p256Add(const P256Pt *p, const P256Pt *q, P256Pt *out) {
    if (p->inf) { wcnCopy(out, q, sizeof(*out)); return; }
    if (q->inf) { wcnCopy(out, p, sizeof(*out)); return; }
    if (u256Cmp(&p->x, &q->x) == 0) {
        if (u256Cmp(&p->y, &q->y) == 0) {
            p256Double(p, out);
        } else {
            wcnZero(out, sizeof(*out));
            out->inf = true;
        }
        return;
    }
    U256 num, den, invDen, lam, lam2, nx, ny, dx;
    modSub(&q->y, &p->y, &kP256P, &num);
    modSub(&q->x, &p->x, &kP256P, &den);
    fpInv(&den, &invDen);
    modMul(&num, &invDen, &kP256P, &lam);
    modMul(&lam, &lam, &kP256P, &lam2);
    modSub(&lam2, &p->x, &kP256P, &nx);
    modSub(&nx, &q->x, &kP256P, &nx);
    modSub(&p->x, &nx, &kP256P, &dx);
    modMul(&lam, &dx, &kP256P, &ny);
    modSub(&ny, &p->y, &kP256P, &ny);
    wcnCopy(&out->x, &nx, sizeof(U256));
    wcnCopy(&out->y, &ny, sizeof(U256));
    out->inf = false;
}

static void p256ScalarMul(const P256Pt *base, const U256 *k, P256Pt *out) {
    P256Pt acc;
    wcnZero(&acc, sizeof(acc));
    acc.inf = true;
    for (int i = 255; i >= 0; --i) {
        p256Double(&acc, &acc);
        if (((k->w[i >> 5] >> (i & 31)) & 1u) != 0u) {
            p256Add(&acc, base, &acc);
        }
    }
    wcnCopy(out, &acc, sizeof(acc));
}

/* IEEE 802.11-2020 Hunting-and-Pecking PWE derivation over NIST P-256 */
static int saeDerivePweP256(
    const char *password,
    size_t password_len,
    const uint8_t sta_mac[6],
    const uint8_t ap_mac[6],
    P256Pt *out_pwe) {
    uint8_t salt[12];
    if (wcnCmp(sta_mac, ap_mac, 6u) > 0) {
        wcnCopy(salt + 0u, sta_mac, 6u);
        wcnCopy(salt + 6u, ap_mac, 6u);
    } else {
        wcnCopy(salt + 0u, ap_mac, 6u);
        wcnCopy(salt + 6u, sta_mac, 6u);
    }
    static const char kSeedLbl[] = "SAE Hunting and Pecking";
    const size_t lblLen = sizeof(kSeedLbl) - 1u;
    /* (p + 1) / 4 for sqrt mod p (since p == 3 mod 4) */
    const U256 kSqrtExp = {{
        0x00000000u, 0x00000000u, 0x40000000u, 0x00000000u,
        0x00000000u, 0x40000000u, 0xc0000000u, 0x3fffffffu
    }};

    bool found = false;
    P256Pt chosen;
    wcnZero(&chosen, sizeof(chosen));
    chosen.inf = true;

    for (uint8_t ctr = 1u; ctr <= 40u; ++ctr) {
        uint8_t msg[64u + 1u];
        if (password_len > 64u) return TB376FC_WIFI_ERR_ARG;
        wcnCopy(msg, password, password_len);
        msg[password_len] = ctr;
        uint8_t pwdSeed[32], kdfIn[2u + 23u + 32u + 2u], pwdValBe[32];
        tb376fc_wifi_hmac_sha256(salt, 12u, msg, password_len + 1u, pwdSeed);
        wrLe16(kdfIn + 0u, 1u);
        wcnCopy(kdfIn + 2u, kSeedLbl, lblLen);
        static const uint8_t kP256PrimeBe[32] = {
            0xffu,0xffu,0xffu,0xffu,0x00u,0x00u,0x00u,0x01u,0x00u,0x00u,0x00u,0x00u,0x00u,0x00u,0x00u,0x00u,
            0x00u,0x00u,0x00u,0x00u,0xffu,0xffu,0xffu,0xffu,0xffu,0xffu,0xffu,0xffu,0xffu,0xffu,0xffu,0xffu
        };
        wcnCopy(kdfIn + 2u + lblLen, kP256PrimeBe, 32u);
        wrLe16(kdfIn + 2u + lblLen + 32u, 256u);
        tb376fc_wifi_hmac_sha256(pwdSeed, 32u, kdfIn, sizeof(kdfIn), pwdValBe);

        U256 x;
        u256FromBe(pwdValBe, &x);
        if (u256Cmp(&x, &kP256P) >= 0) continue;
        U256 x2, x3, threeX, rhs, y, y2;
        modMul(&x, &x, &kP256P, &x2);
        modMul(&x2, &x, &kP256P, &x3);
        modAdd(&x, &x, &kP256P, &threeX);
        modAdd(&threeX, &x, &kP256P, &threeX);
        modSub(&x3, &threeX, &kP256P, &rhs);
        modAdd(&rhs, &kP256B, &kP256P, &rhs);
        modExp(&rhs, &kSqrtExp, &kP256P, &y);
        modMul(&y, &y, &kP256P, &y2);
        if (u256Cmp(&y2, &rhs) == 0 && !found) {
            if ((y.w[0] & 1u) != static_cast<uint32_t>(pwdSeed[31] & 1u)) {
                modSub(&kP256P, &y, &kP256P, &y);
            }
            wcnCopy(&chosen.x, &x, sizeof(U256));
            wcnCopy(&chosen.y, &y, sizeof(U256));
            chosen.inf = false;
            found = true;
        }
    }
    if (!found || !p256OnCurve(&chosen)) {
        return TB376FC_WIFI_ERR_AUTH;
    }
    wcnCopy(out_pwe, &chosen, sizeof(chosen));
    return TB376FC_WIFI_OK;
}

}  // namespace

extern "C" int tb376fc_wifi_sae_p256_derive_commit(
    const char *password,
    size_t password_len,
    const uint8_t sta_mac[6],
    const uint8_t ap_mac[6],
    const uint8_t priv_rand[32],
    const uint8_t mask_rand[32],
    uint8_t out_scalar[32],
    uint8_t out_element_xy[64],
    uint8_t out_pwe_xy[64]) {
    if (!password || password_len == 0u || password_len > 64u || !sta_mac || !ap_mac ||
        !priv_rand || !mask_rand || !out_scalar || !out_element_xy || !out_pwe_xy) {
        return TB376FC_WIFI_ERR_ARG;
    }
    U256 priv, mask, scalar;
    u256FromBe(priv_rand, &priv);
    u256FromBe(mask_rand, &mask);
    const U256 kTwo = {{ 2u,0u,0u,0u,0u,0u,0u,0u }};
    if (u256Cmp(&priv, &kTwo) < 0 || u256Cmp(&priv, &kP256N) >= 0 ||
        u256Cmp(&mask, &kTwo) < 0 || u256Cmp(&mask, &kP256N) >= 0) {
        return TB376FC_WIFI_ERR_ARG;
    }
    modAdd(&priv, &mask, &kP256N, &scalar);
    if (u256Cmp(&scalar, &kTwo) < 0) {
        return TB376FC_WIFI_ERR_AUTH;
    }

    P256Pt pwe, elem;
    const int rc = saeDerivePweP256(password, password_len, sta_mac, ap_mac, &pwe);
    if (rc != TB376FC_WIFI_OK) {
        return rc;
    }
    /* element = inv(mask * PWE) = -(mask * PWE) */
    p256ScalarMul(&pwe, &mask, &elem);
    if (elem.inf) {
        return TB376FC_WIFI_ERR_AUTH;
    }
    modSub(&kP256P, &elem.y, &kP256P, &elem.y);

    u256ToBe(&scalar, out_scalar);
    u256ToBe(&elem.x, out_element_xy + 0u);
    u256ToBe(&elem.y, out_element_xy + 32u);
    u256ToBe(&pwe.x, out_pwe_xy + 0u);
    u256ToBe(&pwe.y, out_pwe_xy + 32u);
    return TB376FC_WIFI_OK;
}

extern "C" int tb376fc_wifi_sae_p256_process_peer_commit(
    const uint8_t own_priv[32],
    const uint8_t own_scalar[32],
    const uint8_t own_element_xy[64],
    const uint8_t pwe_xy[64],
    const uint8_t peer_scalar[32],
    const uint8_t peer_element_xy[64],
    uint8_t out_kck[32],
    uint8_t out_pmk[32],
    uint8_t out_confirm_token[32]) {
    if (!own_priv || !own_scalar || !own_element_xy || !pwe_xy || !peer_scalar ||
        !peer_element_xy || !out_kck || !out_pmk || !out_confirm_token) {
        return TB376FC_WIFI_ERR_ARG;
    }
    /* Anti-reflection check */
    if (wcnCmp(own_scalar, peer_scalar, 32u) == 0 &&
        wcnCmp(own_element_xy, peer_element_xy, 64u) == 0) {
        return TB376FC_WIFI_ERR_AUTH;
    }
    const U256 kTwo = {{ 2u,0u,0u,0u,0u,0u,0u,0u }};
    U256 priv, pScalar, oScalar, sumScalar;
    u256FromBe(own_priv, &priv);
    u256FromBe(own_scalar, &oScalar);
    u256FromBe(peer_scalar, &pScalar);
    if (u256Cmp(&pScalar, &kTwo) < 0 || u256Cmp(&pScalar, &kP256N) >= 0) {
        return TB376FC_WIFI_ERR_AUTH;
    }
    P256Pt pwe, peerElem, spPwe, inner, secretPt;
    wcnZero(&pwe, sizeof(pwe));
    wcnZero(&peerElem, sizeof(peerElem));
    u256FromBe(pwe_xy + 0u, &pwe.x);
    u256FromBe(pwe_xy + 32u, &pwe.y);
    u256FromBe(peer_element_xy + 0u, &peerElem.x);
    u256FromBe(peer_element_xy + 32u, &peerElem.y);
    if (!p256OnCurve(&pwe) || !p256OnCurve(&peerElem)) {
        return TB376FC_WIFI_ERR_AUTH;
    }
    /* K = priv * (peer_scalar * PWE + peer_element) */
    p256ScalarMul(&pwe, &pScalar, &spPwe);
    p256Add(&spPwe, &peerElem, &inner);
    p256ScalarMul(&inner, &priv, &secretPt);
    if (secretPt.inf) {
        return TB376FC_WIFI_ERR_AUTH;
    }

    uint8_t kBe[32], zeroSalt[32], keyseed[32], ctxBytes[32];
    wcnZero(zeroSalt, 32u);
    u256ToBe(&secretPt.x, kBe);
    tb376fc_wifi_hmac_sha256(zeroSalt, 32u, kBe, 32u, keyseed);

    modAdd(&oScalar, &pScalar, &kP256N, &sumScalar);
    u256ToBe(&sumScalar, ctxBytes);

    /* KDF-SHA-256-512(keyseed, "SAE KCK and PMK", (own_scalar + peer_scalar) mod n) */
    static const char kSaeLbl[] = "SAE KCK and PMK";
    const size_t lblLen = sizeof(kSaeLbl) - 1u;
    uint8_t kdfMsg[2u + 15u + 32u + 2u], kckPmk[64];
    wcnCopy(kdfMsg + 2u, kSaeLbl, lblLen);
    wcnCopy(kdfMsg + 2u + lblLen, ctxBytes, 32u);
    wrLe16(kdfMsg + 2u + lblLen + 32u, 512u);
    for (uint16_t ctr = 1u; ctr <= 2u; ++ctr) {
        wrLe16(kdfMsg, ctr);
        tb376fc_wifi_hmac_sha256(keyseed, 32u, kdfMsg, sizeof(kdfMsg), kckPmk + (ctr - 1u) * 32u);
    }
    wcnCopy(out_kck, kckPmk + 0u, 32u);
    wcnCopy(out_pmk, kckPmk + 32u, 32u);
    wcnZero(kBe, sizeof(kBe));
    wcnZero(keyseed, sizeof(keyseed));
    wcnZero(kckPmk, sizeof(kckPmk));

    /* CN(KCK, send_confirm=1, own_scalar, own_element, peer_scalar, peer_element) */
    uint8_t cnMsg[2u + 32u + 64u + 32u + 64u];
    wrLe16(cnMsg + 0u, 1u);
    wcnCopy(cnMsg + 2u, own_scalar, 32u);
    wcnCopy(cnMsg + 34u, own_element_xy, 64u);
    wcnCopy(cnMsg + 98u, peer_scalar, 32u);
    wcnCopy(cnMsg + 130u, peer_element_xy, 64u);
    tb376fc_wifi_hmac_sha256(out_kck, 32u, cnMsg, sizeof(cnMsg), out_confirm_token);
    wcnZero(cnMsg, sizeof(cnMsg));
    return TB376FC_WIFI_OK;
}

/* ========================================================================== */
/* 4. WMI VDEV_START / PEER_CREATE / VDEV_INSTALL_KEY Builders                */
/* ========================================================================== */

extern "C" size_t tb376fc_wifi_wmi_build_vdev_start_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    uint16_t freq_mhz,
    const uint8_t *ssid,
    uint8_t ssid_len,
    uint8_t *out_htc_wmi,
    size_t out_cap) {
    /* 8B HTC + 4B cmd_id + TAG_VDEV_START_CMD(0x58, len=0x40) + TAG_CHAN(0x50, len=0x18) + empty arrays */
    const size_t wmiTlvBytes = 0x44u + 0x1cu + 8u;
    const size_t wmiPayloadBytes = 4u + wmiTlvBytes;
    const size_t totalBytes = 8u + wmiPayloadBytes;
    if (!out_htc_wmi || freq_mhz == 0u || ssid_len > 32u || (ssid_len > 0u && !ssid) || totalBytes > out_cap) {
        return 0u;
    }
    wcnZero(out_htc_wmi, totalBytes);
    out_htc_wmi[0] = htc_ep;
    wrLe16(out_htc_wmi + 2u, static_cast<uint16_t>(wmiPayloadBytes));
    wrLe32(out_htc_wmi + 8u, TB376FC_WIFI_WMI_VDEV_START_CMDID);

    uint8_t *wmi = out_htc_wmi + 12u;
    wrLe32(wmi + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_VDEV_START_CMD, 0x0040u));
    wrLe32(wmi + 0x04u, vdev_id);
    wrLe32(wmi + 0x08u, 0u);   /* requestor_id */
    wrLe32(wmi + 0x0cu, 100u); /* beacon_interval */
    wrLe32(wmi + 0x10u, 1u);   /* dtim_period */
    wrLe32(wmi + 0x14u, 0u);   /* flags */
    wrLe32(wmi + 0x18u, ssid_len);
    if (ssid_len > 0u) {
        wcnCopy(wmi + 0x1cu, ssid, ssid_len);
    }

    uint8_t *ch = wmi + 0x44u;
    wrLe32(ch + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_CHAN, 0x0018u));
    wrLe32(ch + 0x04u, freq_mhz);
    wrLe32(ch + 0x08u, freq_mhz);
    wrLe32(ch + 0x0cu, 0u);
    wrLe32(ch + 0x10u, (freq_mhz >= 5000u) ? 10u : 7u); /* MODE_11AC_VHT80 / MODE_11NG_HT20 */
    wrLe32(ch + 0x14u, 0x00001400u);
    wrLe32(ch + 0x18u, 0x00000014u);

    wrLe32(wmi + 0x60u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT, 0u));
    wrLe32(wmi + 0x64u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT, 0u));
    return totalBytes;
}

extern "C" size_t tb376fc_wifi_wmi_build_peer_create_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    const uint8_t peer_mac[6],
    uint8_t *out_htc_wmi,
    size_t out_cap) {
    const size_t wmiTlvBytes = 0x18u + 4u;
    const size_t wmiPayloadBytes = 4u + wmiTlvBytes;
    const size_t totalBytes = 8u + wmiPayloadBytes;
    if (!peer_mac || !out_htc_wmi || totalBytes > out_cap) {
        return 0u;
    }
    wcnZero(out_htc_wmi, totalBytes);
    out_htc_wmi[0] = htc_ep;
    wrLe16(out_htc_wmi + 2u, static_cast<uint16_t>(wmiPayloadBytes));
    wrLe32(out_htc_wmi + 8u, TB376FC_WIFI_WMI_PEER_CREATE_CMDID);

    uint8_t *wmi = out_htc_wmi + 12u;
    wrLe32(wmi + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_PEER_CREATE_CMD, 0x0014u));
    wrLe32(wmi + 0x04u, vdev_id);
    wrLe32(wmi + 0x08u, rdLe32(peer_mac));
    wrLe32(wmi + 0x0cu, static_cast<uint32_t>(rdLe16(peer_mac + 4u)));
    wrLe32(wmi + 0x10u, 0u); /* peer_type = DEFAULT */
    wrLe32(wmi + 0x18u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT, 0u));
    return totalBytes;
}

extern "C" size_t tb376fc_wifi_wmi_build_install_key_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    const uint8_t peer_mac[6],
    uint8_t key_idx,
    uint32_t key_flags,
    uint32_t key_cipher,
    const uint8_t *key_data,
    uint8_t key_len,
    uint8_t *out_htc_wmi,
    size_t out_cap) {
    if (!peer_mac || !key_data || key_len == 0u || key_len > 32u || !out_htc_wmi) {
        return 0u;
    }
    const size_t alignedKey = (static_cast<size_t>(key_len) + 3u) & ~static_cast<size_t>(3u);
    const size_t wmiTlvBytes = 0x3cu + 4u + alignedKey;
    const size_t wmiPayloadBytes = 4u + wmiTlvBytes;
    const size_t totalBytes = 8u + wmiPayloadBytes;
    if (totalBytes > out_cap) {
        return 0u;
    }
    wcnZero(out_htc_wmi, totalBytes);
    out_htc_wmi[0] = htc_ep;
    wrLe16(out_htc_wmi + 2u, static_cast<uint16_t>(wmiPayloadBytes));
    wrLe32(out_htc_wmi + 8u, TB376FC_WIFI_WMI_VDEV_INSTALL_KEY_CMDID);

    uint8_t *wmi = out_htc_wmi + 12u;
    wrLe32(wmi + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_VDEV_INSTALL_KEY, 0x0038u));
    wrLe32(wmi + 0x04u, vdev_id);
    wrLe32(wmi + 0x08u, rdLe32(peer_mac));
    wrLe32(wmi + 0x0cu, static_cast<uint32_t>(rdLe16(peer_mac + 4u)));
    wrLe32(wmi + 0x10u, key_idx);
    wrLe32(wmi + 0x14u, key_flags);
    wrLe32(wmi + 0x18u, key_cipher);
    wrLe32(wmi + 0x2cu, key_len);

    wrLe32(wmi + 0x3cu, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_BYTE, alignedKey));
    wcnCopy(wmi + 0x40u, key_data, key_len);
    return totalBytes;
}
