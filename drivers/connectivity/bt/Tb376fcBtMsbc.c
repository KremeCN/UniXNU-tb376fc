// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-Integer C11 Bluetooth HFP mSBC (16 kHz Wideband Speech) Codec
// & Sliding H2 Synchronizer.
// Strictly -mgeneral-regs-only -fno-builtin: 0 FP/SIMD, 0 dc zva, 0 heap, 0 writable static __DATA.
#include "Tb376fcBtMsbc.h"

static const int16_t kMsbcProtoAna[80] = {
         0,      5,     11,     18,     27,     37,     48,     58,
        66,     69,     65,     53,     30,     -6,    -54,   -115,
       185,    263,    343,    418,    480,    521,    532,    502,
       424,    290,     96,   -161,   -480,   -856,  -1280,  -1743,
      2228,   2719,   3197,   3644,   4039,   4367,   4612,   4764,
      4815,   4764,   4612,   4367,   4039,   3644,   3197,   2719,
     -2228,  -1743,  -1280,   -856,   -480,   -161,     96,    290,
       424,    502,    532,    521,    480,    418,    343,    263,
      -185,   -115,    -54,     -6,     30,     53,     65,     69,
        66,     58,     48,     37,     27,     18,     11,      5,
};

static const int32_t kMsbcProtoSyn[80] = {
          0,     -41,     -90,    -145,    -216,    -299,    -387,    -468,
       -527,    -551,    -523,    -424,    -236,      47,     432,     917,
      -1484,   -2105,   -2742,   -3342,   -3841,   -4169,   -4252,   -4016,
      -3391,   -2322,    -767,    1289,    3838,    6845,   10243,   13943,
     -17826,  -21754,  -25579,  -29150,  -32313,  -34934,  -36898,  -38113,
     -38523,  -38113,  -36898,  -34934,  -32313,  -29150,  -25579,  -21754,
      17826,   13943,   10243,    6845,    3838,    1289,    -767,   -2322,
      -3391,   -4016,   -4252,   -4169,   -3841,   -3342,   -2742,   -2105,
       1484,     917,     432,      47,    -236,    -424,    -523,    -551,
       -527,    -468,    -387,    -299,    -216,    -145,     -90,     -41,
};

static const int32_t kMsbcMAna[8][16] = {
    {  23170,  27246,  30274,  32138,  32768,  32138,  30274,  27246,  23170,  18205,  12540,   6393,      0,  -6393, -12540, -18205 },
    { -23170,  -6393,  12540,  27246,  32768,  27246,  12540,  -6393, -23170, -32138, -30274, -18205,      0,  18205,  30274,  32138 },
    { -23170, -32138, -12540,  18205,  32768,  18205, -12540, -32138, -23170,   6393,  30274,  27246,      0, -27246, -30274,  -6393 },
    {  23170, -18205, -30274,   6393,  32768,   6393, -30274, -18205,  23170,  27246, -12540, -32138,      0,  32138,  12540, -27246 },
    {  23170,  18205, -30274,  -6393,  32768,  -6393, -30274,  18205,  23170, -27246, -12540,  32138,      0, -32138,  12540,  27246 },
    { -23170,  32138, -12540, -18205,  32768, -18205, -12540,  32138, -23170,  -6393,  30274, -27246,      0,  27246, -30274,   6393 },
    { -23170,   6393,  12540, -27246,  32768, -27246,  12540,   6393, -23170,  32138, -30274,  18205,      0, -18205,  30274, -32138 },
    {  23170, -27246,  30274, -32138,  32768, -32138,  30274, -27246,  23170, -18205,  12540,  -6393,      0,   6393, -12540,  18205 },
};

static const int32_t kMsbcNSyn[16][8] = {
    {  23170, -23170, -23170,  23170,  23170, -23170, -23170,  23170 },
    {  18205, -32138,   6393,  27246, -27246,  -6393,  32138, -18205 },
    {  12540, -30274,  30274, -12540, -12540,  30274, -30274,  12540 },
    {   6393, -18205,  27246, -32138,  32138, -27246,  18205,  -6393 },
    {      0,      0,      0,      0,      0,      0,      0,      0 },
    {  -6393,  18205, -27246,  32138, -32138,  27246, -18205,   6393 },
    { -12540,  30274, -30274,  12540,  12540, -30274,  30274, -12540 },
    { -18205,  32138,  -6393, -27246,  27246,   6393, -32138,  18205 },
    { -23170,  23170,  23170, -23170, -23170,  23170,  23170, -23170 },
    { -27246,   6393,  32138,  18205, -18205, -32138,  -6393,  27246 },
    { -30274, -12540,  12540,  30274,  30274,  12540, -12540, -30274 },
    { -32138, -27246, -18205,  -6393,   6393,  18205,  27246,  32138 },
    { -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768 },
    { -32138, -27246, -18205,  -6393,   6393,  18205,  27246,  32138 },
    { -30274, -12540,  12540,  30274,  30274,  12540, -12540, -30274 },
    { -27246,   6393,  32138,  18205, -18205, -32138,  -6393,  27246 },
};

static const int8_t kMsbcOffset8[8] = { -2, 0, 0, 0, 0, 0, 0, 1 };
static const uint8_t kMsbcH2Seq[4] = { 0x08u, 0x38u, 0xC8u, 0xF8u };

static inline int16_t msbc_rd_s16_le(const uint8_t *p) {
    const uint16_t u = (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8u));
    return (int16_t)u;
}

static inline void msbc_wr_s16_le(uint8_t *p, int16_t v) {
    const uint16_t u = (uint16_t)v;
    p[0] = (uint8_t)(u & 0xFFu);
    p[1] = (uint8_t)((u >> 8u) & 0xFFu);
}

static inline int64_t msbc_asr64(int64_t v, unsigned shift) {
    if (v >= 0) {
        return (int64_t)((uint64_t)v >> shift);
    }
    const uint64_t mag = (uint64_t)(-(v + 1)) + 1ull;
    const uint64_t q = (mag + ((1ull << shift) - 1ull)) >> shift;
    return -(int64_t)q;
}

static int msbc_is_h2_seq(uint8_t b1) {
    return (b1 == 0x08u || b1 == 0x38u || b1 == 0xC8u || b1 == 0xF8u) ? 1 : 0;
}

static void msbc_bit_alloc(const uint8_t sf[8], uint8_t bits[8]) {
    int32_t bitneed[8];
    int32_t max_bn = -32;
    for (uint32_t sb = 0u; sb < 8u; ++sb) {
        if (sf[sb] == 0u) {
            bitneed[sb] = -5;
        } else {
            const int32_t loud = (int32_t)sf[sb] - (int32_t)kMsbcOffset8[sb];
            bitneed[sb] = (loud > 0) ? (loud / 2) : loud;
        }
        if (bitneed[sb] > max_bn) max_bn = bitneed[sb];
    }

    int32_t bitcount = 0;
    int32_t slicecount = 0;
    int32_t bitslice = max_bn + 1;
    do {
        bitslice--;
        bitcount += slicecount;
        slicecount = 0;
        for (uint32_t sb = 0u; sb < 8u; ++sb) {
            if (bitneed[sb] > bitslice + 1 && bitneed[sb] < bitslice + 16) {
                slicecount++;
            } else if (bitneed[sb] == bitslice + 1) {
                slicecount += 2;
            }
        }
    } while (bitcount + slicecount < 26);

    if (bitcount + slicecount == 26) {
        bitcount += slicecount;
        bitslice--;
    }

    for (uint32_t sb = 0u; sb < 8u; ++sb) {
        if (bitneed[sb] < bitslice + 2) {
            bits[sb] = 0u;
        } else {
            const int32_t d = bitneed[sb] - bitslice;
            bits[sb] = (d > 16) ? 16u : (uint8_t)d;
        }
    }

    for (uint32_t sb = 0u; sb < 8u && bitcount < 26; ++sb) {
        if (bits[sb] >= 2u && bits[sb] < 16u) {
            bits[sb]++;
            bitcount++;
        } else if (bitneed[sb] == bitslice + 1 && 26 > bitcount + 1) {
            bits[sb] = 2u;
            bitcount += 2;
        }
    }
    for (uint32_t sb = 0u; sb < 8u && bitcount < 26; ++sb) {
        if (bits[sb] < 16u) {
            bits[sb]++;
            bitcount++;
        }
    }
}

void tb376fc_bt_msbc_reset(Tb376fcBtMsbcState *st) {
    if (!st) return;
    volatile uint8_t *p = (volatile uint8_t *)st;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(*st); ++i) {
        p[i] = 0u;
    }
}

uint8_t tb376fc_bt_msbc_crc8(const uint8_t frame57[TB376FC_BT_MSBC_FRAME_BYTES]) {
    uint8_t crc = 0x0Fu;
    const uint8_t bytes[6] = {
        frame57[1], frame57[2],
        frame57[4], frame57[5], frame57[6], frame57[7]
    };
    for (uint32_t i = 0u; i < 6u; ++i) {
        const uint8_t b = bytes[i];
        for (int bit = 7; bit >= 0; --bit) {
            const uint8_t msb = (uint8_t)(((crc >> 7u) ^ ((b >> (unsigned)bit) & 1u)) & 1u);
            crc = (uint8_t)((crc << 1u) & 0xFFu);
            if (msb) crc ^= 0x1Du;
        }
    }
    return crc;
}

void tb376fc_bt_msbc_encode_frame(
    Tb376fcBtMsbcState *st,
    const uint8_t pcm240[TB376FC_BT_MSBC_PCM_BYTES],
    uint8_t out57[TB376FC_BT_MSBC_FRAME_BYTES]) {
    if (!st || !pcm240 || !out57) return;

    int64_t sb[15][8];
    for (uint32_t blk = 0u; blk < 15u; ++blk) {
        for (int i = 79; i >= 8; --i) {
            st->enc_x[i] = st->enc_x[i - 8];
        }
        for (uint32_t j = 0u; j < 8u; ++j) {
            const int16_t s = msbc_rd_s16_le(pcm240 + (blk * 8u + j) * 2u);
            const uint32_t mag = (s < 0) ? (uint32_t)(-(int32_t)s) : (uint32_t)s;
            if (mag > st->tx_peak_abs) st->tx_peak_abs = mag;
            st->enc_x[7u - j] = (int32_t)s;
        }

        int64_t y[16];
        for (uint32_t k = 0u; k < 16u; ++k) {
            int64_t acc = 0;
            for (uint32_t j = 0u; j < 5u; ++j) {
                const uint32_t idx = k + 16u * j;
                acc += (int64_t)st->enc_x[idx] * (int64_t)kMsbcProtoAna[idx];
            }
            y[k] = acc;
        }
        for (uint32_t i = 0u; i < 8u; ++i) {
            int64_t acc = 0;
            for (uint32_t k = 0u; k < 16u; ++k) {
                acc += (int64_t)kMsbcMAna[i][k] * y[k];
            }
            sb[blk][i] = msbc_asr64(acc, 15u);
        }
    }

    uint8_t sf[8];
    for (uint32_t i = 0u; i < 8u; ++i) {
        uint64_t mx = 0ull;
        for (uint32_t blk = 0u; blk < 15u; ++blk) {
            const int64_t v = sb[blk][i];
            const uint64_t av = (v < 0) ? ((uint64_t)(-(v + 1)) + 1ull) : (uint64_t)v;
            if (av > mx) mx = av;
        }
        uint8_t s = 0u;
        while (s < 15u && (1ull << (unsigned)(s + 16u)) <= mx) {
            s++;
        }
        sf[i] = s;
    }

    uint8_t bits[8];
    msbc_bit_alloc(sf, bits);

    for (uint32_t i = 0u; i < TB376FC_BT_MSBC_FRAME_BYTES; ++i) {
        out57[i] = 0u;
    }
    out57[0] = 0xADu;
    out57[1] = 0x00u;
    out57[2] = 0x00u;
    for (uint32_t i = 0u; i < 4u; ++i) {
        out57[4u + i] = (uint8_t)(((sf[2u * i] & 0x0Fu) << 4u) | (sf[2u * i + 1u] & 0x0Fu));
    }
    out57[3] = tb376fc_bt_msbc_crc8(out57);

    uint32_t bitpos = 64u;
    for (uint32_t blk = 0u; blk < 15u; ++blk) {
        for (uint32_t i = 0u; i < 8u; ++i) {
            const uint8_t b = bits[i];
            if (b > 0u) {
                const int64_t levels = (int64_t)((1ull << b) - 1ull);
                const int64_t half_range = (int64_t)(1ull << (unsigned)(sf[i] + 16u));
                const int64_t num = (sb[blk][i] + half_range) * levels;
                int64_t q = msbc_asr64(num, (unsigned)(sf[i] + 17u));
                if (q < 0) q = 0;
                else if (q >= levels) q = levels - 1;
                const uint32_t uq = (uint32_t)q;
                for (int k = (int)b - 1; k >= 0; --k) {
                    if ((uq >> (unsigned)k) & 1u) {
                        out57[bitpos >> 3u] |= (uint8_t)(1u << (7u - (bitpos & 7u)));
                    }
                    bitpos++;
                }
            }
        }
    }
    st->enc_frames++;
}

void tb376fc_bt_msbc_encode_h2(
    Tb376fcBtMsbcState *st,
    const uint8_t pcm240[TB376FC_BT_MSBC_PCM_BYTES],
    uint8_t out60[TB376FC_BT_MSBC_H2_PKT_BYTES]) {
    if (!st || !pcm240 || !out60) return;
    out60[0] = 0x01u;
    out60[1] = kMsbcH2Seq[st->tx_h2_seq & 3u];
    st->tx_h2_seq = (uint8_t)((st->tx_h2_seq + 1u) & 3u);
    tb376fc_bt_msbc_encode_frame(st, pcm240, out60 + 2u);
    out60[59] = 0x00u;
}

int tb376fc_bt_msbc_decode_frame(
    Tb376fcBtMsbcState *st,
    const uint8_t frame57[TB376FC_BT_MSBC_FRAME_BYTES],
    uint8_t out_pcm240[TB376FC_BT_MSBC_PCM_BYTES]) {
    if (!st || !frame57 || !out_pcm240) return 0;
    if (frame57[0] != 0xADu || frame57[1] != 0x00u || frame57[2] != 0x00u) return 0;
    if (tb376fc_bt_msbc_crc8(frame57) != frame57[3]) return 0;

    uint8_t sf[8];
    for (uint32_t i = 0u; i < 4u; ++i) {
        sf[2u * i]      = (uint8_t)((frame57[4u + i] >> 4u) & 0x0Fu);
        sf[2u * i + 1u] = (uint8_t)(frame57[4u + i] & 0x0Fu);
    }
    st->last_rx_sf0 = sf[0];

    uint8_t bits[8];
    msbc_bit_alloc(sf, bits);

    uint32_t bitpos = 64u;
    uint32_t out_idx = 0u;
    int16_t last_s = 0;

    for (uint32_t blk = 0u; blk < 15u; ++blk) {
        int64_t sb[8];
        for (uint32_t i = 0u; i < 8u; ++i) {
            const uint8_t b = bits[i];
            if (b > 0u) {
                uint32_t q = 0u;
                for (uint8_t k = 0u; k < b; ++k) {
                    const uint32_t bit = (uint32_t)((frame57[bitpos >> 3u] >> (7u - (bitpos & 7u))) & 1u);
                    q = (q << 1u) | bit;
                    bitpos++;
                }
                const int64_t levels = (int64_t)((1ull << b) - 1ull);
                const int64_t diff = (int64_t)(2u * q + 1u) - levels;
                const uint32_t sh = (uint32_t)sf[i] + 16u;
                const int64_t num = (diff >= 0)
                    ? (int64_t)((uint64_t)diff << sh)
                    : -(int64_t)((uint64_t)(-diff) << sh);
                sb[i] = num / levels;
            } else {
                sb[i] = 0;
            }
        }

        for (int i = 159; i >= 16; --i) {
            st->dec_v[i] = st->dec_v[i - 16];
        }
        for (uint32_t k = 0u; k < 16u; ++k) {
            int64_t acc = 0;
            for (uint32_t i = 0u; i < 8u; ++i) {
                acc += (int64_t)kMsbcNSyn[k][i] * sb[i];
            }
            int64_t v = msbc_asr64(acc, 15u);
            if (v > (int64_t)INT32_MAX) v = (int64_t)INT32_MAX;
            else if (v < (int64_t)INT32_MIN) v = (int64_t)INT32_MIN;
            st->dec_v[k] = (int32_t)v;
        }

        int32_t u[80];
        for (uint32_t j = 0u; j < 5u; ++j) {
            for (uint32_t k = 0u; k < 8u; ++k) {
                u[j * 16u + k]      = st->dec_v[j * 32u + k];
                u[j * 16u + 8u + k] = st->dec_v[j * 32u + 24u + k];
            }
        }

        for (uint32_t k = 0u; k < 8u; ++k) {
            int64_t acc = 0;
            for (uint32_t j = 0u; j < 10u; ++j) {
                const uint32_t idx = k + 8u * j;
                acc += (int64_t)u[idx] * (int64_t)kMsbcProtoSyn[idx];
            }
            int64_t s = msbc_asr64(acc + (1ll << 29u), 30u);
            if (s > 32767) s = 32767;
            else if (s < -32768) s = -32768;
            last_s = (int16_t)s;
            const uint32_t mag = (last_s < 0) ? (uint32_t)(-(int32_t)last_s) : (uint32_t)last_s;
            if (mag > st->rx_peak_abs) st->rx_peak_abs = mag;
            msbc_wr_s16_le(out_pcm240 + out_idx * 2u, last_s);
            out_idx++;
        }
    }

    st->last_plc_sample = last_s;
    st->dec_ok++;
    return 1;
}

void tb376fc_bt_msbc_plc_frame(
    Tb376fcBtMsbcState *st,
    uint8_t out_pcm240[TB376FC_BT_MSBC_PCM_BYTES]) {
    if (!st || !out_pcm240) return;
    int32_t s = (int32_t)st->last_plc_sample;
    for (uint32_t i = 0u; i < TB376FC_BT_MSBC_PCM_SAMPLES; ++i) {
        s = (s * 15) / 16;
        msbc_wr_s16_le(out_pcm240 + i * 2u, (int16_t)s);
    }
    st->last_plc_sample = (int16_t)s;
    st->dec_plc++;
}

static void msbc_ring_consume(Tb376fcBtMsbcState *st, uint32_t n) {
    if (n >= (uint32_t)st->rx_ring_len) {
        st->rx_ring_len = 0u;
        return;
    }
    const uint32_t rem = (uint32_t)st->rx_ring_len - n;
    for (uint32_t i = 0u; i < rem; ++i) {
        st->rx_ring[i] = st->rx_ring[n + i];
    }
    st->rx_ring_len = (uint16_t)rem;
}

int tb376fc_bt_msbc_rx_push_and_decode(
    Tb376fcBtMsbcState *st,
    const uint8_t *rx_bytes,
    uint32_t rx_len,
    uint8_t psf,
    uint8_t out_pcm240[TB376FC_BT_MSBC_PCM_BYTES]) {
    if (!st || !out_pcm240) return TB376FC_BT_MSBC_RX_PLC;

    /* Radio error/loss flagged by controller (Packet_Status_Flag != 0) or empty slot:
     * Discard broken partial frame in rx_ring and advance air-window accumulator by one
     * air slot (60 B on 2-EV3 -> immediate PLC; 30 B on EV3 -> emit 1 PLC per 60 B / 7.5 ms). */
    if (psf != 0u || !rx_bytes || rx_len == 0u) {
        const uint32_t slot = (rx_len > 0u && rx_len <= TB376FC_BT_MSBC_H2_PKT_BYTES)
                              ? rx_len
                              : ((st->rx_slot_bytes > 0u &&
                                  st->rx_slot_bytes <= TB376FC_BT_MSBC_H2_PKT_BYTES)
                                 ? (uint32_t)st->rx_slot_bytes
                                 : TB376FC_BT_MSBC_H2_PKT_BYTES);
        st->rx_ring_len = 0u;
        st->dec_synced = 0u;
        uint32_t acc = (uint32_t)st->rx_air_accum + slot;
        if (acc < TB376FC_BT_MSBC_H2_PKT_BYTES) {
            st->rx_air_accum = (uint8_t)acc;
            return TB376FC_BT_MSBC_RX_NEED_MORE;
        }
        acc -= TB376FC_BT_MSBC_H2_PKT_BYTES;
        if (acc > 59u) acc = 59u;
        st->rx_air_accum = (uint8_t)acc;
        tb376fc_bt_msbc_plc_frame(st, out_pcm240);
        return TB376FC_BT_MSBC_RX_PLC;
    }

    if (rx_len <= TB376FC_BT_MSBC_H2_PKT_BYTES) {
        st->rx_slot_bytes = (uint8_t)rx_len;
    }
    const uint32_t add_air = (rx_len > TB376FC_BT_MSBC_H2_PKT_BYTES)
                             ? TB376FC_BT_MSBC_H2_PKT_BYTES
                             : rx_len;

    if (rx_len > TB376FC_BT_MSBC_RX_RING_CAP) {
        rx_bytes += (rx_len - TB376FC_BT_MSBC_RX_RING_CAP);
        rx_len = TB376FC_BT_MSBC_RX_RING_CAP;
    }
    if ((uint32_t)st->rx_ring_len + rx_len > TB376FC_BT_MSBC_RX_RING_CAP) {
        const uint32_t drop = ((uint32_t)st->rx_ring_len + rx_len) - TB376FC_BT_MSBC_RX_RING_CAP;
        msbc_ring_consume(st, drop);
    }
    for (uint32_t i = 0u; i < rx_len; ++i) {
        st->rx_ring[st->rx_ring_len + i] = rx_bytes[i];
    }
    st->rx_ring_len = (uint16_t)(st->rx_ring_len + rx_len);
    uint32_t acc = (uint32_t)st->rx_air_accum + add_air;

    /* Pass 1: Strict H2 (01 {08|38|C8|F8}) + mSBC (AD 00 00 <valid_crc8>) + 1B pad = 60 B */
    if (st->rx_ring_len >= TB376FC_BT_MSBC_H2_PKT_BYTES) {
        const uint32_t max_pos = (uint32_t)st->rx_ring_len - TB376FC_BT_MSBC_H2_PKT_BYTES;
        for (uint32_t pos = 0u; pos <= max_pos; ++pos) {
            if (st->rx_ring[pos] == 0x01u &&
                msbc_is_h2_seq(st->rx_ring[pos + 1u]) &&
                st->rx_ring[pos + 2u] == 0xADu &&
                st->rx_ring[pos + 3u] == 0x00u &&
                st->rx_ring[pos + 4u] == 0x00u &&
                tb376fc_bt_msbc_crc8(st->rx_ring + pos + 2u) == st->rx_ring[pos + 5u]) {
                if (pos > 0u || !st->dec_synced) {
                    st->dec_resync++;
                    st->dec_synced = 1u;
                }
                const int ok = tb376fc_bt_msbc_decode_frame(st, st->rx_ring + pos + 2u, out_pcm240);
                msbc_ring_consume(st, pos + TB376FC_BT_MSBC_H2_PKT_BYTES);
                if (ok) {
                    acc = (acc >= TB376FC_BT_MSBC_H2_PKT_BYTES)
                          ? (acc - TB376FC_BT_MSBC_H2_PKT_BYTES)
                          : 0u;
                    if (acc > 59u) acc = 59u;
                    st->rx_air_accum = (uint8_t)acc;
                    return TB376FC_BT_MSBC_RX_DECODED;
                }
                break;
            }
        }
    }

    /* Pass 2: Fallback raw 57 B mSBC frame (AD 00 00 <valid_crc8>) in case H2 header was corrupted */
    if (st->rx_ring_len >= TB376FC_BT_MSBC_FRAME_BYTES) {
        const uint32_t max_pos = (uint32_t)st->rx_ring_len - TB376FC_BT_MSBC_FRAME_BYTES;
        for (uint32_t pos = 0u; pos <= max_pos; ++pos) {
            if (st->rx_ring[pos] == 0xADu &&
                st->rx_ring[pos + 1u] == 0x00u &&
                st->rx_ring[pos + 2u] == 0x00u &&
                tb376fc_bt_msbc_crc8(st->rx_ring + pos) == st->rx_ring[pos + 3u]) {
                st->dec_resync++;
                st->dec_synced = 1u;
                const int ok = tb376fc_bt_msbc_decode_frame(st, st->rx_ring + pos, out_pcm240);
                uint32_t adv = pos + TB376FC_BT_MSBC_FRAME_BYTES;
                if (adv < (uint32_t)st->rx_ring_len && st->rx_ring[adv] == 0x00u) adv++;
                msbc_ring_consume(st, adv);
                if (ok) {
                    acc = (acc >= TB376FC_BT_MSBC_H2_PKT_BYTES)
                          ? (acc - TB376FC_BT_MSBC_H2_PKT_BYTES)
                          : 0u;
                    if (acc > 59u) acc = 59u;
                    st->rx_air_accum = (uint8_t)acc;
                    return TB376FC_BT_MSBC_RX_DECODED;
                }
                break;
            }
        }
    }

    /* BT-HFP-01: For EV3 (<60 B) fragments, accumulate until a full 60 B air window arrives
     * instead of emitting a spurious 240 B PLC frame on every half-frame! */
    if (acc < TB376FC_BT_MSBC_H2_PKT_BYTES) {
        st->rx_air_accum = (uint8_t)acc;
        return TB376FC_BT_MSBC_RX_NEED_MORE;
    }

    acc -= TB376FC_BT_MSBC_H2_PKT_BYTES;
    if (acc > 59u) acc = 59u;
    st->rx_air_accum = (uint8_t)acc;

    /* Keep up to 59 trailing bytes so a frame straddling the next 60 B window is caught */
    if (st->rx_ring_len > 59u) {
        msbc_ring_consume(st, (uint32_t)st->rx_ring_len - 59u);
    }
    st->dec_synced = 0u;
    tb376fc_bt_msbc_plc_frame(st, out_pcm240);
    return TB376FC_BT_MSBC_RX_PLC;
}

uint32_t tb376fc_bt_pcm16_apply_uplink_gain(
    uint8_t *pcm,
    uint32_t num_samples) {
    if (!pcm || num_samples == 0u) return 0u;
    uint32_t peak = 0u;
    for (uint32_t i = 0u; i < num_samples; ++i) {
        const int32_t s = (int32_t)msbc_rd_s16_le(pcm + i * 2u);
        const int neg = (s < 0);
        const uint32_t x = neg ? (uint32_t)(-s) : (uint32_t)s;
        uint32_t y;
        if (x <= 9600u) {
            /* Linear +7.5 dB (2.375x = 19/8) so typical HFP mic speech hits healthy meter level */
            y = (x * 19u) >> 3u;
        } else if (x <= 16000u) {
            /* Smooth 1:1 soft-knee compression (22800..29200 = -3.1..-1.0 dBFS) */
            y = 22800u + (x - 9600u);
        } else {
            /* Gentle 4:1 ceiling limiter (29200..32767 = -1.0..0 dBFS), zero harsh clipping */
            y = 29200u + ((x - 16000u) >> 2u);
            if (y > 32767u) y = 32767u;
        }
        if (y > peak) peak = y;
        const int32_t out = neg ? -(int32_t)y : (int32_t)y;
        msbc_wr_s16_le(pcm + i * 2u, (int16_t)out);
    }
    return peak;
}

uint32_t tb376fc_bt_msbc_apply_uplink_gain(
    uint8_t pcm240[TB376FC_BT_MSBC_PCM_BYTES]) {
    return tb376fc_bt_pcm16_apply_uplink_gain(pcm240, TB376FC_BT_MSBC_PCM_SAMPLES);
}
