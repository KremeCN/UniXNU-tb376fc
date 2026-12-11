// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef TB376FC_FBCAP_CODEC_H
#define TB376FC_FBCAP_CODEC_H

#include <stddef.h>
#include <stdint.h>

// Stream header (16 bytes): "FBCAP001" + u32 totalBytes + u32 frameCount
// Per-frame header (48 bytes):
//   +0  "FRM1" (4B)
//   +4  u32 tag
//   +8  u32 width
//   +12 u32 height
//   +16 u32 srcStride
//   +20 u32 surfFormat
//   +24 u32 flips
//   +28 u32 shownSlot
//   +32 u32 compBytes
//   +36 u32 fnvLo
//   +40 u32 fnvHi
//   +44 u32 encodeUs
static constexpr uint32_t kFbCapStreamHdrBytes = 16u;
static constexpr uint32_t kFbCapFrameHdrBytes = 48u;

static inline void fbcapWriteLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

static inline uint64_t fbcapFnv1aRow(uint64_t h, const uint32_t *row, uint32_t width) {
    for (uint32_t x = 0u; x < width; ++x) {
        const uint32_t px = row[x];
        h ^= static_cast<uint64_t>(px & 0xFFu);
        h *= 1099511628211ULL;
        h ^= static_cast<uint64_t>((px >> 8) & 0xFFu);
        h *= 1099511628211ULL;
        h ^= static_cast<uint64_t>((px >> 16) & 0xFFu);
        h *= 1099511628211ULL;
        h ^= static_cast<uint64_t>((px >> 24) & 0xFFu);
        h *= 1099511628211ULL;
    }
    return h;
}

static inline uint32_t fbcapEncodeFrame(
    const uint8_t *srcBase,
    uint32_t width,
    uint32_t height,
    uint32_t srcStride,
    uint32_t tag,
    uint32_t surfFormat,
    uint32_t flips,
    uint32_t shownSlot,
    uint8_t *outBuf,
    uint32_t outCap,
    uint64_t *outFnv64) {
    if (!srcBase || !outBuf || width == 0u || height == 0u || srcStride < width * 4u) {
        return 0u;
    }
    if (outCap < kFbCapFrameHdrBytes + 64u) {
        return 0u;
    }
    uint8_t * const payloadStart = outBuf + kFbCapFrameHdrBytes;
    uint8_t * const outEnd = outBuf + outCap;
    uint8_t *dst = payloadStart;
    uint64_t fnv = 14695981039346656037ULL;

    for (uint32_t y = 0u; y < height; ++y) {
        const uint32_t * const cur = reinterpret_cast<const uint32_t *>(srcBase + static_cast<uint64_t>(y) * srcStride);
        const uint32_t * const prv = (y > 0u)
            ? reinterpret_cast<const uint32_t *>(srcBase + static_cast<uint64_t>(y - 1u) * srcStride)
            : nullptr;
        fnv = fbcapFnv1aRow(fnv, cur, width);

        uint32_t left = 0xFF000000u;
        uint32_t x = 0u;
        while (x < width) {
            if (static_cast<size_t>(outEnd - dst) < 16u) {
                return 0u;
            }
            const uint32_t px = cur[x];
            if (px == left) {
                uint32_t maxRun = width - x;
                if (maxRun > 4096u) maxRun = 4096u;
                uint32_t n = 1u;
                while (n < maxRun && cur[x + n] == left) {
                    ++n;
                }
                if (n <= 64u) {
                    *dst++ = static_cast<uint8_t>(n - 1u);
                } else {
                    const uint32_t m = n - 1u;
                    *dst++ = static_cast<uint8_t>(0x40u | ((m >> 8) & 0x0Fu));
                    *dst++ = static_cast<uint8_t>(m & 0xFFu);
                }
                x += n;
                continue;
            }
            if (prv != nullptr && px == prv[x]) {
                uint32_t maxRun = width - x;
                if (maxRun > 4096u) maxRun = 4096u;
                uint32_t n = 1u;
                while (n < maxRun && cur[x + n] == prv[x + n]) {
                    ++n;
                }
                if (n <= 64u) {
                    *dst++ = static_cast<uint8_t>(0x50u + (n - 1u));
                } else {
                    const uint32_t m = n - 1u;
                    *dst++ = static_cast<uint8_t>(0x90u | ((m >> 8) & 0x0Fu));
                    *dst++ = static_cast<uint8_t>(m & 0xFFu);
                }
                x += n;
                left = cur[x - 1u];
                continue;
            }
            if (((px ^ left) & 0xFF000000u) == 0u) {
                const int32_t db = static_cast<int32_t>(px & 0xFFu) - static_cast<int32_t>(left & 0xFFu);
                const int32_t dg = static_cast<int32_t>((px >> 8) & 0xFFu) - static_cast<int32_t>((left >> 8) & 0xFFu);
                const int32_t dr = static_cast<int32_t>((px >> 16) & 0xFFu) - static_cast<int32_t>((left >> 16) & 0xFFu);
                if (dr >= -8 && dr <= 7 && dg >= -8 && dg <= 7 && db >= -8 && db <= 7) {
                    *dst++ = static_cast<uint8_t>(0xA0u | static_cast<uint32_t>(dr + 8));
                    *dst++ = static_cast<uint8_t>((static_cast<uint32_t>(dg + 8) << 4) | static_cast<uint32_t>(db + 8));
                    left = px;
                    ++x;
                    continue;
                }
                if (dg >= -32 && dg <= 31 && dr >= -128 && dr <= 127 && db >= -128 && db <= 127) {
                    *dst++ = static_cast<uint8_t>(0xB0u + static_cast<uint32_t>(dg + 32));
                    *dst++ = static_cast<uint8_t>(static_cast<uint32_t>(dr + 128));
                    *dst++ = static_cast<uint8_t>(static_cast<uint32_t>(db + 128));
                    left = px;
                    ++x;
                    continue;
                }
            }
            *dst++ = 0xFEu;
            fbcapWriteLe32(dst, px);
            dst += 4u;
            left = px;
            ++x;
        }
    }

    const uint32_t compBytes = static_cast<uint32_t>(dst - payloadStart);
    while (((dst - outBuf) & 3) != 0) {
        if (dst >= outEnd) return 0u;
        *dst++ = 0u;
    }

    outBuf[0] = 'F'; outBuf[1] = 'R'; outBuf[2] = 'M'; outBuf[3] = '1';
    fbcapWriteLe32(outBuf + 4u, tag);
    fbcapWriteLe32(outBuf + 8u, width);
    fbcapWriteLe32(outBuf + 12u, height);
    fbcapWriteLe32(outBuf + 16u, srcStride);
    fbcapWriteLe32(outBuf + 20u, surfFormat);
    fbcapWriteLe32(outBuf + 24u, flips);
    fbcapWriteLe32(outBuf + 28u, shownSlot);
    fbcapWriteLe32(outBuf + 32u, compBytes);
    fbcapWriteLe32(outBuf + 36u, static_cast<uint32_t>(fnv & 0xFFFFFFFFULL));
    fbcapWriteLe32(outBuf + 40u, static_cast<uint32_t>(fnv >> 32));
    fbcapWriteLe32(outBuf + 44u, 0u);
    if (outFnv64) *outFnv64 = fnv;
    return static_cast<uint32_t>(dst - outBuf);
}

#endif  // TB376FC_FBCAP_CODEC_H
