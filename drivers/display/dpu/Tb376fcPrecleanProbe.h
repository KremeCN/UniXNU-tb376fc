// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef TB376FC_PRECLEAN_PROBE_H
#define TB376FC_PRECLEAN_PROBE_H

#include <stddef.h>
#include <stdint.h>
#include "Tb376fcDisplayCore.h"
#include "fbcap_codec.h"

#define TB376FC_PRECLEAN_FORBIDDEN_HI_BASE UINT64_C(0x00000009f4110000)
#define TB376FC_PRECLEAN_FORBIDDEN_HI_END  UINT64_C(0x0000000a00000000)
#define TB376FC_PRECLEAN_FBCAP_TAG         UINT32_C(15)
#define TB376FC_PRECLEAN_FALLBACK_HEIGHT   UINT32_C(640)
#define TB376FC_PRECLEAN_SURF_FMT_BGRA     UINT32_C(0x42475241)

struct Tb376fcPrecleanMetrics {
    uint32_t valid;
    uint32_t width;
    uint32_t height;
    uint32_t top600_nonblk;
    uint32_t full_nonblk;
    uint32_t green_px;
    uint32_t text_px;
    int32_t first_y;
    int32_t last_y;
    int32_t top600_last_y;
};

static inline bool tb376fcPrecleanIsSafeRange(uint64_t physAddr, uint64_t bytes) {
    if (!tb376fcDispDispIsSafeFbRange(physAddr, bytes)) {
        return false;
    }
    const uint64_t end = physAddr + bytes;
    if ((physAddr < TB376FC_PRECLEAN_FORBIDDEN_HI_END) &&
        (end > TB376FC_PRECLEAN_FORBIDDEN_HI_BASE)) {
        return false;
    }
    return true;
}

static inline void tb376fcPrecleanAccumPixel(
    uint32_t px,
    uint32_t y,
    Tb376fcPrecleanMetrics *m) {
    if ((px & 0x00ffffffu) == 0u) {
        return;
    }
    m->full_nonblk += 1u;
    if (m->first_y < 0) {
        m->first_y = static_cast<int32_t>(y);
    }
    m->last_y = static_cast<int32_t>(y);
    if (y < 600u) {
        m->top600_nonblk += 1u;
        m->top600_last_y = static_cast<int32_t>(y);
    }
    const uint32_t b = px & 0xffu;
    const uint32_t g = (px >> 8u) & 0xffu;
    const uint32_t r = (px >> 16u) & 0xffu;
    if (g >= 200u && r < 40u && b < 40u) {
        m->green_px += 1u;
    }
    if (r >= 100u && g >= 100u && b >= 100u) {
        m->text_px += 1u;
    }
}

static inline bool tb376fcPrecleanEncodeRow(
    const uint32_t *cur,
    const uint32_t *prv,
    uint32_t width,
    uint8_t **ioDst,
    uint8_t *outEnd,
    uint64_t *ioFnv) {
    uint8_t *dst = *ioDst;
    *ioFnv = fbcapFnv1aRow(*ioFnv, cur, width);

    uint32_t left = 0xFF000000u;
    uint32_t x = 0u;
    while (x < width) {
        if (static_cast<size_t>(outEnd - dst) < 16u) {
            return false;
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
                *dst++ = static_cast<uint8_t>(0x40u | ((m >> 8u) & 0x0Fu));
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
                *dst++ = static_cast<uint8_t>(0x90u | ((m >> 8u) & 0x0Fu));
                *dst++ = static_cast<uint8_t>(m & 0xFFu);
            }
            x += n;
            left = cur[x - 1u];
            continue;
        }
        if (((px ^ left) & 0xFF000000u) == 0u) {
            const int32_t db = static_cast<int32_t>(px & 0xFFu) - static_cast<int32_t>(left & 0xFFu);
            const int32_t dg = static_cast<int32_t>((px >> 8u) & 0xFFu) - static_cast<int32_t>((left >> 8u) & 0xFFu);
            const int32_t dr = static_cast<int32_t>((px >> 16u) & 0xFFu) - static_cast<int32_t>((left >> 16u) & 0xFFu);
            if (dr >= -8 && dr <= 7 && dg >= -8 && dg <= 7 && db >= -8 && db <= 7) {
                *dst++ = static_cast<uint8_t>(0xA0u | static_cast<uint32_t>(dr + 8));
                *dst++ = static_cast<uint8_t>((static_cast<uint32_t>(dg + 8) << 4u) | static_cast<uint32_t>(db + 8));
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
    *ioDst = dst;
    return true;
}

// Single-pass strictly read-only pre-clean framebuffer scanner + optional lossless FBCAP001
// FRM1 capture (tag=15). Reads WC/inhibit framebuffer memory EXACTLY ONCE per pixel via
// volatile general-register loads (0 FP/SIMD, 0 dc zva, 0 writes to framebuffer).
// When outFrmBuf == nullptr, allocates/uses ZERO capture buffers.
static inline bool tb376fcPrecleanScanAndCapture(
    const volatile void *src,
    uint64_t srcPhysBase,
    uint64_t srcBytes,
    uint64_t rowBytes,
    uint32_t width,
    uint32_t height,
    Tb376fcPrecleanMetrics *outMetrics,
    uint32_t *rowBufA,
    uint32_t *rowBufB,
    uint8_t *outFrmBuf,
    uint32_t outFrmCap,
    uint32_t tag,
    uint32_t fallbackHeight,
    uint32_t *outFrmBytes,
    uint32_t *outCapHeight,
    uint64_t *outFnv64) {
    if (outFrmBytes) *outFrmBytes = 0u;
    if (outCapHeight) *outCapHeight = 0u;
    if (outFnv64) *outFnv64 = 0ull;
    if (!outMetrics) return false;

    outMetrics->valid = 0u;
    outMetrics->width = width;
    outMetrics->height = height;
    outMetrics->top600_nonblk = 0u;
    outMetrics->full_nonblk = 0u;
    outMetrics->green_px = 0u;
    outMetrics->text_px = 0u;
    outMetrics->first_y = -1;
    outMetrics->last_y = -1;
    outMetrics->top600_last_y = -1;

    if (!src || width == 0u || height == 0u || (rowBytes & 3ull) != 0ull) {
        return false;
    }
    if (!tb376fcPrecleanIsSafeRange(srcPhysBase, srcBytes)) {
        return false;
    }
    const uint64_t minRow = static_cast<uint64_t>(width) * 4ull;
    if (rowBytes < minRow || static_cast<uint64_t>(height - 1u) > (UINT64_MAX - minRow) / rowBytes) {
        return false;
    }
    const uint64_t needed = static_cast<uint64_t>(height - 1u) * rowBytes + minRow;
    if (needed > srcBytes) {
        return false;
    }

    bool capActive = (outFrmBuf != nullptr &&
                      rowBufA != nullptr &&
                      rowBufB != nullptr &&
                      outFrmCap >= (kFbCapFrameHdrBytes + 64u));
    uint8_t * const payloadStart = capActive ? (outFrmBuf + kFbCapFrameHdrBytes) : nullptr;
    uint8_t * const outEnd = capActive ? (outFrmBuf + outFrmCap) : nullptr;
    uint8_t *dst = payloadStart;
    uint64_t fnv = 14695981039346656037ULL;

    const uint32_t fbH = (fallbackHeight > 0u && fallbackHeight < height) ? fallbackHeight : height;
    uint8_t *ckptDst = nullptr;
    uint64_t ckptFnv = 0ull;
    bool ckptValid = false;
    uint32_t capHeight = 0u;
    bool capOk = false;

    const volatile uint8_t * const base = static_cast<const volatile uint8_t *>(src);
    uint32_t *curRow = rowBufA;
    uint32_t *prvRow = nullptr;

    tb376fcDispDsbLd();
    for (uint32_t y = 0u; y < height; ++y) {
        const volatile uint8_t * const rowBytePtr = base + (static_cast<uint64_t>(y) * rowBytes);
        const bool aligned64 = (((reinterpret_cast<uintptr_t>(rowBytePtr) & 7u) == 0u) && ((width & 1u) == 0u));

        if (!capActive) {
            if (aligned64) {
                const volatile uint64_t * const row64 = reinterpret_cast<const volatile uint64_t *>(rowBytePtr);
                const uint32_t pairs = width >> 1u;
                for (uint32_t i = 0u; i < pairs; ++i) {
                    const uint64_t pair = row64[i];
                    if ((pair & UINT64_C(0x00ffffff00ffffff)) == 0ull) {
                        continue;
                    }
                    tb376fcPrecleanAccumPixel(static_cast<uint32_t>(pair & 0xffffffffull), y, outMetrics);
                    tb376fcPrecleanAccumPixel(static_cast<uint32_t>(pair >> 32u), y, outMetrics);
                }
            } else {
                const volatile uint32_t * const row32 = reinterpret_cast<const volatile uint32_t *>(rowBytePtr);
                for (uint32_t x = 0u; x < width; ++x) {
                    tb376fcPrecleanAccumPixel(row32[x], y, outMetrics);
                }
            }
            continue;
        }

        if (aligned64) {
            const volatile uint64_t * const row64 = reinterpret_cast<const volatile uint64_t *>(rowBytePtr);
            const uint32_t pairs = width >> 1u;
            for (uint32_t i = 0u; i < pairs; ++i) {
                const uint64_t pair = row64[i];
                const uint32_t p0 = static_cast<uint32_t>(pair & 0xffffffffull);
                const uint32_t p1 = static_cast<uint32_t>(pair >> 32u);
                curRow[i * 2u] = p0;
                curRow[i * 2u + 1u] = p1;
                if ((pair & UINT64_C(0x00ffffff00ffffff)) != 0ull) {
                    tb376fcPrecleanAccumPixel(p0, y, outMetrics);
                    tb376fcPrecleanAccumPixel(p1, y, outMetrics);
                }
            }
        } else {
            const volatile uint32_t * const row32 = reinterpret_cast<const volatile uint32_t *>(rowBytePtr);
            for (uint32_t x = 0u; x < width; ++x) {
                const uint32_t px = row32[x];
                curRow[x] = px;
                tb376fcPrecleanAccumPixel(px, y, outMetrics);
            }
        }

        if (!tb376fcPrecleanEncodeRow(curRow, prvRow, width, &dst, outEnd, &fnv)) {
            if (ckptValid) {
                dst = ckptDst;
                fnv = ckptFnv;
                capHeight = fbH;
                capOk = true;
            }
            capActive = false;
        } else if (y + 1u == fbH) {
            ckptDst = dst;
            ckptFnv = fnv;
            ckptValid = true;
        }

        uint32_t *nextCur = (curRow == rowBufA) ? rowBufB : rowBufA;
        prvRow = curRow;
        curRow = nextCur;
    }

    if (capActive) {
        capHeight = height;
        capOk = true;
    }

    if (capOk && capHeight > 0u) {
        const uint32_t compBytes = static_cast<uint32_t>(dst - payloadStart);
        while (((dst - outFrmBuf) & 3) != 0) {
            if (dst >= outEnd) {
                capOk = false;
                break;
            }
            *dst++ = 0u;
        }
        if (capOk) {
            outFrmBuf[0] = 'F';
            outFrmBuf[1] = 'R';
            outFrmBuf[2] = 'M';
            outFrmBuf[3] = '1';
            fbcapWriteLe32(outFrmBuf + 4u, tag);
            fbcapWriteLe32(outFrmBuf + 8u, width);
            fbcapWriteLe32(outFrmBuf + 12u, capHeight);
            fbcapWriteLe32(outFrmBuf + 16u, width * 4u);
            fbcapWriteLe32(outFrmBuf + 20u, TB376FC_PRECLEAN_SURF_FMT_BGRA);
            fbcapWriteLe32(outFrmBuf + 24u, 0u);
            fbcapWriteLe32(outFrmBuf + 28u, 0xFFFFFFFFu);
            fbcapWriteLe32(outFrmBuf + 32u, compBytes);
            fbcapWriteLe32(outFrmBuf + 36u, static_cast<uint32_t>(fnv & 0xFFFFFFFFULL));
            fbcapWriteLe32(outFrmBuf + 40u, static_cast<uint32_t>(fnv >> 32u));
            fbcapWriteLe32(outFrmBuf + 44u, 0u);
            if (outFrmBytes) *outFrmBytes = static_cast<uint32_t>(dst - outFrmBuf);
            if (outCapHeight) *outCapHeight = capHeight;
            if (outFnv64) *outFnv64 = fnv;
        }
    }

    outMetrics->valid = 1u;
    return true;
}

#endif  // TB376FC_PRECLEAN_PROBE_H
