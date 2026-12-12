/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Internal helpers shared across Microphone TX translation units.
 * Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, 0 WC-unsafe builtins.
 */
#ifndef TB376FC_MIC_INTERNAL_H
#define TB376FC_MIC_INTERNAL_H

#include "Tb376fcMicTx.h"

namespace tb376fc_mic_detail {

static inline void zeroMem(void *dst, size_t n) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0u; i < n; ++i) {
        p[i] = 0u;
    }
}

static inline void copyMem(void *dst, const void *src, size_t n) {
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const volatile uint8_t *s = static_cast<const volatile uint8_t *>(src);
    for (size_t i = 0u; i < n; ++i) {
        d[i] = s[i];
    }
}

static inline uint16_t rdLe16(const volatile uint8_t *p) {
    const uint16_t b0 = p[0];
    const uint16_t b1 = p[1];
    return static_cast<uint16_t>(b0 | static_cast<uint16_t>(b1 << 8));
}

static inline uint32_t rdLe32(const volatile uint8_t *p) {
    const uint32_t b0 = p[0];
    const uint32_t b1 = p[1];
    const uint32_t b2 = p[2];
    const uint32_t b3 = p[3];
    return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
}

static inline uint64_t rdLe64(const volatile uint8_t *p) {
    const uint64_t lo = static_cast<uint64_t>(rdLe32(p));
    const uint64_t hi = static_cast<uint64_t>(rdLe32(p + 4u));
    return lo | (hi << 32);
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

static inline uint32_t align8U32(uint32_t n) {
    return (n + 7u) & ~7u;
}

static inline uint32_t fmtFrameBytes(Tb376fcMicPcmFormat fmt) {
    switch (fmt) {
        case TB376FC_MIC_FMT_S32_LE_4CH: return 16u;
        case TB376FC_MIC_FMT_S16_LE_4CH: return 8u;
        case TB376FC_MIC_FMT_S32_LE_2CH: return 8u;
        case TB376FC_MIC_FMT_S16_LE_2CH: return 4u;
        case TB376FC_MIC_FMT_S32_LE_1CH: return 4u;
        case TB376FC_MIC_FMT_S16_LE_1CH: return 2u;
        default: return 0u;
    }
}

static inline uint32_t fmtChannels(Tb376fcMicPcmFormat fmt) {
    switch (fmt) {
        case TB376FC_MIC_FMT_S32_LE_4CH:
        case TB376FC_MIC_FMT_S16_LE_4CH: return 4u;
        case TB376FC_MIC_FMT_S32_LE_2CH:
        case TB376FC_MIC_FMT_S16_LE_2CH: return 2u;
        case TB376FC_MIC_FMT_S32_LE_1CH:
        case TB376FC_MIC_FMT_S16_LE_1CH: return 1u;
        default: return 0u;
    }
}

static inline uint32_t fmtBitsPerSample(Tb376fcMicPcmFormat fmt) {
    switch (fmt) {
        case TB376FC_MIC_FMT_S32_LE_4CH:
        case TB376FC_MIC_FMT_S32_LE_2CH:
        case TB376FC_MIC_FMT_S32_LE_1CH: return 32u;
        case TB376FC_MIC_FMT_S16_LE_4CH:
        case TB376FC_MIC_FMT_S16_LE_2CH:
        case TB376FC_MIC_FMT_S16_LE_1CH: return 16u;
        default: return 0u;
    }
}

}  // namespace tb376fc_mic_detail

/* Internal runtime bridge hooks (Device <-> Runtime) */
extern "C" {
void tb376fc_mic_runtime_attach_ring(
    Tb376fcMicPcmRing *ring,
    Tb376fcMicPcmFormat stream_fmt);
void tb376fc_mic_runtime_reconfig_ring(
    Tb376fcMicPcmRing *ring,
    uint32_t new_frame_bytes,
    Tb376fcMicPcmFormat stream_fmt,
    size_t backing_bytes);
void tb376fc_mic_runtime_attach_status(
    volatile Tb376fcMicIoAudio2EngineStatus *status_buf,
    uint64_t *io_nonzero_frames);
void tb376fc_mic_runtime_set_anchor(uint64_t seed, uint64_t anchor_host_time);
int tb376fc_mic_runtime_notify_engine(
    bool running,
    uint32_t gain_pct,
    bool muted,
    Tb376fcMicPcmFormat stream_fmt);
}

#endif /* TB376FC_MIC_INTERNAL_H */
