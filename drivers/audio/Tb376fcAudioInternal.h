/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Internal helpers shared across Speaker Audio translation units.
 * Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva.
 */
#ifndef TB376FC_AUDIO_INTERNAL_H
#define TB376FC_AUDIO_INTERNAL_H

#include "Tb376fcAudio.h"

namespace tb376fc_audio_detail {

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

static inline void copyStrBounded(char *dst, size_t cap, const volatile uint8_t *src, size_t maxSrc) {
    if (!dst || cap == 0u) {
        return;
    }
    const size_t lim = (maxSrc < (cap - 1u)) ? maxSrc : (cap - 1u);
    size_t i = 0u;
    for (; i < lim; ++i) {
        const uint8_t c = src[i];
        if (c == 0u) {
            break;
        }
        dst[i] = static_cast<char>(c);
    }
    dst[i] = '\0';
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

static inline int mapIpc2Rc(int rc) {
    switch (rc) {
        case TB376FC_IPC2_OK:               return TB376FC_AUDIO_OK;
        case TB376FC_IPC2_ERR_ARG:          return TB376FC_AUDIO_ERR_ARG;
        case TB376FC_IPC2_ERR_MMIO:         return TB376FC_AUDIO_ERR_MMIO;
        case TB376FC_IPC2_ERR_READONLY:     return TB376FC_AUDIO_ERR_READONLY;
        case TB376FC_IPC2_ERR_FORBIDDEN_PA: return TB376FC_AUDIO_ERR_FORBIDDEN_PA;
        case TB376FC_IPC2_ERR_BOUNDS:       return TB376FC_AUDIO_ERR_BOUNDS;
        case TB376FC_IPC2_ERR_NOT_FOUND:    return TB376FC_AUDIO_ERR_NOT_FOUND;
        case TB376FC_IPC2_ERR_TIMEOUT:      return TB376FC_AUDIO_ERR_TIMEOUT;
        case TB376FC_IPC2_ERR_NO_SPACE:     return TB376FC_AUDIO_ERR_NO_SPACE;
        case TB376FC_IPC2_ERR_SMC:          return TB376FC_AUDIO_ERR_PAS;
        case TB376FC_IPC2_ERR_SMMU_FAULT:
        case TB376FC_IPC2_ERR_SMMU_LOCKED:
        case TB376FC_IPC2_ERR_SMMU_PERM:    return TB376FC_AUDIO_ERR_SMMU;
        case TB376FC_IPC2_ERR_DISABLED:     return TB376FC_AUDIO_ERR_DISABLED;
        default:                            return TB376FC_AUDIO_ERR_GLINK;
    }
}

static const Tb376fcAudioAwChannelSpec kAwSpecs[TB376FC_AUDIO_AW_CHANNELS] = {
    { 0u, TB376FC_AUDIO_AW_CH0_ADDR, TB376FC_AUDIO_GPIO_AW_RST_CH0, 0x25e8u, 0x3000u, 0x45d0u, "left-up" },
    { 1u, TB376FC_AUDIO_AW_CH1_ADDR, TB376FC_AUDIO_GPIO_AW_RST_CH1, 0x25e8u, 0x3111u, 0x45d0u, "left-down" },
    { 2u, TB376FC_AUDIO_AW_CH2_ADDR, TB376FC_AUDIO_GPIO_AW_RST_CH2, 0x29e8u, 0x3222u, 0x45d8u, "right-up" },
    { 3u, TB376FC_AUDIO_AW_CH3_ADDR, TB376FC_AUDIO_GPIO_AW_RST_CH3, 0x29e8u, 0x3333u, 0x45d8u, "right-down" },
};

/* Private-partition-only SMEM item lookup:
 * 1) NEVER falls back to HOST_GLOBAL or legacy <512 TOC.
 * 2) Includes exact smem.ko cached walk `- padHdr` (`hdrPos = dataOff - padHdr - stride`). */
static inline int audioSmemGetPrivateItem(
    void *smem_virt,
    size_t smem_bytes,
    uint16_t remote_host,
    uint16_t item_id,
    Tb376fcIpc2SmemSlice *out_slice) {
    if (!smem_virt || !out_slice || smem_bytes < 16384u) return TB376FC_IPC2_ERR_ARG;
    zeroMem(out_slice, sizeof(*out_slice));

    Tb376fcIpc2SmemPart part;
    zeroMem(&part, sizeof(part));
    const int prc = tb376fc_ipc2_smem_find_partition(
        smem_virt, smem_bytes, TB376FC_IPC2_SMEM_HOST_APPS, remote_host, &part);
    if (prc != TB376FC_IPC2_OK || !part.valid) return TB376FC_IPC2_ERR_NOT_FOUND;

    uint8_t *base = static_cast<uint8_t *>(smem_virt);
    const uint64_t partBase = part.offset;
    const uint64_t partSize = part.size;
    if (partBase > smem_bytes || partSize > smem_bytes - partBase || partSize < 32ull) {
        return TB376FC_IPC2_ERR_BOUNDS;
    }

    /* 1. Scan uncached items forward from +32 up to live offset_free_uncached */
    uint64_t cur = 32ull;
    const uint64_t limit = part.offset_free_uncached;
    while (cur + 16ull <= limit && limit <= partSize) {
        const volatile uint8_t *hdr = base + partBase + cur;
        if (rdLe16(hdr + 0u) != TB376FC_IPC2_SMEM_ITEM_CANARY) return TB376FC_IPC2_ERR_FORMAT;
        const uint16_t id = rdLe16(hdr + 2u);
        const uint32_t sz = rdLe32(hdr + 4u);
        const uint16_t padData = rdLe16(hdr + 8u);
        const uint16_t padHdr = rdLe16(hdr + 10u);
        const uint64_t dataOff = cur + 16ull + static_cast<uint64_t>(padHdr);
        if (dataOff > limit || sz > limit - dataOff || padData > sz) return TB376FC_IPC2_ERR_BOUNDS;
        if (id == item_id) {
            out_slice->offset_in_smem = static_cast<uint32_t>(partBase + dataOff);
            out_slice->virt = base + out_slice->offset_in_smem;
            out_slice->size = sz - static_cast<uint32_t>(padData);
            out_slice->cached = false;
            out_slice->from_private_part = true;
            return TB376FC_IPC2_OK;
        }
        cur = dataOff + static_cast<uint64_t>(sz);
    }

    /* 2. Scan cached items backward from partSize - stride down to live offset_free_cached */
    const uint64_t cl = (part.cacheline >= 16u && (part.cacheline & (part.cacheline - 1u)) == 0u)
        ? static_cast<uint64_t>(part.cacheline) : 32ull;
    const uint64_t stride = (16ull + cl - 1ull) & ~(cl - 1ull);
    const uint64_t floor = part.offset_free_cached;
    if (floor <= partSize && partSize >= floor + stride) {
        uint64_t hdrPos = partSize - stride;
        while (hdrPos >= floor) {
            const volatile uint8_t *hdr = base + partBase + hdrPos;
            if (rdLe16(hdr + 0u) != TB376FC_IPC2_SMEM_ITEM_CANARY) return TB376FC_IPC2_ERR_FORMAT;
            const uint16_t id = rdLe16(hdr + 2u);
            const uint32_t sz = rdLe32(hdr + 4u);
            const uint16_t padData = rdLe16(hdr + 8u);
            const uint16_t padHdr = rdLe16(hdr + 10u);
            if (sz > hdrPos || (hdrPos - sz) < floor || padData > sz) return TB376FC_IPC2_ERR_BOUNDS;
            const uint64_t dataOff = hdrPos - sz;
            if (id == item_id) {
                out_slice->offset_in_smem = static_cast<uint32_t>(partBase + dataOff);
                out_slice->virt = base + out_slice->offset_in_smem;
                out_slice->size = sz - static_cast<uint32_t>(padData);
                out_slice->cached = true;
                out_slice->from_private_part = true;
                return TB376FC_IPC2_OK;
            }
            const uint64_t stepBack = static_cast<uint64_t>(padHdr) + stride;
            if (dataOff < floor + stepBack) break;
            hdrPos = dataOff - stepBack;
        }
    }
    return TB376FC_IPC2_ERR_NOT_FOUND;
}

static inline void audioBindPrivateGlinkRxFifo(Tb376fcIpc2GlinkTransport *xprt) {
    if (!xprt || !xprt->smem_virt || !xprt->smem_desc) return;
    Tb376fcIpc2SmemSlice rxSlice;
    if (audioSmemGetPrivateItem(
            xprt->smem_virt, xprt->smem_bytes, xprt->remote_host,
            TB376FC_IPC2_SMEM_ITEM_GLINK_FIFO_1, &rxSlice) == TB376FC_IPC2_OK &&
        rxSlice.size >= 64u) {
        uint8_t *privBuf = static_cast<uint8_t *>(rxSlice.virt);
        if (xprt->rx_fifo.buf != privBuf) {
            const uint32_t alignedRx = rxSlice.size & ~(TB376FC_IPC2_GLINK_ALIGN - 1u);
            (void)tb376fc_ipc2_glink_fifo_init(
                &xprt->rx_fifo, privBuf, alignedRx,
                &xprt->smem_desc->rx_tail, &xprt->smem_desc->rx_head);
        }
    }
}

static inline void audioHandleGlinkRxIntentReq(
    Tb376fcIpc2GlinkTransport *xprt,
    const Tb376fcIpc2GlinkEvent *ev) {
#if defined(TB376FC_AUDIO_HOST_TEST) && TB376FC_AUDIO_HOST_TEST
    /* On XNU, Tb376fcQcomIpcSmmu already auto-posts & ACKs with ch->lcid. */
    if (!xprt || !ev || ev->cmd != TB376FC_IPC2_GLINK_CMD_RX_INTENT_REQ) return;
    for (uint32_t i = 0u; i < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++i) {
        Tb376fcIpc2GlinkChannel *ch = &xprt->channels[i];
        if (!ch->allocated) continue;
        if (ch->rcid == ev->cid || ch->lcid == ev->cid) {
            const uint32_t reqSz = (ev->param2 > 1024u) ? ev->param2 : 1024u;
            uint32_t iid = 0u;
            const bool granted =
                (tb376fc_ipc2_glink_post_rx_intent(xprt, ch->lcid, reqSz, &iid) == TB376FC_IPC2_OK);
            if (ch->lcid != 0u) {
                uint8_t ack[8];
                wrLe16(ack + 0u, TB376FC_IPC2_GLINK_CMD_RX_INTENT_REQ_ACK);
                wrLe16(ack + 2u, ch->lcid); /* Verified in qcom_glink.ko:0x22f0: wire carries lcid */
                wrLe32(ack + 4u, granted ? 1u : 0u);
                if (tb376fc_ipc2_glink_fifo_push(&xprt->tx_fifo, ack, 8u) == TB376FC_IPC2_OK &&
                    xprt->ipcc_ops) {
                    (void)tb376fc_ipc2_ipcc_trigger_tx(
                        xprt->ipcc_ops, xprt->ipcc_client, xprt->ipcc_signal);
                }
            }
            break;
        }
    }
#else
    (void)xprt;
    (void)ev;
#endif
}

}  // namespace tb376fc_audio_detail

extern "C" bool tb376fc_audio_zero_ts_advance_pll_obs(
    volatile Tb376fcAudioIoAudio2EngineStatus *st,
    uint64_t hw_played_frames,
    uint64_t now_host_time,
    uint64_t io_buf_frames,
    uint64_t seed,
    uint64_t *io_anchor_host_time,
    uint64_t *io_last_host_time,
    uint64_t *io_last_wrap_index,
    uint64_t *io_pending_obs_time,
    uint64_t ticks_per_frame);

#endif /* TB376FC_AUDIO_INTERNAL_H */
