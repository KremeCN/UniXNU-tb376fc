// SPDX-License-Identifier: BSD-2-Clause-Patent
// Hexagon-Verified GPR v0 & AudioReach SPF TX Capture Graph
// (CODEC_DMA_SOURCE 0x07001024 -> PCM_CONVERTER 0x07001003 -> RD_SH_MEM_EP 0x07001001).
// Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, 0 WC-unsafe builtins.
#include "Tb376fcMicTxInternal.h"

namespace {

using namespace tb376fc_mic_detail;

static bool appendTlvWords(
    uint8_t *buf,
    uint32_t *io_off,
    uint32_t cap,
    uint32_t miid,
    uint32_t param_id,
    const uint32_t *words,
    uint32_t param_bytes) {
    if (!buf || !io_off || (!words && param_bytes > 0u)) return false;
    const uint32_t padded = align8U32(param_bytes);
    const uint32_t need = 16u + padded;
    if (*io_off > cap || need > cap - *io_off) return false;
    uint8_t *dst = buf + *io_off;
    zeroMem(dst, need);
    wrLe32(dst + 0u, miid);
    wrLe32(dst + 4u, param_id);
    wrLe32(dst + 8u, param_bytes);
    wrLe32(dst + 12u, 0u);
    const uint32_t nWords = param_bytes / 4u;
    for (uint32_t i = 0u; i < nWords; ++i) {
        wrLe32(dst + 16u + i * 4u, words[i]);
    }
    *io_off += need;
    return true;
}

static int encodeInbandApmCmd(
    uint32_t dst_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t opcode,
    const uint8_t *tlv_body,
    uint32_t tlv_bytes,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    if (!tlv_body && tlv_bytes > 0u) return TB376FC_MIC_ERR_ARG;
    const uint32_t plBytes = 16u + tlv_bytes;
    if (plBytes > TB376FC_MIC_GPR_MAX_PAYLOAD) return TB376FC_MIC_ERR_NO_SPACE;

    uint8_t pl[TB376FC_MIC_GPR_MAX_PAYLOAD];
    zeroMem(pl, plBytes);
    wrLe32(pl + 12u, tlv_bytes);
    if (tlv_bytes > 0u) copyMem(pl + 16u, tlv_body, tlv_bytes);

    Tb376fcMicGprHdr h;
    zeroMem(&h, sizeof(h));
    h.hdr_words = TB376FC_MIC_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_MIC_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_MIC_GPR_DOMAIN_APPS;
    h.dst_port = dst_port;
    h.src_port = src_port;
    h.token = token;
    h.opcode = opcode;
    return tb376fc_mic_gpr_encode(&h, pl, plBytes, out_buf, out_cap, out_len);
}

static void gprDelayUs(const Tb376fcMicSpfSession *sess, uint32_t us) {
    if (sess && sess->ops.udelay && us > 0u) sess->ops.udelay(sess->ops.ctx, us);
}

static int sendAndWaitRsp(
    Tb376fcMicSpfSession *sess,
    const uint8_t *txPkt,
    uint32_t txLen,
    uint32_t expectCmdOpcode,
    uint32_t expectDirectRspOpcode,
    uint32_t pollIters,
    uint32_t pollDelayUs,
    uint8_t *optRxBuf,
    uint32_t optRxCap,
    uint32_t *optRxLen) {
    if (!sess || !sess->ops.send || !sess->ops.recv || !txPkt || txLen == 0u) {
        return TB376FC_MIC_ERR_ARG;
    }
    if (sess->ops.is_ready && !sess->ops.is_ready(sess->ops.ctx)) {
        return TB376FC_MIC_ERR_NOT_READY;
    }
    const int sRc = sess->ops.send(sess->ops.ctx, txPkt, txLen);
    if (sRc != TB376FC_MIC_OK) return sRc;
    sess->tx_pkts += 1u;

    uint8_t rx[TB376FC_MIC_GPR_MAX_PACKET];
    const uint32_t iters = (pollIters == 0u) ? 1u : pollIters;
    for (uint32_t i = 0u; i < iters; ++i) {
        uint32_t gotLen = 0u;
        const int rRc = sess->ops.recv(sess->ops.ctx, rx, sizeof(rx), &gotLen);
        if (rRc == TB376FC_MIC_OK && gotLen >= TB376FC_MIC_GPR_HDR_BYTES) {
            sess->rx_pkts += 1u;
            Tb376fcMicGprHdr h;
            zeroMem(&h, sizeof(h));
            const uint8_t *pl = nullptr;
            uint32_t plen = 0u;
            if (tb376fc_mic_gpr_decode(rx, gotLen, &h, &pl, &plen) != TB376FC_MIC_OK) {
                continue;
            }
            sess->last_rx_opcode = h.opcode;
            if (expectDirectRspOpcode != 0u && h.opcode == expectDirectRspOpcode) {
                if (optRxBuf && optRxCap >= gotLen) {
                    copyMem(optRxBuf, rx, gotLen);
                    if (optRxLen) *optRxLen = gotLen;
                }
                if (h.opcode == TB376FC_MIC_PRM_RSP_REQUEST_HW_RSC ||
                    h.opcode == TB376FC_MIC_PRM_RSP_RELEASE_HW_RSC) {
                    /* Silicon + Linux q6prm.c prm_callback: param_id at +0, status at +4 (0 = OK) */
                    if (plen < 4u) {
                        return TB376FC_MIC_ERR_GPR;
                    }
                    const uint32_t prmSt = (plen >= 8u) ? rdLe32(pl + 4u) : rdLe32(pl + 0u);
                    sess->last_rx_status = prmSt;
                    return (prmSt == 0u) ? TB376FC_MIC_OK : TB376FC_MIC_ERR_SPF_STATE;
                }
                return TB376FC_MIC_OK;
            }
            uint32_t cmdOp = 0u, st = 0u;
            if (tb376fc_mic_spf_parse_basic_rsp(rx, gotLen, &cmdOp, &st) == TB376FC_MIC_OK) {
                sess->last_rx_status = st;
                if (cmdOp == expectCmdOpcode) {
                    return (st == 0u) ? TB376FC_MIC_OK : TB376FC_MIC_ERR_SPF_STATE;
                }
            }
        }
        gprDelayUs(sess, pollDelayUs);
    }
    return TB376FC_MIC_ERR_TIMEOUT;
}

}  // namespace

extern "C" int tb376fc_mic_gpr_encode(
    const Tb376fcMicGprHdr *hdr,
    const void *payload,
    uint32_t payload_len,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_total) {
    if (!hdr || !out_buf || !out_total) return TB376FC_MIC_ERR_ARG;
    if (payload_len > TB376FC_MIC_GPR_MAX_PAYLOAD || (payload_len > 0u && !payload)) {
        return TB376FC_MIC_ERR_ARG;
    }
    const uint32_t total = TB376FC_MIC_GPR_HDR_BYTES + payload_len;
    if (total > out_cap || total > 0x00ffffffu) return TB376FC_MIC_ERR_NO_SPACE;

    const uint32_t words = (hdr->hdr_words != 0u) ? (hdr->hdr_words & 0x0fu) : TB376FC_MIC_GPR_HDR_WORDS;
    const uint32_t w0 = static_cast<uint32_t>(hdr->version & 0x0fu) | (words << 4) | (total << 8);
    wrLe32(out_buf + 0u, w0);
    out_buf[4] = hdr->dst_domain;
    out_buf[5] = hdr->src_domain;
    out_buf[6] = 0u;
    out_buf[7] = 0u;
    /* Silicon-verified spf_core_dlkm.ko layout: +0x08=src_port, +0x0c=dst_port */
    wrLe32(out_buf + 8u, hdr->src_port);
    wrLe32(out_buf + 12u, hdr->dst_port);
    wrLe32(out_buf + 16u, hdr->token);
    wrLe32(out_buf + 20u, hdr->opcode);
    if (payload_len > 0u) copyMem(out_buf + TB376FC_MIC_GPR_HDR_BYTES, payload, payload_len);
    *out_total = total;
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_gpr_decode(
    const void *pkt,
    size_t pkt_len,
    Tb376fcMicGprHdr *out_hdr,
    const uint8_t **out_payload,
    uint32_t *out_payload_len) {
    if (!pkt || !out_hdr || !out_payload || !out_payload_len) return TB376FC_MIC_ERR_ARG;
    if (pkt_len < TB376FC_MIC_GPR_HDR_BYTES) return TB376FC_MIC_ERR_GPR;

    const uint8_t *raw = static_cast<const uint8_t *>(pkt);
    const uint32_t w0 = rdLe32(raw + 0u);
    const uint8_t ver = static_cast<uint8_t>(w0 & 0x0fu);
    const uint8_t words = static_cast<uint8_t>((w0 >> 4) & 0x0fu);
    const uint32_t sz = (w0 >> 8) & 0x00ffffffu;
    const uint32_t hdrBytes = static_cast<uint32_t>(words) * 4u;
    if (ver != 0u || words < TB376FC_MIC_GPR_HDR_WORDS || sz < hdrBytes || sz > pkt_len) {
        return TB376FC_MIC_ERR_GPR;
    }
    out_hdr->version = ver;
    out_hdr->hdr_words = words;
    out_hdr->pkt_bytes = sz;
    out_hdr->dst_domain = raw[4];
    out_hdr->src_domain = raw[5];
    out_hdr->src_port = rdLe32(raw + 8u);
    out_hdr->dst_port = rdLe32(raw + 12u);
    out_hdr->token = rdLe32(raw + 16u);
    out_hdr->opcode = rdLe32(raw + 20u);
    *out_payload = raw + hdrBytes;
    *out_payload_len = sz - hdrBytes;
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_spf_build_get_state(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    Tb376fcMicGprHdr h;
    zeroMem(&h, sizeof(h));
    h.hdr_words = TB376FC_MIC_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_MIC_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_MIC_GPR_DOMAIN_APPS;
    h.dst_port = apm_port;
    h.src_port = src_port;
    h.token = token;
    h.opcode = TB376FC_MIC_APM_CMD_GET_SPF_STATE;
    return tb376fc_mic_gpr_encode(&h, nullptr, 0u, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_mic_spf_parse_state_rsp(
    const void *pkt,
    size_t pkt_len,
    uint32_t *out_state) {
    if (!out_state) return TB376FC_MIC_ERR_ARG;
    Tb376fcMicGprHdr h;
    zeroMem(&h, sizeof(h));
    const uint8_t *pl = nullptr;
    uint32_t plen = 0u;
    const int rc = tb376fc_mic_gpr_decode(pkt, pkt_len, &h, &pl, &plen);
    if (rc != TB376FC_MIC_OK) return rc;
    if (h.opcode != TB376FC_MIC_APM_RSP_GET_SPF_STATE || plen < 4u) return TB376FC_MIC_ERR_GPR;
    *out_state = rdLe32(pl);
    return TB376FC_MIC_OK;
}

static int buildPrmHwCoreReq(
    uint32_t prm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t hw_core_id,
    bool enable,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    uint8_t tlv[32];
    uint32_t off = 0u;
    if (!appendTlvWords(tlv, &off, sizeof(tlv), prm_port,
                        TB376FC_MIC_PRM_PARAM_RSC_HW_CORE, &hw_core_id, 4u)) {
        return TB376FC_MIC_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(
        prm_port, src_port, token,
        enable ? TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC : TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC,
        tlv, off, out_buf, out_cap, out_len);
}

static int buildPrmHwCoreV2Req(
    uint32_t prm_port,
    uint32_t src_port,
    uint32_t token,
    bool enable,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    /* Silicon-verified PRM LPASS HW vote (0x08001a6e, len=4, val=1) */
    uint8_t tlv[32];
    uint32_t off = 0u;
    const uint32_t val = 1u;
    if (!appendTlvWords(tlv, &off, sizeof(tlv), prm_port,
                        TB376FC_MIC_PRM_PARAM_RSC_HW_CORE_V2, &val, 4u)) {
        return TB376FC_MIC_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(
        prm_port, src_port, token,
        enable ? TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC : TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC,
        tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_mic_spf_build_prm_lpass_core(
    uint32_t prm_port,
    uint32_t src_port,
    uint32_t token,
    bool enable,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    uint8_t tlv[32];
    uint32_t off = 0u;
    const uint32_t clientId = 1u;
    if (!appendTlvWords(tlv, &off, sizeof(tlv), prm_port,
                        TB376FC_MIC_PRM_PARAM_RSC_LPASS_CORE, &clientId, 4u)) {
        return TB376FC_MIC_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(
        prm_port, src_port, token,
        enable ? TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC : TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC,
        tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_mic_spf_build_prm_clk_req(
    uint32_t prm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t clk_id,
    uint32_t freq_hz,
    bool enable,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    uint8_t tlv[64];
    uint32_t off = 0u;
    if (enable) {
        const uint32_t reqWords[5] = {
            1u, clk_id, freq_hz, TB376FC_MIC_CLK_ATTR_COUPLE_NO, 0u
        };
        if (!appendTlvWords(tlv, &off, sizeof(tlv), prm_port,
                            TB376FC_MIC_PRM_PARAM_RSC_AUDIO_HW_CLK, reqWords, 20u)) {
            return TB376FC_MIC_ERR_NO_SPACE;
        }
    } else {
        const uint32_t relWords[2] = { 1u, clk_id };
        if (!appendTlvWords(tlv, &off, sizeof(tlv), prm_port,
                            TB376FC_MIC_PRM_PARAM_RSC_AUDIO_HW_CLK, relWords, 8u)) {
            return TB376FC_MIC_ERR_NO_SPACE;
        }
    }
    return encodeInbandApmCmd(
        prm_port, src_port, token,
        enable ? TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC : TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC,
        tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_mic_spf_build_shmem_map(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint64_t iova32,
    uint32_t shm_addr_msw,
    uint32_t size_bytes,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    if (size_bytes == 0u || (iova32 & TB376FC_MIC_SMMU_PAGE_MASK) != 0ull ||
        iova32 >= TB376FC_MIC_SMMU_IOVA_32BIT_LIMIT ||
        size_bytes > TB376FC_MIC_SMMU_IOVA_32BIT_LIMIT - iova32) {
        return TB376FC_MIC_ERR_BOUNDS;
    }
    if (tb376fc_mic_is_forbidden_pa(iova32, size_bytes)) {
        return TB376FC_MIC_ERR_FORBIDDEN_PA;
    }
    uint8_t pl[20];
    zeroMem(pl, sizeof(pl));
    wrLe16(pl + 0u, 3u); /* APM_MEMORY_MAP_SHMEM8_4K_POOL */
    wrLe16(pl + 2u, 1u); /* num_regions = 1 */
    wrLe32(pl + 4u, TB376FC_MIC_SHMEM_PROP_OFFSET_MODE);
    wrLe32(pl + 8u, static_cast<uint32_t>(iova32 & 0xffffffffull));
    wrLe32(pl + 12u, shm_addr_msw);
    wrLe32(pl + 16u, size_bytes);

    Tb376fcMicGprHdr h;
    zeroMem(&h, sizeof(h));
    h.hdr_words = TB376FC_MIC_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_MIC_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_MIC_GPR_DOMAIN_APPS;
    h.dst_port = apm_port;
    h.src_port = src_port;
    h.token = token;
    h.opcode = TB376FC_MIC_APM_CMD_SHMEM_MAP_REGIONS;
    return tb376fc_mic_gpr_encode(&h, pl, sizeof(pl), out_buf, out_cap, out_len);
}

extern "C" int tb376fc_mic_spf_parse_shmem_map_rsp(
    const void *pkt,
    size_t pkt_len,
    uint32_t *out_handle) {
    if (!out_handle) return TB376FC_MIC_ERR_ARG;
    Tb376fcMicGprHdr h;
    zeroMem(&h, sizeof(h));
    const uint8_t *pl = nullptr;
    uint32_t plen = 0u;
    const int rc = tb376fc_mic_gpr_decode(pkt, pkt_len, &h, &pl, &plen);
    if (rc != TB376FC_MIC_OK) return rc;
    if (h.opcode != TB376FC_MIC_APM_RSP_SHMEM_MAP_REGIONS || plen < 4u) {
        return TB376FC_MIC_ERR_GPR;
    }
    const uint32_t hnd = rdLe32(pl);
    if (hnd == 0u) return TB376FC_MIC_ERR_SPF_STATE;
    *out_handle = hnd;
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_spf_build_shmem_unmap(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t mem_map_handle,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    if (mem_map_handle == 0u) return TB376FC_MIC_ERR_ARG;
    uint8_t pl[4];
    wrLe32(pl, mem_map_handle);
    Tb376fcMicGprHdr h;
    zeroMem(&h, sizeof(h));
    h.hdr_words = TB376FC_MIC_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_MIC_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_MIC_GPR_DOMAIN_APPS;
    h.dst_port = apm_port;
    h.src_port = src_port;
    h.token = token;
    h.opcode = TB376FC_MIC_APM_CMD_SHMEM_UNMAP_REGIONS;
    return tb376fc_mic_gpr_encode(&h, pl, sizeof(pl), out_buf, out_cap, out_len);
}

extern "C" int tb376fc_mic_spf_build_graph_open_dev(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    uint8_t tlv[320];
    uint32_t off = 0u;
    const uint32_t miid = TB376FC_MIC_GPR_PORT_APM;
    /* Exact factory QRD_tuna1_acdb_cal.acdb TX Device SG (0xb0000003) + CONT (0xe0000003) */
    const uint32_t sgWords[12] = {
        1u, TB376FC_MIC_SG_ID_TX_DEV, 3u,
        TB376FC_MIC_APM_PROP_PERF_MODE,   4u, 2u,          /* LOW_LATENCY */
        TB376FC_MIC_APM_PROP_DIRECTION,   4u, 1u,          /* TX = 1!     */
        TB376FC_MIC_APM_PROP_SCENARIO_ID, 4u, 0xffffffffu  /* DONT_CARE   */
    };
    const uint32_t contWords[25] = {
        1u, TB376FC_MIC_CONT_ID_TX_DEV, 7u,
        TB376FC_MIC_CONT_PROP_CAPABILITY_ID, 8u, 1u, TB376FC_MIC_CONT_CAP_CD,
        TB376FC_MIC_CONT_PROP_GRAPH_POS,     4u, 4u,       /* GLOBAL_DEV */
        TB376FC_MIC_CONT_PROP_STACK_SIZE,    4u, 0x2000u,
        TB376FC_MIC_CONT_PROP_PROC_DOMAIN,   4u, 2u,       /* ADSP       */
        TB376FC_MIC_CONT_PROP_HEAP_ID,       4u, 1u,       /* DEFAULT    */
        TB376FC_MIC_CONT_PROP_FRAME_SIZE,    4u, 0xffffffffu,
        TB376FC_MIC_CONT_PROP_THREAD_PRIO,   4u, 1u
    };
    const uint32_t modWords[6] = {
        1u, TB376FC_MIC_SG_ID_TX_DEV, TB376FC_MIC_CONT_ID_TX_DEV, 1u,
        TB376FC_MIC_MOD_CODEC_DMA_SOURCE, TB376FC_MIC_IID_CODEC_DMA_SRC
    };
    const uint32_t propWords[7] = {
        1u, TB376FC_MIC_IID_CODEC_DMA_SRC, 1u, TB376FC_MIC_MOD_PROP_PORT_INFO, 8u, 0u, 1u
    };
    if (!appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_MIC_APM_PARAM_SUB_GRAPH_LIST, sgWords, sizeof(sgWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_MIC_APM_PARAM_CONTAINER_LIST, contWords, sizeof(contWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_MIC_APM_PARAM_MODULE_LIST, modWords, sizeof(modWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_MIC_APM_PARAM_MODULE_PROP, propWords, sizeof(propWords))) {
        return TB376FC_MIC_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(apm_port, src_port, token, TB376FC_MIC_APM_CMD_GRAPH_OPEN,
                              tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_mic_spf_build_graph_open_stream(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    uint8_t tlv[400];
    uint32_t off = 0u;
    const uint32_t miid = TB376FC_MIC_GPR_PORT_APM;
    /* Exact factory QRD_tuna1_acdb_cal.acdb TX Stream SG (0xb000000c) + CONT (0xe0000010):
     * CODEC_DMA_SOURCE (0x43ad) -> PCM_CONVERTER (0x402c) -> RD_SH_MEM_EP (0x4029) */
    const uint32_t sgWords[12] = {
        1u, TB376FC_MIC_SG_ID_TX_STREAM, 3u,
        TB376FC_MIC_APM_PROP_PERF_MODE,   4u, 2u, /* LOW_LATENCY  */
        TB376FC_MIC_APM_PROP_DIRECTION,   4u, 1u, /* TX = 1       */
        TB376FC_MIC_APM_PROP_SCENARIO_ID, 4u, 2u  /* AUDIO_RECORD */
    };
    const uint32_t contWords[25] = {
        1u, TB376FC_MIC_CONT_ID_TX_STREAM, 7u,
        TB376FC_MIC_CONT_PROP_CAPABILITY_ID, 8u, 1u, TB376FC_MIC_CONT_CAP_CD,
        TB376FC_MIC_CONT_PROP_GRAPH_POS,     4u, 1u, /* STREAM  */
        TB376FC_MIC_CONT_PROP_STACK_SIZE,    4u, 0x2000u, /* Factory ACDB 0xe0000010 */
        TB376FC_MIC_CONT_PROP_PROC_DOMAIN,   4u, 2u, /* ADSP    */
        TB376FC_MIC_CONT_PROP_HEAP_ID,       4u, 1u, /* DEFAULT */
        TB376FC_MIC_CONT_PROP_FRAME_SIZE,    4u, 0xffffffffu,
        TB376FC_MIC_CONT_PROP_THREAD_PRIO,   4u, 1u
    };
    const uint32_t modWords[8] = {
        1u, TB376FC_MIC_SG_ID_TX_STREAM, TB376FC_MIC_CONT_ID_TX_STREAM, 2u,
        TB376FC_MIC_MOD_PCM_CONVERTER, TB376FC_MIC_IID_PCM_CNV,
        TB376FC_MIC_MOD_RD_SH_MEM_EP,  TB376FC_MIC_IID_RD_SH_MEM_EP
    };
    const uint32_t propWords[13] = {
        2u,
        TB376FC_MIC_IID_PCM_CNV,      1u, TB376FC_MIC_MOD_PROP_PORT_INFO, 8u, 1u, 1u,
        TB376FC_MIC_IID_RD_SH_MEM_EP, 1u, TB376FC_MIC_MOD_PROP_PORT_INFO, 8u, 1u, 0u
    };
    const uint32_t connWords[9] = {
        2u,
        TB376FC_MIC_IID_CODEC_DMA_SRC, 1u, TB376FC_MIC_IID_PCM_CNV,      2u,
        TB376FC_MIC_IID_PCM_CNV,       1u, TB376FC_MIC_IID_RD_SH_MEM_EP, 2u
    };
    if (!appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_MIC_APM_PARAM_SUB_GRAPH_LIST, sgWords, sizeof(sgWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_MIC_APM_PARAM_CONTAINER_LIST, contWords, sizeof(contWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_MIC_APM_PARAM_MODULE_LIST, modWords, sizeof(modWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_MIC_APM_PARAM_MODULE_PROP, propWords, sizeof(propWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_MIC_APM_PARAM_MODULE_CONN, connWords, sizeof(connWords))) {
        return TB376FC_MIC_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(apm_port, src_port, token, TB376FC_MIC_APM_CMD_GRAPH_OPEN,
                              tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_mic_spf_build_set_cfg(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    Tb376fcMicRoute route,
    Tb376fcMicPcmFormat out_fmt,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    const uint32_t outCh = fmtChannels(out_fmt);
    const uint32_t outBits = fmtBitsPerSample(out_fmt);
    if (outCh == 0u || outBits == 0u) return TB376FC_MIC_ERR_ARG;

    const bool useVa = (route == TB376FC_MIC_ROUTE_VA_TX0_STEREO ||
                        route == TB376FC_MIC_ROUTE_VA_TX0_MONO);
    const bool stereoRoute = (route == TB376FC_MIC_ROUTE_RXTX_TX3_STEREO ||
                              route == TB376FC_MIC_ROUTE_VA_TX0_STEREO);
    const uint32_t lpaifType = useVa ? TB376FC_MIC_LPAIF_TYPE_VA : TB376FC_MIC_LPAIF_TYPE_RXTX;
    const uint32_t intfIdx = useVa ? TB376FC_MIC_CODEC_DMA_VA_TX0_INTF : TB376FC_MIC_CODEC_DMA_RXTX_TX3_INTF;
    /* Exact factory QRD_tuna1_acdb_cal.acdb active_channels_mask:
     *   0x43ad (RXTX TX-3, intf=4): 0x06 (2ch) / 0x04 (1ch)
     *   0x43b0 (VA TX-0,   intf=1): 0x03 (2ch) / 0x01 (1ch) */
    const uint32_t chMask = useVa ? (stereoRoute ? 0x03u : 0x01u) : (stereoRoute ? 0x06u : 0x04u);
    const uint32_t epCh = stereoRoute ? 2u : 1u;

    uint8_t tlv[448];
    uint32_t off = 0u;

    /* 1. CODEC_DMA_SOURCE (0x43ad) configuration — exact factory QRD_tuna1_acdb_cal.acdb PIDs & 16-bit HW FIFO! */
    const uint32_t codecDmaCfg[3] = { lpaifType, intfIdx, chMask };
    const uint32_t hwEpMf[3] = {
        TB376FC_MIC_SAMPLE_RATE_HZ,
        (epCh << 16) | 16u, /* Factory ACDB 0x43ad uses 16-bit HW EP; PCM_CONVERTER scales to S32/S16 */
        TB376FC_MIC_DATA_FMT_FIXED_POINT
    };
    const uint32_t hwEpFs[1] = { 1u };
    const uint32_t hwEpPwr[1] = { 0u };
    const uint32_t hwEpChMap[1] = { 0u };
    const uint32_t hwEpAux72[1] = { 0u };
    const uint32_t hwEpAux78[2] = { 0u, 0u };

    /* 2. PCM_CONVERTER (0x402c) output format matching requested S32_LE or S16_LE */
    const uint32_t qFactor = (outBits == 32u) ? 31u : 15u;
    const uint32_t chMapWord = (outCh == 2u) ? 0x00000201u : 0x00000001u;
    const uint32_t pcmOutFmt[8] = {
        TB376FC_MIC_DATA_FMT_FIXED_POINT,
        TB376FC_MIC_MEDIA_FMT_ID_PCM,
        20u,
        (1u << 16) | outBits,         /* bit_width, alignment=1 (LSB) */
        (qFactor << 16) | outBits,    /* bits_per_sample, q_factor    */
        (1u << 16) | 1u,              /* endianness=1 (LE), interleaved=1 */
        (outCh << 16) | 0u,           /* reserved=0, num_channels     */
        chMapWord
    };
    const uint32_t pcmCnvCfg[1] = { 0u };

    /* 3. RD_SH_MEM_EP (0x4029) PARAM_ID_RD_SH_MEM_CFG (0x08001007): exact factory ACDB {0, 0} */
    const uint32_t rdEpCfg[2] = { 0u, 0u };

    if (!appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_MIC_IID_CODEC_DMA_SRC,
                        TB376FC_MIC_PARAM_CODEC_DMA_INTF_CFG, codecDmaCfg, sizeof(codecDmaCfg)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_MIC_IID_CODEC_DMA_SRC,
                        TB376FC_MIC_PARAM_HW_EP_MF_CFG, hwEpMf, sizeof(hwEpMf)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_MIC_IID_CODEC_DMA_SRC,
                        TB376FC_MIC_PARAM_HW_EP_FRAME_SIZE, hwEpFs, sizeof(hwEpFs)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_MIC_IID_CODEC_DMA_SRC,
                        TB376FC_MIC_PARAM_HW_EP_POWER_MODE, hwEpPwr, sizeof(hwEpPwr)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_MIC_IID_CODEC_DMA_SRC,
                        TB376FC_MIC_PARAM_HW_EP_SRC_CH_MAP, hwEpChMap, sizeof(hwEpChMap)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_MIC_IID_CODEC_DMA_SRC,
                        TB376FC_MIC_PARAM_HW_EP_AUX_1A72, hwEpAux72, sizeof(hwEpAux72)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_MIC_IID_CODEC_DMA_SRC,
                        TB376FC_MIC_PARAM_HW_EP_AUX_1A78, hwEpAux78, sizeof(hwEpAux78)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_MIC_IID_PCM_CNV,
                        TB376FC_MIC_PARAM_PCM_OUTPUT_FMT_CFG, pcmOutFmt, sizeof(pcmOutFmt)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_MIC_IID_PCM_CNV,
                        TB376FC_MIC_PARAM_PCM_CNV_CFG, pcmCnvCfg, sizeof(pcmCnvCfg)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_MIC_IID_RD_SH_MEM_EP,
                        TB376FC_MIC_PARAM_RD_EP_CLIENT_CFG, rdEpCfg, sizeof(rdEpCfg))) {
        return TB376FC_MIC_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(apm_port, src_port, token, TB376FC_MIC_APM_CMD_SET_CFG,
                              tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_mic_spf_build_graph_cmd(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t opcode,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    if (opcode != TB376FC_MIC_APM_CMD_GRAPH_PREPARE &&
        opcode != TB376FC_MIC_APM_CMD_GRAPH_START &&
        opcode != TB376FC_MIC_APM_CMD_GRAPH_STOP &&
        opcode != TB376FC_MIC_APM_CMD_GRAPH_CLOSE) {
        return TB376FC_MIC_ERR_ARG;
    }
    uint8_t tlv[32];
    uint32_t off = 0u;
    const uint32_t sgWords[3] = {
        2u, TB376FC_MIC_SG_ID_TX_DEV, TB376FC_MIC_SG_ID_TX_STREAM
    };
    if (!appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_MIC_GPR_PORT_APM,
                        TB376FC_MIC_APM_PARAM_SUB_GRAPH_ID_LIST, sgWords, sizeof(sgWords))) {
        return TB376FC_MIC_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(apm_port, src_port, token, opcode, tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_mic_spf_build_rd_shmem_v2(
    uint32_t src_port,
    uint32_t dst_ep_port,
    uint32_t token,
    uint32_t mem_map_handle,
    uint64_t buf_iova32,
    uint32_t buf_addr_msw,
    uint32_t buf_bytes,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    if (dst_ep_port == 0u || mem_map_handle == 0u || buf_bytes == 0u ||
        (buf_bytes & 1u) != 0u ||
        buf_iova32 >= TB376FC_MIC_SMMU_IOVA_32BIT_LIMIT ||
        buf_bytes > TB376FC_MIC_SMMU_IOVA_32BIT_LIMIT - buf_iova32) {
        return TB376FC_MIC_ERR_BOUNDS;
    }
    if (tb376fc_mic_is_forbidden_pa(buf_iova32, buf_bytes)) {
        return TB376FC_MIC_ERR_FORBIDDEN_PA;
    }
    /* data_cmd_rd_sh_mem_ep_data_buffer_v2_t (32 B = 8 words):
     * buf_addr_lsw, buf_addr_msw, mem_map_handle, buf_size,
     * md_addr_lsw, md_addr_msw, md_map_handle, md_buf_size */
    uint8_t pl[32];
    zeroMem(pl, sizeof(pl));
    wrLe32(pl + 0u, static_cast<uint32_t>(buf_iova32 & 0xffffffffull));
    wrLe32(pl + 4u, buf_addr_msw);
    wrLe32(pl + 8u, mem_map_handle);
    wrLe32(pl + 12u, buf_bytes);

    Tb376fcMicGprHdr h;
    zeroMem(&h, sizeof(h));
    h.hdr_words = TB376FC_MIC_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_MIC_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_MIC_GPR_DOMAIN_APPS;
    h.dst_port = dst_ep_port;
    h.src_port = src_port;
    h.token = token;
    h.opcode = TB376FC_MIC_DATA_CMD_RD_SH_MEM_DATA_V2;
    return tb376fc_mic_gpr_encode(&h, pl, sizeof(pl), out_buf, out_cap, out_len);
}

extern "C" int tb376fc_mic_spf_parse_rd_done_v2(
    const void *pkt,
    size_t pkt_len,
    uint32_t expected_handle,
    uint32_t max_buf_bytes,
    Tb376fcMicRdDoneInfo *out_info) {
    if (!out_info) return TB376FC_MIC_ERR_ARG;
    zeroMem(out_info, sizeof(*out_info));
    Tb376fcMicGprHdr h;
    zeroMem(&h, sizeof(h));
    const uint8_t *pl = nullptr;
    uint32_t plen = 0u;
    const int rc = tb376fc_mic_gpr_decode(pkt, pkt_len, &h, &pl, &plen);
    if (rc != TB376FC_MIC_OK) return rc;
    if ((h.opcode != TB376FC_MIC_DATA_RSP_RD_SH_MEM_DONE_V2 &&
         h.opcode != TB376FC_MIC_DATA_RSP_RD_SH_MEM_DONE_V1) || plen < 32u) {
        return TB376FC_MIC_ERR_GPR;
    }
    /* Exact Qualcomm AudioReach libar-gsl.so gsl_handle_read_buff_done (0x374d0..0x37544):
     * +0x00: data_status, +0x04: buf_addr_lsw, +0x08: buf_addr_msw, +0x0c: mem_map_handle,
     * +0x10: data_size, +0x14: timestamp_lsw, +0x18: timestamp_msw, +0x1c: flags (NO offset field!). */
    out_info->token = h.token;
    out_info->status = rdLe32(pl + 0u);
    out_info->buf_addr_lsw = rdLe32(pl + 4u);
    out_info->buf_addr_msw = rdLe32(pl + 8u);
    out_info->mem_map_handle = rdLe32(pl + 12u);
    out_info->actual_data_size = rdLe32(pl + 16u);
    out_info->offset = 0u;
    out_info->timestamp_us = static_cast<uint64_t>(rdLe32(pl + 20u)) |
                             (static_cast<uint64_t>(rdLe32(pl + 24u)) << 32);
    out_info->flags = rdLe32(pl + 28u);

    if (expected_handle != 0u && out_info->mem_map_handle != expected_handle) {
        return TB376FC_MIC_ERR_DMA;
    }
    if (max_buf_bytes > 0u && out_info->actual_data_size > max_buf_bytes) {
        return TB376FC_MIC_ERR_BOUNDS;
    }
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_spf_parse_basic_rsp(
    const void *pkt,
    size_t pkt_len,
    uint32_t *out_cmd_opcode,
    uint32_t *out_status) {
    if (!out_cmd_opcode || !out_status) return TB376FC_MIC_ERR_ARG;
    Tb376fcMicGprHdr h;
    zeroMem(&h, sizeof(h));
    const uint8_t *pl = nullptr;
    uint32_t plen = 0u;
    const int rc = tb376fc_mic_gpr_decode(pkt, pkt_len, &h, &pl, &plen);
    if (rc != TB376FC_MIC_OK) return rc;
    if (h.opcode != TB376FC_MIC_GPR_IBASIC_RSP_RESULT || plen < 8u) return TB376FC_MIC_ERR_GPR;
    *out_cmd_opcode = rdLe32(pl + 0u);
    *out_status = rdLe32(pl + 4u);
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_spf_session_init(
    Tb376fcMicSpfSession *sess,
    const Tb376fcMicGprOps *ops,
    Tb376fcMicRoute route,
    Tb376fcMicPcmFormat dma_fmt) {
    if (!sess || !ops || !ops->send || !ops->recv) return TB376FC_MIC_ERR_ARG;
    if (fmtFrameBytes(dma_fmt) == 0u) return TB376FC_MIC_ERR_ARG;
    zeroMem(sess, sizeof(*sess));
    sess->ops = *ops;
    sess->state = TB376FC_MIC_SPF_IDLE;
    sess->route = route;
    sess->dma_fmt = dma_fmt;
    sess->apm_port = TB376FC_MIC_GPR_PORT_APM;
    sess->prm_port = TB376FC_MIC_GPR_PORT_PRM;
    sess->client_port = TB376FC_MIC_GPR_PORT_MIC_TX_CLIENT;
    sess->next_token = 1u;
    sess->shm_addr_msw = TB376FC_MIC_SMMU_LPASS_SID_MSW;
    return TB376FC_MIC_OK;
}

static void rollbackPartialOpen(
    Tb376fcMicSpfSession *sess,
    uint32_t poll_iters,
    uint32_t poll_delay_us) {
    if (!sess) return;
    const bool hasResources =
        sess->lpass_core_voted || sess->hw_core1_voted || sess->hw_core2_voted ||
        sess->hw_core_a6e_voted || sess->va_clk_voted || sess->tx_clk_voted ||
        sess->rx_tx_clk_voted || sess->mem_map_handle != 0u ||
        sess->graph_dev_opened ||
        (sess->state >= TB376FC_MIC_SPF_OPENED && sess->state <= TB376FC_MIC_SPF_STARTED);
    if (!hasResources) return;
    const uint32_t failOp = sess->last_rx_opcode;
    const uint32_t failSt = sess->last_rx_status;
    const uint32_t rbIters = (poll_iters > 40u) ? 40u : poll_iters;
    const uint32_t rbDelay = (poll_delay_us > 1000u) ? 1000u : poll_delay_us;
    (void)tb376fc_mic_spf_session_stop_and_close(sess, rbIters, rbDelay);
    sess->last_rx_opcode = failOp;
    sess->last_rx_status = failSt;
}

extern "C" int tb376fc_mic_spf_session_open_and_start(
    Tb376fcMicSpfSession *sess,
    uint32_t dma_iova32,
    uint32_t dma_bytes,
    uint32_t poll_iters,
    uint32_t poll_delay_us) {
    if (!sess || dma_bytes == 0u || (dma_iova32 & 0xfffu) != 0u) return TB376FC_MIC_ERR_ARG;
    if (tb376fc_mic_is_forbidden_pa(dma_iova32, dma_bytes)) return TB376FC_MIC_ERR_FORBIDDEN_PA;
    if (sess->ops.is_ready && !sess->ops.is_ready(sess->ops.ctx)) return TB376FC_MIC_ERR_NOT_READY;

    uint8_t pkt[512];
    uint8_t rsp[256];
    uint32_t pktLen = 0u, rspLen = 0u;

    /* 1. GET_SPF_STATE */
    int rc = tb376fc_mic_spf_build_get_state(
        sess->apm_port, sess->client_port, sess->next_token++, pkt, sizeof(pkt), &pktLen);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_APM_CMD_GET_SPF_STATE,
                        TB376FC_MIC_APM_RSP_GET_SPF_STATE, poll_iters, poll_delay_us,
                        rsp, sizeof(rsp), &rspLen);
    if (rc != TB376FC_MIC_OK) return rc;
    uint32_t spfState = 0u;
    rc = tb376fc_mic_spf_parse_state_rsp(rsp, rspLen, &spfState);
    if (rc != TB376FC_MIC_OK || spfState != 1u) return TB376FC_MIC_ERR_SPF_STATE;
    sess->state = TB376FC_MIC_SPF_READY;

    /* 2. PRM LPASS_CORE (0x0800102b) + HW_CORE 1 & 2 (0x08001032: lpass_core_hw_vote & lpass_audio_hw_vote,
     *    exact wcd9xxx_dlkm.ko lpass_hw_vote_prepare!) + VA_CORE_CLK (0x307) + TX_CORE_CLK (0x30c) */
    if (!sess->lpass_core_voted) {
        rc = tb376fc_mic_spf_build_prm_lpass_core(
            sess->prm_port, sess->client_port, sess->next_token++, true, pkt, sizeof(pkt), &pktLen);
        if (rc != TB376FC_MIC_OK) goto fail;
        rc = sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC,
                            TB376FC_MIC_PRM_RSP_REQUEST_HW_RSC, poll_iters, poll_delay_us,
                            nullptr, 0u, nullptr);
        if (rc != TB376FC_MIC_OK) goto fail;
        sess->lpass_core_voted = true;
    }

    if (!sess->hw_core1_voted) {
        rc = buildPrmHwCoreReq(
            sess->prm_port, sess->client_port, sess->next_token++,
            TB376FC_MIC_PRM_HW_CORE_LPASS_CORE, true, pkt, sizeof(pkt), &pktLen);
        if (rc != TB376FC_MIC_OK) goto fail;
        rc = sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC,
                            TB376FC_MIC_PRM_RSP_REQUEST_HW_RSC, poll_iters, poll_delay_us,
                            nullptr, 0u, nullptr);
        if (rc != TB376FC_MIC_OK) goto fail;
        sess->hw_core1_voted = true;
    }

    if (!sess->hw_core2_voted) {
        rc = buildPrmHwCoreReq(
            sess->prm_port, sess->client_port, sess->next_token++,
            TB376FC_MIC_PRM_HW_CORE_LPASS_AUDIO, true, pkt, sizeof(pkt), &pktLen);
        if (rc != TB376FC_MIC_OK) goto fail;
        rc = sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC,
                            TB376FC_MIC_PRM_RSP_REQUEST_HW_RSC, poll_iters, poll_delay_us,
                            nullptr, 0u, nullptr);
        if (rc != TB376FC_MIC_OK) goto fail;
        sess->hw_core2_voted = true;
    }

    /* Best-effort PRM 0x08001a6e (val=1) HW core vote */
    if (!sess->hw_core_a6e_voted &&
        buildPrmHwCoreV2Req(
            sess->prm_port, sess->client_port, sess->next_token++,
            true, pkt, sizeof(pkt), &pktLen) == TB376FC_MIC_OK &&
        sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC,
                       TB376FC_MIC_PRM_RSP_REQUEST_HW_RSC, poll_iters, poll_delay_us,
                       nullptr, 0u, nullptr) == TB376FC_MIC_OK) {
        sess->hw_core_a6e_voted = true;
    }

    if (!sess->va_clk_voted) {
        rc = tb376fc_mic_spf_build_prm_clk_req(
            sess->prm_port, sess->client_port, sess->next_token++,
            TB376FC_MIC_CLK_ID_VA_CORE, TB376FC_MIC_CORE_CLK_HZ, true, pkt, sizeof(pkt), &pktLen);
        if (rc != TB376FC_MIC_OK) goto fail;
        rc = sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC,
                            TB376FC_MIC_PRM_RSP_REQUEST_HW_RSC, poll_iters, poll_delay_us,
                            nullptr, 0u, nullptr);
        if (rc != TB376FC_MIC_OK) goto fail;
        sess->va_clk_voted = true;
    }

    if (!sess->tx_clk_voted) {
        rc = tb376fc_mic_spf_build_prm_clk_req(
            sess->prm_port, sess->client_port, sess->next_token++,
            TB376FC_MIC_CLK_ID_TX_CORE, TB376FC_MIC_CORE_CLK_HZ, true, pkt, sizeof(pkt), &pktLen);
        if (rc != TB376FC_MIC_OK) goto fail;
        rc = sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC,
                            TB376FC_MIC_PRM_RSP_REQUEST_HW_RSC, poll_iters, poll_delay_us,
                            nullptr, 0u, nullptr);
        if (rc != TB376FC_MIC_OK) goto fail;
        sess->tx_clk_voted = true;
    }

    /* Best-effort running.dts rx_tx_core_clk (0x00000312, 19.2 MHz) for RXTX-TX-3 CODEC_DMA */
    if (!sess->rx_tx_clk_voted &&
        tb376fc_mic_spf_build_prm_clk_req(
            sess->prm_port, sess->client_port, sess->next_token++,
            TB376FC_MIC_CLK_ID_RX_TX_CORE, TB376FC_MIC_CORE_CLK_HZ, true,
            pkt, sizeof(pkt), &pktLen) == TB376FC_MIC_OK &&
        sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC,
                       TB376FC_MIC_PRM_RSP_REQUEST_HW_RSC, poll_iters, poll_delay_us,
                       nullptr, 0u, nullptr) == TB376FC_MIC_OK) {
        sess->rx_tx_clk_voted = true;
    }
    sess->state = TB376FC_MIC_SPF_CLK_READY;

    /* 2b. Optional post-clock codec/SWR2/macro hook (runs WHILE PRM clocks are ON and BEFORE GRAPH_START!) */
    if (sess->post_clk_hook) {
        (void)sess->post_clk_hook(sess->post_clk_ctx);
    }

    /* 3. APM_CMD_SHARED_MEM_MAP_REGIONS */
    rc = tb376fc_mic_spf_build_shmem_map(
        sess->apm_port, sess->client_port, sess->next_token++,
        static_cast<uint64_t>(dma_iova32), sess->shm_addr_msw, dma_bytes, pkt, sizeof(pkt), &pktLen);
    if (rc != TB376FC_MIC_OK) goto fail;
    rspLen = 0u;
    rc = sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_APM_CMD_SHMEM_MAP_REGIONS,
                        TB376FC_MIC_APM_RSP_SHMEM_MAP_REGIONS, poll_iters, poll_delay_us,
                        rsp, sizeof(rsp), &rspLen);
    if (rc != TB376FC_MIC_OK) goto fail;
    {
        uint32_t handle = 0u;
        rc = tb376fc_mic_spf_parse_shmem_map_rsp(rsp, rspLen, &handle);
        if (rc != TB376FC_MIC_OK) goto fail;
        sess->mem_map_handle = handle;
    }
    sess->dma_iova32 = dma_iova32;
    sess->dma_bytes = dma_bytes;
    sess->state = TB376FC_MIC_SPF_SHMEM_MAPPED;

    /* 4. APM_CMD_GRAPH_OPEN (Device TX SG + Stream TX SG) */
    rc = tb376fc_mic_spf_build_graph_open_dev(
        sess->apm_port, sess->client_port, sess->next_token++, pkt, sizeof(pkt), &pktLen);
    if (rc != TB376FC_MIC_OK) goto fail;
    rc = sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_APM_CMD_GRAPH_OPEN,
                        0u, poll_iters, poll_delay_us, nullptr, 0u, nullptr);
    if (rc != TB376FC_MIC_OK) goto fail;
    sess->graph_dev_opened = true;

    rc = tb376fc_mic_spf_build_graph_open_stream(
        sess->apm_port, sess->client_port, sess->next_token++, pkt, sizeof(pkt), &pktLen);
    if (rc != TB376FC_MIC_OK) goto fail;
    rc = sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_APM_CMD_GRAPH_OPEN,
                        0u, poll_iters, poll_delay_us, nullptr, 0u, nullptr);
    if (rc != TB376FC_MIC_OK) goto fail;
    sess->state = TB376FC_MIC_SPF_OPENED;

    /* 5. APM_CMD_SET_CFG */
    rc = tb376fc_mic_spf_build_set_cfg(
        sess->apm_port, sess->client_port, sess->next_token++,
        sess->route, sess->dma_fmt, pkt, sizeof(pkt), &pktLen);
    if (rc != TB376FC_MIC_OK) goto fail;
    rc = sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_APM_CMD_SET_CFG,
                        0u, poll_iters, poll_delay_us, nullptr, 0u, nullptr);
    if (rc != TB376FC_MIC_OK) goto fail;
    sess->state = TB376FC_MIC_SPF_CONFIGURED;

    /* 6. APM_CMD_GRAPH_PREPARE + APM_CMD_GRAPH_START */
    rc = tb376fc_mic_spf_build_graph_cmd(
        sess->apm_port, sess->client_port, sess->next_token++,
        TB376FC_MIC_APM_CMD_GRAPH_PREPARE, pkt, sizeof(pkt), &pktLen);
    if (rc != TB376FC_MIC_OK) goto fail;
    rc = sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_APM_CMD_GRAPH_PREPARE,
                        0u, poll_iters, poll_delay_us, nullptr, 0u, nullptr);
    if (rc != TB376FC_MIC_OK) goto fail;
    sess->state = TB376FC_MIC_SPF_PREPARED;

    rc = tb376fc_mic_spf_build_graph_cmd(
        sess->apm_port, sess->client_port, sess->next_token++,
        TB376FC_MIC_APM_CMD_GRAPH_START, pkt, sizeof(pkt), &pktLen);
    if (rc != TB376FC_MIC_OK) goto fail;
    rc = sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_APM_CMD_GRAPH_START,
                        0u, poll_iters, poll_delay_us, nullptr, 0u, nullptr);
    if (rc != TB376FC_MIC_OK) goto fail;
    sess->state = TB376FC_MIC_SPF_STARTED;
    return TB376FC_MIC_OK;

fail:
    rollbackPartialOpen(sess, poll_iters, poll_delay_us);
    return rc;
}

extern "C" int tb376fc_mic_spf_session_post_rx_buf(
    Tb376fcMicSpfSession *sess,
    uint32_t dma_offset_bytes,
    uint32_t buf_bytes,
    uint32_t *out_token) {
    if (!sess || !sess->ops.send || sess->state != TB376FC_MIC_SPF_STARTED ||
        sess->mem_map_handle == 0u || buf_bytes == 0u) {
        return TB376FC_MIC_ERR_NOT_READY;
    }
    if (dma_offset_bytes > sess->dma_bytes || buf_bytes > sess->dma_bytes - dma_offset_bytes) {
        return TB376FC_MIC_ERR_BOUNDS;
    }
    const uint32_t tok = sess->next_token++;
    uint8_t pkt[96];
    uint32_t pktLen = 0u;
    /* OFFSET_MODE=4: pass offset relative to mapped region base (or IOVA+offset when base==0) */
    const uint64_t addrLsw = static_cast<uint64_t>(dma_offset_bytes);
    const int rc = tb376fc_mic_spf_build_rd_shmem_v2(
        sess->client_port, TB376FC_MIC_IID_RD_SH_MEM_EP, tok,
        sess->mem_map_handle, addrLsw, 0u, buf_bytes, pkt, sizeof(pkt), &pktLen);
    if (rc != TB376FC_MIC_OK) return rc;
    const int sRc = sess->ops.send(sess->ops.ctx, pkt, pktLen);
    if (sRc != TB376FC_MIC_OK) {
        sess->dma_errors += 1u;
        return sRc;
    }
    sess->tx_pkts += 1u;
    sess->posted_buffers += 1u;
    if (out_token) *out_token = tok;
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_spf_session_poll_rx_done(
    Tb376fcMicSpfSession *sess,
    Tb376fcMicRdDoneInfo *out_done,
    bool *out_got_done) {
    if (!sess || !sess->ops.recv || !out_done || !out_got_done) return TB376FC_MIC_ERR_ARG;
    zeroMem(out_done, sizeof(*out_done));
    *out_got_done = false;

    uint8_t rx[TB376FC_MIC_GPR_MAX_PACKET];
    uint32_t gotLen = 0u;
    const int rRc = sess->ops.recv(sess->ops.ctx, rx, sizeof(rx), &gotLen);
    if (rRc == TB376FC_MIC_ERR_NOT_FOUND || rRc == TB376FC_MIC_ERR_TIMEOUT) {
        return TB376FC_MIC_OK;
    }
    if (rRc != TB376FC_MIC_OK) return rRc;
    if (gotLen < TB376FC_MIC_GPR_HDR_BYTES) {
        sess->dma_errors += 1u;
        return TB376FC_MIC_ERR_GPR;
    }
    sess->rx_pkts += 1u;

    Tb376fcMicGprHdr hdr;
    zeroMem(&hdr, sizeof(hdr));
    const uint8_t *pl = nullptr;
    uint32_t plen = 0u;
    const int dRc = tb376fc_mic_gpr_decode(rx, gotLen, &hdr, &pl, &plen);
    if (dRc != TB376FC_MIC_OK) {
        sess->dma_errors += 1u;
        return dRc;
    }
    sess->last_rx_opcode = hdr.opcode;
    /* ADSP RD_SH_MEM_EP emits DATA_EVENT_RD_SH_MEM_EP_MEDIA_FORMAT (0x06001000) before/alongside
     * RD_SH_MEM_DONE_V2 buffers; consume data/APM events cleanly without flagging DMA errors! */
    if (hdr.opcode == TB376FC_MIC_DATA_EVT_RD_SH_MEM_MEDIA_FMT ||
        hdr.opcode == TB376FC_MIC_DATA_EVT_GENERIC) {
        return TB376FC_MIC_OK;
    }
    if (hdr.opcode == TB376FC_MIC_GPR_IBASIC_RSP_RESULT && plen >= 8u) {
        const uint32_t cmdOp = rdLe32(pl + 0u);
        sess->last_rx_status = rdLe32(pl + 4u);
        if (sess->last_rx_status != 0u) {
            sess->dma_errors += 1u;
            if (cmdOp == TB376FC_MIC_DATA_CMD_RD_SH_MEM_DATA_V2) {
                /* ADSP rejected the posted RD buffer immediately: retire slot cleanly! */
                out_done->token = hdr.token;
                out_done->status = sess->last_rx_status;
                sess->completed_buffers += 1u;
                *out_got_done = true;
            }
            return TB376FC_MIC_ERR_DMA;
        }
        return TB376FC_MIC_OK;
    }

    const int pRc = tb376fc_mic_spf_parse_rd_done_v2(
        rx, gotLen, sess->mem_map_handle, sess->dma_bytes, out_done);
    if (pRc != TB376FC_MIC_OK) {
        sess->dma_errors += 1u;
        if (pRc == TB376FC_MIC_ERR_BOUNDS) {
            /* Valid RD_DONE_V2 for our handle with oversized data_size: still retire in-flight slot! */
            sess->completed_buffers += 1u;
            sess->last_rx_status = out_done->status;
            *out_got_done = true;
        }
        return pRc;
    }
    if (out_done->status != 0u) {
        /* ADSP returned RD_SH_MEM_DONE_V2 with non-zero DMA status: retire the slot (*out_got_done = true)
         * so caller decrements inFlightSlots without copying corrupt PCM or wedging S2Idle park! */
        sess->dma_errors += 1u;
        sess->completed_buffers += 1u;
        sess->last_rx_status = out_done->status;
        *out_got_done = true;
        return TB376FC_MIC_ERR_DMA;
    }
    sess->completed_buffers += 1u;
    *out_got_done = true;
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_spf_session_stop_and_close(
    Tb376fcMicSpfSession *sess,
    uint32_t poll_iters,
    uint32_t poll_delay_us) {
    if (!sess) return TB376FC_MIC_ERR_ARG;
    uint8_t pkt[256];
    uint32_t pktLen = 0u;
    if (sess->state == TB376FC_MIC_SPF_STARTED) {
        if (tb376fc_mic_spf_build_graph_cmd(
                sess->apm_port, sess->client_port, sess->next_token++,
                TB376FC_MIC_APM_CMD_GRAPH_STOP, pkt, sizeof(pkt), &pktLen) == TB376FC_MIC_OK) {
            (void)sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_APM_CMD_GRAPH_STOP,
                                 0u, poll_iters, poll_delay_us, nullptr, 0u, nullptr);
        }
    }
    if ((sess->state >= TB376FC_MIC_SPF_OPENED && sess->state <= TB376FC_MIC_SPF_STARTED) ||
        sess->graph_dev_opened) {
        if (tb376fc_mic_spf_build_graph_cmd(
                sess->apm_port, sess->client_port, sess->next_token++,
                TB376FC_MIC_APM_CMD_GRAPH_CLOSE, pkt, sizeof(pkt), &pktLen) == TB376FC_MIC_OK) {
            (void)sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_APM_CMD_GRAPH_CLOSE,
                                 0u, poll_iters, poll_delay_us, nullptr, 0u, nullptr);
        }
        sess->graph_dev_opened = false;
    }
    if (sess->mem_map_handle != 0u) {
        if (tb376fc_mic_spf_build_shmem_unmap(
                sess->apm_port, sess->client_port, sess->next_token++,
                sess->mem_map_handle, pkt, sizeof(pkt), &pktLen) == TB376FC_MIC_OK) {
            (void)sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_APM_CMD_SHMEM_UNMAP_REGIONS,
                                 0u, poll_iters, poll_delay_us, nullptr, 0u, nullptr);
        }
        sess->mem_map_handle = 0u;
    }
    if (sess->rx_tx_clk_voted) {
        if (tb376fc_mic_spf_build_prm_clk_req(
                sess->prm_port, sess->client_port, sess->next_token++,
                TB376FC_MIC_CLK_ID_RX_TX_CORE, 0u, false, pkt, sizeof(pkt), &pktLen) == TB376FC_MIC_OK) {
            (void)sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC,
                                 TB376FC_MIC_PRM_RSP_RELEASE_HW_RSC, poll_iters, poll_delay_us,
                                 nullptr, 0u, nullptr);
        }
        sess->rx_tx_clk_voted = false;
    }
    if (sess->tx_clk_voted) {
        if (tb376fc_mic_spf_build_prm_clk_req(
                sess->prm_port, sess->client_port, sess->next_token++,
                TB376FC_MIC_CLK_ID_TX_CORE, 0u, false, pkt, sizeof(pkt), &pktLen) == TB376FC_MIC_OK) {
            (void)sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC,
                                 TB376FC_MIC_PRM_RSP_RELEASE_HW_RSC, poll_iters, poll_delay_us,
                                 nullptr, 0u, nullptr);
        }
        sess->tx_clk_voted = false;
    }
    if (sess->va_clk_voted) {
        if (tb376fc_mic_spf_build_prm_clk_req(
                sess->prm_port, sess->client_port, sess->next_token++,
                TB376FC_MIC_CLK_ID_VA_CORE, 0u, false, pkt, sizeof(pkt), &pktLen) == TB376FC_MIC_OK) {
            (void)sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC,
                                 TB376FC_MIC_PRM_RSP_RELEASE_HW_RSC, poll_iters, poll_delay_us,
                                 nullptr, 0u, nullptr);
        }
        sess->va_clk_voted = false;
    }
    if (sess->hw_core_a6e_voted) {
        if (buildPrmHwCoreV2Req(
                sess->prm_port, sess->client_port, sess->next_token++,
                false, pkt, sizeof(pkt), &pktLen) == TB376FC_MIC_OK) {
            (void)sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC,
                                 TB376FC_MIC_PRM_RSP_RELEASE_HW_RSC, poll_iters, poll_delay_us,
                                 nullptr, 0u, nullptr);
        }
        sess->hw_core_a6e_voted = false;
    }
    if (sess->hw_core2_voted) {
        if (buildPrmHwCoreReq(
                sess->prm_port, sess->client_port, sess->next_token++,
                TB376FC_MIC_PRM_HW_CORE_LPASS_AUDIO, false, pkt, sizeof(pkt), &pktLen) == TB376FC_MIC_OK) {
            (void)sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC,
                                 TB376FC_MIC_PRM_RSP_RELEASE_HW_RSC, poll_iters, poll_delay_us,
                                 nullptr, 0u, nullptr);
        }
        sess->hw_core2_voted = false;
    }
    if (sess->hw_core1_voted) {
        if (buildPrmHwCoreReq(
                sess->prm_port, sess->client_port, sess->next_token++,
                TB376FC_MIC_PRM_HW_CORE_LPASS_CORE, false, pkt, sizeof(pkt), &pktLen) == TB376FC_MIC_OK) {
            (void)sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC,
                                 TB376FC_MIC_PRM_RSP_RELEASE_HW_RSC, poll_iters, poll_delay_us,
                                 nullptr, 0u, nullptr);
        }
        sess->hw_core1_voted = false;
    }
    if (sess->lpass_core_voted) {
        if (tb376fc_mic_spf_build_prm_lpass_core(
                sess->prm_port, sess->client_port, sess->next_token++,
                false, pkt, sizeof(pkt), &pktLen) == TB376FC_MIC_OK) {
            (void)sendAndWaitRsp(sess, pkt, pktLen, TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC,
                                 TB376FC_MIC_PRM_RSP_RELEASE_HW_RSC, poll_iters, poll_delay_us,
                                 nullptr, 0u, nullptr);
        }
        sess->lpass_core_voted = false;
    }
    sess->state = TB376FC_MIC_SPF_STOPPED;
    return TB376FC_MIC_OK;
}
