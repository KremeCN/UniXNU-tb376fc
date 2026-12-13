// SPDX-License-Identifier: BSD-2-Clause-Patent
// Hexagon-Verified GPR v0 & 16B-Header TLV AudioReach SPF Session
// Per-stream EOS/STOP/FLUSH/RESUME lifecycle & DONE_V2 status/order diagnostics.
#include "Tb376fcAudioInternal.h"
#include "Tb376fcAudioDownstream.h"

namespace {

using namespace tb376fc_audio_detail;

static const Tb376fcAudioSpfSession *gSpfDiagOwner = nullptr;
static Tb376fcAudioSpfDiag *gSpfDiag = nullptr;

static inline Tb376fcAudioSpfDiag *getSpfDiag(const Tb376fcAudioSpfSession *sess) {
    if (!sess || sess != gSpfDiagOwner) return nullptr;
    return gSpfDiag;
}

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
    wrLe32(dst + 12u, 0u); /* error_code = 0 (16B apm_module_param_data_t!) */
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
    if (!tlv_body && tlv_bytes > 0u) return TB376FC_AUDIO_ERR_ARG;
    const uint32_t plBytes = 16u + tlv_bytes;
    if (plBytes > TB376FC_AUDIO_GPR_MAX_PAYLOAD) return TB376FC_AUDIO_ERR_NO_SPACE;

    uint8_t pl[TB376FC_AUDIO_GPR_MAX_PAYLOAD];
    zeroMem(pl, plBytes);
    wrLe32(pl + 0u, 0u);         /* payload_address_lsw = 0 (in-band) */
    wrLe32(pl + 4u, 0u);         /* payload_address_msw = 0           */
    wrLe32(pl + 8u, 0u);         /* mem_map_handle = 0                */
    wrLe32(pl + 12u, tlv_bytes); /* payload_size                      */
    if (tlv_bytes > 0u) {
        copyMem(pl + 16u, tlv_body, tlv_bytes);
    }

    Tb376fcAudioGprHdr h{};
    h.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
    h.dst_port = dst_port;
    h.src_port = src_port;
    h.token = token;
    h.opcode = opcode;
    return tb376fc_audio_gpr_encode(&h, pl, plBytes, out_buf, out_cap, out_len);
}

}  // namespace

extern "C" int tb376fc_audio_gpr_encode(
    const Tb376fcAudioGprHdr *hdr,
    const void *payload,
    uint32_t payload_len,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_total) {
    if (!hdr || !out_buf || !out_total) return TB376FC_AUDIO_ERR_ARG;
    if (payload_len > TB376FC_AUDIO_GPR_MAX_PAYLOAD || (payload_len > 0u && !payload)) {
        return TB376FC_AUDIO_ERR_ARG;
    }
    const uint32_t total = TB376FC_AUDIO_GPR_HDR_BYTES + payload_len;
    if (total > out_cap || total > 0x00ffffffu) return TB376FC_AUDIO_ERR_NO_SPACE;

    const uint32_t words = (hdr->hdr_words != 0u) ? (hdr->hdr_words & 0x0fu) : TB376FC_AUDIO_GPR_HDR_WORDS;
    const uint32_t w0 = static_cast<uint32_t>(hdr->version & 0x0fu) | (words << 4) | (total << 8);
    wrLe32(out_buf + 0u, w0);
    out_buf[4] = hdr->dst_domain;
    out_buf[5] = hdr->src_domain;
    out_buf[6] = 0u;
    out_buf[7] = 0u;
    /* Verified in spf_core_dlkm.ko:0x130 & gpr_dlkm.ko:0xba4: +0x08=src_port, +0x0c=dst_port! */
    wrLe32(out_buf + 8u, hdr->src_port);
    wrLe32(out_buf + 12u, hdr->dst_port);
    wrLe32(out_buf + 16u, hdr->token);
    wrLe32(out_buf + 20u, hdr->opcode);
    if (payload_len > 0u) {
        copyMem(out_buf + TB376FC_AUDIO_GPR_HDR_BYTES, payload, payload_len);
    }
    *out_total = total;
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_gpr_decode(
    const void *pkt,
    size_t pkt_len,
    Tb376fcAudioGprHdr *out_hdr,
    const uint8_t **out_payload,
    uint32_t *out_payload_len) {
    if (!pkt || !out_hdr || !out_payload || !out_payload_len) return TB376FC_AUDIO_ERR_ARG;
    if (pkt_len < TB376FC_AUDIO_GPR_HDR_BYTES) return TB376FC_AUDIO_ERR_GPR;

    const uint8_t *raw = static_cast<const uint8_t *>(pkt);
    const uint32_t w0 = rdLe32(raw + 0u);
    const uint8_t ver = static_cast<uint8_t>(w0 & 0x0fu);
    const uint8_t words = static_cast<uint8_t>((w0 >> 4) & 0x0fu);
    const uint32_t sz = (w0 >> 8) & 0x00ffffffu;
    const uint32_t hdrBytes = static_cast<uint32_t>(words) * 4u;
    if (ver != 0u || words < TB376FC_AUDIO_GPR_HDR_WORDS || sz < hdrBytes || sz > pkt_len) {
        return TB376FC_AUDIO_ERR_GPR;
    }
    out_hdr->version = ver;
    out_hdr->hdr_words = words;
    out_hdr->pkt_bytes = sz;
    out_hdr->dst_domain = raw[4];
    out_hdr->src_domain = raw[5];
    /* Verified in spf_core_dlkm.ko:0x130 & gpr_dlkm.ko:0xba4: +0x08=src_port, +0x0c=dst_port! */
    out_hdr->src_port = rdLe32(raw + 8u);
    out_hdr->dst_port = rdLe32(raw + 12u);
    out_hdr->token = rdLe32(raw + 16u);
    out_hdr->opcode = rdLe32(raw + 20u);
    *out_payload = raw + hdrBytes;
    *out_payload_len = sz - hdrBytes;
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_spf_build_get_state(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    Tb376fcAudioGprHdr h{};
    h.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
    h.dst_port = apm_port;
    h.src_port = src_port;
    h.token = token;
    h.opcode = TB376FC_AUDIO_APM_CMD_GET_SPF_STATE;
    return tb376fc_audio_gpr_encode(&h, nullptr, 0u, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_parse_state_rsp(
    const void *pkt,
    size_t pkt_len,
    uint32_t *out_state) {
    if (!out_state) return TB376FC_AUDIO_ERR_ARG;
    Tb376fcAudioGprHdr h{};
    const uint8_t *pl = nullptr;
    uint32_t plen = 0u;
    const int rc = tb376fc_audio_gpr_decode(pkt, pkt_len, &h, &pl, &plen);
    if (rc != TB376FC_AUDIO_OK) return rc;
    if (h.opcode != TB376FC_AUDIO_APM_RSP_GET_SPF_STATE || plen < 4u) return TB376FC_AUDIO_ERR_GPR;
    *out_state = rdLe32(pl);
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_spf_build_prm_lpass_core(
    uint32_t prm_port,
    uint32_t src_port,
    uint32_t token,
    bool enable,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    uint8_t tlv[32];
    uint32_t off = 0u;
    const uint32_t clientId = 1u; /* LPASS_CORE_HW_VOTE_CLIENT_DEFAULT */
    if (!appendTlvWords(tlv, &off, sizeof(tlv), prm_port,
                        TB376FC_AUDIO_PRM_PARAM_RSC_LPASS_CORE, &clientId, 4u)) {
        return TB376FC_AUDIO_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(
        prm_port, src_port, token,
        enable ? TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC : TB376FC_AUDIO_PRM_CMD_RELEASE_HW_RSC,
        tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_build_prm_hw_core(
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
                        TB376FC_AUDIO_PRM_PARAM_RSC_HW_CORE, &hw_core_id, 4u)) {
        return TB376FC_AUDIO_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(
        prm_port, src_port, token,
        enable ? TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC : TB376FC_AUDIO_PRM_CMD_RELEASE_HW_RSC,
        tlv, off, out_buf, out_cap, out_len);
}

static int buildPrmHwCoreA6eTlv(
    uint32_t prm_port,
    uint32_t src_port,
    uint32_t token,
    bool enable,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    /* Live Android 16 trace (summary.txt:98): PRM 0x0100100f/0x01001010 param=0x08001a6e len=4 val=1 */
    uint8_t tlv[32];
    uint32_t off = 0u;
    const uint32_t val = 1u;
    if (!appendTlvWords(tlv, &off, sizeof(tlv), prm_port,
                        TB376FC_AUDIO_PRM_PARAM_RSC_HW_CORE_V2, &val, 4u)) {
        return TB376FC_AUDIO_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(
        prm_port, src_port, token,
        enable ? TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC : TB376FC_AUDIO_PRM_CMD_RELEASE_HW_RSC,
        tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_build_prm_clk_req(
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
        /* num_clock_id (4B) + struct audio_hw_clk_cfg (16B: id, freq, attri, root) = 20B (5 words)! */
        const uint32_t reqWords[5] = {
            1u, /* num_clock_id = 1 */
            clk_id,
            freq_hz,
            TB376FC_AUDIO_CLK_ATTR_COUPLE_NO, /* clock_attri = 1 */
            0u                                   /* clock_root  = 0 */
        };
        if (!appendTlvWords(tlv, &off, sizeof(tlv), prm_port,
                            TB376FC_AUDIO_PRM_PARAM_RSC_AUDIO_HW_CLK, reqWords, 20u)) {
            return TB376FC_AUDIO_ERR_NO_SPACE;
        }
    } else {
        const uint32_t relWords[2] = { 1u, clk_id };
        if (!appendTlvWords(tlv, &off, sizeof(tlv), prm_port,
                            TB376FC_AUDIO_PRM_PARAM_RSC_AUDIO_HW_CLK, relWords, 8u)) {
            return TB376FC_AUDIO_ERR_NO_SPACE;
        }
    }
    return encodeInbandApmCmd(
        prm_port, src_port, token,
        enable ? TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC : TB376FC_AUDIO_PRM_CMD_RELEASE_HW_RSC,
        tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_build_shmem_map_ex(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint64_t iova32,
    uint32_t shm_addr_msw,
    uint32_t size_bytes,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    if (size_bytes == 0u || (iova32 & TB376FC_IPC2_SMMU_PAGE_MASK) != 0ull ||
        iova32 >= TB376FC_IPC2_SMMU_IOVA_32BIT_LIMIT ||
        size_bytes > TB376FC_IPC2_SMMU_IOVA_32BIT_LIMIT - iova32) {
        return TB376FC_AUDIO_ERR_BOUNDS;
    }
    if (tb376fc_audio_is_forbidden_pa(iova32, size_bytes)) {
        return TB376FC_AUDIO_ERR_FORBIDDEN_PA;
    }
    /* apm_cmd_shared_mem_map_regions (8B) + apm_shared_map_region_payload (12B) = 20B
     * Live Android 16 (summary.txt:116): property_flag=4 (APM_MEMORY_MAP_BIT_MASK_IS_OFFSET_MODE)! */
    uint8_t pl[24];
    zeroMem(pl, sizeof(pl));
    wrLe16(pl + 0u, 3u); /* mem_pool_id = APM_MEMORY_MAP_SHMEM8_4K_POOL (3) */
    wrLe16(pl + 2u, 1u); /* num_regions = 1                                  */
    wrLe32(pl + 4u, TB376FC_AUDIO_SHMEM_PROP_OFFSET_MODE); /* property_flag = 4 (OFFSET_MODE) */
    wrLe32(pl + 8u, static_cast<uint32_t>(iova32 & 0xffffffffull));
    wrLe32(pl + 12u, shm_addr_msw);
    wrLe32(pl + 16u, size_bytes);

    Tb376fcAudioGprHdr h{};
    h.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
    h.dst_port = apm_port;
    h.src_port = src_port;
    h.token = token;
    h.opcode = TB376FC_AUDIO_APM_CMD_SHMEM_MAP_REGIONS;
    return tb376fc_audio_gpr_encode(&h, pl, 20u, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_build_shmem_map(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint64_t iova32,
    uint32_t size_bytes,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    return tb376fc_audio_spf_build_shmem_map_ex(
        apm_port, src_port, token, iova32, 0u, size_bytes, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_parse_shmem_map_rsp(
    const void *pkt,
    size_t pkt_len,
    uint32_t *out_handle) {
    if (!out_handle) return TB376FC_AUDIO_ERR_ARG;
    Tb376fcAudioGprHdr h{};
    const uint8_t *pl = nullptr;
    uint32_t plen = 0u;
    const int rc = tb376fc_audio_gpr_decode(pkt, pkt_len, &h, &pl, &plen);
    if (rc != TB376FC_AUDIO_OK) return rc;
    if (h.opcode != TB376FC_AUDIO_APM_RSP_SHMEM_MAP_REGIONS || plen < 4u) {
        return TB376FC_AUDIO_ERR_GPR;
    }
    *out_handle = rdLe32(pl);
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_spf_build_shmem_unmap(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t mem_map_handle,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    if (mem_map_handle == 0u) return TB376FC_AUDIO_ERR_ARG;
    uint8_t pl[4];
    wrLe32(pl, mem_map_handle);
    Tb376fcAudioGprHdr h{};
    h.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
    h.dst_port = apm_port;
    h.src_port = src_port;
    h.token = token;
    h.opcode = TB376FC_AUDIO_APM_CMD_SHMEM_UNMAP_REGIONS;
    return tb376fc_audio_gpr_encode(&h, pl, sizeof(pl), out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_build_graph_open_tlv(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    uint8_t tlv[480];
    uint32_t off = 0u;
    const uint32_t miid = TB376FC_AUDIO_GPR_PORT_APM_PRIMARY; /* 1 inside ACDB TLVs */

    /* 1. APM_PARAM_ID_SUB_GRAPH_CONFIG (0x08001001, 48B; SG_ID > 0x4000 per adsp.b39:0x13e854!) */
    const uint32_t sgWords[12] = {
        1u, TB376FC_AUDIO_SG_ID_PLAYBACK, 3u,
        TB376FC_AUDIO_APM_PROP_PERF_MODE,   4u, 2u, /* APM_SUB_GRAPH_PERF_MODE_LOW_LATENCY = 2 */
        TB376FC_AUDIO_APM_PROP_DIRECTION,   4u, 2u, /* APM_SUB_GRAPH_DIRECTION_RX = 2 (1=TX!)  */
        TB376FC_AUDIO_APM_PROP_SCENARIO_ID, 4u, 1u  /* APM_SUB_GRAPH_SID_AUDIO_PLAYBACK = 1    */
    };
    /* 2. APM_PARAM_ID_CONTAINER_CONFIG (0x08001000, 148B -> padded 152B; CONT_ID > 0x4000 per adsp.b39:0x13d34c!)
     *    Matches QRD_tuna1_acdb_cal.acdb: separate STREAM (POS=1) & GLOBAL_DEV (POS=4) GC containers. */
    const uint32_t contWords[37] = {
        2u,
        /* Container 0: Stream GC hosting WR_SH_MEM_EP + PCM_CNV (0xe000016f, GRAPH_POS = 1 STREAM) */
        TB376FC_AUDIO_CONT_ID_PLAYBACK, 5u,
        TB376FC_AUDIO_CONT_PROP_CAPABILITY_ID, 8u, 1u, TB376FC_AUDIO_CONT_CAP_CD,
        TB376FC_AUDIO_CONT_PROP_GRAPH_POS,     4u, 1u, /* APM_CONT_GRAPH_POS_STREAM */
        TB376FC_AUDIO_CONT_PROP_STACK_SIZE,    4u, 0x1000u,
        TB376FC_AUDIO_CONT_PROP_PROC_DOMAIN,   4u, 2u, /* ADSP */
        TB376FC_AUDIO_CONT_PROP_HEAP_ID,       4u, 1u, /* DEFAULT */
        /* Container 1: Device GC hosting TDM_SINK (0xe0000002, GRAPH_POS = 4 GLOBAL_DEV) */
        TB376FC_AUDIO_CONT_ID_TDM_DEV, 5u,
        TB376FC_AUDIO_CONT_PROP_CAPABILITY_ID, 8u, 1u, TB376FC_AUDIO_CONT_CAP_CD,
        TB376FC_AUDIO_CONT_PROP_GRAPH_POS,     4u, 4u, /* APM_CONT_GRAPH_POS_GLOBAL_DEV */
        TB376FC_AUDIO_CONT_PROP_STACK_SIZE,    4u, 0x1000u,
        TB376FC_AUDIO_CONT_PROP_PROC_DOMAIN,   4u, 2u, /* ADSP */
        TB376FC_AUDIO_CONT_PROP_HEAP_ID,       4u, 1u  /* DEFAULT */
    };
    /* 3. APM_PARAM_ID_MODULE_LIST (0x08001002, 52B -> padded 56B; 2 lists: STREAM + GLOBAL_DEV) */
    const uint32_t modWords[13] = {
        2u,
        TB376FC_AUDIO_SG_ID_PLAYBACK, TB376FC_AUDIO_CONT_ID_PLAYBACK, 2u,
        TB376FC_AUDIO_MOD_WR_SH_MEM_EP, TB376FC_AUDIO_IID_WR_EP,
        TB376FC_AUDIO_MOD_PCM_CNV,      TB376FC_AUDIO_IID_PCM_CNV,
        TB376FC_AUDIO_SG_ID_PLAYBACK, TB376FC_AUDIO_CONT_ID_TDM_DEV,  1u,
        TB376FC_AUDIO_MOD_TDM_SINK,     TB376FC_AUDIO_IID_TDM_SINK
    };
    /* 4. APM_PARAM_ID_MODULE_PROP (0x08001003, 76B -> padded 80B) */
    const uint32_t propWords[19] = {
        3u,
        TB376FC_AUDIO_IID_WR_EP,    1u, TB376FC_AUDIO_MOD_PROP_PORT_INFO, 8u, 0u, 1u,
        TB376FC_AUDIO_IID_PCM_CNV,  1u, TB376FC_AUDIO_MOD_PROP_PORT_INFO, 8u, 1u, 1u,
        TB376FC_AUDIO_IID_TDM_SINK, 1u, TB376FC_AUDIO_MOD_PROP_PORT_INFO, 8u, 1u, 0u
    };
    /* 5. APM_PARAM_ID_MODULE_CONN (0x08001004, 36B -> padded 40B; total GPR pkt = 496B <= 512B!) */
    const uint32_t connWords[9] = {
        2u,
        TB376FC_AUDIO_IID_WR_EP,   1u, TB376FC_AUDIO_IID_PCM_CNV,  2u,
        TB376FC_AUDIO_IID_PCM_CNV, 1u, TB376FC_AUDIO_IID_TDM_SINK, 2u
    };

    if (!appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_SUB_GRAPH_LIST, sgWords, sizeof(sgWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_CONTAINER_LIST, contWords, sizeof(contWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_MODULE_LIST, modWords, sizeof(modWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_MODULE_PROP, propWords, sizeof(propWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_MODULE_CONN, connWords, sizeof(connWords))) {
        return TB376FC_AUDIO_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(
        apm_port, src_port, token, TB376FC_AUDIO_APM_CMD_GRAPH_OPEN,
        tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_build_tdm_set_cfg_tlv(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    uint8_t tlv[320];
    uint32_t off = 0u;

    /* PCM_CNV (0x4705): PARAM_ID_PCM_OUTPUT_FORMAT_CFG (0x08001008, 32B) + PCM_CNV_CFG (0x0800101f, 4B)
     * Matches TDM_SINK 0x49ee (32-bit, 4ch) & ACDB de=0x31d0 (interleaved=3 PCM_DEINTERLEAVED_UNPACKED). */
    const uint32_t pcmOutFmt[8] = {
        TB376FC_AUDIO_DATA_FMT_FIXED_POINT,
        TB376FC_AUDIO_MEDIA_FMT_ID_PCM,
        20u,            /* payload_pcm_output_format_cfg size = 20B           */
        0x00010020u,    /* bit_width=32, alignment=1 (LSB)                    */
        0x001f0020u,    /* bits_per_sample=32, q_factor=31                    */
        0x00030001u,    /* endianness=1 (LE), interleaved=3 (DEINT_UNPACKED!) */
        0x00040000u,    /* reserved=0, num_channels=4                         */
        0x04030201u     /* ch_map = {FL=1, FR=2, FC/RL=3, LFE/RR=4}           */
    };
    const uint32_t pcmCnvCfg[1] = { 0u };

    /* TDM_SINK (0x49ee): 5 exact factory calibration TLVs from QRD_tuna1_acdb_cal.acdb (SG 0xb0000002) */
    const uint32_t tdmMf[3]  = { TB376FC_AUDIO_SAMPLE_RATE_HZ, 0x00040020u, 1u };
    const uint32_t tdmFs[1]  = { 1u };
    const uint32_t tdmCfg[7] = {
        TB376FC_AUDIO_LPAIF_TYPE_VA,
        TB376FC_AUDIO_TDM_INTF_PRIMARY,
        0x00010001u, /* sync_src=1 (master), ctrl_data_out_enable=1 */
        0x0000000fu, /* 4-slot active mask (slots 0..3)             */
        0x00200004u, /* nslots_per_frame=4, slot_width=32           */
        0u,
        0u
    };
    const uint32_t tdmCh[1]  = { 1u };
    const uint32_t tdmClk[4] = { TB376FC_AUDIO_CLK_ID_QUIN_TDM_IBIT, 0u, 0u, 0u };

    if (!appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_AUDIO_IID_PCM_CNV,
                        TB376FC_AUDIO_PARAM_PCM_OUTPUT_FMT_CFG, pcmOutFmt, sizeof(pcmOutFmt)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_AUDIO_IID_PCM_CNV,
                        TB376FC_AUDIO_PARAM_PCM_CNV_CFG, pcmCnvCfg, sizeof(pcmCnvCfg)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_AUDIO_IID_TDM_SINK,
                        TB376FC_AUDIO_PARAM_HW_EP_MF_CFG, tdmMf, sizeof(tdmMf)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_AUDIO_IID_TDM_SINK,
                        TB376FC_AUDIO_PARAM_HW_EP_FRAME_SIZE, tdmFs, sizeof(tdmFs)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_AUDIO_IID_TDM_SINK,
                        TB376FC_AUDIO_PARAM_TDM_CFG, tdmCfg, sizeof(tdmCfg)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_AUDIO_IID_TDM_SINK,
                        TB376FC_AUDIO_PARAM_HW_EP_SRC_CH_CFG, tdmCh, sizeof(tdmCh)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_AUDIO_IID_TDM_SINK,
                        TB376FC_AUDIO_PARAM_HW_EP_INT_CLK_CFG, tdmClk, sizeof(tdmClk))) {
        return TB376FC_AUDIO_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(
        apm_port, src_port, token, TB376FC_AUDIO_APM_CMD_SET_CFG,
        tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_build_graph_cmd(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t opcode,
    uint32_t subgraph_id,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    if (opcode != TB376FC_AUDIO_APM_CMD_GRAPH_PREPARE &&
        opcode != TB376FC_AUDIO_APM_CMD_GRAPH_START &&
        opcode != TB376FC_AUDIO_APM_CMD_GRAPH_STOP &&
        opcode != TB376FC_AUDIO_APM_CMD_GRAPH_CLOSE) {
        return TB376FC_AUDIO_ERR_ARG;
    }
    uint8_t tlv[32];
    uint32_t off = 0u;
    const uint32_t sgWords[2] = { 1u, subgraph_id };
    /* Verified in libar-gsl.so:0x20aa0 & adsp.b39:0x13e5f8: PREPARE/START/STOP/CLOSE require 0x08001005! */
    if (!appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_AUDIO_GPR_PORT_APM_PRIMARY,
                        TB376FC_AUDIO_APM_PARAM_SUB_GRAPH_ID_LIST, sgWords, sizeof(sgWords))) {
        return TB376FC_AUDIO_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(apm_port, src_port, token, opcode, tlv, off, out_buf, out_cap, out_len);
}

static int buildGraphOpenDevTlv(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    uint8_t tlv[320];
    uint32_t off = 0u;
    const uint32_t miid = TB376FC_AUDIO_GPR_PORT_APM_PRIMARY;
    /* Factory QRD_tuna1_acdb_cal.acdb SG_DEV (0xb0000002) + CONT_DEV (0xe0000002, all 7 props, 312B <= 512B!) */
    const uint32_t sgWords[12] = {
        1u, TB376FC_AUDIO_SG_ID_TDM_DEV, 3u,
        TB376FC_AUDIO_APM_PROP_PERF_MODE,   4u, 2u,          /* LOW_LATENCY = 2 */
        TB376FC_AUDIO_APM_PROP_DIRECTION,   4u, 2u,          /* RX = 2          */
        TB376FC_AUDIO_APM_PROP_SCENARIO_ID, 4u, 0xffffffffu  /* DONT_CARE       */
    };
    const uint32_t contWords[25] = {
        1u, TB376FC_AUDIO_CONT_ID_TDM_DEV, 7u,
        TB376FC_AUDIO_CONT_PROP_CAPABILITY_ID, 8u, 1u, TB376FC_AUDIO_CONT_CAP_CD,
        TB376FC_AUDIO_CONT_PROP_GRAPH_POS,     4u, 4u,       /* GLOBAL_DEV */
        TB376FC_AUDIO_CONT_PROP_STACK_SIZE,    4u, 0x1000u,
        TB376FC_AUDIO_CONT_PROP_PROC_DOMAIN,   4u, 2u,       /* ADSP       */
        TB376FC_AUDIO_CONT_PROP_HEAP_ID,       4u, 1u,       /* DEFAULT    */
        TB376FC_AUDIO_CONT_PROP_FRAME_SIZE,    4u, 0xffffffffu,
        TB376FC_AUDIO_CONT_PROP_THREAD_PRIO,   4u, 1u
    };
    const uint32_t modWords[6] = {
        1u, TB376FC_AUDIO_SG_ID_TDM_DEV, TB376FC_AUDIO_CONT_ID_TDM_DEV, 1u,
        TB376FC_AUDIO_MOD_TDM_SINK, TB376FC_AUDIO_IID_TDM_SINK
    };
    const uint32_t propWords[7] = {
        1u, TB376FC_AUDIO_IID_TDM_SINK, 1u, TB376FC_AUDIO_MOD_PROP_PORT_INFO, 8u, 1u, 0u
    };
    if (!appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_SUB_GRAPH_LIST, sgWords, sizeof(sgWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_CONTAINER_LIST, contWords, sizeof(contWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_MODULE_LIST, modWords, sizeof(modWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_MODULE_PROP, propWords, sizeof(propWords))) {
        return TB376FC_AUDIO_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(apm_port, src_port, token, TB376FC_AUDIO_APM_CMD_GRAPH_OPEN,
                              tlv, off, out_buf, out_cap, out_len);
}

static int buildGraphOpenStreamTlv(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    uint8_t tlv[400];
    uint32_t off = 0u;
    const uint32_t miid = TB376FC_AUDIO_GPR_PORT_APM_PRIMARY;
    /* Factory QRD_tuna1_acdb_cal.acdb SG_STR (0xb0000110) + CONT_STR (0xe000016f, all 7 props) + inter-SG CONN (400B <= 512B!) */
    const uint32_t sgWords[12] = {
        1u, TB376FC_AUDIO_SG_ID_PLAYBACK, 3u,
        TB376FC_AUDIO_APM_PROP_PERF_MODE,   4u, 2u, /* LOW_LATENCY    */
        TB376FC_AUDIO_APM_PROP_DIRECTION,   4u, 2u, /* RX             */
        TB376FC_AUDIO_APM_PROP_SCENARIO_ID, 4u, 1u  /* AUDIO_PLAYBACK */
    };
    const uint32_t contWords[25] = {
        1u, TB376FC_AUDIO_CONT_ID_PLAYBACK, 7u,
        TB376FC_AUDIO_CONT_PROP_CAPABILITY_ID, 8u, 1u, TB376FC_AUDIO_CONT_CAP_CD,
        TB376FC_AUDIO_CONT_PROP_GRAPH_POS,     4u, 1u,       /* STREAM     */
        TB376FC_AUDIO_CONT_PROP_STACK_SIZE,    4u, 0x1000u,
        TB376FC_AUDIO_CONT_PROP_PROC_DOMAIN,   4u, 2u,       /* ADSP       */
        TB376FC_AUDIO_CONT_PROP_HEAP_ID,       4u, 1u,       /* DEFAULT    */
        TB376FC_AUDIO_CONT_PROP_FRAME_SIZE,    4u, 0xffffffffu,
        TB376FC_AUDIO_CONT_PROP_THREAD_PRIO,   4u, 1u
    };
    const uint32_t modWords[8] = {
        1u, TB376FC_AUDIO_SG_ID_PLAYBACK, TB376FC_AUDIO_CONT_ID_PLAYBACK, 2u,
        TB376FC_AUDIO_MOD_WR_SH_MEM_EP, TB376FC_AUDIO_IID_WR_EP,
        TB376FC_AUDIO_MOD_PCM_CNV,      TB376FC_AUDIO_IID_PCM_CNV
    };
    const uint32_t propWords[13] = {
        2u,
        TB376FC_AUDIO_IID_WR_EP,   1u, TB376FC_AUDIO_MOD_PROP_PORT_INFO, 8u, 0u, 1u,
        TB376FC_AUDIO_IID_PCM_CNV, 1u, TB376FC_AUDIO_MOD_PROP_PORT_INFO, 8u, 1u, 1u
    };
    const uint32_t connWords[9] = {
        2u,
        TB376FC_AUDIO_IID_WR_EP,   1u, TB376FC_AUDIO_IID_PCM_CNV,  2u,
        TB376FC_AUDIO_IID_PCM_CNV, 1u, TB376FC_AUDIO_IID_TDM_SINK, 2u
    };
    if (!appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_SUB_GRAPH_LIST, sgWords, sizeof(sgWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_CONTAINER_LIST, contWords, sizeof(contWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_MODULE_LIST, modWords, sizeof(modWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_MODULE_PROP, propWords, sizeof(propWords)) ||
        !appendTlvWords(tlv, &off, sizeof(tlv), miid, TB376FC_AUDIO_APM_PARAM_MODULE_CONN, connWords, sizeof(connWords))) {
        return TB376FC_AUDIO_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(apm_port, src_port, token, TB376FC_AUDIO_APM_CMD_GRAPH_OPEN,
                              tlv, off, out_buf, out_cap, out_len);
}

static int buildGraphCmd2(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t opcode,
    uint32_t sg0,
    uint32_t sg1,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    uint8_t tlv[32];
    uint32_t off = 0u;
    const uint32_t sgWords[3] = { 2u, sg0, sg1 };
    if (!appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_AUDIO_GPR_PORT_APM_PRIMARY,
                        TB376FC_AUDIO_APM_PARAM_SUB_GRAPH_ID_LIST, sgWords, sizeof(sgWords))) {
        return TB376FC_AUDIO_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(apm_port, src_port, token, opcode, tlv, off, out_buf, out_cap, out_len);
}

static int buildWrEpMediaFmtSetCfgTlv(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    /* WR_SH_MEM_EP (0x4702) PARAM_ID_MEDIA_FORMAT (0x0800100c, 32B) in exact S32_LE Q31
     * matching PCM_CNV output (0x08001008) & TDM_SINK (0x08001017) — zero 24-in-32 sign/padding mismatch! */
    uint8_t tlv[64];
    uint32_t off = 0u;
    const uint32_t wrMf[8] = {
        TB376FC_AUDIO_DATA_FMT_FIXED_POINT,
        TB376FC_AUDIO_MEDIA_FMT_ID_PCM,
        20u,                                 /* payload_media_fmt_pcm size = 16B + 4ch = 20B */
        TB376FC_AUDIO_SAMPLE_RATE_HZ,     /* 48000 Hz                                     */
        (1u << 16) | 32u,                    /* bit_width=32, alignment=1 (PCM_LSB_ALIGNED)  */
        (31u << 16) | 32u,                   /* bits_per_sample=32, q_factor=31              */
        (4u << 16) | 1u,                     /* endianness=1 (LE), num_channels=4            */
        0x04030201u                          /* ch_map = {FL=1, FR=2, FC/RL=3, LFE/RR=4}     */
    };
    if (!appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_AUDIO_IID_WR_EP,
                        TB376FC_AUDIO_PARAM_MEDIA_FORMAT, wrMf, sizeof(wrMf))) {
        return TB376FC_AUDIO_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(
        apm_port, src_port, token, TB376FC_AUDIO_APM_CMD_SET_CFG,
        tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_build_wr_media_fmt(
    uint32_t src_port,
    uint32_t dst_ep_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    if (dst_ep_port == 0u) return TB376FC_AUDIO_ERR_ARG;
    /* media_format (12B) + payload_media_fmt_pcm (20B) = 32B, exact S32_LE Q31 */
    uint8_t pl[32];
    zeroMem(pl, sizeof(pl));
    wrLe32(pl + 0u, TB376FC_AUDIO_DATA_FMT_FIXED_POINT);
    wrLe32(pl + 4u, TB376FC_AUDIO_MEDIA_FMT_ID_PCM);
    wrLe32(pl + 8u, 20u);
    wrLe32(pl + 12u, TB376FC_AUDIO_SAMPLE_RATE_HZ);
    wrLe16(pl + 16u, 32u); /* bit_width = 32 */
    wrLe16(pl + 18u, 1u);  /* alignment = 1 (PCM_LSB_ALIGNED) */
    wrLe16(pl + 20u, 32u); /* bits_per_sample = 32 */
    wrLe16(pl + 22u, 31u); /* q_factor = 31 */
    wrLe16(pl + 24u, 1u);  /* endianness = 1 (LE) */
    wrLe16(pl + 26u, 4u);  /* num_channels = 4 */
    pl[28] = 1u;
    pl[29] = 2u;
    pl[30] = 3u;
    pl[31] = 4u;

    Tb376fcAudioGprHdr h{};
    h.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
    h.dst_port = dst_ep_port;
    h.src_port = src_port;
    h.token = token;
    h.opcode = TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_MEDIA_FMT;
    return tb376fc_audio_gpr_encode(&h, pl, sizeof(pl), out_buf, out_cap, out_len);
}

static int buildWrShmemV2Impl(
    uint32_t src_port,
    uint32_t dst_ep_port,
    uint32_t token,
    uint32_t mem_map_handle,
    uint64_t buf_iova32,
    uint32_t buf_addr_msw,
    uint32_t buf_bytes,
    uint64_t ts_us,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    if (dst_ep_port == 0u || mem_map_handle == 0u || buf_bytes == 0u ||
        (buf_bytes % TB376FC_AUDIO_FRAME_BYTES_TDM32) != 0u ||
        buf_iova32 >= TB376FC_IPC2_SMMU_IOVA_32BIT_LIMIT ||
        buf_bytes > TB376FC_IPC2_SMMU_IOVA_32BIT_LIMIT - buf_iova32) {
        return TB376FC_AUDIO_ERR_BOUNDS;
    }
    if (tb376fc_audio_is_forbidden_pa(buf_iova32, buf_bytes)) {
        return TB376FC_AUDIO_ERR_FORBIDDEN_PA;
    }
    /* apm_data_cmd_wr_sh_mem_ep_data_buffer_v2 (44 bytes = 11 words) */
    uint8_t pl[44];
    zeroMem(pl, sizeof(pl));
    wrLe32(pl + 0u, static_cast<uint32_t>(buf_iova32 & 0xffffffffull));
    wrLe32(pl + 4u, buf_addr_msw);
    wrLe32(pl + 8u, mem_map_handle);
    wrLe32(pl + 12u, buf_bytes);
    wrLe32(pl + 16u, static_cast<uint32_t>(ts_us & 0xffffffffull));
    wrLe32(pl + 20u, static_cast<uint32_t>((ts_us >> 32) & 0xffffffffull));
    wrLe32(pl + 24u, (ts_us != 0ull) ? (1u << 31) : 0u);
    /* md_addr_lsw(28)=0, md_addr_msw(32)=0, md_map_handle(36)=0, md_buf_size(40)=0 */

    Tb376fcAudioGprHdr h{};
    h.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
    h.dst_port = dst_ep_port;
    h.src_port = src_port;
    h.token = token;
    h.opcode = TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2;
    return tb376fc_audio_gpr_encode(&h, pl, sizeof(pl), out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_build_wr_shmem_v2(
    uint32_t src_port,
    uint32_t dst_ep_port,
    uint32_t token,
    uint32_t mem_map_handle,
    uint64_t buf_iova32,
    uint32_t buf_bytes,
    uint64_t ts_us,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    return buildWrShmemV2Impl(
        src_port, dst_ep_port, token, mem_map_handle, buf_iova32, 0u,
        buf_bytes, ts_us, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_parse_wr_done_v2(
    const void *pkt,
    size_t pkt_len,
    uint32_t *out_token,
    uint32_t *out_status) {
    if (!out_token || !out_status) return TB376FC_AUDIO_ERR_ARG;
    Tb376fcAudioGprHdr h{};
    const uint8_t *pl = nullptr;
    uint32_t plen = 0u;
    const int rc = tb376fc_audio_gpr_decode(pkt, pkt_len, &h, &pl, &plen);
    if (rc != TB376FC_AUDIO_OK) return rc;
    if ((h.opcode != TB376FC_AUDIO_DATA_RSP_WR_SH_MEM_EP_DONE_V2_A &&
         h.opcode != TB376FC_AUDIO_DATA_RSP_WR_SH_MEM_EP_DONE_V2_B) || plen < 12u) {
        return TB376FC_AUDIO_ERR_GPR;
    }
    *out_token = h.token;
    *out_status = (plen >= 16u) ? rdLe32(pl + 12u) : rdLe32(pl + 8u);
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_spf_parse_basic_rsp(
    const void *pkt,
    size_t pkt_len,
    uint32_t *out_cmd_opcode,
    uint32_t *out_status) {
    if (!out_cmd_opcode || !out_status) return TB376FC_AUDIO_ERR_ARG;
    Tb376fcAudioGprHdr h{};
    const uint8_t *pl = nullptr;
    uint32_t plen = 0u;
    const int rc = tb376fc_audio_gpr_decode(pkt, pkt_len, &h, &pl, &plen);
    if (rc != TB376FC_AUDIO_OK) return rc;
    if (h.opcode != TB376FC_AUDIO_GPR_IBASIC_RSP_RESULT || plen < 8u) {
        return TB376FC_AUDIO_ERR_GPR;
    }
    *out_cmd_opcode = rdLe32(pl + 0u);
    *out_status = rdLe32(pl + 4u);
    return TB376FC_AUDIO_OK;
}

namespace {

static bool spfHasRemoteIntent(Tb376fcIpc2GlinkTransport *glink, uint16_t lcid, uint32_t needBytes) {
    if (!glink) return false;
    /* Match Tb376fcQcomIpcSmmu: SMEM transport is ALWAYS intentful. */
    const bool intentless = (glink->smem_virt == nullptr) &&
                            ((glink->negotiated_features & TB376FC_IPC2_GLINK_FEAT_INTENTLESS) != 0u);
    if (intentless) return true;
    for (uint32_t c = 0u; c < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++c) {
        const Tb376fcIpc2GlinkChannel *ch = &glink->channels[c];
        if (!ch->allocated || ch->lcid != lcid) continue;
        for (uint32_t s = 0u; s < TB376FC_IPC2_GLINK_MAX_INTENTS; ++s) {
            if (ch->remote_intents[s].in_use && ch->remote_intents[s].size >= needBytes) {
                return true;
            }
        }
        return false;
    }
    return false;
}

static Tb376fcIpc2GlinkChannel *spfFindGlinkChByRxCid(Tb376fcIpc2GlinkTransport *glink, uint16_t rxCid) {
    if (!glink || rxCid == 0u) return nullptr;
    for (uint32_t i = 0u; i < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++i) {
        if (glink->channels[i].allocated && glink->channels[i].rcid == rxCid) {
            return &glink->channels[i];
        }
    }
    for (uint32_t i = 0u; i < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++i) {
        if (glink->channels[i].allocated && glink->channels[i].lcid == rxCid) {
            return &glink->channels[i];
        }
    }
    return nullptr;
}

static void spfSendRxDoneAndRefillForCh(Tb376fcIpc2GlinkTransport *glink, uint16_t lcid, uint32_t iid) {
    if (!glink || lcid == 0u || iid == 0u) return;
    /* BIT(0) == GLINK_FEATURE_INTENT_REUSE on SMEM. */
    const bool reuse = (glink->negotiated_features & TB376FC_IPC2_GLINK_FEAT_INTENTLESS) != 0u;
    (void)tb376fc_ipc2_glink_send_rx_done(glink, lcid, iid, reuse);
    if (!reuse) {
        uint32_t newIid = 0u;
        (void)tb376fc_ipc2_glink_post_rx_intent(glink, lcid, 1024u, &newIid);
    }
}

/* Returns true iff the completed RX packet belongs to Audio's GPR channel (sess->gpr_lcid).
 * Side-channel packets (e.g. "PMIC_RTR_ADSP_APPS") are properly RX_DONE'd on their own lcid
 * and forwarded to sess->other_rx_fn so zero BATTMGR packets are ever dropped! */
static bool spfRouteGlinkRxData(
    Tb376fcAudioSpfSession *sess,
    const Tb376fcIpc2GlinkEvent *ev,
    const uint8_t *buf,
    uint32_t len) {
    if (!sess || !sess->glink || !ev) return false;
    Tb376fcIpc2GlinkChannel *ch = spfFindGlinkChByRxCid(sess->glink, ev->cid);
    const uint16_t ackLcid = (ch && ch->lcid != 0u) ? ch->lcid : sess->gpr_lcid;
    if (ev->param2 != 0u) {
        spfSendRxDoneAndRefillForCh(sess->glink, ackLcid, ev->param2);
    }
    if (ch && ch->lcid != 0u && ch->lcid != sess->gpr_lcid) {
        sess->other_rx_packets += 1u;
        if (sess->other_rx_fn) {
            sess->other_rx_fn(sess->other_rx_ctx, ch->lcid, ev->param2, buf, len);
        }
        return false;
    }
    return true;
}

static void spfRecordWrDoneV2(
    Tb376fcAudioSpfSession *sess,
    uint32_t tok,
    uint32_t st,
    uint32_t *outDoneDelta) {
    if (!sess) return;
    if (sess->done_token_floor != 0u &&
        static_cast<int32_t>(tok - sess->done_token_floor) < 0) {
        /* Late pre-flush DONE_V2 already retired by GRAPH_FLUSH; ignore without skewing in_flight. */
        return;
    }
    sess->completed_buffers += 1u;
    sess->last_done_token = tok;
    sess->last_done_status = st;
    if (Tb376fcAudioSpfDiag *d = getSpfDiag(sess)) {
        tb376fc_audio_spf_diag_note_done(d, tok, st);
    }
    if (outDoneDelta) *outDoneDelta += 1u;
}

static void spfTrackGprRxPacket(
    Tb376fcAudioSpfSession *sess,
    const uint8_t *buf,
    uint32_t len,
    uint32_t *outDoneDelta) {
    if (!sess || !buf || len < TB376FC_AUDIO_GPR_HDR_BYTES) return;
    Tb376fcAudioGprHdr h;
    tb376fc_audio_detail::zeroMem(&h, sizeof(h));
    const uint8_t *pl = nullptr;
    uint32_t plen = 0u;
    if (tb376fc_audio_gpr_decode(buf, len, &h, &pl, &plen) != TB376FC_AUDIO_OK) {
        return;
    }
    /* Demux Microphone TX GPR port (0x2002) without disturbing RX playback state */
    if (h.dst_port == TB376FC_AUDIO_GPR_PORT_TX_CLIENT) {
        if (sess->other_rx_fn) {
            sess->other_rx_fn(sess->other_rx_ctx, TB376FC_AUDIO_GPR_TX_SENTINEL_LCID, h.dst_port, buf, len);
        }
        return;
    }
    /* Demux DisplayPort Audio GPR port (0x2005) without disturbing Speaker RX state */
    if (h.dst_port == TB376FC_AUDIO_GPR_PORT_DP_CLIENT) {
        if (sess->other_rx_fn) {
            sess->other_rx_fn(sess->other_rx_ctx, TB376FC_AUDIO_GPR_DP_SENTINEL_LCID, h.dst_port, buf, len);
        }
        return;
    }
    sess->last_rx_opcode = h.opcode;
    sess->last_rx_word0 = (plen >= 4u) ? tb376fc_audio_detail::rdLe32(pl) : 0u;
    sess->last_rx_word1 = (plen >= 8u) ? tb376fc_audio_detail::rdLe32(pl + 4u) : 0u;
    sess->last_rx_plen = plen;
    if (h.opcode == TB376FC_AUDIO_GPR_IBASIC_RSP_RESULT && plen >= 8u) {
        sess->last_rx_status = sess->last_rx_word1;
    }
    if (h.opcode == TB376FC_AUDIO_DATA_RSP_WR_EOS_RENDERED) {
        if (Tb376fcAudioSpfDiag *d = getSpfDiag(sess)) {
            d->eos_rendered_count += 1u;
        }
    }
    uint32_t tok = 0u, st = 0u;
    if (tb376fc_audio_spf_parse_wr_done_v2(buf, len, &tok, &st) == TB376FC_AUDIO_OK) {
        spfRecordWrDoneV2(sess, tok, st, outDoneDelta);
    }
}

static int spfEnsureGlinkRemoteIntent(
    Tb376fcAudioSpfSession *sess,
    uint32_t need_bytes,
    uint32_t max_polls,
    uint32_t poll_delay_us) {
    if (!sess || !sess->glink) return TB376FC_AUDIO_ERR_ARG;
    if (spfHasRemoteIntent(sess->glink, sess->gpr_lcid, need_bytes)) return TB376FC_AUDIO_OK;

    uint8_t drainBuf[512];
    bool reqSent = false;
    const uint32_t lim = (max_polls == 0u) ? 64u : max_polls;
    for (uint32_t i = 0u; i < lim; ++i) {
        tb376fc_audio_detail::audioBindPrivateGlinkRxFifo(sess->glink);
        Tb376fcIpc2GlinkEvent ev;
        tb376fc_audio_detail::zeroMem(&ev, sizeof(ev));
        const int prc = tb376fc_ipc2_glink_poll_rx(sess->glink, drainBuf, sizeof(drainBuf), &ev);
        if (prc == TB376FC_IPC2_OK) {
            sess->rx_events += 1u;
            tb376fc_audio_detail::audioHandleGlinkRxIntentReq(sess->glink, &ev);
            if ((ev.cmd == TB376FC_IPC2_GLINK_CMD_TX_DATA || ev.cmd == TB376FC_IPC2_GLINK_CMD_TX_DATA_CONT) &&
                ev.message_complete) {
                /* Demux side-channels & NEVER drop DONE_V2 while waiting for RX_DONE! */
                if (spfRouteGlinkRxData(sess, &ev, drainBuf, ev.payload_copied)) {
                    spfTrackGprRxPacket(sess, drainBuf, ev.payload_copied, nullptr);
                }
            }
            if (spfHasRemoteIntent(sess->glink, sess->gpr_lcid, need_bytes)) {
                return TB376FC_AUDIO_OK;
            }
            continue;
        }
        if (prc != TB376FC_IPC2_ERR_NOT_FOUND) {
            return tb376fc_audio_detail::mapIpc2Rc(prc);
        }
        if (!reqSent) {
            /* Free one undersized remote_intent slot if all 16 slots are full so a larger RX_INTENT fits. */
            for (uint32_t c = 0u; c < TB376FC_IPC2_GLINK_MAX_CHANNELS; ++c) {
                Tb376fcIpc2GlinkChannel *ch = &sess->glink->channels[c];
                if (!ch->allocated || ch->lcid != sess->gpr_lcid) continue;
                bool hasFree = false;
                uint32_t evict = TB376FC_IPC2_GLINK_MAX_INTENTS;
                for (uint32_t s = 0u; s < TB376FC_IPC2_GLINK_MAX_INTENTS; ++s) {
                    if (!ch->remote_intents[s].in_use) {
                        hasFree = true;
                        break;
                    }
                    if (ch->remote_intents[s].size < need_bytes) {
                        evict = s;
                    }
                }
                if (!hasFree && evict < TB376FC_IPC2_GLINK_MAX_INTENTS) {
                    ch->remote_intents[evict].in_use = false;
                    ch->remote_intents[evict].size = 0u;
                    ch->remote_intents[evict].iid = 0u;
                }
                break;
            }
            const uint32_t reqSz = (need_bytes < 512u) ? 512u : need_bytes;
            const int rrc = tb376fc_ipc2_glink_send_rx_intent_req(sess->glink, sess->gpr_lcid, reqSz);
            if (rrc != TB376FC_IPC2_OK) {
                return tb376fc_audio_detail::mapIpc2Rc(rrc);
            }
            reqSent = true;
        }
        if (sess->ipc_mmio && sess->ipc_mmio->udelay && poll_delay_us > 0u) {
            sess->ipc_mmio->udelay(sess->ipc_mmio->ctx, poll_delay_us);
        }
    }
    return TB376FC_AUDIO_ERR_NOT_READY;
}

static int runSpfCmdSync(
    Tb376fcAudioSpfSession *sess,
    const void *cmd_pkt,
    uint32_t cmd_len,
    uint32_t expected_opcode,
    uint32_t max_polls,
    uint32_t poll_delay_us) {
    if (!sess || !sess->glink || !cmd_pkt || cmd_len == 0u) return TB376FC_AUDIO_ERR_ARG;
    int rc = spfEnsureGlinkRemoteIntent(sess, cmd_len, (max_polls > 256u) ? 256u : max_polls, poll_delay_us);
    if (rc != TB376FC_AUDIO_OK) {
        sess->last_tx_rc = rc;
        return rc;
    }
    rc = tb376fc_audio_detail::mapIpc2Rc(
        tb376fc_ipc2_glink_send_tx_data(sess->glink, sess->gpr_lcid, cmd_pkt, cmd_len, 0u));
    sess->last_tx_rc = rc;
    if (rc != TB376FC_AUDIO_OK) return rc;
    sess->tx_pkts += 1u;

    const uint32_t lim = (max_polls == 0u) ? 128u : max_polls;
    uint8_t rxBuf[512];
    for (uint32_t i = 0u; i < lim; ++i) {
        tb376fc_audio_detail::audioBindPrivateGlinkRxFifo(sess->glink);
        Tb376fcIpc2GlinkEvent ev;
        tb376fc_audio_detail::zeroMem(&ev, sizeof(ev));
        const int prc = tb376fc_ipc2_glink_poll_rx(sess->glink, rxBuf, sizeof(rxBuf), &ev);
        if (prc == TB376FC_IPC2_ERR_NOT_FOUND) {
            if (sess->ipc_mmio && sess->ipc_mmio->udelay && poll_delay_us > 0u) {
                sess->ipc_mmio->udelay(sess->ipc_mmio->ctx, poll_delay_us);
            }
            continue;
        }
        if (prc != TB376FC_IPC2_OK) return tb376fc_audio_detail::mapIpc2Rc(prc);
        sess->rx_events += 1u;
        tb376fc_audio_detail::audioHandleGlinkRxIntentReq(sess->glink, &ev);
        if ((ev.cmd == TB376FC_IPC2_GLINK_CMD_TX_DATA || ev.cmd == TB376FC_IPC2_GLINK_CMD_TX_DATA_CONT) &&
            ev.message_complete) {
            if (!spfRouteGlinkRxData(sess, &ev, rxBuf, ev.payload_copied)) {
                continue;
            }
            if (ev.payload_copied < TB376FC_AUDIO_GPR_HDR_BYTES) {
                continue;
            }
            Tb376fcAudioGprHdr h;
            tb376fc_audio_detail::zeroMem(&h, sizeof(h));
            const uint8_t *pl = nullptr;
            uint32_t plen = 0u;
            if (tb376fc_audio_gpr_decode(rxBuf, ev.payload_copied, &h, &pl, &plen) != TB376FC_AUDIO_OK) {
                continue;
            }
            /* Preserve Microphone TX GPR port (0x2002) replies during RX sync commands */
            if (h.dst_port == TB376FC_AUDIO_GPR_PORT_TX_CLIENT) {
                if (sess->other_rx_fn) {
                    sess->other_rx_fn(sess->other_rx_ctx, TB376FC_AUDIO_GPR_TX_SENTINEL_LCID, h.dst_port, rxBuf, ev.payload_copied);
                }
                continue;
            }
            /* Preserve DisplayPort Audio GPR port (0x2005) replies during Speaker sync commands */
            if (h.dst_port == TB376FC_AUDIO_GPR_PORT_DP_CLIENT) {
                if (sess->other_rx_fn) {
                    sess->other_rx_fn(sess->other_rx_ctx, TB376FC_AUDIO_GPR_DP_SENTINEL_LCID, h.dst_port, rxBuf, ev.payload_copied);
                }
                continue;
            }
            sess->last_rx_opcode = h.opcode;
            sess->last_rx_word0 = (plen >= 4u) ? tb376fc_audio_detail::rdLe32(pl) : 0u;
            sess->last_rx_word1 = (plen >= 8u) ? tb376fc_audio_detail::rdLe32(pl + 4u) : 0u;
            sess->last_rx_plen = plen;
            if (h.opcode == TB376FC_AUDIO_DATA_RSP_WR_EOS_RENDERED) {
                if (Tb376fcAudioSpfDiag *d = getSpfDiag(sess)) {
                    d->eos_rendered_count += 1u;
                }
                continue;
            }
            uint32_t asyncTok = 0u, asyncSt = 0u;
            if (tb376fc_audio_spf_parse_wr_done_v2(rxBuf, ev.payload_copied, &asyncTok, &asyncSt) == TB376FC_AUDIO_OK) {
                spfRecordWrDoneV2(sess, asyncTok, asyncSt, nullptr);
                continue;
            }
            if (expected_opcode == TB376FC_AUDIO_APM_RSP_GET_SPF_STATE && h.opcode == expected_opcode) {
                uint32_t spfSt = 0u;
                rc = tb376fc_audio_spf_parse_state_rsp(rxBuf, ev.payload_copied, &spfSt);
                if (rc != TB376FC_AUDIO_OK) return rc;
                sess->spf_state_val = spfSt;
                sess->last_rx_status = spfSt;
                return (spfSt != 0u) ? TB376FC_AUDIO_OK : TB376FC_AUDIO_ERR_SPF_STATE;
            }
            if (expected_opcode == TB376FC_AUDIO_APM_RSP_SHMEM_MAP_REGIONS && h.opcode == expected_opcode) {
                return tb376fc_audio_spf_parse_shmem_map_rsp(rxBuf, ev.payload_copied, &sess->mem_map_handle);
            }
            if ((expected_opcode == TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC &&
                 h.opcode == TB376FC_AUDIO_PRM_RSP_REQUEST_HW_RSC) ||
                (expected_opcode == TB376FC_AUDIO_PRM_CMD_RELEASE_HW_RSC &&
                 h.opcode == TB376FC_AUDIO_PRM_RSP_RELEASE_HW_RSC)) {
                /* Silicon + Linux q6prm.c prm_callback: struct gpr_ibasic_rsp_result_t
                 * has param_id at +0 (e.g. 0x08001032) and status at +4 (0 = OK)! */
                const uint32_t prmSt = (plen >= 8u)
                    ? tb376fc_audio_detail::rdLe32(pl + 4u)
                    : ((plen >= 4u) ? tb376fc_audio_detail::rdLe32(pl) : 0u);
                sess->last_rx_status = prmSt;
                return (prmSt == 0u) ? TB376FC_AUDIO_OK : TB376FC_AUDIO_ERR_SPF_STATE;
            }
            if (h.opcode == TB376FC_AUDIO_GPR_IBASIC_RSP_RESULT) {
                uint32_t cmdOp = 0u, cmdSt = 0u;
                rc = tb376fc_audio_spf_parse_basic_rsp(rxBuf, ev.payload_copied, &cmdOp, &cmdSt);
                if (rc != TB376FC_AUDIO_OK) return rc;
                sess->last_rx_status = cmdSt;
                if (cmdOp == expected_opcode ||
                    (expected_opcode == TB376FC_AUDIO_APM_RSP_SHMEM_MAP_REGIONS &&
                     cmdOp == TB376FC_AUDIO_APM_CMD_SHMEM_MAP_REGIONS) ||
                    (expected_opcode == TB376FC_AUDIO_APM_RSP_GET_SPF_STATE &&
                     cmdOp == TB376FC_AUDIO_APM_CMD_GET_SPF_STATE)) {
                    return (cmdSt == 0u) ? TB376FC_AUDIO_OK : TB376FC_AUDIO_ERR_SPF_STATE;
                }
            }
        }
    }
    return TB376FC_AUDIO_ERR_TIMEOUT;
}

}  // namespace

extern "C" int tb376fc_audio_spf_session_init(
    Tb376fcAudioSpfSession *sess,
    Tb376fcIpc2GlinkTransport *glink,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    uint16_t gpr_lcid) {
    if (!sess || !glink || gpr_lcid == 0u) return TB376FC_AUDIO_ERR_ARG;
    tb376fc_audio_detail::zeroMem(sess, sizeof(*sess));
    sess->state = TB376FC_AUDIO_SPF_IDLE;
    sess->glink = glink;
    sess->ipc_mmio = ipc_mmio;
    sess->gpr_lcid = gpr_lcid;
    sess->apm_port = TB376FC_AUDIO_GPR_PORT_APM_PRIMARY;
    sess->prm_port = TB376FC_AUDIO_GPR_PORT_PRM_PRIMARY;
    sess->src_port = TB376FC_AUDIO_GPR_PORT_APPS_CLIENT;
    sess->next_token = 1u;
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_spf_session_map_dma(
    Tb376fcAudioSpfSession *sess,
    Tb376fcIpc2SmmuDomain *lpass_dom,
    const Tb376fcIpc2MmioOps *mmio_ops,
    uint64_t high_dram_pa,
    uint32_t dma_bytes) {
    if (!sess || !lpass_dom || dma_bytes == 0u) return TB376FC_AUDIO_ERR_ARG;
    if (tb376fc_audio_is_forbidden_pa(high_dram_pa, dma_bytes)) {
        return TB376FC_AUDIO_ERR_FORBIDDEN_PA;
    }
    uint64_t iova32 = 0ull;
    const int rc = tb376fc_ipc2_smmu_alloc_and_map(
        lpass_dom, mmio_ops, high_dram_pa, dma_bytes, 0x1000ull,
        TB376FC_IPC2_SMMU_PERM_RW, TB376FC_IPC2_SMMU_ATTR_WB, &iova32);
    if (rc != TB376FC_IPC2_OK) return tb376fc_audio_detail::mapIpc2Rc(rc);
    sess->dma_pa = high_dram_pa;
    sess->dma_iova32 = iova32;
    sess->dma_bytes = dma_bytes;
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_spf_session_open_and_start(
    Tb376fcAudioSpfSession *sess,
    uint32_t max_polls,
    uint32_t poll_delay_us) {
    if (!sess || sess->dma_iova32 == 0ull || sess->dma_bytes == 0u) return TB376FC_AUDIO_ERR_ARG;
    uint8_t pkt[512];
    uint32_t len = 0u;
    int rc = TB376FC_AUDIO_ERR_TIMEOUT;

    /* 1. APM_CMD_GET_SPF_STATE: exact spf_core_dlkm.ko wire packet (src=0x3 spf_core, dst=0x1 APM)! */
    sess->last_step = 1u;
    sess->apm_port = TB376FC_AUDIO_GPR_PORT_APM_PRIMARY;
    for (uint32_t retry = 0u; retry < TB376FC_AUDIO_SPF_GET_STATE_MAX_RETRIES; ++retry) {
        rc = tb376fc_audio_spf_build_get_state(
            TB376FC_AUDIO_GPR_PORT_APM_PRIMARY, TB376FC_AUDIO_GPR_PORT_SPF_CORE,
            sess->next_token++, pkt, sizeof(pkt), &len);
        if (rc != TB376FC_AUDIO_OK) return rc;
        const uint32_t probe_polls = tb376fc_audio_spf_get_state_probe_polls(
            max_polls, retry, TB376FC_AUDIO_SPF_GET_STATE_MAX_RETRIES);
        rc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_RSP_GET_SPF_STATE, probe_polls, poll_delay_us);
        if (rc == TB376FC_AUDIO_OK) break;
        if (tb376fc_audio_spf_get_state_should_retry(
                rc, sess->spf_state_val, retry, TB376FC_AUDIO_SPF_GET_STATE_MAX_RETRIES)) {
            /* Match spf_core_is_apm_ready:0xf0: sleep 50ms while SPF/APM finishes GPR registration */
            if (sess->ipc_mmio && sess->ipc_mmio->udelay) {
                sess->ipc_mmio->udelay(sess->ipc_mmio->ctx, 50000u);
            }
            continue;
        }
        break;
    }
    if (rc != TB376FC_AUDIO_OK) return rc;
    sess->state = TB376FC_AUDIO_SPF_READY;
    tb376fc_audio_spf_state = static_cast<uint32_t>(sess->state);

    /* 2. PRM LPASS_CORE HW vote: dst=0x2 (PRM_MODULE_INSTANCE_ID), src=0x7 (DT q6prm reg=7) */
    sess->last_step = 2u;
    sess->prm_port = TB376FC_AUDIO_GPR_PORT_PRM_PRIMARY;
    rc = tb376fc_audio_spf_build_prm_lpass_core(
        sess->prm_port, TB376FC_AUDIO_GPR_PORT_Q6PRM, sess->next_token++, true, pkt, sizeof(pkt), &len);
    if (rc == TB376FC_AUDIO_OK) {
        rc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC, max_polls, poll_delay_us);
    }
    if (rc == TB376FC_AUDIO_ERR_SPF_STATE) {
        /* Fallback to PARAM_ID_RSC_HW_CORE (0x08001032, hw_core_id=1 LPASS_CORE) */
        rc = tb376fc_audio_spf_build_prm_hw_core(
            sess->prm_port, TB376FC_AUDIO_GPR_PORT_Q6PRM, sess->next_token++, 1u, true, pkt, sizeof(pkt), &len);
        if (rc == TB376FC_AUDIO_OK) {
            rc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC, max_polls, poll_delay_us);
        }
    }
    if (rc != TB376FC_AUDIO_OK) return rc;

    /* 3. Best-effort PRM LPASS_AUDIO HW vote (hw_core_id=2) + live Android 16 PRM 0x08001a6e (val=1)! */
    sess->last_step = 3u;
    sess->hw_core2_rc = TB376FC_AUDIO_ERR_NOT_READY;
    sess->hw_core2_status = 0xffffffffu;
    if (tb376fc_audio_spf_build_prm_hw_core(
            sess->prm_port, TB376FC_AUDIO_GPR_PORT_Q6PRM, sess->next_token++, 2u, true, pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK) {
        sess->hw_core2_rc = runSpfCmdSync(
            sess, pkt, len, TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC,
            (max_polls > 250u) ? 250u : max_polls, poll_delay_us);
        sess->hw_core2_status = sess->last_rx_status;
    }
    sess->hw_core_a6e_rc = TB376FC_AUDIO_ERR_NOT_READY;
    sess->hw_core_a6e_status = 0xffffffffu;
    sess->hw_core_a6e_voted = false;
    if (buildPrmHwCoreA6eTlv(
            sess->prm_port, TB376FC_AUDIO_GPR_PORT_Q6PRM, sess->next_token++, true, pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK) {
        sess->hw_core_a6e_rc = runSpfCmdSync(
            sess, pkt, len, TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC,
            (max_polls > 250u) ? 250u : max_polls, poll_delay_us);
        sess->hw_core_a6e_status = sess->last_rx_status;
        if (sess->hw_core_a6e_rc == TB376FC_AUDIO_OK) {
            sess->hw_core_a6e_voted = true;
        }
    }
    /* 3c. Mux LPI_TLMM quin_tdm GPIO 6..9 BEFORE PRM_CLK & GRAPH_OPEN (exact Android order). */
    if (sess->lpi_mux_hook) {
        (void)sess->lpi_mux_hook(sess->lpi_mux_ctx);
    }

    /* 4. Silicon-verified LPAIF_VA_CORE (0x307) + QUIN_TDM_IBIT (0x208)
     *    are required for TDM_SINK (0x49ee) GRAPH_START! Vote both cleanly before GRAPH_OPEN. */
    sess->last_step = 4u;
    sess->prm_va_core_clk_voted = false;
    sess->prm_tdm_clk_voted = false;
    if (tb376fc_audio_spf_build_prm_clk_req(
            sess->prm_port, TB376FC_AUDIO_GPR_PORT_Q6PRM, sess->next_token++,
            TB376FC_AUDIO_CLK_ID_LPAIF_VA_CORE, TB376FC_AUDIO_VA_CORE_CLK_HZ,
            true, pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK &&
        runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC,
                      (max_polls > 250u) ? 250u : max_polls, poll_delay_us) == TB376FC_AUDIO_OK) {
        sess->prm_va_core_clk_voted = true;
    }
    if (tb376fc_audio_spf_build_prm_clk_req(
            sess->prm_port, TB376FC_AUDIO_GPR_PORT_Q6PRM, sess->next_token++,
            TB376FC_AUDIO_CLK_ID_QUIN_TDM_IBIT, TB376FC_AUDIO_TDM_BITCLK_HZ,
            true, pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK &&
        runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_PRM_CMD_REQUEST_HW_RSC,
                      (max_polls > 250u) ? 250u : max_polls, poll_delay_us) == TB376FC_AUDIO_OK) {
        sess->prm_tdm_clk_voted = true;
    }
    sess->state = TB376FC_AUDIO_SPF_CLK_READY;
    tb376fc_audio_spf_state = static_cast<uint32_t>(sess->state);

    /* 5. Map 32-bit lpass_qtb CB11 DMA region into ADSP SPF with MANDATORY DT smmu-sid-mask MSW=0x1!
     *    running.dts: qcom,smmu-sid-mask=<0x00 0x0f>, iommus=<0x1001 0x80, 0x1041 0x20>.
     *    NEVER pass msw=0 (routes as SID 0x1000 -> unmapped/TZ 0x80000000 -> GFSR/XPU reset!). */
    sess->last_step = 5u;
    const uint32_t sidMsw = TB376FC_AUDIO_SMMU_LPASS_SID_MSW;
    sess->shm_addr_msw_used = sidMsw;
    rc = tb376fc_audio_spf_build_shmem_map_ex(
        sess->apm_port, sess->src_port, sess->next_token++,
        sess->dma_iova32, sidMsw, sess->dma_bytes, pkt, sizeof(pkt), &len);
    if (rc == TB376FC_AUDIO_OK) {
        rc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_RSP_SHMEM_MAP_REGIONS, max_polls, poll_delay_us);
    }
    if (rc != TB376FC_AUDIO_OK || sess->mem_map_handle == 0u) {
        return (rc != TB376FC_AUDIO_OK) ? rc : TB376FC_AUDIO_ERR_SPF_STATE;
    }
    sess->shm_offset_mode = true;
    sess->state = TB376FC_AUDIO_SPF_SHMEM_MAPPED;

    /* 6..7. Factory QRD_tuna1_acdb_cal.acdb 2-Subgraph GRAPH_OPEN (both <= 512B default GLINK intent!):
     *       #1: SG_DEV (0xb0000002) + CONT_DEV (0xe0000002, 7 props) + TDM_SINK (0x49ee) [312B]
     *       #2: SG_STR (0xb0000110) + CONT_STR (0xe000016f, 7 props) + WR_EP/PCM_CNV + CONN [400B] */
    sess->last_step = 6u;
    if ((rc = buildGraphOpenDevTlv(
             sess->apm_port, sess->src_port, sess->next_token++, pkt, sizeof(pkt), &len)) != TB376FC_AUDIO_OK ||
        (rc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_OPEN, max_polls, poll_delay_us)) != TB376FC_AUDIO_OK) {
        return rc;
    }
    sess->last_step = 7u;
    if ((rc = buildGraphOpenStreamTlv(
             sess->apm_port, sess->src_port, sess->next_token++, pkt, sizeof(pkt), &len)) != TB376FC_AUDIO_OK ||
        (rc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_OPEN, max_polls, poll_delay_us)) != TB376FC_AUDIO_OK) {
        return rc;
    }
    sess->state = TB376FC_AUDIO_SPF_OPENED;

    /* 8. APM_CMD_SET_CFG: PCM_CNV (0x4705) + 5 factory TDM_SINK (0x49ee) ACDB TLVs */
    sess->last_step = 8u;
    if ((rc = tb376fc_audio_spf_build_tdm_set_cfg_tlv(
             sess->apm_port, sess->src_port, sess->next_token++, pkt, sizeof(pkt), &len)) != TB376FC_AUDIO_OK ||
        (rc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_SET_CFG, max_polls, poll_delay_us)) != TB376FC_AUDIO_OK) {
        return rc;
    }
    /* 8b. Best-effort WR_SH_MEM_EP (0x4702) PARAM_ID_MEDIA_FORMAT (0x0800100c) per factory ACDB. */
    sess->wr_mf_cfg_rc = TB376FC_AUDIO_ERR_NOT_READY;
    sess->wr_mf_cfg_status = 0xffffffffu;
    if (buildWrEpMediaFmtSetCfgTlv(
            sess->apm_port, sess->src_port, sess->next_token++, pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK) {
        sess->wr_mf_cfg_rc = runSpfCmdSync(
            sess, pkt, len, TB376FC_AUDIO_APM_CMD_SET_CFG,
            (max_polls > 250u) ? 250u : max_polls, poll_delay_us);
        sess->wr_mf_cfg_status = sess->last_rx_status;
    }
    sess->state = TB376FC_AUDIO_SPF_CONFIGURED;

    /* 9. APM_CMD_GRAPH_PREPARE for both subgraphs {SG_DEV, SG_STR} */
    sess->last_step = 9u;
    if ((rc = buildGraphCmd2(
             sess->apm_port, sess->src_port, sess->next_token++, TB376FC_AUDIO_APM_CMD_GRAPH_PREPARE,
             TB376FC_AUDIO_SG_ID_TDM_DEV, TB376FC_AUDIO_SG_ID_PLAYBACK,
             pkt, sizeof(pkt), &len)) != TB376FC_AUDIO_OK ||
        (rc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_PREPARE, max_polls, poll_delay_us)) != TB376FC_AUDIO_OK) {
        return rc;
    }
    sess->state = TB376FC_AUDIO_SPF_PREPARED;

    /* 10..11. Try unified 2-SG GRAPH_START({SG_DEV, SG_STR}) first (matches libar-gsl.so:0x20a34).
     *         Always record sg_start_err0_rc/status on any first-attempt failure so silicon X-ray is 100%! */
    sess->last_step = 10u;
    sess->start_probe_bits = 0u;
    sess->sg_start_err0_rc = TB376FC_AUDIO_OK;
    sess->sg_start_err0_status = 0u;
    if ((rc = buildGraphCmd2(
             sess->apm_port, sess->src_port, sess->next_token++, TB376FC_AUDIO_APM_CMD_GRAPH_START,
             TB376FC_AUDIO_SG_ID_TDM_DEV, TB376FC_AUDIO_SG_ID_PLAYBACK,
             pkt, sizeof(pkt), &len)) != TB376FC_AUDIO_OK) {
        return rc;
    }
    rc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_START, max_polls, poll_delay_us);
    if (rc == TB376FC_AUDIO_OK) {
        sess->start_probe_bits = 0x23u; /* Unified 2-SG GRAPH_START PASS on first try! */
    } else if (rc == TB376FC_AUDIO_ERR_SPF_STATE) {
        sess->sg_start_err0_rc = rc;
        sess->sg_start_err0_status = sess->last_rx_status;
        sess->last_step = 11u;
        int s1 = tb376fc_audio_spf_build_graph_cmd(
            sess->apm_port, sess->src_port, sess->next_token++,
            TB376FC_AUDIO_APM_CMD_GRAPH_START, TB376FC_AUDIO_SG_ID_PLAYBACK,
            pkt, sizeof(pkt), &len);
        if (s1 == TB376FC_AUDIO_OK) {
            s1 = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_START, max_polls, poll_delay_us);
        }
        if (s1 == TB376FC_AUDIO_OK) {
            sess->start_probe_bits |= 0x02u;
        }
        int s2 = tb376fc_audio_spf_build_graph_cmd(
            sess->apm_port, sess->src_port, sess->next_token++,
            TB376FC_AUDIO_APM_CMD_GRAPH_START, TB376FC_AUDIO_SG_ID_TDM_DEV,
            pkt, sizeof(pkt), &len);
        if (s2 == TB376FC_AUDIO_OK) {
            s2 = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_START, max_polls, poll_delay_us);
        }
        if (s2 == TB376FC_AUDIO_OK) {
            sess->start_probe_bits |= 0x11u;
        }
        if (s1 == TB376FC_AUDIO_OK && s2 == TB376FC_AUDIO_OK) {
            rc = TB376FC_AUDIO_OK;
        } else {
            return (s1 != TB376FC_AUDIO_OK) ? s1 : s2;
        }
    } else {
        return rc;
    }

    /* 12. Send DATA_CMD_WR_SH_MEM_EP_MEDIA_FMT (0x04001001) on data path AFTER GRAPH_START
     *     (matches libar-gsl.so:0x36cfc gsl_dp_write_shmem -> IBASIC_RSP_RESULT 0x04001001)! */
    sess->last_step = 12u;
    sess->wr_mf_cmd_rc = TB376FC_AUDIO_ERR_NOT_READY;
    sess->wr_mf_cmd_status = 0xffffffffu;
    if (tb376fc_audio_spf_build_wr_media_fmt(
            sess->src_port, TB376FC_AUDIO_IID_WR_EP, sess->next_token++,
            pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK) {
        sess->wr_mf_cmd_rc = runSpfCmdSync(
            sess, pkt, len, TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_MEDIA_FMT,
            (max_polls > 250u) ? 250u : max_polls, poll_delay_us);
        sess->wr_mf_cmd_status = sess->last_rx_status;
    }
    sess->media_fmt_sent = true;
    sess->state = TB376FC_AUDIO_SPF_STARTED;
    tb376fc_audio_spf_state = static_cast<uint32_t>(sess->state);
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_spf_session_submit_period(
    Tb376fcAudioSpfSession *sess,
    uint32_t offset_bytes,
    uint32_t period_bytes,
    uint64_t ts_us,
    uint32_t *out_token) {
    if (!sess || sess->state != TB376FC_AUDIO_SPF_STARTED || sess->mem_map_handle == 0u ||
        period_bytes == 0u || offset_bytes > sess->dma_bytes || period_bytes > sess->dma_bytes - offset_bytes) {
        return TB376FC_AUDIO_ERR_BOUNDS;
    }
    uint8_t pkt[96];
    uint32_t len = 0u;
    const uint32_t tok = sess->next_token++;
    /* Live Android 16 (trace.txt): in OFFSET mode (property_flag=4), pass (offset_bytes, 0u)! */
    const uint64_t bufAddrLsw = sess->shm_offset_mode
        ? static_cast<uint64_t>(offset_bytes)
        : (sess->dma_iova32 + offset_bytes);
    const uint32_t bufAddrMsw = sess->shm_offset_mode ? 0u : sess->shm_addr_msw_used;
    int rc = buildWrShmemV2Impl(
        sess->src_port, TB376FC_AUDIO_IID_WR_EP, tok, sess->mem_map_handle,
        bufAddrLsw, bufAddrMsw, period_bytes, ts_us, pkt, sizeof(pkt), &len);
    if (rc != TB376FC_AUDIO_OK) return rc;
    rc = spfEnsureGlinkRemoteIntent(sess, len, 32u, 200u);
    if (rc != TB376FC_AUDIO_OK) {
        sess->last_tx_rc = rc;
        return rc;
    }
    rc = tb376fc_audio_detail::mapIpc2Rc(
        tb376fc_ipc2_glink_send_tx_data(sess->glink, sess->gpr_lcid, pkt, len, 0u));
    sess->last_tx_rc = rc;
    if (rc == TB376FC_AUDIO_OK) {
        sess->tx_pkts += 1u;
        sess->submitted_buffers += 1u;
        if (Tb376fcAudioSpfDiag *d = getSpfDiag(sess)) {
            tb376fc_audio_spf_diag_note_submit(d, tok);
        }
        const uint32_t inFlight = tb376fc_audio_pump_in_flight(sess);
        if (inFlight > sess->max_in_flight) sess->max_in_flight = inFlight;
        if (out_token) *out_token = tok;
    }
    return rc;
}

extern "C" int tb376fc_audio_spf_session_poll_done(
    Tb376fcAudioSpfSession *sess,
    uint32_t *out_completed_delta) {
    if (out_completed_delta) *out_completed_delta = 0u;
    if (!sess || !sess->glink) return TB376FC_AUDIO_ERR_ARG;
    uint32_t delta = 0u;
    uint8_t rxBuf[512];
    for (uint32_t step = 0u; step < 64u; ++step) {
        tb376fc_audio_detail::audioBindPrivateGlinkRxFifo(sess->glink);
        Tb376fcIpc2GlinkEvent ev;
        tb376fc_audio_detail::zeroMem(&ev, sizeof(ev));
        const int prc = tb376fc_ipc2_glink_poll_rx(sess->glink, rxBuf, sizeof(rxBuf), &ev);
        if (prc == TB376FC_IPC2_ERR_NOT_FOUND) break;
        if (prc != TB376FC_IPC2_OK) return tb376fc_audio_detail::mapIpc2Rc(prc);
        sess->rx_events += 1u;
        tb376fc_audio_detail::audioHandleGlinkRxIntentReq(sess->glink, &ev);
        if ((ev.cmd == TB376FC_IPC2_GLINK_CMD_TX_DATA || ev.cmd == TB376FC_IPC2_GLINK_CMD_TX_DATA_CONT) &&
            ev.message_complete) {
            if (spfRouteGlinkRxData(sess, &ev, rxBuf, ev.payload_copied)) {
                spfTrackGprRxPacket(sess, rxBuf, ev.payload_copied, &delta);
            }
        }
    }
    if (out_completed_delta) *out_completed_delta = delta;
    return TB376FC_AUDIO_OK;
}

extern "C" uint32_t tb376fc_audio_pump_in_flight(const Tb376fcAudioSpfSession *sess) {
    if (!sess || sess->submitted_buffers <= sess->completed_buffers) return 0u;
    return sess->submitted_buffers - sess->completed_buffers;
}

extern "C" int tb376fc_audio_pump_init(
    Tb376fcAudioPumpState *pump,
    uint32_t target_in_flight,
    uint32_t dma_slots,
    uint32_t period_frames) {
    if (!pump || dma_slots == 0u || period_frames == 0u) return TB376FC_AUDIO_ERR_ARG;
    tb376fc_audio_detail::zeroMem(pump, sizeof(*pump));
    uint32_t tgt = (target_in_flight == 0u) ? TB376FC_AUDIO_PREFILL_PERIODS : target_in_flight;
    if (tgt > dma_slots) tgt = dma_slots;
    pump->target_in_flight = tgt;
    pump->dma_slots = dma_slots;
    pump->period_frames = period_frames;
    pump->period_bytes = period_frames * TB376FC_AUDIO_FRAME_BYTES_TDM32;
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_pump_step(
    Tb376fcAudioPumpState *pump,
    Tb376fcAudioSpfSession *sess,
    void *dma_va,
    uint64_t dma_pa,
    Tb376fcAudioPumpRenderFn render_fn,
    void *render_ctx,
    int32_t *scratch_period_buf,
    uint32_t *out_submitted_now) {
    if (out_submitted_now) *out_submitted_now = 0u;
    if (!pump || !sess || !dma_va || !render_fn || !scratch_period_buf ||
        pump->dma_slots == 0u || pump->period_bytes == 0u) {
        return TB376FC_AUDIO_ERR_ARG;
    }
    if (static_cast<uint64_t>(pump->dma_slots) * static_cast<uint64_t>(pump->period_bytes) > sess->dma_bytes) {
        return TB376FC_AUDIO_ERR_BOUNDS;
    }

    uint32_t doneDelta = 0u;
    int rc = tb376fc_audio_spf_session_poll_done(sess, &doneDelta);
    if (rc != TB376FC_AUDIO_OK) return rc;

    uint32_t inFlight = tb376fc_audio_pump_in_flight(sess);
    if (pump->prefilled && inFlight == 0u) {
        pump->underruns += 1u;
        sess->underrun_events += 1u;
    }

    uint32_t subNow = 0u;
    while (inFlight < pump->target_in_flight) {
        if (!render_fn(render_ctx, scratch_period_buf, pump->period_frames)) {
            break;
        }
        const uint32_t slot = pump->next_slot % pump->dma_slots;
        const uint32_t off = slot * pump->period_bytes;
        uint8_t *dst = static_cast<uint8_t *>(dma_va) + off;
        tb376fc_audio_detail::copyMem(dst, scratch_period_buf, pump->period_bytes);
        if (sess->ipc_mmio && sess->ipc_mmio->cache_clean) {
            sess->ipc_mmio->cache_clean(sess->ipc_mmio->ctx, dst, dma_pa + off, pump->period_bytes);
        }
        if (sess->ipc_mmio && sess->ipc_mmio->dsb) {
            sess->ipc_mmio->dsb(sess->ipc_mmio->ctx);
        }
        uint32_t tok = 0u;
        rc = tb376fc_audio_spf_session_submit_period(sess, off, pump->period_bytes, 0ull, &tok);
        if (rc != TB376FC_AUDIO_OK) {
            if (out_submitted_now) *out_submitted_now = subNow;
            return rc;
        }
        pump->next_slot += 1u;
        pump->periods_submitted += 1u;
        subNow += 1u;
        inFlight = tb376fc_audio_pump_in_flight(sess);
        if (inFlight > pump->max_in_flight) pump->max_in_flight = inFlight;
    }
    if (inFlight >= pump->target_in_flight) {
        pump->prefilled = true;
    }
    if (out_submitted_now) *out_submitted_now = subNow;
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_spf_session_stop_and_close(
    Tb376fcAudioSpfSession *sess,
    Tb376fcIpc2SmmuDomain *lpass_dom,
    const Tb376fcIpc2MmioOps *mmio_ops,
    uint32_t max_polls,
    uint32_t poll_delay_us) {
    if (!sess) return TB376FC_AUDIO_ERR_ARG;
    uint8_t pkt[128];
    uint32_t len = 0u;

    if (sess->state == TB376FC_AUDIO_SPF_STARTED) {
        if (buildGraphCmd2(
                sess->apm_port, sess->src_port, sess->next_token++, TB376FC_AUDIO_APM_CMD_GRAPH_STOP,
                TB376FC_AUDIO_SG_ID_PLAYBACK, TB376FC_AUDIO_SG_ID_TDM_DEV,
                pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK) {
            (void)runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_STOP, max_polls, poll_delay_us);
        }
        sess->state = TB376FC_AUDIO_SPF_STOPPED;
    }
    if (sess->state >= TB376FC_AUDIO_SPF_OPENED) {
        if (buildGraphCmd2(
                sess->apm_port, sess->src_port, sess->next_token++, TB376FC_AUDIO_APM_CMD_GRAPH_CLOSE,
                TB376FC_AUDIO_SG_ID_PLAYBACK, TB376FC_AUDIO_SG_ID_TDM_DEV,
                pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK) {
            (void)runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_CLOSE, max_polls, poll_delay_us);
        }
    }
    if (sess->mem_map_handle != 0u) {
        if (tb376fc_audio_spf_build_shmem_unmap(
                sess->apm_port, sess->src_port, sess->next_token++,
                sess->mem_map_handle, pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK) {
            (void)runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_SHMEM_UNMAP_REGIONS, max_polls, poll_delay_us);
        }
        sess->mem_map_handle = 0u;
    }
    if (sess->state >= TB376FC_AUDIO_SPF_CLK_READY) {
        if (sess->prm_tdm_clk_voted &&
            tb376fc_audio_spf_build_prm_clk_req(
                sess->prm_port, TB376FC_AUDIO_GPR_PORT_Q6PRM, sess->next_token++,
                TB376FC_AUDIO_CLK_ID_QUIN_TDM_IBIT, 0u, false, pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK) {
            (void)runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_PRM_CMD_RELEASE_HW_RSC, max_polls, poll_delay_us);
            sess->prm_tdm_clk_voted = false;
        }
        if (sess->prm_va_core_clk_voted &&
            tb376fc_audio_spf_build_prm_clk_req(
                sess->prm_port, TB376FC_AUDIO_GPR_PORT_Q6PRM, sess->next_token++,
                TB376FC_AUDIO_CLK_ID_LPAIF_VA_CORE, 0u, false, pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK) {
            (void)runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_PRM_CMD_RELEASE_HW_RSC, max_polls, poll_delay_us);
            sess->prm_va_core_clk_voted = false;
        }
        if (sess->hw_core_a6e_voted &&
            buildPrmHwCoreA6eTlv(
                sess->prm_port, TB376FC_AUDIO_GPR_PORT_Q6PRM, sess->next_token++, false, pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK) {
            (void)runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_PRM_CMD_RELEASE_HW_RSC, max_polls, poll_delay_us);
            sess->hw_core_a6e_voted = false;
        }
        if (tb376fc_audio_spf_build_prm_lpass_core(
                sess->prm_port, TB376FC_AUDIO_GPR_PORT_Q6PRM, sess->next_token++, false, pkt, sizeof(pkt), &len) == TB376FC_AUDIO_OK) {
            (void)runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_PRM_CMD_RELEASE_HW_RSC, max_polls, poll_delay_us);
        }
    }
    if (lpass_dom && sess->dma_iova32 != 0ull && sess->dma_bytes != 0u) {
        (void)tb376fc_ipc2_smmu_unmap_range(lpass_dom, mmio_ops, sess->dma_iova32, sess->dma_bytes);
        sess->dma_iova32 = 0ull;
    }
    sess->state = TB376FC_AUDIO_SPF_IDLE;
    tb376fc_audio_spf_state = 0u;
    return TB376FC_AUDIO_OK;
}

extern "C" void tb376fc_audio_spf_set_diag(
    const Tb376fcAudioSpfSession *sess,
    Tb376fcAudioSpfDiag *diag) {
    gSpfDiagOwner = diag ? sess : nullptr;
    gSpfDiag = diag;
}

extern "C" int tb376fc_audio_spf_build_wr_eos(
    uint32_t src_port,
    uint32_t dst_ep_port,
    uint32_t token,
    uint32_t eos_policy,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    if (dst_ep_port == 0u || !out_buf || !out_len) return TB376FC_AUDIO_ERR_ARG;
    /* Verified in stock Android libar-gsl.so:0x37114..0x371a8 (gsl_dp_write_send_eos):
     * opcode=0x04001002, 4-byte payload = uint32_t policy (1 = WR_SH_MEM_EP_EOS_POLICY_LAST). */
    uint8_t pl[4];
    tb376fc_audio_detail::wrLe32(pl, eos_policy);
    Tb376fcAudioGprHdr h{};
    h.hdr_words = TB376FC_AUDIO_GPR_HDR_WORDS;
    h.dst_domain = TB376FC_AUDIO_GPR_DOMAIN_ADSP;
    h.src_domain = TB376FC_AUDIO_GPR_DOMAIN_APPS;
    h.dst_port = dst_ep_port;
    h.src_port = src_port;
    h.token = token;
    h.opcode = TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_EOS;
    return tb376fc_audio_gpr_encode(&h, pl, sizeof(pl), out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_build_graph_flush(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t subgraph_id,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len) {
    if (apm_port == 0u || subgraph_id == 0u || !out_buf || !out_len) return TB376FC_AUDIO_ERR_ARG;
    /* Verified in stock Android libar-gsl.so:0x226a4..0x22778 (gsl_graph_flush):
     * opcode=0x01001005, in-band APM TLV miid=1, param=0x08001005 {1, sg_id}. */
    uint8_t tlv[32];
    uint32_t off = 0u;
    const uint32_t sgWords[2] = { 1u, subgraph_id };
    if (!appendTlvWords(tlv, &off, sizeof(tlv), TB376FC_AUDIO_GPR_PORT_APM_PRIMARY,
                        TB376FC_AUDIO_APM_PARAM_SUB_GRAPH_ID_LIST, sgWords, sizeof(sgWords))) {
        return TB376FC_AUDIO_ERR_NO_SPACE;
    }
    return encodeInbandApmCmd(
        apm_port, src_port, token, TB376FC_AUDIO_APM_CMD_GRAPH_FLUSH,
        tlv, off, out_buf, out_cap, out_len);
}

extern "C" int tb376fc_audio_spf_stream_quiesce(
    Tb376fcAudioSpfSession *sess,
    Tb376fcAudioSpfDiag *diag,
    uint32_t max_polls,
    uint32_t poll_delay_us) {
    if (!sess || !sess->glink) return TB376FC_AUDIO_ERR_ARG;
    if (sess->state != TB376FC_AUDIO_SPF_STARTED) {
        return TB376FC_AUDIO_OK;
    }
    uint8_t pkt[128];
    uint32_t len = 0u;

    /* 1. Fire-and-forget DATA_CMD_WR_SH_MEM_EP_EOS (policy=LAST=1) matching libar-gsl.so:0x37338 */
    int eosRc = tb376fc_audio_spf_build_wr_eos(
        sess->src_port, TB376FC_AUDIO_IID_WR_EP, sess->next_token++,
        TB376FC_AUDIO_WR_EOS_POLICY_LAST, pkt, sizeof(pkt), &len);
    if (eosRc == TB376FC_AUDIO_OK) {
        eosRc = spfEnsureGlinkRemoteIntent(sess, len, 32u, poll_delay_us);
        if (eosRc == TB376FC_AUDIO_OK) {
            eosRc = tb376fc_audio_detail::mapIpc2Rc(
                tb376fc_ipc2_glink_send_tx_data(sess->glink, sess->gpr_lcid, pkt, len, 0u));
            if (eosRc == TB376FC_AUDIO_OK) {
                sess->tx_pkts += 1u;
            }
        }
    }
    if (diag) diag->eos_rc = eosRc;

    /* Brief poll to absorb any immediate DONE_V2 / EOS_RENDERED before STOP */
    for (uint32_t i = 0u; i < 4u; ++i) {
        uint32_t doneDelta = 0u;
        (void)tb376fc_audio_spf_session_poll_done(sess, &doneDelta);
        if (sess->ipc_mmio && sess->ipc_mmio->udelay && poll_delay_us > 0u) {
            sess->ipc_mmio->udelay(sess->ipc_mmio->ctx, poll_delay_us);
        }
    }

    /* 2. APM_CMD_GRAPH_STOP: unified 2-SG {SG_PLAYBACK, SG_TDM_DEV} first; fallback to SG_PLAYBACK */
    uint32_t qMode = 1u;
    int stopRc = buildGraphCmd2(
        sess->apm_port, sess->src_port, sess->next_token++, TB376FC_AUDIO_APM_CMD_GRAPH_STOP,
        TB376FC_AUDIO_SG_ID_PLAYBACK, TB376FC_AUDIO_SG_ID_TDM_DEV,
        pkt, sizeof(pkt), &len);
    if (stopRc == TB376FC_AUDIO_OK) {
        stopRc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_STOP, max_polls, poll_delay_us);
    }
    if (stopRc != TB376FC_AUDIO_OK) {
        int strStopRc = tb376fc_audio_spf_build_graph_cmd(
            sess->apm_port, sess->src_port, sess->next_token++,
            TB376FC_AUDIO_APM_CMD_GRAPH_STOP, TB376FC_AUDIO_SG_ID_PLAYBACK,
            pkt, sizeof(pkt), &len);
        if (strStopRc == TB376FC_AUDIO_OK) {
            strStopRc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_STOP, max_polls, poll_delay_us);
        }
        if (strStopRc == TB376FC_AUDIO_OK) {
            stopRc = TB376FC_AUDIO_OK;
            qMode = 2u;
        }
    }
    if (diag) {
        diag->stop_rc = stopRc;
        diag->stop_status = sess->last_rx_status;
    }
    if (stopRc != TB376FC_AUDIO_OK) {
        /* Fail-closed: leave session in STARTED so next playback stream still works seamlessly! */
        if (diag) diag->graph_quiesced = 0u;
        return stopRc;
    }

    /* 3. APM_CMD_GRAPH_FLUSH on flushable stream subgraph SG_PLAYBACK (0xb0000110) */
    int flushRc = tb376fc_audio_spf_build_graph_flush(
        sess->apm_port, sess->src_port, sess->next_token++,
        TB376FC_AUDIO_SG_ID_PLAYBACK, pkt, sizeof(pkt), &len);
    if (flushRc == TB376FC_AUDIO_OK) {
        flushRc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_FLUSH, max_polls, poll_delay_us);
    }
    if (diag) {
        diag->flush_rc = flushRc;
        diag->flush_status = sess->last_rx_status;
    }

    /* Drain any flushed DONE_V2 completions */
    {
        uint32_t doneDelta = 0u;
        (void)tb376fc_audio_spf_session_poll_done(sess, &doneDelta);
    }
    if (flushRc == TB376FC_AUDIO_OK) {
        /* Only snap in-flight to 0 and advance stale DONE_V2 token floor when GRAPH_FLUSH succeeded! */
        if (sess->submitted_buffers > sess->completed_buffers) {
            sess->completed_buffers = sess->submitted_buffers;
        }
        sess->done_token_floor = sess->next_token;
        if (diag) {
            tb376fc_audio_spf_diag_clear_fifo(diag);
        }
    }
    if (diag) {
        diag->graph_quiesced = qMode;
    }
    sess->state = TB376FC_AUDIO_SPF_STOPPED;
    tb376fc_audio_spf_state = static_cast<uint32_t>(sess->state);
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_spf_stream_resume(
    Tb376fcAudioSpfSession *sess,
    Tb376fcAudioSpfDiag *diag,
    uint32_t max_polls,
    uint32_t poll_delay_us) {
    if (!sess || !sess->glink) return TB376FC_AUDIO_ERR_ARG;
    if (sess->state == TB376FC_AUDIO_SPF_STARTED && (!diag || diag->graph_quiesced == 0u)) {
        return TB376FC_AUDIO_OK;
    }
    const uint32_t qMode = (diag && diag->graph_quiesced == 2u) ? 2u : 1u;
    uint8_t pkt[512];
    uint32_t len = 0u;

    /* 1. Re-apply factory TDM_SINK + PCM_CNV SET_CFG in STOPPED state when SG_TDM_DEV stopped */
    int setCfgRc = TB376FC_AUDIO_OK;
    if (qMode == 1u) {
        setCfgRc = tb376fc_audio_spf_build_tdm_set_cfg_tlv(
            sess->apm_port, sess->src_port, sess->next_token++, pkt, sizeof(pkt), &len);
        if (setCfgRc == TB376FC_AUDIO_OK) {
            setCfgRc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_SET_CFG, max_polls, poll_delay_us);
        }
    }
    if (diag) diag->setcfg_rc = setCfgRc;

    /* 2. APM_CMD_GRAPH_PREPARE (STOPPED -> PREPARED) */
    int prepRc = TB376FC_AUDIO_OK;
    if (qMode == 1u) {
        prepRc = buildGraphCmd2(
            sess->apm_port, sess->src_port, sess->next_token++, TB376FC_AUDIO_APM_CMD_GRAPH_PREPARE,
            TB376FC_AUDIO_SG_ID_TDM_DEV, TB376FC_AUDIO_SG_ID_PLAYBACK,
            pkt, sizeof(pkt), &len);
    } else {
        prepRc = tb376fc_audio_spf_build_graph_cmd(
            sess->apm_port, sess->src_port, sess->next_token++,
            TB376FC_AUDIO_APM_CMD_GRAPH_PREPARE, TB376FC_AUDIO_SG_ID_PLAYBACK,
            pkt, sizeof(pkt), &len);
    }
    if (prepRc == TB376FC_AUDIO_OK) {
        prepRc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_PREPARE, max_polls, poll_delay_us);
    }
    if (diag) {
        diag->prep_rc = prepRc;
        diag->prep_status = sess->last_rx_status;
    }

    /* 3. APM_CMD_GRAPH_START (unified 2-SG first with single-SG fallback matching open_and_start!) */
    int startRc = TB376FC_AUDIO_OK;
    if (qMode == 1u) {
        startRc = buildGraphCmd2(
            sess->apm_port, sess->src_port, sess->next_token++, TB376FC_AUDIO_APM_CMD_GRAPH_START,
            TB376FC_AUDIO_SG_ID_TDM_DEV, TB376FC_AUDIO_SG_ID_PLAYBACK,
            pkt, sizeof(pkt), &len);
        if (startRc == TB376FC_AUDIO_OK) {
            startRc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_START, max_polls, poll_delay_us);
        }
        if (startRc == TB376FC_AUDIO_ERR_SPF_STATE) {
            int s1 = tb376fc_audio_spf_build_graph_cmd(
                sess->apm_port, sess->src_port, sess->next_token++,
                TB376FC_AUDIO_APM_CMD_GRAPH_START, TB376FC_AUDIO_SG_ID_PLAYBACK,
                pkt, sizeof(pkt), &len);
            if (s1 == TB376FC_AUDIO_OK) {
                s1 = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_START, max_polls, poll_delay_us);
            }
            int s2 = tb376fc_audio_spf_build_graph_cmd(
                sess->apm_port, sess->src_port, sess->next_token++,
                TB376FC_AUDIO_APM_CMD_GRAPH_START, TB376FC_AUDIO_SG_ID_TDM_DEV,
                pkt, sizeof(pkt), &len);
            if (s2 == TB376FC_AUDIO_OK) {
                s2 = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_START, max_polls, poll_delay_us);
            }
            if (s1 == TB376FC_AUDIO_OK && s2 == TB376FC_AUDIO_OK) {
                startRc = TB376FC_AUDIO_OK;
            }
        }
    } else {
        startRc = tb376fc_audio_spf_build_graph_cmd(
            sess->apm_port, sess->src_port, sess->next_token++,
            TB376FC_AUDIO_APM_CMD_GRAPH_START, TB376FC_AUDIO_SG_ID_PLAYBACK,
            pkt, sizeof(pkt), &len);
        if (startRc == TB376FC_AUDIO_OK) {
            startRc = runSpfCmdSync(sess, pkt, len, TB376FC_AUDIO_APM_CMD_GRAPH_START, max_polls, poll_delay_us);
        }
    }
    if (diag) {
        diag->start_rc = startRc;
        diag->start_status = sess->last_rx_status;
    }
    if (startRc != TB376FC_AUDIO_OK) {
        return startRc;
    }

    /* 4. Fresh DATA_CMD_WR_SH_MEM_EP_MEDIA_FMT (0x04001001) on data path after GRAPH_START */
    int mfRc = tb376fc_audio_spf_build_wr_media_fmt(
        sess->src_port, TB376FC_AUDIO_IID_WR_EP, sess->next_token++,
        pkt, sizeof(pkt), &len);
    if (mfRc == TB376FC_AUDIO_OK) {
        mfRc = runSpfCmdSync(
            sess, pkt, len, TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_MEDIA_FMT,
            (max_polls > 250u) ? 250u : max_polls, poll_delay_us);
    }
    if (diag) {
        diag->mf_rc = mfRc;
        diag->mf_status = sess->last_rx_status;
        diag->graph_quiesced = 0u;
        diag->stream_cycles += 1u;
        tb376fc_audio_spf_diag_clear_fifo(diag);
    }
    sess->media_fmt_sent = true;
    sess->state = TB376FC_AUDIO_SPF_STARTED;
    tb376fc_audio_spf_state = static_cast<uint32_t>(sess->state);
    return TB376FC_AUDIO_OK;
}
