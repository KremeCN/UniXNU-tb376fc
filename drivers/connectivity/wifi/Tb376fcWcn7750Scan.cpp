/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * WCN7750 Wi-Fi — CE SRNG, HTC, WMI Unified TLV & IEEE 802.11 2.4G/5G AP Scan Parser.
 *
 * Verified against stock qca_cld3_wcn7750.ko:
 *   - CE SRNG descriptors (ce_send_nolock_srng, ce_recv_buf_enqueue_srng, ce_completed_recv_next_nolock_srng)
 *   - HTC control handshake (HTC_MSG_READY, CONNECT_SVC 0x0100 & 0x0300, SETUP_COMP_EX)
 *   - WMI TLV commands (WMI_INIT_CMDID, WMI_VDEV_CREATE_CMDID, WMI_START_SCAN_CMDID)
 *   - WMI TLV events (SERVICE_READY, READY, SCAN_EVENT, MGMT_RX_EVENT TAG_MGMT_RX_HDR)
 */

#include "Tb376fcWcn7750Internal.h"

using namespace tb376fc_wifi_priv;

namespace {

static const uint32_t kDefault24g5gFreqs[] = {
    /* 2.4 GHz Ch 1..13 (13 ch — CN set part 1) */
    2412u, 2417u, 2422u, 2427u, 2432u, 2437u, 2442u,
    2447u, 2452u, 2457u, 2462u, 2467u, 2472u,
    /* 5 GHz UNII-1 (36..48), UNII-2A (52..64), UNII-3 (149..165) (13 ch — CN set part 2, total 26 ch = cold_trace L271!) */
    5180u, 5200u, 5220u, 5240u,
    5260u, 5280u, 5300u, 5320u,
    5745u, 5765u, 5785u, 5805u, 5825u,
    /* 5 GHz UNII-2C (100..144) (12 extra global ch -> 38 total) */
    5500u, 5520u, 5540u, 5560u, 5580u, 5600u, 5620u, 5640u, 5660u, 5680u, 5700u, 5720u
};

static const char kHexUpper[16] = {
    '0', '1', '2', '3', '4', '5', '6', '7',
    '8', '9', 'A', 'B', 'C', 'D', 'E', 'F'
};

static const char kHexLower[16] = {
    '0', '1', '2', '3', '4', '5', '6', '7',
    '8', '9', 'a', 'b', 'c', 'd', 'e', 'f'
};

static void appendCh(char *dst, size_t cap, size_t *pos, char c) {
    if (*pos + 1u < cap) {
        dst[*pos] = c;
    }
    *pos += 1u;
}

static void appendStr(char *dst, size_t cap, size_t *pos, const char *s) {
    if (!s) {
        return;
    }
    for (size_t i = 0u; s[i] != '\0'; ++i) {
        appendCh(dst, cap, pos, s[i]);
    }
}

static void appendU32(char *dst, size_t cap, size_t *pos, uint32_t v) {
    char tmp[12];
    size_t n = 0u;
    if (v == 0u) {
        appendCh(dst, cap, pos, '0');
        return;
    }
    while (v > 0u && n < sizeof(tmp)) {
        tmp[n++] = static_cast<char>('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0u) {
        appendCh(dst, cap, pos, tmp[--n]);
    }
}

static void appendI32(char *dst, size_t cap, size_t *pos, int32_t v) {
    if (v < 0) {
        appendCh(dst, cap, pos, '-');
        const uint32_t mag = static_cast<uint32_t>(-(v + 1)) + 1u;
        appendU32(dst, cap, pos, mag);
    } else {
        appendU32(dst, cap, pos, static_cast<uint32_t>(v));
    }
}

static void appendMac(char *dst, size_t cap, size_t *pos, const uint8_t mac[6]) {
    for (size_t i = 0u; i < 6u; ++i) {
        if (i > 0u) {
            appendCh(dst, cap, pos, ':');
        }
        appendCh(dst, cap, pos, kHexLower[(mac[i] >> 4) & 0x0fu]);
        appendCh(dst, cap, pos, kHexLower[mac[i] & 0x0fu]);
    }
}

/* Format raw SSID bytes: valid UTF-8 printable sequences pass through; invalid/ctrl -> \xHH */
static void formatSsidDisplay(
    const uint8_t *raw,
    uint8_t len,
    bool hidden,
    char out_str[TB376FC_WIFI_MAX_SSID_DISPLAY]) {
    if (hidden || len == 0u) {
        static const char kHidden[] = "<hidden>";
        wcnCopy(out_str, kHidden, sizeof(kHidden));
        return;
    }
    size_t outPos = 0u;
    size_t i = 0u;
    while (i < len && outPos + 5u < TB376FC_WIFI_MAX_SSID_DISPLAY) {
        const uint8_t b0 = raw[i];
        if (b0 >= 0x20u && b0 < 0x7fu) {
            out_str[outPos++] = static_cast<char>(b0);
            ++i;
            continue;
        }
        size_t seqLen = 0u;
        uint32_t cp = 0u;
        uint32_t minCp = 0u;
        if ((b0 & 0xe0u) == 0xc0u && i + 2u <= len) {
            seqLen = 2u;
            cp = static_cast<uint32_t>(b0 & 0x1fu);
            minCp = 0x80u;
        } else if ((b0 & 0xf0u) == 0xe0u && i + 3u <= len) {
            seqLen = 3u;
            cp = static_cast<uint32_t>(b0 & 0x0fu);
            minCp = 0x800u;
        } else if ((b0 & 0xf8u) == 0xf0u && i + 4u <= len) {
            seqLen = 4u;
            cp = static_cast<uint32_t>(b0 & 0x07u);
            minCp = 0x10000u;
        }
        bool utf8Ok = (seqLen >= 2u);
        for (size_t k = 1u; utf8Ok && k < seqLen; ++k) {
            const uint8_t bk = raw[i + k];
            if ((bk & 0xc0u) != 0x80u) {
                utf8Ok = false;
            } else {
                cp = (cp << 6) | static_cast<uint32_t>(bk & 0x3fu);
            }
        }
        if (utf8Ok && cp >= minCp && cp <= 0x10ffffu && !(cp >= 0xd800u && cp <= 0xdfffu)) {
            if (outPos + seqLen < TB376FC_WIFI_MAX_SSID_DISPLAY) {
                for (size_t k = 0u; k < seqLen; ++k) {
                    out_str[outPos++] = static_cast<char>(raw[i + k]);
                }
                i += seqLen;
                continue;
            }
        }
        out_str[outPos++] = '\\';
        out_str[outPos++] = 'x';
        out_str[outPos++] = kHexUpper[(b0 >> 4) & 0x0fu];
        out_str[outPos++] = kHexUpper[b0 & 0x0fu];
        ++i;
    }
    out_str[outPos] = '\0';
}

static void parseRsnIe(
    const uint8_t *ie_body,
    uint8_t ie_len,
    Tb376fcWifiSecType *out_sec,
    bool *out_mfpc,
    bool *out_mfpr) {
    *out_sec = TB376FC_WIFI_SEC_WPA2_PSK;
    *out_mfpc = false;
    *out_mfpr = false;
    if (ie_len < 2u || rdLe16(ie_body) != 1u) {
        return;
    }
    size_t p = 2u;
    if (p + 4u > ie_len) {
        return;
    }
    p += 4u; /* group cipher suite */
    if (p + 2u > ie_len) {
        return;
    }
    const uint16_t pwCnt = rdLe16(ie_body + p);
    p += 2u;
    if (p + static_cast<size_t>(pwCnt) * 4u > ie_len) {
        return;
    }
    p += static_cast<size_t>(pwCnt) * 4u;
    if (p + 2u > ie_len) {
        return;
    }
    const uint16_t akmCnt = rdLe16(ie_body + p);
    p += 2u;
    if (p + static_cast<size_t>(akmCnt) * 4u > ie_len) {
        return;
    }
    bool hasPsk = false;
    bool hasSae = false;
    bool hasEap = false;
    bool hasOwe = false;
    for (uint16_t i = 0u; i < akmCnt; ++i) {
        const uint8_t *akm = ie_body + p + static_cast<size_t>(i) * 4u;
        if (akm[0] == 0x00u && akm[1] == 0x0fu && akm[2] == 0xacu) {
            const uint8_t suite = akm[3];
            if (suite == 2u || suite == 4u || suite == 6u) {
                hasPsk = true;
            } else if (suite == 8u || suite == 9u || suite == 24u || suite == 25u) {
                hasSae = true;
            } else if (suite == 1u || suite == 3u || suite == 5u || suite == 11u || suite == 12u) {
                hasEap = true;
            } else if (suite == 18u) {
                hasOwe = true;
            }
        }
    }
    p += static_cast<size_t>(akmCnt) * 4u;
    if (hasPsk && hasSae) {
        *out_sec = TB376FC_WIFI_SEC_WPA2_WPA3;
    } else if (hasSae) {
        *out_sec = TB376FC_WIFI_SEC_WPA3_SAE;
    } else if (hasOwe) {
        *out_sec = TB376FC_WIFI_SEC_OWE;
    } else if (hasEap && !hasPsk) {
        *out_sec = TB376FC_WIFI_SEC_WPA_EAP;
    } else {
        *out_sec = TB376FC_WIFI_SEC_WPA2_PSK;
    }

    if (p + 2u <= ie_len) {
        const uint16_t rsnCap = rdLe16(ie_body + p);
        *out_mfpr = (rsnCap & (1u << 6)) != 0u;
        *out_mfpc = (rsnCap & (1u << 7)) != 0u;
    }
}

}  // namespace

/* ========================================================================== */
/* 1. WCN7750 Static BAR Windowing & CE SRNG Descriptor Packers / Unpacker    */
/* ========================================================================== */

extern "C" uint32_t tb376fc_wifi_bar_window_off(uint32_t target_off) {
    /* Exact qca_cld3_wcn7750.ko: hal_get_window_address_7750 @ 0x4037bc..0x403800 */
    if (target_off < 0x80000u) {
        return target_off;
    }
    const uint32_t win = (target_off >> 19) & 0x3fu;
    const uint32_t low = target_off & 0x7ffffu;
    if (win == 0x37u) {
        return TB376FC_WIFI_BAR_WIN_CE_OFF | low;   /* 0x01b8xxxx -> 0x0010xxxx (CE SRNG) */
    }
    if (win == 0x14u) {
        return TB376FC_WIFI_BAR_WIN_UMAC_OFF | low; /* 0x00a0xxxx -> 0x0008xxxx (UMAC) */
    }
    if (win == 0x02u) {
        return TB376FC_WIFI_BAR_WIN_AUX_OFF | low;  /* 0x0010xxxx -> 0x0018xxxx */
    }
    return target_off;
}

extern "C" void tb376fc_wifi_ce_pack_src_desc(
    uint64_t buf_iova,
    uint16_t nbytes,
    uint16_t meta_data,
    uint8_t out_desc16[16]) {
    if (!out_desc16) {
        return;
    }
    /* Exact qca_cld3_wcn7750.ko: ce_send_nolock_srng @ 0x3fc2e4..0x3fc334:
     *   w0 (+0x00) = buf_iova[31:0]
     *   w1 (+0x04) = (nbytes << 16) | (flags & 0x0a00) | buf_iova[39:32]
     *   w2 (+0x08) = meta_data[15:0]
     *   w3 (+0x0c) = 0
     */
    const uint32_t lo = static_cast<uint32_t>(buf_iova & 0xffffffffu);
    const uint32_t hi = static_cast<uint32_t>((buf_iova >> 32) & 0xffu);
    wrLe32(out_desc16 + 0u, lo);
    wrLe32(out_desc16 + 4u, (static_cast<uint32_t>(nbytes) << 16) | hi);
    wrLe32(out_desc16 + 8u, static_cast<uint32_t>(meta_data));
    wrLe32(out_desc16 + 12u, 0u);
}

extern "C" void tb376fc_wifi_ce_pack_dst_desc(
    uint64_t buf_iova,
    uint8_t out_desc8[8]) {
    if (!out_desc8) {
        return;
    }
    wrLe32(out_desc8 + 0u, static_cast<uint32_t>(buf_iova & 0xffffffffu));
    wrLe32(out_desc8 + 4u, static_cast<uint32_t>((buf_iova >> 32) & 0xffu));
}

extern "C" bool tb376fc_wifi_ce_unpack_dst_status_ex(
    const uint8_t desc16[16],
    uint16_t *out_nbytes,
    uint16_t *out_meta,
    bool *out_gather) {
    if (!desc16) {
        return false;
    }
    /* Exact qca_cld3_wcn7750.ko: ce_completed_recv_next_nolock_srng @ 0x3fcac4, 0x3fcbe0, 0x3fcbec:
     *   nbytes = w0[31:16], gather = w0[9], meta = w1[15:0] */
    const uint32_t w0 = rdLe32(desc16 + 0u);
    const uint32_t w1 = rdLe32(desc16 + 4u);
    const uint16_t nb = static_cast<uint16_t>((w0 >> 16) & 0xffffu);
    if (nb == 0u) {
        if (out_nbytes) *out_nbytes = 0u;
        if (out_meta) *out_meta = 0u;
        if (out_gather) *out_gather = false;
        return false;
    }
    if (out_nbytes) *out_nbytes = nb;
    if (out_meta) *out_meta = static_cast<uint16_t>(w1 & 0xffffu);
    if (out_gather) *out_gather = ((w0 >> 9) & 1u) != 0u;
    return true;
}

extern "C" bool tb376fc_wifi_ce_unpack_dst_status(
    const uint8_t desc16[16],
    uint16_t *out_nbytes,
    uint16_t *out_meta) {
    return tb376fc_wifi_ce_unpack_dst_status_ex(desc16, out_nbytes, out_meta, nullptr);
}

/* ========================================================================== */
/* 2. HTC Control Builders & RX Handler                                       */
/* ========================================================================== */

extern "C" size_t tb376fc_wifi_htc_build_connect_service_ex(
    uint16_t service_id,
    uint8_t conn_flags,
    uint8_t credit_alloc,
    uint8_t *out_pkt,
    size_t out_cap) {
    /* Exact qca_cld3_wcn7750.ko: htc_connect_service @ 0x73640..0x73720:
     *   8B HTC hdr (payLen=8) + 8B body (+0: msg_id=2, +2: svc_id, +4: flags|(cred<<8), +6: meta_len=0) */
    if (!out_pkt || out_cap < 16u) {
        return 0u;
    }
    wcnZero(out_pkt, 16u);
    out_pkt[0] = TB376FC_WIFI_HTC_EP_CTRL;
    out_pkt[1] = 0u;
    wrLe16(out_pkt + 2u, 8u);
    wrLe16(out_pkt + 8u, TB376FC_WIFI_HTC_MSG_CONNECT_SVC);
    wrLe16(out_pkt + 10u, service_id);
    wrLe16(out_pkt + 12u,
             static_cast<uint16_t>(conn_flags) |
             static_cast<uint16_t>(static_cast<uint16_t>(credit_alloc) << 8));
    out_pkt[14] = 0u; /* meta_len = 0 */
    return 16u;
}

extern "C" size_t tb376fc_wifi_htc_build_connect_service(
    uint16_t service_id,
    uint8_t *out_pkt,
    size_t out_cap) {
    uint8_t connFlags = 0u;
    uint8_t creditAlloc = 0u;
    if (service_id == TB376FC_WIFI_HTC_SVC_WMI_CONTROL) {
        creditAlloc = 2u; /* htc_setup_target_buffer_assignments @ 0x6d6c0 */
    } else if (service_id == TB376FC_WIFI_HTC_SVC_HTT_DATA) {
        connFlags = TB376FC_WIFI_HTC_CONN_FLAG_NO_CRED_FC; /* htt_soc_initialize @ 0x886c */
    }
    return tb376fc_wifi_htc_build_connect_service_ex(service_id, connFlags, creditAlloc, out_pkt, out_cap);
}

extern "C" size_t tb376fc_wifi_htc_build_setup_complete_ex(
    uint8_t *out_pkt,
    size_t out_cap) {
    /* Exact qca_cld3_wcn7750.ko: htc_start @ 0x6da10..0x6daf8 + hif_bus_open @ 0x636ec (IPCI=6):
     *   8B HTC hdr (payLen=12) + 12B body (+0: msg_id=5, +4: flags=0, +8: max_bundled=0 on IPCI!) */
    if (!out_pkt || out_cap < 20u) {
        return 0u;
    }
    wcnZero(out_pkt, 20u);
    out_pkt[0] = TB376FC_WIFI_HTC_EP_CTRL;
    out_pkt[1] = 0u;
    wrLe16(out_pkt + 2u, 12u);
    wrLe16(out_pkt + 8u, TB376FC_WIFI_HTC_MSG_SETUP_COMP_EX);
    wrLe32(out_pkt + 12u, 0u);   /* setup_flags = 0 (htc_credit_flow=1) */
    out_pkt[16] = 0u;              /* max_msgs_per_bundled_recv = 0 on QDF_BUS_TYPE_IPCI (6) */
    return 20u;
}

extern "C" int tb376fc_wifi_htc_handle_ctrl_rx(
    Tb376fcWifiWmiCtx *ctx,
    const uint8_t *pkt,
    size_t pkt_len,
    uint16_t expected_service_id) {
    if (!ctx || !pkt || pkt_len < 12u) {
        return TB376FC_WIFI_ERR_FORMAT;
    }
    const uint8_t flags = pkt[1];
    uint16_t payLen = rdLe16(pkt + 2u);
    if (8u + static_cast<size_t>(payLen) > pkt_len) {
        return TB376FC_WIFI_ERR_FORMAT;
    }
    if ((flags & 0x02u) != 0u) { /* HTC_FLAGS_RECV_TRAILER */
        const uint8_t trailerLen = pkt[4];
        if (trailerLen > payLen) {
            return TB376FC_WIFI_ERR_FORMAT;
        }
        payLen = static_cast<uint16_t>(payLen - trailerLen);
    }
    if (payLen < 4u) {
        return TB376FC_WIFI_ERR_FORMAT;
    }
    const uint8_t *body = pkt + 8u;
    const uint16_t msgId = rdLe16(body + 0u);
    if (msgId == TB376FC_WIFI_HTC_MSG_READY ||
        msgId == TB376FC_WIFI_HTC_MSG_READY_EXT) {
        if (payLen < 6u) {
            return TB376FC_WIFI_ERR_FORMAT;
        }
        ctx->htc_credit_count = rdLe16(body + 2u);
        ctx->htc_credit_size = rdLe16(body + 4u);
        ctx->htc_ready = true;
        return TB376FC_WIFI_OK;
    }
    if (msgId == TB376FC_WIFI_HTC_MSG_CONNECT_RESP) {
        if (payLen < 8u) {
            return TB376FC_WIFI_ERR_FORMAT;
        }
        const uint16_t svcId = rdLe16(body + 2u);
        const uint8_t status = body[4];
        const uint8_t epId = body[5];
        if (status != 0u) {
            return TB376FC_WIFI_ERR_HTC;
        }
        if (expected_service_id != 0u && svcId != expected_service_id) {
            return TB376FC_WIFI_ERR_HTC;
        }
        if (svcId == TB376FC_WIFI_HTC_SVC_WMI_CONTROL) {
            ctx->htc_wmi_ep = epId;
            ctx->htc_wmi_connected = true;
        } else if (svcId == TB376FC_WIFI_HTC_SVC_HTT_DATA) {
            ctx->htc_htt_ep = epId;
            ctx->htc_htt_connected = true;
        } else if (svcId == TB376FC_WIFI_HTC_SVC_WMI_DIAG) {
            ctx->htc_diag_ep = epId;
            ctx->htc_diag_connected = true;
        }
        return TB376FC_WIFI_OK;
    }
    return TB376FC_WIFI_OK;
}

/* ========================================================================== */
/* 2b. Exact WCN7750 HTT_H2T RXDMA SRNG + RX Ring Selection CFG ()     */
/* ========================================================================== */

extern "C" void tb376fc_wifi_rxdma_pack_buf_desc(
    uint64_t buf_iova,
    uint32_t cookie,
    uint8_t rbm,
    uint8_t out_desc8[8]) {
    if (!out_desc8) {
        return;
    }
    /* Exact hal_rxdma_buff_addr_info_set_be (qca_cld3_wcn7750.ko @ 0x3f76e0..0x3f76f0):
     *   w0 = iova[31:0], w1 = iova[39:32] | ((rbm & 0xf) << 8) | (cookie << 12) */
    const uint32_t w0 = static_cast<uint32_t>(buf_iova & 0xffffffffu);
    const uint32_t w1 = static_cast<uint32_t>((buf_iova >> 32) & 0xffu) |
                        (static_cast<uint32_t>(rbm & 0x0fu) << 8) |
                        (cookie << 12);
    wrLe32(out_desc8 + 0u, w0);
    wrLe32(out_desc8 + 4u, w1);
}

extern "C" size_t tb376fc_wifi_htt_build_ver_req(
    uint8_t htt_ep,
    uint8_t *out_htc_htt,
    size_t out_cap) {
    /* Exact htt_trace.txt L30-32: 8B HTC (flags=0, payLen=4) + 4B HTT_H2T_VERSION_REQ (w0=0) = 12B */
    if (!out_htc_htt || out_cap < 12u) {
        return 0u;
    }
    wcnZero(out_htc_htt, 12u);
    out_htc_htt[0] = htt_ep;
    out_htc_htt[1] = 0u;
    wrLe16(out_htc_htt + 2u, 4u);
    return 12u;
}

extern "C" size_t tb376fc_wifi_htt_build_sring_setup(
    uint8_t htt_ep,
    uint32_t hdr_w0,
    uint64_t ring_base_iova,
    uint32_t ring_cfg_w3,
    uint64_t hp_iova,
    uint64_t tp_iova,
    uint64_t msi_iova,
    uint32_t msi_data,
    uint32_t intr_w11,
    uint32_t low_th_w12,
    uint8_t *out_htc_htt,
    size_t out_cap) {
    /* Exact htt_srng_setup (qca_cld3_wcn7750.ko @ 0x3bc0..0x3e04) & htt_trace.txt L29/38/42/46/50/69:
     *   8B HTC (flags=0, payLen=56) + 56B (14 words) HTT_H2T_MSG_TYPE_SRING_SETUP (0x0b) = 64B */
    if (!out_htc_htt || out_cap < 64u) {
        return 0u;
    }
    wcnZero(out_htc_htt, 64u);
    out_htc_htt[0] = htt_ep;
    out_htc_htt[1] = 0u;
    wrLe16(out_htc_htt + 2u, 56u);

    uint8_t *p = out_htc_htt + 8u;
    wrLe32(p + 0x00u, hdr_w0);
    wrLe32(p + 0x04u, static_cast<uint32_t>(ring_base_iova & 0xffffffffu));
    wrLe32(p + 0x08u, static_cast<uint32_t>((ring_base_iova >> 32) & 0xffffffffu));
    wrLe32(p + 0x0cu, ring_cfg_w3);
    wrLe32(p + 0x10u, static_cast<uint32_t>(hp_iova & 0xffffffffu));
    wrLe32(p + 0x14u, static_cast<uint32_t>((hp_iova >> 32) & 0xffffffffu));
    wrLe32(p + 0x18u, static_cast<uint32_t>(tp_iova & 0xffffffffu));
    wrLe32(p + 0x1cu, static_cast<uint32_t>((tp_iova >> 32) & 0xffffffffu));
    wrLe32(p + 0x20u, static_cast<uint32_t>(msi_iova & 0xffffffffu));
    wrLe32(p + 0x24u, static_cast<uint32_t>((msi_iova >> 32) & 0xffffffffu));
    wrLe32(p + 0x28u, msi_data);
    wrLe32(p + 0x2cu, intr_w11);
    wrLe32(p + 0x30u, low_th_w12);
    wrLe32(p + 0x34u, 0u);
    return 64u;
}

extern "C" size_t tb376fc_wifi_htt_build_rx_ring_cfg(
    uint8_t htt_ep,
    uint8_t pdev_id,
    uint8_t ring_id,
    uint16_t rx_buf_size,
    uint8_t *out_htc_htt,
    size_t out_cap) {
    /* Exact htt_h2t_rx_ring_cfg (htt_trace.txt L51-58):
     *   8B HTC (flags=0, payLen=112) + 112B (28 words) HTT_H2T_MSG_TYPE_RX_RING_SELECTION_CFG (0x0c) = 120B */
    if (!out_htc_htt || out_cap < 120u) {
        return 0u;
    }
    wcnZero(out_htc_htt, 120u);
    out_htc_htt[0] = htt_ep;
    out_htc_htt[1] = 0u;
    wrLe16(out_htc_htt + 2u, 112u);

    uint8_t *p = out_htc_htt + 8u;
    const uint32_t w0 = 0x0c00000cu |
                        (static_cast<uint32_t>(pdev_id) << 8) |
                        (static_cast<uint32_t>(ring_id) << 16);
    wrLe32(p + 0x00u, w0);
    wrLe32(p + 0x04u, static_cast<uint32_t>(rx_buf_size)); /* 0x680 = 1664 */
    wrLe32(p + 0x10u, 0x01000000u); /* w4  */
    wrLe32(p + 0x14u, 0x00200000u); /* w5  */
    wrLe32(p + 0x18u, 0x0000000du); /* w6  */
    wrLe32(p + 0x1cu, 0x00000078u); /* w7  */
    wrLe32(p + 0x20u, 0x00400000u); /* w8  */
    wrLe32(p + 0x2cu, 0x00800020u); /* w11 */
    wrLe32(p + 0x38u, 0x000007b8u); /* w14 */
    wrLe32(p + 0x3cu, 0x000115cau); /* w15 */
    return 120u;
}

/* ========================================================================== */
/* 3. Exact WMI Unified TLV Builders (verified against qca_cld3_wcn7750.ko)   */
/* ========================================================================== */

extern "C" size_t tb376fc_wifi_wmi_build_init_cmd(
    const Tb376fcWifiWmiCtx *ctx,
    uint8_t *out_htc_wmi,
    size_t out_cap) {
    if (!ctx || !out_htc_wmi) {
        return 0u;
    }
    const uint32_t nChunks = (ctx->num_mem_reqs <= TB376FC_WIFI_MAX_HOST_MEM_CHUNKS)
                                 ? ctx->num_mem_reqs
                                 : TB376FC_WIFI_MAX_HOST_MEM_CHUNKS;
    /* Exact Android 16 cold_trace.txt L165-168: 384B TLV (396B HTC+WMI) when !has_preferred_hw_mode
     * (32B TAG_INIT_CMD + 348B TAG_RESOURCE_CFG + 4B TAG_ARRAY_STRUCT + nChunks*20B; TAG 0x0203 omitted!) */
    const size_t baseTlvBytes = ctx->has_preferred_hw_mode ? 0x194u : 0x180u;
    const size_t wmiTlvBytes = baseTlvBytes + static_cast<size_t>(nChunks) * 0x14u;
    const size_t wmiPayloadBytes = 4u + wmiTlvBytes;
    const size_t totalBytes = 8u + wmiPayloadBytes;
    if (totalBytes > out_cap) {
        return 0u;
    }
    wcnZero(out_htc_wmi, totalBytes);
    out_htc_wmi[0] = ctx->htc_wmi_ep;
    out_htc_wmi[1] = TB376FC_WIFI_HTC_FLAG_NEED_CRED_UPD;
    wrLe16(out_htc_wmi + 2u, static_cast<uint16_t>(wmiPayloadBytes));
    wrLe32(out_htc_wmi + 8u, TB376FC_WIFI_WMI_INIT_CMDID);

    uint8_t *wmi = out_htc_wmi + 12u;
    /* 1) TAG_INIT_CMD (0x004a, len=0x001c) */
    wrLe32(wmi + 0x000u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_INIT_CMD, 0x001cu));
    wrLe32(wmi + 0x004u, 0x01000000u);
    wrLe32(wmi + 0x008u, 0x00000670u);
    wrLe32(wmi + 0x00cu, 0x5f414351u); /* 'QCA_' */
    wrLe32(wmi + 0x010u, 0x00004c4du); /* 'ML' */
    wrLe32(wmi + 0x01cu, nChunks);

    /* 2) TAG_RESOURCE_CFG (0x004b, len=0x0158) — exact stock Android cold_trace.txt L166 w9..w15 */
    wrLe32(wmi + 0x020u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_RESOURCE_CFG, 0x0158u));
    wrLe32(wmi + 0x024u, 5u);    /* num_vdevs (cold_trace w9=0x5) */
    wrLe32(wmi + 0x028u, 17u);   /* num_peers (cold_trace w10=0x11) */
    wrLe32(wmi + 0x02cu, 3u);    /* num_offload_peers (cold_trace w11=0x3) */
    wrLe32(wmi + 0x030u, 3u);    /* num_offload_reorder_buffs (cold_trace w12=0x3) */
    wrLe32(wmi + 0x034u, 2u);    /* num_peer_keys (cold_trace w13=0x2) */
    wrLe32(wmi + 0x038u, 34u);   /* num_tids (cold_trace w14=0x22) */
    wrLe32(wmi + 0x03cu, 16u);   /* ast_skid_limit (cold_trace w15=0x10) */
    wrLe32(wmi + 0x040u, 3u);    /* tx_chain_mask (2x2) */
    wrLe32(wmi + 0x044u, 3u);    /* rx_chain_mask (2x2) */
    wrLe32(wmi + 0x048u, 100u);  /* rx_timeout_pri[0] */
    wrLe32(wmi + 0x04cu, 100u);  /* rx_timeout_pri[1] */
    wrLe32(wmi + 0x050u, 100u);  /* rx_timeout_pri[2] */
    wrLe32(wmi + 0x054u, 40u);   /* rx_timeout_pri[3] */
    wrLe32(wmi + 0x058u, 1u);    /* rx_decap_mode = Ethernet */
    wrLe32(wmi + 0x05cu, 4u);    /* scan_max_pending_req */
    wrLe32(wmi + 0x060u, 2u);    /* bmiss_offload_max_vdev */
    wrLe32(wmi + 0x064u, 2u);    /* roam_offload_max_vdev */
    wrLe32(wmi + 0x068u, 8u);    /* roam_offload_max_ap_profiles */
    wrLe32(wmi + 0x06cu, 16u);   /* num_mcast_groups */
    wrLe32(wmi + 0x070u, 64u);   /* num_mcast_table_elems */
    wrLe32(wmi + 0x074u, 0u);    /* mcast2ucast_mode */
    wrLe32(wmi + 0x078u, 0x400u);/* tx_dbg_log_size */
    wrLe32(wmi + 0x07cu, 0u);    /* num_wds_entries */
    wrLe32(wmi + 0x080u, 0u);    /* dma_burst_size */
    wrLe32(wmi + 0x084u, 0u);    /* mac_aggr_delim */
    wrLe32(wmi + 0x088u, 1u);    /* rx_skip_defrag_timeout_dup_detection_check */
    wrLe32(wmi + 0x08cu, 6u);    /* vow_config */
    wrLe32(wmi + 0x090u, 2u);    /* gtk_offload_max_vdev */
    wrLe32(wmi + 0x094u, 1024u); /* num_msdu_desc */
    wrLe32(wmi + 0x098u, 2u);    /* max_frag_entries */
    wrLe32(wmi + 0x0a4u, 2u);    /* beacon_tx_offload_max_vdev (TAG+0x84 -> res+0x8c, 2*48B) */
    /* flags2 (TAG+0x110 = wmi+0x130): ml_peer_id_scheme=2 (bits [5:4]), exact qca_cld3_wcn7750.ko
     * init_deinit_prepare_send_init_cmd (0x95d40) + init_cmd_send_tlv (0x13fbe4).
     * Initializes wpss.b06 gp+0xef8 (0xc0751ef8) via 0xc02589b8(2); scheme=0 leaves it NULL -> WLAN_TX_DE PC=0x0! */
    wrLe32(wmi + 0x130u, 0x00000020u);
    wrLe32(wmi + 0x138u, 16u);   /* sched_params */

    /* 3) TAG_ARRAY_STRUCT (0x0012, len = nChunks * 0x14) of TAG_HOST_MEM_CHUNK (0x004c, len=0x10) */
    wrLe32(
        wmi + 0x17cu,
        TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT, nChunks * 0x14u));
    for (uint32_t i = 0u; i < nChunks; ++i) {
        uint8_t *ch = wmi + 0x180u + static_cast<size_t>(i) * 0x14u;
        wrLe32(ch + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_HOST_MEM_CHUNK, 0x0010u));
        wrLe32(ch + 0x04u, ctx->mem_reqs[i].req_id);
        wrLe32(ch + 0x08u, static_cast<uint32_t>(ctx->mem_reqs[i].mapped_iova & 0xffffffffu));
        wrLe32(ch + 0x0cu, ctx->mem_reqs[i].mapped_bytes);
        wrLe32(ch + 0x10u, static_cast<uint32_t>((ctx->mem_reqs[i].mapped_iova >> 32) & 0xffffffffu));
    }

    if (ctx->has_preferred_hw_mode) {
        uint8_t *tail = wmi + 0x180u + static_cast<size_t>(nChunks) * 0x14u;
        wrLe32(tail + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(0x0203u, 0x000cu));
        wrLe32(tail + 0x04u, 0u);
        wrLe32(tail + 0x08u, ctx->preferred_hw_mode_id);
        wrLe32(tail + 0x0cu, 0u); /* num_band_to_mac = 0 */
        wrLe32(tail + 0x10u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT, 0u));
    }
    return totalBytes;
}

extern "C" size_t tb376fc_wifi_wmi_build_pdev_set_param_cmd(
    uint8_t htc_ep,
    uint32_t pdev_id,
    uint32_t param_id,
    uint32_t param_value,
    uint8_t *out_htc_wmi,
    size_t out_cap) {
    /* Exact send_pdev_param_cmd_tlv (qca_cld3_wcn7750.ko:0x135920..0x1359e4) + wpss.b06 @ 0xc037e0d8:
     *   8B HTC + 4B WMI cmd_id (0x4003) + 16B TAG 0x0052 (len=0x0c: pdev_id, param_id, param_value) = 28B */
    const size_t totalBytes = 28u;
    if (!out_htc_wmi || totalBytes > out_cap) {
        return 0u;
    }
    wcnZero(out_htc_wmi, totalBytes);
    out_htc_wmi[0] = htc_ep;
    out_htc_wmi[1] = TB376FC_WIFI_HTC_FLAG_NEED_CRED_UPD;
    wrLe16(out_htc_wmi + 2u, 20u); /* 4B cmd_id + 16B TLV */
    wrLe32(out_htc_wmi + 8u, TB376FC_WIFI_WMI_PDEV_SET_PARAM_CMDID);

    uint8_t *wmi = out_htc_wmi + 12u;
    wrLe32(wmi + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_PDEV_SET_PARAM, 0x000cu));
    wrLe32(wmi + 0x04u, pdev_id);
    wrLe32(wmi + 0x08u, param_id);
    wrLe32(wmi + 0x0cu, param_value);
    return totalBytes;
}

extern "C" size_t tb376fc_wifi_wmi_build_set_country_cmd(
    uint8_t htc_ep,
    uint32_t pdev_id,
    const char country_code[2],
    uint8_t *out_htc_wmi,
    size_t out_cap) {
    /* Exact send_set_country_cmd_tlv (cold_trace.txt L171):
     *   8B HTC + 4B WMI cmd_id (0x3a001) + 12B TAG 0x025f (len=0x08: pdev_id, cc[0..1], 0, 0) = 24B */
    const size_t totalBytes = 24u;
    if (!country_code || !out_htc_wmi || totalBytes > out_cap) {
        return 0u;
    }
    wcnZero(out_htc_wmi, totalBytes);
    out_htc_wmi[0] = htc_ep;
    out_htc_wmi[1] = TB376FC_WIFI_HTC_FLAG_NEED_CRED_UPD;
    wrLe16(out_htc_wmi + 2u, 16u); /* 4B cmd_id + 12B TLV */
    wrLe32(out_htc_wmi + 8u, TB376FC_WIFI_WMI_SET_COUNTRY_CMDID);

    uint8_t *wmi = out_htc_wmi + 12u;
    wrLe32(wmi + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_SET_COUNTRY, 0x0008u));
    wrLe32(wmi + 0x04u, pdev_id);
    wmi[0x08u] = static_cast<uint8_t>(country_code[0]);
    wmi[0x09u] = static_cast<uint8_t>(country_code[1]);
    return totalBytes;
}

extern "C" size_t tb376fc_wifi_wmi_build_vdev_set_param_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    uint32_t param_id,
    uint32_t param_value,
    uint8_t *out_htc_wmi,
    size_t out_cap) {
    /* Exact send_vdev_set_param_cmd_tlv (cold_trace.txt L358):
     *   8B HTC + 4B WMI cmd_id (0x5008) + 16B TAG 0x005f (len=0x0c: vdev_id, param_id, param_value) = 28B */
    const size_t totalBytes = 28u;
    if (!out_htc_wmi || totalBytes > out_cap) {
        return 0u;
    }
    wcnZero(out_htc_wmi, totalBytes);
    out_htc_wmi[0] = htc_ep;
    out_htc_wmi[1] = TB376FC_WIFI_HTC_FLAG_NEED_CRED_UPD;
    wrLe16(out_htc_wmi + 2u, 20u); /* 4B cmd_id + 16B TLV */
    wrLe32(out_htc_wmi + 8u, TB376FC_WIFI_WMI_VDEV_SET_PARAM_CMDID);

    uint8_t *wmi = out_htc_wmi + 12u;
    wrLe32(wmi + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_VDEV_SET_PARAM, 0x000cu));
    wrLe32(wmi + 0x04u, vdev_id);
    wrLe32(wmi + 0x08u, param_id);
    wrLe32(wmi + 0x0cu, param_value);
    return totalBytes;
}

extern "C" size_t tb376fc_wifi_wmi_build_vdev_create_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    const uint8_t mac_addr[6],
    uint8_t *out_htc_wmi,
    size_t out_cap) {
    /* 8B HTC + 4B WMI cmd_id + 0x58B WMI TLVs = 100 bytes */
    const size_t wmiTlvBytes = 0x58u;
    const size_t wmiPayloadBytes = 4u + wmiTlvBytes;
    const size_t totalBytes = 8u + wmiPayloadBytes;
    if (!mac_addr || !out_htc_wmi || totalBytes > out_cap) {
        return 0u;
    }
    wcnZero(out_htc_wmi, totalBytes);
    out_htc_wmi[0] = htc_ep;
    out_htc_wmi[1] = TB376FC_WIFI_HTC_FLAG_NEED_CRED_UPD;
    wrLe16(out_htc_wmi + 2u, static_cast<uint16_t>(wmiPayloadBytes));
    wrLe32(out_htc_wmi + 8u, TB376FC_WIFI_WMI_VDEV_CREATE_CMDID);

    uint8_t *wmi = out_htc_wmi + 12u;
    wrLe32(wmi + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_VDEV_CREATE_CMD, 0x002cu));
    wrLe32(wmi + 0x04u, vdev_id);
    wrLe32(wmi + 0x08u, TB376FC_WIFI_WMI_VDEV_TYPE_STA); /* 2 = WMI_VDEV_TYPE_STA (cold_trace L336 w2=2; 1 is AP!) */
    wrLe32(wmi + 0x0cu, 0u); /* subtype */
    wrLe32(wmi + 0x10u, rdLe32(mac_addr));
    wrLe32(wmi + 0x14u, static_cast<uint32_t>(rdLe16(mac_addr + 4u)));
    wrLe32(wmi + 0x18u, 2u); /* num_cfg_txrx_streams = 2 (2G + 5G) */
    wrLe32(wmi + 0x1cu, 0u); /* pdev_id = 0 (WMI_PDEV_ID_SOC, exact cold_trace L336 w7=0!) */

    /* TAG_ARRAY_STRUCT (0x0012, len=0x0020): 2x TAG_VDEV_TXRX_STREAMS (0x019b, len=0x000c) */
    wrLe32(wmi + 0x30u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT, 0x0020u));
    wrLe32(wmi + 0x34u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_VDEV_TXRX_STREAMS, 0x000cu));
    wrLe32(wmi + 0x38u, 0u); /* 2G */
    wrLe32(wmi + 0x3cu, 2u); /* tx streams */
    wrLe32(wmi + 0x40u, 2u); /* rx streams */
    wrLe32(wmi + 0x44u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_VDEV_TXRX_STREAMS, 0x000cu));
    wrLe32(wmi + 0x48u, 1u); /* 5G */
    wrLe32(wmi + 0x4cu, 2u); /* tx streams */
    wrLe32(wmi + 0x50u, 2u); /* rx streams */

    /* Trailing empty MLO params TAG_ARRAY_STRUCT (0x0012, len=0) per vdev_create_add_mlo_params */
    wrLe32(wmi + 0x54u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT, 0u));
    return totalBytes;
}

extern "C" size_t tb376fc_wifi_wmi_build_scan_chan_list_cmd(
    uint8_t htc_ep,
    const uint32_t *freqs_mhz,
    uint32_t num_freqs,
    uint8_t *out_htc_wmi,
    size_t out_cap) {
    /* Exact send_scan_chan_list_cmd_tlv (cold_trace.txt L271):
     *   [0] TAG 0x004f (len=0x0c): num_scan_chans, flags=2, pdev_id=0
     *   [1] TAG 0x0012 (len=N*0x1c): N x TAG 0x0050 (len=0x18) wmi_channel */
    if (!freqs_mhz || num_freqs == 0u || num_freqs > 58u || !out_htc_wmi) {
        return 0u;
    }
    const size_t arrBytes = static_cast<size_t>(num_freqs) * 0x1cu;
    const size_t wmiTlvBytes = 0x14u + arrBytes;
    const size_t wmiPayloadBytes = 4u + wmiTlvBytes;
    const size_t totalBytes = 8u + wmiPayloadBytes;
    if (totalBytes > out_cap) {
        return 0u;
    }
    wcnZero(out_htc_wmi, totalBytes);
    out_htc_wmi[0] = htc_ep;
    out_htc_wmi[1] = TB376FC_WIFI_HTC_FLAG_NEED_CRED_UPD;
    wrLe16(out_htc_wmi + 2u, static_cast<uint16_t>(wmiPayloadBytes));
    wrLe32(out_htc_wmi + 8u, TB376FC_WIFI_WMI_SCAN_CHAN_LIST_CMDID);

    uint8_t *wmi = out_htc_wmi + 12u;
    wrLe32(wmi + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_SCAN_CHAN_LIST, 0x000cu));
    wrLe32(wmi + 0x04u, num_freqs);
    wrLe32(wmi + 0x08u, 2u); /* flags = 2 (WMI_SCAN_CHAN_LIST_FLAGS_REG_INIT, exact cold_trace L271 w2=2) */
    wrLe32(wmi + 0x0cu, 0u); /* pdev_id = 0 (WMI_PDEV_ID_SOC, exact cold_trace L271 w3=0) */
    wrLe32(wmi + 0x10u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT, arrBytes));

    for (uint32_t i = 0u; i < num_freqs; ++i) {
        const uint32_t mhz = freqs_mhz[i];
        uint8_t *ch = wmi + 0x14u + static_cast<size_t>(i) * 0x1cu;
        /* exact cold_trace L271 (0x00221801 2G / 0x00221800 5G) + WMI_CHAN_FLAG_PASSIVE (0x80,
         * verified at send_scan_chan_list_cmd_tlv @ 0x1388a8) so passive Beacon scan NEVER invokes
         * wal_tx_send_hwq (ProbeReq TX) on foreign channels! */
        uint32_t info = (mhz < 3000u) ? 0x00221881u : 0x00221880u;
        if (mhz >= 5260u && mhz <= 5720u) {
            info |= 0x00000400u; /* WMI_CHAN_FLAG_DFS (0x400) */
        }
        wrLe32(ch + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_CHAN, 0x0018u));
        wrLe32(ch + 0x04u, mhz);
        wrLe32(ch + 0x08u, mhz); /* band_center_freq1 */
        wrLe32(ch + 0x0cu, 0u);  /* band_center_freq2 */
        wrLe32(ch + 0x10u, info);
        wrLe32(ch + 0x14u, 0x00140000u); /* reg_info_1 (exact cold_trace L271 w10=0x140000) */
        wrLe32(ch + 0x18u, 0x00011400u); /* reg_info_2 (exact cold_trace L271 w11=0x11400) */
    }
    return totalBytes;
}

extern "C" size_t tb376fc_wifi_wmi_build_start_scan_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    uint32_t scan_id,
    const uint8_t mac_addr[6],
    const uint32_t *freqs_mhz,
    uint32_t num_freqs,
    const uint8_t *opt_ssid,
    uint8_t opt_ssid_len,
    uint8_t *out_htc_wmi,
    size_t out_cap) {
    if (!out_htc_wmi || (num_freqs > 0u && !freqs_mhz) || num_freqs > 64u || opt_ssid_len > 32u) {
        return 0u;
    }
    /* Pure Passive Beacon Scan when no explicit SSID probe is requested:
     *   send_scan_start_cmd_tlv @ 0x137b2c..0x137b34 confirms scan_ctrl_flags bit 0 (0x1) = WMI_SCAN_FLAG_PASSIVE,
     *   bit 1 (0x2) = WMI_SCAN_ADD_BCAST_PROBE_REQ (cleared!). 130ms passive dwell > 102.4ms AP Beacon interval,
     *   num_ssids=0, n_probes=0 -> skips wal_tx_send_hwq (firmware TX path) and delivers Beacons inline via
     *   WMI_MGMT_RX_EVENTID (0x7001, TAG 0x002c) over CE2! */
    const bool passiveScan = (!opt_ssid || opt_ssid_len == 0u);
    const uint32_t numSsids = passiveScan ? 0u : 1u;
    const size_t chanBytes = static_cast<size_t>(num_freqs) * 4u;
    const size_t ssidArrBytes = static_cast<size_t>(numSsids) * 36u;
    const size_t bssidArrBytes = 8u; /* 1 * wmi_mac_addr (broadcast BSSID) */
    const size_t wmiTlvBytes = 0xacu + 4u + chanBytes + 4u + ssidArrBytes + 4u + bssidArrBytes + 5u * 4u;
    const size_t wmiPayloadBytes = 4u + wmiTlvBytes;
    const size_t totalBytes = 8u + wmiPayloadBytes;
    if (totalBytes > out_cap) {
        return 0u;
    }
    wcnZero(out_htc_wmi, totalBytes);
    out_htc_wmi[0] = htc_ep;
    out_htc_wmi[1] = TB376FC_WIFI_HTC_FLAG_NEED_CRED_UPD;
    wrLe16(out_htc_wmi + 2u, static_cast<uint16_t>(wmiPayloadBytes));
    wrLe32(out_htc_wmi + 8u, TB376FC_WIFI_WMI_START_SCAN_CMDID);

    uint8_t *wmi = out_htc_wmi + 12u;
    /* 1) TAG_START_SCAN_CMD (0x004d, len=0x00a8) */
    wrLe32(wmi + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_START_SCAN_CMD, 0x00a8u));
    wrLe32(wmi + 0x04u, scan_id);
    wrLe32(wmi + 0x08u, 0xa000u); /* scan_req_id (cold_trace L1844 w2=0xa000) */
    wrLe32(wmi + 0x0cu, vdev_id);
    wrLe32(wmi + 0x10u, 1u);      /* scan_priority = MEDIUM (w4=1) */
    wrLe32(wmi + 0x14u, 0x01ffu); /* notify_scan_events = all scan events (cold_trace L1844 w5=0x1ff) */
    wrLe32(wmi + 0x18u, 40u);     /* dwell_time_active (kept non-zero for FW validation) */
    wrLe32(wmi + 0x1cu, passiveScan ? 130u : 110u); /* dwell_time_passive (130ms > 102.4ms Beacon TU) */
    wrLe32(wmi + 0x20u, passiveScan ? 25u : 50u);   /* min_rest_time */
    wrLe32(wmi + 0x24u, passiveScan ? 50u : 100u);  /* max_rest_time */
    wrLe32(wmi + 0x28u, passiveScan ? 0u : 20u);    /* repeat_probe_time */
    wrLe32(wmi + 0x2cu, 0u);                        /* probe_spacing_time */
    wrLe32(wmi + 0x30u, passiveScan ? 15u : 25u);   /* idle_time */
    wrLe32(wmi + 0x34u, 30000u);                    /* max_scan_time */
    wrLe32(wmi + 0x38u, 0u);                        /* probe_delay */
    /* scan_ctrl_flags: PASSIVE (0x1 | CHAN_STAT 0x10 | 4<<21) vs active cold_trace (0x00800c3e) */
    wrLe32(wmi + 0x3cu, passiveScan ? 0x00800011u : 0x00800c3eu);
    wrLe32(wmi + 0x44u, num_freqs);
    wrLe32(wmi + 0x48u, 1u);       /* num_bssid = 1 (broadcast filter) */
    wrLe32(wmi + 0x4cu, numSsids); /* num_ssids = 0 for passive scan */
    wrLe32(wmi + 0x54u, passiveScan ? 0u : 2u); /* n_probes = 0 for passive scan */
    (void)mac_addr; /* +0x58..0x64 is mac_add_spoof (only used when SPOOFED_MAC bit is set) */
    wrLe32(wmi + 0x90u, 40u); /* dwell_time_active_2g */

    size_t off = 0xacu;
    /* 2) TAG_ARRAY_UINT32 (0x0010): channel frequencies in MHz */
    wrLe32(wmi + off, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_UINT32, chanBytes));
    off += 4u;
    for (uint32_t i = 0u; i < num_freqs; ++i) {
        wrLe32(wmi + off + static_cast<size_t>(i) * 4u, freqs_mhz[i]);
    }
    off += chanBytes;

    /* 3) TAG_ARRAY_FIXED_STRUCT (0x0013): numSsids * 36B wmi_ssid (empty 0B for passive scan) */
    wrLe32(wmi + off, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_FIXED_STR, ssidArrBytes));
    off += 4u;
    if (numSsids > 0u && opt_ssid && opt_ssid_len > 0u) {
        wrLe32(wmi + off, opt_ssid_len);
        wcnCopy(wmi + off + 4u, opt_ssid, opt_ssid_len);
    }
    off += ssidArrBytes;

    /* 4) TAG_ARRAY_FIXED_STRUCT (0x0013): 1 * 8B broadcast BSSID */
    wrLe32(wmi + off, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_FIXED_STR, bssidArrBytes));
    off += 4u;
    wrLe32(wmi + off + 0u, 0xffffffffu);
    wrLe32(wmi + off + 4u, 0x0000ffffu);
    off += bssidArrBytes;

    /* 5..9) Trailing empty arrays verified in send_scan_start_cmd_tlv */
    wrLe32(wmi + off + 0u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_BYTE, 0u));
    wrLe32(wmi + off + 4u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT, 0u));
    wrLe32(wmi + off + 8u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_BYTE, 0u));
    wrLe32(wmi + off + 12u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_FIXED_STR, 0u));
    wrLe32(wmi + off + 16u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_FIXED_STR, 0u));
    return totalBytes;
}

extern "C" uint32_t tb376fc_wifi_default_24g_5g_freqs(
    uint32_t *out_freqs,
    uint32_t max_freqs) {
    const uint32_t total = static_cast<uint32_t>(sizeof(kDefault24g5gFreqs) / sizeof(kDefault24g5gFreqs[0]));
    if (!out_freqs || max_freqs == 0u) {
        return total;
    }
    const uint32_t n = (total < max_freqs) ? total : max_freqs;
    for (uint32_t i = 0u; i < n; ++i) {
        out_freqs[i] = kDefault24g5gFreqs[i];
    }
    return n;
}

extern "C" uint8_t tb376fc_wifi_freq_to_channel(uint16_t freq_mhz) {
    if (freq_mhz == 2484u) {
        return 14u;
    }
    if (freq_mhz >= 2412u && freq_mhz <= 2472u && ((freq_mhz - 2407u) % 5u) == 0u) {
        return static_cast<uint8_t>((freq_mhz - 2407u) / 5u);
    }
    if (freq_mhz >= 5180u && freq_mhz <= 5885u && ((freq_mhz - 5000u) % 5u) == 0u) {
        return static_cast<uint8_t>((freq_mhz - 5000u) / 5u);
    }
    return 0u;
}

extern "C" uint16_t tb376fc_wifi_channel_to_freq(uint8_t channel) {
    if (channel == 14u) {
        return 2484u;
    }
    if (channel >= 1u && channel <= 13u) {
        return static_cast<uint16_t>(2407u + static_cast<uint16_t>(channel) * 5u);
    }
    if (channel >= 36u && channel <= 177u) {
        return static_cast<uint16_t>(5000u + static_cast<uint16_t>(channel) * 5u);
    }
    return 0u;
}

extern "C" const char *tb376fc_wifi_sec_to_str(Tb376fcWifiSecType sec) {
    switch (sec) {
    case TB376FC_WIFI_SEC_OPEN:      return "Open";
    case TB376FC_WIFI_SEC_WEP:       return "WEP";
    case TB376FC_WIFI_SEC_WPA1:      return "WPA";
    case TB376FC_WIFI_SEC_WPA2_PSK:  return "WPA2-PSK";
    case TB376FC_WIFI_SEC_WPA3_SAE:  return "WPA3-SAE";
    case TB376FC_WIFI_SEC_WPA2_WPA3: return "WPA2/WPA3";
    case TB376FC_WIFI_SEC_WPA_EAP:   return "WPA2-EAP";
    case TB376FC_WIFI_SEC_OWE:       return "OWE";
    default:                            return "Unknown";
    }
}

/* ========================================================================== */
/* 4. IEEE 802.11 Beacon/ProbeResp Parser, Deduplicator, Sorter & Formatter   */
/* ========================================================================== */

extern "C" void tb376fc_wifi_scan_table_init(Tb376fcWifiScanTable *tbl) {
    if (!tbl) {
        return;
    }
    wcnZero(tbl, sizeof(*tbl));
}

extern "C" int tb376fc_wifi_parse_80211_mgmt_bss(
    const uint8_t *frame,
    size_t frame_len,
    uint16_t rx_freq_mhz,
    int16_t rx_rssi_dbm,
    Tb376fcWifiScanTable *tbl) {
    if (!frame || !tbl) {
        return TB376FC_WIFI_ERR_ARG;
    }
    if (frame_len < 36u) {
        tbl->malformed_dropped += 1u;
        return TB376FC_WIFI_ERR_FORMAT;
    }
    const uint16_t fc = rdLe16(frame + 0u);
    const uint8_t protoVer = static_cast<uint8_t>(fc & 0x03u);
    const uint8_t fType = static_cast<uint8_t>((fc >> 2) & 0x03u);
    const uint8_t fSubtype = static_cast<uint8_t>((fc >> 4) & 0x0fu);
    if (protoVer != 0u || fType != 0u || (fSubtype != 8u && fSubtype != 5u)) {
        tbl->malformed_dropped += 1u;
        return TB376FC_WIFI_ERR_FORMAT;
    }
    const uint8_t *bssid = frame + 16u;
    bool nonZeroBssid = false;
    for (size_t i = 0u; i < 6u; ++i) {
        if (bssid[i] != 0u) {
            nonZeroBssid = true;
        }
    }
    if (!nonZeroBssid || (bssid[0] & 0x01u) != 0u) {
        tbl->malformed_dropped += 1u;
        return TB376FC_WIFI_ERR_FORMAT;
    }

    const uint16_t beaconInt = rdLe16(frame + 32u);
    const uint16_t capabInfo = rdLe16(frame + 34u);
    const bool privacyBit = (capabInfo & (1u << 4)) != 0u;

    bool sawSsid = false;
    bool hiddenSsid = true;
    uint8_t ssidRaw[TB376FC_WIFI_MAX_SSID_BYTES];
    wcnZero(ssidRaw, sizeof(ssidRaw));
    uint8_t ssidLen = 0u;
    uint8_t dsChan = 0u;
    uint8_t htChan = 0u;
    bool sawRsn = false;
    bool sawWpa1 = false;
    Tb376fcWifiSecType secType = privacyBit ? TB376FC_WIFI_SEC_WEP : TB376FC_WIFI_SEC_OPEN;
    bool pmfCap = false;
    bool pmfReq = false;
    uint8_t rsnCopy[128];
    uint8_t rsnCopyLen = 0u;

    size_t pos = 36u;
    while (pos < frame_len) {
        if (pos + 2u > frame_len) {
            /* Trailing FCS bytes or truncated IE: stop cleanly if we already parsed core IEs */
            break;
        }
        const uint8_t ieId = frame[pos];
        const uint8_t ieLen = frame[pos + 1u];
        if (pos + 2u + static_cast<size_t>(ieLen) > frame_len) {
            if (!sawSsid) {
                tbl->malformed_dropped += 1u;
                return TB376FC_WIFI_ERR_FORMAT;
            }
            break;
        }
        const uint8_t *ieVal = frame + pos + 2u;
        if (ieId == 0u && !sawSsid) {
            sawSsid = true;
            if (ieLen > TB376FC_WIFI_MAX_SSID_BYTES) {
                tbl->malformed_dropped += 1u;
                return TB376FC_WIFI_ERR_FORMAT;
            }
            ssidLen = ieLen;
            bool anyNonNul = false;
            for (uint8_t k = 0u; k < ieLen; ++k) {
                ssidRaw[k] = ieVal[k];
                if (ieVal[k] != 0u) {
                    anyNonNul = true;
                }
            }
            hiddenSsid = (ieLen == 0u || !anyNonNul);
        } else if (ieId == 3u && ieLen == 1u) {
            dsChan = ieVal[0];
        } else if (ieId == 61u && ieLen >= 1u) {
            htChan = ieVal[0];
        } else if (ieId == 48u && ieLen >= 2u) {
            sawRsn = true;
            parseRsnIe(ieVal, ieLen, &secType, &pmfCap, &pmfReq);
            const uint8_t totalRsn = static_cast<uint8_t>(
                (static_cast<size_t>(ieLen) + 2u <= sizeof(rsnCopy)) ? (ieLen + 2u) : 0u);
            if (totalRsn > 0u) {
                wcnCopy(rsnCopy, frame + pos, totalRsn);
                rsnCopyLen = totalRsn;
            }
        } else if (ieId == 221u && ieLen >= 4u) {
            if (ieVal[0] == 0x00u && ieVal[1] == 0x50u && ieVal[2] == 0xf2u && ieVal[3] == 0x01u) {
                sawWpa1 = true;
            }
        }
        pos += 2u + static_cast<size_t>(ieLen);
    }

    if (!sawRsn && sawWpa1) {
        secType = TB376FC_WIFI_SEC_WPA1;
    }

    uint8_t chan = (dsChan != 0u) ? dsChan : htChan;
    uint16_t freq = rx_freq_mhz;
    if (chan == 0u && freq != 0u) {
        chan = tb376fc_wifi_freq_to_channel(freq);
    } else if (freq == 0u && chan != 0u) {
        freq = tb376fc_wifi_channel_to_freq(chan);
    } else if (dsChan != 0u) {
        const uint16_t dsFreq = tb376fc_wifi_channel_to_freq(dsChan);
        if (dsFreq != 0u) {
            freq = dsFreq;
        }
    }

    if (fSubtype == 8u) {
        tbl->beacons_parsed += 1u;
    } else {
        tbl->probe_resps_parsed += 1u;
    }

    /* Deduplicate by BSSID (or replace weakest entry when table is full) */
    Tb376fcWifiApEntry *ent = nullptr;
    for (uint32_t i = 0u; i < tbl->count; ++i) {
        if (wcnCmp(tbl->aps[i].bssid, bssid, 6u) == 0) {
            ent = &tbl->aps[i];
            break;
        }
    }
    bool isNew = false;
    if (!ent) {
        if (tbl->count < TB376FC_WIFI_MAX_SCAN_APS) {
            ent = &tbl->aps[tbl->count++];
            isNew = true;
        } else {
            uint32_t weakestIdx = 0u;
            for (uint32_t i = 1u; i < tbl->count; ++i) {
                if (tbl->aps[i].rssi_dbm < tbl->aps[weakestIdx].rssi_dbm) {
                    weakestIdx = i;
                }
            }
            if (rx_rssi_dbm <= tbl->aps[weakestIdx].rssi_dbm) {
                return TB376FC_WIFI_OK;
            }
            ent = &tbl->aps[weakestIdx];
            isNew = true;
        }
    }

    if (isNew) {
        wcnZero(ent, sizeof(*ent));
        wcnCopy(ent->bssid, bssid, 6u);
        ent->rssi_dbm = rx_rssi_dbm;
        ent->hidden_ssid = true;
        formatSsidDisplay(nullptr, 0u, true, ent->ssid_utf8);
    } else if (rx_rssi_dbm > ent->rssi_dbm) {
        ent->rssi_dbm = rx_rssi_dbm;
    }

    if (isNew || (ent->hidden_ssid && !hiddenSsid)) {
        wcnZero(ent->ssid_raw, sizeof(ent->ssid_raw));
        if (ssidLen > 0u) {
            wcnCopy(ent->ssid_raw, ssidRaw, ssidLen);
        }
        ent->ssid_len = ssidLen;
        ent->hidden_ssid = hiddenSsid;
        formatSsidDisplay(ssidRaw, ssidLen, hiddenSsid, ent->ssid_utf8);
    }

    if (freq != 0u) {
        ent->freq_mhz = freq;
        ent->band_5ghz = (freq >= 5000u) ? 1u : 0u;
    }
    if (chan != 0u) {
        ent->channel = chan;
    }
    ent->beacon_int_tu = beaconInt;
    ent->capab_info = capabInfo;
    if (isNew || sawRsn || ent->security == TB376FC_WIFI_SEC_OPEN) {
        ent->security = secType;
        ent->pmf_capable = pmfCap;
        ent->pmf_required = pmfReq;
        if (rsnCopyLen > 0u) {
            wcnCopy(ent->rsn_ie, rsnCopy, rsnCopyLen);
            ent->rsn_ie_len = rsnCopyLen;
        }
    }
    ent->seen_frames += 1u;
    return TB376FC_WIFI_OK;
}

extern "C" void tb376fc_wifi_scan_table_sort(Tb376fcWifiScanTable *tbl) {
    if (!tbl || tbl->count <= 1u) {
        return;
    }
    for (uint32_t i = 1u; i < tbl->count; ++i) {
        Tb376fcWifiApEntry key;
        wcnCopy(&key, &tbl->aps[i], sizeof(key));
        uint32_t j = i;
        while (j > 0u && tbl->aps[j - 1u].rssi_dbm < key.rssi_dbm) {
            wcnCopy(&tbl->aps[j], &tbl->aps[j - 1u], sizeof(key));
            --j;
        }
        wcnCopy(&tbl->aps[j], &key, sizeof(key));
    }
}

extern "C" size_t tb376fc_wifi_scan_table_format(
    const Tb376fcWifiScanTable *tbl,
    char *out_buf,
    size_t out_cap) {
    if (!tbl || !out_buf || out_cap == 0u) {
        return 0u;
    }
    size_t pos = 0u;
    appendStr(out_buf, out_cap, &pos, "[tb376fc-wifi-scan] aps=");
    appendU32(out_buf, out_cap, &pos, tbl->count);
    appendStr(out_buf, out_cap, &pos, " mgmt_rx=");
    appendU32(out_buf, out_cap, &pos, tbl->mgmt_rx_frames);
    appendStr(out_buf, out_cap, &pos, " beacons=");
    appendU32(out_buf, out_cap, &pos, tbl->beacons_parsed);
    appendStr(out_buf, out_cap, &pos, " probe_resp=");
    appendU32(out_buf, out_cap, &pos, tbl->probe_resps_parsed);
    appendStr(out_buf, out_cap, &pos, " completed=");
    appendU32(out_buf, out_cap, &pos, tbl->scan_completed ? 1u : 0u);
    appendCh(out_buf, out_cap, &pos, '\n');

    for (uint32_t i = 0u; i < tbl->count; ++i) {
        const Tb376fcWifiApEntry *ap = &tbl->aps[i];
        appendStr(out_buf, out_cap, &pos, "[tb376fc-wifi-scan] #");
        appendU32(out_buf, out_cap, &pos, i);
        appendStr(out_buf, out_cap, &pos, " bssid=");
        appendMac(out_buf, out_cap, &pos, ap->bssid);
        appendStr(out_buf, out_cap, &pos, " ch=");
        appendU32(out_buf, out_cap, &pos, ap->channel);
        appendStr(out_buf, out_cap, &pos, "(");
        appendU32(out_buf, out_cap, &pos, ap->freq_mhz);
        appendStr(out_buf, out_cap, &pos, "MHz,");
        appendStr(out_buf, out_cap, &pos, ap->band_5ghz ? "5G" : "2.4G");
        appendStr(out_buf, out_cap, &pos, ") rssi=");
        appendI32(out_buf, out_cap, &pos, ap->rssi_dbm);
        appendStr(out_buf, out_cap, &pos, "dBm sec=");
        appendStr(out_buf, out_cap, &pos, tb376fc_wifi_sec_to_str(ap->security));
        if (ap->pmf_required) {
            appendStr(out_buf, out_cap, &pos, "+PMF-REQ");
        } else if (ap->pmf_capable) {
            appendStr(out_buf, out_cap, &pos, "+PMF");
        }
        appendStr(out_buf, out_cap, &pos, " ssid=\"");
        appendStr(out_buf, out_cap, &pos, ap->ssid_utf8);
        appendStr(out_buf, out_cap, &pos, "\"\n");
    }

    if (pos < out_cap) {
        out_buf[pos] = '\0';
        return pos;
    }
    out_buf[out_cap - 1u] = '\0';
    return out_cap - 1u;
}

/* ========================================================================== */
/* 5. WMI Event Dispatcher (SERVICE_READY, READY, SCAN_EVENT, MGMT_RX_EVENT)  */
/* ========================================================================== */

extern "C" int tb376fc_wifi_wmi_handle_rx_pkt(
    Tb376fcWifiWmiCtx *ctx,
    Tb376fcWifiScanTable *scan_tbl,
    const uint8_t *htc_pkt,
    size_t htc_len) {
    if (!ctx || !htc_pkt || htc_len < 12u) {
        return TB376FC_WIFI_ERR_FORMAT;
    }
    const uint8_t flags = htc_pkt[1];
    uint16_t payLen = rdLe16(htc_pkt + 2u);
    if (8u + static_cast<size_t>(payLen) > htc_len) {
        return TB376FC_WIFI_ERR_FORMAT;
    }
    if ((flags & 0x02u) != 0u) {
        const uint8_t trailer = htc_pkt[4];
        if (trailer > payLen) {
            return TB376FC_WIFI_ERR_FORMAT;
        }
        payLen = static_cast<uint16_t>(payLen - trailer);
    }
    if (payLen < 4u) {
        return TB376FC_WIFI_ERR_FORMAT;
    }

    const uint32_t evtId = rdLe32(htc_pkt + 8u) & 0x00ffffffu;
    const uint8_t *tlvs = htc_pkt + 12u;
    const size_t tlvTotal = static_cast<size_t>(payLen - 4u);

    if (evtId == TB376FC_WIFI_WMI_SERVICE_READY_EVENTID) {
        ctx->wmi_service_ready = true;
        size_t p = 0u;
        while (p + 4u <= tlvTotal) {
            const uint32_t hdr = rdLe32(tlvs + p);
            const uint16_t tag = static_cast<uint16_t>(TB376FC_WIFI_WMI_TLV_TAG(hdr));
            const uint16_t len = static_cast<uint16_t>(TB376FC_WIFI_WMI_TLV_LEN(hdr));
            const size_t step = (static_cast<size_t>(len) + 3u) & ~static_cast<size_t>(3u);
            if (p + 4u + step > tlvTotal) {
                break;
            }
            const uint8_t *body = tlvs + p + 4u;
            if ((tag == 0x0020u || tag == TB376FC_WIFI_WMI_TAG_SERVICE_READY) && len >= 8u) {
                ctx->fw_abi_ver0 = rdLe32(body + 0u);
                ctx->fw_abi_ver1 = rdLe32(body + 4u);
            } else if (tag == TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT && len >= 20u) {
                /* evt_attr_list[0x000001][3]: host_mem_req structs (20B each, body >= 16B) */
                size_t ip = 0u;
                while (ip + 20u <= len && ctx->num_mem_reqs < TB376FC_WIFI_MAX_HOST_MEM_CHUNKS) {
                    const uint32_t ihdr = rdLe32(body + ip);
                    const uint16_t ilen = static_cast<uint16_t>(TB376FC_WIFI_WMI_TLV_LEN(ihdr));
                    const size_t istep = (static_cast<size_t>(ilen) + 3u) & ~static_cast<size_t>(3u);
                    if (ilen < 16u || ip + 4u + istep > len) {
                        break;
                    }
                    Tb376fcWifiHostMemReq *req = &ctx->mem_reqs[ctx->num_mem_reqs++];
                    wcnZero(req, sizeof(*req));
                    req->req_id = rdLe32(body + ip + 4u);
                    req->unit_size = rdLe32(body + ip + 8u);
                    req->mem_caps = rdLe32(body + ip + 12u);
                    req->num_units = rdLe32(body + ip + 16u);
                    ip += 4u + istep;
                }
            }
            p += 4u + step;
        }
        return TB376FC_WIFI_OK;
    }

    if (evtId == TB376FC_WIFI_WMI_SERVICE_AVAILABLE_EVENTID) {
        ctx->wmi_service_avail = true;
        return TB376FC_WIFI_OK;
    }

    if (evtId == TB376FC_WIFI_WMI_SERVICE_READY_EXT_EVENTID) {
        ctx->wmi_service_ext_ready = true;
        return TB376FC_WIFI_OK;
    }

    if (evtId == TB376FC_WIFI_WMI_SERVICE_READY_EXT2_EVENTID) {
        ctx->wmi_service_ext_ready = true;
        ctx->wmi_service_ext2_ready = true;
        return TB376FC_WIFI_OK;
    }

    if (evtId == TB376FC_WIFI_WMI_READY_EVENTID) {
        ctx->wmi_ready = true;
        /* Exact ready_extract_mac_addr_tlv (qca_cld3_wcn7750.ko:0x1401bc..0x1401f4):
         * TAG 0x0023 (sz=0x50): mac_addr31to0 at +0x1c, mac_addr47to32 at +0x20 */
        if (tlvTotal >= 0x24u) {
            const uint32_t hdr = rdLe32(tlvs);
            if (TB376FC_WIFI_WMI_TLV_TAG(hdr) == TB376FC_WIFI_WMI_TAG_READY_EVENT &&
                TB376FC_WIFI_WMI_TLV_LEN(hdr) >= 0x20u) {
                uint8_t fwMac[6];
                wrLe32(fwMac + 0u, rdLe32(tlvs + 0x1cu));
                wrLe16(fwMac + 4u, static_cast<uint16_t>(rdLe32(tlvs + 0x20u) & 0xffffu));
                bool any = false;
                for (size_t i = 0u; i < 6u; ++i) {
                    if (fwMac[i] != 0u) any = true;
                }
                if (any && (fwMac[0] & 0x01u) == 0u) {
                    wcnCopy(ctx->sta_mac, fwMac, 6u);
                }
            }
        }
        return TB376FC_WIFI_OK;
    }

    if (evtId == TB376FC_WIFI_WMI_SCAN_EVENTID && scan_tbl) {
        scan_tbl->scan_events_seen += 1u;
        if (tlvTotal >= 12u) {
            const uint32_t hdr = rdLe32(tlvs);
            const uint16_t stag = static_cast<uint16_t>(TB376FC_WIFI_WMI_TLV_TAG(hdr));
            if ((stag == TB376FC_WIFI_WMI_TAG_SCAN_EVENT || stag == 0x004fu) &&
                TB376FC_WIFI_WMI_TLV_LEN(hdr) >= 8u) {
                const uint32_t evType = rdLe32(tlvs + 4u);
                if ((evType & TB376FC_WIFI_WMI_SCAN_EV_STARTED) != 0u) {
                    scan_tbl->scan_started = true;
                }
                if ((evType & (TB376FC_WIFI_WMI_SCAN_EV_COMPLETED |
                               TB376FC_WIFI_WMI_SCAN_EV_DEQUEUED)) != 0u) {
                    scan_tbl->scan_completed = true;
                }
            }
        }
        return TB376FC_WIFI_OK;
    }

    if (evtId == TB376FC_WIFI_WMI_MGMT_RX_EVENTID && scan_tbl) {
        scan_tbl->mgmt_rx_frames += 1u;
        bool gotHdr = false;
        uint32_t bufLen = 0u;
        uint32_t rxStatus = 0u;
        uint16_t freqMhz = 0u;
        int16_t rssiDbm = -95;

        size_t p = 0u;
        while (p + 4u <= tlvTotal) {
            const uint32_t hdr = rdLe32(tlvs + p);
            const uint16_t tag = static_cast<uint16_t>(TB376FC_WIFI_WMI_TLV_TAG(hdr));
            const uint16_t len = static_cast<uint16_t>(TB376FC_WIFI_WMI_TLV_LEN(hdr));
            const size_t step = (static_cast<size_t>(len) + 3u) & ~static_cast<size_t>(3u);
            if (p + 4u + step > tlvTotal) {
                scan_tbl->malformed_dropped += 1u;
                return TB376FC_WIFI_ERR_FORMAT;
            }
            const uint8_t *tptr = tlvs + p;
            if ((tag == TB376FC_WIFI_WMI_TAG_MGMT_RX_HDR || tag == 0x007cu) && len >= 0x18u) {
                gotHdr = true;
                const uint32_t legacyChan = rdLe32(tptr + 0x04u);
                const uint32_t snr = rdLe32(tptr + 0x08u);
                bufLen = rdLe32(tptr + 0x14u);
                rxStatus = rdLe32(tptr + 0x18u);
                int32_t calcRssi = static_cast<int32_t>(snr) - 95;
                if (len >= 0x30u) {
                    const int32_t rawRssi = static_cast<int32_t>(rdLe32(tptr + 0x30u));
                    if (rawRssi >= -120 && rawRssi <= -5) {
                        calcRssi = rawRssi;
                    }
                }
                if (calcRssi < -120) calcRssi = -120;
                if (calcRssi > 0) calcRssi = -10;
                rssiDbm = static_cast<int16_t>(calcRssi);

                if (len >= 0x44u) {
                    const uint32_t cf = rdLe32(tptr + 0x44u);
                    if (cf >= 2400u && cf <= 7200u) {
                        freqMhz = static_cast<uint16_t>(cf);
                    }
                }
                if (freqMhz == 0u && legacyChan > 0u && legacyChan <= 200u) {
                    freqMhz = tb376fc_wifi_channel_to_freq(static_cast<uint8_t>(legacyChan));
                }
            } else if (tag == TB376FC_WIFI_WMI_TAG_ARRAY_BYTE && gotHdr) {
                if ((rxStatus & 0x08u) != 0u) {
                    /* FCS / decrypt error bit in status */
                    scan_tbl->malformed_dropped += 1u;
                    return TB376FC_WIFI_OK;
                }
                const size_t actualLen = (bufLen > 0u && bufLen <= len)
                                             ? static_cast<size_t>(bufLen)
                                             : static_cast<size_t>(len);
                return tb376fc_wifi_parse_80211_mgmt_bss(
                    tptr + 4u, actualLen, freqMhz, rssiDbm, scan_tbl);
            }
            p += 4u + step;
        }
        return TB376FC_WIFI_OK;
    }

    return TB376FC_WIFI_OK;
}
