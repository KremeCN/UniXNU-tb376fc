/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * Track P1-WiFi — Stage W1 Guard, Boot-Arg Parser, QRTR v1/v2(ver=3) Codec & Exact QMI WLFW (0x45).
 *
 * Verified byte-for-byte against stock Lenovo TB376FC Android 15 (6.6.56) modules:
 *   - qrtr.ko (qrtr_endpoint_post: ver=1 32B hdr, ver=3 16B hdr, 4B padded frame, 20B ctrl_pkt)
 *   - icnss2.ko (exact msg_id table, instance=0, 'LENK', MLO/IOVA host_cap, raw .elf ucode)
 *   - wlan_firmware_service.ko (exact qmi_elem_info TLV tags & wire widths)
 *   - qca_cld3_wcn7750.ko (exact target_ce_config_wlan_wcn7750 & target_service_to_ce_map_wcn7750)
 */

#include "Tb376fcWcn7750Internal.h"

using namespace tb376fc_wifi_priv;

namespace {

static inline bool isSpaceCh(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

static inline int hexNibble(uint8_t c) {
    if (c >= '0' && c <= '9') {
        return static_cast<int>(c - '0');
    }
    if (c >= 'a' && c <= 'f') {
        return static_cast<int>(c - 'a' + 10);
    }
    if (c >= 'A' && c <= 'F') {
        return static_cast<int>(c - 'A' + 10);
    }
    return -1;
}

static inline bool rangesOverlap(uint64_t a0, uint64_t a1, uint64_t b0, uint64_t b1) {
    return (a0 < b1) && (b0 < a1);
}

struct QmiWriter {
    uint8_t *buf;
    size_t cap;
    size_t pos;
    bool overflow;
};

static void qmiBeginReq(QmiWriter *w, uint8_t *buf, size_t cap, uint16_t msg_id, uint16_t txn_id) {
    w->buf = buf;
    w->cap = cap;
    w->pos = 7u;
    w->overflow = (!buf || cap < 7u);
    if (!w->overflow) {
        buf[0] = TB376FC_WIFI_QMI_TYPE_REQ;
        wrLe16(buf + 1u, txn_id);
        wrLe16(buf + 3u, msg_id);
        wrLe16(buf + 5u, 0u);
    }
}

static int qmiFinish(QmiWriter *w, size_t *out_len) {
    if (!out_len) {
        return TB376FC_WIFI_ERR_ARG;
    }
    *out_len = 0u;
    if (!w->buf) {
        return TB376FC_WIFI_ERR_ARG;
    }
    if (w->overflow || w->pos < 7u || (w->pos - 7u) > 0xffffu) {
        return TB376FC_WIFI_ERR_NO_SPACE;
    }
    wrLe16(w->buf + 5u, static_cast<uint16_t>(w->pos - 7u));
    *out_len = w->pos;
    return TB376FC_WIFI_OK;
}

static uint8_t *qmiAllocTlv(QmiWriter *w, uint8_t tag, uint16_t len) {
    if (w->overflow || w->pos + 3u + static_cast<size_t>(len) > w->cap) {
        w->overflow = true;
        return nullptr;
    }
    uint8_t *hdr = w->buf + w->pos;
    hdr[0] = tag;
    wrLe16(hdr + 1u, len);
    w->pos += 3u + static_cast<size_t>(len);
    return hdr + 3u;
}

static void qmiPutU8(QmiWriter *w, uint8_t tag, uint8_t v) {
    uint8_t *p = qmiAllocTlv(w, tag, 1u);
    if (p) {
        p[0] = v;
    }
}

static void qmiPutU16(QmiWriter *w, uint8_t tag, uint16_t v) {
    uint8_t *p = qmiAllocTlv(w, tag, 2u);
    if (p) {
        wrLe16(p, v);
    }
}

static void qmiPutU32(QmiWriter *w, uint8_t tag, uint32_t v) {
    uint8_t *p = qmiAllocTlv(w, tag, 4u);
    if (p) {
        wrLe32(p, v);
    }
}

static void qmiPutU64(QmiWriter *w, uint8_t tag, uint64_t v) {
    uint8_t *p = qmiAllocTlv(w, tag, 8u);
    if (p) {
        wrLe64(p, v);
    }
}

/* Exact target_ce_config_wlan_wcn7750 from qca_cld3_wcn7750.ko (.data+0x4b20) */
struct Wcn7750TgtCeCfg {
    uint32_t pipenum;
    uint32_t pipedir;
    uint32_t nentries;
    uint32_t nbytes_max;
    uint32_t flags;
};

static const Wcn7750TgtCeCfg kTargetCeCfg7750[9] = {
    { 0u, 2u,  32u,  2048u, 0u },
    { 1u, 1u,  32u,  2048u, 0u },
    { 2u, 1u,  32u,  3520u, 0u },
    { 3u, 2u,  32u,  3520u, 0u },
    { 4u, 2u, 256u,   256u, 8u },
    { 5u, 1u,   0u,  2048u, 0u },
    { 6u, 3u,  32u, 16384u, 0u },
    { 7u, 1u,  32u,  2048u, 0u },
    { 8u, 3u,  32u, 16384u, 0u }
};

/* Exact target_service_to_ce_map_wcn7750 from qca_cld3_wcn7750.ko (.data+0x4724) */
struct Wcn7750SvcCeMap {
    uint32_t service_id;
    uint32_t pipedir;
    uint32_t pipenum;
};

static const Wcn7750SvcCeMap kSvcToCeMap7750[15] = {
    { 0x0104u, 2u, 3u },
    { 0x0104u, 1u, 2u },
    { 0x0102u, 2u, 3u },
    { 0x0102u, 1u, 2u },
    { 0x0101u, 2u, 3u },
    { 0x0101u, 1u, 2u },
    { 0x0103u, 2u, 3u },
    { 0x0103u, 1u, 2u },
    { 0x0100u, 2u, 3u },
    { 0x0100u, 1u, 2u },
    { 0x0001u, 2u, 0u },
    { 0x0001u, 1u, 2u },
    { 0x0300u, 2u, 4u },
    { 0x0300u, 1u, 1u },
    { 0x0107u, 1u, 7u }
};

}  // namespace

/* ========================================================================== */
/* 1. Forbidden PA Guard, Boot-Arg Parser & Persist MAC Parser                */
/* ========================================================================== */

extern "C" bool tb376fc_wifi_is_forbidden_pa(uint64_t pa, uint64_t size) {
    const uint64_t span = (size == 0ull) ? 1ull : size;
    if (pa + span < pa) {
        return true;
    }
    const uint64_t end = pa + span;
    if (rangesOverlap(pa, end, TB376FC_WIFI_FORBID_TLMM_TILE_START, TB376FC_WIFI_FORBID_TLMM_TILE_END) ||
        rangesOverlap(pa, end, TB376FC_WIFI_FORBID_DISP_RDUMP_START, TB376FC_WIFI_FORBID_DISP_RDUMP_END) ||
        rangesOverlap(pa, end, TB376FC_WIFI_FORBID_GPU_POOL0_START, TB376FC_WIFI_FORBID_GPU_POOL0_END) ||
        rangesOverlap(pa, end, TB376FC_WIFI_FORBID_GPU_POOL1_START, TB376FC_WIFI_FORBID_GPU_POOL1_END) ||
        rangesOverlap(pa, end, TB376FC_WIFI_FORBID_HIGH_TZ_START, TB376FC_WIFI_FORBID_HIGH_TZ_END)) {
        return true;
    }
    return false;
}

extern "C" bool tb376fc_wifi_extract_boot_arg_str(
    const char *boot_args,
    const char *key,
    char *out_buf,
    size_t out_cap) {
    if (out_buf && out_cap > 0u) {
        out_buf[0] = '\0';
    }
    if (!boot_args || !key || !out_buf || out_cap == 0u) {
        return false;
    }
    const size_t klen = p7StrLen(key);
    if (klen == 0u) {
        return false;
    }
    bool found = false;
    size_t i = 0u;
    while (boot_args[i] != '\0') {
        while (boot_args[i] != '\0' && isSpaceCh(boot_args[i])) {
            ++i;
        }
        if (boot_args[i] == '\0') {
            break;
        }
        const size_t tokStart = i;
        bool matchKey = true;
        for (size_t k = 0u; k < klen; ++k) {
            if (boot_args[tokStart + k] != key[k]) {
                matchKey = false;
                break;
            }
        }
        if (matchKey && boot_args[tokStart + klen] == '=') {
            size_t vpos = tokStart + klen + 1u;
            size_t outLen = 0u;
            if (boot_args[vpos] == '"' || boot_args[vpos] == '\'') {
                const char quote = boot_args[vpos++];
                while (boot_args[vpos] != '\0' && boot_args[vpos] != quote) {
                    if (outLen + 1u < out_cap) {
                        out_buf[outLen++] = boot_args[vpos];
                    }
                    ++vpos;
                }
                if (boot_args[vpos] == quote) {
                    ++vpos;
                }
            } else {
                while (boot_args[vpos] != '\0' && !isSpaceCh(boot_args[vpos])) {
                    if (outLen + 1u < out_cap) {
                        out_buf[outLen++] = boot_args[vpos];
                    }
                    ++vpos;
                }
            }
            out_buf[outLen] = '\0';
            found = true;
            i = vpos;
        } else {
            bool inQuote = false;
            char qch = '\0';
            while (boot_args[i] != '\0') {
                if (!inQuote && isSpaceCh(boot_args[i])) {
                    break;
                }
                if (!inQuote && (boot_args[i] == '"' || boot_args[i] == '\'')) {
                    inQuote = true;
                    qch = boot_args[i];
                } else if (inQuote && boot_args[i] == qch) {
                    inQuote = false;
                }
                ++i;
            }
        }
    }
    return found;
}

extern "C" Tb376fcWifiBootMode tb376fc_wifi_resolve_boot_mode(const char *boot_args) {
    if (!boot_args) {
        return TB376FC_WIFI_MODE_OFF;
    }
    char val[68];
    /* Dedicated RO-probe override always wins */
    if (tb376fc_wifi_extract_boot_arg_str(boot_args, "tb376fc-wifi-ro-probe", val, sizeof(val))) {
        if (val[0] != '\0' && !(val[0] == '0' && val[1] == '\0')) {
            return TB376FC_WIFI_MODE_PROBE;
        }
    }
    bool explicitZero = false;
    Tb376fcWifiBootMode stageMode = TB376FC_WIFI_MODE_OFF;
    if (tb376fc_wifi_extract_boot_arg_str(boot_args, "tb376fc-wifi", val, sizeof(val))) {
        if (val[0] == '0' && val[1] == '\0') {
            explicitZero = true;
        } else if (val[0] == '1' && val[1] == '\0') {
            stageMode = TB376FC_WIFI_MODE_STAGE1;
        } else if (val[0] == '2' && val[1] == '\0') {
            stageMode = TB376FC_WIFI_MODE_STAGE2;
        } else if (val[0] == '3' && val[1] == '\0') {
            stageMode = TB376FC_WIFI_MODE_STAGE3;
        }
    }
    if (explicitZero) {
        return TB376FC_WIFI_MODE_OFF;
    }
    char ssid[68];
    if (tb376fc_wifi_extract_boot_arg_str(boot_args, "tb376fc-wifi-ssid", ssid, sizeof(ssid)) &&
        ssid[0] != '\0') {
        return TB376FC_WIFI_MODE_STAGE3;
    }
    if (stageMode == TB376FC_WIFI_MODE_STAGE3) {
        return TB376FC_WIFI_MODE_STAGE3;
    }
    if (tb376fc_wifi_extract_boot_arg_str(boot_args, "tb376fc-wifi-scan", val, sizeof(val)) &&
        val[0] != '\0' && !(val[0] == '0' && val[1] == '\0')) {
        return TB376FC_WIFI_MODE_STAGE2;
    }
    if (stageMode != TB376FC_WIFI_MODE_OFF) {
        return stageMode;
    }
    /* Legacy tb376fc-wifi-probe=1 (present in P5 base args) triggers harmless RO probe only when no active stage is requested */
    if (tb376fc_wifi_extract_boot_arg_str(boot_args, "tb376fc-wifi-probe", val, sizeof(val)) &&
        val[0] != '\0' && !(val[0] == '0' && val[1] == '\0')) {
        return TB376FC_WIFI_MODE_PROBE;
    }
    return TB376FC_WIFI_MODE_OFF;
}

extern "C" int tb376fc_wifi_parse_persist_mac(
    const uint8_t *buf,
    size_t len,
    uint8_t out_mac[6]) {
    if (!buf || !out_mac || len < 6u) {
        return TB376FC_WIFI_ERR_ARG;
    }
    static const char kKey[] = "Intf0MacAddress=";
    const size_t kLen = sizeof(kKey) - 1u;
    for (size_t i = 0u; i + kLen + 12u <= len; ++i) {
        bool hit = true;
        for (size_t k = 0u; k < kLen; ++k) {
            if (buf[i + k] != static_cast<uint8_t>(kKey[k])) {
                hit = false;
                break;
            }
        }
        if (!hit) {
            continue;
        }
        size_t p = i + kLen;
        uint8_t parsed[6];
        bool ok = true;
        for (size_t b = 0u; b < 6u; ++b) {
            if (p < len && (buf[p] == ':' || buf[p] == '-')) {
                ++p;
            }
            if (p + 2u > len) {
                ok = false;
                break;
            }
            const int hi = hexNibble(buf[p]);
            const int lo = hexNibble(buf[p + 1u]);
            if (hi < 0 || lo < 0) {
                ok = false;
                break;
            }
            parsed[b] = static_cast<uint8_t>((hi << 4) | lo);
            p += 2u;
        }
        if (ok) {
            bool nonZero = false;
            for (size_t b = 0u; b < 6u; ++b) {
                if (parsed[b] != 0u) {
                    nonZero = true;
                }
            }
            if (nonZero && (parsed[0] & 0x01u) == 0u) {
                p7Copy(out_mac, parsed, 6u);
                return TB376FC_WIFI_OK;
            }
        }
    }

    if (len == 6u) {
        bool nonZero = false;
        bool allFf = true;
        for (size_t b = 0u; b < 6u; ++b) {
            if (buf[b] != 0u) {
                nonZero = true;
            }
            if (buf[b] != 0xffu) {
                allFf = false;
            }
        }
        if (nonZero && !allFf && (buf[0] & 0x01u) == 0u) {
            p7Copy(out_mac, buf, 6u);
            return TB376FC_WIFI_OK;
        }
    }
    return TB376FC_WIFI_ERR_FORMAT;
}

/* ========================================================================== */
/* 2. Exact QRTR v1 (32B) & v2/ver=3 (16B) Wire Framing (verified in qrtr.ko) */
/* ========================================================================== */

extern "C" size_t tb376fc_wifi_qrtr_pack_dual(
    uint8_t hdr_ver,
    uint32_t src_node,
    uint32_t src_port,
    uint32_t dst_node,
    uint32_t dst_port,
    uint32_t pkt_type,
    const void *payload,
    size_t payload_len,
    uint8_t *out_buf,
    size_t out_cap) {
    if (!out_buf || payload_len == 0u || !payload || payload_len > 0x00ffffffu) {
        return 0u;
    }
    const size_t alignedPayload = (payload_len + 3u) & ~static_cast<size_t>(3u);
    if (hdr_ver == 3u) {
        /* QRTR_PROTO_VER_2 (ver == 3): 16-byte header + 4B-padded payload */
        const size_t total = 16u + alignedPayload;
        if (total > out_cap) {
            return 0u;
        }
        const uint16_t sp16 = (src_port == TB376FC_WIFI_QRTR_PORT_CTRL)
                                  ? UINT16_C(0xfffe)
                                  : static_cast<uint16_t>(src_port & 0xffffu);
        const uint16_t dp16 = (dst_port == TB376FC_WIFI_QRTR_PORT_CTRL)
                                  ? UINT16_C(0xfffe)
                                  : static_cast<uint16_t>(dst_port & 0xffffu);
        out_buf[0] = 3u;
        out_buf[1] = static_cast<uint8_t>(pkt_type & 0xffu);
        out_buf[2] = 0u;
        out_buf[3] = 0u;
        wrLe32(out_buf + 4u, static_cast<uint32_t>(payload_len));
        wrLe16(out_buf + 8u, static_cast<uint16_t>(src_node & 0xffffu));
        wrLe16(out_buf + 10u, sp16);
        wrLe16(out_buf + 12u, static_cast<uint16_t>(dst_node & 0xffffu));
        wrLe16(out_buf + 14u, dp16);
        p7Zero(out_buf + 16u, alignedPayload);
        p7Copy(out_buf + 16u, payload, payload_len);
        return total;
    }
    /* QRTR_PROTO_VER_1 (ver == 1): 32-byte header + 4B-padded payload */
    const size_t total = 32u + alignedPayload;
    if (total > out_cap) {
        return 0u;
    }
    wrLe32(out_buf + 0u, 1u);
    wrLe32(out_buf + 4u, pkt_type);
    wrLe32(out_buf + 8u, src_node);
    wrLe32(out_buf + 12u, src_port);
    wrLe32(out_buf + 16u, 0u); /* confirm_rx */
    wrLe32(out_buf + 20u, static_cast<uint32_t>(payload_len));
    wrLe32(out_buf + 24u, dst_node);
    wrLe32(out_buf + 28u, dst_port);
    p7Zero(out_buf + 32u, alignedPayload);
    p7Copy(out_buf + 32u, payload, payload_len);
    return total;
}

extern "C" size_t tb376fc_wifi_qrtr_pack_v1(
    uint32_t src_node,
    uint32_t src_port,
    uint32_t dst_node,
    uint32_t dst_port,
    uint32_t pkt_type,
    const void *payload,
    size_t payload_len,
    uint8_t *out_buf,
    size_t out_cap) {
    return tb376fc_wifi_qrtr_pack_dual(
        1u, src_node, src_port, dst_node, dst_port, pkt_type, payload, payload_len, out_buf, out_cap);
}

extern "C" int tb376fc_wifi_qrtr_unpack_ex(
    const uint8_t *frame,
    size_t frame_len,
    uint8_t *out_ver,
    uint32_t *out_pkt_type,
    uint32_t *out_src_node,
    uint32_t *out_src_port,
    uint32_t *out_dst_node,
    uint32_t *out_dst_port,
    bool *out_confirm_rx,
    const uint8_t **out_payload,
    size_t *out_payload_len) {
    if (!frame || frame_len < 16u || (frame_len & 3u) != 0u) {
        return TB376FC_WIFI_ERR_FORMAT;
    }
    const uint8_t ver = frame[0];
    if (ver == 3u) {
        const uint8_t pktType = frame[1];
        const uint8_t flags = frame[2];
        const uint8_t optLen = frame[3];
        const uint32_t sz = rdLe32(frame + 4u);
        const size_t hdrLen = 16u + static_cast<size_t>(optLen);
        const size_t alignedSz = (static_cast<size_t>(sz) + 3u) & ~static_cast<size_t>(3u);
        if (sz == 0u || hdrLen > frame_len || hdrLen + alignedSz > frame_len) {
            return TB376FC_WIFI_ERR_FORMAT;
        }
        uint32_t sNode = rdLe16(frame + 8u);
        uint32_t sPort = rdLe16(frame + 10u);
        uint32_t dNode = rdLe16(frame + 12u);
        uint32_t dPort = rdLe16(frame + 14u);
        if (sPort == 0xfffeu || sPort == 0xffffu) sPort = TB376FC_WIFI_QRTR_PORT_CTRL;
        if (dPort == 0xfffeu || dPort == 0xffffu) dPort = TB376FC_WIFI_QRTR_PORT_CTRL;
        if (out_ver) *out_ver = 3u;
        if (out_pkt_type) *out_pkt_type = pktType;
        if (out_src_node) *out_src_node = sNode;
        if (out_src_port) *out_src_port = sPort;
        if (out_dst_node) *out_dst_node = dNode;
        if (out_dst_port) *out_dst_port = dPort;
        if (out_confirm_rx) *out_confirm_rx = ((flags & 0x01u) != 0u);
        if (out_payload) *out_payload = frame + hdrLen;
        if (out_payload_len) *out_payload_len = sz;
        return TB376FC_WIFI_OK;
    }
    if (ver == 1u && frame_len >= 32u && rdLe32(frame + 0u) == 1u) {
        const uint32_t pktType = rdLe32(frame + 4u);
        const uint32_t sNode = rdLe32(frame + 8u);
        const uint32_t sPort = rdLe32(frame + 12u);
        const uint32_t confirmRx = rdLe32(frame + 16u);
        const uint32_t sz = rdLe32(frame + 20u);
        const uint32_t dNode = rdLe32(frame + 24u);
        const uint32_t dPort = rdLe32(frame + 28u);
        const size_t alignedSz = (static_cast<size_t>(sz) + 3u) & ~static_cast<size_t>(3u);
        if (sz == 0u || 32u + alignedSz > frame_len) {
            return TB376FC_WIFI_ERR_FORMAT;
        }
        if (out_ver) *out_ver = 1u;
        if (out_pkt_type) *out_pkt_type = pktType;
        if (out_src_node) *out_src_node = sNode;
        if (out_src_port) *out_src_port = sPort;
        if (out_dst_node) *out_dst_node = dNode;
        if (out_dst_port) *out_dst_port = dPort;
        if (out_confirm_rx) *out_confirm_rx = (confirmRx != 0u);
        if (out_payload) *out_payload = frame + 32u;
        if (out_payload_len) *out_payload_len = sz;
        return TB376FC_WIFI_OK;
    }
    return TB376FC_WIFI_ERR_FORMAT;
}

extern "C" int tb376fc_wifi_qrtr_unpack(
    const uint8_t *frame,
    size_t frame_len,
    uint8_t *out_ver,
    uint32_t *out_pkt_type,
    uint32_t *out_src_node,
    uint32_t *out_src_port,
    const uint8_t **out_payload,
    size_t *out_payload_len) {
    return tb376fc_wifi_qrtr_unpack_ex(
        frame, frame_len, out_ver, out_pkt_type, out_src_node, out_src_port,
        nullptr, nullptr, nullptr, out_payload, out_payload_len);
}

/* ========================================================================== */
/* 3. Exact QMI WLFW (0x45, v1, inst 0) Encoders & RX State Machine           */
/* ========================================================================== */

extern "C" void tb376fc_wifi_wlfw_init(Tb376fcWifiWlfwSession *sess) {
    if (!sess) {
        return;
    }
    p7Zero(sess, sizeof(*sess));
    sess->state = TB376FC_WIFI_WLFW_IDLE;
    sess->qrtr_local_node = 1u;
    sess->qrtr_local_port = 0x4001u;
    sess->qrtr_hdr_ver = 3u; /* Default to Linux 6.6 QRTR v2 (ver=3); adapts to peer HELLO */
    sess->next_txn_id = 1u;
    sess->dev_info.bar_pa = TB376FC_WIFI_NON_SEC_BAR_PA;
    sess->dev_info.bar_size = static_cast<uint32_t>(TB376FC_WIFI_NON_SEC_BAR_SIZE);
    sess->dev_info.chip_id = TB376FC_WIFI_CHIP_ID_ORNE;
    sess->dev_info.chip_family = TB376FC_WIFI_CHIP_FAMILY_ORNE;
    sess->dev_info.board_id = TB376FC_WIFI_BOARD_ID_DEFAULT;
    sess->dev_info.soc_info = TB376FC_WIFI_SOC_INFO_ORNE;
}

extern "C" int tb376fc_wifi_wlfw_encode_ind_register(
    uint16_t txn_id,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    QmiWriter w;
    qmiBeginReq(&w, out_qmi, out_cap, TB376FC_WIFI_WLFW_IND_REGISTER_REQ, txn_id);
    qmiPutU8(&w, 0x10u, 1u); /* fw_ready_enable */
    qmiPutU8(&w, 0x14u, 1u); /* msa_ready_enable */
    qmiPutU32(&w, 0x15u, TB376FC_WIFI_WLFW_CLIENT_ID_LENK); /* pin_connect_result / 'LENK' */
    qmiPutU8(&w, 0x18u, 1u); /* rejuvenate_enable */
    qmiPutU8(&w, 0x1bu, 1u); /* fw_init_done_enable */
    qmiPutU8(&w, 0x1cu, 1u);
    qmiPutU8(&w, 0x1du, 1u);
    qmiPutU8(&w, 0x1eu, 1u); /* cal_done_enable */
    qmiPutU8(&w, 0x1fu, 1u); /* qdss_trace_req_mem_enable */
    qmiPutU8(&w, 0x23u, 1u); /* m3_dump_upload_req_enable */
    qmiPutU8(&w, 0x25u, 1u);
    return qmiFinish(&w, out_len);
}

extern "C" int tb376fc_wifi_wlfw_encode_host_cap(
    uint16_t txn_id,
    uint64_t iova_start,
    uint64_t iova_span,
    uint64_t msa_pa,
    uint64_t msa_size,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    if (tb376fc_wifi_is_forbidden_pa(msa_pa, msa_size)) {
        return TB376FC_WIFI_ERR_FORBIDDEN_PA;
    }
    QmiWriter w;
    qmiBeginReq(&w, out_qmi, out_cap, TB376FC_WIFI_WLFW_HOST_CAP_REQ, txn_id);
    qmiPutU32(&w, 0x10u, 1u); /* num_clients */
    qmiPutU8(&w, 0x14u, 1u);  /* bdf_support */
    qmiPutU8(&w, 0x1au, 0u);  /* cal_done (0 -> run cold calibration) */
    uint8_t *ddr = qmiAllocTlv(&w, 0x1fu, 48u); /* 3 * {u64 start, u64 size} */
    if (ddr) {
        wrLe64(ddr + 0u, iova_start);
        wrLe64(ddr + 8u, iova_span);
        wrLe64(ddr + 16u, msa_pa);
        wrLe64(ddr + 24u, msa_size);
        wrLe64(ddr + 32u, 0ull);
        wrLe64(ddr + 40u, 0ull);
    }
    qmiPutU32(&w, 0x20u, 2u); /* host_build_type = WLAN_HOST_BUILD_TYPE_PRIMARY_V01 (2) */
    qmiPutU8(&w, 0x21u, 1u);  /* mlo_capable */
    qmiPutU16(&w, 0x22u, 0u); /* mlo_chip_id */
    qmiPutU8(&w, 0x23u, 0u);  /* mlo_group_id */
    qmiPutU16(&w, 0x24u, 32u);/* max_mlo_peer */
    qmiPutU8(&w, 0x25u, 1u);  /* mlo_num_chips */
    uint8_t *chipInfo = qmiAllocTlv(&w, 0x26u, 18u); /* 3 * 6B static array (icnss2.ko:0x160b4..0x160cc for 0x7750) */
    if (chipInfo) {
        p7Zero(chipInfo, 18u);
        chipInfo[0] = 0u; /* chip_id */
        chipInfo[1] = 1u; /* num_local_links */
        chipInfo[2] = 0u; /* hw_link_id[0] */
        chipInfo[3] = 0u; /* hw_link_id[1] (icnss2.ko:0x160c8 strh w9=1 at +0x148 -> [1]=1,[2]=0; [3]=0!) */
        chipInfo[4] = 1u; /* valid_mlo_link_id[0] (icnss2.ko:0x160cc strb w9=1 at +0x14b) */
        chipInfo[5] = 0u; /* valid_mlo_link_id[1] */
    }
    /* Exact stock Android TB376FC icnss2.ko (debugfs-p3-extra.txt L322..327, icnss2.ko:0x5f54..0x6040 + 0x161b4..0x165a4,
     * wlan_firmware_service.ko:wlfw_host_cap_req_msg_v01_ei .data+0x34c0, wpss.b06:0xc05b183c..0xc05b1850):
     * - TLV 0x27 feature_list = 0x40 (bit 6 ONLY; bit 0=1 causes wpss.b06:0xc0597aa4 to clobber TLMM GPIOs 44/45/60/61!)
     * - TLV 0x2c ddr_type     = 8 (LPDDR5, stored by wpss.b06:0xc05b1a08 into memb(reg25+0x378)).
     * - TLV 0x2d gpio_num[6]  = {wlan_en=35, bt_en=0xffff, host_sol=132, dev_sol=32, sw_ctrl=80, reset_b=0xffff}
     *   (DATA_LEN u8=6 + 6*le32 -> wpss.b06 0xc0bfaad4=35, 0xc0bfaadc=132, 0xc0bfaae0=32, 0xc0bfaae4=80;
     *    without TLV 0x2d all 4 default to GPIO 0, aliasing wlan_en/host_sol/dev_sol(WDT ISR)/sw_ctrl onto GPIO 0!). */
    qmiPutU64(&w, 0x27u, UINT64_C(0x40)); /* feature_list */
    qmiPutU32(&w, 0x2cu, UINT32_C(8));    /* ddr_type = 8 */
    uint8_t *gpioNum = qmiAllocTlv(&w, 0x2du, 25u); /* 1B count(6) + 6 * le32 */
    if (gpioNum) {
        gpioNum[0] = 6u;
        wrLe32(gpioNum + 1u + 0u * 4u, TB376FC_WIFI_GPIO_WLAN_EN);  /* [0] wlan-en-gpio  = 35     -> 0xc0bfaad4 */
        wrLe32(gpioNum + 1u + 1u * 4u, UINT32_C(0xffff));              /* [1] bt-en-gpio    = 0xffff -> 0xc0bfaad8 */
        wrLe32(gpioNum + 1u + 2u * 4u, TB376FC_WIFI_GPIO_HOST_SOL); /* [2] host-sol-gpio = 132    -> 0xc0bfaadc */
        wrLe32(gpioNum + 1u + 3u * 4u, TB376FC_WIFI_GPIO_DEV_SOL);  /* [3] dev-sol-gpio  = 32     -> 0xc0bfaae0 */
        wrLe32(gpioNum + 1u + 4u * 4u, TB376FC_WIFI_GPIO_SW_CTRL);  /* [4] sw-ctrl-gpio  = 80     -> 0xc0bfaae4 */
        wrLe32(gpioNum + 1u + 5u * 4u, UINT32_C(0xffff));              /* [5] reset-b-gpio  = 0xffff -> 0xc0bfaae8 */
    }
    return qmiFinish(&w, out_len);
}

extern "C" int tb376fc_wifi_wlfw_encode_msa_info(
    uint16_t txn_id,
    uint64_t msa_pa,
    uint32_t msa_size,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    if (msa_size == 0u || tb376fc_wifi_is_forbidden_pa(msa_pa, msa_size)) {
        return TB376FC_WIFI_ERR_FORBIDDEN_PA;
    }
    QmiWriter w;
    qmiBeginReq(&w, out_qmi, out_cap, TB376FC_WIFI_WLFW_MSA_INFO_REQ, txn_id);
    qmiPutU64(&w, 0x01u, msa_pa);
    qmiPutU32(&w, 0x02u, msa_size);
    return qmiFinish(&w, out_len);
}

extern "C" int tb376fc_wifi_wlfw_encode_empty_req(
    uint16_t msg_id,
    uint16_t txn_id,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    QmiWriter w;
    qmiBeginReq(&w, out_qmi, out_cap, msg_id, txn_id);
    return qmiFinish(&w, out_len);
}

extern "C" int tb376fc_wifi_wlfw_encode_bdf_chunk_ex(
    uint16_t txn_id,
    uint32_t file_id,
    uint8_t bdf_type,
    uint32_t total_size,
    uint32_t seg_id,
    const uint8_t *chunk,
    uint16_t chunk_len,
    uint8_t is_end,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    if (!chunk || chunk_len == 0u || chunk_len > 6144u) {
        return TB376FC_WIFI_ERR_ARG;
    }
    /* Exact icnss2.ko:0x12c50..0x12c98 wire layout:
     *   0x01 U8 valid=1, 0x10 S32 file_id=board_id (0xff), 0x11 U32 total_size,
     *   0x12 U32 seg_id, 0x13 u16+data (<=6144B), 0x14 U8 end, 0x15 U8 bdf_type (4=REGDB, 1=ELF)
     */
    QmiWriter w;
    qmiBeginReq(&w, out_qmi, out_cap, TB376FC_WIFI_WLFW_BDF_DOWNLOAD_REQ, txn_id);
    qmiPutU8(&w, 0x01u, 1u);
    qmiPutU32(&w, 0x10u, file_id);
    qmiPutU32(&w, 0x11u, total_size);
    qmiPutU32(&w, 0x12u, seg_id);
    uint8_t *dataTlv = qmiAllocTlv(&w, 0x13u, static_cast<uint16_t>(2u + chunk_len));
    if (dataTlv) {
        wrLe16(dataTlv, chunk_len);
        p7Copy(dataTlv + 2u, chunk, chunk_len);
    }
    qmiPutU8(&w, 0x14u, is_end ? 1u : 0u);
    qmiPutU8(&w, 0x15u, bdf_type);
    return qmiFinish(&w, out_len);
}

extern "C" int tb376fc_wifi_wlfw_encode_bdf_chunk(
    uint16_t txn_id,
    uint8_t bdf_type,
    uint32_t total_size,
    uint32_t seg_id,
    const uint8_t *chunk,
    uint16_t chunk_len,
    uint8_t is_end,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    return tb376fc_wifi_wlfw_encode_bdf_chunk_ex(
        txn_id, TB376FC_WIFI_BOARD_ID_DEFAULT, bdf_type, total_size, seg_id,
        chunk, chunk_len, is_end, out_qmi, out_cap, out_len);
}

extern "C" int tb376fc_wifi_wlfw_encode_ucode_info(
    uint16_t msg_id,
    uint16_t txn_id,
    uint64_t iova_addr,
    uint32_t size,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    if (size == 0u || (msg_id != TB376FC_WIFI_WLFW_M3_INFO_REQ &&
                       msg_id != TB376FC_WIFI_WLFW_AUX_UC_INFO_REQ)) {
        return TB376FC_WIFI_ERR_ARG;
    }
    if (iova_addr < TB376FC_WIFI_IOVA_START ||
        iova_addr + size > TB376FC_WIFI_IOVA_END) {
        return TB376FC_WIFI_ERR_BOUNDS;
    }
    QmiWriter w;
    qmiBeginReq(&w, out_qmi, out_cap, msg_id, txn_id);
    qmiPutU64(&w, 0x01u, iova_addr);
    qmiPutU32(&w, 0x02u, size);
    return qmiFinish(&w, out_len);
}

extern "C" int tb376fc_wifi_wlfw_encode_qdss_cfg_chunk(
    uint16_t txn_id,
    uint32_t total_size,
    uint32_t seg_id,
    const uint8_t *chunk,
    uint16_t chunk_len,
    uint8_t is_end,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    if (!chunk || chunk_len == 0u || chunk_len > 6144u) {
        return TB376FC_WIFI_ERR_ARG;
    }
    QmiWriter w;
    qmiBeginReq(&w, out_qmi, out_cap, TB376FC_WIFI_WLFW_QDSS_TRACE_CONFIG_DNLD_REQ, txn_id);
    qmiPutU32(&w, 0x10u, total_size);
    qmiPutU32(&w, 0x11u, seg_id);
    uint8_t *dataTlv = qmiAllocTlv(&w, 0x12u, static_cast<uint16_t>(2u + chunk_len));
    if (dataTlv) {
        wrLe16(dataTlv, chunk_len);
        p7Copy(dataTlv + 2u, chunk, chunk_len);
    }
    qmiPutU8(&w, 0x13u, is_end ? 1u : 0u);
    return qmiFinish(&w, out_len);
}

extern "C" int tb376fc_wifi_wlfw_encode_wlan_mode(
    uint16_t txn_id,
    uint32_t mode,
    bool hw_debug,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    QmiWriter w;
    qmiBeginReq(&w, out_qmi, out_cap, TB376FC_WIFI_WLFW_WLAN_MODE_REQ, txn_id);
    qmiPutU32(&w, 0x01u, mode);
    qmiPutU8(&w, 0x10u, hw_debug ? 1u : 0u);
    return qmiFinish(&w, out_len);
}

extern "C" int tb376fc_wifi_wlfw_encode_wlan_cfg_7750(
    uint16_t txn_id,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    QmiWriter w;
    qmiBeginReq(&w, out_qmi, out_cap, TB376FC_WIFI_WLFW_WLAN_CFG_REQ, txn_id);

    /* TLV 0x10: host_version string ("QCA_CLD3", 8 chars, no NUL in QMI string) */
    static const char kHostVer[] = "QCA_CLD3";
    uint8_t *hv = qmiAllocTlv(&w, 0x10u, 8u);
    if (hv) {
        p7Copy(hv, kHostVer, 8u);
    }

    /* TLV 0x11: tgt_cfg (u8 len=9 + 9 * 20B wlfw_ce_tgt_pipe_cfg_s_v01) */
    uint8_t *ceTlv = qmiAllocTlv(&w, 0x11u, static_cast<uint16_t>(1u + 9u * 20u));
    if (ceTlv) {
        ceTlv[0] = 9u;
        for (size_t i = 0u; i < 9u; ++i) {
            uint8_t *e = ceTlv + 1u + i * 20u;
            wrLe32(e + 0u, kTargetCeCfg7750[i].pipenum);
            wrLe32(e + 4u, kTargetCeCfg7750[i].pipedir);
            wrLe32(e + 8u, kTargetCeCfg7750[i].nentries);
            wrLe32(e + 12u, kTargetCeCfg7750[i].nbytes_max);
            wrLe32(e + 16u, kTargetCeCfg7750[i].flags);
        }
    }

    /* TLV 0x12: svc_cfg (u8 len=15 + 15 * 12B wlfw_ce_svc_pipe_cfg_s_v01) */
    uint8_t *svcTlv = qmiAllocTlv(&w, 0x12u, static_cast<uint16_t>(1u + 15u * 12u));
    if (svcTlv) {
        svcTlv[0] = 15u;
        for (size_t i = 0u; i < 15u; ++i) {
            uint8_t *e = svcTlv + 1u + i * 12u;
            wrLe32(e + 0u, kSvcToCeMap7750[i].service_id);
            wrLe32(e + 4u, kSvcToCeMap7750[i].pipedir);
            wrLe32(e + 8u, kSvcToCeMap7750[i].pipenum);
        }
    }

    /* Note: stock icnss2.ko:0x15be8..0x15cf4 for 0x7750 sends ONLY TLVs 0x10, 0x11, 0x12 (+ opt 0x17), never 0x16 */
    return qmiFinish(&w, out_len);
}

extern "C" int tb376fc_wifi_wlfw_encode_u8_opt10(
    uint16_t msg_id,
    uint16_t txn_id,
    uint8_t val,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    QmiWriter w;
    qmiBeginReq(&w, out_qmi, out_cap, msg_id, txn_id);
    qmiPutU8(&w, 0x10u, val);
    return qmiFinish(&w, out_len);
}

extern "C" int tb376fc_wifi_wlfw_encode_s32_opt10(
    uint16_t msg_id,
    uint16_t txn_id,
    int32_t val,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    QmiWriter w;
    qmiBeginReq(&w, out_qmi, out_cap, msg_id, txn_id);
    qmiPutU32(&w, 0x10u, static_cast<uint32_t>(val));
    return qmiFinish(&w, out_len);
}

extern "C" int tb376fc_wifi_wlfw_encode_cal_report(
    uint16_t txn_id,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    QmiWriter w;
    qmiBeginReq(&w, out_qmi, out_cap, TB376FC_WIFI_WLFW_CAL_REPORT_REQ, txn_id);
    /* Mandatory TLV 0x01: u8_len(5) + 5 * s32(0,1,2,3,4) [XO, RX, TX, IQ, DPD] */
    uint8_t *meta = qmiAllocTlv(&w, 0x01u, 21u);
    if (meta) {
        meta[0] = 5u;
        for (uint32_t i = 0u; i < 5u; ++i) {
            wrLe32(meta + 1u + i * 4u, i);
        }
    }
    qmiPutU8(&w, 0x10u, 0u);
    return qmiFinish(&w, out_len);
}

static uint32_t gWlfwLastCprMv = 0u;
static uint32_t gWlfwLastCapTlvs = 0u;

extern "C" uint32_t tb376fc_wifi_wlfw_last_cpr_mv(void) {
    return gWlfwLastCprMv;
}

extern "C" uint32_t tb376fc_wifi_wlfw_last_cap_tlvs(void) {
    return gWlfwLastCapTlvs;
}

extern "C" int tb376fc_wifi_wlfw_handle_rx_qmi(
    Tb376fcWifiWlfwSession *sess,
    const uint8_t *qmi_pkt,
    size_t qmi_len) {
    if (!sess || !qmi_pkt) {
        return TB376FC_WIFI_ERR_ARG;
    }
    if (qmi_len < 7u) {
        return TB376FC_WIFI_ERR_FORMAT;
    }
    const uint8_t msgType = qmi_pkt[0];
    const uint16_t msgId = rdLe16(qmi_pkt + 3u);
    const uint16_t bodyLen = rdLe16(qmi_pkt + 5u);
    if (7u + static_cast<size_t>(bodyLen) > qmi_len) {
        return TB376FC_WIFI_ERR_FORMAT;
    }
    if (msgType == TB376FC_WIFI_QMI_TYPE_RESP && msgId == TB376FC_WIFI_WLFW_CAP_REQ) {
        gWlfwLastCprMv = 0u;
        gWlfwLastCapTlvs = 0u;
    }

    /* Validate & walk TLVs */
    bool sawRespResult = false;
    uint16_t qmiResult = 0u;
    uint16_t qmiError = 0u;
    size_t pos = 7u;
    const size_t end = 7u + static_cast<size_t>(bodyLen);
    while (pos < end) {
        if (pos + 3u > end) {
            return TB376FC_WIFI_ERR_FORMAT;
        }
        const uint8_t tag = qmi_pkt[pos];
        const uint16_t tlen = rdLe16(qmi_pkt + pos + 1u);
        pos += 3u;
        if (pos + static_cast<size_t>(tlen) > end) {
            return TB376FC_WIFI_ERR_FORMAT;
        }
        const uint8_t *val = qmi_pkt + pos;
        if (msgType == TB376FC_WIFI_QMI_TYPE_RESP && tag == 0x02u && tlen >= 4u) {
            sawRespResult = true;
            qmiResult = rdLe16(val + 0u);
            qmiError = rdLe16(val + 2u);
        } else if (msgType == TB376FC_WIFI_QMI_TYPE_RESP &&
                   msgId == TB376FC_WIFI_WLFW_CAP_REQ) {
            if (tag >= 0x10u && tag < 0x30u) {
                gWlfwLastCapTlvs |= (UINT32_C(1) << (tag - 0x10u));
            }
            if (tag == 0x10u && tlen >= 8u) {
                sess->dev_info.chip_id = rdLe32(val + 0u);
                sess->dev_info.chip_family = rdLe32(val + 4u);
            } else if (tag == 0x11u && tlen >= 4u) {
                sess->dev_info.board_id = rdLe32(val);
            } else if (tag == 0x12u && tlen >= 4u) {
                sess->dev_info.soc_info = rdLe32(val);
            } else if (tag == 0x13u && tlen >= 4u) {
                sess->dev_info.fw_version = rdLe32(val);
            } else if (tag == 0x14u && tlen > 0u) {
                const size_t copyN = (tlen < sizeof(sess->dev_info.fw_build_id) - 1u)
                                         ? static_cast<size_t>(tlen)
                                         : (sizeof(sess->dev_info.fw_build_id) - 1u);
                p7Copy(sess->dev_info.fw_build_id, val, copyN);
                sess->dev_info.fw_build_id[copyN] = '\0';
            } else if (tag == 0x16u && tlen >= 4u) {
                /* Exact wlan_firmware_service.ko wlfw_cap_resp_msg_v01_ei (.data+0x1aa0, off=0xd0/0xd4)
                 * + icnss2.ko:0x12148: TLV 0x16 is cpr_info { u32 voltage_mv } (bit 6 in cap_tlvs -> 934 mV). */
                gWlfwLastCprMv = rdLe32(val);
            }
        } else if (msgType == TB376FC_WIFI_QMI_TYPE_RESP &&
                   msgId == TB376FC_WIFI_WLFW_DEVICE_INFO_REQ) {
            if (tag == 0x10u && tlen >= 8u) {
                const uint64_t bpa = rdLe64(val);
                if (bpa != 0ull && !tb376fc_wifi_is_forbidden_pa(bpa, 0x1000ull)) {
                    sess->dev_info.bar_pa = bpa;
                }
            } else if (tag == 0x11u && tlen >= 4u) {
                const uint32_t bsz = rdLe32(val);
                if (bsz >= TB376FC_WIFI_CE0_DST_STATUS_HP_OFF + 0x10000u) {
                    sess->dev_info.bar_size = bsz;
                }
            } else if (tag == 0x12u && tlen >= 8u) {
                sess->dev_info.mhi_state_pa = rdLe64(val);
            } else if (tag == 0x13u && tlen >= 4u) {
                sess->dev_info.mhi_state_size = rdLe32(val);
            }
        }
        pos += static_cast<size_t>(tlen);
    }

    if (msgType == TB376FC_WIFI_QMI_TYPE_IND) {
        if (msgId == TB376FC_WIFI_WLFW_MSA_READY_IND) {
            sess->msa_ready_ind_seen = true;
            if (sess->state < TB376FC_WIFI_WLFW_MSA_READY) {
                sess->state = TB376FC_WIFI_WLFW_MSA_READY;
            }
        } else if (msgId == TB376FC_WIFI_WLFW_FW_INIT_DONE_IND) {
            sess->fw_init_done_seen = true;
            if (sess->state < TB376FC_WIFI_WLFW_FW_INIT_DONE) {
                sess->state = TB376FC_WIFI_WLFW_FW_INIT_DONE;
            }
        } else if (msgId == TB376FC_WIFI_WLFW_PIN_CONNECT_RESULT_IND) {
            sess->pin_connect_seen = true;
        } else if (msgId == TB376FC_WIFI_WLFW_CAL_DONE_IND) {
            sess->cal_done_seen = true;
            if (sess->state < TB376FC_WIFI_WLFW_CAL_DONE) {
                sess->state = TB376FC_WIFI_WLFW_CAL_DONE;
            }
        } else if (msgId == TB376FC_WIFI_WLFW_FW_READY_IND) {
            sess->fw_ready_seen = true;
            if (sess->state < TB376FC_WIFI_WLFW_FW_READY) {
                sess->state = TB376FC_WIFI_WLFW_FW_READY;
            }
        }
        return TB376FC_WIFI_OK;
    }

    if (msgType == TB376FC_WIFI_QMI_TYPE_RESP) {
        sess->last_resp_msg_id = msgId;
        sess->last_qmi_result = sawRespResult ? qmiResult : 0u;
        sess->last_qmi_error = sawRespResult ? qmiError : 0u;
        if (sawRespResult && qmiResult != 0u) {
            return TB376FC_WIFI_ERR_QMI;
        }
        switch (msgId) {
        case TB376FC_WIFI_WLFW_IND_REGISTER_REQ:
            sess->state = TB376FC_WIFI_WLFW_IND_REGISTERED;
            break;
        case TB376FC_WIFI_WLFW_HOST_CAP_REQ:
            sess->state = TB376FC_WIFI_WLFW_HOST_CAP_DONE;
            break;
        case TB376FC_WIFI_WLFW_MSA_READY_REQ:
            sess->state = TB376FC_WIFI_WLFW_MSA_READY;
            break;
        case TB376FC_WIFI_WLFW_CAP_REQ:
            sess->state = TB376FC_WIFI_WLFW_TARGET_CAP_DONE;
            break;
        case TB376FC_WIFI_WLFW_DEVICE_INFO_REQ:
            sess->state = TB376FC_WIFI_WLFW_DEVICE_INFO_DONE;
            break;
        case TB376FC_WIFI_WLFW_M3_INFO_REQ:
            sess->state = TB376FC_WIFI_WLFW_PHY_UCODE_DONE;
            break;
        case TB376FC_WIFI_WLFW_AUX_UC_INFO_REQ:
            sess->state = TB376FC_WIFI_WLFW_AUX_UCODE_DONE;
            break;
        case TB376FC_WIFI_WLFW_WLAN_CFG_REQ:
            sess->state = TB376FC_WIFI_WLFW_WLAN_CFG_DONE;
            break;
        case TB376FC_WIFI_WLFW_INI_REQ:
            sess->state = TB376FC_WIFI_WLFW_INI_DONE;
            break;
        case TB376FC_WIFI_WLFW_WLAN_MODE_REQ:
            if (sess->fw_ready_seen || sess->cal_done_seen) {
                sess->state = TB376FC_WIFI_WLFW_MISSION_MODE;
            } else {
                sess->state = TB376FC_WIFI_WLFW_COLD_CAL_SENT;
            }
            break;
        default:
            break;
        }
        return TB376FC_WIFI_OK;
    }

    return TB376FC_WIFI_ERR_FORMAT;
}
