/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Binary-Verified WCN7750 WMI Association/MgmtTX/Keys
 *               and HAL SRNG 802.3 Data Plane Codecs.
 *
 * Strictly general-regs-only: 0 FP/SIMD, 0 libc/WC builtins, 0 __mod_init_func.
 */

#include "Tb376fcWcn7750Datapath.h"
#include "Tb376fcWcn7750Internal.h"

using namespace tb376fc_wifi_priv;

namespace {

static inline uint32_t wmiTlvHdr(uint16_t tag, uint16_t len) {
    return (static_cast<uint32_t>(tag) << 16) | static_cast<uint32_t>(len);
}

static inline size_t align4(size_t n) {
    return (n + 3u) & ~static_cast<size_t>(3u);
}

static uint8_t *beginWmiCmd(
    uint8_t htc_ep,
    uint32_t cmd_id,
    size_t wmi_tlv_bytes,
    uint8_t *out_pkt,
    size_t out_cap,
    size_t *out_total) {
    const size_t wmiPay = 4u + wmi_tlv_bytes;
    const size_t total = 8u + wmiPay;
    if (!out_pkt || total > out_cap || wmiPay > 0xffffu) {
        if (out_total) *out_total = 0u;
        return nullptr;
    }
    wcnZero(out_pkt, total);
    out_pkt[0] = htc_ep;
    out_pkt[1] = TB376FC_WIFI_HTC_FLAG_NEED_CRED_UPD;
    wrLe16(out_pkt + 2u, static_cast<uint16_t>(wmiPay));
    wrLe32(out_pkt + 8u, cmd_id);
    if (out_total) *out_total = total;
    return out_pkt + 12u;
}

static inline void wrMacPair(uint8_t *dst8, const uint8_t mac[6]) {
    wrLe32(dst8 + 0u, rdLe32(mac + 0u));
    wrLe32(dst8 + 4u, static_cast<uint32_t>(rdLe16(mac + 4u)));
}

static bool stripHtcWmiEvt(
    const uint8_t *htc_pkt,
    size_t htc_len,
    uint32_t *out_evt_id,
    const uint8_t **out_tlvs,
    size_t *out_tlv_len) {
    if (!htc_pkt || htc_len < 12u) return false;
    const uint8_t flags = htc_pkt[1];
    uint16_t payLen = rdLe16(htc_pkt + 2u);
    if (8u + static_cast<size_t>(payLen) > htc_len) return false;
    if ((flags & 0x02u) != 0u) {
        const uint8_t trailer = htc_pkt[4];
        if (trailer > payLen) return false;
        payLen = static_cast<uint16_t>(payLen - trailer);
    }
    if (payLen < 4u) return false;
    *out_evt_id = rdLe32(htc_pkt + 8u) & 0x00ffffffu;
    *out_tlvs = htc_pkt + 12u;
    *out_tlv_len = static_cast<size_t>(payLen - 4u);
    return true;
}

}  // namespace

extern "C" size_t tb376fc_wcn_wmi_stop_scan(
    uint8_t htc_ep, uint32_t vdev_id, uint32_t req_type,
    uint8_t *out_pkt, size_t out_cap) {
    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(htc_ep, TB376FC_WCN_WMI_STOP_SCAN_CMDID, 0x18u, out_pkt, out_cap, &total);
    if (!wmi) return 0u;
    /* Exact qca_cld3_wcn7750.ko send_scan_stop_cmd_tlv (0x138484, .rodata+0x18253c):
     *   1(ONE)->0x00000000, 2(VAP_ALL)->0x01000000, 3(ALL)->0x04000000, 4(PDEV)->0x02000000 */
    uint32_t wireReqType = req_type;
    if (req_type == 1u) {
        wireReqType = UINT32_C(0x00000000);
    } else if (req_type == 2u) {
        wireReqType = UINT32_C(0x01000000);
    } else if (req_type == 3u) {
        wireReqType = UINT32_C(0x04000000);
    } else if (req_type == 4u) {
        wireReqType = UINT32_C(0x02000000);
    }
    wrLe32(wmi + 0x00u, wmiTlvHdr(0x004eu, 0x14u));
    wrLe32(wmi + 0x04u, 0xa000u);     /* requestor */
    wrLe32(wmi + 0x08u, 0u);          /* scan_id */
    wrLe32(wmi + 0x0cu, wireReqType); /* WMI_SCAN_STOP_* shifted enum */
    wrLe32(wmi + 0x10u, vdev_id);
    wrLe32(wmi + 0x14u, 0u);          /* pdev_id = 0 */
    return total;
}

extern "C" size_t tb376fc_wcn_wmi_sta_ps_mode(
    uint8_t htc_ep, uint32_t vdev_id, uint32_t ps_mode,
    uint8_t *out_pkt, size_t out_cap) {
    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(htc_ep, TB376FC_WCN_WMI_STA_POWERSAVE_MODE_CMDID, 0x0cu, out_pkt, out_cap, &total);
    if (!wmi) return 0u;
    wrLe32(wmi + 0x00u, wmiTlvHdr(0x006cu, 0x08u));
    wrLe32(wmi + 0x04u, vdev_id);
    wrLe32(wmi + 0x08u, ps_mode);
    return total;
}

extern "C" size_t tb376fc_wcn_wmi_vdev_start(
    uint8_t htc_ep, uint32_t vdev_id, uint32_t freq_mhz,
    uint32_t beacon_interval, uint32_t dtim_period, bool pmf_en,
    const uint8_t *ssid, uint8_t ssid_len,
    uint8_t *out_pkt, size_t out_cap) {
    if (ssid_len > 32u || (ssid_len > 0u && !ssid)) return 0u;
    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(htc_ep, TB376FC_WCN_WMI_VDEV_START_CMDID, 0xc0u, out_pkt, out_cap, &total);
    if (!wmi) return 0u;

    /* 1) TAG 0x0058 pay 0x88 (140B) */
    wrLe32(wmi + 0x00u, wmiTlvHdr(0x0058u, 0x88u));
    wrLe32(wmi + 0x04u, vdev_id);
    wrLe32(wmi + 0x08u, 0u); /* requestor_id */
    wrLe32(wmi + 0x0cu, (beacon_interval != 0u) ? beacon_interval : 100u);
    wrLe32(wmi + 0x10u, (dtim_period != 0u) ? dtim_period : 1u);
    wrLe32(wmi + 0x14u, 0x00000008u | (pmf_en ? 0x00000002u : 0u)); /* bit 3 ALWAYS set */
    wrLe32(wmi + 0x18u, ssid_len);
    if (ssid_len > 0u) wcnCopy(wmi + 0x1cu, ssid, ssid_len);
    wrLe32(wmi + 0x4cu, 2u);          /* preferred_tx_streams (2x2 WCN7750) */
    wrLe32(wmi + 0x50u, 2u);          /* preferred_rx_streams (2x2 WCN7750) */
    wrLe32(wmi + 0x70u, 0xffffffffu); /* ~puncture_bitmap */

    /* 2) TAG 0x0050 (WMI_TAG_CHANNEL) pay 0x18 (28B) */
    const bool is5g = (freq_mhz >= 5000u);
    uint32_t chanInfo = (is5g ? TB376FC_WCN_MODE_11NA_HT20 : TB376FC_WCN_MODE_11NG_HT20) | 0x00010000u;
    if (freq_mhz >= 5260u && freq_mhz <= 5720u) chanInfo |= 0x00000400u; /* DFS */
    wrLe32(wmi + 0x8cu, wmiTlvHdr(0x0050u, 0x18u));
    wrLe32(wmi + 0x90u, freq_mhz);
    wrLe32(wmi + 0x94u, freq_mhz); /* band_center_freq1 */
    wrLe32(wmi + 0x98u, 0u);
    wrLe32(wmi + 0x9cu, chanInfo);
    wrLe32(wmi + 0xa0u, 0x00141400u); /* reg_info_1 */
    wrLe32(wmi + 0xa4u, 0x00001406u); /* reg_info_2 */

    /* 3) Empty NoA array + Mandatory 16B MLO params + Empty ML partner links */
    wrLe32(wmi + 0xa8u, wmiTlvHdr(0x0012u, 0x00u));
    wrLe32(wmi + 0xacu, wmiTlvHdr(0x0012u, 0x0cu));
    wrLe32(wmi + 0xb0u, wmiTlvHdr(0x03d6u, 0x08u));
    wrLe32(wmi + 0xb4u, 0u);
    wrLe32(wmi + 0xb8u, 0u);
    wrLe32(wmi + 0xbcu, wmiTlvHdr(0x0012u, 0x00u));
    return total;
}

extern "C" size_t tb376fc_wcn_wmi_vdev_up(
    uint8_t htc_ep, uint32_t vdev_id, uint16_t assoc_id,
    const uint8_t bssid[6], uint8_t *out_pkt, size_t out_cap) {
    if (!bssid) return 0u;
    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(htc_ep, TB376FC_WCN_WMI_VDEV_UP_CMDID, 0x28u, out_pkt, out_cap, &total);
    if (!wmi) return 0u;
    wrLe32(wmi + 0x00u, wmiTlvHdr(0x005cu, 0x24u));
    wrLe32(wmi + 0x04u, vdev_id);
    wrLe32(wmi + 0x08u, static_cast<uint32_t>(assoc_id & 0x3fffu));
    wrMacPair(wmi + 0x0cu, bssid);
    return total;
}

extern "C" size_t tb376fc_wcn_wmi_vdev_stop(
    uint8_t htc_ep, uint32_t vdev_id, uint8_t *out_pkt, size_t out_cap) {
    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(htc_ep, TB376FC_WCN_WMI_VDEV_STOP_CMDID, 0x0cu, out_pkt, out_cap, &total);
    if (!wmi) return 0u;
    wrLe32(wmi + 0x00u, wmiTlvHdr(0x005du, 0x04u));
    wrLe32(wmi + 0x04u, vdev_id);
    wrLe32(wmi + 0x08u, wmiTlvHdr(0x0012u, 0x00u));
    return total;
}

extern "C" size_t tb376fc_wcn_wmi_vdev_down(
    uint8_t htc_ep, uint32_t vdev_id, uint8_t *out_pkt, size_t out_cap) {
    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(htc_ep, TB376FC_WCN_WMI_VDEV_DOWN_CMDID, 0x08u, out_pkt, out_cap, &total);
    if (!wmi) return 0u;
    wrLe32(wmi + 0x00u, wmiTlvHdr(0x005eu, 0x04u));
    wrLe32(wmi + 0x04u, vdev_id);
    return total;
}

extern "C" size_t tb376fc_wcn_wmi_peer_create(
    uint8_t htc_ep, uint32_t vdev_id, const uint8_t bssid[6], uint32_t peer_type,
    uint8_t *out_pkt, size_t out_cap) {
    if (!bssid) return 0u;
    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(htc_ep, TB376FC_WCN_WMI_PEER_CREATE_CMDID, 0x2cu, out_pkt, out_cap, &total);
    if (!wmi) return 0u;
    wrLe32(wmi + 0x00u, wmiTlvHdr(0x0061u, 0x1cu));
    wrLe32(wmi + 0x04u, vdev_id);
    wrMacPair(wmi + 0x08u, bssid);
    wrLe32(wmi + 0x10u, peer_type);
    wrLe32(wmi + 0x20u, wmiTlvHdr(0x0012u, 0x08u));
    wrLe32(wmi + 0x24u, wmiTlvHdr(0x03d5u, 0x04u));
    wrLe32(wmi + 0x28u, 0u);
    return total;
}

extern "C" size_t tb376fc_wcn_wmi_peer_delete(
    uint8_t htc_ep, uint32_t vdev_id, const uint8_t bssid[6],
    uint8_t *out_pkt, size_t out_cap) {
    if (!bssid) return 0u;
    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(htc_ep, TB376FC_WCN_WMI_PEER_DELETE_CMDID, 0x14u, out_pkt, out_cap, &total);
    if (!wmi) return 0u;
    wrLe32(wmi + 0x00u, wmiTlvHdr(0x0062u, 0x0cu));
    wrLe32(wmi + 0x04u, vdev_id);
    wrMacPair(wmi + 0x08u, bssid);
    wrLe32(wmi + 0x10u, wmiTlvHdr(0x0012u, 0x00u));
    return total;
}

extern "C" size_t tb376fc_wcn_wmi_peer_set_param(
    uint8_t htc_ep, uint32_t vdev_id, const uint8_t bssid[6],
    uint32_t param_id, uint32_t param_val,
    uint8_t *out_pkt, size_t out_cap) {
    if (!bssid) return 0u;
    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(htc_ep, TB376FC_WCN_WMI_PEER_SET_PARAM_CMDID, 0x18u, out_pkt, out_cap, &total);
    if (!wmi) return 0u;
    wrLe32(wmi + 0x00u, wmiTlvHdr(0x0064u, 0x14u));
    wrLe32(wmi + 0x04u, vdev_id);
    wrMacPair(wmi + 0x08u, bssid);
    wrLe32(wmi + 0x10u, param_id);
    wrLe32(wmi + 0x14u, param_val);
    return total;
}

extern "C" size_t tb376fc_wcn_wmi_peer_assoc(
    uint8_t htc_ep, uint32_t vdev_id, const uint8_t bssid[6],
    uint16_t assoc_id, uint16_t peer_caps, bool band_5ghz, bool wpa2_4way, bool pmf_en,
    uint8_t *out_pkt, size_t out_cap) {
    if (!bssid) return 0u;
    static const uint8_t kRates2g[12] = {
        0x02u, 0x04u, 0x0bu, 0x16u, 0x0cu, 0x12u, 0x18u, 0x24u, 0x30u, 0x48u, 0x60u, 0x6cu
    };
    static const uint8_t kRates5g[8] = {
        0x0cu, 0x12u, 0x18u, 0x24u, 0x30u, 0x48u, 0x60u, 0x6cu
    };
    static const uint8_t kHtMcs[8] = { 0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u };

    const uint8_t *legRates = band_5ghz ? kRates5g : kRates2g;
    const size_t nLeg = band_5ghz ? sizeof(kRates5g) : sizeof(kRates2g);
    const size_t nHt = sizeof(kHtMcs);
    const size_t legPad = align4(nLeg);
    const size_t htPad = align4(nHt);
    const size_t tlvBytes = 0x17cu + legPad + htPad;

    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(htc_ep, TB376FC_WCN_WMI_PEER_ASSOC_CMDID, tlvBytes, out_pkt, out_cap, &total);
    if (!wmi) return 0u;

    uint32_t pflags = TB376FC_WCN_PEER_FLAG_QOS | TB376FC_WCN_PEER_FLAG_HT;
    if (wpa2_4way) {
        pflags |= TB376FC_WCN_PEER_FLAG_NEED_PTK_4WAY | TB376FC_WCN_PEER_FLAG_NEED_GTK_2WAY;
    } else {
        pflags |= TB376FC_WCN_PEER_FLAG_AUTH;
    }
    if (pmf_en) pflags |= TB376FC_WCN_PEER_FLAG_PMF;

    /* 1) TAG 0x0065 pay 0x100 (260B = 0x104) */
    wrLe32(wmi + 0x00u, wmiTlvHdr(0x0065u, 0x100u));
    wrMacPair(wmi + 0x04u, bssid);
    wrLe32(wmi + 0x0cu, vdev_id);
    wrLe32(wmi + 0x10u, 1u); /* peer_new_assoc */
    wrLe32(wmi + 0x14u, static_cast<uint32_t>(assoc_id & 0x3fffu));
    wrLe32(wmi + 0x18u, pflags);
    wrLe32(wmi + 0x1cu, peer_caps);
    wrLe32(wmi + 0x20u, 10u);        /* listen_intval */
    wrLe32(wmi + 0x24u, 0x0000002cu);/* ht_caps: ShortGI20 + RxSTBC */
    wrLe32(wmi + 0x28u, 65535u);     /* max_mpdu */
    wrLe32(wmi + 0x2cu, 5u);         /* mpdu_density */
    wrLe32(wmi + 0x30u, 0x00000002u);/* rate_caps: HT20 */
    wrLe32(wmi + 0x34u, 1u);         /* peer_nss */
    wrLe32(wmi + 0x38u, 0u);         /* vht_caps */
    wrLe32(wmi + 0x3cu, band_5ghz ? TB376FC_WCN_MODE_11NA_HT20 : TB376FC_WCN_MODE_11NG_HT20);
    wrLe32(wmi + 0x48u, static_cast<uint32_t>(nLeg));
    wrLe32(wmi + 0x4cu, static_cast<uint32_t>(nHt));
    wrLe32(wmi + 0xa8u, 1u);         /* peer_nss_vht */
    wrLe32(wmi + 0xb4u, 0xffffffffu);/* ~eht_puncture_bitmap */

    size_t off = 0x104u;
    /* 2) Legacy rates TAG 0x0011 */
    wrLe32(wmi + off, wmiTlvHdr(0x0011u, static_cast<uint16_t>(legPad)));
    wcnCopy(wmi + off + 4u, legRates, nLeg);
    off += 4u + legPad;

    /* 3) HT MCS rates TAG 0x0011 */
    wrLe32(wmi + off, wmiTlvHdr(0x0011u, static_cast<uint16_t>(htPad)));
    wcnCopy(wmi + off + 4u, kHtMcs, nHt);
    off += 4u + htPad;

    /* 4) VHT rate set TAG 0x0066 pay 0x14 (24B, zeros) */
    wrLe32(wmi + off, wmiTlvHdr(0x0066u, 0x14u));
    off += 0x18u;

    /* 5) Empty HE rates TAG 0x0012 */
    wrLe32(wmi + off, wmiTlvHdr(0x0012u, 0x00u));
    off += 4u;

    /* 6) Mandatory 72B MLO params (0x00120044, 0x03d00040, 64B zeros) */
    wrLe32(wmi + off + 0u, wmiTlvHdr(0x0012u, 0x44u));
    wrLe32(wmi + off + 4u, wmiTlvHdr(0x03d0u, 0x40u));
    off += 0x48u;

    /* 7..9) Empty EHT rates, ML partner links, T2LM */
    wrLe32(wmi + off + 0u, wmiTlvHdr(0x0012u, 0x00u));
    wrLe32(wmi + off + 4u, wmiTlvHdr(0x0012u, 0x00u));
    wrLe32(wmi + off + 8u, wmiTlvHdr(0x0012u, 0x00u));
    return total;
}

extern "C" size_t tb376fc_wcn_wmi_vdev_install_key(
    uint8_t htc_ep, uint32_t vdev_id, const uint8_t peer_mac[6],
    uint32_t key_ix, uint32_t key_flags, uint32_t key_cipher,
    const uint8_t *key_data, uint32_t key_len, const uint8_t *key_rsc8,
    uint8_t *out_pkt, size_t out_cap) {
    if (!peer_mac || key_len > 64u || (key_len > 0u && !key_data)) return 0u;
    const size_t keyPad = align4(key_len);
    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(
        htc_ep, TB376FC_WCN_WMI_VDEV_INSTALL_KEY_CMDID, 0x6cu + keyPad, out_pkt, out_cap, &total);
    if (!wmi) return 0u;

    wrLe32(wmi + 0x00u, wmiTlvHdr(0x0060u, 0x64u));
    wrLe32(wmi + 0x04u, vdev_id);
    wrMacPair(wmi + 0x08u, peer_mac);
    wrLe32(wmi + 0x10u, key_ix);
    wrLe32(wmi + 0x14u, key_flags);
    wrLe32(wmi + 0x18u, key_cipher);
    if (key_rsc8) wcnCopy(wmi + 0x1cu, key_rsc8, 8u);
    wrLe32(wmi + 0x54u, key_len);
    wrLe32(wmi + 0x58u, 0u); /* txmic_len */
    wrLe32(wmi + 0x5cu, 0u); /* rxmic_len */

    wrLe32(wmi + 0x68u, wmiTlvHdr(0x0011u, static_cast<uint16_t>(keyPad)));
    if (key_len > 0u) wcnCopy(wmi + 0x6cu, key_data, key_len);
    return total;
}

extern "C" size_t tb376fc_wcn_wmi_mgmt_tx_send(
    uint8_t htc_ep, uint32_t vdev_id, uint32_t desc_id, uint32_t chanfreq_mhz,
    uint64_t frame_iova, const uint8_t *frame, size_t frame_len,
    uint8_t *out_pkt, size_t out_cap) {
    if (!frame || frame_len == 0u || frame_len > 2048u) return 0u;
    const size_t bufLen = (frame_len <= 64u) ? frame_len : 64u;
    const size_t bufPad = align4(bufLen);
    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(
        htc_ep, TB376FC_WCN_WMI_MGMT_TX_SEND_CMDID, 0x3cu + bufPad, out_pkt, out_cap, &total);
    if (!wmi) return 0u;

    /* 1) TAG 0x01a6 pay 0x28 (44B) */
    wrLe32(wmi + 0x00u, wmiTlvHdr(0x01a6u, 0x28u));
    wrLe32(wmi + 0x04u, vdev_id);
    wrLe32(wmi + 0x08u, desc_id);
    wrLe32(wmi + 0x0cu, chanfreq_mhz);
    wrLe32(wmi + 0x10u, static_cast<uint32_t>(frame_iova & 0xffffffffu));
    wrLe32(wmi + 0x14u, static_cast<uint32_t>((frame_iova >> 32) & 0x1fu));
    wrLe32(wmi + 0x18u, static_cast<uint32_t>(frame_len));
    wrLe32(wmi + 0x1cu, static_cast<uint32_t>(bufLen));
    wrLe32(wmi + 0x20u, 0u); /* tx_params_valid */

    /* 2) TAG 0x0011 inline prefix */
    wrLe32(wmi + 0x2cu, wmiTlvHdr(0x0011u, static_cast<uint16_t>(bufPad)));
    wcnCopy(wmi + 0x30u, frame, bufLen);

    /* 3) Mandatory trailing TAG 0x0284 pay 0x08 */
    wrLe32(wmi + 0x30u + bufPad, wmiTlvHdr(0x0284u, 0x08u));
    return total;
}

extern "C" size_t tb376fc_wcn_wmi_peer_reorder_q_setup(
    uint8_t htc_ep, uint32_t vdev_id, const uint8_t peer_mac[6],
    uint32_t tid, uint64_t qdesc_iova, uint32_t queue_no, uint32_t ba_win_size,
    uint8_t *out_pkt, size_t out_cap) {
    if (!peer_mac) return 0u;
    size_t total = 0u;
    uint8_t *wmi = beginWmiCmd(
        htc_ep, TB376FC_WCN_WMI_PEER_REORDER_Q_SETUP_CMDID, 0x28u, out_pkt, out_cap, &total);
    if (!wmi) return 0u;
    wrLe32(wmi + 0x00u, wmiTlvHdr(0x0225u, 0x24u));
    wrLe32(wmi + 0x04u, vdev_id);
    wrMacPair(wmi + 0x08u, peer_mac);
    wrLe32(wmi + 0x10u, tid);
    wrLe32(wmi + 0x14u, static_cast<uint32_t>(qdesc_iova & 0xffffffffu));
    wrLe32(wmi + 0x18u, static_cast<uint32_t>((qdesc_iova >> 32) & 0xffffffffu));
    wrLe32(wmi + 0x1cu, queue_no);
    wrLe32(wmi + 0x20u, 1u); /* ba_win_valid */
    wrLe32(wmi + 0x24u, ba_win_size);
    return total;
}

/* ========================================================================== */
/* WMI Event & HTC Credit Trailer Parsers                                     */
/* ========================================================================== */

extern "C" uint32_t tb376fc_wcn_htc_parse_credit_trailer(
    const uint8_t *htc_pkt, size_t htc_len, uint8_t target_ep) {
    if (!htc_pkt || htc_len < 12u) return 0u;
    const uint8_t flags = htc_pkt[1];
    if ((flags & 0x02u) == 0u) return 0u; /* HTC_FLAGS_RECV_TRAILER */
    const uint16_t payLen = rdLe16(htc_pkt + 2u);
    const uint8_t trailerLen = htc_pkt[4];
    if (trailerLen < 4u || trailerLen > payLen ||
        8u + static_cast<size_t>(payLen) > htc_len) {
        return 0u;
    }
    const uint8_t *p = htc_pkt + 8u + static_cast<size_t>(payLen - trailerLen);
    size_t rem = trailerLen;
    uint32_t totalCredits = 0u;
    /* Exact qca_cld3_wcn7750.ko htc_rx_completion_handler (0x6ec34) +
     * htc_process_credit_rpt (0x730a0): 4B record header {id, len, pad16},
     * followed by rec_len/4 entries of 4B {eid, credits, pad16}. */
    while (rem >= 4u) {
        const uint8_t recId = p[0];
        const uint8_t recLen = p[1];
        p += 4u;
        rem -= 4u;
        if (recLen > rem) break;
        if (recId == 1u && recLen >= 4u) { /* HTC_RECORD_CREDITS */
            const size_t nEnt = static_cast<size_t>(recLen) / 4u;
            for (size_t i = 0u; i < nEnt; ++i) {
                if (p[i * 4u + 0u] == target_ep) {
                    totalCredits += static_cast<uint32_t>(p[i * 4u + 1u]);
                }
            }
        }
        p += recLen;
        rem -= recLen;
    }
    return totalCredits;
}

extern "C" bool tb376fc_wcn_parse_vdev_start_resp(
    const uint8_t *htc_pkt, size_t htc_len,
    Tb376fcWcnVdevStartResp *out_resp) {
    uint32_t evtId = 0u;
    const uint8_t *tlvs = nullptr;
    size_t tlvLen = 0u;
    if (!out_resp || !stripHtcWmiEvt(htc_pkt, htc_len, &evtId, &tlvs, &tlvLen)) return false;
    if (evtId != TB376FC_WCN_WMI_VDEV_START_RESP_EVENTID || tlvLen < 0x14u) return false;
    const uint32_t hdr = rdLe32(tlvs);
    const uint16_t tag = static_cast<uint16_t>((hdr >> 16) & 0xffffu);
    const uint16_t len = static_cast<uint16_t>(hdr & 0xffffu);
    if (tag != 0x0028u || len < 0x10u || 4u + static_cast<size_t>(len) > tlvLen) return false;
    wcnZero(out_resp, sizeof(*out_resp));
    out_resp->vdev_id = rdLe32(tlvs + 0x04u);
    out_resp->req_id = rdLe32(tlvs + 0x08u);
    out_resp->resp_type = rdLe32(tlvs + 0x0cu);
    out_resp->status = rdLe32(tlvs + 0x10u);
    if (len >= 0x1cu) out_resp->mac_id = rdLe32(tlvs + 0x1cu);
    return true;
}

extern "C" bool tb376fc_wcn_parse_vdev_stopped(
    const uint8_t *htc_pkt, size_t htc_len,
    uint32_t *out_vdev_id) {
    uint32_t evtId = 0u;
    const uint8_t *tlvs = nullptr;
    size_t tlvLen = 0u;
    if (!stripHtcWmiEvt(htc_pkt, htc_len, &evtId, &tlvs, &tlvLen)) return false;
    if (evtId != TB376FC_WCN_WMI_VDEV_STOPPED_EVENTID || tlvLen < 8u) return false;
    const uint32_t hdr = rdLe32(tlvs);
    if (((hdr >> 16) & 0xffffu) != 0x0029u || (hdr & 0xffffu) < 4u) return false;
    if (out_vdev_id) *out_vdev_id = rdLe32(tlvs + 0x04u);
    return true;
}

extern "C" bool tb376fc_wcn_parse_install_key_comp(
    const uint8_t *htc_pkt, size_t htc_len,
    Tb376fcWcnInstallKeyComp *out_comp) {
    uint32_t evtId = 0u;
    const uint8_t *tlvs = nullptr;
    size_t tlvLen = 0u;
    if (!out_comp || !stripHtcWmiEvt(htc_pkt, htc_len, &evtId, &tlvs, &tlvLen)) return false;
    if (evtId != TB376FC_WCN_WMI_VDEV_INSTALL_KEY_COMP_EVENTID || tlvLen < 0x1cu) return false;
    const uint32_t hdr = rdLe32(tlvs);
    const uint16_t len = static_cast<uint16_t>(hdr & 0xffffu);
    if (len < 0x18u || 4u + static_cast<size_t>(len) > tlvLen) return false;
    /* Exact qca_cld3_wcn7750.ko extract_install_key_comp_event_tlv @ 0x14a19c */
    wcnZero(out_comp, sizeof(*out_comp));
    out_comp->vdev_id = rdLe32(tlvs + 0x04u);
    const uint32_t m0 = rdLe32(tlvs + 0x08u);
    const uint32_t m1 = rdLe32(tlvs + 0x0cu);
    out_comp->peer_mac[0] = static_cast<uint8_t>(m0 & 0xffu);
    out_comp->peer_mac[1] = static_cast<uint8_t>((m0 >> 8) & 0xffu);
    out_comp->peer_mac[2] = static_cast<uint8_t>((m0 >> 16) & 0xffu);
    out_comp->peer_mac[3] = static_cast<uint8_t>((m0 >> 24) & 0xffu);
    out_comp->peer_mac[4] = static_cast<uint8_t>(m1 & 0xffu);
    out_comp->peer_mac[5] = static_cast<uint8_t>((m1 >> 8) & 0xffu);
    out_comp->key_ix = rdLe32(tlvs + 0x10u);
    out_comp->key_flags = rdLe32(tlvs + 0x14u);
    out_comp->status = rdLe32(tlvs + 0x18u);
    return true;
}

extern "C" bool tb376fc_wcn_parse_htt_peer_map(
    const uint8_t *htc_pkt, size_t htc_len,
    Tb376fcWcnHttPeerMap *out_map) {
    if (!htc_pkt || !out_map || htc_len < 20u) return false;
    uint16_t payLen = rdLe16(htc_pkt + 2u);
    if (8u + static_cast<size_t>(payLen) > htc_len) return false;
    if ((htc_pkt[1] & 0x02u) != 0u) {
        const uint8_t trailer = htc_pkt[4];
        if (trailer > payLen) return false;
        payLen = static_cast<uint16_t>(payLen - trailer);
    }
    if (payLen < 12u) return false;
    const uint8_t *p = htc_pkt + 8u;
    const uint32_t w0 = rdLe32(p + 0u);
    const uint8_t msgType = static_cast<uint8_t>(w0 & 0xffu);
    /* Exact qca_cld3_wcn7750.ko dp_htt_t2h_msg_handler:
     *   0x03 (PEER_MAP @ 0x61ac): [0..3]=hdr, [4..9]=mac, [10..11]=hw_peer_id
     *   0x1e (PEER_MAP_V2 @ 0x6438): [0..3]=hdr, [4..9]=mac, [12..15]=hw_peer_id|(ast_hash<<16) */
    if (msgType != 0x03u && msgType != 0x1eu) return false;
    wcnZero(out_map, sizeof(*out_map));
    out_map->vdev_id = static_cast<uint8_t>((w0 >> 8) & 0xffu);
    out_map->peer_id = static_cast<uint16_t>((w0 >> 16) & 0xffffu);
    wcnCopy(out_map->mac, p + 4u, 6u);
    if (msgType == 0x03u) {
        out_map->hw_peer_id = rdLe16(p + 10u);
        out_map->ast_hash = 0u;
        return true;
    }
    if (payLen < 16u) return false;
    const uint32_t w3 = rdLe32(p + 12u);
    out_map->hw_peer_id = static_cast<uint16_t>(w3 & 0xffffu);
    out_map->ast_hash = static_cast<uint8_t>((w3 >> 16) & 0x0fu);
    return true;
}

extern "C" uint32_t tb376fc_wcn_parse_mgmt_tx_comp(
    const uint8_t *htc_pkt, size_t htc_len,
    Tb376fcWcnMgmtTxComp *out_comps, uint32_t max_comps) {
    uint32_t evtId = 0u;
    const uint8_t *tlvs = nullptr;
    size_t tlvLen = 0u;
    if (!out_comps || max_comps == 0u || !stripHtcWmiEvt(htc_pkt, htc_len, &evtId, &tlvs, &tlvLen)) {
        return 0u;
    }
    if (evtId == TB376FC_WCN_WMI_MGMT_TX_COMP_EVENTID) {
        if (tlvLen < 0x18u) return 0u;
        const uint32_t hdr = rdLe32(tlvs);
        if (((hdr >> 16) & 0xffffu) != 0x01a7u || (hdr & 0xffffu) < 0x14u) return 0u;
        out_comps[0].desc_id = rdLe32(tlvs + 0x04u);
        out_comps[0].status = rdLe32(tlvs + 0x08u);
        out_comps[0].ppdu_id = rdLe32(tlvs + 0x14u);
        return 1u;
    }
    if (evtId == TB376FC_WCN_WMI_MGMT_TX_BUNDLE_COMP_EVENTID) {
        if (tlvLen < 8u) return 0u;
        const uint32_t hdr = rdLe32(tlvs);
        const uint16_t len = static_cast<uint16_t>(hdr & 0xffffu);
        if (((hdr >> 16) & 0xffffu) != 0x0228u || len < 4u) return 0u;
        const uint32_t numRep = rdLe32(tlvs + 4u);
        size_t p = 4u + align4(len);
        const uint8_t *descArr = nullptr;
        const uint8_t *statArr = nullptr;
        const uint8_t *ppduArr = nullptr;
        uint32_t descCnt = 0u, statCnt = 0u, ppduCnt = 0u;
        uint32_t arrIdx = 0u;
        while (p + 4u <= tlvLen && arrIdx < 4u) {
            const uint32_t ah = rdLe32(tlvs + p);
            const uint16_t atag = static_cast<uint16_t>((ah >> 16) & 0xffffu);
            const uint16_t alen = static_cast<uint16_t>(ah & 0xffffu);
            const size_t astep = align4(alen);
            if (p + 4u + astep > tlvLen) break;
            if (atag == 0x0010u) {
                if (arrIdx == 0u) { descArr = tlvs + p + 4u; descCnt = alen / 4u; }
                else if (arrIdx == 1u) { statArr = tlvs + p + 4u; statCnt = alen / 4u; }
                else if (arrIdx == 2u) { ppduArr = tlvs + p + 4u; ppduCnt = alen / 4u; }
                ++arrIdx;
            }
            p += 4u + astep;
        }
        uint32_t n = numRep;
        if (n > descCnt) n = descCnt;
        if (n > statCnt) n = statCnt;
        if (n > max_comps) n = max_comps;
        for (uint32_t i = 0u; i < n; ++i) {
            out_comps[i].desc_id = rdLe32(descArr + static_cast<size_t>(i) * 4u);
            out_comps[i].status = rdLe32(statArr + static_cast<size_t>(i) * 4u);
            out_comps[i].ppdu_id = (ppduArr && i < ppduCnt)
                                       ? rdLe32(ppduArr + static_cast<size_t>(i) * 4u)
                                       : 0u;
        }
        return n;
    }
    return 0u;
}

extern "C" bool tb376fc_wcn_parse_mgmt_rx(
    const uint8_t *htc_pkt, size_t htc_len,
    Tb376fcWcnMgmtRxFrame *out_frame) {
    uint32_t evtId = 0u;
    const uint8_t *tlvs = nullptr;
    size_t tlvLen = 0u;
    if (!out_frame || !stripHtcWmiEvt(htc_pkt, htc_len, &evtId, &tlvs, &tlvLen)) return false;
    if (evtId != TB376FC_WCN_WMI_MGMT_RX_EVENTID) return false;

    wcnZero(out_frame, sizeof(*out_frame));
    bool gotHdr = false;
    uint32_t bufLen = 0u;
    out_frame->rssi_dbm = -95;

    size_t p = 0u;
    while (p + 4u <= tlvLen) {
        const uint32_t hdr = rdLe32(tlvs + p);
        const uint16_t tag = static_cast<uint16_t>((hdr >> 16) & 0xffffu);
        const uint16_t len = static_cast<uint16_t>(hdr & 0xffffu);
        const size_t step = align4(len);
        if (p + 4u + step > tlvLen) return false;
        const uint8_t *tptr = tlvs + p;
        if ((tag == 0x002cu || tag == 0x007cu) && len >= 0x18u) {
            gotHdr = true;
            const uint32_t legacyChan = rdLe32(tptr + 0x04u);
            const uint32_t snr = rdLe32(tptr + 0x08u);
            bufLen = rdLe32(tptr + 0x14u);
            out_frame->rx_status = rdLe32(tptr + 0x18u);
            int32_t rssi = static_cast<int32_t>(snr) - 95;
            if (len >= 0x30u) {
                const int32_t rawRssi = static_cast<int32_t>(rdLe32(tptr + 0x30u));
                if (rawRssi >= -120 && rawRssi <= -5) rssi = rawRssi;
            }
            if (rssi < -120) rssi = -120;
            if (rssi > 0) rssi = -10;
            out_frame->rssi_dbm = static_cast<int16_t>(rssi);
            if (len >= 0x44u) {
                const uint32_t cf = rdLe32(tptr + 0x44u);
                if (cf >= 2400u && cf <= 7200u) out_frame->freq_mhz = static_cast<uint16_t>(cf);
            }
            if (out_frame->freq_mhz == 0u && legacyChan > 0u && legacyChan <= 200u) {
                out_frame->freq_mhz = tb376fc_wifi_channel_to_freq(static_cast<uint8_t>(legacyChan));
            }
        } else if (tag == 0x0011u && gotHdr) {
            if ((out_frame->rx_status & 0x08u) != 0u) return false;
            const size_t actualLen = (bufLen > 0u && bufLen <= len)
                                         ? static_cast<size_t>(bufLen)
                                         : static_cast<size_t>(len);
            if (actualLen < 24u) return false;
            out_frame->frame = tptr + 4u;
            out_frame->frame_len = actualLen;
            return true;
        }
        p += 4u + step;
    }
    return false;
}

/* ========================================================================== */
/* HAL SRNG Data Plane Descriptor Codecs & RX Normalization                   */
/* ========================================================================== */

extern "C" void tb376fc_wcn_pack_wbm_idle_link_ex(
    uint64_t link_desc_iova, uint32_t cookie, uint8_t out_desc8[8]) {
    if (!out_desc8) return;
    /* Exact qca_cld3_wcn7750.ko hal_set_link_desc_addr_be @ 0x3f6fcc:
     *   w0 = iova[31:0], w1 = iova[39:32] | (bm_id << 8) | ((cookie & 0xfffff) << 12) */
    wrLe32(out_desc8 + 0u, static_cast<uint32_t>(link_desc_iova & 0xffffffffu));
    wrLe32(out_desc8 + 4u,
             static_cast<uint32_t>((link_desc_iova >> 32) & 0xffu) |
             (static_cast<uint32_t>(TB376FC_WCN_RBM_WBM_IDLE_LINK) << 8) |
             ((cookie & 0x000fffffu) << 12));
}

extern "C" void tb376fc_wcn_pack_wbm_idle_link(uint64_t link_desc_iova, uint8_t out_desc8[8]) {
    tb376fc_wcn_pack_wbm_idle_link_ex(link_desc_iova, 0u, out_desc8);
}

extern "C" void tb376fc_wcn_pack_tcl_data_cmd_ex(
    uint64_t pkt_iova, uint16_t frame_len, uint32_t cookie,
    uint8_t vdev_id, uint8_t tid, uint8_t bank_id, uint32_t hlm_meta,
    uint8_t out_desc32[32]) {
    if (!out_desc32) return;
    wcnZero(out_desc32, 32u);
    wrLe32(out_desc32 + 0x00u, static_cast<uint32_t>(pkt_iova & 0xffffffffu));
    wrLe32(out_desc32 + 0x04u,
             static_cast<uint32_t>((pkt_iova >> 32) & 0xffu) |
             (static_cast<uint32_t>(TB376FC_WCN_RBM_SW0_TX_COMP) << 8) |
             ((cookie & 0x000fffffu) << 12));
    wrLe32(out_desc32 + 0x08u, static_cast<uint32_t>(bank_id & 0x3fu) << 2);
    wrLe32(out_desc32 + 0x0cu, 0u);
    wrLe32(out_desc32 + 0x10u, static_cast<uint32_t>(frame_len));
    wrLe32(out_desc32 + 0x14u,
             1u |
             (static_cast<uint32_t>(tid & 0x0fu) << 4) |
             (static_cast<uint32_t>(vdev_id) << 24));
    /* Exact dp_tx_hw_enqueue_be @ 0x3e3d1c..0x3e3d34: w6 = bss_ast_idx | (bss_ast_hash << 20) */
    wrLe32(out_desc32 + 0x18u, hlm_meta);
    wrLe32(out_desc32 + 0x1cu, 0u);
}

extern "C" void tb376fc_wcn_pack_tcl_data_cmd(
    uint64_t pkt_iova, uint16_t frame_len, uint32_t cookie,
    uint8_t vdev_id, uint8_t tid, uint8_t bank_id, uint8_t out_desc32[32]) {
    tb376fc_wcn_pack_tcl_data_cmd_ex(pkt_iova, frame_len, cookie, vdev_id, tid, bank_id, 0u, out_desc32);
}

extern "C" bool tb376fc_wcn_unpack_wbm_tx_comp(
    const uint8_t desc32[32], Tb376fcWcnWbmTxComp *out_comp) {
    if (!desc32 || !out_comp) return false;
    wcnZero(out_comp, sizeof(*out_comp));
    const uint32_t w1 = rdLe32(desc32 + 0x04u);
    const uint32_t w2 = rdLe32(desc32 + 0x08u);
    const uint32_t w3 = rdLe32(desc32 + 0x0cu);
    const uint32_t w7 = rdLe32(desc32 + 0x1cu);
    out_comp->cookie = (w1 >> 12) & 0x000fffffu;
    out_comp->release_src = static_cast<uint8_t>(w2 & 0x07u);
    out_comp->tqm_release_reason = static_cast<uint8_t>((w2 >> 13) & 0x0fu);
    out_comp->hw_cc_done = static_cast<uint8_t>((w2 >> 30) & 1u);
    out_comp->wbm_internal_err = static_cast<uint8_t>((w2 >> 31) & 1u);
    out_comp->ppdu_id = w3 & 0x00ffffffu;
    out_comp->transmit_cnt = static_cast<uint8_t>((w3 >> 24) & 0x7fu);
    out_comp->peer_id = static_cast<uint16_t>(w7 & 0x1fffu);
    return (out_comp->cookie != 0u);
}

extern "C" bool tb376fc_wcn_unpack_reo_rx_desc(
    const uint8_t desc32[32], Tb376fcWcnRxRingDesc *out_desc) {
    if (!desc32 || !out_desc) return false;
    wcnZero(out_desc, sizeof(*out_desc));
    const uint32_t w0 = rdLe32(desc32 + 0x00u);
    const uint32_t w1 = rdLe32(desc32 + 0x04u);
    const uint32_t w7 = rdLe32(desc32 + 0x1cu);
    out_desc->paddr = static_cast<uint64_t>(w0) | (static_cast<uint64_t>(w1 & 0xffu) << 32);
    out_desc->rbm = static_cast<uint8_t>((w1 >> 8) & 0x0fu);
    out_desc->cookie = (w1 >> 12) & 0x000fffffu;
    out_desc->buf_type = static_cast<uint8_t>(w7 & 1u);
    out_desc->push_reason = static_cast<uint8_t>((w7 >> 1) & 0x03u);
    out_desc->is_wbm_err_ring = false;
    out_desc->valid_data = (out_desc->buf_type == 0u && out_desc->cookie != 0u);
    return (out_desc->cookie != 0u);
}

extern "C" bool tb376fc_wcn_unpack_wbm_rx_err_desc(
    const uint8_t desc32[32], Tb376fcWcnRxRingDesc *out_desc) {
    if (!desc32 || !out_desc) return false;
    wcnZero(out_desc, sizeof(*out_desc));
    const uint32_t w0 = rdLe32(desc32 + 0x00u);
    const uint32_t w1 = rdLe32(desc32 + 0x04u);
    const uint32_t w2 = rdLe32(desc32 + 0x08u);
    out_desc->paddr = static_cast<uint64_t>(w0) | (static_cast<uint64_t>(w1 & 0xffu) << 32);
    out_desc->rbm = static_cast<uint8_t>((w1 >> 8) & 0x0fu);
    out_desc->cookie = (w1 >> 12) & 0x000fffffu;
    out_desc->err_src = static_cast<uint8_t>(w2 & 0x07u);
    out_desc->rxdma_err_code = static_cast<uint8_t>((w2 >> 19) & 0x1fu);
    out_desc->push_reason = static_cast<uint8_t>((w2 >> 24) & 0x03u);
    out_desc->reo_err_code = static_cast<uint8_t>((w2 >> 26) & 0x1fu);
    out_desc->is_wbm_err_ring = true;
    /* REO_ERR_QUEUE_DESC_ADDR_0 (0) or INVALID (1) carry valid decapsulated Ethernet-II frames */
    out_desc->valid_data = (out_desc->cookie != 0u &&
                            out_desc->err_src == 2u &&
                            (out_desc->reo_err_code == 0u || out_desc->reo_err_code == 1u));
    return (out_desc->cookie != 0u);
}

extern "C" bool tb376fc_wcn_parse_hal_rx_desc(
    const uint8_t *rx_buf, size_t rx_buf_cap, Tb376fcWcnHalRxMeta *out_meta) {
    if (!rx_buf || !out_meta || rx_buf_cap < TB376FC_WCN_HAL_RX_DESC_BYTES) return false;
    wcnZero(out_meta, sizeof(*out_meta));
    const uint32_t w4  = rdLe32(rx_buf + 0x10u);
    const uint32_t w10 = rdLe32(rx_buf + 0x28u);
    const uint32_t w11 = rdLe32(rx_buf + 0x2cu);
    const uint32_t w14 = rdLe32(rx_buf + 0x38u);
    const uint32_t w15 = rdLe32(rx_buf + 0x3cu);

    out_meta->tid = static_cast<uint8_t>((w4 >> 19) & 0x0fu);
    out_meta->l3_header_padding = static_cast<uint8_t>((w4 >> 26) & 0x03u);
    out_meta->first_msdu = ((w4 >> 28) & 1u) != 0u;
    out_meta->last_msdu = ((w4 >> 29) & 1u) != 0u;
    out_meta->msdu_length = static_cast<uint16_t>(w10 & 0x3fffu);
    out_meta->decap_format = static_cast<uint8_t>((w11 >> 8) & 0x03u);
    out_meta->mcast_bcast = ((w14 >> 2) & 1u) != 0u;
    out_meta->null_data = ((w14 >> 7) & 1u) != 0u;
    out_meta->decrypt_err = ((w14 >> 29) & 1u) != 0u;
    out_meta->unencrypted_err = ((w14 >> 30) & 1u) != 0u;
    out_meta->fcs_err = ((w14 >> 31) & 1u) != 0u;
    out_meta->decrypt_status = static_cast<uint8_t>((w15 >> 10) & 0x07u);
    out_meta->msdu_done = ((w15 >> 31) & 1u) != 0u;
    out_meta->payload_offset = static_cast<uint16_t>(
        TB376FC_WCN_HAL_RX_DESC_BYTES + out_meta->l3_header_padding);

    if (!out_meta->msdu_done || out_meta->msdu_length == 0u) return false;
    if (static_cast<size_t>(out_meta->payload_offset) + out_meta->msdu_length > rx_buf_cap) {
        return false;
    }
    return true;
}

extern "C" bool tb376fc_wcn_rx_frame_allowed(
    bool ok_meta,
    const Tb376fcWcnHalRxMeta *meta,
    uint16_t eth_type,
    bool is_auth,
    bool is_wpa2,
    bool fourway_complete) {
    const bool isEapol = (eth_type == 0x888eu);
    if (!ok_meta) {
        /* Fallback without valid HAL_RX_DESC is strictly forbidden once authorized or 4-way completed */
        return (!is_auth && !fourway_complete && isEapol);
    }
    if (!meta || meta->fcs_err || meta->null_data) {
        return false;
    }
    if (is_auth) {
        if (meta->decrypt_err) {
            return false;
        }
        /* Reject any unencrypted frame (data OR EAPOL) once session is authorized */
        if (meta->unencrypted_err) {
            return false;
        }
        (void)is_wpa2;
        return true;
    }
    /* Pre-auth: ONLY plaintext EAPOL during active 4-way handshake is permitted */
    return (isEapol && !fourway_complete);
}

extern "C" bool tb376fc_wcn_pmf_mgmt_deauth_allowed(
    const uint8_t *frame,
    size_t frame_len,
    uint32_t rx_status,
    bool pmf_en,
    bool is_auth) {
    if (!frame || frame_len < 26u) return false;
    if (!pmf_en || !is_auth) return true;
    const bool isBcast = (frame[4] & 0x01u) != 0u;
    const bool isProtected = (frame[1] & 0x40u) != 0u;
    /* Under PMF (802.11w), drop unprotected unicast, decrypt-failed, or unverified broadcast deauth/disassoc */
    if (isBcast || !isProtected || rx_status != 0u) {
        return false;
    }
    return true;
}

extern "C" size_t tb376fc_wcn_normalize_rx_to_eth2(
    const uint8_t *raw_payload, size_t raw_len, uint8_t decap_format,
    uint8_t *out_eth, size_t out_cap) {
    if (!raw_payload || !out_eth || raw_len < 14u) return 0u;
    if (decap_format == TB376FC_WCN_PKT_TYPE_ETHERNET) {
        if (raw_len > out_cap) return 0u;
        wcnCopy(out_eth, raw_payload, raw_len);
        return raw_len;
    }
    if (decap_format == TB376FC_WCN_PKT_TYPE_802_3) {
        /* 802.3 + LLC/SNAP: DA[6] SA[6] Len[2] AA AA 03 00 00 00 EtherType[2] Payload */
        if (raw_len >= 22u &&
            raw_payload[14] == 0xaau && raw_payload[15] == 0xaau && raw_payload[16] == 0x03u &&
            raw_payload[17] == 0x00u && raw_payload[18] == 0x00u && raw_payload[19] == 0x00u) {
            const size_t ethLen = raw_len - 8u;
            if (ethLen > out_cap) return 0u;
            wcnCopy(out_eth, raw_payload, 12u);
            wcnCopy(out_eth + 12u, raw_payload + 20u, raw_len - 20u);
            return ethLen;
        }
        if (raw_len > out_cap) return 0u;
        wcnCopy(out_eth, raw_payload, raw_len);
        return raw_len;
    }
    if (decap_format == TB376FC_WCN_PKT_TYPE_NATIVE_WIFI) {
        /* 802.11 Data header (24B + optional 2B QoS + optional 6B 4-addr + optional 4B HT-ctrl)
         * + optional 2B align pad / 8B CCMP IV header + 8B LLC/SNAP -> Eth-II */
        if (raw_len < 32u) return 0u;
        const uint16_t fc = rdLe16(raw_payload);
        const uint8_t ftype = static_cast<uint8_t>((fc >> 2) & 0x03u);
        const uint8_t fsub = static_cast<uint8_t>((fc >> 4) & 0x0fu);
        if (ftype != 2u) return 0u; /* not Data */
        const bool fromDs = ((fc >> 9) & 1u) != 0u;
        const bool toDs = ((fc >> 8) & 1u) != 0u;
        size_t baseHdr = 24u;
        if (fromDs && toDs) baseHdr += 6u;
        if ((fsub & 0x08u) != 0u) baseHdr += 2u;
        if ((fc & 0x8000u) != 0u) baseHdr += 4u; /* Order / HT Control */
        size_t llcOff = 0u;
        static const size_t kExtraOffs[4] = { 0u, 2u, 8u, 10u };
        for (size_t i = 0u; i < 4u; ++i) {
            const size_t cand = baseHdr + kExtraOffs[i];
            if (raw_len >= cand + 8u &&
                raw_payload[cand + 0u] == 0xaau &&
                raw_payload[cand + 1u] == 0xaau &&
                raw_payload[cand + 2u] == 0x03u) {
                llcOff = cand;
                break;
            }
        }
        if (llcOff == 0u) return 0u;
        const uint8_t *llc = raw_payload + llcOff;
        const uint8_t *da = toDs ? (raw_payload + 16u) : (raw_payload + 4u);
        const uint8_t *sa = fromDs
                                ? (toDs ? (raw_payload + 24u) : (raw_payload + 16u))
                                : (raw_payload + 10u);
        const size_t bodyLen = raw_len - (llcOff + 6u); /* EtherType[2] + payload */
        const size_t ethLen = 12u + bodyLen;
        if (ethLen > out_cap) return 0u;
        wcnCopy(out_eth + 0u, da, 6u);
        wcnCopy(out_eth + 6u, sa, 6u);
        wcnCopy(out_eth + 12u, llc + 6u, bodyLen);
        return ethLen;
    }
    return 0u;
}

extern "C" void tb376fc_wcn_init_reo_qdesc(
    uint8_t *qdesc_buf, size_t qdesc_cap, bool is_qos, uint16_t ba_win_size) {
    const size_t need = is_qos ? 512u : 128u;
    if (!qdesc_buf || qdesc_cap < need) return;
    wcnZero(qdesc_buf, need);
    const uint32_t win = (ba_win_size >= 1u && ba_win_size <= 256u) ? ba_win_size : 1u;
    /* Exact hal_reo_qdesc_setup_be */
    wrLe32(qdesc_buf + 0x00u, 0xddbeef84u);
    wrLe32(qdesc_buf + 0x04u, 0x00000101u);
    wrLe32(qdesc_buf + 0x08u, (1u << 2) | (1u << 6) | (1u << 9) | (1u << 13));
    wrLe32(qdesc_buf + 0x0cu, (win << 2) | (is_qos ? 1u : 0u));
    wrLe32(qdesc_buf + 0x10u, 0x00000100u);
    if (is_qos) {
        wrLe32(qdesc_buf + 0x80u, 0xadbeefa4u);
        wrLe32(qdesc_buf + 0x100u, 0xbdbeefa4u);
        wrLe32(qdesc_buf + 0x180u, 0xcdbeefa4u);
    }
}
