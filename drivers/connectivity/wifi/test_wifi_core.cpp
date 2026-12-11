/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Comprehensive Host C++17 ASan+UBSan Unit & Optional Firmware Integration Test Suite
 * for WCN7750 Wi-Fi (Tb376fcWcn7750).
 */

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "Tb376fcWcn7750.h"
#include "Tb376fcWcn7750Internal.h"

#define T_REQ(cond)                                                               \
    do {                                                                          \
        if (!(cond)) {                                                            \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);  \
            std::exit(1);                                                         \
        }                                                                         \
    } while (0)

namespace {

static std::vector<uint8_t> makeQmiResp(uint16_t msg_id, uint16_t txn_id, uint16_t res, uint16_t err,
                                        const std::vector<uint8_t> &extra_tlvs = {}) {
    std::vector<uint8_t> pkt(7u + 7u + extra_tlvs.size(), 0u);
    pkt[0] = TB376FC_WIFI_QMI_TYPE_RESP;
    tb376fc_wifi_priv::wrLe16(pkt.data() + 1u, txn_id);
    tb376fc_wifi_priv::wrLe16(pkt.data() + 3u, msg_id);
    tb376fc_wifi_priv::wrLe16(pkt.data() + 5u, static_cast<uint16_t>(7u + extra_tlvs.size()));
    pkt[7] = 0x02u;
    tb376fc_wifi_priv::wrLe16(pkt.data() + 8u, 4u);
    tb376fc_wifi_priv::wrLe16(pkt.data() + 10u, res);
    tb376fc_wifi_priv::wrLe16(pkt.data() + 12u, err);
    if (!extra_tlvs.empty()) {
        std::memcpy(pkt.data() + 14u, extra_tlvs.data(), extra_tlvs.size());
    }
    return pkt;
}

static std::vector<uint8_t> makeQmiInd(uint16_t msg_id) {
    std::vector<uint8_t> pkt(7u, 0u);
    pkt[0] = TB376FC_WIFI_QMI_TYPE_IND;
    tb376fc_wifi_priv::wrLe16(pkt.data() + 1u, 1u);
    tb376fc_wifi_priv::wrLe16(pkt.data() + 3u, msg_id);
    tb376fc_wifi_priv::wrLe16(pkt.data() + 5u, 0u);
    return pkt;
}

static std::vector<uint8_t> build80211Mgmt(
    bool probe_resp,
    const uint8_t bssid[6],
    uint16_t capab,
    const std::vector<uint8_t> &ies) {
    std::vector<uint8_t> f(36u + ies.size(), 0u);
    f[0] = probe_resp ? 0x50u : 0x80u; /* ProbeResp=0x50, Beacon=0x80 */
    f[1] = 0x00u;
    std::memset(f.data() + 4u, 0xff, 6u);
    std::memcpy(f.data() + 10u, bssid, 6u);
    std::memcpy(f.data() + 16u, bssid, 6u);
    tb376fc_wifi_priv::wrLe16(f.data() + 32u, 100u);
    tb376fc_wifi_priv::wrLe16(f.data() + 34u, capab);
    if (!ies.empty()) {
        std::memcpy(f.data() + 36u, ies.data(), ies.size());
    }
    return f;
}

static void appendIe(std::vector<uint8_t> *ies, uint8_t id, const void *data, uint8_t len) {
    ies->push_back(id);
    ies->push_back(len);
    const uint8_t *p = static_cast<const uint8_t *>(data);
    for (uint8_t i = 0u; i < len; ++i) ies->push_back(p[i]);
}

static void testStageW1QmiAndLiveFw() {
    /* Persist MAC parser */
    const char kPersistTxt[] = "# Persist MAC\nIntf0MacAddress=020000376FC1\nEND\n";
    uint8_t mac[6] = {};
    T_REQ(tb376fc_wifi_parse_persist_mac(
              reinterpret_cast<const uint8_t *>(kPersistTxt), sizeof(kPersistTxt) - 1u, mac) == TB376FC_WIFI_OK);
    const uint8_t expMac[6] = {0x02u, 0x00u, 0x00u, 0x37u, 0x6fu, 0xc1u};
    T_REQ(std::memcmp(mac, expMac, 6u) == 0);

    /* QRTR v2 (ver=3, 16B hdr) round-trip */
    uint8_t ctrl[20] = {};
    tb376fc_wifi_priv::wrLe32(ctrl, TB376FC_WIFI_QRTR_CMD_HELLO);
    uint8_t qframe[64] = {};
    const size_t qfLen = tb376fc_wifi_qrtr_pack_dual(
        3u, 1u, TB376FC_WIFI_QRTR_PORT_CTRL, 0xffffffffu, TB376FC_WIFI_QRTR_PORT_CTRL,
        TB376FC_WIFI_QRTR_CMD_HELLO, ctrl, sizeof(ctrl), qframe, sizeof(qframe));
    T_REQ(qfLen == 36u);
    uint8_t uver = 0u;
    uint32_t utype = 0u, unode = 0u, uport = 0u;
    const uint8_t *upay = nullptr;
    size_t upayLen = 0u;
    T_REQ(tb376fc_wifi_qrtr_unpack(qframe, qfLen, &uver, &utype, &unode, &uport, &upay, &upayLen) == TB376FC_WIFI_OK);
    T_REQ(uver == 3u && utype == TB376FC_WIFI_QRTR_CMD_HELLO && uport == TB376FC_WIFI_QRTR_PORT_CTRL && upayLen == 20u);
    /* Verify QRTR v1 confirm_rx=1 & dst_(node,port) extraction for RESUME_TX flow control */
    uint8_t qv1[64];
    const size_t qv1Len = tb376fc_wifi_qrtr_pack_v1(13u, 8u, 1u, 0x4001u, 1u, ctrl, sizeof(ctrl), qv1, sizeof(qv1));
    T_REQ(qv1Len == 52u);
    qv1[16] = 1u; /* confirm_rx = 1 */
    uint32_t udNode = 0u, udPort = 0u;
    bool uConfirm = false;
    T_REQ(tb376fc_wifi_qrtr_unpack_ex(
              qv1, qv1Len, &uver, &utype, &unode, &uport, &udNode, &udPort, &uConfirm, &upay, &upayLen) == TB376FC_WIFI_OK);
    T_REQ(uver == 1u && unode == 13u && uport == 8u && udNode == 1u && udPort == 0x4001u && uConfirm);

    /* Complete Stage W1 WLFW handshake */
    Tb376fcWifiWlfwSession s;
    tb376fc_wifi_wlfw_init(&s);
    uint8_t buf[4096];
    size_t len = 0u;

    T_REQ(tb376fc_wifi_wlfw_encode_ind_register(1u, buf, sizeof(buf), &len) == TB376FC_WIFI_OK);
    auto r1 = makeQmiResp(TB376FC_WIFI_WLFW_IND_REGISTER_REQ, 1u, 0u, 0u);
    T_REQ(tb376fc_wifi_wlfw_handle_rx_qmi(&s, r1.data(), r1.size()) == TB376FC_WIFI_OK);
    T_REQ(s.state == TB376FC_WIFI_WLFW_IND_REGISTERED);

    T_REQ(tb376fc_wifi_wlfw_encode_host_cap(
              2u, TB376FC_WIFI_IOVA_START, TB376FC_WIFI_IOVA_ADVERTISED_SPAN,
              TB376FC_WIFI_WLAN_MSA_PA, TB376FC_WIFI_WLAN_MSA_SIZE,
              buf, sizeof(buf), &len) == TB376FC_WIFI_OK);
    /* Verify stock Android TB376FC HOST_CAP TLVs: 0x26 chipInfo[3]=0, 0x27=0x40 (bit 6 only), 0x2c=8 (LPDDR5),
     * and 0x2d gpio_num[6]={35, 0xffff, 132, 32, 80, 0xffff} (icnss2.ko + wpss.b06 0xc0bfaad4..0xc0bfaae8) */
    {
        bool saw26 = false, saw27 = false, saw2c = false, saw2d = false;
        size_t qpos = 7u;
        while (qpos + 3u <= len) {
            const uint8_t tag = buf[qpos];
            const uint16_t tlen = tb376fc_wifi_priv::rdLe16(buf + qpos + 1u);
            qpos += 3u;
            T_REQ(qpos + tlen <= len);
            if (tag == 0x26u && tlen == 18u) {
                T_REQ(buf[qpos + 0u] == 0u && buf[qpos + 1u] == 1u &&
                      buf[qpos + 2u] == 0u && buf[qpos + 3u] == 0u && buf[qpos + 4u] == 1u);
                saw26 = true;
            } else if (tag == 0x27u && tlen == 8u) {
                T_REQ(tb376fc_wifi_priv::rdLe64(buf + qpos) == 0x40ull);
                saw27 = true;
            } else if (tag == 0x2cu && tlen == 4u) {
                T_REQ(tb376fc_wifi_priv::rdLe32(buf + qpos) == 8u);
                saw2c = true;
            } else if (tag == 0x2du && tlen == 25u) {
                T_REQ(buf[qpos + 0u] == 6u);
                T_REQ(tb376fc_wifi_priv::rdLe32(buf + qpos + 1u + 0u * 4u) == 35u);
                T_REQ(tb376fc_wifi_priv::rdLe32(buf + qpos + 1u + 1u * 4u) == 0xffffu);
                T_REQ(tb376fc_wifi_priv::rdLe32(buf + qpos + 1u + 2u * 4u) == 132u);
                T_REQ(tb376fc_wifi_priv::rdLe32(buf + qpos + 1u + 3u * 4u) == 32u);
                T_REQ(tb376fc_wifi_priv::rdLe32(buf + qpos + 1u + 4u * 4u) == 80u);
                T_REQ(tb376fc_wifi_priv::rdLe32(buf + qpos + 1u + 5u * 4u) == 0xffffu);
                saw2d = true;
            }
            qpos += tlen;
        }
        T_REQ(saw26 && saw27 && saw2c && saw2d);
    }
    T_REQ(tb376fc_wifi_wlfw_encode_host_cap(
              2u, TB376FC_WIFI_IOVA_START, TB376FC_WIFI_IOVA_ADVERTISED_SPAN,
              0x0f000000ULL, 0x1000ULL, buf, sizeof(buf), &len) == TB376FC_WIFI_ERR_FORBIDDEN_PA);
    auto r2 = makeQmiResp(TB376FC_WIFI_WLFW_HOST_CAP_REQ, 2u, 0u, 0u);
    T_REQ(tb376fc_wifi_wlfw_handle_rx_qmi(&s, r2.data(), r2.size()) == TB376FC_WIFI_OK);

    T_REQ(tb376fc_wifi_wlfw_encode_msa_info(
              3u, TB376FC_WIFI_WLAN_MSA_PA, static_cast<uint32_t>(TB376FC_WIFI_WLAN_MSA_SIZE),
              buf, sizeof(buf), &len) == TB376FC_WIFI_OK);
    T_REQ(tb376fc_wifi_wlfw_encode_empty_req(TB376FC_WIFI_WLFW_MSA_READY_REQ, 4u, buf, sizeof(buf), &len) == TB376FC_WIFI_OK);
    T_REQ(len == 7u);
    auto r4 = makeQmiResp(TB376FC_WIFI_WLFW_MSA_READY_REQ, 4u, 0u, 0u);
    T_REQ(tb376fc_wifi_wlfw_handle_rx_qmi(&s, r4.data(), r4.size()) == TB376FC_WIFI_OK);

    std::vector<uint8_t> capTlvs = {
        0x10u, 8u, 0u, 0x21u, 0u, 0u, 0u, 0x04u, 0u, 0u, 0u,
        0x11u, 4u, 0u, 0xffu, 0u, 0u, 0u,
        0x14u, 9u, 0u, 'Q','C','_','O','R','N','E','_','1'
    };
    auto rCap = makeQmiResp(TB376FC_WIFI_WLFW_CAP_REQ, 5u, 0u, 0u, capTlvs);
    T_REQ(tb376fc_wifi_wlfw_handle_rx_qmi(&s, rCap.data(), rCap.size()) == TB376FC_WIFI_OK);
    T_REQ(s.dev_info.chip_id == 0x21u && s.dev_info.board_id == 0xffu);
    T_REQ(std::strcmp(s.dev_info.fw_build_id, "QC_ORNE_1") == 0);

    T_REQ(tb376fc_wifi_wlfw_encode_bdf_chunk_ex(
              6u, 0xffu, TB376FC_WIFI_BDF_TYPE_REGDB, 24278u, 0u, expMac, 6u, 0u, buf, sizeof(buf), &len) == TB376FC_WIFI_OK);
    /* Verify icnss2.ko:0x12c50..0x12c98 wire layout: TLV 0x10=file_id(0xff), TLV 0x15=U8 bdf_type(4) */
    T_REQ(len >= 47u);
    T_REQ(buf[7] == 0x01u && buf[10] == 1u);
    T_REQ(buf[11] == 0x10u && buf[14] == 0xffu && buf[15] == 0u);
    T_REQ(buf[len - 4u] == 0x15u && buf[len - 3u] == 1u && buf[len - 1u] == TB376FC_WIFI_BDF_TYPE_REGDB);
    T_REQ(tb376fc_wifi_wlfw_encode_bdf_chunk(
              6u, TB376FC_WIFI_BDF_TYPE_ELF, 125420u, 0u, expMac, 6u, 1u, buf, sizeof(buf), &len) == TB376FC_WIFI_OK);
    T_REQ(buf[len - 4u] == 0x15u && buf[len - 1u] == TB376FC_WIFI_BDF_TYPE_ELF);
    T_REQ(tb376fc_wifi_wlfw_encode_ucode_info(
              TB376FC_WIFI_WLFW_M3_INFO_REQ, 7u, TB376FC_WIFI_IOVA_PHY_UCODE, 283276u, buf, sizeof(buf), &len) == TB376FC_WIFI_OK);
    T_REQ(tb376fc_wifi_wlfw_encode_ucode_info(
              TB376FC_WIFI_WLFW_AUX_UC_INFO_REQ, 8u, TB376FC_WIFI_IOVA_AUX_UCODE, 53672u, buf, sizeof(buf), &len) == TB376FC_WIFI_OK);
    T_REQ(tb376fc_wifi_wlfw_encode_qdss_cfg_chunk(9u, 4688u, 0u, expMac, 6u, 1u, buf, sizeof(buf), &len) == TB376FC_WIFI_OK);

    auto iInit = makeQmiInd(TB376FC_WIFI_WLFW_FW_INIT_DONE_IND);
    T_REQ(tb376fc_wifi_wlfw_handle_rx_qmi(&s, iInit.data(), iInit.size()) == TB376FC_WIFI_OK);
    auto iCal = makeQmiInd(TB376FC_WIFI_WLFW_CAL_DONE_IND);
    T_REQ(tb376fc_wifi_wlfw_handle_rx_qmi(&s, iCal.data(), iCal.size()) == TB376FC_WIFI_OK);
    T_REQ(tb376fc_wifi_wlfw_encode_cal_report(10u, buf, sizeof(buf), &len) == TB376FC_WIFI_OK);
    auto iReady = makeQmiInd(TB376FC_WIFI_WLFW_FW_READY_IND);
    T_REQ(tb376fc_wifi_wlfw_handle_rx_qmi(&s, iReady.data(), iReady.size()) == TB376FC_WIFI_OK);

    T_REQ(tb376fc_wifi_wlfw_encode_wlan_cfg_7750(11u, buf, sizeof(buf), &len) == TB376FC_WIFI_OK);
    auto rCfg = makeQmiResp(TB376FC_WIFI_WLFW_WLAN_CFG_REQ, 11u, 0u, 0u);
    T_REQ(tb376fc_wifi_wlfw_handle_rx_qmi(&s, rCfg.data(), rCfg.size()) == TB376FC_WIFI_OK);
    T_REQ(tb376fc_wifi_wlfw_encode_wlan_mode(12u, TB376FC_WIFI_WLFW_MODE_MISSION, true, buf, sizeof(buf), &len) == TB376FC_WIFI_OK);
    auto rMode = makeQmiResp(TB376FC_WIFI_WLFW_WLAN_MODE_REQ, 12u, 0u, 0u);
    T_REQ(tb376fc_wifi_wlfw_handle_rx_qmi(&s, rMode.data(), rMode.size()) == TB376FC_WIFI_OK);
    T_REQ(s.state == TB376FC_WIFI_WLFW_MISSION_MODE);

    /* Optional firmware sanity check when TB376FC_WIFI_FW_DIR is configured */
    const char *fwDir = std::getenv("TB376FC_WIFI_FW_DIR");
    if (fwDir && fwDir[0] != '\0') {
        std::ifstream mdt(std::string(fwDir) + "/wpss.mdt", std::ios::binary);
        if (mdt.good()) {
            std::vector<uint8_t> mdtBytes((std::istreambuf_iterator<char>(mdt)), std::istreambuf_iterator<char>());
            T_REQ(mdtBytes.size() == 4844u);
            Tb376fcIpc2PasImage img;
            T_REQ(tb376fc_ipc2_pas_parse_elf(mdtBytes.data(), mdtBytes.size(), &img) == TB376FC_IPC2_OK);
            uint64_t relocPa = 0ull;
            T_REQ(tb376fc_ipc2_pas_validate_carveout(
                      &img, TB376FC_WIFI_WPSS_CARVEOUT_PA, TB376FC_WIFI_WPSS_CARVEOUT_SIZE, &relocPa) == TB376FC_IPC2_OK);
        }
    }
}

static void testStageW2WmiAnd80211Scan() {
    /* WCN7750 Static BAR windowing (hal_get_window_address_7750) */
    T_REQ(tb376fc_wifi_bar_window_off(0x00003278u) == 0x00003278u);
    T_REQ(tb376fc_wifi_bar_window_off(0x01b80000u) == 0x00100000u);
    T_REQ(tb376fc_wifi_bar_window_off(0x01b85408u) == 0x00105408u);
    T_REQ(tb376fc_wifi_bar_window_off(0x00a38500u) == 0x000b8500u);
    T_REQ(tb376fc_wifi_bar_window_off(0x00100010u) == 0x00180010u);

    /* CE SRNG descriptors (ce_send_nolock_srng: w1[31:16]=nbytes, w2[15:0]=meta_data) */
    uint8_t src16[16] = {}, dst8[8] = {}, stat16[16] = {};
    tb376fc_wifi_ce_pack_src_desc(0x1b0204000ULL, 100u, 7u, src16);
    T_REQ(tb376fc_wifi_priv::rdLe32(src16 + 0u) == 0xb0204000u);
    T_REQ(tb376fc_wifi_priv::rdLe32(src16 + 4u) == ((100u << 16) | 0x01u));
    T_REQ(tb376fc_wifi_priv::rdLe32(src16 + 8u) == 7u);
    tb376fc_wifi_ce_pack_dst_desc(0xb0210000ULL, dst8);
    T_REQ(tb376fc_wifi_priv::rdLe32(dst8) == 0xb0210000u);

    uint16_t nb = 0u, meta = 0u;
    bool gather = true;
    T_REQ(!tb376fc_wifi_ce_unpack_dst_status_ex(stat16, &nb, &meta, &gather));
    tb376fc_wifi_priv::wrLe32(stat16 + 0u, (240u << 16) | (1u << 9));
    tb376fc_wifi_priv::wrLe32(stat16 + 4u, 11u);
    T_REQ(tb376fc_wifi_ce_unpack_dst_status_ex(stat16, &nb, &meta, &gather) && nb == 240u && meta == 11u && gather);
    tb376fc_wifi_priv::wrLe32(stat16 + 0u, (240u << 16));
    T_REQ(tb376fc_wifi_ce_unpack_dst_status(stat16, &nb, &meta) && nb == 240u && meta == 11u);

    /* HTC + WMI handshake & MGMT_RX scan pipeline (exact qca_cld3_wcn7750.ko wire lengths & event IDs) */
    Tb376fcWifiWmiCtx wmi = {};
    Tb376fcWifiScanTable scan;
    tb376fc_wifi_scan_table_init(&scan);

    uint8_t htcReadyExt[16] = {};
    tb376fc_wifi_priv::wrLe16(htcReadyExt + 2u, 8u);
    tb376fc_wifi_priv::wrLe16(htcReadyExt + 8u, TB376FC_WIFI_HTC_MSG_READY_EXT);
    tb376fc_wifi_priv::wrLe16(htcReadyExt + 10u, 32u);
    tb376fc_wifi_priv::wrLe16(htcReadyExt + 12u, 2048u);
    T_REQ(tb376fc_wifi_htc_handle_ctrl_rx(&wmi, htcReadyExt, sizeof(htcReadyExt), 0u) == TB376FC_WIFI_OK &&
          wmi.htc_ready && wmi.htc_credit_count == 32u);
    wmi.htc_ready = false;

    uint8_t htcReady[16] = {};
    tb376fc_wifi_priv::wrLe16(htcReady + 2u, 8u);
    tb376fc_wifi_priv::wrLe16(htcReady + 8u, TB376FC_WIFI_HTC_MSG_READY);
    tb376fc_wifi_priv::wrLe16(htcReady + 10u, 2u);
    tb376fc_wifi_priv::wrLe16(htcReady + 12u, 2176u);
    T_REQ(tb376fc_wifi_htc_handle_ctrl_rx(&wmi, htcReady, sizeof(htcReady), 0u) == TB376FC_WIFI_OK && wmi.htc_ready);

    /* Exact htc_connect_service (payLen=8, total=16B) & htc_start (payLen=12, total=20B) */
    uint8_t connPkt[32] = {};
    T_REQ(tb376fc_wifi_htc_build_connect_service(TB376FC_WIFI_HTC_SVC_WMI_CONTROL, connPkt, sizeof(connPkt)) == 16u);
    T_REQ(tb376fc_wifi_priv::rdLe16(connPkt + 2u) == 8u &&
          tb376fc_wifi_priv::rdLe16(connPkt + 12u) == 0x0200u); /* credit_alloc=2 */
    T_REQ(tb376fc_wifi_htc_build_connect_service(TB376FC_WIFI_HTC_SVC_HTT_DATA, connPkt, sizeof(connPkt)) == 16u);
    T_REQ(tb376fc_wifi_priv::rdLe16(connPkt + 12u) == 0x0008u); /* NO_CRED_FC */
    uint8_t connResp[16] = {};
    tb376fc_wifi_priv::wrLe16(connResp + 2u, 8u);
    tb376fc_wifi_priv::wrLe16(connResp + 8u, TB376FC_WIFI_HTC_MSG_CONNECT_RESP);
    tb376fc_wifi_priv::wrLe16(connResp + 10u, TB376FC_WIFI_HTC_SVC_WMI_CONTROL);
    connResp[12] = 0u; connResp[13] = 1u;
    T_REQ(tb376fc_wifi_htc_handle_ctrl_rx(&wmi, connResp, sizeof(connResp), TB376FC_WIFI_HTC_SVC_WMI_CONTROL) == TB376FC_WIFI_OK);
    T_REQ(wmi.htc_wmi_connected && wmi.htc_wmi_ep == 1u);
    tb376fc_wifi_priv::wrLe16(connResp + 10u, TB376FC_WIFI_HTC_SVC_WMI_DIAG);
    connResp[12] = 0u; connResp[13] = 3u;
    T_REQ(tb376fc_wifi_htc_handle_ctrl_rx(&wmi, connResp, sizeof(connResp), TB376FC_WIFI_HTC_SVC_WMI_DIAG) == TB376FC_WIFI_OK);
    T_REQ(wmi.htc_diag_connected && wmi.htc_diag_ep == 3u);
    T_REQ(tb376fc_wifi_htc_build_setup_complete_ex(connPkt, sizeof(connPkt)) == 20u);
    T_REQ(tb376fc_wifi_priv::rdLe16(connPkt + 2u) == 12u && connPkt[16] == 0u);

    /* Simulate WMI_SERVICE_AVAILABLE (0x0003) -> WMI_SERVICE_READY (0x0001) -> EXT (0x4009) -> EXT2 (0x4022) */
    uint8_t svcAvail[16] = {};
    svcAvail[0] = 1u;
    tb376fc_wifi_priv::wrLe16(svcAvail + 2u, 8u);
    tb376fc_wifi_priv::wrLe32(svcAvail + 8u, TB376FC_WIFI_WMI_SERVICE_AVAILABLE_EVENTID);
    T_REQ(tb376fc_wifi_wmi_handle_rx_pkt(&wmi, &scan, svcAvail, sizeof(svcAvail)) == TB376FC_WIFI_OK);
    T_REQ(wmi.wmi_service_avail && !wmi.wmi_service_ready && !wmi.wmi_service_ext_ready);

    std::vector<uint8_t> svcReady(12u + 12u + 24u, 0u);
    svcReady[0] = 1u;
    tb376fc_wifi_priv::wrLe16(svcReady.data() + 2u, 40u);
    tb376fc_wifi_priv::wrLe32(svcReady.data() + 8u, TB376FC_WIFI_WMI_SERVICE_READY_EVENTID);
    tb376fc_wifi_priv::wrLe32(svcReady.data() + 12u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_SERVICE_READY, 8u));
    tb376fc_wifi_priv::wrLe32(svcReady.data() + 16u, 0x01000000u);
    tb376fc_wifi_priv::wrLe32(svcReady.data() + 20u, 0x00000670u);
    tb376fc_wifi_priv::wrLe32(svcReady.data() + 24u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT, 20u));
    tb376fc_wifi_priv::wrLe32(svcReady.data() + 28u, TB376FC_WIFI_WMI_TLV_HDR(0x0022u, 16u));
    tb376fc_wifi_priv::wrLe32(svcReady.data() + 32u, 1u);
    tb376fc_wifi_priv::wrLe32(svcReady.data() + 36u, 4096u);
    tb376fc_wifi_priv::wrLe32(svcReady.data() + 44u, 8u);
    T_REQ(tb376fc_wifi_wmi_handle_rx_pkt(&wmi, &scan, svcReady.data(), svcReady.size()) == TB376FC_WIFI_OK);
    T_REQ(wmi.wmi_service_ready && wmi.num_mem_reqs == 1u);

    tb376fc_wifi_priv::wrLe32(svcAvail + 8u, TB376FC_WIFI_WMI_SERVICE_READY_EXT_EVENTID);
    T_REQ(tb376fc_wifi_wmi_handle_rx_pkt(&wmi, &scan, svcAvail, sizeof(svcAvail)) == TB376FC_WIFI_OK && wmi.wmi_service_ext_ready);
    tb376fc_wifi_priv::wrLe32(svcAvail + 8u, TB376FC_WIFI_WMI_SERVICE_READY_EXT2_EVENTID);
    T_REQ(tb376fc_wifi_wmi_handle_rx_pkt(&wmi, &scan, svcAvail, sizeof(svcAvail)) == TB376FC_WIFI_OK && wmi.wmi_service_ext2_ready);
    T_REQ(TB376FC_WIFI_WMI_MGMT_RX_EVENTID == 0x00007001u);
    T_REQ(TB376FC_WIFI_WMI_PEER_ASSOC_CMDID == 0x00006005u);
    T_REQ(TB376FC_WIFI_WMI_VDEV_INSTALL_KEY_CMDID == 0x00005009u);
    wmi.mem_reqs[0].mapped_iova = 0xb0800000ULL;
    wmi.mem_reqs[0].mapped_bytes = 32768u;

    uint8_t cmdBuf[1536] = {};
    /* !has_preferred_hw_mode omits TAG 0x0203 (384B base TLV, exact cold_trace L167) */
    T_REQ(!wmi.has_preferred_hw_mode);
    T_REQ(tb376fc_wifi_wmi_build_init_cmd(&wmi, cmdBuf, sizeof(cmdBuf)) == 8u + 4u + 0x180u + 0x14u);
    /* exact stock Android cold_trace L166 w9..w15 + silicon-verified wmi+0xa4=2 */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x024u) == 5u);  /* num_vdevs */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x028u) == 17u); /* num_peers */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x02cu) == 3u);  /* num_offload_peers */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x030u) == 3u);  /* num_offload_reorder_buffs */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x034u) == 2u);  /* num_peer_keys */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x038u) == 34u); /* num_tids */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x03cu) == 16u); /* ast_skid_limit */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x0a4u) == 2u);  /* beacon_tx_offload_max_vdev */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x09cu) == 0u);
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x110u) == 0u);
    /* Optional TAG 0x0203 still emitted cleanly when has_preferred_hw_mode=true */
    wmi.has_preferred_hw_mode = true;
    wmi.preferred_hw_mode_id = 0u;
    T_REQ(tb376fc_wifi_wmi_build_init_cmd(&wmi, cmdBuf, sizeof(cmdBuf)) == 8u + 4u + 0x194u + 0x14u);
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x180u + 0x14u + 0x08u) == 0u);
    wmi.has_preferred_hw_mode = false;
    T_REQ(TB376FC_WIFI_WMI_TAG_SCAN_EVENT == 0x0024u);
    T_REQ(TB376FC_WIFI_WMI_TAG_MGMT_RX_HDR == 0x002cu);
    T_REQ(TB376FC_WIFI_WMI_TAG_SCAN_CHAN_LIST == 0x004fu);
    T_REQ(TB376FC_WIFI_WMI_SCAN_CHAN_LIST_CMDID == 0x00003003u);

    /* Exact HTT_H2T RXDMA SRNG + RX_RING_SELECTION_CFG + RXDMA buffer descriptor tests */
    uint8_t rxdmaDesc[8] = {};
    tb376fc_wifi_rxdma_pack_buf_desc(0x00000001b0300800ULL, 7u, 0u, rxdmaDesc);
    T_REQ(tb376fc_wifi_priv::rdLe32(rxdmaDesc + 0u) == 0xb0300800u &&
          tb376fc_wifi_priv::rdLe32(rxdmaDesc + 4u) == 0x00007001u);

    T_REQ(tb376fc_wifi_htt_build_ver_req(1u, cmdBuf, sizeof(cmdBuf)) == 12u);
    T_REQ(cmdBuf[0] == 1u && cmdBuf[1] == 0u &&
          tb376fc_wifi_priv::rdLe16(cmdBuf + 2u) == 4u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 8u) == 0u);

    T_REQ(tb376fc_wifi_htt_build_sring_setup(
              1u, 0x0007010bu, 0xb0189000ULL, 0x00080800u,
              0xb018500cULL, 0xb018400cULL, 0xc0000040ULL, 0x33bu,
              0x00010008u, 0u, cmdBuf, sizeof(cmdBuf)) == 64u);
    T_REQ(cmdBuf[0] == 1u && tb376fc_wifi_priv::rdLe16(cmdBuf + 2u) == 56u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 8u) == 0x0007010bu &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 12u) == 0xb0189000u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 20u) == 0x00080800u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 40u) == 0xc0000040u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 48u) == 0x33bu &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 52u) == 0x00010008u);

    T_REQ(tb376fc_wifi_htt_build_rx_ring_cfg(1u, 1u, 0u, 1664u, cmdBuf, sizeof(cmdBuf)) == 120u);
    T_REQ(cmdBuf[0] == 1u && tb376fc_wifi_priv::rdLe16(cmdBuf + 2u) == 112u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 8u + 0x00u) == 0x0c00010cu &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 8u + 0x04u) == 0x00000680u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 8u + 0x10u) == 0x01000000u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 8u + 0x2cu) == 0x00800020u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 8u + 0x38u) == 0x000007b8u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 8u + 0x3cu) == 0x000115cau);

    /* WMI_SET_COUNTRY (0x3a001, TAG 0x025f, "CN") + WMI_PDEV_SET_PARAM (0x4003, IDLE_PS=1)
     *          + WMI_VDEV_SET_PARAM (0x5008, TAG 0x005f) — exact cold_trace L171/L269/L358 */
    const char ccCn[2] = {'C', 'N'};
    T_REQ(tb376fc_wifi_wmi_build_set_country_cmd(2u, 0u, ccCn, cmdBuf, sizeof(cmdBuf)) == 24u);
    T_REQ(cmdBuf[0] == 2u && tb376fc_wifi_priv::rdLe16(cmdBuf + 2u) == 16u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 8u) == TB376FC_WIFI_WMI_SET_COUNTRY_CMDID &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 12u) == TB376FC_WIFI_WMI_TLV_HDR(0x025fu, 0x0008u) &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 16u) == 0u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 20u) == 0x00004e43u);
    T_REQ(tb376fc_wifi_wmi_build_pdev_set_param_cmd(
              2u, 0u, TB376FC_WIFI_WMI_PDEV_PARAM_IDLE_PS, 1u, cmdBuf, sizeof(cmdBuf)) == 28u);
    T_REQ(cmdBuf[0] == 2u && tb376fc_wifi_priv::rdLe16(cmdBuf + 2u) == 20u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 8u) == 0x00004003u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 12u) == TB376FC_WIFI_WMI_TLV_HDR(0x0052u, 0x000cu) &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 16u) == 0u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 20u) == 0x2cu &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 24u) == 1u);
    T_REQ(tb376fc_wifi_wmi_build_vdev_set_param_cmd(
              2u, 0u, 0x30u, 1u, cmdBuf, sizeof(cmdBuf)) == 28u);
    T_REQ(cmdBuf[0] == 2u && tb376fc_wifi_priv::rdLe16(cmdBuf + 2u) == 20u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 8u) == TB376FC_WIFI_WMI_VDEV_SET_PARAM_CMDID &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 12u) == TB376FC_WIFI_WMI_TLV_HDR(0x005fu, 0x000cu) &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 16u) == 0u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 20u) == 0x30u &&
          tb376fc_wifi_priv::rdLe32(cmdBuf + 24u) == 1u);

    /* Verify WMI_READY_EVENTID MAC extraction at exact stock offsets +0x1c/+0x20 */
    std::vector<uint8_t> readyEvt(12u + 0x50u, 0u);
    readyEvt[0] = 2u;
    tb376fc_wifi_priv::wrLe16(readyEvt.data() + 2u, 4u + 0x50u);
    tb376fc_wifi_priv::wrLe32(readyEvt.data() + 8u, TB376FC_WIFI_WMI_READY_EVENTID);
    tb376fc_wifi_priv::wrLe32(readyEvt.data() + 12u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_READY_EVENT, 0x4cu));
    tb376fc_wifi_priv::wrLe32(readyEvt.data() + 12u + 0x1cu, 0x37000002u);
    tb376fc_wifi_priv::wrLe32(readyEvt.data() + 12u + 0x20u, 0x0000c16fu);
    T_REQ(tb376fc_wifi_wmi_handle_rx_pkt(&wmi, &scan, readyEvt.data(), readyEvt.size()) == TB376FC_WIFI_OK);
    T_REQ(wmi.wmi_ready && wmi.sta_mac[0] == 0x02u && wmi.sta_mac[1] == 0x00u &&
          wmi.sta_mac[4] == 0x6fu && wmi.sta_mac[5] == 0xc1u);

    const uint8_t staMac[6] = {0x02u,0x00u,0x00u,0x37u,0x6fu,0xc1u};
    T_REQ(tb376fc_wifi_wmi_build_vdev_create_cmd(2u, 0u, staMac, cmdBuf, sizeof(cmdBuf)) == 100u);
    /* VDEV_CREATE MUST use vdev_type=2 (WMI_VDEV_TYPE_STA, NOT 1=AP!) and pdev_id=0 (cold_trace L336) */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x08u) == TB376FC_WIFI_WMI_VDEV_TYPE_STA);
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x1cu) == 0u);
    uint32_t freqs[48] = {};
    const uint32_t nFreqs = tb376fc_wifi_default_24g_5g_freqs(freqs, 48u);
    T_REQ(nFreqs == 38u);
    const size_t chanListLen = tb376fc_wifi_wmi_build_scan_chan_list_cmd(2u, freqs, nFreqs, cmdBuf, sizeof(cmdBuf));
    T_REQ(chanListLen == 12u + 0x14u + 38u * 0x1cu);
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 8u) == TB376FC_WIFI_WMI_SCAN_CHAN_LIST_CMDID);
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x08u) == 2u); /* flags = 2 (cold_trace L271 w2=2) */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x0cu) == 0u); /* pdev_id = 0 (cold_trace L271 w3=0) */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x14u + 0x10u) == 0x00221881u); /* 2412 MHz passive info */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x14u + 0x14u) == 0x00140000u); /* reg_info_1 */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x14u + 0x18u) == 0x00011400u); /* reg_info_2 */
    /* Passive Beacon scan when opt_ssid==nullptr (PASSIVE=0x1, NO BCAST_PROBE=0x2, num_ssids=0, dwell=130) */
    T_REQ(tb376fc_wifi_wmi_build_start_scan_cmd(2u, 0u, 0xa001u, staMac, freqs, 26u, nullptr, 0u, cmdBuf, sizeof(cmdBuf)) > 200u);
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x04u) == 0xa001u);     /* scan_id */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x08u) == 0xa000u);     /* scan_req_id */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x14u) == 0x01ffu);     /* notify_scan_events */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x1cu) == 130u);        /* dwell_time_passive = 130ms */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x3cu) == 0x00800011u); /* scan_ctrl_flags PASSIVE */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x4cu) == 0u);          /* num_ssids = 0 */
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x54u) == 0u);          /* n_probes = 0 */
    /* Targeted SSID scan still emits active flags (0x00800c3e, num_ssids=1, n_probes=2) */
    const uint8_t probeSsid[4] = {'T','E','S','T'};
    T_REQ(tb376fc_wifi_wmi_build_start_scan_cmd(2u, 0u, 0xa002u, staMac, freqs, 26u, probeSsid, 4u, cmdBuf, sizeof(cmdBuf)) > 200u);
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x3cu) == 0x00800c3eu);
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x4cu) == 1u);
    T_REQ(tb376fc_wifi_priv::rdLe32(cmdBuf + 12u + 0x54u) == 2u);

    /* Verify WMI_SCAN_EVENTID (TAG 0x0024) sets scan_started + scan_completed */
    uint8_t scanEvt[12u + 0x24u] = {};
    scanEvt[0] = 1u;
    tb376fc_wifi_priv::wrLe16(scanEvt + 2u, 4u + 0x24u);
    tb376fc_wifi_priv::wrLe32(scanEvt + 8u, TB376FC_WIFI_WMI_SCAN_EVENTID);
    tb376fc_wifi_priv::wrLe32(scanEvt + 12u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_SCAN_EVENT, 0x20u));
    tb376fc_wifi_priv::wrLe32(scanEvt + 16u, TB376FC_WIFI_WMI_SCAN_EV_STARTED);
    T_REQ(tb376fc_wifi_wmi_handle_rx_pkt(&wmi, &scan, scanEvt, sizeof(scanEvt)) == TB376FC_WIFI_OK);
    T_REQ(scan.scan_started && !scan.scan_completed);
    tb376fc_wifi_priv::wrLe32(scanEvt + 16u, TB376FC_WIFI_WMI_SCAN_EV_COMPLETED);
    T_REQ(tb376fc_wifi_wmi_handle_rx_pkt(&wmi, &scan, scanEvt, sizeof(scanEvt)) == TB376FC_WIFI_OK);
    T_REQ(scan.scan_completed && scan.scan_events_seen == 2u);

    /* AP #1: 5 GHz Ch 149 (5745 MHz) WPA3-SAE + PMF-Required, UTF-8 SSID "小新Pad-5G" */
    const uint8_t bssid1[6] = {0xa0u,0xb1u,0xc2u,0x11u,0x22u,0x33u};
    const char kUtf8Ssid[] = "\xe5\xb0\x8f\xe6\x96\xb0Pad-5G";
    const uint8_t rsnWpa3Sae[] = {
        0x01u,0x00u, 0x00u,0x0fu,0xacu,0x04u, 0x01u,0x00u, 0x00u,0x0fu,0xacu,0x04u,
        0x01u,0x00u, 0x00u,0x0fu,0xacu,0x08u, 0xc0u,0x00u /* MFPC+MFPR */
    };
    std::vector<uint8_t> ies1;
    appendIe(&ies1, 0u, kUtf8Ssid, static_cast<uint8_t>(sizeof(kUtf8Ssid) - 1u));
    const uint8_t htOp149[2] = {149u, 0u};
    appendIe(&ies1, 61u, htOp149, 2u);
    appendIe(&ies1, 48u, rsnWpa3Sae, sizeof(rsnWpa3Sae));
    auto bcn1 = build80211Mgmt(false, bssid1, 0x0411u, ies1);

    /* Wrap bcn1 inside WMI_MGMT_RX_EVENTID (0x9001) to test end-to-end WMI RX -> 802.11 IE parse */
    const size_t alignedBcn = (bcn1.size() + 3u) & ~static_cast<size_t>(3u);
    std::vector<uint8_t> mgmtEvt(12u + 0x48u + 4u + alignedBcn, 0u);
    mgmtEvt[0] = 2u;
    tb376fc_wifi_priv::wrLe16(mgmtEvt.data() + 2u, static_cast<uint16_t>(mgmtEvt.size() - 8u));
    tb376fc_wifi_priv::wrLe32(mgmtEvt.data() + 8u, TB376FC_WIFI_WMI_MGMT_RX_EVENTID);
    uint8_t *mhdr = mgmtEvt.data() + 12u;
    tb376fc_wifi_priv::wrLe32(mhdr + 0x00u, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_MGMT_RX_HDR, 0x44u));
    tb376fc_wifi_priv::wrLe32(mhdr + 0x08u, 53u); /* snr=53 -> -42 dBm */
    tb376fc_wifi_priv::wrLe32(mhdr + 0x14u, static_cast<uint32_t>(bcn1.size()));
    tb376fc_wifi_priv::wrLe32(mhdr + 0x44u, 5745u);
    uint8_t *marr = mhdr + 0x48u;
    tb376fc_wifi_priv::wrLe32(marr, TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_BYTE, alignedBcn));
    std::memcpy(marr + 4u, bcn1.data(), bcn1.size());
    T_REQ(tb376fc_wifi_wmi_handle_rx_pkt(&wmi, &scan, mgmtEvt.data(), mgmtEvt.size()) == TB376FC_WIFI_OK);
    T_REQ(scan.count == 1u && scan.aps[0].channel == 149u && scan.aps[0].rssi_dbm == -42 &&
          scan.aps[0].security == TB376FC_WIFI_SEC_WPA3_SAE && scan.aps[0].pmf_required);

    /* AP #2: 2.4 GHz Ch 6 hidden Beacon (-68 dBm), then un-hidden by ProbeResp (-55 dBm, WPA2/WPA3) */
    const uint8_t bssid2[6] = {0x12u,0x34u,0x56u,0x78u,0x9au,0xbcu};
    const uint8_t rsnTrans[] = {
        0x01u,0x00u, 0x00u,0x0fu,0xacu,0x04u, 0x01u,0x00u, 0x00u,0x0fu,0xacu,0x04u,
        0x02u,0x00u, 0x00u,0x0fu,0xacu,0x02u, 0x00u,0x0fu,0xacu,0x08u, 0x80u,0x00u
    };
    std::vector<uint8_t> ies2Hidden;
    const uint8_t zeroSsid[6] = {};
    appendIe(&ies2Hidden, 0u, zeroSsid, 6u);
    const uint8_t ds6 = 6u;
    appendIe(&ies2Hidden, 3u, &ds6, 1u);
    appendIe(&ies2Hidden, 48u, rsnTrans, sizeof(rsnTrans));
    auto bcn2 = build80211Mgmt(false, bssid2, 0x0411u, ies2Hidden);
    T_REQ(tb376fc_wifi_parse_80211_mgmt_bss(bcn2.data(), bcn2.size(), 2437u, -68, &scan) == TB376FC_WIFI_OK);
    T_REQ(scan.count == 2u && scan.aps[1].hidden_ssid);

    std::vector<uint8_t> ies2Probe;
    appendIe(&ies2Probe, 0u, "Lab-Transition", 14u);
    appendIe(&ies2Probe, 3u, &ds6, 1u);
    appendIe(&ies2Probe, 48u, rsnTrans, sizeof(rsnTrans));
    auto prb2 = build80211Mgmt(true, bssid2, 0x0411u, ies2Probe);
    T_REQ(tb376fc_wifi_parse_80211_mgmt_bss(prb2.data(), prb2.size(), 2437u, -55, &scan) == TB376FC_WIFI_OK);
    T_REQ(scan.count == 2u && !scan.aps[1].hidden_ssid && scan.aps[1].rssi_dbm == -55 &&
          scan.aps[1].security == TB376FC_WIFI_SEC_WPA2_WPA3 &&
          std::strcmp(scan.aps[1].ssid_utf8, "Lab-Transition") == 0);

    /* Sort & format check */
    tb376fc_wifi_scan_table_sort(&scan);
    char text[2048] = {};
    const size_t tlen = tb376fc_wifi_scan_table_format(&scan, text, sizeof(text));
    T_REQ(tlen > 80u && std::strstr(text, "[tb376fc-wifi-scan] #0") != nullptr);
    T_REQ(std::strstr(text, kUtf8Ssid) != nullptr && std::strstr(text, "WPA3-SAE+PMF-REQ") != nullptr);
}

static void testStageW3CryptoAndAssoc() {
    /* 1. IEEE 802.11i-2004 Annex H.4.2 PBKDF2-SHA1 Test Vector:
     * Passphrase: "password", SSID: "IEEE"
     * Expected PMK: f42c6fc52df0ebef9ebb4b90b38a5f902e83fe1b135a70e23aed762e9710a12e */
    static const uint8_t kExpPmk[32] = {
        0xf4u,0x2cu,0x6fu,0xc5u,0x2du,0xf0u,0xebu,0xefu,0x9eu,0xbbu,0x4bu,0x90u,0xb3u,0x8au,0x5fu,0x90u,
        0x2eu,0x83u,0xfeu,0x1bu,0x13u,0x5au,0x70u,0xe2u,0x3au,0xedu,0x76u,0x2eu,0x97u,0x10u,0xa1u,0x2eu
    };
    uint8_t pmk[32] = {};
    T_REQ(tb376fc_wifi_wpa2_derive_pmk(
              "password", 8u, reinterpret_cast<const uint8_t *>("IEEE"), 4u, pmk) == TB376FC_WIFI_OK);
    T_REQ(std::memcmp(pmk, kExpPmk, 32u) == 0);

    uint8_t kck[16] = {}, kek[16] = {}, tk[16] = {};
    const uint8_t aa[6] = {0xa0u,0xb1u,0xc2u,0x01u,0x02u,0x03u};
    const uint8_t spa[6] = {0x02u,0x00u,0x00u,0x37u,0x6fu,0xc1u};
    const uint8_t nonces[32] = {1u,2u,3u,4u};
    T_REQ(tb376fc_wifi_wpa_derive_ptk(pmk, aa, spa, nonces, nonces, false, kck, kek, tk) == TB376FC_WIFI_OK);
    T_REQ(tb376fc_wifi_wpa_derive_ptk(pmk, aa, spa, nonces, nonces, true, kck, kek, tk) == TB376FC_WIFI_OK);

    /* 2. RFC 3394 Section 4.1 128-bit KEK / 128-bit Key Data Test Vector */
    static const uint8_t kRfcKek[16] = {
        0x00u,0x01u,0x02u,0x03u,0x04u,0x05u,0x06u,0x07u,0x08u,0x09u,0x0au,0x0bu,0x0cu,0x0du,0x0eu,0x0fu
    };
    static const uint8_t kRfcWrapped[24] = {
        0x1fu,0xa6u,0x8bu,0x0au,0x81u,0x12u,0xb4u,0x47u,
        0xaeu,0xf3u,0x4bu,0xd8u,0xfbu,0x5au,0x7bu,0x82u,
        0x9du,0x3eu,0x86u,0x23u,0x71u,0xd2u,0xcfu,0xe5u
    };
    static const uint8_t kRfcExpPlain[16] = {
        0x00u,0x11u,0x22u,0x33u,0x44u,0x55u,0x66u,0x77u,0x88u,0x99u,0xaau,0xbbu,0xccu,0xddu,0xeeu,0xffu
    };
    uint8_t unwrapped[32] = {};
    size_t unLen = 0u;
    T_REQ(tb376fc_wifi_aes_key_unwrap(kRfcKek, kRfcWrapped, 24u, unwrapped, &unLen) == TB376FC_WIFI_OK);
    T_REQ(unLen == 16u && std::memcmp(unwrapped, kRfcExpPlain, 16u) == 0);
    uint8_t badWrapped[24];
    std::memcpy(badWrapped, kRfcWrapped, 24u);
    badWrapped[0] ^= 0x01u;
    T_REQ(tb376fc_wifi_aes_key_unwrap(kRfcKek, badWrapped, 24u, unwrapped, &unLen) == TB376FC_WIFI_ERR_AUTH);

    /* 3. NIST SP 800-38B AES-CMAC-128 Example 2 (16-byte message) */
    static const uint8_t kCmacKey[16] = {
        0x2bu,0x7eu,0x15u,0x16u,0x28u,0xaeu,0xd2u,0xa6u,0xabu,0xf7u,0x15u,0x88u,0x09u,0xcfu,0x4fu,0x3cu
    };
    static const uint8_t kCmacMsg[16] = {
        0x6bu,0xc1u,0xbeu,0xe2u,0x2eu,0x40u,0x9fu,0x96u,0xe9u,0x3du,0x7eu,0x11u,0x73u,0x93u,0x17u,0x2au
    };
    static const uint8_t kCmacExp[16] = {
        0x07u,0x0au,0x16u,0xb4u,0x6bu,0x4du,0x41u,0x44u,0xf7u,0x9bu,0xddu,0x9du,0xd0u,0x4au,0x28u,0x7cu
    };
    uint8_t cmacOut[16] = {};
    T_REQ(tb376fc_wifi_aes_cmac_128(kCmacKey, kCmacMsg, 16u, cmacOut) == TB376FC_WIFI_OK);
    T_REQ(std::memcmp(cmacOut, kCmacExp, 16u) == 0);

    /* 4. Two-Party WPA3-SAE (NIST P-256) Commit & Shared Secret Agreement */
    uint8_t staPriv[32] = {}, staMask[32] = {}, apPriv[32] = {}, apMask[32] = {};
    staPriv[31] = 0x13u; staMask[31] = 0x27u;
    apPriv[31] = 0x3bu;  apMask[31] = 0x4fu;
    uint8_t staScalar[32], staElem[64], staPwe[64];
    uint8_t apScalar[32], apElem[64], apPwe[64];
    T_REQ(tb376fc_wifi_sae_p256_derive_commit(
              "Hotspot2026!", 12u, spa, aa, staPriv, staMask, staScalar, staElem, staPwe) == TB376FC_WIFI_OK);
    T_REQ(tb376fc_wifi_sae_p256_derive_commit(
              "Hotspot2026!", 12u, aa, spa, apPriv, apMask, apScalar, apElem, apPwe) == TB376FC_WIFI_OK);
    T_REQ(std::memcmp(staPwe, apPwe, 64u) == 0);

    uint8_t staKck[32], staPmk[32], staConf[32];
    uint8_t apKck[32], apPmk[32], apConf[32];
    T_REQ(tb376fc_wifi_sae_p256_process_peer_commit(
              staPriv, staScalar, staElem, staPwe, apScalar, apElem, staKck, staPmk, staConf) == TB376FC_WIFI_OK);
    T_REQ(tb376fc_wifi_sae_p256_process_peer_commit(
              apPriv, apScalar, apElem, apPwe, staScalar, staElem, apKck, apPmk, apConf) == TB376FC_WIFI_OK);
    T_REQ(std::memcmp(staKck, apKck, 32u) == 0 && std::memcmp(staPmk, apPmk, 32u) == 0);
    /* Reflection attack must fail */
    T_REQ(tb376fc_wifi_sae_p256_process_peer_commit(
              staPriv, staScalar, staElem, staPwe, staScalar, staElem, staKck, staPmk, staConf) == TB376FC_WIFI_ERR_AUTH);

    /* 5. Stage W3 WMI builders */
    uint8_t wbuf[256] = {};
    T_REQ(tb376fc_wifi_wmi_build_vdev_start_cmd(
              2u, 0u, 5745u, reinterpret_cast<const uint8_t *>("Test5G"), 6u, wbuf, sizeof(wbuf)) > 64u);
    T_REQ(tb376fc_wifi_wmi_build_peer_create_cmd(2u, 0u, aa, wbuf, sizeof(wbuf)) == 40u);
    T_REQ(tb376fc_wifi_wmi_build_install_key_cmd(2u, 0u, aa, 0u, 1u, 4u, tk, 16u, wbuf, sizeof(wbuf)) > 64u);
}

static void testWpssSparseHoleExclusion() {
    const char *fwDir = std::getenv("TB376FC_WIFI_FW_DIR");
    if (!fwDir || fwDir[0] == '\0') return;
    std::ifstream ifs(std::string(fwDir) + "/wpss.mdt", std::ios::binary);
    if (!ifs.good()) return;
    std::vector<uint8_t> mdt((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    T_REQ(mdt.size() >= 52u && mdt[0] == 0x7fu && mdt[4] == 1u); /* QDSP6 ELF32 */
    const uint32_t phoff = tb376fc_wifi_priv::rdLe32(mdt.data() + 28u);
    const uint16_t phent = tb376fc_wifi_priv::rdLe16(mdt.data() + 42u);
    const uint16_t phnum = tb376fc_wifi_priv::rdLe16(mdt.data() + 44u);
    T_REQ(phent == 32u && phnum == 13u && phoff + static_cast<size_t>(phnum) * 32u <= mdt.size());

    uint64_t minPa = ~uint64_t{0};
    uint32_t loadCnt = 0u;
    for (uint16_t i = 0u; i < phnum; ++i) {
        const uint8_t *ph = mdt.data() + phoff + static_cast<size_t>(i) * 32u;
        const uint32_t ptype  = tb376fc_wifi_priv::rdLe32(ph + 0u);
        const uint64_t ppaddr = tb376fc_wifi_priv::rdLe32(ph + 12u);
        const uint64_t pmemsz = tb376fc_wifi_priv::rdLe32(ph + 20u);
        const uint32_t pflags = tb376fc_wifi_priv::rdLe32(ph + 24u);
        if (ptype == 1u && (pflags & 0x07000000u) != 0x02000000u && pmemsz > 0ull) {
            if (ppaddr < minPa) minPa = ppaddr;
            ++loadCnt;
        }
    }
    T_REQ(minPa == TB376FC_WIFI_WPSS_CARVEOUT_PA && loadCnt >= 8u);

    /* Assert per-segment 4K windows NEVER overlap the two non-HLOS sparse holes in wpss.mdt! */
    const uint64_t kHole1Start = 0x970a0000ull, kHole1End = 0x97100000ull;
    const uint64_t kHole2Start = 0x98226000ull, kHole2End = 0x98800000ull;
    for (uint16_t i = 0u; i < phnum; ++i) {
        const uint8_t *ph = mdt.data() + phoff + static_cast<size_t>(i) * 32u;
        const uint32_t ptype  = tb376fc_wifi_priv::rdLe32(ph + 0u);
        const uint64_t ppaddr = tb376fc_wifi_priv::rdLe32(ph + 12u);
        const uint64_t pmemsz = tb376fc_wifi_priv::rdLe32(ph + 20u);
        const uint32_t pflags = tb376fc_wifi_priv::rdLe32(ph + 24u);
        if (ptype == 1u && (pflags & 0x07000000u) != 0x02000000u && pmemsz > 0ull) {
            const uint64_t winPa = ppaddr & ~0xfffull;
            const uint64_t winEnd = (ppaddr + pmemsz + 0xfffull) & ~0xfffull;
            T_REQ(winEnd <= kHole1Start || winPa >= kHole1End);
            T_REQ(winEnd <= kHole2Start || winPa >= kHole2End);
        }
    }
}

static void testWmiTlvWrapBounds() {
    Tb376fcWifiWmiCtx wmi = {};
    Tb376fcWifiScanTable scan;
    tb376fc_wifi_scan_table_init(&scan);

    const uint16_t wrapLens[3] = {0xfffdu, 0xfffeu, 0xffffu};

    /* 1. WMI_MGMT_RX_EVENTID with wrapped MGMT_RX_HDR TLV length (0xfffd..0xffff) */
    for (uint16_t badLen : wrapLens) {
        const uint32_t beforeDrops = scan.malformed_dropped;
        std::vector<uint8_t> pkt(16u, 0u);
        pkt[0] = 1u;
        tb376fc_wifi_priv::wrLe16(pkt.data() + 2u, 8u);
        tb376fc_wifi_priv::wrLe32(pkt.data() + 8u, TB376FC_WIFI_WMI_MGMT_RX_EVENTID);
        tb376fc_wifi_priv::wrLe32(
            pkt.data() + 12u,
            TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_MGMT_RX_HDR, badLen));
        T_REQ(tb376fc_wifi_wmi_handle_rx_pkt(&wmi, &scan, pkt.data(), pkt.size()) == TB376FC_WIFI_ERR_FORMAT);
        T_REQ(scan.malformed_dropped == beforeDrops + 1u);
        T_REQ(scan.count == 0u);
    }

    /* 2. WMI_MGMT_RX_EVENTID with valid MGMT_RX_HDR followed by wrapped ARRAY_BYTE length */
    for (uint16_t badLen : wrapLens) {
        const uint32_t beforeDrops = scan.malformed_dropped;
        const size_t hdrBodyLen = 0x20u;
        std::vector<uint8_t> pkt(12u + 4u + hdrBodyLen + 4u, 0u);
        pkt[0] = 1u;
        tb376fc_wifi_priv::wrLe16(pkt.data() + 2u, static_cast<uint16_t>(pkt.size() - 8u));
        tb376fc_wifi_priv::wrLe32(pkt.data() + 8u, TB376FC_WIFI_WMI_MGMT_RX_EVENTID);
        tb376fc_wifi_priv::wrLe32(
            pkt.data() + 12u,
            TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_MGMT_RX_HDR, hdrBodyLen));
        tb376fc_wifi_priv::wrLe32(pkt.data() + 12u + 0x04u, 6u);    /* channel 6 */
        tb376fc_wifi_priv::wrLe32(pkt.data() + 12u + 0x08u, 35u);   /* SNR */
        tb376fc_wifi_priv::wrLe32(pkt.data() + 12u + 0x14u, badLen);/* buf_len */
        tb376fc_wifi_priv::wrLe32(
            pkt.data() + 12u + 4u + hdrBodyLen,
            TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_BYTE, badLen));
        T_REQ(tb376fc_wifi_wmi_handle_rx_pkt(&wmi, &scan, pkt.data(), pkt.size()) == TB376FC_WIFI_ERR_FORMAT);
        T_REQ(scan.malformed_dropped == beforeDrops + 1u);
        T_REQ(scan.count == 0u);
    }

    /* 3. WMI_SERVICE_READY_EVENTID with wrapped outer and inner host_mem_req TLV lengths */
    for (uint16_t badLen : wrapLens) {
        Tb376fcWifiWmiCtx wmiOuter = {};
        std::vector<uint8_t> outerPkt(16u, 0u);
        outerPkt[0] = 1u;
        tb376fc_wifi_priv::wrLe16(outerPkt.data() + 2u, 8u);
        tb376fc_wifi_priv::wrLe32(outerPkt.data() + 8u, TB376FC_WIFI_WMI_SERVICE_READY_EVENTID);
        tb376fc_wifi_priv::wrLe32(
            outerPkt.data() + 12u,
            TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT, badLen));
        T_REQ(tb376fc_wifi_wmi_handle_rx_pkt(&wmiOuter, &scan, outerPkt.data(), outerPkt.size()) == TB376FC_WIFI_OK);
        T_REQ(wmiOuter.num_mem_reqs == 0u);

        Tb376fcWifiWmiCtx wmiInner = {};
        std::vector<uint8_t> innerPkt(12u + 4u + 20u, 0u);
        innerPkt[0] = 1u;
        tb376fc_wifi_priv::wrLe16(innerPkt.data() + 2u, static_cast<uint16_t>(innerPkt.size() - 8u));
        tb376fc_wifi_priv::wrLe32(innerPkt.data() + 8u, TB376FC_WIFI_WMI_SERVICE_READY_EVENTID);
        tb376fc_wifi_priv::wrLe32(
            innerPkt.data() + 12u,
            TB376FC_WIFI_WMI_TLV_HDR(TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT, 20u));
        tb376fc_wifi_priv::wrLe32(
            innerPkt.data() + 16u,
            TB376FC_WIFI_WMI_TLV_HDR(0x0022u, badLen));
        T_REQ(tb376fc_wifi_wmi_handle_rx_pkt(&wmiInner, &scan, innerPkt.data(), innerPkt.size()) == TB376FC_WIFI_OK);
        T_REQ(wmiInner.num_mem_reqs == 0u);
    }
}

}  // namespace

int main() {
    testStageW1QmiAndLiveFw();
    testStageW2WmiAnd80211Scan();
    testStageW3CryptoAndAssoc();
    testWpssSparseHoleExclusion();
    testWmiTlvWrapBounds();
    std::printf("PASS [test_wifi_core]: Stage W1 QMI/PAS + Stage W2 CE/HTC/WMI/802.11 Scan + Stage W3 WPA2/WPA3-SAE + PAS hole exclusion + WMI TLV wrap bounds verified\n");
    return 0;
}
