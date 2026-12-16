/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Tier-2B — WCN7750 Wi-Fi STA PS + QMI 0x0050 + Guarded SMP2P
 * Host ASan + UBSan Verification Suite (-std=c++17 -Wall -Wextra -Werror)
 *
 * Covers:
 *   1. Boot-arg resolution (=0 kill-switch, =1 WMI+backoff, =2 +QMI/SMP2P, a1-tier interaction)
 *   2. Sleep/wake predicate (panel_powered x s2idle_state 0..4, WAKING=4 immediate wake)
 *   3. WMI 0x00009001 (STA_POWERSAVE_MODE) & 0x00009002 (STA_POWERSAVE_PARAM) exact wire encoding
 *      + byte-for-byte parity with tb376fc_wcn_wmi_sta_ps_mode()
 *   4. QMI WLFW 0x0050 (POWER_SAVE_REQ) exact 14B wire encoding
 *      + byte-for-byte parity with tb376fc_wifi_wlfw_encode_s32_opt10()
 *      + QMI RESP 0x0050 handling preserving WLFW MISSION_MODE
 *   5. SMP2P sequence wrapping (skipping 0) & command word encoding (WAKE=4, REL=5)
 *   6. Mandatory ensureSocAwake() guard enforcement around EVERY 0x41e00000 BAR touch:
 *      - fast-path awake touch
 *      - strict SMP2P_WAKE -> BAR touch ordering when asleep
 *      - QMI 0x004f fallback when SMP2P wake ACK times out
 *      - HARD BLOCK (0 BAR touches) when wake fails or WPSS fatal
 *      - bounds & 4B alignment rejection
 *   7. Full S2Idle enter/exit state machine across modes =0, =1, and =2:
 *      - =0 exact behavior (0 WMI/QMI/SMP2P, 1/4/25ms poll)
 *      - =1 grace timer (2000 ms), WMI 0x9002+0x9001, 50/200ms poll backoff, instant wake PS=0
 *      - =2 adds QMI 0x0050 + guarded SMP2P CMD_REL, background packet wake+re-sleep,
 *        SMP2P release timeout recovery & 3-strike fallback, unassoc IMPS, pending cmd wake,
 *        disconnect during sleep
 */
#include "Tb376fcWifiPs.h"
#include "Tb376fcWifiApple80211.h"
#include "Tb376fcWcn7750.h"
#include "Tb376fcWcn7750Datapath.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

struct MockWifiHw {
    bool allow_smp2p_wake = true;
    bool allow_smp2p_rel = true;
    bool allow_qmi_wake_fb = false;
    bool allow_wmi_mode_enter = true;
    bool allow_wmi_mode_exit = true;
    int32_t qmi_ps_rc = TB376FC_WIFI_PS_QMI_RC_OK;
    bool hw_soc_awake = true;

    uint32_t bar_reg_val = 0x12345678u;
    uint32_t bar_rd_count = 0u;
    uint32_t bar_wr_count = 0u;
    uint32_t bus_fault_count = 0u; /* Incremented if BAR touched while !hw_soc_awake! */

    std::vector<std::string> events;
    std::vector<std::pair<uint32_t, uint32_t>> wmi_params;
    std::vector<uint32_t> wmi_modes;
    std::vector<uint32_t> wmi_idle_ps;
    std::vector<int32_t> qmi_ps_modes;
    std::vector<uint32_t> smp2p_words;
};

static bool mockSendWmiParam(void *ctx, uint32_t vdev_id, uint32_t param_id, uint32_t param_val) {
    auto *hw = static_cast<MockWifiHw *>(ctx);
    assert(vdev_id == 0u);
    if (!hw->hw_soc_awake) hw->bus_fault_count++;
    hw->wmi_params.push_back({ param_id, param_val });
    hw->events.push_back("WMI_PARAM:" + std::to_string(param_id) + "=" + std::to_string(param_val));
    return true;
}

static bool mockSendWmiMode(void *ctx, uint32_t vdev_id, uint32_t ps_mode) {
    auto *hw = static_cast<MockWifiHw *>(ctx);
    assert(vdev_id == 0u);
    if (!hw->hw_soc_awake) hw->bus_fault_count++;
    hw->wmi_modes.push_back(ps_mode);
    hw->events.push_back("WMI_MODE:" + std::to_string(ps_mode));
    if (ps_mode != 0u) return hw->allow_wmi_mode_enter;
    return hw->allow_wmi_mode_exit;
}

static bool mockSendWmiIdlePs(void *ctx, uint32_t enable) {
    auto *hw = static_cast<MockWifiHw *>(ctx);
    if (!hw->hw_soc_awake) hw->bus_fault_count++;
    hw->wmi_idle_ps.push_back(enable);
    hw->events.push_back("WMI_IDLE_PS:" + std::to_string(enable));
    return true;
}

static int32_t mockSendQmiPs(void *ctx, int32_t ps_mode) {
    auto *hw = static_cast<MockWifiHw *>(ctx);
    hw->qmi_ps_modes.push_back(ps_mode);
    hw->events.push_back("QMI_0050:" + std::to_string(ps_mode));
    return hw->qmi_ps_rc;
}

static bool mockSmp2pWake(void *ctx, uint16_t seq) {
    auto *hw = static_cast<MockWifiHw *>(ctx);
    hw->smp2p_words.push_back(tb376fc_wifi_ps_encode_smp2p_word(seq, TB376FC_WIFI_PS_SMP2P_CMD_WAKE));
    hw->events.push_back("SMP2P_WAKE:" + std::to_string(seq));
    if (hw->allow_smp2p_wake) {
        hw->hw_soc_awake = true;
        return true;
    }
    return false;
}

static bool mockSmp2pRelease(void *ctx, uint16_t seq) {
    auto *hw = static_cast<MockWifiHw *>(ctx);
    hw->smp2p_words.push_back(tb376fc_wifi_ps_encode_smp2p_word(seq, TB376FC_WIFI_PS_SMP2P_CMD_REL));
    hw->events.push_back("SMP2P_REL:" + std::to_string(seq));
    if (hw->allow_smp2p_rel) {
        hw->hw_soc_awake = false;
        return true;
    }
    return false;
}

static bool mockQmiWakeFb(void *ctx) {
    auto *hw = static_cast<MockWifiHw *>(ctx);
    hw->events.push_back("QMI_004F_WAKE");
    if (hw->allow_qmi_wake_fb) {
        hw->hw_soc_awake = true;
        return true;
    }
    return false;
}

static uint32_t mockBarRd32(void *ctx, uint32_t off) {
    auto *hw = static_cast<MockWifiHw *>(ctx);
    if (!hw->hw_soc_awake) hw->bus_fault_count++;
    hw->bar_rd_count++;
    hw->events.push_back("BAR_RD:" + std::to_string(off));
    return hw->bar_reg_val ^ off;
}

static void mockBarWr32(void *ctx, uint32_t off, uint32_t val) {
    auto *hw = static_cast<MockWifiHw *>(ctx);
    if (!hw->hw_soc_awake) hw->bus_fault_count++;
    hw->bar_wr_count++;
    hw->bar_reg_val = val;
    hw->events.push_back("BAR_WR:" + std::to_string(off));
}

static Tb376fcWifiPsOps makeMockOps(MockWifiHw *hw) {
    Tb376fcWifiPsOps ops;
    std::memset(&ops, 0, sizeof(ops));
    ops.ctx = hw;
    ops.send_wmi_ps_param = mockSendWmiParam;
    ops.send_wmi_ps_mode = mockSendWmiMode;
    ops.send_wmi_idle_ps = mockSendWmiIdlePs;
    ops.send_qmi_power_save = mockSendQmiPs;
    ops.smp2p_soc_wake = mockSmp2pWake;
    ops.smp2p_soc_release = mockSmp2pRelease;
    ops.qmi_soc_wake_fallback = mockQmiWakeFb;
    ops.bar_raw_rd32 = mockBarRd32;
    ops.bar_raw_wr32 = mockBarWr32;
    return ops;
}

static void testBootArgParsing() {
    assert(tb376fc_wifi_ps_parse_bootargs(nullptr) == TB376FC_WIFI_PS_MODE_OFF);
    assert(tb376fc_wifi_ps_parse_bootargs("") == TB376FC_WIFI_PS_MODE_OFF);
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi=2 tb376fc-wifi-settings=1") == TB376FC_WIFI_PS_MODE_OFF);
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-a1-tier=1") == TB376FC_WIFI_PS_MODE_OFF);
    /* a1-tier>=2 defaults safely to mode 1 (WMI + backoff, zero NOC risk) */
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-a1-tier=2") == TB376FC_WIFI_PS_MODE_WMI_ONLY);
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-a1-tier=31") == TB376FC_WIFI_PS_MODE_WMI_ONLY);
    /* Explicit kill-switch tb376fc-wifi-ps=0 ALWAYS wins over a1-tier>=2 */
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-a1-tier=2 tb376fc-wifi-ps=0") == TB376FC_WIFI_PS_MODE_OFF);
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi-ps=0 tb376fc-a1-tier=4") == TB376FC_WIFI_PS_MODE_OFF);
    /* Explicit =1, =2, =3 (plus clamp >3 -> 3) */
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi-ps=1") == TB376FC_WIFI_PS_MODE_WMI_ONLY);
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi-ps=2") == TB376FC_WIFI_PS_MODE_FULL);
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi-ps=3") == TB376FC_WIFI_PS_MODE_CONN_WMI);
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi-ps=9") == TB376FC_WIFI_PS_MODE_CONN_WMI);
    /* Repeated arg: last valid wins */
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi-ps=2 tb376fc-wifi-ps=0") == TB376FC_WIFI_PS_MODE_OFF);
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi-ps=0 tb376fc-wifi-ps=2") == TB376FC_WIFI_PS_MODE_FULL);
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi-ps=2 tb376fc-wifi-ps=3") == TB376FC_WIFI_PS_MODE_CONN_WMI);
    /* Prefix collision & invalid digits rejected */
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi-ps-extra=2 tb376fc-wifi-ps=abc") == TB376FC_WIFI_PS_MODE_OFF);
    /* Boot-arg tb376fc-wifi-coex=0|1|2|3 (default 2 = BLE_NSS; explicit 0 = opt-out kill-switch) */
    assert(TB376FC_WIFI_COEX_MODE_DEFAULT == TB376FC_WIFI_COEX_MODE_BLE_NSS);
    assert(tb376fc_wifi_coex_parse_bootargs(nullptr) == TB376FC_WIFI_COEX_MODE_BLE_NSS);
    assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi=2") == TB376FC_WIFI_COEX_MODE_BLE_NSS);
    assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=0") == TB376FC_WIFI_COEX_MODE_STOCK_ONLY);
    assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=1") == TB376FC_WIFI_COEX_MODE_NSS_1X1);
    assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=2") == TB376FC_WIFI_COEX_MODE_BLE_NSS);
    assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=3") == TB376FC_WIFI_COEX_MODE_DUTY_BLE_NSS);
    assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=4") == TB376FC_WIFI_COEX_MODE_DEFAULT);
    assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=abc") == TB376FC_WIFI_COEX_MODE_DEFAULT);
    assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=1 tb376fc-wifi-coex=0") == TB376FC_WIFI_COEX_MODE_STOCK_ONLY);
    assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=1 tb376fc-wifi-coex=2") == TB376FC_WIFI_COEX_MODE_BLE_NSS);
    /* Boot-arg tb376fc-wifi-band=0|2|5 & tb376fc-wifi-txstress=<0|N> */
    assert(tb376fc_wifi_band_parse_bootargs(nullptr) == TB376FC_WIFI_BAND_PREF_AUTO_5G);
    assert(tb376fc_wifi_band_parse_bootargs("tb376fc-wifi-band=2") == TB376FC_WIFI_BAND_PREF_2GHZ);
    assert(tb376fc_wifi_band_parse_bootargs("tb376fc-wifi-band=5") == TB376FC_WIFI_BAND_PREF_5GHZ);
    assert(tb376fc_wifi_band_parse_bootargs("tb376fc-wifi-band=3") == TB376FC_WIFI_BAND_PREF_AUTO_5G);
    assert(tb376fc_wifi_txstress_parse_bootargs(nullptr) == 0u);
    assert(tb376fc_wifi_txstress_parse_bootargs("tb376fc-wifi-txstress=0") == 0u);
    assert(tb376fc_wifi_txstress_parse_bootargs("tb376fc-wifi-txstress=6000") == 6000u);
    assert(tb376fc_wifi_txstress_parse_bootargs("tb376fc-wifi-txstress=999999") == TB376FC_WIFI_TXSTRESS_MAX_PKTS);
}

static void testIsAsleepPredicate() {
    assert(!tb376fc_wifi_ps_is_asleep(1u, TB376FC_WIFI_PS_S2IDLE_ACTIVE));
    assert(!tb376fc_wifi_ps_is_asleep(1u, TB376FC_WIFI_PS_S2IDLE_DIMMED));
    assert(tb376fc_wifi_ps_is_asleep(0u, TB376FC_WIFI_PS_S2IDLE_ACTIVE));
    assert(tb376fc_wifi_ps_is_asleep(0u, TB376FC_WIFI_PS_S2IDLE_BLANKED));
    assert(tb376fc_wifi_ps_is_asleep(0u, TB376FC_WIFI_PS_S2IDLE_QUIESCED));
    assert(tb376fc_wifi_ps_is_asleep(1u, TB376FC_WIFI_PS_S2IDLE_QUIESCED));
    /* CRITICAL: S2Idle WAKING (4) MUST immediately be treated as awake even before panel_powered flips */
    assert(!tb376fc_wifi_ps_is_asleep(0u, TB376FC_WIFI_PS_S2IDLE_WAKING));
    assert(!tb376fc_wifi_ps_is_asleep(1u, TB376FC_WIFI_PS_S2IDLE_WAKING));
}

static void testWmiAndQmiWireEncoders() {
    /* 1) WMI 0x00009001 (STA_POWERSAVE_MODE): verify exact bytes & byte-for-byte parity */
    uint8_t otgMode[32], wmiMode[32];
    for (uint32_t m = 0u; m <= 2u; ++m) {
        const size_t l14 = tb376fc_wifi_ps_build_wmi_mode(2u, 0u, m, otgMode, sizeof(otgMode));
        assert(l14 == 24u);
        assert(otgMode[0] == 2u);
        assert(otgMode[1] == TB376FC_WIFI_PS_HTC_FLAG_NEED_CRED_UPD);
        assert(tb376fc_wifi_ps_rd_le16(otgMode + 2u) == 16u);
        assert(tb376fc_wifi_ps_rd_le32(otgMode + 8u) == 0x00009001u);
        assert(tb376fc_wifi_ps_rd_le32(otgMode + 12u) == 0x006c0008u);
        assert(tb376fc_wifi_ps_rd_le32(otgMode + 16u) == 0u);
        assert(tb376fc_wifi_ps_rd_le32(otgMode + 20u) == (m != 0u ? 1u : 0u));
        if (m <= 1u) {
            const size_t l11 = tb376fc_wcn_wmi_sta_ps_mode(2u, 0u, m, wmiMode, sizeof(wmiMode));
            assert(l11 == l14);
            assert(std::memcmp(otgMode, wmiMode, l14) == 0);
        }
    }
    assert(tb376fc_wifi_ps_build_wmi_mode(2u, 0u, 1u, otgMode, 23u) == 0u);
    assert(tb376fc_wifi_ps_build_wmi_mode(2u, 0u, 1u, nullptr, 32u) == 0u);

    /* 2) WMI 0x00009002 (STA_POWERSAVE_PARAM): verify exact qca_cld3_wcn7750.ko @ 0x1361b0 layout */
    uint8_t otgParam[32];
    const size_t lp = tb376fc_wifi_ps_build_wmi_param(
        2u, 0u, TB376FC_WIFI_PS_PARAM_INACTIVITY_TIME, 100u, otgParam, sizeof(otgParam));
    assert(lp == 28u);
    assert(otgParam[0] == 2u);
    assert(otgParam[1] == TB376FC_WIFI_PS_HTC_FLAG_NEED_CRED_UPD);
    assert(tb376fc_wifi_ps_rd_le16(otgParam + 2u) == 20u);
    assert(tb376fc_wifi_ps_rd_le32(otgParam + 8u) == 0x00009002u);
    assert(tb376fc_wifi_ps_rd_le32(otgParam + 12u) == 0x006d000cu);
    assert(tb376fc_wifi_ps_rd_le32(otgParam + 16u) == 0u);   /* vdev_id */
    assert(tb376fc_wifi_ps_rd_le32(otgParam + 20u) == 3u);   /* INACTIVITY_TIME */
    assert(tb376fc_wifi_ps_rd_le32(otgParam + 24u) == 100u); /* 100 ms */
    assert(tb376fc_wifi_ps_build_wmi_param(2u, 0u, 6u, 1u, otgParam, 27u) == 0u);

    /* 3) QMI WLFW 0x0050 (POWER_SAVE_REQ): verify exact icnss2.ko @ 0x11244 layout + parity */
    uint8_t q14[32], q11[32];
    size_t q14Len = 0u, q11Len = 0u;
    for (int32_t m = 0; m <= 1; ++m) {
        assert(tb376fc_wifi_ps_encode_qmi_power_save(0x0042u, m, q14, sizeof(q14), &q14Len) == 0);
        assert(q14Len == 14u);
        assert(q14[0] == 0x00u); /* QMI_TYPE_REQ */
        assert(tb376fc_wifi_ps_rd_le16(q14 + 1u) == 0x0042u);
        assert(tb376fc_wifi_ps_rd_le16(q14 + 3u) == 0x0050u);
        assert(tb376fc_wifi_ps_rd_le16(q14 + 5u) == 7u);
        assert(q14[7] == 0x10u); /* TLV 0x10 */
        assert(tb376fc_wifi_ps_rd_le16(q14 + 8u) == 4u);
        assert(tb376fc_wifi_ps_rd_le32(q14 + 10u) == static_cast<uint32_t>(m));

        assert(tb376fc_wifi_wlfw_encode_s32_opt10(
                   TB376FC_WIFI_WLFW_POWER_SAVE_REQ, 0x0042u, m, q11, sizeof(q11), &q11Len) ==
               TB376FC_WIFI_OK);
        assert(q11Len == q14Len);
        assert(std::memcmp(q14, q11, q14Len) == 0);
    }
    /* Reject invalid mode values & short buffers */
    assert(tb376fc_wifi_ps_encode_qmi_power_save(1u, 2, q14, sizeof(q14), &q14Len) != 0);
    assert(tb376fc_wifi_ps_encode_qmi_power_save(1u, -1, q14, sizeof(q14), &q14Len) != 0);
    assert(tb376fc_wifi_ps_encode_qmi_power_save(1u, 1, q14, 13u, &q14Len) != 0);

    /* 4) Verify QMI RX handler accepts RESP 0x0050 cleanly without clobbering MISSION_MODE */
    Tb376fcWifiWlfwSession sess;
    tb376fc_wifi_wlfw_init(&sess);
    sess.state = TB376FC_WIFI_WLFW_MISSION_MODE;
    const uint8_t resp50[14] = {
        0x02u, 0x42u, 0x00u, 0x50u, 0x00u, 0x07u, 0x00u,
        0x02u, 0x04u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u
    };
    assert(tb376fc_wifi_wlfw_handle_rx_qmi(&sess, resp50, sizeof(resp50)) == TB376FC_WIFI_OK);
    assert(sess.state == TB376FC_WIFI_WLFW_MISSION_MODE);
    assert(sess.last_resp_msg_id == TB376FC_WIFI_WLFW_POWER_SAVE_REQ);

    /* 5) SMP2P sequence wrap skips 0 */
    assert(tb376fc_wifi_ps_next_smp2p_seq(1u) == 2u);
    assert(tb376fc_wifi_ps_next_smp2p_seq(0xfffeu) == 0xffffu);
    assert(tb376fc_wifi_ps_next_smp2p_seq(0xffffu) == 1u);
    assert(tb376fc_wifi_ps_encode_smp2p_word(0x0002u, TB376FC_WIFI_PS_SMP2P_CMD_REL) == 0x00020005u);
    assert(tb376fc_wifi_ps_encode_smp2p_word(0x0003u, TB376FC_WIFI_PS_SMP2P_CMD_WAKE) == 0x00030004u);

    /* 6) WMI_PEER_FLUSH_TIDS_CMDID (0x00006003) exact 32 B layout (qca_cld3_wcn7750.ko @ 0x1347b8) */
    uint8_t flushPkt[40];
    const uint8_t peerMac[6] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff};
    const size_t fl = tb376fc_wifi_ps_build_wmi_peer_flush_tids(
        2u, 0u, peerMac, TB376FC_WIFI_PS_WMI_PEER_FLUSH_ALL_TIDS, flushPkt, sizeof(flushPkt));
    assert(fl == 32u);
    assert(flushPkt[0] == 2u);
    assert(flushPkt[1] == TB376FC_WIFI_PS_HTC_FLAG_NEED_CRED_UPD);
    assert(tb376fc_wifi_ps_rd_le16(flushPkt + 2u) == 24u);
    assert(tb376fc_wifi_ps_rd_le32(flushPkt + 8u) == 0x00006003u);
    assert(tb376fc_wifi_ps_rd_le32(flushPkt + 12u) == 0x00630010u);
    assert(tb376fc_wifi_ps_rd_le32(flushPkt + 16u) == 0u);
    assert(tb376fc_wifi_ps_rd_le32(flushPkt + 20u) == 0xddccbbaau);
    assert(tb376fc_wifi_ps_rd_le32(flushPkt + 24u) == 0x0000ffeeu);
    assert(tb376fc_wifi_ps_rd_le32(flushPkt + 28u) == 0xfffdffffu);
    assert(tb376fc_wifi_ps_build_wmi_peer_flush_tids(2u, 0u, peerMac, 0xfffdffffu, flushPkt, 31u) == 0u);
    assert(tb376fc_wifi_ps_build_wmi_peer_flush_tids(2u, 0u, nullptr, 0xfffdffffu, flushPkt, sizeof(flushPkt)) == 0u);

    /* 7) WMI_PEER_DELETE_RESP_EVENTID (0x00006007) exact 20 B TLV parser (wpss.b06 @ 0xc0382a78) */
    uint8_t pdelEvt[40];
    std::memset(pdelEvt, 0, sizeof(pdelEvt));
    pdelEvt[0] = 2u;       /* WMI HTC ep */
    pdelEvt[1] = 0x02u;    /* HTC_FLAGS_RECV_TRAILER */
    tb376fc_wifi_ps_wr_le16(pdelEvt + 2u, 32u); /* 4 evt_id + 20 TLV + 8 trailer */
    pdelEvt[4] = 8u;       /* trailer len */
    tb376fc_wifi_ps_wr_le32(pdelEvt + 8u, 0x00006007u);
    tb376fc_wifi_ps_wr_le32(pdelEvt + 12u, 0x01c30010u);
    tb376fc_wifi_ps_wr_le32(pdelEvt + 16u, 0u);          /* vdev_id */
    tb376fc_wifi_ps_wr_le32(pdelEvt + 20u, 0xddccbbaau); /* mac31to0 */
    tb376fc_wifi_ps_wr_le32(pdelEvt + 24u, 0x0000ffeeu); /* mac47to32 */
    tb376fc_wifi_ps_wr_le32(pdelEvt + 28u, 0u);          /* status */
    Tb376fcWifiPsWmiPeerDeleteResp pdelResp{};
    assert(tb376fc_wifi_ps_parse_wmi_peer_delete_resp(pdelEvt, 40u, &pdelResp));
    assert(pdelResp.vdev_id == 0u && pdelResp.status == 0u);
    assert(std::memcmp(pdelResp.peer_mac, peerMac, 6u) == 0);
    /* Reject truncated, bad event ID, bad TLV tag, oversized trailer */
    assert(!tb376fc_wifi_ps_parse_wmi_peer_delete_resp(pdelEvt, 31u, &pdelResp));
    pdelEvt[8] = 0x02u;
    assert(!tb376fc_wifi_ps_parse_wmi_peer_delete_resp(pdelEvt, 40u, &pdelResp));
    pdelEvt[8] = 0x07u;
    pdelEvt[14] = 0xc4u;
    assert(!tb376fc_wifi_ps_parse_wmi_peer_delete_resp(pdelEvt, 40u, &pdelResp));
    pdelEvt[14] = 0xc3u;
    pdelEvt[4] = 20u; /* leaves only 12B < 24B */
    assert(!tb376fc_wifi_ps_parse_wmi_peer_delete_resp(pdelEvt, 40u, &pdelResp));
}

static void testEnsureSocAwakeGuardEnforcement() {
    MockWifiHw hw;
    Tb376fcWifiPsOps ops = makeMockOps(&hw);
    Tb376fcWifiPsState st;
    tb376fc_wifi_ps_init(&st, TB376FC_WIFI_PS_MODE_FULL, 1u);

    /* A) Fast-path when already awake: zero SMP2P traffic, BAR read/write succeed */
    uint32_t val = 0u;
    assert(tb376fc_wifi_ps_bar_read32(&st, &ops, 0x00100010u, &val));
    assert(val == (0x12345678u ^ 0x00100010u));
    assert(tb376fc_wifi_ps_bar_write32(&st, &ops, 0x00100400u, 0xa5a55a5au));
    assert(hw.bar_rd_count == 1u && hw.bar_wr_count == 1u);
    assert(hw.smp2p_words.empty());
    assert(hw.bus_fault_count == 0u);
    assert(st.bar_guard_fast_hits == 2u);

    /* B) Bounds & alignment enforcement */
    assert(!tb376fc_wifi_ps_bar_read32(&st, &ops, 0x00100001u, &val)); /* unaligned */
    assert(val == TB376FC_WIFI_PS_BAR_BAD_READ);
    assert(!tb376fc_wifi_ps_bar_write32(&st, &ops, TB376FC_WIFI_PS_BAR_SIZE, 1u)); /* OOB */
    assert(hw.bar_rd_count == 1u && hw.bar_wr_count == 1u);
    assert(st.bar_guard_blocked == 2u);

    /* C) Asleep (soc_awake=0): BAR touch MUST invoke SMP2P_WAKE strictly BEFORE BAR_RD! */
    st.soc_awake = 0u;
    st.fsm_state = TB376FC_WIFI_PS_STATE_SLEEP_DEEP;
    hw.hw_soc_awake = false;
    hw.events.clear();
    assert(tb376fc_wifi_ps_bar_read32(&st, &ops, 0x00100404u, &val));
    assert(st.soc_awake == 1u);
    assert(hw.hw_soc_awake);
    assert(hw.bus_fault_count == 0u);
    assert(hw.events.size() == 2u);
    assert(hw.events[0] == "SMP2P_WAKE:2");
    assert(hw.events[1] == "BAR_RD:1049604");
    assert(st.bar_guard_wake_hits == 1u);

    /* D) SMP2P wake ACK timeout -> QMI 0x004f fallback wakes SoC BEFORE BAR_WR */
    st.soc_awake = 0u;
    hw.hw_soc_awake = false;
    hw.allow_smp2p_wake = false;
    hw.allow_qmi_wake_fb = true;
    hw.events.clear();
    assert(tb376fc_wifi_ps_bar_write32(&st, &ops, 0x00100408u, 0xdeadbeefu));
    assert(st.soc_awake == 1u);
    assert(hw.bus_fault_count == 0u);
    assert(hw.events.size() == 3u);
    assert(hw.events[0] == "SMP2P_WAKE:3");
    assert(hw.events[1] == "QMI_004F_WAKE");
    assert(hw.events[2] == "BAR_WR:1049608");

    /* E) BOTH SMP2P wake and QMI fallback FAIL -> HARD BLOCK (0 BAR touches, 0 bus faults!) */
    st.soc_awake = 0u;
    hw.hw_soc_awake = false;
    hw.allow_smp2p_wake = false;
    hw.allow_qmi_wake_fb = false;
    const uint32_t rdBefore = hw.bar_rd_count;
    const uint32_t wrBefore = hw.bar_wr_count;
    assert(!tb376fc_wifi_ps_bar_read32(&st, &ops, 0x0010040cu, &val));
    assert(val == TB376FC_WIFI_PS_BAR_BAD_READ);
    assert(!tb376fc_wifi_ps_bar_write32(&st, &ops, 0x0010040cu, 0x11223344u));
    assert(hw.bar_rd_count == rdBefore && hw.bar_wr_count == wrBefore);
    assert(hw.bus_fault_count == 0u);
    assert(st.soc_awake == 0u);

    /* F) WPSS fatal while asleep -> HARD BLOCK with ZERO wake attempts and ZERO BAR touches */
    st.wpss_fatal = 1u;
    hw.allow_smp2p_wake = true;
    hw.events.clear();
    assert(!tb376fc_wifi_ps_bar_read32(&st, &ops, 0x0010040cu, &val));
    assert(hw.events.empty());
    assert(hw.bar_rd_count == rdBefore);
    assert(hw.bus_fault_count == 0u);
}

static void testMode0KillSwitch() {
    MockWifiHw hw;
    Tb376fcWifiPsOps ops = makeMockOps(&hw);
    Tb376fcWifiPsState st;
    tb376fc_wifi_ps_init(&st, TB376FC_WIFI_PS_MODE_OFF, 1u);

    Tb376fcWifiPsInput in{};
    in.now_ms = 10000ull;
    in.panel_powered = 0u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_QUIESCED;
    in.connected = true;
    in.authorized = true;
    in.dhcp_logged = true;
    in.rings_idle = true;

    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 20000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE);
    assert(st.soc_awake == 1u);
    assert(hw.events.empty());
    /* Exact poll intervals: 1 / 4 / 25 ms */
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, true, true, 1u) == 1u);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, true, false, 0u) == 1u);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, true, true, 0u) == 4u);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, false, false, 0u) == 25u);
}

static void testMode1WmiStaPsAndBackoff() {
    MockWifiHw hw;
    Tb376fcWifiPsOps ops = makeMockOps(&hw);
    Tb376fcWifiPsState st;
    tb376fc_wifi_ps_init(&st, TB376FC_WIFI_PS_MODE_WMI_ONLY, 1u);

    Tb376fcWifiPsInput in{};
    in.now_ms = 5000ull;
    in.panel_powered = 0u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_QUIESCED;
    in.connected = true;
    in.authorized = true;
    in.dhcp_logged = true;
    in.rings_idle = true;

    /* Start grace timer at t=5000 */
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, true, true, 0u) == 4u);

    /* At t=6999 (1999ms): still in grace -> no WMI sent yet */
    in.now_ms = 6999ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(hw.events.empty());

    /* At t=7000 (2000ms): enters SLEEP_WMI -> WMI 0x9002 (3 params) + 0x9001 mode=1, ZERO QMI/SMP2P */
    in.now_ms = 7000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI);
    assert(st.soc_awake == 1u);
    assert(st.wmi_ps_active == 1u);
    assert(st.qmi_ps_active == 0u);
    assert(hw.qmi_ps_modes.empty());
    assert(hw.smp2p_words.empty());
    assert(hw.wmi_params.size() == 4u);
    assert(hw.wmi_params[0].first == TB376FC_WIFI_PS_PARAM_RX_WAKE_POLICY && hw.wmi_params[0].second == 0u);
    assert(hw.wmi_params[1].first == TB376FC_WIFI_PS_PARAM_INACTIVITY_TIME && hw.wmi_params[1].second == 100u);
    assert(hw.wmi_params[2].first == TB376FC_WIFI_PS_PARAM_UAPSD && hw.wmi_params[2].second == 0u);
    assert(hw.wmi_params[3].first == TB376FC_WIFI_PS_PARAM_QPOWER_PS_ENABLE && hw.wmi_params[3].second == 1u);
    assert(hw.wmi_modes.size() == 1u && hw.wmi_modes[0] == 1u);
    assert(hw.bus_fault_count == 0u);

    /* Poll backoff verified: 200ms assoc / 200ms unassoc / 1ms active work */
    assert(TB376FC_WIFI_PS_POLL_SLEEP_ASSOC_MS == 200u);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, true, true, 0u) == 200u);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, false, false, 0u) == 200u);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, true, true, 1u) == 1u);

    /* Screen wake via S2Idle WAKING (4): INSTANT wake back to active PS=0 */
    in.now_ms = 9000ull;
    in.panel_powered = 0u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_WAKING;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE);
    assert(st.wmi_ps_active == 0u);
    assert(hw.wmi_modes.size() == 2u && hw.wmi_modes[1] == 0u);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, true, true, 0u) == 4u);

    /* Unassociated sleep -> IMPS IDLE_PS=1, wake -> IDLE_PS=0 */
    hw.events.clear();
    in.connected = false;
    in.authorized = false;
    in.dhcp_logged = false;
    in.panel_powered = 0u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_QUIESCED;
    in.now_ms = 10000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 12000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI);
    assert(st.imps_sleep_active == 1u);
    assert(hw.wmi_idle_ps.size() == 1u && hw.wmi_idle_ps[0] == 1u);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, false, false, 0u) == 200u);

    in.panel_powered = 1u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_ACTIVE;
    in.now_ms = 12100ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE);
    assert(st.imps_sleep_active == 0u);
    assert(hw.wmi_idle_ps.size() == 2u && hw.wmi_idle_ps[1] == 0u);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, false, false, 0u) == 25u);
}

static void testMode2FullQmiAndGuardedSmp2p() {
    MockWifiHw hw;
    Tb376fcWifiPsOps ops = makeMockOps(&hw);
    Tb376fcWifiPsState st;
    tb376fc_wifi_ps_init(&st, TB376FC_WIFI_PS_MODE_FULL, 1u);

    /* Deep-sleep admission predicate: ONLY Mode 2 + unassociated (conn=0) + no fallback/fatal! */
    assert(!tb376fc_wifi_ps_allow_deep_sleep(TB376FC_WIFI_PS_MODE_OFF, false, 0u, 0u));
    assert(!tb376fc_wifi_ps_allow_deep_sleep(TB376FC_WIFI_PS_MODE_WMI_ONLY, false, 0u, 0u));
    assert(!tb376fc_wifi_ps_allow_deep_sleep(TB376FC_WIFI_PS_MODE_FULL, true, 0u, 0u));
    assert(!tb376fc_wifi_ps_allow_deep_sleep(TB376FC_WIFI_PS_MODE_FULL, false, 1u, 0u));
    assert(!tb376fc_wifi_ps_allow_deep_sleep(TB376FC_WIFI_PS_MODE_FULL, false, 0u, 1u));
    assert(tb376fc_wifi_ps_allow_deep_sleep(TB376FC_WIFI_PS_MODE_FULL, false, 0u, 0u));

    /* Part A: Associated STA (conn=1) under Mode 2 MUST stay in safe SLEEP_WMI (ZERO QMI 0x0050 / SMP2P REL) */
    Tb376fcWifiPsInput in{};
    in.now_ms = 1000ull;
    in.panel_powered = 0u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_QUIESCED;
    in.connected = true;
    in.authorized = true;
    in.dhcp_logged = true;
    in.rings_idle = false; /* Non-idle rings MUST prevent sleep entry! */

    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 5000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE);
    assert(hw.events.empty());

    /* Rings go idle -> 2s grace -> enters SLEEP_WMI only (soc_awake=1, ZERO QMI 0x0050 / SMP2P REL!) */
    in.rings_idle = true;
    in.now_ms = 6000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 8000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI);
    assert(st.soc_awake == 1u && hw.hw_soc_awake);
    assert(st.wmi_ps_active == 1u);
    assert(st.qmi_ps_active == 0u);
    assert(st.deep_sleep_count == 0u);
    assert(hw.qmi_ps_modes.empty());
    assert(hw.smp2p_words.empty());
    assert(hw.bus_fault_count == 0u);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, true, true, 0u) == 200u);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, true, true, 1u) == 1u);
    assert(hw.events.size() == 5u);
    assert(hw.events[0] == "WMI_PARAM:0=0");
    assert(hw.events[1] == "WMI_PARAM:3=100");
    assert(hw.events[2] == "WMI_PARAM:4=0");
    assert(hw.events[3] == "WMI_PARAM:6=1");
    assert(hw.events[4] == "WMI_MODE:1");

    /* Prolonged idle while associated MUST NEVER escalate to SLEEP_DEEP */
    hw.events.clear();
    in.now_ms = 12000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 25000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI);
    assert(st.soc_awake == 1u && st.qmi_ps_active == 0u && st.deep_sleep_count == 0u);
    assert(hw.events.empty());

    /* Defensive guard: if SLEEP_DEEP is ever observed while connected=true, immediately wake to SLEEP_WMI */
    st.fsm_state = TB376FC_WIFI_PS_STATE_SLEEP_DEEP;
    st.soc_awake = 0u;
    st.qmi_ps_active = 1u;
    hw.hw_soc_awake = false;
    hw.events.clear();
    in.now_ms = 26000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI);
    assert(st.soc_awake == 1u && hw.hw_soc_awake && st.qmi_ps_active == 0u);
    assert(hw.events.size() == 2u);
    assert(hw.events[0] == "SMP2P_WAKE:2");
    assert(hw.events[1] == "QMI_0050:0");

    /* Screen wake from associated SLEEP_WMI -> WMI_MODE:0 -> ACTIVE */
    hw.events.clear();
    in.panel_powered = 1u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_ACTIVE;
    in.now_ms = 27000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE);
    assert(st.soc_awake == 1u && st.wmi_ps_active == 0u && st.qmi_ps_active == 0u);
    assert(hw.events.size() == 1u && hw.events[0] == "WMI_MODE:0");

    /* Part B: Unassociated (conn=0, IMPS idle) under Mode 2 enters SLEEP_DEEP (IDLE_PS -> QMI 0x0050 -> SMP2P REL) */
    hw.events.clear();
    in.connected = false;
    in.authorized = false;
    in.dhcp_logged = false;
    in.panel_powered = 0u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_QUIESCED;
    in.rings_idle = true;
    in.now_ms = 30000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 32000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_DEEP);
    assert(st.soc_awake == 0u && !hw.hw_soc_awake);
    assert(st.imps_sleep_active == 1u && st.wmi_ps_active == 0u && st.qmi_ps_active == 1u);
    assert(st.deep_sleep_count == 1u);
    assert(hw.bus_fault_count == 0u);
    /* SLEEP-02 standby coalescing: 2000 ms (0.5 Hz) poll when PS=2 (SLEEP_DEEP) latched & dp_work==0 */
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, false, false, 0u) == 2000u);
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, false, false, 1u) == 1u);
    assert(hw.events.size() == 3u);
    assert(hw.events[0] == "WMI_IDLE_PS:1");
    assert(hw.events[1] == "QMI_0050:1");
    assert(hw.events[2] == "SMP2P_REL:3");

    /* Background packet arrives while in unassociated SLEEP_DEEP: wakes SoC + exits QMI PS,
     * stays in SLEEP_WMI (keeping IMPS on), then re-enters SLEEP_DEEP after 2s idle! */
    hw.events.clear();
    in.rings_idle = false;
    in.now_ms = 33000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI);
    assert(st.soc_awake == 1u && st.qmi_ps_active == 0u && st.imps_sleep_active == 1u);
    assert(hw.events.size() == 2u);
    assert(hw.events[0] == "SMP2P_WAKE:4");
    assert(hw.events[1] == "QMI_0050:0");

    /* Rings return idle -> 2s grace -> re-enters SLEEP_DEEP */
    hw.events.clear();
    in.rings_idle = true;
    in.now_ms = 33500ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 35500ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_DEEP);
    assert(st.soc_awake == 0u && st.deep_sleep_count == 2u);
    assert(hw.events.size() == 2u);
    assert(hw.events[0] == "QMI_0050:1");
    assert(hw.events[1] == "SMP2P_REL:5");

    /* Screen wake -> exact reverse order: SMP2P_WAKE -> QMI 0x0050=0 -> WMI_IDLE_PS=0! */
    hw.events.clear();
    in.panel_powered = 1u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_ACTIVE;
    in.now_ms = 36000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE);
    assert(st.soc_awake == 1u && st.qmi_ps_active == 0u && st.imps_sleep_active == 0u);
    assert(hw.bus_fault_count == 0u);
    assert(hw.events.size() == 3u);
    assert(hw.events[0] == "SMP2P_WAKE:6");
    assert(hw.events[1] == "QMI_0050:0");
    assert(hw.events[2] == "WMI_IDLE_PS:0");

    /* Pending scan/assoc command during unassociated SLEEP_DEEP immediately forces full wake to ACTIVE */
    in.panel_powered = 0u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_QUIESCED;
    in.now_ms = 40000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 42000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_DEEP);
    in.pending_cmd = true;
    in.now_ms = 42500ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE);
    assert(st.soc_awake == 1u && st.imps_sleep_active == 0u && st.qmi_ps_active == 0u);
    in.pending_cmd = false;

    /* SMP2P CMD_REL timeout -> safely recovers to awake SLEEP_WMI, 3 strikes latches fallback */
    hw.allow_smp2p_rel = false;
    hw.qmi_ps_rc = TB376FC_WIFI_PS_QMI_RC_ASYNC_SENT; /* Async fire-and-forget accepted */
    in.now_ms = 50000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 52000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI);
    assert(st.soc_awake == 1u && st.qmi_ps_active == 0u);
    assert(st.smp2p_rel_fail_count == 1u && st.smp2p_fallback == 0u);
    /* Retry #2 & #3 -> latches smp2p_fallback=1 */
    in.now_ms = 53000ull; (void)tb376fc_wifi_ps_step(&st, &ops, &in);
    in.now_ms = 55000ull; (void)tb376fc_wifi_ps_step(&st, &ops, &in);
    assert(st.smp2p_rel_fail_count == 2u && st.soc_awake == 1u);
    in.now_ms = 56000ull; (void)tb376fc_wifi_ps_step(&st, &ops, &in);
    in.now_ms = 58000ull; (void)tb376fc_wifi_ps_step(&st, &ops, &in);
    assert(st.smp2p_rel_fail_count == 3u && st.smp2p_fallback == 1u && st.soc_awake == 1u);

    /* Disconnect while in SLEEP_WMI clears wmi_ps_active cleanly */
    tb376fc_wifi_ps_on_disconnect(&st);
    assert(st.wmi_ps_active == 0u);
    assert(hw.bus_fault_count == 0u);

    /* Sleep-time HW scan suppression predicate */
    assert(!tb376fc_wifi_ps_should_suppress_hw_scan(TB376FC_WIFI_PS_MODE_OFF, 0u, TB376FC_WIFI_PS_S2IDLE_QUIESCED));
    assert(!tb376fc_wifi_ps_should_suppress_hw_scan(TB376FC_WIFI_PS_MODE_FULL, 1u, TB376FC_WIFI_PS_S2IDLE_ACTIVE));
    assert(!tb376fc_wifi_ps_should_suppress_hw_scan(TB376FC_WIFI_PS_MODE_FULL, 0u, TB376FC_WIFI_PS_S2IDLE_WAKING));
    assert(tb376fc_wifi_ps_should_suppress_hw_scan(TB376FC_WIFI_PS_MODE_WMI_ONLY, 0u, TB376FC_WIFI_PS_S2IDLE_ACTIVE));
    assert(tb376fc_wifi_ps_should_suppress_hw_scan(TB376FC_WIFI_PS_MODE_FULL, 0u, TB376FC_WIFI_PS_S2IDLE_QUIESCED));
    assert(tb376fc_wifi_ps_should_suppress_hw_scan(TB376FC_WIFI_PS_MODE_FULL, 1u, TB376FC_WIFI_PS_S2IDLE_BLANKED));
}

static void testApple80211Ioc29_47_103() {
    uint32_t unsupLogs = 0u;
    auto logCb = [](void *ctx, const char *line) {
        assert(line != nullptr);
        assert(std::strlen(line) <= 220u);
        if (std::strstr(line, "unsup ") != nullptr) {
            (*static_cast<uint32_t *>(ctx))++;
        }
    };

    Tb376fcWifiA11State st;
    const uint8_t staMac[6] = {0x00u, 0x03u, 0x7fu, 0x12u, 0x34u, 0x56u};
    tb376fc_wifi_a11_init(&st, staMac, logCb, &unsupLogs);

    int32_t val = 0;
    uint32_t act = 0u;

    /* 1) GET IOC_29 (APPLE80211_IOC_DEAUTH, 16 B): clean rc=0, ver=1, reason=0, ea=00:..:00, ZERO unsup log */
    uint8_t deauthBuf[TB376FC_A11_DEAUTH_BYTES];
    std::memset(deauthBuf, 0xa5, sizeof(deauthBuf));
    uint32_t dlen = sizeof(deauthBuf);
    assert(tb376fc_wifi_a11_handle_ioctl(
               &st, 0, TB376FC_A11_IOC_DEAUTH, &val, deauthBuf, &dlen, sizeof(deauthBuf), 1000u, &act) == 0);
    assert(dlen == 16u);
    assert(tb376fc_wifi_ps_rd_le32(deauthBuf + 0u) == 1u);
    assert(tb376fc_wifi_ps_rd_le32(deauthBuf + 4u) == 0u);
    for (size_t i = 8u; i < 16u; ++i) assert(deauthBuf[i] == 0u);
    /* Short buffer rejected cleanly with EINVAL */
    uint32_t shortLen = 8u;
    assert(tb376fc_wifi_a11_handle_ioctl(
               &st, 0, TB376FC_A11_IOC_DEAUTH, &val, deauthBuf, &shortLen, 8u, 1000u, &act) == TB376FC_A11_ERR_EINVAL);

    /* 2) SET & GET IOC_47 (APPLE80211_IOC_BACKGROUND_SCAN, 8240 B): honestly EOPNOTSUPP (102), ZERO unsup log! */
    std::vector<uint8_t> bgBuf(TB376FC_A11_BGSCAN_REQ_BYTES, 0u);
    uint32_t bgLen = TB376FC_A11_BGSCAN_REQ_BYTES;
    assert(tb376fc_wifi_a11_handle_ioctl(
               &st, 1, TB376FC_A11_IOC_BACKGROUND_SCAN, &val, bgBuf.data(), &bgLen, bgLen, 1000u, &act) ==
           TB376FC_A11_ERR_EOPNOTSUPP);
    assert(tb376fc_wifi_a11_handle_ioctl(
               &st, 0, TB376FC_A11_IOC_BACKGROUND_SCAN, &val, bgBuf.data(), &bgLen, bgLen, 1000u, &act) ==
           TB376FC_A11_ERR_EOPNOTSUPP);

    /* 2b) SET IOC_450 (wifip2pd 56 B): honestly EOPNOTSUPP (102), ZERO unsup log! */
    uint8_t p2p450Buf[56];
    std::memset(p2p450Buf, 0, sizeof(p2p450Buf));
    uint32_t p2p450Len = sizeof(p2p450Buf);
    assert(tb376fc_wifi_a11_handle_ioctl(
               &st, 1, TB376FC_A11_IOC_P2P_DISCOVERY_450, &val, p2p450Buf, &p2p450Len, p2p450Len, 1050u, &act) ==
           TB376FC_A11_ERR_EOPNOTSUPP);

    /* 3) GET IOC_103 (APPLE80211_IOC_CURRENT_NETWORK, 2280 B): EIO(5) when unassociated, full 2280 B when associated */
    std::vector<uint8_t> curBuf(TB376FC_A11_SCAN_RESULT_BYTES, 0xccu);
    uint32_t curLen = TB376FC_A11_SCAN_RESULT_BYTES;
    assert(tb376fc_wifi_a11_handle_ioctl(
               &st, 0, TB376FC_A11_IOC_CURRENT_NETWORK, &val, curBuf.data(), &curLen, curLen, 1000u, &act) ==
           TB376FC_A11_ERR_EIO);

    Tb376fcWifiA11Ap ap{};
    const uint8_t apBssid[6] = {0x00u, 0x0cu, 0x43u, 0x26u, 0x60u, 0x68u};
    std::memcpy(ap.bssid, apBssid, 6u);
    std::memcpy(ap.ssid, "RFC 1149 Node 01", 16u);
    ap.ssid_len = 16u;
    ap.channel = 36u;
    ap.band_5ghz = 1u;
    ap.security = 3u;
    ap.rssi_dbm = -41;
    ap.beacon_int_tu = 100u;
    ap.capab_info = 0x0431u;
    tb376fc_wifi_a11_complete_assoc(
        &st, TB376FC_A11_ASSOC_RES_SUCCESS, 0u, &ap,
        TB376FC_A11_AUTH_LOWER_OPEN, TB376FC_A11_AUTH_UPPER_WPA2_PSK, 144u);

    /* Pre-fill stale UUID bytes to verify GET IOC_103 clears the UUID slot */
    std::memset(curBuf.data() + TB376FC_A11_SCAN_RES_UUID_OFFSET, 0xee, 64u);
    curLen = TB376FC_A11_SCAN_RESULT_BYTES;
    assert(tb376fc_wifi_a11_handle_ioctl(
               &st, 0, TB376FC_A11_IOC_CURRENT_NETWORK, &val, curBuf.data(), &curLen, curLen, 2000u, &act) == 0);
    assert(curLen == TB376FC_A11_SCAN_RESULT_BYTES);
    assert(tb376fc_wifi_ps_rd_le32(curBuf.data() + 0u) == 1u);
    assert(tb376fc_wifi_ps_rd_le32(curBuf.data() + 8u) == 36u);
    assert(std::memcmp(curBuf.data() + 28u, apBssid, 6u) == 0);
    assert(curBuf[96] == 16u && std::memcmp(curBuf.data() + 97u, "RFC 1149 Node 01", 16u) == 0);
    for (size_t i = 0u; i < 64u; ++i) {
        assert(curBuf[TB376FC_A11_SCAN_RES_UUID_OFFSET + i] == 0u);
    }

    /* 4) SET IOC_29 records explicit reason & BSSID for subsequent GET IOC_29, and clears assoc */
    uint8_t setDeauth[TB376FC_A11_DEAUTH_BYTES];
    std::memset(setDeauth, 0, sizeof(setDeauth));
    tb376fc_wifi_ps_wr_le32(setDeauth + 0u, 1u);
    tb376fc_wifi_ps_wr_le32(setDeauth + 4u, 8u); /* WLAN_REASON_DISASSOC_STA_HAS_LEFT */
    uint32_t sdLen = sizeof(setDeauth);
    assert(tb376fc_wifi_a11_handle_ioctl(
               &st, 1, TB376FC_A11_IOC_DEAUTH, &val, setDeauth, &sdLen, sizeof(setDeauth), 2100u, &act) == 0);
    assert((act & TB376FC_A11_ACT_DISASSOC_REQ) != 0u);
    assert(st.associated == 0u);

    dlen = sizeof(deauthBuf);
    assert(tb376fc_wifi_a11_handle_ioctl(
               &st, 0, TB376FC_A11_IOC_DEAUTH, &val, deauthBuf, &dlen, sizeof(deauthBuf), 2200u, &act) == 0);
    assert(dlen == 16u);
    assert(tb376fc_wifi_ps_rd_le32(deauthBuf + 0u) == 1u);
    assert(tb376fc_wifi_ps_rd_le32(deauthBuf + 4u) == 8u);
    assert(std::memcmp(deauthBuf + 8u, apBssid, 6u) == 0);

    /* Unassociated GET IOC_103 returns EIO(5) again */
    curLen = TB376FC_A11_SCAN_RESULT_BYTES;
    assert(tb376fc_wifi_a11_handle_ioctl(
               &st, 0, TB376FC_A11_IOC_CURRENT_NETWORK, &val, curBuf.data(), &curLen, curLen, 2300u, &act) ==
           TB376FC_A11_ERR_EIO);

    /* Fresh re-association clears stale last_deauth_reason & ea */
    tb376fc_wifi_a11_complete_assoc(
        &st, TB376FC_A11_ASSOC_RES_SUCCESS, 0u, &ap,
        TB376FC_A11_AUTH_LOWER_OPEN, TB376FC_A11_AUTH_UPPER_WPA2_PSK, 144u);
    dlen = sizeof(deauthBuf);
    assert(tb376fc_wifi_a11_handle_ioctl(
               &st, 0, TB376FC_A11_IOC_DEAUTH, &val, deauthBuf, &dlen, sizeof(deauthBuf), 2400u, &act) == 0);
    assert(tb376fc_wifi_ps_rd_le32(deauthBuf + 4u) == 0u);
    for (size_t i = 8u; i < 14u; ++i) assert(deauthBuf[i] == 0u);

    assert(unsupLogs == 0u);
}

static void testAssociatedS2IdleRecoveryAndWmiRetries() {
    MockWifiHw hw;
    Tb376fcWifiPsOps ops = makeMockOps(&hw);
    Tb376fcWifiPsState st;
    tb376fc_wifi_ps_init(&st, TB376FC_WIFI_PS_MODE_FULL, 1u);

    Tb376fcWifiPsInput in{};
    in.panel_powered = 0u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_QUIESCED;
    in.connected = true;
    in.authorized = true;
    in.dhcp_logged = true;
    in.rings_idle = true;

    /* 1) If WMI_STA_POWERSAVE_MODE(1) fails (e.g. TX credits 0), MUST NOT release SMP2P or enter SLEEP_DEEP! */
    hw.allow_wmi_mode_enter = false;
    in.now_ms = 1000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 3000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE);
    assert(st.soc_awake == 1u && hw.hw_soc_awake);
    assert(st.wmi_ps_active == 0u && st.qmi_ps_active == 0u);
    assert(st.wmi_enter_fail_count == 1u);
    assert(hw.qmi_ps_modes.empty() && hw.smp2p_words.empty());

    /* 2) Credits recover -> enters SLEEP_WMI cleanly (conn=1 stays awake, ZERO QMI/SMP2P) */
    hw.events.clear();
    hw.allow_wmi_mode_enter = true;
    in.now_ms = 4000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 6000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI);
    assert(st.soc_awake == 1u && st.wmi_ps_active == 1u && st.qmi_ps_active == 0u);
    assert(hw.qmi_ps_modes.empty() && hw.smp2p_words.empty());

    /* 3) Screen wake when first WMI_STA_POWERSAVE_MODE(0) fails -> keeps wmi_ps_active=1 and retries on next tick! */
    hw.events.clear();
    hw.allow_wmi_mode_exit = false;
    in.panel_powered = 1u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_ACTIVE;
    in.now_ms = 8000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE);
    assert(st.soc_awake == 1u && st.qmi_ps_active == 0u);
    assert(st.wmi_ps_active == 1u); /* Retry still armed! */
    assert(st.wmi_exit_retry_count == 1u);
    assert(st.wake_count == 1u);
    /* Responsive active poll (4 ms) while retrying WMI exit */
    assert(tb376fc_wifi_ps_poll_interval_ms(&st, true, true, 0u) == 4u);

    /* Next tick (credits restored): automatic retry clears wmi_ps_active without double-counting wake_count */
    hw.allow_wmi_mode_exit = true;
    in.now_ms = 8004ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.wmi_ps_active == 0u && st.wmi_exit_retries == 0u);
    assert(st.wake_count == 1u);
    assert(hw.bus_fault_count == 0u);

    /* 4) Associated SLEEP_WMI -> AP-initiated Deauth RX during sleep -> full wake -> disconnect -> unassoc IMPS DEEP */
    in.panel_powered = 0u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_QUIESCED;
    in.now_ms = 10000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 12000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI);
    assert(st.soc_awake == 1u && st.qmi_ps_active == 0u);

    /* Deauth RX lands on CE2 -> pending_cmd wakes full ACTIVE (WMI_MODE=0) */
    in.rings_idle = false;
    in.pending_cmd = true;
    in.now_ms = 13000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE && st.wmi_ps_active == 0u);

    /* Teardown completes -> unassociated -> after 2s idle enters IMPS + SLEEP_DEEP cleanly */
    tb376fc_wifi_ps_on_disconnect(&st);
    in.connected = false;
    in.authorized = false;
    in.dhcp_logged = false;
    in.pending_cmd = false;
    in.rings_idle = true;
    in.now_ms = 14000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 16000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_DEEP);
    assert(st.imps_sleep_active == 1u && st.wmi_ps_active == 0u && st.qmi_ps_active == 1u && st.soc_awake == 0u);
    assert(hw.bus_fault_count == 0u);

    /* 5) Direct SLEEP_WMI (conn=1 -> conn=0) while still asleep transitions cleanly into IMPS + SLEEP_DEEP */
    in.panel_powered = 1u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_ACTIVE;
    in.now_ms = 17000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    in.panel_powered = 0u;
    in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_QUIESCED;
    in.connected = true;
    in.authorized = true;
    in.dhcp_logged = true;
    in.now_ms = 18000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 20000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI && st.soc_awake == 1u);
    /* Disconnect without panel wake */
    tb376fc_wifi_ps_on_disconnect(&st);
    in.connected = false;
    in.authorized = false;
    in.dhcp_logged = false;
    hw.events.clear();
    in.now_ms = 21000ull;
    assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
    in.now_ms = 23000ull;
    assert(tb376fc_wifi_ps_step(&st, &ops, &in));
    assert(st.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_DEEP);
    assert(st.imps_sleep_active == 1u && st.qmi_ps_active == 1u && st.soc_awake == 0u);
    assert(hw.events.size() == 3u);
    assert(hw.events[0] == "WMI_IDLE_PS:1");
    assert(hw.events[1] == "QMI_0050:1");
    assert(hw.bus_fault_count == 0u);
}

static void testScanPacerSleep02() {
    Tb376fcWifiPsScanPacer sp;
    uint64_t readyAt = 0ull;

    /* 1) Mode 0 kill-switch: exact 45 ms behavior even when asleep */
    tb376fc_wifi_ps_scan_pacer_init(&sp);
    assert(!tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_OFF, true, 1000ull, &readyAt));
    assert(readyAt == 1045ull);
    assert(!tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_OFF, true, 1044ull));
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_OFF, true, 1045ull));
    assert(sp.sleep_deferred_count == 0u && sp.coalesced_count == 0u);

    /* 2) Awake interactive first scan -> instant 45 ms; progressive unassociated backoff:
     *    burst 1..2 -> 1000ms, burst 3..4 -> 3000ms, burst >= 5 (!associated && aps > 0) -> 8000ms */
    tb376fc_wifi_ps_scan_pacer_init(&sp);
    assert(!tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 10000ull, &readyAt));
    assert(readyAt == 10045ull); /* Instant interactive response! */
    /* Duplicate overlapping SET ioc=10 while pending coalesces cleanly */
    assert(tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 10020ull, &readyAt));
    assert(readyAt == 10045ull && sp.coalesced_count == 1u);
    assert(!tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 10044ull));
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 10045ull));
    assert(sp.burst_count == 1u);

    /* Scan #2 immediately at 10060ms -> paced to last_done(10045) + 1000 = 11045ms */
    assert(!tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 10060ull, &readyAt));
    assert(readyAt == 11045ull);
    assert(!tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 11044ull));
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 11045ull));
    assert(sp.burst_count == 2u);

    /* Scan #3 at 11060ms -> paced to 12045ms (burst_count reaches 3) */
    assert(!tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 11060ull, &readyAt));
    assert(readyAt == 12045ull);
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 12045ull));
    assert(sp.burst_count == 3u);

    /* Scan #4 at 12060ms -> burst 3 -> paced to 12045 + 3000 = 15045ms */
    assert(!tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 12060ull, &readyAt));
    assert(readyAt == 15045ull);
    assert(!tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 15044ull));
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 15045ull));
    assert(sp.burst_count == 4u);

    /* Scan #5 at 15060ms -> burst 4 -> paced to 15045 + 3000 = 18045ms (burst reaches 5) */
    assert(!tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 15060ull, &readyAt));
    assert(readyAt == 18045ull);
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 18045ull));
    assert(sp.burst_count == 5u);

    /* Scan #6 at 18060ms (sustained unassociated bg, ap_count > 0) -> paced to 18045 + 8000 = 26045ms! */
    assert(!tb376fc_wifi_ps_scan_pacer_on_req_ex(
        &sp, TB376FC_WIFI_PS_MODE_FULL, false, false, 38u, 18060ull, &readyAt));
    assert(readyAt == 26045ull);
    assert(!tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 26044ull));
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 26045ull));
    assert(sp.burst_count == 6u);

    /* Associated burst >= 5 stays capped at 3000ms (never 8000ms)! */
    assert(!tb376fc_wifi_ps_scan_pacer_on_req_ex(
        &sp, TB376FC_WIFI_PS_MODE_FULL, false, true, 38u, 26060ull, &readyAt));
    assert(readyAt == 29045ull);
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 29045ull));
    assert(sp.burst_count == 7u);

    /* Empty cache (ap_count == 0) always snaps to instant 45ms even mid-burst! */
    assert(!tb376fc_wifi_ps_scan_pacer_on_req_ex(
        &sp, TB376FC_WIFI_PS_MODE_FULL, false, false, 0u, 29060ull, &readyAt));
    assert(readyAt == 29105ull && sp.burst_count == 0u);
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 29105ull));

    /* Interactive reset during an already-pending 8000ms scan pulls deadline forward to now + 45ms! */
    sp.burst_count = 6u;
    sp.last_done_ms = 29105ull;
    assert(!tb376fc_wifi_ps_scan_pacer_on_req_ex(
        &sp, TB376FC_WIFI_PS_MODE_FULL, false, false, 40u, 29200ull, &readyAt));
    assert(readyAt == 37105ull);
    tb376fc_wifi_ps_scan_pacer_reset_interactive(&sp, 29500ull);
    assert(sp.burst_count == 0u && sp.last_done_ms == 0ull && sp.ready_at_ms == 29545ull);
    assert(sp.interactive_reset_count == 1u);
    assert(!tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 29544ull));
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 29545ull));

    /* After >= 15000ms quiet (44545ms), next interactive Settings->Wi-Fi scan snaps right back to 45 ms! */
    sp.burst_count = 6u;
    assert(!tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 44545ull, &readyAt));
    assert(readyAt == 44590ull && sp.burst_count == 0u);
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 44590ull));

    /* 3) S2Idle sleep (asleep=true): ZERO M_SCAN_DONE wakeups during 15s sleep, immediate flush + burst reset on wake! */
    assert(!tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, true, 50000ull, &readyAt));
    assert(readyAt == 70000ull && sp.deferred_in_sleep == 1u && sp.sleep_deferred_count == 1u);
    /* Repeated wifid SET ioc=10 calls during sleep coalesce without shortening deadline */
    assert(tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, true, 52000ull, &readyAt));
    assert(readyAt == 70000ull && sp.sleep_deferred_count == 2u && sp.coalesced_count == 2u);
    /* Interactive reset while deferred_in_sleep must NOT pull the sleep-deferred scan forward */
    tb376fc_wifi_ps_scan_pacer_reset_interactive(&sp, 55000ull);
    assert(sp.ready_at_ms == 70000ull && sp.deferred_in_sleep == 1u);
    for (uint64_t t = 50050ull; t <= 65000ull; t += 2000ull) {
        assert(!tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, true, t));
    }
    /* Panel wakes at t=65500ms -> IMMEDIATE wake flush & instant 45ms next scan! */
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 65500ull));
    assert(sp.wake_flushed_count == 1u && sp.pending == 0u && sp.deferred_in_sleep == 0u && sp.burst_count == 0u);
    assert(!tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 65600ull, &readyAt));
    assert(readyAt == 65645ull);
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 65645ull));

    /* 4) Sleep-entry boundary race: scan armed awake (now+45ms), system enters S2Idle before firing -> upgraded to sleep defer */
    assert(!tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 90000ull, &readyAt));
    assert(readyAt == 90045ull && sp.deferred_in_sleep == 0u);
    assert(!tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, true, 90020ull));
    assert(sp.deferred_in_sleep == 1u && sp.ready_at_ms == 110020ull);
    assert(!tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, true, 105000ull));
    /* Long sleep ceiling (20s) eventually fires once so wifid never hits a scan watchdog */
    assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, true, 110020ull));
    assert(sp.pending == 0u && sp.deferred_in_sleep == 0u);

    /* 5) Post-wake gBgRescanAfterMs clamp: stale +20s sleep-deferral timestamp clamps to now + 1800ms */
    assert(tb376fc_wifi_ps_clamp_bg_rescan_after_ms(71800ull, 55000ull) == 56800ull);
    assert(tb376fc_wifi_ps_clamp_bg_rescan_after_ms(56000ull, 55000ull) == 56000ull);
    assert(tb376fc_wifi_ps_clamp_bg_rescan_after_ms(0ull, 55000ull) == 0ull);
}

static void testInterruptibleWakeAndScanAbortPolish() {
    /* 1) Interruptible service-loop wake policy on ioctl:
     *    - While asleep: non-urgent GETs & sleep-deferred SCAN_REQs NEVER wake loop (0 spurious wakeups!)
     *    - While asleep: urgent ASSOC / DISASSOC / POWER / COUNTRY ALWAYS wake immediately
     *    - Once awake (panel ON / S2Idle WAKING): ANY ioctl (incl. SET IOC_365 DISPLAY_STATE or GET IOC_13)
     *      wakes loop in <1 ms if FSM is still parked in SLEEP_WMI or SLEEP_DEEP!
     *    - While already ACTIVE: plain GETs do not churn wakeLock; awake scan actions wake promptly. */
    assert(!tb376fc_wifi_ps_should_wake_svc_on_ioctl(
        TB376FC_WIFI_PS_STATE_SLEEP_DEEP, true, false, false));
    assert(!tb376fc_wifi_ps_should_wake_svc_on_ioctl(
        TB376FC_WIFI_PS_STATE_SLEEP_DEEP, true, false, true));
    assert(!tb376fc_wifi_ps_should_wake_svc_on_ioctl(
        TB376FC_WIFI_PS_STATE_SLEEP_WMI, true, false, true));
    assert(tb376fc_wifi_ps_should_wake_svc_on_ioctl(
        TB376FC_WIFI_PS_STATE_SLEEP_DEEP, true, true, false));
    assert(tb376fc_wifi_ps_should_wake_svc_on_ioctl(
        TB376FC_WIFI_PS_STATE_SLEEP_DEEP, false, false, false));
    assert(tb376fc_wifi_ps_should_wake_svc_on_ioctl(
        TB376FC_WIFI_PS_STATE_SLEEP_WMI, false, false, false));
    assert(!tb376fc_wifi_ps_should_wake_svc_on_ioctl(
        TB376FC_WIFI_PS_STATE_ACTIVE, false, false, false));
    assert(tb376fc_wifi_ps_should_wake_svc_on_ioctl(
        TB376FC_WIFI_PS_STATE_ACTIVE, false, false, true));
    assert(tb376fc_wifi_ps_should_wake_svc_on_ioctl(
        TB376FC_WIFI_PS_STATE_ACTIVE, false, true, false));

    /* 2) Duplicate back-to-back background RF rescan guard:
     *    - Never queue while asleep
     *    - Never re-arm a background-only rescan while an RF scan is already in flight
     *    - Foreground scans (waiting for M_SCAN_DONE) are never dropped while awake */
    assert(!tb376fc_wifi_ps_should_queue_hw_scan(true, false, false));
    assert(!tb376fc_wifi_ps_should_queue_hw_scan(true, true, false));
    assert(!tb376fc_wifi_ps_should_queue_hw_scan(false, false, true));
    assert(tb376fc_wifi_ps_should_queue_hw_scan(false, false, false));
    assert(tb376fc_wifi_ps_should_queue_hw_scan(false, true, true));
    assert(tb376fc_wifi_ps_should_queue_hw_scan(false, true, false));

    /* 3) Mid-scan abort policy:
     *    - Kill-switch ps_mode==OFF: does NOT abort on sleep (exact behavior),
     *      still aborts if radio powered OFF or urgent connect/disconnect/deauth arrives
     *    - PS mode 1/2: aborts immediately on panel OFF or S2Idle BLANKED/QUIESCED,
     *      never aborts on S2Idle WAKING (4) or active panel ON */
    assert(!tb376fc_wifi_ps_should_abort_bg_scan(
        TB376FC_WIFI_PS_MODE_OFF, 0u, TB376FC_WIFI_PS_S2IDLE_QUIESCED, true, false));
    assert(tb376fc_wifi_ps_should_abort_bg_scan(
        TB376FC_WIFI_PS_MODE_OFF, 1u, TB376FC_WIFI_PS_S2IDLE_ACTIVE, false, false));
    assert(tb376fc_wifi_ps_should_abort_bg_scan(
        TB376FC_WIFI_PS_MODE_OFF, 1u, TB376FC_WIFI_PS_S2IDLE_ACTIVE, true, true));
    assert(!tb376fc_wifi_ps_should_abort_bg_scan(
        TB376FC_WIFI_PS_MODE_FULL, 1u, TB376FC_WIFI_PS_S2IDLE_ACTIVE, true, false));
    assert(!tb376fc_wifi_ps_should_abort_bg_scan(
        TB376FC_WIFI_PS_MODE_FULL, 0u, TB376FC_WIFI_PS_S2IDLE_WAKING, true, false));
    assert(tb376fc_wifi_ps_should_abort_bg_scan(
        TB376FC_WIFI_PS_MODE_WMI_ONLY, 0u, TB376FC_WIFI_PS_S2IDLE_ACTIVE, true, false));
    assert(tb376fc_wifi_ps_should_abort_bg_scan(
        TB376FC_WIFI_PS_MODE_FULL, 0u, TB376FC_WIFI_PS_S2IDLE_QUIESCED, true, false));
    assert(tb376fc_wifi_ps_should_abort_bg_scan(
        TB376FC_WIFI_PS_MODE_FULL, 1u, TB376FC_WIFI_PS_S2IDLE_BLANKED, true, false));
    assert(tb376fc_wifi_ps_should_abort_bg_scan(
        TB376FC_WIFI_PS_MODE_FULL, 1u, TB376FC_WIFI_PS_S2IDLE_ACTIVE, false, false));
    assert(tb376fc_wifi_ps_should_abort_bg_scan(
        TB376FC_WIFI_PS_MODE_FULL, 1u, TB376FC_WIFI_PS_S2IDLE_ACTIVE, true, true));
}

static void testStep1ForensicsAndSw2Tcl1Cap() {
    /* 1) SW2TCL1 N-1 occupancy cap prevents HP == TP wrap collision on 128-entry ring */
    assert(tb376fc_wifi_ps_max_tx_in_flight(128u, 128u) == 127u);
    assert(tb376fc_wifi_ps_max_tx_in_flight(64u, 128u) == 64u);
    assert(tb376fc_wifi_ps_max_tx_in_flight(256u, 128u) == 127u);
    assert(tb376fc_wifi_ps_max_tx_in_flight(0u, 128u) == 0u);
    assert(tb376fc_wifi_ps_max_tx_in_flight(128u, 0u) == 0u);
    assert(tb376fc_wifi_ps_max_tx_in_flight(128u, 1u) == 0u);
    assert(tb376fc_wifi_ps_tx_ring_has_slot(0u, 128u, 128u));
    assert(tb376fc_wifi_ps_tx_ring_has_slot(126u, 128u, 128u));
    assert(!tb376fc_wifi_ps_tx_ring_has_slot(127u, 128u, 128u));
    assert(!tb376fc_wifi_ps_tx_ring_has_slot(128u, 128u, 128u));

    /* 2) Probe >= 30 s rate-limiter: initial launch allowed, <30s throttled, >=30s allowed,
     *    suppressed while asleep / fatal / disconnected / unauthorized */
    assert(tb376fc_wifi_ps_should_launch_probe(true, true, false, false, 15000ull, 0ull));
    assert(!tb376fc_wifi_ps_should_launch_probe(true, true, false, false, 15001ull, 15000ull));
    assert(!tb376fc_wifi_ps_should_launch_probe(true, true, false, false, 44999ull, 15000ull));
    assert(tb376fc_wifi_ps_should_launch_probe(true, true, false, false, 45000ull, 15000ull));
    assert(tb376fc_wifi_ps_should_launch_probe(true, true, false, false, 90000ull, 15000ull));
    assert(!tb376fc_wifi_ps_should_launch_probe(true, true, false, false, 14000ull, 15000ull)); /* clock skew guard */
    assert(!tb376fc_wifi_ps_should_launch_probe(true, true, true, false, 90000ull, 0ull));      /* asleep */
    assert(!tb376fc_wifi_ps_should_launch_probe(true, true, false, true, 90000ull, 0ull));      /* wpss_fatal */
    assert(!tb376fc_wifi_ps_should_launch_probe(false, true, false, false, 90000ull, 0ull));    /* !connected */
    assert(!tb376fc_wifi_ps_should_launch_probe(true, false, false, false, 90000ull, 0ull));    /* !authorized */

    /* 3) Pure-integer IEEE 802.3 CRC-32 standard check vector */
    assert(tb376fc_wifi_diag_crc32("123456789", 9u) == 0xcbf43926u);
    assert(tb376fc_wifi_diag_crc32("", 0u) == 0x00000000u);

    /* 4) Persistent "WFR1" CRC-32 forensic ring: wraparound, chronological tail,
     *    fatal freeze, smem626 sanitization, and single-bit corruption detection */
    Tb376fcWifiDiagRing ring;
    tb376fc_wifi_diag_ring_init(&ring);
    uint32_t validN = 0u, badN = 0u;
    assert(ring.magic == TB376FC_WIFI_DIAG_RING_MAGIC);
    assert(ring.version == TB376FC_WIFI_DIAG_RING_VERSION);
    assert(ring.capacity == TB376FC_WIFI_DIAG_RING_CAPACITY);
    assert(tb376fc_wifi_diag_ring_verify(&ring, &validN, &badN));
    assert(validN == 0u && badN == 0u);

    /* Push 40 non-fatal events (> 32 capacity) -> wraps cleanly keeping seq 9..40 */
    for (uint32_t i = 0u; i < 40u; ++i) {
        Tb376fcWifiDiagRec rec{};
        rec.now_ms = 1000ull + (uint64_t)i * 250ull;
        rec.evt = (uint8_t)((i % 2u == 0u) ? TB376FC_WIFI_DIAG_EVT_PS_TRANS : TB376FC_WIFI_DIAG_EVT_WMI_PS);
        rec.prev_st = (uint8_t)(i % 3u);
        rec.new_st = (uint8_t)((i + 1u) % 3u);
        rec.flags = TB376FC_WIFI_DIAG_FLAG_CONN | TB376FC_WIFI_DIAG_FLAG_AUTH | TB376FC_WIFI_DIAG_FLAG_DP_INIT;
        rec.sk_bits = 0x105u;
        rec.tx_sub = 192u + i;
        rec.tx_comp = 192u + i;
        rec.rx_frames = 194u + i;
        rec.aux0 = i;
        rec.aux1 = i * 10u;
        rec.ce2_sh = 7u + (i & 3u);
        assert(tb376fc_wifi_diag_ring_push(&ring, &rec));
    }
    assert(ring.total_written == 40u);
    assert(tb376fc_wifi_diag_ring_verify(&ring, &validN, &badN));
    assert(validN == TB376FC_WIFI_DIAG_RING_CAPACITY && badN == 0u);

    Tb376fcWifiDiagRec tail[TB376FC_WIFI_DIAG_RING_CAPACITY];
    const uint32_t gotAll = tb376fc_wifi_diag_ring_copy_tail(&ring, tail, TB376FC_WIFI_DIAG_RING_CAPACITY);
    assert(gotAll == TB376FC_WIFI_DIAG_RING_CAPACITY);
    for (uint32_t i = 0u; i < TB376FC_WIFI_DIAG_RING_CAPACITY; ++i) {
        assert(tail[i].seq == 9u + i);
        assert(tail[i].aux0 == 8u + i);
    }

    /* Record WPSS FATAL: latches fatal_seen, sanitizes smem626, freezes ring against non-fatal overwrites */
    Tb376fcWifiDiagRec fatRec{};
    fatRec.now_ms = 25000ull;
    fatRec.prev_st = TB376FC_WIFI_PS_STATE_SLEEP_WMI;
    fatRec.new_st = TB376FC_WIFI_PS_STATE_SLEEP_WMI;
    fatRec.flags = TB376FC_WIFI_DIAG_FLAG_CONN | TB376FC_WIFI_DIAG_FLAG_AUTH;
    fatRec.sk_bits = 0x107u;
    fatRec.tx_sub = 192u;
    fatRec.tx_comp = 192u;
    fatRec.rx_frames = 194u;
    fatRec.ce2_sh = 11u;
    assert(tb376fc_wifi_diag_ring_record_fatal(&ring, &fatRec, "cmnos_assert.c:411:\"boom\"\n\x7f"));
    assert(ring.fatal_seen == 1u && ring.fatal_seq == 41u && ring.fatal_sk == 0x107u);
    assert(std::strcmp(ring.fatal_smem626, "cmnos_assert.c:411:_boom___") == 0);
    assert(ring.fatal_smem_len == 27u);

    /* Second fatal and any non-fatal push MUST be rejected so pre-crash history stays frozen */
    assert(!tb376fc_wifi_diag_ring_record_fatal(&ring, &fatRec, "second"));
    Tb376fcWifiDiagRec lateRec{};
    lateRec.evt = TB376FC_WIFI_DIAG_EVT_PS_TRANS;
    assert(!tb376fc_wifi_diag_ring_push(&ring, &lateRec));
    assert(ring.total_written == 41u);
    assert(tb376fc_wifi_diag_ring_verify(&ring, &validN, &badN));
    assert(validN == TB376FC_WIFI_DIAG_RING_CAPACITY && badN == 0u);

    Tb376fcWifiDiagRec tail4[4];
    assert(tb376fc_wifi_diag_ring_copy_tail(&ring, tail4, 4u) == 4u);
    assert(tail4[0].seq == 38u && tail4[1].seq == 39u && tail4[2].seq == 40u && tail4[3].seq == 41u);
    assert(tail4[3].evt == TB376FC_WIFI_DIAG_EVT_WPSS_FATAL);
    assert((tail4[3].flags & TB376FC_WIFI_DIAG_FLAG_FATAL) != 0u);

    /* Single-bit corruption in a record MUST fail verify() */
    ring.records[0].aux0 ^= 1u;
    assert(!tb376fc_wifi_diag_ring_verify(&ring, &validN, &badN));
    assert(badN == 1u && validN == TB376FC_WIFI_DIAG_RING_CAPACITY - 1u);
    ring.records[0].aux0 ^= 1u;
    assert(tb376fc_wifi_diag_ring_verify(&ring, &validN, &badN));

    /* Single-bit corruption in header MUST fail verify() */
    ring.fatal_sk ^= 1u;
    assert(!tb376fc_wifi_diag_ring_verify(&ring, &validN, &badN));
    ring.fatal_sk ^= 1u;
    assert(tb376fc_wifi_diag_ring_verify(&ring, &validN, &badN));

    /* Null & zero-size safety */
    assert(tb376fc_wifi_diag_ring_copy_tail(nullptr, tail4, 4u) == 0u);
    assert(tb376fc_wifi_diag_ring_copy_tail(&ring, nullptr, 4u) == 0u);
    assert(tb376fc_wifi_diag_ring_copy_tail(&ring, tail4, 0u) == 0u);

    /* 5) Post-fatal non-blocking guarantee:
     *    - ensure_soc_awake HARD BLOCKS even if soc_awake == 1 when wpss_fatal == 1
     *    - exit_sleep returns false immediately with 0 SMP2P / 0 QMI / 0 WMI / 0 BAR in ALL states
     *    - ps_step returns false immediately with 0 callbacks even when awake & pending_cmd == true
     *    - allow_fatal_log strictly rate-limits post-fatal ASSOCIATE/ioc-diag to <= 1 / 30 s */
    {
        MockWifiHw hw;
        Tb376fcWifiPsOps ops = makeMockOps(&hw);
        Tb376fcWifiPsState st;
        tb376fc_wifi_ps_init(&st, TB376FC_WIFI_PS_MODE_FULL, 1u);

        /* Case A: fatal while asleep in SLEEP_DEEP (soc_awake=0, qmi=1, imps=1) */
        st.fsm_state = TB376FC_WIFI_PS_STATE_SLEEP_DEEP;
        st.soc_awake = 0u;
        st.qmi_ps_active = 1u;
        st.imps_sleep_active = 1u;
        st.wpss_fatal = 1u;
        hw.hw_soc_awake = false;
        hw.events.clear();
        assert(!tb376fc_wifi_ps_exit_sleep(&st, &ops));
        assert(hw.events.empty());

        /* Case B: fatal while awake in SLEEP_WMI (soc_awake=1, wmi=1) */
        st.fsm_state = TB376FC_WIFI_PS_STATE_SLEEP_WMI;
        st.soc_awake = 1u;
        st.qmi_ps_active = 0u;
        st.wmi_ps_active = 1u;
        st.imps_sleep_active = 0u;
        hw.hw_soc_awake = true;
        hw.events.clear();
        uint32_t barVal = 0u;
        assert(!tb376fc_wifi_ps_bar_read32(&st, &ops, 0x00100010u, &barVal));
        assert(barVal == TB376FC_WIFI_PS_BAR_BAD_READ);
        assert(!tb376fc_wifi_ps_exit_sleep(&st, &ops));
        Tb376fcWifiPsInput in{};
        in.now_ms = 50000ull;
        in.panel_powered = 1u;
        in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_ACTIVE;
        in.connected = false;
        in.pending_cmd = true;
        in.wpss_fatal = true;
        assert(!tb376fc_wifi_ps_step(&st, &ops, &in));
        assert(hw.events.empty());
        assert(hw.bar_rd_count == 0u && hw.bar_wr_count == 0u);
        assert(hw.smp2p_words.empty());

        /* Post-fatal 30 s log rate-limiter */
        uint64_t lastLog = 0ull;
        assert(!tb376fc_wifi_ps_allow_fatal_log(1000ull, nullptr));
        assert(tb376fc_wifi_ps_allow_fatal_log(0ull, &lastLog));
        assert(lastLog == 1ull);
        assert(!tb376fc_wifi_ps_allow_fatal_log(1000ull, &lastLog));
        assert(!tb376fc_wifi_ps_allow_fatal_log(30000ull, &lastLog));
        assert(tb376fc_wifi_ps_allow_fatal_log(30001ull, &lastLog));
        assert(lastLog == 30001ull);
        assert(!tb376fc_wifi_ps_allow_fatal_log(29000ull, &lastLog)); /* clock skew guard */
        assert(!tb376fc_wifi_ps_allow_fatal_log(60000ull, &lastLog));
        assert(tb376fc_wifi_ps_allow_fatal_log(60001ull, &lastLog));

        /* Boot-arg SSID BFU wifid DISASSOCIATE(22)/DEAUTH(29) guard:
         * STRICTLY inert when bootarg_ssid_len == 0 (production interactive boots!) */
        assert(!tb376fc_wifi_ps_should_ignore_bootarg_disassoc(true, TB376FC_A11_IOC_DISASSOCIATE, 0u));
        assert(!tb376fc_wifi_ps_should_ignore_bootarg_disassoc(true, TB376FC_A11_IOC_DEAUTH, 0u));
        assert(tb376fc_wifi_ps_should_ignore_bootarg_disassoc(true, TB376FC_A11_IOC_DISASSOCIATE, 16u));
        assert(tb376fc_wifi_ps_should_ignore_bootarg_disassoc(true, TB376FC_A11_IOC_DEAUTH, 16u));
        assert(!tb376fc_wifi_ps_should_ignore_bootarg_disassoc(false, TB376FC_A11_IOC_DISASSOCIATE, 16u));
        assert(!tb376fc_wifi_ps_should_ignore_bootarg_disassoc(false, TB376FC_A11_IOC_DEAUTH, 16u));
        assert(!tb376fc_wifi_ps_should_ignore_bootarg_disassoc(true, TB376FC_A11_IOC_SCAN_REQ, 16u));
        assert(!tb376fc_wifi_ps_should_ignore_bootarg_disassoc(true, TB376FC_A11_IOC_ASSOCIATE, 16u));

        /* 6) Stock qca_cld3_wcn7750.ko SW2WBM_RELEASE (0x79) link-desc return:
         *    - Exact 32 B descriptor layout (hal_rx_msdu_link_desc_set_be @ 0x3f763c, w2=0x00000044)
         *    - Source ring full/wrap guard (prevents HP == TP collision across wrap)
         *    - Chained next_msdu_link_desc pointer extraction & bounds/alignment validation */
        uint8_t rel32[32];
        std::memset(rel32, 0xaa, sizeof(rel32));
        assert(!tb376fc_wifi_dp_pack_sw2wbm_link_rel(0ull, 1u, rel32));
        assert(!tb376fc_wifi_dp_pack_sw2wbm_link_rel(0xb0190000ull, 1u, nullptr));
        assert(tb376fc_wifi_dp_pack_sw2wbm_link_rel(0x00000012b0190080ull, 511u, rel32));
        assert(tb376fc_wifi_ps_rd_le32(rel32 + 0x00u) == 0xb0190080u);
        assert(tb376fc_wifi_ps_rd_le32(rel32 + 0x04u) == (0x12u | (1u << 8) | (511u << 12)));
        assert(tb376fc_wifi_ps_rd_le32(rel32 + 0x08u) == 0x00000044u);
        for (size_t off = 0x0cu; off < 32u; off += 4u) {
            assert(tb376fc_wifi_ps_rd_le32(rel32 + off) == 0u);
        }

        /* SW2WBM_RELEASE (256 x 8 dwords) space / wrap / full checks */
        assert(tb376fc_wifi_dp_src_ring_has_space(0u, 0u, 256u, 8u));
        assert(tb376fc_wifi_dp_src_ring_has_space(254u, 0u, 256u, 8u));
        assert(!tb376fc_wifi_dp_src_ring_has_space(255u, 0u, 256u, 8u));   /* wrap next=0 == tp=0 -> FULL */
        assert(tb376fc_wifi_dp_src_ring_has_space(255u, 8u, 256u, 8u));    /* tp advanced to entry 1 -> OK */
        assert(!tb376fc_wifi_dp_src_ring_has_space(10u, 11u * 8u, 256u, 8u)); /* next=11 == tp=11 -> FULL */
        assert(tb376fc_wifi_dp_src_ring_has_space(10u, 12u * 8u, 256u, 8u));
        assert(!tb376fc_wifi_dp_src_ring_has_space(256u, 0u, 256u, 8u));   /* OOB hp */
        assert(!tb376fc_wifi_dp_src_ring_has_space(0u, 256u * 8u, 256u, 8u)); /* OOB tp */

        /* Chained rx_msdu_link next_link_desc at ld + 0x04..0x0b (dp_rx_msdus_drop @ 0x3efd14) */
        uint8_t ldPool[4][128];
        std::memset(ldPool, 0, sizeof(ldPool));
        const uint64_t poolBase = 0x00000000b0200000ull;
        const size_t poolBytes = sizeof(ldPool);
        /* Link 0 -> Link 1 -> Link 2 -> 0 */
        tb376fc_wifi_ps_wr_le32(ldPool[0] + 0x04u, static_cast<uint32_t>(poolBase + 128u));
        tb376fc_wifi_ps_wr_le32(ldPool[0] + 0x08u, (1u << 8) | (2u << 12));
        tb376fc_wifi_ps_wr_le32(ldPool[1] + 0x04u, static_cast<uint32_t>(poolBase + 256u));
        tb376fc_wifi_ps_wr_le32(ldPool[1] + 0x08u, (1u << 8) | (3u << 12));
        assert(tb376fc_wifi_dp_read_next_link_iova(ldPool[0], poolBase, poolBytes) == poolBase + 128u);
        assert(tb376fc_wifi_dp_read_next_link_iova(ldPool[1], poolBase, poolBytes) == poolBase + 256u);
        assert(tb376fc_wifi_dp_read_next_link_iova(ldPool[2], poolBase, poolBytes) == 0ull);
        /* Reject unaligned / OOB next pointers */
        tb376fc_wifi_ps_wr_le32(ldPool[3] + 0x04u, static_cast<uint32_t>(poolBase + 64u));
        assert(tb376fc_wifi_dp_read_next_link_iova(ldPool[3], poolBase, poolBytes) == 0ull);
        tb376fc_wifi_ps_wr_le32(ldPool[3] + 0x04u, static_cast<uint32_t>(poolBase + 512u));
        assert(tb376fc_wifi_dp_read_next_link_iova(ldPool[3], poolBase, poolBytes) == 0ull);

        /* 7) Stock WMI_COEX_MULTI_CONFIG_CMDID (0x0002900b) byte-exact wire verification:
         *    qca_cld3_wcn7750.ko: send_coex_multi_config_cmd_tlv @ 0x14086c &
         *    hdd_send_coex_config_params @ 0x25095c; wpss.b06 @ 0xc04071d8 -> 0xc0406f84. */
        uint8_t coexPkt[TB376FC_WIFI_WMI_COEX_MULTI_FRAME_BYTES];
        std::memset(coexPkt, 0xee, sizeof(coexPkt));
        assert(tb376fc_wifi_build_wmi_coex_multi_config_default(2u, 0u, nullptr, sizeof(coexPkt)) == 0u);
        assert(tb376fc_wifi_build_wmi_coex_multi_config_default(
                   2u, 0u, coexPkt, TB376FC_WIFI_WMI_COEX_MULTI_FRAME_BYTES - 1u) == 0u);
        const size_t coexLen =
            tb376fc_wifi_build_wmi_coex_multi_config_default(2u, 0u, coexPkt, sizeof(coexPkt));
        assert(coexLen == 308u);
        assert(coexPkt[0] == 2u && coexPkt[1] == 0x01u);
        assert(tb376fc_wifi_ps_rd_le16(coexPkt + 2u) == 300u);
        assert(tb376fc_wifi_ps_rd_le32(coexPkt + 4u) == 0u);
        assert(tb376fc_wifi_ps_rd_le32(coexPkt + 8u) == 0x0002900bu);
        assert(tb376fc_wifi_ps_rd_le32(coexPkt + 12u) == 0x04c70000u);
        assert(tb376fc_wifi_ps_rd_le32(coexPkt + 16u) == 0x00120120u);

        static const uint32_t kExp[8][7] = {
            { 0x0cu, 100u,        0u, 0u, 0u, 0u, 0u },
            { 0x13u, 0xffffffb0u, 0u, 0u, 0u, 0u, 0u }, /* -80 */
            { 0x18u, 0u,          0u, 0u, 0u, 0u, 0u }, /* TDD */
            { 0x19u, 25u,         0u, 0u, 0u, 0u, 0u },
            { 0x1au, 0xffffffbfu, 0u, 0u, 0u, 0u, 0u }, /* -65 */
            { 0x1bu, 0xffffffe7u, 0xffffffebu, 0xffffffecu, 0xfffffff0u, 0xfffffff1u, 0xfffffff5u },
            { 0x2au, 1u,          0u, 0u, 0u, 0u, 0u },
            { 0x30u, 0u,          0u, 0u, 0u, 0u, 0u }
        };
        for (size_t i = 0u; i < 8u; ++i) {
            const uint8_t *el = coexPkt + 20u + i * 36u;
            assert(tb376fc_wifi_ps_rd_le32(el + 0u) == 0x020a0020u);
            assert(tb376fc_wifi_ps_rd_le32(el + 4u) == 0u); /* vdev_id */
            for (size_t j = 0u; j < 7u; ++j) {
                assert(tb376fc_wifi_ps_rd_le32(el + 8u + j * 4u) == kExp[i][j]);
            }
        }
    }
}

static void testCoexModesPwr1AndMode3ConnWmi() {
    /* 1) WMI_COEX_CONFIG_CMDID (0x00029003): type=0x30 (coex=2|3), type=0x0e & type=0x17 (coex=3) */
    uint8_t cfgPkt[TB376FC_WIFI_WMI_COEX_CONFIG_FRAME_BYTES];
    std::memset(cfgPkt, 0xaa, sizeof(cfgPkt));
    assert(tb376fc_wifi_build_wmi_coex_config_cmd(2u, 0u, 0x30u, 1u, 0u, nullptr, sizeof(cfgPkt)) == 0u);
    assert(tb376fc_wifi_build_wmi_coex_config_cmd(2u, 0u, 0x30u, 1u, 0u, cfgPkt, sizeof(cfgPkt) - 1u) == 0u);

    size_t len = tb376fc_wifi_build_wmi_coex_config_cmd(
        2u, 0u, TB376FC_WIFI_WMI_COEX_TYPE_BLE_SCAN_POLICY,
        TB376FC_WIFI_WMI_COEX_BLE_SCAN_POLICY_WLAN_PRIO, 0u, cfgPkt, sizeof(cfgPkt));
    assert(len == 48u);
    assert(cfgPkt[0] == 2u && cfgPkt[1] == 0x01u);
    assert(tb376fc_wifi_ps_rd_le16(cfgPkt + 2u) == 40u);
    assert(tb376fc_wifi_ps_rd_le32(cfgPkt + 4u) == 0u);
    assert(tb376fc_wifi_ps_rd_le32(cfgPkt + 8u) == 0x00029003u);
    assert(tb376fc_wifi_ps_rd_le32(cfgPkt + 12u) == 0x020a0020u);
    assert(tb376fc_wifi_ps_rd_le32(cfgPkt + 16u) == 0u);     /* vdev_id */
    assert(tb376fc_wifi_ps_rd_le32(cfgPkt + 20u) == 0x30u);  /* type=48 BLE_SCAN_POLICY */
    assert(tb376fc_wifi_ps_rd_le32(cfgPkt + 24u) == 1u);     /* WLAN priority policy */
    for (size_t off = 28u; off < 48u; off += 4u) {
        assert(tb376fc_wifi_ps_rd_le32(cfgPkt + off) == 0u);
    }

    len = tb376fc_wifi_build_wmi_coex_config_cmd(
        2u, 0u, TB376FC_WIFI_WMI_COEX_TYPE_BTC_DUTY_CYCLE,
        TB376FC_WIFI_WMI_COEX_DUTY_PERIOD_US, TB376FC_WIFI_WMI_COEX_DUTY_BT_US,
        cfgPkt, sizeof(cfgPkt));
    assert(len == 48u);
    assert(tb376fc_wifi_ps_rd_le32(cfgPkt + 20u) == 0x0eu);
    assert(tb376fc_wifi_ps_rd_le32(cfgPkt + 24u) == 100000u);
    assert(tb376fc_wifi_ps_rd_le32(cfgPkt + 28u) == 20000u);
    for (size_t off = 32u; off < 48u; off += 4u) {
        assert(tb376fc_wifi_ps_rd_le32(cfgPkt + off) == 0u);
    }

    len = tb376fc_wifi_build_wmi_coex_config_cmd(
        2u, 0u, TB376FC_WIFI_WMI_COEX_TYPE_TIME_SHARE,
        TB376FC_WIFI_WMI_COEX_TIME_SHARE_WLAN_MS, TB376FC_WIFI_WMI_COEX_TIME_SHARE_BT_MS,
        cfgPkt, sizeof(cfgPkt));
    assert(len == 48u);
    assert(tb376fc_wifi_ps_rd_le32(cfgPkt + 20u) == 0x17u);
    assert(tb376fc_wifi_ps_rd_le32(cfgPkt + 24u) == 80u); /* ms (WPSS * 1000 @ 0xc01d63a0) */
    assert(tb376fc_wifi_ps_rd_le32(cfgPkt + 28u) == 20u);
    for (size_t off = 32u; off < 48u; off += 4u) {
        assert(tb376fc_wifi_ps_rd_le32(cfgPkt + off) == 0u);
    }

    /* 1b) Dual-band AP picker (+10 dB 5G pref when rssi_5g >= -70 dBm, band=2|5 lock) & txstress / TCP443 skip */
    {
        Tb376fcWifiBandPicker bp;
        /* Empty picker */
        tb376fc_wifi_band_picker_init(&bp);
        assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_AUTO_5G) == UINT32_MAX);
        assert(tb376fc_wifi_band_picker_needs_rescan(&bp, TB376FC_WIFI_BAND_PREF_AUTO_5G));

        /* Live TB376FC case: 2.4G ch=1 (-25 dBm) vs 5G ch=44 (-27 dBm) -> AUTO picks 5G, band=2 locks 2.4G */
        tb376fc_wifi_band_picker_consider(&bp, 0u, 2412u, -25);
        tb376fc_wifi_band_picker_consider(&bp, 1u, 5220u, -27);
        assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_AUTO_5G) == 1u);
        assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_2GHZ) == 0u);
        assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_5GHZ) == 1u);

        /* Boundary: 5G exactly 10 dB weaker (-35 vs -25) -> 5G still wins; 11 dB weaker (-36 vs -25) -> 2.4G wins */
        tb376fc_wifi_band_picker_init(&bp);
        tb376fc_wifi_band_picker_consider(&bp, 0u, 2412u, -25);
        tb376fc_wifi_band_picker_consider(&bp, 1u, 5180u, -35);
        assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_AUTO_5G) == 1u);
        tb376fc_wifi_band_picker_init(&bp);
        tb376fc_wifi_band_picker_consider(&bp, 0u, 2412u, -25);
        tb376fc_wifi_band_picker_consider(&bp, 1u, 5180u, -36);
        assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_AUTO_5G) == 0u);
        assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_5GHZ) == 1u);

        /* Floor: 5G below -70 dBm (-71 vs -65) -> 2.4G wins in AUTO; if 5G still stronger (-72 vs -78) -> 5G wins */
        tb376fc_wifi_band_picker_init(&bp);
        tb376fc_wifi_band_picker_consider(&bp, 0u, 2437u, -65);
        tb376fc_wifi_band_picker_consider(&bp, 1u, 5745u, -71);
        assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_AUTO_5G) == 0u);
        tb376fc_wifi_band_picker_init(&bp);
        tb376fc_wifi_band_picker_consider(&bp, 0u, 2437u, -78);
        tb376fc_wifi_band_picker_consider(&bp, 1u, 5745u, -72);
        assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_AUTO_5G) == 1u);

        /* Single-band rescan trigger ONLY for explicit band lock missing its band */
        tb376fc_wifi_band_picker_init(&bp);
        tb376fc_wifi_band_picker_consider(&bp, 0u, 2412u, -30);
        assert(!tb376fc_wifi_band_picker_needs_rescan(&bp, TB376FC_WIFI_BAND_PREF_AUTO_5G));
        assert(!tb376fc_wifi_band_picker_needs_rescan(&bp, TB376FC_WIFI_BAND_PREF_2GHZ));
        assert(tb376fc_wifi_band_picker_needs_rescan(&bp, TB376FC_WIFI_BAND_PREF_5GHZ));
        assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_5GHZ) == 0u); /* graceful fallback */

        /* txstress boot-arg clamp, 145s post-wire-2043 gate, 4/10ms pacing & skip TCP:443 when HTTP=200 */
        assert(tb376fc_wifi_txstress_resolve_count(0, 6000u) == 0u);
        assert(tb376fc_wifi_txstress_resolve_count(1, 0u) == 0u);
        assert(tb376fc_wifi_txstress_resolve_count(1, 5500u) == 5500u);
        assert(tb376fc_wifi_txstress_resolve_count(1, 50000u) == TB376FC_WIFI_TXSTRESS_MAX_PKTS);
        assert(TB376FC_WIFI_TXSTRESS_BURST_PKTS == 4u && TB376FC_WIFI_TXSTRESS_PACE_MS == 10u);
        assert(tb376fc_wifi_txstress_wait_ms(0ull) == 145000ull);
        assert(tb376fc_wifi_txstress_wait_ms(87000ull) == 58000ull);
        assert(tb376fc_wifi_txstress_wait_ms(145000ull) == 0ull);
        assert(tb376fc_wifi_txstress_wait_ms(160000ull) == 0ull);
        assert(!tb376fc_wifi_probe_should_try_tcp443(200u));
        assert(tb376fc_wifi_probe_should_try_tcp443(0u));
        assert(tb376fc_wifi_probe_should_try_tcp443(503u));
    }

    /* 2) WMI_VDEV_SET_NSS_CHAIN_PARAMS_CMDID (0x00005021): exact 88 B wire verification */
    uint8_t nssPkt[TB376FC_WIFI_WMI_VDEV_SET_NSS_CHAIN_FRAME_BYTES];
    std::memset(nssPkt, 0xbb, sizeof(nssPkt));
    assert(tb376fc_wifi_build_wmi_vdev_nss_chain_params_2g1x1(2u, 0u, nullptr, sizeof(nssPkt)) == 0u);
    assert(tb376fc_wifi_build_wmi_vdev_nss_chain_params_2g1x1(2u, 0u, nssPkt, sizeof(nssPkt) - 1u) == 0u);
    len = tb376fc_wifi_build_wmi_vdev_nss_chain_params_2g1x1(2u, 0u, nssPkt, sizeof(nssPkt));
    assert(len == 88u);
    assert(nssPkt[0] == 2u && nssPkt[1] == 0x01u);
    assert(tb376fc_wifi_ps_rd_le16(nssPkt + 2u) == 80u);
    assert(tb376fc_wifi_ps_rd_le32(nssPkt + 4u) == 0u);
    assert(tb376fc_wifi_ps_rd_le32(nssPkt + 8u) == 0x00005021u);
    assert(tb376fc_wifi_ps_rd_le32(nssPkt + 12u) == 0x02fb0048u);
    static const uint32_t kNssExp[18] = {
        0u,                          /* vdev_id */
        1u, 1u, 1u, 1u, 1u, 1u,      /* 2G tx/rx/tx_nss/rx_nss/11b/11g = 1x1 */
        2u, 2u, 2u, 2u, 2u,          /* 5G tx/rx/tx_nss/rx_nss/11a = 2x2 */
        0u, 0u, 0u, 0u,              /* disable_rx/tx_mrc_2g/5g = 0 */
        0u, 0u                       /* restart_needed=0, reason=0 */
    };
    for (size_t i = 0u; i < 18u; ++i) {
        assert(tb376fc_wifi_ps_rd_le32(nssPkt + 16u + i * 4u) == kNssExp[i]);
    }

    /* 3) PWR1 telemetry predicate truth table (tb376fc_wifi_get_ps_active backing logic) */
    assert(tb376fc_wifi_ps_is_active_state(0u, TB376FC_WIFI_PS_STATE_SLEEP_DEEP, 1u, 1u, 1u, 0u) == 0u);
    assert(tb376fc_wifi_ps_is_active_state(1u, TB376FC_WIFI_PS_STATE_ACTIVE, 0u, 0u, 0u, 1u) == 0u);
    assert(tb376fc_wifi_ps_is_active_state(1u, TB376FC_WIFI_PS_STATE_SLEEP_WMI, 1u, 0u, 0u, 1u) == 1u);
    assert(tb376fc_wifi_ps_is_active_state(1u, TB376FC_WIFI_PS_STATE_SLEEP_WMI, 0u, 1u, 0u, 1u) == 1u);
    assert(tb376fc_wifi_ps_is_active_state(1u, TB376FC_WIFI_PS_STATE_SLEEP_DEEP, 0u, 1u, 1u, 0u) == 1u);
    assert(tb376fc_wifi_ps_is_active_state(1u, TB376FC_WIFI_PS_STATE_ACTIVE, 0u, 0u, 0u, 0u) == 1u);

    /* 4) Mode 3 DataTracker: blocks on TX / in-flight / RX burst, ignores sparse ARP/mDNS & beacons */
    Tb376fcWifiPsDataTracker tr;
    tb376fc_wifi_ps_data_tracker_init(&tr);
    assert(!tb376fc_wifi_ps_data_tracker_step(nullptr, 1000ull, true, false, 0ull, 0ull, false, 0ull));
    assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 1000ull, false, false, 0ull, 0ull, false, 0ull));
    assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 1499ull, true, false, 0ull, 0ull, false, 0ull));
    assert(tb376fc_wifi_ps_data_tracker_step(&tr, 1500ull, true, false, 0ull, 0ull, false, 0ull));
    /* Single TX holds busy for 500 ms */
    assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 2000ull, true, false, 1ull, 0ull, false, 0ull));
    assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 2100ull, true, false, 1ull, 1ull, false, 0ull));
    assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 2499ull, true, false, 1ull, 1ull, false, 0ull));
    assert(tb376fc_wifi_ps_data_tracker_step(&tr, 2500ull, true, false, 1ull, 1ull, false, 0ull));
    /* Sparse background LAN multicast (<=3 frames / 500 ms) keeps data_idle=true */
    assert(tb376fc_wifi_ps_data_tracker_step(&tr, 2700ull, true, false, 1ull, 1ull, false, 2ull));
    assert(tb376fc_wifi_ps_data_tracker_step(&tr, 2900ull, true, false, 1ull, 1ull, false, 3ull));
    /* Active RX burst (>=4 frames within 500 ms) blocks data_idle for 500 ms */
    assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 3200ull, true, false, 1ull, 1ull, false, 7ull));
    assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 3699ull, true, false, 1ull, 1ull, false, 7ull));
    assert(tb376fc_wifi_ps_data_tracker_step(&tr, 3700ull, true, false, 1ull, 1ull, false, 7ull));
    /* Pending TX queue or WBM2SW0 blocks immediately */
    assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 4000ull, true, true, 1ull, 1ull, false, 7ull));
    assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 4600ull, true, false, 1ull, 1ull, true, 7ull));

    /* 5) Side-by-side Mode 2 vs Mode 3 during conn=1 S2Idle with 100 TU beacons (rings_idle=false, data_idle=true):
     *    - Mode 2 MUST stay in ACTIVE (100% unchanged!)
     *    - Mode 3 MUST enter SLEEP_WMI (WMI AUTO_PS + 200 ms poll, soc_awake=1, ZERO QMI/SMP2P) */
    {
        MockWifiHw hw2, hw3;
        Tb376fcWifiPsOps ops2 = makeMockOps(&hw2);
        Tb376fcWifiPsOps ops3 = makeMockOps(&hw3);
        Tb376fcWifiPsState st2, st3;
        tb376fc_wifi_ps_init(&st2, TB376FC_WIFI_PS_MODE_FULL, 1u);
        tb376fc_wifi_ps_init(&st3, TB376FC_WIFI_PS_MODE_CONN_WMI, 1u);

        Tb376fcWifiPsInput in{};
        in.panel_powered = 0u;
        in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_QUIESCED;
        in.connected = true;
        in.authorized = true;
        in.dhcp_logged = true;
        in.rings_idle = false; /* Simulated continuous 102.4 ms CE2 beacons */
        in.data_idle = true;   /* Zero host TX / RX burst */

        in.now_ms = 10000ull;
        assert(!tb376fc_wifi_ps_step(&st2, &ops2, &in));
        assert(!tb376fc_wifi_ps_step(&st3, &ops3, &in));
        in.now_ms = 11999ull;
        assert(!tb376fc_wifi_ps_step(&st2, &ops2, &in));
        assert(!tb376fc_wifi_ps_step(&st3, &ops3, &in));

        in.now_ms = 12000ull;
        assert(!tb376fc_wifi_ps_step(&st2, &ops2, &in)); /* Mode 2 unchanged: stays ACTIVE */
        assert(tb376fc_wifi_ps_step(&st3, &ops3, &in));  /* Mode 3 enters SLEEP_WMI! */

        assert(st2.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE);
        assert(st2.wmi_ps_active == 0u && hw2.events.empty());
        assert(tb376fc_wifi_ps_poll_interval_ms(&st2, true, true, 0u) == 4u);
        assert(tb376fc_wifi_ps_is_active_state(1u, st2.fsm_state, st2.wmi_ps_active, st2.imps_sleep_active, st2.qmi_ps_active, st2.soc_awake) == 0u);

        assert(st3.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI);
        assert(st3.soc_awake == 1u && st3.wmi_ps_active == 1u && st3.qmi_ps_active == 0u);
        assert(hw3.qmi_ps_modes.empty() && hw3.smp2p_words.empty());
        assert(tb376fc_wifi_ps_poll_interval_ms(&st3, true, true, 0u) == 200u);
        assert(tb376fc_wifi_ps_poll_interval_ms(&st3, true, true, 1u) == 1u);
        assert(tb376fc_wifi_ps_is_active_state(1u, st3.fsm_state, st3.wmi_ps_active, st3.imps_sleep_active, st3.qmi_ps_active, st3.soc_awake) == 1u);

        /* Stay asleep for 30 s: Mode 3 MUST NEVER escalate to SLEEP_DEEP while conn=1 */
        in.now_ms = 42000ull;
        assert(!tb376fc_wifi_ps_step(&st3, &ops3, &in));
        assert(st3.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI);
        assert(st3.soc_awake == 1u && hw3.qmi_ps_modes.empty() && hw3.smp2p_words.empty());

        /* Panel wake: instant exit to ACTIVE (WMI 0x9001=0, PWR1=0, 4 ms poll) */
        in.panel_powered = 1u;
        in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_ACTIVE;
        in.now_ms = 43000ull;
        assert(tb376fc_wifi_ps_step(&st3, &ops3, &in));
        assert(st3.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE && st3.wmi_ps_active == 0u);
        assert(tb376fc_wifi_ps_poll_interval_ms(&st3, true, true, 0u) == 4u);
        assert(tb376fc_wifi_ps_is_active_state(1u, st3.fsm_state, st3.wmi_ps_active, st3.imps_sleep_active, st3.qmi_ps_active, st3.soc_awake) == 0u);

        /* Mode 3 while unassociated (conn=0): MUST still require rings_idle (not data_idle alone)
         * and cleanly enter SLEEP_DEEP when rings_idle=true! */
        in.panel_powered = 0u;
        in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_QUIESCED;
        in.connected = false;
        in.authorized = false;
        in.dhcp_logged = false;
        in.rings_idle = false;
        in.data_idle = true;
        in.now_ms = 50000ull;
        assert(!tb376fc_wifi_ps_step(&st3, &ops3, &in));
        in.now_ms = 53000ull;
        assert(!tb376fc_wifi_ps_step(&st3, &ops3, &in)); /* Blocked by rings_idle=false when conn=0 */
        assert(st3.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE);

        in.rings_idle = true;
        in.now_ms = 54000ull;
        assert(!tb376fc_wifi_ps_step(&st3, &ops3, &in));
        in.now_ms = 56000ull;
        assert(tb376fc_wifi_ps_step(&st3, &ops3, &in));
        assert(st3.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_DEEP);
        assert(st3.soc_awake == 0u && st3.qmi_ps_active == 1u && st3.imps_sleep_active == 1u);
        assert(tb376fc_wifi_ps_poll_interval_ms(&st3, false, false, 0u) == 2000u);
        assert(tb376fc_wifi_ps_is_active_state(1u, st3.fsm_state, st3.wmi_ps_active, st3.imps_sleep_active, st3.qmi_ps_active, st3.soc_awake) == 1u);
        assert(hw3.bus_fault_count == 0u);
    }
}

static void testDstSrngShadowHpAndCookieZeroGuard() {
    /* 1. Shadow HP strictly wins over MMIO HP when shadow_va is mapped (prevents MMIO-ahead-of-DMA race) */
    const uint32_t kRingDwords = 256u * 8u; /* 2048 dwords */
    assert(tb376fc_wifi_dp_dst_srng_select_hp(1, 888u, 896u, 888u, kRingDwords) == 888u);
    assert(tb376fc_wifi_dp_dst_srng_select_hp(1, 896u, 888u, 888u, kRingDwords) == 896u);
    assert(tb376fc_wifi_dp_dst_srng_select_hp(1, 0u, 8u, 2040u, kRingDwords) == 0u);
    /* Invalid / out-of-range / 0xffffffff HP values fail closed to cur_tp_dwords */
    assert(tb376fc_wifi_dp_dst_srng_select_hp(1, UINT32_C(0xffffffff), 896u, 888u, kRingDwords) == 888u);
    assert(tb376fc_wifi_dp_dst_srng_select_hp(1, kRingDwords, 896u, 888u, kRingDwords) == 888u);
    assert(tb376fc_wifi_dp_dst_srng_select_hp(1, 896u, 896u, 888u, 0u) == 888u);
    /* Defensive fallback to MMIO only when shadow_va == nullptr */
    assert(tb376fc_wifi_dp_dst_srng_select_hp(0, 888u, 896u, 888u, kRingDwords) == 896u);
    assert(tb376fc_wifi_dp_dst_srng_select_hp(0, 896u, UINT32_C(0xffffffff), 888u, kRingDwords) == 888u);

    /* 2. Delayed DMA cookie==0 recovery: holds TP without skipping, then consumes cleanly when DMA lands */
    uint32_t retries = 0u;
    for (uint32_t i = 0u; i < 3u; ++i) {
        assert(tb376fc_wifi_dp_txc_decide(0, &retries, TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX) ==
               static_cast<uint32_t>(TB376FC_WIFI_DP_TXC_RETRY_HOLD));
        assert(retries == i + 1u);
    }
    assert(tb376fc_wifi_dp_txc_decide(1, &retries, TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX) ==
           static_cast<uint32_t>(TB376FC_WIFI_DP_TXC_CONSUME_OK));
    assert(retries == 0u);

    /* 3. Bounded 16-poll wedge prevention: 16 holds, 17th skips invalid & resets counter */
    for (uint32_t i = 0u; i < TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX; ++i) {
        assert(tb376fc_wifi_dp_txc_decide(0, &retries, TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX) ==
               static_cast<uint32_t>(TB376FC_WIFI_DP_TXC_RETRY_HOLD));
    }
    assert(retries == TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX);
    assert(tb376fc_wifi_dp_txc_decide(0, &retries, TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX) ==
           static_cast<uint32_t>(TB376FC_WIFI_DP_TXC_SKIP_INVALID));
    assert(retries == 0u);
    /* Null retry_count fails safe to SKIP_INVALID on bad desc and CONSUME_OK on good desc */
    assert(tb376fc_wifi_dp_txc_decide(0, nullptr, TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX) ==
           static_cast<uint32_t>(TB376FC_WIFI_DP_TXC_SKIP_INVALID));
    assert(tb376fc_wifi_dp_txc_decide(1, nullptr, TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX) ==
           static_cast<uint32_t>(TB376FC_WIFI_DP_TXC_CONSUME_OK));
}

static void buildWireRoamEvent40(
    uint8_t out[40],
    uint32_t vdev_id,
    uint32_t reason,
    int32_t rssi,
    uint32_t notif) {
    std::memset(out, 0, 40u);
    /* Exact live-captured WCN7750 wire header:
     * w0=0x00200002 (ep=2, flags=0, pay_len=32 B, total 40 B)
     * w2=0x0000b001 (WMI_ROAM_EVENTID)
     * w3=0x00300018 (tag=0x0030, len=0x0018 = 24 B = 6 x u32) */
    tb376fc_wifi_ps_wr_le32(out + 0u, UINT32_C(0x00200002));
    tb376fc_wifi_ps_wr_le32(out + 4u, UINT32_C(0x00000000));
    tb376fc_wifi_ps_wr_le32(out + 8u, TB376FC_WMI_ROAM_EVENTID);
    tb376fc_wifi_ps_wr_le32(out + 12u, UINT32_C(0x00300018));
    tb376fc_wifi_ps_wr_le32(out + 16u, vdev_id);
    tb376fc_wifi_ps_wr_le32(out + 20u, reason);
    tb376fc_wifi_ps_wr_le32(out + 24u, static_cast<uint32_t>(rssi));
    tb376fc_wifi_ps_wr_le32(out + 28u, notif);
}

static void testWmiRoamEvent0xb001BmissSilentDisconnect() {
    /* 1. Wire-exact 40-byte 0xb001 TLV (tag=0x0030, len=0x0018, vdev=0, reason=2 BMISS, notif=5 DISCONNECT) */
    {
        uint8_t pkt[40];
        buildWireRoamEvent40(pkt, 0u, TB376FC_WMI_ROAM_REASON_BMISS, -86, TB376FC_WMI_ROAM_NOTIF_DISCONNECT);
        assert(pkt[0] == 2u && pkt[1] == 0u && tb376fc_wifi_ps_rd_le16(pkt + 2u) == 32u);
        assert(tb376fc_wifi_ps_rd_le32(pkt + 0u) == UINT32_C(0x00200002));
        assert(tb376fc_wifi_ps_rd_le32(pkt + 8u) == UINT32_C(0x0000b001));
        assert(tb376fc_wifi_ps_rd_le32(pkt + 12u) == UINT32_C(0x00300018));

        uint32_t vdev = 0xffu, reason = 0u, notif = 0u;
        int32_t rssi = 0;
        assert(tb376fc_wifi_ps_parse_wmi_roam_event(pkt, sizeof(pkt), &vdev, &reason, &rssi, &notif));
        assert(vdev == 0u);
        assert(reason == TB376FC_WMI_ROAM_REASON_BMISS);
        assert(rssi == -86);
        assert(notif == TB376FC_WMI_ROAM_NOTIF_DISCONNECT);

        /* notif=5 (WMI_ROAM_NOTIF_DISCONNECT) disconnects immediately on fresh state */
        Tb376fcWifiBmissState st;
        tb376fc_wifi_ps_bmiss_init(&st);
        assert(tb376fc_wifi_ps_bmiss_should_disconnect(&st, reason, notif, 10000ull, 42ull));
        assert(st.streak == TB376FC_WIFI_BMISS_STREAK_THRESH);

        /* HTC credit-trailer variant (flags=0x02, trailer=8 B, pay_len=40 B, total=48 B) */
        uint8_t trailerPkt[48];
        std::memset(trailerPkt, 0, sizeof(trailerPkt));
        std::memcpy(trailerPkt, pkt, sizeof(pkt));
        trailerPkt[1] = 0x02u;
        tb376fc_wifi_ps_wr_le16(trailerPkt + 2u, 40u);
        trailerPkt[4] = 8u;
        vdev = 0xffu; reason = 0u; rssi = 0; notif = 0u;
        assert(tb376fc_wifi_ps_parse_wmi_roam_event(trailerPkt, sizeof(trailerPkt), &vdev, &reason, &rssi, &notif));
        assert(vdev == 0u && reason == 2u && rssi == -86 && notif == 5u);

        /* Minimal 28-byte TLV variant (len=0x0c, no notif field -> notif defaults to 0) */
        uint8_t shortTlv[28];
        std::memset(shortTlv, 0, sizeof(shortTlv));
        shortTlv[0] = 2u;
        tb376fc_wifi_ps_wr_le16(shortTlv + 2u, 20u);
        tb376fc_wifi_ps_wr_le32(shortTlv + 8u, TB376FC_WMI_ROAM_EVENTID);
        tb376fc_wifi_ps_wr_le32(shortTlv + 12u, UINT32_C(0x0030000c));
        tb376fc_wifi_ps_wr_le32(shortTlv + 16u, 0u);
        tb376fc_wifi_ps_wr_le32(shortTlv + 20u, TB376FC_WMI_ROAM_REASON_BMISS);
        tb376fc_wifi_ps_wr_le32(shortTlv + 24u, static_cast<uint32_t>(INT32_C(-79)));
        vdev = 9u; reason = 0u; rssi = 0; notif = 99u;
        assert(tb376fc_wifi_ps_parse_wmi_roam_event(shortTlv, sizeof(shortTlv), &vdev, &reason, &rssi, &notif));
        assert(vdev == 0u && reason == 2u && rssi == -79 && notif == 0u);
    }

    /* 2. 1st BMISS recorded without dropping link; harmless roam hints ignored without clobbering streak;
     *    2nd BMISS within 30 s with unchanged rx_frames triggers teardown + scan eviction + M_LINK_CHANGED(reason=4)
     *    without OTA Deauth TX and without M_DEAUTH_RECEIVED (including SLEEP_WMI exit under wifi-ps=3). */
    {
        uint8_t pkt[40];
        buildWireRoamEvent40(pkt, 0u, TB376FC_WMI_ROAM_REASON_BMISS, -88, 0u);
        uint32_t vdev = 99u, reason = 0u, notif = 99u;
        int32_t rssi = 0;
        assert(tb376fc_wifi_ps_parse_wmi_roam_event(pkt, sizeof(pkt), &vdev, &reason, &rssi, &notif));
        assert(vdev == 0u && reason == TB376FC_WMI_ROAM_REASON_BMISS && rssi == -88 && notif == 0u);

        Tb376fcWifiBmissState st;
        tb376fc_wifi_ps_bmiss_init(&st);

        /* 1st BMISS at t=10000 ms, rx_frames=500 -> recorded (streak=1), does NOT drop link */
        assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&st, reason, notif, 10000ull, 500ull));
        assert(st.streak == 1u && st.first_ms == 10000ull && st.last_rx_frames == 500ull);

        /* Harmless roam hints (BETTER_AP=1, LOW_RSSI=3, SUITABLE_AP=4, HO_FAILED=5) never drop or reset streak */
        assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_BETTER_AP, 0u, 12000ull, 500ull));
        assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_LOW_RSSI, 0u, 13000ull, 500ull));
        assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_SUITABLE_AP, 0u, 14000ull, 500ull));
        assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_HO_FAILED, 0u, 15000ull, 500ull));
        assert(st.streak == 1u && st.first_ms == 10000ull && st.last_rx_frames == 500ull);

        /* 2nd BMISS at t=21000 ms (11 s <= 30 s) with unchanged rx_frames=500 -> triggers disconnect! */
        assert(tb376fc_wifi_ps_bmiss_should_disconnect(&st, reason, notif, 21000ull, 500ull));
        assert(st.streak == 2u);

        /* Exact 30 s boundary (dt == 30000 ms triggers; dt == 30001 ms expires and resets streak to 1) */
        tb376fc_wifi_ps_bmiss_init(&st);
        assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_BMISS, 0u, 10000ull, 900ull));
        assert(tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_BMISS, 0u, 40000ull, 900ull));
        tb376fc_wifi_ps_bmiss_init(&st);
        assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_BMISS, 0u, 10000ull, 900ull));
        assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_BMISS, 0u, 40001ull, 900ull));
        assert(st.streak == 1u && st.first_ms == 40001ull);
        assert(tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_BMISS, 0u, 52000ull, 900ull));

        /* Teardown plan on BMISS: skip OTA Deauth TX, evict prevBssid, NO M_DEAUTH_RECEIVED, reason=4 (INACTIVITY) */
        Tb376fcWifiTeardownPlan tdPlan;
        tb376fc_wifi_ps_plan_teardown(true, true, false, false, 0u, true, &tdPlan);
        assert(!tdPlan.send_ota_deauth);
        assert(tdPlan.evict_scan_bssid);
        assert(!tdPlan.post_deauth_event);
        assert(tdPlan.link_down_reason == TB376FC_WIFI_REASON_INACTIVITY);

        /* Contrast: host-initiated disassoc sends OTA Deauth, does not evict, reason=3 */
        Tb376fcWifiTeardownPlan hostPlan;
        tb376fc_wifi_ps_plan_teardown(true, true, false, false, 0u, false, &hostPlan);
        assert(hostPlan.send_ota_deauth && !hostPlan.evict_scan_bssid && !hostPlan.post_deauth_event &&
               hostPlan.link_down_reason == 3u);

        /* Contrast: AP OTA Deauth skips OTA Deauth TX, does not evict, posts M_DEAUTH_RECEIVED with AP reason */
        Tb376fcWifiTeardownPlan apDeauthPlan;
        tb376fc_wifi_ps_plan_teardown(true, true, false, true, 7u, false, &apDeauthPlan);
        assert(!apDeauthPlan.send_ota_deauth && !apDeauthPlan.evict_scan_bssid && apDeauthPlan.post_deauth_event &&
               apDeauthPlan.link_down_reason == 7u);

        /* Real Tb376fcWifiScanTable eviction + Apple80211 cache sync + M_LINK_CHANGED(down, reason=4) */
        Tb376fcWifiScanTable scanTbl;
        tb376fc_wifi_scan_table_init(&scanTbl);
        const uint8_t macA[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x01};
        const uint8_t prevBssid[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x02};
        const uint8_t macC[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x03};
        const uint8_t zeroMac[6] = {0, 0, 0, 0, 0, 0};
        scanTbl.count = 3u;
        std::memcpy(scanTbl.aps[0].bssid, macA, 6u);
        scanTbl.aps[0].channel = 36u; scanTbl.aps[0].band_5ghz = 1u; scanTbl.aps[0].rssi_dbm = -50;
        std::memcpy(scanTbl.aps[1].bssid, prevBssid, 6u);
        scanTbl.aps[1].channel = 6u; scanTbl.aps[1].band_5ghz = 0u; scanTbl.aps[1].rssi_dbm = -60;
        std::memcpy(scanTbl.aps[2].bssid, macC, 6u);
        scanTbl.aps[2].channel = 149u; scanTbl.aps[2].band_5ghz = 1u; scanTbl.aps[2].rssi_dbm = -65;

        /* Zero BSSID never evicts anything */
        assert(tb376fc_wifi_ps_scan_evict_bssid(
                   scanTbl.aps, &scanTbl.count, TB376FC_WIFI_MAX_SCAN_APS,
                   sizeof(Tb376fcWifiApEntry), offsetof(Tb376fcWifiApEntry, bssid), zeroMac) == 0u);
        assert(scanTbl.count == 3u);

        /* Evict prevBssid -> compacts survivors in-order, zeroes tail, absent from synced A11 cache */
        const uint32_t evicted = tb376fc_wifi_ps_scan_evict_bssid(
            scanTbl.aps, &scanTbl.count, TB376FC_WIFI_MAX_SCAN_APS,
            sizeof(Tb376fcWifiApEntry), offsetof(Tb376fcWifiApEntry, bssid), prevBssid);
        assert(evicted == 1u);
        assert(scanTbl.count == 2u);
        assert(std::memcmp(scanTbl.aps[0].bssid, macA, 6u) == 0 && scanTbl.aps[0].channel == 36u);
        assert(std::memcmp(scanTbl.aps[1].bssid, macC, 6u) == 0 && scanTbl.aps[1].channel == 149u);
        assert(std::memcmp(scanTbl.aps[2].bssid, zeroMac, 6u) == 0 && scanTbl.aps[2].channel == 0u);

        /* Re-evicting already-removed prevBssid is an idempotent no-op */
        assert(tb376fc_wifi_ps_scan_evict_bssid(
                   scanTbl.aps, &scanTbl.count, TB376FC_WIFI_MAX_SCAN_APS,
                   sizeof(Tb376fcWifiApEntry), offsetof(Tb376fcWifiApEntry, bssid), prevBssid) == 0u);
        assert(scanTbl.count == 2u);

        /* Sync evicted scan table into Tb376fcWifiA11State & verify immediate post-BMISS OTA rescan */
        Tb376fcWifiA11State a11;
        const uint8_t staMac[6] = {0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0xee};
        tb376fc_wifi_a11_init(&a11, staMac, nullptr, nullptr);
        Tb376fcWifiA11Ap origAps[3];
        std::memset(origAps, 0, sizeof(origAps));
        std::memcpy(origAps[0].bssid, macA, 6u); origAps[0].channel = 36u; origAps[0].band_5ghz = 1u; origAps[0].rssi_dbm = -50;
        std::memcpy(origAps[1].bssid, prevBssid, 6u); origAps[1].channel = 6u; origAps[1].band_5ghz = 0u; origAps[1].rssi_dbm = -60;
        std::memcpy(origAps[2].bssid, macC, 6u); origAps[2].channel = 149u; origAps[2].band_5ghz = 1u; origAps[2].rssi_dbm = -65;
        tb376fc_wifi_a11_set_aps(&a11, origAps, 3u, 20000ull);
        tb376fc_wifi_a11_complete_assoc(
            &a11, TB376FC_A11_ASSOC_RES_SUCCESS, 0u, &origAps[1],
            TB376FC_A11_AUTH_LOWER_OPEN, TB376FC_A11_AUTH_UPPER_WPA2_PSK, 72u);
        a11.interactive_scan_hint = 0u;
        a11.unassoc_scan_streak = 4u;

        Tb376fcWifiPsScanPacer bmissPacer;
        tb376fc_wifi_ps_scan_pacer_init(&bmissPacer);
        bmissPacer.burst_count = 6u;
        bmissPacer.last_done_ms = 20900ull;

        Tb376fcWifiA11Ap a11Aps[2];
        std::memset(a11Aps, 0, sizeof(a11Aps));
        for (uint32_t i = 0u; i < scanTbl.count; ++i) {
            std::memcpy(a11Aps[i].bssid, scanTbl.aps[i].bssid, 6u);
            a11Aps[i].channel = scanTbl.aps[i].channel;
            a11Aps[i].band_5ghz = scanTbl.aps[i].band_5ghz;
            a11Aps[i].rssi_dbm = scanTbl.aps[i].rssi_dbm;
        }
        /* Cache-only eviction sync MUST NOT stamp last_hw_scan_ms = 21000ms */
        tb376fc_wifi_a11_set_aps_ex(&a11, a11Aps, scanTbl.count, 21000ull, 0u);
        assert(a11.ap_count == 2u);
        assert(a11.last_hw_scan_ms == 0ull);
        assert(std::memcmp(a11.aps[0].bssid, macA, 6u) == 0);
        assert(std::memcmp(a11.aps[1].bssid, macC, 6u) == 0);

        /* Awake markDisconnectedToA11 path: disconnect + interactive hint + scan pacer reset */
        tb376fc_wifi_a11_mark_disconnected(&a11);
        tb376fc_wifi_a11_note_interactive_scan(&a11, 1u);
        tb376fc_wifi_ps_scan_pacer_reset_interactive(&bmissPacer, 21000ull);
        assert(a11.associated == 0u && a11.state == TB376FC_A11_S_INIT);
        assert(a11.interactive_scan_hint == 1u && a11.unassoc_scan_streak == 0u);
        assert(bmissPacer.burst_count == 0u && bmissPacer.last_done_ms == 0ull);

        /* Immediate post-BMISS wifid SET IOC_10 (+50ms): MUST trigger interactive HW rescan + fast 45ms pacer */
        uint8_t sreq[TB376FC_A11_SCAN_REQ_BYTES];
        std::memset(sreq, 0, sizeof(sreq));
        uint32_t slen = sizeof(sreq);
        int32_t sval = 0;
        uint32_t sact = 0u;
        assert(tb376fc_wifi_a11_handle_ioctl(
            &a11, 1, TB376FC_A11_IOC_SCAN_REQ, &sval, sreq, &slen, sizeof(sreq), 21050ull, &sact) == 0);
        assert((sact & TB376FC_A11_ACT_START_HW_SCAN) != 0u);
        assert((sact & TB376FC_A11_ACT_HW_SCAN_INTERACTIVE) != 0u);
        uint64_t readyAt = 0ull;
        assert(!tb376fc_wifi_ps_scan_pacer_on_req_ex(
            &bmissPacer, TB376FC_WIFI_PS_MODE_FULL, false, false, a11.ap_count, 21050ull, &readyAt));
        assert(readyAt == 21050ull + TB376FC_WIFI_PS_SCAN_DONE_FAST_MS);

        /* S2Idle invariant: while asleep, HW scan remains suppressed and pacer still defers by 20s */
        assert(!tb376fc_wifi_ps_should_queue_hw_scan(true, false, false));
        Tb376fcWifiPsScanPacer sleepPacer;
        tb376fc_wifi_ps_scan_pacer_init(&sleepPacer);
        uint64_t sleepReadyAt = 0ull;
        assert(!tb376fc_wifi_ps_scan_pacer_on_req_ex(
            &sleepPacer, TB376FC_WIFI_PS_MODE_FULL, true, false, a11.ap_count, 21050ull, &sleepReadyAt));
        assert(sleepReadyAt == 21050ull + TB376FC_WIFI_PS_SCAN_DONE_SLEEP_DEFER_MS);

        uint8_t linkDown[TB376FC_A11_LINK_CHANGED_BYTES];
        tb376fc_wifi_a11_encode_link_changed(1u, -90, -95, tdPlan.link_down_reason, linkDown);
        assert(linkDown[0x00] == 1u);
        assert(static_cast<int32_t>(tb376fc_wifi_ps_rd_le32(linkDown + 0x04u)) == -90);
        assert(static_cast<int16_t>(tb376fc_wifi_ps_rd_le16(linkDown + 0x08u)) == 5);
        assert(static_cast<int16_t>(tb376fc_wifi_ps_rd_le16(linkDown + 0x0au)) == -95);
        assert(tb376fc_wifi_ps_rd_le32(linkDown + 0x14u) == TB376FC_WIFI_REASON_INACTIVITY);

        /* Verify wifi-ps=3 SLEEP_WMI cleanly exits sleep when BMISS triggers pending_cmd / exit_sleep */
        MockWifiHw hw3;
        Tb376fcWifiPsOps ops3 = makeMockOps(&hw3);
        Tb376fcWifiPsState ps3;
        tb376fc_wifi_ps_init(&ps3, TB376FC_WIFI_PS_MODE_CONN_WMI, 1u);
        Tb376fcWifiPsInput in{};
        in.panel_powered = 0u;
        in.s2idle_state = TB376FC_WIFI_PS_S2IDLE_QUIESCED;
        in.connected = true;
        in.authorized = true;
        in.dhcp_logged = true;
        in.data_idle = true;
        in.now_ms = 10000ull;
        assert(!tb376fc_wifi_ps_step(&ps3, &ops3, &in));
        in.now_ms = 12000ull;
        assert(tb376fc_wifi_ps_step(&ps3, &ops3, &in));
        assert(ps3.fsm_state == TB376FC_WIFI_PS_STATE_SLEEP_WMI && ps3.wmi_ps_active == 1u && ps3.soc_awake == 1u);
        assert(tb376fc_wifi_ps_exit_sleep(&ps3, &ops3));
        assert(ps3.fsm_state == TB376FC_WIFI_PS_STATE_ACTIVE && ps3.wmi_ps_active == 0u);
        tb376fc_wifi_ps_on_disconnect(&ps3);
        assert(hw3.bus_fault_count == 0u);
    }

    /* 3. rx_frames advancing between BMISS events resets the streak (zero spurious drop) */
    {
        Tb376fcWifiBmissState st;
        tb376fc_wifi_ps_bmiss_init(&st);
        assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_BMISS, 0u, 10000ull, 100ull));
        assert(st.streak == 1u && st.first_ms == 10000ull && st.last_rx_frames == 100ull);
        /* Traffic still flowing (+1 RX frame) -> resets streak back to 1 instead of disconnecting */
        assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_BMISS, 0u, 18000ull, 101ull));
        assert(st.streak == 1u && st.first_ms == 18000ull && st.last_rx_frames == 101ull);
        assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_BMISS, 0u, 27000ull, 109ull));
        assert(st.streak == 1u && st.first_ms == 27000ull && st.last_rx_frames == 109ull);
        /* Now traffic genuinely stops (rx_frames stays 109) -> next BMISS within 30 s disconnects */
        assert(tb376fc_wifi_ps_bmiss_should_disconnect(&st, TB376FC_WMI_ROAM_REASON_BMISS, 0u, 36000ull, 109ull));
        assert(st.streak == 2u);
    }

    /* 4. reason=7 (WMI_ROAM_REASON_DEAUTH) disconnects immediately on first event */
    {
        uint8_t pkt[40];
        buildWireRoamEvent40(pkt, 0u, TB376FC_WMI_ROAM_REASON_DEAUTH, -72, 0u);
        uint32_t vdev = 9u, reason = 0u, notif = 9u;
        int32_t rssi = 0;
        assert(tb376fc_wifi_ps_parse_wmi_roam_event(pkt, sizeof(pkt), &vdev, &reason, &rssi, &notif));
        assert(vdev == 0u && reason == TB376FC_WMI_ROAM_REASON_DEAUTH && rssi == -72 && notif == 0u);
        Tb376fcWifiBmissState st;
        tb376fc_wifi_ps_bmiss_init(&st);
        assert(tb376fc_wifi_ps_bmiss_should_disconnect(&st, reason, notif, 50000ull, 777ull));
        assert(st.streak == TB376FC_WIFI_BMISS_STREAK_THRESH);
    }

    /* 5. Malformed, short, bad-tag, bad-evid, overflowed-trailer, NULL, and wrong-vdev 0xb001 frames safely ignored */
    {
        uint8_t pkt[40];
        uint32_t vdev = 0u, reason = 0u, notif = 0u;
        int32_t rssi = 0;

        assert(!tb376fc_wifi_ps_parse_wmi_roam_event(nullptr, 40u, &vdev, &reason, &rssi, &notif));
        buildWireRoamEvent40(pkt, 0u, TB376FC_WMI_ROAM_REASON_BMISS, -80, 0u);

        /* Truncated packet shorter than 12 B or shorter than 8 + pay_len */
        assert(!tb376fc_wifi_ps_parse_wmi_roam_event(pkt, 11u, &vdev, &reason, &rssi, &notif));
        assert(!tb376fc_wifi_ps_parse_wmi_roam_event(pkt, 39u, &vdev, &reason, &rssi, &notif));

        /* Trailer larger than pay_len or leaving < 20 B payload */
        pkt[1] = 0x02u;
        pkt[4] = 33u; /* > pay_len=32 */
        assert(!tb376fc_wifi_ps_parse_wmi_roam_event(pkt, sizeof(pkt), &vdev, &reason, &rssi, &notif));
        pkt[4] = 16u; /* leaves pay_len=16 < 20 */
        assert(!tb376fc_wifi_ps_parse_wmi_roam_event(pkt, sizeof(pkt), &vdev, &reason, &rssi, &notif));

        /* Wrong WMI event ID */
        buildWireRoamEvent40(pkt, 0u, TB376FC_WMI_ROAM_REASON_BMISS, -80, 0u);
        tb376fc_wifi_ps_wr_le32(pkt + 8u, UINT32_C(0x0000b002));
        assert(!tb376fc_wifi_ps_parse_wmi_roam_event(pkt, sizeof(pkt), &vdev, &reason, &rssi, &notif));

        /* Wrong TLV tag */
        buildWireRoamEvent40(pkt, 0u, TB376FC_WMI_ROAM_REASON_BMISS, -80, 0u);
        tb376fc_wifi_ps_wr_le32(pkt + 12u, UINT32_C(0x00310018));
        assert(!tb376fc_wifi_ps_parse_wmi_roam_event(pkt, sizeof(pkt), &vdev, &reason, &rssi, &notif));

        /* TLV len too short (< 0x0c) */
        buildWireRoamEvent40(pkt, 0u, TB376FC_WMI_ROAM_REASON_BMISS, -80, 0u);
        tb376fc_wifi_ps_wr_le32(pkt + 12u, UINT32_C(0x00300008));
        assert(!tb376fc_wifi_ps_parse_wmi_roam_event(pkt, sizeof(pkt), &vdev, &reason, &rssi, &notif));

        /* TLV len exceeds remaining tlv_len (0x1c = 28 -> 4 + 28 = 32 > 28) */
        buildWireRoamEvent40(pkt, 0u, TB376FC_WMI_ROAM_REASON_BMISS, -80, 0u);
        tb376fc_wifi_ps_wr_le32(pkt + 12u, UINT32_C(0x0030001c));
        assert(!tb376fc_wifi_ps_parse_wmi_roam_event(pkt, sizeof(pkt), &vdev, &reason, &rssi, &notif));

        /* Wrong vdev_id (vdev_id=1 != STA vdev 0): parses vdev_id=1 so runtime vdev==0 gate ignores it */
        buildWireRoamEvent40(pkt, 1u, TB376FC_WMI_ROAM_REASON_DEAUTH, -70, TB376FC_WMI_ROAM_NOTIF_DISCONNECT);
        assert(tb376fc_wifi_ps_parse_wmi_roam_event(pkt, sizeof(pkt), &vdev, &reason, &rssi, &notif));
        assert(vdev == 1u);
        Tb376fcWifiBmissState st;
        tb376fc_wifi_ps_bmiss_init(&st);
        bool triggered = false;
        if (vdev == 0u) {
            triggered = tb376fc_wifi_ps_bmiss_should_disconnect(&st, reason, notif, 60000ull, 100ull);
        }
        assert(!triggered && st.streak == 0u);

        /* Null state pointer fails closed */
        assert(!tb376fc_wifi_ps_bmiss_should_disconnect(
            nullptr, TB376FC_WMI_ROAM_REASON_DEAUTH, TB376FC_WMI_ROAM_NOTIF_DISCONNECT, 60000ull, 100ull));
    }
}

void testS2IdleHeartbeatLogFilter() {
    Tb376fcWifiHbFilter flt;
    tb376fc_wifi_hb_filter_init(&flt);

    Tb376fcWifiHbSnapshot awakeSnap{};
    awakeSnap.sk_bits = 0x2u;
    awakeSnap.fsm_state = 0u;
    awakeSnap.soc_awake = 1u;

    /* Awake always logs on every 10 s tick */
    assert(tb376fc_wifi_hb_should_log(&flt, &awakeSnap, false, false, false, 10000ull));
    assert(tb376fc_wifi_hb_should_log(&flt, &awakeSnap, false, false, false, 20000ull));

    /* Entering S2Idle (state change 0 -> 2) logs ONCE to confirm sleep entry */
    Tb376fcWifiHbSnapshot sleepSnap = awakeSnap;
    sleepSnap.fsm_state = 2u;
    sleepSnap.soc_awake = 0u;
    sleepSnap.qmi_ps_active = 1u;
    assert(tb376fc_wifi_hb_should_log(&flt, &sleepSnap, true, false, false, 30000ull));

    /* Clean prod S2Idle (standby-log=0): 0 heartbeat chatter even across hours */
    assert(!tb376fc_wifi_hb_should_log(&flt, &sleepSnap, true, false, false, 40000ull));
    assert(!tb376fc_wifi_hb_should_log(&flt, &sleepSnap, true, false, false, 90000ull));
    assert(!tb376fc_wifi_hb_should_log(&flt, &sleepSnap, true, false, false, 3600000ull));

    /* Clean S2Idle with standby-log=1: throttled to >= 60 s */
    tb376fc_wifi_hb_filter_init(&flt);
    assert(tb376fc_wifi_hb_should_log(&flt, &sleepSnap, true, false, true, 30000ull));
    assert(!tb376fc_wifi_hb_should_log(&flt, &sleepSnap, true, false, true, 40000ull));
    assert(!tb376fc_wifi_hb_should_log(&flt, &sleepSnap, true, false, true, 80000ull));
    assert(tb376fc_wifi_hb_should_log(&flt, &sleepSnap, true, false, true, 90000ull));
    assert(!tb376fc_wifi_hb_should_log(&flt, &sleepSnap, true, false, true, 100000ull));
    assert(tb376fc_wifi_hb_should_log(&flt, &sleepSnap, true, false, true, 150000ull));

    /* Fault / fatal or state transition in S2Idle ALWAYS logs immediately */
    Tb376fcWifiHbSnapshot fatalSnap = sleepSnap;
    fatalSnap.fatal_seen = 1u;
    assert(tb376fc_wifi_hb_should_log(&flt, &fatalSnap, true, true, false, 160000ull));
    assert(tb376fc_wifi_hb_should_log(&flt, &fatalSnap, true, true, false, 170000ull));

    /* State transition back to awake / tx_err change logs immediately */
    Tb376fcWifiHbSnapshot txErrSnap = sleepSnap;
    txErrSnap.tx_err = 1ull;
    tb376fc_wifi_hb_filter_init(&flt);
    assert(tb376fc_wifi_hb_should_log(&flt, &sleepSnap, true, false, false, 30000ull));
    assert(tb376fc_wifi_hb_should_log(&flt, &txErrSnap, true, false, false, 40000ull));
    assert(!tb376fc_wifi_hb_should_log(&flt, &txErrSnap, true, false, false, 50000ull));

    /* Null arguments fail closed */
    assert(!tb376fc_wifi_hb_should_log(nullptr, &sleepSnap, false, false, true, 10000ull));
    assert(!tb376fc_wifi_hb_should_log(&flt, nullptr, false, false, true, 10000ull));
}

struct MockCeSeg {
    bool    present;
    bool    gather;
    size_t  len;
    uint8_t fill;
};

struct MockCeStream {
    const MockCeSeg *segs;
    size_t           count;
    size_t           idx;
    uint32_t         delays;
    uint32_t         drops;
};

Tb376fcWifiCeSegStatus mockCeReapSeg(
    void *ctx, uint8_t *out_buf, size_t out_cap, size_t *out_len, bool *out_gather) {
    MockCeStream *s = static_cast<MockCeStream *>(ctx);
    if (out_len) *out_len = 0u;
    if (out_gather) *out_gather = false;
    if (s->idx >= s->count) {
        return TB376FC_WIFI_CE_SEG_EMPTY;
    }
    const MockCeSeg &seg = s->segs[s->idx++];
    if (!seg.present) {
        return TB376FC_WIFI_CE_SEG_EMPTY;
    }
    if (out_gather) *out_gather = seg.gather;
    if (out_buf != nullptr && seg.len > 0u && seg.len <= out_cap) {
        std::memset(out_buf, seg.fill, seg.len);
        if (out_len) *out_len = seg.len;
        return TB376FC_WIFI_CE_SEG_OK;
    }
    ++s->drops;
    return TB376FC_WIFI_CE_SEG_DROPPED;
}

void mockCeDelay(void *ctx) {
    MockCeStream *s = static_cast<MockCeStream *>(ctx);
    ++s->delays;
}

void testTxcSkipTeardownEapolDeauthAndCeGather() {
    /* 1) WBM2SW0 TXC-SKIP accounting & anti-underflow + PS unblock */
    {
        uint8_t inFlight[128];
        std::memset(inFlight, 0, sizeof(inFlight));
        uint64_t txSub = 5ull, txComp = 4ull, txAck = 4ull, txErr = 0ull;

        /* 1a) TXC-SKIP with cookie==0 while 1 TX in flight increments tx_err & unblocks PS */
        inFlight[9] = 1u;
        tb376fc_wifi_dp_txc_account(
            TB376FC_WIFI_DP_TXC_SKIP_INVALID, 0u, 0u, 0u,
            inFlight, 128u, txSub, &txComp, &txAck, &txErr);
        assert(txComp == 5ull && txAck == 4ull && txErr == 1ull);

        /* 1b) Extra TXC-SKIP when already idle (comp == sub) NEVER exceeds tx_submitted (no underflow!) */
        tb376fc_wifi_dp_txc_account(
            TB376FC_WIFI_DP_TXC_SKIP_INVALID, 0u, 0u, 0u,
            inFlight, 128u, txSub, &txComp, &txAck, &txErr);
        assert(txComp == 5ull && txErr == 2ull);

        /* 1c) Out-of-range cookie (> 128) on TXC-SKIP never touches OOB and never exceeds tx_submitted */
        tb376fc_wifi_dp_txc_account(
            TB376FC_WIFI_DP_TXC_SKIP_INVALID, 999u, 0u, 0u,
            inFlight, 128u, txSub, &txComp, &txAck, &txErr);
        assert(txComp == 5ull && txErr == 3ull);

        /* 1d) Valid in-flight cookie on TXC-SKIP clears that exact slot, bumps tx_err & tx_completed */
        txSub = 6ull;
        inFlight[11] = 1u;
        tb376fc_wifi_dp_txc_account(
            TB376FC_WIFI_DP_TXC_SKIP_INVALID, 12u, 0u, 0u,
            inFlight, 128u, txSub, &txComp, &txAck, &txErr);
        assert(inFlight[11] == 0u && txComp == 6ull && txErr == 4ull);

        /* 1e) Valid non-in-flight cookie on TXC-SKIP does NOT steal completion from another in-flight slot */
        txSub = 7ull;
        inFlight[14] = 1u;
        tb376fc_wifi_dp_txc_account(
            TB376FC_WIFI_DP_TXC_SKIP_INVALID, 12u, 0u, 0u,
            inFlight, 128u, txSub, &txComp, &txAck, &txErr);
        assert(inFlight[14] == 1u && txComp == 6ull && txErr == 5ull);

        /* 1f) Duplicate CONSUME_OK on an already-cleared slot does NOT over-increment tx_completed */
        tb376fc_wifi_dp_txc_account(
            TB376FC_WIFI_DP_TXC_CONSUME_OK, 12u, 0u, 0u,
            inFlight, 128u, txSub, &txComp, &txAck, &txErr);
        assert(txComp == 6ull && inFlight[14] == 1u);

        /* Completing the real in-flight slot 14 (cookie 15) finishes cleanly */
        tb376fc_wifi_dp_txc_account(
            TB376FC_WIFI_DP_TXC_CONSUME_OK, 15u, 0u, 0u,
            inFlight, 128u, txSub, &txComp, &txAck, &txErr);
        assert(inFlight[14] == 0u && txComp == 7ull);
    }

    /* 2) Teardown reconciliation unblocks S2Idle Wi-Fi PS data tracker */
    {
        uint8_t inFlight[128];
        std::memset(inFlight, 0, sizeof(inFlight));
        inFlight[3] = 1u;
        inFlight[42] = 1u;
        inFlight[127] = 1u;
        uint64_t txSub = 50ull, txComp = 47ull;

        Tb376fcWifiPsDataTracker tr;
        tb376fc_wifi_ps_data_tracker_init(&tr);
        /* Before teardown reconciliation: txSub > txComp permanently blocks PS idle! */
        assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 1000ull, true, false, txSub, txComp, false, 0ull));
        assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 10000ull, true, false, txSub, txComp, false, 0ull));

        /* After teardown reconciliation: stale slots cleared & txComp == txSub -> PS idle unlocks! */
        const uint32_t cleared = tb376fc_wifi_dp_tx_reconcile_teardown(inFlight, 128u, txSub, &txComp);
        assert(cleared == 3u && txComp == 50ull);
        assert(inFlight[3] == 0u && inFlight[42] == 0u && inFlight[127] == 0u);
        assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 10100ull, true, false, txSub, txComp, false, 0ull));
        assert(tb376fc_wifi_ps_data_tracker_step(
            &tr, 10000ull + TB376FC_WIFI_PS_DATA_QUIESCE_MS, true, false, txSub, txComp, false, 0ull));
    }

    /* 3) GTK rekey / EAPOL M4 per-cookie completion wait & send-failure install abort */
    {
        uint8_t inFlight[128];
        std::memset(inFlight, 0, sizeof(inFlight));
        uint64_t txSub = 20ull, txComp = 18ull, txAck = 18ull, txErr = 0ull;

        /* Unrelated data TX (cookie 4) + EAPOL Group M2 (cookie 7) both in flight */
        inFlight[3] = 1u;
        inFlight[6] = 1u;
        const uint32_t eapolCookie = 7u;
        assert(tb376fc_wifi_eapol_tx_should_install_keys(true, eapolCookie));
        assert(!tb376fc_wifi_eapol_tx_should_install_keys(true, 0u));   /* ring-full -> MUST abort key install! */
        assert(tb376fc_wifi_eapol_tx_should_install_keys(false, 0u));   /* no TX required -> ok */
        assert(!tb376fc_wifi_dp_tx_cookie_completed(inFlight, 128u, 0u));
        assert(!tb376fc_wifi_dp_tx_cookie_completed(inFlight, 128u, 129u));
        assert(!tb376fc_wifi_dp_tx_cookie_completed(inFlight, 128u, eapolCookie));

        /* Unrelated data packet (cookie 4) completes first: global txComp advances, but eapolCookie is STILL in flight! */
        tb376fc_wifi_dp_txc_account(
            TB376FC_WIFI_DP_TXC_CONSUME_OK, 4u, 0u, 0u,
            inFlight, 128u, txSub, &txComp, &txAck, &txErr);
        assert(txComp == 19ull);
        assert(!tb376fc_wifi_dp_tx_cookie_completed(inFlight, 128u, eapolCookie));

        /* EAPOL Group M2 (cookie 7) completes -> now cookie_completed returns true! */
        tb376fc_wifi_dp_txc_account(
            TB376FC_WIFI_DP_TXC_CONSUME_OK, eapolCookie, 0u, 0u,
            inFlight, 128u, txSub, &txComp, &txAck, &txErr);
        assert(txComp == 20ull);
        assert(tb376fc_wifi_dp_tx_cookie_completed(inFlight, 128u, eapolCookie));
    }

    /* 4) WPA2 4-way Deauth/Disassoc RX gate before connected==true + PMF interaction */
    {
        assert(!tb376fc_wifi_mgmt_deauth_rx_active(false, false));
        assert(tb376fc_wifi_mgmt_deauth_rx_active(false, true));  /* active 4-way handshake */
        assert(tb376fc_wifi_mgmt_deauth_rx_active(true, false));
        assert(tb376fc_wifi_mgmt_deauth_rx_active(true, true));

        uint8_t deauth[26];
        std::memset(deauth, 0, sizeof(deauth));
        deauth[0] = 0xc0u; /* Deauth */
        deauth[1] = 0x00u; /* Unprotected */
        deauth[4] = 0x02u; /* Unicast STA MAC */
        /* Pre-auth (during 4-way): allowed even when pmf_en=true */
        assert(tb376fc_wcn_pmf_mgmt_deauth_allowed(deauth, sizeof(deauth), 0u, true, false));
        /* Post-auth (PTK installed): unprotected deauth still strictly dropped under PMF */
        assert(!tb376fc_wcn_pmf_mgmt_deauth_allowed(deauth, sizeof(deauth), 0u, true, true));
    }

    /* 5) CE gather RX reassembly: oversized continuation drains tail & preserves next event */
    {
        /* 5a) Valid 2-seg gather (100B + 50B) into 200B buffer */
        const MockCeSeg validSegs[] = {
            { true, true,  100u, 0x11u },
            { true, false,  50u, 0x22u },
        };
        MockCeStream st{ validSegs, 2u, 0u, 0u, 0u };
        uint8_t buf[200];
        size_t len = 999u;
        assert(tb376fc_wifi_ce_reassemble_one(mockCeReapSeg, mockCeDelay, &st, buf, sizeof(buf), &len, 10u));
        assert(len == 150u && buf[0] == 0x11u && buf[99] == 0x11u && buf[100] == 0x22u && buf[149] == 0x22u);
        assert(st.idx == 2u && st.drops == 0u);

        /* 5b) Oversized continuation (120B + 100B[gather] + 40B[end] into 200B), followed by valid 60B WMI event */
        const MockCeSeg overflowSegs[] = {
            { true, true,  120u, 0xAAu },
            { true, true,  100u, 0xBBu }, /* > remaining 80B -> DROPPED, gather still true */
            { true, false,  40u, 0xCCu }, /* tail drained & dropped */
            { true, false,  60u, 0x55u }, /* next unrelated WMI event MUST stay intact! */
        };
        MockCeStream st2{ overflowSegs, 4u, 0u, 0u, 0u };
        len = 999u;
        assert(!tb376fc_wifi_ce_reassemble_one(mockCeReapSeg, mockCeDelay, &st2, buf, sizeof(buf), &len, 10u));
        assert(len == 0u && st2.idx == 3u && st2.drops == 2u);
        /* Next call cleanly receives the 60B WMI event untouched */
        assert(tb376fc_wifi_ce_reassemble_one(mockCeReapSeg, mockCeDelay, &st2, buf, sizeof(buf), &len, 10u));
        assert(len == 60u && buf[0] == 0x55u && buf[59] == 0x55u && st2.idx == 4u);

        /* 5c) First segment oversized with gather=true drains tail and preserves next event */
        const MockCeSeg firstDropSegs[] = {
            { true, true,  250u, 0xDDu }, /* > 200B cap */
            { true, false,  30u, 0xEEu }, /* tail drained */
            { true, false,  44u, 0x77u }, /* next event intact */
        };
        MockCeStream st3{ firstDropSegs, 3u, 0u, 0u, 0u };
        assert(!tb376fc_wifi_ce_reassemble_one(mockCeReapSeg, mockCeDelay, &st3, buf, sizeof(buf), &len, 10u));
        assert(len == 0u && st3.idx == 2u && st3.drops == 2u);
        assert(tb376fc_wifi_ce_reassemble_one(mockCeReapSeg, mockCeDelay, &st3, buf, sizeof(buf), &len, 10u));
        assert(len == 44u && buf[0] == 0x77u && buf[43] == 0x77u);

        /* 5d) First segment fills out_cap exactly with gather=true -> continuation drops whole frame */
        const MockCeSeg exactFillSegs[] = {
            { true, true,  200u, 0x33u },
            { true, false,  16u, 0x44u },
            { true, false,  28u, 0x88u },
        };
        MockCeStream st4{ exactFillSegs, 3u, 0u, 0u, 0u };
        assert(!tb376fc_wifi_ce_reassemble_one(mockCeReapSeg, mockCeDelay, &st4, buf, sizeof(buf), &len, 10u));
        assert(len == 0u && st4.idx == 2u);
        assert(tb376fc_wifi_ce_reassemble_one(mockCeReapSeg, mockCeDelay, &st4, buf, sizeof(buf), &len, 10u));
        assert(len == 28u && buf[0] == 0x88u);

        /* 5e) Missing continuation times out -> discards truncated half-frame instead of returning true */
        const MockCeSeg truncSegs[] = {
            { true, true,   80u, 0x99u },
            { false, false,  0u, 0x00u },
            { false, false,  0u, 0x00u },
        };
        MockCeStream st5{ truncSegs, 3u, 0u, 0u, 0u };
        assert(!tb376fc_wifi_ce_reassemble_one(mockCeReapSeg, mockCeDelay, &st5, buf, sizeof(buf), &len, 3u));
        assert(len == 0u && st5.delays == 3u);
    }

    /* 6) S2Idle evpipe tx ev=10 (M_SCAN_DONE) log suppressor */
    assert(!tb376fc_wifi_ps_should_log_evpipe_tx(TB376FC_WIFI_PS_EV_SCAN_DONE, 1u, true, true));
    assert(!tb376fc_wifi_ps_should_log_evpipe_tx(TB376FC_WIFI_PS_EV_SCAN_DONE, 0u, true, true));
    assert(tb376fc_wifi_ps_should_log_evpipe_tx(TB376FC_WIFI_PS_EV_SCAN_DONE, 1u, true, false));
    assert(tb376fc_wifi_ps_should_log_evpipe_tx(TB376FC_WIFI_PS_EV_SCAN_DONE, 0u, true, false));
    assert(tb376fc_wifi_ps_should_log_evpipe_tx(2u /* M_ASSOC_DONE */, 1u, true, true));
    assert(tb376fc_wifi_ps_should_log_evpipe_tx(1u /* M_POWER_CHANGED */, 0u, true, true));
    assert(!tb376fc_wifi_ps_should_log_evpipe_tx(5u, 0u, false, false));
    assert(tb376fc_wifi_ps_should_log_evpipe_tx(5u, 1u, false, true));
}

static void testUnassocBgScanTouchDeferral() {
    Tb376fcWifiPsTouchGate gate;
    std::memset(&gate, 0, sizeof(gate));

    /* 1) Initial sample with pre-existing seq=42 and 0 active fingers MUST NOT false-trigger */
    assert(!tb376fc_wifi_ps_touch_gate_sample(&gate, 42u, 0u, 10000ull));
    assert(gate.initialized == 1u && gate.last_touch_seq == 42u && gate.last_touch_ms == 0ull);

    /* Unassociated BG rescan proceeds immediately when touch is idle */
    uint64_t afterMs = 10000ull;
    assert(!tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
        &gate, false, false, false, false, 10000ull, &afterMs));
    assert(afterMs == 10000ull && gate.touch_deferred_count == 0u);

    /* 2) Active finger OR seq increment marks touch recent and defers unassociated BG rescan by 5s */
    assert(tb376fc_wifi_ps_touch_gate_sample(&gate, 44u, 1u, 20000ull));
    afterMs = 20000ull;
    assert(tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
        &gate, false, false, false, true, 20000ull, &afterMs));
    assert(afterMs == 20000ull + TB376FC_WIFI_PS_BG_SCAN_TOUCH_DEFER_MS);
    assert(gate.touch_deferred_count == 1u);

    /* Finger lifted at t=20000ms: remains within 2s grace window at t=21999ms -> still deferred */
    assert(tb376fc_wifi_ps_touch_gate_sample(&gate, 44u, 0u, 21999ull));
    afterMs = 21999ull;
    assert(tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
        &gate, false, false, false, true, 21999ull, &afterMs));
    assert(afterMs == 21999ull + TB376FC_WIFI_PS_BG_SCAN_TOUCH_DEFER_MS);
    assert(gate.touch_deferred_count == 2u);

    /* At t=22000ms (exactly 2s after last touch, 0 active fingers) -> grace window expires, scan runs! */
    assert(!tb376fc_wifi_ps_touch_gate_sample(&gate, 44u, 0u, 22000ull));
    afterMs = 22000ull;
    assert(!tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
        &gate, false, false, false, false, 22000ull, &afterMs));
    assert(afterMs == 22000ull && gate.touch_deferred_count == 2u);

    /* 3) NEVER defer foreground (empty cache), associated (roaming), or explicit Settings/interactive scans
     *    even while the user is actively touching the screen! */
    assert(tb376fc_wifi_ps_touch_gate_sample(&gate, 46u, 1u, 30000ull));
    afterMs = 30000ull;
    assert(!tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
        &gate, true /* associated */, false, false, true, 30000ull, &afterMs));
    assert(!tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
        &gate, false, true /* foreground */, false, true, 30000ull, &afterMs));
    assert(!tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
        &gate, false, false, true /* interactive/Settings */, true, 30000ull, &afterMs));
    assert(afterMs == 30000ull && gate.touch_deferred_count == 2u);

    /* 4) Already-further afterMs (e.g. from sleep deferral) is never pulled backward */
    afterMs = 50000ull;
    assert(tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
        &gate, false, false, false, true, 30000ull, &afterMs));
    assert(afterMs == 50000ull && gate.touch_deferred_count == 3u);

    /* 5) Explicit init helper seeds seq cleanly */
    tb376fc_wifi_ps_touch_gate_init(&gate, 99u);
    assert(gate.initialized == 1u && gate.last_touch_seq == 99u && gate.touch_deferred_count == 0u);
    assert(!tb376fc_wifi_ps_touch_gate_sample(&gate, 99u, 0u, 40000ull));
    assert(tb376fc_wifi_ps_touch_gate_sample(&gate, 101u, 0u, 40500ull));
    assert(!tb376fc_wifi_ps_touch_gate_sample(&gate, 101u, 0u, 42500ull));

    /* 6) CAS log-budget consumer: strictly saturates at 0 (never wraps to UINT32_MAX) */
    assert(!tb376fc_wifi_consume_log_budget(nullptr));
    volatile uint32_t budget = 3u;
    assert(tb376fc_wifi_consume_log_budget(&budget) && budget == 2u);
    assert(tb376fc_wifi_consume_log_budget(&budget) && budget == 1u);
    assert(tb376fc_wifi_consume_log_budget(&budget) && budget == 0u);
    assert(!tb376fc_wifi_consume_log_budget(&budget) && budget == 0u);
    assert(!tb376fc_wifi_consume_log_budget(&budget) && budget == 0u);

    /* 7) Associated S2Idle DHCP poll gate: skip 2 Hz ifnet alloc once IPv4 is already logged */
    assert(!tb376fc_wifi_ps_should_poll_dhcp(false, true, false, false, 1000ull, 0ull));
    assert(!tb376fc_wifi_ps_should_poll_dhcp(true, false, false, false, 1000ull, 0ull));
    assert(!tb376fc_wifi_ps_should_poll_dhcp(true, true, true, true, 5000ull, 0ull));
    assert(tb376fc_wifi_ps_should_poll_dhcp(true, true, false, true, 5000ull, 4500ull));
    assert(!tb376fc_wifi_ps_should_poll_dhcp(true, true, true, false, 4999ull, 4500ull));
    assert(tb376fc_wifi_ps_should_poll_dhcp(true, true, true, false, 5000ull, 4500ull));

    /* 8) RX buffer paddr alignment & tail-OOB guard + RXDMA refill ring-full guard */
    uint64_t off = 0ull;
    const uint64_t poolBase = UINT64_C(0x8a0000000);
    const uint64_t rxdmaBytes = 256ull * 2048ull;
    assert(tb376fc_wifi_dp_validate_rx_paddr(poolBase, poolBase, rxdmaBytes, 2048u, 1664u, &off) && off == 0ull);
    assert(tb376fc_wifi_dp_validate_rx_paddr(poolBase + 255ull * 2048ull, poolBase, rxdmaBytes, 2048u, 1664u, &off) &&
           off == 255ull * 2048ull);
    assert(!tb376fc_wifi_dp_validate_rx_paddr(poolBase + 16ull, poolBase, rxdmaBytes, 2048u, 1664u, &off));
    assert(!tb376fc_wifi_dp_validate_rx_paddr(poolBase + rxdmaBytes - 512ull, poolBase, rxdmaBytes, 2048u, 1664u, &off));
    assert(!tb376fc_wifi_dp_validate_rx_paddr(poolBase - 2048ull, poolBase, rxdmaBytes, 2048u, 1664u, &off));
    /* CE pool (unstrided) rejects any offset leaving < 1664 B before pool end */
    assert(tb376fc_wifi_dp_validate_rx_paddr(poolBase + 4096ull - 1664ull, poolBase, 4096ull, 0u, 1664u, &off) &&
           off == 4096ull - 1664ull);
    assert(!tb376fc_wifi_dp_validate_rx_paddr(poolBase + 4096ull - 1663ull, poolBase, 4096ull, 0u, 1664u, &off));
    /* RXDMA refill ring-full check (2 words per entry) */
    assert(!tb376fc_wifi_rxdma_can_replenish(255u, 0u, 256u));   /* full at init: next_hp(0) == tp(0) */
    assert(tb376fc_wifi_rxdma_can_replenish(255u, 2u, 256u));    /* FW consumed 1 desc -> tp_idx=1 */
    assert(!tb376fc_wifi_rxdma_can_replenish(10u, 22u, 256u));   /* next_hp(11) == tp_idx(11) -> full */
    assert(tb376fc_wifi_rxdma_can_replenish(10u, 24u, 256u));    /* tp_idx=12 -> room available */
    assert(!tb376fc_wifi_rxdma_can_replenish(0u, 0u, 1u));
    assert(!tb376fc_wifi_rxdma_can_replenish(256u, 4u, 256u));
}

}  // namespace

int main() {
    testBootArgParsing();
    testIsAsleepPredicate();
    testWmiAndQmiWireEncoders();
    testEnsureSocAwakeGuardEnforcement();
    testMode0KillSwitch();
    testMode1WmiStaPsAndBackoff();
    testMode2FullQmiAndGuardedSmp2p();
    testApple80211Ioc29_47_103();
    testAssociatedS2IdleRecoveryAndWmiRetries();
    testScanPacerSleep02();
    testInterruptibleWakeAndScanAbortPolish();
    testStep1ForensicsAndSw2Tcl1Cap();
    testCoexModesPwr1AndMode3ConnWmi();
    testDstSrngShadowHpAndCookieZeroGuard();
    testWmiRoamEvent0xb001BmissSilentDisconnect();
    testS2IdleHeartbeatLogFilter();
    testTxcSkipTeardownEapolDeauthAndCeGather();
    testUnassocBgScanTouchDeferral();
    std::printf("[test_wifi_ps] PASS: all 18 suites (bootargs, isAsleep, WMI 0x9001/0x9002/0x29003/0x5021/0xb001, QMI 0x0050, ensureSocAwake guard, =0/=1/=2/=3 S2Idle FSM, PWR1 hook, IOC 29/47/103, assoc WMI retry & deauth/BMISS recovery, SLEEP-02 scan pacer, wake/scan-abort polish, Step1 SW2TCL1 N-1 cap + 30s probe limiter + CRC-32 WFR1 ring, WBM2SW0 shadow-HP & bounded cookie==0 guard, S2Idle HB log filter, TXC-SKIP/teardown reconcile + EAPOL cookie wait + 4-way deauth gate + CE gather drop, unassoc BG scan touch deferral)\n");
    return 0;
}
