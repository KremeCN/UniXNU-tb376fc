/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Strict ISO C11 (-pedantic -Wall -Wextra -Werror) ABI & Smoke Test for Tb376fcWifiPs.h
 */
#include "Tb376fcWifiPs.h"

#include <assert.h>
#include <stdio.h>

int main(void) {
    uint8_t wmi_mode[32];
    uint8_t wmi_param[32];
    uint8_t qmi[32];
    size_t qlen = 0u;
    size_t n = 0u;

    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi=2") == TB376FC_WIFI_PS_MODE_OFF);
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi-ps=1") == TB376FC_WIFI_PS_MODE_WMI_ONLY);
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi-ps=2") == TB376FC_WIFI_PS_MODE_FULL);
    assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-a1-tier=2 tb376fc-wifi-ps=0") == TB376FC_WIFI_PS_MODE_OFF);

    n = tb376fc_wifi_ps_build_wmi_mode(2u, 0u, 1u, wmi_mode, sizeof(wmi_mode));
    assert(n == 24u);
    assert(tb376fc_wifi_ps_rd_le32(wmi_mode + 8u) == UINT32_C(0x00009001));
    assert(tb376fc_wifi_ps_rd_le32(wmi_mode + 12u) == UINT32_C(0x006c0008));

    n = tb376fc_wifi_ps_build_wmi_param(2u, 0u, TB376FC_WIFI_PS_PARAM_INACTIVITY_TIME, 100u, wmi_param, sizeof(wmi_param));
    assert(n == 28u);
    assert(tb376fc_wifi_ps_rd_le32(wmi_param + 8u) == UINT32_C(0x00009002));
    assert(tb376fc_wifi_ps_rd_le32(wmi_param + 12u) == UINT32_C(0x006d000c));
    assert(tb376fc_wifi_ps_rd_le32(wmi_param + 24u) == 100u);

    assert(tb376fc_wifi_ps_encode_qmi_power_save(7u, 1, qmi, sizeof(qmi), &qlen) == 0);
    assert(qlen == 14u);
    assert(tb376fc_wifi_ps_rd_le16(qmi + 3u) == UINT16_C(0x0050));
    assert(qmi[7] == 0x10u);
    assert(tb376fc_wifi_ps_rd_le32(qmi + 10u) == 1u);

    assert(tb376fc_wifi_ps_encode_smp2p_word(1u, TB376FC_WIFI_PS_SMP2P_CMD_WAKE) == UINT32_C(0x00010004));
    assert(tb376fc_wifi_ps_encode_smp2p_word(2u, TB376FC_WIFI_PS_SMP2P_CMD_REL) == UINT32_C(0x00020005));
    assert(tb376fc_wifi_ps_next_smp2p_seq(UINT16_C(0xffff)) == UINT16_C(1));

    {
        Tb376fcWifiPsScanPacer sp;
        uint64_t ready_at = 0ull;
        tb376fc_wifi_ps_scan_pacer_init(&sp);
        assert(!tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, true, 10000ull, &ready_at));
        assert(ready_at == 10000ull + TB376FC_WIFI_PS_SCAN_DONE_SLEEP_DEFER_MS);
        assert(tb376fc_wifi_ps_scan_pacer_on_req(&sp, TB376FC_WIFI_PS_MODE_FULL, true, 11000ull, &ready_at));
        assert(!tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, true, 18000ull));
        assert(tb376fc_wifi_ps_scan_pacer_poll(&sp, TB376FC_WIFI_PS_MODE_FULL, false, 18500ull));
        assert(sp.wake_flushed_count == 1u && sp.coalesced_count == 1u && sp.burst_count == 0u);
        sp.burst_count = TB376FC_WIFI_PS_SCAN_DONE_UNASSOC_BG_THRESH;
        sp.last_done_ms = 20000ull;
        assert(!tb376fc_wifi_ps_scan_pacer_on_req_ex(
            &sp, TB376FC_WIFI_PS_MODE_FULL, false, false, 16u, 20100ull, &ready_at));
        assert(ready_at == 20000ull + TB376FC_WIFI_PS_SCAN_DONE_UNASSOC_BG_MS);
        tb376fc_wifi_ps_scan_pacer_reset_interactive(&sp, 20200ull);
        assert(sp.burst_count == 0u && sp.ready_at_ms == 20245ull && sp.interactive_reset_count == 1u);
        assert(tb376fc_wifi_ps_clamp_bg_rescan_after_ms(42000ull, 20200ull) ==
               20200ull + TB376FC_WIFI_PS_BG_RESCAN_DELAY_MS);
    }

    assert(!tb376fc_wifi_ps_should_wake_svc_on_ioctl(
        (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_DEEP, true, false, true));
    assert(tb376fc_wifi_ps_should_wake_svc_on_ioctl(
        (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_DEEP, true, true, false));
    assert(tb376fc_wifi_ps_should_wake_svc_on_ioctl(
        (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_DEEP, false, false, false));
    assert(!tb376fc_wifi_ps_should_queue_hw_scan(false, false, true));
    assert(tb376fc_wifi_ps_should_queue_hw_scan(false, true, true));
    assert(tb376fc_wifi_ps_should_abort_bg_scan(
        TB376FC_WIFI_PS_MODE_FULL, 0u, TB376FC_WIFI_PS_S2IDLE_QUIESCED, true, false));
    assert(!tb376fc_wifi_ps_should_abort_bg_scan(
        TB376FC_WIFI_PS_MODE_OFF, 0u, TB376FC_WIFI_PS_S2IDLE_QUIESCED, true, false));

    /* Deep-sleep gate & WMI peer flush/delete-resp C11 -pedantic verification */
    assert(!tb376fc_wifi_ps_allow_deep_sleep(TB376FC_WIFI_PS_MODE_FULL, true, 0u, 0u));
    assert(tb376fc_wifi_ps_allow_deep_sleep(TB376FC_WIFI_PS_MODE_FULL, false, 0u, 0u));
    {
        uint8_t flush_pkt[32];
        uint8_t pdel_evt[32];
        const uint8_t mac[6] = {0x10u, 0x20u, 0x30u, 0x40u, 0x50u, 0x60u};
        Tb376fcWifiPsWmiPeerDeleteResp resp;
        n = tb376fc_wifi_ps_build_wmi_peer_flush_tids(
            2u, 0u, mac, TB376FC_WIFI_PS_WMI_PEER_FLUSH_ALL_TIDS, flush_pkt, sizeof(flush_pkt));
        assert(n == TB376FC_WIFI_PS_WMI_PEER_FLUSH_TIDS_FRAME_BYTES);
        assert(tb376fc_wifi_ps_rd_le32(flush_pkt + 8u) == TB376FC_WIFI_PS_WMI_PEER_FLUSH_TIDS_CMDID);
        assert(tb376fc_wifi_ps_rd_le32(flush_pkt + 12u) == UINT32_C(0x00630010));
        assert(tb376fc_wifi_ps_rd_le32(flush_pkt + 28u) == TB376FC_WIFI_PS_WMI_PEER_FLUSH_ALL_TIDS);

        tb376fc_wifi_ps_zero(pdel_evt, sizeof(pdel_evt));
        pdel_evt[0] = 2u;
        tb376fc_wifi_ps_wr_le16(pdel_evt + 2u, 24u);
        tb376fc_wifi_ps_wr_le32(pdel_evt + 8u, TB376FC_WIFI_PS_WMI_PEER_DELETE_RESP_EVENTID);
        tb376fc_wifi_ps_wr_le32(pdel_evt + 12u, UINT32_C(0x01c30010));
        tb376fc_wifi_ps_wr_le32(pdel_evt + 16u, 0u);
        tb376fc_wifi_ps_wr_le32(pdel_evt + 20u, UINT32_C(0x40302010));
        tb376fc_wifi_ps_wr_le32(pdel_evt + 24u, UINT32_C(0x00006050));
        tb376fc_wifi_ps_wr_le32(pdel_evt + 28u, 0u);
        assert(tb376fc_wifi_ps_parse_wmi_peer_delete_resp(pdel_evt, sizeof(pdel_evt), &resp));
        assert(resp.vdev_id == 0u && resp.status == 0u && resp.peer_mac[0] == 0x10u && resp.peer_mac[5] == 0x60u);
    }

    /* Step 1: SW2TCL1 N-1 occupancy cap, 30s probe rate-limiter & CRC-32 "WFR1" forensic ring */
    assert(tb376fc_wifi_ps_max_tx_in_flight(128u, 128u) == 127u);
    assert(tb376fc_wifi_ps_tx_ring_has_slot(126u, 128u, 128u));
    assert(!tb376fc_wifi_ps_tx_ring_has_slot(127u, 128u, 128u));
    assert(tb376fc_wifi_ps_should_launch_probe(true, true, false, false, 1000ull, 0ull));
    assert(!tb376fc_wifi_ps_should_launch_probe(true, true, false, false, 30999ull, 1000ull));
    assert(tb376fc_wifi_ps_should_launch_probe(true, true, false, false, 31000ull, 1000ull));
    assert(!tb376fc_wifi_ps_should_launch_probe(true, true, true, false, 60000ull, 0ull));
    assert(!tb376fc_wifi_ps_should_launch_probe(true, true, false, true, 60000ull, 0ull));
    {
        uint64_t last_ms = 0ull;
        assert(tb376fc_wifi_ps_allow_fatal_log(1000ull, &last_ms));
        assert(!tb376fc_wifi_ps_allow_fatal_log(30999ull, &last_ms));
        assert(tb376fc_wifi_ps_allow_fatal_log(31000ull, &last_ms));
    }
    assert(!tb376fc_wifi_ps_should_ignore_bootarg_disassoc(true, 22, 0u));
    assert(!tb376fc_wifi_ps_should_log_evpipe_tx(TB376FC_WIFI_PS_EV_SCAN_DONE, 1u, true, true));
    assert(tb376fc_wifi_ps_should_log_evpipe_tx(TB376FC_WIFI_PS_EV_SCAN_DONE, 1u, true, false));
    assert(tb376fc_wifi_ps_should_log_evpipe_tx(2u, 1u, true, true));
    assert(!tb376fc_wifi_ps_should_ignore_bootarg_disassoc(true, 29, 0u));
    assert(tb376fc_wifi_ps_should_ignore_bootarg_disassoc(true, 22, 16u));
    assert(tb376fc_wifi_ps_should_ignore_bootarg_disassoc(true, 29, 16u));
    assert(!tb376fc_wifi_ps_should_ignore_bootarg_disassoc(false, 22, 16u));
    assert(!tb376fc_wifi_ps_should_ignore_bootarg_disassoc(true, 10, 16u));
    {
        uint8_t rel32[32];
        uint8_t ld128[128];
        assert(tb376fc_wifi_dp_pack_sw2wbm_link_rel(UINT64_C(0x00000012b0190080), 2u, rel32));
        assert(tb376fc_wifi_ps_rd_le32(rel32 + 0u) == UINT32_C(0xb0190080));
        assert(tb376fc_wifi_ps_rd_le32(rel32 + 4u) == UINT32_C(0x00002112));
        assert(tb376fc_wifi_ps_rd_le32(rel32 + 8u) == TB376FC_WIFI_DP_SW2WBM_LINK_REL_W2);
        assert(tb376fc_wifi_dp_src_ring_has_space(0u, 0u, 256u, 8u));
        assert(!tb376fc_wifi_dp_src_ring_has_space(255u, 0u, 256u, 8u));
        tb376fc_wifi_ps_zero(ld128, sizeof(ld128));
        tb376fc_wifi_ps_wr_le32(ld128 + 4u, UINT32_C(0xb0190100));
        tb376fc_wifi_ps_wr_le32(ld128 + 8u, UINT32_C(0x00003100));
        assert(tb376fc_wifi_dp_read_next_link_iova(ld128, UINT64_C(0xb0190000), 512u * 128u) == UINT64_C(0xb0190100));
    }
    assert(tb376fc_wifi_diag_crc32("123456789", 9u) == UINT32_C(0xcbf43926));
    {
        Tb376fcWifiDiagRing ring;
        Tb376fcWifiDiagRec rec;
        Tb376fcWifiDiagRec out[4];
        uint32_t valid_n = 0u, bad_n = 0u;
        tb376fc_wifi_diag_ring_init(&ring);
        assert(tb376fc_wifi_diag_ring_verify(&ring, &valid_n, &bad_n));
        assert(valid_n == 0u && bad_n == 0u);
        tb376fc_wifi_ps_zero(&rec, sizeof(rec));
        rec.now_ms = 5000ull;
        rec.evt = TB376FC_WIFI_DIAG_EVT_PS_TRANS;
        rec.prev_st = 0u;
        rec.new_st = 1u;
        rec.sk_bits = 0x105u;
        assert(tb376fc_wifi_diag_ring_push(&ring, &rec));
        rec.now_ms = 6000ull;
        rec.sk_bits = 0x107u;
        assert(tb376fc_wifi_diag_ring_record_fatal(&ring, &rec, "assert\"bad\n"));
        assert(ring.fatal_seen == 1u && ring.fatal_seq == 2u);
        assert(!tb376fc_wifi_diag_ring_push(&ring, &rec)); /* frozen after fatal */
        assert(tb376fc_wifi_diag_ring_verify(&ring, &valid_n, &bad_n));
        assert(valid_n == 2u && bad_n == 0u);
        assert(tb376fc_wifi_diag_ring_copy_tail(&ring, out, 4u) == 2u);
        assert(out[0].seq == 1u && out[1].seq == 2u && out[1].evt == TB376FC_WIFI_DIAG_EVT_WPSS_FATAL);
    }
    {
        uint8_t coex_pkt[TB376FC_WIFI_WMI_COEX_MULTI_FRAME_BYTES];
        assert(tb376fc_wifi_build_wmi_coex_multi_config_default(2u, 0u, NULL, sizeof(coex_pkt)) == 0u);
        assert(tb376fc_wifi_build_wmi_coex_multi_config_default(
                   2u, 0u, coex_pkt, TB376FC_WIFI_WMI_COEX_MULTI_FRAME_BYTES - 1u) == 0u);
        n = tb376fc_wifi_build_wmi_coex_multi_config_default(2u, 0u, coex_pkt, sizeof(coex_pkt));
        assert(n == TB376FC_WIFI_WMI_COEX_MULTI_FRAME_BYTES);
        assert(coex_pkt[0] == 2u && coex_pkt[1] == TB376FC_WIFI_PS_HTC_FLAG_NEED_CRED_UPD);
        assert(tb376fc_wifi_ps_rd_le16(coex_pkt + 2u) == UINT16_C(300));
        assert(tb376fc_wifi_ps_rd_le32(coex_pkt + 8u) == TB376FC_WIFI_WMI_COEX_MULTI_CONFIG_CMDID);
        assert(tb376fc_wifi_ps_rd_le32(coex_pkt + 12u) == UINT32_C(0x04c70000));
        assert(tb376fc_wifi_ps_rd_le32(coex_pkt + 16u) == UINT32_C(0x00120120));
        assert(tb376fc_wifi_ps_rd_le32(coex_pkt + 20u + 0u * 36u) == UINT32_C(0x020a0020));
        assert(tb376fc_wifi_ps_rd_le32(coex_pkt + 20u + 2u * 36u + 8u) == TB376FC_WIFI_WMI_COEX_TYPE_BTC_MODE);
        assert(tb376fc_wifi_ps_rd_le32(coex_pkt + 20u + 2u * 36u + 12u) == 0u);
        assert(tb376fc_wifi_ps_rd_le32(coex_pkt + 20u + 4u * 36u + 8u) == TB376FC_WIFI_WMI_COEX_TYPE_BT_LOW_RSSI);
        assert(tb376fc_wifi_ps_rd_le32(coex_pkt + 20u + 4u * 36u + 12u) == UINT32_C(0xffffffbf));
        assert(tb376fc_wifi_ps_rd_le32(coex_pkt + 20u + 7u * 36u + 8u) == TB376FC_WIFI_WMI_COEX_TYPE_BLE_SCAN_POLICY);
    }
    {
        uint8_t cfg_pkt[TB376FC_WIFI_WMI_COEX_CONFIG_FRAME_BYTES];
        uint8_t nss_pkt[TB376FC_WIFI_WMI_VDEV_SET_NSS_CHAIN_FRAME_BYTES];
        Tb376fcWifiPsDataTracker tr;

        /* Boot-arg tb376fc-wifi-ps=3, tb376fc-wifi-coex=0..3 (default=2, explicit 0=opt-out), band, txstress */
        assert(tb376fc_wifi_ps_parse_bootargs("tb376fc-wifi-ps=3") == TB376FC_WIFI_PS_MODE_CONN_WMI);
        assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi=2") == TB376FC_WIFI_COEX_MODE_BLE_NSS);
        assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=0") == TB376FC_WIFI_COEX_MODE_STOCK_ONLY);
        assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=1") == TB376FC_WIFI_COEX_MODE_NSS_1X1);
        assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=2") == TB376FC_WIFI_COEX_MODE_BLE_NSS);
        assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=3") == TB376FC_WIFI_COEX_MODE_DUTY_BLE_NSS);
        assert(tb376fc_wifi_coex_parse_bootargs("tb376fc-wifi-coex=4") == TB376FC_WIFI_COEX_MODE_DEFAULT);
        assert(TB376FC_WIFI_COEX_MODE_DEFAULT == TB376FC_WIFI_COEX_MODE_BLE_NSS);

        assert(tb376fc_wifi_band_parse_bootargs("tb376fc-wifi=2") == TB376FC_WIFI_BAND_PREF_AUTO_5G);
        assert(tb376fc_wifi_band_parse_bootargs("tb376fc-wifi-band=0") == TB376FC_WIFI_BAND_PREF_AUTO_5G);
        assert(tb376fc_wifi_band_parse_bootargs("tb376fc-wifi-band=2") == TB376FC_WIFI_BAND_PREF_2GHZ);
        assert(tb376fc_wifi_band_parse_bootargs("tb376fc-wifi-band=5") == TB376FC_WIFI_BAND_PREF_5GHZ);
        assert(tb376fc_wifi_band_parse_bootargs("tb376fc-wifi-band=6") == TB376FC_WIFI_BAND_PREF_AUTO_5G);

        assert(tb376fc_wifi_txstress_parse_bootargs("tb376fc-wifi=2") == 0u);
        assert(tb376fc_wifi_txstress_parse_bootargs("tb376fc-wifi-txstress=0") == 0u);
        assert(tb376fc_wifi_txstress_parse_bootargs("tb376fc-wifi-txstress=6000") == 6000u);
        assert(tb376fc_wifi_txstress_parse_bootargs("tb376fc-wifi-txstress=99999") == TB376FC_WIFI_TXSTRESS_MAX_PKTS);
        assert(TB376FC_WIFI_TXSTRESS_BURST_PKTS == UINT32_C(4));
        assert(TB376FC_WIFI_TXSTRESS_PACE_MS == UINT32_C(10));
        assert(TB376FC_WIFI_TXSTRESS_MIN_UP_MS == UINT64_C(145000));
        assert(tb376fc_wifi_txstress_wait_ms(UINT64_C(85000)) == UINT64_C(60000));
        assert(tb376fc_wifi_txstress_wait_ms(UINT64_C(144999)) == UINT64_C(1));
        assert(tb376fc_wifi_txstress_wait_ms(UINT64_C(145000)) == UINT64_C(0));
        assert(tb376fc_wifi_txstress_wait_ms(UINT64_C(200000)) == UINT64_C(0));

        assert(!tb376fc_wifi_probe_should_try_tcp443(UINT16_C(200)));
        assert(tb376fc_wifi_probe_should_try_tcp443(UINT16_C(0)));
        assert(tb376fc_wifi_probe_should_try_tcp443(UINT16_C(302)));

        /* WMI_COEX_CONFIG (0x00029003) type=0x30 (BLE_SCAN_POLICY=1), type=0x0e (us), type=0x17 (ms) */
        assert(tb376fc_wifi_build_wmi_coex_config_cmd(
                   2u, 0u, TB376FC_WIFI_WMI_COEX_TYPE_BLE_SCAN_POLICY, 1u, 0u, cfg_pkt, 47u) == 0u);
        n = tb376fc_wifi_build_wmi_coex_config_cmd(
            2u, 0u, TB376FC_WIFI_WMI_COEX_TYPE_BLE_SCAN_POLICY,
            TB376FC_WIFI_WMI_COEX_BLE_SCAN_POLICY_WLAN_PRIO, 0u, cfg_pkt, sizeof(cfg_pkt));
        assert(n == TB376FC_WIFI_WMI_COEX_CONFIG_FRAME_BYTES);
        assert(tb376fc_wifi_ps_rd_le16(cfg_pkt + 2u) == UINT16_C(40));
        assert(tb376fc_wifi_ps_rd_le32(cfg_pkt + 8u) == TB376FC_WIFI_WMI_COEX_CONFIG_CMDID);
        assert(tb376fc_wifi_ps_rd_le32(cfg_pkt + 12u) == UINT32_C(0x020a0020));
        assert(tb376fc_wifi_ps_rd_le32(cfg_pkt + 20u) == TB376FC_WIFI_WMI_COEX_TYPE_BLE_SCAN_POLICY);
        assert(tb376fc_wifi_ps_rd_le32(cfg_pkt + 24u) == 1u);

        n = tb376fc_wifi_build_wmi_coex_config_cmd(
            2u, 0u, TB376FC_WIFI_WMI_COEX_TYPE_BTC_DUTY_CYCLE,
            TB376FC_WIFI_WMI_COEX_DUTY_PERIOD_US, TB376FC_WIFI_WMI_COEX_DUTY_BT_US,
            cfg_pkt, sizeof(cfg_pkt));
        assert(n == TB376FC_WIFI_WMI_COEX_CONFIG_FRAME_BYTES);
        assert(tb376fc_wifi_ps_rd_le32(cfg_pkt + 20u) == TB376FC_WIFI_WMI_COEX_TYPE_BTC_DUTY_CYCLE);
        assert(tb376fc_wifi_ps_rd_le32(cfg_pkt + 24u) == TB376FC_WIFI_WMI_COEX_DUTY_PERIOD_US);
        assert(tb376fc_wifi_ps_rd_le32(cfg_pkt + 28u) == TB376FC_WIFI_WMI_COEX_DUTY_BT_US);

        n = tb376fc_wifi_build_wmi_coex_config_cmd(
            2u, 0u, TB376FC_WIFI_WMI_COEX_TYPE_TIME_SHARE,
            TB376FC_WIFI_WMI_COEX_TIME_SHARE_WLAN_MS, TB376FC_WIFI_WMI_COEX_TIME_SHARE_BT_MS,
            cfg_pkt, sizeof(cfg_pkt));
        assert(n == TB376FC_WIFI_WMI_COEX_CONFIG_FRAME_BYTES);
        assert(tb376fc_wifi_ps_rd_le32(cfg_pkt + 20u) == TB376FC_WIFI_WMI_COEX_TYPE_TIME_SHARE);
        assert(tb376fc_wifi_ps_rd_le32(cfg_pkt + 24u) == UINT32_C(80));
        assert(tb376fc_wifi_ps_rd_le32(cfg_pkt + 28u) == UINT32_C(20));

        /* Dual-band picker C11 verification */
        {
            Tb376fcWifiBandPicker bp;
            tb376fc_wifi_band_picker_init(&bp);
            tb376fc_wifi_band_picker_consider(&bp, 0u, UINT16_C(2412), INT16_C(-25));
            tb376fc_wifi_band_picker_consider(&bp, 1u, UINT16_C(5220), INT16_C(-27));
            assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_AUTO_5G) == 1u);
            assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_2GHZ) == 0u);
            assert(tb376fc_wifi_band_picker_finish(&bp, TB376FC_WIFI_BAND_PREF_5GHZ) == 1u);
            assert(!tb376fc_wifi_band_picker_needs_rescan(&bp, TB376FC_WIFI_BAND_PREF_AUTO_5G));
        }

        /* WMI_VDEV_SET_NSS_CHAIN_PARAMS (0x00005021) 2G 1x1 / 5G 2x2 */
        assert(tb376fc_wifi_build_wmi_vdev_nss_chain_params_2g1x1(2u, 0u, nss_pkt, 87u) == 0u);
        n = tb376fc_wifi_build_wmi_vdev_nss_chain_params_2g1x1(2u, 0u, nss_pkt, sizeof(nss_pkt));
        assert(n == TB376FC_WIFI_WMI_VDEV_SET_NSS_CHAIN_FRAME_BYTES);
        assert(tb376fc_wifi_ps_rd_le16(nss_pkt + 2u) == UINT16_C(80));
        assert(tb376fc_wifi_ps_rd_le32(nss_pkt + 8u) == TB376FC_WIFI_WMI_VDEV_SET_NSS_CHAIN_CMDID);
        assert(tb376fc_wifi_ps_rd_le32(nss_pkt + 12u) == UINT32_C(0x02fb0048));
        assert(tb376fc_wifi_ps_rd_le32(nss_pkt + 20u) == 1u);
        assert(tb376fc_wifi_ps_rd_le32(nss_pkt + 44u) == 2u);
        assert(tb376fc_wifi_ps_rd_le32(nss_pkt + 80u) == 0u);

        /* Mode 3 deep-sleep still blocked when conn=1, allowed when conn=0; PWR1 & DataTracker */
        assert(!tb376fc_wifi_ps_allow_deep_sleep(TB376FC_WIFI_PS_MODE_CONN_WMI, true, 0u, 0u));
        assert(tb376fc_wifi_ps_allow_deep_sleep(TB376FC_WIFI_PS_MODE_CONN_WMI, false, 0u, 0u));
        assert(tb376fc_wifi_ps_is_active_state(0u, (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_DEEP, 1u, 1u, 1u, 0u) == 0u);
        assert(tb376fc_wifi_ps_is_active_state(1u, (uint32_t)TB376FC_WIFI_PS_STATE_ACTIVE, 0u, 0u, 0u, 1u) == 0u);
        assert(tb376fc_wifi_ps_is_active_state(1u, (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_WMI, 1u, 0u, 0u, 1u) == 1u);
        tb376fc_wifi_ps_data_tracker_init(&tr);
        assert(!tb376fc_wifi_ps_data_tracker_step(&tr, 1000ull, true, false, 10ull, 10ull, false, 5ull));
        assert(tb376fc_wifi_ps_data_tracker_step(&tr, 1500ull, true, false, 10ull, 10ull, false, 6ull));

        /* Destination SRNG shadow-HP strict selection & bounded cookie==0 retry guard */
        {
            uint32_t retries = 0u;
            uint32_t r;
            assert(tb376fc_wifi_dp_dst_srng_select_hp(1, 888u, 896u, 888u, 2048u) == 888u);
            assert(tb376fc_wifi_dp_dst_srng_select_hp(1, 896u, 888u, 888u, 2048u) == 896u);
            assert(tb376fc_wifi_dp_dst_srng_select_hp(1, UINT32_C(0xffffffff), 896u, 888u, 2048u) == 888u);
            assert(tb376fc_wifi_dp_dst_srng_select_hp(0, 888u, 896u, 888u, 2048u) == 896u);
            for (r = 0u; r < TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX; ++r) {
                assert(tb376fc_wifi_dp_txc_decide(0, &retries, TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX) ==
                       (uint32_t)TB376FC_WIFI_DP_TXC_RETRY_HOLD);
            }
            assert(retries == TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX);
            assert(tb376fc_wifi_dp_txc_decide(0, &retries, TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX) ==
                   (uint32_t)TB376FC_WIFI_DP_TXC_SKIP_INVALID);
            assert(retries == 0u);
            assert(tb376fc_wifi_dp_txc_decide(0, &retries, TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX) ==
                   (uint32_t)TB376FC_WIFI_DP_TXC_RETRY_HOLD);
            assert(tb376fc_wifi_dp_txc_decide(1, &retries, TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX) ==
                   (uint32_t)TB376FC_WIFI_DP_TXC_CONSUME_OK);
            assert(retries == 0u);
        }

        /* Roam & BMISS: WMI_ROAM_EVENTID (0xb001) wire parser, BMISS debounce, teardown plan & scan eviction */
        {
            uint8_t roam_pkt[40];
            uint32_t vdev = 99u, reason = 0u, notif = 0u;
            int32_t rssi = 0;
            Tb376fcWifiBmissState bst;
            Tb376fcWifiTeardownPlan plan;
            typedef struct MockScanSlot {
                uint8_t bssid[6];
                uint8_t tag;
            } MockScanSlot;
            MockScanSlot slots[3];
            uint32_t slot_cnt = 3u;
            const uint8_t target_mac[6] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x02};

            tb376fc_wifi_ps_zero(roam_pkt, sizeof(roam_pkt));
            tb376fc_wifi_ps_wr_le32(roam_pkt + 0u, UINT32_C(0x00200002));  /* ep=2, flags=0, pay_len=32 */
            tb376fc_wifi_ps_wr_le32(roam_pkt + 8u, TB376FC_WMI_ROAM_EVENTID);
            tb376fc_wifi_ps_wr_le32(roam_pkt + 12u, UINT32_C(0x00300018)); /* tag=0x0030, len=0x0018 */
            tb376fc_wifi_ps_wr_le32(roam_pkt + 16u, 0u);                   /* vdev_id=0 */
            tb376fc_wifi_ps_wr_le32(roam_pkt + 20u, TB376FC_WMI_ROAM_REASON_BMISS);
            tb376fc_wifi_ps_wr_le32(roam_pkt + 24u, (uint32_t)INT32_C(-84));
            tb376fc_wifi_ps_wr_le32(roam_pkt + 28u, TB376FC_WMI_ROAM_NOTIF_DISCONNECT);
            assert(tb376fc_wifi_ps_parse_wmi_roam_event(roam_pkt, sizeof(roam_pkt), &vdev, &reason, &rssi, &notif));
            assert(vdev == 0u && reason == TB376FC_WMI_ROAM_REASON_BMISS && rssi == -84 &&
                   notif == TB376FC_WMI_ROAM_NOTIF_DISCONNECT);
            assert(!tb376fc_wifi_ps_parse_wmi_roam_event(roam_pkt, 39u, &vdev, &reason, &rssi, &notif));

            tb376fc_wifi_ps_bmiss_init(&bst);
            assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&bst, TB376FC_WMI_ROAM_REASON_BMISS, 0u, 10000ull, 50ull));
            assert(bst.streak == 1u);
            assert(!tb376fc_wifi_ps_bmiss_should_disconnect(&bst, TB376FC_WMI_ROAM_REASON_BMISS, 0u, 18000ull, 51ull));
            assert(bst.streak == 1u);
            assert(tb376fc_wifi_ps_bmiss_should_disconnect(&bst, TB376FC_WMI_ROAM_REASON_BMISS, 0u, 28000ull, 51ull));
            assert(bst.streak == 2u);

            tb376fc_wifi_ps_bmiss_init(&bst);
            assert(tb376fc_wifi_ps_bmiss_should_disconnect(&bst, TB376FC_WMI_ROAM_REASON_DEAUTH, 0u, 30000ull, 51ull));
            tb376fc_wifi_ps_bmiss_init(&bst);
            assert(tb376fc_wifi_ps_bmiss_should_disconnect(&bst, 0u, TB376FC_WMI_ROAM_NOTIF_DISCONNECT, 30000ull, 51ull));

            tb376fc_wifi_ps_plan_teardown(true, true, false, false, 0u, true, &plan);
            assert(!plan.send_ota_deauth && plan.evict_scan_bssid && !plan.post_deauth_event &&
                   plan.link_down_reason == TB376FC_WIFI_REASON_INACTIVITY);

            tb376fc_wifi_ps_zero(slots, sizeof(slots));
            slots[0].bssid[0] = 0xaa; slots[0].bssid[5] = 0x01; slots[0].tag = 1u;
            slots[1].bssid[0] = 0xaa; slots[1].bssid[1] = 0xbb; slots[1].bssid[2] = 0xcc;
            slots[1].bssid[3] = 0xdd; slots[1].bssid[4] = 0xee; slots[1].bssid[5] = 0x02; slots[1].tag = 2u;
            slots[2].bssid[0] = 0xaa; slots[2].bssid[5] = 0x03; slots[2].tag = 3u;
            assert(tb376fc_wifi_ps_scan_evict_bssid(
                       slots, &slot_cnt, 3u, sizeof(MockScanSlot), offsetof(MockScanSlot, bssid), target_mac) == 1u);
            assert(slot_cnt == 2u && slots[0].tag == 1u && slots[1].tag == 3u && slots[2].tag == 0u);
        }
        /* TXC-SKIP/teardown accounting, EAPOL per-cookie gate, 4-way deauth gate & CE gather drop */
        {
            uint8_t in_flight[8] = { 0u, 1u, 0u, 1u, 0u, 0u, 0u, 0u };
            uint64_t tx_comp = 10u, tx_ack = 10u, tx_err = 0u;
            tb376fc_wifi_dp_txc_account(
                TB376FC_WIFI_DP_TXC_SKIP_INVALID, 0u, 0u, 0u,
                in_flight, 8u, 12u, &tx_comp, &tx_ack, &tx_err);
            assert(tx_comp == 11u && tx_ack == 10u && tx_err == 1u);
            assert(!tb376fc_wifi_dp_tx_cookie_completed(in_flight, 8u, 4u));
            assert(tb376fc_wifi_eapol_tx_should_install_keys(true, 4u));
            assert(!tb376fc_wifi_eapol_tx_should_install_keys(true, 0u));
            assert(tb376fc_wifi_dp_tx_reconcile_teardown(in_flight, 8u, 12u, &tx_comp) == 2u);
            assert(tx_comp == 12u && tb376fc_wifi_dp_tx_cookie_completed(in_flight, 8u, 4u));
            assert(tb376fc_wifi_mgmt_deauth_rx_active(false, true));
            assert(!tb376fc_wifi_mgmt_deauth_rx_active(false, false));
            {
                uint8_t dummy[16];
                size_t out_len = 7u;
                assert(!tb376fc_wifi_ce_reassemble_one(NULL, NULL, NULL, dummy, sizeof(dummy), &out_len, 4u));
                assert(out_len == 0u);
            }
            /* Unassociated BG scan touch-active deferral gate (ISO C11 -pedantic) */
            {
                Tb376fcWifiPsTouchGate tg;
                uint64_t after_ms = 50000ull;
                tb376fc_wifi_ps_touch_gate_init(&tg, 10u);
                assert(!tb376fc_wifi_ps_touch_gate_sample(&tg, 10u, 0u, 50000ull));
                assert(tb376fc_wifi_ps_touch_gate_sample(&tg, 12u, 1u, 50100ull));
                assert(tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
                    &tg, false, false, false, true, 50100ull, &after_ms));
                assert(after_ms == 50100ull + TB376FC_WIFI_PS_BG_SCAN_TOUCH_DEFER_MS);
                assert(!tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
                    &tg, true, false, false, true, 50100ull, &after_ms));
                assert(!tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
                    &tg, false, false, true, true, 50100ull, &after_ms));
            }
        }
    }

    printf("[test_wifi_ps_c11] PASS: freestanding ISO C11 -pedantic verified\n");
    return 0;
}
