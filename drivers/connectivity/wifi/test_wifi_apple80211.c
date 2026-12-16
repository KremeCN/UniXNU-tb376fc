/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host ASan+UBSan Unit Tests for Native 24A446 Apple80211 Protocol Engine */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "Tb376fcWifiApple80211.h"

static uint32_t gLogCount = 0u;
static void test_log_cb(void *ctx, const char *line) {
    (void)ctx;
    assert(line != NULL);
    assert(strlen(line) <= 220u);
    ++gLogCount;
}

static uint16_t rd16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void test_struct_sizes_and_power(void) {
    assert(sizeof(Tb376fcApple80211Req64) == 40u);

    Tb376fcWifiA11State st;
    const uint8_t mac[6] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff};
    tb376fc_wifi_a11_init(&st, mac, test_log_cb, NULL);

    uint8_t buf[64];
    uint32_t len = TB376FC_A11_POWER_BYTES;
    int32_t val = 0;
    uint32_t act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_POWER, &val, buf, &len, sizeof(buf), 1000u, &act) == 0);
    assert(len == 24u);
    assert(rd32(buf + 0) == 1u);
    assert(rd32(buf + 4) == 1u);
    assert(rd32(buf + 8) == 1u);
    assert(act == 0u);

    /* Toggle Wi-Fi power OFF via SIOCSA80211 */
    buf[8] = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_POWER, &val, buf, &len, sizeof(buf), 1100u, &act) == 0);
    assert((act & TB376FC_A11_ACT_POWER_CHANGED) != 0u);
    assert(st.power_on == 0u);

    /* Scanning while powered OFF returns EIO */
    uint8_t sreq[TB376FC_A11_SCAN_REQ_BYTES];
    memset(sreq, 0, sizeof(sreq));
    uint32_t slen = sizeof(sreq);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 1200u, &act) == TB376FC_A11_ERR_EIO);

    /* Toggle Wi-Fi power ON again */
    buf[8] = 1u;
    len = 24u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_POWER, &val, buf, &len, sizeof(buf), 1300u, &act) == 0);
    assert((act & TB376FC_A11_ACT_POWER_CHANGED) != 0u);
    assert(st.power_on == 1u);
}

static void test_scan_result_24a446_wire_layout(void) {
    Tb376fcWifiA11State st;
    tb376fc_wifi_a11_init(&st, NULL, test_log_cb, NULL);

    Tb376fcWifiA11Ap aps[2];
    memset(aps, 0, sizeof(aps));
    /* AP 0: 5 GHz WPA2-PSK with real captured RSN IE */
    const uint8_t b0[6] = {0x10, 0x22, 0x33, 0x44, 0x55, 0x66};
    memcpy(aps[0].bssid, b0, 6);
    memcpy(aps[0].ssid, "HomeWiFi-5G", 11);
    aps[0].ssid_len = 11u;
    aps[0].channel = 149u;
    aps[0].band_5ghz = 1u;
    aps[0].security = 3u;
    aps[0].rssi_dbm = -48;
    aps[0].beacon_int_tu = 100u;
    aps[0].capab_info = 0x0011u;
    const uint8_t rsn[22] = {
        0x30, 0x14, 0x01, 0x00, 0x00, 0x0f, 0xac, 0x04,
        0x01, 0x00, 0x00, 0x0f, 0xac, 0x04, 0x01, 0x00,
        0x00, 0x0f, 0xac, 0x02, 0x0c, 0x00
    };
    memcpy(aps[0].rsn_ie, rsn, sizeof(rsn));
    aps[0].rsn_ie_len = sizeof(rsn);

    /* AP 1: 2.4 GHz Open */
    const uint8_t b1[6] = {0x20, 0xaa, 0xbb, 0xcc, 0xdd, 0xee};
    memcpy(aps[1].bssid, b1, 6);
    memcpy(aps[1].ssid, "GuestOpen", 9);
    aps[1].ssid_len = 9u;
    aps[1].channel = 6u;
    aps[1].band_5ghz = 0u;
    aps[1].security = 0u;
    aps[1].rssi_dbm = -67;
    aps[1].beacon_int_tu = 100u;
    aps[1].capab_info = 0x0001u;

    tb376fc_wifi_a11_set_aps(&st, aps, 2u, 10000u);

    /* Recent scan (< 30s) returns POST_SCAN_DONE_NOW immediately without triggering HW rescan */
    uint8_t sreq[TB376FC_A11_SCAN_REQ_BYTES];
    memset(sreq, 0, sizeof(sreq));
    memcpy(sreq + TB376FC_A11_SCAN_UUID_OFFSET, "SCAN-UUID-TEST-1234", 19);
    uint32_t slen = sizeof(sreq);
    int32_t val = 0;
    uint32_t act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 12000u, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u);
    assert((act & TB376FC_A11_ACT_START_HW_SCAN) == 0u);

    /* Stale scan (>= 30s) with cached live APs delivers cached APs immediately AND schedules async HW refresh */
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 45000u, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u);
    assert((act & TB376FC_A11_ACT_START_HW_SCAN) != 0u);

    /* Empty/unready AP table requests live WCN7750 scan only (no premature SCAN_DONE) */
    Tb376fcWifiA11State st_empty;
    tb376fc_wifi_a11_init(&st_empty, NULL, test_log_cb, NULL);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st_empty, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 45000u, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) == 0u);
    assert((act & TB376FC_A11_ACT_START_HW_SCAN) != 0u);

    /* Iterate IOC_11: must return AP0, AP1, then EIO(5), preserving scan UUID at +2188 */
    uint8_t res[TB376FC_A11_SCAN_RESULT_BYTES];
    memset(res, 0, sizeof(res));
    memcpy(res + TB376FC_A11_SCAN_RES_UUID_OFFSET, "SCAN-UUID-TEST-1234", 19);
    uint32_t rlen = sizeof(res);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_SCAN_RESULT, &val, res, &rlen, sizeof(res), 20100u, &act) == 0);
    assert(rlen == 2280u);
    assert(rd32(res + 0) == 1u);
    assert(rd32(res + 8) == 149u);
    assert((rd32(res + 12) & TB376FC_A11_C_FLAG_5GHZ) != 0u);
    assert(rd16(res + 16) == 1u);           /* CRITICAL 24A446 valid gate! */
    assert((int16_t)rd16(res + 18) == -95); /* NOISE */
    assert((int16_t)rd16(res + 20) == 47);  /* SNR = -48 - (-95) */
    assert((int16_t)rd16(res + 22) == -48); /* RSSI */
    assert(rd16(res + 24) == 100u);         /* BEACON_INT */
    assert(rd16(res + 26) == 0x0011u);      /* CAPABILITIES */
    assert(memcmp(res + 28, b0, 6) == 0);   /* BSSID */
    assert(res[34] == 8u);                  /* 5G nrates */
    assert(res[96] == 11u);
    assert(memcmp(res + 97, "HomeWiFi-5G", 11) == 0);
    const uint16_t ie_len = rd16(res + 138);
    assert(ie_len >= 2 + 11 + 2 + 8 + 22);
    /* Verify RSN IE (0x30) is embedded intact */
    assert(memcmp(res + 140 + (2 + 11) + (2 + 8), rsn, sizeof(rsn)) == 0);
    /* Verify scan UUID preserved */
    assert(memcmp(res + TB376FC_A11_SCAN_RES_UUID_OFFSET, "SCAN-UUID-TEST-1234", 19) == 0);

    /* Second AP */
    rlen = sizeof(res);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_SCAN_RESULT, &val, res, &rlen, sizeof(res), 20100u, &act) == 0);
    assert(rd32(res + 8) == 6u);
    assert((rd32(res + 12) & TB376FC_A11_C_FLAG_2GHZ) != 0u);
    assert((int16_t)rd16(res + 22) == -67);
    assert(res[96] == 9u);

    /* Third call returns exact 24A446 end-of-scan sentinel EIO (5) */
    rlen = sizeof(res);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_SCAN_RESULT, &val, res, &rlen, sizeof(res), 20100u, &act) == TB376FC_A11_ERR_EIO);
}

static void test_caps_chans_state_and_assoc(void) {
    Tb376fcWifiA11State st;
    tb376fc_wifi_a11_init(&st, NULL, test_log_cb, NULL);

    /* IOC_12: 23-byte raw capability bitmap (no version header) */
    uint8_t caps[TB376FC_A11_CARD_CAPS_BYTES];
    uint32_t clen = sizeof(caps);
    int32_t val = 0;
    uint32_t act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_CARD_CAPABILITIES, &val, caps, &clen, sizeof(caps), 100u, &act) == 0);
    assert(clen == 23u);
    assert((act & TB376FC_A11_ACT_SCALAR_OUT) == 0u);
    assert((caps[1] & (1u << 6)) != 0u); /* bit 14 = WPA2 */
    assert((caps[2] & (1u << 0)) != 0u); /* bit 16 = RSN */
    assert((caps[5] & (1u << 6)) != 0u); /* bit 46 = SCAN_COMPLETE (IO80211 0x28632e748) */

    /* IOC_43 DRIVER_VERSION returns NUL-terminated string (IOUC sanity check) */
    uint8_t dver[64];
    uint32_t dlen = sizeof(dver);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_DRIVER_VERSION, &val, dver, &dlen, sizeof(dver), 100u, &act) == 0);
    assert((act & TB376FC_A11_ACT_SCALAR_OUT) == 0u);
    assert(dlen == sizeof("TB376FC-WCN7750"));
    assert(strcmp((const char *)dver, "TB376FC-WCN7750") == 0);

    /* Scalar GETs MUST set TB376FC_A11_ACT_SCALAR_OUT for IOUC 4-byte scalar writeback */
    uint32_t zlen = 0u;
    val = 0;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_OP_MODE, &val, NULL, &zlen, 0u, 100u, &act) == 0);
    assert(val == 1 && (act & TB376FC_A11_ACT_SCALAR_OUT) != 0u);
    val = 0;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_TXPOWER, &val, NULL, &zlen, 0u, 100u, &act) == 0);
    assert(val == 20 && (act & TB376FC_A11_ACT_SCALAR_OUT) != 0u);

    /* IOC_13: 8-byte STATE struct */
    uint8_t sbuf[8];
    uint32_t slen = sizeof(sbuf);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_STATE, &val, sbuf, &slen, sizeof(sbuf), 100u, &act) == 0);
    assert(rd32(sbuf + 0) == 1u && rd32(sbuf + 4) == TB376FC_A11_S_INIT);

    /* IOC_27: 4824-byte SUPPORTED_CHANNELS */
    uint8_t chbuf[TB376FC_A11_SUP_CHANS_BYTES];
    uint32_t chlen = sizeof(chbuf);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_SUPPORTED_CHANNELS, &val, chbuf, &chlen, sizeof(chbuf), 100u, &act) == 0);
    assert(rd32(chbuf + 0) == 1u);
    assert(rd32(chbuf + 4) == 38u); /* 13x 2.4G + 25x 5G */
    assert(rd32(chbuf + 8 + 4) == 1u);
    assert(rd32(chbuf + 8 + 13 * 12 + 4) == 36u);

    /* IOC_20: Exact 24A446 656-byte apple80211_assoc_data + PMK + RSN IE + 540B ASSOC_RESULT */
    uint8_t areq[TB376FC_A11_ASSOC_REQ_656];
    memset(areq, 0, sizeof(areq));
    areq[0x000] = 1u; /* version = 1 */
    areq[0x004] = 2u; /* ad_mode = INFRASTRUCTURE */
    areq[0x008] = TB376FC_A11_AUTH_LOWER_OPEN;
    areq[0x00c] = TB376FC_A11_AUTH_UPPER_WPA2_PSK;
    areq[0x010] = 9u; /* ssid_len = 9 ("TestAP 5G") */
    memcpy(areq + 0x014, "TestAP 5G", 9);
    const uint8_t test_bssid[6] = {0xaa, 0xbb, 0xcc, 0x11, 0x22, 0x33};
    memcpy(areq + 0x034, test_bssid, 6);
    areq[0x03c] = 1u;  /* ad_key.version = 1 */
    areq[0x040] = 32u; /* ad_key.key_len = 32 (PMK) */
    areq[0x044] = TB376FC_A11_CIPHER_PMK;
    for (uint8_t i = 0; i < 32u; ++i) areq[0x04c + i] = (uint8_t)(0xa0u + i);
    areq[0x0d0] = 22u; /* rsn_ie_len */
    areq[0x0d2] = 0x30u;
    areq[0x0d3] = 20u;
    uint32_t alen = sizeof(areq);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_ASSOCIATE, &val, areq, &alen, sizeof(areq), 200u, &act) == 0);
    assert((act & TB376FC_A11_ACT_ASSOC_REQ) != 0u);
    assert(st.pending_assoc.ssid_len == 9u);
    assert(memcmp(st.pending_assoc.ssid, "TestAP 5G", 9) == 0);
    assert(st.pending_assoc.has_bssid == 1u && memcmp(st.pending_assoc.bssid, test_bssid, 6) == 0);
    assert(st.pending_assoc.has_pmk == 1u && st.pending_assoc.pmk[0] == 0xa0u && st.pending_assoc.pmk[31] == 0xbfu);
    assert(st.pending_assoc.rsn_ie_len == 22u && st.pending_assoc.rsn_ie[0] == 0x30u);

    /* Commit association success and verify IOC_2 (16B), IOC_21 (1), IOC_50 (0), IOC_563 (conn_id), IOC_96 (1) */
    Tb376fcWifiA11Ap joined;
    memset(&joined, 0, sizeof(joined));
    memcpy(joined.bssid, test_bssid, 6);
    memcpy(joined.ssid, "TestAP 5G", 9);
    joined.ssid_len = 9u;
    joined.channel = 6u;
    joined.security = 3u;
    joined.rssi_dbm = -42;
    tb376fc_wifi_a11_complete_assoc(&st, TB376FC_A11_ASSOC_RES_SUCCESS, 0u, &joined,
                                    TB376FC_A11_AUTH_LOWER_OPEN, TB376FC_A11_AUTH_UPPER_WPA2_PSK, 72u);

    uint8_t auth16[16];
    uint32_t authlen = sizeof(auth16);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_AUTH_TYPE, &val, auth16, &authlen, sizeof(auth16), 210u, &act) == 0);
    assert(authlen == 16u && (act & TB376FC_A11_ACT_SCALAR_OUT) == 0u);
    assert(rd32(auth16 + 0) == 1u && rd32(auth16 + 4) == 1u && rd32(auth16 + 8) == 8u);

    uint32_t z0 = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_ASSOCIATE_RESULT, &val, NULL, &z0, 0u, 210u, &act) == 0);
    assert(val == 1 && (act & TB376FC_A11_ACT_SCALAR_OUT) != 0u);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_ASSOCIATION_STATUS, &val, NULL, &z0, 0u, 210u, &act) == 0);
    assert(val == 0 && (act & TB376FC_A11_ACT_SCALAR_OUT) != 0u);
    /* CRITICAL 24A446 CoreWiFi regression guard: physical en1 MUST return EOPNOTSUPP for IOC_96
     * (CWFStringFromVirtualInterfaceRole: 0=undefined/infra, 1=INVALID/NULL -> breaks Settings!) */
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_VIRTUAL_IF_ROLE, &val, NULL, &z0, 0u, 210u, &act) == TB376FC_A11_ERR_EOPNOTSUPP);
    /* CRITICAL 24A446 wifid scan regression guard: IOC_390 MUST return EOPNOTSUPP so wifid runs real SET IOC_10 */
    uint8_t bc_buf[TB376FC_A11_SCAN_RESULT_BYTES];
    uint32_t bc_len = sizeof(bc_buf);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_BEACON_SCAN_CACHE, &val, bc_buf, &bc_len, sizeof(bc_buf), 210u, &act) == TB376FC_A11_ERR_EOPNOTSUPP);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_DHCP_DEV_TYPE_ALLOW, &val, NULL, &z0, 0u, 210u, &act) == 0);
    assert(val == 1 && (act & TB376FC_A11_ACT_SCALAR_OUT) != 0u);

    uint8_t cid4[4];
    uint32_t cidlen = 4u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_CONNECTION_ID, &val, cid4, &cidlen, 4u, 210u, &act) == 0);
    assert(cidlen == 4u && rd32(cid4) == 1u && (act & TB376FC_A11_ACT_SCALAR_OUT) == 0u);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_PROTO_CLEANUP_DONE, &val, cid4, &cidlen, 4u, 210u, &act) == 0);

    uint8_t ares[TB376FC_A11_ASSOC_RESULT_BYTES];
    tb376fc_wifi_a11_encode_assoc_result_ex(TB376FC_A11_ASSOC_RES_SUCCESS, test_bssid, -42, 0u, 0u, 0u, ares);
    assert(memcmp(ares + 0, test_bssid, 6) == 0);
    assert(rd32(ares + 0x208) == 0u);
    assert(rd32(ares + 0x214) == 1u);
    assert(rd32(ares + 0x218) == 1u);

    uint8_t lcev[TB376FC_A11_LINK_CHANGED_BYTES];
    tb376fc_wifi_a11_encode_link_changed(0u, -42, -95, 0u, lcev);
    assert(lcev[0] == 0u && (int32_t)rd32(lcev + 4) == -42 && (int16_t)rd16(lcev + 8) == 53 && (int16_t)rd16(lcev + 10) == -95);

    uint8_t spev[TB376FC_A11_SUPPLICANT_BYTES];
    tb376fc_wifi_a11_encode_supplicant_event(0, 0, 1u, 48u, spev);
    assert(rd32(spev + 0) == 0u && rd32(spev + 0x20) == 48u && spev[0x24] == 1u);

    /* Live 24A446 wifid IOCs: GET 423/115/97 + SET 512/564/481/365/etc. */
    uint32_t zero_len = 0u;
    val = 0;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_COUNTRY_BAND_SUPPORT, &val, NULL, &zero_len, 0u, 300u, &act) == 0);
    assert(val == 3 && (act & TB376FC_A11_ACT_SCALAR_OUT) != 0u);
    /* Remaining SET ioctl: SET IOC_482 INTERFACE_SETTING */
    uint8_t iset = 1u;
    uint32_t ilen = 1u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_INTERFACE_SETTING, &val, &iset, &ilen, 1u, 300u, &act) == 0);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_VIRTUAL_IF_PARENT, &val, NULL, &zero_len, 0u, 300u, &act) == TB376FC_A11_ERR_EOPNOTSUPP);
    uint8_t pdbg[2568];
    uint32_t pdlen = sizeof(pdbg);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_POWER_DEBUG_INFO, &val, pdbg, &pdlen, sizeof(pdbg), 300u, &act) == 0);
    assert(rd32(pdbg + 0) == 1u);

    static const int32_t kAdvSetIocs[] = {
        TB376FC_A11_IOC_HOST_AP_MODE, TB376FC_A11_IOC_DISPLAY_STATE, TB376FC_A11_IOC_SET_PROPERTY,
        TB376FC_A11_IOC_USERSPACE_P2P_OPTS, TB376FC_A11_IOC_DHCP_RENEWAL_DATA, TB376FC_A11_IOC_MOVING_NETWORK,
        TB376FC_A11_IOC_MIMO_CONFIG, TB376FC_A11_IOC_HEARTBEAT, TB376FC_A11_IOC_EXTERNAL_POWER_STATE,
        TB376FC_A11_IOC_APP_STATE, TB376FC_A11_IOC_WOW_LPAS_CONFIG, TB376FC_A11_IOC_INFRA_ENUMERATED,
        TB376FC_A11_IOC_FILTER_MONITOR_EVS, TB376FC_A11_IOC_HAS_BATTERY, TB376FC_A11_IOC_DEVICE_ORIENTATION,
        TB376FC_A11_IOC_ACCESSORY_STATE, TB376FC_A11_IOC_RT_3PARTY_APP
    };
    for (size_t i = 0; i < sizeof(kAdvSetIocs) / sizeof(kAdvSetIocs[0]); ++i) {
        assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, kAdvSetIocs[i], &val, NULL, &zero_len, 0u, 300u, &act) == 0);
    }

    /* Remaining GET ioctl: GET IOC_207 CHANNELS_INFO (10016 B) */
    uint8_t cinfo[TB376FC_A11_CHANNELS_INFO_BYTES];
    uint32_t cilen = sizeof(cinfo);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, TB376FC_A11_IOC_CHANNELS_INFO, &val, cinfo, &cilen, sizeof(cinfo), 300u, &act) == 0);
    assert(cilen == TB376FC_A11_CHANNELS_INFO_BYTES && rd32(cinfo + 0) == 1u && rd16(cinfo + 12) == 0u);

    /* Power OFF while associated MUST clear association AND emit DISASSOC_REQ + POWER_CHANGED */
    uint8_t pwr_off[TB376FC_A11_POWER_BYTES];
    memset(pwr_off, 0, sizeof(pwr_off));
    pwr_off[0] = 1u; pwr_off[4] = 1u; pwr_off[8] = 0u;
    uint32_t plen = sizeof(pwr_off);
    assert(st.associated == 1u);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_POWER, &val, pwr_off, &plen, sizeof(pwr_off), 310u, &act) == 0);
    assert((act & TB376FC_A11_ACT_POWER_CHANGED) != 0u);
    assert((act & TB376FC_A11_ACT_DISASSOC_REQ) != 0u);
    assert(st.power_on == 0u && st.associated == 0u && st.cur_ssid_len == 0u);

    /* Unknown IOC logged once only (deduped) */
    const uint32_t before = gLogCount;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, 499, &val, NULL, &zero_len, 0u, 300u, &act) == TB376FC_A11_ERR_EOPNOTSUPP);
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 0, 499, &val, NULL, &zero_len, 0u, 300u, &act) == TB376FC_A11_ERR_EOPNOTSUPP);
    assert(gLogCount == before + 1u);
}

static uint32_t sim_read_event_ring(
    const uint8_t *ring,
    uint32_t ring_size,
    uint32_t rd,
    uint32_t wr,
    uint32_t *out_ev,
    uint8_t *out_payload,
    uint32_t *out_len) {
    assert(rd != wr);
    while (rd != wr) {
        if (rd32(ring + rd) == TB376FC_A11_EVRING_PAD_WORD || (ring_size - rd) < 48u) {
            rd = (rd + 4u) % ring_size;
            continue;
        }
        assert(rd32(ring + rd + 0x00u) == TB376FC_A11_EVRING_STATE_READY);
        const uint16_t plen = rd16(ring + rd + 0x18u);
        const uint16_t pad = rd16(ring + rd + 0x1au);
        *out_ev = rd32(ring + rd + 0x1cu);
        assert(strcmp((const char *)(ring + rd + 0x20u), "en1") == 0);
        const uint32_t p_off = (rd + 48u) % ring_size;
        if (plen > 0u) {
            const uint32_t first = ring_size - p_off;
            if (plen <= first) {
                memcpy(out_payload, ring + p_off, plen);
            } else {
                memcpy(out_payload, ring + p_off, first);
                memcpy(out_payload + first, ring, plen - first);
            }
        }
        *out_len = plen;
        const uint32_t next_rd = (rd + 48u + plen + pad) % ring_size;
        assert((next_rd & 3u) == 0u);
        return next_rd;
    }
    assert(0 && "no event found");
    return rd;
}

static void test_event_ring_24a446_abi(void) {
    uint8_t ring[1024];
    memset(ring, 0, sizeof(ring));
    uint32_t rd = 0u, wr = 0u, next_wr = 0u;

    /* 1) 6-byte BSSID event -> pad=2 -> rec=56B */
    const uint8_t bssid[6] = {0x92u, 0xa6u, 0x37u, 0x1du, 0x21u, 0x77u};
    assert(tb376fc_wifi_a11_event_ring_write(
        ring, sizeof(ring), rd, wr, 1u, 10ull, 200ull,
        TB376FC_A11_M_BSSID_CHANGED, "en1", bssid, 6u, &next_wr) == 1);
    assert(next_wr == 56u);
    wr = next_wr;

    /* 2) Full 540-byte M_ASSOC_DONE payload */
    uint8_t ares[TB376FC_A11_ASSOC_RESULT_BYTES];
    tb376fc_wifi_a11_encode_assoc_result_ex(TB376FC_A11_ASSOC_RES_SUCCESS, bssid, -44, 0u, 0u, 0u, ares);
    assert(tb376fc_wifi_a11_event_ring_write(
        ring, sizeof(ring), rd, wr, 2u, 10ull, 300ull,
        TB376FC_A11_M_ASSOC_DONE, "en1", ares, sizeof(ares), &next_wr) == 1);
    assert(next_wr == 56u + 48u + 540u);
    wr = next_wr;

    /* Ring full check: another 540B record (588B) won't fit in 1024 - 644 - 4 = 376B */
    assert(tb376fc_wifi_a11_event_ring_write(
        ring, sizeof(ring), rd, wr, 3u, 10ull, 400ull,
        TB376FC_A11_M_ASSOC_DONE, "en1", ares, sizeof(ares), &next_wr) == 0);

    /* Drain both records */
    uint32_t ev = 0u, out_len = 0u;
    uint8_t out_pay[600];
    rd = sim_read_event_ring(ring, sizeof(ring), rd, wr, &ev, out_pay, &out_len);
    assert(ev == TB376FC_A11_M_BSSID_CHANGED && out_len == 6u && memcmp(out_pay, bssid, 6u) == 0);
    rd = sim_read_event_ring(ring, sizeof(ring), rd, wr, &ev, out_pay, &out_len);
    assert(ev == TB376FC_A11_M_ASSOC_DONE && out_len == 540u && memcmp(out_pay, ares, 540u) == 0);
    assert(rd == wr);

    /* 3) Split-payload wraparound (wr=644 -> payload crosses 1024 -> wraps to 0) */
    assert(tb376fc_wifi_a11_event_ring_write(
        ring, sizeof(ring), rd, wr, 3u, 11ull, 500ull,
        TB376FC_A11_M_ASSOC_DONE, "en1", ares, sizeof(ares), &next_wr) == 1);
    wr = next_wr;
    assert(wr == (644u + 588u) % 1024u);
    rd = sim_read_event_ring(ring, sizeof(ring), rd, wr, &ev, out_pay, &out_len);
    assert(ev == TB376FC_A11_M_ASSOC_DONE && out_len == 540u && memcmp(out_pay, ares, 540u) == 0);
    assert(rd == wr);

    /* 4) Tail < 48B padding wraparound (force wr = 1004 -> 20B tail filled with 'P'=80) */
    rd = 1004u;
    wr = 1004u;
    const uint32_t sc0 = 0u;
    assert(tb376fc_wifi_a11_event_ring_write(
        ring, sizeof(ring), rd, wr, 4u, 12ull, 600ull,
        TB376FC_A11_M_SCAN_DONE, "en1", (const uint8_t *)&sc0, 4u, &next_wr) == 1);
    assert(rd32(ring + 1004u) == TB376FC_A11_EVRING_PAD_WORD);
    assert(rd32(ring + 1020u) == TB376FC_A11_EVRING_PAD_WORD);
    assert(next_wr == 52u);
    wr = next_wr;
    rd = sim_read_event_ring(ring, sizeof(ring), rd, wr, &ev, out_pay, &out_len);
    assert(ev == TB376FC_A11_M_SCAN_DONE && out_len == 4u && rd32(out_pay) == 0u && rd == 52u);

    /* 5) Exact ring_size - 48 metadata boundary + 0-byte payload */
    rd = 1024u - 48u;
    wr = 1024u - 48u;
    assert(tb376fc_wifi_a11_event_ring_write(
        ring, sizeof(ring), rd, wr, 5u, 13ull, 700ull,
        TB376FC_A11_M_POWER_CHANGED, "en1", NULL, 0u, &next_wr) == 1);
    assert(next_wr == 0u);
    wr = next_wr;
    rd = sim_read_event_ring(ring, sizeof(ring), rd, wr, &ev, out_pay, &out_len);
    assert(ev == TB376FC_A11_M_POWER_CHANGED && out_len == 0u && rd == 0u);
}

static void test_unassoc_scan_ttl_interactive_and_abort_cooldown(void) {
    Tb376fcWifiA11State st;
    tb376fc_wifi_a11_init(&st, NULL, test_log_cb, NULL);

    Tb376fcWifiA11Ap ap;
    memset(&ap, 0, sizeof(ap));
    ap.bssid[0] = 0x10u; ap.bssid[5] = 0x55u;
    memcpy(ap.ssid, "LabAP", 5u);
    ap.ssid_len = 5u;
    ap.channel = 36u;
    ap.band_5ghz = 1u;
    ap.rssi_dbm = -52;
    tb376fc_wifi_a11_set_aps(&st, &ap, 1u, 10000ull);

    uint8_t sreq[TB376FC_A11_SCAN_REQ_BYTES];
    memset(sreq, 0, sizeof(sreq));
    uint32_t slen = sizeof(sreq);
    int32_t val = 0;
    uint32_t act = 0u;

    /* 1) Sustained unassociated background scans (streak >= 3) switch OTA TTL to 180s */
    for (uint32_t i = 0u; i < 3u; ++i) {
        act = 0u;
        assert(tb376fc_wifi_a11_handle_ioctl(
            &st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 12000ull + i * 2000ull, &act) == 0);
        assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u);
        assert((act & TB376FC_A11_ACT_START_HW_SCAN) == 0u);
    }
    assert(st.interactive_scan_hint == 0u);
    /* At age=35s, age=90s, and age=179.999s -> cached only, no background 4.5s RF rescan */
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 45000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u && (act & TB376FC_A11_ACT_START_HW_SCAN) == 0u);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 100000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_START_HW_SCAN) == 0u);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 189999ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_START_HW_SCAN) == 0u);
    /* At age=180s -> unassociated periodic background OTA rescan fires (WITHOUT ACT_HW_SCAN_INTERACTIVE) */
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 190000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u &&
           (act & TB376FC_A11_ACT_START_HW_SCAN) != 0u &&
           (act & TB376FC_A11_ACT_HW_SCAN_INTERACTIVE) == 0u);

    /* 2) Interactive triggers emit ACT_SCAN_INTERACTIVE and restore 30s OTA TTL + ACT_HW_SCAN_INTERACTIVE */
    tb376fc_wifi_a11_set_aps(&st, &ap, 1u, 100000ull);
    st.interactive_scan_hint = 0u;
    uint8_t app_state[2] = {1u, 0u};
    uint32_t as_len = 2u;
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_APP_STATE, &val, app_state, &as_len, sizeof(app_state), 130000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_SCAN_INTERACTIVE) != 0u && st.interactive_scan_hint == 1u);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 130000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u &&
           (act & TB376FC_A11_ACT_START_HW_SCAN) != 0u &&
           (act & TB376FC_A11_ACT_HW_SCAN_INTERACTIVE) != 0u);
    assert(st.interactive_scan_hint == 0u);

    /* SCANCACHE_CLEAR, DISPLAY_STATE (val!=0 ONLY!), and POWER 0->1 emit ACT_SCAN_INTERACTIVE */
    uint32_t zero_len = 0u;
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCANCACHE_CLEAR, &val, NULL, &zero_len, 0u, 131000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_SCAN_INTERACTIVE) != 0u && st.interactive_scan_hint == 1u);
    /* Display OFF (SET IOC_365 val=0 right before S2Idle) MUST NOT reset hint/streak or emit ACT_SCAN_INTERACTIVE! */
    st.interactive_scan_hint = 0u;
    st.unassoc_scan_streak = 4u;
    int32_t disp0 = 0, disp1 = 1;
    uint8_t disp_buf_off[4] = {0u, 0u, 0u, 0u};
    uint8_t disp_buf_on[4] = {1u, 0u, 0u, 0u};
    uint32_t disp_buf_len = 4u;
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_DISPLAY_STATE, &disp0, NULL, &zero_len, 0u, 131500ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_SCAN_INTERACTIVE) == 0u && st.interactive_scan_hint == 0u && st.unassoc_scan_streak == 4u);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_DISPLAY_STATE, &disp1, disp_buf_off, &disp_buf_len, sizeof(disp_buf_off), 131600ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_SCAN_INTERACTIVE) == 0u && st.interactive_scan_hint == 0u && st.unassoc_scan_streak == 4u);
    /* Display ON (SET IOC_365 val=1 / buf=1) emits ACT_SCAN_INTERACTIVE (resets scan pacer to 45 ms cached APs)
     * while PRESERVING interactive_scan_hint==0 & 180s unassociated OTA RF TTL (kills post-wake sleep-scan-aborted!) */
    tb376fc_wifi_a11_set_aps(&st, &ap, 1u, 100000ull);
    st.interactive_scan_hint = 0u;
    st.unassoc_scan_streak = 4u;
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_DISPLAY_STATE, &disp1, NULL, &zero_len, 0u, 278000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_SCAN_INTERACTIVE) != 0u && st.interactive_scan_hint == 0u && st.unassoc_scan_streak == 4u);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_DISPLAY_STATE, &disp0, disp_buf_on, &disp_buf_len, sizeof(disp_buf_on), 278000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_SCAN_INTERACTIVE) != 0u && st.interactive_scan_hint == 0u && st.unassoc_scan_streak == 4u);
    /* Post-wake SCAN_REQ at age=178s (< 180s): instant cached APs ONLY, NO redundant 4.5s RF scan! */
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 278000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u && (act & TB376FC_A11_ACT_START_HW_SCAN) == 0u);
    /* Once age reaches 180s, background OTA RF rescan fires cleanly (non-interactive) */
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 280000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u &&
           (act & TB376FC_A11_ACT_START_HW_SCAN) != 0u &&
           (act & TB376FC_A11_ACT_HW_SCAN_INTERACTIVE) == 0u);
    /* Explicit Settings -> Wi-Fi (IOC_APP_STATE) after panel wake STILL restores 30s OTA RF TTL immediately */
    tb376fc_wifi_a11_set_aps(&st, &ap, 1u, 100000ull);
    st.interactive_scan_hint = 0u;
    st.unassoc_scan_streak = 4u;
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_DISPLAY_STATE, &disp1, NULL, &zero_len, 0u, 132000ull, &act) == 0);
    assert(st.interactive_scan_hint == 0u);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_APP_STATE, &val, app_state, &as_len, sizeof(app_state), 132000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_SCAN_INTERACTIVE) != 0u && st.interactive_scan_hint == 1u && st.unassoc_scan_streak == 0u);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 132000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u &&
           (act & TB376FC_A11_ACT_START_HW_SCAN) != 0u &&
           (act & TB376FC_A11_ACT_HW_SCAN_INTERACTIVE) != 0u);
    int32_t pwr0 = 0, pwr1 = 1;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_POWER, &pwr0, NULL, &zero_len, 0u, 133000ull, &act) == 0);
    st.interactive_scan_hint = 0u;
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_POWER, &pwr1, NULL, &zero_len, 0u, 134000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_POWER_CHANGED) != 0u && (act & TB376FC_A11_ACT_SCAN_INTERACTIVE) != 0u && st.interactive_scan_hint == 1u);

    /* 3) sleep-scan-aborted enforces 15s cooldown (survives DISPLAY_STATE wake, cleared on expiry or APP_STATE) */
    tb376fc_wifi_a11_set_aps(&st, &ap, 1u, 100000ull);
    st.interactive_scan_hint = 0u;
    tb376fc_wifi_a11_note_hw_scan_aborted(&st, 280000ull);
    assert(st.scan_abort_cooldown_until_ms == 295000ull);
    /* Panel wake (IOC_DISPLAY_STATE val=1) preserves 15s abort cooldown so rapid sleep->wake->sleep won't abort-loop */
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_DISPLAY_STATE, &disp1, NULL, &zero_len, 0u, 285000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_SCAN_INTERACTIVE) != 0u && st.scan_abort_cooldown_until_ms == 295000ull);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 294999ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u && (act & TB376FC_A11_ACT_START_HW_SCAN) == 0u);
    /* After 15s cooldown expires (and age >= 180s) -> HW rescan allowed again */
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 295000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_START_HW_SCAN) != 0u && (act & TB376FC_A11_ACT_HW_SCAN_INTERACTIVE) == 0u);

    /* Explicit Settings -> Wi-Fi (IOC_APP_STATE) overrides abort cooldown immediately */
    tb376fc_wifi_a11_note_hw_scan_aborted(&st, 300000ull);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_APP_STATE, &val, app_state, &as_len, sizeof(app_state), 301000ull, &act) == 0);
    assert(st.scan_abort_cooldown_until_ms == 0ull);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 301000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_START_HW_SCAN) != 0u && (act & TB376FC_A11_ACT_HW_SCAN_INTERACTIVE) != 0u);

    /* 4) Associated state keeps 30s OTA TTL + ACT_HW_SCAN_INTERACTIVE even after streak >= 3 */
    tb376fc_wifi_a11_set_aps(&st, &ap, 1u, 300000ull);
    tb376fc_wifi_a11_complete_assoc(&st, TB376FC_A11_ASSOC_RES_SUCCESS, 0u, &ap, 1u, 8u, 433u);
    st.interactive_scan_hint = 0u;
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 330000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u &&
           (act & TB376FC_A11_ACT_START_HW_SCAN) != 0u &&
           (act & TB376FC_A11_ACT_HW_SCAN_INTERACTIVE) != 0u);

    /* 5) Empty AP cache (ap_count == 0) NEVER suppresses immediate foreground HW scan even after abort */
    Tb376fcWifiA11State st0;
    tb376fc_wifi_a11_init(&st0, NULL, test_log_cb, NULL);
    tb376fc_wifi_a11_set_aps(&st0, NULL, 0u, 10000ull);
    tb376fc_wifi_a11_note_hw_scan_aborted(&st0, 20000ull);
    assert(st0.scan_abort_cooldown_until_ms == 0ull);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(&st0, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 21000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) == 0u &&
           (act & TB376FC_A11_ACT_START_HW_SCAN) != 0u &&
           (act & TB376FC_A11_ACT_HW_SCAN_INTERACTIVE) != 0u);
}

static void test_bmiss_eviction_immediate_rescan(void) {
    Tb376fcWifiA11State st;
    tb376fc_wifi_a11_init(&st, NULL, test_log_cb, NULL);

    Tb376fcWifiA11Ap aps[2];
    memset(aps, 0, sizeof(aps));
    aps[0].bssid[0] = 0x10u; aps[0].bssid[5] = 0x01u;
    memcpy(aps[0].ssid, "HomeAP", 6u);
    aps[0].ssid_len = 6u;
    aps[0].channel = 36u;
    aps[0].band_5ghz = 1u;
    aps[0].rssi_dbm = -50;

    aps[1].bssid[0] = 0x10u; aps[1].bssid[5] = 0x02u;
    memcpy(aps[1].ssid, "NeighborAP", 10u);
    aps[1].ssid_len = 10u;
    aps[1].channel = 6u;
    aps[1].band_5ghz = 0u;
    aps[1].rssi_dbm = -68;

    /* Initial real OTA scan populates both APs and associates to HomeAP */
    tb376fc_wifi_a11_set_aps(&st, aps, 2u, 100000ull);
    tb376fc_wifi_a11_complete_assoc(
        &st, TB376FC_A11_ASSOC_RES_SUCCESS, 0u, &aps[0],
        TB376FC_A11_AUTH_LOWER_OPEN, TB376FC_A11_AUTH_UPPER_WPA2_PSK, 433u);
    /* Simulate background state where interactive hint had decayed and abort cooldown existed */
    st.interactive_scan_hint = 0u;
    st.unassoc_scan_streak = 4u;
    st.scan_abort_cooldown_until_ms = 120000ull;

    /* Unexpected BMISS teardown: cache-only eviction of HomeAP (leaving NeighborAP) + markDisconnected + interactive hint */
    tb376fc_wifi_a11_set_aps_ex(&st, &aps[1], 1u, 105000ull, 0u);
    assert(st.ap_count == 1u);
    assert(memcmp(st.aps[0].bssid, aps[1].bssid, 6u) == 0);
    assert(st.hw_ready == 1u);
    assert(st.last_hw_scan_ms == 0ull); /* Must NOT stamp 105000ms as an OTA RF scan! */

    tb376fc_wifi_a11_mark_disconnected(&st);
    tb376fc_wifi_a11_note_interactive_scan(&st, 1u);
    assert(st.associated == 0u && st.state == TB376FC_A11_S_INIT);
    assert(st.interactive_scan_hint == 1u && st.unassoc_scan_streak == 0u);
    assert(st.scan_abort_cooldown_until_ms == 0ull);

    /* wifid immediately responds to M_LINK_CHANGED(down) with SET IOC_10 (+50ms):
     * MUST trigger a fresh interactive OTA RF scan instead of locking out for 180s! */
    uint8_t sreq[TB376FC_A11_SCAN_REQ_BYTES];
    memset(sreq, 0, sizeof(sreq));
    uint32_t slen = sizeof(sreq);
    int32_t val = 0;
    uint32_t act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(
        &st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 105050ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_START_HW_SCAN) != 0u);
    assert((act & TB376FC_A11_ACT_HW_SCAN_INTERACTIVE) != 0u);

    /* Early-uptime regression check (now_ms < 30s TTL): last_hw_scan_ms == 0 still triggers immediately */
    tb376fc_wifi_a11_set_aps(&st, aps, 2u, 4000ull);
    tb376fc_wifi_a11_set_aps_ex(&st, &aps[1], 1u, 5000ull, 0u);
    assert(st.last_hw_scan_ms == 0ull);
    tb376fc_wifi_a11_mark_disconnected(&st);
    tb376fc_wifi_a11_note_interactive_scan(&st, 1u);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(
        &st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 5050ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_START_HW_SCAN) != 0u);
    assert((act & TB376FC_A11_ACT_HW_SCAN_INTERACTIVE) != 0u);

    /* Once the real OTA RF scan completes (from_hw_scan=1), last_hw_scan_ms is stamped and normal TTL applies */
    tb376fc_wifi_a11_set_aps_ex(&st, aps, 2u, 109000ull, 1u);
    assert(st.ap_count == 2u && st.last_hw_scan_ms == 109000ull);
    act = 0u;
    assert(tb376fc_wifi_a11_handle_ioctl(
        &st, 1, TB376FC_A11_IOC_SCAN_REQ, &val, sreq, &slen, sizeof(sreq), 110000ull, &act) == 0);
    assert((act & TB376FC_A11_ACT_POST_SCAN_DONE_NOW) != 0u);
    assert((act & TB376FC_A11_ACT_START_HW_SCAN) == 0u);
}

int main(void) {
    test_struct_sizes_and_power();
    test_scan_result_24a446_wire_layout();
    test_caps_chans_state_and_assoc();
    test_event_ring_24a446_abi();
    test_unassoc_scan_ttl_interactive_and_abort_cooldown();
    test_bmiss_eviction_immediate_rescan();
    printf("PASS [test_wifi_apple80211]: WIFI APPLE80211 UNIT TESTS PASSED (logs=%u)\n", gLogCount);
    return 0;
}
