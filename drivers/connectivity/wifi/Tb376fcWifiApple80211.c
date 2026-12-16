/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Native iPadOS 27 (24A446) Apple80211 Protocol Engine
 *
 * Pure freestanding C11 implementation:
 *   - 0 libc/WC builtins (_bzero/_memset/_memcpy/_memmove/_bcopy)
 *   - 0 FP/SIMD, 0 dc zva, 0 dynamic allocations
 *   - Every struct offset verified directly against 24A446 IO80211.framework
 */
#include "Tb376fcWifiApple80211.h"

static void a11_zero(void *dst, size_t n) {
    volatile uint8_t *p = (volatile uint8_t *)dst;
    for (size_t i = 0u; i < n; ++i) {
        p[i] = 0u;
    }
}

static void a11_copy(void *dst, const void *src, size_t n) {
    volatile uint8_t *d = (volatile uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    for (size_t i = 0u; i < n; ++i) {
        d[i] = s[i];
    }
}

static void a11_wr_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static void a11_wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static void a11_wr_le64(uint8_t *p, uint64_t v) {
    a11_wr_le32(p, (uint32_t)(v & 0xffffffffu));
    a11_wr_le32(p + 4u, (uint32_t)(v >> 32));
}

static uint16_t a11_rd_le16(const uint8_t *p) {
    return (uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8);
}

static uint32_t a11_rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static size_t a11_append_str(char *dst, size_t pos, size_t cap, const char *s) {
    if (!dst || cap == 0u || !s) return pos;
    while (*s != '\0' && pos + 1u < cap) {
        dst[pos++] = *s++;
    }
    dst[pos] = '\0';
    return pos;
}

static size_t a11_append_u32(char *dst, size_t pos, size_t cap, uint32_t v) {
    char rev[12];
    size_t n = 0u;
    if (v == 0u) {
        rev[n++] = '0';
    } else {
        while (v != 0u && n < sizeof(rev)) {
            rev[n++] = (char)('0' + (v % 10u));
            v /= 10u;
        }
    }
    while (n > 0u && pos + 1u < cap) {
        dst[pos++] = rev[--n];
    }
    if (pos < cap) dst[pos] = '\0';
    return pos;
}

static void a11_log_unknown(Tb376fcWifiA11State *st, int is_set, int32_t req_type, uint32_t len) {
    if (!st || !st->log_fn) return;
    if (req_type >= 0 && req_type < 640) {
        uint32_t *bm = is_set ? st->seen_unknown_set : st->seen_unknown_get;
        const uint32_t word = (uint32_t)req_type >> 5;
        const uint32_t bit = 1u << ((uint32_t)req_type & 31u);
        if ((bm[word] & bit) != 0u) {
            return;
        }
        bm[word] |= bit;
    }
    char line[128];
    size_t pos = 0u;
    line[0] = '\0';
    pos = a11_append_str(line, pos, sizeof(line), "[tb376fc-wifi-a11] unsup ");
    pos = a11_append_str(line, pos, sizeof(line), is_set ? "SET" : "GET");
    pos = a11_append_str(line, pos, sizeof(line), " ioc=");
    pos = a11_append_u32(line, pos, sizeof(line), (uint32_t)(req_type < 0 ? 0 : req_type));
    pos = a11_append_str(line, pos, sizeof(line), " len=");
    (void)a11_append_u32(line, pos, sizeof(line), len);
    st->log_fn(st->log_ctx, line);
}

static uint32_t a11_channel_flags(uint8_t ch, uint8_t band_5ghz) {
    if (band_5ghz || ch > 14u) {
        uint32_t f = TB376FC_A11_C_FLAG_5GHZ | TB376FC_A11_C_FLAG_20MHZ | TB376FC_A11_C_FLAG_ACTIVE;
        if (ch >= 52u && ch <= 144u) {
            f |= TB376FC_A11_C_FLAG_DFS;
        }
        return f;
    }
    return TB376FC_A11_C_FLAG_2GHZ | TB376FC_A11_C_FLAG_20MHZ | TB376FC_A11_C_FLAG_ACTIVE;
}

static void a11_set_cap_bit(uint8_t caps[TB376FC_A11_CARD_CAPS_BYTES], uint32_t bit) {
    const uint32_t byte_idx = bit >> 3;
    if (byte_idx < TB376FC_A11_CARD_CAPS_BYTES) {
        caps[byte_idx] |= (uint8_t)(1u << (bit & 7u));
    }
}

void tb376fc_wifi_a11_init(
    Tb376fcWifiA11State *st,
    const uint8_t sta_mac[6],
    Tb376fcWifiA11LogFn log_fn,
    void *log_ctx) {
    if (!st) return;
    a11_zero(st, sizeof(*st));
    st->initialized = 1u;
    st->power_on = 1u;
    st->state = TB376FC_A11_S_INIT;
    st->country_code[0] = 'C';
    st->country_code[1] = 'N';
    st->country_code[2] = '\0';
    st->country_code[3] = '\0';
    st->cur_channel = 1u;
    st->cur_rssi_dbm = -60;
    st->interactive_scan_hint = 1u;
    st->log_fn = log_fn;
    st->log_ctx = log_ctx;
    if (sta_mac) {
        a11_copy(st->sta_mac, sta_mac, 6u);
    } else {
        st->sta_mac[0] = 0x02u;
        st->sta_mac[1] = 0x37u;
        st->sta_mac[2] = 0x6fu;
        st->sta_mac[3] = 0xc7u;
        st->sta_mac[4] = 0x75u;
        st->sta_mac[5] = 0x01u;
    }
}

void tb376fc_wifi_a11_set_mac(Tb376fcWifiA11State *st, const uint8_t sta_mac[6]) {
    if (!st || !sta_mac) return;
    a11_copy(st->sta_mac, sta_mac, 6u);
}

void tb376fc_wifi_a11_set_aps_ex(
    Tb376fcWifiA11State *st,
    const Tb376fcWifiA11Ap *aps,
    uint32_t count,
    uint64_t now_ms,
    uint32_t from_hw_scan) {
    if (!st) return;
    if (count > TB376FC_A11_MAX_APS) {
        count = TB376FC_A11_MAX_APS;
    }
    uint32_t kept = 0u;
    for (uint32_t i = 0u; i < count && aps != NULL; ++i) {
        const Tb376fcWifiA11Ap *src = &aps[i];
        /* Skip all-zero BSSID entries */
        if ((src->bssid[0] | src->bssid[1] | src->bssid[2] |
             src->bssid[3] | src->bssid[4] | src->bssid[5]) == 0u) {
            continue;
        }
        a11_copy(&st->aps[kept], src, sizeof(Tb376fcWifiA11Ap));
        if (st->aps[kept].ssid_len > 32u) {
            st->aps[kept].ssid_len = 32u;
        }
        if (st->aps[kept].rsn_ie_len > sizeof(st->aps[kept].rsn_ie)) {
            st->aps[kept].rsn_ie_len = (uint8_t)sizeof(st->aps[kept].rsn_ie);
        }
        ++kept;
    }
    st->ap_count = kept;
    st->scan_cursor = 0u;
    st->beacon_scan_cursor = 0u;
    st->scan_generation += 1u;
    if (from_hw_scan != 0u) {
        st->scan_in_progress = 0u;
        st->last_hw_scan_ms = now_ms;
        st->scan_abort_cooldown_until_ms = 0ull;
        st->hw_ready = 1u;
        if (st->state == TB376FC_A11_S_SCAN) {
            st->state = st->associated ? TB376FC_A11_S_RUN : TB376FC_A11_S_INIT;
        }
    } else {
        /* Cache-only mutation (e.g. teardown BSSID eviction): never stamp
         * last_hw_scan_ms as if an OTA RF scan just occurred; clear it so
         * the next SCAN_REQ triggers a fresh OTA refresh immediately. */
        st->last_hw_scan_ms = 0ull;
    }
}

void tb376fc_wifi_a11_set_aps(
    Tb376fcWifiA11State *st,
    const Tb376fcWifiA11Ap *aps,
    uint32_t count,
    uint64_t now_ms) {
    tb376fc_wifi_a11_set_aps_ex(st, aps, count, now_ms, 1u);
}

void tb376fc_wifi_a11_note_interactive_scan(
    Tb376fcWifiA11State *st,
    uint32_t clear_abort_cooldown) {
    if (!st) return;
    st->interactive_scan_hint = 1u;
    st->unassoc_scan_streak = 0u;
    if (clear_abort_cooldown != 0u) {
        st->scan_abort_cooldown_until_ms = 0ull;
    }
}

void tb376fc_wifi_a11_note_hw_scan_aborted(
    Tb376fcWifiA11State *st,
    uint64_t now_ms) {
    if (!st) return;
    st->scan_in_progress = 0u;
    if (st->state == TB376FC_A11_S_SCAN) {
        st->state = st->associated ? TB376FC_A11_S_RUN : TB376FC_A11_S_INIT;
    }
    if (st->ap_count > 0u) {
        st->scan_abort_cooldown_until_ms = now_ms + TB376FC_A11_HW_SCAN_ABORT_COOLDOWN_MS;
    }
}

void tb376fc_wifi_a11_complete_assoc(
    Tb376fcWifiA11State *st,
    uint32_t assoc_result,
    uint32_t ieee_status,
    const Tb376fcWifiA11Ap *ap,
    uint32_t auth_lower,
    uint32_t auth_upper,
    uint32_t rate_mbps) {
    if (!st) return;
    st->last_assoc_result = assoc_result;
    st->last_assoc_status = ieee_status;
    if (assoc_result == TB376FC_A11_ASSOC_RES_SUCCESS && ap != NULL) {
        st->associated = 1u;
        st->state = TB376FC_A11_S_RUN;
        st->conn_id += 1u;
        if (st->conn_id == 0u) st->conn_id = 1u;
        a11_copy(st->cur_bssid, ap->bssid, 6u);
        st->cur_ssid_len = (ap->ssid_len <= 32u) ? ap->ssid_len : 32u;
        a11_zero(st->cur_ssid, sizeof(st->cur_ssid));
        if (st->cur_ssid_len > 0u) a11_copy(st->cur_ssid, ap->ssid, st->cur_ssid_len);
        st->cur_channel = ap->channel ? ap->channel : 1u;
        st->cur_band_5ghz = ap->band_5ghz;
        st->cur_security = ap->security;
        st->cur_rssi_dbm = ap->rssi_dbm ? ap->rssi_dbm : (int16_t)-55;
        st->cur_beacon_int_tu = ap->beacon_int_tu ? ap->beacon_int_tu : 100u;
        st->cur_capab_info = ap->capab_info ? ap->capab_info : (uint16_t)(0x0001u | ((ap->security != 0u) ? 0x0010u : 0u));
        st->cur_auth_lower = auth_lower ? auth_lower : TB376FC_A11_AUTH_LOWER_OPEN;
        st->cur_auth_upper = auth_upper;
        st->cur_rate_mbps = rate_mbps ? rate_mbps : 72u;
        a11_zero(st->cur_rsn_ie, sizeof(st->cur_rsn_ie));
        st->cur_rsn_ie_len = (ap->rsn_ie_len <= sizeof(st->cur_rsn_ie)) ? ap->rsn_ie_len : (uint8_t)sizeof(st->cur_rsn_ie);
        if (st->cur_rsn_ie_len > 0u) a11_copy(st->cur_rsn_ie, ap->rsn_ie, st->cur_rsn_ie_len);
        st->last_deauth_reason = 0;
        a11_zero(st->last_deauth_bssid, 6u);
        st->last_deauth_valid = 0u;
    } else {
        st->associated = 0u;
        st->state = TB376FC_A11_S_INIT;
        st->cur_ssid_len = 0u;
        st->cur_auth_lower = 0u;
        st->cur_auth_upper = 0u;
        st->cur_rate_mbps = 0u;
        a11_zero(st->cur_bssid, 6u);
    }
}

void tb376fc_wifi_a11_mark_disconnected(Tb376fcWifiA11State *st) {
    if (!st) return;
    st->associated = 0u;
    st->state = TB376FC_A11_S_INIT;
    st->cur_ssid_len = 0u;
    st->cur_auth_lower = 0u;
    st->cur_auth_upper = 0u;
    st->cur_rate_mbps = 0u;
    a11_zero(st->cur_bssid, 6u);
}

void tb376fc_wifi_a11_encode_scan_result(
    const Tb376fcWifiA11Ap *ap,
    uint64_t timestamp,
    uint8_t out_buf[TB376FC_A11_SCAN_RESULT_BYTES]) {
    if (!ap || !out_buf) return;

    /* Preserve caller's 64-byte scan UUID at [2188..2251] (verified IO80211 0x28632e7ec) */
    uint8_t saved_uuid[64];
    a11_copy(saved_uuid, out_buf + TB376FC_A11_SCAN_RES_UUID_OFFSET, sizeof(saved_uuid));
    a11_zero(out_buf, TB376FC_A11_SCAN_RESULT_BYTES);
    a11_copy(out_buf + TB376FC_A11_SCAN_RES_UUID_OFFSET, saved_uuid, sizeof(saved_uuid));

    const uint8_t ch = ap->channel ? ap->channel : 1u;
    const int16_t rssi = (ap->rssi_dbm < -110 || ap->rssi_dbm > -5) ? (int16_t)-70 : ap->rssi_dbm;
    const int16_t noise = (int16_t)-95;
    const int16_t snr = (rssi > noise) ? (int16_t)(rssi - noise) : (int16_t)0;
    const uint16_t bint = ap->beacon_int_tu ? ap->beacon_int_tu : 100u;
    uint16_t cap = ap->capab_info;
    if (cap == 0u) {
        cap = 0x0001u | ((ap->security != 0u) ? 0x0010u : 0u);
    }

    /* Exact 24A446 offsets verified in parse_scan_result_to_CFDict (0x28630ea48) */
    a11_wr_le32(out_buf + 0u, 1u);                                    /* asr_version */
    a11_wr_le32(out_buf + 4u, 1u);                                    /* asr_channel.version */
    a11_wr_le32(out_buf + 8u, (uint32_t)ch);                          /* CHANNEL */
    a11_wr_le32(out_buf + 12u, a11_channel_flags(ch, ap->band_5ghz)); /* CHANNEL_FLAGS */
    a11_wr_le16(out_buf + 16u, 1u);                                   /* RSSI/NOISE/SNR valid gate */
    a11_wr_le16(out_buf + 18u, (uint16_t)noise);                      /* NOISE */
    a11_wr_le16(out_buf + 20u, (uint16_t)snr);                        /* SNR */
    a11_wr_le16(out_buf + 22u, (uint16_t)rssi);                       /* RSSI */
    a11_wr_le16(out_buf + 24u, bint);                                 /* BEACON_INT */
    a11_wr_le16(out_buf + 26u, cap);                                  /* CAPABILITIES */
    a11_copy(out_buf + 28u, ap->bssid, 6u);                           /* BSSID */

    if (ap->band_5ghz || ch > 14u) {
        static const uint32_t rates_5g[8] = {6u, 9u, 12u, 18u, 24u, 36u, 48u, 54u};
        out_buf[34] = 8u;
        for (uint32_t i = 0u; i < 8u; ++i) {
            a11_wr_le32(out_buf + 36u + i * 4u, rates_5g[i]);
        }
    } else {
        static const uint32_t rates_2g[12] = {1u, 2u, 5u, 11u, 6u, 9u, 12u, 18u, 24u, 36u, 48u, 54u};
        out_buf[34] = 12u;
        for (uint32_t i = 0u; i < 12u; ++i) {
            a11_wr_le32(out_buf + 36u + i * 4u, rates_2g[i]);
        }
    }

    const uint8_t slen = (ap->ssid_len <= 32u) ? ap->ssid_len : 32u;
    out_buf[96] = slen;
    if (slen > 0u) {
        a11_copy(out_buf + 97u, ap->ssid, slen);
    }
    a11_wr_le32(out_buf + 132u, 0u);  /* age */
    out_buf[136] = 0u;                /* flags */

    /* Build standards-compliant inline 802.11 IEs at offset +140 (max 2048 B) */
    uint8_t *ie = out_buf + 140u;
    uint16_t ie_pos = 0u;

    /* IE 0x00: SSID */
    ie[ie_pos++] = 0x00u;
    ie[ie_pos++] = slen;
    if (slen > 0u) {
        a11_copy(ie + ie_pos, ap->ssid, slen);
        ie_pos = (uint16_t)(ie_pos + slen);
    }

    /* IE 0x01: Supported Rates */
    if (ap->band_5ghz || ch > 14u) {
        static const uint8_t sr5[8] = {0x8cu, 0x12u, 0x98u, 0x24u, 0xb0u, 0x48u, 0x60u, 0x6cu};
        ie[ie_pos++] = 0x01u;
        ie[ie_pos++] = 8u;
        a11_copy(ie + ie_pos, sr5, 8u);
        ie_pos = (uint16_t)(ie_pos + 8u);
    } else {
        static const uint8_t sr2[8] = {0x82u, 0x84u, 0x8bu, 0x96u, 0x0cu, 0x12u, 0x18u, 0x24u};
        ie[ie_pos++] = 0x01u;
        ie[ie_pos++] = 8u;
        a11_copy(ie + ie_pos, sr2, 8u);
        ie_pos = (uint16_t)(ie_pos + 8u);
        /* IE 0x03: DS Parameter Set */
        ie[ie_pos++] = 0x03u;
        ie[ie_pos++] = 1u;
        ie[ie_pos++] = ch;
    }

    /* IE 0x30: Real captured RSN IE (or synthesized WPA2-PSK RSN IE if beacon lacked raw copy) */
    if (ap->rsn_ie_len >= 4u && ap->rsn_ie_len <= 128u && ap->rsn_ie[0] == 0x30u &&
        (uint32_t)ie_pos + ap->rsn_ie_len <= 2048u) {
        a11_copy(ie + ie_pos, ap->rsn_ie, ap->rsn_ie_len);
        ie_pos = (uint16_t)(ie_pos + ap->rsn_ie_len);
    } else if (ap->security >= 3u) {
        /* Standard WPA2-PSK CCMP RSN IE (22 bytes) */
        static const uint8_t wpa2_rsn[22] = {
            0x30u, 0x14u,
            0x01u, 0x00u,                         /* RSN version 1 */
            0x00u, 0x0fu, 0xacu, 0x04u,           /* Group cipher: CCMP */
            0x01u, 0x00u,                         /* Pairwise count = 1 */
            0x00u, 0x0fu, 0xacu, 0x04u,           /* Pairwise cipher: CCMP */
            0x01u, 0x00u,                         /* AKM count = 1 */
            0x00u, 0x0fu, 0xacu, 0x02u,           /* AKM: PSK */
            0x00u, 0x00u,                         /* RSN capabilities */
        };
        a11_copy(ie + ie_pos, wpa2_rsn, sizeof(wpa2_rsn));
        ie_pos = (uint16_t)(ie_pos + sizeof(wpa2_rsn));
    } else if (ap->security == 2u) {
        /* Legacy WPA1-PSK TKIP Vendor IE (24 bytes) */
        static const uint8_t wpa1_ie[24] = {
            0xddu, 0x16u,
            0x00u, 0x50u, 0xf2u, 0x01u,           /* Microsoft WPA OUI + type 1 */
            0x01u, 0x00u,                         /* WPA version 1 */
            0x00u, 0x50u, 0xf2u, 0x02u,           /* Group cipher: TKIP */
            0x01u, 0x00u, 0x00u, 0x50u, 0xf2u, 0x02u,
            0x01u, 0x00u, 0x00u, 0x50u, 0xf2u, 0x02u,
        };
        a11_copy(ie + ie_pos, wpa1_ie, sizeof(wpa1_ie));
        ie_pos = (uint16_t)(ie_pos + sizeof(wpa1_ie));
    }

    a11_wr_le16(out_buf + 138u, ie_pos); /* asr_ie_len */
    a11_wr_le64(out_buf + 2256u, timestamp);
}

void tb376fc_wifi_a11_encode_assoc_result_ex(
    uint32_t result_code,
    const uint8_t bssid[6],
    int32_t rssi_dbm,
    uint32_t auth_status,
    uint32_t assoc_status,
    uint32_t supp_status,
    uint8_t out_buf[TB376FC_A11_ASSOC_RESULT_BYTES]) {
    if (!out_buf) return;
    a11_zero(out_buf, TB376FC_A11_ASSOC_RESULT_BYTES);
    /* Verified 24A446 __dispatchAsyncAssocEvent (0x286339b90): 540 bytes (0x21c)
     * entry[0] (52B @ +0x00): +0x00 bssid[6], +0x08 substate_flags, +0x0c auth_status,
     * +0x14 assoc_status, +0x24 supplicant_status, +0x2c join_rssi(s32)
     * +0x208 join_status(0=ok), +0x210 extended_status(0=ok), +0x214 result(1=SUCCESS), +0x218 validity(1) */
    if (bssid) {
        a11_copy(out_buf + 0x00u, bssid, 6u);
    }
    a11_wr_le32(out_buf + 0x08u, (result_code == TB376FC_A11_ASSOC_RES_SUCCESS) ? 0x0fu : 0u);
    a11_wr_le32(out_buf + 0x0cu, auth_status);
    a11_wr_le32(out_buf + 0x14u, assoc_status);
    a11_wr_le32(out_buf + 0x24u, supp_status);
    a11_wr_le32(out_buf + 0x2cu, (uint32_t)rssi_dbm);
    a11_wr_le32(out_buf + 0x208u, (result_code == TB376FC_A11_ASSOC_RES_SUCCESS) ? 0u : 1u);
    a11_wr_le32(out_buf + 0x210u, 0u);
    a11_wr_le32(out_buf + 0x214u, result_code);
    a11_wr_le32(out_buf + 0x218u, 1u);
}

void tb376fc_wifi_a11_encode_assoc_result(
    uint32_t result_code,
    uint8_t out_buf[TB376FC_A11_ASSOC_RESULT_BYTES]) {
    tb376fc_wifi_a11_encode_assoc_result_ex(result_code, NULL, -55, 0u, 0u, 0u, out_buf);
}

void tb376fc_wifi_a11_encode_link_changed(
    uint8_t is_link_down,
    int32_t rssi_dbm,
    int16_t noise_dbm,
    uint32_t reason,
    uint8_t out_buf[TB376FC_A11_LINK_CHANGED_BYTES]) {
    if (!out_buf) return;
    a11_zero(out_buf, TB376FC_A11_LINK_CHANGED_BYTES);
    /* Verified 24A446 __dispatchLinkChangedEvent (0x2863392ac): >= 32 B (dropped if < 32 B!) */
    const int16_t snr = (rssi_dbm > (int32_t)noise_dbm) ? (int16_t)(rssi_dbm - (int32_t)noise_dbm) : (int16_t)0;
    out_buf[0x00] = is_link_down ? 1u : 0u;
    a11_wr_le32(out_buf + 0x04u, (uint32_t)rssi_dbm);
    a11_wr_le16(out_buf + 0x08u, (uint16_t)snr);
    a11_wr_le16(out_buf + 0x0au, (uint16_t)noise_dbm);
    out_buf[0x10] = 0u;
    a11_wr_le32(out_buf + 0x14u, reason);
}

void tb376fc_wifi_a11_encode_supplicant_event(
    int32_t status,
    int32_t reason,
    uint8_t joining_new_network,
    uint32_t total_4way_ms,
    uint8_t out_buf[TB376FC_A11_SUPPLICANT_BYTES]) {
    if (!out_buf) return;
    a11_zero(out_buf, TB376FC_A11_SUPPLICANT_BYTES);
    /* Verified 24A446 __dispatchSupplicant (0x28633d510): exact 40 B */
    a11_wr_le32(out_buf + 0x00u, (uint32_t)status);
    a11_wr_le32(out_buf + 0x04u, (uint32_t)reason);
    const uint32_t step = (total_4way_ms >= 4u) ? (total_4way_ms / 4u) : 10u;
    a11_wr_le32(out_buf + 0x10u, step);
    a11_wr_le32(out_buf + 0x14u, step);
    a11_wr_le32(out_buf + 0x18u, step);
    a11_wr_le32(out_buf + 0x1cu, step);
    a11_wr_le32(out_buf + 0x20u, total_4way_ms ? total_4way_ms : 40u);
    out_buf[0x24] = joining_new_network ? 1u : 0u;
}

int tb376fc_wifi_a11_event_ring_write(
    uint8_t *ring_buf,
    uint32_t ring_size,
    uint32_t read_off,
    uint32_t write_off,
    uint16_t seq_num,
    uint64_t ts_sec,
    uint64_t ts_usec,
    uint32_t event_code,
    const char *ifname,
    const uint8_t *payload,
    uint32_t payload_len,
    uint32_t *out_new_write_off) {
    if (!ring_buf || !out_new_write_off) return 0;
    if (ring_size < 128u || (ring_size & 3u) != 0u) return 0;
    if (read_off >= ring_size || write_off >= ring_size) return 0;
    if ((read_off & 3u) != 0u || (write_off & 3u) != 0u) return 0;
    if (payload_len > TB376FC_A11_EVRING_MAX_PAYLOAD) return 0;
    if (payload_len > 0u && !payload) return 0;

    const uint32_t pad_len = (4u - (payload_len & 3u)) & 3u;
    const uint32_t rec_len = TB376FC_A11_EVRING_META_BYTES + payload_len + pad_len;
    const uint32_t avail_end = ring_size - write_off;
    const uint32_t tail_pad = (avail_end < TB376FC_A11_EVRING_META_BYTES) ? avail_end : 0u;
    const uint32_t total_need = tail_pad + rec_len;
    const uint32_t used = (write_off >= read_off)
        ? (write_off - read_off)
        : (ring_size - read_off + write_off);
    const uint32_t free_space = (ring_size > used + 4u) ? (ring_size - used - 4u) : 0u;
    if (total_need > free_space) {
        return 0;
    }

    if (tail_pad > 0u) {
        for (uint32_t off = write_off; off < ring_size; off += 4u) {
            a11_wr_le32(ring_buf + off, TB376FC_A11_EVRING_PAD_WORD);
        }
        write_off = 0u;
    }

    /* Exact 48-byte 24A446 IOUC event metadata (verified IO80211 0x28630db50..0x28630e368) */
    uint8_t *meta = ring_buf + write_off;
    a11_zero(meta, TB376FC_A11_EVRING_META_BYTES);
    a11_wr_le32(meta + 0x00u, TB376FC_A11_EVRING_STATE_READY);
    a11_wr_le16(meta + 0x04u, 0u);
    a11_wr_le16(meta + 0x06u, seq_num);
    a11_wr_le64(meta + 0x08u, ts_sec);
    a11_wr_le64(meta + 0x10u, ts_usec);
    a11_wr_le16(meta + 0x18u, (uint16_t)payload_len);
    a11_wr_le16(meta + 0x1au, (uint16_t)pad_len);
    a11_wr_le32(meta + 0x1cu, event_code);
    const char *src_if = (ifname && ifname[0] != '\0') ? ifname : "en1";
    for (uint32_t i = 0u; i < 15u && src_if[i] != '\0'; ++i) {
        meta[0x20u + i] = (uint8_t)src_if[i];
    }

    const uint32_t p_off = (write_off + TB376FC_A11_EVRING_META_BYTES) % ring_size;
    if (payload_len > 0u) {
        const uint32_t first = ring_size - p_off;
        if (payload_len <= first) {
            a11_copy(ring_buf + p_off, payload, payload_len);
        } else {
            a11_copy(ring_buf + p_off, payload, first);
            a11_copy(ring_buf, payload + first, payload_len - first);
        }
    }
    if (pad_len > 0u) {
        const uint32_t z_off = (p_off + payload_len) % ring_size;
        for (uint32_t i = 0u; i < pad_len; ++i) {
            ring_buf[(z_off + i) % ring_size] = 0u;
        }
    }

    *out_new_write_off = (write_off + rec_len) % ring_size;
    return 1;
}

static void a11_fill_supported_channels(uint8_t *buf, uint32_t cap) {
    /* Standard 2.4 GHz (1..13) + 5 GHz non-DFS/UNII-1..3 channels (matching WCN7750 scan set) */
    static const uint8_t ch_2g[] = {1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u, 10u, 11u, 12u, 13u};
    static const uint8_t ch_5g[] = {
        36u, 40u, 44u, 48u, 52u, 56u, 60u, 64u,
        100u, 104u, 108u, 112u, 116u, 120u, 124u, 128u, 132u, 136u, 140u, 144u,
        149u, 153u, 157u, 161u, 165u
    };
    a11_zero(buf, cap);
    const uint32_t max_entries = (cap >= 8u) ? ((cap - 8u) / 12u) : 0u;
    uint32_t idx = 0u;
    for (uint32_t i = 0u; i < sizeof(ch_2g) && idx < max_entries; ++i, ++idx) {
        uint8_t *e = buf + 8u + idx * 12u;
        a11_wr_le32(e + 0u, 1u);
        a11_wr_le32(e + 4u, (uint32_t)ch_2g[i]);
        a11_wr_le32(e + 8u, a11_channel_flags(ch_2g[i], 0u));
    }
    for (uint32_t i = 0u; i < sizeof(ch_5g) && idx < max_entries; ++i, ++idx) {
        uint8_t *e = buf + 8u + idx * 12u;
        a11_wr_le32(e + 0u, 1u);
        a11_wr_le32(e + 4u, (uint32_t)ch_5g[i]);
        a11_wr_le32(e + 8u, a11_channel_flags(ch_5g[i], 1u));
    }
    a11_wr_le32(buf + 0u, 1u);
    a11_wr_le32(buf + 4u, idx);
}

static void a11_fill_rssi_or_noise(uint8_t *buf, uint32_t cap, int32_t val_dbm) {
    a11_zero(buf, cap);
    if (cap < TB376FC_A11_RSSI_BYTES) return;
    a11_wr_le32(buf + 0u, 1u);                 /* version */
    a11_wr_le32(buf + 4u, 1u);                 /* num_radios */
    a11_wr_le32(buf + 8u, 1u);                 /* unit = dBm */
    a11_wr_le32(buf + 12u, (uint32_t)val_dbm); /* ctl[0] */
    a11_wr_le32(buf + 28u, (uint32_t)val_dbm); /* aggregate */
    a11_wr_le32(buf + 32u, (uint32_t)val_dbm); /* ext[0] */
    a11_wr_le32(buf + 48u, (uint32_t)val_dbm); /* aggregate_ext */
}

int tb376fc_wifi_a11_handle_ioctl(
    Tb376fcWifiA11State *st,
    int is_set,
    int32_t req_type,
    int32_t *io_val,
    uint8_t *io_buf,
    uint32_t *io_len,
    uint32_t buf_cap,
    uint64_t now_ms,
    uint32_t *out_actions) {
    if (out_actions) *out_actions = TB376FC_A11_ACT_NONE;
    if (!st || !st->initialized) return TB376FC_A11_ERR_EINVAL;

    const uint32_t len = io_len ? *io_len : 0u;
    if (is_set) {
        st->ioctl_set_count += 1u;
    } else {
        st->ioctl_get_count += 1u;
    }

    if (!is_set) {
        /* ====================== SIOCGA80211 (GET) ====================== */
        switch (req_type) {
        case TB376FC_A11_IOC_SSID:
            if (!io_buf || !io_len || buf_cap < 32u) return TB376FC_A11_ERR_EINVAL;
            if (!st->associated || st->cur_ssid_len == 0u) {
                *io_len = 0u;
                return TB376FC_A11_ERR_OK;
            }
            a11_zero(io_buf, 32u);
            a11_copy(io_buf, st->cur_ssid, st->cur_ssid_len);
            *io_len = st->cur_ssid_len;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_BSSID:
            if (!io_buf || buf_cap < 6u) return TB376FC_A11_ERR_EINVAL;
            if (!st->associated) {
                a11_zero(io_buf, 6u);
                return TB376FC_A11_ERR_EIO;
            }
            a11_copy(io_buf, st->cur_bssid, 6u);
            if (io_len) *io_len = 6u;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_AUTH_TYPE:
            /* Verified 24A446 (0x286318f84): 16-byte struct {u32 ver=1, u32 lower, u32 upper, u32 upper_ext} */
            if (io_buf && buf_cap >= TB376FC_A11_AUTH_TYPE_BYTES) {
                a11_zero(io_buf, TB376FC_A11_AUTH_TYPE_BYTES);
                a11_wr_le32(io_buf + 0u, 1u);
                a11_wr_le32(io_buf + 4u, st->associated ? st->cur_auth_lower : 0u);
                a11_wr_le32(io_buf + 8u, st->associated ? st->cur_auth_upper : 0u);
                a11_wr_le32(io_buf + 12u, 0u);
                if (io_len) *io_len = TB376FC_A11_AUTH_TYPE_BYTES;
                return TB376FC_A11_ERR_OK;
            }
            if (!io_val) return TB376FC_A11_ERR_EINVAL;
            *io_val = (int32_t)(st->associated ? st->cur_auth_upper : 0u);
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_CHANNEL:
            if (!io_buf || buf_cap < TB376FC_A11_CHANNEL_BYTES) return TB376FC_A11_ERR_EINVAL;
            a11_zero(io_buf, TB376FC_A11_CHANNEL_BYTES);
            a11_wr_le32(io_buf + 0u, 1u);
            a11_wr_le32(io_buf + 4u, 1u);
            a11_wr_le32(io_buf + 8u, (uint32_t)(st->cur_channel ? st->cur_channel : 1u));
            a11_wr_le32(io_buf + 12u, a11_channel_flags(st->cur_channel ? st->cur_channel : 1u, st->cur_band_5ghz));
            if (io_len) *io_len = TB376FC_A11_CHANNEL_BYTES;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_POWERSAVE:
        case TB376FC_A11_IOC_PROTMODE:
        case TB376FC_A11_IOC_INT_MIT:
            if (io_val) *io_val = 0;
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_TXPOWER:
            if (io_val) *io_val = 20;
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_RATE:
            if (io_val) *io_val = st->associated ? (int32_t)(st->cur_rate_mbps ? st->cur_rate_mbps : 72u) : 0;
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_SCAN_RESULT:
            if (!io_buf || buf_cap < TB376FC_A11_SCAN_RESULT_BYTES) return TB376FC_A11_ERR_EINVAL;
            if (!st->power_on || st->scan_cursor >= st->ap_count) {
                /* Exact 24A446 IO80211.framework end-of-scan sentinel (0x28632e874: cmp w8, #5) */
                st->scan_cursor = 0u;
                return TB376FC_A11_ERR_EIO;
            }
            tb376fc_wifi_a11_encode_scan_result(&st->aps[st->scan_cursor], now_ms * 1000ull, io_buf);
            st->scan_cursor += 1u;
            st->scan_res_served += 1u;
            if (io_len) *io_len = TB376FC_A11_SCAN_RESULT_BYTES;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_CARD_CAPABILITIES:
            if (!io_buf || buf_cap < TB376FC_A11_CARD_CAPS_BYTES) return TB376FC_A11_ERR_EINVAL;
            a11_zero(io_buf, TB376FC_A11_CARD_CAPS_BYTES);
            /* Raw 23-byte capability bitmap directly at req_data (verified 0x286318988) */
            a11_set_cap_bit(io_buf, 0u);  /* WEP */
            a11_set_cap_bit(io_buf, 1u);  /* TKIP */
            a11_set_cap_bit(io_buf, 2u);  /* AES */
            a11_set_cap_bit(io_buf, 3u);  /* AES_CCM */
            a11_set_cap_bit(io_buf, 6u);  /* PMGT */
            a11_set_cap_bit(io_buf, 9u);  /* SHSLOT */
            a11_set_cap_bit(io_buf, 10u); /* SHPREAMBLE */
            a11_set_cap_bit(io_buf, 12u); /* TKIPMIC */
            a11_set_cap_bit(io_buf, 13u); /* WPA1 */
            a11_set_cap_bit(io_buf, 14u); /* WPA2 */
            a11_set_cap_bit(io_buf, 15u); /* WPA */
            a11_set_cap_bit(io_buf, 16u); /* RSN */
            a11_set_cap_bit(io_buf, 20u); /* WME */
            a11_set_cap_bit(io_buf, 21u); /* SHORT_GI_40MHZ */
            a11_set_cap_bit(io_buf, 22u); /* SHORT_GI_20MHZ */
            a11_set_cap_bit(io_buf, 46u); /* SCAN_COMPLETE (verified IO80211 0x28632e748 cap[5] bit 6) */
            if (io_len) *io_len = TB376FC_A11_CARD_CAPS_BYTES;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_STATE:
            /* 8-byte struct {u32 version=1, u32 state} (verified 0x286319228) */
            if (io_buf && buf_cap >= TB376FC_A11_STATE_BYTES) {
                a11_wr_le32(io_buf + 0u, 1u);
                a11_wr_le32(io_buf + 4u, st->power_on ? st->state : TB376FC_A11_S_INIT);
                if (io_len) *io_len = TB376FC_A11_STATE_BYTES;
                return TB376FC_A11_ERR_OK;
            }
            if (io_val) *io_val = (int32_t)(st->power_on ? st->state : TB376FC_A11_S_INIT);
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_PHY_MODE:
            if (!io_buf || buf_cap < TB376FC_A11_PHY_MODE_BYTES) return TB376FC_A11_ERR_EINVAL;
            /* Supported: 11a|11b|11g|11n|11ac|11ax (0x3f); active: 11n(0x10) on 2.4G / 11ac(0x20) on 5G */
            a11_wr_le32(io_buf + 0u, 1u);
            a11_wr_le32(io_buf + 4u, 0x0000003fu);
            a11_wr_le32(io_buf + 8u, st->associated ? (st->cur_band_5ghz ? 0x00000020u : 0x00000010u) : 0u);
            if (io_len) *io_len = TB376FC_A11_PHY_MODE_BYTES;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_OP_MODE:
            /* Scalar req_val: 1 = APPLE80211_M_STA */
            if (io_val) *io_val = 1;
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_RSSI:
            if (!io_buf || buf_cap < TB376FC_A11_RSSI_BYTES) return TB376FC_A11_ERR_EINVAL;
            a11_fill_rssi_or_noise(io_buf, buf_cap, st->associated ? (int32_t)st->cur_rssi_dbm : -95);
            if (io_len) *io_len = TB376FC_A11_RSSI_BYTES;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_NOISE:
            if (!io_buf || buf_cap < TB376FC_A11_RSSI_BYTES) return TB376FC_A11_ERR_EINVAL;
            a11_fill_rssi_or_noise(io_buf, buf_cap, -95);
            if (io_len) *io_len = TB376FC_A11_RSSI_BYTES;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_POWER:
            if (!io_buf || buf_cap < TB376FC_A11_POWER_BYTES) return TB376FC_A11_ERR_EINVAL;
            a11_zero(io_buf, TB376FC_A11_POWER_BYTES);
            a11_wr_le32(io_buf + 0u, 1u);
            a11_wr_le32(io_buf + 4u, 1u); /* num_radios = 1 */
            a11_wr_le32(io_buf + 8u, st->power_on ? 1u : 0u);
            if (io_len) *io_len = TB376FC_A11_POWER_BYTES;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_ASSOCIATE_RESULT:
            /* Verified 24A446 (0x2863105c4): 0=UNAVAIL, 1=SUCCESS, 2=UNSPEC_FAIL, 9=TIMEOUT */
            if (io_val) *io_val = (int32_t)st->last_assoc_result;
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_ASSOCIATION_STATUS:
            /* Verified 24A446 (0x2863105c4): IEEE 802.11 status code (0 = SUCCESS) */
            if (io_val) *io_val = (int32_t)st->last_assoc_status;
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_STATUS_DEV_NAME:
            if (!io_buf || buf_cap < 4u) return TB376FC_A11_ERR_EINVAL;
            io_buf[0] = 'e'; io_buf[1] = 'n'; io_buf[2] = '1'; io_buf[3] = '\0';
            if (io_len) *io_len = 4u;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_SUPPORTED_CHANNELS:
        case TB376FC_A11_IOC_HW_SUPPORTED_CHANS:
            if (!io_buf || buf_cap < 64u) return TB376FC_A11_ERR_EINVAL;
            a11_fill_supported_channels(io_buf, (buf_cap <= TB376FC_A11_SUP_CHANS_BYTES) ? buf_cap : TB376FC_A11_SUP_CHANS_BYTES);
            if (io_len) *io_len = (buf_cap <= TB376FC_A11_SUP_CHANS_BYTES) ? buf_cap : TB376FC_A11_SUP_CHANS_BYTES;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_LOCALE:
            if (io_val) *io_val = 2; /* APAC */
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_DEAUTH:
            /* Verified 24A446 IO80211.framework 0x2863190ec..0x286319180:
             * 16 B {u32 version=1, s32 deauth_reason ("DEAUTH_REASON"), u8 ea[6] ("DEAUTH_EA"), u8 pad[2]} */
            if (!io_buf || buf_cap < TB376FC_A11_DEAUTH_BYTES) return TB376FC_A11_ERR_EINVAL;
            a11_zero(io_buf, TB376FC_A11_DEAUTH_BYTES);
            a11_wr_le32(io_buf + 0u, 1u);
            a11_wr_le32(io_buf + 4u, (uint32_t)st->last_deauth_reason);
            a11_copy(io_buf + 8u, st->last_deauth_bssid, 6u);
            if (io_len) *io_len = TB376FC_A11_DEAUTH_BYTES;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_BACKGROUND_SCAN:
            /* Verified 24A446 IO80211.framework 0x28630b1f0: firmware PNO/BGSCAN offload not implemented;
             * honestly report EOPNOTSUPP (102 -> -3903) without spoofing or noisy unsup logs. */
            return TB376FC_A11_ERR_EOPNOTSUPP;

        case TB376FC_A11_IOC_DRIVER_VERSION: {
            static const char kDrvVer[] = "TB376FC-WCN7750";
            const uint32_t n = (uint32_t)(sizeof(kDrvVer) - 1u);
            if (!io_buf || buf_cap < n + 1u) return TB376FC_A11_ERR_EINVAL;
            a11_copy(io_buf, kDrvVer, n + 1u);
            if (io_len) *io_len = n + 1u;
            return TB376FC_A11_ERR_OK;
        }

        case TB376FC_A11_IOC_HARDWARE_VERSION: {
            static const char kHwVer[] = "Qualcomm WCN7750 Orne SNOC";
            const uint32_t n = (uint32_t)(sizeof(kHwVer) - 1u);
            if (!io_buf || buf_cap < n + 1u) return TB376FC_A11_ERR_EINVAL;
            a11_copy(io_buf, kHwVer, n + 1u);
            if (io_len) *io_len = n + 1u;
            return TB376FC_A11_ERR_OK;
        }

        case TB376FC_A11_IOC_COUNTRY_CODE:
            if (!io_buf || buf_cap < 3u) return TB376FC_A11_ERR_EINVAL;
            io_buf[0] = (uint8_t)st->country_code[0];
            io_buf[1] = (uint8_t)st->country_code[1];
            io_buf[2] = '\0';
            if (io_len) *io_len = 3u;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_MCS:
            if (io_val) *io_val = st->associated ? 7 : 0;
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_TX_NSS:
        case TB376FC_A11_IOC_NSS:
            if (io_val) *io_val = 2;
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_CURRENT_NETWORK:
            if (!io_buf || buf_cap < TB376FC_A11_SCAN_RESULT_BYTES) return TB376FC_A11_ERR_EINVAL;
            if (!st->associated) {
                return TB376FC_A11_ERR_EIO;
            }
            {
                Tb376fcWifiA11Ap cur;
                a11_zero(&cur, sizeof(cur));
                a11_copy(cur.bssid, st->cur_bssid, 6u);
                a11_copy(cur.ssid, st->cur_ssid, st->cur_ssid_len);
                cur.ssid_len = st->cur_ssid_len;
                cur.channel = st->cur_channel ? st->cur_channel : 1u;
                cur.band_5ghz = st->cur_band_5ghz;
                cur.rssi_dbm = st->cur_rssi_dbm ? st->cur_rssi_dbm : (int16_t)-55;
                cur.beacon_int_tu = st->cur_beacon_int_tu ? st->cur_beacon_int_tu : 100u;
                cur.capab_info = st->cur_capab_info ? st->cur_capab_info : (uint16_t)(0x0001u | ((st->cur_security != 0u) ? 0x0010u : 0u));
                cur.security = st->cur_security;
                cur.rsn_ie_len = st->cur_rsn_ie_len;
                if (cur.rsn_ie_len > 0u) {
                    a11_copy(cur.rsn_ie, st->cur_rsn_ie, cur.rsn_ie_len);
                }
                /* Clear scan UUID slot so CURRENT_NETWORK never inherits stale IOC_11 UUID bytes */
                a11_zero(io_buf + TB376FC_A11_SCAN_RES_UUID_OFFSET, 64u);
                tb376fc_wifi_a11_encode_scan_result(&cur, now_ms * 1000ull, io_buf);
                if (io_len) *io_len = TB376FC_A11_SCAN_RESULT_BYTES;
            }
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_VIRTUAL_IF_ROLE:
            /* Verified 24A446 CoreWiFi CWFStringFromVirtualInterfaceRole (0x24241fca4):
             *   0 = "undefined/infra" (physical STA), 1 = INVALID/NULL!
             * Returning 1 breaks CWFXPCRequestProxy::__apple80211WithVirtualInterfaceRole
             * (0x242407c28), trapping wifid in an infinite [iflist] refresh loop and
             * watchdog-crashing Preferences (0x8badf00d). Physical en1 returns EOPNOTSUPP
             * just like and real AppleBCMWLANCore (matching IOC_97 VIRTUAL_IF_PARENT). */
            return TB376FC_A11_ERR_EOPNOTSUPP;

        case TB376FC_A11_IOC_PMK_CACHE:
            if (io_buf && buf_cap >= 8u) {
                const uint32_t n = (len > 0u && len <= buf_cap)
                    ? len
                    : ((buf_cap <= TB376FC_A11_PMK_CACHE_BYTES) ? buf_cap : TB376FC_A11_PMK_CACHE_BYTES);
                a11_zero(io_buf, n);
                a11_wr_le32(io_buf + 0u, 1u); /* version = 1, count = 0 */
                if (io_len) *io_len = n;
                return TB376FC_A11_ERR_OK;
            }
            return TB376FC_A11_ERR_EINVAL;

        case TB376FC_A11_IOC_COLOCATED_SCOPE_ID:
            if (io_buf && buf_cap >= 1u) {
                const uint32_t n = (buf_cap <= TB376FC_A11_COLOCATED_SCOPE_BYTES) ? buf_cap : TB376FC_A11_COLOCATED_SCOPE_BYTES;
                a11_zero(io_buf, n);
                if (io_len) *io_len = n;
                return TB376FC_A11_ERR_OK;
            }
            return TB376FC_A11_ERR_EINVAL;

        case TB376FC_A11_IOC_BEACON_SCAN_CACHE:
            /* Verified 24A446 wifid __WiFiDeviceScanAsyncQueued (0x100014f90):
             * Returning non-empty age=0 beacon cache causes wifid to short-circuit
             * ("using scan cache to serve scan request") and NEVER issue SET IOC_10
             * (SCAN_REQ), preventing fresh over-the-air WCN7750 rescans. Return
             * EOPNOTSUPP (exact behavior) so wifid runs real IOC_10 -> IOC_11. */
            return TB376FC_A11_ERR_EOPNOTSUPP;

        case TB376FC_A11_IOC_DHCP_DEV_TYPE_ALLOW:
            /* Verified 24A446 IPConfiguration (0x3b494): scalar 1 */
            if (io_val) *io_val = 1;
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_CONNECTION_ID:
            /* Verified 24A446 IPConfiguration (0x3b6a4): 4-byte buffer u32 conn_id */
            if (!io_buf || buf_cap < 4u) return TB376FC_A11_ERR_EINVAL;
            a11_wr_le32(io_buf, st->conn_id);
            if (io_len) *io_len = 4u;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_LAST_ASSOC_HISTORY:
            /* Verified 24A446 (0x286310e3c): EOPNOTSUPP is clean & non-fatal */
            return TB376FC_A11_ERR_EOPNOTSUPP;

        case TB376FC_A11_IOC_RSSI_BOUNDS:
            if (io_buf && buf_cap >= 12u) {
                a11_wr_le32(io_buf + 0u, 1u);
                a11_wr_le32(io_buf + 4u, (uint32_t)(int32_t)-95);
                a11_wr_le32(io_buf + 8u, (uint32_t)(int32_t)-30);
                if (io_len) *io_len = 12u;
                return TB376FC_A11_ERR_OK;
            }
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_VIRTUAL_IF_PARENT:
            /* Physical infrastructure interface (en1), not a virtual sub-interface */
            return TB376FC_A11_ERR_EOPNOTSUPP;

        case TB376FC_A11_IOC_COUNTRY_BAND_SUPPORT:
            /* 2.4 GHz (bit 0) + 5 GHz (bit 1) supported for active country */
            if (io_val) *io_val = 3;
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_INTERFACE_SETTING:
            if (io_buf && buf_cap >= 1u) {
                io_buf[0] = 0u;
                if (io_len) *io_len = 1u;
                return TB376FC_A11_ERR_OK;
            }
            if (io_val) *io_val = 0;
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCALAR_OUT;
            return TB376FC_A11_ERR_OK;

        case TB376FC_A11_IOC_CHANNELS_INFO:
            if (io_buf && buf_cap >= 16u) {
                const uint32_t n = (len > 0u && len <= buf_cap)
                    ? len
                    : ((buf_cap <= TB376FC_A11_CHANNELS_INFO_BYTES) ? buf_cap : TB376FC_A11_CHANNELS_INFO_BYTES);
                a11_zero(io_buf, n);
                a11_wr_le32(io_buf + 0u, 1u); /* version = 1; uint16 count @ +12 = 0 */
                if (io_len) *io_len = n;
                return TB376FC_A11_ERR_OK;
            }
            return TB376FC_A11_ERR_EINVAL;

        case TB376FC_A11_IOC_POWER_DEBUG_INFO:
            if (io_buf && buf_cap >= 8u) {
                const uint32_t n = (len > 0u && len <= buf_cap) ? len : buf_cap;
                a11_zero(io_buf, n);
                a11_wr_le32(io_buf + 0u, 1u); /* version = 1 */
                if (io_len) *io_len = n;
                return TB376FC_A11_ERR_OK;
            }
            return TB376FC_A11_ERR_EOPNOTSUPP;

        case TB376FC_A11_IOC_LINK_CHANGED_DATA:
            if (io_buf && buf_cap >= 8u) {
                a11_zero(io_buf, (len > 0u && len <= buf_cap) ? len : 8u);
                return TB376FC_A11_ERR_OK;
            }
            return TB376FC_A11_ERR_EOPNOTSUPP;

        default:
            a11_log_unknown(st, 0, req_type, len);
            return TB376FC_A11_ERR_EOPNOTSUPP;
        }
    }

    /* ====================== SIOCSA80211 (SET) ====================== */
    switch (req_type) {
    case TB376FC_A11_IOC_POWER: {
        const uint32_t prev_pwr = st->power_on;
        uint32_t new_pwr = prev_pwr;
        if (io_buf && len >= 12u) {
            const uint32_t nrad = a11_rd_le32(io_buf + 4u);
            new_pwr = (nrad > 0u && a11_rd_le32(io_buf + 8u) != 0u) ? 1u : 0u;
        } else if (io_val) {
            new_pwr = (*io_val != 0) ? 1u : 0u;
        }
        const uint32_t changed = (new_pwr != prev_pwr) ? 1u : 0u;
        const uint32_t was_assoc = st->associated;
        st->power_on = new_pwr;
        if (!new_pwr) {
            tb376fc_wifi_a11_mark_disconnected(st);
            st->scan_cursor = 0u;
            if ((changed || was_assoc) && out_actions) {
                *out_actions |= TB376FC_A11_ACT_DISASSOC_REQ;
            }
        }
        if (st->log_fn && changed) {
            char msg[96];
            size_t pos = 0u;
            pos = a11_append_str(msg, pos, sizeof(msg), "[tb376fc-wifi-a11] SET POWER ");
            pos = a11_append_u32(msg, pos, sizeof(msg), prev_pwr);
            pos = a11_append_str(msg, pos, sizeof(msg), " -> ");
            pos = a11_append_u32(msg, pos, sizeof(msg), new_pwr);
            msg[pos] = '\0';
            st->log_fn(st->log_ctx, msg);
        }
        if (changed) {
            if (new_pwr != 0u) {
                tb376fc_wifi_a11_note_interactive_scan(st, 1u);
            }
            if (out_actions) {
                *out_actions |= TB376FC_A11_ACT_POWER_CHANGED;
                if (new_pwr != 0u) {
                    *out_actions |= TB376FC_A11_ACT_SCAN_INTERACTIVE;
                }
            }
        }
        return TB376FC_A11_ERR_OK;
    }

    case TB376FC_A11_IOC_SCAN_REQ:
    case TB376FC_A11_IOC_SCAN_REQ_MULTIPLE:
        if (!st->power_on) {
            return TB376FC_A11_ERR_EIO;
        }
        st->scan_req_count += 1u;
        st->scan_cursor = 0u;
        if (req_type == TB376FC_A11_IOC_SCAN_REQ && io_buf &&
            len >= TB376FC_A11_SCAN_UUID_OFFSET + 64u) {
            a11_copy(st->last_scan_uuid, io_buf + TB376FC_A11_SCAN_UUID_OFFSET, 64u);
        }
        if (st->log_fn && st->scan_req_count <= 8u) {
            char msg[112];
            size_t pos = 0u;
            pos = a11_append_str(msg, pos, sizeof(msg), "[tb376fc-wifi-a11] SCAN_REQ #");
            pos = a11_append_u32(msg, pos, sizeof(msg), (uint32_t)st->scan_req_count);
            pos = a11_append_str(msg, pos, sizeof(msg), " ioc=");
            pos = a11_append_u32(msg, pos, sizeof(msg), (uint32_t)req_type);
            pos = a11_append_str(msg, pos, sizeof(msg), " aps=");
            pos = a11_append_u32(msg, pos, sizeof(msg), st->ap_count);
            msg[pos] = '\0';
            st->log_fn(st->log_ctx, msg);
        }
        /* When live WCN7750 APs are already cached, deliver SCAN_DONE quickly (~45ms after
         * SET IOC_10 returns so Apple80211ScanAsync has armed [handle+232]=1) so Settings ->
         * Wi-Fi populates immediately without blocking 4s; schedule an async background OTA
         * rescan after 30s (interactive/associated) or 180s (sustained unassociated background),
         * honoring any 15s cooldown following a sleep-aborted RF scan. */
        if (st->hw_ready && st->ap_count > 0u) {
            const uint32_t interactive = (st->associated != 0u || st->interactive_scan_hint != 0u) ? 1u : 0u;
            const uint64_t hw_ttl_ms = interactive
                ? TB376FC_A11_HW_SCAN_TTL_INTERACTIVE_MS
                : TB376FC_A11_HW_SCAN_TTL_UNASSOC_BG_MS;
            const uint32_t in_abort_cooldown =
                (st->scan_abort_cooldown_until_ms != 0ull && now_ms < st->scan_abort_cooldown_until_ms) ? 1u : 0u;
            uint32_t trig_hw = 0u;
            if (!in_abort_cooldown &&
                (st->last_hw_scan_ms == 0ull ||
                 (now_ms >= st->last_hw_scan_ms &&
                  (now_ms - st->last_hw_scan_ms) >= hw_ttl_ms))) {
                trig_hw = 1u;
            }
            if (out_actions) {
                *out_actions |= TB376FC_A11_ACT_POST_SCAN_DONE_NOW;
                if (trig_hw != 0u) {
                    *out_actions |= TB376FC_A11_ACT_START_HW_SCAN;
                    if (interactive != 0u) {
                        *out_actions |= TB376FC_A11_ACT_HW_SCAN_INTERACTIVE;
                    }
                }
            }
            if (st->associated == 0u) {
                if (st->unassoc_scan_streak < 16u) {
                    st->unassoc_scan_streak += 1u;
                }
                if (trig_hw != 0u || st->unassoc_scan_streak >= TB376FC_A11_UNASSOC_INTERACTIVE_STREAK) {
                    st->interactive_scan_hint = 0u;
                }
            }
        } else {
            st->scan_in_progress = 1u;
            st->state = TB376FC_A11_S_SCAN;
            st->interactive_scan_hint = 0u;
            if (out_actions) {
                *out_actions |= (TB376FC_A11_ACT_START_HW_SCAN | TB376FC_A11_ACT_HW_SCAN_INTERACTIVE);
            }
        }
        return TB376FC_A11_ERR_OK;

    case TB376FC_A11_IOC_SCANCACHE_CLEAR:
        st->scan_cursor = 0u;
        tb376fc_wifi_a11_note_interactive_scan(st, 1u);
        if (out_actions) *out_actions |= TB376FC_A11_ACT_SCAN_INTERACTIVE;
        return TB376FC_A11_ERR_OK;

    case TB376FC_A11_IOC_ASSOCIATE:
        if (!st->power_on) return TB376FC_A11_ERR_EIO;
        {
            const uint32_t next_gen = st->pending_assoc.generation + 1u;
            a11_zero(&st->pending_assoc, sizeof(st->pending_assoc));
            st->pending_assoc.generation = next_gen;
        }
        a11_zero(st->pending_assoc_ssid, sizeof(st->pending_assoc_ssid));
        st->pending_assoc_ssid_len = 0u;
        a11_zero(st->pending_assoc_bssid, sizeof(st->pending_assoc_bssid));
        st->last_assoc_cipher = 0u;
        if (io_buf && len >= 0x3cu) {
            /* Exact 24A446 apple80211_assoc_data (656 B = 0x290, verified IO80211 0x28632f594):
             *   +0x000 u32 ver, +0x004 u16 mode, +0x008 u32 auth_lower, +0x00c u32 auth_upper,
             *   +0x010 u32 ssid_len, +0x014 ssid[32], +0x034 bssid[6],
             *   +0x03c apple80211_key (148 B: +0x40 key_len, +0x44 key_cipher_type, +0x4c key[]),
             *   +0x0d0 u16 rsn_ie_len, +0x0d2 rsn_ie[257], +0x1d3 flags[3],
             *   +0x1d8 u32 pmk_len, +0x1dc pmk[32], +0x1fc private_mac[6]. */
            st->pending_assoc.mode = a11_rd_le16(io_buf + 0x004u);
            st->pending_assoc.auth_lower = a11_rd_le32(io_buf + 0x008u);
            st->pending_assoc.auth_upper = a11_rd_le32(io_buf + 0x00cu);
            const uint32_t slen = a11_rd_le32(io_buf + 0x010u);
            if (slen > 0u && slen <= 32u) {
                st->pending_assoc.ssid_len = (uint8_t)slen;
                a11_copy(st->pending_assoc.ssid, io_buf + 0x014u, slen);
                st->pending_assoc_ssid_len = (uint8_t)slen;
                a11_copy(st->pending_assoc_ssid, io_buf + 0x014u, slen);
            }
            a11_copy(st->pending_assoc.bssid, io_buf + 0x034u, 6u);
            a11_copy(st->pending_assoc_bssid, io_buf + 0x034u, 6u);
            st->pending_assoc.has_bssid = ((st->pending_assoc.bssid[0] | st->pending_assoc.bssid[1] |
                                            st->pending_assoc.bssid[2] | st->pending_assoc.bssid[3] |
                                            st->pending_assoc.bssid[4] | st->pending_assoc.bssid[5]) != 0u) ? 1u : 0u;
            if (len >= 0x0d0u) {
                const uint32_t klen = a11_rd_le32(io_buf + 0x040u);
                const uint32_t ktype = a11_rd_le32(io_buf + 0x044u);
                st->pending_assoc.key_cipher_type = ktype;
                st->last_assoc_cipher = ktype;
                if ((ktype == TB376FC_A11_CIPHER_PMK || ktype == TB376FC_A11_CIPHER_PMK_BSSID ||
                     ktype == TB376FC_A11_CIPHER_PMK_NO_BSSID) && klen == 32u) {
                    a11_copy(st->pending_assoc.pmk, io_buf + 0x04cu, 32u);
                    st->pending_assoc.has_pmk = 1u;
                } else if (ktype == TB376FC_A11_CIPHER_PASSPHRASE && klen > 0u && klen <= 63u) {
                    a11_copy(st->pending_assoc.passphrase, io_buf + 0x04cu, klen);
                    st->pending_assoc.passphrase_len = (uint8_t)klen;
                }
            }
            if (len >= 0x1d3u) {
                const uint16_t rlen = a11_rd_le16(io_buf + 0x0d0u);
                if (rlen > 0u && rlen <= 257u) {
                    st->pending_assoc.rsn_ie_len = rlen;
                    a11_copy(st->pending_assoc.rsn_ie, io_buf + 0x0d2u, rlen);
                }
            }
            if (len >= 0x1d6u) {
                a11_copy(st->pending_assoc.flags, io_buf + 0x1d3u, 3u);
            }
            if (len >= 0x1fcu && !st->pending_assoc.has_pmk) {
                const uint32_t pmk_len = a11_rd_le32(io_buf + 0x1d8u);
                if (pmk_len == 32u) {
                    a11_copy(st->pending_assoc.pmk, io_buf + 0x1dcu, 32u);
                    st->pending_assoc.has_pmk = 1u;
                }
            }
            if (len >= 0x202u && ((st->pending_assoc.flags[1] & (1u << 3)) != 0u)) {
                a11_copy(st->pending_assoc.private_mac, io_buf + 0x1fcu, 6u);
                st->pending_assoc.has_private_mac = 1u;
            }
        }
        st->state = TB376FC_A11_S_AUTH;
        st->last_assoc_result = TB376FC_A11_ASSOC_RES_UNAVAILABLE; /* pending until HW 4-way finishes */
        st->last_assoc_status = 0u;
        tb376fc_wifi_a11_note_interactive_scan(st, 1u);
        if (out_actions) *out_actions |= (TB376FC_A11_ACT_ASSOC_REQ | TB376FC_A11_ACT_SCAN_INTERACTIVE);
        return TB376FC_A11_ERR_OK;

    case TB376FC_A11_IOC_CIPHER_KEY:
        /* Enterprise 802.1X PMK push (148 B apple80211_key) */
        if (io_buf && len >= 0x5cu) {
            const uint32_t klen = a11_rd_le32(io_buf + 0x04u);
            const uint32_t ktype = a11_rd_le32(io_buf + 0x08u);
            if ((ktype == TB376FC_A11_CIPHER_PMK || ktype == TB376FC_A11_CIPHER_PMK_BSSID ||
                 ktype == TB376FC_A11_CIPHER_PMK_NO_BSSID) && klen == 32u) {
                a11_copy(st->pending_assoc.pmk, io_buf + 0x10u, 32u);
                st->pending_assoc.has_pmk = 1u;
                if (out_actions) *out_actions |= TB376FC_A11_ACT_CIPHER_KEY_SET;
            }
        }
        return TB376FC_A11_ERR_OK;

    case TB376FC_A11_IOC_ROAM:
    case TB376FC_A11_IOC_PROTO_CLEANUP_DONE:
    case TB376FC_A11_IOC_AUTH_TYPE:
        return TB376FC_A11_ERR_OK;

    case TB376FC_A11_IOC_DISASSOCIATE:
    case TB376FC_A11_IOC_DEAUTH: {
        int32_t reason = 3; /* IEEE 802.11 WLAN_REASON_DEAUTH_LEAVING */
        uint8_t ea[6] = {0u, 0u, 0u, 0u, 0u, 0u};
        uint32_t have_ea = 0u;
        if (req_type == TB376FC_A11_IOC_DEAUTH && io_buf && len >= TB376FC_A11_DEAUTH_BYTES) {
            const int32_t req_reason = (int32_t)a11_rd_le32(io_buf + 4u);
            if (req_reason != 0) reason = req_reason;
            if ((io_buf[8] | io_buf[9] | io_buf[10] | io_buf[11] | io_buf[12] | io_buf[13]) != 0u) {
                a11_copy(ea, io_buf + 8u, 6u);
                have_ea = 1u;
            }
        }
        if (!have_ea && st->associated) {
            a11_copy(ea, st->cur_bssid, 6u);
            have_ea = 1u;
        }
        if (st->associated || req_type == TB376FC_A11_IOC_DEAUTH) {
            st->last_deauth_reason = reason;
            a11_copy(st->last_deauth_bssid, ea, 6u);
            st->last_deauth_valid = have_ea ? 1u : 0u;
        }
        tb376fc_wifi_a11_mark_disconnected(st);
        tb376fc_wifi_a11_note_interactive_scan(st, 1u);
        if (out_actions) *out_actions |= (TB376FC_A11_ACT_DISASSOC_REQ | TB376FC_A11_ACT_SCAN_INTERACTIVE);
        return TB376FC_A11_ERR_OK;
    }

    case TB376FC_A11_IOC_BACKGROUND_SCAN:
    case TB376FC_A11_IOC_P2P_DISCOVERY_450:
        /* Verified 24A446 IO80211.framework 0x28630b1f0 -> 0x286344ad4 (8240 B firmware PNO/BGSCAN)
         * and wifip2pd SET IOC 450 (56 B): WCN7750 runtime uses host-driven IOC_10 scans and has
         * no firmware PNO/P2P offload; honestly return EOPNOTSUPP without noisy unsup logs. */
        return TB376FC_A11_ERR_EOPNOTSUPP;

    case TB376FC_A11_IOC_COUNTRY_CODE:
        if (io_buf && len >= 2u && io_buf[0] >= 'A' && io_buf[0] <= 'Z' &&
            io_buf[1] >= 'A' && io_buf[1] <= 'Z') {
            st->country_code[0] = (char)io_buf[0];
            st->country_code[1] = (char)io_buf[1];
            st->country_code[2] = '\0';
            if (out_actions) *out_actions |= TB376FC_A11_ACT_COUNTRY_CHANGED;
        }
        return TB376FC_A11_ERR_OK;

    case TB376FC_A11_IOC_DISPLAY_STATE: {
        uint32_t disp_on = 0u;
        if (io_buf && len >= 4u) {
            disp_on = (a11_rd_le32(io_buf) != 0u) ? 1u : 0u;
        } else if (io_val && *io_val != 0) {
            disp_on = 1u;
        }
        if (disp_on != 0u) {
            /* Reset scan pacer on panel wake (instant 45 ms cached APs) while preserving the
             * 180 s unassociated background OTA RF TTL unless an explicit UI/control trigger
             * fires (APP_STATE, SCANCACHE_CLEAR, POWER 0->1, ASSOCIATE/DISASSOCIATE/DEAUTH). */
            if (out_actions) *out_actions |= TB376FC_A11_ACT_SCAN_INTERACTIVE;
        }
        return TB376FC_A11_ERR_OK;
    }

    case TB376FC_A11_IOC_APP_STATE:
        tb376fc_wifi_a11_note_interactive_scan(st, 1u);
        if (out_actions) *out_actions |= TB376FC_A11_ACT_SCAN_INTERACTIVE;
        return TB376FC_A11_ERR_OK;

    case TB376FC_A11_IOC_POWERSAVE:
    case TB376FC_A11_IOC_PROTMODE:
    case TB376FC_A11_IOC_TXPOWER:
    case TB376FC_A11_IOC_INT_MIT:
    case TB376FC_A11_IOC_HOST_AP_MODE:
    case TB376FC_A11_IOC_DEBUG_FLAGS:
    case TB376FC_A11_IOC_ROAM_THRESH:
    case TB376FC_A11_IOC_OFFLOAD_ARP_NDP:
    case TB376FC_A11_IOC_ROAM_PROFILE:
    case TB376FC_A11_IOC_SET_PROPERTY:
    case TB376FC_A11_IOC_USERSPACE_P2P_OPTS:
    case TB376FC_A11_IOC_DHCP_RENEWAL_DATA:
    case TB376FC_A11_IOC_MOVING_NETWORK:
    case TB376FC_A11_IOC_MIMO_CONFIG:
    case TB376FC_A11_IOC_WIFID_HINT_479:
    case TB376FC_A11_IOC_WIFID_HINT_480:
    case TB376FC_A11_IOC_HEARTBEAT:
    case TB376FC_A11_IOC_INTERFACE_SETTING:
    case TB376FC_A11_IOC_EXTERNAL_POWER_STATE:
    case TB376FC_A11_IOC_WIFID_HINT_489:
    case TB376FC_A11_IOC_WOW_LPAS_CONFIG:
    case TB376FC_A11_IOC_INFRA_ENUMERATED:
    case TB376FC_A11_IOC_FILTER_MONITOR_EVS:
    case TB376FC_A11_IOC_HAS_BATTERY:
    case TB376FC_A11_IOC_DEVICE_ORIENTATION:
    case TB376FC_A11_IOC_ACCESSORY_STATE:
    case TB376FC_A11_IOC_RT_3PARTY_APP:
        /* Accepted cleanly by 24A446 wifid state machine (verified on live hardware) */
        return TB376FC_A11_ERR_OK;

    default:
        a11_log_unknown(st, 1, req_type, len);
        return TB376FC_A11_ERR_EOPNOTSUPP;
    }
}
