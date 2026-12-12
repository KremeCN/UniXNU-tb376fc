/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * IEEE 802.11 Management (Auth/Assoc/Deauth) & WPA2-PSK 4-Way Handshake Engine
 * Pure freestanding C++17, 0 FP/SIMD, 0 libc/WC builtins.
 */
#include "Tb376fcWifiProto.h"
#include "Tb376fcWcn7750Internal.h"

using namespace tb376fc_wifi_priv;

namespace {

static bool appendIeBuf(uint8_t *buf, size_t cap, size_t *pos, uint8_t id, const uint8_t *val, uint8_t len) {
    if (*pos + 2u + static_cast<size_t>(len) > cap) {
        return false;
    }
    buf[(*pos)++] = id;
    buf[(*pos)++] = len;
    if (len > 0u && val) {
        wcnCopy(buf + *pos, val, len);
        *pos += len;
    }
    return true;
}

static void computeEapolMic(
    uint8_t desc_ver,
    const uint8_t kck[16],
    const uint8_t *eapol_frame,
    size_t eapol_len,
    uint8_t out_mic[16]) {
    if (desc_ver == 3u) {
        (void)tb376fc_wifi_aes_cmac_128(kck, eapol_frame, eapol_len, out_mic);
    } else {
        uint8_t sha1_mac[20];
        tb376fc_wifi_hmac_sha1(kck, 16u, eapol_frame, eapol_len, sha1_mac);
        wcnCopy(out_mic, sha1_mac, 16u);
    }
}

static bool verifyEapolMic(
    uint8_t desc_ver,
    const uint8_t kck[16],
    const uint8_t *eapol_frame,
    size_t eapol_len) {
    if (eapol_len < 99u || eapol_len > 512u) {
        return false;
    }
    uint8_t copy[512];
    wcnCopy(copy, eapol_frame, eapol_len);
    const uint8_t *rxMic = eapol_frame + 4u + 77u;
    wcnZero(copy + 4u + 77u, 16u);
    uint8_t calcMic[16];
    computeEapolMic(desc_ver, kck, copy, eapol_len, calcMic);
    uint8_t diff = 0u;
    for (size_t i = 0u; i < 16u; ++i) {
        diff |= static_cast<uint8_t>(rxMic[i] ^ calcMic[i]);
    }
    return diff == 0u;
}

static void parseGtkKdes(
    const uint8_t *plain,
    size_t plain_len,
    Tb376fcWifi4WayCtx *ctx) {
    size_t p = 0u;
    while (p + 2u <= plain_len) {
        const uint8_t tag = plain[p];
        const uint8_t klen = plain[p + 1u];
        if (tag == 0xddu && klen == 0u) {
            /* IEEE 802.11i 0xdd 0x00 padding marker */
            break;
        }
        if (p + 2u + static_cast<size_t>(klen) > plain_len) {
            break;
        }
        if (tag == 0xddu && klen >= 6u) {
            const uint8_t *body = plain + p + 2u;
            /* IEEE 802.11i GTK KDE: OUI 00-0f-ac, Data Type 0x01 */
            if (body[0] == 0x00u && body[1] == 0x0fu && body[2] == 0xacu && body[3] == 0x01u) {
                const uint8_t keyIdx = static_cast<uint8_t>(body[4] & 0x03u);
                const size_t gtkBytes = static_cast<size_t>(klen - 6u);
                if (gtkBytes >= 16u && gtkBytes <= 32u) {
                    ctx->gtk_key_idx = keyIdx;
                    ctx->gtk_len = static_cast<uint8_t>(gtkBytes);
                    wcnZero(ctx->gtk, sizeof(ctx->gtk));
                    wcnCopy(ctx->gtk, body + 6u, gtkBytes);
                    ctx->gtk_valid = true;
                }
            }
        }
        /* Advance past RSN IE (0x30), vendor IEs, and other KDEs */
        p += 2u + static_cast<size_t>(klen);
    }
}

}  // namespace

extern "C" size_t tb376fc_wifi_build_wpa2_rsn_ie(
    const uint8_t *ap_rsn_ie,
    size_t ap_rsn_ie_len,
    uint8_t out_rsn_ie[128]) {
    if (!out_rsn_ie) {
        return 0u;
    }
    /* Standard 22-byte WPA2-PSK CCMP RSN IE */
    static const uint8_t kBaseRsn[22] = {
        0x30u, 0x14u,
        0x01u, 0x00u,                   /* RSN version 1 */
        0x00u, 0x0fu, 0xacu, 0x04u,     /* Group cipher: default CCMP-128 */
        0x01u, 0x00u,                   /* Pairwise count = 1 */
        0x00u, 0x0fu, 0xacu, 0x04u,     /* Pairwise cipher: CCMP-128 */
        0x01u, 0x00u,                   /* AKM count = 1 */
        0x00u, 0x0fu, 0xacu, 0x02u,     /* AKM: PSK (HMAC-SHA1) */
        0x00u, 0x00u                    /* RSN capabilities */
    };
    wcnZero(out_rsn_ie, 128u);
    wcnCopy(out_rsn_ie, kBaseRsn, sizeof(kBaseRsn));

    /* Mirror AP's advertised Group Cipher Suite (e.g. TKIP=0x02 on mixed WPA/WPA2 APs) */
    if (ap_rsn_ie && ap_rsn_ie_len >= 8u && ap_rsn_ie[0] == 0x30u && ap_rsn_ie[1] >= 6u) {
        if (ap_rsn_ie[4] == 0x00u && ap_rsn_ie[5] == 0x0fu && ap_rsn_ie[6] == 0xacu &&
            (ap_rsn_ie[7] == 0x02u || ap_rsn_ie[7] == 0x04u)) {
            out_rsn_ie[7] = ap_rsn_ie[7];
        }
        /* Check if AP ONLY supports AKM 06 (PSK-SHA256) without AKM 02 (PSK) */
        const size_t bodyEnd = (static_cast<size_t>(ap_rsn_ie[1]) + 2u <= ap_rsn_ie_len)
                                   ? (static_cast<size_t>(ap_rsn_ie[1]) + 2u)
                                   : ap_rsn_ie_len;
        size_t pos = 8u;
        if (pos + 2u <= bodyEnd) {
            const uint16_t pwCnt = rdLe16(ap_rsn_ie + pos);
            pos += 2u + static_cast<size_t>(pwCnt) * 4u;
            if (pos + 2u <= bodyEnd) {
                const uint16_t akmCnt = rdLe16(ap_rsn_ie + pos);
                pos += 2u;
                bool hasPsk02 = false;
                bool hasPsk06 = false;
                for (uint16_t i = 0u; i < akmCnt && pos + 4u <= bodyEnd; ++i, pos += 4u) {
                    if (ap_rsn_ie[pos] == 0x00u && ap_rsn_ie[pos + 1u] == 0x0fu && ap_rsn_ie[pos + 2u] == 0xacu) {
                        if (ap_rsn_ie[pos + 3u] == 0x02u) hasPsk02 = true;
                        if (ap_rsn_ie[pos + 3u] == 0x06u) hasPsk06 = true;
                    }
                }
                if (!hasPsk02 && hasPsk06) {
                    out_rsn_ie[19] = 0x06u;
                }
                if (pos + 2u <= bodyEnd) {
                    const uint16_t cap = rdLe16(ap_rsn_ie + pos);
                    if ((cap & (1u << 6)) != 0u) {
                        /* AP requires PMF (MFPR=1): advertise MFPC=1 */
                        out_rsn_ie[20] = 0x80u;
                    }
                }
            }
        }
    }
    return sizeof(kBaseRsn);
}

extern "C" size_t tb376fc_wifi_build_auth_req(
    const uint8_t sta_mac[6],
    const uint8_t bssid[6],
    uint16_t seq_num,
    uint8_t *out_frame,
    size_t out_cap) {
    if (!sta_mac || !bssid || !out_frame || out_cap < 30u) {
        return 0u;
    }
    wcnZero(out_frame, 30u);
    wrLe16(out_frame + 0u, 0x00b0u); /* Type=Mgmt(0), Subtype=Auth(11) */
    wrLe16(out_frame + 2u, 0x013au); /* Duration */
    wcnCopy(out_frame + 4u, bssid, 6u);
    wcnCopy(out_frame + 10u, sta_mac, 6u);
    wcnCopy(out_frame + 16u, bssid, 6u);
    wrLe16(out_frame + 22u, static_cast<uint16_t>((seq_num & 0x0fffu) << 4));
    wrLe16(out_frame + 24u, 0x0000u); /* Auth Algorithm: Open System */
    wrLe16(out_frame + 26u, 0x0001u); /* Auth Seq: 1 */
    wrLe16(out_frame + 28u, 0x0000u); /* Status: 0 */
    return 30u;
}

extern "C" bool tb376fc_wifi_parse_auth_resp(
    const uint8_t *frame,
    size_t frame_len,
    const uint8_t exp_bssid[6],
    const uint8_t exp_sta_mac[6],
    uint16_t *out_status) {
    if (!frame || frame_len < 30u || !exp_bssid || !exp_sta_mac) {
        return false;
    }
    const uint16_t fc = rdLe16(frame + 0u);
    if ((fc & 0x00fcu) != 0x00b0u) { /* Mgmt Auth */
        return false;
    }
    if (wcnCmp(frame + 4u, exp_sta_mac, 6u) != 0 ||
        wcnCmp(frame + 16u, exp_bssid, 6u) != 0) {
        return false;
    }
    const uint16_t algo = rdLe16(frame + 24u);
    const uint16_t seq = rdLe16(frame + 26u);
    const uint16_t status = rdLe16(frame + 28u);
    if (algo != 0u || seq != 2u) {
        return false;
    }
    if (out_status) *out_status = status;
    return true;
}

extern "C" size_t tb376fc_wifi_build_assoc_req(
    const uint8_t sta_mac[6],
    const uint8_t bssid[6],
    const uint8_t *ssid,
    uint8_t ssid_len,
    uint16_t ap_capab,
    bool band_5ghz,
    const uint8_t *rsn_ie,
    uint8_t rsn_ie_len,
    uint16_t seq_num,
    uint8_t *out_frame,
    size_t out_cap) {
    if (!sta_mac || !bssid || !out_frame || out_cap < 128u || ssid_len > 32u || (ssid_len > 0u && !ssid)) {
        return 0u;
    }
    wcnZero(out_frame, (out_cap < 256u) ? out_cap : 256u);
    wrLe16(out_frame + 0u, 0x0000u); /* Type=Mgmt(0), Subtype=AssocReq(0) */
    wrLe16(out_frame + 2u, 0x013au); /* Duration */
    wcnCopy(out_frame + 4u, bssid, 6u);
    wcnCopy(out_frame + 10u, sta_mac, 6u);
    wcnCopy(out_frame + 16u, bssid, 6u);
    wrLe16(out_frame + 22u, static_cast<uint16_t>((seq_num & 0x0fffu) << 4));

    uint16_t cap = 0x0001u; /* ESS */
    if (rsn_ie && rsn_ie_len >= 4u) {
        cap |= 0x0010u; /* Privacy */
    }
    if (!band_5ghz) {
        if ((ap_capab & 0x0020u) != 0u) cap |= 0x0020u; /* Short Preamble */
        if ((ap_capab & 0x0400u) != 0u) cap |= 0x0400u; /* Short Slot Time */
    }
    wrLe16(out_frame + 24u, cap);
    wrLe16(out_frame + 26u, 10u); /* Listen Interval = 10 beacons */

    size_t pos = 28u;
    if (!appendIeBuf(out_frame, out_cap, &pos, 0x00u, ssid, ssid_len)) return 0u;

    if (band_5ghz) {
        static const uint8_t kRates5g[8] = {0x8cu, 0x12u, 0x98u, 0x24u, 0xb0u, 0x48u, 0x60u, 0x6cu};
        if (!appendIeBuf(out_frame, out_cap, &pos, 0x01u, kRates5g, sizeof(kRates5g))) return 0u;
    } else {
        static const uint8_t kRates2g[8] = {0x82u, 0x84u, 0x8bu, 0x96u, 0x0cu, 0x12u, 0x18u, 0x24u};
        static const uint8_t kExt2g[4] = {0x30u, 0x48u, 0x60u, 0x6cu};
        if (!appendIeBuf(out_frame, out_cap, &pos, 0x01u, kRates2g, sizeof(kRates2g))) return 0u;
        if (!appendIeBuf(out_frame, out_cap, &pos, 0x32u, kExt2g, sizeof(kExt2g))) return 0u;
    }

    /* IE 0x2d: HT Capabilities (26 B: HT20, Short GI 20, Rx STBC 1, MCS 0..15) */
    static const uint8_t kHtCaps[26] = {
        0x2du, 0x01u,             /* HT Cap Info: LDPC|SMPS_NONE|SGI20|RX_STBC1 */
        0x1bu,                    /* A-MPDU params: max 64K, spacing 8us */
        0xffu, 0xffu, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,
        0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, /* MCS set (16 B) */
        0x00u, 0x00u,             /* HT Extended Caps */
        0x00u, 0x00u, 0x00u, 0x00u, /* TxBF Caps */
        0x00u                     /* ASEL Caps */
    };
    if (!appendIeBuf(out_frame, out_cap, &pos, 0x2du, kHtCaps, sizeof(kHtCaps))) return 0u;

    /* IE 0x30: Exact RSN IE (MUST match EAPOL M2 RSN IE byte-for-byte!) */
    if (rsn_ie && rsn_ie_len >= 4u) {
        if (pos + static_cast<size_t>(rsn_ie_len) > out_cap) return 0u;
        wcnCopy(out_frame + pos, rsn_ie, rsn_ie_len);
        pos += rsn_ie_len;
    }

    /* IE 0xdd: WMM / WME Info Element (7 B) */
    static const uint8_t kWmmIe[7] = {0x00u, 0x50u, 0xf2u, 0x02u, 0x00u, 0x01u, 0x00u};
    if (!appendIeBuf(out_frame, out_cap, &pos, 0xddu, kWmmIe, sizeof(kWmmIe))) return 0u;
    return pos;
}

extern "C" bool tb376fc_wifi_parse_assoc_resp(
    const uint8_t *frame,
    size_t frame_len,
    const uint8_t exp_bssid[6],
    const uint8_t exp_sta_mac[6],
    uint16_t *out_status,
    uint16_t *out_aid) {
    if (!frame || frame_len < 30u || !exp_bssid || !exp_sta_mac) {
        return false;
    }
    const uint16_t fc = rdLe16(frame + 0u);
    const uint16_t typeSub = static_cast<uint16_t>(fc & 0x00fcu);
    if (typeSub != 0x0010u && typeSub != 0x0030u) { /* AssocResp(1) or ReassocResp(3) */
        return false;
    }
    if (wcnCmp(frame + 4u, exp_sta_mac, 6u) != 0 ||
        wcnCmp(frame + 16u, exp_bssid, 6u) != 0) {
        return false;
    }
    if (out_status) *out_status = rdLe16(frame + 26u);
    if (out_aid) *out_aid = static_cast<uint16_t>(rdLe16(frame + 28u) & 0x3fffu);
    return true;
}

extern "C" size_t tb376fc_wifi_build_deauth(
    const uint8_t sta_mac[6],
    const uint8_t bssid[6],
    uint16_t reason_code,
    uint16_t seq_num,
    uint8_t *out_frame,
    size_t out_cap) {
    if (!sta_mac || !bssid || !out_frame || out_cap < 26u) {
        return 0u;
    }
    wcnZero(out_frame, 26u);
    wrLe16(out_frame + 0u, 0x00c0u); /* Type=Mgmt(0), Subtype=Deauth(12) */
    wrLe16(out_frame + 2u, 0x013au);
    wcnCopy(out_frame + 4u, bssid, 6u);
    wcnCopy(out_frame + 10u, sta_mac, 6u);
    wcnCopy(out_frame + 16u, bssid, 6u);
    wrLe16(out_frame + 22u, static_cast<uint16_t>((seq_num & 0x0fffu) << 4));
    wrLe16(out_frame + 24u, reason_code ? reason_code : 3u);
    return 26u;
}

extern "C" void tb376fc_wifi_4way_init(
    Tb376fcWifi4WayCtx *ctx,
    const uint8_t sta_mac[6],
    const uint8_t bssid[6],
    const uint8_t pmk[32],
    const uint8_t *rsn_ie,
    uint8_t rsn_ie_len,
    uint64_t entropy_seed) {
    if (!ctx) return;
    wcnZero(ctx, sizeof(*ctx));
    ctx->state = TB376FC_4WAY_WAIT_M1;
    if (sta_mac) wcnCopy(ctx->sta_mac, sta_mac, 6u);
    if (bssid) wcnCopy(ctx->bssid, bssid, 6u);
    if (pmk) wcnCopy(ctx->pmk, pmk, 32u);
    if (rsn_ie && rsn_ie_len > 0u) {
        const uint8_t n = (rsn_ie_len <= sizeof(ctx->rsn_ie)) ? rsn_ie_len : static_cast<uint8_t>(sizeof(ctx->rsn_ie));
        wcnCopy(ctx->rsn_ie, rsn_ie, n);
        ctx->rsn_ie_len = n;
    }
    /* Derive 32B SNonce via SHA-256(seed || sta_mac || bssid || "TB376FC-") */
    uint8_t seedBuf[64];
    wcnZero(seedBuf, sizeof(seedBuf));
    wrLe64(seedBuf + 0u, entropy_seed);
    if (sta_mac) wcnCopy(seedBuf + 8u, sta_mac, 6u);
    if (bssid) wcnCopy(seedBuf + 14u, bssid, 6u);
    static const char kTag[] = "TB376FC-WIFI-SNONCE";
    wcnCopy(seedBuf + 20u, kTag, sizeof(kTag) - 1u);
    tb376fc_wifi_sha256(seedBuf, 38u, ctx->snonce);
    wcnZero(seedBuf, sizeof(seedBuf));
    ctx->desc_ver = 2u;
}

extern "C" void tb376fc_wifi_4way_set_snonce(
    Tb376fcWifi4WayCtx *ctx,
    const uint8_t snonce[32]) {
    if (!ctx || !snonce) return;
    wcnCopy(ctx->snonce, snonce, 32u);
}

extern "C" void tb376fc_wifi_4way_zero(Tb376fcWifi4WayCtx *ctx) {
    if (!ctx) return;
    wcnZero(ctx, sizeof(*ctx));
}

namespace {

static bool replayGt(const uint8_t a[8], const uint8_t b[8]) {
    return rdBe64(a) > rdBe64(b);
}

static bool ctBytesEqual(const uint8_t *a, const uint8_t *b, size_t n) {
    uint8_t diff = 0u;
    for (size_t i = 0u; i < n; ++i) {
        diff |= static_cast<uint8_t>(a[i] ^ b[i]);
    }
    return diff == 0u;
}

}  // namespace

extern "C" uint32_t tb376fc_wifi_eapol_handle_rx(
    Tb376fcWifi4WayCtx *ctx,
    const uint8_t *rx_eth,
    size_t rx_len,
    uint8_t *out_tx_eth,
    size_t out_tx_cap,
    size_t *out_tx_len) {
    if (out_tx_len) *out_tx_len = 0u;
    if (!ctx || !rx_eth || rx_len < 14u + 4u + 95u) {
        return TB376FC_EAPOL_ACT_NONE;
    }
    /* Must be EtherType 0x888E (PAE / EAPOL) */
    if (rx_eth[12] != 0x88u || rx_eth[13] != 0x8eu) {
        return TB376FC_EAPOL_ACT_NONE;
    }
    const uint8_t *eapol = rx_eth + 14u;
    const size_t eapolAvail = rx_len - 14u;
    const uint8_t eapolVer = eapol[0];
    const uint8_t eapolType = eapol[1];
    const uint16_t eapolBodyLen = rdBe16(eapol + 2u);
    if (eapolType != 0x03u || eapolBodyLen < 95u || static_cast<size_t>(eapolBodyLen) + 4u > eapolAvail) {
        return TB376FC_EAPOL_ACT_NONE;
    }
    const size_t eapolTotal = static_cast<size_t>(eapolBodyLen) + 4u;
    const uint8_t *keyHdr = eapol + 4u;
    const uint8_t descType = keyHdr[0];
    if (descType != 0x02u && descType != 0xfeu) {
        return TB376FC_EAPOL_ACT_NONE;
    }
    const uint16_t keyInfo = rdBe16(keyHdr + 1u);
    const uint8_t descVer = static_cast<uint8_t>(keyInfo & 0x0007u);
    const bool isPairwise = (keyInfo & 0x0008u) != 0u;
    const bool isInstall  = (keyInfo & 0x0040u) != 0u;
    const bool isAck      = (keyInfo & 0x0080u) != 0u;
    const bool isMic      = (keyInfo & 0x0100u) != 0u;
    const bool isSecure   = (keyInfo & 0x0200u) != 0u;
    const bool isEncData  = (keyInfo & 0x1000u) != 0u;
    const uint8_t *replay = keyHdr + 5u;
    const uint8_t *nonce  = keyHdr + 13u;
    const uint8_t *rsc    = keyHdr + 61u;
    const uint16_t kdLen  = rdBe16(keyHdr + 93u);
    if (95u + static_cast<size_t>(kdLen) > static_cast<size_t>(eapolBodyLen)) {
        return TB376FC_EAPOL_ACT_NONE;
    }
    const uint8_t *kdPtr = keyHdr + 95u;

    /* 1) Message 1 (AP -> STA): Pairwise=1, ACK=1, MIC=0, Install=0 */
    if (isPairwise && isAck && !isMic && !isInstall) {
        /* Reject post-completion unauthenticated M1 (prevents PTK overwrite & SNonce reuse) */
        if (ctx->state == TB376FC_4WAY_COMPLETE || ctx->ptk_installed) {
            return TB376FC_EAPOL_ACT_NONE;
        }
        /* Reject stale/replayed M1 when a replay counter has already been observed */
        if (ctx->has_last_replay && !replayGt(replay, ctx->last_replay)) {
            return TB376FC_EAPOL_ACT_NONE;
        }
        ctx->desc_ver = (descVer == 3u) ? 3u : 2u;
        wcnCopy(ctx->anonce, nonce, 32u);
        wcnCopy(ctx->last_replay, replay, 8u);
        ctx->has_last_replay = 1u;
        ctx->m1_count += 1u;
        if (tb376fc_wifi_wpa_derive_ptk(
                ctx->pmk, ctx->bssid, ctx->sta_mac, ctx->anonce, ctx->snonce,
                ctx->desc_ver == 3u, ctx->kck, ctx->kek, ctx->tk) != TB376FC_WIFI_OK) {
            ctx->state = TB376FC_4WAY_FAILED;
            return TB376FC_EAPOL_ACT_MIC_FAIL;
        }
        ctx->ptk_valid = true;
        ctx->state = TB376FC_4WAY_WAIT_M3;

        /* Build Message 2 (STA -> AP) */
        const size_t m2BodyLen = 95u + static_cast<size_t>(ctx->rsn_ie_len);
        const size_t m2Total = 14u + 4u + m2BodyLen;
        if (!out_tx_eth || m2Total > out_tx_cap) {
            return TB376FC_EAPOL_ACT_NONE;
        }
        wcnZero(out_tx_eth, m2Total);
        wcnCopy(out_tx_eth + 0u, ctx->bssid, 6u);
        wcnCopy(out_tx_eth + 6u, ctx->sta_mac, 6u);
        out_tx_eth[12] = 0x88u;
        out_tx_eth[13] = 0x8eu;

        uint8_t *oEapol = out_tx_eth + 14u;
        oEapol[0] = (eapolVer == 2u) ? 2u : 1u;
        oEapol[1] = 0x03u;
        wrBe16(oEapol + 2u, static_cast<uint16_t>(m2BodyLen));
        uint8_t *oKey = oEapol + 4u;
        oKey[0] = descType;
        wrBe16(oKey + 1u, static_cast<uint16_t>(0x0108u | ctx->desc_ver)); /* Pairwise|MIC|ver */
        wrBe16(oKey + 3u, 0u);
        wcnCopy(oKey + 5u, replay, 8u);
        wcnCopy(oKey + 13u, ctx->snonce, 32u);
        wrBe16(oKey + 93u, ctx->rsn_ie_len);
        if (ctx->rsn_ie_len > 0u) {
            wcnCopy(oKey + 95u, ctx->rsn_ie, ctx->rsn_ie_len);
        }
        computeEapolMic(ctx->desc_ver, ctx->kck, oEapol, 4u + m2BodyLen, oKey + 77u);
        if (out_tx_len) *out_tx_len = m2Total;
        return TB376FC_EAPOL_ACT_SEND_FRAME;
    }

    /* 2) Message 3 (AP -> STA): Pairwise=1, ACK=1, MIC=1, Install=1 */
    if (isPairwise && isAck && isMic) {
        if (!ctx->ptk_valid || !ctx->has_last_replay) {
            return TB376FC_EAPOL_ACT_NONE;
        }
        /* Strictly monotonic replay counter (checked BEFORE MIC; updated ONLY AFTER MIC passes) */
        if (!replayGt(replay, ctx->last_replay)) {
            return TB376FC_EAPOL_ACT_NONE;
        }
        /* IEEE 802.11i: M3 ANonce MUST match M1 ANonce */
        if (!ctBytesEqual(nonce, ctx->anonce, 32u)) {
            return TB376FC_EAPOL_ACT_MIC_FAIL;
        }
        const uint8_t effVer = (descVer == 3u) ? 3u : 2u;
        if (!verifyEapolMic(effVer, ctx->kck, eapol, eapolTotal)) {
            if (!ctx->ptk_installed) {
                ctx->state = TB376FC_4WAY_FAILED;
            }
            return TB376FC_EAPOL_ACT_MIC_FAIL;
        }
        wcnCopy(ctx->last_replay, replay, 8u);
        ctx->has_last_replay = 1u;
        ctx->m3_count += 1u;

        /* KRACK (CVE-2017-13077): NEVER reinstall already-installed PTK/GTK on retransmitted M3! */
        uint32_t actions = TB376FC_EAPOL_ACT_NONE;
        if (!ctx->ptk_installed) {
            wcnCopy(ctx->gtk_rsc, rsc, 8u);
            if (isEncData && kdLen >= 24u) {
                uint8_t plain[256];
                size_t plainLen = 0u;
                if (tb376fc_wifi_aes_key_unwrap(ctx->kek, kdPtr, kdLen, plain, &plainLen) == TB376FC_WIFI_OK) {
                    parseGtkKdes(plain, plainLen, ctx);
                }
                wcnZero(plain, sizeof(plain));
            }
            ctx->ptk_installed = true;
            actions |= TB376FC_EAPOL_ACT_INSTALL_PTK | TB376FC_EAPOL_ACT_COMPLETE;
            if (ctx->gtk_valid) {
                ctx->gtk_installed = true;
                actions |= TB376FC_EAPOL_ACT_INSTALL_GTK;
            }
        }

        /* Build Message 4 (STA -> AP): Pairwise|MIC|Secure|ver, zero nonce, zero key_data */
        const size_t m4BodyLen = 95u;
        const size_t m4Total = 14u + 4u + m4BodyLen;
        if (out_tx_eth && m4Total <= out_tx_cap) {
            wcnZero(out_tx_eth, m4Total);
            wcnCopy(out_tx_eth + 0u, ctx->bssid, 6u);
            wcnCopy(out_tx_eth + 6u, ctx->sta_mac, 6u);
            out_tx_eth[12] = 0x88u;
            out_tx_eth[13] = 0x8eu;

            uint8_t *oEapol = out_tx_eth + 14u;
            oEapol[0] = (eapolVer == 2u) ? 2u : 1u;
            oEapol[1] = 0x03u;
            wrBe16(oEapol + 2u, static_cast<uint16_t>(m4BodyLen));
            uint8_t *oKey = oEapol + 4u;
            oKey[0] = descType;
            wrBe16(oKey + 1u, static_cast<uint16_t>(0x0308u | effVer)); /* Pairwise|MIC|Secure|ver */
            wrBe16(oKey + 3u, 0u);
            wcnCopy(oKey + 5u, replay, 8u);
            computeEapolMic(effVer, ctx->kck, oEapol, 4u + m4BodyLen, oKey + 77u);
            if (out_tx_len) *out_tx_len = m4Total;
            actions |= TB376FC_EAPOL_ACT_SEND_FRAME;
        }
        ctx->state = TB376FC_4WAY_COMPLETE;
        return actions;
    }

    /* 3) Group Key Handshake M1 (AP -> STA): Pairwise=0, ACK=1, MIC=1, Secure=1 */
    if (!isPairwise && isAck && isMic && isSecure) {
        if (!ctx->ptk_valid || !ctx->ptk_installed || ctx->state != TB376FC_4WAY_COMPLETE ||
            !ctx->has_last_replay) {
            return TB376FC_EAPOL_ACT_NONE;
        }
        /* Strictly monotonic replay counter (checked BEFORE MIC; updated ONLY AFTER MIC passes) */
        if (!replayGt(replay, ctx->last_replay)) {
            return TB376FC_EAPOL_ACT_NONE;
        }
        const uint8_t effVer = (descVer == 3u) ? 3u : 2u;
        if (!verifyEapolMic(effVer, ctx->kck, eapol, eapolTotal)) {
            return TB376FC_EAPOL_ACT_MIC_FAIL;
        }
        wcnCopy(ctx->last_replay, replay, 8u);
        ctx->has_last_replay = 1u;

        uint32_t actions = TB376FC_EAPOL_ACT_NONE;
        if (isEncData && kdLen >= 24u) {
            uint8_t plain[256];
            size_t plainLen = 0u;
            if (tb376fc_wifi_aes_key_unwrap(ctx->kek, kdPtr, kdLen, plain, &plainLen) == TB376FC_WIFI_OK) {
                Tb376fcWifi4WayCtx tmpGtk;
                wcnZero(&tmpGtk, sizeof(tmpGtk));
                parseGtkKdes(plain, plainLen, &tmpGtk);
                if (tmpGtk.gtk_valid) {
                    /* KRACK (CVE-2017-13078): NEVER reinstall an identical already-installed GTK! */
                    const bool sameGtk = ctx->gtk_installed &&
                                         ctx->gtk_valid &&
                                         (tmpGtk.gtk_key_idx == ctx->gtk_key_idx) &&
                                         (tmpGtk.gtk_len == ctx->gtk_len) &&
                                         ctBytesEqual(tmpGtk.gtk, ctx->gtk, tmpGtk.gtk_len);
                    if (!sameGtk) {
                        wcnCopy(ctx->gtk, tmpGtk.gtk, sizeof(ctx->gtk));
                        ctx->gtk_len = tmpGtk.gtk_len;
                        ctx->gtk_key_idx = tmpGtk.gtk_key_idx;
                        ctx->gtk_valid = true;
                        ctx->gtk_installed = true;
                        wcnCopy(ctx->gtk_rsc, rsc, 8u);
                        actions |= TB376FC_EAPOL_ACT_INSTALL_GTK;
                    }
                }
                wcnZero(&tmpGtk, sizeof(tmpGtk));
            }
            wcnZero(plain, sizeof(plain));
        }
        ctx->group_rekey_count += 1u;
        const size_t gm2Total = 14u + 4u + 95u;
        if (out_tx_eth && gm2Total <= out_tx_cap) {
            wcnZero(out_tx_eth, gm2Total);
            wcnCopy(out_tx_eth + 0u, ctx->bssid, 6u);
            wcnCopy(out_tx_eth + 6u, ctx->sta_mac, 6u);
            out_tx_eth[12] = 0x88u;
            out_tx_eth[13] = 0x8eu;
            uint8_t *oEapol = out_tx_eth + 14u;
            oEapol[0] = (eapolVer == 2u) ? 2u : 1u;
            oEapol[1] = 0x03u;
            wrBe16(oEapol + 2u, 95u);
            uint8_t *oKey = oEapol + 4u;
            oKey[0] = descType;
            wrBe16(oKey + 1u, static_cast<uint16_t>(0x0300u | effVer)); /* Group|MIC|Secure|ver */
            wcnCopy(oKey + 5u, replay, 8u);
            computeEapolMic(effVer, ctx->kck, oEapol, 99u, oKey + 77u);
            if (out_tx_len) *out_tx_len = gm2Total;
            actions |= TB376FC_EAPOL_ACT_SEND_FRAME;
        }
        return actions;
    }

    return TB376FC_EAPOL_ACT_NONE;
}
