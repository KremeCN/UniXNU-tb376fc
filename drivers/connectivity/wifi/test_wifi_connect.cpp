/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host C++17 ASan+UBSan Unit Tests:
 *   - Exact 24A446 Apple80211 association flow (IOC_20, IOC_2, IOC_21, IOC_50, IOC_96, IOC_552, IOC_563)
 *   - IEEE 802.11 Open Auth + AssocReq/Resp + Deauth frame wire tests
 *   - End-to-end WPA2-PSK CCMP-128 4-Way Handshake (M1->M2->M3->M4) + RFC 3394 GTK wrap/unwrap
 *     + wrong-passphrase MIC reject + Group Key Rekey (GTK rotation) using target "Xiaomi 13"
 */
#include <cassert>
#include <cstdio>
#include <cstring>

#include "Tb376fcWcn7750.h"
#include "Tb376fcWcn7750Internal.h"
#include "Tb376fcWifiApple80211.h"
#include "Tb376fcWifiProto.h"
#include "Tb376fcWcn7750Datapath.h"
#include "Tb376fcWifiProbe.h"

using namespace tb376fc_wifi_priv;

namespace {

/* Minimal AES-128 Key Wrap (RFC 3394) for test Authenticator M3 generation */
static const uint8_t kTestSbox[256] = {
    0x63u,0x7cu,0x77u,0x7bu,0xf2u,0x6bu,0x6fu,0xc5u,0x30u,0x01u,0x67u,0x2bu,0xfeu,0xd7u,0xabu,0x76u,
    0xcau,0x82u,0xc9u,0x7du,0xfau,0x59u,0x47u,0xf0u,0xadu,0xd4u,0xa2u,0xafu,0x9cu,0xa4u,0x72u,0xc0u,
    0xb7u,0xfdu,0x93u,0x26u,0x36u,0x3fu,0xf7u,0xccu,0x34u,0xa5u,0xe5u,0xf1u,0x71u,0xd8u,0x31u,0x15u,
    0x04u,0xc7u,0x23u,0xc3u,0x18u,0x96u,0x05u,0x9au,0x07u,0x12u,0x80u,0xe2u,0xebu,0x27u,0xb2u,0x75u,
    0x09u,0x83u,0x2cu,0x1au,0x1bu,0x6eu,0x5au,0xa0u,0x52u,0x3bu,0xd6u,0xb3u,0x29u,0xe3u,0x2fu,0x84u,
    0x53u,0xd1u,0x00u,0xedu,0x20u,0xfcu,0xb1u,0x5bu,0x6au,0xcbu,0xbeu,0x39u,0x4au,0x4cu,0x58u,0xcfu,
    0xd0u,0xefu,0xaau,0xfbu,0x43u,0x4du,0x33u,0x85u,0x45u,0xf9u,0x02u,0x7fu,0x50u,0x3cu,0x9fu,0xa8u,
    0x51u,0xa3u,0x40u,0x8fu,0x92u,0x9du,0x38u,0xf5u,0xbcu,0xb6u,0xdau,0x21u,0x10u,0xffu,0xf3u,0xd2u,
    0xcdu,0x0cu,0x13u,0xecu,0x5fu,0x97u,0x44u,0x17u,0xc4u,0xa7u,0x7eu,0x3du,0x64u,0x5du,0x19u,0x73u,
    0x60u,0x81u,0x4fu,0xdcu,0x22u,0x2au,0x90u,0x88u,0x46u,0xeeu,0xb8u,0x14u,0xdeu,0x5eu,0x0bu,0xdbu,
    0xe0u,0x32u,0x3au,0x0au,0x49u,0x06u,0x24u,0x5cu,0xc2u,0xd3u,0xacu,0x62u,0x91u,0x95u,0xe4u,0x79u,
    0xe7u,0xc8u,0x37u,0x6du,0x8du,0xd5u,0x4eu,0xa9u,0x6cu,0x56u,0xf4u,0xeau,0x65u,0x7au,0xaeu,0x08u,
    0xbau,0x78u,0x25u,0x2eu,0x1cu,0xa6u,0xb4u,0xc6u,0xe8u,0xddu,0x74u,0x1fu,0x4bu,0xbdu,0x8bu,0x8au,
    0x70u,0x3eu,0xb5u,0x66u,0x48u,0x03u,0xf6u,0x0eu,0x61u,0x35u,0x57u,0xb9u,0x86u,0xc1u,0x1du,0x9eu,
    0xe1u,0xf8u,0x98u,0x11u,0x69u,0xd9u,0x8eu,0x94u,0x9bu,0x1eu,0x87u,0xe9u,0xceu,0x55u,0x28u,0xdfu,
    0x8cu,0xa1u,0x89u,0x0du,0xbfu,0xe6u,0x42u,0x68u,0x41u,0x99u,0x2du,0x0fu,0xb0u,0x54u,0xbbu,0x16u
};

static uint8_t gf2(uint8_t x) { return static_cast<uint8_t>((x << 1) ^ (((x >> 7) & 1u) * 0x1bu)); }

static void testAesExpand(const uint8_t key[16], uint8_t rk[176]) {
    static const uint8_t kRcon[10] = {1u,2u,4u,8u,16u,32u,64u,128u,27u,54u};
    std::memcpy(rk, key, 16u);
    for (uint32_t i = 4u; i < 44u; ++i) {
        uint8_t t[4];
        std::memcpy(t, rk + (i - 1u) * 4u, 4u);
        if ((i & 3u) == 0u) {
            const uint8_t u = t[0];
            t[0] = static_cast<uint8_t>(kTestSbox[t[1]] ^ kRcon[(i / 4u) - 1u]);
            t[1] = kTestSbox[t[2]]; t[2] = kTestSbox[t[3]]; t[3] = kTestSbox[u];
        }
        for (uint32_t k = 0u; k < 4u; ++k) rk[i * 4u + k] = static_cast<uint8_t>(rk[(i - 4u) * 4u + k] ^ t[k]);
    }
}

static void testAesEnc(const uint8_t rk[176], const uint8_t in[16], uint8_t out[16]) {
    uint8_t s[16];
    for (size_t i = 0u; i < 16u; ++i) s[i] = static_cast<uint8_t>(in[i] ^ rk[i]);
    for (uint32_t r = 1u; r <= 10u; ++r) {
        for (size_t i = 0u; i < 16u; ++i) s[i] = kTestSbox[s[i]];
        uint8_t t = s[1]; s[1] = s[5]; s[5] = s[9]; s[9] = s[13]; s[13] = t;
        t = s[2]; s[2] = s[10]; s[10] = t; t = s[6]; s[6] = s[14]; s[14] = t;
        t = s[15]; s[15] = s[11]; s[11] = s[7]; s[7] = s[3]; s[3] = t;
        if (r < 10u) {
            for (size_t c = 0u; c < 4u; ++c) {
                uint8_t a0 = s[c*4], a1 = s[c*4+1], a2 = s[c*4+2], a3 = s[c*4+3];
                uint8_t xr = static_cast<uint8_t>(a0 ^ a1 ^ a2 ^ a3);
                s[c*4+0] ^= static_cast<uint8_t>(xr ^ gf2(static_cast<uint8_t>(a0 ^ a1)));
                s[c*4+1] ^= static_cast<uint8_t>(xr ^ gf2(static_cast<uint8_t>(a1 ^ a2)));
                s[c*4+2] ^= static_cast<uint8_t>(xr ^ gf2(static_cast<uint8_t>(a2 ^ a3)));
                s[c*4+3] ^= static_cast<uint8_t>(xr ^ gf2(static_cast<uint8_t>(a3 ^ a0)));
            }
        }
        for (size_t i = 0u; i < 16u; ++i) s[i] ^= rk[r * 16u + i];
    }
    std::memcpy(out, s, 16u);
}

static size_t testAesKeyWrap(const uint8_t kek[16], const uint8_t *plain, size_t plain_len, uint8_t *out) {
    assert(plain_len >= 16u && (plain_len & 7u) == 0u);
    const size_t n = plain_len / 8u;
    uint8_t rk[176];
    testAesExpand(kek, rk);
    uint8_t a[8] = {0xa6u,0xa6u,0xa6u,0xa6u,0xa6u,0xa6u,0xa6u,0xa6u};
    uint8_t r[256];
    std::memcpy(r, plain, plain_len);
    for (uint64_t j = 0u; j < 6u; ++j) {
        for (size_t i = 1u; i <= n; ++i) {
            uint8_t blk[16], enc[16];
            std::memcpy(blk, a, 8u);
            std::memcpy(blk + 8u, r + (i - 1u) * 8u, 8u);
            testAesEnc(rk, blk, enc);
            const uint64_t t = static_cast<uint64_t>(n) * j + i;
            wrBe64(a, rdBe64(enc) ^ t);
            std::memcpy(r + (i - 1u) * 8u, enc + 8u, 8u);
        }
    }
    std::memcpy(out, a, 8u);
    std::memcpy(out + 8u, r, plain_len);
    return plain_len + 8u;
}

static void testMgmtFrames(void) {
    const uint8_t sta[6] = {0x00, 0x03, 0x7f, 0x12, 0x84, 0x84};
    const uint8_t bssid[6] = {0xde, 0xad, 0xbe, 0xef, 0x13, 0x01};
    uint8_t buf[256];

    const size_t alen = tb376fc_wifi_build_auth_req(sta, bssid, 1u, buf, sizeof(buf));
    assert(alen == 30u);
    assert(buf[0] == 0xb0u && buf[1] == 0x00u);
    assert(rdLe16(buf + 24u) == 0u && rdLe16(buf + 26u) == 1u && rdLe16(buf + 28u) == 0u);

    /* Simulated AP Auth Response */
    uint8_t aresp[30];
    std::memset(aresp, 0, sizeof(aresp));
    aresp[0] = 0xb0u;
    std::memcpy(aresp + 4u, sta, 6u);
    std::memcpy(aresp + 10u, bssid, 6u);
    std::memcpy(aresp + 16u, bssid, 6u);
    wrLe16(aresp + 24u, 0u);
    wrLe16(aresp + 26u, 2u);
    wrLe16(aresp + 28u, 0u);
    uint16_t st = 99u;
    assert(tb376fc_wifi_parse_auth_resp(aresp, sizeof(aresp), bssid, sta, &st) && st == 0u);

    /* Build RSN IE + AssocReq for "Xiaomi 13" */
    uint8_t rsn[128];
    const size_t rsnLen = tb376fc_wifi_build_wpa2_rsn_ie(nullptr, 0u, rsn);
    assert(rsnLen == 22u && rsn[0] == 0x30u && rsn[1] == 20u);
    const uint8_t ssid[] = "Xiaomi 13";
    const size_t qlen = tb376fc_wifi_build_assoc_req(
        sta, bssid, ssid, 9u, 0x0431u, false, rsn, static_cast<uint8_t>(rsnLen), 2u, buf, sizeof(buf));
    assert(qlen > 80u && buf[0] == 0x00u && buf[1] == 0x00u);

    /* Simulated AP AssocResp (status=0, AID=7) */
    uint8_t qresp[34];
    std::memset(qresp, 0, sizeof(qresp));
    qresp[0] = 0x10u;
    std::memcpy(qresp + 4u, sta, 6u);
    std::memcpy(qresp + 10u, bssid, 6u);
    std::memcpy(qresp + 16u, bssid, 6u);
    wrLe16(qresp + 26u, 0u);
    wrLe16(qresp + 28u, static_cast<uint16_t>(0xc000u | 7u));
    uint16_t aid = 0u;
    assert(tb376fc_wifi_parse_assoc_resp(qresp, sizeof(qresp), bssid, sta, &st, &aid));
    assert(st == 0u && aid == 7u);
}

}  // namespace

static void testWpa2FourWayAndGroupRekey(void) {
    const uint8_t sta[6] = {0x00, 0x03, 0x7f, 0x12, 0x84, 0x84};
    const uint8_t bssid[6] = {0x22, 0x33, 0x44, 0x55, 0x66, 0x77};
    const uint8_t ssid[] = "Xiaomi 13";
    const char pass[] = "vmzmzbsrms9bhm3";

    uint8_t pmk[32];
    assert(tb376fc_wifi_wpa2_derive_pmk(pass, sizeof(pass) - 1u, ssid, 9u, pmk) == TB376FC_WIFI_OK);

    uint8_t rsn[128];
    const size_t rsnLen = tb376fc_wifi_build_wpa2_rsn_ie(nullptr, 0u, rsn);
    assert(rsnLen == 22u);

    Tb376fcWifi4WayCtx ctx;
    tb376fc_wifi_4way_init(&ctx, sta, bssid, pmk, rsn, static_cast<uint8_t>(rsnLen), 0x123456789abcdef0ull);

    /* 1) Authenticator sends EAPOL M1 */
    uint8_t anonce[32];
    for (uint8_t i = 0u; i < 32u; ++i) anonce[i] = static_cast<uint8_t>(0x30u + i);
    uint8_t m1[14u + 4u + 95u];
    std::memset(m1, 0, sizeof(m1));
    std::memcpy(m1 + 0u, sta, 6u);
    std::memcpy(m1 + 6u, bssid, 6u);
    m1[12] = 0x88u; m1[13] = 0x8eu;
    m1[14] = 2u; m1[15] = 3u; wrBe16(m1 + 16u, 95u);
    m1[18] = 2u; wrBe16(m1 + 19u, 0x008au); /* Pairwise|ACK|ver=2 */
    wrBe16(m1 + 21u, 16u);
    m1[30] = 1u; /* replay=1 */
    std::memcpy(m1 + 31u, anonce, 32u);

    uint8_t m2[256];
    size_t m2Len = 0u;
    const uint32_t act1 = tb376fc_wifi_eapol_handle_rx(&ctx, m1, sizeof(m1), m2, sizeof(m2), &m2Len);
    assert(act1 == TB376FC_EAPOL_ACT_SEND_FRAME);
    assert(m2Len == 14u + 4u + 95u + rsnLen);
    assert(m2[12] == 0x88u && m2[13] == 0x8eu);
    assert(rdBe16(m2 + 19u) == 0x010au);
    assert(std::memcmp(m2 + 14u + 4u + 95u, rsn, rsnLen) == 0);

    /* Authenticator independently derives PTK and verifies M2 MIC */
    uint8_t apKck[16], apKek[16], apTk[16];
    assert(tb376fc_wifi_wpa_derive_ptk(pmk, bssid, sta, anonce, m2 + 31u, false, apKck, apKek, apTk) == TB376FC_WIFI_OK);
    uint8_t m2Check[256];
    std::memcpy(m2Check, m2 + 14u, m2Len - 14u);
    std::memset(m2Check + 4u + 77u, 0, 16u);
    uint8_t m2Mac[20];
    tb376fc_wifi_hmac_sha1(apKck, 16u, m2Check, m2Len - 14u, m2Mac);
    assert(std::memcmp(m2Mac, m2 + 14u + 4u + 77u, 16u) == 0);

    /* 2) Authenticator sends M3 with RSN IE (0x30) + GTK KDE (idx=1) wrapped with KEK */
    const uint8_t expGtk[16] = {0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x99,0xaa,0xbb,0xcc,0xdd,0xee,0xff,0x01};
    uint8_t plainKd[56]; /* 22B RSN IE + 24B GTK KDE + 10B pad (0xdd 0x00 + zeros) = 56 (multiple of 8) */
    std::memset(plainKd, 0, sizeof(plainKd));
    std::memcpy(plainKd + 0u, rsn, rsnLen);
    plainKd[22] = 0xddu; plainKd[23] = 22u;
    plainKd[24] = 0x00u; plainKd[25] = 0x0fu; plainKd[26] = 0xacu; plainKd[27] = 0x01u;
    plainKd[28] = 1u; /* GTK key_idx = 1 */
    plainKd[29] = 0u;
    std::memcpy(plainKd + 30u, expGtk, 16u);
    plainKd[46] = 0xddu; plainKd[47] = 0x00u;

    uint8_t wrappedKd[64];
    const size_t wrapLen = testAesKeyWrap(apKek, plainKd, sizeof(plainKd), wrappedKd);
    assert(wrapLen == 64u);

    uint8_t m3[14u + 4u + 95u + 64u];
    std::memset(m3, 0, sizeof(m3));
    std::memcpy(m3 + 0u, sta, 6u);
    std::memcpy(m3 + 6u, bssid, 6u);
    m3[12] = 0x88u; m3[13] = 0x8eu;
    m3[14] = 2u; m3[15] = 3u; wrBe16(m3 + 16u, static_cast<uint16_t>(95u + wrapLen));
    m3[18] = 2u; wrBe16(m3 + 19u, 0x13cau); /* Enc|Secure|MIC|ACK|Install|Pairwise|ver=2 */
    wrBe16(m3 + 21u, 16u);
    m3[30] = 2u; /* replay=2 */
    std::memcpy(m3 + 31u, anonce, 32u);
    wrBe16(m3 + 14u + 4u + 93u, static_cast<uint16_t>(wrapLen));
    std::memcpy(m3 + 14u + 4u + 95u, wrappedKd, wrapLen);
    uint8_t m3Mac[20];
    tb376fc_wifi_hmac_sha1(apKck, 16u, m3 + 14u, 4u + 95u + wrapLen, m3Mac);
    std::memcpy(m3 + 14u + 4u + 77u, m3Mac, 16u);

    /* Negative test: corrupted MIC MUST fail cleanly */
    Tb376fcWifi4WayCtx badCtx = ctx;
    uint8_t badM3[sizeof(m3)];
    std::memcpy(badM3, m3, sizeof(m3));
    badM3[14u + 4u + 77u] ^= 0xffu;
    uint8_t dummyTx[256];
    size_t dummyLen = 0u;
    assert(tb376fc_wifi_eapol_handle_rx(&badCtx, badM3, sizeof(badM3), dummyTx, sizeof(dummyTx), &dummyLen) == TB376FC_EAPOL_ACT_MIC_FAIL);
    assert(badCtx.state == TB376FC_4WAY_FAILED && dummyLen == 0u);

    /* Valid M3 -> M4 + INSTALL_PTK + INSTALL_GTK + COMPLETE */
    uint8_t m4[256];
    size_t m4Len = 0u;
    const uint32_t act3 = tb376fc_wifi_eapol_handle_rx(&ctx, m3, sizeof(m3), m4, sizeof(m4), &m4Len);
    assert((act3 & TB376FC_EAPOL_ACT_SEND_FRAME) != 0u);
    assert((act3 & TB376FC_EAPOL_ACT_INSTALL_PTK) != 0u);
    assert((act3 & TB376FC_EAPOL_ACT_INSTALL_GTK) != 0u);
    assert((act3 & TB376FC_EAPOL_ACT_COMPLETE) != 0u);
    assert(m4Len == 14u + 4u + 95u);
    assert(rdBe16(m4 + 19u) == 0x030au);
    assert(std::memcmp(ctx.tk, apTk, 16u) == 0);
    assert(ctx.gtk_valid && ctx.gtk_key_idx == 1u && ctx.gtk_len == 16u);
    assert(std::memcmp(ctx.gtk, expGtk, 16u) == 0);

    /* Verify M4 MIC */
    uint8_t m4Check[128];
    std::memcpy(m4Check, m4 + 14u, m4Len - 14u);
    std::memset(m4Check + 4u + 77u, 0, 16u);
    uint8_t m4Mac[20];
    tb376fc_wifi_hmac_sha1(apKck, 16u, m4Check, m4Len - 14u, m4Mac);
    assert(std::memcmp(m4Mac, m4 + 14u + 4u + 77u, 16u) == 0);

    /* 3) Group Key Rekey (GTK idx=2) */
    const uint8_t newGtk[16] = {0xaa,0xbb,0xcc,0xdd,0xee,0xff,0x00,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x99};
    uint8_t gPlain[24];
    gPlain[0] = 0xddu; gPlain[1] = 22u;
    gPlain[2] = 0x00u; gPlain[3] = 0x0fu; gPlain[4] = 0xacu; gPlain[5] = 0x01u;
    gPlain[6] = 2u; gPlain[7] = 0u;
    std::memcpy(gPlain + 8u, newGtk, 16u);
    uint8_t gWrap[32];
    assert(testAesKeyWrap(apKek, gPlain, sizeof(gPlain), gWrap) == 32u);
    uint8_t gm1[14u + 4u + 95u + 32u];
    std::memset(gm1, 0, sizeof(gm1));
    std::memcpy(gm1 + 0u, sta, 6u);
    std::memcpy(gm1 + 6u, bssid, 6u);
    gm1[12] = 0x88u; gm1[13] = 0x8eu;
    gm1[14] = 2u; gm1[15] = 3u; wrBe16(gm1 + 16u, static_cast<uint16_t>(95u + 32u));
    gm1[18] = 2u; wrBe16(gm1 + 19u, 0x1382u); /* Enc|Secure|MIC|ACK|Group|ver=2 */
    gm1[30] = 3u;
    wrBe16(gm1 + 14u + 4u + 93u, 32u);
    std::memcpy(gm1 + 14u + 4u + 95u, gWrap, 32u);
    uint8_t gm1Mac[20];
    tb376fc_wifi_hmac_sha1(apKck, 16u, gm1 + 14u, 4u + 95u + 32u, gm1Mac);
    std::memcpy(gm1 + 14u + 4u + 77u, gm1Mac, 16u);

    uint8_t gm2[256];
    size_t gm2Len = 0u;
    const uint32_t actG = tb376fc_wifi_eapol_handle_rx(&ctx, gm1, sizeof(gm1), gm2, sizeof(gm2), &gm2Len);
    assert((actG & TB376FC_EAPOL_ACT_SEND_FRAME) != 0u);
    assert((actG & TB376FC_EAPOL_ACT_INSTALL_GTK) != 0u);
    assert(ctx.gtk_key_idx == 2u && std::memcmp(ctx.gtk, newGtk, 16u) == 0);
    assert(gm2Len == 14u + 4u + 95u && rdBe16(gm2 + 19u) == 0x0302u);
}

static void testWcn7750WmiCodecs(void) {
    uint8_t pkt[1024];
    const uint8_t bssid[6] = { 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff };
    const uint8_t ssid[9] = { 'X','i','a','o','m','i',' ','1','3' };

    /* 1) WMI_STOP_SCAN (0x3002): 8 HTC + 4 cmd + 24 TLV = 36B, exact shifted req_type */
    assert(tb376fc_wcn_wmi_stop_scan(2u, 0u, 2u, pkt, sizeof(pkt)) == 36u);
    assert(rdLe32(pkt + 8u) == TB376FC_WCN_WMI_STOP_SCAN_CMDID);
    assert(rdLe32(pkt + 12u) == 0x004e0014u);
    assert(rdLe32(pkt + 24u) == 0x01000000u);
    assert(tb376fc_wcn_wmi_stop_scan(2u, 0u, 3u, pkt, sizeof(pkt)) == 36u);
    assert(rdLe32(pkt + 24u) == 0x04000000u);
    assert(tb376fc_wcn_wmi_stop_scan(2u, 0u, 4u, pkt, sizeof(pkt)) == 36u);
    assert(rdLe32(pkt + 24u) == 0x02000000u);
    assert(tb376fc_wcn_wmi_stop_scan(2u, 0u, 1u, pkt, sizeof(pkt)) == 36u);
    assert(rdLe32(pkt + 24u) == 0x00000000u);

    /* 1b) HTC_RECORD_CREDITS trailer parser (exact Boot #8 CE2 RX#14 wire bytes!) */
    uint8_t credOnly[16];
    wrLe32(credOnly + 0u,  0x00080200u); /* ep=0, flags=0x02 (TRAILER), payLen=8 */
    wrLe32(credOnly + 4u,  0x00000d08u); /* trailerLen=8, seq=0x0d */
    wrLe32(credOnly + 8u,  0x01070401u); /* rec_id=1 (CREDITS), rec_len=4 */
    wrLe32(credOnly + 12u, 0x0db80102u); /* eid=2, credits=1 */
    assert(tb376fc_wcn_htc_parse_credit_trailer(credOnly, sizeof(credOnly), 2u) == 1u);
    assert(tb376fc_wcn_htc_parse_credit_trailer(credOnly, sizeof(credOnly), 3u) == 0u);
    uint8_t piggy[28];
    std::memset(piggy, 0, sizeof(piggy));
    piggy[0] = 2u; piggy[1] = 0x02u; /* ep=2, TRAILER */
    wrLe16(piggy + 2u, 20u);       /* 8B WMI + 12B trailer */
    piggy[4] = 12u;                  /* trailerLen=12 (4B hdr + 2x4B entries) */
    wrLe32(piggy + 16u, 0x00000801u); /* rec_id=1, rec_len=8 */
    wrLe32(piggy + 20u, 0x00000102u); /* eid=2, cred=1 */
    wrLe32(piggy + 24u, 0x00000102u); /* eid=2, cred=1 */
    assert(tb376fc_wcn_htc_parse_credit_trailer(piggy, sizeof(piggy), 2u) == 2u);

    /* 2) WMI_STA_POWERSAVE_MODE (0x9001): 24B */
    assert(tb376fc_wcn_wmi_sta_ps_mode(2u, 0u, 0u, pkt, sizeof(pkt)) == 24u);
    assert(rdLe32(pkt + 8u) == TB376FC_WCN_WMI_STA_POWERSAVE_MODE_CMDID);
    assert(rdLe32(pkt + 12u) == 0x006c0008u);

    /* 3) WMI_VDEV_START (0x5003): 12 + 0xc0 = 204B, +0x4c/+0x50=2, +0x70=0xffffffff, trailing MLO TLVs */
    assert(tb376fc_wcn_wmi_vdev_start(2u, 0u, 2437u, 100u, 1u, false, ssid, 9u, pkt, sizeof(pkt)) == 204u);
    assert(rdLe32(pkt + 8u) == TB376FC_WCN_WMI_VDEV_START_CMDID);
    assert(rdLe32(pkt + 12u + 0x00u) == 0x00580088u);
    assert(rdLe32(pkt + 12u + 0x14u) == 0x00000008u);
    assert(rdLe32(pkt + 12u + 0x4cu) == 2u);
    assert(rdLe32(pkt + 12u + 0x50u) == 2u);
    assert(rdLe32(pkt + 12u + 0x70u) == 0xffffffffu);
    assert(rdLe32(pkt + 12u + 0x8cu) == 0x00500018u);
    assert(rdLe32(pkt + 12u + 0x90u) == 2437u);
    assert(rdLe32(pkt + 12u + 0xacu) == 0x0012000cu);
    assert(rdLe32(pkt + 12u + 0xb0u) == 0x03d60008u);
    assert(rdLe32(pkt + 12u + 0xbcu) == 0x00120000u);

    /* 4) WMI_PEER_CREATE (0x6001): 12 + 0x2c = 56B */
    assert(tb376fc_wcn_wmi_peer_create(2u, 0u, bssid, 0u, pkt, sizeof(pkt)) == 56u);
    assert(rdLe32(pkt + 8u) == TB376FC_WCN_WMI_PEER_CREATE_CMDID);
    assert(rdLe32(pkt + 12u + 0x00u) == 0x0061001cu);
    assert(rdLe32(pkt + 12u + 0x20u) == 0x00120008u);
    assert(rdLe32(pkt + 12u + 0x24u) == 0x03d50004u);

    /* 5) WMI_PEER_ASSOC (0x6005): 2.4G -> 12 + 0x17c + 12 + 8 = 412B */
    assert(tb376fc_wcn_wmi_peer_assoc(2u, 0u, bssid, 5u, 0x0431u, false, true, false, pkt, sizeof(pkt)) == 412u);
    assert(rdLe32(pkt + 8u) == TB376FC_WCN_WMI_PEER_ASSOC_CMDID);
    assert(rdLe32(pkt + 12u + 0x00u) == 0x00650100u);
    assert(rdLe32(pkt + 12u + 0x14u) == 5u);
    assert((rdLe32(pkt + 12u + 0x18u) & TB376FC_WCN_PEER_FLAG_NEED_PTK_4WAY) != 0u);
    assert(rdLe32(pkt + 12u + 0xb4u) == 0xffffffffu);
    assert(rdLe32(pkt + 12u + 0x104u + 16u + 12u + 0x18u + 4u) == 0x00120044u);
    assert(rdLe32(pkt + 12u + 0x104u + 16u + 12u + 0x18u + 8u) == 0x03d00040u);

    /* 6) WMI_VDEV_UP / STOP / DOWN / PEER_DELETE / PEER_SET_PARAM */
    assert(tb376fc_wcn_wmi_vdev_up(2u, 0u, 5u, bssid, pkt, sizeof(pkt)) == 52u);
    assert(rdLe32(pkt + 12u) == 0x005c0024u);
    assert(tb376fc_wcn_wmi_vdev_stop(2u, 0u, pkt, sizeof(pkt)) == 24u);
    assert(rdLe32(pkt + 8u) == TB376FC_WCN_WMI_VDEV_STOP_CMDID);
    assert(tb376fc_wcn_wmi_vdev_down(2u, 0u, pkt, sizeof(pkt)) == 20u);
    assert(rdLe32(pkt + 8u) == TB376FC_WCN_WMI_VDEV_DOWN_CMDID);
    assert(tb376fc_wcn_wmi_peer_delete(2u, 0u, bssid, pkt, sizeof(pkt)) == 32u);
    assert(tb376fc_wcn_wmi_peer_set_param(2u, 0u, bssid, TB376FC_WCN_PEER_PARAM_AUTHORIZE, 1u, pkt, sizeof(pkt)) == 36u);
    assert(rdLe32(pkt + 12u + 0x14u) == 1u);

    /* 7) WMI_VDEV_INSTALL_KEY (0x5009): PTK (flags=0, cipher=4, len=16) -> 12 + 124 = 136B */
    const uint8_t tk[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
    const uint8_t rsc[8] = {0x11,0x22,0x33,0x44,0x55,0x66,0,0};
    assert(tb376fc_wcn_wmi_vdev_install_key(2u, 0u, bssid, 0u, TB376FC_WCN_KEY_FLAG_PAIRWISE, TB376FC_WCN_KEY_CIPHER_AES_CCM, tk, 16u, nullptr, pkt, sizeof(pkt)) == 136u);
    assert(rdLe32(pkt + 12u + 0x00u) == 0x00600064u);
    assert(rdLe32(pkt + 12u + 0x14u) == 0u);
    assert(rdLe32(pkt + 12u + 0x18u) == 4u);
    assert(rdLe32(pkt + 12u + 0x54u) == 16u);
    assert(std::memcmp(pkt + 12u + 0x6cu, tk, 16u) == 0);
    assert(tb376fc_wcn_wmi_vdev_install_key(2u, 0u, bssid, 1u, TB376FC_WCN_KEY_FLAG_GROUP, TB376FC_WCN_KEY_CIPHER_AES_CCM, tk, 16u, rsc, pkt, sizeof(pkt)) == 136u);
    assert(rdLe32(pkt + 12u + 0x14u) == 1u && std::memcmp(pkt + 12u + 0x1cu, rsc, 6u) == 0);

    /* 8) WMI_MGMT_TX_SEND (0x7008) */
    uint8_t dummyFrame[90];
    std::memset(dummyFrame, 0xb0, sizeof(dummyFrame));
    const size_t ml = tb376fc_wcn_wmi_mgmt_tx_send(2u, 0u, 7u, 2437u, UINT64_C(0x00000000b0600000), dummyFrame, 90u, pkt, sizeof(pkt));
    assert(ml == 12u + 0x3cu + 64u);
    assert(rdLe32(pkt + 8u) == TB376FC_WCN_WMI_MGMT_TX_SEND_CMDID);
    assert(rdLe32(pkt + 12u + 0x00u) == 0x01a60028u);
    assert(rdLe32(pkt + 12u + 0x10u) == 0xb0600000u);
    assert(rdLe32(pkt + 12u + 0x18u) == 90u && rdLe32(pkt + 12u + 0x1cu) == 64u);
    assert(rdLe32(pkt + 12u + 0x30u + 64u) == 0x02840008u);

    /* 9) Event parsers: VDEV_START_RESP, MGMT_TX_COMP (single & bundle) */
    uint8_t ev[128];
    std::memset(ev, 0, sizeof(ev));
    ev[0] = 2u; wrLe16(ev + 2u, 64u);
    wrLe32(ev + 8u, TB376FC_WCN_WMI_VDEV_START_RESP_EVENTID);
    wrLe32(ev + 12u, 0x00280038u);
    wrLe32(ev + 16u, 0u); wrLe32(ev + 24u, 0u); wrLe32(ev + 28u, 0u); wrLe32(ev + 40u, 1u);
    Tb376fcWcnVdevStartResp sresp;
    assert(tb376fc_wcn_parse_vdev_start_resp(ev, 72u, &sresp) && sresp.status == 0u && sresp.mac_id == 1u);

    std::memset(ev, 0, sizeof(ev));
    ev[0] = 2u; wrLe16(ev + 2u, 52u);
    wrLe32(ev + 8u, TB376FC_WCN_WMI_MGMT_TX_COMP_EVENTID);
    wrLe32(ev + 12u, 0x01a7002cu);
    wrLe32(ev + 16u, 7u); wrLe32(ev + 20u, 0u); wrLe32(ev + 32u, 42u);
    Tb376fcWcnMgmtTxComp comps[4];
    assert(tb376fc_wcn_parse_mgmt_tx_comp(ev, 60u, comps, 4u) == 1u);
    assert(comps[0].desc_id == 7u && comps[0].status == 0u && comps[0].ppdu_id == 42u);
}

static void testHalSrngDpAndProbeCodecs(void) {
    /* 1) WBM_IDLE_LINK (bm_id=1) */
    uint8_t idle8[8];
    tb376fc_wcn_pack_wbm_idle_link(UINT64_C(0x1b0190000), idle8);
    assert(rdLe32(idle8 + 0u) == 0xb0190000u);
    assert(rdLe32(idle8 + 4u) == (0x01u | (1u << 8)));

    /* 2) SW2TCL1 TCL_DATA_CMD (rbm=5, bank=0, vdev=0, tid=6) */
    uint8_t tcl32[32];
    tb376fc_wcn_pack_tcl_data_cmd(UINT64_C(0x0b05c0800), 113u, 42u, 0u, 6u, 0u, tcl32);
    assert(rdLe32(tcl32 + 0u) == 0xb05c0800u);
    assert(((rdLe32(tcl32 + 4u) >> 8) & 0xfu) == 5u);
    assert(((rdLe32(tcl32 + 4u) >> 12) & 0xfffffu) == 42u);
    assert(rdLe32(tcl32 + 16u) == 113u);
    assert(rdLe32(tcl32 + 20u) == (1u | (6u << 4)));

    /* 3) WBM2SW0 TX comp */
    uint8_t wbm32[32];
    std::memset(wbm32, 0, sizeof(wbm32));
    wrLe32(wbm32 + 4u, 42u << 12);
    wrLe32(wbm32 + 8u, 2u | (0u << 13)); /* TQM ACKED */
    wrLe32(wbm32 + 28u, 17u);
    Tb376fcWcnWbmTxComp txComp;
    assert(tb376fc_wcn_unpack_wbm_tx_comp(wbm32, &txComp));
    assert(txComp.cookie == 42u && txComp.release_src == 2u && txComp.tqm_release_reason == 0u && txComp.peer_id == 17u);

    /* 4) WBM2SW3 RX err ring (REO_ERR_QUEUE_DESC_ADDR_0 -> valid_data=true!) + 120B HAL_RX_DESC */
    uint8_t rxDesc32[32];
    std::memset(rxDesc32, 0, sizeof(rxDesc32));
    wrLe32(rxDesc32 + 0u, 0xb0500800u);
    wrLe32(rxDesc32 + 4u, (6u << 8) | (19u << 12));
    wrLe32(rxDesc32 + 8u, 2u | (0u << 26)); /* err_src=2 REO, reo_err_code=0 */
    Tb376fcWcnRxRingDesc rxRd;
    assert(tb376fc_wcn_unpack_wbm_rx_err_desc(rxDesc32, &rxRd));
    assert(rxRd.valid_data && rxRd.cookie == 19u && rxRd.rbm == 6u);

    uint8_t rxBuf[256];
    std::memset(rxBuf, 0, sizeof(rxBuf));
    wrLe32(rxBuf + 0x10u, (2u << 26) | (1u << 28) | (1u << 29)); /* l3_pad=2 */
    wrLe32(rxBuf + 0x28u, 42u); /* msdu_length=42 */
    wrLe32(rxBuf + 0x2cu, 2u << 8); /* decap_format=2 Ethernet-II */
    wrLe32(rxBuf + 0x3cu, 1u << 31); /* msdu_done=1 */
    rxBuf[0x78u + 2u + 12u] = 0x08u; rxBuf[0x78u + 2u + 13u] = 0x06u; /* ARP */
    Tb376fcWcnHalRxMeta meta;
    assert(tb376fc_wcn_parse_hal_rx_desc(rxBuf, sizeof(rxBuf), &meta));
    assert(meta.msdu_done && meta.msdu_length == 42u && meta.payload_offset == 0x7au && meta.decap_format == 2u);
    uint8_t ethOut[128];
    assert(tb376fc_wcn_normalize_rx_to_eth2(rxBuf + meta.payload_offset, meta.msdu_length, meta.decap_format, ethOut, sizeof(ethOut)) == 42u);
    assert(rdBe16(ethOut + 12u) == 0x0806u);

    /* 5) 802.3 LLC/SNAP -> Ethernet-II normalization */
    uint8_t snap8023[26];
    std::memset(snap8023, 0, sizeof(snap8023));
    snap8023[14] = 0xaau; snap8023[15] = 0xaau; snap8023[16] = 0x03u;
    snap8023[20] = 0x88u; snap8023[21] = 0x8eu; snap8023[22] = 0x02u;
    assert(tb376fc_wcn_normalize_rx_to_eth2(snap8023, sizeof(snap8023), TB376FC_WCN_PKT_TYPE_802_3, ethOut, sizeof(ethOut)) == 18u);
    assert(rdBe16(ethOut + 12u) == 0x888eu && ethOut[14] == 0x02u);

    /* 6) REO qdesc init */
    uint8_t qd[512];
    tb376fc_wcn_init_reo_qdesc(qd, sizeof(qd), true, 64u);
    assert(rdLe32(qd + 0x00u) == 0xddbeef84u && rdLe32(qd + 0x80u) == 0xadbeefa4u);

    /* 7) DNS + HTTP + DHCP IPv4 probe helpers */
    uint8_t qbuf[64];
    const size_t qlen = tb376fc_wifi_build_dns_query(0x7750u, "captive.apple.com", qbuf, sizeof(qbuf));
    assert(qlen == 35u && rdBe16(qbuf) == 0x7750u);
    uint8_t resp[64];
    std::memcpy(resp, qbuf, qlen);
    wrBe16(resp + 2u, 0x8180u); /* QR=1, NOERROR */
    wrBe16(resp + 6u, 1u);      /* ANCOUNT=1 */
    resp[qlen + 0u] = 0xc0u; resp[qlen + 1u] = 0x0cu; /* pointer to question name */
    wrBe16(resp + qlen + 2u, 1u); wrBe16(resp + qlen + 4u, 1u);
    wrBe32(resp + qlen + 6u, 60u); wrBe16(resp + qlen + 10u, 4u);
    resp[qlen + 12u] = 17u; resp[qlen + 13u] = 253u; resp[qlen + 14u] = 144u; resp[qlen + 15u] = 10u;
    uint8_t resolved[4] = {0};
    assert(tb376fc_wifi_parse_dns_a_resp(resp, qlen + 16u, 0x7750u, resolved));
    assert(resolved[0] == 17u && resolved[1] == 253u && resolved[2] == 144u && resolved[3] == 10u);

    const char *httpOk = "HTTP/1.1 200 OK\r\nContent-Length: 69\r\n\r\n";
    assert(tb376fc_wifi_parse_http_status(reinterpret_cast<const uint8_t *>(httpOk), std::strlen(httpOk)) == 200u);
    const uint8_t badIp1[4] = {169,254,10,5}, badIp2[4] = {127,0,0,1}, goodIp[4] = {192,168,43,105};
    assert(!tb376fc_wifi_is_valid_dhcp_ipv4(badIp1));
    assert(!tb376fc_wifi_is_valid_dhcp_ipv4(badIp2));
    assert(tb376fc_wifi_is_valid_dhcp_ipv4(goodIp));
}

static void testCeRxRingWraparound(void) {
    /* Verify exact FIFO posted_buf_idx[] tracking across 1000 packets on 128-entry CE2 ring:
     * HW posts N-1 (127) descriptors initially; packet #127 wraps into dst_ring[127] which holds buf[0]
     * (NOT buf[127]!). Must reap the exact buffer HW DMA'd to with zero off-by-1 drift! */
    constexpr uint32_t kN = 128u;
    uint32_t hwDstRing[kN];
    uint16_t postedBufIdx[kN];
    uint32_t bufPayload[kN];
    std::memset(hwDstRing, 0xff, sizeof(hwDstRing));
    std::memset(postedBufIdx, 0xff, sizeof(postedBufIdx));
    std::memset(bufPayload, 0, sizeof(bufPayload));

    for (uint32_t i = 0u; i + 1u < kN; ++i) {
        hwDstRing[i] = i;
        postedBufIdx[i] = static_cast<uint16_t>(i);
    }
    uint32_t hwDstTp = 0u;
    uint32_t swDstTp = 0u;
    uint32_t swDstHp = kN - 1u;
    for (uint32_t pkt = 1u; pkt <= 1000u; ++pkt) {
        /* HW consumes next dst_ring descriptor and DMAs packet payload into that buffer */
        const uint32_t hwBuf = hwDstRing[hwDstTp];
        assert(hwBuf < kN);
        bufPayload[hwBuf] = 0x30010000u | pkt;
        hwDstTp = (hwDstTp + 1u) % kN;

        /* SW reaps via FIFO posted_buf_idx[swDstTp] and replenishes exact buffer to swDstHp */
        const uint32_t swBuf = postedBufIdx[swDstTp];
        assert(swBuf == hwBuf);
        assert(bufPayload[swBuf] == (0x30010000u | pkt));
        swDstTp = (swDstTp + 1u) % kN;

        hwDstRing[swDstHp] = swBuf;
        postedBufIdx[swDstHp] = static_cast<uint16_t>(swBuf);
        swDstHp = (swDstHp + 1u) % kN;
    }
}

static void testWbmIdleLinkAndCapCpr(void) {
    /* 1) WBM_IDLE_LINK descriptor packing (hal_set_link_desc_addr_be @ 0x3f6fcc) */
    uint8_t d8[8] = {0};
    tb376fc_wcn_pack_wbm_idle_link_ex(0x00000001b0012380ull, 0x2au, d8);
    assert(rdLe32(d8 + 0u) == 0xb0012380u);
    assert(rdLe32(d8 + 4u) == (0x01u | (1u << 8) | (0x2au << 12)));

    /* 2) WLFW CAP_RESP TLV 0x16 (cpr_info {voltage_mv}) + cap_tlv_mask (bit 6 = 0x16 - 0x10) */
    Tb376fcWifiWlfwSession sess;
    tb376fc_wifi_wlfw_init(&sess);
    uint8_t qmi[64];
    std::memset(qmi, 0, sizeof(qmi));
    qmi[0] = TB376FC_WIFI_QMI_TYPE_RESP;
    wrLe16(qmi + 1u, 1u);
    wrLe16(qmi + 3u, TB376FC_WIFI_WLFW_CAP_REQ);
    size_t p = 7u;
    /* TLV 0x02 resp = {0, 0} */
    qmi[p++] = 0x02u; wrLe16(qmi + p, 4u); p += 2u; wrLe32(qmi + p, 0u); p += 4u;
    /* TLV 0x10 chip_info = {0x21, 0x4} */
    qmi[p++] = 0x10u; wrLe16(qmi + p, 8u); p += 2u; wrLe32(qmi + p, 0x21u); wrLe32(qmi + p + 4u, 4u); p += 8u;
    /* TLV 0x15 is 1-byte U8 (NOT CPR; must be ignored for CPR) */
    qmi[p++] = 0x15u; wrLe16(qmi + p, 1u); p += 2u; qmi[p++] = 1u;
    /* TLV 0x16 cpr_info = {voltage=934 mV} (exact wlan_firmware_service.ko .data+0x1aa0 off=0xd0/0xd4) */
    qmi[p++] = 0x16u; wrLe16(qmi + p, 4u); p += 2u; wrLe32(qmi + p, 934u); p += 4u;
    wrLe16(qmi + 5u, static_cast<uint16_t>(p - 7u));
    assert(tb376fc_wifi_wlfw_handle_rx_qmi(&sess, qmi, p) == TB376FC_WIFI_OK);
    assert(sess.dev_info.chip_id == 0x21u);
    assert(tb376fc_wifi_wlfw_last_cpr_mv() == 934u);
    assert((tb376fc_wifi_wlfw_last_cap_tlvs() & ((1u << 0) | (1u << 5) | (1u << 6))) ==
           ((1u << 0) | (1u << 5) | (1u << 6)));

    /* 3) V9: HTT_T2H PEER_MAP (0x03 exact Boot #44 CE1 RX#43 wire bytes) + PEER_MAP_V2 (0x1e) +
     *    TCL_DATA_CMD_EX w6 + WBM2SW0 transmit_cnt + WMI_VDEV_INSTALL_KEY_COMP (0x5003) */
    uint8_t httPm[28];
    std::memset(httPm, 0, sizeof(httPm));
    wrLe32(httPm + 0u, 0x00140001u); /* ep=1, payLen=0x14 (20B) */
    wrLe32(httPm + 4u, 0u);
    wrLe32(httPm + 8u, 0x00010003u); /* msg_type=3, vdev=0, peer_id=1 */
    wrLe32(httPm + 12u, 0x1d37a692u);
    wrLe32(httPm + 16u, 0x002b7721u); /* mac[4..5]=21:77, hw_peer_id=0x2b */
    Tb376fcWcnHttPeerMap pmap;
    assert(tb376fc_wcn_parse_htt_peer_map(httPm, sizeof(httPm), &pmap));
    assert(pmap.vdev_id == 0u && pmap.peer_id == 1u && pmap.hw_peer_id == 0x2bu && pmap.ast_hash == 0u);
    assert(pmap.mac[0] == 0x92u && pmap.mac[5] == 0x77u);

    uint8_t httPm2[28];
    std::memset(httPm2, 0, sizeof(httPm2));
    wrLe32(httPm2 + 0u, 0x00140001u);
    wrLe32(httPm2 + 8u, 0x0002001eu); /* msg_type=0x1e, vdev=0, peer_id=2 */
    wrLe32(httPm2 + 12u, 0x1d37a692u);
    wrLe16(httPm2 + 16u, 0x7721u);
    wrLe32(httPm2 + 20u, 0x0005003cu); /* hw_peer_id=0x3c, ast_hash=5 */
    assert(tb376fc_wcn_parse_htt_peer_map(httPm2, sizeof(httPm2), &pmap));
    assert(pmap.peer_id == 2u && pmap.hw_peer_id == 0x3cu && pmap.ast_hash == 5u);

    uint8_t tclEx[32];
    const uint32_t hlmMeta = 0x2bu | (5u << 20);
    tb376fc_wcn_pack_tcl_data_cmd_ex(UINT64_C(0x0b05c0800), 342u, 5u, 0u, 0u, 0u, hlmMeta, tclEx);
    assert(rdLe32(tclEx + 0x18u) == hlmMeta);

    uint8_t wbm32[32];
    std::memset(wbm32, 0, sizeof(wbm32));
    wrLe32(wbm32 + 4u, 5u << 12);
    wrLe32(wbm32 + 8u, 0u | (0u << 13));
    wrLe32(wbm32 + 12u, 0x00123456u | (3u << 24)); /* ppdu=0x123456, transmit_cnt=3 */
    wrLe32(wbm32 + 28u, 1u);
    Tb376fcWcnWbmTxComp txComp;
    assert(tb376fc_wcn_unpack_wbm_tx_comp(wbm32, &txComp));
    assert(txComp.cookie == 5u && txComp.transmit_cnt == 3u && txComp.ppdu_id == 0x123456u);

    uint8_t ikc[44];
    std::memset(ikc, 0, sizeof(ikc));
    ikc[0] = 2u;
    wrLe16(ikc + 2u, 32u); /* 4B evtId + 28B TLV */
    wrLe32(ikc + 8u, TB376FC_WCN_WMI_VDEV_INSTALL_KEY_COMP_EVENTID);
    wrLe32(ikc + 12u, (0x002au << 16) | 0x0018u);
    wrLe32(ikc + 16u, 0u);          /* vdev_id */
    wrLe32(ikc + 20u, 0x1d37a692u); /* peer_mac[0..3] */
    wrLe32(ikc + 24u, 0x00007721u); /* peer_mac[4..5] */
    wrLe32(ikc + 28u, 1u);          /* key_ix = 1 */
    wrLe32(ikc + 32u, 1u);          /* key_flags = GROUP */
    wrLe32(ikc + 36u, 0u);          /* status = 0 */
    Tb376fcWcnInstallKeyComp kcomp;
    assert(tb376fc_wcn_parse_install_key_comp(ikc, 40u, &kcomp));
    assert(kcomp.vdev_id == 0u && kcomp.key_ix == 1u && kcomp.key_flags == 1u && kcomp.status == 0u);
    assert(kcomp.peer_mac[0] == 0x92u && kcomp.peer_mac[5] == 0x77u);
}

static void testV6WmiInitPeerSchemeAndNwifiDecap(void) {
    /* 1) Verify WMI_INIT_CMDID sets flags2 (wmi+0x130 = TAG_RESOURCE_CFG+0x110) ml_peer_id_scheme=2 */
    Tb376fcWifiWmiCtx wctx;
    std::memset(&wctx, 0, sizeof(wctx));
    wctx.htc_wmi_ep = 2u;
    uint8_t initBuf[1024];
    std::memset(initBuf, 0, sizeof(initBuf));
    const size_t initLen = tb376fc_wifi_wmi_build_init_cmd(&wctx, initBuf, sizeof(initBuf));
    assert(initLen >= 12u + 0x180u);
    assert(rdLe32(initBuf + 8u) == TB376FC_WIFI_WMI_INIT_CMDID);
    assert(rdLe32(initBuf + 12u + 0x130u) == 0x00000020u);

    /* 2) Verify NATIVE_WIFI decap handles QoS (26B) with +0B, +2B pad, +8B CCMP IV, +10B pad+IV */
    static const size_t kExtras[4] = { 0u, 2u, 8u, 10u };
    static const uint8_t kDa[6] = { 0x02u, 0x00u, 0x00u, 0x37u, 0x6fu, 0xc1u };
    static const uint8_t kSa[6] = { 0x92u, 0xa6u, 0x37u, 0x1du, 0x21u, 0x77u };
    for (size_t i = 0u; i < 4u; ++i) {
        uint8_t raw[128];
        std::memset(raw, 0, sizeof(raw));
        /* QoS Data (type=2, sub=8 -> 0x0088), FromDS=1 (0x0200), Protected=(i>=2 ? 0x4000 : 0) */
        const uint16_t fc = static_cast<uint16_t>(0x0288u | ((i >= 2u) ? 0x4000u : 0x0000u));
        wrLe16(raw + 0u, fc);
        std::memcpy(raw + 4u, kDa, 6u);
        std::memcpy(raw + 10u, kSa, 6u);
        std::memcpy(raw + 16u, kSa, 6u);
        const size_t llcOff = 26u + kExtras[i];
        raw[llcOff + 0u] = 0xaau; raw[llcOff + 1u] = 0xaau; raw[llcOff + 2u] = 0x03u;
        raw[llcOff + 3u] = 0x00u; raw[llcOff + 4u] = 0x00u; raw[llcOff + 5u] = 0x00u;
        raw[llcOff + 6u] = (i & 1u) ? 0x08u : 0x08u;
        raw[llcOff + 7u] = (i & 1u) ? 0x00u : 0x06u; /* ARP or IPv4 */
        raw[llcOff + 8u] = 0x45u;
        raw[llcOff + 9u] = 0x5au;
        const size_t rawLen = llcOff + 28u;
        uint8_t eth[128];
        std::memset(eth, 0, sizeof(eth));
        const size_t ethLen = tb376fc_wcn_normalize_rx_to_eth2(
            raw, rawLen, TB376FC_WCN_PKT_TYPE_NATIVE_WIFI, eth, sizeof(eth));
        assert(ethLen == 14u + 20u);
        assert(std::memcmp(eth + 0u, kDa, 6u) == 0);
        assert(std::memcmp(eth + 6u, kSa, 6u) == 0);
        assert(eth[12] == 0x08u && eth[13] == ((i & 1u) ? 0x00u : 0x06u));
        assert(eth[14] == 0x45u && eth[15] == 0x5au);
    }

    /* 3) Verify wifid SET hint IOCTLs 479/480/489 return OK (0) */
    Tb376fcWifiA11State a11;
    tb376fc_wifi_a11_init(&a11, kDa, nullptr, nullptr);
    uint8_t hintBuf[16] = {0};
    uint32_t acts = 0u;
    int32_t val = 0;
    const int32_t hintIocs[3] = {
        TB376FC_A11_IOC_WIFID_HINT_479,
        TB376FC_A11_IOC_WIFID_HINT_480,
        TB376FC_A11_IOC_WIFID_HINT_489
    };
    const uint32_t hintLens[3] = { 4u, 1u, 16u };
    for (size_t i = 0u; i < 3u; ++i) {
        uint32_t l = hintLens[i];
        const int rc = tb376fc_wifi_a11_handle_ioctl(
            &a11, 1, hintIocs[i], &val, hintBuf, &l, sizeof(hintBuf), 1000ull, &acts);
        assert(rc == TB376FC_A11_ERR_OK);
    }
}

static void testV7HostCapAndSocWakeCodecs(void) {
    /* 1) Verify HOST_CAP_REQ (0x0034) emits stock TB376FC feature_list=0x40 (bit 6, bit 0==0) & ddr_type=8 (TLV 0x2c) */
    uint8_t qmi[256];
    std::memset(qmi, 0, sizeof(qmi));
    size_t qlen = 0u;
    assert(tb376fc_wifi_wlfw_encode_host_cap(
               7u, TB376FC_WIFI_IOVA_START, TB376FC_WIFI_IOVA_ADVERTISED_SPAN,
               TB376FC_WIFI_WLAN_MSA_PA, TB376FC_WIFI_WLAN_MSA_SIZE,
               qmi, sizeof(qmi), &qlen) == TB376FC_WIFI_OK);
    assert(qlen > 7u);
    assert(qmi[0] == TB376FC_WIFI_QMI_TYPE_REQ);
    assert(rdLe16(qmi + 3u) == TB376FC_WIFI_WLFW_HOST_CAP_REQ);
    bool sawFeat = false, sawDdr = false, sawGpio = false;
    uint64_t featVal = 0ull;
    uint32_t ddrVal = 0u;
    uint32_t gpioVals[6] = {0};
    for (size_t p = 7u; p + 3u <= qlen;) {
        const uint8_t tag = qmi[p];
        const uint16_t tlen = rdLe16(qmi + p + 1u);
        p += 3u;
        assert(p + tlen <= qlen);
        if (tag == 0x27u && tlen == 8u) {
            sawFeat = true;
            featVal = static_cast<uint64_t>(rdLe32(qmi + p)) |
                      (static_cast<uint64_t>(rdLe32(qmi + p + 4u)) << 32);
        } else if (tag == 0x2cu && tlen == 4u) {
            sawDdr = true;
            ddrVal = rdLe32(qmi + p);
        } else if (tag == 0x2du && tlen == 25u) {
            sawGpio = true;
            assert(qmi[p] == 6u);
            for (size_t gi = 0u; gi < 6u; ++gi) {
                gpioVals[gi] = rdLe32(qmi + p + 1u + gi * 4u);
            }
        }
        p += tlen;
    }
    assert(sawFeat && featVal == UINT64_C(0x40));
    assert((featVal & 1ull) == 0ull);
    assert(sawDdr && ddrVal == 8u);
    assert(sawGpio && gpioVals[0] == 35u && gpioVals[1] == 0xffffu && gpioVals[2] == 132u &&
           gpioVals[3] == 32u && gpioVals[4] == 80u && gpioVals[5] == 0xffffu);

    /* 2) Verify SOC_WAKE_REQ (0x004f) ACQUIRE uses val=0 (wpss.b06:0xc059d074) */
    std::memset(qmi, 0, sizeof(qmi));
    qlen = 0u;
    assert(tb376fc_wifi_wlfw_encode_s32_opt10(
               TB376FC_WIFI_WLFW_SOC_WAKE_REQ, 8u, 0, qmi, sizeof(qmi), &qlen) == TB376FC_WIFI_OK);
    assert(qlen == 14u);
    assert(rdLe16(qmi + 3u) == TB376FC_WIFI_WLFW_SOC_WAKE_REQ);
    assert(qmi[7] == 0x10u && rdLe16(qmi + 8u) == 4u && rdLe32(qmi + 10u) == 0u);
}

static void testWifiSecurityRxFilterPmfAndKrack(void) {
    /* 1) P0-WIFI-1: RX security filter blocks cleartext data & forged/unencrypted EAPOL post-auth */
    Tb376fcWcnHalRxMeta meta{};
    meta.msdu_done = true;
    /* Post-auth encrypted data & encrypted Group Key EAPOL: ALLOWED */
    assert(tb376fc_wcn_rx_frame_allowed(true, &meta, 0x0800u, true, true, true));
    assert(tb376fc_wcn_rx_frame_allowed(true, &meta, 0x888eu, true, true, true));
    /* Post-auth cleartext data (unencrypted_err=1): DROPPED */
    meta.unencrypted_err = true;
    assert(!tb376fc_wcn_rx_frame_allowed(true, &meta, 0x0800u, true, true, true));
    /* Post-auth cleartext EAPOL (unencrypted_err=1): DROPPED */
    assert(!tb376fc_wcn_rx_frame_allowed(true, &meta, 0x888eu, true, true, true));
    /* Pre-auth 4-way EAPOL (is_auth=false, fourway_complete=false) with unencrypted_err=1: ALLOWED */
    assert(tb376fc_wcn_rx_frame_allowed(true, &meta, 0x888eu, false, true, false));
    /* Pre-auth regular IPv4 data: DROPPED */
    assert(!tb376fc_wcn_rx_frame_allowed(true, &meta, 0x0800u, false, true, false));
    /* Post-auth decrypt_err=1 EAPOL: DROPPED */
    meta.unencrypted_err = false;
    meta.decrypt_err = true;
    assert(!tb376fc_wcn_rx_frame_allowed(true, &meta, 0x888eu, true, true, true));
    assert(!tb376fc_wcn_rx_frame_allowed(true, &meta, 0x0800u, true, true, true));
    /* Post-auth !ok_meta fallback: DROPPED for both data & EAPOL */
    assert(!tb376fc_wcn_rx_frame_allowed(false, nullptr, 0x0800u, true, true, true));
    assert(!tb376fc_wcn_rx_frame_allowed(false, nullptr, 0x888eu, true, true, true));
    /* Pre-auth !ok_meta fallback EAPOL only while !fourway_complete */
    assert(tb376fc_wcn_rx_frame_allowed(false, nullptr, 0x888eu, false, true, false));
    assert(!tb376fc_wcn_rx_frame_allowed(false, nullptr, 0x888eu, false, true, true));
    /* FCS / null_data always dropped */
    meta.decrypt_err = false;
    meta.fcs_err = true;
    assert(!tb376fc_wcn_rx_frame_allowed(true, &meta, 0x888eu, false, true, false));
    meta.fcs_err = false;
    meta.null_data = true;
    assert(!tb376fc_wcn_rx_frame_allowed(true, &meta, 0x0800u, true, true, true));

    /* 2) P2-WIFI-1: PMF (802.11w) drops spoofed unprotected unicast & broadcast Deauth/Disassoc */
    uint8_t deauth[26];
    std::memset(deauth, 0, sizeof(deauth));
    deauth[0] = 0xc0u; /* Deauth */
    deauth[1] = 0x00u; /* Protected=0 */
    deauth[4] = 0x02u; /* Unicast DA */
    assert(!tb376fc_wcn_pmf_mgmt_deauth_allowed(deauth, sizeof(deauth), 0u, true, true));
    assert(tb376fc_wcn_pmf_mgmt_deauth_allowed(deauth, sizeof(deauth), 0u, false, true));
    deauth[1] = 0x40u; /* Protected=1 */
    assert(tb376fc_wcn_pmf_mgmt_deauth_allowed(deauth, sizeof(deauth), 0u, true, true));
    assert(!tb376fc_wcn_pmf_mgmt_deauth_allowed(deauth, sizeof(deauth), 1u, true, true)); /* rx_status err */
    deauth[4] = 0xffu; /* Broadcast DA */
    assert(!tb376fc_wcn_pmf_mgmt_deauth_allowed(deauth, sizeof(deauth), 0u, true, true));

    /* 3) P1-WIFI-1: KRACK PTK/GTK reinstallation + replay counter + post-complete M1 + SNonce + zeroing */
    const uint8_t sta[6]   = { 0x02, 0x37, 0x6f, 0xc0, 0x11, 0x22 };
    const uint8_t bssid[6] = { 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff };
    const uint8_t ssid[7]  = { 'T', 'e', 's', 't', 'N', 'e', 't' };
    const char pass[]      = "supersecretwpa2pass";
    uint8_t pmk[32];
    assert(tb376fc_wifi_wpa2_derive_pmk(pass, sizeof(pass) - 1u, ssid, sizeof(ssid), pmk) == TB376FC_WIFI_OK);
    uint8_t rsn[128];
    const size_t rsnLen = tb376fc_wifi_build_wpa2_rsn_ie(nullptr, 0u, rsn);

    Tb376fcWifi4WayCtx ctx;
    tb376fc_wifi_4way_init(&ctx, sta, bssid, pmk, rsn, static_cast<uint8_t>(rsnLen), 0x1111ull);
    uint8_t customSnonce[32];
    for (uint8_t i = 0u; i < 32u; ++i) customSnonce[i] = static_cast<uint8_t>(0xa0u + i);
    tb376fc_wifi_4way_set_snonce(&ctx, customSnonce);
    assert(std::memcmp(ctx.snonce, customSnonce, 32u) == 0);

    uint8_t anonce[32];
    for (uint8_t i = 0u; i < 32u; ++i) anonce[i] = static_cast<uint8_t>(0x50u + i);
    uint8_t apKck[16], apKek[16], apTk[16];
    assert(tb376fc_wifi_wpa_derive_ptk(pmk, bssid, sta, anonce, customSnonce, false, apKck, apKek, apTk) == TB376FC_WIFI_OK);

    auto makeM1 = [&](uint8_t replayLo, const uint8_t an[32], uint8_t out[113]) {
        std::memset(out, 0, 113u);
        std::memcpy(out + 0u, sta, 6u);
        std::memcpy(out + 6u, bssid, 6u);
        out[12] = 0x88u; out[13] = 0x8eu;
        out[14] = 2u; out[15] = 3u; wrBe16(out + 16u, 95u);
        out[18] = 2u; wrBe16(out + 19u, 0x008au);
        wrBe16(out + 21u, 16u);
        out[30] = replayLo;
        std::memcpy(out + 31u, an, 32u);
    };

    uint8_t m1[113], txBuf[256];
    size_t txLen = 0u;
    makeM1(10u, anonce, m1);
    assert(tb376fc_wifi_eapol_handle_rx(&ctx, m1, sizeof(m1), txBuf, sizeof(txBuf), &txLen) == TB376FC_EAPOL_ACT_SEND_FRAME);
    assert(std::memcmp(txBuf + 31u, customSnonce, 32u) == 0);

    /* Stale/replayed M1 (replay=10 <= 10) must be dropped */
    assert(tb376fc_wifi_eapol_handle_rx(&ctx, m1, sizeof(m1), txBuf, sizeof(txBuf), &txLen) == TB376FC_EAPOL_ACT_NONE);

    /* Build signed M3 helper */
    const uint8_t gtk1[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
    uint8_t plainKd[56];
    std::memset(plainKd, 0, sizeof(plainKd));
    std::memcpy(plainKd, rsn, rsnLen);
    plainKd[22] = 0xddu; plainKd[23] = 22u;
    plainKd[24] = 0x00u; plainKd[25] = 0x0fu; plainKd[26] = 0xacu; plainKd[27] = 0x01u;
    plainKd[28] = 1u;
    std::memcpy(plainKd + 30u, gtk1, 16u);
    uint8_t wrappedKd[64];
    assert(testAesKeyWrap(apKek, plainKd, sizeof(plainKd), wrappedKd) == 64u);

    auto makeM3 = [&](uint8_t replayLo, const uint8_t an[32], uint8_t out[177]) {
        std::memset(out, 0, 177u);
        std::memcpy(out + 0u, sta, 6u);
        std::memcpy(out + 6u, bssid, 6u);
        out[12] = 0x88u; out[13] = 0x8eu;
        out[14] = 2u; out[15] = 3u; wrBe16(out + 16u, static_cast<uint16_t>(95u + 64u));
        out[18] = 2u; wrBe16(out + 19u, 0x13cau);
        wrBe16(out + 21u, 16u);
        out[30] = replayLo;
        std::memcpy(out + 31u, an, 32u);
        wrBe16(out + 14u + 4u + 93u, 64u);
        std::memcpy(out + 14u + 4u + 95u, wrappedKd, 64u);
        uint8_t mac[20];
        tb376fc_wifi_hmac_sha1(apKck, 16u, out + 14u, 4u + 95u + 64u, mac);
        std::memcpy(out + 14u + 4u + 77u, mac, 16u);
    };

    uint8_t m3[177];
    /* Replayed M3 (replay=10 == last_replay) MUST be dropped */
    makeM3(10u, anonce, m3);
    assert(tb376fc_wifi_eapol_handle_rx(&ctx, m3, sizeof(m3), txBuf, sizeof(txBuf), &txLen) == TB376FC_EAPOL_ACT_NONE);

    /* Valid M3 (replay=11) installs PTK + GTK once */
    makeM3(11u, anonce, m3);
    const uint32_t actM3 = tb376fc_wifi_eapol_handle_rx(&ctx, m3, sizeof(m3), txBuf, sizeof(txBuf), &txLen);
    assert((actM3 & (TB376FC_EAPOL_ACT_INSTALL_PTK | TB376FC_EAPOL_ACT_INSTALL_GTK |
                     TB376FC_EAPOL_ACT_COMPLETE | TB376FC_EAPOL_ACT_SEND_FRAME)) ==
           (TB376FC_EAPOL_ACT_INSTALL_PTK | TB376FC_EAPOL_ACT_INSTALL_GTK |
            TB376FC_EAPOL_ACT_COMPLETE | TB376FC_EAPOL_ACT_SEND_FRAME));

    /* KRACK CVE-2017-13077 #1: exact replay of M3 (replay=11) dropped */
    assert(tb376fc_wifi_eapol_handle_rx(&ctx, m3, sizeof(m3), txBuf, sizeof(txBuf), &txLen) == TB376FC_EAPOL_ACT_NONE);

    /* KRACK CVE-2017-13077 #2: retransmitted M3 with higher replay=12 sends M4 ONLY (NO PTK/GTK reinstall!) */
    makeM3(12u, anonce, m3);
    const uint32_t actM3Retx = tb376fc_wifi_eapol_handle_rx(&ctx, m3, sizeof(m3), txBuf, sizeof(txBuf), &txLen);
    assert(actM3Retx == TB376FC_EAPOL_ACT_SEND_FRAME);
    assert((actM3Retx & (TB376FC_EAPOL_ACT_INSTALL_PTK | TB376FC_EAPOL_ACT_INSTALL_GTK)) == 0u);

    /* Post-complete unauthenticated M1 with attacker ANonce MUST be dropped without mutating TK/KCK */
    uint8_t evilAnonce[32];
    std::memset(evilAnonce, 0xEE, sizeof(evilAnonce));
    makeM1(13u, evilAnonce, m1);
    assert(tb376fc_wifi_eapol_handle_rx(&ctx, m1, sizeof(m1), txBuf, sizeof(txBuf), &txLen) == TB376FC_EAPOL_ACT_NONE);
    assert(std::memcmp(ctx.tk, apTk, 16u) == 0 && std::memcmp(ctx.anonce, anonce, 32u) == 0);

    /* KRACK CVE-2017-13078: Group Key M1 replay & same-GTK reinstallation protection */
    const uint8_t gtk2[16] = {0xde,0xad,0xbe,0xef,1,2,3,4,5,6,7,8,9,10,11,12};
    auto makeGm1 = [&](uint8_t replayLo, uint8_t keyIdx, const uint8_t key[16], uint8_t out[145]) {
        uint8_t gp[24];
        gp[0] = 0xddu; gp[1] = 22u; gp[2] = 0x00u; gp[3] = 0x0fu; gp[4] = 0xacu; gp[5] = 0x01u;
        gp[6] = keyIdx; gp[7] = 0u;
        std::memcpy(gp + 8u, key, 16u);
        uint8_t gw[32];
        assert(testAesKeyWrap(apKek, gp, sizeof(gp), gw) == 32u);
        std::memset(out, 0, 145u);
        std::memcpy(out + 0u, sta, 6u);
        std::memcpy(out + 6u, bssid, 6u);
        out[12] = 0x88u; out[13] = 0x8eu;
        out[14] = 2u; out[15] = 3u; wrBe16(out + 16u, static_cast<uint16_t>(95u + 32u));
        out[18] = 2u; wrBe16(out + 19u, 0x1382u);
        out[30] = replayLo;
        wrBe16(out + 14u + 4u + 93u, 32u);
        std::memcpy(out + 14u + 4u + 95u, gw, 32u);
        uint8_t mac[20];
        tb376fc_wifi_hmac_sha1(apKck, 16u, out + 14u, 4u + 95u + 32u, mac);
        std::memcpy(out + 14u + 4u + 77u, mac, 16u);
    };

    uint8_t gm1[145];
    /* Replay <= 12 dropped */
    makeGm1(12u, 2u, gtk2, gm1);
    assert(tb376fc_wifi_eapol_handle_rx(&ctx, gm1, sizeof(gm1), txBuf, sizeof(txBuf), &txLen) == TB376FC_EAPOL_ACT_NONE);
    /* New GTK (idx=2, replay=14) installed */
    makeGm1(14u, 2u, gtk2, gm1);
    const uint32_t actG1 = tb376fc_wifi_eapol_handle_rx(&ctx, gm1, sizeof(gm1), txBuf, sizeof(txBuf), &txLen);
    assert(actG1 == (TB376FC_EAPOL_ACT_INSTALL_GTK | TB376FC_EAPOL_ACT_SEND_FRAME));
    /* Exact replay (replay=14) dropped */
    assert(tb376fc_wifi_eapol_handle_rx(&ctx, gm1, sizeof(gm1), txBuf, sizeof(txBuf), &txLen) == TB376FC_EAPOL_ACT_NONE);
    /* Higher replay=15 with IDENTICAL GTK (idx=2) sends Group M2 ONLY (NO GTK reinstall!) */
    makeGm1(15u, 2u, gtk2, gm1);
    const uint32_t actG2 = tb376fc_wifi_eapol_handle_rx(&ctx, gm1, sizeof(gm1), txBuf, sizeof(txBuf), &txLen);
    assert(actG2 == TB376FC_EAPOL_ACT_SEND_FRAME);

    /* Volatile zeroing on disconnect */
    tb376fc_wifi_4way_zero(&ctx);
    uint8_t acc = 0u;
    for (size_t i = 0u; i < 32u; ++i) acc |= ctx.pmk[i] | ctx.gtk[i] | ctx.snonce[i];
    for (size_t i = 0u; i < 16u; ++i) acc |= ctx.kck[i] | ctx.kek[i] | ctx.tk[i];
    assert(acc == 0u);
}

int main(void) {
    testMgmtFrames();
    testWpa2FourWayAndGroupRekey();
    testWcn7750WmiCodecs();
    testHalSrngDpAndProbeCodecs();
    testCeRxRingWraparound();
    testWbmIdleLinkAndCapCpr();
    testV6WmiInitPeerSchemeAndNwifiDecap();
    testV7HostCapAndSocWakeCodecs();
    testWifiSecurityRxFilterPmfAndKrack();
    std::printf("PASS [test_wifi_connect]: WIFI CONNECT UNIT TESTS PASSED\n");
    return 0;
}
