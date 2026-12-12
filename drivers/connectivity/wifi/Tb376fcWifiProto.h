/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * IEEE 802.11 Management (Auth/Assoc/Deauth) & WPA2-PSK 4-Way Handshake Engine
 *
 * Pure freestanding C11/C++17 header, 0 FP/SIMD, 0 libc/WC builtins, host ASan+UBSan testable.
 */
#ifndef TB376FC_WIFI_PROTO_H
#define TB376FC_WIFI_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* EAPOL-Key 4-way handshake + group rekey state */
typedef enum Tb376fcWifi4WayState {
    TB376FC_4WAY_IDLE       = 0,
    TB376FC_4WAY_WAIT_M1    = 1,
    TB376FC_4WAY_WAIT_M3    = 2,
    TB376FC_4WAY_M4_SENT    = 3,
    TB376FC_4WAY_COMPLETE   = 4,
    TB376FC_4WAY_FAILED     = 255
} Tb376fcWifi4WayState;

/* Action flags returned by tb376fc_wifi_eapol_handle_rx() */
#define TB376FC_EAPOL_ACT_NONE          0u
#define TB376FC_EAPOL_ACT_SEND_FRAME    (1u << 0) /* Transmit out_tx_eth[0..out_tx_len) */
#define TB376FC_EAPOL_ACT_INSTALL_PTK   (1u << 1) /* Install pairwise CCMP-128 tk[16] @ key_idx=0 */
#define TB376FC_EAPOL_ACT_INSTALL_GTK   (1u << 2) /* Install group CCMP-128 gtk[16] @ gtk_key_idx */
#define TB376FC_EAPOL_ACT_COMPLETE      (1u << 3) /* 4-way handshake complete -> authorize peer */
#define TB376FC_EAPOL_ACT_MIC_FAIL      (1u << 4) /* Wrong passphrase / MIC failure */

typedef struct Tb376fcWifi4WayCtx {
    Tb376fcWifi4WayState state;
    uint8_t  sta_mac[6];
    uint8_t  bssid[6];
    uint8_t  pmk[32];
    uint8_t  rsn_ie[128];
    uint8_t  rsn_ie_len;
    uint8_t  snonce[32];
    uint8_t  anonce[32];
    uint8_t  kck[16];
    uint8_t  kek[16];
    uint8_t  tk[16];
    uint8_t  gtk[32];
    uint8_t  gtk_len;
    uint8_t  gtk_key_idx;
    uint8_t  gtk_rsc[8];
    uint8_t  desc_ver;          /* 2=HMAC-SHA1-128 (WPA2-PSK), 3=AES-CMAC-128 (SHA256-PSK) */
    uint8_t  last_replay[8];
    uint8_t  has_last_replay;
    uint32_t m1_count;
    uint32_t m3_count;
    uint32_t group_rekey_count;
    bool     ptk_valid;
    bool     gtk_valid;
    bool     ptk_installed;
    bool     gtk_installed;
} Tb376fcWifi4WayCtx;

/* Build canonical WPA2-PSK CCMP RSN IE matching AP's group cipher (CCMP=4 or TKIP=2) */
size_t tb376fc_wifi_build_wpa2_rsn_ie(
    const uint8_t *ap_rsn_ie,
    size_t ap_rsn_ie_len,
    uint8_t out_rsn_ie[128]);

/* IEEE 802.11 Open System Authentication Request (30 B) */
size_t tb376fc_wifi_build_auth_req(
    const uint8_t sta_mac[6],
    const uint8_t bssid[6],
    uint16_t seq_num,
    uint8_t *out_frame,
    size_t out_cap);

/* Parse 802.11 Auth Response; returns true if matching AP -> STA seq=2, sets out_status */
bool tb376fc_wifi_parse_auth_resp(
    const uint8_t *frame,
    size_t frame_len,
    const uint8_t exp_bssid[6],
    const uint8_t exp_sta_mac[6],
    uint16_t *out_status);

/* Build IEEE 802.11 Association Request (SSID, Rates, HT20 Caps, RSN IE, WMM) */
size_t tb376fc_wifi_build_assoc_req(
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
    size_t out_cap);

/* Parse 802.11 Assoc/Reassoc Response; returns true if matching AP -> STA, sets status & AID */
bool tb376fc_wifi_parse_assoc_resp(
    const uint8_t *frame,
    size_t frame_len,
    const uint8_t exp_bssid[6],
    const uint8_t exp_sta_mac[6],
    uint16_t *out_status,
    uint16_t *out_aid);

/* Build IEEE 802.11 Deauthentication frame (26 B) */
size_t tb376fc_wifi_build_deauth(
    const uint8_t sta_mac[6],
    const uint8_t bssid[6],
    uint16_t reason_code,
    uint16_t seq_num,
    uint8_t *out_frame,
    size_t out_cap);

/* Initialize 4-way handshake context with 32B PMK, STA MAC, AP BSSID, exact AssocReq RSN IE, and seed */
void tb376fc_wifi_4way_init(
    Tb376fcWifi4WayCtx *ctx,
    const uint8_t sta_mac[6],
    const uint8_t bssid[6],
    const uint8_t pmk[32],
    const uint8_t *rsn_ie,
    uint8_t rsn_ie_len,
    uint64_t entropy_seed);

/* Override 32B SNonce with CSPRNG bytes (called on XNU with read_random()) before M1 */
void tb376fc_wifi_4way_set_snonce(
    Tb376fcWifi4WayCtx *ctx,
    const uint8_t snonce[32]);

/* Volatile-wipe all key material inside 4-way handshake context (on disconnect / teardown) */
void tb376fc_wifi_4way_zero(Tb376fcWifi4WayCtx *ctx);

/* Process an incoming 802.3 Ethernet frame carrying EtherType 0x888E (EAPOL-Key).
 * Returns TB376FC_EAPOL_ACT_* bitmask. When SEND_FRAME is set, caller MUST transmit
 * out_tx_eth[0..*out_tx_len) BEFORE applying INSTALL_PTK/INSTALL_GTK! */
uint32_t tb376fc_wifi_eapol_handle_rx(
    Tb376fcWifi4WayCtx *ctx,
    const uint8_t *rx_eth,
    size_t rx_len,
    uint8_t *out_tx_eth,
    size_t out_tx_cap,
    size_t *out_tx_len);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_WIFI_PROTO_H */
