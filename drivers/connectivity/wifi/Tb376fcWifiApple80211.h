/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Native iPadOS 27 (24A446) Apple80211 Protocol Engine (Full Association + Data Plane)
 *
 * Pure freestanding C11 (zero libc/WC builtins, zero FP/SIMD, host ASan+UBSan testable).
 * Byte-exact offsets verified against 24A446 IO80211.framework / wifid / configd / IPConfiguration:
 *   - SIOCSA80211 = 0x802869c8, SIOCGA80211 = 0xc02869c9, sizeof(apple80211req) = 40
 *   - apple80211_scan_result = 2280 B (0x8e8): +16 valid=1, +18 noise, +20 snr, +22 rssi,
 *     +24 beacon_int, +26 cap, +28 bssid, +34 nrates, +36 rates[15], +96 ssid_len, +97 ssid[32],
 *     +132 age, +136 flags, +138 ie_len, +140 inline IEs, +2188 scan_uuid[64], +2256 timestamp
 *   - apple80211_assoc_data (SET IOC_20) = 656 B (0x290):
 *     +0x000 ver=1, +0x004 u16 mode, +0x008 u32 auth_lower, +0x00c u32 auth_upper,
 *     +0x010 u32 ssid_len, +0x014 ssid[32], +0x034 bssid[6], +0x03c apple80211_key (148 B:
 *     +0x40 key_len, +0x44 key_cipher_type 6=PMK/10=PASS, +0x48 flags, +0x4a idx, +0x4c key[]),
 *     +0x0d0 u16 rsn_ie_len, +0x0d2 rsn_ie[257], +0x1d3 flags[3], +0x1d8 pmk_len, +0x1dc pmk[32],
 *     +0x1fc private_mac[6]
 *   - IOC_2 AUTH_TYPE = 16 B {u32 ver=1, u32 auth_lower, u32 auth_upper, u32 auth_upper_ext}
 *   - IOC_21 ASSOCIATE_RESULT = scalar (0=UNAVAILABLE, 1=SUCCESS, 2=UNSPEC_FAIL, 9=TIMEOUT)
 *   - IOC_50 ASSOCIATION_STATUS = scalar IEEE 802.11 status (0=SUCCESS)
 *   - IOC_11 / IOC_390 end-of-scan sentinel = EIO (5)
 *   - IOC_12 CARD_CAPABILITIES = 23 B raw bitmap (bit 75 CAP_SAE=0 -> IO80211 delivers 32B PMK)
 *   - IOC_13 STATE = 8 B {u32 version=1, u32 state}
 *   - IOC_14 PHY_MODE = 12 B {u32 version=1, u32 supported, u32 active}
 *   - IOC_19 POWER = 24 B {u32 version=1, u32 num_radios=1, u32 power_state[4]}
 *   - IOC_27 / IOC_254 SUPPORTED_CHANNELS = 4824 B {u32 ver, u32 count, {ver, ch, flags}[401]}
 *   - IOC_552 DEVICE_TYPE_IN_DHCP_ALLOW = scalar, IOC_563 CONNECTION_ID = 4 B buf, IOC_560 = 4 B ack
 *   - KEV_IEEE80211: vendor=1, class=6, subclass=1, dv[0]=ifname[16], dv[1]=payload
 *     - M_LINK_CHANGED(4): 32 B (+0x00 isLinkDown 0=UP/1=DOWN, +0x04 rssi, +0x08 snr, +0x0a noise)
 *     - M_ASSOC_DONE(9): 540 B (entry[0] @ +0x00, join_status @ +0x208, result=1 @ +0x214, valid=1 @ +0x218)
 *     - M_SUPPLICANT_EVENT(76): 40 B (+0x00 status=0, +0x04 reason=0, +0x24 joining_new_network=1)
 */
#ifndef TB376FC_WIFI_APPLE80211_H
#define TB376FC_WIFI_APPLE80211_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Exact 24A446 BSD ioctl commands (verified in IO80211.framework 0x28631a86c / 0x28630ce28) */
#define TB376FC_SIOCSA80211                  0x802869c8UL
#define TB376FC_SIOCGA80211                  0xc02869c9UL

/* Exact 24A446 KEV_IEEE80211 header & event codes */
#define TB376FC_KEV_VENDOR_APPLE             1u
#define TB376FC_KEV_IEEE80211_CLASS          6u
#define TB376FC_KEV_IEEE80211_SUBCLASS       1u

#define TB376FC_A11_M_POWER_CHANGED          1u
#define TB376FC_A11_M_SSID_CHANGED           2u
#define TB376FC_A11_M_BSSID_CHANGED          3u
#define TB376FC_A11_M_LINK_CHANGED           4u
#define TB376FC_A11_M_ASSOC_DONE             9u
#define TB376FC_A11_M_SCAN_DONE              10u
#define TB376FC_A11_M_COUNTRY_CODE_CHANGED   11u
#define TB376FC_A11_M_SCAN_CACHE_UPDATED     15u
#define TB376FC_A11_M_INTERNAL_SCAN_DONE     16u
#define TB376FC_A11_M_DEAUTH_RECEIVED        34u
#define TB376FC_A11_M_RSSI_CHANGED           39u
#define TB376FC_A11_M_DISASSOC_RECEIVED      72u
#define TB376FC_A11_M_SUPPLICANT_EVENT       76u

/* Exact 24A446 APPLE80211_IOC_* request numbers */
#define TB376FC_A11_IOC_SSID                 1
#define TB376FC_A11_IOC_AUTH_TYPE            2
#define TB376FC_A11_IOC_CIPHER_KEY           3
#define TB376FC_A11_IOC_CHANNEL              4
#define TB376FC_A11_IOC_POWERSAVE            5
#define TB376FC_A11_IOC_PROTMODE             6
#define TB376FC_A11_IOC_TXPOWER              7
#define TB376FC_A11_IOC_RATE                 8
#define TB376FC_A11_IOC_BSSID                9
#define TB376FC_A11_IOC_SCAN_REQ             10
#define TB376FC_A11_IOC_SCAN_RESULT          11
#define TB376FC_A11_IOC_CARD_CAPABILITIES    12
#define TB376FC_A11_IOC_STATE                13
#define TB376FC_A11_IOC_PHY_MODE             14
#define TB376FC_A11_IOC_OP_MODE              15
#define TB376FC_A11_IOC_RSSI                 16
#define TB376FC_A11_IOC_NOISE                17
#define TB376FC_A11_IOC_INT_MIT              18
#define TB376FC_A11_IOC_POWER                19
#define TB376FC_A11_IOC_ASSOCIATE            20
#define TB376FC_A11_IOC_ASSOCIATE_RESULT     21
#define TB376FC_A11_IOC_DISASSOCIATE         22
#define TB376FC_A11_IOC_STATUS_DEV_NAME      23
#define TB376FC_A11_IOC_HOST_AP_MODE         25
#define TB376FC_A11_IOC_SUPPORTED_CHANNELS   27
#define TB376FC_A11_IOC_LOCALE               28
#define TB376FC_A11_IOC_DEAUTH               29
#define TB376FC_A11_IOC_DRIVER_VERSION       43
#define TB376FC_A11_IOC_HARDWARE_VERSION     44
#define TB376FC_A11_IOC_RSN_IE               46
#define TB376FC_A11_IOC_BACKGROUND_SCAN      47
#define TB376FC_A11_IOC_ASSOCIATION_STATUS   50
#define TB376FC_A11_IOC_COUNTRY_CODE         51
#define TB376FC_A11_IOC_DEBUG_FLAGS          52
#define TB376FC_A11_IOC_MCS                  57
#define TB376FC_A11_IOC_ROAM_THRESH          80
#define TB376FC_A11_IOC_PMK_CACHE            83
#define TB376FC_A11_IOC_SCAN_REQ_MULTIPLE    86
#define TB376FC_A11_IOC_SCANCACHE_CLEAR      90
#define TB376FC_A11_IOC_VIRTUAL_IF_ROLE      96
#define TB376FC_A11_IOC_VIRTUAL_IF_PARENT    97
#define TB376FC_A11_IOC_CURRENT_NETWORK      103
#define TB376FC_A11_IOC_RSSI_BOUNDS          106
#define TB376FC_A11_IOC_ROAM                 107
#define TB376FC_A11_IOC_POWER_DEBUG_INFO     115
#define TB376FC_A11_IOC_LINK_CHANGED_DATA    156
#define TB376FC_A11_IOC_OFFLOAD_ARP_NDP      180
#define TB376FC_A11_IOC_TX_NSS               196
#define TB376FC_A11_IOC_CHANNELS_INFO        207
#define TB376FC_A11_IOC_ROAM_PROFILE         216
#define TB376FC_A11_IOC_LAST_ASSOC_HISTORY   248
#define TB376FC_A11_IOC_HW_SUPPORTED_CHANS   254
#define TB376FC_A11_IOC_NSS                  353
#define TB376FC_A11_IOC_DISPLAY_STATE        365
#define TB376FC_A11_IOC_SET_PROPERTY         383
#define TB376FC_A11_IOC_COLOCATED_SCOPE_ID   387
#define TB376FC_A11_IOC_USERSPACE_P2P_OPTS   389
#define TB376FC_A11_IOC_BEACON_SCAN_CACHE    390
#define TB376FC_A11_IOC_COUNTRY_BAND_SUPPORT 423
#define TB376FC_A11_IOC_P2P_DISCOVERY_450    450
#define TB376FC_A11_IOC_DHCP_RENEWAL_DATA    470
#define TB376FC_A11_IOC_MOVING_NETWORK       471
#define TB376FC_A11_IOC_MIMO_CONFIG          473
#define TB376FC_A11_IOC_WIFID_HINT_479       479
#define TB376FC_A11_IOC_WIFID_HINT_480       480
#define TB376FC_A11_IOC_HEARTBEAT            481
#define TB376FC_A11_IOC_INTERFACE_SETTING    482
#define TB376FC_A11_IOC_EXTERNAL_POWER_STATE 483
#define TB376FC_A11_IOC_APP_STATE            485
#define TB376FC_A11_IOC_WIFID_HINT_489       489
#define TB376FC_A11_IOC_WOW_LPAS_CONFIG      496
#define TB376FC_A11_IOC_INFRA_ENUMERATED     512
#define TB376FC_A11_IOC_DHCP_DEV_TYPE_ALLOW  552
#define TB376FC_A11_IOC_PROTO_CLEANUP_DONE   560
#define TB376FC_A11_IOC_CONNECTION_ID        563
#define TB376FC_A11_IOC_FILTER_MONITOR_EVS   564
#define TB376FC_A11_IOC_HAS_BATTERY          566
#define TB376FC_A11_IOC_DEVICE_ORIENTATION   571
#define TB376FC_A11_IOC_ACCESSORY_STATE      572
#define TB376FC_A11_IOC_RT_3PARTY_APP        582

/* Exact 24A446 wire buffer sizes */
#define TB376FC_A11_SCAN_RESULT_BYTES        2280u /* 0x8e8 */
#define TB376FC_A11_SCAN_REQ_BYTES           5528u /* 0x1598 */
#define TB376FC_A11_SCAN_UUID_OFFSET         5452u /* 0x154c in SCAN_REQ */
#define TB376FC_A11_SCAN_RES_UUID_OFFSET     2188u /* 0x88c in SCAN_RESULT */
#define TB376FC_A11_SUP_CHANS_BYTES          4824u /* 0x12d8 */
#define TB376FC_A11_CHANNELS_INFO_BYTES      10016u /* 0x2720: IOC_207 */
#define TB376FC_A11_CARD_CAPS_BYTES          23u
#define TB376FC_A11_POWER_BYTES              24u
#define TB376FC_A11_CHANNEL_BYTES            16u
#define TB376FC_A11_AUTH_TYPE_BYTES          16u
#define TB376FC_A11_STATE_BYTES              8u
#define TB376FC_A11_PHY_MODE_BYTES           12u
#define TB376FC_A11_RSSI_BYTES               52u
#define TB376FC_A11_ASSOC_REQ_592            592u
#define TB376FC_A11_ASSOC_REQ_656            656u
#define TB376FC_A11_ASSOC_RESULT_BYTES       540u
#define TB376FC_A11_LINK_CHANGED_BYTES       32u
#define TB376FC_A11_SUPPLICANT_BYTES         40u
#define TB376FC_A11_DEAUTH_BYTES             16u /* GET/SET IOC_29: {u32 ver=1, s32 reason, u8 ea[6], u8 pad[2]} */
#define TB376FC_A11_DEAUTH_EVENT_BYTES       8u  /* M_DEAUTH_RECEIVED(34): {s32 status, s32 reason} */
#define TB376FC_A11_BGSCAN_REQ_BYTES         8240u /* 0x2030: SET IOC_47 firmware PNO/BGSCAN */
#define TB376FC_A11_PMK_CACHE_BYTES          2056u
#define TB376FC_A11_COLOCATED_SCOPE_BYTES    37u

/* Exact 24A446 APPLE80211_RESULT_* codes (IOC_21 & M_ASSOC_DONE +0x214) */
#define TB376FC_A11_ASSOC_RES_UNAVAILABLE    0u /* -3902 / pending */
#define TB376FC_A11_ASSOC_RES_SUCCESS        1u /* 0 = NO ERROR! */
#define TB376FC_A11_ASSOC_RES_UNSPEC_FAIL    2u /* -3906 */
#define TB376FC_A11_ASSOC_RES_TIMEOUT        9u /* -3905 */

/* Exact 24A446 APPLE80211_AUTHTYPE_* */
#define TB376FC_A11_AUTH_LOWER_OPEN          1u
#define TB376FC_A11_AUTH_UPPER_NONE          0u
#define TB376FC_A11_AUTH_UPPER_WPA           1u
#define TB376FC_A11_AUTH_UPPER_WPA_PSK       2u
#define TB376FC_A11_AUTH_UPPER_WPA2          4u
#define TB376FC_A11_AUTH_UPPER_WPA2_PSK      8u
#define TB376FC_A11_AUTH_UPPER_SHA256_PSK    0x400u
#define TB376FC_A11_AUTH_UPPER_WPA3_SAE      0x1000u

/* Exact 24A446 APPLE80211_CIPHER_* */
#define TB376FC_A11_CIPHER_NONE              0u
#define TB376FC_A11_CIPHER_PMK               6u
#define TB376FC_A11_CIPHER_PMK_BSSID         7u
#define TB376FC_A11_CIPHER_PMK_NO_BSSID      9u
#define TB376FC_A11_CIPHER_PASSPHRASE        10u

/* Apple80211 channel flags */
#define TB376FC_A11_C_FLAG_10MHZ             0x00000001u
#define TB376FC_A11_C_FLAG_20MHZ             0x00000002u
#define TB376FC_A11_C_FLAG_40MHZ             0x00000004u
#define TB376FC_A11_C_FLAG_2GHZ              0x00000008u
#define TB376FC_A11_C_FLAG_5GHZ              0x00000010u
#define TB376FC_A11_C_FLAG_IBSS              0x00000020u
#define TB376FC_A11_C_FLAG_HOST_AP           0x00000040u
#define TB376FC_A11_C_FLAG_ACTIVE            0x00000080u
#define TB376FC_A11_C_FLAG_DFS               0x00000100u

/* Apple80211 interface states (IOC_13) */
#define TB376FC_A11_S_INIT                   0u
#define TB376FC_A11_S_SCAN                   1u
#define TB376FC_A11_S_AUTH                   2u
#define TB376FC_A11_S_ASSOC                  3u
#define TB376FC_A11_S_RUN                    4u

/* Action bitmask returned by tb376fc_wifi_a11_handle_ioctl */
#define TB376FC_A11_ACT_NONE                 0u
#define TB376FC_A11_ACT_POWER_CHANGED        (1u << 0)
#define TB376FC_A11_ACT_START_HW_SCAN        (1u << 1)
#define TB376FC_A11_ACT_POST_SCAN_DONE_NOW   (1u << 2)
#define TB376FC_A11_ACT_ASSOC_REQ            (1u << 3)
#define TB376FC_A11_ACT_DISASSOC_REQ         (1u << 4)
#define TB376FC_A11_ACT_COUNTRY_CHANGED      (1u << 5)
#define TB376FC_A11_ACT_SCALAR_OUT           (1u << 6)
#define TB376FC_A11_ACT_CIPHER_KEY_SET       (1u << 7)
#define TB376FC_A11_ACT_SCAN_INTERACTIVE     (1u << 8) /* Reset scan pacer to instant 45ms cached APs */
#define TB376FC_A11_ACT_HW_SCAN_INTERACTIVE  (1u << 9) /* HW scan is associated or explicit user/Settings */

/* Background OTA RF rescan TTLs & sleep-abort cooldown */
#define TB376FC_A11_HW_SCAN_TTL_INTERACTIVE_MS  UINT64_C(30000)
#define TB376FC_A11_HW_SCAN_TTL_UNASSOC_BG_MS   UINT64_C(180000)
#define TB376FC_A11_HW_SCAN_ABORT_COOLDOWN_MS   UINT64_C(15000)
#define TB376FC_A11_UNASSOC_INTERACTIVE_STREAK  UINT32_C(3)

/* Portable POSIX errno values used by host tests & XNU alike */
#define TB376FC_A11_ERR_OK                   0
#define TB376FC_A11_ERR_EIO                  5
#define TB376FC_A11_ERR_EINVAL               22
#define TB376FC_A11_ERR_ENOTSUP              45
#define TB376FC_A11_ERR_EOPNOTSUPP           102

/* 64-bit arm64e user/kernel struct apple80211req (exact 40 bytes) */
typedef struct Tb376fcApple80211Req64 {
    char     req_if_name[16];
    int32_t  req_type;
    int32_t  req_val;
    uint32_t req_len;
    uint32_t req_pad;
    uint64_t req_data;
} Tb376fcApple80211Req64;

#define TB376FC_A11_MAX_APS                  64u

typedef struct Tb376fcWifiA11Ap {
    uint8_t  bssid[6];
    uint8_t  ssid[32];
    uint8_t  ssid_len;
    uint8_t  channel;
    uint8_t  band_5ghz;
    uint8_t  security;      /* 0=OPEN, 1=WEP, 2=WPA, 3=WPA2, 4=WPA3, 5=WPA2/WPA3 */
    int16_t  rssi_dbm;
    uint16_t beacon_int_tu;
    uint16_t capab_info;
    uint8_t  rsn_ie[128];
    uint8_t  rsn_ie_len;
} Tb376fcWifiA11Ap;

/* Parsed SET IOC_20 (apple80211_assoc_data, 656 B) request */
typedef struct Tb376fcWifiA11AssocReq {
    uint32_t generation;
    uint16_t mode;
    uint32_t auth_lower;
    uint32_t auth_upper;
    uint8_t  ssid[32];
    uint8_t  ssid_len;
    uint8_t  bssid[6];
    uint8_t  has_bssid;
    uint32_t key_cipher_type;
    uint8_t  pmk[32];
    uint8_t  has_pmk;
    uint8_t  passphrase[64];
    uint8_t  passphrase_len;
    uint8_t  rsn_ie[257];
    uint16_t rsn_ie_len;
    uint8_t  flags[3];
    uint8_t  private_mac[6];
    uint8_t  has_private_mac;
} Tb376fcWifiA11AssocReq;

typedef void (*Tb376fcWifiA11LogFn)(void *ctx, const char *line);

typedef struct Tb376fcWifiA11State {
    uint32_t initialized;
    uint32_t power_on;          /* 1 = radio on, 0 = radio off */
    uint32_t state;             /* TB376FC_A11_S_* */
    uint32_t hw_ready;          /* 1 once WCN7750 CE/HTC datapath is live */
    uint32_t scan_in_progress;
    uint32_t scan_cursor;
    uint32_t beacon_scan_cursor;
    uint32_t scan_generation;
    uint32_t interactive_scan_hint; /* 1 = next SCAN_REQ uses 30s interactive OTA TTL */
    uint32_t unassoc_scan_streak;   /* consecutive cached unassociated SCAN_REQs since interactive trigger */
    uint64_t last_hw_scan_ms;
    uint64_t scan_abort_cooldown_until_ms; /* suppresses immediate bg RF retry after sleep-abort */

    uint8_t  sta_mac[6];
    char     country_code[4];   /* e.g. "CN" */

    /* Active scan table snapshot (RSSI-sorted) */
    uint32_t ap_count;
    Tb376fcWifiA11Ap aps[TB376FC_A11_MAX_APS];

    /* Last SCAN_REQ UUID (optional 64B) */
    uint8_t  last_scan_uuid[64];

    /* Current / pending association metadata */
    uint32_t associated;
    uint32_t conn_id;           /* Monotonic per-association ID for IPConfiguration IOC_563 */
    uint8_t  cur_bssid[6];
    uint8_t  cur_ssid[32];
    uint8_t  cur_ssid_len;
    uint8_t  cur_channel;
    uint8_t  cur_band_5ghz;
    uint8_t  cur_security;
    int16_t  cur_rssi_dbm;
    uint16_t cur_beacon_int_tu;
    uint16_t cur_capab_info;
    uint32_t cur_auth_lower;
    uint32_t cur_auth_upper;
    uint32_t cur_rate_mbps;
    uint8_t  cur_rsn_ie[128];
    uint8_t  cur_rsn_ie_len;
    uint32_t last_assoc_result; /* IOC_21: 0=UNAVAIL, 1=SUCCESS, 2=UNSPEC_FAIL, 9=TIMEOUT */
    uint32_t last_assoc_status; /* IOC_50: IEEE 802.11 status code (0=SUCCESS) */
    uint32_t last_assoc_cipher;
    int32_t  last_deauth_reason;/* IOC_29: IEEE 802.11 deauth reason (0 if none) */
    uint8_t  last_deauth_bssid[6];
    uint8_t  last_deauth_valid;
    uint8_t  last_deauth_pad;
    uint8_t  pending_assoc_ssid[32];
    uint8_t  pending_assoc_ssid_len;
    uint8_t  pending_assoc_bssid[6];
    Tb376fcWifiA11AssocReq pending_assoc;

    /* Telemetry & unique unknown IOC filter (0..639) */
    uint64_t ioctl_get_count;
    uint64_t ioctl_set_count;
    uint64_t scan_req_count;
    uint64_t scan_res_served;
    uint32_t seen_unknown_get[20];
    uint32_t seen_unknown_set[20];

    Tb376fcWifiA11LogFn log_fn;
    void               *log_ctx;
} Tb376fcWifiA11State;

void tb376fc_wifi_a11_init(
    Tb376fcWifiA11State *st,
    const uint8_t sta_mac[6],
    Tb376fcWifiA11LogFn log_fn,
    void *log_ctx);

void tb376fc_wifi_a11_set_mac(Tb376fcWifiA11State *st, const uint8_t sta_mac[6]);

void tb376fc_wifi_a11_set_aps(
    Tb376fcWifiA11State *st,
    const Tb376fcWifiA11Ap *aps,
    uint32_t count,
    uint64_t now_ms);

/* Update cached AP list with explicit OTA-scan provenance.
 * When from_hw_scan != 0, behaves identically to tb376fc_wifi_a11_set_aps().
 * When from_hw_scan == 0 (cache-only mutation such as BSSID eviction on teardown),
 * replaces the cached AP list without stamping last_hw_scan_ms = now_ms and clears
 * last_hw_scan_ms = 0 so the next SCAN_REQ schedules a fresh OTA RF scan immediately. */
void tb376fc_wifi_a11_set_aps_ex(
    Tb376fcWifiA11State *st,
    const Tb376fcWifiA11Ap *aps,
    uint32_t count,
    uint64_t now_ms,
    uint32_t from_hw_scan);

/* Mark the next scan as interactive (30s OTA TTL); optionally clear sleep-abort cooldown. */
void tb376fc_wifi_a11_note_interactive_scan(
    Tb376fcWifiA11State *st,
    uint32_t clear_abort_cooldown);

/* Record a sleep-aborted background RF scan so cached APs enforce a 15s retry cooldown. */
void tb376fc_wifi_a11_note_hw_scan_aborted(
    Tb376fcWifiA11State *st,
    uint64_t now_ms);

/* Commit final association outcome (called by WCN7750 worker after 802.11 Auth+Assoc+4-way). */
void tb376fc_wifi_a11_complete_assoc(
    Tb376fcWifiA11State *st,
    uint32_t assoc_result,
    uint32_t ieee_status,
    const Tb376fcWifiA11Ap *ap,
    uint32_t auth_lower,
    uint32_t auth_upper,
    uint32_t rate_mbps);

void tb376fc_wifi_a11_mark_disconnected(Tb376fcWifiA11State *st);

/* Encode a single AP into the exact 24A446 2280-byte apple80211_scan_result wire buffer.
 * Preserves bytes [2188..2251] (scan UUID) already placed by caller in out_buf. */
void tb376fc_wifi_a11_encode_scan_result(
    const Tb376fcWifiA11Ap *ap,
    uint64_t timestamp,
    uint8_t out_buf[TB376FC_A11_SCAN_RESULT_BYTES]);

/* Encode a 24A446 540-byte async association result payload (result @ 0x214, validity @ 0x218). */
void tb376fc_wifi_a11_encode_assoc_result(
    uint32_t result_code,
    uint8_t out_buf[TB376FC_A11_ASSOC_RESULT_BYTES]);

void tb376fc_wifi_a11_encode_assoc_result_ex(
    uint32_t result_code,
    const uint8_t bssid[6],
    int32_t rssi_dbm,
    uint32_t auth_status,
    uint32_t assoc_status,
    uint32_t supp_status,
    uint8_t out_buf[TB376FC_A11_ASSOC_RESULT_BYTES]);

/* Encode exact 24A446 32-byte M_LINK_CHANGED(4) event payload (dropped if < 32 B!). */
void tb376fc_wifi_a11_encode_link_changed(
    uint8_t is_link_down,
    int32_t rssi_dbm,
    int16_t noise_dbm,
    uint32_t reason,
    uint8_t out_buf[TB376FC_A11_LINK_CHANGED_BYTES]);

/* Encode exact 24A446 40-byte M_SUPPLICANT_EVENT(76) event payload. */
void tb376fc_wifi_a11_encode_supplicant_event(
    int32_t status,
    int32_t reason,
    uint8_t joining_new_network,
    uint32_t total_4way_ms,
    uint8_t out_buf[TB376FC_A11_SUPPLICANT_BYTES]);

/* Exact 24A446 IO80211APIUserClient Event Pipe ring constants (verified 0x28630da40..0x28630e734) */
#define TB376FC_A11_EVRING_META_BYTES        48u
#define TB376FC_A11_EVRING_MAX_PAYLOAD       4080u
#define TB376FC_A11_EVRING_STATE_READY       87u  /* 'W' (0x57) */
#define TB376FC_A11_EVRING_PAD_WORD          80u  /* 'P' (0x50) */

/* Encode a single 24A446 IOUC Event Pipe record into (ring_buf, ring_size) given
 * (read_off, write_off). Writes 4-byte 'P' tail padding if < 48B remain at end,
 * 48B metadata header ('W' state), wrapped payload, and 4-byte alignment padding.
 * Returns 1 and writes *out_new_write_off on success; returns 0 if ring lacks space. */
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
    uint32_t *out_new_write_off);

/* Handle a single SIOCGA80211 (is_set=0) or SIOCSA80211 (is_set=1) request. */
int tb376fc_wifi_a11_handle_ioctl(
    Tb376fcWifiA11State *st,
    int is_set,
    int32_t req_type,
    int32_t *io_val,
    uint8_t *io_buf,
    uint32_t *io_len,
    uint32_t buf_cap,
    uint64_t now_ms,
    uint32_t *out_actions);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_WIFI_APPLE80211_H */
