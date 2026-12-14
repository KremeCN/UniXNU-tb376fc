/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * Tier-2B — WCN7750 Wi-Fi STA PowerSave + QMI 0x0050 + Guarded SMP2P
 *
 * Strictly freestanding ISO C11 (-pedantic) + C++17 compatible pure-integer logic header:
 *   - 0 FP/SIMD instructions
 *   - 0 libc builtins (_memcpy/_memset/_bzero avoided via explicit loops)
 *   - 0 dynamic allocations
 *   - 0 __mod_init_func
 *
 * Every WMI CMDID/TLV tag/param ID, QMI WLFW 0x0050 TLV layout, and SMP2P command word
 * is binary-verified against stock TB376FC vendor_dlkm_a modules:
 *   - qca_cld3_wcn7750.ko:
 *       send_set_sta_ps_mode_cmd_tlv      @ 0x138f40 (CMDID 0x00009001, TAG 0x006c, len 0x08)
 *       send_set_sta_ps_param_cmd_tlv     @ 0x1361b0 (CMDID 0x00009002, TAG 0x006d, len 0x0c)
 *       send_peer_flush_tids_cmd_tlv      @ 0x1347b8 (CMDID 0x00006003, TAG 0x0063, len 0x10)
 *       send_vdev_nss_chain_params_cmd_tlv@ 0x133fc0 (CMDID 0x00005021, TAG 0x02fb, len 0x48)
 *       send_coex_config_cmd_tlv          @ 0x14075c (CMDID 0x00029003, TAG 0x020a, len 0x20)
 *       send_coex_multi_config_cmd_tlv    @ 0x14086c (CMDID 0x0002900b, TAG 0x04c7/0x0012/0x020a)
 *       hdd_send_coex_config_params       @ 0x25095c (8 stock WCN7750 BT-Coex params)
 *       wma_remove_peer                   @ 0x3a3894 (peer_tid_bitmap 0xfffdffff)
 *       wma_vdev_pre_start                @ 0x3a6f34 (pre-VDEV_START NSS/chain 0x5021)
 *       wma_set_force_sleep               @ 0x3c9000 (INACTIVITY_TIME=3, QPOWER=6, PSPOLL=2, SPEC_WAKE=12)
 *       wma_enable_sta_ps_mode            @ 0x3c8be0 (UAPSD=4)
 *   - wpss.b06:
 *       wlan_peer_ext.c:809               @ 0xc0382a78 (EVENTID 0x00006007, TAG 0x01c3, len 0x10)
 *       wmi_vdev_nss_chain_handler        @ 0xc03ea760 (CMDID 0x00005021 -> vdev+0x364)
 *       wmi_coex_multi_config_handler     @ 0xc04071d8 -> 0xc0406f84 -> coex_cfg_apply @ 0xc01ce7d4
 *       wmi_coex_config_cxc_bypass        @ 0xc0407010 -> 0xc01ce5b0 -> 0xc0120120 (type=51 val=0)
 *       wmi_coex_config_btc_duty_cycle    @ 0xc0406fc4 -> 0xc01ce6d8 -> 0xc01d659c (type=14, us)
 *   - icnss2.ko + wlan_firmware_service.ko:
 *       wlfw_power_save_send_msg      @ 0x011244 (QMI WLFW 0x0050, max_len=7, TLV 0x10 s32 mode 0|1)
 *       wlfw_power_save_req_msg_v01_ei@ 0x0056a0 (OPT_FLAG + SIGNED_4_BYTE_ENUM tlv 0x10)
 *       icnss_send_smp2p              @ 0x004f14 ((seq << 16) | cmd: WAKE=4, REL=5 on wlan_soc_wake)
 */
#ifndef TB376FC_WIFI_PS_H
#define TB376FC_WIFI_PS_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 1. Boot-Arg Modes, Timings & Binary-Verified Wire Constants                */
/* ========================================================================== */

#define TB376FC_WIFI_PS_MODE_OFF                  UINT32_C(0) /* Power-save disabled (kill-switch) */
#define TB376FC_WIFI_PS_MODE_WMI_ONLY             UINT32_C(1) /* WMI 0x9001/0x9002 + poll backoff */
#define TB376FC_WIFI_PS_MODE_FULL                 UINT32_C(2) /* + QMI 0x0050 + guarded SMP2P (conn=0) */
#define TB376FC_WIFI_PS_MODE_CONN_WMI             UINT32_C(3) /* Mode 2 + conn=1 data-idle SLEEP_WMI */

/* Boot-arg tb376fc-wifi-coex=0|1|2|3 A/B & opt-out modes (default 2 = 2G 1x1 + BLE_SCAN_POLICY=1):
 *   - coex=0: opt-out kill-switch (stock 8-entry WMI_COEX_MULTI_CONFIG 0x0002900b only)
 *   - coex=1: + WMI_VDEV_SET_NSS_CHAIN_PARAMS (0x00005021: 2G 1x1 / 5G 2x2) pre- AND post-VDEV_START
 *   - coex=2 (default): coex=1 + WMI_COEX_CONFIG type=0x30 (BLE_SCAN_POLICY=1, wpss 0xc01ce8f4 -> 0xc01d95b0,
 *             keeps WPSS in Algo 0 FREERUN instead of Algo 7 COEX_WAL_PAUSE_RESUME during BLE scan!)
 *   - coex=3: experimental (coex=2 + type=0x0e + type=0x17; note type=0x17 forces Algo 7 at RSSI<=-52 dBm) */
#define TB376FC_WIFI_COEX_MODE_STOCK_ONLY         UINT32_C(0)
#define TB376FC_WIFI_COEX_MODE_NSS_1X1            UINT32_C(1)
#define TB376FC_WIFI_COEX_MODE_BLE_NSS            UINT32_C(2)
#define TB376FC_WIFI_COEX_MODE_DUTY_BLE_NSS       UINT32_C(3)
#define TB376FC_WIFI_COEX_MODE_DEFAULT            TB376FC_WIFI_COEX_MODE_BLE_NSS

/* Boot-arg tb376fc-wifi-band=0|2|5 (default 0 = prefer 5 GHz within 10 dB if rssi_5g >= -70 dBm) */
#define TB376FC_WIFI_BAND_PREF_AUTO_5G            UINT32_C(0)
#define TB376FC_WIFI_BAND_PREF_2GHZ               UINT32_C(2)
#define TB376FC_WIFI_BAND_PREF_5GHZ               UINT32_C(5)
#define TB376FC_WIFI_BAND_5G_MIN_RSSI_DBM         INT16_C(-70)
#define TB376FC_WIFI_BAND_5G_BONUS_DBM            INT16_C(10)

/* Boot-arg tb376fc-wifi-txstress=<0|N> (default 0 = 100% inert; LAN UDP to en1 gateway x.y.z.1):
 *   - Waits until uptime >= 145 s (100% post-BFU & post-wire-2043 active bluetoothd c1a=2)
 *   - Paces 4 pkts / 10 ms (~400 pkt/s -> 6,000 pkts spans ~15 s over ~75 LE + ~12 Classic scans) */
#define TB376FC_WIFI_TXSTRESS_MAX_PKTS            UINT32_C(20000)
#define TB376FC_WIFI_TXSTRESS_BURST_PKTS          UINT32_C(4)
#define TB376FC_WIFI_TXSTRESS_PACE_MS             UINT32_C(10)
#define TB376FC_WIFI_TXSTRESS_MIN_UP_MS           UINT64_C(145000)
#define TB376FC_WIFI_TXSTRESS_UDP_PORT            UINT16_C(9)

/* Mode 3 conn=1 TX/RX data quiescence window constants */
#define TB376FC_WIFI_PS_DATA_QUIESCE_MS           UINT64_C(500)
#define TB376FC_WIFI_PS_DATA_RX_BURST_PKTS        UINT64_C(4)

/* S2Idle state values (from Tb376fcRtcBacklightS2Idle.cpp) */
#define TB376FC_WIFI_PS_S2IDLE_ACTIVE             UINT32_C(0)
#define TB376FC_WIFI_PS_S2IDLE_DIMMED             UINT32_C(1)
#define TB376FC_WIFI_PS_S2IDLE_BLANKED            UINT32_C(2)
#define TB376FC_WIFI_PS_S2IDLE_QUIESCED           UINT32_C(3)
#define TB376FC_WIFI_PS_S2IDLE_WAKING             UINT32_C(4)

/* Grace & polling intervals (spec_a1_a2_a6_power_disp_chg.md Section 1.3 Tier 2B) */
#define TB376FC_WIFI_PS_GRACE_MS                  UINT64_C(2000)
#define TB376FC_WIFI_PS_POLL_ACTIVE_WORK_MS       UINT32_C(1)
#define TB376FC_WIFI_PS_POLL_ACTIVE_ASSOC_MS      UINT32_C(4)
#define TB376FC_WIFI_PS_POLL_ACTIVE_IDLE_MS       UINT32_C(25)
#define TB376FC_WIFI_PS_POLL_SLEEP_ASSOC_MS       UINT32_C(200)
#define TB376FC_WIFI_PS_POLL_SLEEP_IDLE_MS        UINT32_C(200)
#define TB376FC_WIFI_PS_POLL_SLEEP_DEEP_MS        UINT32_C(2000)

/* Scan-done pacing, burst coalescing & S2Idle deferral constants */
#define TB376FC_WIFI_PS_SCAN_DONE_FAST_MS            UINT64_C(45)
#define TB376FC_WIFI_PS_SCAN_DONE_AWAKE_COOLDOWN_MS  UINT64_C(1000)
#define TB376FC_WIFI_PS_SCAN_DONE_AWAKE_BURST_MS     UINT64_C(3000)
#define TB376FC_WIFI_PS_SCAN_DONE_UNASSOC_BG_MS      UINT64_C(8000)
#define TB376FC_WIFI_PS_SCAN_DONE_BURST_RESET_MS     UINT64_C(15000)
#define TB376FC_WIFI_PS_SCAN_DONE_BURST_THRESH       UINT32_C(3)
#define TB376FC_WIFI_PS_SCAN_DONE_UNASSOC_BG_THRESH  UINT32_C(5)
#define TB376FC_WIFI_PS_SCAN_DONE_SLEEP_DEFER_MS     UINT64_C(20000)
#define TB376FC_WIFI_PS_BG_RESCAN_DELAY_MS           UINT64_C(1800)

/* WCN7750 Non-Secured BAR aperture (0x41e00000, 32 MiB) */
#define TB376FC_WIFI_PS_BAR_PA                    UINT64_C(0x0000000041e00000)
#define TB376FC_WIFI_PS_BAR_SIZE                  UINT32_C(0x02000000)
#define TB376FC_WIFI_PS_BAR_BAD_READ              UINT32_C(0xffffffff)

/* HTC header constants (exact qca_cld3_wcn7750.ko) */
#define TB376FC_WIFI_PS_HTC_HDR_BYTES             UINT32_C(8)
#define TB376FC_WIFI_PS_HTC_FLAG_NEED_CRED_UPD    UINT8_C(0x01)

/* WMI STA PowerSave commands (exact qca_cld3_wcn7750.ko: 0x138f40 & 0x1361b0) */
#define TB376FC_WIFI_PS_WMI_MODE_CMDID            UINT32_C(0x00009001)
#define TB376FC_WIFI_PS_WMI_PARAM_CMDID           UINT32_C(0x00009002)
#define TB376FC_WIFI_PS_WMI_TAG_MODE              UINT16_C(0x006c)
#define TB376FC_WIFI_PS_WMI_TAG_PARAM             UINT16_C(0x006d)
#define TB376FC_WIFI_PS_WMI_MODE_FRAME_BYTES      UINT32_C(24) /* 8 HTC + 4 CMDID + 12 TLV */
#define TB376FC_WIFI_PS_WMI_PARAM_FRAME_BYTES     UINT32_C(28) /* 8 HTC + 4 CMDID + 16 TLV */

/* WMI Peer Flush TIDs / Peer Delete Resp (qca_cld3_wcn7750.ko: 0x1347b8 & wpss.b06: 0xc0382a78) */
#define TB376FC_WIFI_PS_WMI_PEER_FLUSH_TIDS_CMDID       UINT32_C(0x00006003)
#define TB376FC_WIFI_PS_WMI_TAG_PEER_FLUSH_TIDS         UINT16_C(0x0063)
#define TB376FC_WIFI_PS_WMI_PEER_FLUSH_TIDS_FRAME_BYTES UINT32_C(32) /* 8 HTC + 4 CMDID + 20 TLV */
#define TB376FC_WIFI_PS_WMI_PEER_FLUSH_ALL_TIDS         UINT32_C(0xfffdffff)
#define TB376FC_WIFI_PS_WMI_PEER_DELETE_RESP_EVENTID    UINT32_C(0x00006007)
#define TB376FC_WIFI_PS_WMI_TAG_PEER_DELETE_RESP        UINT16_C(0x01c3)

/* WMI Roam / BMISS silent disconnect event (live-captured WCN7750: 40 B, tag=0x0030, len=0x0018) */
#define TB376FC_WMI_ROAM_EVENTID                        UINT32_C(0x0000b001)
#define TB376FC_WMI_TLV_TAG_ROAM_EVENT                  UINT16_C(0x0030)
#define TB376FC_WMI_ROAM_REASON_BETTER_AP               UINT32_C(1)
#define TB376FC_WMI_ROAM_REASON_BMISS                   UINT32_C(2)
#define TB376FC_WMI_ROAM_REASON_LOW_RSSI                UINT32_C(3)
#define TB376FC_WMI_ROAM_REASON_SUITABLE_AP             UINT32_C(4)
#define TB376FC_WMI_ROAM_REASON_HO_FAILED               UINT32_C(5)
#define TB376FC_WMI_ROAM_REASON_DEAUTH                  UINT32_C(7)
#define TB376FC_WMI_ROAM_NOTIF_DISCONNECT               UINT32_C(5)
#define TB376FC_WIFI_BMISS_WINDOW_MS                    UINT64_C(30000)
#define TB376FC_WIFI_BMISS_STREAK_THRESH                UINT8_C(2)
#define TB376FC_WIFI_REASON_INACTIVITY                  UINT32_C(4)

/* WMI BT-Coex single & multi-config (qca_cld3_wcn7750.ko: 0x14075c/0x14086c; wpss.b06: 0xc0406f84/0xc04071d8) */
#define TB376FC_WIFI_WMI_COEX_CONFIG_CMDID              UINT32_C(0x00029003)
#define TB376FC_WIFI_WMI_COEX_CONFIG_FRAME_BYTES        UINT32_C(48)  /* 8 HTC + 4 CMDID + 36 TLV */
#define TB376FC_WIFI_WMI_COEX_MULTI_CONFIG_CMDID        UINT32_C(0x0002900b)
#define TB376FC_WIFI_WMI_TAG_COEX_MULTI_CONFIG          UINT16_C(0x04c7)
#define TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT               UINT16_C(0x0012)
#define TB376FC_WIFI_WMI_TAG_COEX_CONFIG                UINT16_C(0x020a)
#define TB376FC_WIFI_WMI_COEX_CONFIG_ELEM_BYTES         UINT32_C(36)  /* 4B TLV hdr + 32B (8x u32) */
#define TB376FC_WIFI_WMI_COEX_DEFAULT_COUNT             UINT32_C(8)
#define TB376FC_WIFI_WMI_COEX_MULTI_FRAME_BYTES         UINT32_C(308) /* 8 HTC + 4 CMDID + 8 hdrs + 8*36 */

#define TB376FC_WIFI_WMI_COEX_TYPE_MAX_TX_PWR           UINT32_C(0x0c) /* 12: max_tx_power_for_btc=100 */
#define TB376FC_WIFI_WMI_COEX_TYPE_BTC_DUTY_CYCLE       UINT32_C(0x0e) /* 14: arg1=period_us, arg2=bt_dur_us */
#define TB376FC_WIFI_WMI_COEX_TYPE_WLAN_LOW_RSSI        UINT32_C(0x13) /* 19: wlan_low_rssi_thresh=-80 */
#define TB376FC_WIFI_WMI_COEX_TYPE_TIME_SHARE           UINT32_C(0x17) /* 23: arg1=wlan_ms, arg2=bt_ms (RSSI<=-52) */
#define TB376FC_WIFI_WMI_COEX_TYPE_BTC_MODE             UINT32_C(0x18) /* 24: btc_mode=0 (TDD) */
#define TB376FC_WIFI_WMI_COEX_TYPE_ANT_ISOLATION        UINT32_C(0x19) /* 25: antenna_isolation=25 */
#define TB376FC_WIFI_WMI_COEX_TYPE_BT_LOW_RSSI          UINT32_C(0x1a) /* 26: bt_low_rssi_thresh=-65 */
#define TB376FC_WIFI_WMI_COEX_TYPE_BT_INTERFERENCE      UINT32_C(0x1b) /* 27: bt_interference=-25..-11 */
#define TB376FC_WIFI_WMI_COEX_TYPE_SCO_WLAN_2G_SCAN     UINT32_C(0x2a) /* 42: bt_sco_allow_wlan_2g_scan=1 */
#define TB376FC_WIFI_WMI_COEX_TYPE_BLE_SCAN_POLICY      UINT32_C(0x30) /* 48: ble_scan_coex_policy (0=def, 1=WLAN) */
#define TB376FC_WIFI_WMI_COEX_TYPE_LOGGING_CONFIG       UINT32_C(0x33) /* 51: WMI_COEX_CONFIG_LOGGING_CONFIG */

/* Verified wpss.b06 units:
 *   - type=0x0e (0xc01ce6d8 -> 0xc01d659c / 0xc01d37e0): microseconds (0x7530=30ms, 0x13880=80ms)
 *   - type=0x17 (0xc01ce818 -> 0xc01d63a0/0xc01d63b4): milliseconds (firmware multiplies by 1000) */
#define TB376FC_WIFI_WMI_COEX_DUTY_PERIOD_US            UINT32_C(100000) /* 100 ms total TDD period */
#define TB376FC_WIFI_WMI_COEX_DUTY_BT_US                UINT32_C(20000)  /* 20 ms BT -> 80 ms WLAN */
#define TB376FC_WIFI_WMI_COEX_TIME_SHARE_WLAN_MS        UINT32_C(80)     /* 80 ms WLAN slot */
#define TB376FC_WIFI_WMI_COEX_TIME_SHARE_BT_MS          UINT32_C(20)     /* 20 ms BT slot */
#define TB376FC_WIFI_WMI_COEX_BLE_SCAN_POLICY_WLAN_PRIO UINT32_C(1)      /* 0xc01d9568 -> 0xc01d95b0 */

/* WMI_VDEV_SET_NSS_CHAIN_PARAMS_CMDID (qca_cld3_wcn7750.ko: 0x133fc0; wpss.b06: 0xc03ea760) */
#define TB376FC_WIFI_WMI_VDEV_SET_NSS_CHAIN_CMDID       UINT32_C(0x00005021)
#define TB376FC_WIFI_WMI_TAG_VDEV_SET_NSS_CHAIN         UINT16_C(0x02fb)
#define TB376FC_WIFI_WMI_VDEV_SET_NSS_CHAIN_FRAME_BYTES UINT32_C(88) /* 8 HTC + 4 CMDID + 76 TLV */

#define TB376FC_WIFI_PS_WMI_MODE_DISABLED         UINT32_C(0)
#define TB376FC_WIFI_PS_WMI_MODE_ENABLED          UINT32_C(1)

/* WMI_STA_PS_PARAM_* IDs verified in qca_cld3_wcn7750.ko */
#define TB376FC_WIFI_PS_PARAM_RX_WAKE_POLICY      UINT32_C(0)
#define TB376FC_WIFI_PS_PARAM_TX_WAKE_THRESHOLD   UINT32_C(1)
#define TB376FC_WIFI_PS_PARAM_PSPOLL_COUNT        UINT32_C(2)
#define TB376FC_WIFI_PS_PARAM_INACTIVITY_TIME     UINT32_C(3)
#define TB376FC_WIFI_PS_PARAM_UAPSD               UINT32_C(4)
#define TB376FC_WIFI_PS_PARAM_QPOWER_PS_ENABLE    UINT32_C(6)
#define TB376FC_WIFI_PS_PARAM_SPEC_WAKE_INTERVAL  UINT32_C(12)
#define TB376FC_WIFI_PS_PARAM_ITO_REPEAT_COUNT    UINT32_C(13)

#define TB376FC_WIFI_PS_RX_WAKE_DTIM_BEACON       UINT32_C(0)
#define TB376FC_WIFI_PS_DEFAULT_INACTIVITY_MS     UINT32_C(100)
#define TB376FC_WIFI_PS_EXIT_WMI_MAX_RETRIES      UINT8_C(8)

/* QMI WLFW (0x45) POWER_SAVE_REQ / SOC_WAKE_REQ (icnss2.ko + wlan_firmware_service.ko) */
#define TB376FC_WIFI_PS_QMI_TYPE_REQ              UINT8_C(0x00)
#define TB376FC_WIFI_PS_QMI_MSG_SOC_WAKE_REQ      UINT16_C(0x004f)
#define TB376FC_WIFI_PS_QMI_MSG_POWER_SAVE_REQ    UINT16_C(0x0050)
#define TB376FC_WIFI_PS_QMI_TLV_MODE              UINT8_C(0x10)
#define TB376FC_WIFI_PS_QMI_FRAME_BYTES           UINT32_C(14) /* 7 QMI hdr + 3 TLV hdr + 4 s32 */
#define TB376FC_WIFI_PS_QMI_MODE_DISABLE          INT32_C(0)
#define TB376FC_WIFI_PS_QMI_MODE_ENABLE           INT32_C(1)

/* QMI callback return codes */
#define TB376FC_WIFI_PS_QMI_RC_OK                 INT32_C(0)
#define TB376FC_WIFI_PS_QMI_RC_ASYNC_SENT         INT32_C(1)
#define TB376FC_WIFI_PS_QMI_RC_ERR                INT32_C(-1)

/* SMP2P command codes (verified in icnss2.ko: icnss_send_smp2p @ 0x4f14) */
#define TB376FC_WIFI_PS_SMP2P_CMD_ENTER_PS        UINT16_C(1) /* "wlan" */
#define TB376FC_WIFI_PS_SMP2P_CMD_EXIT_PS         UINT16_C(2) /* "wlan" */
#define TB376FC_WIFI_PS_SMP2P_CMD_WAKE            UINT16_C(4) /* "wlan_soc_wake" */
#define TB376FC_WIFI_PS_SMP2P_CMD_REL             UINT16_C(5) /* "wlan_soc_wake" */
#define TB376FC_WIFI_PS_SMP2P_CMD_ALLOW_L1        UINT16_C(6) /* "wlan_ep_power_save" */
#define TB376FC_WIFI_PS_SMP2P_CMD_PREVENT_L1      UINT16_C(7) /* "wlan_ep_power_save" */

/* FSM states */
typedef enum Tb376fcWifiPsFsmState {
    TB376FC_WIFI_PS_STATE_ACTIVE     = 0,
    TB376FC_WIFI_PS_STATE_SLEEP_WMI  = 1, /* Mode 1 (or Mode 2 fallback): WMI PS on, SoC awake */
    TB376FC_WIFI_PS_STATE_SLEEP_DEEP = 2  /* Mode 2: WMI PS + QMI 0x0050 + SMP2P released */
} Tb376fcWifiPsFsmState;

/* ========================================================================== */
/* 2. Pure-Integer Little-Endian & Boot-Arg Helpers                           */
/* ========================================================================== */

static inline void tb376fc_wifi_ps_zero(void *dst, size_t n) {
    volatile uint8_t *p = (volatile uint8_t *)dst;
    size_t i;
    for (i = 0u; i < n; ++i) {
        p[i] = 0u;
    }
}

static inline void tb376fc_wifi_ps_wr_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8u) & 0xffu);
}

static inline void tb376fc_wifi_ps_wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8u) & 0xffu);
    p[2] = (uint8_t)((v >> 16u) & 0xffu);
    p[3] = (uint8_t)((v >> 24u) & 0xffu);
}

static inline uint16_t tb376fc_wifi_ps_rd_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8u));
}

static inline uint32_t tb376fc_wifi_ps_rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8u) |
           ((uint32_t)p[2] << 16u) |
           ((uint32_t)p[3] << 24u);
}

static inline int tb376fc_wifi_ps_is_space(char c) {
    return (c == ' ' || c == '\t' || c == '\r' || c == '\n') ? 1 : 0;
}

static inline int tb376fc_wifi_ps_parse_u32_arg(
    const char *boot_args,
    const char *key,
    uint32_t *out_val) {
    size_t key_len = 0u;
    const char *p = boot_args;
    int found = 0;
    uint32_t last_val = 0u;

    if (!boot_args || !key || !key[0] || !out_val) {
        return 0;
    }
    while (key[key_len] != '\0') {
        key_len++;
    }

    while (*p != '\0') {
        while (*p != '\0' && tb376fc_wifi_ps_is_space(*p)) {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        {
            const char *tok = p;
            size_t tok_len = 0u;
            while (p[tok_len] != '\0' && !tb376fc_wifi_ps_is_space(p[tok_len])) {
                tok_len++;
            }
            p += tok_len;

            if (tok_len > key_len + 1u && tok[key_len] == '=') {
                size_t i;
                int match = 1;
                for (i = 0u; i < key_len; ++i) {
                    if (tok[i] != key[i]) {
                        match = 0;
                        break;
                    }
                }
                if (match) {
                    const char *vp = tok + key_len + 1u;
                    size_t vlen = tok_len - key_len - 1u;
                    uint32_t acc = 0u;
                    int valid = (vlen > 0u && vlen <= 10u) ? 1 : 0;
                    size_t j;
                    for (j = 0u; j < vlen && valid; ++j) {
                        const char ch = vp[j];
                        if (ch < '0' || ch > '9') {
                            valid = 0;
                            break;
                        }
                        {
                            const uint32_t d = (uint32_t)(ch - '0');
                            if (acc > (UINT32_C(0xffffffff) - d) / 10u) {
                                valid = 0;
                                break;
                            }
                            acc = acc * 10u + d;
                        }
                    }
                    if (valid) {
                        found = 1;
                        last_val = acc;
                    }
                }
            }
        }
    }

    if (found) {
        *out_val = last_val;
    }
    return found;
}

/*
 * Resolve effective Wi-Fi PS mode from boot-args:
 *   - Explicit `tb376fc-wifi-ps=0` -> 0 (kill-switch ALWAYS wins, even with tb376fc-a1-tier>=2)
 *   - Explicit `tb376fc-wifi-ps=1` -> 1 (WMI 0x9001/0x9002 + sleep poll backoff)
 *   - Explicit `tb376fc-wifi-ps=2` -> 2 (+ QMI 0x0050 + guarded SMP2P on conn=0; rings_idle gated)
 *   - Explicit `tb376fc-wifi-ps=3` (or >3 clamped to 3) -> 3 (Mode 2 + conn=1 data-idle SLEEP_WMI)
 *   - Absent `tb376fc-wifi-ps`: if `tb376fc-a1-tier >= 2` (2, 3, 4, 31, 32) -> 1 (safe Phase 2B-1),
 *     otherwise 0 (fail-closed exact behavior).
 */
static inline uint32_t tb376fc_wifi_ps_resolve_mode(
    int has_explicit_ps,
    uint32_t explicit_ps,
    uint32_t a1_tier) {
    if (has_explicit_ps) {
        if (explicit_ps == 0u) {
            return TB376FC_WIFI_PS_MODE_OFF;
        }
        if (explicit_ps >= TB376FC_WIFI_PS_MODE_CONN_WMI) {
            return TB376FC_WIFI_PS_MODE_CONN_WMI;
        }
        return (explicit_ps == TB376FC_WIFI_PS_MODE_FULL)
                   ? TB376FC_WIFI_PS_MODE_FULL
                   : TB376FC_WIFI_PS_MODE_WMI_ONLY;
    }
    if (a1_tier >= 2u) {
        return TB376FC_WIFI_PS_MODE_WMI_ONLY;
    }
    return TB376FC_WIFI_PS_MODE_OFF;
}

static inline uint32_t tb376fc_wifi_ps_parse_bootargs(const char *boot_args) {
    uint32_t ps_val = 0u;
    uint32_t tier_val = 0u;
    const int has_ps = tb376fc_wifi_ps_parse_u32_arg(boot_args, "tb376fc-wifi-ps", &ps_val);
    (void)tb376fc_wifi_ps_parse_u32_arg(boot_args, "tb376fc-a1-tier", &tier_val);
    return tb376fc_wifi_ps_resolve_mode(has_ps, ps_val, tier_val);
}

/*
 * Resolve `tb376fc-wifi-coex=0|1|2|3`:
 *   - Absent or >3: default 2 (BLE_NSS: 0x5021 2G=1x1/5G=2x2 + type=0x30 BLE_SCAN_POLICY=1; production default)
 *   - Explicit 0: opt-out kill-switch (stock 8-entry WMI 0x0002900b only)
 */
static inline uint32_t tb376fc_wifi_coex_resolve_mode(
    int has_explicit_coex,
    uint32_t explicit_coex) {
    if (!has_explicit_coex || explicit_coex > TB376FC_WIFI_COEX_MODE_DUTY_BLE_NSS) {
        return TB376FC_WIFI_COEX_MODE_DEFAULT;
    }
    return explicit_coex;
}

static inline uint32_t tb376fc_wifi_coex_parse_bootargs(const char *boot_args) {
    uint32_t coex_val = 0u;
    const int has_coex = tb376fc_wifi_ps_parse_u32_arg(boot_args, "tb376fc-wifi-coex", &coex_val);
    return tb376fc_wifi_coex_resolve_mode(has_coex, coex_val);
}

/*
 * Resolve `tb376fc-wifi-band=0|2|5`:
 *   - 0 (default/absent/other): prefer 5 GHz within +10 dB when rssi_5g >= -70 dBm
 *   - 2: lock/prefer 2.4 GHz (A/B coex stress testing on ch 1..14)
 *   - 5: lock/prefer 5 GHz
 */
static inline uint32_t tb376fc_wifi_band_resolve_mode(
    int has_explicit_band,
    uint32_t explicit_band) {
    if (!has_explicit_band) {
        return TB376FC_WIFI_BAND_PREF_AUTO_5G;
    }
    if (explicit_band == TB376FC_WIFI_BAND_PREF_2GHZ) {
        return TB376FC_WIFI_BAND_PREF_2GHZ;
    }
    if (explicit_band == TB376FC_WIFI_BAND_PREF_5GHZ) {
        return TB376FC_WIFI_BAND_PREF_5GHZ;
    }
    return TB376FC_WIFI_BAND_PREF_AUTO_5G;
}

static inline uint32_t tb376fc_wifi_band_parse_bootargs(const char *boot_args) {
    uint32_t band_val = 0u;
    const int has_band = tb376fc_wifi_ps_parse_u32_arg(boot_args, "tb376fc-wifi-band", &band_val);
    return tb376fc_wifi_band_resolve_mode(has_band, band_val);
}

/*
 * O(1)-memory dual-band AP candidate picker (pure C11, zero heap / zero static __DATA).
 * Used on SSID-only association (when no explicit BSSID was requested).
 */
typedef struct Tb376fcWifiBandPicker {
    uint32_t best_2g_idx;
    uint32_t best_5g_idx;
    int16_t  best_2g_rssi;
    int16_t  best_5g_rssi;
    uint8_t  has_2g;
    uint8_t  has_5g;
    uint8_t  pad[2];
} Tb376fcWifiBandPicker;

static inline void tb376fc_wifi_band_picker_init(Tb376fcWifiBandPicker *p) {
    if (!p) {
        return;
    }
    tb376fc_wifi_ps_zero(p, sizeof(*p));
    p->best_2g_idx = UINT32_MAX;
    p->best_5g_idx = UINT32_MAX;
    p->best_2g_rssi = INT16_C(-127);
    p->best_5g_rssi = INT16_C(-127);
}

static inline void tb376fc_wifi_band_picker_consider(
    Tb376fcWifiBandPicker *p,
    uint32_t idx,
    uint16_t freq_mhz,
    int16_t rssi_dbm) {
    if (!p) {
        return;
    }
    if (freq_mhz >= UINT16_C(5000)) {
        if (!p->has_5g || rssi_dbm > p->best_5g_rssi) {
            p->best_5g_idx = idx;
            p->best_5g_rssi = rssi_dbm;
            p->has_5g = 1u;
        }
    } else {
        if (!p->has_2g || rssi_dbm > p->best_2g_rssi) {
            p->best_2g_idx = idx;
            p->best_2g_rssi = rssi_dbm;
            p->has_2g = 1u;
        }
    }
}

static inline uint32_t tb376fc_wifi_band_picker_finish(
    const Tb376fcWifiBandPicker *p,
    uint32_t band_mode) {
    if (!p || (!p->has_2g && !p->has_5g)) {
        return UINT32_MAX;
    }
    if (p->has_2g && !p->has_5g) {
        return p->best_2g_idx;
    }
    if (!p->has_2g && p->has_5g) {
        return p->best_5g_idx;
    }
    if (band_mode == TB376FC_WIFI_BAND_PREF_2GHZ) {
        return p->best_2g_idx;
    }
    if (band_mode == TB376FC_WIFI_BAND_PREF_5GHZ) {
        return p->best_5g_idx;
    }
    if (p->best_5g_rssi >= TB376FC_WIFI_BAND_5G_MIN_RSSI_DBM &&
        ((int32_t)p->best_5g_rssi + (int32_t)TB376FC_WIFI_BAND_5G_BONUS_DBM) >=
            (int32_t)p->best_2g_rssi) {
        return p->best_5g_idx;
    }
    return (p->best_5g_rssi > p->best_2g_rssi) ? p->best_5g_idx : p->best_2g_idx;
}

static inline bool tb376fc_wifi_band_picker_needs_rescan(
    const Tb376fcWifiBandPicker *p,
    uint32_t band_mode) {
    if (!p) {
        return true;
    }
    if (!p->has_2g && !p->has_5g) {
        return true;
    }
    if (band_mode == TB376FC_WIFI_BAND_PREF_2GHZ && !p->has_2g) {
        return true;
    }
    if (band_mode == TB376FC_WIFI_BAND_PREF_5GHZ && !p->has_5g) {
        return true;
    }
    return false;
}

/*
 * Resolve `tb376fc-wifi-txstress=<0|N>`:
 *   - 0 / absent: 100% inert (production default)
 *   - >0: clamped to [1..TB376FC_WIFI_TXSTRESS_MAX_PKTS]
 */
static inline uint32_t tb376fc_wifi_txstress_resolve_count(
    int has_explicit_stress,
    uint32_t explicit_stress) {
    if (!has_explicit_stress || explicit_stress == 0u) {
        return 0u;
    }
    if (explicit_stress > TB376FC_WIFI_TXSTRESS_MAX_PKTS) {
        return TB376FC_WIFI_TXSTRESS_MAX_PKTS;
    }
    return explicit_stress;
}

static inline uint32_t tb376fc_wifi_txstress_parse_bootargs(const char *boot_args) {
    uint32_t stress_val = 0u;
    const int has_stress =
        tb376fc_wifi_ps_parse_u32_arg(boot_args, "tb376fc-wifi-txstress", &stress_val);
    return tb376fc_wifi_txstress_resolve_count(has_stress, stress_val);
}

/*
 * Remaining wait (ms) before heavy-TX stress may start so burst overlaps active bluetoothd
 * (c1a=2 / 0x2043 5% scan starts at ~116..121 s; gate at 135,000 ms avoids false pass at ~87 s).
 */
static inline uint64_t tb376fc_wifi_txstress_wait_ms(uint64_t now_ms) {
    if (now_ms >= TB376FC_WIFI_TXSTRESS_MIN_UP_MS) {
        return UINT64_C(0);
    }
    return TB376FC_WIFI_TXSTRESS_MIN_UP_MS - now_ms;
}

/*
 * Skip redundant blocking TCP :443 probe when HTTP :80 captive check already returned 200
 * (prevents 75 s S2Idle ghost TCP SYN retries when WAN :443 is filtered/blackholed).
 */
static inline bool tb376fc_wifi_probe_should_try_tcp443(uint16_t http_status) {
    return (http_status != UINT16_C(200));
}

/*
 * System sleep predicate:
 *   - S2Idle WAKING (4) is immediately treated as awake (fast screen wake!).
 *   - Otherwise asleep when display panel is OFF (0) or S2Idle is BLANKED (2) / QUIESCED (3).
 */
static inline bool tb376fc_wifi_ps_is_asleep(uint32_t panel_powered, uint32_t s2idle_state) {
    if (s2idle_state == TB376FC_WIFI_PS_S2IDLE_WAKING) {
        return false;
    }
    return (panel_powered == 0u) ||
           (s2idle_state == TB376FC_WIFI_PS_S2IDLE_BLANKED) ||
           (s2idle_state == TB376FC_WIFI_PS_S2IDLE_QUIESCED);
}

/*
 * Sleep-time passive/active RF scan suppression predicate:
 *   - When PS is active (mode != OFF) and the system is asleep, background wifid
 *     IOC_SCAN_REQ sweeps MUST NOT wake WCN7750 out of SLEEP_WMI/SLEEP_DEEP for a
 *     4.5s live RF scan (serve cached AP table / M_SCAN_DONE cleanly instead).
 *   - Kill-switch mode == OFF (0) or any awake/waking state always returns false.
 */
static inline bool tb376fc_wifi_ps_should_suppress_hw_scan(
    uint32_t ps_mode,
    uint32_t panel_powered,
    uint32_t s2idle_state) {
    return (ps_mode != TB376FC_WIFI_PS_MODE_OFF) &&
           tb376fc_wifi_ps_is_asleep(panel_powered, s2idle_state);
}

/* ========================================================================== */
/* 3. Exact WMI 0x9001/0x9002, QMI 0x0050 & SMP2P Wire Encoders               */
/* ========================================================================== */

/*
 * WMI_STA_POWERSAVE_MODE_CMDID (0x00009001)
 * Verified qca_cld3_wcn7750.ko: send_set_sta_ps_mode_cmd_tlv @ 0x138f40
 *   [0..7]   HTC header: ep, flags=0x01, payLen=16 (0x0010), seq/ctrl=0
 *   [8..11]  WMI cmd_id: 0x00009001
 *   [12..15] TLV header: (0x006c << 16) | 0x0008
 *   [16..19] vdev_id
 *   [20..23] sta_ps_mode: 0 (DISABLED) or 1 (ENABLED / AUTO_PS)
 */
static inline size_t tb376fc_wifi_ps_build_wmi_mode(
    uint8_t htc_ep,
    uint32_t vdev_id,
    uint32_t ps_mode,
    uint8_t *out_pkt,
    size_t out_cap) {
    const uint32_t norm_mode = (ps_mode != 0u) ? TB376FC_WIFI_PS_WMI_MODE_ENABLED
                                               : TB376FC_WIFI_PS_WMI_MODE_DISABLED;
    if (!out_pkt || out_cap < TB376FC_WIFI_PS_WMI_MODE_FRAME_BYTES) {
        return 0u;
    }
    tb376fc_wifi_ps_zero(out_pkt, TB376FC_WIFI_PS_WMI_MODE_FRAME_BYTES);
    out_pkt[0] = htc_ep;
    out_pkt[1] = TB376FC_WIFI_PS_HTC_FLAG_NEED_CRED_UPD;
    tb376fc_wifi_ps_wr_le16(out_pkt + 2u, 16u); /* 4B cmd_id + 12B TLV */
    tb376fc_wifi_ps_wr_le32(out_pkt + 8u, TB376FC_WIFI_PS_WMI_MODE_CMDID);
    tb376fc_wifi_ps_wr_le32(
        out_pkt + 12u,
        ((uint32_t)TB376FC_WIFI_PS_WMI_TAG_MODE << 16u) | UINT32_C(0x0008));
    tb376fc_wifi_ps_wr_le32(out_pkt + 16u, vdev_id);
    tb376fc_wifi_ps_wr_le32(out_pkt + 20u, norm_mode);
    return TB376FC_WIFI_PS_WMI_MODE_FRAME_BYTES;
}

/*
 * WMI_STA_POWERSAVE_PARAM_CMDID (0x00009002)
 * Verified qca_cld3_wcn7750.ko: send_set_sta_ps_param_cmd_tlv @ 0x1361b0
 *   [0..7]   HTC header: ep, flags=0x01, payLen=20 (0x0014), seq/ctrl=0
 *   [8..11]  WMI cmd_id: 0x00009002
 *   [12..15] TLV header: (0x006d << 16) | 0x000c
 *   [16..19] vdev_id
 *   [20..23] param (WMI_STA_PS_PARAM_*)
 *   [24..27] value
 */
static inline size_t tb376fc_wifi_ps_build_wmi_param(
    uint8_t htc_ep,
    uint32_t vdev_id,
    uint32_t param_id,
    uint32_t param_val,
    uint8_t *out_pkt,
    size_t out_cap) {
    if (!out_pkt || out_cap < TB376FC_WIFI_PS_WMI_PARAM_FRAME_BYTES) {
        return 0u;
    }
    tb376fc_wifi_ps_zero(out_pkt, TB376FC_WIFI_PS_WMI_PARAM_FRAME_BYTES);
    out_pkt[0] = htc_ep;
    out_pkt[1] = TB376FC_WIFI_PS_HTC_FLAG_NEED_CRED_UPD;
    tb376fc_wifi_ps_wr_le16(out_pkt + 2u, 20u); /* 4B cmd_id + 16B TLV */
    tb376fc_wifi_ps_wr_le32(out_pkt + 8u, TB376FC_WIFI_PS_WMI_PARAM_CMDID);
    tb376fc_wifi_ps_wr_le32(
        out_pkt + 12u,
        ((uint32_t)TB376FC_WIFI_PS_WMI_TAG_PARAM << 16u) | UINT32_C(0x000c));
    tb376fc_wifi_ps_wr_le32(out_pkt + 16u, vdev_id);
    tb376fc_wifi_ps_wr_le32(out_pkt + 20u, param_id);
    tb376fc_wifi_ps_wr_le32(out_pkt + 24u, param_val);
    return TB376FC_WIFI_PS_WMI_PARAM_FRAME_BYTES;
}

/*
 * WMI_PEER_FLUSH_TIDS_CMDID (0x00006003)
 * Verified qca_cld3_wcn7750.ko: send_peer_flush_tids_cmd_tlv @ 0x1347b8 & wma_remove_peer @ 0x3a3b48
 *   [0..7]   HTC header: ep, flags=0x01, payLen=24 (0x0018), seq/ctrl=0
 *   [8..11]  WMI cmd_id: 0x00006003
 *   [12..15] TLV header: (0x0063 << 16) | 0x0010
 *   [16..19] vdev_id
 *   [20..23] peer_macaddr.mac_addr31to0 (LE32)
 *   [24..27] peer_macaddr.mac_addr47to32 (LE16 zero-extended to LE32)
 *   [28..31] peer_tid_bitmap (stock wma_remove_peer uses 0xfffdffff)
 */
static inline size_t tb376fc_wifi_ps_build_wmi_peer_flush_tids(
    uint8_t htc_ep,
    uint32_t vdev_id,
    const uint8_t peer_mac[6],
    uint32_t peer_tid_bitmap,
    uint8_t *out_pkt,
    size_t out_cap) {
    if (!peer_mac || !out_pkt || out_cap < TB376FC_WIFI_PS_WMI_PEER_FLUSH_TIDS_FRAME_BYTES) {
        return 0u;
    }
    tb376fc_wifi_ps_zero(out_pkt, TB376FC_WIFI_PS_WMI_PEER_FLUSH_TIDS_FRAME_BYTES);
    out_pkt[0] = htc_ep;
    out_pkt[1] = TB376FC_WIFI_PS_HTC_FLAG_NEED_CRED_UPD;
    tb376fc_wifi_ps_wr_le16(out_pkt + 2u, 24u); /* 4B cmd_id + 20B TLV */
    tb376fc_wifi_ps_wr_le32(out_pkt + 8u, TB376FC_WIFI_PS_WMI_PEER_FLUSH_TIDS_CMDID);
    tb376fc_wifi_ps_wr_le32(
        out_pkt + 12u,
        ((uint32_t)TB376FC_WIFI_PS_WMI_TAG_PEER_FLUSH_TIDS << 16u) | UINT32_C(0x0010));
    tb376fc_wifi_ps_wr_le32(out_pkt + 16u, vdev_id);
    tb376fc_wifi_ps_wr_le32(out_pkt + 20u, tb376fc_wifi_ps_rd_le32(peer_mac + 0u));
    tb376fc_wifi_ps_wr_le32(out_pkt + 24u, (uint32_t)tb376fc_wifi_ps_rd_le16(peer_mac + 4u));
    tb376fc_wifi_ps_wr_le32(out_pkt + 28u, peer_tid_bitmap);
    return TB376FC_WIFI_PS_WMI_PEER_FLUSH_TIDS_FRAME_BYTES;
}

/*
 * WMI_COEX_MULTI_CONFIG_CMDID (0x0002900b) — 8 stock TB376FC WCN7750 BT-Coex params.
 * Verified byte-for-byte against qca_cld3_wcn7750.ko:
 *   hdd_send_coex_config_params @ 0x25095c & send_coex_multi_config_cmd_tlv @ 0x14086c
 * and wpss.b06 Hexagon v68 firmware:
 *   wpss.b09 @ 0xc072829c -> 0xc04071d8 -> 0xc0406f84 -> coex_cfg_apply @ 0xc01ce7d4.
 *   [0..7]     HTC header: ep, flags=0x01, payLen=300 (0x012c), seq/ctrl=0
 *   [8..11]    WMI cmd_id: 0x0002900b
 *   [12..15]   TLV header: (0x04c7 << 16) | 0x0000 (wmi_coex_multi_config_cmd_fixed_param)
 *   [16..19]   TLV header: (0x0012 << 16) | 0x0120 (ARRAY_STRUCT: 8 x 36 B = 288 B)
 *   [20..307]  8 x 36 B elements:
 *                [+0..3]   (0x020a << 16) | 0x0020 (wmi_coex_config_cmd_fixed_param)
 *                [+4..7]   vdev_id
 *                [+8..11]  coex_config_type
 *                [+12..35] config_arg1 .. config_arg6
 */
static inline size_t tb376fc_wifi_build_wmi_coex_multi_config_default(
    uint8_t htc_ep,
    uint32_t vdev_id,
    uint8_t *out_pkt,
    size_t out_cap) {
    static const uint32_t kStockCoex[8][7] = {
        { TB376FC_WIFI_WMI_COEX_TYPE_MAX_TX_PWR,       UINT32_C(100),        0u, 0u, 0u, 0u, 0u },
        { TB376FC_WIFI_WMI_COEX_TYPE_WLAN_LOW_RSSI,    UINT32_C(0xffffffb0), 0u, 0u, 0u, 0u, 0u }, /* -80 */
        { TB376FC_WIFI_WMI_COEX_TYPE_BTC_MODE,         UINT32_C(0),          0u, 0u, 0u, 0u, 0u }, /* TDD */
        { TB376FC_WIFI_WMI_COEX_TYPE_ANT_ISOLATION,    UINT32_C(25),         0u, 0u, 0u, 0u, 0u },
        { TB376FC_WIFI_WMI_COEX_TYPE_BT_LOW_RSSI,      UINT32_C(0xffffffbf), 0u, 0u, 0u, 0u, 0u }, /* -65 */
        { TB376FC_WIFI_WMI_COEX_TYPE_BT_INTERFERENCE,
          UINT32_C(0xffffffe7), UINT32_C(0xffffffeb), UINT32_C(0xffffffec), /* -25, -21, -20 */
          UINT32_C(0xfffffff0), UINT32_C(0xfffffff1), UINT32_C(0xfffffff5)  /* -16, -15, -11 */ },
        { TB376FC_WIFI_WMI_COEX_TYPE_SCO_WLAN_2G_SCAN, UINT32_C(1),          0u, 0u, 0u, 0u, 0u },
        { TB376FC_WIFI_WMI_COEX_TYPE_BLE_SCAN_POLICY,  UINT32_C(0),          0u, 0u, 0u, 0u, 0u }
    };
    size_t i;
    size_t j;
    if (!out_pkt || out_cap < TB376FC_WIFI_WMI_COEX_MULTI_FRAME_BYTES) {
        return 0u;
    }
    tb376fc_wifi_ps_zero(out_pkt, TB376FC_WIFI_WMI_COEX_MULTI_FRAME_BYTES);
    out_pkt[0] = htc_ep;
    out_pkt[1] = TB376FC_WIFI_PS_HTC_FLAG_NEED_CRED_UPD;
    tb376fc_wifi_ps_wr_le16(out_pkt + 2u, UINT16_C(300)); /* 4B cmd_id + 8B hdrs + 288B array */
    tb376fc_wifi_ps_wr_le32(out_pkt + 8u, TB376FC_WIFI_WMI_COEX_MULTI_CONFIG_CMDID);
    tb376fc_wifi_ps_wr_le32(
        out_pkt + 12u,
        ((uint32_t)TB376FC_WIFI_WMI_TAG_COEX_MULTI_CONFIG << 16u) | UINT32_C(0x0000));
    tb376fc_wifi_ps_wr_le32(
        out_pkt + 16u,
        ((uint32_t)TB376FC_WIFI_WMI_TAG_ARRAY_STRUCT << 16u) |
            (TB376FC_WIFI_WMI_COEX_DEFAULT_COUNT * TB376FC_WIFI_WMI_COEX_CONFIG_ELEM_BYTES));
    for (i = 0u; i < TB376FC_WIFI_WMI_COEX_DEFAULT_COUNT; ++i) {
        uint8_t *elem = out_pkt + 20u + i * TB376FC_WIFI_WMI_COEX_CONFIG_ELEM_BYTES;
        tb376fc_wifi_ps_wr_le32(
            elem + 0u,
            ((uint32_t)TB376FC_WIFI_WMI_TAG_COEX_CONFIG << 16u) | UINT32_C(0x0020));
        tb376fc_wifi_ps_wr_le32(elem + 4u, vdev_id);
        for (j = 0u; j < 7u; ++j) {
            tb376fc_wifi_ps_wr_le32(elem + 8u + j * 4u, kStockCoex[i][j]);
        }
    }
    return TB376FC_WIFI_WMI_COEX_MULTI_FRAME_BYTES;
}

/*
 * WMI_COEX_CONFIG_CMDID (0x00029003) — single BT-Coex config command.
 * Verified byte-for-byte against qca_cld3_wcn7750.ko: send_coex_config_cmd_tlv @ 0x14075c
 * and wpss.b06 @ 0xc0406f7c..0xc0407068:
 *   - type=48 (0x30), arg1=1: BLE_SCAN_POLICY (0xc01ce8f4 -> memb(gp[0x530]+0x8e)=1 -> 0xc01d95b0)
 *   - type=14 (0x0e), arg1=period_us, arg2=bt_dur_us: BTC_DUTY_CYCLE (0xc01ce6d8 -> 0xc01d659c)
 *   - type=23 (0x17), arg1=wlan_ms, arg2=bt_ms: TIME_SHARE (0xc01ce818 -> 0xc01d63a0, RSSI <= -52 dBm)
 *   [0..7]   HTC header: ep, flags=0x01, payLen=40 (0x0028), seq/ctrl=0
 *   [8..11]  WMI cmd_id: 0x00029003
 *   [12..15] TLV header: (0x020a << 16) | 0x0020 (wmi_coex_config_cmd_fixed_param, 32 B)
 *   [16..19] vdev_id
 *   [20..23] coex_config_type
 *   [24..27] config_arg1
 *   [28..31] config_arg2
 *   [32..47] config_arg3..config_arg6 (0)
 */
static inline size_t tb376fc_wifi_build_wmi_coex_config_cmd(
    uint8_t htc_ep,
    uint32_t vdev_id,
    uint32_t coex_type,
    uint32_t arg1,
    uint32_t arg2,
    uint8_t *out_pkt,
    size_t out_cap) {
    if (!out_pkt || out_cap < TB376FC_WIFI_WMI_COEX_CONFIG_FRAME_BYTES) {
        return 0u;
    }
    tb376fc_wifi_ps_zero(out_pkt, TB376FC_WIFI_WMI_COEX_CONFIG_FRAME_BYTES);
    out_pkt[0] = htc_ep;
    out_pkt[1] = TB376FC_WIFI_PS_HTC_FLAG_NEED_CRED_UPD;
    tb376fc_wifi_ps_wr_le16(out_pkt + 2u, UINT16_C(40)); /* 4B cmd_id + 36B TLV */
    tb376fc_wifi_ps_wr_le32(out_pkt + 8u, TB376FC_WIFI_WMI_COEX_CONFIG_CMDID);
    tb376fc_wifi_ps_wr_le32(
        out_pkt + 12u,
        ((uint32_t)TB376FC_WIFI_WMI_TAG_COEX_CONFIG << 16u) | UINT32_C(0x0020));
    tb376fc_wifi_ps_wr_le32(out_pkt + 16u, vdev_id);
    tb376fc_wifi_ps_wr_le32(out_pkt + 20u, coex_type);
    tb376fc_wifi_ps_wr_le32(out_pkt + 24u, arg1);
    tb376fc_wifi_ps_wr_le32(out_pkt + 28u, arg2);
    return TB376FC_WIFI_WMI_COEX_CONFIG_FRAME_BYTES;
}

/*
 * WMI_VDEV_SET_NSS_CHAIN_PARAMS_CMDID (0x00005021) — 2G 1x1 / 5G 2x2 chain parity.
 * Verified byte-for-byte against qca_cld3_wcn7750.ko:
 *   send_vdev_nss_chain_params_cmd_tlv @ 0x133fc0, sme_populate_nss_chain_params @ 0x3670d0,
 *   wma_vdev_pre_start @ 0x3a6f34, and wpss.b06 @ 0xc03ea760..0xc03ea954:
 *   [0..7]   HTC header: ep, flags=0x01, payLen=80 (0x0050), seq/ctrl=0
 *   [8..11]  WMI cmd_id: 0x00005021
 *   [12..15] TLV header: (0x02fb << 16) | 0x0048 (72 B = 18 x u32)
 *   [16..19] vdev_id
 *   [20..43] 2G: num_tx_chains=1, num_rx_chains=1, tx_nss=1, rx_nss=1, 11b_tx=1, 11g_tx=1
 *   [44..63] 5G: num_tx_chains=2, num_rx_chains=2, tx_nss=2, rx_nss=2, 11a_tx=2
 *   [64..79] disable_rx/tx_mrc_2g/5g = 0
 *   [80..83] restart_needed = 0 (sent pre-WMI_VDEV_START)
 *   [84..87] reason = 0 (WPSS defaults 0 -> 5)
 */
static inline size_t tb376fc_wifi_build_wmi_vdev_nss_chain_params_2g1x1(
    uint8_t htc_ep,
    uint32_t vdev_id,
    uint8_t *out_pkt,
    size_t out_cap) {
    if (!out_pkt || out_cap < TB376FC_WIFI_WMI_VDEV_SET_NSS_CHAIN_FRAME_BYTES) {
        return 0u;
    }
    tb376fc_wifi_ps_zero(out_pkt, TB376FC_WIFI_WMI_VDEV_SET_NSS_CHAIN_FRAME_BYTES);
    out_pkt[0] = htc_ep;
    out_pkt[1] = TB376FC_WIFI_PS_HTC_FLAG_NEED_CRED_UPD;
    tb376fc_wifi_ps_wr_le16(out_pkt + 2u, UINT16_C(80)); /* 4B cmd_id + 76B TLV */
    tb376fc_wifi_ps_wr_le32(out_pkt + 8u, TB376FC_WIFI_WMI_VDEV_SET_NSS_CHAIN_CMDID);
    tb376fc_wifi_ps_wr_le32(
        out_pkt + 12u,
        ((uint32_t)TB376FC_WIFI_WMI_TAG_VDEV_SET_NSS_CHAIN << 16u) | UINT32_C(0x0048));
    tb376fc_wifi_ps_wr_le32(out_pkt + 16u, vdev_id);
    tb376fc_wifi_ps_wr_le32(out_pkt + 20u, UINT32_C(1)); /* num_tx_chains_2g */
    tb376fc_wifi_ps_wr_le32(out_pkt + 24u, UINT32_C(1)); /* num_rx_chains_2g */
    tb376fc_wifi_ps_wr_le32(out_pkt + 28u, UINT32_C(1)); /* tx_nss_2g */
    tb376fc_wifi_ps_wr_le32(out_pkt + 32u, UINT32_C(1)); /* rx_nss_2g */
    tb376fc_wifi_ps_wr_le32(out_pkt + 36u, UINT32_C(1)); /* num_tx_chains_11b */
    tb376fc_wifi_ps_wr_le32(out_pkt + 40u, UINT32_C(1)); /* num_tx_chains_11g */
    tb376fc_wifi_ps_wr_le32(out_pkt + 44u, UINT32_C(2)); /* num_tx_chains_5g */
    tb376fc_wifi_ps_wr_le32(out_pkt + 48u, UINT32_C(2)); /* num_rx_chains_5g */
    tb376fc_wifi_ps_wr_le32(out_pkt + 52u, UINT32_C(2)); /* tx_nss_5g */
    tb376fc_wifi_ps_wr_le32(out_pkt + 56u, UINT32_C(2)); /* rx_nss_5g */
    tb376fc_wifi_ps_wr_le32(out_pkt + 60u, UINT32_C(2)); /* num_tx_chains_11a */
    /* [64..87] disable_*_mrc_* = 0, restart_needed = 0, reason = 0 (already zeroed) */
    return TB376FC_WIFI_WMI_VDEV_SET_NSS_CHAIN_FRAME_BYTES;
}

typedef struct Tb376fcWifiPsWmiPeerDeleteResp {
    uint32_t vdev_id;
    uint32_t status;
    uint8_t  peer_mac[6];
    uint8_t  pad[2];
} Tb376fcWifiPsWmiPeerDeleteResp;

/*
 * WMI_PEER_DELETE_RESP_EVENTID (0x00006007)
 * Verified wpss.b06 @ 0xc0382a78..0xc0382ae4 (wlan_peer_ext.c:809):
 *   20 B TLV: TAG 0x01c3 len 0x0010, [+4]=vdev_id, [+8]=mac31to0, [+12]=mac47to32, [+16]=status
 */
static inline bool tb376fc_wifi_ps_parse_wmi_peer_delete_resp(
    const uint8_t *htc_pkt,
    size_t htc_len,
    Tb376fcWifiPsWmiPeerDeleteResp *out_resp) {
    uint16_t pay_len;
    const uint8_t *tlvs;
    size_t tlv_len;
    uint32_t evt_id;
    uint32_t hdr;
    uint16_t tag;
    uint16_t len;
    uint32_t m0;
    uint32_t m1;

    if (!htc_pkt || !out_resp || htc_len < 12u) {
        return false;
    }
    pay_len = tb376fc_wifi_ps_rd_le16(htc_pkt + 2u);
    if (8u + (size_t)pay_len > htc_len) {
        return false;
    }
    if ((htc_pkt[1] & 0x02u) != 0u) {
        const uint8_t trailer = htc_pkt[4];
        if (trailer > pay_len) {
            return false;
        }
        pay_len = (uint16_t)(pay_len - trailer);
    }
    if (pay_len < 24u) {
        return false;
    }
    evt_id = tb376fc_wifi_ps_rd_le32(htc_pkt + 8u) & UINT32_C(0x00ffffff);
    if (evt_id != TB376FC_WIFI_PS_WMI_PEER_DELETE_RESP_EVENTID) {
        return false;
    }
    tlvs = htc_pkt + 12u;
    tlv_len = (size_t)(pay_len - 4u);
    hdr = tb376fc_wifi_ps_rd_le32(tlvs);
    tag = (uint16_t)((hdr >> 16u) & 0xffffu);
    len = (uint16_t)(hdr & 0xffffu);
    if (tag != TB376FC_WIFI_PS_WMI_TAG_PEER_DELETE_RESP ||
        len < 0x10u ||
        4u + (size_t)len > tlv_len) {
        return false;
    }
    tb376fc_wifi_ps_zero(out_resp, sizeof(*out_resp));
    out_resp->vdev_id = tb376fc_wifi_ps_rd_le32(tlvs + 4u);
    m0 = tb376fc_wifi_ps_rd_le32(tlvs + 8u);
    m1 = tb376fc_wifi_ps_rd_le32(tlvs + 12u);
    out_resp->peer_mac[0] = (uint8_t)(m0 & 0xffu);
    out_resp->peer_mac[1] = (uint8_t)((m0 >> 8u) & 0xffu);
    out_resp->peer_mac[2] = (uint8_t)((m0 >> 16u) & 0xffu);
    out_resp->peer_mac[3] = (uint8_t)((m0 >> 24u) & 0xffu);
    out_resp->peer_mac[4] = (uint8_t)(m1 & 0xffu);
    out_resp->peer_mac[5] = (uint8_t)((m1 >> 8u) & 0xffu);
    out_resp->status = tb376fc_wifi_ps_rd_le32(tlvs + 16u);
    return true;
}

typedef struct Tb376fcWifiBmissState {
    uint64_t first_ms;
    uint64_t last_rx_frames;
    uint8_t  streak;
    uint8_t  pad[7];
} Tb376fcWifiBmissState;

static inline void tb376fc_wifi_ps_bmiss_init(Tb376fcWifiBmissState *st) {
    if (!st) {
        return;
    }
    tb376fc_wifi_ps_zero(st, sizeof(*st));
}

/*
 * WMI_ROAM_EVENTID (0x0000b001)
 * Live-captured WCN7750 wire layout (40 B total, pay_len=32 B, TLV TAG 0x0030 len 0x0018):
 *   [0..7]   HTC hdr (ep=2, flags, pay_len=0x0020; optional trailer if flags & 0x02)
 *   [8..11]  WMI Event ID = 0x0000b001
 *   [12..15] TLV hdr = 0x00300018 (tag=0x0030, len=0x0018 = 24 B = 6 x u32)
 *   [16..19] (tlvs+4)  vdev_id
 *   [20..23] (tlvs+8)  reason (1=BETTER_AP, 2=BMISS, 3=LOW_RSSI, 4=SUITABLE_AP, 5=HO_FAILED, 7=DEAUTH)
 *   [24..27] (tlvs+12) rssi (s32)
 *   [28..31] (tlvs+16) notif (5=WMI_ROAM_NOTIF_DISCONNECT; present when TLV len >= 0x10)
 *   [32..39] (tlvs+20..24) notif_params, notif_params1
 */
static inline bool tb376fc_wifi_ps_parse_wmi_roam_event(
    const uint8_t *htc_pkt,
    size_t htc_len,
    uint32_t *out_vdev_id,
    uint32_t *out_reason,
    int32_t *out_rssi,
    uint32_t *out_notif) {
    uint16_t pay_len;
    const uint8_t *tlvs;
    size_t tlv_len;
    uint32_t evt_id;
    uint32_t hdr;
    uint16_t tag;
    uint16_t len;
    uint32_t vdev_id;
    uint32_t reason;
    int32_t rssi;
    uint32_t notif;

    if (!htc_pkt || htc_len < 12u) {
        return false;
    }
    pay_len = tb376fc_wifi_ps_rd_le16(htc_pkt + 2u);
    if (8u + (size_t)pay_len > htc_len) {
        return false;
    }
    if ((htc_pkt[1] & 0x02u) != 0u) {
        const uint8_t trailer = htc_pkt[4];
        if (trailer > pay_len) {
            return false;
        }
        pay_len = (uint16_t)(pay_len - trailer);
    }
    if (pay_len < 20u) {
        return false;
    }
    evt_id = tb376fc_wifi_ps_rd_le32(htc_pkt + 8u) & UINT32_C(0x00ffffff);
    if (evt_id != TB376FC_WMI_ROAM_EVENTID) {
        return false;
    }
    tlvs = htc_pkt + 12u;
    tlv_len = (size_t)(pay_len - 4u);
    hdr = tb376fc_wifi_ps_rd_le32(tlvs);
    tag = (uint16_t)((hdr >> 16u) & 0xffffu);
    len = (uint16_t)(hdr & 0xffffu);
    if (tag != TB376FC_WMI_TLV_TAG_ROAM_EVENT ||
        len < 0x0cu ||
        4u + (size_t)len > tlv_len) {
        return false;
    }
    vdev_id = tb376fc_wifi_ps_rd_le32(tlvs + 4u);
    reason = tb376fc_wifi_ps_rd_le32(tlvs + 8u);
    rssi = (int32_t)tb376fc_wifi_ps_rd_le32(tlvs + 12u);
    notif = (len >= 0x10u) ? tb376fc_wifi_ps_rd_le32(tlvs + 16u) : UINT32_C(0);
    if (out_vdev_id) {
        *out_vdev_id = vdev_id;
    }
    if (out_reason) {
        *out_reason = reason;
    }
    if (out_rssi) {
        *out_rssi = rssi;
    }
    if (out_notif) {
        *out_notif = notif;
    }
    return true;
}

/*
 * Debounce WMI_ROAM_EVENTID (0xb001) silent disconnects:
 *   - Immediate disconnect on reason == 7 (DEAUTH) or notif == 5 (DISCONNECT).
 *   - On reason == 2 (BMISS): require 2 consecutive BMISS events within 30 s with
 *     unchanged rx_frames so a single RF fade, 2.4G BT coex burst, or wifi-ps=3
 *     DTIM wake jitter can never spuriously drop a live link.
 *   - Other roam hints (BETTER_AP/LOW_RSSI/SUITABLE_AP/HO_FAILED) return false
 *     without modifying streak state.
 */
static inline bool tb376fc_wifi_ps_bmiss_should_disconnect(
    Tb376fcWifiBmissState *st,
    uint32_t reason,
    uint32_t notif,
    uint64_t now_ms,
    uint64_t rx_frames) {
    if (!st) {
        return false;
    }
    if (reason == TB376FC_WMI_ROAM_REASON_DEAUTH ||
        notif == TB376FC_WMI_ROAM_NOTIF_DISCONNECT) {
        st->streak = TB376FC_WIFI_BMISS_STREAK_THRESH;
        st->first_ms = now_ms;
        st->last_rx_frames = rx_frames;
        return true;
    }
    if (reason != TB376FC_WMI_ROAM_REASON_BMISS) {
        return false;
    }
    if (st->streak == 0u ||
        rx_frames != st->last_rx_frames ||
        now_ms < st->first_ms ||
        (now_ms - st->first_ms) > TB376FC_WIFI_BMISS_WINDOW_MS) {
        st->streak = UINT8_C(1);
        st->first_ms = now_ms;
        st->last_rx_frames = rx_frames;
        return false;
    }
    if (st->streak < UINT8_C(255)) {
        st->streak = (uint8_t)(st->streak + 1u);
    }
    return (st->streak >= TB376FC_WIFI_BMISS_STREAK_THRESH);
}

typedef struct Tb376fcWifiTeardownPlan {
    bool     send_ota_deauth;
    bool     evict_scan_bssid;
    bool     post_deauth_event;
    uint8_t  pad;
    uint32_t link_down_reason;
} Tb376fcWifiTeardownPlan;

static inline void tb376fc_wifi_ps_plan_teardown(
    bool was_connected,
    bool peer_created,
    bool wpss_fatal,
    bool ap_initiated_deauth,
    uint16_t rx_deauth_reason,
    bool bmiss_triggered,
    Tb376fcWifiTeardownPlan *out_plan) {
    if (!out_plan) {
        return;
    }
    tb376fc_wifi_ps_zero(out_plan, sizeof(*out_plan));
    out_plan->send_ota_deauth =
        was_connected && !ap_initiated_deauth && !bmiss_triggered &&
        peer_created && !wpss_fatal;
    out_plan->evict_scan_bssid = bmiss_triggered && !ap_initiated_deauth;
    out_plan->post_deauth_event = ap_initiated_deauth;
    if (ap_initiated_deauth) {
        out_plan->link_down_reason =
            (rx_deauth_reason != 0u) ? (uint32_t)rx_deauth_reason : UINT32_C(3);
    } else if (bmiss_triggered) {
        out_plan->link_down_reason = TB376FC_WIFI_REASON_INACTIVITY;
    } else {
        out_plan->link_down_reason = UINT32_C(3);
    }
}

/*
 * Evict every entry matching target_bssid from a contiguous scan-entry array,
 * compacting survivors in-order and zeroing vacated tail slots (0 libc builtins).
 */
static inline uint32_t tb376fc_wifi_ps_scan_evict_bssid(
    void *entries,
    uint32_t *io_count,
    uint32_t max_count,
    size_t entry_size,
    size_t bssid_off,
    const uint8_t target_bssid[6]) {
    uint8_t *base = (uint8_t *)entries;
    uint32_t count;
    uint32_t read_i;
    uint32_t write_i = 0u;
    uint32_t evicted = 0u;
    uint32_t mac_nz;

    if (!base || !io_count || !target_bssid ||
        entry_size < 6u || bssid_off > entry_size - 6u) {
        return 0u;
    }
    mac_nz = (uint32_t)target_bssid[0] | (uint32_t)target_bssid[1] |
             (uint32_t)target_bssid[2] | (uint32_t)target_bssid[3] |
             (uint32_t)target_bssid[4] | (uint32_t)target_bssid[5];
    if (mac_nz == 0u) {
        return 0u;
    }
    count = (*io_count <= max_count) ? *io_count : max_count;
    for (read_i = 0u; read_i < count; ++read_i) {
        const uint8_t *src = base + ((size_t)read_i * entry_size);
        const uint8_t *sb = src + bssid_off;
        uint32_t diff = 0u;
        size_t j;
        for (j = 0u; j < 6u; ++j) {
            diff |= (uint32_t)(sb[j] ^ target_bssid[j]);
        }
        if (diff == 0u) {
            evicted += 1u;
            continue;
        }
        if (write_i != read_i) {
            volatile uint8_t *dst = (volatile uint8_t *)(base + ((size_t)write_i * entry_size));
            size_t k;
            for (k = 0u; k < entry_size; ++k) {
                dst[k] = src[k];
            }
        }
        write_i += 1u;
    }
    if (evicted > 0u) {
        tb376fc_wifi_ps_zero(
            base + ((size_t)write_i * entry_size),
            (size_t)(count - write_i) * entry_size);
        *io_count = write_i;
    }
    return evicted;
}

/*
 * QMI_WLFW_POWER_SAVE_REQ_V01 (0x0050)
 * Verified icnss2.ko: wlfw_power_save_send_msg @ 0x11244
 *   & wlan_firmware_service.ko: wlfw_power_save_req_msg_v01_ei @ 0x56a0
 *   [0]      QMI type = 0x00 (REQ)
 *   [1..2]   txn_id (LE16)
 *   [3..4]   msg_id = 0x0050 (LE16)
 *   [5..6]   body_len = 0x0007 (LE16)
 *   [7]      TLV tag = 0x10 (mode, optional)
 *   [8..9]   TLV len = 0x0004 (LE16)
 *   [10..13] mode (LE32 signed enum: 0=DISABLE, 1=ENABLE)
 */
static inline int tb376fc_wifi_ps_encode_qmi_power_save(
    uint16_t txn_id,
    int32_t ps_mode,
    uint8_t *out_qmi,
    size_t out_cap,
    size_t *out_len) {
    if (out_len) {
        *out_len = 0u;
    }
    if (!out_qmi || !out_len) {
        return -1;
    }
    if (ps_mode != TB376FC_WIFI_PS_QMI_MODE_DISABLE &&
        ps_mode != TB376FC_WIFI_PS_QMI_MODE_ENABLE) {
        return -1;
    }
    if (out_cap < TB376FC_WIFI_PS_QMI_FRAME_BYTES) {
        return -18; /* NO_SPACE */
    }
    out_qmi[0] = TB376FC_WIFI_PS_QMI_TYPE_REQ;
    tb376fc_wifi_ps_wr_le16(out_qmi + 1u, txn_id);
    tb376fc_wifi_ps_wr_le16(out_qmi + 3u, TB376FC_WIFI_PS_QMI_MSG_POWER_SAVE_REQ);
    tb376fc_wifi_ps_wr_le16(out_qmi + 5u, 7u);
    out_qmi[7] = TB376FC_WIFI_PS_QMI_TLV_MODE;
    tb376fc_wifi_ps_wr_le16(out_qmi + 8u, 4u);
    tb376fc_wifi_ps_wr_le32(out_qmi + 10u, (uint32_t)ps_mode);
    *out_len = TB376FC_WIFI_PS_QMI_FRAME_BYTES;
    return 0;
}

static inline uint16_t tb376fc_wifi_ps_next_smp2p_seq(uint16_t cur_seq) {
    const uint16_t next = (uint16_t)(cur_seq + 1u);
    return (next == 0u) ? UINT16_C(1) : next;
}

static inline uint32_t tb376fc_wifi_ps_encode_smp2p_word(uint16_t seq, uint16_t cmd) {
    return (((uint32_t)seq) << 16u) | (uint32_t)cmd;
}

/* ========================================================================== */
/* 4. Guarded Power-Save State Machine & Mandatory ensureSocAwake() Wrapper   */
/* ========================================================================== */

typedef struct Tb376fcWifiPsState {
    uint32_t mode;                  /* 0=OFF, 1=WMI+backoff, 2=+QMI+SMP2P */
    uint32_t fsm_state;             /* Tb376fcWifiPsFsmState */
    uint64_t sleep_since_ms;        /* Continuous asleep+idle start timestamp */
    uint64_t deep_idle_since_ms;    /* Mode 2 re-entry idle timestamp after bg pkt */
    uint16_t smp2p_seq;             /* Monotonic 1..0xffff wlan_soc_wake seq */
    uint8_t  soc_awake;             /* 1=SMP2P awake (BAR safe), 0=SMP2P released */
    uint8_t  wmi_ps_active;         /* 1=WMI 0x9001 mode=1 sent */
    uint8_t  imps_sleep_active;     /* 1=IDLE_PS=1 sent while unassociated */
    uint8_t  qmi_ps_active;         /* 1=QMI 0x0050 mode=1 sent */
    uint8_t  smp2p_fallback;        /* 1=SMP2P release disabled after timeout/err */
    uint8_t  wpss_fatal;            /* 1=WPSS fatal observed -> block BAR wake */
    uint8_t  wmi_exit_retries;      /* Consecutive failed WMI PS exit attempts */
    uint8_t  ps_pad;
    uint32_t sleep_enter_count;
    uint32_t deep_sleep_count;
    uint32_t wake_count;
    uint32_t soc_wake_count;
    uint32_t bg_wake_count;
    uint32_t smp2p_rel_fail_count;
    uint32_t wmi_enter_fail_count;
    uint32_t wmi_exit_retry_count;
    uint32_t bar_guard_fast_hits;
    uint32_t bar_guard_wake_hits;
    uint32_t bar_guard_blocked;
    uint32_t bar_access_count;
    uint32_t sleep_scan_suppressed;
} Tb376fcWifiPsState;

typedef struct Tb376fcWifiPsInput {
    uint64_t now_ms;
    uint32_t panel_powered;         /* tb376fc_display_panel_powered (0 or 1) */
    uint32_t s2idle_state;          /* tb376fc_s2idle_current_state (0..4) */
    bool     connected;
    bool     authorized;
    bool     dhcp_logged;
    bool     rings_idle;            /* Zero pending shadow RX/TX/CE2/in-flight work */
    bool     data_idle;             /* Mode 3 conn=1 TX/RX data quiescence (ignores CE2 beacons) */
    bool     pending_cmd;           /* Pending scan / assoc / disassoc / kctl */
    bool     wpss_fatal;
} Tb376fcWifiPsInput;

/* Pure-integer TX/RX data quiescence tracker for Mode 3 (conn=1 SLEEP_WMI) */
typedef struct Tb376fcWifiPsDataTracker {
    uint64_t last_tx_submitted;
    uint64_t last_tx_active_ms;
    uint64_t last_rx_frames;
    uint64_t rx_win_start_ms;
    uint64_t rx_win_count;
    uint64_t rx_burst_until_ms;
} Tb376fcWifiPsDataTracker;

static inline void tb376fc_wifi_ps_data_tracker_init(Tb376fcWifiPsDataTracker *tr) {
    if (!tr) {
        return;
    }
    tb376fc_wifi_ps_zero(tr, sizeof(*tr));
}

/*
 * Evaluate TX/RX data quiescence for Mode 3 (tb376fc-wifi-ps=3) conn=1 SLEEP_WMI entry:
 *   - Blocks whenever initial scan is incomplete, TX queue/in-flight/WBM2SW0 is non-empty,
 *     any TX frame was submitted within the last 500 ms, or an active RX burst (>=4 frames
 *     within 500 ms) occurred.
 *   - Ignores CE2 100 TU AP beacons and sparse idle LAN ARP/mDNS broadcasts (<=3 pkts/500ms)
 *     so WMI 0x9001 AUTO_PS + 50 ms poll backoff engages cleanly during conn=1 S2Idle.
 */
static inline bool tb376fc_wifi_ps_data_tracker_step(
    Tb376fcWifiPsDataTracker *tr,
    uint64_t now_ms,
    bool scan_completed,
    bool tx_queue_pending,
    uint64_t tx_submitted,
    uint64_t tx_completed,
    bool wbm2sw0_pending,
    uint64_t rx_frames) {
    const uint64_t ts = (now_ms == 0ull) ? 1ull : now_ms;
    if (!tr) {
        return false;
    }
    if (tx_submitted != tr->last_tx_submitted) {
        tr->last_tx_submitted = tx_submitted;
        tr->last_tx_active_ms = ts;
    }
    if (tr->rx_win_start_ms == 0ull) {
        /* Seed baseline on first sample so pre-existing rx_frames history is not a burst */
        tr->last_rx_frames = rx_frames;
        tr->rx_win_start_ms = ts;
        tr->rx_win_count = 0ull;
    } else if (rx_frames < tr->last_rx_frames) {
        /* Counter reset (e.g. re-init): re-baseline cleanly */
        tr->last_rx_frames = rx_frames;
        tr->rx_win_start_ms = ts;
        tr->rx_win_count = 0ull;
    } else if (rx_frames > tr->last_rx_frames) {
        const uint64_t step_delta = rx_frames - tr->last_rx_frames;
        tr->last_rx_frames = rx_frames;
        if (ts < tr->rx_win_start_ms ||
            (ts - tr->rx_win_start_ms) >= TB376FC_WIFI_PS_DATA_QUIESCE_MS) {
            tr->rx_win_start_ms = ts;
            tr->rx_win_count = step_delta;
        } else {
            tr->rx_win_count += step_delta;
        }
        if (tr->rx_win_count >= TB376FC_WIFI_PS_DATA_RX_BURST_PKTS) {
            tr->rx_burst_until_ms = ts + TB376FC_WIFI_PS_DATA_QUIESCE_MS;
            tr->rx_win_start_ms = ts;
            tr->rx_win_count = 0ull;
        }
    }
    if (!scan_completed || tx_queue_pending || tx_submitted > tx_completed || wbm2sw0_pending) {
        tr->last_tx_active_ms = ts;
        return false;
    }
    if (tr->last_tx_active_ms != 0ull &&
        (ts < tr->last_tx_active_ms ||
         (ts - tr->last_tx_active_ms) < TB376FC_WIFI_PS_DATA_QUIESCE_MS)) {
        return false;
    }
    if (tr->rx_burst_until_ms != 0ull && ts < tr->rx_burst_until_ms) {
        return false;
    }
    return true;
}

/* Lock-free PWR1 telemetry predicate backing extern "C" tb376fc_wifi_get_ps_active() */
static inline uint32_t tb376fc_wifi_ps_is_active_state(
    uint32_t armed,
    uint32_t fsm_state,
    uint8_t wmi_ps_active,
    uint8_t imps_sleep_active,
    uint8_t qmi_ps_active,
    uint8_t soc_awake) {
    if (armed == 0u) {
        return 0u;
    }
    return (fsm_state != (uint32_t)TB376FC_WIFI_PS_STATE_ACTIVE ||
            wmi_ps_active != 0u ||
            imps_sleep_active != 0u ||
            qmi_ps_active != 0u ||
            soc_awake == 0u)
               ? UINT32_C(1)
               : UINT32_C(0);
}

typedef struct Tb376fcWifiPsOps {
    void *ctx;
    bool     (*send_wmi_ps_param)(void *ctx, uint32_t vdev_id, uint32_t param_id, uint32_t param_val);
    bool     (*send_wmi_ps_mode)(void *ctx, uint32_t vdev_id, uint32_t ps_mode);
    bool     (*send_wmi_idle_ps)(void *ctx, uint32_t enable);
    int32_t  (*send_qmi_power_save)(void *ctx, int32_t ps_mode);
    bool     (*smp2p_soc_wake)(void *ctx, uint16_t seq);
    bool     (*smp2p_soc_release)(void *ctx, uint16_t seq);
    bool     (*qmi_soc_wake_fallback)(void *ctx);
    uint32_t (*bar_raw_rd32)(void *ctx, uint32_t off);
    void     (*bar_raw_wr32)(void *ctx, uint32_t off, uint32_t val);
} Tb376fcWifiPsOps;

static inline void tb376fc_wifi_ps_init(
    Tb376fcWifiPsState *st,
    uint32_t mode,
    uint16_t initial_smp2p_seq) {
    if (!st) {
        return;
    }
    tb376fc_wifi_ps_zero(st, sizeof(*st));
    st->mode = (mode >= TB376FC_WIFI_PS_MODE_CONN_WMI)
                   ? TB376FC_WIFI_PS_MODE_CONN_WMI
                   : mode;
    st->fsm_state = (uint32_t)TB376FC_WIFI_PS_STATE_ACTIVE;
    st->smp2p_seq = (initial_smp2p_seq == 0u) ? UINT16_C(1) : initial_smp2p_seq;
    st->soc_awake = 1u; /* Datapath starts after assertWcnSocWake() */
}

/*
 * Mandatory ensureSocAwake() guard:
 *   MUST be invoked before ANY 0x41e00000 BAR register read or write!
 *   - Fast path: if soc_awake == 1, returns true immediately.
 *   - Slow path: if soc_awake == 0, re-asserts SMP2P wlan_soc_wake CMD_WAKE (4)
 *     (and falls back to QMI 0x004f val=0 if SMP2P ACK times out).
 *   - Hard fail-closed: if wpss_fatal == 1 or wake fails, returns false so the
 *     caller MUST refuse the BAR MMIO access (0 PCIe/SNOC bus faults possible!).
 */
static inline bool tb376fc_wifi_ps_ensure_soc_awake(
    Tb376fcWifiPsState *st,
    const Tb376fcWifiPsOps *ops) {
    if (!st) {
        return false;
    }
    if (st->wpss_fatal != 0u) {
        st->bar_guard_blocked += 1u;
        return false;
    }
    if (st->soc_awake != 0u) {
        st->bar_guard_fast_hits += 1u;
        return true;
    }
    if (!ops) {
        st->bar_guard_blocked += 1u;
        return false;
    }
    st->bar_guard_wake_hits += 1u;
    {
        const uint16_t seq = tb376fc_wifi_ps_next_smp2p_seq(st->smp2p_seq);
        bool woke = false;
        st->smp2p_seq = seq;
        if (ops->smp2p_soc_wake) {
            woke = ops->smp2p_soc_wake(ops->ctx, seq);
        }
        if (!woke && ops->qmi_soc_wake_fallback) {
            woke = ops->qmi_soc_wake_fallback(ops->ctx);
        }
        if (woke) {
            st->soc_awake = 1u;
            st->soc_wake_count += 1u;
            if (st->fsm_state == (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_DEEP) {
                st->fsm_state = (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_WMI;
            }
            return true;
        }
    }
    st->bar_guard_blocked += 1u;
    return false;
}

static inline bool tb376fc_wifi_ps_bar_read32(
    Tb376fcWifiPsState *st,
    const Tb376fcWifiPsOps *ops,
    uint32_t off,
    uint32_t *out_val) {
    if (out_val) {
        *out_val = TB376FC_WIFI_PS_BAR_BAD_READ;
    }
    if (!st || !ops || !ops->bar_raw_rd32 || !out_val) {
        if (st) {
            st->bar_guard_blocked += 1u;
        }
        return false;
    }
    if ((off & 3u) != 0u || off > (TB376FC_WIFI_PS_BAR_SIZE - 4u)) {
        st->bar_guard_blocked += 1u;
        return false;
    }
    if (!tb376fc_wifi_ps_ensure_soc_awake(st, ops)) {
        return false;
    }
    *out_val = ops->bar_raw_rd32(ops->ctx, off);
    st->bar_access_count += 1u;
    return true;
}

static inline bool tb376fc_wifi_ps_bar_write32(
    Tb376fcWifiPsState *st,
    const Tb376fcWifiPsOps *ops,
    uint32_t off,
    uint32_t val) {
    if (!st || !ops || !ops->bar_raw_wr32) {
        if (st) {
            st->bar_guard_blocked += 1u;
        }
        return false;
    }
    if ((off & 3u) != 0u || off > (TB376FC_WIFI_PS_BAR_SIZE - 4u)) {
        st->bar_guard_blocked += 1u;
        return false;
    }
    if (!tb376fc_wifi_ps_ensure_soc_awake(st, ops)) {
        return false;
    }
    ops->bar_raw_wr32(ops->ctx, off, val);
    st->bar_access_count += 1u;
    return true;
}

/* Full exit from sleep back to active PS=0 in exact reverse order:
 *   1. ensureSocAwake() (SMP2P CMD_WAKE=4 / QMI 0x004f fallback)
 *   2. QMI 0x0050 mode=0 (DISABLE)
 *   3. WMI 0x9001 ps_mode=0 (DISABLED) and/or IDLE_PS=0
 */
static inline bool tb376fc_wifi_ps_exit_sleep(
    Tb376fcWifiPsState *st,
    const Tb376fcWifiPsOps *ops) {
    bool was_sleeping;
    if (!st || st->wpss_fatal != 0u) {
        return false;
    }
    st->sleep_since_ms = 0ull;
    st->deep_idle_since_ms = 0ull;
    if (st->fsm_state == (uint32_t)TB376FC_WIFI_PS_STATE_ACTIVE &&
        st->soc_awake != 0u &&
        st->qmi_ps_active == 0u &&
        st->wmi_ps_active == 0u &&
        st->imps_sleep_active == 0u) {
        return true;
    }
    if (!tb376fc_wifi_ps_ensure_soc_awake(st, ops)) {
        return false;
    }
    was_sleeping = (st->fsm_state != (uint32_t)TB376FC_WIFI_PS_STATE_ACTIVE);
    if (st->qmi_ps_active != 0u) {
        if (ops && ops->send_qmi_power_save) {
            (void)ops->send_qmi_power_save(ops->ctx, TB376FC_WIFI_PS_QMI_MODE_DISABLE);
        }
        st->qmi_ps_active = 0u;
    }
    if (st->wmi_ps_active != 0u) {
        if (ops && ops->send_wmi_ps_mode) {
            if (ops->send_wmi_ps_mode(ops->ctx, 0u, TB376FC_WIFI_PS_WMI_MODE_DISABLED)) {
                st->wmi_ps_active = 0u;
                st->wmi_exit_retries = 0u;
            } else {
                st->wmi_exit_retry_count += 1u;
                st->wmi_exit_retries += 1u;
                if (st->wmi_exit_retries >= TB376FC_WIFI_PS_EXIT_WMI_MAX_RETRIES) {
                    st->wmi_ps_active = 0u;
                    st->wmi_exit_retries = 0u;
                }
            }
        } else {
            st->wmi_ps_active = 0u;
            st->wmi_exit_retries = 0u;
        }
    }
    if (st->imps_sleep_active != 0u) {
        if (ops && ops->send_wmi_idle_ps) {
            if (ops->send_wmi_idle_ps(ops->ctx, 0u)) {
                st->imps_sleep_active = 0u;
                st->wmi_exit_retries = 0u;
            } else {
                st->wmi_exit_retry_count += 1u;
                st->wmi_exit_retries += 1u;
                if (st->wmi_exit_retries >= TB376FC_WIFI_PS_EXIT_WMI_MAX_RETRIES) {
                    st->imps_sleep_active = 0u;
                    st->wmi_exit_retries = 0u;
                }
            }
        } else {
            st->imps_sleep_active = 0u;
            st->wmi_exit_retries = 0u;
        }
    }
    st->fsm_state = (uint32_t)TB376FC_WIFI_PS_STATE_ACTIVE;
    if (was_sleeping) {
        st->wake_count += 1u;
    }
    return (st->wmi_ps_active == 0u && st->imps_sleep_active == 0u);
}

static inline void tb376fc_wifi_ps_on_disconnect(Tb376fcWifiPsState *st) {
    if (!st) {
        return;
    }
    st->wmi_ps_active = 0u;
    st->wmi_exit_retries = 0u;
}

/*
 * Mode 2 deep-sleep (QMI 0x0050 + guarded SMP2P CMD_REL) admission predicate:
 *   Verified against stock icnss2.ko (icnss_pm_suspend @ 0xd8bc) & qca_cld3_wcn7750.ko
 *   (pmo_core_psoc_bus_suspend_req @ 0x44cd74):
 *     - Stock NEVER asserts host bus suspend / SMP2P sleep while STA is associated (conn=1)
 *       without a full WMI_WOW_ENABLE -> WOW_ENABLE_ACK handshake + HTC/CE/DP suspend quiesce.
 *     - When unassociated (!connected, IMPS IDLE_PS=1), Mode 2 SLEEP_DEEP is live-proven safe.
 *     - When associated (connected == true), Mode 2 remains safely in SLEEP_WMI (WMI AUTO_PS
 *       0x9002+0x9001 + 50 ms poll backoff, soc_awake=1, zero QMI 0x0050 / SMP2P release).
 */
static inline bool tb376fc_wifi_ps_allow_deep_sleep(
    uint32_t ps_mode,
    bool connected,
    uint8_t smp2p_fallback,
    uint8_t wpss_fatal) {
    return (ps_mode >= TB376FC_WIFI_PS_MODE_FULL) &&
           !connected &&
           (smp2p_fallback == 0u) &&
           (wpss_fatal == 0u);
}

/* Enter Mode 2 deep sleep (QMI 0x0050 mode=1 + guarded SMP2P release) from SLEEP_WMI */
static inline bool tb376fc_wifi_ps_enter_deep_locked(
    Tb376fcWifiPsState *st,
    const Tb376fcWifiPsOps *ops) {
    if (!st || !ops || st->mode < TB376FC_WIFI_PS_MODE_FULL ||
        st->smp2p_fallback != 0u || st->wpss_fatal != 0u) {
        return false;
    }
    if (st->qmi_ps_active == 0u && ops->send_qmi_power_save) {
        const int32_t qrc = ops->send_qmi_power_save(ops->ctx, TB376FC_WIFI_PS_QMI_MODE_ENABLE);
        if (qrc < 0) {
            return false; /* Keep SoC awake on hard GLINK/QMI TX error */
        }
        st->qmi_ps_active = 1u;
    }
    if (ops->smp2p_soc_release) {
        const uint16_t seq = tb376fc_wifi_ps_next_smp2p_seq(st->smp2p_seq);
        st->smp2p_seq = seq;
        /* Mark asleep BEFORE releasing SMP2P so no BAR touch can race release */
        st->soc_awake = 0u;
        if (ops->smp2p_soc_release(ops->ctx, seq)) {
            st->fsm_state = (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_DEEP;
            st->deep_sleep_count += 1u;
            return true;
        }
        /* Release ACK timed out -> immediately recover back to known-awake SLEEP_WMI */
        st->smp2p_rel_fail_count += 1u;
        if (st->smp2p_rel_fail_count >= 3u) {
            st->smp2p_fallback = 1u;
        }
        if (st->qmi_ps_active != 0u && ops->send_qmi_power_save) {
            (void)ops->send_qmi_power_save(ops->ctx, TB376FC_WIFI_PS_QMI_MODE_DISABLE);
            st->qmi_ps_active = 0u;
        }
        (void)tb376fc_wifi_ps_ensure_soc_awake(st, ops);
        return false;
    }
    return false;
}

/*
 * Main deterministic tick of the Wi-Fi Tier-2B Power-Save FSM.
 * Returns true if fsm_state changed on this step.
 */
static inline bool tb376fc_wifi_ps_step(
    Tb376fcWifiPsState *st,
    const Tb376fcWifiPsOps *ops,
    const Tb376fcWifiPsInput *in) {
    uint32_t prev_state;
    bool asleep;

    if (!st || !in) {
        return false;
    }
    if (in->wpss_fatal) {
        st->wpss_fatal = 1u;
    }
    /* Mode 0 kill-switch: strictly exact behavior */
    if (st->mode == TB376FC_WIFI_PS_MODE_OFF) {
        return false;
    }
    /* Fatal WPSS: refuse ALL sleep/wake transitions & WMI/QMI/SMP2P traffic */
    if (st->wpss_fatal != 0u) {
        return false;
    }

    prev_state = st->fsm_state;
    asleep = tb376fc_wifi_ps_is_asleep(in->panel_powered, in->s2idle_state);

    /* 1) Immediate full wake on screen wake or pending control command (scan/assoc/disassoc) */
    if (!asleep || in->pending_cmd) {
        if (st->fsm_state != (uint32_t)TB376FC_WIFI_PS_STATE_ACTIVE ||
            st->soc_awake == 0u || st->qmi_ps_active != 0u ||
            st->wmi_ps_active != 0u || st->imps_sleep_active != 0u) {
            (void)tb376fc_wifi_ps_exit_sleep(st, ops);
        } else {
            st->sleep_since_ms = 0ull;
            st->deep_idle_since_ms = 0ull;
        }
        return st->fsm_state != prev_state;
    }

    /* 2) Asleep with fatal WPSS: refuse further transitions */
    if (st->wpss_fatal != 0u) {
        return false;
    }

    /* 3) Asleep while already in SLEEP_DEEP: wake SoC transiently if shadow RX/TX arrived
     *    or defensively if STA became associated (conn=1 must remain in SLEEP_WMI, soc_awake=1) */
    if (st->fsm_state == (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_DEEP) {
        if (!in->rings_idle || in->connected) {
            if (tb376fc_wifi_ps_ensure_soc_awake(st, ops)) {
                if (st->qmi_ps_active != 0u && ops && ops->send_qmi_power_save) {
                    (void)ops->send_qmi_power_save(ops->ctx, TB376FC_WIFI_PS_QMI_MODE_DISABLE);
                    st->qmi_ps_active = 0u;
                }
                st->fsm_state = (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_WMI;
                st->deep_idle_since_ms = 0ull;
                st->bg_wake_count += 1u;
            }
        }
        return st->fsm_state != prev_state;
    }

    /* 4) Asleep while in SLEEP_WMI: in Mode 2 + unassociated (conn=0), re-enter SLEEP_DEEP after grace */
    if (st->fsm_state == (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_WMI) {
        if (st->qmi_ps_active != 0u && (!in->rings_idle || in->connected) &&
            ops && ops->send_qmi_power_save) {
            (void)ops->send_qmi_power_save(ops->ctx, TB376FC_WIFI_PS_QMI_MODE_DISABLE);
            st->qmi_ps_active = 0u;
        }
        if (tb376fc_wifi_ps_allow_deep_sleep(
                st->mode, in->connected, st->smp2p_fallback, st->wpss_fatal)) {
            if (!in->rings_idle) {
                st->deep_idle_since_ms = 0ull;
            } else {
                if (st->deep_idle_since_ms == 0ull) {
                    st->deep_idle_since_ms = (in->now_ms == 0ull) ? 1ull : in->now_ms;
                } else if (in->now_ms >= st->deep_idle_since_ms &&
                           (in->now_ms - st->deep_idle_since_ms) >= TB376FC_WIFI_PS_GRACE_MS) {
                    if (st->imps_sleep_active == 0u && ops && ops->send_wmi_idle_ps) {
                        if (ops->send_wmi_idle_ps(ops->ctx, 1u)) {
                            st->imps_sleep_active = 1u;
                            st->wmi_exit_retries = 0u;
                        }
                    }
                    (void)tb376fc_wifi_ps_enter_deep_locked(st, ops);
                }
            }
        } else {
            st->deep_idle_since_ms = 0ull;
        }
        return st->fsm_state != prev_state;
    }

    /* 5) Asleep while ACTIVE: wait TB376FC_WIFI_PS_GRACE_MS with idle rings (and auth/DHCP settled).
     *    In Mode 3 (tb376fc-wifi-ps=3) while conn=1, gate on TX/RX data quiescence (`in->data_idle`)
     *    rather than `in->rings_idle` (which 100 TU CE2 beacons reset every 102.4 ms); Mode 1 & 2
     *    keep exact `in->rings_idle` gating unchanged. */
    {
        const bool idle_ok =
            (st->mode >= TB376FC_WIFI_PS_MODE_CONN_WMI && in->connected)
                ? in->data_idle
                : in->rings_idle;
        if (!idle_ok || (in->connected && (!in->authorized || !in->dhcp_logged))) {
            st->sleep_since_ms = 0ull;
            return false;
        }
    }
    if (st->sleep_since_ms == 0ull) {
        st->sleep_since_ms = (in->now_ms == 0ull) ? 1ull : in->now_ms;
        return false;
    }
    if (in->now_ms < st->sleep_since_ms ||
        (in->now_ms - st->sleep_since_ms) < TB376FC_WIFI_PS_GRACE_MS) {
        return false;
    }

    /* Grace elapsed -> enter SLEEP_WMI first (both Mode 1 and Mode 2) */
    if (!tb376fc_wifi_ps_ensure_soc_awake(st, ops)) {
        return false;
    }
    if (in->connected && in->authorized) {
        if (ops && ops->send_wmi_ps_param) {
            (void)ops->send_wmi_ps_param(
                ops->ctx, 0u, TB376FC_WIFI_PS_PARAM_RX_WAKE_POLICY,
                TB376FC_WIFI_PS_RX_WAKE_DTIM_BEACON);
            (void)ops->send_wmi_ps_param(
                ops->ctx, 0u, TB376FC_WIFI_PS_PARAM_INACTIVITY_TIME,
                TB376FC_WIFI_PS_DEFAULT_INACTIVITY_MS);
            (void)ops->send_wmi_ps_param(
                ops->ctx, 0u, TB376FC_WIFI_PS_PARAM_UAPSD, 0u);
            (void)ops->send_wmi_ps_param(
                ops->ctx, 0u, TB376FC_WIFI_PS_PARAM_QPOWER_PS_ENABLE, 1u);
        }
        if (ops && ops->send_wmi_ps_mode) {
            if (!ops->send_wmi_ps_mode(ops->ctx, 0u, TB376FC_WIFI_PS_WMI_MODE_ENABLED)) {
                /* Do NOT release SMP2P or enter SLEEP_WMI/DEEP if FW stayed in CAM (PS=0)! */
                st->wmi_enter_fail_count += 1u;
                st->sleep_since_ms = 0ull;
                return false;
            }
            st->wmi_ps_active = 1u;
            st->wmi_exit_retries = 0u;
        }
    } else if (!in->connected) {
        if (ops && ops->send_wmi_idle_ps) {
            if (ops->send_wmi_idle_ps(ops->ctx, 1u)) {
                st->imps_sleep_active = 1u;
                st->wmi_exit_retries = 0u;
            }
        }
    }
    st->fsm_state = (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_WMI;
    st->sleep_enter_count += 1u;
    st->deep_idle_since_ms = 0ull;

    /* In Mode 2, proceed to QMI 0x0050 + guarded SMP2P deep sleep ONLY when unassociated (conn=0).
     * Associated STA (conn=1) stays in safe SLEEP_WMI (WMI AUTO_PS, soc_awake=1, 200 ms poll). */
    if (tb376fc_wifi_ps_allow_deep_sleep(
            st->mode, in->connected, st->smp2p_fallback, st->wpss_fatal)) {
        (void)tb376fc_wifi_ps_enter_deep_locked(st, ops);
    }
    return st->fsm_state != prev_state;
}

/*
 * Service-loop poll sleep interval (ms):
 *   - Mode 0 or ACTIVE: exact (1 ms work/dhcp, 4 ms assoc, 25 ms unassoc)
 *   - SLEEP_WMI or SLEEP_DEEP: 1 ms if dp_work > 0, else 2000 ms deep / 200 ms assoc / 200 ms unassoc
 */
static inline uint32_t tb376fc_wifi_ps_poll_interval_ms(
    const Tb376fcWifiPsState *st,
    bool connected,
    bool dhcp_logged,
    uint32_t dp_work) {
    if (!st || st->mode == TB376FC_WIFI_PS_MODE_OFF ||
        st->fsm_state == (uint32_t)TB376FC_WIFI_PS_STATE_ACTIVE) {
        if (dp_work > 0u || (connected && !dhcp_logged)) {
            return TB376FC_WIFI_PS_POLL_ACTIVE_WORK_MS;
        }
        return connected ? TB376FC_WIFI_PS_POLL_ACTIVE_ASSOC_MS
                         : TB376FC_WIFI_PS_POLL_ACTIVE_IDLE_MS;
    }
    if (dp_work > 0u) {
        return TB376FC_WIFI_PS_POLL_ACTIVE_WORK_MS;
    }
    if (st->fsm_state == (uint32_t)TB376FC_WIFI_PS_STATE_SLEEP_DEEP) {
        return TB376FC_WIFI_PS_POLL_SLEEP_DEEP_MS;
    }
    return connected ? TB376FC_WIFI_PS_POLL_SLEEP_ASSOC_MS
                     : TB376FC_WIFI_PS_POLL_SLEEP_IDLE_MS;
}

/* ========================================================================== */
/* 5. SLEEP-02 Scan-Done Pacer, Duplicate Coalescer & S2Idle Deferral FSM     */
/* ========================================================================== */

typedef struct Tb376fcWifiPsScanPacer {
    uint64_t ready_at_ms;
    uint64_t last_done_ms;
    uint32_t pending;
    uint32_t deferred_in_sleep;
    uint32_t burst_count;
    uint32_t coalesced_count;
    uint32_t sleep_deferred_count;
    uint32_t sleep_hw_suppressed_count;
    uint32_t wake_flushed_count;
    uint32_t interactive_reset_count;
} Tb376fcWifiPsScanPacer;

static inline void tb376fc_wifi_ps_scan_pacer_init(Tb376fcWifiPsScanPacer *p) {
    if (!p) {
        return;
    }
    tb376fc_wifi_ps_zero(p, sizeof(*p));
}

/*
 * Reset scan-pacer backoff to instant 45 ms on interactive triggers (Settings -> Wi-Fi
 * APP_STATE, Wi-Fi POWER 0->1, SCANCACHE_CLEAR, DISPLAY_STATE / panel wake, ASSOC/DISASSOC).
 * If an awake paced scan is already pending, pulls its deadline forward to now + 45 ms.
 */
static inline void tb376fc_wifi_ps_scan_pacer_reset_interactive(
    Tb376fcWifiPsScanPacer *p,
    uint64_t now_ms) {
    if (!p) {
        return;
    }
    p->burst_count = 0u;
    p->last_done_ms = 0ull;
    p->interactive_reset_count += 1u;
    if (p->pending != 0u && p->deferred_in_sleep == 0u) {
        const uint64_t fast_ready = now_ms + TB376FC_WIFI_PS_SCAN_DONE_FAST_MS;
        if (fast_ready < p->ready_at_ms) {
            p->ready_at_ms = fast_ready;
        }
    }
}

/*
 * Handle a cached/deferred M_SCAN_DONE scheduling request (SET IOC_SCAN_REQ / IOC_SCAN_REQ_MULTIPLE):
 *   - Mode 0 kill-switch: exact 45 ms completion.
 *   - S2Idle asleep (`asleep == true`, `ps_mode != OFF`): defer M_SCAN_DONE by 20,000 ms
 *     (flushed immediately upon panel wake!) and coalesce duplicate scan requests so wifid
 *     never enters a 45 ms wake/scan loop during sleep.
 *   - Awake (`asleep == false`, `ps_mode != OFF`):
 *       * Empty cache (`cached_ap_count == 0`), interactive reset, or >= 15s quiet: 45 ms instant.
 *       * burst 1..2: 1000 ms (snappy Settings multi-pass refresh).
 *       * burst 3..4 (or associated burst >= 5): 3000 ms.
 *       * Sustained unassociated background (`burst >= 5`, `!associated && cached_ap_count > 0`):
 *         8000 ms (cuts unassociated wifid scan churn ~70% while staying well below scan watchdog).
 * Returns true if the request was coalesced into an already-pending completion.
 */
static inline bool tb376fc_wifi_ps_scan_pacer_on_req_ex(
    Tb376fcWifiPsScanPacer *p,
    uint32_t ps_mode,
    bool asleep,
    bool associated,
    uint32_t cached_ap_count,
    uint64_t now_ms,
    uint64_t *out_ready_at_ms) {
    uint64_t ready_at;
    if (!p) {
        if (out_ready_at_ms) {
            *out_ready_at_ms = now_ms + TB376FC_WIFI_PS_SCAN_DONE_FAST_MS;
        }
        return false;
    }
    if (ps_mode == TB376FC_WIFI_PS_MODE_OFF) {
        ready_at = now_ms + TB376FC_WIFI_PS_SCAN_DONE_FAST_MS;
        p->ready_at_ms = ready_at;
        p->pending = 1u;
        p->deferred_in_sleep = 0u;
        if (out_ready_at_ms) {
            *out_ready_at_ms = ready_at;
        }
        return false;
    }
    if (asleep) {
        p->sleep_deferred_count += 1u;
        if (p->pending != 0u) {
            p->coalesced_count += 1u;
            if (p->deferred_in_sleep == 0u) {
                const uint64_t target = now_ms + TB376FC_WIFI_PS_SCAN_DONE_SLEEP_DEFER_MS;
                if (target > p->ready_at_ms) {
                    p->ready_at_ms = target;
                }
                p->deferred_in_sleep = 1u;
            }
            if (out_ready_at_ms) {
                *out_ready_at_ms = p->ready_at_ms;
            }
            return true;
        }
        p->pending = 1u;
        p->deferred_in_sleep = 1u;
        p->ready_at_ms = now_ms + TB376FC_WIFI_PS_SCAN_DONE_SLEEP_DEFER_MS;
        if (out_ready_at_ms) {
            *out_ready_at_ms = p->ready_at_ms;
        }
        return false;
    }

    /* Awake & ps_mode != OFF */
    if (p->pending != 0u) {
        if (p->deferred_in_sleep != 0u) {
            p->deferred_in_sleep = 0u;
            p->ready_at_ms = now_ms + TB376FC_WIFI_PS_SCAN_DONE_FAST_MS;
        } else if (cached_ap_count == 0u) {
            const uint64_t fast_ready = now_ms + TB376FC_WIFI_PS_SCAN_DONE_FAST_MS;
            if (fast_ready < p->ready_at_ms) {
                p->ready_at_ms = fast_ready;
            }
        }
        p->coalesced_count += 1u;
        if (out_ready_at_ms) {
            *out_ready_at_ms = p->ready_at_ms;
        }
        return true;
    }

    if (cached_ap_count == 0u ||
        p->last_done_ms == 0ull || now_ms < p->last_done_ms ||
        (now_ms - p->last_done_ms) >= TB376FC_WIFI_PS_SCAN_DONE_BURST_RESET_MS) {
        p->burst_count = 0u;
        ready_at = now_ms + TB376FC_WIFI_PS_SCAN_DONE_FAST_MS;
    } else {
        uint64_t gap;
        if (p->burst_count >= TB376FC_WIFI_PS_SCAN_DONE_UNASSOC_BG_THRESH && !associated) {
            gap = TB376FC_WIFI_PS_SCAN_DONE_UNASSOC_BG_MS;
        } else if (p->burst_count >= TB376FC_WIFI_PS_SCAN_DONE_BURST_THRESH) {
            gap = TB376FC_WIFI_PS_SCAN_DONE_AWAKE_BURST_MS;
        } else {
            gap = TB376FC_WIFI_PS_SCAN_DONE_AWAKE_COOLDOWN_MS;
        }
        const uint64_t min_ready = p->last_done_ms + gap;
        const uint64_t fast_ready = now_ms + TB376FC_WIFI_PS_SCAN_DONE_FAST_MS;
        ready_at = (min_ready > fast_ready) ? min_ready : fast_ready;
    }
    p->pending = 1u;
    p->deferred_in_sleep = 0u;
    p->ready_at_ms = ready_at;
    if (out_ready_at_ms) {
        *out_ready_at_ms = ready_at;
    }
    return false;
}

static inline bool tb376fc_wifi_ps_scan_pacer_on_req(
    Tb376fcWifiPsScanPacer *p,
    uint32_t ps_mode,
    bool asleep,
    uint64_t now_ms,
    uint64_t *out_ready_at_ms) {
    return tb376fc_wifi_ps_scan_pacer_on_req_ex(
        p, ps_mode, asleep, false, 1u, now_ms, out_ready_at_ms);
}

/*
 * Poll whether a pending M_SCAN_DONE should be delivered now.
 *   - Upgrades an awake-pending scan to S2Idle deferral if sleep begins before it fires.
 *   - Suppresses delivery throughout S2Idle until the 20s watchdog ceiling.
 *   - Immediately flushes any sleep-deferred scan on panel wake (0 ms extra lag!).
 */
static inline bool tb376fc_wifi_ps_scan_pacer_poll(
    Tb376fcWifiPsScanPacer *p,
    uint32_t ps_mode,
    bool asleep,
    uint64_t now_ms) {
    if (!p || p->pending == 0u) {
        return false;
    }
    if (ps_mode == TB376FC_WIFI_PS_MODE_OFF) {
        if (now_ms >= p->ready_at_ms) {
            p->pending = 0u;
            p->deferred_in_sleep = 0u;
            p->last_done_ms = now_ms;
            return true;
        }
        return false;
    }
    if (asleep) {
        if (p->deferred_in_sleep == 0u) {
            const uint64_t target = now_ms + TB376FC_WIFI_PS_SCAN_DONE_SLEEP_DEFER_MS;
            if (target > p->ready_at_ms) {
                p->ready_at_ms = target;
            }
            p->deferred_in_sleep = 1u;
            p->sleep_deferred_count += 1u;
        }
        if (now_ms < p->ready_at_ms) {
            return false;
        }
        p->pending = 0u;
        p->deferred_in_sleep = 0u;
        p->last_done_ms = now_ms;
        if (p->burst_count < 16u) {
            p->burst_count += 1u;
        }
        return true;
    }

    if (p->deferred_in_sleep != 0u) {
        p->pending = 0u;
        p->deferred_in_sleep = 0u;
        p->last_done_ms = 0ull;
        p->burst_count = 0u;
        p->wake_flushed_count += 1u;
        return true;
    }
    if (now_ms >= p->ready_at_ms) {
        p->pending = 0u;
        p->last_done_ms = now_ms;
        if (p->burst_count < 16u) {
            p->burst_count += 1u;
        }
        return true;
    }
    return false;
}

static inline void tb376fc_wifi_ps_scan_pacer_note_done(
    Tb376fcWifiPsScanPacer *p,
    uint64_t now_ms) {
    if (!p) {
        return;
    }
    p->last_done_ms = now_ms;
}

/*
 * Clamp a pending background RF rescan gate (`gBgRescanAfterMs`) so a stale
 * sleep-deferral timestamp (up to +20s) can never stall post-wake HW scans.
 */
static inline uint64_t tb376fc_wifi_ps_clamp_bg_rescan_after_ms(
    uint64_t cur_after_ms,
    uint64_t now_ms) {
    const uint64_t ceiling = now_ms + TB376FC_WIFI_PS_BG_RESCAN_DELAY_MS;
    return (cur_after_ms > ceiling) ? ceiling : cur_after_ms;
}

/*
 * Decide whether an Apple80211 ioctl should immediately wake the interruptible
 * Wi-Fi service loop (IOLockSleepDeadline -> IOLockWakeup):
 *   - Urgent control actions (ASSOC / DISASSOC / POWER / COUNTRY) ALWAYS wake immediately.
 *   - While asleep (`asleep == true`), non-urgent GETs and sleep-deferred SCAN_REQs
 *     MUST NOT wake the loop (preserves 0.5 Hz S2Idle standby power savings).
 *   - Once awake (`asleep == false`), ANY ioctl arriving while the FSM is still parked
 *     in SLEEP_WMI/SLEEP_DEEP (e.g. wifid SET IOC_365 DISPLAY_STATE or GET IOC_13 right
 *     after panel wake) or any awake scan action wakes the loop in <1 ms instead of
 *     stalling up to TB376FC_WIFI_PS_POLL_SLEEP_DEEP_MS (2000 ms).
 */
static inline bool tb376fc_wifi_ps_should_wake_svc_on_ioctl(
    uint32_t fsm_state,
    bool asleep,
    bool has_urgent_ctrl,
    bool has_scan_action) {
    if (has_urgent_ctrl) {
        return true;
    }
    if (asleep) {
        return false;
    }
    return (fsm_state != (uint32_t)TB376FC_WIFI_PS_STATE_ACTIVE) || has_scan_action;
}

/*
 * Decide whether a scan ioctl's ACT_START_HW_SCAN request should be queued:
 *   - Never queue while asleep (caller suppresses & defers M_SCAN_DONE).
 *   - Never re-arm a background-only rescan (!is_foreground) while an RF scan is
 *     already in flight (eliminates back-to-back redundant 4.5s RF rescans).
 */
static inline bool tb376fc_wifi_ps_should_queue_hw_scan(
    bool asleep,
    bool is_foreground,
    bool hw_scan_in_flight) {
    if (asleep) {
        return false;
    }
    if (!is_foreground && hw_scan_in_flight) {
        return false;
    }
    return true;
}

/*
 * Decide whether an in-flight background RF passive scan should abort early via
 * WMI_STOP_SCAN:
 *   - Radio powered off (!power_on) or urgent connect/disconnect/deauth -> abort immediately.
 *   - PS active (ps_mode != OFF) and system entered sleep -> abort immediately so WCN7750
 *     does not spin 4.5s in sleep or broadcast M_SCAN_CACHE_UPDATED into S2Idle.
 *   - Kill-switch ps_mode == OFF preserves exact sleep behavior.
 */
static inline bool tb376fc_wifi_ps_should_abort_bg_scan(
    uint32_t ps_mode,
    uint32_t panel_powered,
    uint32_t s2idle_state,
    bool power_on,
    bool urgent_ctrl_cmd) {
    if (!power_on || urgent_ctrl_cmd) {
        return true;
    }
    return tb376fc_wifi_ps_should_suppress_hw_scan(ps_mode, panel_powered, s2idle_state);
}

/* ========================================================================== */
/* 6. SW2TCL1 Occupancy Cap, Probe 30s Rate-Limiter & CRC-32 Forensic Ring    */
/* ========================================================================== */

#define TB376FC_WIFI_PS_PROBE_MIN_INTERVAL_MS    UINT64_C(30000)
#define TB376FC_WIFI_PS_FATAL_LOG_INTERVAL_MS    UINT64_C(30000)
#define TB376FC_WIFI_PS_IOC_DISASSOCIATE         22
#define TB376FC_WIFI_PS_IOC_DEAUTH               29

/*
 * Exact stock qca_cld3_wcn7750.ko SW2WBM_RELEASE (ring_id 0x79) 32-byte link-desc return
 * (dp_rx_link_desc_return_by_addr @ 0x3ec1ac -> hal_rx_msdu_link_desc_set_be @ 0x3f763c):
 *   - w0 = link_iova[31:0]
 *   - w1 = link_iova[39:32] | (bm_id=1 << 8) | ((cookie & 0xfffff) << 12)
 *   - w2 = 0x00000044 (release_src=SW(4) | bm_action=PUT_IN_IDLE_LIST(0) | buf_type=MSDU_LINK(1))
 *   - w3..w7 = 0
 * Never write WBM_IDLE_LINK (0x78) HP after init; WBM HW owns WBM_IDLE_LINK at runtime!
 */
#define TB376FC_WIFI_DP_SW2WBM_LINK_REL_W2       UINT32_C(0x00000044)
#define TB376FC_WIFI_DP_RBM_WBM_IDLE_LINK        UINT32_C(1)
#define TB376FC_WIFI_DP_LINK_DESC_NEXT_OFF       UINT32_C(0x04)
#define TB376FC_WIFI_DP_LINK_DESC_MSDU0_OFF      UINT32_C(0x20)
#define TB376FC_WIFI_DP_LINK_DESC_BYTES          UINT32_C(128)
#define TB376FC_WIFI_DP_LINK_CHAIN_MAX_DEPTH     UINT32_C(8)

static inline bool tb376fc_wifi_dp_pack_sw2wbm_link_rel(
    uint64_t link_iova,
    uint32_t cookie,
    uint8_t out_desc32[32]) {
    if (!out_desc32 || link_iova == 0ull) {
        return false;
    }
    tb376fc_wifi_ps_zero(out_desc32, 32u);
    tb376fc_wifi_ps_wr_le32(out_desc32 + 0x00u, (uint32_t)(link_iova & UINT64_C(0xffffffff)));
    tb376fc_wifi_ps_wr_le32(
        out_desc32 + 0x04u,
        (uint32_t)((link_iova >> 32) & UINT64_C(0xff)) |
        (TB376FC_WIFI_DP_RBM_WBM_IDLE_LINK << 8) |
        ((cookie & UINT32_C(0x000fffff)) << 12));
    tb376fc_wifi_ps_wr_le32(out_desc32 + 0x08u, TB376FC_WIFI_DP_SW2WBM_LINK_REL_W2);
    return true;
}

static inline bool tb376fc_wifi_dp_src_ring_has_space(
    uint32_t hp_idx,
    uint32_t tp_dwords,
    uint32_t nentries,
    uint32_t entry_words) {
    uint32_t ring_dwords;
    uint32_t next_hp_dwords;
    if (nentries <= 1u || entry_words == 0u || hp_idx >= nentries) {
        return false;
    }
    ring_dwords = nentries * entry_words;
    if (tp_dwords >= ring_dwords) {
        return false;
    }
    next_hp_dwords = ((hp_idx + 1u) % nentries) * entry_words;
    return next_hp_dwords != tp_dwords;
}

/* Extract next chained rx_msdu_link IOVA (dp_rx_msdus_drop @ 0x3efd14: ld + 0x04..0x0b) */
static inline uint64_t tb376fc_wifi_dp_read_next_link_iova(
    const uint8_t *link_desc_128,
    uint64_t pool_base_iova,
    size_t pool_bytes) {
    uint32_t w0, w1;
    uint64_t next_iova;
    if (!link_desc_128 || pool_base_iova == 0ull || pool_bytes < TB376FC_WIFI_DP_LINK_DESC_BYTES) {
        return 0ull;
    }
    w0 = tb376fc_wifi_ps_rd_le32(link_desc_128 + TB376FC_WIFI_DP_LINK_DESC_NEXT_OFF);
    w1 = tb376fc_wifi_ps_rd_le32(link_desc_128 + TB376FC_WIFI_DP_LINK_DESC_NEXT_OFF + 4u);
    next_iova = (uint64_t)w0 | ((uint64_t)(w1 & 0xffu) << 32);
    if (next_iova == 0ull ||
        next_iova < pool_base_iova ||
        (next_iova - pool_base_iova) + TB376FC_WIFI_DP_LINK_DESC_BYTES > (uint64_t)pool_bytes ||
        ((next_iova - pool_base_iova) % TB376FC_WIFI_DP_LINK_DESC_BYTES) != 0ull) {
        return 0ull;
    }
    return next_iova;
}

/*
 * Unattended boot-arg auto-connect guard (ONLY when tb376fc-wifi-ssid=... is set):
 * At BFU startup, iPadOS wifid issues SET IOC_DISASSOCIATE (22) before unlocking
 * Keychain credentials, tearing down the boot-arg test link before DHCP completes.
 * Strictly inert in production when bootarg_ssid_len == 0!
 */
static inline bool tb376fc_wifi_ps_should_ignore_bootarg_disassoc(
    bool is_set,
    int32_t req_type,
    uint8_t bootarg_ssid_len) {
    return is_set &&
           (bootarg_ssid_len > 0u) &&
           (req_type == TB376FC_WIFI_PS_IOC_DISASSOCIATE ||
            req_type == TB376FC_WIFI_PS_IOC_DEAUTH);
}

/*
 * Post-fatal diagnostic log rate-limiter (<= 1 emit per 30 s):
 * Prevents wifid retry storms (ASSOCIATE / ioc-diag) from wrapping the USB-DBG NB ring.
 */
static inline bool tb376fc_wifi_ps_allow_fatal_log(
    uint64_t now_ms,
    uint64_t *last_log_ms) {
    if (!last_log_ms) {
        return false;
    }
    if (*last_log_ms != 0ull &&
        (now_ms < *last_log_ms ||
         (now_ms - *last_log_ms) < TB376FC_WIFI_PS_FATAL_LOG_INTERVAL_MS)) {
        return false;
    }
    *last_log_ms = (now_ms == 0ull) ? 1ull : now_ms;
    return true;
}

/*
 * Cap in-flight SW2TCL1 TX descriptors strictly at min(tx_buf_count, sw2tcl_nentries - 1):
 * A Qualcomm HAL SRNG of N entries has max occupancy N - 1 before HP == TP wrap collision!
 */
static inline uint32_t tb376fc_wifi_ps_max_tx_in_flight(
    uint32_t tx_buf_count,
    uint32_t sw2tcl_nentries) {
    uint32_t ring_cap;
    if (tx_buf_count == 0u || sw2tcl_nentries <= 1u) {
        return 0u;
    }
    ring_cap = sw2tcl_nentries - 1u;
    return (tx_buf_count < ring_cap) ? tx_buf_count : ring_cap;
}

static inline bool tb376fc_wifi_ps_tx_ring_has_slot(
    uint32_t in_flight,
    uint32_t tx_buf_count,
    uint32_t sw2tcl_nentries) {
    return in_flight < tb376fc_wifi_ps_max_tx_in_flight(tx_buf_count, sw2tcl_nentries);
}

/*
 * Strictly rate-limit kernel en1ProbeThread launches to >= 30 s while awake & connected:
 *   - Prevents failing probe from wrapping the 64 KiB USB-DBG ring.
 *   - Suppresses launches while asleep so S2Idle wifi-ps 2s grace is never disturbed.
 *   - Allows immediate initial launch (last_launch_ms == 0) and periodic >= 30 s re-checks
 *     while awake (incl. post-S2Idle recovery and T+10 min sustained connectivity).
 */
static inline bool tb376fc_wifi_ps_should_launch_probe(
    bool connected,
    bool authorized,
    bool asleep,
    bool wpss_fatal,
    uint64_t now_ms,
    uint64_t last_launch_ms) {
    if (!connected || !authorized || asleep || wpss_fatal) {
        return false;
    }
    if (last_launch_ms == 0ull) {
        return true;
    }
    return (now_ms >= last_launch_ms) &&
           ((now_ms - last_launch_ms) >= TB376FC_WIFI_PS_PROBE_MIN_INTERVAL_MS);
}

/* Persistent CRC-32 Wi-Fi forensic ring ("WFR1") surviving USB-DBG ring wraps */
#define TB376FC_WIFI_DIAG_RING_MAGIC             UINT32_C(0x31524657) /* "WFR1" LE */
#define TB376FC_WIFI_DIAG_RING_VERSION           UINT16_C(1)
#define TB376FC_WIFI_DIAG_RING_CAPACITY          UINT32_C(32)
#define TB376FC_WIFI_DIAG_SMEM_CAP               UINT32_C(80)

#define TB376FC_WIFI_DIAG_EVT_PS_TRANS           UINT8_C(1)
#define TB376FC_WIFI_DIAG_EVT_PS_EXIT            UINT8_C(2)
#define TB376FC_WIFI_DIAG_EVT_WMI_PS             UINT8_C(3)
#define TB376FC_WIFI_DIAG_EVT_ASSOC              UINT8_C(4)
#define TB376FC_WIFI_DIAG_EVT_TEARDOWN           UINT8_C(5)
#define TB376FC_WIFI_DIAG_EVT_SCAN_START         UINT8_C(6)
#define TB376FC_WIFI_DIAG_EVT_SCAN_ABORT         UINT8_C(7)
#define TB376FC_WIFI_DIAG_EVT_DHCP               UINT8_C(8)
#define TB376FC_WIFI_DIAG_EVT_WPSS_FATAL         UINT8_C(9)

#define TB376FC_WIFI_DIAG_FLAG_CONN              UINT8_C(1u << 0)
#define TB376FC_WIFI_DIAG_FLAG_AUTH              UINT8_C(1u << 1)
#define TB376FC_WIFI_DIAG_FLAG_SOC_AWAKE         UINT8_C(1u << 2)
#define TB376FC_WIFI_DIAG_FLAG_WMI_PS            UINT8_C(1u << 3)
#define TB376FC_WIFI_DIAG_FLAG_QMI_PS            UINT8_C(1u << 4)
#define TB376FC_WIFI_DIAG_FLAG_DP_INIT           UINT8_C(1u << 5)
#define TB376FC_WIFI_DIAG_FLAG_FATAL             UINT8_C(1u << 6)

typedef struct Tb376fcWifiDiagRec {
    uint64_t now_ms;    /* [0..7]   monotonic ms */
    uint32_t seq;       /* [8..11]  monotonic 1-based sequence */
    uint8_t  evt;       /* [12]     TB376FC_WIFI_DIAG_EVT_* */
    uint8_t  prev_st;   /* [13]     previous PS FSM state */
    uint8_t  new_st;    /* [14]     new PS FSM state */
    uint8_t  flags;     /* [15]     TB376FC_WIFI_DIAG_FLAG_* bitmask */
    uint32_t sk_bits;   /* [16..19] live SMP2P slave-kernel bits */
    uint32_t tx_sub;    /* [20..23] gDp.tx_submitted low32 */
    uint32_t tx_comp;   /* [24..27] gDp.tx_completed low32 */
    uint32_t rx_frames; /* [28..31] gDp.rx_frames low32 */
    uint32_t aux0;      /* [32..35] event-specific arg0 */
    uint32_t aux1;      /* [36..39] event-specific arg1 */
    uint32_t ce2_sh;    /* [40..43] CE2 shadow status HP */
    uint32_t crc32;     /* [44..47] IEEE 802.3 CRC-32 of bytes [0..43] */
} Tb376fcWifiDiagRec;

typedef struct Tb376fcWifiDiagRing {
    uint32_t magic;
    uint16_t version;
    uint16_t capacity;
    uint32_t total_written;
    uint32_t write_idx;
    uint32_t fatal_seen;
    uint32_t fatal_seq;
    uint32_t fatal_sk;
    uint32_t fatal_smem_len;
    char     fatal_smem626[TB376FC_WIFI_DIAG_SMEM_CAP];
    uint32_t hdr_crc32;
    uint32_t hdr_pad;
    Tb376fcWifiDiagRec records[TB376FC_WIFI_DIAG_RING_CAPACITY];
} Tb376fcWifiDiagRing;

static inline uint32_t tb376fc_wifi_diag_crc32(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = UINT32_C(0xffffffff);
    size_t i;
    for (i = 0u; i < len; ++i) {
        uint32_t b;
        crc ^= (uint32_t)p[i];
        for (b = 0u; b < 8u; ++b) {
            const uint32_t mask = (uint32_t)(-(int32_t)(crc & 1u));
            crc = (crc >> 1u) ^ (UINT32_C(0xedb88320) & mask);
        }
    }
    return crc ^ UINT32_C(0xffffffff);
}

static inline uint32_t tb376fc_wifi_diag_rec_crc(const Tb376fcWifiDiagRec *rec) {
    return tb376fc_wifi_diag_crc32(rec, offsetof(Tb376fcWifiDiagRec, crc32));
}

static inline uint32_t tb376fc_wifi_diag_hdr_crc(const Tb376fcWifiDiagRing *r) {
    return tb376fc_wifi_diag_crc32(r, offsetof(Tb376fcWifiDiagRing, hdr_crc32));
}

static inline void tb376fc_wifi_diag_copy_bytes(void *dst, const void *src, size_t n) {
    volatile uint8_t *d = (volatile uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    size_t i;
    for (i = 0u; i < n; ++i) {
        d[i] = s[i];
    }
}

static inline uint32_t tb376fc_wifi_diag_sanitize_str(
    const char *src,
    char *dst,
    size_t dst_cap) {
    size_t i = 0u;
    if (!dst || dst_cap == 0u) {
        return 0u;
    }
    if (src) {
        while (i + 1u < dst_cap && src[i] != '\0') {
            const uint8_t ch = (uint8_t)src[i];
            if (ch >= 0x20u && ch <= 0x7eu && ch != (uint8_t)'"') {
                dst[i] = (char)ch;
            } else {
                dst[i] = '_';
            }
            ++i;
        }
    }
    dst[i] = '\0';
    return (uint32_t)i;
}

static inline void tb376fc_wifi_diag_ring_init(Tb376fcWifiDiagRing *r) {
    if (!r) {
        return;
    }
    tb376fc_wifi_ps_zero(r, sizeof(*r));
    r->magic = TB376FC_WIFI_DIAG_RING_MAGIC;
    r->version = TB376FC_WIFI_DIAG_RING_VERSION;
    r->capacity = (uint16_t)TB376FC_WIFI_DIAG_RING_CAPACITY;
    r->hdr_crc32 = tb376fc_wifi_diag_hdr_crc(r);
}

/*
 * Append a CRC-32 protected record to the forensic ring.
 * Once fatal_seen is latched, non-fatal events are frozen out so pre-fatal PS/scan
 * transitions can NEVER be overwritten.
 */
static inline bool tb376fc_wifi_diag_ring_push(
    Tb376fcWifiDiagRing *r,
    const Tb376fcWifiDiagRec *in_rec) {
    Tb376fcWifiDiagRec rec;
    uint32_t slot;
    if (!r || !in_rec || r->magic != TB376FC_WIFI_DIAG_RING_MAGIC) {
        return false;
    }
    if (r->fatal_seen != 0u && in_rec->evt != TB376FC_WIFI_DIAG_EVT_WPSS_FATAL) {
        return false;
    }
    tb376fc_wifi_diag_copy_bytes(&rec, in_rec, sizeof(rec));
    r->total_written += 1u;
    rec.seq = r->total_written;
    rec.crc32 = tb376fc_wifi_diag_rec_crc(&rec);
    slot = r->write_idx % TB376FC_WIFI_DIAG_RING_CAPACITY;
    tb376fc_wifi_diag_copy_bytes(&r->records[slot], &rec, sizeof(rec));
    r->write_idx = (slot + 1u) % TB376FC_WIFI_DIAG_RING_CAPACITY;
    r->hdr_crc32 = tb376fc_wifi_diag_hdr_crc(r);
    return true;
}

static inline bool tb376fc_wifi_diag_ring_record_fatal(
    Tb376fcWifiDiagRing *r,
    const Tb376fcWifiDiagRec *in_rec,
    const char *smem626) {
    Tb376fcWifiDiagRec rec;
    uint32_t slot;
    if (!r || !in_rec || r->magic != TB376FC_WIFI_DIAG_RING_MAGIC) {
        return false;
    }
    if (r->fatal_seen != 0u) {
        return false; /* Keep original fatal record & pre-fatal history intact */
    }
    tb376fc_wifi_diag_copy_bytes(&rec, in_rec, sizeof(rec));
    rec.evt = TB376FC_WIFI_DIAG_EVT_WPSS_FATAL;
    rec.flags |= TB376FC_WIFI_DIAG_FLAG_FATAL;
    r->total_written += 1u;
    rec.seq = r->total_written;
    rec.crc32 = tb376fc_wifi_diag_rec_crc(&rec);
    slot = r->write_idx % TB376FC_WIFI_DIAG_RING_CAPACITY;
    tb376fc_wifi_diag_copy_bytes(&r->records[slot], &rec, sizeof(rec));
    r->write_idx = (slot + 1u) % TB376FC_WIFI_DIAG_RING_CAPACITY;
    r->fatal_seen = 1u;
    r->fatal_seq = rec.seq;
    r->fatal_sk = rec.sk_bits;
    r->fatal_smem_len = tb376fc_wifi_diag_sanitize_str(
        smem626, r->fatal_smem626, sizeof(r->fatal_smem626));
    r->hdr_crc32 = tb376fc_wifi_diag_hdr_crc(r);
    return true;
}

static inline bool tb376fc_wifi_diag_ring_verify(
    const Tb376fcWifiDiagRing *r,
    uint32_t *out_valid_recs,
    uint32_t *out_bad_recs) {
    uint32_t count;
    uint32_t start;
    uint32_t i;
    uint32_t valid = 0u;
    uint32_t bad = 0u;
    if (out_valid_recs) *out_valid_recs = 0u;
    if (out_bad_recs) *out_bad_recs = 0u;
    if (!r || r->magic != TB376FC_WIFI_DIAG_RING_MAGIC ||
        r->version != TB376FC_WIFI_DIAG_RING_VERSION ||
        r->capacity != TB376FC_WIFI_DIAG_RING_CAPACITY) {
        return false;
    }
    if (r->hdr_crc32 != tb376fc_wifi_diag_hdr_crc(r)) {
        return false;
    }
    count = (r->total_written < TB376FC_WIFI_DIAG_RING_CAPACITY)
                ? r->total_written
                : TB376FC_WIFI_DIAG_RING_CAPACITY;
    start = (r->total_written < TB376FC_WIFI_DIAG_RING_CAPACITY)
                ? 0u
                : (r->write_idx % TB376FC_WIFI_DIAG_RING_CAPACITY);
    for (i = 0u; i < count; ++i) {
        const Tb376fcWifiDiagRec *rec =
            &r->records[(start + i) % TB376FC_WIFI_DIAG_RING_CAPACITY];
        if (rec->crc32 == tb376fc_wifi_diag_rec_crc(rec)) {
            valid += 1u;
        } else {
            bad += 1u;
        }
    }
    if (out_valid_recs) *out_valid_recs = valid;
    if (out_bad_recs) *out_bad_recs = bad;
    return (bad == 0u);
}

/* Copy up to max_out most recent records in chronological order (oldest -> newest) */
static inline uint32_t tb376fc_wifi_diag_ring_copy_tail(
    const Tb376fcWifiDiagRing *r,
    Tb376fcWifiDiagRec *out_recs,
    uint32_t max_out) {
    uint32_t total;
    uint32_t take;
    uint32_t start;
    uint32_t i;
    if (!r || !out_recs || max_out == 0u || r->magic != TB376FC_WIFI_DIAG_RING_MAGIC) {
        return 0u;
    }
    total = (r->total_written < TB376FC_WIFI_DIAG_RING_CAPACITY)
                ? r->total_written
                : TB376FC_WIFI_DIAG_RING_CAPACITY;
    take = (total < max_out) ? total : max_out;
    start = (r->write_idx + TB376FC_WIFI_DIAG_RING_CAPACITY - take) %
            TB376FC_WIFI_DIAG_RING_CAPACITY;
    for (i = 0u; i < take; ++i) {
        tb376fc_wifi_diag_copy_bytes(
            &out_recs[i],
            &r->records[(start + i) % TB376FC_WIFI_DIAG_RING_CAPACITY],
            sizeof(Tb376fcWifiDiagRec));
    }
    return take;
}

/*
 * Destination SRNG producer-pointer (HP) & descriptor-validity guards:
 *   - Matches stock qca_cld3_wcn7750.ko hal_srng_access_start (0x281d4..0x281e0): when a
 *     DMA-coherent shadow HP is mapped (DST_HP_ADDR + MISC=0x40), trust *shadow_va strictly
 *     so HW AXI DMA write-ordering guarantees desc[0..31] landed before HP becomes visible.
 *   - If an entry still unpacks invalid/zero (e.g. cookie==0 on WBM2SW0 or all-zero RX desc),
 *     hold TP without zeroing desc for up to TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX polls, then
 *     advance on the (max+1)th consecutive invalid poll so a corrupt HW entry cannot wedge the ring.
 */
#define TB376FC_WIFI_DP_TXC_INVALID_RETRY_MAX UINT32_C(16)

typedef enum Tb376fcWifiDpTxcAction {
    TB376FC_WIFI_DP_TXC_CONSUME_OK   = 0u,
    TB376FC_WIFI_DP_TXC_RETRY_HOLD   = 1u,
    TB376FC_WIFI_DP_TXC_SKIP_INVALID = 2u
} Tb376fcWifiDpTxcAction;

static inline uint32_t tb376fc_wifi_dp_dst_srng_select_hp(
    int has_shadow,
    uint32_t shadow_hp,
    uint32_t mmio_hp,
    uint32_t cur_tp_dwords,
    uint32_t ring_dwords) {
    const uint32_t raw_hp = (has_shadow != 0) ? shadow_hp : mmio_hp;
    if (ring_dwords == 0u || raw_hp == UINT32_C(0xffffffff) ||
        raw_hp >= ring_dwords || raw_hp == cur_tp_dwords) {
        return cur_tp_dwords;
    }
    return raw_hp;
}

static inline uint32_t tb376fc_wifi_dp_txc_decide(
    int unpacked_ok,
    uint32_t *retry_count,
    uint32_t retry_max) {
    if (unpacked_ok != 0) {
        if (retry_count) {
            *retry_count = 0u;
        }
        return (uint32_t)TB376FC_WIFI_DP_TXC_CONSUME_OK;
    }
    if (retry_count) {
        if (*retry_count < retry_max) {
            (*retry_count)++;
            return (uint32_t)TB376FC_WIFI_DP_TXC_RETRY_HOLD;
        }
        *retry_count = 0u;
    }
    return (uint32_t)TB376FC_WIFI_DP_TXC_SKIP_INVALID;
}

/*
 * Reconcile one WBM2SW0 TX completion descriptor (CONSUME_OK or SKIP_INVALID)
 * against tx_in_flight[], tx_submitted, tx_completed, tx_acked, and tx_err:
 *   - Never writes out of bounds on tx_in_flight[] (requires 1 <= cookie <= tx_buf_count).
 *   - Never lets *tx_completed exceed tx_submitted (zero uint64 underflow risk).
 *   - On SKIP_INVALID, clears any matching in-flight slot, increments *tx_err, and
 *     credits *tx_completed when matching an in-flight slot (or cookie==0/OOR while
 *     *tx_completed < tx_submitted) so a corrupt WBM entry cannot permanently lock out
 *     S2Idle Wi-Fi power-save.
 */
static inline void tb376fc_wifi_dp_txc_account(
    uint32_t txc_action,
    uint32_t cookie,
    uint8_t tqm_release_reason,
    uint8_t wbm_internal_err,
    uint8_t *tx_in_flight,
    uint32_t tx_buf_count,
    uint64_t tx_submitted,
    uint64_t *tx_completed,
    uint64_t *tx_acked,
    uint64_t *tx_err) {
    bool valid_cookie;
    bool was_in_flight = false;
    if (!tx_completed || !tx_acked || !tx_err) {
        return;
    }
    valid_cookie = (tx_in_flight != NULL && cookie >= 1u && cookie <= tx_buf_count);
    if (valid_cookie) {
        was_in_flight = (tx_in_flight[cookie - 1u] != 0u);
        tx_in_flight[cookie - 1u] = 0u;
    }
    if (txc_action == (uint32_t)TB376FC_WIFI_DP_TXC_CONSUME_OK) {
        if (*tx_completed < tx_submitted && (!valid_cookie || was_in_flight)) {
            *tx_completed += UINT64_C(1);
        }
        if (tqm_release_reason == 0u && wbm_internal_err == 0u) {
            *tx_acked += UINT64_C(1);
        } else {
            *tx_err += UINT64_C(1);
        }
    } else if (txc_action == (uint32_t)TB376FC_WIFI_DP_TXC_SKIP_INVALID) {
        *tx_err += UINT64_C(1);
        if (*tx_completed < tx_submitted && (!valid_cookie || was_in_flight)) {
            *tx_completed += UINT64_C(1);
        }
    }
}

/*
 * Post-VDEV_STOP / PEER_DELETE / VDEV_DOWN teardown reconciliation:
 * clears any remaining flushed TX slots in tx_in_flight[] and brings *tx_completed
 * up to tx_submitted so S2Idle Wi-Fi power-save idleness checks are never wedged.
 * Returns the number of stale in-flight slots cleared.
 */
static inline uint32_t tb376fc_wifi_dp_tx_reconcile_teardown(
    uint8_t *tx_in_flight,
    uint32_t tx_buf_count,
    uint64_t tx_submitted,
    uint64_t *tx_completed) {
    uint32_t cleared = 0u;
    if (tx_in_flight) {
        for (uint32_t i = 0u; i < tx_buf_count; ++i) {
            if (tx_in_flight[i] != 0u) {
                tx_in_flight[i] = 0u;
                ++cleared;
            }
        }
    }
    if (tx_completed && *tx_completed < tx_submitted) {
        *tx_completed = tx_submitted;
    }
    return cleared;
}

/*
 * Check whether a specific TX cookie (1..tx_buf_count) has completed on WBM2SW0.
 * Used by EAPOL M4 / Group Key M2 to wait on its own frame instead of global tx_completed.
 */
static inline bool tb376fc_wifi_dp_tx_cookie_completed(
    const uint8_t *tx_in_flight,
    uint32_t tx_buf_count,
    uint32_t cookie) {
    if (!tx_in_flight || cookie == 0u || cookie > tx_buf_count) {
        return false;
    }
    return (tx_in_flight[cookie - 1u] == 0u);
}

/*
 * Gate WMI_VDEV_INSTALL_KEY after EAPOL TX: never install PTK/GTK when a required
 * EAPOL response (M4 / Group M2) failed to enqueue onto SW2TCL1 (cookie == 0).
 */
static inline bool tb376fc_wifi_eapol_tx_should_install_keys(
    bool send_required,
    uint32_t eapol_cookie) {
    return (!send_required || eapol_cookie != 0u);
}

/*
 * Accept 802.11 Deauth/Disassoc RX frames while either associated or running an
 * active VDEV handshake (e.g. WPA2 4-way prior to connected=true).
 */
static inline bool tb376fc_wifi_mgmt_deauth_rx_active(
    bool connected,
    bool vdev_started) {
    return (connected || vdev_started);
}

/*
 * Copy-Engine (CE) RX gather reassembly with 3-state segment status:
 * distinguishes empty ring (EMPTY) from oversized/dropped segment (DROPPED).
 * On any dropped segment (first or continuation), drains remaining gather tail
 * segments until !gather and discards the entire truncated frame.
 */
#define TB376FC_WIFI_CE_GATHER_MAX_SEGS UINT32_C(64)

typedef enum Tb376fcWifiCeSegStatus {
    TB376FC_WIFI_CE_SEG_EMPTY   = 0u,
    TB376FC_WIFI_CE_SEG_OK      = 1u,
    TB376FC_WIFI_CE_SEG_DROPPED = 2u
} Tb376fcWifiCeSegStatus;

typedef Tb376fcWifiCeSegStatus (*Tb376fcWifiCeReapSegFn)(
    void *ctx,
    uint8_t *out_buf,
    size_t out_cap,
    size_t *out_len,
    bool *out_gather);

typedef void (*Tb376fcWifiCeDelayFn)(void *ctx);

static inline bool tb376fc_wifi_ce_reassemble_one(
    Tb376fcWifiCeReapSegFn reap_seg,
    Tb376fcWifiCeDelayFn delay_fn,
    void *ctx,
    uint8_t *out_buf,
    size_t out_cap,
    size_t *out_len,
    uint32_t spin_max) {
    size_t total = 0u;
    bool gather = false;
    bool dropped = false;
    uint32_t segs = 0u;
    Tb376fcWifiCeSegStatus st;
    if (!reap_seg || !out_buf || !out_len || out_cap == 0u) {
        if (out_len) {
            *out_len = 0u;
        }
        return false;
    }
    st = reap_seg(ctx, out_buf, out_cap, &total, &gather);
    if (st == TB376FC_WIFI_CE_SEG_EMPTY) {
        *out_len = 0u;
        return false;
    }
    if (st == TB376FC_WIFI_CE_SEG_DROPPED) {
        dropped = true;
        total = 0u;
    }
    while (gather && segs < TB376FC_WIFI_CE_GATHER_MAX_SEGS) {
        bool got_next = false;
        ++segs;
        for (uint32_t spin = 0u; spin < spin_max; ++spin) {
            size_t seg_len = 0u;
            bool next_gather = false;
            uint8_t *dst = dropped ? NULL : (out_buf + total);
            size_t cap = dropped ? 0u : (out_cap - total);
            st = reap_seg(ctx, dst, cap, &seg_len, &next_gather);
            if (st == TB376FC_WIFI_CE_SEG_OK) {
                if (!dropped && seg_len <= (out_cap - total)) {
                    total += seg_len;
                } else {
                    dropped = true;
                }
                gather = next_gather;
                got_next = true;
                break;
            }
            if (st == TB376FC_WIFI_CE_SEG_DROPPED) {
                dropped = true;
                gather = next_gather;
                got_next = true;
                break;
            }
            if (delay_fn) {
                delay_fn(ctx);
            }
        }
        if (!got_next) {
            dropped = true;
            break;
        }
    }
    if (gather || dropped || total == 0u) {
        *out_len = 0u;
        return false;
    }
    *out_len = total;
    return true;
}

/*
 * S2Idle heartbeat log filter ([tb376fc-wifi-hb]):
 *   - Awake: always log (10 s cadence from caller).
 *   - Any fault (WPSS fatal, SMP2P FATAL bit, or >= 64 TX in-flight) or state transition
 *     (sk, fat, ps fsm/soc/wmi/qmi, conn/auth, tx_err): always log immediately.
 *   - Clean steady S2Idle (ps=2 fat=0, unchanged state):
 *       * standby_log_enabled == true:  throttle to >= 60 s diagnostic breadcrumb.
 *       * standby_log_enabled == false: 0 log chatter (avoids waking USB-DBG TX every 10 s).
 */
#define TB376FC_WIFI_HB_AWAKE_PERIOD_MS      UINT64_C(10000)
#define TB376FC_WIFI_HB_SLEEP_STANDBY_LOG_MS UINT64_C(60000)

typedef struct Tb376fcWifiHbSnapshot {
    uint32_t sk_bits;
    uint32_t fatal_seen;
    uint32_t fsm_state;
    uint32_t soc_awake;
    uint32_t wmi_ps_active;
    uint32_t qmi_ps_active;
    uint32_t connected;
    uint32_t authorized;
    uint32_t in_flight;
    uint64_t tx_err;
} Tb376fcWifiHbSnapshot;

typedef struct Tb376fcWifiHbFilter {
    bool                  has_prev;
    uint64_t              last_log_ms;
    Tb376fcWifiHbSnapshot prev;
} Tb376fcWifiHbFilter;

static inline void tb376fc_wifi_hb_filter_init(Tb376fcWifiHbFilter *flt) {
    if (!flt) return;
    flt->has_prev = false;
    flt->last_log_ms = UINT64_C(0);
    flt->prev.sk_bits = 0u;
    flt->prev.fatal_seen = 0u;
    flt->prev.fsm_state = 0u;
    flt->prev.soc_awake = 0u;
    flt->prev.wmi_ps_active = 0u;
    flt->prev.qmi_ps_active = 0u;
    flt->prev.connected = 0u;
    flt->prev.authorized = 0u;
    flt->prev.in_flight = 0u;
    flt->prev.tx_err = UINT64_C(0);
}

static inline bool tb376fc_wifi_hb_should_log(
    Tb376fcWifiHbFilter *flt,
    const Tb376fcWifiHbSnapshot *cur,
    bool is_asleep,
    bool fault_active,
    bool standby_log_enabled,
    uint64_t now_ms) {
    bool fault;
    bool state_changed;
    bool should_log = false;
    if (!flt || !cur) {
        return false;
    }
    fault = fault_active || (cur->fatal_seen != 0u) || (cur->in_flight >= 64u);
    state_changed =
        !flt->has_prev ||
        cur->sk_bits       != flt->prev.sk_bits ||
        cur->fatal_seen    != flt->prev.fatal_seen ||
        cur->fsm_state     != flt->prev.fsm_state ||
        cur->soc_awake     != flt->prev.soc_awake ||
        cur->wmi_ps_active != flt->prev.wmi_ps_active ||
        cur->qmi_ps_active != flt->prev.qmi_ps_active ||
        cur->connected     != flt->prev.connected ||
        cur->authorized    != flt->prev.authorized ||
        cur->tx_err        != flt->prev.tx_err;

    if (!is_asleep || fault || state_changed) {
        should_log = true;
    } else if (standby_log_enabled) {
        should_log = (now_ms >= flt->last_log_ms) &&
                     ((now_ms - flt->last_log_ms) >= TB376FC_WIFI_HB_SLEEP_STANDBY_LOG_MS);
    }

    if (should_log) {
        flt->prev = *cur;
        flt->has_prev = true;
        flt->last_log_ms = now_ms;
    }
    return should_log;
}

/*
 * Suppress routine S2Idle M_SCAN_DONE (ev=10) event-pipe/KEV IOLog chatter so the
 * 20 s wifid watchdog completion neither burns diagnostic log budgets nor wakes
 * USB-DBG TX during standby, while preserving all awake logs and critical sleep-time
 * link/assoc/power events.
 */
#define TB376FC_WIFI_PS_EV_SCAN_DONE         UINT32_C(10)

static inline bool tb376fc_wifi_ps_should_log_evpipe_tx(
    uint32_t event_code,
    uint32_t delivered,
    bool is_key_ev,
    bool is_asleep) {
    if (is_asleep && event_code == TB376FC_WIFI_PS_EV_SCAN_DONE) {
        return false;
    }
    return (delivered > 0u) || is_key_ev;
}

/*
 * Touch-active deferral for unassociated periodic background RF rescans:
 *   - While touch is active or occurred within TB376FC_WIFI_PS_BG_SCAN_TOUCH_WINDOW_MS (2s),
 *     defer unassociated periodic background RF rescans by TB376FC_WIFI_PS_BG_SCAN_TOUCH_DEFER_MS
 *     (5s) so 4.5s WCN7750 RF sweeps do not contend with live UI gestures.
 *   - NEVER defers foreground scans (empty cache waiting on M_SCAN_DONE), associated scans
 *     (roaming/beacon maintenance), or explicit interactive/Settings scan requests.
 */
#define TB376FC_WIFI_PS_BG_SCAN_TOUCH_WINDOW_MS  UINT64_C(2000)
#define TB376FC_WIFI_PS_BG_SCAN_TOUCH_DEFER_MS   UINT64_C(5000)

typedef struct Tb376fcWifiPsTouchGate {
    uint32_t initialized;
    uint32_t last_touch_seq;
    uint64_t last_touch_ms;
    uint32_t touch_deferred_count;
} Tb376fcWifiPsTouchGate;

static inline void tb376fc_wifi_ps_touch_gate_init(
    Tb376fcWifiPsTouchGate *g,
    uint32_t initial_seq) {
    if (!g) {
        return;
    }
    tb376fc_wifi_ps_zero(g, sizeof(*g));
    g->initialized = 1u;
    g->last_touch_seq = initial_seq;
}

static inline bool tb376fc_wifi_ps_touch_gate_sample(
    Tb376fcWifiPsTouchGate *g,
    uint32_t cur_seq,
    uint32_t active_fingers,
    uint64_t now_ms) {
    if (!g) {
        return active_fingers > 0u;
    }
    const uint64_t stamp_ms = (now_ms != 0ull) ? now_ms : 1ull;
    if (g->initialized == 0u) {
        g->initialized = 1u;
        g->last_touch_seq = cur_seq;
        if (active_fingers > 0u) {
            g->last_touch_ms = stamp_ms;
            return true;
        }
        return false;
    }
    if (cur_seq != g->last_touch_seq || active_fingers > 0u) {
        g->last_touch_seq = cur_seq;
        g->last_touch_ms = stamp_ms;
        return true;
    }
    return (g->last_touch_ms != 0ull) &&
           (now_ms >= g->last_touch_ms) &&
           ((now_ms - g->last_touch_ms) < TB376FC_WIFI_PS_BG_SCAN_TOUCH_WINDOW_MS);
}

static inline bool tb376fc_wifi_ps_should_defer_bg_scan_for_touch(
    Tb376fcWifiPsTouchGate *g,
    bool associated,
    bool is_foreground,
    bool is_interactive,
    bool touch_recent,
    uint64_t now_ms,
    uint64_t *io_after_ms) {
    if (associated || is_foreground || is_interactive || !touch_recent) {
        return false;
    }
    if (io_after_ms) {
        const uint64_t defer_until = now_ms + TB376FC_WIFI_PS_BG_SCAN_TOUCH_DEFER_MS;
        if (defer_until > *io_after_ms) {
            *io_after_ms = defer_until;
        }
    }
    if (g) {
        g->touch_deferred_count += 1u;
    }
    return true;
}

/* Lock-free CAS log-budget consumer: prevents concurrent uint32_t underflow to UINT32_MAX. */
static inline bool tb376fc_wifi_consume_log_budget(volatile uint32_t *budget) {
    if (!budget) {
        return false;
    }
    uint32_t cur = __atomic_load_n(budget, __ATOMIC_RELAXED);
    while (cur > 0u) {
        if (__atomic_compare_exchange_n(
                budget, &cur, cur - 1u, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
            return true;
        }
    }
    return false;
}

/* Associated DHCP poll gate: skip 2 Hz ifnet address-list alloc/free during S2Idle once IPv4 is logged. */
static inline bool tb376fc_wifi_ps_should_poll_dhcp(
    bool connected,
    bool authorized,
    bool dhcp_ip_logged,
    bool is_asleep,
    uint64_t now_ms,
    uint64_t last_dhcp_poll_ms) {
    if (!connected || !authorized) {
        return false;
    }
    if (is_asleep && dhcp_ip_logged) {
        return false;
    }
    return (now_ms >= last_dhcp_poll_ms + UINT64_C(500));
}

/* RX buffer paddr validator: enforces pool bounds, optional stride alignment, and tail room. */
static inline bool tb376fc_wifi_dp_validate_rx_paddr(
    uint64_t paddr,
    uint64_t pool_iova,
    uint64_t pool_bytes,
    uint32_t stride,
    uint32_t min_tail_bytes,
    uint64_t *out_off) {
    if (min_tail_bytes == 0u || pool_bytes < (uint64_t)min_tail_bytes) {
        return false;
    }
    if (paddr < pool_iova) {
        return false;
    }
    const uint64_t off = paddr - pool_iova;
    if (off > (pool_bytes - (uint64_t)min_tail_bytes)) {
        return false;
    }
    if (stride > 0u && (off % (uint64_t)stride) != 0ull) {
        return false;
    }
    if (out_off) {
        *out_off = off;
    }
    return true;
}

/* RXDMA refill ring-full guard: tp_words is hardware tail in 32-bit words (2 words/entry). */
static inline bool tb376fc_wifi_rxdma_can_replenish(
    uint32_t hp_idx,
    uint32_t tp_words,
    uint32_t nentries) {
    if (nentries < 2u || hp_idx >= nentries) {
        return false;
    }
    const uint32_t next_hp = (hp_idx + 1u) % nentries;
    const uint32_t tp_idx = (tp_words >> 1u) % nentries;
    return next_hp != tp_idx;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_WIFI_PS_H */
