/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Live Bidirectional H4 HCI Translator & Multiplexer
 * Bridges Apple 24A446 bluetoothd (Skywalk NEXUS_TYPE_KERNEL_PIPE com.apple.uart.sk.bluetooth)
 * <-> Physical Qualcomm WCN7750 ("Orne") 3.2 Mbps HSUART.
 *
 * Strictly freestanding C11, -mgeneral-regs-only, 0 FP/SIMD, 0 libc builtins.
 */
#ifndef TB376FC_BT_HCI_BRIDGE_H
#define TB376FC_BT_HCI_BRIDGE_H

#include <stddef.h>
#include <stdint.h>
#include "Tb376fcBtMsbc.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TB376FC_BT_BRIDGE_H4_CMD        0x01u
#define TB376FC_BT_BRIDGE_H4_ACL        0x02u
#define TB376FC_BT_BRIDGE_H4_SCO        0x03u
#define TB376FC_BT_BRIDGE_H4_EVT        0x04u
#define TB376FC_BT_BRIDGE_H4_ISO        0x05u

#define TB376FC_BT_BRIDGE_IBS_SLEEP_IND 0xFEu
#define TB376FC_BT_BRIDGE_IBS_WAKE_IND  0xFDu
#define TB376FC_BT_BRIDGE_IBS_WAKE_ACK  0xFCu

#define TB376FC_BT_BRIDGE_MAX_PKT       4112u
#define TB376FC_BT_BRIDGE_TXQ_CAP       65536u
#define TB376FC_BT_BRIDGE_RXQ_CAP       65536u
#define TB376FC_BT_BRIDGE_MAX_VSC_TRACK 64u
#define TB376FC_BT_BRIDGE_MAX_ERR_TRACK 32u
#define TB376FC_BT_BRIDGE_MAX_ADV_HDLS  16u
#define TB376FC_BT_BRIDGE_MAX_LE_CONNS  16u
#define TB376FC_BT_BRIDGE_MAX_CLASSIC_CONNS 8u

/* VSC handling policy (boot-arg tb376fc-bt-vsc-mode=0|1|2):
 *   0 = smart default (return status=0x00 for write/config VSCs, structured/0x00 replies)
 *   1 = always return Command_Complete(status=0x00, no extra params)
 *   2 = always return Command_Complete(status=0x01 Unknown HCI Command)
 */
#define TB376FC_BT_VSC_MODE_SMART       0u
#define TB376FC_BT_VSC_MODE_ALWAYS_OK   1u
#define TB376FC_BT_VSC_MODE_UNKNOWN_CMD 2u

typedef struct Tb376fcBtRingBuf {
    uint8_t *buf;
    uint32_t cap;
    uint32_t head;
    uint32_t tail;
    uint32_t count;
    uint32_t drops;
} Tb376fcBtRingBuf;

typedef struct Tb376fcBtH4Reasm {
    uint8_t  pkt[TB376FC_BT_BRIDGE_MAX_PKT];
    uint32_t len;
    uint32_t expected;
    uint8_t  in_pkt;
    uint8_t  discarding;
    uint32_t discard_rem;
    uint32_t bad_syncs;
} Tb376fcBtH4Reasm;

typedef struct Tb376fcBtVscRecord {
    uint16_t opcode;
    uint8_t  plen;
    uint8_t  status_sent;
    uint8_t  subop;
    uint32_t count;
} Tb376fcBtVscRecord;

typedef struct Tb376fcBtErrTrack {
    uint32_t key;   /* (opcode << 8) | status */
    uint32_t count;
} Tb376fcBtErrTrack;

typedef struct Tb376fcBtSmpSlot {
    uint16_t hdl;
    uint8_t  active;
    uint8_t  own_bridged;
    uint8_t  role;
    uint8_t  peer_addr_type;
    uint8_t  peer_addr[6];
    uint8_t  bt_iat;
    uint8_t  bt_ia[6];
    uint8_t  smp_state;
    uint8_t  swallow_nocp;
    uint8_t  phy_update_seen;
    uint8_t  phy_req_sent;
    uint8_t  smp_non_jw;
    uint8_t  preq_bt[7];
    uint8_t  preq_air[7];
    uint8_t  pres_air[7];
    uint8_t  pres_bt[7];
    uint8_t  mrand_air[16];
    uint8_t  sconfirm_air[16];
    uint8_t  srand_air[16];
} Tb376fcBtSmpSlot;

#define TB376FC_BT_BRIDGE_CC_MAP_CAP    16u
#define TB376FC_BT_BRIDGE_MAX_SCO_HDLS  4u
#define TB376FC_BT_BRIDGE_SCO_STAGE_CAP 2048u
#define TB376FC_BT_BRIDGE_SCO_PLEN_Q_CAP 32u
#define TB376FC_BT_SCO_CTS_MAX_TRIPS     3u
#define TB376FC_BT_SCO_CTS_HEALTHY_PKTS  100u
#define TB376FC_BT_PEN_MAX_SLOTS        8u
#define TB376FC_BT_PEN_MAX_REPORTS      12u
#define TB376FC_BT_PEN_MAX_ADV_BDS      4u
#define TB376FC_BT_PEN_ATT_BUF_CAP      512u
#define TB376FC_BT_PEN_RMAP_CAP         384u
#define TB376FC_BT_RPA_PEER_CACHE_CAP   4u

typedef struct Tb376fcBtPenReportRef {
    uint16_t decl_hdl;
    uint16_t val_hdl;
    uint16_t ref_desc_hdl;
} Tb376fcBtPenReportRef;

typedef struct Tb376fcBtPenSlot {
    uint16_t hdl;
    uint8_t  active;
    uint8_t  is_pnp_ap501u;
    uint8_t  has_report3_map_sig;
    uint8_t  is_adv_ap501u;
    uint8_t  is_non_pen;
    uint8_t  encrypted;
    uint8_t  gatt_disc_seen;
    uint8_t  verified;
    uint8_t  report3_inband_id; /* 0=dedicated {0x03,1} (1B), 1=muxed {0x00,1} (2B {0x03,mask}), 2=auto */
    uint8_t  ntf_diag_logged;
    uint8_t  batt_valid;
    uint8_t  batt_pct;
    uint8_t  peer_addr[6];
    uint16_t pnp_val_hdl;
    uint16_t report_map_val_hdl;
    uint16_t report3_val_hdl;
    uint16_t batt_val_hdl;
    uint8_t  pending_op;
    uint16_t pending_uuid16;
    uint16_t pending_handle;
    uint16_t pending_offset;
    uint8_t  report_count;
    Tb376fcBtPenReportRef reports[TB376FC_BT_PEN_MAX_REPORTS];
    uint8_t  rx_active;
    uint16_t rx_expected;
    uint16_t rx_len;
    uint8_t  rx_buf[TB376FC_BT_PEN_ATT_BUF_CAP];
    uint8_t  tx_active;
    uint16_t tx_expected;
    uint16_t tx_len;
    uint8_t  tx_buf[64];
    uint16_t rmap_len;
    uint8_t  rmap_buf[TB376FC_BT_PEN_RMAP_CAP];
} Tb376fcBtPenSlot;

typedef void (*Tb376fcBtBridgeLogFn)(void *ctx, const char *line);

typedef struct Tb376fcBtHciBridge {
    /* Byte queues:
     *   uart_tx_q : complete H4 packets destined for physical QCA Orne UART
     *   host_rx_q : complete H4 packets destined for Apple bluetoothd Skywalk RX ring
     */
    uint8_t          uart_tx_storage[TB376FC_BT_BRIDGE_TXQ_CAP];
    uint8_t          host_rx_storage[TB376FC_BT_BRIDGE_RXQ_CAP];
    Tb376fcBtRingBuf uart_tx_q;
    Tb376fcBtRingBuf host_rx_q;

    Tb376fcBtH4Reasm host_tx_reasm;
    Tb376fcBtH4Reasm uart_rx_reasm;

    uint8_t          local_bd_addr[6]; /* LSB-first */
    uint8_t          bt_rand_addr[6];  /* LSB-first: last 0x2005 Random_Address from bluetoothd */
    uint8_t          bt_rand_addr_valid;
    uint8_t          init_rand_addr[6]; /* LSB-first: snapshot of bt_rand_addr at 0x2043 TX */
    uint8_t          init_own_forced_public; /* 1 if active 0x2043 rewrote own:1/3->0 */
    uint8_t          last_fal_valid;
    uint8_t          last_fal_at;
    uint8_t          last_fal_bd[6];
    uint8_t          fal_entry_count;
    uint8_t          rpa_peer_count;
    uint8_t          rpa_peer_bd[TB376FC_BT_RPA_PEER_CACHE_CAP][6];
    uint8_t          vsc_mode;
    uint8_t          ext_le_active;
    uint8_t          has_random_addr;
    uint8_t          le_scan_active;
    uint8_t          le_scan_params_set;
    uint8_t          le_scan_last_valid;
    uint8_t          le_scan_last_own;
    uint8_t          le_scan_last_fp;
    uint8_t          le_scan_last_type;
    uint8_t          le_scan_last_raw_en;
    uint8_t          classic_scan_enable;
    uint16_t         le_scan_last_iv;
    uint16_t         le_scan_last_win;
    uint8_t          le_scan_host_valid;
    uint8_t          le_scan_host_type;
    uint16_t         le_scan_host_iv;
    uint16_t         le_scan_host_win;
    uint16_t         le_scan_saved_dur;
    uint16_t         le_scan_saved_per;
    uint32_t         fe37_rx_count;
    uint32_t         fe29_rx_count;
    uint8_t          le_mask_logged;
    uint8_t          olympic_scan_log_budget;

    uint64_t         le_event_mask;
    uint64_t         le_conn_mask; /* Legacy fast bitmask for LE handles 0..63 */
    uint16_t         le_conn_hdls[TB376FC_BT_BRIDGE_MAX_LE_CONNS]; /* Full 12-bit LE handle table (0x0000..0x0EFF) */
    uint8_t          le_conn_count;
    uint16_t         classic_conn_hdls[TB376FC_BT_BRIDGE_MAX_CLASSIC_CONNS]; /* Active Classic BR/EDR ACL handles */
    uint8_t          classic_conn_bd[TB376FC_BT_BRIDGE_MAX_CLASSIC_CONNS][6]; /* Peer BD_ADDR per Classic ACL handle */
    uint8_t          classic_conn_count;
    Tb376fcBtSmpSlot smp_slots[TB376FC_BT_BRIDGE_MAX_LE_CONNS];

    /* LE link establishment radio-starvation guard (prevents rsn=0x3e on real BLE mice):
     * pauses active 0x2042 scan and defers concurrent 2nd 0x2043 until the newly connected
     * handle finishes its initial 6-event establishment window (evt=0x0C/0x05/le_sub=0x04/ACL RX)
     * or auto-expires after TB376FC_BT_LE_EST_TIMEOUT_MS (~5 s). */
    uint16_t         le_establishing_hdl; /* 0xFFFFu when none */
    uint8_t          le_scan_paused_for_est;
    uint8_t          le_scan_saved_fdup;
    uint8_t          deferred_2043_valid;
    uint8_t          deferred_2043_own_forced_public;
    uint8_t          suppressed_2043_active;
    uint8_t          deferred_2043_len;
    uint16_t         deferred_2043_orig_op;
    uint8_t          deferred_2043_pkt[32];
    uint8_t          le_est_timer_armed;
    uint8_t          has_tick_ms;
    uint64_t         le_est_start_ms;
    uint64_t         last_tick_ms;

    /* Pending translations (Controller -> Host response fixups, FIFO order) */
    uint32_t         swallow_random_addr_cc;
    uint32_t         swallow_ext_scan_params_cc;
    uint32_t         swallow_ext_adv_rand_addr_cc;
    uint32_t         swallow_reject_sco_cs;
    uint32_t         swallow_le_buf_v1_cc;
    uint32_t         swallow_set_phy_cs;
    uint16_t         map_ext_scan_params_q[TB376FC_BT_BRIDGE_CC_MAP_CAP];
    uint8_t          map_ext_scan_params_head;
    uint8_t          map_ext_scan_params_count;
    uint16_t         map_ext_scan_enable_q[TB376FC_BT_BRIDGE_CC_MAP_CAP];
    uint8_t          map_ext_scan_enable_head;
    uint8_t          map_ext_scan_enable_count;
    uint16_t         map_fal_add_q[TB376FC_BT_BRIDGE_CC_MAP_CAP];
    uint8_t          map_fal_subop_q[TB376FC_BT_BRIDGE_CC_MAP_CAP];
    uint8_t          map_fal_add_head;
    uint8_t          map_fal_add_count;
    uint16_t         map_le_create_conn_q[TB376FC_BT_BRIDGE_CC_MAP_CAP];
    uint8_t          map_le_create_conn_head;
    uint8_t          map_le_create_conn_count;
    uint16_t         map_classic_create_conn_q[TB376FC_BT_BRIDGE_CC_MAP_CAP];
    uint8_t          map_classic_create_conn_head;
    uint8_t          map_classic_create_conn_count;
    uint16_t         map_sync_conn_q[TB376FC_BT_BRIDGE_CC_MAP_CAP];
    uint8_t          map_sync_conn_head;
    uint8_t          map_sync_conn_count;

    /* HFP SCO-over-HCI (0x0428->0x043D / 0x0429->0x043E + SW mSBC + CVSD NBS PCM) */
    uint8_t          sco_hci_enabled;
    uint8_t          sco_cts_tripped;
    uint8_t          sco_cts_consec_aborts;
    uint8_t          sco_cts_aborted_count;
    uint16_t         sco_cts_aborted_hdls[TB376FC_BT_BRIDGE_MAX_SCO_HDLS];
    uint32_t         sco_healthy_pkts;
    uint8_t          sco_active_count;
    uint16_t         sco_active_hdls[TB376FC_BT_BRIDGE_MAX_SCO_HDLS];
    uint8_t          sco_peer_bd[TB376FC_BT_BRIDGE_MAX_SCO_HDLS][6];
    uint16_t         sco_tx_air_len[TB376FC_BT_BRIDGE_MAX_SCO_HDLS];
    uint16_t         sco_rx_air_len[TB376FC_BT_BRIDGE_MAX_SCO_HDLS];
    uint16_t         sco_tx_host_len[TB376FC_BT_BRIDGE_MAX_SCO_HDLS];
    uint16_t         sco_rx_host_len[TB376FC_BT_BRIDGE_MAX_SCO_HDLS];
    uint8_t          sco_sw_msbc[TB376FC_BT_BRIDGE_MAX_SCO_HDLS];
    uint8_t          sco_cvsd_pcm[TB376FC_BT_BRIDGE_MAX_SCO_HDLS];
    uint8_t          sco_pending_sw_msbc;
    uint8_t          sco_pending_cvsd_pcm;
    uint8_t          sco_msbc_stat_logs;
    int16_t          sco_cvsd_last_rx_sample;
    uint32_t         sco_cvsd_rx_plc;
    uint32_t         sco_cvsd_rx_peak_abs;
    uint16_t         last_voice_setting;
    uint8_t          logged_1005;
    uint8_t          logged_1002;
    uint8_t          sco_ctrl_pkt_len;
    uint16_t         sco_ctrl_num_bufs;
    uint8_t          sco_fc_enabled;
    uint8_t          sco_nocp_seen;
    uint16_t         sco_air_in_flight;
    uint16_t         sco_host_in_flight;
    uint16_t         sco_reseg_hdl;
    uint16_t         sco_reseg_len;
    uint8_t          sco_reseg_buf[320];
    uint32_t         sco_reseg_host_bytes;
    uint16_t         sco_last_host_plen;
    uint8_t          sco_host_plen_q[TB376FC_BT_BRIDGE_SCO_PLEN_Q_CAP];
    uint8_t          sco_host_plen_head;
    uint8_t          sco_host_plen_count;
    uint8_t          sco_stage_storage[TB376FC_BT_BRIDGE_SCO_STAGE_CAP];
    Tb376fcBtRingBuf sco_stage_q;
    Tb376fcBtMsbcState sco_msbc;
    uint32_t         uart_tx_pkt_rem;
    uint8_t          sco_tx_diag_cnt;
    uint8_t          sco_rx_diag_cnt;
    uint8_t          sco_nocp_diag_cnt;
    uint8_t          a2dp_tx_diag_cnt;
    uint8_t          avdtp_diag_cnt;
    uint8_t          vse_seen_subs[16];
    uint8_t          vse_seen_sub_cnt;
    uint8_t          vse_sco_diag_cnt;

    /* /A3: AP501U BLE HOGP Report ID 3 ATT Snoop (plaintext CID 0x0004, non-mutating) */
    uint8_t          pen_snoop_enabled;
    uint8_t          learned_pen_valid;
    uint8_t          learned_pen_inband_id;
    uint8_t          learned_pen_bd[6];
    uint16_t         learned_pen_report3_hdl;
    uint8_t          adv_pen_bd_count;
    uint8_t          adv_pen_bds[TB376FC_BT_PEN_MAX_ADV_BDS][6];
    uint8_t          pen_log_budget;
    uint8_t          pen_last_batt_pct;
    Tb376fcBtPenSlot pen_slots[TB376FC_BT_PEN_MAX_SLOTS];

    /* Extended Advertising Set Random Address ordering guard (0x2035 before 0x2036 -> st=0x42 on QCA) */
    uint16_t         ext_adv_created_mask;
    uint16_t         ext_adv_pending_rand_mask;
    uint8_t          ext_adv_pending_rand_addr[TB376FC_BT_BRIDGE_MAX_ADV_HDLS][6];
    uint16_t         ext_adv_create_q[TB376FC_BT_BRIDGE_CC_MAP_CAP];
    uint8_t          ext_adv_create_head;
    uint8_t          ext_adv_create_count;

    /* Counters & bounded telemetry */
    uint64_t         host_tx_bytes;
    uint64_t         host_tx_pkts;
    uint64_t         uart_tx_pkts;
    uint64_t         uart_tx_cmd_pkts;
    uint64_t         uart_rx_bytes;
    uint64_t         uart_rx_pkts;
    uint64_t         uart_rx_cmd_evt_pkts;
    uint64_t         host_rx_pkts;
    uint64_t         acl_tx_pkts;
    uint64_t         acl_tx_bytes;
    uint64_t         acl_rx_pkts;
    uint64_t         acl_rx_bytes;
    uint64_t         sco_tx_pkts;
    uint64_t         sco_tx_bytes;
    uint64_t         sco_rx_pkts;
    uint64_t         sco_rx_bytes;
    uint64_t         sco_translated;
    uint64_t         sco_cts_aborts;
    uint64_t         pen_gestures_emitted;
    uint8_t          pen_last_gesture_mask;
    uint64_t         vsc_intercepted;
    uint64_t         vsc_benign_handled;
    uint64_t         vsc_known_unsupported;
    uint64_t         ibs_stripped;
    uint64_t         ibs_wake_acks_sent;
    uint64_t         ext_scan_translated;
    uint64_t         fal_translated;
    uint64_t         le_conn_translated;
    uint64_t         classic_conn_translated;
    uint64_t         adv_rand_replayed;
    uint64_t         ext_adv_downconverted;
    uint64_t         qca_vse_dropped;
    uint64_t         le_adv_reports;
    uint64_t         inq_reports;
    uint64_t         num_comp_evts;
    uint64_t         pair_evts;
    uint64_t         hci_err_evts;
    uint32_t         cmd_log_budget;
    uint32_t         evt_log_budget;
    uint32_t         pair_log_budget;
    uint32_t         diag_log_budget;
    uint32_t         acl_tx_diag_cnt;
    uint32_t         acl_rx_diag_cnt;
    uint32_t         num_comp_diag_cnt;
    uint8_t          qca_diag_dump_rem;
    uint8_t          qca_diag_dump_triggers;
    uint8_t          fal_adv_log_rem;
    uint8_t          logged_2043_wire_done;
    uint32_t         logged_2043_wire_flags;
    uint16_t         logged_2043_wire_siv;
    uint16_t         logged_2043_wire_swin;

    Tb376fcBtVscRecord vsc_log[TB376FC_BT_BRIDGE_MAX_VSC_TRACK];
    uint32_t         vsc_log_count;
    Tb376fcBtErrTrack err_track[TB376FC_BT_BRIDGE_MAX_ERR_TRACK];
    uint32_t         err_track_count;

    Tb376fcBtBridgeLogFn log_fn;
    void            *log_ctx;
} Tb376fcBtHciBridge;

/* Live diagnostic/A-B override flags (default 0; settable via UDP :37670 `bflags <hex>`):
 *   default (0x00): Public Own_Address_Type=0 on 0x2043 (when 0x2005 seen) + SMP Legacy c1/s1 bridge
 *   0x01: disable Public Own_Address_Type=0 + SMP bridge (revert to bluetoothd own=1 RPA)
 *   0x02: widen 0x2043 conn interval to 0x0024..0x0030 (45..60ms)
 *   0x04: pass Apple 0x2043 phys/iv/ce/to unmodified (only sanitize pat & 1)
 *   0x08: disable scan-pause & deferred-2043 establishment guard
 *   0x10: dump next 8 QCA Diag ACL (0x0EDC) / VSE (0xFF) frames
 *   0x20: (with 0x01) rewrite 0x2043 fp=1->0 direct peer using last 0x2011 FAL entry
 *   0x40: force Own_Address_Type=0 on 0x2041 scan params
 *   0x100: clamp 0x1005 sco_len 240->60 (default preserves native 240B for 16 kHz Linear PCM)
 *   0x200: reject post-encryption 0x080B Switch_Role with CS(0x21 Role Change Not Allowed)
 *   0x400: force 0x0C28 Write_Automatic_Flush_Timeout to 0 (infinite/reliable A2DP ACL)
 *   0x800: use WCN7750 HW mSBC<->PCM (0x043D Air=0x05, Host=0x04 32000 B/s) instead of SW mSBC
 *   0x1000: disable SW mSBC codec (raw 0x03 transparent passthrough, debug comparison)
 *   0x2000: byte-swap 16-bit PCM samples on SCO TX/RX (endianness A/B check)
 *   0x4000: bypass 2.4 GHz Wi-Fi coex passive <=10ms BLE scan / <=10ms 0x2043 init throttle
 *   0x8000: A/B suppress 0x2043 LE_Extended_Create_Connection (synthetic CS=0 + 0x200E cancel)
 *   0x10000: A/B suppress 0x0C1A Classic Write_Scan_Enable (synthetic CC=0, Page/Inq Scan OFF)
 *   0x20000: A/B suppress post-Wi-Fi 0x0C03 HCI_Reset on UART (synthetic CC=0, bridge reset only) */
extern volatile uint32_t tb376fc_bt_diag_flags;

/* Bluetooth Core Spec Vol 3 Part H 2.2.3/2.2.4 SMP Legacy c1() & s1() (LSB-first wire order). */
void tb376fc_bt_smp_c1(
    const uint8_t k_lsb[16],
    const uint8_t r_lsb[16],
    const uint8_t preq_lsb[7],
    const uint8_t pres_lsb[7],
    uint8_t iat,
    const uint8_t ia_lsb[6],
    uint8_t rat,
    const uint8_t ra_lsb[6],
    uint8_t out_lsb[16]);

void tb376fc_bt_smp_s1(
    const uint8_t k_lsb[16],
    const uint8_t r1_lsb[16],
    const uint8_t r2_lsb[16],
    uint8_t out_lsb[16]);

void tb376fc_bt_hci_bridge_init(
    Tb376fcBtHciBridge *br,
    const uint8_t local_bd_addr_lsb[6],
    uint8_t vsc_mode,
    Tb376fcBtBridgeLogFn log_fn,
    void *log_ctx);

/* Reset session queues & reassemblers (e.g. on bluetoothd reconnect). */
void tb376fc_bt_hci_bridge_reset_session(Tb376fcBtHciBridge *br);

/* Feed raw H4 bytes from bluetoothd (Skywalk TX ring) into the bridge.
 * Returns number of synthetic Host RX bytes immediately enqueued (if >0, caller should notify RX ring). */
uint32_t tb376fc_bt_hci_bridge_feed_host_tx(
    Tb376fcBtHciBridge *br,
    const uint8_t *data,
    size_t len);

/* Feed raw H4/IBS bytes from physical QCA Orne UART RX into the bridge.
 * Returns number of Host RX bytes newly enqueued into host_rx_q. */
uint32_t tb376fc_bt_hci_bridge_feed_uart_rx(
    Tb376fcBtHciBridge *br,
    const uint8_t *data,
    size_t len);

/* Pop pending bytes to transmit to physical QCA Orne UART. */
size_t tb376fc_bt_hci_bridge_pop_uart_tx(
    Tb376fcBtHciBridge *br,
    uint8_t *out,
    size_t max_len);

/* Pop pending bytes to deliver to bluetoothd Skywalk RX ring. */
size_t tb376fc_bt_hci_bridge_pop_host_rx(
    Tb376fcBtHciBridge *br,
    uint8_t *out,
    size_t max_len);

/* Drain all unread Host RX bytes (e.g. when Skywalk channel disconnects). */
void tb376fc_bt_hci_bridge_drain_host_rx(Tb376fcBtHciBridge *br);

/* Advance periodic timers (auto-expires stale LE link establishment guard after ~5 s).
 * Returns 1 if a stale establishment window expired and queued recovery TX, else 0. */
#define TB376FC_BT_LE_EST_TIMEOUT_MS 5000ull
uint32_t tb376fc_bt_hci_bridge_tick(Tb376fcBtHciBridge *br, uint64_t now_ms);

/* Peek available / free byte counts. */
uint32_t tb376fc_bt_hci_bridge_uart_tx_avail(const Tb376fcBtHciBridge *br);
uint32_t tb376fc_bt_hci_bridge_host_rx_avail(const Tb376fcBtHciBridge *br);
uint32_t tb376fc_bt_hci_bridge_uart_tx_free(const Tb376fcBtHciBridge *br);
uint32_t tb376fc_bt_hci_bridge_host_rx_free(const Tb376fcBtHciBridge *br);

/* + S1 runtime configuration & SCO CTS watchdog. */
void tb376fc_bt_hci_bridge_set_config(
    Tb376fcBtHciBridge *br,
    uint8_t sco_hci_enabled,
    uint8_t pen_snoop_enabled);
uint32_t tb376fc_bt_hci_bridge_sco_active_count(const Tb376fcBtHciBridge *br);
uint32_t tb376fc_bt_hci_bridge_sco_cts_abort(Tb376fcBtHciBridge *br);
uint32_t tb376fc_bt_hci_bridge_sco_cts_try_recover(Tb376fcBtHciBridge *br);
uint32_t tb376fc_bt_hci_bridge_is_le_pending(const Tb376fcBtHciBridge *br);
uint32_t tb376fc_bt_hci_bridge_active_conn_count(const Tb376fcBtHciBridge *br);

/* S2Idle BT worker poll backoff & sleep diagnostic log gate (pure freestanding C11, 0 libc).
 * - STREAMING_US      (1 ms): awake streaming, active SCO, active ACL/HID/Pen data, or queued TX/RX
 * - SLEEP_CTRL_US     (4 ms): S2Idle control-only VSC/HCI cmd burst (<= 8 ms / <= 2 polls; early-cleared on 0x0E/0x0F)
 * - SLEEP_BUSY_US    (40 ms): S2Idle le_pending != 0 WITH an active BLE/Classic HID/Pen/ACL link
 * - SLEEP_BUSY_IDLE (150 ms): S2Idle le_pending != 0 with NO active ACL/SCO/HID/Pen link
 * - SLEEP_CONN_US   (200 ms): S2Idle active connected BLE/Classic HID/Pen/Headset link (preserves 1:1 pen/HID wake)
 * - SLEEP_DEEP_US  (2000 ms): S2Idle deep idle (no ACL/SCO/HID links; matches MIC/AUD 0.5 Hz floor;
 *                             instant <50 us host-TX / panel-wake wakeup via IOLockWakeup) */
#define TB376FC_BT_IDLE_WAIT_STREAMING_US       1000u
#define TB376FC_BT_IDLE_WAIT_SLEEP_CTRL_US      4000u
#define TB376FC_BT_IDLE_WAIT_AWAKE_SK_US        4000u
#define TB376FC_BT_IDLE_WAIT_AWAKE_IDLE_US      20000u
#define TB376FC_BT_IDLE_WAIT_SLEEP_BUSY_US      40000u
#define TB376FC_BT_IDLE_WAIT_SLEEP_BUSY_IDLE_US 150000u
#define TB376FC_BT_IDLE_WAIT_SLEEP_CONN_US      200000u
#define TB376FC_BT_IDLE_WAIT_SLEEP_DEEP_US      2000000u

#define TB376FC_BT_STREAM_HOLD_AWAKE_MS         500u
#define TB376FC_BT_STREAM_HOLD_SLEEP_CTRL_MS    8u

/* Hold 1 ms low-latency polling for 500 ms when awake or streaming ACL/SCO data
 * (screen-off A2DP/HFP/HID), but only 8 ms at 4 ms cadence (<= 2 polls, early-cleared
 * on HCI Event 0x0E Command Complete / 0x0F Command Status) for control-only HCI
 * cmd/evt bursts during S2Idle so the worker drops back to idle backoff without
 * generating a 1 kHz wake storm. */
static inline uint32_t tb376fc_bt_stream_hold_ms(
    uint32_t panel_asleep,
    uint32_t has_data_traffic) {
    if (panel_asleep == 0u || has_data_traffic != 0u) {
        return TB376FC_BT_STREAM_HOLD_AWAKE_MS;
    }
    return TB376FC_BT_STREAM_HOLD_SLEEP_CTRL_MS;
}

/* Track in-flight UART HCI commands and clear the S2Idle control-only
 * stream hold early once the controller's HCI Event 0x0E (Command Complete) or
 * 0x0F (Command Status) arrives and no further TX commands remain queued/in-flight.
 * Awake, active ACL/HID/Pen data traffic, and active SCO paths NEVER clear early. */
static inline uint32_t tb376fc_bt_sleep_ctrl_hold_step(
    uint32_t panel_asleep,
    uint32_t has_data_traffic,
    uint32_t sco_active_count,
    uint64_t tx_cmd_delta,
    uint64_t rx_cmd_evt_delta,
    uint32_t tx_busy_or_queued,
    uint32_t *io_pending_cmds) {
    uint32_t pending = (io_pending_cmds != NULL) ? *io_pending_cmds : 0u;
    if (tx_cmd_delta > 0ull) {
        const uint32_t add = (tx_cmd_delta > 64ull) ? 64u : (uint32_t)tx_cmd_delta;
        pending = (pending + add > 64u) ? 64u : (pending + add);
    }
    if (rx_cmd_evt_delta > 0ull) {
        const uint32_t sub = (rx_cmd_evt_delta > (uint64_t)pending)
            ? pending
            : (uint32_t)rx_cmd_evt_delta;
        pending -= sub;
    }
    if (io_pending_cmds != NULL) {
        *io_pending_cmds = pending;
    }
    if (panel_asleep != 0u &&
        has_data_traffic == 0u &&
        sco_active_count == 0u &&
        rx_cmd_evt_delta > 0ull &&
        pending == 0u &&
        tx_busy_or_queued == 0u) {
        return 1u;
    }
    return 0u;
}

/* Standby Guard: During S2Idle (panel_asleep != 0), passive
 * BLE advertising reports arriving on UART RX must NOT bump skLastStreamMs into
 * 1 kHz (1000 us) polling when no ACL/SCO data traffic occurred. Host TX still
 * updates skLastStreamMs separately so control CC/CS replies return promptly. */
static inline uint32_t tb376fc_bt_should_bump_stream_on_rx(
    uint32_t panel_asleep,
    uint32_t has_acl_or_sco_delta,
    uint32_t sco_active_count) {
    if (panel_asleep == 0u || has_acl_or_sco_delta != 0u || sco_active_count != 0u) {
        return 1u;
    }
    return 0u;
}

/* Standby Guard: Mirror 2000 ms (0.5 Hz) S2Idle backoff on
 * the bt-settings=0 standalone engine path (-19.5 Hz vs 50 ms awake idle). */
static inline uint32_t tb376fc_bt_eng_idle_sleep_ms(
    uint32_t panel_asleep,
    uint32_t raw_passthrough,
    uint32_t engine_busy,
    uint32_t awake_idle_ms) {
    if (raw_passthrough != 0u || engine_busy != 0u) {
        return 1u;
    }
    if (panel_asleep != 0u) {
        return TB376FC_BT_IDLE_WAIT_SLEEP_DEEP_US / 1000u;
    }
    return (awake_idle_ms > 0u) ? awake_idle_ms : 50u;
}

static inline uint32_t tb376fc_bt_worker_idle_wait_us_v2(
    uint32_t panel_asleep,
    uint32_t streaming,
    uint32_t has_data_traffic,
    uint32_t sk_active,
    uint32_t sco_active_count,
    uint32_t uart_tx_avail,
    uint32_t host_rx_avail,
    uint32_t le_pending,
    uint32_t active_conn_count) {
    if (sco_active_count != 0u || uart_tx_avail != 0u ||
        (sk_active != 0u && host_rx_avail != 0u)) {
        return TB376FC_BT_IDLE_WAIT_STREAMING_US;
    }
    if (streaming != 0u) {
        if (panel_asleep != 0u && has_data_traffic == 0u) {
            return TB376FC_BT_IDLE_WAIT_SLEEP_CTRL_US;
        }
        return TB376FC_BT_IDLE_WAIT_STREAMING_US;
    }
    if (panel_asleep != 0u) {
        if (le_pending != 0u) {
            return (active_conn_count != 0u)
                ? TB376FC_BT_IDLE_WAIT_SLEEP_BUSY_US
                : TB376FC_BT_IDLE_WAIT_SLEEP_BUSY_IDLE_US;
        }
        return (active_conn_count != 0u)
            ? TB376FC_BT_IDLE_WAIT_SLEEP_CONN_US
            : TB376FC_BT_IDLE_WAIT_SLEEP_DEEP_US;
    }
    return (sk_active != 0u)
        ? TB376FC_BT_IDLE_WAIT_AWAKE_SK_US
        : TB376FC_BT_IDLE_WAIT_AWAKE_IDLE_US;
}

static inline uint32_t tb376fc_bt_worker_idle_wait_us_ex(
    uint32_t panel_asleep,
    uint32_t streaming,
    uint32_t sk_active,
    uint32_t sco_active_count,
    uint32_t uart_tx_avail,
    uint32_t host_rx_avail,
    uint32_t le_pending,
    uint32_t active_conn_count) {
    return tb376fc_bt_worker_idle_wait_us_v2(
        panel_asleep,
        streaming,
        streaming,
        sk_active,
        sco_active_count,
        uart_tx_avail,
        host_rx_avail,
        le_pending,
        active_conn_count);
}

static inline uint32_t tb376fc_bt_worker_idle_wait_us(
    uint32_t panel_asleep,
    uint32_t streaming,
    uint32_t sk_active,
    uint32_t sco_active_count,
    uint32_t uart_tx_avail,
    uint32_t host_rx_avail,
    uint32_t le_pending) {
    return tb376fc_bt_worker_idle_wait_us_ex(
        panel_asleep,
        streaming,
        sk_active,
        sco_active_count,
        uart_tx_avail,
        host_rx_avail,
        le_pending,
        0u);
}

static inline uint32_t tb376fc_bt_str_contains(const char *hay, const char *needle) {
    if (!hay || !needle || needle[0] == '\0') return 0u;
    for (size_t i = 0u; hay[i] != '\0'; ++i) {
        size_t j = 0u;
        while (needle[j] != '\0' && hay[i + j] == needle[j]) {
            ++j;
        }
        if (needle[j] == '\0') return 1u;
    }
    return 0u;
}

/* Gate verbose bridge diagnostic chatter during S2Idle while ALWAYS preserving
 * hardware faults, HCI error responses, SCO audio events, and AP501U gestures. */
static inline uint32_t tb376fc_bt_should_log_bridge_line(
    const char *line,
    uint32_t panel_asleep,
    uint32_t verbose_sleep_diag) {
    if (!line || line[0] == '\0') return 0u;
    if (panel_asleep == 0u || verbose_sleep_diag != 0u) return 1u;
    if (tb376fc_bt_str_contains(line, "HW-ERROR") != 0u ||
        tb376fc_bt_str_contains(line, "BUF-OVERFLOW") != 0u ||
        tb376fc_bt_str_contains(line, "ERR") != 0u ||
        tb376fc_bt_str_contains(line, "[sco]") != 0u ||
        tb376fc_bt_str_contains(line, "sco-") != 0u ||
        tb376fc_bt_str_contains(line, "msbc") != 0u ||
        tb376fc_bt_str_contains(line, "cvsd") != 0u ||
        tb376fc_bt_str_contains(line, "gesture") != 0u) {
        return 1u;
    }
    return 0u;
}

/* Cross-archive lock-free C ABI hook into Tb376fcHidTouch (AP501U Active Stylus BLE HOGP).
 * Strong definition lives in Tb376fcNovatekTouch.cpp; weak no-op fallback in Tb376fcBtHciBridge.c. */
void tb376fc_stylus_inject_ble_gesture(uint8_t gesture_mask);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_BT_HCI_BRIDGE_H */
