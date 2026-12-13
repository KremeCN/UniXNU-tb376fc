/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Native iPadOS 27 (24A446) Bluetooth Skywalk UART.SK Kernel Pipe Transport
 * Implements:
 *   - com.apple.uart.sk.bluetooth (kern_control + NEXUS_TYPE_KERNEL_PIPE UUID & rings)
 *   - com.apple.uart.bluetooth    (kern_control fallback / termios compat)
 *   - kern.qbt_power_on / kern.qbt_boot read-only sysctls (BlueTool sandbox-safe wakeup)
 */
#ifndef TB376FC_BT_SKYWALK_TRANSPORT_H
#define TB376FC_BT_SKYWALK_TRANSPORT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Tb376fcBtSkywalkStats {
    uint32_t initialized;
    uint32_t settings_enabled;
    uint32_t ctl_connected;
    uint32_t ch_connected;
    uint32_t nexus_allocs;
    uint32_t disconnects;
    uint32_t vsc_intercepted;
    uint32_t txq_drops;
    uint32_t rxq_drops;
    uint32_t tx_stalls;
    uint32_t rx_kicks;
    uint64_t tx_slots;
    uint64_t tx_bytes;
    uint64_t rx_slots;
    uint64_t rx_bytes;
    uint64_t acl_tx_pkts;
    uint64_t acl_rx_pkts;
    uint64_t sco_tx_pkts;
    uint64_t sco_rx_pkts;
    uint64_t pen_gestures;
    uint8_t  le_scan_active;
    uint8_t  le_scan_type;
    uint8_t  le_scan_raw_en;
    uint8_t  classic_scan_en;
    uint16_t le_scan_iv;
    uint16_t le_scan_win;
} Tb376fcBtSkywalkStats;

typedef void (*Tb376fcBtTxWakeCb)(void *ctx);

/* Register Skywalk NEXUS_TYPE_KERNEL_PIPE domain/provider, com.apple.uart.sk.bluetooth,
 * com.apple.uart.bluetooth, and read-only kern.qbt_power_on / kern.qbt_boot sysctls.
 * Call ONLY when tb376fc-bt-settings=1! */
int tb376fc_bt_skywalk_init(const uint8_t local_bd_addr_lsb[6], uint32_t vsc_mode);

/* Register immediate TX wakeup callback (invoked from bt_kpipe_sync_tx outside lock). */
void tb376fc_bt_skywalk_set_tx_wake_cb(Tb376fcBtTxWakeCb cb, void *ctx);

/* Configure HFP SCO-over-HCI & AP501U BLE HOGP snoop kill-switches. */
void tb376fc_bt_skywalk_set_config(uint32_t sco_hci_enabled, uint32_t pen_snoop_enabled);

/* Query active SCO handle count, pending UART TX bytes, and CTS-wedge SCO abort/recovery helpers. */
uint32_t tb376fc_bt_skywalk_sco_active_count(void);
uint32_t tb376fc_bt_skywalk_uart_tx_avail(void);
uint32_t tb376fc_bt_skywalk_sco_cts_abort(void);
uint32_t tb376fc_bt_skywalk_sco_cts_try_recover(void);
typedef struct Tb376fcBtWorkerPollState {
    uint32_t sk_active;
    uint32_t sco_active_count;
    uint32_t uart_tx_avail;
    uint32_t host_rx_avail;
    uint32_t le_pending;
    uint32_t active_conn_count;
    uint64_t data_pkts;
    uint64_t uart_tx_cmd_pkts;
    uint64_t uart_rx_cmd_evt_pkts;
} Tb376fcBtWorkerPollState;

void tb376fc_bt_skywalk_get_sleep_state(
    uint32_t *out_sco_cnt,
    uint32_t *out_uart_tx,
    uint32_t *out_host_rx,
    uint32_t *out_le_pending);
void tb376fc_bt_skywalk_get_worker_state(Tb376fcBtWorkerPollState *out);

/* Notify transport that physical Orne 3.2Mbps FW is loaded & ready (wakes kern.qbt_power_on). */
void tb376fc_bt_skywalk_set_fw_ready(uint32_t ready, const uint8_t live_bd_addr_lsb[6]);

/* Returns 1 if bluetoothd currently owns the Skywalk UART.SK channel or control socket. */
uint32_t tb376fc_bt_skywalk_is_active(void);

/* Called by Orne UART worker thread: feed raw bytes read from physical 3.2 Mbps UART.
 * Strips IBS, reassembles H4 events/ACL, translates if needed, and wakes Skywalk RX ring. */
void tb376fc_bt_skywalk_on_uart_rx(const uint8_t *data, size_t len);

/* Called by Orne UART worker thread: pop bytes ready to transmit to physical 3.2 Mbps UART. */
size_t tb376fc_bt_skywalk_pop_uart_tx(uint8_t *out, size_t max_len);

/* Re-notify bluetoothd Skywalk RX ring if bytes remain buffered in bridge host_rx_q (prevents lost wakeups). */
uint32_t tb376fc_bt_skywalk_kick_rx(void);

/* Advance periodic HCI bridge timers (e.g. auto-expire stale LE establishment after ~5 s). */
uint32_t tb376fc_bt_skywalk_tick(uint64_t now_ms);

/* Snapshot counters for heartbeat/diagnostics. */
void tb376fc_bt_skywalk_get_stats(Tb376fcBtSkywalkStats *out);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_BT_SKYWALK_TRANSPORT_H */
