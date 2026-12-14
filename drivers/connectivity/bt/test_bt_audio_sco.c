/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * (BT Audio A2DP+AVRCP + HFP SCO-over-HCI) & Active Stylus (AP501U BLE HOGP Snoop)
 * Comprehensive Host ASan+UBSan Unit Test Suite (-std=c11 -pedantic -Wall -Wextra -Werror).
 */
#include "Tb376fcBtHciBridge.h"
#include "Tb376fcBtTiming.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint8_t  g_gestures[32];
static uint32_t g_gesture_count = 0u;
static char     g_last_logs[64][240];
static uint32_t g_log_count = 0u;

/* Strong definition overriding weak fallback in Tb376fcBtHciBridge.c (verifies cross-archive ABI!) */
void tb376fc_stylus_inject_ble_gesture(uint8_t gesture_mask) {
    if (g_gesture_count < 32u) {
        g_gestures[g_gesture_count] = gesture_mask;
    }
    g_gesture_count++;
}

static void on_log(void *ctx, const char *line) {
    (void)ctx;
    assert(line != NULL);
    const size_t slen = strlen(line);
    assert(slen <= 220u); /* Iron Law: every emitted kernel log line <= 220 B */
    if (g_log_count < 64u) {
        memcpy(g_last_logs[g_log_count], line, slen + 1u);
    }
    g_log_count++;
}

static uint16_t rd_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wr_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void drain_all_uart(Tb376fcBtHciBridge *br, uint8_t *out, size_t cap, size_t *out_len) {
    size_t got = 0u;
    while (got < cap) {
        size_t n = tb376fc_bt_hci_bridge_pop_uart_tx(br, out + got, cap - got);
        if (n == 0u) break;
        got += n;
    }
    *out_len = got;
}

static void drain_all_host(Tb376fcBtHciBridge *br, uint8_t *out, size_t cap, size_t *out_len) {
    size_t got = 0u;
    while (got < cap) {
        size_t n = tb376fc_bt_hci_bridge_pop_host_rx(br, out + got, cap - got);
        if (n == 0u) break;
        got += n;
    }
    *out_len = got;
}

static int has_log_substr(const char *needle) {
    const uint32_t n = (g_log_count < 64u) ? g_log_count : 64u;
    for (uint32_t i = 0u; i < n; ++i) {
        if (strstr(g_last_logs[i], needle) != NULL) return 1;
    }
    return 0;
}

/* ============================================================================
 * Suite 1: A2DP 3-DH5 Split-Slot ACL Burst + VSC Safety + 0x1005/0x1002 Logs
 * ============================================================================ */
static void test_a2dp_split_acl_and_vscs(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    g_log_count = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);

    uint8_t uout[4096], hout[4096];
    size_t ulen = 0u, hlen = 0u;

    /* 1a. Verify 0x1002 (Octet 29) & 0x1005 (Buffer Sizes) telemetry logs */
    uint8_t cc1002[71];
    memset(cc1002, 0, sizeof(cc1002));
    cc1002[0] = 0x04u; cc1002[1] = 0x0Eu; cc1002[2] = 68u; cc1002[3] = 1u;
    wr_le16(cc1002 + 4u, 0x1002u);
    cc1002[6] = 0x00u;
    cc1002[7u + 29u] = 0x18u; /* bits 3 & 4: 0x043D + 0x043E supported */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc1002, sizeof(cc1002)) == sizeof(cc1002));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == sizeof(cc1002));
    assert((hout[7u + 18u] & 0x08u) != 0u); /* 0x0C5B advertised */
    assert(has_log_substr("0x1002 o29=0x18 (043d=1 043e=1)"));

    uint8_t cc1005[14] = {
        0x04u, 0x0Eu, 11u, 1u, 0x05u, 0x10u, 0x00u,
        0xFDu, 0x03u, /* acl_len = 1021 */
        0x3Cu,        /* sco_len = 60 */
        0x08u, 0x00u, /* acl_num = 8 */
        0x06u, 0x00u  /* sco_num = 6 */
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc1005, sizeof(cc1005)) == sizeof(cc1005));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == sizeof(cc1005));
    assert(has_log_substr("0x1005 acl=1021x8 sco=60x6"));

    /* 1b. Verify A2DP/SCO VSCs: 0xFC57/0xFC83 -> CC(0x00); 0xFE6E -> CC(0x01)+4B (never st=0x00 <4B!) */
    const uint8_t vsc_fc57[10] = { 0x01u, 0x57u, 0xFCu, 6u, 1u, 2u, 3u, 4u, 5u, 6u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, vsc_fc57, sizeof(vsc_fc57)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && hout[6] == 0x00u);

    const uint8_t vsc_fe6e[8] = { 0x01u, 0x6Eu, 0xFEu, 4u, 0x01u, 0x3Cu, 0x00u, 0x04u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, vsc_fe6e, sizeof(vsc_fe6e)) == 11u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 11u && rd_le16(hout + 4u) == 0xFE6Eu && hout[6] == 0x01u);

    /* 1c. Stream 500x 1026 B 3-DH5 A2DP ACL frames split across 1024 B Skywalk slot boundaries */
    uint8_t acl[1026];
    acl[0] = 0x02u;
    wr_le16(acl + 1u, 0x200Bu); /* Classic BR/EDR hdl=0x000B, PB=2 */
    wr_le16(acl + 3u, 1021u);
    for (uint32_t f = 0u; f < 500u; ++f) {
        for (uint32_t j = 0u; j < 1021u; ++j) {
            acl[5u + j] = (uint8_t)((f + j * 17u) & 0xFFu);
        }
        /* Split exactly across 1024 B Skywalk slot boundary: 1024 B + 2 B */
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, acl, 1024u) == 0u);
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, acl + 1024u, 2u) == 0u);
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
        assert(ulen == sizeof(acl));
        assert(memcmp(uout, acl, sizeof(acl)) == 0);

        if ((f & 7u) == 7u) {
            /* Interleaved Controller->Host Evt 0x13 NOCP for Classic handle 0x000B */
            const uint8_t nocp[8] = { 0x04u, 0x13u, 5u, 1u, 0x0Bu, 0x00u, 0x08u, 0x00u };
            assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp, sizeof(nocp)) == sizeof(nocp));
            drain_all_host(&br, hout, sizeof(hout), &hlen);
            assert(hlen == sizeof(nocp) && memcmp(hout, nocp, sizeof(nocp)) == 0);
        }
    }
    assert(br.acl_tx_pkts == 500ull);
    assert(br.uart_tx_q.drops == 0u && br.host_rx_q.drops == 0u);
    assert(br.host_tx_reasm.bad_syncs == 0u && br.uart_rx_reasm.bad_syncs == 0u);
}

/* ============================================================================
 * Suite 2: 0x0428 -> 0x043D (59B) & 0x0429 -> 0x043E (63B) Wire Tables + Kill-Switch
 * ============================================================================ */
static void test_sco_enhanced_translation_tables(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);

    uint8_t uout[256], hout[256];
    size_t ulen = 0u, hlen = 0u;

    /* 2a. 0x0428 Transparent mSBC (Voice_Setting = 0x0003) -> 0x043D (59B params, 63B H4) */
    uint8_t cmd_msbc[21];
    cmd_msbc[0] = 0x01u;
    wr_le16(cmd_msbc + 1u, 0x0428u);
    cmd_msbc[3] = 17u;
    wr_le16(cmd_msbc + 4u, 0x000Bu);   /* Connection_Handle */
    wr_le32(cmd_msbc + 6u, 8000u);     /* Transmit_Bandwidth */
    wr_le32(cmd_msbc + 10u, 8000u);    /* Receive_Bandwidth */
    wr_le16(cmd_msbc + 14u, 0x000Du);  /* Max_Latency = 13 ms (T2) */
    wr_le16(cmd_msbc + 16u, 0x0003u);  /* Voice_Setting = Transparent (mSBC) */
    cmd_msbc[18] = 0x02u;              /* Retransmission_Effort */
    wr_le16(cmd_msbc + 19u, 0x0380u);  /* Packet_Type (2-EV3) */

    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_msbc, sizeof(cmd_msbc)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 63u);
    assert(uout[0] == 0x01u && rd_le16(uout + 1u) == 0x043Du && uout[3] == 59u);
    const uint8_t *p = uout + 4u;
    assert(rd_le16(p + 0u) == 0x000Bu);          /* Handle */
    assert(rd_le32(p + 2u) == 8000u);            /* TxBw */
    assert(rd_le32(p + 6u) == 8000u);            /* RxBw */
    assert(p[10] == 0x03u && p[15] == 0x03u);    /* Tx/Rx Coding = Transparent */
    assert(rd_le16(p + 20u) == 0x003Cu);         /* Tx_Codec_Frame_Size = 60 */
    assert(rd_le16(p + 22u) == 0x003Cu);         /* Rx_Codec_Frame_Size = 60 */
    assert(rd_le32(p + 24u) == 8000u);           /* Input_Bandwidth */
    assert(rd_le32(p + 28u) == 8000u);           /* Output_Bandwidth */
    assert(p[32] == 0x03u && p[37] == 0x03u);    /* In/Out Coding = Transparent */
    assert(rd_le16(p + 42u) == 8u && rd_le16(p + 44u) == 8u);
    assert(p[46] == 0x00u && p[47] == 0x00u);    /* In/Out PCM Data Format = N/A */
    assert(p[48] == 0x00u && p[49] == 0x00u);    /* In/Out MSB Position = 0 */
    assert(p[50] == 0x00u && p[51] == 0x00u);    /* Input/Output_Data_Path = 0x00 (HCI) */
    assert(p[52] == 0x00u && p[53] == 0x00u);    /* Transport_Unit_Size = 0 */
    assert(rd_le16(p + 54u) == 0x000Du);         /* Max_Latency */
    assert(rd_le16(p + 56u) == 0x0380u);         /* Packet_Type (BEFORE Retrans!) */
    assert(p[58] == 0x02u);                      /* Retransmission_Effort */

    /* Verify CS(0x043D) maps cleanly back to CS(0x0428) */
    const uint8_t cs_043d[7] = { 0x04u, 0x0Fu, 4u, 0x00u, 1u, 0x3Du, 0x04u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs_043d, sizeof(cs_043d)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && hout[1] == 0x0Fu && hout[3] == 0x00u && rd_le16(hout + 5u) == 0x0428u);

    /* 2b. 0x0428 CVSD 8 kHz NBS (Voice_Setting = 0x0060: 16-bit 2's comp Linear PCM) */
    uint8_t cmd_cvsd[21];
    memcpy(cmd_cvsd, cmd_msbc, sizeof(cmd_cvsd));
    wr_le16(cmd_cvsd + 14u, 0x000Au); /* Max_Latency = 10 ms */
    wr_le16(cmd_cvsd + 16u, 0x0060u); /* CVSD + Linear 16-bit 2's comp */
    cmd_cvsd[18] = 0x01u;
    wr_le16(cmd_cvsd + 19u, 0x003Fu);

    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_cvsd, sizeof(cmd_cvsd)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 63u && rd_le16(uout + 1u) == 0x043Du && uout[3] == 59u);
    p = uout + 4u;
    assert(p[10] == 0x02u && p[15] == 0x02u);    /* Air Coding = CVSD */
    assert(rd_le16(p + 20u) == 0x003Cu && rd_le16(p + 22u) == 0x003Cu);
    assert(rd_le32(p + 24u) == 16000u && rd_le32(p + 28u) == 16000u);
    assert(p[32] == 0x04u && p[37] == 0x04u);    /* Host Coding = Linear PCM */
    assert(rd_le16(p + 42u) == 16u && rd_le16(p + 44u) == 16u);
    assert(p[46] == 0x02u && p[47] == 0x02u);    /* 2's complement */
    assert(p[48] == 0x00u && p[49] == 0x00u);    /* MSB pos = 0 for 16-bit */
    assert(p[50] == 0x00u && p[51] == 0x00u);    /* HCI Data Path */
    assert(rd_le16(p + 54u) == 0x000Au && rd_le16(p + 56u) == 0x003Fu && p[58] == 0x01u);

    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs_043d, sizeof(cs_043d)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && rd_le16(hout + 5u) == 0x0428u);

    /* 2c. 0x0429 Incoming Accept Sync Conn -> 0x043E (63B params, 67B H4, +4 shift) */
    uint8_t cmd_acc[25];
    cmd_acc[0] = 0x01u;
    wr_le16(cmd_acc + 1u, 0x0429u);
    cmd_acc[3] = 21u;
    const uint8_t peer_bd[6] = { 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u };
    memcpy(cmd_acc + 4u, peer_bd, 6u);
    memcpy(cmd_acc + 10u, cmd_msbc + 6u, 15u);

    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_acc, sizeof(cmd_acc)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 67u && uout[0] == 0x01u && rd_le16(uout + 1u) == 0x043Eu && uout[3] == 63u);
    p = uout + 4u;
    assert(memcmp(p + 0u, peer_bd, 6u) == 0);
    assert(p[14] == 0x03u && p[19] == 0x03u);
    assert(rd_le16(p + 24u) == 0x003Cu && rd_le16(p + 26u) == 0x003Cu);
    assert(p[54] == 0x00u && p[55] == 0x00u); /* Input/Output_Data_Path = HCI */
    assert(rd_le16(p + 58u) == 0x000Du && rd_le16(p + 60u) == 0x0380u && p[62] == 0x02u);

    const uint8_t cs_043e[7] = { 0x04u, 0x0Fu, 4u, 0x00u, 1u, 0x3Eu, 0x04u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs_043e, sizeof(cs_043e)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && rd_le16(hout + 5u) == 0x0429u);

    /* 2d. Kill-switch tb376fc-bt-sco=0 reverts cleanly to reject (0x0428->CS 0x11, 0x0429->0x042A+CS 0x11) */
    tb376fc_bt_hci_bridge_set_config(&br, 0u, 1u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_msbc, sizeof(cmd_msbc)) == 7u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && hout[1] == 0x0Fu && hout[3] == 0x11u && rd_le16(hout + 5u) == 0x0428u);

    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_acc, sizeof(cmd_acc)) == 7u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 11u && uout[0] == 0x01u && rd_le16(uout + 1u) == 0x042Au && memcmp(uout + 4u, peer_bd, 6u) == 0 && uout[10] == 0x11u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && hout[3] == 0x11u && rd_le16(hout + 5u) == 0x0429u);
    /* Swallows CS(0x042A) from Orne */
    const uint8_t cs_042a[7] = { 0x04u, 0x0Fu, 4u, 0x00u, 1u, 0x2Au, 0x04u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs_042a, sizeof(cs_042a)) == 0u);
}

/* ============================================================================
 * Suite 3: H4 0x03 SCO Full-Duplex Lifecycle + CTS Watchdog Recovery
 * ============================================================================ */
static void test_sco_h4_03_and_cts_watchdog(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);

    uint8_t uout[512], hout[512];
    size_t ulen = 0u, hlen = 0u;

    /* Prepare 64 B H4 0x03 mSBC SCO packet (4B hdr + 60B payload) on hdl=0x0002 */
    uint8_t sco[64];
    sco[0] = 0x03u;
    wr_le16(sco + 1u, 0x0002u);
    sco[3] = 60u;
    for (uint32_t i = 0u; i < 60u; ++i) sco[4u + i] = (uint8_t)(0xA0u + (i & 0x1Fu));

    /* Stray 0x03 BEFORE Evt 0x2C must be dropped safely in both directions */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, sco, sizeof(sco)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 0u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, sco, sizeof(sco)) == 0u);

    /* Evt 0x2C (HCI_Synchronous_Connection_Complete, st=0x00, hdl=0x0002, lt=0x02 eSCO) */
    uint8_t evt2c[20];
    memset(evt2c, 0, sizeof(evt2c));
    evt2c[0] = 0x04u; evt2c[1] = 0x2Cu; evt2c[2] = 17u; evt2c[3] = 0x00u;
    wr_le16(evt2c + 4u, 0x0002u);
    evt2c[12] = 0x02u; /* eSCO */
    evt2c[13] = 12u;   /* Tx interval */
    wr_le16(evt2c + 15u, 60u);
    wr_le16(evt2c + 17u, 60u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == sizeof(evt2c));
    assert(tb376fc_bt_hci_bridge_sco_active_count(&br) == 1u);

    /* Bidirectional H4 0x03 pass-through while active */
    for (uint32_t k = 0u; k < 50u; ++k) {
        sco[4] = (uint8_t)k;
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, sco, sizeof(sco)) == 0u);
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
        assert(ulen == sizeof(sco) && memcmp(uout, sco, sizeof(sco)) == 0);

        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, sco, sizeof(sco)) == sizeof(sco));
        drain_all_host(&br, hout, sizeof(hout), &hlen);
        assert(hlen == sizeof(sco) && memcmp(hout, sco, sizeof(sco)) == 0);
    }
    assert(br.sco_tx_pkts == 50ull && br.sco_rx_pkts == 50ull);

    /* CTS Watchdog trip: must inject 0x0406 Disconnect(0x0002, 0x13) and revert future 0x0428 to CS(0x11) */
    assert(tb376fc_bt_hci_bridge_sco_cts_abort(&br) == 1u);
    assert(tb376fc_bt_hci_bridge_sco_active_count(&br) == 0u);
    assert(br.sco_cts_tripped == 1u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 7u && uout[0] == 0x01u && rd_le16(uout + 1u) == 0x0406u &&
           uout[3] == 3u && rd_le16(uout + 4u) == 0x0002u && uout[6] == 0x13u);

    /* Post-trip H4 0x03 dropped; 0x0428 rejected with CS(0x11) until 0x0C03 Reset */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, sco, sizeof(sco)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 0u);

    uint8_t cmd_0428[21];
    memset(cmd_0428, 0, sizeof(cmd_0428));
    cmd_0428[0] = 0x01u; wr_le16(cmd_0428 + 1u, 0x0428u); cmd_0428[3] = 17u;
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0428, sizeof(cmd_0428)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && hout[3] == 0x11u);

    /* HCI_Reset clears sco_cts_tripped; Evt 0x05 disconnect clears SCO handle */
    const uint8_t rst[4] = { 0x01u, 0x03u, 0x0Cu, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, rst, sizeof(rst)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.sco_cts_tripped == 0u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_sco_active_count(&br) == 1u);
    const uint8_t disc[7] = { 0x04u, 0x05u, 4u, 0x00u, 0x02u, 0x00u, 0x13u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc, sizeof(disc)) == sizeof(disc));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_sco_active_count(&br) == 0u);
}

/* Helper to build and feed an LE ACL L2CAP CID 0x0004 ATT frame (supports 2-fragment L2CAP split!) */
static void send_att_frame(
    Tb376fcBtHciBridge *br,
    uint16_t conn_hdl,
    const uint8_t *att_pdu,
    uint16_t att_len,
    int is_rx,
    uint16_t split_at) {
    uint8_t pkt[600], out[600];
    size_t olen = 0u;
    if (split_at == 0u || split_at >= att_len) {
        pkt[0] = 0x02u;
        wr_le16(pkt + 1u, (uint16_t)(conn_hdl | (is_rx ? 0x2000u : 0x0000u)));
        wr_le16(pkt + 3u, (uint16_t)(4u + att_len));
        wr_le16(pkt + 5u, att_len);
        wr_le16(pkt + 7u, 0x0004u); /* ATT CID */
        memcpy(pkt + 9u, att_pdu, att_len);
        const size_t tot = 9u + (size_t)att_len;
        if (is_rx) {
            assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, pkt, tot) == tot);
            drain_all_host(br, out, sizeof(out), &olen);
            assert(olen == tot && memcmp(out, pkt, tot) == 0); /* 100% unmodified! */
        } else {
            assert(tb376fc_bt_hci_bridge_feed_host_tx(br, pkt, tot) == 0u);
            drain_all_uart(br, out, sizeof(out), &olen);
            assert(olen == tot && memcmp(out, pkt, tot) == 0);
        }
    } else {
        /* Fragment 1 (PB=2/0) */
        pkt[0] = 0x02u;
        wr_le16(pkt + 1u, (uint16_t)(conn_hdl | (is_rx ? 0x2000u : 0x0000u)));
        wr_le16(pkt + 3u, (uint16_t)(4u + split_at));
        wr_le16(pkt + 5u, att_len);
        wr_le16(pkt + 7u, 0x0004u);
        memcpy(pkt + 9u, att_pdu, split_at);
        const size_t t1 = 9u + (size_t)split_at;
        if (is_rx) {
            assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, pkt, t1) == t1);
            drain_all_host(br, out, sizeof(out), &olen);
            assert(olen == t1 && memcmp(out, pkt, t1) == 0);
        } else {
            assert(tb376fc_bt_hci_bridge_feed_host_tx(br, pkt, t1) == 0u);
            drain_all_uart(br, out, sizeof(out), &olen);
            assert(olen == t1 && memcmp(out, pkt, t1) == 0);
        }
        /* Fragment 2 (PB=1 continuation) */
        const uint16_t rem = (uint16_t)(att_len - split_at);
        pkt[0] = 0x02u;
        wr_le16(pkt + 1u, (uint16_t)(conn_hdl | 0x1000u));
        wr_le16(pkt + 3u, rem);
        memcpy(pkt + 5u, att_pdu + split_at, rem);
        const size_t t2 = 5u + (size_t)rem;
        if (is_rx) {
            assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, pkt, t2) == t2);
            drain_all_host(br, out, sizeof(out), &olen);
            assert(olen == t2 && memcmp(out, pkt, t2) == 0);
        } else {
            assert(tb376fc_bt_hci_bridge_feed_host_tx(br, pkt, t2) == 0u);
            drain_all_uart(br, out, sizeof(out), &olen);
            assert(olen == t2 && memcmp(out, pkt, t2) == 0);
        }
    }
}

static void feed_le_conn_complete(Tb376fcBtHciBridge *br, uint16_t hdl, const uint8_t peer_bd[6]) {
    uint8_t ev[22], hout[64];
    size_t hlen = 0u;
    memset(ev, 0, sizeof(ev));
    ev[0] = 0x04u; ev[1] = 0x3Eu; ev[2] = 19u; ev[3] = 0x01u; /* LE Conn Complete */
    ev[4] = 0x00u; /* status OK */
    wr_le16(ev + 5u, hdl);
    ev[7] = 0x00u; /* role=Central */
    ev[8] = 0x00u; /* peer_addr_type=Public */
    memcpy(ev + 9u, peer_bd, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, ev, sizeof(ev)) == sizeof(ev));
    drain_all_host(br, hout, sizeof(hout), &hlen);
    assert(hlen == sizeof(ev));
}

/* ============================================================================
 * Suite 4: AP501U BLE HOGP ATT Discovery + Report ID 3 Gesture Dispatch + Reconnect + Kill-Switch
 * ============================================================================ */
static void test_ap501u_ble_hogp_gesture_snoop(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    g_gesture_count = 0u;
    memset(g_gestures, 0, sizeof(g_gestures));
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);

    /* 4a. Connect AP501U on hdl=0x0041 and discover via Report Map (0x2A4B) + FindInfo (0x2908) */
    const uint8_t pen_bd[6] = { 0x01u, 0xEEu, 0xDDu, 0xCCu, 0xBBu, 0xAAu };
    feed_le_conn_complete(&br, 0x0041u, pen_bd);

    /* TX: ReadByType(0x2803) */
    const uint8_t req_2803[7] = { 0x08u, 0x01u, 0x00u, 0xFFu, 0xFFu, 0x03u, 0x28u };
    send_att_frame(&br, 0x0041u, req_2803, sizeof(req_2803), 0, 0u);

    /* RX (fragmented across 2 L2CAP ACL chunks!): 4 characteristics (0x2A50, 0x2A4B, 2x 0x2A4D) */
    const uint8_t rsp_2803[2u + 4u * 7u] = {
        0x09u, 7u,
        0x11u, 0x00u, 0x02u, 0x12u, 0x00u, 0x50u, 0x2Au, /* PNP ID val=0x0012 */
        0x21u, 0x00u, 0x02u, 0x22u, 0x00u, 0x4Bu, 0x2Au, /* Report Map val=0x0022 */
        0x24u, 0x00u, 0x12u, 0x25u, 0x00u, 0x4Du, 0x2Au, /* Report 1 val=0x0025 */
        0x28u, 0x00u, 0x12u, 0x29u, 0x00u, 0x4Du, 0x2Au  /* Report 3 val=0x0029 */
    };
    send_att_frame(&br, 0x0041u, rsp_2803, sizeof(rsp_2803), 1, 13u);

    /* TX: Read(0x0022) + ReadBlob(0x0022, off=12) delivering Report Map with 85 03 ... 0A 00 06 */
    const uint8_t req_rmap0[3] = { 0x0Au, 0x22u, 0x00u };
    send_att_frame(&br, 0x0041u, req_rmap0, sizeof(req_rmap0), 0, 0u);
    const uint8_t rsp_rmap0[13] = {
        0x0Bu,
        0x05u, 0x0Cu, 0x09u, 0x01u, 0xA1u, 0x01u, /* Consumer Control Collection */
        0x85u, 0x01u, 0x09u, 0xE9u, 0x81u, 0x02u  /* Report ID 1 */
    };
    send_att_frame(&br, 0x0041u, rsp_rmap0, sizeof(rsp_rmap0), 1, 0u);

    const uint8_t req_rmap1[5] = { 0x0Cu, 0x22u, 0x00u, 12u, 0x00u };
    send_att_frame(&br, 0x0041u, req_rmap1, sizeof(req_rmap1), 0, 0u);
    const uint8_t rsp_rmap1[14] = {
        0x0Du,
        0x85u, 0x03u,             /* Report ID 3 */
        0x0Au, 0x00u, 0x06u,      /* Usage (0x0600) PEN_ONE_CLICK */
        0x0Au, 0x01u, 0x06u,      /* Usage (0x0601) PEN_TWO_CLICK */
        0x0Au, 0x03u, 0x06u,      /* Usage (0x0603) PEN_LONG_CLICK */
        0x81u, 0x02u
    };
    send_att_frame(&br, 0x0041u, rsp_rmap1, sizeof(rsp_rmap1), 1, 6u);

    /* TX: FindInfo(0x0025..0x002F) -> RX: 0x2908 descriptors at 0x0027 (Rpt1) & 0x002B (Rpt3) */
    const uint8_t req_fi[5] = { 0x04u, 0x25u, 0x00u, 0x2Fu, 0x00u };
    send_att_frame(&br, 0x0041u, req_fi, sizeof(req_fi), 0, 0u);
    const uint8_t rsp_fi[14] = {
        0x05u, 0x01u,
        0x26u, 0x00u, 0x02u, 0x29u, /* CCCD */
        0x27u, 0x00u, 0x08u, 0x29u, /* Report Ref -> val 0x0025 */
        0x2Bu, 0x00u, 0x08u, 0x29u  /* Report Ref -> val 0x0029 */
    };
    send_att_frame(&br, 0x0041u, rsp_fi, sizeof(rsp_fi), 1, 0u);

    /* Read Report Ref 0x0027 = {0x01, 0x01}, then 0x002B = {0x03, 0x01} -> locks rpt3=0x0029! */
    const uint8_t req_h0027[3] = { 0x0Au, 0x27u, 0x00u };
    const uint8_t rsp_h0027[3] = { 0x0Bu, 0x01u, 0x01u };
    send_att_frame(&br, 0x0041u, req_h0027, sizeof(req_h0027), 0, 0u);
    send_att_frame(&br, 0x0041u, rsp_h0027, sizeof(rsp_h0027), 1, 0u);

    const uint8_t req_r2b[3] = { 0x0Au, 0x2Bu, 0x00u };
    const uint8_t rsp_r2b[3] = { 0x0Bu, 0x03u, 0x01u };
    send_att_frame(&br, 0x0041u, req_r2b, sizeof(req_r2b), 0, 0u);
    send_att_frame(&br, 0x0041u, rsp_r2b, sizeof(rsp_r2b), 1, 0u);

    /* Emit ATT Handle Value Notifications (0x1B) for 0x01, 0x02, 0x04, 0x08, plus ignored 0x00 & wrong hdl */
    const uint8_t masks[6] = { 0x01u, 0x00u, 0x02u, 0x04u, 0x08u, 0xF2u };
    for (unsigned i = 0u; i < 6u; ++i) {
        const uint8_t ntf[4] = { 0x1Bu, 0x29u, 0x00u, masks[i] };
        send_att_frame(&br, 0x0041u, ntf, sizeof(ntf), 1, 0u);
    }
    const uint8_t wrong_hdl_ntf[4] = { 0x1Bu, 0x25u, 0x00u, 0x01u };
    send_att_frame(&br, 0x0041u, wrong_hdl_ntf, sizeof(wrong_hdl_ntf), 1, 0u);

    assert(g_gesture_count == 5u);
    assert(g_gestures[0] == 0x01u); /* single */
    assert(g_gestures[1] == 0x02u); /* double */
    assert(g_gestures[2] == 0x04u); /* triple */
    assert(g_gestures[3] == 0x08u); /* long */
    assert(g_gestures[4] == 0x02u); /* masked to val & 0x0F */

    /* 4b. Reconnect SAME peer_bd on new hdl=0x0045 WITHOUT GATT rediscovery -> immediate gesture! */
    const uint8_t disc41[7] = { 0x04u, 0x05u, 4u, 0x00u, 0x41u, 0x00u, 0x13u };
    uint8_t hout[32];
    size_t hlen = 0u;
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc41, sizeof(disc41)) == sizeof(disc41));
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    feed_le_conn_complete(&br, 0x0045u, pen_bd);
    const uint8_t ntf_reconn[4] = { 0x1Bu, 0x29u, 0x00u, 0x08u };
    send_att_frame(&br, 0x0045u, ntf_reconn, sizeof(ntf_reconn), 1, 0u);
    assert(g_gesture_count == 6u && g_gestures[5] == 0x08u);

    /* 4c. Kill-switch tb376fc-bt-pen-snoop=0 suppresses injection while keeping ACL passthrough intact */
    tb376fc_bt_hci_bridge_set_config(&br, 1u, 0u);
    send_att_frame(&br, 0x0045u, ntf_reconn, sizeof(ntf_reconn), 1, 0u);
    assert(g_gesture_count == 6u);
    tb376fc_bt_hci_bridge_set_config(&br, 1u, 1u);

    /* 4d. PNP ID 17EF:617F + direct ReadByType(0x2908) discovery on hdl=0x0042 (no Report Map read!) */
    const uint8_t pen2_bd[6] = { 0x02u, 0xEEu, 0xDDu, 0xCCu, 0xBBu, 0xAAu };
    feed_le_conn_complete(&br, 0x0042u, pen2_bd);
    send_att_frame(&br, 0x0042u, req_2803, sizeof(req_2803), 0, 0u);
    send_att_frame(&br, 0x0042u, rsp_2803, sizeof(rsp_2803), 1, 0u);
    const uint8_t req_pnp[7] = { 0x08u, 0x01u, 0x00u, 0xFFu, 0xFFu, 0x50u, 0x2Au };
    const uint8_t rsp_pnp[11] = {
        0x09u, 9u,
        0x12u, 0x00u,
        0x02u,          /* USB SIG */
        0xEFu, 0x17u,   /* VID 0x17EF (Lenovo) */
        0x7Fu, 0x61u,   /* PID 0x617F (AP501U) */
        0x01u, 0x00u    /* Ver */
    };
    send_att_frame(&br, 0x0042u, req_pnp, sizeof(req_pnp), 0, 0u);
    send_att_frame(&br, 0x0042u, rsp_pnp, sizeof(rsp_pnp), 1, 0u);

    const uint8_t req_2908[7] = { 0x08u, 0x20u, 0x00u, 0x3Fu, 0x00u, 0x08u, 0x29u };
    const uint8_t rsp_2908[6] = { 0x09u, 4u, 0x2Bu, 0x00u, 0x03u, 0x01u };
    send_att_frame(&br, 0x0042u, req_2908, sizeof(req_2908), 0, 0u);
    send_att_frame(&br, 0x0042u, rsp_2908, sizeof(rsp_2908), 1, 0u);

    const uint8_t ntf_pnp[4] = { 0x1Bu, 0x29u, 0x00u, 0x04u };
    send_att_frame(&br, 0x0042u, ntf_pnp, sizeof(ntf_pnp), 1, 0u);
    assert(g_gesture_count == 7u && g_gestures[6] == 0x04u);

    /* 4e. Non-AP501U BLE mouse (different VID/PID, no AP501U Report Map) MUST NOT trigger gestures */
    const uint8_t mouse_bd[6] = { 0x99u, 0x88u, 0x77u, 0x66u, 0x55u, 0x44u };
    feed_le_conn_complete(&br, 0x0043u, mouse_bd);
    send_att_frame(&br, 0x0043u, req_2803, sizeof(req_2803), 0, 0u);
    send_att_frame(&br, 0x0043u, rsp_2803, sizeof(rsp_2803), 1, 0u);
    const uint8_t rsp_mouse_pnp[11] = {
        0x09u, 9u, 0x12u, 0x00u, 0x02u, 0x6Du, 0x04u, 0x34u, 0x12u, 0x01u, 0x00u
    };
    send_att_frame(&br, 0x0043u, req_pnp, sizeof(req_pnp), 0, 0u);
    send_att_frame(&br, 0x0043u, rsp_mouse_pnp, sizeof(rsp_mouse_pnp), 1, 0u);
    send_att_frame(&br, 0x0043u, req_2908, sizeof(req_2908), 0, 0u);
    send_att_frame(&br, 0x0043u, rsp_2908, sizeof(rsp_2908), 1, 0u);
    send_att_frame(&br, 0x0043u, ntf_pnp, sizeof(ntf_pnp), 1, 0u);
    assert(g_gesture_count == 7u); /* ZERO false positives! */
}

static void feed_le_enh_conn_complete(Tb376fcBtHciBridge *br, uint16_t hdl, const uint8_t peer_bd[6]) {
    uint8_t ev[34];
    memset(ev, 0, sizeof(ev));
    ev[0] = 0x04u;
    ev[1] = 0x3Eu;
    ev[2] = 31u;
    ev[3] = 0x0Au; /* LE Enhanced Connection Complete (exact rev3 live.log L1546!) */
    ev[4] = 0x00u; /* status = OK */
    wr_le16(ev + 5u, hdl);
    ev[7] = 0x00u; /* role = central */
    ev[8] = 0x00u; /* peer_addr_type = public */
    memcpy(ev + 9u, peer_bd, 6u);
    wr_le16(ev + 27u, 0x0018u);
    wr_le16(ev + 29u, 0x0000u);
    wr_le16(ev + 31u, 0x0190u);
    uint8_t hout[64];
    size_t hlen = 0u;
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, ev, sizeof(ev)) == sizeof(ev));
    drain_all_host(br, hout, sizeof(hout), &hlen);
    assert(hlen == sizeof(ev));
}

static void feed_enc_change_v2(Tb376fcBtHciBridge *br, uint16_t hdl, uint8_t en) {
    uint8_t ev[8] = { 0x04u, 0x59u, 5u, 0x00u, (uint8_t)(hdl & 0xFFu), (uint8_t)((hdl >> 8u) & 0xFFu), en, 16u };
    uint8_t hout[32];
    size_t hlen = 0u;
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, ev, sizeof(ev)) == sizeof(ev));
    drain_all_host(br, hout, sizeof(hout), &hlen);
    assert(hlen == sizeof(ev));
}

static void feed_ap501u_ext_adv(Tb376fcBtHciBridge *br, const uint8_t peer_bd[6]) {
    /* Exact rev3 live.log L1535 AD payload: Flags + Appearance 0x03C7 (Digital Pen) + HIDS 0x1812 + 0xF9EA */
    const uint8_t ad[13] = {
        0x02u, 0x01u, 0x06u,
        0x03u, 0x19u, 0xC7u, 0x03u,
        0x05u, 0x03u, 0x12u, 0x18u, 0xEAu, 0xF9u
    };
    uint8_t ev[29 + sizeof(ad)];
    memset(ev, 0, sizeof(ev));
    ev[0] = 0x04u;
    ev[1] = 0x3Eu;
    ev[2] = (uint8_t)(sizeof(ev) - 3u);
    ev[3] = 0x0Du; /* LE Extended Advertising Report */
    ev[4] = 1u;    /* num_reports */
    ev[5] = 0x01u; ev[6] = 0x00u; /* connectable */
    ev[7] = 0x00u; /* public */
    memcpy(ev + 8u, peer_bd, 6u);
    ev[28] = (uint8_t)sizeof(ad);
    memcpy(ev + 29u, ad, sizeof(ad));
    uint8_t hout[128];
    size_t hlen = 0u;
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, ev, sizeof(ev)) > 0u);
    drain_all_host(br, hout, sizeof(hout), &hlen);
}

/* ============================================================================
 * Suite 5: Exact rev3 Live AP501U Replay (Picasso_Pen.bin {0x00,0x01} muxed
 * 0x2A4D + H4 len=14 {0x03, mask} + BAS 0x2A19 + Cold-Reboot Bonded Reconnect)
 * ============================================================================ */
static void test_ap501u_live_rev3_inband_len14_and_bonded_reconnect(void) {
    /* Exact 168-byte Picasso_Pen.bin Report Map (0x129EC..0x12A93) */
    static const uint8_t kPicassoRmap[168] = {
        0x05u,0x01u,0x09u,0x02u,0xa1u,0x01u,0x09u,0x01u,0xa1u,0x00u,0x85u,0x01u,0x05u,0x09u,0x19u,0x01u,
        0x29u,0x03u,0x15u,0x00u,0x25u,0x01u,0x95u,0x03u,0x75u,0x01u,0x81u,0x02u,0x95u,0x01u,0x75u,0x05u,
        0x81u,0x01u,0x05u,0x01u,0x09u,0x30u,0x09u,0x31u,0x15u,0x81u,0x25u,0x7fu,0x75u,0x08u,0x95u,0x02u,
        0x81u,0x06u,0x05u,0x01u,0x09u,0x38u,0x15u,0x81u,0x25u,0x7fu,0x75u,0x08u,0x95u,0x01u,0x81u,0x06u,
        0xc0u,0xc0u,0x09u,0x06u,0xa1u,0x01u,0x85u,0x02u,0x05u,0x07u,0x19u,0xe0u,0x29u,0xe7u,0x15u,0x00u,
        0x25u,0x01u,0x75u,0x01u,0x95u,0x08u,0x81u,0x02u,0x95u,0x01u,0x75u,0x08u,0x81u,0x01u,0x95u,0x06u,
        0x75u,0x08u,0x15u,0x00u,0x25u,0x81u,0x05u,0x07u,0x19u,0x00u,0x29u,0x81u,0x81u,0x00u,0xc0u,0x05u,
        0x0cu,0x09u,0x01u,0xa1u,0x01u,0x85u,0x03u,0x15u,0x00u,0x25u,0x01u,0x75u,0x01u,0x95u,0x01u,0x0au,
        0x00u,0x06u,0x81u,0x06u,0x0au,0x01u,0x06u,0x81u,0x06u,0x0au,0x02u,0x06u,0x81u,0x06u,0x0au,0x03u,
        0x06u,0x81u,0x06u,0x0au,0x04u,0x06u,0x81u,0x06u,0x0au,0x05u,0x06u,0x81u,0x06u,0x0au,0x06u,0x06u,
        0x81u,0x06u,0x0au,0x07u,0x06u,0x81u,0x06u,0xc0u
    };
    const uint8_t local_bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    const uint8_t ap501u_bd[6] = { 0x19u, 0x00u, 0x11u, 0x22u, 0xCEu, 0x28u }; /* 28:ce..19 */

    /* 5a. Full rev3 live pairing + GATT discovery replay on hdl=0x0002 */
    Tb376fcBtHciBridge br;
    tb376fc_bt_hci_bridge_init(&br, local_bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    g_gesture_count = 0u;
    memset(g_gestures, 0, sizeof(g_gestures));

    feed_ap501u_ext_adv(&br, ap501u_bd);
    feed_le_enh_conn_complete(&br, 0x0002u, ap501u_bd);

    /* DIS ReadByType(0x2A50) -> 17EF:617F (rev3 L1615-1616) */
    const uint8_t req_pnp[7] = { 0x08u, 0x10u, 0x00u, 0x1Au, 0x00u, 0x50u, 0x2Au };
    const uint8_t rsp_pnp[11] = { 0x09u, 9u, 0x1Au, 0x00u, 0x02u, 0xEFu, 0x17u, 0x7Fu, 0x61u, 0x18u, 0x01u };
    send_att_frame(&br, 0x0002u, req_pnp, sizeof(req_pnp), 0, 0u);
    send_att_frame(&br, 0x0002u, rsp_pnp, sizeof(rsp_pnp), 1, 0u);

    /* BAS 0x180F ReadByType(0x2803) -> 0x2A19 at 0x001D */
    const uint8_t req_bas[7] = { 0x08u, 0x1Bu, 0x00u, 0x21u, 0x00u, 0x03u, 0x28u };
    const uint8_t rsp_bas[9] = { 0x09u, 7u, 0x1Cu, 0x00u, 0x12u, 0x1Du, 0x00u, 0x19u, 0x2Au };
    send_att_frame(&br, 0x0002u, req_bas, sizeof(req_bas), 0, 0u);
    send_att_frame(&br, 0x0002u, rsp_bas, sizeof(rsp_bas), 1, 0u);

    /* HIDS 0x1812 (0x0022..0x002C) ReadByType(0x2803) — exact ble_hids_init order! */
    const uint8_t req_hids[7] = { 0x08u, 0x22u, 0x00u, 0x2Cu, 0x00u, 0x03u, 0x28u };
    const uint8_t rsp_hids[30] = {
        0x09u, 7u,
        0x23u, 0x00u, 0x12u, 0x24u, 0x00u, 0x4Du, 0x2Au, /* Single muxed 0x2A4D Input Report @ 0x0024 */
        0x27u, 0x00u, 0x02u, 0x28u, 0x00u, 0x4Bu, 0x2Au, /* Report Map 0x2A4B @ 0x0028 */
        0x29u, 0x00u, 0x02u, 0x2Au, 0x00u, 0x4Au, 0x2Au, /* HID Info 0x2A4A @ 0x002A */
        0x2Bu, 0x00u, 0x04u, 0x2Cu, 0x00u, 0x4Cu, 0x2Au  /* HID Ctrl 0x2A4C @ 0x002C */
    };
    send_att_frame(&br, 0x0002u, req_hids, sizeof(req_hids), 0, 0u);
    send_att_frame(&br, 0x0002u, rsp_hids, sizeof(rsp_hids), 1, 0u);

    /* Encryption Change v2 (evt=0x59 en=1, rev3 L1679) */
    feed_enc_change_v2(&br, 0x0002u, 1u);

    /* Read Report Map 0x0028 fragmented across 128B PB=2 (H4 len=133!) + PB=1 continuation! */
    const uint8_t req_rm[3] = { 0x0Au, 0x28u, 0x00u };
    send_att_frame(&br, 0x0002u, req_rm, sizeof(req_rm), 0, 0u);
    uint8_t rsp_rm[1 + sizeof(kPicassoRmap)];
    rsp_rm[0] = 0x0Bu;
    memcpy(rsp_rm + 1u, kPicassoRmap, sizeof(kPicassoRmap));
    send_att_frame(&br, 0x0002u, rsp_rm, sizeof(rsp_rm), 1, 128u); /* exact H4 len=133 first frag! */

    /* FindInfo(0x0025..0x0026) -> 0x2902 + 0x2908, then Read(0x0026) -> {0x00, 0x01}! */
    const uint8_t req_fi[5] = { 0x04u, 0x25u, 0x00u, 0x26u, 0x00u };
    const uint8_t rsp_fi[10] = { 0x05u, 0x01u, 0x25u, 0x00u, 0x02u, 0x29u, 0x26u, 0x00u, 0x08u, 0x29u };
    send_att_frame(&br, 0x0002u, req_fi, sizeof(req_fi), 0, 0u);
    send_att_frame(&br, 0x0002u, rsp_fi, sizeof(rsp_fi), 1, 0u);

    const uint8_t req_h0026[3] = { 0x0Au, 0x26u, 0x00u };
    const uint8_t rsp_h0026[3] = { 0x0Bu, 0x00u, 0x01u }; /* AP501U {report_id=0, type=Input}! */
    send_att_frame(&br, 0x0002u, req_h0026, sizeof(req_h0026), 0, 0u);
    send_att_frame(&br, 0x0002u, rsp_h0026, sizeof(rsp_h0026), 1, 0u);

    /* Exact H4 len=14 (alen=5) AP501U notifications: [0x1B, 0x24, 0x00, 0x03, mask] */
    const uint8_t seq[7][2] = {
        { 0x03u, 0x10u }, /* PEN_PRESS_CLICK -> must NOT inject gesture */
        { 0x03u, 0x01u }, /* Single -> 0x01 */
        { 0x03u, 0x00u }, /* Release -> ignore */
        { 0x03u, 0x02u }, /* Double -> 0x02 */
        { 0x03u, 0x04u }, /* Triple -> 0x04 */
        { 0x03u, 0x08u }, /* Long -> 0x08 */
        { 0x03u, 0x20u }  /* BT Disconnect alert -> ignore */
    };
    for (unsigned i = 0u; i < 7u; ++i) {
        const uint8_t ntf14[5] = { 0x1Bu, 0x24u, 0x00u, seq[i][0], seq[i][1] };
        send_att_frame(&br, 0x0002u, ntf14, sizeof(ntf14), 1, 0u);
    }
    /* Non-Report-3 packets on same 0x0024 handle (Mouse ID 1, Keyboard ID 2) MUST be ignored! */
    const uint8_t mouse_ntf[8] = { 0x1Bu, 0x24u, 0x00u, 0x01u, 0x01u, 0x05u, 0x00u, 0x00u };
    const uint8_t mouse_short[5] = { 0x1Bu, 0x24u, 0x00u, 0x01u, 0x01u };
    const uint8_t kbd_ntf[12] = { 0x1Bu, 0x24u, 0x00u, 0x02u, 0x08u, 0x00u, 0x6Fu, 0, 0, 0, 0, 0 };
    send_att_frame(&br, 0x0002u, mouse_ntf, sizeof(mouse_ntf), 1, 0u);
    send_att_frame(&br, 0x0002u, mouse_short, sizeof(mouse_short), 1, 0u);
    send_att_frame(&br, 0x0002u, kbd_ntf, sizeof(kbd_ntf), 1, 0u);

    /* BAS 0x2A19 Battery Level notification (H4 len=13, 85%) -> tracked, 0 gestures */
    const uint8_t batt_ntf[4] = { 0x1Bu, 0x1Du, 0x00u, 85u };
    send_att_frame(&br, 0x0002u, batt_ntf, sizeof(batt_ntf), 1, 0u);

    assert(g_gesture_count == 4u);
    assert(g_gestures[0] == 0x01u && g_gestures[1] == 0x02u &&
           g_gestures[2] == 0x04u && g_gestures[3] == 0x08u);
    assert(br.pen_last_batt_pct == 85u);

    /* 5b. Cold-reboot bonded FAL reconnect (fresh bridge, ZERO ADV, ZERO GATT, encrypted -> len=14!) */
    Tb376fcBtHciBridge br_bond;
    tb376fc_bt_hci_bridge_init(&br_bond, local_bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    g_gesture_count = 0u;
    feed_le_enh_conn_complete(&br_bond, 0x0002u, ap501u_bd);
    /* Before encryption, len=14 without ADV/GATT MUST NOT fire */
    const uint8_t click2[5] = { 0x1Bu, 0x24u, 0x00u, 0x03u, 0x02u };
    send_att_frame(&br_bond, 0x0002u, click2, sizeof(click2), 1, 0u);
    assert(g_gesture_count == 0u);
    /* Once encrypted via LTK (evt=0x59 en=1), exact AP501U len=14 on 0x0024 locks & dispatches! */
    feed_enc_change_v2(&br_bond, 0x0002u, 1u);
    send_att_frame(&br_bond, 0x0002u, click2, sizeof(click2), 1, 0u);
    assert(g_gesture_count == 1u && g_gestures[0] == 0x02u);

    /* 5c. ADV-fingerprinted cached reconnect (ZERO GATT, arbitrary handle 0x0034 -> len=14 locks!) */
    Tb376fcBtHciBridge br_adv;
    tb376fc_bt_hci_bridge_init(&br_adv, local_bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    g_gesture_count = 0u;
    feed_ap501u_ext_adv(&br_adv, ap501u_bd);
    feed_le_enh_conn_complete(&br_adv, 0x0005u, ap501u_bd);
    const uint8_t click1_34[5] = { 0x1Bu, 0x34u, 0x00u, 0x03u, 0x01u };
    send_att_frame(&br_adv, 0x0005u, click1_34, sizeof(click1_34), 1, 0u);
    assert(g_gesture_count == 1u && g_gestures[0] == 0x01u);

    /* 5d. Non-pen encrypted device (different PnP ID) sending len=14 on 0x0024 MUST NOT fire! */
    Tb376fcBtHciBridge br_nonpen;
    tb376fc_bt_hci_bridge_init(&br_nonpen, local_bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    g_gesture_count = 0u;
    const uint8_t other_bd[6] = { 0xAAu, 0xBBu, 0xCCu, 0xDDu, 0xEEu, 0xFFu };
    feed_le_enh_conn_complete(&br_nonpen, 0x0002u, other_bd);
    const uint8_t rsp_other_pnp[11] = { 0x09u, 9u, 0x1Au, 0x00u, 0x02u, 0x6Du, 0x04u, 0x20u, 0xB0u, 0x01u, 0x00u };
    send_att_frame(&br_nonpen, 0x0002u, req_pnp, sizeof(req_pnp), 0, 0u);
    send_att_frame(&br_nonpen, 0x0002u, rsp_other_pnp, sizeof(rsp_other_pnp), 1, 0u);
    feed_enc_change_v2(&br_nonpen, 0x0002u, 1u);
    send_att_frame(&br_nonpen, 0x0002u, click2, sizeof(click2), 1, 0u);
    const uint8_t click2_rid2[5] = { 0x1Bu, 0x2Au, 0x00u, 0x02u, 0x02u };
    send_att_frame(&br_nonpen, 0x0002u, click2_rid2, sizeof(click2_rid2), 1, 0u);
    assert(g_gesture_count == 0u);

    /* 5e. Exact Rev4 live-captured AP501U sequence (att=0x002a, 123B rid=2 Report Map, v=0201/0202/0204/0208!) */
    Tb376fcBtHciBridge br_r4;
    tb376fc_bt_hci_bridge_init(&br_r4, local_bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    g_gesture_count = 0u;
    memset(g_gestures, 0, sizeof(g_gestures));
    feed_ap501u_ext_adv(&br_r4, ap501u_bd);
    feed_le_enh_conn_complete(&br_r4, 0x0002u, ap501u_bd);
    send_att_frame(&br_r4, 0x0002u, req_pnp, sizeof(req_pnp), 0, 0u);
    send_att_frame(&br_r4, 0x0002u, rsp_pnp, sizeof(rsp_pnp), 1, 0u);
    /* Exact Rev4 live HIDS layout (0x0022..0x002C): 0x2A4B@0x0028, 0x2A4D@0x002A, 0x2908@0x002B={0x00,0x01} */
    const uint8_t rsp_hids_r4[30] = {
        0x09u, 7u,
        0x23u, 0x00u, 0x02u, 0x24u, 0x00u, 0x4Au, 0x2Au, /* HID Info @ 0x0024 */
        0x25u, 0x00u, 0x04u, 0x26u, 0x00u, 0x4Cu, 0x2Au, /* HID Ctrl @ 0x0026 */
        0x27u, 0x00u, 0x02u, 0x28u, 0x00u, 0x4Bu, 0x2Au, /* Report Map 123B @ 0x0028 */
        0x29u, 0x00u, 0x12u, 0x2Au, 0x00u, 0x4Du, 0x2Au  /* Single muxed 0x2A4D @ 0x002A */
    };
    send_att_frame(&br_r4, 0x0002u, req_hids, sizeof(req_hids), 0, 0u);
    send_att_frame(&br_r4, 0x0002u, rsp_hids_r4, sizeof(rsp_hids_r4), 1, 0u);
    feed_enc_change_v2(&br_r4, 0x0002u, 1u);
    /* 123-byte Report Map (66B Mouse ID 1 + 57B Consumer ID 2 with 85 02 ... 0A 00 06) */
    uint8_t rsp_rm123[1 + 66 + 57];
    rsp_rm123[0] = 0x0Bu;
    memcpy(rsp_rm123 + 1u, kPicassoRmap, 66u);
    memcpy(rsp_rm123 + 1u + 66u, kPicassoRmap + 111u, 57u);
    rsp_rm123[1u + 66u + 6u + 1u] = 0x02u; /* Report ID 2 instead of 3! */
    send_att_frame(&br_r4, 0x0002u, req_rm, sizeof(req_rm), 0, 0u);
    send_att_frame(&br_r4, 0x0002u, rsp_rm123, sizeof(rsp_rm123), 1, 0u);
    const uint8_t req_fi_r4[5] = { 0x04u, 0x2Bu, 0x00u, 0x2Cu, 0x00u };
    const uint8_t rsp_fi_r4[10] = { 0x05u, 0x01u, 0x2Bu, 0x00u, 0x08u, 0x29u, 0x2Cu, 0x00u, 0x02u, 0x29u };
    send_att_frame(&br_r4, 0x0002u, req_fi_r4, sizeof(req_fi_r4), 0, 0u);
    send_att_frame(&br_r4, 0x0002u, rsp_fi_r4, sizeof(rsp_fi_r4), 1, 0u);
    const uint8_t req_r2b_r4[3] = { 0x0Au, 0x2Bu, 0x00u };
    send_att_frame(&br_r4, 0x0002u, req_r2b_r4, sizeof(req_r2b_r4), 0, 0u);
    send_att_frame(&br_r4, 0x0002u, rsp_h0026, sizeof(rsp_h0026), 1, 0u); /* {0x00, 0x01} */
    assert(br_r4.pen_slots[0].verified == 1u && br_r4.pen_slots[0].has_report3_map_sig == 1u);
    /* Exact live Rev4 clicks: v=0201, v=0202, v=0204, v=0208 + ignored v=0200 / v=0210 / 9B kbd */
    const uint8_t r4_clicks[6][2] = {
        { 0x02u, 0x02u }, /* live L1755/L1786 double-click -> 0x02 */
        { 0x02u, 0x01u }, /* live L1762/L1779/L1783/L1823 single-click -> 0x01 */
        { 0x02u, 0x04u }, /* triple-click -> 0x04 */
        { 0x02u, 0x08u }, /* long-click -> 0x08 */
        { 0x02u, 0x00u }, /* release -> ignore */
        { 0x02u, 0x10u }  /* press-click -> ignore */
    };
    for (unsigned i = 0u; i < 6u; ++i) {
        const uint8_t ntf[5] = { 0x1Bu, 0x2Au, 0x00u, r4_clicks[i][0], r4_clicks[i][1] };
        send_att_frame(&br_r4, 0x0002u, ntf, sizeof(ntf), 1, 0u);
    }
    const uint8_t kbd_2a[12] = { 0x1Bu, 0x2Au, 0x00u, 0x02u, 0x08u, 0x00u, 0x6Fu, 0, 0, 0, 0, 0 };
    send_att_frame(&br_r4, 0x0002u, kbd_2a, sizeof(kbd_2a), 1, 0u); /* 9B keyboard rid=2 -> MUST ignore! */
    assert(g_gesture_count == 4u);
    assert(g_gestures[0] == 0x02u && g_gestures[1] == 0x01u &&
           g_gestures[2] == 0x04u && g_gestures[3] == 0x08u);

    /* 5f. Cold-reboot bonded FAL reconnect with live v=0201 on att=0x002a (ZERO ADV, ZERO GATT!) */
    Tb376fcBtHciBridge br_r4_bond;
    tb376fc_bt_hci_bridge_init(&br_r4_bond, local_bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    g_gesture_count = 0u;
    feed_le_enh_conn_complete(&br_r4_bond, 0x0002u, ap501u_bd);
    feed_enc_change_v2(&br_r4_bond, 0x0002u, 1u);
    const uint8_t r4_bond_ntf[5] = { 0x1Bu, 0x2Au, 0x00u, 0x02u, 0x01u };
    send_att_frame(&br_r4_bond, 0x0002u, r4_bond_ntf, sizeof(r4_bond_ntf), 1, 0u);
    assert(g_gesture_count == 1u && g_gestures[0] == 0x01u);
}

/* ============================================================================
 * Suite 6: RC3 SCO Exact-60B Re-Segmenter, 4-Buffer Credit Pacing, Aligned H4 TX,
 *          Always-On HW-ERROR / QCA VSE, and Classic TWS A/B Controls
 * ============================================================================ */
static void test_sco_reseg_pacing_aligned_tx_and_tws_diag(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    tb376fc_bt_diag_flags = 0u;
    g_log_count = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);

    uint8_t uout[1024], hout[1024];
    size_t ulen = 0u, hlen = 0u;

    /* 6a. 0x1005 with WCN7750 Orne raw sco=240x4 clamps to 60x4 under bflags 0x0100,
     * and raw 60B re-segmentation activates under bflags 0x1000 (debug raw transparent). */
    tb376fc_bt_diag_flags = 0x1100u;
    uint8_t cc1005_orne[14] = {
        0x04u, 0x0Eu, 11u, 1u, 0x05u, 0x10u, 0x00u,
        0x00u, 0x04u, /* acl_len = 1024 */
        0xF0u,        /* sco_len = 240 */
        0x08u, 0x00u, /* acl_num = 8 */
        0x04u, 0x00u  /* sco_num = 4 */
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc1005_orne, sizeof(cc1005_orne)) == sizeof(cc1005_orne));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == sizeof(cc1005_orne));
    assert(hout[9] == 60u);
    assert(br.sco_ctrl_pkt_len == 240u && br.sco_ctrl_num_bufs == 4u);
    assert(has_log_substr("0x1005 acl=1024x8 sco=240->60x4"));

    /* 6b. 0x0C2F Write_Synchronous_Flow_Control_Enable = 1 + Evt 0x2C (hdl=0x0005, tx=60) */
    const uint8_t cmd_0c2f[5] = { 0x01u, 0x2Fu, 0x0Cu, 1u, 1u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0c2f, sizeof(cmd_0c2f)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == sizeof(cmd_0c2f) && br.sco_fc_enabled == 1u);
    assert(has_log_substr("0x0c2f en=1"));

    uint8_t evt2c[20];
    memset(evt2c, 0, sizeof(evt2c));
    evt2c[0] = 0x04u; evt2c[1] = 0x2Cu; evt2c[2] = 17u; evt2c[3] = 0x00u;
    wr_le16(evt2c + 4u, 0x0005u);
    evt2c[12] = 0x02u; evt2c[13] = 12u;
    wr_le16(evt2c + 15u, 60u); wr_le16(evt2c + 17u, 60u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    /* 6c. Feed two oversized 192B H4 0x03 SCO packets (384B = 6x60B + 24B rem).
     * Controller only has 4 buffers: first 4x60B go to uart_tx_q, remaining 2x60B stage! */
    uint8_t sco192[196];
    sco192[0] = 0x03u; wr_le16(sco192 + 1u, 0x0005u); sco192[3] = 192u;
    for (uint32_t i = 0u; i < 192u; ++i) sco192[4u + i] = (uint8_t)(i & 0xFFu);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, sco192, sizeof(sco192)) == 0u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, sco192, sizeof(sco192)) == 0u);
    assert(br.sco_air_in_flight == 4u);
    assert(br.sco_host_in_flight == 2u);
    assert(br.sco_stage_q.count == 2u * 64u);
    assert(br.sco_reseg_len == 24u);

    /* Verify packet-aligned pop_uart_tx: with 150B cap, must pop exactly 2x64B = 128B (NEVER split #3!) */
    size_t got1 = tb376fc_bt_hci_bridge_pop_uart_tx(&br, uout, 150u);
    assert(got1 == 128u);
    assert(uout[0] == 0x03u && uout[3] == 60u && uout[64] == 0x03u && uout[67] == 60u);
    size_t got2 = tb376fc_bt_hci_bridge_pop_uart_tx(&br, uout, 150u);
    assert(got2 == 128u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);

    /* Controller sends Evt 0x13 NOCP(hdl=0x0005, n=4):
     *   - 4x60B = 240B completed -> 1 host 192B packet completed (48B remainder) -> host gets NOCP(n=1)!
     *   - Remaining 2 staged 60B frames immediately flush to uart_tx_q! */
    const uint8_t nocp4[8] = { 0x04u, 0x13u, 5u, 1u, 0x05u, 0x00u, 4u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp4, sizeof(nocp4)) == 8u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 8u && hout[1] == 0x13u && rd_le16(hout + 4u) == 0x0005u && rd_le16(hout + 6u) == 1u);
    assert(br.sco_air_in_flight == 2u && br.sco_host_in_flight == 1u && br.sco_stage_q.count == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 128u && uout[0] == 0x03u && uout[3] == 60u);

    /* Controller sends NOCP(n=2) -> air_in_flight=0, stage=0, host_in_flight=1 -> releases final host NOCP(1)! */
    const uint8_t nocp2[8] = { 0x04u, 0x13u, 5u, 1u, 0x05u, 0x00u, 2u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp2, sizeof(nocp2)) == 8u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 8u && rd_le16(hout + 6u) == 1u);
    assert(br.sco_host_in_flight == 0u && br.sco_air_in_flight == 0u);

    /* 6d. Evt 0x10 Hardware Error always logs exact hw_code even if budget=0 */
    br.diag_log_budget = 0u;
    g_log_count = 0u;
    const uint8_t hwerr[4] = { 0x04u, 0x10u, 1u, 0x85u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, hwerr, sizeof(hwerr)) == 4u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 4u && has_log_substr("HW-ERROR code=0x85"));

    /* 6e. Classic TWS A/B controls: bflags 0x0200 suppresses 0x080B -> CS(0x21); 0x0400 forces 0x0C28 to=0 */
    br.diag_log_budget = 64u;
    tb376fc_bt_diag_flags = 0x0600u;
    const uint8_t cmd_080b[11] = { 0x01u, 0x0Bu, 0x08u, 7u, 0xC6u, 0x11u, 0x22u, 0x33u, 0x02u, 0xD1u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_080b, sizeof(cmd_080b)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && hout[1] == 0x0Fu && hout[3] == 0x21u && rd_le16(hout + 5u) == 0x080Bu);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);

    const uint8_t cmd_0c28[8] = { 0x01u, 0x28u, 0x0Cu, 4u, 0x01u, 0x00u, 0x30u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0c28, sizeof(cmd_0c28)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 8u && rd_le16(uout + 6u) == 0u);

    /* 6f. Passive AVDTP_SetConfig snoop logs SBC/AAC config bytes without mutating ACL */
    g_log_count = 0u;
    const uint8_t avdtp_setcfg[25] = {
        0x02u, 0x01u, 0x00u, 20u, 0x00u,
        16u, 0x00u, 0x50u, 0x00u,
        0x10u, 0x03u, 0x04u, 0x04u, 0x01u, 0x00u, 0x07u, 0x06u,
        0x00u, 0x00u, 0x21u, 0x15u, 0x02u, 0x35u, 0x00u, 0x00u
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, avdtp_setcfg, sizeof(avdtp_setcfg)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == sizeof(avdtp_setcfg) && memcmp(uout, avdtp_setcfg, sizeof(avdtp_setcfg)) == 0);
    assert(has_log_substr("[a2dp] avdtp-tx sig=0x03"));

    tb376fc_bt_diag_flags = 0u;
}

/* ============================================================================
 * Suite 7: RC4 SW Integer mSBC <-> 16 kHz Linear PCM Bridge, 0xFD02 VSC,
 *          192/192/192/144 PCM Chunking, +17B H2 Resync & bflags 0x0800 HW mSBC
 * ============================================================================ */
static void test_sw_msbc_codec_h2_roundtrip_and_fd02(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    tb376fc_bt_diag_flags = 0u;
    g_log_count = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);

    uint8_t uout[4096], hout[4096];
    size_t ulen = 0u, hlen = 0u;

    /* 7a. Default 0x1005 preserves native 240x4 for 16 kHz Linear PCM */
    uint8_t cc1005[14] = {
        0x04u, 0x0Eu, 11u, 1u, 0x05u, 0x10u, 0x00u,
        0x00u, 0x04u, 0xF0u, 0x08u, 0x00u, 0x04u, 0x00u
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc1005, sizeof(cc1005)) == sizeof(cc1005));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == sizeof(cc1005) && hout[9] == 240u);
    assert(has_log_substr("0x1005 acl=1024x8 sco=240x4"));

    /* 7b. _BCM_WriteWBSEnable v2 (0xFD02) synthesizes clean CC(st=0x00) */
    const uint8_t cmd_fd02[9] = { 0x01u, 0x02u, 0xFDu, 5u, 0x01u, 0x02u, 0x00u, 0x01u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_fd02, sizeof(cmd_fd02)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && hout[1] == 0x0Eu && rd_le16(hout + 4u) == 0xFD02u && hout[6] == 0x00u);

    /* 7c. 0x0428 (vs=0x0063 WBS) -> 0x043D (Air=0x03 Transparent, Host=0x03, dp=0x00, sw_msbc=1) */
    uint8_t cmd_0428[21];
    memset(cmd_0428, 0, sizeof(cmd_0428));
    cmd_0428[0] = 0x01u; wr_le16(cmd_0428 + 1u, 0x0428u); cmd_0428[3] = 17u;
    wr_le16(cmd_0428 + 4u, 0x0001u);
    wr_le32(cmd_0428 + 6u, 8000u);
    wr_le32(cmd_0428 + 10u, 8000u);
    wr_le16(cmd_0428 + 14u, 13u);
    wr_le16(cmd_0428 + 16u, 0x0063u);
    cmd_0428[18] = 0x02u;
    wr_le16(cmd_0428 + 19u, 0x03C0u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0428, sizeof(cmd_0428)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 63u && rd_le16(uout + 1u) == 0x043Du && uout[14] == 0x03u && uout[36] == 0x03u);
    assert(br.sco_pending_sw_msbc == 1u);

    /* Evt 0x2C up on hdl=0x0004 (rx=60, tx=60) */
    uint8_t evt2c[20];
    memset(evt2c, 0, sizeof(evt2c));
    evt2c[0] = 0x04u; evt2c[1] = 0x2Cu; evt2c[2] = 17u; evt2c[3] = 0x00u;
    wr_le16(evt2c + 4u, 0x0004u);
    evt2c[12] = 0x02u; evt2c[13] = 12u;
    wr_le16(evt2c + 15u, 60u); wr_le16(evt2c + 17u, 60u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_sw_msbc[0] == 1u);

    /* 7d. Feed 20 frames (4800B = 2400 samples) of 1 kHz triangle/square-ish 16 kHz PCM
     * in Apple bluetoothd's exact 192/192/192/144 (720B) burst pattern! */
    static const uint8_t chunk_lens[4] = { 192u, 192u, 192u, 144u };
    uint8_t all_pcm[240u * 12u];
    for (uint32_t i = 0u; i < 120u * 12u; ++i) {
        const uint32_t ph = i & 15u; /* 16 samples/period = 1000 Hz @ 16 kHz */
        const int16_t s = (ph < 8u) ? (int16_t)(12000 - (int32_t)ph * 3000)
                                    : (int16_t)(-12000 + (int32_t)(ph - 8u) * 3000);
        all_pcm[i * 2u]     = (uint8_t)((uint16_t)s & 0xFFu);
        all_pcm[i * 2u + 1u] = (uint8_t)(((uint16_t)s >> 8u) & 0xFFu);
    }
    uint8_t air_h2[60u * 12u];
    size_t air_pos = 0u;
    size_t pcm_off = 0u;
    for (uint32_t b = 0u; b < 4u; ++b) {
        for (uint32_t c = 0u; c < 4u; ++c) {
            const uint8_t clen = chunk_lens[c];
            uint8_t sco_tx[4u + 192u];
            sco_tx[0] = 0x03u; wr_le16(sco_tx + 1u, 0x0004u); sco_tx[3] = clen;
            memcpy(sco_tx + 4u, all_pcm + pcm_off, clen);
            pcm_off += clen;
            assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, sco_tx, 4u + (size_t)clen) == 0u);
        }
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
        assert(ulen == 3u * 64u);
        for (uint32_t f = 0u; f < 3u; ++f) {
            const uint8_t *fp = uout + f * 64u;
            assert(fp[0] == 0x03u && fp[3] == 60u);
            assert(fp[4] == 0x01u && fp[6] == 0xADu && fp[7] == 0x00u && fp[8] == 0x00u);
            assert(tb376fc_bt_msbc_crc8(fp + 6u) == fp[9]);
            memcpy(air_h2 + air_pos, fp + 4u, 60u);
            air_pos += 60u;
        }
    }
    assert(air_pos == 60u * 12u && br.sco_msbc.enc_frames == 12u);

    /* 7e. Loop those 12 H2+mSBC frames back through RX with 2 pre-sync zero packets + 17B misalignment! */
    uint8_t rx_stream[60u * 15u];
    memset(rx_stream, 0, sizeof(rx_stream));
    memcpy(rx_stream + 120u + 17u, air_h2, sizeof(air_h2));
    uint32_t rx_pkts_decoded = 0u;
    for (uint32_t p = 0u; p < 15u; ++p) {
        uint8_t sco_rx[64];
        sco_rx[0] = 0x03u; wr_le16(sco_rx + 1u, 0x0004u); sco_rx[3] = 60u;
        memcpy(sco_rx + 4u, rx_stream + p * 60u, 60u);
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, sco_rx, sizeof(sco_rx)) == 244u);
        drain_all_host(&br, hout, sizeof(hout), &hlen);
        assert(hlen == 244u && hout[0] == 0x03u && rd_le16(hout + 1u) == 0x0004u && hout[3] == 240u);
        if (p < 2u) {
            /* Pre-sync zero packets must produce clean silence, ZERO noise! */
            for (uint32_t k = 4u; k < 244u; ++k) assert(hout[k] == 0u);
        }
        rx_pkts_decoded++;
    }
    assert(rx_pkts_decoded == 15u);
    assert(br.sco_msbc.dec_ok == 12u && br.sco_msbc.dec_plc == 3u && br.sco_msbc.dec_resync >= 1u);
    assert(br.sco_msbc.rx_peak_abs > 22000u); /* +7.5 dB soft-knee uplink boost active by default */

    /* 7e2. Verify soft-knee uplink gain transfer curve: odd symmetry, monotonicity, C0 knees, no overflow */
    {
        static const int16_t probe[8] = { 0, 1000, -1000, 9600, -9600, 16000, 18639, -32768 };
        static const int16_t expect[8] = { 0, 2375, -2375, 22800, -22800, 29200, 29859, -32767 };
        uint8_t buf[TB376FC_BT_MSBC_PCM_BYTES];
        memset(buf, 0, sizeof(buf));
        for (uint32_t i = 0u; i < 8u; ++i) {
            buf[i * 2u]      = (uint8_t)((uint16_t)probe[i] & 0xFFu);
            buf[i * 2u + 1u] = (uint8_t)(((uint16_t)probe[i] >> 8u) & 0xFFu);
        }
        const uint32_t pk = tb376fc_bt_msbc_apply_uplink_gain(buf);
        assert(pk == 32767u);
        for (uint32_t i = 0u; i < 8u; ++i) {
            const int16_t got = (int16_t)((uint16_t)buf[i * 2u] | ((uint16_t)buf[i * 2u + 1u] << 8u));
            assert(got == expect[i]);
        }
    }

    /* 7f. bflags 0x0800 switches 0x0428->0x043D to HW mSBC (Air=0x05) <-> Linear PCM (Host=0x04, 32000 B/s) */
    tb376fc_bt_diag_flags = 0x0800u;
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0428, sizeof(cmd_0428)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 63u && rd_le16(uout + 1u) == 0x043Du);
    assert(uout[14] == 0x05u && uout[19] == 0x05u);  /* Air = mSBC */
    assert(uout[36] == 0x04u && uout[41] == 0x04u);  /* Host = Linear PCM */
    assert(rd_le16(uout + 46u) == 16u && rd_le16(uout + 48u) == 16u);
    assert(uout[50] == 0x02u && uout[51] == 0x02u);  /* 2's complement */
    assert(br.sco_pending_sw_msbc == 0u);
    tb376fc_bt_diag_flags = 0u;
}

/* ============================================================================
 * Suite 8: Narrowband CVSD (8 kHz, vs=0x0060) Fallback:
 *   - 0x0428/0x0429 -> 0x043D/0x043E (Air=0x02 CVSD, Host=0x04 16-bit 8 kHz LPCM, 16000 B/s)
 *   - 120 B/7.5 ms (2-EV3 tx=60) & 60 B/3.75 ms (EV3/HV3 tx=30) exact PCM frame sizing
 *   - Heterogeneous TX burst re-segmentation (96/96/96/72 & 192/168 -> exact 3x120 B) + 4-buf pacing
 *   - Exact FIFO Evt 0x13 NOCP credit conversion (zero drift/leak)
 *   - RX 8 kHz 16-bit LE LPCM +7.5 dB soft-knee boost (+ bflags 0x4000 bypass) & psf!=0 smooth PLC
 *   - Clean WBS (0x0063) <-> CVSD (0x0060) back-to-back switching with zero state leak
 * ============================================================================ */
static void test_cvsd_narrowband_fallback_reseg_nocp_plc_and_gain(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    tb376fc_bt_diag_flags = 0u;
    g_log_count = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);

    uint8_t uout[4096], hout[4096];
    size_t ulen = 0u, hlen = 0u;

    /* 8a. WCN7750 native 0x1005 (sco=240x4) + 0x0C2F SCO flow control enabled */
    uint8_t cc1005[14] = {
        0x04u, 0x0Eu, 11u, 1u, 0x05u, 0x10u, 0x00u,
        0x00u, 0x04u, 0xF0u, 0x08u, 0x00u, 0x04u, 0x00u
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc1005, sizeof(cc1005)) == sizeof(cc1005));
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    const uint8_t cmd_0c2f[5] = { 0x01u, 0x2Fu, 0x0Cu, 1u, 1u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0c2f, sizeof(cmd_0c2f)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == sizeof(cmd_0c2f) && br.sco_fc_enabled == 1u);

    /* 8b. Non-WBS headset: 0x0428 (vs=0x0060 CVSD) -> 0x043D (Air=0x02 CVSD, Host=0x04 LPCM 16b 8kHz) */
    uint8_t cmd_cvsd[21];
    memset(cmd_cvsd, 0, sizeof(cmd_cvsd));
    cmd_cvsd[0] = 0x01u; wr_le16(cmd_cvsd + 1u, 0x0428u); cmd_cvsd[3] = 17u;
    wr_le16(cmd_cvsd + 4u, 0x0001u);
    wr_le32(cmd_cvsd + 6u, 8000u);
    wr_le32(cmd_cvsd + 10u, 8000u);
    wr_le16(cmd_cvsd + 14u, 10u);
    wr_le16(cmd_cvsd + 16u, 0x0060u); /* CVSD + 16-bit 2's comp Linear PCM */
    cmd_cvsd[18] = 0x01u;
    wr_le16(cmd_cvsd + 19u, 0x003Fu);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_cvsd, sizeof(cmd_cvsd)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 63u && rd_le16(uout + 1u) == 0x043Du && uout[3] == 59u);
    assert(uout[14] == 0x02u && uout[19] == 0x02u); /* Air = CVSD */
    assert(uout[36] == 0x04u && uout[41] == 0x04u); /* Host = Linear PCM */
    assert(rd_le32(uout + 28u) == 16000u && rd_le32(uout + 32u) == 16000u); /* 8kHz * 2B */
    assert(rd_le16(uout + 46u) == 16u && rd_le16(uout + 48u) == 16u);
    assert(uout[50] == 0x02u && uout[51] == 0x02u); /* 2's complement */
    assert(uout[54] == 0x00u && uout[55] == 0x00u); /* HCI data path */
    assert(br.sco_pending_sw_msbc == 0u && br.sco_pending_cvsd_pcm == 1u);

    /* Evt 0x2C up on hdl=0x0006 (2-EV3 eSCO: rx=60, tx=60, air_mode=0x02 CVSD -> host=120 B PCM) */
    uint8_t evt2c[20];
    memset(evt2c, 0, sizeof(evt2c));
    evt2c[0] = 0x04u; evt2c[1] = 0x2Cu; evt2c[2] = 17u; evt2c[3] = 0x00u;
    wr_le16(evt2c + 4u, 0x0006u);
    evt2c[12] = 0x02u; /* eSCO */
    evt2c[13] = 12u;   /* 7.5 ms */
    wr_le16(evt2c + 15u, 60u);
    wr_le16(evt2c + 17u, 60u);
    evt2c[19] = 0x02u; /* Air_Mode = CVSD */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == sizeof(evt2c));
    assert(br.sco_pending_cvsd_pcm == 0u);
    assert(br.sco_sw_msbc[0] == 0u && br.sco_cvsd_pcm[0] == 1u);
    assert(br.sco_tx_host_len[0] == 120u && br.sco_rx_host_len[0] == 120u);

    /* 8c. Fast-path exact 120 B TX passes 1:1 immediately */
    uint8_t tx120[124];
    tx120[0] = 0x03u; wr_le16(tx120 + 1u, 0x0006u); tx120[3] = 120u;
    for (uint32_t i = 0u; i < 120u; ++i) tx120[4u + i] = (uint8_t)(0x10u + i);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, tx120, sizeof(tx120)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 124u && memcmp(uout, tx120, sizeof(tx120)) == 0);
    assert(br.sco_air_in_flight == 1u && br.sco_host_in_flight == 1u);
    const uint8_t nocp1[8] = { 0x04u, 0x13u, 5u, 1u, 0x06u, 0x00u, 1u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp1, sizeof(nocp1)) == 8u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 8u && rd_le16(hout + 6u) == 1u);
    assert(br.sco_air_in_flight == 0u && br.sco_host_in_flight == 0u);

    /* 8d. Heterogeneous 96/96/96/72 (360 B = 3x120 B) + 192/168 (360 B = 3x120 B) bursts:
     * Controller has 4 buffers -> first 4x120 B go to UART, remaining 2x120 B stage cleanly! */
    uint8_t pcm720[720];
    for (uint32_t i = 0u; i < 720u; ++i) pcm720[i] = (uint8_t)((i * 7u + 3u) & 0xFFu);
    static const uint8_t chunks[6] = { 96u, 96u, 96u, 72u, 192u, 168u };
    size_t off = 0u;
    for (uint32_t c = 0u; c < 6u; ++c) {
        uint8_t pkt[4u + 192u];
        pkt[0] = 0x03u; wr_le16(pkt + 1u, 0x0006u); pkt[3] = chunks[c];
        memcpy(pkt + 4u, pcm720 + off, chunks[c]);
        off += chunks[c];
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pkt, 4u + (size_t)chunks[c]) == 0u);
    }
    assert(br.sco_reseg_len == 0u);
    assert(br.sco_air_in_flight == 4u && br.sco_host_in_flight == 6u);
    assert(br.sco_stage_q.count == 2u * 124u);

    /* Verify exact 4x120 B frames on UART matching pcm720[0..480) byte-for-byte */
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 4u * 124u);
    for (uint32_t f = 0u; f < 4u; ++f) {
        const uint8_t *fp = uout + f * 124u;
        assert(fp[0] == 0x03u && rd_le16(fp + 1u) == 0x0006u && fp[3] == 120u);
        assert(memcmp(fp + 4u, pcm720 + f * 120u, 120u) == 0);
    }

    /* NOCP(3): 3x120 B = 360 B -> exact 4 host packets (96+96+96+72) completed, 2 staged flush! */
    const uint8_t nocp3[8] = { 0x04u, 0x13u, 5u, 1u, 0x06u, 0x00u, 3u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp3, sizeof(nocp3)) == 8u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 8u && rd_le16(hout + 6u) == 4u);
    assert(br.sco_air_in_flight == 3u && br.sco_host_in_flight == 2u && br.sco_stage_q.count == 0u);

    /* Remaining 2x120 B frames on UART match pcm720[480..720) byte-for-byte */
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 2u * 124u);
    for (uint32_t f = 0u; f < 2u; ++f) {
        const uint8_t *fp = uout + f * 124u;
        assert(fp[0] == 0x03u && fp[3] == 120u);
        assert(memcmp(fp + 4u, pcm720 + (4u + f) * 120u, 120u) == 0);
    }

    /* Final NOCP(3): 3x120 B = 360 B -> exact 2 host packets (192+168) completed, 0 drift! */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp3, sizeof(nocp3)) == 8u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 8u && rd_le16(hout + 6u) == 2u);
    assert(br.sco_air_in_flight == 0u && br.sco_host_in_flight == 0u && br.sco_reseg_host_bytes == 0u);

    /* 8e. CVSD RX: 120 B 8 kHz 16-bit LE LPCM gets +7.5 dB soft-knee boost (1000 -> 2375) */
    uint8_t rx120[124];
    rx120[0] = 0x03u; wr_le16(rx120 + 1u, 0x0006u); rx120[3] = 120u;
    for (uint32_t i = 0u; i < 60u; ++i) {
        const int16_t s = (i == 59u) ? 4000 : ((i & 1u) ? -1000 : 1000);
        wr_le16(rx120 + 4u + i * 2u, (uint16_t)s);
    }
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx120, sizeof(rx120)) == 124u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 124u && hout[0] == 0x03u && rd_le16(hout + 1u) == 0x0006u && hout[3] == 120u);
    assert((int16_t)rd_le16(hout + 4u) == 2375);
    assert((int16_t)rd_le16(hout + 6u) == -2375);
    assert((int16_t)rd_le16(hout + 4u + 59u * 2u) == 9500); /* 4000 * 19 / 8 = 9500 */
    assert(br.sco_cvsd_rx_peak_abs == 9500u);

    /* 8f. CVSD RX lost packet (psf=2, plen=0) emits clean 120 B smooth-decay PLC with psf=0! */
    uint8_t rx_lost[4];
    rx_lost[0] = 0x03u; wr_le16(rx_lost + 1u, (uint16_t)(0x0006u | 0x2000u)); rx_lost[3] = 0u;
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx_lost, sizeof(rx_lost)) == 124u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 124u && hout[0] == 0x03u && rd_le16(hout + 1u) == 0x0006u && hout[3] == 120u);
    const int16_t plc0 = (int16_t)rd_le16(hout + 4u);
    const int16_t plc59 = (int16_t)rd_le16(hout + 4u + 59u * 2u);
    assert(plc0 == (9500 * 15) / 16 && plc59 < plc0 && plc59 >= 0);
    assert(br.sco_cvsd_rx_plc == 1u);

    /* 8g. bflags 0x4000 disables uplink gain (unity passthrough on CVSD RX) */
    tb376fc_bt_diag_flags = 0x4000u;
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx120, sizeof(rx120)) == 124u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 124u && (int16_t)rd_le16(hout + 4u) == 1000);
    tb376fc_bt_diag_flags = 0u;

    /* 8h. Disconnect CVSD -> EV3/HV3 (tx=30, rx=30 -> 60 B PCM) via 0x0429 incoming -> WBS 0x0063 switch */
    const uint8_t disc6[7] = { 0x04u, 0x05u, 4u, 0x00u, 0x06u, 0x00u, 0x13u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc6, sizeof(disc6)) == sizeof(disc6));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_sco_active_count(&br) == 0u);

    uint8_t cmd_acc_cvsd[25];
    cmd_acc_cvsd[0] = 0x01u; wr_le16(cmd_acc_cvsd + 1u, 0x0429u); cmd_acc_cvsd[3] = 21u;
    memset(cmd_acc_cvsd + 4u, 0x33u, 6u);
    memcpy(cmd_acc_cvsd + 10u, cmd_cvsd + 6u, 15u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_acc_cvsd, sizeof(cmd_acc_cvsd)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 67u && rd_le16(uout + 1u) == 0x043Eu);
    assert(br.sco_pending_cvsd_pcm == 1u && br.sco_pending_sw_msbc == 0u);

    evt2c[12] = 0x00u; evt2c[13] = 6u; wr_le16(evt2c + 15u, 30u); wr_le16(evt2c + 17u, 30u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_cvsd_pcm[0] == 1u && br.sco_tx_host_len[0] == 60u && br.sco_rx_host_len[0] == 60u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc6, sizeof(disc6)) == sizeof(disc6));
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    /* Switch back to WBS mSBC (vs=0x0063) -> verifies zero stale cvsd_pcm flag! */
    wr_le16(cmd_cvsd + 16u, 0x0063u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_cvsd, sizeof(cmd_cvsd)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.sco_pending_sw_msbc == 1u && br.sco_pending_cvsd_pcm == 0u);
    evt2c[12] = 0x02u; evt2c[13] = 12u; wr_le16(evt2c + 15u, 60u); wr_le16(evt2c + 17u, 60u); evt2c[19] = 0x03u;
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_sw_msbc[0] == 1u && br.sco_cvsd_pcm[0] == 0u);
}

/* ============================================================================
 * Suite 9: S2Idle Poll Backoff (40/200/2000ms) + Conn Tracking + LE Pending + Sleep Diag Gate
 * ============================================================================ */
static void test_s2idle_poll_backoff_and_sleep_diag_gate(void) {
    /* 9a. Worker idle wait cadence across all awake/asleep/connected/busy states */
    assert(tb376fc_bt_worker_idle_wait_us(1u, 0u, 1u, 0u, 0u, 0u, 0u) == TB376FC_BT_IDLE_WAIT_SLEEP_DEEP_US);
    assert(tb376fc_bt_worker_idle_wait_us(1u, 0u, 0u, 0u, 0u, 0u, 0u) == 2000000u);
    assert(tb376fc_bt_worker_idle_wait_us_ex(1u, 0u, 1u, 0u, 0u, 0u, 0u, 0u) == 2000000u);
    /* Connected BLE/Classic HID/Pen/Headset link preserves responsive 200 ms poll in S2Idle */
    assert(tb376fc_bt_worker_idle_wait_us_ex(1u, 0u, 1u, 0u, 0u, 0u, 0u, 1u) == TB376FC_BT_IDLE_WAIT_SLEEP_CONN_US);
    assert(tb376fc_bt_worker_idle_wait_us_ex(1u, 0u, 1u, 0u, 0u, 0u, 0u, 2u) == 200000u);
    /* Active SCO, queued TX/RX, or recent streaming MUST stay at 1 ms even while screen is off */
    assert(tb376fc_bt_worker_idle_wait_us_ex(1u, 1u, 1u, 0u, 0u, 0u, 0u, 1u) == 1000u);
    assert(tb376fc_bt_worker_idle_wait_us_ex(1u, 0u, 1u, 1u, 0u, 0u, 0u, 1u) == 1000u);
    assert(tb376fc_bt_worker_idle_wait_us_ex(1u, 0u, 1u, 0u, 12u, 0u, 0u, 0u) == 1000u);
    assert(tb376fc_bt_worker_idle_wait_us_ex(1u, 0u, 1u, 0u, 0u, 8u, 0u, 0u) == 1000u);
    /* Pending LE connect/establishment: 150 ms when no active link, responsive 40 ms when active link exists */
    assert(tb376fc_bt_worker_idle_wait_us_ex(1u, 0u, 1u, 0u, 0u, 0u, 1u, 0u) == TB376FC_BT_IDLE_WAIT_SLEEP_BUSY_IDLE_US);
    assert(tb376fc_bt_worker_idle_wait_us_ex(1u, 0u, 1u, 0u, 0u, 0u, 1u, 0u) == 150000u);
    assert(tb376fc_bt_worker_idle_wait_us_ex(1u, 0u, 1u, 0u, 0u, 0u, 1u, 1u) == TB376FC_BT_IDLE_WAIT_SLEEP_BUSY_US);
    assert(tb376fc_bt_worker_idle_wait_us_ex(1u, 0u, 1u, 0u, 0u, 0u, 1u, 1u) == 40000u);
    /* Awake cadences unchanged */
    assert(tb376fc_bt_worker_idle_wait_us_ex(0u, 0u, 1u, 0u, 0u, 0u, 0u, 0u) == 4000u);
    assert(tb376fc_bt_worker_idle_wait_us_ex(0u, 0u, 1u, 0u, 0u, 0u, 0u, 1u) == 4000u);
    assert(tb376fc_bt_worker_idle_wait_us_ex(0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u) == 20000u);
    assert(tb376fc_bt_worker_idle_wait_us_ex(0u, 1u, 1u, 0u, 0u, 0u, 0u, 0u) == 1000u);

    /* 9b. Live bridge LE/Classic active connection & LE pending state transitions */
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    const uint8_t peer[6] = { 0x19u, 0x00u, 0x11u, 0x22u, 0xCEu, 0x28u };
    tb376fc_bt_diag_flags = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    assert(tb376fc_bt_hci_bridge_is_le_pending(NULL) == 0u);
    assert(tb376fc_bt_hci_bridge_is_le_pending(&br) == 0u);
    assert(tb376fc_bt_hci_bridge_active_conn_count(NULL) == 0u);
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 0u);

    /* Feed LE Enhanced Connection Complete -> le_establishing_hdl set -> le_pending == 1, conn == 1 */
    feed_le_enh_conn_complete(&br, 0x0002u, peer);
    assert(tb376fc_bt_hci_bridge_is_le_pending(&br) == 1u);
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 1u);

    /* Feed Evt 0x0C (Read Remote Version Complete) -> clears establishment window -> le_pending == 0, conn still 1 */
    const uint8_t evt0c[11] = { 0x04u, 0x0Cu, 8u, 0x00u, 0x02u, 0x00u, 0x0Cu, 0x4Cu, 0x00u, 0x01u, 0x00u };
    uint8_t hout[64];
    size_t hlen = 0u;
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt0c, sizeof(evt0c)) == sizeof(evt0c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_is_le_pending(&br) == 0u);
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 1u);

    /* Classic BR/EDR ACL Connection Complete (evt=0x03, link_type=0x01) increments active_conn_count to 2;
     * duplicate handle ignored; SCO link_type=0x00 ignored; Disconnection Complete decrements cleanly back to 0. */
    const uint8_t classic_acl[14] = {
        0x04u, 0x03u, 11u, 0x00u, 0x0Cu, 0x00u,
        0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u,
        0x01u, 0x00u
    };
    const uint8_t classic_sco[14] = {
        0x04u, 0x03u, 11u, 0x00u, 0x0Du, 0x00u,
        0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u,
        0x00u, 0x00u
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, classic_acl, sizeof(classic_acl)) == sizeof(classic_acl));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 2u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, classic_acl, sizeof(classic_acl)) == sizeof(classic_acl));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 2u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, classic_sco, sizeof(classic_sco)) == sizeof(classic_sco));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 2u);

    const uint8_t disc_classic[7] = { 0x04u, 0x05u, 4u, 0x00u, 0x0Cu, 0x00u, 0x13u };
    const uint8_t disc_le[7]      = { 0x04u, 0x05u, 4u, 0x00u, 0x02u, 0x00u, 0x13u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc_classic, sizeof(disc_classic)) == sizeof(disc_classic));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 1u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc_le, sizeof(disc_le)) == sizeof(disc_le));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 0u);

    /* HCI_Reset clears active Classic + LE connection counts */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, classic_acl, sizeof(classic_acl)) == sizeof(classic_acl));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 1u);
    const uint8_t hci_rst[4] = { 0x01u, 0x03u, 0x0Cu, 0x00u };
    (void)tb376fc_bt_hci_bridge_feed_host_tx(&br, hci_rst, sizeof(hci_rst));
    uint8_t uout_rst[16];
    size_t ulen_rst = 0u;
    drain_all_uart(&br, uout_rst, sizeof(uout_rst), &ulen_rst);
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 0u);

    /* reset_session clears active Classic + LE connection counts */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, classic_acl, sizeof(classic_acl)) == sizeof(classic_acl));
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 1u);
    tb376fc_bt_hci_bridge_reset_session(&br);
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 0u);

    /* Deferred 0x2043 flag marks LE pending */
    br.deferred_2043_valid = 1u;
    assert(tb376fc_bt_hci_bridge_is_le_pending(&br) == 1u);
    br.deferred_2043_valid = 0u;
    assert(tb376fc_bt_hci_bridge_is_le_pending(&br) == 0u);

    /* 9c. Sleep diagnostic log gate silences routine chatter while preserving faults/SCO/gestures */
    const char *routine_lines[5] = {
        "[tb376fc-bt][diag] tx op=0x2043 len=42 fp=1",
        "[tb376fc-bt][hci-rx] other h4=0x02 b1=0x02 len=13",
        "[tb376fc-bt][adv] cache 0x2035 hdl=0 (pre-0x2036)",
        "[tb376fc-bt][vsc] #27 op=0xfdc1 plen=3 sub=0x02 reply_st=0x00",
        "[tb376fc-bt][pen-snoop] ntf hdl=0x0002 att=0x001d alen=4 v=55 ver=0"
    };
    for (unsigned i = 0u; i < 5u; ++i) {
        assert(tb376fc_bt_should_log_bridge_line(routine_lines[i], 0u, 0u) == 1u); /* awake: log */
        assert(tb376fc_bt_should_log_bridge_line(routine_lines[i], 1u, 1u) == 1u); /* verbose: log */
        assert(tb376fc_bt_should_log_bridge_line(routine_lines[i], 1u, 0u) == 0u); /* asleep: mute */
    }
    const char *critical_lines[6] = {
        "[tb376fc-bt][hci-rx] HW-ERROR code=0x01",
        "[tb376fc-bt][hci-rx] BUF-OVERFLOW lt=1",
        "[tb376fc-bt][diag] CC-ERR op=0x2043 st=0x0c",
        "[tb376fc-bt][sco] cts-watchdog tripped -> 0x0406 hdl=0x0005",
        "[tb376fc-bt][diag] sco-reject op=0x0428",
        "[tb376fc-bt][pen-snoop] gesture mask=0x02"
    };
    for (unsigned i = 0u; i < 6u; ++i) {
        assert(tb376fc_bt_should_log_bridge_line(critical_lines[i], 1u, 0u) == 1u);
    }
    assert(tb376fc_bt_should_log_bridge_line(NULL, 0u, 0u) == 0u);
    assert(tb376fc_bt_should_log_bridge_line("", 0u, 0u) == 0u);
}

/* ============================================================================
 * Suite 10: Audited 24A446 VSC Classification, Non-Spoofing, Spam Budget & S2Idle Hold
 * ============================================================================ */
typedef struct VscAuditLogStats {
    uint32_t total;
    uint32_t vsc_ok;
    uint32_t vsc_unk;
    uint32_t scan_lines;
    uint32_t hci_tx_vsc;
    uint32_t hci_rx_scan_cc;
    uint32_t cc_err;
} VscAuditLogStats;

static void on_vsc_audit_log(void *ctx, const char *line) {
    VscAuditLogStats *st = (VscAuditLogStats *)ctx;
    assert(line != NULL);
    assert(strlen(line) <= 220u);
    st->total++;
    if (strstr(line, "[tb376fc-bt][vsc]") != NULL) st->vsc_ok++;
    if (strstr(line, "vsc-unk") != NULL) st->vsc_unk++;
    if (strstr(line, "[tb376fc-bt][scan]") != NULL) st->scan_lines++;
    if (strstr(line, "[tb376fc-bt][hci-tx]") != NULL &&
        strstr(line, "VSC-intercept") != NULL) st->hci_tx_vsc++;
    if (strstr(line, "[tb376fc-bt][hci-rx] CC op=0xfe29 st=0x00") != NULL ||
        strstr(line, "[tb376fc-bt][hci-rx] CC op=0xfe37 st=0x00") != NULL) st->hci_rx_scan_cc++;
    if (strstr(line, "[tb376fc-bt][diag] CC-ERR") != NULL) st->cc_err++;
}

static void send_vsc_cmd(
    Tb376fcBtHciBridge *br,
    uint16_t op,
    uint8_t plen,
    uint8_t subop,
    uint8_t *out_rx,
    size_t out_cap,
    size_t *out_len) {
    uint8_t cmd[72];
    memset(cmd, 0, sizeof(cmd));
    assert(plen <= 64u);
    cmd[0] = 0x01u;
    wr_le16(cmd + 1u, op);
    cmd[3] = plen;
    if (plen >= 1u) cmd[4] = subop;
    const uint32_t synth = tb376fc_bt_hci_bridge_feed_host_tx(br, cmd, 4u + (size_t)plen);
    assert(synth > 0u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(br) == 0u); /* VSC MUST NEVER leak to QCA UART! */
    drain_all_host(br, out_rx, out_cap, out_len);
    assert(*out_len == (size_t)synth);
    assert(out_rx[0] == 0x04u && out_rx[1] == 0x0Eu && out_rx[2] == (uint8_t)(*out_len - 3u));
    assert(rd_le16(out_rx + 4u) == op);
}

static void test_vsc_audit_non_spoofing_spam_and_s2idle_hold(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    VscAuditLogStats ls;
    memset(&ls, 0, sizeof(ls));
    tb376fc_bt_diag_flags = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_vsc_audit_log, &ls);

    uint8_t rx[64];
    size_t rlen = 0u;

    /* 10a. All 6 audited benign 0xFCE2 telemetry/stats/config VSCs -> st=0x00 + exact binary-verified payload */
    /* #5  0xFCE2 plen=5  sub=0x2a (_BCM_EnableHostWakeReport, EmptyEventParser -> 0B extra, 7B CC) */
    send_vsc_cmd(&br, 0xFCE2u, 5u, 0x2Au, rx, sizeof(rx), &rlen);
    assert(rlen == 7u && rx[6] == 0x00u);

    /* #6  0xFCE2 plen=11 sub=0x2c (_BCM_OlympicSetExtendedScanLimits, ByteStream >=2B -> 4B {0x2c,0,0,0}, 11B CC) */
    send_vsc_cmd(&br, 0xFCE2u, 11u, 0x2Cu, rx, sizeof(rx), &rlen);
    assert(rlen == 11u && rx[6] == 0x00u && rx[7] == 0x2Cu && rx[8] == 0u && rx[9] == 0u && rx[10] == 0u);

    /* #7  0xFCE2 plen=5  sub=0x0b (_BCM_OlympicWriteLESettings, EmptyEventParser -> 0B extra, 7B CC) */
    send_vsc_cmd(&br, 0xFCE2u, 5u, 0x0Bu, rx, sizeof(rx), &rlen);
    assert(rlen == 7u && rx[6] == 0x00u);

    /* #11 0xFCE2 plen=5  sub=0x1c (_BCM_OlympicSetMinAFHLeChannels, EmptyEventParser -> 0B extra, 7B CC) */
    send_vsc_cmd(&br, 0xFCE2u, 5u, 0x1Cu, rx, sizeof(rx), &rlen);
    assert(rlen == 7u && rx[6] == 0x00u);

    /* #15 0xFCE2 plen=5  sub=0x0d (_BCM_OlympicReadProfilingStats, 4x uint16 = 8 zero B, 15B CC) */
    send_vsc_cmd(&br, 0xFCE2u, 5u, 0x0Du, rx, sizeof(rx), &rlen);
    assert(rlen == 15u && rx[6] == 0x00u);
    for (size_t i = 7u; i < 15u; ++i) assert(rx[i] == 0x00u);

    /* #20 0xFCE2 plen=4  sub=0x2d (_BCM_OlympicGetExtendedAdvNumDropped, uint32 = 4 zero B, 11B CC) */
    send_vsc_cmd(&br, 0xFCE2u, 4u, 0x2Du, rx, sizeof(rx), &rlen);
    assert(rlen == 11u && rx[6] == 0x00u && rd_le32(rx + 7u) == 0u);

    assert(br.vsc_benign_handled == 6u);
    assert(ls.vsc_ok == 6u && ls.vsc_unk == 0u && ls.hci_tx_vsc == 0u);

    /* 10b. All 10 audited unsupported Broadcom radio/offload HW VSCs MUST NEVER be spoofed:
     * MUST return st=0x01 + 4B {subop, 0, 0, 0} (11B CC), 0B leaked to UART, AND 0 vsc-unk spam! */
    const struct { uint16_t op; uint8_t plen; uint8_t sub; } unsup_hw[11] = {
        { 0xFCE2u,  7u, 0x13u }, /* #9  _BCM_OlympicCountryCodeSel (RF regulatory table + 4B readback) */
        { 0xFCE2u, 10u, 0x15u }, /* #13 _BCM_OlympicAntennaPreference (dual-antenna switch HW) */
        { 0xFCE2u,  6u, 0x26u }, /* #14 _BCM_OlympicSetSARLocation (Broadcom SAR RF table) */
        { 0xFCE9u,  5u, 0x01u }, /* #10 _BCM_LEMetaEnableFeatures (HW offload bitmask) */
        { 0xFCE9u, 24u, 0x02u }, /* #8  _BCM_LEMetaAddIrk (HW IRK offload list) */
        { 0xFCE9u, 14u, 0x05u }, /* #24 _BCM_LEMetaPCFServiceUUID (HW PCF filter) */
        { 0xFCE9u,  1u, 0x1Eu }, /* #25 _BCM_LEMetaClearAllMatchingRules (HW adv matcher) */
        { 0xFCE9u,  2u, 0x35u }, /* #26 _BCM_LEMetaClearDevicesFromMatchingAddressList */
        { 0xFCE9u,  8u, 0x35u }, /*     _BCM_LEMetaAddDeviceToMatchingAddressList (MUST NOT spoof!) */
        { 0xFCE9u, 57u, 0x37u }, /* #23 _BCM_LEMetaAdvMatchingRuleEnhanced(V2) */
        { 0xFE2Cu, 10u, 0x03u }  /* #21 _BCM_MatchTableConfig (HW MatchTable/AdvBuf offload) */
    };
    for (unsigned i = 0u; i < 11u; ++i) {
        send_vsc_cmd(&br, unsup_hw[i].op, unsup_hw[i].plen, unsup_hw[i].sub, rx, sizeof(rx), &rlen);
        assert(rlen == 11u);
        assert(rx[6] == 0x01u); /* Unknown HCI Command — NEVER spoofed! */
        assert(rx[7] == unsup_hw[i].sub && rx[8] == 0u && rx[9] == 0u && rx[10] == 0u);
    }
    assert(br.vsc_known_unsupported == 11u);
    assert(ls.vsc_unk == 0u); /* Zero noisy [diag] vsc-unk for audited known-unsupported Broadcom HW VSCs! */

    /* 10c. Genuinely unknown VSCs / unseen sub-opcodes MUST STILL return st=0x01 + log [diag] vsc-unk! */
    const struct { uint16_t op; uint8_t plen; uint8_t sub; } truly_unk[4] = {
        { 0xFD23u, 2u, 0x08u },
        { 0xFCE2u, 5u, 0xEEu },
        { 0xFCE9u, 4u, 0x7Fu },
        { 0xFE2Cu, 6u, 0x04u }
    };
    for (unsigned i = 0u; i < 4u; ++i) {
        send_vsc_cmd(&br, truly_unk[i].op, truly_unk[i].plen, truly_unk[i].sub, rx, sizeof(rx), &rlen);
        assert(rlen == 11u && rx[6] == 0x01u && rx[7] == truly_unk[i].sub);
    }
    assert(ls.vsc_unk == 4u);
    assert(br.vsc_known_unsupported == 11u);

    /* 10d. Repeated 0xFE37 / 0xFE29 scan restart storm MUST NOT flood [scan] or [hci-rx] CC,
     * while any real scan CC error (st=0x0c) MUST STILL emit [diag] CC-ERR! */
    const uint8_t fe37_cmd[16] = {
        0x01u, 0x37u, 0xFEu, 12u,
        0x01u, 0x00u, 0x01u, 0x00u, 0x01u, 0x01u, 0x60u, 0x00u, 0x30u, 0x00u, 0x00u, 0x00u
    };
    const uint8_t fe29_on[13]  = { 0x01u, 0x29u, 0xFEu, 9u, 0x01u, 0u, 0x01u, 0u, 0x01u, 0u, 0u, 0u, 0u };
    const uint8_t fe29_off[13] = { 0x01u, 0x29u, 0xFEu, 9u, 0x00u, 0u, 0x00u, 0u, 0x01u, 0u, 0u, 0u, 0u };
    const uint8_t cc_2041_ok[7] = { 0x04u, 0x0Eu, 4u, 1u, 0x41u, 0x20u, 0x00u };
    const uint8_t cc_2042_ok[7] = { 0x04u, 0x0Eu, 4u, 1u, 0x42u, 0x20u, 0x00u };
    const uint8_t cc_2042_err[7] = { 0x04u, 0x0Eu, 4u, 1u, 0x42u, 0x20u, 0x0Cu };
    uint8_t uout[64];
    size_t ulen = 0u;
    for (unsigned i = 0u; i < 20u; ++i) {
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe37_cmd, sizeof(fe37_cmd)) == 0u);
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
        assert(ulen >= 12u);
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_2041_ok, sizeof(cc_2041_ok)) == 7u);
        drain_all_host(&br, rx, sizeof(rx), &rlen);
        assert(rlen == 7u && rd_le16(rx + 4u) == 0xFE37u && rx[6] == 0x00u);

        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_on, sizeof(fe29_on)) == 0u);
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
        assert(ulen == 10u);
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_2042_ok, sizeof(cc_2042_ok)) == 7u);
        drain_all_host(&br, rx, sizeof(rx), &rlen);
        assert(rlen == 7u && rd_le16(rx + 4u) == 0xFE29u && rx[6] == 0x00u);

        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_off, sizeof(fe29_off)) == 0u);
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
        assert(ulen == 10u);
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_2042_ok, sizeof(cc_2042_ok)) == 7u);
        drain_all_host(&br, rx, sizeof(rx), &rlen);
        assert(rlen == 7u && rd_le16(rx + 4u) == 0xFE29u && rx[6] == 0x00u);
    }
    assert(ls.scan_lines == 6u);       /* Capped at 6 instead of 48! */
    assert(ls.hci_tx_vsc == 0u);       /* Zero redundant [hci-tx] (VSC-intercept) spam! */
    assert(ls.hci_rx_scan_cc <= 6u);   /* Capped at <= 6 instead of 60+! */

    /* Inject a real scan-enable error (en=1 -> CC st=0x0C): MUST still report [diag] CC-ERR! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_on, sizeof(fe29_on)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_2042_err, sizeof(cc_2042_err)) == 7u);
    drain_all_host(&br, rx, sizeof(rx), &rlen);
    assert(rlen == 7u && rd_le16(rx + 4u) == 0xFE29u && rx[6] == 0x0Cu);
    assert(ls.cc_err == 1u);

    /* 10e. S2Idle stream-hold window: 500 ms awake or active ACL/SCO data; 8 ms sleep control-only */
    assert(tb376fc_bt_stream_hold_ms(0u, 0u) == TB376FC_BT_STREAM_HOLD_AWAKE_MS);
    assert(tb376fc_bt_stream_hold_ms(0u, 1u) == TB376FC_BT_STREAM_HOLD_AWAKE_MS);
    assert(tb376fc_bt_stream_hold_ms(1u, 1u) == TB376FC_BT_STREAM_HOLD_AWAKE_MS);
    assert(tb376fc_bt_stream_hold_ms(1u, 0u) == TB376FC_BT_STREAM_HOLD_SLEEP_CTRL_MS);
    assert(tb376fc_bt_stream_hold_ms(1u, 0u) == 8u);
}

/* ============================================================================
 * Suite 11: BT-HFP-01 (EV3 30 B mSBC RX Reassembly + TX Chunking + 2-EV3 Parity),
 *           BT-HFP-02 (sco_cts_tripped Clean + Bounded Recovery),
 *           BT-HFP-03 (0x0C2F en=0 >65536 Wrap Stability + plen_q Clear + Direct 0x043D)
 * ============================================================================ */
static void test_bt_hfp_01_02_03_ev3_cts_recovery_and_wrap(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    tb376fc_bt_diag_flags = 0u;
    g_log_count = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);

    uint8_t uout[4096], hout[4096];
    size_t ulen = 0u, hlen = 0u;

    /* Helper templates */
    uint8_t cmd_0428_wbs[21];
    memset(cmd_0428_wbs, 0, sizeof(cmd_0428_wbs));
    cmd_0428_wbs[0] = 0x01u; wr_le16(cmd_0428_wbs + 1u, 0x0428u); cmd_0428_wbs[3] = 17u;
    wr_le16(cmd_0428_wbs + 4u, 0x0001u);
    wr_le32(cmd_0428_wbs + 6u, 8000u);
    wr_le32(cmd_0428_wbs + 10u, 8000u);
    wr_le16(cmd_0428_wbs + 14u, 13u);
    wr_le16(cmd_0428_wbs + 16u, 0x0063u); /* WBS mSBC */
    cmd_0428_wbs[18] = 0x02u;
    wr_le16(cmd_0428_wbs + 19u, 0x03C0u);

    uint8_t evt2c[20];
    memset(evt2c, 0, sizeof(evt2c));
    evt2c[0] = 0x04u; evt2c[1] = 0x2Cu; evt2c[2] = 17u; evt2c[3] = 0x00u;
    evt2c[12] = 0x02u; /* eSCO */

    /* ---- 11a. BT-HFP-01: EV3 (30 B air) mSBC TX chunking + RX reassembly + NOCP + 2-EV3 parity ---- */
    uint8_t cc1005[14] = {
        0x04u, 0x0Eu, 11u, 1u, 0x05u, 0x10u, 0x00u,
        0x00u, 0x04u, 0xF0u, 0x08u, 0x00u, 0x08u, 0x00u /* sco=240x8 */
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc1005, sizeof(cc1005)) == sizeof(cc1005));
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    /* Negotiate EV3 (tx=30, rx=30) WBS mSBC on hdl=0x0004 */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0428_wbs, sizeof(cmd_0428_wbs)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 63u && rd_le16(uout + 1u) == 0x043Du);
    wr_le16(evt2c + 4u, 0x0004u);
    evt2c[13] = 6u; /* 3.75 ms EV3 interval */
    wr_le16(evt2c + 15u, 30u); /* rx_len = 30 */
    wr_le16(evt2c + 17u, 30u); /* tx_len = 30 */
    evt2c[19] = 0x03u;         /* Transparent */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_sw_msbc[0] == 1u && br.sco_tx_air_len[0] == 30u && br.sco_rx_air_len[0] == 30u);
    assert(br.sco_msbc.rx_slot_bytes == 30u);

    /* Generate 12 frames (2880 B) of 1 kHz 16 kHz PCM and feed in Apple's 192/192/192/144 chunks */
    uint8_t all_pcm[240u * 12u];
    for (uint32_t i = 0u; i < 120u * 12u; ++i) {
        const uint32_t ph = i & 15u;
        const int16_t s = (ph < 8u) ? (int16_t)(12000 - (int32_t)ph * 3000)
                                    : (int16_t)(-12000 + (int32_t)(ph - 8u) * 3000);
        wr_le16(all_pcm + i * 2u, (uint16_t)s);
    }
    static const uint8_t chunk_lens[4] = { 192u, 192u, 192u, 144u };
    uint8_t ev3_air[30u * 24u];
    size_t ev3_pos = 0u;
    size_t pcm_off = 0u;
    for (uint32_t b = 0u; b < 4u; ++b) {
        for (uint32_t c = 0u; c < 4u; ++c) {
            uint8_t sco_tx[4u + 192u];
            sco_tx[0] = 0x03u; wr_le16(sco_tx + 1u, 0x0004u); sco_tx[3] = chunk_lens[c];
            memcpy(sco_tx + 4u, all_pcm + pcm_off, chunk_lens[c]);
            pcm_off += chunk_lens[c];
            assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, sco_tx, 4u + (size_t)chunk_lens[c]) == 0u);
        }
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
        /* 3 mSBC frames (180 B) MUST emit as EXACT 6 x 30 B EV3 packets (6 x 34 B = 204 B)! */
        assert(ulen == 6u * 34u);
        for (uint32_t k = 0u; k < 6u; ++k) {
            const uint8_t *fp = uout + k * 34u;
            assert(fp[0] == 0x03u && rd_le16(fp + 1u) == 0x0004u && fp[3] == 30u);
            memcpy(ev3_air + ev3_pos, fp + 4u, 30u);
            ev3_pos += 30u;
        }
    }
    assert(ev3_pos == 720u && br.sco_msbc.enc_frames == 12u && br.sco_reseg_len == 0u);
    for (uint32_t f = 0u; f < 12u; ++f) {
        const uint8_t *h2 = ev3_air + f * 60u;
        assert(h2[0] == 0x01u && h2[2] == 0xADu && h2[3] == 0x00u && h2[4] == 0x00u);
        assert(tb376fc_bt_msbc_crc8(h2 + 2u) == h2[5]);
    }

    /* Aligned EV3 RX (24 x 30 B): odd packets MUST emit 0 B (NO PLC!), even packets emit exact 244 B! */
    uint32_t ev3_pcm_emitted = 0u;
    for (uint32_t p = 0u; p < 24u; ++p) {
        uint8_t sco_rx[34];
        sco_rx[0] = 0x03u; wr_le16(sco_rx + 1u, 0x0004u); sco_rx[3] = 30u;
        memcpy(sco_rx + 4u, ev3_air + p * 30u, 30u);
        const uint32_t pushed = tb376fc_bt_hci_bridge_feed_uart_rx(&br, sco_rx, sizeof(sco_rx));
        if ((p & 1u) == 0u) {
            assert(pushed == 0u);
            assert(tb376fc_bt_hci_bridge_host_rx_avail(&br) == 0u);
        } else {
            assert(pushed == 244u);
            drain_all_host(&br, hout, sizeof(hout), &hlen);
            assert(hlen == 244u && hout[0] == 0x03u && rd_le16(hout + 1u) == 0x0004u && hout[3] == 240u);
            ev3_pcm_emitted++;
        }
    }
    assert(ev3_pcm_emitted == 12u);
    assert(br.sco_msbc.dec_ok == 12u && br.sco_msbc.dec_plc == 0u);
    assert(br.sco_msbc.rx_peak_abs > 22000u); /* +7.5 dB soft-knee uplink gain preserved */

    /* EV3 RX lost half-frames (psf=2, plen=0): exact 1 PLC per lost 60 B window, zero double-emit! */
    {
        uint8_t rx_half[34];
        rx_half[0] = 0x03u; wr_le16(rx_half + 1u, 0x0004u); rx_half[3] = 30u;
        memcpy(rx_half + 4u, ev3_air, 30u);
        uint8_t rx_lost[4] = { 0x03u, 0x04u, 0x20u, 0x00u }; /* hdl=0x0004, psf=2, plen=0 */

        /* Half1 valid (0 B) + Half2 lost -> exact 1 PLC (244 B) */
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx_half, sizeof(rx_half)) == 0u);
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx_lost, sizeof(rx_lost)) == 244u);
        drain_all_host(&br, hout, sizeof(hout), &hlen);
        assert(hlen == 244u && br.sco_msbc.dec_plc == 1u);

        /* Half1 lost (0 B) + Half2 valid (broken frame -> 1 PLC) + Next full good frame (0 B, then DECODED!) */
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx_lost, sizeof(rx_lost)) == 0u);
        memcpy(rx_half + 4u, ev3_air + 30u, 30u);
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx_half, sizeof(rx_half)) == 244u);
        drain_all_host(&br, hout, sizeof(hout), &hlen);
        assert(hlen == 244u && br.sco_msbc.dec_plc == 2u);

        memcpy(rx_half + 4u, ev3_air + 60u, 30u);
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx_half, sizeof(rx_half)) == 0u);
        memcpy(rx_half + 4u, ev3_air + 90u, 30u);
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx_half, sizeof(rx_half)) == 244u);
        drain_all_host(&br, hout, sizeof(hout), &hlen);
        assert(hlen == 244u && br.sco_msbc.dec_ok == 13u && br.sco_msbc.dec_plc == 2u);
    }

    /* EV3 RX misaligned (+17 B offset + 60 B pre-sync zeros) -> exact 1.0x pacing (2 PLC + 12 OK) */
    {
        tb376fc_bt_msbc_reset(&br.sco_msbc);
        br.sco_msbc.rx_slot_bytes = 30u;
        uint8_t rx_mis[30u * 28u];
        memset(rx_mis, 0, sizeof(rx_mis));
        memcpy(rx_mis + 60u + 17u, ev3_air, 720u);
        uint32_t out_frames = 0u;
        for (uint32_t p = 0u; p < 28u; ++p) {
            uint8_t sco_rx[34];
            sco_rx[0] = 0x03u; wr_le16(sco_rx + 1u, 0x0004u); sco_rx[3] = 30u;
            memcpy(sco_rx + 4u, rx_mis + p * 30u, 30u);
            const uint32_t pushed = tb376fc_bt_hci_bridge_feed_uart_rx(&br, sco_rx, sizeof(sco_rx));
            if (pushed > 0u) {
                assert(pushed == 244u);
                drain_all_host(&br, hout, sizeof(hout), &hlen);
                assert(hlen == 244u);
                out_frames++;
            }
        }
        assert(out_frames == 14u); /* 28 x 30 B = 840 B = EXACT 14 x 60 B frames (2 PLC + 12 OK)! */
        assert(br.sco_msbc.dec_ok == 12u && br.sco_msbc.dec_plc == 2u && br.sco_msbc.dec_resync >= 1u);
    }

    /* EV3 NOCP credit ratio with 0x0C2F en=1: 2 x 30 B air NOCP = 240 B host PCM -> exact 1 host NOCP */
    {
        const uint8_t cmd_fc1[5] = { 0x01u, 0x2Fu, 0x0Cu, 1u, 1u };
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_fc1, sizeof(cmd_fc1)) == 0u);
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
        uint8_t tx240[244];
        tx240[0] = 0x03u; wr_le16(tx240 + 1u, 0x0004u); tx240[3] = 240u;
        memcpy(tx240 + 4u, all_pcm, 240u);
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, tx240, sizeof(tx240)) == 0u);
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
        assert(ulen == 2u * 34u && br.sco_air_in_flight == 2u && br.sco_host_in_flight == 1u);
        const uint8_t nocp_ev3_1[8] = { 0x04u, 0x13u, 5u, 1u, 0x04u, 0x00u, 1u, 0x00u };
        /* First 30 B air NOCP = 120 B PCM (<240 B): host gets 0 NOCP yet */
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp_ev3_1, sizeof(nocp_ev3_1)) == 0u);
        assert(br.sco_air_in_flight == 1u && br.sco_host_in_flight == 1u);
        /* Second 30 B air NOCP = +120 B = 240 B PCM -> host gets EXACT 1 NOCP! */
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp_ev3_1, sizeof(nocp_ev3_1)) == 8u);
        drain_all_host(&br, hout, sizeof(hout), &hlen);
        assert(hlen == 8u && rd_le16(hout + 6u) == 1u);
        assert(br.sco_air_in_flight == 0u && br.sco_host_in_flight == 0u);
        const uint8_t cmd_fc0[5] = { 0x01u, 0x2Fu, 0x0Cu, 1u, 0u };
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_fc0, sizeof(cmd_fc0)) == 0u);
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
    }

    /* Switch back to 2-EV3 (tx=60, rx=60): single-packet 60 B path 100% preserved! */
    const uint8_t disc4[7] = { 0x04u, 0x05u, 4u, 0x00u, 0x04u, 0x00u, 0x13u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc4, sizeof(disc4)) == sizeof(disc4));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0428_wbs, sizeof(cmd_0428_wbs)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    wr_le16(evt2c + 4u, 0x0004u);
    evt2c[13] = 12u;
    wr_le16(evt2c + 15u, 60u);
    wr_le16(evt2c + 17u, 60u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_tx_air_len[0] == 60u && br.sco_msbc.rx_slot_bytes == 60u);
    {
        uint8_t tx240[244];
        tx240[0] = 0x03u; wr_le16(tx240 + 1u, 0x0004u); tx240[3] = 240u;
        memcpy(tx240 + 4u, all_pcm, 240u);
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, tx240, sizeof(tx240)) == 0u);
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
        assert(ulen == 64u && uout[0] == 0x03u && uout[3] == 60u);
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, uout, 64u) == 244u);
        drain_all_host(&br, hout, sizeof(hout), &hlen);
        assert(hlen == 244u && br.sco_msbc.dec_ok == 1u && br.sco_msbc.dec_plc == 0u);
        const uint8_t rx_lost60[4] = { 0x03u, 0x04u, 0x20u, 0x00u };
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx_lost60, sizeof(rx_lost60)) == 244u);
        drain_all_host(&br, hout, sizeof(hout), &hlen);
        assert(hlen == 244u && br.sco_msbc.dec_plc == 1u);
    }

    /* ---- 11b. BT-HFP-02: sco_cts_tripped clean recovery on SCO disconnect + bounded latch ---- */
    /* Trip #1 on active hdl=0x0004 */
    assert(tb376fc_bt_hci_bridge_sco_cts_abort(&br) == 1u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 7u && rd_le16(uout + 1u) == 0x0406u);
    assert(br.sco_cts_tripped == 1u && br.sco_cts_consec_aborts == 1u);

    /* Before Evt 0x05 arrives, immediate 0x0428 retry is safely rejected with CS(0x11) */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0428_wbs, sizeof(cmd_0428_wbs)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && hout[1] == 0x0Fu && hout[3] == 0x11u);

    /* Evt 0x05 Disconnection Complete(hdl=0x0004) clears sco_cts_tripped automatically! */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc4, sizeof(disc4)) == sizeof(disc4));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_cts_tripped == 0u && br.sco_cts_aborted_count == 0u);

    /* Next HFP call (0x0428) succeeds cleanly -> 0x043D (NO permanent wedge!) */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0428_wbs, sizeof(cmd_0428_wbs)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 63u && rd_le16(uout + 1u) == 0x043Du);
    wr_le16(evt2c + 4u, 0x0005u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    /* Streaming TB376FC_BT_SCO_CTS_HEALTHY_PKTS (100) healthy SCO packets resets consec_aborts to 0 */
    {
        uint8_t rx60[64];
        rx60[0] = 0x03u; wr_le16(rx60 + 1u, 0x0005u); rx60[3] = 60u;
        memcpy(rx60 + 4u, ev3_air, 60u);
        for (uint32_t i = 0u; i < TB376FC_BT_SCO_CTS_HEALTHY_PKTS; ++i) {
            assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx60, sizeof(rx60)) == 244u);
            drain_all_host(&br, hout, sizeof(hout), &hlen);
        }
        assert(br.sco_cts_consec_aborts == 0u);
    }

    /* CS(0x0406, st=0x02 Unknown Conn ID) recovery when remote already tore down SCO */
    assert(tb376fc_bt_hci_bridge_sco_cts_abort(&br) == 1u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.sco_cts_tripped == 1u && br.sco_cts_consec_aborts == 1u);
    const uint8_t cs_0406_err[7] = { 0x04u, 0x0Fu, 4u, 0x02u, 1u, 0x06u, 0x04u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs_0406_err, sizeof(cs_0406_err)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_cts_tripped == 0u);

    /* Cooldown try_recover() recovery when Evt 0x05 is missed + bounded circuit breaker at MAX_TRIPS=3 */
    /* Trip #2 (consec=2): recover via try_recover() */
    wr_le16(evt2c + 4u, 0x0006u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_sco_cts_abort(&br) == 1u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.sco_cts_tripped == 1u && br.sco_cts_consec_aborts == 2u);
    assert(tb376fc_bt_hci_bridge_sco_cts_try_recover(&br) == 1u);
    assert(br.sco_cts_tripped == 0u);

    /* Trip #3 (consec=3 == MAX_TRIPS): MUST STAY LATCHED even after Evt 0x05 & try_recover! */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_sco_cts_abort(&br) == 1u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.sco_cts_tripped == 1u && br.sco_cts_consec_aborts == TB376FC_BT_SCO_CTS_MAX_TRIPS);
    const uint8_t disc6[7] = { 0x04u, 0x05u, 4u, 0x00u, 0x06u, 0x00u, 0x13u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc6, sizeof(disc6)) == sizeof(disc6));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_cts_tripped == 1u); /* Bounded: stays latched! */
    assert(tb376fc_bt_hci_bridge_sco_cts_try_recover(&br) == 0u);
    assert(br.sco_cts_tripped == 1u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0428_wbs, sizeof(cmd_0428_wbs)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && hout[3] == 0x11u);

    /* HCI_Reset clears the latched circuit breaker cleanly */
    const uint8_t hci_rst[4] = { 0x01u, 0x03u, 0x0Cu, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, hci_rst, sizeof(hci_rst)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.sco_cts_tripped == 0u && br.sco_cts_consec_aborts == 0u);

    /* ---- 11c. BT-HFP-03: 0x0C2F en=0 >65536 long-call wrap stability + plen_q clear + direct 0x043D ---- */
    const uint8_t cmd_0c2f_off[5] = { 0x01u, 0x2Fu, 0x0Cu, 1u, 0u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0c2f_off, sizeof(cmd_0c2f_off)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.sco_fc_enabled == 0u);

    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0428_wbs, sizeof(cmd_0428_wbs)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    wr_le16(evt2c + 4u, 0x0007u);
    wr_le16(evt2c + 15u, 60u);
    wr_le16(evt2c + 17u, 60u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    /* Stream 70,000 SCO TX packets (>65,536 u16 boundary = ~8.75 min continuous call) with 0 NOCP */
    br.sco_tx_pkts = 0ull;
    uint8_t tx_long[244];
    tx_long[0] = 0x03u; wr_le16(tx_long + 1u, 0x0007u); tx_long[3] = 240u;
    memset(tx_long + 4u, 0, 240u);
    for (uint32_t i = 0u; i < 70000u; ++i) {
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, tx_long, sizeof(tx_long)) == 0u);
        if ((i & 31u) == 31u) {
            drain_all_uart(&br, uout, sizeof(uout), &ulen);
            assert(ulen == 32u * 64u);
        }
    }
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.sco_tx_pkts == 70000ull);
    assert(br.sco_air_in_flight == 0u && br.sco_host_in_flight == 0u);
    assert(br.sco_host_plen_count == 0u && br.sco_last_host_plen == 0u);
    assert(br.uart_tx_q.drops == 0u);

    /* Even with 0x0C2F en=1 and 0 NOCP (bypassed after 6 RX), counters saturate at 0xFFFF and NEVER wrap;
     * SCO disconnect / 0x0C2F en=0 zeroes sco_host_plen_q completely! */
    const uint8_t cmd_0c2f_on[5] = { 0x01u, 0x2Fu, 0x0Cu, 1u, 1u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0c2f_on, sizeof(cmd_0c2f_on)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    uint8_t rx_bypass[64];
    rx_bypass[0] = 0x03u; wr_le16(rx_bypass + 1u, 0x0007u); rx_bypass[3] = 60u;
    memset(rx_bypass + 4u, 0, 60u);
    for (uint32_t i = 0u; i < 6u; ++i) {
        (void)tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx_bypass, sizeof(rx_bypass));
        drain_all_host(&br, hout, sizeof(hout), &hlen);
    }
    for (uint32_t i = 0u; i < 66000u; ++i) {
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, tx_long, sizeof(tx_long)) == 0u);
        if ((i & 31u) == 31u) {
            drain_all_uart(&br, uout, sizeof(uout), &ulen);
        }
    }
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.sco_air_in_flight == 0xFFFFu && br.sco_host_in_flight == 0xFFFFu); /* Saturated, ZERO wrap! */
    assert(br.sco_host_plen_count == TB376FC_BT_BRIDGE_SCO_PLEN_Q_CAP);

    /* SCO disconnect clears stale sco_host_plen_q bytes and counters completely */
    const uint8_t disc7[7] = { 0x04u, 0x05u, 4u, 0x00u, 0x07u, 0x00u, 0x13u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc7, sizeof(disc7)) == sizeof(disc7));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_air_in_flight == 0u && br.sco_host_in_flight == 0u);
    assert(br.sco_host_plen_count == 0u && br.sco_host_plen_head == 0u);
    for (uint32_t i = 0u; i < TB376FC_BT_BRIDGE_SCO_PLEN_Q_CAP; ++i) {
        assert(br.sco_host_plen_q[i] == 0u);
    }

    /* Direct 0x043D: Air=0x03/Host=0x04 16b -> sw_msbc=1; raw Air=0x03/Host=0x03 -> sw_msbc=0 */
    uint8_t cmd_043d[63];
    memset(cmd_043d, 0, sizeof(cmd_043d));
    cmd_043d[0] = 0x01u; wr_le16(cmd_043d + 1u, 0x043Du); cmd_043d[3] = 59u;
    wr_le16(cmd_043d + 4u, 0x0001u);
    wr_le32(cmd_043d + 6u, 8000u);
    wr_le32(cmd_043d + 10u, 8000u);
    cmd_043d[14] = 0x03u; cmd_043d[19] = 0x03u; /* Air = Transparent */
    cmd_043d[36] = 0x04u; cmd_043d[41] = 0x04u; /* Host = Linear PCM */
    wr_le16(cmd_043d + 46u, 16u); wr_le16(cmd_043d + 48u, 16u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_043d, sizeof(cmd_043d)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 63u && br.sco_pending_sw_msbc == 1u && uout[36] == 0x03u);

    cmd_043d[36] = 0x03u; cmd_043d[41] = 0x03u; /* Raw Transparent host -> passthrough */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_043d, sizeof(cmd_043d)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 63u && br.sco_pending_sw_msbc == 0u);
}

/* ============================================================================
 * Suite 12: 2.4 GHz Wi-Fi/BT Coex Guard (Passive <=15% Scan, 0xFE29 bit6,
 *           Mid-Scan 0xFE37 Reconfig, <=15% 0x2043 Init, and 0x0C1A Tracking)
 * ============================================================================ */
static void test_bt_bt_wifi_coex_throttle_and_scan_reconf(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    uint8_t uout[128], hout[128];
    size_t ulen = 0u, hlen = 0u;

    tb376fc_bt_diag_flags = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, NULL, NULL);

    /* Seed 0x2005 random addr so own=1 doesn't inject extra 0x2005 during assertions */
    const uint8_t cmd_2005[10] = { 0x01u, 0x05u, 0x20u, 6u, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0xC6u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_2005, sizeof(cmd_2005)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 10u);

    /* 12a. Cold-start 0xFE29 en=1(0x01) without prior 0xFE37: MUST inject passive 0x01E0/0x0010 (3.3%, 10ms),
     * NEVER legacy 50% active 0x0060/0x0030! */
    const uint8_t fe29_on_01[13] = { 0x01u, 0x29u, 0xFEu, 9u, 0x01u, 0x02u, 0x01u, 0x00u, 0x01u, 0x00u, 0x00u, 0x00u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_on_01, sizeof(fe29_on_01)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 22u); /* 12B 0x2041 + 10B 0x2042 */
    assert(rd_le16(uout + 1u) == 0x2041u && uout[7] == 0x00u); /* passive tp=0 */
    assert(rd_le16(uout + 8u) == 0x01E0u && rd_le16(uout + 10u) == 0x0010u);
    assert(rd_le16(uout + 13u) == 0x2042u && uout[16] == 0x01u);
    const uint8_t cc_41_42[14] = {
        0x04u, 0x0Eu, 4u, 1u, 0x41u, 0x20u, 0x00u,
        0x04u, 0x0Eu, 4u, 1u, 0x42u, 0x20u, 0x00u
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_41_42, sizeof(cc_41_42)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && rd_le16(hout + 4u) == 0xFE29u && hout[6] == 0x00u);

    /* Stop scan (0xFE29 en=0) -> preserves le_scan_last_valid! */
    const uint8_t fe29_off[13] = { 0x01u, 0x29u, 0xFEu, 9u, 0x00u, 0x02u, 0x01u, 0x00u, 0x03u, 0x00u, 0x00u, 0x00u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_off, sizeof(fe29_off)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 10u && rd_le16(uout + 1u) == 0x2042u && uout[4] == 0x00u);
    assert(br.le_scan_active == 0u && br.le_scan_last_valid == 1u);
    const uint8_t cc_42[7] = { 0x04u, 0x0Eu, 4u, 1u, 0x42u, 0x20u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_42, sizeof(cc_42)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    /* 12b. Apple 0xFE37 active 75% (tp=1, iv=0x0040, win=0x0030) in foreground ->
     * preserves Active (tp=1) for SCAN_RSP discovery while clamping duty cycle <= 5% (0x0140/0x0010)! */
    const uint8_t fe37_75[16] = {
        0x01u, 0x37u, 0xFEu, 12u,
        0x01u, 0x00u, 0x01u, 0x02u, 0x01u, /* core=Main(1) */
        0x01u, 0x40u, 0x00u, 0x30u, 0x00u, 0x00u, 0x00u
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe37_75, sizeof(fe37_75)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 12u && rd_le16(uout + 1u) == 0x2041u);
    assert(uout[7] == 0x01u && rd_le16(uout + 8u) == 0x0140u && rd_le16(uout + 10u) == 0x0010u);
    assert(br.le_scan_last_type == 1u && br.le_scan_last_iv == 0x0140u && br.le_scan_last_win == 0x0010u);
    const uint8_t cc_41[7] = { 0x04u, 0x0Eu, 4u, 1u, 0x41u, 0x20u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_41, sizeof(cc_41)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && rd_le16(hout + 4u) == 0xFE37u && hout[6] == 0x00u);

    /* Start scan with 0xFE29 en=1(0x01), then stop (en=0), then Boot A4 L1631: 0xFE29 raw=0x41 (bit6=yield)!
     * MUST tighten 0x0140 -> 0x01E0 passive (3.3%, 10ms) via swallowed 0x2041 + 0x2042(1), NEVER 50% active! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_on_01, sizeof(fe29_on_01)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 10u && rd_le16(uout + 1u) == 0x2042u && uout[4] == 0x01u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_42, sizeof(cc_42)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_off, sizeof(fe29_off)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_42, sizeof(cc_42)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    const uint8_t fe29_41[13] = { 0x01u, 0x29u, 0xFEu, 9u, 0x41u, 0x02u, 0x01u, 0x00u, 0x01u, 0x00u, 0x00u, 0x00u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_41, sizeof(fe29_41)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 22u);
    assert(rd_le16(uout + 1u) == 0x2041u && uout[7] == 0x00u);
    assert(rd_le16(uout + 8u) == 0x01E0u && rd_le16(uout + 10u) == 0x0010u); /* bit6 Wi-Fi yield: 300ms/10ms passive */
    assert(rd_le16(uout + 13u) == 0x2042u && uout[16] == 0x01u);
    assert(br.le_scan_last_raw_en == 0x41u && br.le_scan_last_iv == 0x01E0u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_41_42, sizeof(cc_41_42)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && rd_le16(hout + 4u) == 0xFE29u && hout[6] == 0x00u);

    /* Redundant identical 0xFE29 raw=0x41 while already active -> synth-ok, ZERO UART churn! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_41, sizeof(fe29_41)) == 7u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && rd_le16(hout + 4u) == 0xFE29u && hout[6] == 0x00u);

    /* Live 0xFE29 toggle 0x41 -> 0x01 -> 0x41 while active re-applies Active <=5% <-> Passive 3.3%! */
    const uint8_t cc_reconf_fe29[21] = {
        0x04u, 0x0Eu, 4u, 1u, 0x42u, 0x20u, 0x00u,
        0x04u, 0x0Eu, 4u, 1u, 0x41u, 0x20u, 0x00u,
        0x04u, 0x0Eu, 4u, 1u, 0x42u, 0x20u, 0x00u
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_on_01, sizeof(fe29_on_01)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 32u);
    assert(rd_le16(uout + 11u) == 0x2041u && uout[17] == 0x01u &&
           rd_le16(uout + 18u) == 0x0140u && rd_le16(uout + 20u) == 0x0010u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_reconf_fe29, sizeof(cc_reconf_fe29)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && rd_le16(hout + 4u) == 0xFE29u && hout[6] == 0x00u);

    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_41, sizeof(fe29_41)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 32u);
    assert(rd_le16(uout + 11u) == 0x2041u && uout[17] == 0x00u &&
           rd_le16(uout + 18u) == 0x01E0u && rd_le16(uout + 20u) == 0x0010u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_reconf_fe29, sizeof(cc_reconf_fe29)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && rd_le16(hout + 4u) == 0xFE29u && hout[6] == 0x00u);

    /* 12c. Mid-scan 0xFE37 while le_scan_active==1:
     *   - Same clamped params (0x0040/0x0030 -> 0x01E0/0x0010 under raw=0x41) -> synth-ok (0 UART bytes!)
     *   - Lower duty cycle (0x0609/0x0030 -> 0x0609/0x0010 passive 1.0%) -> atomic 0x2042(0)->0x2041->0x2042(1)! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe37_75, sizeof(fe37_75)) == 7u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && rd_le16(hout + 4u) == 0xFE37u);

    const uint8_t fe37_slow[16] = {
        0x01u, 0x37u, 0xFEu, 12u,
        0x01u, 0x00u, 0x01u, 0x02u, 0x01u,
        0x01u, 0x09u, 0x06u, 0x30u, 0x00u, 0x00u, 0x00u /* iv=0x0609, win=0x0030 */
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe37_slow, sizeof(fe37_slow)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 32u); /* 10B 0x2042(0) + 12B 0x2041 + 10B 0x2042(1) */
    assert(rd_le16(uout + 1u) == 0x2042u && uout[4] == 0x00u);
    assert(rd_le16(uout + 11u) == 0x2041u && uout[17] == 0x00u &&
           rd_le16(uout + 18u) == 0x0609u && rd_le16(uout + 20u) == 0x0010u);
    assert(rd_le16(uout + 23u) == 0x2042u && uout[26] == 0x01u);
    assert(br.le_scan_last_iv == 0x0609u && br.le_scan_last_win == 0x0010u && br.le_scan_active == 1u);
    const uint8_t cc_reconf[21] = {
        0x04u, 0x0Eu, 4u, 1u, 0x42u, 0x20u, 0x00u,
        0x04u, 0x0Eu, 4u, 1u, 0x41u, 0x20u, 0x00u,
        0x04u, 0x0Eu, 4u, 1u, 0x42u, 0x20u, 0x00u
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_reconf, sizeof(cc_reconf)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && rd_le16(hout + 4u) == 0xFE37u && hout[6] == 0x00u);

    /* 12d. 0x2043 coex split: foreground burst si=0030/0030 -> 0040/0020 (50% idle);
     *      continuous background si=00c0/0030 -> 0140/0010 (5.0%); si=01e0/0030 -> 01e0/0010 (3.3%) */
    uint8_t c2043[46];
    memset(c2043, 0, sizeof(c2043));
    c2043[0] = 0x01u; wr_le16(c2043 + 1u, 0x2043u); c2043[3] = 42u;
    c2043[4] = 0x01u; c2043[5] = 0x01u; c2043[13] = 0x03u;
    wr_le16(c2043 + 14u, 0x0030u); wr_le16(c2043 + 16u, 0x0030u);
    wr_le16(c2043 + 18u, 0x0008u); wr_le16(c2043 + 20u, 0x0018u); wr_le16(c2043 + 24u, 72u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 30u && rd_le16(uout + 14u) == 0x0040u && rd_le16(uout + 16u) == 0x0020u);

    wr_le16(c2043 + 14u, 0x00C0u); wr_le16(c2043 + 16u, 0x0030u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 30u && rd_le16(uout + 14u) == 0x0140u && rd_le16(uout + 16u) == 0x0010u);

    wr_le16(c2043 + 14u, 0x01E0u); wr_le16(c2043 + 16u, 0x0030u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 30u && rd_le16(uout + 14u) == 0x01E0u && rd_le16(uout + 16u) == 0x0010u);

    /* 12e. Classic 0x0C1A Write_Scan_Enable passive tracking + HCI_Reset clears scan telemetry */
    const uint8_t cmd_0c1a[5] = { 0x01u, 0x1Au, 0x0Cu, 1u, 0x02u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0c1a, sizeof(cmd_0c1a)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 5u && br.classic_scan_enable == 0x02u);

    const uint8_t cmd_rst[4] = { 0x01u, 0x03u, 0x0Cu, 0u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_rst, sizeof(cmd_rst)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.le_scan_active == 0u && br.le_scan_last_valid == 0u &&
           br.le_scan_last_iv == 0u && br.classic_scan_enable == 0u);

    /* 12f. 0-rebuild dflags A/B gates: 0x8000 (0x2043+0x200E), 0x10000 (0x0C1A), 0x20000 (0x0C03) */
    const uint8_t cmd_2001[12] = { 0x01u, 0x01u, 0x20u, 8u, 0xFFu, 0x03u, 0u, 0u, 0u, 0u, 0u, 0u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_2001, sizeof(cmd_2001)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);

    tb376fc_bt_diag_flags = 0x8000u; /* suppress 0x2043 only */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 7u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u && br.suppressed_2043_active == 1u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && hout[1] == 0x0Fu && hout[3] == 0x00u && rd_le16(hout + 5u) == 0x2043u);
    /* 0x200E cancel on suppressed 0x2043 -> synthetic CC(0x200E,0) + EnhConnComplete(st=0x02), 0 UART TX! */
    const uint8_t cmd_200e[4] = { 0x01u, 0x0Eu, 0x20u, 0u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_200e, sizeof(cmd_200e)) == 41u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u && br.suppressed_2043_active == 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 41u && rd_le16(hout + 4u) == 0x200Eu && hout[6] == 0x00u &&
           hout[7] == 0x04u && hout[8] == 0x3Eu && hout[10] == 0x0Au && hout[11] == 0x02u);

    tb376fc_bt_diag_flags = 0x10000u; /* suppress 0x0C1A only */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0c1a, sizeof(cmd_0c1a)) == 7u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u && br.classic_scan_enable == 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && rd_le16(hout + 4u) == 0x0C1Au && hout[6] == 0x00u);

    tb376fc_bt_diag_flags = 0x20000u; /* suppress post-Wi-Fi 0x0C03 only */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_rst, sizeof(cmd_rst)) == 7u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 7u && rd_le16(hout + 4u) == 0x0C03u && hout[6] == 0x00u);
    tb376fc_bt_diag_flags = 0u;
}

/* ============================================================================
 * Suite 13: Batch4 Unplugged Boot-Stall Timing Policy
 * ============================================================================ */
static void test_bt_batch4_boot_wait_policy(void) {
    /* 13a. Production unplugged boot (usb-dbg=0, audio=1 -> skip Phase A):
     * 0ms USB wait + 250ms settle + 50+50+50 = 400ms total (saves 29.6s vs 30s!) */
    Tb376fcBatch4BootWaits w = tb376fc_batch4_compute_boot_waits(0u, 0u, 0u, 0u, 0u);
    assert(w.usb_wait_max_ms == 0u);
    assert(w.usb_poll_step_ms == 100u);
    assert(w.post_usb_settle_ms == 250u);
    assert(w.post_aes_ms == 50u);
    assert(w.pre_audio2_ms == 50u);
    assert(w.pre_gpu_ms == 50u);

    /* 13b. Debug boot (usb-dbg=1, probe=0): capped at 3000ms (saves 22s+4.6s on unplug!) */
    w = tb376fc_batch4_compute_boot_waits(1u, 0u, 0u, 0u, 0u);
    assert(w.usb_wait_max_ms == 3000u);
    assert(w.post_usb_settle_ms == 250u);
    assert(w.post_aes_ms == 50u);

    /* 13c. Strict RO probe precedence: usb-dbg-probe=1 disables active USB wait (0ms) */
    w = tb376fc_batch4_compute_boot_waits(1u, 1u, 0u, 0u, 0u);
    assert(w.usb_wait_max_ms == 0u);

    /* 13d. Legacy AW882xx Phase A active (audio=0) gets 200ms post-AES margin */
    w = tb376fc_batch4_compute_boot_waits(1u, 0u, 0u, 0u, 1u);
    assert(w.usb_wait_max_ms == 3000u && w.post_aes_ms == 200u);

    /* 13e. Optional boot-arg override honored & clamped to <= 25000ms */
    w = tb376fc_batch4_compute_boot_waits(0u, 0u, 1u, 1200u, 0u);
    assert(w.usb_wait_max_ms == 1200u);
    w = tb376fc_batch4_compute_boot_waits(1u, 0u, 1u, 0u, 0u);
    assert(w.usb_wait_max_ms == 0u);
    w = tb376fc_batch4_compute_boot_waits(1u, 0u, 1u, 99999u, 0u);
    assert(w.usb_wait_max_ms == 25000u);

    /* 13f. Standby Guards: S2Idle passive BLE adv RX must NOT
     * bump skLastStreamMs (0), while awake or ACL/SCO delta/active SCO still do (1);
     * bt-settings=0 standalone engine path backs off 50 ms -> 2000 ms during S2Idle (-19.5 Hz). */
    assert(tb376fc_bt_should_bump_stream_on_rx(0u, 0u, 0u) == 1u); /* awake RX */
    assert(tb376fc_bt_should_bump_stream_on_rx(1u, 0u, 0u) == 0u); /* S2Idle passive BLE adv -> NO 1 kHz spin */
    assert(tb376fc_bt_should_bump_stream_on_rx(1u, 1u, 0u) == 1u); /* S2Idle ACL/HID/Pen data */
    assert(tb376fc_bt_should_bump_stream_on_rx(1u, 0u, 1u) == 1u); /* S2Idle active SCO voice */

    assert(tb376fc_bt_eng_idle_sleep_ms(0u, 0u, 0u, 50u) == 50u);
    assert(tb376fc_bt_eng_idle_sleep_ms(0u, 0u, 0u, 0u) == 50u);
    assert(tb376fc_bt_eng_idle_sleep_ms(1u, 0u, 0u, 50u) == 2000u); /* S2Idle 0.5 Hz backoff */
    assert(tb376fc_bt_eng_idle_sleep_ms(1u, 1u, 0u, 50u) == 1u);    /* raw passthrough active */
    assert(tb376fc_bt_eng_idle_sleep_ms(1u, 0u, 1u, 50u) == 1u);    /* standalone engine busy */
}

/* ============================================================================
 * Suite 14: BT S2Idle 1 kHz Storm Quiesce
 *   - S2Idle control-VSC hold: 4000 us x 8 ms (<= 2 polls) + early clear on 0x0E/0x0F
 *   - S2Idle le_pending with active_conn_count == 0 -> 150 ms (active link keeps 40 ms)
 *   - Awake, active ACL/HID/Pen data, and active SCO poll timing 100% unchanged
 * ============================================================================ */
static void test_bt_s2idle_1khz_storm_quiesce(void) {
    /* 14a. S2Idle control-VSC burst uses 4000 us cadence x 8 ms hold (<= 2 polls vs 20 at 1 kHz) */
    assert(TB376FC_BT_IDLE_WAIT_SLEEP_CTRL_US == 4000u);
    assert(TB376FC_BT_STREAM_HOLD_SLEEP_CTRL_MS == 8u);
    assert(TB376FC_BT_IDLE_WAIT_SLEEP_BUSY_US == 40000u);
    assert(TB376FC_BT_IDLE_WAIT_SLEEP_BUSY_IDLE_US == 150000u);
    assert(tb376fc_bt_stream_hold_ms(1u, 0u) == 8u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 1u, 0u, 1u, 0u, 0u, 0u, 0u, 0u) == 4000u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 1u, 0u, 1u, 0u, 0u, 0u, 1u, 0u) == 4000u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 1u, 0u, 1u, 0u, 0u, 0u, 0u, 1u) == 4000u);

    /* 14b. S2Idle le_pending stretches 40 ms -> 150 ms when active_conn_count == 0,
     *      while active HID/ACL/Pen link (active_conn_count > 0) preserves responsive 40 ms! */
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 1u, 0u, 0u, 0u, 1u, 0u) == 150000u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 1u, 0u, 0u, 0u, 1u, 1u) == 40000u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 1u, 0u, 0u, 0u, 1u, 2u) == 40000u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 1u, 0u, 0u, 0u, 0u, 1u) == 200000u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 1u, 0u, 0u, 0u, 0u, 0u) == 2000000u);
    assert(tb376fc_bt_worker_idle_wait_us(1u, 0u, 1u, 0u, 0u, 0u, 1u) == 150000u);

    /* 14c. Awake & active HID/ACL/SCO/Pen poll timing 100% unchanged! */
    assert(tb376fc_bt_stream_hold_ms(0u, 0u) == 500u);
    assert(tb376fc_bt_stream_hold_ms(0u, 1u) == 500u);
    assert(tb376fc_bt_stream_hold_ms(1u, 1u) == 500u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(0u, 1u, 0u, 1u, 0u, 0u, 0u, 0u, 0u) == 1000u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(0u, 1u, 1u, 1u, 0u, 0u, 0u, 0u, 1u) == 1000u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(0u, 0u, 0u, 1u, 0u, 0u, 0u, 0u, 0u) == 4000u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(0u, 0u, 0u, 1u, 0u, 0u, 0u, 1u, 0u) == 4000u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u) == 20000u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 1u, 1u, 1u, 0u, 0u, 0u, 0u, 1u) == 1000u); /* screen-off A2DP/HID/Pen */
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 1u, 1u, 0u, 0u, 0u, 1u) == 1000u); /* screen-off SCO voice */
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 1u, 0u, 1u, 1u, 0u, 0u, 0u, 1u) == 1000u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 1u, 0u, 4u, 0u, 0u, 0u) == 1000u); /* queued UART TX */
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 1u, 0u, 0u, 7u, 0u, 0u) == 1000u); /* queued Host RX */

    /* 14d. End-to-end HCI bridge CMD TX + 0x0E (CC) / 0x0F (CS) RX early-clear verification */
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    tb376fc_bt_diag_flags = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    assert(br.uart_tx_cmd_pkts == 0ull && br.uart_rx_cmd_evt_pkts == 0ull);

    uint8_t uout[128], hout[128];
    size_t ulen = 0u, hlen = 0u;
    uint64_t last_tx_cmd = 0ull, last_rx_evt = 0ull;
    uint32_t pending = 0u;

    /* 1) Seed 0x2005 random addr + 0xFE37 scan params so single-command 0xFE29 -> 0x2042 emits 1 CMD */
    const uint8_t cmd_2005[10] = { 0x01u, 0x05u, 0x20u, 6u, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0xC6u };
    const uint8_t cc_2005[7]   = { 0x04u, 0x0Eu, 4u, 1u, 0x05u, 0x20u, 0x00u };
    const uint8_t fe37_init[16] = {
        0x01u, 0x37u, 0xFEu, 12u,
        0x01u, 0x00u, 0x01u, 0x02u, 0x01u,
        0x01u, 0x40u, 0x01u, 0x10u, 0x00u, 0x00u, 0x00u
    };
    const uint8_t cc_41[7] = { 0x04u, 0x0Eu, 4u, 1u, 0x41u, 0x20u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_2005, sizeof(cmd_2005)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 10u && br.uart_tx_cmd_pkts == 1ull);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_2005, sizeof(cc_2005)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.uart_rx_cmd_evt_pkts == 1ull);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe37_init, sizeof(fe37_init)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 12u && br.uart_tx_cmd_pkts == 2ull);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_41, sizeof(cc_41)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.uart_rx_cmd_evt_pkts == 2ull);
    last_tx_cmd = br.uart_tx_cmd_pkts;
    last_rx_evt = br.uart_rx_cmd_evt_pkts;

    /* Single control command (0xFE29 -> 0x2042) during S2Idle:
     * TX bumps uart_tx_cmd_pkts; before 0x0E arrives hold stays active at 4000 us;
     * passive BLE adv report & NOP CC do NOT clear hold; 0x0E Command Complete clears hold early -> 2000 ms! */
    const uint8_t fe29_on[13] = { 0x01u, 0x29u, 0xFEu, 9u, 0x01u, 0u, 0x01u, 0u, 0x01u, 0u, 0u, 0u, 0u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_on, sizeof(fe29_on)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 10u && (br.uart_tx_cmd_pkts - last_tx_cmd) == 1ull && br.uart_rx_cmd_evt_pkts == last_rx_evt);

    uint32_t clear = tb376fc_bt_sleep_ctrl_hold_step(
        1u, 0u, 0u, br.uart_tx_cmd_pkts - last_tx_cmd, br.uart_rx_cmd_evt_pkts - last_rx_evt, 0u, &pending);
    last_tx_cmd = br.uart_tx_cmd_pkts;
    last_rx_evt = br.uart_rx_cmd_evt_pkts;
    assert(clear == 0u && pending == 1u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 1u, 0u, 1u, 0u, 0u, 0u, 0u, 0u) == 4000u);

    /* Passive BLE Adv Report (0x3E sub=0x0D) and NOP CC (op=0x0000) MUST NOT clear pending command */
    const uint8_t ble_adv[16] = { 0x04u, 0x3Eu, 13u, 0x0Du, 0x01u, 0x13u, 0x00u, 0x01u, 1u, 2u, 3u, 4u, 5u, 6u, 0x01u, 0x00u };
    const uint8_t cc_nop[7]   = { 0x04u, 0x0Eu, 4u, 1u, 0x00u, 0x00u, 0x00u };
    (void)tb376fc_bt_hci_bridge_feed_uart_rx(&br, ble_adv, sizeof(ble_adv));
    (void)tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_nop, sizeof(cc_nop));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.uart_rx_cmd_evt_pkts == last_rx_evt);
    clear = tb376fc_bt_sleep_ctrl_hold_step(
        1u, 0u, 0u, br.uart_tx_cmd_pkts - last_tx_cmd, br.uart_rx_cmd_evt_pkts - last_rx_evt, 0u, &pending);
    assert(clear == 0u && pending == 1u);

    /* Real HCI Event 0x0E (CC for 0x2042) arrives -> clears control hold early! */
    const uint8_t cc_2042[7] = { 0x04u, 0x0Eu, 4u, 1u, 0x42u, 0x20u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_2042, sizeof(cc_2042)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert((br.uart_rx_cmd_evt_pkts - last_rx_evt) == 1ull);
    clear = tb376fc_bt_sleep_ctrl_hold_step(
        1u, 0u, 0u, br.uart_tx_cmd_pkts - last_tx_cmd, br.uart_rx_cmd_evt_pkts - last_rx_evt, 0u, &pending);
    last_tx_cmd = br.uart_tx_cmd_pkts;
    last_rx_evt = br.uart_rx_cmd_evt_pkts;
    assert(clear == 1u && pending == 0u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 1u, 0u, 0u, 0u, 0u, 0u) == 2000000u);

    /* 2) 0x2043 (LE Extended Create Connection) + 0x0F Command Status early clear */
    uint8_t c2043[46];
    memset(c2043, 0, sizeof(c2043));
    c2043[0] = 0x01u; wr_le16(c2043 + 1u, 0x2043u); c2043[3] = 42u;
    c2043[4] = 0x01u; c2043[5] = 0x01u; c2043[13] = 0x01u;
    wr_le16(c2043 + 14u, 0x0140u); wr_le16(c2043 + 16u, 0x0010u);
    wr_le16(c2043 + 18u, 0x0008u); wr_le16(c2043 + 20u, 0x0018u); wr_le16(c2043 + 24u, 72u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen > 0u && (br.uart_tx_cmd_pkts - last_tx_cmd) == 1ull);
    assert(tb376fc_bt_hci_bridge_is_le_pending(&br) == 1u);
    assert(tb376fc_bt_hci_bridge_active_conn_count(&br) == 0u);
    clear = tb376fc_bt_sleep_ctrl_hold_step(
        1u, 0u, 0u, br.uart_tx_cmd_pkts - last_tx_cmd, br.uart_rx_cmd_evt_pkts - last_rx_evt, 0u, &pending);
    last_tx_cmd = br.uart_tx_cmd_pkts;
    last_rx_evt = br.uart_rx_cmd_evt_pkts;
    assert(clear == 0u && pending == 1u);

    /* HCI Event 0x0F (Command Status for 0x2043) clears control hold early! */
    const uint8_t cs_2043[7] = { 0x04u, 0x0Fu, 4u, 0x00u, 1u, 0x43u, 0x20u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs_2043, sizeof(cs_2043)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert((br.uart_rx_cmd_evt_pkts - last_rx_evt) == 1ull);
    clear = tb376fc_bt_sleep_ctrl_hold_step(
        1u, 0u, 0u, br.uart_tx_cmd_pkts - last_tx_cmd, br.uart_rx_cmd_evt_pkts - last_rx_evt, 0u, &pending);
    last_tx_cmd = br.uart_tx_cmd_pkts;
    last_rx_evt = br.uart_rx_cmd_evt_pkts;
    assert(clear == 1u && pending == 0u);

    /* 3) Multi-command burst (3 UART cmds from 1 mid-scan 0xFE37: 0x2042(0)+0x2041+0x2042(1), 2 swallowed):
     *    Hold MUST NOT clear until ALL 3 0x0E replies arrive! */
    const uint8_t fe37_reconf[16] = {
        0x01u, 0x37u, 0xFEu, 12u,
        0x01u, 0x00u, 0x01u, 0x02u, 0x01u,
        0x01u, 0x09u, 0x06u, 0x10u, 0x00u, 0x00u, 0x00u
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe37_reconf, sizeof(fe37_reconf)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 32u && (br.uart_tx_cmd_pkts - last_tx_cmd) == 3ull);
    clear = tb376fc_bt_sleep_ctrl_hold_step(
        1u, 0u, 0u, br.uart_tx_cmd_pkts - last_tx_cmd, br.uart_rx_cmd_evt_pkts - last_rx_evt, 0u, &pending);
    last_tx_cmd = br.uart_tx_cmd_pkts;
    last_rx_evt = br.uart_rx_cmd_evt_pkts;
    assert(clear == 0u && pending == 3u);

    /* 1st swallowed CC (0x2042): pending 3 -> 2, must NOT clear */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_2042, sizeof(cc_2042)) == 0u);
    clear = tb376fc_bt_sleep_ctrl_hold_step(
        1u, 0u, 0u, 0ull, br.uart_rx_cmd_evt_pkts - last_rx_evt, 0u, &pending);
    last_rx_evt = br.uart_rx_cmd_evt_pkts;
    assert(clear == 0u && pending == 2u);
    /* 2nd forwarded CC (0x2041->0xFE37): pending 2 -> 1, must NOT clear */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_41, sizeof(cc_41)) == 7u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    clear = tb376fc_bt_sleep_ctrl_hold_step(
        1u, 0u, 0u, 0ull, br.uart_rx_cmd_evt_pkts - last_rx_evt, 0u, &pending);
    last_rx_evt = br.uart_rx_cmd_evt_pkts;
    assert(clear == 0u && pending == 1u);
    /* 3rd swallowed CC (0x2042): pending 1 -> 0 -> clears early! */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_2042, sizeof(cc_2042)) == 0u);
    clear = tb376fc_bt_sleep_ctrl_hold_step(
        1u, 0u, 0u, 0ull, br.uart_rx_cmd_evt_pkts - last_rx_evt, 0u, &pending);
    last_rx_evt = br.uart_rx_cmd_evt_pkts;
    assert(clear == 1u && pending == 0u);

    /* 4) Guards: NEVER clear early when awake, active data traffic, active SCO, or TX still queued;
     *    and 0x0C35 (Host_Number_Of_Completed_Packets) is consumed with 0 UART TX / 0 cmd count bump. */
    const uint8_t cmd_0c35[9] = { 0x01u, 0x35u, 0x0Cu, 5u, 1u, 0x02u, 0x00u, 0x01u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0c35, sizeof(cmd_0c35)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 0u && br.uart_tx_cmd_pkts == last_tx_cmd);

    uint32_t guard_p = 1u;
    assert(tb376fc_bt_sleep_ctrl_hold_step(0u, 0u, 0u, 0ull, 1ull, 0u, &guard_p) == 0u && guard_p == 0u); /* awake */
    guard_p = 1u;
    assert(tb376fc_bt_sleep_ctrl_hold_step(1u, 1u, 0u, 0ull, 1ull, 0u, &guard_p) == 0u && guard_p == 0u); /* active ACL/HID/Pen */
    guard_p = 1u;
    assert(tb376fc_bt_sleep_ctrl_hold_step(1u, 0u, 1u, 0ull, 1ull, 0u, &guard_p) == 0u && guard_p == 0u); /* active SCO */
    guard_p = 1u;
    assert(tb376fc_bt_sleep_ctrl_hold_step(1u, 0u, 0u, 0ull, 1ull, 1u, &guard_p) == 0u && guard_p == 0u); /* TX busy/queued */
}

/* SCO regression: handle length shrink & sco_reseg_len >= target_len underflow/loop guard */
static void test_sco_reseg_shrink_underflow_and_equal_guard(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u };
    uint8_t uout[1024], hout[1024];
    size_t ulen = 0u, hlen = 0u;

    /* 1) Raw reseg path (bflags=0x1000): shrink air_len from 60 -> 24 via second 0x2C on same handle */
    tb376fc_bt_diag_flags = 0x1000u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    uint8_t evt2c[20];
    memset(evt2c, 0, sizeof(evt2c));
    evt2c[0] = 0x04u; evt2c[1] = 0x2Cu; evt2c[2] = 17u; evt2c[3] = 0x00u;
    wr_le16(evt2c + 4u, 0x0010u);
    evt2c[12] = 0x02u; evt2c[13] = 12u;
    wr_le16(evt2c + 15u, 60u); wr_le16(evt2c + 17u, 60u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    /* Feed 100 B SCO packet (1x60 emitted, 40 B buffered in sco_reseg_buf) */
    uint8_t sco100[104];
    sco100[0] = 0x03u; wr_le16(sco100 + 1u, 0x0010u); sco100[3] = 100u;
    memset(sco100 + 4u, 0x5Au, 100u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, sco100, sizeof(sco100)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.sco_reseg_hdl == 0x0010u && br.sco_reseg_len == 40u);

    /* Update same handle 0x0010 to smaller air_len=24 -> MUST reset sco_reseg_len=0 */
    wr_le16(evt2c + 15u, 24u); wr_le16(evt2c + 17u, 24u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_reseg_len == 0u);

    /* Defensive loop guard: force sco_reseg_len > air_len (40 > 24) and == air_len (24 == 24) */
    br.sco_reseg_hdl = 0x0010u;
    br.sco_reseg_len = 40u;
    uint8_t sco48[52];
    sco48[0] = 0x03u; wr_le16(sco48 + 1u, 0x0010u); sco48[3] = 48u;
    memset(sco48 + 4u, 0xA5u, 48u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, sco48, sizeof(sco48)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 2u * (4u + 24u) && br.sco_reseg_len == 0u);

    br.sco_reseg_hdl = 0x0010u;
    br.sco_reseg_len = 24u; /* Exact equality: previously infinite-looped with space==0 */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, sco48, sizeof(sco48)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 2u * (4u + 24u) && br.sco_reseg_len == 0u);

    /* 2) CVSD PCM reseg path: force sco_reseg_len > frame_len and == frame_len */
    tb376fc_bt_diag_flags = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    br.sco_active_count = 1u;
    br.sco_active_hdls[0] = 0x0011u;
    br.sco_tx_air_len[0] = 30u;
    br.sco_rx_air_len[0] = 30u;
    br.sco_tx_host_len[0] = 60u;
    br.sco_rx_host_len[0] = 60u;
    br.sco_cvsd_pcm[0] = 1u;
    br.sco_reseg_hdl = 0x0011u;
    br.sco_reseg_len = 96u; /* > frame_len=60 */
    uint8_t cvsd120[124];
    cvsd120[0] = 0x03u; wr_le16(cvsd120 + 1u, 0x0011u); cvsd120[3] = 120u;
    memset(cvsd120 + 4u, 0x11u, 120u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cvsd120, sizeof(cvsd120)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 2u * (4u + 60u) && br.sco_reseg_len == 0u);

    br.sco_reseg_hdl = 0x0011u;
    br.sco_reseg_len = 60u; /* == frame_len */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cvsd120, sizeof(cvsd120)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 2u * (4u + 60u) && br.sco_reseg_len == 0u);

    /* 3) mSBC EV3 (<60 B) reseg path: force sco_reseg_len >= air_len=30 */
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    br.sco_active_count = 1u;
    br.sco_active_hdls[0] = 0x0012u;
    br.sco_tx_air_len[0] = 30u;
    br.sco_rx_air_len[0] = 30u;
    br.sco_tx_host_len[0] = 30u;
    br.sco_rx_host_len[0] = 30u;
    br.sco_sw_msbc[0] = 1u;
    br.sco_reseg_hdl = 0x0012u;
    br.sco_reseg_len = 48u; /* > air_len=30 */
    uint8_t pcm240[244];
    pcm240[0] = 0x03u; wr_le16(pcm240 + 1u, 0x0012u); pcm240[3] = 240u;
    memset(pcm240 + 4u, 0x00u, 240u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pcm240, sizeof(pcm240)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 2u * (4u + 30u) && br.sco_reseg_len == 0u);
    tb376fc_bt_diag_flags = 0u;
}

static void test_sco_cvsd_pipelined_nocp_sync_changed_and_acl_orphan_cleanup(void) {
    Tb376fcBtHciBridge br;
    const uint8_t local_bd[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    const uint8_t peer_a[6]   = { 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01 };
    const uint8_t peer_b[6]   = { 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x02 };
    uint8_t uout[4096], hout[4096];
    size_t ulen = 0u, hlen = 0u;

    /* 1) CVSD pipelined aligned (120B) -> unaligned (96B + 24B) NOCP credit preservation */
    tb376fc_bt_diag_flags = 0u;
    tb376fc_bt_hci_bridge_init(&br, local_bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    /* Enable 0x0C2F SCO flow control + 0x1005 4x240B SCO buffers + 0x0428 vs=0x0060 (CVSD) */
    const uint8_t cmd_0c2f[5] = { 0x01, 0x2F, 0x0C, 0x01, 0x01 };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0c2f, sizeof(cmd_0c2f)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.sco_fc_enabled == 1u);

    const uint8_t evt_1005[14] = { 0x04, 0x0E, 0x0B, 0x01, 0x05, 0x10, 0x00,
                                   0x00, 0x04, 0xF0, 0x08, 0x00, 0x04, 0x00 };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt_1005, sizeof(evt_1005)) > 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    uint8_t cmd_0428[21];
    memset(cmd_0428, 0, sizeof(cmd_0428));
    cmd_0428[0] = 0x01; wr_le16(cmd_0428 + 1u, 0x0428u); cmd_0428[3] = 17u;
    wr_le16(cmd_0428 + 4u, 0x000Bu);
    wr_le16(cmd_0428 + 16u, 0x0060u); /* CVSD 16-bit linear PCM */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0428, sizeof(cmd_0428)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);

    uint8_t evt_2c_a[20];
    memset(evt_2c_a, 0, sizeof(evt_2c_a));
    evt_2c_a[0] = 0x04; evt_2c_a[1] = 0x2C; evt_2c_a[2] = 17u; evt_2c_a[3] = 0x00;
    wr_le16(evt_2c_a + 4u, 0x0101u);
    memcpy(evt_2c_a + 6u, peer_a, 6u);
    evt_2c_a[12] = 0x02u; /* eSCO */
    wr_le16(evt_2c_a + 15u, 60u); /* rx_air = 60 -> 120B host PCM */
    wr_le16(evt_2c_a + 17u, 60u); /* tx_air = 60 -> 120B host PCM */
    evt_2c_a[19] = 0x02u; /* CVSD */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt_2c_a, sizeof(evt_2c_a)) > 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_active_count == 1u && br.sco_cvsd_pcm[0] == 1u && br.sco_tx_host_len[0] == 120u);

    uint8_t pkt120[124], pkt96[100], pkt24[28];
    pkt120[0] = 0x03; wr_le16(pkt120 + 1u, 0x0101u); pkt120[3] = 120u; memset(pkt120 + 4u, 0x11, 120u);
    pkt96[0]  = 0x03; wr_le16(pkt96  + 1u, 0x0101u); pkt96[3]  = 96u;  memset(pkt96  + 4u, 0x22, 96u);
    pkt24[0]  = 0x03; wr_le16(pkt24  + 1u, 0x0101u); pkt24[3]  = 24u;  memset(pkt24  + 4u, 0x33, 24u);

    for (uint32_t round = 0u; round < 16u; ++round) {
        /* Pipeline aligned 120B + unaligned 96B + 24B before NOCP returns */
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pkt120, sizeof(pkt120)) == 0u);
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pkt96, sizeof(pkt96)) == 0u);
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pkt24, sizeof(pkt24)) == 0u);
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
        assert(ulen == 2u * 124u);
        assert(br.sco_air_in_flight == 2u);
        assert(br.sco_host_in_flight == 3u);
        assert(br.sco_host_plen_count == 3u);

        const uint8_t nocp2[8] = { 0x04, 0x13, 0x05, 0x01, 0x01, 0x01, 0x02, 0x00 };
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp2, sizeof(nocp2)) == 8u);
        drain_all_host(&br, hout, sizeof(hout), &hlen);
        assert(hlen == 8u && hout[1] == 0x13u && rd_le16(hout + 4u) == 0x0101u && rd_le16(hout + 6u) == 3u);
        assert(br.sco_air_in_flight == 0u);
        assert(br.sco_host_in_flight == 0u);
        assert(br.sco_host_plen_count == 0u);
        assert(br.sco_reseg_host_bytes == 0u);
    }

    /* Interleaved partial-buffer case: 120B + 96B -> NOCP(1) -> 24B -> NOCP(1) */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pkt120, sizeof(pkt120)) == 0u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pkt96, sizeof(pkt96)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 124u && br.sco_air_in_flight == 1u && br.sco_host_in_flight == 2u);
    const uint8_t nocp1[8] = { 0x04, 0x13, 0x05, 0x01, 0x01, 0x01, 0x01, 0x00 };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp1, sizeof(nocp1)) == 8u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 8u && rd_le16(hout + 6u) == 1u && br.sco_host_in_flight == 1u && br.sco_reseg_host_bytes == 0u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pkt24, sizeof(pkt24)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 124u && br.sco_air_in_flight == 1u && br.sco_host_in_flight == 2u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp1, sizeof(nocp1)) == 8u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == 8u && rd_le16(hout + 6u) == 2u && br.sco_host_in_flight == 0u && br.sco_reseg_host_bytes == 0u);

    /* Multi-handle NOCP rewrite (>16 handles) must not truncate handles 16..19 */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pkt120, sizeof(pkt120)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    uint8_t nocp20[4u + 20u * 4u];
    nocp20[0] = 0x04; nocp20[1] = 0x13; nocp20[2] = (uint8_t)(1u + 20u * 4u); nocp20[3] = 20u;
    for (uint8_t k = 0u; k < 20u; ++k) {
        const uint16_t h = (k == 19u) ? 0x0101u : (uint16_t)(0x0020u + k);
        wr_le16(nocp20 + 4u + (uint32_t)k * 2u, h);
        wr_le16(nocp20 + 4u + 40u + (uint32_t)k * 2u, 1u);
    }
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp20, sizeof(nocp20)) == sizeof(nocp20));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == sizeof(nocp20) && hout[3] == 20u && rd_le16(hout + 4u + 38u) == 0x0101u);
    assert(br.sco_host_in_flight == 0u && br.sco_air_in_flight == 0u);

    /* 2) HCI_Synchronous_Connection_Changed (0x2D) for CVSD (60B -> 30B EV3) & error status ignore */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pkt96, sizeof(pkt96)) == 0u); /* leaves 96B in reseg */
    assert(br.sco_reseg_len == 96u);
    const uint8_t evt_2d_err[12] = { 0x04, 0x2D, 0x09, 0x1A, 0x01, 0x01, 0x06, 0x02, 30u, 0u, 30u, 0u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt_2d_err, sizeof(evt_2d_err)) == sizeof(evt_2d_err));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_tx_air_len[0] == 60u && br.sco_tx_host_len[0] == 120u && br.sco_reseg_len == 96u);

    const uint8_t evt_2d_ev3[12] = { 0x04, 0x2D, 0x09, 0x00, 0x01, 0x01, 0x06, 0x02, 30u, 0u, 30u, 0u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt_2d_ev3, sizeof(evt_2d_ev3)) == sizeof(evt_2d_ev3));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_tx_air_len[0] == 30u && br.sco_rx_air_len[0] == 30u);
    assert(br.sco_tx_host_len[0] == 60u && br.sco_rx_host_len[0] == 60u && br.sco_reseg_len == 0u);
    /* Reset fc state cleanly to verify 120B host PCM splits into 2 x 60B EV3 CVSD frames */
    br.sco_fc_enabled = 0u;
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pkt120, sizeof(pkt120)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 2u * (4u + 60u) && uout[3] == 60u && uout[64u + 3u] == 60u);

    /* 3) HCI_Synchronous_Connection_Changed (0x2D) for mSBC WBS (60B 2-EV3 <-> 30B EV3) */
    tb376fc_bt_hci_bridge_init(&br, local_bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    uint8_t cmd_0428_wbs[21];
    memset(cmd_0428_wbs, 0, sizeof(cmd_0428_wbs));
    cmd_0428_wbs[0] = 0x01; wr_le16(cmd_0428_wbs + 1u, 0x0428u); cmd_0428_wbs[3] = 17u;
    wr_le16(cmd_0428_wbs + 4u, 0x000Bu);
    wr_le16(cmd_0428_wbs + 16u, 0x0063u); /* WBS transparent -> SW mSBC */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0428_wbs, sizeof(cmd_0428_wbs)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    evt_2c_a[19] = 0x03u; /* Transparent mSBC */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt_2c_a, sizeof(evt_2c_a)) > 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_sw_msbc[0] == 1u && br.sco_msbc.rx_slot_bytes == 60u);

    uint8_t pcm240[244];
    pcm240[0] = 0x03; wr_le16(pcm240 + 1u, 0x0101u); pcm240[3] = 240u;
    memset(pcm240 + 4u, 0x00, 240u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pcm240, sizeof(pcm240)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 4u + 60u && br.sco_msbc.enc_frames == 1u);

    /* Renegotiate 60B -> 30B EV3 via 0x2D: rx_slot_bytes updates, enc_frames preserved! */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt_2d_ev3, sizeof(evt_2d_ev3)) == sizeof(evt_2d_ev3));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_tx_air_len[0] == 30u && br.sco_rx_air_len[0] == 30u && br.sco_msbc.rx_slot_bytes == 30u);
    assert(br.sco_msbc.enc_frames == 1u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pcm240, sizeof(pcm240)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 2u * (4u + 30u) && uout[3] == 30u && uout[34u + 3u] == 30u && br.sco_msbc.enc_frames == 2u);

    /* Renegotiate 30B -> 60B 2-EV3 via 0x2D */
    const uint8_t evt_2d_2ev3[12] = { 0x04, 0x2D, 0x09, 0x00, 0x01, 0x01, 0x0C, 0x02, 60u, 0u, 60u, 0u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt_2d_2ev3, sizeof(evt_2d_2ev3)) == sizeof(evt_2d_2ev3));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_tx_air_len[0] == 60u && br.sco_msbc.rx_slot_bytes == 60u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pcm240, sizeof(pcm240)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 4u + 60u && uout[3] == 60u);

    /* 4) Orphaned SCO cleanup on abrupt Classic ACL disconnect (BD_ADDR match + 0-ACL guard) */
    tb376fc_bt_hci_bridge_init(&br, local_bd, TB376FC_BT_VSC_MODE_SMART, on_log, NULL);
    uint8_t acl_a[14] = { 0x04, 0x03, 11u, 0x00, 0x0B, 0x00, 0,0,0,0,0,0, 0x01, 0x00 };
    uint8_t acl_b[14] = { 0x04, 0x03, 11u, 0x00, 0x0C, 0x00, 0,0,0,0,0,0, 0x01, 0x00 };
    memcpy(acl_a + 6u, peer_a, 6u);
    memcpy(acl_b + 6u, peer_b, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, acl_a, sizeof(acl_a)) > 0u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, acl_b, sizeof(acl_b)) > 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.classic_conn_count == 2u);

    uint8_t evt_2c_b[20];
    memcpy(evt_2c_b, evt_2c_a, sizeof(evt_2c_b));
    wr_le16(evt_2c_b + 4u, 0x0102u);
    memcpy(evt_2c_b + 6u, peer_b, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt_2c_a, sizeof(evt_2c_a)) > 0u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt_2c_b, sizeof(evt_2c_b)) > 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_sco_active_count(&br) == 2u);

    /* Peer A ACL drops abruptly (reason 0x08 timeout) with no separate SCO 0x05 -> only peer A SCO removed */
    const uint8_t disc_acl_a[7] = { 0x04, 0x05, 0x04, 0x00, 0x0B, 0x00, 0x08 };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc_acl_a, sizeof(disc_acl_a)) > 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.classic_conn_count == 1u);
    assert(tb376fc_bt_hci_bridge_sco_active_count(&br) == 1u);
    assert(br.sco_active_hdls[0] == 0x0102u);

    /* Peer B ACL drops abruptly -> peer B SCO cleaned up, sco_active_count == 0, S2Idle returns to 2s (0.5 Hz)! */
    const uint8_t disc_acl_b[7] = { 0x04, 0x05, 0x04, 0x00, 0x0C, 0x00, 0x08 };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc_acl_b, sizeof(disc_acl_b)) > 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.classic_conn_count == 0u);
    assert(tb376fc_bt_hci_bridge_sco_active_count(&br) == 0u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(
               1u, 0u, 0u, 0u,
               tb376fc_bt_hci_bridge_sco_active_count(&br),
               0u, 0u, 0u,
               tb376fc_bt_hci_bridge_active_conn_count(&br)) == TB376FC_BT_IDLE_WAIT_SLEEP_DEEP_US);

    /* 5) Classic/LE handle-reuse mutual exclusion: LE handle 0x000D reused by Classic A2DP preserves PB=2 */
    uint8_t le_cc[22];
    memset(le_cc, 0, sizeof(le_cc));
    le_cc[0] = 0x04; le_cc[1] = 0x3E; le_cc[2] = 19u; le_cc[3] = 0x01; le_cc[4] = 0x00;
    wr_le16(le_cc + 5u, 0x000Du);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, le_cc, sizeof(le_cc)) > 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.le_conn_count == 1u);

    /* Without LE disconnect, Classic ACL reuses handle 0x000D -> LE entry must be evicted */
    uint8_t acl_d[14] = { 0x04, 0x03, 11u, 0x00, 0x0D, 0x00, 0,0,0,0,0,0, 0x01, 0x00 };
    memcpy(acl_d + 6u, peer_a, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, acl_d, sizeof(acl_d)) > 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.le_conn_count == 0u && br.classic_conn_count == 1u);

    /* Classic A2DP ACL packet with PB=2 (0x200D) must NOT be mangled to PB=0 */
    const uint8_t a2dp_pb2[11] = { 0x02, 0x0D, 0x20, 0x06, 0x00, 0x02, 0x00, 0x40, 0x00, 0xAA, 0xBB };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, a2dp_pb2, sizeof(a2dp_pb2)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == sizeof(a2dp_pb2) && uout[2] == 0x20u);
}

static void test_s2idle_disconnected_rx_gate_le_est_expiry_and_msbc_clamp(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02 };
    uint8_t uout[256], hout[256];
    size_t ulen = 0u, hlen = 0u;

    /* 1. S2Idle 1 kHz storm guard: host_rx_avail > 0 when sk_active == 0 MUST NOT return 1000 us! */
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 0u, 0u, 0u, 32u, 0u, 0u) == TB376FC_BT_IDLE_WAIT_SLEEP_DEEP_US);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 0u, 0u, 0u, 32u, 0u, 1u) == TB376FC_BT_IDLE_WAIT_SLEEP_CONN_US);
    assert(tb376fc_bt_worker_idle_wait_us_v2(0u, 0u, 0u, 0u, 0u, 0u, 32u, 0u, 0u) == TB376FC_BT_IDLE_WAIT_AWAKE_IDLE_US);
    /* Active Skywalk channel (sk_active == 1) with queued host RX still wakes promptly at 1000 us. */
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 1u, 0u, 0u, 32u, 0u, 0u) == TB376FC_BT_IDLE_WAIT_STREAMING_US);

    /* 2. tb376fc_bt_hci_bridge_drain_host_rx empties host_rx_q cleanly without touching uart_tx_q or drops */
    tb376fc_bt_diag_flags = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, NULL, NULL);
    const uint8_t nop_cmd[4] = { 0x01, 0x01, 0x10, 0x00 };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, nop_cmd, sizeof(nop_cmd)) == 0u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 4u);
    const uint8_t evt_cc[7] = { 0x04, 0x0E, 0x04, 0x01, 0x01, 0x10, 0x00 };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt_cc, sizeof(evt_cc)) == 7u);
    assert(tb376fc_bt_hci_bridge_host_rx_avail(&br) == 7u);
    const uint32_t drops_before = br.host_rx_q.drops;
    tb376fc_bt_hci_bridge_drain_host_rx(&br);
    assert(tb376fc_bt_hci_bridge_host_rx_avail(&br) == 0u);
    assert(br.host_rx_q.drops == drops_before);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 4u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);

    /* 3. Stale le_establishing_hdl auto-expiry drops S2Idle poll from 25 Hz (40 ms) back to 200 ms */
    assert(tb376fc_bt_hci_bridge_tick(&br, 10000ull) == 0u);
    uint8_t le_cc[34];
    memset(le_cc, 0, sizeof(le_cc));
    le_cc[0] = 0x04u; le_cc[1] = 0x3Eu; le_cc[2] = 31u; le_cc[3] = 0x0Au;
    le_cc[4] = 0x00u; wr_le16(le_cc + 5u, 0x0060u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, le_cc, sizeof(le_cc)) == sizeof(le_cc));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(tb376fc_bt_hci_bridge_is_le_pending(&br) == 1u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 1u, 0u, 0u, 0u,
                                             tb376fc_bt_hci_bridge_is_le_pending(&br),
                                             tb376fc_bt_hci_bridge_active_conn_count(&br))
           == TB376FC_BT_IDLE_WAIT_SLEEP_BUSY_US);
    assert(tb376fc_bt_hci_bridge_tick(&br, 15000ull) == 1u);
    assert(tb376fc_bt_hci_bridge_is_le_pending(&br) == 0u);
    assert(tb376fc_bt_worker_idle_wait_us_v2(1u, 0u, 0u, 1u, 0u, 0u, 0u,
                                             tb376fc_bt_hci_bridge_is_le_pending(&br),
                                             tb376fc_bt_hci_bridge_active_conn_count(&br))
           == TB376FC_BT_IDLE_WAIT_SLEEP_CONN_US);

    /* 4. mSBC decoder dec_v[k] saturation on extreme corrupted high-sf frames (0 int32 wrap / UB) */
    Tb376fcBtMsbcState msbc;
    tb376fc_bt_msbc_reset(&msbc);
    uint8_t extreme_frame[TB376FC_BT_MSBC_FRAME_BYTES];
    memset(extreme_frame, 0xFFu, sizeof(extreme_frame));
    extreme_frame[0] = 0xADu; /* mSBC syncword */
    extreme_frame[1] = 0x00u;
    extreme_frame[2] = 0x00u;
    /* All 8 scale factors = 0xF (15) and all quantized sample bits = 1 -> maximal positive sb[i],
     * driving |acc >> 15| above INT32_MAX unless clamped before storing into dec_v[k]! */
    extreme_frame[3] = tb376fc_bt_msbc_crc8(extreme_frame);
    uint8_t pcm_out[TB376FC_BT_MSBC_PCM_BYTES];
    memset(pcm_out, 0, sizeof(pcm_out));
    assert(tb376fc_bt_msbc_decode_frame(&msbc, extreme_frame, pcm_out) == 1);
    /* Verify dec_v[0..15] saturated cleanly (no wraparound to huge negative when all positive/clamped) */
    int saw_clamped_extremum = 0;
    for (uint32_t k = 0u; k < 16u; ++k) {
        if (msbc.dec_v[k] == INT32_MAX || msbc.dec_v[k] == INT32_MIN) {
            saw_clamped_extremum = 1;
        }
    }
    assert(saw_clamped_extremum == 1);
}

static void test_sco_delayed_nocp_resync_tx_full_multi_link_and_coex(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = { 0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02 };
    uint8_t uout[8192], hout[8192];
    size_t ulen = 0u, hlen = 0u;

    tb376fc_bt_diag_flags = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, NULL, NULL);

    /* 1. Seed Read_Buffer_Size (0x1005) with sco_num_bufs = 4 and enable SCO FC (0x0C2F en=1) */
    uint8_t cc_1005[14];
    memset(cc_1005, 0, sizeof(cc_1005));
    cc_1005[0] = 0x04u; cc_1005[1] = 0x0Eu; cc_1005[2] = 11u; cc_1005[3] = 1u;
    wr_le16(cc_1005 + 4u, 0x1005u); cc_1005[6] = 0x00u;
    wr_le16(cc_1005 + 7u, 1021u); cc_1005[9] = 60u;
    wr_le16(cc_1005 + 10u, 8u); wr_le16(cc_1005 + 12u, 4u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_1005, sizeof(cc_1005)) == sizeof(cc_1005));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_ctrl_num_bufs == 4u);

    const uint8_t cmd_0c2f_on[5] = { 0x01u, 0x2Fu, 0x0Cu, 1u, 1u };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0c2f_on, sizeof(cmd_0c2f_on)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);

    /* Bring up mSBC SCO link handle 0x0009 (60B 2-EV3 air, 240B PCM host) */
    uint8_t cmd_043d[63];
    memset(cmd_043d, 0, sizeof(cmd_043d));
    cmd_043d[0] = 0x01u; wr_le16(cmd_043d + 1u, 0x043Du); cmd_043d[3] = 59u;
    wr_le16(cmd_043d + 4u, 0x000Bu);
    wr_le32(cmd_043d + 6u, 8000u); wr_le32(cmd_043d + 10u, 8000u);
    cmd_043d[14] = 0x03u; cmd_043d[19] = 0x03u; /* Air = Transparent */
    cmd_043d[36] = 0x04u; cmd_043d[41] = 0x04u; /* Host = Linear PCM */
    wr_le16(cmd_043d + 46u, 16u); wr_le16(cmd_043d + 48u, 16u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_043d, sizeof(cmd_043d)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(br.sco_pending_sw_msbc == 1u);

    uint8_t evt2c[20];
    memset(evt2c, 0, sizeof(evt2c));
    evt2c[0] = 0x04u; evt2c[1] = 0x2Cu; evt2c[2] = 17u; evt2c[3] = 0x00u;
    wr_le16(evt2c + 4u, 0x0009u);
    evt2c[12] = 0x02u; evt2c[13] = 12u;
    wr_le16(evt2c + 15u, 60u); wr_le16(evt2c + 17u, 60u); evt2c[19] = 0x03u;
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_active_count == 1u && br.sco_sw_msbc[0] == 1u);

    /* Feed 6 RX SCO frames with 0 NOCP -> enters auto-bypass */
    uint8_t rx_sco[64];
    rx_sco[0] = 0x03u; wr_le16(rx_sco + 1u, 0x0009u); rx_sco[3] = 60u;
    memset(rx_sco + 4u, 0, 60u);
    for (uint32_t i = 0u; i < 6u; ++i) {
        (void)tb376fc_bt_hci_bridge_feed_uart_rx(&br, rx_sco, sizeof(rx_sco));
        drain_all_host(&br, hout, sizeof(hout), &hlen);
    }
    assert(br.sco_nocp_seen == 0u && br.sco_rx_diag_cnt >= 6u);

    /* Send 12 PCM TX frames while auto-bypassed -> sco_air_in_flight climbs to 12 (> max_bufs=4) */
    uint8_t tx_pcm[244];
    tx_pcm[0] = 0x03u; wr_le16(tx_pcm + 1u, 0x0009u); tx_pcm[3] = 240u;
    memset(tx_pcm + 4u, 0, 240u);
    for (uint32_t i = 0u; i < 12u; ++i) {
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, tx_pcm, sizeof(tx_pcm)) == 0u);
    }
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 12u * 64u && br.sco_air_in_flight == 12u);

    /* Now controller sends a DELAYED SCO NOCP(n=1): credit gate re-engages, MUST clamp 12->4 before -1 -> 3! */
    const uint8_t nocp1[8] = { 0x04u, 0x13u, 5u, 1u, 0x09u, 0x00u, 0x01u, 0x00u };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, nocp1, sizeof(nocp1)) > 0u);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_nocp_seen == 1u && br.sco_air_in_flight == 3u);

    /* Next SCO TX frame MUST transmit immediately (in-flight 3 < max_bufs 4, zero deadlock!) */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, tx_pcm, sizeof(tx_pcm)) == 0u);
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == 64u && br.sco_air_in_flight == 4u && br.sco_stage_q.count == 0u);

    /* 2. Overlapping second SYNC_CONN_COMPLETE preserves active link runtime + SYNC_CONN_CHANGED EV3 resize */
    br.sco_msbc.rx_air_accum = 30u; /* Simulate partial 60B H2 accumulation */
    wr_le16(evt2c + 4u, 0x000Au);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2c, sizeof(evt2c)) == sizeof(evt2c));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_active_count == 2u && br.sco_air_in_flight == 4u); /* Existing in-flight preserved! */

    /* SYNC_CONN_CHANGED (0x2D) shrinks 0x0009 from 60B (2-EV3) to 30B (EV3) -> MUST reset rx_air_accum */
    uint8_t evt2d[12];
    memset(evt2d, 0, sizeof(evt2d));
    evt2d[0] = 0x04u; evt2d[1] = 0x2Du; evt2d[2] = 9u; evt2d[3] = 0x00u;
    wr_le16(evt2d + 4u, 0x0009u);
    evt2d[6] = 6u; evt2d[7] = 2u;
    wr_le16(evt2d + 8u, 30u); wr_le16(evt2d + 10u, 30u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt2d, sizeof(evt2d)) == sizeof(evt2d));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.sco_msbc.rx_air_accum == 0u && br.sco_rx_air_len[0] == 30u && br.sco_tx_air_len[0] == 30u);

    /* 3. TX ring full rollback on 0x043D / 0x0428 MUST NOT leak sco_pending_sw_msbc / sco_pending_cvsd_pcm */
    br.sco_pending_sw_msbc = 0u;
    br.sco_pending_cvsd_pcm = 0u;
    /* Fill uart_tx_q so < 63 bytes remain free */
    uint8_t filler[255];
    memset(filler, 0xAAu, sizeof(filler));
    filler[0] = 0x02u; wr_le16(filler + 1u, 0x200Bu); wr_le16(filler + 3u, 250u);
    while ((br.uart_tx_q.cap - br.uart_tx_q.count) >= sizeof(filler)) {
        (void)tb376fc_bt_hci_bridge_feed_host_tx(&br, filler, sizeof(filler));
    }
    const uint8_t pad_cmd[20] = { 0x01u, 0x00u, 0x00u, 16u };
    while ((br.uart_tx_q.cap - br.uart_tx_q.count) >= 63u) {
        (void)tb376fc_bt_hci_bridge_feed_host_tx(&br, pad_cmd, sizeof(pad_cmd));
    }
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_043d, sizeof(cmd_043d)) > 0u);
    assert(br.sco_pending_sw_msbc == 0u && br.sco_pending_cvsd_pcm == 0u);

    uint8_t cmd_0428[21];
    memset(cmd_0428, 0, sizeof(cmd_0428));
    cmd_0428[0] = 0x01u; wr_le16(cmd_0428 + 1u, 0x0428u); cmd_0428[3] = 17u;
    wr_le16(cmd_0428 + 4u, 0x000Bu);
    wr_le16(cmd_0428 + 16u, 0x0060u); /* CVSD voice setting */
    while ((br.uart_tx_q.cap - br.uart_tx_q.count) >= sizeof(cmd_0428)) {
        (void)tb376fc_bt_hci_bridge_feed_host_tx(&br, pad_cmd, sizeof(pad_cmd));
    }
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd_0428, sizeof(cmd_0428)) > 0u);
    assert(br.sco_pending_sw_msbc == 0u && br.sco_pending_cvsd_pcm == 0u);
    while (tb376fc_bt_hci_bridge_uart_tx_avail(&br) > 0u) {
        drain_all_uart(&br, uout, sizeof(uout), &ulen);
    }
    drain_all_host(&br, hout, sizeof(hout), &hlen);

    /* 4. Concurrent Classic A2DP + Classic Gamepad HID (PSM 0x11/0x13) + HFP SCO + BLE Mouse */
    const uint32_t tx_drops_before = br.uart_tx_q.drops;
    const uint32_t rx_drops_before = br.host_rx_q.drops;
    uint8_t cl_cc[14];
    memset(cl_cc, 0, sizeof(cl_cc));
    cl_cc[0] = 0x04u; cl_cc[1] = 0x03u; cl_cc[2] = 11u; cl_cc[3] = 0x00u;
    wr_le16(cl_cc + 4u, 0x000Bu); cl_cc[12] = 0x01u; /* ACL */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cl_cc, sizeof(cl_cc)) == sizeof(cl_cc));

    uint8_t le_cc2[34];
    memset(le_cc2, 0, sizeof(le_cc2));
    le_cc2[0] = 0x04u; le_cc2[1] = 0x3Eu; le_cc2[2] = 31u; le_cc2[3] = 0x0Au;
    le_cc2[4] = 0x00u; wr_le16(le_cc2 + 5u, 0x0010u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, le_cc2, sizeof(le_cc2)) == sizeof(le_cc2));
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(br.classic_conn_count == 1u && br.le_conn_count == 1u && br.sco_active_count == 2u);

    /* Interleave A2DP media TX (PB=2, 220B), Classic Gamepad rumble TX (PB=0, CID 0x0041),
     * and BLE mouse HID RX notification (hdl 0x0010, PB=2) */
    uint8_t a2dp_tx[225];
    memset(a2dp_tx, 0x55u, sizeof(a2dp_tx));
    a2dp_tx[0] = 0x02u; wr_le16(a2dp_tx + 1u, 0x200Bu); wr_le16(a2dp_tx + 3u, 220u);
    wr_le16(a2dp_tx + 5u, 216u); wr_le16(a2dp_tx + 7u, 0x0040u);
    const uint8_t pad_rumble[16] = {
        0x02u, 0x0Bu, 0x00u, 11u, 0u, 7u, 0u, 0x41u, 0x00u, 0xA2u, 0x31u, 0x02u, 0xFFu, 0x80u, 0x00u, 0x00u
    };
    const uint8_t ble_mouse_rx[16] = {
        0x02u, 0x10u, 0x20u, 11u, 0u, 7u, 0u, 0x04u, 0x00u, 0x1Bu, 0x2Au, 0x00u, 0x01u, 0x05u, 0xFCu, 0x00u
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, a2dp_tx, sizeof(a2dp_tx)) == 0u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, pad_rumble, sizeof(pad_rumble)) == 0u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, ble_mouse_rx, sizeof(ble_mouse_rx)) == sizeof(ble_mouse_rx));
    drain_all_uart(&br, uout, sizeof(uout), &ulen);
    assert(ulen == sizeof(a2dp_tx) + sizeof(pad_rumble));
    assert(uout[2] == 0x20u); /* Classic A2DP PB=2 preserved */
    assert(memcmp(uout + sizeof(a2dp_tx), pad_rumble, sizeof(pad_rumble)) == 0);
    drain_all_host(&br, hout, sizeof(hout), &hlen);
    assert(hlen == sizeof(ble_mouse_rx) && memcmp(hout, ble_mouse_rx, sizeof(ble_mouse_rx)) == 0);
    assert(br.uart_tx_q.drops == tx_drops_before && br.host_rx_q.drops == rx_drops_before);
}

int main(void) {
    test_a2dp_split_acl_and_vscs();
    test_sco_enhanced_translation_tables();
    test_sco_h4_03_and_cts_watchdog();
    test_ap501u_ble_hogp_gesture_snoop();
    test_ap501u_live_rev3_inband_len14_and_bonded_reconnect();
    test_sco_reseg_pacing_aligned_tx_and_tws_diag();
    test_sw_msbc_codec_h2_roundtrip_and_fd02();
    test_cvsd_narrowband_fallback_reseg_nocp_plc_and_gain();
    test_s2idle_poll_backoff_and_sleep_diag_gate();
    test_vsc_audit_non_spoofing_spam_and_s2idle_hold();
    test_bt_hfp_01_02_03_ev3_cts_recovery_and_wrap();
    test_bt_bt_wifi_coex_throttle_and_scan_reconf();
    test_bt_batch4_boot_wait_policy();
    test_bt_s2idle_1khz_storm_quiesce();
    test_sco_reseg_shrink_underflow_and_equal_guard();
    test_sco_cvsd_pipelined_nocp_sync_changed_and_acl_orphan_cleanup();
    test_s2idle_disconnected_rx_gate_le_est_expiry_and_msbc_clamp();
    test_sco_delayed_nocp_resync_tx_full_multi_link_and_coex();
    puts("PASS [test_bt_audio_sco]: BT AUDIO + SCO + BLE HOGP UNIT TESTS PASSED");
    return 0;
}
