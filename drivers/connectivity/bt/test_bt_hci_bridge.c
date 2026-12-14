/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host ASan+UBSan unit test suite for Tb376fcBtHciBridge */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "Tb376fcBtHciBridge.h"

static uint32_t g_log_lines = 0u;
static void test_log_cb(void *ctx, const char *line) {
    (void)ctx;
    assert(line != NULL);
    assert(strlen(line) <= 220u);
    g_log_lines++;
}

static void test_vsc_interception(void) {
    Tb376fcBtHciBridge br;
    const uint8_t mac[6] = {0xc0u, 0x6fu, 0x37u, 0x00u, 0x00u, 0x02u};
    tb376fc_bt_hci_bridge_init(&br, mac, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);

    /* Broadcom Write_BD_ADDR (0xFC01) + Set_Sleepmode (0xFC27) + 0xFDDA (4B mask) +
     * 0xFCE2 sub=0x2D (GetExtendedAdvNumDropped -> st=0x00 + 4B u32) +
     * 0xFCE2 sub=0x13 (CountryCodeSel unsupported RF HW -> st=0x01 + 4B trailer) */
    const uint8_t vsc1[] = {0x01, 0x01, 0xFC, 0x06, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    const uint8_t vsc2[] = {0x01, 0x27, 0xFC, 0x02, 0x01, 0x05};
    const uint8_t vsc3[] = {0x01, 0xDA, 0xFD, 0x00};
    const uint8_t vsc4[] = {0x01, 0xE2, 0xFC, 0x04, 0x2D, 0x00, 0x00, 0x00};
    const uint8_t vsc5[] = {0x01, 0xE2, 0xFC, 0x07, 0x13, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    uint32_t r1 = tb376fc_bt_hci_bridge_feed_host_tx(&br, vsc1, sizeof(vsc1));
    uint32_t r2 = tb376fc_bt_hci_bridge_feed_host_tx(&br, vsc2, sizeof(vsc2));
    uint32_t r3 = tb376fc_bt_hci_bridge_feed_host_tx(&br, vsc3, sizeof(vsc3));
    uint32_t r4 = tb376fc_bt_hci_bridge_feed_host_tx(&br, vsc4, sizeof(vsc4));
    uint32_t r5 = tb376fc_bt_hci_bridge_feed_host_tx(&br, vsc5, sizeof(vsc5));

    /* ZERO VSC bytes may leak to physical QCA Orne UART! */
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    assert(r1 == 7u && r2 == 7u && r3 == 11u && r4 == 11u && r5 == 11u);
    assert(br.vsc_intercepted == 5u);
    assert(br.vsc_log_count == 5u);
    assert(br.local_bd_addr[0] == 0x11u && br.local_bd_addr[5] == 0x66u);

    uint8_t rx[64];
    size_t n = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(n == 47u);
    /* Verify 0xFC01 -> st=0x00, 0xFC27 -> st=0x00, 0xFDDA -> st=0x00+4B,
     * 0xFCE2(0x2D) -> st=0x00+4B zero, 0xFCE2(0x13) -> st=0x01+{0x13,0,0,0} */
    assert(rx[0] == 0x04 && rx[1] == 0x0E && rx[4] == 0x01 && rx[5] == 0xFC && rx[6] == 0x00);
    assert(rx[7] == 0x04 && rx[8] == 0x0E && rx[11] == 0x27 && rx[12] == 0xFC && rx[13] == 0x00);
    assert(rx[14] == 0x04 && rx[15] == 0x0E && rx[16] == 0x08 && rx[18] == 0xDA && rx[19] == 0xFD && rx[20] == 0x00);
    assert(rx[21] == 0x00 && rx[22] == 0x00 && rx[23] == 0x00 && rx[24] == 0x00);
    assert(rx[25] == 0x04 && rx[26] == 0x0E && rx[27] == 0x08 && rx[29] == 0xE2 && rx[30] == 0xFC && rx[31] == 0x00);
    assert(rx[32] == 0x00 && rx[33] == 0x00 && rx[34] == 0x00 && rx[35] == 0x00);
    assert(rx[36] == 0x04 && rx[37] == 0x0E && rx[38] == 0x08 && rx[40] == 0xE2 && rx[41] == 0xFC && rx[42] == 0x01);
    assert(rx[43] == 0x13 && rx[44] == 0x00 && rx[45] == 0x00 && rx[46] == 0x00);
}

static void test_standard_hci_and_acl_passthrough_fragmented(void) {
    Tb376fcBtHciBridge br;
    const uint8_t mac[6] = {0xc0u, 0x6fu, 0x37u, 0x00u, 0x00u, 0x02u};
    tb376fc_bt_hci_bridge_init(&br, mac, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);

    /* HCI_Reset + Read_Local_Version + ACL packet fed 1 byte at a time! */
    const uint8_t stream[] = {
        0x01, 0x03, 0x0C, 0x00,
        0x01, 0x01, 0x10, 0x00,
        0x02, 0x40, 0x20, 0x04, 0x00, 0xDE, 0xAD, 0xFE, 0xFD
    };
    for (size_t i = 0; i < sizeof(stream); ++i) {
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, stream + i, 1u) == 0u);
    }
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == sizeof(stream));
    uint8_t out[64];
    size_t n = tb376fc_bt_hci_bridge_pop_uart_tx(&br, out, sizeof(out));
    assert(n == sizeof(stream));
    assert(memcmp(out, stream, sizeof(stream)) == 0);
}

static void test_ibs_stripping_preserves_payload_fd_fe(void) {
    Tb376fcBtHciBridge br;
    const uint8_t mac[6] = {0xc0u, 0x6fu, 0x37u, 0x00u, 0x00u, 0x02u};
    tb376fc_bt_hci_bridge_init(&br, mac, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);

    /* IBS 0xFE/0xFD/0xFC between packets MUST be stripped; 0xFD/0xFE inside ACL payload MUST stay intact! */
    const uint8_t uart_rx[] = {
        0xFE, 0xFD,
        0x04, 0x0E, 0x04, 0x01, 0x03, 0x0C, 0x00,
        0xFC, 0xFE,
        0x02, 0x01, 0x00, 0x03, 0x00, 0xFD, 0xFE, 0xFC
    };
    uint32_t added = 0u;
    for (size_t i = 0; i < sizeof(uart_rx); ++i) {
        added += tb376fc_bt_hci_bridge_feed_uart_rx(&br, uart_rx + i, 1u);
    }
    assert(br.ibs_stripped == 4u);
    assert(br.ibs_wake_acks_sent == 1u);
    uint8_t tx_ack[4];
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx_ack, sizeof(tx_ack)) == 1u);
    assert(tx_ack[0] == TB376FC_BT_BRIDGE_IBS_WAKE_ACK);
    assert(added == 7u + 8u);

    uint8_t rx[64];
    size_t n = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(n == 15u);
    const uint8_t expect[] = {
        0x04, 0x0E, 0x04, 0x01, 0x03, 0x0C, 0x00,
        0x02, 0x01, 0x00, 0x03, 0x00, 0xFD, 0xFE, 0xFC
    };
    assert(memcmp(rx, expect, sizeof(expect)) == 0);
}

static void test_qca_ext_scan_translation_and_downconvert(void) {
    Tb376fcBtHciBridge br;
    const uint8_t mac[6] = {0xc0u, 0x6fu, 0x37u, 0x00u, 0x00u, 0x02u};
    tb376fc_bt_hci_bridge_init(&br, mac, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);

    /* 1. Host sends an extended adv command (0x2036), flipping ext_le_active=1 */
    const uint8_t ext_adv_params[] = {0x01, 0x36, 0x20, 0x01, 0x00};
    tb376fc_bt_hci_bridge_feed_host_tx(&br, ext_adv_params, sizeof(ext_adv_params));
    uint8_t dump[64];
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, dump, sizeof(dump)) == sizeof(ext_adv_params));
    assert(br.ext_le_active == 1u);

    /* 2. Host sends legacy 0x200B (own_addr_type=1 random, without having sent 0x2005!) + legacy 0x200C */
    const uint8_t leg_params[] = {0x01, 0x0B, 0x20, 0x07, 0x01, 0x30, 0x00, 0x18, 0x00, 0x01, 0x00};
    const uint8_t leg_enable[] = {0x01, 0x0C, 0x20, 0x02, 0x01, 0x01};
    tb376fc_bt_hci_bridge_feed_host_tx(&br, leg_params, sizeof(leg_params));
    tb376fc_bt_hci_bridge_feed_host_tx(&br, leg_enable, sizeof(leg_enable));

    /* Expect on UART TX: injected 0x2005 (10B) + translated 0x2041 (12B) + translated 0x2042 (10B) = 32B */
    uint8_t tx[64];
    size_t tn = tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tn == 32u);
    /* Injected 0x2005 with static random top bits 11 */
    assert(tx[0] == 0x01 && tx[1] == 0x05 && tx[2] == 0x20 && tx[3] == 0x06);
    assert((tx[9] & 0xC0u) == 0xC0u);
    /* Translated 0x2041 (foreground active scan preserved, coex <=5%: tp=1, iv>=0x0140, win<=0x0010) */
    assert(tx[10] == 0x01 && tx[11] == 0x41 && tx[12] == 0x20 && tx[13] == 0x08);
    assert(tx[14] == 0x01 && tx[15] == 0x00 && tx[16] == 0x01 && tx[17] == 0x01);
    assert(tx[18] == 0x40 && tx[19] == 0x01 && tx[20] == 0x10 && tx[21] == 0x00);
    /* Translated 0x2042 */
    assert(tx[22] == 0x01 && tx[23] == 0x42 && tx[24] == 0x20 && tx[25] == 0x06);
    assert(tx[26] == 0x01 && tx[27] == 0x01);

    /* 3. Controller replies CC(0x2005), CC(0x2041), CC(0x2042) -> 0x2005 swallowed, 0x2041->0x200B, 0x2042->0x200C! */
    const uint8_t ccs[] = {
        0x04, 0x0E, 0x04, 0x01, 0x05, 0x20, 0x00,
        0x04, 0x0E, 0x04, 0x01, 0x41, 0x20, 0x00,
        0x04, 0x0E, 0x04, 0x01, 0x42, 0x20, 0x00,
    };
    uint32_t added = tb376fc_bt_hci_bridge_feed_uart_rx(&br, ccs, sizeof(ccs));
    assert(added == 14u);
    uint8_t rx[64];
    size_t rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 14u);
    assert(rx[4] == 0x0B && rx[5] == 0x20);
    assert(rx[11] == 0x0C && rx[12] == 0x20);

    /* 4. Extended Adv Report (0x0D) with LE Event Mask bit 12 == 0 -> down-converted to Legacy Adv Report (0x02)! */
    uint8_t ext_rep[3 + 2 + 24 + 5];
    memset(ext_rep, 0, sizeof(ext_rep));
    ext_rep[0] = 0x04; ext_rep[1] = 0x3E; ext_rep[2] = (uint8_t)(2 + 24 + 5);
    ext_rep[3] = 0x0D; ext_rep[4] = 0x01;
    ext_rep[5] = 0x13; ext_rep[6] = 0x00; /* legacy ADV_IND */
    ext_rep[7] = 0x01; /* random addr */
    ext_rep[8] = 0xAA; ext_rep[9] = 0xBB; ext_rep[10] = 0xCC;
    ext_rep[11] = 0xDD; ext_rep[12] = 0xEE; ext_rep[13] = 0xFF;
    ext_rep[17] = 0x7Fu; /* Tx_Power = unavailable */
    ext_rep[18] = (uint8_t)(-48); /* RSSI */
    ext_rep[28] = 5u; /* data len */
    ext_rep[29] = 0x04; ext_rep[30] = 0x09; ext_rep[31] = 'A'; ext_rep[32] = 'B'; ext_rep[33] = 'C';

    uint32_t leg_added = tb376fc_bt_hci_bridge_feed_uart_rx(&br, ext_rep, sizeof(ext_rep));
    assert(leg_added == 20u);
    assert(br.ext_adv_downconverted == 1u);
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 20u);
    assert(rx[0] == 0x04 && rx[1] == 0x3E && rx[3] == 0x02 && rx[4] == 0x01);
    assert(rx[5] == 0x00 && rx[6] == 0x01 && rx[7] == 0xAA && rx[13] == 5u && rx[19] == (uint8_t)(-48));

    /* 5. If host enables bit 12 in LE Event Mask (0x2001), 0x0D passes verbatim! */
    const uint8_t mask_cmd[] = {0x01, 0x01, 0x20, 0x08, 0xFF, 0x1F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    tb376fc_bt_hci_bridge_feed_host_tx(&br, mask_cmd, sizeof(mask_cmd));
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, dump, sizeof(dump));
    uint32_t ext_added = tb376fc_bt_hci_bridge_feed_uart_rx(&br, ext_rep, sizeof(ext_rep));
    assert(ext_added == sizeof(ext_rep));
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == sizeof(ext_rep) && rx[3] == 0x0D);
}

static void test_erroneous_data_rep_and_qca_vse_filter(void) {
    Tb376fcBtHciBridge br;
    const uint8_t bd[6] = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);

    /* 1. CC op=0x1002 (Read Local Supported Commands, 71 B) MUST patch octet 18 bit 3 (0x08) for 0x0C5B */
    uint8_t cc1002[71];
    memset(cc1002, 0, sizeof(cc1002));
    cc1002[0] = 0x04; cc1002[1] = 0x0E; cc1002[2] = 68; cc1002[3] = 1;
    cc1002[4] = 0x02; cc1002[5] = 0x10; cc1002[6] = 0x00;
    assert((cc1002[7 + 18] & 0x08u) == 0u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc1002, sizeof(cc1002)) == sizeof(cc1002));
    uint8_t rx[128];
    size_t rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 71u);
    assert((rx[7 + 18] & 0x08u) == 0x08u);

    /* 2. Host TX 0x0C5B (Write Default Erroneous Data Reporting) -> synthesized CC(status=0x00), NOT sent to UART */
    const uint8_t cmd0c5b[] = {0x01, 0x5B, 0x0C, 0x01, 0x01};
    uint32_t synth = tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd0c5b, sizeof(cmd0c5b));
    assert(synth == 7u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 7u);
    assert(rx[0] == 0x04 && rx[1] == 0x0E && rx[4] == 0x5B && rx[5] == 0x0C && rx[6] == 0x00);

    /* 3. Unsolicited QCA Vendor-Specific Event (0x04 0xFF ...) & QCA Diag ACL (0x02 0xDC 0x2E ...) MUST be dropped! */
    const uint8_t qca_vse[] = {0x04, 0xFF, 0x05, 0x01, 0xDE, 0xAD, 0xBE, 0xEF};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, qca_vse, sizeof(qca_vse)) == 0u);
    assert(br.qca_vse_dropped == 1u);
    assert(tb376fc_bt_hci_bridge_host_rx_avail(&br) == 0u);

    const uint8_t qca_diag_acl[] = {0x02, 0xDC, 0x2E, 0x04, 0x00, 0x11, 0x22, 0x33, 0x44};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, qca_diag_acl, sizeof(qca_diag_acl)) == 0u);
    assert(br.qca_vse_dropped == 2u);
    assert(tb376fc_bt_hci_bridge_host_rx_avail(&br) == 0u);

    /* Real BT ACL handle (e.g. 0x0040) MUST still pass verbatim! */
    const uint8_t real_acl[] = {0x02, 0x40, 0x20, 0x04, 0x00, 0xAA, 0xBB, 0xCC, 0xDD};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, real_acl, sizeof(real_acl)) == sizeof(real_acl));
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == sizeof(real_acl) && memcmp(rx, real_acl, sizeof(real_acl)) == 0);
}

static void test_olympic_le_scan_vsc_translation_and_mask_bit12(void) {
    Tb376fcBtHciBridge br;
    const uint8_t bd[6] = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);

    /* 1. Host sends 0x2001 (LE_Set_Event_Mask) with bit 12 CLEAR -> UART TX MUST set bit 12,
     *    while br.le_event_mask remembers bit 12 clear for downconversion! */
    const uint8_t mask_no12[] = {0x01, 0x01, 0x20, 0x08, 0x1F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, mask_no12, sizeof(mask_no12)) == 0u);
    uint8_t tx[64];
    size_t tn = tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tn == 12u);
    assert(tx[4] == 0x1Fu && (tx[5] & 0x10u) == 0x10u); /* bit 12 = byte 1 bit 4 set on Orne */
    assert((br.le_event_mask & (1ull << 12u)) == 0ull);

    /* 2. Host sends 0x2005 (LE_Set_Random_Address) + 0xFD47 + 0xFE2A */
    const uint8_t rand_addr[] = {0x01, 0x05, 0x20, 0x06, 0x11, 0x22, 0x33, 0x44, 0x55, 0xC6};
    const uint8_t vsc_fd47[] = {0x01, 0x47, 0xFD, 0x03, 0x01, 0x02, 0x03};
    const uint8_t vsc_fe2a[] = {0x01, 0x2A, 0xFE, 0x01, 0x03};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, rand_addr, sizeof(rand_addr)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == sizeof(rand_addr));
    assert(br.has_random_addr == 1u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, vsc_fd47, sizeof(vsc_fd47)) == 7u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, vsc_fe2a, sizeof(vsc_fe2a)) == 7u);
    uint8_t rx[64];
    size_t rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 14u);
    assert(rx[4] == 0x47 && rx[5] == 0xFD && rx[6] == 0x00);
    assert(rx[11] == 0x2A && rx[12] == 0xFE && rx[13] == 0x00);

    /* 3. Host sends 0xFE37 Main Core (core_mask=0x01, own=1, fp=0, phy=1, active=1, iv=0x0060, win=0x0030)
     *    -> foreground preserves Active (tp=1) with <=5% coex clamp (iv=0x0140, win=0x0010)! */
    const uint8_t fe37_main[] = {
        0x01, 0x37, 0xFE, 0x0C,
        0x01, 0x00, 0x01, 0x02, 0x01, /* own=1, fp=0, phy=1, flags=2, core=Main(1) */
        0x01, 0x60, 0x00, 0x30, 0x00, 0x1E, 0x00 /* active, iv=0x0060, win=0x0030, extra=30 */
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe37_main, sizeof(fe37_main)) == 0u);
    tn = tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tn == 12u);
    assert(tx[0] == 0x01 && tx[1] == 0x41 && tx[2] == 0x20 && tx[3] == 0x08);
    assert(tx[4] == 0x01 && tx[5] == 0x00 && tx[6] == 0x01 && tx[7] == 0x01);
    assert(tx[8] == 0x40 && tx[9] == 0x01 && tx[10] == 0x10 && tx[11] == 0x00);

    /* Orne replies CC(0x2041, st=0x00) -> MUST remap back to CC(0xFE37, st=0x00)! */
    const uint8_t cc_2041[] = {0x04, 0x0E, 0x04, 0x01, 0x41, 0x20, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_2041, sizeof(cc_2041)) == 7u);
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 7u && rx[4] == 0x37 && rx[5] == 0xFE && rx[6] == 0x00);

    /* 4. Host sends 0xFE37 LP Core (core_mask=0x02) AFTER Main Core -> synthetic CC(0xFE37, st=0x00),
     *    does NOT overwrite Main Core's active scan params on Orne! */
    const uint8_t fe37_lp[] = {
        0x01, 0x37, 0xFE, 0x0C,
        0x01, 0x00, 0x01, 0x02, 0x02, /* core=LP(2) */
        0x00, 0x00, 0x06, 0x30, 0x00, 0x1E, 0x00 /* passive, slow */
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe37_lp, sizeof(fe37_lp)) == 7u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 7u && rx[4] == 0x37 && rx[5] == 0xFE && rx[6] == 0x00);

    /* 5. Host sends 0xFE29 (Olympic LE Set Scan Enable: en=0x03, fdup=0x01, dur=0, per=0)
     *    -> MUST translate to real 0x2042(en=1, fdup=1, dur=0, per=0)! */
    const uint8_t fe29_on[] = {0x01, 0x29, 0xFE, 0x09, 0x03, 0x02, 0x01, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_on, sizeof(fe29_on)) == 0u);
    tn = tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tn == 10u);
    assert(tx[0] == 0x01 && tx[1] == 0x42 && tx[2] == 0x20 && tx[3] == 0x06);
    assert(tx[4] == 0x01 && tx[5] == 0x01 && tx[6] == 0x00 && tx[7] == 0x00 && tx[8] == 0x00 && tx[9] == 0x00);
    assert(br.le_scan_active == 1u);

    /* Orne replies CC(0x2042, st=0x00) -> remapped to CC(0xFE29, st=0x00)! */
    const uint8_t cc_2042[] = {0x04, 0x0E, 0x04, 0x01, 0x42, 0x20, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_2042, sizeof(cc_2042)) == 7u);
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 7u && rx[4] == 0x29 && rx[5] == 0xFE && rx[6] == 0x00);

    /* 6. Host sends 0xFE29 disable (en=0) -> 0x2042(en=0); redundant second disable -> synth ok! */
    const uint8_t fe29_off[] = {0x01, 0x29, 0xFE, 0x09, 0x00, 0x02, 0x01, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_off, sizeof(fe29_off)) == 0u);
    tn = tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tn == 10u && tx[4] == 0x00);
    assert(br.le_scan_active == 0u && br.le_scan_params_set == 0u);
    /* Even if Orne returned 0x0C on stop, bridge clamps stop status to 0x00! */
    const uint8_t cc_2042_0c[] = {0x04, 0x0E, 0x04, 0x01, 0x42, 0x20, 0x0C};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_2042_0c, sizeof(cc_2042_0c)) == 7u);
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 7u && rx[4] == 0x29 && rx[5] == 0xFE && rx[6] == 0x00);

    /* Redundant disable does not touch UART! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_off, sizeof(fe29_off)) == 7u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 7u && rx[4] == 0x29 && rx[5] == 0xFE && rx[6] == 0x00);

    /* 7. 0xFE3B (Olympic Read Scan Stats, parser 0x339b34) -> CC(st=0x00) + exact 40 zero bytes (47 B total)! */
    const uint8_t vsc_fe3b[] = {0x01, 0x3B, 0xFE, 0x01, 0x01};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, vsc_fe3b, sizeof(vsc_fe3b)) == 47u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 47u);
    assert(rx[0] == 0x04 && rx[1] == 0x0E && rx[2] == 44u && rx[3] == 0x01);
    assert(rx[4] == 0x3B && rx[5] == 0xFE && rx[6] == 0x00);
    for (size_t i = 7u; i < 47u; ++i) {
        assert(rx[i] == 0x00u);
    }

    /* 8. Classic Inquiry Result (0x2F Extended Inquiry Result) counts & passes verbatim! */
    const uint8_t eir[] = {0x04, 0x2F, 0x06, 0x01, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, eir, sizeof(eir)) == sizeof(eir));
    assert(br.inq_reports == 1u);
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == sizeof(eir) && memcmp(rx, eir, sizeof(eir)) == 0);
}

static void test_bt_fal_vsc_0xfce9_and_fff2(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);

    /* All 4 verified 24A446 Filter Accept List subopcodes: 0x34, 0x4A, 0x5C, 0x62 */
    const uint8_t subs[4] = {0x34u, 0x4Au, 0x5Cu, 0x62u};
    const uint8_t atypes[4] = {0x00u, 0x01u, 0x02u, 0x03u};
    const uint8_t exp_at[4] = {0x00u, 0x01u, 0x00u, 0x01u};
    for (unsigned i = 0u; i < 4u; ++i) {
        uint8_t cmd[18];
        memset(cmd, 0, sizeof(cmd));
        cmd[0] = 0x01u; cmd[1] = 0xE9u; cmd[2] = 0xFCu; cmd[3] = 14u;
        cmd[4] = subs[i];
        cmd[5] = atypes[i];
        cmd[6] = (uint8_t)(0x10u + i); cmd[7] = 0x22u; cmd[8] = 0x33u;
        cmd[9] = 0x44u; cmd[10] = 0x55u; cmd[11] = 0x66u;
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd, sizeof(cmd)) == 0u);
        uint8_t tx[32];
        size_t tn = tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
        assert(tn == 11u);
        assert(tx[0] == 0x01u && tx[1] == 0x11u && tx[2] == 0x20u && tx[3] == 7u);
        assert(tx[4] == exp_at[i] && tx[5] == (uint8_t)(0x10u + i) && tx[10] == 0x66u);

        /* Orne replies CC(0x2011, st=0x00) -> MUST remap opcode back to 0xFCE9 AND echo subop! */
        const uint8_t cc2011[] = {0x04, 0x0E, 0x04, 0x01, 0x11, 0x20, 0x00};
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc2011, sizeof(cc2011)) == 8u);
        uint8_t rx[32];
        size_t rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
        assert(rn == 8u && rx[1] == 0x0Eu && rx[2] == 0x05u &&
               rx[4] == 0xE9u && rx[5] == 0xFCu && rx[6] == 0x00u && rx[7] == subs[i]);
    }
    assert(br.fal_translated == 4u);

    /* Unrelated 0xFCE9 sub=0x02 (AddIrk) MUST NOT leak to UART (fail-safe st=0x01 + 4B trailer) */
    const uint8_t fce9_irk[] = {0x01, 0xE9, 0xFC, 0x04, 0x02, 0x00, 0x11, 0x22};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fce9_irk, sizeof(fce9_irk)) == 11u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    uint8_t rx[32];
    size_t rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 11u && rx[4] == 0xE9u && rx[5] == 0xFCu && rx[6] == 0x01u && rx[7] == 0x02u);

    /* 0xFFF2 MUST return CC(st=0x00) + 2 zero bytes (9 B total) for parser 0x338c5c */
    const uint8_t vsc_fff2[] = {0x01, 0xF2, 0xFF, 0x01, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, vsc_fff2, sizeof(vsc_fff2)) == 9u);
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 9u && rx[2] == 6u && rx[4] == 0xF2u && rx[5] == 0xFFu && rx[6] == 0x00u && rx[7] == 0x00u && rx[8] == 0x00u);
}

static void test_bt_le_and_classic_create_conn_translation(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);

    /* Put bridge into ext_le_active=1 via 0x2041 (own=0) */
    const uint8_t ext_scan[] = {0x01, 0x41, 0x20, 0x08, 0x00, 0x00, 0x01, 0x01, 0x60, 0x00, 0x30, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, ext_scan, sizeof(ext_scan)) == 0u);
    uint8_t dump[64];
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, dump, sizeof(dump)) == sizeof(ext_scan));
    assert(br.ext_le_active == 1u && br.has_random_addr == 0u);

    /* Legacy 0x200D (plen=25, own=1 random) -> MUST inject 0x2005 (10B) + translate to 0x2043 (30B)! */
    const uint8_t cmd200d[] = {
        0x01, 0x0D, 0x20, 25u,
        0x60, 0x00, 0x30, 0x00, /* scan iv/win */
        0x01,                   /* initiator_filter_policy = 1 (FAL) */
        0x00,                   /* peer_addr_type = public */
        0xDC, 0x19, 0x45, 0x41, 0x5F, 0x98, /* peer_addr */
        0x01,                   /* own_addr_type = random */
        0x18, 0x00, 0x28, 0x00, 0x00, 0x00, 0xC8, 0x00, 0x00, 0x00, 0x00, 0x00
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd200d, sizeof(cmd200d)) == 0u);
    uint8_t tx[64];
    size_t tn = tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tn == 40u);
    assert(tx[0] == 0x01u && tx[1] == 0x05u && tx[2] == 0x20u); /* injected 0x2005 */
    assert(tx[10] == 0x01u && tx[11] == 0x43u && tx[12] == 0x20u && tx[13] == 26u);
    assert(tx[14] == 0x01u && tx[15] == 0x01u && tx[16] == 0x00u && tx[17] == 0xDCu && tx[23] == 0x01u);
    assert(br.le_conn_translated == 1u);

    /* Orne replies CC(0x2005) (swallowed) + CS(0x2043, st=0x00) (remapped to 0x200D!) */
    const uint8_t evts[] = {
        0x04, 0x0E, 0x04, 0x01, 0x05, 0x20, 0x00,
        0x04, 0x0F, 0x04, 0x00, 0x01, 0x43, 0x20
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evts, sizeof(evts)) == 7u);
    uint8_t rx[32];
    size_t rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 7u && rx[1] == 0x0Fu && rx[3] == 0x00u && rx[5] == 0x0Du && rx[6] == 0x20u);

    /* Direct 0x2043 after HCI_Reset with own=1 random -> injects 0x2005 before forwarding 0x2043 */
    const uint8_t hci_rst[] = {0x01, 0x03, 0x0C, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, hci_rst, sizeof(hci_rst)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, dump, sizeof(dump)) == sizeof(hci_rst));
    uint8_t cmd2043[30];
    memset(cmd2043, 0, sizeof(cmd2043));
    cmd2043[0] = 0x01u; cmd2043[1] = 0x43u; cmd2043[2] = 0x20u; cmd2043[3] = 26u;
    cmd2043[4] = 0x00u; cmd2043[5] = 0x01u; cmd2043[13] = 0x01u;
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd2043, sizeof(cmd2043)) == 0u);
    tn = tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tn == 40u && tx[1] == 0x05u && tx[2] == 0x20u && tx[11] == 0x43u && tx[12] == 0x20u);

    /* 0xFE56 (_BCM_HRBCreateConnection) -> 0x0405, and Orne CS(0x0405) MUST convert to CC(0xFE56)! */
    const uint8_t fe56[] = {
        0x01, 0x56, 0xFE, 14u,
        0xDC, 0x19, 0x45, 0x41, 0x5F, 0x98, 0x18, 0xCC, 0x01, 0x00, 0x00, 0x00, 0x01, 0x99
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe56, sizeof(fe56)) == 0u);
    tn = tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tn == 17u && tx[1] == 0x05u && tx[2] == 0x04u && tx[3] == 13u && tx[4] == 0xDCu);
    const uint8_t cs0405[] = {0x04, 0x0F, 0x04, 0x00, 0x01, 0x05, 0x04};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs0405, sizeof(cs0405)) == 7u);
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 7u && rx[1] == 0x0Eu && rx[2] == 0x04u && rx[3] == 0x01u &&
           rx[4] == 0x56u && rx[5] == 0xFEu && rx[6] == 0x00u);
}

static void test_bt_ext_adv_0x2035_before_0x2036_reorder(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);

    /* 1. bluetoothd sends 0x2035(hdl=2) BEFORE 0x2036 -> cached + synth CC(0x2035, 0x00), 0 UART TX! */
    const uint8_t c2035[] = {0x01, 0x35, 0x20, 0x07, 0x02, 0x11, 0x22, 0x33, 0x44, 0x55, 0xC6};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2035, sizeof(c2035)) == 7u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    uint8_t rx[32], tx[64];
    size_t rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == 7u && rx[4] == 0x35u && rx[5] == 0x20u && rx[6] == 0x00u);

    /* 2. bluetoothd sends 0x2036(hdl=2) -> forwarded to Orne; CC(0x2036, 0x00) auto-replays 0x2035(hdl=2)! */
    const uint8_t c2036[] = {0x01, 0x36, 0x20, 0x02, 0x02, 0x13};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2036, sizeof(c2036)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == sizeof(c2036));
    const uint8_t cc2036[] = {0x04, 0x0E, 0x05, 0x01, 0x36, 0x20, 0x00, 0x08};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc2036, sizeof(cc2036)) == sizeof(cc2036));
    rn = tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(rn == sizeof(cc2036) && rx[4] == 0x36u && rx[5] == 0x20u);

    /* Replayed 0x2035 MUST now sit in uart_tx_q with exact cached random addr! */
    size_t tn = tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tn == sizeof(c2035) && memcmp(tx, c2035, sizeof(c2035)) == 0);
    assert(br.adv_rand_replayed == 1u);

    /* Returning internal CC(0x2035) MUST be swallowed! */
    const uint8_t cc2035[] = {0x04, 0x0E, 0x04, 0x01, 0x35, 0x20, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc2035, sizeof(cc2035)) == 0u);
    assert(tb376fc_bt_hci_bridge_host_rx_avail(&br) == 0u);

    /* 3. Subsequent 0x2035(hdl=2) now passes straight through because hdl=2 is created! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2035, sizeof(c2035)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == sizeof(c2035));

    /* 4. Remove set (0x203C hdl=2) clears created bit -> pipelined 0x2035 + 0x2036 + 0x2039 replays BEFORE 0x2039! */
    const uint8_t c203c[] = {0x01, 0x3C, 0x20, 0x01, 0x02};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c203c, sizeof(c203c)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == sizeof(c203c));
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2035, sizeof(c2035)) == 7u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    const uint8_t c2039[] = {0x01, 0x39, 0x20, 0x06, 0x01, 0x01, 0x02, 0x00, 0x00, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2036, sizeof(c2036)) == 0u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2039, sizeof(c2039)) == 0u);
    tn = tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tn == sizeof(c2036) + sizeof(c2035) + sizeof(c2039));
    assert(tx[1] == 0x36u && tx[sizeof(c2036) + 1u] == 0x35u && tx[sizeof(c2036) + sizeof(c2035) + 1u] == 0x39u);
    assert(br.adv_rand_replayed == 2u);
}

static void test_bt_large_acl_bidir_burst_and_classic_ssp(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);

    /* 1. Large ACL frames (1026 B, 2053 B, 4096 B) MUST pass intact TX & RX (was truncated at 1060 B in !) */
    static uint8_t acl_pkt[4101];
    static uint8_t out_buf[4101];
    const uint16_t sizes[3] = {1026u, 2053u, 4096u};
    for (unsigned s = 0u; s < 3u; ++s) {
        const uint16_t pay = sizes[s];
        const size_t tot = 5u + pay;
        acl_pkt[0] = 0x02u;
        acl_pkt[1] = 0x40u; acl_pkt[2] = 0x20u; /* handle=0x0040, PB=2 */
        acl_pkt[3] = (uint8_t)(pay & 0xFFu);
        acl_pkt[4] = (uint8_t)(pay >> 8u);
        for (uint16_t i = 0u; i < pay; ++i) {
            acl_pkt[5u + i] = (uint8_t)((i * 37u + s * 13u) & 0xFFu);
        }
        /* Split TX across 1024 B Skywalk chunks */
        for (size_t off = 0u; off < tot; off += 1024u) {
            size_t n = (tot - off > 1024u) ? 1024u : (tot - off);
            assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, acl_pkt + off, n) == 0u);
        }
        assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, out_buf, sizeof(out_buf)) == tot);
        assert(memcmp(out_buf, acl_pkt, tot) == 0);

        /* Echo back via UART RX */
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, acl_pkt, tot) == tot);
        assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, out_buf, sizeof(out_buf)) == tot);
        assert(memcmp(out_buf, acl_pkt, tot) == 0);
    }
    assert(br.acl_tx_pkts == 3u && br.acl_rx_pkts == 3u);
    assert(br.uart_tx_q.drops == 0u && br.host_rx_q.drops == 0u);

    /* 2. Sustained 128 KiB bidirectional ACL burst with uart_tx_free backpressure verification */
    uint32_t total_tx = 0u, total_rx = 0u;
    for (unsigned blk = 0u; blk < 128u; ++blk) {
        const uint16_t pay = 1020u;
        const size_t tot = 5u + pay;
        acl_pkt[0] = 0x02u; acl_pkt[1] = 0x0Bu; acl_pkt[2] = 0x20u;
        acl_pkt[3] = (uint8_t)(pay & 0xFFu); acl_pkt[4] = (uint8_t)(pay >> 8u);
        for (uint16_t i = 0u; i < pay; ++i) acl_pkt[5u + i] = (uint8_t)((blk + i) & 0xFFu);

        assert(tb376fc_bt_hci_bridge_uart_tx_free(&br) >= 4096u);
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, acl_pkt, tot) == 0u);
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, acl_pkt, tot) == tot);

        /* Drain in 64 B UART slices + 1024 B Skywalk RX chunks */
        size_t drained = 0u;
        while (drained < tot) {
            size_t got = tb376fc_bt_hci_bridge_pop_uart_tx(&br, out_buf + drained, 64u);
            assert(got > 0u);
            drained += got;
        }
        assert(memcmp(out_buf, acl_pkt, tot) == 0);
        total_tx += (uint32_t)drained;

        size_t rx_drained = 0u;
        while (rx_drained < tot) {
            size_t got = tb376fc_bt_hci_bridge_pop_host_rx(&br, out_buf + rx_drained, 1024u);
            assert(got > 0u);
            rx_drained += got;
        }
        assert(memcmp(out_buf, acl_pkt, tot) == 0);
        total_rx += (uint32_t)rx_drained;
    }
    assert(total_tx == 128u * 1025u && total_rx == 128u * 1025u);
    assert(br.uart_tx_q.drops == 0u && br.host_rx_q.drops == 0u);

    /* 3. Classic SSP Active Pairing + Encryption + NumCompletedPackets sequence */
    const uint8_t ssp_evts[] = {
        0x04, 0x03, 0x0B, 0x00, 0x0B, 0x00, 0xDC, 0x19, 0x45, 0x41, 0x5F, 0x98, 0x01, 0x00, /* Conn Complete */
        0x04, 0x31, 0x06, 0xDC, 0x19, 0x45, 0x41, 0x5F, 0x98,                               /* IO Cap Req */
        0x04, 0x33, 0x0A, 0xDC, 0x19, 0x45, 0x41, 0x5F, 0x98, 0x12, 0x34, 0x00, 0x00,       /* User Confirm Req */
        0x04, 0x36, 0x07, 0x00, 0xDC, 0x19, 0x45, 0x41, 0x5F, 0x98,                         /* SSP Complete */
        0x04, 0x18, 0x17, 0xDC, 0x19, 0x45, 0x41, 0x5F, 0x98,
            1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16, 0x05,                                   /* Link Key Notify */
        0x04, 0x08, 0x04, 0x00, 0x0B, 0x00, 0x01,                                           /* Encryption Change */
        0x04, 0x13, 0x05, 0x01, 0x0B, 0x00, 0x04, 0x00                                      /* Num Completed Pkts */
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, ssp_evts, sizeof(ssp_evts)) == sizeof(ssp_evts));
    assert(br.pair_evts == 6u && br.num_comp_evts == 1u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, out_buf, sizeof(out_buf)) == sizeof(ssp_evts));
    assert(memcmp(out_buf, ssp_evts, sizeof(ssp_evts)) == 0);
}

static unsigned g_diag_hits = 0u;
static unsigned g_diag_disconn_rsn = 0u;
static unsigned g_diag_enc_v2 = 0u;
static unsigned g_diag_cc_err = 0u;
static unsigned g_diag_vsc_unk = 0u;

static void diag_log_cb(void *ctx, const char *line) {
    (void)ctx;
    assert(line != NULL);
    assert(strlen(line) <= 220u);
    g_log_lines++;
    if (strstr(line, "[tb376fc-bt][diag]") != NULL) {
        g_diag_hits++;
        if (strstr(line, "evt=0x05") != NULL && strstr(line, "rsn=0x13") != NULL) g_diag_disconn_rsn++;
        if (strstr(line, "evt=0x59") != NULL && strstr(line, "ksz=16") != NULL) g_diag_enc_v2++;
        if (strstr(line, "CC-ERR op=0x2043 st=0x0c") != NULL) g_diag_cc_err++;
        if (strstr(line, "vsc-unk") != NULL) g_diag_vsc_unk++;
    }
}

static void test_bt_real_world_pairing_fixes_and_diag(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, diag_log_cb, NULL);
    uint8_t tx[128], rx[128];

    /* 1. Pipelined direct 0x0405 + translated 0xFE56 MUST preserve FIFO order & convert ONLY 0xFE56 CS->CC! */
    const uint8_t c0405[] = {
        0x01, 0x05, 0x04, 13u, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x18, 0xCC, 0x01, 0x00, 0x00, 0x00, 0x01
    };
    const uint8_t fe56[] = {
        0x01, 0x56, 0xFE, 15u, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x18, 0xCC, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c0405, sizeof(c0405)) == 0u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe56, sizeof(fe56)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 34u);
    const uint8_t two_cs[] = {
        0x04, 0x0F, 0x04, 0x00, 0x01, 0x05, 0x04, /* response to direct 0x0405 */
        0x04, 0x0F, 0x04, 0x04, 0x01, 0x05, 0x04  /* response to 0xFE56 (Page Timeout st=0x04) */
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, two_cs, sizeof(two_cs)) == 14u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 14u);
    /* First reply: stays 0x0F CS(0x0405, st=0x00) */
    assert(rx[1] == 0x0Fu && rx[3] == 0x00u && rx[5] == 0x05u && rx[6] == 0x04u);
    /* Second reply: converted to 0x0E CC(0xFE56, st=0x04) */
    assert(rx[8] == 0x0Eu && rx[10] == 0x01u && rx[11] == 0x56u && rx[12] == 0xFEu && rx[13] == 0x04u);

    /* 2. Pipelined direct 0x2011 + translated 0xFCE9 sub=0x62 preserve FIFO & echo subop ONLY on 0xFCE9! */
    const uint8_t c2011[] = {0x01, 0x11, 0x20, 7u, 0x00, 1, 2, 3, 4, 5, 6};
    const uint8_t fce9_62[] = {0x01, 0xE9, 0xFC, 10u, 0x62, 0x01, 6, 5, 4, 3, 2, 1, 0, 0};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2011, sizeof(c2011)) == 0u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fce9_62, sizeof(fce9_62)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 22u);
    const uint8_t two_cc[] = {
        0x04, 0x0E, 0x04, 0x01, 0x11, 0x20, 0x00,
        0x04, 0x0E, 0x04, 0x01, 0x11, 0x20, 0x00
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, two_cc, sizeof(two_cc)) == 15u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 15u);
    assert(rx[4] == 0x11u && rx[5] == 0x20u && rx[6] == 0x00u);
    assert(rx[7] == 0x04u && rx[8] == 0x0Eu && rx[9] == 0x05u && rx[11] == 0xE9u && rx[12] == 0xFCu && rx[14] == 0x62u);

    /* 3. 0x200D with Peer_Address_Type=0x03 (Random Identity) & win > iv -> sanitized 0x2043 (pat=0x01, win=iv)! */
    const uint8_t ext_scan[] = {0x01, 0x41, 0x20, 0x08, 0x00, 0x00, 0x01, 0x01, 0x60, 0x00, 0x30, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, ext_scan, sizeof(ext_scan)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    const uint8_t c200d_id[] = {
        0x01, 0x0D, 0x20, 25u,
        0x20, 0x00, 0x40, 0x00, /* scan_iv=0x20, scan_win=0x40 (win > iv!) */
        0x00, 0x03,             /* fp=0, pat=0x03 (Random Identity -> must mask to 0x01!) */
        0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF,
        0x00,                   /* own=0 public */
        0x18, 0x00, 0x28, 0x00, 0x00, 0x00, 0xC8, 0x00, 0x00, 0x00, 0x00, 0x00
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c200d_id, sizeof(c200d_id)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(tx[1] == 0x43u && tx[2] == 0x20u && tx[6] == 0x01u); /* pat masked to 0x01 */
    assert(tx[14] == 0x20u && tx[15] == 0x00u && tx[16] == 0x20u && tx[17] == 0x00u); /* win clamped to iv */
    const uint8_t cs2043[] = {0x04, 0x0F, 0x04, 0x00, 0x01, 0x43, 0x20};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs2043, sizeof(cs2043)) == 7u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u);
    assert(rx[1] == 0x0Fu && rx[5] == 0x0Du && rx[6] == 0x20u);

    /* 4. Verified pairing/audio/HFP VSCs (0xFE0A echoes handle + 4 zero B; 0xFC16/57/61/6D/7E/83/FD82 st=0x00) */
    const uint8_t fe0a[] = {0x01, 0x0A, 0xFE, 0x02, 0x0B, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe0a, sizeof(fe0a)) == 13u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 13u);
    assert(rx[4] == 0x0Au && rx[5] == 0xFEu && rx[6] == 0x00u && rx[7] == 0x0Bu && rx[8] == 0x00u);

    const uint16_t ok_vscs[] = {0xFC16u, 0xFC57u, 0xFC61u, 0xFC6Du, 0xFC7Eu, 0xFC83u, 0xFD82u};
    for (unsigned i = 0u; i < 7u; ++i) {
        uint8_t cmd[6] = {0x01u, (uint8_t)(ok_vscs[i] & 0xFFu), (uint8_t)(ok_vscs[i] >> 8u), 0x02u, 0x07u, 0x00u};
        assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cmd, sizeof(cmd)) == 7u);
        assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u);
        assert(rx[6] == 0x00u);
    }

    /* 5. Two distinct subopcodes of 0xFD23 MUST track separately & log [diag] vsc-unk! */
    const uint8_t fd23_a[] = {0x01, 0x23, 0xFD, 0x02, 0x08, 0x00};
    const uint8_t fd23_b[] = {0x01, 0x23, 0xFD, 0x02, 0x09, 0x00};
    const unsigned before_unk = g_diag_vsc_unk;
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fd23_a, sizeof(fd23_a)) == 11u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fd23_b, sizeof(fd23_b)) == 11u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(g_diag_vsc_unk == before_unk + 2u);

    /* 6. Burn 200 idle 0x2035 adv commands -> [diag] MUST STILL log Disconn reason, EncChangeV2, & CC-ERR! */
    for (unsigned i = 0u; i < 200u; ++i) {
        const uint8_t idle_adv[] = {0x01, 0x35, 0x20, 0x07, 0x01, 1, 2, 3, 4, 5, 0xC1};
        (void)tb376fc_bt_hci_bridge_feed_host_tx(&br, idle_adv, sizeof(idle_adv));
        (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    }
    const uint8_t diag_evts[] = {
        0x04, 0x59, 0x05, 0x00, 0x0B, 0x00, 0x01, 16u,          /* EncChangeV2 ksz=16 */
        0x04, 0x05, 0x04, 0x00, 0x0B, 0x00, 0x13,               /* DisconnComplete rsn=0x13 */
        0x04, 0x0E, 0x04, 0x01, 0x43, 0x20, 0x0C                /* CC-ERR op=0x2043 st=0x0C */
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, diag_evts, sizeof(diag_evts)) == sizeof(diag_evts));
    assert(g_diag_disconn_rsn >= 1u && g_diag_enc_v2 >= 1u && g_diag_cc_err >= 1u && br.hci_err_evts >= 1u);
}

static void test_bt_ble_hogp_orne_acl_fixes(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);
    uint8_t tx[128], rx[128];

    /* 1. 0x0C6D Write_LE_Host_Support: sim=1 MUST be normalized to sim=0 per BT 5.x 7.3.79 */
    const uint8_t c0c6d[] = {0x01, 0x6D, 0x0C, 0x02, 0x01, 0x01};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c0c6d, sizeof(c0c6d)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 6u);
    assert(tx[1] == 0x6Du && tx[2] == 0x0Cu && tx[4] == 0x01u && tx[5] == 0x00u);

    /* 2. 0x2001 LE_Set_Event_Mask: bit 40 (v2 0x29) cleared, bit 12 (ext adv 0x0D) forced on */
    const uint8_t c2001[] = {0x01, 0x01, 0x20, 0x08, 0xFF, 0x1F, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2001, sizeof(c2001)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 12u);
    assert((tx[5] & 0x10u) != 0u); /* bit 12 set */
    assert((tx[9] & 0x01u) == 0u); /* bit 40 cleared */

    /* 3. 0x2060 LE_Read_Buffer_Size_V2: primes 0x2002 V1 right before 0x2060 & swallows CC(0x2002) */
    const uint8_t c2060[] = {0x01, 0x60, 0x20, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2060, sizeof(c2060)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 8u);
    assert(tx[1] == 0x02u && tx[2] == 0x20u && tx[5] == 0x60u && tx[6] == 0x20u);
    const uint8_t cc2002_and_2060[] = {
        0x04, 0x0E, 0x07, 0x01, 0x02, 0x20, 0x00, 0xFB, 0x00, 0x10,
        0x04, 0x0E, 0x0A, 0x01, 0x60, 0x20, 0x00, 0xFB, 0x00, 0x10, 0xC8, 0x00, 0x04
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc2002_and_2060, sizeof(cc2002_and_2060)) == 13u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 13u);
    assert(rx[4] == 0x60u && rx[5] == 0x20u && rx[6] == 0x00u);

    /* 4. 0x2043 LE_Extended_Create_Connection: phys=0x03 (42B) -> phys=0x01 (26B), iv/to widened, ce=0 */
    uint8_t c2043[46];
    memset(c2043, 0, sizeof(c2043));
    c2043[0] = 0x01u; c2043[1] = 0x43u; c2043[2] = 0x20u; c2043[3] = 42u;
    c2043[4] = 0x00u; c2043[5] = 0x00u; c2043[6] = 0x00u; /* fp=0 own=0 pat=0 */
    c2043[13] = 0x03u; /* 1M + 2M */
    c2043[14] = 0x60u; c2043[16] = 0x30u; /* scan iv/win */
    c2043[18] = 0x08u; c2043[20] = 0x18u; /* iv=0x0008..0x0018 */
    c2043[24] = 0x48u;                    /* to=72 (720ms) */
    c2043[26] = 0x02u; c2043[28] = 0x0Cu; /* ce=0x0002..0x000C */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(tx[3] == 26u && tx[13] == 0x01u); /* trimmed to 1M PHY */
    assert(tx[14] == 0x60u && tx[15] == 0x00u && tx[16] == 0x20u && tx[17] == 0x00u); /* foreground burst (idle): 60ms/20ms */
    assert(tx[18] == 0x08u && tx[19] == 0x00u && tx[20] == 0x0Cu && tx[21] == 0x00u); /* mouse-friendly 10..15ms (>=67 Hz) */
    assert(tx[24] == 0x90u && tx[25] == 0x01u); /* widened timeout 4000ms */
    assert(tx[26] == 0x00u && tx[27] == 0x00u && tx[28] == 0x00u && tx[29] == 0x00u); /* ce=0 */
    const uint8_t cs2043_init[] = {0x04, 0x0F, 0x04, 0x00, 0x01, 0x43, 0x20};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs2043_init, sizeof(cs2043_init)) == 7u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    /* 4b. 0x2031 LE_Set_Default_PHY(0, 2M, 2M) MUST pass verbatim so Orne auto-triggers 2M PHY
     *     (le_sub=0x0C) for BLE 5.0 mice (e.g. ROG HARPE MINI) whose GATT startup awaits le_sub=0x0C! */
    const uint8_t c2031[] = {0x01, 0x31, 0x20, 0x03, 0x00, 0x02, 0x02};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2031, sizeof(c2031)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 7u);
    assert(tx[1] == 0x31u && tx[2] == 0x20u && tx[5] == 0x02u && tx[6] == 0x02u);

    /* 5. Active LE handle (le_sub=0x0A hdl=0x0002) normalizes ACL TX PB=2->0, leaving Classic hdl=0x000B PB=2 intact,
     *    AND defers any concurrent 2nd 0x2043 until hdl=0x0002 finishes establishing! */
    uint8_t enh_cc[34];
    memset(enh_cc, 0, sizeof(enh_cc));
    enh_cc[0] = 0x04u; enh_cc[1] = 0x3Eu; enh_cc[2] = 31u; enh_cc[3] = 0x0Au;
    enh_cc[4] = 0x00u; enh_cc[5] = 0x02u; enh_cc[6] = 0x00u; /* hdl=0x0002 */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc, sizeof(enh_cc)) == sizeof(enh_cc));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    /* 5b. Concurrent 2nd 0x2043 while hdl=0x0002 is establishing: deferred (no UART TX yet), immediate CS(0x00)! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 7u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u);
    assert(rx[1] == 0x0Fu && rx[3] == 0x00u && rx[5] == 0x43u && rx[6] == 0x20u);

    /* 5c. 0x200E cancel while deferred: synthetic CC(0x200E,0) + le_sub=0x0A(st=0x02), zero UART TX! */
    const uint8_t c200e[] = {0x01, 0x0E, 0x20, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c200e, sizeof(c200e)) == 41u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 41u);
    assert(rx[1] == 0x0Eu && rx[4] == 0x0Eu && rx[5] == 0x20u && rx[6] == 0x00u);
    assert(rx[7] == 0x04u && rx[8] == 0x3Eu && rx[10] == 0x0Au && rx[11] == 0x02u);

    /* 5d. Re-defer 0x2043, then deliver evt=0x0C on hdl=0x0002 -> deferred 0x2043 flushes to UART & CS swallowed! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 7u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 0u);
    const uint8_t evt0c[] = {0x04, 0x0C, 0x08, 0x00, 0x02, 0x00, 0x0A, 0x59, 0x00, 0x01, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt0c, sizeof(evt0c)) == sizeof(evt0c));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(tx[1] == 0x43u && tx[2] == 0x20u && tx[14] == 0x80u && tx[15] == 0x00u && tx[16] == 0x20u); /* foreground burst w/ active LE conn: 80ms/20ms */
    const uint8_t cs2043[] = {0x04, 0x0F, 0x04, 0x00, 0x01, 0x43, 0x20};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs2043, sizeof(cs2043)) == 0u); /* swallowed! */

    const uint8_t le_acl[] = {0x02, 0x02, 0x20, 0x07, 0x00, 0x03, 0x00, 0x04, 0x00, 0x02, 0x05, 0x02};
    const uint8_t br_acl[] = {0x02, 0x0B, 0x20, 0x07, 0x00, 0x03, 0x00, 0x01, 0x00, 0x0A, 0x01, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, le_acl, sizeof(le_acl)) == 0u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, br_acl, sizeof(br_acl)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 24u);
    assert(tx[1] == 0x02u && tx[2] == 0x00u); /* LE PB=2 -> PB=0 */
    assert(tx[13] == 0x0Bu && tx[14] == 0x20u); /* Classic PB=2 untouched */
}

static void test_bt_smp_public_own_addr_bridge(void) {
    /* 1. Official Bluetooth 5.4 Core Spec Vol 3 Part H Appendix D.1 (c1) & D.2 (s1) test vectors */
    const uint8_t k0[16] = {0};
    /* r = 0x5783D52156AD6F0E6388274EC6702EE0 (MSB..LSB) -> LSB-first wire order: */
    const uint8_t d1_r[16] = {
        0xE0,0x2E,0x70,0xC6,0x4E,0x27,0x88,0x63,0x0E,0x6F,0xAD,0x56,0x21,0xD5,0x83,0x57
    };
    const uint8_t d1_preq[7] = {0x01,0x01,0x00,0x00,0x10,0x07,0x07};
    const uint8_t d1_pres[7] = {0x02,0x03,0x00,0x00,0x08,0x00,0x05};
    const uint8_t d1_ia[6]   = {0xA6,0xA5,0xA4,0xA3,0xA2,0xA1};
    const uint8_t d1_ra[6]   = {0xB6,0xB5,0xB4,0xB3,0xB2,0xB1};
    const uint8_t d1_exp[16] = {
        0x86,0x3B,0xF1,0xBE,0xC5,0x4D,0xA7,0xD2,0xEA,0x88,0x89,0x87,0xEF,0x3F,0x1E,0x1E
    };
    uint8_t c1_out[16];
    tb376fc_bt_smp_c1(k0, d1_r, d1_preq, d1_pres, 1u, d1_ia, 0u, d1_ra, c1_out);
    assert(memcmp(c1_out, d1_exp, 16u) == 0);

    /* Appendix D.2 s1: r1=0x000F..1122334455667788, r2=0x0102..99AABBCCDDEEFF00 -> 0x9A1FE1F0..62 */
    const uint8_t d2_r1[16] = {
        0x88,0x77,0x66,0x55,0x44,0x33,0x22,0x11,0x09,0x0A,0x0B,0x0C,0x0D,0x0E,0x0F,0x00
    };
    const uint8_t d2_r2[16] = {
        0x00,0xFF,0xEE,0xDD,0xCC,0xBB,0xAA,0x99,0x08,0x07,0x06,0x05,0x04,0x03,0x02,0x01
    };
    const uint8_t d2_exp[16] = {
        0x62,0xA0,0x6D,0x79,0xAE,0x16,0x42,0x5B,0x9B,0xF4,0xB0,0xE8,0xF0,0xE1,0x1F,0x9A
    };
    uint8_t s1_out[16];
    tb376fc_bt_smp_s1(k0, d2_r1, d2_r2, s1_out);
    assert(memcmp(s1_out, d2_exp, 16u) == 0);

    /* 2. End-to-end MCHOSE K7 ULTRA Legacy Just-Works pairing with bluetoothd RPA <-> Air Public BD_ADDR */
    static Tb376fcBtHciBridge br;
    const uint8_t pub_bd[6]   = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02}; /* LAA test public BD_ADDR */
    const uint8_t bt_rpa[6]   = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66}; /* synthetic test RPA */
    const uint8_t mouse_bd[6] = {0x76, 0x12, 0x34, 0x56, 0x58, 0xFF}; /* ff:58..76 (Static Random) */
    tb376fc_bt_diag_flags = 0u;
    tb376fc_bt_hci_bridge_init(&br, pub_bd, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);
    uint8_t tx[128], rx[128];

    /* 2a. bluetoothd sends 0x2005 RPA -> cached in bt_rand_addr */
    uint8_t c2005[10] = {0x01, 0x05, 0x20, 0x06};
    memcpy(c2005 + 4u, bt_rpa, 6u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2005, sizeof(c2005)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 10u);
    assert(br.bt_rand_addr_valid == 1u && memcmp(br.bt_rand_addr, bt_rpa, 6u) == 0);

    /* 2b. bluetoothd sends 0x2043(own=1) -> rewritten to own=0 (Public) on wire! */
    uint8_t c2043[46];
    memset(c2043, 0, sizeof(c2043));
    c2043[0] = 0x01u; c2043[1] = 0x43u; c2043[2] = 0x20u; c2043[3] = 42u;
    c2043[4] = 0x01u; c2043[5] = 0x01u; c2043[13] = 0x03u;
    c2043[14] = 0x30u; c2043[16] = 0x30u; c2043[18] = 0x08u; c2043[20] = 0x18u; c2043[24] = 0x48u;
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(tx[5] == 0x00u); /* own=0 Public BD_ADDR on air! */
    assert(br.init_own_forced_public == 1u);

    /* 2c. Mouse connects: le_sub=0x0A hdl=0x000E role=0 pat=1 bd=ff:58..76 */
    uint8_t enh_cc[34];
    memset(enh_cc, 0, sizeof(enh_cc));
    enh_cc[0] = 0x04u; enh_cc[1] = 0x3Eu; enh_cc[2] = 31u; enh_cc[3] = 0x0Au;
    enh_cc[4] = 0x00u; enh_cc[5] = 0x0Eu; enh_cc[6] = 0x00u;
    enh_cc[7] = 0x00u; enh_cc[8] = 0x01u;
    memcpy(enh_cc + 9u, mouse_bd, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc, sizeof(enh_cc)) == sizeof(enh_cc));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    /* 2d. bluetoothd sends 0x01 Pairing Request (SC=1, CT2=1, LinkKey=1) -> air gets SC=0/CT2=0/LinkKey=0 */
    const uint8_t preq_bt[7]  = {0x01, 0x04, 0x00, 0x2D, 0x10, 0x0B, 0x0B};
    const uint8_t preq_air[7] = {0x01, 0x04, 0x00, 0x05, 0x10, 0x03, 0x03};
    uint8_t acl_preq[16] = {0x02, 0x0E, 0x00, 11, 0, 7, 0, 6, 0};
    memcpy(acl_preq + 9u, preq_bt, 7u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, acl_preq, sizeof(acl_preq)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 16u);
    assert(memcmp(tx + 9u, preq_air, 7u) == 0);

    /* 2e. Mouse replies 0x02 Pairing Response (IO=0x03 NoInputNoOutput, Legacy SC=0) */
    const uint8_t pres[7] = {0x02, 0x03, 0x00, 0x01, 0x10, 0x03, 0x03};
    uint8_t acl_pres[16] = {0x02, 0x0E, 0x20, 11, 0, 7, 0, 6, 0};
    memcpy(acl_pres + 9u, pres, 7u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, acl_pres, sizeof(acl_pres)) == 16u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 16u);

    /* 2f. bluetoothd sends 0x03 Mconfirm_bt -> bridge emits Mconfirm_air */
    const uint8_t mrand_bt[16] = {
        0x56,0x78,0x66,0x0B,0xAA,0x32,0x62,0x0F,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88
    };
    uint8_t mconfirm_bt[16];
    tb376fc_bt_smp_c1(k0, mrand_bt, preq_bt, pres, 1u, bt_rpa, 1u, mouse_bd, mconfirm_bt);
    uint8_t acl_mc[26] = {0x02, 0x0E, 0x00, 21, 0, 17, 0, 6, 0, 0x03};
    memcpy(acl_mc + 10u, mconfirm_bt, 16u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, acl_mc, sizeof(acl_mc)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 26u);
    assert(tx[9] == 0x03u);
    uint8_t mconfirm_air[16];
    memcpy(mconfirm_air, tx + 10u, 16u);

    /* 2g. Mouse sends 0x03 Sconfirm_air -> bridge holds it and immediately injects TX 0x04 Mrand_air! */
    const uint8_t srand_mouse[16] = {
        0x99,0x88,0x77,0x66,0x55,0x44,0x33,0x22,0x10,0x20,0x30,0x40,0x50,0x60,0x70,0x80
    };
    uint8_t sconfirm_air[16];
    tb376fc_bt_smp_c1(k0, srand_mouse, preq_air, pres, 0u, pub_bd, 1u, mouse_bd, sconfirm_air);
    uint8_t acl_sc[26] = {0x02, 0x0E, 0x20, 21, 0, 17, 0, 6, 0, 0x03};
    memcpy(acl_sc + 10u, sconfirm_air, 16u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, acl_sc, sizeof(acl_sc)) == 0u); /* held! */
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 26u);
    assert(tx[9] == 0x04u); /* Mrand_air sent to mouse! */
    uint8_t mrand_air[16];
    memcpy(mrand_air, tx + 10u, 16u);

    /* Mouse independently verifies Mconfirm_air == c1(0, Mrand_air, preq_air, pres, 0, pub_bd, 1, mouse_bd)! */
    uint8_t mouse_check_mc[16];
    tb376fc_bt_smp_c1(k0, mrand_air, preq_air, pres, 0u, pub_bd, 1u, mouse_bd, mouse_check_mc);
    assert(memcmp(mouse_check_mc, mconfirm_air, 16u) == 0);

    /* 2h. Mouse sends 0x04 Srand -> bridge verifies Sconfirm_air & delivers Sconfirm_bt to bluetoothd! */
    uint8_t acl_sr[26] = {0x02, 0x0E, 0x20, 21, 0, 17, 0, 6, 0, 0x04};
    memcpy(acl_sr + 10u, srand_mouse, 16u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, acl_sr, sizeof(acl_sr)) == 26u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 26u);
    assert(rx[9] == 0x03u); /* Sconfirm_bt */
    uint8_t sconfirm_bt_got[16];
    memcpy(sconfirm_bt_got, rx + 10u, 16u);

    /* 2i. bluetoothd sends 0x04 Mrand_bt -> NOT forwarded to air; bridge emits NOCP(1) + 0x04 Srand! */
    uint8_t acl_mr[26] = {0x02, 0x0E, 0x00, 21, 0, 17, 0, 6, 0, 0x04};
    memcpy(acl_mr + 10u, mrand_bt, 16u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, acl_mr, sizeof(acl_mr)) == 34u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 34u);
    assert(rx[0] == 0x04u && rx[1] == 0x13u && rx[4] == 0x0Eu && rx[6] == 1u); /* synthetic NOCP */
    assert(rx[8] == 0x02u && rx[17] == 0x04u && memcmp(rx + 18u, srand_mouse, 16u) == 0);

    /* bluetoothd independently verifies Sconfirm_bt == c1(0, Srand, preq_bt, pres, 1, bt_rpa, 1, mouse_bd)! */
    uint8_t bt_check_sc[16];
    tb376fc_bt_smp_c1(k0, srand_mouse, preq_bt, pres, 1u, bt_rpa, 1u, mouse_bd, bt_check_sc);
    assert(memcmp(bt_check_sc, sconfirm_bt_got, 16u) == 0);

    /* 2j. bluetoothd sends 0x2019(rand=0, ediv=0, STK_bt) -> bridge replaces with exact STK_air! */
    uint8_t stk_bt[16], stk_air_exp[16];
    tb376fc_bt_smp_s1(k0, srand_mouse, mrand_bt, stk_bt);
    tb376fc_bt_smp_s1(k0, srand_mouse, mrand_air, stk_air_exp);
    uint8_t c2019[32];
    memset(c2019, 0, sizeof(c2019));
    c2019[0] = 0x01u; c2019[1] = 0x19u; c2019[2] = 0x20u; c2019[3] = 28u;
    c2019[4] = 0x0Eu; c2019[5] = 0x00u; /* hdl=0x000E, rand=0, ediv=0 */
    memcpy(c2019 + 16u, stk_bt, 16u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2019, sizeof(c2019)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 32u);
    assert(memcmp(tx + 16u, stk_air_exp, 16u) == 0);

    /* 2k. Controller NOCP(hdl=0x000E, count=1) for bridge-injected Mrand_air is cleanly swallowed! */
    const uint8_t air_nocp[8] = {0x04, 0x13, 0x05, 0x01, 0x0E, 0x00, 0x01, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, air_nocp, sizeof(air_nocp)) == 0u);
    /* Next NOCP passes through normally */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, air_nocp, sizeof(air_nocp)) == 8u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 8u);

    /* 2l. Periodic RPA rotation 0x2005 CC st=0x0C is masked to st=0x00 while Public bridge active */
    const uint8_t cc2005_0c[7] = {0x04, 0x0E, 0x04, 0x01, 0x05, 0x20, 0x0C};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc2005_0c, sizeof(cc2005_0c)) == 7u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u);
    assert(rx[6] == 0x00u);

    /* 2m. ROG HARPE MINI auto-PHY unblock: le_sub=0x04 (feat=0x4125: EDL+2M) without prior le_sub=0x0C
     *     MUST auto-inject 0x2032 LE_Set_PHY(hdl=0x000E, 2M/2M) & swallow CS(0x2032)! */
    const uint8_t le_rf_rog[15] = {
        0x04, 0x3E, 12u, 0x04, 0x00, 0x0E, 0x00, 0x25, 0x41, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, le_rf_rog, sizeof(le_rf_rog)) == sizeof(le_rf_rog));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 11u);
    assert(tx[0] == 0x01u && tx[1] == 0x32u && tx[2] == 0x20u && tx[3] == 7u);
    assert(tx[4] == 0x0Eu && tx[5] == 0x00u && tx[6] == 0x00u && tx[7] == 0x02u && tx[8] == 0x02u);
    const uint8_t cs2032[7] = {0x04, 0x0F, 0x04, 0x00, 0x01, 0x32, 0x20};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs2032, sizeof(cs2032)) == 0u); /* swallowed! */
}

static unsigned g_a1_conn_upd_tx_logs = 0u;
static unsigned g_a1_conn_upd_evt_logs = 0u;
static unsigned g_a3_rpa_cache_logs = 0u;
static unsigned g_a3_rpa_fallback_logs = 0u;

static void bt_diag_log_cb(void *ctx, const char *line) {
    (void)ctx;
    assert(line != NULL);
    assert(strlen(line) <= 220u);
    g_log_lines++;
    if (strstr(line, "tx op=0x2013") != NULL && strstr(line, "iv=0006..0009") != NULL) {
        g_a1_conn_upd_tx_logs++;
    }
    if (strstr(line, "le_sub=0x03") != NULL && strstr(line, "iv=0006") != NULL) {
        g_a1_conn_upd_evt_logs++;
    }
    if (strstr(line, "cache rpa-fallback") != NULL) {
        g_a3_rpa_cache_logs++;
    }
    if (strstr(line, "0x2043 rpa-fallback own=1") != NULL) {
        g_a3_rpa_fallback_logs++;
    }
}

static uint16_t test_rd_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void test_wr_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void test_bt_a1_ble_hid_mouse_interval_and_conn_update_diag(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    uint8_t tx[128], rx[128];
    tb376fc_bt_diag_flags = 0u;
    g_a1_conn_upd_tx_logs = 0u;
    g_a1_conn_upd_evt_logs = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, bt_diag_log_cb, NULL);

    /* 1. 0x2043 mouse-class 7.5 ms (0x0006..0x0006) preserved; sto=0x0100 raised to >=0x0190 (4s);
     *    foreground connect burst (0x0030/0x0030) gets responsive 0x0040/0x0020 (40ms/20ms) when idle. */
    uint8_t c2043[46];
    memset(c2043, 0, sizeof(c2043));
    c2043[0] = 0x01u; test_wr_le16(c2043 + 1u, 0x2043u); c2043[3] = 42u;
    c2043[4] = 0x00u; c2043[5] = 0x00u; c2043[6] = 0x01u; c2043[13] = 0x03u;
    test_wr_le16(c2043 + 14u, 0x0030u); test_wr_le16(c2043 + 16u, 0x0030u); /* scan iv/win */
    test_wr_le16(c2043 + 18u, 0x0006u); test_wr_le16(c2043 + 20u, 0x0006u); /* 7.5ms */
    test_wr_le16(c2043 + 22u, 0x0000u); test_wr_le16(c2043 + 24u, 0x0100u); /* lat=0, sto=2.56s */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(test_rd_le16(tx + 14u) == 0x0040u && test_rd_le16(tx + 16u) == 0x0020u); /* fg burst 50% */
    assert(test_rd_le16(tx + 18u) == 0x0006u && test_rd_le16(tx + 20u) == 0x0006u); /* 7.5ms preserved */
    assert(test_rd_le16(tx + 22u) == 0x0000u && test_rd_le16(tx + 24u) == 0x0190u); /* sto >= 4s */

    /* 2. Apple bluetoothd default 0x0008..0x0018 (10..30ms) -> 0x0008..0x000C (10..15ms, >=67Hz) */
    test_wr_le16(c2043 + 18u, 0x0008u); test_wr_le16(c2043 + 20u, 0x0018u);
    test_wr_le16(c2043 + 22u, 20u);     test_wr_le16(c2043 + 24u, 72u); /* excessive lat=20, short sto */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(test_rd_le16(tx + 18u) == 0x0008u && test_rd_le16(tx + 20u) == 0x000Cu);
    assert(test_rd_le16(tx + 22u) == 4u && test_rd_le16(tx + 24u) == 0x0190u);

    /* 3. Non-interactive peripheral iv=0x0018..0x0028 (30..50ms) -> preserved untouched, sto >= 4s */
    test_wr_le16(c2043 + 18u, 0x0018u); test_wr_le16(c2043 + 20u, 0x0028u);
    test_wr_le16(c2043 + 22u, 0u);      test_wr_le16(c2043 + 24u, 0x0200u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(test_rd_le16(tx + 18u) == 0x0018u && test_rd_le16(tx + 20u) == 0x0028u);
    assert(test_rd_le16(tx + 24u) == 0x0200u);

    /* 4. Sub-spec iv=0x0002..0x0004 raised to BT Spec min 0x0006..0x0006 */
    test_wr_le16(c2043 + 18u, 0x0002u); test_wr_le16(c2043 + 20u, 0x0004u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(test_rd_le16(tx + 18u) == 0x0006u && test_rd_le16(tx + 20u) == 0x0006u);

    /* 5. dflags & 0x02 fallback still widens to 0x0024..0x0030 (45..60ms) */
    tb376fc_bt_diag_flags = 0x02u;
    test_wr_le16(c2043 + 18u, 0x0006u); test_wr_le16(c2043 + 20u, 0x000Cu);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(test_rd_le16(tx + 18u) == 0x0024u && test_rd_le16(tx + 20u) == 0x0030u);
    tb376fc_bt_diag_flags = 0u;

    /* 6. Legacy 0x200D -> 0x2043 preserves 7.5..15ms, caps lat<=4, sto>=0x0190 */
    const uint8_t c200d[] = {
        0x01, 0x0D, 0x20, 25u,
        0x60, 0x00, 0x30, 0x00, 0x00, 0x01, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x00,
        0x06, 0x00, 0x18, 0x00, 0x0C, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c200d, sizeof(c200d)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(test_rd_le16(tx + 1u) == 0x2043u);
    assert(test_rd_le16(tx + 18u) == 0x0006u && test_rd_le16(tx + 20u) == 0x000Cu);
    assert(test_rd_le16(tx + 22u) == 4u && test_rd_le16(tx + 24u) == 0x0190u);

    /* 7. 0x2013 LE_Connection_Update + 0x2020 pass through verbatim & emit diag trace;
     *    LE_Connection_Update_Complete (subevent 0x03) passes verbatim & logs negotiated iv! */
    const uint8_t c2013[] = {
        0x01, 0x13, 0x20, 14u,
        0x0E, 0x00, 0x06, 0x00, 0x09, 0x00, 0x00, 0x00, 0x90, 0x01, 0x00, 0x00, 0x00, 0x00
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2013, sizeof(c2013)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == sizeof(c2013));
    assert(memcmp(tx, c2013, sizeof(c2013)) == 0);
    assert(g_a1_conn_upd_tx_logs == 1u);

    const uint8_t evt_cu[] = {
        0x04, 0x3E, 10u, 0x03, 0x00, 0x0E, 0x00, 0x06, 0x00, 0x00, 0x00, 0x90, 0x01
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt_cu, sizeof(evt_cu)) == sizeof(evt_cu));
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == sizeof(evt_cu));
    assert(memcmp(rx, evt_cu, sizeof(evt_cu)) == 0);
    assert(g_a1_conn_upd_evt_logs == 1u);
}

static void test_bt_a2_foreground_active_scan_and_fe29_live_reapply(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t bd[6] = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    uint8_t tx[128], rx[128];
    tb376fc_bt_diag_flags = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);

    /* Seed 0x2005 random addr */
    const uint8_t c2005[10] = {0x01, 0x05, 0x20, 6u, 0x11, 0x22, 0x33, 0x44, 0x55, 0xC6};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2005, sizeof(c2005)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 10u);

    const uint8_t fe37_act[16] = {
        0x01, 0x37, 0xFE, 12u,
        0x01, 0x00, 0x01, 0x02, 0x01,             /* own=1, fp=0, phy=1, flags=2, core=Main(1) */
        0x01, 0x40, 0x00, 0x30, 0x00, 0x00, 0x00  /* Active(1), iv=0x0040, win=0x0030 */
    };
    const uint8_t fe29_fg[13]  = {0x01, 0x29, 0xFE, 9u, 0x01, 0x02, 0x01, 0x00, 0x01, 0, 0, 0, 0};
    const uint8_t fe29_bg[13]  = {0x01, 0x29, 0xFE, 9u, 0x41, 0x02, 0x01, 0x00, 0x01, 0, 0, 0, 0};
    const uint8_t fe29_off[13] = {0x01, 0x29, 0xFE, 9u, 0x00, 0x02, 0x01, 0x00, 0x03, 0, 0, 0, 0};
    const uint8_t cc_41[7]     = {0x04, 0x0E, 4u, 1u, 0x41, 0x20, 0x00};
    const uint8_t cc_42[7]     = {0x04, 0x0E, 4u, 1u, 0x42, 0x20, 0x00};
    const uint8_t cc_reconf[21] = {
        0x04, 0x0E, 4u, 1u, 0x42, 0x20, 0x00,
        0x04, 0x0E, 4u, 1u, 0x41, 0x20, 0x00,
        0x04, 0x0E, 4u, 1u, 0x42, 0x20, 0x00
    };

    /* 1. Foreground 0xFE37(active, 0x0040/0x0030) -> 0x2041(Active=1, iv=0x0140, win=0x0010, exact 5.0% <= 5%) */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe37_act, sizeof(fe37_act)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 12u);
    assert(test_rd_le16(tx + 1u) == 0x2041u && tx[7] == 0x01u); /* Active preserved! */
    assert(test_rd_le16(tx + 8u) == 0x0140u && test_rd_le16(tx + 10u) == 0x0010u);
    assert((uint32_t)test_rd_le16(tx + 10u) * 20u <= (uint32_t)test_rd_le16(tx + 8u)); /* <= 5.0% */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_41, sizeof(cc_41)) == 7u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u && test_rd_le16(rx + 4u) == 0xFE37u);

    /* 2. Start foreground scan (0xFE29 raw=0x01) -> 0x2042(1) directly */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_fg, sizeof(fe29_fg)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 10u);
    assert(test_rd_le16(tx + 1u) == 0x2042u && tx[4] == 0x01u);
    assert(br.le_scan_active == 1u && br.le_scan_last_type == 1u &&
           br.le_scan_last_iv == 0x0140u && br.le_scan_last_win == 0x0010u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_42, sizeof(cc_42)) == 7u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u && test_rd_le16(rx + 4u) == 0xFE29u);

    /* 3. Live toggle foreground -> background (0xFE29 raw=0x41) while ALREADY scanning:
     *    MUST emit atomic 0x2042(0) -> 0x2041(Passive=0, 0x01E0/0x0010 = 3.3% <= 5%) -> 0x2042(1)! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_bg, sizeof(fe29_bg)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 32u);
    assert(test_rd_le16(tx + 1u) == 0x2042u && tx[4] == 0x00u);
    assert(test_rd_le16(tx + 11u) == 0x2041u && tx[17] == 0x00u); /* strictly PASSIVE in background! */
    assert(test_rd_le16(tx + 18u) == 0x01E0u && test_rd_le16(tx + 20u) == 0x0010u);
    assert((uint32_t)test_rd_le16(tx + 20u) * 20u <= (uint32_t)test_rd_le16(tx + 18u)); /* <= 5.0% */
    assert(test_rd_le16(tx + 23u) == 0x2042u && tx[26] == 0x01u);
    assert(br.le_scan_last_type == 0u && br.le_scan_last_iv == 0x01E0u && br.le_scan_last_win == 0x0010u);
    /* First two CCs swallowed, third remapped to 0xFE29! */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_reconf, sizeof(cc_reconf)) == 7u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u &&
           test_rd_le16(rx + 4u) == 0xFE29u && rx[6] == 0x00u);

    /* 4. Live toggle background -> foreground (0xFE29 raw=0x01) WITHOUT a new 0xFE37:
     *    MUST immediately re-apply Active 0x0140/0x0010 (5.0% <= 5%) via 0x2042(0)->0x2041->0x2042(1)! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_fg, sizeof(fe29_fg)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 32u);
    assert(test_rd_le16(tx + 1u) == 0x2042u && tx[4] == 0x00u);
    assert(test_rd_le16(tx + 11u) == 0x2041u && tx[17] == 0x01u); /* Active restored immediately! */
    assert(test_rd_le16(tx + 18u) == 0x0140u && test_rd_le16(tx + 20u) == 0x0010u);
    assert((uint32_t)test_rd_le16(tx + 20u) * 20u <= (uint32_t)test_rd_le16(tx + 18u)); /* <= 5.0% */
    assert(test_rd_le16(tx + 23u) == 0x2042u && tx[26] == 0x01u);
    assert(br.le_scan_last_type == 1u && br.le_scan_last_iv == 0x0140u && br.le_scan_last_win == 0x0010u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_reconf, sizeof(cc_reconf)) == 7u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u &&
           test_rd_le16(rx + 4u) == 0xFE29u && rx[6] == 0x00u);

    /* 5. Stop -> background start (0xFE29 raw=0x41) tightens BEFORE 0x2042(1), then stop -> foreground
     *    start (0xFE29 raw=0x01) restores Active 0x0140/0x0010 BEFORE 0x2042(1)! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_off, sizeof(fe29_off)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 10u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_42, sizeof(cc_42)) == 7u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_bg, sizeof(fe29_bg)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 22u);
    assert(test_rd_le16(tx + 1u) == 0x2041u && tx[7] == 0x00u &&
           test_rd_le16(tx + 8u) == 0x01E0u && test_rd_le16(tx + 10u) == 0x0010u);
    assert(test_rd_le16(tx + 13u) == 0x2042u && tx[16] == 0x01u);
    const uint8_t cc_41_42[14] = {
        0x04, 0x0E, 4u, 1u, 0x41, 0x20, 0x00,
        0x04, 0x0E, 4u, 1u, 0x42, 0x20, 0x00
    };
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_41_42, sizeof(cc_41_42)) == 7u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    /* 6. Host-requested PASSIVE 0xFE37 stays PASSIVE even in foreground (respects host intent!) */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_off, sizeof(fe29_off)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_42, sizeof(cc_42)) == 7u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    const uint8_t fe37_pasv[16] = {
        0x01, 0x37, 0xFE, 12u,
        0x01, 0x00, 0x01, 0x02, 0x01,
        0x00, 0x20, 0x00, 0x20, 0x00, 0x00, 0x00 /* Passive(0), aggressive 0x0020/0x0020 */
    };
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe37_pasv, sizeof(fe37_pasv)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 12u);
    assert(test_rd_le16(tx + 1u) == 0x2041u && tx[7] == 0x00u); /* stayed Passive */
    assert(test_rd_le16(tx + 8u) == 0x0140u && test_rd_le16(tx + 10u) == 0x0010u);
    assert((uint32_t)test_rd_le16(tx + 10u) * 20u <= (uint32_t)test_rd_le16(tx + 8u)); /* <= 5.0% */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_41, sizeof(cc_41)) == 7u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    /* 7. Toggle during le_scan_paused_for_est cleanly applies updated scan params on link established */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe37_act, sizeof(fe37_act)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    (void)tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_41, sizeof(cc_41));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_bg, sizeof(fe29_bg)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    (void)tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_41_42, sizeof(cc_41_42));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(br.le_scan_active == 1u && br.le_scan_last_type == 0u && br.le_scan_last_iv == 0x01E0u);

    uint8_t enh_cc[34];
    memset(enh_cc, 0, sizeof(enh_cc));
    enh_cc[0] = 0x04u; enh_cc[1] = 0x3Eu; enh_cc[2] = 31u; enh_cc[3] = 0x0Au;
    enh_cc[5] = 0x05u; /* hdl=0x0005 -> pauses scan */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc, sizeof(enh_cc)) == sizeof(enh_cc));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 10u && tx[4] == 0x00u);
    assert(br.le_scan_paused_for_est == 1u);
    /* While paused, host switches to foreground 0xFE29(raw=0x01) */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fe29_fg, sizeof(fe29_fg)) == 7u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    /* Establishment finishes (evt 0x0C) -> emits swallowed 0x2041(Active 0x0140/0x0010) + 0x2042(1)! */
    const uint8_t evt0c[11] = {0x04, 0x0C, 8u, 0x00, 0x05, 0x00, 0x0A, 0x59, 0x00, 0x01, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt0c, sizeof(evt0c)) == sizeof(evt0c));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 22u);
    assert(test_rd_le16(tx + 1u) == 0x2041u && tx[7] == 0x01u &&
           test_rd_le16(tx + 8u) == 0x0140u && test_rd_le16(tx + 10u) == 0x0010u);
    assert(test_rd_le16(tx + 13u) == 0x2042u && tx[16] == 0x01u);
    /* Swallow internal CCs (pause 0x2042 + reparam 0x2041 + resume 0x2042) */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_reconf, sizeof(cc_reconf)) == 0u);
}

static void helper_send_2043_direct(
    Tb376fcBtHciBridge *br,
    const uint8_t peer_bd[6],
    uint8_t *out_own) {
    uint8_t c2043[30], tx[64];
    memset(c2043, 0, sizeof(c2043));
    c2043[0] = 0x01u; test_wr_le16(c2043 + 1u, 0x2043u); c2043[3] = 26u;
    c2043[4] = 0x00u; /* fp=0 direct */
    c2043[5] = 0x01u; /* own=1 RPA requested by bluetoothd */
    c2043[6] = 0x01u; /* pat=1 random */
    memcpy(c2043 + 7u, peer_bd, 6u);
    c2043[13] = 0x01u;
    test_wr_le16(c2043 + 14u, 0x0140u); test_wr_le16(c2043 + 16u, 0x0010u);
    test_wr_le16(c2043 + 18u, 0x0008u); test_wr_le16(c2043 + 20u, 0x000Cu);
    test_wr_le16(c2043 + 24u, 0x0190u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(br, c2043, sizeof(c2043)) == 0u);
    size_t tn = tb376fc_bt_hci_bridge_pop_uart_tx(br, tx, sizeof(tx));
    assert(tn == 30u && test_rd_le16(tx + 1u) == 0x2043u);
    *out_own = tx[5];
    const uint8_t cs[7] = {0x04, 0x0F, 4u, 0x00, 0x01, 0x43, 0x20};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, cs, sizeof(cs)) == 7u);
    uint8_t rx[64];
    (void)tb376fc_bt_hci_bridge_pop_host_rx(br, rx, sizeof(rx));
}

static void helper_fail_passkey_smp_on_pub(
    Tb376fcBtHciBridge *br,
    uint16_t hdl,
    const uint8_t peer_bd[6],
    uint8_t fail_reason,
    int tx_side,
    int send_pres,
    uint8_t pres_io) {
    uint8_t tx[64], rx[64];
    /* Connect on own=0 */
    uint8_t own_sent = 0xFFu;
    helper_send_2043_direct(br, peer_bd, &own_sent);
    assert(own_sent == 0x00u && br->init_own_forced_public == 1u);

    /* Enhanced Conn Complete (hdl, role=0, pat=1, peer_bd) */
    uint8_t enh_cc[34];
    memset(enh_cc, 0, sizeof(enh_cc));
    enh_cc[0] = 0x04u; enh_cc[1] = 0x3Eu; enh_cc[2] = 31u; enh_cc[3] = 0x0Au;
    enh_cc[4] = 0x00u; test_wr_le16(enh_cc + 5u, hdl);
    enh_cc[7] = 0x00u; enh_cc[8] = 0x01u;
    memcpy(enh_cc + 9u, peer_bd, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, enh_cc, sizeof(enh_cc)) == sizeof(enh_cc));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(br, rx, sizeof(rx));
    /* Finish establishment via evt 0x0C so next 0x2043 isn't deferred */
    uint8_t evt0c[11] = {0x04, 0x0C, 8u, 0x00, 0, 0, 0x0A, 0x59, 0x00, 0x01, 0x00};
    test_wr_le16(evt0c + 4u, hdl);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, evt0c, sizeof(evt0c)) == sizeof(evt0c));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(br, rx, sizeof(rx));

    /* TX SMP 0x01 Pairing Request (IO=0x04 KeyboardDisplay, auth=0x2D SC+CT2+MITM+Bond) */
    uint8_t acl_preq[16] = {0x02, 0, 0, 11, 0, 7, 0, 6, 0, 0x01, 0x04, 0x00, 0x2D, 0x10, 0x0B, 0x0B};
    test_wr_le16(acl_preq + 1u, hdl);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(br, acl_preq, sizeof(acl_preq)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(br, tx, sizeof(tx)) == 16u);
    assert(tx[12] == 0x05u); /* SC/CT2 stripped on own=0 */

    if (send_pres) {
        /* RX SMP 0x02 Pairing Response */
        uint8_t acl_pres[16] = {0x02, 0, 0, 11, 0, 7, 0, 6, 0, 0x02, pres_io, 0x00, 0x05, 0x10, 0x03, 0x03};
        test_wr_le16(acl_pres + 1u, (uint16_t)(hdl | 0x2000u));
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, acl_pres, sizeof(acl_pres)) == 16u);
        (void)tb376fc_bt_hci_bridge_pop_host_rx(br, rx, sizeof(rx));
    }

    /* SMP 0x05 Pairing Failed (reason) */
    uint8_t acl_fail[11] = {0x02, 0, 0, 6, 0, 2, 0, 6, 0, 0x05, fail_reason};
    if (tx_side) {
        test_wr_le16(acl_fail + 1u, hdl);
        assert(tb376fc_bt_hci_bridge_feed_host_tx(br, acl_fail, sizeof(acl_fail)) == 0u);
        assert(tb376fc_bt_hci_bridge_pop_uart_tx(br, tx, sizeof(tx)) == 11u);
    } else {
        test_wr_le16(acl_fail + 1u, (uint16_t)(hdl | 0x2000u));
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, acl_fail, sizeof(acl_fail)) == 11u);
        assert(tb376fc_bt_hci_bridge_pop_host_rx(br, rx, sizeof(rx)) == 11u);
    }

    /* Disconnect handle */
    uint8_t disc[7] = {0x04, 0x05, 4u, 0x00, 0, 0, 0x13};
    test_wr_le16(disc + 4u, hdl);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(br, disc, sizeof(disc)) == 7u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(br, rx, sizeof(rx));
}

static void test_bt_a3_passkey_keyboard_rpa_fallback_and_lru(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t pub_bd[6]   = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    const uint8_t bt_rpa[6]   = {0xDD, 0xFD, 0xB6, 0x5A, 0xB2, 0x6C};
    const uint8_t mouse_bd[6] = {0x76, 0x12, 0x34, 0x56, 0x58, 0xFF};
    const uint8_t kbd1[6]     = {0x01, 0xAA, 0xBB, 0xCC, 0xDD, 0xE1};
    const uint8_t kbd2[6]     = {0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xE2};
    const uint8_t kbd3[6]     = {0x03, 0xAA, 0xBB, 0xCC, 0xDD, 0xE3};
    const uint8_t kbd4[6]     = {0x04, 0xAA, 0xBB, 0xCC, 0xDD, 0xE4};
    const uint8_t kbd5[6]     = {0x05, 0xAA, 0xBB, 0xCC, 0xDD, 0xE5};
    uint8_t tx[64], rx[64], own_sent = 0xFFu;

    tb376fc_bt_diag_flags = 0u;
    g_a3_rpa_cache_logs = 0u;
    g_a3_rpa_fallback_logs = 0u;
    tb376fc_bt_hci_bridge_init(&br, pub_bd, TB376FC_BT_VSC_MODE_SMART, bt_diag_log_cb, NULL);

    /* Seed 0x2005 RPA from bluetoothd */
    uint8_t c2005[10] = {0x01, 0x05, 0x20, 6u};
    memcpy(c2005 + 4u, bt_rpa, 6u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2005, sizeof(c2005)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 10u);

    /* 1. Negative test: Just-Works mouse (IO=0x03) canceled with 0x08 Unspecified MUST NOT enter RPA cache! */
    helper_fail_passkey_smp_on_pub(&br, 0x0010u, mouse_bd, 0x08u, 0, 1, 0x03u);
    assert(br.rpa_peer_count == 0u);
    helper_send_2043_direct(&br, mouse_bd, &own_sent);
    assert(own_sent == 0x00u); /* mouse stays fast own=0! */

    /* 2. Passkey keyboard kbd1 fails RX 0x05 Confirm Value Failed (0x04) on own=0 -> cached! */
    helper_fail_passkey_smp_on_pub(&br, 0x0011u, kbd1, 0x04u, 0, 1, 0x02u);
    assert(br.rpa_peer_count == 1u && memcmp(br.rpa_peer_bd[0], kbd1, 6u) == 0);
    assert(g_a3_rpa_cache_logs == 1u);

    /* 3. Reconnect kbd1 (fp=0 direct) -> AUTOMATICALLY uses own=1 (RPA) & preserves native SC/Passkey! */
    helper_send_2043_direct(&br, kbd1, &own_sent);
    assert(own_sent == 0x01u && br.init_own_forced_public == 0u);
    assert(g_a3_rpa_fallback_logs == 1u);

    uint8_t enh_cc[34];
    memset(enh_cc, 0, sizeof(enh_cc));
    enh_cc[0] = 0x04u; enh_cc[1] = 0x3Eu; enh_cc[2] = 31u; enh_cc[3] = 0x0Au;
    test_wr_le16(enh_cc + 5u, 0x0012u); enh_cc[8] = 0x01u;
    memcpy(enh_cc + 9u, kbd1, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc, sizeof(enh_cc)) == sizeof(enh_cc));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    const uint8_t evt0c_12[11] = {0x04, 0x0C, 8u, 0x00, 0x12, 0x00, 0x0A, 0x59, 0x00, 0x01, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt0c_12, sizeof(evt0c_12)) == sizeof(evt0c_12));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    /* SMP 0x01 Pairing Request with SC=1/CT2=1/LinkKey=1 MUST pass UNMODIFIED (own_bridged == 0)! */
    const uint8_t acl_preq_sc[16] = {0x02, 0x12, 0x00, 11, 0, 7, 0, 6, 0, 0x01, 0x04, 0x00, 0x2D, 0x10, 0x0B, 0x0B};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, acl_preq_sc, sizeof(acl_preq_sc)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 16u);
    assert(memcmp(tx, acl_preq_sc, sizeof(acl_preq_sc)) == 0); /* SC(0x08)/CT2(0x20) intact! */
    const uint8_t disc_12[7] = {0x04, 0x05, 4u, 0x00, 0x12, 0x00, 0x13};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, disc_12, sizeof(disc_12)) == 7u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    /* 4. Mouse still uses own=0 even while kbd1 is in rpa_peer_bd[]! */
    helper_send_2043_direct(&br, mouse_bd, &own_sent);
    assert(own_sent == 0x00u && br.init_own_forced_public == 1u);

    /* 5. Single-entry FAL (0x2010 + 0xFCE9 Add kbd1 + 0x2043 fp=1) uses own=1,
     *    while multi-entry FAL (mouse + kbd1) keeps own=0 to protect mouse! */
    const uint8_t c2010[4] = {0x01, 0x10, 0x20, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2010, sizeof(c2010)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    uint8_t fce9_kbd1[12] = {0x01, 0xE9, 0xFC, 8u, 0x34, 0x01};
    memcpy(fce9_kbd1 + 6u, kbd1, 6u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, fce9_kbd1, sizeof(fce9_kbd1)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    const uint8_t cc2011[7] = {0x04, 0x0E, 4u, 1u, 0x11, 0x20, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc2011, sizeof(cc2011)) == 8u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    uint8_t c2043_fal[30];
    memset(c2043_fal, 0, sizeof(c2043_fal));
    c2043_fal[0] = 0x01u; test_wr_le16(c2043_fal + 1u, 0x2043u); c2043_fal[3] = 26u;
    c2043_fal[4] = 0x01u; c2043_fal[5] = 0x01u; c2043_fal[13] = 0x01u;
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043_fal, sizeof(c2043_fal)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(tx[5] == 0x01u); /* single-entry FAL -> own=1 RPA! */

    uint8_t c2011_mouse[11] = {0x01, 0x11, 0x20, 7u, 0x01};
    memcpy(c2011_mouse + 5u, mouse_bd, 6u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2011_mouse, sizeof(c2011_mouse)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc2011, sizeof(cc2011)) == 7u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043_fal, sizeof(c2043_fal)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(tx[5] == 0x00u); /* mixed FAL (mouse + kbd1) -> keeps own=0 so mouse never regresses! */

    /* 6. Test TX-side 0x05(0x04), RX 0x05(0x08 non-JW), SC-only RX 0x05(0x03 pre-pres), and 4-entry LRU eviction! */
    helper_fail_passkey_smp_on_pub(&br, 0x0013u, kbd2, 0x04u, 1, 1, 0x02u); /* TX 0x04 -> [kbd2, kbd1] */
    helper_fail_passkey_smp_on_pub(&br, 0x0014u, kbd3, 0x08u, 0, 1, 0x02u); /* RX 0x08 non-JW -> [kbd3, kbd2, kbd1] */
    helper_fail_passkey_smp_on_pub(&br, 0x0015u, kbd4, 0x03u, 0, 0, 0x00u); /* SC-only RX 0x03 -> [kbd4, kbd3, kbd2, kbd1] */
    assert(br.rpa_peer_count == 4u);
    assert(memcmp(br.rpa_peer_bd[0], kbd4, 6u) == 0 && memcmp(br.rpa_peer_bd[3], kbd1, 6u) == 0);

    /* Lookup kbd1 via 0x2043 -> promotes kbd1 to MRU [kbd1, kbd4, kbd3, kbd2] (kbd2 is now LRU!) */
    helper_send_2043_direct(&br, kbd1, &own_sent);
    assert(own_sent == 0x01u);
    assert(memcmp(br.rpa_peer_bd[0], kbd1, 6u) == 0 && memcmp(br.rpa_peer_bd[3], kbd2, 6u) == 0);

    /* Add 5th peer kbd5 -> evicts LRU kbd2! Cache becomes [kbd5, kbd1, kbd4, kbd3] */
    helper_fail_passkey_smp_on_pub(&br, 0x0016u, kbd5, 0x04u, 0, 1, 0x02u);
    assert(br.rpa_peer_count == 4u);
    assert(memcmp(br.rpa_peer_bd[0], kbd5, 6u) == 0 &&
           memcmp(br.rpa_peer_bd[1], kbd1, 6u) == 0 &&
           memcmp(br.rpa_peer_bd[2], kbd4, 6u) == 0 &&
           memcmp(br.rpa_peer_bd[3], kbd3, 6u) == 0);

    /* kbd5 & kbd1 still get own=1, while evicted kbd2 reverts to own=0! */
    helper_send_2043_direct(&br, kbd5, &own_sent);
    assert(own_sent == 0x01u);
    helper_send_2043_direct(&br, kbd1, &own_sent);
    assert(own_sent == 0x01u);
    helper_send_2043_direct(&br, kbd2, &own_sent);
    assert(own_sent == 0x00u);

    /* 7. rpa_peer_bd[] survives HCI_Reset (0x0C03) so BT toggle off/on keeps learned Passkey keyboards */
    const uint8_t rst[4] = {0x01, 0x03, 0x0C, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, rst, sizeof(rst)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2005, sizeof(c2005)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(br.rpa_peer_count == 4u);
    helper_send_2043_direct(&br, kbd1, &own_sent);
    assert(own_sent == 0x01u);
}

static void test_bt_pen_snoop_read_by_type_bounds_and_battery(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t pub_bd[6] = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    const uint8_t pen_bd[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    uint8_t tx[64], rx[64];

    tb376fc_bt_hci_bridge_init(&br, pub_bd, TB376FC_BT_VSC_MODE_SMART, test_log_cb, NULL);

    /* Establish LE connection handle 0x0041 so pen-snoop tracks L2CAP CID 0x0004 ATT traffic */
    uint8_t cc[34];
    memset(cc, 0, sizeof(cc));
    cc[0] = 0x04u; cc[1] = 0x3Eu; cc[2] = 31u; cc[3] = 0x0Au;
    test_wr_le16(cc + 5u, 0x0041u);
    cc[8] = 0x01u;
    memcpy(cc + 9u, pen_bd, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc, sizeof(cc)) == sizeof(cc));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    /* TX ATT_READ_BY_TYPE_REQ (0x08) for Battery Level UUID 0x2A19 */
    const uint8_t req_2a19[16] = {
        0x02u, 0x41u, 0x00u, 11u, 0x00u,
        7u, 0x00u, 0x04u, 0x00u,
        0x08u, 0x01u, 0x00u, 0xFFu, 0xFFu, 0x19u, 0x2Au
    };

    /* 1. Malformed truncated 4-byte ATT_READ_BY_TYPE_RSP (alen=4, elen=4):
     *    Must NOT read att[4] out-of-bounds or set batt_val_hdl! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, req_2a19, sizeof(req_2a19)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    uint8_t *bad_rsp4 = (uint8_t *)malloc(13u);
    assert(bad_rsp4 != NULL);
    const uint8_t bad_rsp4_bytes[13] = {
        0x02u, 0x41u, 0x20u, 8u, 0x00u,
        4u, 0x00u, 0x04u, 0x00u,
        0x09u, 0x04u, 0x25u, 0x00u
    };
    memcpy(bad_rsp4, bad_rsp4_bytes, 13u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, bad_rsp4, 13u) == 13u);
    free(bad_rsp4);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(br.pen_slots[0].active == 1u && br.pen_slots[0].hdl == 0x0041u);
    assert(br.pen_slots[0].batt_val_hdl == 0u);
    assert(br.pen_slots[0].batt_valid == 0u);

    /* 2. Malformed truncated 4-byte ATT_READ_BY_TYPE_RSP (alen=4, elen=3):
     *    Still missing the 1-byte battery value at att[4] -> must be rejected cleanly! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, req_2a19, sizeof(req_2a19)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    uint8_t *bad_rsp3 = (uint8_t *)malloc(13u);
    assert(bad_rsp3 != NULL);
    const uint8_t bad_rsp3_bytes[13] = {
        0x02u, 0x41u, 0x20u, 8u, 0x00u,
        4u, 0x00u, 0x04u, 0x00u,
        0x09u, 0x03u, 0x25u, 0x00u
    };
    memcpy(bad_rsp3, bad_rsp3_bytes, 13u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, bad_rsp3, 13u) == 13u);
    free(bad_rsp3);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(br.pen_slots[0].batt_val_hdl == 0u);
    assert(br.pen_slots[0].batt_valid == 0u);

    /* 3. Standard BLE Battery Level ATT_READ_BY_TYPE_RSP (alen=5, elen=3: [hdl(2), pct(1)]):
     *    Previously unreachable behind elen >= 4u; must now latch batt_val_hdl & 87% battery! */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, req_2a19, sizeof(req_2a19)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    uint8_t *ok_rsp = (uint8_t *)malloc(14u);
    assert(ok_rsp != NULL);
    const uint8_t ok_rsp_bytes[14] = {
        0x02u, 0x41u, 0x20u, 9u, 0x00u,
        5u, 0x00u, 0x04u, 0x00u,
        0x09u, 0x03u, 0x25u, 0x00u, 87u
    };
    memcpy(ok_rsp, ok_rsp_bytes, 14u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, ok_rsp, 14u) == 14u);
    free(ok_rsp);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(br.pen_slots[0].batt_val_hdl == 0x0025u);
    assert(br.pen_slots[0].batt_valid == 1u);
    assert(br.pen_slots[0].batt_pct == 87u);
    assert(br.pen_last_batt_pct == 87u);
}

static void test_smp_init_forced_public_deferred_2043_and_le_est_guards(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t pub_bd[6]   = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    const uint8_t rpa1[6]     = {0x11, 0x22, 0x33, 0x44, 0x55, 0x6C};
    const uint8_t rpa2[6]     = {0x99, 0x88, 0x77, 0x66, 0x55, 0x7C};
    const uint8_t peer1[6]    = {0xA1, 0xB1, 0xC1, 0xD1, 0xE1, 0xF1};
    const uint8_t peer2[6]    = {0xA2, 0xB2, 0xC2, 0xD2, 0xE2, 0xF2};
    const uint8_t peer3[6]    = {0xA3, 0xB3, 0xC3, 0xD3, 0xE3, 0xF3};
    uint8_t tx[128], rx[128];

    tb376fc_bt_diag_flags = 0u;
    tb376fc_bt_hci_bridge_init(&br, pub_bd, TB376FC_BT_VSC_MODE_SMART, bt_diag_log_cb, NULL);

    /* Seed 0x2005 RPA1 and enable extended scan so pause_scan_for_le_est engages */
    uint8_t c2005[10] = {0x01, 0x05, 0x20, 6u};
    memcpy(c2005 + 4u, rpa1, 6u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2005, sizeof(c2005)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 10u);

    const uint8_t c2042_on[10] = {0x01, 0x42, 0x20, 6u, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2042_on, sizeof(c2042_on)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 10u);
    assert(br.le_scan_active == 1u);

    /* 1. First 0x2043 (own=1 -> forced public 0) arms init_own_forced_public, then
     *    LE_Enhanced_Connection_Complete consumes AND clears init_own_forced_public! */
    uint8_t own_sent = 0xFFu;
    helper_send_2043_direct(&br, peer1, &own_sent);
    assert(own_sent == 0x00u && br.init_own_forced_public == 1u);

    assert(tb376fc_bt_hci_bridge_tick(&br, 1000ull) == 0u);
    uint8_t enh_cc1[34];
    memset(enh_cc1, 0, sizeof(enh_cc1));
    enh_cc1[0] = 0x04u; enh_cc1[1] = 0x3Eu; enh_cc1[2] = 31u; enh_cc1[3] = 0x0Au;
    enh_cc1[4] = 0x00u; test_wr_le16(enh_cc1 + 5u, 0x0040u);
    enh_cc1[7] = 0x00u; enh_cc1[8] = 0x01u;
    memcpy(enh_cc1 + 9u, peer1, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc1, sizeof(enh_cc1)) == sizeof(enh_cc1));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    /* Consumed into slot 0x0040 AND cleared so later own=1 connections are never mis-bridged! */
    assert(br.init_own_forced_public == 0u);
    assert(br.le_establishing_hdl == 0x0040u);
    assert(br.le_scan_paused_for_est == 1u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 10u); /* paused 0x2042(0) */

    /* 2. Legacy 0x200C while le_scan_paused_for_est == 1 MUST mirror 0x2042 guard:
     *    synthetic CC(0x200C, 0x00), 0 bytes forwarded to UART, updates saved_fdup! */
    const uint8_t c200c_on[6] = {0x01, 0x0C, 0x20, 2u, 0x01, 0x01};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c200c_on, sizeof(c200c_on)) == 7u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u);
    assert(rx[0] == 0x04u && rx[1] == 0x0Eu && rx[4] == 0x0Cu && rx[5] == 0x20u && rx[6] == 0x00u);
    assert(br.le_scan_paused_for_est == 1u && br.le_scan_active == 1u && br.le_scan_saved_fdup == 1u);

    /* 3. Concurrent 2nd LE connection (hdl=0x0041) MUST NOT clobber active le_establishing_hdl=0x0040! */
    uint8_t enh_cc_concur[34];
    memcpy(enh_cc_concur, enh_cc1, sizeof(enh_cc_concur));
    test_wr_le16(enh_cc_concur + 5u, 0x0041u);
    enh_cc_concur[7] = 0x01u; /* peripheral role */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc_concur, sizeof(enh_cc_concur)) == sizeof(enh_cc_concur));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(br.le_establishing_hdl == 0x0040u);

    /* 4. Defer 0x2043 for peer2 while 0x0040 is establishing; overlapping 0x2043 for peer3 MUST
     *    fail with CS(0x0C Command Disallowed) and preserve peer2's deferred packet! */
    uint8_t c2043_p2[30];
    memset(c2043_p2, 0, sizeof(c2043_p2));
    c2043_p2[0] = 0x01u; test_wr_le16(c2043_p2 + 1u, 0x2043u); c2043_p2[3] = 26u;
    c2043_p2[4] = 0x00u; c2043_p2[5] = 0x01u; c2043_p2[6] = 0x01u;
    memcpy(c2043_p2 + 7u, peer2, 6u);
    c2043_p2[13] = 0x01u;
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043_p2, sizeof(c2043_p2)) == 7u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u);
    assert(rx[1] == 0x0Fu && rx[3] == 0x00u && rx[5] == 0x43u && rx[6] == 0x20u);
    assert(br.deferred_2043_valid == 1u && br.deferred_2043_own_forced_public == 1u);
    assert(br.init_own_forced_public == 0u); /* Must NOT prematurely arm before flush! */

    uint8_t c2043_p3[30];
    memcpy(c2043_p3, c2043_p2, sizeof(c2043_p3));
    memcpy(c2043_p3 + 7u, peer3, 6u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043_p3, sizeof(c2043_p3)) == 7u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u);
    assert(rx[0] == 0x04u && rx[1] == 0x0Fu && rx[3] == 0x0Cu && rx[5] == 0x43u && rx[6] == 0x20u);
    assert(br.deferred_2043_valid == 1u);
    assert(memcmp(br.deferred_2043_pkt + 7u, peer2, 6u) == 0); /* peer2 intact! */

    /* 5. Rotate RPA via 0x2005(rpa2) while 0x2043(peer2) is deferred -> flush MUST snapshot rpa2! */
    memcpy(c2005 + 4u, rpa2, 6u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2005, sizeof(c2005)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 10u);

    /* 6. Auto-expire stale le_establishing_hdl=0x0040 at 5000 ms (not at 4999 ms!) */
    assert(tb376fc_bt_hci_bridge_tick(&br, 5999ull) == 0u);
    assert(br.le_establishing_hdl == 0x0040u && br.deferred_2043_valid == 1u);
    assert(tb376fc_bt_hci_bridge_tick(&br, 6000ull) == 1u);
    assert(br.le_establishing_hdl == 0xFFFFu);
    assert(br.le_scan_paused_for_est == 0u);
    assert(br.deferred_2043_valid == 0u && br.deferred_2043_own_forced_public == 0u);
    assert(br.init_own_forced_public == 1u);
    assert(memcmp(br.init_rand_addr, rpa2, 6u) == 0); /* Freshly snapshotted rpa2! */

    /* Drain flushed scan-resume 0x2042(1) + deferred 0x2043(peer2) */
    const size_t flushed = tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(flushed == 40u); /* 10B 0x2042(1) + 30B 0x2043(peer2) */
    assert(tx[1] == 0x42u && tx[2] == 0x20u && tx[4] == 0x01u && tx[5] == 0x01u); /* saved_fdup=1 */
    assert(tx[11] == 0x43u && tx[12] == 0x20u && tx[15] == 0x00u);
    assert(memcmp(tx + 17u, peer2, 6u) == 0);
    /* Controller's CS(0x2043) for the flushed deferred command MUST be swallowed (0B to host). */
    const uint8_t cs_2043[7] = {0x04u, 0x0Fu, 4u, 0x00u, 1u, 0x43u, 0x20u};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs_2043, sizeof(cs_2043)) == 0u);

    /* Complete peer2 connection -> slot 0x0042 gets rpa2 & init_own_forced_public clears to 0 */
    uint8_t enh_cc2[34];
    memcpy(enh_cc2, enh_cc1, sizeof(enh_cc2));
    test_wr_le16(enh_cc2 + 5u, 0x0042u);
    memcpy(enh_cc2 + 9u, peer2, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc2, sizeof(enh_cc2)) == sizeof(enh_cc2));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 10u); /* paused 0x2042(0) for 0x0042 */
    assert(br.init_own_forced_public == 0u);
    int found_p2 = 0;
    for (unsigned i = 0u; i < TB376FC_BT_BRIDGE_MAX_LE_CONNS; ++i) {
        if (br.smp_slots[i].active && br.smp_slots[i].hdl == 0x0042u) {
            found_p2 = 1;
            assert(br.smp_slots[i].own_bridged == 1u);
            assert(memcmp(br.smp_slots[i].bt_ia, rpa2, 6u) == 0);
        }
    }
    assert(found_p2 == 1);

    /* Finish 0x0042 est cleanly via 0x200C(en=0) pause-clear + evt 0x0C */
    const uint8_t c200c_off[6] = {0x01, 0x0C, 0x20, 2u, 0x00, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c200c_off, sizeof(c200c_off)) == 7u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u);
    assert(br.le_scan_active == 0u && br.le_scan_paused_for_est == 0u);
    const uint8_t evt0c_42[11] = {0x04, 0x0C, 8u, 0x00, 0x42, 0x00, 0x0A, 0x59, 0x00, 0x01, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt0c_42, sizeof(evt0c_42)) == sizeof(evt0c_42));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(br.le_establishing_hdl == 0xFFFFu);

    /* 7. Legacy 0x200D and 0x200E MUST clear stale init_own_forced_public! */
    helper_send_2043_direct(&br, peer1, &own_sent);
    assert(br.init_own_forced_public == 1u);
    const uint8_t c200e[4] = {0x01, 0x0E, 0x20, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c200e, sizeof(c200e)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(br.init_own_forced_public == 0u);

    helper_send_2043_direct(&br, peer1, &own_sent);
    assert(br.init_own_forced_public == 1u);
    uint8_t c200d[29];
    memset(c200d, 0, sizeof(c200d));
    c200d[0] = 0x01u; test_wr_le16(c200d + 1u, 0x200Du); c200d[3] = 25u;
    c200d[16] = 0x01u; /* own=1 */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c200d, sizeof(c200d)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    assert(br.init_own_forced_public == 0u);

    /* Connect hdl=0x0043 after 0x200D -> MUST NOT falsely arm own_bridged! */
    uint8_t enh_cc3[34];
    memcpy(enh_cc3, enh_cc1, sizeof(enh_cc3));
    test_wr_le16(enh_cc3 + 5u, 0x0043u);
    memcpy(enh_cc3 + 9u, peer3, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc3, sizeof(enh_cc3)) == sizeof(enh_cc3));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    for (unsigned i = 0u; i < TB376FC_BT_BRIDGE_MAX_LE_CONNS; ++i) {
        if (br.smp_slots[i].active && br.smp_slots[i].hdl == 0x0043u) {
            assert(br.smp_slots[i].own_bridged == 0u);
        }
    }

    /* 8. Failed LE_Enhanced_Connection_Complete (status=0x3E) MUST clear init_own_forced_public! */
    const uint8_t evt0c_43[11] = {0x04, 0x0C, 8u, 0x00, 0x43, 0x00, 0x0A, 0x59, 0x00, 0x01, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt0c_43, sizeof(evt0c_43)) == sizeof(evt0c_43));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    helper_send_2043_direct(&br, peer1, &own_sent);
    assert(br.init_own_forced_public == 1u);
    uint8_t enh_fail[34];
    memcpy(enh_fail, enh_cc1, sizeof(enh_fail));
    enh_fail[4] = 0x3Eu; /* Connection Failed to be Established */
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_fail, sizeof(enh_fail)) == sizeof(enh_fail));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(br.init_own_forced_public == 0u);
}

static void test_smp_sc_capability_pairing_response_legacy_bridge(void) {
    /* BLE 4.2/5.x mouse (e.g. Logitech/Nordic/PixArt/Realtek) that advertises its own local
     * SC=1/CT2=1/LinkKey=1 capability in RX 0x02 Pairing Response even after receiving our
     * SC=0 preq_air. Per BT Core Spec Vol 3 Part H 2.3.5.1, the mouse runs Legacy Pairing
     * (preq_air.SC==0). The bridge MUST strip SC/CT2/LinkKey in pres_bt delivered to
     * bluetoothd (preventing bluetoothd from sending 0x0C Public Key into a Legacy mouse!)
     * while preserving raw pres_air for air-side c1() verification. */
    Tb376fcBtHciBridge br;
    uint8_t tx[256], rx[256];
    const uint8_t k0[16] = {0};

    const uint8_t pub_bd[6]   = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    const uint8_t bt_rpa[6]   = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    const uint8_t mouse_bd[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xF1};
    tb376fc_bt_hci_bridge_init(&br, pub_bd, 0u, test_log_cb, NULL);

    uint8_t cc_bd[13] = {0x04, 0x0E, 10u, 1u, 0x09, 0x10, 0x00};
    memcpy(cc_bd + 7u, pub_bd, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_bd, sizeof(cc_bd)) == sizeof(cc_bd));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    uint8_t c2005[10] = {0x01, 0x05, 0x20, 0x06};
    memcpy(c2005 + 4u, bt_rpa, 6u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2005, sizeof(c2005)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));

    uint8_t own_sent = 0xFFu;
    helper_send_2043_direct(&br, mouse_bd, &own_sent);
    assert(own_sent == 0u);

    uint8_t enh_cc[34];
    memset(enh_cc, 0, sizeof(enh_cc));
    enh_cc[0] = 0x04u; enh_cc[1] = 0x3Eu; enh_cc[2] = 31u; enh_cc[3] = 0x0Au;
    enh_cc[4] = 0x00u; enh_cc[5] = 0x1Au; enh_cc[6] = 0x00u; /* hdl=0x001A */
    enh_cc[7] = 0x00u; enh_cc[8] = 0x01u; /* role=central, pat=random */
    memcpy(enh_cc + 9u, mouse_bd, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc, sizeof(enh_cc)) == sizeof(enh_cc));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    /* TX 0x01 Pairing Request (bluetoothd SC=1, CT2=1, MITM=1, Bonding=1) -> air gets SC=0 */
    const uint8_t preq_bt[7]  = {0x01, 0x04, 0x00, 0x2D, 0x10, 0x0B, 0x0B};
    const uint8_t preq_air[7] = {0x01, 0x04, 0x00, 0x05, 0x10, 0x03, 0x03};
    uint8_t acl_preq[16] = {0x02, 0x1A, 0x00, 11, 0, 7, 0, 6, 0};
    memcpy(acl_preq + 9u, preq_bt, 7u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, acl_preq, sizeof(acl_preq)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 16u);
    assert(memcmp(tx + 9u, preq_air, 7u) == 0);

    /* RX 0x02 Pairing Response: mouse advertises SC=1, CT2=1, LinkKey=1 in pres_air! */
    const uint8_t pres_air[7] = {0x02, 0x03, 0x00, 0x29, 0x10, 0x0B, 0x0B};
    const uint8_t pres_bt[7]  = {0x02, 0x03, 0x00, 0x01, 0x10, 0x03, 0x03};
    uint8_t acl_pres[16] = {0x02, 0x1A, 0x20, 11, 0, 7, 0, 6, 0};
    memcpy(acl_pres + 9u, pres_air, 7u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, acl_pres, sizeof(acl_pres)) == 16u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 16u);
    /* bluetoothd MUST receive SC=0/CT2=0/LinkKey=0 so it enters Legacy Pairing! */
    assert(memcmp(rx + 9u, pres_bt, 7u) == 0);

    /* TX 0x03 Mconfirm_bt -> bridge computes Mconfirm_air using raw pres_air (SC=1)! */
    const uint8_t mrand_bt[16] = {
        0x10,0x21,0x32,0x43,0x54,0x65,0x76,0x87,0x98,0xA9,0xBA,0xCB,0xDC,0xED,0xFE,0x0F
    };
    uint8_t mconfirm_bt[16];
    tb376fc_bt_smp_c1(k0, mrand_bt, preq_bt, pres_bt, 1u, bt_rpa, 1u, mouse_bd, mconfirm_bt);
    uint8_t acl_mc[26] = {0x02, 0x1A, 0x00, 21, 0, 17, 0, 6, 0, 0x03};
    memcpy(acl_mc + 10u, mconfirm_bt, 16u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, acl_mc, sizeof(acl_mc)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 26u);
    assert(tx[9] == 0x03u);
    uint8_t mconfirm_air[16];
    memcpy(mconfirm_air, tx + 10u, 16u);

    /* Mouse computes Sconfirm_air with raw pres_air (SC=1) & sends 0x03 -> bridge injects Mrand_air */
    const uint8_t srand_mouse[16] = {
        0xFE,0xDC,0xBA,0x98,0x76,0x54,0x32,0x10,0x01,0x12,0x23,0x34,0x45,0x56,0x67,0x78
    };
    uint8_t sconfirm_air[16];
    tb376fc_bt_smp_c1(k0, srand_mouse, preq_air, pres_air, 0u, pub_bd, 1u, mouse_bd, sconfirm_air);
    uint8_t acl_sc[26] = {0x02, 0x1A, 0x20, 21, 0, 17, 0, 6, 0, 0x03};
    memcpy(acl_sc + 10u, sconfirm_air, 16u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, acl_sc, sizeof(acl_sc)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 26u);
    assert(tx[9] == 0x04u);
    uint8_t mrand_air[16];
    memcpy(mrand_air, tx + 10u, 16u);

    /* Mouse verifies Mconfirm_air == c1(0, Mrand_air, preq_air, pres_air, 0, pub_bd, 1, mouse_bd)! */
    uint8_t mouse_check_mc[16];
    tb376fc_bt_smp_c1(k0, mrand_air, preq_air, pres_air, 0u, pub_bd, 1u, mouse_bd, mouse_check_mc);
    assert(memcmp(mouse_check_mc, mconfirm_air, 16u) == 0);

    /* Mouse sends 0x04 Srand -> bridge verifies Sconfirm_air (with pres_air) & sends Sconfirm_bt (with pres_bt)! */
    uint8_t acl_sr[26] = {0x02, 0x1A, 0x20, 21, 0, 17, 0, 6, 0, 0x04};
    memcpy(acl_sr + 10u, srand_mouse, 16u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, acl_sr, sizeof(acl_sr)) == 26u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 26u);
    assert(rx[9] == 0x03u);
    uint8_t bt_check_sc[16];
    tb376fc_bt_smp_c1(k0, srand_mouse, preq_bt, pres_bt, 1u, bt_rpa, 1u, mouse_bd, bt_check_sc);
    assert(memcmp(bt_check_sc, rx + 10u, 16u) == 0);

    /* bluetoothd sends 0x04 Mrand_bt -> bridge delivers NOCP(1) + Srand, then 0x2019 swaps STK! */
    uint8_t acl_mr[26] = {0x02, 0x1A, 0x00, 21, 0, 17, 0, 6, 0, 0x04};
    memcpy(acl_mr + 10u, mrand_bt, 16u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, acl_mr, sizeof(acl_mr)) == 34u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 34u);
    assert(rx[8] == 0x02u && rx[17] == 0x04u && memcmp(rx + 18u, srand_mouse, 16u) == 0);

    uint8_t stk_bt[16], stk_air_exp[16];
    tb376fc_bt_smp_s1(k0, srand_mouse, mrand_bt, stk_bt);
    tb376fc_bt_smp_s1(k0, srand_mouse, mrand_air, stk_air_exp);
    uint8_t c2019[32];
    memset(c2019, 0, sizeof(c2019));
    c2019[0] = 0x01u; c2019[1] = 0x19u; c2019[2] = 0x20u; c2019[3] = 28u;
    c2019[4] = 0x1Au; c2019[5] = 0x00u;
    memcpy(c2019 + 16u, stk_bt, 16u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2019, sizeof(c2019)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 32u);
    assert(memcmp(tx + 16u, stk_air_exp, 16u) == 0);

    /* Also verify RX 0x05 Pairing Failed (0x07 Command Not Supported) triggers RPA fallback cache */
    const uint8_t sc_only_bd[6] = {0x91, 0x82, 0x73, 0x64, 0x55, 0xF2};
    helper_send_2043_direct(&br, sc_only_bd, &own_sent);
    assert(own_sent == 0u);
    enh_cc[5] = 0x1Bu;
    memcpy(enh_cc + 9u, sc_only_bd, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc, sizeof(enh_cc)) == sizeof(enh_cc));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    acl_preq[1] = 0x1Bu;
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, acl_preq, sizeof(acl_preq)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));
    const uint8_t acl_fail_07[11] = {0x02, 0x1B, 0x20, 6, 0, 2, 0, 6, 0, 0x05, 0x07};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, acl_fail_07, sizeof(acl_fail_07)) == sizeof(acl_fail_07));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    /* Next reconnect to sc_only_bd MUST use native own=1 (RPA) */
    helper_send_2043_direct(&br, sc_only_bd, &own_sent);
    assert(own_sent == 1u);
}

static uint32_t g_fal_adv_hits = 0u;
static void fal_adv_log_cb(void *ctx, const char *line) {
    (void)ctx;
    g_log_lines++;
    if (line && strstr(line, "[tb376fc-bt][diag] fal-adv et=0x0013") != NULL) {
        g_fal_adv_hits++;
    }
}

static void test_2043_foreground_burst_vs_background_coex_and_fal_adv(void) {
    Tb376fcBtHciBridge br;
    const uint8_t bd[6] = {0xC0u, 0x6Fu, 0x37u, 0x00u, 0x00u, 0x02u};
    const uint8_t peer_bd[6] = {0xD2u, 0x01u, 0x02u, 0x03u, 0xF4u, 0xD0u};
    uint8_t tx[128], rx[128];
    tb376fc_bt_diag_flags = 0u;
    g_fal_adv_hits = 0u;
    tb376fc_bt_hci_bridge_init(&br, bd, TB376FC_BT_VSC_MODE_SMART, fal_adv_log_cb, NULL);

    /* Enable LE event mask bit 12 so EXT_ADV_REPORT is forwarded cleanly */
    const uint8_t mask_cmd[12] = {0x01, 0x01, 0x20, 8, 0xFF, 0x1F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, mask_cmd, sizeof(mask_cmd)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));

    uint8_t c2043[46];
    memset(c2043, 0, sizeof(c2043));
    c2043[0] = 0x01u; test_wr_le16(c2043 + 1u, 0x2043u); c2043[3] = 42u;
    c2043[4] = 0x01u; c2043[5] = 0x00u; c2043[13] = 0x03u;
    test_wr_le16(c2043 + 18u, 0x0008u); test_wr_le16(c2043 + 20u, 0x0018u);
    test_wr_le16(c2043 + 24u, 72u);

    /* 1. Continuous background reconnect (0x01E0/0x0030) stays strictly <= 5.0% (0x01E0/0x0010) */
    test_wr_le16(c2043 + 14u, 0x01E0u); test_wr_le16(c2043 + 16u, 0x0030u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(test_rd_le16(tx + 14u) == 0x01E0u && test_rd_le16(tx + 16u) == 0x0010u);

    /* 2. Moderate background (0x00C0/0x0030) and low-duty (0x0060/0x0010) stay capped at 0x0140/0x0010 */
    test_wr_le16(c2043 + 14u, 0x00C0u); test_wr_le16(c2043 + 16u, 0x0030u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(test_rd_le16(tx + 14u) == 0x0140u && test_rd_le16(tx + 16u) == 0x0010u);

    test_wr_le16(c2043 + 14u, 0x0060u); test_wr_le16(c2043 + 16u, 0x0010u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(test_rd_le16(tx + 14u) == 0x0140u && test_rd_le16(tx + 16u) == 0x0010u);

    /* 3. Foreground user-tap burst (0x0030/0x0030) gets 0x0040/0x0020 (50%) when idle */
    test_wr_le16(c2043 + 14u, 0x0030u); test_wr_le16(c2043 + 16u, 0x0030u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(test_rd_le16(tx + 14u) == 0x0040u && test_rd_le16(tx + 16u) == 0x0020u);

    /* 4. With an established LE connection (e.g. active 15ms mouse), foreground burst gets 0x0080/0x0020 (25%) */
    uint8_t enh_cc[34];
    memset(enh_cc, 0, sizeof(enh_cc));
    enh_cc[0] = 0x04u; enh_cc[1] = 0x3Eu; enh_cc[2] = 31u; enh_cc[3] = 0x0Au;
    enh_cc[4] = 0x00u; enh_cc[5] = 0x0Cu; enh_cc[6] = 0x00u;
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc, sizeof(enh_cc)) == sizeof(enh_cc));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    const uint8_t evt0c[] = {0x04, 0x0C, 0x08, 0x00, 0x0C, 0x00, 0x0A, 0x59, 0x00, 0x01, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt0c, sizeof(evt0c)) == sizeof(evt0c));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));

    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(test_rd_le16(tx + 14u) == 0x0080u && test_rd_le16(tx + 16u) == 0x0020u);

    /* Background reconnect (0x01E0/0x0030) with active LE conn still stays strictly <= 5.0% */
    test_wr_le16(c2043 + 14u, 0x01E0u); test_wr_le16(c2043 + 16u, 0x0030u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);
    assert(test_rd_le16(tx + 14u) == 0x01E0u && test_rd_le16(tx + 16u) == 0x0010u);

    /* 5. 0x2011 FAL add arms bounded (<=4) fal-adv diagnostic logging for matching EXT_ADV_REPORT */
    uint8_t add_fal[11] = {0x01, 0x11, 0x20, 7, 0x01};
    memcpy(add_fal + 5u, peer_bd, 6u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, add_fal, sizeof(add_fal)) == 0u);
    (void)tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx));

    uint8_t adv[33];
    memset(adv, 0, sizeof(adv));
    adv[0] = 0x04u; adv[1] = 0x3Eu; adv[2] = 30u; adv[3] = 0x0Du; adv[4] = 1u;
    adv[5] = 0x13u; adv[6] = 0x00u; /* ADV_IND */
    adv[7] = 0x01u;                 /* Random */
    memcpy(adv + 8u, peer_bd, 6u);
    adv[18] = (uint8_t)(int8_t)-48;
    adv[28] = 4u;
    for (unsigned k = 0u; k < 6u; ++k) {
        assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, adv, sizeof(adv)) == sizeof(adv));
        (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    }
    assert(g_fal_adv_hits == 4u); /* strictly bounded to 4 logs per 0x2011 tap */
}

static void test_deferred_2043_err_sc_gamepad_rpa_and_non_smp_acl_guards(void) {
    static Tb376fcBtHciBridge br;
    const uint8_t pub_bd[6] = {0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02};
    const uint8_t bt_rpa[6] = {0xDD, 0xFD, 0xB6, 0x5A, 0xB2, 0x6C};
    const uint8_t pad1[6]   = {0x11, 0x22, 0x33, 0x44, 0x55, 0xA1};
    const uint8_t pad2[6]   = {0x11, 0x22, 0x33, 0x44, 0x55, 0xA2};
    uint8_t tx[64], rx[64], own_sent = 0xFFu;

    tb376fc_bt_diag_flags = 0u;
    tb376fc_bt_hci_bridge_init(&br, pub_bd, TB376FC_BT_VSC_MODE_SMART, bt_diag_log_cb, NULL);

    /* Seed host RPA (0x2005) and LE Event Mask with bit 9 (Enhanced Conn Complete) enabled */
    uint8_t c2005[10] = {0x01, 0x05, 0x20, 6u};
    memcpy(c2005 + 4u, bt_rpa, 6u);
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2005, sizeof(c2005)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 10u);

    const uint8_t c2001_enh[12] = {0x01, 0x01, 0x20, 8u, 0xFF, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2001_enh, sizeof(c2001_enh)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 12u);

    /* 1a. Deferred 0x2043 flushed post-establish rejected with CS(st=0x0C) -> synthetic LE Enhanced CC error */
    uint8_t enh_cc[34];
    memset(enh_cc, 0, sizeof(enh_cc));
    enh_cc[0] = 0x04u; enh_cc[1] = 0x3Eu; enh_cc[2] = 31u; enh_cc[3] = 0x0Au;
    test_wr_le16(enh_cc + 5u, 0x000Cu);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc, sizeof(enh_cc)) == sizeof(enh_cc));
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == sizeof(enh_cc));
    assert(br.le_establishing_hdl == 0x000Cu);

    uint8_t c2043[46];
    memset(c2043, 0, sizeof(c2043));
    c2043[0] = 0x01u; test_wr_le16(c2043 + 1u, 0x2043u); c2043[3] = 42u;
    c2043[4] = 0x01u; c2043[5] = 0x00u; c2043[13] = 0x03u;
    test_wr_le16(c2043 + 14u, 0x0040u); test_wr_le16(c2043 + 16u, 0x0020u);
    test_wr_le16(c2043 + 18u, 0x0008u); test_wr_le16(c2043 + 20u, 0x0018u);
    test_wr_le16(c2043 + 24u, 72u);
    /* Deferred while 0x000C is establishing -> host gets synthetic CS(st=0x00) immediately */
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 7u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 7u);
    assert(rx[1] == 0x0Fu && rx[3] == 0x00u && test_rd_le16(rx + 5u) == 0x2043u);
    assert(tb376fc_bt_hci_bridge_uart_tx_avail(&br) == 0u);

    /* Finish establishing 0x000C -> deferred 0x2043 flushes to controller with MAP_SWALLOW */
    const uint8_t evt0c[11] = {0x04, 0x0C, 8u, 0x00, 0x0C, 0x00, 0x0A, 0x59, 0x00, 0x01, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt0c, sizeof(evt0c)) == sizeof(evt0c));
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == sizeof(evt0c));
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);

    /* Controller rejects flushed 0x2043 with CS(st=0x0C) -> MUST emit synthetic LE Enhanced CC(st=0x0C)! */
    const uint8_t cs_err[7] = {0x04, 0x0F, 4u, 0x0Cu, 1u, 0x43, 0x20};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cs_err, sizeof(cs_err)) == 34u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 34u);
    assert(rx[0] == 0x04u && rx[1] == 0x3Eu && rx[2] == 31u && rx[3] == 0x0Au && rx[4] == 0x0Cu);

    /* 1b. Same with bit 9 of le_event_mask cleared -> CC(0x2043, st=0x09) synthesizes legacy LE CC(0x01, st=0x09) */
    const uint8_t c2001_leg[12] = {0x01, 0x01, 0x20, 8u, 0xFF, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2001_leg, sizeof(c2001_leg)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 12u);

    test_wr_le16(enh_cc + 5u, 0x000Du);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc, sizeof(enh_cc)) == sizeof(enh_cc));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, c2043, sizeof(c2043)) == 7u);
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    const uint8_t evt0c_d[11] = {0x04, 0x0C, 8u, 0x00, 0x0D, 0x00, 0x0A, 0x59, 0x00, 0x01, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt0c_d, sizeof(evt0c_d)) == sizeof(evt0c_d));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == 30u);

    const uint8_t cc_err[7] = {0x04, 0x0E, 4u, 1u, 0x43, 0x20, 0x09u};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cc_err, sizeof(cc_err)) == 22u);
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == 22u);
    assert(rx[0] == 0x04u && rx[1] == 0x3Eu && rx[2] == 19u && rx[3] == 0x01u && rx[4] == 0x09u);

    /* 2. SC-only BLE Gamepads (IO=0x03) rejecting stripped SC with 0x05 or 0x0D -> RPA fallback cached! */
    helper_fail_passkey_smp_on_pub(&br, 0x0021u, pad1, 0x05u, 0, 1, 0x03u); /* Pairing Not Supported */
    assert(br.rpa_peer_count == 1u && memcmp(br.rpa_peer_bd[0], pad1, 6u) == 0);
    helper_send_2043_direct(&br, pad1, &own_sent);
    assert(own_sent == 0x01u && br.init_own_forced_public == 0u);

    helper_fail_passkey_smp_on_pub(&br, 0x0022u, pad2, 0x0Du, 0, 1, 0x03u); /* Key Rejected */
    assert(br.rpa_peer_count == 2u && memcmp(br.rpa_peer_bd[0], pad2, 6u) == 0);
    helper_send_2043_direct(&br, pad2, &own_sent);
    assert(own_sent == 0x01u && br.init_own_forced_public == 0u);

    /* 3. LE ACL PB=1 continuation fragment (e.g. long BLE HOGP gamepad report) carrying 0x06 0x00
     *    at bytes 7..8 and 0x05 0x04 at bytes 9..10 MUST NOT enter SMP bridge or pollute RPA cache! */
    const uint8_t pad3[6] = {0x99, 0x88, 0x77, 0x66, 0x55, 0xA3};
    helper_send_2043_direct(&br, pad3, &own_sent);
    assert(own_sent == 0x00u);
    test_wr_le16(enh_cc + 5u, 0x0023u); enh_cc[8] = 0x01u;
    memcpy(enh_cc + 9u, pad3, 6u);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, enh_cc, sizeof(enh_cc)) == sizeof(enh_cc));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    const uint8_t evt0c_23[11] = {0x04, 0x0C, 8u, 0x00, 0x23, 0x00, 0x0A, 0x59, 0x00, 0x01, 0x00};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, evt0c_23, sizeof(evt0c_23)) == sizeof(evt0c_23));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    const uint8_t rpa_before = br.rpa_peer_count;
    /* PB=1 (0x1000) continuation fragment with accidental bytes 0x06,0x00 at offset 7..8 and 0x05,0x04 at 9..10 */
    const uint8_t le_cont_rx[11] = {0x02u, 0x23u, 0x10u, 6u, 0u, 2u, 0u, 0x06u, 0x00u, 0x05u, 0x04u};
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, le_cont_rx, sizeof(le_cont_rx)) == sizeof(le_cont_rx));
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == sizeof(le_cont_rx));
    assert(memcmp(rx, le_cont_rx, sizeof(le_cont_rx)) == 0);
    assert(br.rpa_peer_count == rpa_before); /* NOT misclassified as SMP Pairing Failed! */

    /* 4. Classic BR/EDR ACL handle carrying 0x06 0x00 at bytes 7..8 MUST NOT burn SMP diag budget */
    uint8_t cl_cc[14];
    memset(cl_cc, 0, sizeof(cl_cc));
    cl_cc[0] = 0x04u; cl_cc[1] = 0x03u; cl_cc[2] = 11u; cl_cc[3] = 0x00u;
    test_wr_le16(cl_cc + 4u, 0x0030u); cl_cc[12] = 0x01u;
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cl_cc, sizeof(cl_cc)) == sizeof(cl_cc));
    (void)tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx));
    const uint32_t budget_before = br.diag_log_budget;
    br.acl_tx_diag_cnt = 32u; /* Suppress routine first-32 ACL diag; only SMP would spend budget */
    br.acl_rx_diag_cnt = 32u;
    const uint8_t cl_acl[12] = {0x02u, 0x30u, 0x20u, 7u, 0u, 3u, 0u, 0x06u, 0x00u, 0x05u, 0x04u, 0x99u};
    assert(tb376fc_bt_hci_bridge_feed_host_tx(&br, cl_acl, sizeof(cl_acl)) == 0u);
    assert(tb376fc_bt_hci_bridge_pop_uart_tx(&br, tx, sizeof(tx)) == sizeof(cl_acl));
    assert(memcmp(tx, cl_acl, sizeof(cl_acl)) == 0);
    assert(tb376fc_bt_hci_bridge_feed_uart_rx(&br, cl_acl, sizeof(cl_acl)) == sizeof(cl_acl));
    assert(tb376fc_bt_hci_bridge_pop_host_rx(&br, rx, sizeof(rx)) == sizeof(cl_acl));
    assert(memcmp(rx, cl_acl, sizeof(cl_acl)) == 0);
    assert(br.diag_log_budget == budget_before);
}

int main(void) {
    test_vsc_interception();
    test_standard_hci_and_acl_passthrough_fragmented();
    test_ibs_stripping_preserves_payload_fd_fe();
    test_qca_ext_scan_translation_and_downconvert();
    test_erroneous_data_rep_and_qca_vse_filter();
    test_olympic_le_scan_vsc_translation_and_mask_bit12();
    test_bt_fal_vsc_0xfce9_and_fff2();
    test_bt_le_and_classic_create_conn_translation();
    test_bt_ext_adv_0x2035_before_0x2036_reorder();
    test_bt_large_acl_bidir_burst_and_classic_ssp();
    test_bt_real_world_pairing_fixes_and_diag();
    test_bt_ble_hogp_orne_acl_fixes();
    test_bt_smp_public_own_addr_bridge();
    test_bt_a1_ble_hid_mouse_interval_and_conn_update_diag();
    test_bt_a2_foreground_active_scan_and_fe29_live_reapply();
    test_bt_a3_passkey_keyboard_rpa_fallback_and_lru();
    test_bt_pen_snoop_read_by_type_bounds_and_battery();
    test_smp_init_forced_public_deferred_2043_and_le_est_guards();
    test_smp_sc_capability_pairing_response_legacy_bridge();
    test_2043_foreground_burst_vs_background_coex_and_fal_adv();
    test_deferred_2043_err_sc_gamepad_rpa_and_non_smp_acl_guards();
    assert(g_log_lines > 0u);
    printf("PASS [test_bt_hci_bridge]: BT HCI BRIDGE UNIT TESTS PASSED (logs=%u diag=%u)\n", g_log_lines, g_diag_hits);
    return 0;
}
