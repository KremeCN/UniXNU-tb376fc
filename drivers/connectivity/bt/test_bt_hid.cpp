// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan Verification Suite for Bluetooth HID Engine (Tb376fcBtEngine)
#include "Tb376fcBtEngine.h"
#include "Tb376fcBtHidService.h"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

struct TestHarness {
    std::vector<std::string> logs;
    std::vector<std::vector<uint8_t>> kbdReports;
    std::vector<std::vector<uint8_t>> mouseReports;
    std::vector<std::vector<uint8_t>> consReports;

    static void onLog(void *ctx, const char *line) {
        static_cast<TestHarness *>(ctx)->logs.emplace_back(line);
    }
    static void onKbd(void *ctx, const uint8_t rpt[TB376FC_BT_ENG_KBD_REPORT_BYTES]) {
        static_cast<TestHarness *>(ctx)->kbdReports.emplace_back(rpt, rpt + TB376FC_BT_ENG_KBD_REPORT_BYTES);
    }
    static void onMouse(void *ctx, const uint8_t rpt[TB376FC_BT_ENG_MOUSE_REPORT_BYTES]) {
        static_cast<TestHarness *>(ctx)->mouseReports.emplace_back(rpt, rpt + TB376FC_BT_ENG_MOUSE_REPORT_BYTES);
    }
    static void onCons(void *ctx, const uint8_t rpt[TB376FC_BT_ENG_CONS_REPORT_BYTES]) {
        static_cast<TestHarness *>(ctx)->consReports.emplace_back(rpt, rpt + TB376FC_BT_ENG_CONS_REPORT_BYTES);
    }
    Tb376fcBtCallbacks callbacks() {
        Tb376fcBtCallbacks cb{};
        cb.ctx              = this;
        cb.onLogLine        = &onLog;
        cb.onKbdReport      = &onKbd;
        cb.onMouseReport    = &onMouse;
        cb.onConsumerReport = &onCons;
        return cb;
    }
};

void feedEvt(Tb376fcBtEngine *eng, uint8_t evtCode, const std::vector<uint8_t> &params, uint64_t nowMs, bool byteByByte = false) {
    std::vector<uint8_t> wire;
    wire.push_back(0x04U);
    wire.push_back(evtCode);
    wire.push_back(static_cast<uint8_t>(params.size()));
    wire.insert(wire.end(), params.begin(), params.end());
    if (byteByByte) {
        const uint8_t ibs[3] = { 0xFCU, 0xFDU, 0xFEU };
        tb376fc_bt_eng_feed_uart_rx(eng, ibs, 3U, nowMs);
        for (uint8_t b : wire) tb376fc_bt_eng_feed_uart_rx(eng, &b, 1U, nowMs);
    } else {
        tb376fc_bt_eng_feed_uart_rx(eng, wire.data(), wire.size(), nowMs);
    }
}

void feedCmdComplete(Tb376fcBtEngine *eng, uint16_t op, uint8_t status, const std::vector<uint8_t> &retExtra, uint64_t nowMs) {
    std::vector<uint8_t> p = { 0x01U, static_cast<uint8_t>(op & 0xFFU), static_cast<uint8_t>(op >> 8U), status };
    p.insert(p.end(), retExtra.begin(), retExtra.end());
    feedEvt(eng, 0x0EU, p, nowMs);
}

void feedAclL2cap(Tb376fcBtEngine *eng, uint16_t handle, uint16_t cid, const std::vector<uint8_t> &pdu, uint64_t nowMs, bool fragment = false) {
    std::vector<uint8_t> sdu(4U + pdu.size());
    sdu[0] = static_cast<uint8_t>(pdu.size() & 0xFFU);
    sdu[1] = static_cast<uint8_t>(pdu.size() >> 8U);
    sdu[2] = static_cast<uint8_t>(cid & 0xFFU);
    sdu[3] = static_cast<uint8_t>(cid >> 8U);
    if (!pdu.empty()) std::memcpy(sdu.data() + 4U, pdu.data(), pdu.size());

    if (!fragment || sdu.size() <= 6U) {
        std::vector<uint8_t> w(5U + sdu.size());
        w[0] = 0x02U;
        const uint16_t hf = static_cast<uint16_t>((handle & 0x0FFFU) | (0x02U << 12U));
        w[1] = static_cast<uint8_t>(hf & 0xFFU);
        w[2] = static_cast<uint8_t>(hf >> 8U);
        w[3] = static_cast<uint8_t>(sdu.size() & 0xFFU);
        w[4] = static_cast<uint8_t>(sdu.size() >> 8U);
        std::memcpy(w.data() + 5U, sdu.data(), sdu.size());
        tb376fc_bt_eng_feed_uart_rx(eng, w.data(), w.size(), nowMs);
    } else {
        const size_t split = sdu.size() / 2U;
        for (int part = 0; part < 2; ++part) {
            const size_t off = (part == 0) ? 0U : split;
            const size_t chunk = (part == 0) ? split : (sdu.size() - split);
            std::vector<uint8_t> w(5U + chunk);
            w[0] = 0x02U;
            const uint16_t hf = static_cast<uint16_t>((handle & 0x0FFFU) | ((part == 0 ? 0x02U : 0x01U) << 12U));
            w[1] = static_cast<uint8_t>(hf & 0xFFU);
            w[2] = static_cast<uint8_t>(hf >> 8U);
            w[3] = static_cast<uint8_t>(chunk & 0xFFU);
            w[4] = static_cast<uint8_t>(chunk >> 8U);
            std::memcpy(w.data() + 5U, sdu.data() + off, chunk);
            tb376fc_bt_eng_feed_uart_rx(eng, w.data(), w.size(), nowMs);
        }
    }
}

void testDescriptorsAndCryptoVectors() {
    assert(tb376fc_bt_eng_validate_hid_descriptor(tb376fc_bt_eng_kbd_consumer_descriptor, TB376FC_BT_ENG_KBD_CONS_DESC_BYTES) == TB376FC_BT_ENG_OK);
    assert(tb376fc_bt_eng_validate_hid_descriptor(tb376fc_bt_eng_mouse_pointer_descriptor, TB376FC_BT_ENG_MOUSE_DESC_BYTES) == TB376FC_BT_ENG_OK);

    // Ensure forbidden Consumer Menu (0x0C / 0x40) is strictly rejected!
    const uint8_t badMenuDesc[] = { 0x05U, 0x0CU, 0x09U, 0x01U, 0xA1U, 0x01U, 0x09U, 0x40U, 0xC0U };
    assert(tb376fc_bt_eng_validate_hid_descriptor(badMenuDesc, sizeof(badMenuDesc)) == TB376FC_BT_ENG_ERR_FORBIDDEN_MENU);

    // FIPS-197 Appendix B AES-128 vector
    const uint8_t fipsKey[16]   = {0x2b,0x7e,0x15,0x16,0x28,0xae,0xd2,0xa6,0xab,0xf7,0x15,0x88,0x09,0xcf,0x4f,0x3c};
    const uint8_t fipsPlain[16] = {0x32,0x43,0xf6,0xa8,0x88,0x5a,0x30,0x8d,0x31,0x31,0x98,0xa2,0xe0,0x37,0x07,0x34};
    const uint8_t fipsExp[16]   = {0x39,0x25,0x84,0x1d,0x02,0xdc,0x09,0xfb,0xdc,0x11,0x85,0x97,0x19,0x6a,0x0b,0x32};
    uint8_t fipsOut[16] = {};
    tb376fc_bt_eng_aes128_be(fipsKey, fipsPlain, fipsOut);
    assert(std::memcmp(fipsOut, fipsExp, 16U) == 0);

    // Bluetooth Core Spec Vol 3 Part H Appendix D.1 c1 & D.2 s1 official vectors (LE wire order)
    const uint8_t kZero[16] = {0};
    const uint8_t rLe[16]   = {0xE0,0x2E,0x70,0xC6,0x4E,0x27,0x88,0x63,0x0E,0x6F,0xAD,0x56,0x21,0xD5,0x83,0x57};
    const uint8_t preq[7]   = {0x01,0x01,0x00,0x00,0x10,0x07,0x07};
    const uint8_t pres[7]   = {0x02,0x03,0x00,0x00,0x08,0x00,0x05};
    const uint8_t iaLe[6]   = {0xA6,0xA5,0xA4,0xA3,0xA2,0xA1};
    const uint8_t raLe[6]   = {0xB6,0xB5,0xB4,0xB3,0xB2,0xB1};
    const uint8_t expC1[16] = {0x86,0x3B,0xF1,0xBE,0xC5,0x4D,0xA7,0xD2,0xEA,0x88,0x89,0x87,0xEF,0x3F,0x1E,0x1E};
    uint8_t gotC1[16] = {};
    tb376fc_bt_eng_smp_c1_le(kZero, rLe, preq, pres, 1U, iaLe, 0U, raLe, gotC1);
    assert(std::memcmp(gotC1, expC1, 16U) == 0);

    const uint8_t r1Le[16]  = {0x88,0x77,0x66,0x55,0x44,0x33,0x22,0x11,0x09,0xA0,0xB0,0xC0,0xD0,0xE0,0xF0,0x00};
    const uint8_t r2Le[16]  = {0x00,0xFF,0xEE,0xDD,0xCC,0xBB,0xAA,0x99,0x08,0x07,0x06,0x05,0x04,0x03,0x02,0x01};
    const uint8_t expS1[16] = {0x62,0xA0,0x6D,0x79,0xAE,0x16,0x42,0x5B,0x9B,0xF4,0xB0,0xE8,0xF0,0xE1,0x1F,0x9A};
    uint8_t gotS1[16] = {};
    tb376fc_bt_eng_smp_s1_le(kZero, r1Le, r2Le, gotS1);
    assert(std::memcmp(gotS1, expS1, 16U) == 0);
    std::printf("[PASS] HID descriptors & FIPS-197 / Bluetooth SMP c1+s1 vectors\n");
}

} // namespace

namespace {

uint16_t drainNextCmd(Tb376fcBtEngine *eng) {
    uint8_t wire[288];
    uint16_t wlen = 0U;
    if (!tb376fc_bt_eng_pop_tx(eng, wire, sizeof(wire), &wlen)) return 0U;
    assert(wire[0] == 0x01U && wlen >= 4U);
    return static_cast<uint16_t>(wire[1] | (static_cast<uint16_t>(wire[2]) << 8U));
}

std::vector<uint8_t> drainNextAclL2cap(Tb376fcBtEngine *eng, uint16_t *outCid) {
    uint8_t wire[288];
    uint16_t wlen = 0U;
    if (!tb376fc_bt_eng_pop_tx(eng, wire, sizeof(wire), &wlen)) return {};
    assert(wire[0] == 0x02U && wlen >= 9U);
    const uint16_t pduLen = static_cast<uint16_t>(wire[5] | (static_cast<uint16_t>(wire[6]) << 8U));
    *outCid = static_cast<uint16_t>(wire[7] | (static_cast<uint16_t>(wire[8]) << 8U));
    return std::vector<uint8_t>(wire + 9U, wire + 9U + pduLen);
}

void testScanBleHogpAndClassicHid() {
    TestHarness th{};
    Tb376fcBtEngine eng{};
    const uint8_t localBd[6] = { 0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02 };
    const Tb376fcBtCallbacks cb = th.callbacks();
    tb376fc_bt_eng_engine_init(&eng, localBd, 0x12345678ULL, &cb);
    eng.bleScanWindowMs = 500U;

    // 1. Run Post-FW HCI Init Sequence -> BLE Extended Active Scan
    uint64_t t = 100ULL;
    tb376fc_bt_eng_start_post_fw_init(&eng, t);
    assert(drainNextCmd(&eng) == 0x0C01U); feedCmdComplete(&eng, 0x0C01U, 0U, {}, t += 5);
    assert(drainNextCmd(&eng) == 0x2001U); feedCmdComplete(&eng, 0x2001U, 0U, {}, t += 5);
    assert(drainNextCmd(&eng) == 0x0C56U); feedCmdComplete(&eng, 0x0C56U, 0U, {}, t += 5);
    assert(drainNextCmd(&eng) == 0x0C45U); feedCmdComplete(&eng, 0x0C45U, 0U, {}, t += 5);
    assert(drainNextCmd(&eng) == 0x0C6DU); feedCmdComplete(&eng, 0x0C6DU, 0U, {}, t += 5);
    assert(drainNextCmd(&eng) == 0x2002U); feedCmdComplete(&eng, 0x2002U, 0U, {0xFB, 0x00, 0x08}, t += 5);
    assert(drainNextCmd(&eng) == 0x1005U); feedCmdComplete(&eng, 0x1005U, 0U, {0x53, 0x01, 0x40, 0x08, 0x00, 0x08, 0x00}, t += 5);
    assert(drainNextCmd(&eng) == 0x2003U); feedCmdComplete(&eng, 0x2003U, 0U, {0xFF, 0x1F, 0,0,0,0,0,0}, t += 5); // ExtAdv supported!
    assert(drainNextCmd(&eng) == 0x2005U); feedCmdComplete(&eng, 0x2005U, 0U, {}, t += 5);
    assert(eng.initDone == 1U && eng.useExtScan == 1U);

    // Scanner automatically enters Extended Scan Params (0x2041) -> Extended Scan Enable (0x2042)
    assert(drainNextCmd(&eng) == 0x2041U); feedCmdComplete(&eng, 0x2041U, 0U, {}, t += 5);
    assert(drainNextCmd(&eng) == 0x2042U); feedCmdComplete(&eng, 0x2042U, 0U, {}, t += 5);
    assert(eng.scanState == TB376FC_BT_ENG_SCAN_BLE_ACTIVE);

    // 2. Feed LE_Extended_Advertising_Report (0x0D) for BLE Mouse (UUID 0x1812, Appearance 0x03C2, Shortened Name)
    //    followed by Legacy LE_Advertising_Report (0x02) SCAN_RSP upgrading to Complete Name -> verify deduplication!
    std::vector<uint8_t> extAdv = {
        0x0DU, 0x01U,             // subevent=0x0D, num=1
        0x13U, 0x00U,             // connectable + scannable + legacy
        0x01U,                    // random addr
        0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0xC6U, // test static-random peer BD_ADDR
        0x01U, 0x00U, 0xFFU, 0x04U, static_cast<uint8_t>(-52), 0x00U, 0x00U,
        0x00U, 0,0,0,0,0,0,
        12U,                      // Data_Length = 12
        0x03U, 0x03U, 0x12U, 0x18U, // Complete UUID16: 0x1812 (HOGP)
        0x03U, 0x19U, 0xC2U, 0x03U, // Appearance: 0x03C2 (Mouse)
        0x03U, 0x08U, 'M', 'X'      // Shortened name "MX"
    };
    feedEvt(&eng, 0x3EU, extAdv, t += 10, /*byteByByte=*/true);

    std::vector<uint8_t> legScanRsp = {
        0x02U, 0x01U, 0x04U, 0x01U, // subevent=0x02, num=1, SCAN_RSP, random
        0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0xC6U,
        11U, 0x0AU, 0x09U, 'M','X',' ','M','a','s','t','e','r',
        static_cast<uint8_t>(-50)
    };
    feedEvt(&eng, 0x3EU, legScanRsp, t += 10);
    assert(eng.devCount == 1U);
    assert(std::string(eng.devs[0].name) == "MX Master");
    assert(eng.devs[0].isHid == 1U && eng.devs[0].hasHogp1812 == 1U);

    // 3. Advance past BLE scan window -> BLE scan disabled -> Classic GIAC Inquiry -> EIR Keyboard + RNR
    tb376fc_bt_eng_tick(&eng, t += 600);
    assert(drainNextCmd(&eng) == 0x2042U); feedCmdComplete(&eng, 0x2042U, 0U, {}, t += 5);
    assert(drainNextCmd(&eng) == 0x0401U); // Classic HCI_Inquiry (GIAC 0x9E8B33)
    feedEvt(&eng, 0x0FU, {0x00U, 0x01U, 0x01U, 0x04U}, t += 5); // Command_Status(Inquiry)

    std::vector<uint8_t> eirEvt(255U, 0U);
    eirEvt[0] = 1U;
    const uint8_t kbdMac[6] = { 0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x33 };
    std::memcpy(eirEvt.data() + 1U, kbdMac, 6U);
    eirEvt[9] = 0x40U; eirEvt[10] = 0x25U; eirEvt[11] = 0x00U; // CoD 0x002540 (Peripheral Keyboard)
    eirEvt[14] = static_cast<uint8_t>(-61);
    const uint8_t eirTlv[] = { 0x03U, 0x03U, 0x24U, 0x11U, 0x0CU, 0x09U, 'K','e','y','c','h','r','o','n',' ','K','3' };
    std::memcpy(eirEvt.data() + 15U, eirTlv, sizeof(eirTlv));
    feedEvt(&eng, 0x2FU, eirEvt, t += 50);
    feedEvt(&eng, 0x01U, {0x00U}, t += 50); // Inquiry_Complete
    assert(eng.devCount == 2U && tb376fc_bt_eng_get_scan_count() == 2U);
    assert(!tb376fc_bt_eng_is_busy(&eng)); // Idle-sleep reached cleanly!

    // 4. Connect to "MX Master" BLE Mouse -> SMP Just-Works -> GATT Discovery (12-bit Mouse + Kbd) -> Inject!
    char reply[1024] = {};
    tb376fc_bt_eng_handle_control_cmd(&eng, "CONNECT_NAME MX", t += 10, reply, sizeof(reply), nullptr);
    assert(drainNextCmd(&eng) == 0x2043U); // LE_Extended_Create_Connection!
    feedEvt(&eng, 0x0FU, {0x00U, 0x01U, 0x43U, 0x20U}, t += 5);
    std::vector<uint8_t> enhConn(30U, 0U);
    enhConn[0] = 0x0AU; enhConn[1] = 0x00U; enhConn[2] = 0x40U; enhConn[3] = 0x00U; enhConn[5] = 0x01U;
    std::memcpy(enhConn.data() + 6U, eng.devs[0].bdAddr, 6U);
    feedEvt(&eng, 0x3EU, enhConn, t += 10);

    // SMP Just-Works handshake on CID 0x0006
    uint16_t cid = 0U;
    auto preq = drainNextAclL2cap(&eng, &cid);
    assert(cid == 0x0006U && preq.size() == 7U && preq[0] == 0x01U);
    std::vector<uint8_t> pres = { 0x02U, 0x03U, 0x00U, 0x01U, 0x10U, 0x00U, 0x01U };
    feedAclL2cap(&eng, 0x0040U, 0x0006U, pres, t += 5);
    auto mConf = drainNextAclL2cap(&eng, &cid);
    assert(cid == 0x0006U && mConf[0] == 0x03U);

    const uint8_t kZero[16] = {0};
    const uint8_t sRand[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
    uint8_t sConfBytes[16] = {};
    tb376fc_bt_eng_smp_c1_le(kZero, sRand, preq.data(), pres.data(), 1U, eng.localRandAddr, 1U, eng.connPeerAddr, sConfBytes);
    std::vector<uint8_t> sConf = {0x03U}; sConf.insert(sConf.end(), sConfBytes, sConfBytes + 16U);
    feedAclL2cap(&eng, 0x0040U, 0x0006U, sConf, t += 5);

    auto mRand = drainNextAclL2cap(&eng, &cid);
    assert(cid == 0x0006U && mRand[0] == 0x04U);
    std::vector<uint8_t> sRandPdu = {0x04U}; sRandPdu.insert(sRandPdu.end(), sRand, sRand + 16U);
    feedAclL2cap(&eng, 0x0040U, 0x0006U, sRandPdu, t += 5);

    assert(drainNextCmd(&eng) == 0x2019U); // LE_Enable_Encryption!
    feedEvt(&eng, 0x0FU, {0x00U, 0x01U, 0x19U, 0x20U}, t += 5);
    feedEvt(&eng, 0x08U, {0x00U, 0x40U, 0x00U, 0x01U}, t += 5); // Encryption_Change(Encrypted=1)
    assert(eng.smpPairingsOk == 1U);

    // GATT Discovery: MTU -> Primary Service 0x1812 -> Chars (ReportMap 0x0012, Mouse Report 0x0015, Kbd Report 0x0019)
    auto mtuReq = drainNextAclL2cap(&eng, &cid); assert(cid == 0x0004U && mtuReq[0] == 0x02U);
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {0x03U, 0xF7U, 0x00U}, t += 5);

    auto svcReq = drainNextAclL2cap(&eng, &cid); assert(svcReq[0] == 0x10U);
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {0x11U, 0x06U, 0x10U, 0x00U, 0x1FU, 0x00U, 0x12U, 0x18U}, t += 5);
    auto svcReq2 = drainNextAclL2cap(&eng, &cid); assert(svcReq2[0] == 0x10U);
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {0x01U, 0x10U, 0x20U, 0x00U, 0x0AU}, t += 5);

    auto chReq = drainNextAclL2cap(&eng, &cid); assert(chReq[0] == 0x08U);
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {
        0x09U, 0x07U,
        0x11U, 0x00U, 0x02U, 0x12U, 0x00U, 0x4BU, 0x2AU, // Report Map val=0x0012
        0x14U, 0x00U, 0x12U, 0x15U, 0x00U, 0x4DU, 0x2AU, // Mouse Report val=0x0015 (Notify)
        0x18U, 0x00U, 0x12U, 0x19U, 0x00U, 0x4DU, 0x2AU  // Kbd Report val=0x0019 (Notify)
    }, t += 5, /*fragment=*/true);
    auto chReq2 = drainNextAclL2cap(&eng, &cid); assert(chReq2[0] == 0x08U);
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {0x01U, 0x08U, 0x19U, 0x00U, 0x0AU}, t += 5);

    // 12-bit Logitech-style Mouse (Report ID 2: 8b buttons, 12b X, 12b Y, 8b Wheel) + Kbd (Report ID 1)
    const std::vector<uint8_t> rptMap12 = {
        0x0BU, // ATT_Read_Rsp
        0x05U,0x01U, 0x09U,0x02U, 0xA1U,0x01U, 0x85U,0x02U, 0x09U,0x01U, 0xA1U,0x00U,
        0x05U,0x09U, 0x19U,0x01U, 0x29U,0x08U, 0x15U,0x00U, 0x25U,0x01U, 0x95U,0x08U, 0x75U,0x01U, 0x81U,0x02U,
        0x05U,0x01U, 0x16U,0x01U,0xF8U, 0x26U,0xFFU,0x07U, 0x75U,0x0CU, 0x95U,0x02U, 0x09U,0x30U, 0x09U,0x31U, 0x81U,0x06U,
        0x15U,0x81U, 0x25U,0x7FU, 0x75U,0x08U, 0x95U,0x01U, 0x09U,0x38U, 0x81U,0x06U, 0xC0U, 0xC0U,
        0x05U,0x01U, 0x09U,0x06U, 0xA1U,0x01U, 0x85U,0x01U, 0x05U,0x07U, 0x19U,0xE0U, 0x29U,0xE7U,
        0x75U,0x01U, 0x95U,0x08U, 0x81U,0x02U, 0x75U,0x08U, 0x95U,0x01U, 0x81U,0x01U, 0x75U,0x08U, 0x95U,0x06U, 0x81U,0x00U, 0xC0U
    };
    auto mapReq = drainNextAclL2cap(&eng, &cid); assert(mapReq[0] == 0x0AU);
    feedAclL2cap(&eng, 0x0040U, 0x0004U, rptMap12, t += 5);

    // Descriptor discovery + Report Reference reads + CCCD writes
    auto fi1 = drainNextAclL2cap(&eng, &cid); assert(fi1[0] == 0x04U);
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {0x05U, 0x01U, 0x16U,0x00U,0x02U,0x29U, 0x17U,0x00U,0x08U,0x29U}, t += 5);
    auto fi2 = drainNextAclL2cap(&eng, &cid); assert(fi2[0] == 0x04U);
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {0x05U, 0x01U, 0x1AU,0x00U,0x02U,0x29U, 0x1BU,0x00U,0x08U,0x29U, 0x1FU,0x00U,0x00U,0x29U}, t += 5);

    auto rr1 = drainNextAclL2cap(&eng, &cid); assert(rr1[0] == 0x0AU);
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {0x0BU, 0x02U, 0x01U}, t += 5); // Report ID 2, Input
    auto rr2 = drainNextAclL2cap(&eng, &cid); assert(rr2[0] == 0x0AU);
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {0x0BU, 0x01U, 0x01U}, t += 5); // Report ID 1, Input

    auto wr1 = drainNextAclL2cap(&eng, &cid); assert(wr1[0] == 0x12U);
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {0x13U}, t += 5);
    auto wr2 = drainNextAclL2cap(&eng, &cid); assert(wr2[0] == 0x12U);
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {0x13U}, t += 5);
    assert(eng.connState == TB376FC_BT_ENG_CONN_BLE_READY && tb376fc_bt_eng_get_hid_connected() == 1U);

    // Send 12-bit Mouse Notification on handle 0x0015: btn=0x01, dx=-15 (0xFF1), dy=+42 (0x02A), wheel=-3 (0xFD)
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {0x1BU, 0x15U, 0x00U, 0x01U, 0xF1U, 0xAFU, 0x02U, 0xFDU}, t += 5);
    assert(th.mouseReports.size() == 1U);
    const int16_t gotDx = static_cast<int16_t>(th.mouseReports[0][2] | (th.mouseReports[0][3] << 8U));
    const int16_t gotDy = static_cast<int16_t>(th.mouseReports[0][4] | (th.mouseReports[0][5] << 8U));
    assert(th.mouseReports[0][0] == 0x02U && th.mouseReports[0][1] == 0x01U);
    assert(gotDx == -15 && gotDy == 42 && static_cast<int8_t>(th.mouseReports[0][6]) == -3);

    // Send Keyboard Notification on handle 0x0019: LeftShift (0x02) + 'a' (0x04)
    feedAclL2cap(&eng, 0x0040U, 0x0004U, {0x1BU, 0x19U, 0x00U, 0x02U, 0x00U, 0x04U, 0,0,0,0,0}, t += 5);
    assert(th.kbdReports.size() == 1U && th.kbdReports[0][1] == 0x02U && th.kbdReports[0][3] == 0x04U);

    // 5. Verify Classic HIDP SSP + L2CAP 0x0011/0x0013 + HIDP 0xA1 & Shadow HCI vendor 0xFCxx absorber
    feedEvt(&eng, 0x05U, {0x00U, 0x40U, 0x00U, 0x13U}, t += 5); // Disconnect BLE
    tb376fc_bt_eng_connect_addr(&eng, kbdMac, 0U, 0U, t += 5);
    assert(drainNextCmd(&eng) == 0x0405U);
    feedEvt(&eng, 0x0FU, {0x00U, 0x01U, 0x05U, 0x04U}, t += 2);
    feedEvt(&eng, 0x03U, {0x00U, 0x51U, 0x00U, 0xAA,0xBB,0xCC,0x11,0x22,0x33, 0x01U, 0x00U}, t += 10);
    assert(drainNextCmd(&eng) == 0x0411U);
    feedEvt(&eng, 0x0FU, {0x00U, 0x01U, 0x11U, 0x04U}, t += 2);
    feedEvt(&eng, 0x17U, {0xAA,0xBB,0xCC,0x11,0x22,0x33}, t += 5);
    assert(drainNextCmd(&eng) == 0x040CU);
    feedCmdComplete(&eng, 0x040CU, 0U, {0xAA,0xBB,0xCC,0x11,0x22,0x33}, t += 2);
    feedEvt(&eng, 0x31U, {0xAA,0xBB,0xCC,0x11,0x22,0x33}, t += 5);
    assert(drainNextCmd(&eng) == 0x042BU);
    feedCmdComplete(&eng, 0x042BU, 0U, {0xAA,0xBB,0xCC,0x11,0x22,0x33}, t += 2);
    feedEvt(&eng, 0x33U, {0xAA,0xBB,0xCC,0x11,0x22,0x33, 0,0,0,0}, t += 5);
    assert(drainNextCmd(&eng) == 0x042CU);
    feedCmdComplete(&eng, 0x042CU, 0U, {0xAA,0xBB,0xCC,0x11,0x22,0x33}, t += 2);
    feedEvt(&eng, 0x06U, {0x00U, 0x51U, 0x00U}, t += 5);
    assert(drainNextCmd(&eng) == 0x0413U);
    feedEvt(&eng, 0x0FU, {0x00U, 0x01U, 0x13U, 0x04U}, t += 2);
    feedEvt(&eng, 0x08U, {0x00U, 0x51U, 0x00U, 0x01U}, t += 5);

    auto cOpen = drainNextAclL2cap(&eng, &cid); assert(cid == 0x0001U && cOpen[0] == 0x02U);
    feedAclL2cap(&eng, 0x0051U, 0x0001U, {0x03U, cOpen[1], 8,0, 0x60,0x00, 0x40,0x00, 0,0, 0,0}, t += 5);
    auto cCfg = drainNextAclL2cap(&eng, &cid); assert(cCfg[0] == 0x04U);
    feedAclL2cap(&eng, 0x0051U, 0x0001U, {0x05U, cCfg[1], 6,0, 0x40,0x00, 0,0, 0,0}, t += 5);
    feedAclL2cap(&eng, 0x0051U, 0x0001U, {0x04U, 9, 8,0, 0x40,0x00, 0,0, 1,2,0,1}, t += 5);
    (void)drainNextAclL2cap(&eng, &cid); // Cfg Rsp

    auto iOpen = drainNextAclL2cap(&eng, &cid); assert(cid == 0x0001U && iOpen[0] == 0x02U);
    feedAclL2cap(&eng, 0x0051U, 0x0001U, {0x03U, iOpen[1], 8,0, 0x61,0x00, 0x41,0x00, 0,0, 0,0}, t += 5);
    auto iCfg = drainNextAclL2cap(&eng, &cid); assert(iCfg[0] == 0x04U);
    feedAclL2cap(&eng, 0x0051U, 0x0001U, {0x05U, iCfg[1], 6,0, 0x41,0x00, 0,0, 0,0}, t += 5);
    feedAclL2cap(&eng, 0x0051U, 0x0001U, {0x04U, 10, 8,0, 0x41,0x00, 0,0, 1,2,0,1}, t += 5);
    (void)drainNextAclL2cap(&eng, &cid);
    assert(eng.connState == TB376FC_BT_ENG_CONN_CLASSIC_READY);

    // Send Classic HIDP 0xA1 Keyboard report (Report ID 1: Enter 0x28) + Consumer report (0x00E9 VolUp, 0x0040 Menu ignored!)
    feedAclL2cap(&eng, 0x0051U, 0x0041U, {0xA1U, 0x01U, 0x00U, 0x00U, 0x28U, 0,0,0,0,0}, t += 5);
    assert(th.kbdReports.size() == 2U && th.kbdReports[1][3] == 0x28U);
    feedAclL2cap(&eng, 0x0051U, 0x0041U, {0xA1U, 0x03U, 0xE9U, 0x00U}, t += 5);
    assert(th.consReports.size() == 1U && th.consReports[0][1] == TB376FC_BT_ENG_MEDIA_VOL_UP);
    feedAclL2cap(&eng, 0x0051U, 0x0041U, {0xA1U, 0x03U, 0x40U, 0x00U}, t += 5); // Forbidden Menu -> 0x00!
    assert(th.consReports.size() == 2U && th.consReports[1][1] == 0x00U);

    // Shadow HCI Responder test: Broadcom 0xFC18 vendor opcode + LE Scan replay
    uint8_t shOut[512] = {};
    const uint8_t bcmVendor[6] = { 0x01U, 0x18U, 0xFCU, 0x02U, 0x00U, 0x00U };
    assert(tb376fc_bt_eng_shadow_hci_handle_cmd(&eng, bcmVendor, sizeof(bcmVendor), shOut, sizeof(shOut)) == 7U);
    assert(shOut[0] == 0x04U && shOut[1] == 0x0EU && shOut[6] == 0x00U);
    const uint8_t shScanEn[6] = { 0x01U, 0x0CU, 0x20U, 0x02U, 0x01U, 0x00U };
    assert(tb376fc_bt_eng_shadow_hci_handle_cmd(&eng, shScanEn, sizeof(shScanEn), shOut, sizeof(shOut)) > 20U);

    const int jlen = tb376fc_bt_eng_format_status_json(&eng, reply, sizeof(reply));
    assert(jlen > 80 && std::strstr(reply, "MX Master") != nullptr && std::strstr(reply, "Keychron K3") != nullptr);
    std::printf("[PASS] BLE Extended+Legacy Scan, Classic GIAC+EIR, SMP+GATT HOGP (12-bit mouse + kbd), Classic HIDP & Shadow HCI\n");
}

void testBtHidServiceTeardownLifecycleGuard() {
    struct MockLock {
        bool locked{false};
        uint32_t lockCount{0U};
    };
    auto lockFn = [](MockLock *lk) {
        assert(lk != nullptr && !lk->locked);
        lk->locked = true;
        lk->lockCount++;
    };
    auto unlockFn = [](MockLock *lk) {
        assert(lk != nullptr && lk->locked);
        lk->locked = false;
    };

    struct MockBtHidSvc {
        int refCount{1};
        bool baseStarted{true};
        bool iohidStopped{false};
        uint32_t reportsEmitted{0U};
        MockLock reportLock{};
        bool *destroyedFlag{nullptr};

        void retain() {
            assert(refCount > 0);
            refCount++;
        }
        void release() {
            assert(refCount > 0);
            if (--refCount == 0) {
                if (destroyedFlag) *destroyedFlag = true;
                delete this;
            }
        }
        void stop() {
            tb376fc_bt_hid_mark_stopped_locked(&reportLock, &baseStarted,
                [](MockLock *l) { assert(!l->locked); l->locked = true; l->lockCount++; },
                [](MockLock *l) { assert(l->locked); l->locked = false; });
            iohidStopped = true;
        }
        int emitReport() {
            return tb376fc_bt_hid_emit_locked(&reportLock, &baseStarted,
                [](MockLock *l) { assert(!l->locked); l->locked = true; l->lockCount++; },
                [](MockLock *l) { assert(l->locked); l->locked = false; },
                [&]() -> int {
                    assert(!iohidStopped); // Must NEVER touch IOHIDDevice after stop()!
                    reportsEmitted++;
                    return 0;
                });
        }
    };

    MockLock svcLock{};
    bool destroyed = false;
    MockBtHidSvc *slot = new MockBtHidSvc();
    slot->destroyedFlag = &destroyed;

    // 1. Active acquire -> emit -> release succeeds cleanly
    MockBtHidSvc *held1 = tb376fc_bt_hid_acquire_service_locked(&svcLock, &slot, lockFn, unlockFn);
    assert(held1 == slot && held1->refCount == 2);
    assert(held1->emitReport() == 0 && held1->reportsEmitted == 1U);
    held1->release();
    assert(!destroyed && slot->refCount == 1);

    // 2. Interleaved teardown race: injector acquires ref, stop_services nulls slot + stops + releases,
    //    then injector tries emitReport() -> must stay alive (0 UAF), skip handleReport (-1), and free on release!
    MockBtHidSvc *inflight = tb376fc_bt_hid_acquire_service_locked(&svcLock, &slot, lockFn, unlockFn);
    assert(inflight != nullptr && inflight->refCount == 2);

    lockFn(&svcLock);
    MockBtHidSvc *victim = slot;
    slot = nullptr;
    unlockFn(&svcLock);
    victim->stop();
    victim->release();
    assert(!destroyed && inflight->refCount == 1 && inflight->iohidStopped);

    // Subsequent acquire sees empty slot cleanly
    assert(tb376fc_bt_hid_acquire_service_locked(&svcLock, &slot, lockFn, unlockFn) == nullptr);

    // In-flight injector safely skips handleReport (baseStarted == false) and frees last reference
    assert(inflight->emitReport() == -1 && inflight->reportsEmitted == 1U);
    inflight->release();
    assert(destroyed);

    // 3. Null lock edge case on mark_stopped_locked still clears baseStarted safely
    bool startedNoLock = true;
    tb376fc_bt_hid_mark_stopped_locked(static_cast<MockLock *>(nullptr), &startedNoLock, lockFn, unlockFn);
    assert(!startedNoLock);
    std::printf("[PASS] BT HID service stop/inject retain-release teardown guard (0 UAF)\n");
}

static void testAclWrapAndReportMapBounds() {
    /* 1. tb376fc_bt_eng_pack_acl must reject 16-bit wrapping pduLen values cleanly */
    const uint8_t dummyPdu[4] = { 0x01U, 0x02U, 0x03U, 0x04U };
    uint8_t smallWire[16] = {};
    uint16_t outLen = 0xAAAAU;
    const uint16_t badPackLens[] = { 0xFFF7U, 0xFFF8U, 0xFFFCU, 0xFFFFU };
    for (uint16_t badLen : badPackLens) {
        assert(tb376fc_bt_eng_pack_acl(
                   0x0040U, 0x00U, 0x0004U, dummyPdu, badLen,
                   smallWire, sizeof(smallWire), &outLen) == TB376FC_BT_ENG_ERR_OVERFLOW);
        assert(outLen == 0xAAAAU);
    }

    /* 2. handleAclPacket must reject 16-bit wrapping L2CAP lengths (0xfffc..0xffff) on 4-byte ACL frames */
    Tb376fcBtEngine eng;
    const uint8_t localMac[6] = { 0xFEU, 0xC2U, 0x36U, 0x72U, 0x44U, 0x50U };
    tb376fc_bt_eng_engine_init(&eng, localMac, 0xCAFEBABE12345678ULL, nullptr);
    eng.connHandle = 0x0040U;
    eng.connState  = TB376FC_BT_ENG_CONN_GATT_REPORT_MAP;
    eng.connIsBle  = 1U;

    const uint16_t wrapL2Lens[] = { 0xFFFCU, 0xFFFDU, 0xFFFEU, 0xFFFFU };
    const uint16_t targetCids[] = { 0x0001U, 0x0004U, 0x0006U };
    const uint8_t  pbFlags[]    = { 0x00U, 0x02U };
    for (uint8_t pb : pbFlags) {
        for (uint16_t cid : targetCids) {
            for (uint16_t l2Len : wrapL2Lens) {
                uint8_t wire[9];
                const uint16_t hf = static_cast<uint16_t>(0x0040U | (static_cast<uint16_t>(pb) << 12U));
                wire[0] = 0x02U; /* H4 ACL */
                wire[1] = static_cast<uint8_t>(hf & 0xFFU);
                wire[2] = static_cast<uint8_t>(hf >> 8U);
                wire[3] = 0x04U; /* aclLen = 4 */
                wire[4] = 0x00U;
                wire[5] = static_cast<uint8_t>(l2Len & 0xFFU);
                wire[6] = static_cast<uint8_t>(l2Len >> 8U);
                wire[7] = static_cast<uint8_t>(cid & 0xFFU);
                wire[8] = static_cast<uint8_t>(cid >> 8U);
                tb376fc_bt_eng_feed_uart_rx(&eng, wire, sizeof(wire), 1000ULL);
                assert(eng.aclReasmLen == 0U);
                assert(eng.aclReasmHave == 0U);
                assert(eng.txCount == 0U);
                assert(eng.reportMapLen == 0U);
            }
        }
    }

    /* 3. tb376fc_bt_eng_parse_report_map must bound huge 32-bit reportCount / reportSize without spinning */
    const uint8_t hostileMap[] = {
        0x05U, 0x01U,                         /* Usage Page (Generic Desktop) */
        0x09U, 0x02U,                         /* Usage (Mouse) */
        0xA1U, 0x01U,                         /* Collection (Application) */
        0x85U, 0x02U,                         /*   Report ID (2) */
        0x09U, 0x30U,                         /*   Usage (X) */
        0x09U, 0x31U,                         /*   Usage (Y) */
        0x75U, 0x08U,                         /*   Report Size (8) */
        0x97U, 0xFFU, 0xFFU, 0xFFU, 0xFFU,    /*   Report Count (0xFFFFFFFF) */
        0x81U, 0x06U,                         /*   Input (Data, Var, Rel) -> must skip, 0 spin */
        0x05U, 0x0CU,                         /*   Usage Page (Consumer) */
        0x0AU, 0x38U, 0x02U,                  /*   Usage (AC Pan) */
        0x81U, 0x06U,                         /*   Input (Data, Var, Rel) -> must skip, 0 spin */
        0x05U, 0x01U,                         /*   Usage Page (Generic Desktop) */
        0x1BU, 0xFFU, 0xFFU, 0xFFU, 0xFFU,    /*   Usage Min (0xFFFFFFFF) */
        0x2BU, 0xFFU, 0xFFU, 0xFFU, 0xFFU,    /*   Usage Max (0xFFFFFFFF) */
        0x76U, 0x08U, 0x01U,                  /*   Report Size (264 -> exceeds 32b max) */
        0x95U, 0x02U,                         /*   Report Count (2) */
        0x81U, 0x06U,                         /*   Input (Data, Var, Rel) -> must skip */
        0xC0U                                 /* End Collection */
    };
    Tb376fcBtHidLayout badLayout;
    tb376fc_bt_eng_parse_report_map(hostileMap, sizeof(hostileMap), &badLayout);
    assert(badLayout.mouse.present == 0U);
    assert(badLayout.mouse.xyBits == 0U);
    assert(badLayout.mouse.panBits == 0U);

    std::printf("[PASS] BT ACL 16-bit wrap rejection & HID Report Map reportCount/reportSize bounds\n");
}

static void testReportIdLessHogpCmdCreditsHandleZeroAndTxQueueCap() {
    TestHarness th{};
    Tb376fcBtEngine eng{};
    const uint8_t localBd[6] = { 0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02 };
    const Tb376fcBtCallbacks cb = th.callbacks();
    tb376fc_bt_eng_engine_init(&eng, localBd, 0x99887766ULL, &cb);
    assert(eng.connHandle == TB376FC_BT_ENG_CONN_HANDLE_NONE);

    /* 1. BLE HOGP Report-ID-less 7B Keyboard MUST route to Keyboard (NOT 16-bit Mouse)! */
    const uint8_t kbdNoIdMap[] = {
        0x05U,0x01U, 0x09U,0x06U, 0xA1U,0x01U,
        0x05U,0x07U, 0x19U,0xE0U, 0x29U,0xE7U, 0x75U,0x01U, 0x95U,0x08U, 0x81U,0x02U,
        0x75U,0x08U, 0x95U,0x06U, 0x15U,0x00U, 0x25U,0x65U, 0x19U,0x00U, 0x29U,0x65U, 0x81U,0x00U,
        0xC0U
    };
    tb376fc_bt_eng_parse_report_map(kbdNoIdMap, sizeof(kbdNoIdMap), &eng.hidLayout);
    assert(eng.hidLayout.parsedFromMap == 1U && eng.hidLayout.usesReportIds == 0U);
    assert(eng.hidLayout.kbdPresent == 1U && eng.hidLayout.kbdReportId == 0U);
    assert(eng.hidLayout.consPresent == 0U && eng.hidLayout.mouse.present == 0U);

    const uint8_t kbd7b[7] = { 0x02U, 0x04U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U }; /* LShift + 'a' */
    assert(tb376fc_bt_eng_translate_hid_input(&eng, 0x2A4DU, 0U, kbd7b, sizeof(kbd7b)) == TB376FC_BT_ENG_OK);
    assert(th.kbdReports.size() == 1U && th.mouseReports.empty());
    assert(th.kbdReports[0][1] == 0x02U && th.kbdReports[0][3] == 0x04U);

    /* 2. BLE HOGP Report-ID-less Consumer Control (16-bit array + 1B bitmap) MUST NOT drop! */
    const uint8_t consNoIdArrMap[] = {
        0x05U,0x0CU, 0x09U,0x01U, 0xA1U,0x01U,
        0x19U,0x00U, 0x2AU,0x3CU,0x02U, 0x15U,0x00U, 0x26U,0x3CU,0x02U,
        0x75U,0x10U, 0x95U,0x01U, 0x81U,0x00U, 0xC0U
    };
    tb376fc_bt_eng_parse_report_map(consNoIdArrMap, sizeof(consNoIdArrMap), &eng.hidLayout);
    assert(eng.hidLayout.parsedFromMap == 1U && eng.hidLayout.usesReportIds == 0U);
    assert(eng.hidLayout.consPresent == 1U && eng.hidLayout.consReportId == 0U && eng.hidLayout.consIsArray16 == 1U);

    const uint8_t volUp16[2] = { 0xE9U, 0x00U };
    assert(tb376fc_bt_eng_translate_hid_input(&eng, 0x2A4DU, 0U, volUp16, sizeof(volUp16)) == TB376FC_BT_ENG_OK);
    assert(th.consReports.size() == 1U && th.consReports[0][1] == TB376FC_BT_ENG_MEDIA_VOL_UP);
    const uint8_t menu16[2] = { 0x40U, 0x00U }; /* Forbidden Menu 0x0C/0x40 -> 0x00 */
    assert(tb376fc_bt_eng_translate_hid_input(&eng, 0x2A4DU, 0U, menu16, sizeof(menu16)) == TB376FC_BT_ENG_OK);
    assert(th.consReports.size() == 2U && th.consReports[1][1] == 0x00U);

    /* 3. HCI command credit timeout failsafe MUST re-arm when pipelined cmd #2 exhausts credits */
    tb376fc_bt_eng_engine_init(&eng, localBd, 0x11223344ULL, &cb);
    uint64_t t = 1000ULL;
    const uint8_t peerMac[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0xC6 };
    eng.initDone = 1U;
    eng.scanState = TB376FC_BT_ENG_SCAN_IDLE;
    /* Queue two commands while cmdCredits == 1 */
    assert(tb376fc_bt_eng_trigger_scan(&eng, 500U, t) == TB376FC_BT_ENG_OK);
    eng.connHandle = 0x0000U; /* temporarily queue a second command (disconnect) */
    assert(tb376fc_bt_eng_disconnect(&eng, t + 1ULL) == TB376FC_BT_ENG_OK);
    assert(eng.txCount == 2U);
    /* Pop cmd #1 -> cmdCredits == 0, then CC for cmd #1 clears pendingCmdSentMs = 0 and restores credits = 1 */
    assert(drainNextCmd(&eng) != 0U);
    assert(eng.cmdCredits == 0U);
    feedCmdComplete(&eng, 0x0000U, 0U, {}, t + 5ULL);
    assert(eng.cmdCredits == 1U && eng.pendingCmdSentMs == 0ULL);
    /* Pop cmd #2 -> cmdCredits == 0 while pendingCmdSentMs == 0! */
    assert(drainNextCmd(&eng) == 0x0406U);
    assert(eng.cmdCredits == 0U && eng.pendingCmdSentMs == 0ULL);
    /* tick() MUST arm pendingCmdSentMs and recover cmdCredits after 1500 ms! */
    tb376fc_bt_eng_tick(&eng, 2000ULL);
    assert(eng.cmdCredits == 0U && eng.pendingCmdSentMs == 2000ULL);
    tb376fc_bt_eng_tick(&eng, 3499ULL);
    assert(eng.cmdCredits == 0U);
    tb376fc_bt_eng_tick(&eng, 3500ULL);
    assert(eng.cmdCredits == 1U && eng.pendingCmdSentMs == 0ULL);

    /* 4. Valid Bluetooth spec HCI connection handle 0x0000 MUST work for TX, RX, and Disconnect! */
    tb376fc_bt_eng_engine_init(&eng, localBd, 0x55667788ULL, &cb);
    eng.initDone = 1U;
    eng.scanState = TB376FC_BT_ENG_SCAN_IDLE;
    assert(eng.connHandle == TB376FC_BT_ENG_CONN_HANDLE_NONE);
    /* Stray ACL when disconnected (connHandle == 0xFFFF) MUST be ignored */
    feedAclL2cap(&eng, 0x0000U, 0x0004U, {0x02U, 0xF7U, 0x00U}, t);
    assert(eng.txCount == 0U);

    /* LE Enhanced Connection Complete with valid handle 0x0000 */
    std::vector<uint8_t> enhConn0(30U, 0U);
    enhConn0[0] = 0x0AU; enhConn0[1] = 0x00U; enhConn0[2] = 0x00U; enhConn0[3] = 0x00U; enhConn0[5] = 0x01U;
    std::memcpy(enhConn0.data() + 6U, peerMac, 6U);
    feedEvt(&eng, 0x3EU, enhConn0, t += 10ULL);
    assert(eng.connHandle == 0x0000U && eng.connState == TB376FC_BT_ENG_CONN_BLE_SMP_PAIRING);

    /* SMP Pairing Request ACL MUST have been queued on handle 0x0000 (not rejected as handle==0!) */
    uint16_t cid = 0U;
    auto preq = drainNextAclL2cap(&eng, &cid);
    assert(cid == 0x0006U && preq.size() == 7U && preq[0] == 0x01U);

    /* Incoming ATT MTU Req on handle 0x0000 MUST be accepted (while handle 0x0001 is rejected!) */
    feedAclL2cap(&eng, 0x0001U, 0x0004U, {0x02U, 0xF7U, 0x00U}, t += 5ULL);
    assert(eng.txCount == 0U);
    feedAclL2cap(&eng, 0x0000U, 0x0004U, {0x02U, 0xF7U, 0x00U}, t += 5ULL);
    auto mtuRsp = drainNextAclL2cap(&eng, &cid);
    assert(cid == 0x0004U && mtuRsp.size() == 3U && mtuRsp[0] == 0x03U);

    /* Disconnect on handle 0x0000 MUST queue HCI_Disconnect(0x0406) instead of returning early! */
    assert(tb376fc_bt_eng_disconnect(&eng, t += 5ULL) == TB376FC_BT_ENG_OK);
    uint8_t discWire[32] = {};
    uint16_t discLen = 0U;
    assert(tb376fc_bt_eng_pop_tx(&eng, discWire, sizeof(discWire), &discLen));
    assert(discLen == 7U && discWire[0] == 0x01U && discWire[1] == 0x06U && discWire[2] == 0x04U);
    assert(discWire[4] == 0x00U && discWire[5] == 0x00U); /* handle 0x0000 */
    feedEvt(&eng, 0x05U, {0x00U, 0x00U, 0x00U, 0x13U}, t += 5ULL);
    assert(eng.connHandle == TB376FC_BT_ENG_CONN_HANDLE_NONE && eng.connState == TB376FC_BT_ENG_CONN_IDLE);

    /* 5. L2CAP txQueue multi-fragment capacity pre-check MUST reject without pushing partial frags */
    assert(tb376fc_bt_eng_l2cap_tx_fits(14U, 30U, 27U));   /* ceil(34/27)=2 frags, 14+2=16 <= 16 -> fits */
    assert(!tb376fc_bt_eng_l2cap_tx_fits(15U, 30U, 27U));  /* 15+2=17 > 16 -> reject atomically! */
    assert(!tb376fc_bt_eng_l2cap_tx_fits(0U, 512U, 27U));  /* ceil(516/27)=20 > 16 -> reject! */
    assert(tb376fc_bt_eng_l2cap_tx_fits(15U, 23U, 27U));   /* ceil(27/27)=1 frag, 15+1=16 <= 16 -> fits */
    assert(!tb376fc_bt_eng_l2cap_tx_fits(16U, 1U, 27U));   /* full queue -> reject */

    std::printf("[PASS] Report-ID-less HOGP Kbd/Consumer, HCI credit failsafe, handle 0x0000 & L2CAP txQueue cap\n");
}

static void testAclCreditsMultiHandleAttMtuAndClassicL2capDisconnect() {
    TestHarness th{};
    Tb376fcBtEngine eng{};
    const uint8_t localBd[6] = { 0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02 };
    const uint8_t peerMac[6] = { 0x22, 0x33, 0x44, 0x55, 0x66, 0xC7 };
    const Tb376fcBtCallbacks cb = th.callbacks();
    tb376fc_bt_eng_engine_init(&eng, localBd, 0xAABBCCDDU, &cb);
    eng.initDone = 1U;
    eng.scanState = TB376FC_BT_ENG_SCAN_IDLE;
    uint64_t t = 5000ULL;

    /* 1. Multi-handle HCI_EVT_NUM_COMPLETED_PKTS (0x13) parallel handle/count arrays */
    std::vector<uint8_t> enhConn(30U, 0U);
    enhConn[0] = 0x0AU; enhConn[1] = 0x00U; enhConn[2] = 0x42U; enhConn[3] = 0x00U; enhConn[5] = 0x01U;
    std::memcpy(enhConn.data() + 6U, peerMac, 6U);
    feedEvt(&eng, 0x3EU, enhConn, t += 10ULL);
    assert(eng.connHandle == 0x0042U && eng.aclInFlight == 1U);

    /* Peer-initiated ATT_EXCHANGE_MTU_REQ updates eng.attMtu (clamped [23, 247]) and queues 2 more ACLs */
    uint16_t cid = 0U;
    (void)drainNextAclL2cap(&eng, &cid); /* drain SMP Pairing Req */
    feedAclL2cap(&eng, 0x0042U, 0x0004U, {0x02U, 0xB9U, 0x00U}, t += 5ULL); /* 185 */
    assert(eng.attMtu == 185U && eng.aclInFlight == 2U);
    (void)drainNextAclL2cap(&eng, &cid);

    feedAclL2cap(&eng, 0x0042U, 0x0004U, {0x02U, 0x00U, 0x02U}, t += 5ULL); /* 512 -> clamped 247 */
    assert(eng.attMtu == 247U && eng.aclInFlight == 3U);
    (void)drainNextAclL2cap(&eng, &cid);

    feedAclL2cap(&eng, 0x0042U, 0x0004U, {0x02U, 0x0CU, 0x00U}, t += 5ULL); /* 12 -> clamped 23 */
    assert(eng.attMtu == 23U && eng.aclInFlight == 4U);
    (void)drainNextAclL2cap(&eng, &cid);

    /* BT Core Spec Vol 4 Part E §7.7.19 parallel arrays:
     * numH=3, handles=[0x0010, 0x0042, 0x0099], counts=[5, 3, 7] -> ONLY 0x0042 credits (-3 -> 1) */
    const std::vector<uint8_t> nocp3 = {
        3U,
        0x10U, 0x00U,  0x42U, 0x00U,  0x99U, 0x00U,
        0x05U, 0x00U,  0x03U, 0x00U,  0x07U, 0x00U
    };
    feedEvt(&eng, 0x13U, nocp3, t += 5ULL);
    assert(eng.aclInFlight == 1U);

    /* Unrelated handle NOCP MUST NOT modify eng.aclInFlight */
    const std::vector<uint8_t> nocpOther = { 1U, 0x10U, 0x00U, 0x0AU, 0x00U };
    feedEvt(&eng, 0x13U, nocpOther, t += 5ULL);
    assert(eng.aclInFlight == 1U);

    /* Disconnection Complete resets aclInFlight & Classic HID L2CAP channel state */
    eng.hidCtrlRemoteCid = 0x0050U;
    eng.hidIntrRemoteCid = 0x0051U;
    eng.hidCtrlCfgLocalDone = 1U;
    eng.hidIntrCfgRemoteDone = 1U;
    feedEvt(&eng, 0x05U, {0x00U, 0x42U, 0x00U, 0x13U}, t += 5ULL);
    assert(eng.connHandle == TB376FC_BT_ENG_CONN_HANDLE_NONE);
    assert(eng.aclInFlight == 0U);
    assert(eng.hidCtrlRemoteCid == 0U && eng.hidIntrRemoteCid == 0U);
    assert(eng.hidCtrlCfgLocalDone == 0U && eng.hidIntrCfgRemoteDone == 0U);

    /* 2. Classic L2CAP Disconnection_Req (0x06) clears hidIntr / hidCtrl remote CID & cfg flags */
    std::vector<uint8_t> clConn = {
        0x00U, 0x55U, 0x00U,
        peerMac[0], peerMac[1], peerMac[2], peerMac[3], peerMac[4], peerMac[5],
        0x01U, 0x00U
    };
    feedEvt(&eng, 0x03U, clConn, t += 10ULL);
    assert(eng.connHandle == 0x0055U);
    /* Drain any initial HCI/L2CAP setup packets queued on Classic connection complete */
    uint8_t drainBuf[260] = {};
    uint16_t drainLen = 0U;
    while (tb376fc_bt_eng_pop_tx(&eng, drainBuf, sizeof(drainBuf), &drainLen)) {}
    eng.hidCtrlRemoteCid = 0x0060U; eng.hidCtrlCfgLocalDone = 1U; eng.hidCtrlCfgRemoteDone = 1U;
    eng.hidIntrRemoteCid = 0x0061U; eng.hidIntrCfgLocalDone = 1U; eng.hidIntrCfgRemoteDone = 1U;

    /* Peer disconnects Interrupt channel (dcid=0x0041, scid=0x0061) */
    feedAclL2cap(&eng, 0x0055U, 0x0001U, {0x06U, 0x09U, 0x04U, 0x00U, 0x41U, 0x00U, 0x61U, 0x00U}, t += 5ULL);
    auto drsp = drainNextAclL2cap(&eng, &cid);
    assert(cid == 0x0001U && drsp.size() == 8U && drsp[0] == 0x07U && drsp[1] == 0x09U);
    assert(eng.hidIntrRemoteCid == 0U && eng.hidIntrCfgLocalDone == 0U && eng.hidIntrCfgRemoteDone == 0U);
    assert(eng.hidCtrlRemoteCid == 0x0060U && eng.hidCtrlCfgLocalDone == 1U);

    /* Peer disconnects Control channel (dcid=0x0040, scid=0x0060) */
    feedAclL2cap(&eng, 0x0055U, 0x0001U, {0x06U, 0x0AU, 0x04U, 0x00U, 0x40U, 0x00U, 0x60U, 0x00U}, t += 5ULL);
    drsp = drainNextAclL2cap(&eng, &cid);
    assert(cid == 0x0001U && drsp.size() == 8U && drsp[0] == 0x07U && drsp[1] == 0x0AU);
    assert(eng.hidCtrlRemoteCid == 0U && eng.hidCtrlCfgLocalDone == 0U && eng.hidCtrlCfgRemoteDone == 0U);

    std::printf("[PASS] Multi-handle NOCP parallel arrays, ATT MTU clamp & Classic L2CAP disconnect cleanup\n");
}

} // namespace

int main() {
    testDescriptorsAndCryptoVectors();
    testScanBleHogpAndClassicHid();
    testBtHidServiceTeardownLifecycleGuard();
    testAclWrapAndReportMapBounds();
    testReportIdLessHogpCmdCreditsHandleZeroAndTxQueueCap();
    testAclCreditsMultiHandleAttMtuAndClassicL2capDisconnect();
    std::printf("PASS [test_bt_hid]: BT HID UNIT TESTS PASSED (ASan+UBSan clean)\n");
    return 0;
}
