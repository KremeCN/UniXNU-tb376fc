// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan Unit Test Suite for //   - libTb376fcUsbOtgDisp.a (UCSI 0x05/0x06/0x10/0x11/0x12, single-owner 0x800c PAN_EN/PAN_ACK,
//     Pin F multi-func fix, fail-closed tb376fc-otg-host=0, PC USB 2.0 latch, xHCI host path)
//   - Tb376fcDpAltMode (QMP Combo PHY v420 orientation flip, WCD939x SBU D+/D- preservation,
//     4nm DP PLL, AUX CH retry/DEFER/NACK, EDID 1.4 + CTA-861 video/audio parsing,
//     link training CR+EQ fallback HBR3->HBR2->HBR->RBR, DP Audio LPCM & HBR,
//     DPU11 CTL_1/INTF_0 single/dual-LM isolation, fail-closed tb376fc-dp=0, forbidden PA & rail firewall)

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>

#include "Tb376fcUsbOtg.h"
#include "Tb376fcDpAltMode.h"

namespace {

int gAssertions = 0;
int gFailures = 0;

#define REQUIRE(cond)                                                              \
    do {                                                                           \
        ++gAssertions;                                                             \
        if (!(cond)) {                                                             \
            ++gFailures;                                                           \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond); \
            std::exit(1);                                                          \
        }                                                                          \
    } while (0)

void putLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xffU);
}

void putLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xffU);
    p[2] = static_cast<uint8_t>((v >> 16U) & 0xffU);
    p[3] = static_cast<uint8_t>((v >> 24U) & 0xffU);
}

uint32_t getLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) |
           (static_cast<uint32_t>(p[3]) << 24U);
}

// ============================================================================
// Mock GLINK Mux for UCSI (0x800b) + Single-Owner AltMode (0x800c)
// ============================================================================
struct SimGlink {
    bool ready = true;
    std::vector<std::vector<uint8_t>> txLog;
    std::vector<std::vector<uint8_t>> rxAltQueue;
};

bool simMuxReady(void *raw) { return static_cast<SimGlink *>(raw)->ready; }
int simGlinkOpen(void *, const char *, uint32_t, uint16_t *outLcid) { *outLcid = 7U; return 0; }
int simGlinkSend(void *raw, uint16_t, const void *payload, uint32_t len) {
    auto *g = static_cast<SimGlink *>(raw);
    const auto *b = static_cast<const uint8_t *>(payload);
    g->txLog.emplace_back(b, b + len);
    return 0;
}
int simGlinkRecv(void *raw, uint16_t, uint32_t ownerFilter, void *outBuf, uint32_t outCap, uint32_t *outLen) {
    auto *g = static_cast<SimGlink *>(raw);
    if (ownerFilter != TB376FC_OTG_GLINK_OWNER_ALTMODE || g->rxAltQueue.empty()) {
        *outLen = 0U;
        return -1;
    }
    const auto pkt = g->rxAltQueue.front();
    g->rxAltQueue.erase(g->rxAltQueue.begin());
    if (pkt.size() > outCap) {
        return -1;
    }
    std::memcpy(outBuf, pkt.data(), pkt.size());
    *outLen = static_cast<uint32_t>(pkt.size());
    return 0;
}

std::vector<uint8_t> makeAltNotifyPkt(uint8_t port, uint8_t rawOrient, uint8_t pin, bool hpdHigh, bool hpdIrq) {
    std::vector<uint8_t> pkt(32U, 0U);
    putLe32(pkt.data() + 0U, TB376FC_OTG_GLINK_OWNER_ALTMODE);
    putLe32(pkt.data() + 4U, TB376FC_OTG_GLINK_TYPE_NOTIFY);
    putLe32(pkt.data() + 8U, TB376FC_OTG_ALT_OPCODE_DP_NOTIFY);
    pkt[12] = port;
    pkt[13] = rawOrient;
    pkt[20] = static_cast<uint8_t>((pin & 0x3fU) | (hpdHigh ? 0x40U : 0U) | (hpdIrq ? 0x80U : 0U));
    return pkt;
}

std::vector<uint8_t> makeAltRespPkt(uint32_t retCode) {
    std::vector<uint8_t> pkt(16U, 0U);
    putLe32(pkt.data() + 0U, TB376FC_OTG_GLINK_OWNER_ALTMODE);
    putLe32(pkt.data() + 4U, TB376FC_OTG_GLINK_TYPE_REQ_RESP);
    putLe32(pkt.data() + 8U, TB376FC_OTG_ALT_OP_CMD_WRITE_REQ);
    putLe32(pkt.data() + 12U, retCode);
    return pkt;
}

// ============================================================================
// Helper: Build valid 256-byte EDID 1.4 + CTA-861 Block (Video + LPCM + HBR)
// ============================================================================
std::vector<uint8_t> buildTestEdid256() {
    std::vector<uint8_t> edid(256U, 0U);
    // Block 0: EDID 1.4 Header
    const uint8_t hdr[8] = { 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00 };
    std::memcpy(edid.data(), hdr, 8U);
    // Manufacturer "LEN" (L=12, E=5, N=14 -> (12<<10)|(5<<5)|14 = 0x30ae big-endian)
    edid[8] = 0x30U;
    edid[9] = 0xaeU;
    putLe16(edid.data() + 10U, 0x376fU);
    putLe32(edid.data() + 12U, 0x12345678U);
    edid[18] = 1U;
    edid[19] = 4U;
    edid[21] = 60U; // 60 cm wide (~27" monitor)
    edid[22] = 34U; // 34 cm tall

    // DTD #0 (offset 54): 1920x1080 @ 60Hz (148.50 MHz -> 14850 = 0x3a02)
    uint8_t *d0 = edid.data() + 54U;
    putLe16(d0 + 0U, 14850U);
    d0[2]  = 1920U & 0xffU;        // hActive lo
    d0[3]  = 280U & 0xffU;         // hBlank lo (88+44+148=280)
    d0[4]  = static_cast<uint8_t>(((1920U >> 4U) & 0xf0U) | ((280U >> 8U) & 0x0fU));
    d0[5]  = 1080U & 0xffU;        // vActive lo
    d0[6]  = 45U & 0xffU;          // vBlank lo (4+5+36=45)
    d0[7]  = static_cast<uint8_t>(((1080U >> 4U) & 0xf0U) | ((45U >> 8U) & 0x0fU));
    d0[8]  = 88U;                  // hFp lo
    d0[9]  = 44U;                  // hSync lo
    d0[10] = (4U << 4U) | 5U;      // vFp=4, vSync=5
    d0[11] = 0x00U;
    d0[17] = 0x1eU;                // digital separate +H +V

    // Descriptor #1 (offset 72): Monitor Name "TB376FC-MON\n"
    uint8_t *d1 = edid.data() + 72U;
    d1[3] = 0xfcU;
    const char *name = "TB376FC-MON\n";
    std::memcpy(d1 + 5U, name, std::strlen(name));

    edid[126] = 1U; // 1 CTA-861 extension block
    uint32_t sum0 = 0U;
    for (uint32_t i = 0U; i < 127U; ++i) sum0 += edid[i];
    edid[127] = static_cast<uint8_t>((256U - (sum0 & 0xffU)) & 0xffU);

    // Block 1: CTA-861 Rev 3 Extension
    uint8_t *b1 = edid.data() + 128U;
    b1[0] = 0x02U; // CTA-861 tag
    b1[1] = 0x03U; // Rev 3
    b1[3] = 0x41U; // Basic Audio supported (bit 6) + 1 native DTD

    uint32_t p = 4U;
    // Tag 2 (Video Data Block, len=3): VIC 97 (4K60), VIC 16 (1080p60), VIC 4 (720p60)
    b1[p++] = (2U << 5U) | 3U;
    b1[p++] = 97U;
    b1[p++] = 16U;
    b1[p++] = 4U;

    // Tag 1 (Audio Data Block, len=6): 2 SADs (LPCM 8ch 192kHz 24-bit + TrueHD HBR 8ch 192kHz)
    b1[p++] = (1U << 5U) | 6U;
    b1[p++] = (1U << 3U) | 7U; // fmt=1 LPCM, 8 channels (7+1)
    b1[p++] = 0x7fU;           // 32..192 kHz
    b1[p++] = 0x07U;           // 16/20/24-bit
    b1[p++] = (12U << 3U) | 7U; // fmt=12 Dolby TrueHD (HBR), 8 channels
    b1[p++] = 0x44U;            // 48/192 kHz
    b1[p++] = 0x01U;

    // Tag 4 (Speaker Allocation Data Block, len=3): 7.1
    b1[p++] = (4U << 5U) | 3U;
    b1[p++] = 0x4fU;
    b1[p++] = 0x00U;
    b1[p++] = 0x00U;

    b1[2] = static_cast<uint8_t>(p); // dtdStart

    uint32_t sum1 = 0U;
    for (uint32_t i = 0U; i < 127U; ++i) sum1 += b1[i];
    b1[127] = static_cast<uint8_t>((256U - (sum1 & 0xffU)) & 0xffU);
    return edid;
}

// ============================================================================
// Suite 1: UCSI 0x05/0x06/0x10/0x11/0x12 + Single-Owner 0x800c PAN_EN/PAN_ACK + Pin F
// ============================================================================
void testSuite1UcsiAndAltModePan() {
    Tb376fcOtgUcsiState st;
    tb376fc_usb_otg_ucsi_init(&st);

    uint8_t tx[64];
    size_t txLen = 0U;

    // 1. UCSI 0x05 SET_NOTIFICATION_ENABLE
    REQUIRE(tb376fc_usb_otg_ucsi_build_cmd_req(
                &st, TB376FC_OTG_UCSI_CMD_SET_NOTIFICATION_ENABLE, 0U, UINT64_C(0x1f03),
                true, false, tx, sizeof(tx), &txLen) == TB376FC_OTG_OK);
    REQUIRE(txLen == 64U);
    REQUIRE(getLe32(tx + 0U) == TB376FC_OTG_GLINK_OWNER_UCSI);
    REQUIRE(getLe32(tx + 8U) == TB376FC_OTG_UCSI_OP_WRITE_BUF);
    REQUIRE(tx[20] == TB376FC_OTG_UCSI_CMD_SET_NOTIFICATION_ENABLE);
    REQUIRE(tx[22] == 0x03U && tx[23] == 0x1fU);

    uint8_t rx[64];
    std::memset(rx, 0, sizeof(rx));
    putLe32(rx + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
    putLe32(rx + 4U, TB376FC_OTG_GLINK_TYPE_REQ_RESP);
    putLe32(rx + 8U, TB376FC_OTG_UCSI_OP_READ_BUF);
    putLe16(rx + 12U, 0x0200U); // UCSI v2.0
    putLe32(rx + 16U, UINT32_C(1) << 31U); // Command Completed
    rx[20] = TB376FC_OTG_UCSI_CMD_SET_NOTIFICATION_ENABLE;
    rx[22] = 0x03U;
    rx[23] = 0x1fU;
    REQUIRE(tb376fc_usb_otg_ucsi_decode_packet(&st, rx, sizeof(rx)) == TB376FC_OTG_OK);
    REQUIRE(st.notificationEnableSet && st.notificationEnableMask == 0x1f03U);
    REQUIRE(st.ucsiVersionBcd == 0x0200U);

    // 2. UCSI 0x06 GET_CAPABILITY
    REQUIRE(tb376fc_usb_otg_ucsi_build_cmd_req(
                &st, TB376FC_OTG_UCSI_CMD_GET_CAPABILITY, 1U, 0ULL,
                true, false, tx, sizeof(tx), &txLen) == TB376FC_OTG_OK);
    std::memset(rx, 0, sizeof(rx));
    putLe32(rx + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
    putLe32(rx + 4U, TB376FC_OTG_GLINK_TYPE_REQ_RESP);
    putLe32(rx + 8U, TB376FC_OTG_UCSI_OP_READ_BUF);
    putLe16(rx + 12U, 0x0200U);
    putLe32(rx + 16U, (UINT32_C(1) << 31U) | (16U << 8U));
    putLe32(rx + 28U, UINT32_C(0x000001df)); // bmAttributes
    rx[28U + 4U] = 1U; // 1 connector
    rx[28U + 8U] = 2U; // 2 alt modes
    putLe16(rx + 28U + 10U, 0x0120U);
    putLe16(rx + 28U + 12U, 0x0300U);
    putLe16(rx + 28U + 14U, 0x0140U);
    REQUIRE(tb376fc_usb_otg_ucsi_decode_packet(&st, rx, sizeof(rx)) == TB376FC_OTG_OK);
    REQUIRE(st.hasCapability && st.numConnectors == 1U && st.numAltModes == 2U && st.bcdPdVersion == 0x0300U);

    // 3. UCSI 0x10 GET_PDOS (3 Fixed Supply PDOs + 1 PPS APDO)
    REQUIRE(tb376fc_usb_otg_ucsi_build_cmd_req(
                &st, TB376FC_OTG_UCSI_CMD_GET_PDOS, 1U, 0ULL,
                true, false, tx, sizeof(tx), &txLen) == TB376FC_OTG_OK);
    std::memset(rx, 0, sizeof(rx));
    putLe32(rx + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
    putLe32(rx + 4U, TB376FC_OTG_GLINK_TYPE_REQ_RESP);
    putLe32(rx + 8U, TB376FC_OTG_UCSI_OP_READ_BUF);
    putLe32(rx + 16U, (UINT32_C(1) << 31U) | (16U << 8U)); // 16 bytes = 4 PDOs
    // Fixed 5V/3A: (100<<10)|300, Fixed 9V/3A: (180<<10)|300, Fixed 15V/3A: (300<<10)|300, PPS 20V/2.25A
    putLe32(rx + 28U + 0U,  (100U << 10U) | 300U);
    putLe32(rx + 28U + 4U,  (180U << 10U) | 300U);
    putLe32(rx + 28U + 8U,  (300U << 10U) | 300U);
    putLe32(rx + 28U + 12U, (3U << 30U) | (200U << 17U) | 45U); // 200*100mV=20000mV, 45*50mA=2250mA
    REQUIRE(tb376fc_usb_otg_ucsi_decode_packet(&st, rx, sizeof(rx)) == TB376FC_OTG_OK);
    REQUIRE(st.hasPdos && st.pdoCount == 4U);
    REQUIRE(st.pdoMaxVoltageMv == 20000U && st.pdoMaxCurrentMa == 3000U);

    // 4. UCSI 0x11 GET_CABLE_PROPERTY
    REQUIRE(tb376fc_usb_otg_ucsi_build_cmd_req(
                &st, TB376FC_OTG_UCSI_CMD_GET_CABLE_PROPERTY, 1U, 0ULL,
                true, false, tx, sizeof(tx), &txLen) == TB376FC_OTG_OK);
    std::memset(rx, 0, sizeof(rx));
    putLe32(rx + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
    putLe32(rx + 4U, TB376FC_OTG_GLINK_TYPE_REQ_RESP);
    putLe32(rx + 8U, TB376FC_OTG_UCSI_OP_READ_BUF);
    putLe32(rx + 16U, (UINT32_C(1) << 31U) | (5U << 8U));
    putLe16(rx + 28U + 0U, 0x0014U); // 10 Gbps USB-C
    rx[28U + 2U] = 100U;             // 100 * 50mA = 5000mA
    rx[28U + 3U] = 0x33U;            // VBUS=1, Active=1, Plug=Type-C(2<<3=0x10), ModeSupport=0x20
    rx[28U + 4U] = 0x03U;            // Latency=3
    REQUIRE(tb376fc_usb_otg_ucsi_decode_packet(&st, rx, sizeof(rx)) == TB376FC_OTG_OK);
    REQUIRE(st.hasCableProperty && st.cableSpeedMask == 0x0014U && st.cableCurrentMa == 5000U);
    REQUIRE(st.cableVbusInCable && st.cableActive && st.cablePlugType == 2U && st.cableModeSupport);
    REQUIRE(st.cableLatency == 3U);

    // 5. 0x800c ALTMODE_PAN_EN (0x10) & PAN_ACK (0x11) exact wire format
    uint8_t panBuf[32];
    size_t panLen = 0U;
    REQUIRE(tb376fc_usb_otg_altmode_build_pan_en(panBuf, sizeof(panBuf), &panLen) == TB376FC_OTG_OK);
    REQUIRE(panLen == 24U);
    REQUIRE(getLe32(panBuf + 0U) == 0x800cU && getLe32(panBuf + 4U) == 1U &&
            getLe32(panBuf + 8U) == 0x15U && getLe32(panBuf + 12U) == 0x10U &&
            getLe32(panBuf + 16U) == 0U && getLe32(panBuf + 20U) == 0U);

    REQUIRE(tb376fc_usb_otg_altmode_build_pan_ack(0U, panBuf, sizeof(panBuf), &panLen) == TB376FC_OTG_OK);
    REQUIRE(panLen == 24U);
    REQUIRE(getLe32(panBuf + 12U) == 0x11U && getLe32(panBuf + 16U) == 0U);

    // 6. Single-owner 0x800c dispatch: Pin C (4L), Pin D (2L+USB3), Pin F (2L+USB3 bugfix!), back-to-back PAN_ACK
    SimGlink glink;
    glink.rxAltQueue.push_back(makeAltRespPkt(0U));                             // PAN_EN reply
    glink.rxAltQueue.push_back(makeAltNotifyPkt(0U, 0U, 3U, true, false));      // CC1 Pin C 4L
    glink.rxAltQueue.push_back(makeAltNotifyPkt(0U, 1U, 6U, true, true));       // CC2 Pin F 2L+USB3 + IRQ_HPD!
    glink.rxAltQueue.push_back(makeAltNotifyPkt(0U, 2U, 0U, false, false));     // Disconnect

    Tb376fcOtgGlinkOps gops = { &glink, simMuxReady, simGlinkOpen, simGlinkSend, simGlinkRecv };
    std::vector<Tb376fcDpAltModeEvent> events;
    auto cb = [](void *ctx, const Tb376fcDpAltModeEvent *e) {
        static_cast<std::vector<Tb376fcDpAltModeEvent> *>(ctx)->push_back(*e);
    };
    uint16_t lcid = 0U;
    uint32_t dispatched = 0U;
    REQUIRE(tb376fc_usb_otg_altmode_poll_and_dispatch(&gops, &lcid, &st, cb, &events, &dispatched) == TB376FC_OTG_OK);
    REQUIRE(dispatched == 3U && events.size() == 3U);
    REQUIRE(st.altmodePanEnabled && st.altmodePanAckCount == 3U);
    // Verify TX log: 1 PAN_EN + 3 PAN_ACKs
    REQUIRE(glink.txLog.size() == 4U);
    REQUIRE(getLe32(glink.txLog[0].data() + 12U) == 0x10U);
    REQUIRE(getLe32(glink.txLog[1].data() + 12U) == 0x11U);
    REQUIRE(getLe32(glink.txLog[2].data() + 12U) == 0x11U);
    REQUIRE(getLe32(glink.txLog[3].data() + 12U) == 0x11U);
    // Verify Pin C vs Pin F (multiFunc=true, laneCount=2!)
    REQUIRE(events[0].polarity == TB376FC_OTG_CC_CC1 && events[0].pinAssignment == 3U &&
            events[0].laneCount == 4U && !events[0].multiFunc && events[0].hpdHigh && !events[0].hpdIrq);
    REQUIRE(events[1].polarity == TB376FC_OTG_CC_CC2 && events[1].pinAssignment == 6U &&
            events[1].laneCount == 2U && events[1].multiFunc && events[1].hpdHigh && events[1].hpdIrq);
    REQUIRE(events[2].polarity == TB376FC_OTG_CC_NONE && events[2].pinAssignment == 0U &&
            events[2].laneCount == 0U && !events[2].hpdHigh);

    // 7. Full TB376FC adsp.b17 PPM/DPM state-machine regression test:
    //    - GET_CONNECTOR_STATUS returns ConnectStatus=0 until SET_NOTIFICATION_ENABLE (mask & 0x5804 == 0x5804)!
    //    - PAN_EN triggers 0x15 reply + initial DP disconnect; dpm->pan_enabled flips 1 ONLY after PAN_ACK!
    //    - dpm_request_dp_contract() fires ONLY when SET_NOTIFICATION_ENABLE arrives while dpm->pan_enabled==1!
    //    - ACK_CC_CI (including ConnectorChangeAck bit 0) is sent after EVERY UCSI command!
    //    - Passive DP sink (connected=1, powerRoleSource=1, pType=0) resolves to SOURCE_DFP!
    //    - UCSI failure NEVER starves 0x800c AltMode drain; unknown 0x800c opcodes still log OTG_ALTMODE_RAW!
    //    - PAN_EN retries after 4 unanswered polls if 0x15 ACK has not arrived!
    struct SimAdspB17 {
        bool ppmInitComplete = false;
        bool dpmPanEnabled = false;
        bool dpContractRequested = false;
        bool pendingConnChange = true;
        bool failNextUcsiWrite = false;
        uint16_t notifMask = 0U;
        uint8_t lastUcsiCmd = 0U;
        uint32_t ackCcCiCount = 0U;
        uint32_t ackConnChgCount = 0U;
        uint32_t setNotifEnCount = 0U;
        std::vector<std::vector<uint8_t>> rxUcsiQ;
        std::vector<std::vector<uint8_t>> rxAltQ;
    };
    auto adspReady = [](void *) -> bool { return true; };
    auto adspOpen  = [](void *, const char *, uint32_t, uint16_t *outLcid) -> int { *outLcid = 4U; return 0; };
    auto adspSend  = [](void *raw, uint16_t lcid, const void *payload, uint32_t len) -> int {
        auto *a = static_cast<SimAdspB17 *>(raw);
        REQUIRE(lcid == 4U && len >= 12U);
        const auto *p = static_cast<const uint8_t *>(payload);
        const uint32_t owner = getLe32(p + 0U);
        const uint32_t op    = getLe32(p + 8U);
        if (owner == TB376FC_OTG_GLINK_OWNER_ALTMODE && op == TB376FC_OTG_ALT_OP_CMD_WRITE_REQ && len >= 24U) {
            const uint32_t cmd = getLe32(p + 12U);
            a->rxAltQ.push_back(makeAltRespPkt(0U));
            if (cmd == TB376FC_OTG_ALT_CMD_PAN_EN && !a->dpmPanEnabled) {
                // adsp.b17 dpm_usbc_handle_pan_en (dpm->mode==2): sends initial DP disconnect before pan_enabled=1!
                a->rxAltQ.push_back(makeAltNotifyPkt(0U, 2U, 0U, false, false));
            } else if (cmd == TB376FC_OTG_ALT_CMD_PAN_ACK) {
                // adsp.b17 dpm_usbc_cmd_write: PAN_ACK sets dpm->pan_enabled = 1!
                a->dpmPanEnabled = true;
            }
            return 0;
        }
        if (owner == TB376FC_OTG_GLINK_OWNER_UCSI) {
            if (op == TB376FC_OTG_UCSI_OP_WRITE_BUF && len >= 64U) {
                if (a->failNextUcsiWrite) {
                    a->failNextUcsiWrite = false;
                    return -1;
                }
                const uint8_t ucmd = p[20];
                // 16B WRITE_BUF ACK
                std::vector<uint8_t> wack(16U, 0U);
                putLe32(wack.data() + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
                putLe32(wack.data() + 4U, TB376FC_OTG_GLINK_TYPE_REQ_RESP);
                putLe32(wack.data() + 8U, TB376FC_OTG_UCSI_OP_WRITE_BUF);
                putLe32(wack.data() + 12U, 0U);
                a->rxUcsiQ.push_back(wack);

                if (ucmd == TB376FC_OTG_UCSI_CMD_ACK_CC_CI) {
                    a->ackCcCiCount += 1U;
                    if ((p[22] & 0x01U) != 0U) {
                        a->ackConnChgCount += 1U;
                        a->pendingConnChange = false;
                    }
                    // 24B UC_NOTIFY_IND for ACK complete
                    std::vector<uint8_t> nind(24U, 0U);
                    putLe32(nind.data() + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
                    putLe32(nind.data() + 4U, TB376FC_OTG_GLINK_TYPE_NOTIFY);
                    putLe32(nind.data() + 8U, TB376FC_OTG_UCSI_OP_NOTIFY_IND);
                    putLe32(nind.data() + 12U, UINT32_C(1) << 29U);
                    a->rxUcsiQ.push_back(nind);
                    return 0;
                }
                a->lastUcsiCmd = ucmd;
                if (ucmd == TB376FC_OTG_UCSI_CMD_SET_NOTIFICATION_ENABLE) {
                    a->setNotifEnCount += 1U;
                    a->notifMask = static_cast<uint16_t>(p[22]) | (static_cast<uint16_t>(p[23]) << 8U);
                    if ((a->notifMask & UINT16_C(0x5804)) == UINT16_C(0x5804)) {
                        a->ppmInitComplete = true;
                        // adsp.b17 0x6010000c: DPM evt=0x0a calls dpm_request_dp_contract() ONLY if dpm->pan_enabled!=0!
                        if (a->dpmPanEnabled && !a->dpContractRequested) {
                            a->dpContractRequested = true;
                            a->rxAltQ.push_back(makeAltNotifyPkt(0U, 0U, 3U, true, false)); // CC1 Pin C 4L HPD=1!
                        }
                    }
                }
                // 24B UC_NOTIFY_IND
                std::vector<uint8_t> nind(24U, 0U);
                putLe32(nind.data() + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
                putLe32(nind.data() + 4U, TB376FC_OTG_GLINK_TYPE_NOTIFY);
                putLe32(nind.data() + 8U, TB376FC_OTG_UCSI_OP_NOTIFY_IND);
                putLe32(nind.data() + 12U, UINT32_C(1) << 31U);
                a->rxUcsiQ.push_back(nind);
                return 0;
            }
            if (op == TB376FC_OTG_UCSI_OP_READ_BUF) {
                std::vector<uint8_t> rbuf(64U, 0U);
                putLe32(rbuf.data() + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
                putLe32(rbuf.data() + 4U, TB376FC_OTG_GLINK_TYPE_REQ_RESP);
                putLe32(rbuf.data() + 8U, TB376FC_OTG_UCSI_OP_READ_BUF);
                putLe16(rbuf.data() + 12U, 0x0200U);
                uint32_t cci = UINT32_C(1) << 31U;
                if (a->pendingConnChange && a->ppmInitComplete) {
                    cci |= (1U << 1U); // Connector 1 change indicator!
                }
                putLe32(rbuf.data() + 16U, cci);
                rbuf[20] = a->lastUcsiCmd;
                if (a->lastUcsiCmd == TB376FC_OTG_UCSI_CMD_SET_NOTIFICATION_ENABLE) {
                    putLe16(rbuf.data() + 22U, a->notifMask);
                } else if (a->lastUcsiCmd == TB376FC_OTG_UCSI_CMD_GET_CAPABILITY) {
                    putLe32(rbuf.data() + 28U, 0x00004046U);
                    rbuf[28U + 4U] = 1U;
                    rbuf[28U + 8U] = 2U;
                    putLe16(rbuf.data() + 28U + 12U, 0x0300U);
                } else if (a->lastUcsiCmd == TB376FC_OTG_UCSI_CMD_GET_CONNECTOR_STATUS) {
                    if (a->ppmInitComplete) {
                        // Direct DP monitor: connected=1, powerRoleSource=1, partnerAltMode=1, pType=0!
                        const uint32_t w0 = 0x4000U | (3U << 16U) | (1U << 19U) | (1U << 20U) | (2U << 21U);
                        putLe32(rbuf.data() + 28U, w0);
                    }
                    // else: adsp.b17 zeroes ConnectStatus when !ppmInitComplete!
                }
                putLe32(rbuf.data() + 60U, 0U);
                a->rxUcsiQ.push_back(rbuf);
                return 0;
            }
        }
        return -1;
    };
    auto adspRecv = [](void *raw, uint16_t lcid, uint32_t ownerFilter, void *outBuf, uint32_t outCap, uint32_t *outLen) -> int {
        auto *a = static_cast<SimAdspB17 *>(raw);
        REQUIRE(lcid == 4U);
        auto &q = (ownerFilter == TB376FC_OTG_GLINK_OWNER_UCSI) ? a->rxUcsiQ : a->rxAltQ;
        if (q.empty() || q.front().size() > outCap) {
            *outLen = 0U;
            return -1;
        }
        const auto pkt = q.front();
        q.erase(q.begin());
        std::memcpy(outBuf, pkt.data(), pkt.size());
        *outLen = static_cast<uint32_t>(pkt.size());
        return 0;
    };

    tb376fc_otg_ring_reset();
    SimAdspB17 adsp;
    Tb376fcOtgGlinkOps adspOps = { &adsp, adspReady, adspOpen, adspSend, adspRecv };
    Tb376fcOtgUcsiState liveSt;
    tb376fc_usb_otg_ucsi_init(&liveSt);
    std::vector<Tb376fcDpAltModeEvent> liveEvts;
    REQUIRE(tb376fc_usb_otg_register_dp_altmode_cb(cb, &liveEvts) == TB376FC_OTG_OK);
    uint16_t adspLcid = 0U;

    // Poll 1: PAN_EN -> 0x15 ACK + initial DP disconnect -> PAN_ACK (dpmPanEnabled=1) ->
    //         GET_CAPABILITY + SET_NOTIFICATION_ENABLE (0xdbf7) + GET_CONNECTOR_STATUS (SOURCE_DFP) + ACK_CC_CI!
    REQUIRE(tb376fc_usb_otg_ucsi_poll_via_mux(&adspOps, &adspLcid, &liveSt, true) == TB376FC_OTG_OK);
    REQUIRE(adspLcid == 4U);
    REQUIRE(liveSt.altmodePanEnabled && liveSt.altmodePanAcked && liveSt.altmodePanAckCount >= 1U);
    REQUIRE(liveSt.notificationEnableSet && (liveSt.notificationEnableMask & 0x5804U) == 0x5804U);
    REQUIRE(liveSt.hasCapability && liveSt.hasConnectorStatus && liveSt.connected && liveSt.powerRoleSource);
    REQUIRE(liveSt.role == TB376FC_OTG_ROLE_SOURCE_DFP);
    REQUIRE(adsp.ppmInitComplete && adsp.dpmPanEnabled);
    REQUIRE(adsp.ackCcCiCount >= 3U && adsp.ackConnChgCount >= 1U);

    // Poll 2 (or already on Poll 1 since PAN_ACK ran before SET_NOTIFICATION_ENABLE!): DP contract MUST fire!
    REQUIRE(tb376fc_usb_otg_ucsi_poll_via_mux(&adspOps, &adspLcid, &liveSt, true) == TB376FC_OTG_OK);
    REQUIRE(adsp.dpContractRequested);
    bool sawLiveDpConnect = false;
    for (const auto &e : liveEvts) {
        if (e.hpdHigh && e.pinAssignment == 3U && e.laneCount == 4U && e.polarity == TB376FC_OTG_CC_CC1) {
            sawLiveDpConnect = true;
        }
    }
    REQUIRE(sawLiveDpConnect);

    // Inject UCSI WRITE_BUF error + unknown 0x800c opcode + real DP HPD IRQ: 0x800c MUST NOT be starved!
    adsp.failNextUcsiWrite = true;
    std::vector<uint8_t> unkAlt(24U, 0U);
    putLe32(unkAlt.data() + 0U, TB376FC_OTG_GLINK_OWNER_ALTMODE);
    putLe32(unkAlt.data() + 4U, 2U);
    putLe32(unkAlt.data() + 8U, UINT32_C(0x12340099));
    putLe32(unkAlt.data() + 12U, UINT32_C(0xdeadbeef));
    adsp.rxAltQ.push_back(unkAlt);
    adsp.rxAltQ.push_back(makeAltNotifyPkt(0U, 0U, 3U, true, true));
    const size_t evtsBeforeErr = liveEvts.size();
    REQUIRE(tb376fc_usb_otg_ucsi_poll_via_mux(&adspOps, &adspLcid, &liveSt, true) == TB376FC_OTG_ERR_MMIO);
    REQUIRE(liveEvts.size() == evtsBeforeErr + 1U && liveEvts.back().hpdIrq);

    // Verify PAN_EN retries after 4 polls when 0x15 ACK never arrives!
    SimGlink silentGlink;
    Tb376fcOtgGlinkOps silentOps = { &silentGlink, simMuxReady, simGlinkOpen, simGlinkSend, simGlinkRecv };
    Tb376fcOtgUcsiState retrySt;
    tb376fc_usb_otg_ucsi_init(&retrySt);
    uint16_t rLcid = 0U;
    for (uint32_t t = 0U; t < 5U; ++t) {
        REQUIRE(tb376fc_usb_otg_altmode_poll_and_dispatch(&silentOps, &rLcid, &retrySt, nullptr, nullptr, nullptr) == TB376FC_OTG_OK);
    }
    REQUIRE(retrySt.altmodePanEnAttempts == 2U && !retrySt.altmodePanAcked);
    tb376fc_usb_otg_unregister_dp_altmode_cb(cb);

    // 8. Live D2B regression checks:
    //    (a) Non-PD PC USB-A/BC1.2 sink (connected=1, powerRoleSource=0, pType=0, powerOpMode=1/2) -> SINK_UFP!
    {
        Tb376fcOtgUcsiState pcSt;
        tb376fc_usb_otg_ucsi_init(&pcSt);
        uint8_t pcRx[64];
        std::memset(pcRx, 0, sizeof(pcRx));
        putLe32(pcRx + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
        putLe32(pcRx + 4U, TB376FC_OTG_GLINK_TYPE_REQ_RESP);
        putLe32(pcRx + 8U, TB376FC_OTG_UCSI_OP_READ_BUF);
        putLe16(pcRx + 12U, 0x0110U);
        putLe32(pcRx + 16U, UINT32_C(0x80000900));
        pcRx[20] = TB376FC_OTG_UCSI_CMD_GET_CONNECTOR_STATUS;
        // powerOpMode=2 (BC), connected=1 (bit 19), powerRoleSource=0 (bit 20), pType=0 (bits 31:29)
        putLe32(pcRx + 28U, (2U << 16U) | (1U << 19U));
        REQUIRE(tb376fc_usb_otg_ucsi_decode_packet(&pcSt, pcRx, sizeof(pcRx)) == TB376FC_OTG_OK);
        REQUIRE(pcSt.hasConnectorStatus && pcSt.connected && !pcSt.powerRoleSource);
        REQUIRE(pcSt.role == TB376FC_OTG_ROLE_SINK_UFP && pcSt.negotiatedCurrentMa == 1500U);

        // (b) ACK_COMPLETE (bit 29) with dataLen=0 (0xa0000002) MUST NOT clobber connected/role!
        putLe32(pcRx + 16U, UINT32_C(0xa0000002));
        putLe32(pcRx + 28U, 0U);
        REQUIRE(tb376fc_usb_otg_ucsi_decode_packet(&pcSt, pcRx, sizeof(pcRx)) == TB376FC_OTG_OK);
        REQUIRE(pcSt.connected && pcSt.role == TB376FC_OTG_ROLE_SINK_UFP);

        // (c) True ErrorIndicator (bit 30 = 0x40000000) MUST prevent decoding bogus MESSAGE_IN!
        putLe32(pcRx + 16U, UINT32_C(0xc0000900));
        putLe32(pcRx + 28U, 0U);
        REQUIRE(tb376fc_usb_otg_ucsi_decode_packet(&pcSt, pcRx, sizeof(pcRx)) == TB376FC_OTG_OK);
        REQUIRE(pcSt.connected && pcSt.role == TB376FC_OTG_ROLE_SINK_UFP);
    }

    //    (d) Stale pre-WRITE unsolicited UC_NOTIFY_IND (0x13) + intermediate CCI=0x20000002 (bit 29 ACK_COMPLETE)
    //        MUST NOT abort early or return -8 (TB376FC_OTG_ERR_PROTO); bit 30 ErrorIndicator MUST return -8!
    {
        std::vector<uint8_t> staleInd(24U, 0U);
        putLe32(staleInd.data() + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
        putLe32(staleInd.data() + 4U, TB376FC_OTG_GLINK_TYPE_NOTIFY);
        putLe32(staleInd.data() + 8U, TB376FC_OTG_UCSI_OP_NOTIFY_IND);
        putLe32(staleInd.data() + 12U, UINT32_C(0x20000002));
        adsp.rxUcsiQ.push_back(staleInd);
        adsp.pendingConnChange = true;
        REQUIRE(tb376fc_usb_otg_ucsi_poll_via_mux(&adspOps, &adspLcid, &liveSt, true) == TB376FC_OTG_OK);
        REQUIRE(liveSt.connected && liveSt.role == TB376FC_OTG_ROLE_SOURCE_DFP && !adsp.pendingConnChange);

        // Verify BIT(30) ErrorIndicator causes ucsi_poll_via_mux to return TB376FC_OTG_ERR_PROTO (-8)
        // while BIT(29) AcknowledgeCommandIndicator returns TB376FC_OTG_OK!
        struct CciBitMock {
            uint32_t cciVal = 0U;
            bool sent = false;
        };
        auto cciReady = [](void *) -> bool { return true; };
        auto cciOpen  = [](void *, const char *, uint32_t, uint16_t *o) -> int { *o = 4U; return 0; };
        auto cciSend  = [](void *r, uint16_t, const void *p, uint32_t) -> int {
            auto *m = static_cast<CciBitMock *>(r);
            if (getLe32(static_cast<const uint8_t *>(p) + 0U) == TB376FC_OTG_GLINK_OWNER_UCSI) {
                m->sent = true;
                return 0;
            }
            return -1;
        };
        auto cciRecv  = [](void *r, uint16_t, uint32_t own, void *buf, uint32_t cap, uint32_t *outL) -> int {
            auto *m = static_cast<CciBitMock *>(r);
            if (own != TB376FC_OTG_GLINK_OWNER_UCSI || cap < 64U) { *outL = 0U; return -1; }
            auto *b = static_cast<uint8_t *>(buf);
            std::memset(b, 0, 64U);
            putLe32(b + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
            putLe32(b + 4U, TB376FC_OTG_GLINK_TYPE_REQ_RESP);
            putLe32(b + 8U, TB376FC_OTG_UCSI_OP_READ_BUF);
            putLe16(b + 12U, 0x0110U);
            putLe32(b + 16U, m->cciVal);
            b[20] = TB376FC_OTG_UCSI_CMD_GET_CONNECTOR_STATUS;
            *outL = 64U;
            return 0;
        };
        CciBitMock cbm;
        Tb376fcOtgGlinkOps cbmOps = { &cbm, cciReady, cciOpen, cciSend, cciRecv };
        Tb376fcOtgUcsiState cbmSt;
        tb376fc_usb_otg_ucsi_init(&cbmSt);
        cbmSt.hasCapability = true;
        cbmSt.notificationEnableSet = true;
        cbmSt.notificationEnableMask = TB376FC_OTG_UCSI_NOTIFY_EN_DP_MASK;
        uint16_t cbmLcid = 4U;
        // BIT(29) ACK_COMPLETE | CONN1_CHANGE -> OK (NOT -8!)
        cbm.cciVal = UINT32_C(0xa0000002);
        REQUIRE(tb376fc_usb_otg_ucsi_poll_via_mux(&cbmOps, &cbmLcid, &cbmSt, true) == TB376FC_OTG_OK);
        // BIT(30) ErrorIndicator -> TB376FC_OTG_ERR_PROTO (-8)!
        cbm.cciVal = UINT32_C(0xc0000000);
        REQUIRE(tb376fc_usb_otg_ucsi_poll_via_mux(&cbmOps, &cbmLcid, &cbmSt, true) == TB376FC_OTG_ERR_PROTO);
    }

    // Verify OTGR captured OTG_PAN_EN (TX/ACK_OK/PAN_ACK), OTG_UCSI_DIAG, and OTG_ALTMODE_RAW (incl. 0x12340099)!
    std::vector<uint8_t> otgrBuf(TB376FC_OTGR_MAX_SERIAL_BYTES, 0U);
    const uint32_t otgrBytes = tb376fc_otg_ring_pull(otgrBuf.data(), static_cast<uint32_t>(otgrBuf.size()));
    REQUIRE(otgrBytes > TB376FC_OTGR_HEADER_BYTES);
    const uint32_t otgrCnt = getLe32(otgrBuf.data() + 12U);
    bool sawPanTx = false, sawPanAckOk = false, sawPanAckCmd = false, sawUcsiNotif = false, sawRawUnk = false;
    for (uint32_t i = 0U; i < otgrCnt; ++i) {
        const uint8_t *rp = otgrBuf.data() + 20U + i * 24U;
        if (rp[4] == TB376FC_OTGR_SRC_OTG) {
            const uint8_t ev = rp[5];
            const uint32_t a0 = getLe32(rp + 8U);
            const uint32_t a1 = getLe32(rp + 12U);
            if (ev == TB376FC_OTGR_EVT_OTG_PAN_EN && a0 == 0U) sawPanTx = true;
            if (ev == TB376FC_OTGR_EVT_OTG_PAN_EN && a0 == 1U) sawPanAckOk = true;
            if (ev == TB376FC_OTGR_EVT_OTG_PAN_EN && a0 == 3U) sawPanAckCmd = true;
            if (ev == TB376FC_OTGR_EVT_OTG_UCSI_DIAG && (a0 & 0xffU) == TB376FC_OTG_UCSI_CMD_SET_NOTIFICATION_ENABLE) sawUcsiNotif = true;
            if (ev == TB376FC_OTGR_EVT_OTG_ALTMODE_RAW && a1 == UINT32_C(0x12340099)) sawRawUnk = true;
        }
    }
    REQUIRE(sawPanTx && sawPanAckOk && sawPanAckCmd && sawUcsiNotif && sawRawUnk);

    std::printf("  [PASS] Suite 1: UCSI 0x05/0x06/0x10/0x11 + 0x800c PAN_EN/PAN_ACK + Pin F fix + adsp.b17 interlock\n");
}

// ============================================================================
// Suite 2: Fail-Closed Gates (tb376fc-dp=0 & tb376fc-otg-host=0) & Forbidden PA/Rail Firewall
// ============================================================================
struct CountingFailOps {
    uint32_t mmioCalls = 0U;
    uint32_t i2cCalls  = 0U;
    uint32_t rpmhCalls = 0U;
};

int failRead32(void *raw, uint64_t, uint32_t *) { static_cast<CountingFailOps *>(raw)->mmioCalls++; return -1; }
int failWrite32(void *raw, uint64_t, uint32_t)  { static_cast<CountingFailOps *>(raw)->mmioCalls++; return -1; }
int failI2cRd(void *raw, uint8_t, uint8_t, uint8_t *) { static_cast<CountingFailOps *>(raw)->i2cCalls++; return -1; }
int failI2cWr(void *raw, uint8_t, uint8_t, uint8_t)   { static_cast<CountingFailOps *>(raw)->i2cCalls++; return -1; }
int failRpmh(void *raw, uint32_t, uint32_t, bool, uint32_t) { static_cast<CountingFailOps *>(raw)->rpmhCalls++; return -1; }

void testSuite2FailClosedAndFirewalls() {
    // 1. Fail-closed tb376fc-dp=0
    REQUIRE(tb376fc_dp_resolve_stage(false, 0U) == TB376FC_DP_STAGE_OFF);
    REQUIRE(tb376fc_dp_resolve_stage(true,  0U) == TB376FC_DP_STAGE_OFF);
    REQUIRE(tb376fc_dp_resolve_stage(true,  1U) == TB376FC_DP_STAGE_AUX_EDID);
    REQUIRE(tb376fc_dp_resolve_stage(true,  2U) == TB376FC_DP_STAGE_TPG_DPU);
    REQUIRE(tb376fc_dp_resolve_stage(true,  3U) == TB376FC_DP_STAGE_EXT_DISPLAY);
    REQUIRE(tb376fc_dp_resolve_stage(true, 99U) == TB376FC_DP_STAGE_OFF);

    Tb376fcDpController dp;
    tb376fc_dp_controller_init(&dp, TB376FC_DP_STAGE_OFF);
    CountingFailOps cnt;
    Tb376fcDpMmioOps mmio = { &cnt, failRead32, failWrite32, nullptr, nullptr };
    Tb376fcDpI2cOps  i2c  = { &cnt, failI2cRd, failI2cWr };
    Tb376fcDpRpmhOps rpmh = { &cnt, failRpmh };
    Tb376fcDpAltModeEvent hpd = { 0U, TB376FC_OTG_CC_CC1, 3U, 4U, false, true, false, 1U };
    REQUIRE(tb376fc_dp_process_altmode_event(&dp, &hpd, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_ERR_INERT);
    REQUIRE(cnt.mmioCalls == 0U && cnt.i2cCalls == 0U && cnt.rpmhCalls == 0U);

    // 2. Fail-closed tb376fc-otg-host=0 & PC USB 2.0 debug/NCM hard latch
    REQUIRE(!tb376fc_usb_otg_resolve_host_opt_in(false, 0U, false, 0U));
    REQUIRE(!tb376fc_usb_otg_resolve_host_opt_in(true,  0U, true,  1U)); // explicit tb376fc-otg-host=0 wins
    REQUIRE(tb376fc_usb_otg_resolve_host_opt_in(true,   1U, false, 0U));
    REQUIRE(tb376fc_usb_otg_resolve_host_opt_in(false,  0U, true,  1U));

    Tb376fcOtgBootConfig bootCfg;
    std::memset(&bootCfg, 0, sizeof(bootCfg));
    bootCfg.usbDbgActive = true;
    bootCfg.usbNcmActive = true;
    bootCfg.usbOtgOptIn  = false; // default tb376fc-otg-host=0
    Tb376fcOtgController otg;
    tb376fc_usb_otg_controller_init(&otg, &bootCfg);
    Tb376fcOtgSpmiSnapshot rdSnap;
    std::memset(&rdSnap, 0, sizeof(rdSnap));
    rdSnap.valid = true;
    rdSnap.attached = true;
    rdSnap.role = TB376FC_OTG_ROLE_SOURCE_DFP;
    rdSnap.polarity = TB376FC_OTG_CC_CC1;
    tb376fc_usb_otg_eval_drd_policy(&otg, &rdSnap, nullptr, nullptr);
    REQUIRE(otg.deviceModeLocked && !otg.hostSwapAuthorized);

    uint8_t dummyArena[TB376FC_XHCI_DMA_ARENA_BYTES];
    Tb376fcOtgDmaArena arena = { dummyArena, UINT64_C(0x88000000), TB376FC_XHCI_DMA_ARENA_BYTES };
    Tb376fcOtgMmioOps otgMmio = { &cnt, failRead32, failWrite32, nullptr, nullptr, nullptr };
    REQUIRE(tb376fc_usb_otg_enter_host_mode(&otg, &otgMmio, &arena) == TB376FC_OTG_ERR_DEVICE_LOCKED);
    REQUIRE(cnt.mmioCalls == 0U);

    // 3. Forbidden PA Firewall (0xfc800000..0xff400000, 0x0f000000..0x0f200000, 0x9f4110000..0xa00000000)
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0xfc800000ULL, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0xff3ffffcULL, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0f000000ULL, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0f1ffffcULL, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x9f4110000ULL, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x9fffffffcULL, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(TB376FC_OTG_FORBID_USB30_BCR_PA, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(TB376FC_OTG_FORBID_QUSB2_BCR_PA, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(TB376FC_OTG_FORBID_USB2_CLKREF_PA, 4ULL));

    REQUIRE(tb376fc_dp_is_forbidden_pa(0xfc800000ULL, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(0xff3ffffcULL, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(0x0f000000ULL, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(0x0f104000ULL, 4ULL, false)); // reserved GPIO 4 blocked
    REQUIRE(tb376fc_dp_is_forbidden_pa(0x0f152000ULL, 4ULL, false)); // reserved GPIO 82 blocked
    REQUIRE(!tb376fc_dp_is_forbidden_pa(TB376FC_DP_TLMM_GPIO60_PA, 4ULL, false)); // whitelisted SE3 SDA
    REQUIRE(!tb376fc_dp_is_forbidden_pa(TB376FC_DP_TLMM_GPIO61_PA, 4ULL, false)); // whitelisted SE3 SCL
    REQUIRE(tb376fc_dp_is_forbidden_pa(0x9f4110000ULL, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(0xa00000000ULL, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_FORBID_USB30_BCR_PA, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_FORBID_QUSB2_BCR_PA, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_FORBID_USB2_CLKREF_PA, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_FORBID_GUSB2PHYCFG0_PA, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_GCC_USB3_DP_BCR_PA, 4ULL, true));  // USB3 concurrent blocks global BCR!
    REQUIRE(!tb376fc_dp_is_forbidden_pa(TB376FC_DP_GCC_USB3_DP_BCR_PA, 4ULL, false));

    // Internal dual-DSI DPU11 blocks strictly forbidden
    REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_FORBID_CTL0_PA, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_FORBID_VIG0_PA, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_FORBID_VIG1_PA, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_FORBID_INTF1_PA, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_FORBID_INTF2_PA, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_FORBID_DSC01_PA, 4ULL, false));
    REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_FORBID_DSI01_PA, 4ULL, false));
    REQUIRE(!tb376fc_dp_is_allowed_dpu_pa(TB376FC_DP_FORBID_INTF1_PA, 4ULL));
    REQUIRE(tb376fc_dp_is_allowed_dpu_pa(TB376FC_DP_DPU_INTF0_PA, 4ULL));
    REQUIRE(tb376fc_dp_is_allowed_dpu_pa(TB376FC_DP_DPU_CTL1_PA, 4ULL));

    // Shared RPMh rails ldob2 & ldob4 strictly forbidden; LDOB3 & LDOB7 strictly enable-only!
    REQUIRE(!tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_FORBID_LDOB2_ADDR, 880U, false));
    REQUIRE(!tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_FORBID_LDOB2_ADDR, 880U, true));
    REQUIRE(!tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_FORBID_LDOB4_ADDR, 1200U, false));
    REQUIRE(!tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_FORBID_LDOB4_ADDR, 1200U, true));
    REQUIRE(!tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 880U, true));  // below 912 mV
    REQUIRE(!tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 912U, false)); // shared w/ eusb2_phy0!
    REQUIRE(!tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 0U, false));   // NEVER disable LDOB3!
    REQUIRE(!tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_VRM_LDOB7_ADDR, 1800U, false));// NEVER disable LDOB7!
    REQUIRE(tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 912U, true));
    REQUIRE(tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 950U, true));
    REQUIRE(tb376fc_dp_is_valid_rpmh_vote(TB376FC_DP_RPMH_VRM_LDOB7_ADDR, 1800U, true));

    // SMMU CB2 IOVA bounds: strictly [0x90000000, 0x98000000)
    REQUIRE(!tb376fc_dp_validate_cb2_ext_iova(0x80000000ULL, 4096ULL)); // internal boot FB
    REQUIRE(!tb376fc_dp_validate_cb2_ext_iova(0x82000000ULL, 4096ULL)); // internal direct scanout
    REQUIRE(!tb376fc_dp_validate_cb2_ext_iova(0xc0000000ULL, 4096ULL)); // L1[3] forbidden
    REQUIRE(tb376fc_dp_validate_cb2_ext_iova(0x90000000ULL, 3840ULL * 2160ULL * 4ULL));
    uint64_t slot3 = 0ULL;
    REQUIRE(tb376fc_dp_cb2_slot_iova(3U, &slot3) == TB376FC_DP_OK && slot3 == 0x96000000ULL);
    REQUIRE(tb376fc_dp_cb2_slot_iova(4U, &slot3) == TB376FC_DP_ERR_CB2_BOUNDS);

    std::printf("  [PASS] Suite 2: Fail-closed tb376fc-dp=0 & tb376fc-otg-host=0 + PA/Rail/CB2 firewalls\n");
}

// ============================================================================
// Full Simulated DP Hardware (QMP Combo PHY, 4nm PLL, AUX CH, DPCD Sink, EDID, DPU11, WCD939x)
// ============================================================================
struct SimDpHw {
    std::map<uint64_t, uint32_t> regs;
    std::vector<std::pair<uint64_t, uint32_t>> writeTrace;
    bool usb3Concurrent = false;

    // WCD939x Page 0x04 shadow
    uint8_t wcdPage = 0U;
    uint8_t wcd03 = 0x18U; // USB 2.0 D+/D- bits [4:3] ACTIVE!
    uint8_t wcd04 = 0x18U; // USB 2.0 D+/D- select bits

    // AUX FIFO & Sink model
    uint8_t auxTx[32] = {};
    uint32_t auxTxPos = 0U;
    uint8_t auxRx[32] = {};
    uint32_t auxRxLen = 0U;
    uint32_t auxRxPos = 0U;
    uint32_t lastAuxTransCtrl = 0U;
    uint32_t injectDeferCount = 0U;
    bool injectNack = false;
    uint32_t auxAttempts = 0U;

    // DPCD + Link training fallback simulator
    uint8_t dpcd[0x700] = {};
    uint8_t failCrAboveRateCode = 0x14U; // Fail CR for HBR3 (0x1e)
    uint8_t failEqAboveRateCode = 0x0aU; // Fail EQ for HBR2 (0x14), pass at HBR (0x0a) or RBR (0x06)
    uint8_t requiredSwing = 1U;
    bool forceEqLossOnNextRead = false;

    // I2C-over-AUX EDID ROM
    std::vector<uint8_t> edidRom;
    uint8_t edidSeg = 0U;
    uint8_t edidOff = 0U;

    // RPMh log
    uint32_t rpmhLdob3Mv = 0U;
    bool rpmhLdob3En = false;

    SimDpHw() {
        edidRom = buildTestEdid256();
        dpcd[TB376FC_DPCD_REV]            = 0x14U; // DP 1.4
        dpcd[TB376FC_DPCD_MAX_LINK_RATE]  = TB376FC_DP_RATE_HBR3_CODE;
        dpcd[TB376FC_DPCD_MAX_LANE_COUNT] = 4U | 0x80U;
        // Pre-set PLL & PHY ready + MDSS/USB30/USB3_PHY GDSC PWR_ON (verified msm_drm.ko 4nm-v1.1 status bits)
        regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDSS_GDSC_OFF] = (UINT32_C(1) << 31);
        regs[TB376FC_DP_GCC_USB30_GDSC_PA] = (UINT32_C(1) << 31);
        regs[TB376FC_DP_GCC_USB3_PHY_GDSC_PA] = (UINT32_C(1) << 31);
        regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_CMN_STATUS] = TB376FC_DP_PLL_CMN_LOCK_BIT;
        regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_C_READY_STATUS] = TB376FC_DP_PLL_C_READY_MASK;
        regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_STATUS] = TB376FC_DP_PHY_READY_MASK;
    }

    void executeAuxTransaction() {
        auxAttempts += 1U;
        if (injectNack) {
            regs[TB376FC_DP_AHB_PA + TB376FC_DP_AHB_INTR_STATUS] = TB376FC_DP_AUX_INTR_I2C_NACK;
            return;
        }
        if (injectDeferCount > 0U) {
            injectDeferCount -= 1U;
            regs[TB376FC_DP_AHB_PA + TB376FC_DP_AHB_INTR_STATUS] = TB376FC_DP_AUX_INTR_NACK_DEFER;
            return;
        }
        // AUX FIFO framing: byte 0 bits [7:5] MUST be 0; HW synthesizes Native/I2C/MOT from TRANS_CTRL!
        REQUIRE((auxTx[0] & 0xe0U) == 0U);
        const bool isRead = ((auxTx[0] & 0x10U) != 0U);
        const bool isI2c  = ((lastAuxTransCtrl & TB376FC_DP_AUX_TRANS_I2C) != 0U);
        const uint32_t addr = (static_cast<uint32_t>(auxTx[0] & 0x0fU) << 16U) |
                              (static_cast<uint32_t>(auxTx[1]) << 8U) |
                              static_cast<uint32_t>(auxTx[2]);
        const uint32_t len = (auxTxPos >= 4U) ? (static_cast<uint32_t>(auxTx[3]) + 1U) : 0U;

        auxRxPos = 0U;
        auxRxLen = 1U;
        auxRx[0] = 0x00U; // AUX ACK

        if (!isI2c && !isRead) {
            for (uint32_t i = 0U; i < len && (addr + i) < sizeof(dpcd); ++i) {
                dpcd[addr + i] = auxTx[4U + i];
            }
            updateLinkTrainingStatus();
        } else if (!isI2c && isRead) {
            if (forceEqLossOnNextRead && addr == TB376FC_DPCD_SINK_COUNT) {
                dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x11U; // CR only, EQ lost!
                dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x11U;
                dpcd[TB376FC_DPCD_LANE_ALIGN_STATUS] = 0x00U;
                forceEqLossOnNextRead = false;
            }
            for (uint32_t i = 0U; i < len && (addr + i) < sizeof(dpcd); ++i) {
                auxRx[1U + i] = dpcd[addr + i];
            }
            auxRxLen = 1U + len;
        } else if (isI2c && !isRead) {
            if (addr == 0x30U && len >= 1U) {
                edidSeg = auxTx[4U];
            } else if (addr == 0x50U && len >= 1U) {
                edidOff = auxTx[4U];
            }
        } else if (isI2c && isRead) {
            if (addr == 0x50U && len > 0U) {
                const uint32_t base = static_cast<uint32_t>(edidSeg) * 256U + edidOff;
                for (uint32_t i = 0U; i < len; ++i) {
                    const uint32_t idx = base + i;
                    auxRx[1U + i] = (idx < edidRom.size()) ? edidRom[idx] : 0U;
                }
                edidOff = static_cast<uint8_t>(edidOff + len);
                auxRxLen = 1U + len;
            }
        }
        regs[TB376FC_DP_AHB_PA + TB376FC_DP_AHB_INTR_STATUS] = TB376FC_DP_AUX_INTR_DONE;
    }

    void updateLinkTrainingStatus() {
        const uint8_t rate  = dpcd[TB376FC_DPCD_LINK_BW_SET];
        const uint8_t tp    = static_cast<uint8_t>(dpcd[TB376FC_DPCD_TRAINING_PATTERN_SET] & 0x0fU);
        const uint8_t swing = static_cast<uint8_t>(dpcd[TB376FC_DPCD_TRAINING_LANE0_SET] & 0x03U);

        if (tp == 1U) {
            if (rate > failCrAboveRateCode) {
                dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x00U;
                dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x00U;
                dpcd[TB376FC_DPCD_ADJUST_REQ_LANE0_1] = 0x33U;
                dpcd[TB376FC_DPCD_ADJUST_REQ_LANE2_3] = 0x33U;
            } else if (swing < requiredSwing) {
                dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x00U;
                dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x00U;
                const uint8_t req = static_cast<uint8_t>((requiredSwing & 0x03U) | ((requiredSwing & 0x03U) << 4U));
                dpcd[TB376FC_DPCD_ADJUST_REQ_LANE0_1] = req;
                dpcd[TB376FC_DPCD_ADJUST_REQ_LANE2_3] = req;
            } else {
                dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x11U; // CR_DONE all lanes
                dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x11U;
            }
        } else if (tp == 2U || tp == 3U || tp == 7U) {
            if (rate > failEqAboveRateCode) {
                dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x11U; // CR stays, EQ fails
                dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x11U;
                dpcd[TB376FC_DPCD_LANE_ALIGN_STATUS] = 0x00U;
            } else {
                dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x77U; // CR + EQ + SYM_LOCK
                dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x77U;
                dpcd[TB376FC_DPCD_LANE_ALIGN_STATUS] = 0x01U;
            }
        }
    }
};

int simDpRead32(void *raw, uint64_t pa, uint32_t *outVal) {
    auto *hw = static_cast<SimDpHw *>(raw);
    REQUIRE(!tb376fc_dp_is_forbidden_pa(pa, 4ULL, hw->usb3Concurrent));
    if (pa == TB376FC_DP_AUX_PA + TB376FC_DP_AUX_DATA) {
        const uint32_t pos = hw->auxRxPos;
        const uint8_t b = (hw->auxRxPos < hw->auxRxLen) ? hw->auxRx[hw->auxRxPos++] : 0U;
        *outVal = (pos == 0U)
            ? (static_cast<uint32_t>(b) << 12U)
            : (((pos - 1U) << 16U) | (static_cast<uint32_t>(b) << 8U));
        return 0;
    }
    auto it = hw->regs.find(pa);
    *outVal = (it != hw->regs.end()) ? it->second : 0U;
    return 0;
}

int simDpWrite32(void *raw, uint64_t pa, uint32_t val) {
    auto *hw = static_cast<SimDpHw *>(raw);
    REQUIRE(!tb376fc_dp_is_forbidden_pa(pa, 4ULL, hw->usb3Concurrent));
    hw->writeTrace.emplace_back(pa, val);

    if (pa == TB376FC_DP_AUX_PA + TB376FC_DP_AUX_TRANS_CTRL) {
        hw->lastAuxTransCtrl = val;
        if ((val & TB376FC_DP_AUX_TRANS_CLEAR) != 0U) {
            hw->auxTxPos = 0U;
        }
        if ((val & TB376FC_DP_AUX_TRANS_GO) != 0U) {
            hw->executeAuxTransaction();
        }
        hw->regs[pa] = val;
        return 0;
    }
    if (pa == TB376FC_DP_AUX_PA + TB376FC_DP_AUX_DATA) {
        if ((val & TB376FC_DP_AUX_DATA_READ) != 0U) {
            REQUIRE((hw->regs[TB376FC_DP_AUX_PA + TB376FC_DP_AUX_TRANS_CTRL] & TB376FC_DP_AUX_TRANS_GO) == 0U);
            hw->auxRxPos = 0U;
        } else {
            if ((val & TB376FC_DP_AUX_DATA_INDEX_WRITE) != 0U) {
                hw->auxTxPos = 0U;
            }
            if (hw->auxTxPos < sizeof(hw->auxTx)) {
                hw->auxTx[hw->auxTxPos++] = static_cast<uint8_t>((val >> 8U) & 0xffU);
            }
        }
        return 0;
    }
    if (pa == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL) {
        if (val == TB376FC_DP_LINK_STATE_SEND_VIDEO) {
            hw->regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_READY] = TB376FC_DP_LINK_READY_VIDEO_BIT;
        } else if (val == TB376FC_DP_LINK_STATE_PUSH_IDLE) {
            hw->regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_READY] = 0U;
            hw->regs[TB376FC_DP_AHB_PA + TB376FC_DP_AHB_INTR_STATUS2] |= TB376FC_DP_AHB_INTR2_IDLE_SENT;
        }
    }
    if (pa == TB376FC_DP_AHB_PA + TB376FC_DP_AHB_INTR_STATUS2 && (val & TB376FC_DP_AHB_INTR2_IDLE_ACK) != 0U) {
        hw->regs[pa] &= ~TB376FC_DP_AHB_INTR2_IDLE_SENT;
        return 0;
    }
    if (pa == TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FLUSH &&
        hw->regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_TIMING_EN] == 0U &&
        hw->regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_INTF_ACTIVE] == 0U) {
        hw->regs[pa] = 0U;
        return 0;
    }
    // Auto-clear RCGR CMD_UPDATE bit 0 and emulate DP-private CBCR CLK_OFF bit 31 on enable/disable
    if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_AUX_RCGR_OFF ||
        pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_RCGR_OFF ||
        pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_RCGR_OFF) {
        hw->regs[pa] = val & ~UINT32_C(1);
        return 0;
    }
    if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_AUX_CBCR_OFF ||
        pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_CBCR_OFF ||
        pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_INTF_OFF ||
        pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_CBCR_OFF) {
        hw->regs[pa] = ((val & 1U) != 0U)
            ? (val & ~(UINT32_C(1) << 31))
            : (val | (UINT32_C(1) << 31));
        return 0;
    }
    hw->regs[pa] = val;
    return 0;
}

int simWcdI2cRd(void *raw, uint8_t addr, uint8_t reg, uint8_t *outVal) {
    auto *hw = static_cast<SimDpHw *>(raw);
    REQUIRE(addr == TB376FC_DP_WCD_USBSS_I2C_ADDR);
    REQUIRE(hw->wcdPage == TB376FC_DP_WCD_PAGE_CTRL || hw->wcdPage == TB376FC_DP_WCD_PAGE_SWITCH);
    if (hw->wcdPage == TB376FC_DP_WCD_PAGE_CTRL) {
        *outVal = 0U;
        return 0;
    }
    if (reg == TB376FC_DP_WCD_REG_SW_ENABLE) {
        *outVal = hw->wcd03;
    } else if (reg == TB376FC_DP_WCD_REG_SW_SELECT0) {
        *outVal = hw->wcd04;
    } else if (reg == TB376FC_DP_WCD_REG_SW_STATUS1) {
        if ((hw->wcd03 & 0x60U) == 0x60U) {
            *outVal = ((hw->wcd04 & 0xc0U) == TB376FC_DP_WCD_SEL_CC1)
                ? TB376FC_DP_WCD_STATUS_CC1
                : (((hw->wcd04 & 0xc0U) == TB376FC_DP_WCD_SEL_CC2) ? TB376FC_DP_WCD_STATUS_CC2 : 0U);
        } else {
            *outVal = 0U;
        }
    } else {
        *outVal = 0U;
    }
    return 0;
}

int simWcdI2cWr(void *raw, uint8_t addr, uint8_t reg, uint8_t val) {
    auto *hw = static_cast<SimDpHw *>(raw);
    REQUIRE(addr == TB376FC_DP_WCD_USBSS_I2C_ADDR);
    if (reg == TB376FC_DP_WCD_REG_PAGE_SEL) {
        hw->wcdPage = val;
    } else if (hw->wcdPage == TB376FC_DP_WCD_PAGE_SWITCH && reg == TB376FC_DP_WCD_REG_SW_ENABLE) {
        REQUIRE((val & TB376FC_DP_WCD_DNDP_PRESERVE_MASK) == TB376FC_DP_WCD_DNDP_PRESERVE_MASK);
        hw->wcd03 = val;
    } else if (hw->wcdPage == TB376FC_DP_WCD_PAGE_SWITCH && reg == TB376FC_DP_WCD_REG_SW_SELECT0) {
        REQUIRE((val & TB376FC_DP_WCD_DNDP_PRESERVE_MASK) == TB376FC_DP_WCD_DNDP_PRESERVE_MASK);
        hw->wcd04 = val;
    }
    return 0;
}

int simRpmhVote(void *raw, uint32_t vrmAddr, uint32_t mv, bool en, uint32_t) {
    auto *hw = static_cast<SimDpHw *>(raw);
    REQUIRE(tb376fc_dp_is_valid_rpmh_vote(vrmAddr, mv, en));
    if (vrmAddr == TB376FC_DP_RPMH_VRM_LDOB3_ADDR) {
        hw->rpmhLdob3Mv = mv;
        hw->rpmhLdob3En = en;
    }
    return 0;
}

// ============================================================================
// Suite 3: QMP Combo PHY Orientation Flip, WCD939x D+/D- Preservation & 4nm PLL
// ============================================================================
void testSuite3PhyWcdAndPll() {
    SimDpHw hw;
    Tb376fcDpMmioOps mmio = { &hw, simDpRead32, simDpWrite32, nullptr, nullptr };
    Tb376fcDpI2cOps  i2c  = { &hw, simWcdI2cRd, simWcdI2cWr };

    // 1. WCD939x CC1 -> CC2 -> OFF while preserving D+/D- bits [4:3] = 0x18
    uint8_t st07 = 0U;
    REQUIRE(tb376fc_dp_wcd_usbss_set_orientation(&i2c, TB376FC_OTG_CC_CC1, true, &st07) == TB376FC_DP_OK);
    REQUIRE(st07 == TB376FC_DP_WCD_STATUS_CC1 && (hw.wcd03 & 0x18U) == 0x18U && (hw.wcd04 & 0xc0U) == 0x40U);

    REQUIRE(tb376fc_dp_wcd_usbss_set_orientation(&i2c, TB376FC_OTG_CC_CC2, true, &st07) == TB376FC_DP_OK);
    REQUIRE(st07 == TB376FC_DP_WCD_STATUS_CC2 && (hw.wcd03 & 0x18U) == 0x18U && (hw.wcd04 & 0xc0U) == 0x80U);

    REQUIRE(tb376fc_dp_wcd_usbss_set_orientation(&i2c, TB376FC_OTG_CC_NONE, false, &st07) == TB376FC_DP_OK);
    REQUIRE((hw.wcd03 & 0x60U) == 0x00U && (hw.wcd03 & 0x18U) == 0x18U);

    // 2. QMP Combo PHY Reset & Orientation Flip (CC1 4-lane vs CC2 2-lane multiFunc)
    REQUIRE(tb376fc_dp_qmp_usb_reset(&mmio, TB376FC_OTG_CC_CC1, false) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_QMP_COM_PA + TB376FC_DP_COM_PHY_MODE_CTRL] == 0x02U);
    REQUIRE(hw.regs[TB376FC_DP_QMP_COM_PA + TB376FC_DP_COM_TYPEC_CTRL] == 0x02U);
    REQUIRE(hw.regs[TB376FC_DP_QMP_COM_PA + TB376FC_DP_COM_SW_RESET] == 0x00U);
    REQUIRE(hw.regs[TB376FC_DP_QMP_COM_PA + TB376FC_DP_COM_RESET_OVRD_CTRL] == 0x00U);

    REQUIRE(tb376fc_dp_qmp_usb_reset(&mmio, TB376FC_OTG_CC_CC2, true) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_QMP_COM_PA + TB376FC_DP_COM_PHY_MODE_CTRL] == 0x03U);
    REQUIRE(hw.regs[TB376FC_DP_QMP_COM_PA + TB376FC_DP_COM_TYPEC_CTRL] == 0x03U);

    // 3. PHY v420 AUX Setup + 4nm-v1.1 PLL VCO/DIV (verified msm_drm.ko table_A / 38.4 MHz & DP_PHY_MODE/SPARE0)
    REQUIRE(tb376fc_dp_phy_v420_aux_setup(&mmio, TB376FC_OTG_CC_CC2, 2U, true) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_PD_CTL] == 0x67U);
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_AUX_CFG0 + 8U] == 0xa4U); // AUX_CFG2 at +0x28
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_MODE] == 0x4cU);         // Verified CC2 flipped mode
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_SPARE0] == 0x22U);       // Verified (orient=2<<4)|lanes=2

    const uint32_t rates[4] = {
        TB376FC_DP_RATE_RBR_KHZ, TB376FC_DP_RATE_HBR_KHZ, TB376FC_DP_RATE_HBR2_KHZ, TB376FC_DP_RATE_HBR3_KHZ
    };
    const uint32_t expVco[4] = { 8100000U, 8100000U, 10800000U, 8100000U };
    for (int i = 0; i < 4; ++i) {
        Tb376fcDpPll4nmConfig cfg;
        REQUIRE(tb376fc_dp_pll_4nm_calc(rates[i], &cfg) == TB376FC_DP_OK);
        REQUIRE(cfg.vcoRateKhz == expVco[i]);
        REQUIRE(tb376fc_dp_pll_4nm_recalc_vco_khz(&cfg) == expVco[i]);
        REQUIRE((cfg.vcoRateKhz / cfg.hsclkDiv) == (rates[i] * 10U));
        REQUIRE(tb376fc_dp_pll_4nm_configure(&mmio, &cfg) == TB376FC_DP_OK);
    }
    // AUX_CFG2 (+0x28) must still be 0xa4 (untouched by VCO_DIV at +0x70!)
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_AUX_CFG0 + 8U] == 0xa4U);

    // 4. Pixel M/N/D calculation for 1080p60 (148.5 MHz from 1350 MHz) & 4K60 (594 MHz from 1350 MHz) + 2*M <= N!
    Tb376fcDpPixelMnd mnd;
    REQUIRE(tb376fc_dp_pixel_mnd_calc(1350000U, 148500U, &mnd) == TB376FC_DP_OK);
    REQUIRE(mnd.actualClkKhz >= 148490U && mnd.actualClkKhz <= 148510U);
    REQUIRE(mnd.m == 0U || (static_cast<uint32_t>(mnd.m) * 2U) <= static_cast<uint32_t>(mnd.n));
    REQUIRE(tb376fc_dp_pixel_mnd_calc(1350000U, 594000U, &mnd) == TB376FC_DP_OK);
    REQUIRE(mnd.actualClkKhz >= 593990U && mnd.actualClkKhz <= 594010U);
    REQUIRE(mnd.m == 0U || (static_cast<uint32_t>(mnd.m) * 2U) <= static_cast<uint32_t>(mnd.n));

    // 5. TX swing/pre-emphasis running.dtb table bounds
    uint8_t drv = 0U, pre = 0U;
    REQUIRE(tb376fc_dp_phy_tx_get_swing_pre(TB376FC_DP_RATE_HBR_KHZ, 0U, 0U, &drv, &pre) == TB376FC_DP_OK);
    REQUIRE(drv == 0x07U && pre == 0x00U);
    REQUIRE(tb376fc_dp_phy_tx_get_swing_pre(TB376FC_DP_RATE_HBR2_KHZ, 1U, 2U, &drv, &pre) == TB376FC_DP_OK);
    REQUIRE(drv == 0x1fU && pre == 0x16U);
    REQUIRE(tb376fc_dp_phy_tx_get_swing_pre(TB376FC_DP_RATE_HBR2_KHZ, 3U, 1U, &drv, &pre) == TB376FC_DP_ERR_ARG); // 0xff invalid

    std::printf("  [PASS] Suite 3: WCD939x D+/D- safe flip + QMP v420 reset + 4nm DP PLL + Pixel MND\n");
}

// ============================================================================
// Suite 4: AUX CH Retry/NACK + EDID CTA-861 Parsing + Link Training CR+EQ Fallback
// ============================================================================
void testSuite4AuxEdidAndLinkTrainFallback() {
    SimDpHw hw;
    Tb376fcDpMmioOps mmio = { &hw, simDpRead32, simDpWrite32, nullptr, nullptr };
    REQUIRE(tb376fc_dp_aux_init(&mmio) == TB376FC_DP_OK);

    // 1. AUX DEFER retry -> succeeds on 3rd attempt
    hw.injectDeferCount = 2U;
    uint8_t dpcd[16];
    REQUIRE(tb376fc_dp_aux_read_dpcd(&mmio, TB376FC_DPCD_REV, dpcd, 16U) == TB376FC_DP_OK);
    REQUIRE(hw.auxAttempts == 3U && dpcd[0] == 0x14U && dpcd[1] == TB376FC_DP_RATE_HBR3_CODE);

    // 2. AUX DEFER exhaustion
    hw.injectDeferCount = 10U;
    REQUIRE(tb376fc_dp_aux_read_dpcd(&mmio, TB376FC_DPCD_REV, dpcd, 4U) == TB376FC_DP_ERR_AUX_DEFER);
    hw.injectDeferCount = 0U;

    // 3. AUX NACK
    hw.injectNack = true;
    uint8_t reply = 0U;
    REQUIRE(tb376fc_dp_aux_transfer(&mmio, TB376FC_DP_AUX_CMD_NATIVE_READ, 0U, dpcd, 4U, true, &reply) == TB376FC_DP_ERR_AUX_NACK);
    REQUIRE(reply == 0x01U);
    hw.injectNack = false;

    // 4. I2C-over-AUX EDID read + CTA-861 Video/Audio SAD parsing + RFC 4122 v5 UUID
    uint8_t edidRaw[512];
    size_t edidBytes = 0U;
    REQUIRE(tb376fc_dp_aux_read_edid(&mmio, edidRaw, sizeof(edidRaw), &edidBytes) == TB376FC_DP_OK);
    REQUIRE(edidBytes == 256U);

    Tb376fcDpEdidInfo edid;
    REQUIRE(tb376fc_dp_edid_parse(edidRaw, edidBytes, &edid) == TB376FC_DP_OK);
    REQUIRE(edid.valid && edid.blockCount == 2U);
    REQUIRE(std::strcmp(edid.manufacturerId, "LEN") == 0);
    REQUIRE(std::strcmp(edid.monitorName, "TB376FC-MON") == 0);
    REQUIRE(edid.modeCount == 3U); // 1080p60 preferred DTD + 4K60 VIC 97 + 720p60 VIC 4
    REQUIRE(edid.modes[0].hActive == 1920U && edid.modes[0].vActive == 1080U && edid.modes[0].preferred);
    REQUIRE(edid.modes[1].hActive == 3840U && edid.modes[1].vActive == 2160U && edid.modes[1].refreshHz == 60U);
    REQUIRE(edid.basicAudioSupported && edid.lpcmSupported && edid.hbrSupported && edid.audioMaxChannels == 8U);
    REQUIRE(edid.speakerAllocMask == 0x4fU);
    REQUIRE(tb376fc_dp_compute_dpi(&edid, 1920U, 1080U) == 81U);

    uint8_t uuid[16];
    tb376fc_dp_build_ext_uuid(&edid, UINT64_C(0x376fc00000000a5), uuid);
    REQUIRE((uuid[6] & 0xf0U) == 0x50U && (uuid[8] & 0xc0U) == 0x80U);

    // 5. Link training CR+EQ fallback: HBR3 (fail CR) -> HBR2 (fail EQ) -> HBR (swing 0->1, LOCK!)
    Tb376fcDpPll4nmConfig pll;
    Tb376fcDpLinkTrainResult res;
    REQUIRE(tb376fc_dp_link_train(&mmio, TB376FC_DP_RATE_HBR3_CODE, 4U, 4U, &pll, &res) == TB376FC_DP_OK);
    REQUIRE(res.crLocked && res.eqLocked);
    REQUIRE(res.trainedRateCode == TB376FC_DP_RATE_HBR_CODE && res.trainedRateKhz == TB376FC_DP_RATE_HBR_KHZ);
    REQUIRE(res.trainedLanes == 4U && res.swingLevel[0] == 1U);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == 0x00U);
    REQUIRE(tb376fc_dp_send_video(&mmio) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == TB376FC_DP_LINK_STATE_SEND_VIDEO);

    // 6. Full fallback all the way down to RBR: HBR3 -> HBR2 -> HBR -> RBR!
    hw.failCrAboveRateCode = TB376FC_DP_RATE_HBR_CODE;
    hw.failEqAboveRateCode = TB376FC_DP_RATE_RBR_CODE;
    REQUIRE(tb376fc_dp_link_train(&mmio, TB376FC_DP_RATE_HBR3_CODE, 4U, 4U, &pll, &res) == TB376FC_DP_OK);
    REQUIRE(res.trainedRateCode == TB376FC_DP_RATE_RBR_CODE && res.trainedRateKhz == TB376FC_DP_RATE_RBR_KHZ);

    std::printf("  [PASS] Suite 4: AUX retry/DEFER/NACK + EDID CTA-861 + Link Training HBR3->HBR2->HBR->RBR\n");
}

// ============================================================================
// Suite 5: DP 1.4 Audio (LPCM & HBR) + DPU11 CTL_1/INTF_0 + End-to-End Orchestrator
// ============================================================================
void testSuite5AudioDpuAndEndToEnd() {
    SimDpHw hw;
    hw.failCrAboveRateCode = TB376FC_DP_RATE_HBR3_CODE;
    hw.failEqAboveRateCode = TB376FC_DP_RATE_HBR2_CODE; // Lock at HBR2 4-lane (supports 4K60!)

    Tb376fcDpMmioOps mmio = { &hw, simDpRead32, simDpWrite32, nullptr, nullptr };
    Tb376fcDpI2cOps  i2c  = { &hw, simWcdI2cRd, simWcdI2cWr };
    Tb376fcDpRpmhOps rpmh = { &hw, simRpmhVote };

    // 1. End-to-End Stage 3 Plug -> Link Train -> Mode -> Audio LPCM -> DPU11 CTL_1 -> IRQ_HPD Retrain -> Unplug
    Tb376fcDpController ctrl;
    tb376fc_dp_controller_init(&ctrl, TB376FC_DP_STAGE_EXT_DISPLAY);
    Tb376fcDpAltModeEvent plugEvt = { 0U, TB376FC_OTG_CC_CC1, 3U, 4U, false, true, false, 1U };
    REQUIRE(tb376fc_dp_process_altmode_event(
                &ctrl, &plugEvt, &mmio, &i2c, &rpmh,
                TB376FC_DP_CB2_EXT_IOVA_BASE, 1920U * 4U) == TB376FC_DP_OK);
    REQUIRE(ctrl.active && ctrl.linkTrained && ctrl.dpuActive && ctrl.audioActive && ctrl.extDisplayHotplugged);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == TB376FC_DP_LINK_STATE_SEND_VIDEO);
    REQUIRE(!hw.rpmhLdob3En && hw.rpmhLdob3Mv == 0U); // Default v7: UEFI live 880 mV LDOB3 untouched!
    REQUIRE(ctrl.trainRes.trainedRateCode == TB376FC_DP_RATE_HBR2_CODE);
    REQUIRE(ctrl.activeMode.hActive == 1920U && ctrl.activeMode.vActive == 1080U);
    REQUIRE(!ctrl.dpuTopo.dualLm && ctrl.dpuTopo.ctlFlushMask == TB376FC_DP_CTL_FLUSH_SINGLE_LM);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_TOP] == TB376FC_DP_CTL_TOP_ACTIVE_VID);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_INTF_ACTIVE] == 1U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FLUSH] == TB376FC_DP_CTL_FLUSH_SINGLE_LM);
    REQUIRE((hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG] & TB376FC_DP_AUDIO_CFG_ENABLE) != 0U);
    REQUIRE((hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG] & TB376FC_DP_AUDIO_CFG_HBR_EN) == 0U);
    // Verify exact LPCM 48 kHz over HBR2 (540 MHz): M_aud = (512 * 48000 * 32768) / 540000000 = 1491
    REQUIRE(ctrl.audioTiming.maud == 1491U && ctrl.audioTiming.naud == 32768U);

    // 2. DP Audio HBR 192 kHz 8-ch 24-bit configuration
    Tb376fcDpAudioConfig hbrCfg = { TB376FC_DP_AUDIO_FMT_HBR, 192000U, 8U, 24U, 0x13U };
    Tb376fcDpAudioTiming hbrTm;
    REQUIRE(tb376fc_dp_audio_configure(
                &mmio, &hbrCfg, &ctrl.activeMode, TB376FC_DP_RATE_HBR2_KHZ, 4U, &hbrTm) == TB376FC_DP_OK);
    REQUIRE((hbrTm.audioCfgReg & TB376FC_DP_AUDIO_CFG_HBR_EN) != 0U);
    REQUIRE(hbrTm.streamWords[0] == UINT32_C(0x3a090000)); // HB1=0x09 (HBR), PB1=0x3a in [31:16]
    REQUIRE(hbrTm.acrCtrlReg == UINT32_C(0x80004120));     // HBR2 ACR sel=2
    REQUIRE(hbrTm.sdpCfgReg == TB376FC_DP_SDP_CFG_AUDIO_MASK);
    // HBR 192 kHz -> 4x packet rate = 768 kHz -> M_aud = 1491 * 16 = 23861
    REQUIRE(hbrTm.maud >= 23860U && hbrTm.maud <= 23862U);

    // 3. DPU11 Dual-LM 4K UHD (3840x2160@60) Topology + CB2 Slot 1 Flip + Colorbar Fill
    Tb376fcDpTimingMode mode4k = ctrl.edid.modes[1];
    REQUIRE(mode4k.hActive == 3840U && mode4k.vActive == 2160U);
    Tb376fcDpDpuTopology topo4k;
    REQUIRE(tb376fc_dp_dpu_configure_pipeline(&mmio, &mode4k, UINT64_C(0x92000000), 3840U * 4U, &topo4k) == TB376FC_DP_OK);
    REQUIRE(topo4k.dualLm && topo4k.lmWidth == 1920U);
    REQUIRE(topo4k.ctlFlushMask == TB376FC_DP_CTL_FLUSH_DUAL_LM);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_MERGE_3D_ACTIVE] == TB376FC_DP_CTL_MERGE3D1_BIT);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA1_PA + TB376FC_DP_SSPP_SRC0_ADDR] == (0x92000000U + 1920U * 4U));
    // Reject flip into internal display CB2 window 0x82000000
    REQUIRE(tb376fc_dp_dpu_flip_iova(&mmio, &topo4k, UINT64_C(0x82000000), 3840U * 4U) == TB376FC_DP_ERR_CB2_BOUNDS);
    REQUIRE(tb376fc_dp_dpu_flip_iova(&mmio, &topo4k, UINT64_C(0x94000000), 3840U * 4U) == TB376FC_DP_OK);

    // Color-bar BGRA8888 sanity check (no UB, no OOB)
    std::vector<uint32_t> fb(64U * 8U, 0U);
    tb376fc_dp_fill_colorbar_bgra8888(fb.data(), 64U, 8U, 64U);
    REQUIRE(fb[0] == 0xffffffffU && fb[63] == 0xff101010U);

    // 4. Short-pulse IRQ_HPD retrain when EQ lock drops
    hw.forceEqLossOnNextRead = true;
    Tb376fcDpAltModeEvent irqEvt = { 0U, TB376FC_OTG_CC_CC1, 3U, 4U, false, true, true, 2U };
    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &irqEvt, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_OK);
    REQUIRE(ctrl.irqHpdRetrains == 1U && ctrl.linkTrained);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == TB376FC_DP_LINK_STATE_SEND_VIDEO);

    // 5. Clean Disconnect Teardown (quiesces CTL_1, disables audio/mainlink/pixel/link/PLL/AUX/SBU, preserves USB 2.0 D+/D-!)
    Tb376fcDpAltModeEvent discEvt = { 0U, TB376FC_OTG_CC_NONE, 0U, 0U, false, false, false, 3U };
    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &discEvt, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_OK);
    REQUIRE(!ctrl.active && !ctrl.dpuActive && !ctrl.audioActive && !ctrl.linkTrained);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_TIMING_EN] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_PD_CTL] == 0x02U);
    REQUIRE((hw.wcd03 & 0x18U) == 0x18U); // D+/D- untouched!

    // 5b. Plug #2 Re-Attach after clean DISCONN -> trains cleanly & sends video + post-SEND_VIDEO audio!
    const size_t traceBeforeP2 = hw.writeTrace.size();
    Tb376fcDpAltModeEvent plug2Evt = { 0U, TB376FC_OTG_CC_CC1, 3U, 4U, false, true, false, 4U };
    REQUIRE(tb376fc_dp_process_altmode_event(
                &ctrl, &plug2Evt, &mmio, &i2c, &rpmh,
                TB376FC_DP_CB2_EXT_IOVA_BASE, 1920U * 4U) == TB376FC_DP_OK);
    REQUIRE(ctrl.active && ctrl.linkTrained && ctrl.dpuActive && ctrl.audioActive && ctrl.extDisplayHotplugged);
    REQUIRE(ctrl.trainRes.trainedRateCode == TB376FC_DP_RATE_HBR2_CODE && ctrl.trainRes.trainedLanes == 4U);
    {
        int idxSendVid = -1, idxAudioCfg = -1;
        for (size_t i = traceBeforeP2; i < hw.writeTrace.size(); ++i) {
            if (hw.writeTrace[i].first == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL &&
                hw.writeTrace[i].second == TB376FC_DP_LINK_STATE_SEND_VIDEO && idxSendVid < 0) {
                idxSendVid = static_cast<int>(i);
            }
            if (hw.writeTrace[i].first == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG &&
                (hw.writeTrace[i].second & TB376FC_DP_AUDIO_CFG_ENABLE) != 0U && idxAudioCfg < 0) {
                idxAudioCfg = static_cast<int>(i);
            }
        }
        REQUIRE(idxSendVid >= 0 && idxAudioCfg > idxSendVid);
    }

    // 6. Verify ZERO writes in entire 4-lane DP-only run hit any forbidden PA or internal dual-DSI block
    //    (0x00150008 QMP DP-only POR pulse is explicitly allowed when usb3Concurrent==false and blocked when true!)
    for (const auto &kv : hw.writeTrace) {
        REQUIRE(!tb376fc_dp_is_forbidden_pa(kv.first, 4ULL, false));
    }

    std::printf("  [PASS] Suite 5: DP Audio LPCM/HBR + DPU11 CTL_1/INTF_0 1080p & 4K + IRQ_HPD + Teardown\n");
}

// ============================================================================
// Suite 6: OTGR Persistent Ring + Silicon Host<->Device Switch (QSCRATCH/GUCTL1)
//          + USB Hub (0x09) + Downstream MSC READ/WRITE(10)/RO + HID Boot Bridge
// ============================================================================
uint32_t hostTestCrc32Update(uint32_t crc, const uint8_t *buf, size_t len) {
    for (size_t i = 0U; i < len; ++i) {
        crc ^= buf[i];
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = static_cast<uint32_t>(-static_cast<int32_t>(crc & 1U));
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return crc;
}

uint16_t rdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8U));
}
uint32_t rdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) | (static_cast<uint32_t>(p[3]) << 24U);
}
uint32_t rdBe32(const uint8_t *p) {
    return (static_cast<uint32_t>(p[0]) << 24U) | (static_cast<uint32_t>(p[1]) << 16U) |
           (static_cast<uint32_t>(p[2]) << 8U) | static_cast<uint32_t>(p[3]);
}
uint16_t rdBe16(const uint8_t *p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8U) | p[1]);
}
void wrLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xffU);
    p[2] = static_cast<uint8_t>((v >> 16U) & 0xffU);
    p[3] = static_cast<uint8_t>((v >> 24U) & 0xffU);
}
void wrBe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>((v >> 24U) & 0xffU);
    p[1] = static_cast<uint8_t>((v >> 16U) & 0xffU);
    p[2] = static_cast<uint8_t>((v >> 8U) & 0xffU);
    p[3] = static_cast<uint8_t>(v & 0xffU);
}
uint8_t epAddrToDciHost(uint8_t epAddr) {
    const uint8_t epNum = static_cast<uint8_t>(epAddr & 0x0fU);
    if (epNum == 0U) return 1U;
    return static_cast<uint8_t>((epNum * 2U) + ((epAddr & 0x80U) ? 1U : 0U));
}

struct SimDispXhciHubHw {
    uint8_t *dmaVirt = nullptr;
    uint64_t dmaPhys = 0ULL;
    uint32_t dmaSize = 0U;

    uint32_t gsnpsid       = TB376FC_OTG_DWC3_GSNPSID_3110;
    uint32_t gctl          = (TB376FC_OTG_DWC3_PRTCAP_DEVICE << TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT);
    uint32_t gsts          = TB376FC_OTG_DWC3_CURMOD_DEVICE;
    uint32_t guctl1        = 0x00000020U;
    uint32_t guctl3        = 0x00000000U;
    uint32_t dctl          = TB376FC_OTG_DWC3_DCTL_RUN_STOP;
    uint32_t dsts          = 0U;
    uint32_t devten        = 0x0000001fU;
    uint32_t gusb2phycfg0  = TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY;
    uint32_t gusb3pipectl0 = TB376FC_OTG_DWC3_GUSB3PIPE_SUSPHY;
    uint32_t hsPhyCtrl     = TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD | TB376FC_OTG_QSCRATCH_HS_VBUS_VALID;
    uint32_t ssPhyCtrl     = TB376FC_OTG_QSCRATCH_SS_LANE0_PWR;
    std::vector<uint32_t> hsPhyTrace;
    uint32_t totalDelayUs  = 0U;

    uint32_t capLen = 0x20U, hciVer = 0x0110U, dbOff = 0x2000U, rtsOff = 0x1000U;
    uint32_t maxSlots = 8U, maxPorts = 2U;
    uint32_t usbcmd = 0U, usbsts = TB376FC_XHCI_STS_HCH, configReg = 0U, iman = 0U;
    uint64_t crcr = 0ULL, dcbaap = 0ULL, erstba = 0ULL, erdp = 0ULL;
    uint32_t portsc[2] = {
        TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP | (TB376FC_XHCI_SPEED_HS << TB376FC_XHCI_PORTSC_SPEED_SHIFT),
        TB376FC_XHCI_PORTSC_PP,
    };

    uint32_t cmdDeqIdx = 0U, evtEnqIdx = 0U;
    uint8_t  cmdCycle = 1U, evtCycle = 1U;
    uint8_t  nextSlotId = 1U;

    // Hub state (4 ports: 1=MSC HS, 2=KBD LS, 3=MOUSE FS, 4=empty)
    bool     hubPortPowered[5] = {};
    uint16_t hubPortSts[5]     = { 0U, 0x0401U, 0x0201U, 0x0001U, 0x0000U };
    uint16_t hubPortChg[5]     = { 0U, 0x0001U, 0x0001U, 0x0001U, 0x0000U };
    uint32_t hubPowerOps       = 0U;
    uint32_t hubResetOps       = 0U;
    bool     hubSlotConfigured = false;
    uint8_t  hubSlotNumPorts   = 0U;

    // Per-slot topology & EP state (1-based slotId)
    uint8_t  slotRole[9]       = {}; // 1=HUB, 2=MSC, 3=KBD, 4=MOUSE
    uint32_t slotRoute[9]      = {};
    uint32_t slotTtWord[9]     = {};
    uint32_t epEnqDeq[9][32]   = {};
    uint8_t  epCyc[9][32]      = {};

    // Backing 16-sector (8 KiB) MSC storage + BOT state
    std::vector<uint8_t> mscDisk;
    uint32_t mscBulkWriteCmds  = 0U;
    uint32_t mscSyncCmds       = 0U;
    uint32_t botPendingTag     = 0U;
    uint8_t  botPendingOp      = 0U;
    uint32_t botPendingLba     = 0U;
    uint16_t botPendingCnt     = 0U;
    uint8_t  botStage          = 0U; // 0=CBW, 1=DATA_IN, 2=DATA_OUT, 3=CSW

    // Non-blocking HID queue
    bool     hidKbdArmed       = false;
    uint64_t hidKbdBufPa       = 0ULL;
    uint32_t hidKbdLen         = 0U;
    bool     hidMouseArmed     = false;
    uint64_t hidMouseBufPa     = 0ULL;
    uint32_t hidMouseLen       = 0U;

    SimDispXhciHubHw() : mscDisk(16U * 512U, 0U) {
        for (size_t i = 0U; i < mscDisk.size(); ++i) {
            mscDisk[i] = static_cast<uint8_t>((i * 13U + 5U) & 0xffU);
        }
        for (int s = 0; s < 9; ++s) {
            for (int d = 0; d < 32; ++d) epCyc[s][d] = 1U;
        }
    }

    uint8_t *paToVa(uint64_t pa) const {
        if (pa < dmaPhys || pa >= dmaPhys + dmaSize) return nullptr;
        return dmaVirt + (pa - dmaPhys);
    }

    void postEvent(uint32_t lo, uint32_t hi, uint32_t status, uint32_t ctrlNoCycle) {
        uint8_t *erst = paToVa(erstba);
        REQUIRE(erst != nullptr);
        const uint64_t evtRingPa = static_cast<uint64_t>(rdLe32(erst + 0U)) |
                                   (static_cast<uint64_t>(rdLe32(erst + 4U)) << 32U);
        uint8_t *entry = paToVa(evtRingPa + static_cast<uint64_t>(evtEnqIdx) * 16ULL);
        REQUIRE(entry != nullptr);
        wrLe32(entry + 0U, lo);
        wrLe32(entry + 4U, hi);
        wrLe32(entry + 8U, status);
        wrLe32(entry + 12U, (ctrlNoCycle & ~1U) | (evtCycle & 1U));
        evtEnqIdx += 1U;
        if (evtEnqIdx >= TB376FC_XHCI_EVT_RING_TRBS) {
            evtEnqIdx = 0U;
            evtCycle ^= 1U;
        }
    }

    void triggerHidInput(uint8_t slotId, uint8_t dci, const uint8_t *data, uint32_t len) {
        uint64_t pa = (slotRole[slotId] == 3U) ? hidKbdBufPa : hidMouseBufPa;
        uint32_t req = (slotRole[slotId] == 3U) ? hidKbdLen : hidMouseLen;
        uint8_t *dst = paToVa(pa);
        REQUIRE(dst != nullptr && len <= req);
        std::memcpy(dst, data, len);
        if (slotRole[slotId] == 3U) hidKbdArmed = false;
        else hidMouseArmed = false;
        const uint32_t res = req - len;
        postEvent(0U, 0U, (TB376FC_XHCI_CC_SUCCESS << 24U) | res,
                  (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) |
                  (static_cast<uint32_t>(dci) << 16U) |
                  (static_cast<uint32_t>(slotId) << 24U));
    }

    void handleCmdRing() {
        const uint64_t basePa = crcr & ~UINT64_C(0x3f);
        for (;;) {
            uint8_t *trb = paToVa(basePa + static_cast<uint64_t>(cmdDeqIdx) * 16ULL);
            REQUIRE(trb != nullptr);
            const uint32_t ctrl = rdLe32(trb + 12U);
            if ((ctrl & 1U) != (cmdCycle & 1U)) break;
            const uint32_t type = (ctrl >> 10U) & 0x3fU;
            if (type == TB376FC_XHCI_TRB_LINK) {
                cmdDeqIdx = 0U;
                if (ctrl & 2U) cmdCycle ^= 1U;
                continue;
            }
            const uint64_t param = static_cast<uint64_t>(rdLe32(trb + 0U)) |
                                   (static_cast<uint64_t>(rdLe32(trb + 4U)) << 32U);
            uint8_t slotId = static_cast<uint8_t>((ctrl >> 24U) & 0xffU);
            cmdDeqIdx += 1U;

            if (type == TB376FC_XHCI_TRB_ENABLE_SLOT) {
                slotId = nextSlotId++;
            } else if (type == TB376FC_XHCI_TRB_ADDRESS_DEVICE) {
                uint8_t *inCtx = paToVa(param);
                REQUIRE(inCtx != nullptr);
                uint8_t *slotCtx = inCtx + 32U;
                const uint32_t dw0 = rdLe32(slotCtx + 0U);
                const uint32_t dw1 = rdLe32(slotCtx + 4U);
                const uint32_t dw2 = rdLe32(slotCtx + 8U);
                const uint32_t route = dw0 & 0x000fffffU;
                const uint32_t rootPort = (dw1 >> 16U) & 0xffU;
                slotRoute[slotId]  = route;
                slotTtWord[slotId] = dw2;
                if (route == 0U && rootPort == 2U) slotRole[slotId] = 2U; // Root port 2 -> standalone MSC BOT
                else if (route == 0U) slotRole[slotId] = 1U;              // Root port 1 -> USB2 Hub
                else if (route == 1U) slotRole[slotId] = 2U;              // Hub port 1 -> MSC BOT
                else if (route == 2U) slotRole[slotId] = 3U; // Hub port 2 -> Boot KBD
                else if (route == 3U) slotRole[slotId] = 4U; // Hub port 3 -> Boot Mouse
                uint8_t *dcbaa = paToVa(dcbaap);
                const uint64_t devCtxPa = static_cast<uint64_t>(rdLe32(dcbaa + slotId * 8U)) |
                                          (static_cast<uint64_t>(rdLe32(dcbaa + slotId * 8U + 4U)) << 32U);
                uint8_t *devCtx = paToVa(devCtxPa);
                std::memcpy(devCtx, slotCtx, 32U);
                std::memcpy(devCtx + 32U, inCtx + 64U, 32U);
                epEnqDeq[slotId][1] = 0U;
                epCyc[slotId][1]    = 1U;
            } else if (type == TB376FC_XHCI_TRB_CONFIG_EP) {
                uint8_t *inCtx = paToVa(param);
                REQUIRE(inCtx != nullptr);
                const uint32_t addFlags = rdLe32(inCtx + 4U);
                uint8_t *slotCtx = inCtx + 32U;
                if (slotRole[slotId] == 1U && (rdLe32(slotCtx + 0U) & (1U << 26U)) != 0U) {
                    hubSlotConfigured = true;
                    hubSlotNumPorts   = static_cast<uint8_t>((rdLe32(slotCtx + 4U) >> 24U) & 0xffU);
                }
                uint8_t *dcbaa = paToVa(dcbaap);
                const uint64_t devCtxPa = static_cast<uint64_t>(rdLe32(dcbaa + slotId * 8U)) |
                                          (static_cast<uint64_t>(rdLe32(dcbaa + slotId * 8U + 4U)) << 32U);
                uint8_t *devCtx = paToVa(devCtxPa);
                std::memcpy(devCtx, slotCtx, 32U);
                for (uint32_t dci = 2U; dci < 32U; ++dci) {
                    if (addFlags & (1U << dci)) {
                        std::memcpy(devCtx + dci * 32U, inCtx + (dci + 1U) * 32U, 32U);
                        epEnqDeq[slotId][dci] = 0U;
                        epCyc[slotId][dci]    = 1U;
                    }
                }
            }
            postEvent(0U, 0U, (TB376FC_XHCI_CC_SUCCESS << 24U),
                      (TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U) | (static_cast<uint32_t>(slotId) << 24U));
        }
    }

    uint64_t epRingBase(uint8_t slotId, uint8_t dci) const {
        uint8_t *dcbaa = paToVa(dcbaap);
        const uint64_t devCtxPa = static_cast<uint64_t>(rdLe32(dcbaa + slotId * 8U)) |
                                  (static_cast<uint64_t>(rdLe32(dcbaa + slotId * 8U + 4U)) << 32U);
        uint8_t *epCtx = paToVa(devCtxPa + static_cast<uint64_t>(dci) * 32ULL);
        return (static_cast<uint64_t>(rdLe32(epCtx + 8U)) |
                (static_cast<uint64_t>(rdLe32(epCtx + 12U)) << 32U)) & ~UINT64_C(0xf);
    }

    void handleEpDoorbell(uint8_t slotId, uint8_t dci) {
        const uint64_t ringBase = epRingBase(slotId, dci);
        uint8_t setup[8] = {};
        uint64_t dataPa = 0ULL;
        uint32_t dataLen = 0U;

        for (;;) {
            uint8_t *trb = paToVa(ringBase + static_cast<uint64_t>(epEnqDeq[slotId][dci]) * 16ULL);
            REQUIRE(trb != nullptr);
            const uint32_t ctrl = rdLe32(trb + 12U);
            if ((ctrl & 1U) != (epCyc[slotId][dci] & 1U)) break;
            const uint32_t type = (ctrl >> 10U) & 0x3fU;
            if (type == TB376FC_XHCI_TRB_LINK) {
                epEnqDeq[slotId][dci] = 0U;
                if (ctrl & 2U) epCyc[slotId][dci] ^= 1U;
                continue;
            }
            const uint64_t param = static_cast<uint64_t>(rdLe32(trb + 0U)) |
                                   (static_cast<uint64_t>(rdLe32(trb + 4U)) << 32U);
            const uint32_t status = rdLe32(trb + 8U);
            epEnqDeq[slotId][dci] += 1U;

            if (dci == 1U) {
                if (type == TB376FC_XHCI_TRB_SETUP_STAGE) {
                    std::memcpy(setup, trb, 8U);
                    dataPa = 0ULL; dataLen = 0U;
                } else if (type == TB376FC_XHCI_TRB_DATA_STAGE) {
                    dataPa = param;
                    dataLen = status & 0x1ffffU;
                } else if (type == TB376FC_XHCI_TRB_STATUS_STAGE) {
                    uint32_t actual = 0U;
                    const uint8_t reqType = setup[0], req = setup[1];
                    const uint16_t wVal = rdLe16(setup + 2U), wIdx = rdLe16(setup + 4U);
                    uint8_t *dst = (dataLen > 0U) ? paToVa(dataPa) : nullptr;
                    const uint8_t role = slotRole[slotId];

                    if (reqType == 0x80U && req == 0x06U && (wVal >> 8U) == TB376FC_USB_DESC_DEVICE && dst) {
                        const uint8_t devHub[18]   = {18,1,0x00,0x02,0x09,0x00,0x01,64,0xE3,0x05,0x08,0x06,0x00,0x01,0,0,0,1};
                        const uint8_t devMsc[18]   = {18,1,0x00,0x02,0x00,0x00,0x00,64,0x81,0x07,0x83,0x55,0x00,0x01,0,0,0,1};
                        const uint8_t devKbd[18]   = {18,1,0x10,0x01,0x00,0x00,0x00,8,0x6D,0x04,0x16,0xC3,0x00,0x01,0,0,0,1};
                        const uint8_t devMouse[18] = {18,1,0x10,0x01,0x00,0x00,0x00,8,0x6D,0x04,0x77,0xC0,0x00,0x01,0,0,0,1};
                        const uint8_t *src = (role == 1U) ? devHub : (role == 2U) ? devMsc : (role == 3U) ? devKbd : devMouse;
                        actual = (dataLen < 18U) ? dataLen : 18U;
                        std::memcpy(dst, src, actual);
                    } else if (reqType == 0x80U && req == 0x06U && (wVal >> 8U) == TB376FC_USB_DESC_CONFIG && dst) {
                        const uint8_t cfgHub[25]   = {9,2,25,0,1,1,0,0xE0,50, 9,4,0,0,1,0x09,0x00,0x00,0, 7,5,0x81,0x03,1,0,12};
                        const uint8_t cfgMsc[32]   = {9,2,32,0,1,1,0,0x80,100, 9,4,0,0,2,0x08,0x06,0x50,0, 7,5,0x81,0x02,0x00,0x02,0, 7,5,0x02,0x02,0x00,0x02,0};
                        const uint8_t cfgKbd[34]   = {9,2,34,0,1,1,0,0xA0,50, 9,4,0,0,1,0x03,0x01,0x01,0, 9,0x21,0x11,0x01,0,1,0x22,63,0, 7,5,0x81,0x03,8,0,10};
                        const uint8_t cfgMouse[34] = {9,2,34,0,1,1,0,0xA0,50, 9,4,0,0,1,0x03,0x01,0x02,0, 9,0x21,0x11,0x01,0,1,0x22,52,0, 7,5,0x82,0x03,4,0,10};
                        const uint8_t *src = (role == 1U) ? cfgHub : (role == 2U) ? cfgMsc : (role == 3U) ? cfgKbd : cfgMouse;
                        const uint32_t sz  = (role == 1U) ? 25U : (role == 2U) ? 32U : 34U;
                        actual = (dataLen < sz) ? dataLen : sz;
                        std::memcpy(dst, src, actual);
                    } else if (reqType == 0xA0U && req == 0x06U && (wVal >> 8U) == TB376FC_USB_DESC_HUB && dst) {
                        const uint8_t hubDesc[9] = {9, TB376FC_USB_DESC_HUB, 4, 0x09, 0x00, 10, 100, 0x00, 0xff};
                        actual = (dataLen < 9U) ? dataLen : 9U;
                        std::memcpy(dst, hubDesc, actual);
                    } else if (reqType == 0x23U && req == 0x03U && wIdx >= 1U && wIdx <= 4U) {
                        if (wVal == TB376FC_USB_HUB_FEAT_PORT_POWER) {
                            hubPortPowered[wIdx] = true;
                            hubPortSts[wIdx] |= TB376FC_USB_HUB_PORT_STS_POWER;
                            hubPowerOps += 1U;
                        } else if (wVal == TB376FC_USB_HUB_FEAT_PORT_RESET) {
                            hubPortSts[wIdx] |= TB376FC_USB_HUB_PORT_STS_ENABLE;
                            hubPortSts[wIdx] &= ~TB376FC_USB_HUB_PORT_STS_RESET;
                            hubPortChg[wIdx] |= 0x0010U;
                            hubResetOps += 1U;
                        }
                    } else if (reqType == 0x23U && req == 0x01U && wIdx >= 1U && wIdx <= 4U) {
                        if (wVal == TB376FC_USB_HUB_FEAT_C_PORT_CONN) hubPortChg[wIdx] &= ~0x0001U;
                        if (wVal == TB376FC_USB_HUB_FEAT_C_PORT_RESET) hubPortChg[wIdx] &= ~0x0010U;
                    } else if (reqType == 0xA3U && req == 0x00U && wIdx >= 1U && wIdx <= 4U && dst) {
                        dst[0] = static_cast<uint8_t>(hubPortSts[wIdx] & 0xffU);
                        dst[1] = static_cast<uint8_t>((hubPortSts[wIdx] >> 8U) & 0xffU);
                        dst[2] = static_cast<uint8_t>(hubPortChg[wIdx] & 0xffU);
                        dst[3] = static_cast<uint8_t>((hubPortChg[wIdx] >> 8U) & 0xffU);
                        actual = 4U;
                    } else if (reqType == 0xA1U && req == 0xFEU && dst) {
                        dst[0] = 0U;
                        actual = 1U;
                    }
                    const uint32_t res = (dataLen >= actual) ? (dataLen - actual) : 0U;
                    postEvent(0U, 0U, (TB376FC_XHCI_CC_SUCCESS << 24U) | res,
                              (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (1U << 16U) | (static_cast<uint32_t>(slotId) << 24U));
                }
            } else if (type == TB376FC_XHCI_TRB_NORMAL) {
                const uint32_t xlen = status & 0x1ffffU;
                uint8_t *buf = paToVa(param);
                REQUIRE(buf != nullptr);
                const uint8_t role = slotRole[slotId];

                if (role == 3U) { // Boot Keyboard Interrupt IN — hold armed until triggerHidInput!
                    hidKbdArmed = true;
                    hidKbdBufPa = param;
                    hidKbdLen   = xlen;
                } else if (role == 4U) { // Boot Mouse Interrupt IN — hold armed until triggerHidInput!
                    hidMouseArmed = true;
                    hidMouseBufPa = param;
                    hidMouseLen   = xlen;
                } else if (role == 2U) { // MSC BOT Bulk OUT (dci=4) / Bulk IN (dci=3)
                    if (dci == 4U && botStage == 0U && xlen == 31U && rdLe32(buf) == TB376FC_USB_MSC_CBW_SIG) {
                        botPendingTag = rdLe32(buf + 4U);
                        botPendingOp  = buf[15];
                        botPendingLba = rdBe32(buf + 17U);
                        botPendingCnt = rdBe16(buf + 22U);
                        if (botPendingOp == 0x12U || botPendingOp == 0x25U || botPendingOp == 0x28U || botPendingOp == 0x03U) {
                            botStage = 1U;
                        } else if (botPendingOp == 0x00U) {
                            botStage = 3U; // TEST_UNIT_READY (0-data phase)
                        } else if (botPendingOp == 0x2AU) {
                            mscBulkWriteCmds += 1U;
                            botStage = 2U;
                        } else if (botPendingOp == 0x35U) {
                            mscSyncCmds += 1U;
                            botStage = 3U;
                        }
                    } else if (dci == 4U && botStage == 2U && botPendingOp == 0x2AU) {
                        const size_t byteOff = static_cast<size_t>(botPendingLba) * 512U;
                        REQUIRE(byteOff + xlen <= mscDisk.size());
                        std::memcpy(mscDisk.data() + byteOff, buf, xlen);
                        botStage = 3U;
                    } else if (dci == 3U && botStage == 1U) {
                        if (botPendingOp == 0x12U) {
                            std::memset(buf, 0, xlen);
                            buf[0] = 0x00U; buf[1] = 0x80U;
                            std::memcpy(buf + 8U, "SanDisk ", 8U);
                            std::memcpy(buf + 16U, "Ultra USB-C OTG ", 16U);
                            std::memcpy(buf + 32U, "1.00", 4U);
                        } else if (botPendingOp == 0x25U) {
                            wrBe32(buf + 0U, static_cast<uint32_t>((mscDisk.size() / 512U) - 1U));
                            wrBe32(buf + 4U, 512U);
                        } else if (botPendingOp == 0x03U) {
                            std::memset(buf, 0, xlen);
                            if (xlen >= 13U) { buf[0] = 0x70U; buf[2] = 0x00U; }
                        } else if (botPendingOp == 0x28U) {
                            const size_t byteOff = static_cast<size_t>(botPendingLba) * 512U;
                            REQUIRE(byteOff + xlen <= mscDisk.size());
                            std::memcpy(buf, mscDisk.data() + byteOff, xlen);
                        }
                        botStage = 3U;
                    } else if (dci == 3U && botStage == 3U) {
                        std::memset(buf, 0, xlen);
                        wrLe32(buf + 0U, TB376FC_USB_MSC_CSW_SIG);
                        wrLe32(buf + 4U, botPendingTag);
                        wrLe32(buf + 8U, 0U);
                        buf[12] = 0U;
                        botStage = 0U;
                    }
                    postEvent(0U, 0U, (TB376FC_XHCI_CC_SUCCESS << 24U),
                              (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) |
                              (static_cast<uint32_t>(dci) << 16U) |
                              (static_cast<uint32_t>(slotId) << 24U));
                }
            }
        }
    }
};

int simDispOtgRead32(void *raw, uint64_t pa, uint32_t *out) {
    SimDispXhciHubHw *hw = static_cast<SimDispXhciHubHw *>(raw);
    REQUIRE(!tb376fc_usb_otg_is_forbidden_pa(pa, 4ULL));
    if (pa == TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA) { *out = hw->hsPhyCtrl; return 0; }
    if (pa == TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA) { *out = hw->ssPhyCtrl; return 0; }
    const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
    if (off == TB376FC_OTG_DWC3_GSNPSID)       { *out = hw->gsnpsid; return 0; }
    if (off == TB376FC_OTG_DWC3_GCTL)          { *out = hw->gctl; return 0; }
    if (off == TB376FC_OTG_DWC3_GSTS)          { *out = hw->gsts; return 0; }
    if (off == TB376FC_OTG_DWC3_GUCTL1)        { *out = hw->guctl1; return 0; }
    if (off == TB376FC_OTG_DWC3_GUCTL3)        { *out = hw->guctl3; return 0; }
    if (off == TB376FC_OTG_DWC3_DCTL)          { *out = hw->dctl; return 0; }
    if (off == TB376FC_OTG_DWC3_DSTS)          { *out = hw->dsts; return 0; }
    if (off == TB376FC_OTG_DWC3_DEVTEN)        { *out = hw->devten; return 0; }
    if (off == TB376FC_OTG_DWC3_GUSB2PHYCFG0)  { *out = hw->gusb2phycfg0; return 0; }
    if (off == TB376FC_OTG_DWC3_GUSB3PIPECTL0) { *out = hw->gusb3pipectl0; return 0; }
    if (off == TB376FC_XHCI_CAP_CAPLENGTH_VER) { *out = hw->capLen | (hw->hciVer << 16U); return 0; }
    if (off == TB376FC_XHCI_CAP_HCSPARAMS1)    { *out = hw->maxSlots | (3U << 8U) | (hw->maxPorts << 24U); return 0; }
    if (off == TB376FC_XHCI_CAP_HCSPARAMS2)    { *out = 0U; return 0; }
    if (off == TB376FC_XHCI_CAP_HCSPARAMS3)    { *out = 0U; return 0; }
    if (off == TB376FC_XHCI_CAP_HCCPARAMS1)    { *out = 1U; return 0; } // CSZ=32B
    if (off == TB376FC_XHCI_CAP_DBOFF)         { *out = hw->dbOff; return 0; }
    if (off == TB376FC_XHCI_CAP_RTSOFF)        { *out = hw->rtsOff; return 0; }
    const uint32_t op = hw->capLen;
    if (off == op + TB376FC_XHCI_OP_USBCMD)    { *out = hw->usbcmd; return 0; }
    if (off == op + TB376FC_XHCI_OP_USBSTS)    { *out = hw->usbsts; return 0; }
    if (off == op + TB376FC_XHCI_OP_PAGESIZE)  { *out = 1U; return 0; }
    if (off == op + TB376FC_XHCI_OP_CONFIG)    { *out = hw->configReg; return 0; }
    if (off == op + TB376FC_XHCI_OP_PORTSC(0)) { *out = hw->portsc[0]; return 0; }
    if (off == op + TB376FC_XHCI_OP_PORTSC(1)) { *out = hw->portsc[1]; return 0; }
    *out = 0U;
    return 0;
}

int simDispOtgWrite32(void *raw, uint64_t pa, uint32_t val) {
    SimDispXhciHubHw *hw = static_cast<SimDispXhciHubHw *>(raw);
    REQUIRE(!tb376fc_usb_otg_is_forbidden_pa(pa, 4ULL));
    if (pa == TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA) {
        REQUIRE((val & TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD) != 0U);
        hw->hsPhyCtrl = val;
        hw->hsPhyTrace.push_back(val);
        return 0;
    }
    if (pa == TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA) { hw->ssPhyCtrl = val; return 0; }
    const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
    if (off == TB376FC_OTG_DWC3_DCTL) {
        hw->dctl = val;
        if ((val & TB376FC_OTG_DWC3_DCTL_RUN_STOP) == 0U) hw->dsts |= TB376FC_OTG_DWC3_DSTS_DEVCTRLHLT;
        return 0;
    }
    if (off == TB376FC_OTG_DWC3_DEVTEN)        { hw->devten = val; return 0; }
    if (off == TB376FC_OTG_DWC3_GUCTL1)        { hw->guctl1 = val; return 0; }
    if (off == TB376FC_OTG_DWC3_GUCTL3)        { hw->guctl3 = val; return 0; }
    if (off == TB376FC_OTG_DWC3_GUSB2PHYCFG0)  { REQUIRE((val & TB376FC_OTG_DWC3_GUSB2PHY_PHYSOFTRST) == 0U); hw->gusb2phycfg0 = val; return 0; }
    if (off == TB376FC_OTG_DWC3_GUSB3PIPECTL0) { REQUIRE((val & TB376FC_OTG_DWC3_GUSB3PIPE_PHYSOFTRST) == 0U); hw->gusb3pipectl0 = val; return 0; }
    if (off == TB376FC_OTG_DWC3_GCTL) {
        REQUIRE((val & TB376FC_OTG_DWC3_GCTL_CORESOFTRST) == 0U);
        hw->gctl = val;
        const uint32_t dir = (val & TB376FC_OTG_DWC3_GCTL_PRTCAP_MASK) >> TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT;
        hw->gsts = (dir == TB376FC_OTG_DWC3_PRTCAP_HOST) ? TB376FC_OTG_DWC3_CURMOD_HOST : TB376FC_OTG_DWC3_CURMOD_DEVICE;
        return 0;
    }
    const uint32_t op = hw->capLen;
    if (off == op + TB376FC_XHCI_OP_USBCMD) {
        if (val & TB376FC_XHCI_CMD_HCRST) {
            hw->usbcmd = 0U; hw->usbsts = TB376FC_XHCI_STS_HCH;
            hw->cmdDeqIdx = 0U; hw->cmdCycle = 1U; hw->evtEnqIdx = 0U; hw->evtCycle = 1U;
        } else {
            hw->usbcmd = val;
            if (val & TB376FC_XHCI_CMD_RS) hw->usbsts &= ~TB376FC_XHCI_STS_HCH;
            else hw->usbsts |= TB376FC_XHCI_STS_HCH;
        }
        return 0;
    }
    if (off == op + TB376FC_XHCI_OP_CONFIG)    { hw->configReg = val; return 0; }
    if (off == op + TB376FC_XHCI_OP_CRCR_LO)   { hw->crcr = (hw->crcr & UINT64_C(0xffffffff00000000)) | val; return 0; }
    if (off == op + TB376FC_XHCI_OP_CRCR_HI)   { hw->crcr = (hw->crcr & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
    if (off == op + TB376FC_XHCI_OP_DCBAAP_LO) { hw->dcbaap = (hw->dcbaap & UINT64_C(0xffffffff00000000)) | val; return 0; }
    if (off == op + TB376FC_XHCI_OP_DCBAAP_HI) { hw->dcbaap = (hw->dcbaap & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
    if (off == op + TB376FC_XHCI_OP_PORTSC(0)) {
        if (val & TB376FC_XHCI_PORTSC_PR) {
            hw->portsc[0] &= ~TB376FC_XHCI_PORTSC_PR;
            hw->portsc[0] |= TB376FC_XHCI_PORTSC_PED | TB376FC_XHCI_PORTSC_PRC;
        } else {
            hw->portsc[0] &= ~(val & TB376FC_XHCI_PORTSC_W1C_MASK);
        }
        return 0;
    }
    if (off == hw->rtsOff + TB376FC_XHCI_RT_ERSTBA_LO(0)) { hw->erstba = (hw->erstba & UINT64_C(0xffffffff00000000)) | val; return 0; }
    if (off == hw->rtsOff + TB376FC_XHCI_RT_ERSTBA_HI(0)) { hw->erstba = (hw->erstba & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
    if (off == hw->rtsOff + TB376FC_XHCI_RT_ERDP_LO(0))   { hw->erdp = (hw->erdp & UINT64_C(0xffffffff00000000)) | val; return 0; }
    if (off == hw->rtsOff + TB376FC_XHCI_RT_ERDP_HI(0))   { hw->erdp = (hw->erdp & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
    if (off == hw->rtsOff + TB376FC_XHCI_RT_IMAN(0))      { hw->iman = val; return 0; }
    if (off == hw->dbOff) { hw->handleCmdRing(); return 0; }
    if (off > hw->dbOff && off <= hw->dbOff + 32U) {
        const uint8_t slotId = static_cast<uint8_t>((off - hw->dbOff) / 4U);
        hw->handleEpDoorbell(slotId, static_cast<uint8_t>(val & 0xffU));
        return 0;
    }
    return 0;
}

void simDispOtgUdelay(void *raw, uint32_t us) {
    static_cast<SimDispXhciHubHw *>(raw)->totalDelayUs += us;
}

void testSuite6OtgRingHubMscHidAndSwitch() {
    // 6A. OTGR Unified Persistent Ring Log (wrap > 256, mixed OTG+DP, chronological CRC-32, small cap)
    tb376fc_otg_ring_reset();
    std::vector<uint8_t> ringBuf(TB376FC_OTGR_MAX_SERIAL_BYTES, 0U);
    REQUIRE(tb376fc_otg_ring_pull(ringBuf.data(), static_cast<uint32_t>(ringBuf.size())) == 0U);

    for (uint32_t i = 0U; i < 300U; ++i) {
        const uint8_t src = (i & 1U) ? static_cast<uint8_t>(TB376FC_OTGR_SRC_DP)
                                     : static_cast<uint8_t>(TB376FC_OTGR_SRC_OTG);
        const uint8_t evt = (i & 1U) ? TB376FC_OTGR_EVT_DP_LINK_TRAIN : TB376FC_OTGR_EVT_OTG_CC_ROLE;
        tb376fc_otg_ring_log(src, evt, i, i * 2U, i * 3U, i * 4U);
    }
    const uint32_t gotBytes = tb376fc_otg_ring_pull(ringBuf.data(), static_cast<uint32_t>(ringBuf.size()));
    REQUIRE(gotBytes == TB376FC_OTGR_MAX_SERIAL_BYTES);
    REQUIRE(rdLe32(ringBuf.data() + 0U) == TB376FC_OTGR_MAGIC);
    REQUIRE(rdLe16(ringBuf.data() + 4U) == TB376FC_OTGR_VERSION);
    REQUIRE(rdLe16(ringBuf.data() + 6U) == TB376FC_OTGR_REC_BYTES);
    REQUIRE(rdLe32(ringBuf.data() + 8U) == 300U);
    REQUIRE(rdLe32(ringBuf.data() + 12U) == TB376FC_OTGR_CAPACITY);
    const uint32_t wireCrc = rdLe32(ringBuf.data() + 16U);
    uint32_t calcCrc = hostTestCrc32Update(0xFFFFFFFFU, ringBuf.data(), 16U);
    calcCrc = hostTestCrc32Update(calcCrc, ringBuf.data() + 20U, TB376FC_OTGR_CAPACITY * 24U);
    REQUIRE(~calcCrc == wireCrc);
    // Oldest retained record must be seq=44, newest must be seq=299!
    REQUIRE(rdLe16(ringBuf.data() + 20U + 6U) == 44U);
    REQUIRE(rdLe32(ringBuf.data() + 20U + 8U) == 44U);
    REQUIRE(rdLe16(ringBuf.data() + 20U + (255U * 24U) + 6U) == 299U);
    REQUIRE(rdLe32(ringBuf.data() + 20U + (255U * 24U) + 8U) == 299U);

    // Small capacity buffer returns newest 5 records (295..299) chronologically with valid CRC!
    uint8_t smallBuf[20U + 5U * 24U];
    const uint32_t smallBytes = tb376fc_otg_ring_pull(smallBuf, sizeof(smallBuf));
    REQUIRE(smallBytes == sizeof(smallBuf));
    REQUIRE(rdLe32(smallBuf + 12U) == 5U);
    REQUIRE(rdLe16(smallBuf + 20U + 6U) == 295U);
    REQUIRE(rdLe16(smallBuf + 20U + 4U * 24U + 6U) == 299U);
    uint32_t sCrc = hostTestCrc32Update(0xFFFFFFFFU, smallBuf, 16U);
    sCrc = hostTestCrc32Update(sCrc, smallBuf + 20U, 5U * 24U);
    REQUIRE(~sCrc == rdLe32(smallBuf + 16U));

    // 6B. tb376fc-otg-ro / tb376fc-otg-rw safety override truth table
    REQUIRE(tb376fc_usb_otg_resolve_msc_readonly(false, 0U, false, 0U) == true);  // safe RO default
    REQUIRE(tb376fc_usb_otg_resolve_msc_readonly(true,  1U, true,  1U) == true);  // ro=1 overrides rw=1!
    REQUIRE(tb376fc_usb_otg_resolve_msc_readonly(true,  0U, false, 0U) == false); // ro=0 opts into RW
    REQUIRE(tb376fc_usb_otg_resolve_msc_readonly(false, 0U, true,  1U) == false); // rw=1 opts into RW

    // 6C. Silicon Host<->Device switch + USB Hub (0x09) + Downstream MSC + Boot HID KBD & Mouse
    tb376fc_otg_ring_reset();
    SimDispXhciHubHw hw;
    std::vector<uint8_t> dmaArena(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
    hw.dmaVirt = dmaArena.data();
    hw.dmaPhys = 0x80000000ULL;
    hw.dmaSize = TB376FC_XHCI_DMA_ARENA_BYTES;

    Tb376fcOtgBootConfig bcfg = { false, false, true, true, 1000U };
    Tb376fcOtgController ctrl;
    tb376fc_usb_otg_controller_init(&ctrl, &bcfg);
    tb376fc_usb_otg_set_qscratch_enabled(&ctrl, true);
    REQUIRE(ctrl.readOnlyMsc == true);

    Tb376fcOtgSpmiSnapshot rdSnap;
    std::memset(&rdSnap, 0, sizeof(rdSnap));
    rdSnap.valid = true; rdSnap.attached = true; rdSnap.role = TB376FC_OTG_ROLE_SOURCE_DFP;
    rdSnap.polarity = TB376FC_OTG_CC_CC1;
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &rdSnap, nullptr, nullptr);
    REQUIRE(!ctrl.deviceModeLocked && ctrl.hostSwapAuthorized);

    Tb376fcOtgMmioOps ops = { &hw, simDispOtgRead32, simDispOtgWrite32, nullptr, simDispOtgUdelay, nullptr };
    Tb376fcOtgDmaArena arena = { dmaArena.data(), 0x80000000ULL, TB376FC_XHCI_DMA_ARENA_BYTES };
    REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &ops, &arena) == TB376FC_OTG_OK);
    REQUIRE(ctrl.hostActive);
    REQUIRE(hw.devten == 0U);
    REQUIRE((hw.hsPhyCtrl & TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD) != 0U);
    REQUIRE((hw.hsPhyCtrl & TB376FC_OTG_QSCRATCH_HS_VBUS_VALID) == 0U);
    REQUIRE((hw.ssPhyCtrl & TB376FC_OTG_QSCRATCH_SS_LANE0_PWR) == 0U);
    REQUIRE((hw.gusb2phycfg0 & (TB376FC_OTG_DWC3_GUSB2PHY_ENBLSLPM | TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY)) ==
            (TB376FC_OTG_DWC3_GUSB2PHY_ENBLSLPM | TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY));
    REQUIRE((hw.gusb3pipectl0 & TB376FC_OTG_DWC3_GUSB3PIPE_SUSPHY) != 0U);
    REQUIRE((hw.guctl1 & TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B8) != 0U);
    REQUIRE((hw.guctl1 & TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B10) == 0U); // M31-only bit MUST be 0 on SM8735P!
    REQUIRE((hw.guctl1 & TB376FC_OTG_DWC3_GUCTL1_IP_GAP_MASK) == TB376FC_OTG_DWC3_GUCTL1_IP_GAP_1);
    REQUIRE((hw.guctl3 & TB376FC_OTG_DWC3_GUCTL3_HOST_B16) != 0U);
    REQUIRE(ctrl.h1HostRegsApplied);

    // Enumerate Root Hub + Tier-1 USB 2.0 Hub + 3 downstream peripherals!
    REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_OK);
    REQUIRE(ctrl.enumDeviceCount == 4U);
    REQUIRE(hw.hubSlotConfigured && hw.hubSlotNumPorts == 4U);
    REQUIRE(hw.hubPowerOps == 4U && hw.hubResetOps == 3U);
    REQUIRE(ctrl.devices[0].isHub && ctrl.devices[0].kind == TB376FC_OTG_DEV_KIND_HUB && ctrl.devices[0].hubNumPorts == 4U);
    REQUIRE(ctrl.devices[1].kind == TB376FC_OTG_DEV_KIND_MSC_BOT && ctrl.devices[1].parentSlotId == ctrl.devices[0].slotId && ctrl.devices[1].parentPortNum == 1U);
    REQUIRE(ctrl.devices[2].kind == TB376FC_OTG_DEV_KIND_HID_KBD && ctrl.devices[2].parentPortNum == 2U && ctrl.devices[2].speed == TB376FC_XHCI_SPEED_LS);
    REQUIRE(ctrl.devices[3].kind == TB376FC_OTG_DEV_KIND_HID_MOUSE && ctrl.devices[3].parentPortNum == 3U && ctrl.devices[3].speed == TB376FC_XHCI_SPEED_FS);
    // Verify xHCI TT Hub Slot + Port populated in Slot Context DW2 for LS/FS behind HS Hub!
    REQUIRE(hw.slotTtWord[ctrl.devices[2].slotId] == (static_cast<uint32_t>(ctrl.devices[0].slotId) | (2U << 8U)));
    REQUIRE(hw.slotTtWord[ctrl.devices[3].slotId] == (static_cast<uint32_t>(ctrl.devices[0].slotId) | (3U << 8U)));

    // 6D. MSC BOT Probe + Multi-chunk READ(10) + RO Write Block + RW WRITE(10)/SYNC(10) Roundtrip
    Tb376fcOtgMscInfo mscInfo;
    REQUIRE(tb376fc_usb_otg_xhci_msc_probe_bot(&ctrl, &ops, 1U, &mscInfo) == TB376FC_OTG_OK);
    REQUIRE(mscInfo.blockSize == 512U && mscInfo.lastLba == 15U);

    std::vector<uint8_t> rdBuf(10U * 512U, 0U);
    REQUIRE(tb376fc_usb_otg_xhci_msc_read10(&ctrl, &ops, 1U, 2U, 10U, 512U, rdBuf.data(), rdBuf.size()) == TB376FC_OTG_OK);
    REQUIRE(std::memcmp(rdBuf.data(), hw.mscDisk.data() + 2U * 512U, rdBuf.size()) == 0);

    // RO guard MUST block WRITE(10) with ZERO bulk writes!
    std::vector<uint8_t> wrBuf(10U * 512U, 0xA5U);
    for (size_t i = 0U; i < wrBuf.size(); ++i) wrBuf[i] = static_cast<uint8_t>((i ^ 0x5AU) & 0xffU);
    REQUIRE(tb376fc_usb_otg_xhci_msc_write10(&ctrl, &ops, 1U, 2U, 10U, 512U, wrBuf.data(), wrBuf.size()) == TB376FC_OTG_ERR_READONLY);
    REQUIRE(hw.mscBulkWriteCmds == 0U);

    // Unlock RW -> WRITE(10) across 2 x 4KiB chunks + SYNC(10) -> READ(10) matches bit-for-bit!
    tb376fc_usb_otg_set_msc_readonly(&ctrl, false);
    REQUIRE(tb376fc_usb_otg_xhci_msc_write10(&ctrl, &ops, 1U, 2U, 10U, 512U, wrBuf.data(), wrBuf.size()) == TB376FC_OTG_OK);
    REQUIRE(hw.mscBulkWriteCmds == 2U); // 8 sectors (4096B) + 2 sectors (1024B)
    REQUIRE(tb376fc_usb_otg_xhci_msc_sync10(&ctrl, &ops, 1U) == TB376FC_OTG_OK);
    REQUIRE(hw.mscSyncCmds == 1U);
    std::fill(rdBuf.begin(), rdBuf.end(), 0U);
    REQUIRE(tb376fc_usb_otg_xhci_msc_read10(&ctrl, &ops, 1U, 2U, 10U, 512U, rdBuf.data(), rdBuf.size()) == TB376FC_OTG_OK);
    REQUIRE(rdBuf == wrBuf);

    // 6E. USB Boot HID Descriptors (0 Consumer Menu 0x0C/0x40!) + Translators + Non-blocking Poll
    size_t kbdDescLen = 0U, msDescLen = 0U;
    const uint8_t *kbdDesc = tb376fc_usb_otg_hid_get_kbd_descriptor(&kbdDescLen);
    const uint8_t *msDesc  = tb376fc_usb_otg_hid_get_mouse_descriptor(&msDescLen);
    REQUIRE(kbdDesc != nullptr && kbdDescLen == 47U);
    REQUIRE(msDesc != nullptr && msDescLen == 66U);
    for (size_t i = 0U; i + 1U < kbdDescLen; ++i) REQUIRE(!(kbdDesc[i] == 0x09U && kbdDesc[i + 1U] == 0x40U));
    for (size_t i = 0U; i + 1U < msDescLen; ++i) REQUIRE(!(msDesc[i] == 0x09U && msDesc[i + 1U] == 0x40U));

    uint8_t rawHid[16] = {};
    uint32_t rawHidLen = 0U;
    // First non-blocking poll arms TRB and returns NOT_READY when idle (no stall!)
    REQUIRE(tb376fc_usb_otg_xhci_poll_hid_nonblocking(&ctrl, &ops, 2U, rawHid, sizeof(rawHid), &rawHidLen) == TB376FC_OTG_ERR_NOT_READY);
    REQUIRE(hw.hidKbdArmed);
    const uint8_t kbdBootIn[8] = { 0x02U, 0x00U, 0x04U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U }; // Shift+A
    hw.triggerHidInput(ctrl.devices[2].slotId, epAddrToDciHost(ctrl.devices[2].hidIntInEp), kbdBootIn, 8U);
    REQUIRE(tb376fc_usb_otg_xhci_poll_hid_nonblocking(&ctrl, &ops, 2U, rawHid, sizeof(rawHid), &rawHidLen) == TB376FC_OTG_OK);
    REQUIRE(rawHidLen == 8U);
    uint8_t kbdOut[TB376FC_OTG_HID_KBD_REPORT_BYTES] = {};
    REQUIRE(tb376fc_usb_otg_hid_translate_boot_kbd(rawHid, rawHidLen, kbdOut) == TB376FC_OTG_OK);
    REQUIRE(kbdOut[0] == TB376FC_OTG_HID_KBD_REPORT_ID && kbdOut[1] == 0x02U && kbdOut[3] == 0x04U);

    // Boot Mouse: 3-byte (no wheel) and 4-byte (with wheel) translation + non-blocking poll
    REQUIRE(tb376fc_usb_otg_xhci_poll_hid_nonblocking(&ctrl, &ops, 3U, rawHid, sizeof(rawHid), &rawHidLen) == TB376FC_OTG_ERR_NOT_READY);
    REQUIRE(hw.hidMouseArmed);
    const uint8_t msBootIn[4] = { 0x01U, 0x0AU, 0xFCU, 0x01U }; // Left btn, dx=+10, dy=-4, wheel=+1
    hw.triggerHidInput(ctrl.devices[3].slotId, epAddrToDciHost(ctrl.devices[3].hidIntInEp), msBootIn, 4U);
    REQUIRE(tb376fc_usb_otg_xhci_poll_hid_nonblocking(&ctrl, &ops, 3U, rawHid, sizeof(rawHid), &rawHidLen) == TB376FC_OTG_OK);
    uint8_t msOut[TB376FC_OTG_HID_MOUSE_REPORT_BYTES] = {};
    REQUIRE(tb376fc_usb_otg_hid_translate_boot_mouse(rawHid, 3U, msOut) == TB376FC_OTG_OK);
    REQUIRE(msOut[0] == TB376FC_OTG_HID_MOUSE_REPORT_ID && msOut[1] == 0x01U &&
            msOut[2] == 0x0AU && msOut[3] == 0x00U &&
            msOut[4] == 0xFCU && msOut[5] == 0xFFU && msOut[6] == 0x00U);
    REQUIRE(tb376fc_usb_otg_hid_translate_boot_mouse(rawHid, 4U, msOut) == TB376FC_OTG_OK);
    REQUIRE(msOut[6] == 0x01U);

    // 6F. Clean Host Exit -> Device Mode + QSCRATCH 20ms VBUS Edge Restore + OTGR Audit!
    const size_t hsTraceBeforeExit = hw.hsPhyTrace.size();
    REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &ops) == TB376FC_OTG_OK);
    REQUIRE(!ctrl.hostActive && ctrl.deviceModeLocked && ctrl.enumDeviceCount == 0U);
    REQUIRE(((hw.gctl & TB376FC_OTG_DWC3_GCTL_PRTCAP_MASK) >> TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT) == TB376FC_OTG_DWC3_PRTCAP_DEVICE);
    REQUIRE(hw.gsts == TB376FC_OTG_DWC3_CURMOD_DEVICE);
    REQUIRE(hw.guctl1 == 0x00000020U);
    REQUIRE(hw.guctl3 == 0x00000000U);
    REQUIRE(hw.gusb2phycfg0 == TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY);
    REQUIRE(hw.gusb3pipectl0 == TB376FC_OTG_DWC3_GUSB3PIPE_SUSPHY);
    REQUIRE(hw.hsPhyTrace.size() >= hsTraceBeforeExit + 2U);
    REQUIRE((hw.hsPhyTrace[hsTraceBeforeExit] & TB376FC_OTG_QSCRATCH_HS_VBUS_VALID) == 0U);
    REQUIRE((hw.hsPhyCtrl & (TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD | TB376FC_OTG_QSCRATCH_HS_VBUS_VALID)) ==
            (TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD | TB376FC_OTG_QSCRATCH_HS_VBUS_VALID));
    REQUIRE((hw.ssPhyCtrl & TB376FC_OTG_QSCRATCH_SS_LANE0_PWR) != 0U);
    REQUIRE(hw.totalDelayUs >= 20000U);

    // Verify OTGR captured the entire Host -> Hub -> MSC -> Exit trace cleanly!
    const uint32_t traceBytes = tb376fc_otg_ring_pull(ringBuf.data(), static_cast<uint32_t>(ringBuf.size()));
    REQUIRE(traceBytes > TB376FC_OTGR_HEADER_BYTES);
    const uint32_t recCnt = rdLe32(ringBuf.data() + 12U);
    bool sawEnter = false, sawHubPort = false, sawMscAttach = false, sawMscRo = false, sawExit = false;
    for (uint32_t r = 0U; r < recCnt; ++r) {
        const uint8_t *rp = ringBuf.data() + 20U + r * 24U;
        if (rp[4] == TB376FC_OTGR_SRC_OTG) {
            if (rp[5] == TB376FC_OTGR_EVT_OTG_HOST_ENTER) sawEnter = true;
            if (rp[5] == TB376FC_OTGR_EVT_OTG_HUB_PORT) sawHubPort = true;
            if (rp[5] == TB376FC_OTGR_EVT_OTG_MSC_ATTACH) sawMscAttach = true;
            if (rp[5] == TB376FC_OTGR_EVT_OTG_MSC_IO && rdLe32(rp + 20U) == static_cast<uint32_t>(TB376FC_OTG_ERR_READONLY)) sawMscRo = true;
            if (rp[5] == TB376FC_OTGR_EVT_OTG_HOST_EXIT) sawExit = true;
        }
    }
    REQUIRE(sawEnter && sawHubPort && sawMscAttach && sawMscRo && sawExit);

    std::printf("  [PASS] Suite 6: OTGR ring + QSCRATCH/GUCTL1 switch + Hub(0x09) + MSC R/W(10)+RO + HID Boot\n");
}

// ============================================================================
// Suite 7: S2Idle Poll Backoff + Root Hub PORTSC.PP / VBUS Settle
// ============================================================================
void testSuite7SleepBackoffAndOtgSettle() {
    // 1. Adaptive OTG poll interval: tb376fc_usb_otg_compute_poll_interval_ms(basePollMs, panelPowered, hostActive, hidPollActive)
    REQUIRE(tb376fc_usb_otg_compute_poll_interval_ms(1000U, true,  true,  true)  == TB376FC_OTG_HID_AWAKE_POLL_MS);   // 4 ms (250 Hz) awake HID
    REQUIRE(tb376fc_usb_otg_compute_poll_interval_ms(1000U, false, true,  true)  == TB376FC_OTG_HID_S2IDLE_POLL_MS);  // 100 ms S2Idle HID
    REQUIRE(tb376fc_usb_otg_compute_poll_interval_ms(1000U, false, false, false) == TB376FC_OTG_SLEEP_BACKOFF_MS);    // 10000 ms S2Idle idle
    REQUIRE(tb376fc_usb_otg_compute_poll_interval_ms(1000U, false, true,  false) == TB376FC_OTG_HOST_S2IDLE_POLL_MS); // 2000 ms S2Idle host
    REQUIRE(tb376fc_usb_otg_compute_poll_interval_ms(1000U, true,  true,  false) == 1000U);                           // 1000 ms awake housekeeping while otgHidPollThread runs
    REQUIRE(tb376fc_usb_otg_compute_poll_interval_ms(1000U, true,  false, false) == 1000U);
    REQUIRE(tb376fc_usb_otg_compute_poll_interval_ms(10U,    true,  false, false) == 1000U);  // <200ms defaults to 1000ms
    REQUIRE(tb376fc_usb_otg_compute_poll_interval_ms(40000U, true,  false, false) == 30000U); // Clamped max 30000 ms

    // 2. Root hub port power: port starts PP=0, CCS=0; asserts CCS=1 ONLY AFTER PORTSC.PP is set + >=100 ms VBUS settle!
    //    Also verify incremental 2-port hotplug: attaching port 1 NEVER resets or double-enumerates active port 0!
    struct DelayedAttachHw {
        SimDispXhciHubHw base;
        bool sawPortPowerWrite = false;
        uint32_t delayAtPp = 0U;
        uint32_t port0ResetCount = 0U;
        uint32_t port1ResetCount = 0U;
    };
    DelayedAttachHw dhw;
    std::vector<uint8_t> dmaArena(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
    dhw.base.dmaVirt = dmaArena.data();
    dhw.base.dmaPhys = 0x80000000ULL;
    dhw.base.dmaSize = TB376FC_XHCI_DMA_ARENA_BYTES;
    dhw.base.portsc[0] = 0U; // PP=0, CCS=0 initially!
    dhw.base.portsc[1] = 0U;

    auto dRd = [](void *raw, uint64_t pa, uint32_t *out) -> int {
        auto *d = static_cast<DelayedAttachHw *>(raw);
        if (d->sawPortPowerWrite && (d->base.totalDelayUs >= d->delayAtPp + 100000U)) {
            d->base.portsc[0] |= TB376FC_XHCI_PORTSC_CCS | (TB376FC_XHCI_SPEED_HS << TB376FC_XHCI_PORTSC_SPEED_SHIFT);
        }
        return simDispOtgRead32(&d->base, pa, out);
    };
    auto dWr = [](void *raw, uint64_t pa, uint32_t val) -> int {
        auto *d = static_cast<DelayedAttachHw *>(raw);
        const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
        if (off == d->base.capLen + TB376FC_XHCI_OP_PORTSC(0)) {
            if ((val & TB376FC_XHCI_PORTSC_PP) != 0U) {
                if (!d->sawPortPowerWrite) {
                    d->sawPortPowerWrite = true;
                    d->delayAtPp = d->base.totalDelayUs;
                }
                d->base.portsc[0] |= TB376FC_XHCI_PORTSC_PP;
            }
            if ((val & TB376FC_XHCI_PORTSC_PR) != 0U) {
                d->port0ResetCount += 1U;
            }
        }
        if (off == d->base.capLen + TB376FC_XHCI_OP_PORTSC(1)) {
            if ((val & TB376FC_XHCI_PORTSC_PP) != 0U) {
                d->base.portsc[1] |= TB376FC_XHCI_PORTSC_PP;
            }
            if ((val & TB376FC_XHCI_PORTSC_PR) != 0U) {
                d->port1ResetCount += 1U;
                d->base.portsc[1] &= ~TB376FC_XHCI_PORTSC_PR;
                d->base.portsc[1] |= TB376FC_XHCI_PORTSC_PED | TB376FC_XHCI_PORTSC_PRC;
                return 0;
            } else {
                d->base.portsc[1] &= ~(val & TB376FC_XHCI_PORTSC_W1C_MASK);
                return 0;
            }
        }
        return simDispOtgWrite32(&d->base, pa, val);
    };
    auto dDelay = [](void *raw, uint32_t us) {
        simDispOtgUdelay(&static_cast<DelayedAttachHw *>(raw)->base, us);
    };

    Tb376fcOtgBootConfig bcfg = { false, false, true, true, 1000U };
    Tb376fcOtgController ctrl;
    tb376fc_usb_otg_controller_init(&ctrl, &bcfg);
    tb376fc_usb_otg_set_qscratch_enabled(&ctrl, true);
    Tb376fcOtgSpmiSnapshot rdSnap;
    std::memset(&rdSnap, 0, sizeof(rdSnap));
    rdSnap.valid = true; rdSnap.attached = true; rdSnap.role = TB376FC_OTG_ROLE_SOURCE_DFP;
    rdSnap.polarity = TB376FC_OTG_CC_CC1;
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &rdSnap, nullptr, nullptr);
    REQUIRE(ctrl.hostSwapAuthorized);

    Tb376fcOtgMmioOps dops = { &dhw, dRd, dWr, nullptr, dDelay, nullptr };
    Tb376fcOtgDmaArena arena = { dmaArena.data(), 0x80000000ULL, TB376FC_XHCI_DMA_ARENA_BYTES };
    REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &dops, &arena) == TB376FC_OTG_OK);
    REQUIRE(dhw.sawPortPowerWrite);
    REQUIRE(dhw.base.totalDelayUs >= dhw.delayAtPp + 100000U);
    REQUIRE((dhw.base.portsc[0] & TB376FC_XHCI_PORTSC_CCS) != 0U);
    REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &dops) == TB376FC_OTG_OK);
    REQUIRE(ctrl.enumDeviceCount == 4U && dhw.port0ResetCount == 1U && dhw.port1ResetCount == 0U);

    // Incremental 2-port hotplug: root port 1 now attaches a standalone MSC device!
    // MUST enumerate ONLY port 1 without issuing PORTSC_PR on already-active port 0!
    dhw.base.portsc[1] |= TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_CSC |
                          (TB376FC_XHCI_SPEED_HS << TB376FC_XHCI_PORTSC_SPEED_SHIFT);
    REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &dops) == TB376FC_OTG_OK);
    REQUIRE(dhw.port0ResetCount == 1U); // Active port 0 NEVER reset!
    REQUIRE(dhw.port1ResetCount == 1U); // Newly attached port 1 reset once!
    REQUIRE(ctrl.enumDeviceCount == 5U);
    REQUIRE(ctrl.devices[4].valid && ctrl.devices[4].portNum == 2U &&
            ctrl.devices[4].parentSlotId == 0U && ctrl.devices[4].kind == TB376FC_OTG_DEV_KIND_MSC_BOT);

    // Idempotent 3rd call when both ports already active: 0 resets, 0 duplicate slots!
    REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &dops) == TB376FC_OTG_ERR_NO_DEVICE);
    REQUIRE(dhw.port0ResetCount == 1U && dhw.port1ResetCount == 1U && ctrl.enumDeviceCount == 5U);

    // 3. Persistent OTG host trace bridge is callable & safe in host test mode
    tb376fc_dp_altmode_trace_otg_host("HOST_TEST", 1U, 2U, 3U);

    // 4. UCSI conn=0 debounce: transient 1-poll ucsi_pan_ready conn=0 while DWC3 Device controller is running
    //    MUST NOT drop an active SINK_UFP session or falsely latch sawPcUnplugAfterLatch!
    {
        Tb376fcOtgBootConfig pcCfg = { true, true, true, true, 1000U };
        Tb376fcOtgController pcCtrl;
        tb376fc_usb_otg_controller_init(&pcCtrl, &pcCfg);

        Tb376fcOtgSpmiSnapshot sdamSink;
        std::memset(&sdamSink, 0, sizeof(sdamSink));
        sdamSink.valid          = true;
        sdamSink.hasSchgTypec   = false;
        sdamSink.hasSdamUsbMode = true;
        sdamSink.rawSdamUsbMode = 0x02U;
        sdamSink.attached       = true;
        sdamSink.vbusPresent    = true;
        sdamSink.role           = TB376FC_OTG_ROLE_SINK_UFP;
        sdamSink.polarity       = TB376FC_OTG_CC_CC2;

        Tb376fcOtgDwc3RoSnapshot dwcAlive;
        std::memset(&dwcAlive, 0, sizeof(dwcAlive));
        dwcAlive.valid             = true;
        dwcAlive.deviceCtrlRunning = true;

        // Pre-UCSI boot: active SINK_UFP / CC2 / vbus=1
        tb376fc_usb_otg_eval_drd_policy(&pcCtrl, &sdamSink, nullptr, &dwcAlive);
        REQUIRE(pcCtrl.resolvedAttached && pcCtrl.resolvedVbusPresent);
        REQUIRE(pcCtrl.resolvedRole == TB376FC_OTG_ROLE_SINK_UFP);
        REQUIRE(pcCtrl.resolvedPolarity == TB376FC_OTG_CC_CC2);
        REQUIRE(!pcCtrl.sawPcUnplugAfterLatch && pcCtrl.deviceModeLocked);

        // Poll 1: initial ucsi_pan_ready conn=0 while DWC3 still running -> HELD as SINK_UFP!
        Tb376fcOtgUcsiState ucsiConn0;
        std::memset(&ucsiConn0, 0, sizeof(ucsiConn0));
        ucsiConn0.hasConnectorStatus = true;
        ucsiConn0.connected          = false;
        ucsiConn0.role               = TB376FC_OTG_ROLE_NONE;
        tb376fc_usb_otg_eval_drd_policy(&pcCtrl, &sdamSink, &ucsiConn0, &dwcAlive);
        REQUIRE(pcCtrl.resolvedAttached && pcCtrl.resolvedVbusPresent);
        REQUIRE(pcCtrl.resolvedRole == TB376FC_OTG_ROLE_SINK_UFP);
        REQUIRE(pcCtrl.resolvedPolarity == TB376FC_OTG_CC_CC2);
        REQUIRE(!pcCtrl.sawPcUnplugAfterLatch && pcCtrl.ucsiDetachStreak == 1U);

        // Next poll settles to conn=1 SINK_UFP -> streak resets cleanly, zero blip!
        Tb376fcOtgUcsiState ucsiConn1 = ucsiConn0;
        ucsiConn1.connected       = true;
        ucsiConn1.role            = TB376FC_OTG_ROLE_SINK_UFP;
        ucsiConn1.powerRoleSource = false;
        tb376fc_usb_otg_eval_drd_policy(&pcCtrl, &sdamSink, &ucsiConn1, &dwcAlive);
        REQUIRE(pcCtrl.resolvedAttached && pcCtrl.resolvedRole == TB376FC_OTG_ROLE_SINK_UFP);
        REQUIRE(pcCtrl.ucsiDetachStreak == 0U && !pcCtrl.sawPcUnplugAfterLatch);

        // 2 consecutive conn=0 polls (genuine detach even while DWC3 still running) -> detaches on poll 2!
        tb376fc_usb_otg_eval_drd_policy(&pcCtrl, &sdamSink, &ucsiConn0, &dwcAlive);
        REQUIRE(pcCtrl.resolvedAttached && !pcCtrl.sawPcUnplugAfterLatch && pcCtrl.ucsiDetachStreak == 1U);
        tb376fc_usb_otg_eval_drd_policy(&pcCtrl, &sdamSink, &ucsiConn0, &dwcAlive);
        REQUIRE(!pcCtrl.resolvedAttached && !pcCtrl.resolvedVbusPresent);
        REQUIRE(pcCtrl.resolvedRole == TB376FC_OTG_ROLE_NONE && pcCtrl.resolvedPolarity == TB376FC_OTG_CC_NONE);
        REQUIRE(pcCtrl.sawPcUnplugAfterLatch);

        // Re-attach SINK_UFP, then real unplug with !deviceCtrlRunning -> immediate 1-poll detach!
        tb376fc_usb_otg_eval_drd_policy(&pcCtrl, &sdamSink, &ucsiConn1, &dwcAlive);
        REQUIRE(pcCtrl.resolvedAttached && !pcCtrl.sawPcUnplugAfterLatch && pcCtrl.ucsiDetachStreak == 0U);
        Tb376fcOtgDwc3RoSnapshot dwcHalted = dwcAlive;
        dwcHalted.deviceCtrlRunning = false;
        tb376fc_usb_otg_eval_drd_policy(&pcCtrl, &sdamSink, &ucsiConn0, &dwcHalted);
        REQUIRE(!pcCtrl.resolvedAttached && !pcCtrl.resolvedVbusPresent);
        REQUIRE(pcCtrl.resolvedRole == TB376FC_OTG_ROLE_NONE && pcCtrl.resolvedPolarity == TB376FC_OTG_CC_NONE);
        REQUIRE(pcCtrl.sawPcUnplugAfterLatch);

        // 4. Boot-arg DRD Auto-Swap (tb376fc-otg-host=2) & PD-Charging Type-C Dock Policy!
        REQUIRE(!tb376fc_usb_otg_resolve_host_opt_in(true, 0U, false, 0U));
        REQUIRE(tb376fc_usb_otg_resolve_host_opt_in(true, 1U, false, 0U));
        REQUIRE(tb376fc_usb_otg_resolve_host_opt_in(true, 2U, false, 0U));
        REQUIRE(!tb376fc_usb_otg_resolve_host_opt_in(true, 3U, false, 0U));
        REQUIRE(!tb376fc_usb_otg_resolve_allow_swap(false, 0U, true, 1U));
        REQUIRE(tb376fc_usb_otg_resolve_allow_swap(true, 1U, true, 1U));
        REQUIRE(tb376fc_usb_otg_resolve_allow_swap(false, 0U, true, 2U));
        REQUIRE(!tb376fc_usb_otg_resolve_allow_swap(true, 0U, true, 2U));

        // PD-Charging Type-C Dock (powerOpMode=3 PD, powerRoleSource=0 sink charging, role=SOURCE_DFP,
        // while spmiSdamOnly reports SINK_UFP purely from USBIN VBUS!) MUST authorize Host after PC unplug!
        Tb376fcOtgUcsiState ucsiPdDock;
        std::memset(&ucsiPdDock, 0, sizeof(ucsiPdDock));
        ucsiPdDock.hasConnectorStatus     = true;
        ucsiPdDock.connected              = true;
        ucsiPdDock.role                   = TB376FC_OTG_ROLE_SOURCE_DFP;
        ucsiPdDock.powerRoleSource        = false; // Dock is charging tablet!
        ucsiPdDock.powerOpMode            = 3U;    // USB-PD
        ucsiPdDock.partnerSupportsUsb     = true;
        ucsiPdDock.partnerSupportsAltMode = true;
        tb376fc_usb_otg_eval_drd_policy(&pcCtrl, &sdamSink, &ucsiPdDock, &dwcHalted);
        REQUIRE(pcCtrl.resolvedAttached && pcCtrl.resolvedVbusPresent);
        REQUIRE(pcCtrl.resolvedRole == TB376FC_OTG_ROLE_SOURCE_DFP);
        REQUIRE(!pcCtrl.deviceModeLocked && pcCtrl.hostSwapAuthorized);

        // Replugging PC cable immediately re-locks & clears sawPcUnplugAfterLatch;
        // fast 1-poll conn=0 -> PD Dock swap unlocks cleanly without hanging on UCSI conn=0 debounce!
        tb376fc_usb_otg_eval_drd_policy(&pcCtrl, &sdamSink, &ucsiConn1, &dwcAlive);
        REQUIRE(pcCtrl.deviceModeLocked && !pcCtrl.hostSwapAuthorized && !pcCtrl.sawPcUnplugAfterLatch);
        tb376fc_usb_otg_eval_drd_policy(&pcCtrl, &sdamSink, &ucsiConn0, &dwcAlive);
        REQUIRE(pcCtrl.ucsiDetachStreak == 1U && !pcCtrl.sawPcUnplugAfterLatch);
        tb376fc_usb_otg_eval_drd_policy(&pcCtrl, &sdamSink, &ucsiPdDock, &dwcAlive);
        REQUIRE(pcCtrl.resolvedRole == TB376FC_OTG_ROLE_SOURCE_DFP && pcCtrl.sawPcUnplugAfterLatch);
        REQUIRE(!pcCtrl.deviceModeLocked && pcCtrl.hostSwapAuthorized);

        // Genuine contradiction (UCSI claims powerRoleSource=1 non-PD while USBIN sees external VBUS) stays LOCKED!
        Tb376fcOtgUcsiState ucsiConflict;
        std::memset(&ucsiConflict, 0, sizeof(ucsiConflict));
        ucsiConflict.hasConnectorStatus = true;
        ucsiConflict.connected          = true;
        ucsiConflict.role               = TB376FC_OTG_ROLE_SOURCE_DFP;
        ucsiConflict.powerRoleSource    = true;
        ucsiConflict.powerOpMode        = 1U;
        tb376fc_usb_otg_eval_drd_policy(&pcCtrl, &sdamSink, &ucsiConflict, &dwcHalted);
        REQUIRE(pcCtrl.resolvedRole == TB376FC_OTG_ROLE_NONE && pcCtrl.deviceModeLocked && !pcCtrl.hostSwapAuthorized);

        // 4b. Coldplug Type-C Dock Unlock + PC Safety Matrix!
        //   (a) Coldplug PD-charging Dock with usb-dbg=1 + otg-host=2 (allowSwap=1):
        //       Pre-UCSI poll #1 (SDAM71=0x02, dwc3 deviceCtrlRunning=1, deviceEnumerated=0) MUST NOT set
        //       everSawSinkUfp; once ADSP UCSI confirms SOURCE_DFP -> unlocks Host WITHOUT requiring unplug!
        {
            Tb376fcOtgController dockCtrl;
            tb376fc_usb_otg_controller_init(&dockCtrl, &pcCfg);
            Tb376fcOtgDwc3RoSnapshot dwcUnenum = dwcAlive;
            dwcUnenum.deviceEnumerated = false;
            tb376fc_usb_otg_eval_drd_policy(&dockCtrl, &sdamSink, nullptr, &dwcUnenum);
            REQUIRE(dockCtrl.deviceModeLocked && !dockCtrl.hostSwapAuthorized);
            REQUIRE(!dockCtrl.everSawSinkUfp); // Pre-UCSI heuristic MUST NOT poison coldplug Dock!
            // Now UCSI ConnectorStatus arrives confirming PD-charging Dock (SOURCE_DFP) while DWC3 still running
            tb376fc_usb_otg_eval_drd_policy(&dockCtrl, &sdamSink, &ucsiPdDock, &dwcUnenum);
            REQUIRE(!dockCtrl.everSawSinkUfp);
            REQUIRE(dockCtrl.resolvedRole == TB376FC_OTG_ROLE_SOURCE_DFP);
            REQUIRE(!dockCtrl.deviceModeLocked && dockCtrl.hostSwapAuthorized);
            // If a PC cable is later plugged in (UCSI SINK_UFP), everSawSinkUfp latches & re-locks immediately!
            tb376fc_usb_otg_eval_drd_policy(&dockCtrl, &sdamSink, &ucsiConn1, &dwcUnenum);
            REQUIRE(dockCtrl.everSawSinkUfp && dockCtrl.deviceModeLocked && !dockCtrl.hostSwapAuthorized);
            // Spoofing SOURCE_DFP after PC was seen WITHOUT unplug MUST stay locked!
            tb376fc_usb_otg_eval_drd_policy(&dockCtrl, &sdamSink, &ucsiPdDock, &dwcUnenum);
            REQUIRE(dockCtrl.deviceModeLocked && !dockCtrl.hostSwapAuthorized);
        }
        //   (b) Boot with real PC cable enumerated (deviceEnumerated=true):
        //       everSawSinkUfp latches immediately on poll #1 -> spoofed UCSI SOURCE_DFP stays LOCKED!
        {
            Tb376fcOtgController enumCtrl;
            tb376fc_usb_otg_controller_init(&enumCtrl, &pcCfg);
            Tb376fcOtgDwc3RoSnapshot dwcEnum = dwcAlive;
            dwcEnum.deviceEnumerated = true;
            tb376fc_usb_otg_eval_drd_policy(&enumCtrl, &sdamSink, nullptr, &dwcEnum);
            REQUIRE(enumCtrl.everSawSinkUfp && enumCtrl.deviceModeLocked && !enumCtrl.hostSwapAuthorized);
            tb376fc_usb_otg_eval_drd_policy(&enumCtrl, &sdamSink, &ucsiPdDock, &dwcEnum);
            REQUIRE(enumCtrl.deviceModeLocked && !enumCtrl.hostSwapAuthorized);
        }
        //   (c) allowSwap=false (tb376fc-otg-host=1 + usb-dbg=1) NEVER coldplug-unlocks!
        {
            Tb376fcOtgBootConfig noSwapCfg = { true, false, true, false, 1000U };
            Tb376fcOtgController nsCtrl;
            tb376fc_usb_otg_controller_init(&nsCtrl, &noSwapCfg);
            Tb376fcOtgDwc3RoSnapshot dwcUnenum = dwcAlive;
            dwcUnenum.deviceEnumerated = false;
            tb376fc_usb_otg_eval_drd_policy(&nsCtrl, &sdamSink, &ucsiPdDock, &dwcUnenum);
            REQUIRE(nsCtrl.deviceModeLocked && !nsCtrl.hostSwapAuthorized);
        }
        //   (d) SCHG_TYPEC hardware SINK_UFP disagreement blocks coldplug Dock!
        {
            Tb376fcOtgController typecCtrl;
            tb376fc_usb_otg_controller_init(&typecCtrl, &pcCfg);
            Tb376fcOtgSpmiSnapshot typecSink = sdamSink;
            typecSink.hasSchgTypec = true;
            typecSink.role = TB376FC_OTG_ROLE_SINK_UFP;
            Tb376fcOtgDwc3RoSnapshot dwcUnenum = dwcAlive;
            dwcUnenum.deviceEnumerated = false;
            tb376fc_usb_otg_eval_drd_policy(&typecCtrl, &typecSink, &ucsiPdDock, &dwcUnenum);
            REQUIRE(typecCtrl.everSawSinkUfp && typecCtrl.deviceModeLocked && !typecCtrl.hostSwapAuthorized);
        }
    }

    // 5. Composite Multi-Interface HID (>256 B Config, Alt0 Isolation), Interval & Filter Helpers
    {
        std::vector<uint8_t> compCfg = {
            9, 2, 0, 0, 4, 1, 0, 0xA0, 50,
            // IF0 Alt0: Vendor/Media HID_OTHER (03/00/00) EP 0x81 — MUST be outranked by Boot KBD!
            9, 4, 0, 0, 1, 0x03, 0x00, 0x00, 0,
            9, 0x21, 0x11, 0x01, 0, 1, 0x22, 40, 0,
            7, 5, 0x81, 0x03, 8, 0, 10,
            // IF1 Alt0: Boot Keyboard (03/01/01) EP 0x82
            9, 4, 1, 0, 1, 0x03, 0x01, 0x01, 0,
            9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0,
            7, 5, 0x82, 0x03, 8, 0, 10,
            // IF1 Alt1: Bogus alt-setting EP 0x89 — MUST be ignored!
            9, 4, 1, 1, 1, 0x03, 0x01, 0x01, 0,
            7, 5, 0x89, 0x03, 64, 0, 1,
            // IF2 Alt0: Boot Mouse (03/01/02) EP 0x83 — MUST bind as secondary composite HID!
            9, 4, 2, 0, 1, 0x03, 0x01, 0x02, 0,
            9, 0x21, 0x11, 0x01, 0, 1, 0x22, 52, 0,
            7, 5, 0x83, 0x03, 4, 0, 1,
            // IF3 Alt0: Vendor RGB (0xFF) + padding descriptors pushing total > 300 B
            9, 4, 3, 0, 1, 0xFF, 0x00, 0x00, 0,
            7, 5, 0x84, 0x03, 64, 0, 1,
        };
        while (compCfg.size() < 312U) {
            compCfg.push_back(16U);
            compCfg.push_back(0x24U);
            for (int k = 0; k < 14; ++k) compCfg.push_back(0U);
        }
        compCfg[2] = static_cast<uint8_t>(compCfg.size() & 0xffU);
        compCfg[3] = static_cast<uint8_t>((compCfg.size() >> 8U) & 0xffU);

        Tb376fcOtgUsbDevice cdev;
        std::memset(&cdev, 0, sizeof(cdev));
        REQUIRE(tb376fc_usb_otg_parse_config_desc(compCfg.data(), compCfg.size(), &cdev) == TB376FC_OTG_OK);
        REQUIRE(cdev.kind == TB376FC_OTG_DEV_KIND_HID_KBD && cdev.ifaceNum == 1U);
        REQUIRE(cdev.hidIntInEp == 0x82U && cdev.hidIntInMps == 8U && cdev.hidIntInInterval == 10U);
        REQUIRE(cdev.hid2Kind == TB376FC_OTG_DEV_KIND_HID_MOUSE && cdev.hid2IfaceNum == 2U);
        REQUIRE(cdev.hid2IntInEp == 0x83U && cdev.hid2IntInMps == 4U && cdev.hid2IntInInterval == 1U);

        // Spec xHCI Interrupt Interval encoding (LS/FS vs HS/SS)
        REQUIRE(tb376fc_usb_otg_xhci_encode_int_interval(TB376FC_XHCI_SPEED_FS, 1U) == 3U);
        REQUIRE(tb376fc_usb_otg_xhci_encode_int_interval(TB376FC_XHCI_SPEED_FS, 8U) == 6U);
        REQUIRE(tb376fc_usb_otg_xhci_encode_int_interval(TB376FC_XHCI_SPEED_LS, 10U) == 6U);
        REQUIRE(tb376fc_usb_otg_xhci_encode_int_interval(TB376FC_XHCI_SPEED_FS, 255U) == 10U);
        REQUIRE(tb376fc_usb_otg_xhci_encode_int_interval(TB376FC_XHCI_SPEED_HS, 1U) == 0U);
        REQUIRE(tb376fc_usb_otg_xhci_encode_int_interval(TB376FC_XHCI_SPEED_HS, 4U) == 3U);
        REQUIRE(tb376fc_usb_otg_xhci_encode_int_interval(TB376FC_XHCI_SPEED_HS, 12U) == 11U);
        REQUIRE(tb376fc_usb_otg_xhci_encode_int_interval(TB376FC_XHCI_SPEED_SS, 20U) == 15U);

        // Keyboard ErrorRollOver filter + dedup, Mouse motion/idle filter, Release reports
        const uint8_t kbdA[8]    = {0x02U, 0x00U, 0x04U, 0U, 0U, 0U, 0U, 0U};
        const uint8_t kbdRoll[8] = {0x02U, 0x00U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U, 0x01U};
        const uint8_t kbdUp[8]   = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
        REQUIRE(tb376fc_usb_otg_hid_should_emit_kbd(&cdev, false, kbdA, 8U));
        REQUIRE(!tb376fc_usb_otg_hid_should_emit_kbd(&cdev, false, kbdA, 8U));     // duplicate suppressed
        REQUIRE(!tb376fc_usb_otg_hid_should_emit_kbd(&cdev, false, kbdRoll, 8U));  // ErrorRollOver dropped
        REQUIRE(tb376fc_usb_otg_hid_should_emit_kbd(&cdev, false, kbdUp, 8U));     // key-up emitted

        const uint8_t msIdle[4] = {0U, 0U, 0U, 0U};
        const uint8_t msMove[4] = {0U, 5U, 0U, 0U};
        REQUIRE(tb376fc_usb_otg_hid_should_emit_mouse(&cdev, true, msIdle, 4U));
        REQUIRE(!tb376fc_usb_otg_hid_should_emit_mouse(&cdev, true, msIdle, 4U));  // pure idle suppressed
        REQUIRE(tb376fc_usb_otg_hid_should_emit_mouse(&cdev, true, msMove, 4U));   // move #1 emitted
        REQUIRE(tb376fc_usb_otg_hid_should_emit_mouse(&cdev, true, msMove, 4U));   // move #2 emitted (relative!)

        uint8_t relBuf[16] = {};
        uint32_t relLen = 0U;
        tb376fc_usb_otg_hid_build_release_report(1U, relBuf, &relLen);
        REQUIRE(relLen == TB376FC_OTG_HID_KBD_REPORT_BYTES && relBuf[0] == TB376FC_OTG_HID_KBD_REPORT_ID && relBuf[1] == 0U && relBuf[3] == 0U);
        tb376fc_usb_otg_hid_build_release_report(2U, relBuf, &relLen);
        REQUIRE(relLen == TB376FC_OTG_HID_MOUSE_REPORT_BYTES && relBuf[0] == TB376FC_OTG_HID_MOUSE_REPORT_ID && relBuf[1] == 0U && relBuf[2] == 0U);
    }

    // 6. End-to-End Type-C Dock (Tier-1 Hub -> Billboard Skipped + Tier-2 Hub ->
    //    FS ep0Mps=8 Composite KBD+Mouse, Control Short-Packet 2-Event Drain, EP0/HID STALL Recovery,
    //    Event Ring Drain Past PSC/Sibling, Dynamic Hub Hot-Plug & Hot-Unplug, Pin D DP Coexistence!)
    {
        struct SimDpDockHw {
            uint8_t *dmaVirt = nullptr;
            uint64_t dmaPhys = 0ULL;
            uint32_t dmaSize = 0U;

            uint32_t gsnpsid       = TB376FC_OTG_DWC3_GSNPSID_3110;
            uint32_t gctl          = (TB376FC_OTG_DWC3_PRTCAP_DEVICE << TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT);
            uint32_t gsts          = TB376FC_OTG_DWC3_CURMOD_DEVICE;
            uint32_t guctl1        = 0x00000020U;
            uint32_t dctl          = TB376FC_OTG_DWC3_DCTL_RUN_STOP;
            uint32_t dsts          = 0U;
            uint32_t gusb2phycfg0  = TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY;
            uint32_t gusb3pipectl0 = TB376FC_OTG_DWC3_GUSB3PIPE_SUSPHY;
            uint32_t hsPhyCtrl     = TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD | TB376FC_OTG_QSCRATCH_HS_VBUS_VALID;
            uint32_t ssPhyCtrl     = TB376FC_OTG_QSCRATCH_SS_LANE0_PWR;

            uint32_t capLen = 0x20U, hciVer = 0x0110U, dbOff = 0x2000U, rtsOff = 0x1000U;
            uint32_t maxSlots = 8U, maxPorts = 2U;
            uint32_t hccParams1 = 1U;
            uint32_t udelayUsBeforeHostGctl = 0U;
            bool     sawHostGctlWrite = false;
            uint32_t usbcmd = 0U, usbsts = TB376FC_XHCI_STS_HCH, configReg = 0U, iman = 0U;
            uint64_t crcr = 0ULL, dcbaap = 0ULL, erstba = 0ULL, erdp = 0ULL;
            uint32_t portsc[2] = {
                TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP | (TB376FC_XHCI_SPEED_HS << TB376FC_XHCI_PORTSC_SPEED_SHIFT),
                TB376FC_XHCI_PORTSC_PP,
            };

            uint32_t cmdDeqIdx = 0U, evtEnqIdx = 0U;
            uint8_t  cmdCycle = 1U, evtCycle = 1U;
            bool     slotUsed[9] = {};
            uint8_t  slotRole[9] = {}; // 1=T1_HUB, 2=BILLBOARD, 3=T2_HUB, 4=COMP_KBD_MS, 5=HOTPLUG_MOUSE
            uint32_t slotRoute[9] = {};
            uint32_t slotTtWord[9] = {};
            uint16_t slotEp0Mps[9] = {};
            uint32_t epEnqDeq[9][32] = {};
            uint8_t  epCyc[9][32] = {};
            bool     epHalted[9][32] = {};

            // Hub 1 (Tier-1, 2 ports: 1=Billboard HS, 2=Tier-2 Hub HS)
            uint16_t hub1Sts[5] = { 0U, 0x0401U, 0x0401U, 0U, 0U };
            uint16_t hub1Chg[5] = { 0U, 0x0001U, 0x0001U, 0U, 0U };
            // Hub 2 (Tier-2, 2 ports: 1=Composite KBD+MS FS ep0Mps=8, 2=empty initially -> hot-plugged LS Mouse!)
            uint16_t hub2Sts[5] = { 0U, 0x0001U, 0x0000U, 0U, 0U };
            uint16_t hub2Chg[5] = { 0U, 0x0001U, 0x0000U, 0U, 0U };

            uint32_t evalCtxCmds = 0U;
            uint32_t resetEpCmds = 0U;
            uint32_t setTrDeqCmds = 0U;
            uint32_t disableSlotCmds = 0U;
            uint32_t clearHaltReqs = 0U;
            bool     stallCompSetIdleOnce = true;

            bool     kbdArmed = false;
            uint64_t kbdBufPa = 0ULL;
            uint32_t kbdBufLen = 0U;
            bool     ms2Armed = false;
            uint64_t ms2BufPa = 0ULL;
            uint32_t ms2BufLen = 0U;

            std::vector<uint8_t> compCfgDesc;

            SimDpDockHw() {
                for (int s = 0; s < 9; ++s) {
                    for (int d = 0; d < 32; ++d) epCyc[s][d] = 1U;
                }
                compCfgDesc = {
                    9, 2, 0, 0, 3, 1, 0, 0xA0, 50,
                    // IF0: HID_OTHER (RGB/Media)
                    9, 4, 0, 0, 1, 0x03, 0x00, 0x00, 0,
                    7, 5, 0x81, 0x03, 8, 0, 10,
                    // IF1: Boot Keyboard EP 0x82
                    9, 4, 1, 0, 1, 0x03, 0x01, 0x01, 0,
                    9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0,
                    7, 5, 0x82, 0x03, 8, 0, 10,
                    // IF2: Boot Mouse EP 0x83
                    9, 4, 2, 0, 1, 0x03, 0x01, 0x02, 0,
                    9, 0x21, 0x11, 0x01, 0, 1, 0x22, 52, 0,
                    7, 5, 0x83, 0x03, 4, 0, 1,
                };
                while (compCfgDesc.size() < 300U) {
                    compCfgDesc.push_back(12U);
                    compCfgDesc.push_back(0x24U);
                    for (int k = 0; k < 10; ++k) compCfgDesc.push_back(0U);
                }
                compCfgDesc[2] = static_cast<uint8_t>(compCfgDesc.size() & 0xffU);
                compCfgDesc[3] = static_cast<uint8_t>((compCfgDesc.size() >> 8U) & 0xffU);
            }

            uint8_t *paToVa(uint64_t pa) const {
                if (pa < dmaPhys || pa >= dmaPhys + dmaSize) return nullptr;
                return dmaVirt + (pa - dmaPhys);
            }

            void postEvent(uint64_t param, uint32_t status, uint32_t ctrlNoCycle) {
                uint8_t *erst = paToVa(erstba);
                REQUIRE(erst != nullptr);
                const uint64_t evtRingPa = static_cast<uint64_t>(rdLe32(erst + 0U)) |
                                           (static_cast<uint64_t>(rdLe32(erst + 4U)) << 32U);
                uint8_t *entry = paToVa(evtRingPa + static_cast<uint64_t>(evtEnqIdx) * 16ULL);
                REQUIRE(entry != nullptr);
                wrLe32(entry + 0U, static_cast<uint32_t>(param & UINT64_C(0xffffffff)));
                wrLe32(entry + 4U, static_cast<uint32_t>((param >> 32U) & UINT64_C(0xffffffff)));
                wrLe32(entry + 8U, status);
                wrLe32(entry + 12U, (ctrlNoCycle & ~1U) | (evtCycle & 1U));
                evtEnqIdx += 1U;
                if (evtEnqIdx >= TB376FC_XHCI_EVT_RING_TRBS) {
                    evtEnqIdx = 0U;
                    evtCycle ^= 1U;
                }
            }

            uint64_t epRingBase(uint8_t slotId, uint8_t dci) const {
                uint8_t *dcbaa = paToVa(dcbaap);
                const uint64_t devCtxPa = static_cast<uint64_t>(rdLe32(dcbaa + slotId * 8U)) |
                                          (static_cast<uint64_t>(rdLe32(dcbaa + slotId * 8U + 4U)) << 32U);
                uint8_t *epCtx = paToVa(devCtxPa + static_cast<uint64_t>(dci) * 32ULL);
                return (static_cast<uint64_t>(rdLe32(epCtx + 8U)) |
                        (static_cast<uint64_t>(rdLe32(epCtx + 12U)) << 32U)) & ~UINT64_C(0xf);
            }

            void handleCmdDoorbell() {
                const uint64_t cmdBase = crcr & ~UINT64_C(0x3f);
                for (;;) {
                    uint8_t *trb = paToVa(cmdBase + static_cast<uint64_t>(cmdDeqIdx) * 16ULL);
                    REQUIRE(trb != nullptr);
                    const uint32_t ctrl = rdLe32(trb + 12U);
                    if ((ctrl & 1U) != (cmdCycle & 1U)) break;
                    const uint32_t type = (ctrl >> 10U) & 0x3fU;
                    if (type == TB376FC_XHCI_TRB_LINK) {
                        cmdDeqIdx = 0U;
                        if (ctrl & 2U) cmdCycle ^= 1U;
                        continue;
                    }
                    const uint64_t param = static_cast<uint64_t>(rdLe32(trb + 0U)) |
                                           (static_cast<uint64_t>(rdLe32(trb + 4U)) << 32U);
                    uint8_t slotId = static_cast<uint8_t>((ctrl >> 24U) & 0xffU);
                    const uint8_t dci = static_cast<uint8_t>((ctrl >> 16U) & 0x1fU);
                    cmdDeqIdx += 1U;

                    if (type == TB376FC_XHCI_TRB_ENABLE_SLOT) {
                        slotId = 0U;
                        for (uint8_t s = 1U; s <= maxSlots; ++s) {
                            if (!slotUsed[s]) { slotUsed[s] = true; slotId = s; break; }
                        }
                        REQUIRE(slotId > 0U);
                    } else if (type == TB376FC_XHCI_TRB_DISABLE_SLOT) {
                        disableSlotCmds += 1U;
                        if (slotId >= 1U && slotId <= 8U) {
                            slotUsed[slotId] = false;
                            slotRole[slotId] = 0U;
                            slotRoute[slotId] = 0U;
                            slotTtWord[slotId] = 0U;
                            slotEp0Mps[slotId] = 0U;
                        }
                    } else if (type == TB376FC_XHCI_TRB_ADDRESS_DEVICE) {
                        uint8_t *inCtx = paToVa(param);
                        uint8_t *slotCtx = inCtx + 32U;
                        uint8_t *ep0Ctx = inCtx + 64U;
                        const uint32_t route = rdLe32(slotCtx + 0U) & 0x000fffffU;
                        slotRoute[slotId] = route;
                        slotTtWord[slotId] = rdLe32(slotCtx + 8U);
                        slotEp0Mps[slotId] = static_cast<uint16_t>((rdLe32(ep0Ctx + 4U) >> 16U) & 0xffffU);
                        if (route == 0x00U) slotRole[slotId] = 1U;      // Tier-1 Hub
                        else if (route == 0x01U) slotRole[slotId] = 2U; // Billboard (class 0x11)
                        else if (route == 0x02U) slotRole[slotId] = 3U; // Tier-2 Hub
                        else if (route == 0x12U) slotRole[slotId] = 4U; // Composite KBD+Mouse (FS ep0Mps=8)
                        else if (route == 0x22U) slotRole[slotId] = 5U; // Hot-plugged LS Mouse
                        uint8_t *dcbaa = paToVa(dcbaap);
                        const uint64_t devCtxPa = static_cast<uint64_t>(rdLe32(dcbaa + slotId * 8U)) |
                                                  (static_cast<uint64_t>(rdLe32(dcbaa + slotId * 8U + 4U)) << 32U);
                        uint8_t *devCtx = paToVa(devCtxPa);
                        std::memcpy(devCtx, slotCtx, 32U);
                        std::memcpy(devCtx + 32U, ep0Ctx, 32U);
                        epEnqDeq[slotId][1] = 0U;
                        epCyc[slotId][1]    = 1U;
                        epHalted[slotId][1] = false;
                    } else if (type == TB376FC_XHCI_TRB_EVAL_CTX) {
                        evalCtxCmds += 1U;
                        uint8_t *inCtx = paToVa(param);
                        uint8_t *ep0Ctx = inCtx + 64U;
                        slotEp0Mps[slotId] = static_cast<uint16_t>((rdLe32(ep0Ctx + 4U) >> 16U) & 0xffffU);
                    } else if (type == TB376FC_XHCI_TRB_CONFIG_EP) {
                        uint8_t *inCtx = paToVa(param);
                        const uint32_t addFlags = rdLe32(inCtx + 4U);
                        uint8_t *dcbaa = paToVa(dcbaap);
                        const uint64_t devCtxPa = static_cast<uint64_t>(rdLe32(dcbaa + slotId * 8U)) |
                                                  (static_cast<uint64_t>(rdLe32(dcbaa + slotId * 8U + 4U)) << 32U);
                        uint8_t *devCtx = paToVa(devCtxPa);
                        std::memcpy(devCtx, inCtx + 32U, 32U);
                        for (uint32_t i = 2U; i < 32U; ++i) {
                            if (addFlags & (1U << i)) {
                                std::memcpy(devCtx + i * 32U, inCtx + (i + 1U) * 32U, 32U);
                                epEnqDeq[slotId][i] = 0U;
                                epCyc[slotId][i]    = 1U;
                                epHalted[slotId][i] = false;
                            }
                        }
                    } else if (type == TB376FC_XHCI_TRB_RESET_EP) {
                        resetEpCmds += 1U;
                        if (slotId >= 1U && slotId <= 8U && dci < 32U) epHalted[slotId][dci] = false;
                    } else if (type == TB376FC_XHCI_TRB_SET_TR_DEQ) {
                        setTrDeqCmds += 1U;
                        if (slotId >= 1U && slotId <= 8U && dci < 32U) {
                            const uint64_t base = epRingBase(slotId, dci);
                            const uint64_t ptr = param & ~UINT64_C(0xf);
                            if (ptr >= base) epEnqDeq[slotId][dci] = static_cast<uint32_t>((ptr - base) / 16ULL);
                            epCyc[slotId][dci] = static_cast<uint8_t>(param & 1U);
                        }
                    }
                    postEvent(0ULL, (TB376FC_XHCI_CC_SUCCESS << 24U),
                              (TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U) | (static_cast<uint32_t>(slotId) << 24U));
                }
            }

            void handleEpDoorbell(uint8_t slotId, uint8_t dci) {
                REQUIRE(slotId >= 1U && slotId <= 8U && slotUsed[slotId] && !epHalted[slotId][dci]);
                const uint64_t ringBase = epRingBase(slotId, dci);
                uint8_t setup[8] = {};
                uint64_t dataPa = 0ULL;
                uint64_t dataTrbPa = 0ULL;
                uint32_t dataLen = 0U;

                for (;;) {
                    const uint64_t curTrbPa = ringBase + static_cast<uint64_t>(epEnqDeq[slotId][dci]) * 16ULL;
                    uint8_t *trb = paToVa(curTrbPa);
                    REQUIRE(trb != nullptr);
                    const uint32_t ctrl = rdLe32(trb + 12U);
                    if ((ctrl & 1U) != (epCyc[slotId][dci] & 1U)) break;
                    const uint32_t type = (ctrl >> 10U) & 0x3fU;
                    if (type == TB376FC_XHCI_TRB_LINK) {
                        epEnqDeq[slotId][dci] = 0U;
                        if (ctrl & 2U) epCyc[slotId][dci] ^= 1U;
                        continue;
                    }
                    const uint64_t param = static_cast<uint64_t>(rdLe32(trb + 0U)) |
                                           (static_cast<uint64_t>(rdLe32(trb + 4U)) << 32U);
                    const uint32_t status = rdLe32(trb + 8U);
                    epEnqDeq[slotId][dci] += 1U;

                    if (dci == 1U) {
                        if (type == TB376FC_XHCI_TRB_SETUP_STAGE) {
                            std::memcpy(setup, trb, 8U);
                            dataPa = 0ULL; dataTrbPa = 0ULL; dataLen = 0U;
                        } else if (type == TB376FC_XHCI_TRB_DATA_STAGE) {
                            dataPa = param;
                            dataTrbPa = curTrbPa;
                            dataLen = status & 0x1ffffU;
                        } else if (type == TB376FC_XHCI_TRB_STATUS_STAGE) {
                            const uint8_t reqType = setup[0], req = setup[1];
                            const uint16_t wVal = rdLe16(setup + 2U), wIdx = rdLe16(setup + 4U);
                            uint8_t *dst = (dataLen > 0U) ? paToVa(dataPa) : nullptr;
                            const uint8_t role = slotRole[slotId];

                            // Simulate realistic EP0 STALL on SET_IDLE for IF1 of composite device!
                            if (role == 4U && reqType == 0x21U && req == 0x0aU && wIdx == 1U && stallCompSetIdleOnce) {
                                stallCompSetIdleOnce = false;
                                epHalted[slotId][1] = true;
                                postEvent(curTrbPa, (TB376FC_XHCI_CC_STALL << 24U),
                                          (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (1U << 16U) | (static_cast<uint32_t>(slotId) << 24U));
                                break;
                            }
                            if (reqType == 0x02U && req == 0x01U && wVal == 0U) {
                                clearHaltReqs += 1U;
                            }

                            uint32_t actual = 0U;
                            bool emitTwoStageShort = false;
                            if (reqType == 0x80U && req == 0x06U && (wVal >> 8U) == TB376FC_USB_DESC_DEVICE && dst) {
                                const uint8_t dHub[18]   = {18,1,0x00,0x02,0x09,0x00,0x01,64,0xE3,0x05,0x08,0x06,0x00,0x01,0,0,0,1};
                                const uint8_t dBill[18]  = {18,1,0x01,0x02,0x11,0x00,0x00,64,0x09,0x21,0x00,0x01,0x00,0x01,0,0,0,1};
                                const uint8_t dComp[18]  = {18,1,0x00,0x02,0x00,0x00,0x00,8,0x6D,0x04,0x2B,0xC5,0x00,0x01,0,0,0,1};
                                const uint8_t dMs[18]    = {18,1,0x10,0x01,0x00,0x00,0x00,8,0x6D,0x04,0x77,0xC0,0x00,0x01,0,0,0,1};
                                const uint8_t *src = (role == 1U || role == 3U) ? dHub : (role == 2U) ? dBill : (role == 4U) ? dComp : dMs;
                                // Real xHCI silicon: FS device with bMaxPacketSize0=8 queried while EP0 MPS=64 returns
                                // an 8-byte short packet (TWO Transfer Events: Data Stage SHORT_PACKET + Status SUCCESS)!
                                if (role == 4U && slotEp0Mps[slotId] == 64U && dataLen == 18U) {
                                    actual = 8U;
                                    emitTwoStageShort = true;
                                } else {
                                    actual = (dataLen < 18U) ? dataLen : 18U;
                                }
                                std::memcpy(dst, src, actual);
                            } else if (reqType == 0x80U && req == 0x06U && (wVal >> 8U) == TB376FC_USB_DESC_CONFIG && dst) {
                                const uint8_t cHub[25]  = {9,2,25,0,1,1,0,0xE0,50, 9,4,0,0,1,0x09,0,0,0, 7,5,0x81,3,1,0,12};
                                const uint8_t cBill[18] = {9,2,18,0,1,1,0,0x80,50, 9,4,0,0,0,0x11,0,0,0};
                                const uint8_t cMs[34]   = {9,2,34,0,1,1,0,0xA0,50, 9,4,0,0,1,0x03,0x01,0x02,0, 9,0x21,0x11,1,0,1,0x22,52,0, 7,5,0x81,3,4,0,10};
                                const uint8_t *src = (role == 1U || role == 3U) ? cHub : (role == 2U) ? cBill : (role == 4U) ? compCfgDesc.data() : cMs;
                                const uint32_t slen = (role == 1U || role == 3U) ? 25U : (role == 2U) ? 18U : (role == 4U) ? static_cast<uint32_t>(compCfgDesc.size()) : 34U;
                                actual = (dataLen < slen) ? dataLen : slen;
                                std::memcpy(dst, src, actual);
                            } else if ((role == 1U || role == 3U) && reqType == 0xA0U && req == 0x06U && dst) {
                                const uint8_t hdesc[9] = {9, TB376FC_USB_DESC_HUB, 2, 0x09, 0x00, 1, 100, 0, 0xFF};
                                actual = (dataLen < 9U) ? dataLen : 9U;
                                std::memcpy(dst, hdesc, actual);
                            } else if ((role == 1U || role == 3U) && reqType == 0xA3U && req == 0x00U && dst && wIdx >= 1U && wIdx <= 2U) {
                                uint16_t *st = (role == 1U) ? hub1Sts : hub2Sts;
                                uint16_t *ch = (role == 1U) ? hub1Chg : hub2Chg;
                                dst[0] = static_cast<uint8_t>(st[wIdx] & 0xffU);
                                dst[1] = static_cast<uint8_t>((st[wIdx] >> 8U) & 0xffU);
                                dst[2] = static_cast<uint8_t>(ch[wIdx] & 0xffU);
                                dst[3] = static_cast<uint8_t>((ch[wIdx] >> 8U) & 0xffU);
                                actual = 4U;
                            } else if ((role == 1U || role == 3U) && reqType == 0x23U && req == 0x03U && wIdx >= 1U && wIdx <= 2U) {
                                uint16_t *st = (role == 1U) ? hub1Sts : hub2Sts;
                                uint16_t *ch = (role == 1U) ? hub1Chg : hub2Chg;
                                if (wVal == TB376FC_USB_HUB_FEAT_PORT_POWER) {
                                    st[wIdx] |= TB376FC_USB_HUB_PORT_STS_POWER;
                                } else if (wVal == TB376FC_USB_HUB_FEAT_PORT_RESET) {
                                    st[wIdx] |= TB376FC_USB_HUB_PORT_STS_ENABLE;
                                    st[wIdx] &= static_cast<uint16_t>(~TB376FC_USB_HUB_PORT_STS_RESET);
                                    ch[wIdx] |= TB376FC_USB_HUB_PORT_STS_RESET;
                                }
                            } else if ((role == 1U || role == 3U) && reqType == 0x23U && req == 0x01U && wIdx >= 1U && wIdx <= 2U) {
                                uint16_t *ch = (role == 1U) ? hub1Chg : hub2Chg;
                                if (wVal == TB376FC_USB_HUB_FEAT_C_PORT_CONN) ch[wIdx] &= static_cast<uint16_t>(~TB376FC_USB_HUB_PORT_STS_CONN);
                                if (wVal == TB376FC_USB_HUB_FEAT_C_PORT_RESET) ch[wIdx] &= static_cast<uint16_t>(~TB376FC_USB_HUB_PORT_STS_RESET);
                            }

                            const uint32_t res = (dataLen >= actual) ? (dataLen - actual) : 0U;
                            if (emitTwoStageShort) {
                                postEvent(dataTrbPa, (TB376FC_XHCI_CC_SHORT_PACKET << 24U) | res,
                                          (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (1U << 16U) | (static_cast<uint32_t>(slotId) << 24U));
                                postEvent(curTrbPa, (TB376FC_XHCI_CC_SUCCESS << 24U),
                                          (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (1U << 16U) | (static_cast<uint32_t>(slotId) << 24U));
                            } else {
                                postEvent(curTrbPa, (TB376FC_XHCI_CC_SUCCESS << 24U) | res,
                                          (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (1U << 16U) | (static_cast<uint32_t>(slotId) << 24U));
                            }
                        }
                    } else if (type == TB376FC_XHCI_TRB_NORMAL && slotRole[slotId] == 4U) {
                        const uint32_t xlen = status & 0x1ffffU;
                        if (dci == epAddrToDciHost(0x82U)) {
                            kbdArmed = true; kbdBufPa = param; kbdBufLen = xlen;
                        } else if (dci == epAddrToDciHost(0x83U)) {
                            ms2Armed = true; ms2BufPa = param; ms2BufLen = xlen;
                        }
                    }
                }
            }
        };

        auto dRd = [](void *raw, uint64_t pa, uint32_t *out) -> int {
            auto *hw = static_cast<SimDpDockHw *>(raw);
            REQUIRE(!tb376fc_usb_otg_is_forbidden_pa(pa, 4ULL));
            if (pa == TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA) { *out = hw->hsPhyCtrl; return 0; }
            if (pa == TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA) { *out = hw->ssPhyCtrl; return 0; }
            const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
            if (off == TB376FC_OTG_DWC3_GSNPSID)       { *out = hw->gsnpsid; return 0; }
            if (off == TB376FC_OTG_DWC3_GCTL)          { *out = hw->gctl; return 0; }
            if (off == TB376FC_OTG_DWC3_GSTS)          { *out = hw->gsts; return 0; }
            if (off == TB376FC_OTG_DWC3_GUCTL1)        { *out = hw->guctl1; return 0; }
            if (off == TB376FC_OTG_DWC3_DCTL)          { *out = hw->dctl; return 0; }
            if (off == TB376FC_OTG_DWC3_DSTS)          { *out = hw->dsts; return 0; }
            if (off == TB376FC_OTG_DWC3_GUSB2PHYCFG0)  { *out = hw->gusb2phycfg0; return 0; }
            if (off == TB376FC_OTG_DWC3_GUSB3PIPECTL0) { *out = hw->gusb3pipectl0; return 0; }
            if (off == TB376FC_XHCI_CAP_CAPLENGTH_VER) { *out = hw->capLen | (hw->hciVer << 16U); return 0; }
            if (off == TB376FC_XHCI_CAP_HCSPARAMS1)    { *out = hw->maxSlots | (3U << 8U) | (hw->maxPorts << 24U); return 0; }
            if (off == TB376FC_XHCI_CAP_HCSPARAMS2 || off == TB376FC_XHCI_CAP_HCSPARAMS3) { *out = 0U; return 0; }
            if (off == TB376FC_XHCI_CAP_HCCPARAMS1)    { *out = hw->hccParams1; return 0; }
            if (off == TB376FC_XHCI_CAP_DBOFF)         { *out = hw->dbOff; return 0; }
            if (off == TB376FC_XHCI_CAP_RTSOFF)        { *out = hw->rtsOff; return 0; }
            if (off == hw->capLen + TB376FC_XHCI_OP_USBCMD)   { *out = hw->usbcmd; return 0; }
            if (off == hw->capLen + TB376FC_XHCI_OP_USBSTS)   { *out = hw->usbsts; return 0; }
            if (off == hw->capLen + TB376FC_XHCI_OP_PAGESIZE) { *out = 1U; return 0; }
            if (off == hw->capLen + TB376FC_XHCI_OP_CONFIG)   { *out = hw->configReg; return 0; }
            for (uint32_t p = 0U; p < hw->maxPorts; ++p) {
                if (off == hw->capLen + TB376FC_XHCI_OP_PORTSC(p)) { *out = hw->portsc[p]; return 0; }
            }
            if (off == hw->rtsOff + TB376FC_XHCI_RT_IMAN(0U)) { *out = hw->iman; return 0; }
            *out = 0U;
            return 0;
        };
        auto dWr = [](void *raw, uint64_t pa, uint32_t val) -> int {
            auto *hw = static_cast<SimDpDockHw *>(raw);
            REQUIRE(!tb376fc_usb_otg_is_forbidden_pa(pa, 4ULL));
            if (pa == TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA) {
                REQUIRE((val & TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD) != 0U);
                hw->hsPhyCtrl = val;
                return 0;
            }
            if (pa == TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA) { hw->ssPhyCtrl = val; return 0; }
            const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
            if (off == TB376FC_OTG_DWC3_DCTL) {
                hw->dctl = val;
                if ((val & TB376FC_OTG_DWC3_DCTL_RUN_STOP) == 0U) hw->dsts |= TB376FC_OTG_DWC3_DSTS_DEVCTRLHLT;
                return 0;
            }
            if (off == TB376FC_OTG_DWC3_GUCTL1)        { hw->guctl1 = val; return 0; }
            if (off == TB376FC_OTG_DWC3_GUSB2PHYCFG0)  { hw->gusb2phycfg0 = val; return 0; }
            if (off == TB376FC_OTG_DWC3_GUSB3PIPECTL0) { hw->gusb3pipectl0 = val; return 0; }
            if (off == TB376FC_OTG_DWC3_GCTL) {
                REQUIRE((val & TB376FC_OTG_DWC3_GCTL_CORESOFTRST) == 0U);
                hw->gctl = val;
                const uint32_t dir = (val & TB376FC_OTG_DWC3_GCTL_PRTCAP_MASK) >> TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT;
                if (dir == TB376FC_OTG_DWC3_PRTCAP_HOST) hw->sawHostGctlWrite = true;
                hw->gsts = (dir == TB376FC_OTG_DWC3_PRTCAP_HOST) ? TB376FC_OTG_DWC3_CURMOD_HOST : TB376FC_OTG_DWC3_CURMOD_DEVICE;
                return 0;
            }
            if (off == hw->capLen + TB376FC_XHCI_OP_USBCMD) {
                if (val & TB376FC_XHCI_CMD_HCRST) {
                    hw->usbcmd = 0U; hw->usbsts = TB376FC_XHCI_STS_HCH;
                    hw->cmdDeqIdx = 0U; hw->cmdCycle = 1U; hw->evtEnqIdx = 0U; hw->evtCycle = 1U;
                } else {
                    hw->usbcmd = val;
                    if (val & TB376FC_XHCI_CMD_RS) hw->usbsts &= ~TB376FC_XHCI_STS_HCH;
                    else hw->usbsts |= TB376FC_XHCI_STS_HCH;
                }
                return 0;
            }
            if (off == hw->capLen + TB376FC_XHCI_OP_CONFIG)    { hw->configReg = val; return 0; }
            if (off == hw->capLen + TB376FC_XHCI_OP_DCBAAP_LO) { hw->dcbaap = (hw->dcbaap & UINT64_C(0xffffffff00000000)) | val; return 0; }
            if (off == hw->capLen + TB376FC_XHCI_OP_DCBAAP_HI) { hw->dcbaap = (hw->dcbaap & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
            if (off == hw->capLen + TB376FC_XHCI_OP_CRCR_LO)   { hw->crcr = (hw->crcr & UINT64_C(0xffffffff00000000)) | val; return 0; }
            if (off == hw->capLen + TB376FC_XHCI_OP_CRCR_HI)   { hw->crcr = (hw->crcr & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
            for (uint32_t p = 0U; p < hw->maxPorts; ++p) {
                if (off == hw->capLen + TB376FC_XHCI_OP_PORTSC(p)) {
                    REQUIRE((val & TB376FC_XHCI_PORTSC_PED) == 0U);
                    hw->portsc[p] &= ~(val & TB376FC_XHCI_PORTSC_W1C_MASK);
                    if (val & TB376FC_XHCI_PORTSC_PP) hw->portsc[p] |= TB376FC_XHCI_PORTSC_PP;
                    if ((val & TB376FC_XHCI_PORTSC_PR) && (hw->portsc[p] & TB376FC_XHCI_PORTSC_CCS)) {
                        hw->portsc[p] |= TB376FC_XHCI_PORTSC_PED | TB376FC_XHCI_PORTSC_PRC;
                    }
                    return 0;
                }
            }
            if (off == hw->rtsOff + TB376FC_XHCI_RT_ERSTBA_LO(0U)) { hw->erstba = (hw->erstba & UINT64_C(0xffffffff00000000)) | val; return 0; }
            if (off == hw->rtsOff + TB376FC_XHCI_RT_ERSTBA_HI(0U)) { hw->erstba = (hw->erstba & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
            if (off == hw->rtsOff + TB376FC_XHCI_RT_ERDP_LO(0U))   { hw->erdp = (hw->erdp & UINT64_C(0xffffffff00000000)) | val; return 0; }
            if (off == hw->rtsOff + TB376FC_XHCI_RT_ERDP_HI(0U))   { hw->erdp = (hw->erdp & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
            if (off == hw->rtsOff + TB376FC_XHCI_RT_IMAN(0U))      { hw->iman = val; return 0; }
            if (off == hw->dbOff && val == 0U)                     { hw->handleCmdDoorbell(); return 0; }
            if (off > hw->dbOff && off <= hw->dbOff + 32U && ((off - hw->dbOff) & 3U) == 0U) {
                hw->handleEpDoorbell(static_cast<uint8_t>((off - hw->dbOff) / 4U), static_cast<uint8_t>(val & 0xffU));
                return 0;
            }
            return 0;
        };

        std::vector<uint8_t> dockDma(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
        SimDpDockHw dock;
        dock.dmaVirt = dockDma.data();
        dock.dmaPhys = 0x82000000ULL;
        dock.dmaSize = TB376FC_XHCI_DMA_ARENA_BYTES;

        Tb376fcOtgBootConfig dockCfg = { false, false, true, true, 1000U };
        Tb376fcOtgController dctrl;
        tb376fc_usb_otg_controller_init(&dctrl, &dockCfg);
        tb376fc_usb_otg_set_qscratch_enabled(&dctrl, true);

        Tb376fcOtgSpmiSnapshot rdSnap;
        std::memset(&rdSnap, 0, sizeof(rdSnap));
        rdSnap.valid = true; rdSnap.attached = true; rdSnap.role = TB376FC_OTG_ROLE_SOURCE_DFP; rdSnap.polarity = TB376FC_OTG_CC_CC1;
        tb376fc_usb_otg_eval_drd_policy(&dctrl, &rdSnap, nullptr, nullptr);
        REQUIRE(!dctrl.deviceModeLocked && dctrl.hostSwapAuthorized);

        Tb376fcOtgMmioOps dops = { &dock, dRd, dWr, nullptr, nullptr, nullptr };
        Tb376fcOtgDmaArena darena = { dock.dmaVirt, dock.dmaPhys, dock.dmaSize };
        REQUIRE(tb376fc_usb_otg_enter_host_mode(&dctrl, &dops, &darena) == TB376FC_OTG_OK);
        REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&dctrl, &dops) == TB376FC_OTG_OK);

        // Verify Billboard skipped (1 DISABLE_SLOT reclaimed), Tier-2 Hub cascaded, Composite KBD+Mouse enumerated!
        REQUIRE(dock.disableSlotCmds == 1U);
        REQUIRE(dctrl.enumDeviceCount == 3U); // [0]=Tier-1 Hub, [1]=Tier-2 Hub, [2]=Composite KBD+Mouse
        REQUIRE(dctrl.devices[0].isHub && dctrl.devices[0].hubDepth == 0U && (dctrl.devices[0].hubIgnoredPortMask & (1U << 1U)) != 0U);
        REQUIRE(dctrl.devices[1].isHub && dctrl.devices[1].hubDepth == 1U && dctrl.devices[1].routeString == 0x02U);
        REQUIRE(dctrl.devices[2].kind == TB376FC_OTG_DEV_KIND_HID_KBD && dctrl.devices[2].hid2Kind == TB376FC_OTG_DEV_KIND_HID_MOUSE);
        REQUIRE(dctrl.devices[2].routeString == 0x12U && dctrl.devices[2].ep0Mps == 8U);
        REQUIRE(dock.slotTtWord[dctrl.devices[2].slotId] == (static_cast<uint32_t>(dctrl.devices[1].slotId) | (1U << 8U)));
        REQUIRE(dock.evalCtxCmds == 1U && dctrl.ep0EvalCount == 1U);  // FS bMaxPacketSize0=8 -> EVALUATE_CONTEXT!
        REQUIRE(dock.resetEpCmds == 1U && dock.setTrDeqCmds == 1U);   // EP0 STALL on SET_IDLE cleanly recovered!

        // Arm both primary Keyboard (0x82) and secondary Mouse (0x83) on the same composite USB device!
        uint8_t hbuf[16] = {};
        uint32_t hlen = 0U;
        REQUIRE(tb376fc_usb_otg_xhci_poll_hid_nonblocking(&dctrl, &dops, 2U, hbuf, sizeof(hbuf), &hlen) == TB376FC_OTG_ERR_NOT_READY);
        REQUIRE(tb376fc_usb_otg_xhci_poll_hid2_nonblocking(&dctrl, &dops, 2U, hbuf, sizeof(hbuf), &hlen) == TB376FC_OTG_ERR_NOT_READY);
        REQUIRE(dock.kbdArmed && dock.ms2Armed);

        // Push a PORT_STATUS_CHANGE event + Mouse event AHEAD of Keyboard event in the Event Ring!
        // Single non-blocking keyboard poll MUST drain past PSC & stash Mouse, return KBD, and IMMEDIATELY re-arm KBD!
        dock.postEvent(0ULL, (TB376FC_XHCI_CC_SUCCESS << 24U), (TB376FC_XHCI_TRB_EVT_PORT_CHANGE << 10U));
        const uint8_t ms2Data[4] = {0x01U, 0x08U, 0xF8U, 0x00U};
        std::memcpy(dock.paToVa(dock.ms2BufPa), ms2Data, 4U);
        dock.ms2Armed = false;
        dock.postEvent(0ULL, (TB376FC_XHCI_CC_SUCCESS << 24U),
                       (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) |
                       (static_cast<uint32_t>(epAddrToDciHost(0x83U)) << 16U) |
                       (static_cast<uint32_t>(dctrl.devices[2].slotId) << 24U));
        const uint8_t kbdData[8] = {0x08U, 0x00U, 0x06U, 0U, 0U, 0U, 0U, 0U}; // GUI+C
        std::memcpy(dock.paToVa(dock.kbdBufPa), kbdData, 8U);
        dock.kbdArmed = false;
        dock.postEvent(0ULL, (TB376FC_XHCI_CC_SUCCESS << 24U),
                       (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) |
                       (static_cast<uint32_t>(epAddrToDciHost(0x82U)) << 16U) |
                       (static_cast<uint32_t>(dctrl.devices[2].slotId) << 24U));

        REQUIRE(tb376fc_usb_otg_xhci_poll_hid_nonblocking(&dctrl, &dops, 2U, hbuf, sizeof(hbuf), &hlen) == TB376FC_OTG_OK);
        REQUIRE(hlen == 8U && hbuf[0] == 0x08U && hbuf[2] == 0x06U && dock.kbdArmed && dctrl.rootPortChangePending);
        REQUIRE(tb376fc_usb_otg_xhci_poll_hid2_nonblocking(&dctrl, &dops, 2U, hbuf, sizeof(hbuf), &hlen) == TB376FC_OTG_OK);
        REQUIRE(hlen == 4U && hbuf[0] == 0x01U && hbuf[1] == 0x08U && dock.ms2Armed);

        // HID Interrupt IN STALL recovery -> RESET_ENDPOINT + SET_TR_DEQUEUE + CLEAR_FEATURE(HALT) -> next key works!
        dock.epHalted[dctrl.devices[2].slotId][epAddrToDciHost(0x82U)] = true;
        dock.kbdArmed = false;
        dock.postEvent(0ULL, (TB376FC_XHCI_CC_STALL << 24U),
                       (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) |
                       (static_cast<uint32_t>(epAddrToDciHost(0x82U)) << 16U) |
                       (static_cast<uint32_t>(dctrl.devices[2].slotId) << 24U));
        REQUIRE(tb376fc_usb_otg_xhci_poll_hid_nonblocking(&dctrl, &dops, 2U, hbuf, sizeof(hbuf), &hlen) == TB376FC_OTG_ERR_NOT_READY);
        REQUIRE(dock.resetEpCmds == 2U && dock.setTrDeqCmds == 2U && dock.clearHaltReqs == 1U);
        REQUIRE(!dock.epHalted[dctrl.devices[2].slotId][epAddrToDciHost(0x82U)]);
        // Next tick re-arms cleanly and delivers new keystroke!
        REQUIRE(tb376fc_usb_otg_xhci_poll_hid_nonblocking(&dctrl, &dops, 2U, hbuf, sizeof(hbuf), &hlen) == TB376FC_OTG_ERR_NOT_READY);
        REQUIRE(dock.kbdArmed);
        const uint8_t kbdData2[8] = {0x00U, 0x00U, 0x28U, 0U, 0U, 0U, 0U, 0U}; // Enter
        std::memcpy(dock.paToVa(dock.kbdBufPa), kbdData2, 8U);
        dock.kbdArmed = false;
        dock.postEvent(0ULL, (TB376FC_XHCI_CC_SUCCESS << 24U),
                       (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) |
                       (static_cast<uint32_t>(epAddrToDciHost(0x82U)) << 16U) |
                       (static_cast<uint32_t>(dctrl.devices[2].slotId) << 24U));
        REQUIRE(tb376fc_usb_otg_xhci_poll_hid_nonblocking(&dctrl, &dops, 2U, hbuf, sizeof(hbuf), &hlen) == TB376FC_OTG_OK);
        REQUIRE(hlen == 8U && hbuf[2] == 0x28U && dctrl.devices[2].hidErrCount == 0U);

        // Dynamic Hub Hot-Plug on Tier-2 Hub Port 2 -> enumerates LS Mouse into slot 3 (route 0x22)!
        dock.hub2Sts[2] = TB376FC_USB_HUB_PORT_STS_POWER | TB376FC_USB_HUB_PORT_STS_LS | TB376FC_USB_HUB_PORT_STS_CONN;
        dock.hub2Chg[2] = TB376FC_USB_HUB_PORT_STS_CONN;
        uint32_t addedMask = 0U, removedMask = 0U;
        REQUIRE(tb376fc_usb_otg_xhci_poll_hub_changes(&dctrl, &dops, &addedMask, &removedMask) == TB376FC_OTG_OK);
        REQUIRE(addedMask == (1U << 3U) && removedMask == 0U && dctrl.enumDeviceCount == 4U);
        REQUIRE(dctrl.devices[3].valid && dctrl.devices[3].kind == TB376FC_OTG_DEV_KIND_HID_MOUSE && dctrl.devices[3].routeString == 0x22U);

        // Dynamic Hub Hot-Unplug on Tier-2 Hub Port 2 -> cleanly disables slot 3 and returns removedMask!
        dock.hub2Sts[2] = TB376FC_USB_HUB_PORT_STS_POWER;
        dock.hub2Chg[2] = TB376FC_USB_HUB_PORT_STS_CONN;
        REQUIRE(tb376fc_usb_otg_xhci_poll_hub_changes(&dctrl, &dops, &addedMask, &removedMask) == TB376FC_OTG_OK);
        REQUIRE(addedMask == 0U && removedMask == (1U << 3U) && dctrl.enumDeviceCount == 3U && !dctrl.devices[3].valid);

        // Simultaneous 2-Lane DP Pin D (multiFunc=true) Coexistence check (0 BCR / forbidden PA writes!)
        {
            SimDpHw dpHw;
            dpHw.failCrAboveRateCode = TB376FC_DP_RATE_HBR3_CODE;
            dpHw.failEqAboveRateCode = TB376FC_DP_RATE_HBR2_CODE;
            Tb376fcDpMmioOps dpMmio = { &dpHw, simDpRead32, simDpWrite32, nullptr, nullptr };
            Tb376fcDpI2cOps  dpI2c  = { &dpHw, simWcdI2cRd, simWcdI2cWr };
            Tb376fcDpRpmhOps dpRpmh = { &dpHw, simRpmhVote };
            Tb376fcDpController dpCtrl;
            tb376fc_dp_controller_init(&dpCtrl, TB376FC_DP_STAGE_EXT_DISPLAY);
            Tb376fcDpAltModeEvent pinDEvt = { 0U, TB376FC_OTG_CC_CC2, 4U, 2U, true, true, false, 1U };
            REQUIRE(tb376fc_dp_process_altmode_event(&dpCtrl, &pinDEvt, &dpMmio, &dpI2c, &dpRpmh,
                                                     TB376FC_DP_CB2_EXT_IOVA_BASE, 1920U * 4U) == TB376FC_DP_OK);
            REQUIRE(dpCtrl.active && dpCtrl.linkTrained && dpCtrl.trainRes.trainedLanes == 2U);
            REQUIRE((dpHw.wcd03 & 0x18U) == 0x18U); // USB 2.0 D+/D- strictly preserved for Dock HID!
            for (const auto &kv : dpHw.writeTrace) {
                REQUIRE(!tb376fc_dp_is_forbidden_pa(kv.first, 4ULL, true));
                REQUIRE(kv.first != TB376FC_DP_GCC_USB3_DP_BCR_PA && kv.first != TB376FC_DP_GCC_USB3_PHY_BCR_PA);
            }
        }

        // Clean Dock Unplug -> Device Mode + QSCRATCH VBUS restore (ready for Linux PC USB-DBG + NCM!)
        REQUIRE(tb376fc_usb_otg_exit_host_mode(&dctrl, &dops) == TB376FC_OTG_OK);
        REQUIRE(!dctrl.hostActive && dctrl.deviceModeLocked && dctrl.enumDeviceCount == 0U);
        REQUIRE(!dctrl.savedRegsValid && !dctrl.hasQscratchSaved);
        REQUIRE(dock.gsts == TB376FC_OTG_DWC3_CURMOD_DEVICE);
        REQUIRE((dock.hsPhyCtrl & (TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD | TB376FC_OTG_QSCRATCH_HS_VBUS_VALID)) ==
                (TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD | TB376FC_OTG_QSCRATCH_HS_VBUS_VALID));

        // 7. SM8735P 36-Bit High-RAM DMA (0x8d61f0000) + HCCPARAMS1.AC64 Gate + VBUS-Suspended PHY Wake!
        {
            // 7A. Validate 36-bit DMA bounds vs preserved 32-bit parity
            REQUIRE(tb376fc_usb_otg_validate_dma36(UINT64_C(0x8d61f0000), TB376FC_XHCI_DMA_ARENA_BYTES, 4096ULL));
            REQUIRE(tb376fc_usb_otg_validate_dma36(UINT64_C(0x20000000), TB376FC_XHCI_DMA_ARENA_BYTES, 4096ULL));
            REQUIRE(tb376fc_usb_otg_validate_dma36(UINT64_C(0x9f4100000), TB376FC_XHCI_DMA_ARENA_BYTES, 4096ULL));
            REQUIRE(!tb376fc_usb_otg_validate_dma36(UINT64_C(0x9f4110000), 4096ULL, 4096ULL));
            REQUIRE(!tb376fc_usb_otg_validate_dma36(UINT64_C(0x9f4108000), TB376FC_XHCI_DMA_ARENA_BYTES, 4096ULL));
            REQUIRE(!tb376fc_usb_otg_validate_dma36(UINT64_C(0xfc800000), TB376FC_XHCI_DMA_ARENA_BYTES, 4096ULL));
            REQUIRE(!tb376fc_usb_otg_validate_dma36(UINT64_C(0x1000000000), TB376FC_XHCI_DMA_ARENA_BYTES, 4096ULL));
            REQUIRE(!tb376fc_usb_otg_validate_dma36(UINT64_C(0x8d61f0080), TB376FC_XHCI_DMA_ARENA_BYTES, 4096ULL));
            REQUIRE(!tb376fc_usb_otg_validate_dma36(0ULL, TB376FC_XHCI_DMA_ARENA_BYTES, 4096ULL));
            // Sealed validate_dma32 stays strictly < 4 GiB
            REQUIRE(!tb376fc_usb_otg_validate_dma32(UINT64_C(0x8d61f0000), TB376FC_XHCI_DMA_ARENA_BYTES, 4096ULL));
            REQUIRE(!tb376fc_usb_otg_validate_dma32(UINT64_C(0x100000000), TB376FC_XHCI_DMA_ARENA_BYTES, 4096ULL));

            auto dUdelay = [](void *raw, uint32_t us) {
                auto *hw = static_cast<SimDpDockHw *>(raw);
                if (!hw->sawHostGctlWrite) {
                    hw->udelayUsBeforeHostGctl += us;
                }
            };

            // 7B. Reject > 4 GiB DMA cleanly with rollback if controller lacks HCCPARAMS1.AC64
            std::vector<uint8_t> hiDma(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
            SimDpDockHw hiDock;
            hiDock.dmaVirt = hiDma.data();
            hiDock.dmaPhys = UINT64_C(0x8d61f0000);
            hiDock.dmaSize = TB376FC_XHCI_DMA_ARENA_BYTES;
            hiDock.hccParams1 = 0U; // AC64=0 -> MUST fail & roll back!
            hiDock.gusb2phycfg0 = UINT32_C(0x00102440);  // Exact live VBUS-suspended GUSB2PHYCFG0 (SUSPHY=1)
            hiDock.gusb3pipectl0 = UINT32_C(0x0b0a1402); // Exact live VBUS-suspended GUSB3PIPECTL0 (SUSPHY=1)
            hiDock.hsPhyCtrl = TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD; // VBUS_VALID=0
            hiDock.ssPhyCtrl = 0U;
            hiDock.dctl = 0U;
            hiDock.dsts = TB376FC_OTG_DWC3_DSTS_DEVCTRLHLT;
            Tb376fcOtgMmioOps hiOps = { &hiDock, dRd, dWr, nullptr, dUdelay, nullptr };

            Tb376fcOtgController hctrl;
            tb376fc_usb_otg_controller_init(&hctrl, &dockCfg);
            tb376fc_usb_otg_set_qscratch_enabled(&hctrl, true);
            hctrl.cmdTimeoutLoops = 64U;
            tb376fc_usb_otg_eval_drd_policy(&hctrl, &rdSnap, nullptr, nullptr);
            REQUIRE(!hctrl.deviceModeLocked && hctrl.hostSwapAuthorized);

            Tb376fcOtgDmaArena hiArena = { hiDma.data(), hiDock.dmaPhys, TB376FC_XHCI_DMA_ARENA_BYTES };
            tb376fc_otg_ring_reset();
            REQUIRE(tb376fc_usb_otg_enter_host_mode(&hctrl, &hiOps, &hiArena) == TB376FC_OTG_ERR_DMA_BOUNDS);
            REQUIRE(!hctrl.hostActive && !hctrl.savedRegsValid && !hctrl.hasQscratchSaved);
            REQUIRE(hiDock.gsts == TB376FC_OTG_DWC3_CURMOD_DEVICE);
            REQUIRE((hiDock.gusb2phycfg0 & TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY) != 0U);
            REQUIRE(hiDock.udelayUsBeforeHostGctl >= 1000U); // 1ms PHY wake settle happened before GCTL=HOST!

            // 7C. Real SM8735P 36-bit High-RAM (0x8d61f0000) Dock bring-up with AC64=1 from VBUS-suspended state!
            hiDock.hccParams1 = 1U;
            hiDock.sawHostGctlWrite = false;
            hiDock.udelayUsBeforeHostGctl = 0U;
            REQUIRE(tb376fc_usb_otg_enter_host_mode(&hctrl, &hiOps, &hiArena) == TB376FC_OTG_OK);
            REQUIRE(hctrl.hostActive);
            REQUIRE(hiDock.udelayUsBeforeHostGctl >= 1000U);
            REQUIRE((hiDock.dcbaap >> 32U) == UINT64_C(0x8));
            REQUIRE((hiDock.crcr >> 32U) == UINT64_C(0x8));
            REQUIRE((hiDock.erstba >> 32U) == UINT64_C(0x8));
            REQUIRE((hiDock.erdp >> 32U) == UINT64_C(0x8));
            REQUIRE(tb376fc_usb_otg_xhci_noop(&hctrl, &hiOps) == TB376FC_OTG_OK);
            REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&hctrl, &hiOps) == TB376FC_OTG_OK);
            REQUIRE(hctrl.enumDeviceCount == 3U);
            REQUIRE(hctrl.devices[2].valid && hctrl.devices[2].kind == TB376FC_OTG_DEV_KIND_HID_KBD);
            REQUIRE(hctrl.devices[2].hid2Kind == TB376FC_OTG_DEV_KIND_HID_MOUSE);

            // Exit from VBUS-suspended pre-Host state preserves SUSPHY=1 & VBUS_VALID=0 cleanly!
            REQUIRE(tb376fc_usb_otg_exit_host_mode(&hctrl, &hiOps) == TB376FC_OTG_OK);
            REQUIRE(!hctrl.hostActive && !hctrl.savedRegsValid && !hctrl.hasQscratchSaved);
            REQUIRE((hiDock.gusb2phycfg0 & TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY) != 0U);
            REQUIRE(hiDock.hsPhyCtrl == TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD);
            REQUIRE(hiDock.ssPhyCtrl == 0U);

            // 7D. Second Host cycle from ACTIVE Device state (SUSPHY=0, VBUS_VALID=1) re-snapshots & restores VBUS edge!
            hiDock.gusb2phycfg0 = UINT32_C(0x00102400);
            hiDock.gusb3pipectl0 = UINT32_C(0x0b081402);
            hiDock.hsPhyCtrl = TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD | TB376FC_OTG_QSCRATCH_HS_VBUS_VALID;
            hiDock.ssPhyCtrl = TB376FC_OTG_QSCRATCH_SS_LANE0_PWR;
            hiDock.sawHostGctlWrite = false;
            hiDock.udelayUsBeforeHostGctl = 0U;
            tb376fc_usb_otg_eval_drd_policy(&hctrl, &rdSnap, nullptr, nullptr);
            REQUIRE(!hctrl.deviceModeLocked && hctrl.hostSwapAuthorized);
            REQUIRE(tb376fc_usb_otg_enter_host_mode(&hctrl, &hiOps, &hiArena) == TB376FC_OTG_OK);
            REQUIRE(hiDock.udelayUsBeforeHostGctl == 0U); // Active PHYs needed 0 extra SUSPHY wake delay
            REQUIRE(tb376fc_usb_otg_exit_host_mode(&hctrl, &hiOps) == TB376FC_OTG_OK);
            REQUIRE((hiDock.gusb2phycfg0 & TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY) == 0U);
            REQUIRE((hiDock.hsPhyCtrl & (TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD | TB376FC_OTG_QSCRATCH_HS_VBUS_VALID)) ==
                    (TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD | TB376FC_OTG_QSCRATCH_HS_VBUS_VALID));
            REQUIRE((hiDock.ssPhyCtrl & TB376FC_OTG_QSCRATCH_SS_LANE0_PWR) != 0U);
        }
    }

    std::printf("  [PASS] Suite 7: SLEEP-01 + OTG + PD-Dock/36bit-DMA/VBUS-Wake/Composite-HID/Tier2-Hub/Hotplug\n");
}

// ============================================================================
// Suite 8: Bug #1 (Transient SPMI Snapshots) + 5-Attempt HS Dock
//          Escalation Ladder (Stage 0 -> Stage A H2/BSR=1 -> Stage B Stock H1
//          -> 30s Backoff -> Exact Device-Mode Revert)
// ============================================================================
struct SimLadderHw {
    uint8_t *dmaVirt = nullptr;
    uint64_t dmaPhys = UINT64_C(0x8d61f0000);
    uint32_t gctl = (TB376FC_OTG_DWC3_PRTCAP_DEVICE << TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT) | UINT32_C(0x00100005);
    uint32_t gsts = TB376FC_OTG_DWC3_CURMOD_DEVICE;
    uint32_t guctl1 = UINT32_C(0x00000020);
    uint32_t guctl3 = UINT32_C(0x00000000);
    uint32_t gusb2phycfg0 = UINT32_C(0x00102400);
    uint32_t gusb3pipectl0 = UINT32_C(0x0b081402);
    uint32_t dctl = 0U;
    uint32_t dsts = TB376FC_OTG_DWC3_DSTS_DEVCTRLHLT;
    uint32_t hsPhyCtrl = TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD | TB376FC_OTG_QSCRATCH_HS_VBUS_VALID;
    uint32_t ssPhyCtrl = TB376FC_OTG_QSCRATCH_SS_LANE0_PWR;
    uint32_t usbcmd = 0U;
    uint32_t usbsts = TB376FC_XHCI_STS_HCH;
    uint32_t portsc[2] = { TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP, TB376FC_XHCI_PORTSC_PP };
    uint64_t dcbaap = 0ULL;
    uint64_t crcr = 0ULL;
    uint64_t erstba = 0ULL;
    uint64_t erdp = 0ULL;
    uint32_t cmdDeq = 0U;
    uint32_t evtEnq = 0U;
    uint8_t  evtCyc = 1U;
    uint8_t  nextSlot = 1U;
    uint64_t ep0RingPa[16] = {};
    uint32_t ep0DeqIdx[16] = {};
    bool     slotBsr1Done[16] = {};
    bool     slotGotDesc8[16] = {};
    uint32_t prCount = 0U;
    uint32_t udelaySincePr = 0U;
    uint32_t udelaySinceAddr = 0U;
    uint32_t totalUdelay = 0U;
    uint32_t gotDesc8Count = 0U;
    uint32_t gotDesc18Count = 0U;
    uint32_t bsr1CmdCount = 0U;
    uint32_t bsr0AfterBsr1Count = 0U;
    uint8_t  repE8 = 0x05U;
    uint8_t  repEd = 0x03U;
    uint8_t  rep46 = 0x80U;
    uint8_t  rep51 = 0x00U, rep53 = 0x00U, rep54 = 0x00U, rep57 = 0x00U, rep59 = 0x00U;
    bool     repResetSawLow = false;
    bool     repResetSawHigh = false;
    uint32_t repResetLowUs = 0U;
    uint32_t repResetPulseUs = 0U;
    uint32_t repReadyPolls = 0U;
    uint32_t repReadyAfterPolls = 3U; // 0 = never ready (timeout test!)
    bool     repReadOnly = false;
    uint32_t repWrCount = 0U;
    // Mode: 0=require T_RSTRCY>=10ms + T_SETADDR>=2ms + stockH1Active,
    //       1=require BSR=1->GET_DESC(8)->BSR=0,
    //       2=require Stage B H1 stock regs + full repeater reset/DT-tuning on GET_DESC,
    //       3=always fail CC=4
    uint32_t mode = 0U;

    uint8_t *paToVa(uint64_t pa) const {
        if (pa < dmaPhys || pa >= dmaPhys + TB376FC_XHCI_DMA_ARENA_BYTES) return nullptr;
        return dmaVirt + (pa - dmaPhys);
    }
    void pushEvt(uint32_t pLo, uint32_t pHi, uint32_t sts, uint32_t ctrl) {
        uint8_t *erst = paToVa(erstba);
        if (!erst) return;
        const uint64_t evBase = static_cast<uint64_t>(rdLe32(erst + 0U)) |
                                (static_cast<uint64_t>(rdLe32(erst + 4U)) << 32U);
        uint8_t *e = paToVa(evBase + (static_cast<uint64_t>(evtEnq) * 16ULL));
        if (!e) return;
        putLe32(e + 0U, pLo);
        putLe32(e + 4U, pHi);
        putLe32(e + 8U, sts);
        putLe32(e + 12U, ctrl | evtCyc);
        evtEnq += 1U;
        if (evtEnq >= TB376FC_XHCI_EVT_RING_TRBS) {
            evtEnq = 0U;
            evtCyc ^= 1U;
        }
    }
    bool stockH1Active() const {
        const bool usb2Ok = ((gusb2phycfg0 & (TB376FC_OTG_DWC3_GUSB2PHY_ENBLSLPM | TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY)) ==
                             (TB376FC_OTG_DWC3_GUSB2PHY_ENBLSLPM | TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY));
        const bool usb3Ok = ((gusb3pipectl0 & TB376FC_OTG_DWC3_GUSB3PIPE_SUSPHY) != 0U);
        const bool g1Ok   = ((guctl1 & TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B8) != 0U) &&
                            ((guctl1 & TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B10) == 0U) &&
                            ((guctl1 & TB376FC_OTG_DWC3_GUCTL1_IP_GAP_MASK) == TB376FC_OTG_DWC3_GUCTL1_IP_GAP_1);
        const bool g3Ok   = ((guctl3 & TB376FC_OTG_DWC3_GUCTL3_HOST_B16) != 0U);
        const bool repClkOk = ((repE8 & TB376FC_OTG_EUSB2_REP_F_CLK_19P2M) != 0U) &&
                              ((repEd & TB376FC_OTG_EUSB2_REP_F_CLK_19P2M) != 0U);
        const bool repRstOk = repResetSawLow && repResetSawHigh && (repResetPulseUs >= 50U) && (repResetPulseUs <= 100U);
        const bool repTuneOk = (rep51 == 0x07U && rep53 == 0x02U && rep54 == 0x01U && rep57 == 0x06U && rep59 == 0x04U);
        return usb2Ok && usb3Ok && g1Ok && g3Ok && repClkOk && repRstOk && repTuneOk && (repReadyPolls > 0U);
    }
};

int simLadderRepRw(void *raw, bool isWrite, uint8_t regOff, uint8_t *ioByte) {
    auto *hw = static_cast<SimLadderHw *>(raw);
    if (isWrite && hw->repReadOnly) {
        return TB376FC_OTG_ERR_READONLY;
    }
    if (regOff == TB376FC_OTG_EUSB2_REP_STATUS) {
        if (isWrite) return TB376FC_OTG_ERR_READONLY_VIOLATION;
        hw->repReadyPolls += 1U;
        *ioByte = (hw->repReadyAfterPolls > 0U && hw->repReadyPolls >= hw->repReadyAfterPolls)
            ? TB376FC_OTG_EUSB2_REP_STATUS_READY
            : 0x00U;
        return TB376FC_OTG_OK;
    }
    if (regOff == TB376FC_OTG_EUSB2_REP_EN_CTL1) {
        if (isWrite) {
            hw->rep46 = *ioByte;
            hw->repWrCount += 1U;
            if ((*ioByte & TB376FC_OTG_EUSB2_REP_EN_CTL1_EN) == 0U) {
                hw->repResetSawLow = true;
                hw->repResetLowUs  = hw->totalUdelay;
                // Simulate hardware reset clearing DT tuning overrides back to POR defaults!
                hw->rep51 = 0U; hw->rep53 = 0U; hw->rep54 = 0U; hw->rep57 = 0U; hw->rep59 = 0U;
            } else if (hw->repResetSawLow) {
                hw->repResetSawHigh = true;
                hw->repResetPulseUs = hw->totalUdelay - hw->repResetLowUs;
            }
        } else {
            *ioByte = hw->rep46;
        }
        return TB376FC_OTG_OK;
    }
    uint8_t *slot = nullptr;
    if (regOff == TB376FC_OTG_EUSB2_REP_FORCE_EN5)       slot = &hw->repE8;
    else if (regOff == TB376FC_OTG_EUSB2_REP_FORCE_VAL5) slot = &hw->repEd;
    else if (regOff == TB376FC_OTG_EUSB2_REP_TUNE_IUSB2)     slot = &hw->rep51;
    else if (regOff == TB376FC_OTG_EUSB2_REP_TUNE_HS_DISC)   slot = &hw->rep53;
    else if (regOff == TB376FC_OTG_EUSB2_REP_TUNE_RES_FSDIF) slot = &hw->rep54;
    else if (regOff == TB376FC_OTG_EUSB2_REP_TUNE_PREEM)     slot = &hw->rep57;
    else if (regOff == TB376FC_OTG_EUSB2_REP_TUNE_SQUELCH)   slot = &hw->rep59;
    else return TB376FC_OTG_ERR_READONLY_VIOLATION;
    if (isWrite) {
        *slot = *ioByte;
        hw->repWrCount += 1U;
    } else {
        *ioByte = *slot;
    }
    return TB376FC_OTG_OK;
}

void simLadderUdelay(void *raw, uint32_t us) {
    auto *hw = static_cast<SimLadderHw *>(raw);
    hw->totalUdelay += us;
    hw->udelaySincePr += us;
    hw->udelaySinceAddr += us;
}

int simLadderRead32(void *raw, uint64_t pa, uint32_t *out) {
    auto *hw = static_cast<SimLadderHw *>(raw);
    if (pa == TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA) { *out = hw->hsPhyCtrl; return 0; }
    if (pa == TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA) { *out = hw->ssPhyCtrl; return 0; }
    const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
    if (off == TB376FC_OTG_DWC3_GSNPSID)       { *out = TB376FC_OTG_DWC3_GSNPSID_3110; return 0; }
    if (off == TB376FC_OTG_DWC3_GCTL)          { *out = hw->gctl; return 0; }
    if (off == TB376FC_OTG_DWC3_GSTS)          { *out = hw->gsts; return 0; }
    if (off == TB376FC_OTG_DWC3_GUCTL1)        { *out = hw->guctl1; return 0; }
    if (off == TB376FC_OTG_DWC3_GUCTL3)        { *out = hw->guctl3; return 0; }
    if (off == TB376FC_OTG_DWC3_GUSB2PHYCFG0)  { *out = hw->gusb2phycfg0; return 0; }
    if (off == TB376FC_OTG_DWC3_GUSB3PIPECTL0) { *out = hw->gusb3pipectl0; return 0; }
    if (off == TB376FC_OTG_DWC3_DCTL)          { *out = hw->dctl; return 0; }
    if (off == TB376FC_OTG_DWC3_DSTS)          { *out = hw->dsts; return 0; }
    if (off == TB376FC_XHCI_CAP_CAPLENGTH_VER) { *out = (UINT32_C(0x0110) << 16U) | UINT32_C(0x20); return 0; }
    if (off == TB376FC_XHCI_CAP_HCSPARAMS1)    { *out = (UINT32_C(2) << 24U) | UINT32_C(8); return 0; }
    if (off == TB376FC_XHCI_CAP_HCSPARAMS2)    { *out = 0U; return 0; }
    if (off == TB376FC_XHCI_CAP_HCSPARAMS3)    { *out = 0U; return 0; }
    if (off == TB376FC_XHCI_CAP_HCCPARAMS1)    { *out = 1U; return 0; }
    if (off == TB376FC_XHCI_CAP_DBOFF)         { *out = UINT32_C(0x0480); return 0; }
    if (off == TB376FC_XHCI_CAP_RTSOFF)        { *out = UINT32_C(0x0440); return 0; }
    if (off == 0x20U + TB376FC_XHCI_OP_USBCMD)   { *out = hw->usbcmd; return 0; }
    if (off == 0x20U + TB376FC_XHCI_OP_USBSTS)   { *out = hw->usbsts; return 0; }
    if (off == 0x20U + TB376FC_XHCI_OP_PAGESIZE) { *out = 1U; return 0; }
    if (off == 0x20U + TB376FC_XHCI_OP_PORTSC(0U)) { *out = hw->portsc[0]; return 0; }
    if (off == 0x20U + TB376FC_XHCI_OP_PORTSC(1U)) { *out = hw->portsc[1]; return 0; }
    *out = 0U;
    return 0;
}

int simLadderWrite32(void *raw, uint64_t pa, uint32_t val) {
    auto *hw = static_cast<SimLadderHw *>(raw);
    if (pa == TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA) { hw->hsPhyCtrl = val; return 0; }
    if (pa == TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA) { hw->ssPhyCtrl = val; return 0; }
    const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
    if (off == TB376FC_OTG_DWC3_GCTL) {
        hw->gctl = val;
        const uint32_t cap = (val & TB376FC_OTG_DWC3_GCTL_PRTCAP_MASK) >> TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT;
        hw->gsts = (cap == TB376FC_OTG_DWC3_PRTCAP_HOST) ? TB376FC_OTG_DWC3_CURMOD_HOST : TB376FC_OTG_DWC3_CURMOD_DEVICE;
        return 0;
    }
    if (off == TB376FC_OTG_DWC3_GUCTL1)        { hw->guctl1 = val; return 0; }
    if (off == TB376FC_OTG_DWC3_GUCTL3)        { hw->guctl3 = val; return 0; }
    if (off == TB376FC_OTG_DWC3_GUSB2PHYCFG0)  { hw->gusb2phycfg0 = val; return 0; }
    if (off == TB376FC_OTG_DWC3_GUSB3PIPECTL0) { hw->gusb3pipectl0 = val; return 0; }
    if (off == 0x20U + TB376FC_XHCI_OP_USBCMD) {
        if (val & TB376FC_XHCI_CMD_HCRST) {
            hw->usbcmd = 0U; hw->usbsts = TB376FC_XHCI_STS_HCH;
            hw->cmdDeq = 0U; hw->evtEnq = 0U; hw->evtCyc = 1U; hw->nextSlot = 1U;
            return 0;
        }
        hw->usbcmd = val;
        hw->usbsts = (val & TB376FC_XHCI_CMD_RS) ? 0U : TB376FC_XHCI_STS_HCH;
        return 0;
    }
    if (off == 0x20U + TB376FC_XHCI_OP_DCBAAP_LO) { hw->dcbaap = (hw->dcbaap & ~UINT64_C(0xffffffff)) | val; return 0; }
    if (off == 0x20U + TB376FC_XHCI_OP_DCBAAP_HI) { hw->dcbaap = (hw->dcbaap & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
    if (off == 0x20U + TB376FC_XHCI_OP_CRCR_LO)   { hw->crcr = (hw->crcr & ~UINT64_C(0xffffffff)) | (val & ~UINT32_C(0x3f)); hw->cmdDeq = 0U; return 0; }
    if (off == 0x20U + TB376FC_XHCI_OP_CRCR_HI)   { hw->crcr = (hw->crcr & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
    if (off == 0x440U + TB376FC_XHCI_RT_ERSTBA_LO(0U)) { hw->erstba = (hw->erstba & ~UINT64_C(0xffffffff)) | val; return 0; }
    if (off == 0x440U + TB376FC_XHCI_RT_ERSTBA_HI(0U)) { hw->erstba = (hw->erstba & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
    if (off == 0x440U + TB376FC_XHCI_RT_ERDP_LO(0U))   { hw->erdp = (hw->erdp & ~UINT64_C(0xffffffff)) | val; return 0; }
    if (off == 0x440U + TB376FC_XHCI_RT_ERDP_HI(0U))   { hw->erdp = (hw->erdp & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
    if (off == 0x20U + TB376FC_XHCI_OP_PORTSC(0U)) {
        if ((val & TB376FC_XHCI_PORTSC_PR) != 0U && (hw->portsc[0] & TB376FC_XHCI_PORTSC_CCS) != 0U) {
            hw->prCount += 1U;
            hw->udelaySincePr = 0U;
            hw->portsc[0] = TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PED | TB376FC_XHCI_PORTSC_PP |
                            TB376FC_XHCI_PORTSC_PRC | (TB376FC_XHCI_SPEED_HS << TB376FC_XHCI_PORTSC_SPEED_SHIFT);
        } else {
            hw->portsc[0] &= ~(val & TB376FC_XHCI_PORTSC_W1C_MASK);
        }
        return 0;
    }
    if (off == 0x480U) {
        // Command Ring Doorbell
        uint8_t *trb = hw->paToVa(hw->crcr + (static_cast<uint64_t>(hw->cmdDeq) * 16ULL));
        if (!trb) return 0;
        const uint32_t pLo = rdLe32(trb + 0U);
        const uint32_t pHi = rdLe32(trb + 4U);
        const uint32_t ctrl = rdLe32(trb + 12U);
        const uint32_t type = (ctrl >> 10U) & 0x3fU;
        const uint8_t slotId = static_cast<uint8_t>((ctrl >> 24U) & 0xffU);
        const uint64_t cmdPa = hw->crcr + (static_cast<uint64_t>(hw->cmdDeq) * 16ULL);
        hw->cmdDeq = (hw->cmdDeq + 1U) % (TB376FC_XHCI_CMD_RING_TRBS - 1U);

        if (type == TB376FC_XHCI_TRB_NOOP_CMD) {
            hw->pushEvt(static_cast<uint32_t>(cmdPa), static_cast<uint32_t>(cmdPa >> 32U),
                        TB376FC_XHCI_CC_SUCCESS << 24U, TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U);
        } else if (type == TB376FC_XHCI_TRB_ENABLE_SLOT) {
            const uint8_t sid = hw->nextSlot++;
            if (hw->nextSlot > 8U) hw->nextSlot = 1U;
            hw->slotBsr1Done[sid] = false;
            hw->slotGotDesc8[sid] = false;
            hw->ep0DeqIdx[sid] = 0U;
            hw->pushEvt(static_cast<uint32_t>(cmdPa), static_cast<uint32_t>(cmdPa >> 32U),
                        TB376FC_XHCI_CC_SUCCESS << 24U,
                        (TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U) | (static_cast<uint32_t>(sid) << 24U));
        } else if (type == TB376FC_XHCI_TRB_ADDRESS_DEVICE) {
            const bool isBsr1 = ((ctrl & TB376FC_XHCI_ADDR_DEV_BSR) != 0U);
            const uint64_t inCtxPa = static_cast<uint64_t>(pLo) | (static_cast<uint64_t>(pHi) << 32U);
            uint8_t *inCtx = hw->paToVa(inCtxPa);
            const uint64_t trDeq = inCtx
                ? ((static_cast<uint64_t>(rdLe32(inCtx + 64U + 8U)) |
                    (static_cast<uint64_t>(rdLe32(inCtx + 64U + 12U)) << 32U)) & ~UINT64_C(0xf))
                : 0ULL;
            if (!hw->slotBsr1Done[slotId]) {
                hw->ep0RingPa[slotId] = trDeq;
                hw->ep0DeqIdx[slotId] = 0U;
            }
            uint32_t cc = TB376FC_XHCI_CC_SUCCESS;
            if (hw->mode == 3U) {
                cc = TB376FC_XHCI_CC_XACT_ERR;
            } else if (hw->mode == 0U && !isBsr1 && hw->udelaySincePr < 10000U) {
                cc = TB376FC_XHCI_CC_XACT_ERR;
            } else if (hw->mode == 1U) {
                if (isBsr1) {
                    hw->bsr1CmdCount += 1U;
                    hw->slotBsr1Done[slotId] = true;
                } else if (!hw->slotBsr1Done[slotId] || !hw->slotGotDesc8[slotId]) {
                    cc = TB376FC_XHCI_CC_XACT_ERR;
                } else {
                    // Verify host passed synced TRDeqPtr matching current EP0 deq!
                    const uint64_t expectedDeq = hw->ep0RingPa[slotId] + (static_cast<uint64_t>(hw->ep0DeqIdx[slotId]) * 16ULL);
                    if (trDeq != expectedDeq) {
                        cc = 17U; // xHCI Parameter Error
                    } else {
                        hw->bsr0AfterBsr1Count += 1U;
                    }
                }
            }
            if (cc == TB376FC_XHCI_CC_SUCCESS && !isBsr1) {
                hw->udelaySinceAddr = 0U;
            }
            hw->pushEvt(static_cast<uint32_t>(cmdPa), static_cast<uint32_t>(cmdPa >> 32U),
                        cc << 24U,
                        (TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U) | (static_cast<uint32_t>(slotId) << 24U));
        } else if (type == TB376FC_XHCI_TRB_DISABLE_SLOT ||
                   type == TB376FC_XHCI_TRB_RESET_EP ||
                   type == TB376FC_XHCI_TRB_SET_TR_DEQ ||
                   type == TB376FC_XHCI_TRB_CONFIG_EP ||
                   type == TB376FC_XHCI_TRB_EVAL_CTX) {
            if (type == TB376FC_XHCI_TRB_SET_TR_DEQ && slotId < 16U && hw->ep0RingPa[slotId] != 0ULL) {
                const uint64_t newDeq = (static_cast<uint64_t>(pLo) | (static_cast<uint64_t>(pHi) << 32U)) & ~UINT64_C(0xf);
                if (newDeq >= hw->ep0RingPa[slotId]) {
                    hw->ep0DeqIdx[slotId] = static_cast<uint32_t>((newDeq - hw->ep0RingPa[slotId]) / 16ULL);
                }
            }
            hw->pushEvt(static_cast<uint32_t>(cmdPa), static_cast<uint32_t>(cmdPa >> 32U),
                        TB376FC_XHCI_CC_SUCCESS << 24U,
                        (TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U) | (static_cast<uint32_t>(slotId) << 24U));
        }
        return 0;
    }
    if (off > 0x480U && off < 0x4c0U && val == 1U) {
        // EP0 Doorbell for slotId
        const uint8_t slotId = static_cast<uint8_t>((off - 0x480U) / 4U);
        if (slotId == 0U || slotId >= 16U || hw->ep0RingPa[slotId] == 0ULL) return 0;
        uint8_t setup[8] = {};
        uint64_t dataPa = 0ULL;
        uint32_t dataLen = 0U;
        for (uint32_t step = 0U; step < 8U; ++step) {
            const uint64_t trbPa = hw->ep0RingPa[slotId] + (static_cast<uint64_t>(hw->ep0DeqIdx[slotId]) * 16ULL);
            uint8_t *t = hw->paToVa(trbPa);
            if (!t) break;
            const uint32_t pLo = rdLe32(t + 0U), pHi = rdLe32(t + 4U), sts = rdLe32(t + 8U), ctrl = rdLe32(t + 12U);
            const uint32_t type = (ctrl >> 10U) & 0x3fU;
            hw->ep0DeqIdx[slotId] = (hw->ep0DeqIdx[slotId] + 1U) % (TB376FC_XHCI_XFER_RING_TRBS - 1U);
            if (type == TB376FC_XHCI_TRB_SETUP_STAGE) {
                putLe32(setup + 0U, pLo);
                putLe32(setup + 4U, pHi);
            } else if (type == TB376FC_XHCI_TRB_DATA_STAGE) {
                dataPa = static_cast<uint64_t>(pLo) | (static_cast<uint64_t>(pHi) << 32U);
                dataLen = sts & 0x1ffffU;
            } else if (type == TB376FC_XHCI_TRB_STATUS_STAGE) {
                const uint8_t reqType = setup[0], req = setup[1];
                const uint16_t wVal = rdLe16(setup + 2U);
                uint8_t *dst = (dataLen > 0U) ? hw->paToVa(dataPa) : nullptr;
                uint32_t cc = TB376FC_XHCI_CC_SUCCESS;
                uint32_t actual = 0U;
                if (reqType == 0x80U && req == 0x06U && (wVal >> 8U) == TB376FC_USB_DESC_DEVICE && dst) {
                    if (hw->mode == 2U && !hw->stockH1Active()) {
                        cc = TB376FC_XHCI_CC_XACT_ERR;
                    } else if (hw->mode == 0U && hw->udelaySinceAddr < 2000U) {
                        cc = TB376FC_XHCI_CC_XACT_ERR;
                    } else {
                        // Simple HS non-hub peripheral (VIA/Dock device) so root enum completes cleanly
                        const uint8_t devDesc[18] = {
                            18, 1, 0x00, 0x02, 0x00, 0x00, 0x00, 64,
                            0x09, 0x21, 0x17, 0x28, 0x00, 0x01, 0, 0, 0, 1
                        };
                        actual = (dataLen < 18U) ? dataLen : 18U;
                        std::memcpy(dst, devDesc, actual);
                        if (dataLen == 8U) {
                            hw->gotDesc8Count += 1U;
                            hw->slotGotDesc8[slotId] = true;
                        } else if (dataLen == 18U) {
                            hw->gotDesc18Count += 1U;
                        }
                    }
                } else if (reqType == 0x80U && req == 0x06U && (wVal >> 8U) == TB376FC_USB_DESC_CONFIG && dst) {
                    const uint8_t cfg[9] = {9, 2, 9, 0, 1, 1, 0, 0xa0, 50};
                    actual = (dataLen < 9U) ? dataLen : 9U;
                    std::memcpy(dst, cfg, actual);
                }
                const uint32_t resid = (cc == TB376FC_XHCI_CC_SUCCESS && dataLen >= actual) ? (dataLen - actual) : dataLen;
                hw->pushEvt(static_cast<uint32_t>(trbPa), static_cast<uint32_t>(trbPa >> 32U),
                            (cc << 24U) | (resid & 0xffffffU),
                            (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (UINT32_C(1) << 16U) | (static_cast<uint32_t>(slotId) << 24U));
                break;
            }
        }
    }
    return 0;
}

void testSuite8TransientSpmiAndEscalationLadder() {
    // 8A. Bug #1 (!spmiHasTypec): verify ALL non-SCHG_TYPEC SPMI snapshots keep UCSI authoritative!
    {
        Tb376fcOtgBootConfig cfg = { true, true, true, true, 1000U };
        Tb376fcOtgController ctrl;
        tb376fc_usb_otg_controller_init(&ctrl, &cfg);
        ctrl.sawPcUnplugAfterLatch = true;

        Tb376fcOtgUcsiState ucsiSrc;
        tb376fc_usb_otg_ucsi_init(&ucsiSrc);
        ucsiSrc.hasConnectorStatus = true;
        ucsiSrc.connected          = true;
        ucsiSrc.role               = TB376FC_OTG_ROLE_SOURCE_DFP;
        ucsiSrc.powerRoleSource    = true;
        ucsiSrc.powerOpMode        = 5U; // Type-C 3.0A (exact R2 Dock a3=0x50001)

        // Establish initial active Dock Host session on CC2 (normal SDAM=0x02 + USB_RT=0x00)
        Tb376fcOtgSpmiSnapshot sNormal;
        tb376fc_usb_otg_decode_spmi_cc(0, 0, 0, 0, 0x00U, 0x02U, false, true, true, &sNormal);
        tb376fc_usb_otg_eval_drd_policy(&ctrl, &sNormal, &ucsiSrc, nullptr);
        REQUIRE(ctrl.resolvedAttached && ctrl.resolvedRole == TB376FC_OTG_ROLE_SOURCE_DFP);
        REQUIRE(ctrl.resolvedPolarity == TB376FC_OTG_CC_CC2);
        REQUIRE(!ctrl.deviceModeLocked && ctrl.hostSwapAuthorized);

        // Live R2 #169-#171 exact repro: transient SDAM71 read fail (okUsb=true, okSdam=false)
        Tb376fcOtgSpmiSnapshot sSdamFail;
        tb376fc_usb_otg_decode_spmi_cc(0, 0, 0, 0, 0x00U, 0x00U, false, true, false, &sSdamFail);
        REQUIRE(sSdamFail.valid && !sSdamFail.hasSchgTypec && sSdamFail.hasSchgUsb && !sSdamFail.hasSdamUsbMode);
        tb376fc_usb_otg_eval_drd_policy(&ctrl, &sSdamFail, &ucsiSrc, nullptr);
        REQUIRE(ctrl.resolvedAttached && ctrl.resolvedRole == TB376FC_OTG_ROLE_SOURCE_DFP);
        REQUIRE(ctrl.resolvedPolarity == TB376FC_OTG_CC_CC2); // NO fabricated CC1!
        REQUIRE(!ctrl.deviceModeLocked && ctrl.hostSwapAuthorized); // NO spurious HOST_EXIT!

        // @rca-skeptic: SDAM-ok / USB-fail (okUsb=false, okSdam=true) across Source, Sink, Detach
        Tb376fcOtgSpmiSnapshot sUsbFail;
        tb376fc_usb_otg_decode_spmi_cc(0, 0, 0, 0, 0x00U, 0x02U, false, false, true, &sUsbFail);
        REQUIRE(sUsbFail.valid && !sUsbFail.hasSchgTypec && !sUsbFail.hasSchgUsb && sUsbFail.hasSdamUsbMode);
        tb376fc_usb_otg_eval_drd_policy(&ctrl, &sUsbFail, &ucsiSrc, nullptr);
        REQUIRE(ctrl.resolvedAttached && ctrl.resolvedRole == TB376FC_OTG_ROLE_SOURCE_DFP);
        REQUIRE(ctrl.resolvedPolarity == TB376FC_OTG_CC_CC2);
        REQUIRE(!ctrl.deviceModeLocked && ctrl.hostSwapAuthorized);

        Tb376fcOtgUcsiState ucsiSnk = ucsiSrc;
        ucsiSnk.role = TB376FC_OTG_ROLE_SINK_UFP;
        ucsiSnk.powerRoleSource = false;
        tb376fc_usb_otg_eval_drd_policy(&ctrl, &sUsbFail, &ucsiSnk, nullptr);
        REQUIRE(ctrl.resolvedAttached && ctrl.resolvedRole == TB376FC_OTG_ROLE_SINK_UFP);
        REQUIRE(ctrl.deviceModeLocked && !ctrl.hostSwapAuthorized);

        // @rca-skeptic: both-fail (nullptr and valid=false) across Detach, Source, Sink
        Tb376fcOtgUcsiState ucsiDet = ucsiSrc;
        ucsiDet.connected = false;
        ucsiDet.role = TB376FC_OTG_ROLE_NONE;
        tb376fc_usb_otg_eval_drd_policy(&ctrl, nullptr, &ucsiDet, nullptr);
        REQUIRE(!ctrl.resolvedAttached && ctrl.resolvedRole == TB376FC_OTG_ROLE_NONE && ctrl.sawPcUnplugAfterLatch);

        Tb376fcOtgSpmiSnapshot sBothFail;
        std::memset(&sBothFail, 0, sizeof(sBothFail));
        tb376fc_usb_otg_eval_drd_policy(&ctrl, &sBothFail, &ucsiSrc, nullptr);
        REQUIRE(ctrl.resolvedAttached && ctrl.resolvedRole == TB376FC_OTG_ROLE_SOURCE_DFP);
        REQUIRE(!ctrl.deviceModeLocked && ctrl.hostSwapAuthorized);

        tb376fc_usb_otg_eval_drd_policy(&ctrl, nullptr, &ucsiSnk, nullptr);
        REQUIRE(ctrl.resolvedAttached && ctrl.resolvedRole == TB376FC_OTG_ROLE_SINK_UFP);
        REQUIRE(ctrl.deviceModeLocked && !ctrl.hostSwapAuthorized);

        // Regression guard: when hardware SCHG_TYPEC APID IS present (hasSchgTypec=true) and disagrees,
        // conservative conflict branch MUST still lock Device mode!
        ctrl.sawPcUnplugAfterLatch = true;
        Tb376fcOtgSpmiSnapshot sTypecConflict;
        tb376fc_usb_otg_decode_spmi_cc(0, 0, 0, 0x00U, 0x00U, 0x00U, true, false, false, &sTypecConflict);
        REQUIRE(sTypecConflict.valid && sTypecConflict.hasSchgTypec && sTypecConflict.role == TB376FC_OTG_ROLE_NONE);
        tb376fc_usb_otg_eval_drd_policy(&ctrl, &sTypecConflict, &ucsiSrc, nullptr);
        REQUIRE(ctrl.resolvedRole == TB376FC_OTG_ROLE_NONE && ctrl.deviceModeLocked && !ctrl.hostSwapAuthorized);
    }

    auto pullOtgrRecs = []() {
        std::vector<uint8_t> buf(TB376FC_OTGR_HEADER_BYTES + (TB376FC_OTGR_CAPACITY * sizeof(Tb376fcOtgRingRecord)), 0U);
        const uint32_t sz = tb376fc_otg_ring_pull(buf.data(), static_cast<uint32_t>(buf.size()));
        std::vector<Tb376fcOtgRingRecord> out;
        if (sz >= TB376FC_OTGR_HEADER_BYTES) {
            const uint32_t n = rdLe32(buf.data() + 12U);
            for (uint32_t i = 0U; i < n && (TB376FC_OTGR_HEADER_BYTES + ((i + 1U) * sizeof(Tb376fcOtgRingRecord))) <= sz; ++i) {
                Tb376fcOtgRingRecord r;
                std::memcpy(&r, buf.data() + TB376FC_OTGR_HEADER_BYTES + (i * sizeof(r)), sizeof(r));
                out.push_back(r);
            }
        }
        return out;
    };

    auto setupLadderCtrl = [](SimLadderHw &hw, std::vector<uint8_t> &dma, Tb376fcOtgController &ctrl, Tb376fcOtgMmioOps &ops) {
        hw.dmaVirt = dma.data();
        Tb376fcOtgBootConfig cfg = { false, false, true, true, 1000U };
        tb376fc_usb_otg_controller_init(&ctrl, &cfg);
        tb376fc_usb_otg_set_qscratch_enabled(&ctrl, true);
        tb376fc_usb_otg_set_repeater_ops(&ctrl, simLadderRepRw, &hw, 42);
        ctrl.cmdTimeoutLoops = 64U;
        Tb376fcOtgSpmiSnapshot rd;
        std::memset(&rd, 0, sizeof(rd));
        rd.valid = true; rd.attached = true; rd.role = TB376FC_OTG_ROLE_SOURCE_DFP; rd.polarity = TB376FC_OTG_CC_CC2;
        tb376fc_usb_otg_eval_drd_policy(&ctrl, &rd, nullptr, nullptr);
        ops = { &hw, simLadderRead32, simLadderWrite32, nullptr, simLadderUdelay, nullptr };
        Tb376fcOtgDmaArena arena = { dma.data(), hw.dmaPhys, TB376FC_XHCI_DMA_ARENA_BYTES };
        tb376fc_otg_ring_reset();
        REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &ops, &arena) == TB376FC_OTG_OK);
    };

    // 8B. Bug 1B: Attempt 1 IMMEDIATELY has stock SM8735P H1 + PM7550BA repeater init +
    //     T_RSTRCY=15ms + T_SETADDR=5ms + split 8B->18B active (0 failed baseline attempts!)
    {
        std::vector<uint8_t> dma(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
        SimLadderHw hw;
        hw.mode = 0U;
        Tb376fcOtgController ctrl;
        Tb376fcOtgMmioOps ops;
        setupLadderCtrl(hw, dma, ctrl, ops);

        REQUIRE(ctrl.h1HostRegsApplied && hw.stockH1Active());
        REQUIRE(hw.repReadyPolls == 3U);
        REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_OK);
        REQUIRE(ctrl.enumDeviceCount == 1U && ctrl.h1HostRegsApplied);
        REQUIRE(ctrl.lastEnumSuccessStage == 2U && ctrl.lastEnumSuccessAttempt == 1U);
        REQUIRE(hw.gotDesc8Count == 1U && hw.gotDesc18Count == 1U && hw.repWrCount >= 9U);

        auto recs = pullOtgrRecs();
        bool sawHostSnap = false, sawH1Apply = false, sawAtt1 = false, sawOk = false;
        for (const auto &r : recs) {
            if (r.src == TB376FC_OTGR_SRC_OTG && r.evt == TB376FC_OTGR_EVT_OTG_ERR) {
                if (r.a0 == 0x040fU) {
                    sawHostSnap = ((r.a3 & 0xffffU) == 0x0503U) && (((r.a3 >> 24U) & 0xffU) == 42U) &&
                                  ((r.a1 & TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B10) == 0U);
                } else if (r.a0 == 0x041eU) {
                    sawH1Apply = ((r.a3 & 0x4040U) == 0x4040U) &&
                                 ((r.a3 & (UINT32_C(3) << 17U)) == (UINT32_C(3) << 17U)) &&
                                 ((r.a2 & TB376FC_OTG_DWC3_GUCTL3_HOST_B16) != 0U) &&
                                 ((r.a1 & TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B10) == 0U);
                } else if (r.a0 == 0x0419U && ((r.a1 >> 16U) & 0xffU) == 1U) {
                    sawAtt1 = (((r.a1 >> 24U) & 0xffU) == 2U) && (((r.a1 >> 8U) & 0xffU) == TB376FC_OTG_T_RSTRCY_MS);
                } else if (r.a0 == 0x041fU) {
                    sawOk = (((r.a1 >> 24U) & 0xffU) == 2U) && (((r.a1 >> 16U) & 0xffU) == 1U);
                }
            }
        }
        REQUIRE(sawHostSnap && sawH1Apply && sawAtt1 && sawOk);
        REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &ops) == TB376FC_OTG_OK);
    }

    // 8C. BSR=1 fallback recovery IMMEDIATELY on Attempt 2 (Attempt 1 BSR=0 fails CC=4; Attempt 2 BSR=1 succeeds!)
    {
        std::vector<uint8_t> dma(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
        SimLadderHw hw;
        hw.mode = 1U;
        Tb376fcOtgController ctrl;
        Tb376fcOtgMmioOps ops;
        setupLadderCtrl(hw, dma, ctrl, ops);

        REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_ERR_NO_DEVICE); // Att 1 (BSR=0)
        REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_OK);            // Att 2 (BSR=1!)
        REQUIRE(ctrl.enumDeviceCount == 1U && ctrl.h1HostRegsApplied);
        REQUIRE(ctrl.lastEnumSuccessStage == 2U && ctrl.lastEnumSuccessAttempt == 2U);
        REQUIRE(hw.bsr1CmdCount == 1U && hw.bsr0AfterBsr1Count == 1U);
        REQUIRE(hw.gotDesc8Count == 1U && hw.gotDesc18Count == 1U);

        auto recs = pullOtgrRecs();
        bool sawAddrErrCc4 = false;
        for (const auto &r : recs) {
            if (r.src == TB376FC_OTGR_SRC_OTG && r.evt == TB376FC_OTGR_EVT_OTG_ERR && r.a0 == 0x0411U) {
                sawAddrErrCc4 = (((r.a1 >> 8U) & 0xffU) == TB376FC_XHCI_CC_XACT_ERR) &&
                                (((r.a2 >> 24U) & 0xffU) == TB376FC_XHCI_CC_XACT_ERR);
            }
        }
        REQUIRE(sawAddrErrCc4);
        REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &ops) == TB376FC_OTG_OK);
    }

    // 8D. Stock SM8735P H1 + PM7550BA Repeater active on Attempt 1 + EXACT Device-Mode Revert on HOST_EXIT
    {
        std::vector<uint8_t> dma(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
        SimLadderHw hw;
        hw.mode = 2U;
        const uint32_t origGuctl1 = hw.guctl1;
        const uint32_t origGuctl3 = hw.guctl3;
        const uint32_t origGusb2  = hw.gusb2phycfg0;
        const uint32_t origGusb3  = hw.gusb3pipectl0;
        const uint8_t  origRepE8  = hw.repE8;
        const uint8_t  origRepEd  = hw.repEd;
        Tb376fcOtgController ctrl;
        Tb376fcOtgMmioOps ops;
        setupLadderCtrl(hw, dma, ctrl, ops);

        REQUIRE(ctrl.h1HostRegsApplied && hw.stockH1Active());
        REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_OK); // Succeeds on Attempt 1!
        REQUIRE(ctrl.enumDeviceCount == 1U && ctrl.h1HostRegsApplied);
        REQUIRE(ctrl.lastEnumSuccessStage == 2U && ctrl.lastEnumSuccessAttempt == 1U);
        REQUIRE(hw.stockH1Active()); // ENBLSLPM|SUSPHY, USB3 SUSPHY, GUCTL1 B8+IP_GAP=1 & B10=0, GUCTL3 B16, rep reset+DT+0xe8/0xed+ready!

        // Verify HOST_EXIT reverts EVERY SINGLE register bit-for-bit to Device-mode defaults!
        REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &ops) == TB376FC_OTG_OK);
        REQUIRE(!ctrl.h1HostRegsApplied && !ctrl.hasGuctl3Saved && !ctrl.hasRepeaterSaved);
        REQUIRE(hw.guctl1 == origGuctl1);
        REQUIRE(hw.guctl3 == origGuctl3);
        REQUIRE(hw.gusb2phycfg0 == origGusb2);
        REQUIRE(hw.gusb3pipectl0 == origGusb3);
        REQUIRE(hw.repE8 == origRepE8);
        REQUIRE(hw.repEd == origRepEd);
        REQUIRE((hw.rep46 & TB376FC_OTG_EUSB2_REP_EN_CTL1_EN) != 0U); // Repeater remains enabled for Device mode!

        auto recs = pullOtgrRecs();
        bool sawH1Apply = false, sawH1Revert = false, sawOkB = false;
        for (const auto &r : recs) {
            if (r.src == TB376FC_OTGR_SRC_OTG && r.evt == TB376FC_OTGR_EVT_OTG_ERR) {
                if (r.a0 == 0x041eU) {
                    sawH1Apply = ((r.a3 & 0x4040U) == 0x4040U) && ((r.a2 & TB376FC_OTG_DWC3_GUCTL3_HOST_B16) != 0U) &&
                                 ((r.a1 & TB376FC_OTG_DWC3_GUCTL1_HOST_QUIRK_B10) == 0U);
                } else if (r.a0 == 0x041dU) {
                    sawH1Revert = ((r.a3 & 0x4040U) == 0U) && (r.a1 == origGuctl1) && (r.a2 == origGuctl3);
                } else if (r.a0 == 0x041fU) {
                    sawOkB = (((r.a1 >> 24U) & 0xffU) == 2U) && (((r.a1 >> 16U) & 0xffU) == 1U);
                }
            }
        }
        REQUIRE(sawH1Apply && sawH1Revert && sawOkB);
    }

    // 8E. All 5 Attempts Fail -> 30-Poll Backoff (ZERO PORTSC.PR storm) + Unplug Resets Ladder
    {
        std::vector<uint8_t> dma(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
        SimLadderHw hw;
        hw.mode = 3U;
        Tb376fcOtgController ctrl;
        Tb376fcOtgMmioOps ops;
        setupLadderCtrl(hw, dma, ctrl, ops);

        for (uint32_t i = 0U; i < 5U; ++i) {
            REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_ERR_NO_DEVICE);
        }
        REQUIRE(hw.prCount == 5U);
        REQUIRE(ctrl.rootEnumAttempts[0] == 5U);
        REQUIRE(ctrl.rootEnumBackoff[0] == TB376FC_OTG_LADDER_BACKOFF_POLLS);

        // Next 30 polls MUST NOT issue a single PORTSC.PR reset!
        for (uint32_t i = 0U; i < TB376FC_OTG_LADDER_BACKOFF_POLLS; ++i) {
            REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_ERR_NO_DEVICE);
        }
        REQUIRE(hw.prCount == 5U);

        // Poll 31 executes 1 Stage-B retry and reloads 30-poll backoff
        REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_ERR_NO_DEVICE);
        REQUIRE(hw.prCount == 6U);
        REQUIRE(ctrl.rootEnumBackoff[0] == TB376FC_OTG_LADDER_BACKOFF_POLLS);

        // Unplug (CCS=0) clears ladder & backoff; replug starts fresh at Attempt 1
        hw.portsc[0] = TB376FC_XHCI_PORTSC_PP;
        REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_ERR_NO_DEVICE);
        REQUIRE(ctrl.rootEnumAttempts[0] == 0U && ctrl.rootEnumBackoff[0] == 0U);

        REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &ops) == TB376FC_OTG_OK);
    }

    std::printf("  [PASS] Suite 8: Transient SPMI (transient SPMI snapshots) + 5-attempt ladder (H2/BSR1/Stock-H1/Revert/30s-backoff)\n");
}

// ============================================================================
// Suite 9: USB-OTG HID Mouse Smoothness, Non-Boot Descriptor Parser & Burst Coalescing
// ============================================================================
void testSuite9HidMouseSmoothnessAndReportParser() {
    // 9A. Self-consistency of 16-bit signed X/Y Mouse Report Descriptor (66 B, 7 B report)
    {
        size_t msLen = 0U;
        const uint8_t *msDesc = tb376fc_usb_otg_hid_get_mouse_descriptor(&msLen);
        REQUIRE(msDesc != nullptr && msLen == 66U);
        Tb376fcOtgHidMouseLayout selfLay;
        REQUIRE(tb376fc_usb_otg_hid_parse_mouse_report_desc(msDesc, msLen, &selfLay) == TB376FC_OTG_OK);
        REQUIRE(selfLay.valid && selfLay.hasReportId && selfLay.reportId == TB376FC_OTG_HID_MOUSE_REPORT_ID);
        REQUIRE(selfLay.btnBitOff == 8U && selfLay.btnCount == 5U);
        REQUIRE(selfLay.xBitOff == 16U && selfLay.xBits == 16U && selfLay.xSigned);
        REQUIRE(selfLay.yBitOff == 32U && selfLay.yBits == 16U && selfLay.ySigned);
        REQUIRE(selfLay.wheelBitOff == 48U && selfLay.wheelBits == 8U && selfLay.wheelSigned);
        REQUIRE(selfLay.minReportBytes == 6U);

        const Tb376fcOtgMouseSample orig = { 0x15U, -12345, 23456, -12 };
        uint8_t wire[TB376FC_OTG_HID_MOUSE_REPORT_BYTES] = {};
        tb376fc_usb_otg_hid_encode_mouse_report(&orig, wire);
        Tb376fcOtgMouseSample dec = {};
        REQUIRE(tb376fc_usb_otg_hid_decode_mouse_packet(&selfLay, wire, sizeof(wire), &dec) == TB376FC_OTG_OK);
        REQUIRE(dec.buttons == 0x15U && dec.dx == -12345 && dec.dy == 23456 && dec.wheel == -12);
    }

    // 9B. Non-Boot Gaming Mouse Report Descriptor (Report ID 1 + 16 buttons + 16-bit X/Y + 8-bit Wheel + AC Pan + Push/Pop)
    const uint8_t kGamingMouseDesc[] = {
        0x05U, 0x01U,        // Usage Page (Generic Desktop)
        0x09U, 0x02U,        // Usage (Mouse)
        0xA1U, 0x01U,        // Collection (Application)
        0x85U, 0x01U,        //   Report ID (1)
        0x09U, 0x01U,        //   Usage (Pointer)
        0xA1U, 0x00U,        //   Collection (Physical)
        0xA4U,               //     Push
        0x05U, 0x09U,        //     Usage Page (Button)
        0x19U, 0x01U,        //     Usage Min (1)
        0x29U, 0x10U,        //     Usage Max (16)
        0x15U, 0x00U,        //     Logical Min (0)
        0x25U, 0x01U,        //     Logical Max (1)
        0x95U, 0x10U,        //     Report Count (16)
        0x75U, 0x01U,        //     Report Size (1)
        0x81U, 0x02U,        //     Input (Data, Var, Abs)
        0xB4U,               //     Pop (restores Usage Page 0x01 Generic Desktop)
        0x16U, 0x01U, 0x80U, //     Logical Min (-32767)
        0x26U, 0xFFU, 0x7FU, //     Logical Max (32767)
        0x75U, 0x10U,        //     Report Size (16)
        0x95U, 0x02U,        //     Report Count (2)
        0x09U, 0x30U,        //     Usage (X)
        0x09U, 0x31U,        //     Usage (Y)
        0x81U, 0x06U,        //     Input (Data, Var, Rel)
        0x15U, 0x81U,        //     Logical Min (-127)
        0x25U, 0x7FU,        //     Logical Max (127)
        0x75U, 0x08U,        //     Report Size (8)
        0x95U, 0x01U,        //     Report Count (1)
        0x09U, 0x38U,        //     Usage (Wheel)
        0x81U, 0x06U,        //     Input (Data, Var, Rel)
        0x05U, 0x0CU,        //     Usage Page (Consumer)
        0x0AU, 0x38U, 0x02U, //     Usage (AC Pan)
        0x81U, 0x06U,        //     Input (Data, Var, Rel)
        0xC0U,               //   End Collection
        0xC0U                // End Collection
    };
    {
        Tb376fcOtgHidMouseLayout lay;
        REQUIRE(tb376fc_usb_otg_hid_parse_mouse_report_desc(kGamingMouseDesc, sizeof(kGamingMouseDesc), &lay) == TB376FC_OTG_OK);
        REQUIRE(lay.valid && lay.hasReportId && lay.reportId == 1U);
        REQUIRE(lay.btnBitOff == 8U && lay.btnCount == 8U);
        REQUIRE(lay.xBitOff == 24U && lay.xBits == 16U && lay.xSigned);
        REQUIRE(lay.yBitOff == 40U && lay.yBits == 16U && lay.ySigned);
        REQUIRE(lay.wheelBitOff == 56U && lay.wheelBits == 8U && lay.wheelSigned);
        REQUIRE(lay.minReportBytes == 7U);

        // Native gaming mouse report: rid=1, btn=0x1F, dx=+500 (0x01F4), dy=-500 (0xFE0C), wheel=-3 (0xFD), pan=+2
        const uint8_t pkt[9] = { 0x01U, 0x1FU, 0x00U, 0xF4U, 0x01U, 0x0CU, 0xFEU, 0xFDU, 0x02U };
        Tb376fcOtgMouseSample s = {};
        REQUIRE(tb376fc_usb_otg_hid_decode_mouse_packet(&lay, pkt, sizeof(pkt), &s) == TB376FC_OTG_OK);
        REQUIRE(s.buttons == 0x1FU && s.dx == 500 && s.dy == -500 && s.wheel == -3);

        // Non-mouse Report ID (e.g. battery/DPI report ID 5) on same endpoint MUST be ignored (NOT stuck click!)
        const uint8_t otherRid[9] = { 0x05U, 0xFFU, 0x00U, 0x10U, 0x00U, 0x10U, 0x00U, 0x00U, 0x00U };
        REQUIRE(tb376fc_usb_otg_hid_decode_mouse_packet(&lay, otherRid, sizeof(otherRid), &s) == TB376FC_OTG_ERR_NOT_READY);

        // Truncated packet rejected safely
        REQUIRE(tb376fc_usb_otg_hid_decode_mouse_packet(&lay, pkt, 4U, &s) == TB376FC_OTG_ERR_PROTO);
    }

    // 9C. Logitech-style 12-bit Packed X/Y + Multi-Collection (KBD ID 1 + Mouse ID 2 + Consumer ID 3)
    const uint8_t kLogi12BitComboDesc[] = {
        // App Collection 1: Keyboard (Report ID 1, 64 bits — MUST NOT shift Mouse ID 2 bit offsets!)
        0x05U, 0x01U, 0x09U, 0x06U, 0xA1U, 0x01U,
        0x85U, 0x01U,
        0x05U, 0x07U, 0x19U, 0xE0U, 0x29U, 0xE7U, 0x15U, 0x00U, 0x25U, 0x01U,
        0x75U, 0x01U, 0x95U, 0x08U, 0x81U, 0x02U,
        0x75U, 0x08U, 0x95U, 0x07U, 0x81U, 0x00U,
        0xC0U,
        // App Collection 2: Mouse (Report ID 2: 16 buttons + 12-bit packed signed X/Y + 8-bit Wheel)
        0x05U, 0x01U, 0x09U, 0x02U, 0xA1U, 0x01U,
        0x85U, 0x02U,
        0x09U, 0x01U, 0xA1U, 0x00U,
        0x05U, 0x09U, 0x19U, 0x01U, 0x29U, 0x10U, 0x15U, 0x00U, 0x25U, 0x01U,
        0x95U, 0x10U, 0x75U, 0x01U, 0x81U, 0x02U,
        0x05U, 0x01U, 0x16U, 0x01U, 0xF8U, 0x26U, 0xFFU, 0x07U, // -2047..+2047
        0x75U, 0x0CU, 0x95U, 0x02U, 0x09U, 0x30U, 0x09U, 0x31U, 0x81U, 0x06U,
        0x15U, 0x81U, 0x25U, 0x7FU, 0x75U, 0x08U, 0x95U, 0x01U, 0x09U, 0x38U, 0x81U, 0x06U,
        0xC0U, 0xC0U,
        // App Collection 3: Consumer Control (Report ID 3)
        0x05U, 0x0CU, 0x09U, 0x01U, 0xA1U, 0x01U,
        0x85U, 0x03U, 0x75U, 0x10U, 0x95U, 0x01U, 0x81U, 0x00U,
        0xC0U
    };
    {
        Tb376fcOtgHidMouseLayout lay;
        REQUIRE(tb376fc_usb_otg_hid_parse_mouse_report_desc(kLogi12BitComboDesc, sizeof(kLogi12BitComboDesc), &lay) == TB376FC_OTG_OK);
        REQUIRE(lay.valid && lay.hasReportId && lay.reportId == 2U);
        REQUIRE(lay.btnBitOff == 8U && lay.btnCount == 8U);
        REQUIRE(lay.xBitOff == 24U && lay.xBits == 12U && lay.xSigned);
        REQUIRE(lay.yBitOff == 36U && lay.yBits == 12U && lay.ySigned);
        REQUIRE(lay.wheelBitOff == 48U && lay.wheelBits == 8U && lay.wheelSigned);
        REQUIRE(lay.minReportBytes == 6U);

        // X=+308 (0x134), Y=-1 (0xFFF), wheel=+2 -> byte3=0x34, byte4=(0xF<<4)|0x1=0xF1, byte5=0xFF
        const uint8_t p1[7] = { 0x02U, 0x01U, 0x00U, 0x34U, 0xF1U, 0xFFU, 0x02U };
        Tb376fcOtgMouseSample s = {};
        REQUIRE(tb376fc_usb_otg_hid_decode_mouse_packet(&lay, p1, sizeof(p1), &s) == TB376FC_OTG_OK);
        REQUIRE(s.buttons == 0x01U && s.dx == 308 && s.dy == -1 && s.wheel == 2);

        // X=-2047 (0x801), Y=+2047 (0x7FF), wheel=-2 -> byte3=0x01, byte4=(0xF<<4)|0x8=0xF8, byte5=0x7F
        const uint8_t p2[7] = { 0x02U, 0x02U, 0x00U, 0x01U, 0xF8U, 0x7FU, 0xFEU };
        REQUIRE(tb376fc_usb_otg_hid_decode_mouse_packet(&lay, p2, sizeof(p2), &s) == TB376FC_OTG_OK);
        REQUIRE(s.buttons == 0x02U && s.dx == -2047 && s.dy == 2047 && s.wheel == -2);

        // Keyboard ID 1 & Consumer ID 3 packets cleanly skipped
        const uint8_t kbdPkt[8] = { 0x01U, 0x02U, 0x00U, 0x04U, 0x00U, 0x00U, 0x00U, 0x00U };
        const uint8_t conPkt[3] = { 0x03U, 0xE9U, 0x00U };
        REQUIRE(tb376fc_usb_otg_hid_decode_mouse_packet(&lay, kbdPkt, sizeof(kbdPkt), &s) == TB376FC_OTG_ERR_NOT_READY);
        REQUIRE(tb376fc_usb_otg_hid_decode_mouse_packet(&lay, conPkt, sizeof(conPkt), &s) == TB376FC_OTG_ERR_NOT_READY);
    }

    // 9D. Malformed, Truncated, Keyboard-Only, Absolute Digitizer & Fuzz Descriptors -> Safe Fallback!
    {
        Tb376fcOtgHidMouseLayout lay;
        const uint8_t zeros[32] = {};
        const uint8_t truncItem[10] = { 0x05U, 0x01U, 0x09U, 0x02U, 0xA1U, 0x01U, 0x17U, 0x01U, 0x02U }; // 4B item truncated!
        const uint8_t badLong[10]   = { 0x05U, 0x01U, 0xFEU, 0xFFU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
        const uint8_t badSize[16]   = { 0x05U, 0x01U, 0x09U, 0x02U, 0xA1U, 0x01U, 0x75U, 0xFFU, 0x95U, 0x02U, 0x81U, 0x06U, 0xC0U };
        const uint8_t absTouch[22]  = {
            0x05U, 0x01U, 0x09U, 0x02U, 0xA1U, 0x01U,
            0x09U, 0x30U, 0x09U, 0x31U, 0x15U, 0x00U, 0x26U, 0xFFU, 0x0FU,
            0x75U, 0x10U, 0x95U, 0x02U, 0x81U, 0x02U, // Absolute (bit 2 == 0), NOT Relative!
            0xC0U
        };
        size_t kbdLen = 0U;
        const uint8_t *kbdDesc = tb376fc_usb_otg_hid_get_kbd_descriptor(&kbdLen);
        REQUIRE(tb376fc_usb_otg_hid_parse_mouse_report_desc(nullptr, 0U, &lay) == TB376FC_OTG_ERR_PROTO && !lay.valid);
        REQUIRE(tb376fc_usb_otg_hid_parse_mouse_report_desc(zeros, sizeof(zeros), &lay) == TB376FC_OTG_ERR_PROTO && !lay.valid);
        REQUIRE(tb376fc_usb_otg_hid_parse_mouse_report_desc(truncItem, sizeof(truncItem), &lay) == TB376FC_OTG_ERR_PROTO && !lay.valid);
        REQUIRE(tb376fc_usb_otg_hid_parse_mouse_report_desc(badLong, sizeof(badLong), &lay) == TB376FC_OTG_ERR_PROTO && !lay.valid);
        REQUIRE(tb376fc_usb_otg_hid_parse_mouse_report_desc(badSize, sizeof(badSize), &lay) == TB376FC_OTG_ERR_PROTO && !lay.valid);
        REQUIRE(tb376fc_usb_otg_hid_parse_mouse_report_desc(absTouch, sizeof(absTouch), &lay) == TB376FC_OTG_ERR_PROTO && !lay.valid);
        REQUIRE(tb376fc_usb_otg_hid_parse_mouse_report_desc(kbdDesc, kbdLen, &lay) == TB376FC_OTG_ERR_PROTO && !lay.valid);
        // Boot fallback decode works cleanly when layout.valid == false
        const uint8_t bootPkt[4] = { 0x03U, 0x0CU, 0xFBU, 0x01U };
        Tb376fcOtgMouseSample s = {};
        REQUIRE(tb376fc_usb_otg_hid_decode_mouse_packet(&lay, bootPkt, sizeof(bootPkt), &s) == TB376FC_OTG_OK);
        REQUIRE(s.buttons == 0x03U && s.dx == 12 && s.dy == -5 && s.wheel == 1);
    }

    // 9E. B2 Burst Coalescing, Signed Saturation & Immediate Button-Change Flush!
    {
        Tb376fcOtgUsbDevice dev;
        std::memset(&dev, 0, sizeof(dev));

        // 1. 4 pure motion/scroll packets coalesce into 1 summed report
        const Tb376fcOtgMouseSample motionBurst[4] = {
            { 0U,  10, -5,  0 },
            { 0U,  12, -3,  0 },
            { 0U,   8,  2,  1 },
            { 0U,   5,  0,  1 }
        };
        Tb376fcOtgMouseSample out[4] = {};
        uint32_t outCnt = tb376fc_usb_otg_hid_coalesce_mouse_samples(&dev, false, motionBurst, 4U, out, 4U);
        REQUIRE(outCnt == 1U && out[0].buttons == 0U && out[0].dx == 35 && out[0].dy == -6 && out[0].wheel == 2);

        // 2. Signed saturation clamp [-32767..+32767] and [-127..+127] (0 wraparound / UB!)
        const Tb376fcOtgMouseSample satPos[2] = { { 0U, 25000, -25000, 100 }, { 0U, 25000, -25000, 100 } };
        outCnt = tb376fc_usb_otg_hid_coalesce_mouse_samples(&dev, false, satPos, 2U, out, 4U);
        REQUIRE(outCnt == 1U && out[0].dx == 32767 && out[0].dy == -32767 && out[0].wheel == 127);

        const Tb376fcOtgMouseSample satNeg[2] = { { 0U, -20000, 20000, -100 }, { 0U, -20000, 20000, -100 } };
        outCnt = tb376fc_usb_otg_hid_coalesce_mouse_samples(&dev, false, satNeg, 2U, out, 4U);
        REQUIRE(outCnt == 1U && out[0].dx == -32767 && out[0].dy == 32767 && out[0].wheel == -127);

        // 3. Move -> Button Down -> Drag -> Button Up in ONE burst:
        //    Pre-click motion flushed BEFORE click; rapid down+up NEVER lost or merged!
        const Tb376fcOtgMouseSample clickBurst[4] = {
            { 0U,  10,  2, 0 },
            { 1U,   1,  0, 0 },
            { 1U,  20, -5, 0 },
            { 0U,   0,  0, 0 }
        };
        outCnt = tb376fc_usb_otg_hid_coalesce_mouse_samples(&dev, false, clickBurst, 4U, out, 4U);
        REQUIRE(outCnt == 4U);
        REQUIRE(out[0].buttons == 0U && out[0].dx == 10 && out[0].dy ==  2);
        REQUIRE(out[1].buttons == 1U && out[1].dx ==  1 && out[1].dy ==  0);
        REQUIRE(out[2].buttons == 1U && out[2].dx == 20 && out[2].dy == -5);
        REQUIRE(out[3].buttons == 0U && out[3].dx ==  0 && out[3].dy ==  0);

        // 4. Pure idle duplicates suppressed cleanly
        const Tb376fcOtgMouseSample idleBurst[3] = { { 0U, 0, 0, 0 }, { 0U, 0, 0, 0 }, { 0U, 0, 0, 0 } };
        outCnt = tb376fc_usb_otg_hid_coalesce_mouse_samples(&dev, false, idleBurst, 3U, out, 4U);
        REQUIRE(outCnt == 0U);
    }

    // 9F. End-to-End xHCI Enumeration of Non-Boot Gaming Mouse (03/00/00), Composite Non-Boot Mouse + Boot KBD,
    //     SET_PROTOCOL(0) STALL Status Tracking (dev->hidBootProtoOk), and 4-TRB Burst Drain + Async Stashing!
    {
        struct SimDpuHidMouseHw {
            uint8_t *dmaVirt = nullptr;
            uint64_t dmaPhys = 0ULL;
            uint32_t dmaSize = 0U;

            uint32_t gsnpsid       = TB376FC_OTG_DWC3_GSNPSID_3110;
            uint32_t gctl          = (TB376FC_OTG_DWC3_PRTCAP_DEVICE << TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT);
            uint32_t gsts          = TB376FC_OTG_DWC3_CURMOD_DEVICE;
            uint32_t guctl1        = 0x00000020U;
            uint32_t gusb2phycfg0  = TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY;
            uint32_t gusb3pipectl0 = TB376FC_OTG_DWC3_GUSB3PIPE_SUSPHY;
            uint32_t hsPhyCtrl     = TB376FC_OTG_QSCRATCH_HS_SW_SESSVLD | TB376FC_OTG_QSCRATCH_HS_VBUS_VALID;
            uint32_t ssPhyCtrl     = TB376FC_OTG_QSCRATCH_SS_LANE0_PWR;

            uint32_t capLen = 0x20U, hciVer = 0x0110U, dbOff = 0x2000U, rtsOff = 0x1000U;
            uint32_t maxSlots = 8U, maxPorts = 3U;
            uint32_t usbcmd = 0U, usbsts = TB376FC_XHCI_STS_HCH, configReg = 0U, iman = 0U;
            uint64_t crcr = 0ULL, dcbaap = 0ULL, erstba = 0ULL, erdp = 0ULL;
            uint32_t portsc[3] = {
                // Port 1: Non-Boot Gaming Mouse (03/00/00) with Report Descriptor
                TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP | (TB376FC_XHCI_SPEED_FS << TB376FC_XHCI_PORTSC_SPEED_SHIFT),
                // Port 2: Boot Mouse (03/01/02) whose GET_DESC(0x22) returns empty AND SET_PROTOCOL(0) STALLs!
                TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP | (TB376FC_XHCI_SPEED_LS << TB376FC_XHCI_PORTSC_SPEED_SHIFT),
                // Port 3: Composite Gaming Mouse (IF0=03/00/00 Non-Boot Mouse, IF1=03/01/01 Boot KBD)
                TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP | (TB376FC_XHCI_SPEED_FS << TB376FC_XHCI_PORTSC_SPEED_SHIFT)
            };

            uint32_t cmdDeq = 0U; uint8_t cmdCyc = 1U;
            uint32_t evtEnq = 0U; uint8_t evtCyc = 1U;
            uint8_t nextSlot = 1U;
            uint8_t slotPort[9] = {};
            uint32_t epDeq[9][32] = {};
            uint8_t epCyc[9][32] = {};
            bool epHalted[9][32] = {};

            const uint8_t *gamingRepDesc = nullptr;
            size_t gamingRepDescLen = 0U;
            const uint8_t *logiRepDesc = nullptr;
            size_t logiRepDescLen = 0U;

            uint32_t setBootProtoCount[4] = {};
            uint32_t clearHaltCount = 0U;
            struct ArmedTrb { uint64_t trbPa; uint64_t bufPa; uint32_t len; };
            std::vector<ArmedTrb> armedQueue[9][32];

            uint8_t *paToVa(uint64_t pa) const {
                if (pa < dmaPhys || pa >= dmaPhys + dmaSize) return nullptr;
                return dmaVirt + static_cast<size_t>(pa - dmaPhys);
            }
            void postEvent(uint64_t param, uint32_t status, uint32_t ctrl) {
                uint8_t *erst = paToVa(erstba);
                const uint64_t evtBase = static_cast<uint64_t>(rdLe32(erst)) | (static_cast<uint64_t>(rdLe32(erst + 4U)) << 32U);
                uint8_t *e = paToVa(evtBase + static_cast<uint64_t>(evtEnq) * 16ULL);
                wrLe32(e + 0U, static_cast<uint32_t>(param & 0xffffffffULL));
                wrLe32(e + 4U, static_cast<uint32_t>(param >> 32U));
                wrLe32(e + 8U, status);
                wrLe32(e + 12U, (ctrl & ~1U) | (evtCyc & 1U));
                evtEnq += 1U;
                if (evtEnq >= TB376FC_XHCI_EVT_RING_TRBS) { evtEnq = 0U; evtCyc ^= 1U; }
            }
            uint64_t epRingBase(uint8_t sid, uint8_t dci) const {
                uint8_t *dcbaa = paToVa(dcbaap);
                const uint64_t devPa = static_cast<uint64_t>(rdLe32(dcbaa + sid * 8U)) | (static_cast<uint64_t>(rdLe32(dcbaa + sid * 8U + 4U)) << 32U);
                uint8_t *epCtx = paToVa(devPa + static_cast<uint64_t>(dci) * 32ULL);
                return (static_cast<uint64_t>(rdLe32(epCtx + 8U)) | (static_cast<uint64_t>(rdLe32(epCtx + 12U)) << 32U)) & ~UINT64_C(0xf);
            }
            bool injectMousePkt(uint8_t sid, uint8_t dci, const uint8_t *pkt, uint32_t len, uint8_t cc = TB376FC_XHCI_CC_SUCCESS) {
                auto &q = armedQueue[sid][dci];
                if (q.empty()) return false;
                const ArmedTrb trb = q.front();
                q.erase(q.begin());
                uint8_t *dst = paToVa(trb.bufPa);
                REQUIRE(dst != nullptr);
                uint32_t n = (len < trb.len) ? len : trb.len;
                if (pkt && n > 0U) std::memcpy(dst, pkt, n);
                const uint32_t res = (cc == TB376FC_XHCI_CC_SUCCESS || cc == TB376FC_XHCI_CC_SHORT_PACKET) ? (trb.len - n) : trb.len;
                postEvent(trb.trbPa, (static_cast<uint32_t>(cc) << 24U) | res,
                          (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (static_cast<uint32_t>(dci) << 16U) | (static_cast<uint32_t>(sid) << 24U));
                if (cc == TB376FC_XHCI_CC_STALL) {
                    epHalted[sid][dci] = true;
                    q.clear();
                }
                return true;
            }
            void handleCmdDoorbell() {
                const uint64_t base = crcr & ~UINT64_C(0x3f);
                for (;;) {
                    uint8_t *trb = paToVa(base + static_cast<uint64_t>(cmdDeq) * 16ULL);
                    const uint32_t ctrl = rdLe32(trb + 12U);
                    if ((ctrl & 1U) != (cmdCyc & 1U)) break;
                    const uint32_t type = (ctrl >> 10U) & 0x3fU;
                    if (type == TB376FC_XHCI_TRB_LINK) { cmdDeq = 0U; if (ctrl & 2U) cmdCyc ^= 1U; continue; }
                    const uint64_t param = static_cast<uint64_t>(rdLe32(trb)) | (static_cast<uint64_t>(rdLe32(trb + 4U)) << 32U);
                    cmdDeq += 1U;
                    uint8_t sid = static_cast<uint8_t>((ctrl >> 24U) & 0xffU);
                    const uint8_t dci = static_cast<uint8_t>((ctrl >> 16U) & 0x1fU);
                    if (type == TB376FC_XHCI_TRB_ENABLE_SLOT) {
                        sid = nextSlot++;
                    } else if (type == TB376FC_XHCI_TRB_ADDRESS_DEVICE) {
                        uint8_t *inCtx = paToVa(param);
                        slotPort[sid] = static_cast<uint8_t>((rdLe32(inCtx + 32U + 4U) >> 16U) & 0xffU);
                        uint8_t *dcbaa = paToVa(dcbaap);
                        const uint64_t devPa = static_cast<uint64_t>(rdLe32(dcbaa + sid * 8U)) | (static_cast<uint64_t>(rdLe32(dcbaa + sid * 8U + 4U)) << 32U);
                        uint8_t *devCtx = paToVa(devPa);
                        std::memcpy(devCtx, inCtx + 32U, 64U);
                        epDeq[sid][1] = 0U; epCyc[sid][1] = 1U; epHalted[sid][1] = false;
                    } else if (type == TB376FC_XHCI_TRB_CONFIG_EP) {
                        uint8_t *inCtx = paToVa(param);
                        const uint32_t addFlags = rdLe32(inCtx + 4U);
                        uint8_t *dcbaa = paToVa(dcbaap);
                        const uint64_t devPa = static_cast<uint64_t>(rdLe32(dcbaa + sid * 8U)) | (static_cast<uint64_t>(rdLe32(dcbaa + sid * 8U + 4U)) << 32U);
                        uint8_t *devCtx = paToVa(devPa);
                        for (uint32_t i = 2U; i < 32U; ++i) {
                            if (addFlags & (1U << i)) {
                                std::memcpy(devCtx + i * 32U, inCtx + (i + 1U) * 32U, 32U);
                                epDeq[sid][i] = 0U; epCyc[sid][i] = 1U; epHalted[sid][i] = false;
                            }
                        }
                    } else if (type == TB376FC_XHCI_TRB_RESET_EP) {
                        epHalted[sid][dci] = false;
                    } else if (type == TB376FC_XHCI_TRB_SET_TR_DEQ) {
                        const uint64_t rbase = epRingBase(sid, dci);
                        const uint64_t ptr = param & ~UINT64_C(0xf);
                        if (ptr >= rbase) epDeq[sid][dci] = static_cast<uint32_t>((ptr - rbase) / 16ULL);
                        epCyc[sid][dci] = static_cast<uint8_t>(param & 1U);
                    }
                    postEvent(0ULL, (TB376FC_XHCI_CC_SUCCESS << 24U),
                              (TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U) | (static_cast<uint32_t>(sid) << 24U));
                }
            }
            void handleEpDoorbell(uint8_t sid, uint8_t dci) {
                const uint64_t base = epRingBase(sid, dci);
                uint8_t setup[8] = {};
                uint64_t dataPa = 0ULL; uint32_t dataLen = 0U;
                for (;;) {
                    const uint64_t curPa = base + static_cast<uint64_t>(epDeq[sid][dci]) * 16ULL;
                    uint8_t *trb = paToVa(curPa);
                    const uint32_t ctrl = rdLe32(trb + 12U);
                    if ((ctrl & 1U) != (epCyc[sid][dci] & 1U)) break;
                    const uint32_t type = (ctrl >> 10U) & 0x3fU;
                    if (type == TB376FC_XHCI_TRB_LINK) { epDeq[sid][dci] = 0U; if (ctrl & 2U) epCyc[sid][dci] ^= 1U; continue; }
                    const uint64_t param = static_cast<uint64_t>(rdLe32(trb)) | (static_cast<uint64_t>(rdLe32(trb + 4U)) << 32U);
                    const uint32_t status = rdLe32(trb + 8U);
                    epDeq[sid][dci] += 1U;
                    if (dci == 1U) {
                        if (type == TB376FC_XHCI_TRB_SETUP_STAGE) {
                            std::memcpy(setup, trb, 8U); dataPa = 0ULL; dataLen = 0U;
                        } else if (type == TB376FC_XHCI_TRB_DATA_STAGE) {
                            dataPa = param; dataLen = status & 0x1ffffU;
                        } else if (type == TB376FC_XHCI_TRB_STATUS_STAGE) {
                            const uint8_t reqType = setup[0], req = setup[1];
                            const uint16_t wVal = rdLe16(setup + 2U), wIdx = rdLe16(setup + 4U);
                            const uint8_t port = slotPort[sid];
                            uint8_t *dst = (dataLen > 0U) ? paToVa(dataPa) : nullptr;
                            uint32_t actual = 0U;

                            if (reqType == 0x21U && req == 0x0bU && wVal == 0U) {
                                if (port <= 3U) setBootProtoCount[port] += 1U;
                                if (port == 2U) {
                                    // Port 2 Boot Mouse STALLs SET_PROTOCOL(0)!
                                    epHalted[sid][1] = true;
                                    postEvent(curPa, (TB376FC_XHCI_CC_STALL << 24U),
                                              (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (1U << 16U) | (static_cast<uint32_t>(sid) << 24U));
                                    break;
                                }
                            } else if (reqType == 0x02U && req == 0x01U && wVal == 0U) {
                                clearHaltCount += 1U;
                            } else if (reqType == 0x80U && req == 0x06U && (wVal >> 8U) == TB376FC_USB_DESC_DEVICE && dst) {
                                const uint8_t d1[18] = {18,1,0,2,0,0,0,64,0x32,0x15,0x8A,0x00,0,1,0,0,0,1}; // Gaming mouse
                                const uint8_t d2[18] = {18,1,0x10,1,0,0,0,8,0x6D,0x04,0x77,0xC0,0,1,0,0,0,1}; // Legacy boot mouse
                                const uint8_t d3[18] = {18,1,0,2,0,0,0,64,0x6D,0x04,0x48,0xC5,0,1,0,0,0,1}; // Combo dongle
                                const uint8_t *src = (port == 1U) ? d1 : (port == 2U) ? d2 : d3;
                                actual = (dataLen < 18U) ? dataLen : 18U;
                                std::memcpy(dst, src, actual);
                            } else if (reqType == 0x80U && req == 0x06U && (wVal >> 8U) == TB376FC_USB_DESC_CONFIG && dst) {
                                // Port 1: Non-Boot Gaming Mouse (03/00/00, EP 0x81 MPS=16, wDescLen=sizeof(kGamingMouseDesc))
                                const uint8_t cfg1[34] = {
                                    9,2,34,0,1,1,0,0xA0,50,
                                    9,4,0,0,1,0x03,0x00,0x00,0,
                                    9,0x21,0x11,0x01,0,1,0x22,static_cast<uint8_t>(gamingRepDescLen),0,
                                    7,5,0x81,0x03,16,0,1
                                };
                                // Port 2: Boot Mouse (03/01/02, EP 0x81 MPS=8)
                                const uint8_t cfg2[34] = {
                                    9,2,34,0,1,1,0,0xA0,50,
                                    9,4,0,0,1,0x03,0x01,0x02,0,
                                    9,0x21,0x11,0x01,0,1,0x22,52,0,
                                    7,5,0x81,0x03,8,0,10
                                };
                                // Port 3: Composite IF0=Non-Boot Mouse (03/00/00 EP 0x81) + IF1=Boot KBD (03/01/01 EP 0x82)
                                const uint8_t cfg3[59] = {
                                    9,2,59,0,2,1,0,0xA0,50,
                                    9,4,0,0,1,0x03,0x00,0x00,0,
                                    9,0x21,0x11,0x01,0,1,0x22,static_cast<uint8_t>(logiRepDescLen),0,
                                    7,5,0x81,0x03,16,0,1,
                                    9,4,1,0,1,0x03,0x01,0x01,0,
                                    9,0x21,0x11,0x01,0,1,0x22,63,0,
                                    7,5,0x82,0x03,8,0,10
                                };
                                const uint8_t *src = (port == 1U) ? cfg1 : (port == 2U) ? cfg2 : cfg3;
                                const uint32_t slen = (port == 3U) ? 59U : 34U;
                                actual = (dataLen < slen) ? dataLen : slen;
                                std::memcpy(dst, src, actual);
                            } else if (reqType == 0x81U && req == 0x06U && (wVal >> 8U) == TB376FC_USB_DESC_HID_REPORT && dst) {
                                if (port == 1U && wIdx == 0U) {
                                    actual = (dataLen < gamingRepDescLen) ? dataLen : static_cast<uint32_t>(gamingRepDescLen);
                                    std::memcpy(dst, gamingRepDesc, actual);
                                } else if (port == 3U && wIdx == 0U) {
                                    actual = (dataLen < logiRepDescLen) ? dataLen : static_cast<uint32_t>(logiRepDescLen);
                                    std::memcpy(dst, logiRepDesc, actual);
                                }
                            }
                            const uint32_t res = (dataLen >= actual) ? (dataLen - actual) : 0U;
                            postEvent(curPa, (TB376FC_XHCI_CC_SUCCESS << 24U) | res,
                                      (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (1U << 16U) | (static_cast<uint32_t>(sid) << 24U));
                        }
                    } else if (type == TB376FC_XHCI_TRB_NORMAL) {
                        armedQueue[sid][dci].push_back({ curPa, param, status & 0x1ffffU });
                    }
                }
            }
        };

        std::vector<uint8_t> dma(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
        SimDpuHidMouseHw hw;
        hw.dmaVirt          = dma.data();
        hw.dmaPhys          = 0x80000000ULL;
        hw.dmaSize          = TB376FC_XHCI_DMA_ARENA_BYTES;
        hw.gamingRepDesc    = kGamingMouseDesc;
        hw.gamingRepDescLen = sizeof(kGamingMouseDesc);
        hw.logiRepDesc      = kLogi12BitComboDesc;
        hw.logiRepDescLen   = sizeof(kLogi12BitComboDesc);

        auto mRd = [](void *raw, uint64_t pa, uint32_t *out) -> int {
            auto *h = static_cast<SimDpuHidMouseHw *>(raw);
            if (pa == TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA) { *out = h->hsPhyCtrl; return 0; }
            if (pa == TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA) { *out = h->ssPhyCtrl; return 0; }
            const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
            if (off == TB376FC_OTG_DWC3_GSNPSID)       { *out = h->gsnpsid; return 0; }
            if (off == TB376FC_OTG_DWC3_GCTL)          { *out = h->gctl; return 0; }
            if (off == TB376FC_OTG_DWC3_GSTS)          { *out = h->gsts; return 0; }
            if (off == TB376FC_OTG_DWC3_GUCTL1)        { *out = h->guctl1; return 0; }
            if (off == TB376FC_OTG_DWC3_GUSB2PHYCFG0)  { *out = h->gusb2phycfg0; return 0; }
            if (off == TB376FC_OTG_DWC3_GUSB3PIPECTL0) { *out = h->gusb3pipectl0; return 0; }
            if (off == TB376FC_XHCI_CAP_CAPLENGTH_VER) { *out = h->capLen | (h->hciVer << 16U); return 0; }
            if (off == TB376FC_XHCI_CAP_HCSPARAMS1)    { *out = h->maxSlots | (3U << 8U) | (h->maxPorts << 24U); return 0; }
            if (off == TB376FC_XHCI_CAP_HCCPARAMS1)    { *out = 1U; return 0; }
            if (off == TB376FC_XHCI_CAP_DBOFF)         { *out = h->dbOff; return 0; }
            if (off == TB376FC_XHCI_CAP_RTSOFF)        { *out = h->rtsOff; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_USBCMD)   { *out = h->usbcmd; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_USBSTS)   { *out = h->usbsts; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_PAGESIZE) { *out = 1U; return 0; }
            for (uint32_t p = 0U; p < 3U; ++p) {
                if (off == h->capLen + TB376FC_XHCI_OP_PORTSC(p)) { *out = h->portsc[p]; return 0; }
            }
            *out = 0U; return 0;
        };
        auto mWr = [](void *raw, uint64_t pa, uint32_t val) -> int {
            auto *h = static_cast<SimDpuHidMouseHw *>(raw);
            if (pa == TB376FC_OTG_QSCRATCH_HS_PHY_CTRL_PA) { h->hsPhyCtrl = val; return 0; }
            if (pa == TB376FC_OTG_QSCRATCH_SS_PHY_CTRL_PA) { h->ssPhyCtrl = val; return 0; }
            const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
            if (off == TB376FC_OTG_DWC3_GCTL) {
                h->gctl = val;
                const uint32_t cap = (val & TB376FC_OTG_DWC3_GCTL_PRTCAP_MASK) >> TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT;
                h->gsts = (cap == TB376FC_OTG_DWC3_PRTCAP_HOST) ? TB376FC_OTG_DWC3_CURMOD_HOST : TB376FC_OTG_DWC3_CURMOD_DEVICE;
                return 0;
            }
            if (off == TB376FC_OTG_DWC3_GUCTL1)        { h->guctl1 = val; return 0; }
            if (off == TB376FC_OTG_DWC3_GUSB2PHYCFG0)  { h->gusb2phycfg0 = val; return 0; }
            if (off == TB376FC_OTG_DWC3_GUSB3PIPECTL0) { h->gusb3pipectl0 = val; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_USBCMD) {
                h->usbcmd = val & ~TB376FC_XHCI_CMD_HCRST;
                h->usbsts = (val & TB376FC_XHCI_CMD_RS) ? 0U : TB376FC_XHCI_STS_HCH;
                return 0;
            }
            if (off == h->capLen + TB376FC_XHCI_OP_CRCR_LO)   { h->crcr = (h->crcr & ~0xffffffffULL) | val; h->cmdDeq = 0U; h->cmdCyc = 1U; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_CRCR_HI)   { h->crcr = (h->crcr & 0xffffffffULL) | (static_cast<uint64_t>(val) << 32U); return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_DCBAAP_LO) { h->dcbaap = (h->dcbaap & ~0xffffffffULL) | val; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_DCBAAP_HI) { h->dcbaap = (h->dcbaap & 0xffffffffULL) | (static_cast<uint64_t>(val) << 32U); return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_CONFIG)    { h->configReg = val; return 0; }
            if (off == h->rtsOff + TB376FC_XHCI_RT_ERSTBA_LO(0)) { h->erstba = (h->erstba & ~0xffffffffULL) | val; return 0; }
            if (off == h->rtsOff + TB376FC_XHCI_RT_ERSTBA_HI(0)) { h->erstba = (h->erstba & 0xffffffffULL) | (static_cast<uint64_t>(val) << 32U); return 0; }
            if (off == h->rtsOff + TB376FC_XHCI_RT_ERDP_LO(0))   { h->erdp = (h->erdp & ~0xffffffffULL) | val; return 0; }
            if (off == h->rtsOff + TB376FC_XHCI_RT_ERDP_HI(0))   { h->erdp = (h->erdp & 0xffffffffULL) | (static_cast<uint64_t>(val) << 32U); return 0; }
            if (off == h->rtsOff + TB376FC_XHCI_RT_IMAN(0))      { h->iman = val; return 0; }
            for (uint32_t p = 0U; p < 3U; ++p) {
                if (off == h->capLen + TB376FC_XHCI_OP_PORTSC(p)) {
                    if (val & TB376FC_XHCI_PORTSC_PR) {
                        h->portsc[p] = (h->portsc[p] & ~TB376FC_XHCI_PORTSC_PR) | TB376FC_XHCI_PORTSC_PED | TB376FC_XHCI_PORTSC_PRC;
                    } else {
                        h->portsc[p] &= ~(val & TB376FC_XHCI_PORTSC_W1C_MASK);
                    }
                    return 0;
                }
            }
            if (off == h->dbOff) { h->handleCmdDoorbell(); return 0; }
            if (off > h->dbOff && off < h->dbOff + 40U) {
                const uint8_t sid = static_cast<uint8_t>((off - h->dbOff) / 4U);
                h->handleEpDoorbell(sid, static_cast<uint8_t>(val & 0x1fU));
                return 0;
            }
            return 0;
        };

        Tb376fcOtgBootConfig bcfg = { false, false, true, true, 1000U };
        Tb376fcOtgController ctrl;
        tb376fc_usb_otg_controller_init(&ctrl, &bcfg);
        Tb376fcOtgSpmiSnapshot rdSnap = {};
        rdSnap.valid = true; rdSnap.attached = true; rdSnap.role = TB376FC_OTG_ROLE_SOURCE_DFP; rdSnap.polarity = TB376FC_OTG_CC_CC1;
        tb376fc_usb_otg_eval_drd_policy(&ctrl, &rdSnap, nullptr, nullptr);
        Tb376fcOtgMmioOps ops = { &hw, mRd, mWr, nullptr, nullptr, nullptr };
        Tb376fcOtgDmaArena arena = { dma.data(), 0x80000000ULL, TB376FC_XHCI_DMA_ARENA_BYTES };
        REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &ops, &arena) == TB376FC_OTG_OK);
        REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_OK);
        REQUIRE(ctrl.enumDeviceCount == 3U);

        // Port 1: Non-Boot Gaming Mouse (03/00/00) promoted to HID_MOUSE with valid layout & ZERO SET_PROTOCOL(0)!
        REQUIRE(ctrl.devices[0].kind == TB376FC_OTG_DEV_KIND_HID_MOUSE);
        REQUIRE(ctrl.devices[0].hidMouseLayout.valid && ctrl.devices[0].hidMouseLayout.reportId == 1U);
        REQUIRE(ctrl.devices[0].hidMouseLayout.xBits == 16U && hw.setBootProtoCount[1] == 0U);

        // Port 2: Boot Mouse whose GET_DESC(0x22) was empty & SET_PROTOCOL(0) STALLed -> hidBootProtoOk == false!
        REQUIRE(ctrl.devices[1].kind == TB376FC_OTG_DEV_KIND_HID_MOUSE);
        REQUIRE(!ctrl.devices[1].hidMouseLayout.valid && !ctrl.devices[1].hidBootProtoOk && hw.setBootProtoCount[2] == 1U);

        // Port 3: Composite IF0=Non-Boot Logitech 12-bit Mouse + IF1=Boot KBD -> primary KBD (bootProtoOk=true), secondary MOUSE!
        REQUIRE(ctrl.devices[2].kind == TB376FC_OTG_DEV_KIND_HID_KBD && ctrl.devices[2].hidBootProtoOk);
        REQUIRE(ctrl.devices[2].hid2Kind == TB376FC_OTG_DEV_KIND_HID_MOUSE && ctrl.devices[2].hid2IfaceNum == 0U);
        REQUIRE(ctrl.devices[2].hid2MouseLayout.valid && ctrl.devices[2].hid2MouseLayout.xBits == 12U);

        // 4-TRB Burst Drain on Port 1 Gaming Mouse:
        // First call arms 4 TRBs and returns NOT_READY
        Tb376fcOtgMouseSample burstOut[4] = {};
        uint32_t burstCnt = 0U;
        const uint8_t dci1 = epAddrToDciHost(ctrl.devices[0].hidIntInEp);
        REQUIRE(tb376fc_usb_otg_xhci_poll_hid_mouse_burst(&ctrl, &ops, 0U, false, burstOut, 4U, &burstCnt) == TB376FC_OTG_ERR_NOT_READY);
        REQUIRE(ctrl.devices[0].hidMouseArmedCount == 4U && hw.armedQueue[ctrl.devices[0].slotId][dci1].size() == 4U);

        // Inject 4 rapid 1000 Hz packets: [move(+200,-100), battery RID=5 (ignored!), move(+150,+40,wh=+2), leftClick(btn=1,+5,0)]
        const uint8_t gPkt0[9] = { 0x01U, 0x00U, 0x00U, 0xC8U, 0x00U, 0x9CU, 0xFFU, 0x00U, 0x00U }; // +200, -100
        const uint8_t gPkt1[9] = { 0x05U, 0xFFU, 0xFFU, 0x10U, 0x00U, 0x10U, 0x00U, 0x00U, 0x00U }; // RID 5 ignored
        const uint8_t gPkt2[9] = { 0x01U, 0x00U, 0x00U, 0x96U, 0x00U, 0x28U, 0x00U, 0x02U, 0x00U }; // +150, +40, wh=+2
        const uint8_t gPkt3[9] = { 0x01U, 0x01U, 0x00U, 0x05U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U }; // btn=1, +5, 0
        REQUIRE(hw.injectMousePkt(ctrl.devices[0].slotId, dci1, gPkt0, sizeof(gPkt0)));
        REQUIRE(hw.injectMousePkt(ctrl.devices[0].slotId, dci1, gPkt1, sizeof(gPkt1)));
        REQUIRE(hw.injectMousePkt(ctrl.devices[0].slotId, dci1, gPkt2, sizeof(gPkt2)));
        REQUIRE(hw.injectMousePkt(ctrl.devices[0].slotId, dci1, gPkt3, sizeof(gPkt3)));

        REQUIRE(tb376fc_usb_otg_xhci_poll_hid_mouse_burst(&ctrl, &ops, 0U, false, burstOut, 4U, &burstCnt) == TB376FC_OTG_OK);
        REQUIRE(burstCnt == 2U);
        REQUIRE(burstOut[0].buttons == 0U && burstOut[0].dx == 350 && burstOut[0].dy == -60 && burstOut[0].wheel == 2);
        REQUIRE(burstOut[1].buttons == 1U && burstOut[1].dx == 5   && burstOut[1].dy == 0   && burstOut[1].wheel == 0);
        // All 4 TRBs immediately re-armed for next 4 ms slice!
        REQUIRE(ctrl.devices[0].hidMouseArmedCount == 4U && hw.armedQueue[ctrl.devices[0].slotId][dci1].size() == 4U);

        // Async event-ring stashing: mouse packet arrives BEFORE an unrelated xhci_noop command ->
        // pollEventRingMatch stashes it into hidMouseReady* FIFO instead of dropping it!
        const uint8_t gPktRelease[9] = { 0x01U, 0x00U, 0x00U, 0xF6U, 0xFFU, 0x0AU, 0x00U, 0x00U, 0x00U }; // btn=0, -10, +10
        REQUIRE(hw.injectMousePkt(ctrl.devices[0].slotId, dci1, gPktRelease, sizeof(gPktRelease)));
        REQUIRE(tb376fc_usb_otg_xhci_noop(&ctrl, &ops) == TB376FC_OTG_OK);
        REQUIRE(ctrl.devices[0].hidMouseReadyCount == 1U);
        REQUIRE(tb376fc_usb_otg_xhci_poll_hid_mouse_burst(&ctrl, &ops, 0U, false, burstOut, 4U, &burstCnt) == TB376FC_OTG_OK);
        REQUIRE(burstCnt == 1U && burstOut[0].buttons == 0U && burstOut[0].dx == -10 && burstOut[0].dy == 10);
        REQUIRE(ctrl.devices[0].hidMouseReadyCount == 0U && ctrl.devices[0].hidMouseArmedCount == 4U);

        // STALL recovery during burst polling: resets EP, issues CLEAR_HALT, and re-arms all 4 TRBs cleanly!
        const uint32_t clrBefore = hw.clearHaltCount;
        REQUIRE(hw.injectMousePkt(ctrl.devices[0].slotId, dci1, nullptr, 0U, TB376FC_XHCI_CC_STALL));
        REQUIRE(tb376fc_usb_otg_xhci_poll_hid_mouse_burst(&ctrl, &ops, 0U, false, burstOut, 4U, &burstCnt) == TB376FC_OTG_ERR_NOT_READY);
        REQUIRE(hw.clearHaltCount == clrBefore + 1U);
        REQUIRE(ctrl.devices[0].hidMouseArmedCount == 4U && hw.armedQueue[ctrl.devices[0].slotId][dci1].size() == 4U);

        // Composite secondary 12-bit Logitech mouse burst drain on Port 3!
        const uint8_t dci3m = epAddrToDciHost(ctrl.devices[2].hid2IntInEp);
        REQUIRE(tb376fc_usb_otg_xhci_poll_hid_mouse_burst(&ctrl, &ops, 2U, true, burstOut, 4U, &burstCnt) == TB376FC_OTG_ERR_NOT_READY);
        const uint8_t logiMove[7] = { 0x02U, 0x01U, 0x00U, 0x34U, 0xF1U, 0xFFU, 0x01U }; // btn=1, +308, -1, wh=+1
        REQUIRE(hw.injectMousePkt(ctrl.devices[2].slotId, dci3m, logiMove, sizeof(logiMove)));
        REQUIRE(tb376fc_usb_otg_xhci_poll_hid_mouse_burst(&ctrl, &ops, 2U, true, burstOut, 4U, &burstCnt) == TB376FC_OTG_OK);
        REQUIRE(burstCnt == 1U && burstOut[0].buttons == 1U && burstOut[0].dx == 308 && burstOut[0].dy == -1 && burstOut[0].wheel == 1);

        REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &ops) == TB376FC_OTG_OK);
    }

    std::printf("  [PASS] Suite 9: HID Mouse 250Hz/4ms cadence, 16-bit/12-bit/Non-Boot HID parser, 4-TRB burst coalesce & STALL recovery\n");
}

// ============================================================================
// Suite 10: USB-C Hub & Dock Fixes (Bug 1A PD Pre-DR_SWAP vs PC Safety,
//           Bug 1B Repeater Timeout/RO/Rollback, Bug 1C Single-TT MTT=0,
//           Child T_ATTDB/useSplit8/BSR=1 Retry, MSC TUR/REQ_SENSE/STALL Clear)
// ============================================================================
void testSuite10HubDockFixes() {
    // 10A. Bug 1A: PD-Charging Dock Pre-DR_SWAP Role-Latch vs Real PC Cable Safety Matrix
    {
        Tb376fcOtgBootConfig prodCfg = { true, true, true, true, 1000U }; // usb-dbg=1 usb-ncm=1 otg-host=2
        Tb376fcOtgSpmiSnapshot sdamVbus;
        std::memset(&sdamVbus, 0, sizeof(sdamVbus));
        sdamVbus.valid          = true;
        sdamVbus.hasSchgTypec   = false;
        sdamVbus.hasSdamUsbMode = true;
        sdamVbus.rawSdamUsbMode = 0x02U;
        sdamVbus.attached       = true;
        sdamVbus.vbusPresent    = true;
        sdamVbus.role           = TB376FC_OTG_ROLE_SINK_UFP;
        sdamVbus.polarity       = TB376FC_OTG_CC_CC2;

        Tb376fcOtgDwc3RoSnapshot dwcUnenum;
        std::memset(&dwcUnenum, 0, sizeof(dwcUnenum));
        dwcUnenum.valid             = true;
        dwcUnenum.deviceCtrlRunning = true;
        dwcUnenum.deviceEnumerated  = false;

        Tb376fcOtgDwc3RoSnapshot dwcEnum = dwcUnenum;
        dwcEnum.deviceEnumerated = true;

        Tb376fcOtgUcsiState ucsiPreSwapPd;
        tb376fc_usb_otg_ucsi_init(&ucsiPreSwapPd);
        ucsiPreSwapPd.hasConnectorStatus = true;
        ucsiPreSwapPd.connected          = true;
        ucsiPreSwapPd.role               = TB376FC_OTG_ROLE_SINK_UFP;
        ucsiPreSwapPd.powerRoleSource    = false;
        ucsiPreSwapPd.powerOpMode        = 3U; // USB-PD

        Tb376fcOtgUcsiState ucsiPostSwapPdDock = ucsiPreSwapPd;
        ucsiPostSwapPdDock.role                   = TB376FC_OTG_ROLE_SOURCE_DFP;
        ucsiPostSwapPdDock.partnerSupportsAltMode = true;

        Tb376fcOtgUcsiState ucsiPreSwapAlt;
        tb376fc_usb_otg_ucsi_init(&ucsiPreSwapAlt);
        ucsiPreSwapAlt.hasConnectorStatus     = true;
        ucsiPreSwapAlt.connected              = true;
        ucsiPreSwapAlt.role                   = TB376FC_OTG_ROLE_SINK_UFP;
        ucsiPreSwapAlt.powerRoleSource        = false;
        ucsiPreSwapAlt.powerOpMode            = 1U;
        ucsiPreSwapAlt.partnerSupportsAltMode = true;

        Tb376fcOtgUcsiState ucsiPostSwapAltDock = ucsiPreSwapAlt;
        ucsiPostSwapAltDock.role = TB376FC_OTG_ROLE_SOURCE_DFP;

        Tb376fcOtgUcsiState ucsiNonPdPc;
        tb376fc_usb_otg_ucsi_init(&ucsiNonPdPc);
        ucsiNonPdPc.hasConnectorStatus     = true;
        ucsiNonPdPc.connected              = true;
        ucsiNonPdPc.role                   = TB376FC_OTG_ROLE_SINK_UFP;
        ucsiNonPdPc.powerRoleSource        = false;
        ucsiNonPdPc.powerOpMode            = 1U;
        ucsiNonPdPc.partnerSupportsAltMode = false;

        Tb376fcOtgUcsiState ucsiDetach;
        tb376fc_usb_otg_ucsi_init(&ucsiDetach);
        ucsiDetach.hasConnectorStatus = true;
        ucsiDetach.connected          = false;
        ucsiDetach.role               = TB376FC_OTG_ROLE_NONE;

        // (1) Coldplug PD-charging dock at boot with 2 polls of pre-DR_SWAP SINK_UFP -> DR_SWAP -> SOURCE_DFP!
        {
            Tb376fcOtgController c;
            tb376fc_usb_otg_controller_init(&c, &prodCfg);
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, nullptr, &dwcUnenum); // pre-UCSI
            REQUIRE(!c.everSawSinkUfp && c.deviceModeLocked && !c.hostSwapAuthorized);
            // Poll 1 & 2: transient pre-DR_SWAP SINK_UFP (PD, !dwc3DevEnumerated) -> stays locked, does NOT poison!
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPreSwapPd, &dwcUnenum);
            REQUIRE(!c.everSawSinkUfp && c.deviceModeLocked && !c.hostSwapAuthorized && c.pdPreSwapSinkPolls == 1U);
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPreSwapPd, &dwcUnenum);
            REQUIRE(!c.everSawSinkUfp && c.deviceModeLocked && !c.hostSwapAuthorized && c.pdPreSwapSinkPolls == 2U);
            // Poll 3: DR_SWAP completes -> SOURCE_DFP -> unlocks Host cleanly!
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPostSwapPdDock, &dwcUnenum);
            REQUIRE(!c.everSawSinkUfp && c.pdPreSwapSinkPolls == 0U);
            REQUIRE(c.resolvedRole == TB376FC_OTG_ROLE_SOURCE_DFP && !c.deviceModeLocked && c.hostSwapAuthorized);
        }

        // (2) Coldplug AltMode-only dock pre-DR_SWAP -> DR_SWAP -> SOURCE_DFP!
        {
            Tb376fcOtgController c;
            tb376fc_usb_otg_controller_init(&c, &prodCfg);
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPreSwapAlt, &dwcUnenum);
            REQUIRE(!c.everSawSinkUfp && c.deviceModeLocked && !c.hostSwapAuthorized);
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPostSwapAltDock, &dwcUnenum);
            REQUIRE(!c.deviceModeLocked && c.hostSwapAuthorized);
        }

        // (3) Hot-plug PD-charging dock AFTER real PC cable unplug:
        //     Transient pre-DR_SWAP SINK_UFP MUST NOT wipe sawPcUnplugAfterLatch!
        {
            Tb376fcOtgController c;
            tb376fc_usb_otg_controller_init(&c, &prodCfg);
            // Boot plugged into real host PC (enumerated DWC3!)
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiNonPdPc, &dwcEnum);
            REQUIRE(c.everSawSinkUfp && !c.sawPcUnplugAfterLatch && c.deviceModeLocked);
            // Unplug PC cable (2 conn=0 polls while DWC3 still running)
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiDetach, &dwcUnenum);
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiDetach, &dwcUnenum);
            REQUIRE(c.sawPcUnplugAfterLatch && c.deviceModeLocked);
            // Plug in PD-charging dock: 2 polls of pre-DR_SWAP SINK_UFP MUST preserve sawPcUnplugAfterLatch!
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPreSwapPd, &dwcUnenum);
            REQUIRE(c.sawPcUnplugAfterLatch && c.deviceModeLocked && !c.hostSwapAuthorized);
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPreSwapPd, &dwcUnenum);
            REQUIRE(c.sawPcUnplugAfterLatch && c.deviceModeLocked && !c.hostSwapAuthorized);
            // DR_SWAP completes -> SOURCE_DFP -> authorizes Host!
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPostSwapPdDock, &dwcUnenum);
            REQUIRE(c.sawPcUnplugAfterLatch && !c.deviceModeLocked && c.hostSwapAuthorized);
            // Now unplug dock & plug in real PD PC cable -> IMMEDIATELY exits Host (deviceModeLocked=true) on Poll 1!
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiDetach, &dwcUnenum);
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPreSwapPd, &dwcEnum);
            REQUIRE(c.deviceModeLocked && !c.hostSwapAuthorized && !c.sawPcUnplugAfterLatch);
        }

        // (4) Fast PC -> PD-charging dock swap (1-poll conn=0 -> 1-poll pre-DR_SWAP SINK_UFP -> SOURCE_DFP)!
        {
            Tb376fcOtgController c;
            tb376fc_usb_otg_controller_init(&c, &prodCfg);
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiNonPdPc, &dwcEnum);
            REQUIRE(c.everSawSinkUfp && !c.sawPcUnplugAfterLatch && c.deviceModeLocked);
            // 1-poll detach held by UCSI conn=0 debounce
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiDetach, &dwcUnenum);
            REQUIRE(c.ucsiDetachStreak == 1U && !c.sawPcUnplugAfterLatch);
            // Next poll: PD dock pre-DR_SWAP SINK_UFP (records pdPreSwapAfterDetach, stays locked!)
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPreSwapPd, &dwcUnenum);
            REQUIRE(c.pdPreSwapAfterDetach && c.deviceModeLocked && !c.hostSwapAuthorized);
            // Next poll: DR_SWAP settles to SOURCE_DFP -> promotes sawPcUnplugAfterLatch & authorizes Host!
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPostSwapPdDock, &dwcUnenum);
            REQUIRE(c.sawPcUnplugAfterLatch && !c.pdPreSwapAfterDetach && !c.deviceModeLocked && c.hostSwapAuthorized);
        }

        // (5) CRITICAL PC SAFETY: Real USB-C PD PC/Mac (dwc3DevEnumerated=true) latches IMMEDIATELY on Poll 1!
        {
            Tb376fcOtgController c;
            tb376fc_usb_otg_controller_init(&c, &prodCfg);
            c.sawPcUnplugAfterLatch = true;
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPreSwapPd, &dwcEnum);
            REQUIRE(c.everSawSinkUfp && !c.sawPcUnplugAfterLatch && c.deviceModeLocked && !c.hostSwapAuthorized);
            // Spoofed SOURCE_DFP while PC enumerated MUST stay locked!
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPostSwapPdDock, &dwcEnum);
            REQUIRE(c.deviceModeLocked && !c.hostSwapAuthorized);
        }

        // (6) CRITICAL PC SAFETY: Persistent PD SINK_UFP (>= 3 polls without DR_SWAP) latches PC protection!
        {
            Tb376fcOtgController c;
            tb376fc_usb_otg_controller_init(&c, &prodCfg);
            c.sawPcUnplugAfterLatch = true;
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPreSwapPd, &dwcUnenum); // poll 1
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPreSwapPd, &dwcUnenum); // poll 2
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPreSwapPd, &dwcUnenum); // poll 3 -> LATCH!
            REQUIRE(c.everSawSinkUfp && !c.sawPcUnplugAfterLatch && c.deviceModeLocked && !c.hostSwapAuthorized);
            // Spoofed SOURCE_DFP without unplug after persistent PD Sink MUST stay locked!
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPostSwapPdDock, &dwcUnenum);
            REQUIRE(c.deviceModeLocked && !c.hostSwapAuthorized);
        }

        // (7) CRITICAL PC SAFETY: allowSwap=false NEVER unlocks coldplug PD dock even after DR_SWAP!
        {
            Tb376fcOtgBootConfig noSwapCfg = { true, true, true, false, 1000U };
            Tb376fcOtgController c;
            tb376fc_usb_otg_controller_init(&c, &noSwapCfg);
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPreSwapPd, &dwcUnenum);
            tb376fc_usb_otg_eval_drd_policy(&c, &sdamVbus, &ucsiPostSwapPdDock, &dwcUnenum);
            REQUIRE(c.deviceModeLocked && !c.hostSwapAuthorized);
        }
    }

    // 10B. Bug 1B Edge Cases: Repeater STATUS Timeout (bounded 20 polls, never hangs!) & Read-Only Channel Safety
    {
        // (1) STATUS (0x08[7]) never asserts ready -> bounded 20 polls, Host entry still succeeds cleanly!
        std::vector<uint8_t> dma(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
        SimLadderHw hw;
        hw.dmaVirt = dma.data();
        hw.repReadyAfterPolls = 0U; // Never sets bit 7!
        Tb376fcOtgBootConfig cfg = { false, false, true, true, 1000U };
        Tb376fcOtgController ctrl;
        tb376fc_usb_otg_controller_init(&ctrl, &cfg);
        tb376fc_usb_otg_set_qscratch_enabled(&ctrl, true);
        tb376fc_usb_otg_set_repeater_ops(&ctrl, simLadderRepRw, &hw, 42);
        ctrl.cmdTimeoutLoops = 64U;
        Tb376fcOtgSpmiSnapshot rd = {};
        rd.valid = true; rd.attached = true; rd.role = TB376FC_OTG_ROLE_SOURCE_DFP; rd.polarity = TB376FC_OTG_CC_CC1;
        tb376fc_usb_otg_eval_drd_policy(&ctrl, &rd, nullptr, nullptr);
        Tb376fcOtgMmioOps ops = { &hw, simLadderRead32, simLadderWrite32, nullptr, simLadderUdelay, nullptr };
        Tb376fcOtgDmaArena arena = { dma.data(), hw.dmaPhys, TB376FC_XHCI_DMA_ARENA_BYTES };
        REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &ops, &arena) == TB376FC_OTG_OK);
        REQUIRE(ctrl.h1HostRegsApplied && hw.repReadyPolls == 20U);
        REQUIRE(hw.repResetSawLow && hw.repResetSawHigh && hw.rep51 == 0x07U && hw.rep59 == 0x04U);
        REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &ops) == TB376FC_OTG_OK);

        // (2) Repeater channel read-only (!repChnlMapped -> ERR_READONLY) -> 0 writes, 0 status poll hang!
        SimLadderHw roHw;
        roHw.dmaVirt = dma.data();
        roHw.repReadOnly = true;
        tb376fc_usb_otg_controller_init(&ctrl, &cfg);
        tb376fc_usb_otg_set_qscratch_enabled(&ctrl, true);
        tb376fc_usb_otg_set_repeater_ops(&ctrl, simLadderRepRw, &roHw, 42);
        ctrl.cmdTimeoutLoops = 64U;
        tb376fc_usb_otg_eval_drd_policy(&ctrl, &rd, nullptr, nullptr);
        Tb376fcOtgMmioOps roOps = { &roHw, simLadderRead32, simLadderWrite32, nullptr, simLadderUdelay, nullptr };
        REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &roOps, &arena) == TB376FC_OTG_OK);
        REQUIRE(ctrl.h1HostRegsApplied && roHw.repWrCount == 0U && roHw.repReadyPolls == 0U);
        REQUIRE(!roHw.repResetSawLow && !roHw.repResetSawHigh);
        REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &roOps) == TB376FC_OTG_OK);
    }

    // 10C. Bug 1C: Multi-TT Hub Forced Single-TT (MTT=0), T_ATTDB >= 100 ms (bPwrOn2PwrGood=0),
    //      FS useSplit8=true + LS BSR=1 Retry, and MSC BOT TUR + REQUEST_SENSE + Bulk STALL Clear!
    {
        struct SimBug1cHubHw {
            uint8_t *dmaVirt = nullptr;
            uint64_t dmaPhys = UINT64_C(0x88000000);
            uint32_t dmaSize = TB376FC_XHCI_DMA_ARENA_BYTES;

            uint32_t gctl = (TB376FC_OTG_DWC3_PRTCAP_DEVICE << TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT);
            uint32_t gsts = TB376FC_OTG_DWC3_CURMOD_DEVICE;
            uint32_t guctl1 = 0x20U, guctl3 = 0U;
            uint32_t gusb2phycfg0 = TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY;
            uint32_t gusb3pipectl0 = TB376FC_OTG_DWC3_GUSB3PIPE_SUSPHY;
            uint32_t dctl = 0U, dsts = TB376FC_OTG_DWC3_DSTS_DEVCTRLHLT;
            uint32_t usbcmd = 0U, usbsts = TB376FC_XHCI_STS_HCH, configReg = 0U, iman = 0U;
            uint64_t crcr = 0ULL, dcbaap = 0ULL, erstba = 0ULL, erdp = 0ULL;
            uint32_t capLen = 0x20U, dbOff = 0x2000U, rtsOff = 0x1000U;
            uint32_t portsc[2] = {
                TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP | (TB376FC_XHCI_SPEED_HS << TB376FC_XHCI_PORTSC_SPEED_SHIFT),
                TB376FC_XHCI_PORTSC_PP,
            };

            uint32_t totalDelayUs = 0U;
            uint32_t delayAtLastPortPower = 0U;
            uint32_t settleDelayBeforeFirstPortStatus = 0U;
            bool     capturedPostPowerSettle = false;

            uint32_t cmdDeqIdx = 0U, evtEnqIdx = 0U;
            uint8_t  cmdCycle = 1U, evtCycle = 1U;
            bool     slotUsed[9] = {};
            uint8_t  slotRole[9] = {}; // 1=MTT_HUB, 2=FS_MOUSE_SPLIT8, 3=LS_KBD_BSR1, 4=MSC_UA_STALL
            uint32_t slotDw0Cfg[9] = {};
            uint32_t slotTtWord[9] = {};
            uint16_t slotEp0Mps[9] = {};
            bool     slotBsr1Seen[9] = {};
            bool     slotGotDesc8[9] = {};
            uint32_t epEnqDeq[9][32] = {};
            uint8_t  epCyc[9][32] = {};
            bool     epHalted[9][32] = {};

            // 3 downstream ports: 1=FS Mouse (requires split 8B!), 2=LS Kbd (requires BSR=1 retry!), 3=MSC (UA + STALL!)
            uint16_t hubSts[5] = { 0U, 0x0001U, 0x0201U, 0x0401U, 0U };
            uint16_t hubChg[5] = { 0U, 0x0001U, 0x0001U, 0x0001U, 0U };
            uint32_t hubPortResetCount[5] = {};

            uint32_t fsMouseDesc8Count = 0U;
            uint32_t evalCtxCount = 0U;
            uint32_t kbdBsr0FailCount = 0U;
            uint32_t kbdBsr1SuccessCount = 0U;

            // MSC BOT state with Unit-Attention + Data-IN STALL + CSW STALL + READ10 STALL!
            uint8_t  botStage = 0U; // 0=CBW, 1=DATA_IN, 3=CSW
            uint32_t botTag = 0U;
            uint8_t  botOp = 0U;
            uint8_t  botCswStatus = 0U;
            uint32_t turCount = 0U;
            uint32_t reqSenseCount = 0U;
            uint32_t readCapCount = 0U;
            uint32_t resetEpCount = 0U;
            uint32_t clearHaltCount = 0U;
            uint32_t delayBetweenTursUs = 0U;
            uint32_t lastTurUs = 0U;
            bool     stallReadCapDataOnce = true;
            bool     stallReadCapCswOnce  = true;
            bool     stallRead10DataOnce  = true;
            uint8_t  mscSector[512] = {};

            SimBug1cHubHw() {
                for (int s = 0; s < 9; ++s) {
                    for (int d = 0; d < 32; ++d) epCyc[s][d] = 1U;
                }
                for (uint32_t i = 0U; i < 512U; ++i) mscSector[i] = static_cast<uint8_t>((i ^ 0xA7U) & 0xffU);
            }

            uint8_t *paToVa(uint64_t pa) const {
                if (pa < dmaPhys || pa >= dmaPhys + dmaSize) return nullptr;
                return dmaVirt + (pa - dmaPhys);
            }

            void postEvt(uint64_t param, uint32_t status, uint32_t ctrlNoCyc) {
                uint8_t *erst = paToVa(erstba);
                const uint64_t evBase = static_cast<uint64_t>(rdLe32(erst)) | (static_cast<uint64_t>(rdLe32(erst + 4U)) << 32U);
                uint8_t *e = paToVa(evBase + static_cast<uint64_t>(evtEnqIdx) * 16ULL);
                wrLe32(e + 0U, static_cast<uint32_t>(param & UINT64_C(0xffffffff)));
                wrLe32(e + 4U, static_cast<uint32_t>((param >> 32U) & UINT64_C(0xffffffff)));
                wrLe32(e + 8U, status);
                wrLe32(e + 12U, (ctrlNoCyc & ~1U) | (evtCycle & 1U));
                evtEnqIdx += 1U;
                if (evtEnqIdx >= TB376FC_XHCI_EVT_RING_TRBS) {
                    evtEnqIdx = 0U;
                    evtCycle ^= 1U;
                }
            }

            uint64_t epRingBase(uint8_t sid, uint8_t dci) const {
                uint8_t *dcbaa = paToVa(dcbaap);
                const uint64_t devCtxPa = static_cast<uint64_t>(rdLe32(dcbaa + sid * 8U)) |
                                          (static_cast<uint64_t>(rdLe32(dcbaa + sid * 8U + 4U)) << 32U);
                uint8_t *epCtx = paToVa(devCtxPa + static_cast<uint64_t>(dci) * 32ULL);
                return (static_cast<uint64_t>(rdLe32(epCtx + 8U)) |
                        (static_cast<uint64_t>(rdLe32(epCtx + 12U)) << 32U)) & ~UINT64_C(0xf);
            }

            void handleCmd() {
                const uint64_t base = crcr & ~UINT64_C(0x3f);
                for (;;) {
                    uint8_t *trb = paToVa(base + static_cast<uint64_t>(cmdDeqIdx) * 16ULL);
                    const uint32_t ctrl = rdLe32(trb + 12U);
                    if ((ctrl & 1U) != (cmdCycle & 1U)) break;
                    const uint32_t type = (ctrl >> 10U) & 0x3fU;
                    if (type == TB376FC_XHCI_TRB_LINK) {
                        cmdDeqIdx = 0U;
                        if (ctrl & 2U) cmdCycle ^= 1U;
                        continue;
                    }
                    const uint64_t param = static_cast<uint64_t>(rdLe32(trb)) | (static_cast<uint64_t>(rdLe32(trb + 4U)) << 32U);
                    uint8_t sid = static_cast<uint8_t>((ctrl >> 24U) & 0xffU);
                    const uint8_t dci = static_cast<uint8_t>((ctrl >> 16U) & 0x1fU);
                    cmdDeqIdx += 1U;
                    uint32_t cc = TB376FC_XHCI_CC_SUCCESS;

                    if (type == TB376FC_XHCI_TRB_ENABLE_SLOT) {
                        sid = 0U;
                        for (uint8_t s = 1U; s <= 8U; ++s) {
                            if (!slotUsed[s]) { slotUsed[s] = true; sid = s; break; }
                        }
                        slotBsr1Seen[sid] = false;
                        slotGotDesc8[sid] = false;
                    } else if (type == TB376FC_XHCI_TRB_DISABLE_SLOT) {
                        if (sid >= 1U && sid <= 8U) {
                            slotUsed[sid] = false;
                            slotRole[sid] = 0U;
                            slotBsr1Seen[sid] = false;
                            slotGotDesc8[sid] = false;
                        }
                    } else if (type == TB376FC_XHCI_TRB_ADDRESS_DEVICE) {
                        const bool isBsr1 = ((ctrl & TB376FC_XHCI_ADDR_DEV_BSR) != 0U);
                        uint8_t *inCtx = paToVa(param);
                        uint8_t *slotCtx = inCtx + 32U;
                        uint8_t *ep0Ctx = inCtx + 64U;
                        const uint32_t route = rdLe32(slotCtx + 0U) & 0xfffffU;
                        slotDw0Cfg[sid] = rdLe32(slotCtx + 0U);
                        slotTtWord[sid] = rdLe32(slotCtx + 8U);
                        slotEp0Mps[sid] = static_cast<uint16_t>((rdLe32(ep0Ctx + 4U) >> 16U) & 0xffffU);
                        if (route == 0U) slotRole[sid] = 1U;      // Multi-TT-capable HS Hub (devProtocol=2)
                        else if (route == 1U) slotRole[sid] = 2U; // FS Mouse requiring 8B split GET_DESC
                        else if (route == 2U) slotRole[sid] = 3U; // LS Keyboard requiring BSR=1 retry!
                        else if (route == 3U) slotRole[sid] = 4U; // MSC BOT flash drive (UA + STALL)

                        if (slotRole[sid] == 3U) {
                            if (isBsr1) {
                                slotBsr1Seen[sid] = true;
                            } else if (!slotBsr1Seen[sid] || !slotGotDesc8[sid]) {
                                kbdBsr0FailCount += 1U;
                                cc = TB376FC_XHCI_CC_XACT_ERR;
                            } else {
                                kbdBsr1SuccessCount += 1U;
                            }
                        }
                        if (cc == TB376FC_XHCI_CC_SUCCESS) {
                            uint8_t *dcbaa = paToVa(dcbaap);
                            const uint64_t devCtxPa = static_cast<uint64_t>(rdLe32(dcbaa + sid * 8U)) |
                                                      (static_cast<uint64_t>(rdLe32(dcbaa + sid * 8U + 4U)) << 32U);
                            uint8_t *devCtx = paToVa(devCtxPa);
                            std::memcpy(devCtx, slotCtx, 32U);
                            if (!slotBsr1Seen[sid] || isBsr1) {
                                std::memcpy(devCtx + 32U, ep0Ctx, 32U);
                                epEnqDeq[sid][1] = 0U;
                                epCyc[sid][1]    = 1U;
                                epHalted[sid][1] = false;
                            } else {
                                // Preserve EP0 ring base/deq when transitioning BSR=1 -> BSR=0!
                                const uint64_t newDeq = (static_cast<uint64_t>(rdLe32(ep0Ctx + 8U)) |
                                                         (static_cast<uint64_t>(rdLe32(ep0Ctx + 12U)) << 32U)) & ~UINT64_C(0xf);
                                const uint64_t base0 = epRingBase(sid, 1U);
                                if (newDeq >= base0) epEnqDeq[sid][1] = static_cast<uint32_t>((newDeq - base0) / 16ULL);
                                epCyc[sid][1] = static_cast<uint8_t>(rdLe32(ep0Ctx + 8U) & 1U);
                            }
                        }
                    } else if (type == TB376FC_XHCI_TRB_EVAL_CTX) {
                        evalCtxCount += 1U;
                        uint8_t *inCtx = paToVa(param);
                        slotEp0Mps[sid] = static_cast<uint16_t>((rdLe32(inCtx + 64U + 4U) >> 16U) & 0xffffU);
                    } else if (type == TB376FC_XHCI_TRB_CONFIG_EP) {
                        uint8_t *inCtx = paToVa(param);
                        const uint32_t addFlags = rdLe32(inCtx + 4U);
                        slotDw0Cfg[sid] = rdLe32(inCtx + 32U);
                        uint8_t *dcbaa = paToVa(dcbaap);
                        const uint64_t devCtxPa = static_cast<uint64_t>(rdLe32(dcbaa + sid * 8U)) |
                                                  (static_cast<uint64_t>(rdLe32(dcbaa + sid * 8U + 4U)) << 32U);
                        uint8_t *devCtx = paToVa(devCtxPa);
                        std::memcpy(devCtx, inCtx + 32U, 32U);
                        for (uint32_t i = 2U; i < 32U; ++i) {
                            if (addFlags & (1U << i)) {
                                std::memcpy(devCtx + i * 32U, inCtx + (i + 1U) * 32U, 32U);
                                epEnqDeq[sid][i] = 0U;
                                epCyc[sid][i]    = 1U;
                                epHalted[sid][i] = false;
                            }
                        }
                    } else if (type == TB376FC_XHCI_TRB_RESET_EP) {
                        resetEpCount += 1U;
                        if (sid >= 1U && sid <= 8U && dci < 32U) epHalted[sid][dci] = false;
                    } else if (type == TB376FC_XHCI_TRB_SET_TR_DEQ) {
                        if (sid >= 1U && sid <= 8U && dci < 32U) {
                            const uint64_t baseEp = epRingBase(sid, dci);
                            const uint64_t ptr = param & ~UINT64_C(0xf);
                            if (ptr >= baseEp) epEnqDeq[sid][dci] = static_cast<uint32_t>((ptr - baseEp) / 16ULL);
                            epCyc[sid][dci] = static_cast<uint8_t>(param & 1U);
                        }
                    }
                    postEvt(0ULL, (cc << 24U),
                            (TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U) | (static_cast<uint32_t>(sid) << 24U));
                }
            }

            void handleEp(uint8_t sid, uint8_t dci) {
                REQUIRE(sid >= 1U && sid <= 8U && slotUsed[sid] && !epHalted[sid][dci]);
                const uint64_t ringBase = epRingBase(sid, dci);
                uint8_t setup[8] = {};
                uint64_t dataPa = 0ULL;
                uint32_t dataLen = 0U;

                for (;;) {
                    const uint64_t trbPa = ringBase + static_cast<uint64_t>(epEnqDeq[sid][dci]) * 16ULL;
                    uint8_t *trb = paToVa(trbPa);
                    const uint32_t ctrl = rdLe32(trb + 12U);
                    if ((ctrl & 1U) != (epCyc[sid][dci] & 1U)) break;
                    const uint32_t type = (ctrl >> 10U) & 0x3fU;
                    if (type == TB376FC_XHCI_TRB_LINK) {
                        epEnqDeq[sid][dci] = 0U;
                        if (ctrl & 2U) epCyc[sid][dci] ^= 1U;
                        continue;
                    }
                    const uint64_t param = static_cast<uint64_t>(rdLe32(trb)) | (static_cast<uint64_t>(rdLe32(trb + 4U)) << 32U);
                    const uint32_t status = rdLe32(trb + 8U);
                    epEnqDeq[sid][dci] += 1U;

                    if (dci == 1U) {
                        if (type == TB376FC_XHCI_TRB_SETUP_STAGE) {
                            std::memcpy(setup, trb, 8U);
                            dataPa = 0ULL; dataLen = 0U;
                        } else if (type == TB376FC_XHCI_TRB_DATA_STAGE) {
                            dataPa = param;
                            dataLen = status & 0x1ffffU;
                        } else if (type == TB376FC_XHCI_TRB_STATUS_STAGE) {
                            const uint8_t rt = setup[0], req = setup[1];
                            const uint16_t wVal = rdLe16(setup + 2U), wIdx = rdLe16(setup + 4U);
                            uint8_t *dst = (dataLen > 0U) ? paToVa(dataPa) : nullptr;
                            const uint8_t role = slotRole[sid];
                            uint32_t cc = TB376FC_XHCI_CC_SUCCESS;
                            uint32_t actual = 0U;

                            if (rt == 0x02U && req == 0x01U && wVal == 0U) {
                                clearHaltCount += 1U;
                            } else if (rt == 0x80U && req == 0x06U && (wVal >> 8U) == TB376FC_USB_DESC_DEVICE && dst) {
                                // Hub reports bDeviceProtocol=2 (Multi-TT capable!), FS Mouse has bMaxPacketSize0=8
                                const uint8_t dHub[18]   = {18,1,0x00,0x02,0x09,0x00,0x02,64,0x09,0x21,0x17,0x28,0,1,0,0,0,1};
                                const uint8_t dMouse[18] = {18,1,0x10,0x01,0x00,0x00,0x00,8,0x6D,0x04,0x77,0xC0,0,1,0,0,0,1};
                                const uint8_t dKbd[18]   = {18,1,0x10,0x01,0x00,0x00,0x00,8,0x6D,0x04,0x16,0xC3,0,1,0,0,0,1};
                                const uint8_t dMsc[18]   = {18,1,0x00,0x02,0x00,0x00,0x00,64,0x81,0x07,0x83,0x55,0,1,0,0,0,1};
                                // FS Mouse enforces split 8B GET_DESCRIPTOR before 18B (rejects 18B when MPS still 64!)
                                if (role == 2U && dataLen == 18U && slotEp0Mps[sid] != 8U) {
                                    cc = TB376FC_XHCI_CC_XACT_ERR;
                                } else {
                                    const uint8_t *src = (role == 1U) ? dHub : (role == 2U) ? dMouse : (role == 3U) ? dKbd : dMsc;
                                    actual = (dataLen < 18U) ? dataLen : 18U;
                                    std::memcpy(dst, src, actual);
                                    if (dataLen == 8U) {
                                        slotGotDesc8[sid] = true;
                                        if (role == 2U) fsMouseDesc8Count += 1U;
                                    }
                                }
                            } else if (rt == 0x80U && req == 0x06U && (wVal >> 8U) == TB376FC_USB_DESC_CONFIG && dst) {
                                // Hub exposes Alt 0 (Single-TT, bInterfaceProtocol=1) + Alt 1 (Multi-TT, bInterfaceProtocol=2)
                                const uint8_t cHub[41] = {
                                    9,2,41,0,1,1,0,0xE0,50,
                                    9,4,0,0,1,0x09,0x00,0x01,0, 7,5,0x81,3,1,0,12,
                                    9,4,0,1,1,0x09,0x00,0x02,0, 7,5,0x81,3,1,0,12,
                                };
                                const uint8_t cMouse[34] = {9,2,34,0,1,1,0,0xA0,50, 9,4,0,0,1,0x03,0x01,0x02,0, 9,0x21,0x11,1,0,1,0x22,52,0, 7,5,0x82,3,4,0,10};
                                const uint8_t cKbd[34]   = {9,2,34,0,1,1,0,0xA0,50, 9,4,0,0,1,0x03,0x01,0x01,0, 9,0x21,0x11,1,0,1,0x22,63,0, 7,5,0x81,3,8,0,10};
                                const uint8_t cMsc[32]   = {9,2,32,0,1,1,0,0x80,100, 9,4,0,0,2,0x08,0x06,0x50,0, 7,5,0x81,2,0x00,0x02,0, 7,5,0x02,2,0x00,0x02,0};
                                const uint8_t *src = (role == 1U) ? cHub : (role == 2U) ? cMouse : (role == 3U) ? cKbd : cMsc;
                                const uint32_t slen = (role == 1U) ? 41U : (role == 4U) ? 32U : 34U;
                                actual = (dataLen < slen) ? dataLen : slen;
                                std::memcpy(dst, src, actual);
                            } else if (role == 1U && rt == 0xA0U && req == 0x06U && dst) {
                                // bPwrOn2PwrGood = 0 (0 ms!) -> driver MUST STILL enforce >= 100 ms T_ATTDB!
                                const uint8_t hdesc[9] = {9, TB376FC_USB_DESC_HUB, 3, 0x09, 0x00, 0, 100, 0, 0xFF};
                                actual = (dataLen < 9U) ? dataLen : 9U;
                                std::memcpy(dst, hdesc, actual);
                            } else if (role == 1U && rt == 0x23U && req == 0x03U && wIdx >= 1U && wIdx <= 3U) {
                                if (wVal == TB376FC_USB_HUB_FEAT_PORT_POWER) {
                                    hubSts[wIdx] |= TB376FC_USB_HUB_PORT_STS_POWER;
                                    delayAtLastPortPower = totalDelayUs;
                                } else if (wVal == TB376FC_USB_HUB_FEAT_PORT_RESET) {
                                    hubSts[wIdx] |= TB376FC_USB_HUB_PORT_STS_ENABLE;
                                    hubSts[wIdx] &= static_cast<uint16_t>(~TB376FC_USB_HUB_PORT_STS_RESET);
                                    hubChg[wIdx] |= TB376FC_USB_HUB_PORT_STS_RESET;
                                    hubPortResetCount[wIdx] += 1U;
                                }
                            } else if (role == 1U && rt == 0x23U && req == 0x01U && wIdx >= 1U && wIdx <= 3U) {
                                if (wVal == TB376FC_USB_HUB_FEAT_C_PORT_CONN) hubChg[wIdx] &= ~0x0001U;
                                if (wVal == TB376FC_USB_HUB_FEAT_C_PORT_RESET) hubChg[wIdx] &= ~0x0010U;
                            } else if (role == 1U && rt == 0xA3U && req == 0x00U && wIdx >= 1U && wIdx <= 3U && dst) {
                                if (!capturedPostPowerSettle && delayAtLastPortPower > 0U) {
                                    capturedPostPowerSettle = true;
                                    settleDelayBeforeFirstPortStatus = totalDelayUs - delayAtLastPortPower;
                                }
                                dst[0] = static_cast<uint8_t>(hubSts[wIdx] & 0xffU);
                                dst[1] = static_cast<uint8_t>((hubSts[wIdx] >> 8U) & 0xffU);
                                dst[2] = static_cast<uint8_t>(hubChg[wIdx] & 0xffU);
                                dst[3] = static_cast<uint8_t>((hubChg[wIdx] >> 8U) & 0xffU);
                                actual = 4U;
                            } else if (rt == 0xA1U && req == 0xFEU && dst) {
                                dst[0] = 0U; actual = 1U;
                            }
                            const uint32_t res = (cc == TB376FC_XHCI_CC_SUCCESS && dataLen >= actual) ? (dataLen - actual) : dataLen;
                            postEvt(trbPa, (cc << 24U) | (res & 0xffffffU),
                                    (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (1U << 16U) | (static_cast<uint32_t>(sid) << 24U));
                        }
                    } else if (type == TB376FC_XHCI_TRB_NORMAL && slotRole[sid] == 4U) {
                        const uint32_t xlen = status & 0x1ffffU;
                        uint8_t *buf = paToVa(param);
                        uint32_t cc = TB376FC_XHCI_CC_SUCCESS;

                        if (dci == 4U && botStage == 0U && xlen == 31U && rdLe32(buf) == TB376FC_USB_MSC_CBW_SIG) {
                            botTag = rdLe32(buf + 4U);
                            botOp  = buf[15];
                            botCswStatus = 0U;
                            if (botOp == 0x00U) {
                                turCount += 1U;
                                if (turCount > 1U) {
                                    delayBetweenTursUs = totalDelayUs - lastTurUs;
                                }
                                lastTurUs = totalDelayUs;
                                // First 2 TURs return Unit Attention (CSW status=1), 3rd returns Ready (0)!
                                botCswStatus = (turCount <= 2U) ? 1U : 0U;
                                botStage = 3U;
                            } else if (botOp == 0x03U) {
                                reqSenseCount += 1U;
                                botStage = 1U;
                            } else if (botOp == 0x25U) {
                                readCapCount += 1U;
                                botStage = 1U;
                            } else if (botOp == 0x12U || botOp == 0x28U) {
                                botStage = 1U;
                            }
                        } else if (dci == 3U && botStage == 1U) {
                            if (botOp == 0x25U && stallReadCapDataOnce) {
                                stallReadCapDataOnce = false;
                                epHalted[sid][3] = true;
                                botCswStatus = 1U; // CHECK CONDITION after STALL!
                                botStage = 3U;
                                cc = TB376FC_XHCI_CC_STALL;
                            } else if (botOp == 0x28U && stallRead10DataOnce) {
                                stallRead10DataOnce = false;
                                epHalted[sid][3] = true;
                                botCswStatus = 1U;
                                botStage = 3U;
                                cc = TB376FC_XHCI_CC_STALL;
                            } else {
                                std::memset(buf, 0, xlen);
                                if (botOp == 0x12U && xlen >= 36U) {
                                    buf[0] = 0x00U; buf[1] = 0x80U;
                                    std::memcpy(buf + 8U,  "Kingston", 8U);
                                    std::memcpy(buf + 16U, "Dock SD Reader  ", 16U);
                                    std::memcpy(buf + 32U, "1.00", 4U);
                                } else if (botOp == 0x03U && xlen >= 18U) {
                                    buf[0] = 0x70U; buf[2] = 0x06U; buf[12] = 0x29U; // UNIT ATTENTION
                                } else if (botOp == 0x25U && xlen >= 8U) {
                                    wrBe32(buf + 0U, 1023U);
                                    wrBe32(buf + 4U, 512U);
                                } else if (botOp == 0x28U && xlen >= 512U) {
                                    std::memcpy(buf, mscSector, 512U);
                                }
                                botStage = 3U;
                            }
                        } else if (dci == 3U && botStage == 3U) {
                            if (botOp == 0x25U && !stallReadCapDataOnce && stallReadCapCswOnce) {
                                stallReadCapCswOnce = false;
                                epHalted[sid][3] = true;
                                cc = TB376FC_XHCI_CC_STALL;
                            } else {
                                std::memset(buf, 0, xlen);
                                wrLe32(buf + 0U, TB376FC_USB_MSC_CSW_SIG);
                                wrLe32(buf + 4U, botTag);
                                wrLe32(buf + 8U, 0U);
                                buf[12] = botCswStatus;
                                botStage = 0U;
                            }
                        }
                        postEvt(trbPa, (cc << 24U),
                                (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (static_cast<uint32_t>(dci) << 16U) |
                                (static_cast<uint32_t>(sid) << 24U));
                        if (cc == TB376FC_XHCI_CC_STALL) break;
                    }
                }
            }
        };

        auto cRd = [](void *raw, uint64_t pa, uint32_t *out) -> int {
            auto *h = static_cast<SimBug1cHubHw *>(raw);
            const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
            if (off == TB376FC_OTG_DWC3_GSNPSID)       { *out = TB376FC_OTG_DWC3_GSNPSID_3110; return 0; }
            if (off == TB376FC_OTG_DWC3_GCTL)          { *out = h->gctl; return 0; }
            if (off == TB376FC_OTG_DWC3_GSTS)          { *out = h->gsts; return 0; }
            if (off == TB376FC_OTG_DWC3_GUCTL1)        { *out = h->guctl1; return 0; }
            if (off == TB376FC_OTG_DWC3_GUCTL3)        { *out = h->guctl3; return 0; }
            if (off == TB376FC_OTG_DWC3_GUSB2PHYCFG0)  { *out = h->gusb2phycfg0; return 0; }
            if (off == TB376FC_OTG_DWC3_GUSB3PIPECTL0) { *out = h->gusb3pipectl0; return 0; }
            if (off == TB376FC_OTG_DWC3_DCTL)          { *out = h->dctl; return 0; }
            if (off == TB376FC_OTG_DWC3_DSTS)          { *out = h->dsts; return 0; }
            if (off == TB376FC_XHCI_CAP_CAPLENGTH_VER) { *out = h->capLen | (0x0110U << 16U); return 0; }
            if (off == TB376FC_XHCI_CAP_HCSPARAMS1)    { *out = 8U | (3U << 8U) | (2U << 24U); return 0; }
            if (off == TB376FC_XHCI_CAP_HCSPARAMS2 || off == TB376FC_XHCI_CAP_HCSPARAMS3) { *out = 0U; return 0; }
            if (off == TB376FC_XHCI_CAP_HCCPARAMS1)    { *out = 1U; return 0; }
            if (off == TB376FC_XHCI_CAP_DBOFF)         { *out = h->dbOff; return 0; }
            if (off == TB376FC_XHCI_CAP_RTSOFF)        { *out = h->rtsOff; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_USBCMD)   { *out = h->usbcmd; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_USBSTS)   { *out = h->usbsts; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_PAGESIZE) { *out = 1U; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_CONFIG)   { *out = h->configReg; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_PORTSC(0U)) { *out = h->portsc[0]; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_PORTSC(1U)) { *out = h->portsc[1]; return 0; }
            *out = 0U; return 0;
        };
        auto cWr = [](void *raw, uint64_t pa, uint32_t val) -> int {
            auto *h = static_cast<SimBug1cHubHw *>(raw);
            const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
            if (off == TB376FC_OTG_DWC3_GCTL) {
                h->gctl = val;
                const uint32_t dir = (val & TB376FC_OTG_DWC3_GCTL_PRTCAP_MASK) >> TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT;
                h->gsts = (dir == TB376FC_OTG_DWC3_PRTCAP_HOST) ? TB376FC_OTG_DWC3_CURMOD_HOST : TB376FC_OTG_DWC3_CURMOD_DEVICE;
                return 0;
            }
            if (off == TB376FC_OTG_DWC3_GUCTL1)        { h->guctl1 = val; return 0; }
            if (off == TB376FC_OTG_DWC3_GUCTL3)        { h->guctl3 = val; return 0; }
            if (off == TB376FC_OTG_DWC3_GUSB2PHYCFG0)  { h->gusb2phycfg0 = val; return 0; }
            if (off == TB376FC_OTG_DWC3_GUSB3PIPECTL0) { h->gusb3pipectl0 = val; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_USBCMD) {
                if (val & TB376FC_XHCI_CMD_HCRST) {
                    h->usbcmd = 0U; h->usbsts = TB376FC_XHCI_STS_HCH;
                    h->cmdDeqIdx = 0U; h->cmdCycle = 1U; h->evtEnqIdx = 0U; h->evtCycle = 1U;
                } else {
                    h->usbcmd = val;
                    h->usbsts = (val & TB376FC_XHCI_CMD_RS) ? 0U : TB376FC_XHCI_STS_HCH;
                }
                return 0;
            }
            if (off == h->capLen + TB376FC_XHCI_OP_CONFIG)    { h->configReg = val; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_CRCR_LO)   { h->crcr = (h->crcr & ~0xffffffffULL) | val; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_CRCR_HI)   { h->crcr = (h->crcr & 0xffffffffULL) | (static_cast<uint64_t>(val) << 32U); return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_DCBAAP_LO) { h->dcbaap = (h->dcbaap & ~0xffffffffULL) | val; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_DCBAAP_HI) { h->dcbaap = (h->dcbaap & 0xffffffffULL) | (static_cast<uint64_t>(val) << 32U); return 0; }
            if (off == h->rtsOff + TB376FC_XHCI_RT_ERSTBA_LO(0U)) { h->erstba = (h->erstba & ~0xffffffffULL) | val; return 0; }
            if (off == h->rtsOff + TB376FC_XHCI_RT_ERSTBA_HI(0U)) { h->erstba = (h->erstba & 0xffffffffULL) | (static_cast<uint64_t>(val) << 32U); return 0; }
            if (off == h->rtsOff + TB376FC_XHCI_RT_ERDP_LO(0U))   { h->erdp = (h->erdp & ~0xffffffffULL) | val; return 0; }
            if (off == h->rtsOff + TB376FC_XHCI_RT_ERDP_HI(0U))   { h->erdp = (h->erdp & 0xffffffffULL) | (static_cast<uint64_t>(val) << 32U); return 0; }
            if (off == h->rtsOff + TB376FC_XHCI_RT_IMAN(0U))      { h->iman = val; return 0; }
            if (off == h->capLen + TB376FC_XHCI_OP_PORTSC(0U)) {
                if (val & TB376FC_XHCI_PORTSC_PR) {
                    h->portsc[0] = (h->portsc[0] & ~TB376FC_XHCI_PORTSC_PR) | TB376FC_XHCI_PORTSC_PED | TB376FC_XHCI_PORTSC_PRC;
                } else {
                    h->portsc[0] &= ~(val & TB376FC_XHCI_PORTSC_W1C_MASK);
                }
                return 0;
            }
            if (off == h->dbOff && val == 0U) { h->handleCmd(); return 0; }
            if (off > h->dbOff && off <= h->dbOff + 32U) {
                h->handleEp(static_cast<uint8_t>((off - h->dbOff) / 4U), static_cast<uint8_t>(val & 0x1fU));
                return 0;
            }
            return 0;
        };
        auto cDelay = [](void *raw, uint32_t us) {
            static_cast<SimBug1cHubHw *>(raw)->totalDelayUs += us;
        };

        std::vector<uint8_t> dma(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
        SimBug1cHubHw hw;
        hw.dmaVirt = dma.data();
        Tb376fcOtgBootConfig bcfg = { false, false, true, true, 1000U };
        Tb376fcOtgController ctrl;
        tb376fc_usb_otg_controller_init(&ctrl, &bcfg);
        Tb376fcOtgSpmiSnapshot rd = {};
        rd.valid = true; rd.attached = true; rd.role = TB376FC_OTG_ROLE_SOURCE_DFP; rd.polarity = TB376FC_OTG_CC_CC1;
        tb376fc_usb_otg_eval_drd_policy(&ctrl, &rd, nullptr, nullptr);
        Tb376fcOtgMmioOps ops = { &hw, cRd, cWr, nullptr, cDelay, nullptr };
        Tb376fcOtgDmaArena arena = { dma.data(), hw.dmaPhys, TB376FC_XHCI_DMA_ARENA_BYTES };

        REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &ops, &arena) == TB376FC_OTG_OK);
        REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_OK);

        // Verify ALL 4 devices enumerated: Hub (devProtocol=2) + FS Mouse + LS Keyboard + MSC BOT!
        REQUIRE(ctrl.enumDeviceCount == 4U);
        REQUIRE(ctrl.devices[0].isHub && ctrl.devices[0].devProtocol == 2U);
        // CRITICAL Bug 1C check: Hub Slot Context DW0 has Hub=1 (bit 26) AND MTT=0 (bit 25 == 0, Single-TT!)
        const uint8_t hubSid = ctrl.devices[0].slotId;
        REQUIRE((hw.slotDw0Cfg[hubSid] & (UINT32_C(1) << 26U)) != 0U);
        REQUIRE((hw.slotDw0Cfg[hubSid] & (UINT32_C(1) << 25U)) == 0U); // MTT MUST BE 0!
        // CRITICAL Bug 1C check: >= 100 ms post-PORT_POWER T_ATTDB enforced despite bPwrOn2PwrGood=0!
        REQUIRE(hw.capturedPostPowerSettle && hw.settleDelayBeforeFirstPortStatus >= 100000U);
        // CRITICAL Bug 1C check: FS Mouse used 8B split GET_DESCRIPTOR + EVALUATE_CONTEXT(mps=8) + MTT=0!
        REQUIRE(ctrl.devices[1].kind == TB376FC_OTG_DEV_KIND_HID_MOUSE && ctrl.devices[1].ep0Mps == 8U);
        REQUIRE(hw.fsMouseDesc8Count >= 1U && hw.evalCtxCount == 1U);
        REQUIRE((hw.slotDw0Cfg[ctrl.devices[1].slotId] & (UINT32_C(1) << 25U)) == 0U);
        REQUIRE(hw.slotTtWord[ctrl.devices[1].slotId] == (static_cast<uint32_t>(hubSid) | (1U << 8U)));
        // CRITICAL Bug 1C check: LS Keyboard failed Attempt 1 (XACT_ERR), re-reset port & succeeded via BSR=1 retry!
        REQUIRE(ctrl.devices[2].kind == TB376FC_OTG_DEV_KIND_HID_KBD);
        REQUIRE(hw.kbdBsr0FailCount == 1U && hw.kbdBsr1SuccessCount == 1U && hw.hubPortResetCount[2] == 2U);
        REQUIRE(hw.slotTtWord[ctrl.devices[2].slotId] == (static_cast<uint32_t>(hubSid) | (2U << 8U)));
        // CRITICAL Bug 1C check: MSC BOT TUR (2x UA -> REQUEST_SENSE + 100ms spacing -> Ready) +
        // READ_CAPACITY(10) Bulk IN Data STALL clear + CSW STALL clear -> succeeds cleanly!
        REQUIRE(ctrl.devices[3].kind == TB376FC_OTG_DEV_KIND_MSC_BOT);
        Tb376fcOtgMscInfo mscInfo;
        REQUIRE(tb376fc_usb_otg_xhci_msc_probe_bot(&ctrl, &ops, 3U, &mscInfo) == TB376FC_OTG_OK);
        REQUIRE(mscInfo.lastLba == 1023U && mscInfo.blockSize == 512U && mscInfo.cswStatus == 0U);
        REQUIRE(hw.turCount == 3U && hw.delayBetweenTursUs >= 100000U);
        REQUIRE(hw.reqSenseCount == 3U); // 2 from TUR UA + 1 from READ_CAPACITY Data-STALL CHECK CONDITION!
        REQUIRE(hw.readCapCount == 2U);
        REQUIRE(hw.resetEpCount == 2U && hw.clearHaltCount == 2U); // 1x Data-IN STALL + 1x CSW STALL!
        REQUIRE(!hw.epHalted[ctrl.devices[3].slotId][3]);

        // Bulk IN STALL during READ(10) clears HALT & drains CSW so immediate retry READ(10) succeeds!
        uint8_t secBuf[512] = {};
        REQUIRE(tb376fc_usb_otg_xhci_msc_read10(&ctrl, &ops, 3U, 0U, 1U, 512U, secBuf, sizeof(secBuf)) == TB376FC_OTG_ERR_XHCI_XFER);
        REQUIRE(hw.resetEpCount == 3U && hw.clearHaltCount == 3U && !hw.epHalted[ctrl.devices[3].slotId][3]);
        REQUIRE(tb376fc_usb_otg_xhci_msc_read10(&ctrl, &ops, 3U, 0U, 1U, 512U, secBuf, sizeof(secBuf)) == TB376FC_OTG_OK);
        REQUIRE(std::memcmp(secBuf, hw.mscSector, 512U) == 0);

        REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &ops) == TB376FC_OTG_OK);
    }

    std::printf("  [PASS] Suite 10: USB-C Hub & Dock Fixes (1A PD Pre-DR_SWAP vs PC Safety, 1B Repeater Timeout/RO, 1C MTT=0/Child/MSC STALL)\n");
}

extern "C" int tb376fc_dp_switch_active_mode(
    Tb376fcDpController *ctrl,
    const Tb376fcDpTimingMode *newMode,
    const Tb376fcDpMmioOps *mmio,
    bool keepIdleForDpu);

extern "C" int tb376fc_dp_ext_disp_suspend_quiesce(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpExtCb2Ops *cb2);

void testSuite11SuspendQuiesceModeSwitchAndIrqHpd() {
    // 1. External Display S2Idle Suspend Quiesce Ordering (DPU CTL_1/INTF_0 BEFORE CB2 unmap!)
    {
        struct OrderTracker {
            int step = 0;
            int intfOffStep = -1;
            int ctlFlushStep = -1;
            int firstCb2UnmapStep = -1;
            uint32_t dpuWrites = 0U;
            uint32_t cb2Unmaps = 0U;
        } trk;

        auto rd = [](void *, uint64_t, uint32_t *out) -> int {
            if (out) *out = 0U;
            return 0;
        };
        auto wr = [](void *ctx, uint64_t pa, uint32_t val) -> int {
            auto *t = static_cast<OrderTracker *>(ctx);
            t->dpuWrites += 1U;
            t->step += 1;
            if (pa == TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_TIMING_EN && val == 0U && t->intfOffStep < 0) {
                t->intfOffStep = t->step;
            }
            if (pa == TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FLUSH && t->ctlFlushStep < 0) {
                t->ctlFlushStep = t->step;
            }
            return 0;
        };
        auto cb2Map = [](void *ctx, uint32_t, const uint64_t *pages, uint32_t pageCount) -> int {
            auto *t = static_cast<OrderTracker *>(ctx);
            if (!pages && pageCount == 0U) {
                t->step += 1;
                t->cb2Unmaps += 1U;
                if (t->firstCb2UnmapStep < 0) {
                    t->firstCb2UnmapStep = t->step;
                }
            }
            return 0;
        };

        Tb376fcDpExtDisplayState st;
        tb376fc_dp_ext_disp_init(&st);
        st.connected     = true;
        st.powered       = true;
        st.dpuConfigured = true;
        st.simMode       = false;
        st.shownSlot     = 0;
        st.width         = 1920U;
        st.height        = 1080U;
        st.slots[0].surfaceKey = UINT64_C(0x1111);
        st.slots[0].pageCount  = 512U;
        st.slots[1].surfaceKey = UINT64_C(0x2222);
        st.slots[1].pageCount  = 512U;

        Tb376fcDpMmioOps mmio = { &trk, rd, wr, nullptr, nullptr };
        Tb376fcDpExtCb2Ops cb2 = { &trk, cb2Map };
        REQUIRE(tb376fc_dp_ext_disp_suspend_quiesce(&st, &mmio, &cb2) == TB376FC_DP_OK);
        REQUIRE(trk.intfOffStep > 0 && trk.ctlFlushStep > trk.intfOffStep);
        REQUIRE(trk.firstCb2UnmapStep > trk.ctlFlushStep);
        REQUIRE(trk.cb2Unmaps == 2U && st.cb2Unmaps == 2U);
        REQUIRE(!st.dpuConfigured && st.shownSlot == -1);
        REQUIRE(st.connected && st.powered && !st.simMode);
        REQUIRE(st.slots[0].pageCount == 0U && st.slots[1].pageCount == 0U);

        // Virtual external display simMode: MUST skip all DPU MMIO while clearing slots cleanly!
        OrderTracker simTrk;
        Tb376fcDpExtDisplayState simSt;
        tb376fc_dp_ext_disp_init(&simSt);
        simSt.connected     = true;
        simSt.powered       = true;
        simSt.dpuConfigured = false;
        simSt.simMode       = true;
        simSt.shownSlot     = 0;
        simSt.slots[0].surfaceKey = UINT64_C(0x3333);
        simSt.slots[0].pageCount  = 256U;
        Tb376fcDpMmioOps simMmio = { &simTrk, rd, wr, nullptr, nullptr };
        Tb376fcDpExtCb2Ops simCb2 = { &simTrk, cb2Map };
        REQUIRE(tb376fc_dp_ext_disp_suspend_quiesce(&simSt, &simMmio, &simCb2) == TB376FC_DP_OK);
        REQUIRE(simTrk.dpuWrites == 0U && simTrk.cb2Unmaps == 1U);
        REQUIRE(simSt.connected && simSt.powered && simSt.simMode && simSt.shownSlot == -1);
    }

    // 2. DP Mode Switch (1080p -> 4K) reprograms PIXEL0 clock, MSA/TU, activeMode, and DP audio!
    {
        SimDpHw hw;
        hw.failCrAboveRateCode = TB376FC_DP_RATE_HBR3_CODE;
        hw.failEqAboveRateCode = TB376FC_DP_RATE_HBR2_CODE; // Lock at HBR2 4-lane (supports 4K60!)

        Tb376fcDpMmioOps mmio = { &hw, simDpRead32, simDpWrite32, nullptr, nullptr };
        Tb376fcDpI2cOps  i2c  = { &hw, simWcdI2cRd, simWcdI2cWr };
        Tb376fcDpRpmhOps rpmh = { &hw, simRpmhVote };

        Tb376fcDpController ctrl;
        tb376fc_dp_controller_init(&ctrl, TB376FC_DP_STAGE_EXT_DISPLAY);
        Tb376fcDpAltModeEvent plugEvt = { 0U, TB376FC_OTG_CC_CC1, 3U, 4U, false, true, false, 1U };
        REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &plugEvt, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_OK);
        REQUIRE(ctrl.activeMode.hActive == 1920U && ctrl.activeMode.vActive == 1080U && ctrl.audioActive);
        const uint32_t mvid1080 = hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_SW_MVID];

        // Switch from 1080p -> 4K@60 mode (edid.modes[1]) with keepIdleForDpu=true
        const Tb376fcDpTimingMode mode4k = ctrl.edid.modes[1];
        REQUIRE(mode4k.hActive == 3840U && mode4k.vActive == 2160U);
        const size_t traceBeforeSw = hw.writeTrace.size();
        REQUIRE(tb376fc_dp_switch_active_mode(&ctrl, &mode4k, &mmio, true) == TB376FC_DP_OK);
        REQUIRE(ctrl.activeMode.hActive == 3840U && ctrl.activeMode.vActive == 2160U);
        REQUIRE(ctrl.dpuTopo.dualLm);
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_ACTIVE_HOR_VER] == ((2160U << 16U) | 3840U));
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_SW_MVID] != mvid1080);
        const uint32_t cfg4k = hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_CONFIG_CTRL];
        REQUIRE((cfg4k & 0x4047U) == 0x4047U); // enhanced framing + 0x4007 preserved
        REQUIRE((hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG] & TB376FC_DP_AUDIO_CFG_ENABLE) != 0U);
        bool sawPixelClkReprog = false;
        for (size_t i = traceBeforeSw; i < hw.writeTrace.size(); ++i) {
            if (hw.writeTrace[i].first == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_RCGR_OFF) {
                sawPixelClkReprog = true;
                break;
            }
        }
        REQUIRE(sawPixelClkReprog);

        // Over-bandwidth mode on narrow RBR 1-lane link MUST fail cleanly without mutating activeMode!
        Tb376fcDpController narrowCtrl = ctrl;
        narrowCtrl.trainRes.trainedRateKhz = TB376FC_DP_RATE_RBR_KHZ;
        narrowCtrl.trainRes.trainedLanes   = 1U;
        narrowCtrl.activeMode = ctrl.edid.modes[0];
        REQUIRE(tb376fc_dp_switch_active_mode(&narrowCtrl, &mode4k, &mmio, true) == TB376FC_DP_ERR_MODE);
        REQUIRE(narrowCtrl.activeMode.hActive == 1920U);

        // 3. Short-pulse IRQ_HPD retrain in Stage 3 (dpuActive==false, tpgActive==false!)
        //    MUST restore PIXEL0 clock, DP_LINK_CONFIG_CTRL, MSA/TU, SEND_VIDEO, and DP audio!
        ctrl.dpuActive = false;
        ctrl.tpgActive = false;
        hw.forceEqLossOnNextRead = true;
        const size_t traceBeforeIrq = hw.writeTrace.size();
        Tb376fcDpAltModeEvent irqEvt = { 0U, TB376FC_OTG_CC_CC1, 3U, 4U, false, true, true, 2U };
        REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &irqEvt, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_OK);
        REQUIRE(ctrl.irqHpdRetrains == 1U && ctrl.linkTrained);
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == TB376FC_DP_LINK_STATE_SEND_VIDEO);
        REQUIRE((hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_CONFIG_CTRL] & 0x4147U) == 0x4147U);
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_ACTIVE_HOR_VER] == ((2160U << 16U) | 3840U));
        REQUIRE((hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG] & TB376FC_DP_AUDIO_CFG_ENABLE) != 0U);
        int idxPix = -1, idxMsa = -1, idxSend = -1, idxAud = -1;
        for (size_t i = traceBeforeIrq; i < hw.writeTrace.size(); ++i) {
            const uint64_t pa = hw.writeTrace[i].first;
            const uint32_t v  = hw.writeTrace[i].second;
            if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_RCGR_OFF) idxPix = static_cast<int>(i);
            if (pa == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_CONFIG_CTRL && (v & 0x4007U) == 0x4007U) idxMsa = static_cast<int>(i);
            if (pa == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL && v == TB376FC_DP_LINK_STATE_SEND_VIDEO) idxSend = static_cast<int>(i);
            if (pa == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG && (v & TB376FC_DP_AUDIO_CFG_ENABLE) != 0U) idxAud = static_cast<int>(i);
        }
        REQUIRE(idxPix >= 0 && idxMsa > idxPix && idxSend > idxMsa && idxAud > idxSend);
    }

    std::printf("  [PASS] Suite 11: DP Suspend DPU->CB2 Quiesce Order, Mode Switch Sync & IRQ_HPD Full Restore\n");
}

// ============================================================================
// Suite 12: USB-C Multi-Function Pin Assignment C <-> D Live PHY Transitions
// ============================================================================
void testSuite12DockPinAssignmentModeTransitions() {
    SimDpHw hw;
    Tb376fcDpMmioOps mmio = { &hw, simDpRead32, simDpWrite32, nullptr, nullptr };
    Tb376fcDpI2cOps  i2c  = { &hw, simWcdI2cRd, simWcdI2cWr };
    Tb376fcDpRpmhOps rpmh = { &hw, simRpmhVote };

    Tb376fcDpController ctrl;
    tb376fc_dp_controller_init(&ctrl, TB376FC_DP_STAGE_EXT_DISPLAY);

    // 1. Bring up Pin Assignment C (4-lane DP-only, multiFunc=false) -> COM_PHY_MODE_CTRL == 0x02
    Tb376fcDpAltModeEvent pinCEvt = { 0U, TB376FC_OTG_CC_CC1, 3U, 4U, false, true, false, 1U };
    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &pinCEvt, &mmio, &i2c, &rpmh,
                                             TB376FC_DP_CB2_EXT_IOVA_BASE, 1920U * 4U) == TB376FC_DP_OK);
    REQUIRE(ctrl.active && ctrl.linkTrained && !ctrl.usb3Concurrent);
    REQUIRE(ctrl.trainRes.trainedLanes == 4U);
    REQUIRE(hw.regs[TB376FC_DP_QMP_COM_PA + TB376FC_DP_COM_PHY_MODE_CTRL] == 0x02U);

    // 2. Live transition directly to Pin Assignment D (2-lane DP + USB3 SS, multiFunc=true)
    //    WITHOUT intervening HPD-low — even when hpdIrq=true is set alongside the mode change!
    //    MUST tear down active link/clocks/4nm-PLL BEFORE switching COM_PHY_MODE_CTRL -> 0x03,
    //    and MUST perform ZERO shared USB3/DP BCR resets while multiFunc=true!
    const size_t traceBeforePinD = hw.writeTrace.size();
    Tb376fcDpAltModeEvent pinDEvt = { 0U, TB376FC_OTG_CC_CC1, 4U, 2U, true, true, true, 2U };
    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &pinDEvt, &mmio, &i2c, &rpmh,
                                             TB376FC_DP_CB2_EXT_IOVA_BASE, 1920U * 4U) == TB376FC_DP_OK);
    REQUIRE(ctrl.active && ctrl.linkTrained && ctrl.usb3Concurrent);
    REQUIRE(ctrl.pinAssignment == 4U && ctrl.trainRes.trainedLanes == 2U);
    REQUIRE(hw.regs[TB376FC_DP_QMP_COM_PA + TB376FC_DP_COM_PHY_MODE_CTRL] == 0x03U);

    int idxPushIdle = -1, idxPllOff = -1, idxModeCombo = -1;
    bool sawForbiddenBcrInMultiFunc = false;
    for (size_t i = traceBeforePinD; i < hw.writeTrace.size(); ++i) {
        const uint64_t pa = hw.writeTrace[i].first;
        const uint32_t v  = hw.writeTrace[i].second;
        if (pa == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL &&
            v == TB376FC_DP_LINK_STATE_PUSH_IDLE && idxPushIdle < 0) {
            idxPushIdle = static_cast<int>(i);
        }
        if (pa == TB376FC_DP_PHY_PA + TB376FC_DP_PHY_PD_CTL && v == 0x02U && idxPllOff < 0) {
            idxPllOff = static_cast<int>(i);
        }
        if (pa == TB376FC_DP_QMP_COM_PA + TB376FC_DP_COM_PHY_MODE_CTRL && v == 0x03U && idxModeCombo < 0) {
            idxModeCombo = static_cast<int>(i);
        }
        if (pa == TB376FC_DP_GCC_USB3_DP_BCR_PA || pa == TB376FC_DP_GCC_USB3_PHY_BCR_PA) {
            sawForbiddenBcrInMultiFunc = true;
        }
    }
    REQUIRE(idxPushIdle >= 0 && idxPllOff > idxPushIdle && idxModeCombo > idxPllOff);
    REQUIRE(!sawForbiddenBcrInMultiFunc);

    // 3. Clean unplug (HPD-low) followed by replug into Pin Assignment C (4-lane DP-only)
    Tb376fcDpAltModeEvent discEvt = { 0U, TB376FC_OTG_CC_NONE, 0U, 0U, false, false, false, 3U };
    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &discEvt, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_OK);
    REQUIRE(!ctrl.active && !ctrl.linkTrained);

    Tb376fcDpAltModeEvent replugPinC = { 0U, TB376FC_OTG_CC_CC2, 3U, 4U, false, true, false, 4U };
    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &replugPinC, &mmio, &i2c, &rpmh,
                                             TB376FC_DP_CB2_EXT_IOVA_BASE, 1920U * 4U) == TB376FC_DP_OK);
    REQUIRE(ctrl.active && ctrl.linkTrained && !ctrl.usb3Concurrent);
    REQUIRE(ctrl.trainRes.trainedLanes == 4U);
    REQUIRE(hw.regs[TB376FC_DP_QMP_COM_PA + TB376FC_DP_COM_PHY_MODE_CTRL] == 0x02U);

    std::printf("  [PASS] Suite 12: USB-C Multi-Function Pin C <-> Pin D Live Teardown, Combo PHY & Replug\n");
}

} // namespace

int main() {
    std::printf("=== USB-OTG + DP Alt-Mode Host ASan+UBSan Suite ===\n");
    testSuite1UcsiAndAltModePan();
    testSuite2FailClosedAndFirewalls();
    testSuite3PhyWcdAndPll();
    testSuite4AuxEdidAndLinkTrainFallback();
    testSuite5AudioDpuAndEndToEnd();
    testSuite6OtgRingHubMscHidAndSwitch();
    testSuite7SleepBackoffAndOtgSettle();
    testSuite8TransientSpmiAndEscalationLadder();
    testSuite9HidMouseSmoothnessAndReportParser();
    testSuite10HubDockFixes();
    testSuite11SuspendQuiesceModeSwitchAndIrqHpd();
    testSuite12DockPinAssignmentModeTransitions();
    std::printf("PASS [test_usb_dp]: 12/12 suites (%d assertions, %d failures) PASS\n",
                gAssertions, gFailures);
    return (gFailures == 0) ? 0 : 1;
}
