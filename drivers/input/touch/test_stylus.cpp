// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 ASan+UBSan Unit Test Suite (15 Suites) for Active Stylus (Lenovo AP501U / NT36536).
#include "Tb376fcStylus.h"
#include "Tb376fcTddiLpwg.h"
#include "Tb376fcTouchFilter.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

static void putBe16(uint8_t *dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    dst[1] = static_cast<uint8_t>(v & 0xFFU);
}

static void makeCoordPkt(uint8_t buf[TB376FC_STYLUS_PKT_BUF_LEN],
                         uint8_t fmt,
                         uint16_t rawX,
                         uint16_t rawY,
                         uint16_t pressure,
                         int8_t tiltX,
                         int8_t tiltY,
                         uint16_t distance,
                         uint8_t btnByte,
                         uint8_t batt) {
    std::memset(buf, 0, TB376FC_STYLUS_PKT_BUF_LEN);
    buf[0] = 0x00U;
    buf[66] = fmt;
    putBe16(buf + 67, rawX);
    putBe16(buf + 69, rawY);
    putBe16(buf + 71, pressure);
    buf[73] = static_cast<uint8_t>(tiltX);
    buf[74] = static_cast<uint8_t>(tiltY);
    putBe16(buf + 75, distance);
    buf[77] = btnByte;
    buf[78] = batt;
    // Deliberately put non-checksum garbage in buf[79] to prove no bogus [79] checksum is checked!
    buf[79] = 0x5AU;
}

// Suite 1: 1-Indexed Packet Framing & 11 Hardware Bug Guards
static void testSuite1PacketFramingAndGuards() {
    uint8_t buf[TB376FC_STYLUS_PKT_BUF_LEN]{};
    Tb376fcStylusParsedPacket pkt{};

    // Invalid framing rejected
    assert(tb376fcStylusParsePacket(nullptr, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_INVALID);
    assert(tb376fcStylusParsePacket(buf, 108U, &pkt) == TB376FC_STYLUS_PKT_INVALID);
    buf[0] = 0x01U;
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_INVALID);

    // Valid AP501U hover frame with non-zero touchInfo bits [7:2] (0xFC) & pressure=0:
    // MUST NOT assert tipDown (fixes Draft Bug #3 phantom hover ink!)
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 10950U, 17520U, 0U, -64, 57, 84U, 0xFCU, 87U);
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_COORD);
    assert(pkt.toolType == TB376FC_STYLUS_FMT_PEN);
    assert(pkt.rawX == 10950U && pkt.rawY == 17520U);
    assert(pkt.pressure == 0U && pkt.tipDown == 0U);
    assert(pkt.distance == 84U && pkt.inRange == 1U);
    assert(pkt.tiltX == -64 && pkt.tiltY == 57);  // Live empirical AP501U range preserved!
    assert(pkt.barrelBtn1 == 0U && pkt.barrelBtn2 == 0U && pkt.touchInfo == 0x3FU);
    assert(pkt.batteryValid == 1U && pkt.batteryPct == 87U);

    // Tilt beyond +-80 deg clamped to [-80, +80]
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_RUBBER, 500U, 500U, 149U, -100, 110, 0U, 0x03U, 100U);
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_COORD);
    assert(pkt.toolType == TB376FC_STYLUS_FMT_RUBBER);
    assert(pkt.tipDown == 1U && pkt.inRange == 1U && pkt.pressure == 149U);
    assert(pkt.tiltX == -80 && pkt.tiltY == 80);
    assert(pkt.barrelBtn1 == 1U && pkt.barrelBtn2 == 1U);
    assert(pkt.batteryValid == 1U && pkt.batteryPct == 100U);

    // Battery sentinels 0xAA (invalid) and 0xFF (unknown) MUST NOT clamp to fake 100%!
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 1000U, 1000U, 0U, 0, 0, 30U, 0U, TB376FC_STYLUS_BATT_INVALID);
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_COORD);
    assert(pkt.batteryValid == 0U && pkt.batteryPct == 0U);

    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 1000U, 1000U, 0U, 0, 0, 30U, 0U, TB376FC_STYLUS_BATT_UNKNOWN);
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_COORD);
    assert(pkt.batteryValid == 0U && pkt.batteryPct == 0U);

    // OOB coordinates (>21900 or >35040) MUST BE DROPPED (never clamped to bezel!)
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 21901U, 1000U, 500U, 0, 0, 0U, 0U, 50U);
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_OOB);
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 1000U, 35041U, 500U, 0, 0, 0U, 0U, 50U);
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_OOB);

    // Format 0x01 with distance==0 && pressure==0 -> inRange==0 (fixes Draft Bug #5)
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 1000U, 1000U, 0U, 0, 0, 0U, 0U, 50U);
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_COORD);
    assert(pkt.inRange == 0U && pkt.tipDown == 0U);
}

// Suite 2: Control Sub-Packets (0xFF, 0xF0, 0xF1, 0x00) & 250ms Inactivity Watchdog
static void testSuite2ControlSubPacketsAndWatchdog() {
    uint8_t buf[TB376FC_STYLUS_PKT_BUF_LEN]{};
    Tb376fcStylusParsedPacket pkt{};
    Tb376fcStylusState st{};
    Tb376fcStylusConfig cfg = tb376fcStylusDefaultConfig();
    Tb376fcStylusHidEvent ev{};
    tb376fcStylusStateInit(&st);

    // Enter hover at t=100ms
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 10000U, 15000U, 0U, 10, -10, 50U, 0U, 80U);
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_COORD);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 100ULL, 100000000ULL, &ev);
    assert(ev.emit == 1U && st.inRange == 1U && st.batteryValid == 1U && st.batteryPct == 80U);

    // 0xF0 BLE MAC (reversed pktBuf[72..67]) must cache MAC without exiting range!
    std::memset(buf, 0, sizeof(buf));
    buf[66] = TB376FC_STYLUS_FMT_MAC;
    buf[67] = 0x66U; buf[68] = 0x55U; buf[69] = 0x44U;
    buf[70] = 0x33U; buf[71] = 0x22U; buf[72] = 0x11U;
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_MAC);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 105ULL, 105000000ULL, &ev);
    assert(ev.emit == 0U && st.inRange == 1U && st.macValid == 1U);
    assert(st.mac[0] == 0x11U && st.mac[1] == 0x22U && st.mac[5] == 0x66U);

    // 0xF1 Pen ID (22b SN + 16b VID=0x17EF + 16b PID=0x617F + pen_type=2) must NOT exit range!
    const uint64_t sn = 0x123456ULL;
    const uint64_t vid = 0x17EFULL;
    const uint64_t pid = 0x617FULL;
    const uint64_t packed = (sn & 0x3FFFFFULL) | ((vid & 0xFFFFULL) << 22U) | ((pid & 0xFFFFULL) << 38U);
    std::memset(buf, 0, sizeof(buf));
    buf[66] = TB376FC_STYLUS_FMT_ID;
    for (int i = 0; i < 7; ++i) {
        buf[67 + i] = static_cast<uint8_t>((packed >> (i * 8)) & 0xFFU);
    }
    buf[75] = TB376FC_STYLUS_PEN_TYPE_PICASSO;
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_ID);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 110ULL, 110000000ULL, &ev);
    assert(ev.emit == 0U && st.inRange == 1U && st.idValid == 1U);
    assert(st.penSn == 0x123456U && st.penVid == 0x17EFU && st.penPid == 0x617FU && st.penType == 2U);

    // 0x00 Idle preserves active state until 250 ms watchdog fires
    std::memset(buf, 0, sizeof(buf));
    buf[66] = TB376FC_STYLUS_FMT_IDLE;
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_IDLE);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 200ULL, 200000000ULL, &ev);
    assert(ev.emit == 0U && st.inRange == 1U);

    tb376fcStylusCheckWatchdog(&st, 349ULL, &ev);
    assert(ev.emit == 0U && st.inRange == 1U);
    tb376fcStylusCheckWatchdog(&st, 350ULL, &ev);  // 100 + 250 = 350 ms -> watchdog exits cleanly!
    assert(ev.emit == 1U && ev.range == 0U && ev.touch == 0U && ev.eventMask == TB376FC_HID_DIG_EVT_RANGE);
    assert(st.inRange == 0U && st.watchdogExits == 1U);

    // 0xFF Exit when already idle produces NO duplicate exit
    std::memset(buf, 0, sizeof(buf));
    buf[66] = TB376FC_STYLUS_FMT_EXIT;
    assert(tb376fcStylusParsePacket(buf, sizeof(buf), &pkt) == TB376FC_STYLUS_PKT_EXIT);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 360ULL, 360000000ULL, &ev);
    assert(ev.emit == 0U);
}

// Suite 3: HOST_CMD (0x130950) Encoder & 20x1ms Ack Poller
struct MockHostCmdBus {
    uint32_t lastWriteAddr{0U};
    uint8_t lastWriteBytes[8]{};
    size_t lastWriteLen{0U};
    uint32_t writeCount{0U};
    uint32_t pollsUntilZero{3U};
    uint32_t readCount{0U};
    uint32_t delayUsTotal{0U};
    uint32_t yieldSleepCalls{0U};
    uint32_t spinOnlyCalls{0U};
    uint8_t pendingVal{0x7BU};
    int failWrite{0};
    int failRead{0};
};

static int mockWrite(void *ctx, uint32_t addr, const uint8_t *data, size_t len) {
    auto *b = static_cast<MockHostCmdBus *>(ctx);
    if (b->failWrite) return -1;
    b->writeCount++;
    b->lastWriteAddr = addr;
    b->lastWriteLen = len;
    std::memcpy(b->lastWriteBytes, data, len);
    return 0;
}

static int mockRead8(void *ctx, uint32_t addr, uint8_t *outVal) {
    auto *b = static_cast<MockHostCmdBus *>(ctx);
    if (b->failRead) return -1;
    assert(addr == TB376FC_STYLUS_HOST_CMD_ADDR);
    b->readCount++;
    *outVal = (b->readCount >= b->pollsUntilZero) ? 0x00U : b->pendingVal;
    return 0;
}

static void mockDelayUs(void *ctx, uint32_t us) {
    auto *b = static_cast<MockHostCmdBus *>(ctx);
    b->delayUsTotal += us;
    uint32_t sleepMs = 0U;
    uint32_t spinUs = 0U;
    tb376fcStylusSplitDelayUs(us, &sleepMs, &spinUs);
    if (sleepMs > 0U) {
        b->yieldSleepCalls++;
    } else if (spinUs > 0U) {
        b->spinOnlyCalls++;
    }
}

static void testSuite3HostCmdEncoderAndAck() {
    uint8_t cmd[4]{};
    assert(tb376fcStylusEncodeSupportPenCmd(1U, cmd) == 2U && cmd[0] == 0x7BU && cmd[1] == 0x01U);
    assert(tb376fcStylusEncodeSupportPenCmd(0U, cmd) == 2U && cmd[0] == 0x7BU && cmd[1] == 0x00U);
    assert(tb376fcStylusEncodePenTypeCmd(2U, cmd) == 3U && cmd[0] == 0x7BU && cmd[1] == 0x04U && cmd[2] == 0x02U);
    assert(tb376fcStylusEncodeDockCmd(1U, cmd) == 2U && cmd[0] == 0x7EU && cmd[1] == 0x01U);
    assert(tb376fcStylusEncodeDockCmd(0U, cmd) == 2U && cmd[0] == 0x7EU && cmd[1] == 0x00U);

    // Ack on 4th poll
    MockHostCmdBus bus{};
    bus.pollsUntilZero = 4U;
    uint32_t polls = 0U;
    const size_t n = tb376fcStylusEncodePenTypeCmd(2U, cmd);
    assert(tb376fcStylusSendHostCmd(&bus, mockWrite, mockRead8, mockDelayUs, cmd, n, &polls) == 0);
    assert(bus.lastWriteAddr == 0x130950U && bus.lastWriteLen == 3U && bus.lastWriteBytes[2] == 0x02U);
    assert(bus.writeCount == 1U && polls == 4U && bus.delayUsTotal == 4000U);

    // Boot-boundary SRAM clobber (0x130950 overwritten to 0xFF) triggers stock nvt_cmd_store re-write!
    MockHostCmdBus busClob{};
    busClob.pollsUntilZero = 3U;
    busClob.pendingVal = 0xFFU;
    assert(tb376fcStylusSendHostCmd(&busClob, mockWrite, mockRead8, mockDelayUs, cmd, n, &polls) == 0);
    assert(polls == 3U && busClob.writeCount == 3U);

    // Timeout after 20 polls: every 1000 us poll splits into a yielding sleep (0 spin-only calls)
    MockHostCmdBus busTo{};
    busTo.pollsUntilZero = 99U;
    assert(tb376fcStylusSendHostCmd(&busTo, mockWrite, mockRead8, mockDelayUs, cmd, n, &polls) == -3);
    assert(polls == 20U && busTo.delayUsTotal == 20000U);
    assert(busTo.yieldSleepCalls == 20U && busTo.spinOnlyCalls == 0U);

    // Delay splitter edge cases (0 us, sub-ms spin, exact ms sleep, mixed sleep+spin, null out ptrs)
    uint32_t sMs = 99U, sUs = 99U;
    tb376fcStylusSplitDelayUs(0U, &sMs, &sUs);
    assert(sMs == 0U && sUs == 0U);
    tb376fcStylusSplitDelayUs(999U, &sMs, &sUs);
    assert(sMs == 0U && sUs == 999U);
    tb376fcStylusSplitDelayUs(TB376FC_STYLUS_HOST_CMD_ACK_POLL_US, &sMs, &sUs);
    assert(sMs == 1U && sUs == 0U);
    tb376fcStylusSplitDelayUs(2350U, &sMs, &sUs);
    assert(sMs == 2U && sUs == 350U);
    tb376fcStylusSplitDelayUs(1500U, nullptr, &sUs);
    assert(sUs == 500U);
    tb376fcStylusSplitDelayUs(1500U, &sMs, nullptr);
    assert(sMs == 1U);

    // IO errors propagate cleanly
    MockHostCmdBus busErr{};
    busErr.failWrite = 1;
    assert(tb376fcStylusSendHostCmd(&busErr, mockWrite, mockRead8, mockDelayUs, cmd, n, &polls) == -2);
    busErr.failWrite = 0;
    busErr.failRead = 1;
    assert(tb376fcStylusSendHostCmd(&busErr, mockWrite, mockRead8, mockDelayUs, cmd, n, &polls) == -2);
}

// Suite 4: Coordinate & Sub-Pixel Precision Alignment with Finger Touch
static void testSuite4CoordinateMapping() {
    const uint16_t testPts[5][2] = {
        {0U, 0U}, {21900U, 0U}, {0U, 35040U}, {21900U, 35040U}, {10950U, 17520U}
    };
    for (const auto &pt : testPts) {
        int32_t xQ16 = 0, yQ16 = 0;
        uint16_t dispX = 0U, dispY = 0U;
        tb376fcStylusMapCoordsQ16(pt[0], pt[1], 270U, true, 3504U, 2190U, 0U, &xQ16, &yQ16, &dispX, &dispY);

        uint16_t hx = 0U, hy = 0U;
        tb376fcTouchFilterMapScreenToHid(dispX, dispY, 3504U, 2190U, 270U, 65535U, 65535U, &hx, &hy);
        const double stylusX = static_cast<double>(xQ16) / 65536.0 * 2190.0;
        const double fingerX = static_cast<double>(hx) / 65535.0 * 2190.0;
        const double stylusY = static_cast<double>(yQ16) / 65536.0 * 3504.0;
        const double fingerY = static_cast<double>(hy) / 65535.0 * 3504.0;
        // Alignment within 1.0 px across all corners & center (0.5 px rounding vs truncation)
        assert(std::fabs(stylusX - fingerX) <= 1.01);
        assert(std::fabs(stylusY - fingerY) <= 1.01);
    }

    // Verify 0.1 px sub-pixel smoothness: 10 sub-pixel steps within 1 pixel must be strictly increasing!
    int32_t prevX = -1, prevY = -1;
    for (uint16_t step = 0U; step < 10U; ++step) {
        int32_t xQ16 = 0, yQ16 = 0;
        tb376fcStylusMapCoordsQ16(static_cast<uint16_t>(5000U + step),
                                  static_cast<uint16_t>(8000U + step),
                                  270U, true, 3504U, 2190U, 0U, &xQ16, &yQ16, nullptr, nullptr);
        assert(xQ16 > prevX);
        assert(yQ16 > prevY);
        prevX = xQ16;
        prevY = yQ16;
    }

    // Non-270 rotation & Safe-GOP topOffset=600 sanity
    int32_t x0 = 0, y0 = 0;
    tb376fcStylusMapCoordsQ16(10950U, 17520U, 0U, true, 3504U, 2190U, 0U, &x0, &y0, nullptr, nullptr);
    assert(x0 > 32000 && x0 < 33500 && y0 > 32000 && y0 < 33500);
    tb376fcStylusMapCoordsQ16(10950U, 17520U, 270U, false, 3504U, 1590U, 600U, &x0, &y0, nullptr, nullptr);
    assert(x0 >= 0 && x0 <= 65536 && y0 >= 0 && y0 <= 65536);
}

// Suite 5: Exhaustive +-80 deg & +-89 deg Q16.16 Tilt->Polar + Empirical Non-Double-Rotation
static void testSuite5TiltToPolarExhaustive() {
    constexpr double kPi = 3.14159265358979323846;
    double maxAltErrDeg = 0.0;
    double maxAzErrDeg = 0.0;

    for (int tx = -89; tx <= 89; ++tx) {
        for (int ty = -89; ty <= 89; ++ty) {
            int32_t altQ16 = 0, azQ16 = 0;
            tb376fcStylusTiltToPolarQ16(tx, ty, &altQ16, &azQ16);
            assert(altQ16 >= 0 && altQ16 <= TB376FC_STYLUS_PI_HALF_Q16);
            assert(azQ16 >= 0 && azQ16 <= TB376FC_STYLUS_TWO_PI_Q16);

            const double dx = std::tan(static_cast<double>(tx) * kPi / 180.0);
            const double dy = std::tan(static_cast<double>(ty) * kPi / 180.0);
            const double refAlt = std::atan(std::hypot(dx, dy));
            const double gotAlt = static_cast<double>(altQ16) / 65536.0;
            const double altErrDeg = std::fabs(gotAlt - refAlt) * 180.0 / kPi;
            if (altErrDeg > maxAltErrDeg) maxAltErrDeg = altErrDeg;

            if (tx != 0 || ty != 0) {
                double refAz = std::atan2(-dy, dx);
                if (refAz < 0.0) refAz += 2.0 * kPi;
                const double gotAz = static_cast<double>(azQ16) / 65536.0;
                double diff = std::fabs(gotAz - refAz);
                if (diff > kPi) diff = (2.0 * kPi) - diff;
                const double azErrDeg = diff * 180.0 / kPi;
                if (azErrDeg > maxAzErrDeg) maxAzErrDeg = azErrDeg;
            }
        }
    }
    assert(maxAltErrDeg < 0.005);
    assert(maxAzErrDeg < 0.005);

    // Live empirical AP501U tilt vector (-64, +57) with display-rotation=270, tiltFlip=0 -> NO double rotation!
    int32_t txP = 0, tyP = 0;
    tb376fcStylusMapTiltToPortrait(-64, 57, 270U, 0U, &txP, &tyP);
    assert(txP == -64 && tyP == 57);
    tb376fcStylusMapTiltToPortrait(-64, 57, 270U, 1U, &txP, &tyP);
    assert(txP == 64 && tyP == 57);
    tb376fcStylusMapTiltToPortrait(-64, 57, 270U, 2U, &txP, &tyP);
    assert(txP == -64 && tyP == -57);
    tb376fcStylusMapTiltToPortrait(-64, 57, 270U, 3U, &txP, &tyP);
    assert(txP == 64 && tyP == -57);
}

// Suite 6: Pressure Grams & Live Empirical Continuous 3D Hover Height Z (23..138 -> 2.3..12.0mm)
static void testSuite6PressureAndContinuousHoverZ() {
    assert(tb376fcStylusPressureToQ16(0U) == 0);
    assert(tb376fcStylusPressureToQ16(1U) >= TB376FC_STYLUS_MIN_TOUCH_PRESSURE_Q16);
    const int32_t p149 = tb376fcStylusPressureToQ16(149U);
    assert(p149 > (18 << 16) && p149 < (19 << 16));
    assert(tb376fcStylusPressureToQ16(4095U) == (500 << 16));
    assert(tb376fcStylusPressureToQ16(5000U) == (500 << 16));

    // Live AP501U continuous hover distance 23..138
    assert(tb376fcStylusHoverDistanceToMmQ16(0U, 0U) == 0);
    assert(tb376fcStylusHoverDistanceToMmQ16(50U, 149U) == 0);  // Touchdown forces Z=0!
    assert(tb376fcStylusHoverDistanceToMmQ16(1U, 0U) == (4 << 16));  // Binary hover fallback ONLY for dist==1
    const int32_t z23 = tb376fcStylusHoverDistanceToMmQ16(23U, 0U);
    const int32_t z60 = tb376fcStylusHoverDistanceToMmQ16(60U, 0U);
    const int32_t z120 = tb376fcStylusHoverDistanceToMmQ16(120U, 0U);
    const int32_t z138 = tb376fcStylusHoverDistanceToMmQ16(138U, 0U);
    assert(z23 == 150732);  // 2.3 mm
    assert(z60 == (6 << 16));
    assert(z120 == (12 << 16));
    assert(z138 == (12 << 16));  // Clamped at MaxHoverHeight=12mm
    int32_t prevZ = 0;
    for (uint16_t d = 23U; d <= 120U; ++d) {
        const int32_t z = tb376fcStylusHoverDistanceToMmQ16(d, 0U);
        assert(z > prevZ);
        prevZ = z;
    }
}

// Suite 7: Complete 9-Transition Digitizer EventMask Matrix + Cancel
static void testSuite7EventMaskTransitionMatrix() {
    uint8_t buf[TB376FC_STYLUS_PKT_BUF_LEN]{};
    Tb376fcStylusParsedPacket pkt{};
    Tb376fcStylusState st{};
    Tb376fcStylusConfig cfg = tb376fcStylusDefaultConfig();
    Tb376fcStylusHidEvent ev{};
    tb376fcStylusStateInit(&st);

    // 1. Idle -> Hover Enter (0x25)
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 10000U, 16000U, 0U, 10, 20, 75U, 0U, 90U);
    tb376fcStylusParsePacket(buf, sizeof(buf), &pkt);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 10ULL, 10000000ULL, &ev);
    assert(ev.emit == 1U && ev.range == 1U && ev.touch == 0U && ev.eventMask == 0x25U);
    assert(ev.zMmQ16 == (75 * 65536) / 10 && ev.pressureQ16 == 0);

    // 2. Hover -> Hover Move (0x24)
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 10200U, 16200U, 0U, 12, 22, 40U, 0U, 90U);
    tb376fcStylusParsePacket(buf, sizeof(buf), &pkt);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 14ULL, 14000000ULL, &ev);
    assert(ev.emit == 1U && ev.range == 1U && ev.touch == 0U && ev.eventMask == 0x24U);
    assert(ev.zMmQ16 == (4 << 16));

    // 3. Hover -> Tip Down (0x26)
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 10250U, 16250U, 500U, 12, 22, 0U, 0U, 90U);
    tb376fcStylusParsePacket(buf, sizeof(buf), &pkt);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 18ULL, 18000000ULL, &ev);
    assert(ev.emit == 1U && ev.range == 1U && ev.touch == 1U && ev.eventMask == 0x26U);
    assert(ev.zMmQ16 == 0 && ev.pressureQ16 > 0);

    // 4. Tip Down -> Tip Move (0x24)
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 10500U, 16500U, 2048U, 15, 25, 0U, 0U, 90U);
    tb376fcStylusParsePacket(buf, sizeof(buf), &pkt);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 22ULL, 22000000ULL, &ev);
    assert(ev.emit == 1U && ev.range == 1U && ev.touch == 1U && ev.eventMask == 0x24U);

    // 5. Tip Move -> Tip Up back to Hover (0x26)
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 10520U, 16520U, 0U, 15, 25, 30U, 0U, 90U);
    tb376fcStylusParsePacket(buf, sizeof(buf), &pkt);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 26ULL, 26000000ULL, &ev);
    assert(ev.emit == 1U && ev.range == 1U && ev.touch == 0U && ev.eventMask == 0x26U);
    const int32_t lastX = ev.xQ16;
    const int32_t lastY = ev.yQ16;

    // 6. Hover -> Hover Exit via 0xFF (0x01, preserving last X/Y!)
    std::memset(buf, 0, sizeof(buf));
    buf[66] = TB376FC_STYLUS_FMT_EXIT;
    tb376fcStylusParsePacket(buf, sizeof(buf), &pkt);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 30ULL, 30000000ULL, &ev);
    assert(ev.emit == 1U && ev.range == 0U && ev.touch == 0U && ev.eventMask == 0x01U);
    assert(ev.xQ16 == lastX && ev.yQ16 == lastY);

    // 7. Idle -> Tip Down direct fast tap (0x27)
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 8000U, 12000U, 1000U, 0, 0, 0U, 0U, 90U);
    tb376fcStylusParsePacket(buf, sizeof(buf), &pkt);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 40ULL, 40000000ULL, &ev);
    assert(ev.emit == 1U && ev.range == 1U && ev.touch == 1U && ev.eventMask == 0x27U);

    // 8. Tip Move -> Direct Lift via 0xFF (0x03)
    std::memset(buf, 0, sizeof(buf));
    buf[66] = TB376FC_STYLUS_FMT_EXIT;
    tb376fcStylusParsePacket(buf, sizeof(buf), &pkt);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 44ULL, 44000000ULL, &ev);
    assert(ev.emit == 1U && ev.range == 0U && ev.touch == 0U && ev.eventMask == 0x03U);

    // 9a. Hover -> Cancel (0x81)
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 9000U, 13000U, 0U, 0, 0, 40U, 0U, 90U);
    tb376fcStylusParsePacket(buf, sizeof(buf), &pkt);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 50ULL, 50000000ULL, &ev);
    tb376fcStylusCancel(&st, &ev);
    assert(ev.emit == 1U && ev.range == 0U && ev.touch == 0U && ev.eventMask == 0x81U);

    // 9b. Tip -> Cancel (0x83)
    makeCoordPkt(buf, TB376FC_STYLUS_FMT_PEN, 9000U, 13000U, 2000U, 0, 0, 0U, 0U, 90U);
    tb376fcStylusParsePacket(buf, sizeof(buf), &pkt);
    tb376fcStylusStepPacket(&st, &cfg, &pkt, 270U, true, 3504U, 2190U, 0U, 60ULL, 60000000ULL, &ev);
    tb376fcStylusCancel(&st, &ev);
    assert(ev.emit == 1U && ev.range == 0U && ev.touch == 0U && ev.eventMask == 0x83U);
}

// Suite 8: BLE HOGP Report ID 3 Gesture Mapper & 80ms Squeeze Pulse
static void testSuite8BleGestureMapper() {
    Tb376fcStylusBtnState btn{};
    Tb376fcStylusConfig cfg = tb376fcStylusDefaultConfig();
    Tb376fcStylusGestureAction act{};

    // Default btn-map=0: single (0x01) OR double (0x02) -> Double-Tap; triple (0x04) ignored; long (0x08) -> Squeeze 80ms
    tb376fcStylusBtnInit(&btn);
    tb376fcStylusBtnStepBle(&btn, &cfg, TB376FC_STYLUS_BLE_BIT_SINGLE, 1000ULL, &act);
    assert(act.emitDoubleTap == 1U && act.emitSqueezeBegan == 0U && act.emitSqueezeEnded == 0U);
    tb376fcStylusBtnStepBle(&btn, &cfg, TB376FC_STYLUS_BLE_BIT_DOUBLE, 1100ULL, &act);
    assert(act.emitDoubleTap == 1U && act.emitSqueezeBegan == 0U);
    tb376fcStylusBtnStepBle(&btn, &cfg, TB376FC_STYLUS_BLE_BIT_TRIPLE, 1200ULL, &act);
    assert(act.emitDoubleTap == 0U && act.emitSqueezeBegan == 0U);

    // Long press (0x08) -> Squeeze Began now, Ended at >= +80ms!
    tb376fcStylusBtnStepBle(&btn, &cfg, TB376FC_STYLUS_BLE_BIT_LONG, 1300ULL, &act);
    assert(act.emitDoubleTap == 0U && act.emitSqueezeBegan == 1U && act.emitSqueezeEnded == 0U);
    assert(btn.bleSqueezeActive == 1U);
    tb376fcStylusBtnTick(&btn, 1379ULL, &act);
    assert(act.emitSqueezeEnded == 0U && btn.bleSqueezeActive == 1U);
    tb376fcStylusBtnTick(&btn, 1380ULL, &act);
    assert(act.emitSqueezeEnded == 1U && btn.bleSqueezeActive == 0U);

    // btn-map=1: double-click only for Double-Tap
    cfg.btnMap = TB376FC_STYLUS_BTN_MAP_DOUBLE;
    tb376fcStylusBtnStepBle(&btn, &cfg, TB376FC_STYLUS_BLE_BIT_SINGLE, 1500ULL, &act);
    assert(act.emitDoubleTap == 0U);
    tb376fcStylusBtnStepBle(&btn, &cfg, TB376FC_STYLUS_BLE_BIT_DOUBLE, 1600ULL, &act);
    assert(act.emitDoubleTap == 1U);

    // btn-map=2: single-click only for Double-Tap
    cfg.btnMap = TB376FC_STYLUS_BTN_MAP_SINGLE;
    tb376fcStylusBtnStepBle(&btn, &cfg, TB376FC_STYLUS_BLE_BIT_DOUBLE, 1700ULL, &act);
    assert(act.emitDoubleTap == 0U);
    tb376fcStylusBtnStepBle(&btn, &cfg, TB376FC_STYLUS_BLE_BIT_SINGLE, 1800ULL, &act);
    assert(act.emitDoubleTap == 1U);

    // Display-awake gate: BLE clicks while display is asleep MUST be rejected (no S2Idle wake, no phantom wake gesture)
    assert(tb376fcStylusShouldAcceptBleGesture(TB376FC_STYLUS_BLE_BIT_SINGLE, 0U) == 0U);
    assert(tb376fcStylusShouldAcceptBleGesture(TB376FC_STYLUS_BLE_BIT_DOUBLE, 0U) == 0U);
    assert(tb376fcStylusShouldAcceptBleGesture(TB376FC_STYLUS_BLE_BIT_LONG, 0U) == 0U);
    assert(tb376fcStylusShouldAcceptBleGesture(0xFFU, 0U) == 0U);
    assert(tb376fcStylusShouldAcceptBleGesture(0x00U, 1U) == 0U);
    assert(tb376fcStylusShouldAcceptBleGesture(0xF0U, 1U) == 0U);
    assert(tb376fcStylusShouldAcceptBleGesture(TB376FC_STYLUS_BLE_BIT_SINGLE, 1U) == 1U);
    assert(tb376fcStylusShouldAcceptBleGesture(TB376FC_STYLUS_BLE_BIT_LONG, 1U) == 1U);
}

// Suite 9: Secondary SPI Barrel Button Fallback (250ms Debounce + Optional 350ms Squeeze Hold)
static void testSuite9SpiBarrelFallback() {
    Tb376fcStylusBtnState btn{};
    Tb376fcStylusConfig cfg = tb376fcStylusDefaultConfig();
    Tb376fcStylusGestureAction act{};

    // Default spiSqueeze=0: rising edge with 250ms debounce while inRange==1
    tb376fcStylusBtnInit(&btn);
    tb376fcStylusBtnStepSpi(&btn, &cfg, 1U, 0U, 100ULL, &act);  // out of range -> ignored
    assert(act.emitDoubleTap == 0U);
    tb376fcStylusBtnStepSpi(&btn, &cfg, 1U, 1U, 200ULL, &act);  // rising edge -> Double-Tap
    assert(act.emitDoubleTap == 1U);
    tb376fcStylusBtnStepSpi(&btn, &cfg, 0U, 1U, 250ULL, &act);
    tb376fcStylusBtnStepSpi(&btn, &cfg, 1U, 1U, 350ULL, &act);  // <250ms bounce -> rejected!
    assert(act.emitDoubleTap == 0U);
    tb376fcStylusBtnStepSpi(&btn, &cfg, 0U, 1U, 400ULL, &act);
    tb376fcStylusBtnStepSpi(&btn, &cfg, 1U, 1U, 460ULL, &act);  // >=250ms -> accepted!
    assert(act.emitDoubleTap == 1U);

    // spiSqueeze=1: short tap (<350ms, >=10ms) -> Double-Tap; glitch (<10ms) rejected; >=350ms -> Squeeze
    tb376fcStylusBtnInit(&btn);
    cfg.spiSqueeze = 1U;
    // 5ms noise glitch rejected
    tb376fcStylusBtnStepSpi(&btn, &cfg, 1U, 1U, 1000ULL, &act);
    tb376fcStylusBtnStepSpi(&btn, &cfg, 0U, 1U, 1005ULL, &act);
    assert(act.emitDoubleTap == 0U && act.emitSqueezeBegan == 0U);
    // 80ms short tap -> Double-Tap on release
    tb376fcStylusBtnStepSpi(&btn, &cfg, 1U, 1U, 1100ULL, &act);
    tb376fcStylusBtnStepSpi(&btn, &cfg, 0U, 1U, 1180ULL, &act);
    assert(act.emitDoubleTap == 1U && act.emitSqueezeBegan == 0U);
    // 400ms hold -> Squeeze Began at 350ms, Squeeze Ended on release
    tb376fcStylusBtnStepSpi(&btn, &cfg, 1U, 1U, 2000ULL, &act);
    assert(act.emitSqueezeBegan == 0U);
    tb376fcStylusBtnStepSpi(&btn, &cfg, 1U, 1U, 2350ULL, &act);
    assert(act.emitSqueezeBegan == 1U && act.emitSqueezeEnded == 0U);
    tb376fcStylusBtnStepSpi(&btn, &cfg, 0U, 1U, 2400ULL, &act);
    assert(act.emitSqueezeEnded == 1U && act.emitDoubleTap == 0U);
}

// Suite 10: Layer-1 Palm Rejection (Hover + Tip-Down, Unconditional Cancel, 200ms Apple Grace, 90ms Post-Ink DTap)
static void testSuite10Layer1PalmRejection() {
    Tb376fcStylusPalmState palm{};
    Tb376fcStylusConfig cfg = tb376fcStylusDefaultConfig();
    tb376fcStylusPalmInit(&palm);

    Tb376fcStylusPalmContact in[4]{}, out[4]{};
    uint8_t nOut = 0U;
    uint32_t sup = 0U;

    // 1. Long-resting palm finger #1 lands at t=1000ms (>1500ms before hover — proves NO ms cutoff!)
    in[0] = {1U, 1U, 0U, 0U, 10U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 1000ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 1U && out[0].trackingId == 1U && out[0].tipDown == 1U && out[0].cancelled == 0U);

    // 2. Stylus enters HOVER (inRange=1, tipDown=0) at t=2500ms while palm #1 is resting & palm #2 lands:
    //    Palm #1 MUST be UNCONDITIONALLY cancelled (tipDown=0, cancelled=1)! Palm #2 MUST be suppressed!
    in[0] = {1U, 1U, 0U, 0U, 10U, 0U, {0U, 0U}};
    in[1] = {2U, 1U, 1U, 0U, 12U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 1U, 0U, 2500ULL, in, 2U, out, &nOut, &sup);
    assert(nOut == 1U && out[0].trackingId == 1U && out[0].tipDown == 0U && out[0].cancelled == 1U);
    assert(out[0].reason == TB376FC_STYLUS_PALM_RSN_STYLUS_ACTIVE);
    assert(sup == 2U && palm.deliveredDownMask == 0U);

    // 3. Both resting palms lift while still hovering -> ZERO orphan Ups emitted!
    in[0] = {1U, 0U, 0U, 0U, 0U, 0U, {0U, 0U}};
    in[1] = {2U, 0U, 1U, 0U, 0U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 1U, 0U, 2550ULL, in, 2U, out, &nOut, &sup);
    assert(nOut == 0U && palm.suppressedMask == 0U && palm.deliveredDownMask == 0U);

    // 4. Stylus-only ink stroke (zero fingers during stroke!) synced via tb376fcStylusPalmSyncStylus:
    //    TipDown at t=3000, TipUp (to hover) at t=3200, HoverExit at t=3250.
    tb376fcStylusPalmSyncStylus(&palm, 1U, 1U, 3000ULL);
    assert(tb376fcStylusIsDoubleTapSuppressedPostInk(&palm, 1U, 3050ULL));  // Suppressed during active ink
    tb376fcStylusPalmSyncStylus(&palm, 1U, 0U, 3200ULL);  // tipUpMs = 3200
    assert(tb376fcStylusIsDoubleTapSuppressedPostInk(&palm, 0U, 3289ULL));  // <90ms post-ink suppressed
    assert(!tb376fcStylusIsDoubleTapSuppressedPostInk(&palm, 0U, 3290ULL)); // >=90ms allowed!
    tb376fcStylusPalmSyncStylus(&palm, 0U, 0U, 3250ULL);  // rangeExitMs = 3250

    // 200ms hoverTimeoutMs (3250+200=3450) blocks palm at t=3449ms!
    in[0] = {3U, 1U, 0U, 0U, 10U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3449ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && sup == 1U);
    in[0] = {3U, 0U, 0U, 0U, 0U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3455ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && palm.suppressedMask == 0U);

    // At t=3460ms (after 200ms grace, still inside 10s stylus session): small 2-finger pinch/zoom
    // enters 36ms pre-hover holdback and passes cleanly at t=3496ms!
    in[0] = {4U, 1U, 0U, 0U, 10U, 0U, {0U, 0U}};
    in[1] = {5U, 1U, 1U, 0U, 11U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3460ULL, in, 2U, out, &nOut, &sup);
    assert(nOut == 0U && sup == 0U && palm.pendingMask == ((1U << 3U) | (1U << 4U)));
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3496ULL, in, 2U, out, &nOut, &sup);
    assert(nOut == 2U && out[0].tipDown == 1U && out[1].tipDown == 1U && palm.pendingMask == 0U);

    // 5. palmMode=0 passes all contacts through even while stylusInRange==1 && stylusTipDown==1
    cfg.palmMode = 0U;
    in[0] = {6U, 1U, 0U, 0U, 80U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 1U, 1U, 3600ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 1U && out[0].trackingId == 6U && out[0].tipDown == 1U && sup == 0U);
}

// Suite 11: 3-Hall Magnetic Pen-Dock Power-Up Arming + 50ms Debouncer FSM (GPIO 157/78/129 Active-LOW)
static void testSuite11HallDockDebouncer() {
    assert(tb376fcStylusDockRawFromLevels(0x01U, 0xFFU, 0x03U) == 0U);  // All HIGH -> undocked
    assert(tb376fcStylusDockRawFromLevels(0xFEU, 0x01U, 0x01U) == 1U);  // pen1 LOW -> docked
    assert(tb376fcStylusDockRawFromLevels(0x01U, 0x00U, 0x01U) == 1U);  // pen2 LOW -> docked
    assert(tb376fcStylusDockRawFromLevels(0x01U, 0x01U, 0x02U) == 1U);  // pen3 bit0=0 -> docked
    assert(tb376fcStylusDockAllHigh(0x01U, 0x01U, 0x01U) == 1U);
    assert(tb376fcStylusDockAllHigh(0x00U, 0x01U, 0x01U) == 0U);

    Tb376fcStylusDockState d{};
    uint8_t changed = 0U, stable = 0U, justArmed = 0U;
    tb376fcStylusDockInitUnarmed(&d);

    // Pre-sensor_vddio boot state raw=(0,0,0) MUST stay unarmed (ZERO false dock=1 / ZERO 7E/01!)
    tb376fcStylusDockStepLevels(&d, 0U, 0U, 0U, 100ULL, &changed, &stable, &justArmed);
    assert(d.armed == 0U && changed == 0U && stable == 0U && justArmed == 0U);
    tb376fcStylusDockStepLevels(&d, 0U, 0U, 0U, 500ULL, &changed, &stable, &justArmed);
    assert(d.armed == 0U && changed == 0U && stable == 0U && justArmed == 0U);

    // Transient <50ms (1,1,1) glitch must NOT arm
    tb376fcStylusDockStepLevels(&d, 1U, 1U, 1U, 600ULL, &changed, &stable, &justArmed);
    assert(d.armed == 0U && justArmed == 0U);
    tb376fcStylusDockStepLevels(&d, 1U, 1U, 1U, 630ULL, &changed, &stable, &justArmed);
    assert(d.armed == 0U && justArmed == 0U);
    tb376fcStylusDockStepLevels(&d, 0U, 0U, 0U, 640ULL, &changed, &stable, &justArmed);
    assert(d.armed == 0U && d.glitchesRejected == 1U);

    // Sustained 50ms (1,1,1) after sensor_vddio rises arms ONCE with stableDocked=0, changed=0!
    tb376fcStylusDockStepLevels(&d, 1U, 1U, 1U, 1000ULL, &changed, &stable, &justArmed);
    assert(d.armed == 0U && justArmed == 0U);
    tb376fcStylusDockStepLevels(&d, 1U, 1U, 1U, 1049ULL, &changed, &stable, &justArmed);
    assert(d.armed == 0U && justArmed == 0U);
    tb376fcStylusDockStepLevels(&d, 1U, 1U, 1U, 1050ULL, &changed, &stable, &justArmed);
    assert(d.armed == 1U && justArmed == 1U && changed == 0U && stable == 0U);

    // 30ms transient magnetic bounce rejected once armed
    tb376fcStylusDockStepLevels(&d, 0U, 1U, 1U, 1200ULL, &changed, &stable, &justArmed);
    assert(changed == 0U && stable == 0U && justArmed == 0U);
    tb376fcStylusDockStepLevels(&d, 0U, 1U, 1U, 1230ULL, &changed, &stable, &justArmed);
    assert(changed == 0U && stable == 0U);
    tb376fcStylusDockStepLevels(&d, 1U, 1U, 1U, 1235ULL, &changed, &stable, &justArmed);
    assert(changed == 0U && stable == 0U && d.glitchesRejected == 2U);

    // Sustained 50ms dock fires changed=1 ONCE
    tb376fcStylusDockStepLevels(&d, 1U, 0U, 1U, 2000ULL, &changed, &stable, &justArmed);
    assert(changed == 0U && stable == 0U);
    tb376fcStylusDockStepLevels(&d, 1U, 0U, 1U, 2049ULL, &changed, &stable, &justArmed);
    assert(changed == 0U && stable == 0U);
    tb376fcStylusDockStepLevels(&d, 1U, 0U, 1U, 2050ULL, &changed, &stable, &justArmed);
    assert(changed == 1U && stable == 1U && d.transitions == 1U);
    tb376fcStylusDockStepLevels(&d, 1U, 0U, 1U, 2100ULL, &changed, &stable, &justArmed);
    assert(changed == 0U && stable == 1U);

    // Undock after 50ms
    tb376fcStylusDockStepLevels(&d, 1U, 1U, 1U, 3000ULL, &changed, &stable, &justArmed);
    assert(changed == 0U && stable == 1U);
    tb376fcStylusDockStepLevels(&d, 1U, 1U, 1U, 3050ULL, &changed, &stable, &justArmed);
    assert(changed == 1U && stable == 0U && d.transitions == 2U);
}

// Suite 12: Boot-Arg Parser, Passive HID Descriptor Integrity & ProMotion 250ms Tail
static void testSuite12BootArgsDescriptorAndProMotion() {
    Tb376fcStylusConfig cfg = tb376fcStylusDefaultConfig();
    assert(cfg.enabled == 1U && cfg.initMode == 1U && cfg.palmMode == 1U &&
           cfg.btnMap == 0U && cfg.tiltFlip == 0U && cfg.spiSqueeze == 0U);

    assert(tb376fcStylusApplyBootArg(&cfg, "tb376fc-stylus", 0U));
    assert(cfg.enabled == 0U);
    assert(tb376fcStylusApplyBootArg(&cfg, "tb376fc-stylus-init", 99U));
    assert(cfg.initMode == TB376FC_STYLUS_INIT_ACTIVE);  // Sanitized!
    assert(tb376fcStylusApplyBootArg(&cfg, "tb376fc-stylus-btn-map", 2U));
    assert(cfg.btnMap == 2U);
    assert(tb376fcStylusApplyBootArg(&cfg, "tb376fc-stylus-tilt-flip", 0xFFU));
    assert(cfg.tiltFlip == 3U);
    assert(!tb376fcStylusApplyBootArg(&cfg, "unknown-arg", 1U));

    // Verify 49-byte passive 0x0D/0x20 HID descriptor structure
    static_assert(sizeof(kTb376fcStylusPassiveHidDesc) == 49U, "49B passive descriptor");
    assert(kTb376fcStylusPassiveHidDesc[0] == 0x05U && kTb376fcStylusPassiveHidDesc[1] == 0x0DU);
    assert(kTb376fcStylusPassiveHidDesc[2] == 0x09U && kTb376fcStylusPassiveHidDesc[3] == 0x20U);
    assert(kTb376fcStylusPassiveHidDesc[47] == 0xC0U && kTb376fcStylusPassiveHidDesc[48] == 0xC0U);

    // ProMotion 250ms tail hook
    assert(tb376fcStylusIsPromoActive(0U, 0ULL, 1000000000ULL) == 0U);
    assert(tb376fcStylusIsPromoActive(1U, 1000000000ULL, 5000000000ULL) == 1U);
    assert(tb376fcStylusIsPromoActive(0U, 1000000000ULL, 1249999999ULL) == 1U);
    assert(tb376fcStylusIsPromoActive(0U, 1000000000ULL, 1250000000ULL) == 0U);
}

// Suite 13: Dense 100-Point Full-Panel Zero-Offset Coordinate Parity vs Finger Touch (dispRot=270)
static void testSuite13ZeroOffsetFullGridParity() {
    double maxErrX = 0.0;
    double maxErrY = 0.0;
    for (uint32_t ix = 0U; ix < 10U; ++ix) {
        for (uint32_t iy = 0U; iy < 10U; ++iy) {
            const uint16_t rawX = static_cast<uint16_t>((ix * TB376FC_STYLUS_RAW_MAX_X) / 9U);
            const uint16_t rawY = static_cast<uint16_t>((iy * TB376FC_STYLUS_RAW_MAX_Y) / 9U);
            int32_t xQ16 = 0, yQ16 = 0;
            uint16_t dispX = 0U, dispY = 0U;
            tb376fcStylusMapCoordsQ16(rawX, rawY, 270U, true, 3504U, 2190U, 0U, &xQ16, &yQ16, &dispX, &dispY);

            uint16_t hx = 0U, hy = 0U;
            tb376fcTouchFilterMapScreenToHid(dispX, dispY, 3504U, 2190U, 270U, 65535U, 65535U, &hx, &hy);
            const double ex = std::fabs((static_cast<double>(xQ16) / 65536.0 - static_cast<double>(hx) / 65535.0) * 2190.0);
            const double ey = std::fabs((static_cast<double>(yQ16) / 65536.0 - static_cast<double>(hy) / 65535.0) * 3504.0);
            if (ex > maxErrX) maxErrX = ex;
            if (ey > maxErrY) maxErrY = ey;
        }
    }
    assert(maxErrX <= 1.01);
    assert(maxErrY <= 1.01);
}

// Suite 14: Rev4 BigPalm Area, 10s Stylus Session 36ms Pre-Hover Defer, Multi-Contact & FW-Drop Cancel
static void testSuite14Rev4PalmAreaDeferAndMultiCancel() {
    Tb376fcStylusPalmState palm{};
    Tb376fcStylusConfig cfg = tb376fcStylusDefaultConfig();
    assert(cfg.palmAreaHard == TB376FC_STYLUS_PALM_AREA_HARD_DEFAULT);
    assert(cfg.palmAreaSession == TB376FC_STYLUS_PALM_AREA_SESSION_DEFAULT);
    static_assert(TB376FC_STYLUS_DOCK_POST_INIT_SETTLE_MS == 20ULL, "20ms post-init settle");
    tb376fcStylusPalmInit(&palm);

    Tb376fcStylusPalmContact in[4]{}, out[4]{};
    uint8_t nOut = 0U;
    uint32_t sup = 0U;

    // 1. Outside stylus session: normal fingertip (area=12) passes at 0ms latency, BigPalm (area=28) suppressed!
    in[0] = {1U, 1U, 0U, 0U, 12U, 0U, {0U, 0U}};
    in[1] = {2U, 1U, 1U, 0U, 28U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 1000ULL, in, 2U, out, &nOut, &sup);
    assert(nOut == 1U && out[0].trackingId == 1U && out[0].tipDown == 1U && out[0].cancelled == 0U);
    assert(sup == 1U && palm.areaRejectedCount == 1U);

    // 2. Delivered contact #1 expands into BigPalm (area 12 -> 32) -> immediately cancelled with BIG_AREA!
    in[0] = {1U, 1U, 0U, 0U, 32U, 0U, {0U, 0U}};
    in[1] = {2U, 0U, 1U, 0U, 0U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 1020ULL, in, 2U, out, &nOut, &sup);
    assert(nOut == 1U && out[0].trackingId == 1U && out[0].tipDown == 0U && out[0].cancelled == 1U);
    assert(out[0].reason == TB376FC_STYLUS_PALM_RSN_BIG_AREA);
    in[0] = {1U, 0U, 0U, 0U, 0U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 1030ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && palm.suppressedMask == 0U && palm.deliveredDownMask == 0U);

    // 3. Multi-contact resting fingers (#3, #4) BOTH cancelled on hover-enter, AND FW-dropped #5 cancelled!
    in[0] = {3U, 1U, 0U, 0U, 10U, 0U, {0U, 0U}};
    in[1] = {4U, 1U, 1U, 0U, 11U, 0U, {0U, 0U}};
    in[2] = {5U, 1U, 2U, 0U, 12U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 2000ULL, in, 3U, out, &nOut, &sup);
    assert(nOut == 3U && palm.deliveredDownMask == ((1U << 2U) | (1U << 3U) | (1U << 4U)));
    // Stylus enters hover: #3 and #4 still down, #5 dropped by NT36536 FW (tipDown=0) -> ALL 3 cancelled!
    in[0] = {3U, 1U, 0U, 0U, 10U, 0U, {0U, 0U}};
    in[1] = {4U, 1U, 1U, 0U, 11U, 0U, {0U, 0U}};
    in[2] = {5U, 0U, 2U, 0U, 0U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 1U, 0U, 2050ULL, in, 3U, out, &nOut, &sup);
    assert(nOut == 3U);
    assert(out[0].trackingId == 3U && out[0].cancelled == 1U && out[0].tipDown == 0U);
    assert(out[1].trackingId == 4U && out[1].cancelled == 1U && out[1].tipDown == 0U);
    assert(out[2].trackingId == 5U && out[2].cancelled == 1U && out[2].tipDown == 0U);
    assert(palm.deliveredDownMask == 0U);
    in[0] = {3U, 0U, 0U, 0U, 0U, 0U, {0U, 0U}};
    in[1] = {4U, 0U, 1U, 0U, 0U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 2100ULL, in, 2U, out, &nOut, &sup);
    assert(nOut == 0U && palm.suppressedMask == 0U);

    // 4. Inside active 10s stylus session (t=3000ms, after 200ms hover grace):
    //    (a) Session-area palm (area=18) rejected immediately without Touch Began!
    in[0] = {6U, 1U, 0U, 0U, 18U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3000ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && sup == 1U && (palm.suppressedMask & (1U << 5U)) != 0U);
    in[0] = {6U, 0U, 0U, 0U, 0U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3010ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && palm.suppressedMask == 0U);

    //    (b) Roll-in palm starts small (area=12) at t=3100ms, expands to area=20 at t=3116ms -> silently dropped!
    in[0] = {7U, 1U, 0U, 0U, 12U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3100ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && (palm.pendingMask & (1U << 6U)) != 0U);
    in[0] = {7U, 1U, 0U, 0U, 20U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3116ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && sup == 1U && palm.pendingMask == 0U && (palm.suppressedMask & (1U << 6U)) != 0U);
    in[0] = {7U, 0U, 0U, 0U, 0U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3130ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && palm.suppressedMask == 0U);

    //    (c) Pre-hover palm lands small (area=10) at t=3200ms, pen enters hover at t=3224ms -> ZERO Touch Began!
    in[0] = {8U, 1U, 0U, 0U, 10U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3200ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && (palm.pendingMask & (1U << 7U)) != 0U);
    tb376fcStylusPalmFilterStep(&palm, &cfg, 1U, 0U, 3224ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && sup == 1U && palm.pendingMask == 0U && (palm.suppressedMask & (1U << 7U)) != 0U);
    in[0] = {8U, 0U, 0U, 0U, 0U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3250ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && palm.suppressedMask == 0U);

    //    (d) Brief 20ms stray brush during stylus session lifted before 36ms -> silently dropped!
    in[0] = {9U, 1U, 0U, 0U, 10U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3600ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && (palm.pendingMask & (1U << 8U)) != 0U);
    in[0] = {9U, 0U, 0U, 0U, 0U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 3620ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 0U && sup == 1U && palm.pendingMask == 0U);

    // 5. After 10s stylus session expires (lastActive=3224, t=13224): small finger lands at 0ms latency!
    in[0] = {10U, 1U, 0U, 0U, 10U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 13224ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 1U && out[0].trackingId == 10U && out[0].tipDown == 1U && palm.pendingMask == 0U);

    // 6. Boot-arg overrides for palm-area & palm-sarea (0 disables area rejection cleanly)
    assert(tb376fcStylusApplyBootArg(&cfg, "tb376fc-stylus-palm-area", 0U));
    assert(tb376fcStylusApplyBootArg(&cfg, "tb376fc-stylus-palm-sarea", 0U));
    assert(cfg.palmAreaHard == 0U && cfg.palmAreaSession == 0U);
    in[0] = {1U, 1U, 0U, 0U, 99U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 13300ULL, in, 1U, out, &nOut, &sup);
    assert(nOut == 1U && out[0].trackingId == 1U && out[0].tipDown == 1U && sup == 0U);
}

// Suite 15: Locked Dock SPI 0x7E Dispatch Gate vs LPWG Sleep & Resume Init Ordering
static void testSuite15DockSpiLockAndOrderingGate() {
    // 1. Blocked if not pending, unarmed, or SPI not ready
    assert(tb376fcStylusShouldDispatchDockSpi(0U, 1U, 1U, 1U, 0U, 0U, 0U, 1000ULL, 900ULL) == 0U);
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 0U, 1U, 1U, 0U, 0U, 0U, 1000ULL, 900ULL) == 0U);
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 1U, 0U, 1U, 0U, 0U, 0U, 1000ULL, 900ULL) == 0U);

    // 2. Blocked during display sleep / pending sleep hook / LPWG SPI silence
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 1U, 1U, 0U, 0U, 0U, 0U, 1000ULL, 900ULL) == 0U);
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 1U, 1U, 1U, 1U, 0U, 0U, 1000ULL, 900ULL) == 0U);
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 1U, 1U, 1U, 0U, 1U, 0U, 1000ULL, 900ULL) == 0U);

    // 3. Blocked while stylus 0x7B resume reinit is still pending or within 20ms post-init settle
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 1U, 1U, 1U, 0U, 0U, 1U, 1000ULL, 900ULL) == 0U);
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 1U, 1U, 1U, 0U, 0U, 0U, 1019ULL, 1000ULL) == 0U);
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 1U, 1U, 1U, 0U, 0U, 0U, 999ULL, 1000ULL) == 0U);

    // 4. Permitted once awake, unsilenced, reinit complete, and >= 20ms post-init settle (or initMode=0 -> lastInitMs=0)
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 1U, 1U, 1U, 0U, 0U, 0U, 1020ULL, 1000ULL) == 1U);
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 1U, 1U, 1U, 0U, 0U, 0U, 500ULL, 0ULL) == 1U);

    // 5. Async resume path: immediate tick after resume init (nowMs == lastInitMs) defers 7E cleanly without blocking
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 1U, 1U, 1U, 0U, 0U, 0U, 1000ULL, 1000ULL) == 0U);
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 1U, 1U, 1U, 0U, 0U, 0U, 1019ULL, 1000ULL) == 0U);
    assert(tb376fcStylusShouldDispatchDockSpi(1U, 1U, 1U, 1U, 0U, 0U, 0U, 1020ULL, 1000ULL) == 1U);

    // 6. Terminal ABI prologue mismatch fail-closed sync gate: stops 1 Hz IORegistry churn & preserves 0 Hz S2Idle
    assert(tb376fcStylusIsSyncComplete(0U, 0U, 0U) == 0U);
    assert(tb376fcStylusIsSyncComplete(0U, 0U, 1U) == 0U);
    assert(tb376fcStylusIsSyncComplete(1U, 1U, 0U) == 0U);
    assert(tb376fcStylusIsSyncComplete(1U, 1U, 1U) == 1U);
    assert(tb376fcStylusIsSyncComplete(1U, 0U, 0U) == 1U);
    assert(tb376fcStylusIsSyncComplete(1U, 0U, 1U) == 1U);
    const bool needStylusSyncOnAbiMismatch = (tb376fcStylusIsSyncComplete(1U, 0U, 1U) == 0U);
    assert(!needStylusSyncOnAbiMismatch);
    assert(tb376fcTddiShouldSleepIndefinitely(
        true, TB376FC_TDDI_STATE_DEEP_SLEEP, false, true, false, needStylusSyncOnAbiMismatch));
}

}  // namespace

int main() {
    testSuite1PacketFramingAndGuards();
    testSuite2ControlSubPacketsAndWatchdog();
    testSuite3HostCmdEncoderAndAck();
    testSuite4CoordinateMapping();
    testSuite5TiltToPolarExhaustive();
    testSuite6PressureAndContinuousHoverZ();
    testSuite7EventMaskTransitionMatrix();
    testSuite8BleGestureMapper();
    testSuite9SpiBarrelFallback();
    testSuite10Layer1PalmRejection();
    testSuite11HallDockDebouncer();
    testSuite12BootArgsDescriptorAndProMotion();
    testSuite13ZeroOffsetFullGridParity();
    testSuite14Rev4PalmAreaDeferAndMultiCancel();
    testSuite15DockSpiLockAndOrderingGate();
    std::printf("PASS [test_stylus]: all 15 AP501U stylus suites passed (ASan+UBSan)!\n");
    return 0;
}
