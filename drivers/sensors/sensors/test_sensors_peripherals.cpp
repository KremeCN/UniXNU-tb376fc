// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 ASan+UBSan test suite for Track 11 (Tb376fcSensorsAndPeripherals).

#include "Tb376fcSensorsAndPeripherals.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>

#define CHECK(cond)                                                                     \
    do {                                                                                \
        if (!(cond)) {                                                                  \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);      \
            std::exit(1);                                                               \
        }                                                                               \
    } while (0)

namespace {

struct MockRoHw {
    std::map<uint64_t, uint32_t> regs;
    uint32_t readCount{0U};

    void setGpioLevel(uint32_t gpio, uint8_t level, uint32_t cfg = 0U) {
        uint64_t cfgPa = 0ULL, inPa = 0ULL;
        CHECK(tb376fc_hid2_tlmm_gpio_phys(gpio, TB376FC_HID2_TLMM_CFG_OFF, &cfgPa) == TB376FC_HID2_OK);
        CHECK(tb376fc_hid2_tlmm_gpio_phys(gpio, TB376FC_HID2_TLMM_IN_OUT_OFF, &inPa) == TB376FC_HID2_OK);
        regs[cfgPa] = cfg;
        regs[inPa] = level ? 1U : 0U;
    }

    void seedOpenBenchDefaults() {
        // Powered BU52053NVX + Tinno Hall defaults (active-low: 1=open/undocked, 0=closed/docked)
        setGpioLevel(TB376FC_HID2_GPIO_FOLIO_HALL, 1U, 0x00U); // gpio135: high when sensor_vddio powered & cover open
        setGpioLevel(TB376FC_HID2_GPIO_PEN1_HALL,  1U, 0x01U); // gpio157: in high
        setGpioLevel(TB376FC_HID2_GPIO_PEN2_HALL,  1U, 0x00U); // gpio78:  in high
        setGpioLevel(TB376FC_HID2_GPIO_PEN3_HALL,  1U, 0x00U); // gpio129: in high
        setGpioLevel(TB376FC_HID2_GPIO_POGO_PLUG,  1U, 0x01U); // gpio167: in high (undocked)
        setGpioLevel(TB376FC_HID2_GPIO_POGO_WAKE,  1U, 0x03U); // gpio76:  in high
        setGpioLevel(TB376FC_HID2_GPIO_POGO_PWR_EN,0U, 0x00U); // gpio79:  out low
        setGpioLevel(TB376FC_HID2_GPIO_POGO_PUPD,  1U, 0x03U); // gpio180: in high
        setGpioLevel(TB376FC_HID2_GPIO_POGO_UART_TX, 1U, 0x07U);
        setGpioLevel(TB376FC_HID2_GPIO_POGO_UART_RX, 1U, 0x04U);
        regs[TB376FC_HID2_POGO_UART_SE_PHYS + TB376FC_HID2_GENI_FW_REV_RO_OFF] = 0x00020200U;
        regs[TB376FC_HID2_POGO_UART_SE_PHYS + TB376FC_HID2_GENI_STATUS_OFF]    = 0x00041000U;
    }

    static int readCb(void *rawCtx, uint64_t pa, uint32_t *outVal) {
        MockRoHw *self = static_cast<MockRoHw *>(rawCtx);
        if (!self || !outVal || tb376fc_hid2_is_forbidden_phys_range(pa, 4ULL) != 0) {
            return -1;
        }
        self->readCount++;
        auto it = self->regs.find(pa);
        if (it == self->regs.end()) {
            return -1;
        }
        *outVal = it->second;
        return 0;
    }
};

void buildStylusCascadePkt(uint8_t pkt[TB376FC_HID2_NT36536_CASCADE_BYTES],
                           uint8_t fmt, uint16_t rawX, uint16_t rawY,
                           uint16_t pressure, int8_t tiltX, int8_t tiltY,
                           uint16_t dist, uint8_t btnInfo, uint8_t batt) {
    std::memset(pkt, 0, TB376FC_HID2_NT36536_CASCADE_BYTES);
    uint8_t *p = &pkt[TB376FC_HID2_NT36536_PEN_OFFSET];
    p[0]  = fmt;
    p[1]  = static_cast<uint8_t>((rawX >> 8U) & 0xFFU);
    p[2]  = static_cast<uint8_t>(rawX & 0xFFU);
    p[3]  = static_cast<uint8_t>((rawY >> 8U) & 0xFFU);
    p[4]  = static_cast<uint8_t>(rawY & 0xFFU);
    p[5]  = static_cast<uint8_t>((pressure >> 8U) & 0xFFU);
    p[6]  = static_cast<uint8_t>(pressure & 0xFFU);
    p[7]  = static_cast<uint8_t>(tiltX);
    p[8]  = static_cast<uint8_t>(tiltY);
    p[9]  = static_cast<uint8_t>((dist >> 8U) & 0xFFU);
    p[10] = static_cast<uint8_t>(dist & 0xFFU);
    p[11] = btnInfo;
    p[12] = batt;
    p[13] = tb376fc_hid2_stylus_compute_checksum(p, TB376FC_HID2_NT36536_PEN_BYTES);
}

void testBootModeAndForbiddenRanges() {
    CHECK(tb376fc_hid2_resolve_boot_mode(0, 0U, 0, 0U) == TB376FC_HID2_MODE_OFF);
    CHECK(tb376fc_hid2_resolve_boot_mode(1, 0U, 1, 0U) == TB376FC_HID2_MODE_OFF);
    CHECK(tb376fc_hid2_resolve_boot_mode(1, 1U, 0, 0U) == TB376FC_HID2_MODE_ACTIVE);
    // Probe strictly overrides active
    CHECK(tb376fc_hid2_resolve_boot_mode(1, 1U, 1, 1U) == TB376FC_HID2_MODE_PROBE_RO);
    CHECK(tb376fc_hid2_resolve_boot_mode(0, 0U, 1, 1U) == TB376FC_HID2_MODE_PROBE_RO);

    // Forbidden physical ranges including byteLen == 0 & u64 overflow
    CHECK(tb376fc_hid2_is_forbidden_phys_range(0x0f000000ULL, 0ULL) == 1);
    CHECK(tb376fc_hid2_is_forbidden_phys_range(0x0f0ffffcULL, 4ULL) == 1);
    CHECK(tb376fc_hid2_is_forbidden_phys_range(0xfc800000ULL, 0ULL) == 1);
    CHECK(tb376fc_hid2_is_forbidden_phys_range(0xfcffffffULL, 0ULL) == 1);
    CHECK(tb376fc_hid2_is_forbidden_phys_range(0xfc7ffffeULL, 4ULL) == 1);
    CHECK(tb376fc_hid2_is_forbidden_phys_range(0x9f4110000ULL, 0ULL) == 1);
    CHECK(tb376fc_hid2_is_forbidden_phys_range(0x9ffffffffULL, 1ULL) == 1);
    CHECK(tb376fc_hid2_is_forbidden_phys_range(0xfffffffffffffff0ULL, 0x20ULL) == 1);

    // Allowed backed regions
    CHECK(tb376fc_hid2_is_forbidden_phys_range(0x0f100000ULL, 0x00b00000ULL) == 0);
    CHECK(tb376fc_hid2_is_forbidden_phys_range(0x0089c000ULL, 0x4000ULL) == 0);
    CHECK(tb376fc_hid2_is_forbidden_phys_range(0xfd000000ULL, 0x1000ULL) == 0);
}

void testHidReportDescriptorsAndForbiddenMenu() {
    Tb376fcHid2DescInfo info{};
    CHECK(tb376fc_hid2_validate_report_descriptor(
              tb376fc_hid2_hall_report_descriptor, sizeof(tb376fc_hid2_hall_report_descriptor), &info) == TB376FC_HID2_OK);
    CHECK(info.applicationCollections == 1U && info.totalInputBits == 8U && info.consumerMenuDetected == 0U);
    // Verify exact 24A446 BKSmartCoverHIDEventProcessor Usage Page 0xFF09 & Usage 0x01
    CHECK(tb376fc_hid2_hall_report_descriptor[9] == 0x06U &&
          tb376fc_hid2_hall_report_descriptor[10] == 0x09U &&
          tb376fc_hid2_hall_report_descriptor[11] == 0xFFU);

    CHECK(tb376fc_hid2_validate_report_descriptor(
              tb376fc_hid2_als_report_descriptor, sizeof(tb376fc_hid2_als_report_descriptor), &info) == TB376FC_HID2_OK);
    CHECK(info.applicationCollections == 1U && info.totalInputBits == 80U && info.consumerMenuDetected == 0U);
    uint8_t alsDevRep[TB376FC_HID2_ALS_REPORT_BYTES];
    CHECK(tb376fc_hid2_build_als_device_report(450U, 5500U, 3127U, 3290U, alsDevRep) == TB376FC_HID2_OK);
    CHECK(alsDevRep[0] == TB376FC_HID2_ALS_REPORT_ID && alsDevRep[1] == 0xC2U && alsDevRep[2] == 0x01U);

    CHECK(tb376fc_hid2_validate_report_descriptor(
              tb376fc_hid2_stylus_report_descriptor, sizeof(tb376fc_hid2_stylus_report_descriptor), &info) == TB376FC_HID2_OK);
    CHECK(info.applicationCollections == 1U && info.totalInputBits == 96U && info.consumerMenuDetected == 0U);
    CHECK(tb376fc_hid2_validate_report_descriptor(
              tb376fc_hid2_stylus_full_panel_report_descriptor,
              sizeof(tb376fc_hid2_stylus_full_panel_report_descriptor), &info) == TB376FC_HID2_OK);
    CHECK(info.applicationCollections == 1U && info.totalInputBits == 96U && info.consumerMenuDetected == 0U);

    size_t sLen = 0U;
    const uint8_t *safeDesc = tb376fc_hid2_stylus_descriptor_for_viewport(TB376FC_HID2_VIEWPORT_SAFE_GOP, &sLen);
    CHECK(safeDesc == tb376fc_hid2_stylus_report_descriptor && sLen == TB376FC_HID2_STYLUS_DESC_BYTES);
    // Verify SAFE_GOP Y Logical Maximum = 1589 (0x26, 0x35, 0x06 preceding 0x09, 0x31 Usage Y at [53..57])
    CHECK(safeDesc[53] == 0x26U && safeDesc[54] == 0x35U && safeDesc[55] == 0x06U &&
          safeDesc[56] == 0x09U && safeDesc[57] == 0x31U);

    const uint8_t *fullDesc = tb376fc_hid2_stylus_descriptor_for_viewport(TB376FC_HID2_VIEWPORT_FULL_PANEL, &sLen);
    CHECK(fullDesc == tb376fc_hid2_stylus_full_panel_report_descriptor && sLen == TB376FC_HID2_STYLUS_DESC_BYTES);
    // Verify FULL_PANEL Y Logical Maximum = 2189 (0x26, 0x8D, 0x08 preceding 0x09, 0x31 Usage Y at [53..57])
    CHECK(fullDesc[53] == 0x26U && fullDesc[54] == 0x8DU && fullDesc[55] == 0x08U &&
          fullDesc[56] == 0x09U && fullDesc[57] == 0x31U);
    CHECK(tb376fc_hid2_stylus_descriptor_for_viewport(99, &sLen) == nullptr && sLen == 0U);

    CHECK(tb376fc_hid2_validate_report_descriptor(
              tb376fc_hid2_qsh_report_descriptor, sizeof(tb376fc_hid2_qsh_report_descriptor), &info) == TB376FC_HID2_OK);
    CHECK(info.applicationCollections == 1U && info.reportIdCount == 3U && info.totalInputBits == (56U + 96U + 80U));

    CHECK(tb376fc_hid2_validate_report_descriptor(
              tb376fc_hid2_pogo_report_descriptor, sizeof(tb376fc_hid2_pogo_report_descriptor), &info) == TB376FC_HID2_OK);
    CHECK(info.applicationCollections == 3U && info.reportIdCount == 3U && info.consumerMenuDetected == 0U);

    // Adversarial descriptor declaring Consumer Menu 0x0C / 0x40 directly
    const uint8_t badDirect[] = {
        0x05U, 0x0CU, 0x09U, 0x01U, 0xA1U, 0x01U,
        0x15U, 0x00U, 0x25U, 0x01U, 0x75U, 0x08U, 0x95U, 0x01U,
        0x09U, 0x40U, 0x81U, 0x02U, 0xC0U
    };
    CHECK(tb376fc_hid2_validate_report_descriptor(badDirect, sizeof(badDirect), &info) ==
          TB376FC_HID2_ERR_FORBIDDEN_USAGE);
    CHECK(info.consumerMenuDetected == 1U);

    // Adversarial descriptor declaring Consumer Menu 0x0C / 0x40 via UsageMin..UsageMax range
    const uint8_t badRange[] = {
        0x05U, 0x0CU, 0x09U, 0x01U, 0xA1U, 0x01U,
        0x15U, 0x00U, 0x25U, 0x01U, 0x75U, 0x01U, 0x95U, 0x08U,
        0x19U, 0x3CU, 0x29U, 0x43U, 0x81U, 0x02U, 0xC0U
    };
    CHECK(tb376fc_hid2_validate_report_descriptor(badRange, sizeof(badRange), &info) ==
          TB376FC_HID2_ERR_FORBIDDEN_USAGE);

    // Unaligned 7-bit report must fail
    const uint8_t badBits[] = {
        0x05U, 0x0CU, 0x09U, 0x01U, 0xA1U, 0x01U,
        0x15U, 0x00U, 0x25U, 0x01U, 0x75U, 0x01U, 0x95U, 0x07U,
        0x09U, 0x30U, 0x81U, 0x02U, 0xC0U
    };
    CHECK(tb376fc_hid2_validate_report_descriptor(badBits, sizeof(badBits), nullptr) ==
          TB376FC_HID2_ERR_BAD_DESC);
}

void testHallDebounceAndRoSampling() {
    MockRoHw hw;
    hw.seedOpenBenchDefaults();
    Tb376fcHid2RoMmioOps ops{&hw, MockRoHw::readCb};

    Tb376fcHid2HallSample sample{};
    CHECK(tb376fc_hid2_hall_sample_ro(&ops, nullptr, &sample) == TB376FC_HID2_OK);
    CHECK(sample.rawMask == 0U); // Open-bench: cover open & pens undocked!

    Tb376fcHid2HallState st{};
    CHECK(tb376fc_hid2_hall_init(&st, nullptr, sample.rawMask, 1000ULL) == TB376FC_HID2_OK);

    // Close cover (active-low -> 0) at t=1010ms, bounce open (-> 1) at t=1020ms (<25ms debounce) -> glitch rejected!
    hw.setGpioLevel(TB376FC_HID2_GPIO_FOLIO_HALL, 0U);
    CHECK(tb376fc_hid2_hall_sample_ro(&ops, nullptr, &sample) == TB376FC_HID2_OK);
    int changed = 0;
    uint8_t stable = 0xFFU;
    CHECK(tb376fc_hid2_hall_step(&st, sample.rawMask, 1010ULL, &changed, &stable) == TB376FC_HID2_OK);
    CHECK(changed == 0 && stable == 0U);

    hw.setGpioLevel(TB376FC_HID2_GPIO_FOLIO_HALL, 1U);
    CHECK(tb376fc_hid2_hall_sample_ro(&ops, nullptr, &sample) == TB376FC_HID2_OK);
    CHECK(tb376fc_hid2_hall_step(&st, sample.rawMask, 1020ULL, &changed, &stable) == TB376FC_HID2_OK);
    CHECK(changed == 0 && stable == 0U && st.glitchRejectedCount == 1U);

    // Sustained cover close (active-low -> 0) + Pen1 magnetic dock (>=25ms) -> transitions cleanly
    hw.setGpioLevel(TB376FC_HID2_GPIO_FOLIO_HALL, 0U);
    hw.setGpioLevel(TB376FC_HID2_GPIO_PEN1_HALL, 0U); // active-low magnet present
    CHECK(tb376fc_hid2_hall_sample_ro(&ops, nullptr, &sample) == TB376FC_HID2_OK);
    CHECK(tb376fc_hid2_hall_step(&st, sample.rawMask, 1100ULL, &changed, &stable) == TB376FC_HID2_OK);
    CHECK(changed == 0);
    CHECK(tb376fc_hid2_hall_step(&st, sample.rawMask, 1126ULL, &changed, &stable) == TB376FC_HID2_OK);
    CHECK(changed == 1);
    const uint8_t expMask = TB376FC_HID2_HALL_BIT_COVER_CLOSED |
                            TB376FC_HID2_HALL_BIT_FLAP1_CLOSED |
                            TB376FC_HID2_HALL_BIT_FOLIO_ATTACH |
                            TB376FC_HID2_HALL_BIT_PEN1_DOCKED;
    CHECK(stable == expMask);

    // Single-HES 0xFF09/0x01 HID report carries ONLY bit 0 (1=closed, 0=open)
    uint8_t rep[TB376FC_HID2_HALL_REPORT_BYTES];
    CHECK(tb376fc_hid2_hall_build_report(stable, rep) == TB376FC_HID2_OK);
    CHECK(rep[0] == TB376FC_HID2_HALL_REPORT_ID && rep[1] == 1U);
    CHECK(tb376fc_hid2_hall_build_report(TB376FC_HID2_HALL_BIT_PEN1_DOCKED, rep) == TB376FC_HID2_OK);
    CHECK(rep[0] == TB376FC_HID2_HALL_REPORT_ID && rep[1] == 0U);
}

void testNt36536StylusDecoder() {
    uint8_t pkt[TB376FC_HID2_NT36536_CASCADE_BYTES];
    Tb376fcHid2StylusFrame f{};

    // 1. Hover at center (rawX=10950 -> fullY=2189-1095=1094 -> safeY=494; rawY=17520 -> X=1752)
    buildStylusCascadePkt(pkt, 0x01U, 10950U, 17520U, 0U, -15, 22, 420U, 0x01U, 88U);
    CHECK(tb376fc_hid2_stylus_decode_nt36536_packet(pkt, sizeof(pkt), TB376FC_HID2_VIEWPORT_SAFE_GOP, 1, &f) == TB376FC_HID2_OK);
    CHECK(f.inRange == 1U && f.tipSwitch == 0U && f.barrelSwitch == 1U && f.eraser == 0U);
    CHECK(f.x == 1752U && f.y == 494U && f.tiltX == -15 && f.tiltY == 22 && f.hoverDistance == 420U && f.batteryPct == 88U);

    // 2. Top-600 disp_rdump safe-viewport clamp (rawX=21900 -> fullY=0 -> clamped safeY=0!)
    buildStylusCascadePkt(pkt, 0x01U, 21900U, 35040U, 5000U, -120, 120, 0U, 0x06U, 150U);
    CHECK(tb376fc_hid2_stylus_decode_nt36536_packet(pkt, sizeof(pkt), TB376FC_HID2_VIEWPORT_SAFE_GOP, 1, &f) == TB376FC_HID2_OK);
    CHECK(f.x == 3503U && f.y == 0U && f.clampedToSafeViewport == 1U);
    CHECK(f.pressure == 4095U && f.tiltX == -90 && f.tiltY == 90 && f.batteryPct == 100U && f.barrelSwitch2 == 1U);

    // Bottom-right corner in both full-panel (2189) and safe-GOP (1589)
    buildStylusCascadePkt(pkt, 0x02U, 0U, 35040U, 2048U, 45, -45, 0U, 0x04U, 73U);
    CHECK(tb376fc_hid2_stylus_decode_nt36536_packet(pkt, sizeof(pkt), TB376FC_HID2_VIEWPORT_FULL_PANEL, 1, &f) == TB376FC_HID2_OK);
    CHECK(f.x == 3503U && f.y == 2189U && f.invert == 1U && f.eraser == 1U && f.tipSwitch == 1U);
    CHECK(tb376fc_hid2_stylus_decode_nt36536_packet(pkt, sizeof(pkt), TB376FC_HID2_VIEWPORT_SAFE_GOP, 1, &f) == TB376FC_HID2_OK);
    CHECK(f.x == 3503U && f.y == 1589U && f.clampedToSafeViewport == 0U);

    uint8_t rep[TB376FC_HID2_STYLUS_REPORT_BYTES];
    CHECK(tb376fc_hid2_stylus_build_report(&f, rep) == TB376FC_HID2_OK);
    CHECK(rep[0] == TB376FC_HID2_STYLUS_REPORT_ID && rep[12] == 73U);

    // Corrupt checksum & bad penFormatId rejected
    pkt[TB376FC_HID2_NT36536_PEN_OFFSET + 13U] ^= 0x55U;
    CHECK(tb376fc_hid2_stylus_decode_nt36536_packet(pkt, sizeof(pkt), TB376FC_HID2_VIEWPORT_SAFE_GOP, 1, &f) == TB376FC_HID2_ERR_BAD_CHECKSUM);
    buildStylusCascadePkt(pkt, 0x05U, 0U, 0U, 0U, 0, 0, 0U, 0U, 0U);
    CHECK(tb376fc_hid2_stylus_decode_nt36536_packet(pkt, sizeof(pkt), TB376FC_HID2_VIEWPORT_SAFE_GOP, 1, &f) == TB376FC_HID2_ERR_OUT_OF_RANGE);
}

void testQshSensorBridgeAndHwAbsent() {
    Tb376fcHid2QshState qsh{};
    tb376fc_hid2_qsh_init(&qsh);

    uint8_t accRep[TB376FC_HID2_QSH_ACCEL_REPORT_BYTES];
    uint8_t gyrRep[TB376FC_HID2_QSH_GYRO_REPORT_BYTES];
    uint8_t alsRep[TB376FC_HID2_QSH_ALS_REPORT_BYTES];
    // Strict HW_ABSENT before live packet
    CHECK(tb376fc_hid2_qsh_build_accel_report(&qsh, accRep) == TB376FC_HID2_ERR_HW_ABSENT);
    CHECK(tb376fc_hid2_qsh_build_gyro_report(&qsh, gyrRep) == TB376FC_HID2_ERR_HW_ABSENT);
    CHECK(tb376fc_hid2_qsh_build_als_report(&qsh, alsRep) == TB376FC_HID2_ERR_HW_ABSENT);

    // Adversarial sentinel / corrupt frames MUST NOT flip livePresent to 1
    uint8_t wire[64];
    size_t wlen = 0U;
    Tb376fcHid2QshImuPayload badImu{0x7fffffff, 0, 0, 0, 0, 0};
    CHECK(tb376fc_hid2_qsh_encode_packet(TB376FC_HID2_QSH_MSG_IMU,
                                         TB376FC_HID2_QSH_FLAG_ACCEL | TB376FC_HID2_QSH_FLAG_GYRO,
                                         1U, &badImu, sizeof(badImu), wire, sizeof(wire), &wlen) == TB376FC_HID2_OK);
    CHECK(tb376fc_hid2_qsh_feed_frame(&qsh, wire, wlen) == TB376FC_HID2_ERR_OUT_OF_RANGE);
    CHECK(qsh.livePresent == 0U);

    Tb376fcHid2QshAlsPayload badAls{0xFFFFFFFFU, 5000U, 3127U, 3290U, 0U};
    CHECK(tb376fc_hid2_qsh_encode_packet(TB376FC_HID2_QSH_MSG_ALS, TB376FC_HID2_QSH_FLAG_ALS,
                                         2U, &badAls, sizeof(badAls), wire, sizeof(wire), &wlen) == TB376FC_HID2_OK);
    CHECK(tb376fc_hid2_qsh_feed_frame(&qsh, wire, wlen) == TB376FC_HID2_ERR_OUT_OF_RANGE);
    CHECK(qsh.livePresent == 0U);

    // Valid IMU Landscape-Right (+1g X) + extreme clamped ALS (0xFFFFFFFE mlux -> 200000 lux, NO u32 wrap!)
    struct CombinedPay {
        Tb376fcHid2QshImuPayload imu;
        Tb376fcHid2QshAlsPayload als;
    } comb{{981000, -20000, 50000, -125000, 250000, -5000}, {0xFFFFFFFEU, 6504U, 3127U, 3290U, 0U}};
    CHECK(tb376fc_hid2_qsh_encode_packet(
              TB376FC_HID2_QSH_MSG_COMBINED,
              TB376FC_HID2_QSH_FLAG_ACCEL | TB376FC_HID2_QSH_FLAG_GYRO | TB376FC_HID2_QSH_FLAG_ALS,
              3U, &comb, sizeof(comb), wire, sizeof(wire), &wlen) == TB376FC_HID2_OK);
    // Corrupt CRC test first
    wire[wlen - 1U] ^= 0x01U;
    CHECK(tb376fc_hid2_qsh_feed_frame(&qsh, wire, wlen) == TB376FC_HID2_ERR_BAD_CHECKSUM);
    CHECK(qsh.livePresent == 0U);
    wire[wlen - 1U] ^= 0x01U;

    CHECK(tb376fc_hid2_qsh_feed_frame(&qsh, wire, wlen) == TB376FC_HID2_OK);
    CHECK(qsh.livePresent == 1U && qsh.accelMgX == 981 && qsh.illuminanceLux == 200000U);
    CHECK(qsh.orientation == TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT);
    CHECK(tb376fc_hid2_qsh_build_accel_report(&qsh, accRep) == TB376FC_HID2_OK);
    CHECK(tb376fc_hid2_qsh_build_gyro_report(&qsh, gyrRep) == TB376FC_HID2_OK);
    CHECK(tb376fc_hid2_qsh_build_als_report(&qsh, alsRep) == TB376FC_HID2_OK);

    // Check remaining orientations: Portrait, UpsideDown, LandscapeLeft, FaceUp, FaceDown + INT16_MIN UB check
    CHECK(tb376fc_hid2_compute_orientation(0, -1000, 0, 0) == TB376FC_HID2_ORIENT_PORTRAIT);
    CHECK(tb376fc_hid2_compute_orientation(0, 1000, 0, 0)  == TB376FC_HID2_ORIENT_PORTRAIT_UPSIDE_DOWN);
    CHECK(tb376fc_hid2_compute_orientation(-1000, 0, 0, 0) == TB376FC_HID2_ORIENT_LANDSCAPE_LEFT);
    CHECK(tb376fc_hid2_compute_orientation(0, 0, 1000, 0)  == TB376FC_HID2_ORIENT_FACE_UP);
    CHECK(tb376fc_hid2_compute_orientation(0, 0, -1000, 0) == TB376FC_HID2_ORIENT_FACE_DOWN);
    CHECK(tb376fc_hid2_compute_orientation(-32768, -32768, -32768, 0) == TB376FC_HID2_ORIENT_AMBIGUOUS);
}

void testPogoKeyboardProbeAndTranslator() {
    MockRoHw hw;
    hw.seedOpenBenchDefaults();
    Tb376fcHid2RoMmioOps ops{&hw, MockRoHw::readCb};

    Tb376fcHid2PogoProbeReport prep{};
    CHECK(tb376fc_hid2_pogo_probe_ro(&ops, &ops, &prep) == TB376FC_HID2_ERR_HW_ABSENT);
    CHECK(prep.physicallyDocked == 0U && prep.uartInspected == 1U);

    Tb376fcHid2PogoState pogo{};
    tb376fc_hid2_pogo_init(&pogo);
    uint8_t kbdRep[TB376FC_HID2_POGO_KBD_REPORT_BYTES];
    CHECK(tb376fc_hid2_pogo_build_kbd_report(&pogo, kbdRep) == TB376FC_HID2_ERR_HW_ABSENT);

    // Dock magnetically (GPIO167=0)
    hw.setGpioLevel(TB376FC_HID2_GPIO_POGO_PLUG, 0U);
    CHECK(tb376fc_hid2_pogo_probe_ro(&ops, &ops, &prep) == TB376FC_HID2_OK);
    tb376fc_hid2_pogo_set_plug_state(&pogo, 1);

    uint8_t hello[5] = {0x76U, 0x37U, 0x02U, 0x01U, 0x01U};
    uint8_t keys[9]  = {0x08U, 0x06U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
                        TB376FC_HID2_MEDIA_BRIGHTNESS_UP, TB376FC_HID2_FORBIDDEN_CONSUMER_MENU};
    uint8_t tpad[6]  = {0x01U, 0xDCU, 0xFFU, 0x30U, 0x00U, 0xFEU}; // btn1, dx=-36, dy=+48, wheel=-2

    std::vector<uint8_t> stream;
    uint8_t tmp[64];
    size_t flen = 0U;
    CHECK(tb376fc_hid2_pogo_encode_frame(TB376FC_HID2_POGO_PKT_DOCK_HELLO, hello, 5U, tmp, sizeof(tmp), &flen) == TB376FC_HID2_OK);
    stream.insert(stream.end(), tmp, tmp + flen);
    CHECK(tb376fc_hid2_pogo_encode_frame(TB376FC_HID2_POGO_PKT_KEY_STATE, keys, 9U, tmp, sizeof(tmp), &flen) == TB376FC_HID2_OK);
    stream.insert(stream.end(), tmp, tmp + flen);
    CHECK(tb376fc_hid2_pogo_encode_frame(TB376FC_HID2_POGO_PKT_TRACKPAD, tpad, 6U, tmp, sizeof(tmp), &flen) == TB376FC_HID2_OK);
    stream.insert(stream.end(), tmp, tmp + flen);

    // Feed 1 byte at a time across arbitrary UART FIFO chunk boundaries
    for (uint8_t b : stream) {
        CHECK(tb376fc_hid2_pogo_feed_bytes(&pogo, &b, 1U) == TB376FC_HID2_OK);
    }
    CHECK(pogo.handshakeComplete == 1U && pogo.framesOk == 3U && pogo.forbiddenMenuFiltered == 1U);

    uint8_t medRep[TB376FC_HID2_POGO_MEDIA_REPORT_BYTES];
    uint8_t tpRep[TB376FC_HID2_POGO_TPAD_REPORT_BYTES];
    CHECK(tb376fc_hid2_pogo_build_kbd_report(&pogo, kbdRep) == TB376FC_HID2_OK);
    CHECK(kbdRep[1] == 0x08U && kbdRep[3] == 0x06U);
    CHECK(tb376fc_hid2_pogo_build_media_report(&pogo, medRep) == TB376FC_HID2_OK);
    CHECK(medRep[1] == TB376FC_HID2_MEDIA_BRIGHTNESS_UP);
    CHECK(tb376fc_hid2_pogo_build_trackpad_report(&pogo, tpRep) == TB376FC_HID2_OK);
    CHECK(tpRep[1] == 0x01U && static_cast<int8_t>(tpRep[6]) == -2);

    // Undocking immediately returns to HW_ABSENT & clears stuck keys
    tb376fc_hid2_pogo_set_plug_state(&pogo, 0);
    CHECK(tb376fc_hid2_pogo_build_kbd_report(&pogo, kbdRep) == TB376FC_HID2_ERR_HW_ABSENT);
}

void testTopLevelLifecycleEntrypoints() {
    __atomic_store_n(&tb376fc_hid2_boot_mode, TB376FC_HID2_MODE_OFF, __ATOMIC_RELEASE);
    CHECK(tb376fc_hid2_probe() == TB376FC_HID2_ERR_DISABLED);
    CHECK(tb376fc_hid2_start() == TB376FC_HID2_ERR_DISABLED);

    __atomic_store_n(&tb376fc_hid2_boot_mode, TB376FC_HID2_MODE_ACTIVE, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_hid2_stylus_reports_sent, 0U, __ATOMIC_RELEASE);
    CHECK(tb376fc_hid2_ensure_registered() == 1);
    CHECK(tb376fc_hid2_start() == TB376FC_HID2_OK);

    // 10 normal finger-touch SPI frames (cascade[66] == 0x00 -> inRange == 0) before pen enters -> 0 reports!
    uint8_t idleCascade[TB376FC_HID2_NT36536_CASCADE_BYTES];
    std::memset(idleCascade, 0, sizeof(idleCascade));
    for (int i = 0; i < 10; ++i) {
        CHECK(tb376fc_hid2_feed_stylus_nt36536(idleCascade, sizeof(idleCascade)) == TB376FC_HID2_OK);
    }
    CHECK(__atomic_load_n(&tb376fc_hid2_stylus_reports_sent, __ATOMIC_ACQUIRE) == 0U);

    // 2 active stylus frames (inRange == 1) -> 2 reports emitted
    uint8_t cascade[TB376FC_HID2_NT36536_CASCADE_BYTES];
    buildStylusCascadePkt(cascade, 0x01U, 10000U, 20000U, 1500U, 10, -10, 0U, 0x04U, 95U);
    CHECK(tb376fc_hid2_feed_stylus_nt36536(cascade, sizeof(cascade)) == TB376FC_HID2_OK);
    CHECK(tb376fc_hid2_feed_stylus_nt36536(cascade, sizeof(cascade)) == TB376FC_HID2_OK);
    CHECK(__atomic_load_n(&tb376fc_hid2_stylus_reports_sent, __ATOMIC_ACQUIRE) == 2U);

    // 10 idle frames after pen leaves -> exactly ONE 1->0 pen-exit transition report (total == 3), 9 suppressed!
    for (int i = 0; i < 10; ++i) {
        CHECK(tb376fc_hid2_feed_stylus_nt36536(idleCascade, sizeof(idleCascade)) == TB376FC_HID2_OK);
    }
    CHECK(__atomic_load_n(&tb376fc_hid2_stylus_reports_sent, __ATOMIC_ACQUIRE) == 3U);

    Tb376fcHid2QshAlsPayload als{350000U, 5500U, 3127U, 3290U, 0U};
    uint8_t qpkt[64];
    size_t qlen = 0U;
    CHECK(tb376fc_hid2_qsh_encode_packet(TB376FC_HID2_QSH_MSG_ALS, TB376FC_HID2_QSH_FLAG_ALS,
                                         10U, &als, sizeof(als), qpkt, sizeof(qpkt), &qlen) == TB376FC_HID2_OK);
    CHECK(tb376fc_hid2_feed_qsh_glink_rx(qpkt, qlen) == TB376FC_HID2_OK);
    CHECK(__atomic_load_n(&tb376fc_hid2_qsh_last_lux, __ATOMIC_ACQUIRE) == 350U);

    tb376fc_hid2_stop();
    CHECK(__atomic_load_n(&tb376fc_hid2_qsh_live_present, __ATOMIC_ACQUIRE) == 0U);
}

void testLandscapeOrientationAndAppleVendorAccel() {
    // 1. baseline default boot mode: ACTIVE when tb376fc-peripherals omitted; explicit 0 disables; probe overrides
    CHECK(tb376fc_hid2_resolve_boot_mode_ext(0, 0U, 0, 0U) == TB376FC_HID2_MODE_ACTIVE);
    CHECK(tb376fc_hid2_resolve_boot_mode_ext(1, 0U, 0, 0U) == TB376FC_HID2_MODE_OFF);
    CHECK(tb376fc_hid2_resolve_boot_mode_ext(1, 1U, 0, 0U) == TB376FC_HID2_MODE_ACTIVE);
    CHECK(tb376fc_hid2_resolve_boot_mode_ext(1, 1U, 1, 1U) == TB376FC_HID2_MODE_PROBE_RO);

    // 2. Validate baseline AppleVendor Accelerometer + Orientation descriptor (65 B, NO 0x0C/0x40, exact 0xFF0C 0x64..0x6A)
    Tb376fcHid2DescInfo oaInfo{};
    CHECK(tb376fc_hid2_validate_report_descriptor(
              tb376fc_hid2_orient_accel_report_descriptor,
              sizeof(tb376fc_hid2_orient_accel_report_descriptor),
              &oaInfo) == TB376FC_HID2_OK);
    CHECK(oaInfo.consumerMenuDetected == 0U);
    CHECK(oaInfo.applicationCollections == 1U);
    CHECK(oaInfo.reportIdCount == 1U);
    CHECK(oaInfo.totalInputBits == 56U); // 48b accel + 7b orient + 1b pad = 7 bytes (+1B report ID = 8B)

    // Verify exact 0xFF0C UsageMin=0x64, UsageMax=0x6A in BOTH QSH and OrientAccel descriptors!
    auto hasAppleOrientRange = [](const uint8_t *d, size_t n) -> bool {
        for (size_t i = 0; i + 4 < n; ++i) {
            if (d[i] == 0x19U && d[i + 1] == 0x64U && d[i + 2] == 0x29U && d[i + 3] == 0x6AU) {
                return true;
            }
        }
        return false;
    };
    CHECK(hasAppleOrientRange(tb376fc_hid2_qsh_report_descriptor, sizeof(tb376fc_hid2_qsh_report_descriptor)));
    CHECK(hasAppleOrientRange(tb376fc_hid2_orient_accel_report_descriptor, sizeof(tb376fc_hid2_orient_accel_report_descriptor)));

    // 3. Verify Apple CoreMotion usage mapping (0x64..0x6A) & display-rotation pairing
    CHECK(tb376fc_hid2_orientation_to_apple_usage(TB376FC_HID2_ORIENT_AMBIGUOUS) == 0x64U);
    CHECK(tb376fc_hid2_orientation_to_apple_usage(TB376FC_HID2_ORIENT_PORTRAIT) == 0x65U);
    CHECK(tb376fc_hid2_orientation_to_apple_usage(TB376FC_HID2_ORIENT_PORTRAIT_UPSIDE_DOWN) == 0x66U);
    CHECK(tb376fc_hid2_orientation_to_apple_usage(TB376FC_HID2_ORIENT_LANDSCAPE_LEFT) == 0x67U);
    CHECK(tb376fc_hid2_orientation_to_apple_usage(TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT) == 0x68U);
    CHECK(tb376fc_hid2_orientation_to_apple_usage(TB376FC_HID2_ORIENT_FACE_UP) == 0x69U);
    CHECK(tb376fc_hid2_orientation_to_apple_usage(TB376FC_HID2_ORIENT_FACE_DOWN) == 0x6AU);

    CHECK(tb376fc_hid2_default_orient_for_disp_rot(270U) == TB376FC_HID2_ORIENT_LANDSCAPE_LEFT);
    CHECK(tb376fc_hid2_default_orient_for_disp_rot(90U) == TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT);
    CHECK(tb376fc_hid2_default_orient_for_disp_rot(0U) == TB376FC_HID2_ORIENT_PORTRAIT);

    // 4. Verify 4-way gravity <-> orientation consistency & 0->1 report encoding
    const uint8_t orients[6] = {
        TB376FC_HID2_ORIENT_PORTRAIT,
        TB376FC_HID2_ORIENT_PORTRAIT_UPSIDE_DOWN,
        TB376FC_HID2_ORIENT_LANDSCAPE_LEFT,
        TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT,
        TB376FC_HID2_ORIENT_FACE_UP,
        TB376FC_HID2_ORIENT_FACE_DOWN,
    };
    for (uint8_t o : orients) {
        int16_t ax = 0, ay = 0, az = 0;
        tb376fc_hid2_orientation_to_gravity_mg(o, &ax, &ay, &az);
        CHECK(tb376fc_hid2_compute_orientation(ax, ay, az, TB376FC_HID2_ORIENT_AMBIGUOUS) == o);
        uint8_t clrRep[TB376FC_HID2_ORIENT_ACCEL_REPORT_BYTES] = {};
        uint8_t setRep[TB376FC_HID2_ORIENT_ACCEL_REPORT_BYTES] = {};
        CHECK(tb376fc_hid2_build_orient_accel_report(ax, ay, az, 0U, clrRep) == TB376FC_HID2_OK);
        CHECK(tb376fc_hid2_build_orient_accel_report(ax, ay, az, o, setRep) == TB376FC_HID2_OK);
        CHECK(clrRep[0] == TB376FC_HID2_ORIENT_ACCEL_REPORT_ID && clrRep[7] == 0x00U);
        CHECK(setRep[0] == TB376FC_HID2_ORIENT_ACCEL_REPORT_ID && setRep[7] == static_cast<uint8_t>(1U << (o - 1U)));
    }
    CHECK(tb376fc_hid2_apply_display_rotation_dt() == TB376FC_HID2_OK);
}

void testStandbySleepAndSubLuxAlsMlux() {
    // 1. standby poll sleep policy (IMU-SENS-SLEEP-01): 15000 ms when panel OFF & standby enabled;
    //    awake period otherwise, with instant panel-wake via tb376fc_hid2_notify_wake()
    CHECK(TB376FC_HID2_STANDBY_SLEEP_MS == 15000U);
    CHECK(tb376fc_hid2_standby_poll_sleep_ms(0U, 1U, 20U) == TB376FC_HID2_STANDBY_SLEEP_MS);
    CHECK(tb376fc_hid2_standby_poll_sleep_ms(0U, 1U, 50U) == 15000U);
    CHECK(tb376fc_hid2_standby_poll_sleep_ms(1U, 1U, 20U) == 20U);
    CHECK(tb376fc_hid2_standby_poll_sleep_ms(0U, 0U, 20U) == 20U);
    CHECK(tb376fc_hid2_standby_poll_sleep_ms(1U, 0U, 0U) == 20U);
    tb376fc_hid2_notify_wake();

    // 2. QSH2 ALS frame preserves exact sub-lux illuminanceMlux (0.35 lux = 350 mlux -> lux=0, mlux=350)
    Tb376fcHid2QshState st{};
    tb376fc_hid2_qsh_init(&st);
    Tb376fcHid2QshAlsPayload darkAls{350U, 5500U, 3324U, 3410U, 0U};
    uint8_t pkt[64];
    size_t len = 0U;
    CHECK(tb376fc_hid2_qsh_encode_packet(TB376FC_HID2_QSH_MSG_ALS, TB376FC_HID2_QSH_FLAG_ALS,
                                         42U, &darkAls, sizeof(darkAls), pkt, sizeof(pkt), &len) == TB376FC_HID2_OK);
    CHECK(tb376fc_hid2_qsh_feed_frame(&st, pkt, len) == TB376FC_HID2_OK);
    CHECK(st.hasAls == 1U);
    CHECK(st.illuminanceMlux == 350U);
    CHECK(st.illuminanceLux == 0U);

    // 3. Clamp extreme ALS mlux cleanly
    Tb376fcHid2QshAlsPayload brightAls{TB376FC_HID2_QSH_ALS_MAX_MLUX + 50000U, 6500U, 3135U, 3237U, 0U};
    CHECK(tb376fc_hid2_qsh_encode_packet(TB376FC_HID2_QSH_MSG_ALS, TB376FC_HID2_QSH_FLAG_ALS,
                                         43U, &brightAls, sizeof(brightAls), pkt, sizeof(pkt), &len) == TB376FC_HID2_OK);
    CHECK(tb376fc_hid2_qsh_feed_frame(&st, pkt, len) == TB376FC_HID2_OK);
    CHECK(st.illuminanceMlux == TB376FC_HID2_QSH_ALS_MAX_MLUX);
    CHECK(st.illuminanceLux == 200000U);

    // 4. SENS-P2-1: Extended awake cadence & redundant live-QSH accel+gyro suppression
    //    Standby OFF path preserves exact 15000 ms regardless of QSH/Hall state
    CHECK(tb376fc_hid2_poll_sleep_ms_ex(0U, 1U, 20U, 1U, 1U, 1U, 0U) == TB376FC_HID2_STANDBY_SLEEP_MS);
    CHECK(tb376fc_hid2_poll_sleep_ms_ex(0U, 1U, 20U, 0U, 0U, 0U, 1U) == TB376FC_HID2_STANDBY_SLEEP_MS);
    //    Awake: pre-QSH / unsynced / pending orient rearm stays at base 20 ms
    CHECK(tb376fc_hid2_poll_sleep_ms_ex(1U, 1U, 20U, 0U, 0U, 0U, 0U) == 20U);
    CHECK(tb376fc_hid2_poll_sleep_ms_ex(1U, 1U, 20U, 1U, 1U, 0U, 0U) == 20U);
    CHECK(tb376fc_hid2_poll_sleep_ms_ex(1U, 1U, 20U, 1U, 1U, 1U, 1U) == 20U);
    //    Awake: live QSH + synced + no rearm relaxes to 50 ms (GPIO Hall) or 100 ms (QSH Hall)
    CHECK(tb376fc_hid2_poll_sleep_ms_ex(1U, 1U, 20U, 1U, 0U, 1U, 0U) == TB376FC_HID2_AWAKE_POLL_QSH_GPIO_HALL_MS);
    CHECK(tb376fc_hid2_poll_sleep_ms_ex(1U, 1U, 20U, 1U, 1U, 1U, 0U) == TB376FC_HID2_AWAKE_POLL_QSH_LIVE_MS);
    CHECK(tb376fc_hid2_poll_sleep_ms_ex(1U, 0U, 20U, 1U, 1U, 1U, 0U) == 100U);
    //    Redundant synthetic dithered accel+gyro suppressed while live QSH is fresh (<= 250 ms)
    CHECK(tb376fc_hid2_should_emit_synth_live_imu(0U, 1000ULL, 1050ULL) == 1);
    CHECK(tb376fc_hid2_should_emit_synth_live_imu(1U, 0ULL, 1050ULL) == 1);
    CHECK(tb376fc_hid2_should_emit_synth_live_imu(1U, 1000ULL, 1050ULL) == 0);
    CHECK(tb376fc_hid2_should_emit_synth_live_imu(1U, 1000ULL, 1250ULL) == 0);
    CHECK(tb376fc_hid2_should_emit_synth_live_imu(1U, 1000ULL, 1251ULL) == 1);
}

void testLidWakeReplayAndWakeHint() {
    // 1. Exact replay of live--wifi-diag.log L0055:
    //    Screen asleep (panelOn=0), standbyPaused=1 (glink=0, hid2 parked on 15000ms),
    //    qshHallLive=1, cover closed (stableMask=0x05 = COVER_CLOSED | FOLIO_ATTACH).
    //    User opens lid -> GPIO135 toggles 0->1 (gpioClosed=0).
    //    SpmiKeys standby poll calls tb376fc_hid2_standby_hall_step() regardless of qshHallLive!
    CHECK(TB376FC_HID2_HALL_POWER_HOLD_MS == 80U);
    CHECK(tb376fc_hid2_poll_sleep_ms_ex(0U, 1U, 20U, 1U, 1U, 1U, 0U) == TB376FC_HID2_STANDBY_SLEEP_MS);

    Tb376fcHid2StandbyHallState s{};
    uint8_t stableMask = static_cast<uint8_t>(TB376FC_HID2_HALL_BIT_COVER_CLOSED |
                                              TB376FC_HID2_HALL_BIT_FOLIO_ATTACH);
    uint8_t nextMask = 0U;
    uint8_t newClosed = 1U;

    // While lid stays closed (gpio135=0 -> gpioClosed=1): strictly IDLE (0 wakeups / 0 injects)
    CHECK(tb376fc_hid2_standby_hall_step(&s, stableMask, 1U, 10000ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_IDLE);
    CHECK(nextMask == stableMask && newClosed == 1U && s.pending == 0U);

    // L0055: Lid opens -> gpio135=1 (gpioClosed=0). First sample starts 60 ms debounce (PENDING -> SpmiKeys drops to 10ms)
    CHECK(tb376fc_hid2_standby_hall_step(&s, stableMask, 0U, 10150ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_PENDING);
    CHECK(nextMask == stableMask && newClosed == 1U && s.pending == 1U);

    // Intermediate 10ms polls before 60ms still PENDING
    CHECK(tb376fc_hid2_standby_hall_step(&s, stableMask, 0U, 10200ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_PENDING);

    // At +60ms: debounced OPEN commits! Bit 0/1 cleared, FOLIO_ATTACH (0x04) preserved!
    CHECK(tb376fc_hid2_standby_hall_step(&s, stableMask, 0U, 10210ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_CHANGED);
    CHECK(nextMask == TB376FC_HID2_HALL_BIT_FOLIO_ATTACH);
    CHECK(newClosed == 0U && s.pending == 0U);
    stableMask = nextMask;

    // Subsequent poll at same open state is idempotent IDLE (never re-injects!)
    CHECK(tb376fc_hid2_standby_hall_step(&s, stableMask, 0U, 10220ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_IDLE);

    // 2. HALL_COVER wake-reason hint into PWR1 ring: consumed exactly once within 5000 ms window
    uint8_t hintPending = 1U;
    const uint64_t hintMs = 10210ULL;
    CHECK(tb376fc_hid2_hall_wake_hint_consume_state(&hintPending, hintMs, 10310ULL) == 1U);
    CHECK(hintPending == 0U);
    // Second consume (e.g. later physical Power-key wake) MUST return 0 -> falls back to POWER_KEY
    CHECK(tb376fc_hid2_hall_wake_hint_consume_state(&hintPending, hintMs, 10400ULL) == 0U);
    // Expired hint (> 5000 ms) MUST NOT leak HALL_COVER onto an unrelated future wake
    hintPending = 1U;
    CHECK(tb376fc_hid2_hall_wake_hint_consume_state(&hintPending, 10210ULL, 15211ULL) == 0U);
    CHECK(hintPending == 0U);

    // 3. Glitch rejection: < 60 ms bounce back to closed cancels cleanly with 0 wake
    stableMask = static_cast<uint8_t>(TB376FC_HID2_HALL_BIT_COVER_CLOSED |
                                      TB376FC_HID2_HALL_BIT_FLAP1_CLOSED |
                                      TB376FC_HID2_HALL_BIT_FOLIO_ATTACH);
    CHECK(tb376fc_hid2_standby_hall_step(&s, stableMask, 0U, 20000ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_PENDING);
    CHECK(tb376fc_hid2_standby_hall_step(&s, stableMask, 1U, 20030ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_IDLE);
    CHECK(s.pending == 0U && nextMask == stableMask);

    // 4. Safety: sleeping with lid ALREADY OPEN (stableMask=0x04 or 0x00) + folio/pen bit changes
    //    never toggle COVER_CLOSED when gpioClosed==0 -> ZERO spurious wakes!
    CHECK(tb376fc_hid2_standby_hall_step(&s, TB376FC_HID2_HALL_BIT_FOLIO_ATTACH, 0U, 30000ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_IDLE);
    CHECK(tb376fc_hid2_standby_hall_step(&s, 0x00U, 0U, 30150ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_IDLE);

    // 5. Lid closed while already asleep -> cleanly updates stableMask to CLOSED (0->1),
    //    then lid opened later -> cleanly transitions back to OPEN (1->0)!
    uint8_t openAsleepMask = 0x04U;
    CHECK(tb376fc_hid2_standby_hall_step(&s, openAsleepMask, 1U, 40000ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_PENDING);
    CHECK(tb376fc_hid2_standby_hall_step(&s, openAsleepMask, 1U, 40060ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_CHANGED);
    CHECK(nextMask == 0x05U && newClosed == 1U);
    openAsleepMask = nextMask;
    CHECK(tb376fc_hid2_standby_hall_step(&s, openAsleepMask, 0U, 50000ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_PENDING);
    CHECK(tb376fc_hid2_standby_hall_step(&s, openAsleepMask, 0U, 50060ULL, 60U, &nextMask, &newClosed)
          == TB376FC_HID2_STANDBY_HALL_CHANGED);
    CHECK(nextMask == 0x04U && newClosed == 0U);

    // Host stubs remain cleanly callable
    CHECK(tb376fc_hid2_poll_standby_hall_gpio() == TB376FC_HID2_STANDBY_HALL_IDLE);
    uint8_t dummyClosed = 9U;
    CHECK(tb376fc_hid2_read_live_hall_gpio_closed(&dummyClosed) == TB376FC_HID2_ERR_DISABLED);
    CHECK(tb376fc_hid2_consume_hall_wake_hint() == 0U);
}

void testCoverOpenWakeReliability() {
    // 1. RC1: Native-first cover OPEN (panelOn==0, dispSleep==0):
    //    No immediate Power inject; arms 450 ms guarded fallback ONLY if panel remains OFF.
    {
        Tb376fcHid2OpenWakeState ow{};
        uint32_t needFast = 0U;
        tb376fc_hid2_open_wake_on_open(&ow, 0U, 0U, 10000ULL);
        CHECK(ow.fallbackArmed == 1U);
        CHECK(ow.fallbackAtMs == 10450ULL);
        CHECK(ow.retryRemaining == 0U);
        CHECK(ow.sawPanelOff == 1U);

        // Subtest 1A: SpringBoard wakes natively at +180 ms -> fast-poll stays armed while panel==0,
        //             then fallback cancels cleanly on panel==1 with 0 Power inject!
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 10100ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(needFast == 1U);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 1U, 0U, 0ULL, 10180ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(ow.fallbackArmed == 0U && ow.retryRemaining == 0U);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 10450ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 10600ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
    }
    {
        // Subtest 1B: Native wake missed -> requests fast poll continuously across [0..449 ms],
        //             fires EXACTLY ONE fallback Power inject at +450 ms, then disarms!
        Tb376fcHid2OpenWakeState ow{};
        uint32_t needFast = 0U;
        tb376fc_hid2_open_wake_on_open(&ow, 0U, 0U, 20000ULL);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 20200ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(needFast == 1U);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 20400ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(needFast == 1U);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 20449ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(needFast == 1U);
        // Live GPIO showing closed (close debounce in progress) pauses fallback!
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 1U, 0U, 0U, 0ULL, 20450ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(ow.fallbackArmed == 1U);
        // Live GPIO still OPEN at +450 ms -> fires strictly ONE fallback Power inject!
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 20450ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_INJECT_POWER);
        CHECK(ow.fallbackArmed == 0U && ow.retryRemaining == 0U);
        // Subsequent polls never re-fire
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 20450ULL, 20500ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
    }
    {
        // Subtest 1C: Cover closes before 450 ms -> cancels fallback immediately!
        Tb376fcHid2OpenWakeState ow{};
        uint32_t needFast = 0U;
        tb376fc_hid2_open_wake_on_open(&ow, 0U, 0U, 30000ULL);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 1U, 1U, 0U, 0U, 0ULL, 30200ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(ow.fallbackArmed == 0U && ow.retryRemaining == 0U);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 30500ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
    }

    // 2. RC3 + RC6: Reopen during 500-1200 ms SpringBoard lock-lag / display sleep teardown recovers!
    {
        Tb376fcHid2OpenWakeState ow{};
        uint32_t needFast = 0U;
        const uint64_t closePowerMs = 40000ULL;
        // Cover reopens at +300 ms while SpringBoard still has panelOn == 1
        tb376fc_hid2_open_wake_on_open(&ow, 1U, 0U, 40300ULL);
        CHECK(ow.fallbackArmed == 0U && ow.retryRemaining == 1U && ow.sawPanelOff == 0U);
        CHECK(ow.retryDeadlineMs == 41800ULL);

        // At +600 ms: panelOn still 1 (lock-lag in flight) -> MUST keep retryRemaining==1!
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 1U, 0U, closePowerMs, 40600ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(ow.retryRemaining == 1U);

        // At +950 ms: display enters ULPS sleep teardown (RC6: panelOn==1, dcsAsleep==1, s2idle==3 -> dispSleep==1)
        const uint32_t dispSleep = tb376fc_hid2_is_disp_sleep_in_progress(1U, 1U, 3U);
        CHECK(dispSleep == 1U);
        CHECK(tb376fc_hid2_is_disp_sleep_in_progress(1U, 0U, 3U) == 1U);
        CHECK(tb376fc_hid2_is_disp_sleep_in_progress(1U, 0U, 0U) == 0U);
        CHECK(tb376fc_hid2_is_disp_sleep_in_progress(0U, 1U, 3U) == 0U);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 1U, dispSleep, closePowerMs, 40950ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(ow.retryRemaining == 1U && ow.fallbackArmed == 0U);

        // At +1150 ms: sleep teardown completes -> panelOn==0, dispSleep==0 (within 1500ms deadline, cooldown OK!)
        // -> Bounded 1-shot retry re-emits 0xFF09/0x01=0 and arms 450 ms fallback!
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, closePowerMs, 41150ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_REEMIT_OPEN_HID);
        CHECK(ow.retryRemaining == 0U && ow.fallbackArmed == 1U && ow.fallbackAtMs == 41600ULL);

        // If SpringBoard ignores duplicate open HID, guarded fallback fires ONE Power press at 41600 ms!
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, closePowerMs, 41550ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(needFast == 1U);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, closePowerMs, 41600ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_INJECT_POWER);
        CHECK(ow.fallbackArmed == 0U && ow.retryRemaining == 0U);
    }
    {
        // RC3 Subtest: Reopen near end of 1500 ms window (+1400 ms) still gets full 450 ms fallback!
        Tb376fcHid2OpenWakeState ow{};
        uint32_t needFast = 0U;
        tb376fc_hid2_open_wake_on_open(&ow, 1U, 0U, 50000ULL);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 49000ULL, 51400ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_REEMIT_OPEN_HID);
        CHECK(ow.fallbackArmed == 1U && ow.fallbackAtMs == 51850ULL);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 49000ULL, 51850ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_INJECT_POWER);
        CHECK(ow.fallbackArmed == 0U);
    }
    {
        // RC3 Subtest: Cooldown hold-off — close at 60000, reopen at 60100, panel OFF at 60350 (<60500)
        // waits with needFast=1 until 60500, then fires REEMIT_OPEN_HID!
        Tb376fcHid2OpenWakeState ow{};
        uint32_t needFast = 0U;
        tb376fc_hid2_open_wake_on_open(&ow, 1U, 0U, 60100ULL);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 60000ULL, 60350ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(needFast == 1U && ow.retryRemaining == 1U);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 60000ULL, 60500ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_REEMIT_OPEN_HID);
        CHECK(ow.retryRemaining == 0U && ow.fallbackArmed == 1U);
    }
    {
        // RC3 Boundedness: Manual Power-button sleep 5 seconds after cover open MUST NOT auto-wake!
        Tb376fcHid2OpenWakeState ow{};
        uint32_t needFast = 0U;
        tb376fc_hid2_open_wake_on_open(&ow, 1U, 0U, 70000ULL);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 1U, 0U, 0ULL, 71501ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(ow.retryRemaining == 0U && ow.fallbackArmed == 0U);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 75000ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
    }

    // 3. RC4: Boot-state init arms folioArmed + gpio135SeenOpen + hallPowerArmed when booting OPEN,
    //    and preserves rail-safety guard (all 0) when booting CLOSED / unpowered.
    {
        uint8_t folioArmed = 9U, seenOpen = 9U, powerArmed = 9U;
        tb376fc_hid2_hall_boot_arm_state(1, 1U, 1U, &folioArmed, &seenOpen, &powerArmed);
        CHECK(folioArmed == 1U && seenOpen == 1U && powerArmed == 1U);

        tb376fc_hid2_hall_boot_arm_state(1, 0U, 1U, &folioArmed, &seenOpen, &powerArmed);
        CHECK(folioArmed == 0U && seenOpen == 0U && powerArmed == 0U);

        tb376fc_hid2_hall_boot_arm_state(1, 0U, 0U, &folioArmed, &seenOpen, &powerArmed);
        CHECK(folioArmed == 1U && seenOpen == 1U && powerArmed == 1U);

        tb376fc_hid2_hall_boot_arm_state(0, 1U, 1U, &folioArmed, &seenOpen, &powerArmed);
        CHECK(folioArmed == 0U && seenOpen == 0U && powerArmed == 0U);
    }

    // 4. RC5: Single standby Hall poll owner when tb376fc_s2idle_current_state >= 2
    CHECK(tb376fc_hid2_should_hid2_poll_standby_hall(0U, 1U, 1U, 0U) == 1);
    CHECK(tb376fc_hid2_should_hid2_poll_standby_hall(0U, 1U, 1U, 1U) == 1);
    CHECK(tb376fc_hid2_should_hid2_poll_standby_hall(0U, 1U, 1U, 2U) == 0);
    CHECK(tb376fc_hid2_should_hid2_poll_standby_hall(0U, 1U, 1U, 3U) == 0);
    CHECK(tb376fc_hid2_should_hid2_poll_standby_hall(1U, 1U, 1U, 0U) == 0);
    CHECK(tb376fc_hid2_should_hid2_poll_standby_hall(0U, 0U, 1U, 0U) == 0);
    CHECK(tb376fc_hid2_should_hid2_poll_standby_hall(0U, 1U, 0U, 0U) == 0);
}

void testCoverOpenWakeEdgeCases() {
    // Timeline 1 (Bug 1 + Bug 4): SpmiKeys standby poll keeps fast-poll active immediately after
    // lid-open CHANGED (hrc==2) and across the entire [0..449 ms] fallbackArmed window & REEMIT_OPEN_HID!
    {
        Tb376fcHid2OpenWakeState ow{};
        uint32_t needFast = 0U;
        CHECK(tb376fc_hid2_open_wake_is_active(nullptr) == 0U);
        CHECK(tb376fc_hid2_open_wake_is_active(&ow) == 0U);

        tb376fc_hid2_open_wake_on_open(&ow, 0U, 0U, 100000ULL);
        CHECK(tb376fc_hid2_open_wake_is_active(&ow) == 1U);
        // Simulate SpmiKeys hrc == CHANGED (2) -> lastHallPending = (hrc != 0) MUST stay 1U
        const int hrcChanged = TB376FC_HID2_STANDBY_HALL_CHANGED;
        CHECK((hrcChanged != 0) == true);

        // Every poll in [0..449 ms] MUST return needFast == 1U (so standby poll returns PENDING=1)
        const uint64_t earlyTicks[] = { 100010ULL, 100100ULL, 100200ULL, 100349ULL, 100449ULL };
        for (uint64_t t : earlyTicks) {
            needFast = 0U;
            CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, t, &needFast)
                  == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
            CHECK(needFast == 1U);
            CHECK(tb376fc_hid2_open_wake_is_active(&ow) == 1U);
        }
        // At +450 ms -> fires INJECT_POWER once and disarms
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 100450ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_INJECT_POWER);
        CHECK(tb376fc_hid2_open_wake_is_active(&ow) == 0U);
    }

    // Timeline 2 (Bug 2): Delayed S2Idle tick arriving AFTER retryDeadlineMs (> 1500 ms after open,
    // and > 700 ms after REEMIT_OPEN_HID) MUST STILL fire INJECT_POWER while cover is open & panel off!
    {
        // 2A: Direct S2Idle cover-open at 200000 (fallbackAt=200450, retryDeadline=201500),
        //     first tick delayed until 202500 (> retryDeadline!) -> MUST fire INJECT_POWER, NOT cancel!
        Tb376fcHid2OpenWakeState ow{};
        uint32_t needFast = 0U;
        tb376fc_hid2_open_wake_on_open(&ow, 0U, 0U, 200000ULL);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 202500ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_INJECT_POWER);
        CHECK(tb376fc_hid2_open_wake_is_active(&ow) == 0U);
        // Never double-fires afterwards
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 202500ULL, 203000ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);

        // 2B: Quick close->reopen -> REEMIT_OPEN_HID at 210500 sets needFast=1 & fallbackAt=210950,
        //     retryDeadline=211200; delayed tick at 212000 (> 211200!) MUST STILL fire INJECT_POWER!
        tb376fc_hid2_open_wake_on_open(&ow, 1U, 0U, 210000ULL);
        needFast = 0U;
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 1U, 0U, 209000ULL, 210200ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(needFast == 1U);
        needFast = 0U;
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 209000ULL, 210500ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_REEMIT_OPEN_HID);
        CHECK(needFast == 1U);
        CHECK(ow.fallbackArmed == 1U && ow.fallbackAtMs == 210950ULL);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 209000ULL, 212000ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_INJECT_POWER);
        CHECK(tb376fc_hid2_open_wake_is_active(&ow) == 0U);
    }

    // Timeline 3 (Bug 3): hid2PollThreadMain sleep cap — NEVER sleep 15000 ms while openWake is active,
    // and immediately return to 15000 ms once disarmed (0 standby power regression)!
    {
        CHECK(tb376fc_hid2_poll_sleep_ms_open_wake(0U, 1U, 20U, 1U, 1U, 1U, 0U, 1U)
              == TB376FC_HID2_OPEN_FALLBACK_FASTPOLL_MS);
        CHECK(tb376fc_hid2_poll_sleep_ms_open_wake(0U, 1U, 20U, 0U, 0U, 0U, 0U, 1U)
              == TB376FC_HID2_OPEN_FALLBACK_FASTPOLL_MS);
        CHECK(tb376fc_hid2_poll_sleep_ms_open_wake(0U, 1U, 20U, 1U, 1U, 1U, 0U, 0U)
              == TB376FC_HID2_STANDBY_SLEEP_MS);
        CHECK(tb376fc_hid2_poll_sleep_ms_open_wake(1U, 1U, 20U, 1U, 1U, 1U, 0U, 1U)
              <= TB376FC_HID2_OPEN_FALLBACK_FASTPOLL_MS);
        CHECK(tb376fc_hid2_poll_sleep_ms_open_wake(1U, 1U, 20U, 1U, 1U, 1U, 0U, 0U)
              == TB376FC_HID2_AWAKE_POLL_QSH_LIVE_MS);
    }

    // Timeline 4 (Negative cover-reclose disarm): Reclosing cover while fallbackArmed OR retryRemaining
    // is active MUST disarm immediately (needFast==0) and NEVER fire INJECT_POWER even past +2000 ms!
    {
        Tb376fcHid2OpenWakeState ow{};
        uint32_t needFast = 9U;
        // 4A: Armed fallbackArmed=1 -> reclose before +450 ms
        tb376fc_hid2_open_wake_on_open(&ow, 0U, 0U, 300000ULL);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 1U, 1U, 0U, 0U, 0ULL, 300250ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(needFast == 0U && tb376fc_hid2_open_wake_is_active(&ow) == 0U);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 302500ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);

        // 4B: Armed retryRemaining=1 -> reclose during display-sleep teardown
        tb376fc_hid2_open_wake_on_open(&ow, 1U, 1U, 310000ULL);
        CHECK(tb376fc_hid2_open_wake_is_active(&ow) == 1U);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 1U, 1U, 1U, 1U, 0ULL, 310200ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(needFast == 0U && tb376fc_hid2_open_wake_is_active(&ow) == 0U);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 0U, 0U, 0U, 0ULL, 311000ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);

        // 4C: Delayed tick when liveGpioClosedPause==1 MUST NOT fire INJECT_POWER!
        tb376fc_hid2_open_wake_on_open(&ow, 0U, 0U, 320000ULL);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 0U, 1U, 0U, 0U, 0ULL, 322500ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(tb376fc_hid2_open_wake_poll(&ow, 1U, 1U, 0U, 0U, 0ULL, 322560ULL, &needFast)
              == TB376FC_HID2_OPEN_WAKE_ACT_NONE);
        CHECK(tb376fc_hid2_open_wake_is_active(&ow) == 0U);
    }
}

void testBootFlatOrientResolve() {
    // 1. Default display-rotation=270 -> defaultOrient = LANDSCAPE_LEFT (4 / 0x67)
    const uint8_t def270 = tb376fc_hid2_default_orient_for_disp_rot(270U);
    CHECK(def270 == TB376FC_HID2_ORIENT_LANDSCAPE_LEFT);
    CHECK(tb376fc_hid2_orientation_to_apple_usage(def270) == 0x67U);

    // 1A. Booting flat (FaceUp=6, FaceDown=7, Ambiguous=1, Unknown=0) stays at 0x67 LandscapeLeft
    //     without latching seenNonFlat=1, so backboardd / AVCaptureDeviceRotationCoordinator
    //     gets 0x67 (+90 deg refAngle -> 0 deg upright Code Scanner) instead of FaceUp (90 deg CW)!
    {
        uint8_t seen = 0U;
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_FACE_UP, def270, &seen)
              == TB376FC_HID2_ORIENT_LANDSCAPE_LEFT);
        CHECK(seen == 0U);
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_FACE_DOWN, def270, &seen)
              == TB376FC_HID2_ORIENT_LANDSCAPE_LEFT);
        CHECK(seen == 0U);
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_AMBIGUOUS, def270, &seen)
              == TB376FC_HID2_ORIENT_LANDSCAPE_LEFT);
        CHECK(seen == 0U);
        CHECK(tb376fc_hid2_resolve_boot_orient(0U, def270, &seen)
              == TB376FC_HID2_ORIENT_LANDSCAPE_LEFT);
        CHECK(seen == 0U);

        // Once user tilts upright to Portrait(2) -> latches seen=1 and emits Portrait(2)!
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_PORTRAIT, def270, &seen)
              == TB376FC_HID2_ORIENT_PORTRAIT);
        CHECK(seen == 1U);

        // Subsequent FaceUp(6) & FaceDown(7) after seen=1 MUST pass through natively!
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_FACE_UP, def270, &seen)
              == TB376FC_HID2_ORIENT_FACE_UP);
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_FACE_DOWN, def270, &seen)
              == TB376FC_HID2_ORIENT_FACE_DOWN);
        CHECK(seen == 1U);
    }

    // 2. Booting upright directly (Portrait=2, PortraitUpsideDown=3, LandscapeLeft=4, LandscapeRight=5)
    //    immediately latches seen=1 and emits the real orientation.
    for (uint8_t ori = TB376FC_HID2_ORIENT_PORTRAIT; ori <= TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT; ++ori) {
        uint8_t seen = 0U;
        CHECK(tb376fc_hid2_resolve_boot_orient(ori, def270, &seen) == ori);
        CHECK(seen == 1U);
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_FACE_UP, def270, &seen)
              == TB376FC_HID2_ORIENT_FACE_UP);
    }

    // 3. display-rotation=90 (0x68 LandscapeRight) & display-rotation=0 (0x65 Portrait) defaults
    {
        const uint8_t def90 = tb376fc_hid2_default_orient_for_disp_rot(90U);
        CHECK(def90 == TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT);
        CHECK(tb376fc_hid2_orientation_to_apple_usage(def90) == 0x68U);
        uint8_t seen90 = 0U;
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_FACE_UP, def90, &seen90)
              == TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT);
        CHECK(seen90 == 0U);

        const uint8_t def0 = tb376fc_hid2_default_orient_for_disp_rot(0U);
        CHECK(def0 == TB376FC_HID2_ORIENT_PORTRAIT);
        CHECK(tb376fc_hid2_orientation_to_apple_usage(def0) == 0x65U);
        uint8_t seen0 = 0U;
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_FACE_DOWN, def0, &seen0)
              == TB376FC_HID2_ORIENT_PORTRAIT);
        CHECK(seen0 == 0U);
    }

    // 4. Defensive guards: invalid defaultOrient falls back to LANDSCAPE_LEFT (4); NULL ioSeenNonFlat is safe
    {
        uint8_t seen = 0U;
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_FACE_UP, 0U, &seen)
              == TB376FC_HID2_ORIENT_LANDSCAPE_LEFT);
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_FACE_UP, TB376FC_HID2_ORIENT_FACE_UP, &seen)
              == TB376FC_HID2_ORIENT_LANDSCAPE_LEFT);
        CHECK(seen == 0U);
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_FACE_UP, def270, nullptr)
              == TB376FC_HID2_ORIENT_LANDSCAPE_LEFT);
        CHECK(tb376fc_hid2_resolve_boot_orient(TB376FC_HID2_ORIENT_PORTRAIT, def270, nullptr)
              == TB376FC_HID2_ORIENT_PORTRAIT);
    }
}

void testPostSpringBoardOrientSync() {
    // 1. Non-flat orientation classifier matches HID2 PORTRAIT(2)..LANDSCAPE_RIGHT(5) strictly
    CHECK(tb376fc_hid2_is_nonflat_orient(0U) == 0);
    CHECK(tb376fc_hid2_is_nonflat_orient(TB376FC_HID2_ORIENT_AMBIGUOUS) == 0);
    CHECK(tb376fc_hid2_is_nonflat_orient(TB376FC_HID2_ORIENT_PORTRAIT) == 1);
    CHECK(tb376fc_hid2_is_nonflat_orient(TB376FC_HID2_ORIENT_PORTRAIT_UPSIDE_DOWN) == 1);
    CHECK(tb376fc_hid2_is_nonflat_orient(TB376FC_HID2_ORIENT_LANDSCAPE_LEFT) == 1);
    CHECK(tb376fc_hid2_is_nonflat_orient(TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT) == 1);
    CHECK(tb376fc_hid2_is_nonflat_orient(TB376FC_HID2_ORIENT_FACE_UP) == 0);
    CHECK(tb376fc_hid2_is_nonflat_orient(TB376FC_HID2_ORIENT_FACE_DOWN) == 0);
    CHECK(tb376fc_hid2_orientation_to_apple_usage(TB376FC_HID2_ORIENT_FACE_UP) == 0x69U);

    // 2. Init & NULL safety; unarmed state never fires
    {
        tb376fc_hid2_sb_sync_init(nullptr, 1U);
        tb376fc_hid2_sb_sync_arm(nullptr, 1000ULL);
        tb376fc_hid2_sb_sync_on_real_orient_change(
            nullptr, TB376FC_HID2_ORIENT_LANDSCAPE_LEFT, TB376FC_HID2_ORIENT_PORTRAIT, 2000ULL);
        CHECK(tb376fc_hid2_sb_sync_poll_due(nullptr, 10000ULL, 1U, 1U, nullptr, nullptr) == 0);

        Tb376fcHid2SbOrientSyncState st{};
        tb376fc_hid2_sb_sync_init(&st, 1U);
        CHECK(st.enabled == 1U && st.armed == 0U && st.nextShot == 0U && st.done == 0U);
        uint32_t shot = 99U, dt = 99U;
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 50000ULL, 1U, 1U, &shot, &dt) == 0);
        CHECK(shot == 0U && dt == 0U);
    }

    // 3. Exact +8s / +20s schedule AND re-arm on setReport cnt=2 -> cnt=4
    {
        Tb376fcHid2SbOrientSyncState st{};
        tb376fc_hid2_sb_sync_init(&st, 1U);
        // Simulate setReport cnt=2 at t=10,000 ms
        tb376fc_hid2_sb_sync_arm(&st, 10000ULL);
        CHECK(st.armed == 1U && st.armMs == 10000ULL && st.nextShot == 0U && st.done == 0U);

        uint32_t shot = 99U, dt = 99U;
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 17999ULL, 1U, 1U, &shot, &dt) == 0);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 18000ULL, 1U, 1U, &shot, &dt) == 1);
        CHECK(shot == 0U && dt == 8000U && st.nextShot == 1U && st.done == 0U);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 29999ULL, 1U, 1U, &shot, &dt) == 0);

        // Now setReport cnt=4 arrives right at SpringBoard launch (t=35,000 ms) -> resets anchor!
        tb376fc_hid2_sb_sync_arm(&st, 35000ULL);
        CHECK(st.armed == 1U && st.armMs == 35000ULL && st.nextShot == 0U && st.done == 0U);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 42999ULL, 1U, 1U, &shot, &dt) == 0);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 43000ULL, 1U, 1U, &shot, &dt) == 1);
        CHECK(shot == 0U && dt == 8000U && st.nextShot == 1U && st.done == 0U);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 54999ULL, 1U, 1U, &shot, &dt) == 0);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 55000ULL, 1U, 1U, &shot, &dt) == 1);
        CHECK(shot == 1U && dt == 20000U && st.nextShot == 2U && st.done == 1U);
        // No more shots after done=1
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 90000ULL, 1U, 1U, &shot, &dt) == 0);

        // Even after done=1, a fresh setReport (e.g. SpringBoard restart) re-arms cleanly
        tb376fc_hid2_sb_sync_arm(&st, 100000ULL);
        CHECK(st.armed == 1U && st.nextShot == 0U && st.done == 0U);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 108000ULL, 1U, 1U, &shot, &dt) == 1);
        CHECK(shot == 0U && dt == 8000U);
    }

    // 4. Panel-OFF & QSH-not-live deferral -> fires on next awake tick
    {
        Tb376fcHid2SbOrientSyncState st{};
        tb376fc_hid2_sb_sync_init(&st, 1U);
        tb376fc_hid2_sb_sync_arm(&st, 10000ULL);
        uint32_t shot = 0U, dt = 0U;

        // Due at +8s, but panel is OFF -> stays pending
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 18000ULL, 0U, 1U, &shot, &dt) == 0);
        CHECK(st.nextShot == 0U && st.done == 0U);
        // Panel ON, but QSH not live -> stays pending
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 19000ULL, 1U, 0U, &shot, &dt) == 0);
        CHECK(st.nextShot == 0U && st.done == 0U);
        // Panel wakes at +10s with QSH live -> Shot #0 fires immediately, Shot #1 waits for +20s
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 20000ULL, 1U, 1U, &shot, &dt) == 1);
        CHECK(shot == 0U && dt == 10000U && st.nextShot == 1U && st.done == 0U);
        // Panel sleeps across +20s -> Shot #1 stays pending
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 32000ULL, 0U, 1U, &shot, &dt) == 0);
        CHECK(st.nextShot == 1U && st.done == 0U);
        // Panel wakes at +35s -> Shot #1 fires and completes
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 45000ULL, 1U, 1U, &shot, &dt) == 1);
        CHECK(shot == 1U && dt == 35000U && st.done == 1U);

        // Late wake past BOTH +8s and +20s collapses into 1 catch-up pulse (no back-to-back double pulse)
        tb376fc_hid2_sb_sync_arm(&st, 50000ULL);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 75000ULL, 0U, 1U, &shot, &dt) == 0);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 75100ULL, 1U, 1U, &shot, &dt) == 1);
        CHECK(shot == 0U && dt == 25100U && st.done == 1U);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 75200ULL, 1U, 1U, &shot, &dt) == 0);
    }

    // 5. Real 4-way non-flat rotation auto-cancel (and non-cancelling edge cases)
    {
        Tb376fcHid2SbOrientSyncState st{};
        tb376fc_hid2_sb_sync_init(&st, 1U);
        tb376fc_hid2_sb_sync_arm(&st, 20000ULL);

        // Boot initial latch (0 -> LandscapeLeft), same-orient, flat transitions, or pre-arm transitions do NOT cancel
        tb376fc_hid2_sb_sync_on_real_orient_change(&st, 0U, TB376FC_HID2_ORIENT_LANDSCAPE_LEFT, 21000ULL);
        CHECK(st.done == 0U);
        tb376fc_hid2_sb_sync_on_real_orient_change(
            &st, TB376FC_HID2_ORIENT_LANDSCAPE_LEFT, TB376FC_HID2_ORIENT_LANDSCAPE_LEFT, 21500ULL);
        CHECK(st.done == 0U);
        tb376fc_hid2_sb_sync_on_real_orient_change(
            &st, TB376FC_HID2_ORIENT_LANDSCAPE_LEFT, TB376FC_HID2_ORIENT_FACE_UP, 22000ULL);
        CHECK(st.done == 0U);
        tb376fc_hid2_sb_sync_on_real_orient_change(
            &st, TB376FC_HID2_ORIENT_FACE_UP, TB376FC_HID2_ORIENT_LANDSCAPE_LEFT, 22500ULL);
        CHECK(st.done == 0U);
        tb376fc_hid2_sb_sync_on_real_orient_change(
            &st, TB376FC_HID2_ORIENT_LANDSCAPE_LEFT, TB376FC_HID2_ORIENT_PORTRAIT, 19999ULL); // before armMs
        CHECK(st.done == 0U);

        // Genuine 4-way rotation AFTER armMs -> auto-cancels both shots!
        tb376fc_hid2_sb_sync_on_real_orient_change(
            &st, TB376FC_HID2_ORIENT_LANDSCAPE_LEFT, TB376FC_HID2_ORIENT_PORTRAIT, 23000ULL);
        CHECK(st.done == 1U);
        uint32_t shot = 0U, dt = 0U;
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 30000ULL, 1U, 1U, &shot, &dt) == 0);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 45000ULL, 1U, 1U, &shot, &dt) == 0);

        // Real 4-way rotation BETWEEN Shot #0 and Shot #1 cancels Shot #1
        tb376fc_hid2_sb_sync_arm(&st, 50000ULL);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 58000ULL, 1U, 1U, &shot, &dt) == 1);
        CHECK(shot == 0U && st.done == 0U);
        tb376fc_hid2_sb_sync_on_real_orient_change(
            &st, TB376FC_HID2_ORIENT_PORTRAIT, TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT, 62000ULL);
        CHECK(st.done == 1U);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 75000ULL, 1U, 1U, &shot, &dt) == 0);
    }

    // 6. Handheld target preservation (Portrait, LandscapeRight, LandscapeLeft, PortraitUpsideDown)
    //    AND boot-flat 0x67 fallback AND skipping FaceUp after seen=1
    {
        const uint8_t def270 = tb376fc_hid2_default_orient_for_disp_rot(270U);
        // Boot flat on desk -> target resolves to 0x67 LandscapeLeft (valid non-flat -> fires!)
        uint8_t seenFlat = 0U;
        const uint8_t flatTarget = tb376fc_hid2_resolve_boot_orient(
            TB376FC_HID2_ORIENT_FACE_UP, def270, &seenFlat);
        CHECK(flatTarget == TB376FC_HID2_ORIENT_LANDSCAPE_LEFT);
        CHECK(tb376fc_hid2_is_nonflat_orient(flatTarget) == 1);
        CHECK(tb376fc_hid2_orientation_to_apple_usage(flatTarget) == 0x67U);
        CHECK(seenFlat == 0U);

        // Boot handheld in Portrait / LandscapeRight -> preserves exact handheld target!
        for (uint8_t ori = TB376FC_HID2_ORIENT_PORTRAIT; ori <= TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT; ++ori) {
            uint8_t seen = 0U;
            const uint8_t target = tb376fc_hid2_resolve_boot_orient(ori, def270, &seen);
            CHECK(target == ori && seen == 1U);
            CHECK(tb376fc_hid2_is_nonflat_orient(target) == 1);
        }

        // User booted handheld (seen=1), then laid flat (FaceUp) -> resolves to FaceUp -> is_nonflat == 0 (skip!)
        uint8_t seenHandheld = 1U;
        const uint8_t laidFlat = tb376fc_hid2_resolve_boot_orient(
            TB376FC_HID2_ORIENT_FACE_UP, def270, &seenHandheld);
        CHECK(laidFlat == TB376FC_HID2_ORIENT_FACE_UP);
        CHECK(tb376fc_hid2_is_nonflat_orient(laidFlat) == 0);
    }

    // 7. Kill-switch tb376fc-hid-sb-sync=0 disables arm & poll completely
    {
        Tb376fcHid2SbOrientSyncState st{};
        tb376fc_hid2_sb_sync_init(&st, 0U);
        tb376fc_hid2_sb_sync_arm(&st, 10000ULL);
        CHECK(st.enabled == 0U && st.armed == 0U);
        uint32_t shot = 0U, dt = 0U;
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 18000ULL, 1U, 1U, &shot, &dt) == 0);
        CHECK(tb376fc_hid2_sb_sync_poll_due(&st, 35000ULL, 1U, 1U, &shot, &dt) == 0);
    }

    // 8. S2Idle standby sleep unchanged (15000 ms when panel OFF) & awake QSH poll stays 100 ms
    {
        CHECK(tb376fc_hid2_poll_sleep_ms_open_wake(0U, 1U, 20U, 1U, 1U, 1U, 0U, 0U)
              == TB376FC_HID2_STANDBY_SLEEP_MS);
        CHECK(tb376fc_hid2_poll_sleep_ms_open_wake(0U, 1U, 20U, 1U, 1U, 1U, 1U, 0U)
              == TB376FC_HID2_STANDBY_SLEEP_MS);
        CHECK(tb376fc_hid2_poll_sleep_ms_open_wake(1U, 1U, 20U, 1U, 1U, 1U, 0U, 0U)
              == TB376FC_HID2_AWAKE_POLL_QSH_LIVE_MS);
    }
}

} // namespace

int main() {
    testBootModeAndForbiddenRanges();
    testHidReportDescriptorsAndForbiddenMenu();
    testHallDebounceAndRoSampling();
    testNt36536StylusDecoder();
    testQshSensorBridgeAndHwAbsent();
    testPogoKeyboardProbeAndTranslator();
    testTopLevelLifecycleEntrypoints();
    testLandscapeOrientationAndAppleVendorAccel();
    testStandbySleepAndSubLuxAlsMlux();
    testLidWakeReplayAndWakeHint();
    testCoverOpenWakeReliability();
    testCoverOpenWakeEdgeCases();
    testBootFlatOrientResolve();
    testPostSpringBoardOrientSync();
    std::printf("PASS [test_sensors_peripherals]: 9/9 suites (Hall RO, NT36536 Stylus, QSH Accel/Gyro/ALS, Pogo Kbd/Trackpad, Safety/Descriptors, Landscape 0xFF0C 0x64..0x6A, 15000ms Standby+Wake & 0.1-lux ALS, Lid-Wake replay + 80ms hold + HALL_COVER hint, Cover-Open Wake + Boot-Flat Orient Resolve + Post-SB Orient Sync) passed!\n");
    return 0;
}
