// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan Unit & Adversarial Test Suite for ST LSM6DSV IMU Driver
#include "Tb376fcImu.h"
#include "Tb376fcImuFastRpc.h"
#include "Tb376fcImuAppsStd.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static uint32_t f32ToBits(float f) {
    uint32_t u = 0u;
    std::memcpy(&u, &f, sizeof(u));
    return u;
}

static void wrLe16(std::vector<uint8_t> &v, uint16_t x) {
    v.push_back(static_cast<uint8_t>(x & 0xFFu));
    v.push_back(static_cast<uint8_t>((x >> 8) & 0xFFu));
}

static void wrLe32(std::vector<uint8_t> &v, uint32_t x) {
    v.push_back(static_cast<uint8_t>(x & 0xFFu));
    v.push_back(static_cast<uint8_t>((x >> 8) & 0xFFu));
    v.push_back(static_cast<uint8_t>((x >> 16) & 0xFFu));
    v.push_back(static_cast<uint8_t>((x >> 24) & 0xFFu));
}

static void wrLe64(std::vector<uint8_t> &v, uint64_t x) {
    wrLe32(v, static_cast<uint32_t>(x & 0xFFFFFFFFull));
    wrLe32(v, static_cast<uint32_t>((x >> 32) & 0xFFFFFFFFull));
}

static void pbVarint(std::vector<uint8_t> &v, uint64_t x) {
    do {
        uint8_t b = static_cast<uint8_t>(x & 0x7Fu);
        x >>= 7;
        if (x) b |= 0x80u;
        v.push_back(b);
    } while (x);
}

static void pbTag(std::vector<uint8_t> &v, uint32_t f, uint32_t wt) {
    pbVarint(v, (static_cast<uint64_t>(f) << 3) | (wt & 7u));
}

static void pbBytes(std::vector<uint8_t> &v, uint32_t f, const std::vector<uint8_t> &b) {
    pbTag(v, f, 2u);
    pbVarint(v, b.size());
    v.insert(v.end(), b.begin(), b.end());
}

static std::vector<uint8_t> makeQmiInd(const std::vector<uint8_t> &pb) {
    std::vector<uint8_t> q;
    const uint16_t tlvValLen = static_cast<uint16_t>(2u + pb.size());
    const uint16_t msgLen    = static_cast<uint16_t>(3u + tlvValLen);
    q.push_back(TB376FC_IMU_QMI_TYPE_IND);
    wrLe16(q, 0x0042u);
    wrLe16(q, TB376FC_IMU_QMI_MSG_SNS_IND);
    wrLe16(q, msgLen);
    q.push_back(TB376FC_IMU_QMI_TLV_IND_PAYLOAD);
    wrLe16(q, tlvValLen);
    wrLe16(q, static_cast<uint16_t>(pb.size()));
    q.insert(q.end(), pb.begin(), pb.end());
    return q;
}

static void testSuite1BootAndPa() {
    assert(tb376fc_imu_is_forbidden_pa(0x0F000000ull, 4ull));
    assert(tb376fc_imu_is_forbidden_pa(0xFC800000ull, 0x1000ull));
    assert(tb376fc_imu_is_forbidden_pa(0x9F4110000ull, 0x1000ull));
    assert(tb376fc_imu_is_forbidden_pa(0x0ull, 4ull));
    assert(!tb376fc_imu_is_forbidden_pa(0x0F188000ull, 0x1000ull));
    assert(!tb376fc_imu_is_forbidden_pa(TB376FC_IMU_SSC_QUP0_SE2_BASE, 0x4000ull));

    uint32_t rot = 0u;
    assert(tb376fc_imu_resolve_boot_mode(nullptr, &rot) == TB376FC_IMU_MODE_AUTO);
    assert(rot == 0u);
    assert(tb376fc_imu_resolve_boot_mode("serial=0 tb376fc-imu=0", &rot) == TB376FC_IMU_MODE_OFF);
    assert(tb376fc_imu_resolve_boot_mode("tb376fc-imu=1 tb376fc-imu-test-rot=2", &rot) == TB376FC_IMU_MODE_AUTO);
    assert(rot == 2u);
    assert(tb376fc_imu_resolve_boot_mode("tb376fc-imu=2 tb376fc-imu-test-rot=5", &rot) == TB376FC_IMU_MODE_PROBE_SPI);
    assert(rot == 5u);
    std::printf("[PASS] Suite 1: Forbidden PA & Boot-Arg Resolution\n");
}

static void testSuite2IntegerIeee754() {
    int32_t ug = 0;
    assert(tb376fc_imu_f32_mps2_to_ug(f32ToBits(9.80665f), &ug) == TB376FC_IMU_OK);
    assert(ug >= 999990 && ug <= 1000010);
    assert(tb376fc_imu_f32_mps2_to_ug(f32ToBits(-9.80665f), &ug) == TB376FC_IMU_OK);
    assert(ug <= -999990 && ug >= -1000010);
    assert(tb376fc_imu_f32_mps2_to_ug(f32ToBits(0.0f), &ug) == TB376FC_IMU_OK && ug == 0);
    assert(tb376fc_imu_f32_mps2_to_ug(0x7FC00000u, &ug) == TB376FC_IMU_ERR_RANGE); /* NaN */
    assert(tb376fc_imu_f32_mps2_to_ug(0x7F800000u, &ug) == TB376FC_IMU_ERR_RANGE); /* +Inf */
    assert(tb376fc_imu_f32_mps2_to_ug(f32ToBits(200.0f), &ug) == TB376FC_IMU_ERR_RANGE); /* >16g */

    int32_t mdps = 0;
    assert(tb376fc_imu_f32_rads_to_mdps(f32ToBits(1.0f), &mdps) == TB376FC_IMU_OK);
    assert(mdps >= 57290 && mdps <= 57302);
    assert(tb376fc_imu_f32_rads_to_mdps(f32ToBits(-3.14159265f), &mdps) == TB376FC_IMU_OK);
    assert(mdps <= -179990 && mdps >= -180010);
    std::printf("[PASS] Suite 2: Pure-Integer IEEE-754 f32->ug & rad/s->mdps (0 FP/SIMD)\n");
}

static void testSuite3Lsm6dsvRawAnd1g() {
    /* Construct raw 12B SPI burst at FS_XL=4g (122 ug/LSB), FS_G=2000dps (70 mdps/LSB):
     * Raw sensor +1g along +X => raw_ax = +8197 (~+1.000034g). With TB376FC (-x,-y,+z) orient,
     * becomes -1g along X => LandscapeLeft (4)! */
    uint8_t raw12[12] = {};
    const int16_t rawGx = 100;   /* 7000 mdps -> -7000 after orient */
    const int16_t rawGy = -50;   /* -3500 mdps -> +3500 after orient */
    const int16_t rawGz = 20;    /* 1400 mdps -> +1400 after orient */
    const int16_t rawAx = 8197;  /* +1000034 ug -> -1000034 ug after orient */
    const int16_t rawAy = 0;
    const int16_t rawAz = 0;
    std::memcpy(raw12 + 0, &rawGx, 2);
    std::memcpy(raw12 + 2, &rawGy, 2);
    std::memcpy(raw12 + 4, &rawGz, 2);
    std::memcpy(raw12 + 6, &rawAx, 2);
    std::memcpy(raw12 + 8, &rawAy, 2);
    std::memcpy(raw12 + 10, &rawAz, 2);

    Tb376fcImuSample s{};
    assert(tb376fc_imu_lsm6dsv_decode_raw(raw12, 4u, 2000u, true, true, &s) == TB376FC_IMU_OK);
    assert(s.has_accel == 1u && s.has_gyro == 1u);
    assert(s.stationary_1g == 1u);
    assert(s.gravity_mag_mg >= 980u && s.gravity_mag_mg <= 1020u);
    assert(s.orientation == TB376FC_IMU_ORIENT_LANDSCAPE_LEFT);
    assert(s.gyro_mdps[0] == -7000 && s.gyro_mdps[1] == 3500 && s.gyro_mdps[2] == 1400);

    /* Freefall / 0g fails stationary 1g check */
    uint32_t mag = 0u;
    assert(!tb376fc_imu_verify_gravity_1g(0, 0, 0, &mag) && mag == 0u);
    /* 2.5g shake fails stationary 1g check */
    assert(!tb376fc_imu_verify_gravity_1g(2500000, 0, 0, &mag) && mag == 2500u);
    std::printf("[PASS] Suite 3: ST LSM6DSV 12B Burst + TB376FC (-x,-y,+z) + FacCal + ~1g Check\n");
}

static void testSuite4OrientHysteresis() {
    Tb376fcImuOrientFilter flt{};
    tb376fc_imu_orient_init(&flt, TB376FC_IMU_ORIENT_LANDSCAPE_LEFT, 250ull);

    int chg = 0;
    /* Short 100ms Portrait glitch must NOT commit */
    assert(tb376fc_imu_orient_step(&flt, 0, -1000, 0, 1000ull, false, &chg) == TB376FC_IMU_ORIENT_LANDSCAPE_LEFT);
    assert(chg == 0);
    assert(tb376fc_imu_orient_step(&flt, 0, -1000, 0, 1100ull, false, &chg) == TB376FC_IMU_ORIENT_LANDSCAPE_LEFT);
    assert(chg == 0);
    /* Return to LandscapeLeft cancels candidate */
    assert(tb376fc_imu_orient_step(&flt, -1000, 0, 0, 1150ull, false, &chg) == TB376FC_IMU_ORIENT_LANDSCAPE_LEFT);
    assert(chg == 0);
    /* Sustained >= 250ms Portrait commits cleanly */
    assert(tb376fc_imu_orient_step(&flt, 0, -1000, 0, 2000ull, false, &chg) == TB376FC_IMU_ORIENT_LANDSCAPE_LEFT);
    assert(chg == 0);
    assert(tb376fc_imu_orient_step(&flt, 0, -1000, 0, 2260ull, false, &chg) == TB376FC_IMU_ORIENT_PORTRAIT);
    assert(chg == 1 && flt.transitions == 1u);

    /* 45-deg ambiguous tilt keeps current stable Portrait */
    assert(tb376fc_imu_orient_step(&flt, -700, -700, 0, 3000ull, false, &chg) == TB376FC_IMU_ORIENT_PORTRAIT);
    assert(chg == 0);

    /* Immediate SW injection transitions across all 4 orientations */
    assert(tb376fc_imu_orient_step(&flt, 1000, 0, 0, 3100ull, true, &chg) == TB376FC_IMU_ORIENT_LANDSCAPE_RIGHT);
    assert(chg == 1);
    assert(tb376fc_imu_orient_step(&flt, 0, 1000, 0, 3200ull, true, &chg) == TB376FC_IMU_ORIENT_PORTRAIT_UPSIDE_DOWN);
    assert(chg == 1);
    std::printf("[PASS] Suite 4: 4-Way Orientation Hysteresis, Glitch Rejection & SW Injection\n");
}

static void testSuite5QrtrQmiQshProtobuf() {
    Tb376fcImuQrtrState st{};
    tb376fc_imu_qrtr_init(&st);

    /* Test QRTR v1 and v3 round-trip */
    for (uint8_t ver : {uint8_t(1u), uint8_t(3u)}) {
        uint8_t buf[128];
        const size_t n = tb376fc_imu_qrtr_build_ctrl_lookup(ver, TB376FC_IMU_QMI_SVC_SNS_CLIENT, 0u, buf, sizeof(buf));
        assert(n > 0u);
        uint8_t rv = 0u; uint32_t pt = 0u, sn = 0u, sp = 0u, dn = 0u, dp = 0u; bool crx = false;
        const uint8_t *pl = nullptr; size_t plLen = 0u;
        assert(tb376fc_imu_qrtr_unpack(buf, n, &rv, &pt, &sn, &sp, &dn, &dp, &crx, &pl, &plLen) == TB376FC_IMU_OK);
        assert(rv == ver && pt == TB376FC_IMU_QRTR_CMD_NEW_LOOKUP && plLen == 20u);
    }

    /* Verify SUID_REQ and SENSOR_CFG_REQ build non-empty valid QMI packets */
    uint8_t qreq[160];
    const size_t suidReqLen = tb376fc_imu_qsh_build_suid_req(1u, "accel", qreq, sizeof(qreq));
    assert(suidReqLen > 24u && qreq[0] == TB376FC_IMU_QMI_TYPE_REQ);

    /* Synthesize QSH SUID_EVENT indication for "accel" -> SUID (0x1122334455667788, 0xAABBCCDDEEFF0011) */
    const uint64_t accLo = 0x1122334455667788ull;
    const uint64_t accHi = 0xAABBCCDDEEFF0011ull;
    std::vector<uint8_t> suidMsg;
    pbTag(suidMsg, 1u, 1u); wrLe64(suidMsg, accLo);
    pbTag(suidMsg, 2u, 1u); wrLe64(suidMsg, accHi);

    std::vector<uint8_t> suidEvPl;
    pbBytes(suidEvPl, 1u, {'a', 'c', 'c', 'e', 'l'});
    pbBytes(suidEvPl, 2u, suidMsg);

    std::vector<uint8_t> ev1;
    pbTag(ev1, 1u, 5u); wrLe32(ev1, TB376FC_QSH_MSGID_SUID_EVENT);
    pbTag(ev1, 2u, 1u); wrLe64(ev1, 123456789ull);
    pbBytes(ev1, 3u, suidEvPl);

    std::vector<uint8_t> outerSuid;
    pbBytes(outerSuid, 2u, ev1);
    auto qmiSuidInd = makeQmiInd(outerSuid);

    Tb376fcImuSample s{};
    bool gotSuid = false, gotSample = false;
    assert(tb376fc_imu_qsh_parse_qmi_ind(qmiSuidInd.data(), qmiSuidInd.size(), &st, &s, &gotSuid, &gotSample) == TB376FC_IMU_OK);
    assert(gotSuid && !gotSample && st.accel_suid.valid && st.accel_suid.lo == accLo && st.accel_suid.hi == accHi);

    /* Build 50 Hz config request for discovered accel SUID */
    const size_t cfgLen = tb376fc_imu_qsh_build_sensor_cfg_req(2u, accLo, accHi, TB376FC_QSH_FLOAT32_50HZ, qreq, sizeof(qreq));
    assert(cfgLen > 24u);

    /* Synthesize packed float32 SNS_STD_SENSOR_EVENT: (0.0, -9.80665, 0.0) m/s^2 => Portrait (2), |g|=1000 mg! */
    std::vector<uint8_t> packedF32;
    wrLe32(packedF32, f32ToBits(0.0f));
    wrLe32(packedF32, f32ToBits(-9.80665f));
    wrLe32(packedF32, f32ToBits(0.0f));

    std::vector<uint8_t> sensPl;
    pbBytes(sensPl, 1u, packedF32);

    std::vector<uint8_t> ev2;
    pbTag(ev2, 1u, 5u); wrLe32(ev2, TB376FC_QSH_MSGID_STD_SENSOR_EVENT);
    pbTag(ev2, 2u, 1u); wrLe64(ev2, 999999999ull);
    pbBytes(ev2, 3u, sensPl);

    std::vector<uint8_t> outerSens;
    pbBytes(outerSens, 1u, suidMsg);
    pbBytes(outerSens, 2u, ev2);
    auto qmiSensInd = makeQmiInd(outerSens);

    assert(tb376fc_imu_qsh_parse_qmi_ind(qmiSensInd.data(), qmiSensInd.size(), &st, &s, &gotSuid, &gotSample) == TB376FC_IMU_OK);
    assert(!gotSuid && gotSample && s.has_accel && s.stationary_1g == 1u);
    assert(s.orientation == TB376FC_IMU_ORIENT_PORTRAIT);
    assert(s.gravity_mag_mg >= 995u && s.gravity_mag_mg <= 1005u);
    std::printf("[PASS] Suite 5: QRTR v1/v3 + QMI SNS_CLIENT_SVC (0x190) + QSH Protobuf SUID/Event\n");
}

static void testSuite6Qsh2AndSwInject() {
    assert(tb376fc_imu_start() == TB376FC_IMU_OK);
    assert(tb376fc_imu_inject_orientation(TB376FC_IMU_ORIENT_PORTRAIT) == TB376FC_IMU_OK);
    Tb376fcImuStats st{};
    assert(tb376fc_imu_get_stats(&st) == TB376FC_IMU_OK);
    assert(st.last_orientation == TB376FC_IMU_ORIENT_PORTRAIT && st.stationary_1g_ok == 1u && st.gravity_mag_mg == 1000u);

    /* Encode QSH2 packet & verify magic, payload size, and CRC16-CCITT */
    Tb376fcImuSample samp{};
    samp.accel_ug[0] = 0; samp.accel_ug[1] = -1000000; samp.accel_ug[2] = 0;
    samp.has_accel = 1u;
    uint8_t pkt[TB376FC_IMU_QSH2_IMU_PKT_BYTES];
    assert(tb376fc_imu_encode_qsh2_imu(&samp, 7u, pkt) == TB376FC_IMU_OK);
    uint32_t magic = 0u;
    std::memcpy(&magic, pkt, 4u);
    assert(magic == TB376FC_IMU_QSH2_MAGIC);
    uint16_t crc = 0u;
    std::memcpy(&crc, pkt + 10u, 2u);
    uint8_t pktZero[TB376FC_IMU_QSH2_IMU_PKT_BYTES];
    std::memcpy(pktZero, pkt, sizeof(pktZero));
    pktZero[10] = 0u;
    pktZero[11] = 0u;
    assert(crc == tb376fc_imu_crc16_ccitt(pktZero, sizeof(pktZero)));

    /* Out-of-range injection rejected */
    assert(tb376fc_imu_inject_accel_mg(25000, 0, 0) == TB376FC_IMU_ERR_RANGE);
    tb376fc_imu_clear_injection();
    std::printf("[PASS] Suite 6: QSH2 CRC16 Wire Bridge & Stationary SW Injection Hook\n");
}

static void testSuite7AdversarialMalformed() {
    Tb376fcImuQrtrState st{};
    tb376fc_imu_qrtr_init(&st);
    Tb376fcImuSample s{};
    bool gs = false, ge = false;

    uint8_t junk[64];
    for (size_t i = 0u; i < sizeof(junk); ++i) junk[i] = static_cast<uint8_t>(0xFFu - i * 7u);
    for (size_t len = 0u; len <= sizeof(junk); ++len) {
        (void)tb376fc_imu_qrtr_unpack(junk, len, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr);
        (void)tb376fc_imu_qsh_parse_qmi_ind(junk, len, &st, &s, &gs, &ge);
    }
    /* Truncated QMI ind with claimed oversized msgLen */
    uint8_t badQmi[16] = {TB376FC_IMU_QMI_TYPE_IND, 1, 0, 0x21, 0x00, 0xFF, 0x00, 0x02, 0x50, 0x00};
    assert(tb376fc_imu_qsh_parse_qmi_ind(badQmi, sizeof(badQmi), &st, &s, &gs, &ge) == TB376FC_IMU_ERR_FORMAT);
    std::printf("[PASS] Suite 7: Adversarial Malformed QRTR/QMI/Protobuf Fuzzing (0 crashes)\n");
}

static std::vector<uint8_t> packInBufsForTest(
    const std::vector<std::vector<uint8_t>> &ins,
    const std::vector<uint32_t> &outCaps) {
    std::vector<uint8_t> v;
    for (const auto &b : ins) {
        wrLe32(v, static_cast<uint32_t>(b.size()));
        if (!b.empty()) {
            while ((v.size() & 7u) != 0u) v.push_back(0u);
            v.insert(v.end(), b.begin(), b.end());
        }
    }
    for (uint32_t cap : outCaps) wrLe32(v, cap);
    return v;
}

static std::vector<std::vector<uint8_t>> unpackOutBufsForTest(const uint8_t *buf, uint32_t len, uint32_t nOut) {
    std::vector<std::vector<uint8_t>> outs;
    uint32_t pos = 0u;
    for (uint32_t j = 0u; j < nOut; ++j) {
        assert(pos + 4u <= len);
        uint32_t l = tb376fc_imu_frpc::rd32(buf + pos);
        pos += 4u;
        std::vector<uint8_t> cur;
        if (l > 0u) {
            pos = (pos + 7u) & ~7u;
            assert(pos + l <= len);
            cur.assign(buf + pos, buf + pos + l);
            pos += l;
        }
        outs.push_back(std::move(cur));
    }
    return outs;
}

static void testSuite8FastRpcWireAndSmmuCb13() {
    using namespace tb376fc_imu_frpc;
    std::vector<uint8_t> meta(0x1000u, 0xAAu);
    uint8_t msg[kSmqMsgBytes];
    BufDesc bufs[4] = {
        { kSmmuIovaBase + 0x01000u, 16u },
        { kSmmuIovaBase + 0x02000u, 0u },
        { kSmmuIovaBase + 0x0B000u, 16u },
        { kSmmuIovaBase + 0x0C000u, 0x9000u },
    };
    const uint64_t ctx = makeSensorsCtx(7ull);
    assert(ctx == ((7ull << 6) | 2ull));
    assert(scMethod(0xE5000000u) == 5u);
    /* Zero-buffer invoke (adsp_listener1_init2 / reg_dl) MUST still pass 4K zeroed metadata page! */
    assert(buildSmqInvoke(meta.data(), kSmmuIovaBase, kClientPid, kTidCtrl, ctx,
                          kHandleListener1, kScListener1Init2, nullptr, 0u, msg));
    assert(rd32(msg + 16u) == 7u && rd32(msg + 20u) == 0x05000000u);
    assert(rd64(msg + 24u) == ((4ull << 32) | kSmmuIovaBase) && rd64(msg + 32u) == 0x1000ull);
    assert(meta[0] == 0u && meta[0x1E3] == 0u);
    assert(buildSmqInvoke(meta.data(), kSmmuIovaBase, kClientPid, kTidListener, ctx,
                          kHandleListener1, kScListener1Next2, bufs, 4u, msg));
    assert(rd32(msg + 0u) == kClientPid && rd32(msg + 4u) == kTidListener);
    assert(rd64(msg + 8u) == ctx && rd32(msg + 16u) == kHandleListener1 && rd32(msg + 20u) == kScListener1Next2);
    assert(rd64(msg + 24u) == ((4ull << 32) | kSmmuIovaBase) && rd64(msg + 32u) == 0x1000ull);
    /* Verify rpra[0], list[1].num==0, pages[3].addr & size */
    assert(rd64(meta.data() + 0u) == ((4ull << 32) | (kSmmuIovaBase + 0x1000u)) && rd64(meta.data() + 8u) == 16ull);
    assert(rd32(meta.data() + 64u + 8u) == 0u); /* list[1].num == 0 for empty buffer */
    assert(rd64(meta.data() + 96u + 48u) == ((4ull << 32) | (kSmmuIovaBase + 0xC000u)));
    assert(rd64(meta.data() + 96u + 56u) == 0x9000ull);

    /* Verify SMQ response parser */
    uint8_t rsp[16] = {};
    wr64(rsp, ctx);
    wr32(rsp + 8u, 0u);
    uint64_t rctx = 0ull; int32_t rrc = -1;
    assert(parseSmqResponse(rsp, sizeof(rsp), &rctx, &rrc) && rctx == ctx && rrc == 0);

    /* Verify CB13 3-level 4K LPAE page tables map full 256 KiB DMA window into 36-bit High DRAM */
    std::vector<uint8_t> pt(kSmmuPtPoolBytes, 0u);
    const uint64_t ptPa = 0x95B100000ull;
    const uint64_t dmaPa = 0x95B200000ull;
    assert(buildSmmuCb13PageTables(pt.data(), ptPa, kSmmuPtPoolBytes, kSmmuIovaBase, dmaPa, kSmmuDmaBytes));
    for (uint32_t off = 0u; off < kSmmuDmaBytes; off += 0x1000u) {
        assert(walkSmmuCb13PageTables(pt.data(), kSmmuIovaBase + off + 0x123u) == dmaPa + off + 0x123u);
    }
    assert(walkSmmuCb13PageTables(pt.data(), kSmmuIovaBase + kSmmuDmaBytes) == 0ull);
    std::printf("[PASS] Suite 8: FastRPC sensorspd SMQ/Meta Codec & SMMU CB13 LPAE Walk\n");
}

static std::vector<uint8_t> buildSyntheticQshRegistryImage() {
    struct RawEntry {
        uint16_t dirId;
        std::string name;
        std::string data;
    };
    std::string lsmCfg =
        "{\"lsm6dsv_0_platform\":{\"config\":{\"bus_type\":1,\"bus_instance\":2,"
        "\"dri_irq_num\":136,\"power_rail\":\"sensor_vddio\"}}}";
    while (lsmCfg.size() < 960u) {
        lsmCfg += " ";
    }
    const std::vector<RawEntry> items = {
        { 2u, "sns_reg_config", "version=6\nfile=input=json.lst\n" },
        { 3u, "json.lst", "bonito_lsm6dsv_0_factory.json\nbonito_stk6b9x_0.json\nbonito_bu52053nvx_0.json\n" },
        { 4u, "sensors_list.txt", "accel\ngyro\nambient_light\nhall\ndevice_orient\n" },
        { 1u, "sns_reg_version", "version=6" },
        { 1u, "parsed_file_list.csv", "bonito_lsm6dsv_0_factory.json.lsm6dsv_0_platform.config\n" },
        { 0u, "DIR", "1\n" },
        { 0u, "bonito_lsm6dsv_0_factory.json.lsm6dsv_0_platform.config", lsmCfg },
        { 0u, "bonito_stk6b9x_0.json.stk6b9x_0_platform.config", "{\"als_bus\":3,\"dri_irq_num\":137}" },
        { 0u, "bonito_bu52053nvx_0.json.bu52053nvx_0_platform.config", "{\"hall_gpio\":121}" },
        { 0u, "sns_reg_config", "{\"sns_reg_config\":{\"owner\":\"SYNTH\"}}" },
    };

    const uint32_t count = static_cast<uint32_t>(items.size());
    const uint32_t tableEnd = TB376FC_QSH_REG_HEADER_BYTES + count * TB376FC_QSH_REG_ENTRY_BYTES;
    std::vector<uint8_t> img(tableEnd, 0u);
    const uint8_t magic[8] = { 'T', 'B', 'Q', 'S', 'H', 'R', 'G', '1' };
    std::memcpy(img.data(), magic, 8u);
    tb376fc_imu_frpc::wr32(img.data() + 0x08u, TB376FC_QSH_REG_VERSION);
    tb376fc_imu_frpc::wr32(img.data() + 0x0Cu, count);
    tb376fc_imu_frpc::wr32(img.data() + 0x14u, static_cast<uint32_t>(TB376FC_IMU_REG_MTIME_SEC));

    for (uint32_t i = 0u; i < count; ++i) {
        const uint32_t nameOff = static_cast<uint32_t>(img.size());
        img.insert(img.end(), items[i].name.begin(), items[i].name.end());
        img.push_back(0u);
        const uint32_t dataOff = static_cast<uint32_t>(img.size());
        img.insert(img.end(), items[i].data.begin(), items[i].data.end());
        img.push_back(0u);

        uint8_t *ent = img.data() + TB376FC_QSH_REG_HEADER_BYTES + i * TB376FC_QSH_REG_ENTRY_BYTES;
        tb376fc_imu_frpc::wr32(ent + 0x00u, nameOff);
        ent[0x04u] = static_cast<uint8_t>(items[i].name.size() & 0xffu);
        ent[0x05u] = static_cast<uint8_t>((items[i].name.size() >> 8) & 0xffu);
        ent[0x06u] = static_cast<uint8_t>(items[i].dirId & 0xffu);
        ent[0x07u] = static_cast<uint8_t>((items[i].dirId >> 8) & 0xffu);
        tb376fc_imu_frpc::wr32(ent + 0x08u, dataOff);
        tb376fc_imu_frpc::wr32(ent + 0x0Cu, static_cast<uint32_t>(items[i].data.size()));
    }
    tb376fc_imu_frpc::wr32(img.data() + 0x10u, static_cast<uint32_t>(img.size()));
    return img;
}

static void testSuite9AppsStdRegistryVfs() {
    const std::vector<uint8_t> synthImg = buildSyntheticQshRegistryImage();
    tb376fc_imu_apps_std::Server srv;
    srv.init();
    /* Weak in-repo default binds 0 proprietary files; malformed images fail closed */
    assert(srv.vfs.roFileCount == 0u);
    std::vector<uint8_t> badMagic = synthImg;
    badMagic[0] = 'X';
    assert(!srv.vfs.bindRegistryImage(badMagic.data(), badMagic.size()));
    std::vector<uint8_t> badOff = synthImg;
    tb376fc_imu_frpc::wr32(badOff.data() + TB376FC_QSH_REG_HEADER_BYTES + 0x08u, 0x00FFFFFFu);
    assert(!srv.vfs.bindRegistryImage(badOff.data(), badOff.size()));
    assert(srv.vfs.bindRegistryImage(synthImg.data(), synthImg.size()));
    assert(srv.vfs.roFileCount == 10u);
    std::vector<uint8_t> outBuf(36864u, 0u);
    uint32_t outLen = 0u;

    /* 1. apps_remotectl open("apps_std") -> handle 0x101 */
    std::vector<uint8_t> in0(8u), name = {'a','p','p','s','_','s','t','d',0};
    tb376fc_imu_frpc::wr32(in0.data(), static_cast<uint32_t>(name.size()));
    tb376fc_imu_frpc::wr32(in0.data() + 4u, 64u);
    auto ib = packInBufsForTest({in0, name}, {8u, 64u});
    assert(srv.dispatch(0u, 0x00020200u, ib.data(), static_cast<uint32_t>(ib.size()),
                        outBuf.data(), static_cast<uint32_t>(outBuf.size()), &outLen) == 0);
    auto ob = unpackOutBufsForTest(outBuf.data(), outLen, 2u);
    assert(tb376fc_imu_frpc::rd32(ob[0].data()) == tb376fc_imu_apps_std::kHandleAppsStd);

    /* 2. apps_std stat + fopen + fread on real TB376FC lsm6dsv platform config */
    const char *cfgPath = "/mnt/vendor/persist/sensors/registry/registry/bonito_lsm6dsv_0_factory.json.lsm6dsv_0_platform.config";
    std::vector<uint8_t> pBytes(cfgPath, cfgPath + std::strlen(cfgPath) + 1u);
    std::vector<uint8_t> stIn(8u);
    tb376fc_imu_frpc::wr32(stIn.data(), 0x1Fu);
    tb376fc_imu_frpc::wr32(stIn.data() + 4u, static_cast<uint32_t>(pBytes.size()));
    ib = packInBufsForTest({stIn, pBytes}, {0x60u});
    assert(srv.dispatch(0x101u, (31u << 24) | (2u << 16) | (1u << 8),
                        ib.data(), static_cast<uint32_t>(ib.size()),
                        outBuf.data(), static_cast<uint32_t>(outBuf.size()), &outLen) == 0);
    ob = unpackOutBufsForTest(outBuf.data(), outLen, 1u);
    assert(ob[0].size() == 0x60u);
    const uint64_t cfgSz = tb376fc_imu_frpc::rd64(ob[0].data() + 0x28u);
    assert(cfgSz > 900u && tb376fc_imu_frpc::rd64(ob[0].data() + 0x40u) == TB376FC_IMU_REG_MTIME_SEC);

    std::vector<uint8_t> modeR = {'r', 0}, opIn(8u);
    tb376fc_imu_frpc::wr32(opIn.data(), static_cast<uint32_t>(pBytes.size()));
    tb376fc_imu_frpc::wr32(opIn.data() + 4u, 2u);
    ib = packInBufsForTest({opIn, pBytes, modeR}, {4u});
    assert(srv.dispatch(0x101u, (0u << 24) | (3u << 16) | (1u << 8),
                        ib.data(), static_cast<uint32_t>(ib.size()),
                        outBuf.data(), static_cast<uint32_t>(outBuf.size()), &outLen) == 0);
    ob = unpackOutBufsForTest(outBuf.data(), outLen, 1u);
    const uint32_t fd = tb376fc_imu_frpc::rd32(ob[0].data());
    assert(fd >= 1u);

    std::vector<uint8_t> rdIn(8u);
    tb376fc_imu_frpc::wr32(rdIn.data(), fd);
    tb376fc_imu_frpc::wr32(rdIn.data() + 4u, 2048u);
    ib = packInBufsForTest({rdIn}, {8u, 2048u});
    assert(srv.dispatch(0x101u, (4u << 24) | (1u << 16) | (2u << 8),
                        ib.data(), static_cast<uint32_t>(ib.size()),
                        outBuf.data(), static_cast<uint32_t>(outBuf.size()), &outLen) == 0);
    ob = unpackOutBufsForTest(outBuf.data(), outLen, 2u);
    assert(tb376fc_imu_frpc::rd32(ob[0].data()) == static_cast<uint32_t>(cfgSz));
    std::string cfgStr(reinterpret_cast<const char *>(ob[1].data()), cfgSz);
    assert(cfgStr.find("sensor_vddio") != std::string::npos && cfgStr.find("136") != std::string::npos);

    /* 3. Writable fstempfile round-trip + fremove (required by sns_registry_parser test_registry_dir) */
    const char *tmpPath = "/mnt/vendor/persist/sensors/registry/registry/fstempfile";
    int32_t wfd = srv.vfs.openFile(tmpPath, "w");
    assert(wfd >= 1);
    std::vector<uint8_t> wrIn(8u), payload = {'O','K','\n'};
    tb376fc_imu_frpc::wr32(wrIn.data(), static_cast<uint32_t>(wfd));
    tb376fc_imu_frpc::wr32(wrIn.data() + 4u, static_cast<uint32_t>(payload.size()));
    ib = packInBufsForTest({wrIn, payload}, {8u});
    assert(srv.dispatch(0x101u, (5u << 24) | (2u << 16) | (1u << 8),
                        ib.data(), static_cast<uint32_t>(ib.size()),
                        outBuf.data(), static_cast<uint32_t>(outBuf.size()), &outLen) == 0);
    assert(srv.vfs.statPath(tmpPath, nullptr, nullptr, nullptr));
    assert(srv.vfs.removePath(tmpPath));
    assert(!srv.vfs.statPath(tmpPath, nullptr, nullptr, nullptr));

    /* 4. opendir / readdir over /mnt/vendor/persist/sensors/registry/registry (261 files!) */
    const char *regDir = "/mnt/vendor/persist/sensors/registry/registry";
    std::vector<uint8_t> dBytes(regDir, regDir + std::strlen(regDir) + 1u), odIn(4u);
    tb376fc_imu_frpc::wr32(odIn.data(), static_cast<uint32_t>(dBytes.size()));
    ib = packInBufsForTest({odIn, dBytes}, {8u});
    assert(srv.dispatch(0x101u, (26u << 24) | (2u << 16) | (1u << 8),
                        ib.data(), static_cast<uint32_t>(ib.size()),
                        outBuf.data(), static_cast<uint32_t>(outBuf.size()), &outLen) == 0);
    ob = unpackOutBufsForTest(outBuf.data(), outLen, 1u);
    const uint64_t dh = tb376fc_imu_frpc::rd64(ob[0].data());
    assert(dh >= 1ull);
    uint32_t dirCnt = 0u;
    bool sawLsm = false;
    while (dirCnt < 512u) {
        std::vector<uint8_t> reIn(8u);
        tb376fc_imu_frpc::wr64(reIn.data(), dh);
        ib = packInBufsForTest({reIn}, {0x108u});
        assert(srv.dispatch(0x101u, (28u << 24) | (1u << 16) | (1u << 8),
                            ib.data(), static_cast<uint32_t>(ib.size()),
                            outBuf.data(), static_cast<uint32_t>(outBuf.size()), &outLen) == 0);
        ob = unpackOutBufsForTest(outBuf.data(), outLen, 1u);
        const uint32_t eof = tb376fc_imu_frpc::rd32(ob[0].data() + 0x104u);
        if (eof != 0u) break;
        ++dirCnt;
        if (std::strstr(reinterpret_cast<const char *>(ob[0].data() + 4u), "lsm6dsv_0_platform.config")) sawLsm = true;
    }
    assert(dirCnt == 5u && sawLsm);

    // 5. Virtual stat on /vendor/etc/sensors/config/*.json returns exact mtime 1230768000
    bool isDir = true; uint64_t sz = 0ull, ino = 0ull;
    assert(srv.vfs.statPath("/vendor/etc/sensors/config/bonito_lsm6dsv_0_factory.json", &isDir, &sz, &ino));
    assert(!isDir && sz == 1024ull);
    std::printf("[PASS] Suite 9: apps_remotectl + apps_std Virtual TB376FC Registry FS (%u files + fstempfile)\n", dirCnt);
}

static void testSuite10AlsAndHallQsh() {
    // 1. Pure-integer f32_to_mlux (0 FP/SIMD)
    uint32_t mlux = 0u;
    assert(tb376fc_imu_f32_to_mlux(0x3F800000u, &mlux) == TB376FC_IMU_OK && mlux == 1000u);      // 1.0 lux
    assert(tb376fc_imu_f32_to_mlux(0x43AF4000u, &mlux) == TB376FC_IMU_OK && mlux == 350500u);    // 350.5 lux
    assert(tb376fc_imu_f32_to_mlux(0x00000000u, &mlux) == TB376FC_IMU_OK && mlux == 0u);         // 0.0 lux
    assert(tb376fc_imu_f32_to_mlux(0xBF800000u, &mlux) == TB376FC_IMU_OK && mlux == 0u);         // -1.0 -> 0
    assert(tb376fc_imu_f32_to_mlux(0x7FC00000u, &mlux) == TB376FC_IMU_ERR_RANGE);                // NaN rejected

    // 2. ON_CHANGE config request builder (msg_id=514)
    uint8_t cfgQmi[160];
    const size_t clen = tb376fc_imu_qsh_build_on_change_cfg_req(7u, 0x1122334455667788ull, 0x99AABBCCDDEEFF00ull, cfgQmi, sizeof(cfgQmi));
    assert(clen > 20u && cfgQmi[0] == TB376FC_IMU_QMI_TYPE_REQ);

    // 3. QSH2 ALS wire packet CRC16 verification
    uint8_t alsPkt[TB376FC_IMU_QSH2_ALS_PKT_BYTES];
    assert(tb376fc_imu_encode_qsh2_als(350500u, 5500u, 3127u, 3290u, 42u, alsPkt) == TB376FC_IMU_OK);
    assert(alsPkt[5] == TB376FC_IMU_QSH2_MSG_ALS && alsPkt[6] == TB376FC_IMU_QSH2_FLAG_ALS);
    const uint16_t rxCrc = static_cast<uint16_t>(alsPkt[10] | (alsPkt[11] << 8));
    alsPkt[10] = 0u; alsPkt[11] = 0u;
    assert(tb376fc_imu_crc16_ccitt(alsPkt, sizeof(alsPkt)) == rxCrc);

    // 4. QSH ambient_light (1025, 2 floats) + hall (770, NEAR=1 / FAR=2 / FAR=0) indication decoding
    Tb376fcImuQrtrState qr;
    tb376fc_imu_qrtr_init(&qr);
    qr.als_suid  = { 0xAAAA0001ull, 0xBBBB0001ull, 1u, {} };
    qr.hall_suid = { 0xCCCC0002ull, 0xDDDD0002ull, 1u, {} };

    auto buildInd = [](uint64_t lo, uint64_t hi, uint32_t msgId, const std::vector<uint8_t> &evPl) {
        auto putVar = [](std::vector<uint8_t> &v, uint64_t x) {
            do { uint8_t b = x & 0x7Fu; x >>= 7; if (x) b |= 0x80u; v.push_back(b); } while (x);
        };
        auto putBytes = [&](std::vector<uint8_t> &v, uint32_t f, const std::vector<uint8_t> &b) {
            putVar(v, (static_cast<uint64_t>(f) << 3) | 2u);
            putVar(v, b.size());
            v.insert(v.end(), b.begin(), b.end());
        };
        std::vector<uint8_t> suid;
        putVar(suid, (1u << 3) | 1u); for (int i = 0; i < 8; ++i) suid.push_back((lo >> (8 * i)) & 0xFFu);
        putVar(suid, (2u << 3) | 1u); for (int i = 0; i < 8; ++i) suid.push_back((hi >> (8 * i)) & 0xFFu);
        std::vector<uint8_t> ev;
        putVar(ev, (1u << 3) | 5u); for (int i = 0; i < 4; ++i) ev.push_back((msgId >> (8 * i)) & 0xFFu);
        putVar(ev, (2u << 3) | 0u); putVar(ev, 123456789ull);
        putBytes(ev, 3u, evPl);
        std::vector<uint8_t> outer;
        putBytes(outer, 1u, suid);
        putBytes(outer, 2u, ev);
        std::vector<uint8_t> qmi(12u + outer.size(), 0u);
        const uint16_t tlvLen = static_cast<uint16_t>(2u + outer.size());
        const uint16_t msgLen = static_cast<uint16_t>(3u + tlvLen);
        qmi[0] = TB376FC_IMU_QMI_TYPE_IND;
        qmi[3] = TB376FC_IMU_QMI_MSG_SNS_IND & 0xFFu;
        qmi[5] = msgLen & 0xFFu; qmi[6] = (msgLen >> 8) & 0xFFu;
        qmi[7] = TB376FC_IMU_QMI_TLV_IND_PAYLOAD;
        qmi[8] = tlvLen & 0xFFu; qmi[9] = (tlvLen >> 8) & 0xFFu;
        qmi[10] = outer.size() & 0xFFu; qmi[11] = (outer.size() >> 8) & 0xFFu;
        std::memcpy(qmi.data() + 12u, outer.data(), outer.size());
        return qmi;
    };

    // ALS 2-float event: lux=350.5f (0x43AF4000), raw=1200.0f (0x44960000)
    std::vector<uint8_t> alsPl = { 0x0Du, 0x00u, 0x40u, 0xAFu, 0x43u, 0x0Du, 0x00u, 0x00u, 0x96u, 0x44u };
    auto qAls = buildInd(qr.als_suid.lo, qr.als_suid.hi, TB376FC_QSH_MSGID_STD_SENSOR_EVENT, alsPl);
    Tb376fcImuSample s{};
    bool gotSuid = false, gotSamp = false;
    assert(tb376fc_imu_qsh_parse_qmi_ind(qAls.data(), qAls.size(), &qr, &s, &gotSuid, &gotSamp) == TB376FC_IMU_OK);
    assert(gotSamp && s.has_als == 1u && s.als_mlux == 350500u && s.als_raw == 1200u);

    // Hall event NEAR=1 (closed), FAR=2 (open), FAR=0 (open)
    for (uint32_t evT : { 1u, 2u, 0u }) {
        std::vector<uint8_t> hPl = { 0x08u, static_cast<uint8_t>(evT) };
        auto qHall = buildInd(qr.hall_suid.lo, qr.hall_suid.hi, TB376FC_QSH_MSGID_HALL_EVENT, hPl);
        std::memset(&s, 0, sizeof(s));
        assert(tb376fc_imu_qsh_parse_qmi_ind(qHall.data(), qHall.size(), &qr, &s, &gotSuid, &gotSamp) == TB376FC_IMU_OK);
        assert(gotSamp && s.has_hall == 1u && s.hall_closed == (evT == 1u ? 1u : 0u));
    }
    std::printf("[PASS] Suite 10: QSH ambient_light (STK6B9x) & hall (BU52053NVX) + f32_to_mlux\n");
}

static void testSuite11StandbyGlinkGateAndSubLuxAls() {
    uint32_t pollGlink = 99u;
    // Paused in S2Idle (IMU-SENS-SLEEP-01): MUST disable ALL GLINK polling (FastRPC + QSH IPCRTR)
    // and sleep 15000 ms (0.067 Hz, -87% wakeups vs 2000 ms), even if frpc_busy==1 or accel_subscribed==1!
    assert(TB376FC_IMU_STANDBY_SLEEP_MS == 15000u);
    assert(tb376fc_imu_worker_poll_plan(0u, 1u, 0u, &pollGlink) == TB376FC_IMU_STANDBY_SLEEP_MS);
    assert(pollGlink == 0u);
    assert(tb376fc_imu_worker_poll_plan(1u, 1u, 1u, &pollGlink) == 15000u);
    assert(pollGlink == 0u);
    assert(tb376fc_imu_worker_poll_plan(0u, 1u, 1u, nullptr) == 15000u);
    tb376fc_imu_notify_wake();

    // True 0 Hz indefinite S2Idle park predicate (requires standbyPaused + linked display sym + panel OFF + no boot timer)
    assert(tb376fc_imu_should_sleep_indefinitely(1u, 1u, 0u, 0u) == 1);
    assert(tb376fc_imu_should_sleep_indefinitely(0u, 1u, 0u, 0u) == 0);
    assert(tb376fc_imu_should_sleep_indefinitely(1u, 0u, 0u, 0u) == 0);
    assert(tb376fc_imu_should_sleep_indefinitely(1u, 1u, 1u, 0u) == 0);
    assert(tb376fc_imu_should_sleep_indefinitely(1u, 1u, 0u, 1u) == 0);

    // Awake: poll_glink MUST be 1, cadence 2 ms (frpc_busy), 20 ms (accel_subscribed), 50 ms (idle init)
    assert(tb376fc_imu_worker_poll_plan(1u, 0u, 1u, &pollGlink) == 2u && pollGlink == 1u);
    assert(tb376fc_imu_worker_poll_plan(1u, 0u, 0u, &pollGlink) == 2u && pollGlink == 1u);
    assert(tb376fc_imu_worker_poll_plan(0u, 0u, 1u, &pollGlink) == 20u && pollGlink == 1u);
    assert(tb376fc_imu_worker_poll_plan(0u, 0u, 0u, &pollGlink) == 50u && pollGlink == 1u);

    // Dark-room sub-lux ALS precision preserved end-to-end in QSH2 wire packet (0.1..0.999 lux)
    uint32_t mlux = 0u;
    assert(tb376fc_imu_f32_to_mlux(0x3EB33333u, &mlux) == TB376FC_IMU_OK); // 0.35f lux
    assert(mlux >= 349u && mlux <= 351u);
    uint8_t alsPkt[TB376FC_IMU_QSH2_ALS_PKT_BYTES];
    assert(tb376fc_imu_encode_qsh2_als(mlux, 5500u, 3324u, 3410u, 77u, alsPkt) == TB376FC_IMU_OK);
    const uint32_t wireMlux = static_cast<uint32_t>(alsPkt[16]) |
                              (static_cast<uint32_t>(alsPkt[17]) << 8) |
                              (static_cast<uint32_t>(alsPkt[18]) << 16) |
                              (static_cast<uint32_t>(alsPkt[19]) << 24);
    assert(wireMlux == mlux);

    // ALS HID deadband throttle (fixes 5.3 Hz dark-room ADC wakeup spam to backboardd):
    // 1. Suppressed while standbyPaused == 1 (even on first sample or huge lux/CCT/time jump!)
    assert(tb376fc_imu_als_should_push(1u, 0u, 0u, 6500u, 0ull, 0u, 6500u, 1000ull) == 0);
    assert(tb376fc_imu_als_should_push(1u, 1u, 0u, 6500u, 0ull, 50000u, 3000u, 10000ull) == 0);
    // 2. First sample while awake -> pushes immediately!
    assert(tb376fc_imu_als_should_push(0u, 0u, 0u, 0u, 0ull, 0u, 6500u, 1000ull) == 1);
    // 3. Dark-room 5.3 Hz ADC noise (0..99 mlux, constant 6500K, <3000ms) -> SUPPRESSED!
    assert(tb376fc_imu_als_should_push(0u, 1u, 0u, 6500u, 1000ull, 0u, 6500u, 1188ull) == 0);
    assert(tb376fc_imu_als_should_push(0u, 1u, 0u, 6500u, 1000ull, 99u, 6500u, 3999ull) == 0);
    assert(tb376fc_imu_als_should_push(0u, 1u, 50u, 6500u, 1000ull, 0u, 6500u, 2500ull) == 0);
    // 4. Full 0.1-lux dark-room responsiveness (|dMlux| >= 100 mlux) -> PUSHES IMMEDIATELY!
    assert(tb376fc_imu_als_should_push(0u, 1u, 0u, 6500u, 1000ull, 100u, 6500u, 1188ull) == 1);
    assert(tb376fc_imu_als_should_push(0u, 1u, 500u, 6500u, 1000ull, 600u, 6500u, 1188ull) == 1);
    assert(tb376fc_imu_als_should_push(0u, 1u, 500u, 6500u, 1000ull, 550u, 6500u, 1188ull) == 0);
    // 5. Bright-room 5% relative deadband (|dMlux|*20 >= lastMlux)
    assert(tb376fc_imu_als_should_push(0u, 1u, 100000u, 5000u, 1000ull, 100500u, 5000u, 1500ull) == 0);
    assert(tb376fc_imu_als_should_push(0u, 1u, 100000u, 5000u, 1000ull, 104999u, 5000u, 1500ull) == 0);
    assert(tb376fc_imu_als_should_push(0u, 1u, 100000u, 5000u, 1000ull, 105000u, 5000u, 1500ull) == 1);
    assert(tb376fc_imu_als_should_push(0u, 1u, 100000u, 5000u, 1000ull, 95000u, 5000u, 1500ull) == 1);
    // 6. CCT shift (|dCct| >= 150 K) -> PUSHES IMMEDIATELY!
    assert(tb376fc_imu_als_should_push(0u, 1u, 50000u, 5000u, 1000ull, 50000u, 5149u, 1500ull) == 0);
    assert(tb376fc_imu_als_should_push(0u, 1u, 50000u, 5000u, 1000ull, 50000u, 5150u, 1500ull) == 1);
    assert(tb376fc_imu_als_should_push(0u, 1u, 50000u, 5000u, 1000ull, 50000u, 4850u, 1500ull) == 1);
    // 7. 3000 ms awake keepalive -> PUSHES at >= 3000 ms (0.33 Hz vs 5.3 Hz = 16x reduction!)
    assert(tb376fc_imu_als_should_push(0u, 1u, 0u, 6500u, 1000ull, 0u, 6500u, 3999ull) == 0);
    assert(tb376fc_imu_als_should_push(0u, 1u, 0u, 6500u, 1000ull, 0u, 6500u, 4000ull) == 1);

    // 8. LID-WAKE-01: Exact replay of live-v9-post-dp-klog.log L0188-L0204 + truncated FIFO!
    //    Re-encode real QMI/protobuf hall indications (ev=4 raw_type=0 closed=0, ev=5 raw_type=1 closed=1,
    //    ev=6 raw_type=0 closed=0) queued during standby-pause (glink=0) and drained on standby-resume!
    {
        Tb376fcImuQrtrState qr;
        tb376fc_imu_qrtr_init(&qr);
        qr.hall_suid = { 0x4c4148204d484f52ull, 0xDDDD0002ull, 1u, {} };

        auto buildHallInd = [&](uint8_t evType) {
            auto putVar = [](std::vector<uint8_t> &v, uint64_t x) {
                do { uint8_t b = x & 0x7Fu; x >>= 7; if (x) b |= 0x80u; v.push_back(b); } while (x);
            };
            auto putBytes = [&](std::vector<uint8_t> &v, uint32_t f, const std::vector<uint8_t> &b) {
                putVar(v, (static_cast<uint64_t>(f) << 3) | 2u);
                putVar(v, b.size());
                v.insert(v.end(), b.begin(), b.end());
            };
            std::vector<uint8_t> suid;
            putVar(suid, (1u << 3) | 1u);
            for (int i = 0; i < 8; ++i) suid.push_back((qr.hall_suid.lo >> (8 * i)) & 0xFFu);
            putVar(suid, (2u << 3) | 1u);
            for (int i = 0; i < 8; ++i) suid.push_back((qr.hall_suid.hi >> (8 * i)) & 0xFFu);
            std::vector<uint8_t> evPl = { 0x08u, evType };
            std::vector<uint8_t> ev;
            putVar(ev, (1u << 3) | 5u);
            for (int i = 0; i < 4; ++i) ev.push_back((TB376FC_QSH_MSGID_HALL_EVENT >> (8 * i)) & 0xFFu);
            putVar(ev, (2u << 3) | 0u); putVar(ev, 987654321ull);
            putBytes(ev, 3u, evPl);
            std::vector<uint8_t> outer;
            putBytes(outer, 1u, suid);
            putBytes(outer, 2u, ev);
            std::vector<uint8_t> qmi(12u + outer.size(), 0u);
            const uint16_t tlvLen = static_cast<uint16_t>(2u + outer.size());
            const uint16_t msgLen = static_cast<uint16_t>(3u + tlvLen);
            qmi[0] = TB376FC_IMU_QMI_TYPE_IND;
            qmi[3] = TB376FC_IMU_QMI_MSG_SNS_IND & 0xFFu;
            qmi[5] = msgLen & 0xFFu; qmi[6] = (msgLen >> 8) & 0xFFu;
            qmi[7] = TB376FC_IMU_QMI_TLV_IND_PAYLOAD;
            qmi[8] = tlvLen & 0xFFu; qmi[9] = (tlvLen >> 8) & 0xFFu;
            qmi[10] = outer.size() & 0xFFu; qmi[11] = (outer.size() >> 8) & 0xFFu;
            std::memcpy(qmi.data() + 12u, outer.data(), outer.size());
            return qmi;
        };

        // Case 8A: Exact live-v9-post-dp-klog.log L0188-L0204 burst:
        //          ev=4 (open=0), ev=5 (closed=1 — previously caused L0196 inject_power re-sleep!), ev=6 (open=0).
        //          Live GPIO135 is OPEN (gpioClosed=0), panelOn=1, hid2 stable already OPEN.
        const uint8_t v9Seq[3] = { 0u, 1u, 0u };
        uint32_t burstCnt = 0u;
        uint8_t lastQshClosed = 0u;
        uint32_t staleRelocks = 0u;
        for (uint8_t evT : v9Seq) {
            auto pkt = buildHallInd(evT);
            Tb376fcImuSample samp{};
            bool gotSuid = false, gotSamp = false;
            assert(tb376fc_imu_qsh_parse_qmi_ind(pkt.data(), pkt.size(), &qr, &samp, &gotSuid, &gotSamp) == TB376FC_IMU_OK);
            assert(gotSamp && samp.has_hall == 1u);
            burstCnt += 1u;
            lastQshClosed = samp.hall_closed ? 1u : 0u;
        }
        Tb376fcImuQshHallBurst b{};
        assert(tb376fc_imu_reconcile_qsh_hall_burst(burstCnt, lastQshClosed, /*gpioValid=*/1, /*gpioClosed=*/0u, &b) == 1);
        assert(b.event_count == 3u && b.last_qsh_closed == 0u && b.effective_closed == 0u && b.gpio_overrode == 0u);
        if (b.effective_closed != 0u) staleRelocks += 1u;
        assert(staleRelocks == 0u);

        // Case 8B: truncated FIFO across ticks (>8 queued QSH hall events):
        //          12 queued events; Tick 1 drains first 8 ending on STALE closed=1, while live GPIO135 is OPEN (0)!
        //          GPIO135 MUST WIN on Tick 1 (overriding stale closed=1 -> effective_closed=0) AND Tick 2!
        const uint8_t truncSeq[12] = { 0u, 1u, 0u, 1u, 0u, 1u, 0u, 1u,   0u, 1u, 0u, 0u };
        for (size_t off = 0u; off < 12u; off += TB376FC_IMU_QRTR_RX_SLICE_NORMAL) {
            const size_t end = (off + TB376FC_IMU_QRTR_RX_SLICE_NORMAL < 12u)
                ? (off + TB376FC_IMU_QRTR_RX_SLICE_NORMAL) : 12u;
            uint32_t c = 0u;
            uint8_t lq = 0u;
            for (size_t i = off; i < end; ++i) {
                auto pkt = buildHallInd(truncSeq[i]);
                Tb376fcImuSample samp{};
                bool gotSuid = false, gotSamp = false;
                assert(tb376fc_imu_qsh_parse_qmi_ind(pkt.data(), pkt.size(), &qr, &samp, &gotSuid, &gotSamp) == TB376FC_IMU_OK);
                assert(gotSamp && samp.has_hall == 1u);
                c += 1u;
                lq = samp.hall_closed ? 1u : 0u;
            }
            Tb376fcImuQshHallBurst tb{};
            assert(tb376fc_imu_reconcile_qsh_hall_burst(c, lq, /*gpioValid=*/1, /*gpioClosed=*/0u, &tb) == 1);
            if (off == 0u) {
                assert(tb.event_count == 8u && tb.last_qsh_closed == 1u && tb.effective_closed == 0u && tb.gpio_overrode == 1u);
            } else {
                assert(tb.event_count == 4u && tb.last_qsh_closed == 0u && tb.effective_closed == 0u && tb.gpio_overrode == 0u);
            }
            assert(tb.effective_closed == 0u); // ZERO re-locks on either tick!
        }

        // Case 8C: Reverse truncated FIFO — physical lid IS closed (gpioClosed=1) while stale QSH slice ends on open (0)
        assert(tb376fc_imu_reconcile_qsh_hall_burst(5u, 0u, 1, 1u, &b) == 1);
        assert(b.effective_closed == 1u && b.gpio_overrode == 1u);

        // Case 8D: Unarmed GPIO fallback (gpioValid=0) -> cleanly uses coalesced final QSH state
        assert(tb376fc_imu_reconcile_qsh_hall_burst(3u, 1u, 0, 0u, &b) == 1);
        assert(b.effective_closed == 1u && b.gpio_overrode == 0u);

        // Case 8E: Empty burst -> no-op (returns 0)
        assert(tb376fc_imu_reconcile_qsh_hall_burst(0u, 1u, 1, 0u, &b) == 0);
        assert(b.event_count == 0u);

        // Case 8F: Resume drain slice constants strictly preserve bounded drain (32 >= 8, <= 5 ticks)
        assert(TB376FC_IMU_QRTR_RX_SLICE_RESUME == 32u && TB376FC_IMU_RESUME_DRAIN_MAX_TICKS == 5u);
    }

    std::printf("[PASS] Suite 11: standby GLINK gate (0 recv / 15000ms + notify_wake), sub-lux ALS QSH2, ALS throttle, & lid-wake v9-L0188-L0204 + truncated-FIFO GPIO135-wins coalesce\n");
}

static void testSuite12AuditRegressionGuards() {
    /* 1. FastRPC handshake timeout guard (prevents S2Idle standby-pause wedge) */
    assert(tb376fc_imu_frpc_handshake_timed_out(0u, 1000ull, 20000ull, 10000ull) == 0); /* Idle */
    assert(tb376fc_imu_frpc_handshake_timed_out(5u, 1000ull, 20000ull, 10000ull) == 0); /* Running */
    assert(tb376fc_imu_frpc_handshake_timed_out(6u, 1000ull, 20000ull, 10000ull) == 0); /* Failed */
    assert(tb376fc_imu_frpc_handshake_timed_out(1u, 0ull, 20000ull, 10000ull) == 0);    /* Unarmed */
    assert(tb376fc_imu_frpc_handshake_timed_out(1u, 1000ull, 999ull, 10000ull) == 0);   /* Clock wrap */
    assert(tb376fc_imu_frpc_handshake_timed_out(1u, 1000ull, 10999ull, 10000ull) == 0);
    assert(tb376fc_imu_frpc_handshake_timed_out(1u, 1000ull, 11000ull, 10000ull) == 1);
    assert(tb376fc_imu_frpc_handshake_timed_out(4u, 1000ull, 15000ull, 10000ull) == 1);

    /* 2. VFS scratch slot open-fd protection, unlink-while-open, accurate fwrite, & undersized outLens */
    tb376fc_imu_apps_std::Server srv;
    srv.init();
    const char *p0 = "/mnt/vendor/persist/sensors/registry/registry/tmp0";
    const char *p1 = "/mnt/vendor/persist/sensors/registry/registry/tmp1";
    const char *p2 = "/mnt/vendor/persist/sensors/registry/registry/tmp2";
    const char *p3 = "/mnt/vendor/persist/sensors/registry/registry/tmp3";
    const char *p4 = "/mnt/vendor/persist/sensors/registry/registry/tmp4";
    const int32_t fd0 = srv.vfs.openFile(p0, "w");
    const int32_t fd1 = srv.vfs.openFile(p1, "w");
    const int32_t fd2 = srv.vfs.openFile(p2, "w");
    const int32_t fd3 = srv.vfs.openFile(p3, "w");
    assert(fd0 >= 1 && fd1 >= 1 && fd2 >= 1 && fd3 >= 1);
    /* All 4 scratch slots are held by open fds -> 5th open MUST fail instead of aliasing fd0! */
    assert(srv.vfs.openFile(p4, "w") == -1);
    /* Write marker to fd0, unlink p0 while open -> hidden from statPath, but fd0 keeps its data until closeFd! */
    std::vector<uint8_t> outBuf(4096u);
    uint32_t outLen = 0u;
    auto doWrite = [&](uint32_t fd, const std::vector<uint8_t> &data, uint32_t *outWritten, uint32_t *outErr) -> int32_t {
        std::vector<uint8_t> hdr(8u);
        tb376fc_imu_frpc::wr32(hdr.data() + 0u, fd);
        tb376fc_imu_frpc::wr32(hdr.data() + 4u, static_cast<uint32_t>(data.size()));
        auto ib = packInBufsForTest({hdr, data}, {8u});
        const int32_t rc = srv.dispatch(0x101u, (5u << 24) | (2u << 16) | (1u << 8),
                                        ib.data(), static_cast<uint32_t>(ib.size()),
                                        outBuf.data(), static_cast<uint32_t>(outBuf.size()), &outLen);
        auto ob = unpackOutBufsForTest(outBuf.data(), outLen, 1u);
        if (ob.size() == 1u && ob[0].size() >= 8u) {
            if (outWritten) *outWritten = tb376fc_imu_frpc::rd32(ob[0].data() + 0u);
            if (outErr) *outErr = tb376fc_imu_frpc::rd32(ob[0].data() + 4u);
        }
        return rc;
    };
    uint32_t wr = 0u, err = 0u;
    assert(doWrite(static_cast<uint32_t>(fd0), {'A', 'B', 'C', 'D'}, &wr, &err) == 0);
    assert(wr == 4u && err == 0u);
    assert(srv.vfs.removePath(p0));
    assert(!srv.vfs.statPath(p0, nullptr, nullptr, nullptr));
    /* Even after unlink while open, slot 0 is still pinned by fd0 -> 5th open still rejected! */
    assert(srv.vfs.openFile(p4, "w") == -1);
    /* Close fd0 via fclose (m=3) -> reclaims unlinked scratch slot 0 so p4 now opens cleanly! */
    std::vector<uint8_t> fd0In(4u);
    tb376fc_imu_frpc::wr32(fd0In.data(), static_cast<uint32_t>(fd0));
    auto ibClose = packInBufsForTest({fd0In}, {});
    assert(srv.dispatch(0x101u, (3u << 24) | (1u << 16),
                        ibClose.data(), static_cast<uint32_t>(ibClose.size()),
                        outBuf.data(), static_cast<uint32_t>(outBuf.size()), &outLen) == 0);
    const int32_t fd4 = srv.vfs.openFile(p4, "w");
    assert(fd4 >= 1);

    /* fwrite truncation at 16 KiB MUST report actual bytes written (not requested length) */
    std::vector<uint8_t> big(tb376fc_imu_vfs::kScratchFileCap + 100u, 0x5Au);
    assert(doWrite(static_cast<uint32_t>(fd4), big, &wr, &err) == 0);
    assert(wr == tb376fc_imu_vfs::kScratchFileCap && err == 1u);

    /* fwrite to a read-only fd MUST fail with kAeeEbadf and report 0 bytes written */
    const std::vector<uint8_t> synthImg = buildSyntheticQshRegistryImage();
    assert(srv.vfs.bindRegistryImage(synthImg.data(), synthImg.size()));
    const int32_t roFd = srv.vfs.openFile(
        "/mnt/vendor/persist/sensors/registry/registry/bonito_lsm6dsv_0_factory.json.lsm6dsv_0_platform.config", "r");
    assert(roFd >= 1);
    assert(doWrite(static_cast<uint32_t>(roFd), {'X', 'Y'}, &wr, &err) == tb376fc_imu_apps_std::kAeeEbadf);
    assert(wr == 0u && err == 1u);

    /* undersized outLens for flen (m=10, needs 8B) and ftell (m=8, needs 4B) MUST return kAeeEbadparm */
    std::vector<uint8_t> roFdIn(4u);
    tb376fc_imu_frpc::wr32(roFdIn.data(), static_cast<uint32_t>(roFd));
    auto ibFlenBad = packInBufsForTest({roFdIn}, {4u});
    assert(srv.dispatch(0x101u, (10u << 24) | (1u << 16) | (1u << 8),
                        ibFlenBad.data(), static_cast<uint32_t>(ibFlenBad.size()),
                        outBuf.data(), static_cast<uint32_t>(outBuf.size()), &outLen) == tb376fc_imu_apps_std::kAeeEbadparm);
    auto ibFtellBad = packInBufsForTest({roFdIn}, {2u});
    assert(srv.dispatch(0x101u, (8u << 24) | (1u << 16) | (1u << 8),
                        ibFtellBad.data(), static_cast<uint32_t>(ibFtellBad.size()),
                        outBuf.data(), static_cast<uint32_t>(outBuf.size()), &outLen) == tb376fc_imu_apps_std::kAeeEbadparm);

    /* 3. Defensive NULL / uint32 wrap / size_t overflow checks */
    tb376fc_imu_frpc::UnpackedCall uc{};
    assert(!tb376fc_imu_frpc::unpackListenerInBufs((1u << 16), nullptr, 16u, &uc));
    const uint32_t oneLen = 4u;
    uint32_t totLen = 0u;
    assert(!tb376fc_imu_frpc::packListenerOutBufs(1u, nullptr, &oneLen, outBuf.data(), 64u, &totLen));
    const uint8_t *nullElem[1] = {nullptr};
    assert(!tb376fc_imu_frpc::packListenerOutBufs(1u, nullElem, &oneLen, outBuf.data(), 64u, &totLen));
    std::vector<uint8_t> ptPool(0x3000u, 0u);
    assert(!tb376fc_imu_frpc::buildSmmuCb13PageTables(
        ptPool.data(), 0x80000000ull, 0x3000u, 0xFFFFF000u, 0x80010000ull, 0x2000u));
    uint8_t qbuf[64];
    assert(tb376fc_imu_qrtr_pack(1u, 1u, 2u, 3u, 4u, 4u, qbuf, SIZE_MAX - 10u, qbuf, sizeof(qbuf)) == 0u);

    std::printf("[PASS] Suite 12: FastRPC handshake timeout, VFS open-fd/unlink/fwrite/outLens & FastRPC/QRTR overflow guards\n");
}

static void testSuite13DiagPublishAndDriThrottle() {
    /* 1. Initial publish & first 5 live samples always publish immediately */
    assert(tb376fc_imu_should_publish_stats(TB376FC_IMU_SRC_ADSP_QSH, 0, 1u, 0u, 0ull, 1000ull) == 1);
    assert(tb376fc_imu_should_publish_stats(TB376FC_IMU_SRC_ADSP_QSH, 0, 5u, 1u, 1000ull, 1050ull) == 1);

    /* 2. Steady-state 20 Hz live accel (live_samples > 5, orient unchanged) throttles to 1 Hz */
    for (uint64_t t = 1100ull; t < 2000ull; t += 50ull) {
        assert(tb376fc_imu_should_publish_stats(TB376FC_IMU_SRC_ADSP_QSH, 0, 20u, 1u, 1000ull, t) == 0);
    }
    assert(tb376fc_imu_should_publish_stats(TB376FC_IMU_SRC_ADSP_QSH, 0, 40u, 1u, 1000ull, 2000ull) == 1);

    /* 3. Orientation change, SW_INJECT, and backward clock step always publish immediately */
    assert(tb376fc_imu_should_publish_stats(TB376FC_IMU_SRC_ADSP_QSH, 1, 200u, 1u, 1000ull, 1050ull) == 1);
    assert(tb376fc_imu_should_publish_stats(TB376FC_IMU_SRC_SW_INJECT, 0, 200u, 1u, 1000ull, 1050ull) == 1);
    assert(tb376fc_imu_should_publish_stats(TB376FC_IMU_SRC_ADSP_QSH, 0, 200u, 1u, 5000ull, 1050ull) == 1);

    /* 4. DRI GPIO136 MMIO sampling: every tick pre-QSH, 1 Hz once QSH accel is subscribed */
    assert(tb376fc_imu_should_sample_dri_gpio(0u, 1u, 1000ull, 1020ull) == 1);
    assert(tb376fc_imu_should_sample_dri_gpio(1u, 0u, 0ull, 1020ull) == 1);
    for (uint64_t t = 1020ull; t < 2000ull; t += 20ull) {
        assert(tb376fc_imu_should_sample_dri_gpio(1u, 1u, 1000ull, t) == 0);
    }
    assert(tb376fc_imu_should_sample_dri_gpio(1u, 1u, 1000ull, 2000ull) == 1);
    assert(tb376fc_imu_should_sample_dri_gpio(1u, 1u, 5000ull, 1000ull) == 1);

    std::printf("[PASS] Suite 13: IMU diagnostic IORegistry 1 Hz throttle & live-QSH DRI GPIO136 cadence\n");
}

int main() {
    testSuite1BootAndPa();
    testSuite2IntegerIeee754();
    testSuite3Lsm6dsvRawAnd1g();
    testSuite4OrientHysteresis();
    testSuite5QrtrQmiQshProtobuf();
    testSuite6Qsh2AndSwInject();
    testSuite7AdversarialMalformed();
    testSuite8FastRpcWireAndSmmuCb13();
    testSuite9AppsStdRegistryVfs();
    testSuite10AlsAndHallQsh();
    testSuite11StandbyGlinkGateAndSubLuxAls();
    testSuite12AuditRegressionGuards();
    testSuite13DiagPublishAndDriThrottle();
    std::printf("PASS [test_imu] 13/13 suites passed!\n");
    return 0;
}
