// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan Unit Test Suite for Smart Battery (RO USB-PD/45W Charging &
// IOPMPowerSource + Structural GLINK Firewall) & 24 KiB BSS PWR1 Ring.

#include "Tb376fcSmartBattery.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t gChecksPassed = 0U;

#define CHECK(cond, msg)                                                           \
    do {                                                                           \
        if (!(cond)) {                                                             \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));      \
            return 1;                                                              \
        }                                                                          \
        gChecksPassed++;                                                           \
    } while (0)

namespace {

// Compile-time structural firewall checks (must all hold at compile time)
static_assert(TB376FC_PWR_IS_HARD_FORBIDDEN_TX(TB376FC_PWR_OP_BC_SHIP_MODE, 0U),
              "0x0036 SHIP_MODE must be compile-time hard-forbidden");
static_assert(TB376FC_PWR_IS_HARD_FORBIDDEN_TX(TB376FC_PWR_OP_USB_SET_ICL, 0U),
              "0x004a USB_SET_ICL must be compile-time hard-forbidden");
static_assert(TB376FC_PWR_IS_HARD_FORBIDDEN_TX(TB376FC_PWR_OP_BC_USB_STATUS_SET, 0U),
              "0x0033 USB_SET must be compile-time hard-forbidden");
static_assert(TB376FC_PWR_IS_HARD_FORBIDDEN_TX(TB376FC_PWR_OP_BC_WLS_STATUS_SET, 0U),
              "0x0035 WLS_SET must be compile-time hard-forbidden");
static_assert(TB376FC_PWR_IS_HARD_FORBIDDEN_TX(TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_SHIPMODE),
              "0x0061 prop 41 TN_SHIPMODE must be compile-time hard-forbidden");
static_assert(TB376FC_PWR_IS_HARD_FORBIDDEN_TX(TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_INPUT_SUSPEND),
              "0x0061 prop 12 INPUT_SUSPEND must be compile-time hard-forbidden");
static_assert(TB376FC_PWR_IS_HARD_FORBIDDEN_TX(TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_BYPASS_SETTING),
              "0x0061 prop 14 BYPASS_SETTING must be compile-time hard-forbidden");
static_assert(TB376FC_PWR_IS_HARD_FORBIDDEN_TX(TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_DEBUG_SOC),
              "0x0061 prop 26 DEBUG_SOC must be compile-time hard-forbidden");
static_assert(TB376FC_PWR_IS_HARD_FORBIDDEN_TX(TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_DEBUG_TEMP),
              "0x0061 prop 27 DEBUG_TEMP must be compile-time hard-forbidden");
static_assert(TB376FC_PWR_IS_HARD_FORBIDDEN_TX(TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_DEBUG_VOLT),
              "0x0061 prop 28 DEBUG_VOLT must be compile-time hard-forbidden");
static_assert(TB376FC_PWR_IS_HARD_FORBIDDEN_TX(TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_DEBUG_CYCLE),
              "0x0061 prop 29 DEBUG_CYCLE must be compile-time hard-forbidden");
static_assert(TB376FC_PWR_IS_RO_GET_OP(TB376FC_PWR_OP_BC_BATT_STATUS_GET), "0x0030 GET allowed");
static_assert(TB376FC_PWR_IS_RO_GET_OP(TB376FC_PWR_OP_BC_USB_STATUS_GET), "0x0032 GET allowed");
static_assert(TB376FC_PWR_IS_RO_GET_OP(TB376FC_PWR_OP_TN_OEM_STATUS_GET), "0x0060 GET allowed");

void writeLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xffU);
    p[2] = static_cast<uint8_t>((v >> 16U) & 0xffU);
    p[3] = static_cast<uint8_t>((v >> 24U) & 0xffU);
}

int feedBcResp(Tb376fcPwrBattmgrState *bm, uint32_t opcode, uint32_t propId, uint32_t val) {
    uint8_t pkt[24] = {};
    writeLe32(pkt + 0U, TB376FC_PWR_GLINK_OWNER_BATTMGR);
    writeLe32(pkt + 4U, TB376FC_PWR_GLINK_TYPE_REQ_RESP);
    writeLe32(pkt + 8U, opcode);
    writeLe32(pkt + 12U, propId);
    writeLe32(pkt + 16U, val);
    writeLe32(pkt + 20U, 0U);
    return tb376fc_pwr_battmgr_decode_packet(bm, pkt, sizeof(pkt));
}

int feedNotifyInd(Tb376fcPwrBattmgrState *bm, uint32_t notifyCode) {
    uint8_t pkt[16] = {};
    writeLe32(pkt + 0U, TB376FC_PWR_GLINK_OWNER_BATTMGR);
    writeLe32(pkt + 4U, TB376FC_PWR_GLINK_TYPE_NOTIFY);
    writeLe32(pkt + 8U, TB376FC_PWR_OP_BC_NOTIFY_IND);
    writeLe32(pkt + 12U, notifyCode);
    return tb376fc_pwr_battmgr_decode_packet(bm, pkt, sizeof(pkt));
}

struct FakeSpmiBus {
    uint32_t hwVersion;
    uint16_t apidPpid[32];
    uint8_t regs[32][256];
    uint8_t pendingByte;
    uint32_t cmdWrites;
    uint32_t nonReadCmdAttempts;
};

int fakeCoreRead32(void *raw, uint32_t off, uint32_t *outVal) {
    const FakeSpmiBus *b = static_cast<const FakeSpmiBus *>(raw);
    if (off == TB376FC_PWR_PMIC_ARB_VER_OFF) {
        *outVal = b->hwVersion;
        return 0;
    }
    if (off >= TB376FC_PWR_PMIC_ARB_V7_APID_MAP) {
        const uint32_t apid = (off - TB376FC_PWR_PMIC_ARB_V7_APID_MAP) / 4U;
        *outVal = (apid < 32U && b->apidPpid[apid] != 0U)
                      ? (static_cast<uint32_t>(b->apidPpid[apid]) << 8U)
                      : 0U;
        return 0;
    }
    *outVal = 0U;
    return 0;
}

int fakeObsWriteCmd32(void *raw, uint32_t off, uint32_t cmdVal) {
    FakeSpmiBus *b = static_cast<FakeSpmiBus *>(raw);
    if ((off & 0x1fU) != TB376FC_PWR_PMIC_ARB_CMD_OFF ||
        tb376fc_pwr_spmi_validate_observer_cmd(cmdVal) != TB376FC_PWR_OK) {
        b->nonReadCmdAttempts++;
        return -1;
    }
    const uint32_t apid = off / TB376FC_PWR_PMIC_ARB_V7_OBS_STRIDE;
    const uint8_t regOff = static_cast<uint8_t>((cmdVal >> 4U) & 0xffU);
    if (apid >= 32U) return -1;
    b->pendingByte = b->regs[apid][regOff];
    b->cmdWrites++;
    return 0;
}

int fakeObsRead32(void *raw, uint32_t off, uint32_t *outVal) {
    const FakeSpmiBus *b = static_cast<const FakeSpmiBus *>(raw);
    const uint32_t reg = off & 0x1fU;
    if (reg == TB376FC_PWR_PMIC_ARB_STATUS_OFF) {
        *outVal = TB376FC_PWR_PMIC_ARB_STATUS_DONE;
        return 0;
    }
    if (reg == TB376FC_PWR_PMIC_ARB_RDATA0_OFF) {
        *outVal = b->pendingByte;
        return 0;
    }
    return -1;
}

struct FakeTsensHw {
    bool enabled[TB376FC_PWR_TSENS_COUNT];
    uint32_t snStatus[TB376FC_PWR_TSENS_COUNT][TB376FC_PWR_TSENS_MAX_SENSORS_PER_CTRL];
};

int fakeTsensSrotRead32(void *raw, uint32_t c, uint32_t off, uint32_t *outVal) {
    const FakeTsensHw *hw = static_cast<const FakeTsensHw *>(raw);
    if (c >= TB376FC_PWR_TSENS_COUNT) return -1;
    if (off == TB376FC_PWR_TSENS_SROT_HW_VER_OFF) {
        *outVal = 0x30040000U;
        return 0;
    }
    if (off == TB376FC_PWR_TSENS_SROT_CTRL_OFF) {
        *outVal = hw->enabled[c] ? TB376FC_PWR_TSENS_SROT_EN_BIT : 0U;
        return 0;
    }
    *outVal = 0U;
    return 0;
}

int fakeTsensTmRead32(void *raw, uint32_t c, uint32_t off, uint32_t *outVal) {
    const FakeTsensHw *hw = static_cast<const FakeTsensHw *>(raw);
    if (c >= TB376FC_PWR_TSENS_COUNT) return -1;
    if (off == TB376FC_PWR_TSENS_TM_TRDY_OFF) {
        *outVal = 1U;
        return 0;
    }
    if (off >= TB376FC_PWR_TSENS_TM_SN_STATUS_OFF) {
        const uint32_t s = (off - TB376FC_PWR_TSENS_TM_SN_STATUS_OFF) / 4U;
        if (s < TB376FC_PWR_TSENS_MAX_SENSORS_PER_CTRL) {
            *outVal = hw->snStatus[c][s];
            return 0;
        }
    }
    return -1;
}

int testSuite1PositiveAllowlistPhysAndSpmiRo() {
    // Hard architectural exclusions
    CHECK(tb376fc_pwr_is_forbidden_phys_range(0x0f000000ULL, 0x1000ULL), "TLMM gap forbidden");
    CHECK(tb376fc_pwr_is_forbidden_phys_range(0x0f000000ULL, 0ULL), "TLMM gap point probe forbidden");
    CHECK(tb376fc_pwr_is_forbidden_phys_range(0xfc800000ULL, 0x1000ULL), "disp_rdump forbidden");
    CHECK(tb376fc_pwr_is_forbidden_phys_range(0x9f4110000ULL, 0x1000ULL), "high DRAM forbidden");
    CHECK(tb376fc_pwr_is_forbidden_phys_range(UINT64_MAX, 0ULL), "UINT64_MAX overflow forbidden");

    // SPMI positive allowlist inside [0x0c400000, 0x0c900000): ONLY Core & Observer permitted!
    const uint64_t spmiCnfg = TB376FC_PWR_SPMI_CORE_PHYS + 0x2d000ULL;
    const uint64_t spmiIntr = TB376FC_PWR_SPMI_CORE_PHYS + 0xc0000ULL;
    const uint64_t spmiWriteChnls = TB376FC_PWR_SPMI_CORE_PHYS + 0x100000ULL; // Write channels base
    CHECK(tb376fc_pwr_is_forbidden_phys_range(spmiCnfg, 0x1000ULL), "SPMI CNFG forbidden");
    CHECK(tb376fc_pwr_is_forbidden_phys_range(spmiIntr, 0x1000ULL), "SPMI INTR forbidden");
    CHECK(tb376fc_pwr_is_forbidden_phys_range(spmiWriteChnls, 0x1000ULL), "SPMI write CHNLS forbidden");
    CHECK(tb376fc_pwr_is_forbidden_phys_range(spmiWriteChnls, 0ULL), "SPMI write CHNLS point-probe forbidden");
    CHECK(tb376fc_pwr_is_forbidden_phys_range(TB376FC_PWR_SPMI_CORE_PHYS + 0x2000ULL, 0x2000ULL),
          "Partial overlap past SPMI Core end forbidden");
    CHECK(tb376fc_pwr_is_forbidden_phys_range(TB376FC_PWR_SPMI_OBSRVR_PHYS + 0x7f000ULL, 0x2000ULL),
          "Partial overlap past SPMI Observer end forbidden");

    // Allowed RO windows
    CHECK(!tb376fc_pwr_is_forbidden_phys_range(TB376FC_PWR_SPMI_CORE_PHYS, TB376FC_PWR_SPMI_CORE_SIZE),
          "SPMI Core RO allowed");
    CHECK(!tb376fc_pwr_is_forbidden_phys_range(TB376FC_PWR_SPMI_OBSRVR_PHYS, TB376FC_PWR_SPMI_OBSRVR_SIZE),
          "SPMI Observer RO allowed");
    CHECK(!tb376fc_pwr_is_forbidden_phys_range(TB376FC_PWR_TSENS0_TM_PHYS, TB376FC_PWR_TSENS_MAP_BYTES),
          "TSENS0 TM RO allowed");

    // Observer command RO validation
    const uint32_t validCmd = tb376fc_pwr_spmi_build_observer_cmd(0x76U);
    CHECK(tb376fc_pwr_spmi_validate_observer_cmd(validCmd) == TB376FC_PWR_OK, "OP_EXT_READL 1B allowed");
    CHECK(tb376fc_pwr_spmi_validate_observer_cmd(0x00000760U) == TB376FC_PWR_ERR_READONLY_VIOLATION,
          "OP_EXT_WRITEL blocked");
    CHECK(tb376fc_pwr_spmi_validate_observer_cmd(validCmd | 1U) == TB376FC_PWR_ERR_READONLY_VIOLATION,
          "Multi-byte read blocked");
    return 0;
}

int testSuite2SpmiTsensSagSentinel() {
    FakeSpmiBus bus{};
    bus.hwVersion = 0x70020000U;
    bus.apidPpid[3] = TB376FC_PWR_PPID_PMK8550_PON;
    bus.apidPpid[4] = TB376FC_PWR_PPID_PM7550BA_QBG_MAIN;
    bus.apidPpid[5] = TB376FC_PWR_PPID_PM7550BA_BCL;
    bus.apidPpid[7] = TB376FC_PWR_PPID_PMK8550_SDAM71;

    bus.regs[4][TB376FC_PWR_REG_PERPH_TYPE] = TB376FC_PWR_QBG_PERPH_TYPE;
    bus.regs[4][TB376FC_PWR_QBG_REG_VBAT_AVG_LO] = 0xffU;
    bus.regs[4][TB376FC_PWR_QBG_REG_VBAT_AVG_LO + 1U] = 0x4fU; // 3985.97 mV
    bus.regs[4][TB376FC_PWR_QBG_REG_IBAT1_LO] = 0xd1U;
    bus.regs[4][TB376FC_PWR_QBG_REG_IBAT1_LO + 1U] = 0xffU; // raw -47 -> +47 mA
    bus.regs[5][TB376FC_PWR_REG_EN_CTL1] = 0x80U;
    bus.regs[5][TB376FC_PWR_REG_DIG_MAJOR] = 0x04U;
    bus.regs[5][TB376FC_PWR_BCL_REG_VBAT_ADC_LO] = 0x50U;
    bus.regs[7][TB376FC_PWR_SDAM71_REG_USB_MODE] = 0x01U;

    FakeTsensHw tsens{};
    const uint32_t counts[4] = {8U, 11U, 15U, 5U};
    for (uint32_t c = 0U; c < 4U; ++c) {
        tsens.enabled[c] = true;
        for (uint32_t s = 0U; s < counts[c]; ++s) {
            tsens.snStatus[c][s] = TB376FC_PWR_TSENS_SN_VALID_MASK | ((300U + c * 5U) & 0xfffU);
        }
    }

    Tb376fcPwrSpmiOps spmiOps{&bus, fakeCoreRead32, fakeObsRead32, fakeObsWriteCmd32, nullptr};
    Tb376fcPwrTsensOps tsensOps{&tsens, fakeTsensSrotRead32, fakeTsensTmRead32};
    Tb376fcPwrProbeReport rep{};
    CHECK(tb376fc_pwr_run_probe_ro(&spmiOps, &tsensOps, &rep) == TB376FC_PWR_OK, "RO probe pass");
    CHECK(bus.nonReadCmdAttempts == 0U && rep.readonlyViolationCount == 0U, "0 SPMI write violations");
    CHECK(rep.spmi.vbatSourcePpid == TB376FC_PWR_PPID_PM7550BA_QBG_MAIN, "QBG_MAIN priority 0");
    // VBAT_AVG=3985.97 mV, IBAT=+47 mA charging -> IR-comp OCV=3984.33 mV -> 58.35% -> 58% on 4.50V HV curve
    CHECK(rep.resolved.voltageMv == 3986U && rep.resolved.amperageMa == 47 && rep.resolved.currentCapacityPct == 58U,
          "QBG_MAIN V/I/SoC exact");
    CHECK(rep.tsens.valid && rep.tsens.sensorsValid == 39U, "39 TSENS sensors valid");

    // Voltage-sag slew-clamp + boot-sentinel filter + glitch-free fallback
    Tb376fcPwrSocFilter flt{};
    tb376fc_pwr_soc_filter_init(&flt, TB376FC_PWR_DEFAULT_RINT_MOHM);
    Tb376fcPwrSpmiSample spmi{};
    spmi.arbiterValid = true;
    spmi.vbatValid = true;
    spmi.vbatUv = 3986000U;
    spmi.usbOnlineValid = true;
    spmi.usbOnline = false;
    Tb376fcPwrResolvedStatus st{};
    CHECK(tb376fc_pwr_resolve_snapshot_filtered(&spmi, nullptr, nullptr, 0U, 0U, &flt, &st) == TB376FC_PWR_OK,
          "Initial boot SPMI");
    CHECK(st.currentCapacityPct == 59U, "Boot soc0=59%");
    spmi.vbatUv = 3836000U; // Heavy GPU sag (41% raw)
    for (uint32_t i = 0U; i < 29U; ++i) {
        CHECK(tb376fc_pwr_resolve_snapshot_filtered(&spmi, nullptr, nullptr, 3986U, 2000U, &flt, &st) == TB376FC_PWR_OK,
              "Sagged poll");
        CHECK(st.currentCapacityPct == 59U, "Zero instant sag drop over 58s");
    }
    CHECK(tb376fc_pwr_resolve_snapshot_filtered(&spmi, nullptr, nullptr, 3986U, 2000U, &flt, &st) == TB376FC_PWR_OK,
          "t=60s poll");
    CHECK(st.currentCapacityPct == 58U, "Max -1%/60s drop");

    // Sentinel rejection (50%, 3200mV, +3000mA)
    Tb376fcPwrBattmgrState bm{};
    tb376fc_pwr_battmgr_init(&bm);
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CAPACITY, 5000U) == TB376FC_PWR_OK, "s");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_VOLT_NOW, 3200000U) == TB376FC_PWR_OK, "s");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CURR_NOW, 3000000U) == TB376FC_PWR_OK, "s");
    CHECK(tb376fc_pwr_battmgr_is_boot_sentinel(&bm, &spmi), "boot sentinel flagged");
    CHECK(tb376fc_pwr_resolve_snapshot_filtered(&spmi, nullptr, &bm, 3986U, 2000U, &flt, &st) == TB376FC_PWR_OK,
          "Sentinel fallback");
    CHECK(st.source == TB376FC_PWR_SRC_SPMI_RO && st.currentCapacityPct == 58U, "Sentinel blocked, no 50% dip");

    // 4.50 V HV cell OCV upper-5-row calibration vs live ADSP QBG buckets (<= +/-1% across 58..100%)
    CHECK(tb376fc_pwr_ocv_uv_to_soc_pct(3100000U) == 0U, "OCV floor 3.10V -> 0%");
    CHECK(tb376fc_pwr_ocv_uv_to_soc_pct(3981000U) == 58U, "OCV 3.981V anchor -> 58%");
    CHECK(tb376fc_pwr_ocv_uv_to_soc_pct(4010000U) == 61U, "OCV 4.010V HV row -> 61%");
    CHECK(tb376fc_pwr_ocv_uv_to_soc_pct(4122000U) == 72U, "OCV 4.122V HV row -> 72%");
    CHECK(tb376fc_pwr_ocv_uv_to_soc_pct(4206000U) == 79U, "OCV 4.206V HV row -> 79%");
    CHECK(tb376fc_pwr_ocv_uv_to_soc_pct(4340000U) == 90U, "OCV 4.340V HV row -> 90%");
    CHECK(tb376fc_pwr_ocv_uv_to_soc_pct(4475000U) == 100U, "OCV 4.475V HV ceiling -> 100%");
    CHECK(tb376fc_pwr_ocv_uv_to_soc_pct(4500000U) == 100U, "OCV 4.500V clamp -> 100%");
    // Live ADSP QBG calibration spot checks: 4.10V->70% (was 77%), 4.21V->79% (was 87%), 4.22V->80% (was 88%)
    CHECK(tb376fc_pwr_ocv_uv_to_soc_pct(4100000U) == 70U, "OCV 4.100V matches live ADSP 70%");
    CHECK(tb376fc_pwr_ocv_uv_to_soc_pct(4210000U) == 79U, "OCV 4.210V matches live ADSP 79%");
    CHECK(tb376fc_pwr_ocv_uv_to_soc_pct(4220000U) == 80U, "OCV 4.220V matches live ADSP 80%");
    // Monotonicity across full 3.10V..4.50V sweep in 10 mV steps
    uint32_t prevSoc = 0U;
    for (uint32_t mv = 3100U; mv <= 4500U; mv += 10U) {
        const uint32_t curSoc = tb376fc_pwr_ocv_uv_to_soc_pct(mv * 1000U);
        CHECK(curSoc >= prevSoc && curSoc <= 100U, "OCV table must be monotonically non-decreasing 0..100%");
        prevSoc = curSoc;
    }
    return 0;
}

int testSuite3FirewallStrictRejectionAndBounds() {
    Tb376fcPwrFirewallPolicy roPol{};
    tb376fc_pwr_firewall_policy_init_ro(&roPol);
    CHECK(!roPol.chgCtrlEnabled, "Default policy must be 100% RO (chgCtrlEnabled=false)");

    uint8_t buf[32] = {};
    uint32_t outLen = 0U;

    // RO GET queries allowed
    CHECK(tb376fc_pwr_firewall_validate_tx(&roPol, TB376FC_PWR_OP_BC_BATT_STATUS_GET, 0U, 0U) == TB376FC_PWR_OK,
          "0x0030 GET allowed in RO");
    CHECK(tb376fc_pwr_firewall_validate_tx(&roPol, TB376FC_PWR_OP_BC_USB_STATUS_GET,
                                           TB376FC_PWR_BC_USB_REAL_TYPE, 0U) == TB376FC_PWR_OK,
          "0x0032 USB_REAL_TYPE (prop 11) GET allowed in RO");
    CHECK(tb376fc_pwr_firewall_validate_tx(&roPol, TB376FC_PWR_OP_TN_OEM_STATUS_GET, 3U, 0U) == TB376FC_PWR_OK,
          "0x0060 GET allowed in RO");
    CHECK(tb376fc_pwr_battmgr_build_query(TB376FC_PWR_OP_TN_OEM_STATUS_GET, 0U, TB376FC_PWR_TN_OEM_CP_EXIST,
                                          buf, sizeof(buf), &outLen) == TB376FC_PWR_OK && outLen == 24U,
          "0x0060 OEM query builds 24B");
    CHECK(tb376fc_pwr_firewall_validate_packet(&roPol, buf, outLen) == TB376FC_PWR_OK,
          "0x0060 OEM packet passes RO packet firewall");

    // In RO mode (tb376fc-chg-ctrl=0), EVERY SET opcode is rejected with ERR_FORBIDDEN_WRITE & 0 TX!
    CHECK(tb376fc_pwr_firewall_validate_tx(&roPol, TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_CHG_CTRL_LIM,
                                           3000000U) == TB376FC_PWR_ERR_FORBIDDEN_WRITE,
          "0x0031 blocked in RO default");
    CHECK(tb376fc_pwr_firewall_validate_tx(&roPol, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 80U, 5U) ==
              TB376FC_PWR_ERR_FORBIDDEN_WRITE,
          "0x0048 BC_SET_CHARGE_CTRL_LIMIT blocked in RO default");
    CHECK(tb376fc_pwr_firewall_validate_tx(&roPol, TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_MONITOR_CMD,
                                           1U) == TB376FC_PWR_ERR_FORBIDDEN_WRITE,
          "0x0061 MONITOR_CMD blocked in RO default");
    CHECK(tb376fc_pwr_battmgr_build_set_guarded(&roPol, TB376FC_PWR_OP_BC_BATT_STATUS_SET, 0U,
                                                TB376FC_PWR_BC_BATT_CHG_CTRL_EN, 1U, buf, sizeof(buf), &outLen) ==
              TB376FC_PWR_ERR_FORBIDDEN_WRITE && outLen == 0U,
          "build_set_guarded refuses all writes in RO default");
    CHECK(tb376fc_pwr_battmgr_build_query(TB376FC_PWR_OP_BC_SHIP_MODE, 0U, 0U, buf, sizeof(buf), &outLen) ==
              TB376FC_PWR_ERR_READONLY_VIOLATION && outLen == 0U,
          "build_query rejects 0x0036 SHIP_MODE");
    CHECK(tb376fc_pwr_battmgr_build_query(TB376FC_PWR_OP_USB_SET_ICL, 0U, 0U, buf, sizeof(buf), &outLen) ==
              TB376FC_PWR_ERR_READONLY_VIOLATION && outLen == 0U,
          "build_query rejects 0x004a USB_SET_ICL");
    CHECK(tb376fc_pwr_battmgr_build_query(TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 0U, 80U, buf, sizeof(buf), &outLen) ==
              TB376FC_PWR_ERR_READONLY_VIOLATION && outLen == 0U,
          "build_query rejects 0x0048 BC_SET_CHARGE_CTRL_LIMIT");

    // Enable opt-in policy (tb376fc-chg-ctrl=1) and verify ALL hard-forbidden opcodes/props STILL fail 100%!
    Tb376fcPwrFirewallPolicy ctrlPol{};
    tb376fc_pwr_firewall_policy_init_ro(&ctrlPol);
    ctrlPol.chgCtrlEnabled = true;
    ctrlPol.adspLimMaxUa = 5000000U;
    ctrlPol.currentStartThr = 75U;
    ctrlPol.currentEndThr = 80U;

    const struct {
        uint32_t op;
        uint32_t prop;
        uint32_t val;
        const char *name;
    } kHardBlocked[] = {
        {TB376FC_PWR_OP_BC_SHIP_MODE, 0U, 0U, "0x0036 SHIP_MODE"},
        {TB376FC_PWR_OP_USB_SET_ICL, 0U, 1000000U, "0x004a USB_SET_ICL"},
        {TB376FC_PWR_OP_BC_USB_STATUS_SET, TB376FC_PWR_BC_USB_INPUT_CURR_LIMIT, 1000000U, "0x0033 USB_SET"},
        {TB376FC_PWR_OP_BC_WLS_STATUS_SET, 0U, 1U, "0x0035 WLS_SET"},
        {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_SHIPMODE, 1U, "0x0061 prop 41 TN_SHIPMODE"},
        {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_INPUT_SUSPEND, 1U, "0x0061 prop 12 INPUT_SUSPEND"},
        {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_BYPASS_SETTING, 1U, "0x0061 prop 14 BYPASS_SETTING"},
        {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_DEBUG_SOC, 99U, "0x0061 prop 26 DEBUG_SOC"},
        {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_DEBUG_TEMP, 250U, "0x0061 prop 27 DEBUG_TEMP"},
        {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_DEBUG_VOLT, 4200U, "0x0061 prop 28 DEBUG_VOLT"},
        {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_DEBUG_CYCLE, 0U, "0x0061 prop 29 DEBUG_CYCLE"},
        {TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_VOLT_MAX, 4600000U, "0x0031 unauthorized VOLT_MAX"},
        {TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_CHG_CTRL_START_THR, 75U, "0x0031 prop 25 forbidden (use 0x0048)"},
        {TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_CHG_CTRL_END_THR, 80U, "0x0031 prop 26 forbidden (use 0x0048)"},
        {0x0099U, 0U, 0U, "Unknown opcode 0x0099"},
    };
    for (size_t i = 0U; i < sizeof(kHardBlocked) / sizeof(kHardBlocked[0]); ++i) {
        CHECK(tb376fc_pwr_firewall_validate_tx(&ctrlPol, kHardBlocked[i].op, kHardBlocked[i].prop,
                                               kHardBlocked[i].val) == TB376FC_PWR_ERR_FORBIDDEN_WRITE,
              kHardBlocked[i].name);
        CHECK(tb376fc_pwr_battmgr_build_set_guarded(&ctrlPol, kHardBlocked[i].op, 0U, kHardBlocked[i].prop,
                                                    kHardBlocked[i].val, buf, sizeof(buf), &outLen) ==
                  TB376FC_PWR_ERR_FORBIDDEN_WRITE && outLen == 0U,
              "build_set_guarded rejects hard-forbidden write");
        // Also test raw hand-crafted packet interception!
        uint8_t rawPkt[24] = {};
        writeLe32(rawPkt + 0U, TB376FC_PWR_GLINK_OWNER_BATTMGR);
        writeLe32(rawPkt + 4U, TB376FC_PWR_GLINK_TYPE_REQ_RESP);
        writeLe32(rawPkt + 8U, kHardBlocked[i].op);
        writeLe32(rawPkt + 12U, 0U);
        writeLe32(rawPkt + 16U, kHardBlocked[i].prop);
        writeLe32(rawPkt + 20U, kHardBlocked[i].val);
        const size_t pktLen = (kHardBlocked[i].op == TB376FC_PWR_OP_BC_SHIP_MODE) ? 16U : 24U;
        CHECK(tb376fc_pwr_firewall_validate_packet(&ctrlPol, rawPkt, pktLen) == TB376FC_PWR_ERR_FORBIDDEN_WRITE,
              "validate_packet rejects forged forbidden packet");
    }

    // Bounded opt-in parameter bounds checks (0x0031 LIM/EN + 0x0048 end/delta + 0x0061 MONITOR_CMD)
    CHECK(tb376fc_pwr_firewall_validate_tx(&ctrlPol, TB376FC_PWR_OP_BC_BATT_STATUS_SET,
                                           TB376FC_PWR_BC_BATT_CHG_CTRL_LIM, 500000U) ==
              TB376FC_PWR_ERR_FORBIDDEN_WRITE,
          "Thermal FCC < 1A rejected");
    CHECK(tb376fc_pwr_firewall_validate_tx(&ctrlPol, TB376FC_PWR_OP_BC_BATT_STATUS_SET,
                                           TB376FC_PWR_BC_BATT_CHG_CTRL_LIM, 5500000U) ==
              TB376FC_PWR_ERR_FORBIDDEN_WRITE,
          "Thermal FCC > adspLimMaxUa (5A) rejected");
    CHECK(tb376fc_pwr_firewall_validate_tx(&ctrlPol, TB376FC_PWR_OP_BC_BATT_STATUS_SET,
                                           TB376FC_PWR_BC_BATT_CHG_CTRL_LIM, 2250000U) ==
              TB376FC_PWR_ERR_FORBIDDEN_WRITE,
          "Thermal FCC non-500mA step rejected");
    CHECK(tb376fc_pwr_firewall_validate_tx(&ctrlPol, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 54U, 5U) ==
              TB376FC_PWR_ERR_FORBIDDEN_WRITE,
          "0x0048 end_thr < 55 rejected");
    CHECK(tb376fc_pwr_firewall_validate_tx(&ctrlPol, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 101U, 5U) ==
              TB376FC_PWR_ERR_FORBIDDEN_WRITE,
          "0x0048 end_thr > 100 rejected");
    CHECK(tb376fc_pwr_firewall_validate_tx(&ctrlPol, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 80U, 4U) ==
              TB376FC_PWR_ERR_FORBIDDEN_WRITE,
          "0x0048 delta_soc < 5 rejected");
    CHECK(tb376fc_pwr_firewall_validate_tx(&ctrlPol, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 80U, 51U) ==
              TB376FC_PWR_ERR_FORBIDDEN_WRITE,
          "0x0048 delta_soc > 50 rejected");
    CHECK(tb376fc_pwr_firewall_validate_tx(&ctrlPol, TB376FC_PWR_OP_BC_BATT_STATUS_SET,
                                           TB376FC_PWR_BC_BATT_CHG_CTRL_EN, 2U) ==
              TB376FC_PWR_ERR_FORBIDDEN_WRITE,
          "chg_ctrl_en > 1 rejected");
    CHECK(tb376fc_pwr_firewall_validate_tx(&ctrlPol, TB376FC_PWR_OP_TN_OEM_STATUS_SET,
                                           TB376FC_PWR_TN_OEM_MONITOR_CMD, 2U) ==
              TB376FC_PWR_ERR_FORBIDDEN_WRITE,
          "MONITOR_CMD > 1 rejected");

    // Valid bounded writes pass when opt-in enabled
    CHECK(tb376fc_pwr_battmgr_build_set_guarded(&ctrlPol, TB376FC_PWR_OP_BC_BATT_STATUS_SET, 0U,
                                                TB376FC_PWR_BC_BATT_CHG_CTRL_LIM, 3000000U,
                                                buf, sizeof(buf), &outLen) == TB376FC_PWR_OK && outLen == 24U,
          "Valid 3A thermal FCC builds cleanly");
    CHECK(tb376fc_pwr_battmgr_build_set_guarded(&ctrlPol, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 0U,
                                                80U, 5U, buf, sizeof(buf), &outLen) == TB376FC_PWR_OK && outLen == 24U,
          "Valid 0x0048 (end=80, delta=5) builds 24B cleanly");
    CHECK(tb376fc_pwr_battmgr_build_set_guarded(&ctrlPol, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 0U,
                                                55U, 50U, buf, sizeof(buf), &outLen) == TB376FC_PWR_OK && outLen == 24U,
          "Valid 0x0048 boundary (end=55, delta=50) builds 24B cleanly");
    CHECK(tb376fc_pwr_battmgr_build_set_guarded(&ctrlPol, TB376FC_PWR_OP_TN_OEM_STATUS_SET, 0U,
                                                TB376FC_PWR_TN_OEM_MONITOR_CMD, 0U,
                                                buf, sizeof(buf), &outLen) == TB376FC_PWR_OK && outLen == 24U,
          "Valid MONITOR_CMD=0 builds cleanly");

    // Monotonic thermal mitigation curve
    CHECK(tb376fc_pwr_thermal_limit_ua_for_temp(350, 7000000U) == 7000000U, "35C -> 7A");
    CHECK(tb376fc_pwr_thermal_limit_ua_for_temp(350, 4500000U) == 4500000U, "Capped by adspLimMaxUa=4.5A");
    CHECK(tb376fc_pwr_thermal_limit_ua_for_temp(390, 7000000U) == 5000000U, "39C -> 5A");
    CHECK(tb376fc_pwr_thermal_limit_ua_for_temp(420, 7000000U) == 3000000U, "42C -> 3A");
    CHECK(tb376fc_pwr_thermal_limit_ua_for_temp(450, 7000000U) == 2000000U, "45C -> 2A");
    CHECK(tb376fc_pwr_thermal_limit_ua_for_temp(480, 7000000U) == 1000000U, "48C -> 1A");
    CHECK(tb376fc_pwr_thermal_limit_ua_for_temp(650, 7000000U) == 1000000U, "65C -> 1A floor");
    return 0;
}

int testSuite4ExtendedWireAndNotifyDecode() {
    Tb376fcPwrBattmgrState bm{};
    tb376fc_pwr_battmgr_init(&bm);

    // Async 0x0007 notifications
    CHECK(tb376fc_pwr_battmgr_notify_needs_refresh(TB376FC_PWR_NOTIFY_BATT), "0x30 refresh");
    CHECK(tb376fc_pwr_battmgr_notify_needs_refresh(TB376FC_PWR_NOTIFY_USB_PLUGIN), "0x32 refresh");
    CHECK(tb376fc_pwr_battmgr_notify_needs_refresh(TB376FC_PWR_NOTIFY_TN_OEM), "0x60 refresh");
    CHECK(tb376fc_pwr_battmgr_notify_needs_refresh(TB376FC_PWR_NOTIFY_GENERIC), "0x80 refresh");
    CHECK(!tb376fc_pwr_battmgr_notify_needs_refresh(TB376FC_PWR_NOTIFY_WLS), "0x34 WLS ignored");
    CHECK(!tb376fc_pwr_battmgr_notify_needs_refresh(TB376FC_PWR_NOTIFY_QI_PEN), "0x65 QI_PEN ignored");
    CHECK(!tb376fc_pwr_battmgr_notify_needs_refresh(TB376FC_PWR_NOTIFY_HBOOST), "0x79 HBOOST ignored");

    CHECK(feedNotifyInd(&bm, TB376FC_PWR_NOTIFY_USB_PLUGIN) == TB376FC_PWR_OK, "0x0007 USB_PLUGIN decoded");
    CHECK(bm.lastNotifyCode == TB376FC_PWR_NOTIFY_USB_PLUGIN && bm.notifyCount == 1U, "Notify state tracked");

    // 0x0030 extended battery properties + seconds->minutes TTF/TTE + 144B model name
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_STATUS, 1U) == TB376FC_PWR_OK, "status");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_HEALTH, 1U) == TB376FC_PWR_OK, "health");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_TYPE, 3U) == TB376FC_PWR_OK, "chgtype");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CAPACITY, 6450U) == TB376FC_PWR_OK, "cap");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_SOH, 99U) == TB376FC_PWR_OK, "soh");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_VOLT_NOW, 4050000U) == TB376FC_PWR_OK, "vnow");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CURR_NOW, 3400000U) == TB376FC_PWR_OK, "inow");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_TEMP, 3240U) == TB376FC_PWR_OK, "temp");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_TTF_AVG, 2700U) == TB376FC_PWR_OK, "ttf=45m");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_TTE_AVG, 0xffffffffU) == TB376FC_PWR_OK, "tte=unk");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_POWER_NOW, 13770000U) == TB376FC_PWR_OK, "pnow");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_EN, 1U) == TB376FC_PWR_OK, "cen");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_START_THR, 75U) == TB376FC_PWR_OK, "sthr");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_END_THR, 80U) == TB376FC_PWR_OK, "ethr");

    CHECK(bm.capacityCentiPct == 6450U && bm.capacityPercent == 65U, "CentiPct + rounded pct");
    CHECK(bm.timeToFullMin == 45U && bm.hasTtf, "TTF 2700s -> 45 min");
    CHECK(bm.timeToEmptyMin == TB376FC_PWR_TIME_UNKNOWN_MIN && !bm.hasTte, "TTE -1 -> 0xffff unknown");
    CHECK(bm.sohPercent == 99U && bm.chgCtrlEn == 1U && bm.chgCtrlStartThr == 75U && bm.chgCtrlEndThr == 80U,
          "SOH & chg_ctrl props decoded");

    // 0x0060 Tinno/Lenovo OEM properties
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_TN_OEM_STATUS_GET, TB376FC_PWR_TN_OEM_CC_ORIENTATION, 2U) == TB376FC_PWR_OK, "cc");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_TN_OEM_STATUS_GET, TB376FC_PWR_TN_OEM_CP_EXIST, 1U) == TB376FC_PWR_OK, "cp");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_TN_OEM_STATUS_GET, TB376FC_PWR_TN_OEM_IBUS, 3700U) == TB376FC_PWR_OK, "ibus mA");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_TN_OEM_STATUS_GET, TB376FC_PWR_TN_OEM_CHG_FV, 4480000U) == TB376FC_PWR_OK, "fv uV");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_TN_OEM_STATUS_GET, TB376FC_PWR_TN_OEM_SOH, 98U) == TB376FC_PWR_OK, "oem soh");
    CHECK(bm.oemCcOrientation == 2U && bm.hasOemCpExist && bm.oemCpExist == 1U, "Dual SMB1500 CP_EXIST decoded");
    CHECK(bm.oemIbusUa == 3700000U && bm.oemChgFvMv == 4480U && bm.oemSohPercent == 98U, "OEM IBUS/FV/SOH normalized");

    // 144B model string
    uint8_t modelPkt[144] = {};
    writeLe32(modelPkt + 0U, TB376FC_PWR_GLINK_OWNER_BATTMGR);
    writeLe32(modelPkt + 4U, TB376FC_PWR_GLINK_TYPE_REQ_RESP);
    writeLe32(modelPkt + 8U, TB376FC_PWR_OP_BC_BATT_STATUS_GET);
    writeLe32(modelPkt + 12U, TB376FC_PWR_BC_BATT_MODEL_NAME);
    const char *kModel = "PAKALASKU2_QRD_10200MAH";
    memcpy(modelPkt + 16U, kModel, strlen(kModel));
    CHECK(tb376fc_pwr_battmgr_decode_packet(&bm, modelPkt, sizeof(modelPkt)) == TB376FC_PWR_OK, "144B model ok");
    CHECK(strcmp(bm.modelName, kModel) == 0, "Model name exact");
    return 0;
}

int testSuite5AdapterDetailsAndUnplugCleanup() {
    auto makeBaseBm = []() -> Tb376fcPwrBattmgrState {
        Tb376fcPwrBattmgrState bm{};
        tb376fc_pwr_battmgr_init(&bm);
        (void)feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_STATUS, 1U);
        (void)feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_HEALTH, TB376FC_PWR_BATT_HEALTH_GOOD);
        (void)feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CAPACITY, 5500U);
        (void)feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_VOLT_NOW, 3980000U);
        (void)feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CURR_NOW, 450000U);
        (void)feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_TEMP, 2850U);
        (void)feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_TTF_AVG, 5400U);
        return bm;
    };

    Tb376fcPwrResolvedStatus st{};
    Tb376fcPwrIopmPropertyModel m{};

    // Case 1: USB SDP (5V / 500mA = 2.5W -> rounded 3W, SlowChargingReason=1)
    {
        Tb376fcPwrBattmgrState bm = makeBaseBm();
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ONLINE, 1U) == TB376FC_PWR_OK, "sdp");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_NOW, 4980000U) == TB376FC_PWR_OK, "sdp");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_MAX, 5000000U) == TB376FC_PWR_OK, "sdp");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_CURR_MAX, 500000U) == TB376FC_PWR_OK, "sdp");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_INPUT_CURR_LIMIT, 500000U) == TB376FC_PWR_OK, "sdp");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_TYPE, TB376FC_PWR_USB_TYPE_SDP) == TB376FC_PWR_OK, "sdp");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &bm, 3950U, &st) == TB376FC_PWR_OK, "SDP resolve");
        CHECK(tb376fc_pwr_build_iopm_model(&st, &m) == TB376FC_PWR_OK, "SDP IOPM model");
        CHECK(m.externalConnected && m.hasAdapterDetails && m.hasRawAdapterDetails && m.hasBestAdapterIndex && m.bestAdapterIndex == 0,
              "SDP AdapterDetails present");
        CHECK(m.adapterFamilyCode == TB376FC_PWR_IOPS_FAMILY_USB_HOST && strcmp(m.adapterDescription, "usb host") == 0,
              "SDP FamilyCode=0xe0004002 & 'usb host'");
        CHECK(m.adapterVoltageMv == 5000U && m.adapterCurrentMa == 500U && m.adapterWatts >= 2U && m.adapterWatts <= 3U,
              "SDP 5V / 500mA / 2..3W");
        CHECK(!m.adapterFastCharge && m.chargerSlowChargingReason == 1U, "SDP SlowChargingReason=1, FastCharge=false");
        CHECK(strcmp(m.batteryHealth, "Good") == 0 && m.avgTimeToFullMin == 90U, "Health Good & TTF 90m");
    }

    // Case 2: USB CDP (5V / 1500mA = 8W, USBHost, not slow)
    {
        Tb376fcPwrBattmgrState bm = makeBaseBm();
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ONLINE, 1U) == TB376FC_PWR_OK, "cdp");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_NOW, 5000000U) == TB376FC_PWR_OK, "cdp");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_CURR_MAX, 1500000U) == TB376FC_PWR_OK, "cdp");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_TYPE, TB376FC_PWR_USB_TYPE_CDP) == TB376FC_PWR_OK, "cdp");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &bm, 3950U, &st) == TB376FC_PWR_OK, "CDP resolve");
        CHECK(tb376fc_pwr_build_iopm_model(&st, &m) == TB376FC_PWR_OK, "CDP IOPM model");
        CHECK(m.adapterFamilyCode == TB376FC_PWR_IOPS_FAMILY_USB_HOST && m.adapterWatts == 8U && m.chargerSlowChargingReason == 0U,
              "CDP 8W USBHost, not slow");
    }

    // Case 3: USB DCP (5V / 2000mA = 10W, USBBrick)
    {
        Tb376fcPwrBattmgrState bm = makeBaseBm();
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ONLINE, 1U) == TB376FC_PWR_OK, "dcp");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_NOW, 5000000U) == TB376FC_PWR_OK, "dcp");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_CURR_MAX, 2000000U) == TB376FC_PWR_OK, "dcp");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_TYPE, TB376FC_PWR_USB_TYPE_DCP) == TB376FC_PWR_OK, "dcp");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &bm, 3950U, &st) == TB376FC_PWR_OK, "DCP resolve");
        CHECK(tb376fc_pwr_build_iopm_model(&st, &m) == TB376FC_PWR_OK, "DCP IOPM model");
        CHECK(m.adapterFamilyCode == TB376FC_PWR_IOPS_FAMILY_USB_BRICK && strcmp(m.adapterDescription, "usb charger") == 0,
              "DCP USBBrick 'usb charger'");
        CHECK(m.adapterWatts == 10U && !m.adapterFastCharge && m.chargerSlowChargingReason == 0U, "DCP 10W");
    }

    // Case 4: USB-PD 20W (9V / 2220mA)
    {
        Tb376fcPwrBattmgrState bm = makeBaseBm();
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ONLINE, 1U) == TB376FC_PWR_OK, "pd");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_NOW, 8950000U) == TB376FC_PWR_OK, "pd");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_MAX, 9000000U) == TB376FC_PWR_OK, "pd");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_CURR_MAX, 2220000U) == TB376FC_PWR_OK, "pd");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_INPUT_CURR_LIMIT, 2220000U) == TB376FC_PWR_OK, "pd");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_TYPE, TB376FC_PWR_USB_TYPE_PD) == TB376FC_PWR_OK, "pd");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &bm, 3950U, &st) == TB376FC_PWR_OK, "PD 20W resolve");
        CHECK(tb376fc_pwr_build_iopm_model(&st, &m) == TB376FC_PWR_OK, "PD 20W model");
        CHECK(m.adapterFamilyCode == TB376FC_PWR_IOPS_FAMILY_USBC_PD && strcmp(m.adapterDescription, "pd charger") == 0,
              "PD FamilyCode=0xe000400a & 'pd charger'");
        CHECK(m.adapterVoltageMv == 9000U && m.adapterCurrentMa == 2220U && m.adapterWatts == 20U && m.adapterFastCharge,
              "PD 9V / 2220mA / 20W FastCharge=true");
        CHECK(m.chargerSlowChargingReason == 0U && m.adapterId == TB376FC_PWR_ADAPTER_ID_TB376FC, "AdapterID 0x209e");
    }

    // Case 5: USB-PD PPS 45W (12V max / 3750mA + dual SMB1500 CP_EXIST=1) -> then UNPLUG cleanup!
    {
        Tb376fcPwrBattmgrState bm = makeBaseBm();
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ONLINE, 1U) == TB376FC_PWR_OK, "pps");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_NOW, 10200000U) == TB376FC_PWR_OK, "pps");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_MAX, 12000000U) == TB376FC_PWR_OK, "pps");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_CURR_MAX, 3750000U) == TB376FC_PWR_OK, "pps");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_INPUT_CURR_LIMIT, 4000000U) == TB376FC_PWR_OK, "pps");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_REAL_TYPE, TB376FC_PWR_USB_TYPE_PD_PPS) == TB376FC_PWR_OK, "pps via prop 11");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ADAP_TYPE, TB376FC_PWR_USB_TYPE_DCP) == TB376FC_PWR_OK, "generic adap=DCP overridden by real_type=PD_PPS");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_TN_OEM_STATUS_GET, TB376FC_PWR_TN_OEM_CP_EXIST, 1U) == TB376FC_PWR_OK, "cp=1");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CURR_NOW, 6200000U) == TB376FC_PWR_OK, "6.2A");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &bm, 3950U, &st) == TB376FC_PWR_OK, "PPS 45W resolve");
        CHECK(tb376fc_pwr_build_iopm_model(&st, &m) == TB376FC_PWR_OK, "PPS 45W model");
        CHECK(m.adapterFamilyCode == TB376FC_PWR_IOPS_FAMILY_USBC_PD && strcmp(m.adapterDescription, "pd charger") == 0,
              "USB_REAL_TYPE=PD_PPS classifies as USBC_PD even when ADAP_TYPE=DCP");
        CHECK(m.adapterWatts == 45U && m.adapterVoltageMv == 12000U && m.adapterCurrentMa == 3750U,
              "PPS 45W exact (min(3750,4000)mA * max(10200,12000)mV)");
        CHECK(m.adapterFastCharge && m.chargerPumpPresent == 1U && m.chargerChargingCurrentMa == 6200U,
              "PPS FastCharge=true & CP_EXIST=1");

        // 45W PD/PPS while PM7550BA main-buck ICL throttles to 500 mA (dual SMB1500 active / 80% cap):
        // AdapterDetails MUST preserve full 45W PD/PPS contract & fc=1, NOT collapse to 6W slow charger!
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_INPUT_CURR_LIMIT, 500000U) == TB376FC_PWR_OK, "low main-buck icl");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &bm, 3950U, &st) == TB376FC_PWR_OK, "PPS 45W low-ICL resolve");
        CHECK(tb376fc_pwr_build_iopm_model(&st, &m) == TB376FC_PWR_OK, "PPS 45W low-ICL model");
        CHECK(m.adapterFamilyCode == TB376FC_PWR_IOPS_FAMILY_USBC_PD && m.adapterWatts == 45U &&
                  m.adapterVoltageMv == 12000U && m.adapterCurrentMa == 3750U &&
                  m.adapterFastCharge && m.chargerSlowChargingReason == 0U,
              "45W PD_PPS preserves 45W/12V/3.75A/fc=1/slow=0 even when PM7550BA ICL=500mA");

        // 45W PPS APDO (11V / 4.1A, ICL=100mA) -> 45W, fc=1, slow=0
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_NOW, 9800000U) == TB376FC_PWR_OK, "11V apdo vnow");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_MAX, 11000000U) == TB376FC_PWR_OK, "11V apdo vmax");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_CURR_MAX, 4100000U) == TB376FC_PWR_OK, "11V apdo imax");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_INPUT_CURR_LIMIT, 100000U) == TB376FC_PWR_OK, "100mA icl");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &bm, 3950U, &st) == TB376FC_PWR_OK, "11V APDO resolve");
        CHECK(tb376fc_pwr_build_iopm_model(&st, &m) == TB376FC_PWR_OK, "11V APDO model");
        CHECK(m.adapterFamilyCode == TB376FC_PWR_IOPS_FAMILY_USBC_PD && m.adapterWatts == 45U &&
                  m.adapterVoltageMv == 11000U && m.adapterCurrentMa == 4100U &&
                  m.adapterFastCharge && m.chargerSlowChargingReason == 0U,
              "11V/4.1A PPS APDO reports 45W + FamilyCode=0xe000400a + fc=1");

        // Explicit UNKNOWN(0) real/adap type at high PD voltage (12V / 3.75A) still classifies as USBC_PD + fc=1
        {
            Tb376fcPwrBattmgrState ubm = makeBaseBm();
            CHECK(feedBcResp(&ubm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ONLINE, 1U) == TB376FC_PWR_OK, "unk online");
            CHECK(feedBcResp(&ubm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_MAX, 12000000U) == TB376FC_PWR_OK, "unk 12V");
            CHECK(feedBcResp(&ubm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_CURR_MAX, 3750000U) == TB376FC_PWR_OK, "unk 3.75A");
            CHECK(feedBcResp(&ubm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_REAL_TYPE, TB376FC_PWR_USB_TYPE_UNKNOWN) == TB376FC_PWR_OK, "unk real");
            CHECK(feedBcResp(&ubm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ADAP_TYPE, TB376FC_PWR_USB_TYPE_UNKNOWN) == TB376FC_PWR_OK, "unk adap");
            Tb376fcPwrResolvedStatus ust{};
            Tb376fcPwrIopmPropertyModel um{};
            CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &ubm, 3950U, &ust) == TB376FC_PWR_OK, "unk 12V resolve");
            CHECK(tb376fc_pwr_build_iopm_model(&ust, &um) == TB376FC_PWR_OK, "unk 12V model");
            CHECK(um.adapterFamilyCode == TB376FC_PWR_IOPS_FAMILY_USBC_PD &&
                      strcmp(um.adapterDescription, "pd charger") == 0 &&
                      um.adapterWatts == 45U && um.adapterFastCharge,
                  "UNKNOWN type at 12V/3.75A infers USBC_PD 45W + fc=1");
        }

        // USB_REAL_TYPE=prop 11 reporting HVDCP_3 (0x81) classifies as USB_BRICK ('usb charger')
        {
            Tb376fcPwrBattmgrState hbm = makeBaseBm();
            CHECK(feedBcResp(&hbm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ONLINE, 1U) == TB376FC_PWR_OK, "hvdcp");
            CHECK(feedBcResp(&hbm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_NOW, 9000000U) == TB376FC_PWR_OK, "hvdcp 9V");
            CHECK(feedBcResp(&hbm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_CURR_MAX, 2000000U) == TB376FC_PWR_OK, "hvdcp 2A");
            CHECK(feedBcResp(&hbm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_REAL_TYPE, TB376FC_PWR_ADAP_HVDCP_3) == TB376FC_PWR_OK, "prop 11 HVDCP_3");
            Tb376fcPwrResolvedStatus hst{};
            Tb376fcPwrIopmPropertyModel hm{};
            CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &hbm, 3950U, &hst) == TB376FC_PWR_OK, "HVDCP_3 resolve");
            CHECK(tb376fc_pwr_build_iopm_model(&hst, &hm) == TB376FC_PWR_OK, "HVDCP_3 model");
            CHECK(hm.adapterFamilyCode == TB376FC_PWR_IOPS_FAMILY_USB_BRICK &&
                      strcmp(hm.adapterDescription, "usb charger") == 0 && hm.adapterWatts == 18U && hm.adapterFastCharge,
                  "USB_REAL_TYPE=0x81 HVDCP_3 classifies as 18W USB_BRICK fast charger");
        }

        // Cap at 45 W even on 100 W / adversarial 0xffffffffU adapter
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_MAX, 0xffffffffU) == TB376FC_PWR_OK, "adv");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_CURR_MAX, 0xffffffffU) == TB376FC_PWR_OK, "adv");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_INPUT_CURR_LIMIT, 0xffffffffU) == TB376FC_PWR_OK, "adv");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &bm, 3950U, &st) == TB376FC_PWR_OK, "Adversarial cap");
        CHECK(st.adapterWatts == TB376FC_PWR_MAX_ADAPTER_WATTS && st.adapterVoltageMv == 48000U && st.adapterCurrentMa == 10000U,
              "Watts strictly capped <= 45W with zero overflow");

        // UNPLUG: 0x0007 notify + USB_ONLINE=0 + VBUS drops to 120 mV (even while BATT_STATUS briefly stays 1!)
        CHECK(feedNotifyInd(&bm, TB376FC_PWR_NOTIFY_USB_PLUGIN) == TB376FC_PWR_OK, "Unplug notify");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ONLINE, 0U) == TB376FC_PWR_OK, "usb_online=0");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_NOW, 120000U) == TB376FC_PWR_OK, "vbus=120mV");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CURR_NOW,
                         static_cast<uint32_t>(-450000)) == TB376FC_PWR_OK, "ibat=-450mA");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &bm, 3950U, &st) == TB376FC_PWR_OK, "Unplug resolve");
        CHECK(tb376fc_pwr_build_iopm_model(&st, &m) == TB376FC_PWR_OK, "Unplug model");
        CHECK(!m.externalConnected && !m.externalChargeCapable && !m.isCharging, "Unplugged clears connected/charging");
        CHECK(!m.hasAdapterDetails && !m.hasRawAdapterDetails && !m.hasBestAdapterIndex && m.bestAdapterIndex == -1,
              "Unplug completely removes AdapterDetails, AppleRawAdapterDetails, BestAdapterIndex");
        CHECK(m.adapterInfo == 0 && m.adapterWatts == 0U && m.adapterDescription[0] == '\0' && st.usbVbusMv == 120U,
              "Unplug zeroes AdapterInfo/Watts/Description & reports VBUS=120mV");

        // Replug 5V USB after unplugging 45W PD/PPS: ZERO stale 12V/45W/PD_PPS ghosting!
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ONLINE, 1U) == TB376FC_PWR_OK, "replug online");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_NOW, 5000000U) == TB376FC_PWR_OK, "replug 5V");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &bm, 3950U, &st) == TB376FC_PWR_OK, "replug resolve");
        CHECK(tb376fc_pwr_build_iopm_model(&st, &m) == TB376FC_PWR_OK, "replug model");
        CHECK(m.adapterVoltageMv == 5000U && m.adapterWatts <= 8U && !m.adapterFastCharge &&
                  m.adapterFamilyCode != TB376FC_PWR_IOPS_FAMILY_USBC_PD,
              "Unplug clears cached 45W PD/PPS contract so replug never ghosts stale 45W/12V");
    }

    // Case 6: Overheat & 80% Charge Limit NotChargingReason + Health strings
    {
        Tb376fcPwrBattmgrState bm = makeBaseBm();
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ONLINE, 1U) == TB376FC_PWR_OK, "oh");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_NOW, 5000000U) == TB376FC_PWR_OK, "oh");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_CURR_MAX, 2000000U) == TB376FC_PWR_OK, "oh");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_STATUS, 3U) == TB376FC_PWR_OK, "not chg");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_HEALTH,
                         TB376FC_PWR_BATT_HEALTH_OVERHEAT) == TB376FC_PWR_OK, "overheat");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &bm, 3950U, &st) == TB376FC_PWR_OK, "Overheat resolve");
        CHECK(tb376fc_pwr_build_iopm_model(&st, &m) == TB376FC_PWR_OK, "Overheat model");
        CHECK(!m.externalChargeCapable && (m.chargerNotChargingReason & TB376FC_PWR_NOTCHG_OVERHEAT) != 0U,
              "Overheat clears charge-capable & sets NOTCHG_OVERHEAT");
        CHECK(strcmp(m.batteryHealth, "Overheat") == 0, "BatteryHealth=='Overheat'");
        CHECK(strcmp(tb376fc_pwr_health_to_string(TB376FC_PWR_BATT_HEALTH_COLD), "Cold") == 0, "Cold string");
        CHECK(strcmp(tb376fc_pwr_health_to_string(TB376FC_PWR_BATT_HEALTH_DEAD), "Check Battery") == 0, "Check Battery string");

        // 80% Charge limit active
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_HEALTH,
                         TB376FC_PWR_BATT_HEALTH_GOOD) == TB376FC_PWR_OK, "good");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CAPACITY, 8000U) == TB376FC_PWR_OK, "80%");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_EN, 1U) == TB376FC_PWR_OK, "en");
        CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_END_THR, 80U) == TB376FC_PWR_OK, "80");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &bm, 3950U, &st) == TB376FC_PWR_OK, "Limit resolve");
        CHECK((st.notChargingReason & TB376FC_PWR_NOTCHG_CHARGE_LIMIT) != 0U, "80% charge limit reason set");
    }
    return 0;
}

int testSuite6StandbyRingWrapCrcAndTruncation() {
    tb376fc_pwr_ring_reset();

    uint8_t smallBuf[80];
    memset(smallBuf, 0xaa, sizeof(smallBuf));
    CHECK(tb376fc_pwr_ring_pull(smallBuf, sizeof(smallBuf)) == 0U, "Empty ring returns 0");
    CHECK(tb376fc_pwr_ring_pull(nullptr, sizeof(smallBuf)) == 0U, "Null outBuf returns 0");

    // Push 600 samples (> 512 capacity -> triggers wrap-around!)
    tb376fc_pwr_ring_set_active(1U);
    for (uint32_t i = 0U; i < 600U; ++i) {
        if (i == 599U) {
            tb376fc_pwr_ring_note_wake(TB376FC_WAKE_REASON_TAP_TO_WAKE);
        }
        Tb376fcStandbySample s{};
        s.cntvct_ticks = static_cast<uint64_t>(i) * 5ULL * TB376FC_PWR_RING_DEFAULT_TICK_HZ;
        s.ibat_ma = -25 - static_cast<int32_t>(i % 10U);
        s.vbat_mv = 4000U - (i / 20U);
        s.soc_centipct = 7000U - i;
        s.batt_temp_dc = 2650;
        s.tsens_max_dc = 310;
        s.usb_vbus_mv = 120U; // Unplugged (< 1000 mV)
        s.flags = TB376FC_RING_FLAG_VPU_OFF;
        s.a1_tier = 1U;
        s.s2park = 1U;
        tb376fc_pwr_ring_push_sample(&s);
    }

    // Undersized buffer checks (< 80 B = header + 1 record)
    CHECK(tb376fc_pwr_ring_pull(smallBuf, 0U) == 0U, "outCap=0 returns 0");
    CHECK(tb376fc_pwr_ring_pull(smallBuf, 31U) == 0U, "outCap=31 returns 0");
    CHECK(tb376fc_pwr_ring_pull(smallBuf, 32U) == 0U, "outCap=32 returns 0");
    CHECK(tb376fc_pwr_ring_pull(smallBuf, 79U) == 0U, "outCap=79 returns 0");

    // Full 24,608 B pull after wrap-around
    uint8_t *fullBlob = static_cast<uint8_t *>(malloc(TB376FC_PWR_RING_MAX_SERIAL_BYTES));
    CHECK(fullBlob != nullptr, "malloc fullBlob");
    const uint32_t fullLen = tb376fc_pwr_ring_pull(fullBlob, TB376FC_PWR_RING_MAX_SERIAL_BYTES);
    CHECK(fullLen == TB376FC_PWR_RING_MAX_SERIAL_BYTES, "Full wrapped pull == 24,608 B");

    Tb376fcStandbyRingHeader hdr{};
    CHECK(tb376fc_standby_ring_verify_blob(fullBlob, fullLen, &hdr), "Full wrapped PWR1 blob CRC-32 PASS");
    CHECK(hdr.magic == TB376FC_PWR_RING_MAGIC && hdr.version == 1U && hdr.record_size == 48U, "Header magic/ver/size");
    CHECK(hdr.total_written == 600U && hdr.record_count == 512U, "600 written, 512 retained");
    CHECK((hdr.flags & TB376FC_RING_HDR_FLAG_WRAPPED) != 0U &&
              (hdr.flags & TB376FC_RING_HDR_FLAG_ACTIVE) != 0U &&
              (hdr.flags & TB376FC_RING_HDR_FLAG_TRUNCATED) == 0U,
          "WRAPPED+ACTIVE set, TRUNCATED clear");
    CHECK(hdr.last_wake_reason == TB376FC_WAKE_REASON_TAP_TO_WAKE, "last_wake_reason preserved");

    // Verify oldest-to-newest chronological order (records 88..599) + wake edge on #599
    Tb376fcStandbySample firstS{}, lastS{};
    tb376fc_standby_sample_decode(fullBlob + 32U, &firstS);
    tb376fc_standby_sample_decode(fullBlob + 32U + 511U * 48U, &lastS);
    CHECK(firstS.cntvct_ticks == 88ULL * 5ULL * TB376FC_PWR_RING_DEFAULT_TICK_HZ, "Oldest retained sample == #88");
    CHECK(lastS.cntvct_ticks == 599ULL * 5ULL * TB376FC_PWR_RING_DEFAULT_TICK_HZ, "Newest retained sample == #599");
    CHECK((lastS.flags & TB376FC_RING_FLAG_WAKE_EDGE) != 0U &&
              (lastS.flags & TB376FC_RING_FLAG_RING_ACTIVE) != 0U &&
              lastS.wake_reason == TB376FC_WAKE_REASON_TAP_TO_WAKE,
          "Wake edge & active flag encoded on newest sample");

    // CRC-32 tamper detection (payload bit flip & header bit flip)
    fullBlob[32U + 10U] ^= 0x01U;
    CHECK(!tb376fc_standby_ring_verify_blob(fullBlob, fullLen, nullptr), "Payload 1-bit flip rejected");
    Tb376fcStandbySummary badSum{};
    CHECK(tb376fc_standby_ring_compute_summary(fullBlob, fullLen, 0ULL, 30U, 10U, true, &badSum), "Summary tolerates 1 bad rec");
    CHECK(badSum.crc_errors == 1U && badSum.sample_count == 511U, "Summary counts exact 1 CRC error");
    fullBlob[32U + 10U] ^= 0x01U; // restore
    fullBlob[8U] ^= 0x80U;        // header bit flip
    CHECK(!tb376fc_standby_ring_verify_blob(fullBlob, fullLen, nullptr), "Header 1-bit flip rejected");
    free(fullBlob);

    // Truncation safety test with trailing canary guard bytes under ASan!
    constexpr uint32_t kTruncCap = TB376FC_PWR_RING_HEADER_BYTES + (10U * TB376FC_PWR_RING_SAMPLE_BYTES) + 17U;
    uint8_t truncBuf[kTruncCap + 32U];
    memset(truncBuf, 0x5a, sizeof(truncBuf));
    const uint32_t truncLen = tb376fc_pwr_ring_pull(truncBuf, kTruncCap);
    CHECK(truncLen == TB376FC_PWR_RING_HEADER_BYTES + 10U * TB376FC_PWR_RING_SAMPLE_BYTES,
          "Truncated pull rounds down cleanly to 10 whole records (512 B)");
    for (uint32_t i = truncLen; i < sizeof(truncBuf); ++i) {
        CHECK(truncBuf[i] == 0x5aU, "Zero writes beyond returned length (canary intact)");
    }
    Tb376fcStandbyRingHeader thdr{};
    CHECK(tb376fc_standby_ring_verify_blob(truncBuf, truncLen, &thdr), "Truncated blob CRC-32 valid");
    CHECK(thdr.record_count == 10U && (thdr.flags & TB376FC_RING_HDR_FLAG_TRUNCATED) != 0U,
          "TRUNCATED flag set & record_count == 10");
    Tb376fcStandbySample tFirst{};
    tb376fc_standby_sample_decode(truncBuf + 32U, &tFirst);
    CHECK(tFirst.cntvct_ticks == 590ULL * 5ULL * TB376FC_PWR_RING_DEFAULT_TICK_HZ,
          "Truncated pull preserves newest 10 samples (#590..#599)");

    // 5-minute pure-battery unplugged soak summary test (trimmed [T0+30s, T0+290s], excluding USB-online edges)
    tb376fc_pwr_ring_reset();
    for (uint32_t sIdx = 0U; sIdx <= 62U; ++sIdx) {
        Tb376fcStandbySample s{};
        s.cntvct_ticks = static_cast<uint64_t>(sIdx) * 5ULL * TB376FC_PWR_RING_DEFAULT_TICK_HZ;
        const bool isUsbEdge = (sIdx == 0U || sIdx == 62U);
        if (isUsbEdge) {
            s.usb_vbus_mv = 5000U;
            s.flags = TB376FC_RING_FLAG_USB_ONLINE;
            s.ibat_ma = +500;
        } else {
            s.usb_vbus_mv = 80U;
            // Settle spike at t<30s (-400mA) and replug tail (-300mA); steady window = -20 mA!
            const uint32_t relS = (sIdx - 1U) * 5U;
            s.ibat_ma = (relS < 30U) ? -400 : ((relS > 290U) ? -300 : -20);
        }
        s.vbat_mv = 3980U;
        s.soc_centipct = 6000U;
        s.tsens_max_dc = 295;
        tb376fc_pwr_ring_push_sample(&s);
    }
    uint8_t soakBuf[4096];
    const uint32_t soakLen = tb376fc_pwr_ring_pull(soakBuf, sizeof(soakBuf));
    CHECK(soakLen == 32U + 63U * 48U, "Soak pull length exact");
    Tb376fcStandbySummary soakSum{};
    CHECK(tb376fc_standby_ring_compute_summary(soakBuf, soakLen, TB376FC_PWR_RING_DEFAULT_TICK_HZ, 30U, 10U, true, &soakSum),
          "5-min soak summary computes");
    CHECK(soakSum.sample_count == 63U && soakSum.unplugged_count == 61U && soakSum.duration_s == 300U,
          "61 unplugged samples across 300s");
    CHECK(soakSum.ibat_avg_ma == -20 && soakSum.ibat_min_ma == -20 && soakSum.ibat_max_ma == -20,
          "Trimmed [T0+30s, T0+290s] excludes USB edges & settle spikes -> exact -20 mA!");
    tb376fc_pwr_ring_reset();
    return 0;
}

struct CapturedTxPkt {
    uint32_t owner;
    uint32_t msgType;
    uint32_t opcode;
    uint32_t battId;
    uint32_t propId;
    uint32_t value;
    uint32_t len;
};

struct MockGlinkTxSink {
    CapturedTxPkt pkts[32];
    uint32_t count;
    int forceFailAtIdx; // -1 = never fail
};

uint32_t readLe32Host(const uint8_t *p) {
    return (static_cast<uint32_t>(p[0])) |
           (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) |
           (static_cast<uint32_t>(p[3]) << 24U);
}

int mockGlinkSend(void *raw, const void *msg, uint32_t msgBytes) {
    MockGlinkTxSink *s = static_cast<MockGlinkTxSink *>(raw);
    if (!s || !msg || msgBytes != 24U) {
        return -1;
    }
    if (s->forceFailAtIdx >= 0 && static_cast<uint32_t>(s->forceFailAtIdx) == s->count) {
        return -5;
    }
    if (s->count < 32U) {
        const uint8_t *b = static_cast<const uint8_t *>(msg);
        CapturedTxPkt &dst = s->pkts[s->count];
        dst.owner = readLe32Host(b + 0U);
        dst.msgType = readLe32Host(b + 4U);
        dst.opcode = readLe32Host(b + 8U);
        dst.battId = readLe32Host(b + 12U);
        dst.propId = readLe32Host(b + 16U);
        dst.value = readLe32Host(b + 20U);
        dst.len = msgBytes;
    }
    s->count++;
    return 0;
}

int testSuite7Phase2OptInChgCtrlAndZeroTxRo() {
    Tb376fcPwrBattmgrState bm{};
    tb376fc_pwr_battmgr_init(&bm);
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CAPACITY, 6500U) == TB376FC_PWR_OK, "cap");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_VOLT_NOW, 4050000U) == TB376FC_PWR_OK, "vnow");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_TEMP, 3600U) == TB376FC_PWR_OK, "temp 36C");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_LIM_MAX, 5000000U) == TB376FC_PWR_OK, "lim_max 5A");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_START_THR, 95U) == TB376FC_PWR_OK, "init start=95");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_END_THR, 100U) == TB376FC_PWR_OK, "init end=100");

    Tb376fcPwrTsensSample hotTsens{};
    hotTsens.valid = true;
    hotTsens.maxDeciDegC = 550; // 55.0 C

    // 1. ABSOLUTE ZERO-TX GUARANTEE when tb376fc-chg-ctrl=0 (default RO mode)
    {
        Tb376fcPwrFirewallPolicy roPol{};
        tb376fc_pwr_firewall_policy_init_ro(&roPol);
        Tb376fcPwrChgCtrlState ctrl{};
        tb376fc_pwr_chg_ctrl_init_ro(&ctrl);
        CHECK(!ctrl.cfg.enabled && !roPol.chgCtrlEnabled, "Default RO mode disabled");

        MockGlinkTxSink sink{};
        sink.forceFailAtIdx = -1;
        Tb376fcPwrChgCtrlStep steps[TB376FC_PWR_CHG_CTRL_MAX_STEPS] = {};
        CHECK(tb376fc_pwr_chg_ctrl_plan_steps(&ctrl, &roPol, &bm, &hotTsens, true, steps, 8U) == 0U,
              "RO mode plans 0 TX steps even at 55C + parked");
        uint32_t sent = 99U;
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &roPol, &bm, &hotTsens, true, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
              "RO execute succeeds as no-op");
        CHECK(sent == 0U && sink.count == 0U && ctrl.txSentCount == 0U,
              "tb376fc-chg-ctrl=0 guarantees EXACTLY 0 GLINK TX packets!");

        // Direct send_one attempts in RO mode MUST fail with FORBIDDEN_WRITE and 0 TX!
        CHECK(tb376fc_pwr_chg_ctrl_send_one(&roPol, TB376FC_PWR_OP_BC_BATT_STATUS_SET,
                                            TB376FC_PWR_BC_BATT_CHG_CTRL_LIM, 3000000U, mockGlinkSend, &sink) ==
                  TB376FC_PWR_ERR_FORBIDDEN_WRITE,
              "RO send_one blocks 0x0031");
        CHECK(tb376fc_pwr_chg_ctrl_send_one(&roPol, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT,
                                            80U, 5U, mockGlinkSend, &sink) ==
                  TB376FC_PWR_ERR_FORBIDDEN_WRITE,
              "RO send_one blocks 0x0048 BC_SET_CHARGE_CTRL_LIMIT");
        CHECK(tb376fc_pwr_chg_ctrl_send_one(&roPol, TB376FC_PWR_OP_TN_OEM_STATUS_SET,
                                            TB376FC_PWR_TN_OEM_MONITOR_CMD, 0U, mockGlinkSend, &sink) ==
                  TB376FC_PWR_ERR_FORBIDDEN_WRITE,
              "RO send_one blocks 0x0061");
        CHECK(sink.count == 0U, "Still 0 TX after blocked RO send_one calls");

        // Fail-closed invalid limitEndPct (< 55 or > 100)
        CHECK(tb376fc_pwr_chg_ctrl_configure(&ctrl, true, 40U) == TB376FC_PWR_ERR_ARG && !ctrl.cfg.enabled,
              "Invalid limitEndPct=40 fails closed");
        CHECK(tb376fc_pwr_chg_ctrl_configure(&ctrl, true, 105U) == TB376FC_PWR_ERR_ARG && !ctrl.cfg.enabled,
              "Invalid limitEndPct=105 fails closed");

        // RO charge-limit telemetry: Android PMIC SDAM 80% / 40-60% protection persists across reboots
        // with tb376fc-chg-ctrl=0 (100% RO, ZERO GLINK SET TX). Verify props 24/25/26 decode, resolve, and
        // publish cleanly into Tb376fcPwrIopmPropertyModel ChargerData (ChargeLimitEn/StartPct/EndPct).
        Tb376fcPwrBattmgrState roLim{};
        tb376fc_pwr_battmgr_init(&roLim);
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CAPACITY, 8000U) == TB376FC_PWR_OK, "ro80 cap");
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_VOLT_NOW, 4180000U) == TB376FC_PWR_OK, "ro80 vbat");
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CURR_NOW, 0U) == TB376FC_PWR_OK, "ro80 ibat=0");
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_STATUS, 3U) == TB376FC_PWR_OK, "ro80 not_charging");
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_ONLINE, 1U) == TB376FC_PWR_OK, "ro80 usb=1");
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_VOLT_NOW, 9000000U) == TB376FC_PWR_OK, "ro80 vbus=9V");
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_USB_STATUS_GET, TB376FC_PWR_BC_USB_CURR_MAX, 3000000U) == TB376FC_PWR_OK, "ro80 imax=3A");
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_EN, 1U) == TB376FC_PWR_OK, "ro80 prop24=1");
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_START_THR, 75U) == TB376FC_PWR_OK, "ro80 prop25=75");
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_END_THR, 80U) == TB376FC_PWR_OK, "ro80 prop26=80");
        CHECK(roLim.hasChgCtrlEn && roLim.hasChgCtrlStartThr && roLim.hasChgCtrlEndThr, "ro80 hasChgCtrl flags");
        Tb376fcPwrResolvedStatus roSt{};
        Tb376fcPwrIopmPropertyModel roMod{};
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &roLim, 4180U, &roSt) == TB376FC_PWR_OK, "ro80 resolve");
        CHECK(roSt.chargeLimitValid && roSt.chargeLimitEn == 1U && roSt.chargeLimitStartPct == 75U && roSt.chargeLimitEndPct == 80U,
              "ro80 resolved chargeLimitEn/StartPct/EndPct");
        CHECK(!roSt.isCharging && (roSt.notChargingReason & TB376FC_PWR_NOTCHG_CHARGE_LIMIT) != 0U,
              "ro80 stopped at 80% ibat=0 flags NOTCHG_CHARGE_LIMIT");
        CHECK(tb376fc_pwr_build_iopm_model(&roSt, &roMod) == TB376FC_PWR_OK, "ro80 iopm model");
        CHECK(roMod.chargerLimitEn == 1U && roMod.chargerLimitStartPct == 75U && roMod.chargerLimitEndPct == 80U,
              "ro80 ChargerData publishes ChargeLimitEn=1, StartPct=75, EndPct=80");

        // Lenovo 40-60% battery protection hysteresis window (soc=55% in [40, 60], ibat=0, RO mode)
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CAPACITY, 5500U) == TB376FC_PWR_OK, "ro4060 cap=55");
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_START_THR, 40U) == TB376FC_PWR_OK, "ro4060 prop25=40");
        CHECK(feedBcResp(&roLim, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_END_THR, 60U) == TB376FC_PWR_OK, "ro4060 prop26=60");
        CHECK(tb376fc_pwr_resolve_snapshot(nullptr, nullptr, &roLim, 3950U, &roSt) == TB376FC_PWR_OK, "ro4060 resolve");
        CHECK(roSt.chargeLimitValid && roSt.chargeLimitStartPct == 40U && roSt.chargeLimitEndPct == 60U &&
                  (roSt.notChargingReason & TB376FC_PWR_NOTCHG_CHARGE_LIMIT) != 0U,
              "ro4060 hysteresis band [40,60] sets NOTCHG_CHARGE_LIMIT");
        CHECK(tb376fc_pwr_build_iopm_model(&roSt, &roMod) == TB376FC_PWR_OK, "ro4060 iopm model");
        CHECK(roMod.chargerLimitEn == 1U && roMod.chargerLimitStartPct == 40U && roMod.chargerLimitEndPct == 60U,
              "ro4060 ChargerData publishes 40-60% thresholds");
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &roPol, &roLim, &hotTsens, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK &&
                  sent == 0U && sink.count == 0U,
              "RO mode still guarantees EXACTLY 0 GLINK SET TX");
    }

    // 2. Opt-in tb376fc-chg-ctrl=1: 80% limit (prop 24 EN=1 then 0x0048 {end=80, delta=5}) + FCC + OEM monitor
    {
        Tb376fcPwrFirewallPolicy pol{};
        tb376fc_pwr_firewall_policy_init_ro(&pol);
        pol.chgCtrlEnabled = true;

        Tb376fcPwrChgCtrlState ctrl{};
        tb376fc_pwr_chg_ctrl_init_ro(&ctrl);
        CHECK(tb376fc_pwr_chg_ctrl_configure(&ctrl, true, 0U) == TB376FC_PWR_OK, "Default chg-ctrl=1 -> 80% (75/80)");
        CHECK(ctrl.cfg.enabled && ctrl.cfg.limit80Enabled && ctrl.cfg.limitStartThr == 75U && ctrl.cfg.limitEndThr == 80U,
              "Default 80% thresholds exact");

        MockGlinkTxSink sink{};
        sink.forceFailAtIdx = -1;
        Tb376fcPwrTsensSample coolTsens{};
        coolTsens.valid = true;
        coolTsens.maxDeciDegC = 350; // 35.0 C (< batt 36.0 C -> max = 36.0 C -> capped by adspLimMaxUa = 5A!)

        uint32_t sent = 0U;
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &coolTsens, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
              "Initial chg-ctrl=1 execute PASS");
        // Expected exact 4 ordered 24B packets (verified against stock qti_battery_charger.ko):
        // [0] 0x0031 CHG_CTRL_EN=1 (prop 24 enabled FIRST)
        // [1] 0x0048 BC_SET_CHARGE_CTRL_LIMIT {owner=0x800a, type=1, op=0x48, battId=0, end=80, delta=5}
        // [2] 0x0031 CHG_CTRL_LIM=5000000 (capped at ADSP LIM_MAX 5A, NOT 7A!)
        // [3] 0x0061 MONITOR_CMD=1 (awake)
        CHECK(sent == 4U && sink.count == 4U, "Exact 4 bounded TX packets sent on initial sync");
        CHECK(sink.pkts[0].opcode == TB376FC_PWR_OP_BC_BATT_STATUS_SET &&
                  sink.pkts[0].propId == TB376FC_PWR_BC_BATT_CHG_CTRL_EN && sink.pkts[0].value == 1U,
              "Pkt 0: 0x0031 CHG_CTRL_EN=1 sent BEFORE 0x0048");
        CHECK(sink.pkts[1].opcode == TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT &&
                  sink.pkts[1].battId == 0U && sink.pkts[1].propId == 80U && sink.pkts[1].value == 5U &&
                  sink.pkts[1].len == 24U,
              "Pkt 1: 0x0048 24B {hdr, 0, target_soc=80, delta_soc=5}");
        CHECK(sink.pkts[2].opcode == TB376FC_PWR_OP_BC_BATT_STATUS_SET &&
                  sink.pkts[2].propId == TB376FC_PWR_BC_BATT_CHG_CTRL_LIM && sink.pkts[2].value == 5000000U,
              "Pkt 2: Thermal FCC capped to ADSP 5A max");
        CHECK(sink.pkts[3].opcode == TB376FC_PWR_OP_TN_OEM_STATUS_SET &&
                  sink.pkts[3].propId == TB376FC_PWR_TN_OEM_MONITOR_CMD && sink.pkts[3].value == 1U,
              "Pkt 3: MONITOR_CMD=1 (resume)");

        // Steady-state deduplication: immediate re-run emits ZERO packets!
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &coolTsens, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
              "Steady-state execute ok");
        CHECK(sent == 0U && sink.count == 4U, "Zero redundant TX in steady state");

        // Thermal spike: TSENS hits 48.0 C -> IMMEDIATE throttle down to 1A!
        Tb376fcPwrTsensSample t48{};
        t48.valid = true;
        t48.maxDeciDegC = 480;
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t48, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
              "48C throttle ok");
        CHECK(sent == 1U && sink.pkts[4].propId == TB376FC_PWR_BC_BATT_CHG_CTRL_LIM && sink.pkts[4].value == 1000000U,
              "48C immediately throttles FCC to 1A");

        // Cooling within 2.0 C hysteresis (46.5 C -> 465 + 20 = 485 -> still 1A!) -> ZERO chatter TX!
        Tb376fcPwrTsensSample t465{};
        t465.valid = true;
        t465.maxDeciDegC = 465;
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t465, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
              "46.5C hyst hold ok");
        CHECK(sent == 0U && ctrl.lastAppliedFccUa == 1000000U, "2.0C cooling hysteresis prevents chatter at 46.5C");

        // Cooling past 2.0 C hysteresis (45.5 C -> 455 + 20 = 475 -> 2A!) -> cleanly relaxes to 2A!
        Tb376fcPwrTsensSample t455{};
        t455.valid = true;
        t455.maxDeciDegC = 455;
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t455, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
              "45.5C relax ok");
        CHECK(sent == 1U && sink.pkts[5].propId == TB376FC_PWR_BC_BATT_CHG_CTRL_LIM && sink.pkts[5].value == 2000000U,
              "45.5C cleanly relaxes FCC to 2A");

        // Parked transition: sends exact 1 packet 0x0061 MONITOR_CMD=0 (suspend), then 0 on repeat, then 1 on wake!
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t455, true, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
              "Park monitor cmd ok");
        CHECK(sent == 1U && sink.pkts[6].opcode == TB376FC_PWR_OP_TN_OEM_STATUS_SET &&
                  sink.pkts[6].propId == TB376FC_PWR_TN_OEM_MONITOR_CMD && sink.pkts[6].value == 0U,
              "Parked emits 0x0061 MONITOR_CMD=0");
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t455, true, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK &&
                  sent == 0U,
              "Repeated parked emits 0 packets");
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t455, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
              "Wake monitor cmd ok");
        CHECK(sent == 1U && sink.pkts[7].opcode == TB376FC_PWR_OP_TN_OEM_STATUS_SET &&
                  sink.pkts[7].propId == TB376FC_PWR_TN_OEM_MONITOR_CMD && sink.pkts[7].value == 1U,
              "Wake emits 0x0061 MONITOR_CMD=1");

        // Raising threshold window (75/80 -> 85/90): emits CHG_CTRL_EN=1 then atomic 0x0048 {end=90, delta=5}!
        CHECK(tb376fc_pwr_chg_ctrl_configure(&ctrl, true, 90U) == TB376FC_PWR_OK, "Reconfigure to 90%");
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t455, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
              "Raise to 85/90 ok");
        CHECK(sent == 2U &&
                  sink.pkts[8].opcode == TB376FC_PWR_OP_BC_BATT_STATUS_SET &&
                  sink.pkts[8].propId == TB376FC_PWR_BC_BATT_CHG_CTRL_EN && sink.pkts[8].value == 1U &&
                  sink.pkts[9].opcode == TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT &&
                  sink.pkts[9].propId == 90U && sink.pkts[9].value == 5U,
              "Raising window emits CHG_CTRL_EN=1 then atomic 0x0048 {end=90, delta=5}");

        // Disabling 80% cap (limitEndPct=100): emits CHG_CTRL_EN=0
        CHECK(tb376fc_pwr_chg_ctrl_configure(&ctrl, true, 100U) == TB376FC_PWR_OK, "Disable cap via 100%");
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t455, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
              "Disable cap execute ok");
        CHECK(sent == 1U && sink.pkts[10].propId == TB376FC_PWR_BC_BATT_CHG_CTRL_EN && sink.pkts[10].value == 0U,
              "limitEndPct=100 sends CHG_CTRL_EN=0");

        // Firewall hard-block STILL rejects ALL dangerous writes with 0 TX even when chgCtrlEnabled=true!
        const uint32_t countBefore = sink.count;
        const struct {
            uint32_t op;
            uint32_t prop;
            uint32_t val;
        } kBlockedEvenWhenCtrlOn[] = {
            {TB376FC_PWR_OP_BC_SHIP_MODE, 0U, 0U},
            {TB376FC_PWR_OP_USB_SET_ICL, 0U, 1000000U},
            {TB376FC_PWR_OP_BC_USB_STATUS_SET, TB376FC_PWR_BC_USB_INPUT_CURR_LIMIT, 1000000U},
            {TB376FC_PWR_OP_BC_WLS_STATUS_SET, 0U, 1U},
            {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_SHIPMODE, 1U},
            {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_INPUT_SUSPEND, 1U},
            {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_BYPASS_SETTING, 1U},
            {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_DEBUG_SOC, 50U},
            {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_DEBUG_TEMP, 250U},
            {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_DEBUG_VOLT, 4200U},
            {TB376FC_PWR_OP_TN_OEM_STATUS_SET, TB376FC_PWR_TN_OEM_DEBUG_CYCLE, 1U},
            {TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_CHG_CTRL_START_THR, 75U},
            {TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_CHG_CTRL_END_THR, 80U},
            {TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 54U, 5U},   // end < 55
            {TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 80U, 4U},   // delta < 5
            {TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 80U, 51U},  // delta > 50
            {TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_CHG_CTRL_LIM, 5500000U}, // > adspLimMaxUa (5A)
            {TB376FC_PWR_OP_BC_BATT_STATUS_SET, TB376FC_PWR_BC_BATT_CHG_CTRL_LIM, 500000U},  // < 1A floor
        };
        for (size_t i = 0U; i < sizeof(kBlockedEvenWhenCtrlOn) / sizeof(kBlockedEvenWhenCtrlOn[0]); ++i) {
            CHECK(tb376fc_pwr_chg_ctrl_send_one(&pol, kBlockedEvenWhenCtrlOn[i].op, kBlockedEvenWhenCtrlOn[i].prop,
                                                kBlockedEvenWhenCtrlOn[i].val, mockGlinkSend, &sink) ==
                      TB376FC_PWR_ERR_FORBIDDEN_WRITE,
                  "Firewall blocks forbidden write even with chg-ctrl=1");
        }
        CHECK(sink.count == countBefore, "EXACTLY 0 TX packets emitted for all forbidden write attempts");
    }

    // 3. 16-byte SET ACK response decoding (0x0031, 0x0048 & 0x0061, ret=0 OK & ret<0 error)
    {
        uint8_t ack16[16] = {};
        writeLe32(ack16 + 0U, TB376FC_PWR_GLINK_OWNER_BATTMGR);
        writeLe32(ack16 + 4U, TB376FC_PWR_GLINK_TYPE_REQ_RESP);
        writeLe32(ack16 + 8U, TB376FC_PWR_OP_BC_BATT_STATUS_SET);
        writeLe32(ack16 + 12U, 0U);
        const uint32_t prevAck = bm.setAckCount;
        CHECK(tb376fc_pwr_battmgr_decode_packet(&bm, ack16, sizeof(ack16)) == TB376FC_PWR_OK, "0x0031 16B ACK ok");
        CHECK(bm.setAckCount == prevAck + 1U, "0x0031 setAckCount incremented");

        writeLe32(ack16 + 8U, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT);
        CHECK(tb376fc_pwr_battmgr_decode_packet(&bm, ack16, sizeof(ack16)) == TB376FC_PWR_OK, "0x0048 16B ACK ok");
        CHECK(bm.setAckCount == prevAck + 2U, "0x0048 setAckCount incremented");

        writeLe32(ack16 + 8U, TB376FC_PWR_OP_TN_OEM_STATUS_SET);
        CHECK(tb376fc_pwr_battmgr_decode_packet(&bm, ack16, sizeof(ack16)) == TB376FC_PWR_OK, "0x0061 16B ACK ok");
        CHECK(bm.setAckCount == prevAck + 3U, "0x0061 setAckCount incremented");

        writeLe32(ack16 + 12U, static_cast<uint32_t>(-22));
        const uint32_t prevErr = bm.setErrCount;
        CHECK(tb376fc_pwr_battmgr_decode_packet(&bm, ack16, sizeof(ack16)) == TB376FC_PWR_ERR_IO, "SET error ret decoded");
        CHECK(bm.setErrCount == prevErr + 1U, "setErrCount incremented on negative ret_code");
    }
    return 0;
}

int testSuite8S2IdleUnpluggedGlinkBackoffAndUsbEdge() {
    // 1. Default & invalid-arg initialization
    {
        Tb376fcPwrPollPolicyState pol{};
        tb376fc_pwr_poll_policy_init(&pol, 0U, false);
        CHECK(pol.basePollMs == TB376FC_PWR_POLL_DEFAULT_MS && pol.lastIntervalMs == TB376FC_PWR_POLL_DEFAULT_MS,
              "Invalid 0ms base defaults to 2000ms");
        tb376fc_pwr_poll_policy_init(&pol, 99999U, false);
        CHECK(pol.basePollMs == TB376FC_PWR_POLL_DEFAULT_MS, "Out-of-range >30s base defaults to 2000ms");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(nullptr) == TB376FC_PWR_POLL_DEFAULT_MS,
              "Null state returns 2000ms");
    }

    // 2. Unplugged & plugged S2Idle backoff (standby-log=0):
    //    unplugged -> 15000 ms (exact 2x margin under BATTMGR_STALE_MS=30s),
    //    plugged   -> 5000 ms (0.2 Hz, matching standby-log=1; instant wake on USB edge / screen-on)
    {
        Tb376fcPwrPollPolicyState pol{};
        tb376fc_pwr_poll_policy_init(&pol, 2000U, false);
        CHECK(!tb376fc_pwr_poll_policy_note_usb(&pol, false), "Initial usb=0 sample is not an edge");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 2000U && pol.backoffCount == 0U,
              "Awake unplugged runs at 2000ms");

        CHECK(tb376fc_pwr_poll_policy_set_s2idle(&pol, true), "AWAKE -> SLEEP transition signals edge");
        CHECK(!tb376fc_pwr_poll_policy_set_s2idle(&pol, true), "Repeated SLEEP is no-op");
        const uint32_t sleepMs1 = tb376fc_pwr_poll_policy_next_interval_ms(&pol);
        const uint32_t sleepMs2 = tb376fc_pwr_poll_policy_next_interval_ms(&pol);
        CHECK(sleepMs1 == TB376FC_PWR_POLL_SLEEP_UNPLUGGED_MS && sleepMs1 == 15000U,
              "Unplugged S2Idle with standby-log=0 backs off to 15000ms");
        CHECK(sleepMs2 == TB376FC_PWR_POLL_SLEEP_UNPLUGGED_MS && pol.backoffCount == 2U,
              "Repeated unplugged S2Idle stays backed off at 15000ms");

        // Instant wake/reset on s2idle -> AWAKE
        CHECK(tb376fc_pwr_poll_policy_set_s2idle(&pol, false), "SLEEP -> AWAKE signals instant wake");
        CHECK(pol.wakeResetCount == 1U && pol.lastIntervalMs == 2000U,
              "SLEEP -> AWAKE immediately resets cadence to 2000ms");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 2000U,
              "Post-wake poll runs at normal 2000ms cadence");
        CHECK(!tb376fc_pwr_poll_policy_set_s2idle(&pol, false), "Repeated AWAKE is no-op");

        // Re-enter unplugged sleep -> backs off to 15000ms again
        CHECK(tb376fc_pwr_poll_policy_set_s2idle(&pol, true), "Re-enter SLEEP");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 15000U, "Re-entered unplugged SLEEP backs off to 15s");

        // Instant wake/reset on USB plug edge (0 -> 1) while in S2Idle SLEEP -> 2000ms confirm, then 5000ms plugged backoff
        CHECK(tb376fc_pwr_poll_policy_note_usb(&pol, true), "USB 0->1 during SLEEP triggers instant wake/reset");
        CHECK(pol.wakeResetCount == 2U && pol.lastIntervalMs == 2000U,
              "USB plug edge resets cadence immediately to 2000ms");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 2000U,
              "Immediate post-plug confirmation poll runs at 2000ms");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == TB376FC_PWR_POLL_SLEEP_PLUGGED_MS &&
              pol.lastIntervalMs == 5000U,
              "Plugged-in S2Idle (usb_online=1, standby-log=0) backs off to 5000ms");

        // Instant wake/reset on USB unplug edge (1 -> 0) while in S2Idle SLEEP -> 1 fast confirm, then 15s backoff
        CHECK(tb376fc_pwr_poll_policy_note_usb(&pol, false), "USB 1->0 during SLEEP triggers edge reset");
        CHECK(pol.wakeResetCount == 3U && pol.lastIntervalMs == 2000U,
              "USB unplug edge resets cadence to 2000ms for immediate confirmation");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 2000U,
              "First post-unplug confirmation poll runs at 2000ms");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 15000U,
              "Settled unplugged S2Idle resumes 15000ms backoff");

        // Async USB notify edge (0x0007 USB_PLUGIN / WAKE_REASON_USB_PLUGIN) resets 15s backoff immediately
        tb376fc_pwr_poll_policy_note_usb_edge(&pol);
        CHECK(pol.wakeResetCount == 4U && pol.lastIntervalMs == 2000U,
              "Async USB_PLUGIN notify immediately resets cadence to 2000ms");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 2000U,
              "Post-async-notify poll runs at 2000ms");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 15000U,
              "Returns to 15000ms backoff if still unplugged in S2Idle");
    }

    // 3. PWR1 standby telemetry active (standby-log=1): keep 5000 ms in S2Idle (unplugged & plugged)
    {
        Tb376fcPwrPollPolicyState pol{};
        tb376fc_pwr_poll_policy_init(&pol, 2000U, true);
        (void)tb376fc_pwr_poll_policy_note_usb(&pol, false);
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 2000U, "Awake with standby-log=1 runs at 2000ms");
        CHECK(tb376fc_pwr_poll_policy_set_s2idle(&pol, true), "Enter SLEEP with standby-log=1");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == TB376FC_PWR_POLL_SLEEP_LOG_MS,
              "Unplugged SLEEP with standby-log=1 keeps 5000ms PWR1 cadence");
        CHECK(pol.backoffCount == 0U, "No backoff counted when standby-log=1");
        CHECK(tb376fc_pwr_poll_policy_note_usb(&pol, true), "USB plug edge with standby-log=1");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 2000U,
              "Immediate post-USB-edge cycle runs at 2000ms even with standby-log=1");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == TB376FC_PWR_POLL_SLEEP_LOG_MS,
              "Plugged SLEEP with standby-log=1 keeps 5000ms PWR1 cadence");
        CHECK(tb376fc_pwr_poll_policy_set_s2idle(&pol, false), "SLEEP -> AWAKE with standby-log=1");
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 2000U, "Awake returns to 2000ms");
    }

    // 4. Custom basePollMs > 15000 ms (and > 5000 ms plugged) is respected without shortening
    {
        Tb376fcPwrPollPolicyState pol{};
        tb376fc_pwr_poll_policy_init(&pol, 20000U, false);
        (void)tb376fc_pwr_poll_policy_note_usb(&pol, false);
        (void)tb376fc_pwr_poll_policy_set_s2idle(&pol, true);
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 20000U,
              "Custom 20s basePollMs stays 20000ms (>=15000ms) in unplugged S2Idle");
        tb376fc_pwr_poll_policy_init(&pol, 8000U, false);
        (void)tb376fc_pwr_poll_policy_note_usb(&pol, true);
        (void)tb376fc_pwr_poll_policy_set_s2idle(&pol, true);
        CHECK(tb376fc_pwr_poll_policy_next_interval_ms(&pol) == 8000U,
              "Custom 8s basePollMs stays 8000ms (>=5000ms) in plugged S2Idle");
    }
    return 0;
}

int testSuite9ChgCtrlVoteDeduplicationAndGlinkResync() {
    Tb376fcPwrBattmgrState bm{};
    tb376fc_pwr_battmgr_init(&bm);
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CAPACITY, 7800U) == TB376FC_PWR_OK, "cap");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_VOLT_NOW, 4180000U) == TB376FC_PWR_OK, "vnow");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_TEMP, 3200U) == TB376FC_PWR_OK, "temp 32C");
    CHECK(feedBcResp(&bm, TB376FC_PWR_OP_BC_BATT_STATUS_GET, TB376FC_PWR_BC_BATT_CHG_CTRL_LIM_MAX, 5000000U) == TB376FC_PWR_OK, "lim_max 5A");

    Tb376fcPwrTsensSample t45{};
    t45.valid = true;
    t45.maxDeciDegC = 450; // 45.0 C -> 2A FCC

    Tb376fcPwrFirewallPolicy pol{};
    tb376fc_pwr_firewall_policy_init_ro(&pol);
    pol.chgCtrlEnabled = true;

    Tb376fcPwrChgCtrlState ctrl{};
    tb376fc_pwr_chg_ctrl_init_ro(&ctrl);
    CHECK(tb376fc_pwr_chg_ctrl_configure(&ctrl, true, 80U) == TB376FC_PWR_OK, "Configure 80% (75-80%)");

    MockGlinkTxSink sink{};
    sink.forceFailAtIdx = -1;
    uint32_t sent = 0U;

    // 1. Initial sync sends exact 4 packets (EN=1, 0x0048 {80,5}, FCC=2A, MON=1), 0 deduped
    CHECK(!tb376fc_pwr_chg_ctrl_is_vote_applied(&ctrl, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 80U, 5U),
          "Before first sync, 0x0048 is not yet applied");
    CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t45, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
          "Initial chg-ctrl sync PASS");
    CHECK(sent == 4U && sink.count == 4U && ctrl.txDedupCount == 0U, "4 TX on initial sync, 0 deduped");
    CHECK(tb376fc_pwr_chg_ctrl_is_vote_applied(&ctrl, TB376FC_PWR_OP_BC_BATT_STATUS_SET,
                                               TB376FC_PWR_BC_BATT_CHG_CTRL_EN, 1U),
          "CHG_CTRL_EN=1 recorded as applied");
    CHECK(tb376fc_pwr_chg_ctrl_is_vote_applied(&ctrl, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 80U, 5U),
          "0x0048 {80,5} recorded as applied");
    CHECK(tb376fc_pwr_chg_ctrl_is_vote_applied(&ctrl, TB376FC_PWR_OP_BC_BATT_STATUS_SET,
                                               TB376FC_PWR_BC_BATT_CHG_CTRL_LIM, 2000000U),
          "FCC=2A recorded as applied");
    CHECK(tb376fc_pwr_chg_ctrl_is_vote_applied(&ctrl, TB376FC_PWR_OP_TN_OEM_STATUS_SET,
                                               TB376FC_PWR_TN_OEM_MONITOR_CMD, 1U),
          "MON=1 recorded as applied");
    CHECK(!tb376fc_pwr_chg_ctrl_is_vote_applied(&ctrl, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 85U, 5U),
          "Different 0x0048 target (85,5) is NOT applied");
    CHECK(!tb376fc_pwr_chg_ctrl_is_vote_applied(&ctrl, TB376FC_PWR_OP_BC_BATT_STATUS_SET,
                                                TB376FC_PWR_BC_BATT_CHG_CTRL_LIM, 1000000U),
          "Different FCC (1A) is NOT applied");
    CHECK(!tb376fc_pwr_chg_ctrl_is_vote_applied(&ctrl, TB376FC_PWR_OP_TN_OEM_STATUS_SET,
                                                TB376FC_PWR_TN_OEM_MONITOR_CMD, 0U),
          "Different MON (0) is NOT applied");

    // 2. Repeated identical (fcc, lim, mon) votes + redundant configure(80) -> ZERO GLINK TX!
    for (uint32_t i = 0U; i < 5U; ++i) {
        if (i == 2U) {
            CHECK(tb376fc_pwr_chg_ctrl_configure(&ctrl, true, 80U) == TB376FC_PWR_OK, "Redundant configure(80)");
        } else if (i == 3U) {
            CHECK(tb376fc_pwr_chg_ctrl_configure(&ctrl, true, 0U) == TB376FC_PWR_OK, "Redundant configure(0->80)");
        }
        CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t45, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
              "Steady identical execute ok");
        CHECK(sent == 0U && sink.count == 4U, "Identical (fcc, lim, mon) emits 0 GLINK TX");
    }
    CHECK(ctrl.txDedupCount == 15U, "5 identical runs x 3 votes (fcc, lim, mon) = 15 deduplicated votes");

    // 3. Only FCC changes (48C -> 1A): emits ONLY 1 TX (0x0031 LIM=1A), dedups lim & mon
    Tb376fcPwrTsensSample t48{};
    t48.valid = true;
    t48.maxDeciDegC = 480;
    CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t48, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
          "FCC-only change ok");
    CHECK(sent == 1U && sink.count == 5U &&
              sink.pkts[4].opcode == TB376FC_PWR_OP_BC_BATT_STATUS_SET &&
              sink.pkts[4].propId == TB376FC_PWR_BC_BATT_CHG_CTRL_LIM &&
              sink.pkts[4].value == 1000000U,
          "Only changed FCC=1A transmitted; lim & mon deduped");
    CHECK(ctrl.txDedupCount == 17U, "lim & mon deduped (+2)");

    // 4. Only MON changes (parked=true, then repeat parked=true, then parked=false)
    CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t48, true, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
          "MON=0 edge ok");
    CHECK(sent == 1U && sink.count == 6U &&
              sink.pkts[5].opcode == TB376FC_PWR_OP_TN_OEM_STATUS_SET &&
              sink.pkts[5].propId == TB376FC_PWR_TN_OEM_MONITOR_CMD &&
              sink.pkts[5].value == 0U,
          "Only MON=0 transmitted; fcc & lim deduped");
    CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t48, true, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK &&
              sent == 0U && sink.count == 6U,
          "Repeated parked emits 0 TX");
    CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t48, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK &&
              sent == 1U && sink.count == 7U && sink.pkts[6].value == 1U,
          "Wake edge emits ONLY MON=1");

    // 5. Partial IO failure on 0x0048 when changing lim (80% -> 85%): must NOT falsely mark applied, must retry!
    CHECK(tb376fc_pwr_chg_ctrl_configure(&ctrl, true, 85U) == TB376FC_PWR_OK, "Configure 85% (80-85%)");
    sink.forceFailAtIdx = 8; // idx 7 = EN=1 succeeds, idx 8 = 0x0048 {85,5} fails!
    CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t48, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_ERR_IO,
          "Partial 0x0048 failure returns ERR_IO");
    CHECK(sent == 1U && !ctrl.hasAppliedLimit && ctrl.txErrorCount == 1U,
          "Partial 0x0048 failure keeps hasAppliedLimit=false");
    sink.forceFailAtIdx = -1;
    CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t48, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
          "Retry after 0x0048 IO error succeeds");
    CHECK(sent == 2U && ctrl.hasAppliedLimit && ctrl.appliedEndThr == 85U && ctrl.appliedStartThr == 80U,
          "Retry sends EN=1 + 0x0048 {85,5} cleanly");
    CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t48, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK &&
              sent == 0U,
          "Steady state at 85% emits 0 TX");

    // 6. GLINK reset / reopen resync: reset_applied clears dedup cache so all 4 votes resync cleanly!
    const uint32_t countBeforeReset = sink.count;
    tb376fc_pwr_chg_ctrl_reset_applied(&ctrl);
    pol.currentStartThr = 0U;
    pol.currentEndThr = 0U;
    CHECK(!tb376fc_pwr_chg_ctrl_is_vote_applied(&ctrl, TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT, 85U, 5U) &&
              !tb376fc_pwr_chg_ctrl_is_vote_applied(&ctrl, TB376FC_PWR_OP_BC_BATT_STATUS_SET,
                                                   TB376FC_PWR_BC_BATT_CHG_CTRL_LIM, 1000000U) &&
              !tb376fc_pwr_chg_ctrl_is_vote_applied(&ctrl, TB376FC_PWR_OP_TN_OEM_STATUS_SET,
                                                   TB376FC_PWR_TN_OEM_MONITOR_CMD, 1U),
          "reset_applied invalidates all cached (fcc, lim, mon) votes");
    CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t48, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK,
          "Post-GLINK-reopen resync succeeds");
    CHECK(sent == 4U && sink.count == countBeforeReset + 4U,
          "GLINK reopen cleanly resyncs all 4 packets (EN=1, 0x0048 {85,5}, FCC=1A, MON=1)");
    CHECK(sink.pkts[countBeforeReset + 1U].opcode == TB376FC_PWR_OP_BC_SET_CHARGE_CTRL_LIMIT &&
              sink.pkts[countBeforeReset + 1U].propId == 85U &&
              sink.pkts[countBeforeReset + 1U].value == 5U,
          "Resynced 0x0048 carries exact {end=85, delta=5}");
    CHECK(tb376fc_pwr_chg_ctrl_execute(&ctrl, &pol, &bm, &t48, false, mockGlinkSend, &sink, &sent) == TB376FC_PWR_OK &&
              sent == 0U && sink.count == countBeforeReset + 4U,
          "Immediately after GLINK resync, identical votes emit 0 TX again");
    return 0;
}

int testSuite10BatteryHealthDataLifetimeAndAdapterEnrichment() {
    // 1. AdapterPowerTier pure-logic tiers (0=unplugged, 1=<=7W slow, 2=8..17W std, 3=18..29W PD, 4=>=30W fast PD)
    CHECK(tb376fc_pwr_adapter_power_tier(0U, false) == 0U, "Unplugged -> tier 0");
    CHECK(tb376fc_pwr_adapter_power_tier(45U, false) == 0U, "Disconnected ignores watts -> tier 0");
    CHECK(tb376fc_pwr_adapter_power_tier(0U, true) == 0U, "0W -> tier 0");
    CHECK(tb376fc_pwr_adapter_power_tier(3U, true) == 1U, "2.5W/3W SDP -> tier 1 (slow)");
    CHECK(tb376fc_pwr_adapter_power_tier(7U, true) == 1U, "7W -> tier 1 (slow)");
    CHECK(tb376fc_pwr_adapter_power_tier(10U, true) == 2U, "10W DCP -> tier 2 (standard)");
    CHECK(tb376fc_pwr_adapter_power_tier(15U, true) == 2U, "15W -> tier 2");
    CHECK(tb376fc_pwr_adapter_power_tier(18U, true) == 3U, "18W PD -> tier 3 (fast)");
    CHECK(tb376fc_pwr_adapter_power_tier(20U, true) == 3U, "20W PD -> tier 3 (fast)");
    CHECK(tb376fc_pwr_adapter_power_tier(30U, true) == 4U, "30W PD -> tier 4 (high-power)");
    CHECK(tb376fc_pwr_adapter_power_tier(45U, true) == 4U, "45W PD/PPS -> tier 4 (high-power)");

    // 2. LifetimeData session telemetry tracker across discharge -> charge -> peak temp/voltage/current + uptime
    Tb376fcPwrLifetimeState lt{};
    tb376fc_pwr_lifetime_init(&lt);
    CHECK(!lt.initialized && lt.tempSamples == 0U && lt.totalOperatingTimeMin == 0U, "Lifetime init zeroed");

    Tb376fcPwrResolvedStatus s1{};
    s1.hardwarePresent = true;
    s1.batteryInstalled = true;
    s1.designCapacityMah = 10200U;
    s1.appleRawMaxMah = 10130U;
    s1.appleRawCurrentMah = 8104U;
    s1.currentCapacityPct = 80U;
    s1.voltageMv = 4020U;
    s1.amperageMa = -1450;
    s1.temperatureValid = true;
    s1.temperatureCentiDegC = 2500; // 25.0 C -> 250 deci-C
    s1.cycleCount = 12U;
    s1.batteryHealthCode = TB376FC_PWR_BATT_HEALTH_GOOD;
    tb376fc_pwr_lifetime_update(&lt, &s1, 30000U); // +30s
    CHECK(lt.initialized && lt.hasTemp && lt.tempSamples == 1U, "Sample 1 recorded");
    CHECK(lt.minTempDeciDegC == 250 && lt.maxTempDeciDegC == 250 && lt.avgTempDeciDegC == 250, "Temp 25.0C deci-C");
    CHECK(lt.minPackVoltageMv == 4020U && lt.maxPackVoltageMv == 4020U, "Pack voltage min/max 4020 mV");
    CHECK(lt.maxChargeCurrentMa == 0U && lt.maxDischargeCurrentMa == -1450, "Discharge current tracked");
    CHECK(lt.cycleCountLastQmax == 12U && lt.totalOperatingTimeMin == 0U, "30s < 1 min -> 0 min");

    Tb376fcPwrResolvedStatus s2 = s1;
    s2.voltageMv = 4380U;
    s2.amperageMa = 5200; // Charging at 5.2A
    s2.temperatureCentiDegC = 3700; // 37.0 C -> 370 deci-C
    s2.cycleCount = 13U;
    s2.appleRawMaxMah = 10090U;
    tb376fc_pwr_lifetime_update(&lt, &s2, 90000U); // +90s => total 120s = 2 min
    CHECK(lt.tempSamples == 2U && lt.minTempDeciDegC == 250 && lt.maxTempDeciDegC == 370 && lt.avgTempDeciDegC == 310,
          "Lifetime temp min/max/avg = 250/370/310 deci-C");
    CHECK(lt.minPackVoltageMv == 4020U && lt.maxPackVoltageMv == 4380U, "Lifetime voltage range 4020..4380 mV");
    CHECK(lt.maxChargeCurrentMa == 5200U && lt.maxDischargeCurrentMa == -1450, "Lifetime max chg/dischg mA");
    CHECK(lt.minFccMah == 10090U && lt.maxFccMah == 10130U, "Lifetime FCC min/max 10090..10130 mAh");
    CHECK(lt.cycleCountLastQmax == 13U && lt.totalOperatingTimeMin == 2U, "CycleCountLastQmax=13, TotalOperatingTime=2m");

    // 3. Full BatteryData + LifetimeData + DesignCycleCount9C + BatteryHealthData + 45W PD AdapterDetails (UsbHvcMenu)
    Tb376fcPwrResolvedStatus pd45 = s2;
    pd45.externalConnected = true;
    pd45.externalChargeCapable = true;
    pd45.isCharging = true;
    pd45.fastCharge = true;
    pd45.adapterFamilyCode = TB376FC_PWR_IOPS_FAMILY_USBC_PD;
    pd45.adapterId = TB376FC_PWR_ADAPTER_ID_TB376FC;
    pd45.adapterWatts = 45U;
    pd45.adapterVoltageMv = 20000U;
    pd45.adapterCurrentMa = 2250U;
    snprintf(pd45.adapterDescription, sizeof(pd45.adapterDescription), "pd charger");

    Tb376fcPwrIopmPropertyModel m{};
    CHECK(tb376fc_pwr_build_iopm_model_ex(&pd45, &lt, &m) == TB376FC_PWR_OK, "45W PD extended IOPM model ok");
    CHECK(m.designCycleCount9C == 1000U, "DesignCycleCount9C == 1000");
    CHECK(m.batteryDataDesignCapacityMah == 10200U && m.batteryDataQmaxMah == 10090U, "BatteryData Design/Qmax");
    CHECK(m.batteryDataCycleCount == 13U && m.batteryDataCellVoltageMv == 4380U, "BatteryData CycleCount & 1S CellVoltage");
    CHECK(m.batteryDataManufactureDate == TB376FC_PWR_PACK_MFG_DATE_SBS && m.batteryDataDateOfFirstUse == 0U,
          "BatteryData ManufactureDate SBS & honest DateOfFirstUse=0");
    CHECK(m.batteryDataChemId == TB376FC_PWR_PACK_CHEM_ID && strcmp(m.batterySerial, "TB376FC-BAT0") == 0,
          "BatteryData ChemID & Serial");
    CHECK(m.batteryHealthMaxCapacityPct == 99U && m.batteryHealthServiceOption == 0U && m.batteryHealthServiceFlags == 0U,
          "BatteryHealthMaxCapacity == 99% (10090/10200)");
    CHECK(m.lifetime.totalOperatingTimeMin == 2U && m.lifetime.maxTempDeciDegC == 370 && m.lifetime.cycleCountLastQmax == 13U,
          "LifetimeData carried into IOPM model");

    // Enriched 45W PD AdapterDetails: Name, Manufacturer, SerialString, AdapterPowerTier=4, 4-PDO UsbHvcMenu @ idx 3
    CHECK(strcmp(m.adapterName, "USB-C PD 45W Adapter") == 0, "45W PD Adapter Name");
    CHECK(strcmp(m.adapterManufacturer, "USB-C PD") == 0, "45W PD Adapter Manufacturer");
    CHECK(strcmp(m.adapterSerial, "TB376FC-USB") == 0, "45W PD Adapter SerialString");
    CHECK(m.adapterPowerTier == 4U, "45W PD AdapterPowerTier == 4");
    CHECK(m.usbHvcCount == 4U && m.usbHvcIndex == 3, "45W 20V PD UsbHvcMenu has 4 PDOs, active idx=3");
    CHECK(m.usbHvcMenu[0].index == 0U && m.usbHvcMenu[0].maxVoltageMv == 5000U && m.usbHvcMenu[0].maxCurrentMa == 2250U,
          "PDO[0] 5V");
    CHECK(m.usbHvcMenu[1].index == 1U && m.usbHvcMenu[1].maxVoltageMv == 9000U && m.usbHvcMenu[1].maxCurrentMa == 3000U,
          "PDO[1] 9V");
    CHECK(m.usbHvcMenu[2].index == 2U && m.usbHvcMenu[2].maxVoltageMv == 15000U && m.usbHvcMenu[2].maxCurrentMa == 3000U,
          "PDO[2] 15V");
    CHECK(m.usbHvcMenu[3].index == 3U && m.usbHvcMenu[3].maxVoltageMv == 20000U && m.usbHvcMenu[3].maxCurrentMa == 2250U,
          "PDO[3] 20V 2250mA");

    // 4. 20W 9V PD AdapterDetails: Name, Tier=3, 2-PDO UsbHvcMenu @ idx 1
    Tb376fcPwrResolvedStatus pd20 = pd45;
    pd20.adapterWatts = 20U;
    pd20.adapterVoltageMv = 9000U;
    pd20.adapterCurrentMa = 2222U;
    CHECK(tb376fc_pwr_build_iopm_model(&pd20, &m) == TB376FC_PWR_OK, "20W PD model ok (synthesizes 1-sample lifetime)");
    CHECK(strcmp(m.adapterName, "USB-C PD 20W Adapter") == 0 && m.adapterPowerTier == 3U, "20W PD Name & Tier 3");
    CHECK(m.usbHvcCount == 2U && m.usbHvcIndex == 1 && m.usbHvcMenu[1].maxVoltageMv == 9000U, "20W 9V 2-PDO menu");
    CHECK(m.lifetime.initialized && m.lifetime.tempSamples == 1U && m.lifetime.maxTempDeciDegC == 370,
          "Null lifetime synthesizes 1-sample snapshot");

    // 5. 5V USB Host (2.5W): Name="USB Host Port", Manufacturer="USB Host", Tier=1, 1-PDO menu @ idx 0
    Tb376fcPwrResolvedStatus host5 = s1;
    host5.externalConnected = true;
    host5.externalChargeCapable = true;
    host5.adapterFamilyCode = TB376FC_PWR_IOPS_FAMILY_USB_HOST;
    host5.adapterWatts = 3U;
    host5.adapterVoltageMv = 5000U;
    host5.adapterCurrentMa = 500U;
    CHECK(tb376fc_pwr_build_iopm_model_ex(&host5, &lt, &m) == TB376FC_PWR_OK, "5V USB host model ok");
    CHECK(strcmp(m.adapterName, "USB Host Port") == 0 && strcmp(m.adapterManufacturer, "USB Host") == 0,
          "USB Host Name & Manufacturer");
    CHECK(m.adapterPowerTier == 1U && m.usbHvcCount == 1U && m.usbHvcIndex == 0 &&
              m.usbHvcMenu[0].maxVoltageMv == 5000U && m.usbHvcMenu[0].maxCurrentMa == 500U,
          "USB Host Tier 1 & 1-PDO 5V/500mA");

    // 6. Unplugged cleanup: AdapterPowerTier=0, UsbHvcCount=0, UsbHvcIndex=-1, BatteryData still intact!
    CHECK(tb376fc_pwr_build_iopm_model_ex(&s1, &lt, &m) == TB376FC_PWR_OK, "Unplugged model ok");
    CHECK(!m.hasAdapterDetails && m.adapterPowerTier == 0U && m.usbHvcCount == 0U && m.usbHvcIndex == -1,
          "Unplugged clears AdapterDetails & HVC menu");
    CHECK(m.designCycleCount9C == 1000U && m.batteryDataDesignCapacityMah == 10200U && m.lifetime.initialized,
          "Unplugged retains BatteryData, LifetimeData, DesignCycleCount9C");

    // 7. GLINK 40ms drain early-stop policy (eliminates 0W/1W initial adapter blip)
    CHECK(!tb376fc_pwr_glink_drain_can_stop_early(1U, 36U, 10U, 0U, true, false, false),
          "Cycle 1 keeps draining full 40ms after 10 batt props so kFastUsbProps arrive");
    CHECK(!tb376fc_pwr_glink_drain_can_stop_early(1U, 36U, 18U, 0U, false, false, false),
          "Cycle 1 keeps draining full 40ms even when unplugged until all replies arrive");
    CHECK(tb376fc_pwr_glink_drain_can_stop_early(1U, 36U, 36U, 4U, true, true, true),
          "Cycle 1 still exits immediately once gotOk >= sentCnt");
    CHECK(!tb376fc_pwr_glink_drain_can_stop_early(2U, 20U, 10U, 0U, true, false, true),
          "Cycle >=2 with usbOnline keeps draining until USB_VOLT_NOW arrives");
    CHECK(!tb376fc_pwr_glink_drain_can_stop_early(2U, 20U, 10U, 0U, true, true, false),
          "Cycle >=2 with usbOnline keeps draining until USB_CURR_MAX/ICL arrives");
    CHECK(tb376fc_pwr_glink_drain_can_stop_early(2U, 20U, 10U, 0U, true, true, true),
          "Cycle >=2 exits early once USB props populated and slice is idle");
    CHECK(tb376fc_pwr_glink_drain_can_stop_early(2U, 20U, 10U, 0U, false, false, false),
          "Cycle >=2 unplugged S2Idle keeps fast early break at gotOk >= 8");
    CHECK(!tb376fc_pwr_glink_drain_can_stop_early(2U, 20U, 10U, 2U, true, true, true),
          "Never exits early while current slice is still receiving replies");
    CHECK(!tb376fc_pwr_glink_drain_can_stop_early(2U, 20U, 7U, 0U, false, false, false),
          "Never exits early before gotOk >= 8");
    return 0;
}

int testSuite11StandbyRingSubsysFlagsAndFields() {
    // 1. Unhooked fallback matches legacy PWR1 behavior (awake & sleep)
    Tb376fcStandbySample s;
    Tb376fcStandbySubsysSnap snap;
    tb376fc_ring_zero_volatile(&s, sizeof(s));
    tb376fc_ring_zero_volatile(&snap, sizeof(snap));
    tb376fc_standby_apply_subsys(&s, &snap, 1U, 0U, 4U);
    CHECK(s.flags == (TB376FC_RING_FLAG_USB_ONLINE | TB376FC_RING_FLAG_PANEL_ON),
          "Fallback awake sets USB_ONLINE | PANEL_ON");
    CHECK(s.dfps_hz == 120U && s.gpu_opp == 0U && s.cpu_tier == 0U &&
              s.s2idle_state == 0U && s.s2park == 0U && s.a1_tier == 4U && s.irq_delta_wakes == 0U,
          "Fallback awake fields match legacy defaults");

    tb376fc_ring_zero_volatile(&s, sizeof(s));
    tb376fc_standby_apply_subsys(&s, &snap, 0U, 1U, 4U);
    CHECK(s.flags == 0U, "Fallback unplugged sleep leaves USB_ONLINE and PANEL_ON cleared");
    CHECK(s.dfps_hz == 0U && s.cpu_tier == 0xffU && s.s2idle_state == 4U && s.s2park == 1U,
          "Fallback sleep fields match legacy defaults");

    // 2. Live unplugged S2Idle snapshot populates all subsystem flags + fields + round-trip CRC-32
    tb376fc_ring_zero_volatile(&snap, sizeof(snap));
    snap.has_panel_powered = 1U;
    snap.panel_powered = 0U;
    snap.has_dcs_asleep = 1U;
    snap.dcs_asleep = 1U;
    snap.dsi_ulps = 1U;
    snap.has_dfps_hz = 1U;
    snap.dfps_hz = 120U;
    snap.gpu_slumber = 1U;
    snap.gpu_opp = 7U;  // must be forced to 0 while gpu_slumber=1
    snap.wifi_ps = 1U;
    snap.has_vpu_state = 1U;
    snap.vpu_fw_booted = 0U;
    snap.has_psci_idle = 1U;
    snap.psci_idle_active = 1U;
    snap.psci_wake_delta = 42U;
    snap.usb_suspended = 1U;
    snap.has_s2idle_state = 1U;
    snap.s2idle_state = 3U;  // QUIESCED
    snap.has_epss_row0 = 1U;
    snap.epss_row0_active = 1U;

    tb376fc_ring_zero_volatile(&s, sizeof(s));
    s.cntvct_ticks = TB376FC_PWR_RING_DEFAULT_TICK_HZ * 100ULL;
    s.ibat_ma = -145;
    s.vbat_mv = 4150U;
    s.soc_centipct = 8100U;
    s.usb_vbus_mv = 15U;
    tb376fc_standby_apply_subsys(&s, &snap, 0U, 1U, 4U);
    const uint16_t expectSleepFlags = static_cast<uint16_t>(
        TB376FC_RING_FLAG_DSI_ULPS |
        TB376FC_RING_FLAG_GPU_SLUMBER |
        TB376FC_RING_FLAG_WIFI_PS |
        TB376FC_RING_FLAG_VPU_OFF |
        TB376FC_RING_FLAG_PSCI_IDLE |
        TB376FC_RING_FLAG_USB_SUSPENDED);
    CHECK(s.flags == expectSleepFlags, "Full sleep snapshot sets all 6 subsystem standby flags");
    CHECK(s.dfps_hz == 0U && s.gpu_opp == 0U && s.cpu_tier == 0xffU &&
              s.s2idle_state == 3U && s.s2park == 1U && s.irq_delta_wakes == 42U,
          "Full sleep snapshot clears dfps/gpu_opp and records QUIESCED/Row0/PSCI wakes");

    uint8_t wire[TB376FC_PWR_RING_SAMPLE_BYTES];
    Tb376fcStandbySample dec;
    tb376fc_standby_sample_finalize(&s);
    tb376fc_standby_sample_encode(&s, wire);
    tb376fc_standby_sample_decode(wire, &dec);
    CHECK(tb376fc_standby_sample_verify(&dec), "Encoded subsystem telemetry sample CRC-32 passes");
    CHECK(dec.flags == (expectSleepFlags | TB376FC_RING_FLAG_VALID) &&
              dec.irq_delta_wakes == 42U && dec.s2idle_state == 3U && dec.s2park == 1U,
          "Decoded subsystem telemetry fields survive wire round-trip intact");

    // 3. Live awake snapshot with 60 Hz ProMotion, GPU OPP11, VPU booted, WAKING=4 -> s2park=0
    tb376fc_ring_zero_volatile(&snap, sizeof(snap));
    snap.has_panel_powered = 1U;
    snap.panel_powered = 1U;
    snap.has_dcs_asleep = 1U;
    snap.dcs_asleep = 0U;
    snap.dsi_ulps = 0U;
    snap.has_dfps_hz = 1U;
    snap.dfps_hz = 60U;
    snap.gpu_slumber = 0U;
    snap.gpu_opp = 11U;
    snap.wifi_ps = 0U;
    snap.has_vpu_state = 1U;
    snap.vpu_fw_booted = 1U;
    snap.has_psci_idle = 1U;
    snap.psci_idle_active = 0U;
    snap.psci_wake_delta = 0U;
    snap.usb_suspended = 0U;
    snap.has_s2idle_state = 1U;
    snap.s2idle_state = 4U;  // WAKING
    snap.has_epss_row0 = 1U;
    snap.epss_row0_active = 0U;

    tb376fc_ring_zero_volatile(&s, sizeof(s));
    tb376fc_standby_apply_subsys(&s, &snap, 1U, 0U, 4U);
    CHECK(s.flags == (TB376FC_RING_FLAG_USB_ONLINE | TB376FC_RING_FLAG_PANEL_ON),
          "Awake snapshot sets only USB_ONLINE | PANEL_ON when subsystems are active");
    CHECK(s.dfps_hz == 60U && s.gpu_opp == 11U && s.cpu_tier == 0U &&
              s.s2idle_state == 4U && s.s2park == 0U && s.irq_delta_wakes == 0U,
          "Awake snapshot preserves live 60Hz ProMotion, OPP11, and WAKING s2park=0");

    // 4. DCS sleep overrides panel_powered=1 and forces PANEL_ON=0 + dfps_hz=0
    snap.dcs_asleep = 1U;
    snap.s2idle_state = 2U;  // DISPLAY_BLANKED
    snap.psci_wake_delta = 0xffffU;
    tb376fc_ring_zero_volatile(&s, sizeof(s));
    tb376fc_standby_apply_subsys(&s, &snap, 0U, 0U, 4U);
    CHECK((s.flags & TB376FC_RING_FLAG_PANEL_ON) == 0U && s.dfps_hz == 0U &&
              s.s2park == 1U && s.irq_delta_wakes == 0xffffU,
          "DCS sleep clears PANEL_ON/dfps_hz, sets s2park=1 for DISPLAY_BLANKED, preserves 0xffff wakes");
    return 0;
}

int testSuite12StandbyTierBootArgResolver() {
    CHECK(tb376fc_pwr_resolve_standby_tier(false, 4U, false, 4U) == 0U, "Neither key present -> tier 0");
    CHECK(tb376fc_pwr_resolve_standby_tier(false, 0U, true, 4U) == 4U, "tb376fc-a1-tier=4 fallback resolves tier 4");
    CHECK(tb376fc_pwr_resolve_standby_tier(false, 0U, true, 0U) == 0U, "tb376fc-a1-tier=0 resolves tier 0");
    CHECK(tb376fc_pwr_resolve_standby_tier(false, 0U, true, 31U) == 3U, "tb376fc-a1-tier=31 normalizes to tier 3");
    CHECK(tb376fc_pwr_resolve_standby_tier(false, 0U, true, 32U) == 3U, "tb376fc-a1-tier=32 normalizes to tier 3");
    CHECK(tb376fc_pwr_resolve_standby_tier(false, 0U, true, 9U) == 4U, "tb376fc-a1-tier=9 clamps to tier 4");
    CHECK(tb376fc_pwr_resolve_standby_tier(true, 3U, false, 0U) == 3U, "tb376fc-standby-tier=3 resolves tier 3");
    CHECK(tb376fc_pwr_resolve_standby_tier(true, 0U, true, 4U) == 0U,
          "Explicit tb376fc-standby-tier=0 overrides tb376fc-a1-tier=4");
    CHECK(tb376fc_pwr_resolve_standby_tier(true, 2U, true, 4U) == 2U,
          "Explicit tb376fc-standby-tier=2 takes precedence over tb376fc-a1-tier=4");
    return 0;
}

int testSuite13StandbyRingLockAndSequencePublish() {
    // 1. Standby ring push/pull/reset/active/wake round-trip under lock helper
    tb376fc_pwr_ring_reset();
    tb376fc_pwr_ring_set_active(1U);
    tb376fc_pwr_ring_note_wake(TB376FC_WAKE_REASON_USB_PLUGIN);

    Tb376fcStandbySample s;
    tb376fc_ring_zero_volatile(&s, sizeof(s));
    s.cntvct_ticks = TB376FC_PWR_RING_DEFAULT_TICK_HZ * 50ULL;
    s.ibat_ma = -95;
    s.vbat_mv = 4120U;
    s.soc_centipct = 7800U;
    tb376fc_pwr_ring_push_sample(&s);

    uint8_t out[TB376FC_PWR_RING_HEADER_BYTES + 4U * TB376FC_PWR_RING_SAMPLE_BYTES];
    const uint32_t got = tb376fc_pwr_ring_pull(out, sizeof(out));
    CHECK(got == TB376FC_PWR_RING_HEADER_BYTES + TB376FC_PWR_RING_SAMPLE_BYTES,
          "Standby ring pull returns header + 1 sample after push");

    Tb376fcStandbyRingHeader hdr{};
    CHECK(tb376fc_standby_ring_verify_blob(out, got, &hdr),
          "Pulled 1-sample standby ring blob CRC-32 passes");
    Tb376fcStandbySample dec;
    tb376fc_standby_sample_decode(out + TB376FC_PWR_RING_HEADER_BYTES, &dec);
    CHECK(tb376fc_standby_sample_verify(&dec), "Pulled standby sample CRC-32 passes");
    CHECK((dec.flags & TB376FC_RING_FLAG_RING_ACTIVE) != 0U, "RING_ACTIVE flag latched under lock");
    CHECK((dec.flags & TB376FC_RING_FLAG_WAKE_EDGE) != 0U &&
              dec.wake_reason == TB376FC_WAKE_REASON_USB_PLUGIN,
          "WAKE_EDGE and USB_PLUGIN reason preserved across lock");

    // 2. Second sample clears one-shot wake edge cleanly
    tb376fc_pwr_ring_set_active(0U);
    tb376fc_ring_zero_volatile(&s, sizeof(s));
    s.cntvct_ticks = TB376FC_PWR_RING_DEFAULT_TICK_HZ * 60ULL;
    s.ibat_ma = 420;
    s.vbat_mv = 4180U;
    s.soc_centipct = 7900U;
    tb376fc_pwr_ring_push_sample(&s);
    const uint32_t got2 = tb376fc_pwr_ring_pull(out, sizeof(out));
    CHECK(got2 == TB376FC_PWR_RING_HEADER_BYTES + 2U * TB376FC_PWR_RING_SAMPLE_BYTES,
          "Second push appends second sample cleanly");
    CHECK(tb376fc_standby_ring_verify_blob(out, got2, &hdr),
          "Pulled 2-sample standby ring blob CRC-32 passes");
    tb376fc_standby_sample_decode(
        out + TB376FC_PWR_RING_HEADER_BYTES + TB376FC_PWR_RING_SAMPLE_BYTES, &dec);
    CHECK(tb376fc_standby_sample_verify(&dec), "Second sample CRC-32 passes");
    CHECK((dec.flags & (TB376FC_RING_FLAG_RING_ACTIVE | TB376FC_RING_FLAG_WAKE_EDGE)) == 0U,
          "One-shot wake edge and inactive state cleared on second sample");

    tb376fc_pwr_ring_reset();
    CHECK(tb376fc_pwr_ring_pull(out, sizeof(out)) == 0U,
          "Ring reset clears all stored samples cleanly");
    return 0;
}

int testSuite14IopmPublishCoalescing() {
    Tb376fcPwrPublishState ps;
    tb376fc_pwr_publish_state_init(&ps);

    Tb376fcPwrResolvedStatus st{};
    st.source = TB376FC_PWR_SRC_ADSP_BATTMGR;
    st.hardwarePresent = true;
    st.batteryInstalled = true;
    st.externalConnected = true;
    st.externalChargeCapable = true;
    st.isCharging = true;
    st.fullyCharged = false;
    st.atWarnLevel = false;
    st.atCriticalLevel = false;
    st.temperatureValid = true;
    st.temperatureCentiDegC = 3100;
    st.fastCharge = false;
    st.chargeLimitValid = true;
    st.chargeLimitEn = 0U;
    st.chargeLimitStartPct = 70U;
    st.chargeLimitEndPct = 80U;
    st.currentCapacityPct = 79U;
    st.voltageMv = 4180U;
    st.amperageMa = 1200;
    st.batteryHealthCode = TB376FC_PWR_BATT_HEALTH_GOOD;
    st.adapterWatts = 15U;
    st.adapterId = 1U;
    st.adapterFamilyCode = 0x200;
    st.notChargingReason = 0U;
    st.slowChargingReason = 0U;

    // 1. Initial publish & NULL guard always fire
    CHECK(tb376fc_pwr_should_publish_iopm(nullptr, &st, 1000ULL, false),
          "NULL publish state fails open to publish");
    CHECK(tb376fc_pwr_should_publish_iopm(&ps, nullptr, 1000ULL, false),
          "NULL resolved status fails open to publish");
    CHECK(tb376fc_pwr_should_publish_iopm(&ps, &st, 1000ULL, false),
          "Initial snapshot always publishes to IOPMPowerSource");
    tb376fc_pwr_publish_state_commit(&ps, &st, 1000ULL);
    CHECK(ps.publishCount == 1U, "Publish count increments on commit");

    // 2. Steady-state 2s polls with noisy mV/mA and sub-1C temp jitter MUST coalesce (<30s awake)
    for (uint64_t t = 3000ULL; t <= 29000ULL; t += 2000ULL) {
        st.voltageMv = 4170U + static_cast<uint32_t>((t / 2000ULL) % 15ULL);
        st.amperageMa = 1150 + static_cast<int32_t>((t / 2000ULL) % 100ULL);
        st.temperatureCentiDegC = 3100 + static_cast<int32_t>((t / 2000ULL) % 90ULL); // < 1.0 degC
        CHECK(!tb376fc_pwr_should_publish_iopm(&ps, &st, t, false),
              "Noisy mV/mA/sub-1C steady poll coalesces within 30s awake window");
    }

    // 3. 30s awake heartbeat fires cleanly
    CHECK(tb376fc_pwr_should_publish_iopm(&ps, &st, 31000ULL, false),
          "30s awake heartbeat triggers IOPMPowerSource publish");
    tb376fc_pwr_publish_state_commit(&ps, &st, 31000ULL);

    // 4. S2Idle parked uses 60s heartbeat (coalesces at +30s, fires at +60s)
    CHECK(!tb376fc_pwr_should_publish_iopm(&ps, &st, 61000ULL, true),
          "S2Idle parked coalesces at +30s (< 60s heartbeat)");
    CHECK(!tb376fc_pwr_should_publish_iopm(&ps, &st, 90999ULL, true),
          "S2Idle parked coalesces at +59.999s");
    CHECK(tb376fc_pwr_should_publish_iopm(&ps, &st, 91000ULL, true),
          "S2Idle parked fires at +60s heartbeat");
    tb376fc_pwr_publish_state_commit(&ps, &st, 91000ULL);

    // 5. Immediate publish (<2s) on every user-visible or power-state transition
    {
        auto sSoc = st; sSoc.currentCapacityPct = 78U;
        CHECK(tb376fc_pwr_should_publish_iopm(&ps, &sSoc, 92000ULL, false),
              "SoC 1% change publishes immediately");
    }
    {
        auto sUsb = st; sUsb.externalConnected = false; sUsb.isCharging = false;
        CHECK(tb376fc_pwr_should_publish_iopm(&ps, &sUsb, 92000ULL, true),
              "USB unplug publishes immediately even in S2Idle");
    }
    {
        auto sAdap = st; sAdap.adapterWatts = 45U; sAdap.fastCharge = true;
        CHECK(tb376fc_pwr_should_publish_iopm(&ps, &sAdap, 92000ULL, false),
              "Adapter wattage / fastCharge upgrade publishes immediately");
    }
    {
        auto sSrc = st; sSrc.source = TB376FC_PWR_SRC_SPMI_RO;
        CHECK(tb376fc_pwr_should_publish_iopm(&ps, &sSrc, 92000ULL, false),
              "Telemetry source change publishes immediately");
    }
    {
        auto sWarn = st; sWarn.atWarnLevel = true;
        CHECK(tb376fc_pwr_should_publish_iopm(&ps, &sWarn, 92000ULL, false),
              "Low-battery warn transition publishes immediately");
    }
    {
        auto sCrit = st; sCrit.atCriticalLevel = true;
        CHECK(tb376fc_pwr_should_publish_iopm(&ps, &sCrit, 92000ULL, false),
              "Critical-battery transition publishes immediately");
    }
    {
        auto sHealth = st; sHealth.batteryHealthCode = TB376FC_PWR_BATT_HEALTH_OVERHEAT;
        CHECK(tb376fc_pwr_should_publish_iopm(&ps, &sHealth, 92000ULL, false),
              "Battery health change publishes immediately");
    }
    {
        auto sLim = st; sLim.chargeLimitEn = 1U;
        CHECK(tb376fc_pwr_should_publish_iopm(&ps, &sLim, 92000ULL, false),
              "Charge-limit enable change publishes immediately");
    }
    {
        auto sNcr = st; sNcr.notChargingReason = 0x20U;
        CHECK(tb376fc_pwr_should_publish_iopm(&ps, &sNcr, 92000ULL, false),
              "NotChargingReason change publishes immediately");
    }
    {
        auto sTemp = st; sTemp.temperatureCentiDegC = st.temperatureCentiDegC + 100;
        CHECK(tb376fc_pwr_should_publish_iopm(&ps, &sTemp, 92000ULL, false),
              ">=1.0 degC battery temperature delta publishes immediately");
    }
    {
        auto sTempDn = st; sTempDn.temperatureCentiDegC = st.temperatureCentiDegC - 100;
        CHECK(tb376fc_pwr_should_publish_iopm(&ps, &sTempDn, 92000ULL, false),
              "<=-1.0 degC battery temperature delta publishes immediately");
    }
    // 6. Monotonic clock wrap / backward step fails open to publish
    CHECK(tb376fc_pwr_should_publish_iopm(&ps, &st, 50000ULL, false),
          "Clock wrap/backward step fails open to publish");
    return 0;
}

}  // namespace

int main() {
    if (testSuite1PositiveAllowlistPhysAndSpmiRo() != 0) return 1;
    if (testSuite2SpmiTsensSagSentinel() != 0) return 1;
    if (testSuite3FirewallStrictRejectionAndBounds() != 0) return 1;
    if (testSuite4ExtendedWireAndNotifyDecode() != 0) return 1;
    if (testSuite5AdapterDetailsAndUnplugCleanup() != 0) return 1;
    if (testSuite6StandbyRingWrapCrcAndTruncation() != 0) return 1;
    if (testSuite7Phase2OptInChgCtrlAndZeroTxRo() != 0) return 1;
    if (testSuite8S2IdleUnpluggedGlinkBackoffAndUsbEdge() != 0) return 1;
    if (testSuite9ChgCtrlVoteDeduplicationAndGlinkResync() != 0) return 1;
    if (testSuite10BatteryHealthDataLifetimeAndAdapterEnrichment() != 0) return 1;
    if (testSuite11StandbyRingSubsysFlagsAndFields() != 0) return 1;
    if (testSuite12StandbyTierBootArgResolver() != 0) return 1;
    if (testSuite13StandbyRingLockAndSequencePublish() != 0) return 1;
    if (testSuite14IopmPublishCoalescing() != 0) return 1;
    printf("PASS [test_smart_battery]: 14/14 suites (%u assertions) PASS — RO allowlist, SPMI/QBG parity, "
           "GLINK firewall (0x0036/0x004a/TN_SHIPMODE/0x0033), Phase 2 opt-in 0x0031/0x0048/0x0061 + (fcc,lim,mon) dedup & GLINK resync, "
           "unplugged S2Idle >=10s backoff & instant wake/USB-edge reset, 45W PD/PPS USB_REAL_TYPE(11) AdapterDetails/UsbHvcMenu/PowerTier, "
           "BATT-01 BatteryData/LifetimeData/DesignCycleCount9C/BatteryHealthData, 24 KiB PWR1 ring + subsystem telemetry, "
           "and standby-tier/a1-tier boot-arg fallback verified under ASan+UBSan!\n",
           static_cast<unsigned>(gChecksPassed));
    return 0;
}
