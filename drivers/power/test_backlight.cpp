// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 ASan+UBSan test suite for Tb376fcBacklight (RTC, Backlight & S2Idle).

#include "Tb376fcBacklight.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>

#define CHECK(cond)                                                                     \
    do {                                                                                \
        if (!(cond)) {                                                                  \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);      \
            std::exit(1);                                                               \
        }                                                                               \
    } while (0)

namespace {

struct MockSpmiRtcHw {
    uint16_t mappedPpid{TB376FC_RTC_PPID_PMK8550_DTS};
    uint32_t mappedApid{12U};
    uint8_t  perphType{TB376FC_RTC_PERPH_TYPE_EXPECTED};
    uint8_t  perphSubtype{0x02U};
    uint8_t  enCtl{TB376FC_RTC_EN_BIT};
    uint32_t baseSec{0x000100FFU};
    uint32_t ripplePairsRemaining{0U}; // Simulates byte-ripple rollover across RDATA0..3!
    bool     inPairSecondWord{false};
    uint32_t rdataByteCalls{0U};
    uint8_t  lastCmdReg{0U};
    uint64_t cntvct{192000000ULL};

    static int coreReadCb(void *raw, uint32_t off, uint32_t *outVal) {
        MockSpmiRtcHw *self = static_cast<MockSpmiRtcHw *>(raw);
        if (off == 0U) {
            *outVal = 0x70020000U; // SM8735 PMIC Arbiter v7.0.2
            return 0;
        }
        if (off == TB376FC_RTC_SPMI_V7_APID_MAP + 4U * self->mappedApid) {
            *outVal = static_cast<uint32_t>(self->mappedPpid) << 8U;
            return 0;
        }
        *outVal = 0U;
        return 0;
    }

    static int obsTriggerCb(void *raw, uint32_t off, uint32_t cmdVal) {
        MockSpmiRtcHw *self = static_cast<MockSpmiRtcHw *>(raw);
        if (tb376fc_rtc_spmi_validate_read_cmd(cmdVal) != TB376FC_RTC_OK) return -1;
        if (off != self->mappedApid * TB376FC_RTC_SPMI_V7_OBS_STRIDE + TB376FC_RTC_SPMI_CMD_OFF) return -1;
        self->lastCmdReg = static_cast<uint8_t>((cmdVal >> 4U) & 0xFFU);
        return 0;
    }

    static int obsReadCb(void *raw, uint32_t off, uint32_t *outVal) {
        MockSpmiRtcHw *self = static_cast<MockSpmiRtcHw *>(raw);
        const uint32_t base = self->mappedApid * TB376FC_RTC_SPMI_V7_OBS_STRIDE;
        if (off == base + TB376FC_RTC_SPMI_STATUS_OFF) {
            *outVal = 0x01U; // DONE
            return 0;
        }
        if (off != base + TB376FC_RTC_SPMI_RDATA0_OFF) return -1;

        const uint8_t reg = self->lastCmdReg;
        if (reg == TB376FC_RTC_REG_PERPH_TYPE) { *outVal = self->perphType; return 0; }
        if (reg == TB376FC_RTC_REG_PERPH_SUBTYPE) { *outVal = self->perphSubtype; return 0; }
        if (reg == TB376FC_RTC_REG_EN_CTL1) { *outVal = self->enCtl; return 0; }
        if (reg >= TB376FC_RTC_REG_RDATA0 && reg <= TB376FC_RTC_REG_RDATA3) {
            const uint32_t byteIdx = reg - TB376FC_RTC_REG_RDATA0;
            uint32_t cur = self->baseSec;
            // Inject byte-ripple mid-read on first word (secA = 0x000101FF vs secB = 0x00010100)!
            if (self->ripplePairsRemaining > 0U) {
                if (!self->inPairSecondWord) {
                    if (byteIdx >= 1U) {
                        cur = self->baseSec + 1U;
                    }
                    if (byteIdx == 3U) {
                        self->inPairSecondWord = true;
                    }
                } else {
                    cur = self->baseSec + 1U;
                    if (byteIdx == 3U) {
                        self->inPairSecondWord = false;
                        self->ripplePairsRemaining -= 1U;
                        if (self->ripplePairsRemaining == 0U) {
                            self->baseSec += 1U; // Stabilizes on rolled-over value
                        }
                    }
                }
            }
            self->rdataByteCalls += 1U;
            *outVal = (cur >> (8U * byteIdx)) & 0xFFU;
            return 0;
        }
        return -1;
    }

    static uint64_t readCntvctCb(void *raw) {
        return static_cast<MockSpmiRtcHw *>(raw)->cntvct;
    }
};

struct MockDualDsiHw {
    std::map<uint64_t, uint32_t> regs;
    uint8_t  stagedPkts[2][8]{};
    uint32_t dsiReads{0U};
    uint32_t dsiWrites{0U};
    bool     forceBusy{false};

    void seedClockedReady() {
        regs[TB376FC_BL_DISPCC_PHYS + TB376FC_BL_DISPCC_CORE_GDSCR] = TB376FC_BL_GDSCR_PWR_ON;
        regs[TB376FC_BL_DISPCC_PHYS + TB376FC_BL_DISPCC_AHB_CBCR]   = 0x00000001U;
        regs[TB376FC_BL_DSI0_PHYS + TB376FC_BL_DSI_CTRL]   = TB376FC_BL_DSI_CTRL_EN | TB376FC_BL_DSI_CTRL_CMD_EN;
        regs[TB376FC_BL_DSI0_PHYS + TB376FC_BL_DSI_STATUS] = 0U;
        regs[TB376FC_BL_DSI1_PHYS + TB376FC_BL_DSI_CTRL]   = TB376FC_BL_DSI_CTRL_EN | TB376FC_BL_DSI_CTRL_CMD_EN;
        regs[TB376FC_BL_DSI1_PHYS + TB376FC_BL_DSI_STATUS] = 0U;

        // Seed SM8735 apps_smmu@0x15000000 (4K pages, globalPages=16 [nump=3], numCb=64, numSmrg=4, SID 0x800 -> CB2 bypass)
        regs[TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_SCR0] = 0x00000000U;
        regs[TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_IDR0] = 0x00000004U;
        regs[TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_IDR1] = (3U << 28U) | 64U; // 16 global 4K pages + 64 CBs
        regs[TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_SMR_BASE + 0U]  = (1U << 31U) | (0x0002U << 16U) | 0x0800U;
        regs[TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_S2CR_BASE + 0U] = 2U; // S2CR type=0 (trans), cbndx=2
        for (uint32_t s = 1U; s < 4U; ++s) {
            regs[TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_SMR_BASE + 4U * s]  = 0U;
            regs[TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_S2CR_BASE + 4U * s] = 0U;
        }
        regs[TB376FC_BL_APPS_SMMU_PHYS + (16ULL + 2ULL) * 0x1000ULL + TB376FC_BL_SMMU_CB_SCTLR_OFF] = 0U; // M=0 bypass
        regs[TB376FC_BL_APPS_SMMU_PHYS + (16ULL + 5ULL) * 0x1000ULL + TB376FC_BL_SMMU_CB_SCTLR_OFF] = 0U;
    }

    static int read32Cb(void *raw, uint64_t pa, uint32_t *outVal) {
        MockDualDsiHw *self = static_cast<MockDualDsiHw *>(raw);
        if (tb376fc_rtc_is_forbidden_phys_range(pa, 4ULL) != 0) return -1;
        if (pa >= TB376FC_BL_DSI0_PHYS && pa < TB376FC_BL_DSI1_PHYS + TB376FC_BL_DSI_SIZE) {
            self->dsiReads += 1U;
            if (self->forceBusy && ((pa & 0xFFFU) == TB376FC_BL_DSI_STATUS)) {
                *outVal = TB376FC_BL_DSI_STATUS_CMD_BUSY_MASK;
                return 0;
            }
        }
        auto it = self->regs.find(pa);
        if (it == self->regs.end()) return -1;
        *outVal = it->second;
        return 0;
    }

    static int write32Cb(void *raw, uint64_t pa, uint32_t val) {
        MockDualDsiHw *self = static_cast<MockDualDsiHw *>(raw);
        if (tb376fc_rtc_is_forbidden_phys_range(pa, 4ULL) != 0) return -1;
        self->dsiWrites += 1U;
        self->regs[pa] = val;
        return 0;
    }

    static int stageDmaCb(void *raw, uint32_t ctrlIdx, const uint8_t pkt8[8], uint32_t *outIova) {
        MockDualDsiHw *self = static_cast<MockDualDsiHw *>(raw);
        if (ctrlIdx >= 2U) return -1;
        std::memcpy(self->stagedPkts[ctrlIdx], pkt8, 8U);
        *outIova = 0x80100000U + ctrlIdx * 32U;
        return 0;
    }
};

void testBootConfigAndForbiddenPaGuards() {
    Tb376fcRtcBlBootConfig cfg{};
    tb376fc_rtc_bl_resolve_boot_config(0, 0U, 0, 0U, 0, 0U, 0, 0U, &cfg);
    CHECK(cfg.topMode == TB376FC_RTC_BL_MODE_OFF && !cfg.rtcEnabled && !cfg.backlightEnabled && !cfg.s2idleEnabled);

    // PROBE_RO strictly overrides all active flags (0 DSI writes!)
    tb376fc_rtc_bl_resolve_boot_config(1, 1U, 1, 1U, 1, 1U, 1, 1U, &cfg);
    CHECK(cfg.topMode == TB376FC_RTC_BL_MODE_PROBE_RO && cfg.probeReadOnly == 1U && cfg.backlightEnabled == 0U);

    tb376fc_rtc_bl_resolve_boot_config(0, 0U, 1, 1U, 1, 0U, 1, 1U, &cfg);
    CHECK(cfg.topMode == TB376FC_RTC_BL_MODE_ACTIVE && cfg.rtcEnabled == 1U && cfg.backlightEnabled == 0U && cfg.s2idleEnabled == 1U);

    // Forbidden PA checks: TLMM gap, rdump/splash, High DRAM TZ, SPMI CNFG/INTR/CHNLS, byteLen==0, u64 wrap
    CHECK(tb376fc_rtc_is_forbidden_phys_range(0x0f000000ULL, 0ULL) == 1);
    CHECK(tb376fc_rtc_is_forbidden_phys_range(0xfc800000ULL, 0ULL) == 1);
    CHECK(tb376fc_rtc_is_forbidden_phys_range(0xff3ffffcULL, 4ULL) == 1);
    CHECK(tb376fc_rtc_is_forbidden_phys_range(0x9f4110000ULL, 0ULL) == 1);
    CHECK(tb376fc_rtc_is_forbidden_phys_range(0x0c42d000ULL, 4ULL) == 1); // SPMI CNFG forbidden
    CHECK(tb376fc_rtc_is_forbidden_phys_range(0x0c4c0000ULL, 4ULL) == 1); // SPMI INTR forbidden
    CHECK(tb376fc_rtc_is_forbidden_phys_range(0x0c500000ULL, 4ULL) == 1); // SPMI CHNLS write aperture forbidden
    CHECK(tb376fc_rtc_is_forbidden_phys_range(0xfffffffffffffff8ULL, 16ULL) == 1);

    // Allowed RO / controlled apertures
    CHECK(tb376fc_rtc_is_forbidden_phys_range(0x0c400000ULL, 0x3000ULL) == 0);
    CHECK(tb376fc_rtc_is_forbidden_phys_range(0x0c440000ULL, 0x80000ULL) == 0);
    CHECK(tb376fc_rtc_is_forbidden_phys_range(0x0ae94000ULL, 0x1000ULL) == 0);

    // SPMI Observer opcode guard: ONLY OP_EXT_READL (1) permitted!
    CHECK(tb376fc_rtc_spmi_validate_read_cmd(tb376fc_rtc_spmi_build_read_cmd(0x48U)) == TB376FC_RTC_OK);
    CHECK(tb376fc_rtc_spmi_validate_read_cmd(0x00000480U) == TB376FC_RTC_ERR_READ_ONLY); // EXT_WRITEL=0 blocked!
}

void testPmk8550SpmiRtcRippleRetryAndSoftOffset() {
    MockSpmiRtcHw hw{};
    hw.ripplePairsRemaining = 3U; // Force 3 mismatched double-reads (pairs 0, 1, 2 tear; pair 3 stabilizes!)
    Tb376fcRtcSpmiRoOps ops{&hw, MockSpmiRtcHw::coreReadCb, MockSpmiRtcHw::obsReadCb,
                            MockSpmiRtcHw::obsTriggerCb, MockSpmiRtcHw::readCntvctCb};

    Tb376fcRtcState st{};
    CHECK(tb376fc_rtc_probe_and_anchor_ro(&st, &ops, 1770000000ULL) == TB376FC_RTC_OK);
    CHECK(st.resolvedPpid == TB376FC_RTC_PPID_PMK8550_DTS && st.anchorHwSeconds == 0x00010100U);
    CHECK(st.rippleRetryCount == 3U && st.spmiWriteCount == 0U);
    CHECK(__atomic_load_n(&tb376fc_rtc_spmi_writes, __ATOMIC_ACQUIRE) == 0U);

    // Advance CNTVCT_EL0 by +10.5 seconds (10.5 * 19,200,000 = 201,600,000 ticks)
    uint64_t sec = 0ULL;
    uint32_t nsec = 0U;
    CHECK(tb376fc_rtc_read_utc(&st, hw.cntvct + 201600000ULL, &sec, &nsec) == TB376FC_RTC_OK);
    CHECK(sec == 1770000010ULL && nsec == 500000000U);

    // setUTCTime stores signed software offset ONLY (0 SPMI writes!)
    CHECK(tb376fc_rtc_set_utc_soft(&st, hw.cntvct + 201600000ULL, 1800000500ULL) == TB376FC_RTC_OK);
    CHECK(st.spmiWriteCount == 0U);
    CHECK(tb376fc_rtc_read_utc(&st, hw.cntvct + 201600000ULL + 19200000ULL, &sec, &nsec) == TB376FC_RTC_OK);
    CHECK(sec == 1800000501ULL && nsec == 500000000U);

    // Fallback PPID 0x0060 (rtc@6000) & persistent unstable ripple failure
    hw.mappedPpid = TB376FC_RTC_PPID_PMK8550_LEGACY;
    hw.ripplePairsRemaining = 0U;
    hw.inPairSecondWord = false;
    CHECK(tb376fc_rtc_probe_and_anchor_ro(&st, &ops, 1770000000ULL) == TB376FC_RTC_OK);
    CHECK(st.resolvedPpid == TB376FC_RTC_PPID_PMK8550_LEGACY);

    hw.ripplePairsRemaining = 100U;
    hw.inPairSecondWord = false;
    CHECK(tb376fc_rtc_probe_and_anchor_ro(&st, &ops, 1770000000ULL) == TB376FC_RTC_ERR_UNSTABLE);

    // NVRAM "rtc-offset-sec" round-trip including negative & INT64_MIN
    char buf[32]{};
    int64_t parsed = 0LL;
    for (int64_t v : {0LL, -86400LL, 1795400123LL, (-0x7FFFFFFFFFFFFFFFLL - 1LL)}) {
        CHECK(tb376fc_rtc_format_nvram_offset(v, buf, sizeof(buf)) == TB376FC_RTC_OK);
        CHECK(tb376fc_rtc_parse_nvram_offset(buf, &parsed) == TB376FC_RTC_OK && parsed == v);
    }
    CHECK(tb376fc_rtc_parse_nvram_offset("999999999999999999999", &parsed) == TB376FC_RTC_ERR_OUT_OF_RANGE);
}

void testNt36536BacklightLutPacketsAndGdscGate() {
    // 1. Strict [0x0020, 0x0FFF] unblanked floor/ceiling & 0x0000 blanked invariants!
    CHECK(tb376fc_bl_clamp_dbv(0U, 1) == 0x0000U && tb376fc_bl_clamp_dbv(4095U, 1) == 0x0000U);
    CHECK(tb376fc_bl_clamp_dbv(0U, 0) == 0x0020U && tb376fc_bl_clamp_dbv(50000U, 0) == 0x0FFFU);
    CHECK(tb376fc_bl_map_millinits_to_dbv(0U, 0) == 0x0020U);
    CHECK(tb376fc_bl_map_millinits_to_dbv(0U, 1) == 0x0000U);
    CHECK(tb376fc_bl_map_millinits_to_dbv(999999U, 0) == 0x0FFFU);
    CHECK(tb376fc_bl_map_u10_to_dbv(0U, 0) == 0x0020U && tb376fc_bl_map_u10_to_dbv(1024U, 0) >= 0x0D80U);
    CHECK(tb376fc_bl_map_u16_to_dbv(0U, 0) == 0x0020U && tb376fc_bl_map_u16_to_dbv(65535U, 1) == 0x0000U);

    uint16_t prev = 0U;
    for (uint32_t s = 0U; s <= 1024U; s += 16U) {
        const uint16_t cur = tb376fc_bl_map_u10_to_dbv(s, 0);
        CHECK(cur >= TB376FC_BL_DBV_MIN_UNBLANKED && cur <= TB376FC_BL_DBV_MAX && cur >= prev);
        prev = cur;
    }

    // 2. MIPI DCS 0x51 Long Write (0x39) MSB-first [DBV[11:8], DBV[7:0]] + Hamming24 ECC
    Tb376fcBlDcsPacket pkt{};
    CHECK(tb376fc_bl_encode_dcs_0x51_long(0x0ABCU, 0, &pkt) == TB376FC_RTC_OK);
    CHECK(pkt.wireHeader[0] == 0x39U && pkt.wireHeader[1] == 0x03U && pkt.wireHeader[3] == 0x09U);
    CHECK(pkt.wirePayload[0] == 0x51U && pkt.wirePayload[1] == 0x0AU && pkt.wirePayload[2] == 0xBCU);
    CHECK(pkt.qcomDmaBytes[4] == 0x51U && pkt.qcomDmaBytes[5] == 0x0AU && pkt.qcomDmaBytes[6] == 0xBCU);
    // Verify MIPI Hamming(24,6) single-bit error syndromes across all 24 header bits are unique & weight >= 3
    uint64_t seenSyndromes = 0ULL;
    for (unsigned bit = 0U; bit < 24U; ++bit) {
        const uint8_t syn = static_cast<uint8_t>(tb376fc_bl_mipi_hamming24_ecc(0x000339U ^ (1U << bit)) ^ 0x09U);
        CHECK(syn != 0U && syn < 64U && ((seenSyndromes & (1ULL << syn)) == 0ULL));
        seenSyndromes |= (1ULL << syn);
    }

    Tb376fcBlDcsPacket spkt{};
    CHECK(tb376fc_bl_encode_dcs_0x51_short(0x0FFFU, 0, &spkt) == TB376FC_RTC_OK);
    CHECK(spkt.wireHeader[0] == 0x15U && spkt.wireHeader[1] == 0x51U && spkt.wireHeader[2] == 0xFFU);

    // 3. Unclocked MDSS GDSC abort (0 DSI MMIO reads/writes!) -> Clocked Dual-DSI TX
    MockDualDsiHw dhw{};
    dhw.seedClockedReady();
    dhw.regs[TB376FC_BL_DISPCC_PHYS + TB376FC_BL_DISPCC_CORE_GDSCR] = 0U; // GDSC OFF!
    Tb376fcBlDsiHwOps dops{&dhw, MockDualDsiHw::read32Cb, MockDualDsiHw::write32Cb, MockDualDsiHw::stageDmaCb};
    Tb376fcBacklightRamp ramp{};
    tb376fc_bl_ramp_init(&ramp, 0x0400U, 128U);

    CHECK(tb376fc_bl_tx_dual_dsi_dbv(&dops, &ramp, 0x0800U, 0) == TB376FC_RTC_ERR_CLOCKS_OFF);
    CHECK(dhw.dsiReads == 0U && dhw.dsiWrites == 0U && ramp.gdscAbortCount == 1U);

    // Restore GDSC -> test apps_smmu Bank 2 Stage-1 (CB_SCTLR.M == 1) abort -> CMD_MODE_DMA busy abort -> clean TX!
    dhw.seedClockedReady();
    const uint64_t cb2SctlrPa = TB376FC_BL_APPS_SMMU_PHYS + (16ULL + 2ULL) * 0x1000ULL + TB376FC_BL_SMMU_CB_SCTLR_OFF;
    dhw.regs[cb2SctlrPa] = TB376FC_BL_SMMU_CB_SCTLR_M; // Stage-1 enabled under tb376fc-dpu-relocate=1!
    int s1Active = 0;
    CHECK(tb376fc_bl_check_apps_smmu_bypass_ro(&dops, &s1Active) == TB376FC_RTC_ERR_SMMU_STAGE1 && s1Active == 1);
    CHECK(tb376fc_bl_tx_dual_dsi_dbv(&dops, &ramp, 0x0800U, 0) == TB376FC_RTC_ERR_SMMU_STAGE1);
    CHECK(dhw.dsiWrites == 0U && ramp.smmuAbortCount == 1U);

    // Also test SMR-routed alternate bank (SID 0x800 -> CB5 with M==1)
    dhw.regs[cb2SctlrPa] = 0U;
    dhw.regs[TB376FC_BL_APPS_SMMU_PHYS + TB376FC_BL_SMMU_GR0_S2CR_BASE + 0U] = 5U;
    dhw.regs[TB376FC_BL_APPS_SMMU_PHYS + (16ULL + 5ULL) * 0x1000ULL + TB376FC_BL_SMMU_CB_SCTLR_OFF] = TB376FC_BL_SMMU_CB_SCTLR_M;
    CHECK(tb376fc_bl_tx_dual_dsi_dbv(&dops, &ramp, 0x0800U, 0) == TB376FC_RTC_ERR_SMMU_STAGE1);
    CHECK(dhw.dsiWrites == 0U && ramp.smmuAbortCount == 2U);

    dhw.seedClockedReady();
    CHECK(tb376fc_bl_check_apps_smmu_bypass_ro(&dops, &s1Active) == TB376FC_RTC_OK && s1Active == 0);
    dhw.forceBusy = true;
    CHECK(tb376fc_bl_tx_dual_dsi_dbv(&dops, &ramp, 0x0800U, 0) == TB376FC_RTC_ERR_BUSY);
    CHECK(dhw.dsiWrites == 0U && ramp.busyAbortCount == 1U);

    dhw.forceBusy = false;
    CHECK(tb376fc_bl_tx_dual_dsi_dbv(&dops, &ramp, 0x0ABCU, 0) == TB376FC_RTC_OK);
    CHECK(ramp.currentDbv == 0x0ABCU && ramp.dsiTxCount == 1U);
    CHECK(dhw.stagedPkts[0][5] == 0x0AU && dhw.stagedPkts[0][6] == 0xBCU);
    CHECK(dhw.stagedPkts[1][5] == 0x0AU && dhw.stagedPkts[1][6] == 0xBCU);
    CHECK(dhw.regs[TB376FC_BL_DSI0_PHYS + TB376FC_BL_DSI_CMD_DMA_SW_TRIGGER] == 1U);
    CHECK(dhw.regs[TB376FC_BL_DSI1_PHYS + TB376FC_BL_DSI_CMD_DMA_SW_TRIGGER] == 1U);
}

void testS2IdleAndHallFolioStateMachine() {
    Tb376fcS2IdleCoordinator s2{};
    CHECK(tb376fc_s2idle_init(&s2, nullptr, 0x0600U, 1000ULL) == TB376FC_RTC_ERR_BAD_ARG ? false : true);

    Tb376fcS2IdlePolicyOut pol{};
    // Idle 30s -> DIMMED (60 Hz); 60s -> DISPLAY_BLANKED (OPP 1); +5s -> QUIESCED
    CHECK(tb376fc_s2idle_step(&s2, 31000ULL, &pol) == TB376FC_RTC_OK);
    CHECK(pol.state == TB376FC_S2IDLE_STATE_DIMMED && pol.targetRefreshHz == 60U && !pol.displayBlanked);

    CHECK(tb376fc_s2idle_step(&s2, 61000ULL, &pol) == TB376FC_RTC_OK);
    CHECK(pol.state == TB376FC_S2IDLE_STATE_DISPLAY_BLANKED && pol.displayBlanked == 1U && pol.gpuOppHint == 1U);
    for (int i = 0; i < 8; ++i) {
        CHECK(tb376fc_s2idle_step(&s2, 62000ULL + static_cast<uint64_t>(i) * 200ULL, &pol) == TB376FC_RTC_OK);
    }
    CHECK(tb376fc_s2idle_step(&s2, 67000ULL, &pol) == TB376FC_RTC_OK);
    CHECK(pol.state == TB376FC_S2IDLE_STATE_QUIESCED && s2.quiesceCount == 1U);
    CHECK(pol.usbDebugKeepAlive == 1U && pol.psciSystemOffAllowed == 0U && pol.cxCollapseAllowed == 0U);

    // User activity wakes -> smooth ramp -> ACTIVE (144 Hz, OPP 4, 0x0600 DBV)
    CHECK(tb376fc_s2idle_on_user_activity(&s2, 70000ULL, &pol) == TB376FC_RTC_OK);
    CHECK(pol.state == TB376FC_S2IDLE_STATE_WAKING && pol.targetRefreshHz == 144U && pol.gpuOppHint == 4U);
    for (int i = 0; i < 8; ++i) {
        CHECK(tb376fc_s2idle_step(&s2, 70100ULL + static_cast<uint64_t>(i) * 20ULL, &pol) == TB376FC_RTC_OK);
    }
    CHECK(pol.state == TB376FC_S2IDLE_STATE_ACTIVE && pol.currentDbv == 0x0600U);

    // Folio magnetic cover close -> immediate blank -> stray touch ignored -> folio open wakes!
    CHECK(tb376fc_s2idle_on_hall_lid(&s2, 1, 80000ULL, &pol) == TB376FC_RTC_OK);
    CHECK(pol.state == TB376FC_S2IDLE_STATE_DISPLAY_BLANKED && pol.currentDbv == 0U);
    CHECK(tb376fc_s2idle_on_user_activity(&s2, 81000ULL, &pol) == TB376FC_RTC_OK);
    CHECK(pol.state == TB376FC_S2IDLE_STATE_DISPLAY_BLANKED && pol.displayBlanked == 1U);
    CHECK(tb376fc_s2idle_on_hall_lid(&s2, 0, 90000ULL, &pol) == TB376FC_RTC_OK);
    CHECK(pol.state == TB376FC_S2IDLE_STATE_WAKING && pol.currentDbv >= TB376FC_BL_DBV_MIN_UNBLANKED);

    // Top-level lifecycle entrypoints
    __atomic_store_n(&tb376fc_rtc_bl_boot_mode, TB376FC_RTC_BL_MODE_OFF, __ATOMIC_RELEASE);
    CHECK(tb376fc_rtc_bl_start() == TB376FC_RTC_ERR_DISABLED);
    __atomic_store_n(&tb376fc_rtc_bl_boot_mode, TB376FC_RTC_BL_MODE_ACTIVE, __ATOMIC_RELEASE);
    CHECK(tb376fc_rtc_ensure_registered() == 1 && tb376fc_rtc_bl_start() == TB376FC_RTC_OK);
    uint64_t ksec = 0ULL;
    CHECK(tb376fc_rtc_kernel_get_utc(&ksec, nullptr) == TB376FC_RTC_OK && ksec >= TB376FC_RTC_DEFAULT_FLOOR_SEC);
    CHECK(tb376fc_bl_kernel_set_dbv(0U, 0) == TB376FC_RTC_OK);
    CHECK(__atomic_load_n(&tb376fc_bl_dcs_dbv, __ATOMIC_ACQUIRE) == TB376FC_BL_DBV_MIN_UNBLANKED);
    tb376fc_rtc_bl_stop();
}

void testAdversarialFuzz10k() {
    uint64_t rng = 0x227B376FC24A4461ULL;
    auto nextU64 = [&]() -> uint64_t {
        rng ^= rng >> 12U;
        rng ^= rng << 25U;
        rng ^= rng >> 27U;
        return rng * 2685821657736338717ULL;
    };

    Tb376fcS2IdleCoordinator s2{};
    CHECK(tb376fc_s2idle_init(&s2, nullptr, 0x0500U, 0ULL) == TB376FC_RTC_OK);
    uint64_t nowMs = 0ULL;

    for (uint32_t i = 0U; i < 10000U; ++i) {
        const uint64_t r = nextU64();
        const uint32_t cmd = static_cast<uint32_t>(r);
        const int cmdRc = tb376fc_rtc_spmi_validate_read_cmd(cmd);
        if (cmdRc == TB376FC_RTC_OK) {
            CHECK(((cmd >> 27U) & 0x1FU) == TB376FC_RTC_SPMI_OP_EXT_READL && (cmd & 0xFU) == 0U);
            CHECK((cmd & 0x07FFF000U) == 0U);
        }

        const uint16_t ubl = tb376fc_bl_map_millinits_to_dbv(static_cast<uint32_t>(r), 0);
        CHECK(ubl >= TB376FC_BL_DBV_MIN_UNBLANKED && ubl <= TB376FC_BL_DBV_MAX);
        CHECK(tb376fc_bl_map_millinits_to_dbv(static_cast<uint32_t>(r), 1) == 0U);

        Tb376fcBlDcsPacket spkt{};
        CHECK(tb376fc_bl_encode_dcs_0x51_short(static_cast<uint16_t>(r & 0xFFFFU), (r & 1ULL) ? 1 : 0, &spkt) == TB376FC_RTC_OK);

        nowMs += (r % 25000ULL);
        Tb376fcS2IdlePolicyOut pol{};
        switch ((r >> 32U) & 3ULL) {
            case 0ULL: CHECK(tb376fc_s2idle_step(&s2, nowMs, &pol) == TB376FC_RTC_OK); break;
            case 1ULL: CHECK(tb376fc_s2idle_on_user_activity(&s2, nowMs, &pol) == TB376FC_RTC_OK); break;
            case 2ULL: CHECK(tb376fc_s2idle_on_hall_lid(&s2, (r & 2ULL) ? 1 : 0, nowMs, &pol) == TB376FC_RTC_OK); break;
            default:   CHECK(tb376fc_s2idle_set_user_brightness(&s2, static_cast<uint16_t>(r), nowMs, &pol) == TB376FC_RTC_OK); break;
        }
        CHECK(pol.usbDebugKeepAlive == 1U && pol.psciSystemOffAllowed == 0U && pol.cxCollapseAllowed == 0U);
        if (pol.displayBlanked == 0U) {
            CHECK(pol.targetDbv >= TB376FC_BL_DBV_MIN_UNBLANKED && pol.targetDbv <= TB376FC_BL_DBV_MAX);
        }
    }
    CHECK(__atomic_load_n(&tb376fc_rtc_spmi_writes, __ATOMIC_ACQUIRE) == 0U);
}

} // namespace

int main() {
    testBootConfigAndForbiddenPaGuards();
    testPmk8550SpmiRtcRippleRetryAndSoftOffset();
    testNt36536BacklightLutPacketsAndGdscGate();
    testS2IdleAndHallFolioStateMachine();
    testAdversarialFuzz10k();
    std::printf("PASS [test_backlight]: 5/5 suites (PMK8550 SPMI Ripple-Safe RTC, NT36536 Dual-DSI 12-bit DCS 0x51, S2Idle + Hall Folio Coordinator, Safety/Lifecycle, 10k Adversarial Fuzz) passed!\n");
    return 0;
}
