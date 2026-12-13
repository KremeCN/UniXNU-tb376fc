// SPDX-License-Identifier: BSD-2-Clause-Patent
// Tier-3B Host Unit Tests (ASan+UBSan, -Wall -Wextra -Werror):
// Novatek NT36536 TDDI LPWG ({0x50,0x13}) / Deep Sleep ({0x50,0x11}) + GPIO 176 Wake + Safety Firewall.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "Tb376fcTddiLpwg.h"
#include "Tb376fcRpmhTcs.h"

namespace {

struct SpiWriteRec {
    uint32_t addr;
    std::vector<uint8_t> data;
};

struct TlmmWriteRec {
    uint64_t pa;
    uint32_t val;
};

struct MockTddiHw {
    std::vector<SpiWriteRec> spiWrites;
    std::vector<TlmmWriteRec> tlmmWrites;
    std::vector<uint32_t> sleepCalls;
    uint32_t spiRead8Count = 0U;
    uint32_t spiReadEventCount = 0U;
    uint32_t tlmmReadCount = 0U;
    uint32_t cancelContactsCount = 0U;
    uint32_t powerWakeCount = 0U;
    uint32_t fwReloadCount = 0U;

    bool spiWriteFail = false;
    bool spiRead8Fail = false;
    bool fwReloadSucceeds = true;
    uint8_t resetCompleteVal = 0xA3U;
    uint8_t resetPendingVal = 0x00U;
    uint32_t resetReadyAfterPolls = 1U;
    uint32_t resetPollsSeen = 0U;
    uint32_t swResetCount = 0U;
    bool swResetFixesChip = false;
    bool fwAlive = true;
    uint8_t nextEventPkt[TB376FC_TDDI_EVENT_BUF_BYTES]{};

    uint32_t gpio176IntrCfg = 0x00000180U;  // Realistic upper bits preserved!
    uint32_t gpio176IntrStatus = 0U;
    uint32_t gpio176InOut = 1U;             // Active-low idle HIGH
    bool cancelSeenBeforeSpiSleepWrite = false;
    bool sawForbiddenTlmmWrite = false;

    void setGesturePacket(uint8_t rawB1, uint8_t b2 = 0U, uint8_t b3 = 0U, bool validCsum = true) {
        std::memset(nextEventPkt, 0, sizeof(nextEventPkt));
        nextEventPkt[1] = rawB1;
        nextEventPkt[2] = b2;
        nextEventPkt[3] = b3;
        uint32_t sum = 0U;
        for (size_t i = 1U; i <= 64U; ++i) {
            sum += nextEventPkt[i];
        }
        nextEventPkt[65] = validCsum ? static_cast<uint8_t>((0U - sum) & 0xFFU)
                                     : static_cast<uint8_t>(((0U - sum) + 1U) & 0xFFU);
    }

    Tb376fcTddiHwOps ops() {
        Tb376fcTddiHwOps o{};
        o.ctx = this;
        o.spiWrite = [](void *c, uint32_t addr, const uint8_t *data, size_t len) -> int {
            auto *m = static_cast<MockTddiHw *>(c);
            if (m->spiWriteFail) return -1;
            if (addr == TB376FC_TDDI_HOST_CMD_ADDR && len == 1U &&
                (data[0] == TB376FC_TDDI_CMD_LPWG_WAKEUP || data[0] == TB376FC_TDDI_CMD_DEEP_SLEEP)) {
                m->cancelSeenBeforeSpiSleepWrite = (m->cancelContactsCount > 0U);
            }
            if (addr == TB376FC_TDDI_SWRST_SIF_ADDR && len == 1U && data[0] == TB376FC_TDDI_SWRST_SW_VAL) {
                m->swResetCount++;
                if (m->swResetFixesChip) {
                    m->resetCompleteVal = 0xA1U;
                    m->resetPollsSeen = 0U;
                    m->resetReadyAfterPolls = 1U;
                    m->fwAlive = true;
                }
            }
            SpiWriteRec rec;
            rec.addr = addr;
            rec.data.assign(data, data + len);
            m->spiWrites.push_back(rec);
            return 0;
        };
        o.spiRead8 = [](void *c, uint32_t addr, uint8_t *outVal) -> int {
            auto *m = static_cast<MockTddiHw *>(c);
            m->spiRead8Count++;
            if (m->spiRead8Fail) return -1;
            if (addr == TB376FC_TDDI_RESET_COMPLETE_ADDR) {
                m->resetPollsSeen++;
                *outVal = (m->resetPollsSeen >= m->resetReadyAfterPolls)
                              ? m->resetCompleteVal
                              : m->resetPendingVal;
                return 0;
            }
            if (addr == TB376FC_TDDI_SUB_CMD_ADDR) {
                *outVal = m->fwAlive ? 0xA0U : 0x00U;
                return 0;
            }
            *outVal = 0U;
            return 0;
        };
        o.spiReadEvent = [](void *c, uint8_t *buf, size_t len) -> int {
            auto *m = static_cast<MockTddiHw *>(c);
            m->spiReadEventCount++;
            if (len < sizeof(m->nextEventPkt)) return -1;
            std::memcpy(buf, m->nextEventPkt, sizeof(m->nextEventPkt));
            return 0;
        };
        o.tlmmRead32 = [](void *c, uint64_t pa, uint32_t *outVal) -> int {
            auto *m = static_cast<MockTddiHw *>(c);
            m->tlmmReadCount++;
            if (pa == TB376FC_TDDI_GPIO176_INTR_CFG_PA) {
                *outVal = m->gpio176IntrCfg;
                return 0;
            }
            if (pa == TB376FC_TDDI_GPIO176_INTR_ST_PA) {
                *outVal = m->gpio176IntrStatus;
                return 0;
            }
            if (pa == TB376FC_TDDI_GPIO176_IN_OUT_PA) {
                *outVal = m->gpio176InOut;
                return 0;
            }
            return -1;
        };
        o.tlmmWrite32 = [](void *c, uint64_t pa, uint32_t val) -> int {
            auto *m = static_cast<MockTddiHw *>(c);
            m->tlmmWrites.push_back({pa, val});
            if (!tb376fcTddiIsPermittedLpwgTlmmWritePa(pa)) {
                m->sawForbiddenTlmmWrite = true;
                return -1;
            }
            if (pa == TB376FC_TDDI_GPIO176_INTR_CFG_PA) {
                m->gpio176IntrCfg = val;
                return 0;
            }
            if (pa == TB376FC_TDDI_GPIO176_INTR_ST_PA) {
                // SM8735P verified W0C semantics: writing 0 clears bit 0; writing 1 does NOT clear!
                if ((val & TB376FC_TDDI_TLMM_INTR_STATUS_BIT) == 0U) {
                    m->gpio176IntrStatus &= ~TB376FC_TDDI_TLMM_INTR_STATUS_BIT;
                }
                return 0;
            }
            return -1;
        };
        o.sleepMs = [](void *c, uint32_t ms) {
            static_cast<MockTddiHw *>(c)->sleepCalls.push_back(ms);
        };
        o.cancelContacts = [](void *c) {
            static_cast<MockTddiHw *>(c)->cancelContactsCount++;
        };
        o.injectPowerWake = [](void *c) -> int {
            static_cast<MockTddiHw *>(c)->powerWakeCount++;
            return 0;
        };
        o.reloadFirmware = [](void *c) -> int {
            auto *m = static_cast<MockTddiHw *>(c);
            m->fwReloadCount++;
            return m->fwReloadSucceeds ? 0 : -1;
        };
        return o;
    }
};

// Suite 1: Boot-Arg Resolution Matrix & =0 Clean S1-Rev6 Bypass
void testSuite1BootArgsAndBypass() {
    // Unset lpwg: OFF for tier < 3, ON (1) for tier >= 3 (including 31, 32, 3, 4)
    assert(tb376fcTddiResolveLpwgMode(false, 0U, false, 0U) == TB376FC_TDDI_LPWG_MODE_OFF);
    assert(tb376fcTddiResolveLpwgMode(false, 0U, true, 1U) == TB376FC_TDDI_LPWG_MODE_OFF);
    assert(tb376fcTddiResolveLpwgMode(false, 0U, true, 2U) == TB376FC_TDDI_LPWG_MODE_OFF);
    assert(tb376fcTddiResolveLpwgMode(false, 0U, true, 3U) == TB376FC_TDDI_LPWG_MODE_LPWG);
    assert(tb376fcTddiResolveLpwgMode(false, 0U, true, 31U) == TB376FC_TDDI_LPWG_MODE_LPWG);
    assert(tb376fcTddiResolveLpwgMode(false, 0U, true, 32U) == TB376FC_TDDI_LPWG_MODE_LPWG);
    assert(tb376fcTddiResolveLpwgMode(false, 0U, true, 4U) == TB376FC_TDDI_LPWG_MODE_LPWG);

    // Explicit tb376fc-touch-lpwg=0 ALWAYS overrides a1-tier >= 3 (clean S1-Rev6 fallback!)
    assert(tb376fcTddiResolveLpwgMode(true, 0U, true, 31U) == TB376FC_TDDI_LPWG_MODE_OFF);
    assert(tb376fcTddiResolveLpwgMode(true, 0U, true, 32U) == TB376FC_TDDI_LPWG_MODE_OFF);
    assert(tb376fcTddiResolveLpwgMode(true, 0U, true, 4U) == TB376FC_TDDI_LPWG_MODE_OFF);

    // Explicit tb376fc-touch-lpwg=1 / =2 works standalone even with tier <= 2
    assert(tb376fcTddiResolveLpwgMode(true, 1U, true, 1U) == TB376FC_TDDI_LPWG_MODE_LPWG);
    assert(tb376fcTddiResolveLpwgMode(true, 2U, true, 1U) == TB376FC_TDDI_LPWG_MODE_FORCE_DEEP_SLEEP);
    assert(tb376fcTddiResolveLpwgMode(true, 99U, false, 0U) == TB376FC_TDDI_LPWG_MODE_LPWG);

    // =0 bypass performs ZERO SPI, ZERO TLMM, ZERO sleeps, never silences SPI
    Tb376fcTddiLpwgState st;
    tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_OFF);
    MockTddiHw hw;
    Tb376fcTddiHwOps ops = hw.ops();
    bool woke = false;
    uint8_t gid = 0U;

    assert(!tb376fcTddiIsSpiSilenced(&st));
    assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 1000ULL) == TB376FC_TDDI_ERR_DISABLED);
    assert(tb376fcTddiStepAsleep(&st, &ops, false, false, 0U, 2000ULL, &woke, &gid) == TB376FC_TDDI_ERR_DISABLED);
    assert(tb376fcTddiExitSleep(&st, &ops, false, 3000ULL) == TB376FC_TDDI_ERR_DISABLED);
    assert(st.state == TB376FC_TDDI_STATE_ACTIVE);
    assert(!tb376fcTddiIsSpiSilenced(&st));
    assert(hw.spiWrites.empty() && hw.tlmmWrites.empty() && hw.sleepCalls.empty());
    assert(hw.spiRead8Count == 0U && hw.spiReadEventCount == 0U && hw.tlmmReadCount == 0U);
    assert(hw.cancelContactsCount == 0U && hw.powerWakeCount == 0U);
}

// Suite 2: Exact Novatek {0x50,0x13} LPWG & {0x50,0x11} Deep Sleep Encoding
void testSuite2CommandEncoding() {
    uint8_t pageWire[3] = {0U, 0U, 0U};
    tb376fcTddiEncodePageSelect(TB376FC_TDDI_EVENT_BUF_ADDR, pageWire);
    assert(pageWire[0] == 0xFFU && pageWire[1] == 0x26U && pageWire[2] == 0x12U);

    Tb376fcTddiLpwgState st;
    tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
    uint8_t logical[2] = {0U, 0U};
    uint8_t wire[2] = {0U, 0U};

    // Tap-wake ON + cover OPEN -> {0x50, 0x13} (wire {0xD0, 0x13})
    assert(tb376fcTddiSelectSleepCmd(&st, true, false, logical, wire) == TB376FC_TDDI_STATE_LPWG);
    assert(logical[0] == 0x50U && logical[1] == 0x13U);
    assert(wire[0] == 0xD0U && wire[1] == 0x13U);

    // Tap-wake OFF + cover OPEN -> {0x50, 0x11} (wire {0xD0, 0x11})
    assert(tb376fcTddiSelectSleepCmd(&st, false, false, logical, wire) == TB376FC_TDDI_STATE_DEEP_SLEEP);
    assert(logical[0] == 0x50U && logical[1] == 0x11U);
    assert(wire[0] == 0xD0U && wire[1] == 0x11U);

    // Tap-wake ON + cover CLOSED -> {0x50, 0x11} (SmartCover forces Deep Sleep!)
    assert(tb376fcTddiSelectSleepCmd(&st, true, true, logical, wire) == TB376FC_TDDI_STATE_DEEP_SLEEP);
    assert(logical[0] == 0x50U && logical[1] == 0x11U);
    assert(wire[0] == 0xD0U && wire[1] == 0x11U);

    // Force Deep Sleep mode=2 -> {0x50, 0x11} even when tap-wake ON & cover OPEN
    tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_FORCE_DEEP_SLEEP);
    assert(tb376fcTddiSelectSleepCmd(&st, true, false, logical, wire) == TB376FC_TDDI_STATE_DEEP_SLEEP);
    assert(logical[0] == 0x50U && logical[1] == 0x11U);
    assert(wire[0] == 0xD0U && wire[1] == 0x11U);

    // Verify full enterSleep issues 0x80 Cancel BEFORE {0x50,0x13} + 50 ms settle, and is idempotent
    tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
    MockTddiHw hw;
    Tb376fcTddiHwOps ops = hw.ops();
    assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 5000ULL) == TB376FC_TDDI_OK);
    assert(st.state == TB376FC_TDDI_STATE_LPWG);
    assert(st.lastSleepCmd == 0x13U);
    assert(st.penWakeAcked == 1U);
    assert(st.sleepCancels == 1U);
    assert(hw.cancelSeenBeforeSpiSleepWrite);
    assert(hw.spiWrites.size() == 2U);
    assert(hw.spiWrites[0].addr == 0x130950U && hw.spiWrites[0].data.size() == 2U &&
           hw.spiWrites[0].data[0] == 0x7DU && hw.spiWrites[0].data[1] == 0x01U);
    assert(hw.spiWrites[1].addr == 0x130950U && hw.spiWrites[1].data.size() == 1U && hw.spiWrites[1].data[0] == 0x13U);
    assert(hw.sleepCalls.size() == 1U && hw.sleepCalls[0] == 50U);

    // Idempotent second call: ZERO additional SPI writes!
    assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 5010ULL) == TB376FC_TDDI_OK);
    assert(hw.spiWrites.size() == 2U);
    assert(st.sleepEnterCount == 1U);

    // Deep Sleep enter via cover closed -> {0x50, 0x11}
    Tb376fcTddiLpwgState st2;
    tb376fcTddiLpwgInit(&st2, TB376FC_TDDI_LPWG_MODE_LPWG);
    MockTddiHw hw2;
    Tb376fcTddiHwOps ops2 = hw2.ops();
    assert(tb376fcTddiEnterSleep(&st2, &ops2, true, true, 6000ULL) == TB376FC_TDDI_OK);
    assert(st2.state == TB376FC_TDDI_STATE_DEEP_SLEEP);
    assert(st2.lastSleepCmd == 0x11U);
    assert(hw2.spiWrites.size() == 1U && hw2.spiWrites[0].addr == 0x130950U && hw2.spiWrites[0].data[0] == 0x11U);
    assert(hw2.sleepCalls.size() == 1U && hw2.sleepCalls[0] == 50U);
}

// Suite 3: ABSOLUTE TDDI Safety Firewall — Forbidden VDDI/VEEN/VDDP/RESET & Forbidden TLMM Gap
void testSuite3SafetyFirewall() {
    Tb376fcTddiLpwgState st;
    tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
    MockTddiHw hw;
    Tb376fcTddiHwOps ops = hw.ops();

    // Permitted rail ops
    assert(tb376fcTddiValidateRailOp(&st, TB376FC_TDDI_OP_ENTER_LPWG) == TB376FC_TDDI_OK);
    assert(tb376fcTddiValidateRailOp(&st, TB376FC_TDDI_OP_ENTER_DEEP_SLEEP) == TB376FC_TDDI_OK);
    assert(tb376fcTddiValidateRailOp(&st, TB376FC_TDDI_OP_EXIT_SLEEP) == TB376FC_TDDI_OK);
    assert(st.forbiddenOpRejects == 0U);

    // Forbidden TDDI power-cut / reset operations MUST be rejected!
    assert(tb376fcTddiValidateRailOp(&st, TB376FC_TDDI_OP_CUT_VDDI_GPIO58) == TB376FC_TDDI_ERR_FORBIDDEN_RAIL);
    assert(tb376fcTddiValidateRailOp(&st, TB376FC_TDDI_OP_CUT_VEEN_GPIO10) == TB376FC_TDDI_ERR_FORBIDDEN_RAIL);
    assert(tb376fcTddiValidateRailOp(&st, TB376FC_TDDI_OP_CUT_VDDP_GPIO11) == TB376FC_TDDI_ERR_FORBIDDEN_RAIL);
    assert(tb376fcTddiValidateRailOp(&st, TB376FC_TDDI_OP_TOGGLE_RESET_GPIO14) == TB376FC_TDDI_ERR_FORBIDDEN_RAIL);
    assert(tb376fcTddiValidateRailOp(&st, TB376FC_TDDI_OP_TOGGLE_TP_RST_GPIO189) == TB376FC_TDDI_ERR_FORBIDDEN_RAIL);
    assert(st.forbiddenOpRejects == 5U);

    // Forbidden TLMM gap [0x0f000000, 0x0f100000) & out-of-range / unaligned
    uint32_t dummy = 0U;
    const uint64_t badReadPas[] = {
        0x0f000000ULL, 0x0f080000ULL, 0x0f0ffffcULL,
        0x0f200000ULL, 0xfc800000ULL, 0x0f1b0001ULL, 0x0f1b0002ULL, 0ULL
    };
    for (uint64_t pa : badReadPas) {
        assert(!tb376fcTddiIsSafeTlmmReadPa(pa));
        assert(tb376fcTddiSafeTlmmRead32(&st, &ops, pa, &dummy) == TB376FC_TDDI_ERR_FORBIDDEN_PA);
        assert(tb376fcTddiSafeLpwgTlmmWrite32(&st, &ops, pa, 0U) == TB376FC_TDDI_ERR_FORBIDDEN_PA);
    }

    // Forbidden TDDI power/reset GPIOs (10 VEEN, 11 VDDP, 14 RESET, 58 VDDI, 189 TP_RST) & reserved GPIOs
    const uint32_t badGpios[] = {10U, 11U, 14U, 58U, 189U, 4U, 5U, 6U, 7U, 54U, 82U, 83U, 256U};
    for (uint32_t g : badGpios) {
        assert(tb376fcTddiIsForbiddenGpio(g));
        const uint64_t tile = TB376FC_TDDI_TLMM_SAFE_BASE + static_cast<uint64_t>(g) * TB376FC_TDDI_TLMM_STRIDE;
        assert(!tb376fcTddiIsPermittedDriverTlmmWritePa(tile + TB376FC_TDDI_TLMM_REG_CFG));
        assert(!tb376fcTddiIsPermittedDriverTlmmWritePa(tile + TB376FC_TDDI_TLMM_REG_IN_OUT));
        assert(tb376fcTddiSafeLpwgTlmmWrite32(&st, &ops, tile + TB376FC_TDDI_TLMM_REG_IN_OUT, 0U) ==
               TB376FC_TDDI_ERR_FORBIDDEN_PA);
    }

    // GPIO 176 safe tile exact address verification
    static_assert(TB376FC_TDDI_GPIO176_TILE_PA == 0x0f1b0000ULL, "GPIO 176 tile PA mismatch");
    static_assert(TB376FC_TDDI_GPIO176_IN_OUT_PA == 0x0f1b0004ULL, "GPIO 176 IN_OUT PA mismatch");
    static_assert(TB376FC_TDDI_GPIO176_INTR_CFG_PA == 0x0f1b0008ULL, "GPIO 176 INTR_CFG PA mismatch");
    static_assert(TB376FC_TDDI_GPIO176_INTR_ST_PA == 0x0f1b000cULL, "GPIO 176 INTR_STATUS PA mismatch");

    // LPWG write allowlist permits ONLY 0x0f1b0008 and 0x0f1b000c (rejects CFG, IN_OUT, SPI CS GPIO 19!)
    assert(tb376fcTddiIsPermittedLpwgTlmmWritePa(0x0f1b0008ULL));
    assert(tb376fcTddiIsPermittedLpwgTlmmWritePa(0x0f1b000cULL));
    assert(!tb376fcTddiIsPermittedLpwgTlmmWritePa(0x0f1b0000ULL));
    assert(!tb376fcTddiIsPermittedLpwgTlmmWritePa(0x0f1b0004ULL));
    assert(!tb376fcTddiIsPermittedLpwgTlmmWritePa(0x0f113004ULL));  // GPIO 19 CS
    assert(hw.tlmmWrites.empty());  // Mock hardware callback was NEVER even invoked on rejected PAs!
}

// Suite 4: SPI Silence in Sleep + GPIO 176 TLMM Latch + Gesture Validation + Interlocks
void testSuite4SpiSilenceAndGpio176Wake() {
    Tb376fcTddiLpwgState st;
    tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
    MockTddiHw hw;
    hw.gpio176IntrCfg = 0x000003A0U;  // Upper bits must be preserved!
    hw.gpio176IntrStatus = 1U;        // Pre-sleep stale latch MUST be cleared via W0C!
    Tb376fcTddiHwOps ops = hw.ops();

    assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 10000ULL) == TB376FC_TDDI_OK);
    assert(tb376fcTddiIsSpiSilenced(&st));
    assert(st.irqLatchArmed == 1U);
    // Verify INTR_CFG armed: bit0(EN)=0, bit1(POL)=1, bits[3:2]=3(dual), bit4(RAW_EN)=1, upper bits intact!
    assert(hw.gpio176IntrCfg == (0x000003A0U | 0x1EU));
    assert((hw.gpio176IntrCfg & TB376FC_TDDI_TLMM_INTR_ENABLE_BIT) == 0U);
    // Pre-sleep stale latch cleared by W0C (write 0)!
    assert(hw.gpio176IntrStatus == 0U);
    assert(!hw.sawForbiddenTlmmWrite);

    const size_t spiWritesAfterEnter = hw.spiWrites.size();
    const uint32_t spiRead8AfterEnter = hw.spiRead8Count;

    // 1. 100 idle sleep ticks -> ZERO SPI reads/writes!
    for (uint32_t i = 0U; i < 100U; ++i) {
        bool woke = true;
        uint8_t gid = 0xFFU;
        assert(tb376fcTddiStepAsleep(&st, &ops, false, true, 0U, 10050ULL + i * 80ULL, &woke, &gid) == TB376FC_TDDI_OK);
        assert(!woke && gid == 0U);
    }
    assert(st.spiSilencedTicks == 100U);
    assert(st.sawDcsAsleep == 1U);
    assert(hw.spiWrites.size() == spiWritesAfterEnter);
    assert(hw.spiRead8Count == spiRead8AfterEnter && hw.spiReadEventCount == 0U && hw.powerWakeCount == 0U);

    // 2. Post-sleep guard (< 700 ms): GPIO 176 pulse cleared, 0 SPI, 0 wake!
    hw.gpio176IntrStatus = 1U;
    bool woke = false;
    uint8_t gid = 0U;
    assert(tb376fcTddiStepAsleep(&st, &ops, false, true, 0U, 10500ULL, &woke, &gid) == TB376FC_TDDI_OK);
    assert(!woke && hw.gpio176IntrStatus == 0U && hw.spiReadEventCount == 0U && st.guardIgnoredCount == 1U);

    // 3. SmartCover CLOSED interlock: GPIO 176 pulse cleared, 0 SPI, 0 wake!
    hw.gpio176IntrStatus = 1U;
    assert(tb376fcTddiStepAsleep(&st, &ops, true, true, 0U, 12000ULL, &woke, &gid) == TB376FC_TDDI_OK);
    assert(!woke && hw.gpio176IntrStatus == 0U && hw.spiReadEventCount == 0U && st.coverBlockedCount == 1U);

    // 4. Invalid / idle / ESD / bad-csum packets on GPIO 176: 1 SPI read each, ZERO spurious wake!
    // 4a. Idle 0x77 x6
    std::memset(hw.nextEventPkt, 0x77, 10U);
    hw.gpio176IntrStatus = 1U;
    assert(tb376fcTddiStepAsleep(&st, &ops, false, true, 0U, 12500ULL, &woke, &gid) == TB376FC_TDDI_OK);
    assert(!woke && hw.spiReadEventCount == 1U && st.invalidGestureCount == 1U);

    // 4b. Bad checksum
    hw.setGesturePacket(static_cast<uint8_t>(TB376FC_TDDI_GESTURE_DOUBLE_CLICK << 3), 0U, 0U, false);
    hw.gpio176IntrStatus = 1U;
    assert(tb376fcTddiStepAsleep(&st, &ops, false, true, 0U, 12600ULL, &woke, &gid) == TB376FC_TDDI_OK);
    assert(!woke && hw.spiReadEventCount == 2U && st.invalidGestureCount == 2U);

    // 4c. Out-of-range gesture_id = 0x05
    hw.setGesturePacket(static_cast<uint8_t>(0x05U << 3), 0U, 0U, true);
    hw.gpio176IntrStatus = 1U;
    assert(tb376fcTddiStepAsleep(&st, &ops, false, true, 0U, 12700ULL, &woke, &gid) == TB376FC_TDDI_OK);
    assert(!woke && hw.spiReadEventCount == 3U && st.invalidGestureCount == 3U);

    // 4d. HostDL magic 0x5555AAAA
    hw.setGesturePacket(static_cast<uint8_t>(TB376FC_TDDI_GESTURE_DOUBLE_CLICK << 3), 0U, 0U, true);
    hw.nextEventPkt[17] = 0xAAU; hw.nextEventPkt[18] = 0xAAU;
    hw.nextEventPkt[19] = 0x55U; hw.nextEventPkt[20] = 0x55U;
    hw.gpio176IntrStatus = 1U;
    assert(tb376fcTddiStepAsleep(&st, &ops, false, true, 0U, 12800ULL, &woke, &gid) == TB376FC_TDDI_OK);
    assert(!woke && hw.spiReadEventCount == 4U && st.invalidGestureCount == 4U);

    // 5. Valid Double-Click (0x0F) on GPIO 176 -> WAKES cleanly!
    hw.setGesturePacket(static_cast<uint8_t>(TB376FC_TDDI_GESTURE_DOUBLE_CLICK << 3), 0U, 0U, true);
    hw.gpio176IntrStatus = 1U;
    assert(tb376fcTddiStepAsleep(&st, &ops, false, true, 0U, 13000ULL, &woke, &gid) == TB376FC_TDDI_OK);
    assert(woke && gid == TB376FC_TDDI_GESTURE_DOUBLE_CLICK);
    assert(hw.powerWakeCount == 1U && st.lpwgWakeCount == 1U && hw.gpio176IntrStatus == 0U);

    // 6. Cooldown (< 1200 ms): second pulse ignored (0 SPI read, 0 double power-key toggle!)
    const uint32_t spiEvBeforeCooldown = hw.spiReadEventCount;
    hw.gpio176IntrStatus = 1U;
    assert(tb376fcTddiStepAsleep(&st, &ops, false, true, 0U, 13500ULL, &woke, &gid) == TB376FC_TDDI_OK);
    assert(!woke && hw.spiReadEventCount == spiEvBeforeCooldown && hw.powerWakeCount == 1U && st.cooldownIgnoredCount == 1U);

    // 7. After cooldown: Valid Extended Gesture (0x1E, func_type=1, func_id=0x19 Pen Tap) wakes!
    hw.setGesturePacket(static_cast<uint8_t>(TB376FC_TDDI_GESTURE_EXT_ID << 3), 0x01U, TB376FC_TDDI_GESTURE_PEN_TAP, true);
    hw.gpio176IntrStatus = 1U;
    assert(tb376fcTddiStepAsleep(&st, &ops, false, true, 0U, 14500ULL, &woke, &gid) == TB376FC_TDDI_OK);
    assert(woke && gid == TB376FC_TDDI_GESTURE_PEN_TAP && hw.powerWakeCount == 2U);

    // 8. Deep Sleep ({0x50,0x11}): 50 ticks even with GPIO 176 asserted -> ZERO SPI, ZERO wake!
    Tb376fcTddiLpwgState ds;
    tb376fcTddiLpwgInit(&ds, TB376FC_TDDI_LPWG_MODE_LPWG);
    MockTddiHw hwDs;
    Tb376fcTddiHwOps opsDs = hwDs.ops();
    assert(tb376fcTddiEnterSleep(&ds, &opsDs, false, false, 20000ULL) == TB376FC_TDDI_OK);
    assert(ds.state == TB376FC_TDDI_STATE_DEEP_SLEEP);
    hwDs.gpio176IntrStatus = 1U;
    for (uint32_t i = 0U; i < 50U; ++i) {
        assert(tb376fcTddiStepAsleep(&ds, &opsDs, false, true, 0U, 22000ULL + i * 200ULL, &woke, &gid) == TB376FC_TDDI_OK);
        assert(!woke);
    }
    assert(hwDs.spiReadEventCount == 0U && hwDs.powerWakeCount == 0U && ds.spiSilencedTicks == 50U);
}

// Suite 5: Wake Exit Ladder (DCS fast path, Standalone {0x50,0x00}/{0x51,0xBB}, SW Reset 0x55, FW Reload, 10x Stress)
void testSuite5WakeExitAndStress() {
    // 5a. Stage 3A-1/3A-2 DCS wake: polls 0x130960 -> 0xA3 immediately (zero SW reset, zero FW reload!)
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.gpio176IntrCfg = 0x00000240U;
        hw.resetReadyAfterPolls = 2U;
        hw.resetCompleteVal = 0xA3U;
        Tb376fcTddiHwOps ops = hw.ops();

        assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 1000ULL) == TB376FC_TDDI_OK);
        bool woke = false;
        uint8_t gid = 0U;
        assert(tb376fcTddiStepAsleep(&st, &ops, false, true, 0U, 1200ULL, &woke, &gid) == TB376FC_TDDI_OK);
        assert(st.sawDcsAsleep == 1U);

        assert(tb376fcTddiExitSleep(&st, &ops, false, 2000ULL) == TB376FC_TDDI_OK);
        assert(st.state == TB376FC_TDDI_STATE_ACTIVE);
        assert(!tb376fcTddiIsSpiSilenced(&st));
        assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_DCS_RESET_OK);
        assert(st.lastResetState == 0xA3U);
        assert(hw.gpio176IntrCfg == 0x00000240U);  // Restored cleanly with bit0 == 0!
        assert(hw.swResetCount == 0U && hw.fwReloadCount == 0U);
        assert(!hw.sawForbiddenTlmmWrite);
    }

    // 5b. Standalone LPWG wake (!dcsAsleep): sends {0x50,0x00} + {0x51,0xBB} -> 0x130960 ready
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.resetCompleteVal = 0xA3U;
        Tb376fcTddiHwOps ops = hw.ops();

        assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 1000ULL) == TB376FC_TDDI_OK);
        hw.spiWrites.clear();
        assert(tb376fcTddiExitSleep(&st, &ops, false, 2000ULL) == TB376FC_TDDI_OK);
        assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_MODE_EXIT_00);
        assert(hw.spiWrites.size() == 3U);
        assert(hw.spiWrites[0].addr == 0x130950U && hw.spiWrites[0].data[0] == 0x00U);
        assert(hw.spiWrites[1].addr == 0x130951U && hw.spiWrites[1].data[0] == 0xBBU);
        assert(hw.spiWrites[2].addr == 0x130951U && hw.spiWrites[2].data[0] == 0x00U);
        assert(hw.swResetCount == 0U && hw.fwReloadCount == 0U);
    }

    // 5c. Standalone Deep Sleep wake (!dcsAsleep): SPI SW reset 0x55 -> 0x1FB43E (ZERO GPIO 14/189 toggle!)
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.resetCompleteVal = 0x00U;
        hw.fwAlive = false;
        hw.swResetFixesChip = true;
        Tb376fcTddiHwOps ops = hw.ops();

        assert(tb376fcTddiEnterSleep(&st, &ops, false, false, 1000ULL) == TB376FC_TDDI_OK);
        hw.spiWrites.clear();
        assert(tb376fcTddiExitSleep(&st, &ops, false, 2000ULL) == TB376FC_TDDI_OK);
        assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_SW_RESET_55);
        assert(hw.swResetCount == 1U && hw.fwReloadCount == 0U);
        assert(hw.spiWrites.size() == 2U && hw.spiWrites[0].addr == TB376FC_TDDI_SWRST_SIF_ADDR &&
               hw.spiWrites[0].data[0] == TB376FC_TDDI_SWRST_SW_VAL);
        assert(hw.spiWrites[1].addr == TB376FC_TDDI_SUB_CMD_ADDR && hw.spiWrites[1].data[0] == 0x00U);
        assert(!hw.sawForbiddenTlmmWrite);
    }

    // 5c-stale: Deep Sleep ({0x50,0x11}) under DCS-only Stage 3A-2 leaves stale 0x130960==0xA3 while MCU halted!
    // Must reject stale 0xA3 via 0x130951 FW-alive check and recover cleanly via Step 4 SPI-only FW reload!
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.resetCompleteVal = 0xA3U;  // Stale SRAM value from before Deep Sleep!
        hw.fwAlive = false;           // NT36536 MCU still halted in Deep Sleep 0x11!
        hw.swResetFixesChip = false;  // Deep Sleep requires SPI-only bootloader reset + FW reload
        hw.fwReloadSucceeds = true;
        Tb376fcTddiHwOps ops = hw.ops();

        assert(tb376fcTddiEnterSleep(&st, &ops, true, true /*coverClosed -> 0x11*/, 1000ULL) == TB376FC_TDDI_OK);
        assert(st.state == TB376FC_TDDI_STATE_DEEP_SLEEP);
        assert(tb376fcTddiExitSleep(&st, &ops, true /*usedDcs*/, 2000ULL) == TB376FC_TDDI_OK);
        assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_FW_RELOAD);
        assert(hw.swResetCount == 1U && hw.fwReloadCount == 1U);
        assert(st.state == TB376FC_TDDI_STATE_ACTIVE && !tb376fcTddiIsSpiSilenced(&st));
        assert(!hw.sawForbiddenTlmmWrite);
    }

    // 5d. Fallback Step 4 (FW reload) when chip fails to reach 0xA0..0xAF via Steps 1-3
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.resetCompleteVal = 0x00U;
        hw.swResetFixesChip = false;
        hw.fwReloadSucceeds = true;
        Tb376fcTddiHwOps ops = hw.ops();

        assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 1000ULL) == TB376FC_TDDI_OK);
        assert(tb376fcTddiExitSleep(&st, &ops, true, 2000ULL) == TB376FC_TDDI_OK);
        assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_FW_RELOAD);
        assert(hw.swResetCount == 1U && hw.fwReloadCount == 1U);
        assert(st.state == TB376FC_TDDI_STATE_ACTIVE);
    }

    // 5e. 10/10 Automated Sleep/Wake Stress Cycles (alternating LPWG tap-wake, LPWG pwr-wake, Deep Sleep)
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.resetCompleteVal = 0xA3U;
        Tb376fcTddiHwOps ops = hw.ops();

        uint64_t tMs = 10000ULL;
        for (uint32_t c = 0U; c < 10U; ++c) {
            const bool tapEn = (c % 3U != 2U);
            const bool covClosed = (c == 5U);
            assert(tb376fcTddiEnterSleep(&st, &ops, tapEn, covClosed, tMs) == TB376FC_TDDI_OK);
            const uint32_t spiEvBefore = hw.spiReadEventCount;
            const size_t spiWrBefore = hw.spiWrites.size();

            // 10 quiet sleep ticks -> ZERO SPI!
            for (uint32_t k = 0U; k < 10U; ++k) {
                tMs += 80U;
                bool woke = false;
                uint8_t gid = 0U;
                assert(tb376fcTddiStepAsleep(&st, &ops, covClosed, true, 0U, tMs, &woke, &gid) == TB376FC_TDDI_OK);
                assert(!woke);
            }
            assert(hw.spiReadEventCount == spiEvBefore && hw.spiWrites.size() == spiWrBefore);

            // Tap-wake on LPWG cycles (c % 3 == 0)
            if (st.state == TB376FC_TDDI_STATE_LPWG && (c % 3U == 0U)) {
                tMs += 1500U;
                hw.setGesturePacket(static_cast<uint8_t>(TB376FC_TDDI_GESTURE_DOUBLE_CLICK << 3), 0U, 0U, true);
                hw.gpio176IntrStatus = 1U;
                bool woke = false;
                uint8_t gid = 0U;
                assert(tb376fcTddiStepAsleep(&st, &ops, false, true, 0U, tMs, &woke, &gid) == TB376FC_TDDI_OK);
                assert(woke && gid == TB376FC_TDDI_GESTURE_DOUBLE_CLICK);
            }

            tMs += 200U;
            hw.resetPollsSeen = 0U;
            assert(tb376fcTddiExitSleep(&st, &ops, true, tMs) == TB376FC_TDDI_OK);
            assert(st.state == TB376FC_TDDI_STATE_ACTIVE && !tb376fcTddiIsSpiSilenced(&st));
            tMs += 500U;
        }
        assert(st.sleepEnterCount == 10U);
        assert(st.wakeExitCount == 10U);
        assert(st.sleepCancels == 10U);
        assert(st.forbiddenOpRejects == 0U);
        assert(!hw.sawForbiddenTlmmWrite);
    }
}

// Suite 6: Post-GPIO-14-Reset Single-FW-Reload Fast Path & 0xA0 -> [0xA1..0xAF] REK Wait (D3A Fix!)
void testSuite6PostResetSingleFwReload() {
    // 6a. Production TB376FC Wake Path (Deferred Step 2.5c -> Single Step 8 Post-DCS/Video FW Reload
    //     + 0xA0 -> 0xA1..0xAF REK Readiness Wait!):
    //     Step 2.5a (PreReset) -> Step 2.5b (GPIO 14) -> Step 2.5c (NotePostResetDeferred: 0 pre-DCS reloads!)
    //     -> DCS 0x11/0x29 + DSI Video ON -> Step 8 Wake:
    //     Must skip Steps 1-3 (0 VerifyFwAlive, 0 destructive 0x55 SW reset), run STRICTLY 1 FW reload,
    //     then poll 0x130960 every 5 ms across 0xA0 (INIT) until 0xA1 (REK/NORMAL_RUN) before returning!
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.fwAlive = false;  // Real NT36536 normal mode: 0x130951 NEVER turns 0xA0 without TEST_MODE_2!
        hw.resetPendingVal = TB376FC_TDDI_RESET_STATE_INIT;  // 0xA0 while REK running
        hw.resetCompleteVal = 0xA1U;                         // Transitions 0xA0 -> 0xA1 on poll #6 (25 ms)
        hw.resetReadyAfterPolls = 6U;
        Tb376fcTddiHwOps ops = hw.ops();

        assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 1000ULL) == TB376FC_TDDI_OK);
        assert(st.state == TB376FC_TDDI_STATE_LPWG);
        assert(st.postResetDeferredReload == 0U && st.postResetFwLoaded == 0U);

        // Display Step 2.5a (PreReset) + Step 2.5c (Deferred — 0 pre-DCS SPI traffic!)
        assert(tb376fcTddiPreReset(&st, &ops) == TB376FC_TDDI_OK);
        assert(st.state == TB376FC_TDDI_STATE_DEEP_SLEEP);
        assert(st.irqLatchArmed == 0U);
        assert(st.postResetDeferredReload == 0U);
        tb376fcTddiNotePostResetDeferred(&st);
        assert(st.postResetDeferredReload == 1U && st.postResetFwLoaded == 0U);

        // Display Step 8 wake (strictly AFTER DCS 0x11/0x29 + DSI Video ON)
        hw.spiWrites.clear();
        hw.sleepCalls.clear();
        hw.resetPollsSeen = 0U;
        assert(tb376fcTddiExitSleep(&st, &ops, true, 2000ULL) == TB376FC_TDDI_OK);
        assert(st.state == TB376FC_TDDI_STATE_ACTIVE);
        assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_FW_RELOAD);
        assert(st.lastResetState == 0xA1U);  // Waited across 5x 0xA0 polls until 0xA1!
        assert(st.postResetDeferredReload == 0U && st.postResetFwLoaded == 0U);
        assert(st.postResetSkipReloadCount == 1U);
        assert(hw.fwReloadCount == 1U);      // STRICTLY 1 FW reload (post-DCS/video only)!
        assert(hw.swResetCount == 0U);       // ZERO destructive 0x55 SW reset!
        assert(hw.spiWrites.empty());        // ZERO 0x130951 VerifyFwAlive write!
        assert(hw.resetPollsSeen == 6U);
        assert(hw.sleepCalls.size() == 5U);
        for (uint32_t ms : hw.sleepCalls) {
            assert(ms == TB376FC_TDDI_REK_POLL_MS);  // 5 ms fine-grained REK polling!
        }
        assert(!hw.sawForbiddenTlmmWrite);
    }

    // 6b. Explicit pre-loaded Step 2.5c fast path: polls 0x130960 across 0xA0 -> 0xA3 (5 ms step)
    //     and completes with meth=1 and ZERO second FW reload once [0xA1..0xAF] is reached!
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.resetPendingVal = TB376FC_TDDI_RESET_STATE_INIT;  // 0xA0 on polls 1..11
        hw.resetCompleteVal = 0xA3U;                         // Reaches 0xA3 on poll #12 (55 ms)
        hw.resetReadyAfterPolls = 12U;
        hw.fwAlive = false;
        Tb376fcTddiHwOps ops = hw.ops();

        assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 1000ULL) == TB376FC_TDDI_OK);
        assert(tb376fcTddiPreReset(&st, &ops) == TB376FC_TDDI_OK);
        tb376fcTddiNotePostResetFwLoad(&st, true, TB376FC_TDDI_RESET_STATE_INIT);
        assert(st.postResetFwLoaded == 1U && st.postResetDeferredReload == 0U);

        hw.spiWrites.clear();
        hw.sleepCalls.clear();
        hw.resetPollsSeen = 0U;
        assert(tb376fcTddiExitSleep(&st, &ops, true, 2000ULL) == TB376FC_TDDI_OK);
        assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_DCS_RESET_OK);
        assert(st.lastResetState == 0xA3U);
        assert(st.postResetSkipReloadCount == 1U);
        assert(hw.fwReloadCount == 0U && hw.swResetCount == 0U && hw.spiWrites.empty());
        assert(hw.resetPollsSeen == 12U && hw.sleepCalls.size() == 11U);
    }

    // 6c. Live D3A Regression Guard: if pre-loaded Step 2.5c FW stays WEDGED at 0xA0 (INIT) across
    //     all 40 x 5 ms (200 ms) REK polls, MUST NOT accept wedged 0xA0! Skip 0x55 and run Step 4
    //     post-DCS FW reload, then wait for [0xA1..0xAF]!
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.resetPendingVal = TB376FC_TDDI_RESET_STATE_INIT;
        hw.resetCompleteVal = TB376FC_TDDI_RESET_STATE_INIT;  // Frozen at 0xA0!
        hw.fwAlive = false;
        hw.fwReloadSucceeds = true;
        Tb376fcTddiHwOps ops = hw.ops();
        ops.reloadFirmware = [](void *c) -> int {
            auto *m = static_cast<MockTddiHw *>(c);
            m->fwReloadCount++;
            m->resetPendingVal = TB376FC_TDDI_RESET_STATE_INIT;
            m->resetCompleteVal = 0xA2U;
            m->resetPollsSeen = 0U;
            m->resetReadyAfterPolls = 3U;  // Transitions 0xA0 -> 0xA2 after post-DCS reload!
            return 0;
        };

        assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 1000ULL) == TB376FC_TDDI_OK);
        assert(tb376fcTddiPreReset(&st, &ops) == TB376FC_TDDI_OK);
        tb376fcTddiNotePostResetFwLoad(&st, true, TB376FC_TDDI_RESET_STATE_INIT);
        hw.spiWrites.clear();
        hw.sleepCalls.clear();
        assert(tb376fcTddiExitSleep(&st, &ops, true, 2000ULL) == TB376FC_TDDI_OK);
        assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_FW_RELOAD);
        assert(st.lastResetState == 0xA2U);  // Recovered into NORMAL_RUN [0xA1..0xAF]!
        assert(st.postResetSkipReloadCount == 0U);
        assert(st.postResetFwLoaded == 0U);
        assert(hw.swResetCount == 0U);       // Never wrote destructive 0x55!
        assert(hw.fwReloadCount == 1U);
    }

    // 6d. Fail-safe: if 0x130960 crashes to 0xFE during on_cmds after Step 2.5c, skip 0x55 and run Step 4 reload!
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.resetCompleteVal = 0xFEU;
        hw.fwAlive = false;
        hw.fwReloadSucceeds = true;
        Tb376fcTddiHwOps ops = hw.ops();
        ops.reloadFirmware = [](void *c) -> int {
            auto *m = static_cast<MockTddiHw *>(c);
            m->fwReloadCount++;
            m->resetCompleteVal = 0xA1U;
            m->resetPollsSeen = 0U;
            m->resetReadyAfterPolls = 1U;
            return 0;
        };

        assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 1000ULL) == TB376FC_TDDI_OK);
        assert(tb376fcTddiPreReset(&st, &ops) == TB376FC_TDDI_OK);
        tb376fcTddiNotePostResetFwLoad(&st, true, TB376FC_TDDI_RESET_STATE_INIT);
        hw.spiWrites.clear();
        assert(tb376fcTddiExitSleep(&st, &ops, true, 2000ULL) == TB376FC_TDDI_OK);
        assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_FW_RELOAD);
        assert(st.lastResetState == 0xA1U);
        assert(st.postResetSkipReloadCount == 0U);
        assert(st.postResetFwLoaded == 0U);
        assert(hw.swResetCount == 0U);
        assert(hw.fwReloadCount == 1U);
    }

    // 6e. If Step 2.5c reload failed (ok=false), Step 8 wake must fall back to Step 4 FW reload.
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.resetCompleteVal = 0x00U;
        hw.fwAlive = false;
        hw.fwReloadSucceeds = true;
        Tb376fcTddiHwOps ops = hw.ops();

        assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 1000ULL) == TB376FC_TDDI_OK);
        assert(tb376fcTddiPreReset(&st, &ops) == TB376FC_TDDI_OK);
        tb376fcTddiNotePostResetFwLoad(&st, false, 0U);
        assert(st.postResetFwLoaded == 0U && st.postResetDeferredReload == 0U);
        assert(tb376fcTddiExitSleep(&st, &ops, true, 2000ULL) == TB376FC_TDDI_OK);
        assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_FW_RELOAD);
        assert(hw.fwReloadCount == 1U);
        assert(st.postResetSkipReloadCount == 0U);
    }

    // 6f. 6/6 Multi-cycle LPWG (Double-Click 0x0F + Pen-Tap 0x19) & Cover-Closed Deep Sleep:
    //     Production deferred path: STRICTLY 1 FW reload per cycle (Step 8 post-DCS/video only),
    //     0 pre-DCS reloads, 0 0x55 SW resets, 0 flag leakage, every wake reaches [0xA1..0xAF]!
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.fwAlive = false;
        Tb376fcTddiHwOps ops = hw.ops();
        ops.reloadFirmware = [](void *c) -> int {
            auto *m = static_cast<MockTddiHw *>(c);
            m->fwReloadCount++;
            m->resetPendingVal = TB376FC_TDDI_RESET_STATE_INIT;
            m->resetCompleteVal = 0xA3U;
            m->resetPollsSeen = 0U;
            m->resetReadyAfterPolls = 4U;  // 0xA0 -> 0xA3 in 15 ms!
            return 0;
        };

        uint64_t tMs = 5000ULL;
        for (uint32_t c = 0U; c < 6U; ++c) {
            const bool covClosed = (c % 3U == 2U);
            assert(tb376fcTddiEnterSleep(&st, &ops, true, covClosed, tMs) == TB376FC_TDDI_OK);
            assert(st.postResetFwLoaded == 0U && st.postResetDeferredReload == 0U);
            if (!covClosed) {
                tMs += 1500U;
                const uint8_t wantGid = (c % 3U == 0U)
                                            ? TB376FC_TDDI_GESTURE_DOUBLE_CLICK
                                            : TB376FC_TDDI_GESTURE_PEN_TAP;
                hw.setGesturePacket(static_cast<uint8_t>(wantGid << 3), 0U, 0U, true);
                hw.gpio176IntrStatus = 1U;
                bool woke = false;
                uint8_t gid = 0U;
                assert(tb376fcTddiStepAsleep(&st, &ops, false, true, 0U, tMs, &woke, &gid) == TB376FC_TDDI_OK);
                assert(woke && gid == wantGid);
            }
            // Display Step 2.5a -> 2.5b -> 2.5c (deferred, 0 SPI) -> DCS 0x11/0x29 + Video -> Step 8 wake
            assert(tb376fcTddiPreReset(&st, &ops) == TB376FC_TDDI_OK);
            tb376fcTddiNotePostResetDeferred(&st);
            tMs += 200U;
            assert(tb376fcTddiExitSleep(&st, &ops, true, tMs) == TB376FC_TDDI_OK);
            assert(st.state == TB376FC_TDDI_STATE_ACTIVE);
            assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_FW_RELOAD);
            assert(st.lastResetState == 0xA3U);
            assert(st.postResetFwLoaded == 0U && st.postResetDeferredReload == 0U);
            tMs += 500U;
        }
        assert(hw.fwReloadCount == 6U);  // Strictly 1 reload per cycle (6/6)!
        assert(hw.swResetCount == 0U);
        assert(st.postResetSkipReloadCount == 6U);
        assert(st.lpwgWakeCount == 4U);
        assert(st.wakeExitCount == 6U);
        assert(!hw.sawForbiddenTlmmWrite);
    }

    // 6g. Fail-safe: stale 0xA0 from Step 2.5c MUST NOT bypass Step 4 reload when live SPI reads fail
    //     or when ops->spiRead8 == nullptr; and PreReset from ACTIVE transitions to DEEP_SLEEP cleanly!
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.fwAlive = false;
        hw.fwReloadSucceeds = true;
        Tb376fcTddiHwOps ops = hw.ops();

        assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 1000ULL) == TB376FC_TDDI_OK);
        assert(tb376fcTddiPreReset(&st, &ops) == TB376FC_TDDI_OK);
        tb376fcTddiNotePostResetFwLoad(&st, true, TB376FC_TDDI_RESET_STATE_INIT);
        assert(st.lastResetState == TB376FC_TDDI_RESET_STATE_INIT);

        hw.spiRead8Fail = true;
        assert(tb376fcTddiExitSleep(&st, &ops, true, 2000ULL) == TB376FC_TDDI_OK);
        assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_FW_RELOAD);
        assert(st.lastResetState == 0U);
        assert(st.postResetSkipReloadCount == 0U);
        assert(st.postResetFwLoaded == 0U);
        assert(hw.swResetCount == 0U);
        assert(hw.fwReloadCount == 1U);

        // spiRead8 == nullptr fail-safe
        hw.spiRead8Fail = false;
        hw.fwReloadCount = 0U;
        assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 3000ULL) == TB376FC_TDDI_OK);
        assert(tb376fcTddiPreReset(&st, &ops) == TB376FC_TDDI_OK);
        tb376fcTddiNotePostResetFwLoad(&st, true, TB376FC_TDDI_RESET_STATE_INIT);
        ops.spiRead8 = nullptr;
        assert(tb376fcTddiExitSleep(&st, &ops, true, 4000ULL) == TB376FC_TDDI_OK);
        assert(st.lastResumeMethod == TB376FC_TDDI_RESUME_FW_RELOAD);
        assert(st.lastResetState == 0U);
        assert(st.postResetFwLoaded == 0U);
        assert(hw.swResetCount == 0U && hw.fwReloadCount == 1U);

        // PreReset called from ACTIVE (e.g. after earlier sleep SPI failure) must silence SPI & reload!
        ops = hw.ops();
        hw.fwReloadCount = 0U;
        hw.resetCompleteVal = 0xA1U;
        hw.resetReadyAfterPolls = 1U;
        assert(st.state == TB376FC_TDDI_STATE_ACTIVE);
        assert(tb376fcTddiPreReset(&st, &ops) == TB376FC_TDDI_OK);
        assert(st.state == TB376FC_TDDI_STATE_DEEP_SLEEP);
        tb376fcTddiNotePostResetDeferred(&st);
        assert(tb376fcTddiExitSleep(&st, &ops, true, 5000ULL) == TB376FC_TDDI_OK);
        assert(st.state == TB376FC_TDDI_STATE_ACTIVE && st.lastResetState == 0xA1U);
        assert(hw.fwReloadCount == 1U && hw.swResetCount == 0U);
    }
}

// Suite 7: TOUCH-SLEEP-01 S2Idle interruptible poll backoff cadence matrix
void testSuite7SleepPollCadence() {
    assert(TB376FC_TDDI_LPWG_POLL_MS == 250U);
    assert(TB376FC_TDDI_DEEP_SLEEP_POLL_MS == 5000U);
    assert(tb376fcTddiSleepPollMs(nullptr, false, true) == 5000U);

    Tb376fcTddiLpwgState st;
    tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);

    // Active LPWG + cover open + tap-wake ON -> 250 ms (GPIO176 INTR_ENABLE=0 W0C latch poll)
    st.state = TB376FC_TDDI_STATE_LPWG;
    assert(tb376fcTddiSleepPollMs(&st, false, true) == 250U);
    // Smart Cover closed during LPWG -> drops immediately to 5000 ms (0.2 Hz, instant wake via IOLockWakeup)
    assert(tb376fcTddiSleepPollMs(&st, true, true) == 5000U);
    // Tap-wake disabled during LPWG -> 5000 ms
    assert(tb376fcTddiSleepPollMs(&st, false, false) == 5000U);
    assert(tb376fcTddiSleepPollMs(&st, true, false) == 5000U);

    // Deep Sleep ({0x50,0x11}) -> ALWAYS 5000 ms regardless of cover/tap flags
    st.state = TB376FC_TDDI_STATE_DEEP_SLEEP;
    assert(tb376fcTddiSleepPollMs(&st, false, true) == 5000U);
    assert(tb376fcTddiSleepPollMs(&st, true, true) == 5000U);
    assert(tb376fcTddiSleepPollMs(&st, false, false) == 5000U);

    // Sleep-entering & ACTIVE-transition: 250 ms in LPWG mode when cover open & tap-wake ON
    // (prevents 5.0 s Tap-to-Wake / Pen-Tap-to-Wake stall if pollLoop sleeps mid-enterSleep!),
    // dropping to 5000 ms when cover closed, tap-wake OFF, or force-deep-sleep / OFF mode.
    st.state = TB376FC_TDDI_STATE_SLEEP_ENTERING;
    assert(tb376fcTddiSleepPollMs(&st, false, true) == 250U);
    assert(tb376fcTddiSleepPollMs(&st, true, true) == 5000U);
    assert(tb376fcTddiSleepPollMs(&st, false, false) == 5000U);
    st.state = TB376FC_TDDI_STATE_ACTIVE;
    assert(tb376fcTddiSleepPollMs(&st, false, true) == 250U);
    assert(tb376fcTddiSleepPollMs(&st, true, true) == 5000U);
    assert(tb376fcTddiSleepPollMs(&st, false, false) == 5000U);

    Tb376fcTddiLpwgState forceDsSt;
    tb376fcTddiLpwgInit(&forceDsSt, TB376FC_TDDI_LPWG_MODE_FORCE_DEEP_SLEEP);
    forceDsSt.state = TB376FC_TDDI_STATE_SLEEP_ENTERING;
    assert(tb376fcTddiSleepPollMs(&forceDsSt, false, true) == 5000U);
    forceDsSt.state = TB376FC_TDDI_STATE_ACTIVE;
    assert(tb376fcTddiSleepPollMs(&forceDsSt, false, true) == 5000U);

    Tb376fcTddiLpwgState offSt;
    tb376fcTddiLpwgInit(&offSt, TB376FC_TDDI_LPWG_MODE_OFF);
    offSt.state = TB376FC_TDDI_STATE_SLEEP_ENTERING;
    assert(tb376fcTddiSleepPollMs(&offSt, false, true) == 5000U);

    // TOUCH-SLEEP-02: True 0 Hz indefinite S2Idle park predicate
    //   - LPWG enabled: ONLY hardware DEEP_SLEEP ({0x50,0x11}) parks indefinitely;
    //     active LPWG / SLEEP_ENTERING / WAKING / ACTIVE stay finite!
    assert(tb376fcTddiShouldSleepIndefinitely(true, TB376FC_TDDI_STATE_DEEP_SLEEP, true,  true, false, false));
    assert(tb376fcTddiShouldSleepIndefinitely(true, TB376FC_TDDI_STATE_DEEP_SLEEP, false, true, false, false));
    assert(!tb376fcTddiShouldSleepIndefinitely(true, TB376FC_TDDI_STATE_LPWG, true, true, false, false));
    assert(!tb376fcTddiShouldSleepIndefinitely(true, TB376FC_TDDI_STATE_SLEEP_ENTERING, true, true, false, false));
    assert(!tb376fcTddiShouldSleepIndefinitely(true, TB376FC_TDDI_STATE_WAKING, true, true, false, false));
    assert(!tb376fcTddiShouldSleepIndefinitely(true, TB376FC_TDDI_STATE_ACTIVE, true, true, false, false));
    //   - LPWG disabled: indefinite ONLY when tap-to-wake is disabled
    assert(tb376fcTddiShouldSleepIndefinitely(false, TB376FC_TDDI_STATE_ACTIVE, false, true, false, false));
    assert(!tb376fcTddiShouldSleepIndefinitely(false, TB376FC_TDDI_STATE_ACTIVE, true, true, false, false));
    //   - Safety gates: unlinked display sym, display awake, or boot HID/stylus sync pending -> NEVER indefinite
    assert(!tb376fcTddiShouldSleepIndefinitely(true, TB376FC_TDDI_STATE_DEEP_SLEEP, true, false, false, false));
    assert(!tb376fcTddiShouldSleepIndefinitely(true, TB376FC_TDDI_STATE_DEEP_SLEEP, true, true, true, false));
    assert(!tb376fcTddiShouldSleepIndefinitely(true, TB376FC_TDDI_STATE_DEEP_SLEEP, true, true, false, true));

    // Transient WAKING -> 10 ms defensive fallback
    st.state = TB376FC_TDDI_STATE_WAKING;
    assert(tb376fcTddiSleepPollMs(&st, false, true) == TB376FC_TDDI_RESUME_POLL_MS);
}

// Suite 8: TOUCH-POLISH-01 Active cadence (4 ms / 250 Hz default) + GPIO 176 active edge-latch gating
void testSuite8ActivePolishCadenceAndLatch() {
    assert(TB376FC_TOUCH_ACTIVE_POLL_DEFAULT_MS == 4U);

    // 1. Active latch arming preserves upper bits, routes INTR_TARGET=APPS(3), sets DUAL_EDGE|POL|RAW_STATUS,
    //    keeps INTR_ENABLE=0 (ZERO GIC IRQ!), and W0C-clears INTR_STATUS!
    {
        MockTddiHw hw;
        hw.gpio176IntrCfg = 0x00000741U;    // Reset TARGET=7, upper bit 6=1, INTR_ENABLE=1
        hw.gpio176IntrStatus = 1U;          // Pre-existing latched edge
        Tb376fcTddiHwOps ops = hw.ops();
        uint32_t armedCfg = 0U;
        assert(tb376fcTddiArmGpio176ActiveLatch(&ops, &armedCfg) == TB376FC_TDDI_OK);
        assert((armedCfg & TB376FC_TDDI_TLMM_INTR_ENABLE_BIT) == 0U);
        assert((armedCfg & TB376FC_TDDI_TLMM_INTR_TARGET_MASK) == TB376FC_TDDI_TLMM_INTR_TARGET_APPS);
        assert((armedCfg & TB376FC_TDDI_TLMM_INTR_LOW5_MASK) == 0x1EU);
        assert((armedCfg & 0x00000040U) == 0x00000040U); // Upper bit 6 preserved -> 0x35e!
        assert(armedCfg == 0x0000035EU);
        assert(hw.gpio176IntrStatus == 0U); // W0C cleared!
        assert(!hw.sawForbiddenTlmmWrite);
        assert(tb376fcTddiArmGpio176ActiveLatch(nullptr, &armedCfg) == TB376FC_TDDI_ERR_PARAM);
    }

    // 2. Unproven latch / irqGate=0: 4 ms active (250 Hz), 4 ms cooldown / 16 ms fallback, 16 ms idle / 16 ms fallback
    {
        uint32_t slp = 0U;
        uint64_t fb = 0ULL;
        tb376fcTddiComputeActiveCadence(4U, true, false, true, false, &slp, &fb);
        assert(slp == 4U && fb == 4000ULL);
        tb376fcTddiComputeActiveCadence(2U, true, false, false, true, &slp, &fb);
        assert(slp == 2U && fb == 4000ULL);
        tb376fcTddiComputeActiveCadence(4U, false, true, true, false, &slp, &fb);
        assert(slp == 4U && fb == 16000ULL);
        tb376fcTddiComputeActiveCadence(4U, false, false, true, false, &slp, &fb);
        assert(slp == 16U && fb == 16000ULL);
    }

    // 3. Proven latch + irqGate=1: 4 ms active / 8 ms fallback (-50% finger SPI), 8 ms cooldown / 32 ms fallback,
    //    16 ms idle / 64 ms fallback (-75% idle screen-ON SPI DMA!)
    {
        uint32_t slp = 0U;
        uint64_t fb = 0ULL;
        tb376fcTddiComputeActiveCadence(4U, true, false, true, true, &slp, &fb);
        assert(slp == 4U && fb == 8000ULL);
        tb376fcTddiComputeActiveCadence(4U, false, true, true, true, &slp, &fb);
        assert(slp == 8U && fb == 32000ULL);
        tb376fcTddiComputeActiveCadence(4U, false, false, true, true, &slp, &fb);
        assert(slp == 16U && fb == 64000ULL);
        // Clamp bounds [1..8] ms
        tb376fcTddiComputeActiveCadence(0U, true, false, false, false, &slp, &fb);
        assert(slp == 1U && fb == 4000ULL);
        tb376fcTddiComputeActiveCadence(99U, true, false, false, false, &slp, &fb);
        assert(slp == 8U && fb == 8000ULL);
    }
}

// Suite 9: RC6 Companion Guard — Zero spurious wake(poll) across (dcs_asleep=1, panel_powered=1)
//          sleep-teardown window & sleep(disp) pre-Step-3 race, while keeping clean real display wake!
void testSuite9Rc6SleepTeardownGuard() {
    // 1. Exhaustive 8-state truth table for tb376fcTddiIsDisplayLiveAwake(panelPowered, dcsAsleep, dsiUlps)
    assert(tb376fcTddiIsDisplayLiveAwake(true, false, false));
    assert(!tb376fcTddiIsDisplayLiveAwake(true, true, false));   // sleep teardown: dcs_asleep=1, panel=1!
    assert(!tb376fcTddiIsDisplayLiveAwake(true, true, true));    // ULPS teardown: dcs=1, ulps=1, panel=1!
    assert(!tb376fcTddiIsDisplayLiveAwake(true, false, true));   // DSI ULPS active!
    assert(!tb376fcTddiIsDisplayLiveAwake(false, false, false)); // Stage-OFF display asleep
    assert(!tb376fcTddiIsDisplayLiveAwake(false, true, false));
    assert(!tb376fcTddiIsDisplayLiveAwake(false, true, true));
    assert(!tb376fcTddiIsDisplayLiveAwake(false, false, true));

    // 2. Defensive null / OFF / ACTIVE checks
    {
        Tb376fcTddiLpwgState offSt;
        tb376fcTddiLpwgInit(&offSt, TB376FC_TDDI_LPWG_MODE_OFF);
        assert(!tb376fcTddiShouldPollWake(nullptr, true, false, false, false, true));
        assert(!tb376fcTddiShouldPollWake(&offSt, true, false, false, false, true));

        Tb376fcTddiLpwgState actSt;
        tb376fcTddiLpwgInit(&actSt, TB376FC_TDDI_LPWG_MODE_LPWG);
        assert(actSt.state == TB376FC_TDDI_STATE_ACTIVE);
        assert(!tb376fcTddiShouldPollWake(&actSt, true, false, false, false, true));
    }

    // 3. Exact R3 live sequence across 4 cycles (Cover-Closed Deep Sleep 0x11 + Cover-Open LPWG 0x13):
    //    Reproduces every sub-window of NativeLegacyDisplay RC6 sleep + wake:
    //      S1: inside 50 ms enterTddiLpwgSleep("disp") (panel=1, dcs=0, dispSleepPending=1, state=SLEEP_ENTERING)
    //      S2: post-unlock gap before Display Step 3 sets dcs_asleep=1 (panel=1, dcs=0, dispSleepPending=1)
    //      S3: ~160 ms ULPS sleep teardown (panel=1, dcs=1, ulps=0->1) — tested BOTH with dispSleepPending=0 & =1!
    //      S4: steady S2Idle (panel=0, dcs=1, ulps=1)
    //      W1..W3: wake Steps 1..6 where Step 5 sets panel=1 while dcs=1
    //      W4: Step 7 clears dcs=0 microseconds before Step 8 touchOnWake
    //      W5: Step 8 onDisplayWakeHook() -> dispWakeRequested=1, dispSleepPending=0 -> wakes cleanly!
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.fwAlive = false;
        Tb376fcTddiHwOps ops = hw.ops();
        ops.reloadFirmware = [](void *c) -> int {
            auto *m = static_cast<MockTddiHw *>(c);
            m->fwReloadCount++;
            m->resetPendingVal = TB376FC_TDDI_RESET_STATE_INIT;
            m->resetCompleteVal = 0xA1U;
            m->resetPollsSeen = 0U;
            m->resetReadyAfterPolls = 3U;
            return 0;
        };

        uint64_t tMs = 10000ULL;
        for (uint32_t c = 0U; c < 4U; ++c) {
            const bool covClosed = (c % 2U == 0U);
            bool panelPowered = true;
            bool dcsAsleep = false;
            bool dsiUlps = false;
            bool dispSleepPending = false;
            bool dispWakeRequested = false;

            // Display Step 2: onDisplaySleepHook() sets dispSleepPending=1, dispWakeRequested=0 BEFORE sleep
            dispWakeRequested = false;
            dispSleepPending = true;

            // Window S1: Mid-enterTddiLpwgSleep("disp") while panel=1, dcs=0, state=SLEEP_ENTERING
            st.state = TB376FC_TDDI_STATE_SLEEP_ENTERING;
            assert(!tb376fcTddiShouldPollWake(&st, panelPowered, dcsAsleep, dsiUlps,
                                              dispSleepPending, dispWakeRequested));
            st.state = TB376FC_TDDI_STATE_ACTIVE;  // Reset for real enterSleep call

            assert(tb376fcTddiEnterSleep(&st, &ops, true, covClosed, tMs) == TB376FC_TDDI_OK);
            assert(st.state == (covClosed ? TB376FC_TDDI_STATE_DEEP_SLEEP : TB376FC_TDDI_STATE_LPWG));
            const uint32_t fwReloadsAfterSleep = hw.fwReloadCount;
            const uint32_t wakesAfterSleep = st.wakeExitCount;

            // Window S2: Post-unlock gap right after sleep(disp) returns, BEFORE Display Step 3 sets dcs_asleep=1
            assert(!tb376fcTddiShouldPollWake(&st, panelPowered, dcsAsleep, dsiUlps,
                                              dispSleepPending, dispWakeRequested));

            // Window S3: ~160 ms RC6 ULPS sleep-teardown window: dcs_asleep=1, panel_powered=1!
            // Must reject wake(poll) even if dispSleepPending were false OR dispWakeRequested were true!
            dcsAsleep = true;
            for (uint32_t tick = 0U; tick < 20U; ++tick) {
                if (tick == 12U) {
                    dsiUlps = true;  // Display Step 6 enters DSI ULPS while panel_powered still 1!
                }
                assert(!tb376fcTddiIsDisplayLiveAwake(panelPowered, dcsAsleep, dsiUlps));
                assert(!tb376fcTddiShouldPollWake(&st, panelPowered, dcsAsleep, dsiUlps, false, false));
                assert(!tb376fcTddiShouldPollWake(&st, panelPowered, dcsAsleep, dsiUlps, true, false));
                assert(!tb376fcTddiShouldPollWake(&st, panelPowered, dcsAsleep, dsiUlps, false, true));
                bool woke = false;
                uint8_t gid = 0U;
                tMs += 8U;
                assert(tb376fcTddiStepAsleep(&st, &ops, covClosed, dcsAsleep || dsiUlps,
                                             0U, tMs, &woke, &gid) == TB376FC_TDDI_OK);
                assert(!woke);
            }
            assert(st.sawDcsAsleep == 1U);
            assert(hw.fwReloadCount == fwReloadsAfterSleep);  // ZERO spurious SPI fw-reload!
            assert(st.wakeExitCount == wakesAfterSleep);      // ZERO spurious wake(poll)!

            // Window S4: RC6 finishes ULPS sleep -> panel_powered=0
            panelPowered = false;
            assert(!tb376fcTddiShouldPollWake(&st, panelPowered, dcsAsleep, dsiUlps,
                                              dispSleepPending, dispWakeRequested));

            // Display Wake Steps 2..6: ULPS exit -> PreReset -> PostResetDeferred -> Step 5 panel=1 (dcs still 1!)
            dsiUlps = false;
            assert(tb376fcTddiPreReset(&st, &ops) == TB376FC_TDDI_OK);
            tb376fcTddiNotePostResetDeferred(&st);
            panelPowered = true;  // Step 5 restores panel_powered=1 while dcs_asleep=1!
            assert(!tb376fcTddiIsDisplayLiveAwake(panelPowered, dcsAsleep, dsiUlps));
            assert(!tb376fcTddiShouldPollWake(&st, panelPowered, dcsAsleep, dsiUlps, false, false));
            assert(!tb376fcTddiShouldPollWake(&st, panelPowered, dcsAsleep, dsiUlps, true, false));

            // Display Wake Step 7: dcs_asleep=0 (1 us before Step 8 onDisplayWakeHook)
            dcsAsleep = false;
            assert(tb376fcTddiIsDisplayLiveAwake(panelPowered, dcsAsleep, dsiUlps));
            assert(!tb376fcTddiShouldPollWake(&st, panelPowered, dcsAsleep, dsiUlps,
                                              dispSleepPending, dispWakeRequested));

            // Display Wake Step 8: onDisplayWakeHook() sets dispWakeRequested=1 then clears dispSleepPending=0
            dispWakeRequested = true;
            // Even in the 1-instruction window between the two atomic stores, should wake cleanly as "disp"!
            assert(tb376fcTddiShouldPollWake(&st, panelPowered, dcsAsleep, dsiUlps,
                                             dispSleepPending, dispWakeRequested));
            dispSleepPending = false;
            assert(tb376fcTddiShouldPollWake(&st, panelPowered, dcsAsleep, dsiUlps,
                                             dispSleepPending, dispWakeRequested));

            tMs += 200U;
            assert(tb376fcTddiExitSleep(&st, &ops, true, tMs) == TB376FC_TDDI_OK);
            assert(st.state == TB376FC_TDDI_STATE_ACTIVE);
            assert(st.lastResetState == 0xA1U);
            assert(hw.fwReloadCount == fwReloadsAfterSleep + 1U);  // Strictly 1 real wake reload!
            assert(st.wakeExitCount == wakesAfterSleep + 1U);
            assert(!tb376fcTddiShouldPollWake(&st, panelPowered, dcsAsleep, dsiUlps,
                                              dispSleepPending, dispWakeRequested));
            tMs += 500U;
        }
        assert(st.sleepEnterCount == 4U);
        assert(st.wakeExitCount == 4U);
        assert(hw.fwReloadCount == 4U);
        assert(hw.swResetCount == 0U);
    }

    // 4. Standalone Stage-OFF Display (no sleep(disp)/wake(disp) hooks, dispSleepPending=false):
    //    Still wakes cleanly via wake(poll) when panel_powered transitions 0 -> 1 with dcs_asleep=0!
    {
        Tb376fcTddiLpwgState st;
        tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
        MockTddiHw hw;
        hw.resetCompleteVal = 0xA3U;
        Tb376fcTddiHwOps ops = hw.ops();

        assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 50000ULL) == TB376FC_TDDI_OK);
        assert(!tb376fcTddiShouldPollWake(&st, false, false, false, false, false));
        assert(!tb376fcTddiShouldPollWake(&st, true, true, false, false, false));
        assert(tb376fcTddiShouldPollWake(&st, true, false, false, false, false));
        assert(tb376fcTddiExitSleep(&st, &ops, false, 51000ULL) == TB376FC_TDDI_OK);
        assert(st.state == TB376FC_TDDI_STATE_ACTIVE);
    }
}

void testSuite10CoverOpenHoldoff() {
    // 1. Local cover-open edge tracker enforces an exact 600 ms holdoff window on closed -> open.
    Tb376fcTddiCoverHoldoffState h{};
    assert(!tb376fcTddiCoverHoldoffTrack(&h, false, 1000ULL));
    assert(!tb376fcTddiCoverHoldoffTrack(&h, true, 2000ULL));
    assert(h.lastCoverClosed == 1U);
    assert(tb376fcTddiCoverHoldoffTrack(&h, false, 3000ULL));
    assert(tb376fcTddiCoverHoldoffTrack(&h, false, 3599ULL));
    assert(!tb376fcTddiCoverHoldoffTrack(&h, false, 3600ULL));
    assert(!tb376fcTddiCoverHoldoffTrack(&h, false, 4000ULL));
    // Re-closing resets cleanly; reopening starts a fresh 600 ms holdoff window.
    assert(!tb376fcTddiCoverHoldoffTrack(&h, true, 5000ULL));
    assert(tb376fcTddiCoverHoldoffTrack(&h, false, 6000ULL));
    assert(!tb376fcTddiCoverHoldoffTrack(&h, true, 6200ULL));
    assert(tb376fcTddiCoverHoldoffTrack(&h, false, 7000ULL));
    assert(tb376fcTddiCoverHoldoffTrack(&h, false, 7599ULL));
    assert(!tb376fcTddiCoverHoldoffTrack(&h, false, 7600ULL));

    // 2. LPWG asleep step suppresses gesture power injection during the 600 ms cover-open holdoff:
    //    GPIO 176 latch is W0C-cleared, 0 SPI event reads, 0 power wakes; wakes normally after holdoff.
    Tb376fcTddiLpwgState st;
    tb376fcTddiLpwgInit(&st, TB376FC_TDDI_LPWG_MODE_LPWG);
    MockTddiHw hw;
    Tb376fcTddiHwOps ops = hw.ops();
    assert(tb376fcTddiEnterSleep(&st, &ops, true, false, 10000ULL) == TB376FC_TDDI_OK);

    Tb376fcTddiCoverHoldoffState holdoff{};
    assert(!tb376fcTddiCoverHoldoffTrack(&holdoff, true, 11000ULL));

    // Cover opens at t=12000ms; folio lift triggers a valid double-click pulse on GPIO 176 at t=12200ms
    hw.setGesturePacket(static_cast<uint8_t>(TB376FC_TDDI_GESTURE_DOUBLE_CLICK << 3), 0U, 0U, true);
    bool woke = false;
    uint8_t gid = 0U;
    assert(tb376fcTddiCoverHoldoffTrack(&holdoff, false, 12000ULL));
    hw.gpio176IntrStatus = 1U;
    assert(tb376fcTddiStepAsleepEx(
               &st, &ops, false, tb376fcTddiCoverHoldoffTrack(&holdoff, false, 12200ULL),
               true, 0U, 12200ULL, &woke, &gid) == TB376FC_TDDI_OK);
    assert(!woke && gid == 0U && hw.gpio176IntrStatus == 0U);
    assert(hw.spiReadEventCount == 0U && hw.powerWakeCount == 0U && st.coverHoldoffIgnoredCount == 1U);

    // Still suppressed at t=12599ms
    hw.gpio176IntrStatus = 1U;
    assert(tb376fcTddiStepAsleepEx(
               &st, &ops, false, tb376fcTddiCoverHoldoffTrack(&holdoff, false, 12599ULL),
               true, 0U, 12599ULL, &woke, &gid) == TB376FC_TDDI_OK);
    assert(!woke && hw.gpio176IntrStatus == 0U && hw.spiReadEventCount == 0U);
    assert(hw.powerWakeCount == 0U && st.coverHoldoffIgnoredCount == 2U);

    // After 600 ms holdoff expires (t=12600ms), a fresh intentional tap wakes normally!
    hw.gpio176IntrStatus = 1U;
    assert(tb376fcTddiStepAsleepEx(
               &st, &ops, false, tb376fcTddiCoverHoldoffTrack(&holdoff, false, 12600ULL),
               true, 0U, 12600ULL, &woke, &gid) == TB376FC_TDDI_OK);
    assert(woke && gid == TB376FC_TDDI_GESTURE_DOUBLE_CLICK);
    assert(hw.spiReadEventCount == 1U && hw.powerWakeCount == 1U && st.lpwgWakeCount == 1U);
}

// Suite 11: Apps RSC DRV2 Active TCS Oryon-safe polling, slot reclaim & error-path cleanup
void testSuite11RpmhActiveTcs() {
    struct MockRscV3 {
        uint32_t rscId = 0x00030000U;  // RSC v3.0
        uint32_t irqEnable = 0x00000055U;
        uint32_t irqStatus = 0U;
        uint32_t irqClearedMask = 0U;
        uint32_t status[2] = {1U, 1U};
        uint32_t control[2] = {0U, 0U};
        uint32_t cmdEnable[2] = {0U, 0U};
        uint32_t waitForCmpl[2] = {0U, 0U};
        uint32_t cmdStatus[2][3] = {{0U, 0U, 0U}, {0U, 0U, 0U}};

        bool triggered = false;
        uint32_t triggeredTcs = 0xffffffffU;
        uint32_t firstDelayAfterTriggerUs = 0U;
        uint32_t statusReadsAfterTrigger = 0U;
        bool sawEarlyCmdEnableClear = false;
        bool sawFiveUsConfirmDelay = false;
        bool concurrentVoterSetBit3 = false;
        bool freezeControl = false;
        uint32_t completeAfterStatusReads = 5U;

        static uint32_t rd(void *c, uint32_t off) {
            auto *m = static_cast<MockRscV3 *>(c);
            if (off == 0x0U) return m->rscId;
            const uint32_t base = TB376FC_APPS_RSC_DRV2_TCS_OFFSET;
            if (off == base + 0x000U) return m->irqEnable;
            if (off == base + 0x004U) return m->irqStatus;
            for (uint32_t t = 0U; t < 2U; ++t) {
                const uint32_t tb = base + t * TB376FC_APPS_RSC_DRV2_TCS_DISTANCE;
                if (off == tb + 0x020U) return m->waitForCmpl[t];
                if (off == tb + 0x024U) return m->control[t];
                if (off == tb + 0x028U) {
                    if (m->triggered && t == m->triggeredTcs) {
                        m->statusReadsAfterTrigger++;
                        if (m->statusReadsAfterTrigger == 1U) {
                            // Stale pre-trigger IDLE while commands are still ISSUED (in-flight).
                            m->cmdStatus[t][0] = TB376FC_RPMH_CMD_STAT_ISSUED;
                            m->cmdStatus[t][1] = TB376FC_RPMH_CMD_STAT_ISSUED;
                            m->cmdStatus[t][2] = TB376FC_RPMH_CMD_STAT_ISSUED;
                            return 1U;
                        }
                        if (m->statusReadsAfterTrigger < m->completeAfterStatusReads) {
                            // Still in flight (status=1 but unconfirmed or status=0).
                            m->cmdStatus[t][0] = 0U;
                            m->cmdStatus[t][1] = 0U;
                            m->cmdStatus[t][2] = 0U;
                            return (m->statusReadsAfterTrigger == 2U) ? 1U : 0U;
                        }
                        // Completed cleanly! Match real SM8735P RSC v3.0 silicon: only wait-flagged
                        // commands set COMPL; fire-and-forget (CN0, wait=false) stays ISSUED only.
                        m->irqStatus |= (1U << t);
                        for (uint32_t i = 0U; i < 3U; ++i) {
                            m->cmdStatus[t][i] = TB376FC_RPMH_CMD_STAT_ISSUED |
                                (((m->waitForCmpl[t] & (1U << i)) != 0U) ? TB376FC_RPMH_CMD_STAT_COMPL : 0U);
                        }
                        return 1U;
                    }
                    return m->status[t];
                }
                if (off == tb + 0x02cU) return m->cmdEnable[t];
                for (uint32_t i = 0U; i < 3U; ++i) {
                    if (off == tb + 0x040U + i * 0x018U) return m->cmdStatus[t][i];
                }
            }
            return 0U;
        }

        static void wr(void *c, uint32_t off, uint32_t val) {
            auto *m = static_cast<MockRscV3 *>(c);
            const uint32_t base = TB376FC_APPS_RSC_DRV2_TCS_OFFSET;
            if (off == base + 0x000U) {
                m->irqEnable = val;
                if (!m->concurrentVoterSetBit3 && (val & 1U) == 0U) {
                    // Simulate concurrent Display/Audio voter enabling TCS bit 3 while our TCS is masked.
                    m->irqEnable |= (1U << 3);
                    m->concurrentVoterSetBit3 = true;
                }
                return;
            }
            if (off == base + 0x008U) {
                m->irqClearedMask |= val;
                m->irqStatus &= ~val;
                return;
            }
            for (uint32_t t = 0U; t < 2U; ++t) {
                const uint32_t tb = base + t * TB376FC_APPS_RSC_DRV2_TCS_DISTANCE;
                if (off == tb + 0x020U) { m->waitForCmpl[t] = val; return; }
                if (off == tb + 0x024U) {
                    if (m->freezeControl) return;
                    m->control[t] = val;
                    if ((val & (TB376FC_RPMH_TCS_CTRL_SYNC_MODE | TB376FC_RPMH_TCS_CTRL_TRIGGER)) ==
                        (TB376FC_RPMH_TCS_CTRL_SYNC_MODE | TB376FC_RPMH_TCS_CTRL_TRIGGER)) {
                        m->triggered = true;
                        m->triggeredTcs = t;
                    }
                    return;
                }
                if (off == tb + 0x02cU) {
                    if (m->triggered && t == m->triggeredTcs && val == 0U &&
                        m->statusReadsAfterTrigger < m->completeAfterStatusReads) {
                        m->sawEarlyCmdEnableClear = true;
                    }
                    m->cmdEnable[t] = val;
                    return;
                }
            }
        }

        static void delay(void *c, uint32_t us) {
            auto *m = static_cast<MockRscV3 *>(c);
            if (m->triggered && m->firstDelayAfterTriggerUs == 0U) {
                m->firstDelayAfterTriggerUs = us;
            }
            if (m->triggered && m->statusReadsAfterTrigger >= m->completeAfterStatusReads && us == 5U) {
                m->sawFiveUsConfirmDelay = true;
            }
        }

        Tb376fcRpmhIoOps ops() {
            Tb376fcRpmhIoOps o{};
            o.ctx = this;
            o.rd32 = rd;
            o.wr32 = wr;
            o.delayUs = delay;
            return o;
        }
    };

    // 11a. Oryon stale-IDLE rejection, 20 us post-TRIGGER delay, 5 us double-read IDLE confirm,
    //      full teardown, and RMW irqEnable restore preserving concurrent voter bits.
    {
        MockRscV3 rsc;
        Tb376fcRpmhIoOps io = rsc.ops();
        Tb376fcRpmhVoteResult res{};
        assert(tb376fcRpmhVoteQup1Active(&io, &res));
        assert(res.ok && res.chosenTcs == 0U && res.majorVer == 3U);
        assert(rsc.firstDelayAfterTriggerUs == 20U);
        assert(!rsc.sawEarlyCmdEnableClear);
        assert(rsc.sawFiveUsConfirmDelay);
        assert(rsc.statusReadsAfterTrigger >= rsc.completeAfterStatusReads + 1U);
        assert(res.cmdStatus[0] == (TB376FC_RPMH_CMD_STAT_ISSUED | TB376FC_RPMH_CMD_STAT_COMPL));
        assert(res.cmdStatus[1] == TB376FC_RPMH_CMD_STAT_ISSUED);
        assert(res.cmdStatus[2] == (TB376FC_RPMH_CMD_STAT_ISSUED | TB376FC_RPMH_CMD_STAT_COMPL));
        assert(rsc.control[0] == 0U);
        assert(rsc.cmdEnable[0] == 0U);
        assert(rsc.waitForCmpl[0] == 0U);
        assert((rsc.irqClearedMask & 1U) != 0U);
        // Original 0x55 bit 0 restored AND concurrent voter's bit 3 preserved -> 0x5D!
        assert(rsc.irqEnable == 0x0000005DU);
    }

    // 11b. Error-path cleanup: frozen control register in Step 3 MUST clear CMD_ENABLE/WAIT_FOR_CMPL
    //      and RMW-restore irqEnable without clobbering concurrent voter bits.
    {
        MockRscV3 rsc;
        rsc.irqEnable = 0x00000005U;
        rsc.control[0] = 0U;
        rsc.freezeControl = true;
        Tb376fcRpmhIoOps io = rsc.ops();
        const Tb376fcRpmhCmd cmds[1] = {
            { TB376FC_RPMH_BCM_ADDR_QUP1, TB376FC_RPMH_BCM_DATA_QUP1_ACTIVE, true },
        };
        Tb376fcRpmhVoteResult res{};
        assert(!tb376fcRpmhSendActiveTcs(
            &io, TB376FC_APPS_RSC_DRV2_TCS_OFFSET, TB376FC_APPS_RSC_DRV2_TCS_DISTANCE,
            2U, cmds, 1U, 10U, &res));
        assert(!res.ok);
        assert(rsc.cmdEnable[0] == 0U);
        assert(rsc.waitForCmpl[0] == 0U);
        assert(rsc.irqEnable == 0x0000000DU);  // bit 0 restored, bit 3 preserved!
    }

    // 11c. Slot selection prefers IDLE && TRIGGER==0 (picks TCS 1 when TCS 0 has stale TRIGGER=1),
    //      and reclaims IDLE with stale TRIGGER=1 if all active TCS slots have stale TRIGGER=1.
    {
        MockRscV3 rsc;
        rsc.control[0] = TB376FC_RPMH_TCS_CTRL_SYNC_MODE | TB376FC_RPMH_TCS_CTRL_TRIGGER;
        rsc.control[1] = 0U;
        Tb376fcRpmhIoOps io = rsc.ops();
        Tb376fcRpmhVoteResult res{};
        assert(tb376fcRpmhVoteQup1Active(&io, &res));
        assert(res.ok && res.chosenTcs == 1U);
    }
    {
        MockRscV3 rsc;
        rsc.control[0] = TB376FC_RPMH_TCS_CTRL_SYNC_MODE | TB376FC_RPMH_TCS_CTRL_TRIGGER;
        rsc.control[1] = TB376FC_RPMH_TCS_CTRL_SYNC_MODE | TB376FC_RPMH_TCS_CTRL_TRIGGER;
        Tb376fcRpmhIoOps io = rsc.ops();
        const Tb376fcRpmhCmd cmds[3] = {
            { TB376FC_RPMH_BCM_ADDR_QUP1, TB376FC_RPMH_BCM_DATA_QUP1_ACTIVE, true },
            { TB376FC_RPMH_BCM_ADDR_CN0,  TB376FC_RPMH_BCM_DATA_CN0_ACTIVE,  true },
            { TB376FC_RPMH_BCM_ADDR_SN0,  TB376FC_RPMH_BCM_DATA_SN0_ACTIVE,  true },
        };
        Tb376fcRpmhVoteResult res{};
        assert(tb376fcRpmhSendActiveTcs(
            &io, TB376FC_APPS_RSC_DRV2_TCS_OFFSET, TB376FC_APPS_RSC_DRV2_TCS_DISTANCE,
            2U, cmds, 3U, 40U, &res));
        assert(res.ok && res.chosenTcs == 0U && rsc.control[0] == 0U && rsc.cmdEnable[0] == 0U);
    }
}

}  // namespace

int main() {
    testSuite1BootArgsAndBypass();
    testSuite2CommandEncoding();
    testSuite3SafetyFirewall();
    testSuite4SpiSilenceAndGpio176Wake();
    testSuite5WakeExitAndStress();
    testSuite6PostResetSingleFwReload();
    testSuite7SleepPollCadence();
    testSuite8ActivePolishCadenceAndLatch();
    testSuite9Rc6SleepTeardownGuard();
    testSuite10CoverOpenHoldoff();
    testSuite11RpmhActiveTcs();
    std::printf("PASS [test_tddi_lpwg] 11/11 suites (bootargs/=0 bypass, {0x50,0x13}/{0x50,0x11} enc, "
                "VDDI/VEEN/VDDP/RESET+TLMM-gap firewall, SPI silence+GPIO176 wake, 4-step resume+10x cycles, "
                "post-reset single-reload fast path, sleep cadence, active poll+IRQ-gate, "
                "sleep-teardown guard, 600ms cover-open holdoff, Oryon-safe DRV2 active TCS)\n");
    return 0;
}
