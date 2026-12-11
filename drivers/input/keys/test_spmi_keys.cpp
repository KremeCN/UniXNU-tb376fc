// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit test suite for Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, SM8735)
// XNU SPMI v7.0.2 Physical Power/Volume Keys & PSCI SMC Shutdown/Restart Driver.

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#define TB376FC_KEYS_HOST_TEST 1
#include "Tb376fcSpmiKeys.h"

namespace {

struct MockSpmiBus {
    uint32_t hwVersion = 0x70020000U;  // Hardware-verified TB376FC SPMI v7.0.2
    uint32_t apidMap[1024] = {};
    uint8_t periphReg[1024][256] = {};
    uint32_t statusResponse[1024] = {};
    uint32_t pendingPollsBeforeDone[1024] = {};

    // Per-channel simulated observer state
    uint32_t pollCounter[1024] = {};
    uint32_t lastRdata[1024] = {};
    uint32_t lastStatus[1024] = {};

    // Audit counters
    uint32_t coreReads = 0U;
    uint32_t obsrvrReads = 0U;
    uint32_t obsrvrCmdWrites = 0U;
    uint32_t forbiddenWrites = 0U;
    uint32_t barrierCalls = 0U;
    std::vector<uint32_t> recordedCmdOffsets;
    std::vector<uint32_t> recordedCmdValues;

    uint32_t obsStride() const {
        if (hwVersion >= TB376FC_PMIC_ARB_V7_MIN && hwVersion < TB376FC_PMIC_ARB_V7_MAX_EXCL) {
            return TB376FC_PMIC_ARB_V7_OBS_STRIDE;
        }
        return TB376FC_PMIC_ARB_V5_OBS_STRIDE;
    }

    uint32_t apidMapOff() const {
        if (hwVersion >= TB376FC_PMIC_ARB_V7_MIN && hwVersion < TB376FC_PMIC_ARB_V7_MAX_EXCL) {
            return TB376FC_PMIC_ARB_V7_APID_MAP;
        }
        return TB376FC_PMIC_ARB_V5_APID_MAP;
    }

    uint32_t maxApids() const {
        if (hwVersion >= TB376FC_PMIC_ARB_V7_MIN && hwVersion < TB376FC_PMIC_ARB_V7_MAX_EXCL) {
            return TB376FC_PMIC_ARB_V7_MAX_APIDS;
        }
        return TB376FC_PMIC_ARB_V5_MAX_APIDS;
    }

    void setupTb376fcDefaults() {
        std::memset(apidMap, 0, sizeof(apidMap));
        std::memset(periphReg, 0, sizeof(periphReg));
        std::memset(statusResponse, 0, sizeof(statusResponse));
        std::memset(pendingPollsBeforeDone, 0, sizeof(pendingPollsBeforeDone));
        std::memset(pollCounter, 0, sizeof(pollCounter));
        std::memset(lastRdata, 0, sizeof(lastRdata));
        std::memset(lastStatus, 0, sizeof(lastStatus));
        hwVersion = 0x70020000U;
        // Hardware-verified Stage-4 TB376FC mappings:
        // PMK8550 PON_HLOS: PPID 0x0013 -> APID 0x0003, idle RT_STS = 0x10
        // PMXR2230 GPIO6:   PPID 0x018D -> APID 0x0023, idle RT_STS = 0x01 (active-low)
        apidMap[0x0003U] = (static_cast<uint32_t>(TB376FC_SPMI_PPID_PON) << 8) | 0x01U;
        apidMap[0x0023U] = (static_cast<uint32_t>(TB376FC_SPMI_PPID_VOL_UP) << 8) | 0x01U;
        periphReg[0x0003U][TB376FC_SPMI_REG_RT_STS] = 0x10U;
        periphReg[0x0023U][TB376FC_SPMI_REG_RT_STS] = 0x01U;
        statusResponse[0x0003U] = TB376FC_PMIC_ARB_STATUS_DONE;
        statusResponse[0x0023U] = TB376FC_PMIC_ARB_STATUS_DONE;
        coreReads = 0U;
        obsrvrReads = 0U;
        obsrvrCmdWrites = 0U;
        forbiddenWrites = 0U;
        barrierCalls = 0U;
        recordedCmdOffsets.clear();
        recordedCmdValues.clear();
    }
};

int mockCoreRead32(void *rawCtx, uint32_t offset, uint32_t *outVal) {
    MockSpmiBus *bus = static_cast<MockSpmiBus *>(rawCtx);
    if (!bus || !outVal || (offset & 3U) != 0U || offset + 4U > TB376FC_SPMI_CORE_SIZE) {
        return -1;
    }
    bus->coreReads++;
    if (offset == TB376FC_PMIC_ARB_VERSION_OFF) {
        *outVal = bus->hwVersion;
        return 0;
    }
    const uint32_t mapOff = bus->apidMapOff();
    if (offset >= mapOff) {
        const uint32_t idx = (offset - mapOff) / 4U;
        if (idx < bus->maxApids()) {
            *outVal = bus->apidMap[idx];
            return 0;
        }
    }
    *outVal = 0U;
    return 0;
}

int mockObsrvrWriteCmd32(void *rawCtx, uint32_t offset, uint32_t cmdVal) {
    MockSpmiBus *bus = static_cast<MockSpmiBus *>(rawCtx);
    if (!bus || offset + 0x20U > TB376FC_SPMI_OBSRVR_SIZE) {
        if (bus) bus->forbiddenWrites++;
        return -1;
    }
    const uint32_t stride = bus->obsStride();
    const uint32_t regInCh = offset % stride;
    const uint32_t opcode = (cmdVal >> TB376FC_PMIC_ARB_CMD_OP_SHIFT) & TB376FC_PMIC_ARB_CMD_OP_MASK;
    if (regInCh != TB376FC_PMIC_ARB_CMD || opcode != TB376FC_PMIC_ARB_OP_EXT_READL) {
        bus->forbiddenWrites++;
        return -1;
    }
    const uint32_t apid = offset / stride;
    if (apid >= bus->maxApids()) {
        bus->forbiddenWrites++;
        return -1;
    }
    const uint8_t regOff = static_cast<uint8_t>((cmdVal >> 4) & 0xffU);
    bus->obsrvrCmdWrites++;
    bus->recordedCmdOffsets.push_back(offset);
    bus->recordedCmdValues.push_back(cmdVal);
    bus->pollCounter[apid] = 0U;
    bus->lastStatus[apid] = bus->statusResponse[apid];
    bus->lastRdata[apid] = bus->periphReg[apid][regOff];
    return 0;
}

int mockObsrvrRead32(void *rawCtx, uint32_t offset, uint32_t *outVal) {
    MockSpmiBus *bus = static_cast<MockSpmiBus *>(rawCtx);
    if (!bus || !outVal || (offset & 3U) != 0U || offset + 4U > TB376FC_SPMI_OBSRVR_SIZE) {
        return -1;
    }
    const uint32_t stride = bus->obsStride();
    const uint32_t apid = offset / stride;
    const uint32_t regInCh = offset % stride;
    if (apid >= bus->maxApids()) {
        return -1;
    }
    bus->obsrvrReads++;
    if (regInCh == TB376FC_PMIC_ARB_STATUS) {
        if (bus->pollCounter[apid] < bus->pendingPollsBeforeDone[apid]) {
            bus->pollCounter[apid]++;
            *outVal = 0U;
            return 0;
        }
        *outVal = bus->lastStatus[apid];
        return 0;
    }
    if (regInCh == TB376FC_PMIC_ARB_RDATA0) {
        *outVal = bus->lastRdata[apid];
        return 0;
    }
    *outVal = 0U;
    return 0;
}

void mockBarrier(void *rawCtx) {
    MockSpmiBus *bus = static_cast<MockSpmiBus *>(rawCtx);
    if (bus) {
        bus->barrierCalls++;
    }
}

Tb376fcSpmiMmioOps makeOps(MockSpmiBus *bus) {
    Tb376fcSpmiMmioOps ops{};
    ops.ctx = bus;
    ops.coreRead32 = mockCoreRead32;
    ops.obsrvrRead32 = mockObsrvrRead32;
    ops.obsrvrWriteCmd32 = mockObsrvrWriteCmd32;
    ops.barrier = mockBarrier;
    return ops;
}

struct MockPsci {
    uint32_t calls = 0U;
    uint64_t lastFnId = 0ULL;
    uint64_t lastA1 = 0ULL;
    uint64_t lastA2 = 0ULL;
    uint64_t lastA3 = 0ULL;
};

uint64_t mockPsciSmc(void *rawCtx, uint64_t fnId, uint64_t a1, uint64_t a2, uint64_t a3) {
    MockPsci *p = static_cast<MockPsci *>(rawCtx);
    p->calls++;
    p->lastFnId = fnId;
    p->lastA1 = a1;
    p->lastA2 = a2;
    p->lastA3 = a3;
    return 0ULL;
}

// Test 1: Strict read-only SPMI safety & observer CMD validation
void testReadOnlySpmiSafety() {
    // Reject all non-READL opcodes, non-zero length, and reserved bits
    assert(tb376fcSpmiValidateObserverReadCmd(tb376fcSpmiBuildObserverReadCmd(0x10U)) == TB376FC_KEYS_OK);
    assert(tb376fcSpmiBuildObserverReadCmd(0x10U) == 0x08000100U);
    assert(tb376fcSpmiValidateObserverReadCmd(0x00000100U) == TB376FC_KEYS_ERR_READONLY_VIOLATION);  // OP_EXT_WRITEL = 0
    assert(tb376fcSpmiValidateObserverReadCmd((2U << 27) | 0x100U) == TB376FC_KEYS_ERR_READONLY_VIOLATION);  // OP_EXT_WRITE = 2
    assert(tb376fcSpmiValidateObserverReadCmd((4U << 27) | 0x100U) == TB376FC_KEYS_ERR_READONLY_VIOLATION);  // OP_WRITE = 4
    assert(tb376fcSpmiValidateObserverReadCmd(0x08000101U) == TB376FC_KEYS_ERR_READONLY_VIOLATION);  // Multi-byte count != 0
    assert(tb376fcSpmiValidateObserverReadCmd(0x08001100U) == TB376FC_KEYS_ERR_READONLY_VIOLATION);  // Reserved bit set

    MockSpmiBus bus;
    bus.setupTb376fcDefaults();
    Tb376fcSpmiMmioOps ops = makeOps(&bus);

    Tb376fcKeysProbeResult probe{};
    assert(tb376fc_spmi_keys_probe_host(&ops, 1, &probe) == TB376FC_KEYS_OK);
    assert(bus.forbiddenWrites == 0U);
    assert(bus.coreReads > 0U);
    assert(bus.obsrvrCmdWrites == 2U);  // Exactly PON + VolUp initial observer reads
    assert(bus.barrierCalls == 2U);
    assert(bus.recordedCmdOffsets.size() == 2U);
    assert(bus.recordedCmdOffsets[0] == 0x0003U * TB376FC_PMIC_ARB_V7_OBS_STRIDE);  // 0x0060
    assert(bus.recordedCmdOffsets[1] == 0x0023U * TB376FC_PMIC_ARB_V7_OBS_STRIDE);  // 0x0460
    assert(bus.recordedCmdValues[0] == 0x08000100U);
    assert(bus.recordedCmdValues[1] == 0x08000100U);
    assert(probe.readonlyViolationCount == 0U);
    std::printf("PASS testReadOnlySpmiSafety\n");
}

// Test 2: APID discovery for PMK8550 & PMXR2230 across v7.0.2, v5, and invalid versions
void testApidDiscoveryAndVersions() {
    MockSpmiBus bus;
    bus.setupTb376fcDefaults();
    Tb376fcSpmiMmioOps ops = makeOps(&bus);

    Tb376fcKeysProbeResult probe{};
    assert(tb376fc_spmi_keys_probe_host(&ops, 1, &probe) == TB376FC_KEYS_OK);
    assert(probe.hwVersion == 0x70020000U);
    assert(probe.ponApid == 0x0003);
    assert(probe.volUpApid == 0x0023);
    assert(probe.volUpReadable == 1U);
    assert(probe.ponRtSts == 0x10U);
    assert(probe.volUpRtSts == 0x01U);
    assert(probe.pressedMask == 0x00U);
    assert(tb376fc_keys_pon_apid == 0x0003);
    assert(tb376fc_keys_volup_apid == 0x0023);

    // v5 fallback check (0x20010000, stride 0x80, APID map at +0x0900)
    bus.setupTb376fcDefaults();
    bus.hwVersion = 0x20010000U;
    bus.apidMap[0x0003U] = 0U;
    bus.apidMap[0x0023U] = 0U;
    bus.apidMap[0x0015U] = (static_cast<uint32_t>(TB376FC_SPMI_PPID_PON) << 8) | 0x01U;
    bus.apidMap[0x0042U] = (static_cast<uint32_t>(TB376FC_SPMI_PPID_VOL_UP) << 8) | 0x01U;
    bus.periphReg[0x0015U][TB376FC_SPMI_REG_RT_STS] = 0x90U;  // Power held
    bus.periphReg[0x0042U][TB376FC_SPMI_REG_RT_STS] = 0x00U;  // VolUp held (active-low)
    bus.statusResponse[0x0015U] = TB376FC_PMIC_ARB_STATUS_DONE;
    bus.statusResponse[0x0042U] = TB376FC_PMIC_ARB_STATUS_DONE;

    assert(tb376fc_spmi_keys_probe_host(&ops, 1, &probe) == TB376FC_KEYS_OK);
    assert(probe.ponApid == 0x0015);
    assert(probe.volUpApid == 0x0042);
    assert(probe.pressedMask == (TB376FC_KEYS_MASK_POWER | TB376FC_KEYS_MASK_VOL_UP));
    assert(bus.recordedCmdOffsets[0] == 0x0015U * TB376FC_PMIC_ARB_V5_OBS_STRIDE);
    assert(bus.recordedCmdOffsets[1] == 0x0042U * TB376FC_PMIC_ARB_V5_OBS_STRIDE);

    // Reject unsupported / QEMU-zero / bus-fault versions
    const uint32_t badVersions[] = {0x00000000U, 0x2000ffffU, 0x80000000U, 0xffffffffU};
    for (uint32_t badVer : badVersions) {
        bus.setupTb376fcDefaults();
        bus.hwVersion = badVer;
        assert(tb376fc_spmi_keys_probe_host(&ops, 1, &probe) == TB376FC_KEYS_ERR_BAD_VERSION);
        assert(bus.obsrvrCmdWrites == 0U);
    }
    std::printf("PASS testApidDiscoveryAndVersions\n");
}

// Test 3: Polarity decoding for all 8 physical button combinations + absent VolUp guard
void testPolarityDecoding() {
    assert(tb376fcSpmiDecodePressedMask(0x10U, 1, 0x01U) == 0x00U);  // Idle
    assert(tb376fcSpmiDecodePressedMask(0x90U, 1, 0x01U) == TB376FC_KEYS_MASK_POWER);
    assert(tb376fcSpmiDecodePressedMask(0x50U, 1, 0x01U) == TB376FC_KEYS_MASK_VOL_DOWN);
    assert(tb376fcSpmiDecodePressedMask(0x10U, 1, 0x00U) == TB376FC_KEYS_MASK_VOL_UP);
    assert(tb376fcSpmiDecodePressedMask(0xd0U, 1, 0x01U) ==
           (TB376FC_KEYS_MASK_POWER | TB376FC_KEYS_MASK_VOL_DOWN));
    assert(tb376fcSpmiDecodePressedMask(0xd0U, 1, 0x00U) == TB376FC_KEYS_MASK_ALL);

    // Critical safety: if hasVolUp == 0, volUpSts == 0x00 MUST NOT fabricate a VolUp press!
    assert(tb376fcSpmiDecodePressedMask(0x10U, 0, 0x00U) == 0x00U);
    assert(tb376fcSpmiDecodePressedMask(0x90U, 0, 0x00U) == TB376FC_KEYS_MASK_POWER);
    std::printf("PASS testPolarityDecoding\n");
}

// Test 4: Debounce & multi-key press/release transitions
void testDebounceAndMultiKeyTransitions() {
    MockSpmiBus bus;
    bus.setupTb376fcDefaults();
    Tb376fcSpmiMmioOps ops = makeOps(&bus);

    Tb376fcSpmiArbiter arb{};
    uint8_t initMask = 0xffU;
    assert(tb376fcSpmiKeysInitArbiter(&ops, 1, &arb, &initMask) == TB376FC_KEYS_OK);
    assert(initMask == 0U);

    Tb376fcKeysDebounceConfig cfg = tb376fcKeysDefaultDebounceConfig();
    assert(cfg.debounceMs == 20U);
    assert(cfg.rebootChordEnabled == 0U);

    Tb376fcKeysStateMachine sm{};
    assert(tb376fcKeysStateInit(&sm, initMask, &cfg) == TB376FC_KEYS_OK);

    Tb376fcKeysTickEvent ev{};
    uint8_t report[4] = {};
    size_t reportLen = 0U;

    // 10 ms transient glitch on Power -> rejected when released on next tick
    bus.periphReg[0x0003U][TB376FC_SPMI_REG_RT_STS] = 0x90U;
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 0U);
    assert(reportLen == 0U);

    bus.periphReg[0x0003U][TB376FC_SPMI_REG_RT_STS] = 0x10U;
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 0U);

    // Sustained Power press (20 ms -> emits HID report [0x01, 0x01])
    bus.periphReg[0x0003U][TB376FC_SPMI_REG_RT_STS] = 0x90U;
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 0U);
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 1U);
    assert(ev.hidReportMask == TB376FC_KEYS_MASK_POWER);
    assert(ev.pressedEdges == TB376FC_KEYS_MASK_POWER);
    assert(ev.releasedEdges == 0U);
    assert(reportLen == 2U && report[0] == 1U && report[1] == 0x01U);

    // Steady hold emits no duplicate reports
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 0U);

    // Simultaneous VolUp press + VolDown glitch while Power remains held
    bus.periphReg[0x0023U][TB376FC_SPMI_REG_RT_STS] = 0x00U;  // VolUp active-low
    bus.periphReg[0x0003U][TB376FC_SPMI_REG_RT_STS] = 0xd0U;  // Power + VolDown glitch
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 0U);

    bus.periphReg[0x0003U][TB376FC_SPMI_REG_RT_STS] = 0x90U;  // VolDown glitch clears; Power+VolUp stay
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 1U);
    assert(ev.hidReportMask == (TB376FC_KEYS_MASK_POWER | TB376FC_KEYS_MASK_VOL_UP));
    assert(ev.pressedEdges == TB376FC_KEYS_MASK_VOL_UP);
    assert(ev.releasedEdges == 0U);
    assert(reportLen == 2U && report[0] == 1U && report[1] == 0x03U);

    // Add VolDown so all 3 keys are pressed simultaneously
    bus.periphReg[0x0003U][TB376FC_SPMI_REG_RT_STS] = 0xd0U;
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 0U);
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 1U);
    assert(ev.hidReportMask == TB376FC_KEYS_MASK_ALL);
    assert(reportLen == 2U && report[0] == 1U && report[1] == 0x07U);

    // Release Power & VolUp while keeping VolDown held
    bus.periphReg[0x0003U][TB376FC_SPMI_REG_RT_STS] = 0x50U;
    bus.periphReg[0x0023U][TB376FC_SPMI_REG_RT_STS] = 0x01U;
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 0U);
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 1U);
    assert(ev.hidReportMask == TB376FC_KEYS_MASK_VOL_DOWN);
    assert(ev.releasedEdges == (TB376FC_KEYS_MASK_POWER | TB376FC_KEYS_MASK_VOL_UP));
    assert(reportLen == 2U && report[0] == 1U && report[1] == 0x04U);

    // Release VolDown -> all idle [0x01, 0x00]
    bus.periphReg[0x0003U][TB376FC_SPMI_REG_RT_STS] = 0x10U;
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 0U);
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 1U);
    assert(ev.hidReportMask == 0x00U);
    assert(ev.releasedEdges == TB376FC_KEYS_MASK_VOL_DOWN);
    assert(reportLen == 2U && report[0] == 1U && report[1] == 0x00U);

    // Pre-held button at boot must NOT fire a phantom press event
    Tb376fcKeysStateMachine preHeld{};
    assert(tb376fcKeysStateInit(&preHeld, TB376FC_KEYS_MASK_VOL_UP, &cfg) == TB376FC_KEYS_OK);
    assert(tb376fcKeysStateUpdate(&preHeld, TB376FC_KEYS_MASK_VOL_UP, 20U, &ev) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 0U);
    std::printf("PASS testDebounceAndMultiKeyTransitions\n");
}

// Test 5: Independent HID descriptor parsing proving Power/VolUp/VolDown present & Menu 0x40 ABSENT
void testHidDescriptorAndMenuBan() {
    uint8_t desc[TB376FC_KEYS_HID_DESC_MAX_BYTES] = {};
    size_t descLen = 0U;
    assert(tb376fcKeysBuildHidReportDescriptor(desc, sizeof(desc), &descLen) == TB376FC_KEYS_OK);
    assert(descLen == TB376FC_KEYS_HID_DESC_BYTES);
    assert(std::memcmp(desc, tb376fc_keys_hid_report_descriptor, TB376FC_KEYS_HID_DESC_BYTES) == 0);
    assert(tb376fcKeysValidateHidReportDescriptor(desc, descLen) == TB376FC_KEYS_OK);

    // Independent item-by-item walk verifying bit-slot order and strict absence of 0x0C/0x40
    uint32_t page = 0U;
    uint32_t repSize = 0U;
    uint32_t repCount = 0U;
    uint32_t repId = 0U;
    std::vector<uint32_t> pendingUsages;
    std::vector<std::pair<uint32_t, uint32_t>> inputBitUsages;
    uint32_t paddingBits = 0U;
    int depth = 0;

    for (size_t i = 0; i < descLen;) {
        const uint8_t b = desc[i++];
        const uint8_t szCode = b & 0x03U;
        const uint8_t type = (b >> 2) & 0x03U;
        const uint8_t tag = (b >> 4) & 0x0fU;
        const size_t n = (szCode == 3U) ? 4U : static_cast<size_t>(szCode);
        assert(i + n <= descLen);
        uint32_t v = 0U;
        for (size_t k = 0; k < n; ++k) {
            v |= static_cast<uint32_t>(desc[i + k]) << (8U * k);
        }
        i += n;
        if (type == 1U) {
            if (tag == 0U) page = v;
            else if (tag == 7U) repSize = v;
            else if (tag == 8U) repId = v;
            else if (tag == 9U) repCount = v;
        } else if (type == 2U && tag == 0U) {
            assert(!(page == 0x0cU && v == 0x40U));  // Menu 0x40 MUST NEVER appear
            pendingUsages.push_back(v);
        } else if (type == 0U) {
            if (tag == 10U) {
                depth++;
                pendingUsages.clear();
            } else if (tag == 12U) {
                depth--;
                pendingUsages.clear();
            } else if (tag == 8U) {
                if ((v & 0x01U) != 0U) {
                    paddingBits += repSize * repCount;
                } else {
                    assert(repSize == 1U && repCount == pendingUsages.size());
                    for (uint32_t u : pendingUsages) {
                        inputBitUsages.emplace_back(page, u);
                    }
                }
                pendingUsages.clear();
            }
        }
    }
    assert(depth == 0);
    assert(repId == 1U);
    assert(inputBitUsages.size() == 3U);
    assert(inputBitUsages[0] == std::make_pair(0x0cU, 0x30U));  // Bit 0: Power
    assert(inputBitUsages[1] == std::make_pair(0x0cU, 0xe9U));  // Bit 1: Volume Increment
    assert(inputBitUsages[2] == std::make_pair(0x0cU, 0xeaU));  // Bit 2: Volume Decrement
    assert(paddingBits == 5U);

    // Verify validator rejects Consumer Menu (0x0C/0x40) in ALL encodings:
    // (a) 1-byte Usage 0x40
    uint8_t badMenu1[TB376FC_KEYS_HID_DESC_BYTES];
    std::memcpy(badMenu1, desc, sizeof(badMenu1));
    badMenu1[17] = 0x40U;  // Replace Power 0x30 with forbidden Menu 0x40
    assert(tb376fcKeysValidateHidReportDescriptor(badMenu1, sizeof(badMenu1)) ==
           TB376FC_KEYS_ERR_FORBIDDEN_HID_USAGE);

    // (b) 2-byte Usage 0x0040
    const uint8_t badMenu2[] = {
        0x05U, 0x0cU, 0x09U, 0x01U, 0xa1U, 0x01U, 0x85U, 0x01U,
        0x15U, 0x00U, 0x25U, 0x01U, 0x75U, 0x01U, 0x95U, 0x04U,
        0x0aU, 0x40U, 0x00U, 0x09U, 0x30U, 0x09U, 0xe9U, 0x09U, 0xeaU,
        0x81U, 0x02U, 0x75U, 0x04U, 0x95U, 0x01U, 0x81U, 0x03U, 0xc0U
    };
    assert(tb376fcKeysValidateHidReportDescriptor(badMenu2, sizeof(badMenu2)) ==
           TB376FC_KEYS_ERR_FORBIDDEN_HID_USAGE);

    // (c) 32-bit extended Usage (0x000C << 16 | 0x0040)
    const uint8_t badMenu32[] = {
        0x05U, 0x01U, 0x0bU, 0x40U, 0x00U, 0x0cU, 0x00U, 0xc0U
    };
    assert(tb376fcKeysValidateHidReportDescriptor(badMenu32, sizeof(badMenu32)) ==
           TB376FC_KEYS_ERR_FORBIDDEN_HID_USAGE);

    // (d) Usage Minimum..Maximum range spanning 0x40
    const uint8_t badMenuRange[] = {
        0x05U, 0x0cU, 0x09U, 0x01U, 0xa1U, 0x01U, 0x85U, 0x01U,
        0x19U, 0x30U, 0x29U, 0x50U, 0x75U, 0x08U, 0x95U, 0x01U, 0x81U, 0x00U, 0xc0U
    };
    assert(tb376fcKeysValidateHidReportDescriptor(badMenuRange, sizeof(badMenuRange)) ==
           TB376FC_KEYS_ERR_FORBIDDEN_HID_USAGE);

    // Verify overflow guard on report/descriptor buffers
    uint8_t tiny[1] = {};
    size_t tinyLen = 0U;
    assert(tb376fcKeysBuildHidReportDescriptor(tiny, sizeof(tiny), &tinyLen) == TB376FC_KEYS_ERR_OVERFLOW);
    assert(tb376fcKeysBuildHidInputReport(0x05U, tiny, sizeof(tiny), &tinyLen) == TB376FC_KEYS_ERR_OVERFLOW);
    std::printf("PASS testHidDescriptorAndMenuBan\n");
}

// Test 6: Emergency reboot chord timing & boot-arg gating
void testEmergencyRebootChord() {
    MockSpmiBus bus;
    bus.setupTb376fcDefaults();
    Tb376fcSpmiMmioOps ops = makeOps(&bus);

    Tb376fcSpmiArbiter arb{};
    uint8_t initMask = 0U;
    assert(tb376fcSpmiKeysInitArbiter(&ops, 1, &arb, &initMask) == TB376FC_KEYS_OK);

    MockPsci psci{};
    Tb376fcPsciOps psciOps{&psci, mockPsciSmc};

    // Case A: Chord disabled by default -> 10 seconds held must NOT trigger PSCI reset
    Tb376fcKeysDebounceConfig cfgDisabled = tb376fcKeysDefaultDebounceConfig();
    Tb376fcKeysStateMachine sm{};
    assert(tb376fcKeysStateInit(&sm, 0U, &cfgDisabled) == TB376FC_KEYS_OK);
    bus.periphReg[0x0003U][TB376FC_SPMI_REG_RT_STS] = 0xd0U;  // Power + VolDown
    Tb376fcKeysTickEvent ev{};
    for (int i = 0; i < 1005; ++i) {
        assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, &psciOps, &ev, nullptr, 0U, nullptr) == TB376FC_KEYS_OK);
        assert(ev.triggerEmergencyReboot == 0U);
    }
    assert(psci.calls == 0U);

    // Case B: Chord enabled (5000 ms threshold)
    Tb376fcKeysDebounceConfig cfgEnabled = tb376fcKeysDefaultDebounceConfig();
    cfgEnabled.rebootChordEnabled = 1U;
    cfgEnabled.rebootChordHoldMs = 5000U;
    assert(tb376fcKeysStateInit(&sm, 0U, &cfgEnabled) == TB376FC_KEYS_OK);

    // 20 ms debounce -> enters stable chord on tick 2 (chordHoldMs = 10 ms on that tick)
    bus.periphReg[0x0003U][TB376FC_SPMI_REG_RT_STS] = 0xd0U;
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, &psciOps, &ev, nullptr, 0U, nullptr) == TB376FC_KEYS_OK);
    assert(sm.chordHoldMs == 0U);
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, &psciOps, &ev, nullptr, 0U, nullptr) == TB376FC_KEYS_OK);
    assert(ev.emitHidReport == 1U && ev.hidReportMask == TB376FC_KEYS_CHORD_EMERGENCY_REBOOT);
    assert(sm.chordHoldMs == 10U);

    // Hold up to 4990 ms -> still NO reboot
    for (int t = 0; t < 498; ++t) {
        assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, &psciOps, &ev, nullptr, 0U, nullptr) == TB376FC_KEYS_OK);
        assert(ev.triggerEmergencyReboot == 0U);
    }
    assert(sm.chordHoldMs == 4990U);
    assert(psci.calls == 0U);

    // Inject SPMI timeout at 4990 ms -> fail-closed resets chordHoldMs to 0!
    bus.statusResponse[0x0003U] = 0U;
    arb.pollMaxIter = 8U;
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, &psciOps, &ev, nullptr, 0U, nullptr) == TB376FC_KEYS_ERR_TIMEOUT);
    assert(sm.chordHoldMs == 0U);
    assert(ev.triggerEmergencyReboot == 0U);
    assert(psci.calls == 0U);

    // Restore SPMI -> must hold a full fresh 5000 ms to fire PSCI SYSTEM_RESET
    bus.statusResponse[0x0003U] = TB376FC_PMIC_ARB_STATUS_DONE;
    for (int t = 0; t < 499; ++t) {
        assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, &psciOps, &ev, nullptr, 0U, nullptr) == TB376FC_KEYS_OK);
        assert(ev.triggerEmergencyReboot == 0U);
    }
    assert(sm.chordHoldMs == 4990U);
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, &psciOps, &ev, nullptr, 0U, nullptr) == TB376FC_KEYS_OK);
    assert(ev.triggerEmergencyReboot == 1U);
    assert(psci.calls == 1U);
    assert(psci.lastFnId == TB376FC_PSCI_SYSTEM_RESET);
    assert(psci.lastA1 == 0ULL && psci.lastA2 == 0ULL && psci.lastA3 == 0ULL);

    // One-shot until chord is released: next tick while still held does not double-fire
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, &psciOps, &ev, nullptr, 0U, nullptr) == TB376FC_KEYS_OK);
    assert(ev.triggerEmergencyReboot == 0U);
    assert(psci.calls == 1U);
    std::printf("PASS testEmergencyRebootChord\n");
}

// Test 7: Fail-closed on SPMI timeout, status errors, and missing APIDs
void testFailClosedErrors() {
    MockSpmiBus bus;
    Tb376fcSpmiMmioOps ops = makeOps(&bus);
    Tb376fcKeysProbeResult probe{};

    // Missing PON APID -> fails closed
    bus.setupTb376fcDefaults();
    bus.apidMap[0x0003U] = 0U;
    assert(tb376fc_spmi_keys_probe_host(&ops, 0, &probe) == TB376FC_KEYS_ERR_MISSING_APID);
    assert(probe.ponApid == -1);
    assert(probe.pressedMask == 0U);

    // Missing VolUp APID: strict mode fails closed, degraded mode keeps Power/VolDown safe
    bus.setupTb376fcDefaults();
    bus.apidMap[0x0023U] = 0U;
    assert(tb376fc_spmi_keys_probe_host(&ops, 1, &probe) == TB376FC_KEYS_ERR_MISSING_APID);
    assert(tb376fc_spmi_keys_probe_host(&ops, 0, &probe) == TB376FC_KEYS_OK);
    assert(probe.ponApid == 0x0003);
    assert(probe.volUpApid == -1);
    assert(probe.volUpReadable == 0U);
    assert(probe.pressedMask == 0U);

    // Observer STATUS timeout during init -> fails closed
    bus.setupTb376fcDefaults();
    bus.statusResponse[0x0003U] = 0U;
    assert(tb376fc_spmi_keys_probe_host(&ops, 1, &probe) == TB376FC_KEYS_ERR_TIMEOUT);

    // Observer STATUS error flags (FAILURE=0x02, DENIED=0x04, DROPPED=0x08) -> fail closed
    const uint32_t errStatuses[] = {0x02U, 0x03U, 0x05U, 0x09U};
    for (uint32_t st : errStatuses) {
        bus.setupTb376fcDefaults();
        bus.statusResponse[0x0003U] = st;
        assert(tb376fc_spmi_keys_probe_host(&ops, 1, &probe) == TB376FC_KEYS_ERR_SPMI_IO);
    }

    // Active poll VolUp timeout MUST NOT interpret zeroed output as active-low VolUp pressed!
    bus.setupTb376fcDefaults();
    Tb376fcSpmiArbiter arb{};
    uint8_t initMask = 0U;
    assert(tb376fcSpmiKeysInitArbiter(&ops, 1, &arb, &initMask) == TB376FC_KEYS_OK);
    arb.pollMaxIter = 16U;
    Tb376fcKeysStateMachine sm{};
    assert(tb376fcKeysStateInit(&sm, initMask, nullptr) == TB376FC_KEYS_OK);

    bus.statusResponse[0x0023U] = 0U;  // VolUp channel times out
    Tb376fcKeysTickEvent ev{};
    uint8_t report[4] = {};
    size_t reportLen = 0U;
    for (int i = 0; i < 5; ++i) {
        assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) ==
               TB376FC_KEYS_ERR_TIMEOUT);
        assert(ev.emitHidReport == 0U);
        assert(reportLen == 0U);
        assert(sm.stableMask == 0U);
    }
    assert(arb.timeoutCount == 5U);
    assert(sm.consecutiveErrors == 5U);

    // Delayed completion within pollMaxIter succeeds cleanly
    bus.statusResponse[0x0023U] = TB376FC_PMIC_ARB_STATUS_DONE;
    bus.pendingPollsBeforeDone[0x0023U] = 5U;
    bus.periphReg[0x0023U][TB376FC_SPMI_REG_RT_STS] = 0x01U;
    assert(tb376fc_spmi_keys_poll_step_host(&ops, &arb, &sm, 10U, nullptr, &ev, report, sizeof(report), &reportLen) ==
           TB376FC_KEYS_OK);
    assert(sm.consecutiveErrors == 0U);
    std::printf("PASS testFailClosedErrors\n");
}

// Test 8: PSCI SMC shutdown/restart mapping for PE_halt_restart
void testPsciHaltRestartDispatch() {
    MockPsci psci{};
    Tb376fcPsciOps ops{&psci, mockPsciSmc};

    assert(tb376fc_spmi_keys_psci_halt_restart_host(&ops, TB376FC_PE_HALT_CPU) == 0);
    assert(psci.calls == 1U && psci.lastFnId == TB376FC_PSCI_SYSTEM_OFF);

    assert(tb376fc_spmi_keys_psci_halt_restart_host(&ops, TB376FC_PE_UPS_DELAY_HALT_CPU) == 0);
    assert(psci.calls == 2U && psci.lastFnId == TB376FC_PSCI_SYSTEM_OFF);

    assert(tb376fc_spmi_keys_psci_halt_restart_host(&ops, TB376FC_PE_RESTART_CPU) == 0);
    assert(psci.calls == 3U && psci.lastFnId == TB376FC_PSCI_SYSTEM_RESET);

    assert(tb376fc_spmi_keys_psci_halt_restart_host(&ops, TB376FC_PE_PANIC_RESTART_CPU) == 0);
    assert(psci.calls == 4U && psci.lastFnId == TB376FC_PSCI_SYSTEM_RESET);

    assert(tb376fc_spmi_keys_psci_halt_restart_host(&ops, TB376FC_PE_PANIC_RESTART_NO_CALLOUTS) == 0);
    assert(psci.calls == 5U && psci.lastFnId == TB376FC_PSCI_SYSTEM_RESET);

    // Non-terminal panic callout types must return 0 without calling PSCI SMC
    assert(tb376fc_spmi_keys_psci_halt_restart_host(&ops, TB376FC_PE_PANIC_SYNC) == 0);
    assert(tb376fc_spmi_keys_psci_halt_restart_host(&ops, 7U /* kPEPanicBegin */) == 0);
    assert(tb376fc_spmi_keys_psci_halt_restart_host(&ops, 8U /* kPEPanicEnd */) == 0);
    assert(psci.calls == 5U);

    // Null ops on terminal type fails cleanly
    assert(tb376fc_spmi_keys_psci_halt_restart_host(nullptr, TB376FC_PE_RESTART_CPU) == -1);
    std::printf("PASS testPsciHaltRestartDispatch\n");
}

}  // namespace

int main() {
    testReadOnlySpmiSafety();
    testApidDiscoveryAndVersions();
    testPolarityDecoding();
    testDebounceAndMultiKeyTransitions();
    testHidDescriptorAndMenuBan();
    testEmergencyRebootChord();
    testFailClosedErrors();
    testPsciHaltRestartDispatch();
    std::printf("ALL 8 SPMI KEYS HOST TESTS PASSED\n");
    return 0;
}
