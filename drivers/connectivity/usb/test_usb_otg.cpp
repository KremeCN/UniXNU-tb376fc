// SPDX-License-Identifier: BSD-2-Clause-Patent
// Comprehensive Host ASan+UBSan Simulation Suite for USB-C OTG Controller
// Tests: Forbidden PAs, SPMI v7.0.2 Observer RO CC decoding, UCSI v2 + AltMode + GLINK mux,
//        CRITICAL PC-cable hard-latch (0 writes), full simulated DWC3 DRD + xHCI Host bring-up,
//        Boot HID Keyboard/Mouse + Mass Storage BOT enumeration, and clean Host->Device teardown.

#include "Tb376fcUsbOtg.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace {

int gAssertions = 0;

#define REQUIRE(cond) do {                                                                 \
    ++gAssertions;                                                                         \
    if (!(cond)) {                                                                         \
        std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);             \
        std::exit(1);                                                                      \
    }                                                                                      \
} while (0)

inline void putLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xffU);
}

inline void putLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xffU);
    p[2] = static_cast<uint8_t>((v >> 16U) & 0xffU);
    p[3] = static_cast<uint8_t>((v >> 24U) & 0xffU);
}

inline void putBe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>((v >> 24U) & 0xffU);
    p[1] = static_cast<uint8_t>((v >> 16U) & 0xffU);
    p[2] = static_cast<uint8_t>((v >> 8U) & 0xffU);
    p[3] = static_cast<uint8_t>(v & 0xffU);
}

inline uint32_t getLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) |
           (static_cast<uint32_t>(p[3]) << 24U);
}

// ============================================================================
// Test 1: Forbidden PA Guard, DMA32 Bounds & SPMI RO Command Enforcement
// ============================================================================
void testForbiddenPaAndSpmiGuard() {
    // Forbidden display rdump & continuous splash
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0fc800000ULL, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0fcffffffULL, 1ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0fd000000ULL, 4ULL));
    // High DRAM reserved tail [0x9f4110000, 0xa00000000) & >= 36-bit ceiling
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x9f4110000ULL, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x9f410fff0ULL, 32ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x1000000000ULL, 4ULL));
    // TLMM XPU [0x0f000000, 0x0f100000)
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0f000000ULL, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0f0ffffcULL, 4ULL));
    // Mutating SPMI apertures (CNFG, INTR, CHNLS)
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0c42d000ULL, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0c4c0000ULL, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0c500000ULL, 4ULL));
    // Legacy non-SM8735 QMP addresses
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0a6eb000ULL, 4ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0aec2000ULL, 4ULL));
    // Overflow & zero-len point probe inside forbidden region
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(UINT64_MAX - 2ULL, 16ULL));
    REQUIRE(tb376fc_usb_otg_is_forbidden_pa(0x0fc800100ULL, 0ULL));

    // Legitimate SM8735P PAs must be allowed
    REQUIRE(!tb376fc_usb_otg_is_forbidden_pa(TB376FC_OTG_DWC3_BASE_PA, TB376FC_OTG_DWC3_WINDOW_SIZE));
    REQUIRE(!tb376fc_usb_otg_is_forbidden_pa(TB376FC_OTG_SPMI_CORE_PA, TB376FC_OTG_SPMI_CORE_SIZE));
    REQUIRE(!tb376fc_usb_otg_is_forbidden_pa(TB376FC_OTG_SPMI_OBSRVR_PA, TB376FC_OTG_SPMI_OBSRVR_SIZE));

    // DMA32 checks (< 4 GiB, aligned, non-forbidden)
    REQUIRE(tb376fc_usb_otg_validate_dma32(0x88000000ULL, 65536ULL, 4096ULL));
    REQUIRE(!tb376fc_usb_otg_validate_dma32(0x88000004ULL, 65536ULL, 4096ULL)); // unaligned
    REQUIRE(!tb376fc_usb_otg_validate_dma32(0x100000000ULL, 65536ULL, 4096ULL)); // >= 4 GiB
    REQUIRE(!tb376fc_usb_otg_validate_dma32(0xfc800000ULL, 65536ULL, 4096ULL));  // display rdump
    REQUIRE(!tb376fc_usb_otg_validate_dma32(0ULL, 4096ULL, 4096ULL));

    // SPMI Observer RO command validation (strictly OP_EXT_READL = 1)
    const uint32_t validCmd = tb376fc_usb_otg_spmi_build_obs_cmd(0x0bU);
    REQUIRE(tb376fc_usb_otg_spmi_validate_obs_cmd(validCmd));
    REQUIRE(!tb376fc_usb_otg_spmi_validate_obs_cmd(0U));                        // OP_EXT_WRITEL = 0!
    REQUIRE(!tb376fc_usb_otg_spmi_validate_obs_cmd((UINT32_C(2) << 27U) | 0x50U));
    REQUIRE(!tb376fc_usb_otg_spmi_validate_obs_cmd(validCmd | 0x01U));          // nonzero byte_cnt
    std::printf("[PASS] Test 1: Forbidden PA, DMA32 & SPMI RO guard\n");
}

// ============================================================================
// Test 2: Simulated SPMI v7.0.2 Observer RO Type-C CC Decoding
// ============================================================================
struct SimSpmi {
    uint32_t version = 0x70020000U;
    uint32_t apidMap[1024] = {};
    uint8_t regs[1024][256] = {};
    uint32_t lastRdata[1024] = {};
    uint32_t lastSts[1024] = {};
    uint32_t writeRejections = 0U;
    uint32_t readOps = 0U;
};

int simSpmiReadCore(void *raw, uint32_t off, uint32_t *out) {
    SimSpmi *s = static_cast<SimSpmi *>(raw);
    if (off == 0U) {
        *out = s->version;
        return 0;
    }
    if (off >= 0x2000U && off < 0x3000U && (off & 3U) == 0U) {
        *out = s->apidMap[(off - 0x2000U) / 4U];
        return 0;
    }
    return -1;
}

int simSpmiWriteObsCmd(void *raw, uint32_t off, uint32_t cmd) {
    SimSpmi *s = static_cast<SimSpmi *>(raw);
    if (!tb376fc_usb_otg_spmi_validate_obs_cmd(cmd)) {
        s->writeRejections += 1U;
        return -1;
    }
    const uint32_t apid = off / 0x20U;
    const uint8_t regOff = static_cast<uint8_t>((cmd >> 4U) & 0xffU);
    if (apid >= 1024U) return -1;
    s->lastRdata[apid] = s->regs[apid][regOff];
    s->lastSts[apid] = 0x01U; // DONE
    s->readOps += 1U;
    return 0;
}

int simSpmiReadObs(void *raw, uint32_t off, uint32_t *out) {
    SimSpmi *s = static_cast<SimSpmi *>(raw);
    const uint32_t apid = off / 0x20U;
    const uint32_t reg  = off % 0x20U;
    if (apid >= 1024U) return -1;
    if (reg == 0x08U) { *out = s->lastSts[apid]; return 0; }
    if (reg == 0x18U) { *out = s->lastRdata[apid]; return 0; }
    return -1;
}

void testSpmiObserverCcDecoding() {
    SimSpmi sim;
    sim.apidMap[12] = (static_cast<uint32_t>(TB376FC_OTG_PPID_SDAM71_USB_MODE) << 8U);
    sim.apidMap[40] = (static_cast<uint32_t>(TB376FC_OTG_PPID_SCHG_USB) << 8U);
    sim.apidMap[41] = (static_cast<uint32_t>(TB376FC_OTG_PPID_SCHG_TYPEC) << 8U);
    sim.apidMap[88] = (static_cast<uint32_t>(TB376FC_OTG_PPID_EUSB2_REPEATER) << 8U);

    sim.regs[88][TB376FC_OTG_REG_PERPH_TYPE]    = 0x24U;
    sim.regs[88][TB376FC_OTG_REG_PERPH_SUBTYPE] = 0x02U;

    Tb376fcOtgSpmiOps ops = {&sim, simSpmiReadCore, simSpmiReadObs, simSpmiWriteObsCmd, nullptr};
    Tb376fcOtgSpmiLayout layout;
    REQUIRE(tb376fc_usb_otg_spmi_init(&ops, &layout) == TB376FC_OTG_OK);
    REQUIRE(layout.initialized);
    REQUIRE(layout.apidSdam71 == 12);
    REQUIRE(layout.apidSchgUsb == 40);
    REQUIRE(layout.apidSchgTypec == 41);
    REQUIRE(layout.apidEusb2Rep == 88);

    Tb376fcOtgSpmiSnapshot snap;
    // 2a. PC Host Rp-Default on CC1 (UFP/Sink, VBUS present)
    sim.regs[40][TB376FC_OTG_SCHG_USB_INT_RT_STS]   = 0x01U;
    sim.regs[41][TB376FC_OTG_TYPEC_REG_SNK_STATUS]  = 0x01U; // Rp-Default
    sim.regs[41][TB376FC_OTG_TYPEC_REG_SRC_STATUS]  = 0x00U;
    sim.regs[41][TB376FC_OTG_TYPEC_REG_SM_STATUS]   = 0x08U;
    sim.regs[41][TB376FC_OTG_TYPEC_REG_MISC_STATUS] = 0x01U; // Attached, CC1, Sink
    REQUIRE(tb376fc_usb_otg_spmi_sample_ro(&ops, &layout, &snap) == TB376FC_OTG_OK);
    REQUIRE(snap.valid && snap.attached && snap.vbusPresent);
    REQUIRE(snap.polarity == TB376FC_OTG_CC_CC1);
    REQUIRE(snap.role == TB376FC_OTG_ROLE_SINK_UFP);
    REQUIRE(snap.rpLevel == TB376FC_OTG_RP_DEFAULT_USB);
    REQUIRE(snap.hasEusb2Repeater && snap.eusb2PerphType == 0x24U);

    // 2b. Rp-1.5A on CC2, then Rp-3.0A on CC2
    sim.regs[41][TB376FC_OTG_TYPEC_REG_SNK_STATUS]  = 0x02U;
    sim.regs[41][TB376FC_OTG_TYPEC_REG_MISC_STATUS] = 0x03U; // Attached + CC2
    REQUIRE(tb376fc_usb_otg_spmi_sample_ro(&ops, &layout, &snap) == TB376FC_OTG_OK);
    REQUIRE(snap.polarity == TB376FC_OTG_CC_CC2 && snap.rpLevel == TB376FC_OTG_RP_1500MA);

    sim.regs[41][TB376FC_OTG_TYPEC_REG_SNK_STATUS]  = 0x04U;
    REQUIRE(tb376fc_usb_otg_spmi_sample_ro(&ops, &layout, &snap) == TB376FC_OTG_OK);
    REQUIRE(snap.rpLevel == TB376FC_OTG_RP_3P0A);

    // 2c. External Rd pull-down (DFP/Source) on CC1 and CC2
    sim.regs[40][TB376FC_OTG_SCHG_USB_INT_RT_STS]   = 0x00U;
    sim.regs[41][TB376FC_OTG_TYPEC_REG_SNK_STATUS]  = 0x00U;
    sim.regs[41][TB376FC_OTG_TYPEC_REG_MISC_STATUS] = 0x05U; // Attached + DFP/Source + CC1
    REQUIRE(tb376fc_usb_otg_spmi_sample_ro(&ops, &layout, &snap) == TB376FC_OTG_OK);
    REQUIRE(snap.attached && snap.role == TB376FC_OTG_ROLE_SOURCE_DFP && snap.polarity == TB376FC_OTG_CC_CC1);

    sim.regs[41][TB376FC_OTG_TYPEC_REG_MISC_STATUS] = 0x07U; // Attached + DFP/Source + CC2
    REQUIRE(tb376fc_usb_otg_spmi_sample_ro(&ops, &layout, &snap) == TB376FC_OTG_OK);
    REQUIRE(snap.attached && snap.role == TB376FC_OTG_ROLE_SOURCE_DFP && snap.polarity == TB376FC_OTG_CC_CC2);

    // 2d. Audio Accessory (Ra/Ra) & Debug Accessory (Rd/Rd)
    sim.regs[41][TB376FC_OTG_TYPEC_REG_MISC_STATUS] = 0x21U;
    REQUIRE(tb376fc_usb_otg_spmi_sample_ro(&ops, &layout, &snap) == TB376FC_OTG_OK);
    REQUIRE(snap.role == TB376FC_OTG_ROLE_AUDIO_ACC);

    sim.regs[41][TB376FC_OTG_TYPEC_REG_MISC_STATUS] = 0x01U;
    sim.regs[41][TB376FC_OTG_TYPEC_REG_SNK_STATUS]  = 0x08U;
    REQUIRE(tb376fc_usb_otg_spmi_sample_ro(&ops, &layout, &snap) == TB376FC_OTG_OK);
    REQUIRE(snap.role == TB376FC_OTG_ROLE_DEBUG_ACC);

    // 2e. SDAM71 fallback encoding (when SCHG_TYPEC APID is absent)
    tb376fc_usb_otg_decode_spmi_cc(0, 0, 0, 0, 0, 4U, false, false, true, &snap);
    REQUIRE(snap.attached && snap.polarity == TB376FC_OTG_CC_CC2 && snap.role == TB376FC_OTG_ROLE_SINK_UFP);
    tb376fc_usb_otg_decode_spmi_cc(0, 0, 0, 0, 0, 5U, false, false, true, &snap);
    REQUIRE(snap.attached && snap.polarity == TB376FC_OTG_CC_CC1 && snap.role == TB376FC_OTG_ROLE_SOURCE_DFP);
    REQUIRE(sim.writeRejections == 0U && sim.readOps > 0U);
    std::printf("[PASS] Test 2: SPMI v7.0.2 Observer RO CC decoding (Rp/Rd/CC1/CC2/Acc/SDAM71)\n");
}

// ============================================================================
// Test 3: ADSP PMIC_RTR_ADSP_APPS UCSI v2 (0x800b), AltMode (0x800c) & Mux
// ============================================================================
struct SimGlinkMux {
    bool ready = true;
    uint16_t assignedLcid = 2U;
    uint32_t battPktsRemaining = 2U; // SmartBattery 0x800a packets MUST NOT be stolen!
    uint8_t lastUcsiCmd = 0U;
    uint32_t connectorPartnerType = 1U; // 1=DFP (PC Host -> we are Sink/UFP), 2=UFP (external Rd -> we are Source/DFP)
    bool connectorConnected = true;
    bool powerSource = false;
    bool queuedAltMode = true;
};

bool simMuxReady(void *raw) { return static_cast<SimGlinkMux *>(raw)->ready; }

int simMuxOpen(void *raw, const char *ch, uint32_t ownerFilter, uint16_t *outLcid) {
    SimGlinkMux *m = static_cast<SimGlinkMux *>(raw);
    if (std::strcmp(ch, TB376FC_OTG_GLINK_CHAN_PMIC_RTR) != 0 || ownerFilter != TB376FC_OTG_GLINK_OWNER_UCSI) {
        return -1;
    }
    *outLcid = m->assignedLcid;
    return 0;
}

int simMuxSend(void *raw, uint16_t lcid, const void *payload, uint32_t len) {
    SimGlinkMux *m = static_cast<SimGlinkMux *>(raw);
    if (lcid != m->assignedLcid || len < 12U) return -1;
    const uint8_t *p = static_cast<const uint8_t *>(payload);
    if (getLe32(p + 0U) != TB376FC_OTG_GLINK_OWNER_UCSI) return -1;
    const uint32_t op = getLe32(p + 8U);
    if (op == TB376FC_OTG_UCSI_OP_WRITE_BUF && len >= 64U) {
        m->lastUcsiCmd = p[20];
    }
    return 0;
}

int simMuxRecv(void *raw, uint16_t lcid, uint32_t ownerFilter, void *outBuf, uint32_t outCap, uint32_t *outLen) {
    SimGlinkMux *m = static_cast<SimGlinkMux *>(raw);
    if (lcid != m->assignedLcid) return -1;
    // Never touch SmartBattery 0x800a queue!
    REQUIRE(ownerFilter == TB376FC_OTG_GLINK_OWNER_UCSI || ownerFilter == TB376FC_OTG_GLINK_OWNER_ALTMODE);
    uint8_t *buf = static_cast<uint8_t *>(outBuf);

    if (ownerFilter == TB376FC_OTG_GLINK_OWNER_ALTMODE) {
        if (!m->queuedAltMode || outCap < 32U) return -2;
        std::memset(buf, 0, 32U);
        putLe32(buf + 0U, TB376FC_OTG_GLINK_OWNER_ALTMODE);
        putLe32(buf + 4U, TB376FC_OTG_GLINK_TYPE_NOTIFY);
        putLe32(buf + 8U, (static_cast<uint32_t>(TB376FC_OTG_ALT_SVID_DP) << 16U) | TB376FC_OTG_ALT_OP_NOTIFY_IND);
        buf[12] = 0U;      // port 0
        buf[13] = 1U;      // CC2
        buf[20] = 0x44U;   // HPD=1, Pin D (2-lane DP + 2-lane USB3 SS)
        *outLen = 32U;
        m->queuedAltMode = false;
        return 0;
    }

    if (outCap < 64U) return -1;
    std::memset(buf, 0, 64U);
    putLe32(buf + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
    putLe32(buf + 4U, TB376FC_OTG_GLINK_TYPE_REQ_RESP);
    putLe32(buf + 8U, TB376FC_OTG_UCSI_OP_READ_BUF);
    putLe16(buf + 12U, 0x0200U); // UCSI v2.0
    putLe32(buf + 16U, UINT32_C(1) << 31U); // CCI Command Completed
    buf[20] = m->lastUcsiCmd;
    uint8_t *msgIn = buf + 28U;
    if (m->lastUcsiCmd == TB376FC_OTG_UCSI_CMD_GET_CAPABILITY) {
        putLe32(msgIn + 0U, 0x00004046U);
        msgIn[4] = 1U; // 1 connector
        msgIn[8] = 2U; // 2 alt modes
        putLe16(msgIn + 10U, 0x0120U);
        putLe16(msgIn + 12U, 0x0300U);
        putLe16(msgIn + 14U, 0x0130U);
    } else if (m->lastUcsiCmd == TB376FC_OTG_UCSI_CMD_GET_CONNECTOR_STATUS) {
        uint32_t w0 = 0x0001U | (3U << 16U); // powerOpMode=3 (PD)
        if (m->connectorConnected) {
            w0 |= (UINT32_C(1) << 19U);
            if (m->powerSource) w0 |= (UINT32_C(1) << 20U);
            w0 |= (UINT32_C(0x03) << 21U); // USB + AltMode
            w0 |= ((m->connectorPartnerType & 7U) << 29U);
        }
        putLe32(msgIn + 0U, w0);
        putLe32(msgIn + 4U, (300U << 10U)); // 3000 mA RDO
    }
    putLe32(buf + 60U, 0U); // rc = 0
    *outLen = 64U;
    return 0;
}

void testUcsiV2AndGlinkMux() {
    Tb376fcOtgUcsiState ucsi;
    tb376fc_usb_otg_ucsi_init(&ucsi);

    // Mutating UCSI commands (SET_PDR, SET_UOR, PPM_RESET, etc.) MUST be blocked when locked!
    uint8_t buf[64];
    size_t len = 0U;
    const uint32_t blkBefore = tb376fc_usb_otg_blocked_host_swaps;
    REQUIRE(tb376fc_usb_otg_ucsi_build_cmd_req(&ucsi, TB376FC_OTG_UCSI_CMD_SET_PDR, 1U, 1ULL, true, true, buf, sizeof(buf), &len) == TB376FC_OTG_ERR_DEVICE_LOCKED);
    REQUIRE(tb376fc_usb_otg_ucsi_build_cmd_req(&ucsi, TB376FC_OTG_UCSI_CMD_SET_UOR, 1U, 1ULL, true, true, buf, sizeof(buf), &len) == TB376FC_OTG_ERR_DEVICE_LOCKED);
    REQUIRE(tb376fc_usb_otg_ucsi_build_cmd_req(&ucsi, TB376FC_OTG_UCSI_CMD_PPM_RESET, 1U, 0ULL, true, true, buf, sizeof(buf), &len) == TB376FC_OTG_ERR_DEVICE_LOCKED);
    REQUIRE(tb376fc_usb_otg_blocked_host_swaps == blkBefore + 3U);

    // Non-mutating read commands are allowed while locked
    REQUIRE(tb376fc_usb_otg_ucsi_build_cmd_req(&ucsi, TB376FC_OTG_UCSI_CMD_GET_CONNECTOR_STATUS, 1U, 0ULL, true, false, buf, sizeof(buf), &len) == TB376FC_OTG_OK);
    REQUIRE(len == 64U);

    // Poll via simulated non-destructive GLINK mux (owner 0x800b + 0x800c, SmartBattery 0x800a untouched!)
    SimGlinkMux mux;
    Tb376fcOtgGlinkOps glinkOps = {&mux, simMuxReady, simMuxOpen, simMuxSend, simMuxRecv};
    uint16_t lcid = 0U;
    REQUIRE(tb376fc_usb_otg_ucsi_poll_via_mux(&glinkOps, &lcid, &ucsi, true) == TB376FC_OTG_OK);
    REQUIRE(lcid == 2U);
    REQUIRE(mux.battPktsRemaining == 2U); // SmartBattery ring completely untouched
    REQUIRE(ucsi.hasCapability && ucsi.ucsiVersionBcd == 0x0200U);
    REQUIRE(ucsi.capAttributes == 0x4046U && ucsi.numConnectors == 1U && ucsi.bcdPdVersion == 0x0300U);
    REQUIRE(ucsi.hasConnectorStatus && ucsi.connected && ucsi.role == TB376FC_OTG_ROLE_SINK_UFP);
    REQUIRE(ucsi.negotiatedCurrentMa == 3000U);
    REQUIRE(ucsi.hasAltMode && ucsi.altmodePolarity == TB376FC_OTG_CC_CC2 && ucsi.dpPinAssignment == 4U && ucsi.usb3SuperSpeedConcurrent);

    // Switch UCSI partner to downstream peripheral (pType=2 UFP -> we are DFP/Source)
    mux.connectorPartnerType = 2U;
    mux.powerSource = true;
    REQUIRE(tb376fc_usb_otg_ucsi_poll_via_mux(&glinkOps, &lcid, &ucsi, false) == TB376FC_OTG_OK);
    REQUIRE(ucsi.connected && ucsi.role == TB376FC_OTG_ROLE_SOURCE_DFP && ucsi.powerRoleSource);
    std::printf("[PASS] Test 3: UCSI v2 (0x800b) + DP-AltMode (0x800c) + GLINK mux & mutating cmd block\n");
}

// ============================================================================
// Test 4: CRITICAL SAFETY LAW — PC-Cable Hard-Latch Proves ZERO Writes
// ============================================================================
struct WriteTrapMmio {
    uint32_t writeCount = 0U;
    uint32_t gctl = (TB376FC_OTG_DWC3_PRTCAP_DEVICE << TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT);
    uint32_t gsts = TB376FC_OTG_DWC3_CURMOD_DEVICE;
    uint32_t dctl = TB376FC_OTG_DWC3_DCTL_RUN_STOP;
    uint32_t dsts = 0U;
};

int trapRead32(void *raw, uint64_t pa, uint32_t *out) {
    WriteTrapMmio *t = static_cast<WriteTrapMmio *>(raw);
    const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);
    if (off == TB376FC_OTG_DWC3_GSNPSID) { *out = TB376FC_OTG_DWC3_GSNPSID_3110; return 0; }
    if (off == TB376FC_OTG_DWC3_GCTL)    { *out = t->gctl; return 0; }
    if (off == TB376FC_OTG_DWC3_GSTS)    { *out = t->gsts; return 0; }
    if (off == TB376FC_OTG_DWC3_DCTL)    { *out = t->dctl; return 0; }
    if (off == TB376FC_OTG_DWC3_DSTS)    { *out = t->dsts; return 0; }
    *out = 0U;
    return 0;
}

int trapWrite32(void *raw, uint64_t, uint32_t) {
    static_cast<WriteTrapMmio *>(raw)->writeCount += 1U;
    return 0;
}

void testPcCableHardLatchSafety() {
    WriteTrapMmio trap;
    Tb376fcOtgMmioOps trapOps = {&trap, trapRead32, trapWrite32, nullptr, nullptr, nullptr};
    std::vector<uint8_t> dummyArena(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
    Tb376fcOtgDmaArena dma = {dummyArena.data(), 0x80000000ULL, TB376FC_XHCI_DMA_ARENA_BYTES};

    Tb376fcOtgDwc3RoSnapshot dwc3Snap;
    REQUIRE(tb376fc_usb_otg_dwc3_probe_ro(&trapOps, &dwc3Snap) == TB376FC_OTG_OK);
    REQUIRE(dwc3Snap.valid && dwc3Snap.deviceCtrlRunning);
    REQUIRE(trap.writeCount == 0U);

    // Spoofed Rd (Source/DFP) snapshot
    Tb376fcOtgSpmiSnapshot spoofRd;
    std::memset(&spoofRd, 0, sizeof(spoofRd));
    spoofRd.valid    = true;
    spoofRd.attached = true;
    spoofRd.polarity = TB376FC_OTG_CC_CC1;
    spoofRd.role     = TB376FC_OTG_ROLE_SOURCE_DFP;

    // 4a. usb-dbg=1 + usb-otg=1 + spoofed Rd -> HARD-LATCHED, STRICTLY 0 WRITES!
    Tb376fcOtgBootConfig cfg = {true, false, true, false, 1000U};
    Tb376fcOtgController ctrl;
    tb376fc_usb_otg_controller_init(&ctrl, &cfg);
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &spoofRd, nullptr, &dwc3Snap);
    REQUIRE(ctrl.deviceModeLocked && !ctrl.hostSwapAuthorized);
    REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &trapOps, &dma) == TB376FC_OTG_ERR_DEVICE_LOCKED);
    REQUIRE(trap.writeCount == 0U && ctrl.blockedHostSwaps >= 1U);

    // 4b. usb-ncm=1 + usb-otg=1 + spoofed Rd -> HARD-LATCHED, STRICTLY 0 WRITES!
    cfg = {false, true, true, false, 1000U};
    tb376fc_usb_otg_controller_init(&ctrl, &cfg);
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &spoofRd, nullptr, &dwc3Snap);
    REQUIRE(ctrl.deviceModeLocked && !ctrl.hostSwapAuthorized);
    REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &trapOps, &dma) == TB376FC_OTG_ERR_DEVICE_LOCKED);
    REQUIRE(trap.writeCount == 0U);

    // 4c. Default passive mode (usb-otg=0, no dbg/ncm) + Rd -> HARD-LATCHED, STRICTLY 0 WRITES!
    cfg = {false, false, false, false, 1000U};
    tb376fc_usb_otg_controller_init(&ctrl, &cfg);
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &spoofRd, nullptr, &dwc3Snap);
    REQUIRE(ctrl.deviceModeLocked && !ctrl.hostSwapAuthorized);
    REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &trapOps, &dma) == TB376FC_OTG_ERR_DEVICE_LOCKED);
    REQUIRE(trap.writeCount == 0U);

    // 4d. usb-otg=1 (no dbg/ncm) + Rp (PC Host) or ambiguous conflict -> LOCKED, 0 WRITES!
    cfg = {false, false, true, false, 1000U};
    tb376fc_usb_otg_controller_init(&ctrl, &cfg);
    Tb376fcOtgSpmiSnapshot rpSnap = spoofRd;
    rpSnap.role = TB376FC_OTG_ROLE_SINK_UFP;
    rpSnap.vbusPresent = true;
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &rpSnap, nullptr, &dwc3Snap);
    REQUIRE(ctrl.deviceModeLocked && !ctrl.hostSwapAuthorized);
    // Conflict between SPMI=Rd and UCSI=Rp -> conservative LOCKED!
    Tb376fcOtgUcsiState ucsiRp;
    tb376fc_usb_otg_ucsi_init(&ucsiRp);
    ucsiRp.hasConnectorStatus = true;
    ucsiRp.connected = true;
    ucsiRp.role = TB376FC_OTG_ROLE_SINK_UFP;
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &spoofRd, &ucsiRp, &dwc3Snap);
    REQUIRE(ctrl.deviceModeLocked && !ctrl.hostSwapAuthorized);
    REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &trapOps, &dma) == TB376FC_OTG_ERR_DEVICE_LOCKED);
    REQUIRE(trap.writeCount == 0U);

    // 4e. usb-dbg=1 + usb-otg=1 + allow-swap=1:
    //     MUST stay locked until genuine PC cable unplug (attached=0, vbus=0) -> THEN Rd unlocks!
    cfg = {true, true, true, true, 1000U};
    tb376fc_usb_otg_controller_init(&ctrl, &cfg);
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &spoofRd, nullptr, &dwc3Snap);
    REQUIRE(ctrl.deviceModeLocked && !ctrl.hostSwapAuthorized); // NO unplug observed yet -> STILL LOCKED!
    REQUIRE(trap.writeCount == 0U);

    Tb376fcOtgSpmiSnapshot detachSnap;
    std::memset(&detachSnap, 0, sizeof(detachSnap));
    detachSnap.valid = true;
    detachSnap.attached = false;
    detachSnap.vbusPresent = false;
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &detachSnap, nullptr, &dwc3Snap);
    REQUIRE(ctrl.deviceModeLocked && ctrl.sawPcUnplugAfterLatch);
    // Now external Rd plugs in after genuine PC unplug -> authorized!
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &spoofRd, nullptr, &dwc3Snap);
    REQUIRE(!ctrl.deviceModeLocked && ctrl.hostSwapAuthorized);
    // If PC Rp reattaches -> immediately re-locks!
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &rpSnap, nullptr, &dwc3Snap);
    REQUIRE(ctrl.deviceModeLocked && !ctrl.hostSwapAuthorized && !ctrl.sawPcUnplugAfterLatch);
    REQUIRE(trap.writeCount == 0U);
    std::printf("[PASS] Test 4: PC-cable hard-latch safety (0 writes under usb-dbg/usb-ncm/Rp/conflict)\n");
}

// ============================================================================
// Simulated SM8735P DWC3 3.11a + xHCI 1.10 Hardware Model
// ============================================================================
struct SimUsbDevice {
    bool attached = false;
    uint8_t speed = TB376FC_XHCI_SPEED_FS;
    uint8_t devDesc[18] = {};
    std::vector<uint8_t> cfgDesc;
    std::vector<uint8_t> hidReport;
    std::vector<uint8_t> hidReportDescIf0;
    std::vector<uint8_t> hidReportDescIf1;
    bool isMsc = false;
    uint32_t mscBlockSize = 512U;
    uint32_t lastCbwTag = 0U;
    uint8_t lastScsiOp = 0U;
    uint32_t lastScsiLba = 0U;
    uint16_t lastScsiBlocks = 0U;
    uint32_t lastCbwDataLen = 0U;
    uint8_t mscStage = 0U; // 0=CBW, 1=Data, 2=CSW
    std::vector<uint8_t> mscStorage;
    uint8_t configSet = 0U;
    bool bootProtoSet = false;
};

struct SimXhciHw {
    // DWC3 core registers
    uint32_t gsnpsid = TB376FC_OTG_DWC3_GSNPSID_3110;
    uint32_t gctl = (TB376FC_OTG_DWC3_PRTCAP_DEVICE << TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT);
    uint32_t gsts = TB376FC_OTG_DWC3_CURMOD_DEVICE;
    uint32_t dctl = TB376FC_OTG_DWC3_DCTL_RUN_STOP;
    uint32_t dsts = 0U;
    uint32_t gusb2phycfg0 = TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY;
    uint32_t gusb3pipectl0 = TB376FC_OTG_DWC3_GUSB3PIPE_SUSPHY;

    // xHCI capability & operational registers
    uint32_t capLen = 0x20U;
    uint16_t hciVer = 0x0110U;
    uint32_t dbOff  = 0x0480U;
    uint32_t rtsOff = 0x0440U;
    bool csz64 = false;
    uint32_t maxSlots = 8U;
    uint32_t maxPorts = 4U;
    uint32_t maxScratchpads = 2U;

    uint32_t usbcmd = 0U;
    uint32_t usbsts = TB376FC_XHCI_STS_HCH;
    uint32_t configReg = 0U;
    uint64_t dcbaap = 0ULL;
    uint64_t crcr = 0ULL;
    uint32_t iman = 0U;
    uint32_t erstsz = 0U;
    uint64_t erstba = 0ULL;
    uint64_t erdp = 0ULL;
    uint32_t portsc[4] = {};

    // DMA memory window backing
    uint8_t *dmaVirt = nullptr;
    uint64_t dmaPhys = 0ULL;
    uint32_t dmaSize = 0U;

    // Internal xHCI controller ring trackers
    uint32_t cmdDeqIdx = 0U;
    uint8_t  cmdCycle = 1U;
    uint32_t evtEnqIdx = 0U;
    uint8_t  evtCycle = 1U;
    uint8_t  nextSlotId = 1U;

    struct SlotState {
        bool enabled = false;
        uint8_t portNum = 0U;
        uint64_t epDeqPhys[32] = {};
        uint8_t epCycle[32] = {};
        bool epHalted[32] = {};
    } slots[9] = {};

    SimUsbDevice ports[4];
    uint32_t totalWrites = 0U;
    uint32_t coreResetWrites = 0U;
    uint32_t resetEpCount = 0U;
    uint32_t setTrDeqCount = 0U;
    uint32_t botResetCount = 0U;
    uint32_t clearHaltCount = 0U;
    uint32_t injectNextXferCc = 0U;
    uint8_t  injectTargetDci = 0U;
    bool     injectBadCswSig = false;
    bool     injectBadCswTag = false;

    uint8_t *physToPtr(uint64_t pa, size_t len) {
        if (pa < dmaPhys || pa + len > dmaPhys + dmaSize) return nullptr;
        return dmaVirt + (pa - dmaPhys);
    }

    void pushEvent(uint64_t param, uint32_t status, uint32_t ctrlNoCyc) {
        uint8_t *erst = physToPtr(erstba, 16U);
        REQUIRE(erst != nullptr);
        const uint64_t evtBase = static_cast<uint64_t>(getLe32(erst)) | (static_cast<uint64_t>(getLe32(erst + 4U)) << 32U);
        const uint32_t segSize = getLe32(erst + 8U);
        REQUIRE(segSize == TB376FC_XHCI_EVT_RING_TRBS);
        uint8_t *slot = physToPtr(evtBase + static_cast<uint64_t>(evtEnqIdx) * 16U, 16U);
        REQUIRE(slot != nullptr);
        putLe32(slot + 0U, static_cast<uint32_t>(param & UINT64_C(0xffffffff)));
        putLe32(slot + 4U, static_cast<uint32_t>((param >> 32U) & UINT64_C(0xffffffff)));
        putLe32(slot + 8U, status);
        putLe32(slot + 12U, (ctrlNoCyc & ~UINT32_C(1)) | static_cast<uint32_t>(evtCycle & 1U));
        evtEnqIdx += 1U;
        if (evtEnqIdx >= segSize) {
            evtEnqIdx = 0U;
            evtCycle ^= 1U;
        }
        iman |= TB376FC_XHCI_IMAN_IP;
    }

    void processCommandRing() {
        const uint64_t cmdBase = crcr & ~UINT64_C(0x3f);
        for (uint32_t guard = 0U; guard < 64U; ++guard) {
            const uint64_t trbPa = cmdBase + static_cast<uint64_t>(cmdDeqIdx) * 16U;
            uint8_t *trb = physToPtr(trbPa, 16U);
            REQUIRE(trb != nullptr);
            const uint32_t ctrl = getLe32(trb + 12U);
            if ((ctrl & 1U) != static_cast<uint32_t>(cmdCycle & 1U)) break;

            const uint32_t type = (ctrl >> 10U) & 0x3fU;
            if (type == TB376FC_XHCI_TRB_LINK) {
                cmdDeqIdx = 0U;
                if ((ctrl & 2U) != 0U) cmdCycle ^= 1U;
                continue;
            }
            cmdDeqIdx += 1U;

            if (type == TB376FC_XHCI_TRB_NOOP_CMD) {
                pushEvent(trbPa, TB376FC_XHCI_CC_SUCCESS << 24U, TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U);
            } else if (type == TB376FC_XHCI_TRB_ENABLE_SLOT) {
                uint8_t sid = 0U;
                for (uint8_t s = 1U; s <= maxSlots; ++s) {
                    if (!slots[s].enabled) { sid = s; slots[s].enabled = true; break; }
                }
                const uint32_t cc = (sid > 0U) ? TB376FC_XHCI_CC_SUCCESS : 9U;
                pushEvent(trbPa, cc << 24U, (TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U) | (static_cast<uint32_t>(sid) << 24U));
            } else if (type == TB376FC_XHCI_TRB_DISABLE_SLOT) {
                const uint8_t sid = static_cast<uint8_t>((ctrl >> 24U) & 0xffU);
                if (sid >= 1U && sid <= 8U) slots[sid] = SlotState{};
                pushEvent(trbPa, TB376FC_XHCI_CC_SUCCESS << 24U, (TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U) | (static_cast<uint32_t>(sid) << 24U));
            } else if (type == TB376FC_XHCI_TRB_ADDRESS_DEVICE || type == TB376FC_XHCI_TRB_CONFIG_EP) {
                const uint8_t sid = static_cast<uint8_t>((ctrl >> 24U) & 0xffU);
                const uint64_t inCtxPa = static_cast<uint64_t>(getLe32(trb + 0U)) | (static_cast<uint64_t>(getLe32(trb + 4U)) << 32U);
                const uint32_t ctxSz = csz64 ? 64U : 32U;
                uint8_t *inCtx = physToPtr(inCtxPa, ctxSz * 33U);
                REQUIRE(inCtx != nullptr && sid >= 1U && sid <= 8U && slots[sid].enabled);
                const uint32_t addFlags = getLe32(inCtx + 4U);
                uint8_t *slotCtx = inCtx + ctxSz;
                if (type == TB376FC_XHCI_TRB_ADDRESS_DEVICE) {
                    slots[sid].portNum = static_cast<uint8_t>((getLe32(slotCtx + 4U) >> 16U) & 0xffU);
                }
                for (uint32_t dci = 1U; dci < 32U; ++dci) {
                    if ((addFlags & (UINT32_C(1) << dci)) != 0U) {
                        uint8_t *epCtx = inCtx + (dci + 1U) * ctxSz;
                        const uint64_t deq = static_cast<uint64_t>(getLe32(epCtx + 8U)) | (static_cast<uint64_t>(getLe32(epCtx + 12U)) << 32U);
                        slots[sid].epDeqPhys[dci] = deq & ~UINT64_C(0xf);
                        slots[sid].epCycle[dci]   = static_cast<uint8_t>(deq & 1U);
                    }
                }
                // Mirror Slot Context into DCBAA[sid] Output Device Context
                uint8_t *dcbaa = physToPtr(dcbaap, 256U);
                REQUIRE(dcbaa != nullptr);
                const uint64_t outDevPa = static_cast<uint64_t>(getLe32(dcbaa + sid * 8U)) |
                                          (static_cast<uint64_t>(getLe32(dcbaa + sid * 8U + 4U)) << 32U);
                uint8_t *outDev = physToPtr(outDevPa, ctxSz);
                REQUIRE(outDev != nullptr);
                std::memcpy(outDev, slotCtx, ctxSz);
                pushEvent(trbPa, TB376FC_XHCI_CC_SUCCESS << 24U, (TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U) | (static_cast<uint32_t>(sid) << 24U));
            } else if (type == TB376FC_XHCI_TRB_RESET_EP) {
                const uint8_t sid = static_cast<uint8_t>((ctrl >> 24U) & 0xffU);
                const uint8_t dci = static_cast<uint8_t>((ctrl >> 16U) & 0x1fU);
                REQUIRE(sid >= 1U && sid <= 8U && slots[sid].enabled && dci >= 1U && dci < 32U);
                slots[sid].epHalted[dci] = false;
                resetEpCount += 1U;
                pushEvent(trbPa, TB376FC_XHCI_CC_SUCCESS << 24U,
                          (TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U) | (static_cast<uint32_t>(sid) << 24U));
            } else if (type == TB376FC_XHCI_TRB_SET_TR_DEQ) {
                const uint8_t sid = static_cast<uint8_t>((ctrl >> 24U) & 0xffU);
                const uint8_t dci = static_cast<uint8_t>((ctrl >> 16U) & 0x1fU);
                REQUIRE(sid >= 1U && sid <= 8U && slots[sid].enabled && dci >= 1U && dci < 32U);
                const uint64_t deq = static_cast<uint64_t>(getLe32(trb + 0U)) |
                                     (static_cast<uint64_t>(getLe32(trb + 4U)) << 32U);
                slots[sid].epDeqPhys[dci] = deq & ~UINT64_C(0xf);
                slots[sid].epCycle[dci]   = static_cast<uint8_t>(deq & 1U);
                setTrDeqCount += 1U;
                pushEvent(trbPa, TB376FC_XHCI_CC_SUCCESS << 24U,
                          (TB376FC_XHCI_TRB_EVT_CMD_COMP << 10U) | (static_cast<uint32_t>(sid) << 24U));
            }
        }
    }

    void processEpDoorbell(uint8_t sid, uint8_t dci) {
        REQUIRE(sid >= 1U && sid <= 8U && slots[sid].enabled && dci >= 1U && dci < 32U);
        if (slots[sid].epHalted[dci]) {
            return;
        }
        const uint8_t pIdx = static_cast<uint8_t>(slots[sid].portNum - 1U);
        REQUIRE(pIdx < maxPorts && ports[pIdx].attached);
        SimUsbDevice &dev = ports[pIdx];
        uint64_t &deqPa = slots[sid].epDeqPhys[dci];
        uint8_t &cyc = slots[sid].epCycle[dci];

        uint8_t setup[8] = {};
        uint64_t dataPa = 0ULL;
        uint32_t dataLen = 0U;
        bool hasData = false;

        for (uint32_t guard = 0U; guard < 64U; ++guard) {
            uint8_t *trb = physToPtr(deqPa, 16U);
            REQUIRE(trb != nullptr);
            const uint32_t ctrl = getLe32(trb + 12U);
            if ((ctrl & 1U) != static_cast<uint32_t>(cyc & 1U)) break;
            const uint32_t type = (ctrl >> 10U) & 0x3fU;
            const uint64_t curPa = deqPa;
            if (type == TB376FC_XHCI_TRB_LINK) {
                deqPa = static_cast<uint64_t>(getLe32(trb)) | (static_cast<uint64_t>(getLe32(trb + 4U)) << 32U);
                if ((ctrl & 2U) != 0U) cyc ^= 1U;
                continue;
            }
            deqPa += 16U;

            if (type == TB376FC_XHCI_TRB_SETUP_STAGE) {
                putLe32(setup + 0U, getLe32(trb + 0U));
                putLe32(setup + 4U, getLe32(trb + 4U));
                hasData = false;
                dataLen = 0U;
            } else if (type == TB376FC_XHCI_TRB_DATA_STAGE) {
                dataPa = static_cast<uint64_t>(getLe32(trb + 0U)) | (static_cast<uint64_t>(getLe32(trb + 4U)) << 32U);
                dataLen = getLe32(trb + 8U) & 0x1ffffU;
                hasData = true;
            } else if (type == TB376FC_XHCI_TRB_STATUS_STAGE) {
                uint32_t residual = 0U;
                if (setup[0] == 0x80U && setup[1] == 0x06U && hasData) {
                    uint8_t *dst = physToPtr(dataPa, dataLen);
                    REQUIRE(dst != nullptr);
                    const uint8_t dType = setup[3];
                    if (dType == TB376FC_USB_DESC_DEVICE) {
                        const uint32_t n = (dataLen < 18U) ? dataLen : 18U;
                        std::memcpy(dst, dev.devDesc, n);
                        residual = dataLen - n;
                    } else if (dType == TB376FC_USB_DESC_CONFIG) {
                        const uint32_t n = (dataLen < dev.cfgDesc.size()) ? dataLen : static_cast<uint32_t>(dev.cfgDesc.size());
                        std::memcpy(dst, dev.cfgDesc.data(), n);
                        residual = dataLen - n;
                    }
                } else if (setup[0] == 0x81U && setup[1] == 0x06U && setup[3] == 0x22U && hasData) {
                    const uint8_t iface = setup[4];
                    const std::vector<uint8_t> &rdesc =
                        (iface == 1U) ? dev.hidReportDescIf1 : dev.hidReportDescIf0;
                    uint8_t *dst = physToPtr(dataPa, dataLen);
                    REQUIRE(dst != nullptr);
                    const uint32_t n = (dataLen < rdesc.size()) ? dataLen : static_cast<uint32_t>(rdesc.size());
                    if (n > 0U) std::memcpy(dst, rdesc.data(), n);
                    residual = dataLen - n;
                } else if (setup[0] == 0x00U && setup[1] == 0x09U) {
                    dev.configSet = setup[2];
                } else if (setup[0] == 0x21U && setup[1] == 0x0bU) {
                    dev.bootProtoSet = (setup[2] == 0U);
                } else if (setup[0] == 0xa1U && setup[1] == 0xfeU && hasData && dataLen >= 1U) {
                    uint8_t *dst = physToPtr(dataPa, 1U);
                    REQUIRE(dst != nullptr);
                    dst[0] = 0U; // Max LUN = 0
                } else if (setup[0] == 0x21U && setup[1] == 0xffU) {
                    botResetCount += 1U;
                    dev.mscStage = 0U;
                } else if (setup[0] == 0x02U && setup[1] == 0x01U) {
                    clearHaltCount += 1U;
                }
                if (injectNextXferCc != 0U && (injectTargetDci == 0U || injectTargetDci == dci)) {
                    const uint32_t fcc = injectNextXferCc;
                    injectNextXferCc = 0U;
                    injectTargetDci = 0U;
                    if (fcc == TB376FC_XHCI_CC_STALL || fcc == TB376FC_XHCI_CC_XACT_ERR ||
                        fcc == TB376FC_XHCI_CC_BABBLE || fcc == TB376FC_XHCI_CC_TRB_ERR ||
                        fcc == TB376FC_XHCI_CC_SPLIT_XACT_ERR) {
                        slots[sid].epHalted[dci] = true;
                    }
                    pushEvent(curPa, (fcc << 24U) | dataLen,
                              (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (static_cast<uint32_t>(dci) << 16U) | (static_cast<uint32_t>(sid) << 24U));
                    break;
                }
                pushEvent(curPa, (TB376FC_XHCI_CC_SUCCESS << 24U) | residual,
                          (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (static_cast<uint32_t>(dci) << 16U) | (static_cast<uint32_t>(sid) << 24U));
            } else if (type == TB376FC_XHCI_TRB_NORMAL) {
                const uint64_t bufPa = static_cast<uint64_t>(getLe32(trb + 0U)) | (static_cast<uint64_t>(getLe32(trb + 4U)) << 32U);
                const uint32_t reqLen = getLe32(trb + 8U) & 0x1ffffU;
                uint8_t *buf = physToPtr(bufPa, reqLen);
                REQUIRE(buf != nullptr);
                if (injectNextXferCc != 0U && (injectTargetDci == 0U || injectTargetDci == dci)) {
                    const uint32_t fcc = injectNextXferCc;
                    injectNextXferCc = 0U;
                    injectTargetDci = 0U;
                    if (fcc == TB376FC_XHCI_CC_STALL || fcc == TB376FC_XHCI_CC_XACT_ERR ||
                        fcc == TB376FC_XHCI_CC_BABBLE || fcc == TB376FC_XHCI_CC_TRB_ERR ||
                        fcc == TB376FC_XHCI_CC_SPLIT_XACT_ERR) {
                        slots[sid].epHalted[dci] = true;
                    }
                    pushEvent(curPa, (fcc << 24U) | reqLen,
                              (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (static_cast<uint32_t>(dci) << 16U) | (static_cast<uint32_t>(sid) << 24U));
                    break;
                }
                uint32_t residual = 0U;
                if (!dev.isMsc) {
                    const uint32_t n = (reqLen < dev.hidReport.size()) ? reqLen : static_cast<uint32_t>(dev.hidReport.size());
                    std::memcpy(buf, dev.hidReport.data(), n);
                    residual = reqLen - n;
                } else if ((dci & 1U) == 0U && dev.mscStage == 0U) {
                    // Bulk OUT: CBW
                    REQUIRE(reqLen == 31U && getLe32(buf) == TB376FC_USB_MSC_CBW_SIG);
                    dev.lastCbwTag = getLe32(buf + 4U);
                    dev.lastCbwDataLen = getLe32(buf + 8U);
                    dev.lastScsiOp = buf[15];
                    dev.lastScsiLba = (static_cast<uint32_t>(buf[17]) << 24U) |
                                      (static_cast<uint32_t>(buf[18]) << 16U) |
                                      (static_cast<uint32_t>(buf[19]) << 8U) |
                                      static_cast<uint32_t>(buf[20]);
                    dev.lastScsiBlocks = static_cast<uint16_t>((static_cast<uint16_t>(buf[22]) << 8U) | buf[23]);
                    dev.mscStage = (dev.lastCbwDataLen > 0U) ? 1U : 2U;
                } else if ((dci & 1U) == 0U && dev.mscStage == 1U) {
                    // Bulk OUT: SCSI WRITE(10) Data
                    if (dev.lastScsiOp == 0x2AU) {
                        const size_t off = static_cast<size_t>(dev.lastScsiLba) * dev.mscBlockSize;
                        REQUIRE(off + reqLen <= dev.mscStorage.size());
                        std::memcpy(dev.mscStorage.data() + off, buf, reqLen);
                    }
                    dev.mscStage = 2U;
                } else if (dev.mscStage == 1U) {
                    // Bulk IN: SCSI Data
                    std::memset(buf, 0, reqLen);
                    if (dev.lastScsiOp == 0x12U && reqLen >= 36U) {
                        buf[0] = 0x00U; buf[1] = 0x80U; // Direct-access removable disk
                        std::memcpy(buf + 8U,  "SanDisk ", 8U);
                        std::memcpy(buf + 16U, "Ultra USB 3.0   ", 16U);
                        std::memcpy(buf + 32U, "1.00", 4U);
                    } else if (dev.lastScsiOp == 0x25U && reqLen >= 8U) {
                        putBe32(buf + 0U, 62530623U); // ~32 GB flash drive
                        putBe32(buf + 4U, dev.mscBlockSize);
                    } else if (dev.lastScsiOp == 0x28U) {
                        const size_t off = static_cast<size_t>(dev.lastScsiLba) * dev.mscBlockSize;
                        REQUIRE(off + reqLen <= dev.mscStorage.size());
                        std::memcpy(buf, dev.mscStorage.data() + off, reqLen);
                    }
                    dev.mscStage = 2U;
                } else {
                    // Bulk IN: CSW
                    REQUIRE(reqLen >= 13U);
                    std::memset(buf, 0, 13U);
                    const uint32_t sig = injectBadCswSig ? UINT32_C(0xdeadbeef) : TB376FC_USB_MSC_CSW_SIG;
                    const uint32_t tag = injectBadCswTag ? (dev.lastCbwTag ^ UINT32_C(0x55aa)) : dev.lastCbwTag;
                    injectBadCswSig = false;
                    injectBadCswTag = false;
                    putLe32(buf + 0U, sig);
                    putLe32(buf + 4U, tag);
                    putLe32(buf + 8U, 0U);
                    buf[12] = 0U;
                    dev.mscStage = 0U;
                }
                pushEvent(curPa, (TB376FC_XHCI_CC_SUCCESS << 24U) | residual,
                          (TB376FC_XHCI_TRB_EVT_TRANSFER << 10U) | (static_cast<uint32_t>(dci) << 16U) | (static_cast<uint32_t>(sid) << 24U));
            }
        }
    }
};

int simXhciRead32(void *raw, uint64_t pa, uint32_t *out) {
    SimXhciHw *hw = static_cast<SimXhciHw *>(raw);
    REQUIRE(pa >= TB376FC_OTG_DWC3_BASE_PA && pa + 4ULL <= TB376FC_OTG_DWC3_BASE_PA + TB376FC_OTG_DWC3_WINDOW_SIZE);
    const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);

    if (off == TB376FC_OTG_DWC3_GSNPSID)       { *out = hw->gsnpsid; return 0; }
    if (off == TB376FC_OTG_DWC3_GCTL)          { *out = hw->gctl; return 0; }
    if (off == TB376FC_OTG_DWC3_GSTS)          { *out = hw->gsts; return 0; }
    if (off == TB376FC_OTG_DWC3_DCTL)          { *out = hw->dctl; return 0; }
    if (off == TB376FC_OTG_DWC3_DSTS)          { *out = hw->dsts; return 0; }
    if (off == TB376FC_OTG_DWC3_GUSB2PHYCFG0)  { *out = hw->gusb2phycfg0; return 0; }
    if (off == TB376FC_OTG_DWC3_GUSB3PIPECTL0) { *out = hw->gusb3pipectl0; return 0; }

    if (off == TB376FC_XHCI_CAP_CAPLENGTH_VER) { *out = hw->capLen | (static_cast<uint32_t>(hw->hciVer) << 16U); return 0; }
    if (off == TB376FC_XHCI_CAP_HCSPARAMS1)    { *out = (hw->maxSlots & 0xffU) | (3U << 8U) | ((hw->maxPorts & 0xffU) << 24U); return 0; }
    if (off == TB376FC_XHCI_CAP_HCSPARAMS2)    { *out = ((hw->maxScratchpads & 0x1fU) << 27U) | (((hw->maxScratchpads >> 5U) & 0x1fU) << 21U); return 0; }
    if (off == TB376FC_XHCI_CAP_HCSPARAMS3)    { *out = 0x000a000aU; return 0; }
    if (off == TB376FC_XHCI_CAP_HCCPARAMS1)    { *out = 0x1U | (hw->csz64 ? 0x4U : 0U); return 0; }
    if (off == TB376FC_XHCI_CAP_DBOFF)         { *out = hw->dbOff; return 0; }
    if (off == TB376FC_XHCI_CAP_RTSOFF)        { *out = hw->rtsOff; return 0; }

    const uint32_t op = hw->capLen;
    if (off == op + TB376FC_XHCI_OP_USBCMD)    { *out = hw->usbcmd; return 0; }
    if (off == op + TB376FC_XHCI_OP_USBSTS)    { *out = hw->usbsts; return 0; }
    if (off == op + TB376FC_XHCI_OP_PAGESIZE)  { *out = 0x1U; return 0; }
    if (off == op + TB376FC_XHCI_OP_CONFIG)    { *out = hw->configReg; return 0; }
    for (uint32_t p = 0U; p < hw->maxPorts; ++p) {
        if (off == op + TB376FC_XHCI_OP_PORTSC(p)) { *out = hw->portsc[p]; return 0; }
    }
    if (off == hw->rtsOff + TB376FC_XHCI_RT_IMAN(0U)) { *out = hw->iman; return 0; }
    *out = 0U;
    return 0;
}

int simXhciWrite32(void *raw, uint64_t pa, uint32_t val) {
    SimXhciHw *hw = static_cast<SimXhciHw *>(raw);
    REQUIRE(!tb376fc_usb_otg_is_forbidden_pa(pa, 4ULL));
    REQUIRE(pa >= TB376FC_OTG_DWC3_BASE_PA && pa + 4ULL <= TB376FC_OTG_DWC3_BASE_PA + TB376FC_OTG_DWC3_WINDOW_SIZE);
    hw->totalWrites += 1U;
    const uint32_t off = static_cast<uint32_t>(pa - TB376FC_OTG_DWC3_BASE_PA);

    if (off == TB376FC_OTG_DWC3_DCTL) {
        hw->dctl = val;
        if ((val & TB376FC_OTG_DWC3_DCTL_RUN_STOP) == 0U) {
            hw->dsts |= TB376FC_OTG_DWC3_DSTS_DEVCTRLHLT;
        }
        return 0;
    }
    if (off == TB376FC_OTG_DWC3_GUSB2PHYCFG0)  { hw->gusb2phycfg0 = val; return 0; }
    if (off == TB376FC_OTG_DWC3_GUSB3PIPECTL0) { hw->gusb3pipectl0 = val; return 0; }
    if (off == TB376FC_OTG_DWC3_GCTL) {
        if ((val & TB376FC_OTG_DWC3_GCTL_CORESOFTRST) != 0U) hw->coreResetWrites += 1U;
        hw->gctl = val;
        const uint32_t dir = (val & TB376FC_OTG_DWC3_GCTL_PRTCAP_MASK) >> TB376FC_OTG_DWC3_GCTL_PRTCAP_SHIFT;
        if (dir == TB376FC_OTG_DWC3_PRTCAP_HOST) hw->gsts = TB376FC_OTG_DWC3_CURMOD_HOST;
        else if (dir == TB376FC_OTG_DWC3_PRTCAP_DEVICE) hw->gsts = TB376FC_OTG_DWC3_CURMOD_DEVICE;
        return 0;
    }

    const uint32_t op = hw->capLen;
    if (off == op + TB376FC_XHCI_OP_USBCMD) {
        if ((val & TB376FC_XHCI_CMD_HCRST) != 0U) {
            hw->usbcmd = 0U;
            hw->usbsts = TB376FC_XHCI_STS_HCH;
            hw->cmdDeqIdx = 0U; hw->cmdCycle = 1U;
            hw->evtEnqIdx = 0U; hw->evtCycle = 1U;
        } else {
            hw->usbcmd = val;
            if ((val & TB376FC_XHCI_CMD_RS) != 0U) hw->usbsts &= ~TB376FC_XHCI_STS_HCH;
            else hw->usbsts |= TB376FC_XHCI_STS_HCH;
        }
        return 0;
    }
    if (off == op + TB376FC_XHCI_OP_CONFIG)    { hw->configReg = val; return 0; }
    if (off == op + TB376FC_XHCI_OP_DCBAAP_LO) { hw->dcbaap = (hw->dcbaap & UINT64_C(0xffffffff00000000)) | val; return 0; }
    if (off == op + TB376FC_XHCI_OP_DCBAAP_HI) { hw->dcbaap = (hw->dcbaap & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
    if (off == op + TB376FC_XHCI_OP_CRCR_LO)   { hw->crcr = (hw->crcr & UINT64_C(0xffffffff00000000)) | val; hw->cmdDeqIdx = 0U; hw->cmdCycle = static_cast<uint8_t>(val & 1U); return 0; }
    if (off == op + TB376FC_XHCI_OP_CRCR_HI)   { hw->crcr = (hw->crcr & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }

    for (uint32_t p = 0U; p < hw->maxPorts; ++p) {
        if (off == op + TB376FC_XHCI_OP_PORTSC(p)) {
            REQUIRE((val & TB376FC_XHCI_PORTSC_PED) == 0U); // Driver must never accidentally clear PED!
            hw->portsc[p] &= ~(val & TB376FC_XHCI_PORTSC_W1C_MASK);
            if ((val & TB376FC_XHCI_PORTSC_PR) != 0U && hw->ports[p].attached) {
                hw->portsc[p] |= TB376FC_XHCI_PORTSC_PED | TB376FC_XHCI_PORTSC_PRC;
                hw->portsc[p] &= ~TB376FC_XHCI_PORTSC_SPEED_MASK;
                hw->portsc[p] |= (static_cast<uint32_t>(hw->ports[p].speed) << TB376FC_XHCI_PORTSC_SPEED_SHIFT);
            }
            return 0;
        }
    }

    const uint32_t rt = hw->rtsOff;
    if (off == rt + TB376FC_XHCI_RT_IMAN(0U))      { hw->iman = (hw->iman & ~(val & TB376FC_XHCI_IMAN_IP)) | (val & TB376FC_XHCI_IMAN_IE); return 0; }
    if (off == rt + TB376FC_XHCI_RT_ERSTSZ(0U))    { hw->erstsz = val; return 0; }
    if (off == rt + TB376FC_XHCI_RT_ERSTBA_LO(0U)) { hw->erstba = (hw->erstba & UINT64_C(0xffffffff00000000)) | val; return 0; }
    if (off == rt + TB376FC_XHCI_RT_ERSTBA_HI(0U)) { hw->erstba = (hw->erstba & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }
    if (off == rt + TB376FC_XHCI_RT_ERDP_LO(0U))   { hw->erdp = (hw->erdp & UINT64_C(0xffffffff00000000)) | val; return 0; }
    if (off == rt + TB376FC_XHCI_RT_ERDP_HI(0U))   { hw->erdp = (hw->erdp & UINT64_C(0xffffffff)) | (static_cast<uint64_t>(val) << 32U); return 0; }

    if (off == hw->dbOff && val == 0U) {
        hw->processCommandRing();
        return 0;
    }
    if (off > hw->dbOff && off < hw->dbOff + 36U && ((off - hw->dbOff) & 3U) == 0U) {
        const uint8_t sid = static_cast<uint8_t>((off - hw->dbOff) / 4U);
        hw->processEpDoorbell(sid, static_cast<uint8_t>(val & 0xffU));
        return 0;
    }
    return 0;
}

void setupSimulatedPeripherals(SimXhciHw &hw) {
    // Port 0: USB HID Boot Keyboard (Full-Speed, VID=0x046d PID=0xc31c)
    {
        SimUsbDevice &d = hw.ports[0];
        d.attached = true;
        d.speed = TB376FC_XHCI_SPEED_FS;
        const uint8_t dd[18] = {18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x6d, 0x04, 0x1c, 0xc3, 0x00, 0x01, 1, 2, 0, 1};
        std::memcpy(d.devDesc, dd, 18);
        d.cfgDesc = {
            9, 2, 34, 0, 1, 1, 0, 0xa0, 50,
            9, 4, 0, 0, 1, 0x03, 0x01, 0x01, 0,       // HID Boot Keyboard
            9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0,   // HID descriptor (63B report)
            7, 5, 0x81, 0x03, 8, 0, 10                // EP 0x81 Interrupt IN MPS=8
        };
        d.hidReport = {0x02U, 0x00U, 0x04U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U}; // Left Shift + 'A'
        hw.portsc[0] = TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP | TB376FC_XHCI_PORTSC_CSC;
    }
    // Port 1: USB HID Boot Mouse (Low-Speed, VID=0x046d PID=0xc077)
    {
        SimUsbDevice &d = hw.ports[1];
        d.attached = true;
        d.speed = TB376FC_XHCI_SPEED_LS;
        const uint8_t dd[18] = {18, 1, 0x00, 0x02, 0, 0, 0, 8, 0x6d, 0x04, 0x77, 0xc0, 0x00, 0x01, 1, 2, 0, 1};
        std::memcpy(d.devDesc, dd, 18);
        d.cfgDesc = {
            9, 2, 34, 0, 1, 1, 0, 0xa0, 50,
            9, 4, 0, 0, 1, 0x03, 0x01, 0x02, 0,       // HID Boot Mouse
            9, 0x21, 0x11, 0x01, 0, 1, 0x22, 52, 0,
            7, 5, 0x81, 0x03, 4, 0, 10                // EP 0x81 Interrupt IN MPS=4
        };
        d.hidReport = {0x01U, 12U, static_cast<uint8_t>(-5), 0x00U}; // Left click, dx=+12, dy=-5
        hw.portsc[1] = TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP | TB376FC_XHCI_PORTSC_CSC;
    }
    // Port 2: USB3 SuperSpeed Mass Storage BOT Flash Drive (VID=0x0781 PID=0x5583)
    {
        SimUsbDevice &d = hw.ports[2];
        d.attached = true;
        d.isMsc = true;
        d.speed = TB376FC_XHCI_SPEED_SS;
        const uint8_t dd[18] = {18, 1, 0x00, 0x03, 0, 0, 0, 9, 0x81, 0x07, 0x83, 0x55, 0x00, 0x01, 1, 2, 3, 1};
        std::memcpy(d.devDesc, dd, 18);
        d.cfgDesc = {
            9, 2, 32, 0, 1, 1, 0, 0x80, 100,
            9, 4, 0, 0, 2, 0x08, 0x06, 0x50, 0,       // MSC SCSI BOT
            7, 5, 0x81, 0x02, 0x00, 0x04, 0,          // EP 0x81 Bulk IN MPS=1024
            7, 5, 0x02, 0x02, 0x00, 0x04, 0           // EP 0x02 Bulk OUT MPS=1024
        };
        hw.portsc[2] = TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PED | TB376FC_XHCI_PORTSC_PP |
                       (TB376FC_XHCI_SPEED_SS << TB376FC_XHCI_PORTSC_SPEED_SHIFT);
    }
}

void runFullXhciHostScenario(bool useCsz64) {
    SimXhciHw hw;
    hw.csz64 = useCsz64;
    std::vector<uint8_t> arena(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
    hw.dmaVirt = arena.data();
    hw.dmaPhys = 0x84000000ULL;
    hw.dmaSize = TB376FC_XHCI_DMA_ARENA_BYTES;
    setupSimulatedPeripherals(hw);

    Tb376fcOtgMmioOps ops = {&hw, simXhciRead32, simXhciWrite32, nullptr, nullptr, nullptr};
    Tb376fcOtgDmaArena dma = {hw.dmaVirt, hw.dmaPhys, hw.dmaSize};

    Tb376fcOtgBootConfig cfg = {false, false, true, false, 1000U};
    Tb376fcOtgController ctrl;
    tb376fc_usb_otg_controller_init(&ctrl, &cfg);

    Tb376fcOtgSpmiSnapshot rdSnap;
    std::memset(&rdSnap, 0, sizeof(rdSnap));
    rdSnap.valid = true; rdSnap.attached = true;
    rdSnap.polarity = TB376FC_OTG_CC_CC1; rdSnap.role = TB376FC_OTG_ROLE_SOURCE_DFP;

    Tb376fcOtgDwc3RoSnapshot dwc3Snap;
    REQUIRE(tb376fc_usb_otg_dwc3_probe_ro(&ops, &dwc3Snap) == TB376FC_OTG_OK);
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &rdSnap, nullptr, &dwc3Snap);
    REQUIRE(!ctrl.deviceModeLocked && ctrl.hostSwapAuthorized);

    // 1. Bring up DWC3 Host + xHCI
    REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &ops, &dma) == TB376FC_OTG_OK);
    REQUIRE(ctrl.hostActive && hw.gsts == TB376FC_OTG_DWC3_CURMOD_HOST && hw.coreResetWrites == 0U);
    REQUIRE(ctrl.hciVersion == 0x0110U && ctrl.ctxSize == (useCsz64 ? 64U : 32U));
    REQUIRE(tb376fc_usb_otg_xhci_noop(&ctrl, &ops) == TB376FC_OTG_OK);

    // 2. Enumerate all 3 attached devices (HID Keyboard, HID Mouse, MSC BOT Flash Drive)
    REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_OK);
    REQUIRE(ctrl.enumDeviceCount == 3U && tb376fc_usb_otg_enum_devices == 3U);

    // 2a. Verify HID Boot Keyboard
    REQUIRE(ctrl.devices[0].kind == TB376FC_OTG_DEV_KIND_HID_KBD);
    REQUIRE(ctrl.devices[0].vendorId == 0x046dU && ctrl.devices[0].productId == 0xc31cU);
    REQUIRE(ctrl.devices[0].hidIntInEp == 0x81U && hw.ports[0].bootProtoSet);
    uint8_t kbdRpt[8] = {}; uint32_t rptLen = 0U;
    REQUIRE(tb376fc_usb_otg_xhci_read_hid_boot_report(&ctrl, &ops, 0U, kbdRpt, sizeof(kbdRpt), &rptLen) == TB376FC_OTG_OK);
    REQUIRE(rptLen == 8U && kbdRpt[0] == 0x02U && kbdRpt[2] == 0x04U);

    // 2b. Verify HID Boot Mouse
    REQUIRE(ctrl.devices[1].kind == TB376FC_OTG_DEV_KIND_HID_MOUSE);
    REQUIRE(ctrl.devices[1].vendorId == 0x046dU && ctrl.devices[1].productId == 0xc077U);
    uint8_t mouseRpt[4] = {};
    REQUIRE(tb376fc_usb_otg_xhci_read_hid_boot_report(&ctrl, &ops, 1U, mouseRpt, sizeof(mouseRpt), &rptLen) == TB376FC_OTG_OK);
    REQUIRE(rptLen == 4U && mouseRpt[0] == 0x01U && mouseRpt[1] == 12U && static_cast<int8_t>(mouseRpt[2]) == -5);

    // 2c. Verify SuperSpeed MSC BOT Flash Drive (INQUIRY + READ_CAPACITY_10)
    REQUIRE(ctrl.devices[2].kind == TB376FC_OTG_DEV_KIND_MSC_BOT && ctrl.devices[2].speed == TB376FC_XHCI_SPEED_SS);
    REQUIRE(ctrl.devices[2].vendorId == 0x0781U && ctrl.devices[2].productId == 0x5583U);
    REQUIRE(ctrl.devices[2].mscBulkInEp == 0x81U && ctrl.devices[2].mscBulkOutEp == 0x02U);
    Tb376fcOtgMscInfo msc;
    REQUIRE(tb376fc_usb_otg_xhci_msc_probe_bot(&ctrl, &ops, 2U, &msc) == TB376FC_OTG_OK);
    REQUIRE(msc.removable && std::strncmp(msc.vendor, "SanDisk", 7) == 0 && std::strncmp(msc.product, "Ultra", 5) == 0);
    REQUIRE(msc.lastLba == 62530623U && msc.blockSize == 512U && msc.cswStatus == 0U && msc.cswResidue == 0U);

    // 3. Clean Host -> Device Teardown on Detach
    REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &ops) == TB376FC_OTG_OK);
    REQUIRE(!ctrl.hostActive && ctrl.deviceModeLocked && ctrl.enumDeviceCount == 0U);
    REQUIRE(hw.gsts == TB376FC_OTG_DWC3_CURMOD_DEVICE && (hw.usbsts & TB376FC_XHCI_STS_HCH) != 0U);
    REQUIRE(hw.gusb2phycfg0 == TB376FC_OTG_DWC3_GUSB2PHY_SUSPHY);
    REQUIRE(hw.gusb3pipectl0 == TB376FC_OTG_DWC3_GUSB3PIPE_SUSPHY);
    REQUIRE(tb376fc_usb_otg_host_active == 0U && tb376fc_usb_otg_device_locked == 1U);
}

void testXhciHostAndMalformedDescs() {
    runFullXhciHostScenario(false); // 32B context mode (CSZ=0)
    runFullXhciHostScenario(true);  // 64B context mode (CSZ=1)

    // Malformed / truncated config descriptor safety check
    Tb376fcOtgUsbDevice dev;
    std::memset(&dev, 0, sizeof(dev));
    const uint8_t badCfg[4] = {4, 2, 4, 0};
    REQUIRE(tb376fc_usb_otg_parse_config_desc(badCfg, sizeof(badCfg), &dev) == TB376FC_OTG_ERR_ARG);
    const uint8_t zeroLenLoop[12] = {9, 2, 12, 0, 1, 1, 0, 0x80, 50, 0, 4, 0};
    REQUIRE(tb376fc_usb_otg_parse_config_desc(zeroLenLoop, sizeof(zeroLenLoop), &dev) == TB376FC_OTG_OK);
    std::printf("[PASS] Test 5: Full DWC3 DRD + xHCI Host (CSZ=32/64, HID Kbd/Mouse, MSC BOT, Clean Teardown)\n");
}

void testMscBlockSizeAndDualMouseCompositeGuards() {
    // 1. Supported MSC sector sizes strictly match msc_read10/msc_write10 & BOT max chunk
    REQUIRE(!tb376fc_usb_otg_msc_block_size_supported(0U));
    REQUIRE(!tb376fc_usb_otg_msc_block_size_supported(256U));
    REQUIRE(tb376fc_usb_otg_msc_block_size_supported(512U));
    REQUIRE(tb376fc_usb_otg_msc_block_size_supported(1024U));
    REQUIRE(tb376fc_usb_otg_msc_block_size_supported(2048U));
    REQUIRE(!tb376fc_usb_otg_msc_block_size_supported(2352U));
    REQUIRE(tb376fc_usb_otg_msc_block_size_supported(4096U));
    REQUIRE(!tb376fc_usb_otg_msc_block_size_supported(8192U));
    REQUIRE(!tb376fc_usb_otg_msc_block_size_supported(16384U));
    REQUIRE(!tb376fc_usb_otg_msc_block_size_supported(32768U));

    // Standard Mouse HID Report Descriptor (Usage Page 0x01, Usage 0x02 Mouse, 3 buttons + 8b X/Y/Wheel)
    const std::vector<uint8_t> kMouseReportDesc = {
        0x05U, 0x01U, 0x09U, 0x02U, 0xA1U, 0x01U, 0x09U, 0x01U, 0xA1U, 0x00U,
        0x05U, 0x09U, 0x19U, 0x01U, 0x29U, 0x03U, 0x15U, 0x00U, 0x25U, 0x01U,
        0x95U, 0x03U, 0x75U, 0x01U, 0x81U, 0x02U, 0x95U, 0x01U, 0x75U, 0x05U, 0x81U, 0x01U,
        0x05U, 0x01U, 0x09U, 0x30U, 0x09U, 0x31U, 0x09U, 0x38U, 0x15U, 0x81U, 0x25U, 0x7FU,
        0x75U, 0x08U, 0x95U, 0x03U, 0x81U, 0x06U, 0xC0U, 0xC0U
    };

    SimXhciHw hw;
    std::vector<uint8_t> arena(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
    hw.dmaVirt = arena.data();
    hw.dmaPhys = 0x84000000ULL;
    hw.dmaSize = TB376FC_XHCI_DMA_ARENA_BYTES;

    // Port 0: Composite Gaming Mouse (IF0 = Boot Mouse, IF1 = Non-Boot HID also exposing a Mouse collection!)
    {
        SimUsbDevice &d = hw.ports[0];
        d.attached = true;
        d.speed = TB376FC_XHCI_SPEED_FS;
        const uint8_t dd[18] = {18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x32, 0x15, 0x84, 0x00, 0x00, 0x01, 1, 2, 0, 1};
        std::memcpy(d.devDesc, dd, 18);
        const uint8_t rdLen = static_cast<uint8_t>(kMouseReportDesc.size());
        d.cfgDesc = {
            9, 2, 59, 0, 2, 1, 0, 0xa0, 50,
            9, 4, 0, 0, 1, 0x03, 0x01, 0x02, 0,          // IF0: HID Boot Mouse
            9, 0x21, 0x11, 0x01, 0, 1, 0x22, rdLen, 0,
            7, 5, 0x81, 0x03, 8, 0, 1,
            9, 4, 1, 0, 1, 0x03, 0x00, 0x00, 0,          // IF1: Non-Boot HID with duplicate Mouse descriptor
            9, 0x21, 0x11, 0x01, 0, 1, 0x22, rdLen, 0,
            7, 5, 0x82, 0x03, 8, 0, 1
        };
        d.hidReportDescIf0 = kMouseReportDesc;
        d.hidReportDescIf1 = kMouseReportDesc;
        hw.portsc[0] = TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP | TB376FC_XHCI_PORTSC_CSC;
    }

    // Port 1: Positive control — Composite Keyboard + Mouse dongle (IF0 = Boot Kbd, IF1 = Non-Boot Mouse)
    {
        SimUsbDevice &d = hw.ports[1];
        d.attached = true;
        d.speed = TB376FC_XHCI_SPEED_FS;
        const uint8_t dd[18] = {18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x6d, 0x04, 0x2b, 0xc5, 0x00, 0x01, 1, 2, 0, 1};
        std::memcpy(d.devDesc, dd, 18);
        const uint8_t rdLen = static_cast<uint8_t>(kMouseReportDesc.size());
        d.cfgDesc = {
            9, 2, 59, 0, 2, 1, 0, 0xa0, 50,
            9, 4, 0, 0, 1, 0x03, 0x01, 0x01, 0,          // IF0: HID Boot Keyboard
            9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0,
            7, 5, 0x81, 0x03, 8, 0, 4,
            9, 4, 1, 0, 1, 0x03, 0x00, 0x00, 0,          // IF1: Non-Boot HID Mouse
            9, 0x21, 0x11, 0x01, 0, 1, 0x22, rdLen, 0,
            7, 5, 0x82, 0x03, 8, 0, 4
        };
        d.hidReportDescIf1 = kMouseReportDesc;
        hw.portsc[1] = TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP | TB376FC_XHCI_PORTSC_CSC;
    }

    // Port 2: MSC BOT Flash Drive (varying reported blockSize in READ_CAPACITY_10)
    {
        SimUsbDevice &d = hw.ports[2];
        d.attached = true;
        d.isMsc = true;
        d.mscBlockSize = 32768U; // > TB376FC_USB_MSC_BOT_MAX_CHUNK (16384): must be rejected!
        d.speed = TB376FC_XHCI_SPEED_SS;
        const uint8_t dd[18] = {18, 1, 0x00, 0x03, 0, 0, 0, 9, 0x81, 0x07, 0x83, 0x55, 0x00, 0x01, 1, 2, 3, 1};
        std::memcpy(d.devDesc, dd, 18);
        d.cfgDesc = {
            9, 2, 32, 0, 1, 1, 0, 0x80, 100,
            9, 4, 0, 0, 2, 0x08, 0x06, 0x50, 0,
            7, 5, 0x81, 0x02, 0x00, 0x04, 0,
            7, 5, 0x02, 0x02, 0x00, 0x04, 0
        };
        hw.portsc[2] = TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PED | TB376FC_XHCI_PORTSC_PP |
                       (TB376FC_XHCI_SPEED_SS << TB376FC_XHCI_PORTSC_SPEED_SHIFT);
    }

    Tb376fcOtgMmioOps ops = {&hw, simXhciRead32, simXhciWrite32, nullptr, nullptr, nullptr};
    Tb376fcOtgDmaArena dma = {hw.dmaVirt, hw.dmaPhys, hw.dmaSize};
    Tb376fcOtgBootConfig cfg = {false, false, true, false, 1000U};
    Tb376fcOtgController ctrl;
    tb376fc_usb_otg_controller_init(&ctrl, &cfg);

    Tb376fcOtgSpmiSnapshot rdSnap;
    std::memset(&rdSnap, 0, sizeof(rdSnap));
    rdSnap.valid = true; rdSnap.attached = true;
    rdSnap.polarity = TB376FC_OTG_CC_CC1; rdSnap.role = TB376FC_OTG_ROLE_SOURCE_DFP;
    Tb376fcOtgDwc3RoSnapshot dwc3Snap;
    REQUIRE(tb376fc_usb_otg_dwc3_probe_ro(&ops, &dwc3Snap) == TB376FC_OTG_OK);
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &rdSnap, nullptr, &dwc3Snap);
    REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &ops, &dma) == TB376FC_OTG_OK);
    REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &ops) == TB376FC_OTG_OK);
    REQUIRE(ctrl.enumDeviceCount == 3U);

    // 2. Dual-mouse composite gaming mouse MUST prune duplicate hid2 mouse endpoint!
    REQUIRE(ctrl.devices[0].kind == TB376FC_OTG_DEV_KIND_HID_MOUSE);
    REQUIRE(ctrl.devices[0].hidIntInEp == 0x81U);
    REQUIRE(ctrl.devices[0].hid2Kind == TB376FC_OTG_DEV_KIND_UNKNOWN);
    REQUIRE(ctrl.devices[0].hid2IntInEp == 0U);
    REQUIRE(!ctrl.devices[0].hid2MouseLayout.valid);

    // 3. Keyboard + Non-Boot Mouse dongle MUST still promote hid2 to HID_MOUSE!
    REQUIRE(ctrl.devices[1].kind == TB376FC_OTG_DEV_KIND_HID_KBD);
    REQUIRE(ctrl.devices[1].hid2Kind == TB376FC_OTG_DEV_KIND_HID_MOUSE);
    REQUIRE(ctrl.devices[1].hid2IntInEp == 0x82U);
    REQUIRE(ctrl.devices[1].hid2MouseLayout.valid);

    // 4. MSC probe rejects unsupported block sizes (32768, 2352, 0) and accepts 4096
    Tb376fcOtgMscInfo msc;
    REQUIRE(tb376fc_usb_otg_xhci_msc_probe_bot(&ctrl, &ops, 2U, &msc) == TB376FC_OTG_ERR_PROTO);
    hw.ports[2].mscBlockSize = 2352U;
    REQUIRE(tb376fc_usb_otg_xhci_msc_probe_bot(&ctrl, &ops, 2U, &msc) == TB376FC_OTG_ERR_PROTO);
    hw.ports[2].mscBlockSize = 0U;
    REQUIRE(tb376fc_usb_otg_xhci_msc_probe_bot(&ctrl, &ops, 2U, &msc) == TB376FC_OTG_ERR_PROTO);
    hw.ports[2].mscBlockSize = 4096U;
    REQUIRE(tb376fc_usb_otg_xhci_msc_probe_bot(&ctrl, &ops, 2U, &msc) == TB376FC_OTG_OK);
    REQUIRE(msc.blockSize == 4096U);

    REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &ops) == TB376FC_OTG_OK);
    std::printf("[PASS] Test 6: MSC blockSize validation & dual-mouse composite hid2 pruning guards\n");
}

void testXhciScratchpadCacheFlush() {
    struct FlushSpan {
        uint64_t pa;
        size_t bytes;
        bool beforeDcbaap;
    };
    struct FlushCtx {
        SimXhciHw hw;
        std::vector<FlushSpan> flushes;
    };

    auto trackRead32 = [](void *raw, uint64_t pa, uint32_t *outVal) -> int {
        return simXhciRead32(&static_cast<FlushCtx *>(raw)->hw, pa, outVal);
    };
    auto trackWrite32 = [](void *raw, uint64_t pa, uint32_t val) -> int {
        return simXhciWrite32(&static_cast<FlushCtx *>(raw)->hw, pa, val);
    };
    auto trackFlush = [](void *raw, void * /*va*/, uint64_t pa, size_t bytes) {
        auto *fc = static_cast<FlushCtx *>(raw);
        fc->flushes.push_back({pa, bytes, fc->hw.dcbaap == 0ULL});
    };

    for (uint32_t spCount : {2U, 4U}) {
        FlushCtx fc;
        fc.hw.maxScratchpads = spCount;
        std::vector<uint8_t> arena(TB376FC_XHCI_DMA_ARENA_BYTES, 0x5AU);
        fc.hw.dmaVirt = arena.data();
        fc.hw.dmaPhys = 0x84000000ULL;
        fc.hw.dmaSize = TB376FC_XHCI_DMA_ARENA_BYTES;

        Tb376fcOtgMmioOps ops = {&fc, trackRead32, trackWrite32, nullptr, nullptr, trackFlush};
        Tb376fcOtgDmaArena dma = {fc.hw.dmaVirt, fc.hw.dmaPhys, fc.hw.dmaSize};
        Tb376fcOtgBootConfig cfg = {false, false, true, false, 1000U};
        Tb376fcOtgController ctrl;
        tb376fc_usb_otg_controller_init(&ctrl, &cfg);

        Tb376fcOtgSpmiSnapshot rdSnap;
        std::memset(&rdSnap, 0, sizeof(rdSnap));
        rdSnap.valid = true; rdSnap.attached = true;
        rdSnap.polarity = TB376FC_OTG_CC_CC1; rdSnap.role = TB376FC_OTG_ROLE_SOURCE_DFP;
        Tb376fcOtgDwc3RoSnapshot dwc3Snap;
        REQUIRE(tb376fc_usb_otg_dwc3_probe_ro(&ops, &dwc3Snap) == TB376FC_OTG_OK);
        tb376fc_usb_otg_eval_drd_policy(&ctrl, &rdSnap, nullptr, &dwc3Snap);
        REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &ops, &dma) == TB376FC_OTG_OK);

        const uint64_t spBase = dma.physBase + 0xc000ULL;
        const size_t spBytes = static_cast<size_t>(spCount) * 4096U;
        bool flushedScratchBeforeDcbaap = false;
        for (const auto &fl : fc.flushes) {
            if (fl.beforeDcbaap && fl.pa <= spBase && (fl.pa + fl.bytes) >= (spBase + spBytes)) {
                flushedScratchBeforeDcbaap = true;
                break;
            }
        }
        REQUIRE(flushedScratchBeforeDcbaap);
        REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &ops) == TB376FC_OTG_OK);
    }
    std::printf("[PASS] Test 7: xHCI scratchpad DMA pages cache-flushed before DCBAAP\n");
}

void testMscPerChunkLockAndSurpriseUnplug() {
    SimXhciHw hw;
    std::vector<uint8_t> arena(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
    hw.dmaVirt = arena.data();
    hw.dmaPhys = 0x84000000ULL;
    hw.dmaSize = TB376FC_XHCI_DMA_ARENA_BYTES;
    setupSimulatedPeripherals(hw);
    hw.ports[2].mscStorage.assign(128U * 1024U, 0U); // 128 KiB (256 x 512B sectors)

    Tb376fcOtgMmioOps mmioOps = {&hw, simXhciRead32, simXhciWrite32, nullptr, nullptr, nullptr};
    Tb376fcOtgDmaArena dma = {hw.dmaVirt, hw.dmaPhys, hw.dmaSize};
    Tb376fcOtgBootConfig cfg = {false, false, true, false, 1000U};
    Tb376fcOtgController ctrl;
    tb376fc_usb_otg_controller_init(&ctrl, &cfg);
    tb376fc_usb_otg_set_msc_readonly(&ctrl, false);

    Tb376fcOtgSpmiSnapshot rdSnap;
    std::memset(&rdSnap, 0, sizeof(rdSnap));
    rdSnap.valid = true; rdSnap.attached = true;
    rdSnap.polarity = TB376FC_OTG_CC_CC1; rdSnap.role = TB376FC_OTG_ROLE_SOURCE_DFP;
    Tb376fcOtgDwc3RoSnapshot dwc3Snap;
    REQUIRE(tb376fc_usb_otg_dwc3_probe_ro(&mmioOps, &dwc3Snap) == TB376FC_OTG_OK);
    tb376fc_usb_otg_eval_drd_policy(&ctrl, &rdSnap, nullptr, &dwc3Snap);
    REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &mmioOps, &dma) == TB376FC_OTG_OK);
    REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &mmioOps) == TB376FC_OTG_OK);
    REQUIRE(ctrl.devices[2].kind == TB376FC_OTG_DEV_KIND_MSC_BOT);
    const uint8_t mscSlotId = ctrl.devices[2].slotId;

    struct ChunkHarness {
        Tb376fcOtgController *ctrl = nullptr;
        Tb376fcOtgMmioOps mmioOps = {};
        uint32_t devIndex = 2U;
        uint8_t expectedSlotId = 0U;
        bool online = true;
        uint32_t activeHidCount = 1U;
        bool lockHeld = false;
        uint32_t lockCount = 0U;
        uint32_t unlockCount = 0U;
        uint32_t interleavedHidPolls = 0U;
        uint32_t unplugAfterUnlock = 0U;
        uint32_t dropHostAfterUnlock = 0U;
        uint32_t swapSlotAfterUnlock = 0U;
        std::vector<uint8_t> clientBuf;

        static void lockFn(void *raw) {
            auto *h = static_cast<ChunkHarness *>(raw);
            REQUIRE(!h->lockHeld);
            h->lockHeld = true;
            h->lockCount += 1U;
        }
        static void unlockFn(void *raw) {
            auto *h = static_cast<ChunkHarness *>(raw);
            REQUIRE(h->lockHeld);
            h->lockHeld = false;
            h->unlockCount += 1U;
            if (h->unplugAfterUnlock > 0U && h->unlockCount == h->unplugAfterUnlock) {
                h->online = false;
            }
            if (h->dropHostAfterUnlock > 0U && h->unlockCount == h->dropHostAfterUnlock) {
                h->ctrl->hostActive = false;
            }
            if (h->swapSlotAfterUnlock > 0U && h->unlockCount == h->swapSlotAfterUnlock) {
                h->ctrl->devices[h->devIndex].slotId = static_cast<uint8_t>(h->expectedSlotId + 1U);
            }
        }
        static bool validateLockedFn(
            void *raw,
            Tb376fcOtgController **outCtrl,
            Tb376fcOtgMmioOps *outOps,
            uint32_t *outHidCount) {
            auto *h = static_cast<ChunkHarness *>(raw);
            REQUIRE(h->lockHeld);
            if (!h->online || !h->ctrl->hostActive ||
                h->devIndex >= TB376FC_XHCI_MAX_SLOTS ||
                !h->ctrl->devices[h->devIndex].valid ||
                h->ctrl->devices[h->devIndex].slotId != h->expectedSlotId) {
                return false;
            }
            *outCtrl = h->ctrl;
            *outOps = h->mmioOps;
            *outHidCount = h->activeHidCount;
            return true;
        }
        static size_t readClientFn(void *raw, uint64_t off, void *dst, size_t len) {
            auto *h = static_cast<ChunkHarness *>(raw);
            REQUIRE(!h->lockHeld); // Client buffer copy runs OUTSIDE gOtgLock!
            if (off + len > h->clientBuf.size()) return 0U;
            std::memcpy(dst, h->clientBuf.data() + off, len);
            return len;
        }
        static size_t writeClientFn(void *raw, uint64_t off, const void *src, size_t len) {
            auto *h = static_cast<ChunkHarness *>(raw);
            REQUIRE(!h->lockHeld); // Client buffer copy runs OUTSIDE gOtgLock!
            if (off + len > h->clientBuf.size()) return 0U;
            std::memcpy(h->clientBuf.data() + off, src, len);
            return len;
        }
        static void yieldForHidFn(void *raw) {
            auto *h = static_cast<ChunkHarness *>(raw);
            REQUIRE(!h->lockHeld); // Must yield with gOtgLock unlocked so HID mouse/kbd never freeze!
            // Simulate otgHidPollThread acquiring gOtgLock and polling the hub mouse between MSC chunks
            if (h->ctrl->hostActive) {
                uint8_t rpt[4] = {};
                uint32_t rptLen = 0U;
                h->lockHeld = true;
                REQUIRE(tb376fc_usb_otg_xhci_read_hid_boot_report(
                            h->ctrl, &h->mmioOps, 1U, rpt, sizeof(rpt), &rptLen) == TB376FC_OTG_OK);
                h->lockHeld = false;
                REQUIRE(rptLen == 4U && rpt[0] == 0x01U);
                h->interleavedHidPolls += 1U;
            }
        }
    };

    std::vector<uint8_t> bounce(TB376FC_USB_MSC_BOT_MAX_CHUNK, 0U);
    ChunkHarness h;
    h.ctrl = &ctrl;
    h.mmioOps = mmioOps;
    h.devIndex = 2U;
    h.expectedSlotId = mscSlotId;

    Tb376fcOtgMscChunkedOps ops = {
        &h,
        &ChunkHarness::lockFn,
        &ChunkHarness::unlockFn,
        &ChunkHarness::validateLockedFn,
        &ChunkHarness::readClientFn,
        &ChunkHarness::writeClientFn,
        &ChunkHarness::yieldForHidFn
    };

    const uint32_t kTotalBytes = 64U * 1024U;
    const uint32_t kExpectedChunks = kTotalBytes / TB376FC_USB_MSC_BOT_MAX_CHUNK;

    // 1. 64 KiB WRITE(10) = kExpectedChunks BOT chunks with active HID: unlocks per chunk & yields between chunks
    h.clientBuf.resize(kTotalBytes);
    for (size_t i = 0; i < h.clientBuf.size(); ++i) {
        h.clientBuf[i] = static_cast<uint8_t>((i * 131U + 17U) & 0xffU);
    }
    Tb376fcOtgMscChunkedResult res;
    REQUIRE(tb376fc_usb_otg_msc_chunked_rw(
                &ops, 2U, true, 16ULL, 128ULL, 512U, bounce.data(), bounce.size(), &res) == TB376FC_OTG_OK);
    REQUIRE(!h.lockHeld && h.lockCount == kExpectedChunks && h.unlockCount == kExpectedChunks);
    REQUIRE(res.doneBytes == kTotalBytes && res.chunksExecuted == kExpectedChunks && res.lockAcquires == kExpectedChunks);
    REQUIRE(res.hidYields == kExpectedChunks - 1U && h.interleavedHidPolls == kExpectedChunks - 1U && !res.precheckFailed);

    // 2. 64 KiB READ(10) with activeHidCount == 0: unlocks per chunk, 0 HID yields, exact data match
    std::vector<uint8_t> expected = h.clientBuf;
    h.clientBuf.assign(kTotalBytes, 0U);
    h.activeHidCount = 0U;
    h.lockCount = 0U;
    h.unlockCount = 0U;
    h.interleavedHidPolls = 0U;
    REQUIRE(tb376fc_usb_otg_msc_chunked_rw(
                &ops, 2U, false, 16ULL, 128ULL, 512U, bounce.data(), bounce.size(), &res) == TB376FC_OTG_OK);
    REQUIRE(!h.lockHeld && h.lockCount == kExpectedChunks && h.unlockCount == kExpectedChunks);
    REQUIRE(res.doneBytes == kTotalBytes && res.chunksExecuted == kExpectedChunks && res.hidYields == 0U);
    REQUIRE(h.clientBuf == expected);

    // 3. Surprise-unplug (markOffline) after chunk 2: aborts cleanly on chunk 3 re-validation!
    h.clientBuf.assign(kTotalBytes, 0U);
    h.activeHidCount = 1U;
    h.lockCount = 0U;
    h.unlockCount = 0U;
    h.unplugAfterUnlock = 2U;
    REQUIRE(tb376fc_usb_otg_msc_chunked_rw(
                &ops, 2U, false, 16ULL, 128ULL, 512U, bounce.data(), bounce.size(), &res) == TB376FC_OTG_ERR_NOT_READY);
    REQUIRE(!h.lockHeld && h.lockCount == 3U && h.unlockCount == 3U);
    REQUIRE(!res.precheckFailed && res.chunksExecuted == 2U &&
            res.doneBytes == static_cast<uint64_t>(TB376FC_USB_MSC_BOT_MAX_CHUNK) * 2ULL);

    // 4. Pre-offline device (before chunk 0): sets precheckFailed=true, doneBytes=0, chunksExecuted=0
    h.unplugAfterUnlock = 0U;
    h.lockCount = 0U;
    h.unlockCount = 0U;
    REQUIRE(tb376fc_usb_otg_msc_chunked_rw(
                &ops, 2U, false, 16ULL, 128ULL, 512U, bounce.data(), bounce.size(), &res) == TB376FC_OTG_ERR_NOT_READY);
    REQUIRE(!h.lockHeld && res.precheckFailed && res.chunksExecuted == 0U && res.doneBytes == 0ULL);

    // 5. Mid-transfer slotId change (re-enumerated slot) aborts cleanly on next chunk!
    h.online = true;
    h.lockCount = 0U;
    h.unlockCount = 0U;
    h.swapSlotAfterUnlock = 1U;
    REQUIRE(tb376fc_usb_otg_msc_chunked_rw(
                &ops, 2U, false, 16ULL, 128ULL, 512U, bounce.data(), bounce.size(), &res) == TB376FC_OTG_ERR_NOT_READY);
    REQUIRE(!h.lockHeld && !res.precheckFailed && res.chunksExecuted == 1U &&
            res.doneBytes == static_cast<uint64_t>(TB376FC_USB_MSC_BOT_MAX_CHUNK));
    ctrl.devices[2].slotId = mscSlotId;
    h.swapSlotAfterUnlock = 0U;

    // 6. Mid-transfer hostActive=false (host exit) aborts cleanly on next chunk!
    h.lockCount = 0U;
    h.unlockCount = 0U;
    h.dropHostAfterUnlock = 1U;
    REQUIRE(tb376fc_usb_otg_msc_chunked_rw(
                &ops, 2U, false, 16ULL, 128ULL, 512U, bounce.data(), bounce.size(), &res) == TB376FC_OTG_ERR_NOT_READY);
    REQUIRE(!h.lockHeld && !res.precheckFailed && res.chunksExecuted == 1U &&
            res.doneBytes == static_cast<uint64_t>(TB376FC_USB_MSC_BOT_MAX_CHUNK));
    ctrl.hostActive = true;
    h.dropHostAfterUnlock = 0U;

    // 7. Read-only MSC rejects write cleanly with lock released
    tb376fc_usb_otg_set_msc_readonly(&ctrl, true);
    h.clientBuf = expected;
    REQUIRE(tb376fc_usb_otg_msc_chunked_rw(
                &ops, 2U, true, 16ULL, 32ULL, 512U, bounce.data(), bounce.size(), &res) == TB376FC_OTG_ERR_READONLY);
    REQUIRE(!h.lockHeld && res.doneBytes == 0ULL);

    REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &mmioOps) == TB376FC_OTG_OK);
    std::printf("[PASS] Test 8: MSC per-chunk lock/unlock, HID interleave yield & surprise-unplug abort\n");
}

void testS2IdleIndefiniteSleepPredicate() {
    // True 0 Hz indefinite S2Idle park: requires linked display sym, panel OFF,
    // no active host, no active HID poll, and no active external DP Alt-Mode!
    REQUIRE(tb376fc_usb_otg_should_sleep_indefinitely(true, false, false, false, false));
    REQUIRE(!tb376fc_usb_otg_should_sleep_indefinitely(false, false, false, false, false));
    REQUIRE(!tb376fc_usb_otg_should_sleep_indefinitely(true, true, false, false, false));
    REQUIRE(!tb376fc_usb_otg_should_sleep_indefinitely(true, false, true, false, false));
    REQUIRE(!tb376fc_usb_otg_should_sleep_indefinitely(true, false, true, true, false));
    REQUIRE(!tb376fc_usb_otg_should_sleep_indefinitely(true, false, false, true, false));
    REQUIRE(!tb376fc_usb_otg_should_sleep_indefinitely(true, false, false, false, true));
    std::printf("[PASS] Test 9: S2Idle 0 Hz indefinite park predicate\n");
}

// ============================================================================
// Test 10: Dock Split/TRB Halt Recovery, Mouse Burst Guard, Event Ring Drain,
//          UCSI Role-Swap PPM Handshake & MSC BOT Invalid-CSW Reset Recovery
// ============================================================================
struct SimStrictUcsiPpm {
    bool ready = true;
    uint16_t assignedLcid = 5U;
    std::vector<uint8_t> sentCmds;
    std::vector<std::vector<uint8_t>> rxQueue;
    bool injectUorError = false;

    static void pushPkt(std::vector<std::vector<uint8_t>> &q, uint32_t op, uint32_t cci, uint8_t cmd, uint32_t rc) {
        const size_t sz = (op == TB376FC_OTG_UCSI_OP_READ_BUF) ? 64U : 16U;
        std::vector<uint8_t> pkt(sz, 0U);
        putLe32(pkt.data() + 0U, TB376FC_OTG_GLINK_OWNER_UCSI);
        putLe32(pkt.data() + 4U, (op == TB376FC_OTG_UCSI_OP_NOTIFY_IND)
                                     ? TB376FC_OTG_GLINK_TYPE_NOTIFY
                                     : TB376FC_OTG_GLINK_TYPE_REQ_RESP);
        putLe32(pkt.data() + 8U, op);
        if (op == TB376FC_OTG_UCSI_OP_WRITE_BUF) {
            putLe32(pkt.data() + 12U, rc);
        } else if (op == TB376FC_OTG_UCSI_OP_NOTIFY_IND) {
            putLe32(pkt.data() + 12U, cci);
        } else {
            putLe16(pkt.data() + 12U, 0x0200U);
            putLe32(pkt.data() + 16U, cci);
            pkt[20] = cmd;
            putLe32(pkt.data() + 60U, rc);
        }
        q.push_back(pkt);
    }

    static bool isReady(void *raw) { return static_cast<SimStrictUcsiPpm *>(raw)->ready; }
    static int openFn(void *raw, const char *, uint32_t, uint16_t *outLcid) {
        *outLcid = static_cast<SimStrictUcsiPpm *>(raw)->assignedLcid;
        return 0;
    }
    static int sendFn(void *raw, uint16_t lcid, const void *payload, uint32_t len) {
        auto *m = static_cast<SimStrictUcsiPpm *>(raw);
        if (lcid != m->assignedLcid || len < 12U) return -1;
        const uint8_t *p = static_cast<const uint8_t *>(payload);
        const uint32_t op = getLe32(p + 8U);
        if (op == TB376FC_OTG_UCSI_OP_WRITE_BUF && len >= 64U) {
            const uint8_t cmd = p[20];
            m->sentCmds.push_back(cmd);
            // Strict ADSP PPM sequence: WRITE_BUF ACK -> UC_NOTIFY_IND (0x13)
            pushPkt(m->rxQueue, TB376FC_OTG_UCSI_OP_WRITE_BUF, 0U, cmd, 0U);
            pushPkt(m->rxQueue, TB376FC_OTG_UCSI_OP_NOTIFY_IND, 0U, cmd, 0U);
        } else if (op == TB376FC_OTG_UCSI_OP_READ_BUF) {
            const uint8_t last = m->sentCmds.empty() ? 0U : m->sentCmds.back();
            uint32_t cci = UINT32_C(1) << 31U; // Command Completed
            if (m->injectUorError && last == TB376FC_OTG_UCSI_CMD_SET_UOR) {
                cci |= (UINT32_C(1) << 30U); // Error Indicator
            }
            pushPkt(m->rxQueue, TB376FC_OTG_UCSI_OP_READ_BUF, cci, last, 0U);
        }
        return 0;
    }
    static int recvFn(void *raw, uint16_t lcid, uint32_t ownerFilter, void *outBuf, uint32_t outCap, uint32_t *outLen) {
        auto *m = static_cast<SimStrictUcsiPpm *>(raw);
        if (lcid != m->assignedLcid || ownerFilter != TB376FC_OTG_GLINK_OWNER_UCSI || m->rxQueue.empty()) {
            return -2;
        }
        const auto pkt = m->rxQueue.front();
        m->rxQueue.erase(m->rxQueue.begin());
        if (outCap < pkt.size()) return -1;
        std::memcpy(outBuf, pkt.data(), pkt.size());
        *outLen = static_cast<uint32_t>(pkt.size());
        return 0;
    }
};

void testDockSplitErrorsMouseBurstEventDrainUcsiSwapAndBotInvalidCsw() {
    // 1. UCSI SET_UOR + SET_PDR full ADSP PPM handshake (WRITE_BUF -> NOTIFY -> READ_BUF -> ACK_CC_CI)
    {
        SimStrictUcsiPpm ppm;
        Tb376fcOtgGlinkOps glOps = { &ppm, &SimStrictUcsiPpm::isReady, &SimStrictUcsiPpm::openFn,
                                     &SimStrictUcsiPpm::sendFn, &SimStrictUcsiPpm::recvFn };
        Tb376fcOtgUcsiState ucsi;
        tb376fc_usb_otg_ucsi_init(&ucsi);
        Tb376fcOtgController ctrl;
        Tb376fcOtgBootConfig cfg = {false, false, true, false, 1000U};
        tb376fc_usb_otg_controller_init(&ctrl, &cfg);
        uint16_t lcid = 0U;

        // Locked mode MUST refuse with ZERO GLink sends
        REQUIRE(tb376fc_usb_otg_request_host_role_ucsi(&glOps, &lcid, &ucsi, &ctrl, true) ==
                TB376FC_OTG_ERR_DEVICE_LOCKED);
        REQUIRE(ppm.sentCmds.empty());

        // Unlock via Rd attach and verify full SET_UOR -> ACK_CC_CI -> SET_PDR -> ACK_CC_CI sequence
        ctrl.deviceModeLocked = false;
        ctrl.hostSwapAuthorized = true;
        REQUIRE(tb376fc_usb_otg_request_host_role_ucsi(&glOps, &lcid, &ucsi, &ctrl, true) == TB376FC_OTG_OK);
        REQUIRE(ucsi.lastPendingCmd == 0U);
        REQUIRE(ppm.sentCmds.size() == 4U);
        REQUIRE(ppm.sentCmds[0] == TB376FC_OTG_UCSI_CMD_SET_UOR);
        REQUIRE(ppm.sentCmds[1] == TB376FC_OTG_UCSI_CMD_ACK_CC_CI);
        REQUIRE(ppm.sentCmds[2] == TB376FC_OTG_UCSI_CMD_SET_PDR);
        REQUIRE(ppm.sentCmds[3] == TB376FC_OTG_UCSI_CMD_ACK_CC_CI);

        // Error CCI on SET_UOR MUST still ACK_CC_CI, return ERR_PROTO, and NOT issue SET_PDR!
        ppm.sentCmds.clear();
        ppm.rxQueue.clear();
        ppm.injectUorError = true;
        REQUIRE(tb376fc_usb_otg_request_host_role_ucsi(&glOps, &lcid, &ucsi, &ctrl, true) == TB376FC_OTG_ERR_PROTO);
        REQUIRE(ucsi.lastPendingCmd == 0U);
        REQUIRE(ppm.sentCmds.size() == 2U);
        REQUIRE(ppm.sentCmds[0] == TB376FC_OTG_UCSI_CMD_SET_UOR);
        REQUIRE(ppm.sentCmds[1] == TB376FC_OTG_UCSI_CMD_ACK_CC_CI);
    }

    // 2. xHCI Split Transaction Error (36), TRB Error (5), Mouse Burst Guard, Event Ring Drain & BOT Invalid CSW
    SimXhciHw hw;
    alignas(64) std::vector<uint8_t> arena(TB376FC_XHCI_DMA_ARENA_BYTES, 0U);
    hw.dmaVirt = arena.data();
    hw.dmaPhys = UINT64_C(0x80000000);
    hw.dmaSize = TB376FC_XHCI_DMA_ARENA_BYTES;

    // Port 0: FS Mouse (simulating mouse behind HS dock hub TT)
    hw.ports[0].attached = true;
    hw.ports[0].speed = TB376FC_XHCI_SPEED_FS;
    {
        uint8_t dd[18] = {18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x6d, 0x04, 0x77, 0xc0, 0x00, 0x01, 0, 0, 0, 1};
        std::memcpy(hw.ports[0].devDesc, dd, 18U);
        hw.ports[0].cfgDesc = {
            9, 2, 34, 0, 1, 1, 0, 0xa0, 50,
            9, 4, 0, 0, 1, TB376FC_USB_CLASS_HID, TB376FC_USB_HID_SUBCLASS_BOOT, TB376FC_USB_HID_PROTO_MOUSE, 0,
            9, 0x21, 0x11, 0x01, 0, 1, 0x22, 0, 0,
            7, 5, 0x81, 0x03, 8, 0, 1
        };
        hw.ports[0].hidReport = {0x01U, 0x06U, 0xFCU, 0x01U};
    }
    // Port 1: HS MSC Flash Drive
    hw.ports[1].attached = true;
    hw.ports[1].speed = TB376FC_XHCI_SPEED_HS;
    {
        uint8_t dd[18] = {18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x81, 0x07, 0x55, 0x55, 0x00, 0x01, 0, 0, 0, 1};
        std::memcpy(hw.ports[1].devDesc, dd, 18U);
        hw.ports[1].cfgDesc = {
            9, 2, 32, 0, 1, 1, 0, 0x80, 100,
            9, 4, 0, 0, 2, TB376FC_USB_CLASS_MSC, TB376FC_USB_MSC_SUBCLASS_SCSI, TB376FC_USB_MSC_PROTO_BOT, 0,
            7, 5, 0x81, 0x02, 0x00, 0x02, 0,
            7, 5, 0x02, 0x02, 0x00, 0x02, 0
        };
        hw.ports[1].isMsc = true;
        hw.ports[1].mscStorage.assign(4096U, 0U);
        for (size_t i = 0; i < hw.ports[1].mscStorage.size(); ++i) {
            hw.ports[1].mscStorage[i] = static_cast<uint8_t>((i * 29U + 7U) & 0xffU);
        }
    }
    hw.portsc[0] = TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP;
    hw.portsc[1] = TB376FC_XHCI_PORTSC_CCS | TB376FC_XHCI_PORTSC_PP;

    Tb376fcOtgMmioOps mmioOps = { &hw, simXhciRead32, simXhciWrite32, nullptr, nullptr, nullptr };
    Tb376fcOtgDmaArena dma = { arena.data(), hw.dmaPhys, TB376FC_XHCI_DMA_ARENA_BYTES };
    Tb376fcOtgBootConfig cfg = {false, false, true, false, 1000U};
    Tb376fcOtgController ctrl;
    tb376fc_usb_otg_controller_init(&ctrl, &cfg);
    ctrl.deviceModeLocked = false;
    ctrl.hostSwapAuthorized = true;

    REQUIRE(tb376fc_usb_otg_enter_host_mode(&ctrl, &mmioOps, &dma) == TB376FC_OTG_OK);
    REQUIRE(tb376fc_usb_otg_xhci_enumerate_ports(&ctrl, &mmioOps) == TB376FC_OTG_OK);
    REQUIRE(ctrl.enumDeviceCount == 2U);

    // 2a. Control EP0 CC_SPLIT_XACT_ERR (36) -> RESET_EP + SET_TR_DEQ unhalts EP0 so next GET_DESC succeeds!
    const uint8_t getDevDesc[8] = {0x80U, 0x06U, 0x00U, 0x01U, 0x00U, 0x00U, 18U, 0x00U};
    uint8_t descOut[18] = {};
    uint32_t actual = 0U;
    hw.injectNextXferCc = TB376FC_XHCI_CC_SPLIT_XACT_ERR;
    hw.injectTargetDci  = 1U;
    const uint32_t rstBefore = hw.resetEpCount;
    REQUIRE(tb376fc_usb_otg_xhci_control_xfer(&ctrl, &mmioOps, 0U, getDevDesc, descOut, 18U, true, &actual) ==
            TB376FC_OTG_ERR_XHCI_XFER);
    REQUIRE(ctrl.lastEvtCc == TB376FC_XHCI_CC_SPLIT_XACT_ERR);
    REQUIRE(hw.resetEpCount == rstBefore + 1U && hw.setTrDeqCount == rstBefore + 1U);
    REQUIRE(!hw.slots[ctrl.devices[0].slotId].epHalted[1]);
    REQUIRE(tb376fc_usb_otg_xhci_control_xfer(&ctrl, &mmioOps, 0U, getDevDesc, descOut, 18U, true, &actual) ==
            TB376FC_OTG_OK && actual == 18U);

    // 2b. Non-blocking HID Interrupt IN CC_SPLIT_XACT_ERR (36) -> recovers Halted EP and resumes reports!
    uint8_t hidOut[8] = {};
    uint32_t hidLen = 0U;
    hw.injectNextXferCc = TB376FC_XHCI_CC_SPLIT_XACT_ERR;
    hw.injectTargetDci  = 3U; // EP 0x81 -> DCI 3
    const uint32_t rstHidBefore = hw.resetEpCount;
    REQUIRE(tb376fc_usb_otg_xhci_poll_hid_nonblocking(&ctrl, &mmioOps, 0U, hidOut, sizeof(hidOut), &hidLen) ==
            TB376FC_OTG_ERR_NOT_READY);
    REQUIRE(hw.resetEpCount == rstHidBefore + 1U && !hw.slots[ctrl.devices[0].slotId].epHalted[3]);
    REQUIRE(tb376fc_usb_otg_xhci_poll_hid_nonblocking(&ctrl, &mmioOps, 0U, hidOut, sizeof(hidOut), &hidLen) ==
            TB376FC_OTG_OK && hidLen == 4U && hidOut[1] == 0x06U);

    // 2c. Mouse Burst CC_SPLIT_XACT_ERR (36) recovery + unread hidMouseReadyCount overwrite guard
    Tb376fcOtgMouseSample samples[4] = {};
    uint32_t sampleCount = 0U;
    // Activate burst mode (Call #1 arms 4 TRBs), drain leftover 2b event + 1 full burst,
    // then inject SPLIT_XACT_ERR on re-arm so the Event Ring has ONLY the error event next!
    REQUIRE(tb376fc_usb_otg_xhci_poll_hid_mouse_burst(&ctrl, &mmioOps, 0U, false, samples, 4U, &sampleCount) ==
            TB376FC_OTG_ERR_NOT_READY);
    REQUIRE(tb376fc_usb_otg_xhci_poll_hid_mouse_burst(&ctrl, &mmioOps, 0U, false, samples, 4U, &sampleCount) ==
            TB376FC_OTG_OK);
    // Drain the 1 leftover event from 2b's re-armed TRB so burst events are 1:1 aligned
    hw.injectNextXferCc = TB376FC_XHCI_CC_SPLIT_XACT_ERR;
    hw.injectTargetDci  = 3U;
    REQUIRE(tb376fc_usb_otg_xhci_poll_hid_mouse_burst(&ctrl, &mmioOps, 0U, false, samples, 4U, &sampleCount) ==
            TB376FC_OTG_OK);
    // Re-arm hit SPLIT_XACT_ERR -> EP3 is now Halted; next poll MUST reap & recover it!
    REQUIRE(hw.slots[ctrl.devices[0].slotId].epHalted[3]);
    const uint32_t rstBurstBefore = hw.resetEpCount;
    const int burstRecRc = tb376fc_usb_otg_xhci_poll_hid_mouse_burst(&ctrl, &mmioOps, 0U, false, samples, 4U, &sampleCount);
    REQUIRE(burstRecRc == TB376FC_OTG_ERR_NOT_READY || burstRecRc == TB376FC_OTG_OK);
    REQUIRE(hw.resetEpCount == rstBurstBefore + 1U && !hw.slots[ctrl.devices[0].slotId].epHalted[3]);
    // Re-armed immediately -> Call #4 delivers coalesced mouse motion cleanly!
    REQUIRE(tb376fc_usb_otg_xhci_poll_hid_mouse_burst(&ctrl, &mmioOps, 0U, false, samples, 4U, &sampleCount) ==
            TB376FC_OTG_OK && sampleCount >= 1U);

    // Verify armed + ready invariant never exceeds TB376FC_OTG_HID_MOUSE_BURST_MAX (4)
    ctrl.devices[0].hidMouseArmedCount = 0U;
    ctrl.devices[0].hidMouseReadyCount = 2U;
    ctrl.devices[0].hidMouseReadyHead  = 0U;
    ctrl.devices[0].hidMouseReadyBufSlot[0] = 0U;
    ctrl.devices[0].hidMouseReadyCc[0]   = TB376FC_XHCI_CC_SUCCESS;
    ctrl.devices[0].hidMouseReadyLen[0]  = 4U;
    ctrl.devices[0].hidMouseReadyBufSlot[1] = 1U;
    ctrl.devices[0].hidMouseReadyCc[1]   = TB376FC_XHCI_CC_SUCCESS;
    ctrl.devices[0].hidMouseReadyLen[1]  = 4U;
    REQUIRE(tb376fc_usb_otg_xhci_poll_hid_mouse_burst(&ctrl, &mmioOps, 0U, false, samples, 1U, &sampleCount) ==
            TB376FC_OTG_OK);
    REQUIRE((static_cast<uint32_t>(ctrl.devices[0].hidMouseArmedCount) +
             static_cast<uint32_t>(ctrl.devices[0].hidMouseReadyCount)) <= TB376FC_OTG_HID_MOUSE_BURST_MAX);

    // 2d. 64-TRB Event Ring drain: 40 non-matching sibling PSC events ahead of NOOP_CMD completion MUST NOT timeout!
    for (uint32_t i = 0U; i < 40U; ++i) {
        hw.pushEvent(UINT64_C(0x1000000), TB376FC_XHCI_CC_SUCCESS << 24U,
                     TB376FC_XHCI_TRB_EVT_PORT_CHANGE << 10U);
    }
    REQUIRE(tb376fc_usb_otg_xhci_noop(&ctrl, &mmioOps) == TB376FC_OTG_OK);

    // 2e. MSC Bulk TRB_ERR (5) Halt recovery + Invalid CSW (bad signature & tag mismatch) BOT Reset Recovery!
    Tb376fcOtgMscInfo mscInfo;
    REQUIRE(tb376fc_usb_otg_xhci_msc_probe_bot(&ctrl, &mmioOps, 1U, &mscInfo) == TB376FC_OTG_OK);

    // Inject TRB_ERR on Bulk IN during READ(10) -> must RESET_EP + SET_TR_DEQ so EP isn't left halted
    uint8_t secBuf[512] = {};
    hw.injectNextXferCc = TB376FC_XHCI_CC_TRB_ERR;
    hw.injectTargetDci  = 3U; // Bulk IN EP 0x81 -> DCI 3
    const uint32_t rstBulkBefore = hw.resetEpCount;
    REQUIRE(tb376fc_usb_otg_xhci_msc_read10(&ctrl, &mmioOps, 1U, 0U, 1U, 512U, secBuf, sizeof(secBuf)) ==
            TB376FC_OTG_ERR_XHCI_XFER);
    REQUIRE(ctrl.lastEvtCc == TB376FC_XHCI_CC_TRB_ERR);
    REQUIRE(hw.resetEpCount == rstBulkBefore + 1U && !hw.slots[ctrl.devices[1].slotId].epHalted[3]);
    hw.ports[1].mscStage = 0U; // Simulate drive ready for next CBW

    // Inject bad CSW signature on READ(10) -> MUST trigger BOT Reset Recovery (botReset + 2x CLEAR_HALT)!
    hw.injectBadCswSig = true;
    const uint32_t botRstBefore = hw.botResetCount;
    const uint32_t clrHaltBefore = hw.clearHaltCount;
    REQUIRE(tb376fc_usb_otg_xhci_msc_read10(&ctrl, &mmioOps, 1U, 0U, 1U, 512U, secBuf, sizeof(secBuf)) ==
            TB376FC_OTG_ERR_PROTO);
    REQUIRE(hw.botResetCount == botRstBefore + 1U);
    REQUIRE(hw.clearHaltCount == clrHaltBefore + 2U);

    // Following READ(10) succeeds with exact storage contents!
    REQUIRE(tb376fc_usb_otg_xhci_msc_read10(&ctrl, &mmioOps, 1U, 0U, 1U, 512U, secBuf, sizeof(secBuf)) ==
            TB376FC_OTG_OK);
    REQUIRE(std::memcmp(secBuf, hw.ports[1].mscStorage.data(), 512U) == 0);

    // Inject tag mismatch on READ_CAPACITY(10) during probe -> MUST trigger BOT Reset Recovery!
    hw.injectBadCswTag = true;
    const uint32_t botRstProbeBefore = hw.botResetCount;
    REQUIRE(tb376fc_usb_otg_xhci_msc_probe_bot(&ctrl, &mmioOps, 1U, &mscInfo) == TB376FC_OTG_ERR_PROTO);
    REQUIRE(hw.botResetCount == botRstProbeBefore + 1U);
    REQUIRE(tb376fc_usb_otg_xhci_msc_probe_bot(&ctrl, &mmioOps, 1U, &mscInfo) == TB376FC_OTG_OK);

    REQUIRE(tb376fc_usb_otg_exit_host_mode(&ctrl, &mmioOps) == TB376FC_OTG_OK);
    std::printf("[PASS] Test 10: Dock split/TRB halt recovery, burst guard, 64-TRB drain, UCSI PPM swap & BOT invalid-CSW reset\n");
}

} // namespace

int main() {
    testForbiddenPaAndSpmiGuard();
    testSpmiObserverCcDecoding();
    testUcsiV2AndGlinkMux();
    testPcCableHardLatchSafety();
    testXhciHostAndMalformedDescs();
    testMscBlockSizeAndDualMouseCompositeGuards();
    testXhciScratchpadCacheFlush();
    testMscPerChunkLockAndSurpriseUnplug();
    testS2IdleIndefiniteSleepPredicate();
    testDockSplitErrorsMouseBurstEventDrainUcsiSwapAndBotInvalidCsw();
    std::printf("[ALL PASS] test_usb_otg complete (%d assertions, 0 failures)\n", gAssertions);
    return 0;
}
