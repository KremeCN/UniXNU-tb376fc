// SPDX-License-Identifier: BSD-2-Clause-Patent
// Dedicated Host ASan+UBSan Test Suite for DisplayPort Alt-Mode:
//   - Suite 1: Stock TB376FC Silicon Cross-Audit (WCD939x + TLMM GPIO60/61 + QMP v420 + 4nm-v1.1 PLL table_A)
//   - Suite 2: Stock TB376FC Silicon Cross-Audit (DP AUX 3-bit stride + DP Link + DP Audio SDP + DP P0 TPG)
//   - Suite 3: Stock TB376FC Silicon Cross-Audit (DPU11 CTL_1/DMA_0..1/LM_2..3/INTF_0 + Internal Isolation)
//   - Suite 4: Phase 3 External Display Core (Tb376fcExternalDisplay lifecycle, swap, CB2 LRU, 4K, teardown)
//   - Suite 5: Unified Persistent Ring Log (OTGR src=DP all 12 events) + tb376fc-dp=0 100% Inertness

#include "Tb376fcDpAltMode.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace {

uint32_t gPass = 0U;
uint32_t gFail = 0U;

#define REQUIRE(cond)                                                                           \
    do {                                                                                        \
        if (cond) {                                                                             \
            gPass += 1U;                                                                        \
        } else {                                                                                \
            gFail += 1U;                                                                        \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);              \
            std::exit(1);                                                                       \
        }                                                                                       \
    } while (0)

struct RingEntry {
    uint8_t  src;
    uint8_t  evt;
    uint32_t a0;
    uint32_t a1;
    uint32_t a2;
    uint32_t a3;
};

std::vector<RingEntry> gRingLog;

} // namespace

extern "C" void tb376fc_otg_ring_log(
    uint8_t src,
    uint8_t evt,
    uint32_t a0,
    uint32_t a1,
    uint32_t a2,
    uint32_t a3) {
    gRingLog.push_back({ src, evt, a0, a1, a2, a3 });
}

namespace {

std::vector<uint8_t> buildTestEdid256() {
    std::vector<uint8_t> e(256U, 0U);
    const uint8_t hdr[8] = { 0x00U, 0xffU, 0xffU, 0xffU, 0xffU, 0xffU, 0xffU, 0x00U };
    std::memcpy(e.data(), hdr, 8U);
    // "LEN" -> L=12(01100), E=5(00101), N=14(01110) => 0x30ae
    e[8] = 0x30U; e[9] = 0xaeU;
    e[10] = 0x76U; e[11] = 0x03U;
    e[12] = 0x11U; e[13] = 0x22U; e[14] = 0x33U; e[15] = 0x44U;
    e[18] = 1U; e[19] = 4U;
    e[21] = 60U; e[22] = 34U; // 60x34 cm (27")

    // DTD0: 1920x1080@60 (148.5 MHz = 14850 * 10 kHz)
    uint8_t *d0 = e.data() + 54U;
    d0[0] = static_cast<uint8_t>(14850U & 0xffU);
    d0[1] = static_cast<uint8_t>((14850U >> 8U) & 0xffU);
    d0[2] = static_cast<uint8_t>(1920U & 0xffU);
    d0[3] = static_cast<uint8_t>(280U & 0xffU);
    d0[4] = static_cast<uint8_t>(((1920U >> 8U) << 4U) | ((280U >> 8U) & 0x0fU));
    d0[5] = static_cast<uint8_t>(1080U & 0xffU);
    d0[6] = static_cast<uint8_t>(45U & 0xffU);
    d0[7] = static_cast<uint8_t>(((1080U >> 8U) << 4U) | ((45U >> 8U) & 0x0fU));
    d0[8] = 88U; d0[9] = 44U; d0[10] = (4U << 4U) | 5U; d0[11] = 0U; d0[17] = 0x1eU;

    // DTD1: Monitor name "TB376FC-EXT"
    uint8_t *d1 = e.data() + 72U;
    d1[3] = 0xfcU;
    const char *nm = "TB376FC-EXT\n ";
    std::memcpy(d1 + 5U, nm, 13U);

    e[126] = 1U; // 1 CTA-861 extension block
    uint32_t sum0 = 0U;
    for (uint32_t i = 0U; i < 127U; ++i) sum0 += e[i];
    e[127] = static_cast<uint8_t>((256U - (sum0 & 0xffU)) & 0xffU);

    // Block 1: CTA-861 v3 (Basic Audio + VIC 97 4K60 + VIC 4 720p60 + LPCM/HBR SAD)
    uint8_t *c = e.data() + 128U;
    c[0] = 0x02U; c[1] = 0x03U; c[2] = 17U; c[3] = 0x40U;
    c[4] = (2U << 5U) | 2U; c[5] = 97U; c[6] = 4U;
    c[7] = (1U << 5U) | 6U;
    c[8] = (1U << 3U) | 7U; c[9] = 0x7fU; c[10] = 0x07U;
    c[11] = (12U << 3U) | 7U; c[12] = 0x40U; c[13] = 0x00U;
    c[14] = (4U << 5U) | 2U; c[15] = 0x4fU; c[16] = 0x00U;

    uint32_t sum1 = 0U;
    for (uint32_t i = 0U; i < 127U; ++i) sum1 += c[i];
    c[127] = static_cast<uint8_t>((256U - (sum1 & 0xffU)) & 0xffU);
    return e;
}

struct AuditHw {
    std::map<uint64_t, uint32_t> regs;
    std::vector<std::pair<uint64_t, uint32_t>> trace;
    std::vector<uint32_t> phyCfgTrace;
    std::vector<uint32_t> auxTransCtrlTrace;
    std::vector<uint32_t> auxIntrAckTrace;
    std::vector<uint32_t> auxPhyClrTrace;
    bool usb3Concurrent = false;
    uint32_t totalDelayUs = 0U;
    uint32_t delayAtFirstUnmap = 0U;
    uint32_t auxCtrlResetCount = 0U;
    uint32_t lastAuxTransCtrl = 0U;
    bool injectBadFifoIdx = false;
    bool sawZeroLenI2c = false;
    uint32_t sawSendVideoLinkReadyPolls = 0U;
    bool failMainlinkReady = false;

    // WCD939x multi-page model (Page 0 + Page 4)
    uint8_t wcdPage = 0xffU;
    uint8_t wcdP0_80 = 0x00U;
    uint8_t wcdP0_81 = 0x00U;
    uint8_t wcdP4_03 = 0x18U; // D+/D- active!
    uint8_t wcdP4_04 = 0x18U; // D+/D- active!
    uint8_t wcdP4_19 = 0x10U; // Start in standby (bit 4 = 1)!
    bool wcdSawStandbyClear = false;
    bool wcdSawPage0Enable = false;

    // AUX / DPCD / EDID model
    uint8_t auxTx[32] = {};
    uint32_t auxTxPos = 0U;
    uint8_t auxRx[32] = {};
    uint32_t auxRxPos = 0U;
    uint32_t auxRxLen = 0U;
    uint8_t dpcd[0x700] = {};
    uint8_t extDpcd[16] = {};
    std::vector<uint8_t> edidRom;
    uint8_t edidSeg = 0U;
    uint8_t edidOff = 0U;
    bool failAux = false;
    bool failLinkTraining = false;
    uint32_t dispccMdpClkReads = 0U;
    uint32_t auxDummyWord = UINT32_C(0x00002000); // Non-zero dummy first read (would false-DEFER before Defect #1 fix!)

    // RPMh
    uint32_t ldob3Mv = 0U;
    bool ldob3En = false;
    uint32_t ldob7Mv = 0U;
    bool ldob7En = false;
    uint32_t wcdI2cOps = 0U;

    // CB2 mock
    struct Cb2SlotRec {
        bool mapped = false;
        uint32_t pageCount = 0U;
        uint64_t pa0 = 0ULL;
    };
    Cb2SlotRec cb2Slots[4];
    uint32_t cb2MapCalls = 0U;
    uint32_t cb2UnmapCalls = 0U;
    bool cb2FailNext = false;
    int cb2FailCode = -19;
    bool sawQuiesceBeforeUnmap = false;

    AuditHw() {
        edidRom = buildTestEdid256();
        dpcd[TB376FC_DPCD_REV]            = 0x14U;
        dpcd[TB376FC_DPCD_MAX_LINK_RATE]  = TB376FC_DP_RATE_HBR3_CODE;
        dpcd[TB376FC_DPCD_MAX_LANE_COUNT] = 4U | 0x80U;
        regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDSS_GDSC_OFF] = (UINT32_C(1) << 31);
        regs[TB376FC_DP_GCC_USB30_GDSC_PA]                    = (UINT32_C(1) << 31);
        regs[TB376FC_DP_GCC_USB3_PHY_GDSC_PA]                 = (UINT32_C(1) << 31);
        regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_CMN_STATUS]   = TB376FC_DP_PLL_CMN_LOCK_BIT;
        regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_C_READY_STATUS] = TB376FC_DP_PLL_C_READY_MASK;
        regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_STATUS]       = TB376FC_DP_PHY_READY_MASK;
    }

    void runAux() {
        if (failAux) {
            regs[TB376FC_DP_AHB_PA + TB376FC_DP_AHB_INTR_STATUS] = TB376FC_DP_AUX_INTR_TIMEOUT;
            return;
        }
        // Binary-verified msm_drm.ko dp_aux_cmd_fifo_tx: FIFO byte 0 bits [7:5] MUST be 0!
        REQUIRE((auxTx[0] & 0xe0U) == 0U);
        const bool isRead = ((auxTx[0] & 0x10U) != 0U);
        const bool isI2c  = ((lastAuxTransCtrl & TB376FC_DP_AUX_TRANS_I2C) != 0U);
        const uint32_t addr = (static_cast<uint32_t>(auxTx[0] & 0x0fU) << 16U) |
                              (static_cast<uint32_t>(auxTx[1]) << 8U) |
                              static_cast<uint32_t>(auxTx[2]);
        const uint32_t len = (auxTxPos >= 4U) ? (static_cast<uint32_t>(auxTx[3]) + 1U) : 0U;
        if (isI2c && auxTxPos == 3U) {
            sawZeroLenI2c = true;
        }
        auxRxPos = 0U;
        auxRxLen = 1U;
        auxRx[0] = 0x00U;
        if (!isI2c && !isRead) {
            for (uint32_t i = 0U; i < len && (addr + i) < sizeof(dpcd); ++i) {
                dpcd[addr + i] = auxTx[4U + i];
            }
            const uint8_t tp = static_cast<uint8_t>(dpcd[TB376FC_DPCD_TRAINING_PATTERN_SET] & 0x0fU);
            if (failLinkTraining) {
                dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x00U;
                dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x00U;
                dpcd[TB376FC_DPCD_LANE_ALIGN_STATUS] = 0x00U;
            } else if (tp == 1U) {
                dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x11U;
                dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x11U;
            } else if (tp == 2U || tp == 3U || tp == 7U) {
                dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x77U;
                dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x77U;
                dpcd[TB376FC_DPCD_LANE_ALIGN_STATUS] = 0x01U;
            }
        } else if (!isI2c && isRead) {
            if (addr >= TB376FC_DPCD_EXT_CAP_REV && addr < TB376FC_DPCD_EXT_CAP_REV + 16U) {
                const uint32_t off = addr - TB376FC_DPCD_EXT_CAP_REV;
                for (uint32_t i = 0U; i < len && (off + i) < 16U; ++i) {
                    auxRx[1U + i] = extDpcd[off + i];
                }
            } else {
                for (uint32_t i = 0U; i < len && (addr + i) < sizeof(dpcd); ++i) {
                    auxRx[1U + i] = dpcd[addr + i];
                }
            }
            auxRxLen = 1U + len;
        } else if (isI2c && !isRead) {
            if (addr == 0x30U && len >= 1U) edidSeg = auxTx[4U];
            else if (addr == 0x50U && len >= 1U) edidOff = auxTx[4U];
        } else if (isI2c && isRead) {
            if (addr == 0x50U && len > 0U) {
                const uint32_t base = static_cast<uint32_t>(edidSeg) * 256U + edidOff;
                for (uint32_t i = 0U; i < len; ++i) {
                    auxRx[1U + i] = ((base + i) < edidRom.size()) ? edidRom[base + i] : 0U;
                }
                edidOff = static_cast<uint8_t>(edidOff + len);
                auxRxLen = 1U + len;
            }
        }
        regs[TB376FC_DP_AHB_PA + TB376FC_DP_AHB_INTR_STATUS] = TB376FC_DP_AUX_INTR_DONE;
    }
};

void auditUdelay(void *raw, uint32_t us) {
    static_cast<AuditHw *>(raw)->totalDelayUs += us;
}

int auditRd32(void *raw, uint64_t pa, uint32_t *outVal) {
    auto *hw = static_cast<AuditHw *>(raw);
    REQUIRE(!tb376fc_dp_is_forbidden_pa(pa, 4ULL, hw->usb3Concurrent));
    if (pa == TB376FC_DP_AUX_PA + TB376FC_DP_AUX_DATA) {
        const uint32_t pos = hw->auxRxPos;
        const uint8_t b = (hw->auxRxPos < hw->auxRxLen) ? hw->auxRx[hw->auxRxPos++] : 0U;
        if (pos == 0U) {
            *outVal = hw->auxDummyWord;
        } else {
            uint32_t fifoIdx = pos - 1U;
            if (hw->injectBadFifoIdx && fifoIdx == 1U) {
                hw->injectBadFifoIdx = false;
                fifoIdx = 9U;
            }
            *outVal = (fifoIdx << 16U) | (static_cast<uint32_t>(b) << 8U);
        }
        return 0;
    }
    if (pa == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_READY) {
        hw->sawSendVideoLinkReadyPolls += 1U;
    }
    if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDP_CLK_SRC_OFF) {
        hw->dispccMdpClkReads += 1U;
    }
    auto it = hw->regs.find(pa);
    *outVal = (it != hw->regs.end()) ? it->second : 0U;
    return 0;
}

int auditWr32(void *raw, uint64_t pa, uint32_t val) {
    auto *hw = static_cast<AuditHw *>(raw);
    REQUIRE(!tb376fc_dp_is_forbidden_pa(pa, 4ULL, hw->usb3Concurrent));
    hw->trace.emplace_back(pa, val);

    if (pa == TB376FC_DP_GCC_QUP1_S3_RCGR_PA && (val & 1U) != 0U) {
        // Simulates GCC QUP1 S3 RCGR UPDATE completing & ungating S3_CBCR once CFG selects bi_tcxo (src=0)!
        hw->regs[pa] = val & ~UINT32_C(0x80000001);
        if ((hw->regs[TB376FC_DP_GCC_QUP1_S3_RCGR_PA + 0x04ULL] & UINT32_C(0x700)) == 0U) {
            hw->regs[TB376FC_DP_GCC_QUP1_S3_CBCR_PA] = 0U;
        }
        return 0;
    }
    if (pa == TB376FC_DP_PHY_PA + TB376FC_DP_PHY_CFG) {
        hw->phyCfgTrace.push_back(val);
    }
    if (pa == TB376FC_DP_PHY_PA + TB376FC_DP_PHY_AUX_INTR_CLEAR) {
        hw->auxPhyClrTrace.push_back(val);
    }
    if (pa == TB376FC_DP_AUX_PA + TB376FC_DP_AUX_CTRL && (val & TB376FC_DP_AUX_CTRL_RESET) != 0U) {
        hw->auxCtrlResetCount += 1U;
    }
    if (pa == TB376FC_DP_AHB_PA + TB376FC_DP_AHB_INTR_STATUS) {
        hw->auxIntrAckTrace.push_back(val);
    }
    if (pa == TB376FC_DP_AUX_PA + TB376FC_DP_AUX_TRANS_CTRL) {
        hw->auxTransCtrlTrace.push_back(val);
        hw->lastAuxTransCtrl = val;
        if ((val & TB376FC_DP_AUX_TRANS_GO) != 0U) {
            hw->runAux();
        }
        hw->regs[pa] = val;
        return 0;
    }
    if (pa == TB376FC_DP_AUX_PA + TB376FC_DP_AUX_DATA) {
        if ((val & TB376FC_DP_AUX_DATA_READ) != 0U) {
            // GO MUST already be cleared before popping RX FIFO!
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
            hw->regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_READY] =
                hw->failMainlinkReady ? 0U : TB376FC_DP_LINK_READY_VIDEO_BIT;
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
        hw->regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_TIMING_EN] == 0U) {
        hw->regs[pa] = 0U;
        return 0;
    }
    if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_AUX_RCGR_OFF ||
        pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_RCGR_OFF ||
        pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_RCGR_OFF ||
        pa == TB376FC_DP_GCC_USB3_PHY_AUX_SRC_PA) {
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

int auditWcdRd(void *raw, uint8_t addr, uint8_t reg, uint8_t *outVal);
int auditWcdWr(void *raw, uint8_t addr, uint8_t reg, uint8_t val);

// ============================================================================
// Bit-Level Open-Drain TLMM GPIO 60 (SDA) / GPIO 61 (SCL) I2C Slave Simulator
//   Verifies 100% open-drain signaling, TLMM upper-bit preservation, clock
//   stretching, 9-pulse stuck-SDA recovery, and ZERO accesses to 0x00a8c000!
// ============================================================================
struct GpioI2cSimHw {
    // Non-zero upper bits [31:10] + I2C_PULL (bit 13) + non-zero DRV_STRENGTH [8:6]
    static constexpr uint32_t kOrigSdaCfg = UINT32_C(0xa5a520c7);
    static constexpr uint32_t kOrigSclCfg = UINT32_C(0x5a5a2147);
    uint32_t sdaCfg = kOrigSdaCfg;
    uint32_t sclCfg = kOrigSclCfg;
    uint32_t sdaOut = 0U;
    uint32_t sclOut = 0U;
    bool prevSda = true;
    bool prevScl = true;
    bool slaveSda = true;
    uint32_t stretchReads = 0U;
    uint32_t stuckSdaClocks = 0U;
    uint32_t stretchServed = 0U;
    uint32_t stuckClocksServed = 0U;
    uint32_t totalMmioOps = 0U;
    uint32_t totalDelayUs = 0U;

    enum State { IDLE, RX_ADDR, RX_REG, RX_DATA, TX_DATA } state = IDLE;
    uint32_t bitIdx = 0U;
    uint8_t shiftByte = 0U;
    bool addrMatch = false;
    bool isRead = false;
    uint8_t regAddr = 0U;
    uint8_t txByte = 0U;

    // Embedded WCD939x multi-page slave at 7-bit address 0x0e
    AuditHw wcd;

    bool masterSdaHigh() const { return (sdaCfg & (UINT32_C(1) << 9U)) == 0U; }
    bool masterSclHigh() const { return (sclCfg & (UINT32_C(1) << 9U)) == 0U; }

    void stepBus() {
        // Strictly enforce open-drain: whenever OE (bit 9) == 1, OUT (bit 1) MUST be 0!
        if (!masterSdaHigh()) REQUIRE((sdaOut & UINT32_C(2)) == 0U);
        if (!masterSclHigh()) REQUIRE((sclOut & UINT32_C(2)) == 0U);
        // Strictly enforce upper TLMM bits [31:10] AND DRV_STRENGTH [8:6] preservation (mask ~0x223f = 0xffffddc0),
        // plus I2C_PULL (bit 13) kept set on BOTH InCfg and OutCfg!
        REQUIRE((sdaCfg & UINT32_C(0xffffddc0)) == (kOrigSdaCfg & UINT32_C(0xffffddc0)));
        REQUIRE((sclCfg & UINT32_C(0xffffddc0)) == (kOrigSclCfg & UINT32_C(0xffffddc0)));
        REQUIRE((sdaCfg & (UINT32_C(1) << 13U)) != 0U);
        REQUIRE((sclCfg & (UINT32_C(1) << 13U)) != 0U);

        const bool curScl = masterSclHigh();
        const bool curSda = masterSdaHigh() && slaveSda && (stuckSdaClocks == 0U);

        if (prevScl && curScl && prevSda && !curSda && stuckSdaClocks == 0U) {
            // START / Repeated START
            state = RX_ADDR;
            bitIdx = 0U;
            shiftByte = 0U;
            slaveSda = true;
        } else if (prevScl && curScl && !prevSda && curSda && stuckSdaClocks == 0U) {
            // STOP
            state = IDLE;
            bitIdx = 0U;
            slaveSda = true;
        } else if (!prevScl && curScl) {
            // SCL Rising Edge
            if (stuckSdaClocks > 0U) {
                --stuckSdaClocks;
                ++stuckClocksServed;
            } else if (state == RX_ADDR || state == RX_REG || state == RX_DATA) {
                if (bitIdx < 8U) {
                    shiftByte = static_cast<uint8_t>((shiftByte << 1U) | (curSda ? 1U : 0U));
                    ++bitIdx;
                }
            }
        } else if (prevScl && !curScl) {
            // SCL Falling Edge
            if (state == RX_ADDR || state == RX_REG || state == RX_DATA) {
                if (bitIdx == 8U) {
                    if (state == RX_ADDR) {
                        addrMatch = ((shiftByte >> 1U) == TB376FC_DP_WCD_USBSS_I2C_ADDR);
                        isRead = (shiftByte & 1U) != 0U;
                        slaveSda = !addrMatch;
                    } else if (state == RX_REG) {
                        regAddr = shiftByte;
                        slaveSda = false;
                    } else {
                        REQUIRE(auditWcdWr(&wcd, TB376FC_DP_WCD_USBSS_I2C_ADDR, regAddr, shiftByte) == 0);
                        slaveSda = false;
                    }
                    bitIdx = 9U;
                } else if (bitIdx == 9U) {
                    slaveSda = true;
                    bitIdx = 0U;
                    shiftByte = 0U;
                    if (state == RX_ADDR) {
                        if (!addrMatch) {
                            state = IDLE;
                        } else if (isRead) {
                            state = TX_DATA;
                            REQUIRE(auditWcdRd(&wcd, TB376FC_DP_WCD_USBSS_I2C_ADDR, regAddr, &txByte) == 0);
                            slaveSda = ((txByte & 0x80U) != 0U);
                        } else {
                            state = RX_REG;
                        }
                    } else if (state == RX_REG) {
                        state = RX_DATA;
                    } else {
                        ++regAddr;
                    }
                }
            } else if (state == TX_DATA) {
                ++bitIdx;
                if (bitIdx < 8U) {
                    slaveSda = (((txByte >> (7U - bitIdx)) & 1U) != 0U);
                } else if (bitIdx == 8U) {
                    slaveSda = true; // release for master ACK/NACK
                } else {
                    state = IDLE;
                    slaveSda = true;
                }
            }
        }
        prevScl = curScl;
        prevSda = masterSdaHigh() && slaveSda && (stuckSdaClocks == 0U);
    }
};

int gpioSimRd32(void *raw, uint64_t pa, uint32_t *outVal) {
    auto *sim = static_cast<GpioI2cSimHw *>(raw);
    sim->totalMmioOps += 1U;
    // STRICT INVARIANT: ZERO accesses to GENI SE3 (0x00a8c000) during GPIO bit-bang I2C!
    REQUIRE(pa == TB376FC_DP_TLMM_GPIO60_PA || pa == TB376FC_DP_TLMM_GPIO60_PA + 4ULL ||
            pa == TB376FC_DP_TLMM_GPIO61_PA || pa == TB376FC_DP_TLMM_GPIO61_PA + 4ULL);
    if (pa == TB376FC_DP_TLMM_GPIO60_PA) {
        *outVal = sim->sdaCfg;
    } else if (pa == TB376FC_DP_TLMM_GPIO60_PA + 4ULL) {
        const bool sda = sim->masterSdaHigh() && sim->slaveSda && (sim->stuckSdaClocks == 0U);
        *outVal = (sim->sdaOut & UINT32_C(2)) | (sda ? 1U : 0U);
    } else if (pa == TB376FC_DP_TLMM_GPIO61_PA) {
        *outVal = sim->sclCfg;
    } else {
        bool scl = sim->masterSclHigh();
        if (scl && sim->stretchReads > 0U) {
            --sim->stretchReads;
            ++sim->stretchServed;
            scl = false;
        }
        *outVal = (sim->sclOut & UINT32_C(2)) | (scl ? 1U : 0U);
    }
    return 0;
}

int gpioSimWr32(void *raw, uint64_t pa, uint32_t val) {
    auto *sim = static_cast<GpioI2cSimHw *>(raw);
    sim->totalMmioOps += 1U;
    REQUIRE(pa == TB376FC_DP_TLMM_GPIO60_PA || pa == TB376FC_DP_TLMM_GPIO60_PA + 4ULL ||
            pa == TB376FC_DP_TLMM_GPIO61_PA || pa == TB376FC_DP_TLMM_GPIO61_PA + 4ULL);
    if (pa == TB376FC_DP_TLMM_GPIO60_PA) {
        sim->sdaCfg = val;
    } else if (pa == TB376FC_DP_TLMM_GPIO60_PA + 4ULL) {
        sim->sdaOut = val;
    } else if (pa == TB376FC_DP_TLMM_GPIO61_PA) {
        sim->sclCfg = val;
    } else {
        sim->sclOut = val;
    }
    sim->stepBus();
    return 0;
}

void gpioSimDelay(void *raw, uint32_t us) {
    static_cast<GpioI2cSimHw *>(raw)->totalDelayUs += us;
}

int gpioSimI2cRd(void *raw, uint8_t addr, uint8_t reg, uint8_t *outVal) {
    auto *mmio = static_cast<const Tb376fcDpMmioOps *>(raw);
    return (tb376fc_dp_gpio_i2c_read_reg8(mmio, addr, reg, outVal) == TB376FC_DP_OK) ? 0 : -1;
}

int gpioSimI2cWr(void *raw, uint8_t addr, uint8_t reg, uint8_t val) {
    auto *mmio = static_cast<const Tb376fcDpMmioOps *>(raw);
    return (tb376fc_dp_gpio_i2c_write_reg8(mmio, addr, reg, val) == TB376FC_DP_OK) ? 0 : -1;
}

// ============================================================================
// Oryon-Safe Apps RSC DRV2 (0x17a20000) v3.0 / v2.7 Active TCS Simulator
//   Models stale TCS_STATUS==1 IDLE + CMD_STATUS (ISSUED && !COMPL) race,
//   verifies >= 20 us post-TRIGGER delay, 5 us re-confirm, and tcs_tx_done!
// ============================================================================
struct RpmhSimHw {
    bool v3 = true;
    uint32_t rscId = UINT32_C(0x00030000);
    std::map<uint64_t, uint32_t> regs;
    uint32_t totalDelayUs = 0U;
    uint32_t delayAtTrigger = 0U;
    uint32_t delayAtFirstStatPoll = 0U;
    bool armedPostTrigger = false;
    uint32_t staleCmdStatPolls = 0U;
    uint32_t lastTriggeredTcs = 99U;
    uint32_t triggerCount = 0U;
    uint32_t peerIrqFlipMask = 0U;
    std::vector<uint32_t> triggerDelays;
    std::vector<uint32_t> batchSizes;
    std::vector<std::pair<uint32_t, uint32_t>> committedCmds;

    uint32_t stride()     const { return v3 ? UINT32_C(0x18) : UINT32_C(0x14); }
    uint32_t waitOff()    const { return v3 ? UINT32_C(0x20) : UINT32_C(0x10); }
    uint32_t ctrlOff()    const { return v3 ? UINT32_C(0x24) : UINT32_C(0x14); }
    uint32_t statOff()    const { return v3 ? UINT32_C(0x28) : UINT32_C(0x18); }
    uint32_t cmdEnOff()   const { return v3 ? UINT32_C(0x2c) : UINT32_C(0x1c); }
    uint32_t addrOff()    const { return v3 ? UINT32_C(0x38) : UINT32_C(0x34); }
    uint32_t dataOff()    const { return v3 ? UINT32_C(0x3c) : UINT32_C(0x38); }
    uint32_t cmdStatOff() const { return v3 ? UINT32_C(0x40) : UINT32_C(0x3c); }

    explicit RpmhSimHw(bool isV3 = true) : v3(isV3), rscId(isV3 ? UINT32_C(0x00030000) : UINT32_C(0x00020007)) {
        regs[TB376FC_DP_RPMH_DRV2_PA] = rscId;
        regs[TB376FC_DP_RPMH_DRV2_PA + 0xd00ULL] = UINT32_C(0x00000007); // IRQ_EN
        for (uint32_t t = 0U; t < 3U; ++t) {
            const uint64_t tb = TB376FC_DP_RPMH_DRV2_PA + 0xd00ULL + (static_cast<uint64_t>(t) * 0x2a0ULL);
            regs[tb + statOff()] = 1U; // IDLE
            regs[tb + ctrlOff()] = 0U;
        }
    }
};

int rpmhSimRd32(void *raw, uint64_t pa, uint32_t *outVal) {
    auto *sim = static_cast<RpmhSimHw *>(raw);
    REQUIRE(pa >= TB376FC_DP_RPMH_DRV2_PA && pa < TB376FC_DP_RPMH_DRV2_PA + TB376FC_DP_RPMH_DRV2_SIZE);
    if (sim->armedPostTrigger && sim->lastTriggeredTcs < 3U) {
        const uint64_t tb = TB376FC_DP_RPMH_DRV2_PA + 0xd00ULL + (static_cast<uint64_t>(sim->lastTriggeredTcs) * 0x2a0ULL);
        if (pa == tb + sim->statOff() && sim->delayAtFirstStatPoll == 0U) {
            sim->delayAtFirstStatPoll = sim->totalDelayUs;
        }
        // Simulate Oryon stale-IDLE race: TCS_STATUS reads 1 while CMD_STATUS is ISSUED && !COMPL!
        for (uint32_t i = 0U; i < 4U; ++i) {
            const uint64_t cb = tb + (static_cast<uint64_t>(i) * sim->stride());
            if (pa == cb + sim->cmdStatOff()) {
                if (sim->staleCmdStatPolls > 0U) {
                    --sim->staleCmdStatPolls;
                    *outVal = (UINT32_C(1) << 8U); // ISSUED, NOT COMPL!
                    return 0;
                }
                *outVal = (UINT32_C(1) << 8U) | (UINT32_C(1) << 16U); // ISSUED | COMPL!
                return 0;
            }
        }
    }
    auto it = sim->regs.find(pa);
    *outVal = (it != sim->regs.end()) ? it->second : 0U;
    return 0;
}

int rpmhSimWr32(void *raw, uint64_t pa, uint32_t val) {
    auto *sim = static_cast<RpmhSimHw *>(raw);
    REQUIRE(pa >= TB376FC_DP_RPMH_DRV2_PA && pa < TB376FC_DP_RPMH_DRV2_PA + TB376FC_DP_RPMH_DRV2_SIZE);
    sim->regs[pa] = val;
    for (uint32_t t = 0U; t < 3U; ++t) {
        const uint64_t tb = TB376FC_DP_RPMH_DRV2_PA + 0xd00ULL + (static_cast<uint64_t>(t) * 0x2a0ULL);
        if (pa == tb + sim->ctrlOff() && (val & (UINT32_C(1) << 24U)) != 0U) {
            sim->lastTriggeredTcs = t;
            sim->triggerCount += 1U;
            sim->delayAtTrigger = sim->totalDelayUs;
            sim->delayAtFirstStatPoll = 0U;
            sim->armedPostTrigger = true;
            sim->triggerDelays.push_back(sim->totalDelayUs);
            if (sim->peerIrqFlipMask != 0U) {
                sim->regs[TB376FC_DP_RPMH_DRV2_PA + 0xd00ULL] ^= sim->peerIrqFlipMask;
                sim->peerIrqFlipMask = 0U;
            }
            const uint32_t enMask = sim->regs[tb + sim->cmdEnOff()];
            uint32_t batchN = 0U;
            for (uint32_t i = 0U; i < 4U; ++i) {
                if ((enMask & (UINT32_C(1) << i)) != 0U) {
                    const uint64_t cb = tb + (static_cast<uint64_t>(i) * sim->stride());
                    sim->committedCmds.emplace_back(sim->regs[cb + sim->addrOff()], sim->regs[cb + sim->dataOff()]);
                    ++batchN;
                }
            }
            sim->batchSizes.push_back(batchN);
        }
    }
    return 0;
}

void rpmhSimDelay(void *raw, uint32_t us) {
    static_cast<RpmhSimHw *>(raw)->totalDelayUs += us;
}

int auditWcdRd(void *raw, uint8_t addr, uint8_t reg, uint8_t *outVal) {
    auto *hw = static_cast<AuditHw *>(raw);
    REQUIRE(addr == TB376FC_DP_WCD_USBSS_I2C_ADDR);
    if (hw->wcdPage == TB376FC_DP_WCD_PAGE_CTRL) {
        if (reg == TB376FC_DP_WCD_REG_CTRL_80) { *outVal = hw->wcdP0_80; return 0; }
        if (reg == TB376FC_DP_WCD_REG_CTRL_81) { *outVal = hw->wcdP0_81; return 0; }
        *outVal = 0U;
        return 0;
    }
    REQUIRE(hw->wcdPage == TB376FC_DP_WCD_PAGE_SWITCH);
    if (reg == TB376FC_DP_WCD_REG_STANDBY) { *outVal = hw->wcdP4_19; return 0; }
    if (reg == TB376FC_DP_WCD_REG_SW_ENABLE) { *outVal = hw->wcdP4_03; return 0; }
    if (reg == TB376FC_DP_WCD_REG_SW_SELECT0) { *outVal = hw->wcdP4_04; return 0; }
    if (reg == TB376FC_DP_WCD_REG_SW_STATUS1) {
        if ((hw->wcdP4_03 & 0x60U) == 0x60U) {
            *outVal = ((hw->wcdP4_04 & 0xc0U) == TB376FC_DP_WCD_SEL_CC1)
                ? TB376FC_DP_WCD_STATUS_CC1
                : (((hw->wcdP4_04 & 0xc0U) == TB376FC_DP_WCD_SEL_CC2) ? TB376FC_DP_WCD_STATUS_CC2 : 0U);
        } else {
            *outVal = 0U;
        }
        return 0;
    }
    *outVal = 0U;
    return 0;
}

int auditWcdWr(void *raw, uint8_t addr, uint8_t reg, uint8_t val) {
    auto *hw = static_cast<AuditHw *>(raw);
    hw->wcdI2cOps += 1U;
    REQUIRE(addr == TB376FC_DP_WCD_USBSS_I2C_ADDR);
    if (reg == TB376FC_DP_WCD_REG_PAGE_SEL) {
        hw->wcdPage = val;
        return 0;
    }
    if (hw->wcdPage == TB376FC_DP_WCD_PAGE_CTRL) {
        if (reg == TB376FC_DP_WCD_REG_CTRL_80) {
            hw->wcdP0_80 = val;
            if ((val & 0xe0U) == 0xe0U) hw->wcdSawPage0Enable = true;
        } else if (reg == TB376FC_DP_WCD_REG_CTRL_81) {
            hw->wcdP0_81 = val;
        }
        return 0;
    }
    REQUIRE(hw->wcdPage == TB376FC_DP_WCD_PAGE_SWITCH);
    if (reg == TB376FC_DP_WCD_REG_STANDBY) {
        hw->wcdP4_19 = val;
        if ((val & 0x10U) == 0U) hw->wcdSawStandbyClear = true;
    } else if (reg == TB376FC_DP_WCD_REG_SW_ENABLE) {
        REQUIRE((val & TB376FC_DP_WCD_DNDP_PRESERVE_MASK) == TB376FC_DP_WCD_DNDP_PRESERVE_MASK);
        hw->wcdP4_03 = val;
    } else if (reg == TB376FC_DP_WCD_REG_SW_SELECT0) {
        REQUIRE((val & TB376FC_DP_WCD_DNDP_PRESERVE_MASK) == TB376FC_DP_WCD_DNDP_PRESERVE_MASK);
        hw->wcdP4_04 = val;
    }
    return 0;
}

int auditRpmhVote(void *raw, uint32_t vrmAddr, uint32_t mv, bool en, uint32_t) {
    auto *hw = static_cast<AuditHw *>(raw);
    REQUIRE(tb376fc_dp_is_valid_rpmh_vote(vrmAddr, mv, en));
    if (vrmAddr == TB376FC_DP_RPMH_VRM_LDOB3_ADDR) {
        hw->ldob3Mv = mv;
        hw->ldob3En = en;
    } else if (vrmAddr == TB376FC_DP_RPMH_VRM_LDOB7_ADDR) {
        hw->ldob7Mv = mv;
        hw->ldob7En = en;
    }
    return 0;
}

int auditCb2Map(void *raw, uint32_t slot, const uint64_t *pages, uint32_t pageCount) {
    auto *hw = static_cast<AuditHw *>(raw);
    REQUIRE(slot < TB376FC_DP_CB2_EXT_SLOTS);
    if (pageCount == 0U) {
        if (hw->cb2UnmapCalls == 0U) {
            hw->delayAtFirstUnmap = hw->totalDelayUs;
        }
        // Verify DPU11 INTF_0 timing is ALREADY disabled before CB2 slot PTEs are torn down!
        if (hw->regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_TIMING_EN] == 0U &&
            hw->regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_MUX] == TB376FC_DP_INTF_MUX_UNBIND) {
            hw->sawQuiesceBeforeUnmap = true;
        }
        hw->cb2Slots[slot].mapped    = false;
        hw->cb2Slots[slot].pageCount = 0U;
        hw->cb2Slots[slot].pa0       = 0ULL;
        hw->cb2UnmapCalls += 1U;
        return 0;
    }
    if (hw->cb2FailNext) {
        hw->cb2FailNext = false;
        return hw->cb2FailCode;
    }
    REQUIRE(pages != nullptr && pageCount <= TB376FC_DP_EXT_MAX_PAGES_PER_SLOT);
    for (uint32_t i = 0U; i < pageCount; ++i) {
        REQUIRE(pages[i] != 0ULL && (pages[i] & 0xfffULL) == 0ULL && pages[i] < (UINT64_C(1) << 36));
        REQUIRE(!tb376fc_dp_is_forbidden_pa(pages[i], 4096ULL, true));
    }
    hw->cb2Slots[slot].mapped    = true;
    hw->cb2Slots[slot].pageCount = pageCount;
    hw->cb2Slots[slot].pa0       = pages[0];
    hw->cb2MapCalls += 1U;
    return 0;
}

// ============================================================================
// Suite 1: Silicon Cross-Audit — WCD939x, TLMM GPIO 60/61, QMP v420, 4nm-v1.1 PLL
// ============================================================================
void testSuite1SiliconPhyPllWcd() {
    AuditHw hw;
    Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, nullptr };
    Tb376fcDpI2cOps  i2c  = { &hw, auditWcdRd, auditWcdWr };

    // 1. WCD939x wakeup + Page 0 0x80/0x81 + Page 4 0x03/0x04/0x07 preserving D+/D- [4:3]
    uint8_t st07 = 0U;
    REQUIRE(tb376fc_dp_wcd_usbss_set_orientation(&i2c, TB376FC_OTG_CC_CC1, true, &st07) == TB376FC_DP_OK);
    REQUIRE(hw.wcdSawStandbyClear && hw.wcdSawPage0Enable);
    REQUIRE((hw.wcdP4_19 & 0x10U) == 0U);
    REQUIRE((hw.wcdP0_81 & 0x07U) == 0x01U && (hw.wcdP0_80 & 0xe0U) == 0xe0U);
    REQUIRE(st07 == TB376FC_DP_WCD_STATUS_CC1 && (hw.wcdP4_03 & 0x18U) == 0x18U);

    // 2. TLMM GPIO 60/61 upper-bit RMW + GPLL0 + all 5 QUP1 clocks + S3_RCGR ROOT_OFF recovery
    //    + GENI_IF_DISABLE_RO & GENI_FW_REVISION_RO[15:8] fail-closed gates + CMD_DFSR=1 skip!
    hw.regs[TB376FC_DP_GCC_QUP1_S3_RCGR_PA]          = UINT32_C(0x80000000); // ROOT_OFF!
    hw.regs[TB376FC_DP_GCC_QUP1_S3_RCGR_PA + 0x04ULL] = UINT32_C(0x00000100); // non-tcxo source!
    hw.regs[TB376FC_DP_GCC_QUP1_S3_CBCR_PA]          = UINT32_C(0x80000000); // CLK_OFF until S3_RCGR updated!
    hw.regs[TB376FC_DP_TLMM_GPIO60_PA]               = UINT32_C(0xdead0000);
    hw.regs[TB376FC_DP_TLMM_GPIO61_PA]               = UINT32_C(0xbeef0000);
    hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x064ULL]  = UINT32_C(0x00000000); // FIFO enabled
    hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x068ULL]  = UINT32_C(0x00000304); // Live TB376FC proto=3 (I2C) in [15:8]!
    REQUIRE(tb376fc_dp_geni_se3_enable_clocks_gpio(&mmio) == TB376FC_DP_OK);
    REQUIRE((hw.regs[TB376FC_DP_GCC_GPLL0_ENA_PA] & 1U) == 1U);
    REQUIRE((hw.regs[TB376FC_DP_GCC_APCS_VOTE1_PA] & UINT32_C(0x023c0000)) == UINT32_C(0x023c0000));
    REQUIRE((hw.regs[TB376FC_DP_GCC_QUP1_S3_RCGR_PA] & UINT32_C(0x80000001)) == 0U);
    REQUIRE((hw.regs[TB376FC_DP_GCC_QUP1_S3_RCGR_PA + 0x04ULL] & UINT32_C(0x700)) == 0U);
    REQUIRE((hw.regs[TB376FC_DP_GCC_QUP1_S3_CBCR_PA] & UINT32_C(0x80000000)) == 0U);
    REQUIRE(hw.regs[TB376FC_DP_TLMM_GPIO60_PA] == UINT32_C(0xdead2007));
    REQUIRE(hw.regs[TB376FC_DP_TLMM_GPIO61_PA] == UINT32_C(0xbeef2007));
    REQUIRE(hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x258ULL] == 0U);
    // Exact upstream i2c-qcom-geni.c 4x8 MSB-first packing (0x0007f8fe / 0x000ffefe) — NEVER UART LSB-first!
    REQUIRE(hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x260ULL] == UINT32_C(0x0007f8fe));
    REQUIRE(hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x264ULL] == UINT32_C(0x000ffefe));
    REQUIRE(hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x284ULL] == UINT32_C(0x0007f8fe));
    REQUIRE(hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x288ULL] == UINT32_C(0x000ffefe));
    REQUIRE(hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x048ULL] == UINT32_C(0x00000071));
    REQUIRE(hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x278ULL] == UINT32_C(0x00a02c1a));
    // Verify pre-configured SE3 SER_M_CLK_CFG/SCL_COUNTERS are preserved if already enabled
    hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x048ULL] = UINT32_C(0x00000021);
    hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x278ULL] = UINT32_C(0x00080814);
    REQUIRE(tb376fc_dp_geni_se3_enable_clocks_gpio(&mmio) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x048ULL] == UINT32_C(0x00000021));
    REQUIRE(hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x278ULL] == UINT32_C(0x00080814));
    // Verify CMD_DFSR=1 skips S3_RCGR update cleanly (no timeout!)
    hw.trace.clear();
    hw.regs[TB376FC_DP_GCC_QUP1_S3_DFSR_PA]          = UINT32_C(1);
    hw.regs[TB376FC_DP_GCC_QUP1_S3_RCGR_PA]          = UINT32_C(0x80000000);
    hw.regs[TB376FC_DP_GCC_QUP1_S3_RCGR_PA + 0x04ULL] = UINT32_C(0x00000100);
    REQUIRE(tb376fc_dp_geni_se3_enable_clocks_gpio(&mmio) == TB376FC_DP_OK);
    for (const auto &kv : hw.trace) {
        REQUIRE(kv.first != TB376FC_DP_GCC_QUP1_S3_RCGR_PA);
    }
    hw.regs[TB376FC_DP_GCC_QUP1_S3_DFSR_PA] = 0U;
    // CRITICAL TB376FC XPU/GSI SAFETY GATE: GENI_IF_DISABLE_RO=1 (GSI-only) MUST fail closed BEFORE DMA_MODE_EN/FIFO!
    hw.trace.clear();
    hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x064ULL] = UINT32_C(1);
    REQUIRE(tb376fc_dp_geni_se3_enable_clocks_gpio(&mmio) == TB376FC_DP_ERR_NOT_READY);
    for (const auto &kv : hw.trace) {
        REQUIRE(kv.first < TB376FC_DP_QUPV3_SE3_I2C_PA ||
                kv.first >= TB376FC_DP_QUPV3_SE3_I2C_PA + TB376FC_DP_QUPV3_SE3_I2C_SIZE);
    }
    hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x064ULL] = 0U;
    // Wrong GENI firmware protocol (proto=1 SPI instead of 3 I2C in [15:8]) MUST also fail closed BEFORE FIFO!
    hw.trace.clear();
    hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x068ULL] = UINT32_C(0x00000104);
    REQUIRE(tb376fc_dp_geni_se3_enable_clocks_gpio(&mmio) == TB376FC_DP_ERR_NOT_READY);
    for (const auto &kv : hw.trace) {
        REQUIRE(kv.first < TB376FC_DP_QUPV3_SE3_I2C_PA ||
                kv.first >= TB376FC_DP_QUPV3_SE3_I2C_PA + TB376FC_DP_QUPV3_SE3_I2C_SIZE);
    }
    hw.regs[TB376FC_DP_QUPV3_SE3_I2C_PA + 0x068ULL] = UINT32_C(0x00000304);

    // 2b. XPU-Safe Open-Drain TLMM GPIO 60/61 Bit-Bang I2C driving real WCD939x (0x0e):
    //     tests open-drain invariant, upper-bit preservation, clock stretch, stuck-SDA 9-pulse recovery,
    //     CC1/CC2/OFF orientation preserving D+/D- [4:3], NACK restore, and 0 touches to 0x00a8c000!
    {
        GpioI2cSimHw gsim;
        gsim.stuckSdaClocks = 5U;
        gsim.stretchReads   = 3U;
        Tb376fcDpMmioOps gMmio = { &gsim, gpioSimRd32, gpioSimWr32, nullptr, gpioSimDelay };
        Tb376fcDpI2cOps  gI2c  = { &gMmio, gpioSimI2cRd, gpioSimI2cWr };

        uint8_t bbSt07 = 0U;
        REQUIRE(tb376fc_dp_wcd_usbss_set_orientation(&gI2c, TB376FC_OTG_CC_CC1, true, &bbSt07) == TB376FC_DP_OK);
        REQUIRE(bbSt07 == TB376FC_DP_WCD_STATUS_CC1);
        REQUIRE(gsim.stuckClocksServed == 5U && gsim.stretchServed == 3U);
        REQUIRE(gsim.wcd.wcdSawStandbyClear && gsim.wcd.wcdSawPage0Enable);
        REQUIRE((gsim.wcd.wcdP4_03 & 0x18U) == 0x18U && (gsim.wcd.wcdP4_04 & 0x18U) == 0x18U);
        REQUIRE(gsim.sdaCfg == GpioI2cSimHw::kOrigSdaCfg && gsim.sclCfg == GpioI2cSimHw::kOrigSclCfg);

        REQUIRE(tb376fc_dp_wcd_usbss_set_orientation(&gI2c, TB376FC_OTG_CC_CC2, true, &bbSt07) == TB376FC_DP_OK);
        REQUIRE(bbSt07 == TB376FC_DP_WCD_STATUS_CC2 && (gsim.wcd.wcdP4_03 & 0x18U) == 0x18U);

        REQUIRE(tb376fc_dp_wcd_usbss_set_orientation(&gI2c, TB376FC_OTG_CC_NONE, false, &bbSt07) == TB376FC_DP_OK);
        REQUIRE((gsim.wcd.wcdP4_03 & 0x78U) == 0x18U); // SBU off, D+/D- preserved!

        // NACK to absent slave address 0x55 MUST fail cleanly AND restore original GPIO 60/61 CFG!
        uint8_t dummyVal = 0xaaU;
        REQUIRE(tb376fc_dp_gpio_i2c_write_reg8(&gMmio, 0x55U, 0x00U, 0x04U) == TB376FC_DP_ERR_I2C);
        REQUIRE(gsim.sdaCfg == GpioI2cSimHw::kOrigSdaCfg && gsim.sclCfg == GpioI2cSimHw::kOrigSclCfg);
        REQUIRE(tb376fc_dp_gpio_i2c_read_reg8(&gMmio, 0x55U, 0x07U, &dummyVal) == TB376FC_DP_ERR_I2C);
        REQUIRE(gsim.sdaCfg == GpioI2cSimHw::kOrigSdaCfg && gsim.sclCfg == GpioI2cSimHw::kOrigSclCfg);
        REQUIRE(gsim.totalMmioOps > 100U && gsim.totalDelayUs > 0U);

        // Defect #5 regression guard: if read32 fails in dpBbInit, dpBbRestore MUST NOT zero unsaved TLMM CFG!
        struct FailGpioCtx {
            uint64_t failReadPa = 0ULL;
            uint32_t sdaCfg = GpioI2cSimHw::kOrigSdaCfg;
            uint32_t sclCfg = GpioI2cSimHw::kOrigSclCfg;
            uint32_t sdaWrites = 0U;
            uint32_t sclWrites = 0U;
        } fg;
        auto fgRd = [](void *raw, uint64_t pa, uint32_t *outVal) -> int {
            auto *f = static_cast<FailGpioCtx *>(raw);
            if (pa == f->failReadPa) return -1;
            *outVal = (pa == TB376FC_DP_TLMM_GPIO60_PA) ? f->sdaCfg : f->sclCfg;
            return 0;
        };
        auto fgWr = [](void *raw, uint64_t pa, uint32_t val) -> int {
            auto *f = static_cast<FailGpioCtx *>(raw);
            if (pa == TB376FC_DP_TLMM_GPIO60_PA) { f->sdaCfg = val; f->sdaWrites += 1U; }
            if (pa == TB376FC_DP_TLMM_GPIO61_PA) { f->sclCfg = val; f->sclWrites += 1U; }
            return 0;
        };
        Tb376fcDpMmioOps fgMmio = { &fg, fgRd, fgWr, nullptr, nullptr };
        // Fail on GPIO 60 read -> 0 writes to GPIO 60 AND 0 writes to GPIO 61!
        fg.failReadPa = TB376FC_DP_TLMM_GPIO60_PA;
        REQUIRE(tb376fc_dp_gpio_i2c_write_reg8(&fgMmio, 0x0eU, 0x00U, 0x04U) == TB376FC_DP_ERR_MMIO);
        REQUIRE(fg.sdaWrites == 0U && fg.sclWrites == 0U);
        REQUIRE(fg.sdaCfg == GpioI2cSimHw::kOrigSdaCfg && fg.sclCfg == GpioI2cSimHw::kOrigSclCfg);
        // Fail on GPIO 61 read -> GPIO 60 restored to origSdaCfg, 0 writes to GPIO 61!
        fg.failReadPa = TB376FC_DP_TLMM_GPIO61_PA;
        REQUIRE(tb376fc_dp_gpio_i2c_read_reg8(&fgMmio, 0x0eU, 0x07U, &dummyVal) == TB376FC_DP_ERR_MMIO);
        REQUIRE(fg.sdaWrites == 1U && fg.sclWrites == 0U);
        REQUIRE(fg.sdaCfg == GpioI2cSimHw::kOrigSdaCfg && fg.sclCfg == GpioI2cSimHw::kOrigSclCfg);
    }

    // 2c. Oryon-Safe Apps RSC DRV2 (0x17a20000) v3.0 & v2.7 Active TCS Sender + Firewall:
    {
        // v3.0: Mark TCS0 busy (STAT=0), inject stale-IDLE CMD_STATUS (ISSUED && !COMPL) for 2 polls!
        RpmhSimHw rsim(true);
        const uint64_t tcs0Base = TB376FC_DP_RPMH_DRV2_PA + 0xd00ULL;
        const uint64_t tcs1Base = tcs0Base + 0x2a0ULL;
        rsim.regs[tcs0Base + rsim.statOff()] = 0U; // TCS0 busy -> must pick TCS1!
        rsim.staleCmdStatPolls = 2U;
        Tb376fcDpMmioOps rMmio = { &rsim, rpmhSimRd32, rpmhSimWr32, nullptr, rpmhSimDelay };

        // Stock Android apps_rsc-drv-2.log 1-cmd VRM voting:
        //   Separate 1-cmd Active TCS transactions for VOLT (+0x00) -> 200 us -> MODE (+0x08) -> 200 us -> ENABLE (+0x04 = 1)!
        REQUIRE(tb376fc_dp_rpmh_vote_vrm_mmio(
                    &rMmio, TB376FC_DP_RPMH_VRM_LDOB7_ADDR, 1800U, true, TB376FC_DP_RPMH_VRM_MODE_HPM) == TB376FC_DP_OK);
        REQUIRE(rsim.lastTriggeredTcs == 1U && rsim.triggerCount == 3U);
        REQUIRE(rsim.batchSizes.size() == 3U &&
                rsim.batchSizes[0] == 1U && rsim.batchSizes[1] == 1U && rsim.batchSizes[2] == 1U);
        REQUIRE(rsim.triggerDelays[1] >= rsim.triggerDelays[0] + 200U);  // Mandatory 200 us VOLT -> MODE!
        REQUIRE(rsim.triggerDelays[2] >= rsim.triggerDelays[1] + 200U);  // Mandatory 200 us MODE -> ENABLE!
        REQUIRE(rsim.delayAtFirstStatPoll >= rsim.delayAtTrigger + 20U); // Mandatory 20 us Oryon post-TRIGGER delay!
        REQUIRE(rsim.staleCmdStatPolls == 0U);                           // Waited for CMD_STATUS COMPL!
        REQUIRE(rsim.regs[tcs1Base + rsim.ctrlOff()] == 0U);             // tcs_tx_done cleared TRIGGER & SYNC!
        REQUIRE(rsim.regs[tcs1Base + rsim.cmdEnOff()] == 0U);            // tcs_tx_done cleared CMD_EN!
        REQUIRE(rsim.regs[tcs1Base + rsim.waitOff()] == 0U);             // tcs_tx_done cleared WAIT!
        REQUIRE(rsim.regs[TB376FC_DP_RPMH_DRV2_PA + 0xd00ULL] == UINT32_C(0x7)); // IRQ_EN restored!
        REQUIRE(rsim.committedCmds.size() == 3U);
        REQUIRE(rsim.committedCmds[0] == std::make_pair(TB376FC_DP_RPMH_VRM_LDOB7_ADDR + 0U, 1800U));
        REQUIRE(rsim.committedCmds[1] == std::make_pair(TB376FC_DP_RPMH_VRM_LDOB7_ADDR + 8U, TB376FC_DP_RPMH_VRM_MODE_HPM));
        REQUIRE(rsim.committedCmds[2] == std::make_pair(TB376FC_DP_RPMH_VRM_LDOB7_ADDR + 4U, 1U));

        // 1-cmd enable-only helper (whitelists ONLY LDOB3 & LDOB7, rejects shared LDOB2/LDOB4 with 0 triggers)
        REQUIRE(tb376fc_dp_rpmh_vote_vrm_enable_only_mmio(&rMmio, TB376FC_DP_RPMH_VRM_LDOB3_ADDR) == TB376FC_DP_OK);
        REQUIRE(rsim.triggerCount == 4U && rsim.batchSizes.back() == 1U);
        REQUIRE(rsim.committedCmds.back() == std::make_pair(TB376FC_DP_RPMH_VRM_LDOB3_ADDR + 4U, 1U));
        REQUIRE(tb376fc_dp_rpmh_vote_vrm_enable_only_mmio(&rMmio, TB376FC_DP_RPMH_FORBID_LDOB2_ADDR) == TB376FC_DP_ERR_FORBIDDEN_RAIL);
        REQUIRE(tb376fc_dp_rpmh_vote_vrm_enable_only_mmio(&rMmio, TB376FC_DP_RPMH_FORBID_LDOB4_ADDR) == TB376FC_DP_ERR_FORBIDDEN_RAIL);
        REQUIRE(rsim.triggerCount == 4U);

        // Boot-arg resolver tb376fc-dp-ldob3-mv: default=0 (skip), 1=enable-only, [912..950]=mV, else 0!
        REQUIRE(tb376fc_dp_resolve_ldob3_mv(false, 912U) == TB376FC_DP_RPMH_LDOB3_SKIP);
        REQUIRE(tb376fc_dp_resolve_ldob3_mv(true, 0U) == TB376FC_DP_RPMH_LDOB3_SKIP);
        REQUIRE(tb376fc_dp_resolve_ldob3_mv(true, 1U) == TB376FC_DP_RPMH_LDOB3_EN_ONLY);
        REQUIRE(tb376fc_dp_resolve_ldob3_mv(true, 880U) == TB376FC_DP_RPMH_LDOB3_SKIP);
        REQUIRE(tb376fc_dp_resolve_ldob3_mv(true, 911U) == TB376FC_DP_RPMH_LDOB3_SKIP);
        REQUIRE(tb376fc_dp_resolve_ldob3_mv(true, 912U) == 912U);
        REQUIRE(tb376fc_dp_resolve_ldob3_mv(true, 950U) == 950U);
        REQUIRE(tb376fc_dp_resolve_ldob3_mv(true, 951U) == TB376FC_DP_RPMH_LDOB3_SKIP);

        // Concurrent DRV2 RMW IRQ_EN preservation: if peer clears bit 2 while we hold TCS1,
        // our exit RMW MUST preserve bit 2 == 0 and restore ONLY our bit 1!
        rsim.peerIrqFlipMask = UINT32_C(1) << 2U;
        REQUIRE(tb376fc_dp_rpmh_vote_vrm_mmio(
                    &rMmio, TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 912U, true, TB376FC_DP_RPMH_VRM_MODE_HPM) == TB376FC_DP_OK);
        REQUIRE(rsim.regs[TB376FC_DP_RPMH_DRV2_PA + 0xd00ULL] == UINT32_C(0x3)); // Bit 2 preserved (0), bit 1 restored (1)!
        rsim.regs[TB376FC_DP_RPMH_DRV2_PA + 0xd00ULL] = UINT32_C(0x7);

        // QUP1/CN0/SN0 BCM active batch on v3.0
        const uint32_t bcmAddrs[3] = {
            TB376FC_DP_RPMH_BCM_QUP1_ADDR, TB376FC_DP_RPMH_BCM_CN0_ADDR, TB376FC_DP_RPMH_BCM_SN0_ADDR
        };
        const uint32_t bcmDatas[3] = { UINT32_C(0x60000001), UINT32_C(0x60000001), UINT32_C(0x60000001) };
        REQUIRE(tb376fc_dp_rpmh_send_active_batch(&rMmio, bcmAddrs, bcmDatas, 3U) == TB376FC_DP_OK);
        REQUIRE(rsim.triggerCount == 8U && rsim.committedCmds.size() == 10U);

        // Stale bootloader TRIGGER=1 fallback: all 3 slots IDLE with TRIGGER=1 -> reclaims slot 0 after 1 ms!
        {
            RpmhSimHw staleSim(true);
            for (uint32_t t = 0U; t < 3U; ++t) {
                const uint64_t tb = TB376FC_DP_RPMH_DRV2_PA + 0xd00ULL + (static_cast<uint64_t>(t) * 0x2a0ULL);
                staleSim.regs[tb + staleSim.statOff()] = 1U;
                staleSim.regs[tb + staleSim.ctrlOff()] = (UINT32_C(1) << 24U) | (UINT32_C(1) << 16U);
            }
            Tb376fcDpMmioOps sMmio = { &staleSim, rpmhSimRd32, rpmhSimWr32, nullptr, rpmhSimDelay };
            REQUIRE(tb376fc_dp_rpmh_send_active_batch(&sMmio, bcmAddrs, bcmDatas, 3U) == TB376FC_DP_OK);
            REQUIRE(staleSim.lastTriggeredTcs == 0U && staleSim.triggerCount == 1U);
            REQUIRE(staleSim.triggerDelays[0] >= 1000U); // Waited 100*10 us before reclaiming stale-TRIGGER slot!
        }

        // Firewall checks: reject disabling LDOB3/LDOB7, bad voltages, and touching LDOB2/LDOB4 with 0 triggers!
        const uint32_t trigBefore = rsim.triggerCount;
        REQUIRE(tb376fc_dp_rpmh_vote_vrm_mmio(&rMmio, TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 912U, false, 7U) == TB376FC_DP_ERR_FORBIDDEN_RAIL);
        REQUIRE(tb376fc_dp_rpmh_vote_vrm_mmio(&rMmio, TB376FC_DP_RPMH_VRM_LDOB7_ADDR, 1800U, false, 7U) == TB376FC_DP_ERR_FORBIDDEN_RAIL);
        REQUIRE(tb376fc_dp_rpmh_vote_vrm_mmio(&rMmio, TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 880U, true, 7U) == TB376FC_DP_ERR_FORBIDDEN_RAIL);
        REQUIRE(tb376fc_dp_rpmh_vote_vrm_mmio(&rMmio, TB376FC_DP_RPMH_VRM_LDOB3_ADDR, 1200U, true, 7U) == TB376FC_DP_ERR_FORBIDDEN_RAIL);
        REQUIRE(tb376fc_dp_rpmh_vote_vrm_mmio(&rMmio, TB376FC_DP_RPMH_FORBID_LDOB2_ADDR, 880U, true, 7U) == TB376FC_DP_ERR_FORBIDDEN_RAIL);
        REQUIRE(tb376fc_dp_rpmh_vote_vrm_mmio(&rMmio, TB376FC_DP_RPMH_FORBID_LDOB4_ADDR, 1200U, true, 7U) == TB376FC_DP_ERR_FORBIDDEN_RAIL);
        REQUIRE(rsim.triggerCount == trigBefore);

        // v2.7 RSC_ID fallback support (stride=0x14, cmdStat=+0x3c, 3x 1-cmd VRM)
        RpmhSimHw rsim27(false);
        Tb376fcDpMmioOps rMmio27 = { &rsim27, rpmhSimRd32, rpmhSimWr32, nullptr, rpmhSimDelay };
        REQUIRE(tb376fc_dp_rpmh_vote_vrm_mmio(
                    &rMmio27, TB376FC_DP_RPMH_VRM_LDOB7_ADDR, 1800U, true, TB376FC_DP_RPMH_VRM_MODE_HPM) == TB376FC_DP_OK);
        REQUIRE(rsim27.triggerCount == 3U && rsim27.committedCmds.size() == 3U);
    }

    // 2d. tb376fc_dp_enable_aux_clocks MDSS/USB30 GDSC & CFG_NOC fail-closed checks + pipe_clk BRANCH_HALT_SKIP!
    {
        AuditHw clkHw;
        Tb376fcDpMmioOps clkMmio = { &clkHw, auditRd32, auditWr32, nullptr, nullptr };
        // MDSS core GDSC OFF -> fail-closed TB376FC_DP_ERR_NOT_READY
        clkHw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDSS_GDSC_OFF] = 0U;
        REQUIRE(tb376fc_dp_enable_aux_clocks(&clkMmio, true) == TB376FC_DP_ERR_NOT_READY);
        clkHw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDSS_GDSC_OFF] = (UINT32_C(1) << 31);
        // USB30 GDSC OFF -> fail-closed TB376FC_DP_ERR_NOT_READY
        clkHw.regs[TB376FC_DP_GCC_USB30_GDSC_PA] = 0U;
        REQUIRE(tb376fc_dp_enable_aux_clocks(&clkMmio, true) == TB376FC_DP_ERR_NOT_READY);
        clkHw.regs[TB376FC_DP_GCC_USB30_GDSC_PA] = (UINT32_C(1) << 31);
        // GCC_CFG_NOC_USB3 CLK_OFF=1 -> fail-closed TB376FC_DP_ERR_NOT_READY
        clkHw.regs[TB376FC_DP_GCC_CFG_NOC_USB3_PA] = (UINT32_C(1) << 31);
        REQUIRE(tb376fc_dp_enable_aux_clocks(&clkMmio, true) == TB376FC_DP_ERR_NOT_READY);
        clkHw.regs[TB376FC_DP_GCC_CFG_NOC_USB3_PA] = 0U;
        // 4-lane mode: AUX_SRC recovered to bi_tcxo preserving HW_CLK_CTRL BIT(20) + ROOT_EN toggled around UPDATE,
        //              PIPE_MUX=2 + PIPE_CBCR|=1 (BRANCH_HALT_SKIP even with CLK_OFF=1!)
        clkHw.trace.clear();
        clkHw.regs[TB376FC_DP_GCC_USB3_PHY_AUX_SRC_PA]           = UINT32_C(0x80000000); // ROOT_OFF!
        clkHw.regs[TB376FC_DP_GCC_USB3_PHY_AUX_SRC_PA + 0x04ULL] = UINT32_C(0x00100100); // HW_CLK_CTRL BIT(20) + bad src!
        clkHw.regs[TB376FC_DP_GCC_USB3_PIPE_CBCR_PA]             = (UINT32_C(1) << 31);  // stays CLK_OFF=1!
        REQUIRE(tb376fc_dp_enable_aux_clocks(&clkMmio, true) == TB376FC_DP_OK);
        REQUIRE((clkHw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_AHB_CBCR_OFF] & 1U) == 1U);
        REQUIRE(clkHw.regs[TB376FC_DP_GCC_USB3_PHY_AUX_SRC_PA + 0x04ULL] == UINT32_C(0x00100001)); // HW_CLK_CTRL preserved!
        REQUIRE((clkHw.regs[TB376FC_DP_GCC_USB3_PHY_AUX_SRC_PA] & UINT32_C(0x3)) == 0U);           // UPDATE & ROOT_EN cleared!
        bool sawRootEnOnAuxSrc = false;
        for (const auto &kv : clkHw.trace) {
            if (kv.first == TB376FC_DP_GCC_USB3_PHY_AUX_SRC_PA && (kv.second & UINT32_C(0x3)) == UINT32_C(0x3)) {
                sawRootEnOnAuxSrc = true;
            }
        }
        REQUIRE(sawRootEnOnAuxSrc);
        REQUIRE(clkHw.regs[TB376FC_DP_GCC_USB3_PIPE_MUX_PA] == 2U);
        REQUIRE((clkHw.regs[TB376FC_DP_GCC_USB3_PIPE_CBCR_PA] & 1U) == 1U);
        // 2-lane USB3 concurrent mode with live USB3 SS (PIPE_CBCR already enabled): MUST NOT touch PIPE_MUX or PIPE_CBCR!
        clkHw.trace.clear();
        clkHw.regs[TB376FC_DP_GCC_USB3_PIPE_MUX_PA]  = 0U;
        clkHw.regs[TB376FC_DP_GCC_USB3_PIPE_CBCR_PA] = 1U;
        REQUIRE(tb376fc_dp_enable_aux_clocks(&clkMmio, false) == TB376FC_DP_OK);
        REQUIRE(clkHw.regs[TB376FC_DP_GCC_USB3_PIPE_MUX_PA] == 0U);
        REQUIRE(clkHw.regs[TB376FC_DP_GCC_USB3_PIPE_CBCR_PA] == 1U);
        for (const auto &kv : clkHw.trace) {
            REQUIRE(kv.first != TB376FC_DP_GCC_USB3_PIPE_MUX_PA && kv.first != TB376FC_DP_GCC_USB3_PIPE_CBCR_PA);
        }
        // 2-lane MF cold UEFI HS-only boot (PIPE_CBCR == 0): MUST park PIPE_MUX=2 & enable PIPE_CBCR!
        clkHw.regs[TB376FC_DP_GCC_USB3_PIPE_MUX_PA]  = 0U;
        clkHw.regs[TB376FC_DP_GCC_USB3_PIPE_CBCR_PA] = (UINT32_C(1) << 31); // CLK_ENABLE=0, CLK_OFF=1
        REQUIRE(tb376fc_dp_enable_aux_clocks(&clkMmio, false) == TB376FC_DP_OK);
        REQUIRE(clkHw.regs[TB376FC_DP_GCC_USB3_PIPE_MUX_PA] == 2U);
        REQUIRE((clkHw.regs[TB376FC_DP_GCC_USB3_PIPE_CBCR_PA] & 1U) == 1U);
    }

    // 3. QMP v420 PHY MODE (+0x1c) & SPARE0 (+0xc8) for CC1-4L and CC2-2L
    REQUIRE(tb376fc_dp_phy_v420_aux_setup(&mmio, TB376FC_OTG_CC_CC1, 4U, false) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_MODE] == 0x5cU);
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_SPARE0] == 0x14U);
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_AUX_CFG0 + 8U] == 0xa4U);

    REQUIRE(tb376fc_dp_phy_v420_aux_setup(&mmio, TB376FC_OTG_CC_CC2, 2U, true) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_MODE] == 0x4cU);
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_SPARE0] == 0x22U);

    // 3b. Exact msm_drm.ko dp_catalog_ctrl_late_phy_init@0x1418c matrix (1L/2L/4L x CC1/CC2)
    struct LatePhyCase { uint8_t lanes; bool flip; uint32_t tx0Hz, tx0Bias, tx1Hz, tx1Bias; };
    const LatePhyCase lpCases[6] = {
        { 4U, false, 0x10U, 0x3fU, 0x10U, 0x3fU },
        { 4U, true,  0x10U, 0x3fU, 0x10U, 0x3fU },
        { 2U, false, 0x10U, 0x15U, 0x10U, 0x3fU },
        { 2U, true,  0x10U, 0x3fU, 0x10U, 0x15U },
        { 1U, false, 0x10U, 0x15U, 0x13U, 0x3eU },
        { 1U, true,  0x13U, 0x3eU, 0x10U, 0x15U },
    };
    for (const auto &lc : lpCases) {
        hw.phyCfgTrace.clear();
        REQUIRE(tb376fc_dp_phy_v420_late_init(&mmio, lc.lanes, lc.flip) == TB376FC_DP_OK);
        REQUIRE(hw.regs[TB376FC_DP_TX0_PA + TB376FC_DP_TX_HIGHZ_DRVR_EN] == lc.tx0Hz);
        REQUIRE(hw.regs[TB376FC_DP_TX0_PA + TB376FC_DP_TX_TRANSCEIVER_BIAS_EN] == lc.tx0Bias);
        REQUIRE(hw.regs[TB376FC_DP_TX1_PA + TB376FC_DP_TX_HIGHZ_DRVR_EN] == lc.tx1Hz);
        REQUIRE(hw.regs[TB376FC_DP_TX1_PA + TB376FC_DP_TX_TRANSCEIVER_BIAS_EN] == lc.tx1Bias);
        REQUIRE(hw.phyCfgTrace.size() == 2U && hw.phyCfgTrace[0] == 0x18U && hw.phyCfgTrace[1] == 0x19U);
        REQUIRE(hw.regs[TB376FC_DP_TX0_PA + TB376FC_DP_TX_LANE_MODE_1] == 0x0aU);
        REQUIRE(hw.regs[TB376FC_DP_TX1_PA + TB376FC_DP_TX_LANE_MODE_1] == 0x0aU);
        REQUIRE(hw.regs[TB376FC_DP_TX0_PA + TB376FC_DP_TX_DRV_LVL] == 0x27U);
        REQUIRE(hw.regs[TB376FC_DP_TX1_PA + TB376FC_DP_TX_EMP_POST1_LVL] == 0x20U);
    }

    // 4. Exact msm_drm.ko 4nm-v1.1 table_A (pll_params_v1_1 @ .rodata+0x68234, 38.4 MHz refclk,
    //    verified byte-for-byte against golden Android drm_dp.log L52-113 on TB376FC!)
    struct PllExpect {
        uint32_t rateKhz;
        uint32_t vcoKhz;
        uint32_t hsDiv;
        uint8_t  hsSel;
        uint8_t  decStart;
        uint32_t divFrac;
        uint8_t  vcoDiv;
        uint32_t vcoDivClkKhz;
        uint8_t  raw[22];
    };
    const PllExpect exp[4] = {
        { TB376FC_DP_RATE_RBR_KHZ,  8100000U, 5U, 0x05U, 0x34U, 0x0bc000U, 1U,  810000U,
          { 0x05U, 0x3fU, 0x00U, 0x04U, 0x01U, 0x34U, 0x00U, 0xc0U, 0x0bU, 0x37U, 0x04U,
            0x92U, 0x01U, 0x6bU, 0x02U, 0x71U, 0x0cU, 0x0fU, 0x0aU, 0x0fU, 0x0cU, 0x0cU } },
        { TB376FC_DP_RATE_HBR_KHZ,  8100000U, 3U, 0x03U, 0x34U, 0x0bc000U, 1U, 1350000U,
          { 0x03U, 0x3fU, 0x00U, 0x08U, 0x01U, 0x34U, 0x00U, 0xc0U, 0x0bU, 0x07U, 0x07U,
            0x92U, 0x01U, 0x6bU, 0x02U, 0x71U, 0x0cU, 0x0fU, 0x0aU, 0x0fU, 0x0cU, 0x0cU } },
        { TB376FC_DP_RATE_HBR2_KHZ, 10800000U, 2U, 0x01U, 0x46U, 0x050000U, 2U, 1350000U,
          { 0x01U, 0x3fU, 0x00U, 0x08U, 0x02U, 0x46U, 0x00U, 0x00U, 0x05U, 0x0fU, 0x0eU,
            0x18U, 0x02U, 0x6bU, 0x02U, 0x97U, 0x10U, 0x0fU, 0x0aU, 0x0fU, 0x0cU, 0x0cU } },
        { TB376FC_DP_RATE_HBR3_KHZ, 8100000U, 1U, 0x00U, 0x34U, 0x0bc000U, 0U, 1350000U,
          { 0x00U, 0x3fU, 0x00U, 0x08U, 0x00U, 0x34U, 0x00U, 0xc0U, 0x0bU, 0x17U, 0x15U,
            0x92U, 0x01U, 0x6bU, 0x02U, 0x71U, 0x0cU, 0x0fU, 0x0aU, 0x0fU, 0x0cU, 0x0cU } },
    };
    for (int i = 0; i < 4; ++i) {
        Tb376fcDpPll4nmConfig cfg;
        REQUIRE(tb376fc_dp_pll_4nm_calc(exp[i].rateKhz, &cfg) == TB376FC_DP_OK);
        REQUIRE(cfg.vcoRateKhz == exp[i].vcoKhz);
        REQUIRE(cfg.hsclkDiv == exp[i].hsDiv);
        REQUIRE(cfg.hsclkSel == exp[i].hsSel);
        REQUIRE(cfg.decStart == exp[i].decStart);
        REQUIRE(cfg.divFracStart == exp[i].divFrac);
        REQUIRE(cfg.vcoDivCode == exp[i].vcoDiv);
        REQUIRE(cfg.vcoDivClkKhz == exp[i].vcoDivClkKhz);
        REQUIRE(std::memcmp(cfg.rawRegs, exp[i].raw, 22U) == 0);
        REQUIRE(tb376fc_dp_pll_4nm_recalc_vco_khz(&cfg) == exp[i].vcoKhz);

        hw.phyCfgTrace.clear();
        REQUIRE(tb376fc_dp_pll_4nm_configure(&mmio, &cfg) == TB376FC_DP_OK);

        // Verify exact dp_pll_prepare@4c7b8 DP_PHY_CFG sequence: 0x01 -> 0x05 -> 0x01 -> 0x09 -> 0x19
        REQUIRE(hw.phyCfgTrace.size() == 5U);
        REQUIRE(hw.phyCfgTrace[0] == 0x01U && hw.phyCfgTrace[1] == 0x05U &&
                hw.phyCfgTrace[2] == 0x01U && hw.phyCfgTrace[3] == 0x09U &&
                hw.phyCfgTrace[4] == 0x19U);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_RESETSM_CNTRL] == 0x20U);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_HSCLK_SEL] == exp[i].hsSel);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_DEC_START] == exp[i].decStart);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_DIV_FRAC_START1] == exp[i].raw[6]);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_DIV_FRAC_START2] == exp[i].raw[7]);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_DIV_FRAC_START3] == exp[i].raw[8]);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_LOCK_CMP1] == exp[i].raw[9]);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_LOCK_CMP2] == exp[i].raw[10]);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_LOCK_CMP_EN] == exp[i].raw[3]);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_PLL_IVCO] == 0x0fU);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_BG_TIMER] == 0x0aU);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_CORE_CLK_EN] == 0x0fU);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_BIN_VCOCAL_CMP1] == exp[i].raw[15]);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_BIN_VCOCAL_CMP2] == exp[i].raw[16]);
        REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_VCO_DIV] == exp[i].vcoDiv);
        REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_AUX_CFG0 + 8U] == 0xa4U);
        // Verify ALL golden Android drm_dp.log L88-111 TX0/TX1 lane init registers!
        REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_TX0_TX1_LANE_CTL] == 0x05U);
        REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_TX2_TX3_LANE_CTL] == 0x05U);
        const uint64_t txPAs[2] = { TB376FC_DP_TX0_PA, TB376FC_DP_TX1_PA };
        for (uint64_t tx : txPAs) {
            REQUIRE(hw.regs[tx + TB376FC_DP_TX_VMODE_CTRL1] == 0x40U);
            REQUIRE(hw.regs[tx + TB376FC_DP_TX_PRE_STALL_LDO_BOOST] == 0x30U);
            REQUIRE(hw.regs[tx + TB376FC_DP_TX_INTERFACE_SELECT] == 0x3bU);
            REQUIRE(hw.regs[tx + TB376FC_DP_TX_CLKBUF_ENABLE] == 0x0fU);
            REQUIRE(hw.regs[tx + TB376FC_DP_TX_RESET_TSYNC_EN] == 0x03U);
            REQUIRE(hw.regs[tx + TB376FC_DP_TX_TRAN_DRVR_EMP_EN] == 0x0fU);
            REQUIRE(hw.regs[tx + TB376FC_DP_TX_PARRATE_REC_DETECT] == 0x00U);
            REQUIRE(hw.regs[tx + TB376FC_DP_TX_INTERFACE_MODE] == 0x00U);
            REQUIRE(hw.regs[tx + TB376FC_DP_TX_RES_CODE_LANE_TX] == 0x0cU);
            REQUIRE(hw.regs[tx + TB376FC_DP_TX_RES_CODE_LANE_RX] == 0x0cU);
            REQUIRE(hw.regs[tx + TB376FC_DP_TX_BAND] == 0x04U);
        }
    }

    // 5. TX swing/pre-emphasis writes TX_DRV_LVL (+0x14) & TX_EMP_POST1_LVL (+0x0c) with | 0x20 enable bit
    const uint8_t sw[4] = { 1U, 1U, 1U, 1U };
    const uint8_t pr[4] = { 1U, 1U, 1U, 1U };
    REQUIRE(tb376fc_dp_phy_apply_tx_swing_pre(&mmio, TB376FC_DP_RATE_HBR2_KHZ, 4U, sw, pr) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_TX0_PA + TB376FC_DP_TX_DRV_LVL] == (0x19U | TB376FC_DP_TX_VX_PX_ENABLE_BIT));
    REQUIRE(hw.regs[TB376FC_DP_TX0_PA + TB376FC_DP_TX_EMP_POST1_LVL] == (0x0eU | TB376FC_DP_TX_VX_PX_ENABLE_BIT));
    REQUIRE(hw.regs[TB376FC_DP_TX1_PA + TB376FC_DP_TX_DRV_LVL] == (0x19U | TB376FC_DP_TX_VX_PX_ENABLE_BIT));
    REQUIRE(hw.regs[TB376FC_DP_TX1_PA + TB376FC_DP_TX_EMP_POST1_LVL] == (0x0eU | TB376FC_DP_TX_VX_PX_ENABLE_BIT));

    // 6. PLL disable powers down via DP_PHY_PD_CTL = 0x02
    REQUIRE(tb376fc_dp_pll_4nm_disable(&mmio) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_PD_CTL] == 0x02U);

    std::printf("  [PASS] Suite 1: Silicon audit WCD939x + GPIO60/61(0x2007) + QMP v420 + 4nm-v1.1 PLL table_A + TX0/TX1\n");
}

// ============================================================================
// Suite 2: Silicon Cross-Audit — DP AUX 3-bit Stride, DP Link, Audio SDP & TPG
// ============================================================================
void testSuite2SiliconAuxLinkAudioTpg() {
    AuditHw hw;
    Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, nullptr };

    REQUIRE(tb376fc_dp_aux_init(&mmio) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_AUX_PA + TB376FC_DP_AUX_LIMITS] == UINT32_C(0x0000ffff));

    // Verify DP AUX TRANS_CTRL has NUM_TR == 0 (bits [7:0] == 0) & GO == BIT(9), ACK == pending << 1 (BIT(4)),
    // TB376FC_DP_PHY_AUX_INTR_STATUS == 0x0e0 (v6.0 PHY), and non-zero dummy first DP_AUX_DATA read is discarded!
    REQUIRE(TB376FC_DP_PHY_AUX_INTR_STATUS == UINT32_C(0x0e0));
    hw.auxTransCtrlTrace.clear();
    hw.auxIntrAckTrace.clear();
    hw.auxDummyWord = UINT32_C(0xdead1000); // Bits [15:12] = 0x1 (would false-NACK if dummy read were parsed!)
    uint8_t dpcd[16] = {};
    REQUIRE(tb376fc_dp_aux_read_dpcd(&mmio, TB376FC_DPCD_REV, dpcd, 16U) == TB376FC_DP_OK);
    REQUIRE(dpcd[0] == 0x14U && dpcd[1] == TB376FC_DP_RATE_HBR3_CODE && dpcd[2] == (4U | 0x80U));
    bool sawGo = false;
    for (uint32_t tc : hw.auxTransCtrlTrace) {
        if ((tc & TB376FC_DP_AUX_TRANS_GO) != 0U) {
            sawGo = true;
            REQUIRE((tc & 0xffU) == 0U); // NUM_TR MUST be 0 (single transaction!)
            REQUIRE((tc & TB376FC_DP_AUX_TRANS_I2C) == 0U);
        }
    }
    REQUIRE(sawGo);
    REQUIRE(!hw.auxIntrAckTrace.empty());
    REQUIRE(hw.auxIntrAckTrace.back() == (TB376FC_DP_AUX_INTR_DONE << TB376FC_DP_AUX_INTR_ACK_SHIFT));
    // Verify PHY AUX_INTR_CLEAR (+0x58) sequence 0x1f -> 0x9f -> 0x00 and RX FIFO index mismatch reset/retry!
    REQUIRE(hw.auxPhyClrTrace.size() >= 3U);
    REQUIRE(hw.auxPhyClrTrace[hw.auxPhyClrTrace.size() - 3U] == 0x1fU &&
            hw.auxPhyClrTrace[hw.auxPhyClrTrace.size() - 2U] == 0x9fU &&
            hw.auxPhyClrTrace[hw.auxPhyClrTrace.size() - 1U] == 0x00U);
    const uint32_t resetsBefore = hw.auxCtrlResetCount;
    hw.injectBadFifoIdx = true;
    REQUIRE(tb376fc_dp_aux_read_dpcd(&mmio, TB376FC_DPCD_REV, dpcd, 4U) == TB376FC_DP_OK);
    REQUIRE(hw.auxCtrlResetCount == resetsBefore + 1U);
    // EDID read MUST NOT emit a non-standard len=0 trailing I2C STOP!
    uint8_t edidRawCheck[256] = {};
    size_t edidReadLen = 0U;
    hw.sawZeroLenI2c = false;
    REQUIRE(tb376fc_dp_aux_read_edid(&mmio, edidRawCheck, sizeof(edidRawCheck), &edidReadLen) == TB376FC_DP_OK);
    REQUIRE(edidReadLen == 256U && !hw.sawZeroLenI2c);

    // Verify DP Link Training follows exact msm_drm.ko dp_ctrl_on order:
    //   PLL -> DISPCC link_clk + link_intf_clk (0 writes to RO 0x0af08200!) -> late_phy_init ->
    //   DP_LINK_LANE_MAP (0x38=0xe4) + MAINLINK_CTRL (BIT(25) FB_SEL + EN) + MAINLINK_LEVELS (+0x44=5)
    //   + DP_STATE_CTRL (+0x04) == 0x00 (idle, TPS off) at end of link train (NOT premature SEND_VIDEO!)
    hw.trace.clear();
    Tb376fcDpPll4nmConfig pll;
    Tb376fcDpLinkTrainResult tr;
    REQUIRE(tb376fc_dp_link_train(&mmio, TB376FC_DP_RATE_HBR3_CODE, 4U, 4U, &pll, &tr) == TB376FC_DP_OK);
    REQUIRE(tr.trainedRateCode == TB376FC_DP_RATE_HBR3_CODE && tr.trainedLanes == 4U);
    REQUIRE(hw.dpcd[TB376FC_DPCD_MAIN_LINK_CODING_SET] == 0x01U); // ANSI 8b/10b (golden drm_dp_aux.log L46)
    REQUIRE(TB376FC_DP_LINK_STATE_SEND_VIDEO == UINT32_C(0x80));
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == UINT32_C(0x00));
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_LANE_MAP] == UINT32_C(0x000000e4));
    REQUIRE((hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_LEVELS] & 0x1fU) == 5U);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_CTRL] ==
            (TB376FC_DP_LINK_MAINLINK_EN_BIT | TB376FC_DP_LINK_MAINLINK_FB_SEL));
    {
        size_t idxLinkCbcr = hw.trace.size();
        size_t idxLinkIntf = hw.trace.size();
        size_t idxLatePhy  = hw.trace.size();
        size_t idxFirstDpLink = hw.trace.size();
        for (size_t i = 0U; i < hw.trace.size(); ++i) {
            const uint64_t pa = hw.trace[i].first;
            // RO disp_cc_mdss_dptx0_link_div_clk_src (0x0af08200) MUST NOT be written!
            REQUIRE(pa != TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_DIV_OFF);
            if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_CBCR_OFF && idxLinkCbcr == hw.trace.size()) {
                idxLinkCbcr = i;
            }
            if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_INTF_OFF && idxLinkIntf == hw.trace.size()) {
                idxLinkIntf = i;
            }
            if (pa == TB376FC_DP_TX0_PA + TB376FC_DP_TX_LANE_MODE_1 && idxLatePhy == hw.trace.size()) {
                idxLatePhy = i;
            }
            if (pa >= TB376FC_DP_LINK_PA && pa < TB376FC_DP_LINK_PA + TB376FC_DP_LINK_SIZE &&
                idxFirstDpLink == hw.trace.size()) {
                idxFirstDpLink = i;
            }
        }
        REQUIRE(idxLinkCbcr < idxFirstDpLink);
        REQUIRE(idxLinkIntf < idxFirstDpLink);
        REQUIRE(idxLatePhy  < idxFirstDpLink);
    }

    // Verify exact msm_drm.ko MSA, MVID/NVID (+0x10/+0x18), DP_CONFIGURATION_CTRL (+0x08),
    // exact Qualcomm TU solver (dp_tu_calculate), widebus DP_P0 +0x14 (DATABUS_WIDEN=0x10),
    // DP_P0 +0x7c (DTO_ACK=0), DP_P0 +0x84=0, and DP_LINK +0x180=0!
    Tb376fcDpEdidInfo edid;
    REQUIRE(tb376fc_dp_edid_parse(hw.edidRom.data(), hw.edidRom.size(), &edid) == TB376FC_DP_OK);
    Tb376fcDpTuConfig tu1080;
    REQUIRE(tb376fc_dp_calc_tu(&edid.modes[0], TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U, &tu1080) == TB376FC_DP_OK);
    REQUIRE(tu1080.tuSize == 32U && tu1080.dpTuReg == 31U && tu1080.validBoundary == 5U &&
            tu1080.boundaryModEn && tu1080.validLower == 4U && tu1080.upperCnt == 2U && tu1080.lowerCnt == 3U);
    hw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_DSC_DTO_CTRL] = TB376FC_DP_P0_DSC_DTO_ACK_BIT; // Prove cleared on stream on!
    REQUIRE(tb376fc_dp_program_msa_rate(&mmio, &edid.modes[0], TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U, true) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x008U] == UINT32_C(0x00004177)); // ((4-1)<<4)|(1<<8)|0x4007|0x40
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x010U] == UINT32_C(6007));       // round(148500 * 0x8000 / 810000)
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x018U] == UINT32_C(0x00008000)); // NVID = 0x8000
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x04cU] == tu1080.dpTuReg);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x030U] == tu1080.validBoundaryReg);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x034U] == tu1080.validBoundary2Reg);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_COMPRESSION_MODE] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_DSC_ENC_CFG] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_DSC_DTO] == 0U);
    REQUIRE((hw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_STREAM_CTRL] & 0x100U) == 0x100U);
    REQUIRE((hw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_INTF_CONFIG] & TB376FC_DP_P0_INTF_DATABUS_WIDEN) ==
            TB376FC_DP_P0_INTF_DATABUS_WIDEN);
    REQUIRE((hw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_DSC_DTO_CTRL] & TB376FC_DP_P0_DSC_DTO_ACK_BIT) == 0U);

    // 4K60 @ HBR3 4L 10bpc (enhanced=false): ratio = 594000*30/(810000*4*8) = 11/16 -> exact tu=32, vb=22, mod=0!
    REQUIRE(tb376fc_dp_program_msa_rate(&mmio, &edid.modes[1], TB376FC_DP_RATE_HBR3_KHZ, 4U, 10U, false) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x008U] == UINT32_C(0x00004237)); // ((4-1)<<4)|(2<<8)|0x4007
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x010U] == UINT32_C(24030));      // round(594000 * 0x8000 / 810000)
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x018U] == UINT32_C(0x00008000));
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x04cU] == UINT32_C(31));         // DP_TU = tu_size - 1 = 31 (tu=32)
    REQUIRE((hw.regs[TB376FC_DP_LINK_PA + 0x030U] & 0xffffU) == 22U);      // 11/16 * 32 = 22 exact!
    REQUIRE((hw.regs[TB376FC_DP_LINK_PA + 0x030U] >> 16U) >= 1U);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x034U] == 0U);                   // Exact integer -> no moderation needed

    // Verify stock msm_drm.ko DP Audio SDP/ACR/ECC parity encoding (+0x210, +0x228, +0x22c, +0x230..+0x2ac)
    hw.regs[TB376FC_DP_LINK_PA + 0x22cU] = UINT32_C(0x12340003); // SDP_CFG2 upper bits preserved, [1:0] cleared!
    hw.regs[TB376FC_DP_LINK_PA + 0x230U] = UINT32_C(0x0000abcd); // H1 lower 16 bits preserved!
    Tb376fcDpAudioConfig acfg = { TB376FC_DP_AUDIO_FMT_LPCM, 48000U, 2U, 16U, 0x00U };
    Tb376fcDpAudioTiming atm;
    REQUIRE(tb376fc_dp_audio_configure(&mmio, &acfg, &edid.modes[0], TB376FC_DP_RATE_HBR3_KHZ, 4U, &atm) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x228U] == UINT32_C(0x00100066)); // BIT(1)|BIT(2)|BIT(5)|BIT(6)|BIT(20)
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x22cU] == UINT32_C(0x12340000)); // [1:0] cleared via RMW!
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x210U] == UINT32_C(0x80004130)); // ACR_CTRL HBR3 (sel=3)
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x230U] == UINT32_C(0x6701abcd)); // TS H1 HB1=0x01, PB1=0x67, low16 kept
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x234U] == UINT32_C(0x33443517)); // TS H2/H3 HB2=0x17/PB2=0x35, HB3=0x44/PB3=0x33
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x240U] == UINT32_C(0xce020000)); // STREAM H1 HB1=0x02, PB1=0xce
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x244U] == UINT32_C(0x67010000)); // STREAM H3 ch-1=1, PB3=0x67
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x2a8U] == UINT32_C(0x84840000)); // INFOFRAME H1 HB1=0x84, PB1=0x84
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + 0x2acU] == UINT32_C(0x3344d71b)); // INFOFRAME H2/H3 HB2=0x1b/PB2=0xd7, HB3=0x44/PB3=0x33

    // Verify DP P0 TPG verified stock msm_drm.ko dp_panel_tpg_config@0x1f438 (widebus):
    //   ONLY hActive is shifted right by 1 (`lsr w8, w8, w9`), porches/hsync stay un-shifted!
    const auto &m0 = edid.modes[0];
    const uint32_t expHActiveTpg = m0.hActive >> 1U;
    const uint32_t expHTotalTpg  = m0.hBackPorch + m0.hFrontPorch + m0.hSyncWidth + expHActiveTpg;
    const uint32_t expHStart     = m0.hSyncWidth + m0.hBackPorch;
    const uint32_t expHEnd       = expHTotalTpg - m0.hFrontPorch - 1U;
    const uint32_t expVStart     = ((m0.vSyncWidth + m0.vBackPorch) * expHTotalTpg) + expHStart;
    const uint32_t expVEnd       = ((m0.vTotal - m0.vFrontPorch) * expHTotalTpg) - 1U - m0.hFrontPorch;
    REQUIRE(tb376fc_dp_tpg_enable(&mmio, &m0) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_TPG_HSYNC_CTL] == ((expHTotalTpg << 16U) | m0.hSyncWidth));
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x2cU] == expVStart);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x30U] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x34U] == expVEnd);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x38U] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x3cU] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x40U] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x44U] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x48U] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x4cU] == ((expHEnd << 16U) | expHStart));
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x50U] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x60U] == 0x100U);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x64U] == 0x5U);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x00U] == 1U);
    REQUIRE((hw.regs[TB376FC_DP_P0_PA + 0x10U] & 1U) == 1U);
    // SEND_VIDEO MUST return real TB376FC_DP_ERR_TIMEOUT if MAINLINK_READY[0] never asserts!
    hw.failMainlinkReady = true;
    REQUIRE(tb376fc_dp_send_video(&mmio) == TB376FC_DP_ERR_TIMEOUT);
    hw.failMainlinkReady = false;
    hw.sawSendVideoLinkReadyPolls = 0U;
    REQUIRE(tb376fc_dp_send_video(&mmio) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == TB376FC_DP_LINK_STATE_SEND_VIDEO);
    REQUIRE(hw.sawSendVideoLinkReadyPolls >= 1U);
    REQUIRE(tb376fc_dp_tpg_disable(&mmio) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x60U] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + 0x00U] == 0U);
    REQUIRE((hw.regs[TB376FC_DP_P0_PA + 0x10U] & 1U) == 0U);

    std::printf("  [PASS] Suite 2: Silicon audit DP AUX 3-bit stride + Link + Audio SDP + P0 TPG + SEND_VIDEO\n");
}

// ============================================================================
// Suite 3: Silicon Cross-Audit — DPU11 CTL_1/DMA_0..1/LM_2..3/INTF_0 & Isolation
// ============================================================================
void testSuite3SiliconDpu11Isolation() {
    AuditHw hw;
    Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };

    Tb376fcDpEdidInfo edid;
    REQUIRE(tb376fc_dp_edid_parse(hw.edidRom.data(), hw.edidRom.size(), &edid) == TB376FC_DP_OK);
    REQUIRE(edid.rawByteCount == 256U && std::memcmp(edid.rawBytes, hw.edidRom.data(), 256U) == 0);

    // 1. 1080p60 Single-LM: DMA_0=BIT(0) + QoS/CDP, LM_2 CONST_ALPHA=0x03ff0000,
    //    INTF_CONFIG2=0x10 (DSC BIT 23 MUST be 0!) + all 5+3 stock INTF timing regs!
    Tb376fcDpDpuTopology t1080;
    REQUIRE(tb376fc_dp_dpu_configure_pipeline(&mmio, &edid.modes[0], UINT64_C(0x90000000), 1920U * 4U, &t1080) == TB376FC_DP_OK);
    REQUIRE(!t1080.dualLm);
    REQUIRE(t1080.ctlFetchPipeActive == UINT32_C(0x1));
    REQUIRE((t1080.ctlFetchPipeActive & UINT32_C(0x00030000)) == 0U); // NEVER VIG0/VIG1!
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_TOP] == TB376FC_DP_CTL_TOP_ACTIVE_VID);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE] == UINT32_C(0x1));
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_INTF_MASTER] == TB376FC_DP_CTL_INTF0_BIT);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC_IMG_SIZE] == ((1080U << 16U) | 1920U));
    // DMA_0 QoS LUTs & CDP
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_DANGER_LUT] == TB376FC_DP_SSPP_DANGER_LUT_VAL);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SAFE_LUT] == TB376FC_DP_SSPP_SAFE_LUT_VAL);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_QOS_CTRL] == TB376FC_DP_SSPP_QOS_CTRL_VAL);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_CREQ_LUT_0] == TB376FC_DP_SSPP_CREQ_LUT_0_VAL);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_CREQ_LUT_1] == TB376FC_DP_SSPP_CREQ_LUT_1_VAL);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_CDP_CNTL_REC0] == TB376FC_DP_SSPP_CDP_CNTL_VAL);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_CDP_CNTL_REC1] == TB376FC_DP_SSPP_CDP_CNTL_VAL);
    // LM_2 CONST_ALPHA = 0x03ff0000 (opaque FG!) & BORDER_COLOR_0 = 0
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_CONST_ALPHA] == TB376FC_DP_LM_CONST_ALPHA_OPAQUE);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BORDER_COLOR_0] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + 0x40U] == 0x100U);
    // INTF_0 uncompressed RGB888 widebus (CONFIG2=0x11 = DATA_HCTL_EN|DATABUS_WIDEN, DSC BIT 23=0!)
    // + folded front porches + halved horizontal timings (sde_encoder_phys_vid_setup_timing_engine@0x89488)!
    const uint32_t hBpFold1080   = edid.modes[0].hBackPorch + edid.modes[0].hFrontPorch;
    const uint32_t vBpFold1080   = edid.modes[0].vBackPorch + edid.modes[0].vFrontPorch;
    const uint32_t hActDpu1080   = edid.modes[0].hActive >> 1U;
    const uint32_t hBpDpu1080    = hBpFold1080 >> 1U;
    const uint32_t hSwDpu1080    = edid.modes[0].hSyncWidth >> 1U;
    const uint32_t hTotDpu1080   = hActDpu1080 + hBpDpu1080 + hSwDpu1080;
    const uint32_t hStart1080    = hSwDpu1080 + hBpDpu1080;
    const uint32_t hEnd1080      = hStart1080 + hActDpu1080 - 1U;
    const uint32_t hCtl1080      = (hEnd1080 << 16U) | hStart1080;
    const uint32_t vStart1080    = ((edid.modes[0].vSyncWidth + vBpFold1080) * hTotDpu1080) + hStart1080;
    const uint32_t dispVEnd1080  = ((edid.modes[0].vSyncWidth + vBpFold1080 + edid.modes[0].vActive) * hTotDpu1080) - 1U;
    const uint32_t actVEnd1080   = vStart1080 + (edid.modes[0].vActive * hTotDpu1080) - 1U;
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + 0x25cU] == TB376FC_DP_INTF_MUX_PP2);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + 0x60U] == TB376FC_DP_INTF_CONFIG2_WIDEBUS);
    REQUIRE((hw.regs[TB376FC_DP_DPU_INTF0_PA + 0x60U] & UINT32_C(0x01800000)) == 0U);
    REQUIRE((hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_CONFIG] & TB376FC_DP_INTF_CONFIG_ACTIVE_EN) == TB376FC_DP_INTF_CONFIG_ACTIVE_EN);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_HSYNC_CTL] == ((hTotDpu1080 << 16U) | hSwDpu1080));
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_DISPLAY_V_START_F0] == vStart1080);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_DISPLAY_V_END_F0] == dispVEnd1080);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_ACTIVE_V_START_F0] == vStart1080);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_ACTIVE_V_END_F0] == actVEnd1080);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_ACTIVE_HCTL] == hCtl1080);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_DISPLAY_DATA_HCTL] == hCtl1080);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_ACTIVE_DATA_HCTL] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_BORDER_COLOR] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_UNDERFLOW_COLOR] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_HSYNC_SKEW] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + 0x80U] == 3U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + 0xa8U] == 3U);

    // 2. 4K60 Dual-LM: DMA_0|DMA_1 = 0x3 + QoS/CDP, LM_3 CONST_ALPHA = 0x03ff0000,
    //    MERGE_3D_1 = 0x03 (ENABLE|H_ROW_INTLEAVE!), INTF_CONFIG2 = 0x00000011 (uncompressed widebus!)
    Tb376fcDpDpuTopology t4k;
    REQUIRE(tb376fc_dp_dpu_configure_pipeline(&mmio, &edid.modes[1], UINT64_C(0x92000000), 3840U * 4U, &t4k) == TB376FC_DP_OK);
    REQUIRE(t4k.dualLm);
    REQUIRE(t4k.ctlFetchPipeActive == UINT32_C(0x3));
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE] == UINT32_C(0x3));
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA1_PA + TB376FC_DP_SSPP_DANGER_LUT] == TB376FC_DP_SSPP_DANGER_LUT_VAL);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA1_PA + TB376FC_DP_SSPP_CDP_CNTL_REC0] == TB376FC_DP_SSPP_CDP_CNTL_VAL);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + 0x60U] == TB376FC_DP_INTF_CONFIG2_WIDEBUS);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_BLEND0_CONST_ALPHA] == TB376FC_DP_LM_CONST_ALPHA_OPAQUE);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM3_PA + 0x40U] == 0x100U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_MERGE3D1_PA + TB376FC_DP_MERGE3D_MODE] == TB376FC_DP_MERGE3D_MODE_H_ROW);

    // 3. Quiesce cleanly unbinds INTF_MUX = 0x000f000f, clears MERGE_3D_1 = 0, clears CTL_1, & waits >= 25ms!
    hw.totalDelayUs = 0U;
    REQUIRE(tb376fc_dp_dpu_quiesce(&mmio, &t4k) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_TIMING_EN] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_MUX] == TB376FC_DP_INTF_MUX_UNBIND);
    REQUIRE(hw.regs[TB376FC_DP_DPU_MERGE3D1_PA + TB376FC_DP_MERGE3D_MODE] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_INTF_MASTER] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE] == 0U);
    REQUIRE(hw.totalDelayUs >= 25000U);

    // 4. Verify ZERO writes touched internal dual-DSI hardware!
    for (const auto &kv : hw.trace) {
        const uint64_t pa = kv.first;
        REQUIRE(!tb376fc_dp_is_forbidden_pa(pa, 4ULL, true));
        REQUIRE(tb376fc_dp_is_allowed_dpu_pa(pa, 4ULL));
    }

    std::printf("  [PASS] Suite 3: Silicon audit DPU11 CTL_1/DMA_0..1/LM_2..3/INTF_0 & internal isolation\n");
}

// ============================================================================
// Suite 4: Phase 3 External Display Core Lifecycle, Swap, CB2 LRU & Teardown
// ============================================================================
void testSuite4Phase3ExternalDisplayCore() {
    AuditHw hw;
    Tb376fcDpMmioOps   mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
    Tb376fcDpExtCb2Ops cb2  = { &hw, auditCb2Map };

    Tb376fcDpEdidInfo edid;
    REQUIRE(tb376fc_dp_edid_parse(hw.edidRom.data(), hw.edidRom.size(), &edid) == TB376FC_DP_OK);
    uint8_t uuid[16];
    tb376fc_dp_build_ext_uuid(&edid, UINT64_C(0x376fc00000000a5), uuid);

    Tb376fcDpExtDisplayState st;
    tb376fc_dp_ext_disp_init(&st);
    REQUIRE(st.isExternal && !st.connected && !st.powered && st.shownSlot == -1);

    // 1. Reject swap while disconnected
    Tb376fcDpExtSwapReq badReq = {};
    badReq.isBlank = true;
    REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &badReq));
    REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &badReq, &mmio, &cb2, nullptr) == TB376FC_DP_ERR_STATE);

    // 2. Connect 1080p60 monitor & verify UUID string, DPI, modes, isExternal
    REQUIRE(tb376fc_dp_ext_disp_connect(&st, &edid, &edid.modes[0], nullptr, uuid) == TB376FC_DP_OK);
    REQUIRE(st.connected && st.powered && st.isExternal);
    REQUIRE(st.width == 1920U && st.height == 1080U && st.refreshHz == 60U && st.dpi == 81U);
    REQUIRE(std::strlen(st.uuidStr) == 36U && st.uuidStr[8] == '-' && st.uuidStr[13] == '-' &&
            st.uuidStr[18] == '-' && st.uuidStr[23] == '-');
    REQUIRE(st.hotplugConnects == 1U);

    // 3. Build 5 distinct 1080p60 BGRA8888 surfaces (2025 4 KiB pages each = 8,294,400 B <= 32 MiB)
    constexpr uint32_t kStride = 1920U * 4U;
    constexpr uint64_t kAlloc  = static_cast<uint64_t>(kStride) * 1080ULL;
    constexpr uint32_t kPages  = static_cast<uint32_t>((kAlloc + 4095ULL) / 4096ULL);
    std::vector<uint64_t> pages[5];
    for (int s = 0; s < 5; ++s) {
        pages[s].resize(kPages);
        const uint64_t basePa = UINT64_C(0x880000000) + static_cast<uint64_t>(s) * UINT64_C(0x01000000);
        for (uint32_t p = 0U; p < kPages; ++p) {
            pages[s][p] = basePa + static_cast<uint64_t>(p) * 4096ULL;
        }
    }

    auto makeReq = [&](int idx, bool withPages) -> Tb376fcDpExtSwapReq {
        Tb376fcDpExtSwapReq r = {};
        r.surfaceKey  = UINT64_C(0xfffffff010000000) + static_cast<uint64_t>(idx) * 0x1000ULL;
        r.width       = 1920U;
        r.height      = 1080U;
        r.strideBytes = kStride;
        r.format      = (idx & 1) ? TB376FC_DP_EXT_FMT_BGRX8888 : TB376FC_DP_EXT_FMT_BGRA8888;
        r.planes      = 0U;
        r.allocBytes  = kAlloc;
        r.memLength   = static_cast<uint64_t>(kPages) * 4096ULL;
        r.isBlank     = false;
        r.pages       = withPages ? pages[idx].data() : nullptr;
        r.pageCount   = withPages ? kPages : 0U;
        return r;
    };

    // 4. Negative validation checks (bad format, planar, >32 MiB, undersized, forbidden PA in rdumpmem)
    {
        auto rBadFmt = makeReq(0, true); rBadFmt.format = UINT32_C(0x52476841); // 'RGhA'
        REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &rBadFmt));

        auto rPlanar = makeReq(0, true); rPlanar.planes = 2U;
        REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &rPlanar));

        auto rTooBig = makeReq(0, false); rTooBig.allocBytes = TB376FC_DP_CB2_EXT_SLOT_BYTES + 4096ULL;
        rTooBig.memLength = rTooBig.allocBytes;
        REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &rTooBig));

        std::vector<uint64_t> badPages = pages[0];
        badPages[10] = UINT64_C(0xfcc00000); // Inside forbidden rdumpmem [0xfc800000, 0xff400000)!
        auto rForbid = makeReq(0, true); rForbid.pages = badPages.data();
        REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &rForbid));
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rForbid, &mmio, &cb2, nullptr) == TB376FC_DP_ERR_FORBIDDEN_PA);
    }

    // 5. Submit 4 surfaces -> fills CB2 slots 0..3 [0x90000000..0x96000000]
    for (int s = 0; s < 4; ++s) {
        auto r = makeReq(s, true);
        REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &r));
        uint64_t iova = 0ULL;
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &r, &mmio, &cb2, &iova) == TB376FC_DP_OK);
        REQUIRE(iova == (TB376FC_DP_CB2_EXT_IOVA_BASE + static_cast<uint64_t>(s) * TB376FC_DP_CB2_EXT_SLOT_BYTES));
        REQUIRE(st.shownSlot == s);
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC0_ADDR] == static_cast<uint32_t>(iova));
    }
    REQUIRE(hw.cb2MapCalls == 4U && st.cb2Maps == 4U);

    // 6. Cache hit on surface 0 (even without re-walking pages!) -> 0 new CB2 maps!
    {
        auto rHit = makeReq(0, false);
        uint64_t iova = 0ULL;
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rHit, &mmio, &cb2, &iova) == TB376FC_DP_OK);
        REQUIRE(iova == TB376FC_DP_CB2_EXT_IOVA_BASE);
        REQUIRE(hw.cb2MapCalls == 4U && st.shownSlot == 0);
    }

    // 7. 5th surface evicts LRU slot (slot 1, NOT active shownSlot 0!)
    {
        auto r5 = makeReq(4, true);
        uint64_t iova = 0ULL;
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &r5, &mmio, &cb2, &iova) == TB376FC_DP_OK);
        REQUIRE(st.shownSlot == 1 && iova == UINT64_C(0x92000000));
        REQUIRE(hw.cb2MapCalls == 5U);
    }

    // 8. Blank swap + Power sleep/wake
    {
        Tb376fcDpExtSwapReq rBlank = {}; rBlank.isBlank = true;
        uint64_t iova = 1234ULL;
        REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &rBlank));
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rBlank, &mmio, &cb2, &iova) == TB376FC_DP_OK);
        REQUIRE(iova == 0ULL);

        REQUIRE(tb376fc_dp_ext_disp_set_power(&st, false) == TB376FC_DP_OK);
        REQUIRE(!st.powered);
        REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &rBlank));
        REQUIRE(tb376fc_dp_ext_disp_set_power(&st, true) == TB376FC_DP_OK);
        REQUIRE(st.powered);
    }

    // 9. Clean disconnect: quiesces CTL_1/INTF_0 + waits >=25ms drain BEFORE unmapping all 4 CB2 slots!
    hw.totalDelayUs = 0U;
    hw.delayAtFirstUnmap = 0U;
    REQUIRE(tb376fc_dp_ext_disp_disconnect(&st, &mmio, &cb2) == TB376FC_DP_OK);
    REQUIRE(!st.connected && !st.powered && st.shownSlot == -1);
    REQUIRE(st.cb2Unmaps == 4U && hw.cb2UnmapCalls == 4U && hw.sawQuiesceBeforeUnmap);
    REQUIRE(hw.delayAtFirstUnmap >= 25000U);
    for (int s = 0; s < 4; ++s) {
        REQUIRE(!hw.cb2Slots[s].mapped && st.slots[s].surfaceKey == 0ULL);
    }

    // 10. Hotplug reconnect at 4K UHD (3840x2160@60, dual-LM DMA_0 + DMA_1, 33,177,600 B = 8100 pages <= 32 MiB!)
    REQUIRE(tb376fc_dp_ext_disp_connect(&st, &edid, &edid.modes[1], nullptr, uuid) == TB376FC_DP_OK);
    REQUIRE(st.connected && st.dpuTopo.dualLm && st.dpuTopo.lmWidth == 1920U && st.hotplugConnects == 2U);
    constexpr uint32_t k4kStride = 3840U * 4U;
    constexpr uint64_t k4kAlloc  = static_cast<uint64_t>(k4kStride) * 2160ULL; // 33,177,600 B (8100 pages <= 8192!)
    constexpr uint32_t k4kPages  = static_cast<uint32_t>((k4kAlloc + 4095ULL) / 4096ULL);
    REQUIRE(k4kAlloc <= TB376FC_DP_CB2_EXT_SLOT_BYTES && k4kPages == 8100U);

    // Oversized padded 4K stride (16384 * 2160 = 35,389,440 B > 32 MiB) MUST be rejected cleanly!
    Tb376fcDpExtSwapReq r4kOver = {};
    r4kOver.surfaceKey = 1U; r4kOver.width = 3840U; r4kOver.height = 2160U;
    r4kOver.strideBytes = 16384U; r4kOver.format = TB376FC_DP_EXT_FMT_BGRA8888;
    r4kOver.allocBytes = 16384ULL * 2160ULL; r4kOver.memLength = r4kOver.allocBytes;
    REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &r4kOver));

    // Standard 4K60 dual-LM (8100 pages) succeeds cleanly programming DMA_0 + DMA_1 inside [0x90000000, 0x98000000)!
    std::vector<uint64_t> pages4k(k4kPages);
    for (uint32_t p = 0U; p < k4kPages; ++p) pages4k[p] = UINT64_C(0x890000000) + static_cast<uint64_t>(p) * 4096ULL;
    Tb376fcDpExtSwapReq r4k = {};
    r4k.surfaceKey = 0xfeedbeefULL; r4k.width = 3840U; r4k.height = 2160U;
    r4k.strideBytes = k4kStride; r4k.format = TB376FC_DP_EXT_FMT_BGRA8888;
    r4k.allocBytes = k4kAlloc; r4k.memLength = static_cast<uint64_t>(k4kPages) * 4096ULL;
    r4k.pages = pages4k.data(); r4k.pageCount = k4kPages;
    uint64_t iova4k = 0ULL;
    REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &r4k));
    REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &r4k, &mmio, &cb2, &iova4k) == TB376FC_DP_OK);
    REQUIRE(iova4k == TB376FC_DP_CB2_EXT_IOVA_BASE);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC0_ADDR] == static_cast<uint32_t>(iova4k));
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA1_PA + TB376FC_DP_SSPP_SRC0_ADDR] == static_cast<uint32_t>(iova4k + 1920U * 4U));

    // 11. RC3 (v8): QuartzCore DigitalOutMode (setDigitalOutMode + getBlock 0x41)!
    {
        // Initially connected to mode[1] (3840x2160 -> timingId=edid.modes[1].timingId, colorId=TB376FC_DP_EXT_COLOR_ID)
        const uint32_t tid0 = edid.modes[0].timingId;
        const uint32_t tid1 = edid.modes[1].timingId;
        uint32_t blk41[4] = { 0xdeadbeefU, 0xdeadbeefU, 0xdeadbeefU, 0xdeadbeefU };
        REQUIRE(tb376fc_dp_ext_disp_get_digital_out_block(&st, 0x41U, blk41, sizeof(blk41)) == TB376FC_DP_OK);
        REQUIRE(blk41[0] == 0U && blk41[1] == TB376FC_DP_EXT_COLOR_ID && blk41[2] == tid1);
        // Reject non-0x41 block & undersized buffer
        REQUIRE(tb376fc_dp_ext_disp_get_digital_out_block(&st, 0x42U, blk41, sizeof(blk41)) == TB376FC_DP_ERR_STATE);
        REQUIRE(tb376fc_dp_ext_disp_get_digital_out_block(&st, 0x41U, blk41, 8U) == TB376FC_DP_ERR_ARG);
        // Switch timingId tid1 (4K) -> tid0 (1080p60 preferred) cleanly updates width/height/dpuTopo & getBlock(0x41)!
        REQUIRE(tb376fc_dp_ext_disp_set_digital_out_mode(&st, &edid, TB376FC_DP_EXT_COLOR_ID, tid0) == TB376FC_DP_OK);
        REQUIRE(st.width == 1920U && st.height == 1080U && !st.dpuTopo.dualLm &&
                st.colorId == TB376FC_DP_EXT_COLOR_ID && st.timingId == tid0);
        REQUIRE(tb376fc_dp_ext_disp_get_digital_out_block(&st, 0x41U, blk41, sizeof(blk41)) == TB376FC_DP_OK);
        REQUIRE(blk41[1] == TB376FC_DP_EXT_COLOR_ID && blk41[2] == tid0);
        // Reject out-of-range colorId / unknown timingId
        REQUIRE(tb376fc_dp_ext_disp_set_digital_out_mode(&st, &edid, 99U, tid0) == TB376FC_DP_ERR_MODE);
        REQUIRE(tb376fc_dp_ext_disp_set_digital_out_mode(&st, &edid, TB376FC_DP_EXT_COLOR_ID, 9999U) == TB376FC_DP_ERR_MODE);
        // Zero args (0, 0) keeps current mode cleanly (QuartzCore unplug/noop safe!)
        REQUIRE(tb376fc_dp_ext_disp_set_digital_out_mode(&st, &edid, 0U, 0U) == TB376FC_DP_OK);
    }
    REQUIRE(tb376fc_dp_ext_disp_disconnect(&st, &mmio, &cb2) == TB376FC_DP_OK);
    // Disconnected: getBlock(0x41) returns {0, 0, 0}!
    {
        uint32_t blkOff[4] = { 1U, 2U, 3U, 4U };
        REQUIRE(tb376fc_dp_ext_disp_get_digital_out_block(&st, 0x41U, blkOff, sizeof(blkOff)) == TB376FC_DP_OK);
        REQUIRE(blkOff[1] == 0U && blkOff[2] == 0U);
    }

    std::printf("  [PASS] Suite 4: Phase 3 External Display Core lifecycle, swap, CB2 LRU, dual-LM & teardown\n");
}

// ============================================================================
// Suite 5: Unified Persistent Ring Log (OTGR src=DP) & tb376fc-dp=0 Inertness
// ============================================================================
void testSuite5OtgrRingAndInertGate() {
    AuditHw hw;
    Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, nullptr };
    Tb376fcDpI2cOps  i2c  = { &hw, auditWcdRd, auditWcdWr };
    Tb376fcDpRpmhOps rpmh = { &hw, auditRpmhVote };

    // 1. Default tb376fc-dp=0 -> 100% INERT: 0 MMIO, 0 I2C, 0 RPMh, 0 OTGR records!
    gRingLog.clear();
    Tb376fcDpController inertCtrl;
    tb376fc_dp_controller_init(&inertCtrl, TB376FC_DP_STAGE_OFF);
    Tb376fcDpAltModeEvent plug = { 0U, TB376FC_OTG_CC_CC1, 3U, 4U, false, true, false, 1U };
    REQUIRE(tb376fc_dp_process_altmode_event(&inertCtrl, &plug, &mmio, &i2c, &rpmh,
                                             TB376FC_DP_CB2_EXT_IOVA_BASE, 1920U * 4U) == TB376FC_DP_ERR_INERT);
    REQUIRE(hw.trace.empty() && gRingLog.empty() && !hw.ldob3En && !hw.wcdSawStandbyClear);

    // 2. Idle boot-time DP disconnect (ADSP PAN EN initial disconnect) must NOT touch WCD939x I2C!
    Tb376fcDpController ctrl;
    tb376fc_dp_controller_init(&ctrl, TB376FC_DP_STAGE_EXT_DISPLAY);
    const uint32_t wcdOpsBeforeIdle = hw.wcdI2cOps;
    Tb376fcDpAltModeEvent idleDisc = { 0U, TB376FC_OTG_CC_NONE, 0U, 0U, false, false, false, 0U };
    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &idleDisc, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_OK);
    REQUIRE(hw.wcdI2cOps == wcdOpsBeforeIdle);

    // 3. Strict Stage 1 (tb376fc-dp=1) isolation: WCD939x + QMP AUX + DPCD + EDID ONLY!
    //    ZERO DP_LINK, ZERO DP_P0, ZERO DISPCC_LINK/PIXEL, ZERO DPU11, ZERO ExtDisp!
    {
        AuditHw s1Hw;
        Tb376fcDpMmioOps s1Mmio = { &s1Hw, auditRd32, auditWr32, nullptr, nullptr };
        Tb376fcDpI2cOps  s1I2c  = { &s1Hw, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps s1Rpmh = { &s1Hw, auditRpmhVote };
        Tb376fcDpController s1Ctrl;
        tb376fc_dp_controller_init(&s1Ctrl, TB376FC_DP_STAGE_AUX_EDID);
        gRingLog.clear();
        REQUIRE(tb376fc_dp_process_altmode_event(&s1Ctrl, &plug, &s1Mmio, &s1I2c, &s1Rpmh,
                                                 TB376FC_DP_CB2_EXT_IOVA_BASE, 1920U * 4U) == TB376FC_DP_OK);
        REQUIRE(s1Ctrl.active && s1Ctrl.edid.valid && !s1Ctrl.linkTrained &&
                !s1Ctrl.tpgActive && !s1Ctrl.dpuActive && !s1Ctrl.extDisplayHotplugged);
        for (const auto &kv : s1Hw.trace) {
            const uint64_t pa = kv.first;
            REQUIRE(!(pa >= TB376FC_DP_LINK_PA && pa < TB376FC_DP_LINK_PA + TB376FC_DP_LINK_SIZE));
            REQUIRE(!(pa >= TB376FC_DP_P0_PA && pa < TB376FC_DP_P0_PA + TB376FC_DP_P0_SIZE));
            REQUIRE(!(pa >= TB376FC_DP_DPU_BASE_PA && pa < TB376FC_DP_DPU_BASE_PA + TB376FC_DP_DPU_SPAN_SIZE));
            REQUIRE(pa != TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_CBCR_OFF);
            REQUIRE(pa != TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_CBCR_OFF);
        }
        // Fail-closed on LDOB7 RPMh error: stops BEFORE WCD939x/QMP/AUX and logs paired DP_STEP ENTER+EXIT!
        struct FailRpmhCtx { bool fail = true; } fCtx;
        auto failRpmhFn = [](void *raw, uint32_t, uint32_t, bool, uint32_t) -> int {
            return static_cast<FailRpmhCtx *>(raw)->fail ? -1 : 0;
        };
        Tb376fcDpRpmhOps failRpmh = { &fCtx, failRpmhFn };
        s1Hw.trace.clear();
        const uint32_t wcdOpsBefore = s1Hw.wcdI2cOps;
        gRingLog.clear();
        REQUIRE(tb376fc_dp_process_altmode_event(&s1Ctrl, &plug, &s1Mmio, &s1I2c, &failRpmh, 0ULL, 0U) == TB376FC_DP_ERR_MMIO);
        REQUIRE(s1Hw.trace.empty() && s1Hw.wcdI2cOps == wcdOpsBefore);
        bool sawLdob7Enter = false, sawLdob7ExitFail = false;
        for (const auto &r : gRingLog) {
            if (r.evt == TB376FC_OTGR_EVT_DP_STEP && (r.a0 & 0xffffU) == TB376FC_DP_STEP_LDOB7) {
                if ((r.a0 >> 16U) == 0U) sawLdob7Enter = true;
                if ((r.a0 >> 16U) == 1U && static_cast<int32_t>(r.a1) == TB376FC_DP_ERR_MMIO) sawLdob7ExitFail = true;
            }
        }
        REQUIRE(sawLdob7Enter && sawLdob7ExitFail);

        // Fail-closed on MDSS core GDSC OFF: stops BEFORE WCD939x/QMP/AUX!
        s1Hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDSS_GDSC_OFF] = 0U;
        s1Hw.trace.clear();
        REQUIRE(tb376fc_dp_process_altmode_event(&s1Ctrl, &plug, &s1Mmio, &s1I2c, &s1Rpmh, 0ULL, 0U) == TB376FC_DP_ERR_NOT_READY);
        REQUIRE(s1Hw.wcdI2cOps == wcdOpsBefore);
    }

    // 4. Strict Stage 2 (tb376fc-dp=2) isolation: trains link + TPG/DPU bars, leaves extDisplayHotplugged=false!
    {
        AuditHw s2Hw;
        Tb376fcDpMmioOps s2Mmio = { &s2Hw, auditRd32, auditWr32, nullptr, nullptr };
        Tb376fcDpI2cOps  s2I2c  = { &s2Hw, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps s2Rpmh = { &s2Hw, auditRpmhVote };
        Tb376fcDpController s2Ctrl;
        tb376fc_dp_controller_init(&s2Ctrl, TB376FC_DP_STAGE_TPG_DPU);
        REQUIRE(tb376fc_dp_process_altmode_event(&s2Ctrl, &plug, &s2Mmio, &s2I2c, &s2Rpmh, 0ULL, 0U) == TB376FC_DP_OK);
        REQUIRE(s2Ctrl.active && s2Ctrl.linkTrained && s2Ctrl.tpgActive && !s2Ctrl.extDisplayHotplugged);
    }

    // 5. Full Stage 3 connect -> error probe -> disconnect:
    //    First deliver exact live Pad v6 seq=1 (pin=5, hpd=0, pol=1) before seq=2 (pin=5, hpd=1, pol=1)!
    //    Verify seq=1 touches 0 WCD939x I2C regs, default attach keeps LDOB3 untouched (!hw.ldob3En, 0 writes)
    //    while voting LDOB7(1800mV), ALL 13 OTGR DP events, AND paired ENTER/EXIT DP_STEP trace!
    gRingLog.clear();
    const uint32_t wcdOpsBeforeSeq1 = hw.wcdI2cOps;
    Tb376fcDpAltModeEvent liveSeq1 = { 0U, TB376FC_OTG_CC_CC1, 5U, 4U, false, false, false, 1U };
    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &liveSeq1, &mmio, &i2c, &rpmh,
                                             TB376FC_DP_CB2_EXT_IOVA_BASE, 1920U * 4U) == TB376FC_DP_OK);
    REQUIRE(hw.wcdI2cOps == wcdOpsBeforeSeq1 && !ctrl.active && !hw.ldob3En);

    Tb376fcDpAltModeEvent liveSeq2 = { 0U, TB376FC_OTG_CC_CC1, 5U, 4U, false, true, false, 2U };
    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &liveSeq2, &mmio, &i2c, &rpmh,
                                             TB376FC_DP_CB2_EXT_IOVA_BASE, 1920U * 4U) == TB376FC_DP_OK);
    REQUIRE(hw.ldob7En && hw.ldob7Mv == 1800U);
    REQUIRE(!hw.ldob3En && hw.ldob3Mv == 0U); // Default v7: UEFI live 880 mV LDOB3 untouched (0 RPMh writes)!

    // Also verify explicit opt-in tb376fc-dp-ldob3-mv=912 votes LDOB3=912 mV cleanly!
    {
        AuditHw l3Hw;
        Tb376fcDpMmioOps l3Mmio = { &l3Hw, auditRd32, auditWr32, nullptr, nullptr };
        Tb376fcDpI2cOps  l3I2c  = { &l3Hw, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps l3Rpmh = { &l3Hw, auditRpmhVote };
        Tb376fcDpController l3Ctrl;
        tb376fc_dp_controller_init(&l3Ctrl, TB376FC_DP_STAGE_AUX_EDID);
        l3Ctrl.ldob3VoteMv = 912U;
        REQUIRE(tb376fc_dp_process_altmode_event(&l3Ctrl, &liveSeq2, &l3Mmio, &l3I2c, &l3Rpmh, 0ULL, 0U) == TB376FC_DP_OK);
        REQUIRE(l3Hw.ldob7En && l3Hw.ldob7Mv == 1800U && l3Hw.ldob3En && l3Hw.ldob3Mv == 912U);
    }
    {
        std::map<uint32_t, uint32_t> stepEnters, stepExits;
        int idxTpgDpuExit = -1, idxSendVideoEnter = -1, idxSendVideoExit = -1, idxAudioEnter = -1;
        for (size_t ri = 0U; ri < gRingLog.size(); ++ri) {
            const auto &r = gRingLog[ri];
            if (r.evt == TB376FC_OTGR_EVT_DP_STEP) {
                const uint32_t stepId = r.a0 & 0xffffU;
                const uint32_t phase  = (r.a0 >> 16U) & 0xffffU;
                if (phase == 0U) {
                    stepEnters[stepId] += 1U;
                    if (stepId == TB376FC_DP_STEP_SEND_VIDEO && idxSendVideoEnter < 0) {
                        idxSendVideoEnter = static_cast<int>(ri);
                    }
                    if (stepId == TB376FC_DP_STEP_AUDIO && idxAudioEnter < 0) {
                        idxAudioEnter = static_cast<int>(ri);
                    }
                }
                if (phase == 1U) {
                    REQUIRE(static_cast<int32_t>(r.a1) == TB376FC_DP_OK);
                    stepExits[stepId] += 1U;
                    if (stepId == TB376FC_DP_STEP_TPG_DPU) {
                        idxTpgDpuExit = static_cast<int>(ri);
                    }
                    if (stepId == TB376FC_DP_STEP_SEND_VIDEO) {
                        idxSendVideoExit = static_cast<int>(ri);
                    }
                }
            }
        }
        const uint32_t wantSteps[] = {
            TB376FC_DP_STEP_LDOB7, TB376FC_DP_STEP_LDOB3, TB376FC_DP_STEP_AUX_CLKS,
            TB376FC_DP_STEP_WCD_SBU, TB376FC_DP_STEP_QMP_RST, TB376FC_DP_STEP_QMP_AUX,
            TB376FC_DP_STEP_AUX_INIT, TB376FC_DP_STEP_DPCD_RD, TB376FC_DP_STEP_EDID_RD,
            TB376FC_DP_STEP_EDID_PARSE, TB376FC_DP_STEP_PLL, TB376FC_DP_STEP_LINK_CLKS,
            TB376FC_DP_STEP_LATE_PHY, TB376FC_DP_STEP_LINK_TRAIN, TB376FC_DP_STEP_MODE_SEL,
            TB376FC_DP_STEP_PIXEL_CLKS, TB376FC_DP_STEP_MSA, TB376FC_DP_STEP_TPG_DPU,
            TB376FC_DP_STEP_SEND_VIDEO, TB376FC_DP_STEP_AUDIO
        };
        for (uint32_t stId : wantSteps) {
            REQUIRE(stepEnters[stId] >= 1U && stepExits[stId] == stepEnters[stId]);
        }
        // SEND_VIDEO runs strictly AFTER TPG_DPU, and AUDIO runs strictly AFTER SEND_VIDEO!
        REQUIRE(idxTpgDpuExit >= 0 && idxSendVideoEnter > idxTpgDpuExit);
        REQUIRE(idxSendVideoExit >= 0 && idxAudioEnter > idxSendVideoExit);
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == TB376FC_DP_LINK_STATE_SEND_VIDEO);
    }

    // Trigger an AUX error to exercise TB376FC_OTGR_EVT_DP_ERR
    hw.failAux = true;
    Tb376fcDpAltModeEvent plugFail = { 0U, TB376FC_OTG_CC_CC2, 3U, 4U, false, true, false, 2U };
    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &plugFail, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_ERR_AUX_TIMEOUT);
    hw.failAux = false;

    // Disconnect (v8 RC2: PUSH_IDLE=0x100 -> wait/ack IDLE_SENT -> PIXEL0/MAINLINK/STATE_CTRL=0 -> LINK off -> PD_CTL=0x02 -> AUX off!)
    hw.trace.clear();
    Tb376fcDpAltModeEvent disc = { 0U, TB376FC_OTG_CC_NONE, 0U, 0U, false, false, false, 3U };
    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &disc, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_OK);
    {
        bool sawPushIdle = false;
        for (const auto &kv : hw.trace) {
            if (kv.first == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL &&
                kv.second == TB376FC_DP_LINK_STATE_PUSH_IDLE) {
                sawPushIdle = true;
            }
        }
        REQUIRE(sawPushIdle);
    }
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_PD_CTL] == 0x02U);
    REQUIRE((hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_CBCR_OFF] & (UINT32_C(1) << 31)) != 0U);
    REQUIRE((hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_CBCR_OFF] & (UINT32_C(1) << 31)) != 0U);
    REQUIRE((hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_INTF_OFF] & (UINT32_C(1) << 31)) != 0U);
    REQUIRE((hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_AUX_CBCR_OFF] & (UINT32_C(1) << 31)) != 0U);

    std::set<uint8_t> seenEvts;
    for (const auto &r : gRingLog) {
        REQUIRE(r.src == TB376FC_OTGR_SRC_DP);
        seenEvts.insert(r.evt);
    }
    const uint8_t wantEvts[13] = {
        TB376FC_OTGR_EVT_DP_UCSI_NOTIFY,
        TB376FC_OTGR_EVT_DP_WCD_SBU,
        TB376FC_OTGR_EVT_DP_CLOCKS,
        TB376FC_OTGR_EVT_DP_QMP_PHY,
        TB376FC_OTGR_EVT_DP_AUX_DPCD,
        TB376FC_OTGR_EVT_DP_EDID_MODE,
        TB376FC_OTGR_EVT_DP_PLL_LOCK,
        TB376FC_OTGR_EVT_DP_LINK_TRAIN,
        TB376FC_OTGR_EVT_DP_DPU_START,
        TB376FC_OTGR_EVT_DP_EXT_DISP,
        TB376FC_OTGR_EVT_DP_DISCONNECT,
        TB376FC_OTGR_EVT_DP_ERR,
        TB376FC_OTGR_EVT_DP_STEP,
    };
    for (uint8_t ev : wantEvts) {
        REQUIRE(seenEvts.count(ev) == 1U);
    }

    std::printf("  [PASS] Suite 5: OTGR persistent ring (13/13 DP events + paired DP_STEP, %zu records) & Stage 0/1/2/3 isolation\n",
                gRingLog.size());
}

// ============================================================================
// Suite 6: Stock-Binary Reset Fixes (QMP BCR, CFG_GDSCR, RETAIN_FF, NON_GDSC_AHB,
//          DP_SW_RESET+DP_PHY_CTRL, RPMh COMPL) & Persistent DP_STEP Trace Formatters
// ============================================================================
void testSuite6DiagFixAndPersistTrace() {
    // 1. CFG_GDSCR (+0x04 BIT 16 = 0x10000, gdsc-regulator.ko@0x14f4), RETAIN_FF_ENABLE (BIT 11),
    //    NON_GDSC_AHB (0x0af0c004), and stuck QMP BCR (0x00150008 + 0x00150000) in 4-lane mode
    {
        AuditHw hw;
        hw.usb3Concurrent = false;
        // Clear legacy BIT(31) on all 3 GDSCs and advertise SM8735P CFG_GDSCR BIT(16) instead!
        hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDSS_GDSC_OFF] = 0U;
        hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDSS_GDSC_OFF + 0x04ULL] = (UINT32_C(1) << 16);
        hw.regs[TB376FC_DP_GCC_USB30_GDSC_PA] = 0U;
        hw.regs[TB376FC_DP_GCC_USB30_GDSC_PA + 0x04ULL] = (UINT32_C(1) << 16);
        hw.regs[TB376FC_DP_GCC_USB3_PHY_GDSC_PA] = 0x01U; // SW_COLLAPSE=1, RETAIN_FF=0
        hw.regs[TB376FC_DP_GCC_USB3_PHY_GDSC_PA + 0x04ULL] = (UINT32_C(1) << 16);
        hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_NON_GDSC_AHB_OFF] = (UINT32_C(1) << 31); // CLK_OFF=1
        hw.regs[TB376FC_DP_GCC_USB3_DP_BCR_PA]  = 1U; // Stuck BLK_ARES=1 from UEFI HS-only boot!
        hw.regs[TB376FC_DP_GCC_USB3_PHY_BCR_PA] = 1U;

        auto cbcrClearWr = [](void *raw, uint64_t pa, uint32_t val) -> int {
            const int r = auditWr32(raw, pa, val);
            auto *h = static_cast<AuditHw *>(raw);
            if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_NON_GDSC_AHB_OFF && (val & 1U) != 0U) {
                h->regs[pa] = val & ~(UINT32_C(1) << 31);
            }
            return r;
        };
        Tb376fcDpMmioOps mmio = { &hw, auditRd32, cbcrClearWr, nullptr, nullptr };
        REQUIRE(tb376fc_dp_enable_aux_clocks(&mmio, true) == TB376FC_DP_OK);
        REQUIRE((hw.regs[TB376FC_DP_GCC_USB3_PHY_GDSC_PA] & (UINT32_C(1) << 11)) != 0U);
        REQUIRE((hw.regs[TB376FC_DP_GCC_USB3_PHY_GDSC_PA] & 1U) == 0U);
        REQUIRE((hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_NON_GDSC_AHB_OFF] & 1U) != 0U);
        REQUIRE(hw.regs[TB376FC_DP_GCC_USB3_DP_BCR_PA] == 0U);
        REQUIRE(hw.regs[TB376FC_DP_GCC_USB3_PHY_BCR_PA] == 0U);
        // Stock phy-msm-ssusb-qmp.ko ordering: phy_reset (0x00150000) deasserted BEFORE global_phy_reset (0x00150008)!
        int idxPhyBcr = -1, idxDpBcr = -1;
        for (size_t i = 0U; i < hw.trace.size(); ++i) {
            if (hw.trace[i].first == TB376FC_DP_GCC_USB3_PHY_BCR_PA && idxPhyBcr < 0) idxPhyBcr = static_cast<int>(i);
            if (hw.trace[i].first == TB376FC_DP_GCC_USB3_DP_BCR_PA && idxDpBcr < 0) idxDpBcr = static_cast<int>(i);
            if (hw.trace[i].first == TB376FC_DP_GCC_USB3_DP_BCR_PA) {
                REQUIRE((hw.trace[i].second & 1U) == 0U); // NEVER assert BLK_ARES=1!
            }
        }
        REQUIRE(idxPhyBcr >= 0 && idxDpBcr > idxPhyBcr);
    }

    // 2. 2-lane MF mode (fourLaneParkPipe=false):
    //    (a) Cold UEFI HS-only boot (BCRs=1, PIPE_CBCR=0): MUST deassert 0x00150000 FIRST then 0x00150008 SECOND
    //        (strictly 1 -> 0, NEVER write 1!) & enable PIPE_CBCR so QMP USB3_DP_COM access never NOC-faults!
    //    (b) Live USB3 SS concurrent (BCRs=0, PIPE_CBCR=1, PIPE_MUX=0): ZERO writes to BCRs, PIPE_MUX, or PIPE_CBCR!
    {
        REQUIRE(tb376fc_dp_is_forbidden_pa(TB376FC_DP_GCC_USB3_DP_BCR_PA, 4ULL, true));
        AuditHw hw;
        hw.usb3Concurrent = false;
        hw.regs[TB376FC_DP_GCC_USB3_PHY_BCR_PA]  = 1U;
        hw.regs[TB376FC_DP_GCC_USB3_DP_BCR_PA]   = 1U;
        hw.regs[TB376FC_DP_GCC_USB3_PIPE_MUX_PA] = 0U;
        hw.regs[TB376FC_DP_GCC_USB3_PIPE_CBCR_PA] = 0U;
        Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, nullptr };
        REQUIRE(tb376fc_dp_enable_aux_clocks(&mmio, false) == TB376FC_DP_OK);
        REQUIRE(hw.regs[TB376FC_DP_GCC_USB3_PHY_BCR_PA] == 0U);
        REQUIRE(hw.regs[TB376FC_DP_GCC_USB3_DP_BCR_PA] == 0U);
        REQUIRE(hw.regs[TB376FC_DP_GCC_USB3_PIPE_MUX_PA] == 2U);
        REQUIRE((hw.regs[TB376FC_DP_GCC_USB3_PIPE_CBCR_PA] & 1U) == 1U);
        int idxPhyBcr = -1, idxDpBcr = -1;
        for (size_t i = 0U; i < hw.trace.size(); ++i) {
            if (hw.trace[i].first == TB376FC_DP_GCC_USB3_PHY_BCR_PA && idxPhyBcr < 0) idxPhyBcr = static_cast<int>(i);
            if (hw.trace[i].first == TB376FC_DP_GCC_USB3_DP_BCR_PA && idxDpBcr < 0) idxDpBcr = static_cast<int>(i);
            if (hw.trace[i].first == TB376FC_DP_GCC_USB3_DP_BCR_PA) {
                REQUIRE((hw.trace[i].second & 1U) == 0U);
            }
        }
        REQUIRE(idxPhyBcr >= 0 && idxDpBcr > idxPhyBcr);

        // (b) Live USB3 SS already active -> ZERO writes to 0x00150000, 0x00150008, PIPE_MUX, PIPE_CBCR!
        hw.trace.clear();
        hw.regs[TB376FC_DP_GCC_USB3_PHY_BCR_PA]   = 0U;
        hw.regs[TB376FC_DP_GCC_USB3_DP_BCR_PA]    = 0U;
        hw.regs[TB376FC_DP_GCC_USB3_PIPE_MUX_PA]  = 0U;
        hw.regs[TB376FC_DP_GCC_USB3_PIPE_CBCR_PA] = 1U;
        REQUIRE(tb376fc_dp_enable_aux_clocks(&mmio, false) == TB376FC_DP_OK);
        REQUIRE(hw.regs[TB376FC_DP_GCC_USB3_PIPE_MUX_PA] == 0U);
        REQUIRE(hw.regs[TB376FC_DP_GCC_USB3_PIPE_CBCR_PA] == 1U);
        for (const auto &kv : hw.trace) {
            REQUIRE(kv.first != TB376FC_DP_GCC_USB3_PHY_BCR_PA);
            REQUIRE(kv.first != TB376FC_DP_GCC_USB3_DP_BCR_PA);
            REQUIRE(kv.first != TB376FC_DP_GCC_USB3_PIPE_MUX_PA);
            REQUIRE(kv.first != TB376FC_DP_GCC_USB3_PIPE_CBCR_PA);
        }
    }

    // 3. Binary-verified stock phy-msm-ssusb-qmp.ko@0xb20..0xb48 + msm_drm.ko dp_ctrl_host_init@0x28d14..0x28d58:
    //    4-lane DP-only (!multiFunc): BCR POR pulse (0x150008=1 -> 0x150000=1 -> 0x150000=0 -> 0x150008=0)
    //      -> USB3_DP_COM 8-step reset (ending RESET_OVRD_CTRL=0) -> DP_AHB_PHY_CTRL (0x5 -> 0x0)!
    //    2-lane MF (multiFunc=true): ZERO writes to 0x150008/0x150000, USB3_DP_COM -> DP_AHB_PHY_CTRL (0x5 -> 0x0)!
    {
        AuditHw hw;
        Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
        REQUIRE(tb376fc_dp_qmp_usb_reset(&mmio, TB376FC_OTG_CC_CC1, false) == TB376FC_DP_OK);
        int idxDpBcrSet = -1, idxPhyBcrSet = -1, idxPhyBcrClr = -1, idxDpBcrClr = -1;
        int idxFirstCom = -1, idxLastCom = -1, idxPhyCtrlSet = -1, idxPhyCtrlClr = -1;
        for (size_t i = 0U; i < hw.trace.size(); ++i) {
            const uint64_t pa = hw.trace[i].first;
            const uint32_t v  = hw.trace[i].second;
            if (pa == TB376FC_DP_GCC_USB3_DP_BCR_PA && v == 1U && idxDpBcrSet < 0) idxDpBcrSet = static_cast<int>(i);
            if (pa == TB376FC_DP_GCC_USB3_PHY_BCR_PA && v == 1U && idxPhyBcrSet < 0) idxPhyBcrSet = static_cast<int>(i);
            if (pa == TB376FC_DP_GCC_USB3_PHY_BCR_PA && v == 0U && idxPhyBcrSet >= 0 && idxPhyBcrClr < 0) idxPhyBcrClr = static_cast<int>(i);
            if (pa == TB376FC_DP_GCC_USB3_DP_BCR_PA && v == 0U && idxDpBcrSet >= 0 && idxDpBcrClr < 0) idxDpBcrClr = static_cast<int>(i);
            if (pa >= TB376FC_DP_QMP_COM_PA && pa < TB376FC_DP_QMP_COM_PA + 0x20ULL) {
                if (idxFirstCom < 0) idxFirstCom = static_cast<int>(i);
                idxLastCom = static_cast<int>(i);
            }
            if (pa == TB376FC_DP_AHB_PA + TB376FC_DP_AHB_PHY_CTRL && v == 0x5U && idxPhyCtrlSet < 0) idxPhyCtrlSet = static_cast<int>(i);
            if (pa == TB376FC_DP_AHB_PA + TB376FC_DP_AHB_PHY_CTRL && v == 0x0U && idxPhyCtrlSet >= 0 && idxPhyCtrlClr < 0) idxPhyCtrlClr = static_cast<int>(i);
        }
        REQUIRE(idxDpBcrSet >= 0 && idxPhyBcrSet > idxDpBcrSet && idxPhyBcrClr > idxPhyBcrSet && idxDpBcrClr > idxPhyBcrClr);
        REQUIRE(idxFirstCom > idxDpBcrClr && idxLastCom > idxFirstCom);
        REQUIRE(idxPhyCtrlSet > idxLastCom && idxPhyCtrlClr > idxPhyCtrlSet);

        // 2-lane MF (multiFunc=true): NEVER touch 0x00150008 or 0x00150000!
        hw.trace.clear();
        hw.usb3Concurrent = true;
        REQUIRE(tb376fc_dp_qmp_usb_reset(&mmio, TB376FC_OTG_CC_CC2, true) == TB376FC_DP_OK);
        int mfLastCom = -1, mfPhySet = -1, mfPhyClr = -1;
        for (size_t i = 0U; i < hw.trace.size(); ++i) {
            const uint64_t pa = hw.trace[i].first;
            const uint32_t v  = hw.trace[i].second;
            REQUIRE(pa != TB376FC_DP_GCC_USB3_DP_BCR_PA && pa != TB376FC_DP_GCC_USB3_PHY_BCR_PA);
            if (pa >= TB376FC_DP_QMP_COM_PA && pa < TB376FC_DP_QMP_COM_PA + 0x20ULL) mfLastCom = static_cast<int>(i);
            if (pa == TB376FC_DP_AHB_PA + TB376FC_DP_AHB_PHY_CTRL && v == 0x5U && mfPhySet < 0) mfPhySet = static_cast<int>(i);
            if (pa == TB376FC_DP_AHB_PA + TB376FC_DP_AHB_PHY_CTRL && v == 0x0U && mfPhySet >= 0 && mfPhyClr < 0) mfPhyClr = static_cast<int>(i);
        }
        REQUIRE(mfLastCom >= 0 && mfPhySet > mfLastCom && mfPhyClr > mfPhySet);
    }

    // 4. Apps RSC DRV2 RPMh Active TCS: verify DRV_IRQ_STATUS (+0xd04) + per-slot COMPL (BIT 16)
    {
        struct RpmhComplHw {
            std::map<uint64_t, uint32_t> regs;
            uint32_t polls = 0U;
            bool triggered = false;
            bool sawIrqClr = false;
        } rhw;
        // RSC v3 ID (major=3 -> cmdStride=0x18, ctrl=+0x24, stat=+0x28, cmdStat=+0x40)
        rhw.regs[TB376FC_DP_RPMH_DRV2_PA] = UINT32_C(0x00030000);
        const uint64_t tcs0 = TB376FC_DP_RPMH_DRV2_PA + UINT64_C(0xd00);
        rhw.regs[tcs0 + 0x28ULL] = 1U; // IDLE
        auto rd = [](void *raw, uint64_t pa, uint32_t *out) -> int {
            auto *h = static_cast<RpmhComplHw *>(raw);
            if (pa == TB376FC_DP_RPMH_DRV2_PA + UINT64_C(0xd04) && h->triggered) {
                h->polls += 1U;
                if (h->polls >= 2U) {
                    const uint64_t tb = TB376FC_DP_RPMH_DRV2_PA + UINT64_C(0xd00);
                    h->regs[tb + 0x28ULL] = 1U;              // TCS IDLE
                    h->regs[tb + 0x40ULL] = (UINT32_C(1) << 16); // CMD0 COMPL
                    h->regs[tb + 0x58ULL] = (UINT32_C(1) << 16); // CMD1 COMPL
                    h->regs[pa] = 1U;                        // DRV_IRQ_STATUS bit 0
                }
            }
            auto it = h->regs.find(pa);
            *out = (it != h->regs.end()) ? it->second : 0U;
            return 0;
        };
        auto wr = [](void *raw, uint64_t pa, uint32_t val) -> int {
            auto *h = static_cast<RpmhComplHw *>(raw);
            const uint64_t tb = TB376FC_DP_RPMH_DRV2_PA + UINT64_C(0xd00);
            if (pa == tb + 0x24ULL && (val & (UINT32_C(1) << 16)) != 0U) {
                h->triggered = true;
                h->regs[tb + 0x28ULL] = 0U; // BUSY until poll 2!
            }
            if (pa == TB376FC_DP_RPMH_DRV2_PA + UINT64_C(0xd08) && (val & 1U) != 0U) {
                h->sawIrqClr = true;
            }
            h->regs[pa] = val;
            return 0;
        };
        Tb376fcDpMmioOps rMmio = { &rhw, rd, wr, nullptr, nullptr };
        const uint32_t addrs[2] = { TB376FC_DP_RPMH_VRM_LDOB7_ADDR, TB376FC_DP_RPMH_VRM_LDOB7_ADDR + 4U };
        const uint32_t datas[2] = { 1800U, 1U };
        REQUIRE(tb376fc_dp_rpmh_send_active_batch(&rMmio, addrs, datas, 2U) == TB376FC_DP_OK);
        REQUIRE(rhw.triggered && rhw.polls >= 2U && rhw.sawIrqClr);
    }

    // 5. Pure-C Persistent Trace Formatters + Tail Retention Rotation + Real G24H2 3-Block EDID & Ext DPCD 0x2200
    {
        REQUIRE(std::strcmp(tb376fc_dp_step_name(TB376FC_DP_STEP_LDOB7), "LDOB7") == 0);
        REQUIRE(std::strcmp(tb376fc_dp_step_name(TB376FC_DP_STEP_PLL), "PLL") == 0);
        REQUIRE(std::strcmp(tb376fc_dp_step_name(TB376FC_DP_STEP_LINK_CLKS), "LINK_CLKS") == 0);
        REQUIRE(std::strcmp(tb376fc_dp_step_name(TB376FC_DP_STEP_LATE_PHY), "LATE_PHY") == 0);
        REQUIRE(std::strcmp(tb376fc_dp_step_name(TB376FC_DP_STEP_EXT_DISP), "EXT_DISP") == 0);
        REQUIRE(std::strcmp(tb376fc_dp_step_name(TB376FC_DP_STEP_VRM_CMD), "VRM_CMD") == 0);
        REQUIRE(std::strcmp(tb376fc_dp_step_name(static_cast<Tb376fcDpStepId>(0U)), "UNKNOWN") == 0);
        REQUIRE(std::strcmp(tb376fc_dp_step_name(static_cast<Tb376fcDpStepId>(31U)), "UNKNOWN") == 0);

        char buf[184];
        size_t n = tb376fc_dp_format_step_trace(buf, sizeof(buf), TB376FC_DP_STEP_AUX_CLKS, true, -19, 0x1U, 0x4U);
        REQUIRE(n > 0U && n <= TB376FC_DP_TRACE_LINE_MAX && buf[n - 1U] == '\n' && buf[n] == '\0');
        REQUIRE(std::strstr(buf, "STEP AUX_CLKS EXIT rc=-19 a2=0x1 a3=0x4") != nullptr);

        Tb376fcDpAltModeEvent evt = { 0U, TB376FC_OTG_CC_CC2, 3U, 4U, false, true, false, 7U };
        n = tb376fc_dp_format_evt_trace(buf, sizeof(buf), &evt);
        REQUIRE(n > 0U && n <= TB376FC_DP_TRACE_LINE_MAX && buf[n - 1U] == '\n');
        REQUIRE(std::strstr(buf, "EVT seq=7 hpd=1 irq=0 pin=3 pol=2 mf=0 lanes=4") != nullptr);

        n = tb376fc_dp_format_0x16_trace(buf, sizeof(buf), 24U, 0x0016U, 0x800cU, 0x1234U, 0x5678U, &evt);
        REQUIRE(n > 0U && n <= TB376FC_DP_TRACE_LINE_MAX && buf[n - 1U] == '\n');
        REQUIRE(std::strstr(buf, "OTG_ALTMODE_0x16") != nullptr && std::strstr(buf, "w12=0x1234") != nullptr);

        REQUIRE(TB376FC_DP_TRACE_MAX_LINES == 96U);
        n = tb376fc_dp_format_ucsi_chg_trace(buf, sizeof(buf), 3U, true, 1U, 2U, true, true, true, 0x05U);
        REQUIRE(n > 0U && n <= TB376FC_DP_TRACE_LINE_MAX && buf[n - 1U] == '\n' && buf[n] == '\0');
        REQUIRE(std::strstr(buf, "UCSI_CHG seq=3 conn=1 role=1 pol=2 vbus=1 alt=1 pan=1 sdam=0x5") != nullptr);
        REQUIRE(tb376fc_dp_format_ucsi_chg_trace(nullptr, 64U, 1U, false, 0U, 0U, false, false, false, 0U) == 0U);
        REQUIRE(tb376fc_dp_format_ucsi_chg_trace(buf, 3U, 1U, false, 0U, 0U, false, false, false, 0U) == 0U);

        // Edge cases: NULL evt, NULL buf, tiny buffers (cap=0, 1, 8) -> zero UB/OOB!
        n = tb376fc_dp_format_0x16_trace(buf, sizeof(buf), 24U, 0x0016U, 0x800cU, 0U, 0U, nullptr);
        REQUIRE(n > 0U && buf[n - 1U] == '\n');
        REQUIRE(tb376fc_dp_format_step_trace(nullptr, 64U, TB376FC_DP_STEP_LDOB7, false, 0, 0U, 0U) == 0U);
        REQUIRE(tb376fc_dp_format_step_trace(buf, 0U, TB376FC_DP_STEP_LDOB7, false, 0, 0U, 0U) == 0U);
        REQUIRE(tb376fc_dp_format_step_trace(buf, 1U, TB376FC_DP_STEP_LDOB7, false, 0, 0U, 0U) == 0U);
        char tiny[8];
        n = tb376fc_dp_format_step_trace(tiny, sizeof(tiny), TB376FC_DP_STEP_LDOB7, false, 0, 0U, 0U);
        REQUIRE(n <= 7U && tiny[n] == '\0');

        // Log rotation tail-retention helper: splits prior-boot log vs current-boot UCSI_CHG lines cleanly!
        const char *sampleLog =
            "STEP LDOB7 EXIT rc=0\n"
            "STEP LDOB3 ENTER rc=0\n"
            "UCSI_CHG seq=1 conn=0\n"
            "UCSI_CHG seq=2 conn=1\n";
        const size_t totalLen = std::strlen(sampleLog);
        const size_t curBootLen = std::strlen("UCSI_CHG seq=1 conn=0\nUCSI_CHG seq=2 conn=1\n");
        size_t prevB = 0U, retOff = 0U, retB = 0U;
        // Case A: 0 bytes written in current boot -> dump all, retain 0
        tb376fc_dp_trace_compute_tail_retain(sampleLog, totalLen, 0U, 4096U, &prevB, &retOff, &retB);
        REQUIRE(prevB == totalLen && retOff == totalLen && retB == 0U);
        // Case B: exact UCSI_CHG current-boot tail -> dump prior-boot only, retain UCSI_CHG tail!
        tb376fc_dp_trace_compute_tail_retain(sampleLog, totalLen, curBootLen, 4096U, &prevB, &retOff, &retB);
        REQUIRE(prevB == (totalLen - curBootLen) && retOff == prevB && retB == curBootLen);
        REQUIRE(std::strncmp(sampleLog + retOff, "UCSI_CHG seq=1", 14U) == 0);
        // Case C: mid-line bootWritten estimate -> snaps forward to clean line boundary!
        tb376fc_dp_trace_compute_tail_retain(sampleLog, totalLen, curBootLen + 5U, 4096U, &prevB, &retOff, &retB);
        REQUIRE(retOff == (totalLen - curBootLen) && retB == curBootLen);
        // Case D: oversized bootWritten capped by maxRetainBytes + NULL/zero safety!
        tb376fc_dp_trace_compute_tail_retain(sampleLog, totalLen, 99999U, 24U, &prevB, &retOff, &retB);
        REQUIRE(retB <= 24U && (retOff + retB) == totalLen);
        tb376fc_dp_trace_compute_tail_retain(nullptr, 0U, 10U, 10U, &prevB, &retOff, &retB);
        REQUIRE(prevB == 0U && retOff == 0U && retB == 0U);
    }

    // 6. Real Golden Android HKC G24H2 3-block (384 B) EDID + Extended Receiver Capability Field (0x2200)
    //    Copied byte-for-byte from live TB376FC capture android-golden-dp-capture/drm_dp_aux.log L4-38!
    {
        static const uint8_t kG24H2Edid384[384] = {
            // Block 0 (Base EDID 1.4, "HKC" / "G24H2", DTD0 = 2560x1440@60 241.7 MHz, ext=2, csum=0xe4)
            0x00U, 0xffU, 0xffU, 0xffU, 0xffU, 0xffU, 0xffU, 0x00U, 0x21U, 0x63U, 0x41U, 0x24U, 0x00U, 0x00U, 0x00U, 0x00U,
            0x04U, 0x22U, 0x01U, 0x04U, 0xb5U, 0x35U, 0x1dU, 0x78U, 0x3bU, 0x4bU, 0x25U, 0xadU, 0x52U, 0x3fU, 0xabU, 0x27U,
            0x11U, 0x50U, 0x54U, 0xa5U, 0x4bU, 0x00U, 0x81U, 0x80U, 0x95U, 0x00U, 0xb3U, 0x00U, 0xd1U, 0xcfU, 0x81U, 0xbcU,
            0x95U, 0x3cU, 0xb3U, 0x3cU, 0xd1U, 0xfcU, 0x6aU, 0x5eU, 0x00U, 0xa0U, 0xa0U, 0xa0U, 0x29U, 0x50U, 0x30U, 0x20U,
            0x35U, 0x00U, 0x0fU, 0x28U, 0x21U, 0x00U, 0x00U, 0x1aU, 0x00U, 0x00U, 0x00U, 0xfdU, 0x00U, 0x30U, 0xb4U, 0xfaU,
            0xfaU, 0x46U, 0x01U, 0x0aU, 0x20U, 0x20U, 0x20U, 0x20U, 0x20U, 0x20U, 0x00U, 0x00U, 0x00U, 0xfcU, 0x00U, 0x47U,
            0x32U, 0x34U, 0x48U, 0x32U, 0x0aU, 0x20U, 0x20U, 0x20U, 0x20U, 0x20U, 0x20U, 0x20U, 0x00U, 0x00U, 0x00U, 0xffU,
            0x00U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x02U, 0xe4U,
            // Block 1 (CTA-861 v3, Basic Audio + LPCM + VICs 16/4/3/1/18/63 + 2560x1440@120/144 DTDs, csum=0xe1)
            0x02U, 0x03U, 0x28U, 0xf4U, 0x46U, 0x90U, 0x04U, 0x03U, 0x01U, 0x12U, 0x3fU, 0x23U, 0x09U, 0x07U, 0x07U, 0x6dU,
            0x1aU, 0x00U, 0x00U, 0x02U, 0x01U, 0x30U, 0xb4U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xe6U, 0x06U, 0x07U,
            0x01U, 0x61U, 0x5dU, 0x00U, 0xe3U, 0x05U, 0xe3U, 0x01U, 0xd4U, 0xbcU, 0x00U, 0xa0U, 0xa0U, 0xa0U, 0x29U, 0x50U,
            0x30U, 0x20U, 0x35U, 0x00U, 0x0fU, 0x28U, 0x21U, 0x00U, 0x00U, 0x1aU, 0x97U, 0xe2U, 0x00U, 0xa0U, 0xa0U, 0xa0U,
            0x29U, 0x50U, 0x30U, 0x20U, 0x35U, 0x00U, 0x0fU, 0x28U, 0x21U, 0x00U, 0x00U, 0x1aU, 0x00U, 0x00U, 0x00U, 0x00U,
            0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
            0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
            0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xe1U,
            // Block 2 (DisplayID 1.2 segment 1 @ I2C 0x30=1, csum=0x90)
            0x70U, 0x12U, 0x79U, 0x00U, 0x00U, 0x03U, 0x01U, 0x14U, 0x3cU, 0x1bU, 0x01U, 0x04U, 0xffU, 0x09U, 0x9fU, 0x00U,
            0x37U, 0x80U, 0x27U, 0x00U, 0x9fU, 0x05U, 0x28U, 0x00U, 0x02U, 0x00U, 0x04U, 0x00U, 0x03U, 0x01U, 0x14U, 0xf4U,
            0xffU, 0x00U, 0x84U, 0xffU, 0x09U, 0x9fU, 0x00U, 0x37U, 0x00U, 0x27U, 0x00U, 0x9fU, 0x05U, 0x13U, 0x00U, 0x02U,
            0x00U, 0x09U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
            0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
            0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
            0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
            0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x54U, 0x90U
        };
        static const uint8_t kG24H2ExtDpcd[16] = {
            0x14U, 0x1eU, 0xc4U, 0x81U, 0x01U, 0x00U, 0x01U, 0xc0U,
            0x02U, 0x02U, 0x06U, 0x00U, 0x00U, 0x00U, 0x81U, 0x00U
        };

        AuditHw g24Hw;
        g24Hw.edidRom.assign(kG24H2Edid384, kG24H2Edid384 + sizeof(kG24H2Edid384));
        // Base DPCD advertises only HBR2 (0x14) + EXTENDED_RECEIVER_CAP_FIELD_PRESENT (0x000e = 0x81)!
        g24Hw.dpcd[TB376FC_DPCD_REV]                  = 0x14U;
        g24Hw.dpcd[TB376FC_DPCD_MAX_LINK_RATE]        = TB376FC_DP_RATE_HBR2_CODE;
        g24Hw.dpcd[TB376FC_DPCD_MAX_LANE_COUNT]       = 0xc4U;
        g24Hw.dpcd[TB376FC_DPCD_MAX_DOWNSPREAD]       = 0x01U;
        g24Hw.dpcd[TB376FC_DPCD_TRAINING_AUX_RD_INT]  = 0x81U;
        std::memcpy(g24Hw.extDpcd, kG24H2ExtDpcd, 16U);

        Tb376fcDpMmioOps g24Mmio = { &g24Hw, auditRd32, auditWr32, nullptr, nullptr };
        Tb376fcDpI2cOps  g24I2c  = { &g24Hw, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps g24Rpmh = { &g24Hw, auditRpmhVote };
        Tb376fcDpController g24Ctrl;
        tb376fc_dp_controller_init(&g24Ctrl, TB376FC_DP_STAGE_EXT_DISPLAY);

        Tb376fcDpAltModeEvent g24Plug = { 0U, TB376FC_OTG_CC_CC1, 5U, 4U, false, true, false, 2U };
        REQUIRE(tb376fc_dp_process_altmode_event(
                    &g24Ctrl, &g24Plug, &g24Mmio, &g24I2c, &g24Rpmh,
                    TB376FC_DP_CB2_EXT_IOVA_BASE, 2560U * 4U) == TB376FC_DP_OK);
        // Verify D0 wake, Extended Receiver Cap adoption (HBR3 0x1e + TPS4 0x81), and 0 RPMh LDOB3 writes!
        REQUIRE(g24Hw.dpcd[TB376FC_DPCD_SET_POWER] == 0x01U);
        REQUIRE(g24Ctrl.dpcd[TB376FC_DPCD_MAX_LINK_RATE] == TB376FC_DP_RATE_HBR3_CODE);
        REQUIRE(g24Ctrl.dpcd[TB376FC_DPCD_MAX_DOWNSPREAD] == 0x81U);
        REQUIRE(g24Ctrl.trainRes.trainedRateCode == TB376FC_DP_RATE_HBR3_CODE && g24Ctrl.trainRes.trainedLanes == 4U);
        REQUIRE(!g24Hw.ldob3En && g24Hw.ldob3Mv == 0U && g24Hw.ldob7En && g24Hw.ldob7Mv == 1800U);
        // Verify G24H2 3-block EDID parsing + mode selection + exact 241.7 MHz MND!
        REQUIRE(g24Ctrl.edid.valid && g24Ctrl.edid.blockCount == 3U && g24Ctrl.edid.rawByteCount == 384U);
        REQUIRE(std::strcmp(g24Ctrl.edid.manufacturerId, "HKC") == 0);
        REQUIRE(std::strcmp(g24Ctrl.edid.monitorName, "G24H2") == 0);
        REQUIRE(g24Ctrl.edid.basicAudioSupported && g24Ctrl.edid.lpcmSupported);
        REQUIRE(g24Ctrl.edid.modes[0].hActive == 2560U && g24Ctrl.edid.modes[0].vActive == 1440U);
        REQUIRE(g24Ctrl.edid.modes[0].pixelClkKhz == 241700U && g24Ctrl.edid.modes[0].preferred);
        REQUIRE(g24Ctrl.activeMode.hActive == 2560U && g24Ctrl.activeMode.vActive == 1440U);
        Tb376fcDpPixelMnd g24Mnd;
        REQUIRE(tb376fc_dp_pixel_mnd_calc(1350000U, 241700U, &g24Mnd) == TB376FC_DP_OK);
        REQUIRE(g24Mnd.actualClkKhz == 241700U);
        REQUIRE(g24Mnd.m == 0U || (static_cast<uint64_t>(g24Mnd.m) * 2ULL) <= static_cast<uint64_t>(g24Mnd.n));
    }

    std::printf("  [PASS] Suite 6: Stock-binary reset fixes + trace rotation + real G24H2 3-block EDID & Ext DPCD 0x2200\n");
}

// ============================================================================
// Suite 7: Downstream Audit Fixes (SSC gating, EQ/TPS/CR, MND 2*M<=N)
// ============================================================================
void testSuite7V5DownstreamAuditFixes() {
    // 1. SSC OFF by default (SSC_EN_CENTER=0, DPCD 0x0107=0x00) vs ON when DPCD[3] & 1 (SSC_EN_CENTER=1, DPCD 0x0107=0x10)
    {
        AuditHw hw;
        Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
        uint8_t dpcdNoSsc[16] = {};
        dpcdNoSsc[TB376FC_DPCD_REV]            = 0x14U;
        dpcdNoSsc[TB376FC_DPCD_MAX_LINK_RATE]  = TB376FC_DP_RATE_HBR3_CODE;
        dpcdNoSsc[TB376FC_DPCD_MAX_LANE_COUNT] = 4U | 0x80U; // No TPS3 bit (0x40)
        dpcdNoSsc[TB376FC_DPCD_MAX_DOWNSPREAD] = 0x00U;      // No SSC (0x01), no TPS4 (0x80)
        dpcdNoSsc[TB376FC_DPCD_TRAINING_AUX_RD_INT] = 0x00U; // 400 us
        Tb376fcDpPll4nmConfig pll;
        Tb376fcDpLinkTrainResult tr;
        REQUIRE(tb376fc_dp_link_train_with_dpcd(&mmio, dpcdNoSsc, 4U, &pll, &tr) == TB376FC_DP_OK);
        REQUIRE(!pll.sscEnabled);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_SSC_EN_CENTER] == 0x00U);
        REQUIRE(hw.dpcd[TB376FC_DPCD_DOWNSPREAD_CTRL] == 0x00U);
        // Without TPS3/TPS4 cap bits, MUST select TPS2 (DP_LINK_STATE_TP2 = 0x02)!
        bool sawTp2 = false, sawTp3 = false, sawTp4 = false;
        for (const auto &kv : hw.trace) {
            if (kv.first == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL) {
                if (kv.second == TB376FC_DP_LINK_STATE_TP2) sawTp2 = true;
                if (kv.second == TB376FC_DP_LINK_STATE_TP3) sawTp3 = true;
                if (kv.second == TB376FC_DP_LINK_STATE_TP4) sawTp4 = true;
            }
        }
        REQUIRE(sawTp2 && !sawTp3 && !sawTp4);

        // Enable SSC (dpcd[3]&1) + TPS4 (dpcd[3]&0x80) + EQ interval=1 (4 ms) -> SSC_EN_CENTER=1, DPCD 0x0107=0x10, TPS4!
        hw.trace.clear();
        hw.totalDelayUs = 0U;
        uint8_t dpcdSscTps4[16] = {};
        dpcdSscTps4[TB376FC_DPCD_REV]            = 0x14U;
        dpcdSscTps4[TB376FC_DPCD_MAX_LINK_RATE]  = TB376FC_DP_RATE_HBR3_CODE;
        dpcdSscTps4[TB376FC_DPCD_MAX_LANE_COUNT] = 4U | 0x80U | 0x40U;
        dpcdSscTps4[TB376FC_DPCD_MAX_DOWNSPREAD] = 0x81U; // TPS4 (0x80) | MAX_DOWNSPREAD (0x01)
        dpcdSscTps4[TB376FC_DPCD_TRAINING_AUX_RD_INT] = 0x01U; // 4000 us EQ interval!
        REQUIRE(tb376fc_dp_link_train_with_dpcd(&mmio, dpcdSscTps4, 4U, &pll, &tr) == TB376FC_DP_OK);
        REQUIRE(pll.sscEnabled);
        REQUIRE(hw.regs[TB376FC_DP_PLL_PA + TB376FC_DP_PLL_SSC_EN_CENTER] == 0x01U);
        REQUIRE(hw.dpcd[TB376FC_DPCD_DOWNSPREAD_CTRL] == 0x10U);
        REQUIRE(hw.totalDelayUs >= 4000U);
        sawTp4 = false;
        for (const auto &kv : hw.trace) {
            if (kv.first == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL && kv.second == TB376FC_DP_LINK_STATE_TP4) {
                sawTp4 = true;
            }
        }
        REQUIRE(sawTp4);

        // HBR2 + TPS3 (dpcd[2]&0x40) + EQ interval=4 (16 ms) -> selects TPS3 & waits >= 16000 us!
        hw.trace.clear();
        hw.totalDelayUs = 0U;
        uint8_t dpcdTps3[16] = {};
        dpcdTps3[TB376FC_DPCD_REV]            = 0x12U;
        dpcdTps3[TB376FC_DPCD_MAX_LINK_RATE]  = TB376FC_DP_RATE_HBR2_CODE;
        dpcdTps3[TB376FC_DPCD_MAX_LANE_COUNT] = 4U | 0x80U | 0x40U; // TPS3 supported
        dpcdTps3[TB376FC_DPCD_TRAINING_AUX_RD_INT] = 0x04U;        // 16000 us EQ interval!
        REQUIRE(tb376fc_dp_link_train_with_dpcd(&mmio, dpcdTps3, 4U, &pll, &tr) == TB376FC_DP_OK);
        REQUIRE(hw.totalDelayUs >= 16000U);
        sawTp3 = false;
        for (const auto &kv : hw.trace) {
            if (kv.first == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL && kv.second == TB376FC_DP_LINK_STATE_TP3) {
                sawTp3 = true;
            }
        }
        REQUIRE(sawTp3);
    }

    // 2. Per-swing CR retry counter (>5 total CR attempts across swing ramp 0->1->2 succeeds!)
    {
        struct SwingRampCtx {
            AuditHw base;
            uint32_t crReads = 0U;
        } ctx;
        auto rampRd = [](void *raw, uint64_t pa, uint32_t *outVal) -> int {
            auto *c = static_cast<SwingRampCtx *>(raw);
            return auditRd32(&c->base, pa, outVal);
        };
        auto rampWr = [](void *raw, uint64_t pa, uint32_t val) -> int {
            auto *c = static_cast<SwingRampCtx *>(raw);
            const int rc = auditWr32(&c->base, pa, val);
            // Intercept TP1 writes to TRAINING_LANE0_SET so sink ramps swing 0 (2x) -> 1 (2x) -> 2 (2x) -> LOCK!
            if (pa == TB376FC_DP_AUX_PA + TB376FC_DP_AUX_TRANS_CTRL && (val & TB376FC_DP_AUX_TRANS_GO) != 0U) {
                const uint8_t tp = static_cast<uint8_t>(c->base.dpcd[TB376FC_DPCD_TRAINING_PATTERN_SET] & 0x0fU);
                const bool isI2c = ((val & TB376FC_DP_AUX_TRANS_I2C) != 0U);
                const bool isRead = ((c->base.auxTx[0] & 0x10U) != 0U);
                const uint32_t addr = (static_cast<uint32_t>(c->base.auxTx[0] & 0x0fU) << 16U) |
                                      (static_cast<uint32_t>(c->base.auxTx[1]) << 8U) |
                                      static_cast<uint32_t>(c->base.auxTx[2]);
                if (!isI2c && !isRead && tp == 1U && addr == TB376FC_DPCD_TRAINING_LANE0_SET) {
                    c->crReads += 1U;
                    if (c->crReads <= 6U) {
                        c->base.dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x00U;
                        c->base.dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x00U;
                        const uint8_t nextSw = (c->crReads < 2U) ? 0U : ((c->crReads < 4U) ? 1U : 2U);
                        const uint8_t req = static_cast<uint8_t>(nextSw | (nextSw << 4U));
                        c->base.dpcd[TB376FC_DPCD_ADJUST_REQ_LANE0_1] = req;
                        c->base.dpcd[TB376FC_DPCD_ADJUST_REQ_LANE2_3] = req;
                    } else {
                        c->base.dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x11U;
                        c->base.dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x11U;
                    }
                }
            }
            return rc;
        };
        Tb376fcDpMmioOps mmio = { &ctx, rampRd, rampWr, nullptr, nullptr };
        uint8_t dpcdRamp[16] = {};
        dpcdRamp[TB376FC_DPCD_REV]            = 0x14U;
        dpcdRamp[TB376FC_DPCD_MAX_LINK_RATE]  = TB376FC_DP_RATE_HBR_CODE;
        dpcdRamp[TB376FC_DPCD_MAX_LANE_COUNT] = 4U | 0x80U;
        Tb376fcDpPll4nmConfig pll;
        Tb376fcDpLinkTrainResult tr;
        REQUIRE(tb376fc_dp_link_train_with_dpcd(&mmio, dpcdRamp, 4U, &pll, &tr) == TB376FC_DP_OK);
        REQUIRE(tr.crLocked && tr.eqLocked && tr.crAttempts == 7U && tr.swingLevel[0] == 2U);
    }

    // 3. RCG2 Dual-Edge MND enforces 2 * M <= N across CEA/CVT fractional targets!
    {
        struct MndCase { uint32_t vco; uint32_t tgt; };
        const MndCase cases[] = {
            {  810000U,  74250U },
            {  810000U, 148352U },
            {  810000U, 148500U },
            {  810000U, 241500U },
            { 1350000U, 148352U },
            { 1350000U, 148500U },
            { 1350000U, 241500U },
            { 1350000U, 533250U },
            { 1350000U, 594000U },
        };
        for (const auto &c : cases) {
            Tb376fcDpPixelMnd mnd;
            REQUIRE(tb376fc_dp_pixel_mnd_calc(c.vco, c.tgt, &mnd) == TB376FC_DP_OK);
            if (mnd.m != 0U) {
                REQUIRE(mnd.n > 0U && (static_cast<uint64_t>(mnd.m) * 2ULL) <= static_cast<uint64_t>(mnd.n));
            }
            const uint32_t diff = (mnd.actualClkKhz > c.tgt) ? (mnd.actualClkKhz - c.tgt) : (c.tgt - mnd.actualClkKhz);
            REQUIRE(diff <= 100U); // Within 100 kHz (<0.07%)
        }
    }

    // 4. Verify TB376FC_DP_STEP_SEND_VIDEO formatter string
    REQUIRE(std::strcmp(tb376fc_dp_step_name(TB376FC_DP_STEP_SEND_VIDEO), "SEND_VIDEO") == 0);

    // 5. v8 RC1: Exact Qualcomm TU solver non-underflow proof (eff_ratio >= orig_ratio, 0 FIFO overflow!)
    //    plus widebus pclk/2 pixel clock proof across live G24H2 (241.7 MHz) & golden Android (655.25 MHz)!
    {
        struct TuCase {
            Tb376fcDpTimingMode mode;
            uint32_t linkKhz;
            uint8_t lanes;
            uint8_t bpc;
        };
        const TuCase tuCases[] = {
            // timingId, hActive, hFp, hSw, hBp, hTotal, vActive, vFp, vSw, vBp, vTotal, pclkKhz, hz, hPos, vPos, pref
            // Live HKC G24H2 2560x1440@60Hz 8bpc @ 4L HBR3
            { { 1000U, 2560U, 48U, 32U, 80U, 2720U, 1440U, 3U, 5U, 33U, 1481U, 241700U, 60U, true, false, true },
              TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U },
            // Golden Android HKC G24H2 2560x1440@165Hz 10bpc @ 4L HBR3 (drm_dp.log L161/L168)
            { { 1001U, 2560U, 8U, 32U, 40U, 2640U, 1440U, 13U, 8U, 43U, 1504U, 655250U, 165U, true, false, false },
              TB376FC_DP_RATE_HBR3_KHZ, 4U, 10U },
            // 1920x1080@60Hz 8bpc @ 4L HBR3
            { { 1002U, 1920U, 88U, 44U, 148U, 2200U, 1080U, 4U, 5U, 36U, 1125U, 148500U, 60U, true, true, true },
              TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U },
            // 3840x2160@60Hz 8bpc @ 4L HBR3
            { { 1003U, 3840U, 176U, 88U, 296U, 4400U, 2160U, 8U, 10U, 72U, 2250U, 594000U, 60U, true, true, false },
              TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U },
            // 3840x2160@60Hz 10bpc @ 4L HBR3 (exact rational 11/16 -> tu=32, vb=22, mod=0!)
            { { 1004U, 3840U, 176U, 88U, 296U, 4400U, 2160U, 8U, 10U, 72U, 2250U, 594000U, 60U, true, true, false },
              TB376FC_DP_RATE_HBR3_KHZ, 4U, 10U },
        };
        for (const auto &c : tuCases) {
            Tb376fcDpTuConfig tu;
            REQUIRE(tb376fc_dp_calc_tu(&c.mode, c.linkKhz, c.lanes, c.bpc, &tu) == TB376FC_DP_OK);
            REQUIRE(tu.tuSize >= 32U && tu.tuSize <= 64U);
            REQUIRE(tu.dpTuReg == tu.tuSize - 1U);
            REQUIRE(tu.delayStart >= 1U && tu.delayStart < 1024U);
            const uint64_t rNum = static_cast<uint64_t>(c.mode.pixelClkKhz) * static_cast<uint64_t>(c.bpc) * 3ULL;
            const uint64_t rDen = static_cast<uint64_t>(c.linkKhz) * static_cast<uint64_t>(c.lanes) * 8ULL;
            if (tu.boundaryModEn) {
                REQUIRE(tu.upperCnt >= 1U && tu.upperCnt <= 15U && tu.lowerCnt >= 1U && tu.lowerCnt <= 15U);
                REQUIRE(tu.validLower + 1U == tu.validBoundary);
                const uint64_t lhs = ((static_cast<uint64_t>(tu.upperCnt) * tu.validBoundary) +
                                      (static_cast<uint64_t>(tu.lowerCnt) * tu.validLower)) * rDen;
                const uint64_t rhs = static_cast<uint64_t>(tu.upperCnt + tu.lowerCnt) * tu.tuSize * rNum;
                REQUIRE(lhs >= rhs); // STRICTLY >= 0 FIFO overflow!
            } else {
                REQUIRE(static_cast<uint64_t>(tu.validBoundary) * rDen >= static_cast<uint64_t>(tu.tuSize) * rNum);
                REQUIRE(tu.validBoundary2Reg == 0U);
            }
        }

        // Widebus pixel clock proof: 241700 -> ~120850 kHz, 655250 -> ~327625 kHz (drm_dp.log L161!)
        AuditHw pHw;
        Tb376fcDpMmioOps pMmio = { &pHw, auditRd32, auditWr32, nullptr, nullptr };
        Tb376fcDpPll4nmConfig hbr3Pll;
        REQUIRE(tb376fc_dp_pll_4nm_calc(TB376FC_DP_RATE_HBR3_KHZ, &hbr3Pll) == TB376FC_DP_OK);
        Tb376fcDpPixelMnd mnd241, mnd655;
        REQUIRE(tb376fc_dp_enable_pixel_clocks(&pMmio, &hbr3Pll, 241700U, &mnd241) == TB376FC_DP_OK);
        REQUIRE(mnd241.actualClkKhz >= 120800U && mnd241.actualClkKhz <= 120900U);
        REQUIRE(tb376fc_dp_enable_pixel_clocks(&pMmio, &hbr3Pll, 655250U, &mnd655) == TB376FC_DP_OK);
        REQUIRE(mnd655.actualClkKhz >= 327600U && mnd655.actualClkKhz <= 327650U);
    }

    // 6. v8 RC2: Exact STEP_DISCONN teardown order + Plug #1 -> DISCONN -> Plug #2 re-attach 4L HBR3 LOCK!
    {
        AuditHw rHw;
        Tb376fcDpMmioOps rMmio = { &rHw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpI2cOps  rI2c  = { &rHw, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps rRpmh = { &rHw, auditRpmhVote };
        Tb376fcDpController rCtrl;
        tb376fc_dp_controller_init(&rCtrl, TB376FC_DP_STAGE_EXT_DISPLAY);

        // Plug #1 (TPG path: phase2FbIova=0) -> 4L HBR3 lock + TPG + SEND_VIDEO + AUDIO
        Tb376fcDpAltModeEvent p1 = { 0U, TB376FC_OTG_CC_CC1, 5U, 4U, false, true, false, 1U };
        REQUIRE(tb376fc_dp_process_altmode_event(&rCtrl, &p1, &rMmio, &rI2c, &rRpmh, 0ULL, 0U) == TB376FC_DP_OK);
        REQUIRE(rCtrl.active && rCtrl.linkTrained && rCtrl.tpgActive && rCtrl.audioActive);
        REQUIRE(rCtrl.trainRes.trainedRateCode == TB376FC_DP_RATE_HBR3_CODE && rCtrl.trainRes.trainedLanes == 4U);

        // DISCONN -> verify exact stock dp_ctrl_stream_off / dp_ctrl_off / dp_display_host_deinit write order!
        rHw.trace.clear();
        Tb376fcDpAltModeEvent disc = { 0U, TB376FC_OTG_CC_NONE, 0U, 0U, false, false, false, 2U };
        REQUIRE(tb376fc_dp_process_altmode_event(&rCtrl, &disc, &rMmio, &rI2c, &rRpmh, 0ULL, 0U) == TB376FC_DP_OK);
        REQUIRE(!rCtrl.active && !rCtrl.linkTrained && !rCtrl.tpgActive && !rCtrl.audioActive);

        int idxPushIdle = -1, idxIdleAck = -1, idxDtoOff = -1, idxPixOff = -1;
        int idxMlOff = -1, idxStZero = -1, idxLinkIntfOff = -1, idxLinkOff = -1;
        int idxPdCtl02 = -1, idxAuxCtrlOff = -1, idxAuxCbcrOff = -1;
        for (size_t i = 0U; i < rHw.trace.size(); ++i) {
            const uint64_t pa = rHw.trace[i].first;
            const uint32_t v  = rHw.trace[i].second;
            // Firewall: NEVER disable shared DISPCC AHB/NON_GDSC_AHB or USB3 clocks during DISCONN!
            REQUIRE(pa != TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_AHB_CBCR_OFF);
            REQUIRE(pa != TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_NON_GDSC_AHB_OFF);
            REQUIRE(pa != TB376FC_DP_GCC_USB3_PHY_AUX_PA);
            REQUIRE(pa != TB376FC_DP_GCC_USB3_COM_AUX_PA);
            REQUIRE(pa != TB376FC_DP_GCC_USB3_PIPE_CBCR_PA);
            if (pa == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL && v == TB376FC_DP_LINK_STATE_PUSH_IDLE && idxPushIdle < 0) {
                idxPushIdle = static_cast<int>(i);
            }
            if (pa == TB376FC_DP_AHB_PA + TB376FC_DP_AHB_INTR_STATUS2 && (v & TB376FC_DP_AHB_INTR2_IDLE_ACK) != 0U && idxIdleAck < 0) {
                idxIdleAck = static_cast<int>(i);
            }
            if (pa == TB376FC_DP_P0_PA + TB376FC_DP_P0_DSC_DTO_CTRL && v == TB376FC_DP_P0_DSC_DTO_ACK_BIT && idxDtoOff < 0) {
                idxDtoOff = static_cast<int>(i);
            }
            if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_CBCR_OFF && (v & 1U) == 0U && idxPixOff < 0) {
                idxPixOff = static_cast<int>(i);
            }
            if (pa == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_CTRL && (v & 3U) == 0U && idxMlOff < 0) {
                idxMlOff = static_cast<int>(i);
            }
            if (pa == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL && v == 0U && idxPushIdle >= 0 && idxStZero < 0) {
                idxStZero = static_cast<int>(i);
            }
            if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_INTF_OFF && (v & 1U) == 0U && idxLinkIntfOff < 0) {
                idxLinkIntfOff = static_cast<int>(i);
            }
            if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_CBCR_OFF && (v & 1U) == 0U && idxLinkOff < 0) {
                idxLinkOff = static_cast<int>(i);
            }
            if (pa == TB376FC_DP_PHY_PA + TB376FC_DP_PHY_PD_CTL && v == 0x02U && idxPdCtl02 < 0) {
                idxPdCtl02 = static_cast<int>(i);
            }
            if (pa == TB376FC_DP_AUX_PA + TB376FC_DP_AUX_CTRL && (v & TB376FC_DP_AUX_CTRL_ENABLE) == 0U && idxAuxCtrlOff < 0) {
                idxAuxCtrlOff = static_cast<int>(i);
            }
            if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_AUX_CBCR_OFF && (v & 1U) == 0U && idxAuxCbcrOff < 0) {
                idxAuxCbcrOff = static_cast<int>(i);
            }
        }
        REQUIRE(idxPushIdle >= 0 && idxIdleAck > idxPushIdle && idxDtoOff > idxIdleAck);
        REQUIRE(idxPixOff > idxDtoOff && idxMlOff > idxPixOff && idxStZero > idxMlOff);
        REQUIRE(idxLinkIntfOff > idxStZero && idxLinkOff > idxLinkIntfOff);
        REQUIRE(idxPdCtl02 > idxLinkOff && idxAuxCtrlOff > idxPdCtl02 && idxAuxCbcrOff > idxAuxCtrlOff);

        // Plug #2 re-attach -> cleanly brings clocks back up and trains 4L HBR3 rc=0!
        Tb376fcDpAltModeEvent p2 = { 0U, TB376FC_OTG_CC_CC1, 5U, 4U, false, true, false, 3U };
        REQUIRE(tb376fc_dp_process_altmode_event(&rCtrl, &p2, &rMmio, &rI2c, &rRpmh, 0ULL, 0U) == TB376FC_DP_OK);
        REQUIRE(rCtrl.active && rCtrl.linkTrained && rCtrl.tpgActive && rCtrl.audioActive);
        REQUIRE(rCtrl.trainRes.trainedRateCode == TB376FC_DP_RATE_HBR3_CODE && rCtrl.trainRes.trainedLanes == 4U);
        REQUIRE(rHw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == TB376FC_DP_LINK_STATE_SEND_VIDEO);
        REQUIRE(rHw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_READY] == TB376FC_DP_LINK_READY_VIDEO_BIT);
        REQUIRE((rHw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_AUX_CBCR_OFF] & (UINT32_C(1) << 31)) == 0U);
        REQUIRE((rHw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_CBCR_OFF] & (UINT32_C(1) << 31)) == 0U);
        REQUIRE((rHw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_PIXEL0_CBCR_OFF] & (UINT32_C(1) << 31)) == 0U);
    }

    std::printf("  [PASS] Suite 7: v5+v8 audit fixes (SSC, EQ/CR, RCG2, TU non-underflow, widebus, DISCONN/Plug#2)\n");
}

// ============================================================================
// Suite 8: v9 Root-Cause VerifySwap Fixes + DPU 12.0.3 (0xC0030000) Live Scanout
// ============================================================================
void testSuite8V9VerifySwapAndDpu12Scanout() {
    AuditHw hw;
    Tb376fcDpMmioOps   mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
    Tb376fcDpExtCb2Ops cb2  = { &hw, auditCb2Map };

    // Build exact HKC G24H2 2560x1440@60Hz timing mode (matches live v8-prod capture!)
    Tb376fcDpTimingMode hkcMode = {};
    hkcMode.timingId    = 1000U;
    hkcMode.hActive     = 2560U;
    hkcMode.hFrontPorch = 48U;
    hkcMode.hSyncWidth  = 32U;
    hkcMode.hBackPorch  = 80U;
    hkcMode.hTotal      = 2720U;
    hkcMode.vActive     = 1440U;
    hkcMode.vFrontPorch = 3U;
    hkcMode.vSyncWidth  = 5U;
    hkcMode.vBackPorch  = 33U;
    hkcMode.vTotal      = 1481U;
    hkcMode.pixelClkKhz = 241500U;
    hkcMode.refreshHz   = 60U;
    hkcMode.hSyncPos    = true;
    hkcMode.vSyncPos    = false;
    hkcMode.preferred   = true;

    Tb376fcDpEdidInfo edid = {};
    edid.valid      = true;
    edid.blockCount = 2U;
    edid.widthCm    = 53U;
    edid.heightCm   = 30U;
    edid.modeCount  = 1U;
    edid.modes[0]   = hkcMode;

    // Simulate active DP_P0 TPG + Widebus + Stream Enable state prior to first WindowServer swap
    REQUIRE(tb376fc_dp_program_msa_rate(&mmio, &hkcMode, TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U, true) == TB376FC_DP_OK);
    REQUIRE(tb376fc_dp_tpg_enable(&mmio, &hkcMode) == TB376FC_DP_OK);
    REQUIRE((hw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_STREAM_CTRL] & UINT32_C(0x101)) == UINT32_C(0x101));
    REQUIRE((hw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_INTF_CONFIG] & TB376FC_DP_P0_INTF_DATABUS_WIDEN) != 0U);

    Tb376fcDpExtDisplayState st;
    tb376fc_dp_ext_disp_init(&st);
    uint8_t uuid[16] = {};
    tb376fc_dp_build_ext_uuid(&edid, UINT64_C(0x376fc00000000a5), uuid);
    REQUIRE(tb376fc_dp_ext_disp_connect(&st, &edid, &hkcMode, nullptr, uuid) == TB376FC_DP_OK);
    REQUIRE(st.connected && st.powered && !st.dpuConfigured && !st.blankActive);
    REQUIRE(st.dpuTopo.ctlLayerActive == TB376FC_DP_CTL_LM2_ACTIVE_BIT);

    auto makePages = [](uint64_t basePa, uint32_t cnt) {
        std::vector<uint64_t> p(cnt);
        for (uint32_t i = 0U; i < cnt; ++i) {
            p[i] = basePa + static_cast<uint64_t>(i) * 4096ULL;
        }
        return p;
    };

    // 1. RC-1 + RC-2: Exact QuartzCore clone_update pillarboxed 2304x1440@(128,0) on 2560x1440
    //    AND '&BGA' with planes == 1!
    constexpr uint32_t kCloneW = 2304U, kCloneH = 1440U, kCloneStride = kCloneW * 4U;
    constexpr uint64_t kCloneAlloc = static_cast<uint64_t>(kCloneStride) * kCloneH;
    constexpr uint32_t kClonePages = static_cast<uint32_t>((kCloneAlloc + 4095ULL) / 4096ULL);
    auto clonePages = makePages(UINT64_C(0x884000000), kClonePages);

    Tb376fcDpExtSwapReq rClone = {};
    rClone.surfaceKey  = UINT64_C(0xfffffff020001000);
    rClone.width       = kCloneW;
    rClone.height      = kCloneH;
    rClone.strideBytes = kCloneStride;
    rClone.format      = TB376FC_DP_EXT_FMT_BGRX8888; // '&BGA'
    rClone.planes      = 1U;                          // RC-2: '&BGA' with planes == 1 MUST pass!
    rClone.allocBytes  = kCloneAlloc;
    rClone.memLength   = static_cast<uint64_t>(kClonePages) * 4096ULL;
    rClone.pages       = clonePages.data();
    rClone.pageCount   = kClonePages;
    rClone.srcX        = 0U;   rClone.srcY = 0U; rClone.srcW = kCloneW; rClone.srcH = kCloneH;
    rClone.dstX        = 128U; rClone.dstY = 0U; rClone.dstW = kCloneW; rClone.dstH = kCloneH;
    rClone.bgColor     = UINT32_C(0xff000000);
    rClone.transform   = 0U;
    rClone.layerIndex  = 1U;

    REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &rClone));
    REQUIRE(st.lastRejectReason == TB376FC_DP_EXT_REJECT_NONE);

    // Negative validation checks (exact reject reason codes!)
    {
        auto rBadBgraPlanes = rClone;
        rBadBgraPlanes.format = TB376FC_DP_EXT_FMT_BGRA8888;
        rBadBgraPlanes.planes = 1U; // 'BGRA' requires planes == 0
        REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &rBadBgraPlanes));
        REQUIRE(st.lastRejectReason == TB376FC_DP_EXT_REJECT_FORMAT);

        auto rBadBgaPlanes2 = rClone;
        rBadBgaPlanes2.planes = 2U; // '&BGA' allows planes <= 1 only
        REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &rBadBgaPlanes2));
        REQUIRE(st.lastRejectReason == TB376FC_DP_EXT_REJECT_FORMAT);

        auto rYuv = rClone;
        rYuv.format = UINT32_C(0x34323066); // '420f'
        rYuv.planes = 2U;
        REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &rYuv));
        REQUIRE(st.lastRejectReason == TB376FC_DP_EXT_REJECT_FORMAT);

        auto rScaled = rClone;
        rScaled.dstX = 0U; rScaled.dstW = 2560U; // srcW(2304) != dstW(2560)
        REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &rScaled));
        REQUIRE(st.lastRejectReason == TB376FC_DP_EXT_REJECT_SCALE);

        auto rOobDst = rClone;
        rOobDst.dstX = 300U; // 300 + 2304 = 2604 > 2560
        REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &rOobDst));
        REQUIRE(st.lastRejectReason == TB376FC_DP_EXT_REJECT_RECT);

        auto rOobSrc = rClone;
        rOobSrc.srcX = 16U; // 16 + 2304 > 2304
        REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &rOobSrc));
        REQUIRE(st.lastRejectReason == TB376FC_DP_EXT_REJECT_RECT);

        auto rRot = rClone;
        rRot.transform = 1U;
        REQUIRE(!tb376fc_dp_ext_disp_validate_swap(&st, &rRot));
        REQUIRE(st.lastRejectReason == TB376FC_DP_EXT_REJECT_TRANSFORM);
    }

    // Submit first real swap -> TPG -> DPU 12.0.3 (0xC0030000) handoff!
    const size_t traceStart = hw.trace.size();
    uint64_t flipIova = 0ULL;
    REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rClone, &mmio, &cb2, &flipIova) == TB376FC_DP_OK);
    REQUIRE(st.dpuConfigured && !st.blankActive && flipIova == TB376FC_DP_CB2_EXT_IOVA_BASE);
    REQUIRE(st.activeDstX == 128U && st.activeDstW == 2304U && st.activeDstH == 1440U);

    // Verify DP_P0 TPG disabled cleanly while keeping stream enable BIT(8) & widebus BIT(4)!
    REQUIRE(hw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_TPG_MAIN_CTRL] == 0U);
    REQUIRE((hw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_STREAM_CTRL] & UINT32_C(0x101)) == UINT32_C(0x100));
    REQUIRE((hw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_INTF_CONFIG] & TB376FC_DP_P0_INTF_DATABUS_WIDEN) != 0U);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == TB376FC_DP_LINK_STATE_SEND_VIDEO);

    // Verify DPU 12.0.3 DMA_0, LM_2, and CTL_1 registers!
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC_SIZE] == ((1440U << 16U) | 2304U));
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_OUT_SIZE] == ((1440U << 16U) | 2304U));
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_OUT_XY] == 128U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC0_ADDR] == static_cast<uint32_t>(flipIova));
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC_YSTRIDE0] == kCloneStride);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_OUT_SIZE] == ((1440U << 16U) | 2560U));
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BG_SRC_SEL_V1] == TB376FC_DP_LM_SRC_SEL_NONE);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1] == TB376FC_DP_LM_SRC_SEL_DMA0_REC0);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1 + TB376FC_DP_LM_BLEND_STAGE_STRIDE] == TB376FC_DP_LM_SRC_SEL_NONE);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BORDER_COLOR_0_10B] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BORDER_COLOR_1_10B] == UINT32_C(0x03ff0000));
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_LAYER_2] == TB376FC_DP_CTL_LAYER2_DMA0_STAGE0);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE] == TB376FC_DP_CTL_FETCH_DMA0_BIT);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_PIPE_ACTIVE] == TB376FC_DP_CTL_FETCH_DMA0_BIT);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_LAYER_ACTIVE] == TB376FC_DP_CTL_LM2_ACTIVE_BIT);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_DSC_ACTIVE] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_WB_ACTIVE] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_CWB_ACTIVE] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_CDM_ACTIVE] == 0U);

    // Strict ordering check: INTF_0 TIMING_EN = 1 MUST occur STRICTLY AFTER CTL_1 CTL_START = 1!
    int idxCtlStart = -1, idxTimingEn1 = -1;
    for (size_t i = traceStart; i < hw.trace.size(); ++i) {
        if (hw.trace[i].first == (TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_START) && hw.trace[i].second == 1U) {
            idxCtlStart = static_cast<int>(i);
        }
        if (hw.trace[i].first == (TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_TIMING_EN) && hw.trace[i].second == 1U) {
            idxTimingEn1 = static_cast<int>(i);
        }
    }
    REQUIRE(idxCtlStart >= 0 && idxTimingEn1 > idxCtlStart);

    // 2. Dynamic live geometry switch: Portrait mirror 900x1440@(830,0) -> Sub-cropped rect -> Fullscreen 2560x1440
    //    MUST update DMA_0 rects WITHOUT toggling INTF_0 TIMING_EN!
    {
        constexpr uint32_t kPortW = 900U, kPortH = 1440U, kPortStride = kPortW * 4U;
        constexpr uint64_t kPortAlloc = static_cast<uint64_t>(kPortStride) * kPortH;
        constexpr uint32_t kPortPages = static_cast<uint32_t>((kPortAlloc + 4095ULL) / 4096ULL);
        auto portPages = makePages(UINT64_C(0x886000000), kPortPages);

        Tb376fcDpExtSwapReq rPort = {};
        rPort.surfaceKey  = UINT64_C(0xfffffff020002000);
        rPort.width       = kPortW;   rPort.height = kPortH;
        rPort.strideBytes = kPortStride;
        rPort.format      = TB376FC_DP_EXT_FMT_BGRA8888;
        rPort.planes      = 0U;
        rPort.allocBytes  = kPortAlloc;
        rPort.memLength   = static_cast<uint64_t>(kPortPages) * 4096ULL;
        rPort.pages       = portPages.data();
        rPort.pageCount   = kPortPages;
        rPort.srcW        = kPortW;   rPort.srcH = kPortH;
        rPort.dstX        = 830U;     rPort.dstY = 0U; rPort.dstW = kPortW; rPort.dstH = kPortH;
        rPort.bgColor     = UINT32_C(0xff000000);

        const size_t flipTrace0 = hw.trace.size();
        uint64_t portIova = 0ULL;
        REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &rPort));
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rPort, &mmio, &cb2, &portIova) == TB376FC_DP_OK);
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_OUT_SIZE] == ((1440U << 16U) | 900U));
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_OUT_XY] == 830U);
        for (size_t i = flipTrace0; i < hw.trace.size(); ++i) {
            REQUIRE(hw.trace[i].first != (TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_TIMING_EN));
        }

        // Sub-cropped source rect inside clone surface: src=(64,32,1920,1080) -> dst=(320,180,1920,1080)
        auto rCrop = rClone;
        rCrop.pages = nullptr; rCrop.pageCount = 0U; // CB2 cache hit!
        rCrop.srcX = 64U; rCrop.srcY = 32U; rCrop.srcW = 1920U; rCrop.srcH = 1080U;
        rCrop.dstX = 320U; rCrop.dstY = 180U; rCrop.dstW = 1920U; rCrop.dstH = 1080U;
        uint64_t cropIova = 0ULL;
        REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &rCrop));
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rCrop, &mmio, &cb2, &cropIova) == TB376FC_DP_OK);
        const uint32_t expectAddr = static_cast<uint32_t>(cropIova + (32ULL * kCloneStride) + (64ULL * 4ULL));
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC0_ADDR] == expectAddr);
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_OUT_SIZE] == ((1080U << 16U) | 1920U));
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_OUT_XY] == ((180U << 16U) | 320U));
    }

    // 3. Blank swap after active DPU12 scanout + resume on next real frame!
    {
        Tb376fcDpExtSwapReq rBlank = {};
        rBlank.isBlank = true;
        rBlank.bgColor = UINT32_C(0xff102030); // A=0xff, B=0x10, G=0x20, R=0x30
        REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &rBlank));
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rBlank, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
        REQUIRE(st.blankActive && st.dpuConfigured);
        REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1] == TB376FC_DP_LM_SRC_SEL_NONE);
        REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE] == 0U);
        REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_PIPE_ACTIVE] == 0U);
        REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_LAYER_2] == TB376FC_DP_CTL_LAYER_BORDER_OUT);
        const uint32_t g10 = (0x20U << 2U) | (0x20U >> 6U);
        const uint32_t b10 = (0x10U << 2U) | (0x10U >> 6U);
        const uint32_t r10 = (0x30U << 2U) | (0x30U >> 6U);
        REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BORDER_COLOR_0_10B] == (g10 | (b10 << 16U)));
        REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BORDER_COLOR_1_10B] == (r10 | (UINT32_C(0x3ff) << 16U)));

        // Resume real frame
        auto rRes = rClone;
        rRes.pages = nullptr; rRes.pageCount = 0U;
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rRes, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
        REQUIRE(!st.blankActive);
        REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1] == TB376FC_DP_LM_SRC_SEL_DMA0_REC0);
        REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_PIPE_ACTIVE] == TB376FC_DP_CTL_FETCH_DMA0_BIT);
    }

    // 4. Clean DISCONN (quiesces DPU 12.0.3 LM_2+CTL_1+INTF_0 + 25ms drain + CB2 unmap) -> Plug #2 4K Dual-LM!
    REQUIRE(tb376fc_dp_ext_disp_disconnect(&st, &mmio, &cb2) == TB376FC_DP_OK);
    REQUIRE(!st.connected && !st.dpuConfigured && !st.blankActive);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1] == TB376FC_DP_LM_SRC_SEL_NONE);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_PIPE_ACTIVE] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_LAYER_ACTIVE] == 0U);

    // Plug #2: 4K UHD (3840x2160) Dual-LM clipped sub-rect (3456x2160@(192,0)) + left-half-only (1200x2160@(100,0))!
    Tb376fcDpTimingMode uhdMode = {};
    uhdMode.timingId = 1001U;
    uhdMode.hActive = 3840U; uhdMode.hFrontPorch = 176U; uhdMode.hSyncWidth = 88U; uhdMode.hBackPorch = 296U; uhdMode.hTotal = 4400U;
    uhdMode.vActive = 2160U; uhdMode.vFrontPorch = 8U;   uhdMode.vSyncWidth = 10U; uhdMode.vBackPorch = 72U;  uhdMode.vTotal = 2250U;
    uhdMode.pixelClkKhz = 594000U; uhdMode.refreshHz = 60U; uhdMode.preferred = true;
    REQUIRE(tb376fc_dp_ext_disp_connect(&st, &edid, &uhdMode, nullptr, uuid) == TB376FC_DP_OK);
    REQUIRE(st.dpuTopo.dualLm && st.dpuTopo.lmWidth == 1920U);
    REQUIRE(st.dpuTopo.ctlLayerActive == (TB376FC_DP_CTL_LM2_ACTIVE_BIT | TB376FC_DP_CTL_LM3_ACTIVE_BIT));

    constexpr uint32_t k4kCloneW = 3456U, k4kCloneH = 2160U, k4kCloneStride = k4kCloneW * 4U;
    constexpr uint64_t k4kCloneAlloc = static_cast<uint64_t>(k4kCloneStride) * k4kCloneH; // 29,859,840 B <= 32 MiB
    constexpr uint32_t k4kClonePages = static_cast<uint32_t>((k4kCloneAlloc + 4095ULL) / 4096ULL);
    auto uhdPages = makePages(UINT64_C(0x88a000000), k4kClonePages);
    Tb376fcDpExtSwapReq r4kPillar = {};
    r4kPillar.surfaceKey  = UINT64_C(0xfffffff030001000);
    r4kPillar.width       = k4kCloneW; r4kPillar.height = k4kCloneH;
    r4kPillar.strideBytes = k4kCloneStride;
    r4kPillar.format      = TB376FC_DP_EXT_FMT_BGRA8888;
    r4kPillar.allocBytes  = k4kCloneAlloc;
    r4kPillar.memLength   = static_cast<uint64_t>(k4kClonePages) * 4096ULL;
    r4kPillar.pages       = uhdPages.data();
    r4kPillar.pageCount   = k4kClonePages;
    r4kPillar.srcW        = k4kCloneW; r4kPillar.srcH = k4kCloneH;
    r4kPillar.dstX        = 192U; r4kPillar.dstY = 0U; r4kPillar.dstW = k4kCloneW; r4kPillar.dstH = k4kCloneH;
    r4kPillar.bgColor     = UINT32_C(0xff000000);

    uint64_t uhdIova = 0ULL;
    REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &r4kPillar));
    REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &r4kPillar, &mmio, &cb2, &uhdIova) == TB376FC_DP_OK);
    REQUIRE(st.dpuConfigured);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_OP_MODE] == TB376FC_DP_LM_OP_MODE_RIGHT_MIXER);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_OUT_SIZE] == ((2160U << 16U) | 1728U));
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_OUT_XY] == 192U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC0_ADDR] == static_cast<uint32_t>(uhdIova));
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA1_PA + TB376FC_DP_SSPP_OUT_SIZE] == ((2160U << 16U) | 1728U));
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA1_PA + TB376FC_DP_SSPP_OUT_XY] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA1_PA + TB376FC_DP_SSPP_SRC0_ADDR] == static_cast<uint32_t>(uhdIova + 1728ULL * 4ULL));
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1] == TB376FC_DP_LM_SRC_SEL_DMA0_REC0);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1] == TB376FC_DP_LM_SRC_SEL_DMA1_REC0);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE] == UINT32_C(0x3));
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_PIPE_ACTIVE] == UINT32_C(0x3));
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_LAYER_ACTIVE] == UINT32_C(0x0c));

    // Left-half-only rect on Dual-LM: DMA_0 active, DMA_1 disabled (LM_3 border color only!)
    auto rLeftOnly = r4kPillar;
    rLeftOnly.pages = nullptr; rLeftOnly.pageCount = 0U;
    rLeftOnly.srcW = 1200U; rLeftOnly.srcH = 2160U;
    rLeftOnly.dstX = 100U;  rLeftOnly.dstY = 0U; rLeftOnly.dstW = 1200U; rLeftOnly.dstH = 2160U;
    REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &rLeftOnly));
    REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rLeftOnly, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_OUT_SIZE] == ((2160U << 16U) | 1200U));
    REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_OUT_XY] == 100U);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1] == TB376FC_DP_LM_SRC_SEL_DMA0_REC0);
    REQUIRE(hw.regs[TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1] == TB376FC_DP_LM_SRC_SEL_NONE);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE] == TB376FC_DP_CTL_FETCH_DMA0_BIT);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_PIPE_ACTIVE] == TB376FC_DP_CTL_FETCH_DMA0_BIT);
    REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_LAYER_3] == TB376FC_DP_CTL_LAYER_BORDER_OUT);

    // 5. v10 Bug A: tb376fc_dp_ext_resolve_active_layer pre-start (validateSwap) & post-start (kickSwapQueue)
    //    Exact live v9 smoking gun: m0=0x80000007, m1=0x80000007, m2=0xff000000, surfaces[0]!=null!
    {
        uint32_t layer = 99U, bg = 0U, rej = 99U;
        bool isBlank = true, waitReady = true;

        // Pre-start (validateSwap): m0=0x80000007, m1=0x80000006 -> layer 0 active
        REQUIRE(tb376fc_dp_ext_resolve_active_layer(
            0x80000007U, 0x80000006U, 0xff000000U, 0x1U, false, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(layer == 0U && !isBlank && !waitReady && bg == 0xff000000U && rej == TB376FC_DP_EXT_REJECT_NONE);

        // Pre-start: m1==m0 with non-null surface MUST still fail (pre-start strict!)
        REQUIRE(!tb376fc_dp_ext_resolve_active_layer(
            0x80000007U, 0x80000007U, 0xff000000U, 0x1U, false, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(!waitReady && rej == TB376FC_DP_EXT_REJECT_MASKS);

        // Post-start (kickSwapQueue): EXACT live v9 capture m=80000007/80000007/ff000000 with surf[0]!=null -> layer 0!
        REQUIRE(tb376fc_dp_ext_resolve_active_layer(
            0x80000007U, 0x80000007U, 0xff000000U, 0x1U, true, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(layer == 0U && !isBlank && !waitReady && bg == 0xff000000U && rej == TB376FC_DP_EXT_REJECT_NONE);

        // Post-start: layer 1 alone (0x2), layers 0+1 (0x3 -> layer 1), layer 2 (0x4), layer 3 (0x8)
        REQUIRE(tb376fc_dp_ext_resolve_active_layer(
            0x80000007U, 0x80000007U, 0xff000000U, 0x2U, true, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(layer == 1U && !isBlank && !waitReady);
        REQUIRE(tb376fc_dp_ext_resolve_active_layer(
            0x80000007U, 0x80000007U, 0xff000000U, 0x3U, true, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(layer == 1U && !isBlank && !waitReady);
        REQUIRE(tb376fc_dp_ext_resolve_active_layer(
            0x80000007U, 0x80000007U, 0xff000000U, 0x4U, true, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(layer == 2U && !isBlank && !waitReady);
        REQUIRE(tb376fc_dp_ext_resolve_active_layer(
            0x8000000fU, 0x8000000fU, 0xff000000U, 0x8U, true, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(layer == 3U && !isBlank && !waitReady);

        // Post-start: pending IOSurface (m0 != m1) -> waitReady=true, rej=NONE (defer cleanly, NO error, NO retire!)
        REQUIRE(!tb376fc_dp_ext_resolve_active_layer(
            0x80000007U, 0x80000006U, 0xff000000U, 0x1U, true, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(waitReady && rej == TB376FC_DP_EXT_REJECT_NONE);

        // Post-start: genuine blank swap (m0==m1, surfMask==0) -> isBlank=true, bg preserved!
        REQUIRE(tb376fc_dp_ext_resolve_active_layer(
            0x80000007U, 0x80000007U, 0xff102030U, 0x0U, true, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(isBlank && !waitReady && bg == 0xff102030U && rej == TB376FC_DP_EXT_REJECT_NONE);

        // Post-start: malformed cases MUST reject with TB376FC_DP_EXT_REJECT_MASKS (and waitReady=false)
        REQUIRE(!tb376fc_dp_ext_resolve_active_layer(
            0x80000007U, 0x80000007U, 0xff000000U, 0x5U, true, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(!waitReady && rej == TB376FC_DP_EXT_REJECT_MASKS);
        REQUIRE(!tb376fc_dp_ext_resolve_active_layer(
            0x80000007U, 0x80000007U, 0xff000000U, 0x8U, true, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(!waitReady && rej == TB376FC_DP_EXT_REJECT_MASKS);
        REQUIRE(!tb376fc_dp_ext_resolve_active_layer(
            0x80000017U, 0x80000017U, 0xff000000U, 0x1U, true, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(!waitReady && rej == TB376FC_DP_EXT_REJECT_MASKS);
        REQUIRE(!tb376fc_dp_ext_resolve_active_layer(
            0x00000000U, 0x00000000U, 0x00000000U, 0x0U, true, &layer, &isBlank, &waitReady, &bg, &rej));
        REQUIRE(!waitReady && rej == TB376FC_DP_EXT_REJECT_MASKS);
    }

    // 6. v10 Bug B: Plug #1 -> DISCONN -> Plug #2 -> DISCONN -> Plug #3 silicon reset parity
    //    + DP_AHB_SW_RESET WITH LINK_CLK ON + MST/FEC clear + 2L MF zero-BCR + CR-failure OTGR 0x30/0x31 diag!
    {
        AuditHw bHw;
        Tb376fcDpMmioOps bMmio = { &bHw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpI2cOps  bI2c  = { &bHw, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps bRpmh = { &bHw, auditRpmhVote };
        Tb376fcDpController bCtrl;
        tb376fc_dp_controller_init(&bCtrl, TB376FC_DP_STAGE_EXT_DISPLAY);

        for (uint32_t cycle = 1U; cycle <= 3U; ++cycle) {
            // Seed dirty MST/FEC bits on Plug #2+ to verify trainSingleRateLanes scrubs them!
            if (cycle >= 2U) {
                bHw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_CTRL] |=
                    (TB376FC_DP_LINK_MAINLINK_MST_MASK | TB376FC_DP_LINK_MAINLINK_FEC_MASK);
            }
            bHw.trace.clear();
            bHw.sawSendVideoLinkReadyPolls = 0U;
            Tb376fcDpAltModeEvent plugEvt = { 0U, TB376FC_OTG_CC_CC1, 5U, 4U, false, true, false, cycle * 2U - 1U };
            REQUIRE(tb376fc_dp_process_altmode_event(&bCtrl, &plugEvt, &bMmio, &bI2c, &bRpmh, 0ULL, 0U) == TB376FC_DP_OK);
            REQUIRE(bCtrl.active && bCtrl.linkTrained && bCtrl.tpgActive && bCtrl.audioActive);
            REQUIRE(bCtrl.trainRes.trainedRateCode == TB376FC_DP_RATE_HBR3_CODE && bCtrl.trainRes.trainedLanes == 4U);
            REQUIRE((bHw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_CTRL] &
                     (TB376FC_DP_LINK_MAINLINK_MST_MASK | TB376FC_DP_LINK_MAINLINK_FEC_MASK)) == 0U);
            REQUIRE((bHw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_STREAM_CTRL] & UINT32_C(0x101)) == UINT32_C(0x101));

            // Verify exact silicon register ordering on EVERY plug (Plug #1, #2, #3):
            //   0x150008/0x150000 POR -> USB3_DP_COM -> DP_AHB_PHY_CTRL(5->0) -> DP_PHY_CFG=0 ->
            //   DISPCC_LINK_CBCR -> DP_AHB_SW_RESET(1->0) -> DP_LINK_STATE_CTRL=TP1!
            int idxBcrDone = -1, idxLastCom = -1, idxPhyRstClr = -1, idxPhyCfgZero = -1;
            int idxLinkClkOn = -1, idxSwRstSet = -1, idxSwRstClr = -1, idxStateTp1 = -1;
            for (size_t i = 0U; i < bHw.trace.size(); ++i) {
                const uint64_t pa = bHw.trace[i].first;
                const uint32_t v  = bHw.trace[i].second;
                REQUIRE(!tb376fc_dp_is_forbidden_pa(pa, 4ULL, false));
                if (pa == TB376FC_DP_GCC_USB3_DP_BCR_PA && v == 0U) idxBcrDone = static_cast<int>(i);
                if (pa >= TB376FC_DP_QMP_COM_PA && pa < TB376FC_DP_QMP_COM_PA + 0x20ULL) idxLastCom = static_cast<int>(i);
                if (pa == TB376FC_DP_AHB_PA + TB376FC_DP_AHB_PHY_CTRL && v == 0U) idxPhyRstClr = static_cast<int>(i);
                if (pa == TB376FC_DP_PHY_PA + TB376FC_DP_PHY_CFG && v == 0U && idxPhyCfgZero < 0) idxPhyCfgZero = static_cast<int>(i);
                if (pa == TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_CBCR_OFF && (v & 1U) != 0U && idxLinkClkOn < 0) {
                    idxLinkClkOn = static_cast<int>(i);
                }
                if (pa == TB376FC_DP_AHB_PA + TB376FC_DP_AHB_SW_RESET && (v & 1U) != 0U && idxSwRstSet < 0) {
                    idxSwRstSet = static_cast<int>(i);
                }
                if (pa == TB376FC_DP_AHB_PA + TB376FC_DP_AHB_SW_RESET && (v & 1U) == 0U && idxSwRstSet >= 0 && idxSwRstClr < 0) {
                    idxSwRstClr = static_cast<int>(i);
                }
                if (pa == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL && v == TB376FC_DP_LINK_STATE_TP1 && idxStateTp1 < 0) {
                    idxStateTp1 = static_cast<int>(i);
                }
            }
            REQUIRE(idxBcrDone >= 0 && idxLastCom > idxBcrDone && idxPhyRstClr > idxLastCom);
            REQUIRE(idxPhyCfgZero > idxPhyRstClr && idxLinkClkOn > idxPhyCfgZero);
            REQUIRE(idxSwRstSet > idxLinkClkOn && idxSwRstClr > idxSwRstSet && idxStateTp1 > idxSwRstClr);
            REQUIRE(bHw.sawSendVideoLinkReadyPolls >= 2U); // Polled on TP1/EQ + SEND_VIDEO!

            // Unplug -> DISCONN clears BOTH TPG bit 0 and stream-enable bit 8 on DP_P0_STREAM_CTRL!
            Tb376fcDpAltModeEvent discEvt = { 0U, TB376FC_OTG_CC_NONE, 0U, 0U, false, false, false, cycle * 2U };
            REQUIRE(tb376fc_dp_process_altmode_event(&bCtrl, &discEvt, &bMmio, &bI2c, &bRpmh, 0ULL, 0U) == TB376FC_DP_OK);
            REQUIRE(!bCtrl.active && !bCtrl.linkTrained);
            REQUIRE((bHw.regs[TB376FC_DP_P0_PA + TB376FC_DP_P0_STREAM_CTRL] & UINT32_C(0x101)) == 0U);
        }

        // 2-lane MF (Pin Assignment D, multiFunc=true) Plug #1 -> DISCONN -> Plug #2:
        //   ZERO writes to 0x00150008 or 0x00150000 when live USB3 SS already has BCRs deasserted!
        bHw.regs[TB376FC_DP_GCC_USB3_PHY_BCR_PA]   = 0U;
        bHw.regs[TB376FC_DP_GCC_USB3_DP_BCR_PA]    = 0U;
        bHw.regs[TB376FC_DP_GCC_USB3_PIPE_CBCR_PA] = 1U;
        bHw.usb3Concurrent = false;
        for (uint32_t mfCycle = 1U; mfCycle <= 2U; ++mfCycle) {
            bHw.trace.clear();
            Tb376fcDpAltModeEvent mfPlug = { 0U, TB376FC_OTG_CC_CC2, 6U, 2U, true, true, false, 10U + mfCycle * 2U - 1U };
            REQUIRE(tb376fc_dp_process_altmode_event(&bCtrl, &mfPlug, &bMmio, &bI2c, &bRpmh, 0ULL, 0U) == TB376FC_DP_OK);
            REQUIRE(bCtrl.active && bCtrl.linkTrained && bCtrl.trainRes.trainedLanes == 2U);
            for (const auto &kv : bHw.trace) {
                REQUIRE(!tb376fc_dp_is_forbidden_pa(kv.first, 4ULL, true));
                REQUIRE(kv.first != TB376FC_DP_GCC_USB3_DP_BCR_PA && kv.first != TB376FC_DP_GCC_USB3_PHY_BCR_PA);
            }
            Tb376fcDpAltModeEvent mfDisc = { 0U, TB376FC_OTG_CC_NONE, 0U, 0U, false, false, false, 10U + mfCycle * 2U };
            REQUIRE(tb376fc_dp_process_altmode_event(&bCtrl, &mfDisc, &bMmio, &bI2c, &bRpmh, 0ULL, 0U) == TB376FC_DP_OK);
        }

        // CR-failure OTGR diagnostic test: force CR=0 on all attempts with adjust_req=0x21/0x21
        // and verify BOTH OTGR DP_ERR records 0x30 (DPCD 0x202..0x207 + swing/pre + PHY_STATUS/PD_CTL)
        // and 0x31 (MAINLINK_CTRL + MAINLINK_READY + PHY_CFG) are logged + SPARE0 lane fallback runs!
        struct CrFailHw : public AuditHw {
            std::set<uint32_t> spare0LanesSeen;
        } cfHw;
        auto cfWr = [](void *raw, uint64_t pa, uint32_t val) -> int {
            auto *h = static_cast<CrFailHw *>(raw);
            if (pa == TB376FC_DP_PHY_PA + TB376FC_DP_PHY_SPARE0) {
                h->spare0LanesSeen.insert(val & 0x0fU);
            }
            const int r = auditWr32(raw, pa, val);
            // Override runAux() so sink NEVER sets CR_DONE and requests swing=1/pre=2 (0x99: bits[1:0]=1, [3:2]=2)!
            h->dpcd[TB376FC_DPCD_LANE0_1_STATUS]    = 0x00U;
            h->dpcd[TB376FC_DPCD_LANE2_3_STATUS]    = 0x00U;
            h->dpcd[TB376FC_DPCD_LANE_ALIGN_STATUS] = 0x00U;
            h->dpcd[TB376FC_DPCD_SINK_STATUS]       = 0x00U;
            h->dpcd[TB376FC_DPCD_ADJUST_REQ_LANE0_1] = 0x99U;
            h->dpcd[TB376FC_DPCD_ADJUST_REQ_LANE2_3] = 0x99U;
            return r;
        };
        Tb376fcDpMmioOps cfMmio = { &cfHw, auditRd32, cfWr, nullptr, auditUdelay };
        cfHw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_SPARE0] = 0x14U;
        uint8_t sinkCaps[16] = {};
        sinkCaps[TB376FC_DPCD_REV]            = 0x14U;
        sinkCaps[TB376FC_DPCD_MAX_LINK_RATE]  = TB376FC_DP_RATE_HBR3_CODE;
        sinkCaps[TB376FC_DPCD_MAX_LANE_COUNT] = 4U | 0x80U;
        gRingLog.clear();
        Tb376fcDpPll4nmConfig failPll;
        Tb376fcDpLinkTrainResult failRes;
        REQUIRE(tb376fc_dp_link_train_with_dpcd(&cfMmio, sinkCaps, 4U, &failPll, &failRes) == TB376FC_DP_ERR_LINK_TRAIN);
        REQUIRE(cfHw.spare0LanesSeen.count(4U) == 1U &&
                cfHw.spare0LanesSeen.count(2U) == 1U &&
                cfHw.spare0LanesSeen.count(1U) == 1U);
        bool sawDiag30 = false, sawDiag31 = false;
        for (const auto &re : gRingLog) {
            if (re.src == TB376FC_OTGR_SRC_DP && re.evt == TB376FC_OTGR_EVT_DP_ERR) {
                if ((re.a0 & 0xffU) == 0x30U) {
                    sawDiag30 = true;
                    REQUIRE(((re.a0 >> 8U) & 0xffU) == 4U);
                    REQUIRE(((re.a0 >> 16U) & 0xffU) == TB376FC_DP_RATE_HBR3_CODE);
                    REQUIRE(re.a1 == 0U);
                    REQUIRE((re.a2 & 0xffffU) == 0x9999U);         // DPCD 0x206..0x207
                    REQUIRE(((re.a2 >> 16U) & 0xffU) == 1U);       // swing[0] == 1
                    REQUIRE(((re.a2 >> 24U) & 0xffU) == 2U);       // pre[0] == 2
                    REQUIRE((re.a3 & 0xffffU) == TB376FC_DP_PHY_READY_MASK);
                    REQUIRE(((re.a3 >> 16U) & 0xffffU) == 0x7dU);  // DP_PHY_PD_CTL 4L
                } else if (re.a0 == 0x31U) {
                    sawDiag31 = true;
                    REQUIRE(re.a1 == (TB376FC_DP_LINK_MAINLINK_EN_BIT | TB376FC_DP_LINK_MAINLINK_FB_SEL));
                    REQUIRE((re.a3 & 0xffffU) == 0x19U);           // DP_PHY_CFG == 0x19
                }
            }
        }
        REQUIRE(sawDiag30 && sawDiag31);
    }

    // 7. v11 Plug #1 -> Unplug (queued/fence/m0!=m1/racing swaps) -> Plug #2 -> Plug #3 real desktop!
    //    Models exact 24A446 IOMobileFramebufferLegacy fCurrentSwap (+6720) / fPendingSwaps (+6728/+6736)
    //    and verifies tb376fc_dp_ext_validated_* + tb376fc_dp_ext_drain_swap_queue prevent Plug #2+ TPG wedge!
    {
        struct MockSwapNode {
            uint32_t id = 0U;
            uint32_t m0 = 0x80000007U;
            uint32_t m1 = 0x80000007U;
            MockSwapNode *next = nullptr;
            MockSwapNode **prev = nullptr;
        };
        struct MockIomfbQueue {
            MockSwapNode *current = nullptr;
            MockSwapNode *head = nullptr;
            MockSwapNode **tail = nullptr;
            uint32_t lastCompletedId = 0U;
            std::vector<uint32_t> completedOrder;

            MockIomfbQueue() : tail(&head) {}

            void enqueue(MockSwapNode *n) {
                n->next = nullptr;
                n->prev = tail;
                *tail = n;
                tail = &n->next;
            }
            bool activatePending(const void *raw) {
                const auto *req = static_cast<const MockSwapNode *>(raw);
                if (!req || current != nullptr || head != req || req->prev != &head) {
                    return false;
                }
                MockSwapNode *nxt = req->next;
                if (nxt != nullptr) {
                    nxt->prev = &head;
                    head = nxt;
                } else {
                    if (tail != &req->next) return false;
                    head = nullptr;
                    tail = &head;
                }
                current = const_cast<MockSwapNode *>(req);
                current->next = nullptr;
                current->prev = nullptr;
                return true;
            }
            void completeCurrent() {
                REQUIRE(current != nullptr);
                lastCompletedId = current->id;
                completedOrder.push_back(current->id);
                current = nullptr;
            }
        };
        auto qOpsFor = [](MockIomfbQueue *q) -> Tb376fcDpExtSwapQueueOps {
            Tb376fcDpExtSwapQueueOps ops = {};
            ops.ctx = q;
            ops.getCurrentSwap = [](void *c) -> const void * {
                return static_cast<const MockIomfbQueue *>(c)->current;
            };
            ops.getPendingSwap = [](void *c) -> const void * {
                return static_cast<const MockIomfbQueue *>(c)->head;
            };
            ops.activatePendingSwap = [](void *c, const void *r) -> bool {
                return static_cast<MockIomfbQueue *>(c)->activatePending(r);
            };
            ops.retireCurrentSwap = [](void *c) {
                static_cast<MockIomfbQueue *>(c)->completeCurrent();
            };
            return ops;
        };

        // 7a. Validated table add/has/remove/round-robin-evict/clear
        Tb376fcDpExtValidatedTable vtbl = {};
        MockSwapNode nodes[12];
        for (uint32_t i = 0U; i < 12U; ++i) nodes[i].id = 100U + i;
        for (uint32_t i = 0U; i < 8U; ++i) {
            tb376fc_dp_ext_validated_add(&vtbl, &nodes[i]);
            REQUIRE(tb376fc_dp_ext_validated_has(&vtbl, &nodes[i]));
        }
        // Duplicate add is idempotent
        tb376fc_dp_ext_validated_add(&vtbl, &nodes[3]);
        for (uint32_t i = 0U; i < 8U; ++i) {
            REQUIRE(tb376fc_dp_ext_validated_has(&vtbl, &nodes[i]));
        }
        // Round-robin eviction when >8 slots active
        tb376fc_dp_ext_validated_add(&vtbl, &nodes[8]);
        REQUIRE(tb376fc_dp_ext_validated_has(&vtbl, &nodes[8]));
        REQUIRE(!tb376fc_dp_ext_validated_has(&vtbl, &nodes[0]));
        REQUIRE(tb376fc_dp_ext_validated_has(&vtbl, &nodes[1]));
        tb376fc_dp_ext_validated_add(&vtbl, &nodes[9]);
        REQUIRE(tb376fc_dp_ext_validated_has(&vtbl, &nodes[9]));
        REQUIRE(!tb376fc_dp_ext_validated_has(&vtbl, &nodes[1]));
        REQUIRE(tb376fc_dp_ext_validated_has(&vtbl, &nodes[2]));
        // Targeted remove does not clobber neighbors
        tb376fc_dp_ext_validated_remove(&vtbl, &nodes[8]);
        REQUIRE(!tb376fc_dp_ext_validated_has(&vtbl, &nodes[8]));
        REQUIRE(tb376fc_dp_ext_validated_has(&vtbl, &nodes[9]));
        tb376fc_dp_ext_validated_clear(&vtbl);
        for (uint32_t i = 0U; i < 10U; ++i) {
            REQUIRE(!tb376fc_dp_ext_validated_has(&vtbl, &nodes[i]));
        }

        // 7b. Full Plug #1 -> Unplug #1 (in-flight S1 + queued S2/S3 + racing S_race) ->
        //     Plug #2 (real 2560x1440 desktop, t2d=1!) -> Unplug #2 (fCurrentSwap + fence-wait + m0!=m1) ->
        //     Plug #3 (real 2560x1440 desktop, t2d=1!)
        AuditHw pHw;
        Tb376fcDpMmioOps pMmio = { &pHw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpExtCb2Ops pCb2 = { &pHw, auditCb2Map };
        Tb376fcDpExtDisplayState pSt;
        tb376fc_dp_ext_disp_init(&pSt);
        MockIomfbQueue q;
        Tb376fcDpExtSwapQueueOps qOps = qOpsFor(&q);

        auto plugMode2560 = hkcMode;
        auto framePages0 = makePages(UINT64_C(0x88b000000), kClonePages);
        auto framePages1 = makePages(UINT64_C(0x88c000000), kClonePages);
        auto makeFrameReq = [&](uint64_t key, const std::vector<uint64_t> &pgs) -> Tb376fcDpExtSwapReq {
            Tb376fcDpExtSwapReq r = {};
            r.surfaceKey  = key;
            r.width       = kCloneW; r.height = kCloneH;
            r.strideBytes = kCloneStride;
            r.format      = TB376FC_DP_EXT_FMT_BGRA8888;
            r.allocBytes  = kCloneAlloc;
            r.memLength   = static_cast<uint64_t>(kClonePages) * 4096ULL;
            r.pages       = pgs.data();
            r.pageCount   = kClonePages;
            r.srcW        = kCloneW; r.srcH = kCloneH;
            r.dstX        = 128U; r.dstY = 0U; r.dstW = kCloneW; r.dstH = kCloneH;
            r.bgColor     = UINT32_C(0xff000000);
            return r;
        };

        // --- PLUG #1 ---
        bool qEmpty = false;
        REQUIRE(tb376fc_dp_ext_drain_swap_queue(&vtbl, &qOps, &qEmpty) == 0U && qEmpty);
        REQUIRE(tb376fc_dp_ext_disp_connect(&pSt, &edid, &plugMode2560, nullptr, uuid) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_ext_disp_set_power(&pSt, true) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_ext_disp_set_digital_out_mode(&pSt, &edid, 100U, 1000U) == TB376FC_DP_OK);

        MockSwapNode swap1_1{ 549U, 0x80000007U, 0x80000007U, nullptr, nullptr };
        MockSwapNode swap1_2{ 550U, 0x80000007U, 0x80000007U, nullptr, nullptr };
        MockSwapNode swap1_3{ 551U, 0x80000007U, 0x80000006U, nullptr, nullptr }; // m0 != m1 pending ready!
        MockSwapNode p1race{ 552U, 0x80000007U, 0x80000007U, nullptr, nullptr }; // unlocked validateSwap race!
        auto f1 = makeFrameReq(UINT64_C(0xfffffff050001000), framePages0);
        REQUIRE(tb376fc_dp_ext_disp_validate_swap(&pSt, &f1));
        tb376fc_dp_ext_validated_add(&vtbl, &swap1_1);
        tb376fc_dp_ext_validated_add(&vtbl, &swap1_2);
        tb376fc_dp_ext_validated_add(&vtbl, &swap1_3);
        tb376fc_dp_ext_validated_add(&vtbl, &p1race); // passed unlocked validateSwap BEFORE disconnect!
        q.enqueue(&swap1_1);
        q.enqueue(&swap1_2);
        q.enqueue(&swap1_3);
        uint64_t p1Iova = 0ULL;
        REQUIRE(!pSt.dpuConfigured);
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&pSt, &f1, &pMmio, &pCb2, &p1Iova) == TB376FC_DP_OK);
        REQUIRE(pSt.dpuConfigured && pSt.swapsSubmitted == 1U && p1Iova == TB376FC_DP_CB2_EXT_IOVA_BASE);

        // --- UNPLUG #1 while stage is latched (in-flight), stage queued behind it, stage waiting m0!=m1! ---
        REQUIRE(tb376fc_dp_ext_disp_disconnect(&pSt, &pMmio, &pCb2) == TB376FC_DP_OK);
        REQUIRE(!pSt.connected && !pSt.powered && !pSt.dpuConfigured);
        const uint32_t d1 = tb376fc_dp_ext_drain_swap_queue(&vtbl, &qOps, &qEmpty);
        REQUIRE(d1 == 3U && qEmpty && q.current == nullptr && q.head == nullptr);
        REQUIRE(q.lastCompletedId == 551U);
        REQUIRE(!tb376fc_dp_ext_validated_has(&vtbl, &swap1_1) &&
                !tb376fc_dp_ext_validated_has(&vtbl, &swap1_2) &&
                !tb376fc_dp_ext_validated_has(&vtbl, &swap1_3));

        // Now p1race arrives via swap_submit_gated AFTER onHotplugDisconnect() while !connected!
        q.enqueue(&p1race);
        REQUIRE(q.head == &p1race);
        // kick-off / requestPowerChange(0) drain retires p1race cleanly!
        REQUIRE(tb376fc_dp_ext_disp_set_power(&pSt, false) == TB376FC_DP_OK);
        const uint32_t dRace = tb376fc_dp_ext_drain_swap_queue(&vtbl, &qOps, &qEmpty);
        REQUIRE(dRace == 1U && qEmpty && q.head == nullptr && q.lastCompletedId == 552U);

        // --- PLUG #2: Real 2560x1440@60 desktop MUST flip (t2d=1, swapsSubmitted increments!) ---
        REQUIRE(tb376fc_dp_ext_drain_swap_queue(&vtbl, &qOps, &qEmpty) == 0U && qEmpty);
        REQUIRE(tb376fc_dp_ext_disp_connect(&pSt, &edid, &plugMode2560, nullptr, uuid) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_ext_disp_set_power(&pSt, true) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_ext_disp_set_digital_out_mode(&pSt, &edid, 100U, 1000U) == TB376FC_DP_OK);
        REQUIRE(pSt.connected && pSt.powered && !pSt.dpuConfigured);

        MockSwapNode swap2_1{ 553U, 0x80000007U, 0x80000007U, nullptr, nullptr };
        MockSwapNode swap2_2{ 554U, 0x80000007U, 0x80000007U, nullptr, nullptr };
        auto f2 = makeFrameReq(UINT64_C(0xfffffff050002000), framePages1);
        REQUIRE(tb376fc_dp_ext_disp_validate_swap(&pSt, &f2));
        tb376fc_dp_ext_validated_add(&vtbl, &swap2_1);
        q.enqueue(&swap2_1);
        REQUIRE(q.head == &swap2_1 && tb376fc_dp_ext_validated_has(&vtbl, &swap2_1));
        uint64_t p2Iova = 0ULL;
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&pSt, &f2, &pMmio, &pCb2, &p2Iova) == TB376FC_DP_OK);
        REQUIRE(pSt.dpuConfigured && pSt.swapsSubmitted == 2U && p2Iova == TB376FC_DP_CB2_EXT_IOVA_BASE);
        REQUIRE(pHw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_PIPE_ACTIVE] == TB376FC_DP_CTL_FETCH_DMA0_BIT);

        // --- UNPLUG #2 with BOTH fCurrentSwap (stage activated) AND fPendingSwaps (stage fence-waiting)! ---
        REQUIRE(q.activatePending(&swap2_1));
        q.enqueue(&swap2_2);
        tb376fc_dp_ext_validated_add(&vtbl, &swap2_2);
        REQUIRE(q.current == &swap2_1 && q.head == &swap2_2);
        REQUIRE(tb376fc_dp_ext_disp_disconnect(&pSt, &pMmio, &pCb2) == TB376FC_DP_OK);
        const uint32_t d2 = tb376fc_dp_ext_drain_swap_queue(&vtbl, &qOps, &qEmpty);
        REQUIRE(d2 == 2U && qEmpty && q.current == nullptr && q.head == nullptr && q.lastCompletedId == 554U);

        // --- PLUG #3: Real 2560x1440@60 desktop MUST flip again (t2d=1, swapsSubmitted == 3!) ---
        REQUIRE(tb376fc_dp_ext_drain_swap_queue(&vtbl, &qOps, &qEmpty) == 0U && qEmpty);
        REQUIRE(tb376fc_dp_ext_disp_connect(&pSt, &edid, &plugMode2560, nullptr, uuid) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_ext_disp_set_power(&pSt, true) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_ext_disp_set_digital_out_mode(&pSt, &edid, 100U, 1000U) == TB376FC_DP_OK);
        MockSwapNode swap3_1{ 555U, 0x80000007U, 0x80000007U, nullptr, nullptr };
        REQUIRE(tb376fc_dp_ext_disp_validate_swap(&pSt, &f1));
        tb376fc_dp_ext_validated_add(&vtbl, &swap3_1);
        q.enqueue(&swap3_1);
        uint64_t p3Iova = 0ULL;
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&pSt, &f1, &pMmio, &pCb2, &p3Iova) == TB376FC_DP_OK);
        REQUIRE(pSt.dpuConfigured && pSt.swapsSubmitted == 3U && p3Iova == TB376FC_DP_CB2_EXT_IOVA_BASE);
        REQUIRE(q.activatePending(&swap3_1));
        tb376fc_dp_ext_validated_remove(&vtbl, &swap3_1);
        q.completeCurrent();
        REQUIRE(q.current == nullptr && q.head == nullptr && q.lastCompletedId == 555U);
        // Verify exact FIFO completion order across all 3 plugs!
        const std::vector<uint32_t> expectedIds = { 549U, 550U, 551U, 552U, 553U, 554U, 555U };
        REQUIRE(q.completedOrder == expectedIds);
        for (const auto &kv : pHw.trace) {
            REQUIRE(!tb376fc_dp_is_forbidden_pa(kv.first, 4ULL, true));
        }
    }

    // 7. Rotation/Mirroring Fix Verification:
    //    (a) LLCC coherency gate:
    //        - dpu-llcc == 0 on NEW CB2 slot map -> mark NC (`tb376fc_a825_mark_dpu_scanout_pa`)
    //        - dpu-llcc != 0 on NEW CB2 slot map -> clear hasCacheable without NC downgrade
    //          (`tb376fc_a825_mark_dpu_scanout_llcc_pa`), eliminating per-frame 0x7102 flushes!
    //        - Both strictly mutually exclusive and skip cached slots / null PA.
    REQUIRE(!tb376fc_dp_ext_should_mark_scanout_pa(false, UINT64_C(0x880000000), 0U));
    REQUIRE(!tb376fc_dp_ext_should_mark_scanout_pa(true,  UINT64_C(0x880000000), 1U));
    REQUIRE(!tb376fc_dp_ext_should_mark_scanout_pa(true,  0ULL,                  0U));
    REQUIRE( tb376fc_dp_ext_should_mark_scanout_pa(true,  UINT64_C(0x880000000), 0U));

    REQUIRE(!tb376fc_dp_ext_should_mark_scanout_llcc_pa(false, UINT64_C(0x880000000), 1U));
    REQUIRE(!tb376fc_dp_ext_should_mark_scanout_llcc_pa(true,  UINT64_C(0x880000000), 0U));
    REQUIRE(!tb376fc_dp_ext_should_mark_scanout_llcc_pa(true,  0ULL,                  1U));
    REQUIRE( tb376fc_dp_ext_should_mark_scanout_llcc_pa(true,  UINT64_C(0x880000000), 1U));
    REQUIRE( tb376fc_dp_ext_should_mark_scanout_llcc_pa(true,  UINT64_C(0x880000000), 2U));

    //    (a2) Post-altmode sync disconnect dedup: never fire duplicate onHotplugDisconnect()
    //         when preDiscDisp already ran on normal unplug, while preserving failed-connect cleanup!
    REQUIRE(!tb376fc_dp_ext_should_sync_disconnect(false, true,  true));  // already disconnected -> skip!
    REQUIRE( tb376fc_dp_ext_should_sync_disconnect(false, true,  false)); // failed connect with extDisp -> disconnect!
    REQUIRE(!tb376fc_dp_ext_should_sync_disconnect(false, false, false)); // no extDisp -> skip
    REQUIRE(!tb376fc_dp_ext_should_sync_disconnect(true,  true,  false)); // still connected -> skip

    //    (b) HW CTL_1_FLUSH + INTF_0_FRAME_COUNT latch completion gate (never retire before HW VSync latches!)
    {
        REQUIRE(tb376fc_dp_ext_latch_is_complete(nullptr));
        Tb376fcDpExtLatchCheck c = {};
        c.ctlFlushMask   = TB376FC_DP_CTL_FLUSH_DUAL_LM;
        c.preFrameCount  = 100U;
        c.curFrameCount  = 100U;
        c.haveFrameCount = true;
        c.refreshHz      = 60U;

        // CTL_1_FLUSH still pending at 2 ms / 15 ms -> MUST NOT retire!
        c.ctlFlushReg = TB376FC_DP_CTL_FLUSH_DUAL_LM;
        c.elapsedUs   = 2000ULL;
        REQUIRE(!tb376fc_dp_ext_latch_is_complete(&c));
        c.elapsedUs   = 15000ULL;
        REQUIRE(!tb376fc_dp_ext_latch_is_complete(&c));

        // CTL_1_FLUSH cleared early but INTF_0_FRAME_COUNT has NOT advanced yet at 10 ms -> wait!
        c.ctlFlushReg   = 0U;
        c.curFrameCount = 100U;
        c.elapsedUs     = 10000ULL;
        REQUIRE(!tb376fc_dp_ext_latch_is_complete(&c));

        // CTL_1_FLUSH cleared AND INTF_0_FRAME_COUNT rolled over (100 -> 101) -> LATCH COMPLETE!
        c.curFrameCount = 101U;
        REQUIRE(tb376fc_dp_ext_latch_is_complete(&c));

        // First-frame TPG->DPU handoff (haveFrameCount=false): completes as soon as CTL_1_FLUSH == 0!
        c.haveFrameCount = false;
        c.curFrameCount  = 100U;
        c.ctlFlushReg    = TB376FC_DP_CTL_FLUSH_SINGLE_LM;
        c.ctlFlushMask   = TB376FC_DP_CTL_FLUSH_SINGLE_LM;
        REQUIRE(!tb376fc_dp_ext_latch_is_complete(&c));
        c.ctlFlushReg    = 0U;
        REQUIRE(tb376fc_dp_ext_latch_is_complete(&c));

        // Bounded timeouts so a stalled INTF_0 never deadlocks IOMFB:
        //   - Frame-count stall at 60 Hz escapes at 22 ms when CTL_FLUSH == 0
        c.haveFrameCount = true;
        c.curFrameCount  = 100U;
        c.ctlFlushReg    = 0U;
        c.elapsedUs      = 21999ULL;
        REQUIRE(!tb376fc_dp_ext_latch_is_complete(&c));
        c.elapsedUs      = 22000ULL;
        REQUIRE(tb376fc_dp_ext_latch_is_complete(&c));
        //   - Flush-busy stall escapes at 50 ms hard cap
        c.ctlFlushReg    = TB376FC_DP_CTL_FLUSH_DUAL_LM;
        c.ctlFlushMask   = TB376FC_DP_CTL_FLUSH_DUAL_LM;
        c.elapsedUs      = 49999ULL;
        REQUIRE(!tb376fc_dp_ext_latch_is_complete(&c));
        c.elapsedUs      = 50000ULL;
        REQUIRE(tb376fc_dp_ext_latch_is_complete(&c));
    }

    //    (c) Multi-rotation Mirroring L(2304x1440) -> P(900x1440) -> L(2304x1440) swapchain cycle (9 surfaces > 4 slots!)
    {
        AuditHw rHw;
        Tb376fcDpMmioOps rMmio = { &rHw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpExtCb2Ops rCb2 = { &rHw, auditCb2Map };
        Tb376fcDpExtDisplayState rSt;
        tb376fc_dp_ext_disp_init(&rSt);
        Tb376fcDpTimingMode m2560 = {};
        m2560.timingId = 1000U; m2560.hActive = 2560U; m2560.vActive = 1440U;
        m2560.hTotal = 2720U; m2560.vTotal = 1481U; m2560.hFrontPorch = 48U; m2560.hSyncWidth = 32U;
        m2560.hBackPorch = 80U; m2560.vFrontPorch = 3U; m2560.vSyncWidth = 5U; m2560.vBackPorch = 33U;
        m2560.refreshHz = 60U; m2560.pixelClkKhz = 241500U; m2560.preferred = true;
        REQUIRE(tb376fc_dp_ext_disp_connect(&rSt, &edid, &m2560, nullptr, uuid) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_ext_disp_set_power(&rSt, true) == TB376FC_DP_OK);

        std::vector<uint64_t> pgL(3240U), pgP(1350U);
        auto makePages = [](std::vector<uint64_t> &v, uint64_t basePa) {
            for (size_t i = 0; i < v.size(); ++i) v[i] = basePa + (static_cast<uint64_t>(i) << 12U);
        };
        // 3 Landscape (2304x1440 @ dstX=128) -> 3 Portrait (900x1440 @ dstX=830, stride=3840) -> 3 NEW Landscape!
        for (uint32_t round = 0U; round < 3U; ++round) {
            const bool isPort = (round == 1U);
            const uint32_t w  = isPort ? 900U : 2304U;
            const uint32_t stBytes = isPort ? 3840U : 9216U;
            const uint32_t dx = isPort ? 830U : 128U;
            std::vector<uint64_t> &pg = isPort ? pgP : pgL;
            for (uint32_t b = 0U; b < 3U; ++b) {
                const uint32_t idx = round * 3U + b;
                const uint64_t basePa = UINT64_C(0x880000000) + (static_cast<uint64_t>(idx + 1U) << 25U);
                makePages(pg, basePa);
                Tb376fcDpExtSwapReq rq = {};
                rq.surfaceKey  = UINT64_C(0x9000) + idx;
                rq.width       = w;
                rq.height      = 1440U;
                rq.strideBytes = stBytes;
                rq.format      = TB376FC_DP_EXT_FMT_BGRA8888;
                rq.planes      = 0U;
                rq.allocBytes  = static_cast<uint64_t>(pg.size()) * 4096ULL;
                rq.memLength   = rq.allocBytes;
                rq.pages       = pg.data();
                rq.pageCount   = static_cast<uint32_t>(pg.size());
                rq.srcW        = w; rq.srcH = 1440U;
                rq.dstX        = dx; rq.dstY = 0U; rq.dstW = w; rq.dstH = 1440U;
                rq.bgColor     = UINT32_C(0xff000000);
                uint64_t outIo = 0ULL;
                REQUIRE(tb376fc_dp_ext_disp_validate_swap(&rSt, &rq));
                REQUIRE(tb376fc_dp_ext_disp_submit_swap(&rSt, &rq, &rMmio, &rCb2, &outIo) == TB376FC_DP_OK);
                REQUIRE(tb376fc_dp_validate_cb2_ext_iova(outIo, rq.allocBytes));
                REQUIRE(rSt.activeDstX == dx && rSt.activeDstW == w);
            }
        }
        REQUIRE(rSt.swapsSubmitted == 9U && rSt.cb2Maps == 9U);
        REQUIRE(tb376fc_dp_ext_disp_disconnect(&rSt, &rMmio, &rCb2) == TB376FC_DP_OK);
    }

    // 8. Test-Only Fail-Closed Diagnostics: tb376fc-rot-diag=1 & tb376fc-dp-sim=1
    {
        // 8a. Strictly fail-closed boot-arg resolvers (default 0 across absent/0/invalid/wrong-stage)
        REQUIRE(tb376fc_dp_resolve_rot_diag(false, 0U) == TB376FC_DP_ROT_DIAG_OFF);
        REQUIRE(tb376fc_dp_resolve_rot_diag(false, 1U) == TB376FC_DP_ROT_DIAG_OFF);
        REQUIRE(tb376fc_dp_resolve_rot_diag(true, 0U) == TB376FC_DP_ROT_DIAG_OFF);
        REQUIRE(tb376fc_dp_resolve_rot_diag(true, 2U) == TB376FC_DP_ROT_DIAG_OFF);
        REQUIRE(tb376fc_dp_resolve_rot_diag(true, UINT32_MAX) == TB376FC_DP_ROT_DIAG_OFF);
        REQUIRE(tb376fc_dp_resolve_rot_diag(true, 1U) == TB376FC_DP_ROT_DIAG_ON);

        REQUIRE(tb376fc_dp_resolve_ext_disp_test(false, 0U) == TB376FC_DP_EXT_DISP_TEST_OFF);
        REQUIRE(tb376fc_dp_resolve_ext_disp_test(false, 1U) == TB376FC_DP_EXT_DISP_TEST_OFF);
        REQUIRE(tb376fc_dp_resolve_ext_disp_test(true, 0U) == TB376FC_DP_EXT_DISP_TEST_OFF);
        REQUIRE(tb376fc_dp_resolve_ext_disp_test(true, 2U) == TB376FC_DP_EXT_DISP_TEST_OFF);
        REQUIRE(tb376fc_dp_resolve_ext_disp_test(true, UINT32_MAX) == TB376FC_DP_EXT_DISP_TEST_OFF);
        REQUIRE(tb376fc_dp_resolve_ext_disp_test(true, 1U) == TB376FC_DP_EXT_DISP_TEST_ON);

        // Fine-grained tb376fc-ui-identity bitmask resolver (default 0x21 = dt-caps | ext-scale-limits; explicit 0 = kill-switch)
        REQUIRE(TB376FC_DP_UI_IDENTITY_DEFAULT ==
                (TB376FC_DP_UI_ID_BIT_DT_CAPS | TB376FC_DP_UI_ID_BIT_EXT_SCALE_LIMITS));
        REQUIRE(tb376fc_dp_resolve_ui_identity_mask(false, 0U) == TB376FC_DP_UI_IDENTITY_DEFAULT);
        REQUIRE(tb376fc_dp_resolve_ui_identity_mask(false, 0x7FU) == TB376FC_DP_UI_IDENTITY_DEFAULT);
        REQUIRE(tb376fc_dp_resolve_ui_identity_mask(true, 0U) == TB376FC_DP_UI_IDENTITY_OFF);
        REQUIRE(tb376fc_dp_resolve_ui_identity_mask(true, 0x01U) == TB376FC_DP_UI_ID_BIT_DT_CAPS);
        REQUIRE(tb376fc_dp_resolve_ui_identity_mask(true, 0x21U) ==
                (TB376FC_DP_UI_ID_BIT_DT_CAPS | TB376FC_DP_UI_ID_BIT_EXT_SCALE_LIMITS));
        REQUIRE(tb376fc_dp_resolve_ui_identity_mask(true, 0x40U) == TB376FC_DP_UI_ID_BIT_SOC_GEN);
        REQUIRE(tb376fc_dp_resolve_ui_identity_mask(true, UINT32_MAX) == TB376FC_DP_UI_ID_VALID_MASK);

        // Scaling limits resolver: default (0x21) & bit 5 (0x20) -> {4,4}; kill-switch (0x00) / explicit 0x01 / 0x1F -> {1,1}
        uint32_t minF = 0U, maxS = 0U;
        tb376fc_dp_ext_resolve_scaling_limits(TB376FC_DP_UI_IDENTITY_DEFAULT, &minF, &maxS);
        REQUIRE(minF == 4U && maxS == 4U);
        tb376fc_dp_ext_resolve_scaling_limits(0x00U, &minF, &maxS);
        REQUIRE(minF == 1U && maxS == 1U);
        tb376fc_dp_ext_resolve_scaling_limits(0x01U, &minF, &maxS);
        REQUIRE(minF == 1U && maxS == 1U);
        tb376fc_dp_ext_resolve_scaling_limits(0x1FU, &minF, &maxS);
        REQUIRE(minF == 1U && maxS == 1U);
        tb376fc_dp_ext_resolve_scaling_limits(TB376FC_DP_UI_ID_BIT_EXT_SCALE_LIMITS, &minF, &maxS);
        REQUIRE(minF == 4U && maxS == 4U);
        tb376fc_dp_ext_resolve_scaling_limits(0x21U, &minF, &maxS);
        REQUIRE(minF == 4U && maxS == 4U);

        // IOMFBMaxSrcPixels MaxSrcRectTotal invariant (24A446 QuartzCore 0x1845fbd90..0x1845fbdd8):
        // Must be >= 1 and <= INT32_MAX (signed cmp w0, #1), yield maxH = total / width >= 6144,
        // and keep Server::get_display_info clamp min(maxW/w, maxH/h) >= More Space (6016x3384) on 1080p/1440p/4K.
        REQUIRE(TB376FC_DP_EXT_MAX_SRC_DIM == 8192U);
        REQUIRE(TB376FC_DP_EXT_MAX_SRC_RECT_TOTAL == 67108864U);
        REQUIRE(TB376FC_DP_EXT_MAX_SRC_RECT_TOTAL >= 1U && TB376FC_DP_EXT_MAX_SRC_RECT_TOTAL <= 0x7FFFFFFFU);
        const uint32_t derivedMaxH = TB376FC_DP_EXT_MAX_SRC_RECT_TOTAL / TB376FC_DP_EXT_MAX_SRC_DIM;
        REQUIRE(derivedMaxH == 8192U);
        const uint32_t testRes[3][2] = { { 1920U, 1080U }, { 2560U, 1440U }, { 3840U, 2160U } };
        for (unsigned ri = 0U; ri < 3U; ++ri) {
            const uint32_t rw = testRes[ri][0];
            const uint32_t rh = testRes[ri][1];
            // Check exact integer cross-multiplication: maxW/rw >= 6016/rw and maxH/rh >= 3384/rh
            REQUIRE(TB376FC_DP_EXT_MAX_SRC_DIM >= 6144U);
            REQUIRE(derivedMaxH >= 3456U);
            REQUIRE(TB376FC_DP_EXT_MAX_SRC_DIM * rh >= 6016U * rh);
            REQUIRE(derivedMaxH * rw >= 3384U * rw);
        }

        // LegacyManufacturerID (16-bit big-endian EDID PNP ID for QuartzCore@0x1847b5298)
        REQUIRE(tb376fc_dp_ext_legacy_mfg_id(nullptr) == UINT32_C(0x1218));
        Tb376fcDpEdidInfo mfgEdid;
        std::memset(&mfgEdid, 0, sizeof(mfgEdid));
        mfgEdid.manufacturerId[0] = 'A';
        mfgEdid.manufacturerId[1] = 'P';
        mfgEdid.manufacturerId[2] = 'P';
        REQUIRE(tb376fc_dp_ext_legacy_mfg_id(&mfgEdid) == UINT32_C(0x0610));
        mfgEdid.rawByteCount = 10U;
        mfgEdid.rawBytes[8] = 0x4dU; // "SIM"
        mfgEdid.rawBytes[9] = 0x2dU;
        REQUIRE(tb376fc_dp_ext_legacy_mfg_id(&mfgEdid) == UINT32_C(0x4d2d));

        REQUIRE(tb376fc_dp_resolve_sim_mode(false, 1U, TB376FC_DP_STAGE_EXT_DISPLAY) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(false, 2U, TB376FC_DP_STAGE_EXT_DISPLAY) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(false, 3U, TB376FC_DP_STAGE_EXT_DISPLAY) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 0U, TB376FC_DP_STAGE_EXT_DISPLAY) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 4U, TB376FC_DP_STAGE_EXT_DISPLAY) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, UINT32_MAX, TB376FC_DP_STAGE_EXT_DISPLAY) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 1U, TB376FC_DP_STAGE_OFF) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 2U, TB376FC_DP_STAGE_OFF) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 3U, TB376FC_DP_STAGE_OFF) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 1U, TB376FC_DP_STAGE_AUX_EDID) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 2U, TB376FC_DP_STAGE_AUX_EDID) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 3U, TB376FC_DP_STAGE_AUX_EDID) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 1U, TB376FC_DP_STAGE_TPG_DPU) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 2U, TB376FC_DP_STAGE_TPG_DPU) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 3U, TB376FC_DP_STAGE_TPG_DPU) == TB376FC_DP_SIM_OFF);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 1U, TB376FC_DP_STAGE_EXT_DISPLAY) == TB376FC_DP_SIM_ON);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 2U, TB376FC_DP_STAGE_EXT_DISPLAY) == TB376FC_DP_SIM_ROT_AUTO);
        REQUIRE(tb376fc_dp_resolve_sim_mode(true, 3U, TB376FC_DP_STAGE_EXT_DISPLAY) == TB376FC_DP_SIM_EXT_DESKTOP);

        // 8b. Synthetic 2560x1440@60Hz mode + null-safety
        Tb376fcDpEdidInfo simEdid = {};
        Tb376fcDpTimingMode simMode = {};
        Tb376fcDpDpuTopology simTopo = {};
        tb376fc_dp_fill_sim_2560x1440_mode(nullptr, nullptr, nullptr);
        tb376fc_dp_fill_sim_2560x1440_mode(&simEdid, &simMode, &simTopo);
        REQUIRE(simEdid.valid && simEdid.modeCount == 1U);
        REQUIRE(simMode.hActive == 2560U && simMode.vActive == 1440U && simMode.refreshHz == 60U);
        REQUIRE(simMode.pixelClkKhz == 241500U && simMode.preferred);
        REQUIRE(!simTopo.dualLm && simTopo.width == 2560U && simTopo.height == 1440U && simTopo.lmWidth == 2560U);

        // 8c. Pixel-vs-DPU bisector 8x8 BGRA sample CRC32 + non-black count
        uint64_t gOff = 0ULL;
        REQUIRE(!tb376fc_dp_sample_grid_offset(64U, 32U, 32U, 0U, &gOff)); // stride < w*4
        REQUIRE(!tb376fc_dp_sample_grid_offset(128U, 32U, 32U, 64U, &gOff)); // idx OOB
        REQUIRE(tb376fc_dp_sample_grid_offset(128U, 32U, 32U, 0U, &gOff) && gOff == (2U * 128U + 2U * 4U));
        std::vector<uint8_t> bufBlack(32U * 128U, 0U);
        std::vector<uint8_t> bufA(32U * 128U, 0x44U);
        std::vector<uint8_t> bufB(32U * 128U, 0x88U);
        Tb376fcDpSampleHash hBlk = {}, hA = {}, hA2 = {}, hB = {};
        tb376fc_dp_sample_bgra_hash(nullptr, 0ULL, 0U, 0U, 0U, &hBlk);
        REQUIRE(hBlk.crc32 == 0U && hBlk.nonBlack == 0U);
        tb376fc_dp_sample_bgra_hash(bufBlack.data(), bufBlack.size(), 128U, 32U, 32U, &hBlk);
        REQUIRE(hBlk.nonBlack == 0U && hBlk.centerPixel == 0U);
        tb376fc_dp_sample_bgra_hash(bufA.data(), bufA.size(), 128U, 32U, 32U, &hA);
        tb376fc_dp_sample_bgra_hash(bufA.data(), bufA.size(), 128U, 32U, 32U, &hA2);
        tb376fc_dp_sample_bgra_hash(bufB.data(), bufB.size(), 128U, 32U, 32U, &hB);
        REQUIRE(hA.nonBlack == 64U && hA.crc32 == hA2.crc32 && hA.centerPixel == UINT32_C(0x44444444));
        REQUIRE(hB.nonBlack == 64U && hB.crc32 != hA.crc32 && hB.crc32 != hBlk.crc32);

        // 8d. Full simMode=true lifecycle: ZERO DPU12/PHY/DP-Link MMIO writes or reads, dpuConfigured stays false!
        AuditHw simHw;
        Tb376fcDpMmioOps simMmio = { &simHw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpExtCb2Ops simCb2 = { &simHw, auditCb2Map };
        Tb376fcDpExtDisplayState sSt = {};
        tb376fc_dp_ext_disp_init(&sSt);
        uint8_t sUuid[16] = {};
        tb376fc_dp_build_ext_uuid(&simEdid, UINT64_C(0x376fc00000000a5), sUuid);
        REQUIRE(tb376fc_dp_ext_disp_connect(&sSt, &simEdid, &simMode, &simTopo, sUuid) == TB376FC_DP_OK);
        sSt.simMode = true;
        REQUIRE(tb376fc_dp_ext_disp_set_power(&sSt, true) == TB376FC_DP_OK);
        std::vector<uint64_t> pgSimL(3240U), pgSimP(1350U);
        for (size_t i = 0; i < pgSimL.size(); ++i) pgSimL[i] = UINT64_C(0x880000000) + (static_cast<uint64_t>(i) << 12U);
        for (size_t i = 0; i < pgSimP.size(); ++i) pgSimP[i] = UINT64_C(0x884000000) + (static_cast<uint64_t>(i) << 12U);
        Tb376fcDpExtSwapReq sqL = {};
        sqL.surfaceKey = UINT64_C(0xa001); sqL.width = 2304U; sqL.height = 1440U; sqL.strideBytes = 9216U;
        sqL.format = TB376FC_DP_EXT_FMT_BGRA8888; sqL.allocBytes = 3240ULL * 4096ULL; sqL.memLength = sqL.allocBytes;
        sqL.pages = pgSimL.data(); sqL.pageCount = 3240U; sqL.srcW = 2304U; sqL.srcH = 1440U;
        sqL.dstX = 128U; sqL.dstW = 2304U; sqL.dstH = 1440U; sqL.bgColor = UINT32_C(0xff000000);
        uint64_t ioSim = 0ULL;
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&sSt, &sqL, &simMmio, &simCb2, &ioSim) == TB376FC_DP_OK);
        REQUIRE(!sSt.dpuConfigured && sSt.simMode && sSt.cb2Maps == 1U && sSt.swapsSubmitted == 1U);
        Tb376fcDpExtSwapReq sqP = {};
        sqP.surfaceKey = UINT64_C(0xa002); sqP.width = 900U; sqP.height = 1440U; sqP.strideBytes = 3840U;
        sqP.format = TB376FC_DP_EXT_FMT_BGRA8888; sqP.allocBytes = 1350ULL * 4096ULL; sqP.memLength = sqP.allocBytes;
        sqP.pages = pgSimP.data(); sqP.pageCount = 1350U; sqP.srcW = 900U; sqP.srcH = 1440U;
        sqP.dstX = 830U; sqP.dstW = 900U; sqP.dstH = 1440U; sqP.bgColor = UINT32_C(0xff000000);
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&sSt, &sqP, &simMmio, &simCb2, &ioSim) == TB376FC_DP_OK);
        REQUIRE(!sSt.dpuConfigured && sSt.cb2Maps == 2U && sSt.activeDstX == 830U && sSt.activeDstW == 900U);
        Tb376fcDpExtSwapReq sqBlk = {};
        sqBlk.isBlank = true; sqBlk.bgColor = UINT32_C(0xff000000);
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&sSt, &sqBlk, &simMmio, &simCb2, &ioSim) == TB376FC_DP_OK);
        REQUIRE(!sSt.dpuConfigured && sSt.blankActive && sSt.swapsSubmitted == 3U);
        REQUIRE(tb376fc_dp_ext_disp_disconnect(&sSt, &simMmio, &simCb2) == TB376FC_DP_OK);
        REQUIRE(!sSt.connected && !sSt.simMode && !sSt.dpuConfigured && sSt.cb2Unmaps == 2U);
        REQUIRE(simHw.trace.empty()); // STRICT ZERO MMIO in simMode!

        // 23. Mirroring 60 Hz Pacing & Fixed-Rate DP Sync invariants
        REQUIRE(TB376FC_DP_EXT_CONT_FREQ_SUPPORT == 0U);
        REQUIRE(TB376FC_DP_EXT_FENCE_POLL_US == 250U);
        REQUIRE(TB376FC_DP_EXT_FENCE_TIMEOUT_NS == UINT64_C(500000000));
        REQUIRE(tb376fc_dp_ext_is_active() == 0U);
        REQUIRE(!tb376fc_dp_ext_disp_is_active(nullptr));
        Tb376fcDpExtDisplayState actSt;
        tb376fc_dp_ext_disp_init(&actSt);
        REQUIRE(!tb376fc_dp_ext_disp_is_active(&actSt));
        REQUIRE(tb376fc_dp_ext_disp_connect(&actSt, &simEdid, &simMode, &simTopo, sUuid) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_ext_disp_is_active(&actSt)); // connected + powered
        REQUIRE(tb376fc_dp_ext_disp_set_power(&actSt, false) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_ext_disp_is_active(&actSt)); // stays active across post-wake powerstate 0->1 toggle while connected!
        REQUIRE(tb376fc_dp_ext_disp_set_power(&actSt, true) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_ext_disp_is_active(&actSt)); // still active after powerstate 1!
        REQUIRE(tb376fc_dp_ext_disp_disconnect(&actSt, nullptr, nullptr) == TB376FC_DP_OK);
        REQUIRE(!tb376fc_dp_ext_disp_is_active(&actSt)); // unplug -> inactive!
        REQUIRE(tb376fc_dp_ext_disp_set_power(&actSt, true) == TB376FC_DP_OK);
        REQUIRE(!tb376fc_dp_ext_disp_is_active(&actSt)); // disconnected power-on must stay inactive!
    }

    // Final invariant: ZERO writes across the entire v9+v10+v11 sequence touched any forbidden PA / internal disp0!
    for (const auto &kv : hw.trace) {
        REQUIRE(!tb376fc_dp_is_forbidden_pa(kv.first, 4ULL, true));
    }

    std::printf("  [PASS] Suite 8: v9+v10+v11 swap decode/queue-drain, DPU 12.0.3 scanout, Plug#1->#3 desktop & CR diag\n");
}

// ============================================================================
// Suite 9: External DP S2Idle Sleep/Wake State Machine & HW Isolation
// ============================================================================
void testSuite9DpS2IdleSleepWake() {
    // 1. Boot-arg policy & MDP_CLK XO detector
    REQUIRE(tb376fc_dp_pm_resolve_enabled(false, 0U, TB376FC_DP_STAGE_EXT_DISPLAY));
    REQUIRE(!tb376fc_dp_pm_resolve_enabled(true, 0U, TB376FC_DP_STAGE_EXT_DISPLAY));
    REQUIRE(tb376fc_dp_pm_resolve_enabled(true, 1U, TB376FC_DP_STAGE_EXT_DISPLAY));
    REQUIRE(!tb376fc_dp_pm_resolve_enabled(false, 0U, TB376FC_DP_STAGE_OFF));

    AuditHw hw;
    Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
    Tb376fcDpI2cOps  i2c  = { &hw, auditWcdRd, auditWcdWr };
    Tb376fcDpRpmhOps rpmh = { &hw, auditRpmhVote };

    // MDP_CLK == XO (0x00100001) -> asleep; PLL (0x00100501) -> awake
    hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDP_CLK_SRC_OFF] = TB376FC_DP_DISPCC_MDP_CLK_SRC_XO;
    REQUIRE(!tb376fc_dp_pm_is_mdp_clk_awake(&mmio));
    hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDP_CLK_SRC_OFF] = UINT32_C(0x00100501);
    REQUIRE(tb376fc_dp_pm_is_mdp_clk_awake(&mmio));

    // 2. Attach 2560x1440/1080p monitor normally in Stage 3
    Tb376fcDpController ctrl;
    tb376fc_dp_controller_init(&ctrl, TB376FC_DP_STAGE_EXT_DISPLAY);
    Tb376fcDpPmContext pm;
    tb376fc_dp_pm_init(&pm, true);

    Tb376fcDpAltModeEvent attachEvt = {};
    attachEvt.seq           = 1U;
    attachEvt.polarity      = TB376FC_OTG_CC_CC1;
    attachEvt.pinAssignment = 3U; // Pin C (4-lane DP)
    attachEvt.laneCount     = 4U;
    attachEvt.hpdHigh       = true;
    attachEvt.multiFunc     = false;

    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &attachEvt, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_OK);
    REQUIRE(ctrl.active && ctrl.audioActive);
    tb376fc_dp_pm_note_attach(&pm, &attachEvt, true);
    REQUIRE(pm.state == TB376FC_DP_PM_ACTIVE && pm.extPowerWanted);
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, true, 0U, true) == TB376FC_DP_PM_ACT_NONE);

    // 3. Sleep with monitor attached: panelPowered=false triggers ACT_SUSPEND
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, false, 0U, true) == TB376FC_DP_PM_ACT_SUSPEND);
    hw.trace.clear();
    const uint32_t ldob3Before = hw.ldob3Mv;
    const uint32_t ldob7Before = hw.ldob7Mv;
    const bool ldob3EnBefore   = hw.ldob3En;
    const bool ldob7EnBefore   = hw.ldob7En;
    REQUIRE(tb376fc_dp_pm_suspend_hardware(&ctrl, &pm, &mmio, &i2c) == TB376FC_DP_OK);
    REQUIRE(pm.state == TB376FC_DP_PM_SUSPENDED_ATTACHED && pm.suspendCount == 1U);
    REQUIRE(!ctrl.active && !ctrl.audioActive && !ctrl.tpgActive && !ctrl.dpuActive);
    // Verify exact hardware quiesce state (PUSH_IDLE issued -> IDLE_SENT -> STATE_CTRL cleared -> PHY PD):
    REQUIRE((hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG] & 1U) == 0U);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == 0U);
    REQUIRE(hw.regs[TB376FC_DP_PHY_PA + TB376FC_DP_PHY_PD_CTL] == 0x02U);
    {
        size_t idxPushIdle = hw.trace.size();
        size_t idxPhyPd    = hw.trace.size();
        for (size_t i = 0U; i < hw.trace.size(); ++i) {
            if (hw.trace[i].first == TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL &&
                hw.trace[i].second == TB376FC_DP_LINK_STATE_PUSH_IDLE && idxPushIdle == hw.trace.size()) {
                idxPushIdle = i;
            }
            if (hw.trace[i].first == TB376FC_DP_PHY_PA + TB376FC_DP_PHY_PD_CTL &&
                hw.trace[i].second == 0x02U && idxPhyPd == hw.trace.size()) {
                idxPhyPd = i;
            }
        }
        REQUIRE(idxPushIdle < idxPhyPd && idxPhyPd < hw.trace.size());
    }
    // WCD939x SBU [6:5] cleared while D+/D- [4:3] strictly preserved (0x18)!
    REQUIRE((hw.wcdP4_03 & 0x60U) == 0U && (hw.wcdP4_03 & 0x18U) == 0x18U);
    // Shared rails ldob3/ldob7 untouched during sleep!
    REQUIRE(hw.ldob3Mv == ldob3Before && hw.ldob3En == ldob3EnBefore);
    REQUIRE(hw.ldob7Mv == ldob7Before && hw.ldob7En == ldob7EnBefore);
    // Zero forbidden PAs across the entire suspend trace!
    for (const auto &kv : hw.trace) {
        REQUIRE(!tb376fc_dp_is_forbidden_pa(kv.first, 4ULL, attachEvt.multiFunc));
    }

    // 4. Wake gated strictly on panelPowered && MDP_CLK != XO
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, false, 0U, false) == TB376FC_DP_PM_ACT_NONE);
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, true,  0U, false) == TB376FC_DP_PM_ACT_NONE); // MDP_CLK still XO!
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, true,  2U, true)  == TB376FC_DP_PM_ACT_NONE); // s2idle still non-zero!
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, true,  0U, true)  == TB376FC_DP_PM_ACT_RESUME);

    bool unplugSleep = true;
    hw.trace.clear();
    REQUIRE(tb376fc_dp_pm_resume_hardware(&ctrl, &pm, &mmio, &i2c, &rpmh, 0ULL, 0U, &unplugSleep) == TB376FC_DP_OK);
    REQUIRE(!unplugSleep && pm.state == TB376FC_DP_PM_ACTIVE && pm.resumeCount == 1U);
    REQUIRE(ctrl.active && ctrl.trainRes.trainedLanes == 4U && ctrl.audioActive);
    REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == TB376FC_DP_LINK_STATE_SEND_VIDEO);
    REQUIRE((hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_LEVELS] & 0x1fU) == 5U);
    for (const auto &kv : hw.trace) {
        REQUIRE(!tb376fc_dp_is_forbidden_pa(kv.first, 4ULL, attachEvt.multiFunc));
    }

    // 5. Hot-unplug during sleep (Case A: immediate GLINK hpd=0 while SUSPENDED_ATTACHED)
    REQUIRE(tb376fc_dp_pm_suspend_hardware(&ctrl, &pm, &mmio, &i2c) == TB376FC_DP_OK);
    REQUIRE(pm.state == TB376FC_DP_PM_SUSPENDED_ATTACHED);
    bool wasSusp = false;
    REQUIRE(tb376fc_dp_pm_note_disconnect(&pm, &wasSusp));
    REQUIRE(wasSusp && pm.state == TB376FC_DP_PM_SUSPENDED_UNPLUGGED && pm.sleepUnplugCount == 1U);
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, false, 2U, false) == TB376FC_DP_PM_ACT_DISCONNECT_CLEANUP);

    // 6. Hot-unplug during sleep (Case B: delayed OTG 10s backoff caught by fast 3-try DPCD NACK on wake!)
    REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &attachEvt, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_OK);
    tb376fc_dp_pm_note_attach(&pm, &attachEvt, true);
    REQUIRE(tb376fc_dp_pm_suspend_hardware(&ctrl, &pm, &mmio, &i2c) == TB376FC_DP_OK);
    hw.failAux = true; // Simulate monitor cable removed during sleep before OTG noticed!
    unplugSleep = false;
    REQUIRE(tb376fc_dp_pm_resume_hardware(&ctrl, &pm, &mmio, &i2c, &rpmh, 0ULL, 0U, &unplugSleep) == TB376FC_DP_OK);
    REQUIRE(unplugSleep && pm.state == TB376FC_DP_PM_DISCONNECTED && !ctrl.active);
    REQUIRE(pm.sleepUnplugCount == 2U);
    REQUIRE((hw.wcdP4_03 & 0x60U) == 0U && (hw.wcdP4_03 & 0x18U) == 0x18U);
    hw.failAux = false;

    // 7. Hot-plug during sleep deferred until panelPowered && MDP_CLK awake
    Tb376fcDpAltModeEvent plugSleepEvt = attachEvt;
    plugSleepEvt.seq = 9U;
    tb376fc_dp_pm_note_attach(&pm, &plugSleepEvt, false);
    REQUIRE(pm.deferredPlugPending && pm.deferredPlugCount == 1U && pm.cachedAttachEvt.seq == 9U);
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, false, 0U, true)  == TB376FC_DP_PM_ACT_NONE);
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, true,  0U, false) == TB376FC_DP_PM_ACT_NONE);
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, true,  0U, true)  == TB376FC_DP_PM_ACT_DEFERRED_CONNECT);

    // 8. Duplicate / out-of-order requestPowerChange(0/1) transitions
    tb376fc_dp_pm_init(&pm, true);
    tb376fc_dp_pm_note_attach(&pm, &attachEvt, true);
    tb376fc_dp_pm_set_ext_power(&pm, false);
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, true, 0U, true) == TB376FC_DP_PM_ACT_SUSPEND);
    pm.state = TB376FC_DP_PM_SUSPENDED_ATTACHED;
    tb376fc_dp_pm_set_ext_power(&pm, false); // Duplicate 0 -> no-op
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, true, 0U, true) == TB376FC_DP_PM_ACT_NONE);
    tb376fc_dp_pm_set_ext_power(&pm, true);  // Power 1 while panel asleep -> wait!
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, false, 0U, true) == TB376FC_DP_PM_ACT_NONE);
    REQUIRE(tb376fc_dp_pm_plan_next(&pm, true,  0U, true) == TB376FC_DP_PM_ACT_RESUME);

    // 9. Adaptive worker wait policy: 0 Hz indefinite park whenever panel is asleep in
    //    DISCONNECTED (incl. deferredPlugPending) OR SUSPENDED_ATTACHED, waking immediately on
    //    display power or hotplug plug/unplug events!
    REQUIRE(tb376fc_dp_pm_worker_wait_ms(TB376FC_DP_PM_DISCONNECTED, false, false) == TB376FC_DP_PM_WAIT_INDEFINITE);
    REQUIRE(tb376fc_dp_pm_worker_wait_ms(TB376FC_DP_PM_DISCONNECTED, true,  false) == 2000U);
    REQUIRE(tb376fc_dp_pm_worker_wait_ms(TB376FC_DP_PM_DISCONNECTED, false, true)  == TB376FC_DP_PM_WAIT_INDEFINITE);
    REQUIRE(tb376fc_dp_pm_worker_wait_ms(TB376FC_DP_PM_DISCONNECTED, true,  true)  == 500U);
    REQUIRE(tb376fc_dp_pm_worker_wait_ms(TB376FC_DP_PM_ACTIVE,       true,  false) == 50U);
    REQUIRE(tb376fc_dp_pm_worker_wait_ms(TB376FC_DP_PM_ACTIVE,       false, false) == 50U);
    REQUIRE(tb376fc_dp_pm_worker_wait_ms(TB376FC_DP_PM_SUSPENDED_ATTACHED,  false, false) == TB376FC_DP_PM_WAIT_INDEFINITE);
    REQUIRE(tb376fc_dp_pm_worker_wait_ms(TB376FC_DP_PM_SUSPENDED_ATTACHED,  true,  false) == 500U);
    REQUIRE(tb376fc_dp_pm_worker_wait_ms(TB376FC_DP_PM_SUSPENDED_UNPLUGGED, false, false) == 500U);
    tb376fc_dp_pm_notify_display_power();

    std::printf("  [PASS] Suite 9: DP S2Idle sleep/wake, 0 Hz disconnected park, MDP_CLK gate, sleep-unplug, deferred plug\n");
}

// ============================================================================
// Suite 10: sde_dp Audio MMIO Bug Fixes (MAINLINK_LEVELS +0x044 & 5 SDPs)
// ============================================================================
void testSuite10DpAudioMmioFixes() {
    AuditHw hw;
    Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };

    Tb376fcDpEdidInfo edid;
    REQUIRE(tb376fc_dp_edid_parse(hw.edidRom.data(), hw.edidRom.size(), &edid) == TB376FC_DP_OK);
    Tb376fcDpAudioConfig acfg = { TB376FC_DP_AUDIO_FMT_LPCM, 48000U, 2U, 24U, 0x00U };

    // 1. Bug 1 Fix: DP_MAINLINK_LEVELS (+0x044) bits [4:0] = {1L=14, 2L=8, 4L=5}, ZERO writes to bogus +0x284/+0x20c!
    const uint8_t  laneCases[3] = { 1U, 2U, 4U };
    const uint32_t expSafe[3]   = { 14U, 8U, 5U };
    for (int i = 0; i < 3; ++i) {
        hw.trace.clear();
        hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_LEVELS] = UINT32_C(0xabcd0000);
        hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_COPY_0]    = UINT32_C(0x00001357);
        hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_ISRC_0]    = UINT32_C(0x00002468);
        hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG]       = UINT32_C(0x55aa0000);

        Tb376fcDpAudioTiming atm;
        REQUIRE(tb376fc_dp_audio_configure(
                    &mmio, &acfg, &edid.modes[0], TB376FC_DP_RATE_HBR2_KHZ, laneCases[i], &atm) == TB376FC_DP_OK);
        REQUIRE(atm.safeToExitLevel == expSafe[i]);
        // Exact RMW of DP_MAINLINK_LEVELS (+0x044): upper bits preserved, [4:0] == expSafe[i]
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_LEVELS] == (UINT32_C(0xabcd0000) | expSafe[i]));
        // Exact Bug 2 Fix: ALL 5 sdp_map[0..4] header pairs programmed (incl. COPY 0x278/0x27c & ISRC 0x290/0x294!)
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_COPY_0] == UINT32_C(0xd8051357));
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_COPY_1] == UINT32_C(0x00004b0f));
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_ISRC_0] == UINT32_C(0x71062468));
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_ISRC_1] == UINT32_C(0x00004b0f));
        // AUDIO_CFG (+0x200) bit-0-only RMW preserves upper bits!
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG] == UINT32_C(0x55aa0001));

        // HARD ASSERTION: ZERO writes to bogus +0x284 or +0x20c!
        for (const auto &kv : hw.trace) {
            REQUIRE(kv.first != TB376FC_DP_LINK_PA + UINT64_C(0x284));
            REQUIRE(kv.first != TB376FC_DP_LINK_PA + UINT64_C(0x20c));
        }

        REQUIRE(tb376fc_dp_audio_disable(&mmio) == TB376FC_DP_OK);
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG] == UINT32_C(0x55aa0000));
    }

    // 2. Verify AUDIO_ACR_CTRL (+0x210) across RBR/HBR/HBR2/HBR3
    const uint32_t rates[4]   = { TB376FC_DP_RATE_RBR_KHZ, TB376FC_DP_RATE_HBR_KHZ,
                                  TB376FC_DP_RATE_HBR2_KHZ, TB376FC_DP_RATE_HBR3_KHZ };
    const uint32_t expAcr[4]  = { UINT32_C(0x80004100), UINT32_C(0x80004110),
                                  UINT32_C(0x80004120), UINT32_C(0x80004130) };
    for (int i = 0; i < 4; ++i) {
        Tb376fcDpAudioTiming atm;
        REQUIRE(tb376fc_dp_audio_configure(&mmio, &acfg, &edid.modes[0], rates[i], 4U, &atm) == TB376FC_DP_OK);
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_ACR_CTRL] == expAcr[i]);
    }

    // 3. Fail-closed ctrl.audioOptIn == false -> ZERO DP audio MMIO writes during attach!
    {
        AuditHw hwOff;
        Tb376fcDpMmioOps mmioOff = { &hwOff, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpI2cOps  i2cOff  = { &hwOff, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps rpmhOff = { &hwOff, auditRpmhVote };
        Tb376fcDpController cOff;
        tb376fc_dp_controller_init(&cOff, TB376FC_DP_STAGE_EXT_DISPLAY);
        cOff.audioOptIn = false; // Mirrors XNU default tb376fc-dp-audio=0!
        Tb376fcDpAltModeEvent ev = {};
        ev.seq = 1U; ev.polarity = TB376FC_OTG_CC_CC1; ev.pinAssignment = 3U; ev.laneCount = 4U; ev.hpdHigh = true;
        REQUIRE(tb376fc_dp_process_altmode_event(&cOff, &ev, &mmioOff, &i2cOff, &rpmhOff, 0ULL, 0U) == TB376FC_DP_OK);
        REQUIRE(cOff.active && !cOff.audioActive);
        for (const auto &kv : hwOff.trace) {
            REQUIRE(!(kv.first >= TB376FC_DP_LINK_PA + 0x200ULL && kv.first <= TB376FC_DP_LINK_PA + 0x2acULL));
        }
    }

    // 4. Fix 1a: Reconfiguring an already-active DP_AUDIO_CFG[1:0] MUST clear [1:0] = 0
    //    strictly BEFORE writing SDP_CFG/ACR_CTRL/SDP headers, and re-enable [0] = 1 strictly AFTER!
    {
        hw.trace.clear();
        hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG] = UINT32_C(0x55aa0001);
        Tb376fcDpAudioConfig cfg16 = { TB376FC_DP_AUDIO_FMT_LPCM, 48000U, 2U, 16U, 0x00U };
        Tb376fcDpAudioTiming atm16;
        REQUIRE(tb376fc_dp_audio_configure(&mmio, &cfg16, &edid.modes[0], TB376FC_DP_RATE_HBR2_KHZ, 4U, &atm16) == TB376FC_DP_OK);
        const uint64_t kAudCfgPa = TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_CFG;
        const uint64_t kSdpCfgPa = TB376FC_DP_LINK_PA + TB376FC_DP_LINK_SDP_CFG;
        const uint64_t kAcrPa    = TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_ACR_CTRL;
        const uint64_t kInfo1Pa  = TB376FC_DP_LINK_PA + TB376FC_DP_LINK_AUDIO_INFOFRAME_1;
        size_t firstClearIdx = hw.trace.size();
        size_t lastEnableIdx = hw.trace.size();
        size_t sdpIdx        = hw.trace.size();
        size_t acrIdx        = hw.trace.size();
        size_t info1Idx      = hw.trace.size();
        for (size_t i = 0U; i < hw.trace.size(); ++i) {
            if (hw.trace[i].first == kAudCfgPa && hw.trace[i].second == UINT32_C(0x55aa0000) && firstClearIdx == hw.trace.size()) {
                firstClearIdx = i;
            }
            if (hw.trace[i].first == kAudCfgPa && hw.trace[i].second == UINT32_C(0x55aa0001)) {
                lastEnableIdx = i;
            }
            if (hw.trace[i].first == kSdpCfgPa && sdpIdx == hw.trace.size()) sdpIdx = i;
            if (hw.trace[i].first == kAcrPa    && acrIdx == hw.trace.size()) acrIdx = i;
            if (hw.trace[i].first == kInfo1Pa)                               info1Idx = i;
        }
        REQUIRE(firstClearIdx < sdpIdx);
        REQUIRE(firstClearIdx < acrIdx);
        REQUIRE(info1Idx < lastEnableIdx);
        REQUIRE(hw.regs[kAudCfgPa] == UINT32_C(0x55aa0001));
    }

    // 5. Fix 1b: Connect & S2Idle PM resume align activeAudio.bitsPerSample with EDID capability!
    {
        // (a) Default 24-bit capable EDID (0x07 / 0x05) -> 24-bit on BOTH connect AND PM resume!
        AuditHw hw24;
        Tb376fcDpMmioOps mmio24 = { &hw24, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpI2cOps  i2c24  = { &hw24, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps rpmh24 = { &hw24, auditRpmhVote };
        Tb376fcDpController c24;
        Tb376fcDpPmContext  pm24;
        tb376fc_dp_controller_init(&c24, TB376FC_DP_STAGE_EXT_DISPLAY);
        tb376fc_dp_pm_init(&pm24, true);
        Tb376fcDpAltModeEvent ev = {};
        ev.seq = 1U; ev.polarity = TB376FC_OTG_CC_CC1; ev.pinAssignment = 3U; ev.laneCount = 4U; ev.hpdHigh = true;
        REQUIRE(tb376fc_dp_process_altmode_event(&c24, &ev, &mmio24, &i2c24, &rpmh24, 0ULL, 0U) == TB376FC_DP_OK);
        REQUIRE(c24.audioActive);
        const uint8_t exp24 = tb376fc_dp_audio_select_bps(false, 0U, c24.edid.audioBitDepthMask);
        REQUIRE(exp24 == 24U && c24.activeAudio.bitsPerSample == 24U);
        tb376fc_dp_pm_note_attach(&pm24, &ev, true);
        REQUIRE(tb376fc_dp_pm_suspend_hardware(&c24, &pm24, &mmio24, &i2c24) == TB376FC_DP_OK);
        bool unplug24 = true;
        REQUIRE(tb376fc_dp_pm_resume_hardware(&c24, &pm24, &mmio24, &i2c24, &rpmh24, 0ULL, 0U, &unplug24) == TB376FC_DP_OK);
        REQUIRE(!unplug24 && c24.audioActive && c24.activeAudio.bitsPerSample == 24U);

        // (b) 16-bit-only LPCM EDID (bit-depth mask = 0x01) -> 16-bit on BOTH connect AND PM resume!
        AuditHw hw16;
        // Patch CTA-861 Audio Data Block SAD byte 2 (bits [2:0] = 0x01 -> 16-bit only) & recompute block-1 checksum
        REQUIRE(hw16.edidRom.size() >= 256U && hw16.edidRom[128] == 0x02U);
        const uint8_t dtdOff = hw16.edidRom[130];
        bool patchedSad = false;
        for (size_t pos = 132U; pos < 128U + static_cast<size_t>(dtdOff); ) {
            const uint8_t hdr = hw16.edidRom[pos];
            const uint8_t tag = static_cast<uint8_t>((hdr >> 5U) & 0x07U);
            const uint8_t len = static_cast<uint8_t>(hdr & 0x1fU);
            if (tag == 1U && len >= 3U) {
                for (size_t s = 0U; s + 2U < len; s += 3U) {
                    if (((hw16.edidRom[pos + 1U + s] >> 3U) & 0x0fU) == 1U) {
                        hw16.edidRom[pos + 3U + s] = 0x01U; // 16-bit only!
                        patchedSad = true;
                    }
                }
            }
            pos += 1U + static_cast<size_t>(len);
        }
        REQUIRE(patchedSad);
        uint8_t sum = 0U;
        for (size_t k = 128U; k < 255U; ++k) sum = static_cast<uint8_t>(sum + hw16.edidRom[k]);
        hw16.edidRom[255] = static_cast<uint8_t>(0U - sum);

        Tb376fcDpMmioOps mmio16 = { &hw16, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpI2cOps  i2c16  = { &hw16, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps rpmh16 = { &hw16, auditRpmhVote };
        Tb376fcDpController c16;
        Tb376fcDpPmContext  pm16;
        tb376fc_dp_controller_init(&c16, TB376FC_DP_STAGE_EXT_DISPLAY);
        tb376fc_dp_pm_init(&pm16, true);
        REQUIRE(tb376fc_dp_process_altmode_event(&c16, &ev, &mmio16, &i2c16, &rpmh16, 0ULL, 0U) == TB376FC_DP_OK);
        REQUIRE(c16.audioActive && c16.edid.audioBitDepthMask == 0x01U && c16.activeAudio.bitsPerSample == 16U);
        tb376fc_dp_pm_note_attach(&pm16, &ev, true);
        REQUIRE(tb376fc_dp_pm_suspend_hardware(&c16, &pm16, &mmio16, &i2c16) == TB376FC_DP_OK);
        bool unplug16 = true;
        REQUIRE(tb376fc_dp_pm_resume_hardware(&c16, &pm16, &mmio16, &i2c16, &rpmh16, 0ULL, 0U, &unplug16) == TB376FC_DP_OK);
        REQUIRE(!unplug16 && c16.audioActive && c16.activeAudio.bitsPerSample == 16U);
    }

    std::printf("  [PASS] Suite 10: sde_dp audio MMIO fixes (+0x044 levels, 5x SDP, 0->1 CFG edge, EDID bps align, opt-in gate)\n");
}

// ============================================================================
// Suite 11: ADSP SPF DisplayPort Playback Graph & Integer Q15 Mixer
// ============================================================================
struct MockDpAdsp {
    std::vector<std::vector<uint8_t>> rxQueue;
    std::vector<std::string>          eventLog;
    bool                              ready          = true;
    bool                              rpmhHeld       = false;
    bool                              dpLinkAudOn    = false;
    uint8_t                           lastLinkBps    = 0U;
    uint32_t                          failOpcode     = 0U;
    uint32_t                          txCount        = 0U;
    uint32_t                          wrDataCount    = 0U;
    bool                              dropWrDone     = false;

    void pushRsp(uint32_t dstPort, uint32_t srcPort, uint32_t token, uint32_t opcode, const uint32_t *w, uint32_t nw) {
        uint8_t pl[64] = {};
        for (uint32_t i = 0U; i < nw; ++i) {
            pl[i * 4U + 0U] = static_cast<uint8_t>(w[i] & 0xffU);
            pl[i * 4U + 1U] = static_cast<uint8_t>((w[i] >> 8U) & 0xffU);
            pl[i * 4U + 2U] = static_cast<uint8_t>((w[i] >> 16U) & 0xffU);
            pl[i * 4U + 3U] = static_cast<uint8_t>((w[i] >> 24U) & 0xffU);
        }
        Tb376fcDpAudGprHdr h = {};
        h.hdr_words  = TB376FC_DP_AUD_GPR_HDR_WORDS;
        h.dst_domain = TB376FC_DP_AUD_GPR_DOMAIN_APPS;
        h.src_domain = TB376FC_DP_AUD_GPR_DOMAIN_ADSP;
        h.src_port   = srcPort;
        h.dst_port   = dstPort;
        h.token      = token;
        h.opcode     = opcode;
        uint8_t pkt[128] = {};
        uint32_t tot = 0U;
        REQUIRE(tb376fc_dp_audio_gpr_encode(&h, pl, nw * 4U, pkt, sizeof(pkt), &tot) == TB376FC_DP_OK);
        rxQueue.emplace_back(pkt, pkt + tot);
    }
};

bool mockDpSpfReady(void *ctx) {
    return static_cast<MockDpAdsp *>(ctx)->ready;
}

int mockDpSpfSend(void *ctx, const void *pkt, uint32_t len) {
    auto *m = static_cast<MockDpAdsp *>(ctx);
    m->txCount += 1U;
    REQUIRE(len <= TB376FC_DP_AUD_GPR_MAX_PAYLOAD);
    Tb376fcDpAudGprHdr h = {};
    const uint8_t *pl = nullptr;
    uint32_t plen = 0U;
    REQUIRE(tb376fc_dp_audio_gpr_decode(pkt, len, &h, &pl, &plen) == TB376FC_DP_OK);
    REQUIRE(h.src_port == TB376FC_DP_AUD_GPR_PORT_CLIENT); // Always disjoint 0x2005!
    REQUIRE(h.dst_domain == TB376FC_DP_AUD_GPR_DOMAIN_ADSP);
    REQUIRE(h.src_domain == TB376FC_DP_AUD_GPR_DOMAIN_APPS);

    if (h.opcode == TB376FC_DP_AUD_PRM_CMD_REQ_HW_RSC) {
        m->eventLog.push_back("PRM_REQ");
        uint32_t pid = 0U;
        if (plen >= 24U) {
            pid = static_cast<uint32_t>(pl[20]) | (static_cast<uint32_t>(pl[21]) << 8U) |
                  (static_cast<uint32_t>(pl[22]) << 16U) | (static_cast<uint32_t>(pl[23]) << 24U);
        }
        const bool failThisPrm = (m->failOpcode == h.opcode) ||
                                 (m->failOpcode == TB376FC_DP_AUD_PRM_RSC_LPASS_CORE && pid == TB376FC_DP_AUD_PRM_RSC_LPASS_CORE);
        const uint32_t w[2] = { pid ? pid : h.opcode, failThisPrm ? 1U : 0U };
        m->pushRsp(h.src_port, h.dst_port, h.token,
                   (m->failOpcode == h.opcode) ? TB376FC_DP_AUD_GPR_IBASIC_RSP : TB376FC_DP_AUD_PRM_RSP_REQ_HW_RSC,
                   w, 2U);
    } else if (h.opcode == TB376FC_DP_AUD_PRM_CMD_REL_HW_RSC) {
        m->eventLog.push_back("PRM_REL");
        const uint32_t w[2] = { h.opcode, 0U };
        m->pushRsp(h.src_port, h.dst_port, h.token, TB376FC_DP_AUD_PRM_RSP_REL_HW_RSC, w, 2U);
    } else if (h.opcode == TB376FC_DP_AUD_APM_CMD_SHMEM_MAP) {
        m->eventLog.push_back("SHMEM_MAP");
        const uint32_t hdl[1] = { 0x40009001U };
        m->pushRsp(h.src_port, h.dst_port, h.token, TB376FC_DP_AUD_APM_RSP_SHMEM_MAP, hdl, 1U);
    } else if (h.opcode == TB376FC_DP_AUD_APM_CMD_SHMEM_UNMAP) {
        m->eventLog.push_back("SHMEM_UNMAP");
        const uint32_t w[2] = { h.opcode, 0U };
        m->pushRsp(h.src_port, h.dst_port, h.token, TB376FC_DP_AUD_GPR_IBASIC_RSP, w, 2U);
    } else if (h.opcode == TB376FC_DP_AUD_APM_CMD_GRAPH_OPEN) {
        m->eventLog.push_back("GRAPH_OPEN");
        const uint32_t w[2] = { h.opcode, 0U };
        m->pushRsp(h.src_port, h.dst_port, h.token, TB376FC_DP_AUD_GPR_IBASIC_RSP, w, 2U);
    } else if (h.opcode == TB376FC_DP_AUD_APM_CMD_SET_CFG) {
        m->eventLog.push_back("SET_CFG");
        uint32_t miid = 0U;
        if (plen >= 20U) {
            miid = static_cast<uint32_t>(pl[16]) | (static_cast<uint32_t>(pl[17]) << 8U) |
                   (static_cast<uint32_t>(pl[18]) << 16U) | (static_cast<uint32_t>(pl[19]) << 24U);
        }
        const uint32_t st = (m->failOpcode == TB376FC_DP_AUD_IID_WR_EP && miid == TB376FC_DP_AUD_IID_WR_EP) ? 2U : 0U;
        const uint32_t w[2] = { h.opcode, st };
        m->pushRsp(h.src_port, h.dst_port, h.token, TB376FC_DP_AUD_GPR_IBASIC_RSP, w, 2U);
    } else if (h.opcode == TB376FC_DP_AUD_APM_CMD_GRAPH_PREPARE) {
        m->eventLog.push_back("GRAPH_PREPARE");
        const uint32_t w[2] = { h.opcode, 0U };
        m->pushRsp(h.src_port, h.dst_port, h.token, TB376FC_DP_AUD_GPR_IBASIC_RSP, w, 2U);
    } else if (h.opcode == TB376FC_DP_AUD_APM_CMD_GRAPH_START) {
        m->eventLog.push_back("GRAPH_START");
        const uint32_t st = (m->failOpcode == h.opcode) ? 9U : 0U;
        const uint32_t w[2] = { h.opcode, st };
        m->pushRsp(h.src_port, h.dst_port, h.token, TB376FC_DP_AUD_GPR_IBASIC_RSP, w, 2U);
    } else if (h.opcode == TB376FC_DP_AUD_APM_CMD_GRAPH_STOP) {
        m->eventLog.push_back("GRAPH_STOP");
        const uint32_t w[2] = { h.opcode, 0U };
        m->pushRsp(h.src_port, h.dst_port, h.token, TB376FC_DP_AUD_GPR_IBASIC_RSP, w, 2U);
    } else if (h.opcode == TB376FC_DP_AUD_APM_CMD_GRAPH_CLOSE) {
        m->eventLog.push_back("GRAPH_CLOSE");
        const uint32_t w[2] = { h.opcode, 0U };
        m->pushRsp(h.src_port, h.dst_port, h.token, TB376FC_DP_AUD_GPR_IBASIC_RSP, w, 2U);
    } else if (h.opcode == TB376FC_DP_AUD_DATA_CMD_WR_MEDIA_FMT) {
        m->eventLog.push_back("WR_MEDIA_FMT");
        const uint32_t st = (m->failOpcode == h.opcode) ? 5U : 0U;
        const uint32_t w[2] = { h.opcode, st };
        m->pushRsp(h.src_port, h.dst_port, h.token, TB376FC_DP_AUD_GPR_IBASIC_RSP, w, 2U);
    } else if (h.opcode == TB376FC_DP_AUD_DATA_CMD_WR_BUFFER_V2) {
        m->wrDataCount += 1U;
        if (!m->dropWrDone) {
            const uint32_t w[4] = { 0U, 0U, 0x40009001U, 0U }; // WR_DONE_V2 status=0 at +12
            m->pushRsp(h.src_port, h.dst_port, h.token, TB376FC_DP_AUD_DATA_RSP_WR_DONE_V2_A, w, 4U);
        }
    }
    return TB376FC_DP_OK;
}

int mockDpSpfRecv(void *ctx, void *outBuf, uint32_t outCap, uint32_t *outLen) {
    auto *m = static_cast<MockDpAdsp *>(ctx);
    if (m->rxQueue.empty()) {
        *outLen = 0U;
        return TB376FC_DP_ERR_NOT_READY;
    }
    const auto pkt = m->rxQueue.front();
    m->rxQueue.erase(m->rxQueue.begin());
    REQUIRE(pkt.size() <= outCap);
    std::memcpy(outBuf, pkt.data(), pkt.size());
    *outLen = static_cast<uint32_t>(pkt.size());
    return TB376FC_DP_OK;
}

int mockDpSpfRpmh(void *ctx, bool hold) {
    auto *m = static_cast<MockDpAdsp *>(ctx);
    m->rpmhHeld = hold;
    m->eventLog.push_back(hold ? "RPMH_HOLD" : "RPMH_REL");
    return TB376FC_DP_OK;
}

int mockDpSpfLink(void *ctx, bool enable, uint8_t bps) {
    auto *m = static_cast<MockDpAdsp *>(ctx);
    m->dpLinkAudOn = enable;
    m->lastLinkBps = bps;
    m->eventLog.push_back(enable ? "DP_LINK_ON" : "DP_LINK_OFF");
    return TB376FC_DP_OK;
}

static uint32_t rdLe32Host(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) | (static_cast<uint32_t>(p[3]) << 24U);
}

void testSuite11DpAudioSpfAndMixer() {
    // 1. Fail-closed mode & BPS selectors
    REQUIRE(tb376fc_dp_audio_resolve_mode(false, 0U) == TB376FC_DP_AUD_MODE_OFF);
    REQUIRE(tb376fc_dp_audio_resolve_mode(true,  0U) == TB376FC_DP_AUD_MODE_OFF);
    REQUIRE(tb376fc_dp_audio_resolve_mode(true,  1U) == TB376FC_DP_AUD_MODE_EDID);
    REQUIRE(tb376fc_dp_audio_resolve_mode(true,  2U) == TB376FC_DP_AUD_MODE_FORCE);

    REQUIRE(tb376fc_dp_audio_select_bps(false, 0U, 0x07U) == 24U); // 16/20/24-bit -> default 24-bit Tuna QRD
    REQUIRE(tb376fc_dp_audio_select_bps(false, 0U, 0x01U) == 16U); // 16-bit only EDID -> auto-downgrade!
    REQUIRE(tb376fc_dp_audio_select_bps(false, 0U, 0x00U) == 24U); // No SAD mask -> default 24-bit
    REQUIRE(tb376fc_dp_audio_select_bps(true, 16U, 0x07U) == 16U); // Explicit override
    REQUIRE(tb376fc_dp_audio_select_bps(true, 24U, 0x01U) == 24U);

    // 1b. Verify 36-bit SM8735P DMA mask, exact 4 KiB page-aligned 320 ms ring & OTG-host trace opt-in (incl. =2!)
    REQUIRE(TB376FC_DP_AUD_DMA_PHYS_MASK36 == UINT64_C(0x0000000ffffff000));
    REQUIRE((UINT64_C(0x880000000) & TB376FC_DP_AUD_DMA_PHYS_MASK36) == UINT64_C(0x880000000));
    REQUIRE((UINT64_C(0x9f4100000) & TB376FC_DP_AUD_DMA_PHYS_MASK36) == UINT64_C(0x9f4100000));
    REQUIRE((UINT64_C(0x1000000000) & TB376FC_DP_AUD_DMA_PHYS_MASK36) == 0ULL);
    REQUIRE(TB376FC_DP_AUD_IO_RING_FRAMES == 15360U);
    REQUIRE(TB376FC_DP_AUD_IO_RING_BYTES == 122880U);
    REQUIRE((TB376FC_DP_AUD_IO_RING_BYTES % 4096U) == 0U);
    REQUIRE((TB376FC_DP_AUD_IO_RING_FRAMES % TB376FC_DP_AUD_PERIOD_FRAMES) == 0U);
    REQUIRE(TB376FC_DP_AUD_OUTPUT_SAFETY_OFFSET == 1440U);
    REQUIRE(TB376FC_DP_AUD_OUTPUT_LATENCY == 3360U);

    REQUIRE(!tb376fc_dp_altmode_resolve_otg_host_trace_opt_in(false, 0U, false, 0U));
    REQUIRE(!tb376fc_dp_altmode_resolve_otg_host_trace_opt_in(true,  0U, true,  2U)); // explicit =0 wins!
    REQUIRE( tb376fc_dp_altmode_resolve_otg_host_trace_opt_in(true,  1U, false, 0U));
    REQUIRE( tb376fc_dp_altmode_resolve_otg_host_trace_opt_in(true,  2U, false, 0U)); // tb376fc-otg-host=2!
    REQUIRE( tb376fc_dp_altmode_resolve_otg_host_trace_opt_in(false, 0U, true,  1U));
    REQUIRE( tb376fc_dp_altmode_resolve_otg_host_trace_opt_in(false, 0U, true,  2U));
    REQUIRE(!tb376fc_dp_altmode_resolve_otg_host_trace_opt_in(false, 0U, true,  0U));

    // Verify persistent OTGR DP-audio trace helper encodes DP_STEP tag = (1<<16) | 0x100 | subStep!
    gRingLog.clear();
    tb376fc_dp_altmode_trace_dp_audio(TB376FC_DP_AUD_TRACE_DMA, 0, 0x880000U, 0x80001000U, true);
    REQUIRE(gRingLog.size() == 1U);
    REQUIRE(gRingLog[0].src == TB376FC_OTGR_SRC_DP && gRingLog[0].evt == TB376FC_OTGR_EVT_DP_STEP);
    REQUIRE(gRingLog[0].a0 == ((UINT32_C(1) << 16U) | 0x0100U | TB376FC_DP_AUD_TRACE_DMA));
    REQUIRE(gRingLog[0].a1 == 0U && gRingLog[0].a2 == 0x880000U && gRingLog[0].a3 == 0x80001000U);

    // 1c. Verify STEP266..STEP273 OTGR tag encodings, name-tag packer, Guard 1 restart detector & Guards 1..4 ladder policy
    const uint32_t newSteps[8] = {
        TB376FC_DP_AUD_TRACE_MAP_STREAM, // 10 -> STEP266
        TB376FC_DP_AUD_TRACE_STREAM_ACT, // 11 -> STEP267
        TB376FC_DP_AUD_TRACE_SET_CTRL,   // 12 -> STEP268
        TB376FC_DP_AUD_TRACE_SET_FMT,    // 13 -> STEP269
        TB376FC_DP_AUD_TRACE_SET_RATE,   // 14 -> STEP270
        TB376FC_DP_AUD_TRACE_LADDER,     // 15 -> STEP271
        TB376FC_DP_AUD_TRACE_RESTART,    // 16 -> STEP272
        TB376FC_DP_AUD_TRACE_SPK_UC,     // 17 -> STEP273
    };
    gRingLog.clear();
    for (uint32_t i = 0U; i < 8U; ++i) {
        tb376fc_dp_altmode_trace_dp_audio(newSteps[i], 0, 0x10U + i, 0x20U + i, false);
        REQUIRE(gRingLog.size() == i + 1U);
        REQUIRE(gRingLog[i].a0 == ((UINT32_C(1) << 16U) | (266U + i)));
    }

    // Fail-closed ladder boot-arg resolver (default 0; ONLY explicit =1 enables)
    REQUIRE(tb376fc_dp_audio_resolve_ladder_mode(false, 0U) == TB376FC_DP_AUD_LADDER_OFF);
    REQUIRE(tb376fc_dp_audio_resolve_ladder_mode(false, 1U) == TB376FC_DP_AUD_LADDER_OFF);
    REQUIRE(tb376fc_dp_audio_resolve_ladder_mode(true,  0U) == TB376FC_DP_AUD_LADDER_OFF);
    REQUIRE(tb376fc_dp_audio_resolve_ladder_mode(true,  2U) == TB376FC_DP_AUD_LADDER_OFF);
    REQUIRE(tb376fc_dp_audio_resolve_ladder_mode(true,  1U) == TB376FC_DP_AUD_LADDER_ON);

    // Compact 4-char ASCII name-tag packing (big-endian FourCC)
    REQUIRE(tb376fc_dp_audio_pack_name_tag(nullptr)       == 0U);
    REQUIRE(tb376fc_dp_audio_pack_name_tag("")            == 0U);
    REQUIRE(tb376fc_dp_audio_pack_name_tag("audiomxd")    == 0x61756469U); // 'audi'
    REQUIRE(tb376fc_dp_audio_pack_name_tag("coreaudiod")  == 0x636f7265U); // 'core'
    REQUIRE(tb376fc_dp_audio_pack_name_tag("ab")          == 0x00006162U);

    // Guard 1: same-name different-PID crash-restart detection!
    REQUIRE(!tb376fc_dp_audio_is_client_restart(80U, "audiomxd", 80U,  "audiomxd"));  // same PID -> OK
    REQUIRE(!tb376fc_dp_audio_is_client_restart(80U, "audiomxd", 215U, "coreaudiod")); // diff proc -> OK
    REQUIRE(!tb376fc_dp_audio_is_client_restart(0U,  "audiomxd", 215U, "audiomxd"));   // unknown PID -> false
    REQUIRE(!tb376fc_dp_audio_is_client_restart(80U, "",         215U, ""));           // empty name -> false
    REQUIRE( tb376fc_dp_audio_is_client_restart(80U, "audiomxd", 215U, "audiomxd"));   // RESTART detected!

    // Guards 1..4 deterministic fallback decision matrix
    const uint64_t kDelay = 72000000ULL; // 3000 ms @ 24 MHz
    const uint64_t kT0    = 100000000ULL;
    // Disabled (default 0) -> NEVER triggers
    REQUIRE(!tb376fc_dp_audio_should_ladder_fallback(0U, false, false, 1U, 0U, kT0 + kDelay, kT0, kDelay, false));
    // Enabled, before 3000 ms -> does not trigger yet
    REQUIRE(!tb376fc_dp_audio_should_ladder_fallback(1U, false, false, 1U, 0U, kT0 + kDelay - 1ULL, kT0, kDelay, false));
    // Enabled, no newUserClient seen yet -> does not trigger
    REQUIRE(!tb376fc_dp_audio_should_ladder_fallback(1U, false, false, 0U, 0U, kT0 + kDelay, kT0, kDelay, false));
    // Enabled, mapStream already succeeded (H1 / healthy HALS!) -> NEVER triggers
    REQUIRE(!tb376fc_dp_audio_should_ladder_fallback(1U, false, false, 1U, 1U, kT0 + kDelay, kT0, kDelay, false));
    // Guard 1: restart detected -> ABORTED
    REQUIRE(!tb376fc_dp_audio_should_ladder_fallback(1U, false, true,  2U, 0U, kT0 + kDelay, kT0, kDelay, false));
    // Guard 2: one-shot already attempted -> NEVER triggers a second time
    REQUIRE(!tb376fc_dp_audio_should_ladder_fallback(1U, true,  false, 1U, 0U, kT0 + kDelay, kT0, kDelay, false));
    // Guard 3/tone safety: IO engine or 500 ms diagnostic tone still active -> waits until idle
    REQUIRE(!tb376fc_dp_audio_should_ladder_fallback(1U, false, false, 1U, 0U, kT0 + kDelay, kT0, kDelay, true));
    // All guards satisfied -> triggers ONCE!
    REQUIRE( tb376fc_dp_audio_should_ladder_fallback(1U, false, false, 1U, 0U, kT0 + kDelay, kT0, kDelay, false));
    REQUIRE(TB376FC_DP_AUD_LADDER_DELAY_MS == 3000U);
    REQUIRE(TB376FC_DP_AUD_LADDER_UC_DRAIN_MS == 2000U);
    REQUIRE(TB376FC_DP_AUD_LADDER_SETTLE_MS == 500U);

    // 1c-2. 0 Hz idle & S2Idle park decision matrix (eliminates 4 Hz 250 ms wake-churn!)
    //   - Suspended (S2Idle) -> ALWAYS 0 Hz indefinite park (false)
    REQUIRE(!tb376fc_dp_audio_should_poll_ladder_timer(true,  1U, false, false, 1U, 0U));
    //   - Ladder disabled -> 0 Hz park
    REQUIRE(!tb376fc_dp_audio_should_poll_ladder_timer(false, 0U, false, false, 1U, 0U));
    //   - Ladder already attempted or restart detected -> 0 Hz park
    REQUIRE(!tb376fc_dp_audio_should_poll_ladder_timer(false, 1U, true,  false, 1U, 0U));
    REQUIRE(!tb376fc_dp_audio_should_poll_ladder_timer(false, 1U, false, true,  1U, 0U));
    //   - Before first userClient OR after mapStream succeeded (steady idle) -> 0 Hz park
    REQUIRE(!tb376fc_dp_audio_should_poll_ladder_timer(false, 1U, false, false, 0U, 0U));
    REQUIRE(!tb376fc_dp_audio_should_poll_ladder_timer(false, 1U, false, false, 1U, 1U));
    //   - Narrow one-shot wait window (awake, ladder on, client connected, not yet mapped) -> 250 ms timer
    REQUIRE( tb376fc_dp_audio_should_poll_ladder_timer(false, 1U, false, false, 1U, 0U));

    // 1d. Verify 24A446 binary- & silicon-proven Apple-native 'thun'/'hdmi' (PropSet 0) + 'hdmi'/'hdmi' (PropSet 1) policy:
    //   - tb376fc-dp-aud-propset resolution: fail-closed default 0 ('thun'), explicit 1 ('hdmi' fallback).
    //   - PropSet 0 (default): 'thun'/'hdmi' + IOAV UI/legacy UID -> VirtualAudio Device_Thunderbolt_Aspen
    //     ('ptbo' / Thunderbolt Output + HardwareVolumeControl bound to ID=1/ID=2 controls!).
    //   - PropSet 1 (tb376fc-dp-aud-propset=1 or one-shot ladder fallback): minimal 'hdmi'/'hdmi' -> Device_HDMI_Aspen ('phdm').
    //   - Invalid propSet values (2, 0xffffffffU) fail-closed to PropSet 0 ('thun'/'hdmi').
    //   - "wants output trap" / "wants input trap" MUST ALWAYS be false (CoreAudio 0x2297cc8a4/0x229a10f44 IOConnectTrap6)
    //   - "allows auto route" ('auto') MUST be 1 on ALL PropSets
    //   - "output channel layout" MUST be [Left(1), Right(2)] on ALL PropSets
    //   - "custom property info" & 'parr' MUST NEVER be published ('parr' = Parrot AC3/MAT mode + 8B CFTypeRef mismatch!)
    REQUIRE(TB376FC_DP_AUD_TRANSPORT_THUNDERBOLT == 0x7468756eU); // 'thun'
    REQUIRE(tb376fc_dp_audio_resolve_propset(false, 0U) == TB376FC_DP_AUD_PROPSET_R2_FULL);
    REQUIRE(tb376fc_dp_audio_resolve_propset(false, 1U) == TB376FC_DP_AUD_PROPSET_R2_FULL);
    REQUIRE(tb376fc_dp_audio_resolve_propset(true,  0U) == TB376FC_DP_AUD_PROPSET_R2_FULL);
    REQUIRE(tb376fc_dp_audio_resolve_propset(true,  1U) == TB376FC_DP_AUD_PROPSET_SPEAKER_PARITY);
    REQUIRE(tb376fc_dp_audio_resolve_propset(true,  2U) == TB376FC_DP_AUD_PROPSET_R2_FULL);
    REQUIRE(tb376fc_dp_audio_resolve_propset(true,  0xffffffffU) == TB376FC_DP_AUD_PROPSET_R2_FULL);

    tb376fc_dp_audio_get_prop_policy(TB376FC_DP_AUD_PROPSET_R2_FULL, nullptr); // null-safe
    Tb376fcDpAudPropPolicy ps0{}, ps1{}, ps2{}, psBad{};
    tb376fc_dp_audio_get_prop_policy(TB376FC_DP_AUD_PROPSET_R2_FULL, &ps0);
    tb376fc_dp_audio_get_prop_policy(TB376FC_DP_AUD_PROPSET_SPEAKER_PARITY, &ps1);
    tb376fc_dp_audio_get_prop_policy(2U, &ps2);
    tb376fc_dp_audio_get_prop_policy(0xffffffffU, &psBad);

    REQUIRE(ps0.propSet == TB376FC_DP_AUD_PROPSET_R2_FULL);
    REQUIRE(ps0.transportType == TB376FC_DP_AUD_TRANSPORT_THUNDERBOLT);
    REQUIRE(ps0.terminalType == TB376FC_DP_AUD_TERMINAL_HDMI);
    REQUIRE(ps0.transportType != TB376FC_DP_AUD_TRANSPORT_HDMI);
    REQUIRE(ps0.transportType != TB376FC_DP_AUD_TRANSPORT_DPRT);
    REQUIRE(ps0.terminalType != TB376FC_DP_AUD_TERMINAL_DPRT);
    REQUIRE(ps0.allowsAutoRoute == 1U);
    REQUIRE(ps0.outputChCount == 2U);
    REQUIRE(ps0.outputChLabels[0] == TB376FC_DP_AUD_CH_LABEL_LEFT);
    REQUIRE(ps0.outputChLabels[1] == TB376FC_DP_AUD_CH_LABEL_RIGHT);
    REQUIRE(!ps0.wantsOutputTrap);
    REQUIRE(!ps0.wantsInputTrap);
    REQUIRE(!ps0.publishCustomPropInfo);
    REQUIRE(!ps0.publishParrotProp);
    REQUIRE(ps0.publishUiSupported);
    REQUIRE(ps0.publishLegacyUidList);

    REQUIRE(ps1.propSet == TB376FC_DP_AUD_PROPSET_SPEAKER_PARITY);
    REQUIRE(ps1.transportType == TB376FC_DP_AUD_TRANSPORT_HDMI);
    REQUIRE(ps1.terminalType == TB376FC_DP_AUD_TERMINAL_HDMI);
    REQUIRE(ps1.allowsAutoRoute == 1U);
    REQUIRE(ps1.outputChCount == 2U);
    REQUIRE(ps1.outputChLabels[0] == TB376FC_DP_AUD_CH_LABEL_LEFT);
    REQUIRE(ps1.outputChLabels[1] == TB376FC_DP_AUD_CH_LABEL_RIGHT);
    REQUIRE(!ps1.wantsOutputTrap);
    REQUIRE(!ps1.wantsInputTrap);
    REQUIRE(!ps1.publishCustomPropInfo);
    REQUIRE(!ps1.publishParrotProp);
    REQUIRE(!ps1.publishUiSupported);
    REQUIRE(!ps1.publishLegacyUidList);

    REQUIRE(ps2.propSet == TB376FC_DP_AUD_PROPSET_R2_FULL);
    REQUIRE(ps2.transportType == TB376FC_DP_AUD_TRANSPORT_THUNDERBOLT);
    REQUIRE(ps2.terminalType == TB376FC_DP_AUD_TERMINAL_HDMI);
    REQUIRE(ps2.allowsAutoRoute == 1U);
    REQUIRE(ps2.publishUiSupported);
    REQUIRE(ps2.publishLegacyUidList);

    REQUIRE(psBad.propSet == TB376FC_DP_AUD_PROPSET_R2_FULL);
    REQUIRE(psBad.transportType == TB376FC_DP_AUD_TRANSPORT_THUNDERBOLT);
    REQUIRE(psBad.terminalType == TB376FC_DP_AUD_TERMINAL_HDMI);
    REQUIRE(psBad.allowsAutoRoute == 1U);
    REQUIRE(!psBad.wantsOutputTrap);
    REQUIRE(!psBad.wantsInputTrap);
    REQUIRE(!psBad.publishCustomPropInfo);
    REQUIRE(!psBad.publishParrotProp);
    REQUIRE(psBad.outputChCount == 2U);
    REQUIRE(psBad.outputChLabels[0] == 1U && psBad.outputChLabels[1] == 2U);

    // 1e. Verify test-only simulated DP audio connect (tb376fc-dp-aud-sim=1) fail-closed policy & synthetic EDID
    REQUIRE(tb376fc_dp_audio_resolve_sim_mode(false, 0U) == TB376FC_DP_AUD_SIM_OFF);
    REQUIRE(tb376fc_dp_audio_resolve_sim_mode(false, 1U) == TB376FC_DP_AUD_SIM_OFF);
    REQUIRE(tb376fc_dp_audio_resolve_sim_mode(true,  0U) == TB376FC_DP_AUD_SIM_OFF);
    REQUIRE(tb376fc_dp_audio_resolve_sim_mode(true,  1U) == TB376FC_DP_AUD_SIM_ON);
    REQUIRE(tb376fc_dp_audio_resolve_sim_mode(true,  2U) == TB376FC_DP_AUD_SIM_OFF);
    REQUIRE(tb376fc_dp_audio_resolve_sim_mode(true,  0xffffffffU) == TB376FC_DP_AUD_SIM_OFF);
    REQUIRE(TB376FC_DP_AUD_SIM_DELAY_MS == 2000U);
    tb376fc_dp_audio_fill_sim_edid(nullptr); // null-safe
    Tb376fcDpEdidInfo simEdid{};
    tb376fc_dp_audio_fill_sim_edid(&simEdid);
    REQUIRE(simEdid.valid);
    REQUIRE(simEdid.basicAudioSupported);
    REQUIRE(simEdid.lpcmSupported);
    REQUIRE(simEdid.audioMaxChannels == TB376FC_DP_AUD_CHANNELS);
    REQUIRE(simEdid.audioSampleRateMask == 0x04U);
    REQUIRE(simEdid.audioBitDepthMask == 0x05U);
    REQUIRE(tb376fc_dp_audio_select_bps(false, 0U, simEdid.audioBitDepthMask) == 24U);
    REQUIRE(std::strcmp(simEdid.monitorName, "SimDPMonitor") == 0);

    // 1f. Fix 2: S2Idle resume ZeroTimeStamp re-anchor policy (prevents backwards sample_time jump!)
    {
        uint64_t seed = 2ULL;
        uint64_t anc  = 1000ULL;
        uint64_t cur  = 480000ULL;
        // Null pointers -> safe false
        REQUIRE(!tb376fc_dp_audio_plan_resume_reanchor(true, nullptr, &anc, &cur, 9000000ULL));
        REQUIRE(!tb376fc_dp_audio_plan_resume_reanchor(true, &seed, nullptr, &cur, 9000000ULL));
        REQUIRE(!tb376fc_dp_audio_plan_resume_reanchor(true, &seed, &anc, nullptr, 9000000ULL));
        // Inactive IO engine across S2Idle -> untouched!
        REQUIRE(!tb376fc_dp_audio_plan_resume_reanchor(false, &seed, &anc, &cur, 9000000ULL));
        REQUIRE(seed == 2ULL && anc == 1000ULL && cur == 480000ULL);
        // Active IO engine across S2Idle -> bumps seed, re-anchors to wake ticks, resets read cursor to 0!
        REQUIRE(tb376fc_dp_audio_plan_resume_reanchor(true, &seed, &anc, &cur, 9000000ULL));
        REQUIRE(seed == 3ULL && anc == 9000000ULL && cur == 0ULL);
        // Subsequent sleep/wake keeps seed strictly monotonic & updates anchor!
        cur = 96000ULL;
        REQUIRE(tb376fc_dp_audio_plan_resume_reanchor(true, &seed, &anc, &cur, 18000000ULL));
        REQUIRE(seed == 4ULL && anc == 18000000ULL && cur == 0ULL);
        // Zero initial seed -> promoted cleanly to 1 (nonzero)
        uint64_t zeroSeed = 0ULL;
        uint64_t zAnc = 0ULL;
        uint64_t zCur = 1234ULL;
        REQUIRE(tb376fc_dp_audio_plan_resume_reanchor(true, &zeroSeed, &zAnc, &zCur, 42000ULL));
        REQUIRE(zeroSeed == 1ULL && zAnc == 42000ULL && zCur == 0ULL);
    }

    // 2. Integer Q15 volume LUT & stereo S32_LE / S16_LE ring mixer with wrap-around
    REQUIRE(tb376fc_dp_audio_vol_pct_to_q15(0U, false)   == 0U);
    REQUIRE(tb376fc_dp_audio_vol_pct_to_q15(50U, false)  == 6338U);
    REQUIRE(tb376fc_dp_audio_vol_pct_to_q15(75U, false)  == 20106U);
    REQUIRE(tb376fc_dp_audio_vol_pct_to_q15(100U, false) == 32768U);
    REQUIRE(tb376fc_dp_audio_vol_pct_to_q15(100U, true)  == 0U);
    for (uint32_t v = 1U; v <= 100U; ++v) {
        REQUIRE(tb376fc_dp_audio_vol_pct_to_q15(v, false) >= tb376fc_dp_audio_vol_pct_to_q15(v - 1U, false));
    }

    const uint32_t lastSlot = TB376FC_DP_AUD_IO_RING_FRAMES - 1U;
    std::vector<int32_t> s32Ring(TB376FC_DP_AUD_IO_RING_FRAMES * 2U, 0);
    s32Ring[lastSlot * 2U + 0U] = 0x40000000;  // +0.5 FS at last slot
    s32Ring[lastSlot * 2U + 1U] = -0x40000000; // -0.5 FS at last slot
    s32Ring[0U * 2U + 0U]       = 0x20000000;  // Wrapped slot 0
    s32Ring[0U * 2U + 1U]       = -0x20000000;
    int32_t outBuf[TB376FC_DP_AUD_PERIOD_FRAMES * 2U] = {};
    uint32_t nz = 0U;
    tb376fc_dp_audio_mix_s32_period(
        s32Ring.data(), TB376FC_DP_AUD_IO_RING_FRAMES, static_cast<uint64_t>(lastSlot), false, 100U, false,
        outBuf, TB376FC_DP_AUD_PERIOD_FRAMES, &nz);
    REQUIRE(nz == 2U);
    REQUIRE(outBuf[0] == 0x40000000 && outBuf[1] == -0x40000000);
    REQUIRE(outBuf[2] == 0x20000000 && outBuf[3] == -0x20000000);

    // Muted -> strictly zero!
    tb376fc_dp_audio_mix_s32_period(
        s32Ring.data(), TB376FC_DP_AUD_IO_RING_FRAMES, static_cast<uint64_t>(lastSlot), false, 100U, true,
        outBuf, TB376FC_DP_AUD_PERIOD_FRAMES, &nz);
    REQUIRE(nz == 0U && outBuf[0] == 0 && outBuf[1] == 0 && outBuf[2] == 0);

    // S16_LE ring input -> exact shift-up to Q31 S32_LE!
    std::vector<int16_t> s16Ring(TB376FC_DP_AUD_IO_RING_FRAMES * 2U, 0);
    s16Ring[0] = 16384;
    s16Ring[1] = -16384;
    tb376fc_dp_audio_mix_s32_period(
        s16Ring.data(), TB376FC_DP_AUD_IO_RING_FRAMES, 0ULL, true, 100U, false,
        outBuf, 4U, &nz);
    REQUIRE(nz == 1U && outBuf[0] == 0x40000000 && outBuf[1] == -0x40000000);

    // 3. Binary verification of every SPF packet (size <= 512 B, exact ACDB IDs & PIDs)
    uint8_t pkt[512] = {};
    uint32_t len = 0U;
    Tb376fcDpAudGprHdr hdr = {};
    const uint8_t *pl = nullptr;
    uint32_t plen = 0U;

    // SHMEM_MAP validates LPASS SMMU CB11 virtual IOVA window [0x80000000, 0xf0000000):
    // must ACCEPT live silicon CB11 IOVAs 0x80000000, 0x80060000, 0x80070000, and REJECT unaligned/out-of-window!
    REQUIRE(tb376fc_dp_audio_build_shmem_map(1U, 0U, 65536U, pkt, sizeof(pkt), &len) == TB376FC_DP_ERR_ARG);
    REQUIRE(tb376fc_dp_audio_build_shmem_map(1U, 0x80070001U, 65536U, pkt, sizeof(pkt), &len) == TB376FC_DP_ERR_ARG);
    REQUIRE(tb376fc_dp_audio_build_shmem_map(1U, 0x10000000U, 65536U, pkt, sizeof(pkt), &len) == TB376FC_DP_ERR_ARG);
    REQUIRE(tb376fc_dp_audio_build_shmem_map(1U, 0x7fff0000U, 65536U, pkt, sizeof(pkt), &len) == TB376FC_DP_ERR_ARG);
    REQUIRE(tb376fc_dp_audio_build_shmem_map(1U, 0xf0000000U, 65536U, pkt, sizeof(pkt), &len) == TB376FC_DP_ERR_ARG);
    REQUIRE(tb376fc_dp_audio_build_shmem_map(1U, 0xfcc00000U, 65536U, pkt, sizeof(pkt), &len) == TB376FC_DP_ERR_ARG);
    REQUIRE(tb376fc_dp_audio_build_shmem_map(1U, 0xefff8000U, 65536U, pkt, sizeof(pkt), &len) == TB376FC_DP_ERR_ARG);
    REQUIRE(tb376fc_dp_audio_build_shmem_map(1U, 0x80000000U, 65536U, pkt, sizeof(pkt), &len) == TB376FC_DP_OK);
    REQUIRE(tb376fc_dp_audio_build_shmem_map(1U, 0x80060000U, 65536U, pkt, sizeof(pkt), &len) == TB376FC_DP_OK);
    REQUIRE(tb376fc_dp_audio_build_shmem_map(1U, 0x80070000U, 65536U, pkt, sizeof(pkt), &len) == TB376FC_DP_OK);
    REQUIRE(tb376fc_dp_audio_gpr_decode(pkt, len, &hdr, &pl, &plen) == TB376FC_DP_OK);
    REQUIRE(hdr.src_port == 0x2005U && hdr.dst_port == 1U && hdr.opcode == TB376FC_DP_AUD_APM_CMD_SHMEM_MAP && plen == 20U);
    REQUIRE(rdLe32Host(pl + 0U) == 0x00010003U); // pool=3, num_regions=1
    REQUIRE(rdLe32Host(pl + 4U) == 4U);          // property_flag=4 (OFFSET_MODE)
    REQUIRE(rdLe32Host(pl + 8U) == 0x80070000U); // live LPASS SMMU CB11 iova32
    REQUIRE(rdLe32Host(pl + 12U) == 1U);         // msw=1 (LPASS_QTB SID)
    REQUIRE(rdLe32Host(pl + 16U) == 65536U);

    // 2-packet GRAPH_OPEN <= 512 B each, with exact factory ACDB container prop IDs (0x08001174, 0x080010cb, 0x0800124d)!
    auto verifyGraphOpenContProps = [&](const uint8_t *gpkt, uint32_t glen) {
        Tb376fcDpAudGprHdr gh = {};
        const uint8_t *gpl = nullptr;
        uint32_t gplen = 0U;
        REQUIRE(tb376fc_dp_audio_gpr_decode(gpkt, glen, &gh, &gpl, &gplen) == TB376FC_DP_OK);
        REQUIRE(gh.opcode == TB376FC_DP_AUD_APM_CMD_GRAPH_OPEN && gplen > 16U);
        const uint32_t tlvTot = rdLe32Host(gpl + 12U);
        const uint8_t *gt = gpl + 16U;
        uint32_t goff = 0U;
        bool sawCont = false;
        while (goff + 16U <= tlvTot) {
            const uint32_t pid   = rdLe32Host(gt + goff + 4U);
            const uint32_t psize = rdLe32Host(gt + goff + 8U);
            const uint8_t *body  = gt + goff + 16U;
            if (pid == TB376FC_DP_AUD_PARAM_CONT_LIST) {
                sawCont = true;
                REQUIRE(psize == 100U); // 25 words
                REQUIRE(rdLe32Host(body + 64U) == 0x08001174U && rdLe32Host(body + 72U) == 1U);
                REQUIRE(rdLe32Host(body + 76U) == 0x080010cbU && rdLe32Host(body + 84U) == 0xffffffffU);
                REQUIRE(rdLe32Host(body + 88U) == 0x0800124dU && rdLe32Host(body + 96U) == 1U);
            }
            goff += 16U + ((psize + 7U) & ~7U);
        }
        REQUIRE(sawCont);
    };
    REQUIRE(tb376fc_dp_audio_build_graph_open_dev(2U, pkt, sizeof(pkt), &len) == TB376FC_DP_OK);
    REQUIRE(len <= 512U);
    verifyGraphOpenContProps(pkt, len);
    REQUIRE(tb376fc_dp_audio_build_graph_open_stream(3U, pkt, sizeof(pkt), &len) == TB376FC_DP_OK);
    REQUIRE(len <= 512U);
    verifyGraphOpenContProps(pkt, len);

    // SET_CFG for both 24-bit and 16-bit modes: scan TLVs for 0x08001008, 0x08001017, 0x08001018, 0x08001154!
    for (uint8_t bps : { uint8_t(24U), uint8_t(16U) }) {
        REQUIRE(tb376fc_dp_audio_build_set_cfg(4U, bps, 0U, 0U, 0U, pkt, sizeof(pkt), &len) == TB376FC_DP_OK);
        REQUIRE(len <= 512U);
        REQUIRE(tb376fc_dp_audio_gpr_decode(pkt, len, &hdr, &pl, &plen) == TB376FC_DP_OK);
        REQUIRE(hdr.opcode == TB376FC_DP_AUD_APM_CMD_SET_CFG && plen > 16U);
        const uint32_t tlvTotal = rdLe32Host(pl + 12U);
        const uint8_t *t = pl + 16U;
        uint32_t off = 0U;
        bool sawPcmOut = false, sawMf = false, sawFs = false, sawDpIntf = false;
        while (off + 16U <= tlvTotal) {
            const uint32_t miid  = rdLe32Host(t + off + 0U);
            const uint32_t pid   = rdLe32Host(t + off + 4U);
            const uint32_t psize = rdLe32Host(t + off + 8U);
            const uint8_t *body  = t + off + 16U;
            if (miid == TB376FC_DP_AUD_IID_PCM_CNV && pid == TB376FC_DP_AUD_PARAM_PCM_OUT_FMT) {
                sawPcmOut = true;
                REQUIRE(psize == 32U);
                REQUIRE(rdLe32Host(body + 12U) == ((bps == 24U) ? 0x00020018U : 0x00010010U));
                REQUIRE(rdLe32Host(body + 16U) == ((bps == 24U) ? 0x001b0020U : 0x000f0010U));
                REQUIRE(rdLe32Host(body + 20U) == 0x00030001U); // LE + DEINTERLEAVED_UNPACKED
                REQUIRE(rdLe32Host(body + 24U) == 0x00020000U); // 2 channels
                REQUIRE(rdLe32Host(body + 28U) == 0x00000201U); // FL/FR
            } else if (miid == TB376FC_DP_AUD_IID_DP_SINK && pid == TB376FC_DP_AUD_PARAM_HW_EP_MF_CFG) {
                sawMf = true;
                REQUIRE(rdLe32Host(body + 0U) == 48000U);
                REQUIRE(rdLe32Host(body + 4U) == ((2U << 16U) | bps));
                REQUIRE(rdLe32Host(body + 8U) == 1U);
            } else if (miid == TB376FC_DP_AUD_IID_DP_SINK && pid == TB376FC_DP_AUD_PARAM_HW_EP_FRAME_SIZE) {
                sawFs = true;
                REQUIRE(rdLe32Host(body + 0U) == 1U);
            } else if (miid == TB376FC_DP_AUD_IID_DP_SINK && pid == TB376FC_DP_AUD_PARAM_DP_INTF_CFG) {
                sawDpIntf = true;
                REQUIRE(psize == 12U);
                REQUIRE(rdLe32Host(body + 0U) == 0U && rdLe32Host(body + 4U) == 0U && rdLe32Host(body + 8U) == 0U);
            }
            off += 16U + ((psize + 7U) & ~7U);
        }
        REQUIRE(sawPcmOut && sawMf && sawFs && sawDpIntf);
    }

    // Verify separate best-effort WR_SH_MEM_EP SET_CFG packet & PRM HW_CORE fallback packet
    REQUIRE(tb376fc_dp_audio_build_wr_ep_set_cfg(5U, pkt, sizeof(pkt), &len) == TB376FC_DP_OK);
    REQUIRE(len <= 512U);
    REQUIRE(tb376fc_dp_audio_gpr_decode(pkt, len, &hdr, &pl, &plen) == TB376FC_DP_OK);
    REQUIRE(hdr.opcode == TB376FC_DP_AUD_APM_CMD_SET_CFG && plen >= 48U);
    REQUIRE(rdLe32Host(pl + 16U) == TB376FC_DP_AUD_IID_WR_EP);
    REQUIRE(tb376fc_dp_audio_build_prm_hw_core(0U, 6U, true, pkt, sizeof(pkt), &len) == TB376FC_DP_ERR_ARG);
    REQUIRE(tb376fc_dp_audio_build_prm_hw_core(1U, 6U, true, pkt, sizeof(pkt), &len) == TB376FC_DP_OK);
    REQUIRE(tb376fc_dp_audio_build_prm_hw_core(2U, 7U, true, pkt, sizeof(pkt), &len) == TB376FC_DP_OK);

    // 4. Full Mock ADSP Session Roundtrip (exact hdmi_dlkm ordering: DP_LINK_ON before GRAPH_START, DP_LINK_OFF after GRAPH_STOP!)
    MockDpAdsp adsp;
    Tb376fcDpAudSpfOps ops = { &adsp, mockDpSpfReady, mockDpSpfSend, mockDpSpfRecv, mockDpSpfRpmh, mockDpSpfLink, nullptr };
    Tb376fcDpAudSpfSession sess;
    tb376fc_dp_audio_spf_init(&sess, &ops, 0x80070000U, TB376FC_DP_AUD_DMA_TOTAL_BYTES, 24U);
    REQUIRE(tb376fc_dp_audio_spf_start(&sess, 32U, 0U) == TB376FC_DP_OK);
    REQUIRE(sess.state == TB376FC_DP_AUD_SPF_STARTED && sess.lastFailStep == 0U && sess.prmHwCore2Held);
    REQUIRE(sess.memMapHandle == 0x40009001U && adsp.rpmhHeld && adsp.dpLinkAudOn && adsp.lastLinkBps == 24U);

    // Verify exact startup ordering (including hw_core_id=2 PRM vote, split SET_CFG & sync WR_MEDIA_FMT!)
    const std::vector<std::string> expStartOrder = {
        "RPMH_HOLD", "PRM_REQ", "PRM_REQ", "PRM_REQ", "SHMEM_MAP",
        "GRAPH_OPEN", "GRAPH_OPEN", "SET_CFG", "SET_CFG", "GRAPH_PREPARE",
        "DP_LINK_ON", "GRAPH_START", "WR_MEDIA_FMT"
    };
    REQUIRE(adsp.eventLog == expStartOrder);
    REQUIRE(sess.lastRxOpcode == TB376FC_DP_AUD_GPR_IBASIC_RSP && sess.lastRxStatus == 0U);

    // 4b. Verify silent 6-period prefill primes ADSP cushion with all-zero silence WITHOUT advancing hwReadCursor!
    std::vector<uint8_t> simDma(TB376FC_DP_AUD_DMA_TOTAL_BYTES, 0x5aU);
    struct CacheCleanLog { uint32_t calls = 0U; std::vector<uint32_t> offsets; };
    CacheCleanLog ccLog;
    auto mockCacheClean = [](void *ctx, const void *va, size_t bytes) {
        auto *lg = static_cast<CacheCleanLog *>(ctx);
        REQUIRE(bytes == TB376FC_DP_AUD_PERIOD_BYTES);
        lg->calls += 1U;
        lg->offsets.push_back(static_cast<uint32_t>(reinterpret_cast<uintptr_t>(va)));
    };
    uint32_t nextSlot = 0U;
    uint32_t preSub = 0U;
    uint64_t hwReadCursor = 0ULL;
    REQUIRE(tb376fc_dp_audio_spf_prime_silent(
                nullptr, simDma.data(), TB376FC_DP_AUD_DMA_SLOTS, TB376FC_DP_AUD_DMA_SLOT_STRIDE,
                TB376FC_DP_AUD_PERIOD_BYTES, TB376FC_DP_AUD_TARGET_IN_FLIGHT, &nextSlot,
                mockCacheClean, &ccLog, &preSub) == TB376FC_DP_ERR_ARG);
    REQUIRE(tb376fc_dp_audio_spf_prime_silent(
                &sess, simDma.data(), TB376FC_DP_AUD_DMA_SLOTS, TB376FC_DP_AUD_DMA_SLOT_STRIDE,
                TB376FC_DP_AUD_PERIOD_BYTES, TB376FC_DP_AUD_TARGET_IN_FLIGHT, &nextSlot,
                mockCacheClean, &ccLog, &preSub) == TB376FC_DP_OK);
    REQUIRE(preSub == TB376FC_DP_AUD_TARGET_IN_FLIGHT);
    REQUIRE(nextSlot == TB376FC_DP_AUD_TARGET_IN_FLIGHT);
    REQUIRE(ccLog.calls == TB376FC_DP_AUD_TARGET_IN_FLIGHT);
    REQUIRE(sess.submittedBuffers == TB376FC_DP_AUD_TARGET_IN_FLIGHT && sess.completedBuffers == 0U);
    REQUIRE(hwReadCursor == 0ULL); // hwReadCursor stays strictly at 0 during silent prefill!
    for (uint32_t s = 0U; s < TB376FC_DP_AUD_TARGET_IN_FLIGHT; ++s) {
        const uint8_t *slotPtr = simDma.data() + s * TB376FC_DP_AUD_DMA_SLOT_STRIDE;
        for (uint32_t b = 0U; b < TB376FC_DP_AUD_PERIOD_BYTES; ++b) {
            REQUIRE(slotPtr[b] == 0U);
        }
    }
    // Idempotent when cushion is already full (inFlight == 6 -> 0 additional submits)
    uint32_t preSub2 = 99U;
    REQUIRE(tb376fc_dp_audio_spf_prime_silent(
                &sess, simDma.data(), TB376FC_DP_AUD_DMA_SLOTS, TB376FC_DP_AUD_DMA_SLOT_STRIDE,
                TB376FC_DP_AUD_PERIOD_BYTES, TB376FC_DP_AUD_TARGET_IN_FLIGHT, &nextSlot,
                mockCacheClean, &ccLog, &preSub2) == TB376FC_DP_OK);
    REQUIRE(preSub2 == 0U && nextSlot == TB376FC_DP_AUD_TARGET_IN_FLIGHT);

    // Poll the 6 silent completions, then submit 6 stereo periods & verify 12 total WR_DONE_V2 completions
    uint32_t doneDelta = 0U;
    REQUIRE(tb376fc_dp_audio_spf_poll_done(&sess, &doneDelta) == TB376FC_DP_OK);
    REQUIRE(doneDelta == 6U && sess.completedBuffers == 6U);
    for (uint32_t s = 0U; s < 6U; ++s) {
        uint32_t tok = 0U;
        REQUIRE(tb376fc_dp_audio_spf_submit_period(
                    &sess, ((nextSlot + s) % TB376FC_DP_AUD_DMA_SLOTS) * TB376FC_DP_AUD_DMA_SLOT_STRIDE,
                    TB376FC_DP_AUD_PERIOD_BYTES, &tok) == TB376FC_DP_OK);
        REQUIRE(tok >= 0x5000U);
        hwReadCursor += TB376FC_DP_AUD_PERIOD_FRAMES;
    }
    REQUIRE(hwReadCursor == static_cast<uint64_t>(sess.completedBuffers) * TB376FC_DP_AUD_PERIOD_FRAMES);
    REQUIRE(tb376fc_dp_audio_spf_poll_done(&sess, &doneDelta) == TB376FC_DP_OK);
    REQUIRE(doneDelta == 6U && sess.submittedBuffers == 12U && sess.completedBuffers == 12U);

    // Clean stop & close ordering
    adsp.eventLog.clear();
    REQUIRE(tb376fc_dp_audio_spf_stop_and_close(&sess, 32U, 0U) == TB376FC_DP_OK);
    REQUIRE(sess.state == TB376FC_DP_AUD_SPF_IDLE && !adsp.rpmhHeld && !adsp.dpLinkAudOn &&
            sess.memMapHandle == 0U && !sess.prmHwCore2Held);
    const std::vector<std::string> expStopOrder = {
        "GRAPH_STOP", "DP_LINK_OFF", "GRAPH_CLOSE", "SHMEM_UNMAP", "PRM_REL", "PRM_REL", "PRM_REL", "RPMH_REL"
    };
    REQUIRE(adsp.eventLog == expStopOrder);

    // 5. Rollback safety when GRAPH_START fails on ADSP: dpLinkAudOn, memMapHandle, PRM & RPMh ALL rolled back,
    //    AND exact failing step (9) + pre-rollback ADSP status/opcode preserved!
    MockDpAdsp failAdsp;
    failAdsp.failOpcode = TB376FC_DP_AUD_APM_CMD_GRAPH_START;
    Tb376fcDpAudSpfOps failOps = { &failAdsp, mockDpSpfReady, mockDpSpfSend, mockDpSpfRecv, mockDpSpfRpmh, mockDpSpfLink, nullptr };
    Tb376fcDpAudSpfSession failSess;
    tb376fc_dp_audio_spf_init(&failSess, &failOps, 0x80060000U, TB376FC_DP_AUD_DMA_TOTAL_BYTES, 16U);
    REQUIRE(tb376fc_dp_audio_spf_start(&failSess, 32U, 0U) == TB376FC_DP_ERR_STATE);
    REQUIRE(failSess.state == TB376FC_DP_AUD_SPF_IDLE);
    REQUIRE(failSess.lastFailStep == 9U && failSess.lastRxStatus == 9U &&
            failSess.lastRxOpcode == TB376FC_DP_AUD_GPR_IBASIC_RSP);
    REQUIRE(!failAdsp.dpLinkAudOn && !failAdsp.rpmhHeld && failSess.memMapHandle == 0U &&
            !failSess.prmCoreHeld && !failSess.prmHwCore2Held);

    // 6. Best-effort WR_EP SET_CFG rejection & PRM 0x0800102b -> 0x08001032 fallback BOTH still succeed cleanly!
    MockDpAdsp wrRejectAdsp;
    wrRejectAdsp.failOpcode = TB376FC_DP_AUD_IID_WR_EP;
    Tb376fcDpAudSpfOps wrRejectOps = { &wrRejectAdsp, mockDpSpfReady, mockDpSpfSend, mockDpSpfRecv, mockDpSpfRpmh, mockDpSpfLink, nullptr };
    Tb376fcDpAudSpfSession wrRejectSess;
    tb376fc_dp_audio_spf_init(&wrRejectSess, &wrRejectOps, 0x80070000U, TB376FC_DP_AUD_DMA_TOTAL_BYTES, 24U);
    REQUIRE(tb376fc_dp_audio_spf_start(&wrRejectSess, 32U, 0U) == TB376FC_DP_OK);
    REQUIRE(wrRejectSess.state == TB376FC_DP_AUD_SPF_STARTED);
    REQUIRE(tb376fc_dp_audio_spf_stop_and_close(&wrRejectSess, 32U, 0U) == TB376FC_DP_OK);

    MockDpAdsp prmFbAdsp;
    prmFbAdsp.failOpcode = TB376FC_DP_AUD_PRM_RSC_LPASS_CORE;
    Tb376fcDpAudSpfOps prmFbOps = { &prmFbAdsp, mockDpSpfReady, mockDpSpfSend, mockDpSpfRecv, mockDpSpfRpmh, mockDpSpfLink, nullptr };
    Tb376fcDpAudSpfSession prmFbSess;
    tb376fc_dp_audio_spf_init(&prmFbSess, &prmFbOps, 0x80070000U, TB376FC_DP_AUD_DMA_TOTAL_BYTES, 24U);
    REQUIRE(tb376fc_dp_audio_spf_start(&prmFbSess, 32U, 0U) == TB376FC_DP_OK);
    REQUIRE(prmFbSess.state == TB376FC_DP_AUD_SPF_STARTED && prmFbSess.prmUsedHwCoreFallback && prmFbSess.prmHwCore2Held);
    REQUIRE(tb376fc_dp_audio_spf_stop_and_close(&prmFbSess, 32U, 0U) == TB376FC_DP_OK);
    REQUIRE(!prmFbSess.prmUsedHwCoreFallback && !prmFbSess.prmCoreHeld && !prmFbSess.prmHwCore2Held);

    MockDpAdsp wrMfFailAdsp;
    wrMfFailAdsp.failOpcode = TB376FC_DP_AUD_DATA_CMD_WR_MEDIA_FMT;
    Tb376fcDpAudSpfOps wrMfFailOps = { &wrMfFailAdsp, mockDpSpfReady, mockDpSpfSend, mockDpSpfRecv, mockDpSpfRpmh, mockDpSpfLink, nullptr };
    Tb376fcDpAudSpfSession wrMfFailSess;
    tb376fc_dp_audio_spf_init(&wrMfFailSess, &wrMfFailOps, 0x80070000U, TB376FC_DP_AUD_DMA_TOTAL_BYTES, 24U);
    REQUIRE(tb376fc_dp_audio_spf_start(&wrMfFailSess, 32U, 0U) == TB376FC_DP_OK);
    REQUIRE(wrMfFailSess.state == TB376FC_DP_AUD_SPF_STARTED && wrMfFailSess.lastRxStatus == 5U);
    REQUIRE(tb376fc_dp_audio_spf_stop_and_close(&wrMfFailSess, 32U, 0U) == TB376FC_DP_OK);

    // 7. Restart / post-S2Idle inflight reconciliation: if GRAPH_CLOSE discards in-flight WR_BUFFER_V2
    //    packets without emitting WR_DONE_V2, stop_and_close() reconciles completedBuffers == submittedBuffers
    //    so a subsequent spf_start() + prime_silent() submits a full cushion instead of deadlocking at 0.
    {
        MockDpAdsp restartAdsp;
        Tb376fcDpAudSpfOps restartOps = {
            &restartAdsp, mockDpSpfReady, mockDpSpfSend, mockDpSpfRecv, mockDpSpfRpmh, mockDpSpfLink, nullptr
        };
        Tb376fcDpAudSpfSession rSess;
        tb376fc_dp_audio_spf_init(&rSess, &restartOps, 0x80070000U, TB376FC_DP_AUD_DMA_TOTAL_BYTES, 24U);
        REQUIRE(tb376fc_dp_audio_spf_start(&rSess, 32U, 0U) == TB376FC_DP_OK);
        restartAdsp.dropWrDone = true;
        uint32_t rNextSlot = 0U;
        uint32_t rPre1 = 0U;
        REQUIRE(tb376fc_dp_audio_spf_prime_silent(
                    &rSess, simDma.data(), TB376FC_DP_AUD_DMA_SLOTS, TB376FC_DP_AUD_DMA_SLOT_STRIDE,
                    TB376FC_DP_AUD_PERIOD_BYTES, TB376FC_DP_AUD_TARGET_IN_FLIGHT, &rNextSlot,
                    nullptr, nullptr, &rPre1) == TB376FC_DP_OK);
        REQUIRE(rPre1 == TB376FC_DP_AUD_TARGET_IN_FLIGHT);
        REQUIRE(rSess.submittedBuffers == TB376FC_DP_AUD_TARGET_IN_FLIGHT && rSess.completedBuffers == 0U);
        REQUIRE(tb376fc_dp_audio_spf_stop_and_close(&rSess, 32U, 0U) == TB376FC_DP_OK);
        REQUIRE(rSess.state == TB376FC_DP_AUD_SPF_IDLE);
        REQUIRE(rSess.completedBuffers == rSess.submittedBuffers);

        restartAdsp.dropWrDone = false;
        REQUIRE(tb376fc_dp_audio_spf_start(&rSess, 32U, 0U) == TB376FC_DP_OK);
        uint32_t rPre2 = 0U;
        REQUIRE(tb376fc_dp_audio_spf_prime_silent(
                    &rSess, simDma.data(), TB376FC_DP_AUD_DMA_SLOTS, TB376FC_DP_AUD_DMA_SLOT_STRIDE,
                    TB376FC_DP_AUD_PERIOD_BYTES, TB376FC_DP_AUD_TARGET_IN_FLIGHT, &rNextSlot,
                    nullptr, nullptr, &rPre2) == TB376FC_DP_OK);
        REQUIRE(rPre2 == TB376FC_DP_AUD_TARGET_IN_FLIGHT);
        uint32_t rDone = 0U;
        REQUIRE(tb376fc_dp_audio_spf_poll_done(&rSess, &rDone) == TB376FC_DP_OK);
        REQUIRE(rDone == TB376FC_DP_AUD_TARGET_IN_FLIGHT);
        REQUIRE(rSess.completedBuffers == rSess.submittedBuffers);
        REQUIRE(tb376fc_dp_audio_spf_stop_and_close(&rSess, 32U, 0U) == TB376FC_DP_OK);
    }

    std::printf("  [PASS] Suite 11: ADSP SPF DP graph (0x2005/0x434d), 36-bit DMA, split SET_CFG, PRM fallback & OTGR\n");
}

// ============================================================================
// Suite 12: Display/DP/DP-Audio Deep-Audit Regression Tests
//   - CB2 rollback on DPU configure/flip failure (no stale unwired PTEs)
//   - prevShownSlot eviction protection across unlatched swap/timeout
//   - trainSingleRateLanes() AUX failure tears down MAINLINK/clocks/PLL
//   - spf_start() reconciles over-completed WR_DONE_V2 counter drift
//   - dpAudRunCmdSync() skips stale mismatched-token GPR responses
// ============================================================================
void testSuite12DisplayDpAuditFixes() {
    // 1. CB2 slot rollback on DPU flip failure
    {
        struct FailDpuCtx {
            AuditHw *hw;
            bool failDpuWrite;
        };
        AuditHw hw;
        FailDpuCtx fctx = { &hw, true };
        auto failWr32 = [](void *raw, uint64_t pa, uint32_t val) -> int {
            auto *c = static_cast<FailDpuCtx *>(raw);
            if (c->failDpuWrite && pa >= TB376FC_DP_DPU_DMA0_PA && pa < TB376FC_DP_DPU_DMA0_PA + 0x1000ULL) {
                return -5;
            }
            return auditWr32(c->hw, pa, val);
        };
        auto passRd32 = [](void *raw, uint64_t pa, uint32_t *outVal) -> int {
            return auditRd32(static_cast<FailDpuCtx *>(raw)->hw, pa, outVal);
        };
        auto passUdelay = [](void *raw, uint32_t us) {
            auditUdelay(static_cast<FailDpuCtx *>(raw)->hw, us);
        };
        Tb376fcDpMmioOps mmio = { &fctx, passRd32, failWr32, nullptr, passUdelay };
        Tb376fcDpExtCb2Ops cb2 = { &hw, auditCb2Map };

        Tb376fcDpEdidInfo edid;
        REQUIRE(tb376fc_dp_edid_parse(hw.edidRom.data(), hw.edidRom.size(), &edid) == TB376FC_DP_OK);
        uint8_t uuid[16];
        tb376fc_dp_build_ext_uuid(&edid, UINT64_C(0x376fc000000012a), uuid);

        Tb376fcDpExtDisplayState st;
        tb376fc_dp_ext_disp_init(&st);
        REQUIRE(tb376fc_dp_ext_disp_connect(&st, &edid, &edid.modes[0], nullptr, uuid) == TB376FC_DP_OK);

        constexpr uint32_t kStride = 1920U * 4U;
        constexpr uint64_t kAlloc  = static_cast<uint64_t>(kStride) * 1080ULL;
        constexpr uint32_t kPages  = static_cast<uint32_t>((kAlloc + 4095ULL) / 4096ULL);
        std::vector<uint64_t> pg(kPages);
        for (uint32_t i = 0U; i < kPages; ++i) {
            pg[i] = UINT64_C(0x881000000) + static_cast<uint64_t>(i) * 4096ULL;
        }
        Tb376fcDpExtSwapReq req = {};
        req.surfaceKey  = UINT64_C(0xfffffff020001000);
        req.width       = 1920U;
        req.height      = 1080U;
        req.strideBytes = kStride;
        req.format      = TB376FC_DP_EXT_FMT_BGRA8888;
        req.allocBytes  = kAlloc;
        req.memLength   = static_cast<uint64_t>(kPages) * 4096ULL;
        req.pages       = pg.data();
        req.pageCount   = kPages;

        // First submit fails in DPU configure -> MUST unmap slot 0 & clear st.slots[0]!
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &req, &mmio, &cb2, nullptr) != TB376FC_DP_OK);
        REQUIRE(hw.cb2MapCalls == 1U && hw.cb2UnmapCalls == 1U);
        REQUIRE(!hw.cb2Slots[0].mapped && st.slots[0].surfaceKey == 0ULL && st.slots[0].pageCount == 0U);
        REQUIRE(st.cb2Maps == 0U && st.cb2Unmaps == 1U && st.shownSlot == -1);

        // Retry after DPU recovers -> must NOT false-hit stale cache; must re-map slot 0 cleanly!
        fctx.failDpuWrite = false;
        uint64_t flipIova = 0ULL;
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &req, &mmio, &cb2, &flipIova) == TB376FC_DP_OK);
        REQUIRE(hw.cb2MapCalls == 2U && hw.cb2Slots[0].mapped);
        REQUIRE(st.shownSlot == 0 && st.slots[0].surfaceKey == req.surfaceKey && flipIova == TB376FC_DP_CB2_EXT_IOVA_BASE);
        REQUIRE(tb376fc_dp_ext_disp_disconnect(&st, &mmio, &cb2) == TB376FC_DP_OK);
    }

    // 2. prevShownSlot protects live-scanning slot from eviction until VSYNC latch
    {
        AuditHw hw;
        Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpExtCb2Ops cb2 = { &hw, auditCb2Map };
        Tb376fcDpEdidInfo edid;
        REQUIRE(tb376fc_dp_edid_parse(hw.edidRom.data(), hw.edidRom.size(), &edid) == TB376FC_DP_OK);
        uint8_t uuid[16];
        tb376fc_dp_build_ext_uuid(&edid, UINT64_C(0x376fc000000012b), uuid);

        Tb376fcDpExtDisplayState st;
        tb376fc_dp_ext_disp_init(&st);
        REQUIRE(st.prevShownSlot == -1);
        REQUIRE(tb376fc_dp_ext_disp_connect(&st, &edid, &edid.modes[0], nullptr, uuid) == TB376FC_DP_OK);

        constexpr uint32_t kStride = 1920U * 4U;
        constexpr uint64_t kAlloc  = static_cast<uint64_t>(kStride) * 1080ULL;
        constexpr uint32_t kPages  = static_cast<uint32_t>((kAlloc + 4095ULL) / 4096ULL);
        std::vector<uint64_t> pages[6];
        for (int i = 0; i < 6; ++i) {
            pages[i].resize(kPages);
            const uint64_t basePa = UINT64_C(0x890000000) + static_cast<uint64_t>(i) * UINT64_C(0x01000000);
            for (uint32_t p = 0U; p < kPages; ++p) pages[i][p] = basePa + static_cast<uint64_t>(p) * 4096ULL;
        }
        auto mk = [&](int i) -> Tb376fcDpExtSwapReq {
            Tb376fcDpExtSwapReq r = {};
            r.surfaceKey  = UINT64_C(0xfffffff030000000) + static_cast<uint64_t>(i) * 0x1000ULL;
            r.width       = 1920U;
            r.height      = 1080U;
            r.strideBytes = kStride;
            r.format      = TB376FC_DP_EXT_FMT_BGRA8888;
            r.allocBytes  = kAlloc;
            r.memLength   = static_cast<uint64_t>(kPages) * 4096ULL;
            r.pages       = pages[i].data();
            r.pageCount   = kPages;
            return r;
        };

        // S0 latches cleanly (slot 0 scanning out)
        auto r0 = mk(0);
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &r0, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
        tb376fc_dp_ext_disp_mark_latched(&st);
        REQUIRE(st.shownSlot == 0 && st.prevShownSlot == -1);

        // S1, S2, S3 submitted without VSYNC latch confirmation -> slot 0 stays pinned as prevShownSlot!
        for (int i = 1; i <= 3; ++i) {
            auto ri = mk(i);
            REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &ri, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
            REQUIRE(st.prevShownSlot == 0 && st.shownSlot == i);
        }

        // S4 arrives while slot 0 is oldest LRU (seq 1) BUT still pinned as prevShownSlot!
        // Must evict slot 1 (seq 2), NOT slot 0!
        auto r4 = mk(4);
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &r4, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
        REQUIRE(st.shownSlot == 1 && st.prevShownSlot == 0);
        REQUIRE(st.slots[0].surfaceKey == r0.surfaceKey);

        // Once VSYNC latch is confirmed, prevShownSlot clears and S5 can cleanly evict slot 0!
        tb376fc_dp_ext_disp_mark_latched(&st);
        REQUIRE(st.prevShownSlot == -1);
        auto r5 = mk(5);
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &r5, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
        REQUIRE(st.shownSlot == 0 && st.slots[0].surfaceKey == r5.surfaceKey);
        REQUIRE(tb376fc_dp_ext_disp_disconnect(&st, &mmio, &cb2) == TB376FC_DP_OK);
    }

    // 3. trainSingleRateLanes() AUX failure calls cleanupFailedAttempt()
    {
        struct AuxDropHw {
            AuditHw hw;
            uint32_t auxGoCount = 0U;
        };
        AuxDropHw dhw;
        auto dropRd32 = [](void *raw, uint64_t pa, uint32_t *outVal) -> int {
            return auditRd32(&static_cast<AuxDropHw *>(raw)->hw, pa, outVal);
        };
        auto dropWr32 = [](void *raw, uint64_t pa, uint32_t val) -> int {
            auto *c = static_cast<AuxDropHw *>(raw);
            if (pa == TB376FC_DP_AUX_PA + TB376FC_DP_AUX_TRANS_CTRL && (val & TB376FC_DP_AUX_TRANS_GO) != 0U) {
                c->auxGoCount += 1U;
                if (c->auxGoCount >= 4U) {
                    c->hw.failAux = true; // Drop AUX mid-CR training after PLL/clocks/MAINLINK are live!
                }
            }
            return auditWr32(&c->hw, pa, val);
        };
        auto dropUdelay = [](void *raw, uint32_t us) {
            auditUdelay(&static_cast<AuxDropHw *>(raw)->hw, us);
        };
        Tb376fcDpMmioOps mmio = { &dhw, dropRd32, dropWr32, nullptr, dropUdelay };

        Tb376fcDpPll4nmConfig pllCfg = {};
        Tb376fcDpLinkTrainResult res = {};
        const int trc = tb376fc_dp_link_train_with_dpcd(&mmio, dhw.hw.dpcd, 2U, &pllCfg, &res);
        REQUIRE(trc != TB376FC_DP_OK);
        // Hardware MUST be torn down on AUX error: MAINLINK_CTRL[0]=0, STATE_CTRL=0, LINK_CBCR[0]=0, PLL_PD=0!
        REQUIRE((dhw.hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_MAINLINK_CTRL] & UINT32_C(0x3)) == 0U);
        REQUIRE(dhw.hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == 0U);
        REQUIRE((dhw.hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_LINK_CBCR_OFF] & UINT32_C(0x1)) == 0U);
    }

    // 4. Over-completion reconciliation & stale-token rejection in dpAudRunCmdSync()
    {
        MockDpAdsp adsp;
        Tb376fcDpAudSpfOps ops = {
            &adsp, mockDpSpfReady, mockDpSpfSend, mockDpSpfRecv, mockDpSpfRpmh, mockDpSpfLink, nullptr
        };
        Tb376fcDpAudSpfSession sess;
        tb376fc_dp_audio_spf_init(&sess, &ops, 0x80070000U, TB376FC_DP_AUD_DMA_TOTAL_BYTES, 24U);

        // Pre-seed a stale mismatched-token PRM error response (token=0x1111, status=9) before spf_start()
        const uint32_t stalePrm[2] = { TB376FC_DP_AUD_PRM_RSC_LPASS_CORE, 9U };
        adsp.pushRsp(TB376FC_DP_AUD_GPR_PORT_CLIENT, TB376FC_DP_AUD_GPR_PORT_PRM,
                     0x1111U, TB376FC_DP_AUD_PRM_RSP_REQ_HW_RSC, stalePrm, 2U);
        // Also simulate over-completion drift (completedBuffers > submittedBuffers) prior to start
        sess.submittedBuffers = 10U;
        sess.completedBuffers = 14U;

        // spf_start() MUST ignore the stale token=0x1111 error, succeed cleanly, and reconcile completed == submitted!
        REQUIRE(tb376fc_dp_audio_spf_start(&sess, 32U, 0U) == TB376FC_DP_OK);
        REQUIRE(sess.state == TB376FC_DP_AUD_SPF_STARTED);
        REQUIRE(!sess.prmUsedHwCoreFallback);
        REQUIRE(sess.completedBuffers == sess.submittedBuffers);

        std::vector<uint8_t> simDma(TB376FC_DP_AUD_DMA_TOTAL_BYTES, 0U);
        uint32_t nextSlot = 0U, preSub = 0U;
        REQUIRE(tb376fc_dp_audio_spf_prime_silent(
                    &sess, simDma.data(), TB376FC_DP_AUD_DMA_SLOTS, TB376FC_DP_AUD_DMA_SLOT_STRIDE,
                    TB376FC_DP_AUD_PERIOD_BYTES, TB376FC_DP_AUD_TARGET_IN_FLIGHT, &nextSlot,
                    nullptr, nullptr, &preSub) == TB376FC_DP_OK);
        REQUIRE(preSub == TB376FC_DP_AUD_TARGET_IN_FLIGHT);
        REQUIRE(sess.submittedBuffers - sess.completedBuffers == TB376FC_DP_AUD_TARGET_IN_FLIGHT);
        REQUIRE(tb376fc_dp_audio_spf_stop_and_close(&sess, 32U, 0U) == TB376FC_DP_OK);
    }

    std::printf("  [PASS] Suite 12: Display/DP/DP-Audio audit fixes (CB2 rollback, prevShownSlot, AUX cleanup, token/drift)\n");
}

// ============================================================================
// Suite 13: External DP Extended Desktop (Stage Manager / Non-Mirror Dual Display)
//   - Mode scoring monotonicity & link-bandwidth / CB2 scanout filtering
//   - Independent surface geometry, padded stride & dynamic pixel-format switching
//   - Mirror <-> Extended transitions & dual-LM <-> single-LM mode switching
//   - 4K@60 (CEA 594 MHz + CVT-RB2 533.25 MHz) MND/TU/CB2 invariants
//   - Repeated hotplug attach/swap/mode-switch/detach/re-attach teardown safety
//   - Test-only tb376fc-dp-sim=3 multi-mode EDID & FB0-vs-dispext0 composition proof
// ============================================================================
void testSuite13ExtendedDesktopAndRobustness() {
    auto mkMode = [](uint32_t tid, uint32_t w, uint32_t h, uint32_t hz, uint32_t pclk, bool pref) {
        Tb376fcDpTimingMode m = {};
        m.timingId    = tid;
        m.hActive     = w;
        m.hFrontPorch = 48U;
        m.hSyncWidth  = 32U;
        m.hBackPorch  = 80U;
        m.hTotal      = w + 160U;
        m.vActive     = h;
        m.vFrontPorch = 3U;
        m.vSyncWidth  = 5U;
        m.vBackPorch  = 33U;
        m.vTotal      = h + 41U;
        m.pixelClkKhz = pclk;
        m.refreshHz   = hz;
        m.hSyncPos    = true;
        m.vSyncPos    = true;
        m.preferred   = pref;
        return m;
    };

    // 1. Mode scoring monotonicity (preferred native DTD ALWAYS scores highest; NEVER inverted!)
    {
        const auto mPrefQhd = mkMode(100U, 2560U, 1440U, 60U, 241500U, true);
        const auto m4k60    = mkMode(101U, 3840U, 2160U, 60U, 594000U, false);
        const auto m4k30    = mkMode(102U, 3840U, 2160U, 30U, 297000U, false);
        const auto mQhd60   = mkMode(103U, 2560U, 1440U, 60U, 241500U, false);
        const auto m1080p   = mkMode(104U, 1920U, 1080U, 60U, 148500U, false);
        const auto m720p    = mkMode(105U, 1280U,  720U, 60U,  74250U, false);
        const auto m480p    = mkMode(106U,  640U,  480U, 60U,  25175U, false);

        const uint32_t sPref  = tb376fc_dp_ext_mode_score(&mPrefQhd, 0U);
        const uint32_t s4k60  = tb376fc_dp_ext_mode_score(&m4k60, 1U);
        const uint32_t s4k30  = tb376fc_dp_ext_mode_score(&m4k30, 2U);
        const uint32_t sQhd60 = tb376fc_dp_ext_mode_score(&mQhd60, 3U);
        const uint32_t s1080  = tb376fc_dp_ext_mode_score(&m1080p, 4U);
        const uint32_t s720   = tb376fc_dp_ext_mode_score(&m720p, 5U);
        const uint32_t s480   = tb376fc_dp_ext_mode_score(&m480p, 6U);

        REQUIRE(sPref > s4k60 && s4k60 > s4k30 && s4k30 > sQhd60 && sQhd60 > s1080 && s1080 > s720 && s720 > s480 && s480 > 0U);
        REQUIRE(tb376fc_dp_ext_mode_score(nullptr, 0U) == 1U);
    }

    // 2. Scanout capability & link-bandwidth filtering for TimingElements + select_best_mode
    {
        const auto mC4k  = mkMode(100U, 4096U, 2160U, 60U, 594000U, true);  // 33.75 MiB > 32 MiB CB2 -> reject!
        const auto m5k   = mkMode(101U, 5120U, 2880U, 60U, 885000U, false); // 56.25 MiB > 32 MiB CB2 -> reject!
        const auto mOdd  = mkMode(102U, 3841U, 2160U, 60U, 594000U, false); // odd dual-LM width -> reject!
        const auto m4k   = mkMode(103U, 3840U, 2160U, 60U, 594000U, false); // 31.64 MiB <= 32 MiB -> OK on 4L HBR3!
        const auto mDqhd = mkMode(104U, 5120U, 1440U, 60U, 483000U, false); // 28.13 MiB <= 32 MiB -> OK on 4L HBR2+!
        const auto mQhd  = mkMode(105U, 2560U, 1440U, 60U, 241500U, false); // 14.06 MiB -> OK on 2L HBR2!
        const auto mFhd  = mkMode(106U, 1920U, 1080U, 60U, 148500U, false); // 7.91 MiB -> OK on 2L HBR!

        REQUIRE(!tb376fc_dp_mode_is_scanout_capable(&mC4k, 5120U));
        REQUIRE(!tb376fc_dp_mode_is_scanout_capable(&m5k, 5120U));
        REQUIRE(!tb376fc_dp_mode_is_scanout_capable(&mOdd, 5120U));
        REQUIRE(tb376fc_dp_mode_is_scanout_capable(&m4k, 5120U));
        REQUIRE(tb376fc_dp_mode_is_scanout_capable(&mDqhd, 5120U));
        REQUIRE(tb376fc_dp_mode_is_scanout_capable(&mQhd, 5120U));

        Tb376fcDpEdidInfo edid = {};
        edid.valid     = true;
        edid.widthCm   = 60U;
        edid.heightCm  = 34U;
        edid.modeCount = 7U;
        edid.modes[0]  = mC4k;
        edid.modes[1]  = m5k;
        edid.modes[2]  = mOdd;
        edid.modes[3]  = m4k;
        edid.modes[4]  = mDqhd;
        edid.modes[5]  = mQhd;
        edid.modes[6]  = mFhd;

        // On 4-lane HBR3: select_best_mode skips unmappable preferred 4096x2160 and selects 3840x2160@60!
        Tb376fcDpTimingMode chosen = {};
        REQUIRE(tb376fc_dp_select_best_mode(&edid, TB376FC_DP_RATE_HBR3_KHZ, 4U, 5120U, &chosen) == TB376FC_DP_OK);
        REQUIRE(chosen.hActive == 3840U && chosen.vActive == 2160U && chosen.refreshHz == 60U);

        // On 2-lane HBR2 (max 360 MHz @ 8 bpc): filter drops 4K60 & DQHD, keeps QHD & FHD, promotes QHD to preferred!
        Tb376fcDpTimingMode pub[TB376FC_DP_MAX_MODES] = {};
        uint32_t natW = 0U, natH = 0U;
        const uint32_t cnt2l = tb376fc_dp_ext_filter_publishable_modes(
            &edid, TB376FC_DP_RATE_HBR2_KHZ, 2U, true, pub, TB376FC_DP_MAX_MODES, &natW, &natH);
        REQUIRE(cnt2l == 2U && natW == 2560U && natH == 1440U);
        REQUIRE(pub[0].hActive == 2560U && pub[0].preferred);
        REQUIRE(pub[1].hActive == 1920U && !pub[1].preferred);

        // On 4-lane HBR3: all 4 scanout-capable modes survive (4K60, DQHD, QHD, FHD), 4K60 promoted to preferred!
        const uint32_t cnt4l = tb376fc_dp_ext_filter_publishable_modes(
            &edid, TB376FC_DP_RATE_HBR3_KHZ, 4U, true, pub, TB376FC_DP_MAX_MODES, &natW, &natH);
        REQUIRE(cnt4l == 4U && natW == 3840U && natH == 2160U);
        REQUIRE(pub[0].hActive == 3840U && pub[0].preferred);
    }

    // 3. Independent pixel formats (BGRA/&BGA/BGRX/RGBA/&RGA/RGBX), padded stride, & dynamic SSPP reprogram
    {
        uint32_t sf = 0U, up = 0U;
        REQUIRE(tb376fc_dp_dpu_format_regs(TB376FC_DP_EXT_FMT_BGRA8888, &sf, &up) && sf == UINT32_C(0x000237ff) && up == UINT32_C(0x03020001));
        REQUIRE(tb376fc_dp_dpu_format_regs(TB376FC_DP_EXT_FMT_BGRX_LIN, &sf, &up) && sf == UINT32_C(0x000236ff) && up == UINT32_C(0x03020001));
        REQUIRE(tb376fc_dp_dpu_format_regs(TB376FC_DP_EXT_FMT_RGBA8888, &sf, &up) && sf == UINT32_C(0x000237ff) && up == UINT32_C(0x03010002));
        REQUIRE(tb376fc_dp_dpu_format_regs(TB376FC_DP_EXT_FMT_RGBA_SHIM, &sf, &up) && sf == UINT32_C(0x000237ff) && up == UINT32_C(0x03010002));
        REQUIRE(tb376fc_dp_dpu_format_regs(TB376FC_DP_EXT_FMT_RGBX8888, &sf, &up) && sf == UINT32_C(0x000236ff) && up == UINT32_C(0x03010002));
        REQUIRE(!tb376fc_dp_dpu_format_regs(UINT32_C(0x52476841), &sf, &up)); // 'RGhA' rejected!

        AuditHw hw;
        Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpExtCb2Ops cb2 = { &hw, auditCb2Map };
        Tb376fcDpEdidInfo edid = {};
        Tb376fcDpTimingMode qhd = {};
        Tb376fcDpDpuTopology topo = {};
        tb376fc_dp_fill_sim_ext_desktop_edid(&edid, &qhd, &topo);
        REQUIRE(edid.valid && edid.rawByteCount == 256U && edid.modeCount == 4U);
        REQUIRE(qhd.hActive == 2560U && qhd.vActive == 1440U && qhd.preferred);

        Tb376fcDpExtDisplayState st = {};
        tb376fc_dp_ext_disp_init(&st);
        uint8_t uuid[16] = {};
        tb376fc_dp_build_ext_uuid(&edid, UINT64_C(0x376fc000000013a), uuid);
        REQUIRE(tb376fc_dp_ext_disp_connect(&st, &edid, &qhd, &topo, uuid) == TB376FC_DP_OK);

        // Padded 256-byte-aligned stride: 2560*4 = 10240 -> test 10496 B/row!
        constexpr uint32_t kPadStride = 10496U;
        constexpr uint64_t kPadAlloc  = static_cast<uint64_t>(kPadStride) * 1440ULL;
        constexpr uint32_t kPadPages  = static_cast<uint32_t>((kPadAlloc + 4095ULL) / 4096ULL);
        std::vector<uint64_t> pgA(kPadPages), pgB(kPadPages);
        for (uint32_t i = 0U; i < kPadPages; ++i) {
            pgA[i] = UINT64_C(0x880000000) + static_cast<uint64_t>(i) * 4096ULL;
            pgB[i] = UINT64_C(0x884000000) + static_cast<uint64_t>(i) * 4096ULL;
        }

        // Flip 1: Pillarboxed Mirror Mode BGRA (2304x1440 at dstX=128)
        Tb376fcDpExtSwapReq rMirror = {};
        rMirror.surfaceKey = UINT64_C(0x13001); rMirror.width = 2304U; rMirror.height = 1440U;
        rMirror.strideBytes = 2304U * 4U; rMirror.format = TB376FC_DP_EXT_FMT_BGRA8888;
        rMirror.allocBytes = static_cast<uint64_t>(rMirror.strideBytes) * 1440ULL;
        const uint32_t mirPages = static_cast<uint32_t>((rMirror.allocBytes + 4095ULL) / 4096ULL);
        rMirror.memLength = static_cast<uint64_t>(mirPages) * 4096ULL;
        rMirror.pages = pgA.data(); rMirror.pageCount = mirPages;
        rMirror.srcW = 2304U; rMirror.srcH = 1440U;
        rMirror.dstX = 128U; rMirror.dstY = 0U; rMirror.dstW = 2304U; rMirror.dstH = 1440U;
        REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &rMirror));
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rMirror, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
        REQUIRE(st.activeFormat == TB376FC_DP_EXT_FMT_BGRA8888);
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC_FORMAT] == UINT32_C(0x000237ff));
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC_UNPACK_PAT] == UINT32_C(0x03020001));
        REQUIRE(hw.regs[TB376FC_DP_DPU_MERGE3D1_PA + TB376FC_DP_MERGE3D_MODE] == 0U);
        tb376fc_dp_ext_disp_mark_latched(&st);

        // Flip 2: Transition Mirror -> Full-Canvas Extended Desktop RGBA with padded stride 10496!
        Tb376fcDpExtSwapReq rExtRgba = {};
        rExtRgba.surfaceKey = UINT64_C(0x13002); rExtRgba.width = 2560U; rExtRgba.height = 1440U;
        rExtRgba.strideBytes = kPadStride; rExtRgba.format = TB376FC_DP_EXT_FMT_RGBA8888;
        rExtRgba.allocBytes = kPadAlloc; rExtRgba.memLength = static_cast<uint64_t>(kPadPages) * 4096ULL;
        rExtRgba.pages = pgB.data(); rExtRgba.pageCount = kPadPages;
        rExtRgba.srcW = 2560U; rExtRgba.srcH = 1440U;
        rExtRgba.dstX = 0U; rExtRgba.dstY = 0U; rExtRgba.dstW = 2560U; rExtRgba.dstH = 1440U;
        REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &rExtRgba));
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rExtRgba, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
        REQUIRE(st.activeFormat == TB376FC_DP_EXT_FMT_RGBA8888);
        REQUIRE(st.activeDstX == 0U && st.activeDstW == 2560U && st.activeDstH == 1440U);
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC_YSTRIDE0] == kPadStride);
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC_UNPACK_PAT] == UINT32_C(0x03010002));
        tb376fc_dp_ext_disp_mark_latched(&st);

        // Flip 3: Steady-state RGBA flip MUST NOT rewrite SRC_FORMAT/SRC_UNPACK_PAT redundantly!
        hw.trace.clear();
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rExtRgba, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
        for (const auto &kv : hw.trace) {
            REQUIRE(kv.first != TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC_FORMAT);
            REQUIRE(kv.first != TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC_UNPACK_PAT);
        }
        tb376fc_dp_ext_disp_mark_latched(&st);

        // Flip 4: Switch format to RGBX8888 (ALPHA_EN=0) -> MUST reprogram SRC_FORMAT=0x000236ff!
        Tb376fcDpExtSwapReq rRgbx = rExtRgba;
        rRgbx.format = TB376FC_DP_EXT_FMT_RGBX8888;
        REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &rRgbx));
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rRgbx, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
        REQUIRE(st.activeFormat == TB376FC_DP_EXT_FMT_RGBX8888);
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC_FORMAT] == UINT32_C(0x000236ff));
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC_UNPACK_PAT] == UINT32_C(0x03010002));
        tb376fc_dp_ext_disp_mark_latched(&st);

        // 4. Mode switch Single-LM (2560x1440) -> Dual-LM 4K60 (3840x2160) -> Single-LM (1920x1080)!
        const Tb376fcDpDpuTopology prevQhdTopo = st.dpuTopo;
        const uint32_t tid4k  = edid.modes[2].timingId; // 3840x2160@60 (VIC 97)
        const uint32_t tidFhd = edid.modes[1].timingId; // 1920x1080@60 (DTD 1)
        REQUIRE(edid.modes[2].hActive == 3840U && edid.modes[2].vActive == 2160U);
        REQUIRE(edid.modes[1].hActive == 1920U && edid.modes[1].vActive == 1080U);

        // Prepare mode switch quiesces DPU + drains >=25ms BEFORE unmapping old CB2 slots!
        hw.totalDelayUs = 0U;
        hw.delayAtFirstUnmap = 0U;
        hw.sawQuiesceBeforeUnmap = false;
        REQUIRE(tb376fc_dp_ext_disp_prepare_mode_switch(&st, &prevQhdTopo, &mmio, &cb2) == TB376FC_DP_OK);
        REQUIRE(hw.sawQuiesceBeforeUnmap && hw.delayAtFirstUnmap >= 25000U);
        REQUIRE(!st.dpuConfigured && st.shownSlot == -1 && st.prevShownSlot == -1 && st.activeFormat == 0U);
        REQUIRE(st.cb2Maps == st.cb2Unmaps); // All old-mode CB2 slots cleanly unmapped!

        REQUIRE(tb376fc_dp_ext_disp_set_digital_out_mode(&st, &edid, TB376FC_DP_EXT_COLOR_ID, tid4k) == TB376FC_DP_OK);
        REQUIRE(st.width == 3840U && st.height == 2160U && st.dpuTopo.dualLm && st.dpuTopo.lmWidth == 1920U);

        // Submit 4K60 dual-LM RGBA frame -> BOTH DMA_0 and DMA_1 get RGBA unpack pattern + MERGE_3D_1 enabled!
        constexpr uint32_t k4kStride = 3840U * 4U;
        constexpr uint64_t k4kAlloc  = static_cast<uint64_t>(k4kStride) * 2160ULL;
        constexpr uint32_t k4kPages  = static_cast<uint32_t>((k4kAlloc + 4095ULL) / 4096ULL);
        std::vector<uint64_t> pg4k(k4kPages);
        for (uint32_t i = 0U; i < k4kPages; ++i) {
            pg4k[i] = UINT64_C(0x890000000) + static_cast<uint64_t>(i) * 4096ULL;
        }
        Tb376fcDpExtSwapReq r4k = {};
        r4k.surfaceKey = UINT64_C(0x13040); r4k.width = 3840U; r4k.height = 2160U;
        r4k.strideBytes = k4kStride; r4k.format = TB376FC_DP_EXT_FMT_RGBA8888;
        r4k.allocBytes = k4kAlloc; r4k.memLength = static_cast<uint64_t>(k4kPages) * 4096ULL;
        r4k.pages = pg4k.data(); r4k.pageCount = k4kPages;
        r4k.srcW = 3840U; r4k.srcH = 2160U; r4k.dstW = 3840U; r4k.dstH = 2160U;
        REQUIRE(tb376fc_dp_ext_disp_validate_swap(&st, &r4k));
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &r4k, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_SRC_UNPACK_PAT] == UINT32_C(0x03010002));
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA1_PA + TB376FC_DP_SSPP_SRC_UNPACK_PAT] == UINT32_C(0x03010002));
        REQUIRE(hw.regs[TB376FC_DP_DPU_MERGE3D1_PA + TB376FC_DP_MERGE3D_MODE] == TB376FC_DP_MERGE3D_MODE_H_ROW);
        tb376fc_dp_ext_disp_mark_latched(&st);

        // Switch Dual-LM 4K60 -> Single-LM 1080p60: MERGE_3D_1 MUST be cleared to 0 & DMA_1 inactive!
        const Tb376fcDpDpuTopology prev4kTopo = st.dpuTopo;
        REQUIRE(tb376fc_dp_ext_disp_prepare_mode_switch(&st, &prev4kTopo, &mmio, &cb2) == TB376FC_DP_OK);
        REQUIRE(st.cb2Maps == st.cb2Unmaps);
        REQUIRE(tb376fc_dp_ext_disp_set_digital_out_mode(&st, &edid, TB376FC_DP_EXT_COLOR_ID, tidFhd) == TB376FC_DP_OK);
        REQUIRE(st.width == 1920U && st.height == 1080U && !st.dpuTopo.dualLm);

        Tb376fcDpExtSwapReq rFhd = {};
        rFhd.surfaceKey = UINT64_C(0x13010); rFhd.width = 1920U; rFhd.height = 1080U;
        rFhd.strideBytes = 1920U * 4U; rFhd.format = TB376FC_DP_EXT_FMT_BGRA8888;
        rFhd.allocBytes = static_cast<uint64_t>(rFhd.strideBytes) * 1080ULL;
        const uint32_t fhdPages = static_cast<uint32_t>((rFhd.allocBytes + 4095ULL) / 4096ULL);
        rFhd.memLength = static_cast<uint64_t>(fhdPages) * 4096ULL;
        rFhd.pages = pgA.data(); rFhd.pageCount = fhdPages;
        REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rFhd, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
        REQUIRE(hw.regs[TB376FC_DP_DPU_MERGE3D1_PA + TB376FC_DP_MERGE3D_MODE] == 0U);
        REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_LAYER_ACTIVE] == TB376FC_DP_CTL_LM2_ACTIVE_BIT);
        REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE] == TB376FC_DP_CTL_FETCH_DMA0_BIT);

        REQUIRE(tb376fc_dp_ext_disp_disconnect(&st, &mmio, &cb2) == TB376FC_DP_OK);
        REQUIRE(st.cb2Maps == st.cb2Unmaps);
        for (const auto &kv : hw.trace) {
            REQUIRE(!tb376fc_dp_is_forbidden_pa(kv.first, 4ULL, true));
        }
    }

    // 5. 4K@60 (CEA 594 MHz + CVT-RB2 533.25 MHz) MND (2*M <= N) & TU non-underflow invariants
    {
        Tb376fcDpPll4nmConfig pllHbr3 = {};
        REQUIRE(tb376fc_dp_pll_4nm_calc(TB376FC_DP_RATE_HBR3_KHZ, &pllHbr3) == TB376FC_DP_OK);
        const uint32_t pclkTargets[2] = { 594000U, 533250U };
        for (uint32_t pclk : pclkTargets) {
            // Widebus streams 2 pixels/clk -> pixel clock RCG2 runs at pclk / 2!
            Tb376fcDpPixelMnd mnd = {};
            REQUIRE(tb376fc_dp_pixel_mnd_calc(pllHbr3.vcoDivClkKhz, pclk / 2U, &mnd) == TB376FC_DP_OK);
            REQUIRE(mnd.n == 0U || (static_cast<uint32_t>(mnd.m) * 2U <= static_cast<uint32_t>(mnd.n)));
            const uint32_t errKhz = (mnd.actualClkKhz > (pclk / 2U))
                ? (mnd.actualClkKhz - (pclk / 2U)) : ((pclk / 2U) - mnd.actualClkKhz);
            REQUIRE(errKhz <= 250U);

            const auto mode4k = mkMode(200U, 3840U, 2160U, 60U, pclk, true);
            REQUIRE(tb376fc_dp_mode_fits_link(&mode4k, TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U));
            REQUIRE(!tb376fc_dp_mode_fits_link(&mode4k, TB376FC_DP_RATE_HBR2_KHZ, 2U, 8U));
            Tb376fcDpTuConfig tu = {};
            REQUIRE(tb376fc_dp_calc_tu(&mode4k, TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U, &tu) == TB376FC_DP_OK);
            REQUIRE(tu.tuSize >= 32U && tu.tuSize <= 64U);
            REQUIRE(tu.validBoundary >= 1U && tu.validBoundary <= tu.tuSize);
            REQUIRE(tu.delayStart >= 1U && tu.delayStart < 1024U);
        }
    }

    // 6. Repeated hotplug stress cycle (4 full cycles: 1080p -> 4K60 -> 1440p -> 4K60) with 0 CB2 leaks
    {
        AuditHw hw;
        Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpExtCb2Ops cb2 = { &hw, auditCb2Map };
        Tb376fcDpEdidInfo edid = {};
        tb376fc_dp_fill_sim_ext_desktop_edid(&edid, nullptr, nullptr);
        const Tb376fcDpTimingMode cycleModes[4] = {
            edid.modes[1], // 1920x1080@60
            edid.modes[2], // 3840x2160@60
            edid.modes[0], // 2560x1440@60
            edid.modes[2]  // 3840x2160@60
        };
        Tb376fcDpExtDisplayState st = {};
        tb376fc_dp_ext_disp_init(&st);
        std::vector<uint64_t> pg(8100U);
        for (uint32_t i = 0U; i < 8100U; ++i) {
            pg[i] = UINT64_C(0x880000000) + static_cast<uint64_t>(i) * 4096ULL;
        }
        for (uint32_t c = 0U; c < 4U; ++c) {
            uint8_t uuid[16] = {};
            tb376fc_dp_build_ext_uuid(&edid, UINT64_C(0x376fc0000000200) + c, uuid);
            REQUIRE(tb376fc_dp_ext_disp_connect(&st, &edid, &cycleModes[c], nullptr, uuid) == TB376FC_DP_OK);
            REQUIRE(st.hotplugConnects == c + 1U);
            const uint32_t stride = cycleModes[c].hActive * 4U;
            const uint64_t alloc  = static_cast<uint64_t>(stride) * static_cast<uint64_t>(cycleModes[c].vActive);
            const uint32_t pcnt   = static_cast<uint32_t>((alloc + 4095ULL) / 4096ULL);
            for (uint32_t f = 0U; f < 3U; ++f) {
                Tb376fcDpExtSwapReq rq = {};
                rq.surfaceKey  = UINT64_C(0x50000) + (static_cast<uint64_t>(c) << 8U) + f;
                rq.width       = cycleModes[c].hActive;
                rq.height      = cycleModes[c].vActive;
                rq.strideBytes = stride;
                rq.format      = (f & 1U) ? TB376FC_DP_EXT_FMT_RGBA8888 : TB376FC_DP_EXT_FMT_BGRA8888;
                rq.allocBytes  = alloc;
                rq.memLength   = static_cast<uint64_t>(pcnt) * 4096ULL;
                rq.pages       = pg.data();
                rq.pageCount   = pcnt;
                REQUIRE(tb376fc_dp_ext_disp_submit_swap(&st, &rq, &mmio, &cb2, nullptr) == TB376FC_DP_OK);
                tb376fc_dp_ext_disp_mark_latched(&st);
            }
            hw.totalDelayUs = 0U;
            hw.delayAtFirstUnmap = 0U;
            hw.cb2UnmapCalls = 0U;
            hw.sawQuiesceBeforeUnmap = false;
            REQUIRE(tb376fc_dp_ext_disp_disconnect(&st, &mmio, &cb2) == TB376FC_DP_OK);
            REQUIRE(hw.sawQuiesceBeforeUnmap && hw.delayAtFirstUnmap >= 25000U);
            REQUIRE(st.cb2Maps == st.cb2Unmaps && st.shownSlot == -1 && st.prevShownSlot == -1);
            for (uint32_t s = 0U; s < TB376FC_DP_CB2_EXT_SLOTS; ++s) {
                REQUIRE(!hw.cb2Slots[s].mapped && st.slots[s].surfaceKey == 0ULL);
            }
        }
        REQUIRE(st.hotplugDisconnects == 4U);
        for (const auto &kv : hw.trace) {
            REQUIRE(!tb376fc_dp_is_forbidden_pa(kv.first, 4ULL, true));
        }
    }

    // 7. Test-only tb376fc-dp-sim=3 EDID & independent-surface vs FB0 composition classifier
    {
        Tb376fcDpEdidInfo sim3Edid = {};
        Tb376fcDpTimingMode sim3Mode = {};
        Tb376fcDpDpuTopology sim3Topo = {};
        tb376fc_dp_fill_sim_ext_desktop_edid(nullptr, nullptr, nullptr);
        tb376fc_dp_fill_sim_ext_desktop_edid(&sim3Edid, &sim3Mode, &sim3Topo);
        REQUIRE(sim3Edid.valid && sim3Edid.rawByteCount == 256U && sim3Edid.blockCount == 2U);
        REQUIRE(tb376fc_dp_edid_verify_checksum(sim3Edid.rawBytes));
        REQUIRE(tb376fc_dp_edid_verify_checksum(sim3Edid.rawBytes + 128U));
        REQUIRE(sim3Edid.widthCm == 60U && sim3Edid.heightCm == 34U && sim3Edid.modeCount == 4U);
        REQUIRE(sim3Edid.basicAudioSupported && sim3Edid.lpcmSupported);
        REQUIRE(sim3Mode.hActive == 2560U && sim3Mode.vActive == 1440U && sim3Mode.refreshHz == 60U && sim3Mode.preferred);
        REQUIRE(!sim3Topo.dualLm && sim3Topo.width == 2560U && sim3Topo.height == 1440U);

        Tb376fcDpSurfaceSnapshot fb0 = {};
        fb0.surfaceKey = UINT64_C(0xfffffff080001000);
        fb0.width = 3504U; fb0.height = 2190U; fb0.strideBytes = 3504U * 4U;
        fb0.format = TB376FC_DP_EXT_FMT_BGRA8888; fb0.crc32 = UINT32_C(0x11223344); fb0.nonBlack = 64U;

        // 7a. Same surfaceKey as FB0 -> NONE
        Tb376fcDpSurfaceSnapshot extSame = fb0;
        extSame.dispW = 2560U; extSame.dispH = 1440U; extSame.dstW = 2560U; extSame.dstH = 1440U;
        Tb376fcDpExtCompVerdict v = {};
        tb376fc_dp_ext_classify_composition(&extSame, &fb0, &v);
        REQUIRE(!v.distinctSurface && v.modeKind == TB376FC_DP_EXT_COMP_NONE);

        // 7b. Distinct IOSurface with pillarboxed mirror rect (2304x1440 at dstX=128) -> MIRROR_PILLARBOX
        Tb376fcDpSurfaceSnapshot extMirror = {};
        extMirror.surfaceKey = UINT64_C(0xfffffff090002000);
        extMirror.width = 2304U; extMirror.height = 1440U; extMirror.strideBytes = 2304U * 4U;
        extMirror.format = TB376FC_DP_EXT_FMT_BGRA8888;
        extMirror.dispW = 2560U; extMirror.dispH = 1440U;
        extMirror.dstX = 128U; extMirror.dstY = 0U; extMirror.dstW = 2304U; extMirror.dstH = 1440U;
        extMirror.crc32 = UINT32_C(0x55667788); extMirror.nonBlack = 50U;
        tb376fc_dp_ext_classify_composition(&extMirror, &fb0, &v);
        REQUIRE(v.distinctSurface && v.distinctGeometry && !v.fullCanvasExt && v.distinctPixels);
        REQUIRE(v.modeKind == TB376FC_DP_EXT_COMP_MIRROR_PILLARBOX);

        // 7c. Distinct IOSurface filling full 2560x1440 canvas with distinct geometry & CRC -> EXTENDED_FULL!
        Tb376fcDpSurfaceSnapshot extFull = extMirror;
        extFull.width = 2560U; extFull.height = 1440U; extFull.strideBytes = 2560U * 4U;
        extFull.dstX = 0U; extFull.dstY = 0U; extFull.dstW = 2560U; extFull.dstH = 1440U;
        extFull.crc32 = UINT32_C(0xaabbccdd); extFull.nonBlack = 64U;
        tb376fc_dp_ext_classify_composition(&extFull, &fb0, &v);
        REQUIRE(v.distinctSurface && v.distinctGeometry && v.fullCanvasExt && v.distinctPixels);
        REQUIRE(v.modeKind == TB376FC_DP_EXT_COMP_EXTENDED_FULL);
    }

    std::printf("  [PASS] Suite 13: External DP Extended Desktop (scoring, filtering, formats, 4K60, mode-switch, hotplug, sim=3)\n");
}

// ============================================================================
// Suite 14: DP Link Reconfig evtBusy Race & Rollback, IRQ_HPD No-Churn/Audio,
//           Wake Retrain Mode Downgrade Sync, and 0 Hz S2Idle Attached Park
// ============================================================================
void testSuite14DpReliabilityFixes() {
    // 14A. dpReconfigureLinkForMode decision (never OK when evtBusy/untrained/suspended)
    //      + switch_active_mode(!keepIdleForDpu) restores TPG + SEND_VIDEO on rollback even when
    //      both tpgActive and dpuActive were false!
    {
        // Sim mode -> SIM_OK regardless of link flags
        REQUIRE(tb376fc_dp_plan_link_reconfig(
                    true, false, true, false, true, TB376FC_DP_PM_DISCONNECTED, false) ==
                TB376FC_DP_LINK_RECFG_SIM_OK);
        // Hardware busy (evtBusy==true) MUST return NOT_READY (never silently skip and return OK!)
        REQUIRE(tb376fc_dp_plan_link_reconfig(
                    false, true, true, true, true, TB376FC_DP_PM_ACTIVE, true) ==
                TB376FC_DP_LINK_RECFG_NOT_READY);
        // Once evtBusy cleared BEFORE extNotifyHotplug(1ULL), immediate mode switch runs HW cleanly!
        REQUIRE(tb376fc_dp_plan_link_reconfig(
                    false, true, false, true, true, TB376FC_DP_PM_ACTIVE, true) ==
                TB376FC_DP_LINK_RECFG_RUN_HW);
        // Untrained / inactive / suspended / missing lock -> NOT_READY
        REQUIRE(tb376fc_dp_plan_link_reconfig(
                    false, true, false, false, true, TB376FC_DP_PM_ACTIVE, true) ==
                TB376FC_DP_LINK_RECFG_NOT_READY);
        REQUIRE(tb376fc_dp_plan_link_reconfig(
                    false, false, false, true, true, TB376FC_DP_PM_ACTIVE, true) ==
                TB376FC_DP_LINK_RECFG_NOT_READY);
        REQUIRE(tb376fc_dp_plan_link_reconfig(
                    false, true, false, true, true, TB376FC_DP_PM_SUSPENDED_ATTACHED, true) ==
                TB376FC_DP_LINK_RECFG_NOT_READY);
        REQUIRE(tb376fc_dp_plan_link_reconfig(
                    false, true, false, true, false, TB376FC_DP_PM_DISCONNECTED, false) ==
                TB376FC_DP_LINK_RECFG_NOT_READY);

        // Rollback test: Stage 3 controller with tpgActive==false && dpuActive==false (post-DPU quiesce)
        AuditHw hw;
        Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpI2cOps  i2c  = { &hw, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps rpmh = { &hw, auditRpmhVote };

        Tb376fcDpController ctrl;
        tb376fc_dp_controller_init(&ctrl, TB376FC_DP_STAGE_EXT_DISPLAY);
        Tb376fcDpAltModeEvent attachEvt = {};
        attachEvt.seq           = 1U;
        attachEvt.polarity      = TB376FC_OTG_CC_CC1;
        attachEvt.pinAssignment = 3U;
        attachEvt.laneCount     = 4U;
        attachEvt.hpdHigh       = true;
        REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &attachEvt, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_OK);
        REQUIRE(ctrl.active && ctrl.linkTrained);
        REQUIRE(ctrl.edid.modeCount >= 2U);

        // Simulate active WindowServer DPU12 scanout (tpgActive=false, dpuActive=false) -> mode switch with keepIdleForDpu=true
        ctrl.tpgActive = false;
        ctrl.dpuActive = false;
        const Tb376fcDpTimingMode prevMode = ctrl.activeMode;
        const Tb376fcDpTimingMode *otherMode = &ctrl.edid.modes[0];
        for (uint32_t i = 0U; i < ctrl.edid.modeCount; ++i) {
            if (!tb376fc_dp_modes_equal(&ctrl.edid.modes[i], &prevMode)) {
                otherMode = &ctrl.edid.modes[i];
                break;
            }
        }
        REQUIRE(!tb376fc_dp_modes_equal(otherMode, &prevMode));

        // keepIdleForDpu=true stays in PUSH_IDLE waiting for DPU12 first frame
        REQUIRE(tb376fc_dp_switch_active_mode(&ctrl, otherMode, &mmio, true) == TB376FC_DP_OK);
        REQUIRE(!ctrl.tpgActive);
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == TB376FC_DP_LINK_STATE_PUSH_IDLE);

        // Rollback with keepIdleForDpu=false when BOTH tpgActive==false && dpuActive==false MUST
        // restore prevMode, enable TPG, AND assert SEND_VIDEO (never leaving monitor dark!)
        REQUIRE(tb376fc_dp_switch_active_mode(&ctrl, &prevMode, &mmio, false) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_modes_equal(&ctrl.activeMode, &prevMode));
        REQUIRE(ctrl.tpgActive);
        REQUIRE(hw.regs[TB376FC_DP_LINK_PA + TB376FC_DP_LINK_STATE_CTRL] == TB376FC_DP_LINK_STATE_SEND_VIDEO);
    }

    // 14B. Short-pulse IRQ_HPD skips onHotplugConnect() unless activeMode changed,
    //      and NEVER leaves DP audio stranded suspended on error (resumes if trained, disconnects if lost)!
    {
        AuditHw hw;
        Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpI2cOps  i2c  = { &hw, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps rpmh = { &hw, auditRpmhVote };

        Tb376fcDpController ctrl;
        tb376fc_dp_controller_init(&ctrl, TB376FC_DP_STAGE_EXT_DISPLAY);
        Tb376fcDpAltModeEvent attachEvt = {};
        attachEvt.seq           = 1U;
        attachEvt.polarity      = TB376FC_OTG_CC_CC1;
        attachEvt.pinAssignment = 3U;
        attachEvt.laneCount     = 4U;
        attachEvt.hpdHigh       = true;
        REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &attachEvt, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_OK);
        REQUIRE(ctrl.active && ctrl.linkTrained);
        // Switch activeMode to 3840x2160@60 from EDID (dual-LM) so RBR 2-lane retrain must downgrade it!
        const Tb376fcDpTimingMode *mode4k = nullptr;
        for (uint32_t i = 0U; i < ctrl.edid.modeCount; ++i) {
            if (ctrl.edid.modes[i].hActive == 3840U && ctrl.edid.modes[i].vActive == 2160U) {
                mode4k = &ctrl.edid.modes[i];
                break;
            }
        }
        REQUIRE(mode4k != nullptr);
        REQUIRE(tb376fc_dp_switch_active_mode(&ctrl, mode4k, &mmio, false) == TB376FC_DP_OK);
        REQUIRE(ctrl.activeMode.hActive == 3840U && ctrl.dpuTopo.dualLm);

        // Case 1: IRQ_HPD while link is still locked -> OK, retrained==false, NO ext reconnect, audio resumed!
        const Tb376fcDpTimingMode preMode1 = ctrl.activeMode;
        bool retrained = true;
        int hpdRc = tb376fc_dp_handle_irq_hpd(&mmio, &ctrl, &retrained);
        REQUIRE(hpdRc == TB376FC_DP_OK && !retrained && ctrl.linkTrained);
        Tb376fcDpIrqHpdPostPlan plan = {};
        tb376fc_dp_plan_irq_hpd_post(
            hpdRc, ctrl.active, ctrl.linkTrained,
            !tb376fc_dp_modes_equal(&preMode1, &ctrl.activeMode),
            TB376FC_DP_AUD_MODE_EDID, &plan);
        REQUIRE(!plan.needExtReconnect && plan.resumeDpAudio && !plan.disconnectDpAudio);

        // Case 2: IRQ_HPD link lost lock, retrained at SAME mode -> NO ext reconnect, audio resumed!
        hw.dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x00U;
        hw.dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x00U;
        hw.dpcd[TB376FC_DPCD_LANE_ALIGN_STATUS] = 0x00U;
        retrained = false;
        hpdRc = tb376fc_dp_handle_irq_hpd(&mmio, &ctrl, &retrained);
        REQUIRE(hpdRc == TB376FC_DP_OK && retrained && ctrl.linkTrained);
        REQUIRE(tb376fc_dp_modes_equal(&preMode1, &ctrl.activeMode));
        tb376fc_dp_plan_irq_hpd_post(
            hpdRc, ctrl.active, ctrl.linkTrained,
            !tb376fc_dp_modes_equal(&preMode1, &ctrl.activeMode),
            TB376FC_DP_AUD_MODE_EDID, &plan);
        REQUIRE(!plan.needExtReconnect && plan.resumeDpAudio && !plan.disconnectDpAudio);

        // Case 3: IRQ_HPD transient AUX read error while link stayed trained -> audio RESUMED (not stranded!)
        hw.failAux = true;
        retrained = true;
        hpdRc = tb376fc_dp_handle_irq_hpd(&mmio, &ctrl, &retrained);
        REQUIRE(hpdRc != TB376FC_DP_OK && !retrained && ctrl.linkTrained);
        tb376fc_dp_plan_irq_hpd_post(
            hpdRc, ctrl.active, ctrl.linkTrained, false, TB376FC_DP_AUD_MODE_EDID, &plan);
        REQUIRE(!plan.needExtReconnect && plan.resumeDpAudio && !plan.disconnectDpAudio);
        hw.failAux = false;

        // Case 4: IRQ_HPD link lost lock AND retrain downgraded link to RBR 2-lane -> 4K60 no longer fits,
        //         activeMode downgrades to 1920x1080 (single-LM topo updated!), needExtReconnect == true!
        const Tb376fcDpTimingMode preMode4k = ctrl.activeMode;
        hw.dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x00U;
        hw.dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x00U;
        hw.dpcd[TB376FC_DPCD_LANE_ALIGN_STATUS] = 0x00U;
        ctrl.dpcd[TB376FC_DPCD_MAX_LINK_RATE]  = TB376FC_DP_RATE_HBR_CODE;
        ctrl.dpcd[TB376FC_DPCD_MAX_LANE_COUNT] = 2U | 0x80U;
        retrained = false;
        hpdRc = tb376fc_dp_handle_irq_hpd(&mmio, &ctrl, &retrained);
        REQUIRE(hpdRc == TB376FC_DP_OK && retrained && ctrl.linkTrained);
        REQUIRE(ctrl.activeMode.hActive == 1920U && ctrl.activeMode.vActive == 1080U);
        REQUIRE(!ctrl.dpuTopo.dualLm && ctrl.dpuTopo.width == 1920U);
        tb376fc_dp_plan_irq_hpd_post(
            hpdRc, ctrl.active, ctrl.linkTrained,
            !tb376fc_dp_modes_equal(&preMode4k, &ctrl.activeMode),
            TB376FC_DP_AUD_MODE_EDID, &plan);
        REQUIRE(plan.needExtReconnect && plan.resumeDpAudio && !plan.disconnectDpAudio);

        // Case 5: IRQ_HPD link lost lock AND retrain FAILED -> ctrl.linkTrained cleared to false,
        //         DP audio DISCONNECTED (never stranded suspended!)
        hw.dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x00U;
        hw.dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x00U;
        hw.dpcd[TB376FC_DPCD_LANE_ALIGN_STATUS] = 0x00U;
        hw.failLinkTraining = true;
        retrained = true;
        hpdRc = tb376fc_dp_handle_irq_hpd(&mmio, &ctrl, &retrained);
        REQUIRE(hpdRc != TB376FC_DP_OK && !retrained && !ctrl.linkTrained);
        tb376fc_dp_plan_irq_hpd_post(
            hpdRc, ctrl.active, ctrl.linkTrained, false, TB376FC_DP_AUD_MODE_EDID, &plan);
        REQUIRE(!plan.needExtReconnect && !plan.resumeDpAudio && plan.disconnectDpAudio);
        // When DP audio mode is OFF, neither resume nor disconnect is requested
        tb376fc_dp_plan_irq_hpd_post(
            hpdRc, ctrl.active, ctrl.linkTrained, false, TB376FC_DP_AUD_MODE_OFF, &plan);
        REQUIRE(!plan.needExtReconnect && !plan.resumeDpAudio && !plan.disconnectDpAudio);
    }

    // 14C. Wake retrain mode downgrade updates ctrl.dpuTopo & flags onHotplugConnect() resync!
    {
        AuditHw hw;
        Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpI2cOps  i2c  = { &hw, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps rpmh = { &hw, auditRpmhVote };

        Tb376fcDpController ctrl;
        tb376fc_dp_controller_init(&ctrl, TB376FC_DP_STAGE_EXT_DISPLAY);
        Tb376fcDpPmContext pm;
        tb376fc_dp_pm_init(&pm, true);

        Tb376fcDpAltModeEvent attachEvt = {};
        attachEvt.seq           = 1U;
        attachEvt.polarity      = TB376FC_OTG_CC_CC1;
        attachEvt.pinAssignment = 3U;
        attachEvt.laneCount     = 4U;
        attachEvt.hpdHigh       = true;
        REQUIRE(tb376fc_dp_process_altmode_event(&ctrl, &attachEvt, &mmio, &i2c, &rpmh, 0ULL, 0U) == TB376FC_DP_OK);
        tb376fc_dp_pm_note_attach(&pm, &attachEvt, true);
        const Tb376fcDpTimingMode *mode4k = nullptr;
        for (uint32_t i = 0U; i < ctrl.edid.modeCount; ++i) {
            if (ctrl.edid.modes[i].hActive == 3840U && ctrl.edid.modes[i].vActive == 2160U) {
                mode4k = &ctrl.edid.modes[i];
                break;
            }
        }
        REQUIRE(mode4k != nullptr);
        REQUIRE(tb376fc_dp_switch_active_mode(&ctrl, mode4k, &mmio, false) == TB376FC_DP_OK);
        REQUIRE(ctrl.activeMode.hActive == 3840U && ctrl.activeMode.vActive == 2160U && ctrl.dpuTopo.dualLm);

        // Normal full-rate wake: mode stays 3840x2160 -> NO mode resync needed (uses fast onPmResumeReady)
        const Tb376fcDpTimingMode preSleep4k = ctrl.activeMode;
        REQUIRE(tb376fc_dp_pm_suspend_hardware(&ctrl, &pm, &mmio, &i2c) == TB376FC_DP_OK);
        bool unplugSleep = true;
        REQUIRE(tb376fc_dp_pm_resume_hardware(&ctrl, &pm, &mmio, &i2c, &rpmh, 0ULL, 0U, &unplugSleep) == TB376FC_DP_OK);
        REQUIRE(!unplugSleep && ctrl.activeMode.hActive == 3840U && ctrl.dpuTopo.dualLm);
        REQUIRE(!tb376fc_dp_pm_resume_needs_mode_resync(&preSleep4k, &ctrl.activeMode));

        // Degraded wake (sink/cable drops to RBR 2-lane during sleep): 4K60 no longer fits ->
        // resume downgrades activeMode to 1920x1080, updates dpuTopo to single-LM, AND
        // tb376fc_dp_pm_resume_needs_mode_resync() returns true -> dpPmWorkerThread calls onHotplugConnect()!
        REQUIRE(tb376fc_dp_pm_suspend_hardware(&ctrl, &pm, &mmio, &i2c) == TB376FC_DP_OK);
        hw.dpcd[TB376FC_DPCD_MAX_LINK_RATE]  = TB376FC_DP_RATE_HBR_CODE;
        hw.dpcd[TB376FC_DPCD_MAX_LANE_COUNT] = 2U | 0x80U;
        unplugSleep = true;
        REQUIRE(tb376fc_dp_pm_resume_hardware(&ctrl, &pm, &mmio, &i2c, &rpmh, 0ULL, 0U, &unplugSleep) == TB376FC_DP_OK);
        REQUIRE(!unplugSleep && ctrl.active && ctrl.linkTrained);
        REQUIRE(ctrl.activeMode.hActive == 1920U && ctrl.activeMode.vActive == 1080U);
        REQUIRE(!ctrl.dpuTopo.dualLm && ctrl.dpuTopo.width == 1920U && ctrl.dpuTopo.height == 1080U);
        REQUIRE(tb376fc_dp_pm_resume_needs_mode_resync(&preSleep4k, &ctrl.activeMode));
    }

    // 14D. 0 Hz S2Idle park in SUSPENDED_ATTACHED & DISPCC 0x0af08154 MMIO read gate
    {
        REQUIRE(!tb376fc_dp_pm_should_read_mdp_clk(false, 0U));
        REQUIRE(!tb376fc_dp_pm_should_read_mdp_clk(false, 2U));
        REQUIRE(!tb376fc_dp_pm_should_read_mdp_clk(true,  1U));
        REQUIRE(!tb376fc_dp_pm_should_read_mdp_clk(true,  2U));
        REQUIRE(tb376fc_dp_pm_should_read_mdp_clk(true,   0U));

        AuditHw hw;
        hw.regs[TB376FC_DP_DISPCC_BASE_PA + TB376FC_DP_DISPCC_MDP_CLK_SRC_OFF] = UINT32_C(0x00000100);
        Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };

        Tb376fcDpPmContext pm;
        tb376fc_dp_pm_init(&pm, true);
        Tb376fcDpAltModeEvent attachEvt = {};
        attachEvt.seq = 1U; attachEvt.polarity = TB376FC_OTG_CC_CC1;
        attachEvt.pinAssignment = 3U; attachEvt.laneCount = 4U; attachEvt.hpdHigh = true;
        tb376fc_dp_pm_note_attach(&pm, &attachEvt, true);
        pm.state = TB376FC_DP_PM_SUSPENDED_ATTACHED;

        // While panel off or s2idle >= 1: 0 DISPCC 0x0af08154 MMIO reads & WAIT_INDEFINITE (0 Hz S2Idle!)
        for (uint32_t s2 = 0U; s2 <= 3U; ++s2) {
            const bool panelOn = false;
            const bool mdpAwake = tb376fc_dp_pm_should_read_mdp_clk(panelOn, s2)
                ? tb376fc_dp_pm_is_mdp_clk_awake(&mmio)
                : false;
            REQUIRE(!mdpAwake);
            REQUIRE(tb376fc_dp_pm_plan_next(&pm, panelOn, s2, mdpAwake) == TB376FC_DP_PM_ACT_NONE);
            REQUIRE(tb376fc_dp_pm_worker_wait_ms(pm.state, panelOn, pm.deferredPlugPending) ==
                    TB376FC_DP_PM_WAIT_INDEFINITE);
        }
        // Panel awake while s2idleState still non-zero -> still 0 DISPCC MMIO reads, polls at 500 ms!
        {
            const bool mdpAwake = tb376fc_dp_pm_should_read_mdp_clk(true, 2U)
                ? tb376fc_dp_pm_is_mdp_clk_awake(&mmio)
                : false;
            REQUIRE(!mdpAwake);
            REQUIRE(tb376fc_dp_pm_plan_next(&pm, true, 2U, mdpAwake) == TB376FC_DP_PM_ACT_NONE);
            REQUIRE(tb376fc_dp_pm_worker_wait_ms(pm.state, true, false) == 500U);
        }
        REQUIRE(hw.dispccMdpClkReads == 0U);

        // Panel wakes with s2idleState == 0 -> reads DISPCC 0x0af08154 once & immediately schedules ACT_RESUME!
        {
            const bool mdpAwake = tb376fc_dp_pm_should_read_mdp_clk(true, 0U)
                ? tb376fc_dp_pm_is_mdp_clk_awake(&mmio)
                : false;
            REQUIRE(mdpAwake && hw.dispccMdpClkReads == 1U);
            REQUIRE(tb376fc_dp_pm_plan_next(&pm, true, 0U, mdpAwake) == TB376FC_DP_PM_ACT_RESUME);
        }

        // Unplug while parked in SUSPENDED_ATTACHED transitions to SUSPENDED_UNPLUGGED -> never parks,
        // runs ACT_DISCONNECT_CLEANUP immediately with 0 DISPCC MMIO reads!
        bool wasSusp = false;
        REQUIRE(tb376fc_dp_pm_note_disconnect(&pm, &wasSusp) && wasSusp);
        REQUIRE(pm.state == TB376FC_DP_PM_SUSPENDED_UNPLUGGED);
        REQUIRE(tb376fc_dp_pm_worker_wait_ms(pm.state, false, false) == 500U);
        REQUIRE(tb376fc_dp_pm_plan_next(&pm, false, 2U, false) == TB376FC_DP_PM_ACT_DISCONNECT_CLEANUP);
        REQUIRE(hw.dispccMdpClkReads == 1U);
    }

    std::printf("  [PASS] Suite 14: DP evtBusy/rollback, IRQ_HPD no-churn & audio, wake downgrade resync, 0 Hz S2Idle park\n");
}

// ============================================================================
// Suite 15: High-Refresh DP 1.4 (DisplayID 1.2/2.0, Link Budget + SSC,
//           Continued-Fraction MND, Widebus Dividers, Dual-LM Clock Escalation,
//           Conservative Gating & 60 Hz Regression Invariance)
// ============================================================================
void testSuite15HighRefreshHbr3Widebus() {
    auto makeMode = [](uint32_t w, uint32_t hFp, uint32_t hSw, uint32_t hBp,
                       uint32_t h, uint32_t vFp, uint32_t vSw, uint32_t vBp,
                       uint32_t pclkKhz, uint32_t hz, bool pref) {
        Tb376fcDpTimingMode m = {};
        m.hActive     = w;
        m.hFrontPorch = hFp;
        m.hSyncWidth  = hSw;
        m.hBackPorch  = hBp;
        m.hTotal      = w + hFp + hSw + hBp;
        m.vActive     = h;
        m.vFrontPorch = vFp;
        m.vSyncWidth  = vSw;
        m.vBackPorch  = vBp;
        m.vTotal      = h + vFp + vSw + vBp;
        m.pixelClkKhz = pclkKhz;
        m.refreshHz   = hz;
        m.hSyncPos    = true;
        m.vSyncPos    = false;
        m.preferred   = pref;
        return m;
    };

    const Tb376fcDpTimingMode m1080p60  = makeMode(1920U,  88U, 44U, 148U, 1080U,  4U,  5U, 36U, 148500U,  60U, true);
    const Tb376fcDpTimingMode m1080p120 = makeMode(1920U,  88U, 44U, 148U, 1080U,  4U,  5U, 36U, 297000U, 120U, false);
    const Tb376fcDpTimingMode m1080p144 = makeMode(1920U,  48U, 32U,  80U, 1080U,  3U,  5U, 33U, 325080U, 144U, false);
    const Tb376fcDpTimingMode m1440p60  = makeMode(2560U,  48U, 32U,  80U, 1440U,  3U,  5U, 33U, 241700U,  60U, true);
    const Tb376fcDpTimingMode m1440p120 = makeMode(2560U,  48U, 32U,  80U, 1440U,  3U,  5U, 33U, 483400U, 120U, false);
    const Tb376fcDpTimingMode m1440p144 = makeMode(2560U,  48U, 32U,  80U, 1440U,  3U,  5U, 33U, 580070U, 144U, false);
    const Tb376fcDpTimingMode m1440p165 = makeMode(2560U,  56U, 40U,  64U, 1440U,  3U, 10U,  7U, 655250U, 165U, false);
    const Tb376fcDpTimingMode m1440p180 = makeMode(2560U,  56U, 40U,  64U, 1440U,  3U,  5U, 33U, 725090U, 180U, false);
    const Tb376fcDpTimingMode m4k60Cea  = makeMode(3840U, 176U, 88U, 296U, 2160U,  8U, 10U, 72U, 594000U,  60U, false);
    const Tb376fcDpTimingMode m4k60Rb2  = makeMode(3840U,   8U, 32U,  40U, 2160U, 48U,  8U,  6U, 533250U,  60U, false);

    // Golden 384-byte HKC G24H2 EDID (Block 0 Base 1440p@60, Block 1 CTA 1440p@120/144 + 1080p@120,
    // Block 2 DisplayID 1.2 Type I 1440p@180 [725.09 MHz > 675 MHz] + 1440p@165 [655.25 MHz]).
    static const uint8_t kG24H2Edid[384] = {
        0x00U, 0xffU, 0xffU, 0xffU, 0xffU, 0xffU, 0xffU, 0x00U, 0x21U, 0x63U, 0x41U, 0x24U, 0x00U, 0x00U, 0x00U, 0x00U,
        0x04U, 0x22U, 0x01U, 0x04U, 0xb5U, 0x35U, 0x1dU, 0x78U, 0x3bU, 0x4bU, 0x25U, 0xadU, 0x52U, 0x3fU, 0xabU, 0x27U,
        0x11U, 0x50U, 0x54U, 0xa5U, 0x4bU, 0x00U, 0x81U, 0x80U, 0x95U, 0x00U, 0xb3U, 0x00U, 0xd1U, 0xcfU, 0x81U, 0xbcU,
        0x95U, 0x3cU, 0xb3U, 0x3cU, 0xd1U, 0xfcU, 0x6aU, 0x5eU, 0x00U, 0xa0U, 0xa0U, 0xa0U, 0x29U, 0x50U, 0x30U, 0x20U,
        0x35U, 0x00U, 0x0fU, 0x28U, 0x21U, 0x00U, 0x00U, 0x1aU, 0x00U, 0x00U, 0x00U, 0xfdU, 0x00U, 0x30U, 0xb4U, 0xfaU,
        0xfaU, 0x46U, 0x01U, 0x0aU, 0x20U, 0x20U, 0x20U, 0x20U, 0x20U, 0x20U, 0x00U, 0x00U, 0x00U, 0xfcU, 0x00U, 0x47U,
        0x32U, 0x34U, 0x48U, 0x32U, 0x0aU, 0x20U, 0x20U, 0x20U, 0x20U, 0x20U, 0x20U, 0x20U, 0x00U, 0x00U, 0x00U, 0xffU,
        0x00U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x30U, 0x02U, 0xe4U,
        0x02U, 0x03U, 0x28U, 0xf4U, 0x46U, 0x90U, 0x04U, 0x03U, 0x01U, 0x12U, 0x3fU, 0x23U, 0x09U, 0x07U, 0x07U, 0x6dU,
        0x1aU, 0x00U, 0x00U, 0x02U, 0x01U, 0x30U, 0xb4U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xe6U, 0x06U, 0x07U,
        0x01U, 0x61U, 0x5dU, 0x00U, 0xe3U, 0x05U, 0xe3U, 0x01U, 0xd4U, 0xbcU, 0x00U, 0xa0U, 0xa0U, 0xa0U, 0x29U, 0x50U,
        0x30U, 0x20U, 0x35U, 0x00U, 0x0fU, 0x28U, 0x21U, 0x00U, 0x00U, 0x1aU, 0x97U, 0xe2U, 0x00U, 0xa0U, 0xa0U, 0xa0U,
        0x29U, 0x50U, 0x30U, 0x20U, 0x35U, 0x00U, 0x0fU, 0x28U, 0x21U, 0x00U, 0x00U, 0x1aU, 0x00U, 0x00U, 0x00U, 0x00U,
        0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
        0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
        0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xe1U,
        0x70U, 0x12U, 0x79U, 0x00U, 0x00U, 0x03U, 0x01U, 0x14U, 0x3cU, 0x1bU, 0x01U, 0x04U, 0xffU, 0x09U, 0x9fU, 0x00U,
        0x37U, 0x80U, 0x27U, 0x00U, 0x9fU, 0x05U, 0x28U, 0x00U, 0x02U, 0x00U, 0x04U, 0x00U, 0x03U, 0x01U, 0x14U, 0xf4U,
        0xffU, 0x00U, 0x84U, 0xffU, 0x09U, 0x9fU, 0x00U, 0x37U, 0x00U, 0x27U, 0x00U, 0x9fU, 0x05U, 0x13U, 0x00U, 0x02U,
        0x00U, 0x09U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
        0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
        0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
        0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
        0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x54U, 0x90U
    };

    // 15A. DisplayID 1.2 (HKC G24H2), DisplayID 2.0 Type VII, CTA-861 SVD 193..253 & VIC 47/64, malformed guards
    {
        Tb376fcDpEdidInfo g24 = {};
        REQUIRE(tb376fc_dp_edid_parse(kG24H2Edid, sizeof(kG24H2Edid), &g24) == TB376FC_DP_OK);
        REQUIRE(g24.valid && g24.blockCount == 3U && g24.modeCount == 8U);
        // Base DTD0 remains modes[0] preferred (60 Hz regression invariance!)
        REQUIRE(g24.modes[0].hActive == 2560U && g24.modes[0].vActive == 1440U &&
                g24.modes[0].refreshHz == 60U && g24.modes[0].pixelClkKhz == 241700U && g24.modes[0].preferred);

        bool found1440_120 = false, found1440_144 = false, found1440_165 = false, found1440_180 = false, found1080_120 = false;
        for (uint32_t i = 0U; i < g24.modeCount; ++i) {
            const auto &m = g24.modes[i];
            if (m.hActive == 2560U && m.vActive == 1440U && m.refreshHz == 120U && m.pixelClkKhz == 483400U) found1440_120 = true;
            if (m.hActive == 2560U && m.vActive == 1440U && m.refreshHz == 144U && m.pixelClkKhz == 580070U) found1440_144 = true;
            if (m.hActive == 2560U && m.vActive == 1440U && m.refreshHz == 165U && m.pixelClkKhz == 655250U) {
                found1440_165 = true;
                REQUIRE(!m.preferred); // Base DTD0 already preferred!
                REQUIRE(m.hTotal == 2720U && m.vTotal == 1460U && m.hFrontPorch == 56U && m.hSyncWidth == 40U && m.hBackPorch == 64U);
            }
            if (m.hActive == 2560U && m.vActive == 1440U && m.refreshHz == 180U) found1440_180 = true;
            if (m.hActive == 1920U && m.vActive == 1080U && m.refreshHz == 120U && m.pixelClkKhz == 297000U) found1080_120 = true;
        }
        REQUIRE(found1440_120 && found1440_144 && found1440_165 && found1080_120);
        REQUIRE(!found1440_180); // 725.09 MHz > TB376FC_DP_MAX_PCLK_KHZ (675 MHz) strictly rejected!

        // Build synthetic 384-byte EDID:
        //   Block 0: 2560x1440@60 Base DTD0 + interlaced 1920x1080i Base DTD1 (must reject!)
        //   Block 1: CTA-861 with SVD 225 (non-native VIC 225 -> MUST NOT alias VIC 97 4K60!),
        //            SVD 144 (native VIC 16), SVD 47 (720p@120), SVD 64 (1080p@100), SVD 0/128/254/255
        //   Block 2: DisplayID 2.0 (0x20) Type VII (0x22, 1 kHz units) with:
        //            2560x1440@144 CVT-RB2 (583600 kHz), 3840x2160@60 CVT-RB2 (533250 kHz),
        //            interlaced entry (flags=0x10 -> reject), over-pclk 700000 kHz (-> reject)
        auto finishBlockCsum = [](uint8_t blk[128]) {
            uint32_t s = 0U;
            for (uint32_t i = 0U; i < 127U; ++i) s += blk[i];
            blk[127] = static_cast<uint8_t>((256U - (s & 0xffU)) & 0xffU);
        };
        auto putType7 = [](uint8_t *dst, uint32_t pclkKhz, uint8_t flags,
                           uint32_t hAct, uint32_t hFp, uint32_t hSw, uint32_t hBp, bool hPol,
                           uint32_t vAct, uint32_t vFp, uint32_t vSw, uint32_t vBp, bool vPol) {
            const uint32_t pRaw = pclkKhz - 1U;
            dst[0] = static_cast<uint8_t>(pRaw & 0xffU);
            dst[1] = static_cast<uint8_t>((pRaw >> 8U) & 0xffU);
            dst[2] = static_cast<uint8_t>((pRaw >> 16U) & 0xffU);
            dst[3] = flags;
            const uint16_t ha = static_cast<uint16_t>(hAct - 1U);
            const uint16_t hb = static_cast<uint16_t>((hFp + hSw + hBp) - 1U);
            const uint16_t hf = static_cast<uint16_t>(((hFp - 1U) & 0x7fffU) | (hPol ? 0x8000U : 0U));
            const uint16_t hs = static_cast<uint16_t>(hSw - 1U);
            const uint16_t va = static_cast<uint16_t>(vAct - 1U);
            const uint16_t vb = static_cast<uint16_t>((vFp + vSw + vBp) - 1U);
            const uint16_t vf = static_cast<uint16_t>(((vFp - 1U) & 0x7fffU) | (vPol ? 0x8000U : 0U));
            const uint16_t vs = static_cast<uint16_t>(vSw - 1U);
            dst[4]  = static_cast<uint8_t>(ha & 0xffU); dst[5]  = static_cast<uint8_t>(ha >> 8U);
            dst[6]  = static_cast<uint8_t>(hb & 0xffU); dst[7]  = static_cast<uint8_t>(hb >> 8U);
            dst[8]  = static_cast<uint8_t>(hf & 0xffU); dst[9]  = static_cast<uint8_t>(hf >> 8U);
            dst[10] = static_cast<uint8_t>(hs & 0xffU); dst[11] = static_cast<uint8_t>(hs >> 8U);
            dst[12] = static_cast<uint8_t>(va & 0xffU); dst[13] = static_cast<uint8_t>(va >> 8U);
            dst[14] = static_cast<uint8_t>(vb & 0xffU); dst[15] = static_cast<uint8_t>(vb >> 8U);
            dst[16] = static_cast<uint8_t>(vf & 0xffU); dst[17] = static_cast<uint8_t>(vf >> 8U);
            dst[18] = static_cast<uint8_t>(vs & 0xffU); dst[19] = static_cast<uint8_t>(vs >> 8U);
        };

        std::vector<uint8_t> did2Edid(384U, 0U);
        std::memcpy(did2Edid.data(), kG24H2Edid, 128U);
        // Install an interlaced DTD1 at offset 72 (1920x540i @ 74.25 MHz, d[17]=0x9e) -> must be rejected!
        uint8_t *dtd1 = did2Edid.data() + 72U;
        std::memset(dtd1, 0, 18U);
        dtd1[0] = static_cast<uint8_t>(7425U & 0xffU);
        dtd1[1] = static_cast<uint8_t>((7425U >> 8U) & 0xffU);
        dtd1[2] = 1920U & 0xffU; dtd1[3] = 280U & 0xffU;
        dtd1[4] = static_cast<uint8_t>(((1920U >> 4U) & 0xf0U) | ((280U >> 8U) & 0x0fU));
        dtd1[5] = 540U & 0xffU;  dtd1[6] = 22U & 0xffU;
        dtd1[7] = static_cast<uint8_t>(((540U >> 4U) & 0xf0U) | ((22U >> 8U) & 0x0fU));
        dtd1[8] = 88U; dtd1[9] = 44U; dtd1[10] = (2U << 4U) | 5U; dtd1[17] = 0x9eU; // bit 7 = interlaced!
        finishBlockCsum(did2Edid.data());

        // Block 1: CTA-861 VDB testing SVD 193..253 non-aliasing & VIC 47 / VIC 64
        uint8_t *b1 = did2Edid.data() + 128U;
        b1[0] = 0x02U; b1[1] = 0x03U; b1[3] = 0x40U;
        uint32_t p1 = 4U;
        b1[p1++] = (2U << 5U) | 8U; // VDB len=8
        b1[p1++] = 225U; // 225 & 0x7f == 97 (4K60), MUST NOT alias VIC 97!
        b1[p1++] = 224U; // 224 & 0x7f == 96 (4K50), MUST NOT alias VIC 96!
        b1[p1++] = 144U; // 128 | 16 = native VIC 16 (1080p60)
        b1[p1++] = 47U;  // VIC 47 (720p120)
        b1[p1++] = 64U;  // VIC 64 (1080p100)
        b1[p1++] = 0U;   // invalid SVD
        b1[p1++] = 128U; // reserved SVD
        b1[p1++] = 255U; // reserved SVD
        b1[2] = static_cast<uint8_t>(p1);
        finishBlockCsum(b1);

        // Block 2: DisplayID 2.0 (ver=0x20) Type VII (tag=0x22), 4x20 = 80B payload -> secLen = 83
        uint8_t *b2 = did2Edid.data() + 256U;
        b2[0] = 0x70U; // DisplayID extension tag
        b2[1] = 0x20U; // DisplayID 2.0
        b2[2] = 83U;   // section payload bytes (3B header + 80B Type VII)
        b2[3] = 0x02U; // primary use = monitor
        b2[4] = 0x00U; // 0 extra extensions
        b2[5] = 0x22U; // Type VII Detailed Timing Data Block
        b2[6] = 0x00U; // rev 0
        b2[7] = 80U;   // 4 * 20 bytes
        putType7(b2 + 8U,  583600U, 0x04U, 2560U, 8U, 32U, 40U, true, 1440U, 62U, 8U, 6U, false);  // 1440p@144 RB2 (valid)
        putType7(b2 + 28U, 533250U, 0x04U, 3840U, 8U, 32U, 40U, true, 2160U, 48U, 8U, 6U, false);  // 4K@60 RB2 (valid)
        putType7(b2 + 48U, 297000U, 0x14U, 1920U, 8U, 32U, 40U, true, 1080U,  4U, 5U, 6U, false);  // interlaced -> reject!
        putType7(b2 + 68U, 700000U, 0x04U, 2560U, 8U, 32U, 40U, true, 1440U,  3U, 5U, 6U, false);  // >675MHz -> reject!
        uint32_t inSum = 0U;
        for (uint32_t i = 1U; i < (5U + 83U); ++i) inSum += b2[i];
        b2[5U + 83U] = static_cast<uint8_t>((256U - (inSum & 0xffU)) & 0xffU);
        finishBlockCsum(b2);

        Tb376fcDpEdidInfo d2Info = {};
        REQUIRE(tb376fc_dp_edid_parse(did2Edid.data(), did2Edid.size(), &d2Info) == TB376FC_DP_OK);
        bool has720_120 = false, has1080_100 = false, has1080_60 = false, has1440_144Rb2 = false;
        bool has4k60Rb2 = false, hasGhost4kCea = false, hasInterlaced540 = false, hasOver700M = false;
        for (uint32_t i = 0U; i < d2Info.modeCount; ++i) {
            const auto &m = d2Info.modes[i];
            if (m.hActive == 1280U && m.vActive == 720U  && m.refreshHz == 120U) has720_120 = true;
            if (m.hActive == 1920U && m.vActive == 1080U && m.refreshHz == 100U) has1080_100 = true;
            if (m.hActive == 1920U && m.vActive == 1080U && m.refreshHz == 60U)  has1080_60 = true;
            if (m.hActive == 2560U && m.vActive == 1440U && m.pixelClkKhz == 583600U) has1440_144Rb2 = true;
            if (m.hActive == 3840U && m.vActive == 2160U && m.pixelClkKhz == 533250U) has4k60Rb2 = true;
            if (m.hActive == 3840U && m.vActive == 2160U && m.pixelClkKhz == 594000U) hasGhost4kCea = true;
            if (m.vActive == 540U) hasInterlaced540 = true;
            if (m.pixelClkKhz > TB376FC_DP_MAX_PCLK_KHZ) hasOver700M = true;
        }
        REQUIRE(has720_120 && has1080_100 && has1080_60 && has1440_144Rb2 && has4k60Rb2);
        REQUIRE(!hasGhost4kCea && !hasInterlaced540 && !hasOver700M);

        // Corrupt DisplayID inner checksum while keeping outer block checksum valid -> DisplayID modes skipped!
        std::vector<uint8_t> badInner = did2Edid;
        badInner[256U + 5U + 83U] ^= 0x55U;
        finishBlockCsum(badInner.data() + 256U);
        Tb376fcDpEdidInfo badInnerInfo = {};
        REQUIRE(tb376fc_dp_edid_parse(badInner.data(), badInner.size(), &badInnerInfo) == TB376FC_DP_OK);
        for (uint32_t i = 0U; i < badInnerInfo.modeCount; ++i) {
            REQUIRE(badInnerInfo.modes[i].pixelClkKhz != 583600U && badInnerInfo.modes[i].pixelClkKhz != 533250U);
        }

        // Out-of-bounds secLen (122) & truncated data block -> safely ignored with zero UB!
        std::vector<uint8_t> badLen = did2Edid;
        badLen[256U + 2U] = 122U;
        finishBlockCsum(badLen.data() + 256U);
        Tb376fcDpEdidInfo badLenInfo = {};
        REQUIRE(tb376fc_dp_edid_parse(badLen.data(), badLen.size(), &badLenInfo) == TB376FC_DP_OK);
        REQUIRE(badLenInfo.modeCount == badInnerInfo.modeCount);
    }

    // 15B. Link-Rate Bandwidth Acceptance/Rejection Matrix (2L/4L x HBR2/HBR3, 8bpc & 10bpc, SSC OFF & ON)
    {
        // 1920x1080@60/120/144: ALL fit 2L HBR2, 2L HBR3, 4L HBR2, 4L HBR3 (both SSC OFF and ON)
        for (const auto &m : { m1080p60, m1080p120, m1080p144 }) {
            REQUIRE(tb376fc_dp_mode_fits_link_ex(&m, TB376FC_DP_RATE_HBR2_KHZ, 2U, 8U, false));
            REQUIRE(tb376fc_dp_mode_fits_link_ex(&m, TB376FC_DP_RATE_HBR2_KHZ, 2U, 8U, true));
            REQUIRE(tb376fc_dp_mode_fits_link_ex(&m, TB376FC_DP_RATE_HBR3_KHZ, 2U, 8U, true));
            REQUIRE(tb376fc_dp_mode_fits_link_ex(&m, TB376FC_DP_RATE_HBR2_KHZ, 4U, 8U, true));
            REQUIRE(tb376fc_dp_mode_fits_link_ex(&m, TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U, true));
        }
        // 2560x1440@60: fits 2L HBR2+
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m1440p60, TB376FC_DP_RATE_HBR2_KHZ, 2U, 8U, true));
        REQUIRE(!tb376fc_dp_mode_fits_link_ex(&m1440p60, TB376FC_DP_RATE_HBR_KHZ, 2U, 8U, false)); // 5.80G > 4.32G

        // 2560x1440@120 (11.60 Gbps): REJECTED on 2L HBR2 (8.64G), ACCEPTED on 2L HBR3 (12.96G), 4L HBR2 (17.28G), 4L HBR3 (25.92G)
        REQUIRE(!tb376fc_dp_mode_fits_link_ex(&m1440p120, TB376FC_DP_RATE_HBR2_KHZ, 2U, 8U, false));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m1440p120,  TB376FC_DP_RATE_HBR3_KHZ, 2U, 8U, true));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m1440p120,  TB376FC_DP_RATE_HBR2_KHZ, 4U, 8U, true));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m1440p120,  TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U, true));

        // 2560x1440@144 (13.92 Gbps): REJECTED on 2L HBR2 & 2L HBR3, ACCEPTED on 4L HBR2 & 4L HBR3 (8bpc)
        REQUIRE(!tb376fc_dp_mode_fits_link_ex(&m1440p144, TB376FC_DP_RATE_HBR2_KHZ, 2U, 8U, false));
        REQUIRE(!tb376fc_dp_mode_fits_link_ex(&m1440p144, TB376FC_DP_RATE_HBR3_KHZ, 2U, 8U, false));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m1440p144,  TB376FC_DP_RATE_HBR2_KHZ, 4U, 8U, true));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m1440p144,  TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U, true));
        // 10bpc (30bpp): 1440p@144 = 17.40 Gbps -> REJECTED on 4L HBR2 (17.28G), ACCEPTED on 4L HBR3 (25.92G)!
        REQUIRE(!tb376fc_dp_mode_fits_link_ex(&m1440p144, TB376FC_DP_RATE_HBR2_KHZ, 4U, 10U, false));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m1440p144,  TB376FC_DP_RATE_HBR3_KHZ, 4U, 10U, true));

        // 2560x1440@165 (15.73 Gbps, 655.25 MHz <= 675 MHz): REJECTED on 2L HBR3, ACCEPTED on 4L HBR2 & 4L HBR3
        REQUIRE(!tb376fc_dp_mode_fits_link_ex(&m1440p165, TB376FC_DP_RATE_HBR3_KHZ, 2U, 8U, false));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m1440p165,  TB376FC_DP_RATE_HBR2_KHZ, 4U, 8U, true));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m1440p165,  TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U, true));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m1440p165,  TB376FC_DP_RATE_HBR3_KHZ, 4U, 10U, true));

        // 2560x1440@180 (725.09 MHz > 675 MHz widebus limit): ALWAYS REJECTED even on 4L HBR3!
        REQUIRE(!tb376fc_dp_mode_fits_link_ex(&m1440p180, TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U, false));
        REQUIRE(!tb376fc_dp_mode_is_scanout_capable(&m1440p180, 5120U));

        // 3840x2160@60 CEA (14.26 Gbps) vs CVT-RB2 (12.80 Gbps)
        REQUIRE(!tb376fc_dp_mode_fits_link_ex(&m4k60Cea, TB376FC_DP_RATE_HBR3_KHZ, 2U, 8U, false));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m4k60Cea,  TB376FC_DP_RATE_HBR2_KHZ, 4U, 8U, true));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m4k60Cea,  TB376FC_DP_RATE_HBR3_KHZ, 4U, 8U, true));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&m4k60Rb2,  TB376FC_DP_RATE_HBR3_KHZ, 2U, 8U, true)); // 98.8% <= 99.5%

        // Exact SSC -0.5% boundary on 2L HBR3 (nominal max 8bpc pclk = 540000 kHz, SSC max = 537300 kHz)
        Tb376fcDpTimingMode mSscEdgeOk = m1440p120;
        mSscEdgeOk.pixelClkKhz = 537300U;
        Tb376fcDpTimingMode mSscEdgeFail = m1440p120;
        mSscEdgeFail.pixelClkKhz = 537310U;
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&mSscEdgeOk,   TB376FC_DP_RATE_HBR3_KHZ, 2U, 8U, true));
        REQUIRE(tb376fc_dp_mode_fits_link_ex(&mSscEdgeFail, TB376FC_DP_RATE_HBR3_KHZ, 2U, 8U, false));
        REQUIRE(!tb376fc_dp_mode_fits_link_ex(&mSscEdgeFail, TB376FC_DP_RATE_HBR3_KHZ, 2U, 8U, true));
    }

    // 15C. 4nm-v1.1 PLL VCO/vcoDivClk + Continued-Fraction MND Precision + TU Solver Non-Underflow
    {
        struct PllExpect { uint32_t rate; uint32_t vco; uint32_t vcoDiv; };
        const PllExpect pllExp[4] = {
            { TB376FC_DP_RATE_RBR_KHZ,  8100000U,  810000U },
            { TB376FC_DP_RATE_HBR_KHZ,  8100000U, 1350000U },
            { TB376FC_DP_RATE_HBR2_KHZ,10800000U, 1350000U },
            { TB376FC_DP_RATE_HBR3_KHZ, 8100000U, 1350000U },
        };
        for (const auto &pe : pllExp) {
            Tb376fcDpPll4nmConfig cfg = {};
            REQUIRE(tb376fc_dp_pll_4nm_calc(pe.rate, &cfg) == TB376FC_DP_OK);
            REQUIRE(cfg.vcoRateKhz == pe.vco && cfg.vcoDivClkKhz == pe.vcoDiv);
            REQUIRE(tb376fc_dp_pll_4nm_recalc_vco_khz(&cfg) == pe.vco);
        }

        // HKC G24H2 2560x1440@144Hz widebus stream clock = 290035 kHz on 1350000 kHz:
        // Continued-fraction MND achieves M=12829, N=59714 (< 0.001 ppm vs old -51.7 ppm / -15 kHz!).
        Tb376fcDpPixelMnd mnd144 = {};
        REQUIRE(tb376fc_dp_pixel_mnd_calc(1350000U, 290035U, &mnd144) == TB376FC_DP_OK);
        REQUIRE(mnd144.halfDiv2x == 1U && mnd144.m == 12829U && mnd144.n == 59714U && mnd144.d == 59714U);
        REQUIRE(mnd144.actualClkKhz == 290035U);
        REQUIRE(static_cast<uint64_t>(mnd144.m) * 2ULL <= static_cast<uint64_t>(mnd144.n));

        // Verify < 5 ppm precision + 2*M <= N across all high-Hz and odd 1 kHz DisplayID 2.0 stream clocks
        const uint32_t strmClks[] = {
            74250U, 120850U, 148500U, 162540U, 241700U, 248875U,
            266625U, 290035U, 290036U, 290039U, 291800U, 297000U, 327625U, 337499U
        };
        for (uint32_t sc : strmClks) {
            Tb376fcDpPixelMnd mnd = {};
            REQUIRE(tb376fc_dp_pixel_mnd_calc(1350000U, sc, &mnd) == TB376FC_DP_OK);
            REQUIRE(mnd.m == 0U || (static_cast<uint64_t>(mnd.m) * 2ULL <= static_cast<uint64_t>(mnd.n) && mnd.n <= 65535U));
            const uint64_t divNum = static_cast<uint64_t>(mnd.halfDiv2x) + 1ULL;
            const uint64_t totDen = (mnd.n > 0U) ? (divNum * static_cast<uint64_t>(mnd.n)) : divNum;
            const uint64_t numClk = (mnd.n > 0U) ? (UINT64_C(2700000) * static_cast<uint64_t>(mnd.m)) : UINT64_C(2700000);
            const uint64_t tgtProd = static_cast<uint64_t>(sc) * totDen;
            const uint64_t diff = (numClk >= tgtProd) ? (numClk - tgtProd) : (tgtProd - numClk);
            // diff / tgtProd < 5e-6  <=>  diff * 200000 < tgtProd
            REQUIRE((diff * UINT64_C(200000)) < tgtProd);
        }

        // 60 Hz bit-identical MND invariance
        Tb376fcDpPixelMnd mnd60Fhd = {}, mnd60Qhd = {}, mnd604k = {};
        REQUIRE(tb376fc_dp_pixel_mnd_calc(1350000U,  74250U, &mnd60Fhd) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_pixel_mnd_calc(1350000U, 120850U, &mnd60Qhd) == TB376FC_DP_OK);
        REQUIRE(tb376fc_dp_pixel_mnd_calc(1350000U, 297000U, &mnd604k)  == TB376FC_DP_OK);
        REQUIRE(mnd60Fhd.halfDiv2x == 1U && mnd60Fhd.m == 11U   && mnd60Fhd.n == 200U);
        REQUIRE(mnd60Qhd.halfDiv2x == 1U && mnd60Qhd.m == 2417U && mnd60Qhd.n == 27000U);
        REQUIRE(mnd604k.halfDiv2x  == 1U && mnd604k.m  == 11U   && mnd604k.n  == 50U);

        // TU solver non-underflow & delay < HBlank_LSClk across all fitting high-refresh (mode, link) pairs
        const Tb376fcDpTimingMode tuModes[] = {
            m1080p120, m1080p144, m1440p120, m1440p144, m1440p165, m4k60Cea, m4k60Rb2
        };
        const uint32_t rates[2] = { TB376FC_DP_RATE_HBR2_KHZ, TB376FC_DP_RATE_HBR3_KHZ };
        const uint8_t  lanesArr[2] = { 2U, 4U };
        for (const auto &m : tuModes) {
            for (uint32_t r : rates) {
                for (uint8_t l : lanesArr) {
                    if (!tb376fc_dp_mode_fits_link_ex(&m, r, l, 8U, true)) {
                        continue;
                    }
                    Tb376fcDpTuConfig tu = {};
                    REQUIRE(tb376fc_dp_calc_tu(&m, r, l, 8U, &tu) == TB376FC_DP_OK);
                    REQUIRE(tu.tuSize >= 32U && tu.tuSize <= 64U && tu.dpTuReg == tu.tuSize - 1U);
                    const uint64_t rNum = static_cast<uint64_t>(m.pixelClkKhz) * 24ULL;
                    const uint64_t rDen = static_cast<uint64_t>(r) * static_cast<uint64_t>(l) * 8ULL;
                    if (tu.boundaryModEn) {
                        const uint64_t cyc = static_cast<uint64_t>(tu.upperCnt + tu.lowerCnt);
                        const uint64_t avgSym = (static_cast<uint64_t>(tu.upperCnt) * tu.validBoundary) +
                                                (static_cast<uint64_t>(tu.lowerCnt) * tu.validLower);
                        REQUIRE((avgSym * rDen) >= (cyc * static_cast<uint64_t>(tu.tuSize) * rNum));
                    } else {
                        REQUIRE((static_cast<uint64_t>(tu.validBoundary) * rDen) >=
                                (static_cast<uint64_t>(tu.tuSize) * rNum));
                    }
                    const uint64_t hBlankLclk = (static_cast<uint64_t>(m.hTotal - m.hActive) * r) / m.pixelClkKhz;
                    REQUIRE(tu.delayStart >= 1U && static_cast<uint64_t>(tu.delayStart) < hBlankLclk);
                }
            }
        }
    }

    // 15D. Widebus /2 Timing Dividers & Pixel-Clock-Aware Dual-LM DPU Topology + MMIO
    {
        Tb376fcDpWidebusTiming wb144 = {}, wb165 = {}, wbOdd = {};
        REQUIRE(tb376fc_dp_calc_widebus_timing(&m1440p144, &wb144) == TB376FC_DP_OK);
        REQUIRE(wb144.aligned && wb144.streamClkKhz == 290035U &&
                wb144.hActiveDpu == 1280U && wb144.hBpFoldedDpu == 64U &&
                wb144.hSyncWidthDpu == 16U && wb144.hTotalDpu == 1360U &&
                wb144.hStart == 80U && wb144.hEnd == 1359U &&
                wb144.vPeriod == 1481U * 1360U);

        REQUIRE(tb376fc_dp_calc_widebus_timing(&m1440p165, &wb165) == TB376FC_DP_OK);
        REQUIRE(wb165.aligned && wb165.streamClkKhz == 327625U &&
                wb165.hActiveDpu == 1280U && wb165.hBpFoldedDpu == 60U &&
                wb165.hSyncWidthDpu == 20U && wb165.hTotalDpu == 1360U);

        // Odd horizontal timing detected cleanly via aligned == false
        Tb376fcDpTimingMode mOddSync = m1440p144;
        mOddSync.hSyncWidth = 33U;
        REQUIRE(tb376fc_dp_calc_widebus_timing(&mOddSync, &wbOdd) == TB376FC_DP_OK);
        REQUIRE(!wbOdd.aligned);

        // Single-LM (<=450 MHz & <=2560w) vs Dual-LM (>450 MHz or >2560w)
        Tb376fcDpDpuTopology t = {};
        REQUIRE(tb376fc_dp_dpu_plan_topology_for_mode(&m1080p60,  &t) == TB376FC_DP_OK && !t.dualLm && t.lmWidth == 1920U);
        REQUIRE(tb376fc_dp_dpu_plan_topology_for_mode(&m1080p120, &t) == TB376FC_DP_OK && !t.dualLm && t.lmWidth == 1920U);
        REQUIRE(tb376fc_dp_dpu_plan_topology_for_mode(&m1080p144, &t) == TB376FC_DP_OK && !t.dualLm && t.lmWidth == 1920U);
        REQUIRE(tb376fc_dp_dpu_plan_topology_for_mode(&m1440p60,  &t) == TB376FC_DP_OK && !t.dualLm && t.lmWidth == 2560U);
        REQUIRE(tb376fc_dp_dpu_plan_topology_for_mode(&m1440p120, &t) == TB376FC_DP_OK && t.dualLm  && t.lmWidth == 1280U);
        REQUIRE(tb376fc_dp_dpu_plan_topology_for_mode(&m1440p144, &t) == TB376FC_DP_OK && t.dualLm  && t.lmWidth == 1280U);
        REQUIRE(tb376fc_dp_dpu_plan_topology_for_mode(&m1440p165, &t) == TB376FC_DP_OK && t.dualLm  && t.lmWidth == 1280U);
        REQUIRE(tb376fc_dp_dpu_plan_topology_for_mode(&m4k60Cea,  &t) == TB376FC_DP_OK && t.dualLm  && t.lmWidth == 1920U);

        // Configure DPU12 for 2560x1440@144Hz (pillarboxed mirror rect dstX=128, dstW=2304 -> split 1152+1152)
        AuditHw hw;
        Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpDpuRect mirrorRect = {};
        mirrorRect.srcW = 2304U; mirrorRect.srcH = 1440U;
        mirrorRect.dstX = 128U;  mirrorRect.dstY = 0U;
        mirrorRect.dstW = 2304U; mirrorRect.dstH = 1440U;
        mirrorRect.bgColor = UINT32_C(0xff000000);
        mirrorRect.format  = TB376FC_DP_EXT_FMT_BGRA8888;
        Tb376fcDpDpuTopology cfgTopo = {};
        REQUIRE(tb376fc_dp_dpu_configure_pipeline_rect(
                    &mmio, &m1440p144, TB376FC_DP_CB2_EXT_IOVA_BASE, 2304U * 4U, &mirrorRect, &cfgTopo) == TB376FC_DP_OK);
        REQUIRE(cfgTopo.dualLm && cfgTopo.lmWidth == 1280U);
        REQUIRE(hw.regs[TB376FC_DP_DPU_LM2_PA + TB376FC_DP_LM_OUT_SIZE] == ((1440U << 16U) | 1280U));
        REQUIRE(hw.regs[TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_OUT_SIZE] == ((1440U << 16U) | 1280U));
        REQUIRE(hw.regs[TB376FC_DP_DPU_LM3_PA + TB376FC_DP_LM_OP_MODE]  == TB376FC_DP_LM_OP_MODE_RIGHT_MIXER);
        REQUIRE(hw.regs[TB376FC_DP_DPU_MERGE3D1_PA + TB376FC_DP_MERGE3D_MODE] == TB376FC_DP_MERGE3D_MODE_H_ROW);
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_OUT_SIZE] == ((1440U << 16U) | 1152U));
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA0_PA + TB376FC_DP_SSPP_OUT_XY]   == 128U);
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA1_PA + TB376FC_DP_SSPP_OUT_SIZE] == ((1440U << 16U) | 1152U));
        REQUIRE(hw.regs[TB376FC_DP_DPU_DMA1_PA + TB376FC_DP_SSPP_OUT_XY]   == 0U);
        REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_CONFIG2] == TB376FC_DP_INTF_CONFIG2_WIDEBUS);
        REQUIRE(hw.regs[TB376FC_DP_DPU_INTF0_PA + TB376FC_DP_INTF_HSYNC_CTL] == ((wb144.hTotalDpu << 16U) | wb144.hSyncWidthDpu));
        REQUIRE(cfgTopo.ctlFlushMask == TB376FC_DP_CTL_FLUSH_DUAL_LM);
        REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_MERGE_3D_ACTIVE] == TB376FC_DP_CTL_MERGE3D1_BIT);
        REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_LAYER_ACTIVE] ==
                (TB376FC_DP_CTL_LM2_ACTIVE_BIT | TB376FC_DP_CTL_LM3_ACTIVE_BIT));
        REQUIRE(hw.regs[TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FETCH_PIPE_ACTIVE] ==
                (TB376FC_DP_CTL_FETCH_DMA0_BIT | TB376FC_DP_CTL_FETCH_DMA1_BIT));
        bool sawDualFlushWrite = false;
        for (const auto &w : hw.trace) {
            if (w.first == (TB376FC_DP_DPU_CTL1_PA + TB376FC_DP_CTL_FLUSH) &&
                w.second == TB376FC_DP_CTL_FLUSH_DUAL_LM) {
                sawDualFlushWrite = true;
            }
        }
        REQUIRE(sawDualFlushWrite);
    }

    // 15E. Conservative Gating (tb376fc-dp-max-hz), Mode Scoring, Link Downgrade & 60 Hz Invariance
    {
        // Boot-arg resolver
        REQUIRE(tb376fc_dp_resolve_max_refresh_hz(false, 144U) == TB376FC_DP_MAX_HZ_LEGACY_DEFAULT);
        REQUIRE(tb376fc_dp_resolve_max_refresh_hz(true,    0U) == TB376FC_DP_MAX_HZ_LEGACY_DEFAULT);
        REQUIRE(tb376fc_dp_resolve_max_refresh_hz(true,   30U) == 60U);
        REQUIRE(tb376fc_dp_resolve_max_refresh_hz(true,   60U) == 60U);
        REQUIRE(tb376fc_dp_resolve_max_refresh_hz(true,  120U) == 120U);
        REQUIRE(tb376fc_dp_resolve_max_refresh_hz(true,  144U) == 144U);
        REQUIRE(tb376fc_dp_resolve_max_refresh_hz(true,  165U) == 165U);
        REQUIRE(tb376fc_dp_resolve_max_refresh_hz(true,  500U) == 240U);

        // Legacy 0 & 60 Hz scoring bit-identical to tb376fc_dp_ext_mode_score()
        for (const auto &m : { m1080p60, m1080p120, m1440p60, m1440p120, m1440p144, m1440p165, m4k60Cea }) {
            REQUIRE(tb376fc_dp_ext_mode_score_for_policy(&m, 2U, 0U)  == tb376fc_dp_ext_mode_score(&m, 2U));
            REQUIRE(tb376fc_dp_ext_mode_score_for_policy(&m, 2U, 60U) == tb376fc_dp_ext_mode_score(&m, 2U));
        }
        // High-refresh policy scoring: monotonic on same resolution, never inverts resolution!
        Tb376fcDpTimingMode q60 = m1440p60; q60.preferred = false;
        const uint32_t s1440_165 = tb376fc_dp_ext_mode_score_for_policy(&m1440p165, 3U, 165U);
        const uint32_t s1440_144 = tb376fc_dp_ext_mode_score_for_policy(&m1440p144, 2U, 165U);
        const uint32_t s1440_120 = tb376fc_dp_ext_mode_score_for_policy(&m1440p120, 1U, 165U);
        const uint32_t s1440_60  = tb376fc_dp_ext_mode_score_for_policy(&q60,       0U, 165U);
        const uint32_t s1080_144 = tb376fc_dp_ext_mode_score_for_policy(&m1080p144, 0U, 165U);
        REQUIRE(s1440_165 > s1440_144 && s1440_144 > s1440_120 && s1440_120 > s1440_60 && s1440_60 > s1080_144);

        // Parse real HKC G24H2 EDID and test selection across every negotiated link + policy combination
        Tb376fcDpEdidInfo g24 = {};
        REQUIRE(tb376fc_dp_edid_parse(kG24H2Edid, sizeof(kG24H2Edid), &g24) == TB376FC_DP_OK);

        Tb376fcDpTimingMode sel = {};
        // Default (maxRefreshHz=0) ALWAYS selects 2560x1440@60Hz even on 4L HBR3!
        REQUIRE(tb376fc_dp_select_best_mode_ex(&g24, TB376FC_DP_RATE_HBR3_KHZ, 4U, 5120U, true, 0U, &sel) == TB376FC_DP_OK);
        REQUIRE(sel.hActive == 2560U && sel.vActive == 1440U && sel.refreshHz == 60U);
        // Opt-in 165 Hz on 4L HBR3 -> 2560x1440@165Hz (from DisplayID Block 2!)
        REQUIRE(tb376fc_dp_select_best_mode_ex(&g24, TB376FC_DP_RATE_HBR3_KHZ, 4U, 5120U, true, 165U, &sel) == TB376FC_DP_OK);
        REQUIRE(sel.hActive == 2560U && sel.vActive == 1440U && sel.refreshHz == 165U);
        // Opt-in 144 Hz on 4L HBR3 -> 2560x1440@144Hz
        REQUIRE(tb376fc_dp_select_best_mode_ex(&g24, TB376FC_DP_RATE_HBR3_KHZ, 4U, 5120U, true, 144U, &sel) == TB376FC_DP_OK);
        REQUIRE(sel.hActive == 2560U && sel.vActive == 1440U && sel.refreshHz == 144U);
        // Opt-in 144 Hz on 4L HBR2 -> 2560x1440@144Hz (80.6% fits!)
        REQUIRE(tb376fc_dp_select_best_mode_ex(&g24, TB376FC_DP_RATE_HBR2_KHZ, 4U, 5120U, true, 144U, &sel) == TB376FC_DP_OK);
        REQUIRE(sel.hActive == 2560U && sel.vActive == 1440U && sel.refreshHz == 144U);
        // Opt-in 144 Hz on 2L HBR3 (Pin D/F + USB3) -> rejects 144Hz, selects 2560x1440@120Hz (89.5% fits!)
        REQUIRE(tb376fc_dp_select_best_mode_ex(&g24, TB376FC_DP_RATE_HBR3_KHZ, 2U, 5120U, true, 144U, &sel) == TB376FC_DP_OK);
        REQUIRE(sel.hActive == 2560U && sel.vActive == 1440U && sel.refreshHz == 120U);
        // Opt-in 144 Hz on 2L HBR2 -> rejects 120 & 144 Hz, cleanly falls back to 2560x1440@60Hz!
        REQUIRE(tb376fc_dp_select_best_mode_ex(&g24, TB376FC_DP_RATE_HBR2_KHZ, 2U, 5120U, true, 144U, &sel) == TB376FC_DP_OK);
        REQUIRE(sel.hActive == 2560U && sel.vActive == 1440U && sel.refreshHz == 60U);

        // Publishable mode filter: maxRefreshHz=144 promotes 1440p@144 to preferred while keeping 1440p@60 published!
        Tb376fcDpTimingMode pub[TB376FC_DP_MAX_MODES] = {};
        uint32_t natW = 0U, natH = 0U;
        const uint32_t cnt144 = tb376fc_dp_ext_filter_publishable_modes_ex(
            &g24, TB376FC_DP_RATE_HBR3_KHZ, 4U, true, true, 144U, pub, TB376FC_DP_MAX_MODES, &natW, &natH);
        REQUIRE(cnt144 == 7U && natW == 2560U && natH == 1440U);
        bool sawPref144 = false, sawNonPref60 = false, saw165 = false;
        for (uint32_t i = 0U; i < cnt144; ++i) {
            if (pub[i].hActive == 2560U && pub[i].vActive == 1440U && pub[i].refreshHz == 144U && pub[i].preferred) sawPref144 = true;
            if (pub[i].hActive == 2560U && pub[i].vActive == 1440U && pub[i].refreshHz == 60U  && !pub[i].preferred) sawNonPref60 = true;
            if (pub[i].refreshHz == 165U) saw165 = true;
        }
        REQUIRE(sawPref144 && sawNonPref60 && !saw165);

        // End-to-end controller plug (maxRefreshHz=144) -> 1440p@144 dual-LM + DP Audio ->
        // live mode switch to 1440p@60 single-LM -> switch back to 1440p@144 dual-LM ->
        // IRQ_HPD link downgrade (4L HBR3 -> 2L HBR3) -> auto-downgrades cleanly to 1440p@120 dual-LM + DP Audio!
        static const uint8_t kG24ExtDpcd[16] = {
            0x14U, 0x1eU, 0xc4U, 0x81U, 0x01U, 0x00U, 0x01U, 0xc0U,
            0x02U, 0x02U, 0x06U, 0x00U, 0x00U, 0x00U, 0x81U, 0x00U
        };
        AuditHw hw;
        hw.edidRom.assign(kG24H2Edid, kG24H2Edid + sizeof(kG24H2Edid));
        hw.dpcd[TB376FC_DPCD_REV]                 = 0x14U;
        hw.dpcd[TB376FC_DPCD_MAX_LINK_RATE]       = TB376FC_DP_RATE_HBR2_CODE;
        hw.dpcd[TB376FC_DPCD_MAX_LANE_COUNT]      = 0xc4U;
        hw.dpcd[TB376FC_DPCD_MAX_DOWNSPREAD]      = 0x01U;
        hw.dpcd[TB376FC_DPCD_TRAINING_AUX_RD_INT] = 0x81U;
        std::memcpy(hw.extDpcd, kG24ExtDpcd, 16U);

        Tb376fcDpMmioOps mmio = { &hw, auditRd32, auditWr32, nullptr, auditUdelay };
        Tb376fcDpI2cOps  i2c  = { &hw, auditWcdRd, auditWcdWr };
        Tb376fcDpRpmhOps rpmh = { &hw, auditRpmhVote };
        Tb376fcDpController ctrl;
        tb376fc_dp_controller_init(&ctrl, TB376FC_DP_STAGE_EXT_DISPLAY);
        ctrl.maxRefreshHz = 144U;

        Tb376fcDpAltModeEvent plug = { 0U, TB376FC_OTG_CC_CC1, 3U, 4U, false, true, false, 1U };
        REQUIRE(tb376fc_dp_process_altmode_event(
                    &ctrl, &plug, &mmio, &i2c, &rpmh,
                    TB376FC_DP_CB2_EXT_IOVA_BASE, 2560U * 4U) == TB376FC_DP_OK);
        REQUIRE(ctrl.linkTrained && ctrl.trainRes.trainedRateKhz == TB376FC_DP_RATE_HBR3_KHZ && ctrl.trainRes.trainedLanes == 4U);
        REQUIRE(ctrl.activeMode.hActive == 2560U && ctrl.activeMode.vActive == 1440U && ctrl.activeMode.refreshHz == 144U);
        REQUIRE(ctrl.dpuTopo.dualLm && ctrl.dpuTopo.lmWidth == 1280U);
        REQUIRE(ctrl.audioActive && ctrl.audioTiming.maud == 994U &&
                ctrl.audioTiming.acrCtrlReg == (TB376FC_DP_AUDIO_ACR_CTRL_BASE | (3U << 4U)));
        REQUIRE(ctrl.forbiddenPaRejects == 0U && ctrl.forbiddenRailRejects == 0U);

        // Live switch 1440p@144 (dual-LM) -> 1440p@60 (single-LM) -> back to 1440p@144 (dual-LM)
        REQUIRE(tb376fc_dp_switch_active_mode(&ctrl, &m1440p60, &mmio, false) == TB376FC_DP_OK);
        REQUIRE(ctrl.activeMode.refreshHz == 60U && !ctrl.dpuTopo.dualLm && ctrl.dpuTopo.lmWidth == 2560U);
        REQUIRE(ctrl.audioActive && ctrl.audioTiming.maud == 994U);

        REQUIRE(tb376fc_dp_switch_active_mode(&ctrl, &m1440p144, &mmio, false) == TB376FC_DP_OK);
        REQUIRE(ctrl.activeMode.refreshHz == 144U && ctrl.dpuTopo.dualLm && ctrl.dpuTopo.lmWidth == 1280U);

        // Short-pulse IRQ_HPD with link drop to 2-lane HBR3 -> retrain + auto-downgrade 144 -> 120 Hz + audio preserved!
        ctrl.maxHostLanes = 2U;
        hw.dpcd[TB376FC_DPCD_LANE0_1_STATUS] = 0x00U;
        hw.dpcd[TB376FC_DPCD_LANE2_3_STATUS] = 0x00U;
        bool retrained = false;
        REQUIRE(tb376fc_dp_handle_irq_hpd(&mmio, &ctrl, &retrained) == TB376FC_DP_OK);
        REQUIRE(retrained && ctrl.trainRes.trainedLanes == 2U && ctrl.trainRes.trainedRateKhz == TB376FC_DP_RATE_HBR3_KHZ);
        REQUIRE(ctrl.activeMode.hActive == 2560U && ctrl.activeMode.vActive == 1440U && ctrl.activeMode.refreshHz == 120U);
        REQUIRE(ctrl.dpuTopo.dualLm && ctrl.dpuTopo.lmWidth == 1280U);
        REQUIRE(ctrl.audioActive && ctrl.audioTiming.safeToExitLevel == 8U);
    }

    std::printf("  [PASS] Suite 15: DisplayID 1.2/2.0, HBR2/HBR3+SSC link budget, CF MND, widebus dual-LM & 60 Hz invariance\n");
}

} // namespace

int main() {
    std::printf("Running test_dp_ext (DP Silicon Audit + External Display + PM + DP Audio)...\n");
    testSuite1SiliconPhyPllWcd();
    testSuite2SiliconAuxLinkAudioTpg();
    testSuite3SiliconDpu11Isolation();
    testSuite4Phase3ExternalDisplayCore();
    testSuite5OtgrRingAndInertGate();
    testSuite6DiagFixAndPersistTrace();
    testSuite7V5DownstreamAuditFixes();
    testSuite8V9VerifySwapAndDpu12Scanout();
    testSuite9DpS2IdleSleepWake();
    testSuite10DpAudioMmioFixes();
    testSuite11DpAudioSpfAndMixer();
    testSuite12DisplayDpAuditFixes();
    testSuite13ExtendedDesktopAndRobustness();
    testSuite14DpReliabilityFixes();
    testSuite15HighRefreshHbr3Widebus();
    std::printf("PASS [test_dp_ext]: 15/15 suites (%u assertions, %u failures)\n", gPass, gFail);
    return (gFail == 0U) ? 0 : 1;
}
