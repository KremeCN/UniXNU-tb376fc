// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan Unit Test Suite for TB376FC P3 Live USB Debuglog + USB-NCM Bridge
// Target Device: Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735)
#include "Tb376fcDwc3Usb.h"
#include "Tb376fcPerfTrace.h"
#include "Tb376fcStandbyTier1.h"
#include "Tb376fcUsbDebugLog.h"
#include "Tb376fcUsbNcm.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

extern "C" {
uint8_t * volatile tb376fc_cache_buf = nullptr;
volatile uint32_t tb376fc_cache_ready = 0u;
volatile uint32_t tb376fc_cache_arm = 0u;
volatile uint32_t tb376fc_cache_pull_busy = 0u;

static Tb376fcUsbNcmEngine *gHostTestEp0Ncm = nullptr;

int tb376fc_usb_ncm_handle_ep0(
    const Tb376fcUsbSetupPacket *setup,
    const uint8_t *dataOut,
    uint32_t dataOutLen,
    uint8_t *dataIn,
    uint32_t dataInCap,
    uint32_t *outDataInLen) {
    if (!gHostTestEp0Ncm) {
        if (outDataInLen) {
            *outDataInLen = 0u;
        }
        return TB376FC_USBNCM_ERR_DISABLED;
    }
    return tb376fcUsbNcmHandleControlRequest(
        gHostTestEp0Ncm, setup, dataOut, dataOutLen, dataIn, dataInCap, outDataInLen);
}
}

namespace {

static int gFailures = 0;

#define CHECK(cond)                                                                              \
    do {                                                                                         \
        if (!(cond)) {                                                                           \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);               \
            ++gFailures;                                                                         \
            return false;                                                                        \
        }                                                                                        \
    } while (0)

static void writeLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
}

static void writeLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

static uint16_t readLe16(const uint8_t *p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

static uint32_t readLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

// ============================================================================
// Mock SM8735 GCC + APPS_SMMU + QSCRATCH + DWC3.1 Peripheral Hardware Model
// ============================================================================
struct MockDmaRegion {
    uint64_t phys;
    uint8_t *virt;
    uint32_t bytes;
};

struct MockBulkXfer {
    uint32_t phyEp;
    uint64_t trbPhys;
    uint64_t bufPhys;
    uint32_t length;
};

struct MockSm8735UsbHw {
    std::map<uint64_t, uint32_t> regs;
    std::vector<MockDmaRegion> dmaRegions;
    std::vector<MockBulkXfer> activeBulk;
    uint32_t writeCount = 0u;
    uint32_t cacheFlushCount = 0u;
    uint32_t evtWriteOff = 0u;
    uint32_t nextRscIdx = 2u;
    uint32_t endTransferCount = 0u;
    uint32_t depCmdCount[32] = {};
    bool failNextBulkStartTransfer = false;

    static constexpr uint32_t kSmmuNumCb = 83u;
    static constexpr uint32_t kSmmuNumSmrg = 64u;
    static constexpr uint32_t kSmmuGlobalPages = 16u;
    static constexpr uint64_t kSmmuPageSize = 4096ull;
    static constexpr uint32_t kUsbSlot = 3u;
    static constexpr uint32_t kUsbBank = 3u;

    uint64_t smmuCbBase(uint32_t bank) const {
        return TB376FC_USB_APPS_SMMU_BASE + (static_cast<uint64_t>(kSmmuGlobalPages) + bank) * kSmmuPageSize;
    }

    MockSm8735UsbHw() {
        // 1. GCC clocks ready (UEFI handoff state)
        regs[TB376FC_USB_GCC_BASE + TB376FC_GCC_QUSB2PHY_PRIM_BCR] = 0u;
        regs[TB376FC_USB_GCC_BASE + TB376FC_GCC_USB30_PRIM_BCR] = 0u;
        regs[TB376FC_USB_GCC_BASE + TB376FC_GCC_USB30_PRIM_GDSCR] = TB376FC_GCC_GDSCR_PWR_ON;
        regs[TB376FC_USB_GCC_BASE + TB376FC_GCC_USB3_PHY_GDSCR] = TB376FC_GCC_GDSCR_PWR_ON;
        regs[TB376FC_USB_GCC_BASE + TB376FC_GCC_USB30_PRIM_MASTER_CBCR] = TB376FC_GCC_CBCR_CLK_ENABLE;
        regs[TB376FC_USB_GCC_BASE + TB376FC_GCC_USB30_PRIM_SLEEP_CBCR] = TB376FC_GCC_CBCR_CLK_ENABLE;
        regs[TB376FC_USB_GCC_BASE + TB376FC_GCC_USB30_PRIM_MOCK_UTMI_CBCR] = TB376FC_GCC_CBCR_CLK_ENABLE;
        regs[TB376FC_USB_GCC_BASE + TB376FC_GCC_CFG_NOC_USB3_PRIM_AXI_CBCR] = TB376FC_GCC_CBCR_CLK_ENABLE;
        regs[TB376FC_USB_GCC_BASE + TB376FC_GCC_AGGRE_USB3_PRIM_AXI_CBCR] = TB376FC_GCC_CBCR_CLK_ENABLE;
        regs[TB376FC_USB_GCC_BASE + TB376FC_GCC_USB3_PRIM_PHY_AUX_CBCR] = TB376FC_GCC_CBCR_CLK_ENABLE;
        regs[TB376FC_USB_GCC_BASE + TB376FC_GCC_USB3_PRIM_PHY_COM_AUX_CBCR] = TB376FC_GCC_CBCR_CLK_ENABLE;
        regs[TB376FC_USB_GCC_BASE + TB376FC_GCC_USB3_PRIM_PHY_PIPE_CBCR] = 0u;

        // 2. APPS_SMMU (QSMMU-500 @ 0x15000000, 36-bit IAS/OAS/UBS, SID 0x40 on slot 3 -> bank 3 S1-bypass)
        regs[TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_sCR0] = 0u;
        regs[TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_IDR0] = (1u << 27) | kSmmuNumSmrg;
        // globalPages = 1 << (3 + 1) = 16; pageSize = 4096 (bit31=0); numCb = 83
        regs[TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_IDR1] = (3u << 28) | kSmmuNumCb;
        // IAS=36(1), OAS=36(1), UBS=36(1)
        regs[TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_IDR2] = (1u << 0) | (1u << 4) | (1u << 8);
        regs[TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_sGFSR] = 0u;

        regs[TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_SMR_BASE + 4ull * kUsbSlot] =
            (1u << 31) | TB376FC_USB_SMMU_SID;
        regs[TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_S2CR_BASE + 4ull * kUsbSlot] = kUsbBank;
        regs[TB376FC_USB_APPS_SMMU_BASE + kSmmuPageSize + 4ull * kUsbBank] = TB376FC_USB_SMMU_CBAR_S1_BYPASS;
        regs[TB376FC_USB_APPS_SMMU_BASE + kSmmuPageSize + TB376FC_USB_SMMU_GR1_CBA2R_OFF + 4ull * kUsbBank] =
            TB376FC_USB_SMMU_CBA2R_VA64;
        regs[smmuCbBase(kUsbBank) + TB376FC_USB_SMMU_CB_SCTLR_OFF] = 0u;
        // SM8735 hardware quirk: CB_FSR permanently sets bit 10 (0x400, FSR_FORMAT) with no fault!
        regs[smmuCbBase(kUsbBank) + TB376FC_USB_SMMU_CB_FSR_OFF] = 0x400u;

        // 3. QSCRATCH
        regs[TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_RAM1_REG] = 0u;
        regs[TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_GENERAL_CFG] = TB376FC_QSCRATCH_GCFG_PIPE_UTMI_SEL;
        regs[TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_HS_PHY_CTRL] =
            TB376FC_QSCRATCH_HS_SW_SESSVLD_SEL | TB376FC_QSCRATCH_HS_UTMI_VBUS_VALID;
        regs[TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_SS_PHY_CTRL] = TB376FC_QSCRATCH_SS_LANE0_PWR_PRESENT;
        regs[TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_PWR_EVNT_IRQ_STAT] = 0u;
        regs[TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_PWR_EVNT_IRQ_MASK] = 0u;

        // 4. DWC3.1 Core (SM8735 real hardware signature 0x3331xxxx)
        regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_GSNPSID] = 0x33313830u;
        regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_VER_NUMBER] = 0x31383061u;
        regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_VER_TYPE] = 0x67612a2au;
        regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_GHWPARAMS1] = (1u << 15);  // 1 event buffer
        regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_GHWPARAMS3] = (16u << 12) | (8u << 18);  // 16 EPs, 8 IN EPs
        regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_GCTL] = (TB376FC_DWC3_GCTL_PRTCAP_DEVICE << 12);
        regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DSTS] = TB376FC_DWC3_DSTS_DEVCTRLHLT | TB376FC_DWC3_DSTS_HIGHSPEED;
    }

    void addDma(uint64_t phys, uint8_t *virt, uint32_t bytes) {
        dmaRegions.push_back({ phys, virt, bytes });
    }

    uint8_t *physToVirt(uint64_t pa, uint32_t len) const {
        for (const auto &r : dmaRegions) {
            if (pa >= r.phys && pa + len <= r.phys + r.bytes) {
                return r.virt + (pa - r.phys);
            }
        }
        return nullptr;
    }

    void pushEvent(uint32_t rawEvt) {
        const uint64_t evtPa =
            (static_cast<uint64_t>(regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_GEVNTADRHI(0u)]) << 32) |
            static_cast<uint64_t>(regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_GEVNTADRLO(0u)]);
        const uint32_t evtSz = regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_GEVNTSIZ(0u)] & 0xffffu;
        uint8_t *buf = physToVirt(evtPa, evtSz);
        if (!buf || evtSz == 0u) {
            return;
        }
        writeLe32(buf + evtWriteOff, rawEvt);
        evtWriteOff = (evtWriteOff + 4u) % evtSz;
        regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_GEVNTCOUNT(0u)] += 4u;
    }

    void pushDeviceEvent(uint32_t devt, uint32_t info = 0u) {
        pushEvent(TB376FC_DWC3_EVENT_DEVT_BIT | ((devt & 0xfu) << 8) | ((info & 0x1ffu) << 16));
    }

    void pushEpEvent(uint32_t phyEp, uint32_t evtType, uint32_t evtStatus = 0u) {
        pushEvent(((phyEp & 0x1fu) << 1) | ((evtType & 0xfu) << 6) | ((evtStatus & 0xfu) << 12));
    }

    bool findAndPopBulk(uint32_t phyEp, MockBulkXfer *out) {
        for (auto it = activeBulk.begin(); it != activeBulk.end(); ++it) {
            if (it->phyEp == phyEp) {
                *out = *it;
                activeBulk.erase(it);
                return true;
            }
        }
        return false;
    }

    bool completeBulkIn(uint32_t phyEp, std::vector<uint8_t> *outCaptured) {
        MockBulkXfer xfer;
        if (!findAndPopBulk(phyEp, &xfer)) {
            return false;
        }
        uint8_t *trbMem = physToVirt(xfer.trbPhys, sizeof(Tb376fcDwc3Trb));
        uint8_t *bufMem = physToVirt(xfer.bufPhys, xfer.length);
        if (!trbMem || !bufMem) {
            return false;
        }
        if (outCaptured) {
            outCaptured->assign(bufMem, bufMem + xfer.length);
        }
        auto *trb = reinterpret_cast<Tb376fcDwc3Trb *>(trbMem);
        trb->size = 0u;  // 0 remaining, status=0
        trb->ctrl &= ~TB376FC_DWC3_TRB_HWO;
        pushEpEvent(phyEp, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        return true;
    }

    bool completeBulkOut(uint32_t phyEp, const uint8_t *hostData, uint32_t hostLen) {
        MockBulkXfer xfer;
        if (!findAndPopBulk(phyEp, &xfer)) {
            return false;
        }
        if (hostLen > xfer.length) {
            return false;
        }
        uint8_t *trbMem = physToVirt(xfer.trbPhys, sizeof(Tb376fcDwc3Trb));
        uint8_t *bufMem = physToVirt(xfer.bufPhys, xfer.length);
        if (!trbMem || !bufMem) {
            return false;
        }
        if (hostLen > 0u) {
            std::memcpy(bufMem, hostData, hostLen);
        }
        auto *trb = reinterpret_cast<Tb376fcDwc3Trb *>(trbMem);
        trb->size = (xfer.length - hostLen) & TB376FC_DWC3_TRB_SIZE_MASK;
        trb->ctrl &= ~TB376FC_DWC3_TRB_HWO;
        pushEpEvent(phyEp, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        return true;
    }

    static int read32(void *rawCtx, uint64_t pa, uint32_t *outVal) {
        auto *hw = static_cast<MockSm8735UsbHw *>(rawCtx);
        auto it = hw->regs.find(pa);
        *outVal = (it != hw->regs.end()) ? it->second : 0u;
        return 0;
    }

    static int write32(void *rawCtx, uint64_t pa, uint32_t val) {
        auto *hw = static_cast<MockSm8735UsbHw *>(rawCtx);
        hw->writeCount += 1u;

        if (pa == TB376FC_USB_DWC3_BASE + TB376FC_DWC3_GEVNTCOUNT(0u)) {
            uint32_t cur = hw->regs[pa];
            hw->regs[pa] = (val <= cur) ? (cur - val) : 0u;
            return 0;
        }
        if (pa == TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DCTL) {
            if ((val & TB376FC_DWC3_DCTL_CSFTRST) != 0u) {
                hw->evtWriteOff = 0u;
                hw->regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_GEVNTCOUNT(0u)] = 0u;
            }
            hw->regs[pa] = val & ~TB376FC_DWC3_DCTL_CSFTRST;
            if ((val & TB376FC_DWC3_DCTL_RUN_STOP) != 0u) {
                hw->regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DSTS] &= ~TB376FC_DWC3_DSTS_DEVCTRLHLT;
            } else {
                hw->regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DSTS] |= TB376FC_DWC3_DSTS_DEVCTRLHLT;
            }
            return 0;
        }
        if (pa >= TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DEPCMD(0u) &&
            pa <= TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DEPCMD(31u) &&
            ((pa - (TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DEPCMD(0u))) % 0x10u) == 0u) {
            const uint32_t phyEp = static_cast<uint32_t>((pa - (TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DEPCMD(0u))) / 0x10u);
            if (phyEp < 32u) {
                hw->depCmdCount[phyEp] += 1u;
            }
            const uint32_t op = val & 0xfu;
            uint32_t result = val & ~TB376FC_DWC3_DEPCMD_CMDACT;
            if (op == TB376FC_DWC3_DEPCMD_ENDTRANSFER) {
                hw->endTransferCount += 1u;
                hw->activeBulk.erase(
                    std::remove_if(hw->activeBulk.begin(), hw->activeBulk.end(),
                                   [phyEp](const MockBulkXfer &x) { return x.phyEp == phyEp; }),
                    hw->activeBulk.end());
            }
            if (op == TB376FC_DWC3_DEPCMD_STARTTRANSFER) {
                if (hw->failNextBulkStartTransfer &&
                    phyEp >= TB376FC_USB_PHY_EP_MUX_OUT && phyEp <= TB376FC_USB_PHY_EP_DBG_IN) {
                    hw->failNextBulkStartTransfer = false;
                    result |= (1u << TB376FC_DWC3_DEPCMD_STATUS_SHIFT);
                    hw->regs[pa] = result;
                    return 0;
                }
                const uint32_t rsc = (hw->nextRscIdx++ & 0x3fu) | 1u;
                result = (result & ~(TB376FC_DWC3_DEPCMD_PARAM_MASK << TB376FC_DWC3_DEPCMD_PARAM_SHIFT)) |
                         (rsc << TB376FC_DWC3_DEPCMD_PARAM_SHIFT);
                if (phyEp >= TB376FC_USB_PHY_EP_MUX_OUT && phyEp <= TB376FC_USB_PHY_EP_DBG_IN) {
                    const uint64_t trbPa =
                        (static_cast<uint64_t>(hw->regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DEPCMDPAR0(phyEp)]) << 32) |
                        static_cast<uint64_t>(hw->regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DEPCMDPAR1(phyEp)]);
                    uint8_t *trbMem = hw->physToVirt(trbPa, sizeof(Tb376fcDwc3Trb));
                    if (trbMem) {
                        const auto *trb = reinterpret_cast<const Tb376fcDwc3Trb *>(trbMem);
                        const uint64_t bufPa = (static_cast<uint64_t>(trb->bph) << 32) | trb->bpl;
                        const uint32_t len = trb->size & TB376FC_DWC3_TRB_SIZE_MASK;
                        hw->activeBulk.push_back({ phyEp, trbPa, bufPa, len });
                    }
                }
            }
            hw->regs[pa] = result;
            return 0;
        }
        hw->regs[pa] = val;
        return 0;
    }

    static void dsb(void * /*ctx*/) {}
    static void udelay(void * /*ctx*/, uint32_t /*usec*/) {}
    static void cacheFlush(void *rawCtx, void * /*va*/, uint64_t /*pa*/, size_t /*bytes*/) {
        static_cast<MockSm8735UsbHw *>(rawCtx)->cacheFlushCount += 1u;
    }

    Tb376fcDwc3Ops makeOps(bool withWrite = true) {
        Tb376fcDwc3Ops ops;
        std::memset(&ops, 0, sizeof(ops));
        ops.ctx = this;
        ops.read32 = read32;
        ops.write32 = withWrite ? write32 : nullptr;
        ops.dsb = dsb;
        ops.udelay = udelay;
        ops.cacheCleanInvalidate = cacheFlush;
        return ops;
    }
};

struct ActiveDwc3Fixture {
    MockSm8735UsbHw hw;
    Tb376fcDwc3Engine engine;
    alignas(64) uint8_t evtBuf[4096];
    alignas(64) uint8_t ctrlBuf[4096];
    static constexpr uint64_t kEvtPhys = UINT64_C(0x8c1000000);
    static constexpr uint64_t kCtrlPhys = UINT64_C(0x8c1001000);

    bool bringUpConfigured(bool enableDebugInterface = true, uint32_t connectSpeed = TB376FC_DWC3_DSTS_HIGHSPEED) {
        std::memset(evtBuf, 0, sizeof(evtBuf));
        std::memset(ctrlBuf, 0, sizeof(ctrlBuf));
        hw.addDma(kEvtPhys, evtBuf, sizeof(evtBuf));
        hw.addDma(kCtrlPhys, ctrlBuf, sizeof(ctrlBuf));

        Tb376fcDwc3DmaArena dma;
        dma.evtVirt = evtBuf;
        dma.evtPhys = kEvtPhys;
        dma.evtBytes = TB376FC_USB_EVT_BUF_DEFAULT_BYTES;
        dma.ctrlVirt = ctrlBuf;
        dma.ctrlPhys = kCtrlPhys;
        dma.ctrlBytes = TB376FC_USB_DMA_PAGE_BYTES;

        Tb376fcDwc3Config cfg;
        tb376fcDwc3DefaultConfig(&cfg);
        cfg.enableDebugInterface = enableDebugInterface;
        if (connectSpeed == TB376FC_DWC3_DSTS_SUPERSPEED || connectSpeed == TB376FC_DWC3_DSTS_SUPERSPEED_PLUS) {
            cfg.maxSpeed = TB376FC_DWC3_DCFG_SUPERSPEED;
        }
        Tb376fcDwc3Ops ops = hw.makeOps(true);
        if (tb376fcDwc3Start(&engine, &ops, &dma, &cfg) != TB376FC_USB_OK) {
            return false;
        }
        hw.regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DSTS] =
            (hw.regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DSTS] & ~TB376FC_DWC3_DSTS_CONNECTSPD_MASK) |
            (connectSpeed & TB376FC_DWC3_DSTS_CONNECTSPD_MASK);
        // Simulate host USBRST + CONNECTDONE
        hw.pushDeviceEvent(TB376FC_DWC3_DEVT_USBRST);
        hw.pushDeviceEvent(TB376FC_DWC3_DEVT_CONNECTDONE);
        uint32_t proc = 0u;
        if (tb376fcDwc3PollEvents(&engine, &proc) != TB376FC_USB_OK || !engine.connected) {
            return false;
        }
        // Simulate SET_CONFIGURATION(1) over EP0
        uint8_t setup[8] = { 0x00u, TB376FC_USB_REQ_SET_CONFIGURATION, 1u, 0u, 0u, 0u, 0u, 0u };
        std::memcpy(engine.ep0SetupVirt, setup, 8u);
        hw.pushEpEvent(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        hw.pushEpEvent(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERNOTREADY,
                       TB376FC_DWC3_DEPEVT_STATUS_CTRL_STATUS);
        hw.pushEpEvent(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        if (tb376fcDwc3PollEvents(&engine, &proc) != TB376FC_USB_OK || !engine.configured) {
            return false;
        }
        return true;
    }
};

static uint64_t gFakeClock = 1000000ull;
static uint64_t fakeClockFn(void * /*ctx*/) {
    gFakeClock += 1000ull;
    return gFakeClock;
}

// ============================================================================
// Test 1: DMA Bounds (36-bit) & Forbidden Physical Range Exclusions
// ============================================================================
static bool testDmaBoundsAndExclusions() {
    // Valid M6 High DRAM and 36-bit ceiling
    CHECK(tb376fcUsbDbgValidateDmaRange(UINT64_C(0x8c0004000), 4096ull, 64ull));
    CHECK(tb376fcUsbNcmValidateDmaRange(UINT64_C(0x9bfff0000), 16384ull, 64ull));
    CHECK(tb376fcUsbNcmValidateDmaRange(UINT64_C(0x0000000fffffe000), 8192ull, 64ull));

    // >36-bit physical address rejected
    CHECK(!tb376fcUsbDbgValidateDmaRange(UINT64_C(0x0000001000000000), 4096ull, 64ull));
    CHECK(!tb376fcUsbNcmValidateDmaRange(UINT64_C(0x0000000ffffffc00), 4096ull, 64ull));

    // Zero / misaligned / overflow rejected
    CHECK(!tb376fcUsbDbgValidateDmaRange(0ull, 4096ull, 64ull));
    CHECK(!tb376fcUsbNcmValidateDmaRange(UINT64_C(0x8c0004004), 4096ull, 64ull));
    CHECK(!tb376fcUsbNcmValidateDmaRange(UINT64_C(0x8c0004000), 0ull, 64ull));

    // Hard refusal of disp_rdump_region [0xfc800000, 0xfd000000)
    CHECK(!tb376fcUsbDbgValidateDmaRange(UINT64_C(0xfc800000), 4096ull, 64ull));
    CHECK(!tb376fcUsbDbgValidateDmaRange(UINT64_C(0xfcc00000), 4096ull, 64ull));
    CHECK(!tb376fcUsbNcmValidateDmaRange(UINT64_C(0xfc7ff000), 8192ull, 64ull));
    CHECK(!tb376fcUsbNcmValidateDmaRange(UINT64_C(0xfcfff000), 8192ull, 64ull));
    // Adjacent right outside disp_rdump is permitted
    CHECK(tb376fcUsbNcmValidateDmaRange(UINT64_C(0xfc7ff000), 4096ull, 64ull));
    CHECK(tb376fcUsbNcmValidateDmaRange(UINT64_C(0xfd000000), 4096ull, 64ull));

    // Hard refusal of High-DRAM reserved top [0x9f4110000, 0xa00000000)
    CHECK(!tb376fcUsbDbgValidateDmaRange(UINT64_C(0x9f4110000), 4096ull, 64ull));
    CHECK(!tb376fcUsbDbgValidateDmaRange(UINT64_C(0x9f8000000), 4096ull, 64ull));
    CHECK(!tb376fcUsbNcmValidateDmaRange(UINT64_C(0x9f410f000), 8192ull, 64ull));
    CHECK(!tb376fcUsbNcmValidateDmaRange(UINT64_C(0x9fffff000), 4096ull, 64ull));
    CHECK(tb376fcUsbNcmValidateDmaRange(UINT64_C(0x9f410f000), 4096ull, 64ull));

    // Init APIs must reject forbidden DMA ranges fail-closed
    uint8_t ring[256];
    uint8_t bufA[4096];
    uint8_t bufB[4096];
    Tb376fcUsbDbgSession dbg;
    CHECK(tb376fcUsbDbgInit(&dbg, ring, sizeof(ring), bufA, UINT64_C(0xfc800000), 512u, bufB, UINT64_C(0x8c2000000), 512u) ==
          TB376FC_USBDBG_ERR_DMA_BOUNDS);
    CHECK(tb376fcUsbDbgInit(&dbg, ring, sizeof(ring), bufA, UINT64_C(0x8c2000000), 512u, bufB, UINT64_C(0x9f4110000), 512u) ==
          TB376FC_USBDBG_ERR_DMA_BOUNDS);

    Tb376fcUsbNcmEngine ncm;
    CHECK(tb376fcUsbNcmInit(&ncm, bufA, UINT64_C(0xfc900000), 4096u, bufB, UINT64_C(0x8c2000000), 4096u) ==
          TB376FC_USBNCM_ERR_DMA_BOUNDS);
    CHECK(tb376fcUsbNcmInit(&ncm, bufA, UINT64_C(0x8c2000000), 4096u, bufB, UINT64_C(0x9f5000000), 4096u) ==
          TB376FC_USBNCM_ERR_DMA_BOUNDS);
    return true;
}

// ============================================================================
// Test 2: Fail-Closed Default & Strictly RO Probe (0 MMIO Writes + CB_FSR Mask)
// ============================================================================
static bool testFailClosedAndRoProbe() {
    // Host-test kernel entrypoints fail closed OFF
    CHECK(tb376fc_usb_dbg_probe() == TB376FC_USBDBG_ERR_DISABLED);
    CHECK(tb376fc_usb_dbg_start() == TB376FC_USBDBG_ERR_DISABLED);
    CHECK(tb376fc_usb_ncm_probe() == TB376FC_USBNCM_ERR_DISABLED);
    CHECK(tb376fc_usb_ncm_start() == TB376FC_USBNCM_ERR_DISABLED);

    MockSm8735UsbHw hw;
    // Pass write32 != nullptr intentionally to prove RO probes strip it and issue 0 MMIO writes!
    Tb376fcDwc3Ops opsWithTrapWrite = hw.makeOps(true);

    Tb376fcUsbDbgProbeResult dbgProbe;
    CHECK(tb376fcUsbDbgProbeReadOnly(&opsWithTrapWrite, &dbgProbe) == TB376FC_USBDBG_OK);
    CHECK(hw.writeCount == 0u);
    CHECK(dbgProbe.smmuCbFsrClean);  // CB_FSR == 0x400 (FSR_FORMAT bit 10) MUST be clean!
    CHECK(dbgProbe.debugEndpointsPresent);
    CHECK(dbgProbe.readyForActive);

    Tb376fcUsbNcmProbeResult ncmProbe;
    CHECK(tb376fcUsbNcmProbeReadOnly(&opsWithTrapWrite, &ncmProbe) == TB376FC_USBNCM_OK);
    CHECK(hw.writeCount == 0u);
    CHECK(ncmProbe.smmuCbFsrClean);
    CHECK(ncmProbe.bulkEndpointsPresent);
    CHECK(ncmProbe.readyForActive);
    CHECK(ncmProbe.abi.ioUsbDevCtrlTotalSlots == 242u);

    // Inject real SMMU Translation Fault (bit 1 = 0x2) alongside permanent bit 10 (0x400) -> 0x402
    hw.regs[hw.smmuCbBase(MockSm8735UsbHw::kUsbBank) + TB376FC_USB_SMMU_CB_FSR_OFF] = 0x402u;
    CHECK(tb376fcUsbDbgProbeReadOnly(&opsWithTrapWrite, &dbgProbe) == TB376FC_USBDBG_ERR_SMMU_FAULT);
    CHECK(!dbgProbe.smmuCbFsrClean && !dbgProbe.readyForActive && hw.writeCount == 0u);
    CHECK(tb376fcUsbNcmProbeReadOnly(&opsWithTrapWrite, &ncmProbe) == TB376FC_USBNCM_ERR_SMMU_FAULT);
    CHECK(!ncmProbe.smmuCbFsrClean && !ncmProbe.readyForActive && hw.writeCount == 0u);

    // Explicit readOnlyMode guard on active objects
    uint8_t ring[256], bufA[4096], bufB[4096];
    Tb376fcUsbDbgSession dbg;
    CHECK(tb376fcUsbDbgInit(&dbg, ring, sizeof(ring), bufA, UINT64_C(0x8c2000000), 512u,
                            bufB, UINT64_C(0x8c2001000), 512u) == TB376FC_USBDBG_OK);
    dbg.readOnlyMode = true;
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_ERR_READONLY);

    Tb376fcUsbNcmEngine ncm;
    CHECK(tb376fcUsbNcmInit(&ncm, bufA, UINT64_C(0x8c2002000), 4096u,
                            bufB, UINT64_C(0x8c2004000), 4096u) == TB376FC_USBNCM_OK);
    ncm.readOnlyMode = true;
    uint8_t dummyEth[60] = {};
    CHECK(tb376fcUsbNcmEnqueueTxFrame(&ncm, dummyEth, sizeof(dummyEth)) == TB376FC_USBNCM_ERR_READONLY);
    CHECK(tb376fcUsbNcmPoll(&ncm) == TB376FC_USBNCM_ERR_READONLY);
    return true;
}

// ============================================================================
// Test 3: Lock-Free Ring Buffer Wraparound, Drops, Contention & Panic Flag
// ============================================================================
static bool testLockFreeRingWraparound() {
    uint8_t storage[256];
    Tb376fcUsbDbgRing ring;
    CHECK(tb376fcUsbDbgRingInit(&ring, storage, 200u) == TB376FC_USBDBG_ERR_ARG);  // not power of 2
    CHECK(tb376fcUsbDbgRingInit(&ring, storage, 128u) == TB376FC_USBDBG_ERR_ARG);  // < 256
    CHECK(tb376fcUsbDbgRingInit(&ring, storage, 256u) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgRingUsed(&ring) == 0u && tb376fcUsbDbgRingFree(&ring) == 256u);

    // 20 iterations x 97 bytes = 1940 bytes across a 256-byte ring (>7 full wraps!)
    std::string expectedAll;
    std::string actualAll;
    uint8_t popBuf[128];
    for (int iter = 0; iter < 20; ++iter) {
        std::string chunk(97u, static_cast<char>('A' + (iter % 26)));
        chunk[0] = static_cast<char>('0' + (iter % 10));
        chunk[96] = '\n';
        CHECK(tb376fcUsbDbgRingWrite(&ring, reinterpret_cast<const uint8_t *>(chunk.data()),
                                     static_cast<uint32_t>(chunk.size())) == TB376FC_USBDBG_OK);
        expectedAll += chunk;

        // Pop 64 bytes on even iters, 128 on odd iters to exercise misaligned wrap edges
        uint32_t want = (iter % 2 == 0) ? 64u : 128u;
        uint32_t got = tb376fcUsbDbgRingPop(&ring, popBuf, want);
        actualAll.append(reinterpret_cast<const char *>(popBuf), got);
    }
    while (tb376fcUsbDbgRingUsed(&ring) > 0u) {
        uint32_t got = tb376fcUsbDbgRingPop(&ring, popBuf, sizeof(popBuf));
        actualAll.append(reinterpret_cast<const char *>(popBuf), got);
    }
    CHECK(actualAll == expectedAll);
    CHECK(ring.wrapCount >= 7u);
    CHECK(ring.droppedBytes == 0ull && ring.droppedWrites == 0ull);

    // Exact capacity fill + overfill drop check
    std::vector<uint8_t> fullPayload(256u, 0x5Au);
    CHECK(tb376fcUsbDbgRingWrite(&ring, fullPayload.data(), 256u) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgRingUsed(&ring) == 256u && tb376fcUsbDbgRingFree(&ring) == 0u);
    uint8_t extra[16] = { 1, 2, 3, 4 };
    CHECK(tb376fcUsbDbgRingWrite(&ring, extra, sizeof(extra)) == TB376FC_USBDBG_ERR_FULL);
    CHECK(ring.droppedBytes == 16ull && ring.droppedWrites == 1ull);

    // Bounded lock-free contention check (simulates IRQ preempting active writer -> never deadlocks)
    __atomic_store_n(&ring.writerClaim, 1u, __ATOMIC_RELEASE);
    CHECK(tb376fcUsbDbgRingWrite(&ring, extra, 8u) == TB376FC_USBDBG_ERR_BUSY);
    CHECK(ring.contendedDrops == 1ull && ring.droppedBytes == 24ull);
    __atomic_store_n(&ring.writerClaim, 0u, __ATOMIC_RELEASE);

    // Panic flag
    tb376fcUsbDbgRingMarkPanic(&ring);
    CHECK(__atomic_load_n(&ring.panicFlag, __ATOMIC_ACQUIRE) == 1u);
    return true;
}

// ============================================================================
// Test 4: Framed Debuglog (TDBG v1) Packetizer Encode/Decode & Rejection
// ============================================================================
static bool testDebugLogPacketizer() {
    const char *msg = "[tb376fc] hello live usb debuglog!";
    Tb376fcUsbDbgFrameHeader hdr = {};
    hdr.magic = TB376FC_USBDBG_MAGIC;
    hdr.version = TB376FC_USBDBG_PROTO_VERSION;
    hdr.type = TB376FC_USBDBG_PKT_LOG_DATA;
    hdr.level = TB376FC_USBDBG_LVL_INFO;
    hdr.flags = 0u;
    hdr.seq = 42u;
    hdr.timestamp = UINT64_C(0x1122334455667788);
    hdr.payloadLen = static_cast<uint16_t>(std::strlen(msg));

    uint8_t wire[512];
    uint32_t wireLen = 0u;
    CHECK(tb376fcUsbDbgEncodeFrame(&hdr, reinterpret_cast<const uint8_t *>(msg), wire, 16u, &wireLen) ==
          TB376FC_USBDBG_ERR_TOO_SMALL);
    CHECK(tb376fcUsbDbgEncodeFrame(&hdr, reinterpret_cast<const uint8_t *>(msg), wire, sizeof(wire), &wireLen) ==
          TB376FC_USBDBG_OK);
    CHECK(wireLen == TB376FC_USBDBG_HEADER_BYTES + hdr.payloadLen);

    Tb376fcUsbDbgFrameHeader dec = {};
    const uint8_t *pay = nullptr;
    uint32_t consumed = 0u;
    CHECK(tb376fcUsbDbgDecodeFrame(wire, wireLen, &dec, &pay, &consumed) == TB376FC_USBDBG_OK);
    CHECK(consumed == wireLen);
    CHECK(dec.seq == 42u && dec.timestamp == UINT64_C(0x1122334455667788) && dec.payloadLen == hdr.payloadLen);
    CHECK(std::memcmp(pay, msg, hdr.payloadLen) == 0);

    // Reject truncated header & truncated payload
    CHECK(tb376fcUsbDbgDecodeFrame(wire, 12u, &dec, &pay, &consumed) == TB376FC_USBDBG_ERR_MALFORMED);
    CHECK(tb376fcUsbDbgDecodeFrame(wire, wireLen - 1u, &dec, &pay, &consumed) == TB376FC_USBDBG_ERR_MALFORMED);

    // Reject bad CRC (payload bit flip & header bit flip)
    wire[wireLen - 1u] ^= 0x01u;
    CHECK(tb376fcUsbDbgDecodeFrame(wire, wireLen, &dec, &pay, &consumed) == TB376FC_USBDBG_ERR_BAD_CRC);
    wire[wireLen - 1u] ^= 0x01u;

    wire[8] ^= 0x80u;  // flip seq MSB
    CHECK(tb376fcUsbDbgDecodeFrame(wire, wireLen, &dec, &pay, &consumed) == TB376FC_USBDBG_ERR_BAD_CRC);
    wire[8] ^= 0x80u;

    // Reject bad magic, bad version, non-zero reserved
    wire[0] ^= 0x01u;
    CHECK(tb376fcUsbDbgDecodeFrame(wire, wireLen, &dec, &pay, &consumed) == TB376FC_USBDBG_ERR_MALFORMED);
    wire[0] ^= 0x01u;
    wire[4] = 99u;
    CHECK(tb376fcUsbDbgDecodeFrame(wire, wireLen, &dec, &pay, &consumed) == TB376FC_USBDBG_ERR_MALFORMED);
    wire[4] = TB376FC_USBDBG_PROTO_VERSION;
    wire[22] = 1u;
    CHECK(tb376fcUsbDbgDecodeFrame(wire, wireLen, &dec, &pay, &consumed) == TB376FC_USBDBG_ERR_MALFORMED);
    return true;
}

// ============================================================================
// Test 5: End-to-End Live USB Debuglog over Mock SM8735 DWC3 EP 0x02/0x82
// ============================================================================
static bool testLiveDebugLogOverDwc3() {
    ActiveDwc3Fixture f;
    CHECK(f.bringUpConfigured());
    f.engine.ncmDataAlt = 1u;  // Host SET_INTERFACE(IF3, alt=1) activates CDC-NCM data plane

    alignas(64) uint8_t dbgTx[512] = {};
    alignas(64) uint8_t dbgRx[512] = {};
    uint8_t ringStorage[512] = {};
    const uint64_t kDbgTxPhys = UINT64_C(0x8c1002000);
    const uint64_t kDbgRxPhys = UINT64_C(0x8c1002400);
    f.hw.addDma(kDbgTxPhys, dbgTx, sizeof(dbgTx));
    f.hw.addDma(kDbgRxPhys, dbgRx, sizeof(dbgRx));

    Tb376fcUsbDbgSession sess;
    CHECK(tb376fcUsbDbgInit(&sess, ringStorage, sizeof(ringStorage),
                            dbgTx, kDbgTxPhys, sizeof(dbgTx),
                            dbgRx, kDbgRxPhys, sizeof(dbgRx)) == TB376FC_USBDBG_OK);
    tb376fcUsbDbgSetTimestampHook(&sess, fakeClockFn, nullptr);

    // Log messages before attach (buffered) + force one overflow to verify DROP_NOTICE
    const char *m1 = "[boot] Lenovo Xiaoxin Pad Pro 13 (TB376FC) DWC3 debug online\n";
    CHECK(tb376fcUsbDbgWrite(&sess, TB376FC_USBDBG_LVL_INFO, m1, static_cast<uint32_t>(std::strlen(m1))) ==
          TB376FC_USBDBG_OK);
    std::string bigDrop(600u, 'X');
    CHECK(tb376fcUsbDbgWrite(&sess, TB376FC_USBDBG_LVL_INFO, bigDrop.data(),
                             static_cast<uint32_t>(bigDrop.size())) == TB376FC_USBDBG_ERR_FULL);

    CHECK(tb376fcUsbDbgAttachEngine(&sess, &f.engine, nullptr) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgPoll(&sess) == TB376FC_USBDBG_OK);
    CHECK(sess.rxArmed && sess.txInFlight);

    std::vector<uint8_t> rawCaptureStream;
    auto drainTxFrame = [&](Tb376fcUsbDbgFrameHeader *outHdr, std::vector<uint8_t> *outPayload) -> bool {
        std::vector<uint8_t> pkt;
        if (!f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &pkt)) {
            return false;
        }
        uint32_t proc = 0u;
        if (tb376fcDwc3PollEvents(&f.engine, &proc) != TB376FC_USB_OK) {
            return false;
        }
        const uint8_t *p = nullptr;
        uint32_t consumed = 0u;
        if (tb376fcUsbDbgDecodeFrame(pkt.data(), static_cast<uint32_t>(pkt.size()), outHdr, &p, &consumed) !=
            TB376FC_USBDBG_OK) {
            return false;
        }
        rawCaptureStream.insert(rawCaptureStream.end(), pkt.begin(), pkt.end());
        if (outPayload) {
            outPayload->assign(p, p + outHdr->payloadLen);
        }
        return true;
    };

    // Frame 1 must be DROP_NOTICE (600 bytes dropped)
    Tb376fcUsbDbgFrameHeader h1 = {};
    std::vector<uint8_t> p1;
    CHECK(drainTxFrame(&h1, &p1));
    CHECK(h1.type == TB376FC_USBDBG_PKT_DROP_NOTICE && h1.seq == 1u && p1.size() == 24u);

    // Frame 2 must auto-chain on completion and contain m1!
    Tb376fcUsbDbgFrameHeader h2 = {};
    std::vector<uint8_t> p2;
    CHECK(drainTxFrame(&h2, &p2));
    CHECK(h2.type == TB376FC_USBDBG_PKT_LOG_DATA && h2.seq == 2u);
    CHECK(std::string(p2.begin(), p2.end()) == m1);

    // Send CMD_PING from host over EP 0x02 OUT
    uint8_t cmdBuf[128];
    uint32_t cmdLen = 0u;
    Tb376fcUsbDbgFrameHeader pingHdr = {};
    pingHdr.magic = TB376FC_USBDBG_MAGIC;
    pingHdr.version = TB376FC_USBDBG_PROTO_VERSION;
    pingHdr.type = TB376FC_USBDBG_CMD_PING;
    pingHdr.seq = 1u;
    pingHdr.payloadLen = 4u;
    const uint8_t pingPay[4] = { 'T', 'E', 'S', 'T' };
    CHECK(tb376fcUsbDbgEncodeFrame(&pingHdr, pingPay, cmdBuf, sizeof(cmdBuf), &cmdLen) == TB376FC_USBDBG_OK);
    CHECK(f.hw.completeBulkOut(TB376FC_USB_PHY_EP_DBG_OUT, cmdBuf, cmdLen));
    uint32_t proc = 0u;
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);

    Tb376fcUsbDbgFrameHeader h3 = {};
    std::vector<uint8_t> p3;
    CHECK(drainTxFrame(&h3, &p3));
    CHECK(h3.type == TB376FC_USBDBG_PKT_CMD_REPLY && h3.seq == 3u);
    CHECK(std::string(p3.begin(), p3.end()) == "PONGTEST");

    // Send CMD_SET_LEVEL(WARN=4) and verify INFO is filtered while WARN passes
    Tb376fcUsbDbgFrameHeader lvlHdr = {};
    lvlHdr.magic = TB376FC_USBDBG_MAGIC;
    lvlHdr.version = TB376FC_USBDBG_PROTO_VERSION;
    lvlHdr.type = TB376FC_USBDBG_CMD_SET_LEVEL;
    lvlHdr.seq = 2u;
    lvlHdr.payloadLen = 1u;
    const uint8_t lvlPay[1] = { TB376FC_USBDBG_LVL_WARN };
    CHECK(tb376fcUsbDbgEncodeFrame(&lvlHdr, lvlPay, cmdBuf, sizeof(cmdBuf), &cmdLen) == TB376FC_USBDBG_OK);
    CHECK(f.hw.completeBulkOut(TB376FC_USB_PHY_EP_DBG_OUT, cmdBuf, cmdLen));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    Tb376fcUsbDbgFrameHeader h4 = {};
    std::vector<uint8_t> p4;
    CHECK(drainTxFrame(&h4, &p4));
    CHECK(h4.type == TB376FC_USBDBG_PKT_CMD_REPLY && p4.size() == 3u && p4[0] == 'O' && p4[1] == 'K' && p4[2] == 4u);

    CHECK(tb376fcUsbDbgWrite(&sess, TB376FC_USBDBG_LVL_INFO, "filtered", 8u) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgRingUsed(&sess.ring) == 0u);
    CHECK(tb376fcUsbDbgWrite(&sess, TB376FC_USBDBG_LVL_WARN, "warn-kept\n", 10u) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgPoll(&sess) == TB376FC_USBDBG_OK);
    Tb376fcUsbDbgFrameHeader h5 = {};
    std::vector<uint8_t> p5;
    CHECK(drainTxFrame(&h5, &p5));
    CHECK(std::string(p5.begin(), p5.end()) == "warn-kept\n");

    // Malformed garbage on EP 0x02 increments rxMalformed and re-arms cleanly
    const uint8_t garbage[8] = { 0xde, 0xad, 0xbe, 0xef, 1, 2, 3, 4 };
    CHECK(f.hw.completeBulkOut(TB376FC_USB_PHY_EP_DBG_OUT, garbage, sizeof(garbage)));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(sess.rxMalformed == 1ull && sess.rxArmed);

    // Emit raw capture file if requested by harness for host_usb_debuglog.py interop test
    if (const char *capPath = std::getenv("TB376FC_DBG_CAPTURE_OUT")) {
        FILE *fp = std::fopen(capPath, "wb");
        CHECK(fp != nullptr);
        CHECK(std::fwrite(rawCaptureStream.data(), 1u, rawCaptureStream.size(), fp) == rawCaptureStream.size());
        std::fclose(fp);
    }
    return true;
}

// ============================================================================
// Test 6: Ethernet Frame Encode / Decode, 802.1Q VLAN & Packet Filter
// ============================================================================
static bool testEthernetFramesAndFilter() {
    uint8_t devMac[6], hostMac[6];
    tb376fcUsbNcmDefaultMacs(devMac, hostMac);
    char hexMac[13];
    tb376fcUsbNcmFormatMacHex(devMac, hexMac);
    CHECK(std::strcmp(hexMac, "025442376FC1") == 0);

    const uint8_t ipv4Pay[20] = { 0x45, 0x00, 0x00, 0x14, 0x12, 0x34, 0x00, 0x00, 64, 17, 0, 0, 10, 0, 0, 1, 10, 0, 0, 2 };
    uint8_t frame[128];
    uint32_t frameLen = 0u;
    CHECK(tb376fcUsbNcmEthBuildFrame(devMac, hostMac, TB376FC_ETH_TYPE_IPV4, ipv4Pay, sizeof(ipv4Pay),
                                     true, frame, sizeof(frame), &frameLen) == TB376FC_USBNCM_OK);
    CHECK(frameLen == 60u);

    Tb376fcEthFrameView view;
    CHECK(tb376fcUsbNcmEthParseFrame(frame, frameLen, &view) == TB376FC_USBNCM_OK);
    CHECK(!view.hasVlan && view.etherType == TB376FC_ETH_TYPE_IPV4 && view.payloadLen == 46u);
    CHECK(std::memcmp(view.dstMac, devMac, 6u) == 0 && std::memcmp(view.srcMac, hostMac, 6u) == 0);
    CHECK(std::memcmp(view.payload, ipv4Pay, sizeof(ipv4Pay)) == 0);

    // 802.1Q VLAN frame parse
    uint8_t vlanFrame[64] = {};
    std::memcpy(vlanFrame + 0, devMac, 6u);
    std::memcpy(vlanFrame + 6, hostMac, 6u);
    vlanFrame[12] = 0x81u; vlanFrame[13] = 0x00u;  // 802.1Q
    vlanFrame[14] = 0x00u; vlanFrame[15] = 0x2Au;  // VID = 42
    vlanFrame[16] = 0x86u; vlanFrame[17] = 0xDDu;  // IPv6
    CHECK(tb376fcUsbNcmEthParseFrame(vlanFrame, sizeof(vlanFrame), &view) == TB376FC_USBNCM_OK);
    CHECK(view.hasVlan && view.vlanTci == 0x002Au && view.etherType == TB376FC_ETH_TYPE_IPV6 && view.payloadLen == 46u);

    // Malformed runt frames rejected
    CHECK(tb376fcUsbNcmEthParseFrame(vlanFrame, 13u, &view) == TB376FC_USBNCM_ERR_MALFORMED);
    CHECK(tb376fcUsbNcmEthParseFrame(vlanFrame, 16u, &view) == TB376FC_USBNCM_ERR_MALFORMED);

    // Packet filter behavior
    const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
    const uint8_t mcast[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0xfb };
    const uint8_t foreign[6] = { 0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0xee };

    CHECK(tb376fcUsbNcmEthFilterAccepts(TB376FC_NCM_PKT_FILTER_DEFAULT, devMac, devMac));
    CHECK(tb376fcUsbNcmEthFilterAccepts(TB376FC_NCM_PKT_FILTER_DEFAULT, devMac, bcast));
    CHECK(!tb376fcUsbNcmEthFilterAccepts(TB376FC_NCM_PKT_FILTER_DEFAULT, devMac, mcast));
    CHECK(!tb376fcUsbNcmEthFilterAccepts(TB376FC_NCM_PKT_FILTER_DEFAULT, devMac, foreign));
    CHECK(tb376fcUsbNcmEthFilterAccepts(TB376FC_NCM_PKT_FILTER_ALL_MULTICAST, devMac, mcast));
    CHECK(tb376fcUsbNcmEthFilterAccepts(TB376FC_NCM_PKT_FILTER_PROMISCUOUS, devMac, foreign));
    return true;
}

// ============================================================================
// Test 7: CDC-NCM NTB16 Multi-Datagram Pack / Unpack (NCM0, NCM1, Alignment, Chained NDP)
// ============================================================================
struct CollectedFrames {
    std::vector<std::vector<uint8_t>> frames;
    uint16_t lastSeq = 0u;
    static void cb(void *ctx, const uint8_t *frame, uint32_t frameLen, uint16_t seq) {
        auto *c = static_cast<CollectedFrames *>(ctx);
        c->frames.emplace_back(frame, frame + frameLen);
        c->lastSeq = seq;
    }
};

static bool testNtb16MultiDatagramRoundtrip() {
    uint8_t devMac[6], hostMac[6];
    tb376fcUsbNcmDefaultMacs(devMac, hostMac);

    // Prepare 10 distinct Ethernet frames of varying lengths (60..300 bytes)
    std::vector<std::vector<uint8_t>> srcFrames;
    for (uint32_t i = 0u; i < 10u; ++i) {
        std::vector<uint8_t> pay(46u + i * 23u);
        for (size_t j = 0u; j < pay.size(); ++j) {
            pay[j] = static_cast<uint8_t>((i * 31u + j * 7u) & 0xffu);
        }
        uint8_t buf[512];
        uint32_t flen = 0u;
        CHECK(tb376fcUsbNcmEthBuildFrame(devMac, hostMac, TB376FC_ETH_TYPE_IPV4,
                                         pay.data(), static_cast<uint32_t>(pay.size()),
                                         false, buf, sizeof(buf), &flen) == TB376FC_USBNCM_OK);
        srcFrames.emplace_back(buf, buf + flen);
    }

    // Test both NCM0 (no CRC) and NCM1 (IEEE CRC-32) with non-zero remainder (div=4, rem=2, align=8)
    for (int mode = 0; mode < 2; ++mode) {
        const bool crcMode = (mode == 1);
        Tb376fcNcmNtbParams params;
        tb376fcUsbNcmDefaultParams(&params, 8192u);
        params.ndpInDivisor = 4u;
        params.ndpInPayloadRemainder = 2u;
        params.ndpInAlignment = 8u;

        std::vector<uint8_t> ntb(8192u, 0xCCu);
        Tb376fcNcmTxBuilder tx;
        CHECK(tb376fcUsbNcmTxBegin(&tx, ntb.data(), static_cast<uint32_t>(ntb.size()), &params,
                                   8192u, TB376FC_ETH_DEFAULT_MAX_FRAME_LEN,
                                   static_cast<uint16_t>(0x100u + mode), crcMode) == TB376FC_USBNCM_OK);
        for (const auto &fr : srcFrames) {
            CHECK(tb376fcUsbNcmTxAddDatagram(&tx, fr.data(), static_cast<uint32_t>(fr.size())) == TB376FC_USBNCM_OK);
        }
        // Verify exact alignment constraint (offset % 4 == 2) on every packed datagram
        for (uint16_t i = 0u; i < tx.datagramCount; ++i) {
            CHECK((tx.entries[i].offset % 4u) == 2u);
        }
        uint32_t ntbLen = 0u;
        bool needsZlp = false;
        CHECK(tb376fcUsbNcmTxFinalize(&tx, 512u, &ntbLen, &needsZlp) == TB376FC_USBNCM_OK);
        const uint16_t ndpOff = readLe16(ntb.data() + 10u);
        CHECK((ndpOff % 8u) == 0u);
        CHECK(needsZlp == ((ntbLen % 512u) == 0u && ntbLen < 8192u));

        CollectedFrames rx;
        Tb376fcNcmUnpackInfo info = {};
        CHECK(tb376fcUsbNcmUnpackNtb16(ntb.data(), ntbLen, TB376FC_ETH_DEFAULT_MAX_FRAME_LEN,
                                       CollectedFrames::cb, &rx, &info) == TB376FC_USBNCM_OK);
        CHECK(info.sequence == static_cast<uint16_t>(0x100u + mode));
        CHECK(info.blockLength == ntbLen && info.ndpCount == 1u && info.datagramCount == 10u);
        CHECK(info.crcUsed == crcMode);
        CHECK(rx.frames.size() == srcFrames.size());
        for (size_t i = 0u; i < srcFrames.size(); ++i) {
            CHECK(rx.frames[i] == srcFrames[i]);
        }
    }

    // Chained NDP16 decode test (NDP #1 before datagrams -> wNextNdpIndex -> NDP #2 after datagrams)
    std::vector<uint8_t> chained(512u, 0u);
    const uint16_t ndp1Off = 16u;
    const uint16_t d1Off = 40u;
    const uint16_t d2Off = 120u;
    const uint16_t ndp2Off = 224u;
    const uint16_t totalBlock = 240u;
    std::memcpy(chained.data() + d1Off, srcFrames[0].data(), srcFrames[0].size());
    std::memcpy(chained.data() + d2Off, srcFrames[1].data(), srcFrames[1].size());
    writeLe32(chained.data() + 0u, TB376FC_NCM_NTH16_SIG);
    writeLe16(chained.data() + 4u, 12u);
    writeLe16(chained.data() + 6u, 77u);
    writeLe16(chained.data() + 8u, totalBlock);
    writeLe16(chained.data() + 10u, ndp1Off);

    writeLe32(chained.data() + ndp1Off + 0u, TB376FC_NCM_NDP16_NOCRC_SIG);
    writeLe16(chained.data() + ndp1Off + 4u, 16u);
    writeLe16(chained.data() + ndp1Off + 6u, ndp2Off);
    writeLe16(chained.data() + ndp1Off + 8u, d1Off);
    writeLe16(chained.data() + ndp1Off + 10u, static_cast<uint16_t>(srcFrames[0].size()));
    writeLe16(chained.data() + ndp1Off + 12u, 0u);
    writeLe16(chained.data() + ndp1Off + 14u, 0u);

    writeLe32(chained.data() + ndp2Off + 0u, TB376FC_NCM_NDP16_NOCRC_SIG);
    writeLe16(chained.data() + ndp2Off + 4u, 16u);
    writeLe16(chained.data() + ndp2Off + 6u, 0u);
    writeLe16(chained.data() + ndp2Off + 8u, d2Off);
    writeLe16(chained.data() + ndp2Off + 10u, static_cast<uint16_t>(srcFrames[1].size()));
    writeLe16(chained.data() + ndp2Off + 12u, 0u);
    writeLe16(chained.data() + ndp2Off + 14u, 0u);

    CollectedFrames rxChain;
    Tb376fcNcmUnpackInfo cinfo = {};
    CHECK(tb376fcUsbNcmUnpackNtb16(chained.data(), totalBlock, TB376FC_ETH_DEFAULT_MAX_FRAME_LEN,
                                   CollectedFrames::cb, &rxChain, &cinfo) == TB376FC_USBNCM_OK);
    CHECK(cinfo.ndpCount == 2u && cinfo.datagramCount == 2u && rxChain.frames.size() == 2u);
    CHECK(rxChain.frames[0] == srcFrames[0] && rxChain.frames[1] == srcFrames[1]);
    return true;
}

// ============================================================================
// Test 8: Adversarial / Malformed NTB16 Rejection & Atomic CRC Verification
// ============================================================================
static bool testMalformedNtb16Rejection() {
    uint8_t devMac[6], hostMac[6];
    tb376fcUsbNcmDefaultMacs(devMac, hostMac);
    uint8_t eth1[64] = {}, eth2[64] = {};
    uint32_t e1Len = 0u, e2Len = 0u;
    const uint8_t p1[20] = { 1, 2, 3 };
    const uint8_t p2[20] = { 4, 5, 6 };
    CHECK(tb376fcUsbNcmEthBuildFrame(devMac, hostMac, TB376FC_ETH_TYPE_IPV4, p1, 20u, true, eth1, 64u, &e1Len) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmEthBuildFrame(devMac, hostMac, TB376FC_ETH_TYPE_IPV4, p2, 20u, true, eth2, 64u, &e2Len) == TB376FC_USBNCM_OK);

    Tb376fcNcmNtbParams params;
    tb376fcUsbNcmDefaultParams(&params, 4096u);
    std::vector<uint8_t> goodNtb(4096u, 0u);
    Tb376fcNcmTxBuilder tx;
    CHECK(tb376fcUsbNcmTxBegin(&tx, goodNtb.data(), 4096u, &params, 4096u, 1514u, 1u, true) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmTxAddDatagram(&tx, eth1, e1Len) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmTxAddDatagram(&tx, eth2, e2Len) == TB376FC_USBNCM_OK);
    uint32_t goodLen = 0u;
    CHECK(tb376fcUsbNcmTxFinalize(&tx, 512u, &goodLen, nullptr) == TB376FC_USBNCM_OK);
    const uint16_t ndpOff = readLe16(goodNtb.data() + 10u);

    auto expectFail = [&](const std::vector<uint8_t> &buf, uint32_t rxLen, int expectedRc) -> bool {
        CollectedFrames rx;
        const int rc = tb376fcUsbNcmUnpackNtb16(buf.data(), rxLen, 1514u, CollectedFrames::cb, &rx, nullptr);
        return rc == expectedRc && rx.frames.empty();
    };

    // 1. Truncated buffer
    CHECK(expectFail(goodNtb, 20u, TB376FC_USBNCM_ERR_MALFORMED));
    // 2. Bad NTH16 signature
    { auto b = goodNtb; b[0] ^= 1u; CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    // 3. Wrong wHeaderLength
    { auto b = goodNtb; writeLe16(b.data() + 4u, 16u); CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    // 4. wBlockLength > rxBytes
    { auto b = goodNtb; writeLe16(b.data() + 8u, static_cast<uint16_t>(goodLen + 4u)); CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    // 5. Misaligned / overlapping wNdpIndex
    { auto b = goodNtb; writeLe16(b.data() + 10u, 8u); CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    { auto b = goodNtb; writeLe16(b.data() + 10u, static_cast<uint16_t>(ndpOff + 2u)); CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    // 6. Bad NDP16 signature
    { auto b = goodNtb; b[ndpOff + 3u] = '9'; CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    // 7. Self-looping wNextNdpIndex (infinite loop DoS defense!)
    { auto b = goodNtb; writeLe16(b.data() + ndpOff + 6u, ndpOff); CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    // 8. Missing null terminator
    { auto b = goodNtb; writeLe16(b.data() + ndpOff + 16u, 12u); writeLe16(b.data() + ndpOff + 18u, 64u); CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    // 9. Half-null entry (idx=0, len=60)
    { auto b = goodNtb; writeLe16(b.data() + ndpOff + 8u, 0u); CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    // 10. Datagram overlapping NTH16 (idx=4) or overlapping NDP16 table
    { auto b = goodNtb; writeLe16(b.data() + ndpOff + 8u, 4u); CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    { auto b = goodNtb; writeLe16(b.data() + ndpOff + 8u, static_cast<uint16_t>(ndpOff - 4u)); CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    // 11. uint16 overflow in datagram offset + length
    { auto b = goodNtb; writeLe16(b.data() + ndpOff + 8u, 0xfff0u); writeLe16(b.data() + ndpOff + 10u, 64u); CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    // 12. Runt Ethernet frame (< 14 bytes after stripping 4-byte CRC)
    { auto b = goodNtb; writeLe16(b.data() + ndpOff + 10u, 12u); CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_MALFORMED)); }
    // 13. Bad NCM1 CRC-32 on 2nd datagram must reject atomically and deliver ZERO frames!
    {
        auto b = goodNtb;
        const uint16_t d2Off = readLe16(b.data() + ndpOff + 12u);
        b[d2Off + 10u] ^= 0x55u;
        CHECK(expectFail(b, goodLen, TB376FC_USBNCM_ERR_BAD_CRC));
    }
    return true;
}

// ============================================================================
// Test 9: CDC-NCM Class Control Requests, Descriptors, Notifications & 24A446 ABI
// ============================================================================
static bool testNcmControlRequestsAndAbi() {
    alignas(64) uint8_t txBuf[4096] = {};
    alignas(64) uint8_t rxBuf[4096] = {};
    Tb376fcUsbNcmEngine ncm;
    CHECK(tb376fcUsbNcmInit(&ncm, txBuf, UINT64_C(0x8c3000000), sizeof(txBuf),
                            rxBuf, UINT64_C(0x8c3002000), sizeof(rxBuf)) == TB376FC_USBNCM_OK);

    uint8_t inBuf[64] = {};
    uint32_t inLen = 0u;

    // GET_NTB_PARAMETERS
    Tb376fcUsbSetupPacket s = { 0xA1u, TB376FC_NCM_REQ_GET_NTB_PARAMETERS, 0u, 0u, 28u };
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, nullptr, 0u, inBuf, sizeof(inBuf), &inLen) == TB376FC_USBNCM_OK);
    CHECK(inLen == 28u && readLe16(inBuf) == 28u && readLe16(inBuf + 2u) == 0x0001u && readLe32(inBuf + 4u) == 4096u);

    // GET/SET_NTB_FORMAT (NTB16 accepted, NTB32 rejected)
    s = { 0x21u, TB376FC_NCM_REQ_SET_NTB_FORMAT, 0x0001u, 0u, 0u };
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, nullptr, 0u, nullptr, 0u, nullptr) == TB376FC_USBNCM_ERR_UNSUPPORTED);
    s.wValue = 0x0000u;
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, nullptr, 0u, nullptr, 0u, nullptr) == TB376FC_USBNCM_OK);
    s = { 0xA1u, TB376FC_NCM_REQ_GET_NTB_FORMAT, 0u, 0u, 2u };
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, nullptr, 0u, inBuf, sizeof(inBuf), &inLen) == TB376FC_USBNCM_OK);
    CHECK(inLen == 2u && readLe16(inBuf) == 0u);

    // SET/GET_NTB_INPUT_SIZE
    uint8_t szOut[4];
    writeLe32(szOut, 2048u);
    s = { 0x21u, TB376FC_NCM_REQ_SET_NTB_INPUT_SIZE, 0u, 0u, 4u };
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, szOut, 4u, nullptr, 0u, nullptr) == TB376FC_USBNCM_OK);
    CHECK(ncm.activeNtbInSize == 2048u);
    writeLe32(szOut, 1024u);  // below 2048 minimum rejected
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, szOut, 4u, nullptr, 0u, nullptr) == TB376FC_USBNCM_ERR_ARG);
    writeLe32(szOut, 8192u);  // above buffer max rejected
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, szOut, 4u, nullptr, 0u, nullptr) == TB376FC_USBNCM_ERR_ARG);

    // SET/GET_CRC_MODE
    s = { 0x21u, TB376FC_NCM_REQ_SET_CRC_MODE, 1u, 0u, 0u };
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, nullptr, 0u, nullptr, 0u, nullptr) == TB376FC_USBNCM_OK);
    CHECK(ncm.crcEnabled);
    s = { 0xA1u, TB376FC_NCM_REQ_GET_CRC_MODE, 0u, 0u, 2u };
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, nullptr, 0u, inBuf, sizeof(inBuf), &inLen) == TB376FC_USBNCM_OK);
    CHECK(inLen == 2u && readLe16(inBuf) == 1u);

    // SET/GET_NET_ADDRESS (reject multicast & zero MAC; accept valid locally-administered MAC)
    const uint8_t mcastMac[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0x01 };
    const uint8_t validMac[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
    s = { 0x21u, TB376FC_NCM_REQ_SET_NET_ADDRESS, 0u, 0u, 6u };
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, mcastMac, 6u, nullptr, 0u, nullptr) == TB376FC_USBNCM_ERR_ARG);
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, validMac, 6u, nullptr, 0u, nullptr) == TB376FC_USBNCM_OK);
    s = { 0xA1u, TB376FC_NCM_REQ_GET_NET_ADDRESS, 0u, 0u, 6u };
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, nullptr, 0u, inBuf, sizeof(inBuf), &inLen) == TB376FC_USBNCM_OK);
    CHECK(inLen == 6u && std::memcmp(inBuf, validMac, 6u) == 0);

    // SET_MAX_DATAGRAM_SIZE & SET_ETHERNET_PACKET_FILTER
    uint8_t mds[2];
    writeLe16(mds, 1518u);
    s = { 0x21u, TB376FC_NCM_REQ_SET_MAX_DATAGRAM_SIZE, 0u, 0u, 2u };
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, mds, 2u, nullptr, 0u, nullptr) == TB376FC_USBNCM_OK);
    CHECK(ncm.activeMaxDatagramSize == 1518u);
    s = { 0x21u, TB376FC_NCM_REQ_SET_ETH_PKT_FILTER, TB376FC_NCM_PKT_FILTER_PROMISCUOUS, 0u, 0u };
    CHECK(tb376fcUsbNcmHandleControlRequest(&ncm, &s, nullptr, 0u, nullptr, 0u, nullptr) == TB376FC_USBNCM_OK);
    CHECK(ncm.packetFilter == TB376FC_NCM_PKT_FILTER_PROMISCUOUS);

    // CDC-NCM Config Descriptor (HS + SS) & Notifications
    uint8_t desc[128] = {};
    const uint32_t hsLen = tb376fcUsbNcmBuildConfigDescriptor(512u, false, 6u, desc, sizeof(desc));
    CHECK(hsLen > 60u && desc[0] == 9u && desc[1] == TB376FC_USB_DT_CONFIG && readLe16(desc + 2u) == hsLen);
    const uint32_t ssLen = tb376fcUsbNcmBuildConfigDescriptor(1024u, true, 6u, desc, sizeof(desc));
    CHECK(ssLen == hsLen + 12u && readLe16(desc + 2u) == ssLen);

    uint8_t notif[16] = {};
    uint32_t nLen = 0u;
    CHECK(tb376fcUsbNcmBuildLinkNotification(0u, true, notif, sizeof(notif), &nLen) == TB376FC_USBNCM_OK);
    CHECK(nLen == 8u && notif[1] == TB376FC_NCM_NOTIFY_NETWORK_CONNECTION && readLe16(notif + 2u) == 1u);
    CHECK(tb376fcUsbNcmBuildSpeedNotification(0u, 480000000u, 480000000u, notif, sizeof(notif), &nLen) == TB376FC_USBNCM_OK);
    CHECK(nLen == 16u && notif[1] == TB376FC_NCM_NOTIFY_SPEED_CHANGE && readLe32(notif + 8u) == 480000000u);

    // 24A446 ABI Metadata sanity
    Tb376fcUsbNcm24A446Abi abi;
    tb376fcUsbNcmGet24A446Abi(&abi);
    CHECK(abi.collectionSlide == UINT64_C(0x1f000000000));
    CHECK(abi.ioUsbDevCtrlInstanceSize == 0x448u && abi.ioUsbDevCtrlTotalSlots == 242u && abi.ioUsbDevCtrlPureSlots == 18u);
    CHECK(abi.appleNcm11CtrlTotalSlots == 180u && abi.appleNcm11DataTotalSlots == 255u);
    CHECK(std::strcmp(abi.configTypeNcmBringup, "ncmBringup") == 0);
    CHECK(std::strcmp(abi.funcNcmControl, "AppleUSBNCMControl") == 0);
    CHECK(std::strcmp(abi.funcNcmData, "AppleUSBNCMData") == 0);
    return true;
}

// ============================================================================
// Test 10: Simultaneous USB-NCM (EP 0x01/0x81) + DebugLog (EP 0x02/0x82) + SMMU Fault Quiesce
// ============================================================================
static bool testCoexistenceAndSmmuFaultQuiesce() {
    ActiveDwc3Fixture f;
    CHECK(f.bringUpConfigured());
    f.engine.ncmDataAlt = 1u;  // Host SET_INTERFACE(IF3, alt=1) activates CDC-NCM data plane

    alignas(64) uint8_t ncmTx[4096] = {};
    alignas(64) uint8_t ncmRx[4096] = {};
    alignas(64) uint8_t dbgTx[512] = {};
    alignas(64) uint8_t dbgRx[512] = {};
    uint8_t dbgRing[1024] = {};

    const uint64_t kNcmTxPa = UINT64_C(0x8c4000000);
    const uint64_t kNcmRxPa = UINT64_C(0x8c4002000);
    const uint64_t kDbgTxPa = UINT64_C(0x8c4004000);
    const uint64_t kDbgRxPa = UINT64_C(0x8c4005000);
    f.hw.addDma(kNcmTxPa, ncmTx, sizeof(ncmTx));
    f.hw.addDma(kNcmRxPa, ncmRx, sizeof(ncmRx));
    f.hw.addDma(kDbgTxPa, dbgTx, sizeof(dbgTx));
    f.hw.addDma(kDbgRxPa, dbgRx, sizeof(dbgRx));

    Tb376fcUsbBulkRouter router;
    tb376fcUsbBulkRouterInit(&router);

    Tb376fcUsbNcmEngine ncm;
    CHECK(tb376fcUsbNcmInit(&ncm, ncmTx, kNcmTxPa, sizeof(ncmTx), ncmRx, kNcmRxPa, sizeof(ncmRx)) == TB376FC_USBNCM_OK);
    CollectedFrames rxDelivered;
    tb376fcUsbNcmSetRxCallback(&ncm, CollectedFrames::cb, &rxDelivered);
    CHECK(tb376fcUsbNcmAttachEngine(&ncm, &f.engine, &router) == TB376FC_USBNCM_OK);

    Tb376fcUsbDbgSession dbg;
    CHECK(tb376fcUsbDbgInit(&dbg, dbgRing, sizeof(dbgRing), dbgTx, kDbgTxPa, sizeof(dbgTx),
                            dbgRx, kDbgRxPa, sizeof(dbgRx)) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgAttachEngine(&dbg, &f.engine, &router) == TB376FC_USBDBG_OK);

    // Queue 2 Ethernet frames on NCM + 1 log line on DebugLog simultaneously
    uint8_t devMac[6], hostMac[6];
    tb376fcUsbNcmDefaultMacs(devMac, hostMac);
    uint8_t ethA[64], ethB[64];
    uint32_t ethALen = 0u, ethBLen = 0u;
    const uint8_t payloadA[12] = { 'A', 'R', 'P', '1' };
    const uint8_t payloadB[12] = { 'I', 'P', 'V', '4' };
    CHECK(tb376fcUsbNcmEthBuildFrame(hostMac, devMac, TB376FC_ETH_TYPE_ARP, payloadA, 12u, true, ethA, 64u, &ethALen) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmEthBuildFrame(hostMac, devMac, TB376FC_ETH_TYPE_IPV4, payloadB, 12u, true, ethB, 64u, &ethBLen) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmEnqueueTxFrame(&ncm, ethA, ethALen) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmEnqueueTxFrame(&ncm, ethB, ethBLen) == TB376FC_USBNCM_OK);

    const char *logMsg = "[coexist] ncm+dbg active\n";
    CHECK(tb376fcUsbDbgWrite(&dbg, TB376FC_USBDBG_LVL_INFO, logMsg, static_cast<uint32_t>(std::strlen(logMsg))) == TB376FC_USBDBG_OK);

    CHECK(tb376fcUsbNcmPoll(&ncm) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);
    CHECK(ncm.txInFlight && ncm.rxArmed && dbg.txInFlight && dbg.rxArmed);

    // Complete BOTH Bulk IN transfers (EP 0x81 NCM + EP 0x82 Debug) and verify independent decode!
    std::vector<uint8_t> capturedNtb, capturedDbg;
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_MUX_IN, &capturedNtb));
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &capturedDbg));
    uint32_t proc = 0u;
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(ncm.txNtbsSent == 1ull && ncm.txFramesSent == 2ull && !ncm.txInFlight);
    CHECK(dbg.txFramesSent == 1ull && !dbg.txInFlight);

    CollectedFrames hostDecNtb;
    CHECK(tb376fcUsbNcmUnpackNtb16(capturedNtb.data(), static_cast<uint32_t>(capturedNtb.size()),
                                   1514u, CollectedFrames::cb, &hostDecNtb, nullptr) == TB376FC_USBNCM_OK);
    CHECK(hostDecNtb.frames.size() == 2u);
    CHECK(std::memcmp(hostDecNtb.frames[0].data(), ethA, ethALen) == 0);
    CHECK(std::memcmp(hostDecNtb.frames[1].data(), ethB, ethBLen) == 0);

    Tb376fcUsbDbgFrameHeader dbgHdr = {};
    const uint8_t *dbgPay = nullptr;
    CHECK(tb376fcUsbDbgDecodeFrame(capturedDbg.data(), static_cast<uint32_t>(capturedDbg.size()),
                                   &dbgHdr, &dbgPay, nullptr) == TB376FC_USBDBG_OK);
    CHECK(std::string(reinterpret_cast<const char *>(dbgPay), dbgHdr.payloadLen) == logMsg);

    // Host sends an NTB16 containing 3 frames (directed, broadcast, foreign unicast) on EP 0x01 OUT:
    // default filter must deliver directed + broadcast (2) and drop foreign unicast (1).
    uint8_t rxNtbHost[1024] = {};
    Tb376fcNcmNtbParams hp;
    tb376fcUsbNcmDefaultParams(&hp, sizeof(rxNtbHost));
    Tb376fcNcmTxBuilder htx;
    CHECK(tb376fcUsbNcmTxBegin(&htx, rxNtbHost, sizeof(rxNtbHost), &hp, sizeof(rxNtbHost), 1514u, 9u, true) == TB376FC_USBNCM_OK);
    const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
    const uint8_t foreign[6] = { 0x02, 0xde, 0xad, 0xbe, 0xef, 0x01 };
    uint8_t fDir[64], fBc[64], fFor[64];
    uint32_t lDir = 0u, lBc = 0u, lFor = 0u;
    CHECK(tb376fcUsbNcmEthBuildFrame(devMac, hostMac, TB376FC_ETH_TYPE_IPV4, payloadB, 12u, true, fDir, 64u, &lDir) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmEthBuildFrame(bcast, hostMac, TB376FC_ETH_TYPE_ARP, payloadA, 12u, true, fBc, 64u, &lBc) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmEthBuildFrame(foreign, hostMac, TB376FC_ETH_TYPE_IPV4, payloadB, 12u, true, fFor, 64u, &lFor) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmTxAddDatagram(&htx, fDir, lDir) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmTxAddDatagram(&htx, fBc, lBc) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmTxAddDatagram(&htx, fFor, lFor) == TB376FC_USBNCM_OK);
    uint32_t hNtbLen = 0u;
    CHECK(tb376fcUsbNcmTxFinalize(&htx, 512u, &hNtbLen, nullptr) == TB376FC_USBNCM_OK);
    CHECK(f.hw.completeBulkOut(TB376FC_USB_PHY_EP_MUX_OUT, rxNtbHost, hNtbLen));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(ncm.rxNtbsReceived == 1ull && ncm.rxFramesDelivered == 2ull && ncm.rxFramesFiltered == 1ull);
    CHECK(rxDelivered.frames.size() == 2u);

    // Inject runtime APPS_SMMU fault (CB_FSR = 0x402): DWC3 quiesces & BOTH layers fail closed!
    f.hw.regs[f.hw.smmuCbBase(MockSm8735UsbHw::kUsbBank) + TB376FC_USB_SMMU_CB_FSR_OFF] = 0x402u;
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_ERR_SMMU_FAULT);
    CHECK(f.engine.faulted && !f.engine.running);
    CHECK(tb376fcUsbNcmPoll(&ncm) == TB376FC_USBNCM_ERR_SMMU_FAULT && ncm.faulted);
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_ERR_SMMU_FAULT && dbg.faulted);
    return true;
}

// ============================================================================
// Test 11: DWC3 Bulk STARTTRANSFER Rollback, Duplicate SET_CONFIG & 0-Len Class IN
// ============================================================================
static bool testDwc3ErrorRecoveryAndEp0Guards() {
    ActiveDwc3Fixture f;
    CHECK(f.bringUpConfigured());

    alignas(64) uint8_t bulkBufA[256] = {};
    alignas(64) uint8_t bulkBufB[256] = {};
    const uint64_t kBufAPa = UINT64_C(0x8c5000000);
    const uint64_t kBufBPa = UINT64_C(0x8c5001000);
    std::memset(bulkBufA, 0xAA, sizeof(bulkBufA));
    std::memset(bulkBufB, 0x55, sizeof(bulkBufB));
    f.hw.addDma(kBufAPa, bulkBufA, sizeof(bulkBufA));
    f.hw.addDma(kBufBPa, bulkBufB, sizeof(bulkBufB));

    // 1. Failed STARTTRANSFER must roll back queued bulk slot and clear TRB HWO
    Tb376fcDwc3BulkEpState *epIn = &f.engine.bulkEps[TB376FC_USB_PHY_EP_DBG_IN - TB376FC_USB_PHY_EP_MUX_OUT];
    f.hw.failNextBulkStartTransfer = true;
    CHECK(tb376fcDwc3SubmitBulkIn(&f.engine, TB376FC_USB_PHY_EP_DBG_IN, bulkBufA, kBufAPa, 64u, 0x111u) ==
          TB376FC_USB_ERR_CMD_FAIL);
    CHECK(epIn->queuedCount == 0u);
    CHECK(epIn->queuedTail == epIn->queuedHead);
    CHECK(!epIn->pending[0].inUse);
    CHECK(!epIn->xferActive);
    CHECK((epIn->trbRingVirt[0].ctrl & TB376FC_DWC3_TRB_HWO) == 0u);

    // Subsequent submit must use clean slot 0 with the new request/tag (no stale duplicate)
    CHECK(tb376fcDwc3SubmitBulkIn(&f.engine, TB376FC_USB_PHY_EP_DBG_IN, bulkBufB, kBufBPa, 64u, 0x222u) ==
          TB376FC_USB_OK);
    CHECK(epIn->queuedCount == 1u && epIn->xferActive);
    std::vector<uint8_t> cap;
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &cap));
    uint32_t proc = 0u;
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(f.engine.hasLastCompletion && f.engine.lastCompletion.tag == 0x222u);
    CHECK(cap.size() == 64u && cap[0] == 0x55u);

    // 2. Duplicate SET_CONFIGURATION(1) while configured must ENDTRANSFER active bulk transfers first
    CHECK(tb376fcDwc3SubmitBulkIn(&f.engine, TB376FC_USB_PHY_EP_DBG_IN, bulkBufA, kBufAPa, 64u, 0x333u) ==
          TB376FC_USB_OK);
    CHECK(epIn->xferActive);
    const uint32_t endBefore = f.hw.endTransferCount;
    const uint8_t reCfgSetup[8] = { 0x00u, TB376FC_USB_REQ_SET_CONFIGURATION, 1u, 0u, 0u, 0u, 0u, 0u };
    std::memcpy(f.engine.ep0SetupVirt, reCfgSetup, 8u);
    f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
    f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERNOTREADY,
                     TB376FC_DWC3_DEPEVT_STATUS_CTRL_STATUS);
    f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(f.hw.endTransferCount > endBefore);
    CHECK(f.engine.configured && !epIn->xferActive && epIn->queuedCount == 0u);

    // 3. 0-length CDC-NCM class IN SETUP on IF 2 must STALL and re-arm SETUP (never wedge in DATA_IN)
    const uint32_t stallsBefore = f.engine.ep0StallCount;
    const uint8_t zeroLenClassIn[8] = { 0xa1u, 0x80u, 0u, 0u, 2u, 0u, 0u, 0u };
    std::memcpy(f.engine.ep0SetupVirt, zeroLenClassIn, 8u);
    f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(f.engine.ep0StallCount == stallsBefore + 1u);
    CHECK(f.engine.ep0State == TB376FC_EP0_SETUP);
    return true;
}

// ============================================================================
// Test 12: Cache Pull Safety (Clamp / Disconnect / Swap) & NCM BUSY Retry
// ============================================================================
static bool testCachePullSafetyAndNcmBusyRetry() {
    ActiveDwc3Fixture f;
    CHECK(f.bringUpConfigured());
    f.engine.ncmDataAlt = 1u;

    alignas(64) uint8_t ncmTx[4096] = {};
    alignas(64) uint8_t ncmRx[4096] = {};
    alignas(64) uint8_t dbgTx[256] = {};  // Intentionally small TX buffer (maxPayloadBytes = 224 < 3520)
    alignas(64) uint8_t dbgRx[256] = {};
    uint8_t dbgRing[512] = {};
    const uint64_t kNcmTxPa = UINT64_C(0x8c6000000);
    const uint64_t kNcmRxPa = UINT64_C(0x8c6002000);
    const uint64_t kDbgTxPa = UINT64_C(0x8c6004000);
    const uint64_t kDbgRxPa = UINT64_C(0x8c6005000);
    f.hw.addDma(kNcmTxPa, ncmTx, sizeof(ncmTx));
    f.hw.addDma(kNcmRxPa, ncmRx, sizeof(ncmRx));
    f.hw.addDma(kDbgTxPa, dbgTx, sizeof(dbgTx));
    f.hw.addDma(kDbgRxPa, dbgRx, sizeof(dbgRx));

    Tb376fcUsbBulkRouter router;
    tb376fcUsbBulkRouterInit(&router);

    Tb376fcUsbDbgSession dbg;
    CHECK(tb376fcUsbDbgInit(&dbg, dbgRing, sizeof(dbgRing), dbgTx, kDbgTxPa, sizeof(dbgTx),
                            dbgRx, kDbgRxPa, sizeof(dbgRx)) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgAttachEngine(&dbg, &f.engine, &router) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);
    CHECK(dbg.rxArmed);

    // 1a. Cache pull with small txBufBytes clamps chunks cleanly and clears pull_busy on disconnect
    std::vector<uint8_t> cacheA(600u, 0x42u);
    tb376fc_cache_buf = cacheA.data();
    tb376fc_cache_ready = static_cast<uint32_t>(cacheA.size());
    tb376fc_cache_pull_busy = 0u;

    uint8_t cmdFrame[64] = {};
    uint32_t cmdFrameLen = 0u;
    const uint8_t pulMagic[4] = { 'P', 'U', 'L', '1' };
    Tb376fcUsbDbgFrameHeader cmdHdr = {};
    cmdHdr.type = 0x88u;
    cmdHdr.level = TB376FC_USBDBG_LVL_INFO;
    cmdHdr.seq = 1u;
    cmdHdr.payloadLen = 4u;
    CHECK(tb376fcUsbDbgEncodeFrame(&cmdHdr, pulMagic, cmdFrame, sizeof(cmdFrame), &cmdFrameLen) == TB376FC_USBDBG_OK);
    CHECK(f.hw.completeBulkOut(TB376FC_USB_PHY_EP_DBG_OUT, cmdFrame, cmdFrameLen));
    uint32_t proc = 0u;
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(tb376fc_cache_pull_busy == 1u);

    // Complete OKPL reply -> triggers chunk 1 with clamped size <= maxPayloadBytes - 4u
    std::vector<uint8_t> cap;
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &cap));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(dbg.txInFlight && tb376fc_cache_pull_busy == 1u);
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &cap));
    Tb376fcUsbDbgFrameHeader chunkHdr = {};
    const uint8_t *chunkPay = nullptr;
    CHECK(tb376fcUsbDbgDecodeFrame(cap.data(), static_cast<uint32_t>(cap.size()), &chunkHdr, &chunkPay, nullptr) ==
          TB376FC_USBDBG_OK);
    CHECK(chunkHdr.type == 0x06u && chunkHdr.payloadLen <= dbg.maxPayloadBytes && chunkHdr.payloadLen > 4u);

    // Simulate disconnect mid-pull -> pull_busy must reset to 0 immediately
    f.engine.configured = false;
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_ERR_NOT_CONFIGURED);
    CHECK(tb376fc_cache_pull_busy == 0u);

    // 1b. Buffer replacement mid-pull must abort safely without OOB read and clear pull_busy
    f.engine.configured = true;
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);
    CHECK(f.hw.completeBulkOut(TB376FC_USB_PHY_EP_DBG_OUT, cmdFrame, cmdFrameLen));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(tb376fc_cache_pull_busy == 1u);
    std::vector<uint8_t> smallerCache(16u, 0x11u);
    tb376fc_cache_buf = smallerCache.data();
    tb376fc_cache_ready = static_cast<uint32_t>(smallerCache.size());
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &cap));  // completes OKPL -> tries chunk 1 -> detects swap
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(tb376fc_cache_pull_busy == 0u);

    // 1c. Detach mid-pull must also clear pull_busy
    tb376fc_cache_buf = cacheA.data();
    tb376fc_cache_ready = static_cast<uint32_t>(cacheA.size());
    CHECK(f.hw.completeBulkOut(TB376FC_USB_PHY_EP_DBG_OUT, cmdFrame, cmdFrameLen));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(tb376fc_cache_pull_busy == 1u);
    tb376fcUsbDbgDetach(&dbg);
    CHECK(tb376fc_cache_pull_busy == 0u);

    // 1d. 4096 B TX buffer uses full 3520 B cache-pull chunks (not capped by console maxPayloadBytes)
    {
        ActiveDwc3Fixture fBig;
        CHECK(fBig.bringUpConfigured());
        alignas(64) uint8_t bigTx[4096] = {};
        alignas(64) uint8_t bigRx[1024] = {};
        const uint64_t kBigTxPa = UINT64_C(0x8c5500000);
        const uint64_t kBigRxPa = UINT64_C(0x8c5502000);
        fBig.hw.addDma(kBigTxPa, bigTx, sizeof(bigTx));
        fBig.hw.addDma(kBigRxPa, bigRx, sizeof(bigRx));
        Tb376fcUsbBulkRouter bigRouter;
        tb376fcUsbBulkRouterInit(&bigRouter);
        Tb376fcUsbDbgSession bigDbg;
        CHECK(tb376fcUsbDbgInit(&bigDbg, dbgRing, sizeof(dbgRing), bigTx, kBigTxPa, sizeof(bigTx),
                                bigRx, kBigRxPa, sizeof(bigRx)) == TB376FC_USBDBG_OK);
        CHECK(tb376fcUsbDbgAttachEngine(&bigDbg, &fBig.engine, &bigRouter) == TB376FC_USBDBG_OK);
        CHECK(tb376fcUsbDbgPoll(&bigDbg) == TB376FC_USBDBG_OK);
        std::vector<uint8_t> cacheBig(8192u, 0x5Au);
        tb376fc_cache_buf = cacheBig.data();
        tb376fc_cache_ready = static_cast<uint32_t>(cacheBig.size());
        CHECK(fBig.hw.completeBulkOut(TB376FC_USB_PHY_EP_DBG_OUT, cmdFrame, cmdFrameLen));
        CHECK(tb376fcDwc3PollEvents(&fBig.engine, &proc) == TB376FC_USB_OK);
        CHECK(fBig.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &cap));  // OKPL reply
        CHECK(tb376fcDwc3PollEvents(&fBig.engine, &proc) == TB376FC_USB_OK);
        CHECK(fBig.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &cap));  // first 3520 B data chunk
        CHECK(tb376fcUsbDbgDecodeFrame(cap.data(), static_cast<uint32_t>(cap.size()), &chunkHdr, &chunkPay, nullptr) ==
              TB376FC_USBDBG_OK);
        CHECK(chunkHdr.type == 0x06u && chunkHdr.payloadLen == 4u + 3520u);
        tb376fcUsbDbgDetach(&bigDbg);
        CHECK(tb376fc_cache_pull_busy == 0u);
    }
    tb376fc_cache_buf = nullptr;
    tb376fc_cache_ready = 0u;

    // 2. NCM tb376fcUsbNcmFlushTx preserves finalized NTB when Bulk IN returns BUSY and retries cleanly
    Tb376fcUsbNcmEngine ncm;
    CHECK(tb376fcUsbNcmInit(&ncm, ncmTx, kNcmTxPa, sizeof(ncmTx), ncmRx, kNcmRxPa, sizeof(ncmRx)) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmAttachEngine(&ncm, &f.engine, &router) == TB376FC_USBNCM_OK);
    uint8_t devMac[6], hostMac[6];
    tb376fcUsbNcmDefaultMacs(devMac, hostMac);
    uint8_t eth[64] = {};
    uint32_t ethLen = 0u;
    const uint8_t payload[8] = { 'R', 'E', 'T', 'R', 'Y', 'N', 'T', 'B' };
    CHECK(tb376fcUsbNcmEthBuildFrame(hostMac, devMac, TB376FC_ETH_TYPE_IPV4, payload, 8u, true, eth, sizeof(eth), &ethLen) ==
          TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmEnqueueTxFrame(&ncm, eth, ethLen) == TB376FC_USBNCM_OK);
    CHECK(ncm.txBuilder.active && ncm.txBuilder.datagramCount == 1u);

    f.hw.failNextBulkStartTransfer = true;
    CHECK(tb376fcUsbNcmFlushTx(&ncm) == TB376FC_USBNCM_ERR_BUSY);
    CHECK(ncm.txBuilder.active && ncm.txBuilder.datagramCount == 1u);
    CHECK(!ncm.txInFlight && ncm.txFramesSent == 0ull);

    CHECK(tb376fcUsbNcmFlushTx(&ncm) == TB376FC_USBNCM_OK);
    CHECK(ncm.txInFlight && ncm.txFramesSent == 1ull);
    std::vector<uint8_t> capturedNtb;
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_MUX_IN, &capturedNtb));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CollectedFrames unpacked;
    CHECK(tb376fcUsbNcmUnpackNtb16(capturedNtb.data(), static_cast<uint32_t>(capturedNtb.size()),
                                   1514u, CollectedFrames::cb, &unpacked, nullptr) == TB376FC_USBNCM_OK);
    CHECK(unpacked.frames.size() == 1u && unpacked.frames[0].size() == ethLen);
    CHECK(std::memcmp(unpacked.frames[0].data(), eth, ethLen) == 0);
    return true;
}

static bool testDbgTxBusyRetryAndNcmInitLinkUp() {
    ActiveDwc3Fixture f;
    CHECK(f.bringUpConfigured());

    alignas(64) uint8_t ncmTx[4096] = {};
    alignas(64) uint8_t ncmRx[4096] = {};
    alignas(64) uint8_t dbgTx[1024] = {};
    alignas(64) uint8_t dbgRx[256] = {};
    uint8_t dbgRing[512] = {};
    const uint64_t kNcmTxPa = UINT64_C(0x8c7000000);
    const uint64_t kNcmRxPa = UINT64_C(0x8c7002000);
    const uint64_t kDbgTxPa = UINT64_C(0x8c7004000);
    const uint64_t kDbgRxPa = UINT64_C(0x8c7005000);
    f.hw.addDma(kNcmTxPa, ncmTx, sizeof(ncmTx));
    f.hw.addDma(kNcmRxPa, ncmRx, sizeof(ncmRx));
    f.hw.addDma(kDbgTxPa, dbgTx, sizeof(dbgTx));
    f.hw.addDma(kDbgRxPa, dbgRx, sizeof(dbgRx));

    Tb376fcUsbBulkRouter router;
    tb376fcUsbBulkRouterInit(&router);

    // 1. NCM attach requires ncmDataAlt == 1 before reporting linkUp
    f.engine.ncmDataAlt = 0u;
    Tb376fcUsbNcmEngine ncm;
    CHECK(tb376fcUsbNcmInit(&ncm, ncmTx, kNcmTxPa, sizeof(ncmTx), ncmRx, kNcmRxPa, sizeof(ncmRx)) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmAttachEngine(&ncm, &f.engine, &router) == TB376FC_USBNCM_OK);
    CHECK(!ncm.linkUp);
    f.engine.ncmDataAlt = 1u;
    CHECK(tb376fcUsbNcmAttachEngine(&ncm, &f.engine, &router) == TB376FC_USBNCM_OK);
    CHECK(ncm.linkUp);

    // 2. Debuglog TX stages encoded frame so transient Bulk IN BUSY retries losslessly (log data)
    Tb376fcUsbDbgSession dbg;
    CHECK(tb376fcUsbDbgInit(&dbg, dbgRing, sizeof(dbgRing), dbgTx, kDbgTxPa, sizeof(dbgTx),
                            dbgRx, kDbgRxPa, sizeof(dbgRx)) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgAttachEngine(&dbg, &f.engine, &router) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);
    CHECK(dbg.rxArmed);

    const char kMsg[] = "RETRY-LOG-PAYLOAD-NO-LOSS";
    CHECK(tb376fcUsbDbgWrite(&dbg, TB376FC_USBDBG_LVL_INFO, kMsg, static_cast<uint32_t>(sizeof(kMsg) - 1u)) ==
          TB376FC_USBDBG_OK);
    f.hw.failNextBulkStartTransfer = true;
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_ERR_BUSY);
    CHECK(!dbg.txInFlight && dbg.txPendingFrameBytes > TB376FC_USBDBG_HEADER_BYTES);
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);
    CHECK(dbg.txInFlight && dbg.txPendingFrameBytes == 0u);

    std::vector<uint8_t> cap;
    uint32_t proc = 0u;
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &cap));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    Tb376fcUsbDbgFrameHeader hdr = {};
    const uint8_t *pay = nullptr;
    CHECK(tb376fcUsbDbgDecodeFrame(cap.data(), static_cast<uint32_t>(cap.size()), &hdr, &pay, nullptr) ==
          TB376FC_USBDBG_OK);
    CHECK(hdr.type == TB376FC_USBDBG_PKT_LOG_DATA && hdr.payloadLen == sizeof(kMsg) - 1u);
    CHECK(std::memcmp(pay, kMsg, sizeof(kMsg) - 1u) == 0);

    // 3. Command reply (OKPL) AND final 0x80 EOF cache-pull chunk both survive transient Bulk IN BUSY
    // Keep a prior log TX in-flight so OKPL stays queued in pendingReplyValid until completion.
    const char kFiller[] = "FILL";
    CHECK(tb376fcUsbDbgWrite(&dbg, TB376FC_USBDBG_LVL_INFO, kFiller, 4u) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);
    CHECK(dbg.txInFlight);

    std::vector<uint8_t> smallCache(128u);
    for (size_t i = 0; i < smallCache.size(); ++i) {
        smallCache[i] = static_cast<uint8_t>((i * 7u + 3u) & 0xffu);
    }
    tb376fc_cache_buf = smallCache.data();
    tb376fc_cache_ready = static_cast<uint32_t>(smallCache.size());
    tb376fc_cache_pull_busy = 0u;

    uint8_t cmdFrame[64] = {};
    uint32_t cmdFrameLen = 0u;
    const uint8_t pulMagic[4] = { 'P', 'U', 'L', '1' };
    Tb376fcUsbDbgFrameHeader cmdHdr = {};
    cmdHdr.type = 0x88u;
    cmdHdr.level = TB376FC_USBDBG_LVL_INFO;
    cmdHdr.seq = 2u;
    cmdHdr.payloadLen = 4u;
    CHECK(tb376fcUsbDbgEncodeFrame(&cmdHdr, pulMagic, cmdFrame, sizeof(cmdFrame), &cmdFrameLen) == TB376FC_USBDBG_OK);

    CHECK(f.hw.completeBulkOut(TB376FC_USB_PHY_EP_DBG_OUT, cmdFrame, cmdFrameLen));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(tb376fc_cache_pull_busy == 1u && dbg.pendingReplyValid);

    // Complete filler TX while forcing Bulk IN BUSY -> OKPL reply must remain staged and retry on Poll
    f.hw.failNextBulkStartTransfer = true;
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &cap));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(!dbg.txInFlight && !dbg.pendingReplyValid && dbg.txPendingFrameBytes > TB376FC_USBDBG_HEADER_BYTES);
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);
    CHECK(dbg.txInFlight && dbg.txPendingFrameBytes == 0u);

    // Complete OKPL reply while forcing Bulk IN BUSY -> final 0x80 EOF chunk must stay staged and retry cleanly
    f.hw.failNextBulkStartTransfer = true;
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &cap));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(tb376fcUsbDbgDecodeFrame(cap.data(), static_cast<uint32_t>(cap.size()), &hdr, &pay, nullptr) ==
          TB376FC_USBDBG_OK);
    CHECK(hdr.type == TB376FC_USBDBG_PKT_CMD_REPLY && hdr.payloadLen == 8u);
    CHECK(std::memcmp(pay, "OKPL", 4u) == 0);
    CHECK(readLe32(pay + 4u) == smallCache.size());
    CHECK(!dbg.txInFlight && dbg.txPendingFrameBytes > TB376FC_USBDBG_HEADER_BYTES);
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);
    CHECK(dbg.txInFlight && dbg.txPendingFrameBytes == 0u);

    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &cap));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(tb376fcUsbDbgDecodeFrame(cap.data(), static_cast<uint32_t>(cap.size()), &hdr, &pay, nullptr) ==
          TB376FC_USBDBG_OK);
    CHECK(hdr.type == 0x06u && (hdr.flags & 0x80u) != 0u);
    CHECK(hdr.payloadLen == 4u + smallCache.size());
    CHECK(readLe32(pay) == 0u);
    CHECK(std::memcmp(pay + 4u, smallCache.data(), smallCache.size()) == 0);
    CHECK(tb376fc_cache_pull_busy == 0u);

    tb376fcUsbDbgDetach(&dbg);
    tb376fc_cache_buf = nullptr;
    tb376fc_cache_ready = 0u;
    return true;
}

static uint32_t gAutoloopWakeCalls = 0u;
static uint32_t gAutoloopWakeSeenRebootReq = 0u;

extern "C" volatile uint32_t tb376fc_usb_reboot_req;
extern "C" void tb376fc_a825_wake_autoloop(void) {
    gAutoloopWakeSeenRebootReq = __atomic_load_n(&tb376fc_usb_reboot_req, __ATOMIC_ACQUIRE);
    gAutoloopWakeCalls++;
}

// ============================================================================
// Test 14: USB CMD_REBOOT ("RBT1") Direct GPU Autoloop 0 Hz Wakeup Hook
// ============================================================================
static bool testCmdRebootWakesGpuAutoloopDirectly() {
    ActiveDwc3Fixture f;
    CHECK(f.bringUpConfigured());

    alignas(64) uint8_t dbgTx[512] = {};
    alignas(64) uint8_t dbgRx[512] = {};
    uint8_t ringStorage[512] = {};
    const uint64_t kDbgTxPhys = UINT64_C(0x8c1008000);
    const uint64_t kDbgRxPhys = UINT64_C(0x8c1008400);
    f.hw.addDma(kDbgTxPhys, dbgTx, sizeof(dbgTx));
    f.hw.addDma(kDbgRxPhys, dbgRx, sizeof(dbgRx));

    Tb376fcUsbDbgSession dbg;
    CHECK(tb376fcUsbDbgInit(&dbg, ringStorage, sizeof(ringStorage),
                            dbgTx, kDbgTxPhys, sizeof(dbgTx),
                            dbgRx, kDbgRxPhys, sizeof(dbgRx)) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgAttachEngine(&dbg, &f.engine, nullptr) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);

    __atomic_store_n(&tb376fc_usb_reboot_req, 0u, __ATOMIC_RELEASE);
    gAutoloopWakeCalls = 0u;
    gAutoloopWakeSeenRebootReq = 0u;

    uint8_t cmdBuf[64] = {};
    uint32_t cmdLen = 0u;
    uint32_t proc = 0u;

    // 1. Bad magic ("NOPE") MUST NOT set tb376fc_usb_reboot_req or wake autoloop
    Tb376fcUsbDbgFrameHeader hdr = {};
    hdr.magic = TB376FC_USBDBG_MAGIC;
    hdr.version = TB376FC_USBDBG_PROTO_VERSION;
    hdr.type = 0x85u;
    hdr.seq = 1u;
    hdr.payloadLen = 4u;
    const uint8_t badPay[4] = { 'N', 'O', 'P', 'E' };
    CHECK(tb376fcUsbDbgEncodeFrame(&hdr, badPay, cmdBuf, sizeof(cmdBuf), &cmdLen) == TB376FC_USBDBG_OK);
    CHECK(f.hw.completeBulkOut(TB376FC_USB_PHY_EP_DBG_OUT, cmdBuf, cmdLen));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    std::vector<uint8_t> rep;
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &rep));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(__atomic_load_n(&tb376fc_usb_reboot_req, __ATOMIC_ACQUIRE) == 0u);
    CHECK(gAutoloopWakeCalls == 0u);

    // 2. Valid magic ("RBT1") MUST store tb376fc_usb_reboot_req=1 BEFORE calling tb376fc_a825_wake_autoloop()
    hdr.seq = 2u;
    const uint8_t okPay[4] = { 'R', 'B', 'T', '1' };
    CHECK(tb376fcUsbDbgEncodeFrame(&hdr, okPay, cmdBuf, sizeof(cmdBuf), &cmdLen) == TB376FC_USBDBG_OK);
    CHECK(f.hw.completeBulkOut(TB376FC_USB_PHY_EP_DBG_OUT, cmdBuf, cmdLen));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &rep));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    Tb376fcUsbDbgFrameHeader decHdr = {};
    const uint8_t *decPay = nullptr;
    CHECK(tb376fcUsbDbgDecodeFrame(rep.data(), static_cast<uint32_t>(rep.size()), &decHdr, &decPay, nullptr) ==
          TB376FC_USBDBG_OK);
    CHECK(decHdr.type == TB376FC_USBDBG_PKT_CMD_REPLY && decHdr.payloadLen == 4u &&
          std::memcmp(decPay, "OKRB", 4u) == 0);
    CHECK(__atomic_load_n(&tb376fc_usb_reboot_req, __ATOMIC_ACQUIRE) == 1u);
    CHECK(gAutoloopWakeCalls == 1u && gAutoloopWakeSeenRebootReq == 1u);

    __atomic_store_n(&tb376fc_usb_reboot_req, 0u, __ATOMIC_RELEASE);
    tb376fcUsbDbgDetach(&dbg);
    return true;
}

extern "C" volatile uint32_t tb376fc_usb_swipe_req;
static uint32_t gTouchWakeCalls = 0u;
static uint32_t gTouchWakeSeenSwipeReq = 0u;
extern "C" void tb376fc_touch_wake_poll(void) {
    gTouchWakeSeenSwipeReq = __atomic_load_n(&tb376fc_usb_swipe_req, __ATOMIC_ACQUIRE);
    gTouchWakeCalls++;
}

static uint32_t gMockPwrPullBytes = 0u;
extern "C" uint32_t tb376fc_pwr_ring_pull(uint8_t *outBuf, uint32_t outCap) {
    if (!outBuf || gMockPwrPullBytes == 0u || gMockPwrPullBytes > outCap) {
        return 0u;
    }
    for (uint32_t i = 0u; i < gMockPwrPullBytes; ++i) {
        outBuf[i] = static_cast<uint8_t>(0x5Au ^ (i & 0xFFu));
    }
    return gMockPwrPullBytes;
}

// ============================================================================
// Test 15: USB CMD_SWIPE (0x86) Accepts Profiles 1..15 and Rejects Out-of-Range
// ============================================================================
static bool testCmdSwipeWidenedProfiles() {
    ActiveDwc3Fixture f;
    CHECK(f.bringUpConfigured());

    alignas(64) uint8_t dbgTx[512] = {};
    alignas(64) uint8_t dbgRx[512] = {};
    uint8_t ringStorage[512] = {};
    const uint64_t kDbgTxPhys = UINT64_C(0x8c1010000);
    const uint64_t kDbgRxPhys = UINT64_C(0x8c1010400);
    f.hw.addDma(kDbgTxPhys, dbgTx, sizeof(dbgTx));
    f.hw.addDma(kDbgRxPhys, dbgRx, sizeof(dbgRx));

    Tb376fcUsbDbgSession dbg;
    CHECK(tb376fcUsbDbgInit(&dbg, ringStorage, sizeof(ringStorage),
                            dbgTx, kDbgTxPhys, sizeof(dbgTx),
                            dbgRx, kDbgRxPhys, sizeof(dbgRx)) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgAttachEngine(&dbg, &f.engine, nullptr) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);

    auto sendSwipe = [&](const uint8_t *pay, uint16_t payLen, uint32_t seq,
                         Tb376fcUsbDbgFrameHeader *outHdr, std::vector<uint8_t> *outPay) -> bool {
        uint8_t cmdBuf[64] = {};
        uint32_t cmdLen = 0u;
        uint32_t proc = 0u;
        Tb376fcUsbDbgFrameHeader hdr = {};
        hdr.magic = TB376FC_USBDBG_MAGIC;
        hdr.version = TB376FC_USBDBG_PROTO_VERSION;
        hdr.type = 0x86u;
        hdr.seq = seq;
        hdr.payloadLen = payLen;
        if (tb376fcUsbDbgEncodeFrame(&hdr, pay, cmdBuf, sizeof(cmdBuf), &cmdLen) != TB376FC_USBDBG_OK) {
            return false;
        }
        if (!f.hw.completeBulkOut(TB376FC_USB_PHY_EP_DBG_OUT, cmdBuf, cmdLen)) {
            return false;
        }
        if (tb376fcDwc3PollEvents(&f.engine, &proc) != TB376FC_USB_OK) {
            return false;
        }
        std::vector<uint8_t> rep;
        if (!f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &rep)) {
            return false;
        }
        if (tb376fcDwc3PollEvents(&f.engine, &proc) != TB376FC_USB_OK) {
            return false;
        }
        const uint8_t *decPay = nullptr;
        if (tb376fcUsbDbgDecodeFrame(rep.data(), static_cast<uint32_t>(rep.size()),
                                     outHdr, &decPay, nullptr) != TB376FC_USBDBG_OK) {
            return false;
        }
        outPay->assign(decPay, decPay + outHdr->payloadLen);
        return true;
    };

    __atomic_store_n(&tb376fc_usb_swipe_req, 0u, __ATOMIC_RELEASE);
    gTouchWakeCalls = 0u;
    gTouchWakeSeenSwipeReq = 0u;
    uint32_t seq = 1u;
    for (uint8_t p = 1u; p <= 15u; ++p) {
        Tb376fcUsbDbgFrameHeader repHdr = {};
        std::vector<uint8_t> repPay;
        CHECK(sendSwipe(&p, 1u, seq++, &repHdr, &repPay));
        CHECK(repHdr.type == TB376FC_USBDBG_PKT_CMD_REPLY && (repHdr.flags & TB376FC_USBDBG_FLAG_REPLY_ERROR) == 0u);
        CHECK(repPay.size() == 5u && std::memcmp(repPay.data(), "OKSW", 4u) == 0 && repPay[4] == p);
        CHECK(__atomic_load_n(&tb376fc_usb_swipe_req, __ATOMIC_ACQUIRE) == p);
        CHECK(gTouchWakeCalls == p && gTouchWakeSeenSwipeReq == p);
    }

    const uint8_t badProfiles[] = { 0u, 16u, 255u };
    for (uint8_t p : badProfiles) {
        Tb376fcUsbDbgFrameHeader repHdr = {};
        std::vector<uint8_t> repPay;
        CHECK(sendSwipe(&p, 1u, seq++, &repHdr, &repPay));
        CHECK((repHdr.flags & TB376FC_USBDBG_FLAG_REPLY_ERROR) != 0u);
        CHECK(repPay.size() == 3u && std::memcmp(repPay.data(), "ERR", 3u) == 0);
        CHECK(gTouchWakeCalls == 15u);
    }

    __atomic_store_n(&tb376fc_usb_swipe_req, 0u, __ATOMIC_RELEASE);
    tb376fcUsbDbgDetach(&dbg);
    return true;
}

// ============================================================================
// Test 16: USB CMD_PERF_CTRL (0x8E) & CMD_PERF_PULL (0x8F) Full Roundtrip
// ============================================================================
static bool testCmdPerfCtrlAndPullRoundtrip() {
    tb376fc_perf_host_shutdown();

    ActiveDwc3Fixture f;
    CHECK(f.bringUpConfigured());

    alignas(64) uint8_t dbgTx[3584] = {};
    alignas(64) uint8_t dbgRx[512] = {};
    uint8_t ringStorage[512] = {};
    const uint64_t kDbgTxPhys = UINT64_C(0x8c1020000);
    const uint64_t kDbgRxPhys = UINT64_C(0x8c1021000);
    f.hw.addDma(kDbgTxPhys, dbgTx, sizeof(dbgTx));
    f.hw.addDma(kDbgRxPhys, dbgRx, sizeof(dbgRx));

    Tb376fcUsbDbgSession dbg;
    CHECK(tb376fcUsbDbgInit(&dbg, ringStorage, sizeof(ringStorage),
                            dbgTx, kDbgTxPhys, sizeof(dbgTx),
                            dbgRx, kDbgRxPhys, sizeof(dbgRx)) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgAttachEngine(&dbg, &f.engine, nullptr) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);

    auto sendCmd = [&](uint8_t cmdType, const uint8_t *pay, uint16_t payLen, uint32_t seq,
                       Tb376fcUsbDbgFrameHeader *outHdr, std::vector<uint8_t> *outPay) -> bool {
        uint8_t cmdBuf[64] = {};
        uint32_t cmdLen = 0u;
        uint32_t proc = 0u;
        Tb376fcUsbDbgFrameHeader hdr = {};
        hdr.magic = TB376FC_USBDBG_MAGIC;
        hdr.version = TB376FC_USBDBG_PROTO_VERSION;
        hdr.type = cmdType;
        hdr.seq = seq;
        hdr.payloadLen = payLen;
        if (tb376fcUsbDbgEncodeFrame(&hdr, pay, cmdBuf, sizeof(cmdBuf), &cmdLen) != TB376FC_USBDBG_OK) {
            return false;
        }
        if (!f.hw.completeBulkOut(TB376FC_USB_PHY_EP_DBG_OUT, cmdBuf, cmdLen)) {
            return false;
        }
        if (tb376fcDwc3PollEvents(&f.engine, &proc) != TB376FC_USB_OK) {
            return false;
        }
        std::vector<uint8_t> rep;
        if (!f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &rep)) {
            return false;
        }
        if (tb376fcDwc3PollEvents(&f.engine, &proc) != TB376FC_USB_OK) {
            return false;
        }
        const uint8_t *decPay = nullptr;
        if (tb376fcUsbDbgDecodeFrame(rep.data(), static_cast<uint32_t>(rep.size()),
                                     outHdr, &decPay, nullptr) != TB376FC_USBDBG_OK) {
            return false;
        }
        outPay->assign(decPay, decPay + outHdr->payloadLen);
        return true;
    };

    Tb376fcUsbDbgFrameHeader repHdr = {};
    std::vector<uint8_t> repPay;
    uint32_t seq = 1u;

    // 1. PRF0 while disabled -> OKP0 + valid 64B header (count=0, not allocated)
    const uint8_t kPrf0[4] = { 'P', 'R', 'F', '0' };
    CHECK(sendCmd(TB376FC_USBDBG_CMD_PERF_CTRL, kPrf0, 4u, seq++, &repHdr, &repPay));
    CHECK((repHdr.flags & TB376FC_USBDBG_FLAG_REPLY_ERROR) == 0u && repPay.size() == 68u);
    CHECK(std::memcmp(repPay.data(), "OKP0", 4u) == 0);
    Tb376fcPerfHeader pHdr = {};
    CHECK(tb376fc_perf_decode_header(repPay.data() + 4u, &pHdr) == TB376FC_PERF_OK);
    CHECK(pHdr.count == 0u && (pHdr.flags & TB376FC_PERF_HDR_FLAG_ENABLED) == 0u);

    // 2. PRFE -> enables tracing & lazily allocates ring
    const uint8_t kPrfe[4] = { 'P', 'R', 'F', 'E' };
    CHECK(sendCmd(TB376FC_USBDBG_CMD_PERF_CTRL, kPrfe, 4u, seq++, &repHdr, &repPay));
    CHECK((repHdr.flags & TB376FC_USBDBG_FLAG_REPLY_ERROR) == 0u && repPay.size() == 68u);
    CHECK(std::memcmp(repPay.data(), "OKPE", 4u) == 0);
    CHECK(tb376fc_perf_decode_header(repPay.data() + 4u, &pHdr) == TB376FC_PERF_OK);
    CHECK((pHdr.flags & (TB376FC_PERF_HDR_FLAG_ENABLED | TB376FC_PERF_HDR_FLAG_ALLOCATED)) ==
          (TB376FC_PERF_HDR_FLAG_ENABLED | TB376FC_PERF_HDR_FLAG_ALLOCATED));

    // Emit 250 events (64 + 250*32 = 8064 B -> spans 3 streaming PKT_PERF_DATA chunks!)
    constexpr uint32_t kNumEvents = 250u;
    for (uint32_t i = 0u; i < kNumEvents; ++i) {
        tb376fcPerfTraceRecordAt(2400000ULL + i * 24000ULL,
                                 static_cast<uint16_t>(1u + (i % TB376FC_PERF_EVT_MAX)),
                                 77u, static_cast<uint16_t>(i & 7u), i, i + 10u,
                                 UINT64_C(0x100000000) + i);
    }

    // 3. PRFD -> disables tracing while preserving all 250 events
    const uint8_t kPrfd[4] = { 'P', 'R', 'F', 'D' };
    CHECK(sendCmd(TB376FC_USBDBG_CMD_PERF_CTRL, kPrfd, 4u, seq++, &repHdr, &repPay));
    CHECK((repHdr.flags & TB376FC_USBDBG_FLAG_REPLY_ERROR) == 0u && repPay.size() == 68u);
    CHECK(std::memcmp(repPay.data(), "OKPD", 4u) == 0);
    CHECK(tb376fc_perf_decode_header(repPay.data() + 4u, &pHdr) == TB376FC_PERF_OK);
    CHECK(pHdr.count == kNumEvents && (pHdr.flags & TB376FC_PERF_HDR_FLAG_ENABLED) == 0u);

    // 4. CMD_PERF_PULL (0x8F "PRFP") -> OKPP + le32(8064) followed by streaming PKT_PERF_DATA (0x0B)
    const uint8_t kPrfp[4] = { 'P', 'R', 'F', 'P' };
    CHECK(sendCmd(TB376FC_USBDBG_CMD_PERF_PULL, kPrfp, 4u, seq++, &repHdr, &repPay));
    CHECK((repHdr.flags & TB376FC_USBDBG_FLAG_REPLY_ERROR) == 0u && repPay.size() == 8u);
    CHECK(std::memcmp(repPay.data(), "OKPP", 4u) == 0);
    const uint32_t expectedBytes = 64u + kNumEvents * 32u;
    CHECK(readLe32(repPay.data() + 4u) == expectedBytes);

    std::vector<uint8_t> streamed;
    uint32_t chunks = 0u;
    bool sawLast = false;
    while (!sawLast && chunks < 32u) {
        std::vector<uint8_t> pkt;
        uint32_t proc = 0u;
        CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &pkt));
        CHECK((pkt.size() & 511u) != 0u);
        CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
        Tb376fcUsbDbgFrameHeader dh = {};
        const uint8_t *dp = nullptr;
        CHECK(tb376fcUsbDbgDecodeFrame(pkt.data(), static_cast<uint32_t>(pkt.size()), &dh, &dp, nullptr) ==
              TB376FC_USBDBG_OK);
        CHECK(dh.type == TB376FC_USBDBG_PKT_PERF_DATA && dh.payloadLen > 4u);
        CHECK(readLe32(dp) == streamed.size());
        streamed.insert(streamed.end(), dp + 4u, dp + dh.payloadLen);
        sawLast = ((dh.flags & TB376FC_USBDBG_PERF_PULL_FLAG_LAST) != 0u);
        ++chunks;
    }
    CHECK(sawLast && chunks >= 3u && streamed.size() == expectedBytes);
    CHECK(tb376fc_perf_decode_header(streamed.data(), &pHdr) == TB376FC_PERF_OK);
    CHECK(pHdr.count == kNumEvents);
    for (uint32_t i = 0u; i < kNumEvents; ++i) {
        Tb376fcPerfEvent ev = {};
        tb376fc_perf_decode_event(streamed.data() + 64u + i * 32u, &ev);
        CHECK(ev.arg0 == i && ev.arg1 == i + 10u && ev.aux == UINT64_C(0x100000000) + i);
    }

    // 5. Resume pull from explicit offset (8B "PRFP" + le32(4096))
    uint8_t prfpResume[8] = { 'P', 'R', 'F', 'P', 0, 0, 0, 0 };
    tb376fc_perf_put_le32(prfpResume + 4u, 4096u);
    CHECK(sendCmd(TB376FC_USBDBG_CMD_PERF_PULL, prfpResume, 8u, seq++, &repHdr, &repPay));
    CHECK((repHdr.flags & TB376FC_USBDBG_FLAG_REPLY_ERROR) == 0u && repPay.size() == 8u);
    CHECK(std::memcmp(repPay.data(), "OKPP", 4u) == 0 && readLe32(repPay.data() + 4u) == expectedBytes);
    std::vector<uint8_t> resumed;
    sawLast = false;
    while (!sawLast) {
        std::vector<uint8_t> pkt;
        uint32_t proc = 0u;
        CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &pkt));
        CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
        Tb376fcUsbDbgFrameHeader dh = {};
        const uint8_t *dp = nullptr;
        CHECK(tb376fcUsbDbgDecodeFrame(pkt.data(), static_cast<uint32_t>(pkt.size()), &dh, &dp, nullptr) ==
              TB376FC_USBDBG_OK);
        CHECK(dh.type == TB376FC_USBDBG_PKT_PERF_DATA);
        CHECK(readLe32(dp) == 4096u + resumed.size());
        resumed.insert(resumed.end(), dp + 4u, dp + dh.payloadLen);
        sawLast = ((dh.flags & TB376FC_USBDBG_PERF_PULL_FLAG_LAST) != 0u);
    }
    CHECK(resumed.size() == expectedBytes - 4096u);
    CHECK(std::memcmp(resumed.data(), streamed.data() + 4096u, resumed.size()) == 0);

    // 6. Out-of-range offset -> NOPP with REPLY_ERROR
    tb376fc_perf_put_le32(prfpResume + 4u, expectedBytes);
    CHECK(sendCmd(TB376FC_USBDBG_CMD_PERF_PULL, prfpResume, 8u, seq++, &repHdr, &repPay));
    CHECK((repHdr.flags & TB376FC_USBDBG_FLAG_REPLY_ERROR) != 0u);
    CHECK(repPay.size() == 8u && std::memcmp(repPay.data(), "NOPP", 4u) == 0);

    // 7. PRFR resets ring count to 0
    const uint8_t kPrfr[4] = { 'P', 'R', 'F', 'R' };
    CHECK(sendCmd(TB376FC_USBDBG_CMD_PERF_CTRL, kPrfr, 4u, seq++, &repHdr, &repPay));
    CHECK((repHdr.flags & TB376FC_USBDBG_FLAG_REPLY_ERROR) == 0u && repPay.size() == 68u);
    CHECK(std::memcmp(repPay.data(), "OKPR", 4u) == 0);
    CHECK(tb376fc_perf_decode_header(repPay.data() + 4u, &pHdr) == TB376FC_PERF_OK);
    CHECK(pHdr.count == 0u && pHdr.totalWritten == 0ULL);

    // 8. Bad subcommand -> ERR
    const uint8_t kBad[4] = { 'B', 'A', 'D', '!' };
    CHECK(sendCmd(TB376FC_USBDBG_CMD_PERF_CTRL, kBad, 4u, seq++, &repHdr, &repPay));
    CHECK((repHdr.flags & TB376FC_USBDBG_FLAG_REPLY_ERROR) != 0u &&
          repPay.size() == 3u && std::memcmp(repPay.data(), "ERR", 3u) == 0);

    // 9. Repeated SET_CONFIGURATION(1) while rxArmed & txInFlight & PWR_RING_PULL active:
    //    MUST bump configGeneration, unwedge DebugLog EP 0x02/0x82, and cancel stale pull cursor!
    gMockPwrPullBytes = 8192u;
    const uint8_t kPwr1[4] = { 'P', 'W', 'R', '1' };
    CHECK(sendCmd(TB376FC_USBDBG_CMD_PWR_RING_PULL, kPwr1, 4u, seq++, &repHdr, &repPay));
    CHECK((repHdr.flags & TB376FC_USBDBG_FLAG_REPLY_ERROR) == 0u &&
          repPay.size() == 8u && std::memcmp(repPay.data(), "OKPW", 4u) == 0);
    // Chunk 1 of PWR_RING_PULL is now in flight on EP_DBG_IN and EP_DBG_OUT is rxArmed.
    CHECK(dbg.rxArmed && dbg.txInFlight);
    const uint32_t genBeforeReCfg = f.engine.configGeneration;
    {
        uint8_t setup[8] = { 0x00u, TB376FC_USB_REQ_SET_CONFIGURATION, 1u, 0u, 0u, 0u, 0u, 0u };
        std::memcpy(f.engine.ep0SetupVirt, setup, 8u);
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERNOTREADY,
                         TB376FC_DWC3_DEPEVT_STATUS_CTRL_STATUS);
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        uint32_t proc = 0u;
        CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
        CHECK(f.engine.configured && f.engine.configGeneration == genBeforeReCfg + 1u);
    }
    // Poll MUST detect configGeneration bump, clear stale PWR_RING_PULL cursor, re-arm RX OUT, and stay idle on TX IN!
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);
    CHECK(dbg.rxArmed && !dbg.txInFlight && dbg.boundConfigGen == f.engine.configGeneration);
    // Verify NO unsolicited stale PWR_RING_DATA packet was submitted on EP_DBG_IN!
    {
        std::vector<uint8_t> stalePkt;
        CHECK(!f.hw.completeBulkIn(TB376FC_USB_PHY_EP_DBG_IN, &stalePkt));
    }
    // Verify PING command works immediately after repeated SET_CONFIGURATION(1)!
    const uint8_t kPingPay[2] = { 'H', 'I' };
    CHECK(sendCmd(TB376FC_USBDBG_CMD_PING, kPingPay, 2u, seq++, &repHdr, &repPay));
    CHECK(repPay.size() == 6u && std::memcmp(repPay.data(), "PONGHI", 6u) == 0);

    // 10. Same-tick USBRST -> CONNECTDONE -> SET_CONFIGURATION(1) while rxArmed & txInFlight:
    CHECK(tb376fcUsbDbgWrite(&dbg, TB376FC_USBDBG_LVL_INFO, "inflight", 8u) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);
    CHECK(dbg.rxArmed && dbg.txInFlight);
    const uint32_t genBeforeRst = f.engine.configGeneration;
    {
        f.hw.pushDeviceEvent(TB376FC_DWC3_DEVT_USBRST);
        f.hw.pushDeviceEvent(TB376FC_DWC3_DEVT_CONNECTDONE);
        uint8_t setup[8] = { 0x00u, TB376FC_USB_REQ_SET_CONFIGURATION, 1u, 0u, 0u, 0u, 0u, 0u };
        std::memcpy(f.engine.ep0SetupVirt, setup, 8u);
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERNOTREADY,
                         TB376FC_DWC3_DEPEVT_STATUS_CTRL_STATUS);
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        uint32_t proc = 0u;
        CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
        CHECK(f.engine.configured && f.engine.configGeneration > genBeforeRst);
    }
    CHECK(tb376fcUsbDbgPoll(&dbg) == TB376FC_USBDBG_OK);
    CHECK(dbg.rxArmed && !dbg.txInFlight);
    CHECK(sendCmd(TB376FC_USBDBG_CMD_PING, kPingPay, 2u, seq++, &repHdr, &repPay));
    CHECK(repPay.size() == 6u && std::memcmp(repPay.data(), "PONGHI", 6u) == 0);
    gMockPwrPullBytes = 0u;

    tb376fcUsbDbgDetach(&dbg);
    tb376fc_perf_host_shutdown();
    return true;
}

// ============================================================================
// Test 17: Production USB Debug Interface/Endpoint Isolation & CDC-NCM Continuity
// ============================================================================
static bool testProdUsbDebugIsolationAndNcmContinuity() {
    // 1. Fail-closed config defaults & boot-arg precedence matrix
    Tb376fcDwc3Config defCfg;
    std::memset(&defCfg, 0xFF, sizeof(defCfg));
    tb376fcDwc3DefaultConfig(&defCfg);
    CHECK(!defCfg.enableDebugInterface);
    CHECK(!tb376fcDwc3ResolveDebugInterfaceEnable(false, 0u, false, 0u));
    CHECK(!tb376fcDwc3ResolveDebugInterfaceEnable(true, 0u, false, 0u));
    CHECK(!tb376fcDwc3ResolveDebugInterfaceEnable(true, 2u, false, 0u));
    CHECK(tb376fcDwc3ResolveDebugInterfaceEnable(true, 1u, false, 0u));
    CHECK(tb376fcDwc3ResolveDebugInterfaceEnable(true, 1u, true, 0u));
    CHECK(!tb376fcDwc3ResolveDebugInterfaceEnable(true, 1u, true, 1u));  // RO probe always overrides active!

    // Also verify nullptr cfg passed to tb376fcDwc3Start defaults to fail-closed prod isolation
    {
        MockSm8735UsbHw nullCfgHw;
        Tb376fcDwc3Engine nullCfgEng;
        alignas(64) uint8_t eBuf[4096] = {};
        alignas(64) uint8_t cBuf[4096] = {};
        nullCfgHw.addDma(UINT64_C(0x8c7000000), eBuf, sizeof(eBuf));
        nullCfgHw.addDma(UINT64_C(0x8c7001000), cBuf, sizeof(cBuf));
        Tb376fcDwc3DmaArena dma = { eBuf, UINT64_C(0x8c7000000), 256u, cBuf, UINT64_C(0x8c7001000), 4096u };
        Tb376fcDwc3Ops ops = nullCfgHw.makeOps(true);
        CHECK(tb376fcDwc3Start(&nullCfgEng, &ops, &dma, nullptr) == TB376FC_USB_OK);
        CHECK(!nullCfgEng.cfg.enableDebugInterface);
        CHECK(nullCfgEng.bulkEps[2].usbEpAddr == 0u && nullCfgEng.bulkEps[2].trbRingVirt == nullptr);
        CHECK(nullCfgEng.bulkEps[3].usbEpAddr == 0u && nullCfgEng.bulkEps[3].trbRingVirt == nullptr);
    }

    // 2. Bring up DWC3 in production mode (enableDebugInterface = false)
    ActiveDwc3Fixture f;
    CHECK(f.bringUpConfigured(false, TB376FC_DWC3_DSTS_HIGHSPEED));

    constexpr uint32_t kProdDalepena =
        (1u << TB376FC_USB_PHY_EP0_OUT) |
        (1u << TB376FC_USB_PHY_EP0_IN) |
        (1u << TB376FC_USB_PHY_EP_MUX_OUT) |
        (1u << TB376FC_USB_PHY_EP_MUX_IN) |
        (1u << TB376FC_USB_PHY_EP_NCM_INT_IN);  // 0x8F (bits 4 & 5 strictly 0!)
    CHECK(f.hw.regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DALEPENA] == kProdDalepena);
    CHECK(f.hw.depCmdCount[TB376FC_USB_PHY_EP_DBG_OUT] == 0u);
    CHECK(f.hw.depCmdCount[TB376FC_USB_PHY_EP_DBG_IN] == 0u);
    CHECK(f.engine.bulkEps[0].enabled && f.engine.bulkEps[1].enabled);
    CHECK(!f.engine.bulkEps[2].enabled && !f.engine.bulkEps[3].enabled);
    CHECK(f.engine.bulkEps[2].trbRingVirt == nullptr && f.engine.bulkEps[3].trbRingVirt == nullptr);
    for (uint32_t off = 0x800u; off < 0xc00u; ++off) {
        CHECK(f.ctrlBuf[off] == 0u);
    }

    auto ep0InReq = [&](uint8_t bmReq, uint8_t bReq, uint16_t wVal, uint16_t wIdx, uint16_t wLen,
                        std::vector<uint8_t> *outData) -> bool {
        const uint32_t stallsBefore = f.engine.ep0StallCount;
        f.engine.ep0SetupVirt[0] = bmReq;
        f.engine.ep0SetupVirt[1] = bReq;
        writeLe16(f.engine.ep0SetupVirt + 2, wVal);
        writeLe16(f.engine.ep0SetupVirt + 4, wIdx);
        writeLe16(f.engine.ep0SetupVirt + 6, wLen);
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        uint32_t proc = 0u;
        if (tb376fcDwc3PollEvents(&f.engine, &proc) != TB376FC_USB_OK) {
            return false;
        }
        if (f.engine.ep0StallCount != stallsBefore) {
            return false;
        }
        outData->assign(f.engine.ep0DataVirt, f.engine.ep0DataVirt + f.engine.ep0DataLen);
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERNOTREADY,
                         TB376FC_DWC3_DEPEVT_STATUS_CTRL_STATUS);
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        return tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK;
    };

    auto ep0NoDataReq = [&](uint8_t bmReq, uint8_t bReq, uint16_t wVal, uint16_t wIdx) -> bool {
        const uint32_t stallsBefore = f.engine.ep0StallCount;
        f.engine.ep0SetupVirt[0] = bmReq;
        f.engine.ep0SetupVirt[1] = bReq;
        writeLe16(f.engine.ep0SetupVirt + 2, wVal);
        writeLe16(f.engine.ep0SetupVirt + 4, wIdx);
        writeLe16(f.engine.ep0SetupVirt + 6, 0u);
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        uint32_t proc = 0u;
        if (tb376fcDwc3PollEvents(&f.engine, &proc) != TB376FC_USB_OK) {
            return false;
        }
        if (f.engine.ep0StallCount != stallsBefore) {
            return false;
        }
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERNOTREADY,
                         TB376FC_DWC3_DEPEVT_STATUS_CTRL_STATUS);
        f.hw.pushEpEvent(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
        return tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK;
    };

    auto verifyProdConfigDescriptor = [&](bool expectSuperSpeed) -> bool {
        std::vector<uint8_t> cfgBytes;
        CHECK(ep0InReq(0x80u, TB376FC_USB_REQ_GET_DESCRIPTOR,
                       static_cast<uint16_t>(TB376FC_USB_DT_CONFIG << 8), 0u, 255u, &cfgBytes));
        CHECK(cfgBytes.size() == (expectSuperSpeed ? 121u : 103u));
        CHECK(readLe16(cfgBytes.data() + 2) == cfgBytes.size());
        CHECK(cfgBytes[4] == 3u);  // bNumInterfaces = 3 (IF 0 Vendor, IF 1 NCM Ctrl, IF 2 NCM Data)

        bool sawIad = false, sawUnion = false, sawIf0 = false, sawNcmCtrl = false, sawNcmData1 = false;
        size_t pos = 0u;
        while (pos < cfgBytes.size()) {
            const uint8_t dLen = cfgBytes[pos];
            CHECK(dLen >= 2u && pos + dLen <= cfgBytes.size());
            const uint8_t dType = cfgBytes[pos + 1u];
            if (dType == TB376FC_USB_DT_INTERFACE) {
                CHECK(dLen >= 9u);
                const uint8_t ifNum = cfgBytes[pos + 2u];
                const uint8_t alt = cfgBytes[pos + 3u];
                const uint8_t cls = cfgBytes[pos + 5u];
                const uint8_t sub = cfgBytes[pos + 6u];
                CHECK(ifNum < 3u);
                // ZERO Debug Console interface anywhere in production descriptor!
                CHECK(!(cls == TB376FC_USB_DEBUG_CLASS && sub == TB376FC_USB_DEBUG_SUBCLASS));
                if (ifNum == 0u) sawIf0 = true;
                if (ifNum == 1u && cls == 0x02u && sub == 0x0du) sawNcmCtrl = true;
                if (ifNum == 2u && alt == 1u && cls == 0x0au) sawNcmData1 = true;
            } else if (dType == TB376FC_USB_DT_ENDPOINT) {
                CHECK(dLen >= 7u);
                const uint8_t epAddr = cfgBytes[pos + 2u];
                // ZERO Debug Bulk EP 0x02 / 0x82 anywhere in production descriptor!
                CHECK(epAddr != 0x02u && epAddr != 0x82u);
                CHECK(epAddr == 0x83u || epAddr == 0x01u || epAddr == 0x81u);
            } else if (dType == 0x0bu) {  // IAD
                CHECK(dLen >= 8u && cfgBytes[pos + 2u] == 1u && cfgBytes[pos + 3u] == 2u);
                sawIad = true;
            } else if (dType == 0x24u && dLen >= 5u && cfgBytes[pos + 2u] == 0x06u) {  // CDC Union
                CHECK(cfgBytes[pos + 3u] == 1u && cfgBytes[pos + 4u] == 2u);
                sawUnion = true;
            }
            pos += dLen;
        }
        CHECK(sawIf0 && sawNcmCtrl && sawNcmData1 && sawIad && sawUnion);
        return true;
    };

    // 3. Verify High-Speed production config descriptor, hidden debug string #5, & EP0 guards
    CHECK(verifyProdConfigDescriptor(false));
    std::vector<uint8_t> strBuf;
    CHECK(!ep0InReq(0x80u, TB376FC_USB_REQ_GET_DESCRIPTOR,
                    static_cast<uint16_t>((TB376FC_USB_DT_STRING << 8) | 5u), 0x0409u, 255u, &strBuf));
    CHECK(ep0InReq(0x80u, TB376FC_USB_REQ_GET_DESCRIPTOR,
                   static_cast<uint16_t>((TB376FC_USB_DT_STRING << 8) | 7u), 0x0409u, 255u, &strBuf));

    // Out-of-range IF 3 and disabled EPs 0x02 / 0x82 must STALL with 0 DEPCMD touches on phyEp 4/5
    CHECK(!ep0InReq(0x81u, TB376FC_USB_REQ_GET_STATUS, 0u, 3u, 2u, &strBuf));
    CHECK(!ep0InReq(0x81u, TB376FC_USB_REQ_GET_INTERFACE, 0u, 3u, 1u, &strBuf));
    CHECK(!ep0NoDataReq(0x01u, TB376FC_USB_REQ_SET_INTERFACE, 1u, 3u));
    CHECK(!ep0InReq(0x82u, TB376FC_USB_REQ_GET_STATUS, 0u, 0x02u, 2u, &strBuf));
    CHECK(!ep0InReq(0x82u, TB376FC_USB_REQ_GET_STATUS, 0u, 0x82u, 2u, &strBuf));
    CHECK(!ep0NoDataReq(0x02u, TB376FC_USB_REQ_CLEAR_FEATURE, 0u, 0x02u));
    CHECK(!ep0NoDataReq(0x02u, TB376FC_USB_REQ_SET_FEATURE, 0u, 0x82u));
    CHECK(f.hw.depCmdCount[TB376FC_USB_PHY_EP_DBG_OUT] == 0u);
    CHECK(f.hw.depCmdCount[TB376FC_USB_PHY_EP_DBG_IN] == 0u);

    // 4. Direct Bulk submit, spurious event & DebugLog session attach must all fail closed
    alignas(64) uint8_t dummyDma[512] = {};
    const uint64_t kDummyPa = UINT64_C(0x8c7100000);
    f.hw.addDma(kDummyPa, dummyDma, sizeof(dummyDma));
    CHECK(tb376fcDwc3SubmitBulkOut(&f.engine, TB376FC_USB_PHY_EP_DBG_OUT, dummyDma, kDummyPa, 64u, 1u) ==
          TB376FC_USB_ERR_NOT_CONFIGURED);
    CHECK(tb376fcDwc3SubmitBulkIn(&f.engine, TB376FC_USB_PHY_EP_DBG_IN, dummyDma, kDummyPa, 64u, 2u) ==
          TB376FC_USB_ERR_NOT_CONFIGURED);
    f.hw.pushEpEvent(TB376FC_USB_PHY_EP_DBG_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
    f.hw.pushEpEvent(TB376FC_USB_PHY_EP_DBG_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
    uint32_t proc = 0u;
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK && proc == 2u);
    CHECK(!f.engine.hasLastCompletion);

    Tb376fcUsbBulkRouter router;
    tb376fcUsbBulkRouterInit(&router);
    uint8_t dbgRing[512] = {};
    alignas(64) uint8_t dbgTx[512] = {};
    alignas(64) uint8_t dbgRx[512] = {};
    f.hw.addDma(UINT64_C(0x8c7101000), dbgTx, sizeof(dbgTx));
    f.hw.addDma(UINT64_C(0x8c7102000), dbgRx, sizeof(dbgRx));
    Tb376fcUsbDbgSession dbg;
    CHECK(tb376fcUsbDbgInit(&dbg, dbgRing, sizeof(dbgRing), dbgTx, UINT64_C(0x8c7101000), sizeof(dbgTx),
                            dbgRx, UINT64_C(0x8c7102000), sizeof(dbgRx)) == TB376FC_USBDBG_OK);
    CHECK(tb376fcUsbDbgAttachEngine(&dbg, &f.engine, &router) == TB376FC_USBDBG_ERR_DISABLED);

    // 5. Bind CDC-NCM datapath & EP0 handler; verify IF 1 (Control) + IF 2 (Data) + Notification wIndex == 1
    alignas(64) uint8_t ncmTx[4096] = {};
    alignas(64) uint8_t ncmRx[4096] = {};
    const uint64_t kNcmTxPa = UINT64_C(0x8c7110000);
    const uint64_t kNcmRxPa = UINT64_C(0x8c7112000);
    f.hw.addDma(kNcmTxPa, ncmTx, sizeof(ncmTx));
    f.hw.addDma(kNcmRxPa, ncmRx, sizeof(ncmRx));
    Tb376fcUsbNcmEngine ncm;
    CHECK(tb376fcUsbNcmInit(&ncm, ncmTx, kNcmTxPa, sizeof(ncmTx), ncmRx, kNcmRxPa, sizeof(ncmRx)) == TB376FC_USBNCM_OK);
    uint32_t rxDeliveredCount = 0u;
    tb376fcUsbNcmSetRxCallback(
        &ncm,
        [](void *ctx, const uint8_t *, uint32_t, uint16_t) { *static_cast<uint32_t *>(ctx) += 1u; },
        &rxDeliveredCount);
    CHECK(tb376fcUsbNcmAttachEngine(&ncm, &f.engine, &router) == TB376FC_USBNCM_OK);
    gHostTestEp0Ncm = &ncm;

    CHECK(!ep0InReq(0xa1u, TB376FC_NCM_REQ_GET_NTB_PARAMETERS, 0u, 2u, 28u, &strBuf));  // IF 2 is Data, not Ctrl!
    CHECK(ep0InReq(0xa1u, TB376FC_NCM_REQ_GET_NTB_PARAMETERS, 0u, 1u, 28u, &strBuf));
    CHECK(strBuf.size() == 28u && readLe16(strBuf.data()) == 28u && ncm.ctrlReqsHandled == 1u);

    CHECK(ep0NoDataReq(0x01u, TB376FC_USB_REQ_SET_INTERFACE, 1u, 2u));
    CHECK(f.engine.ncmDataAlt == 1u && f.engine.ncmIntActive);
    // Verify NETWORK_CONNECTION notification sent on EP 0x83 carries ctrlIface wIndex == 1!
    CHECK(f.engine.ncmIntBufVirt[0] == 0xa1u && f.engine.ncmIntBufVirt[1] == 0x00u &&
          f.engine.ncmIntBufVirt[4] == 1u);
    f.hw.pushEpEvent(TB376FC_USB_PHY_EP_NCM_INT_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    // Second queued notification (CONNECTION_SPEED_CHANGE) also carries ctrlIface wIndex == 1!
    CHECK(f.engine.ncmIntActive && f.engine.ncmIntBufVirt[1] == 0x2au && f.engine.ncmIntBufVirt[4] == 1u);
    f.hw.pushEpEvent(TB376FC_USB_PHY_EP_NCM_INT_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE);
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(f.engine.ncmIntSentCount == 2u);

    CHECK(tb376fcUsbNcmPoll(&ncm) == TB376FC_USBNCM_OK && ncm.rxArmed);

    const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
    const uint8_t hostMac[6] = { 0x02, 0x54, 0x42, 0x37, 0x6f, 0xc2 };
    const uint8_t arpPay[28] = { 0x00, 0x01, 0x08, 0x00, 6, 4, 0x00, 0x01 };
    uint8_t ethFrame[128] = {};
    uint32_t ethLen = 0u;
    CHECK(tb376fcUsbNcmEthBuildFrame(bcast, hostMac, TB376FC_ETH_TYPE_ARP, arpPay, sizeof(arpPay),
                                     true, ethFrame, sizeof(ethFrame), &ethLen) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmEnqueueTxFrame(&ncm, ethFrame, ethLen) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmPoll(&ncm) == TB376FC_USBNCM_OK);
    std::vector<uint8_t> outNtb;
    CHECK(f.hw.completeBulkIn(TB376FC_USB_PHY_EP_MUX_IN, &outNtb));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(ncm.txNtbsSent == 1ull);

    // 6. Isolation persists across SET_CONFIGURATION(0->1), DISCONN/USBRST, and SoftReset (SuperSpeed)!
    CHECK(ep0NoDataReq(0x00u, TB376FC_USB_REQ_SET_CONFIGURATION, 0u, 0u));
    CHECK(ep0NoDataReq(0x00u, TB376FC_USB_REQ_SET_CONFIGURATION, 1u, 0u));
    CHECK(f.hw.regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DALEPENA] == kProdDalepena);

    f.hw.pushDeviceEvent(TB376FC_DWC3_DEVT_DISCONN);
    f.hw.pushDeviceEvent(TB376FC_DWC3_DEVT_USBRST);
    f.hw.pushDeviceEvent(TB376FC_DWC3_DEVT_CONNECTDONE);
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(ep0NoDataReq(0x00u, TB376FC_USB_REQ_SET_CONFIGURATION, 1u, 0u));
    CHECK(f.hw.regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DALEPENA] == kProdDalepena);

    CHECK(tb376fcDwc3SoftReset(&f.engine) == TB376FC_USB_OK);
    f.hw.regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DSTS] =
        (f.hw.regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DSTS] & ~TB376FC_DWC3_DSTS_CONNECTSPD_MASK) |
        TB376FC_DWC3_DSTS_SUPERSPEED;
    f.hw.pushDeviceEvent(TB376FC_DWC3_DEVT_USBRST);
    f.hw.pushDeviceEvent(TB376FC_DWC3_DEVT_CONNECTDONE);
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(ep0NoDataReq(0x00u, TB376FC_USB_REQ_SET_CONFIGURATION, 1u, 0u));
    CHECK(verifyProdConfigDescriptor(true));
    CHECK(f.hw.regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DALEPENA] == kProdDalepena);
    CHECK(f.hw.depCmdCount[TB376FC_USB_PHY_EP_DBG_OUT] == 0u);
    CHECK(f.hw.depCmdCount[TB376FC_USB_PHY_EP_DBG_IN] == 0u);

    // Re-activate NCM IF 2 Alt 1 after SuperSpeed reset & deliver host->device NTB16 frame
    CHECK(ep0NoDataReq(0x01u, TB376FC_USB_REQ_SET_INTERFACE, 1u, 2u));
    CHECK(tb376fcUsbNcmPoll(&ncm) == TB376FC_USBNCM_OK && ncm.rxArmed);
    uint8_t rxNtb[1024] = {};
    Tb376fcNcmNtbParams hp;
    tb376fcUsbNcmDefaultParams(&hp, sizeof(rxNtb));
    Tb376fcNcmTxBuilder htx;
    uint32_t rxNtbLen = 0u;
    CHECK(tb376fcUsbNcmTxBegin(&htx, rxNtb, sizeof(rxNtb), &hp, sizeof(rxNtb), 1514u, 1u, true) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmTxAddDatagram(&htx, ethFrame, ethLen) == TB376FC_USBNCM_OK);
    CHECK(tb376fcUsbNcmTxFinalize(&htx, 1024u, &rxNtbLen, nullptr) == TB376FC_USBNCM_OK);
    CHECK(f.hw.completeBulkOut(TB376FC_USB_PHY_EP_MUX_OUT, rxNtb, rxNtbLen));
    CHECK(tb376fcDwc3PollEvents(&f.engine, &proc) == TB376FC_USB_OK);
    CHECK(rxDeliveredCount == 1u);

    gHostTestEp0Ncm = nullptr;
    tb376fcUsbNcmDetach(&ncm);

    // 7. Verify mode (enableDebugInterface=true) retains full 4-interface (126 B HS) layout & 0xBF DALEPENA
    ActiveDwc3Fixture vf;
    CHECK(vf.bringUpConfigured(true, TB376FC_DWC3_DSTS_HIGHSPEED));
    CHECK(vf.hw.regs[TB376FC_USB_DWC3_BASE + TB376FC_DWC3_DALEPENA] == 0xbfu);
    CHECK(vf.hw.depCmdCount[TB376FC_USB_PHY_EP_DBG_OUT] >= 2u);
    CHECK(vf.hw.depCmdCount[TB376FC_USB_PHY_EP_DBG_IN] >= 2u);
    CHECK(vf.engine.bulkEps[2].enabled && vf.engine.bulkEps[3].enabled);
    return true;
}

}  // namespace

int main() {
    struct TestCase {
        const char *name;
        bool (*fn)();
    };
    const TestCase cases[] = {
        { "dma_bounds_and_forbidden_exclusions", testDmaBoundsAndExclusions },
        { "fail_closed_and_ro_probe", testFailClosedAndRoProbe },
        { "lock_free_ring_wraparound", testLockFreeRingWraparound },
        { "debuglog_framed_packetizer", testDebugLogPacketizer },
        { "live_debuglog_over_dwc3", testLiveDebugLogOverDwc3 },
        { "ethernet_frames_and_filter", testEthernetFramesAndFilter },
        { "ntb16_multi_datagram_roundtrip", testNtb16MultiDatagramRoundtrip },
        { "malformed_ntb16_rejection", testMalformedNtb16Rejection },
        { "ncm_control_requests_and_24A446_abi", testNcmControlRequestsAndAbi },
        { "coexistence_and_smmu_fault_quiesce", testCoexistenceAndSmmuFaultQuiesce },
        { "dwc3_error_recovery_and_ep0_guards", testDwc3ErrorRecoveryAndEp0Guards },
        { "cache_pull_safety_and_ncm_busy_retry", testCachePullSafetyAndNcmBusyRetry },
        { "dbg_tx_busy_retry_and_ncm_init_linkup", testDbgTxBusyRetryAndNcmInitLinkUp },
        { "cmd_reboot_wakes_gpu_autoloop_directly", testCmdRebootWakesGpuAutoloopDirectly },
        { "cmd_swipe_profiles_1_to_15_and_bounds", testCmdSwipeWidenedProfiles },
        { "cmd_perf_ctrl_and_pull_roundtrip", testCmdPerfCtrlAndPullRoundtrip },
        { "prod_usb_debug_isolation_and_ncm_continuity", testProdUsbDebugIsolationAndNcmContinuity },
    };

    int passed = 0;
    const int total = static_cast<int>(sizeof(cases) / sizeof(cases[0]));
    for (int i = 0; i < total; ++i) {
        if (cases[i].fn()) {
            std::printf("PASS [%d/%d] %s\n", i + 1, total, cases[i].name);
            ++passed;
        } else {
            std::printf("FAIL [%d/%d] %s\n", i + 1, total, cases[i].name);
        }
    }
    std::printf("SUMMARY: %d/%d tests passed (%d failures)\n", passed, total, gFailures);
    return (passed == total && gFailures == 0) ? 0 : 1;
}
