// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan Unit & Integration Test Suite for Tier-2A:
// DWC3 QSCRATCH VBUS-Track & PHY Suspend (Tb376fcDwc3Usb)
#include "Tb376fcDwc3Usb.h"
#include "Tb376fcDwc3VbusTrack.h"

#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>

extern "C" {
int tb376fcDwc3HostTestVbusSuspend(Tb376fcDwc3Engine *engine, Tb376fcUsbVbusRegSnap *outSnap);
int tb376fcDwc3HostTestVbusResume(Tb376fcDwc3Engine *engine, Tb376fcUsbVbusRegSnap *outSnap);
}

// Stubs required by Tb376fcDwc3Usb.cpp when built with -DTB376FC_USB_HOST_TEST=1
static uint8_t gStubNcmLastAlt = 0xffu;
static uint32_t gStubNcmAltCalls = 0u;
static uint32_t gStubNcmEp0Calls = 0u;

extern "C" {
volatile uint32_t tb376fc_ncm_en0_attached = 0u;
volatile uint32_t tb376fc_ncm_en0_ipv4_ok = 0u;
volatile uint64_t tb376fc_ncm_en0_rx_pkts = 0ull;
volatile uint64_t tb376fc_ncm_en0_tx_pkts = 0ull;
volatile uint64_t tb376fc_ncm_en0_arp_rx = 0ull;
volatile uint64_t tb376fc_ncm_en0_icmp_rx = 0ull;
volatile uint64_t tb376fc_ncm_en0_arp_tx = 0ull;
volatile uint64_t tb376fc_ncm_en0_icmp_tx = 0ull;

int tb376fc_usb_ncm_handle_ep0(
    const Tb376fcUsbSetupPacket *setup,
    const uint8_t * /*dataOut*/,
    uint32_t /*dataOutLen*/,
    uint8_t *dataIn,
    uint32_t dataInCap,
    uint32_t *outDataInLen) {
    gStubNcmEp0Calls++;
    if (setup && (setup->bmRequestType & 0x80u) != 0u && dataIn && dataInCap >= 28u && outDataInLen) {
        std::memset(dataIn, 0, 28u);
        dataIn[0] = 28u;
        *outDataInLen = 28u;
    }
    return 0;
}

void tb376fc_usb_ncm_on_alt_setting(uint8_t altSetting) {
    gStubNcmLastAlt = altSetting;
    gStubNcmAltCalls++;
}

void tb376fc_usb_ncm_net_poll(void) {}
}  // extern "C"

namespace {

static int gFailures = 0;
static int gChecks = 0;

#define CHECK(cond, msg)                                                            \
    do {                                                                            \
        gChecks++;                                                                  \
        if (!(cond)) {                                                              \
            std::fprintf(stderr, "FAIL (%s:%d): %s\n", __FILE__, __LINE__, (msg));  \
            gFailures++;                                                            \
        }                                                                           \
    } while (0)

// ============================================================================
// Mock SM8735P DWC3 + QSCRATCH + APPS_SMMU + GCC Hardware Model
// ============================================================================
struct WriteLogEntry {
    uint64_t pa;
    uint32_t val;
    uint64_t elapsedUs;
};

struct MockUsbHw {
    // QSCRATCH
    uint32_t qsRam1 = 0u;
    uint32_t qsGeneralCfg = 0x00000100u;
    uint32_t qsHsPhyCtrl = 0x10101234u;   // SW_SESSVLD_SEL | UTMI_VBUS_VALID | unrelated bits
    uint32_t qsSsPhyCtrl = 0x01005678u;   // LANE0_PWR_PRESENT | unrelated bits
    uint32_t qsPwrIrqStat = 0u;
    uint32_t qsPwrIrqMask = 0u;

    // DWC3 Core
    uint32_t gctl = 0x00002000u;          // PRTCAPDIR=DEVICE
    uint32_t gsts = 0x00000000u;
    uint32_t gsnpsid = 0x33313930u;       // DWC31
    uint32_t verNumber = 0x31393061u;
    uint32_t verType = 0x67612a2au;
    uint32_t gusb2phycfg0 = 0x40102408u;  // SUSPHY=0 initially
    uint32_t gusb3pipectl0 = 0x010c0002u; // SUSPHY=0 initially
    uint32_t dcfg = 0x00080000u;
    uint32_t dctl = 0u;
    uint32_t devten = 0u;
    uint32_t dsts = TB376FC_DWC3_DSTS_DEVCTRLHLT;
    uint32_t dalepena = 0u;
    uint32_t gevntadrlo0 = 0u;
    uint32_t gevntadrhi0 = 0u;
    uint32_t gevntsiz0 = 0u;
    uint32_t gevntcount0 = 0u;
    uint32_t depcmdpar[32][3] = {};
    uint32_t depcmd[32] = {};
    uint32_t nextRscIdx = 1u;

    // SMMU (SM8735P CB3 SID 0x40 S1-bypass)
    uint32_t smmuScr0 = 0x00000008u;      // EXIDENABLE
    uint32_t smmuIdr0 = 0x08000180u;      // SMS=1, EXIDS=1, NUMSMRG=128
    uint32_t smmuIdr1 = 0x20000040u;      // 4K pages, globalPages=8, numCb=64, numS2Cb=0
    uint32_t smmuIdr2 = 0x00000111u;      // 36-bit IAS/OAS/UBS
    uint32_t smmuSgfsr = 0u;
    uint32_t smmuSmr[128] = {};
    uint32_t smmuS2cr[128] = {};
    uint32_t smmuCbar[64] = {};
    uint32_t smmuCba2r[64] = {};
    uint32_t smmuSctlr[64] = {};
    uint32_t smmuCbFsr[64] = {};

    // Fault injection & trace logs
    bool injectHaltTimeout = false;
    bool injectCsftrstTimeout = false;
    bool injectForbiddenWriteHit = false;
    bool injectPhySoftRstHit = false;
    bool injectCoreSoftRstHit = false;
    uint64_t totalUdelayUs = 0ull;
    std::vector<WriteLogEntry> writes;
    std::vector<uint32_t> delaysUs;
    uint32_t endTransferCount = 0u;
    uint32_t csftrstCount = 0u;

    // Event buffer DMA mirror for injecting USB events
    uint8_t *evtVirt = nullptr;
    uint32_t evtBytes = 0u;
    uint32_t evtWriteOff = 0u;

    MockUsbHw() {
        // Pre-configure SMMU slot 3 -> bank 3 as already S1-bypass for SID 0x40 (matches live TB376FC CB3)
        smmuSmr[3] = TB376FC_USB_SMMU_SID;
        smmuS2cr[3] = (1u << 10) | 3u;
        smmuCbar[3] = TB376FC_USB_SMMU_CBAR_S1_BYPASS;
        smmuCba2r[3] = TB376FC_USB_SMMU_CBA2R_VA64;
        smmuSctlr[3] = 0u;
        smmuCbFsr[3] = 0x400u;  // FSR_FORMAT permanently set on QSMMU-500 (masked out!)
    }

    void pushEvent(uint32_t rawEvt) {
        if (!evtVirt || evtBytes == 0u) return;
        evtVirt[evtWriteOff + 0u] = static_cast<uint8_t>(rawEvt & 0xffu);
        evtVirt[evtWriteOff + 1u] = static_cast<uint8_t>((rawEvt >> 8) & 0xffu);
        evtVirt[evtWriteOff + 2u] = static_cast<uint8_t>((rawEvt >> 16) & 0xffu);
        evtVirt[evtWriteOff + 3u] = static_cast<uint8_t>((rawEvt >> 24) & 0xffu);
        evtWriteOff = (evtWriteOff + 4u) % evtBytes;
        gevntcount0 += 4u;
    }
};

static int mockRead32(void *rawCtx, uint64_t pa, uint32_t *outVal) {
    MockUsbHw *hw = static_cast<MockUsbHw *>(rawCtx);
    if (!hw || !outVal) return -1;

    // GCC read-only probe registers
    if (pa >= TB376FC_USB_GCC_BASE && pa < TB376FC_USB_GCC_BASE + TB376FC_USB_GCC_WINDOW) {
        const uint32_t off = static_cast<uint32_t>(pa - TB376FC_USB_GCC_BASE);
        switch (off) {
            case TB376FC_GCC_QUSB2PHY_PRIM_BCR:
            case TB376FC_GCC_USB30_PRIM_BCR:
                *outVal = 0u;
                return 0;
            case TB376FC_GCC_USB30_PRIM_GDSCR:
            case TB376FC_GCC_USB3_PHY_GDSCR:
                *outVal = TB376FC_GCC_GDSCR_PWR_ON;
                return 0;
            case TB376FC_GCC_USB30_PRIM_MASTER_CBCR:
            case TB376FC_GCC_USB30_PRIM_SLEEP_CBCR:
            case TB376FC_GCC_USB30_PRIM_MOCK_UTMI_CBCR:
            case TB376FC_GCC_CFG_NOC_USB3_PRIM_AXI_CBCR:
            case TB376FC_GCC_AGGRE_USB3_PRIM_AXI_CBCR:
            case TB376FC_GCC_USB3_PRIM_PHY_AUX_CBCR:
            case TB376FC_GCC_USB3_PRIM_PHY_COM_AUX_CBCR:
            case TB376FC_GCC_USB3_PRIM_PHY_PIPE_CBCR:
                *outVal = TB376FC_GCC_CBCR_CLK_ENABLE;
                return 0;
            default:
                *outVal = 0u;
                return 0;
        }
    }

    // APPS SMMU
    if (pa >= TB376FC_USB_APPS_SMMU_BASE && pa < TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_APPS_SMMU_WINDOW) {
        const uint64_t off = pa - TB376FC_USB_APPS_SMMU_BASE;
        if (off == TB376FC_USB_SMMU_GR0_sCR0) { *outVal = hw->smmuScr0; return 0; }
        if (off == TB376FC_USB_SMMU_GR0_IDR0) { *outVal = hw->smmuIdr0; return 0; }
        if (off == TB376FC_USB_SMMU_GR0_IDR1) { *outVal = hw->smmuIdr1; return 0; }
        if (off == TB376FC_USB_SMMU_GR0_IDR2) { *outVal = hw->smmuIdr2; return 0; }
        if (off == TB376FC_USB_SMMU_GR0_sGFSR) { *outVal = hw->smmuSgfsr; return 0; }
        if (off >= TB376FC_USB_SMMU_GR0_SMR_BASE && off < TB376FC_USB_SMMU_GR0_SMR_BASE + 128ull * 4ull) {
            *outVal = hw->smmuSmr[(off - TB376FC_USB_SMMU_GR0_SMR_BASE) / 4ull];
            return 0;
        }
        if (off >= TB376FC_USB_SMMU_GR0_S2CR_BASE && off < TB376FC_USB_SMMU_GR0_S2CR_BASE + 128ull * 4ull) {
            *outVal = hw->smmuS2cr[(off - TB376FC_USB_SMMU_GR0_S2CR_BASE) / 4ull];
            return 0;
        }
        if (off >= 0x1000ull && off < 0x1000ull + 64ull * 4ull) {
            *outVal = hw->smmuCbar[(off - 0x1000ull) / 4ull];
            return 0;
        }
        if (off >= 0x1800ull && off < 0x1800ull + 64ull * 4ull) {
            *outVal = hw->smmuCba2r[(off - 0x1800ull) / 4ull];
            return 0;
        }
        if (off >= 8ull * 0x1000ull) {
            const uint64_t cb = (off - 8ull * 0x1000ull) / 0x1000ull;
            const uint64_t cbOff = (off - 8ull * 0x1000ull) % 0x1000ull;
            if (cb < 64ull) {
                if (cbOff == TB376FC_USB_SMMU_CB_SCTLR_OFF) { *outVal = hw->smmuSctlr[cb]; return 0; }
                if (cbOff == TB376FC_USB_SMMU_CB_FSR_OFF) { *outVal = hw->smmuCbFsr[cb]; return 0; }
            }
        }
        *outVal = 0u;
        return 0;
    }

    // QSCRATCH
    if (pa == TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_RAM1_REG) { *outVal = hw->qsRam1; return 0; }
    if (pa == TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_GENERAL_CFG) { *outVal = hw->qsGeneralCfg; return 0; }
    if (pa == TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_HS_PHY_CTRL) { *outVal = hw->qsHsPhyCtrl; return 0; }
    if (pa == TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_SS_PHY_CTRL) { *outVal = hw->qsSsPhyCtrl; return 0; }
    if (pa == TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_PWR_EVNT_IRQ_STAT) { *outVal = hw->qsPwrIrqStat; return 0; }
    if (pa == TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_PWR_EVNT_IRQ_MASK) { *outVal = hw->qsPwrIrqMask; return 0; }

    // DWC3 Core
    if (pa >= TB376FC_USB_DWC3_BASE && pa < TB376FC_USB_DWC3_BASE + TB376FC_USB_DWC3_WINDOW) {
        const uint32_t off = static_cast<uint32_t>(pa - TB376FC_USB_DWC3_BASE);
        switch (off) {
            case TB376FC_DWC3_GCTL: *outVal = hw->gctl; return 0;
            case TB376FC_DWC3_GSTS: *outVal = hw->gsts; return 0;
            case TB376FC_DWC3_GSNPSID: *outVal = hw->gsnpsid; return 0;
            case TB376FC_DWC3_VER_NUMBER: *outVal = hw->verNumber; return 0;
            case TB376FC_DWC3_VER_TYPE: *outVal = hw->verType; return 0;
            case TB376FC_DWC3_GUID: *outVal = 0x12345678u; return 0;
            case TB376FC_DWC3_GHWPARAMS1: *outVal = (1u << 15); return 0;
            case TB376FC_DWC3_GHWPARAMS3: *outVal = (16u << 12) | (8u << 18); return 0;
            case TB376FC_DWC3_GUSB2PHYCFG0: *outVal = hw->gusb2phycfg0; return 0;
            case TB376FC_DWC3_GUSB3PIPECTL0: *outVal = hw->gusb3pipectl0; return 0;
            case TB376FC_DWC3_DCFG: *outVal = hw->dcfg; return 0;
            case TB376FC_DWC3_DCTL: *outVal = hw->dctl; return 0;
            case TB376FC_DWC3_DEVTEN: *outVal = hw->devten; return 0;
            case TB376FC_DWC3_DSTS: *outVal = hw->dsts; return 0;
            case TB376FC_DWC3_DALEPENA: *outVal = hw->dalepena; return 0;
            case TB376FC_DWC3_GEVNTADRLO(0u): *outVal = hw->gevntadrlo0; return 0;
            case TB376FC_DWC3_GEVNTADRHI(0u): *outVal = hw->gevntadrhi0; return 0;
            case TB376FC_DWC3_GEVNTSIZ(0u): *outVal = hw->gevntsiz0; return 0;
            case TB376FC_DWC3_GEVNTCOUNT(0u): *outVal = hw->gevntcount0; return 0;
            default:
                if (off >= TB376FC_DWC3_DEPCMDPAR2(0u) && off <= TB376FC_DWC3_DEPCMD(31u)) {
                    const uint32_t ep = (off - TB376FC_DWC3_DEPCMDPAR2(0u)) / 0x10u;
                    const uint32_t sub = (off - TB376FC_DWC3_DEPCMDPAR2(0u)) % 0x10u;
                    if (sub == 0x0cu) {
                        *outVal = hw->depcmd[ep];
                        return 0;
                    }
                    *outVal = hw->depcmdpar[ep][sub / 4u];
                    return 0;
                }
                *outVal = 0u;
                return 0;
        }
    }
    return -1;
}

static int mockWrite32(void *rawCtx, uint64_t pa, uint32_t val) {
    MockUsbHw *hw = static_cast<MockUsbHw *>(rawCtx);
    if (!hw) return -1;

    hw->writes.push_back({pa, val, hw->totalUdelayUs});

    if (tb376fc_usb_vbus_is_forbidden_write_pa(pa)) {
        hw->injectForbiddenWriteHit = true;
        return -1;
    }

    if (pa == TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_HS_PHY_CTRL) {
        hw->qsHsPhyCtrl = val;
        return 0;
    }
    if (pa == TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_SS_PHY_CTRL) {
        hw->qsSsPhyCtrl = val;
        return 0;
    }

    if (pa >= TB376FC_USB_DWC3_BASE && pa < TB376FC_USB_DWC3_BASE + TB376FC_USB_DWC3_WINDOW) {
        const uint32_t off = static_cast<uint32_t>(pa - TB376FC_USB_DWC3_BASE);
        switch (off) {
            case TB376FC_DWC3_GCTL:
                if ((val & TB376FC_DWC3_GCTL_CORESOFTRESET) != 0u) {
                    hw->injectCoreSoftRstHit = true;
                    return -1;
                }
                hw->gctl = val;
                return 0;
            case TB376FC_DWC3_GUSB2PHYCFG0:
                if ((val & TB376FC_DWC3_GUSB2PHYCFG_PHYSOFTRST) != 0u) {
                    hw->injectPhySoftRstHit = true;
                    return -1;
                }
                hw->gusb2phycfg0 = val;
                return 0;
            case TB376FC_DWC3_GUSB3PIPECTL0:
                if ((val & TB376FC_DWC3_GUSB3PIPECTL_PHYSOFTRST) != 0u) {
                    hw->injectPhySoftRstHit = true;
                    return -1;
                }
                hw->gusb3pipectl0 = val;
                return 0;
            case TB376FC_DWC3_DCFG:
                hw->dcfg = val;
                return 0;
            case TB376FC_DWC3_DCTL:
                hw->dctl = val;
                if ((val & TB376FC_DWC3_DCTL_CSFTRST) != 0u) {
                    hw->csftrstCount++;
                    hw->evtWriteOff = 0u;
                    hw->gevntcount0 = 0u;
                    if (!hw->injectCsftrstTimeout) {
                        hw->dctl &= ~TB376FC_DWC3_DCTL_CSFTRST;
                    }
                }
                if ((val & TB376FC_DWC3_DCTL_RUN_STOP) != 0u) {
                    hw->dsts &= ~TB376FC_DWC3_DSTS_DEVCTRLHLT;
                } else if (!hw->injectHaltTimeout) {
                    hw->dsts |= TB376FC_DWC3_DSTS_DEVCTRLHLT;
                }
                return 0;
            case TB376FC_DWC3_DEVTEN:
                hw->devten = val;
                return 0;
            case TB376FC_DWC3_DALEPENA:
                hw->dalepena = val;
                return 0;
            case TB376FC_DWC3_GEVNTADRLO(0u):
                hw->gevntadrlo0 = val;
                return 0;
            case TB376FC_DWC3_GEVNTADRHI(0u):
                hw->gevntadrhi0 = val;
                return 0;
            case TB376FC_DWC3_GEVNTSIZ(0u):
                hw->gevntsiz0 = val;
                return 0;
            case TB376FC_DWC3_GEVNTCOUNT(0u):
                if (val <= hw->gevntcount0) {
                    hw->gevntcount0 -= val;
                } else {
                    hw->gevntcount0 = 0u;
                }
                return 0;
            default:
                if (off >= TB376FC_DWC3_DEPCMDPAR2(0u) && off <= TB376FC_DWC3_DEPCMD(31u)) {
                    const uint32_t ep = (off - TB376FC_DWC3_DEPCMDPAR2(0u)) / 0x10u;
                    const uint32_t sub = (off - TB376FC_DWC3_DEPCMDPAR2(0u)) % 0x10u;
                    if (sub == 0x0cu) {
                        const uint32_t opcode = val & 0xfu;
                        if (opcode == TB376FC_DWC3_DEPCMD_ENDTRANSFER) {
                            hw->endTransferCount++;
                        }
                        uint32_t outReg = val & ~TB376FC_DWC3_DEPCMD_CMDACT;
                        if (opcode == TB376FC_DWC3_DEPCMD_STARTTRANSFER) {
                            const uint32_t rsc = (hw->nextRscIdx++ & 0x7fu) | 1u;
                            outReg = (outReg & ~(TB376FC_DWC3_DEPCMD_PARAM_MASK << TB376FC_DWC3_DEPCMD_PARAM_SHIFT)) |
                                     (rsc << TB376FC_DWC3_DEPCMD_PARAM_SHIFT);
                        }
                        hw->depcmd[ep] = outReg;
                        return 0;
                    }
                    hw->depcmdpar[ep][sub / 4u] = val;
                    return 0;
                }
                return -1;
        }
    }
    return -1;
}

static void mockDsb(void * /*ctx*/) {}

static void mockUdelay(void *rawCtx, uint32_t usec) {
    MockUsbHw *hw = static_cast<MockUsbHw *>(rawCtx);
    if (hw) {
        hw->totalUdelayUs += usec;
        hw->delaysUs.push_back(usec);
    }
}

static void mockCacheFlush(void * /*ctx*/, void * /*va*/, uint64_t /*pa*/, size_t /*bytes*/) {}

static uint32_t makeDevEvt(uint32_t devEvtType, uint32_t info = 0u) {
    return TB376FC_DWC3_EVENT_DEVT_BIT | ((devEvtType & 0xfu) << 8) | ((info & 0x1ffu) << 16);
}

static uint32_t makeEpEvt(uint32_t phyEp, uint32_t evtType, uint32_t evtStatus = 0u) {
    return ((phyEp & 0x1fu) << 1) | ((evtType & 0xfu) << 6) | ((evtStatus & 0xfu) << 12);
}

static void simulateEp0SetupNoData(
    MockUsbHw &hw,
    Tb376fcDwc3Engine &eng,
    uint8_t bmReq,
    uint8_t bReq,
    uint16_t wVal,
    uint16_t wIdx) {
    eng.ep0SetupVirt[0] = bmReq;
    eng.ep0SetupVirt[1] = bReq;
    eng.ep0SetupVirt[2] = static_cast<uint8_t>(wVal & 0xffu);
    eng.ep0SetupVirt[3] = static_cast<uint8_t>((wVal >> 8) & 0xffu);
    eng.ep0SetupVirt[4] = static_cast<uint8_t>(wIdx & 0xffu);
    eng.ep0SetupVirt[5] = static_cast<uint8_t>((wIdx >> 8) & 0xffu);
    eng.ep0SetupVirt[6] = 0u;
    eng.ep0SetupVirt[7] = 0u;
    hw.pushEvent(makeEpEvt(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE));
    hw.pushEvent(makeEpEvt(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERNOTREADY,
                           TB376FC_DWC3_DEPEVT_STATUS_CTRL_STATUS));
    hw.pushEvent(makeEpEvt(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE));
    uint32_t processed = 0u;
    CHECK(tb376fcDwc3PollEvents(&eng, &processed) == TB376FC_USB_OK && processed == 3u,
          "EP0 no-data control transfer must complete cleanly");
}

static void simulateEp0GetDesc(MockUsbHw &hw, Tb376fcDwc3Engine &eng, uint8_t descType, uint8_t descIdx, uint16_t wLen) {
    eng.ep0SetupVirt[0] = 0x80u;
    eng.ep0SetupVirt[1] = TB376FC_USB_REQ_GET_DESCRIPTOR;
    eng.ep0SetupVirt[2] = descIdx;
    eng.ep0SetupVirt[3] = descType;
    eng.ep0SetupVirt[4] = 0u;
    eng.ep0SetupVirt[5] = 0u;
    eng.ep0SetupVirt[6] = static_cast<uint8_t>(wLen & 0xffu);
    eng.ep0SetupVirt[7] = static_cast<uint8_t>((wLen >> 8) & 0xffu);
    hw.pushEvent(makeEpEvt(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE));
    hw.pushEvent(makeEpEvt(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE));
    hw.pushEvent(makeEpEvt(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERNOTREADY,
                           TB376FC_DWC3_DEPEVT_STATUS_CTRL_STATUS));
    hw.pushEvent(makeEpEvt(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE));
    uint32_t processed = 0u;
    CHECK(tb376fcDwc3PollEvents(&eng, &processed) == TB376FC_USB_OK && processed == 4u,
          "EP0 GET_DESCRIPTOR must complete cleanly");
}

static void simulateFullHostEnumeration(MockUsbHw &hw, Tb376fcDwc3Engine &eng, uint16_t devAddr) {
    hw.dsts = (hw.dsts & ~TB376FC_DWC3_DSTS_CONNECTSPD_MASK) | TB376FC_DWC3_DSTS_HIGHSPEED;
    hw.pushEvent(makeDevEvt(TB376FC_DWC3_DEVT_USBRST));
    hw.pushEvent(makeDevEvt(TB376FC_DWC3_DEVT_CONNECTDONE));
    uint32_t processed = 0u;
    CHECK(tb376fcDwc3PollEvents(&eng, &processed) == TB376FC_USB_OK && processed == 2u,
          "USBRST + CONNECTDONE must process");
    CHECK(eng.connected && !eng.configured, "Connected after CONNECTDONE");

    simulateEp0GetDesc(hw, eng, TB376FC_USB_DT_DEVICE, 0u, 18u);
    simulateEp0SetupNoData(hw, eng, 0x00u, TB376FC_USB_REQ_SET_ADDRESS, devAddr, 0u);
    CHECK(eng.deviceAddress == static_cast<uint8_t>(devAddr), "SET_ADDRESS latched");
    simulateEp0GetDesc(hw, eng, TB376FC_USB_DT_CONFIG, 0u, 255u);
    simulateEp0SetupNoData(hw, eng, 0x00u, TB376FC_USB_REQ_SET_CONFIGURATION, 1u, 0u);
    CHECK(eng.configured && eng.configValue == 1u, "SET_CONFIGURATION(1) active");
    const uint8_t ncmCtrlIf = eng.cfg.enableDebugInterface ? 2u : 1u;
    const uint8_t ncmDataIf = eng.cfg.enableDebugInterface ? 3u : 2u;
    // Exercise CDC-NCM class EP0 GET_NTB_PARAMETERS on active NCM Control IF to verify NCM control stays intact after replug
    eng.ep0SetupVirt[0] = 0xa1u;
    eng.ep0SetupVirt[1] = 0x80u;
    eng.ep0SetupVirt[2] = 0u;
    eng.ep0SetupVirt[3] = 0u;
    eng.ep0SetupVirt[4] = ncmCtrlIf;
    eng.ep0SetupVirt[5] = 0u;
    eng.ep0SetupVirt[6] = 28u;
    eng.ep0SetupVirt[7] = 0u;
    hw.pushEvent(makeEpEvt(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE));
    hw.pushEvent(makeEpEvt(TB376FC_USB_PHY_EP0_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE));
    hw.pushEvent(makeEpEvt(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERNOTREADY,
                           TB376FC_DWC3_DEPEVT_STATUS_CTRL_STATUS));
    hw.pushEvent(makeEpEvt(TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPEVT_XFERCOMPLETE));
    processed = 0u;
    CHECK(tb376fcDwc3PollEvents(&eng, &processed) == TB376FC_USB_OK && processed == 4u,
          "CDC-NCM class EP0 request completed cleanly");
    simulateEp0SetupNoData(hw, eng, 0x01u, TB376FC_USB_REQ_SET_INTERFACE, 1u, ncmDataIf);
    CHECK(eng.ncmDataAlt == 1u && gStubNcmLastAlt == 1u, "CDC-NCM Data Alt 1 active");
}

// ============================================================================
// Suite 1: Boot-Arg Gating & =0 Bypass Matrix
// ============================================================================
static void testBootArgGate() {
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("") == 0u, "Empty boot-args -> OFF");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-usb=1 tb376fc-usb-adaptive=1") == 0u,
          "Unset vbus-track & tier -> default OFF");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=0") == 0u, "a1-tier=0 -> OFF");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=1") == 0u, "a1-tier=1 -> OFF");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=2") == 1u, "a1-tier=2 -> ON");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=3") == 1u, "a1-tier=3 -> ON");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=31") == 1u, "a1-tier=31 -> ON");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=32") == 1u, "a1-tier=32 -> ON");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=4") == 1u, "a1-tier=4 -> ON");

    // Explicit =0 kill-switch MUST override a1-tier >= 2 regardless of arg order
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=2 tb376fc-usb-vbus-track=0") == 0u,
          "explicit =0 after tier=2 -> OFF");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-usb-vbus-track=0 tb376fc-a1-tier=4") == 0u,
          "explicit =0 before tier=4 -> OFF");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-usb-vbus-track=0 tb376fc-a1-tier=32") == 0u,
          "explicit =0 before tier=32 -> OFF");

    // Explicit =1 overrides tier=0/1 or unset
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-usb-vbus-track=1") == 1u,
          "explicit =1 alone -> ON");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=0 tb376fc-usb-vbus-track=1") == 1u,
          "explicit =1 with tier=0 -> ON");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-a1-tier=1 tb376fc-usb-vbus-track=1") == 1u,
          "explicit =1 with tier=1 -> ON");

    // Duplicate last-wins & malformed safety
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-usb-vbus-track=1 tb376fc-usb-vbus-track=0") == 0u,
          "last duplicate wins (=0)");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-usb-vbus-track=0 tb376fc-usb-vbus-track=1") == 1u,
          "last duplicate wins (=1)");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs("tb376fc-usb-vbus-track=abc tb376fc-a1-tier=1") == 0u,
          "malformed value ignored");
    CHECK(tb376fc_usb_vbus_parse_enable_from_bootargs(nullptr) == 0u, "nullptr boot-args -> OFF");
}

// ============================================================================
// Suite 2: 2-Sample Debounce, Hysteresis, Glitch Immunity, OTG Guard & =0 Bypass
// ============================================================================
static void testVbusDebounceFsm() {
    Tb376fcUsbVbusFsm fsm;
    Tb376fcUsbVbusSample s{};

    // 2A. =0 Bypass mode must NEVER emit suspend or resume
    tb376fc_usb_vbus_fsm_init(&fsm, 0u);
    s = {1u, 1u, 0u, 1u, 0u, 0u};
    for (uint32_t seq = 1u; seq <= 20u; ++seq) {
        s.sample_seq = seq;
        CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE,
              "Bypass mode (=0) must never request suspend");
    }
    CHECK(fsm.state == TB376FC_USB_VBUS_STATE_ACTIVE && fsm.suspend_count == 0u,
          "Bypass mode stays ACTIVE forever");

    // 2B. Early boot (telemetry_valid=0) must fail-closed (never suspend)
    tb376fc_usb_vbus_fsm_init(&fsm, 1u);
    s = {0u, 1u, 0u, 1u, 0u, 0u};
    for (uint32_t seq = 1u; seq <= 10u; ++seq) {
        s.sample_seq = seq;
        CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE,
              "Invalid telemetry must never suspend");
    }
    CHECK(fsm.absent_streak == 0u, "Invalid telemetry resets absent_streak");

    // 2C. Same sample_seq repeated 50x must only count as 1 sample (no premature suspend!)
    s = {1u, 10u, 0u, 1u, 100u, 0u};
    for (uint32_t i = 0u; i < 50u; ++i) {
        CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE,
              "Repeated sample_seq must not double-count debounce");
    }
    CHECK(fsm.absent_streak == 1u, "Exactly 1 absent sample counted for repeated seq");

    // 2D. Single-sample glitch followed by VBUS present resets streak cleanly
    s = {1u, 11u, 1u, 1u, 5000u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE,
          "Present sample after 1-sample glitch keeps ACTIVE");
    CHECK(fsm.absent_streak == 0u, "Present sample resets absent_streak to 0");

    // 2E. Hysteresis deadband [2000, 4000) mV with online=0 must NOT suspend
    s = {1u, 12u, 0u, 1u, 1500u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE && fsm.absent_streak == 1u,
          "Sample 1 (<2000mV) sets streak=1");
    s = {1u, 13u, 0u, 1u, 2000u, 0u};  // Boundary 2000 mV is NOT < 2000 mV
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE && fsm.absent_streak == 0u,
          "2000 mV boundary resets absent_streak");
    s = {1u, 14u, 0u, 1u, 3500u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE && fsm.absent_streak == 0u,
          "3500 mV deadband does not suspend");

    // 2F. True 2-sample unplug (< 2000 mV, online=0) triggers suspend on sample #2
    s = {1u, 15u, 0u, 1u, 1999u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE && fsm.absent_streak == 1u,
          "1999 mV sample 1 -> streak=1");
    s = {1u, 16u, 0u, 1u, 50u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_SUSPEND,
          "50 mV sample 2 -> ACT_SUSPEND");
    tb376fc_usb_vbus_fsm_commit_suspend(&fsm, 1u);
    CHECK(fsm.state == TB376FC_USB_VBUS_STATE_SUSPENDED && fsm.suspend_count == 1u,
          "Committed SUSPENDED state");

    // 2G. While SUSPENDED, deadband [2000, 3999] mV with online=0 must NOT spuriously resume
    s = {1u, 17u, 0u, 1u, 3999u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE,
          "3999 mV with online=0 stays SUSPENDED");

    // 2H. Replug via VBUS >= 4000 mV (even on SAME sample_seq race!) resumes immediately
    s = {1u, 17u, 0u, 1u, 4000u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_RESUME,
          "4000 mV on same seq resumes immediately");
    tb376fc_usb_vbus_fsm_commit_resume(&fsm, 1u);
    CHECK(fsm.state == TB376FC_USB_VBUS_STATE_ACTIVE && fsm.resume_count == 1u,
          "Committed ACTIVE state after resume");

    // 2I. Online-only mode (has_vbus_mv=0, exact runtime SmartBatteryP14 path)
    s = {1u, 20u, 0u, 0u, 0u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE && fsm.absent_streak == 1u,
          "Online-only sample 1 -> debounce");
    s = {1u, 21u, 0u, 0u, 0u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_SUSPEND,
          "Online-only sample 2 -> ACT_SUSPEND");
    tb376fc_usb_vbus_fsm_commit_suspend(&fsm, 1u);
    // Same sample_seq race where SmartBattery updates tb376fc_pwr_last_usb_online after update_count:
    s = {1u, 21u, 1u, 0u, 5000u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_RESUME,
          "Online-only replug on same seq resumes immediately");
    tb376fc_usb_vbus_fsm_commit_resume(&fsm, 1u);

    // 2J. OTG Host Mode guard blocks suspend & resets streak
    s = {1u, 30u, 0u, 0u, 0u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE && fsm.absent_streak == 1u,
          "Pre-OTG sample 1 sets streak=1");
    s = {1u, 31u, 0u, 0u, 0u, 1u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s) == TB376FC_USB_VBUS_ACT_NONE,
          "OTG host active must block suspend");
    CHECK(fsm.absent_streak == 0u && fsm.otg_skip_count == 1u,
          "OTG host active resets streak and increments skip count");
}

// ============================================================================
// Suite 3: Exact Bitmask Encoders & Forbidden Hardware Firewall
// ============================================================================
static void testBitmasksAndFirewall() {
    // QSCRATCH HS_PHY_CTRL (+0x810)
    const uint32_t hsBase = 0x00a55a01u | TB376FC_USB_VBUS_HS_SW_SESSVLD_SEL | TB376FC_USB_VBUS_HS_UTMI_VBUS_VALID;
    const uint32_t hsSusp = tb376fc_usb_qscratch_hs_suspend_val(hsBase);
    CHECK((hsSusp & TB376FC_USB_VBUS_HS_SW_SESSVLD_SEL) != 0u, "HS suspend keeps SW_SESSVLD_SEL (bit 28)");
    CHECK((hsSusp & TB376FC_USB_VBUS_HS_UTMI_VBUS_VALID) == 0u, "HS suspend clears UTMI_VBUS_VALID (bit 20)");
    CHECK((hsSusp & 0x00a55a01u) == 0x00a55a01u, "HS suspend preserves unrelated bits");

    const uint32_t hsRes = tb376fc_usb_qscratch_hs_resume_val(hsSusp);
    CHECK(hsRes == hsBase, "HS resume restores bits 28|20 and preserves unrelated bits");

    // QSCRATCH SS_PHY_CTRL (+0x830)
    const uint32_t ssBase = 0x00123456u | TB376FC_USB_VBUS_SS_LANE0_PWR_PRESENT;
    const uint32_t ssSusp = tb376fc_usb_qscratch_ss_suspend_val(ssBase);
    CHECK((ssSusp & TB376FC_USB_VBUS_SS_LANE0_PWR_PRESENT) == 0u, "SS suspend clears LANE0_PWR_PRESENT (bit 24)");
    CHECK((ssSusp & 0x00123456u) == 0x00123456u, "SS suspend preserves unrelated bits");
    CHECK(tb376fc_usb_qscratch_ss_resume_val(ssSusp) == ssBase, "SS resume restores bit 24");

    // GUSB2PHYCFG0 (+0xc200) & GUSB3PIPECTL0 (+0xc2c0) — PHYSOFTRST ALWAYS 0!
    const uint32_t g2Susp = tb376fc_usb_gusb2_suspend_val(0xc0102408u);
    CHECK((g2Susp & TB376FC_USB_VBUS_GUSB2_SUSPHY) != 0u, "GUSB2 suspend sets SUSPHY (bit 6)");
    CHECK((g2Susp & TB376FC_USB_VBUS_GUSB2_PHYSOFTRST) == 0u, "GUSB2 suspend strips PHYSOFTRST (bit 31)");
    const uint32_t g2Res = tb376fc_usb_gusb2_resume_val(g2Susp | TB376FC_USB_VBUS_GUSB2_PHYSOFTRST);
    CHECK((g2Res & TB376FC_USB_VBUS_GUSB2_SUSPHY) == 0u, "GUSB2 resume clears SUSPHY");
    CHECK((g2Res & TB376FC_USB_VBUS_GUSB2_PHYSOFTRST) == 0u, "GUSB2 resume strips PHYSOFTRST");

    const uint32_t g3Susp = tb376fc_usb_gusb3_suspend_val(0x810c0002u);
    CHECK((g3Susp & TB376FC_USB_VBUS_GUSB3_SUSPHY) != 0u, "GUSB3 suspend sets SUSPHY (bit 17)");
    CHECK((g3Susp & TB376FC_USB_VBUS_GUSB3_PHYSOFTRST) == 0u, "GUSB3 suspend strips PHYSOFTRST (bit 31)");
    const uint32_t g3Res = tb376fc_usb_gusb3_resume_val(g3Susp | TB376FC_USB_VBUS_GUSB3_PHYSOFTRST);
    CHECK((g3Res & TB376FC_USB_VBUS_GUSB3_SUSPHY) == 0u, "GUSB3 resume clears SUSPHY");
    CHECK((g3Res & TB376FC_USB_VBUS_GUSB3_PHYSOFTRST) == 0u, "GUSB3 resume strips PHYSOFTRST");

    // Hard-forbidden hardware write firewall
    CHECK(tb376fc_usb_vbus_is_forbidden_write_pa(0x00139000ull) == 1, "GCC_USB30_PRIM_BCR forbidden");
    CHECK(tb376fc_usb_vbus_is_forbidden_write_pa(0x00112000ull) == 1, "GCC_QUSB2PHY_PRIM_BCR forbidden");
    CHECK(tb376fc_usb_vbus_is_forbidden_write_pa(0x17a20000ull) == 1, "RPMh APPS_RSC_DRV2 forbidden");
    CHECK(tb376fc_usb_vbus_is_forbidden_write_pa(0x0f001000ull) == 1, "TLMM gap forbidden");
    CHECK(tb376fc_usb_vbus_is_forbidden_write_pa(0xfc800000ull) == 1, "disp_rdump forbidden");

    // Positive allowlist check
    CHECK(tb376fc_usb_vbus_is_safe_reg_write(TB376FC_USB_VBUS_QSCRATCH_HS_PA, hsSusp) == 1,
          "HS suspend write permitted");
    CHECK(tb376fc_usb_vbus_is_safe_reg_write(TB376FC_USB_VBUS_QSCRATCH_HS_PA, 0x00100000u) == 0,
          "HS write without SW_SESSVLD_SEL rejected");
    CHECK(tb376fc_usb_vbus_is_safe_reg_write(TB376FC_USB_VBUS_DWC3_GUSB2_PA, TB376FC_USB_VBUS_GUSB2_PHYSOFTRST) == 0,
          "GUSB2 PHYSOFTRST rejected");
    CHECK(tb376fc_usb_vbus_is_safe_reg_write(TB376FC_USB_VBUS_DWC3_GUSB3_PA, TB376FC_USB_VBUS_GUSB3_PHYSOFTRST) == 0,
          "GUSB3 PHYSOFTRST rejected");
    CHECK(tb376fc_usb_vbus_is_safe_reg_write(TB376FC_USB_VBUS_DWC3_GCTL_PA, TB376FC_USB_VBUS_GCTL_CORESOFTRESET) == 0,
          "GCTL CORESOFTRESET rejected");
    CHECK(tb376fc_usb_vbus_is_safe_reg_write(0x00139000ull, 0u) == 0, "GCC_USB30_PRIM_BCR write rejected");
    CHECK(tb376fc_usb_vbus_is_safe_reg_write(0x00112000ull, 0u) == 0, "GCC_QUSB2PHY_PRIM_BCR write rejected");
}

// ============================================================================
// Suite 4: Poll Sleep Calculator & Exact DWC3 Adaptive Parity
// ============================================================================
static void testPollSleepCalculator() {
    uint32_t quiet = 0u;

    // Bypass (=0): NEVER returns 250 ms even if suspended=1 passed
    CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms(0u, 1u, 0u, 1u, 0u, &quiet, 1u) == 1u,
          "Bypass + adaptive=0 -> 1 ms");
    quiet = 60u;
    CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms(0u, 1u, 1u, 1u, 0u, &quiet, 1u) == 5u,
          "Bypass + adaptive=1 configured-idle -> 5 ms");
    CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms(0u, 1u, 1u, 0u, 0u, &quiet, 5u) == 20u,
          "Bypass + adaptive=1 disconnected -> 20 ms");

    // Enabled + suspended -> 1000 ms (1 Hz) and resets quiet_ms
    quiet = 100u;
    CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms(1u, 1u, 1u, 0u, 0u, &quiet, 20u) == 1000u && quiet == 0u,
          "Enabled + suspended -> 1000 ms & quiet reset");

    // Active burst -> 1 ms for 50 ms quiet window, then 5 ms configured / 20 ms unconfigured
    quiet = 0u;
    CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms(1u, 0u, 1u, 1u, 1u, &quiet, 1000u) == 1u && quiet == 0u,
          "Active burst resets quiet and returns 1 ms");
    for (uint32_t i = 0u; i < 49u; ++i) {
        CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms(1u, 0u, 1u, 1u, 0u, &quiet, 1u) == 1u,
              "Within 50 ms quiet window stays 1 ms");
    }
    CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms(1u, 0u, 1u, 1u, 0u, &quiet, 1u) == 5u,
          "At 50 ms quiet configured -> 5 ms");
    CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms(1u, 0u, 1u, 0u, 0u, &quiet, 5u) == 20u,
          "At >=50 ms quiet disconnected -> 20 ms");
}

// ============================================================================
// Suite 5: Full End-to-End 10x Unplug/Suspend -> Replug/Resume/Re-Enum Cycles
// ============================================================================
static void testEndToEnd10xReplugCycles() {
    MockUsbHw hw;
    alignas(64) uint8_t evtBuf[TB376FC_USB_DMA_PAGE_BYTES] = {};
    alignas(64) uint8_t ctrlBuf[TB376FC_USB_DMA_PAGE_BYTES] = {};
    alignas(64) uint8_t bulkOutBuf[512] = {};
    alignas(64) uint8_t bulkInBuf[512] = {};

    hw.evtVirt = evtBuf;
    hw.evtBytes = TB376FC_USB_EVT_BUF_DEFAULT_BYTES;

    Tb376fcDwc3Ops ops{};
    ops.ctx = &hw;
    ops.read32 = mockRead32;
    ops.write32 = mockWrite32;
    ops.dsb = mockDsb;
    ops.udelay = mockUdelay;
    ops.cacheCleanInvalidate = mockCacheFlush;

    Tb376fcDwc3DmaArena dma{};
    dma.evtVirt = evtBuf;
    dma.evtPhys = 0x8d0000000ull;  // Valid 36-bit High DRAM PA
    dma.evtBytes = TB376FC_USB_EVT_BUF_DEFAULT_BYTES;
    dma.ctrlVirt = ctrlBuf;
    dma.ctrlPhys = 0x8d0001000ull;
    dma.ctrlBytes = TB376FC_USB_DMA_PAGE_BYTES;

    Tb376fcDwc3Config cfg{};
    tb376fcDwc3DefaultConfig(&cfg);
    cfg.enableDebugInterface = true;

    Tb376fcDwc3Engine eng{};
    CHECK(tb376fcDwc3Start(&eng, &ops, &dma, &cfg) == TB376FC_USB_OK, "Initial tb376fcDwc3Start ok");
    CHECK(eng.initialized && eng.running && !eng.faulted, "Engine initialized & running");

    uint32_t bulkCompCount = 0u;
    uint32_t lastCompTag = 0u;
    auto bulkCb = [](void *ctx, const Tb376fcDwc3BulkCompletion *comp) {
        auto *pair = static_cast<uint32_t *>(ctx);
        if (comp && comp->status == TB376FC_USB_OK) {
            pair[0]++;
            pair[1] = comp->tag;
        }
    };
    uint32_t cbState[2] = {0u, 0u};
    tb376fcDwc3SetBulkCallback(&eng, bulkCb, cbState);

    // Initial host enumeration
    simulateFullHostEnumeration(hw, eng, 7u);

    Tb376fcUsbVbusFsm fsm;
    tb376fc_usb_vbus_fsm_init(&fsm, 1u);
    uint32_t seq = 1u;

    for (uint32_t cycle = 1u; cycle <= 10u; ++cycle) {
        // Submit active Bulk OUT (dbg 0x02) & Bulk IN (ncm 0x81) before unplug to test clean ENDTRANSFER
        CHECK(tb376fcDwc3SubmitBulkOut(&eng, TB376FC_USB_PHY_EP_DBG_OUT, bulkOutBuf, 0x8d0002000ull, 64u, 100u + cycle) == TB376FC_USB_OK,
              "Pre-unplug Bulk OUT dbg submit ok");
        CHECK(tb376fcDwc3SubmitBulkIn(&eng, TB376FC_USB_PHY_EP_MUX_IN, bulkInBuf, 0x8d0003000ull, 64u, 200u + cycle) == TB376FC_USB_OK,
              "Pre-unplug Bulk IN ncm submit ok");

        // 2-sample unplug debounce
        Tb376fcUsbVbusSample s1{1u, seq++, 0u, 1u, 200u, 0u};
        CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s1) == TB376FC_USB_VBUS_ACT_NONE, "Cycle sample 1 debounce");
        Tb376fcUsbVbusSample s2{1u, seq++, 0u, 1u, 0u, 0u};
        CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &s2) == TB376FC_USB_VBUS_ACT_SUSPEND, "Cycle sample 2 triggers suspend");

        const size_t wStartSusp = hw.writes.size();
        const uint32_t endBefore = hw.endTransferCount;
        Tb376fcUsbVbusRegSnap sSnap{};
        CHECK(tb376fcDwc3HostTestVbusSuspend(&eng, &sSnap) == TB376FC_USB_OK, "VBUS suspend engine ok");
        tb376fc_usb_vbus_fsm_commit_suspend(&fsm, 1u);

        // Verify strict suspend postconditions & register ordering!
        CHECK(hw.endTransferCount >= endBefore + 2u, "Active bulk transfers ended via ENDTRANSFER");
        CHECK(gStubNcmLastAlt == 0u, "NCM notified alt=0 on suspend");
        CHECK(eng.running && !eng.connected && !eng.configured && !eng.faulted,
              "Poll thread keeps running=true while connected=configured=false");
        CHECK((hw.dctl & TB376FC_DWC3_DCTL_RUN_STOP) == 0u, "DCTL.RUN_STOP dropped");
        CHECK((hw.dsts & TB376FC_DWC3_DSTS_DEVCTRLHLT) != 0u, "DSTS.DEVCTRLHLT asserted");
        CHECK(hw.devten == 0u && hw.dalepena == 0u, "DEVTEN & DALEPENA cleared");
        CHECK((hw.qsHsPhyCtrl & TB376FC_USB_VBUS_HS_SW_SESSVLD_SEL) != 0u, "HS SW_SESSVLD_SEL kept set");
        CHECK((hw.qsHsPhyCtrl & TB376FC_USB_VBUS_HS_UTMI_VBUS_VALID) == 0u, "HS UTMI_VBUS_VALID cleared");
        CHECK((hw.qsSsPhyCtrl & TB376FC_USB_VBUS_SS_LANE0_PWR_PRESENT) == 0u, "SS LANE0_PWR_PRESENT cleared");
        CHECK((hw.gusb2phycfg0 & TB376FC_USB_VBUS_GUSB2_SUSPHY) != 0u, "GUSB2.SUSPHY set");
        CHECK((hw.gusb3pipectl0 & TB376FC_USB_VBUS_GUSB3_SUSPHY) != 0u, "GUSB3.SUSPHY set");

        // Verify exact write ordering: DCTL.RUN_STOP=0 BEFORE QSCRATCH clear BEFORE SUSPHY set!
        int idxRunStopDrop = -1, idxHsClear = -1, idxSsClear = -1, idxG2Susp = -1, idxG3Susp = -1;
        for (size_t i = wStartSusp; i < hw.writes.size(); ++i) {
            const auto &w = hw.writes[i];
            if (w.pa == TB376FC_USB_VBUS_DWC3_DCTL_PA && (w.val & TB376FC_DWC3_DCTL_RUN_STOP) == 0u && idxRunStopDrop < 0)
                idxRunStopDrop = static_cast<int>(i);
            if (w.pa == TB376FC_USB_VBUS_QSCRATCH_HS_PA && (w.val & TB376FC_USB_VBUS_HS_UTMI_VBUS_VALID) == 0u)
                idxHsClear = static_cast<int>(i);
            if (w.pa == TB376FC_USB_VBUS_QSCRATCH_SS_PA && (w.val & TB376FC_USB_VBUS_SS_LANE0_PWR_PRESENT) == 0u)
                idxSsClear = static_cast<int>(i);
            if (w.pa == TB376FC_USB_VBUS_DWC3_GUSB2_PA && (w.val & TB376FC_USB_VBUS_GUSB2_SUSPHY) != 0u)
                idxG2Susp = static_cast<int>(i);
            if (w.pa == TB376FC_USB_VBUS_DWC3_GUSB3_PA && (w.val & TB376FC_USB_VBUS_GUSB3_SUSPHY) != 0u)
                idxG3Susp = static_cast<int>(i);
        }
        CHECK(idxRunStopDrop >= 0 && idxHsClear > idxRunStopDrop && idxSsClear > idxHsClear &&
                  idxG2Susp > idxSsClear && idxG3Susp > idxG2Susp,
              "Suspend order: RUN_STOP=0 -> HS clear -> SS clear -> GUSB2.SUSPHY -> GUSB3.SUSPHY");

        // Verify poll interval = 1000 ms while suspended
        uint32_t q = 0u;
        CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms(1u, 1u, 1u, 0u, 0u, &q, 1u) == 1000u,
              "Suspended poll cadence is 1000 ms");

        // Now replug VBUS!
        Tb376fcUsbVbusSample sRep{1u, seq++, 1u, 1u, 5050u, 0u};
        CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &sRep) == TB376FC_USB_VBUS_ACT_RESUME,
              "Replug triggers immediate resume");

        const size_t wStartRes = hw.writes.size();
        const size_t dStartRes = hw.delaysUs.size();
        const uint32_t csfBefore = hw.csftrstCount;
        Tb376fcUsbVbusRegSnap rSnap{};
        CHECK(tb376fcDwc3HostTestVbusResume(&eng, &rSnap) == TB376FC_USB_OK, "VBUS resume engine ok");
        tb376fc_usb_vbus_fsm_commit_resume(&fsm, 1u);

        // Verify exact resume ordering: SUSPHY clear -> 1ms settle -> QSCRATCH low -> 20ms edge -> QSCRATCH high -> CSFTRST -> RUN_STOP=1
        int idxG2Wake = -1, idxG3Wake = -1, idxHsLow = -1, idxHsHigh = -1, idxSsHigh = -1, idxRunStopArm = -1;
        for (size_t i = wStartRes; i < hw.writes.size(); ++i) {
            const auto &w = hw.writes[i];
            if (w.pa == TB376FC_USB_VBUS_DWC3_GUSB2_PA && (w.val & TB376FC_USB_VBUS_GUSB2_SUSPHY) == 0u && idxG2Wake < 0)
                idxG2Wake = static_cast<int>(i);
            if (w.pa == TB376FC_USB_VBUS_DWC3_GUSB3_PA && (w.val & TB376FC_USB_VBUS_GUSB3_SUSPHY) == 0u && idxG3Wake < 0)
                idxG3Wake = static_cast<int>(i);
            if (w.pa == TB376FC_USB_VBUS_QSCRATCH_HS_PA && (w.val & TB376FC_USB_VBUS_HS_UTMI_VBUS_VALID) == 0u && idxHsLow < 0)
                idxHsLow = static_cast<int>(i);
            if (w.pa == TB376FC_USB_VBUS_QSCRATCH_HS_PA && (w.val & TB376FC_USB_VBUS_HS_UTMI_VBUS_VALID) != 0u && idxHsHigh < 0)
                idxHsHigh = static_cast<int>(i);
            if (w.pa == TB376FC_USB_VBUS_QSCRATCH_SS_PA && (w.val & TB376FC_USB_VBUS_SS_LANE0_PWR_PRESENT) != 0u && idxSsHigh < 0)
                idxSsHigh = static_cast<int>(i);
            if (w.pa == TB376FC_USB_VBUS_DWC3_DCTL_PA && (w.val & TB376FC_DWC3_DCTL_RUN_STOP) != 0u)
                idxRunStopArm = static_cast<int>(i);
        }
        CHECK(idxG2Wake >= 0 && idxG3Wake > idxG2Wake && idxHsLow > idxG3Wake &&
                  idxHsHigh > idxHsLow && idxSsHigh > idxHsHigh && idxRunStopArm > idxSsHigh,
              "Resume order: clear SUSPHY -> QSCRATCH low -> 20ms -> QSCRATCH high -> RUN_STOP=1");

        bool saw1msSettle = false, saw20msEdge = false;
        for (size_t i = dStartRes; i < hw.delaysUs.size(); ++i) {
            if (hw.delaysUs[i] == TB376FC_USB_VBUS_PHY_WAKE_SETTLE_US) saw1msSettle = true;
            if (hw.delaysUs[i] == TB376FC_USB_VBUS_REPLUG_EDGE_US) saw20msEdge = true;
        }
        CHECK(saw1msSettle && saw20msEdge, "Resume observed 1 ms PHY settle + 20 ms VBUS edge");
        CHECK(hw.csftrstCount == csfBefore + 1u, "Device-only DCTL.CSFTRST issued on resume");
        CHECK((hw.dctl & TB376FC_DWC3_DCTL_RUN_STOP) != 0u, "DCTL.RUN_STOP re-armed");
        CHECK((hw.gusb2phycfg0 & TB376FC_USB_VBUS_GUSB2_SUSPHY) == 0u, "GUSB2.SUSPHY cleared");
        CHECK((hw.gusb3pipectl0 & TB376FC_USB_VBUS_GUSB3_SUSPHY) == 0u, "GUSB3.SUSPHY cleared");
        CHECK((hw.qsHsPhyCtrl & (TB376FC_USB_VBUS_HS_SW_SESSVLD_SEL | TB376FC_USB_VBUS_HS_UTMI_VBUS_VALID)) ==
                  (TB376FC_USB_VBUS_HS_SW_SESSVLD_SEL | TB376FC_USB_VBUS_HS_UTMI_VBUS_VALID),
              "QSCRATCH HS VBUS re-asserted");
        CHECK((hw.qsSsPhyCtrl & TB376FC_USB_VBUS_SS_LANE0_PWR_PRESENT) != 0u,
              "QSCRATCH SS LANE0_PWR_PRESENT re-asserted");

        // Full host re-enumeration after replug!
        simulateFullHostEnumeration(hw, eng, static_cast<uint16_t>(10u + cycle));

        // Prove Bulk IN (dbg 0x82) completes cleanly after re-enumeration!
        CHECK(tb376fcDwc3SubmitBulkIn(&eng, TB376FC_USB_PHY_EP_DBG_IN, bulkInBuf, 0x8d0003000ull, 128u, 900u + cycle) == TB376FC_USB_OK,
              "Post-replug Bulk IN dbg submit ok");
        // Mark TRB completed (0 remaining bytes, status=0)
        Tb376fcDwc3BulkEpState *dbgInEp = &eng.bulkEps[TB376FC_USB_PHY_EP_DBG_IN - TB376FC_USB_PHY_EP_MUX_OUT];
        dbgInEp->trbRingVirt[dbgInEp->activeSlot].size = 0u;
        hw.pushEvent(makeEpEvt(TB376FC_USB_PHY_EP_DBG_IN, TB376FC_DWC3_DEPEVT_XFERCOMPLETE));
        uint32_t proc = 0u;
        CHECK(tb376fcDwc3PollEvents(&eng, &proc) == TB376FC_USB_OK && proc == 1u,
              "Post-replug Bulk IN completion processed");
        bulkCompCount = cbState[0];
        lastCompTag = cbState[1];
        CHECK(bulkCompCount == cycle && lastCompTag == 900u + cycle,
              "Bulk completion callback delivered with exact post-replug tag");
    }

    CHECK(fsm.suspend_count == 10u && fsm.resume_count == 10u, "10/10 unplug/replug cycles succeeded");
    CHECK(gStubNcmAltCalls >= 21u && gStubNcmEp0Calls >= 11u,
          "CDC-NCM alt-setting & class EP0 callbacks ran on initial boot + all 10 replugs");
    CHECK(fsm.suspend_err_count == 0u && fsm.resume_err_count == 0u, "0 suspend/resume errors");
    CHECK(eng.smmuFaultCount == 0u, "0 SMMU faults across 10 cycles");
    CHECK(!hw.injectForbiddenWriteHit, "ZERO writes to GCC_USB30_PRIM_BCR / GCC_QUSB2PHY_PRIM_BCR / RPMh");
    CHECK(!hw.injectPhySoftRstHit && !hw.injectCoreSoftRstHit, "ZERO PHYSOFTRST or CORESOFTRESET writes");
}

// ============================================================================
// Suite 6: Fault Injection (DEVCTRLHLT Timeout, Transient Resume Error, SMMU Fault)
// ============================================================================
static void testFaultHandling() {
    MockUsbHw hw;
    alignas(64) uint8_t evtBuf[TB376FC_USB_DMA_PAGE_BYTES] = {};
    alignas(64) uint8_t ctrlBuf[TB376FC_USB_DMA_PAGE_BYTES] = {};
    hw.evtVirt = evtBuf;
    hw.evtBytes = TB376FC_USB_EVT_BUF_DEFAULT_BYTES;

    Tb376fcDwc3Ops ops{&hw, mockRead32, mockWrite32, mockDsb, mockUdelay, mockCacheFlush};
    Tb376fcDwc3DmaArena dma{evtBuf, 0x8d0000000ull, TB376FC_USB_EVT_BUF_DEFAULT_BYTES,
                            ctrlBuf, 0x8d0001000ull, TB376FC_USB_DMA_PAGE_BYTES};
    Tb376fcDwc3Config cfg{};
    tb376fcDwc3DefaultConfig(&cfg);
    cfg.cmdTimeoutLoops = 16u;

    Tb376fcDwc3Engine eng{};
    CHECK(tb376fcDwc3Start(&eng, &ops, &dma, &cfg) == TB376FC_USB_OK, "Fault test engine start ok");

    // 6A. DEVCTRLHLT timeout on suspend: must abort cleanly without setting SUSPHY
    Tb376fcUsbVbusFsm fsm;
    tb376fc_usb_vbus_fsm_init(&fsm, 1u);
    hw.injectHaltTimeout = true;
    Tb376fcUsbVbusRegSnap snap{};
    CHECK(tb376fcDwc3HostTestVbusSuspend(&eng, &snap) == TB376FC_USB_ERR_TIMEOUT,
          "Halt timeout returns ERR_TIMEOUT");
    tb376fc_usb_vbus_fsm_commit_suspend(&fsm, 0u);
    CHECK(fsm.state == TB376FC_USB_VBUS_STATE_ACTIVE && fsm.suspend_err_count == 1u,
          "Failed suspend keeps ACTIVE state & counts err");
    CHECK((hw.gusb2phycfg0 & TB376FC_USB_VBUS_GUSB2_SUSPHY) == 0u,
          "SUSPHY not set after halt timeout");

    // 6B. Clean suspend succeeds once halt works; transient resume error retries cleanly!
    hw.injectHaltTimeout = false;
    hw.dctl |= TB376FC_DWC3_DCTL_RUN_STOP;
    hw.dsts &= ~TB376FC_DWC3_DSTS_DEVCTRLHLT;
    CHECK(tb376fcDwc3HostTestVbusSuspend(&eng, &snap) == TB376FC_USB_OK, "Clean suspend ok");
    tb376fc_usb_vbus_fsm_commit_suspend(&fsm, 1u);

    hw.injectCsftrstTimeout = true;
    CHECK(tb376fcDwc3HostTestVbusResume(&eng, &snap) == TB376FC_USB_ERR_TIMEOUT,
          "CSFTRST timeout returns ERR_TIMEOUT");
    tb376fc_usb_vbus_fsm_commit_resume(&fsm, 0u);
    CHECK(fsm.state == TB376FC_USB_VBUS_STATE_SUSPENDED && fsm.resume_err_count == 1u,
          "Failed resume stays SUSPENDED & allows retry");

    // Retry on same seq succeeds once CSFTRST clears!
    hw.injectCsftrstTimeout = false;
    Tb376fcUsbVbusSample sRetry{1u, 99u, 1u, 1u, 5000u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &sRetry) == TB376FC_USB_VBUS_ACT_RESUME,
          "Retry emits ACT_RESUME");
    CHECK(tb376fcDwc3HostTestVbusResume(&eng, &snap) == TB376FC_USB_OK, "Retry resume succeeds");
    tb376fc_usb_vbus_fsm_commit_resume(&fsm, 1u);
    CHECK(fsm.state == TB376FC_USB_VBUS_STATE_ACTIVE && fsm.resume_count == 1u, "Recovered cleanly");

    // 6C. Injected SMMU CB_FSR fault immediately quiesces engine on suspend
    hw.smmuCbFsr[3] = 0x400u | 0x02u;  // Real translation fault bit 1
    CHECK(tb376fcDwc3HostTestVbusSuspend(&eng, &snap) == TB376FC_USB_ERR_SMMU_FAULT,
          "SMMU fault rejected during suspend");
    CHECK(eng.faulted && !eng.running && eng.smmuFaultCount == 1u,
          "Engine quiesced on SMMU fault");
    CHECK((hw.dctl & TB376FC_DWC3_DCTL_RUN_STOP) == 0u, "RUN_STOP cleared on SMMU fault");
    CHECK(tb376fcDwc3HostTestVbusResume(&eng, &snap) == TB376FC_USB_ERR_SMMU_FAULT,
          "Faulted engine rejects resume");
    CHECK(!hw.injectForbiddenWriteHit, "Zero forbidden writes even under fault injection");
}

void testWallClockHelpersHyg01() {
    // 1. Exact ns -> sec and ns -> ms conversions (eliminates 19.2MHz vs 24MHz 1.25x inflation!)
    CHECK(tb376fc_usb_ns_to_sec(0ULL) == 0ULL, "0 ns -> 0s");
    CHECK(tb376fc_usb_ns_to_sec(999999999ULL) == 0ULL, "999.999999 ms -> 0s");
    CHECK(tb376fc_usb_ns_to_sec(1000000000ULL) == 1ULL, "1e9 ns -> 1s");
    CHECK(tb376fc_usb_ns_to_sec(160000000000ULL) == 160ULL, "160s exact");
    CHECK(tb376fc_usb_ns_to_sec(420000000000ULL) == 420ULL, "420s loop-timeout exact");

    CHECK(tb376fc_usb_ns_to_ms(0ULL) == 0ULL, "0 ns -> 0ms");
    CHECK(tb376fc_usb_ns_to_ms(999999ULL) == 0ULL, "<1ms -> 0ms");
    CHECK(tb376fc_usb_ns_to_ms(5000000000ULL) == 5000ULL, "5s heartbeat -> 5000ms");

    // 2. 24 MHz timebase-hz vs 19.2 MHz counter checks + zero/underflow guards
    CHECK(tb376fc_usb_ticks_to_sec_hz(24000000ULL * 240ULL, 0ULL, 24000000ULL) == 240ULL,
          "240s @ 24 MHz = 240s (not 300s)");
    CHECK(tb376fc_usb_ticks_to_sec_hz(19200000ULL * 240ULL, 0ULL, 19200000ULL) == 240ULL,
          "240s @ 19.2 MHz = 240s");
    CHECK(tb376fc_usb_ticks_to_sec_hz(24000000ULL * 160ULL + 1000ULL, 1000ULL, 0ULL) == 160ULL,
          "hz=0 defaults safely to 24 MHz");
    CHECK(tb376fc_usb_ticks_to_sec_hz(500ULL, 1000ULL, 24000000ULL) == 0ULL,
          "now < start saturates to 0");
}

// ============================================================================
// Suite 8: USB-SLEEP-01 S2Idle Tethered 500 ms Backoff & NCM TX Gate
// ============================================================================
static void testUsbSleep01S2IdleBackoffAndNcmGate() {
    CHECK(TB376FC_USB_S2IDLE_POLL_MS == 500u, "S2Idle tethered poll constant == 500 ms");
    // 1. State classification across all 5 S2Idle states (+ out-of-range fail-open awake)
    CHECK(tb376fc_usb_s2idle_is_asleep(TB376FC_USB_S2IDLE_STATE_ACTIVE) == 0u, "ACTIVE -> awake");
    CHECK(tb376fc_usb_s2idle_is_asleep(TB376FC_USB_S2IDLE_STATE_DIMMED) == 0u, "DIMMED -> awake");
    CHECK(tb376fc_usb_s2idle_is_asleep(TB376FC_USB_S2IDLE_STATE_BLANKED) == 1u, "BLANKED(2) -> asleep");
    CHECK(tb376fc_usb_s2idle_is_asleep(TB376FC_USB_S2IDLE_STATE_QUIESCED) == 1u, "QUIESCED(3) -> asleep");
    CHECK(tb376fc_usb_s2idle_is_asleep(TB376FC_USB_S2IDLE_STATE_WAKING) == 0u, "WAKING(4) -> awake");
    CHECK(tb376fc_usb_s2idle_is_asleep(99u) == 0u, "Unknown S2Idle state fails open awake");

    // 2. Rollback invariant: tb376fc-usb-vbus-track=0 MUST bypass BOTH S2Idle 500ms & NCM gate!
    uint32_t q = 60u;
    CHECK(tb376fc_usb_s2idle_should_gate_ncm(0u, 0u, TB376FC_USB_S2IDLE_STATE_BLANKED) == 0u,
          "Rollback: BLANKED does not gate NCM");
    CHECK(tb376fc_usb_s2idle_should_gate_ncm(0u, 0u, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 0u,
          "Rollback: QUIESCED does not gate NCM");
    CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
              0u, 0u, 1u, 1u, TB376FC_USB_S2IDLE_STATE_QUIESCED, 0u, 0u, &q, 5u) == 5u,
          "Rollback + adaptive=1 + configured stays 5 ms in QUIESCED");
    CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
              0u, 0u, 0u, 1u, TB376FC_USB_S2IDLE_STATE_QUIESCED, 0u, 0u, &q, 1u) == 1u,
          "Rollback + adaptive=0 stays 1 ms in QUIESCED");
    CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
              0u, 0u, 1u, 1u, TB376FC_USB_S2IDLE_STATE_QUIESCED, 1u, 0u, &q, 5u) == 1u,
          "Rollback + active=1 stays 1 ms in QUIESCED");

    // 3. Unplugged VBUS-suspended (1000 ms) ALWAYS takes priority over tethered S2Idle (500 ms)
    for (uint32_t st = 0u; st <= 4u; ++st) {
        q = 25u;
        CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
                  1u, 1u, 1u, 0u, st, 1u, 1u, &q, 500u) == 1000u && q == 0u,
              "Unplugged VBUS-suspended always returns 1000 ms in every S2Idle state");
        CHECK(tb376fc_usb_s2idle_should_gate_ncm(1u, 1u, st) == 0u,
              "VBUS-suspended returns ncm_gate=0");
    }

    // 4. Tethered S2Idle sleep entry during active burst: drains <=10 ms then locks at 500 ms!
    //    Sustained unsolicited outbound/NCM activity (active=1, dbg_rx_active=0) MUST NOT break 500 ms!
    q = 0u;
    uint32_t prev = 1u;
    for (uint32_t i = 0u; i < 9u; ++i) {
        prev = tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
            1u, 0u, 1u, 1u, TB376FC_USB_S2IDLE_STATE_BLANKED, 1u, 0u, &q, prev);
        CHECK(prev == 1u, "Initial <=9ms sleep-entry log drain stays 1 ms");
    }
    prev = tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
        1u, 0u, 1u, 1u, TB376FC_USB_S2IDLE_STATE_BLANKED, 1u, 0u, &q, prev);
    CHECK(prev == TB376FC_USB_S2IDLE_POLL_MS && q == TB376FC_USB_S2IDLE_DBG_BURST_QUIET_MS,
          "At 10 ms into BLANKED locks to 500 ms");

    // Simulate 200 ticks (100 seconds) of S2Idle QUIESCED with continuous outbound active=1 (hb/NCM storm)
    for (uint32_t i = 0u; i < 200u; ++i) {
        CHECK(tb376fc_usb_s2idle_should_gate_ncm(1u, 0u, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 1u,
              "NCM gated throughout QUIESCED");
        prev = tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
            1u, 0u, 1u, 1u, TB376FC_USB_S2IDLE_STATE_QUIESCED, 1u, 0u, &q, prev);
        CHECK(prev == TB376FC_USB_S2IDLE_POLL_MS,
              "Sustained outbound active=1 NEVER breaks 500 ms S2Idle cadence");
    }

    // Also verify NULL quiet pointer works cleanly & immediately returns 500 ms
    CHECK(tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
              1u, 0u, 1u, 1u, TB376FC_USB_S2IDLE_STATE_QUIESCED, 1u, 0u, nullptr, 1u) == 500u,
          "NULL quiet pointer returns 500 ms cleanly");

    // 5. Incoming host USB-DBG RX command (e.g. KEY1 / PING) while asleep triggers immediate 1 ms burst,
    //    and smoothly returns to 500 ms after 10 ms if device remains asleep (e.g. PING).
    prev = tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
        1u, 0u, 1u, 1u, TB376FC_USB_S2IDLE_STATE_QUIESCED, 1u, 1u, &q, 500u);
    CHECK(prev == 1u && q == 0u, "Host DBG RX cmd resets quiet & drops to 1 ms turnaround");
    for (uint32_t i = 0u; i < 9u; ++i) {
        prev = tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
            1u, 0u, 1u, 1u, TB376FC_USB_S2IDLE_STATE_QUIESCED, 0u, 0u, &q, prev);
        CHECK(prev == 1u, "Host DBG RX 1 ms burst window <10 ms");
    }
    prev = tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
        1u, 0u, 1u, 1u, TB376FC_USB_S2IDLE_STATE_QUIESCED, 0u, 0u, &q, prev);
    CHECK(prev == 500u, "Non-waking DBG RX returns cleanly to 500 ms after 10 ms");

    // 6. 10x S2Idle sleep/wake transitions: instant wake to 1 ms + NCM un-gated on WAKING(4) / ACTIVE(0)!
    for (uint32_t cyc = 0u; cyc < 10u; ++cyc) {
        // Enter sleep from quiet idle (q=50, prev=5 -> immediate 500 ms, zero drain ticks!)
        q = 50u;
        prev = 5u;
        CHECK(tb376fc_usb_s2idle_should_gate_ncm(1u, 0u, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 1u,
              "Cycle sleep gates NCM");
        prev = tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
            1u, 0u, 1u, 1u, TB376FC_USB_S2IDLE_STATE_QUIESCED, 1u, 0u, &q, prev);
        CHECK(prev == 500u, "Already-quiet sleep entry jumps immediately to 500 ms");

        // Exit sleep -> WAKING(4) -> immediate un-gate & 1 ms wake responsiveness!
        const uint32_t wakeSt = (cyc % 2u == 0u) ? TB376FC_USB_S2IDLE_STATE_WAKING : TB376FC_USB_S2IDLE_STATE_ACTIVE;
        CHECK(tb376fc_usb_s2idle_should_gate_ncm(1u, 0u, wakeSt) == 0u,
              "Cycle wake immediately un-gates NCM");
        q = 0u;
        prev = 1u;
        prev = tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
            1u, 0u, 1u, 1u, wakeSt, 1u, 0u, &q, prev);
        CHECK(prev == 1u && q == 0u, "Cycle wake returns immediately to 1 ms active");
        for (uint32_t k = 0u; k < 50u; ++k) {
            prev = tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
                1u, 0u, 1u, 1u, TB376FC_USB_S2IDLE_STATE_ACTIVE, 0u, 0u, &q, prev);
        }
        CHECK(prev == 5u, "Awake idle settles back to exact 5 ms configured cadence");
    }

    // 7. DWC3 Device-vs-OTG-Host concurrent poll gate
    CHECK(tb376fc_usb_should_poll_device(0u, 0u) == 1u, "Active peripheral with OTG host inactive polls DWC3 device");
    CHECK(tb376fc_usb_should_poll_device(1u, 0u) == 0u, "VBUS-suspended peripheral never polls DWC3 device");
    CHECK(tb376fc_usb_should_poll_device(0u, 1u) == 0u, "OTG Host active MUST suppress DWC3 device poll (PD dock safe)");
    CHECK(tb376fc_usb_should_poll_device(1u, 1u) == 0u, "Suspended + OTG Host active suppresses DWC3 device poll");

    // 8. S2Idle USB-DBG heartbeat stretch (5 s awake -> 60 s asleep, preserving disable & rollback)
    CHECK(TB376FC_USB_S2IDLE_HB_MS == 60000u, "S2Idle USB-DBG heartbeat constant is 60000 ms");
    CHECK(tb376fc_usb_s2idle_effective_hb_ms(0u, 1u, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 0u,
          "Disabled heartbeat (0) stays 0 during S2Idle");
    CHECK(tb376fc_usb_s2idle_effective_hb_ms(5000u, 0u, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 5000u,
          "vbus_track=0 rollback preserves 5000 ms heartbeat during S2Idle");
    CHECK(tb376fc_usb_s2idle_effective_hb_ms(5000u, 1u, TB376FC_USB_S2IDLE_STATE_ACTIVE) == 5000u,
          "ACTIVE awake state keeps 5000 ms heartbeat");
    CHECK(tb376fc_usb_s2idle_effective_hb_ms(5000u, 1u, TB376FC_USB_S2IDLE_STATE_WAKING) == 5000u,
          "WAKING state immediately restores 5000 ms heartbeat");
    CHECK(tb376fc_usb_s2idle_effective_hb_ms(5000u, 1u, TB376FC_USB_S2IDLE_STATE_BLANKED) == 60000u,
          "BLANKED S2Idle stretches 5000 ms heartbeat to 60000 ms");
    CHECK(tb376fc_usb_s2idle_effective_hb_ms(5000u, 1u, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 60000u,
          "QUIESCED S2Idle stretches 5000 ms heartbeat to 60000 ms");
    CHECK(tb376fc_usb_s2idle_effective_hb_ms(120000u, 1u, TB376FC_USB_S2IDLE_STATE_QUIESCED) == 120000u,
          "Custom heartbeat > 60000 ms is never shortened during S2Idle");
}

// ============================================================================
// Suite 9: OTG Host Exit Soft-Reset VBUS FSM Resync (Prevents Permanent PHY Burn)
// ============================================================================
static void testOtgHostExitVbusFsmResync() {
    MockUsbHw hw;
    alignas(64) uint8_t evtBuf[TB376FC_USB_DMA_PAGE_BYTES] = {};
    alignas(64) uint8_t ctrlBuf[TB376FC_USB_DMA_PAGE_BYTES] = {};
    hw.evtVirt = evtBuf;
    hw.evtBytes = TB376FC_USB_EVT_BUF_DEFAULT_BYTES;

    Tb376fcDwc3Ops ops{&hw, mockRead32, mockWrite32, mockDsb, mockUdelay, mockCacheFlush};
    Tb376fcDwc3DmaArena dma{evtBuf, 0x8d0000000ull, TB376FC_USB_EVT_BUF_DEFAULT_BYTES,
                            ctrlBuf, 0x8d0001000ull, TB376FC_USB_DMA_PAGE_BYTES};
    Tb376fcDwc3Config cfg{};
    tb376fcDwc3DefaultConfig(&cfg);
    cfg.cmdTimeoutLoops = 32u;

    Tb376fcDwc3Engine eng{};
    CHECK(tb376fcDwc3Start(&eng, &ops, &dma, &cfg) == TB376FC_USB_OK, "OTG-exit resync engine start ok");

    Tb376fcUsbVbusFsm fsm;
    tb376fc_usb_vbus_fsm_init(&fsm, 1u);

    // 1. Unplugged S2Idle: 2 distinct absent samples -> DWC3 PHY suspends (SUSPHY=1, RUN_STOP=0).
    Tb376fcUsbVbusSample abs1{1u, 10u, 0u, 1u, 0u, 0u};
    Tb376fcUsbVbusSample abs2{1u, 11u, 0u, 1u, 0u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &abs1) == TB376FC_USB_VBUS_ACT_NONE, "First unplug sample debounces");
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &abs2) == TB376FC_USB_VBUS_ACT_SUSPEND, "Second unplug sample suspends");
    Tb376fcUsbVbusRegSnap snap{};
    CHECK(tb376fcDwc3HostTestVbusSuspend(&eng, &snap) == TB376FC_USB_OK, "Initial VBUS suspend ok");
    tb376fc_usb_vbus_fsm_commit_suspend(&fsm, 1u);
    CHECK(fsm.state == TB376FC_USB_VBUS_STATE_SUSPENDED && fsm.suspend_count == 1u,
          "FSM in SUSPENDED after initial unplug");
    CHECK((hw.gusb2phycfg0 & TB376FC_USB_VBUS_GUSB2_SUSPHY) != 0u &&
          (hw.dctl & TB376FC_DWC3_DCTL_RUN_STOP) == 0u,
          "HW suspended: SUSPHY=1, RUN_STOP=0");

    // 2. User plugs OTG host device: OTG clears SUSPHY, FSM skips while otg_host_active=1.
    hw.gusb2phycfg0 &= ~TB376FC_USB_VBUS_GUSB2_SUSPHY;
    hw.gusb3pipectl0 &= ~TB376FC_USB_VBUS_GUSB3_SUSPHY;
    Tb376fcUsbVbusSample otgActive{1u, 12u, 0u, 1u, 0u, 1u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &otgActive) == TB376FC_USB_VBUS_ACT_NONE,
          "OTG host active skips VBUS FSM step");
    CHECK(fsm.state == TB376FC_USB_VBUS_STATE_SUSPENDED && fsm.otg_skip_count == 1u,
          "FSM stays SUSPENDED during OTG host ownership");

    // 3. User unplugs OTG device -> tb376fc_dwc3_usb_host_exit_recover(true) runs SoftReset + FSM resync.
    CHECK(tb376fcDwc3SoftReset(&eng) == TB376FC_USB_OK, "Host-exit SoftReset leaves DWC3 ACTIVE");
    CHECK((hw.dctl & TB376FC_DWC3_DCTL_RUN_STOP) != 0u &&
          (hw.gusb2phycfg0 & TB376FC_USB_VBUS_GUSB2_SUSPHY) == 0u,
          "Post-SoftReset HW is RUN_STOP=1, SUSPHY=0");
    tb376fc_usb_vbus_fsm_on_host_exit_reset(&fsm);
    CHECK(fsm.enabled == 1u && fsm.state == TB376FC_USB_VBUS_STATE_ACTIVE &&
          fsm.absent_streak == 0u && fsm.has_last_seq == 0u &&
          fsm.suspend_count == 1u && fsm.otg_skip_count == 1u,
          "Host-exit reset forces ACTIVE & clears streak/last_seq while preserving counters");

    // 4. Subsequent unplugged S2Idle MUST re-emit ACT_SUSPEND after 2 distinct absent samples!
    Tb376fcUsbVbusSample post1{1u, 11u, 0u, 1u, 0u, 0u};
    Tb376fcUsbVbusSample post1Dup{1u, 11u, 0u, 1u, 0u, 0u};
    Tb376fcUsbVbusSample post2{1u, 12u, 0u, 1u, 0u, 0u};
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &post1) == TB376FC_USB_VBUS_ACT_NONE && fsm.absent_streak == 1u,
          "Post-OTG first absent sample debounces (streak=1)");
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &post1Dup) == TB376FC_USB_VBUS_ACT_NONE && fsm.absent_streak == 1u,
          "Post-OTG repeated seq never advances debounce");
    CHECK(tb376fc_usb_vbus_fsm_step(&fsm, &post2) == TB376FC_USB_VBUS_ACT_SUSPEND,
          "Post-OTG second distinct absent sample re-emits ACT_SUSPEND (no permanent PHY burn!)");
    CHECK(tb376fcDwc3HostTestVbusSuspend(&eng, &snap) == TB376FC_USB_OK, "Post-OTG re-suspend succeeds");
    tb376fc_usb_vbus_fsm_commit_suspend(&fsm, 1u);
    CHECK(fsm.state == TB376FC_USB_VBUS_STATE_SUSPENDED && fsm.suspend_count == 2u,
          "FSM cleanly re-suspended after OTG exit");
    CHECK((hw.gusb2phycfg0 & TB376FC_USB_VBUS_GUSB2_SUSPHY) != 0u &&
          (hw.dctl & TB376FC_DWC3_DCTL_RUN_STOP) == 0u,
          "HW cleanly back in SUSPHY=1, RUN_STOP=0");

    // 5. Negative/null guards: null pointer is safe, disabled FSM stays disabled.
    tb376fc_usb_vbus_fsm_on_host_exit_reset(nullptr);
    Tb376fcUsbVbusFsm disabledFsm;
    tb376fc_usb_vbus_fsm_init(&disabledFsm, 0u);
    tb376fc_usb_vbus_fsm_on_host_exit_reset(&disabledFsm);
    CHECK(disabledFsm.enabled == 0u && disabledFsm.state == TB376FC_USB_VBUS_STATE_ACTIVE,
          "Disabled FSM stays disabled across host-exit reset");
}

// ============================================================================
// Suite 10: Production Mode (enableDebugInterface=false) VBUS Replug Isolation
// ============================================================================
static void testProdModeVbusReplugIsolation() {
    MockUsbHw hw;
    alignas(64) uint8_t evtBuf[TB376FC_USB_DMA_PAGE_BYTES] = {};
    alignas(64) uint8_t ctrlBuf[TB376FC_USB_DMA_PAGE_BYTES] = {};
    alignas(64) uint8_t bulkBuf[128] = {};
    hw.evtVirt = evtBuf;
    hw.evtBytes = TB376FC_USB_EVT_BUF_DEFAULT_BYTES;

    Tb376fcDwc3Ops ops{&hw, mockRead32, mockWrite32, mockDsb, mockUdelay, mockCacheFlush};
    Tb376fcDwc3DmaArena dma{evtBuf, 0x8d0000000ull, TB376FC_USB_EVT_BUF_DEFAULT_BYTES,
                            ctrlBuf, 0x8d0001000ull, TB376FC_USB_DMA_PAGE_BYTES};
    Tb376fcDwc3Config cfg{};
    tb376fcDwc3DefaultConfig(&cfg);  // Fail-closed prod default: enableDebugInterface == false!
    CHECK(!cfg.enableDebugInterface, "Default config must keep enableDebugInterface=false");

    Tb376fcDwc3Engine eng{};
    CHECK(tb376fcDwc3Start(&eng, &ops, &dma, &cfg) == TB376FC_USB_OK, "Prod VBUS engine start ok");
    simulateFullHostEnumeration(hw, eng, 3u);
    CHECK(hw.dalepena == 0x8fu, "Initial prod DALEPENA == 0x8F (debug bits 4/5 strictly 0)");
    CHECK(hw.depcmd[TB376FC_USB_PHY_EP_DBG_OUT] == 0u && hw.depcmd[TB376FC_USB_PHY_EP_DBG_IN] == 0u,
          "Zero DEPCMD writes to debug EPs 4 & 5");

    for (uint32_t cyc = 1u; cyc <= 3u; ++cyc) {
        CHECK(tb376fcDwc3SubmitBulkIn(&eng, TB376FC_USB_PHY_EP_MUX_IN, bulkBuf, 0x8d0003000ull, 64u, cyc) == TB376FC_USB_OK,
              "Prod NCM Bulk IN submit ok");
        CHECK(tb376fcDwc3SubmitBulkIn(&eng, TB376FC_USB_PHY_EP_DBG_IN, bulkBuf, 0x8d0003000ull, 64u, cyc) ==
                  TB376FC_USB_ERR_NOT_CONFIGURED,
              "Prod Debug Bulk IN submit rejected");

        Tb376fcUsbVbusRegSnap sSnap{}, rSnap{};
        CHECK(tb376fcDwc3HostTestVbusSuspend(&eng, &sSnap) == TB376FC_USB_OK, "Prod VBUS suspend ok");
        CHECK(hw.dalepena == 0u, "Prod DALEPENA cleared on suspend");
        CHECK(tb376fcDwc3HostTestVbusResume(&eng, &rSnap) == TB376FC_USB_OK, "Prod VBUS resume ok");
        simulateFullHostEnumeration(hw, eng, static_cast<uint16_t>(20u + cyc));
        CHECK(hw.dalepena == 0x8fu, "Post-replug prod DALEPENA stays 0x8F (debug bits 4/5 == 0)");
        CHECK(hw.depcmd[TB376FC_USB_PHY_EP_DBG_OUT] == 0u && hw.depcmd[TB376FC_USB_PHY_EP_DBG_IN] == 0u,
              "Post-replug DEPCMD on debug EPs 4 & 5 remains 0");
        CHECK(!eng.bulkEps[2].enabled && !eng.bulkEps[3].enabled, "Debug Bulk EPs remain disabled after replug");
    }
}

}  // namespace

int main() {
    testBootArgGate();
    testVbusDebounceFsm();
    testBitmasksAndFirewall();
    testPollSleepCalculator();
    testEndToEnd10xReplugCycles();
    testFaultHandling();
    testWallClockHelpersHyg01();
    testUsbSleep01S2IdleBackoffAndNcmGate();
    testOtgHostExitVbusFsmResync();
    testProdModeVbusReplugIsolation();

    if (gFailures != 0) {
        std::fprintf(stderr, "[test_usb_vbus] FAILED (%d failures / %d checks)\n", gFailures, gChecks);
        return 1;
    }
    std::printf("[test_usb_vbus] PASS: %d/%d checks (gate, 2-sample debounce, masks, firewall, 10x replug re-enum, fault quiesce, HYG-01 wall-clock, USB-SLEEP-01, OTG-exit FSM resync)\n",
                gChecks, gChecks);
    return 0;
}
