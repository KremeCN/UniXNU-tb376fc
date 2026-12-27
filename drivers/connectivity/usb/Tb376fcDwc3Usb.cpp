// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// Synopsys DWC3 USB3/USB2 Device (Peripheral) Mode Driver Core & XNU Wrapper
#include "Tb376fcDwc3Usb.h"
#include "Tb376fcDwc3VbusTrack.h"

#include <string.h>

#if !defined(TB376FC_USB_HOST_TEST) || !TB376FC_USB_HOST_TEST
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#endif

// ============================================================================
// Exported Diagnostic Telemetry Globals (No C++ Global Constructors)
// ============================================================================
extern "C" {
volatile uint32_t tb376fc_usb_mode = 0u;
volatile int tb376fc_usb_probe_status = TB376FC_USB_ERR_DISABLED;
volatile uint32_t tb376fc_usb_gsnpsid = 0u;
volatile uint32_t tb376fc_usb_gctl = 0u;
volatile uint32_t tb376fc_usb_dsts = 0u;
volatile uint32_t tb376fc_usb_qscratch_gcfg = 0u;
volatile int tb376fc_usb_start_status = TB376FC_USB_ERR_DISABLED;
volatile uint32_t tb376fc_usb_connected = 0u;
volatile uint32_t tb376fc_usb_configured = 0u;
volatile uint32_t tb376fc_usb_speed = 0u;
volatile uint32_t tb376fc_usb_smmu_faults = 0u;
}

extern "C" {
int tb376fc_usb_ncm_handle_ep0(
    const Tb376fcUsbSetupPacket *setup,
    const uint8_t *dataOut,
    uint32_t dataOutLen,
    uint8_t *dataIn,
    uint32_t dataInCap,
    uint32_t *outDataInLen);
void tb376fc_usb_ncm_on_alt_setting(uint8_t altSetting);
void tb376fc_usb_ncm_net_poll(void);
extern volatile uint32_t tb376fc_ncm_en0_attached;
extern volatile uint32_t tb376fc_ncm_en0_ipv4_ok;
extern volatile uint64_t tb376fc_ncm_en0_rx_pkts;
extern volatile uint64_t tb376fc_ncm_en0_tx_pkts;
extern volatile uint64_t tb376fc_ncm_en0_arp_rx;
extern volatile uint64_t tb376fc_ncm_en0_icmp_rx;
extern volatile uint64_t tb376fc_ncm_en0_arp_tx;
extern volatile uint64_t tb376fc_ncm_en0_icmp_tx;
}

namespace {

static constexpr uint32_t kEp0TrbOffset = 0x000u;
static constexpr uint32_t kEp0SetupOffset = 0x040u;
static constexpr uint32_t kEp0DataOffset = 0x080u;
static constexpr uint32_t kBulkRingBaseOffset = 0x400u;
static constexpr uint32_t kBulkRingStride = 0x200u;
static constexpr uint32_t kDefaultCmdTimeoutLoops = 10000u;

static inline void zeroBytes(void *dst, size_t n) {
    uint8_t *p = static_cast<uint8_t *>(dst);
    for (size_t i = 0; i < n; ++i) {
        p[i] = 0u;
    }
}

static inline void copyBytes(void *dst, const void *src, size_t n) {
    uint8_t *d = static_cast<uint8_t *>(dst);
    const uint8_t *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0; i < n; ++i) {
        d[i] = s[i];
    }
}

static inline uint16_t readLe16(const uint8_t *p) {
    return static_cast<uint16_t>(
        static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

static inline uint32_t readLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static inline void doDsb(const Tb376fcDwc3Ops *ops) {
    if (ops && ops->dsb) {
        ops->dsb(ops->ctx);
    }
}

static inline void doUdelay(const Tb376fcDwc3Ops *ops, uint32_t usec) {
    if (ops && ops->udelay) {
        ops->udelay(ops->ctx, usec);
    }
}

static inline void doCacheFlush(const Tb376fcDwc3Ops *ops, void *va, uint64_t pa, size_t bytes) {
    if (ops && ops->cacheCleanInvalidate && va && bytes > 0u) {
        ops->cacheCleanInvalidate(ops->ctx, va, pa, bytes);
    }
}

static inline bool overlapsDispRdump(uint64_t physAddr, uint64_t bytes) {
    if (bytes == 0u || bytes - 1ull > UINT64_MAX - physAddr) {
        return true;
    }
    const uint64_t end = physAddr + bytes;
    return (physAddr < TB376FC_USB_DISP_RDUMP_END) && (end > TB376FC_USB_DISP_RDUMP_BEGIN);
}

static inline int readReg(const Tb376fcDwc3Ops *ops, uint64_t pa, uint32_t *outVal) {
    if (!ops || !ops->read32 || !outVal) {
        return TB376FC_USB_ERR_ARG;
    }
    return (ops->read32(ops->ctx, pa, outVal) == 0) ? TB376FC_USB_OK : TB376FC_USB_ERR_MMIO;
}

static inline int writeReg(const Tb376fcDwc3Ops *ops, uint64_t pa, uint32_t val) {
    if (!ops || !ops->write32) {
        return TB376FC_USB_ERR_READONLY_VIOLATION;
    }
    if (overlapsDispRdump(pa, 4ull)) {
        return TB376FC_USB_ERR_DMA_BOUNDS;
    }
    return (ops->write32(ops->ctx, pa, val) == 0) ? TB376FC_USB_OK : TB376FC_USB_ERR_MMIO;
}

static inline int readDwc3(const Tb376fcDwc3Ops *ops, uint32_t off, uint32_t *outVal) {
    return readReg(ops, TB376FC_USB_DWC3_BASE + off, outVal);
}

static inline int writeDwc3(const Tb376fcDwc3Ops *ops, uint32_t off, uint32_t val) {
    return writeReg(ops, TB376FC_USB_DWC3_BASE + off, val);
}

static inline bool isValidBulkPhyEp(uint32_t phyEp) {
    return phyEp >= TB376FC_USB_PHY_EP_MUX_OUT && phyEp <= TB376FC_USB_PHY_EP_DBG_IN;
}

static inline bool isDebugInterfaceEnabled(const Tb376fcDwc3Engine *engine) {
    return engine && engine->cfg.enableDebugInterface;
}

static inline uint32_t activeBulkEpCount(const Tb376fcDwc3Engine *engine) {
    return isDebugInterfaceEnabled(engine) ? 4u : 2u;
}

static inline bool isActiveBulkPhyEp(const Tb376fcDwc3Engine *engine, uint32_t phyEp) {
    if (phyEp < TB376FC_USB_PHY_EP_MUX_OUT) {
        return false;
    }
    return (phyEp - TB376FC_USB_PHY_EP_MUX_OUT) < activeBulkEpCount(engine);
}

static inline uint8_t ncmCtrlInterfaceNum(const Tb376fcDwc3Engine *engine) {
    return isDebugInterfaceEnabled(engine) ? 2u : 1u;
}

static inline uint8_t ncmDataInterfaceNum(const Tb376fcDwc3Engine *engine) {
    return isDebugInterfaceEnabled(engine) ? 3u : 2u;
}

static inline uint8_t totalInterfaceCount(const Tb376fcDwc3Engine *engine) {
    return isDebugInterfaceEnabled(engine) ? 4u : 3u;
}

static int checkSmmuHealth(Tb376fcDwc3Engine *engine) {
    if (!engine) {
        return TB376FC_USB_ERR_ARG;
    }
    if (engine->faulted) {
        return TB376FC_USB_ERR_SMMU_FAULT;
    }
    uint32_t sgfsr = 0u;
    int rc = readReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_sGFSR, &sgfsr);
    if (rc != TB376FC_USB_OK) {
        tb376fcDwc3QuiesceOnFault(engine);
        return TB376FC_USB_ERR_SMMU_FAULT;
    }
    uint32_t cbFsr = 0u;
    if (engine->smmuUsingBank && engine->smmuCbFsrPhys != 0ull) {
        rc = readReg(&engine->ops, engine->smmuCbFsrPhys, &cbFsr);
        if (rc != TB376FC_USB_OK) {
            tb376fcDwc3QuiesceOnFault(engine);
            return TB376FC_USB_ERR_SMMU_FAULT;
        }
    }
    engine->lastSgfsr = sgfsr;
    engine->lastCbFsr = cbFsr;
    if (sgfsr != 0u || (cbFsr & TB376FC_USB_SMMU_CB_FSR_FAULT_MASK) != 0u) {
        tb376fcDwc3QuiesceOnFault(engine);
        return TB376FC_USB_ERR_SMMU_FAULT;
    }
    return TB376FC_USB_OK;
}

}  // namespace

extern "C" bool tb376fcDwc3IsValidSnpsId(uint32_t gsnpsid) {
    const uint32_t fam = gsnpsid & TB376FC_DWC3_GSNPSID_MASK;
    return fam == TB376FC_DWC3_GSNPSID_DWC3 ||
           fam == TB376FC_DWC3_GSNPSID_DWC31 ||
           fam == TB376FC_DWC3_GSNPSID_DWC32;
}

extern "C" bool tb376fcDwc3ValidateDmaRange(uint64_t physAddr, uint64_t bytes, uint64_t alignment) {
    if (physAddr == 0ull || bytes == 0ull) {
        return false;
    }
    if (alignment > 1ull) {
        // Alignment must be a power of two.
        if ((alignment & (alignment - 1ull)) != 0ull) {
            return false;
        }
        if ((physAddr & (alignment - 1ull)) != 0ull) {
            return false;
        }
    }
    if (bytes - 1ull > UINT64_MAX - physAddr) {
        return false;
    }
    const uint64_t lastByte = physAddr + bytes - 1ull;
    if ((lastByte & ~TB376FC_USB_DMA_PHYS_MASK) != 0ull) {
        return false;
    }
    if (overlapsDispRdump(physAddr, bytes)) {
        return false;
    }
    return true;
}

extern "C" uint32_t tb376fcDwc3DecodeSmmuAddrBits(uint32_t code) {
    switch (code & 0xfu) {
        case 0u: return 32u;
        case 1u: return 36u;
        case 2u: return 40u;
        case 3u: return 42u;
        case 4u: return 44u;
        case 5u: return 48u;
        default: return 0u;
    }
}

extern "C" void tb376fcDwc3DefaultConfig(Tb376fcDwc3Config *cfg) {
    if (!cfg) {
        return;
    }
    zeroBytes(cfg, sizeof(*cfg));
    cfg->vendorId = TB376FC_USB_DEFAULT_VID;
    cfg->productId = TB376FC_USB_DEFAULT_PID;
    cfg->bcdDevice = TB376FC_USB_DEFAULT_BCD_DEVICE;
    cfg->maxSpeed = TB376FC_DWC3_DCFG_HIGHSPEED;
    cfg->maskEventIrq = true;
    cfg->enableDebugInterface = false;
    cfg->cmdTimeoutLoops = kDefaultCmdTimeoutLoops;
}

extern "C" bool tb376fcDwc3ResolveDebugInterfaceEnable(
    bool hasDbgArg,
    uint32_t dbgVal,
    bool hasDbgProbeArg,
    uint32_t dbgProbeVal) {
    if (hasDbgProbeArg && dbgProbeVal == 1u) {
        return false;
    }
    return hasDbgArg && (dbgVal == 1u);
}

// ============================================================================
// Mode 1: Strictly Read-Only Hardware Probe (ZERO MMIO WRITES)
// ============================================================================
extern "C" int tb376fcDwc3Probe(const Tb376fcDwc3Ops *ops, Tb376fcDwc3ProbeResult *out) {
    if (!ops || !ops->read32 || !out) {
        return TB376FC_USB_ERR_ARG;
    }

    // Enforce read-only invariant by stripping write32 from our local ops copy.
    Tb376fcDwc3Ops roOps = *ops;
    roOps.write32 = nullptr;

    zeroBytes(out, sizeof(*out));
    out->smmu.matchingSmrSlot = -1;
    out->smmu.exclusiveBank = -1;
    out->smmu.freeSmrSlot = -1;
    out->smmu.highestFreeBank = -1;
    out->smmu.targetSmrSlot = -1;
    out->smmu.targetBank = -1;

    // 1. Read GCC USB clocks, GDSCs, and BCRs.
    Tb376fcUsbGccSnapshot *gcc = &out->gcc;
    if (readReg(&roOps, TB376FC_USB_GCC_BASE + TB376FC_GCC_QUSB2PHY_PRIM_BCR, &gcc->qusb2PhyBcr) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_GCC_BASE + TB376FC_GCC_USB30_PRIM_BCR, &gcc->usb30PrimBcr) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_GCC_BASE + TB376FC_GCC_USB30_PRIM_GDSCR, &gcc->usb30PrimGdscr) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_GCC_BASE + TB376FC_GCC_USB3_PHY_GDSCR, &gcc->usb3PhyGdscr) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_GCC_BASE + TB376FC_GCC_USB30_PRIM_MASTER_CBCR, &gcc->masterCbcr) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_GCC_BASE + TB376FC_GCC_USB30_PRIM_SLEEP_CBCR, &gcc->sleepCbcr) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_GCC_BASE + TB376FC_GCC_USB30_PRIM_MOCK_UTMI_CBCR, &gcc->mockUtmiCbcr) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_GCC_BASE + TB376FC_GCC_CFG_NOC_USB3_PRIM_AXI_CBCR, &gcc->cfgNocAxiCbcr) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_GCC_BASE + TB376FC_GCC_AGGRE_USB3_PRIM_AXI_CBCR, &gcc->aggreAxiCbcr) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_GCC_BASE + TB376FC_GCC_USB3_PRIM_PHY_AUX_CBCR, &gcc->phyAuxCbcr) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_GCC_BASE + TB376FC_GCC_USB3_PRIM_PHY_COM_AUX_CBCR, &gcc->phyComAuxCbcr) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_GCC_BASE + TB376FC_GCC_USB3_PRIM_PHY_PIPE_CBCR, &gcc->phyPipeCbcr) != TB376FC_USB_OK) {
        out->status = TB376FC_USB_ERR_MMIO;
        return out->status;
    }

    gcc->primGdsOn = (gcc->usb30PrimGdscr & TB376FC_GCC_GDSCR_PWR_ON) != 0u;
    gcc->phyGdsOn = (gcc->usb3PhyGdscr & TB376FC_GCC_GDSCR_PWR_ON) != 0u;
    gcc->outOfReset = (gcc->usb30PrimBcr & 1u) == 0u;
    gcc->masterRunning = ((gcc->masterCbcr & TB376FC_GCC_CBCR_CLK_ENABLE) != 0u) &&
                         ((gcc->masterCbcr & TB376FC_GCC_CBCR_CLK_OFF) == 0u);
    gcc->cfgNocEnabled = ((gcc->cfgNocAxiCbcr & TB376FC_GCC_CBCR_CLK_ENABLE) != 0u) &&
                         ((gcc->cfgNocAxiCbcr & TB376FC_GCC_CBCR_CLK_OFF) == 0u);
    gcc->aggreEnabled = ((gcc->aggreAxiCbcr & TB376FC_GCC_CBCR_CLK_ENABLE) != 0u) &&
                        ((gcc->aggreAxiCbcr & TB376FC_GCC_CBCR_CLK_OFF) == 0u);
    gcc->clocksReady = gcc->primGdsOn && gcc->outOfReset && gcc->masterRunning &&
                       gcc->cfgNocEnabled && gcc->aggreEnabled;

    // 2. Read APPS SMMU global registers and plan SID 0x40 bypass (read-only).
    Tb376fcUsbSmmuSnapshot *smmu = &out->smmu;
    if (readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_sCR0, &smmu->scr0) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_IDR0, &smmu->idr0) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_IDR1, &smmu->idr1) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_IDR2, &smmu->idr2) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_sGFSR, &smmu->sgfsr) != TB376FC_USB_OK) {
        out->status = TB376FC_USB_ERR_MMIO;
        return out->status;
    }

    smmu->numCb = smmu->idr1 & 0xffu;
    smmu->numS2Cb = (smmu->idr1 >> 16) & 0xffu;
    smmu->numSmrg = smmu->idr0 & 0xffu;
    smmu->exids = (smmu->idr0 >> 8) & 1u;
    smmu->useExids = (smmu->exids != 0u && (smmu->scr0 & (1u << 3)) != 0u) ? 1u : 0u;
    smmu->sms = (smmu->idr0 >> 27) & 1u;
    smmu->pageShift = (smmu->idr1 & (1u << 31)) ? 16u : 12u;
    smmu->pageSize = UINT64_C(1) << smmu->pageShift;
    smmu->globalPages = 1u << (((smmu->idr1 >> 28) & 0x7u) + 1u);
    smmu->totalBytes = (static_cast<uint64_t>(smmu->globalPages) + smmu->numCb) * smmu->pageSize;

    smmu->iasBits = tb376fcDwc3DecodeSmmuAddrBits(smmu->idr2 & 0xfu);
    smmu->oasBits = tb376fcDwc3DecodeSmmuAddrBits((smmu->idr2 >> 4) & 0xfu);
    smmu->ubsBits = tb376fcDwc3DecodeSmmuAddrBits((smmu->idr2 >> 8) & 0xfu);

    smmu->boundsOk =
        (smmu->numCb > 0u) &&
        (smmu->numCb <= 255u) &&
        (smmu->numS2Cb <= smmu->numCb) &&
        (smmu->numSmrg > 0u) &&
        (static_cast<uint64_t>(TB376FC_USB_SMMU_GR0_S2CR_BASE) + 4ull * smmu->numSmrg <= TB376FC_USB_APPS_SMMU_WINDOW) &&
        (smmu->pageSize + static_cast<uint64_t>(TB376FC_USB_SMMU_GR1_CBA2R_OFF) + 4ull * smmu->numCb <=
         static_cast<uint64_t>(smmu->globalPages) * smmu->pageSize) &&
        (smmu->totalBytes <= TB376FC_USB_APPS_SMMU_WINDOW);

    smmu->highDramCovered = (smmu->iasBits >= TB376FC_USB_DMA_ADDR_BITS) &&
                            (smmu->oasBits >= TB376FC_USB_DMA_ADDR_BITS) &&
                            (smmu->ubsBits >= TB376FC_USB_DMA_ADDR_BITS);
    smmu->sgfsrClean = (smmu->sgfsr == 0u);

    if (smmu->boundsOk) {
        uint8_t bankRefCount[256];
        zeroBytes(bankRefCount, sizeof(bankRefCount));
        int32_t firstFaultFreeSlot = -1;
        int32_t firstZeroFreeSlot = -1;

        for (uint32_t i = 0u; i < smmu->numSmrg; ++i) {
            uint32_t smr = 0u;
            uint32_t s2cr = 0u;
            if (readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_SMR_BASE + 4ull * i, &smr) != TB376FC_USB_OK ||
                readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_S2CR_BASE + 4ull * i, &s2cr) != TB376FC_USB_OK) {
                out->status = TB376FC_USB_ERR_MMIO;
                return out->status;
            }
            const bool valid = smmu->useExids ? ((s2cr & (1u << 10)) != 0u) : ((smr & (1u << 31)) != 0u);
            const uint32_t mask = smmu->useExids ? ((smr >> 16) & 0xffffu) : ((smr >> 16) & 0x7fffu);
            const uint32_t id = smmu->useExids ? (smr & 0xffffu) : (smr & 0x7fffu);
            const uint32_t s2crType = (s2cr >> 16) & 0x3u;
            const uint32_t cbndx = s2cr & 0xffu;

            if (valid) {
                if (s2crType == 0u && cbndx < smmu->numCb && bankRefCount[cbndx] < 255u) {
                    bankRefCount[cbndx] += 1u;
                }
                if (((TB376FC_USB_SMMU_SID ^ id) & ~mask) == 0u) {
                    if (smmu->matchingSmrCount == 0u) {
                        smmu->matchingSmrSlot = static_cast<int32_t>(i);
                        smmu->matchingSmrVal = smr;
                        smmu->matchingS2crVal = s2cr;
                    }
                    smmu->matchingSmrCount += 1u;
                    if (mask != 0u || id != TB376FC_USB_SMMU_SID) {
                        smmu->matchingMaskedOrShared = true;
                    }
                }
            } else {
                if (firstFaultFreeSlot < 0 && s2crType == 2u) {
                    firstFaultFreeSlot = static_cast<int32_t>(i);
                }
                if (firstZeroFreeSlot < 0 && s2cr == 0u) {
                    firstZeroFreeSlot = static_cast<int32_t>(i);
                }
            }
        }

        smmu->freeSmrSlot = (firstFaultFreeSlot >= 0) ? firstFaultFreeSlot : firstZeroFreeSlot;

        if (smmu->matchingSmrCount == 1u && !smmu->matchingMaskedOrShared) {
            const uint32_t s2crType = (smmu->matchingS2crVal >> 16) & 0x3u;
            const uint32_t candBank = smmu->matchingS2crVal & 0xffu;
            if (s2crType == 1u) {
                smmu->alreadyBypass = true;
            } else if (s2crType == 0u && candBank >= smmu->numS2Cb &&
                       candBank < smmu->numCb && bankRefCount[candBank] == 1u) {
                smmu->exclusiveBank = static_cast<int32_t>(candBank);
                const uint64_t gr1Base = smmu->pageSize;
                const uint64_t cbBase = (static_cast<uint64_t>(smmu->globalPages) + candBank) * smmu->pageSize;
                if (readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + gr1Base + 4ull * candBank, &smmu->matchedCbar) != TB376FC_USB_OK ||
                    readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + gr1Base + TB376FC_USB_SMMU_GR1_CBA2R_OFF + 4ull * candBank, &smmu->matchedCba2r) != TB376FC_USB_OK ||
                    readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + cbBase + TB376FC_USB_SMMU_CB_SCTLR_OFF, &smmu->matchedSctlr) != TB376FC_USB_OK ||
                    readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + cbBase + TB376FC_USB_SMMU_CB_FSR_OFF, &smmu->matchedCbFsr) != TB376FC_USB_OK) {
                    out->status = TB376FC_USB_ERR_MMIO;
                    return out->status;
                }
                if ((smmu->matchedCbar & 0x30000u) == TB376FC_USB_SMMU_CBAR_S1_BYPASS &&
                    (smmu->matchedCba2r & TB376FC_USB_SMMU_CBA2R_VA64) != 0u &&
                    smmu->matchedSctlr == 0u &&
                    (smmu->matchedCbFsr & TB376FC_USB_SMMU_CB_FSR_FAULT_MASK) == 0u) {
                    smmu->alreadyBypass = true;
                }
            }
        }

        if (smmu->numCb > smmu->numS2Cb) {
            uint32_t b = smmu->numCb;
            while (b > smmu->numS2Cb) {
                --b;
                uint32_t cbar = 0u;
                uint32_t sctlr = 0u;
                const uint64_t cbBase = (static_cast<uint64_t>(smmu->globalPages) + b) * smmu->pageSize;
                if (readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + smmu->pageSize + 4ull * b, &cbar) != TB376FC_USB_OK ||
                    readReg(&roOps, TB376FC_USB_APPS_SMMU_BASE + cbBase + TB376FC_USB_SMMU_CB_SCTLR_OFF, &sctlr) != TB376FC_USB_OK) {
                    out->status = TB376FC_USB_ERR_MMIO;
                    return out->status;
                }
                if (bankRefCount[b] == 0u && cbar == 0u && sctlr == 0u) {
                    smmu->highestFreeBank = static_cast<int32_t>(b);
                    break;
                }
            }
        }

        if (smmu->sms != 0u && smmu->highDramCovered && smmu->sgfsrClean &&
            smmu->matchingSmrCount <= 1u && !smmu->matchingMaskedOrShared) {
            if (smmu->alreadyBypass) {
                smmu->targetSmrSlot = smmu->matchingSmrSlot;
                smmu->targetBank = smmu->exclusiveBank;
                smmu->reusedExistingSmr = true;
                smmu->planValid = true;
            } else if (smmu->matchingSmrCount == 1u) {
                smmu->targetSmrSlot = smmu->matchingSmrSlot;
                smmu->reusedExistingSmr = true;
                smmu->targetBank = (smmu->exclusiveBank >= 0) ? smmu->exclusiveBank : smmu->highestFreeBank;
                smmu->planValid = (smmu->targetSmrSlot >= 0) && (smmu->targetBank >= 0);
            } else {
                smmu->targetSmrSlot = smmu->freeSmrSlot;
                smmu->reusedExistingSmr = false;
                smmu->targetBank = smmu->highestFreeBank;
                smmu->planValid = (smmu->targetSmrSlot >= 0) && (smmu->targetBank >= 0);
            }
        }
    }

    // Never touch QSCRATCH or DWC3 MMIO if GCC clocks/GDSCs are off or core is in reset.
    if (!gcc->clocksReady) {
        out->status = TB376FC_USB_ERR_CLOCKS_OFF;
        return out->status;
    }

    // 3. Read QSCRATCH wrapper registers.
    Tb376fcUsbQscratchSnapshot *qs = &out->qscratch;
    if (readReg(&roOps, TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_RAM1_REG, &qs->ram1Reg) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_GENERAL_CFG, &qs->generalCfg) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_HS_PHY_CTRL, &qs->hsPhyCtrl) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_SS_PHY_CTRL, &qs->ssPhyCtrl) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_PWR_EVNT_IRQ_STAT, &qs->pwrEvntIrqStat) != TB376FC_USB_OK ||
        readReg(&roOps, TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_PWR_EVNT_IRQ_MASK, &qs->pwrEvntIrqMask) != TB376FC_USB_OK) {
        out->status = TB376FC_USB_ERR_MMIO;
        return out->status;
    }
    qs->probed = true;
    qs->pipeUtmiClkSel = (qs->generalCfg & TB376FC_QSCRATCH_GCFG_PIPE_UTMI_SEL) != 0u;
    qs->dbmEnabled = (qs->generalCfg & TB376FC_QSCRATCH_GCFG_DBM_EN) != 0u;

    // 4. Read DWC3 core registers (validate GSNPSID before accessing remaining core state).
    Tb376fcUsbCoreSnapshot *core = &out->core;
    if (readDwc3(&roOps, TB376FC_DWC3_GSNPSID, &core->gsnpsid) != TB376FC_USB_OK) {
        out->status = TB376FC_USB_ERR_MMIO;
        return out->status;
    }
    core->probed = true;
    core->snpsidValid = tb376fcDwc3IsValidSnpsId(core->gsnpsid);
    if (!core->snpsidValid) {
        out->status = TB376FC_USB_ERR_BAD_SNPSID;
        return out->status;
    }

    const uint32_t snpsFam = core->gsnpsid & TB376FC_DWC3_GSNPSID_MASK;
    core->isDwc31Or32 = (snpsFam == TB376FC_DWC3_GSNPSID_DWC31) ||
                        (snpsFam == TB376FC_DWC3_GSNPSID_DWC32);
    if (core->isDwc31Or32) {
        if (readDwc3(&roOps, TB376FC_DWC3_VER_NUMBER, &core->verNumber) != TB376FC_USB_OK ||
            readDwc3(&roOps, TB376FC_DWC3_VER_TYPE, &core->verType) != TB376FC_USB_OK) {
            out->status = TB376FC_USB_ERR_MMIO;
            return out->status;
        }
    }

    if (readDwc3(&roOps, TB376FC_DWC3_GUID, &core->guid) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GHWPARAMS0, &core->ghwparams[0]) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GHWPARAMS1, &core->ghwparams[1]) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GHWPARAMS2, &core->ghwparams[2]) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GHWPARAMS3, &core->ghwparams[3]) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GHWPARAMS4, &core->ghwparams[4]) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GHWPARAMS5, &core->ghwparams[5]) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GHWPARAMS6, &core->ghwparams[6]) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GHWPARAMS7, &core->ghwparams[7]) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GHWPARAMS8, &core->ghwparams8) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GCTL, &core->gctl) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GSTS, &core->gsts) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GUSB2PHYCFG0, &core->gusb2phycfg0) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GUSB3PIPECTL0, &core->gusb3pipectl0) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_DCFG, &core->dcfg) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_DCTL, &core->dctl) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_DEVTEN, &core->devten) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_DSTS, &core->dsts) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_DALEPENA, &core->dalepena) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GEVNTADRLO(0u), &core->gevntadrlo0) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GEVNTADRHI(0u), &core->gevntadrhi0) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GEVNTSIZ(0u), &core->gevntsiz0) != TB376FC_USB_OK ||
        readDwc3(&roOps, TB376FC_DWC3_GEVNTCOUNT(0u), &core->gevntcount0) != TB376FC_USB_OK) {
        out->status = TB376FC_USB_ERR_MMIO;
        return out->status;
    }

    core->numEps = (core->ghwparams[3] >> 12) & 0x3fu;
    core->numInEps = (core->ghwparams[3] >> 18) & 0x1fu;
    core->numEvtBufs = (core->ghwparams[1] >> 15) & 0x3fu;
    core->prtCapDir = (core->gctl & TB376FC_DWC3_GCTL_PRTCAPDIR_MASK) >> TB376FC_DWC3_GCTL_PRTCAPDIR_SHIFT;
    core->curMode = core->gsts & TB376FC_DWC3_GSTS_CURMOD_MASK;
    core->connectSpeed = core->dsts & TB376FC_DWC3_DSTS_CONNECTSPD_MASK;
    core->devCtrlHlt = (core->dsts & TB376FC_DWC3_DSTS_DEVCTRLHLT) != 0u;

    if (!smmu->boundsOk) {
        out->status = TB376FC_USB_ERR_SMMU_BOUNDS;
        return out->status;
    }
    if (!smmu->highDramCovered) {
        out->status = TB376FC_USB_ERR_SMMU_ADDR_WIDTH;
        return out->status;
    }
    if (!smmu->sgfsrClean ||
        (smmu->exclusiveBank >= 0 && (smmu->matchedCbFsr & TB376FC_USB_SMMU_CB_FSR_FAULT_MASK) != 0u)) {
        out->status = TB376FC_USB_ERR_SMMU_FAULT;
        return out->status;
    }

    out->activeTakeoverReady =
        gcc->clocksReady &&
        core->snpsidValid &&
        core->numEps >= TB376FC_USB_NUM_ACTIVE_PHY_EPS &&
        core->numEvtBufs >= 1u &&
        smmu->boundsOk &&
        smmu->highDramCovered &&
        smmu->sgfsrClean &&
        smmu->planValid;

    out->status = TB376FC_USB_OK;
    return TB376FC_USB_OK;
}

// ============================================================================
// Mode 2 Internal Helpers: Fault Quiesce, SMMU Bypass, DEPCMD, Descriptors
// ============================================================================
extern "C" void tb376fcDwc3QuiesceOnFault(Tb376fcDwc3Engine *engine) {
    if (!engine) {
        return;
    }
    const bool wasFaulted = engine->faulted;
    engine->faulted = true;
    engine->running = false;
    engine->connected = false;
    engine->configured = false;
    if (!wasFaulted) {
        engine->smmuFaultCount += 1u;
    }

    if (engine->ops.write32) {
        uint32_t dctl = 0u;
        if (engine->ops.read32 &&
            readDwc3(&engine->ops, TB376FC_DWC3_DCTL, &dctl) == TB376FC_USB_OK) {
            (void)writeDwc3(&engine->ops, TB376FC_DWC3_DCTL, dctl & ~TB376FC_DWC3_DCTL_RUN_STOP);
        } else {
            (void)writeDwc3(&engine->ops, TB376FC_DWC3_DCTL, 0u);
        }
        (void)writeDwc3(&engine->ops, TB376FC_DWC3_DEVTEN, 0u);
        const uint32_t evtSiz = (engine->dma.evtBytes & TB376FC_DWC3_GEVNTSIZ_SIZE_MASK) |
                                TB376FC_DWC3_GEVNTSIZ_INTMASK;
        (void)writeDwc3(&engine->ops, TB376FC_DWC3_GEVNTSIZ(0u), evtSiz);
        (void)writeDwc3(&engine->ops, TB376FC_DWC3_DALEPENA, 0u);
        doDsb(&engine->ops);
    }

    engine->ep0OutActive = false;
    engine->ep0InActive = false;
    for (uint32_t i = 0u; i < 4u; ++i) {
        engine->bulkEps[i].enabled = false;
        engine->bulkEps[i].xferActive = false;
    }
}

namespace {

static int programSmmuBypass(Tb376fcDwc3Engine *engine, const Tb376fcUsbSmmuSnapshot *smmu) {
    if (!engine || !smmu || !smmu->planValid || smmu->targetSmrSlot < 0) {
        return TB376FC_USB_ERR_SMMU_NO_SLOT;
    }

    const uint32_t slot = static_cast<uint32_t>(smmu->targetSmrSlot);
    engine->smmuSlot = smmu->targetSmrSlot;
    engine->smmuBank = smmu->targetBank;

    // Fast path: SID 0x40 already configured in verified bypass (either S2CR.TYPE=1 or S1-bypass CB).
    if (smmu->alreadyBypass) {
        engine->smmuProgrammed = false;
        if (smmu->targetBank >= 0) {
            const uint64_t cbBase = (static_cast<uint64_t>(smmu->globalPages) +
                                     static_cast<uint64_t>(smmu->targetBank)) * smmu->pageSize;
            engine->smmuUsingBank = true;
            engine->smmuCbFsrPhys = TB376FC_USB_APPS_SMMU_BASE + cbBase + TB376FC_USB_SMMU_CB_FSR_OFF;
        } else {
            engine->smmuUsingBank = false;
            engine->smmuCbFsrPhys = 0ull;
        }
        return checkSmmuHealth(engine);
    }

    if (smmu->targetBank < 0) {
        return TB376FC_USB_ERR_SMMU_NO_SLOT;
    }

    const uint32_t bank = static_cast<uint32_t>(smmu->targetBank);
    const uint64_t gr1Base = smmu->pageSize;
    const uint64_t cbBase = (static_cast<uint64_t>(smmu->globalPages) + bank) * smmu->pageSize;
    uint32_t val = 0u;

    if (smmu->reusedExistingSmr) {
        if (smmu->useExids) {
            if (writeReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_S2CR_BASE + 4ull * slot, 2u << 16) != TB376FC_USB_OK) {
                return TB376FC_USB_ERR_MMIO;
            }
            doDsb(&engine->ops);
            if (writeReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_SMR_BASE + 4ull * slot, 0u) != TB376FC_USB_OK) {
                return TB376FC_USB_ERR_MMIO;
            }
            doDsb(&engine->ops);
        } else {
            if (writeReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_SMR_BASE + 4ull * slot, 0u) != TB376FC_USB_OK) {
                return TB376FC_USB_ERR_MMIO;
            }
            doDsb(&engine->ops);
            if (readReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_SMR_BASE + 4ull * slot, &val) != TB376FC_USB_OK) {
                return TB376FC_USB_ERR_MMIO;
            }
            if ((val & (1u << 31)) != 0u) {
                return TB376FC_USB_ERR_SMMU_PROGRAM;
            }
        }
    }

    if (writeReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + cbBase + TB376FC_USB_SMMU_CB_SCTLR_OFF, 0u) != TB376FC_USB_OK) {
        return TB376FC_USB_ERR_MMIO;
    }
    doDsb(&engine->ops);

    if (writeReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + gr1Base + 4ull * bank, TB376FC_USB_SMMU_CBAR_S1_BYPASS) != TB376FC_USB_OK ||
        writeReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + gr1Base + TB376FC_USB_SMMU_GR1_CBA2R_OFF + 4ull * bank, TB376FC_USB_SMMU_CBA2R_VA64) != TB376FC_USB_OK) {
        return TB376FC_USB_ERR_MMIO;
    }
    doDsb(&engine->ops);

    if (smmu->useExids) {
        if (writeReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_S2CR_BASE + 4ull * slot, bank) != TB376FC_USB_OK) {
            return TB376FC_USB_ERR_MMIO;
        }
        doDsb(&engine->ops);
        if (writeReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_SMR_BASE + 4ull * slot, TB376FC_USB_SMMU_SID) != TB376FC_USB_OK) {
            return TB376FC_USB_ERR_MMIO;
        }
        doDsb(&engine->ops);
        if (writeReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_S2CR_BASE + 4ull * slot, (1u << 10) | bank) != TB376FC_USB_OK) {
            return TB376FC_USB_ERR_MMIO;
        }
    } else {
        if (writeReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_S2CR_BASE + 4ull * slot, bank) != TB376FC_USB_OK) {
            return TB376FC_USB_ERR_MMIO;
        }
        doDsb(&engine->ops);
        if (writeReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_SMMU_GR0_SMR_BASE + 4ull * slot, (1u << 31) | TB376FC_USB_SMMU_SID) != TB376FC_USB_OK) {
            return TB376FC_USB_ERR_MMIO;
        }
    }
    doDsb(&engine->ops);

    if (readReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + cbBase + TB376FC_USB_SMMU_CB_SCTLR_OFF, &val) != TB376FC_USB_OK || val != 0u) {
        return TB376FC_USB_ERR_SMMU_PROGRAM;
    }
    if (readReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + gr1Base + 4ull * bank, &val) != TB376FC_USB_OK || val != TB376FC_USB_SMMU_CBAR_S1_BYPASS) {
        return TB376FC_USB_ERR_SMMU_PROGRAM;
    }
    if (readReg(&engine->ops, TB376FC_USB_APPS_SMMU_BASE + gr1Base + TB376FC_USB_SMMU_GR1_CBA2R_OFF + 4ull * bank, &val) != TB376FC_USB_OK ||
        (val & TB376FC_USB_SMMU_CBA2R_VA64) == 0u) {
        return TB376FC_USB_ERR_SMMU_PROGRAM;
    }

    engine->smmuProgrammed = true;
    engine->smmuUsingBank = true;
    engine->smmuCbFsrPhys = TB376FC_USB_APPS_SMMU_BASE + cbBase + TB376FC_USB_SMMU_CB_FSR_OFF;
    return checkSmmuHealth(engine);
}

static int sendDepCmd(
    Tb376fcDwc3Engine *engine,
    uint32_t phyEp,
    uint32_t cmd,
    uint32_t par0,
    uint32_t par1,
    uint32_t par2,
    uint32_t *outCmdReg) {
    if (!engine || phyEp >= 32u) {
        return TB376FC_USB_ERR_ARG;
    }
    int rc = writeDwc3(&engine->ops, TB376FC_DWC3_DEPCMDPAR2(phyEp), par2);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    rc = writeDwc3(&engine->ops, TB376FC_DWC3_DEPCMDPAR1(phyEp), par1);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    rc = writeDwc3(&engine->ops, TB376FC_DWC3_DEPCMDPAR0(phyEp), par0);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    doDsb(&engine->ops);

    rc = writeDwc3(&engine->ops, TB376FC_DWC3_DEPCMD(phyEp), cmd | TB376FC_DWC3_DEPCMD_CMDACT);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    doDsb(&engine->ops);

    const uint32_t maxLoops = (engine->cfg.cmdTimeoutLoops > 0u) ? engine->cfg.cmdTimeoutLoops : kDefaultCmdTimeoutLoops;
    for (uint32_t iter = 0u; iter < maxLoops; ++iter) {
        uint32_t reg = 0u;
        rc = readDwc3(&engine->ops, TB376FC_DWC3_DEPCMD(phyEp), &reg);
        if (rc != TB376FC_USB_OK) {
            return rc;
        }
        if ((reg & TB376FC_DWC3_DEPCMD_CMDACT) == 0u) {
            if (outCmdReg) {
                *outCmdReg = reg;
            }
            const uint32_t status = (reg >> TB376FC_DWC3_DEPCMD_STATUS_SHIFT) & TB376FC_DWC3_DEPCMD_STATUS_MASK;
            return (status == 0u) ? TB376FC_USB_OK : TB376FC_USB_ERR_CMD_FAIL;
        }
        doUdelay(&engine->ops, 1u);
    }
    return TB376FC_USB_ERR_TIMEOUT;
}

static int ep0ConfigurePair(Tb376fcDwc3Engine *engine, uint16_t mps, bool isModify) {
    int rc = TB376FC_USB_OK;
    if (!isModify) {
        rc = sendDepCmd(engine, TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPCMD_STARTCFG, 0u, 0u, 0u, nullptr);
        if (rc != TB376FC_USB_OK) {
            return rc;
        }
    }

    const uint32_t action = isModify ? TB376FC_DWC3_DEPCFG_ACTION_MODIFY : TB376FC_DWC3_DEPCFG_ACTION_INIT;
    for (uint32_t ep = 0u; ep <= 1u; ++ep) {
        const uint32_t par0 =
            (TB376FC_DWC3_DEPCFG_EP_TYPE_CTRL << TB376FC_DWC3_DEPCFG_EP_TYPE_SHIFT) |
            (static_cast<uint32_t>(mps) << TB376FC_DWC3_DEPCFG_MPS_SHIFT) |
            (action << TB376FC_DWC3_DEPCFG_ACTION_SHIFT);
        const uint32_t par1 =
            TB376FC_DWC3_DEPCFG_XFER_COMPLETE_EN |
            TB376FC_DWC3_DEPCFG_XFER_NOT_READY_EN |
            (ep << TB376FC_DWC3_DEPCFG_EP_NUM_SHIFT);
        rc = sendDepCmd(engine, ep, TB376FC_DWC3_DEPCMD_SETEPCONFIG, par0, par1, 0u, nullptr);
        if (rc != TB376FC_USB_OK) {
            return rc;
        }
        if (!isModify) {
            rc = sendDepCmd(engine, ep, TB376FC_DWC3_DEPCMD_SETTRANSFRESOURCE, 1u, 0u, 0u, nullptr);
            if (rc != TB376FC_USB_OK) {
                return rc;
            }
        }
    }
    engine->ep0Mps = mps;

    uint32_t dalepena = 0u;
    rc = readDwc3(&engine->ops, TB376FC_DWC3_DALEPENA, &dalepena);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    dalepena |= (1u << TB376FC_USB_PHY_EP0_OUT) | (1u << TB376FC_USB_PHY_EP0_IN);
    rc = writeDwc3(&engine->ops, TB376FC_DWC3_DALEPENA, dalepena);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    doDsb(&engine->ops);
    return TB376FC_USB_OK;
}

static int ep0SubmitTrb(
    Tb376fcDwc3Engine *engine,
    uint32_t phyEp,
    uint32_t trbIndex,
    void *bufVirt,
    uint64_t bufPhys,
    uint32_t length,
    uint32_t trbCtl) {
    if (phyEp > TB376FC_USB_PHY_EP0_IN || trbIndex >= 4u) {
        return TB376FC_USB_ERR_ARG;
    }
    int rc = checkSmmuHealth(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    if (length > 0u) {
        if (!bufVirt || !tb376fcDwc3ValidateDmaRange(bufPhys, length, 1ull)) {
            return TB376FC_USB_ERR_DMA_BOUNDS;
        }
        doCacheFlush(&engine->ops, bufVirt, bufPhys, length);
    }

    Tb376fcDwc3Trb *trb = &engine->ep0TrbsVirt[trbIndex];
    const uint64_t trbPhys = engine->ep0TrbsPhys + static_cast<uint64_t>(trbIndex) * sizeof(Tb376fcDwc3Trb);
    if (!tb376fcDwc3ValidateDmaRange(trbPhys, sizeof(Tb376fcDwc3Trb), 16ull)) {
        return TB376FC_USB_ERR_DMA_BOUNDS;
    }

    trb->bpl = (length > 0u) ? static_cast<uint32_t>(bufPhys & 0xffffffffull) : 0u;
    trb->bph = (length > 0u) ? static_cast<uint32_t>((bufPhys >> 32) & 0xffffffffull) : 0u;
    trb->size = length & TB376FC_DWC3_TRB_SIZE_MASK;
    doDsb(&engine->ops);
    trb->ctrl = TB376FC_DWC3_TRB_HWO |
                TB376FC_DWC3_TRB_LST |
                TB376FC_DWC3_TRB_IOC |
                (trbCtl << TB376FC_DWC3_TRB_TRBCTL_SHIFT);
    doCacheFlush(&engine->ops, trb, trbPhys, sizeof(Tb376fcDwc3Trb));
    doDsb(&engine->ops);

    uint32_t cmdOut = 0u;
    rc = sendDepCmd(
        engine,
        phyEp,
        TB376FC_DWC3_DEPCMD_STARTTRANSFER,
        static_cast<uint32_t>((trbPhys >> 32) & 0xffffffffull),
        static_cast<uint32_t>(trbPhys & 0xffffffffull),
        0u,
        &cmdOut);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    const uint8_t rscIdx = static_cast<uint8_t>((cmdOut >> TB376FC_DWC3_DEPCMD_PARAM_SHIFT) & TB376FC_DWC3_DEPCMD_PARAM_MASK);
    if (phyEp == TB376FC_USB_PHY_EP0_OUT) {
        engine->ep0OutRscIdx = rscIdx;
        engine->ep0OutActive = true;
    } else {
        engine->ep0InRscIdx = rscIdx;
        engine->ep0InActive = true;
    }
    return TB376FC_USB_OK;
}

static int ep0StartSetup(Tb376fcDwc3Engine *engine) {
    engine->ep0State = TB376FC_EP0_SETUP;
    engine->ep0DataLen = 0u;
    zeroBytes(engine->ep0SetupVirt, 8u);
    return ep0SubmitTrb(
        engine,
        TB376FC_USB_PHY_EP0_OUT,
        0u,
        engine->ep0SetupVirt,
        engine->ep0SetupPhys,
        8u,
        TB376FC_DWC3_TRBCTL_CONTROL_SETUP);
}

static int ep0StallAndRearm(Tb376fcDwc3Engine *engine) {
    engine->ep0StallCount += 1u;
    (void)sendDepCmd(engine, TB376FC_USB_PHY_EP0_OUT, TB376FC_DWC3_DEPCMD_SETSTALL, 0u, 0u, 0u, nullptr);
    engine->ep0OutActive = false;
    engine->ep0InActive = false;
    return ep0StartSetup(engine);
}

static bool isSuperSpeed(uint32_t speed) {
    return speed == TB376FC_DWC3_DSTS_SUPERSPEED || speed == TB376FC_DWC3_DSTS_SUPERSPEED_PLUS;
}

static uint32_t buildDeviceDescriptor(const Tb376fcDwc3Engine *engine, uint8_t *buf) {
    const bool ss = isSuperSpeed(engine->speed);
    const uint16_t bcdUsb = ss ? UINT16_C(0x0300) : UINT16_C(0x0200);
    const uint8_t mps0 = ss ? UINT8_C(9) : UINT8_C(64);  // 2^9 = 512 for USB3
    buf[0] = 18u;
    buf[1] = TB376FC_USB_DT_DEVICE;
    buf[2] = static_cast<uint8_t>(bcdUsb & 0xffu);
    buf[3] = static_cast<uint8_t>((bcdUsb >> 8) & 0xffu);
    buf[4] = 0xefu;  // Miscellaneous / IAD Composite
    buf[5] = 0x02u;
    buf[6] = 0x01u;
    buf[7] = mps0;
    buf[8] = static_cast<uint8_t>(engine->cfg.vendorId & 0xffu);
    buf[9] = static_cast<uint8_t>((engine->cfg.vendorId >> 8) & 0xffu);
    buf[10] = static_cast<uint8_t>(engine->cfg.productId & 0xffu);
    buf[11] = static_cast<uint8_t>((engine->cfg.productId >> 8) & 0xffu);
    buf[12] = static_cast<uint8_t>(engine->cfg.bcdDevice & 0xffu);
    buf[13] = static_cast<uint8_t>((engine->cfg.bcdDevice >> 8) & 0xffu);
    buf[14] = 1u;  // iManufacturer
    buf[15] = 2u;  // iProduct
    buf[16] = 3u;  // iSerialNumber
    buf[17] = 1u;  // bNumConfigurations
    return 18u;
}

static uint32_t appendBulkEpDesc(uint8_t *dst, uint8_t epAddr, uint16_t mps, bool ss) {
    uint32_t off = 0u;
    dst[off++] = 7u;
    dst[off++] = TB376FC_USB_DT_ENDPOINT;
    dst[off++] = epAddr;
    dst[off++] = 0x02u;  // Bulk
    dst[off++] = static_cast<uint8_t>(mps & 0xffu);
    dst[off++] = static_cast<uint8_t>((mps >> 8) & 0xffu);
    dst[off++] = 0x00u;
    if (ss) {
        dst[off++] = 6u;
        dst[off++] = TB376FC_USB_DT_SS_EP_COMP;
        dst[off++] = 3u;  // bMaxBurst = 3 (4 packets)
        dst[off++] = 0u;
        dst[off++] = 0u;
        dst[off++] = 0u;
    }
    return off;
}

static uint32_t buildConfigDescriptor(const Tb376fcDwc3Engine *engine, uint8_t *buf) {
    const bool ss = isSuperSpeed(engine->speed);
    const uint16_t mps = ss ? UINT16_C(1024)
                            : ((engine->speed == TB376FC_DWC3_DSTS_HIGHSPEED) ? UINT16_C(512) : UINT16_C(64));
    const bool dbgEn = isDebugInterfaceEnabled(engine);
    const uint8_t ncmCtrlIf = ncmCtrlInterfaceNum(engine);
    const uint8_t ncmDataIf = ncmDataInterfaceNum(engine);
    const uint8_t numIfs = totalInterfaceCount(engine);
    uint32_t off = 9u;

    // IF 0: Placeholder vendor interface (0 EPs so EP 0x01/0x81 belong to CDC-NCM Data)
    buf[off++] = 9u; buf[off++] = TB376FC_USB_DT_INTERFACE;
    buf[off++] = 0u; buf[off++] = 0u; buf[off++] = 0u;
    buf[off++] = TB376FC_USB_USBMUX_CLASS;
    buf[off++] = TB376FC_USB_USBMUX_SUBCLASS;
    buf[off++] = TB376FC_USB_USBMUX_PROTOCOL;
    buf[off++] = 4u;

    // Verify-only IF 1: Live 480 Mbps USB Debug Console (Bulk OUT 0x02, Bulk IN 0x82).
    // Completely omitted in production (enableDebugInterface=false).
    if (dbgEn) {
        buf[off++] = 9u; buf[off++] = TB376FC_USB_DT_INTERFACE;
        buf[off++] = 1u; buf[off++] = 0u; buf[off++] = 2u;
        buf[off++] = TB376FC_USB_DEBUG_CLASS;
        buf[off++] = TB376FC_USB_DEBUG_SUBCLASS;
        buf[off++] = TB376FC_USB_DEBUG_PROTOCOL;
        buf[off++] = 5u;
        off += appendBulkEpDesc(buf + off, 0x02u, mps, ss);
        off += appendBulkEpDesc(buf + off, 0x82u, mps, ss);
    }

    // IAD: groups CDC-NCM Control IF + Data IF (IF 1+2 in prod, IF 2+3 in verify)
    buf[off++] = 8u; buf[off++] = 0x0bu;
    buf[off++] = ncmCtrlIf; buf[off++] = 2u;
    buf[off++] = 0x02u; buf[off++] = 0x0du; buf[off++] = 0x00u; buf[off++] = 7u;

    // CDC-NCM Control (0x02/0x0D/0x00) + Interrupt IN EP 0x83 (required by Linux cdc_ncm apple_tethering)
    buf[off++] = 9u; buf[off++] = TB376FC_USB_DT_INTERFACE;
    buf[off++] = ncmCtrlIf; buf[off++] = 0u; buf[off++] = 1u;
    buf[off++] = 0x02u; buf[off++] = 0x0du; buf[off++] = 0x00u; buf[off++] = 7u;

    // CDC Header (1.10)
    buf[off++] = 5u; buf[off++] = 0x24u; buf[off++] = 0x00u; buf[off++] = 0x10u; buf[off++] = 0x01u;
    // CDC Union (master=ncmCtrlIf, slave=ncmDataIf)
    buf[off++] = 5u; buf[off++] = 0x24u; buf[off++] = 0x06u; buf[off++] = ncmCtrlIf; buf[off++] = ncmDataIf;
    // CDC Ethernet Networking (iMACAddress=6 -> host MAC "025442376FC2", wMaxSegmentSize=1514)
    buf[off++] = 13u; buf[off++] = 0x24u; buf[off++] = 0x0fu; buf[off++] = 6u;
    buf[off++] = 0u; buf[off++] = 0u; buf[off++] = 0u; buf[off++] = 0u;
    buf[off++] = 0xeau; buf[off++] = 0x05u;  // 1514
    buf[off++] = 0u; buf[off++] = 0u; buf[off++] = 0u;
    // CDC NCM Functional (v1.00, bmNetworkCapabilities=0x1F)
    buf[off++] = 6u; buf[off++] = 0x24u; buf[off++] = 0x1au;
    buf[off++] = 0x00u; buf[off++] = 0x01u; buf[off++] = 0x1fu;
    // Interrupt IN EP 0x83 (MPS 16, bInterval 9 -> 32 ms)
    buf[off++] = 7u; buf[off++] = TB376FC_USB_DT_ENDPOINT;
    buf[off++] = 0x83u; buf[off++] = 0x03u; buf[off++] = 16u; buf[off++] = 0u; buf[off++] = 9u;
    if (ss) {
        buf[off++] = 6u; buf[off++] = TB376FC_USB_DT_SS_EP_COMP;
        buf[off++] = 0u; buf[off++] = 0u; buf[off++] = 16u; buf[off++] = 0u;
    }

    // CDC-NCM Data Alt 0: inactive (0 EPs)
    buf[off++] = 9u; buf[off++] = TB376FC_USB_DT_INTERFACE;
    buf[off++] = ncmDataIf; buf[off++] = 0u; buf[off++] = 0u;
    buf[off++] = 0x0au; buf[off++] = 0x00u; buf[off++] = 0x01u; buf[off++] = 8u;

    // CDC-NCM Data Alt 1: active (Bulk OUT 0x01, Bulk IN 0x81)
    buf[off++] = 9u; buf[off++] = TB376FC_USB_DT_INTERFACE;
    buf[off++] = ncmDataIf; buf[off++] = 1u; buf[off++] = 2u;
    buf[off++] = 0x0au; buf[off++] = 0x00u; buf[off++] = 0x01u; buf[off++] = 8u;
    off += appendBulkEpDesc(buf + off, 0x01u, mps, ss);
    off += appendBulkEpDesc(buf + off, 0x81u, mps, ss);

    buf[0] = 9u; buf[1] = TB376FC_USB_DT_CONFIG;
    buf[2] = static_cast<uint8_t>(off & 0xffu);
    buf[3] = static_cast<uint8_t>((off >> 8) & 0xffu);
    buf[4] = numIfs; // bNumInterfaces (3 in prod, 4 in verify)
    buf[5] = 1u;     // bConfigurationValue
    buf[6] = 0u;
    buf[7] = 0xc0u;  // Self-powered
    buf[8] = 250u;   // 500 mA
    return off;
}

static uint32_t buildStringDescriptor(
    const Tb376fcDwc3Engine *engine,
    uint8_t index,
    uint8_t *buf,
    uint32_t maxBytes) {
    if (index == 0u) {
        if (maxBytes < 4u) {
            return 0u;
        }
        buf[0] = 4u;
        buf[1] = TB376FC_USB_DT_STRING;
        buf[2] = 0x09u;  // US English (0x0409)
        buf[3] = 0x04u;
        return 4u;
    }

    const char *str = nullptr;
    switch (index) {
        case 1u: str = "Apple Inc."; break;
        case 2u: str = "Lenovo Xiaoxin Pad Pro 13 (TB376FC)"; break;
        case 3u: str = "TB376FC-SM8735-0001"; break;
        case 4u: str = "AppleUSBMux"; break;
        case 5u:
            if (!isDebugInterfaceEnabled(engine)) {
                return 0u;
            }
            str = "TB376FC Bulk Debug";
            break;
        case 6u: str = "025442376FC2"; break;
        case 7u: str = "TB376FC USB-NCM Control"; break;
        case 8u: str = "TB376FC USB-NCM Data"; break;
        default: return 0u;
    }

    uint32_t len = 0u;
    while (str[len] != '\0') {
        ++len;
    }
    const uint32_t descLen = 2u + 2u * len;
    if (descLen > maxBytes || descLen > 254u) {
        return 0u;
    }
    buf[0] = static_cast<uint8_t>(descLen);
    buf[1] = TB376FC_USB_DT_STRING;
    for (uint32_t i = 0u; i < len; ++i) {
        buf[2u + 2u * i] = static_cast<uint8_t>(str[i]);
        buf[2u + 2u * i + 1u] = 0u;
    }
    return descLen;
}

static uint32_t buildDeviceQualifierDescriptor(uint8_t *buf) {
    buf[0] = 10u;
    buf[1] = TB376FC_USB_DT_DEVICE_QUALIFIER;
    buf[2] = 0x00u;
    buf[3] = 0x02u;
    buf[4] = 0x00u;
    buf[5] = 0x00u;
    buf[6] = 0x00u;
    buf[7] = 64u;
    buf[8] = 1u;
    buf[9] = 0u;
    return 10u;
}

static uint32_t buildBosDescriptor(uint8_t *buf) {
    // 5-byte BOS header + 7-byte USB 2.0 Ext + 10-byte SS Device Cap = 22 bytes
    static const uint8_t kBos[22] = {
        5u, TB376FC_USB_DT_BOS, 22u, 0u, 2u,
        7u, TB376FC_USB_DT_DEVICE_CAPABILITY, 0x02u, 0x02u, 0x00u, 0x00u, 0x00u,
        10u, TB376FC_USB_DT_DEVICE_CAPABILITY, 0x03u, 0x00u, 0x0eu, 0x00u, 0x01u, 0x0au, 0xffu, 0x07u
    };
    copyBytes(buf, kBos, sizeof(kBos));
    return sizeof(kBos);
}

static int ncmIntKickIfPending(Tb376fcDwc3Engine *engine) {
    if (!engine || !engine->configured || !engine->ncmIntEnabled ||
        engine->ncmIntActive || engine->ncmIntNotifyPending == 0u ||
        !engine->ncmIntTrbVirt || !engine->ncmIntBufVirt) {
        return TB376FC_USB_OK;
    }
    int rc = checkSmmuHealth(engine);
    if (rc != TB376FC_USB_OK) return rc;

    uint32_t len = 0u;
    uint8_t *b = engine->ncmIntBufVirt;
    const uint8_t ctrlIf = ncmCtrlInterfaceNum(engine);
    if ((engine->ncmIntNotifyPending & 0x01u) != 0u) {
        engine->ncmIntNotifyPending &= static_cast<uint8_t>(~0x01u);
        // NETWORK_CONNECTION(connected=1, ctrlIface=ctrlIf)
        b[0] = 0xa1u; b[1] = 0x00u; b[2] = 0x01u; b[3] = 0x00u;
        b[4] = ctrlIf; b[5] = 0x00u; b[6] = 0x00u; b[7] = 0x00u;
        len = 8u;
    } else if ((engine->ncmIntNotifyPending & 0x02u) != 0u) {
        engine->ncmIntNotifyPending &= static_cast<uint8_t>(~0x02u);
        // CONNECTION_SPEED_CHANGE(480Mbps = 0x1c9c3800, ctrlIface=ctrlIf)
        b[0] = 0xa1u; b[1] = 0x2au; b[2] = 0x00u; b[3] = 0x00u;
        b[4] = ctrlIf; b[5] = 0x00u; b[6] = 0x08u; b[7] = 0x00u;
        b[8] = 0x00u; b[9] = 0x38u; b[10] = 0x9cu; b[11] = 0x1cu;
        b[12] = 0x00u; b[13] = 0x38u; b[14] = 0x9cu; b[15] = 0x1cu;
        len = 16u;
    } else {
        return TB376FC_USB_OK;
    }

    doCacheFlush(&engine->ops, b, engine->ncmIntBufPhys, len);
    Tb376fcDwc3Trb *trb = engine->ncmIntTrbVirt;
    trb->bpl = static_cast<uint32_t>(engine->ncmIntBufPhys & 0xffffffffull);
    trb->bph = static_cast<uint32_t>((engine->ncmIntBufPhys >> 32) & 0xffffffffull);
    trb->size = len & TB376FC_DWC3_TRB_SIZE_MASK;
    doDsb(&engine->ops);
    trb->ctrl = TB376FC_DWC3_TRB_HWO | TB376FC_DWC3_TRB_LST | TB376FC_DWC3_TRB_IOC |
                (TB376FC_DWC3_TRBCTL_NORMAL << TB376FC_DWC3_TRB_TRBCTL_SHIFT);
    doCacheFlush(&engine->ops, trb, engine->ncmIntTrbPhys, sizeof(Tb376fcDwc3Trb));
    doDsb(&engine->ops);

    uint32_t cmdOut = 0u;
    rc = sendDepCmd(
        engine, TB376FC_USB_PHY_EP_NCM_INT_IN, TB376FC_DWC3_DEPCMD_STARTTRANSFER,
        static_cast<uint32_t>((engine->ncmIntTrbPhys >> 32) & 0xffffffffull),
        static_cast<uint32_t>(engine->ncmIntTrbPhys & 0xffffffffull), 0u, &cmdOut);
    if (rc != TB376FC_USB_OK) {
        trb->ctrl &= ~TB376FC_DWC3_TRB_HWO;
        doCacheFlush(&engine->ops, trb, engine->ncmIntTrbPhys, sizeof(Tb376fcDwc3Trb));
        return rc;
    }
    engine->ncmIntRscIdx = static_cast<uint8_t>((cmdOut >> TB376FC_DWC3_DEPCMD_PARAM_SHIFT) & TB376FC_DWC3_DEPCMD_PARAM_MASK);
    engine->ncmIntActive = true;
    return TB376FC_USB_OK;
}

static void resetNcmDataEps(Tb376fcDwc3Engine *engine, bool activate) {
    for (uint32_t i = 0u; i < 2u; ++i) {
        const uint32_t phyEp = TB376FC_USB_PHY_EP_MUX_OUT + i;
        Tb376fcDwc3BulkEpState *ep = &engine->bulkEps[i];
        if (ep->xferActive && !engine->faulted) {
            const uint32_t cmd = TB376FC_DWC3_DEPCMD_ENDTRANSFER | TB376FC_DWC3_DEPCMD_HIPRI_FORCERM |
                                 (static_cast<uint32_t>(ep->xferRscIdx) << TB376FC_DWC3_DEPCMD_PARAM_SHIFT);
            (void)sendDepCmd(engine, phyEp, cmd, 0u, 0u, 0u, nullptr);
        }
        ep->xferActive = false;
        ep->stalled = false;
        ep->queuedHead = 0u; ep->queuedTail = 0u; ep->queuedCount = 0u;
        ep->enqueueIdx = 0u; ep->activeSlot = 0u;
        zeroBytes(ep->pending, sizeof(ep->pending));
        if (activate && !engine->faulted) {
            (void)sendDepCmd(engine, phyEp, TB376FC_DWC3_DEPCMD_CLEARSTALL, 0u, 0u, 0u, nullptr);
        }
    }
}

static int disableBulkEndpoints(Tb376fcDwc3Engine *engine) {
    const uint32_t bulkCount = activeBulkEpCount(engine);
    for (uint32_t i = 0u; i < 4u; ++i) {
        const uint32_t phyEp = TB376FC_USB_PHY_EP_MUX_OUT + i;
        Tb376fcDwc3BulkEpState *ep = &engine->bulkEps[i];
        if (i < bulkCount && ep->xferActive && !engine->faulted) {
            const uint32_t cmd = TB376FC_DWC3_DEPCMD_ENDTRANSFER |
                                 TB376FC_DWC3_DEPCMD_HIPRI_FORCERM |
                                 (static_cast<uint32_t>(ep->xferRscIdx) << TB376FC_DWC3_DEPCMD_PARAM_SHIFT);
            (void)sendDepCmd(engine, phyEp, cmd, 0u, 0u, 0u, nullptr);
        }
        ep->enabled = false;
        ep->stalled = false;
        ep->xferActive = false;
        ep->queuedHead = 0u;
        ep->queuedTail = 0u;
        ep->queuedCount = 0u;
        ep->enqueueIdx = 0u;
        ep->activeSlot = 0u;
        zeroBytes(ep->pending, sizeof(ep->pending));
    }
    if (engine->ncmIntActive && !engine->faulted) {
        const uint32_t icmd = TB376FC_DWC3_DEPCMD_ENDTRANSFER | TB376FC_DWC3_DEPCMD_HIPRI_FORCERM |
                              (static_cast<uint32_t>(engine->ncmIntRscIdx) << TB376FC_DWC3_DEPCMD_PARAM_SHIFT);
        (void)sendDepCmd(engine, TB376FC_USB_PHY_EP_NCM_INT_IN, icmd, 0u, 0u, 0u, nullptr);
    }
    engine->ncmIntEnabled = false;
    engine->ncmIntActive = false;
    engine->ncmDataAlt = 0u;
    engine->ncmIntNotifyPending = 0u;
    tb376fc_usb_ncm_on_alt_setting(0u);
    engine->configured = false;
    engine->configValue = 0u;
    engine->configGeneration += 1u;
    if (!engine->faulted) {
        const uint32_t ep0Mask = (1u << TB376FC_USB_PHY_EP0_OUT) | (1u << TB376FC_USB_PHY_EP0_IN);
        (void)writeDwc3(&engine->ops, TB376FC_DWC3_DALEPENA, ep0Mask);
        doDsb(&engine->ops);
    }
    return TB376FC_USB_OK;
}

static int configureBulkEndpoints(Tb376fcDwc3Engine *engine) {
    int rc = checkSmmuHealth(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    // Reset transfer resource index allocation starting at non-EP0 resource 2.
    const uint32_t startCfgCmd = TB376FC_DWC3_DEPCMD_STARTCFG |
                                 (2u << TB376FC_DWC3_DEPCMD_PARAM_SHIFT);
    rc = sendDepCmd(engine, TB376FC_USB_PHY_EP0_OUT, startCfgCmd, 0u, 0u, 0u, nullptr);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    const uint16_t mps = (engine->bulkMps > 0u) ? engine->bulkMps : UINT16_C(512);
    const uint32_t burst = isSuperSpeed(engine->speed) ? 3u : 0u;
    const uint32_t bulkCount = activeBulkEpCount(engine);
    uint32_t dalepena = (1u << TB376FC_USB_PHY_EP0_OUT) | (1u << TB376FC_USB_PHY_EP0_IN);

    for (uint32_t i = 0u; i < 4u; ++i) {
        Tb376fcDwc3BulkEpState *ep = &engine->bulkEps[i];
        if (i >= bulkCount) {
            ep->enabled = false;
            ep->stalled = false;
            ep->xferActive = false;
            ep->queuedHead = 0u;
            ep->queuedTail = 0u;
            ep->queuedCount = 0u;
            ep->enqueueIdx = 0u;
            ep->activeSlot = 0u;
            zeroBytes(ep->pending, sizeof(ep->pending));
            continue;
        }
        const uint32_t phyEp = TB376FC_USB_PHY_EP_MUX_OUT + i;
        const uint32_t par0 =
            (TB376FC_DWC3_DEPCFG_EP_TYPE_BULK << TB376FC_DWC3_DEPCFG_EP_TYPE_SHIFT) |
            (static_cast<uint32_t>(mps) << TB376FC_DWC3_DEPCFG_MPS_SHIFT) |
            (static_cast<uint32_t>(ep->fifoNum) << TB376FC_DWC3_DEPCFG_FIFO_SHIFT) |
            (burst << TB376FC_DWC3_DEPCFG_BURST_SHIFT) |
            (TB376FC_DWC3_DEPCFG_ACTION_INIT << TB376FC_DWC3_DEPCFG_ACTION_SHIFT);
        const uint32_t par1 =
            TB376FC_DWC3_DEPCFG_XFER_COMPLETE_EN |
            TB376FC_DWC3_DEPCFG_XFER_IN_PROGRESS |
            (phyEp << TB376FC_DWC3_DEPCFG_EP_NUM_SHIFT);

        rc = sendDepCmd(engine, phyEp, TB376FC_DWC3_DEPCMD_SETEPCONFIG, par0, par1, 0u, nullptr);
        if (rc != TB376FC_USB_OK) {
            return rc;
        }
        rc = sendDepCmd(engine, phyEp, TB376FC_DWC3_DEPCMD_SETTRANSFRESOURCE, 1u, 0u, 0u, nullptr);
        if (rc != TB376FC_USB_OK) {
            return rc;
        }

        const size_t ringBytes = static_cast<size_t>(TB376FC_USB_BULK_RING_TRB_COUNT) * sizeof(Tb376fcDwc3Trb);
        zeroBytes(ep->trbRingVirt, ringBytes);
        Tb376fcDwc3Trb *linkTrb = &ep->trbRingVirt[TB376FC_USB_BULK_RING_SLOTS];
        linkTrb->bpl = static_cast<uint32_t>(ep->trbRingPhys & 0xffffffffull);
        linkTrb->bph = static_cast<uint32_t>((ep->trbRingPhys >> 32) & 0xffffffffull);
        linkTrb->size = 0u;
        linkTrb->ctrl = TB376FC_DWC3_TRB_HWO | (TB376FC_DWC3_TRBCTL_LINK << TB376FC_DWC3_TRB_TRBCTL_SHIFT);
        doCacheFlush(&engine->ops, ep->trbRingVirt, ep->trbRingPhys, ringBytes);
        doDsb(&engine->ops);

        ep->mps = mps;
        ep->enabled = true;
        ep->stalled = false;
        ep->xferActive = false;
        ep->queuedHead = 0u;
        ep->queuedTail = 0u;
        ep->queuedCount = 0u;
        ep->enqueueIdx = 0u;
        ep->activeSlot = 0u;
        zeroBytes(ep->pending, sizeof(ep->pending));
        dalepena |= (1u << phyEp);
    }
    {
        const uint32_t ipar0 =
            (TB376FC_DWC3_DEPCFG_EP_TYPE_INTR << TB376FC_DWC3_DEPCFG_EP_TYPE_SHIFT) |
            (16u << TB376FC_DWC3_DEPCFG_MPS_SHIFT) |
            (3u << TB376FC_DWC3_DEPCFG_FIFO_SHIFT) |
            (TB376FC_DWC3_DEPCFG_ACTION_INIT << TB376FC_DWC3_DEPCFG_ACTION_SHIFT);
        const uint32_t ipar1 =
            TB376FC_DWC3_DEPCFG_XFER_COMPLETE_EN |
            TB376FC_DWC3_DEPCFG_XFER_IN_PROGRESS |
            (8u << 16) |
            (TB376FC_USB_PHY_EP_NCM_INT_IN << TB376FC_DWC3_DEPCFG_EP_NUM_SHIFT);
        rc = sendDepCmd(engine, TB376FC_USB_PHY_EP_NCM_INT_IN, TB376FC_DWC3_DEPCMD_SETEPCONFIG, ipar0, ipar1, 0u, nullptr);
        if (rc != TB376FC_USB_OK) return rc;
        rc = sendDepCmd(engine, TB376FC_USB_PHY_EP_NCM_INT_IN, TB376FC_DWC3_DEPCMD_SETTRANSFRESOURCE, 1u, 0u, 0u, nullptr);
        if (rc != TB376FC_USB_OK) return rc;
        engine->ncmIntEnabled = true;
        engine->ncmIntActive = false;
        engine->ncmDataAlt = 0u;
        engine->ncmIntNotifyPending = 0u;
        dalepena |= (1u << TB376FC_USB_PHY_EP_NCM_INT_IN);
    }
    rc = writeDwc3(&engine->ops, TB376FC_DWC3_DALEPENA, dalepena);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    doDsb(&engine->ops);
    return TB376FC_USB_OK;
}

static int bulkKickIfIdle(Tb376fcDwc3Engine *engine, uint32_t phyEp) {
    if (!isValidBulkPhyEp(phyEp)) {
        return TB376FC_USB_ERR_ARG;
    }
    if (!isActiveBulkPhyEp(engine, phyEp)) {
        return TB376FC_USB_ERR_NOT_CONFIGURED;
    }
    Tb376fcDwc3BulkEpState *ep = &engine->bulkEps[phyEp - TB376FC_USB_PHY_EP_MUX_OUT];
    if (!ep->enabled || !ep->trbRingVirt || ep->stalled || ep->xferActive || ep->queuedCount == 0u) {
        return TB376FC_USB_OK;
    }

    int rc = checkSmmuHealth(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    const uint32_t slot = ep->queuedHead;
    const Tb376fcDwc3BulkReq *req = &ep->pending[slot];
    if (!req->inUse || !tb376fcDwc3ValidateDmaRange(req->bufPhys, req->requestedBytes, 1ull)) {
        return TB376FC_USB_ERR_DMA_BOUNDS;
    }

    // Clean+invalidate payload buffer before handing ownership to DWC3 DMA.
    doCacheFlush(&engine->ops, req->bufVirt, req->bufPhys, req->requestedBytes);

    Tb376fcDwc3Trb *trb = &ep->trbRingVirt[slot];
    const uint64_t trbPhys = ep->trbRingPhys + static_cast<uint64_t>(slot) * sizeof(Tb376fcDwc3Trb);
    if (!tb376fcDwc3ValidateDmaRange(trbPhys, sizeof(Tb376fcDwc3Trb), 16ull)) {
        return TB376FC_USB_ERR_DMA_BOUNDS;
    }

    trb->bpl = static_cast<uint32_t>(req->bufPhys & 0xffffffffull);
    trb->bph = static_cast<uint32_t>((req->bufPhys >> 32) & 0xffffffffull);
    trb->size = req->requestedBytes & TB376FC_DWC3_TRB_SIZE_MASK;
    doDsb(&engine->ops);
    trb->ctrl = TB376FC_DWC3_TRB_HWO |
                TB376FC_DWC3_TRB_LST |
                TB376FC_DWC3_TRB_IOC |
                (TB376FC_DWC3_TRBCTL_NORMAL << TB376FC_DWC3_TRB_TRBCTL_SHIFT);
    doCacheFlush(&engine->ops, trb, trbPhys, sizeof(Tb376fcDwc3Trb));
    doDsb(&engine->ops);

    uint32_t cmdOut = 0u;
    rc = sendDepCmd(
        engine,
        phyEp,
        TB376FC_DWC3_DEPCMD_STARTTRANSFER,
        static_cast<uint32_t>((trbPhys >> 32) & 0xffffffffull),
        static_cast<uint32_t>(trbPhys & 0xffffffffull),
        0u,
        &cmdOut);
    if (rc != TB376FC_USB_OK) {
        trb->ctrl &= ~TB376FC_DWC3_TRB_HWO;
        doCacheFlush(&engine->ops, trb, trbPhys, sizeof(Tb376fcDwc3Trb));
        return rc;
    }

    ep->xferRscIdx = static_cast<uint8_t>((cmdOut >> TB376FC_DWC3_DEPCMD_PARAM_SHIFT) & TB376FC_DWC3_DEPCMD_PARAM_MASK);
    ep->activeSlot = slot;
    ep->xferActive = true;
    ep->enqueueIdx = (slot + 1u) % TB376FC_USB_BULK_RING_SLOTS;
    return TB376FC_USB_OK;
}

static int handleBulkEvent(Tb376fcDwc3Engine *engine, uint32_t phyEp, uint32_t evtType) {
    if (!isValidBulkPhyEp(phyEp) || !isActiveBulkPhyEp(engine, phyEp)) {
        return TB376FC_USB_OK;
    }
    if (evtType != TB376FC_DWC3_DEPEVT_XFERCOMPLETE && evtType != TB376FC_DWC3_DEPEVT_XFERINPROGRESS) {
        return TB376FC_USB_OK;
    }

    Tb376fcDwc3BulkEpState *ep = &engine->bulkEps[phyEp - TB376FC_USB_PHY_EP_MUX_OUT];
    if (!ep->enabled || !ep->trbRingVirt || !ep->xferActive || ep->queuedCount == 0u) {
        return TB376FC_USB_OK;
    }

    const uint32_t slot = ep->activeSlot;
    Tb376fcDwc3BulkReq req = ep->pending[slot];
    Tb376fcDwc3Trb *trb = &ep->trbRingVirt[slot];
    const uint64_t trbPhys = ep->trbRingPhys + static_cast<uint64_t>(slot) * sizeof(Tb376fcDwc3Trb);

    doDsb(&engine->ops);
    doCacheFlush(&engine->ops, trb, trbPhys, sizeof(Tb376fcDwc3Trb));

    const uint32_t remaining = trb->size & TB376FC_DWC3_TRB_SIZE_MASK;
    const uint32_t trbStatus = (trb->size >> TB376FC_DWC3_TRB_STS_SHIFT) & 0xfu;
    const uint32_t actualBytes = (remaining <= req.requestedBytes) ? (req.requestedBytes - remaining) : 0u;

    if (!ep->isIn && req.bufVirt && req.requestedBytes > 0u) {
        doCacheFlush(&engine->ops, req.bufVirt, req.bufPhys, req.requestedBytes);
    }

    Tb376fcDwc3BulkCompletion comp;
    zeroBytes(&comp, sizeof(comp));
    comp.completed = true;
    comp.phyEp = phyEp;
    comp.tag = req.tag;
    comp.requestedBytes = req.requestedBytes;
    comp.actualBytes = actualBytes;
    comp.trbStatus = trbStatus;
    comp.status = (trbStatus == 0u) ? TB376FC_USB_OK : TB376FC_USB_ERR_CMD_FAIL;

    ep->pending[slot].inUse = false;
    ep->queuedHead = (ep->queuedHead + 1u) % TB376FC_USB_BULK_RING_SLOTS;
    ep->queuedCount -= 1u;
    ep->xferActive = false;
    ep->completedCount += 1u;
    ep->completedBytesTotal += actualBytes;

    engine->lastCompletion = comp;
    engine->hasLastCompletion = true;

    if (engine->bulkCompleteCb) {
        engine->bulkCompleteCb(engine->bulkCompleteCtx, &comp);
    }

    if (ep->queuedCount > 0u && ep->enabled && !engine->faulted) {
        return bulkKickIfIdle(engine, phyEp);
    }
    return TB376FC_USB_OK;
}

static int findBulkEpByUsbAddr(const Tb376fcDwc3Engine *engine, uint8_t usbAddr, uint32_t *outPhyEp) {
    if (usbAddr == 0u) {
        return TB376FC_USB_ERR_ARG;
    }
    const uint32_t bulkCount = activeBulkEpCount(engine);
    for (uint32_t i = 0u; i < bulkCount; ++i) {
        if (engine->bulkEps[i].usbEpAddr == usbAddr) {
            *outPhyEp = TB376FC_USB_PHY_EP_MUX_OUT + i;
            return TB376FC_USB_OK;
        }
    }
    return TB376FC_USB_ERR_ARG;
}

static int handleEp0Setup(Tb376fcDwc3Engine *engine) {
    const Tb376fcUsbSetupPacket *s = &engine->lastSetup;
    const uint8_t reqType = s->bmRequestType & 0x60u;  // 0x00 = Standard
    const uint8_t recipient = s->bmRequestType & 0x1fu;
    const bool dirIn = (s->bmRequestType & 0x80u) != 0u;
    const uint8_t ncmCtrlIf = ncmCtrlInterfaceNum(engine);
    const uint8_t ncmDataIf = ncmDataInterfaceNum(engine);
    const uint8_t numIfs = totalInterfaceCount(engine);

    // CDC-NCM Class Interface requests on active CDC-NCM Control IF (IF 1 in prod, IF 2 in verify)
    if (reqType == 0x20u && recipient == 0x01u && (s->wIndex & 0xffu) == ncmCtrlIf) {
        if (dirIn) {
            if (s->wLength == 0u) {
                return ep0StallAndRearm(engine);
            }
            uint32_t outLen = 0u;
            zeroBytes(engine->ep0DataVirt, TB376FC_USB_EP0_MAX_DATA_BYTES);
            if (tb376fc_usb_ncm_handle_ep0(s, nullptr, 0u, engine->ep0DataVirt, TB376FC_USB_EP0_MAX_DATA_BYTES, &outLen) != 0) {
                return ep0StallAndRearm(engine);
            }
            engine->ncmCtrlCount += 1u;
            const uint32_t xferLen = (outLen < s->wLength) ? outLen : s->wLength;
            engine->ep0DataLen = xferLen;
            engine->ep0State = TB376FC_EP0_DATA_IN;
            return ep0SubmitTrb(engine, TB376FC_USB_PHY_EP0_IN, 1u, engine->ep0DataVirt, engine->ep0DataPhys, xferLen, TB376FC_DWC3_TRBCTL_CONTROL_DATA);
        }
        if (s->wLength == 0u) {
            if (tb376fc_usb_ncm_handle_ep0(s, nullptr, 0u, nullptr, 0u, nullptr) != 0) {
                return ep0StallAndRearm(engine);
            }
            engine->ncmCtrlCount += 1u;
            if (s->bRequest == 0x43u && engine->ncmDataAlt == 1u) {
                engine->ncmIntNotifyPending |= 0x03u;
                (void)ncmIntKickIfPending(engine);
            }
            engine->ep0State = TB376FC_EP0_WAIT_STATUS2_IN;
            return TB376FC_USB_OK;
        }
        if (s->wLength <= TB376FC_USB_EP0_MAX_DATA_BYTES) {
            zeroBytes(engine->ep0DataVirt, TB376FC_USB_EP0_MAX_DATA_BYTES);
            engine->ep0DataLen = s->wLength;
            engine->ep0State = TB376FC_EP0_DATA_OUT;
            return ep0SubmitTrb(engine, TB376FC_USB_PHY_EP0_OUT, 1u, engine->ep0DataVirt, engine->ep0DataPhys, s->wLength, TB376FC_DWC3_TRBCTL_CONTROL_DATA);
        }
        return ep0StallAndRearm(engine);
    }
    if (reqType != 0x00u) {
        return ep0StallAndRearm(engine);
    }

    switch (s->bRequest) {
        case TB376FC_USB_REQ_GET_DESCRIPTOR: {
            if (!dirIn || s->wLength == 0u) {
                return ep0StallAndRearm(engine);
            }
            const uint8_t descType = static_cast<uint8_t>((s->wValue >> 8) & 0xffu);
            const uint8_t descIdx = static_cast<uint8_t>(s->wValue & 0xffu);
            uint32_t descLen = 0u;
            zeroBytes(engine->ep0DataVirt, TB376FC_USB_EP0_MAX_DATA_BYTES);

            if (descType == TB376FC_USB_DT_DEVICE && descIdx == 0u) {
                descLen = buildDeviceDescriptor(engine, engine->ep0DataVirt);
            } else if (descType == TB376FC_USB_DT_CONFIG && descIdx == 0u) {
                descLen = buildConfigDescriptor(engine, engine->ep0DataVirt);
            } else if (descType == TB376FC_USB_DT_STRING) {
                descLen = buildStringDescriptor(engine, descIdx, engine->ep0DataVirt, TB376FC_USB_EP0_MAX_DATA_BYTES);
            } else if (descType == TB376FC_USB_DT_DEVICE_QUALIFIER && descIdx == 0u) {
                descLen = buildDeviceQualifierDescriptor(engine->ep0DataVirt);
            } else if (descType == TB376FC_USB_DT_BOS && descIdx == 0u) {
                descLen = buildBosDescriptor(engine->ep0DataVirt);
            }

            if (descLen == 0u) {
                return ep0StallAndRearm(engine);
            }
            const uint32_t xferLen = (descLen < s->wLength) ? descLen : s->wLength;
            engine->ep0DataLen = xferLen;
            engine->ep0State = TB376FC_EP0_DATA_IN;
            return ep0SubmitTrb(
                engine,
                TB376FC_USB_PHY_EP0_IN,
                1u,
                engine->ep0DataVirt,
                engine->ep0DataPhys,
                xferLen,
                TB376FC_DWC3_TRBCTL_CONTROL_DATA);
        }

        case TB376FC_USB_REQ_SET_ADDRESS: {
            if (dirIn || recipient != 0u || s->wLength != 0u || s->wValue > 127u) {
                return ep0StallAndRearm(engine);
            }
            uint32_t dcfg = 0u;
            int rc = readDwc3(&engine->ops, TB376FC_DWC3_DCFG, &dcfg);
            if (rc != TB376FC_USB_OK) {
                return rc;
            }
            dcfg = (dcfg & ~TB376FC_DWC3_DCFG_DEVADDR_MASK) |
                   ((static_cast<uint32_t>(s->wValue) & 0x7fu) << TB376FC_DWC3_DCFG_DEVADDR_SHIFT);
            rc = writeDwc3(&engine->ops, TB376FC_DWC3_DCFG, dcfg);
            if (rc != TB376FC_USB_OK) {
                return rc;
            }
            doDsb(&engine->ops);
            engine->deviceAddress = static_cast<uint8_t>(s->wValue & 0x7fu);
            engine->ep0State = TB376FC_EP0_WAIT_STATUS2_IN;
            return TB376FC_USB_OK;
        }

        case TB376FC_USB_REQ_SET_CONFIGURATION: {
            if (dirIn || recipient != 0u || s->wLength != 0u) {
                return ep0StallAndRearm(engine);
            }
            const uint8_t cfgVal = static_cast<uint8_t>(s->wValue & 0xffu);
            if (cfgVal == 0u) {
                (void)disableBulkEndpoints(engine);
            } else if (cfgVal == 1u) {
                if (engine->configured) {
                    (void)disableBulkEndpoints(engine);
                }
                int rc = configureBulkEndpoints(engine);
                if (rc != TB376FC_USB_OK) {
                    return rc;
                }
                engine->configured = true;
                engine->configValue = 1u;
            } else {
                return ep0StallAndRearm(engine);
            }
            engine->ep0State = TB376FC_EP0_WAIT_STATUS2_IN;
            return TB376FC_USB_OK;
        }

        case TB376FC_USB_REQ_GET_CONFIGURATION: {
            if (!dirIn || recipient != 0u || s->wLength == 0u) {
                return ep0StallAndRearm(engine);
            }
            engine->ep0DataVirt[0] = engine->configValue;
            engine->ep0DataLen = 1u;
            engine->ep0State = TB376FC_EP0_DATA_IN;
            return ep0SubmitTrb(
                engine,
                TB376FC_USB_PHY_EP0_IN,
                1u,
                engine->ep0DataVirt,
                engine->ep0DataPhys,
                1u,
                TB376FC_DWC3_TRBCTL_CONTROL_DATA);
        }

        case TB376FC_USB_REQ_GET_STATUS: {
            if (!dirIn || s->wLength < 2u) {
                return ep0StallAndRearm(engine);
            }
            uint16_t statusWord = 0u;
            if (recipient == 0u) {
                statusWord = 0x0001u;  // Self-powered
            } else if (recipient == 1u) {
                if (s->wIndex >= numIfs) {
                    return ep0StallAndRearm(engine);
                }
                statusWord = 0x0000u;
            } else if (recipient == 2u) {
                const uint8_t epAddr = static_cast<uint8_t>(s->wIndex & 0xffu);
                if ((epAddr & 0x7fu) == 0u) {
                    statusWord = 0u;
                } else {
                    uint32_t phyEp = 0u;
                    if (findBulkEpByUsbAddr(engine, epAddr, &phyEp) != TB376FC_USB_OK) {
                        return ep0StallAndRearm(engine);
                    }
                    const Tb376fcDwc3BulkEpState *ep = &engine->bulkEps[phyEp - TB376FC_USB_PHY_EP_MUX_OUT];
                    statusWord = ep->stalled ? 0x0001u : 0x0000u;
                }
            } else {
                return ep0StallAndRearm(engine);
            }
            engine->ep0DataVirt[0] = static_cast<uint8_t>(statusWord & 0xffu);
            engine->ep0DataVirt[1] = static_cast<uint8_t>((statusWord >> 8) & 0xffu);
            engine->ep0DataLen = 2u;
            engine->ep0State = TB376FC_EP0_DATA_IN;
            return ep0SubmitTrb(
                engine,
                TB376FC_USB_PHY_EP0_IN,
                1u,
                engine->ep0DataVirt,
                engine->ep0DataPhys,
                2u,
                TB376FC_DWC3_TRBCTL_CONTROL_DATA);
        }

        case TB376FC_USB_REQ_GET_INTERFACE: {
            if (!dirIn || recipient != 1u || s->wIndex >= numIfs || s->wLength == 0u) {
                return ep0StallAndRearm(engine);
            }
            engine->ep0DataVirt[0] = (s->wIndex == ncmDataIf) ? engine->ncmDataAlt : 0u;
            engine->ep0DataLen = 1u;
            engine->ep0State = TB376FC_EP0_DATA_IN;
            return ep0SubmitTrb(
                engine,
                TB376FC_USB_PHY_EP0_IN,
                1u,
                engine->ep0DataVirt,
                engine->ep0DataPhys,
                1u,
                TB376FC_DWC3_TRBCTL_CONTROL_DATA);
        }

        case TB376FC_USB_REQ_SET_INTERFACE: {
            if (dirIn || recipient != 1u || s->wIndex >= numIfs || s->wLength != 0u) {
                return ep0StallAndRearm(engine);
            }
            if (s->wIndex == ncmDataIf) {
                if (s->wValue > 1u) return ep0StallAndRearm(engine);
                engine->ncmDataAlt = static_cast<uint8_t>(s->wValue);
                resetNcmDataEps(engine, s->wValue == 1u);
                tb376fc_usb_ncm_on_alt_setting(engine->ncmDataAlt);
                if (s->wValue == 1u) {
                    engine->ncmIntNotifyPending |= 0x03u;
                    (void)ncmIntKickIfPending(engine);
                }
            } else if (s->wValue != 0u) {
                return ep0StallAndRearm(engine);
            }
            engine->ep0State = TB376FC_EP0_WAIT_STATUS2_IN;
            return TB376FC_USB_OK;
        }

        case TB376FC_USB_REQ_CLEAR_FEATURE:
        case TB376FC_USB_REQ_SET_FEATURE: {
            if (dirIn || s->wLength != 0u) {
                return ep0StallAndRearm(engine);
            }
            if (recipient == 2u && s->wValue == 0u) {
                uint32_t phyEp = 0u;
                if (findBulkEpByUsbAddr(engine, static_cast<uint8_t>(s->wIndex & 0xffu), &phyEp) != TB376FC_USB_OK) {
                    return ep0StallAndRearm(engine);
                }
                const bool setStall = (s->bRequest == TB376FC_USB_REQ_SET_FEATURE);
                const uint32_t cmd = setStall ? TB376FC_DWC3_DEPCMD_SETSTALL : TB376FC_DWC3_DEPCMD_CLEARSTALL;
                int rc = sendDepCmd(engine, phyEp, cmd, 0u, 0u, 0u, nullptr);
                if (rc != TB376FC_USB_OK) {
                    return rc;
                }
                engine->bulkEps[phyEp - TB376FC_USB_PHY_EP_MUX_OUT].stalled = setStall;
                engine->ep0State = TB376FC_EP0_WAIT_STATUS2_IN;
                return TB376FC_USB_OK;
            }
            return ep0StallAndRearm(engine);
        }

        default:
            return ep0StallAndRearm(engine);
    }
}

static int handleEp0Event(Tb376fcDwc3Engine *engine, uint32_t phyEp, uint32_t evtType, uint32_t evtStatus) {
    if (evtType == TB376FC_DWC3_DEPEVT_XFERCOMPLETE) {
        if (phyEp == TB376FC_USB_PHY_EP0_OUT) {
            engine->ep0OutActive = false;
            if (engine->ep0State == TB376FC_EP0_SETUP) {
                doDsb(&engine->ops);
                doCacheFlush(&engine->ops, &engine->ep0TrbsVirt[0], engine->ep0TrbsPhys, sizeof(Tb376fcDwc3Trb));
                doCacheFlush(&engine->ops, engine->ep0SetupVirt, engine->ep0SetupPhys, 8u);

                engine->lastSetup.bmRequestType = engine->ep0SetupVirt[0];
                engine->lastSetup.bRequest = engine->ep0SetupVirt[1];
                engine->lastSetup.wValue = readLe16(engine->ep0SetupVirt + 2);
                engine->lastSetup.wIndex = readLe16(engine->ep0SetupVirt + 4);
                engine->lastSetup.wLength = readLe16(engine->ep0SetupVirt + 6);
                engine->ep0SetupCount += 1u;
                return handleEp0Setup(engine);
            }
            if (engine->ep0State == TB376FC_EP0_DATA_OUT) {
                doDsb(&engine->ops);
                if (engine->ep0DataLen > 0u) {
                    doCacheFlush(&engine->ops, engine->ep0DataVirt, engine->ep0DataPhys, engine->ep0DataLen);
                }
                const Tb376fcUsbSetupPacket *ls = &engine->lastSetup;
                if ((ls->bmRequestType & 0x60u) == 0x20u &&
                    (ls->bmRequestType & 0x1fu) == 0x01u &&
                    (ls->wIndex & 0xffu) == ncmCtrlInterfaceNum(engine)) {
                    if (tb376fc_usb_ncm_handle_ep0(ls, engine->ep0DataVirt, engine->ep0DataLen, nullptr, 0u, nullptr) != 0) {
                        return ep0StallAndRearm(engine);
                    }
                    engine->ncmCtrlCount += 1u;
                }
                engine->ep0State = TB376FC_EP0_WAIT_STATUS3_IN;
                return TB376FC_USB_OK;
            }
            if (engine->ep0State == TB376FC_EP0_STATUS_OUT) {
                return ep0StartSetup(engine);
            }
        } else if (phyEp == TB376FC_USB_PHY_EP0_IN) {
            engine->ep0InActive = false;
            if (engine->ep0State == TB376FC_EP0_DATA_IN) {
                engine->ep0State = TB376FC_EP0_WAIT_STATUS3_OUT;
                return TB376FC_USB_OK;
            }
            if (engine->ep0State == TB376FC_EP0_STATUS_IN) {
                return ep0StartSetup(engine);
            }
        }
        return TB376FC_USB_OK;
    }

    if (evtType == TB376FC_DWC3_DEPEVT_XFERNOTREADY) {
        const uint32_t stage = evtStatus & 0x3u;
        if (stage == TB376FC_DWC3_DEPEVT_STATUS_CTRL_STATUS) {
            if (engine->ep0State == TB376FC_EP0_WAIT_STATUS2_IN && phyEp == TB376FC_USB_PHY_EP0_IN) {
                engine->ep0State = TB376FC_EP0_STATUS_IN;
                return ep0SubmitTrb(
                    engine,
                    TB376FC_USB_PHY_EP0_IN,
                    2u,
                    nullptr,
                    0ull,
                    0u,
                    TB376FC_DWC3_TRBCTL_CONTROL_STATUS2);
            }
            if (engine->ep0State == TB376FC_EP0_WAIT_STATUS3_OUT && phyEp == TB376FC_USB_PHY_EP0_OUT) {
                engine->ep0State = TB376FC_EP0_STATUS_OUT;
                return ep0SubmitTrb(
                    engine,
                    TB376FC_USB_PHY_EP0_OUT,
                    2u,
                    nullptr,
                    0ull,
                    0u,
                    TB376FC_DWC3_TRBCTL_CONTROL_STATUS3);
            }
            if (engine->ep0State == TB376FC_EP0_WAIT_STATUS3_IN && phyEp == TB376FC_USB_PHY_EP0_IN) {
                engine->ep0State = TB376FC_EP0_STATUS_IN;
                return ep0SubmitTrb(
                    engine,
                    TB376FC_USB_PHY_EP0_IN,
                    2u,
                    nullptr,
                    0ull,
                    0u,
                    TB376FC_DWC3_TRBCTL_CONTROL_STATUS3);
            }
        }
    }
    return TB376FC_USB_OK;
}

static int handleDeviceEvent(Tb376fcDwc3Engine *engine, uint32_t rawEvt) {
    // Non-endpoint device event: bits [7:1] must be 0, type in [11:8], info in [24:16].
    if (((rawEvt >> 1) & 0x7fu) != 0u) {
        return TB376FC_USB_OK;
    }
    const uint32_t devEvt = (rawEvt >> 8) & 0xfu;
    const uint32_t evtInfo = (rawEvt >> 16) & 0x1ffu;

    switch (devEvt) {
        case TB376FC_DWC3_DEVT_USBRST: {
            engine->usbResetCount += 1u;
            engine->deviceAddress = 0u;
            (void)disableBulkEndpoints(engine);
            uint32_t dcfg = 0u;
            int rc = readDwc3(&engine->ops, TB376FC_DWC3_DCFG, &dcfg);
            if (rc != TB376FC_USB_OK) {
                return rc;
            }
            dcfg &= ~TB376FC_DWC3_DCFG_DEVADDR_MASK;
            rc = writeDwc3(&engine->ops, TB376FC_DWC3_DCFG, dcfg);
            if (rc != TB376FC_USB_OK) {
                return rc;
            }
            doDsb(&engine->ops);
            if (!engine->ep0OutActive) {
                return ep0StartSetup(engine);
            }
            return TB376FC_USB_OK;
        }

        case TB376FC_DWC3_DEVT_CONNECTDONE: {
            engine->connectDoneCount += 1u;
            uint32_t dsts = 0u;
            int rc = readDwc3(&engine->ops, TB376FC_DWC3_DSTS, &dsts);
            if (rc != TB376FC_USB_OK) {
                return rc;
            }
            const uint32_t spd = dsts & TB376FC_DWC3_DSTS_CONNECTSPD_MASK;
            engine->speed = spd;
            engine->connected = true;
            uint16_t ep0Mps = 64u;
            uint16_t bulkMps = 512u;
            if (isSuperSpeed(spd)) {
                ep0Mps = 512u;
                bulkMps = 1024u;
            } else if (spd == TB376FC_DWC3_DSTS_FULLSPEED || spd == TB376FC_DWC3_DSTS_FULLSPEED_48) {
                ep0Mps = 64u;
                bulkMps = 64u;
            }
            engine->bulkMps = bulkMps;
            rc = ep0ConfigurePair(engine, ep0Mps, true);
            if (rc != TB376FC_USB_OK) {
                return rc;
            }
            if (!engine->ep0OutActive) {
                return ep0StartSetup(engine);
            }
            return TB376FC_USB_OK;
        }

        case TB376FC_DWC3_DEVT_DISCONN: {
            engine->disconnectCount += 1u;
            engine->connected = false;
            engine->deviceAddress = 0u;
            (void)disableBulkEndpoints(engine);
            return TB376FC_USB_OK;
        }

        case TB376FC_DWC3_DEVT_ULSTCNG:
            engine->linkState = evtInfo & 0xfu;
            return TB376FC_USB_OK;

        case TB376FC_DWC3_DEVT_ERRTICERR:
        case TB376FC_DWC3_DEVT_OVERFLOW:
            engine->errEventCount += 1u;
            return TB376FC_USB_OK;

        default:
            return TB376FC_USB_OK;
    }
}

static int haltController(Tb376fcDwc3Engine *engine) {
    uint32_t dctl = 0u;
    int rc = readDwc3(&engine->ops, TB376FC_DWC3_DCTL, &dctl);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    if ((dctl & TB376FC_DWC3_DCTL_RUN_STOP) != 0u) {
        rc = writeDwc3(&engine->ops, TB376FC_DWC3_DCTL, dctl & ~TB376FC_DWC3_DCTL_RUN_STOP);
        if (rc != TB376FC_USB_OK) {
            return rc;
        }
        doDsb(&engine->ops);
        const uint32_t maxLoops = (engine->cfg.cmdTimeoutLoops > 0u) ? engine->cfg.cmdTimeoutLoops : kDefaultCmdTimeoutLoops;
        for (uint32_t i = 0u; i < maxLoops; ++i) {
            uint32_t dsts = 0u;
            rc = readDwc3(&engine->ops, TB376FC_DWC3_DSTS, &dsts);
            if (rc != TB376FC_USB_OK) {
                return rc;
            }
            if ((dsts & TB376FC_DWC3_DSTS_DEVCTRLHLT) != 0u) {
                return TB376FC_USB_OK;
            }
            doUdelay(&engine->ops, 1u);
        }
        return TB376FC_USB_ERR_TIMEOUT;
    }
    return TB376FC_USB_OK;
}

static int initPeripheralRegisters(Tb376fcDwc3Engine *engine) {
    int rc = checkSmmuHealth(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    // 0. Issue device-only soft reset (DCTL.CSFTRST) and wake PHYs (clear SUSPHY, never PHYSOFTRST)
    //    so any stale bootloader/fastboot gadget state resets cleanly before re-arming EP0.
    {
        uint32_t dctlRst = 0u;
        rc = readDwc3(&engine->ops, TB376FC_DWC3_DCTL, &dctlRst);
        if (rc != TB376FC_USB_OK) {
            return rc;
        }
        dctlRst &= ~TB376FC_DWC3_DCTL_RUN_STOP;
        dctlRst |= TB376FC_DWC3_DCTL_CSFTRST;
        rc = writeDwc3(&engine->ops, TB376FC_DWC3_DCTL, dctlRst);
        if (rc != TB376FC_USB_OK) {
            return rc;
        }
        doDsb(&engine->ops);
        const uint32_t maxLoops = (engine->cfg.cmdTimeoutLoops > 0u) ? engine->cfg.cmdTimeoutLoops : kDefaultCmdTimeoutLoops;
        bool rstDone = false;
        for (uint32_t i = 0u; i < maxLoops; ++i) {
            uint32_t cur = 0u;
            rc = readDwc3(&engine->ops, TB376FC_DWC3_DCTL, &cur);
            if (rc != TB376FC_USB_OK) {
                return rc;
            }
            if ((cur & TB376FC_DWC3_DCTL_CSFTRST) == 0u) {
                rstDone = true;
                break;
            }
            doUdelay(&engine->ops, 10u);
        }
        if (!rstDone) {
            return TB376FC_USB_ERR_TIMEOUT;
        }
        uint32_t gusb2 = 0u, gusb3 = 0u;
        if (readDwc3(&engine->ops, TB376FC_DWC3_GUSB2PHYCFG0, &gusb2) == TB376FC_USB_OK) {
            const uint32_t next2 = gusb2 & ~(TB376FC_DWC3_GUSB2PHYCFG_SUSPHY | TB376FC_DWC3_GUSB2PHYCFG_PHYSOFTRST);
            if (next2 != gusb2) {
                (void)writeDwc3(&engine->ops, TB376FC_DWC3_GUSB2PHYCFG0, next2);
            }
        }
        if (readDwc3(&engine->ops, TB376FC_DWC3_GUSB3PIPECTL0, &gusb3) == TB376FC_USB_OK) {
            const uint32_t next3 = gusb3 & ~(TB376FC_DWC3_GUSB3PIPECTL_SUSPHY | TB376FC_DWC3_GUSB3PIPECTL_PHYSOFTRST);
            if (next3 != gusb3) {
                (void)writeDwc3(&engine->ops, TB376FC_DWC3_GUSB3PIPECTL0, next3);
            }
        }
        doDsb(&engine->ops);
    }

    // 1. Force Device mode in GCTL.PRTCAPDIR (never touch CORESOFTRESET).
    uint32_t gctl = 0u;
    rc = readDwc3(&engine->ops, TB376FC_DWC3_GCTL, &gctl);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    gctl &= ~(TB376FC_DWC3_GCTL_PRTCAPDIR_MASK | TB376FC_DWC3_GCTL_CORESOFTRESET);
    gctl |= (TB376FC_DWC3_GCTL_PRTCAP_DEVICE << TB376FC_DWC3_GCTL_PRTCAPDIR_SHIFT);
    rc = writeDwc3(&engine->ops, TB376FC_DWC3_GCTL, gctl);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    doDsb(&engine->ops);

    // 2. Program Event Buffer 0 (zero buffer, flush cache, write 64-bit PA + size).
    zeroBytes(engine->dma.evtVirt, engine->dma.evtBytes);
    doCacheFlush(&engine->ops, engine->dma.evtVirt, engine->dma.evtPhys, engine->dma.evtBytes);
    doDsb(&engine->ops);
    engine->evtReadOff = 0u;

    const uint32_t evtLo = static_cast<uint32_t>(engine->dma.evtPhys & 0xffffffffull);
    const uint32_t evtHi = static_cast<uint32_t>((engine->dma.evtPhys >> 32) & 0xffffffffull);
    const uint32_t evtSiz = (engine->dma.evtBytes & TB376FC_DWC3_GEVNTSIZ_SIZE_MASK) |
                            (engine->cfg.maskEventIrq ? TB376FC_DWC3_GEVNTSIZ_INTMASK : 0u);
    if ((rc = writeDwc3(&engine->ops, TB376FC_DWC3_GEVNTADRLO(0u), evtLo)) != TB376FC_USB_OK ||
        (rc = writeDwc3(&engine->ops, TB376FC_DWC3_GEVNTADRHI(0u), evtHi)) != TB376FC_USB_OK ||
        (rc = writeDwc3(&engine->ops, TB376FC_DWC3_GEVNTSIZ(0u), evtSiz)) != TB376FC_USB_OK) {
        return rc;
    }
    uint32_t staleCount = 0u;
    if (readDwc3(&engine->ops, TB376FC_DWC3_GEVNTCOUNT(0u), &staleCount) == TB376FC_USB_OK) {
        staleCount &= TB376FC_DWC3_GEVNTCOUNT_MASK;
        if (staleCount > 0u) {
            (void)writeDwc3(&engine->ops, TB376FC_DWC3_GEVNTCOUNT(0u), staleCount);
        }
    }
    doDsb(&engine->ops);

    // 3. Configure DCFG (speed, DEVADDR=0, NUMP=4) and enable device events.
    uint32_t dcfg = 0u;
    rc = readDwc3(&engine->ops, TB376FC_DWC3_DCFG, &dcfg);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    dcfg &= ~(TB376FC_DWC3_DCFG_SPEED_MASK | TB376FC_DWC3_DCFG_DEVADDR_MASK | TB376FC_DWC3_DCFG_NUMP_MASK);
    dcfg |= (engine->cfg.maxSpeed & TB376FC_DWC3_DCFG_SPEED_MASK) |
            (4u << TB376FC_DWC3_DCFG_NUMP_SHIFT);
    if ((rc = writeDwc3(&engine->ops, TB376FC_DWC3_DCFG, dcfg)) != TB376FC_USB_OK ||
        (rc = writeDwc3(&engine->ops, TB376FC_DWC3_DEVTEN, TB376FC_DWC3_DEVTEN_DEFAULT_MASK)) != TB376FC_USB_OK) {
        return rc;
    }
    doDsb(&engine->ops);

    // 4. Configure EP0 OUT/IN and arm initial SETUP TRB.
    const bool ssCap = (engine->cfg.maxSpeed == TB376FC_DWC3_DCFG_SUPERSPEED ||
                        engine->cfg.maxSpeed == TB376FC_DWC3_DCFG_SUPERSPEED_PLUS);
    engine->speed = engine->cfg.maxSpeed;
    engine->bulkMps = ssCap ? UINT16_C(1024) : UINT16_C(512);
    rc = ep0ConfigurePair(engine, ssCap ? UINT16_C(512) : UINT16_C(64), false);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    rc = ep0StartSetup(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    // 5. Assert DCTL.RUN_STOP to connect pull-up / accept host enumeration.
    uint32_t dctl = 0u;
    rc = readDwc3(&engine->ops, TB376FC_DWC3_DCTL, &dctl);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    dctl &= ~TB376FC_DWC3_DCTL_CSFTRST;
    dctl |= TB376FC_DWC3_DCTL_RUN_STOP;
    rc = writeDwc3(&engine->ops, TB376FC_DWC3_DCTL, dctl);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    doDsb(&engine->ops);
    engine->running = true;
    return TB376FC_USB_OK;
}

static int submitBulkInternal(
    Tb376fcDwc3Engine *engine,
    uint32_t phyEp,
    bool expectIn,
    uint8_t *bufVirt,
    uint64_t bufPhys,
    uint32_t bytes,
    uint32_t tag) {
    if (!engine || !bufVirt || bytes == 0u || bytes > TB376FC_DWC3_TRB_SIZE_MASK || !isValidBulkPhyEp(phyEp)) {
        return TB376FC_USB_ERR_ARG;
    }
    if (!isActiveBulkPhyEp(engine, phyEp)) {
        return TB376FC_USB_ERR_NOT_CONFIGURED;
    }
    if (engine->faulted) {
        return TB376FC_USB_ERR_SMMU_FAULT;
    }
    if (!engine->running) {
        return TB376FC_USB_ERR_STATE;
    }
    if (!engine->configured) {
        return TB376FC_USB_ERR_NOT_CONFIGURED;
    }
    if (!tb376fcDwc3ValidateDmaRange(bufPhys, bytes, 1ull)) {
        return TB376FC_USB_ERR_DMA_BOUNDS;
    }
    int rc = checkSmmuHealth(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    Tb376fcDwc3BulkEpState *ep = &engine->bulkEps[phyEp - TB376FC_USB_PHY_EP_MUX_OUT];
    if (ep->isIn != expectIn) {
        return TB376FC_USB_ERR_ARG;
    }
    if (!ep->enabled) {
        return TB376FC_USB_ERR_NOT_CONFIGURED;
    }
    if (ep->stalled) {
        return TB376FC_USB_ERR_EP_STALLED;
    }
    if (ep->queuedCount >= TB376FC_USB_BULK_RING_SLOTS) {
        return TB376FC_USB_ERR_BUSY;
    }

    const bool wasActive = ep->xferActive;
    const uint32_t slot = ep->queuedTail;
    ep->pending[slot].inUse = true;
    ep->pending[slot].bufVirt = bufVirt;
    ep->pending[slot].bufPhys = bufPhys;
    ep->pending[slot].requestedBytes = bytes;
    ep->pending[slot].tag = tag;
    ep->queuedTail = (slot + 1u) % TB376FC_USB_BULK_RING_SLOTS;
    ep->queuedCount += 1u;

    rc = bulkKickIfIdle(engine, phyEp);
    if (rc != TB376FC_USB_OK && !wasActive) {
        ep->pending[slot].inUse = false;
        ep->pending[slot].bufVirt = nullptr;
        ep->pending[slot].bufPhys = 0ull;
        ep->pending[slot].requestedBytes = 0u;
        ep->pending[slot].tag = 0u;
        ep->queuedTail = slot;
        ep->queuedCount -= 1u;
    }
    return rc;
}

}  // namespace

// ============================================================================
// Mode 2 Public API
// ============================================================================
extern "C" int tb376fcDwc3Start(
    Tb376fcDwc3Engine *engine,
    const Tb376fcDwc3Ops *ops,
    const Tb376fcDwc3DmaArena *dma,
    const Tb376fcDwc3Config *cfg) {
    if (!engine || !ops || !ops->read32 || !ops->write32 || !dma || !dma->evtVirt || !dma->ctrlVirt) {
        return TB376FC_USB_ERR_ARG;
    }

    // Validate 36-bit physical DMA bounds and alignment before any hardware access.
    if (dma->evtBytes < TB376FC_USB_EVT_BUF_DEFAULT_BYTES ||
        dma->evtBytes > 0xfffcu ||
        (dma->evtBytes & 3u) != 0u ||
        !tb376fcDwc3ValidateDmaRange(dma->evtPhys, dma->evtBytes, 64ull)) {
        return TB376FC_USB_ERR_DMA_BOUNDS;
    }
    if (dma->ctrlBytes < TB376FC_USB_DMA_PAGE_BYTES ||
        !tb376fcDwc3ValidateDmaRange(dma->ctrlPhys, dma->ctrlBytes, 64ull)) {
        return TB376FC_USB_ERR_DMA_BOUNDS;
    }

    zeroBytes(engine, sizeof(*engine));
    engine->ops = *ops;
    engine->dma = *dma;
    if (cfg) {
        engine->cfg = *cfg;
    } else {
        tb376fcDwc3DefaultConfig(&engine->cfg);
    }
    engine->smmuSlot = -1;
    engine->smmuBank = -1;

    // 1. Run Mode 1 strictly read-only hardware probe first.
    int rc = tb376fcDwc3Probe(ops, &engine->probe);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    if (!engine->probe.smmu.planValid) {
        return TB376FC_USB_ERR_SMMU_NO_SLOT;
    }
    if (!engine->probe.activeTakeoverReady) {
        return TB376FC_USB_ERR_STATE;
    }

    // 2. Partition control DMA page into EP0 TRBs/buffers and 4 Bulk TRB rings.
    zeroBytes(dma->ctrlVirt, TB376FC_USB_DMA_PAGE_BYTES);
    engine->ep0TrbsVirt = reinterpret_cast<Tb376fcDwc3Trb *>(dma->ctrlVirt + kEp0TrbOffset);
    engine->ep0TrbsPhys = dma->ctrlPhys + kEp0TrbOffset;
    engine->ep0SetupVirt = dma->ctrlVirt + kEp0SetupOffset;
    engine->ep0SetupPhys = dma->ctrlPhys + kEp0SetupOffset;
    engine->ep0DataVirt = dma->ctrlVirt + kEp0DataOffset;
    engine->ep0DataPhys = dma->ctrlPhys + kEp0DataOffset;
    engine->ncmIntTrbVirt = reinterpret_cast<Tb376fcDwc3Trb *>(dma->ctrlVirt + 0x280u);
    engine->ncmIntTrbPhys = dma->ctrlPhys + 0x280u;
    engine->ncmIntBufVirt = dma->ctrlVirt + 0x2c0u;
    engine->ncmIntBufPhys = dma->ctrlPhys + 0x2c0u;

    static const uint8_t kBulkUsbAddrs[4] = { 0x01u, 0x81u, 0x02u, 0x82u };
    static const bool kBulkIsIn[4] = { false, true, false, true };
    static const uint8_t kBulkFifos[4] = { 0u, 1u, 0u, 2u };
    const uint32_t bulkCount = activeBulkEpCount(engine);
    for (uint32_t i = 0u; i < bulkCount; ++i) {
        const uint32_t ringOff = kBulkRingBaseOffset + i * kBulkRingStride;
        Tb376fcDwc3BulkEpState *ep = &engine->bulkEps[i];
        ep->usbEpAddr = kBulkUsbAddrs[i];
        ep->isIn = kBulkIsIn[i];
        ep->fifoNum = kBulkFifos[i];
        ep->trbRingVirt = reinterpret_cast<Tb376fcDwc3Trb *>(dma->ctrlVirt + ringOff);
        ep->trbRingPhys = dma->ctrlPhys + ringOff;
    }

    // 3. Verify or program APPS_SMMU SID 0x40 S1-bypass.
    rc = programSmmuBypass(engine, &engine->probe.smmu);
    if (rc != TB376FC_USB_OK) {
        tb376fcDwc3QuiesceOnFault(engine);
        return rc;
    }

    // 4. Cleanly halt any prior bootloader gadget state and bring up peripheral engine.
    rc = haltController(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    rc = initPeripheralRegisters(engine);
    if (rc != TB376FC_USB_OK) {
        if (rc == TB376FC_USB_ERR_SMMU_FAULT) {
            tb376fcDwc3QuiesceOnFault(engine);
        }
        return rc;
    }

    engine->initialized = true;
    return TB376FC_USB_OK;
}

extern "C" int tb376fcDwc3PollEvents(Tb376fcDwc3Engine *engine, uint32_t *outProcessed) {
    if (outProcessed) {
        *outProcessed = 0u;
    }
    if (!engine) {
        return TB376FC_USB_ERR_ARG;
    }
    if (engine->faulted) {
        return TB376FC_USB_ERR_SMMU_FAULT;
    }
    if (!engine->initialized || !engine->running) {
        return TB376FC_USB_ERR_STATE;
    }

    int rc = checkSmmuHealth(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    uint32_t count = 0u;
    rc = readDwc3(&engine->ops, TB376FC_DWC3_GEVNTCOUNT(0u), &count);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    count &= TB376FC_DWC3_GEVNTCOUNT_MASK;
    if (count == 0u) {
        return TB376FC_USB_OK;
    }
    if (count > engine->dma.evtBytes) {
        count = engine->dma.evtBytes & ~UINT32_C(3);
    }

    doDsb(&engine->ops);
    doCacheFlush(&engine->ops, engine->dma.evtVirt, engine->dma.evtPhys, engine->dma.evtBytes);

    uint32_t processed = 0u;
    for (uint32_t bytesDone = 0u; bytesDone < count; bytesDone += 4u) {
        rc = checkSmmuHealth(engine);
        if (rc != TB376FC_USB_OK) {
            if (outProcessed) {
                *outProcessed = processed;
            }
            return rc;
        }

        const uint32_t rawEvt = readLe32(engine->dma.evtVirt + engine->evtReadOff);
        engine->evtReadOff = (engine->evtReadOff + 4u) % engine->dma.evtBytes;
        rc = writeDwc3(&engine->ops, TB376FC_DWC3_GEVNTCOUNT(0u), 4u);
        if (rc != TB376FC_USB_OK) {
            if (outProcessed) {
                *outProcessed = processed;
            }
            return rc;
        }
        doDsb(&engine->ops);

        if ((rawEvt & TB376FC_DWC3_EVENT_DEVT_BIT) != 0u) {
            rc = handleDeviceEvent(engine, rawEvt);
        } else {
            const uint32_t phyEp = (rawEvt >> 1) & 0x1fu;
            const uint32_t evtType = (rawEvt >> 6) & 0xfu;
            const uint32_t evtStatus = (rawEvt >> 12) & 0xfu;
            if (phyEp <= TB376FC_USB_PHY_EP0_IN) {
                rc = handleEp0Event(engine, phyEp, evtType, evtStatus);
            } else if (isActiveBulkPhyEp(engine, phyEp)) {
                rc = handleBulkEvent(engine, phyEp, evtType);
            } else if (phyEp == TB376FC_USB_PHY_EP_NCM_INT_IN) {
                if (evtType == TB376FC_DWC3_DEPEVT_XFERCOMPLETE || evtType == TB376FC_DWC3_DEPEVT_XFERINPROGRESS) {
                    engine->ncmIntActive = false;
                    engine->ncmIntSentCount += 1u;
                    rc = ncmIntKickIfPending(engine);
                } else {
                    rc = TB376FC_USB_OK;
                }
            } else {
                rc = TB376FC_USB_OK;
            }
        }

        processed += 1u;
        engine->eventsProcessed += 1u;
        if (rc != TB376FC_USB_OK) {
            if (outProcessed) {
                *outProcessed = processed;
            }
            return rc;
        }
    }

    if (outProcessed) {
        *outProcessed = processed;
    }
    return TB376FC_USB_OK;
}

extern "C" int tb376fcDwc3SubmitBulkOut(
    Tb376fcDwc3Engine *engine,
    uint32_t phyEp,
    uint8_t *bufVirt,
    uint64_t bufPhys,
    uint32_t bytes,
    uint32_t tag) {
    return submitBulkInternal(engine, phyEp, false, bufVirt, bufPhys, bytes, tag);
}

extern "C" int tb376fcDwc3SubmitBulkIn(
    Tb376fcDwc3Engine *engine,
    uint32_t phyEp,
    const uint8_t *bufVirt,
    uint64_t bufPhys,
    uint32_t bytes,
    uint32_t tag) {
    return submitBulkInternal(engine, phyEp, true, const_cast<uint8_t *>(bufVirt), bufPhys, bytes, tag);
}

extern "C" void tb376fcDwc3SetBulkCallback(
    Tb376fcDwc3Engine *engine,
    Tb376fcDwc3BulkCompleteFn cb,
    void *cbCtx) {
    if (!engine) {
        return;
    }
    engine->bulkCompleteCb = cb;
    engine->bulkCompleteCtx = cbCtx;
}

extern "C" int tb376fcDwc3Disconnect(Tb376fcDwc3Engine *engine) {
    if (!engine) {
        return TB376FC_USB_ERR_ARG;
    }
    if (!engine->initialized) {
        return TB376FC_USB_ERR_STATE;
    }
    if (engine->faulted) {
        return TB376FC_USB_ERR_SMMU_FAULT;
    }

    (void)disableBulkEndpoints(engine);
    int rc = haltController(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    (void)writeDwc3(&engine->ops, TB376FC_DWC3_DEVTEN, 0u);
    (void)writeDwc3(&engine->ops, TB376FC_DWC3_DALEPENA, 0u);
    doDsb(&engine->ops);

    engine->running = false;
    engine->connected = false;
    engine->configured = false;
    engine->deviceAddress = 0u;
    engine->ep0OutActive = false;
    engine->ep0InActive = false;
    return TB376FC_USB_OK;
}

extern "C" int tb376fcDwc3SoftReset(Tb376fcDwc3Engine *engine) {
    if (!engine) {
        return TB376FC_USB_ERR_ARG;
    }
    if (!engine->initialized) {
        return TB376FC_USB_ERR_STATE;
    }
    int rc = checkSmmuHealth(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    (void)disableBulkEndpoints(engine);
    rc = haltController(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    // Device-only core soft reset (DCTL.CSFTRST); never touch GCTL.CORESOFTRESET or PHY resets.
    uint32_t dctl = 0u;
    rc = readDwc3(&engine->ops, TB376FC_DWC3_DCTL, &dctl);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    rc = writeDwc3(&engine->ops, TB376FC_DWC3_DCTL, (dctl & ~TB376FC_DWC3_DCTL_RUN_STOP) | TB376FC_DWC3_DCTL_CSFTRST);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }
    doDsb(&engine->ops);

    const uint32_t maxLoops = (engine->cfg.cmdTimeoutLoops > 0u) ? engine->cfg.cmdTimeoutLoops : kDefaultCmdTimeoutLoops;
    bool cleared = false;
    for (uint32_t i = 0u; i < maxLoops; ++i) {
        rc = readDwc3(&engine->ops, TB376FC_DWC3_DCTL, &dctl);
        if (rc != TB376FC_USB_OK) {
            return rc;
        }
        if ((dctl & TB376FC_DWC3_DCTL_CSFTRST) == 0u) {
            cleared = true;
            break;
        }
        doUdelay(&engine->ops, 1u);
    }
    if (!cleared) {
        return TB376FC_USB_ERR_TIMEOUT;
    }

    engine->connected = false;
    engine->configured = false;
    engine->deviceAddress = 0u;
    engine->configValue = 0u;
    engine->configGeneration += 1u;
    engine->ep0OutActive = false;
    engine->ep0InActive = false;
    return initPeripheralRegisters(engine);
}

// ============================================================================
// Tier-2A: DWC3 VBUS-Loss PHY Suspend & Replug Resume Core
// ============================================================================
namespace {

static int dwc3VbusSuspendEngine(Tb376fcDwc3Engine *engine, Tb376fcUsbVbusRegSnap *outSnap) {
    if (!engine) {
        return TB376FC_USB_ERR_ARG;
    }
    if (!engine->initialized || !engine->running) {
        return TB376FC_USB_ERR_STATE;
    }
    if (engine->faulted) {
        return TB376FC_USB_ERR_SMMU_FAULT;
    }
    int rc = checkSmmuHealth(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    // 1. Cleanly terminate active bulk + NCM INT transfers and notify NCM alt=0.
    (void)disableBulkEndpoints(engine);

    // 2. End any in-flight EP0 IN or non-SETUP EP0 OUT transfer while PHYs are still awake.
    if (engine->ep0InActive && !engine->faulted) {
        const uint32_t cmd = TB376FC_DWC3_DEPCMD_ENDTRANSFER |
                             TB376FC_DWC3_DEPCMD_HIPRI_FORCERM |
                             (static_cast<uint32_t>(engine->ep0InRscIdx) << TB376FC_DWC3_DEPCMD_PARAM_SHIFT);
        (void)sendDepCmd(engine, TB376FC_USB_PHY_EP0_IN, cmd, 0u, 0u, 0u, nullptr);
        engine->ep0InActive = false;
    }
    if (engine->ep0OutActive && engine->ep0State != TB376FC_EP0_SETUP && !engine->faulted) {
        const uint32_t cmd = TB376FC_DWC3_DEPCMD_ENDTRANSFER |
                             TB376FC_DWC3_DEPCMD_HIPRI_FORCERM |
                             (static_cast<uint32_t>(engine->ep0OutRscIdx) << TB376FC_DWC3_DEPCMD_PARAM_SHIFT);
        (void)sendDepCmd(engine, TB376FC_USB_PHY_EP0_OUT, cmd, 0u, 0u, 0u, nullptr);
        engine->ep0OutActive = false;
    }

    // 3. Cleanly drop DCTL.RUN_STOP and wait for DSTS.DEVCTRLHLT == 1.
    rc = haltController(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    // 4. Mask device events, disable endpoints, drain stale GEVNTCOUNT(0).
    (void)writeDwc3(&engine->ops, TB376FC_DWC3_DEVTEN, 0u);
    (void)writeDwc3(&engine->ops, TB376FC_DWC3_DALEPENA, 0u);
    uint32_t staleEvt = 0u;
    if (readDwc3(&engine->ops, TB376FC_DWC3_GEVNTCOUNT(0u), &staleEvt) == TB376FC_USB_OK) {
        staleEvt &= TB376FC_DWC3_GEVNTCOUNT_MASK;
        if (staleEvt > 0u) {
            (void)writeDwc3(&engine->ops, TB376FC_DWC3_GEVNTCOUNT(0u), staleEvt);
        }
    }
    doDsb(&engine->ops);

    engine->connected = false;
    engine->configured = false;
    engine->deviceAddress = 0u;
    engine->configValue = 0u;
    engine->configGeneration += 1u;
    engine->ep0OutActive = false;
    engine->ep0InActive = false;
    engine->ep0State = TB376FC_EP0_SETUP;

    // 5. Clear QSCRATCH VBUS bits (keeping SW_SESSVLD_SEL) & set USB2/USB3 SUSPHY.
    //    NEVER touches GCC_USB30_PRIM_BCR, GCC_QUSB2PHY_PRIM_BCR, or shared ldob2/ldob4!
    const Tb376fcUsbVbusRegOps regOps = {
        engine->ops.ctx,
        engine->ops.read32,
        engine->ops.write32,
        engine->ops.dsb,
        engine->ops.udelay,
    };
    if (tb376fc_usb_vbus_hw_enter_phy_suspend(&regOps, outSnap) != 0) {
        return TB376FC_USB_ERR_MMIO;
    }
    return TB376FC_USB_OK;
}

static int dwc3VbusResumeEngine(Tb376fcDwc3Engine *engine, Tb376fcUsbVbusRegSnap *outSnap) {
    if (!engine) {
        return TB376FC_USB_ERR_ARG;
    }
    if (!engine->initialized) {
        return TB376FC_USB_ERR_STATE;
    }
    if (engine->faulted) {
        return TB376FC_USB_ERR_SMMU_FAULT;
    }
    int rc = checkSmmuHealth(engine);
    if (rc != TB376FC_USB_OK) {
        return rc;
    }

    // 1. Clear USB2/USB3 SUSPHY (1 ms settle) & apply clean 20 ms QSCRATCH VBUS edge.
    const Tb376fcUsbVbusRegOps regOps = {
        engine->ops.ctx,
        engine->ops.read32,
        engine->ops.write32,
        engine->ops.dsb,
        engine->ops.udelay,
    };
    if (tb376fc_usb_vbus_hw_exit_phy_suspend_and_edge(&regOps, outSnap) != 0) {
        return TB376FC_USB_ERR_MMIO;
    }

    // 2. Reset endpoint software state cleanly before DCTL.CSFTRST + DCTL.RUN_STOP re-arm.
    engine->connected = false;
    engine->configured = false;
    engine->deviceAddress = 0u;
    engine->configValue = 0u;
    engine->configGeneration += 1u;
    engine->ep0OutActive = false;
    engine->ep0InActive = false;
    engine->ep0State = TB376FC_EP0_SETUP;
    engine->ncmDataAlt = 0u;
    engine->ncmIntEnabled = false;
    engine->ncmIntActive = false;
    engine->ncmIntNotifyPending = 0u;
    for (uint32_t i = 0u; i < 4u; ++i) {
        Tb376fcDwc3BulkEpState *ep = &engine->bulkEps[i];
        ep->enabled = false;
        ep->stalled = false;
        ep->xferActive = false;
        ep->queuedHead = 0u;
        ep->queuedTail = 0u;
        ep->queuedCount = 0u;
        ep->enqueueIdx = 0u;
        ep->activeSlot = 0u;
        zeroBytes(ep->pending, sizeof(ep->pending));
    }

    // 3. Re-initialize DWC3 peripheral registers & assert DCTL.RUN_STOP for < 2 s re-enum.
    rc = initPeripheralRegisters(engine);
    if (rc == TB376FC_USB_ERR_SMMU_FAULT) {
        tb376fcDwc3QuiesceOnFault(engine);
    }
    return rc;
}

}  // namespace

#if defined(TB376FC_USB_HOST_TEST) && TB376FC_USB_HOST_TEST
extern "C" int tb376fcDwc3HostTestVbusSuspend(
    Tb376fcDwc3Engine *engine,
    Tb376fcUsbVbusRegSnap *outSnap) {
    return dwc3VbusSuspendEngine(engine, outSnap);
}

extern "C" int tb376fcDwc3HostTestVbusResume(
    Tb376fcDwc3Engine *engine,
    Tb376fcUsbVbusRegSnap *outSnap) {
    return dwc3VbusResumeEngine(engine, outSnap);
}
#endif

// ============================================================================
// XNU arm64e Kernel Integration (Boot-Arg Gated, Off By Default)
// ============================================================================
#if !defined(TB376FC_USB_HOST_TEST) || !TB376FC_USB_HOST_TEST

namespace {

struct UsbMappedWindow {
    uint64_t physBase;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t virt;
};

struct XnuUsbCtx {
    UsbMappedWindow gcc;
    UsbMappedWindow smmu;
    UsbMappedWindow dwc3;
    UsbMappedWindow qscratch;
    bool allowWrites;
    int32_t targetSmmuSlot;
    int32_t targetSmmuBank;
    uint64_t smmuPageSize;
    uint32_t smmuGlobalPages;
};

static XnuUsbCtx gUsbCtx;
static bool gUsbMapped = false;
static Tb376fcDwc3ProbeResult gUsbLastProbe;
static Tb376fcDwc3Engine gUsbEngine;
static IOBufferMemoryDescriptor *gUsbEvtDesc = nullptr;
static IOBufferMemoryDescriptor *gUsbCtrlDesc = nullptr;

static bool mapUsbWindow(uint64_t physBase, uint64_t bytes, UsbMappedWindow *out) {
    out->physBase = physBase;
    out->bytes = bytes;
    out->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(physBase),
        static_cast<IOPhysicalLength>(bytes));
    if (!out->mem) {
        return false;
    }
    out->map = out->mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    if (!out->map) {
        OSSafeReleaseNULL(out->mem);
        return false;
    }
    out->virt = static_cast<uintptr_t>(out->map->getVirtualAddress());
    if (!out->virt || out->map->getLength() < bytes) {
        OSSafeReleaseNULL(out->map);
        OSSafeReleaseNULL(out->mem);
        out->virt = 0u;
        return false;
    }
    return true;
}

static void unmapUsbWindow(UsbMappedWindow *w) {
    w->virt = 0u;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

static bool ensureUsbMapped(XnuUsbCtx *ctx) {
    if (gUsbMapped) {
        return true;
    }
    if (!mapUsbWindow(TB376FC_USB_GCC_BASE, TB376FC_USB_GCC_WINDOW, &ctx->gcc) ||
        !mapUsbWindow(TB376FC_USB_APPS_SMMU_BASE, TB376FC_USB_APPS_SMMU_WINDOW, &ctx->smmu) ||
        !mapUsbWindow(TB376FC_USB_DWC3_BASE, TB376FC_USB_DWC3_WINDOW, &ctx->dwc3) ||
        !mapUsbWindow(TB376FC_USB_QSCRATCH_PAGE_BASE, TB376FC_USB_QSCRATCH_PAGE_WINDOW, &ctx->qscratch)) {
        unmapUsbWindow(&ctx->qscratch);
        unmapUsbWindow(&ctx->dwc3);
        unmapUsbWindow(&ctx->smmu);
        unmapUsbWindow(&ctx->gcc);
        return false;
    }
    ctx->targetSmmuSlot = -1;
    ctx->targetSmmuBank = -1;
    gUsbMapped = true;
    return true;
}

static bool resolveUsbAddr(const XnuUsbCtx *ctx, uint64_t pa, uintptr_t *outVa) {
    const UsbMappedWindow *wins[4] = { &ctx->gcc, &ctx->smmu, &ctx->dwc3, &ctx->qscratch };
    for (unsigned i = 0u; i < 4u; ++i) {
        const UsbMappedWindow *w = wins[i];
        if (!w->virt || pa < w->physBase) {
            continue;
        }
        const uint64_t off = pa - w->physBase;
        if (off <= w->bytes - 4ull && (off & 3ull) == 0ull) {
            *outVa = w->virt + static_cast<uintptr_t>(off);
            return true;
        }
    }
    return false;
}

static bool isPermittedUsbWrite(const XnuUsbCtx *ctx, uint64_t pa, uint32_t val) {
    if (!ctx || !ctx->allowWrites || overlapsDispRdump(pa, 4ull) ||
        tb376fc_usb_vbus_is_forbidden_write_pa(pa)) {
        return false;
    }
    // DWC3 peripheral registers only (never allow CORESOFTRESET or PHY soft resets).
    if (pa >= TB376FC_USB_DWC3_BASE && pa <= TB376FC_USB_DWC3_BASE + TB376FC_USB_DWC3_WINDOW - 4ull) {
        const uint32_t off = static_cast<uint32_t>(pa - TB376FC_USB_DWC3_BASE);
        if (off == TB376FC_DWC3_GCTL) {
            return (val & TB376FC_DWC3_GCTL_CORESOFTRESET) == 0u;
        }
        if (off == TB376FC_DWC3_GUSB2PHYCFG0) {
            return (val & TB376FC_DWC3_GUSB2PHYCFG_PHYSOFTRST) == 0u;
        }
        if (off == TB376FC_DWC3_GUSB3PIPECTL0) {
            return (val & TB376FC_DWC3_GUSB3PIPECTL_PHYSOFTRST) == 0u;
        }
        if (off == TB376FC_DWC3_GEVNTADRLO(0u) ||
            off == TB376FC_DWC3_GEVNTADRHI(0u) ||
            off == TB376FC_DWC3_GEVNTSIZ(0u) ||
            off == TB376FC_DWC3_GEVNTCOUNT(0u) ||
            off == TB376FC_DWC3_DCFG ||
            off == TB376FC_DWC3_DCTL ||
            off == TB376FC_DWC3_DEVTEN ||
            off == TB376FC_DWC3_DALEPENA) {
            return true;
        }
        if (off >= TB376FC_DWC3_DEPCMDPAR2(0u) &&
            off <= TB376FC_DWC3_DEPCMD(TB376FC_USB_NUM_ACTIVE_PHY_EPS - 1u)) {
            return true;
        }
        return false;
    }
    // QSCRATCH VBUS session valid override registers (verified from stock SM8735 dwc3-msm.ko).
    // Always enforce SW_SESSVLD_SEL (bit 28) kept set on HS_PHY_CTRL.
    if (pa == TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_HS_PHY_CTRL) {
        return (val & TB376FC_QSCRATCH_HS_SW_SESSVLD_SEL) != 0u;
    }
    if (pa == TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_SS_PHY_CTRL) {
        return true;
    }
    // APPS SMMU target SID 0x40 slot/bank only.
    if (ctx->targetSmmuSlot >= 0 && ctx->targetSmmuBank >= 0 && ctx->smmuPageSize >= 4096ull &&
        pa >= TB376FC_USB_APPS_SMMU_BASE && pa <= TB376FC_USB_APPS_SMMU_BASE + TB376FC_USB_APPS_SMMU_WINDOW - 4ull) {
        const uint64_t off = pa - TB376FC_USB_APPS_SMMU_BASE;
        const uint64_t slot = static_cast<uint64_t>(ctx->targetSmmuSlot);
        const uint64_t bank = static_cast<uint64_t>(ctx->targetSmmuBank);
        const uint64_t gr1 = ctx->smmuPageSize;
        const uint64_t cb = (static_cast<uint64_t>(ctx->smmuGlobalPages) + bank) * ctx->smmuPageSize;
        return off == TB376FC_USB_SMMU_GR0_SMR_BASE + 4ull * slot ||
               off == TB376FC_USB_SMMU_GR0_S2CR_BASE + 4ull * slot ||
               off == gr1 + 4ull * bank ||
               off == gr1 + TB376FC_USB_SMMU_GR1_CBA2R_OFF + 4ull * bank ||
               off == cb + TB376FC_USB_SMMU_CB_SCTLR_OFF;
    }
    return false;
}

static int xnuUsbRead32(void *rawCtx, uint64_t pa, uint32_t *outVal) {
    const XnuUsbCtx *ctx = static_cast<const XnuUsbCtx *>(rawCtx);
    uintptr_t va = 0u;
    if (!ctx || !outVal || !resolveUsbAddr(ctx, pa, &va)) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile uint32_t *>(va);
    return 0;
}

static int xnuUsbWrite32(void *rawCtx, uint64_t pa, uint32_t val) {
    const XnuUsbCtx *ctx = static_cast<const XnuUsbCtx *>(rawCtx);
    uintptr_t va = 0u;
    if (!ctx || !isPermittedUsbWrite(ctx, pa, val) || !resolveUsbAddr(ctx, pa, &va)) {
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(va) = val;
    return 0;
}

static void xnuUsbDsb(void *rawCtx) {
    (void)rawCtx;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

static void xnuUsbUdelay(void *rawCtx, uint32_t usec) {
    (void)rawCtx;
    IODelay(usec);
}

static void xnuUsbCacheCleanInvalidate(void *rawCtx, void *va, uint64_t pa, size_t bytes) {
    (void)rawCtx;
    (void)pa;
    if (!va || !bytes) {
        return;
    }
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ctr = 0u;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
    if (line < 4u || line > 4096u) {
        line = 64u;
    }
    uintptr_t addr = reinterpret_cast<uintptr_t>(va) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + bytes;
    __asm__ volatile("dsb sy" ::: "memory");
    for (; addr < end; addr += line) {
        __asm__ volatile("dc civac, %0" :: "r"(addr) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

static void makeXnuUsbOps(Tb376fcDwc3Ops *ops, bool withWriter) {
    zeroBytes(ops, sizeof(*ops));
    ops->ctx = &gUsbCtx;
    ops->read32 = xnuUsbRead32;
    ops->write32 = withWriter ? xnuUsbWrite32 : nullptr;
    ops->dsb = xnuUsbDsb;
    ops->udelay = xnuUsbUdelay;
    ops->cacheCleanInvalidate = xnuUsbCacheCleanInvalidate;
}

static bool allocUsbDmaPage(
    size_t bytes,
    IOBufferMemoryDescriptor **outDesc,
    uint8_t **outVirt,
    uint64_t *outPhys) {
    const IOOptionBits opts =
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryMapperNone) |
        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, bytes, TB376FC_USB_DMA_PAGE_MASK);
    if (!desc) {
        return false;
    }
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        return false;
    }
    IOByteCount segLen = 0u;
    const addr64_t phys = desc->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
    uint8_t *virt = static_cast<uint8_t *>(desc->getBytesNoCopy());
    if (!virt || segLen < bytes ||
        !tb376fcDwc3ValidateDmaRange(static_cast<uint64_t>(phys), bytes, 64ull)) {
        (void)desc->complete();
        desc->release();
        return false;
    }
    *outDesc = desc;
    *outVirt = virt;
    *outPhys = static_cast<uint64_t>(phys);
    return true;
}

static void releaseUsbDma(void) {
    if (gUsbEvtDesc) {
        (void)gUsbEvtDesc->complete();
        OSSafeReleaseNULL(gUsbEvtDesc);
    }
    if (gUsbCtrlDesc) {
        (void)gUsbCtrlDesc->complete();
        OSSafeReleaseNULL(gUsbCtrlDesc);
    }
}

static void syncProbeTelemetry(const Tb376fcDwc3ProbeResult &p) {
    tb376fc_usb_probe_status = p.status;
    tb376fc_usb_gsnpsid = p.core.gsnpsid;
    tb376fc_usb_gctl = p.core.gctl;
    tb376fc_usb_dsts = p.core.dsts;
    tb376fc_usb_qscratch_gcfg = p.qscratch.generalCfg;
}

static void syncEngineTelemetry(const Tb376fcDwc3Engine &e) {
    tb376fc_usb_connected = e.connected ? 1u : 0u;
    tb376fc_usb_configured = e.configured ? 1u : 0u;
    tb376fc_usb_speed = e.speed;
    tb376fc_usb_smmu_faults = e.smmuFaultCount;
}

static void logUsbProbe(const Tb376fcDwc3ProbeResult &p) {
    IOLog("[tb376fc-usb] probe status=%d clk=%u snpsid=0x%08x gctl=0x%08x gsts=0x%08x dsts=0x%08x qs=0x%08x\n",
          p.status,
          p.gcc.clocksReady ? 1u : 0u,
          static_cast<unsigned>(p.core.gsnpsid),
          static_cast<unsigned>(p.core.gctl),
          static_cast<unsigned>(p.core.gsts),
          static_cast<unsigned>(p.core.dsts),
          static_cast<unsigned>(p.qscratch.generalCfg));
    IOLog("[tb376fc-usb] probe2 eps=%u/%u evt=%u smmu=(slot=%d bank=%d byp=%u plan=%u sgfsr=0x%x) ready=%u\n",
          static_cast<unsigned>(p.core.numEps),
          static_cast<unsigned>(p.core.numInEps),
          static_cast<unsigned>(p.core.numEvtBufs),
          static_cast<int>(p.smmu.targetSmrSlot),
          static_cast<int>(p.smmu.targetBank),
          p.smmu.alreadyBypass ? 1u : 0u,
          p.smmu.planValid ? 1u : 0u,
          static_cast<unsigned>(p.smmu.sgfsr),
          p.activeTakeoverReady ? 1u : 0u);
}

}  // namespace

extern "C" int tb376fc_dwc3_usb_probe(void) {
    uint32_t enable = 0u;
    if (!PE_parse_boot_argn("tb376fc-usb-probe", &enable, sizeof(enable)) || enable != 1u) {
        return TB376FC_USB_ERR_DISABLED;
    }
    tb376fc_usb_mode = 1u;
    if (!ensureUsbMapped(&gUsbCtx)) {
        tb376fc_usb_probe_status = TB376FC_USB_ERR_MMIO;
        IOLog("[tb376fc-usb] ERROR: failed to map USB MMIO windows\n");
        return TB376FC_USB_ERR_MMIO;
    }
    gUsbCtx.allowWrites = false;
    Tb376fcDwc3Ops roOps;
    makeXnuUsbOps(&roOps, false);
    const int rc = tb376fcDwc3Probe(&roOps, &gUsbLastProbe);
    syncProbeTelemetry(gUsbLastProbe);
    logUsbProbe(gUsbLastProbe);
    return rc;
}


#include "Tb376fcUsbDebugLog.h"
#include "Tb376fcUsbNcm.h"

extern "C" {
extern volatile uint32_t tb376fc_p3_usb_bind_ready;
}

static Tb376fcUsbBulkRouter gUsbBulkRouter;

extern "C" Tb376fcDwc3Engine *tb376fc_dwc3_get_engine(void) {
    return gUsbEngine.initialized ? &gUsbEngine : nullptr;
}

static volatile uint32_t gUsbPollThreadRunning = 0u;
static volatile uint32_t gUsbPollThreadAlive = 0u;
static volatile uint32_t gUsbVbusSuspendedFlag = 0u;
static volatile uint32_t gUsbHostOwned = 0u;
static Tb376fcUsbVbusFsm gUsbVbusFsm;

extern "C" uint32_t tb376fc_usb_is_suspended(void) {
    return __atomic_load_n(&gUsbVbusSuspendedFlag, __ATOMIC_ACQUIRE) ? 1u : 0u;
}
static IOLock *gUsbEngineLock = nullptr;
static IOLock *gUsbPollSleepLock = nullptr;
static volatile uint32_t gUsbPollWakePending = 0u;
static uint32_t gUsbPollWakeToken = 0u;

extern "C" {
extern volatile uint32_t tb376fc_usb_reboot_req;
extern int (*PE_halt_restart)(unsigned int type);
extern uint64_t mach_absolute_time(void);
extern void absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *result);
extern volatile uint32_t tb376fc_pwr_last_source __attribute__((weak_import));
extern volatile uint32_t tb376fc_pwr_last_usb_online __attribute__((weak_import));
extern volatile uint32_t tb376fc_pwr_update_count __attribute__((weak_import));
extern volatile uint32_t tb376fc_usb_otg_host_active __attribute__((weak_import));
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
__attribute__((weak)) void tb376fc_ufs_persist_wake(void) {}
extern void tb376fc_a825_wake_autoloop(void);
}

static uint32_t sampleUsbOtgHostActive(void) {
    if (__atomic_load_n(&gUsbHostOwned, __ATOMIC_ACQUIRE) != 0u) {
        return 1u;
    }
    if (&tb376fc_usb_otg_host_active == nullptr) {
        return 0u;
    }
    return (__atomic_load_n(&tb376fc_usb_otg_host_active, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u;
}

static uint32_t sampleUsbS2IdleState(void) {
    if (&tb376fc_s2idle_current_state == nullptr) {
        return TB376FC_USB_S2IDLE_STATE_ACTIVE;
    }
    return __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE);
}

static void usbPollWake(void) {
    __atomic_store_n(&gUsbPollWakePending, 1u, __ATOMIC_RELEASE);
    IOLock *lk = __atomic_load_n(&gUsbPollSleepLock, __ATOMIC_ACQUIRE);
    if (lk != nullptr) {
        IOLockLock(lk);
        IOLockWakeup(lk, &gUsbPollWakeToken, false);
        IOLockUnlock(lk);
    }
}

static void usbPollSleepMs(uint32_t sleepMs, bool expectS2IdleAsleep) {
    if (sleepMs == 0u) {
        return;
    }
    IOLock *lk = __atomic_load_n(&gUsbPollSleepLock, __ATOMIC_ACQUIRE);
    if (lk == nullptr) {
        IOSleep(sleepMs);
        return;
    }
    uint64_t deadline = 0ull;
    clock_interval_to_deadline(sleepMs, kMillisecondScale, &deadline);
    IOLockLock(lk);
    const bool stopNow = (__atomic_load_n(&gUsbPollThreadRunning, __ATOMIC_ACQUIRE) == 0u);
    const bool rebootNow = (__atomic_load_n(&tb376fc_usb_reboot_req, __ATOMIC_ACQUIRE) != 0u);
    const bool wakeToken = (__atomic_exchange_n(&gUsbPollWakePending, 0u, __ATOMIC_ACQ_REL) != 0u);
    const bool s2Exited = expectS2IdleAsleep &&
                          (tb376fc_usb_s2idle_is_asleep(sampleUsbS2IdleState()) == 0u);
    if (!stopNow && !rebootNow && !wakeToken && !s2Exited) {
        (void)IOLockSleepDeadline(lk, &gUsbPollWakeToken, deadline, THREAD_UNINT);
        __atomic_store_n(&gUsbPollWakePending, 0u, __ATOMIC_RELEASE);
    }
    IOLockUnlock(lk);
}

static uint64_t usbElapsedNs(uint64_t nowTicks, uint64_t startTicks) {
    if (nowTicks <= startTicks) {
        return 0ULL;
    }
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(nowTicks - startTicks, &ns);
    return ns;
}

static void sampleUsbVbusTelemetry(Tb376fcUsbVbusSample *outSample) {
    zeroBytes(outSample, sizeof(*outSample));
    outSample->otg_host_active = sampleUsbOtgHostActive();
    if (&tb376fc_pwr_last_source == nullptr ||
        &tb376fc_pwr_last_usb_online == nullptr ||
        &tb376fc_pwr_update_count == nullptr) {
        return;
    }
    // Pair with Tb376fcSmartBattery::applyResolvedStatus() release-publish order:
    // read update_count first (acquire), then telemetry, then confirm update_count
    // unchanged so a newer sample_seq is never paired with stale usb_online/source.
    for (uint32_t attempt = 0u; attempt < 3u; ++attempt) {
        const uint32_t upd1 = __atomic_load_n(&tb376fc_pwr_update_count, __ATOMIC_ACQUIRE);
        const uint32_t src = __atomic_load_n(&tb376fc_pwr_last_source, __ATOMIC_ACQUIRE);
        const uint32_t online = __atomic_load_n(&tb376fc_pwr_last_usb_online, __ATOMIC_ACQUIRE);
        const uint32_t upd2 = __atomic_load_n(&tb376fc_pwr_update_count, __ATOMIC_ACQUIRE);
        if (upd1 == upd2) {
            if (src == TB376FC_USB_VBUS_PWR_SRC_ADSP_BATTMGR && upd1 > 0u) {
                outSample->telemetry_valid = 1u;
                outSample->sample_seq = upd1;
                outSample->usb_online = (online != 0u) ? 1u : 0u;
                outSample->has_vbus_mv = 0u;
                outSample->usb_vbus_mv = (online != 0u) ? 5000u : 0u;
            }
            return;
        }
    }
}

static int dwc3UsbPollLocked(void) {
    if (!gUsbEngine.initialized || !gUsbEngine.running) {
        return TB376FC_USB_ERR_DISABLED;
    }
    if (__atomic_load_n(&gUsbVbusSuspendedFlag, __ATOMIC_ACQUIRE) != 0u ||
        sampleUsbOtgHostActive() != 0u) {
        return TB376FC_USB_OK;
    }
    uint32_t processed = 0u;
    const int rc = tb376fcDwc3PollEvents(&gUsbEngine, &processed);
    syncEngineTelemetry(gUsbEngine);
    if (rc == TB376FC_USB_ERR_SMMU_FAULT) {
        gUsbCtx.allowWrites = false;
    }
    return rc;
}

extern "C" void tb376fc_dwc3_usb_host_enter_quiesce(void) {
    __atomic_store_n(&gUsbHostOwned, 1u, __ATOMIC_SEQ_CST);
    IOLock *engLk = __atomic_load_n(&gUsbEngineLock, __ATOMIC_ACQUIRE);
    if (engLk != nullptr) {
        IOLockLock(engLk);
        IOLockUnlock(engLk);
    }
}

extern "C" int tb376fc_dwc3_usb_host_exit_recover(bool doSoftReset) {
    IOLock *engLk = __atomic_load_n(&gUsbEngineLock, __ATOMIC_ACQUIRE);
    if (engLk != nullptr) {
        IOLockLock(engLk);
    }
    int rc = 0;
    if (doSoftReset) {
        if (gUsbEngine.initialized && !gUsbEngine.faulted) {
            rc = tb376fcDwc3SoftReset(&gUsbEngine);
            syncEngineTelemetry(gUsbEngine);
            if (rc == TB376FC_USB_ERR_SMMU_FAULT) {
                gUsbCtx.allowWrites = false;
            } else if (rc == TB376FC_USB_OK) {
                // Soft-reset restored DWC3 to active peripheral mode (RUN_STOP=1, SUSPHY=0):
                // resync VBUS FSM & suspended flag under gUsbEngineLock so unplugged S2Idle
                // cleanly re-emits ACT_SUSPEND instead of staying stuck in SUSPENDED while PHY burns power.
                tb376fc_usb_vbus_fsm_on_host_exit_reset(&gUsbVbusFsm);
                __atomic_store_n(&gUsbVbusSuspendedFlag, 0u, __ATOMIC_RELEASE);
            }
        } else {
            rc = -1;
        }
    }
    __atomic_store_n(&gUsbHostOwned, 0u, __ATOMIC_RELEASE);
    if (engLk != nullptr) {
        IOLockUnlock(engLk);
    }
    usbPollWake();
    return rc;
}

static void usbPollThreadEntry(void * /*param*/, wait_result_t /*wr*/) {
    // Capture clean PSCI PE_halt_restart early (before GPU wraps it with panic-dump handler).
    int (*origPeHaltRestart)(unsigned int) = PE_halt_restart;
    uint32_t loopTimeoutSec = 0u;
    (void)PE_parse_boot_argn("tb376fc-loop-timeout", &loopTimeoutSec, sizeof(loopTimeoutSec));
    if (loopTimeoutSec > 0u && loopTimeoutSec < 60u) loopTimeoutSec = 60u;
    if (loopTimeoutSec > 3600u) loopTimeoutSec = 3600u;
    const uint64_t usbStartTicks = mach_absolute_time();
    uint32_t usbAdaptive = 0u;
    uint32_t usbHbMs = 5000u;
    (void)PE_parse_boot_argn("tb376fc-usb-adaptive", &usbAdaptive, sizeof(usbAdaptive));
    if (PE_parse_boot_argn("tb376fc-usb-hb-ms", &usbHbMs, sizeof(usbHbMs))) {
        if (usbHbMs != 0u && usbHbMs < 1000u) usbHbMs = 1000u;
        if (usbHbMs > 600000u) usbHbMs = 600000u;
    }
    uint32_t explicitVbusTrack = 0u;
    const int hasExplicitVbusTrack = PE_parse_boot_argn(
        "tb376fc-usb-vbus-track", &explicitVbusTrack, sizeof(explicitVbusTrack)) ? 1 : 0;
    uint32_t rawA1Tier = 0u;
    const int hasA1Tier = PE_parse_boot_argn(
        "tb376fc-a1-tier", &rawA1Tier, sizeof(rawA1Tier)) ? 1 : 0;
    const uint32_t vbusTrackEnabled = tb376fc_usb_vbus_resolve_enable(
        hasExplicitVbusTrack, explicitVbusTrack, hasA1Tier, rawA1Tier);
    tb376fc_usb_vbus_fsm_init(&gUsbVbusFsm, vbusTrackEnabled);
    __atomic_store_n(&gUsbVbusSuspendedFlag, 0u, __ATOMIC_RELEASE);
    IOLog("[tb376fc-usb] poll adaptive=%u vbus_track=%u tier=%u hb_ms=%u to=%us pe=%p\n",
          static_cast<unsigned>(usbAdaptive), static_cast<unsigned>(vbusTrackEnabled),
          static_cast<unsigned>(rawA1Tier), static_cast<unsigned>(usbHbMs),
          static_cast<unsigned>(loopTimeoutSec), reinterpret_cast<const void *>(origPeHaltRestart));
    uint32_t lastConn = 0u, lastCfg = 0u, lastSpd = 0xffffffffu;
    uint8_t lastAlt = 0xffu;
    uint32_t lastCtrl = 0u, lastInt = 0u;
    uint32_t lastEvts = 0u;
    uint64_t lastDbgTx = 0u, lastDbgRx = 0u, lastNcmRx = 0u, lastNcmTx = 0u;
    uint32_t quietMs = 0u;
    bool routerInit = false, dbgBound = false, ncmBound = false;
    uint64_t lastHbTicks = usbStartTicks;
    uint32_t hbSeq = 0u;
    uint32_t lastSleepMs = 1u;
    bool prevNcmGated = false;
    bool prevOtgHostActive = false;
    uint32_t s2SleepCount = 0u;
    uint32_t s2WakeCount = 0u;
    uint32_t s2LogCount = 0u;
    static char hbLine[240];

    while (__atomic_load_n(&gUsbPollThreadRunning, __ATOMIC_ACQUIRE) != 0u) {
        IOLock *engLk = __atomic_load_n(&gUsbEngineLock, __ATOMIC_ACQUIRE);
        if (engLk != nullptr) {
            IOLockLock(engLk);
        }
        if (!gUsbEngine.initialized || !gUsbEngine.running || gUsbEngine.faulted) {
            if (engLk != nullptr) {
                IOLockUnlock(engLk);
            }
            break;
        }
        bool stopOnFault = false;
        // Standby Tier-2A: QSCRATCH VBUS-tracking & DWC3 PHY suspend/resume (when enabled).
        if (gUsbVbusFsm.enabled != 0u) {
            Tb376fcUsbVbusSample vbusSample;
            sampleUsbVbusTelemetry(&vbusSample);
            const uint32_t vbusAct = tb376fc_usb_vbus_fsm_step(&gUsbVbusFsm, &vbusSample);
            if (vbusAct == TB376FC_USB_VBUS_ACT_SUSPEND) {
                Tb376fcUsbVbusRegSnap snap;
                zeroBytes(&snap, sizeof(snap));
                const int sRc = dwc3VbusSuspendEngine(&gUsbEngine, &snap);
                tb376fc_usb_vbus_fsm_commit_suspend(&gUsbVbusFsm, (sRc == TB376FC_USB_OK) ? 1u : 0u);
                if (sRc == TB376FC_USB_OK) {
                    __atomic_store_n(&gUsbVbusSuspendedFlag, 1u, __ATOMIC_RELEASE);
                }
                syncEngineTelemetry(gUsbEngine);
                if (sRc == TB376FC_USB_OK) {
                    if (dbgBound) {
                        (void)tb376fc_usb_dbg_poll();
                    }
                    if (ncmBound) {
                        tb376fc_usb_ncm_net_poll();
                    }
                    lastConn = 0u;
                    lastCfg = 0u;
                    lastAlt = 0u;
                    lastHbTicks = mach_absolute_time();
                    quietMs = 0u;
                    IOLog("[tb376fc-usb][vbus] suspend #%u hs=0x%08x ss=0x%08x g2=0x%08x g3=0x%08x poll=%ums\n",
                          static_cast<unsigned>(gUsbVbusFsm.suspend_count),
                          static_cast<unsigned>(snap.hs_after),
                          static_cast<unsigned>(snap.ss_after),
                          static_cast<unsigned>(snap.gusb2_after),
                          static_cast<unsigned>(snap.gusb3_after),
                          static_cast<unsigned>(TB376FC_USB_VBUS_SUSPENDED_POLL_MS));
                } else if (sRc == TB376FC_USB_ERR_SMMU_FAULT) {
                    gUsbCtx.allowWrites = false;
                    IOLog("[tb376fc-usb][vbus] suspend stopped on SMMU fault sgfsr=0x%x cbfsr=0x%x\n",
                          static_cast<unsigned>(gUsbEngine.lastSgfsr),
                          static_cast<unsigned>(gUsbEngine.lastCbFsr));
                    stopOnFault = true;
                } else {
                    IOLog("[tb376fc-usb][vbus] WARN suspend failed rc=%d errs=%u\n",
                          sRc, static_cast<unsigned>(gUsbVbusFsm.suspend_err_count));
                }
            } else if (vbusAct == TB376FC_USB_VBUS_ACT_RESUME) {
                Tb376fcUsbVbusRegSnap snap;
                zeroBytes(&snap, sizeof(snap));
                const int rRc = dwc3VbusResumeEngine(&gUsbEngine, &snap);
                tb376fc_usb_vbus_fsm_commit_resume(&gUsbVbusFsm, (rRc == TB376FC_USB_OK) ? 1u : 0u);
                if (rRc == TB376FC_USB_OK) {
                    __atomic_store_n(&gUsbVbusSuspendedFlag, 0u, __ATOMIC_RELEASE);
                }
                syncEngineTelemetry(gUsbEngine);
                if (rRc == TB376FC_USB_OK) {
                    lastConn = 0u;
                    lastCfg = 0u;
                    lastSpd = 0xffffffffu;
                    lastAlt = 0xffu;
                    lastHbTicks = mach_absolute_time();
                    quietMs = 0u;
                    lastSleepMs = 1u;
                    IOLog("[tb376fc-usb][vbus] resume #%u hs=0x%08x ss=0x%08x g2=0x%08x g3=0x%08x re-arm=1\n",
                          static_cast<unsigned>(gUsbVbusFsm.resume_count),
                          static_cast<unsigned>(snap.hs_after),
                          static_cast<unsigned>(snap.ss_after),
                          static_cast<unsigned>(snap.gusb2_after),
                          static_cast<unsigned>(snap.gusb3_after));
                } else if (rRc == TB376FC_USB_ERR_SMMU_FAULT) {
                    gUsbCtx.allowWrites = false;
                    IOLog("[tb376fc-usb][vbus] resume stopped on SMMU fault sgfsr=0x%x cbfsr=0x%x\n",
                          static_cast<unsigned>(gUsbEngine.lastSgfsr),
                          static_cast<unsigned>(gUsbEngine.lastCbFsr));
                    stopOnFault = true;
                } else {
                    IOLog("[tb376fc-usb][vbus] WARN resume failed rc=%d errs=%u\n",
                          rRc, static_cast<unsigned>(gUsbVbusFsm.resume_err_count));
                }
            }
        }
        if (stopOnFault) {
            if (engLk != nullptr) {
                IOLockUnlock(engLk);
            }
            break;
        }

        const bool usbSuspended = (gUsbVbusFsm.enabled != 0u &&
                                   gUsbVbusFsm.state == TB376FC_USB_VBUS_STATE_SUSPENDED);
        const bool otgHostActive = (sampleUsbOtgHostActive() != 0u);
        if (otgHostActive != prevOtgHostActive) {
            prevOtgHostActive = otgHostActive;
            if (!otgHostActive) {
                lastConn = 0u;
                lastCfg = 0u;
                lastSpd = 0xffffffffu;
                lastAlt = 0xffu;
                quietMs = 0u;
                lastSleepMs = 1u;
            }
        }
        const bool devicePollAllowed = (tb376fc_usb_should_poll_device(
                                            usbSuspended ? 1u : 0u,
                                            otgHostActive ? 1u : 0u) != 0u);
        const uint32_t s2IdleState = sampleUsbS2IdleState();
        const bool ncmGated = (tb376fc_usb_s2idle_should_gate_ncm(
                                   gUsbVbusFsm.enabled,
                                   devicePollAllowed ? 0u : 1u,
                                   s2IdleState) != 0u);
        if (!devicePollAllowed) {
            prevNcmGated = false;
        } else if (ncmGated != prevNcmGated) {
            prevNcmGated = ncmGated;
            if (ncmGated) {
                s2SleepCount += 1u;
                if (s2LogCount < 16u) {
                    s2LogCount += 1u;
                    IOLog("[tb376fc-usb][s2idle] sleep st=%u poll=%ums ncm_gate=1 n=%u\n",
                          static_cast<unsigned>(s2IdleState),
                          static_cast<unsigned>(TB376FC_USB_S2IDLE_POLL_MS),
                          static_cast<unsigned>(s2SleepCount));
                }
            } else {
                quietMs = 0u;
                lastSleepMs = 1u;
                s2WakeCount += 1u;
                if (s2LogCount < 16u) {
                    s2LogCount += 1u;
                    IOLog("[tb376fc-usb][s2idle] wake st=%u poll=1ms ncm_gate=0 n=%u\n",
                          static_cast<unsigned>(s2IdleState),
                          static_cast<unsigned>(s2WakeCount));
                }
            }
        }
        if (devicePollAllowed) {
            const int rc = dwc3UsbPollLocked();
            if (tb376fc_usb_connected != lastConn || tb376fc_usb_configured != lastCfg ||
                tb376fc_usb_speed != lastSpd || gUsbEngine.ncmDataAlt != lastAlt ||
                gUsbEngine.ncmCtrlCount != lastCtrl || gUsbEngine.ncmIntSentCount != lastInt) {
                lastConn = tb376fc_usb_connected;
                lastCfg = tb376fc_usb_configured;
                lastSpd = tb376fc_usb_speed;
                lastAlt = gUsbEngine.ncmDataAlt;
                lastCtrl = gUsbEngine.ncmCtrlCount;
                lastInt = gUsbEngine.ncmIntSentCount;
                uint32_t txf1 = 0u, txf2 = 0u, txf3 = 0u, dal = 0u;
                (void)readDwc3(&gUsbEngine.ops, 0xc304u, &txf1);
                (void)readDwc3(&gUsbEngine.ops, 0xc308u, &txf2);
                (void)readDwc3(&gUsbEngine.ops, 0xc30cu, &txf3);
                (void)readDwc3(&gUsbEngine.ops, TB376FC_DWC3_DALEPENA, &dal);
                IOLog("[tb376fc-usb] state conn=%u cfg=%u spd=%u alt=%u ncm_ctrl=%u ncm_int=%u evts=%u ep0=%u dal=0x%x txf=(0x%x,0x%x,0x%x)\n",
                      static_cast<unsigned>(lastConn), static_cast<unsigned>(lastCfg),
                      static_cast<unsigned>(lastSpd), static_cast<unsigned>(lastAlt),
                      static_cast<unsigned>(lastCtrl), static_cast<unsigned>(lastInt),
                      static_cast<unsigned>(gUsbEngine.eventsProcessed),
                      static_cast<unsigned>(gUsbEngine.ep0SetupCount),
                      static_cast<unsigned>(dal), static_cast<unsigned>(txf1),
                      static_cast<unsigned>(txf2), static_cast<unsigned>(txf3));
            }
            if (rc == TB376FC_USB_ERR_SMMU_FAULT) {
                IOLog("[tb376fc-usb] poll stopped on SMMU fault sgfsr=0x%x cbfsr=0x%x\n",
                      static_cast<unsigned>(gUsbEngine.lastSgfsr),
                      static_cast<unsigned>(gUsbEngine.lastCbFsr));
                stopOnFault = true;
            }

            if (!stopOnFault && __atomic_load_n(&tb376fc_p3_usb_bind_ready, __ATOMIC_ACQUIRE) != 0u) {
                if (!routerInit) {
                    tb376fcUsbBulkRouterInit(&gUsbBulkRouter);
                    routerInit = true;
                }
                if (!dbgBound && tb376fc_usb_dbg_mode == 2u && tb376fc_usb_dbg_status == 0) {
                    if (tb376fc_usb_dbg_bind_engine(&gUsbEngine, &gUsbBulkRouter) == TB376FC_USBDBG_OK) {
                        dbgBound = true;
                        IOLog("[tb376fc-usb] bound usb-dbg console-mirror EP 0x02/0x82 rc=0 cfg=%u\n",
                              gUsbEngine.configured ? 1u : 0u);
                    }
                }
                if (!ncmBound && tb376fc_usb_ncm_mode == 2u && tb376fc_usb_ncm_status == 0) {
                    if (tb376fc_usb_ncm_bind_engine(&gUsbEngine, &gUsbBulkRouter) == TB376FC_USBNCM_OK) {
                        ncmBound = true;
                        IOLog("[tb376fc-usb] bound usb-ncm EP 0x01/0x81+0x83 rc=0 cfg=%u alt=%u\n",
                              gUsbEngine.configured ? 1u : 0u, static_cast<unsigned>(gUsbEngine.ncmDataAlt));
                    }
                }
            }

            if (!stopOnFault && dbgBound) {
                const uint64_t hbNowTicks = mach_absolute_time();
                const uint32_t effHbMs = tb376fc_usb_s2idle_effective_hb_ms(
                    usbHbMs, gUsbVbusFsm.enabled, s2IdleState);
                if (gUsbEngine.configured && effHbMs != 0u) {
                    const uint64_t hbElapsedMs = tb376fc_usb_ns_to_ms(usbElapsedNs(hbNowTicks, lastHbTicks));
                    if (hbElapsedMs >= static_cast<uint64_t>(effHbMs)) {
                        lastHbTicks = hbNowTicks;
                        hbSeq += 1u;
                        int n = snprintf(
                            hbLine, sizeof(hbLine),
                            "[tb376fc-usb-dbg] hb=%u evts=%u ep0=%u dbg=(tx=%llu rx=%llu drop=%llu) "
                            "ncm=(alt=%u ctrl=%u int=%u en0=%u ip=%u rx=%llu tx=%llu arp=%llu/%llu icmp=%llu/%llu) smmu=%u\n",
                            static_cast<unsigned>(hbSeq), static_cast<unsigned>(gUsbEngine.eventsProcessed),
                            static_cast<unsigned>(gUsbEngine.ep0SetupCount),
                            static_cast<unsigned long long>(tb376fc_usb_dbg_tx_frames),
                            static_cast<unsigned long long>(tb376fc_usb_dbg_rx_cmds),
                            static_cast<unsigned long long>(tb376fc_usb_dbg_ring_dropped),
                            static_cast<unsigned>(gUsbEngine.ncmDataAlt),
                            static_cast<unsigned>(gUsbEngine.ncmCtrlCount),
                            static_cast<unsigned>(gUsbEngine.ncmIntSentCount),
                            static_cast<unsigned>(tb376fc_ncm_en0_attached),
                            static_cast<unsigned>(tb376fc_ncm_en0_ipv4_ok),
                            static_cast<unsigned long long>(tb376fc_ncm_en0_rx_pkts),
                            static_cast<unsigned long long>(tb376fc_ncm_en0_tx_pkts),
                            static_cast<unsigned long long>(tb376fc_ncm_en0_arp_rx),
                            static_cast<unsigned long long>(tb376fc_ncm_en0_arp_tx),
                            static_cast<unsigned long long>(tb376fc_ncm_en0_icmp_rx),
                            static_cast<unsigned long long>(tb376fc_ncm_en0_icmp_tx),
                            static_cast<unsigned>(gUsbEngine.smmuFaultCount));
                        if (n > 0) {
                            const uint32_t len = (static_cast<uint32_t>(n) < sizeof(hbLine))
                                                     ? static_cast<uint32_t>(n)
                                                     : static_cast<uint32_t>(sizeof(hbLine) - 1u);
                            (void)tb376fc_usb_dbg_write(TB376FC_USBDBG_LVL_INFO, hbLine, len);
                        }
                    }
                } else {
                    lastHbTicks = hbNowTicks;
                }
                (void)tb376fc_usb_dbg_poll();
            }
            if (!stopOnFault && ncmBound && !ncmGated) {
                tb376fc_usb_ncm_net_poll();
            }
        }
        const uint32_t curEvts = gUsbEngine.eventsProcessed;
        const bool engConfigured = gUsbEngine.configured;
        const uint32_t vbusEnabled = gUsbVbusFsm.enabled;
        if (engLk != nullptr) {
            IOLockUnlock(engLk);
        }
        if (stopOnFault) {
            break;
        }
        // Unconditional USB CMD_REBOOT (0x85 "RBT1") + tb376fc-loop-timeout failsafe:
        // Works even if BT and GPU/autoloop never start or USB is VBUS-suspended!
        {
            const bool cmdReboot = (__atomic_load_n(&tb376fc_usb_reboot_req, __ATOMIC_ACQUIRE) != 0u);
            const uint64_t nowTicks = mach_absolute_time();
            const uint64_t elapsedSec = tb376fc_usb_ns_to_sec(usbElapsedNs(nowTicks, usbStartTicks));
            const bool timeoutHit = (loopTimeoutSec > 0u && elapsedSec >= static_cast<uint64_t>(loopTimeoutSec));
            if (cmdReboot || timeoutHit) {
                if (!cmdReboot) {
                    __atomic_store_n(&tb376fc_usb_reboot_req, 1u, __ATOMIC_RELEASE);
                }
                tb376fc_a825_wake_autoloop();
                tb376fc_ufs_persist_wake();
                IOLog("[tb376fc-usb][failsafe] %s (elapsed=%llus) -> draining USB 400ms & calling PSCI SYSTEM_RESET\n",
                      cmdReboot ? "CMD_REBOOT(RBT1)" : "LOOP_TIMEOUT",
                      static_cast<unsigned long long>(elapsedSec));
                if (devicePollAllowed) {
                    for (uint32_t drain = 0u; drain < 40u; ++drain) {
                        if (engLk != nullptr) {
                            IOLockLock(engLk);
                        }
                        if (sampleUsbOtgHostActive() == 0u &&
                            gUsbEngine.initialized && gUsbEngine.running && !gUsbEngine.faulted) {
                            (void)dwc3UsbPollLocked();
                            if (dbgBound) {
                                (void)tb376fc_usb_dbg_poll();
                            }
                        }
                        if (engLk != nullptr) {
                            IOLockUnlock(engLk);
                        }
                        IOSleep(10);
                    }
                } else {
                    IOSleep(400);
                }
                int (*haltFn)(unsigned int) = origPeHaltRestart ? origPeHaltRestart : PE_halt_restart;
                if (haltFn != nullptr) {
                    (void)haltFn(1u);
                }
                for (;;) {
                    IOSleep(1000);
                }
            }
        }
        bool active = false;
        bool dbgRxActive = false;
        if (devicePollAllowed) {
            const uint64_t curDbgTx = tb376fc_usb_dbg_tx_frames;
            const uint64_t curDbgRx = tb376fc_usb_dbg_rx_cmds;
            const uint64_t curNcmRx = tb376fc_ncm_en0_rx_pkts;
            const uint64_t curNcmTx = tb376fc_ncm_en0_tx_pkts;
            dbgRxActive = (curDbgRx != lastDbgRx);
            if (usbAdaptive != 0u) {
                if (ncmGated) {
                    active = dbgRxActive;
                } else {
                    active = (curEvts != lastEvts) || (curDbgTx != lastDbgTx) ||
                             dbgRxActive || (curNcmRx != lastNcmRx) ||
                             (curNcmTx != lastNcmTx);
                }
            }
            lastEvts = curEvts;
            lastDbgTx = curDbgTx;
            lastDbgRx = curDbgRx;
            lastNcmRx = curNcmRx;
            lastNcmTx = curNcmTx;
        }
        const uint32_t s2StatePost = sampleUsbS2IdleState();
        const bool s2AsleepPost = (tb376fc_usb_s2idle_is_asleep(s2StatePost) != 0u);
        const uint32_t sleepMs = otgHostActive
            ? TB376FC_USB_VBUS_SUSPENDED_POLL_MS
            : tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
                  vbusEnabled,
                  usbSuspended ? 1u : 0u,
                  usbAdaptive,
                  engConfigured ? 1u : 0u,
                  s2StatePost,
                  active ? 1u : 0u,
                  dbgRxActive ? 1u : 0u,
                  &quietMs,
                  lastSleepMs);
        lastSleepMs = sleepMs;
        usbPollSleepMs(sleepMs, s2AsleepPost && devicePollAllowed && (vbusEnabled != 0u));
    }
    __atomic_store_n(&gUsbPollThreadRunning, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gUsbPollThreadAlive, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

extern "C" int tb376fc_dwc3_usb_start(void) {
    uint32_t enable = 0u;
    if (!PE_parse_boot_argn("tb376fc-usb", &enable, sizeof(enable)) || enable != 1u) {
        return TB376FC_USB_ERR_DISABLED;
    }
    if (__atomic_load_n(&gUsbPollThreadAlive, __ATOMIC_ACQUIRE) != 0u) {
        return TB376FC_USB_ERR_BUSY;
    }
    tb376fc_usb_mode = 2u;
    if (!ensureUsbMapped(&gUsbCtx)) {
        tb376fc_usb_start_status = TB376FC_USB_ERR_MMIO;
        return TB376FC_USB_ERR_MMIO;
    }

    // 1. Run strictly read-only Mode 1 preflight first.
    gUsbCtx.allowWrites = false;
    Tb376fcDwc3Ops roOps;
    makeXnuUsbOps(&roOps, false);
    int rc = tb376fcDwc3Probe(&roOps, &gUsbLastProbe);
    syncProbeTelemetry(gUsbLastProbe);
    logUsbProbe(gUsbLastProbe);
    if (rc != TB376FC_USB_OK) {
        tb376fc_usb_start_status = rc;
        return rc;
    }
    if (!gUsbLastProbe.activeTakeoverReady) {
        tb376fc_usb_start_status = TB376FC_USB_ERR_STATE;
        return TB376FC_USB_ERR_STATE;
    }

    // 2. Allocate 36-bit DMA pages for event ring and EP0/Bulk TRB control arena.
    releaseUsbDma();
    Tb376fcDwc3DmaArena arena;
    zeroBytes(&arena, sizeof(arena));
    if (!allocUsbDmaPage(TB376FC_USB_DMA_PAGE_BYTES, &gUsbEvtDesc, &arena.evtVirt, &arena.evtPhys) ||
        !allocUsbDmaPage(TB376FC_USB_DMA_PAGE_BYTES, &gUsbCtrlDesc, &arena.ctrlVirt, &arena.ctrlPhys)) {
        releaseUsbDma();
        tb376fc_usb_start_status = TB376FC_USB_ERR_NOMEM;
        IOLog("[tb376fc-usb] ERROR: failed to allocate 36-bit DMA pages\n");
        return TB376FC_USB_ERR_NOMEM;
    }
    arena.evtBytes = TB376FC_USB_EVT_BUF_DEFAULT_BYTES;
    arena.ctrlBytes = TB376FC_USB_DMA_PAGE_BYTES;

    // 3. Configure narrow SMMU + DWC3 peripheral write allowlist and start engine.
    gUsbCtx.targetSmmuSlot = gUsbLastProbe.smmu.targetSmrSlot;
    gUsbCtx.targetSmmuBank = gUsbLastProbe.smmu.targetBank;
    gUsbCtx.smmuPageSize = gUsbLastProbe.smmu.pageSize;
    gUsbCtx.smmuGlobalPages = gUsbLastProbe.smmu.globalPages;
    gUsbCtx.allowWrites = true;

    Tb376fcDwc3Config cfg;
    tb376fcDwc3DefaultConfig(&cfg);
    uint32_t ssArg = 0u;
    if (PE_parse_boot_argn("tb376fc-usb-ss", &ssArg, sizeof(ssArg)) && ssArg == 1u) {
        cfg.maxSpeed = TB376FC_DWC3_DCFG_SUPERSPEED;
    }
    uint32_t dbgArg = 0u;
    uint32_t dbgProbeArg = 0u;
    const bool hasDbgArg = PE_parse_boot_argn("tb376fc-usb-dbg", &dbgArg, sizeof(dbgArg)) ? true : false;
    const bool hasDbgProbeArg = PE_parse_boot_argn(
        "tb376fc-usb-dbg-probe", &dbgProbeArg, sizeof(dbgProbeArg)) ? true : false;
    cfg.enableDebugInterface = tb376fcDwc3ResolveDebugInterfaceEnable(
        hasDbgArg, dbgArg, hasDbgProbeArg, dbgProbeArg);

    Tb376fcDwc3Ops rwOps;
    makeXnuUsbOps(&rwOps, true);
    // Assert QSCRATCH VBUS session-valid override (verified from stock SM8735 dwc3-msm.ko
    // dwc3_override_vbus_status: HS_PHY_CTRL bit 20 + SW_SESSVLD_SEL bit 28, SS_PHY_CTRL bit 24)
    // with a brief disconnect edge so the host hub re-detects D+ pull-up after fastboot exit.
    {
        uint32_t hsCtrl = 0u, ssCtrl = 0u;
        if (readReg(&rwOps, TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_HS_PHY_CTRL, &hsCtrl) == TB376FC_USB_OK &&
            readReg(&rwOps, TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_SS_PHY_CTRL, &ssCtrl) == TB376FC_USB_OK) {
            (void)writeReg(&rwOps, TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_HS_PHY_CTRL,
                           (hsCtrl | TB376FC_QSCRATCH_HS_SW_SESSVLD_SEL) & ~TB376FC_QSCRATCH_HS_UTMI_VBUS_VALID);
            (void)writeReg(&rwOps, TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_SS_PHY_CTRL,
                           ssCtrl & ~TB376FC_QSCRATCH_SS_LANE0_PWR_PRESENT);
            doDsb(&rwOps);
            IOSleep(20u);
            const uint32_t newHs = hsCtrl | TB376FC_QSCRATCH_HS_SW_SESSVLD_SEL | TB376FC_QSCRATCH_HS_UTMI_VBUS_VALID;
            const uint32_t newSs = ssCtrl | TB376FC_QSCRATCH_SS_LANE0_PWR_PRESENT;
            (void)writeReg(&rwOps, TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_HS_PHY_CTRL, newHs);
            (void)writeReg(&rwOps, TB376FC_USB_QSCRATCH_BASE + TB376FC_QSCRATCH_SS_PHY_CTRL, newSs);
            doDsb(&rwOps);
            IOLog("[tb376fc-usb] qscratch vbus hs=0x%08x->0x%08x ss=0x%08x->0x%08x\n",
                  static_cast<unsigned>(hsCtrl), static_cast<unsigned>(newHs),
                  static_cast<unsigned>(ssCtrl), static_cast<unsigned>(newSs));
        }
    }
    rc = tb376fcDwc3Start(&gUsbEngine, &rwOps, &arena, &cfg);
    tb376fc_usb_start_status = rc;
    syncEngineTelemetry(gUsbEngine);
    if (rc != TB376FC_USB_OK) {
        gUsbCtx.allowWrites = false;
        releaseUsbDma();
        IOLog("[tb376fc-usb] start failed rc=%d smmu_faults=%u\n",
              rc, static_cast<unsigned>(gUsbEngine.smmuFaultCount));
        return rc;
    }
    IOLog("[tb376fc-usb] started ok evt_pa=0x%llx ctrl_pa=0x%llx slot=%d bank=%d maxspd=%u dbg_if=%u\n",
          static_cast<unsigned long long>(arena.evtPhys),
          static_cast<unsigned long long>(arena.ctrlPhys),
          static_cast<int>(gUsbEngine.smmuSlot),
          static_cast<int>(gUsbEngine.smmuBank),
          static_cast<unsigned>(cfg.maxSpeed),
          cfg.enableDebugInterface ? 1u : 0u);
    tb376fc_usb_vbus_fsm_init(&gUsbVbusFsm, 0u);
    __atomic_store_n(&gUsbVbusSuspendedFlag, 0u, __ATOMIC_RELEASE);
    if (__atomic_load_n(&gUsbEngineLock, __ATOMIC_ACQUIRE) == nullptr) {
        IOLock *elk = IOLockAlloc();
        if (elk != nullptr) {
            IOLock *expected = nullptr;
            if (!__atomic_compare_exchange_n(&gUsbEngineLock, &expected, elk, false,
                                             __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                IOLockFree(elk);
            }
        }
    }
    if (__atomic_load_n(&gUsbPollSleepLock, __ATOMIC_ACQUIRE) == nullptr) {
        IOLock *lk = IOLockAlloc();
        if (lk != nullptr) {
            IOLock *expected = nullptr;
            if (!__atomic_compare_exchange_n(&gUsbPollSleepLock, &expected, lk, false,
                                             __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                IOLockFree(lk);
            }
        }
    }
    __atomic_store_n(&gUsbPollWakePending, 0u, __ATOMIC_RELEASE);
    if (__atomic_exchange_n(&gUsbPollThreadRunning, 1u, __ATOMIC_ACQ_REL) == 0u) {
        __atomic_store_n(&gUsbPollThreadAlive, 1u, __ATOMIC_RELEASE);
        thread_t thr = nullptr;
        if (kernel_thread_start(usbPollThreadEntry, nullptr, &thr) == KERN_SUCCESS) {
            thread_deallocate(thr);
            IOLog("[tb376fc-usb] poll thread running\n");
        } else {
            __atomic_store_n(&gUsbPollThreadAlive, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&gUsbPollThreadRunning, 0u, __ATOMIC_RELEASE);
            IOLog("[tb376fc-usb] WARN: failed to spawn poll thread\n");
        }
    }
    return TB376FC_USB_OK;
}

extern "C" int tb376fc_dwc3_usb_poll(void) {
    IOLock *engLk = __atomic_load_n(&gUsbEngineLock, __ATOMIC_ACQUIRE);
    if (engLk != nullptr && !IOLockTryLock(engLk)) {
        return TB376FC_USB_ERR_BUSY;
    }
    const int rc = dwc3UsbPollLocked();
    if (engLk != nullptr) {
        IOLockUnlock(engLk);
    }
    return rc;
}

extern "C" int tb376fc_dwc3_usb_stop(void) {
    __atomic_store_n(&gUsbPollThreadRunning, 0u, __ATOMIC_RELEASE);
    usbPollWake();
    while (__atomic_load_n(&gUsbPollThreadAlive, __ATOMIC_ACQUIRE) != 0u) {
        IOSleep(2u);
    }
    IOLock *engLk = __atomic_load_n(&gUsbEngineLock, __ATOMIC_ACQUIRE);
    if (engLk != nullptr) {
        IOLockLock(engLk);
    }
    __atomic_store_n(&gUsbVbusSuspendedFlag, 0u, __ATOMIC_RELEASE);
    tb376fc_usb_vbus_fsm_init(&gUsbVbusFsm, 0u);
    if (!gUsbEngine.initialized) {
        if (engLk != nullptr) {
            IOLockUnlock(engLk);
        }
        return TB376FC_USB_ERR_DISABLED;
    }
    tb376fcDwc3SetBulkCallback(&gUsbEngine, nullptr, nullptr);
    const int rc = tb376fcDwc3Disconnect(&gUsbEngine);
    gUsbEngine.initialized = false;
    gUsbCtx.allowWrites = false;
    syncEngineTelemetry(gUsbEngine);
    releaseUsbDma();
    if (engLk != nullptr) {
        IOLockUnlock(engLk);
    }
    return rc;
}

#else  // TB376FC_USB_HOST_TEST

extern "C" int tb376fc_dwc3_usb_probe(void) {
    return TB376FC_USB_ERR_DISABLED;
}

extern "C" int tb376fc_dwc3_usb_start(void) {
    return TB376FC_USB_ERR_DISABLED;
}

extern "C" int tb376fc_dwc3_usb_poll(void) {
    return TB376FC_USB_ERR_DISABLED;
}

extern "C" int tb376fc_dwc3_usb_stop(void) {
    return TB376FC_USB_ERR_DISABLED;
}

#endif  // TB376FC_USB_HOST_TEST
