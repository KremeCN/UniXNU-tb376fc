// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735, CSOT NT36536 3504x2190 @ 144 Hz):
// Dual-mode DPU fullscreen scanout relocation + dual-I2C external backlight driver.
#include "Tb376fcDpuDisplay.h"

#include <string.h>

#if !defined(TB376FC_DISPLAY_HOST_TEST) || !TB376FC_DISPLAY_HOST_TEST
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/task.h>
#include <pexpert/pexpert.h>
#endif

// ============================================================================
// Exported Diagnostic Telemetry Globals (No C++ Global Constructors)
// ============================================================================
extern "C" {
volatile int tb376fc_dpu_probe_status = TB376FC_DISP_ERR_NOT_PROBED;
volatile int tb376fc_dpu_relocate_status = TB376FC_DISP_ERR_NOT_PROBED;
volatile uint32_t tb376fc_dpu_active_pipe_mask = 0u;
volatile uint64_t tb376fc_dpu_relocated_pa = 0ull;
volatile uint32_t tb376fc_dpu_relocated_iova = 0u;
volatile uint32_t tb376fc_bl_chip_kind = 0u;
volatile uint32_t tb376fc_bl_level = 0u;
volatile uint32_t tb376fc_bl_ready = 0u;
volatile uint32_t tb376fc_dpu_blocked_writes = 0u;
// Persistent pre-XNU UEFI Stage6 handoff telemetry (logged post-USB by NativeLegacyDisplay).
volatile uint64_t tb376fc_uefi_pre_video_base = 0ull;
volatile uint32_t tb376fc_uefi_pre_video_h = 0u;
volatile uint32_t tb376fc_uefi_pre_live_s1 = 0u;
volatile uint32_t tb376fc_uefi_pre_src0 = 0u;
volatile uint32_t tb376fc_uefi_pre_pipes = 0u;
volatile uint32_t tb376fc_uefi_pre_out_w = 0u;
volatile uint32_t tb376fc_uefi_pre_out_h = 0u;
volatile uint32_t tb376fc_uefi_diag_valid = 0u;
volatile uint32_t tb376fc_uefi_diag_version = 0u;
volatile uint32_t tb376fc_uefi_diag_reloc = 0u;
volatile uint32_t tb376fc_uefi_diag_step = 0u;
volatile int32_t  tb376fc_uefi_diag_prc = -14;
volatile int32_t  tb376fc_uefi_diag_rrc = -14;
volatile uint32_t tb376fc_uefi_diag_h = 0u;
volatile uint32_t tb376fc_uefi_ebs_fired = 0u;
volatile uint32_t tb376fc_uefi_pre_ebs_top600 = 0u;
volatile uint32_t tb376fc_uefi_pre_ebs_full = 0u;
volatile uint32_t tb376fc_uefi_post_ebs_top600 = 0u;
volatile uint32_t tb376fc_uefi_conout_drawn = 0u;
volatile uint32_t tb376fc_uefi_conout_supp = 0u;
volatile uint32_t tb376fc_uefi_raw_fpa = 0u;
volatile uint32_t tb376fc_uefi_pre_spipe = 0u;
volatile uint32_t tb376fc_uefi_post_spipe = 0u;
volatile uint32_t tb376fc_uefi_flags = 0u;
char tb376fc_uefi_conout_first[TB376FC_UEFI_DIAG_FIRST_DRAWN_LEN] = { 0 };
volatile uint32_t tb376fc_early_fb_valid = 0u;
volatile uint32_t tb376fc_early_fb_top600 = 0u;
volatile uint32_t tb376fc_early_fb_full = 0u;
volatile uint32_t tb376fc_early_fb_green = 0u;
volatile uint32_t tb376fc_early_fb_text = 0u;
volatile int32_t  tb376fc_early_fb_first_y = -1;
volatile int32_t  tb376fc_early_fb_last_y = -1;
}

namespace {

struct SsppDesc {
    uint32_t index;
    uint32_t mdssOffset;
    uint32_t flushBit;
    uint32_t activeBit;
    bool isVig;
};

static const SsppDesc kSm8735SsppTable[TB376FC_DPU_SSPP_COUNT] = {
    { 0u, TB376FC_SSPP_VIG0_OFF,  0u, 16u, true  },
    { 1u, TB376FC_SSPP_VIG1_OFF,  1u, 17u, true  },
    { 2u, TB376FC_SSPP_DMA0_OFF, 11u,  0u, false },
    { 3u, TB376FC_SSPP_DMA1_OFF, 12u,  1u, false },
    { 4u, TB376FC_SSPP_DMA2_OFF, 24u,  2u, false },
    { 5u, TB376FC_SSPP_DMA3_OFF, 25u,  3u, false },
    { 6u, TB376FC_SSPP_DMA4_OFF, 13u,  4u, false },
};

struct BacklightChipDesc {
    Tb376fcBacklightChipKind kind;
    uint8_t i2cAddr;
    uint8_t idReg;
    uint8_t expectedId;
    uint8_t reg0;
    uint8_t reg1;
    bool reg0IsMsb;
};

static const BacklightChipDesc kBacklightChipTable[3] = {
    { TB376FC_BL_CHIP_AW99706, TB376FC_BL_AW99706_ADDR, TB376FC_BL_AW99706_ID_REG,
      TB376FC_BL_AW99706_ID_VAL, TB376FC_BL_AW99706_BRT_MSB_REG, TB376FC_BL_AW99706_BRT_LSB_REG, true },
    { TB376FC_BL_CHIP_SY7758, TB376FC_BL_SY7758_ADDR, TB376FC_BL_SY7758_ID_REG,
      TB376FC_BL_SY7758_ID_VAL, TB376FC_BL_SY7758_BRT_LSB_REG, TB376FC_BL_SY7758_BRT_MSB_REG, false },
    { TB376FC_BL_CHIP_JW1168, TB376FC_BL_JW1168_ADDR, TB376FC_BL_JW1168_ID_REG,
      TB376FC_BL_JW1168_ID_VAL, TB376FC_BL_JW1168_BRT_LSB_REG, TB376FC_BL_JW1168_BRT_MSB_REG, false },
};

static inline void zeroBytes(void *dst, size_t n) {
    uint8_t *p = static_cast<uint8_t *>(dst);
    for (size_t i = 0; i < n; ++i) {
        p[i] = 0u;
    }
}

static inline uint32_t decodeSmmuAddrBits(uint32_t code) {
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

static inline uint32_t encodeSmmuPasize(uint32_t oasBits) {
    if (oasBits >= 48u) return 5u;
    if (oasBits >= 44u) return 4u;
    if (oasBits >= 42u) return 3u;
    if (oasBits >= 40u) return 2u;
    return 1u; // 36-bit
}

static inline void doDsb(const Tb376fcDisplayOps *ops) {
    if (ops && ops->dsb) {
        ops->dsb(ops->ctx);
    }
}

static inline void doUdelay(const Tb376fcDisplayOps *ops, uint32_t usec) {
    if (ops && ops->udelay) {
        ops->udelay(ops->ctx, usec);
    }
}

static inline int readReg(const Tb376fcDisplayOps *ops, uint64_t pa, uint32_t *outVal) {
    if (!ops || !ops->read32 || !outVal) {
        return TB376FC_DISP_ERR_ARG;
    }
    return (ops->read32(ops->ctx, pa, outVal) == 0) ? TB376FC_DISP_OK : TB376FC_DISP_ERR_MMIO;
}

static inline int writeReg(const Tb376fcDisplayOps *ops, uint64_t pa, uint32_t val) {
    if (!ops || !ops->write32) {
        return TB376FC_DISP_ERR_READONLY_VIOLATION;
    }
    if (tb376fcDisplayOverlapsRdump(pa, 4ull)) {
        return TB376FC_DISP_ERR_RDUMP_OVERLAP;
    }
    return (ops->write32(ops->ctx, pa, val) == 0) ? TB376FC_DISP_OK : TB376FC_DISP_ERR_MMIO;
}

static inline int writeReg64(const Tb376fcDisplayOps *ops, uint64_t pa, uint64_t val) {
    if (!ops || (!ops->write64 && !ops->write32)) {
        return TB376FC_DISP_ERR_READONLY_VIOLATION;
    }
    if (tb376fcDisplayOverlapsRdump(pa, 8ull)) {
        return TB376FC_DISP_ERR_RDUMP_OVERLAP;
    }
    if (ops->write64) {
        return (ops->write64(ops->ctx, pa, val) == 0) ? TB376FC_DISP_OK : TB376FC_DISP_ERR_MMIO;
    }
    int rc = writeReg(ops, pa, static_cast<uint32_t>(val & 0xffffffffull));
    if (rc != TB376FC_DISP_OK) {
        return rc;
    }
    return writeReg(ops, pa + 4ull, static_cast<uint32_t>(val >> 32));
}

static const BacklightChipDesc *findChipDesc(Tb376fcBacklightChipKind kind) {
    for (size_t i = 0; i < (sizeof(kBacklightChipTable) / sizeof(kBacklightChipTable[0])); ++i) {
        if (kBacklightChipTable[i].kind == kind) {
            return &kBacklightChipTable[i];
        }
    }
    return nullptr;
}

static int probeGeniI2cBusReadOnly(
    const Tb376fcDisplayOps *ops,
    uint64_t seBase,
    Tb376fcBacklightBusSnapshot *out) {
    zeroBytes(out, sizeof(*out));
    out->physBase = seBase;
    if (readReg(ops, seBase + TB376FC_GENI_STATUS, &out->geniStatus) != TB376FC_DISP_OK ||
        readReg(ops, seBase + TB376FC_GENI_SER_M_CLK_CFG, &out->serMClkCfg) != TB376FC_DISP_OK ||
        readReg(ops, seBase + TB376FC_GENI_IF_DISABLE_RO, &out->ifDisableRo) != TB376FC_DISP_OK ||
        readReg(ops, seBase + TB376FC_GENI_FW_REVISION_RO, &out->fwRevisionRo) != TB376FC_DISP_OK ||
        readReg(ops, seBase + TB376FC_GENI_DMA_MODE_EN, &out->dmaModeEn) != TB376FC_DISP_OK ||
        readReg(ops, seBase + TB376FC_GENI_I2C_SCL_COUNTERS, &out->sclCounters) != TB376FC_DISP_OK ||
        readReg(ops, seBase + TB376FC_GENI_HW_PARAM_0, &out->hwParam0) != TB376FC_DISP_OK) {
        return TB376FC_DISP_ERR_MMIO;
    }
    out->protocol = (out->fwRevisionRo >> 8) & 0xffu;
    out->fifoDisabled = (out->ifDisableRo & 1u) != 0u;
    out->clockEnabled = (out->serMClkCfg & 1u) != 0u;
    out->readyForFifoI2c =
        (out->protocol == TB376FC_GENI_PROTO_I2C) &&
        !out->fifoDisabled &&
        ((out->dmaModeEn & 1u) == 0u);
    return TB376FC_DISP_OK;
}

static void geniI2cCancel(const Tb376fcDisplayOps *ops, uint64_t seBase) {
    (void)writeReg(ops, seBase + TB376FC_GENI_M_CMD_CTRL_REG, TB376FC_GENI_M_CMD_CANCEL);
    doDsb(ops);
    for (uint32_t i = 0u; i < 200u; ++i) {
        uint32_t irq = 0u;
        if (readReg(ops, seBase + TB376FC_GENI_M_IRQ_STATUS, &irq) != TB376FC_DISP_OK) {
            break;
        }
        if ((irq & TB376FC_GENI_M_IRQ_CMD_CANCEL) != 0u) {
            break;
        }
        doUdelay(ops, 10u);
    }
    (void)writeReg(ops, seBase + TB376FC_GENI_M_IRQ_CLEAR, 0xffffffffu);
    doDsb(ops);
}

static int geniI2cWriteBytes(
    const Tb376fcDisplayOps *ops,
    uint64_t seBase,
    uint8_t slaveAddr7,
    const uint8_t *bytes,
    uint32_t len,
    bool stopStretch) {
    if (!ops || !bytes || len == 0u || len > 4u || (slaveAddr7 & 0x80u) != 0u) {
        return TB376FC_DISP_ERR_ARG;
    }

    int rc = writeReg(ops, seBase + TB376FC_GENI_M_IRQ_CLEAR, 0xffffffffu);
    if (rc != TB376FC_DISP_OK) {
        return rc;
    }
    rc = writeReg(ops, seBase + TB376FC_GENI_I2C_TX_TRANS_LEN, len);
    if (rc != TB376FC_DISP_OK) {
        return rc;
    }

    uint32_t cmd = (TB376FC_GENI_I2C_OP_WRITE << TB376FC_GENI_M_OPCODE_SHIFT) |
                   ((static_cast<uint32_t>(slaveAddr7) & 0x7fu) << TB376FC_GENI_I2C_SLV_ADDR_SHIFT) |
                   (stopStretch ? TB376FC_GENI_I2C_STOP_STRETCH : 0u);
    rc = writeReg(ops, seBase + TB376FC_GENI_M_CMD0, cmd);
    if (rc != TB376FC_DISP_OK) {
        return rc;
    }

    uint32_t fifoWord = 0u;
    for (uint32_t i = 0u; i < len; ++i) {
        fifoWord |= static_cast<uint32_t>(bytes[i]) << (i * 8u);
    }
    rc = writeReg(ops, seBase + TB376FC_GENI_TX_FIFO0, fifoWord);
    if (rc != TB376FC_DISP_OK) {
        return rc;
    }
    doDsb(ops);

    for (uint32_t iter = 0u; iter < 2000u; ++iter) {
        uint32_t irq = 0u;
        rc = readReg(ops, seBase + TB376FC_GENI_M_IRQ_STATUS, &irq);
        if (rc != TB376FC_DISP_OK) {
            return rc;
        }
        if ((irq & TB376FC_GENI_M_IRQ_I2C_NACK) != 0u) {
            geniI2cCancel(ops, seBase);
            return TB376FC_DISP_ERR_I2C_NACK;
        }
        if ((irq & TB376FC_GENI_M_IRQ_ERRORS) != 0u) {
            geniI2cCancel(ops, seBase);
            return TB376FC_DISP_ERR_I2C_PROTO;
        }
        if ((irq & TB376FC_GENI_M_IRQ_CMD_DONE) != 0u) {
            (void)writeReg(ops, seBase + TB376FC_GENI_M_IRQ_CLEAR, irq);
            doDsb(ops);
            return TB376FC_DISP_OK;
        }
        doUdelay(ops, 10u);
    }

    geniI2cCancel(ops, seBase);
    return TB376FC_DISP_ERR_I2C_TIMEOUT;
}

static int geniI2cReadReg8(
    const Tb376fcDisplayOps *ops,
    uint64_t seBase,
    uint8_t slaveAddr7,
    uint8_t regAddr,
    uint8_t *outVal) {
    if (!ops || !outVal || (slaveAddr7 & 0x80u) != 0u) {
        return TB376FC_DISP_ERR_ARG;
    }
    *outVal = 0u;

    int rc = geniI2cWriteBytes(ops, seBase, slaveAddr7, &regAddr, 1u, true);
    if (rc != TB376FC_DISP_OK) {
        return rc;
    }

    rc = writeReg(ops, seBase + TB376FC_GENI_M_IRQ_CLEAR, 0xffffffffu);
    if (rc != TB376FC_DISP_OK) {
        return rc;
    }
    rc = writeReg(ops, seBase + TB376FC_GENI_I2C_RX_TRANS_LEN, 1u);
    if (rc != TB376FC_DISP_OK) {
        return rc;
    }

    const uint32_t cmd = (TB376FC_GENI_I2C_OP_READ << TB376FC_GENI_M_OPCODE_SHIFT) |
                         ((static_cast<uint32_t>(slaveAddr7) & 0x7fu) << TB376FC_GENI_I2C_SLV_ADDR_SHIFT);
    rc = writeReg(ops, seBase + TB376FC_GENI_M_CMD0, cmd);
    if (rc != TB376FC_DISP_OK) {
        return rc;
    }
    doDsb(ops);

    for (uint32_t iter = 0u; iter < 2000u; ++iter) {
        uint32_t irq = 0u;
        rc = readReg(ops, seBase + TB376FC_GENI_M_IRQ_STATUS, &irq);
        if (rc != TB376FC_DISP_OK) {
            return rc;
        }
        if ((irq & TB376FC_GENI_M_IRQ_I2C_NACK) != 0u) {
            geniI2cCancel(ops, seBase);
            return TB376FC_DISP_ERR_I2C_NACK;
        }
        if ((irq & TB376FC_GENI_M_IRQ_ERRORS) != 0u) {
            geniI2cCancel(ops, seBase);
            return TB376FC_DISP_ERR_I2C_PROTO;
        }
        if ((irq & (TB376FC_GENI_M_IRQ_CMD_DONE | TB376FC_GENI_M_IRQ_RX_LAST | TB376FC_GENI_M_IRQ_RX_WM)) != 0u) {
            uint32_t rxStatus = 0u;
            uint32_t rxWord = 0u;
            if (readReg(ops, seBase + TB376FC_GENI_RX_FIFO_STATUS, &rxStatus) == TB376FC_DISP_OK &&
                ((rxStatus & 0x01ffffffu) != 0u || (irq & TB376FC_GENI_M_IRQ_CMD_DONE) != 0u)) {
                rc = readReg(ops, seBase + TB376FC_GENI_RX_FIFO0, &rxWord);
                if (rc != TB376FC_DISP_OK) {
                    return rc;
                }
                *outVal = static_cast<uint8_t>(rxWord & 0xffu);
                (void)writeReg(ops, seBase + TB376FC_GENI_M_IRQ_CLEAR, irq);
                doDsb(ops);
                return TB376FC_DISP_OK;
            }
        }
        doUdelay(ops, 10u);
    }

    geniI2cCancel(ops, seBase);
    return TB376FC_DISP_ERR_I2C_TIMEOUT;
}

static int geniI2cWriteReg8(
    const Tb376fcDisplayOps *ops,
    uint64_t seBase,
    uint8_t slaveAddr7,
    uint8_t regAddr,
    uint8_t val) {
    const uint8_t payload[2] = { regAddr, val };
    return geniI2cWriteBytes(ops, seBase, slaveAddr7, payload, 2u, false);
}

static inline uint64_t makeLpaeLeafAttrs(bool useWriteBackAttr) {
    // Stage-1 AArch64 LPAE descriptor attributes:
    // - AP[2:1] = 0b11 (AP_RDONLY | AP_UNPRIV): Read-Only for BOTH unprivileged (EL0, DPU DMA default)
    //   and privileged (EL1) transactions; strictly blocks all DMA writes.
    // - AttrIndx = 0 (WB coherent, SH=3 Inner Shareable) or 1 (Normal NC, SH=2 Outer Shareable)
    // - AF = 1 (bit 10), UXN|PXN = 0b11 (bits 54:53)
    const uint64_t attrIdx = useWriteBackAttr ? UINT64_C(0) : UINT64_C(1);
    const uint64_t sh = useWriteBackAttr ? UINT64_C(3) : UINT64_C(2);
    return (attrIdx << 2) |
           (UINT64_C(3) << 6) |   // AP[2:1] = EL1 RO + EL0 RO (unprivileged DPU DMA)
           (sh << 8) |
           (UINT64_C(1) << 10) |  // AF = 1
           (UINT64_C(3) << 53);   // PXN | UXN
}

}  // namespace

// ============================================================================
// Pure Core Implementation (Host Test + XNU Kernel)
// ============================================================================

extern "C" bool tb376fcDisplayOverlapsRdump(uint64_t physBase, uint64_t bytes) {
    if (bytes == 0ull) {
        return false;
    }
    if (physBase > UINT64_MAX - bytes) {
        return true;
    }
    const uint64_t end = physBase + bytes;
    return (physBase < TB376FC_DISP_RDUMP_END) && (end > TB376FC_DISP_RDUMP_BEGIN);
}

extern "C" int tb376fcDisplayValidateFbRange(
    uint64_t physBase,
    uint32_t width,
    uint32_t height,
    uint32_t stride,
    uint64_t regionBytes,
    uint32_t smmuOasBits,
    bool allowInsideUefiWindow) {
    if (width != TB376FC_FULL_FB_WIDTH || height != TB376FC_FULL_FB_HEIGHT) {
        return TB376FC_DISP_ERR_FB_GEOMETRY;
    }
    if (stride < TB376FC_FULL_FB_STRIDE || (stride & 3u) != 0u || stride > 0xffffu) {
        return TB376FC_DISP_ERR_FB_GEOMETRY;
    }
    const uint64_t requiredBytes = static_cast<uint64_t>(height) * static_cast<uint64_t>(stride);
    if (requiredBytes < TB376FC_FULL_FB_BYTES || regionBytes < requiredBytes) {
        return TB376FC_DISP_ERR_FB_GEOMETRY;
    }
    if (regionBytes > TB376FC_RELOC_FB_WINDOW_BYTES) {
        return TB376FC_DISP_ERR_FB_BOUNDS;
    }
    if ((physBase & (TB376FC_PAGE_SIZE_4K - 1ull)) != 0ull ||
        (regionBytes & (TB376FC_PAGE_SIZE_4K - 1ull)) != 0ull) {
        return TB376FC_DISP_ERR_FB_BOUNDS;
    }
    if (physBase == 0ull || physBase > UINT64_MAX - regionBytes) {
        return TB376FC_DISP_ERR_FB_BOUNDS;
    }
    if (tb376fcDisplayOverlapsRdump(physBase, regionBytes)) {
        return TB376FC_DISP_ERR_RDUMP_OVERLAP;
    }

    const uint64_t end = physBase + regionBytes;
    const uint64_t minPa = allowInsideUefiWindow ? TB376FC_HIGH_DRAM_BASE : TB376FC_M6_UEFI_END;
    if (physBase < minPa || end > TB376FC_HIGH_DRAM_RESV_FLOOR) {
        return TB376FC_DISP_ERR_FB_BOUNDS;
    }

    if (smmuOasBits < 36u) {
        return TB376FC_DISP_ERR_SMMU_WIDTH;
    }
    uint64_t dmaLimit = TB376FC_DMA_36BIT_LIMIT;
    if (smmuOasBits < 64u) {
        const uint64_t oasLimit = UINT64_C(1) << smmuOasBits;
        if (oasLimit < dmaLimit) {
            dmaLimit = oasLimit;
        }
    }
    if (end > dmaLimit) {
        return TB376FC_DISP_ERR_SMMU_WIDTH;
    }

    return TB376FC_DISP_OK;
}

extern "C" int tb376fcDisplayProbeReadOnly(
    const Tb376fcDisplayOps *ops,
    Tb376fcDpuProbeResult *out) {
    if (!ops || !ops->read32 || !out) {
        return TB376FC_DISP_ERR_ARG;
    }

    // Structural read-only barrier: construct a local ops struct with write32 = nullptr
    // so NO helper called during Mode 1 can ever issue an MMIO write.
    Tb376fcDisplayOps roOps = *ops;
    roOps.write32 = nullptr;

    zeroBytes(out, sizeof(*out));
    out->activeCtlIdx = -1;
    out->smmu.displayUnsecSmrSlot = -1;
    out->smmu.displayUnsecBank = -1;
    out->smmu.displaySecSmrSlot = -1;
    out->smmu.displaySecBank = -1;

    // 1. Snapshot DISPCC clocks & MDSS core GDSC before touching MDSS MMIO.
    if (readReg(&roOps, TB376FC_DISPCC_BASE + TB376FC_DISPCC_MDSS_CORE_GDSCR, &out->dispcc.coreGdscr) != TB376FC_DISP_OK ||
        readReg(&roOps, TB376FC_DISPCC_BASE + TB376FC_DISPCC_MDSS_MDP_CBCR, &out->dispcc.mdpCbcr) != TB376FC_DISP_OK ||
        readReg(&roOps, TB376FC_DISPCC_BASE + TB376FC_DISPCC_MDSS_AHB_CBCR, &out->dispcc.ahbCbcr) != TB376FC_DISP_OK) {
        out->status = TB376FC_DISP_ERR_MMIO;
        return out->status;
    }

    out->dispcc.coreGdsOn = (out->dispcc.coreGdscr & TB376FC_DISPCC_GDSCR_PWR_ON) != 0u;
    out->dispcc.mdpClkRunning =
        ((out->dispcc.mdpCbcr & TB376FC_DISPCC_CBCR_CLK_EN) != 0u) &&
        ((out->dispcc.mdpCbcr & TB376FC_DISPCC_CBCR_CLK_OFF) == 0u);
    out->dispcc.ahbClkRunning =
        ((out->dispcc.ahbCbcr & TB376FC_DISPCC_CBCR_CLK_EN) != 0u) &&
        ((out->dispcc.ahbCbcr & TB376FC_DISPCC_CBCR_CLK_OFF) == 0u);
    out->dispcc.clocksReady =
        out->dispcc.coreGdsOn && out->dispcc.mdpClkRunning && out->dispcc.ahbClkRunning;

    if (!out->dispcc.clocksReady) {
        out->status = TB376FC_DISP_ERR_CLOCKS_OFF;
        return out->status;
    }

    // 2. MDSS / MDP HW revision.
    if (readReg(&roOps, TB376FC_MDSS_BASE + TB376FC_MDSS_HW_VERSION_OFF, &out->mdssHwVersion) != TB376FC_DISP_OK ||
        readReg(&roOps, TB376FC_MDSS_BASE + TB376FC_MDP_TOP_OFF, &out->mdpTopVersion) != TB376FC_DISP_OK) {
        out->status = TB376FC_DISP_ERR_MMIO;
        return out->status;
    }

    // 3. CTL0..CTL3 active layers, flush state, and CTL_FETCH_PIPE_ACTIVE.
    for (uint32_t c = 0u; c < TB376FC_DPU_CTL_COUNT; ++c) {
        Tb376fcDpuCtlSnapshot *ctl = &out->ctl[c];
        ctl->index = c;
        ctl->mdssOffset = TB376FC_CTL0_OFF + (c * TB376FC_CTL_STRIDE);
        const uint64_t base = TB376FC_MDSS_BASE + ctl->mdssOffset;
        for (uint32_t l = 0u; l < 5u; ++l) {
            if (readReg(&roOps, base + (l * 4u), &ctl->layer[l]) != TB376FC_DISP_OK) {
                out->status = TB376FC_DISP_ERR_MMIO;
                return out->status;
            }
        }
        if (readReg(&roOps, base + TB376FC_CTL_TOP, &ctl->top) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_CTL_FLUSH, &ctl->flush) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_CTL_ACTIVE, &ctl->ctlActive) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_CTL_FETCH_PIPE_ACTIVE, &ctl->fetchPipeActive) != TB376FC_DISP_OK) {
            out->status = TB376FC_DISP_ERR_MMIO;
            return out->status;
        }
    }

    // Select active primary CTL (prefer CTL0 if active, else first active CTL).
    if (out->ctl[0].fetchPipeActive != 0u || out->ctl[0].ctlActive != 0u) {
        out->activeCtlIdx = 0;
    } else {
        for (uint32_t c = 1u; c < TB376FC_DPU_CTL_COUNT; ++c) {
            if (out->ctl[c].fetchPipeActive != 0u) {
                out->activeCtlIdx = static_cast<int32_t>(c);
                break;
            }
        }
        if (out->activeCtlIdx < 0) {
            for (uint32_t c = 1u; c < TB376FC_DPU_CTL_COUNT; ++c) {
                if (out->ctl[c].ctlActive != 0u) {
                    out->activeCtlIdx = static_cast<int32_t>(c);
                    break;
                }
            }
        }
    }

    // 4. Snapshot all 7 SM8735 SSPP pipes (VIG0, VIG1, DMA0..DMA4).
    const uint32_t fetchActive =
        (out->activeCtlIdx >= 0) ? out->ctl[out->activeCtlIdx].fetchPipeActive : 0u;
    for (uint32_t p = 0u; p < TB376FC_DPU_SSPP_COUNT; ++p) {
        const SsppDesc *desc = &kSm8735SsppTable[p];
        Tb376fcDpuSsppSnapshot *s = &out->sspp[p];
        s->index = desc->index;
        s->mdssOffset = desc->mdssOffset;
        s->flushBit = desc->flushBit;
        s->activeBit = desc->activeBit;
        s->isVig = desc->isVig;

        const uint64_t base = TB376FC_MDSS_BASE + desc->mdssOffset;
        if (readReg(&roOps, base + TB376FC_SSPP_SRC_SIZE, &s->srcSize) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_SSPP_SRC_IMG_SIZE, &s->srcImgSize) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_SSPP_SRC_XY, &s->srcXy) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_SSPP_OUT_SIZE, &s->outSize) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_SSPP_OUT_XY, &s->outXy) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_SSPP_SRC0_ADDR, &s->src0Addr) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_SSPP_SRC_YSTRIDE0, &s->srcYStride0) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_SSPP_SRC_FORMAT, &s->srcFormat) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_SSPP_SRC_UNPACK_PATTERN, &s->srcUnpackPattern) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_SSPP_SRC_OP_MODE, &s->srcOpMode) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_SSPP_FETCH_CONFIG, &s->fetchConfig) != TB376FC_DISP_OK) {
            out->status = TB376FC_DISP_ERR_MMIO;
            return out->status;
        }

        if ((fetchActive & (1u << desc->activeBit)) != 0u) {
            s->active = true;
            out->activePipeMask |= (1u << p);
            out->activePipeFlushMask |= (1u << desc->flushBit);
        }
    }

    // Fallback discovery if CTL_FETCH_PIPE_ACTIVE is zero on firmware handoff.
    if (out->activePipeMask == 0u) {
        for (uint32_t p = 0u; p < TB376FC_DPU_SSPP_COUNT; ++p) {
            Tb376fcDpuSsppSnapshot *s = &out->sspp[p];
            if (s->src0Addr != 0u && s->srcSize != 0u && s->outSize != 0u) {
                s->active = true;
                out->activePipeMask |= (1u << p);
                out->activePipeFlushMask |= (1u << s->flushBit);
                out->discoveredFromFallback = true;
            }
        }
        if (out->activePipeMask != 0u && out->activeCtlIdx < 0) {
            out->activeCtlIdx = 0;
        }
    }

    // Verify ABL active splash scanout geometry (3504x2190 @ 0xfc800000 inside splash_region).
    bool allPipesInSplash = (out->activePipeMask != 0u);
    uint32_t totalOutW = 0u;
    uint32_t maxOutH = 0u;
    for (uint32_t p = 0u; p < TB376FC_DPU_SSPP_COUNT; ++p) {
        const Tb376fcDpuSsppSnapshot *s = &out->sspp[p];
        if (!s->active) {
            continue;
        }
        const uint32_t outW = s->outSize & 0xffffu;
        const uint32_t outH = (s->outSize >> 16) & 0xffffu;
        totalOutW += outW;
        if (outH > maxOutH) {
            maxOutH = outH;
        }
        const uint64_t addr64 = static_cast<uint64_t>(s->src0Addr);
        const uint32_t stride0 = s->srcYStride0 & 0xffffu;
        if (addr64 < TB376FC_ABL_SPLASH_BASE ||
            addr64 >= (TB376FC_ABL_SPLASH_BASE + TB376FC_ABL_SPLASH_RESV_SIZE) ||
            stride0 < TB376FC_FULL_FB_STRIDE) {
            allPipesInSplash = false;
        }
    }
    out->activeTotalOutWidth = totalOutW;
    out->activeMaxOutHeight = maxOutH;
    out->ablSplashVerified =
        allPipesInSplash &&
        (totalOutW == TB376FC_FULL_FB_WIDTH) &&
        (maxOutH == TB376FC_FULL_FB_HEIGHT);

    // 5. Snapshot INTF1 (DSI0) & INTF2 (DSI1) timing engines.
    const uint32_t intfOffsets[2] = { TB376FC_INTF1_OFF, TB376FC_INTF2_OFF };
    for (uint32_t i = 0u; i < TB376FC_DPU_DSI_INTF_COUNT; ++i) {
        Tb376fcDpuIntfSnapshot *intf = &out->intf[i];
        intf->index = i + 1u;
        intf->mdssOffset = intfOffsets[i];
        const uint64_t base = TB376FC_MDSS_BASE + intf->mdssOffset;
        if (readReg(&roOps, base + TB376FC_INTF_TIMING_ENGINE_EN, &intf->timingEn) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_INTF_FRAME_COUNT, &intf->frameCount) != TB376FC_DISP_OK ||
            readReg(&roOps, base + TB376FC_INTF_LINE_COUNT, &intf->lineCount) != TB376FC_DISP_OK) {
            out->status = TB376FC_DISP_ERR_MMIO;
            return out->status;
        }
        intf->lineCount &= 0xffffu;
    }

    // 6. Snapshot dual-DSI controllers (DSI0 @ 0xae94000, DSI1 @ 0xae96000).
    const uint64_t dsiBases[2] = { TB376FC_DSI0_CTRL_BASE, TB376FC_DSI1_CTRL_BASE };
    for (uint32_t i = 0u; i < TB376FC_DPU_DSI_INTF_COUNT; ++i) {
        Tb376fcDsiCtrlSnapshot *dsi = &out->dsi[i];
        dsi->index = i;
        dsi->physBase = dsiBases[i];
        if (readReg(&roOps, dsi->physBase + TB376FC_DSI_REG_CTRL, &dsi->ctrl) != TB376FC_DISP_OK ||
            readReg(&roOps, dsi->physBase + TB376FC_DSI_REG_STATUS, &dsi->status) != TB376FC_DISP_OK ||
            readReg(&roOps, dsi->physBase + TB376FC_DSI_REG_VIDEO_MODE_CTRL, &dsi->videoModeCtrl) != TB376FC_DISP_OK ||
            readReg(&roOps, dsi->physBase + TB376FC_DSI_REG_INT_CTRL, &dsi->intCtrl) != TB376FC_DISP_OK ||
            readReg(&roOps, dsi->physBase + TB376FC_DSI_REG_CLK_CTRL, &dsi->clkCtrl) != TB376FC_DISP_OK) {
            out->status = TB376FC_DISP_ERR_MMIO;
            return out->status;
        }
        dsi->ctrlEnabled = (dsi->ctrl & TB376FC_DSI_CTRL_EN_BIT) != 0u;
        dsi->videoModeEnabled = (dsi->ctrl & TB376FC_DSI_CTRL_VIDEO_MODE_BIT) != 0u;
        dsi->cmdModeEnabled = (dsi->ctrl & TB376FC_DSI_CTRL_CMD_MODE_BIT) != 0u;
    }

    // 7. Snapshot APPS_SMMU display context banks (SID 0x800 mask 0x02, SID 0x801).
    Tb376fcDispSmmuSnapshot *smmu = &out->smmu;
    if (readReg(&roOps, TB376FC_APPS_SMMU_BASE + TB376FC_SMMU_GR0_sCR0, &smmu->scr0) != TB376FC_DISP_OK ||
        readReg(&roOps, TB376FC_APPS_SMMU_BASE + TB376FC_SMMU_GR0_IDR0, &smmu->idr0) != TB376FC_DISP_OK ||
        readReg(&roOps, TB376FC_APPS_SMMU_BASE + TB376FC_SMMU_GR0_IDR1, &smmu->idr1) != TB376FC_DISP_OK ||
        readReg(&roOps, TB376FC_APPS_SMMU_BASE + TB376FC_SMMU_GR0_IDR2, &smmu->idr2) != TB376FC_DISP_OK ||
        readReg(&roOps, TB376FC_APPS_SMMU_BASE + TB376FC_SMMU_GR0_sGFSR, &smmu->sgfsr) != TB376FC_DISP_OK) {
        out->status = TB376FC_DISP_ERR_MMIO;
        return out->status;
    }

    smmu->numCb = smmu->idr1 & 0xffu;
    smmu->numS2Cb = (smmu->idr1 >> 16) & 0xffu;
    smmu->numSmrg = smmu->idr0 & 0xffu;
    smmu->exids = (smmu->idr0 >> 8) & 1u;
    smmu->useExids = (smmu->exids != 0u && (smmu->scr0 & (1u << 3)) != 0u) ? 1u : 0u;
    smmu->pageShift = (smmu->idr1 & (1u << 31)) ? 16u : 12u;
    smmu->pageSize = UINT64_C(1) << smmu->pageShift;
    smmu->globalPages = 1u << (((smmu->idr1 >> 28) & 0x7u) + 1u);
    smmu->totalBytes = (static_cast<uint64_t>(smmu->globalPages) + static_cast<uint64_t>(smmu->numCb)) * smmu->pageSize;
    smmu->iasBits = decodeSmmuAddrBits(smmu->idr2 & 0xfu);
    smmu->oasBits = decodeSmmuAddrBits((smmu->idr2 >> 4) & 0xfu);
    smmu->ubsBits = decodeSmmuAddrBits((smmu->idr2 >> 8) & 0xfu);
    smmu->boundsOk =
        (smmu->numCb > 0u) &&
        (smmu->numCb <= 255u) &&
        (smmu->numS2Cb <= smmu->numCb) &&
        (smmu->numSmrg > 0u) &&
        (static_cast<uint64_t>(TB376FC_SMMU_GR0_S2CR_BASE) + 4ull * smmu->numSmrg <= TB376FC_APPS_SMMU_SIZE) &&
        (smmu->pageSize + static_cast<uint64_t>(TB376FC_SMMU_GR1_CBA2R_OFF) + 4ull * smmu->numCb <=
         static_cast<uint64_t>(smmu->globalPages) * smmu->pageSize) &&
        (smmu->totalBytes <= TB376FC_APPS_SMMU_SIZE);
    smmu->highDramCovered = (smmu->iasBits >= 36u) && (smmu->oasBits >= 36u) && (smmu->ubsBits >= 36u);
    smmu->sgfsrClean = (smmu->sgfsr == 0u);

    if (smmu->boundsOk) {
        for (uint32_t slot = 0u; slot < smmu->numSmrg; ++slot) {
            uint32_t smr = 0u;
            uint32_t s2cr = 0u;
            if (readReg(&roOps, TB376FC_APPS_SMMU_BASE + TB376FC_SMMU_GR0_SMR_BASE + 4ull * slot, &smr) != TB376FC_DISP_OK ||
                readReg(&roOps, TB376FC_APPS_SMMU_BASE + TB376FC_SMMU_GR0_S2CR_BASE + 4ull * slot, &s2cr) != TB376FC_DISP_OK) {
                out->status = TB376FC_DISP_ERR_MMIO;
                return out->status;
            }
            const bool valid = smmu->useExids ? ((s2cr & (1u << 10)) != 0u) : ((smr & (1u << 31)) != 0u);
            if (!valid) {
                continue;
            }
            const uint32_t mask = smmu->useExids ? ((smr >> 16) & 0xffffu) : ((smr >> 16) & 0x7fffu);
            const uint32_t id = smmu->useExids ? (smr & 0xffffu) : (smr & 0x7fffu);
            const uint32_t s2crType = (s2cr >> 16) & 0x3u;
            const uint32_t cbndx = s2cr & 0xffu;

            if (((TB376FC_DISP_SMMU_UNSEC_SID ^ id) & ~mask) == 0u && smmu->displayUnsecSmrSlot < 0) {
                smmu->displayUnsecSmrSlot = static_cast<int32_t>(slot);
                smmu->displayUnsecSmr = smr;
                smmu->displayUnsecS2cr = s2cr;
                smmu->displayUnsecS2crType = s2crType;
                if (s2crType == 0u && cbndx < smmu->numCb) {
                    smmu->displayUnsecBank = static_cast<int32_t>(cbndx);
                }
            }
            if (((TB376FC_DISP_SMMU_SEC_SID ^ id) & ~mask) == 0u && smmu->displaySecSmrSlot < 0) {
                smmu->displaySecSmrSlot = static_cast<int32_t>(slot);
                if (s2crType == 0u && cbndx < smmu->numCb) {
                    smmu->displaySecBank = static_cast<int32_t>(cbndx);
                }
            }
        }

        if (smmu->displayUnsecBank >= 0) {
            const uint32_t bank = static_cast<uint32_t>(smmu->displayUnsecBank);
            const uint64_t gr1Base = TB376FC_APPS_SMMU_BASE + smmu->pageSize;
            const uint64_t cbBase =
                TB376FC_APPS_SMMU_BASE + (static_cast<uint64_t>(smmu->globalPages) + bank) * smmu->pageSize;
            if (readReg(&roOps, gr1Base + TB376FC_SMMU_GR1_CBAR_OFF + 4ull * bank, &smmu->cbCbar) != TB376FC_DISP_OK ||
                readReg(&roOps, gr1Base + TB376FC_SMMU_GR1_CBA2R_OFF + 4ull * bank, &smmu->cbCba2r) != TB376FC_DISP_OK ||
                readReg(&roOps, cbBase + TB376FC_SMMU_CB_SCTLR_OFF, &smmu->cbSctlr) != TB376FC_DISP_OK ||
                readReg(&roOps, cbBase + TB376FC_SMMU_CB_TCR_OFF, &smmu->cbTcr) != TB376FC_DISP_OK ||
                readReg(&roOps, cbBase + TB376FC_SMMU_CB_TCR2_OFF, &smmu->cbTcr2) != TB376FC_DISP_OK ||
                readReg(&roOps, cbBase + TB376FC_SMMU_CB_TTBR0_LO_OFF, &smmu->cbTtbr0Lo) != TB376FC_DISP_OK ||
                readReg(&roOps, cbBase + TB376FC_SMMU_CB_TTBR0_HI_OFF, &smmu->cbTtbr0Hi) != TB376FC_DISP_OK ||
                readReg(&roOps, cbBase + TB376FC_SMMU_CB_MAIR0_OFF, &smmu->cbMair0) != TB376FC_DISP_OK ||
                readReg(&roOps, cbBase + TB376FC_SMMU_CB_MAIR1_OFF, &smmu->cbMair1) != TB376FC_DISP_OK ||
                readReg(&roOps, cbBase + TB376FC_SMMU_CB_FSR_OFF, &smmu->cbFsr) != TB376FC_DISP_OK) {
                out->status = TB376FC_DISP_ERR_MMIO;
                return out->status;
            }
            smmu->stage1Enabled = (smmu->cbSctlr & TB376FC_SMMU_CB_SCTLR_M) != 0u;
            smmu->bypassMode = !smmu->stage1Enabled;
            smmu->bankFaultClean = ((smmu->cbFsr & TB376FC_SMMU_CB_FSR_FAULT_MASK) == 0u);
        } else if (smmu->displayUnsecSmrSlot >= 0 && smmu->displayUnsecS2crType == 1u) {
            smmu->stage1Enabled = false;
            smmu->bypassMode = true;
            smmu->bankFaultClean = true;
        }
    }

    // 8. Snapshot Backlight hardware state (TLMM GPIO 2 BL_EN + QUPv3_1 SE2 + QUPv3_2 SE9, zero writes).
    if (readReg(&roOps, TB376FC_BL_EN_GPIO_PA + TB376FC_TLMM_REG_CFG, &out->backlight.blEnCfg) != TB376FC_DISP_OK ||
        readReg(&roOps, TB376FC_BL_EN_GPIO_PA + TB376FC_TLMM_REG_IN_OUT, &out->backlight.blEnInOut) != TB376FC_DISP_OK ||
        probeGeniI2cBusReadOnly(&roOps, TB376FC_BL_LEFT_I2C_BASE, &out->backlight.leftBus) != TB376FC_DISP_OK ||
        probeGeniI2cBusReadOnly(&roOps, TB376FC_BL_RIGHT_I2C_BASE, &out->backlight.rightBus) != TB376FC_DISP_OK) {
        out->status = TB376FC_DISP_ERR_MMIO;
        return out->status;
    }

    out->backlight.blEnOutputEnable = (out->backlight.blEnCfg & TB376FC_TLMM_CFG_OE_BIT) != 0u;
    out->backlight.blEnHigh =
        out->backlight.blEnOutputEnable
            ? ((out->backlight.blEnInOut & TB376FC_TLMM_OUT_BIT) != 0u)
            : ((out->backlight.blEnInOut & TB376FC_TLMM_IN_BIT) != 0u);
    out->backlight.hardwareReady =
        out->backlight.blEnHigh &&
        out->backlight.leftBus.readyForFifoI2c &&
        out->backlight.rightBus.readyForFifoI2c;

    out->status = TB376FC_DISP_OK;
    return out->status;
}

extern "C" int tb376fcDisplayBuildSmmuTables(
    const Tb376fcSmmuPageTableBuf *ptBuf,
    uint32_t relocIova,
    uint64_t targetFbPa,
    uint64_t targetWindowBytes,
    bool useWriteBackAttr,
    bool *outUsedL3) {
    if (!ptBuf || !ptBuf->virt || !outUsedL3) {
        return TB376FC_DISP_ERR_ARG;
    }
    *outUsedL3 = false;

    if (ptBuf->phys == 0ull ||
        (ptBuf->phys & (TB376FC_PAGE_SIZE_4K - 1ull)) != 0ull ||
        ptBuf->bytes < TB376FC_SMMU_PT_MIN_2M_BYTES ||
        ptBuf->phys > TB376FC_DMA_36BIT_LIMIT - ptBuf->bytes ||
        tb376fcDisplayOverlapsRdump(ptBuf->phys, ptBuf->bytes)) {
        return TB376FC_DISP_ERR_SMMU_BOUNDS;
    }

    if (relocIova == 0u ||
        (relocIova & static_cast<uint32_t>(TB376FC_BLOCK_SIZE_2M - 1ull)) != 0u ||
        targetWindowBytes < TB376FC_FULL_FB_BYTES ||
        targetWindowBytes > TB376FC_RELOC_FB_WINDOW_BYTES ||
        (targetWindowBytes & (TB376FC_PAGE_SIZE_4K - 1ull)) != 0ull) {
        return TB376FC_DISP_ERR_FB_BOUNDS;
    }

    const uint64_t relocIovaEnd = static_cast<uint64_t>(relocIova) + targetWindowBytes;
    if (relocIovaEnd > UINT64_C(0x100000000)) {
        return TB376FC_DISP_ERR_FB_BOUNDS;
    }
    // Keep relocated IOVA window within a single 1 GiB L1 table slot (no L2 wraparound).
    if (((relocIovaEnd - 1ull) >> 30) != (static_cast<uint64_t>(relocIova) >> 30)) {
        return TB376FC_DISP_ERR_FB_BOUNDS;
    }
    // Relocated IOVA window must not collide with the live ABL splash identity window [0xfc800000, 0xff400000).
    if (static_cast<uint64_t>(relocIova) < TB376FC_ABL_SPLASH_MAP_END &&
        relocIovaEnd > TB376FC_ABL_SPLASH_BASE) {
        return TB376FC_DISP_ERR_FB_BOUNDS;
    }
    if ((targetFbPa & (TB376FC_PAGE_SIZE_4K - 1ull)) != 0ull ||
        tb376fcDisplayOverlapsRdump(targetFbPa, targetWindowBytes)) {
        return TB376FC_DISP_ERR_RDUMP_OVERLAP;
    }

    const bool canUse2MBlocks =
        ((targetFbPa & (TB376FC_BLOCK_SIZE_2M - 1ull)) == 0ull) &&
        ((targetWindowBytes & (TB376FC_BLOCK_SIZE_2M - 1ull)) == 0ull);
    const uint64_t num2MSlots = (targetWindowBytes + TB376FC_BLOCK_SIZE_2M - 1ull) / TB376FC_BLOCK_SIZE_2M;
    const uint64_t requiredPtBytes = canUse2MBlocks
        ? TB376FC_SMMU_PT_MIN_2M_BYTES
        : ((UINT64_C(3) + num2MSlots) * TB376FC_PAGE_SIZE_4K);
    if (ptBuf->bytes < requiredPtBytes) {
        return TB376FC_DISP_ERR_PT_TOO_SMALL;
    }

    zeroBytes(ptBuf->virt, static_cast<size_t>(requiredPtBytes));

    uint8_t *baseVirt = static_cast<uint8_t *>(ptBuf->virt);
    uint64_t *l1 = reinterpret_cast<uint64_t *>(baseVirt);
    uint64_t *l2Reloc = reinterpret_cast<uint64_t *>(baseVirt + TB376FC_PAGE_SIZE_4K);
    uint64_t *l2Splash = reinterpret_cast<uint64_t *>(baseVirt + (2ull * TB376FC_PAGE_SIZE_4K));

    const uint64_t l2RelocPa = ptBuf->phys + TB376FC_PAGE_SIZE_4K;
    const uint64_t l2SplashPa = ptBuf->phys + (2ull * TB376FC_PAGE_SIZE_4K);

    const uint32_t l1IdxSplash = static_cast<uint32_t>(TB376FC_ABL_SPLASH_BASE >> 30); // 3
    const uint32_t l1IdxReloc = relocIova >> 30;                                       // 2 for 0x80000000
    if (l1IdxReloc == l1IdxSplash) {
        // Share a single L2 table when relocIova sits in the same 1 GiB slot as splash.
        l2Splash = l2Reloc;
        l1[l1IdxSplash] = l2RelocPa | UINT64_C(0x3);
    } else {
        l1[l1IdxReloc] = l2RelocPa | UINT64_C(0x3);
        l1[l1IdxSplash] = l2SplashPa | UINT64_C(0x3);
    }

    // 1. Identity-map ABL continuous splash [0xfc800000, 0xff400000) as Read-Only Normal NC
    //    so live video-mode scanout stays glitch-free while Stage-1 SMMU turns on.
    const uint64_t splashBlockAttrs = makeLpaeLeafAttrs(false) | UINT64_C(0x1); // L2 block descriptor
    for (uint64_t pa = TB376FC_ABL_SPLASH_BASE; pa < TB376FC_ABL_SPLASH_MAP_END; pa += TB376FC_BLOCK_SIZE_2M) {
        const uint32_t l2Idx = static_cast<uint32_t>((pa >> 21) & 0x1ffull);
        l2Splash[l2Idx] = (pa & UINT64_C(0x0000ffffffe00000)) | splashBlockAttrs;
    }

    // 2. Map relocated 3504x2190 framebuffer IOVA -> High DRAM targetFbPa (Read-Only).
    const uint64_t relocLeafAttrs = makeLpaeLeafAttrs(useWriteBackAttr);
    if (canUse2MBlocks) {
        for (uint64_t off = 0ull; off < targetWindowBytes; off += TB376FC_BLOCK_SIZE_2M) {
            const uint32_t l2Idx = static_cast<uint32_t>(((static_cast<uint64_t>(relocIova) + off) >> 21) & 0x1ffull);
            const uint64_t pa = targetFbPa + off;
            l2Reloc[l2Idx] = (pa & UINT64_C(0x0000ffffffe00000)) | relocLeafAttrs | UINT64_C(0x1);
        }
        *outUsedL3 = false;
    } else {
        for (uint64_t slot = 0ull; slot < num2MSlots; ++slot) {
            const uint64_t l3Off = (UINT64_C(3) + slot) * TB376FC_PAGE_SIZE_4K;
            uint64_t *l3 = reinterpret_cast<uint64_t *>(baseVirt + l3Off);
            const uint64_t l3Pa = ptBuf->phys + l3Off;
            const uint32_t l2Idx = static_cast<uint32_t>(
                ((static_cast<uint64_t>(relocIova) + slot * TB376FC_BLOCK_SIZE_2M) >> 21) & 0x1ffull);
            l2Reloc[l2Idx] = l3Pa | UINT64_C(0x3);

            for (uint32_t p = 0u; p < 512u; ++p) {
                const uint64_t byteOff = slot * TB376FC_BLOCK_SIZE_2M + static_cast<uint64_t>(p) * TB376FC_PAGE_SIZE_4K;
                if (byteOff >= targetWindowBytes) {
                    break;
                }
                const uint64_t pa = targetFbPa + byteOff;
                l3[p] = (pa & UINT64_C(0x0000fffffffff000)) | relocLeafAttrs | UINT64_C(0x3);
            }
        }
        *outUsedL3 = true;
    }

    return TB376FC_DISP_OK;
}

extern "C" int tb376fcDisplayRelocateScanout(
    const Tb376fcDisplayOps *ops,
    const Tb376fcDpuProbeResult *probe,
    const Tb376fcRelocateConfig *cfg,
    Tb376fcRelocateResult *out) {
    if (!ops || !ops->read32 || !ops->write32 || !probe || !cfg || !out) {
        return TB376FC_DISP_ERR_ARG;
    }

    zeroBytes(out, sizeof(*out));

    if (probe->status != TB376FC_DISP_OK || !probe->dispcc.clocksReady) {
        out->status = TB376FC_DISP_ERR_NOT_PROBED;
        return out->status;
    }
    if (probe->activeCtlIdx < 0 ||
        static_cast<uint32_t>(probe->activeCtlIdx) >= TB376FC_DPU_CTL_COUNT ||
        probe->activePipeMask == 0u ||
        probe->activePipeFlushMask == 0u) {
        out->status = TB376FC_DISP_ERR_NO_ACTIVE_PIPE;
        return out->status;
    }
    if (!probe->smmu.boundsOk) {
        out->status = TB376FC_DISP_ERR_SMMU_BOUNDS;
        return out->status;
    }
    if (!probe->smmu.highDramCovered) {
        out->status = TB376FC_DISP_ERR_SMMU_WIDTH;
        return out->status;
    }
    if (!probe->smmu.sgfsrClean || !probe->smmu.bankFaultClean) {
        out->status = TB376FC_DISP_ERR_SMMU_FAULT;
        return out->status;
    }
    if (probe->smmu.displayUnsecBank < 0 ||
        static_cast<uint32_t>(probe->smmu.displayUnsecBank) >= probe->smmu.numCb) {
        out->status = TB376FC_DISP_ERR_SMMU_NO_BANK;
        return out->status;
    }

    const uint64_t windowBytes =
        (cfg->targetWindowBytes != 0ull) ? cfg->targetWindowBytes : TB376FC_RELOC_FB_WINDOW_BYTES;
    const uint32_t stride = (cfg->stride != 0u) ? cfg->stride : TB376FC_FULL_FB_STRIDE;
    const uint32_t targetIova =
        (cfg->targetIova != 0u) ? cfg->targetIova : TB376FC_RELOC_FB_DEFAULT_IOVA;
    const uint32_t timeoutUs = (cfg->flushTimeoutUs != 0u) ? cfg->flushTimeoutUs : 50000u;

    int rc = tb376fcDisplayValidateFbRange(
        cfg->targetFbPa,
        cfg->width,
        cfg->height,
        stride,
        windowBytes,
        probe->smmu.oasBits,
        cfg->allowInsideUefiWindow);
    if (rc != TB376FC_DISP_OK) {
        out->status = rc;
        return rc;
    }

    // Pre-validate split-pipe SRC0_ADDR offsets BEFORE any SMMU/DPU MMIO writes so
    // an unexpected multi-buffer pipe geometry fails closed with zero hardware mutation.
    uint32_t minActiveSrc0 = 0xffffffffu;
    for (uint32_t p = 0u; p < TB376FC_DPU_SSPP_COUNT; ++p) {
        if ((probe->activePipeMask & (1u << p)) == 0u) {
            continue;
        }
        if (probe->sspp[p].src0Addr < minActiveSrc0) {
            minActiveSrc0 = probe->sspp[p].src0Addr;
        }
    }
    for (uint32_t p = 0u; p < TB376FC_DPU_SSPP_COUNT; ++p) {
        if ((probe->activePipeMask & (1u << p)) == 0u) {
            continue;
        }
        const uint32_t delta = probe->sspp[p].src0Addr - minActiveSrc0;
        if (delta >= stride) {
            out->status = TB376FC_DISP_ERR_FB_GEOMETRY;
            return out->status;
        }
    }

    // Build AArch64 3-level LPAE Stage-1 page tables for the display context bank.
    bool usedL3 = false;
    rc = tb376fcDisplayBuildSmmuTables(
        &cfg->ptBuf,
        targetIova,
        cfg->targetFbPa,
        windowBytes,
        cfg->useWriteBackSmmuAttr,
        &usedL3);
    if (rc != TB376FC_DISP_OK) {
        out->status = rc;
        return rc;
    }
    out->usedL3Pages = usedL3;

    if (ops->cacheClean) {
        ops->cacheClean(ops->ctx, cfg->ptBuf.virt, cfg->ptBuf.phys, cfg->ptBuf.bytes);
    }
    doDsb(ops);

    // Program APPS_SMMU display unsecure context bank for 32-bit IOVA -> 36-bit High DRAM PA.
    const uint32_t bank = static_cast<uint32_t>(probe->smmu.displayUnsecBank);
    const uint64_t gr1Base = TB376FC_APPS_SMMU_BASE + probe->smmu.pageSize;
    const uint64_t cbBase =
        TB376FC_APPS_SMMU_BASE + (static_cast<uint64_t>(probe->smmu.globalPages) + bank) * probe->smmu.pageSize;
    const uint32_t ttbrLo = static_cast<uint32_t>(cfg->ptBuf.phys & 0xffffffffull);
    const uint32_t ttbrHi = static_cast<uint32_t>((cfg->ptBuf.phys >> 32) & 0xffffull);
    const uint32_t tcr2 = TB376FC_SMMU_CB_TCR2_SEP_NONE | encodeSmmuPasize(probe->smmu.oasBits);
    const uint32_t sctlrEnable =
        TB376FC_SMMU_CB_SCTLR_M | TB376FC_SMMU_CB_SCTLR_AFE | TB376FC_SMMU_CB_SCTLR_HUPCF;

    const uint32_t cbarTarget =
        ((probe->smmu.cbCbar & 0x30000u) == TB376FC_SMMU_CBAR_S1_BYPASS_S2)
            ? probe->smmu.cbCbar
            : TB376FC_SMMU_CBAR_S1_BYPASS_S2;
    const uint64_t ttbr64 = cfg->ptBuf.phys & UINT64_C(0x0000ffffffffffff);

    if (probe->smmu.stage1Enabled) {
        // P9 UEFI Stage6 Live Stage-1 Handoff:
        // APPS_SMMU CB2 is ALREADY translating active 60/120 Hz video-mode DPU DMA!
        // 1. Skip writing already-matching CB config regs (avoids CONSTRAINED UNPREDICTABLE).
        // 2. Wait briefly for vertical blanking on INTF1 (if live counter is advancing) so
        //    zero DPU DMA fetches are in flight during the TTBR0 swap.
        // 3. Perform a single-copy atomic 64-bit write to CB_TTBR0 (+0x20), preventing any
        //    torn 32-bit HI/LO intermediate address when switching 0x9e1ff0000 -> 0x8xxxxxxx!
        if ((probe->smmu.cbCba2r != TB376FC_SMMU_CBA2R_VA64 &&
             (rc = writeReg(ops, gr1Base + TB376FC_SMMU_GR1_CBA2R_OFF + 4ull * bank, TB376FC_SMMU_CBA2R_VA64)) != TB376FC_DISP_OK) ||
            (probe->smmu.cbCbar != cbarTarget &&
             (rc = writeReg(ops, gr1Base + TB376FC_SMMU_GR1_CBAR_OFF + 4ull * bank, cbarTarget)) != TB376FC_DISP_OK) ||
            (probe->smmu.cbTcr != TB376FC_SMMU_CB_TCR_36BIT_4K &&
             (rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_TCR_OFF, TB376FC_SMMU_CB_TCR_36BIT_4K)) != TB376FC_DISP_OK) ||
            (probe->smmu.cbTcr2 != tcr2 &&
             (rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_TCR2_OFF, tcr2)) != TB376FC_DISP_OK) ||
            (probe->smmu.cbMair0 != TB376FC_SMMU_CB_MAIR0_DEFAULT &&
             (rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_MAIR0_OFF, TB376FC_SMMU_CB_MAIR0_DEFAULT)) != TB376FC_DISP_OK) ||
            (probe->smmu.cbMair1 != 0u &&
             (rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_MAIR1_OFF, 0u)) != TB376FC_DISP_OK)) {
            out->status = rc;
            return rc;
        }
        // Opportunistic bounded VBlank wait (breaks immediately if line counter is static in host tests).
        uint32_t prevLine = 0xffffffffu;
        uint32_t sameReads = 0u;
        for (uint32_t vb = 0u; vb < 200u; ++vb) {
            uint32_t lineReg = 0u;
            if (readReg(ops, TB376FC_MDSS_BASE + TB376FC_INTF1_OFF + TB376FC_INTF_LINE_COUNT, &lineReg) != TB376FC_DISP_OK) {
                break;
            }
            const uint32_t curLine = lineReg & 0xffffu;
            if (curLine >= TB376FC_FULL_FB_HEIGHT) {
                break;
            }
            if (curLine == prevLine) {
                if (++sameReads >= 4u) {
                    break;
                }
            } else {
                sameReads = 0u;
                prevLine = curLine;
            }
            doUdelay(ops, 50u);
        }
        if ((rc = writeReg64(ops, cbBase + TB376FC_SMMU_CB_TTBR0_LO_OFF, ttbr64)) != TB376FC_DISP_OK) {
            out->status = rc;
            return rc;
        }
    } else {
        if ((rc = writeReg(ops, gr1Base + TB376FC_SMMU_GR1_CBA2R_OFF + 4ull * bank, TB376FC_SMMU_CBA2R_VA64)) != TB376FC_DISP_OK ||
            (rc = writeReg(ops, gr1Base + TB376FC_SMMU_GR1_CBAR_OFF + 4ull * bank, cbarTarget)) != TB376FC_DISP_OK ||
            (rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_TTBR0_LO_OFF, ttbrLo)) != TB376FC_DISP_OK ||
            (rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_TTBR0_HI_OFF, ttbrHi)) != TB376FC_DISP_OK ||
            (rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_TCR_OFF, TB376FC_SMMU_CB_TCR_36BIT_4K)) != TB376FC_DISP_OK ||
            (rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_TCR2_OFF, tcr2)) != TB376FC_DISP_OK ||
            (rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_MAIR0_OFF, TB376FC_SMMU_CB_MAIR0_DEFAULT)) != TB376FC_DISP_OK ||
            (rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_MAIR1_OFF, 0u)) != TB376FC_DISP_OK) {
            out->status = rc;
            return rc;
        }
    }
    doDsb(ops);

    // Invalidate stale context TLB entries before enabling (or after swapping) Stage-1 translation.
    if ((rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_S1_TLBIALL_OFF, 0u)) != TB376FC_DISP_OK) {
        out->status = rc;
        return rc;
    }
    doDsb(ops);
    if ((rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_TLBSYNC_OFF, 0u)) != TB376FC_DISP_OK) {
        out->status = rc;
        return rc;
    }
    bool tlbSynced = false;
    for (uint32_t i = 0u; i < 1000u; ++i) {
        uint32_t tlbSt = 0u;
        if ((rc = readReg(ops, cbBase + TB376FC_SMMU_CB_TLBSTATUS_OFF, &tlbSt)) != TB376FC_DISP_OK) {
            out->status = rc;
            return rc;
        }
        if ((tlbSt & TB376FC_SMMU_CB_TLBSTATUS_SACTIVE) == 0u) {
            tlbSynced = true;
            break;
        }
        doUdelay(ops, 1u);
    }
    if (!tlbSynced) {
        out->status = TB376FC_DISP_ERR_SMMU_FAULT;
        return out->status;
    }

    if ((rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_FSR_OFF, 0xffffffffu)) != TB376FC_DISP_OK) {
        out->status = rc;
        return rc;
    }
    if (!probe->smmu.stage1Enabled || (probe->smmu.cbSctlr & sctlrEnable) != sctlrEnable) {
        if ((rc = writeReg(ops, cbBase + TB376FC_SMMU_CB_SCTLR_OFF, sctlrEnable)) != TB376FC_DISP_OK) {
            out->status = rc;
            return rc;
        }
    }
    doDsb(ops);

    out->programmedBank = bank;
    out->smmuProgrammed = true;

    // Verify SMMU remained fault-free with live ABL splash running through the identity map.
    if ((rc = readReg(ops, TB376FC_APPS_SMMU_BASE + TB376FC_SMMU_GR0_sGFSR, &out->postSmmuSgfsr)) != TB376FC_DISP_OK ||
        (rc = readReg(ops, cbBase + TB376FC_SMMU_CB_FSR_OFF, &out->postSmmuCbFsr)) != TB376FC_DISP_OK) {
        out->status = rc;
        return rc;
    }
    if (out->postSmmuSgfsr != 0u || (out->postSmmuCbFsr & TB376FC_SMMU_CB_FSR_FAULT_MASK) != 0u) {
        out->status = TB376FC_DISP_ERR_SMMU_FAULT;
        return out->status;
    }

    // Snapshot pre-flush INTF1 frame counter.
    (void)readReg(
        ops,
        TB376FC_MDSS_BASE + TB376FC_INTF1_OFF + TB376FC_INTF_FRAME_COUNT,
        &out->preFlushFrameCount);

    // Update active SSPP fetch addresses and plane-0 stride (preserving intra-row split offset).
    for (uint32_t p = 0u; p < TB376FC_DPU_SSPP_COUNT; ++p) {
        if ((probe->activePipeMask & (1u << p)) == 0u) {
            continue;
        }
        const uint64_t pipeBase = TB376FC_MDSS_BASE + probe->sspp[p].mdssOffset;
        const uint32_t delta = probe->sspp[p].src0Addr - minActiveSrc0;
        const uint32_t pipeIova = targetIova + delta;
        const uint32_t newStrideReg = (probe->sspp[p].srcYStride0 & 0xffff0000u) | (stride & 0xffffu);
        if ((rc = writeReg(ops, pipeBase + TB376FC_SSPP_SRC0_ADDR, pipeIova)) != TB376FC_DISP_OK ||
            (rc = writeReg(ops, pipeBase + TB376FC_SSPP_SRC_YSTRIDE0, newStrideReg)) != TB376FC_DISP_OK) {
            out->status = rc;
            return rc;
        }
        out->updatedPipeMask |= (1u << p);
    }
    doDsb(ops);

    // Trigger CTL_FLUSH for the active SSPP pipes and poll for vsync-safe hardware latch.
    const uint64_t ctlFlushPa =
        TB376FC_MDSS_BASE + probe->ctl[probe->activeCtlIdx].mdssOffset + TB376FC_CTL_FLUSH;
    out->flushMask = probe->activePipeFlushMask;
    if ((rc = writeReg(ops, ctlFlushPa, out->flushMask)) != TB376FC_DISP_OK) {
        out->status = rc;
        return rc;
    }
    doDsb(ops);

    const uint32_t stepUs = 100u;
    const uint32_t maxIters = (timeoutUs + stepUs - 1u) / stepUs;
    for (uint32_t iter = 0u; iter <= maxIters; ++iter) {
        uint32_t flushVal = 0u;
        if ((rc = readReg(ops, ctlFlushPa, &flushVal)) != TB376FC_DISP_OK) {
            out->status = rc;
            return rc;
        }
        out->postFlushCtlReg = flushVal;
        out->latchWaitUs = iter * stepUs;
        if ((flushVal & out->flushMask) == 0u) {
            out->flushLatched = true;
            break;
        }
        if (iter < maxIters) {
            doUdelay(ops, stepUs);
        }
    }

    (void)readReg(
        ops,
        TB376FC_MDSS_BASE + TB376FC_INTF1_OFF + TB376FC_INTF_FRAME_COUNT,
        &out->postFlushFrameCount);
    (void)readReg(ops, TB376FC_APPS_SMMU_BASE + TB376FC_SMMU_GR0_sGFSR, &out->postSmmuSgfsr);
    (void)readReg(ops, cbBase + TB376FC_SMMU_CB_FSR_OFF, &out->postSmmuCbFsr);

    if (!out->flushLatched) {
        out->status = TB376FC_DISP_ERR_CTL_FLUSH_TIMEOUT;
        return out->status;
    }
    if (out->postSmmuSgfsr != 0u || (out->postSmmuCbFsr & TB376FC_SMMU_CB_FSR_FAULT_MASK) != 0u) {
        out->status = TB376FC_DISP_ERR_SMMU_FAULT;
        return out->status;
    }

    out->relocatedFbPa = cfg->targetFbPa;
    out->relocatedIova = targetIova;
    out->status = TB376FC_DISP_OK;
    return TB376FC_DISP_OK;
}

extern "C" uint32_t tb376fcBacklightClampLevel(uint32_t rawLevel, bool allowZero) {
    if (rawLevel == 0u) {
        return allowZero ? 0u : TB376FC_BL_MIN_ACTIVE_LEVEL;
    }
    if (rawLevel < TB376FC_BL_MIN_ACTIVE_LEVEL) {
        return TB376FC_BL_MIN_ACTIVE_LEVEL;
    }
    if (rawLevel > TB376FC_BL_MAX_LEVEL) {
        return TB376FC_BL_MAX_LEVEL;
    }
    return rawLevel;
}

extern "C" uint32_t tb376fcBacklightScaleLevel(uint32_t clampedLevel, bool hbmEnabled) {
    if (clampedLevel > TB376FC_BL_MAX_LEVEL) {
        clampedLevel = TB376FC_BL_MAX_LEVEL;
    }
    if (hbmEnabled) {
        return clampedLevel;
    }
    // Matches stock TB376FC msm_drm.ko (AW99706 / SY7758 / JW1168): (lvl * 41) / 55.
    return (clampedLevel * TB376FC_BL_SCALE_NUM) / TB376FC_BL_SCALE_DEN;
}

extern "C" int tb376fcBacklightEncodeRegs(
    Tb376fcBacklightChipKind chip,
    uint32_t level,
    bool hbmEnabled,
    uint8_t outRegs[2],
    uint8_t outVals[2]) {
    if (!outRegs || !outVals) {
        return TB376FC_DISP_ERR_ARG;
    }
    const BacklightChipDesc *desc = findChipDesc(chip);
    if (!desc) {
        return TB376FC_DISP_ERR_BL_NO_CHIP;
    }
    const uint32_t clamped = tb376fcBacklightClampLevel(level, true);
    const uint32_t encoded = tb376fcBacklightScaleLevel(clamped, hbmEnabled);
    const uint8_t msb = static_cast<uint8_t>((encoded >> 8) & 0x0fu);
    const uint8_t lsb = static_cast<uint8_t>(encoded & 0xffu);

    outRegs[0] = desc->reg0;
    outRegs[1] = desc->reg1;
    if (desc->reg0IsMsb) {
        outVals[0] = msb;
        outVals[1] = lsb;
    } else {
        outVals[0] = lsb;
        outVals[1] = msb;
    }
    return TB376FC_DISP_OK;
}

extern "C" uint32_t tb376fcBacklightDecodeRegs(
    Tb376fcBacklightChipKind chip,
    uint8_t val0,
    uint8_t val1) {
    const BacklightChipDesc *desc = findChipDesc(chip);
    if (!desc) {
        return 0u;
    }
    if (desc->reg0IsMsb) {
        return (static_cast<uint32_t>(val0 & 0x0fu) << 8) | static_cast<uint32_t>(val1);
    }
    return (static_cast<uint32_t>(val1 & 0x0fu) << 8) | static_cast<uint32_t>(val0);
}

extern "C" uint32_t tb376fcBacklightNits1616ToLevel(int32_t nits1616) {
    if (nits1616 <= 0) {
        return 0u;
    }
    const uint64_t maxNits1616 = static_cast<uint64_t>(TB376FC_BL_MAX_NITS) << 16;
    const uint64_t val = static_cast<uint64_t>(nits1616);
    if (val >= maxNits1616) {
        return TB376FC_BL_MAX_LEVEL;
    }
    const uint64_t scaled = (val * TB376FC_BL_MAX_LEVEL + (maxNits1616 / 2ull)) / maxNits1616;
    return tb376fcBacklightClampLevel(static_cast<uint32_t>(scaled), false);
}

extern "C" uint32_t tb376fcBacklightLevelToMilliNits(uint32_t level) {
    if (level == 0u) {
        return 0u;
    }
    if (level > TB376FC_BL_MAX_LEVEL) {
        level = TB376FC_BL_MAX_LEVEL;
    }
    const uint64_t maxMilliNits = static_cast<uint64_t>(TB376FC_BL_MAX_NITS) * 1000ull;
    const uint64_t minMilliNits = static_cast<uint64_t>(TB376FC_BL_MIN_NITS) * 1000ull;
    const uint64_t mn = (static_cast<uint64_t>(level) * maxMilliNits) / TB376FC_BL_MAX_LEVEL;
    return static_cast<uint32_t>((mn < minMilliNits) ? minMilliNits : mn);
}

extern "C" int tb376fcBacklightProbeDevices(
    const Tb376fcDisplayOps *ops,
    const Tb376fcDpuProbeResult *probe,
    Tb376fcBacklightState *state) {
    if (!ops || !ops->read32 || !ops->write32 || !probe || !state) {
        return TB376FC_DISP_ERR_ARG;
    }
    zeroBytes(state, sizeof(*state));

    if (probe->status != TB376FC_DISP_OK || !probe->backlight.hardwareReady) {
        return TB376FC_DISP_ERR_BL_NOT_READY;
    }

    for (size_t i = 0; i < (sizeof(kBacklightChipTable) / sizeof(kBacklightChipTable[0])); ++i) {
        const BacklightChipDesc *desc = &kBacklightChipTable[i];
        uint8_t idL = 0u;
        uint8_t idR = 0u;
        const int rcL = geniI2cReadReg8(ops, TB376FC_BL_LEFT_I2C_BASE, desc->i2cAddr, desc->idReg, &idL);
        const int rcR = geniI2cReadReg8(ops, TB376FC_BL_RIGHT_I2C_BASE, desc->i2cAddr, desc->idReg, &idR);
        if (rcL == TB376FC_DISP_OK && rcR == TB376FC_DISP_OK &&
            idL == desc->expectedId && idR == desc->expectedId) {
            uint8_t v0 = 0u;
            uint8_t v1 = 0u;
            if (geniI2cReadReg8(ops, TB376FC_BL_LEFT_I2C_BASE, desc->i2cAddr, desc->reg0, &v0) == TB376FC_DISP_OK &&
                geniI2cReadReg8(ops, TB376FC_BL_LEFT_I2C_BASE, desc->i2cAddr, desc->reg1, &v1) == TB376FC_DISP_OK) {
                state->hwEncodedLevel = tb376fcBacklightDecodeRegs(desc->kind, v0, v1);
                // Invert normal 41/55 scale for logical currentLevel estimate (clamped).
                const uint32_t est = (state->hwEncodedLevel * TB376FC_BL_SCALE_DEN) / TB376FC_BL_SCALE_NUM;
                state->currentLevel = (est > TB376FC_BL_MAX_LEVEL) ? TB376FC_BL_MAX_LEVEL : est;
            }
            state->chip = desc->kind;
            state->i2cAddr = desc->i2cAddr;
            state->leftChipId = idL;
            state->rightChipId = idR;
            state->ready = true;
            return TB376FC_DISP_OK;
        }
    }

    return TB376FC_DISP_ERR_BL_NO_CHIP;
}

extern "C" int tb376fcBacklightSetLevel(
    const Tb376fcDisplayOps *ops,
    Tb376fcBacklightState *state,
    uint32_t level,
    bool hbmEnabled) {
    if (!ops || !ops->read32 || !ops->write32 || !state) {
        return TB376FC_DISP_ERR_ARG;
    }
    if (!state->ready || state->chip == TB376FC_BL_CHIP_NONE) {
        return TB376FC_DISP_ERR_NOT_PROBED;
    }

    uint8_t regs[2] = { 0u, 0u };
    uint8_t vals[2] = { 0u, 0u };
    int rc = tb376fcBacklightEncodeRegs(state->chip, level, hbmEnabled, regs, vals);
    if (rc != TB376FC_DISP_OK) {
        state->errorCount += 1u;
        return rc;
    }

    // Write LEFT (QUPv3_1 SE2) and RIGHT (QUPv3_2 SE9) backlight controllers symmetrically.
    rc = geniI2cWriteReg8(ops, TB376FC_BL_LEFT_I2C_BASE, state->i2cAddr, regs[0], vals[0]);
    if (rc == TB376FC_DISP_OK) {
        rc = geniI2cWriteReg8(ops, TB376FC_BL_LEFT_I2C_BASE, state->i2cAddr, regs[1], vals[1]);
    }
    if (rc == TB376FC_DISP_OK) {
        rc = geniI2cWriteReg8(ops, TB376FC_BL_RIGHT_I2C_BASE, state->i2cAddr, regs[0], vals[0]);
    }
    if (rc == TB376FC_DISP_OK) {
        rc = geniI2cWriteReg8(ops, TB376FC_BL_RIGHT_I2C_BASE, state->i2cAddr, regs[1], vals[1]);
    }

    if (rc != TB376FC_DISP_OK) {
        state->errorCount += 1u;
        return rc;
    }

    const uint32_t clamped = tb376fcBacklightClampLevel(level, true);
    state->currentLevel = clamped;
    state->hwEncodedLevel = tb376fcBacklightScaleLevel(clamped, hbmEnabled);
    state->hbmEnabled = hbmEnabled;
    state->writeCount += 1u;
    return TB376FC_DISP_OK;
}

extern "C" int tb376fcBacklightGetLevel(
    const Tb376fcDisplayOps *ops,
    Tb376fcBacklightState *state,
    uint32_t *outLevel) {
    if (!ops || !ops->read32 || !ops->write32 || !state || !outLevel) {
        return TB376FC_DISP_ERR_ARG;
    }
    if (!state->ready || state->chip == TB376FC_BL_CHIP_NONE) {
        return TB376FC_DISP_ERR_NOT_PROBED;
    }
    const BacklightChipDesc *desc = findChipDesc(state->chip);
    if (!desc) {
        return TB376FC_DISP_ERR_BL_NO_CHIP;
    }

    uint8_t v0 = 0u;
    uint8_t v1 = 0u;
    int rc = geniI2cReadReg8(ops, TB376FC_BL_LEFT_I2C_BASE, state->i2cAddr, desc->reg0, &v0);
    if (rc == TB376FC_DISP_OK) {
        rc = geniI2cReadReg8(ops, TB376FC_BL_LEFT_I2C_BASE, state->i2cAddr, desc->reg1, &v1);
    }
    if (rc != TB376FC_DISP_OK) {
        state->errorCount += 1u;
        return rc;
    }

    const uint32_t decoded = tb376fcBacklightDecodeRegs(state->chip, v0, v1);
    state->hwEncodedLevel = decoded;
    const uint32_t expectedHw = tb376fcBacklightScaleLevel(state->currentLevel, state->hbmEnabled);
    if (decoded != expectedHw) {
        if (decoded == 0u) {
            state->currentLevel = 0u;
        } else if (state->hbmEnabled) {
            state->currentLevel = (decoded > TB376FC_BL_MAX_LEVEL) ? TB376FC_BL_MAX_LEVEL : decoded;
        } else {
            const uint32_t est =
                (decoded * TB376FC_BL_SCALE_DEN + (TB376FC_BL_SCALE_NUM / 2u)) / TB376FC_BL_SCALE_NUM;
            state->currentLevel = (est > TB376FC_BL_MAX_LEVEL) ? TB376FC_BL_MAX_LEVEL : est;
        }
    }
    *outLevel = state->currentLevel;
    return TB376FC_DISP_OK;
}

static_assert(sizeof(Tb376fcUefiDiagRecordV2) == 136u, "UEFI diag v2 record size mismatch");

extern "C" bool tb376fcDpuScanEarlyFb(
    const volatile void *fbVirt,
    uint64_t fbPa,
    uint64_t bytes,
    uint32_t width,
    uint32_t height,
    uint32_t stride,
    Tb376fcEarlyFbMetrics *out) {
    if (!out) {
        return false;
    }
    out->valid = 0u;
    out->top600NonBlk = 0u;
    out->fullNonBlk = 0u;
    out->greenPx = 0u;
    out->textPx = 0u;
    out->firstY = -1;
    out->lastY = -1;

    if (!fbVirt || width == 0u || height == 0u || (stride & 3u) != 0u) {
        return false;
    }
    const uint64_t minRow = static_cast<uint64_t>(width) * 4ull;
    if (static_cast<uint64_t>(stride) < minRow ||
        static_cast<uint64_t>(height - 1u) > (UINT64_MAX - minRow) / static_cast<uint64_t>(stride)) {
        return false;
    }
    const uint64_t needed = static_cast<uint64_t>(height - 1u) * static_cast<uint64_t>(stride) + minRow;
    if (needed > bytes || bytes == 0ull || fbPa > UINT64_MAX - bytes) {
        return false;
    }
    if (tb376fcDisplayOverlapsRdump(fbPa, bytes) ||
        (fbPa < TB376FC_HIGH_DRAM_END && fbPa + bytes > TB376FC_HIGH_DRAM_RESV_FLOOR)) {
        return false;
    }

    auto accumPx = [&](uint32_t px, uint32_t y) {
        if ((px & 0x00ffffffu) == 0u) {
            return;
        }
        out->fullNonBlk += 1u;
        if (out->firstY < 0) {
            out->firstY = static_cast<int32_t>(y);
        }
        out->lastY = static_cast<int32_t>(y);
        if (y < 600u) {
            out->top600NonBlk += 1u;
        }
        const uint32_t b = px & 0xffu;
        const uint32_t g = (px >> 8u) & 0xffu;
        const uint32_t r = (px >> 16u) & 0xffu;
        if (g >= 200u && r < 40u && b < 40u) {
            out->greenPx += 1u;
        }
        if (r >= 100u && g >= 100u && b >= 100u) {
            out->textPx += 1u;
        }
    };

#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb ld" ::: "memory");
#endif
    const volatile uint8_t * const base = static_cast<const volatile uint8_t *>(fbVirt);
    for (uint32_t y = 0u; y < height; ++y) {
        const volatile uint8_t * const rowPtr = base + static_cast<size_t>(y) * static_cast<size_t>(stride);
        if (((reinterpret_cast<uintptr_t>(rowPtr) & 7u) == 0u) && ((width & 1u) == 0u)) {
            const volatile uint64_t * const row64 = reinterpret_cast<const volatile uint64_t *>(rowPtr);
            const uint32_t pairs = width >> 1u;
            for (uint32_t i = 0u; i < pairs; ++i) {
                const uint64_t pair = row64[i];
                if ((pair & UINT64_C(0x00ffffff00ffffff)) == 0ull) {
                    continue;
                }
                accumPx(static_cast<uint32_t>(pair & 0xffffffffull), y);
                accumPx(static_cast<uint32_t>(pair >> 32u), y);
            }
        } else {
            const volatile uint32_t * const row32 = reinterpret_cast<const volatile uint32_t *>(rowPtr);
            for (uint32_t x = 0u; x < width; ++x) {
                accumPx(row32[x], y);
            }
        }
    }
    out->valid = 1u;
    return true;
}

extern "C" bool tb376fcDpuParseUefiDiagRecord(
    const void *rawBytes,
    size_t rawLen,
    Tb376fcUefiDiagRecordV2 *out) {
    static constexpr size_t kV1Size = 72u;
    if (!rawBytes || !out || rawLen < kV1Size) {
        return false;
    }
    zeroBytes(out, sizeof(*out));
    const uint8_t *src = static_cast<const uint8_t *>(rawBytes);
    uint8_t *dst = reinterpret_cast<uint8_t *>(out);
    for (size_t i = 0u; i < kV1Size; ++i) {
        dst[i] = src[i];
    }
    if (out->magic != TB376FC_UEFI_DIAG_MAGIC) {
        zeroBytes(out, sizeof(*out));
        return false;
    }
    if (out->version == 1u) {
        return true;
    }
    if (out->version == 2u && rawLen >= sizeof(Tb376fcUefiDiagRecordV2)) {
        for (size_t i = kV1Size; i < sizeof(Tb376fcUefiDiagRecordV2); ++i) {
            dst[i] = src[i];
        }
        out->conOutFirstDrawn[TB376FC_UEFI_DIAG_FIRST_DRAWN_LEN - 1u] = '\0';
        for (size_t i = 0u; i + 1u < TB376FC_UEFI_DIAG_FIRST_DRAWN_LEN && out->conOutFirstDrawn[i] != '\0'; ++i) {
            const uint8_t ch = static_cast<uint8_t>(out->conOutFirstDrawn[i]);
            if (ch < 0x20u || ch > 0x7eu) {
                out->conOutFirstDrawn[i] = '?';
            }
        }
        return true;
    }
    zeroBytes(out, sizeof(*out));
    return false;
}

// ============================================================================
// XNU Kernel Runtime Glue vs Host-Test Stubs
// ============================================================================
#if !defined(TB376FC_DISPLAY_HOST_TEST) || !TB376FC_DISPLAY_HOST_TEST

namespace {

struct MappedWindow {
    uint64_t physBase;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t virt;
};

struct XnuDisplayCtx {
    MappedWindow dispcc;
    MappedWindow mdss;
    MappedWindow dsi0;
    MappedWindow dsi1;
    MappedWindow smmu;
    MappedWindow blEnGpio;
    MappedWindow blLeftI2c;
    MappedWindow blRightI2c;
    bool allowDpuWrites;
    bool allowI2cWrites;
    uint32_t activePipeMask;
    int32_t activeCtlIdx;
    int32_t targetSmmuBank;
    uint64_t smmuPageSize;
    uint32_t smmuGlobalPages;
};

static XnuDisplayCtx gXnuCtx;
static bool gXnuMapped = false;
static Tb376fcDpuProbeResult gLastProbe;
static Tb376fcBacklightState gBlState;
static IOBufferMemoryDescriptor *gSmmuPtDesc = nullptr;

static bool mapWindow(uint64_t physBase, uint64_t bytes, MappedWindow *out) {
    zeroBytes(out, sizeof(*out));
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

static void unmapWindow(MappedWindow *w) {
    w->virt = 0u;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

static bool ensureMapped(XnuDisplayCtx *ctx) {
    if (gXnuMapped) {
        return true;
    }
    if (!mapWindow(TB376FC_DISPCC_BASE, TB376FC_DISPCC_SIZE, &ctx->dispcc) ||
        !mapWindow(TB376FC_MDSS_BASE, TB376FC_MDSS_SIZE, &ctx->mdss) ||
        !mapWindow(TB376FC_DSI0_CTRL_BASE, TB376FC_DSI_CTRL_SIZE, &ctx->dsi0) ||
        !mapWindow(TB376FC_DSI1_CTRL_BASE, TB376FC_DSI_CTRL_SIZE, &ctx->dsi1) ||
        !mapWindow(TB376FC_APPS_SMMU_BASE, TB376FC_APPS_SMMU_SIZE, &ctx->smmu) ||
        !mapWindow(TB376FC_BL_EN_GPIO_PA, TB376FC_TLMM_GPIO_STRIDE, &ctx->blEnGpio) ||
        !mapWindow(TB376FC_BL_LEFT_I2C_BASE, TB376FC_BL_I2C_SIZE, &ctx->blLeftI2c) ||
        !mapWindow(TB376FC_BL_RIGHT_I2C_BASE, TB376FC_BL_I2C_SIZE, &ctx->blRightI2c)) {
        unmapWindow(&ctx->blRightI2c);
        unmapWindow(&ctx->blLeftI2c);
        unmapWindow(&ctx->blEnGpio);
        unmapWindow(&ctx->smmu);
        unmapWindow(&ctx->dsi1);
        unmapWindow(&ctx->dsi0);
        unmapWindow(&ctx->mdss);
        unmapWindow(&ctx->dispcc);
        return false;
    }
    gXnuMapped = true;
    return true;
}

static bool resolveAddr(const XnuDisplayCtx *ctx, uint64_t pa, uintptr_t *outVa) {
    const MappedWindow *wins[8] = {
        &ctx->dispcc, &ctx->mdss, &ctx->dsi0, &ctx->dsi1,
        &ctx->smmu, &ctx->blEnGpio, &ctx->blLeftI2c, &ctx->blRightI2c,
    };
    for (unsigned i = 0u; i < 8u; ++i) {
        const MappedWindow *w = wins[i];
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

static bool isPermittedI2cWriteOff(uint64_t off) {
    return off == TB376FC_GENI_I2C_TX_TRANS_LEN ||
           off == TB376FC_GENI_I2C_RX_TRANS_LEN ||
           off == TB376FC_GENI_M_CMD0 ||
           off == TB376FC_GENI_M_CMD_CTRL_REG ||
           off == TB376FC_GENI_M_IRQ_CLEAR ||
           off == TB376FC_GENI_M_IRQ_EN ||
           off == TB376FC_GENI_TX_FIFO0 ||
           off == TB376FC_GENI_TX_WATERMARK ||
           off == TB376FC_GENI_RX_WATERMARK;
}

static bool isPermittedXnuWrite(const XnuDisplayCtx *ctx, uint64_t pa) {
    if (!ctx || tb376fcDisplayOverlapsRdump(pa, 4ull)) {
        return false;
    }
    // Backlight GENI I2C FIFOs (LEFT SE2 / RIGHT SE9)
    if (ctx->allowI2cWrites) {
        if (pa >= TB376FC_BL_LEFT_I2C_BASE && pa <= TB376FC_BL_LEFT_I2C_BASE + TB376FC_BL_I2C_SIZE - 4ull) {
            return isPermittedI2cWriteOff(pa - TB376FC_BL_LEFT_I2C_BASE);
        }
        if (pa >= TB376FC_BL_RIGHT_I2C_BASE && pa <= TB376FC_BL_RIGHT_I2C_BASE + TB376FC_BL_I2C_SIZE - 4ull) {
            return isPermittedI2cWriteOff(pa - TB376FC_BL_RIGHT_I2C_BASE);
        }
    }
    // DPU active SSPP fetch/stride, active CTL_FLUSH, and Display SMMU context bank ONLY
    if (ctx->allowDpuWrites) {
        if (pa >= TB376FC_MDSS_BASE && pa <= TB376FC_MDSS_BASE + TB376FC_MDSS_SIZE - 4ull) {
            const uint64_t off = pa - TB376FC_MDSS_BASE;
            for (uint32_t p = 0u; p < TB376FC_DPU_SSPP_COUNT; ++p) {
                if ((ctx->activePipeMask & (1u << p)) == 0u) {
                    continue;
                }
                const uint64_t pOff = kSm8735SsppTable[p].mdssOffset;
                if (off == pOff + TB376FC_SSPP_SRC0_ADDR ||
                    off == pOff + TB376FC_SSPP_SRC_YSTRIDE0) {
                    return true;
                }
            }
            if (ctx->activeCtlIdx >= 0 && static_cast<uint32_t>(ctx->activeCtlIdx) < TB376FC_DPU_CTL_COUNT) {
                const uint64_t ctlOff = TB376FC_CTL0_OFF + (static_cast<uint64_t>(ctx->activeCtlIdx) * TB376FC_CTL_STRIDE);
                if (off == ctlOff + TB376FC_CTL_FLUSH) {
                    return true;
                }
            }
        }
        if (ctx->targetSmmuBank >= 0 && ctx->smmuPageSize >= TB376FC_PAGE_SIZE_4K &&
            pa >= TB376FC_APPS_SMMU_BASE && pa <= TB376FC_APPS_SMMU_BASE + TB376FC_APPS_SMMU_SIZE - 4ull) {
            const uint64_t off = pa - TB376FC_APPS_SMMU_BASE;
            const uint64_t bank = static_cast<uint64_t>(ctx->targetSmmuBank);
            const uint64_t gr1 = ctx->smmuPageSize;
            const uint64_t cb = (static_cast<uint64_t>(ctx->smmuGlobalPages) + bank) * ctx->smmuPageSize;
            return off == gr1 + TB376FC_SMMU_GR1_CBAR_OFF + 4ull * bank ||
                   off == gr1 + TB376FC_SMMU_GR1_CBA2R_OFF + 4ull * bank ||
                   off == cb + TB376FC_SMMU_CB_SCTLR_OFF ||
                   off == cb + TB376FC_SMMU_CB_TCR2_OFF ||
                   off == cb + TB376FC_SMMU_CB_TTBR0_LO_OFF ||
                   off == cb + TB376FC_SMMU_CB_TTBR0_HI_OFF ||
                   off == cb + TB376FC_SMMU_CB_TCR_OFF ||
                   off == cb + TB376FC_SMMU_CB_MAIR0_OFF ||
                   off == cb + TB376FC_SMMU_CB_MAIR1_OFF ||
                   off == cb + TB376FC_SMMU_CB_FSR_OFF ||
                   off == cb + TB376FC_SMMU_CB_S1_TLBIALL_OFF ||
                   off == cb + TB376FC_SMMU_CB_TLBSYNC_OFF;
        }
    }
    return false;
}

static int xnuRead32(void *rawCtx, uint64_t pa, uint32_t *outVal) {
    const XnuDisplayCtx *ctx = static_cast<const XnuDisplayCtx *>(rawCtx);
    uintptr_t va = 0u;
    if (!ctx || !outVal || !resolveAddr(ctx, pa, &va)) {
        return -1;
    }
    *outVal = *reinterpret_cast<volatile uint32_t *>(va);
    return 0;
}

static int xnuWrite32(void *rawCtx, uint64_t pa, uint32_t val) {
    const XnuDisplayCtx *ctx = static_cast<const XnuDisplayCtx *>(rawCtx);
    uintptr_t va = 0u;
    if (!ctx || !isPermittedXnuWrite(ctx, pa) || !resolveAddr(ctx, pa, &va)) {
        tb376fc_dpu_blocked_writes = tb376fc_dpu_blocked_writes + 1u;
        return -1;
    }
    *reinterpret_cast<volatile uint32_t *>(va) = val;
    return 0;
}

static int xnuWrite64(void *rawCtx, uint64_t pa, uint64_t val) {
    const XnuDisplayCtx *ctx = static_cast<const XnuDisplayCtx *>(rawCtx);
    uintptr_t va = 0u;
    if (!ctx || (pa & 7ull) != 0ull || !isPermittedXnuWrite(ctx, pa) || !isPermittedXnuWrite(ctx, pa + 4ull) ||
        !resolveAddr(ctx, pa, &va)) {
        tb376fc_dpu_blocked_writes = tb376fc_dpu_blocked_writes + 1u;
        return -1;
    }
    *reinterpret_cast<volatile uint64_t *>(va) = val;
    return 0;
}

static void xnuDsb(void *rawCtx) {
    (void)rawCtx;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

static void xnuUdelay(void *rawCtx, uint32_t usec) {
    (void)rawCtx;
    IODelay(usec);
}

static void xnuCacheClean(void *rawCtx, void *va, uint64_t pa, size_t bytes) {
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
        __asm__ volatile("dc cvac, %0" :: "r"(addr) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

static void makeXnuOps(Tb376fcDisplayOps *ops, bool withWriter) {
    zeroBytes(ops, sizeof(*ops));
    ops->ctx = &gXnuCtx;
    ops->read32 = xnuRead32;
    ops->write32 = withWriter ? xnuWrite32 : nullptr;
    ops->dsb = xnuDsb;
    ops->udelay = xnuUdelay;
    ops->cacheClean = xnuCacheClean;
    ops->write64 = withWriter ? xnuWrite64 : nullptr;
}

static void logProbeSummary(const Tb376fcDpuProbeResult &p) {
    IOLog("[tb376fc-dpu] probe status=%d clk=%u mdss=0x%08x mdp=0x%08x ctl=%d pipes=0x%02x flush=0x%08x out=%ux%u abl=%u smmu_bank=%d s1=%u bl_hw=%u\n",
          p.status,
          p.dispcc.clocksReady ? 1u : 0u,
          static_cast<unsigned>(p.mdssHwVersion),
          static_cast<unsigned>(p.mdpTopVersion),
          static_cast<int>(p.activeCtlIdx),
          static_cast<unsigned>(p.activePipeMask),
          static_cast<unsigned>(p.activePipeFlushMask),
          static_cast<unsigned>(p.activeTotalOutWidth),
          static_cast<unsigned>(p.activeMaxOutHeight),
          p.ablSplashVerified ? 1u : 0u,
          static_cast<int>(p.smmu.displayUnsecBank),
          p.smmu.stage1Enabled ? 1u : 0u,
          p.backlight.hardwareReady ? 1u : 0u);
}

static bool allocSmmuPtBuffer(size_t bytes, Tb376fcSmmuPageTableBuf *out) {
    zeroBytes(out, sizeof(*out));
    const uint64_t mask36 = (TB376FC_DMA_36BIT_LIMIT - 1ull) & ~(TB376FC_PAGE_SIZE_4K - 1ull);
    const IOOptionBits opts =
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryMapperNone) |
        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, bytes, mask36);
    if (!desc) {
        return false;
    }
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        return false;
    }
    IOByteCount segLen = 0u;
    const addr64_t phys = desc->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
    void *virt = desc->getBytesNoCopy();
    if (!phys || (phys & 0xfffu) != 0u || segLen < bytes || !virt ||
        tb376fcDisplayOverlapsRdump(static_cast<uint64_t>(phys), bytes) ||
        (static_cast<uint64_t>(phys) < TB376FC_HIGH_DRAM_END &&
         static_cast<uint64_t>(phys) + bytes > TB376FC_HIGH_DRAM_RESV_FLOOR)) {
        (void)desc->complete();
        desc->release();
        return false;
    }
    if (gSmmuPtDesc) {
        (void)gSmmuPtDesc->complete();
        gSmmuPtDesc->release();
    }
    gSmmuPtDesc = desc;
    out->virt = virt;
    out->phys = static_cast<uint64_t>(phys);
    out->bytes = bytes;
    return true;
}

}  // namespace

extern "C" int tb376fc_dpu_display_probe(void) {
    uint32_t enable = 0u;
    if (!PE_parse_boot_argn("tb376fc-dpu-probe", &enable, sizeof(enable)) || enable != 1u) {
        return TB376FC_DISP_OK;
    }
    if (!ensureMapped(&gXnuCtx)) {
        tb376fc_dpu_probe_status = TB376FC_DISP_ERR_MMIO;
        IOLog("[tb376fc-dpu] ERROR: failed to map display MMIO windows\n");
        return TB376FC_DISP_ERR_MMIO;
    }
    gXnuCtx.allowDpuWrites = false;
    gXnuCtx.allowI2cWrites = false;

    Tb376fcDisplayOps ops;
    makeXnuOps(&ops, false);
    const int rc = tb376fcDisplayProbeReadOnly(&ops, &gLastProbe);
    tb376fc_dpu_probe_status = rc;
    tb376fc_dpu_active_pipe_mask = gLastProbe.activePipeMask;
    logProbeSummary(gLastProbe);
    return rc;
}

static uint32_t gDpuStartOnce = 0u;
static int gDpuStartRc = TB376FC_DISP_OK;

static void readUefiStage6DiagRecord(void) {
    if (tb376fcDisplayOverlapsRdump(TB376FC_UEFI_DIAG_PA, TB376FC_PAGE_SIZE_4K)) {
        return;
    }
    IODeviceMemory *mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(TB376FC_UEFI_DIAG_PA),
        static_cast<IOPhysicalLength>(TB376FC_PAGE_SIZE_4K));
    if (!mem) {
        return;
    }
    IOMemoryMap *mm = mem->map(kIOMapAnywhere | kIOMapWriteCombineCache | kIOMapReadOnly);
    if (mm && mm->getVirtualAddress() && mm->getLength() >= sizeof(Tb376fcUefiDiagRecordV2)) {
        Tb376fcUefiDiagRecordV2 rec{};
        if (tb376fcDpuParseUefiDiagRecord(
                reinterpret_cast<const void *>(mm->getVirtualAddress()),
                static_cast<size_t>(mm->getLength()),
                &rec)) {
            tb376fc_uefi_diag_valid = 1u;
            tb376fc_uefi_diag_version = rec.version;
            tb376fc_uefi_diag_reloc = rec.relocated;
            tb376fc_uefi_diag_step = rec.failStep;
            tb376fc_uefi_diag_prc = rec.probeStatus;
            tb376fc_uefi_diag_rrc = rec.relocStatus;
            tb376fc_uefi_diag_h = rec.gopHeight;
            tb376fc_uefi_ebs_fired = rec.ebsFired;
            tb376fc_uefi_pre_ebs_top600 = rec.preEbsTop600NonBlk;
            tb376fc_uefi_pre_ebs_full = rec.preEbsFullNonBlk;
            tb376fc_uefi_post_ebs_top600 = rec.postEbsTop600NonBlk;
            tb376fc_uefi_conout_drawn = rec.conOutDrawnCnt;
            tb376fc_uefi_conout_supp = rec.conOutSuppressedCnt;
            tb376fc_uefi_raw_fpa = rec.rawFetchPipeActive;
            tb376fc_uefi_pre_spipe = rec.preSplashPipeMask;
            tb376fc_uefi_post_spipe = rec.postSplashPipeMask;
            tb376fc_uefi_flags = rec.flags;
            for (size_t i = 0u; i < TB376FC_UEFI_DIAG_FIRST_DRAWN_LEN; ++i) {
                tb376fc_uefi_conout_first[i] = rec.conOutFirstDrawn[i];
            }
            tb376fc_uefi_conout_first[TB376FC_UEFI_DIAG_FIRST_DRAWN_LEN - 1u] = '\0';
        }
    }
    OSSafeReleaseNULL(mm);
    OSSafeReleaseNULL(mem);
}

static bool scanAndPrezeroRelocatedFramebuffer(uint64_t fbPa, uint64_t bytes) {
    if (fbPa < TB376FC_M6_UEFI_END || bytes < TB376FC_FULL_FB_BYTES ||
        tb376fcDisplayOverlapsRdump(fbPa, bytes) ||
        (fbPa < TB376FC_HIGH_DRAM_END && fbPa + bytes > TB376FC_HIGH_DRAM_RESV_FLOOR)) {
        return false;
    }
    IODeviceMemory *mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(fbPa),
        static_cast<IOPhysicalLength>(bytes));
    if (!mem) {
        return false;
    }
    IOMemoryMap *mm = mem->map(kIOMapAnywhere | kIOMapWriteCombineCache);
    if (!mm || !mm->getVirtualAddress() || mm->getLength() < bytes) {
        OSSafeReleaseNULL(mm);
        OSSafeReleaseNULL(mem);
        return false;
    }
    // Scan 0x9e0000000 BEFORE prezero and BEFORE initialize_screen() so any
    // DarwinEnter green bar or early-XNU console writes are captured in telemetry.
    Tb376fcEarlyFbMetrics early{};
    if (tb376fcDpuScanEarlyFb(
            reinterpret_cast<const volatile void *>(mm->getVirtualAddress()),
            fbPa,
            bytes,
            TB376FC_FULL_FB_WIDTH,
            TB376FC_FULL_FB_HEIGHT,
            TB376FC_FULL_FB_STRIDE,
            &early)) {
        tb376fc_early_fb_valid = early.valid;
        tb376fc_early_fb_top600 = early.top600NonBlk;
        tb376fc_early_fb_full = early.fullNonBlk;
        tb376fc_early_fb_green = early.greenPx;
        tb376fc_early_fb_text = early.textPx;
        tb376fc_early_fb_first_y = early.firstY;
        tb376fc_early_fb_last_y = early.lastY;
        IOLog("[tb376fc-dpu-early-fb] tag=dpu_start valid=%u top600=%u full=%u green=%u text=%u y=(%d..%d)\n",
              static_cast<unsigned>(early.valid),
              static_cast<unsigned>(early.top600NonBlk),
              static_cast<unsigned>(early.fullNonBlk),
              static_cast<unsigned>(early.greenPx),
              static_cast<unsigned>(early.textPx),
              static_cast<int>(early.firstY),
              static_cast<int>(early.lastY));
    }
    uint64_t *dst = reinterpret_cast<uint64_t *>(mm->getVirtualAddress());
    const size_t words = static_cast<size_t>(bytes / sizeof(uint64_t));
    for (size_t i = 0u; i < words; ++i) {
        dst[i] = UINT64_C(0xff000000ff000000);
    }
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    OSSafeReleaseNULL(mm);
    OSSafeReleaseNULL(mem);
    return true;
}

extern "C" int tb376fc_dpu_display_start(void) {
    uint32_t doRelocate = 0u;
    uint32_t doBacklight = 0u;
    (void)PE_parse_boot_argn("tb376fc-dpu-relocate", &doRelocate, sizeof(doRelocate));
    (void)PE_parse_boot_argn("tb376fc-backlight", &doBacklight, sizeof(doBacklight));
    if (doRelocate != 1u && doBacklight != 1u) {
        return TB376FC_DISP_OK;
    }
    if (__atomic_exchange_n(&gDpuStartOnce, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return gDpuStartRc;
    }

    if (!ensureMapped(&gXnuCtx)) {
        tb376fc_dpu_probe_status = TB376FC_DISP_ERR_MMIO;
        gDpuStartRc = TB376FC_DISP_ERR_MMIO;
        return gDpuStartRc;
    }

    // Always run strictly read-only Mode 1 probe first.
    {
        PE_Video preVideo{};
        if (PE_current_console(&preVideo) == 0) {
            tb376fc_uefi_pre_video_base = static_cast<uint64_t>(preVideo.v_baseAddr) & ~UINT64_C(1);
            tb376fc_uefi_pre_video_h = static_cast<uint32_t>(preVideo.v_height);
        }
        readUefiStage6DiagRecord();
    }
    gXnuCtx.allowDpuWrites = false;
    gXnuCtx.allowI2cWrites = false;
    Tb376fcDisplayOps roOps;
    makeXnuOps(&roOps, false);
    int rc = tb376fcDisplayProbeReadOnly(&roOps, &gLastProbe);
    tb376fc_dpu_probe_status = rc;
    tb376fc_dpu_active_pipe_mask = gLastProbe.activePipeMask;
    tb376fc_uefi_pre_live_s1 = gLastProbe.smmu.stage1Enabled ? 1u : 0u;
    tb376fc_uefi_pre_pipes = gLastProbe.activePipeMask;
    tb376fc_uefi_pre_out_w = gLastProbe.activeTotalOutWidth;
    tb376fc_uefi_pre_out_h = gLastProbe.activeMaxOutHeight;
    for (uint32_t p = 0u; p < TB376FC_DPU_SSPP_COUNT; ++p) {
        if ((gLastProbe.activePipeMask & (1u << p)) != 0u) {
            tb376fc_uefi_pre_src0 = gLastProbe.sspp[p].src0Addr;
            break;
        }
    }
    logProbeSummary(gLastProbe);
    if (rc != TB376FC_DISP_OK) {
        gDpuStartRc = rc;
        return rc;
    }

    int finalRc = TB376FC_DISP_OK;

    if (doRelocate == 1u) {
        uint64_t fbPa = TB376FC_RELOC_FB_DEFAULT_PA;
        (void)PE_parse_boot_argn("tb376fc-fb-pa", &fbPa, sizeof(fbPa));
        const bool is2MAligned = (fbPa & (TB376FC_BLOCK_SIZE_2M - 1ull)) == 0ull;
        const size_t ptBytes = is2MAligned
            ? static_cast<size_t>(TB376FC_SMMU_PT_MIN_2M_BYTES)
            : static_cast<size_t>(TB376FC_SMMU_PT_MIN_4K_BYTES);

        Tb376fcRelocateConfig cfg;
        zeroBytes(&cfg, sizeof(cfg));
        cfg.targetFbPa = fbPa;
        cfg.targetWindowBytes = TB376FC_RELOC_FB_WINDOW_BYTES;
        cfg.width = TB376FC_FULL_FB_WIDTH;
        cfg.height = TB376FC_FULL_FB_HEIGHT;
        cfg.stride = TB376FC_FULL_FB_STRIDE;
        cfg.targetIova = TB376FC_RELOC_FB_DEFAULT_IOVA;
        cfg.flushTimeoutUs = 50000u;

        const bool cleared = scanAndPrezeroRelocatedFramebuffer(fbPa, TB376FC_FULL_FB_BYTES);
        IOLog("[tb376fc-dpu] prezero pa=0x%llx bytes=%llu ok=%u\n",
              static_cast<unsigned long long>(fbPa),
              static_cast<unsigned long long>(TB376FC_FULL_FB_BYTES),
              cleared ? 1u : 0u);

        if (!allocSmmuPtBuffer(ptBytes, &cfg.ptBuf)) {
            tb376fc_dpu_relocate_status = TB376FC_DISP_ERR_PT_TOO_SMALL;
            IOLog("[tb376fc-dpu] ERROR: failed to allocate %u-byte SMMU page table buffer\n",
                  static_cast<unsigned>(ptBytes));
            finalRc = TB376FC_DISP_ERR_PT_TOO_SMALL;
        } else {
            gXnuCtx.activePipeMask = gLastProbe.activePipeMask;
            gXnuCtx.activeCtlIdx = gLastProbe.activeCtlIdx;
            gXnuCtx.targetSmmuBank = gLastProbe.smmu.displayUnsecBank;
            gXnuCtx.smmuPageSize = gLastProbe.smmu.pageSize;
            gXnuCtx.smmuGlobalPages = gLastProbe.smmu.globalPages;
            gXnuCtx.allowDpuWrites = true;

            Tb376fcDisplayOps rwOps;
            makeXnuOps(&rwOps, true);
            Tb376fcRelocateResult res;
            const int relocRc = tb376fcDisplayRelocateScanout(&rwOps, &gLastProbe, &cfg, &res);
            gXnuCtx.allowDpuWrites = false;

            tb376fc_dpu_relocate_status = relocRc;
            if (relocRc == TB376FC_DISP_OK) {
                tb376fc_dpu_relocated_pa = res.relocatedFbPa;
                tb376fc_dpu_relocated_iova = res.relocatedIova;
                PE_Video newVideo{};
                if (PE_current_console(&newVideo) == 0) {
                    newVideo.v_baseAddr = static_cast<unsigned long>(res.relocatedFbPa | 1ULL);
                    newVideo.v_width = TB376FC_FULL_FB_WIDTH;
                    newVideo.v_height = TB376FC_FULL_FB_HEIGHT;
                    newVideo.v_rowBytes = TB376FC_FULL_FB_STRIDE;
                    newVideo.v_depth = 32;
                    newVideo.v_rotate = 0;
                    newVideo.v_offset = 0;
                    newVideo.v_length = TB376FC_FULL_FB_BYTES;
                    // Call initialize_screen directly (never PE_initialize_console(..., kPEEnableScreen),
                    // which attempts to write SECURITY_READ_ONLY_LATE PE_state.video in __DATA_CONST).
                    initialize_screen(&newVideo, newVideo.v_display ? kPEGraphicsMode : kPETextMode);
                }
            }
            IOLog("[tb376fc-dpu] relocate rc=%d pa=0x%llx iova=0x%08x bank=%u pipes=0x%02x latched=%u wait_us=%u fsr=0x%x live_s1=%u\n",
                  relocRc,
                  static_cast<unsigned long long>(res.relocatedFbPa),
                  static_cast<unsigned>(res.relocatedIova),
                  static_cast<unsigned>(res.programmedBank),
                  static_cast<unsigned>(res.updatedPipeMask),
                  res.flushLatched ? 1u : 0u,
                  static_cast<unsigned>(res.latchWaitUs),
                  static_cast<unsigned>(res.postSmmuCbFsr),
                  gLastProbe.smmu.stage1Enabled ? 1u : 0u);
            if (relocRc != TB376FC_DISP_OK) {
                finalRc = relocRc;
            }
        }
    }

    if (doBacklight == 1u) {
        gXnuCtx.allowI2cWrites = true;
        Tb376fcDisplayOps i2cOps;
        makeXnuOps(&i2cOps, true);
        const int blRc = tb376fcBacklightProbeDevices(&i2cOps, &gLastProbe, &gBlState);
        if (blRc == TB376FC_DISP_OK) {
            tb376fc_bl_chip_kind = static_cast<uint32_t>(gBlState.chip);
            tb376fc_bl_level = gBlState.currentLevel;
            tb376fc_bl_ready = 1u;
            uint32_t initLevel = 0u;
            if (PE_parse_boot_argn("tb376fc-bl-level", &initLevel, sizeof(initLevel))) {
                (void)tb376fc_display_set_brightness(initLevel);
            }
            IOLog("[tb376fc-dpu] backlight ready chip=%u addr=0x%02x id=(0x%02x,0x%02x) lvl=%u\n",
                  static_cast<unsigned>(gBlState.chip),
                  static_cast<unsigned>(gBlState.i2cAddr),
                  static_cast<unsigned>(gBlState.leftChipId),
                  static_cast<unsigned>(gBlState.rightChipId),
                  static_cast<unsigned>(gBlState.currentLevel));
        } else {
            gXnuCtx.allowI2cWrites = false;
            tb376fc_bl_ready = 0u;
            IOLog("[tb376fc-dpu] backlight probe failed rc=%d\n", blRc);
            if (finalRc == TB376FC_DISP_OK) {
                finalRc = blRc;
            }
        }
    }

    gDpuStartRc = finalRc;
    return finalRc;
}

extern "C" int tb376fc_display_set_brightness(uint32_t level) {
    if (!gXnuMapped || !gBlState.ready || !gXnuCtx.allowI2cWrites) {
        return TB376FC_DISP_ERR_NOT_PROBED;
    }
    uint32_t hbm = 0u;
    (void)PE_parse_boot_argn("tb376fc-bl-hbm", &hbm, sizeof(hbm));
    Tb376fcDisplayOps i2cOps;
    makeXnuOps(&i2cOps, true);
    const int rc = tb376fcBacklightSetLevel(&i2cOps, &gBlState, level, hbm == 1u);
    if (rc == TB376FC_DISP_OK) {
        tb376fc_bl_level = gBlState.currentLevel;
    }
    return rc;
}

extern "C" int tb376fc_display_get_brightness(uint32_t *out_level) {
    if (!out_level) {
        return TB376FC_DISP_ERR_ARG;
    }
    if (!gXnuMapped || !gBlState.ready || !gXnuCtx.allowI2cWrites) {
        return TB376FC_DISP_ERR_NOT_PROBED;
    }
    Tb376fcDisplayOps i2cOps;
    makeXnuOps(&i2cOps, true);
    const int rc = tb376fcBacklightGetLevel(&i2cOps, &gBlState, out_level);
    if (rc == TB376FC_DISP_OK) {
        tb376fc_bl_level = *out_level;
    }
    return rc;
}

#else  // TB376FC_DISPLAY_HOST_TEST

// In host-test mode, the C entrypoints remain fail-closed when no hardware is bound.
extern "C" int tb376fc_dpu_display_probe(void) {
    return TB376FC_DISP_ERR_NOT_PROBED;
}

extern "C" int tb376fc_dpu_display_start(void) {
    return TB376FC_DISP_ERR_NOT_PROBED;
}

extern "C" int tb376fc_display_set_brightness(uint32_t level) {
    (void)level;
    return TB376FC_DISP_ERR_NOT_PROBED;
}

extern "C" int tb376fc_display_get_brightness(uint32_t *out_level) {
    if (!out_level) {
        return TB376FC_DISP_ERR_ARG;
    }
    return TB376FC_DISP_ERR_NOT_PROBED;
}

#endif  // TB376FC_DISPLAY_HOST_TEST
