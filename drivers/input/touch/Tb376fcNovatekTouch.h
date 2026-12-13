// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo TB376FC (SM8735) Novatek NT36xxx SPI touch core:
// - QUPv3_1 SE4 (spi@a90000, GIC SPI 0x165, max 9.6 MHz) via GeniSpi
// - TLMM per-GPIO inspection at 0x0f100000 (IRQ 176, Reset 189, CS 19, Hall 135)
// - Strictly read-only probe mode (zero SPI writes, zero chip resets)
// - Novatek NT36xxx 10-finger SPI frame parser + 3504x2190 -> 3504x1590 (600-row rdump offset) mapper
// - Pure HID digitizer (0x0D/0x04) report descriptor & 10-finger input report packer
#ifndef TB376FC_NOVATEK_TOUCH_H
#define TB376FC_NOVATEK_TOUCH_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#include "GeniSpi.h"

// QUPv3_1 wrapper and SE4 SPI controller (sm8735.dtsi + tb376fc.dts)
#define TB376FC_QUPV3_1_WRAPPER_BASE     0x00ac0000ULL
#define TB376FC_QUPV3_1_WRAPPER_SIZE     0x00002000ULL
#define TB376FC_TOUCH_SPI_SE_BASE        0x00a90000ULL
#define TB376FC_TOUCH_SPI_SE_SIZE        0x00004000ULL
#define TB376FC_TOUCH_SPI_GIC_SPI        0x165U
#define TB376FC_TOUCH_SPI_GIC_INTID      (TB376FC_TOUCH_SPI_GIC_SPI + 32U)
#define TB376FC_TOUCH_SPI_MAX_HZ         0x00927c00U  // 9.6 MHz from tb376fc.dts
#define TB376FC_TOUCH_SPI_DEFAULT_SCLK   19200000U
#define TB376FC_TOUCH_SPI_CS             0U

// SM8735 TLMM (pinctrl@f000000): per-GPIO register base is 0x0f100000.
// Never read [0x0f000000, 0x0f100000) which is unbacked and can hang the bus.
#define TB376FC_TLMM_PHYS_BASE           0x0f000000ULL
#define TB376FC_TLMM_GPIO_BASE           0x0f100000ULL
#define TB376FC_TLMM_GPIO_STRIDE         0x00001000ULL
#define TB376FC_TLMM_GPIO_COUNT          256U
#define TB376FC_TLMM_GPIO_WINDOW_SIZE    (TB376FC_TLMM_GPIO_COUNT * TB376FC_TLMM_GPIO_STRIDE)

#define TB376FC_TLMM_REG_CFG             0x0000U
#define TB376FC_TLMM_REG_IN_OUT          0x0004U
#define TB376FC_TLMM_REG_INTR_CFG        0x0008U
#define TB376FC_TLMM_REG_INTR_STATUS     0x000cU
#define TB376FC_TLMM_REG_DIR_CONN_INTR   0x0010U

#define TB376FC_TLMM_CFG_PULL_MASK       0x3U
#define TB376FC_TLMM_CFG_FUNC_SHIFT      2U
#define TB376FC_TLMM_CFG_FUNC_MASK       0xfU
#define TB376FC_TLMM_CFG_DRV_SHIFT       6U
#define TB376FC_TLMM_CFG_DRV_MASK        0x7U
#define TB376FC_TLMM_CFG_OE_BIT          (1U << 9)
#define TB376FC_TLMM_IN_BIT              (1U << 0)
#define TB376FC_TLMM_OUT_BIT             (1U << 1)
#define TB376FC_TLMM_INTR_EN_BIT         (1U << 0)
#define TB376FC_TLMM_INTR_STATUS_BIT     (1U << 0)

// TB376FC Novatek touch GPIOs (porting.toml)
#define TB376FC_TOUCH_IRQ_GPIO           176U  // 0xb0
#define TB376FC_TOUCH_RESET_GPIO         189U  // 0xbd
#define TB376FC_TOUCH_CS_GPIO            19U   // 0x13
#define TB376FC_TOUCH_HALL_GPIO          135U  // 0x87

// CSOT NT36536 panel & post-rdump safe GOP viewport (tb376fc.dts + LegacyDisplayProbe.cpp)
#define TB376FC_PANEL_WIDTH              3504U
#define TB376FC_PANEL_HEIGHT             2190U
#define TB376FC_GOP_OFFSET_Y             600U
#define TB376FC_GOP_WIDTH                3504U
#define TB376FC_GOP_HEIGHT               1590U
#define TB376FC_GOP_STRIDE               14016U
#define TB376FC_GOP_FB_BASE              0xfd005200ULL
#define TB376FC_DISP_RDUMP_BEGIN         0xfc800000ULL
#define TB376FC_DISP_RDUMP_END           0xfd000000ULL

// Novatek NT36xxx SPI protocol & coordinate frame constants
#define TB376FC_TOUCH_MAX_FINGERS        10U
#define TB376FC_NVT_SPI_READ_MASK(a)     ((uint8_t)((a) & 0x7fU))
#define TB376FC_NVT_SPI_WRITE_MASK(a)    ((uint8_t)((a) | 0x80U))
#define TB376FC_NVT_SPI_PAGE_CMD         0xffU
#define TB376FC_NVT_SPI_DUMMY_BYTES      1U
#define TB376FC_NVT_SPI_HDR_BYTES        (1U + TB376FC_NVT_SPI_DUMMY_BYTES)

#define TB376FC_NVT_SLOT_BYTES           6U
#define TB376FC_NVT_META_BYTES           4U
#define TB376FC_NVT_CHECKSUM_BYTES       1U
#define TB376FC_NVT_COORD_FRAME_BYTES    ((TB376FC_TOUCH_MAX_FINGERS * TB376FC_NVT_SLOT_BYTES) + TB376FC_NVT_META_BYTES + TB376FC_NVT_CHECKSUM_BYTES)
#define TB376FC_NVT_MAX_FRAME_BYTES      128U
#define TB376FC_NVT_MAX_READ_PAYLOAD     65U

#define TB376FC_NVT_EVT_NONE             0U
#define TB376FC_NVT_EVT_ENTER            1U
#define TB376FC_NVT_EVT_MOVE             2U
#define TB376FC_NVT_EVT_RELEASE          3U

#define TB376FC_NVT_REG_EVENT_BUF        0x00U
#define TB376FC_NVT_REG_FW_STATUS        0x60U
#define TB376FC_NVT_REG_CHIP_ID          0x78U

// HID Touch Screen (0x0D/0x04) + Consumer Control (0x0C/0x01) report sizes
#define TB376FC_TOUCH_HID_REPORT_ID          1U
#define TB376FC_TOUCH_HID_CONSUMER_REPORT_ID 2U
#define TB376FC_TOUCH_HID_FEATURE_REPORT_ID  2U
#define TB376FC_TOUCH_HID_FINGER_BYTES       6U
#define TB376FC_TOUCH_HID_REPORT_BYTES       (1U + (TB376FC_TOUCH_MAX_FINGERS * TB376FC_TOUCH_HID_FINGER_BYTES) + 1U)
#define TB376FC_TOUCH_HID_SINGLE_REPORT_BYTES (1U + TB376FC_TOUCH_HID_FINGER_BYTES + 1U)
#define TB376FC_TOUCH_HID_CONSUMER_BYTES     2U
#define TB376FC_TOUCH_HID_FEATURE_BYTES      2U
#define TB376FC_TOUCH_HID_DESC_MAX_BYTES     1024U

// Consumer Control report bitmasks (Report ID 2)
#define TB376FC_HID_CONSUMER_MENU_BIT        (1U << 0)  // Usage 0x0040 (iOS Home / Unlock)
#define TB376FC_HID_CONSUMER_POWER_BIT       (1U << 1)  // Usage 0x0030 (Power)
#define TB376FC_HID_CONSUMER_VOL_UP_BIT      (1U << 2)  // Usage 0x00E9 (Volume Increment)
#define TB376FC_HID_CONSUMER_VOL_DOWN_BIT    (1U << 3)  // Usage 0x00EA (Volume Decrement)

// Status / error codes
#define TB376FC_TOUCH_OK                       0
#define TB376FC_TOUCH_ERR_PARAM                (-1)
#define TB376FC_TOUCH_ERR_READONLY_VIOLATION   (-2)
#define TB376FC_TOUCH_ERR_NOT_SPI              (-3)
#define TB376FC_TOUCH_ERR_NODEV                (-4)
#define TB376FC_TOUCH_ERR_SPI_TIMEOUT          (-5)
#define TB376FC_TOUCH_ERR_SPI_IO               (-6)
#define TB376FC_TOUCH_ERR_TRUNCATED            (-7)
#define TB376FC_TOUCH_ERR_OVERFLOW             (-8)
#define TB376FC_TOUCH_ERR_BAD_CHECKSUM         (-9)
#define TB376FC_TOUCH_ERR_BAD_SLOT             (-10)
#define TB376FC_TOUCH_ERR_UNALIGNED            (-11)

enum Tb376fcTouchOobPolicy {
    TB376FC_TOUCH_OOB_CLAMP = 0,
    TB376FC_TOUCH_OOB_DROP  = 1
};

struct Tb376fcTouchTlmmOps {
    void *ctx;
    int (*read32)(void *ctx, uint64_t physAddr, uint32_t *outVal);
    int (*write32)(void *ctx, uint64_t physAddr, uint32_t val);  // Must remain NULL in probe mode
};

struct Tb376fcTouchGpioSnapshot {
    uint32_t gpio;
    uint32_t cfg;
    uint32_t inOut;
    uint32_t intrCfg;
    uint32_t intrStatus;
    uint8_t funcSel;
    uint8_t pull;
    uint8_t driveStrength;
    uint8_t outputEnable;
    uint8_t inLevel;
    uint8_t outLevel;
    uint8_t valid;
};

struct Tb376fcTouchProbeResult {
    int status;
    struct geni_spi_info spiInfo;
    uint32_t serMClkCfg;
    uint32_t geniClkSel;
    uint32_t dmaModeEn;
    uint32_t spiTransCfg;
    uint32_t spiWordLen;
    uint32_t spiDemuxSel;
    int clockEnabled;
    uint32_t clockDiv;
    struct Tb376fcTouchGpioSnapshot irqGpio;
    struct Tb376fcTouchGpioSnapshot resetGpio;
    struct Tb376fcTouchGpioSnapshot csGpio;
    struct Tb376fcTouchGpioSnapshot hallGpio;
    int spiXferAttempted;
    int spiXferStatus;
    uint8_t spiReadOnlyCmd;
    uint8_t idBytes[8];
    uint8_t fwStatusBytes[8];
    uint32_t chipId24;
    uint8_t fwVersion;
    uint32_t spiWriteCmdBlocked;
    uint32_t tlmmWriteBlocked;
    uint32_t resetAttempted;
};

struct Tb376fcTouchContact {
    uint8_t slot;        // 0..9
    uint8_t trackingId;  // 1..10
    uint8_t status;      // TB376FC_NVT_EVT_*
    uint8_t tipDown;     // 1 for ENTER/MOVE, 0 for RELEASE
    uint16_t rawX;
    uint16_t rawY;
    uint16_t area;
    uint16_t pressure;
};

struct Tb376fcTouchFrame {
    uint8_t contactCount;
    uint8_t activeCount;
    uint8_t fwState;
    uint8_t meta[TB376FC_NVT_META_BYTES];
    uint8_t checksum;
    struct Tb376fcTouchContact contacts[TB376FC_TOUCH_MAX_FINGERS];
};

struct Tb376fcTouchViewportConfig {
    uint32_t panelWidth;
    uint32_t panelHeight;
    uint32_t viewportX;
    uint32_t viewportY;
    uint32_t viewportWidth;
    uint32_t viewportHeight;
    uint16_t rotationDeg;  // 0, 90, 180, 270
    uint8_t flipX;
    uint8_t flipY;
    uint8_t oobPolicy;     // Tb376fcTouchOobPolicy
};

struct Tb376fcTouchMappedContact {
    uint8_t slot;
    uint8_t trackingId;
    uint8_t status;
    uint8_t tipDown;
    uint8_t inSafeViewport;
    uint8_t clamped;
    uint16_t panelX;
    uint16_t panelY;
    uint16_t x;
    uint16_t y;
    uint16_t area;
    uint16_t pressure;
};

struct Tb376fcTouchMappedFrame {
    uint8_t contactCount;
    uint8_t activeCount;
    struct Tb376fcTouchMappedContact contacts[TB376FC_TOUCH_MAX_FINGERS];
};

static inline struct Tb376fcTouchViewportConfig tb376fcTouchDefaultViewportConfig(void) {
    struct Tb376fcTouchViewportConfig cfg;
    cfg.panelWidth = TB376FC_PANEL_WIDTH;
    cfg.panelHeight = TB376FC_PANEL_HEIGHT;
    cfg.viewportX = 0U;
    cfg.viewportY = TB376FC_GOP_OFFSET_Y;
    cfg.viewportWidth = TB376FC_GOP_WIDTH;
    cfg.viewportHeight = TB376FC_GOP_HEIGHT;
    cfg.rotationDeg = 0U;
    cfg.flipX = 0U;
    cfg.flipY = 0U;
    cfg.oobPolicy = (uint8_t)TB376FC_TOUCH_OOB_CLAMP;
    return cfg;
}

static inline int tb376fcTouchTlmmGpioPhysAddr(uint32_t gpio, uint32_t regOff, uint64_t *outPhys) {
    if (!outPhys || gpio >= TB376FC_TLMM_GPIO_COUNT || (regOff & 3U) != 0U ||
        regOff >= TB376FC_TLMM_GPIO_STRIDE) {
        return TB376FC_TOUCH_ERR_UNALIGNED;
    }
    const uint64_t phys = TB376FC_TLMM_GPIO_BASE +
                          ((uint64_t)gpio * TB376FC_TLMM_GPIO_STRIDE) +
                          (uint64_t)regOff;
    if (phys < TB376FC_TLMM_GPIO_BASE ||
        phys >= TB376FC_TLMM_GPIO_BASE + TB376FC_TLMM_GPIO_WINDOW_SIZE) {
        return TB376FC_TOUCH_ERR_UNALIGNED;
    }
    *outPhys = phys;
    return TB376FC_TOUCH_OK;
}

static inline int tb376fcTouchReadGpio(
    const struct Tb376fcTouchTlmmOps *tlmm,
    uint32_t gpio,
    struct Tb376fcTouchGpioSnapshot *out) {
    if (!tlmm || !tlmm->read32 || !out) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    for (size_t i = 0; i < sizeof(*out); ++i) {
        ((uint8_t *)out)[i] = 0U;
    }
    out->gpio = gpio;

    uint64_t pCfg = 0, pInOut = 0, pIntrCfg = 0, pIntrStat = 0;
    int rc = tb376fcTouchTlmmGpioPhysAddr(gpio, TB376FC_TLMM_REG_CFG, &pCfg);
    if (rc != TB376FC_TOUCH_OK) return rc;
    rc = tb376fcTouchTlmmGpioPhysAddr(gpio, TB376FC_TLMM_REG_IN_OUT, &pInOut);
    if (rc != TB376FC_TOUCH_OK) return rc;
    rc = tb376fcTouchTlmmGpioPhysAddr(gpio, TB376FC_TLMM_REG_INTR_CFG, &pIntrCfg);
    if (rc != TB376FC_TOUCH_OK) return rc;
    rc = tb376fcTouchTlmmGpioPhysAddr(gpio, TB376FC_TLMM_REG_INTR_STATUS, &pIntrStat);
    if (rc != TB376FC_TOUCH_OK) return rc;

    if (tlmm->read32(tlmm->ctx, pCfg, &out->cfg) != 0 ||
        tlmm->read32(tlmm->ctx, pInOut, &out->inOut) != 0 ||
        tlmm->read32(tlmm->ctx, pIntrCfg, &out->intrCfg) != 0 ||
        tlmm->read32(tlmm->ctx, pIntrStat, &out->intrStatus) != 0) {
        return TB376FC_TOUCH_ERR_NODEV;
    }

    out->pull = (uint8_t)(out->cfg & TB376FC_TLMM_CFG_PULL_MASK);
    out->funcSel = (uint8_t)((out->cfg >> TB376FC_TLMM_CFG_FUNC_SHIFT) & TB376FC_TLMM_CFG_FUNC_MASK);
    out->driveStrength = (uint8_t)((out->cfg >> TB376FC_TLMM_CFG_DRV_SHIFT) & TB376FC_TLMM_CFG_DRV_MASK);
    out->outputEnable = (uint8_t)((out->cfg & TB376FC_TLMM_CFG_OE_BIT) ? 1U : 0U);
    out->inLevel = (uint8_t)((out->inOut & TB376FC_TLMM_IN_BIT) ? 1U : 0U);
    out->outLevel = (uint8_t)((out->inOut & TB376FC_TLMM_OUT_BIT) ? 1U : 0U);
    out->valid = 1U;
    return TB376FC_TOUCH_OK;
}

static inline int tb376fcTouchInspectHardware(
    struct geni_spi *spi,
    const struct Tb376fcTouchTlmmOps *tlmm,
    struct Tb376fcTouchProbeResult *out) {
    if (!spi || !spi->se.rd || !spi->wrapper.rd || !out) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    for (size_t i = 0; i < sizeof(*out); ++i) {
        ((uint8_t *)out)[i] = 0U;
    }

    const int infoRc = geni_spi_read_info(spi);
    if (infoRc != 0) {
        out->status = TB376FC_TOUCH_ERR_PARAM;
        return out->status;
    }
    out->spiInfo = spi->info;
    out->serMClkCfg = spi->se.rd(spi->se.ctx, GENI_SER_M_CLK_CFG);
    out->geniClkSel = spi->se.rd(spi->se.ctx, SE_GENI_CLK_SEL);
    out->dmaModeEn = spi->se.rd(spi->se.ctx, SE_GENI_DMA_MODE_EN);
    out->spiTransCfg = spi->se.rd(spi->se.ctx, SE_SPI_TRANS_CFG);
    out->spiWordLen = spi->se.rd(spi->se.ctx, SE_SPI_WORD_LEN);
    out->spiDemuxSel = spi->se.rd(spi->se.ctx, SE_SPI_DEMUX_SEL);
    out->clockEnabled = (out->serMClkCfg & GENI_SER_CLK_EN) ? 1 : 0;
    out->clockDiv = (out->serMClkCfg >> GENI_CLK_DIV_SHIFT) & GENI_CLK_DIV_MAX;

    if (tlmm && tlmm->read32) {
        int rc = tb376fcTouchReadGpio(tlmm, TB376FC_TOUCH_IRQ_GPIO, &out->irqGpio);
        if (rc != TB376FC_TOUCH_OK) {
            out->status = rc;
            return rc;
        }
        rc = tb376fcTouchReadGpio(tlmm, TB376FC_TOUCH_RESET_GPIO, &out->resetGpio);
        if (rc != TB376FC_TOUCH_OK) {
            out->status = rc;
            return rc;
        }
        rc = tb376fcTouchReadGpio(tlmm, TB376FC_TOUCH_CS_GPIO, &out->csGpio);
        if (rc != TB376FC_TOUCH_OK) {
            out->status = rc;
            return rc;
        }
        (void)tb376fcTouchReadGpio(tlmm, TB376FC_TOUCH_HALL_GPIO, &out->hallGpio);
    }

    if (out->spiInfo.protocol != GENI_PROTO_SPI) {
        out->status = TB376FC_TOUCH_ERR_NOT_SPI;
        return out->status;
    }
    if (out->spiInfo.tx_fifo_depth < 4U || out->spiInfo.fifo_width_bits != 32U) {
        out->status = TB376FC_TOUCH_ERR_NODEV;
        return out->status;
    }

    out->status = TB376FC_TOUCH_OK;
    return TB376FC_TOUCH_OK;
}

static inline int tb376fcTouchVerifyReadOnlyTx(const uint8_t *tx, size_t len) {
    if (!tx || len == 0U) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    // Novatek SPI protocol: bit 7 set (0x80 | addr) is SPI write; 0xFF is page-select write.
    if ((tx[0] & 0x80U) != 0U || tx[0] == TB376FC_NVT_SPI_PAGE_CMD) {
        return TB376FC_TOUCH_ERR_READONLY_VIOLATION;
    }
    return TB376FC_TOUCH_OK;
}

static inline int tb376fcTouchMapGeniError(int geniRc) {
    if (geniRc == 0) {
        return TB376FC_TOUCH_OK;
    }
    if (geniRc == GENI_ERR_TIMEOUT) {
        return TB376FC_TOUCH_ERR_SPI_TIMEOUT;
    }
    if (geniRc == GENI_ERR_PARAM) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    return TB376FC_TOUCH_ERR_SPI_IO;
}

static inline int tb376fcTouchSpiReadOnlyXfer(
    struct geni_spi *spi,
    uint8_t regOffset,
    uint8_t *outData,
    size_t dataLen,
    int readOnlyEnforced,
    uint32_t *blockedWriteCounter) {
    if (!spi || !outData || dataLen == 0U || dataLen > TB376FC_NVT_MAX_READ_PAYLOAD) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    if (readOnlyEnforced && ((regOffset & 0x80U) != 0U || regOffset == TB376FC_NVT_SPI_PAGE_CMD)) {
        if (blockedWriteCounter) {
            (*blockedWriteCounter)++;
        }
        return TB376FC_TOUCH_ERR_READONLY_VIOLATION;
    }

    uint8_t tx[TB376FC_NVT_SPI_HDR_BYTES + TB376FC_NVT_MAX_READ_PAYLOAD];
    uint8_t rx[TB376FC_NVT_SPI_HDR_BYTES + TB376FC_NVT_MAX_READ_PAYLOAD];
    const size_t totalLen = TB376FC_NVT_SPI_HDR_BYTES + dataLen;
    for (size_t i = 0; i < totalLen; ++i) {
        tx[i] = 0U;
        rx[i] = 0U;
    }
    tx[0] = TB376FC_NVT_SPI_READ_MASK(regOffset);

    if (readOnlyEnforced && tb376fcTouchVerifyReadOnlyTx(tx, totalLen) != TB376FC_TOUCH_OK) {
        if (blockedWriteCounter) {
            (*blockedWriteCounter)++;
        }
        return TB376FC_TOUCH_ERR_READONLY_VIOLATION;
    }

    const int rc = geni_spi_transfer(spi, tx, rx, totalLen, 0);
    if (rc != 0) {
        return tb376fcTouchMapGeniError(rc);
    }
    for (size_t i = 0; i < dataLen; ++i) {
        outData[i] = rx[TB376FC_NVT_SPI_HDR_BYTES + i];
    }
    return TB376FC_TOUCH_OK;
}

static inline int tb376fcTouchRunReadOnlyProbe(
    struct geni_spi *spi,
    const struct Tb376fcTouchTlmmOps *tlmm,
    int runSpiReadXfer,
    unsigned sclkHz,
    struct Tb376fcTouchProbeResult *out) {
    const int inspectRc = tb376fcTouchInspectHardware(spi, tlmm, out);
    if (inspectRc != TB376FC_TOUCH_OK) {
        return inspectRc;
    }
    if (!runSpiReadXfer) {
        return TB376FC_TOUCH_OK;
    }
    if (!spi->se.wr) {
        out->status = TB376FC_TOUCH_ERR_PARAM;
        return out->status;
    }

    // Strict read-only probe never resets the chip or writes TLMM GPIOs.
    spi->poll_only = 1;
    int rc = geni_spi_init(spi);
    if (rc != 0) {
        out->spiXferAttempted = 1;
        out->spiXferStatus = tb376fcTouchMapGeniError(rc);
        out->status = out->spiXferStatus;
        return out->status;
    }
    rc = geni_spi_setup(spi, 0U, TB376FC_TOUCH_SPI_CS);
    if (rc != 0) {
        out->spiXferAttempted = 1;
        out->spiXferStatus = tb376fcTouchMapGeniError(rc);
        out->status = out->spiXferStatus;
        return out->status;
    }
    const unsigned effectiveSclk = sclkHz ? sclkHz : TB376FC_TOUCH_SPI_DEFAULT_SCLK;
    const unsigned targetHz = (effectiveSclk < TB376FC_TOUCH_SPI_MAX_HZ)
                                  ? effectiveSclk
                                  : TB376FC_TOUCH_SPI_MAX_HZ;
    rc = geni_spi_set_clock(spi, targetHz, effectiveSclk, 0U);
    if (rc != 0) {
        out->spiXferAttempted = 1;
        out->spiXferStatus = tb376fcTouchMapGeniError(rc);
        out->status = out->spiXferStatus;
        return out->status;
    }

    out->spiXferAttempted = 1;
    out->spiReadOnlyCmd = TB376FC_NVT_SPI_READ_MASK(TB376FC_NVT_REG_CHIP_ID);
    rc = tb376fcTouchSpiReadOnlyXfer(
        spi, TB376FC_NVT_REG_CHIP_ID, out->idBytes, sizeof(out->idBytes),
        1, &out->spiWriteCmdBlocked);
    if (rc != TB376FC_TOUCH_OK) {
        out->spiXferStatus = rc;
        out->status = rc;
        return rc;
    }

    rc = tb376fcTouchSpiReadOnlyXfer(
        spi, TB376FC_NVT_REG_FW_STATUS, out->fwStatusBytes, sizeof(out->fwStatusBytes),
        1, &out->spiWriteCmdBlocked);
    out->spiXferStatus = rc;
    if (rc != TB376FC_TOUCH_OK) {
        out->status = rc;
        return rc;
    }

    out->chipId24 = ((uint32_t)out->idBytes[0] << 16) |
                    ((uint32_t)out->idBytes[1] << 8) |
                    (uint32_t)out->idBytes[2];
    out->fwVersion = out->fwStatusBytes[0];

    // Re-sample TLMM IRQ level after read-only SPI transfer if TLMM is provided.
    if (tlmm && tlmm->read32) {
        (void)tb376fcTouchReadGpio(tlmm, TB376FC_TOUCH_IRQ_GPIO, &out->irqGpio);
    }
    out->status = TB376FC_TOUCH_OK;
    return TB376FC_TOUCH_OK;
}

static inline uint8_t tb376fcTouchComputeChecksum(const uint8_t *framePrefix64) {
    uint32_t sum = 0U;
    for (size_t i = 0; i < TB376FC_NVT_COORD_FRAME_BYTES - 1U; ++i) {
        sum += framePrefix64[i];
    }
    return (uint8_t)((0U - sum) & 0xffU);
}

static inline int tb376fcTouchVerifyChecksum(const uint8_t *frame, size_t len) {
    if (!frame || len < TB376FC_NVT_COORD_FRAME_BYTES) {
        return 0;
    }
    uint32_t sum = 0U;
    for (size_t i = 0; i < TB376FC_NVT_COORD_FRAME_BYTES; ++i) {
        sum += frame[i];
    }
    return (sum & 0xffU) == 0U;
}

static inline int tb376fcTouchStripSpiPrefix(
    const uint8_t *rawSpiRx,
    size_t rawLen,
    const uint8_t **outPayload,
    size_t *outPayloadLen) {
    if (!rawSpiRx || !outPayload || !outPayloadLen) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    if (rawLen < TB376FC_NVT_SPI_HDR_BYTES + TB376FC_NVT_COORD_FRAME_BYTES) {
        return TB376FC_TOUCH_ERR_TRUNCATED;
    }
    *outPayload = rawSpiRx + TB376FC_NVT_SPI_HDR_BYTES;
    *outPayloadLen = rawLen - TB376FC_NVT_SPI_HDR_BYTES;
    return TB376FC_TOUCH_OK;
}

static inline int tb376fcTouchParseFrame(
    const uint8_t *frame,
    size_t len,
    struct Tb376fcTouchFrame *out) {
    if (!frame || !out) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    for (size_t i = 0; i < sizeof(*out); ++i) {
        ((uint8_t *)out)[i] = 0U;
    }
    if (len < TB376FC_NVT_COORD_FRAME_BYTES) {
        return TB376FC_TOUCH_ERR_TRUNCATED;
    }
    if (len > TB376FC_NVT_MAX_FRAME_BYTES) {
        return TB376FC_TOUCH_ERR_OVERFLOW;
    }
    if (!tb376fcTouchVerifyChecksum(frame, len)) {
        return TB376FC_TOUCH_ERR_BAD_CHECKSUM;
    }

    uint32_t seenMask = 0U;
    for (uint32_t i = 0; i < TB376FC_TOUCH_MAX_FINGERS; ++i) {
        const size_t off = (size_t)i * TB376FC_NVT_SLOT_BYTES;
        const uint8_t b0 = frame[off + 0U];
        const uint8_t b1 = frame[off + 1U];
        const uint8_t b2 = frame[off + 2U];
        const uint8_t b3 = frame[off + 3U];
        const uint8_t b4 = frame[off + 4U];
        const uint8_t b5 = frame[off + 5U];

        const int allZero = (b0 | b1 | b2 | b3 | b4 | b5) == 0U;
        const int allOnes = (b0 & b1 & b2 & b3 & b4 & b5) == 0xffU;
        if (allZero || allOnes) {
            continue;
        }

        const uint8_t rawId = (uint8_t)((b0 >> 3) & 0x1fU);
        const uint8_t status = (uint8_t)(b0 & 0x07U);
        if (rawId == 0U || rawId > TB376FC_TOUCH_MAX_FINGERS) {
            return TB376FC_TOUCH_ERR_BAD_SLOT;
        }
        if (status > TB376FC_NVT_EVT_RELEASE) {
            return TB376FC_TOUCH_ERR_BAD_SLOT;
        }
        const uint32_t idBit = 1U << (rawId - 1U);
        if ((seenMask & idBit) != 0U) {
            return TB376FC_TOUCH_ERR_BAD_SLOT;
        }
        seenMask |= idBit;

        if (status == TB376FC_NVT_EVT_NONE) {
            continue;
        }
        if (out->contactCount >= TB376FC_TOUCH_MAX_FINGERS) {
            return TB376FC_TOUCH_ERR_OVERFLOW;
        }

        struct Tb376fcTouchContact *c = &out->contacts[out->contactCount++];
        c->slot = (uint8_t)(rawId - 1U);
        c->trackingId = rawId;
        c->status = status;
        c->tipDown = (uint8_t)((status == TB376FC_NVT_EVT_ENTER ||
                                status == TB376FC_NVT_EVT_MOVE) ? 1U : 0U);
        c->rawX = (uint16_t)(((uint16_t)b1 << 4) | (uint16_t)(b3 >> 4));
        c->rawY = (uint16_t)(((uint16_t)b2 << 4) | (uint16_t)(b3 & 0x0fU));
        c->area = b4;
        c->pressure = b5;
        if (c->tipDown) {
            out->activeCount++;
        }
    }

    for (size_t i = 0; i < TB376FC_NVT_META_BYTES; ++i) {
        out->meta[i] = frame[(TB376FC_TOUCH_MAX_FINGERS * TB376FC_NVT_SLOT_BYTES) + i];
    }
    out->fwState = out->meta[0];
    out->checksum = frame[TB376FC_NVT_COORD_FRAME_BYTES - 1U];
    return TB376FC_TOUCH_OK;
}

static inline int tb376fcTouchMapContact(
    const struct Tb376fcTouchContact *in,
    const struct Tb376fcTouchViewportConfig *cfg,
    struct Tb376fcTouchMappedContact *out,
    int *outKeep) {
    if (!in || !cfg || !out || !outKeep) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    if (cfg->panelWidth == 0U || cfg->panelHeight == 0U ||
        cfg->viewportWidth == 0U || cfg->viewportHeight == 0U) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    uint32_t rotW = cfg->panelWidth;
    uint32_t rotH = cfg->panelHeight;
    switch (cfg->rotationDeg) {
        case 0U:
        case 180U:
            break;
        case 90U:
        case 270U:
            rotW = cfg->panelHeight;
            rotH = cfg->panelWidth;
            break;
        default:
            return TB376FC_TOUCH_ERR_PARAM;
    }
    if (cfg->viewportX + cfg->viewportWidth > rotW ||
        cfg->viewportY + cfg->viewportHeight > rotH) {
        return TB376FC_TOUCH_ERR_PARAM;
    }

    uint32_t px = in->rawX;
    uint32_t py = in->rawY;
    uint8_t clamped = 0U;
    if (px >= cfg->panelWidth) {
        px = cfg->panelWidth - 1U;
        clamped = 1U;
    }
    if (py >= cfg->panelHeight) {
        py = cfg->panelHeight - 1U;
        clamped = 1U;
    }
    if (cfg->flipX) {
        px = (cfg->panelWidth - 1U) - px;
    }
    if (cfg->flipY) {
        py = (cfg->panelHeight - 1U) - py;
    }

    uint32_t rx = px;
    uint32_t ry = py;
    if (cfg->rotationDeg == 90U) {
        rx = (cfg->panelHeight - 1U) - py;
        ry = px;
    } else if (cfg->rotationDeg == 180U) {
        rx = (cfg->panelWidth - 1U) - px;
        ry = (cfg->panelHeight - 1U) - py;
    } else if (cfg->rotationDeg == 270U) {
        rx = py;
        ry = (cfg->panelWidth - 1U) - px;
    }

    const uint32_t vpXEnd = cfg->viewportX + cfg->viewportWidth;
    const uint32_t vpYEnd = cfg->viewportY + cfg->viewportHeight;
    const int inX = (rx >= cfg->viewportX && rx < vpXEnd);
    const int inY = (ry >= cfg->viewportY && ry < vpYEnd);
    const uint8_t inSafeViewport = (uint8_t)((inX && inY) ? 1U : 0U);

    if (!inSafeViewport && cfg->oobPolicy == (uint8_t)TB376FC_TOUCH_OOB_DROP) {
        *outKeep = 0;
        return TB376FC_TOUCH_OK;
    }

    uint32_t vx = 0U;
    uint32_t vy = 0U;
    if (rx < cfg->viewportX) {
        vx = 0U;
        clamped = 1U;
    } else if (rx >= vpXEnd) {
        vx = cfg->viewportWidth - 1U;
        clamped = 1U;
    } else {
        vx = rx - cfg->viewportX;
    }

    if (ry < cfg->viewportY) {
        vy = 0U;
        clamped = 1U;
    } else if (ry >= vpYEnd) {
        vy = cfg->viewportHeight - 1U;
        clamped = 1U;
    } else {
        vy = ry - cfg->viewportY;
    }

    out->slot = in->slot;
    out->trackingId = in->trackingId;
    out->status = in->status;
    out->tipDown = in->tipDown;
    out->inSafeViewport = inSafeViewport;
    out->clamped = clamped;
    out->panelX = (uint16_t)rx;
    out->panelY = (uint16_t)ry;
    out->x = (uint16_t)vx;
    out->y = (uint16_t)vy;
    out->area = in->area;
    out->pressure = in->pressure;
    *outKeep = 1;
    return TB376FC_TOUCH_OK;
}

static inline int tb376fcTouchMapFrame(
    const struct Tb376fcTouchFrame *in,
    const struct Tb376fcTouchViewportConfig *cfg,
    struct Tb376fcTouchMappedFrame *out) {
    if (!in || !cfg || !out) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    if (in->contactCount > TB376FC_TOUCH_MAX_FINGERS) {
        return TB376FC_TOUCH_ERR_OVERFLOW;
    }
    for (size_t i = 0; i < sizeof(*out); ++i) {
        ((uint8_t *)out)[i] = 0U;
    }

    for (uint8_t i = 0; i < in->contactCount; ++i) {
        struct Tb376fcTouchMappedContact mapped;
        int keep = 0;
        const int rc = tb376fcTouchMapContact(&in->contacts[i], cfg, &mapped, &keep);
        if (rc != TB376FC_TOUCH_OK) {
            return rc;
        }
        if (keep) {
            out->contacts[out->contactCount++] = mapped;
            if (mapped.tipDown) {
                out->activeCount++;
            }
        }
    }
    return TB376FC_TOUCH_OK;
}

static inline int tb376fcTouchBuildHidReportDescriptorForSlots(
    uint16_t maxX,
    uint16_t maxY,
    uint32_t fingerSlots,
    uint8_t *buf,
    size_t bufCap,
    size_t *outLen) {
    if (!buf || !outLen || maxX == 0U || maxY == 0U ||
        fingerSlots == 0U || fingerSlots > TB376FC_TOUCH_MAX_FINGERS) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    const uint8_t header[] = {
        0x05U, 0x0dU,                                    // Usage Page (Digitizers)
        0x09U, 0x04U,                                    // Usage (Touch Screen)
        0xa1U, 0x01U,                                    // Collection (Application)
        0x85U, TB376FC_TOUCH_HID_REPORT_ID               //   Report ID (1)
    };
    const uint8_t finger[] = {
        0x05U, 0x0dU,                                    //   Usage Page (Digitizers)
        0x09U, 0x22U,                                    //   Usage (Finger)
        0xa1U, 0x00U,                                    //   Collection (Physical)
        0x09U, 0x42U,                                    //     Usage (Tip Switch)
        0x09U, 0x32U,                                    //     Usage (In Range)
        0x09U, 0x47U,                                    //     Usage (Confidence)
        0x15U, 0x00U,                                    //     Logical Minimum (0)
        0x25U, 0x01U,                                    //     Logical Maximum (1)
        0x75U, 0x01U,                                    //     Report Size (1)
        0x95U, 0x03U,                                    //     Report Count (3)
        0x81U, 0x02U,                                    //     Input (Data, Var, Abs)
        0x75U, 0x05U,                                    //     Report Size (5)
        0x95U, 0x01U,                                    //     Report Count (1)
        0x81U, 0x03U,                                    //     Input (Const, Var, Abs)
        0x09U, 0x51U,                                    //     Usage (Contact Identifier)
        0x15U, 0x00U,                                    //     Logical Minimum (0)
        0x25U, 0x7fU,                                    //     Logical Maximum (127)
        0x75U, 0x08U,                                    //     Report Size (8)
        0x95U, 0x01U,                                    //     Report Count (1)
        0x81U, 0x02U,                                    //     Input (Data, Var, Abs)
        0x05U, 0x01U,                                    //     Usage Page (Generic Desktop)
        0x55U, 0x0eU,                                    //     Unit Exponent (-2: 0.01 cm)
        0x65U, 0x11U,                                    //     Unit (cm, SI Linear)
        0x35U, 0x00U,                                    //     Physical Minimum (0)
        0x46U, 0xdcU, 0x0aU,                             //     Physical Maximum (2780 = 27.80 cm)
        0x09U, 0x30U,                                    //     Usage (X)
        0x15U, 0x00U,                                    //     Logical Minimum (0)
        0x26U, (uint8_t)(maxX & 0xffU), (uint8_t)(maxX >> 8),  // Logical Maximum (maxX)
        0x75U, 0x10U,                                    //     Report Size (16)
        0x95U, 0x01U,                                    //     Report Count (1)
        0x81U, 0x02U,                                    //     Input (Data, Var, Abs)
        0x46U, 0xccU, 0x06U,                             //     Physical Maximum (1740 = 17.40 cm)
        0x09U, 0x31U,                                    //     Usage (Y)
        0x15U, 0x00U,                                    //     Logical Minimum (0)
        0x26U, (uint8_t)(maxY & 0xffU), (uint8_t)(maxY >> 8),  // Logical Maximum (maxY)
        0x81U, 0x02U,                                    //     Input (Data, Var, Abs)
        0x55U, 0x00U,                                    //     Unit Exponent (0)
        0x65U, 0x00U,                                    //     Unit (None)
        0x35U, 0x00U,                                    //     Physical Minimum (0)
        0x45U, 0x00U,                                    //     Physical Maximum (0)
        0xc0U                                            //   End Collection (Physical)
    };
    const uint8_t footer[] = {
        0x05U, 0x0dU,                                    //   Usage Page (Digitizers)
        0x09U, 0x54U,                                    //   Usage (Contact Count)
        0x15U, 0x00U,                                    //   Logical Minimum (0)
        0x25U, (uint8_t)fingerSlots,                     //   Logical Maximum (fingerSlots)
        0x75U, 0x08U,                                    //   Report Size (8)
        0x95U, 0x01U,                                    //   Report Count (1)
        0x81U, 0x02U,                                    //   Input (Data, Var, Abs)
        0xc0U                                            // End Collection (Application - Touch Screen)
    };
    const size_t total = sizeof(header) +
                         ((size_t)fingerSlots * sizeof(finger)) +
                         sizeof(footer);
    if (bufCap < total) {
        return TB376FC_TOUCH_ERR_OVERFLOW;
    }
    size_t pos = 0U;
    for (size_t i = 0; i < sizeof(header); ++i) {
        buf[pos++] = header[i];
    }
    for (uint32_t f = 0; f < fingerSlots; ++f) {
        for (size_t i = 0; i < sizeof(finger); ++i) {
            buf[pos++] = finger[i];
        }
    }
    for (size_t i = 0; i < sizeof(footer); ++i) {
        buf[pos++] = footer[i];
    }
    *outLen = pos;
    return TB376FC_TOUCH_OK;
}

static inline int tb376fcTouchBuildHidReportDescriptor(
    uint16_t maxX,
    uint16_t maxY,
    uint8_t *buf,
    size_t bufCap,
    size_t *outLen) {
    return tb376fcTouchBuildHidReportDescriptorForSlots(
        maxX, maxY, TB376FC_TOUCH_MAX_FINGERS, buf, bufCap, outLen);
}

static inline int tb376fcTouchBuildSingleFingerHidInputReport(
    const struct Tb376fcTouchMappedFrame *frame,
    uint8_t *buf,
    size_t bufCap,
    size_t *outLen) {
    if (!frame || !buf || !outLen) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    if (bufCap < TB376FC_TOUCH_HID_SINGLE_REPORT_BYTES) {
        return TB376FC_TOUCH_ERR_OVERFLOW;
    }
    for (size_t i = 0; i < TB376FC_TOUCH_HID_SINGLE_REPORT_BYTES; ++i) {
        buf[i] = 0U;
    }
    buf[0] = TB376FC_TOUCH_HID_REPORT_ID;
    if (frame->contactCount > 0U) {
        // Prefer the first active contact if present; otherwise emit the first lifted contact.
        const struct Tb376fcTouchMappedContact *c = &frame->contacts[0];
        for (uint8_t i = 0; i < frame->contactCount; ++i) {
            if (frame->contacts[i].tipDown) {
                c = &frame->contacts[i];
                break;
            }
        }
        buf[1] = c->tipDown ? 0x07U : 0x04U;
        buf[2] = c->trackingId ? c->trackingId : 1U;
        buf[3] = (uint8_t)(c->x & 0xffU);
        buf[4] = (uint8_t)(c->x >> 8);
        buf[5] = (uint8_t)(c->y & 0xffU);
        buf[6] = (uint8_t)(c->y >> 8);
        buf[7] = 1U;
    }
    *outLen = TB376FC_TOUCH_HID_SINGLE_REPORT_BYTES;
    return TB376FC_TOUCH_OK;
}

static inline int tb376fcTouchBuildHidInputReportEx(
    const struct Tb376fcTouchMappedFrame *frame,
    uint32_t palmCancelIdMask,
    uint8_t *buf,
    size_t bufCap,
    size_t *outLen) {
    if (!frame || !buf || !outLen) {
        return TB376FC_TOUCH_ERR_PARAM;
    }
    if (frame->contactCount > TB376FC_TOUCH_MAX_FINGERS) {
        return TB376FC_TOUCH_ERR_OVERFLOW;
    }
    if (bufCap < TB376FC_TOUCH_HID_REPORT_BYTES) {
        return TB376FC_TOUCH_ERR_OVERFLOW;
    }

    buf[0] = TB376FC_TOUCH_HID_REPORT_ID;
    for (uint8_t s = 0U; s < TB376FC_TOUCH_MAX_FINGERS; ++s) {
        const size_t off = 1U + ((size_t)s * TB376FC_TOUCH_HID_FINGER_BYTES);
        buf[off + 0U] = 0x04U;               // Idle: Tip=0, InRange=0, Confidence=1
        buf[off + 1U] = (uint8_t)(s + 1U);   // Fixed Contact Identifier (1..10)
        buf[off + 2U] = 0U;
        buf[off + 3U] = 0U;
        buf[off + 4U] = 0U;
        buf[off + 5U] = 0U;
    }

    uint32_t seenMask = 0U;
    uint8_t reportedCount = 0U;
    for (uint8_t i = 0; i < frame->contactCount; ++i) {
        const struct Tb376fcTouchMappedContact *c = &frame->contacts[i];
        if (c->trackingId < 1U || c->trackingId > TB376FC_TOUCH_MAX_FINGERS) {
            continue;
        }
        const uint8_t slot = (uint8_t)(c->trackingId - 1U);
        const uint32_t bit = (1U << slot);
        if ((seenMask & bit) != 0U) {
            continue;
        }
        seenMask |= bit;

        const size_t off = 1U + ((size_t)slot * TB376FC_TOUCH_HID_FINGER_BYTES);
        const uint8_t isPalmCancel = ((palmCancelIdMask & bit) != 0U) ? 1U : 0U;
        buf[off + 0U] = isPalmCancel ? 0x00U : (c->tipDown ? 0x07U : 0x04U);
        buf[off + 1U] = c->trackingId;
        buf[off + 2U] = (uint8_t)(c->x & 0xffU);
        buf[off + 3U] = (uint8_t)(c->x >> 8);
        buf[off + 4U] = (uint8_t)(c->y & 0xffU);
        buf[off + 5U] = (uint8_t)(c->y >> 8);
        reportedCount++;
    }
    buf[TB376FC_TOUCH_HID_REPORT_BYTES - 1U] = reportedCount;
    *outLen = TB376FC_TOUCH_HID_REPORT_BYTES;
    return TB376FC_TOUCH_OK;
}

static inline int tb376fcTouchBuildHidInputReport(
    const struct Tb376fcTouchMappedFrame *frame,
    uint8_t *buf,
    size_t bufCap,
    size_t *outLen) {
    return tb376fcTouchBuildHidInputReportEx(frame, 0U, buf, bufCap, outLen);
}

#ifdef __cplusplus
}
#endif

#endif
