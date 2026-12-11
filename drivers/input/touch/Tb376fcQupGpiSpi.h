// SPDX-License-Identifier: BSD-2-Clause-Patent
// Qualcomm SM8735 QUPv3_1 SE4 (spi@a90000) + gpi_dma1 GPII_0 (0xa10000)
// Pure-polling GPI/GSI SPI engine strictly following QUPV3-GPI-SPI-SPEC.md.
#ifndef TB376FC_QUP_GPI_SPI_H
#define TB376FC_QUP_GPI_SPI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

// Hardware physical windows (QUPV3-GPI-SPI-SPEC.md §1, §2.1)
#define TB376FC_GPI_DMA1_BASE             0x00a00000ULL
#define TB376FC_GPI_EE_OFFSET             0x00010000ULL
#define TB376FC_GPII0_BASE                0x00a10000ULL
#define TB376FC_GPII0_SIZE                0x00004000ULL
#define TB376FC_GPI_QUP1_SE4_BASE         0x00a90000ULL
#define TB376FC_GPI_QUP1_SE4_SIZE         0x00004000ULL

#define TB376FC_GPI_SE4_ID                4U
#define TB376FC_GPI_PROTO_SPI             1U
#define TB376FC_GPI_CH_TX                 0U
#define TB376FC_GPI_CH_RX                 1U
#define TB376FC_GPI_EV_CH                 0U

// Ring geometry (16-byte TREs/EREs, ev_factor=1 -> EV=128 slots, CH=64 slots)
#define TB376FC_GPI_TRE_BYTES             16U
#define TB376FC_GPI_CH_RING_ELEMS         64U
#define TB376FC_GPI_CH_RING_BYTES         (TB376FC_GPI_CH_RING_ELEMS * TB376FC_GPI_TRE_BYTES)   // 1024 B
#define TB376FC_GPI_EV_RING_ELEMS         128U
#define TB376FC_GPI_EV_RING_BYTES         (TB376FC_GPI_EV_RING_ELEMS * TB376FC_GPI_TRE_BYTES)   // 2048 B
#define TB376FC_GPI_MAX_XFER_LEN          0x00ffffffU

// SE4 registers used for GENI_GPI_DMA selection (QUPV3-GPI-SPI-SPEC.md §2.4)
#define TB376FC_GPI_SE_OUTPUT_CTRL        0x0024U
#define TB376FC_GPI_SE_GENI_CGC_CTRL      0x0028U
#define TB376FC_GPI_SE_IF_DISABLE_RO      0x0064U
#define TB376FC_GPI_SE_FW_REVISION_RO     0x0068U
#define TB376FC_GPI_SE_CLK_SEL            0x007cU
#define TB376FC_GPI_SE_SPI_DEMUX_OUT_INV  0x024cU
#define TB376FC_GPI_SE_SPI_DEMUX_SEL      0x0250U
#define TB376FC_GPI_SE_DMA_MODE_EN        0x0258U
#define TB376FC_GPI_SE_M_IRQ_EN           0x0614U
#define TB376FC_GPI_SE_M_IRQ_CLEAR        0x0618U
#define TB376FC_GPI_SE_S_IRQ_EN           0x0644U
#define TB376FC_GPI_SE_S_IRQ_CLEAR        0x0648U
#define TB376FC_GPI_SE_DMA_TX_IRQ_CLR     0x0c44U
#define TB376FC_GPI_SE_DMA_RX_IRQ_CLR     0x0d44U
#define TB376FC_GPI_SE_GSI_EVENT_EN       0x0e18U
#define TB376FC_GPI_SE_IRQ_EN             0x0e1cU
#define TB376FC_GPI_SE_DMA_GENERAL_CFG    0x0e30U

// GPII_0 transfer channel registers (offsets from GPII_0_BASE = 0x00a10000)
#define TB376FC_GPI_CH_STRIDE             0x0080U
#define TB376FC_GPI_CH_CNTXT_0_CONFIG(ch)        (0x0000U + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))
#define TB376FC_GPI_CH_CNTXT_1_R_LENGTH(ch)      (0x0004U + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))
#define TB376FC_GPI_CH_CNTXT_2_RING_BASE_LSB(ch) (0x0008U + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))
#define TB376FC_GPI_CH_CNTXT_3_RING_BASE_MSB(ch) (0x000cU + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))
#define TB376FC_GPI_CH_CNTXT_4_RING_RP_LSB(ch)   (0x0010U + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))
#define TB376FC_GPI_CH_CNTXT_5_RING_RP_MSB(ch)   (0x0014U + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))
#define TB376FC_GPI_CH_CNTXT_6_RING_WP_LSB(ch)   (0x0018U + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))
#define TB376FC_GPI_CH_CNTXT_7_RING_WP_MSB(ch)   (0x001cU + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))
#define TB376FC_GPI_CH_SCRATCH_0(ch)             (0x005cU + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))
#define TB376FC_GPI_CH_SCRATCH_1(ch)             (0x0060U + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))
#define TB376FC_GPI_CH_SCRATCH_2(ch)             (0x0064U + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))
#define TB376FC_GPI_CH_SCRATCH_3(ch)             (0x0068U + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))
#define TB376FC_GPI_CH_SCRATCH_4(ch)             (0x006cU + ((uint32_t)(ch) * TB376FC_GPI_CH_STRIDE))

// GPII_0 event ring context (EV_CH_0 @ +0x1000)
#define TB376FC_GPI_EV_CNTXT_0_CONFIG            0x1000U
#define TB376FC_GPI_EV_CNTXT_1_R_LENGTH          0x1004U
#define TB376FC_GPI_EV_CNTXT_2_RING_BASE_LSB     0x1008U
#define TB376FC_GPI_EV_CNTXT_3_RING_BASE_MSB     0x100cU
#define TB376FC_GPI_EV_CNTXT_4_RING_RP_LSB       0x1010U
#define TB376FC_GPI_EV_CNTXT_5_RING_RP_MSB       0x1014U
#define TB376FC_GPI_EV_CNTXT_6_RING_WP_LSB       0x1018U
#define TB376FC_GPI_EV_CNTXT_7_RING_WP_MSB       0x101cU
#define TB376FC_GPI_EV_CNTXT_8_RING_INT_MOD      0x1020U
#define TB376FC_GPI_EV_CNTXT_10_RING_MSI_LSB     0x1028U
#define TB376FC_GPI_EV_CNTXT_11_RING_MSI_MSB     0x102cU
#define TB376FC_GPI_EV_CNTXT_12_RING_RP_UPD_LSB  0x1030U
#define TB376FC_GPI_EV_CNTXT_13_RING_RP_UPD_MSB  0x1034U

// GPII_0 doorbells (+0x2000)
#define TB376FC_GPI_CH_DOORBELL_0(ch)            (0x2000U + ((uint32_t)(ch) * 0x08U))
#define TB376FC_GPI_CH_DOORBELL_1(ch)            (0x2004U + ((uint32_t)(ch) * 0x08U))
#define TB376FC_GPI_EV_DOORBELL_0                0x2100U
#define TB376FC_GPI_EV_DOORBELL_1                0x2104U

// GPII_0 commands & IRQ control (+0x3000)
#define TB376FC_GPI_CH_CMD                       0x3008U
#define TB376FC_GPI_EV_CH_CMD                    0x3010U
#define TB376FC_GPI_CNTXT_TYPE_IRQ               0x3080U
#define TB376FC_GPI_CNTXT_TYPE_IRQ_MSK           0x3088U
#define TB376FC_GPI_CNTXT_SRC_CH_IRQ             0x3090U
#define TB376FC_GPI_CNTXT_SRC_EV_CH_IRQ          0x3094U
#define TB376FC_GPI_CNTXT_SRC_CH_IRQ_MSK         0x3098U
#define TB376FC_GPI_CNTXT_SRC_EV_CH_IRQ_MSK      0x309cU
#define TB376FC_GPI_CNTXT_SRC_CH_IRQ_CLR         0x30a0U
#define TB376FC_GPI_CNTXT_SRC_EV_CH_IRQ_CLR      0x30a4U
#define TB376FC_GPI_CNTXT_SRC_IEOB_IRQ           0x30b0U
#define TB376FC_GPI_CNTXT_SRC_IEOB_IRQ_MSK       0x30b8U
#define TB376FC_GPI_CNTXT_SRC_IEOB_IRQ_CLR       0x30c0U
#define TB376FC_GPI_CNTXT_GLOB_IRQ_STTS          0x3100U
#define TB376FC_GPI_CNTXT_GLOB_IRQ_EN            0x3108U
#define TB376FC_GPI_CNTXT_GLOB_IRQ_CLR           0x3110U
#define TB376FC_GPI_ERROR_INT_EN                 0x3120U
#define TB376FC_GPI_CNTXT_INTSET                 0x3180U
#define TB376FC_GPI_CNTXT_MSI_BASE_LSB           0x3188U
#define TB376FC_GPI_CNTXT_MSI_BASE_MSB           0x318cU
#define TB376FC_GPI_ERROR_LOG                    0x3200U
#define TB376FC_GPI_CNTXT_SCRATCH_0              0x3400U
#define TB376FC_GPI_CNTXT_SCRATCH_1              0x3404U

// GPII_0 command opcodes (bits [31:24]) and channel states (CNTXT_0[23:20])
#define TB376FC_GPI_CMD_ALLOCATE                 0x00U
#define TB376FC_GPI_CMD_START                    0x01U
#define TB376FC_GPI_CMD_STOP                     0x02U
#define TB376FC_GPI_CMD_RESET                    0x09U
#define TB376FC_GPI_CMD_DE_ALLOC                 0x0aU

#define TB376FC_GPI_STATE_NOT_ALLOCATED          0x0U
#define TB376FC_GPI_STATE_ALLOCATED              0x1U
#define TB376FC_GPI_STATE_STARTED                0x2U
#define TB376FC_GPI_STATE_STOPPED                0x3U

#define TB376FC_GPI_IRQ_TYPE_CH_CTRL             (1U << 0)
#define TB376FC_GPI_IRQ_TYPE_EV_CTRL             (1U << 1)
#define TB376FC_GPI_IRQ_TYPE_GLOB_ERR            (1U << 2)
#define TB376FC_GPI_IRQ_TYPE_IEOB                (1U << 3)

// TRE types & flags (QUPV3-GPI-SPI-SPEC.md §3)
#define TB376FC_GPI_TRE_TYPE_DMA_W_BUF           0x10U
#define TB376FC_GPI_TRE_TYPE_GO                  0x20U
#define TB376FC_GPI_TRE_TYPE_CONFIG0             0x22U

#define TB376FC_GPI_TRE_FLAG_CHAIN               (1U << 0)
#define TB376FC_GPI_TRE_FLAG_IEOB                (1U << 8)
#define TB376FC_GPI_TRE_FLAG_IEOT                (1U << 9)
#define TB376FC_GPI_TRE_FLAG_LINK_RX             (1U << 11)

#define TB376FC_GPI_SPI_CMD_TX_ONLY              1U
#define TB376FC_GPI_SPI_CMD_RX_ONLY              2U
#define TB376FC_GPI_SPI_CMD_TX_RX                3U

// Event Ring Element (ERE) codes and types (§2.5)
#define TB376FC_GPI_ERE_TYPE_XFER_COMPLETE       0x22U
#define TB376FC_GPI_ERE_TYPE_IMMEDIATE_DATA      0x30U
#define TB376FC_GPI_ERE_TYPE_QUP_NOTIF           0x31U
#define TB376FC_GPI_ERE_TYPE_STALE               0xffU

#define TB376FC_GPI_ERE_CODE_SUCCESS             0x01U
#define TB376FC_GPI_ERE_CODE_EOT                 0x02U
#define TB376FC_GPI_ERE_CODE_EOB                 0x04U
#define TB376FC_GPI_ERE_CODE_UNEXP_ERR           0x10U

// SPI mode bits matching GeniSpi.h
#define TB376FC_GPI_SPI_CPHA                     0x01U
#define TB376FC_GPI_SPI_CPOL                     0x02U
#define TB376FC_GPI_SPI_LOOP                     0x20U

// Error codes (matching GeniSpi negative errno convention)
#define TB376FC_GPI_OK                           0
#define TB376FC_GPI_ERR_PARAM                    (-22)
#define TB376FC_GPI_ERR_PROTO                    (-71)
#define TB376FC_GPI_ERR_NODEV                    (-19)
#define TB376FC_GPI_ERR_TIMEOUT                  (-110)
#define TB376FC_GPI_ERR_IO                       (-5)
#define TB376FC_GPI_ERR_NOTSUP                   (-95)

#define TB376FC_GPI_DEFAULT_CMD_POLL_LIMIT       50000U
#define TB376FC_GPI_DEFAULT_XFER_POLL_LIMIT      200000U

struct Tb376fcGpiIoOps {
    void *ctx;
    uint32_t (*rd32)(void *ctx, uint32_t reg);
    void (*wr32)(void *ctx, uint32_t reg, uint32_t val);
    void (*delayUs)(void *ctx, uint32_t us);
};

struct Tb376fcGpiCacheOps {
    void *ctx;
    void (*clean)(void *ctx, void *va, size_t len);
    void (*cleanInval)(void *ctx, void *va, size_t len);
    void (*inval)(void *ctx, void *va, size_t len);
    void (*dsbIshst)(void *ctx);
    void (*dsbSy)(void *ctx);
};

struct Tb376fcGpiEvent {
    uint64_t trePtr;
    uint32_t length;
    uint8_t code;
    uint16_t status;
    uint8_t type;
    uint8_t chid;
};

struct Tb376fcQupGpiSpi {
    struct Tb376fcGpiIoOps se;
    struct Tb376fcGpiIoOps gpi;
    struct Tb376fcGpiCacheOps cache;

    // Physically contiguous DMA rings (EV: >=2048 B aligned to 2048; TX/RX: >=1024 B aligned to 1024)
    uint8_t *evRingVirt;
    uint64_t evRingPhys;
    size_t evRingBytes;

    uint8_t *txRingVirt;
    uint64_t txRingPhys;
    size_t txRingBytes;

    uint8_t *rxRingVirt;
    uint64_t rxRingPhys;
    size_t rxRingBytes;

    // Contiguous TX/RX staging DMA buffers
    uint8_t *txBufVirt;
    uint64_t txBufPhys;
    uint8_t *rxBufVirt;
    uint64_t rxBufPhys;
    size_t dmaBufSize;

    // SPI parameters
    uint32_t seId;
    uint32_t speedHz;
    uint32_t sclkHz;
    uint32_t clkSel;
    uint32_t spiMode;
    uint32_t chipSelect;
    uint32_t bpw;
    uint32_t cmdPollLimit;
    uint32_t xferPollLimit;

    // Runtime ring indices & state
    uint32_t txWpIdx;
    uint32_t rxWpIdx;
    uint32_t evRpOff;
    uint32_t protocol;
    uint32_t ifDisable;
    bool configDirty;
    bool initialized;
    bool quiesced;

    // Telemetry & fault snapshot
    uint32_t snapCh0Cfg;
    uint32_t snapCh0Rp;
    uint32_t snapCh0Wp;
    uint32_t snapCh1Cfg;
    uint32_t snapCh1Rp;
    uint32_t snapEvCfg;
    uint32_t snapEvWp;
    uint32_t snapTypeIrq;
    uint32_t snapSrcIeob;
    uint32_t snapSeStatus;
    uint32_t snapSeDmaEn;
    uint32_t snapSeGsiEv;
    uint32_t xferCount;
    uint32_t errCount;
    uint32_t recoveryCount;
    uint32_t lastEvWpLsb;
    uint32_t lastGlobIrq;
    uint32_t lastErrorLog;
    uint32_t lastTxChState;
    uint32_t lastRxChState;
    uint32_t lastEvChState;
    uint32_t lastRxBytes;
    uint32_t lastEreLen;
    uint16_t lastEreStatus;
    uint8_t lastEreCode;
    uint8_t lastEreType;
    uint8_t lastEreChid;
};

static inline uint32_t tb376fcGpiLo32(uint64_t v) {
    return (uint32_t)(v & 0xffffffffULL);
}

static inline uint32_t tb376fcGpiHi32(uint64_t v) {
    return (uint32_t)(v >> 32);
}

static inline void tb376fcGpiDsbIshst(const struct Tb376fcQupGpiSpi *ctx) {
    if (ctx != NULL && ctx->cache.dsbIshst != NULL) {
        ctx->cache.dsbIshst(ctx->cache.ctx);
    } else {
#if defined(__arm64__) || defined(__aarch64__)
        __asm__ volatile("dsb ishst" ::: "memory");
#else
        __atomic_thread_fence(__ATOMIC_RELEASE);
#endif
    }
}

static inline void tb376fcGpiDsbSy(const struct Tb376fcQupGpiSpi *ctx) {
    if (ctx != NULL && ctx->cache.dsbSy != NULL) {
        ctx->cache.dsbSy(ctx->cache.ctx);
    } else {
#if defined(__arm64__) || defined(__aarch64__)
        __asm__ volatile("dsb sy" ::: "memory");
#else
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
    }
}

static inline void tb376fcGpiCacheClean(const struct Tb376fcQupGpiSpi *ctx, void *va, size_t len) {
    if (ctx != NULL && ctx->cache.clean != NULL && va != NULL && len > 0U) {
        ctx->cache.clean(ctx->cache.ctx, va, len);
    }
}

static inline void tb376fcGpiCacheCleanInval(const struct Tb376fcQupGpiSpi *ctx, void *va, size_t len) {
    if (ctx != NULL && ctx->cache.cleanInval != NULL && va != NULL && len > 0U) {
        ctx->cache.cleanInval(ctx->cache.ctx, va, len);
    }
}

static inline void tb376fcGpiCacheInval(const struct Tb376fcQupGpiSpi *ctx, void *va, size_t len) {
    if (ctx != NULL && ctx->cache.inval != NULL && va != NULL && len > 0U) {
        ctx->cache.inval(ctx->cache.ctx, va, len);
    }
}

static inline uint32_t tb376fcGpiRd(const struct Tb376fcQupGpiSpi *ctx, uint32_t reg) {
    return ctx->gpi.rd32(ctx->gpi.ctx, reg);
}

static inline void tb376fcGpiWr(const struct Tb376fcQupGpiSpi *ctx, uint32_t reg, uint32_t val) {
    ctx->gpi.wr32(ctx->gpi.ctx, reg, val);
}

static inline uint32_t tb376fcGpiSeRd(const struct Tb376fcQupGpiSpi *ctx, uint32_t reg) {
    return ctx->se.rd32(ctx->se.ctx, reg);
}

static inline void tb376fcGpiSeWr(const struct Tb376fcQupGpiSpi *ctx, uint32_t reg, uint32_t val) {
    ctx->se.wr32(ctx->se.ctx, reg, val);
}

static inline void tb376fcGpiDelayUs(const struct Tb376fcQupGpiSpi *ctx, uint32_t us) {
    if (ctx != NULL && ctx->gpi.delayUs != NULL) {
        ctx->gpi.delayUs(ctx->gpi.ctx, us);
    } else if (ctx != NULL && ctx->se.delayUs != NULL) {
        ctx->se.delayUs(ctx->se.ctx, us);
    }
}

static inline uint32_t tb376fcGpiStateFromCntxt0(uint32_t cntxt0) {
    return (cntxt0 >> 20) & 0xfU;
}

static inline void tb376fcGpiWriteTre(uint8_t *slot, uint32_t dw0, uint32_t dw1, uint32_t dw2, uint32_t dw3) {
    const uint32_t words[4] = { dw0, dw1, dw2, dw3 };
    for (size_t i = 0U; i < 4U; ++i) {
        const uint32_t w = words[i];
        const size_t off = i * 4U;
        slot[off + 0U] = (uint8_t)(w & 0xffU);
        slot[off + 1U] = (uint8_t)((w >> 8) & 0xffU);
        slot[off + 2U] = (uint8_t)((w >> 16) & 0xffU);
        slot[off + 3U] = (uint8_t)((w >> 24) & 0xffU);
    }
}

static inline void tb376fcGpiDecodeEvent(const uint8_t *raw, struct Tb376fcGpiEvent *out) {
    out->trePtr =
        ((uint64_t)raw[0]) |
        ((uint64_t)raw[1] << 8) |
        ((uint64_t)raw[2] << 16) |
        ((uint64_t)raw[3] << 24) |
        ((uint64_t)raw[4] << 32) |
        ((uint64_t)raw[5] << 40) |
        ((uint64_t)raw[6] << 48) |
        ((uint64_t)raw[7] << 56);
    out->length = ((uint32_t)raw[8]) | ((uint32_t)raw[9] << 8) | ((uint32_t)raw[10] << 16);
    out->code = raw[11];
    out->status = (uint16_t)(((uint16_t)raw[12]) | ((uint16_t)raw[13] << 8));
    out->type = raw[14];
    out->chid = raw[15];
}

static inline bool tb376fcGpiSendChCmd(
    struct Tb376fcQupGpiSpi *ctx,
    uint32_t chid,
    uint32_t opcode,
    uint32_t expectedState) {
    const uint32_t limit = ctx->cmdPollLimit ? ctx->cmdPollLimit : TB376FC_GPI_DEFAULT_CMD_POLL_LIMIT;
    tb376fcGpiWr(ctx, TB376FC_GPI_CH_CMD, (opcode << 24) | (chid & 0x1fU));
    for (uint32_t i = 0U; i < limit; ++i) {
        const uint32_t st = tb376fcGpiStateFromCntxt0(
            tb376fcGpiRd(ctx, TB376FC_GPI_CH_CNTXT_0_CONFIG(chid)));
        const uint32_t irq = tb376fcGpiRd(ctx, TB376FC_GPI_CNTXT_SRC_CH_IRQ);
        if ((irq & (1U << chid)) != 0U) {
            tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SRC_CH_IRQ_CLR, (1U << chid));
        }
        if (st == expectedState) {
            return true;
        }
        tb376fcGpiDelayUs(ctx, 1U);
    }
    return false;
}

static inline bool tb376fcGpiSendEvCmd(
    struct Tb376fcQupGpiSpi *ctx,
    uint32_t evChid,
    uint32_t opcode,
    uint32_t expectedState) {
    const uint32_t limit = ctx->cmdPollLimit ? ctx->cmdPollLimit : TB376FC_GPI_DEFAULT_CMD_POLL_LIMIT;
    tb376fcGpiWr(ctx, TB376FC_GPI_EV_CH_CMD, (opcode << 24) | (evChid & 0x1fU));
    for (uint32_t i = 0U; i < limit; ++i) {
        const uint32_t st = tb376fcGpiStateFromCntxt0(tb376fcGpiRd(ctx, TB376FC_GPI_EV_CNTXT_0_CONFIG));
        const uint32_t irq = tb376fcGpiRd(ctx, TB376FC_GPI_CNTXT_SRC_EV_CH_IRQ);
        if ((irq & (1U << evChid)) != 0U) {
            tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SRC_EV_CH_IRQ_CLR, (1U << evChid));
        }
        if (st == expectedState) {
            return true;
        }
        tb376fcGpiDelayUs(ctx, 1U);
    }
    return false;
}

static inline bool tb376fcGpiTeardownChannel(struct Tb376fcQupGpiSpi *ctx, uint32_t chid) {
    uint32_t state = tb376fcGpiStateFromCntxt0(tb376fcGpiRd(ctx, TB376FC_GPI_CH_CNTXT_0_CONFIG(chid)));
    if (state == TB376FC_GPI_STATE_NOT_ALLOCATED) {
        return true;
    }
    if (state == TB376FC_GPI_STATE_STARTED) {
        if (!tb376fcGpiSendChCmd(ctx, chid, TB376FC_GPI_CMD_STOP, TB376FC_GPI_STATE_STOPPED)) {
            return false;
        }
        state = TB376FC_GPI_STATE_STOPPED;
    }
    if (state != TB376FC_GPI_STATE_ALLOCATED) {
        if (!tb376fcGpiSendChCmd(ctx, chid, TB376FC_GPI_CMD_RESET, TB376FC_GPI_STATE_ALLOCATED)) {
            return false;
        }
    } else {
        // Channel was in ALLOCATED state; RESET is idempotent to clear scratch/ring pointers before DE_ALLOC.
        if (!tb376fcGpiSendChCmd(ctx, chid, TB376FC_GPI_CMD_RESET, TB376FC_GPI_STATE_ALLOCATED)) {
            return false;
        }
    }
    if (!tb376fcGpiSendChCmd(ctx, chid, TB376FC_GPI_CMD_DE_ALLOC, TB376FC_GPI_STATE_NOT_ALLOCATED)) {
        return false;
    }
    return true;
}

static inline bool tb376fcGpiTeardownEvChannel(struct Tb376fcQupGpiSpi *ctx) {
    const uint32_t state = tb376fcGpiStateFromCntxt0(tb376fcGpiRd(ctx, TB376FC_GPI_EV_CNTXT_0_CONFIG));
    if (state == TB376FC_GPI_STATE_NOT_ALLOCATED) {
        return true;
    }
    if (!tb376fcGpiSendEvCmd(ctx, TB376FC_GPI_EV_CH, TB376FC_GPI_CMD_RESET, TB376FC_GPI_STATE_ALLOCATED)) {
        return false;
    }
    if (!tb376fcGpiSendEvCmd(ctx, TB376FC_GPI_EV_CH, TB376FC_GPI_CMD_DE_ALLOC, TB376FC_GPI_STATE_NOT_ALLOCATED)) {
        return false;
    }
    return true;
}

// Quiesce CH_0, CH_1, and EV_CH_0 (STOP -> RESET -> DE_ALLOC).
// Callers MUST NOT free DMA rings or DMA buffers if this returns false.
static inline bool tb376fcGpiSpiQuiesce(struct Tb376fcQupGpiSpi *ctx) {
    if (ctx == NULL || ctx->gpi.rd32 == NULL || ctx->gpi.wr32 == NULL) {
        return false;
    }
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_TYPE_IRQ_MSK, 0U);
    tb376fcGpiDsbSy(ctx);

    const bool txOk = tb376fcGpiTeardownChannel(ctx, TB376FC_GPI_CH_TX);
    const bool rxOk = tb376fcGpiTeardownChannel(ctx, TB376FC_GPI_CH_RX);
    const bool evOk = (txOk && rxOk) ? tb376fcGpiTeardownEvChannel(ctx) : false;

    ctx->lastTxChState = tb376fcGpiStateFromCntxt0(tb376fcGpiRd(ctx, TB376FC_GPI_CH_CNTXT_0_CONFIG(TB376FC_GPI_CH_TX)));
    ctx->lastRxChState = tb376fcGpiStateFromCntxt0(tb376fcGpiRd(ctx, TB376FC_GPI_CH_CNTXT_0_CONFIG(TB376FC_GPI_CH_RX)));
    ctx->lastEvChState = tb376fcGpiStateFromCntxt0(tb376fcGpiRd(ctx, TB376FC_GPI_EV_CNTXT_0_CONFIG));

    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SRC_CH_IRQ_CLR, 0xffffffffU);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SRC_EV_CH_IRQ_CLR, 0xffffffffU);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SRC_IEOB_IRQ_CLR, 0xffffffffU);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_GLOB_IRQ_CLR, 0xffffffffU);

    const bool allIdle = txOk && rxOk && evOk &&
                         (ctx->lastTxChState == TB376FC_GPI_STATE_NOT_ALLOCATED) &&
                         (ctx->lastRxChState == TB376FC_GPI_STATE_NOT_ALLOCATED) &&
                         (ctx->lastEvChState == TB376FC_GPI_STATE_NOT_ALLOCATED);
    ctx->initialized = false;
    ctx->quiesced = allIdle;
    return allIdle;
}

static inline int tb376fcGpiProgramRingsAndStart(struct Tb376fcQupGpiSpi *ctx) {
    // Zero and flush all rings before programming CNTXT registers
    memset(ctx->evRingVirt, 0, TB376FC_GPI_EV_RING_BYTES);
    memset(ctx->txRingVirt, 0, TB376FC_GPI_CH_RING_BYTES);
    memset(ctx->rxRingVirt, 0, TB376FC_GPI_CH_RING_BYTES);
    tb376fcGpiCacheCleanInval(ctx, ctx->evRingVirt, TB376FC_GPI_EV_RING_BYTES);
    tb376fcGpiCacheCleanInval(ctx, ctx->txRingVirt, TB376FC_GPI_CH_RING_BYTES);
    tb376fcGpiCacheCleanInval(ctx, ctx->rxRingVirt, TB376FC_GPI_CH_RING_BYTES);
    tb376fcGpiDsbIshst(ctx);

    ctx->txWpIdx = 0U;
    ctx->rxWpIdx = 0U;
    ctx->evRpOff = 0U;
    ctx->configDirty = true;

    // Step 4: Configure GPII_0 interrupt / context registers (matches msm_gpi.ko gpi_config_interrupts,
    // keeping CNTXT_TYPE_IRQ_MSK = 0 for polling while setting CNTXT_INTSET = 1 for IRQ mode).
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SRC_CH_IRQ_MSK, 0x3U);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SRC_EV_CH_IRQ_MSK, 0x1U);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SRC_IEOB_IRQ_MSK, 0x1U);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_GLOB_IRQ_EN, 0x1U);
    tb376fcGpiWr(ctx, TB376FC_GPI_ERROR_INT_EN, 0xfU);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_MSI_BASE_LSB, 0x0U);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_MSI_BASE_MSB, 0x0U);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SCRATCH_0, 0x0U);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SCRATCH_1, 0x0U);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_INTSET, 0x1U);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_TYPE_IRQ_MSK, 0x0U);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SRC_CH_IRQ_CLR, 0xffffffffU);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SRC_EV_CH_IRQ_CLR, 0xffffffffU);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SRC_IEOB_IRQ_CLR, 0xffffffffU);
    tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_GLOB_IRQ_CLR, 0xffffffffU);
    tb376fcGpiWr(ctx, TB376FC_GPI_ERROR_LOG, 0x0U);
    tb376fcGpiDsbSy(ctx);

    // Step 5: Allocate & program EV_CH_0 (+0x1000)
    // Per msm_gpi.ko gpi_alloc_ev_chan (0x95f0..95fc): ELEMENT_SIZE=16<<24 | INTYPE_IRQ=1<<16 | CHTYPE=2.
    if (!tb376fcGpiSendEvCmd(ctx, TB376FC_GPI_EV_CH, TB376FC_GPI_CMD_ALLOCATE, TB376FC_GPI_STATE_ALLOCATED)) {
        return TB376FC_GPI_ERR_TIMEOUT;
    }
    tb376fcGpiWr(ctx, TB376FC_GPI_EV_CNTXT_0_CONFIG,
                 (TB376FC_GPI_TRE_BYTES << 24) | (1U << 16) | 0x2U);
    tb376fcGpiWr(ctx, TB376FC_GPI_EV_CNTXT_1_R_LENGTH, TB376FC_GPI_EV_RING_BYTES);
    tb376fcGpiWr(ctx, TB376FC_GPI_EV_CNTXT_2_RING_BASE_LSB, tb376fcGpiLo32(ctx->evRingPhys));
    tb376fcGpiWr(ctx, TB376FC_GPI_EV_CNTXT_3_RING_BASE_MSB, tb376fcGpiHi32(ctx->evRingPhys));
    tb376fcGpiWr(ctx, TB376FC_GPI_EV_CNTXT_8_RING_INT_MOD, 0U);
    tb376fcGpiWr(ctx, TB376FC_GPI_EV_CNTXT_10_RING_MSI_LSB, 0U);
    tb376fcGpiWr(ctx, TB376FC_GPI_EV_CNTXT_11_RING_MSI_MSB, 0U);
    tb376fcGpiWr(ctx, TB376FC_GPI_EV_CNTXT_12_RING_RP_UPD_LSB, 0U);
    tb376fcGpiWr(ctx, TB376FC_GPI_EV_CNTXT_13_RING_RP_UPD_MSB, 0U);
    tb376fcGpiWr(ctx, TB376FC_GPI_EV_DOORBELL_1, tb376fcGpiHi32(ctx->evRingPhys));
    tb376fcGpiDsbIshst(ctx);
    /* Per msm_gpi.ko gpi_alloc_ev_chan (0x9694..96d0): arm EV_DOORBELL_0 to
     * ev_phys + EV_RING_BYTES - 16 (last valid slot = 0x7f0), NOT ev_phys + 0x800
     * (which aliases ev_phys + 0x000 == EV_RP and makes GSI see the EV ring as full!). */
    tb376fcGpiWr(ctx, TB376FC_GPI_EV_DOORBELL_0,
                 tb376fcGpiLo32(ctx->evRingPhys + TB376FC_GPI_EV_RING_BYTES - TB376FC_GPI_TRE_BYTES));

    // Step 6: Allocate & program CH_0 (TX) and CH_1 (RX)
    const uint32_t seId = ctx->seId & 0xfU;
    const uint64_t ringPhys[2] = { ctx->txRingPhys, ctx->rxRingPhys };
    const uint32_t scratch1[2] = {
        (1U << 16) | (TB376FC_GPI_PROTO_SPI << 4) | seId,  // TX: 0x00010014 for SE4
        (0U << 16) | (TB376FC_GPI_PROTO_SPI << 4) | seId   // RX: 0x00000014 for SE4
    };
    for (uint32_t ch = 0U; ch < 2U; ++ch) {
        if (!tb376fcGpiSendChCmd(ctx, ch, TB376FC_GPI_CMD_ALLOCATE, TB376FC_GPI_STATE_ALLOCATED)) {
            (void)tb376fcGpiSpiQuiesce(ctx);
            return TB376FC_GPI_ERR_TIMEOUT;
        }
        // Per msm_gpi.ko gpi_probe (0x4980/0x49f0) & gpi_alloc_chan (0x3804..38cc):
        // CH_CNTXT_0: ELEMENT_SIZE=16<<24 | CHTYPE_DIR(1=OUTBOUND/TX ch0, 0=INBOUND/RX ch1)<<3 | CHTYPE_GPI=2.
        // SCRATCH_1..4 written before SCRATCH_0=1.
        const uint32_t chDir = (ch == TB376FC_GPI_CH_TX) ? 1U : 0U;
        const uint32_t chCfg = (TB376FC_GPI_TRE_BYTES << 24) | (chDir << 3) | 0x2U;
        tb376fcGpiWr(ctx, TB376FC_GPI_CH_CNTXT_0_CONFIG(ch), chCfg);
        tb376fcGpiWr(ctx, TB376FC_GPI_CH_CNTXT_1_R_LENGTH(ch), TB376FC_GPI_CH_RING_BYTES);
        tb376fcGpiWr(ctx, TB376FC_GPI_CH_CNTXT_2_RING_BASE_LSB(ch), tb376fcGpiLo32(ringPhys[ch]));
        tb376fcGpiWr(ctx, TB376FC_GPI_CH_CNTXT_3_RING_BASE_MSB(ch), tb376fcGpiHi32(ringPhys[ch]));
        tb376fcGpiWr(ctx, TB376FC_GPI_CH_DOORBELL_1(ch), tb376fcGpiHi32(ringPhys[ch]));
        tb376fcGpiWr(ctx, TB376FC_GPI_CH_SCRATCH_1(ch), scratch1[ch]);
        tb376fcGpiWr(ctx, TB376FC_GPI_CH_SCRATCH_2(ch), 0U);
        tb376fcGpiWr(ctx, TB376FC_GPI_CH_SCRATCH_3(ch), 0U);
        tb376fcGpiWr(ctx, TB376FC_GPI_CH_SCRATCH_4(ch), 0U);
        tb376fcGpiWr(ctx, TB376FC_GPI_CH_SCRATCH_0(ch), 0x1U);
        tb376fcGpiDsbIshst(ctx);
    }

    // Step 7: Start RX channel first, then TX channel
    if (!tb376fcGpiSendChCmd(ctx, TB376FC_GPI_CH_RX, TB376FC_GPI_CMD_START, TB376FC_GPI_STATE_STARTED) ||
        !tb376fcGpiSendChCmd(ctx, TB376FC_GPI_CH_TX, TB376FC_GPI_CMD_START, TB376FC_GPI_STATE_STARTED)) {
        (void)tb376fcGpiSpiQuiesce(ctx);
        return TB376FC_GPI_ERR_TIMEOUT;
    }

    ctx->lastTxChState = TB376FC_GPI_STATE_STARTED;
    ctx->lastRxChState = TB376FC_GPI_STATE_STARTED;
    ctx->lastEvChState = TB376FC_GPI_STATE_ALLOCATED;
    ctx->initialized = true;
    ctx->quiesced = false;
    return TB376FC_GPI_OK;
}

static inline int tb376fcGpiSpiInit(struct Tb376fcQupGpiSpi *ctx) {
    if (ctx == NULL ||
        ctx->se.rd32 == NULL || ctx->se.wr32 == NULL ||
        ctx->gpi.rd32 == NULL || ctx->gpi.wr32 == NULL ||
        ctx->evRingVirt == NULL || ctx->evRingPhys == 0ULL ||
        ctx->txRingVirt == NULL || ctx->txRingPhys == 0ULL ||
        ctx->rxRingVirt == NULL || ctx->rxRingPhys == 0ULL ||
        ctx->txBufVirt == NULL || ctx->txBufPhys == 0ULL ||
        ctx->rxBufVirt == NULL || ctx->rxBufPhys == 0ULL) {
        return TB376FC_GPI_ERR_PARAM;
    }
    if (ctx->evRingBytes < TB376FC_GPI_EV_RING_BYTES ||
        ctx->txRingBytes < TB376FC_GPI_CH_RING_BYTES ||
        ctx->rxRingBytes < TB376FC_GPI_CH_RING_BYTES ||
        ctx->dmaBufSize == 0U ||
        (ctx->evRingPhys & (TB376FC_GPI_EV_RING_BYTES - 1ULL)) != 0ULL ||
        (ctx->txRingPhys & (TB376FC_GPI_CH_RING_BYTES - 1ULL)) != 0ULL ||
        (ctx->rxRingPhys & (TB376FC_GPI_CH_RING_BYTES - 1ULL)) != 0ULL) {
        return TB376FC_GPI_ERR_PARAM;
    }

    if (ctx->seId == 0U) {
        ctx->seId = TB376FC_GPI_SE4_ID;
    }
    if (ctx->bpw == 0U) {
        ctx->bpw = 8U;
    }
    if (ctx->bpw < 4U || ctx->bpw > 32U) {
        return TB376FC_GPI_ERR_PARAM;
    }
    if (ctx->sclkHz == 0U) {
        ctx->sclkHz = 19200000U;
    }
    if (ctx->speedHz == 0U) {
        ctx->speedHz = 9600000U;
    }
    if (ctx->cmdPollLimit == 0U) {
        ctx->cmdPollLimit = TB376FC_GPI_DEFAULT_CMD_POLL_LIMIT;
    }
    if (ctx->xferPollLimit == 0U) {
        ctx->xferPollLimit = TB376FC_GPI_DEFAULT_XFER_POLL_LIMIT;
    }

    // Step 2: Confirm SE4 SPI protocol & if_dis == 1, select GENI_GPI_DMA=3
    const uint32_t fwRev = tb376fcGpiSeRd(ctx, TB376FC_GPI_SE_FW_REVISION_RO);
    const uint32_t ifDis = tb376fcGpiSeRd(ctx, TB376FC_GPI_SE_IF_DISABLE_RO);
    ctx->protocol = (fwRev >> 8) & 0xffU;
    ctx->ifDisable = ifDis;
    if (ctx->protocol != TB376FC_GPI_PROTO_SPI) {
        return TB376FC_GPI_ERR_PROTO;
    }
    if ((ifDis & 0x1U) == 0U) {
        return TB376FC_GPI_ERR_NOTSUP;
    }

    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_M_IRQ_CLEAR, 0xffffffffU);
    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_S_IRQ_CLEAR, 0xffffffffU);
    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_DMA_TX_IRQ_CLR, 0xffffffffU);
    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_DMA_RX_IRQ_CLR, 0xffffffffU);
    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_IRQ_EN, 0U);
    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_M_IRQ_EN, 0U);
    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_S_IRQ_EN, 0U);

    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_GENI_CGC_CTRL,
                   tb376fcGpiSeRd(ctx, TB376FC_GPI_SE_GENI_CGC_CTRL) | 0x7fU);
    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_DMA_GENERAL_CFG,
                   tb376fcGpiSeRd(ctx, TB376FC_GPI_SE_DMA_GENERAL_CFG) | 0x0fU);
    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_OUTPUT_CTRL, 0x7fU);

    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_DMA_MODE_EN,
                   tb376fcGpiSeRd(ctx, TB376FC_GPI_SE_DMA_MODE_EN) | 0x1U);
    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_GSI_EVENT_EN, 0x0fU);

    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_CLK_SEL, ctx->clkSel & 0x7U);
    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_SPI_DEMUX_SEL, ctx->chipSelect & 0x7U);
    tb376fcGpiSeWr(ctx, TB376FC_GPI_SE_SPI_DEMUX_OUT_INV, 0U);
    tb376fcGpiDsbSy(ctx);

    // Step 3: Clean up any bootloader leftover state on GPII_0
    if (!tb376fcGpiSpiQuiesce(ctx)) {
        return TB376FC_GPI_ERR_TIMEOUT;
    }

    return tb376fcGpiProgramRingsAndStart(ctx);
}

static inline void tb376fcGpiSpiSetParams(
    struct Tb376fcQupGpiSpi *ctx,
    uint32_t speedHz,
    uint32_t sclkHz,
    uint32_t clkSel,
    uint32_t spiMode,
    uint32_t chipSelect,
    uint32_t bpw) {
    if (ctx == NULL) {
        return;
    }
    if (ctx->speedHz != speedHz || ctx->sclkHz != sclkHz || ctx->clkSel != clkSel ||
        ctx->spiMode != spiMode || ctx->chipSelect != chipSelect || ctx->bpw != bpw) {
        ctx->speedHz = speedHz;
        ctx->sclkHz = sclkHz;
        ctx->clkSel = clkSel;
        ctx->spiMode = spiMode;
        ctx->chipSelect = chipSelect;
        ctx->bpw = bpw;
        ctx->configDirty = true;
    }
}

static inline uint32_t tb376fcGpiComputeClkDiv(uint32_t sclkHz, uint32_t targetHz) {
    if (targetHz == 0U || sclkHz <= targetHz) {
        return 1U;
    }
    uint32_t div = (sclkHz + targetHz - 1U) / targetHz;
    if (div == 0U) {
        div = 1U;
    }
    if (div > 0xfffU) {
        div = 0xfffU;
    }
    return div;
}

static inline void tb376fcGpiEmitTxTre(
    struct Tb376fcQupGpiSpi *ctx,
    uint32_t dw0,
    uint32_t dw1,
    uint32_t dw2,
    uint32_t dw3) {
    const uint32_t idx = ctx->txWpIdx & (TB376FC_GPI_CH_RING_ELEMS - 1U);
    uint8_t *slot = ctx->txRingVirt + ((size_t)idx * TB376FC_GPI_TRE_BYTES);
    tb376fcGpiWriteTre(slot, dw0, dw1, dw2, dw3);
    tb376fcGpiCacheClean(ctx, slot, TB376FC_GPI_TRE_BYTES);
    ctx->txWpIdx = (idx + 1U) & (TB376FC_GPI_CH_RING_ELEMS - 1U);
}

static inline void tb376fcGpiEmitRxTre(
    struct Tb376fcQupGpiSpi *ctx,
    uint32_t dw0,
    uint32_t dw1,
    uint32_t dw2,
    uint32_t dw3) {
    const uint32_t idx = ctx->rxWpIdx & (TB376FC_GPI_CH_RING_ELEMS - 1U);
    uint8_t *slot = ctx->rxRingVirt + ((size_t)idx * TB376FC_GPI_TRE_BYTES);
    tb376fcGpiWriteTre(slot, dw0, dw1, dw2, dw3);
    tb376fcGpiCacheClean(ctx, slot, TB376FC_GPI_TRE_BYTES);
    ctx->rxWpIdx = (idx + 1U) & (TB376FC_GPI_CH_RING_ELEMS - 1U);
}

static inline int tb376fcGpiPollCompletion(
    struct Tb376fcQupGpiSpi *ctx,
    bool expectRx) {
    const uint32_t limit = ctx->xferPollLimit ? ctx->xferPollLimit : TB376FC_GPI_DEFAULT_XFER_POLL_LIMIT;
    bool gotTx = false;
    bool gotRx = !expectRx;
    int result = TB376FC_GPI_ERR_TIMEOUT;

    for (uint32_t poll = 0U; poll < limit; ++poll) {
        const uint32_t typeIrq = tb376fcGpiRd(ctx, TB376FC_GPI_CNTXT_TYPE_IRQ);
        const uint32_t globStts = tb376fcGpiRd(ctx, TB376FC_GPI_CNTXT_GLOB_IRQ_STTS);
        if ((typeIrq & TB376FC_GPI_IRQ_TYPE_GLOB_ERR) != 0U || globStts != 0U) {
            ctx->lastGlobIrq = globStts;
            ctx->lastErrorLog = tb376fcGpiRd(ctx, TB376FC_GPI_ERROR_LOG);
            tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_GLOB_IRQ_CLR, globStts ? globStts : 0xffffffffU);
            tb376fcGpiWr(ctx, TB376FC_GPI_ERROR_LOG, 0U);
            result = TB376FC_GPI_ERR_IO;
            break;
        }

        /* Per msm_gpi.ko gpi_process_events (+0x350 = EV_CH_0 + 0x10):
         * hardware writes events and advances EV_CNTXT_4_RING_RP_LSB (+0x1010),
         * while EV_CNTXT_6_RING_WP_LSB (+0x1018) mirrors our EV_DOORBELL_0 writes. */
        const uint32_t hwEvPtrLsb = tb376fcGpiRd(ctx, TB376FC_GPI_EV_CNTXT_4_RING_RP_LSB);
        ctx->lastEvWpLsb = hwEvPtrLsb;
        const uint32_t evBaseLsb = tb376fcGpiLo32(ctx->evRingPhys);
        const uint32_t evDelta = hwEvPtrLsb - evBaseLsb;
        const bool hwPtrValid = (evDelta < TB376FC_GPI_EV_RING_BYTES) &&
                                ((evDelta & (TB376FC_GPI_TRE_BYTES - 1U)) == 0U);
        uint32_t localRpLsb = tb376fcGpiLo32(ctx->evRingPhys + (uint64_t)ctx->evRpOff);
        bool consumedAny = false;
        bool eventErr = false;

        for (uint32_t drained = 0U;
             hwPtrValid && hwEvPtrLsb != localRpLsb && drained < TB376FC_GPI_EV_RING_ELEMS;
             ++drained) {
            uint8_t *evSlot = ctx->evRingVirt + ctx->evRpOff;
            tb376fcGpiDsbSy(ctx);
            tb376fcGpiCacheInval(ctx, evSlot, TB376FC_GPI_TRE_BYTES);

            struct Tb376fcGpiEvent ere;
            tb376fcGpiDecodeEvent(evSlot, &ere);
            ctx->evRpOff = (ctx->evRpOff + TB376FC_GPI_TRE_BYTES) & (TB376FC_GPI_EV_RING_BYTES - 1U);
            localRpLsb = tb376fcGpiLo32(ctx->evRingPhys + (uint64_t)ctx->evRpOff);
            consumedAny = true;

            ctx->lastEreType = ere.type;
            ctx->lastEreCode = ere.code;
            ctx->lastEreStatus = ere.status;
            ctx->lastEreChid = ere.chid;
            ctx->lastEreLen = ere.length;

            if (ere.type == TB376FC_GPI_ERE_TYPE_XFER_COMPLETE) {
                /* Per msm_gpi.ko gpi_process_events & spi-msm-geni.ko spi_gsi_tx_callback:
                 * only UNEXP_ERR (0x10) in code or status indicates an error; non-zero
                 * status bits on normal completion are non-fatal QUP/GSI status flags. */
                if (ere.code == TB376FC_GPI_ERE_CODE_UNEXP_ERR ||
                    ere.status == TB376FC_GPI_ERE_CODE_UNEXP_ERR) {
                    eventErr = true;
                }
                if (ere.chid == TB376FC_GPI_CH_TX) {
                    gotTx = true;
                } else if (ere.chid == TB376FC_GPI_CH_RX) {
                    gotRx = true;
                    ctx->lastRxBytes = ere.length;
                }
            }
        }

        if (consumedAny) {
            tb376fcGpiDsbIshst(ctx);
            const uint32_t lastConsumedOff =
                (ctx->evRpOff + TB376FC_GPI_EV_RING_BYTES - TB376FC_GPI_TRE_BYTES) &
                (TB376FC_GPI_EV_RING_BYTES - 1U);
            const uint32_t dbLsb = tb376fcGpiLo32(ctx->evRingPhys + (uint64_t)lastConsumedOff);
            tb376fcGpiWr(ctx, TB376FC_GPI_EV_DOORBELL_0, dbLsb);
            if ((tb376fcGpiRd(ctx, TB376FC_GPI_CNTXT_SRC_IEOB_IRQ) & 0x1U) != 0U) {
                tb376fcGpiWr(ctx, TB376FC_GPI_CNTXT_SRC_IEOB_IRQ_CLR, 0x1U);
            }
        }

        if (eventErr) {
            result = TB376FC_GPI_ERR_IO;
            break;
        }
        if (gotTx && gotRx) {
            return TB376FC_GPI_OK;
        }
        tb376fcGpiDelayUs(ctx, 1U);
    }

    return result;
}

static inline int tb376fcGpiSpiTransfer(
    struct Tb376fcQupGpiSpi *ctx,
    const uint8_t *tx,
    uint8_t *rx,
    size_t len,
    int keepCs) {
    if (ctx == NULL || !ctx->initialized || len == 0U ||
        len > ctx->dmaBufSize || len > TB376FC_GPI_MAX_XFER_LEN ||
        (tx == NULL && rx == NULL)) {
        return TB376FC_GPI_ERR_PARAM;
    }
    if (ctx->bpw != 8U) {
        return TB376FC_GPI_ERR_NOTSUP;
    }

    const bool hasTx = (tx != NULL);
    const bool hasRx = (rx != NULL);
    uint32_t cmd = TB376FC_GPI_SPI_CMD_TX_ONLY;
    uint32_t goDw3 = (TB376FC_GPI_TRE_TYPE_GO << 16) | TB376FC_GPI_TRE_FLAG_CHAIN;
    uint32_t goRxLen = 0U;

    if (hasTx && hasRx) {
        cmd = TB376FC_GPI_SPI_CMD_TX_RX;
        goDw3 = (TB376FC_GPI_TRE_TYPE_GO << 16) | TB376FC_GPI_TRE_FLAG_LINK_RX | TB376FC_GPI_TRE_FLAG_CHAIN;
        goRxLen = (uint32_t)len;
    } else if (!hasTx && hasRx) {
        cmd = TB376FC_GPI_SPI_CMD_RX_ONLY;
        goDw3 = (TB376FC_GPI_TRE_TYPE_GO << 16) | TB376FC_GPI_TRE_FLAG_LINK_RX | TB376FC_GPI_TRE_FLAG_IEOB;
        goRxLen = (uint32_t)len;
    }

    if (hasTx) {
        memcpy(ctx->txBufVirt, tx, len);
        tb376fcGpiCacheClean(ctx, ctx->txBufVirt, len);
    }
    if (hasRx) {
        tb376fcGpiCacheCleanInval(ctx, ctx->rxBufVirt, len);
    }

    // Arm RX DMA_W_BUF TRE and ring CH_1_DOORBELL_0 before ringing TX doorbell (§3.3)
    if (hasRx) {
        const uint32_t rxDw3 = (TB376FC_GPI_TRE_TYPE_DMA_W_BUF << 16);
        tb376fcGpiEmitRxTre(
            ctx,
            tb376fcGpiLo32(ctx->rxBufPhys),
            tb376fcGpiHi32(ctx->rxBufPhys),
            (uint32_t)(len & TB376FC_GPI_MAX_XFER_LEN),
            rxDw3);
        tb376fcGpiDsbIshst(ctx);
        tb376fcGpiWr(
            ctx,
            TB376FC_GPI_CH_DOORBELL_0(TB376FC_GPI_CH_RX),
            tb376fcGpiLo32(ctx->rxRingPhys + ((uint64_t)ctx->rxWpIdx * TB376FC_GPI_TRE_BYTES)));
    }

    // Emit CONFIG0 TRE on first transfer or clock/mode change (§3.1)
    if (ctx->configDirty) {
        const uint32_t wordLen = (ctx->bpw - 4U) & 0xffU;
        const uint32_t loopback = ((ctx->spiMode & TB376FC_GPI_SPI_LOOP) != 0U) ? (1U << 8) : 0U;
        const uint32_t cpha = ((ctx->spiMode & TB376FC_GPI_SPI_CPHA) != 0U) ? (1U << 12) : 0U;
        const uint32_t cpol = ((ctx->spiMode & TB376FC_GPI_SPI_CPOL) != 0U) ? (1U << 13) : 0U;
        const uint32_t packEn = 0x3U << 24;
        const uint32_t cfgDw0 = wordLen | loopback | cpha | cpol | packEn;
        const uint32_t clkDiv = tb376fcGpiComputeClkDiv(ctx->sclkHz, ctx->speedHz);
        const uint32_t cfgDw2 = (clkDiv & 0xfffU) | ((ctx->clkSel & 0xffU) << 16);
        const uint32_t cfgDw3 = (TB376FC_GPI_TRE_TYPE_CONFIG0 << 16) | TB376FC_GPI_TRE_FLAG_CHAIN;
        tb376fcGpiEmitTxTre(ctx, cfgDw0, 0U, cfgDw2, cfgDw3);
        ctx->configDirty = false;
    }

    // Emit GO TRE (§3.2)
    const uint32_t goDw0 =
        (cmd & 0x1fU) |
        ((ctx->chipSelect & 0x7U) << 8) |
        (keepCs ? (1U << 26) : 0U);
    tb376fcGpiEmitTxTre(ctx, goDw0, 0U, goRxLen, goDw3);

    // Emit TX DMA_W_BUF TRE (§3.3)
    if (hasTx) {
        const uint32_t txDw3 = (TB376FC_GPI_TRE_TYPE_DMA_W_BUF << 16) | TB376FC_GPI_TRE_FLAG_IEOT;
        tb376fcGpiEmitTxTre(
            ctx,
            tb376fcGpiLo32(ctx->txBufPhys),
            tb376fcGpiHi32(ctx->txBufPhys),
            (uint32_t)(len & TB376FC_GPI_MAX_XFER_LEN),
            txDw3);
    }

    tb376fcGpiDsbIshst(ctx);
    tb376fcGpiWr(
        ctx,
        TB376FC_GPI_CH_DOORBELL_0(TB376FC_GPI_CH_TX),
        tb376fcGpiLo32(ctx->txRingPhys + ((uint64_t)ctx->txWpIdx * TB376FC_GPI_TRE_BYTES)));

    const int rc = tb376fcGpiPollCompletion(ctx, hasRx);
    if (rc != TB376FC_GPI_OK) {
        ctx->errCount++;
        ctx->snapCh0Cfg = tb376fcGpiRd(ctx, TB376FC_GPI_CH_CNTXT_0_CONFIG(TB376FC_GPI_CH_TX));
        ctx->snapCh0Rp = tb376fcGpiRd(ctx, TB376FC_GPI_CH_CNTXT_4_RING_RP_LSB(TB376FC_GPI_CH_TX));
        ctx->snapCh0Wp = tb376fcGpiRd(ctx, TB376FC_GPI_CH_CNTXT_6_RING_WP_LSB(TB376FC_GPI_CH_TX));
        ctx->snapCh1Cfg = tb376fcGpiRd(ctx, TB376FC_GPI_CH_CNTXT_0_CONFIG(TB376FC_GPI_CH_RX));
        ctx->snapCh1Rp = tb376fcGpiRd(ctx, TB376FC_GPI_CH_CNTXT_4_RING_RP_LSB(TB376FC_GPI_CH_RX));
        ctx->snapEvCfg = tb376fcGpiRd(ctx, TB376FC_GPI_EV_CNTXT_0_CONFIG);
        ctx->snapEvWp = tb376fcGpiRd(ctx, TB376FC_GPI_EV_CNTXT_6_RING_WP_LSB);
        ctx->snapTypeIrq = tb376fcGpiRd(ctx, TB376FC_GPI_CNTXT_TYPE_IRQ);
        ctx->snapSrcIeob = tb376fcGpiRd(ctx, TB376FC_GPI_CNTXT_SRC_IEOB_IRQ);
        ctx->snapSeStatus = tb376fcGpiSeRd(ctx, 0x0040U /* SE_GENI_STATUS */);
        ctx->snapSeDmaEn = tb376fcGpiSeRd(ctx, TB376FC_GPI_SE_DMA_MODE_EN);
        ctx->snapSeGsiEv = tb376fcGpiSeRd(ctx, TB376FC_GPI_SE_GSI_EVENT_EN);
        // Attempt clean channel quiesce + ring reset recovery so subsequent transfers can proceed
        if (tb376fcGpiSpiQuiesce(ctx) && tb376fcGpiProgramRingsAndStart(ctx) == TB376FC_GPI_OK) {
            ctx->recoveryCount++;
        }
        return rc;
    }

    if (hasRx) {
        tb376fcGpiDsbSy(ctx);
        tb376fcGpiCacheInval(ctx, ctx->rxBufVirt, len);
        memcpy(rx, ctx->rxBufVirt, len);
    }
    ctx->xferCount++;
    return TB376FC_GPI_OK;
}

#ifdef __cplusplus
}
#endif

#endif  // TB376FC_QUP_GPI_SPI_H
