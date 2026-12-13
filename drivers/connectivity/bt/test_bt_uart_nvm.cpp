// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit test for Stage 1B Orne GENI UART TX/RX recovery & NVM Tag 27 IBS disable
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "Tb376fcBt.h"
#include "Tb376fcAw882xx.h"

namespace {

struct MockGeniSe {
    uint32_t geniStatus = TB376FC_GENI_STATUS_S_ACTIVE;
    uint32_t mIrqStatus = 0u;
    uint32_t sIrqStatus = 0u;
    uint32_t txFifoStatus = 0u;
    uint32_t rxFifoStatus = 0u;
    uint32_t rxWords[64] = {0};
    uint32_t rxWordIdx = 0u;
    uint32_t rxWordCount = 0u;
    uint32_t mCancelWrites = 0u;
    uint32_t sCancelWrites = 0u;
    uint32_t mAbortWrites = 0u;
    uint32_t sAbortWrites = 0u;
    uint32_t mAbortPollsBeforeDone = 0u;
    uint32_t sAbortPollsBeforeDone = 0u;
    uint32_t mAbortPollCount = 0u;
    uint32_t sAbortPollCount = 0u;
    bool mCancelNeverDone = false;
    bool sCancelNeverDone = false;
    bool mAbortClearedBeforeDone = false;
    bool sAbortClearedBeforeDone = false;
    uint32_t manualRfrVal = 0u;
    uint32_t manualRfrWrites = 0u;
    uint32_t failWriteOff = 0xFFFFFFFFu;
    uint32_t failWriteAfterCount = 0u;
    uint32_t txFifoWrites = 0u;
    uint32_t sCmd0Writes = 0u;
    uint32_t lastSCmd0 = 0u;
    uint32_t lastSIrqClear = 0u;
    bool txStallTimeout = false;
    /* zero-spin async TX verification instrumentation */
    bool txAsyncMode = false;
    uint32_t txTransLen = 0u;
    uint32_t txWords[128] = {0};
    uint32_t txWordCount = 0u;
    uint32_t udelayCalls = 0u;
};

int mockRead32(void *ctx, uint64_t physAddr, uint32_t *outVal) {
    auto *m = static_cast<MockGeniSe *>(ctx);
    const uint32_t off = static_cast<uint32_t>(physAddr - TB376FC_BT_QUP2_SE6_BASE);
    switch (off) {
    case TB376FC_SE_GENI_STATUS:
        *outVal = m->geniStatus;
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_M_IRQ_STATUS:
        if (m->mAbortWrites > 0u && (m->mIrqStatus & TB376FC_GENI_M_CMD_ABORT_DONE) == 0u) {
            m->mAbortPollCount++;
            if (m->mAbortPollCount >= m->mAbortPollsBeforeDone) {
                m->mIrqStatus |= TB376FC_GENI_M_CMD_ABORT_DONE;
            }
        }
        *outVal = m->mIrqStatus;
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_S_IRQ_STATUS:
        if (m->sAbortWrites > 0u && (m->sIrqStatus & TB376FC_GENI_S_CMD_ABORT_DONE) == 0u) {
            m->sAbortPollCount++;
            if (m->sAbortPollCount >= m->sAbortPollsBeforeDone) {
                m->sIrqStatus |= TB376FC_GENI_S_CMD_ABORT_DONE;
            }
        }
        *outVal = m->sIrqStatus;
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_TX_FIFO_STATUS:
        *outVal = m->txFifoStatus;
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_RX_FIFO_STATUS:
        *outVal = m->rxFifoStatus;
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_RX_FIFOn: {
        if (m->rxWordIdx < m->rxWordCount) {
            *outVal = m->rxWords[m->rxWordIdx++];
            const uint32_t rem = m->rxWordCount - m->rxWordIdx;
            m->rxFifoStatus = (m->rxFifoStatus & ~TB376FC_GENI_RX_FIFO_WC_MASK) | rem;
            if (rem == 0u) {
                m->rxFifoStatus = 0u;
            }
        } else {
            *outVal = 0u;
        }
        return TB376FC_BT_OK;
    }
    default:
        *outVal = 0u;
        return TB376FC_BT_OK;
    }
}

int mockWrite32(void *ctx, uint64_t physAddr, uint32_t val) {
    auto *m = static_cast<MockGeniSe *>(ctx);
    if (physAddr < TB376FC_BT_QUP2_SE6_BASE || physAddr >= TB376FC_BT_QUP2_SE6_BASE + TB376FC_BT_QUP2_SE6_SIZE) {
        if (m->failWriteOff == 0xFFFFFFFEu) {
            return TB376FC_BT_ERR_MMIO;
        }
        return TB376FC_BT_OK;
    }
    const uint32_t off = static_cast<uint32_t>(physAddr - TB376FC_BT_QUP2_SE6_BASE);
    if (off == m->failWriteOff && (m->failWriteAfterCount == 0u || m->txFifoWrites >= m->failWriteAfterCount)) {
        return TB376FC_BT_ERR_MMIO;
    }
    switch (off) {
    case TB376FC_SE_UART_MANUAL_RFR:
        m->manualRfrVal = val;
        m->manualRfrWrites++;
        return TB376FC_BT_OK;
    case TB376FC_SE_UART_TX_TRANS_LEN:
        m->txTransLen = val;
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_TX_FIFOn:
        m->txFifoWrites++;
        if (m->txWordCount < 128u) {
            m->txWords[m->txWordCount++] = val;
        }
        if (m->txAsyncMode) {
            m->txFifoStatus++;
        }
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_M_CMD0:
        if (val == TB376FC_UART_M_CMD_START_TX) {
            m->geniStatus |= TB376FC_GENI_STATUS_M_ACTIVE;
            if (!m->txStallTimeout && !m->txAsyncMode) {
                m->mIrqStatus |= TB376FC_GENI_M_CMD_DONE;
                m->geniStatus &= ~TB376FC_GENI_STATUS_M_ACTIVE;
            }
        }
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_M_CMD_CTRL_REG:
        if (val == TB376FC_GENI_CMD_CANCEL) {
            m->mCancelWrites++;
            if (!m->mCancelNeverDone) {
                m->mIrqStatus |= TB376FC_GENI_M_CMD_CANCEL_DONE;
                m->geniStatus &= ~TB376FC_GENI_STATUS_M_ACTIVE;
            }
        } else if (val == TB376FC_GENI_CMD_ABORT) {
            m->mAbortWrites++;
            m->geniStatus &= ~TB376FC_GENI_STATUS_M_ACTIVE;
        }
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_M_IRQ_CLEAR:
        if ((val & TB376FC_GENI_M_CMD_ABORT_DONE) != 0u &&
            (m->mIrqStatus & TB376FC_GENI_M_CMD_ABORT_DONE) == 0u) {
            m->mAbortClearedBeforeDone = true;
        }
        m->mIrqStatus &= ~val;
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_S_CMD0:
        m->sCmd0Writes++;
        m->lastSCmd0 = val;
        if (val == TB376FC_UART_S_CMD_START_READ) {
            m->geniStatus |= TB376FC_GENI_STATUS_S_ACTIVE;
        }
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_S_CMD_CTRL_REG:
        if (val == TB376FC_GENI_CMD_CANCEL) {
            m->sCancelWrites++;
            if (!m->sCancelNeverDone) {
                m->sIrqStatus |= TB376FC_GENI_S_CMD_CANCEL_DONE;
                m->geniStatus &= ~TB376FC_GENI_STATUS_S_ACTIVE;
            }
        } else if (val == TB376FC_GENI_CMD_ABORT) {
            m->sAbortWrites++;
            m->geniStatus &= ~TB376FC_GENI_STATUS_S_ACTIVE;
        }
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_S_IRQ_CLEAR:
        if ((val & TB376FC_GENI_S_CMD_ABORT_DONE) != 0u &&
            (m->sIrqStatus & TB376FC_GENI_S_CMD_ABORT_DONE) == 0u) {
            m->sAbortClearedBeforeDone = true;
        }
        m->lastSIrqClear = val;
        m->sIrqStatus &= ~val;
        return TB376FC_BT_OK;
    default:
        return TB376FC_BT_OK;
    }
}

void mockUdelay(void *ctx, uint32_t) {
    if (ctx != nullptr) {
        static_cast<MockGeniSe *>(ctx)->udelayCalls++;
    }
}
void mockDsb(void *) {}

void test_tx_timeout_never_cancels_rx(void) {
    MockGeniSe m;
    m.txStallTimeout = true;
    Tb376fcBtController ctrl{};
    ctrl.ops.ctx = &m;
    ctrl.ops.read32 = mockRead32;
    ctrl.ops.write32 = mockWrite32;
    ctrl.ops.udelay = mockUdelay;
    ctrl.ops.dsb = mockDsb;
    ctrl.cfg.pollLimit = 16u;
    ctrl.txFifoDepth = 16u;
    ctrl.rxFifoDepth = 16u;
    ctrl.uartInitialized = true;
    ctrl.rxSpill[0] = 0xAAu;
    ctrl.rxSpillHead = 0u;
    ctrl.rxSpillTail = 1u;

    const uint8_t pkt[4] = {0x01, 0x03, 0x0C, 0x00};
    const int rc = tb376fcBtUartTx(&ctrl, pkt, sizeof(pkt));
    assert(rc == TB376FC_BT_ERR_TIMEOUT);
    assert(m.mCancelWrites == 1u);
    assert(m.sCancelWrites == 0u);
    assert((m.geniStatus & TB376FC_GENI_STATUS_S_ACTIVE) != 0u);
    assert(ctrl.rxSpillTail == 1u && ctrl.rxSpill[0] == 0xAAu);

    /* EnsureRxActive returns 0 when S_ACTIVE is already set, and re-arms (1) when cleared */
    assert(tb376fcBtUartEnsureRxActive(&ctrl) == 0);
    m.geniStatus &= ~TB376FC_GENI_STATUS_S_ACTIVE;
    assert(tb376fcBtUartEnsureRxActive(&ctrl) == 1);
    assert(m.sCmd0Writes == 1u && m.lastSCmd0 == TB376FC_UART_S_CMD_START_READ);
    assert((m.geniStatus & TB376FC_GENI_STATUS_S_ACTIVE) != 0u);
}

void test_rx_preserves_last_irq_on_partial_drain(void) {
    MockGeniSe m;
    /* 10 bytes in RX FIFO: 3 words, RX_LAST=1, LAST_VALID=2 -> 3*4 - (4-2) = 10 bytes */
    m.rxWords[0] = 0x04030201u;
    m.rxWords[1] = 0x08070605u;
    m.rxWords[2] = 0x00000A09u;
    m.rxWordCount = 3u;
    m.rxFifoStatus = TB376FC_GENI_RX_LAST_BIT | (2u << TB376FC_GENI_RX_LAST_VALID_SHIFT) | 3u;

    Tb376fcBtController ctrl{};
    ctrl.ops.ctx = &m;
    ctrl.ops.read32 = mockRead32;
    ctrl.ops.write32 = mockWrite32;
    ctrl.ops.udelay = mockUdelay;
    ctrl.ops.dsb = mockDsb;
    ctrl.uartInitialized = true;

    /* Partial drain (cap=4 < availBytes=10): MUST NOT clear S_RX_FIFO_LAST! */
    uint8_t part1[4] = {0};
    size_t got1 = 0u;
    assert(tb376fcBtUartRx(&ctrl, part1, sizeof(part1), &got1, 1u) == TB376FC_BT_OK);
    assert(got1 == 4u && part1[0] == 1 && part1[3] == 4);
    assert((m.lastSIrqClear & TB376FC_GENI_S_RX_FIFO_LAST) == 0u);

    /* Full drain of remaining 6 bytes: MUST clear S_RX_FIFO_LAST! */
    uint8_t part2[16] = {0};
    size_t got2 = 0u;
    assert(tb376fcBtUartRx(&ctrl, part2, sizeof(part2), &got2, 1u) == TB376FC_BT_OK);
    assert(got2 == 6u && part2[0] == 5 && part2[5] == 10);
    assert((m.lastSIrqClear & TB376FC_GENI_S_RX_FIFO_LAST) != 0u);
}

void test_nvm_tag27_ibs_disable_byte0(void) {
    /* Minimal valid NVM TLV with Tag 27 matching real ornnv10.bin payload (01 01 0a 28 ...) */
    uint8_t nvm[4 + 12 + 14];
    memset(nvm, 0, sizeof(nvm));
    nvm[0] = TB376FC_BT_TLV_TYPE_NVM;
    nvm[1] = 26u; /* tlvLen */
    nvm[4] = 27u; nvm[5] = 0u;  /* tagId = 27 (IBS) */
    nvm[6] = 14u; nvm[7] = 0u;  /* tagLen = 14 */
    nvm[16] = 0x01u; /* data[0]: deep sleep enable */
    nvm[17] = 0x01u; /* data[1]: preserved */
    nvm[18] = 0x0Au;

    Tb376fcBtNvmInfo info{};
    assert(tb376fcBtPatchOrneNvm(nvm, sizeof(nvm), nullptr, false, false, &info) == TB376FC_BT_OK);
    assert(info.hasIbsTag && info.ibsValueOffset == 16u);
    assert(nvm[16] == 0x00u);
    assert(nvm[17] == 0x01u); /* data[1] untouched! */
}

void test_nvm_tag27_deepsleep_bootarg_modes(void) {
    /* Verify tb376fcBtPatchNvmTag27 for both tb376fc-bt-tag27-ds=0 (default) & =1 (stock Android parity):
     *   - ds=0: [01 01 0a 28] -> [00 00 0a 28] (DeepSleep OFF, SIBS OFF)
     *   - ds=1: [01 01 0a 28] -> [01 00 0a 28] (DeepSleep ON matching UpdateNewNvmFormat @ 0xc1c1c, SIBS OFF) */
    uint8_t ds0[4] = {0x01u, 0x01u, 0x0Au, 0x28u};
    tb376fcBtPatchNvmTag27(ds0, sizeof(ds0), 0u);
    assert(ds0[0] == 0x00u && ds0[1] == 0x00u && ds0[2] == 0x0Au && ds0[3] == 0x28u);

    uint8_t ds1[4] = {0x01u, 0x01u, 0x0Au, 0x28u};
    tb376fcBtPatchNvmTag27(ds1, sizeof(ds1), 1u);
    assert(ds1[0] == 0x01u && ds1[1] == 0x00u && ds1[2] == 0x0Au && ds1[3] == 0x28u);

    /* Preserve upper bits (0xFE) & reject short/null buffers safely */
    uint8_t hi[2] = {0xA5u, 0x5Bu};
    tb376fcBtPatchNvmTag27(hi, sizeof(hi), 1u);
    assert(hi[0] == 0xA5u && hi[1] == 0x5Au);
    tb376fcBtPatchNvmTag27(hi, 1u, 0u);
    assert(hi[0] == 0xA5u && hi[1] == 0x5Au);
    tb376fcBtPatchNvmTag27(nullptr, 2u, 0u);
}

void test_async_uart_tx_256b_zero_spin(void) {
    MockGeniSe m;
    m.txAsyncMode = true;

    Tb376fcBtController ctrl{};
    ctrl.ops.ctx = &m;
    ctrl.ops.read32 = mockRead32;
    ctrl.ops.write32 = mockWrite32;
    ctrl.ops.udelay = mockUdelay;
    ctrl.ops.dsb = mockDsb;
    ctrl.txFifoDepth = 16u; /* 16 * 4 B = 64 B hardware FIFO */
    ctrl.rxFifoDepth = 16u;
    ctrl.uartInitialized = true;

    uint8_t payload[256];
    for (size_t i = 0; i < sizeof(payload); ++i) {
        payload[i] = static_cast<uint8_t>((i * 37u + 11u) & 0xFFu);
    }

    Tb376fcBtUartTxAsync tx{};
    bool done = false;
    int rc = tb376fcBtUartTxAsyncStart(&ctrl, &tx, payload, sizeof(payload), &done);
    assert(rc == TB376FC_BT_OK);
    assert(!done);
    assert(tx.active == 1u);
    assert(m.txTransLen == 256u);
    assert(m.txWordCount == 16u); /* First 64 B filled immediately, 0 spin */
    assert(tx.sent == 64u);
    assert(m.udelayCalls == 0u);

    /* Calling Step while FIFO is still full (16/16) must not spin or write */
    bool prog = true;
    rc = tb376fcBtUartTxAsyncStep(&ctrl, &tx, &done, &prog);
    assert(rc == TB376FC_BT_OK && !done && !prog);
    assert(m.udelayCalls == 0u);

    /* Drain FIFO in 3 more 64 B chunks (simulating 3.2 Mbps UART wire shift-out) */
    for (int chunk = 1; chunk < 4; ++chunk) {
        m.txFifoStatus = 0u; /* HW shifted out 16 words */
        rc = tb376fcBtUartTxAsyncStep(&ctrl, &tx, &done, &prog);
        assert(rc == TB376FC_BT_OK && !done && prog);
        assert(tx.sent == static_cast<size_t>((chunk + 1) * 64));
        assert(m.txWordCount == static_cast<uint32_t>((chunk + 1) * 16));
        assert(m.udelayCalls == 0u);
    }

    /* All 256 B written to FIFO, M_CMD_DONE not yet latched */
    rc = tb376fcBtUartTxAsyncStep(&ctrl, &tx, &done, &prog);
    assert(rc == TB376FC_BT_OK && !done && !prog);

    /* Now GENI signals M_CMD_DONE */
    m.txFifoStatus = 0u;
    m.mIrqStatus |= TB376FC_GENI_M_CMD_DONE;
    m.geniStatus &= ~TB376FC_GENI_STATUS_M_ACTIVE;
    rc = tb376fcBtUartTxAsyncStep(&ctrl, &tx, &done, &prog);
    assert(rc == TB376FC_BT_OK && done && prog);
    assert(tx.active == 0u);
    assert(ctrl.txBytesTotal == 256u);
    assert(m.udelayCalls == 0u);

    /* Verify exact little-endian 4 B word packing across all 256 B */
    for (size_t w = 0; w < 64u; ++w) {
        const uint32_t expect = static_cast<uint32_t>(payload[w * 4u + 0u]) |
                                (static_cast<uint32_t>(payload[w * 4u + 1u]) << 8u) |
                                (static_cast<uint32_t>(payload[w * 4u + 2u]) << 16u) |
                                (static_cast<uint32_t>(payload[w * 4u + 3u]) << 24u);
        assert(m.txWords[w] == expect);
    }
}

void test_async_uart_tx_busy_guard(void) {
    MockGeniSe m;
    m.txAsyncMode = true;
    m.geniStatus |= TB376FC_GENI_STATUS_M_ACTIVE; /* TX engine busy */

    Tb376fcBtController ctrl{};
    ctrl.ops.ctx = &m;
    ctrl.ops.read32 = mockRead32;
    ctrl.ops.write32 = mockWrite32;
    ctrl.ops.udelay = mockUdelay;
    ctrl.ops.dsb = mockDsb;
    ctrl.txFifoDepth = 16u;
    ctrl.rxFifoDepth = 16u;
    ctrl.uartInitialized = true;

    const uint8_t pkt[5] = {0x03, 0x06, 0x00, 0x01, 0xAA};
    Tb376fcBtUartTxAsync tx{};
    bool done = false;
    assert(tb376fcBtUartTxAsyncStart(&ctrl, &tx, pkt, sizeof(pkt), &done) == TB376FC_BT_ERR_BUSY);
    assert(tx.active == 0u && !done && m.udelayCalls == 0u);
}

static uint32_t gBtDrv2LockCalls = 0u;
static uint32_t gBtDrv2UnlockCalls = 0u;
static int32_t  gBtDrv2LockDepth = 0;

struct MockBtRpmhHw {
    uint32_t rscId = 0x00030000u;
    uint32_t irqEn = 0x3u;
    uint32_t irqSt = 0u;
    uint32_t status[2] = { 1u, 1u };
    uint32_t ctrl[2] = { 0u, 0u };
    uint32_t cmdEn[2] = { 0u, 0u };
    uint32_t waitCmpl[2] = { 0u, 0u };
    uint32_t cmdStat[2][16] = {};
    uint32_t triggerCount = 0u;
    uint32_t lastTcs = 0xffffffffu;
    uint32_t postTrigDelayUs = 0u;
    uint32_t pollsAfterTrig = 0u;
    bool inFlight = false;
    bool sawPollBefore20us = false;
    bool sawUnlockedMmio = false;
    bool injectPeerIrqOnTrigger = false;
    uint32_t failWriteCallIdx = 0u;
    uint32_t writeCalls = 0u;

    static int read32(void *ctx, uint64_t pa, uint32_t *outVal) {
        auto *h = static_cast<MockBtRpmhHw *>(ctx);
        if (gBtDrv2LockDepth != 1) h->sawUnlockedMmio = true;
        const uint32_t off = static_cast<uint32_t>(pa - TB376FC_BT_RPMH_RSC_BASE);
        if (off == 0x0u) { *outVal = h->rscId; return TB376FC_BT_OK; }
        if (off == 0x0d00u) { *outVal = h->irqEn; return TB376FC_BT_OK; }
        if (off == 0x0d04u) { *outVal = h->irqSt; return TB376FC_BT_OK; }
        if (off >= 0x0d00u) {
            const uint32_t rel = off - 0x0d00u;
            const uint32_t t = rel / 0x02a0u;
            const uint32_t r = rel % 0x02a0u;
            if (t < 2u) {
                if (r == 0x20u) { *outVal = h->waitCmpl[t]; return TB376FC_BT_OK; }
                if (r == 0x24u) { *outVal = h->ctrl[t]; return TB376FC_BT_OK; }
                if (r == 0x28u) {
                    if (h->inFlight && t == h->lastTcs) {
                        if (h->postTrigDelayUs < 20u) h->sawPollBefore20us = true;
                        h->pollsAfterTrig += 1u;
                        if (h->pollsAfterTrig >= 2u) {
                            h->status[t] = 1u;
                            h->irqSt |= (1u << t);
                            for (uint32_t c = 0u; c < 16u; ++c) {
                                if ((h->cmdEn[t] & (1u << c)) != 0u) {
                                    /* Match real SM8735P RSC v3.0 silicon: COMPL (bit 16) is ONLY set
                                     * for wait-flagged commands; fire-and-forget stays ISSUED (bit 8). */
                                    h->cmdStat[t][c] = (1u << 8) |
                                        (((h->waitCmpl[t] & (1u << c)) != 0u) ? (1u << 16) : 0u);
                                }
                            }
                        }
                    }
                    *outVal = h->status[t];
                    return TB376FC_BT_OK;
                }
                if (r == 0x2cu) { *outVal = h->cmdEn[t]; return TB376FC_BT_OK; }
                if (r >= 0x34u) {
                    const uint32_t c = (r - 0x34u) / 0x18u;
                    const uint32_t f = (r - 0x34u) % 0x18u;
                    if (c < 16u && f == 0xcu) {
                        *outVal = h->cmdStat[t][c];
                        return TB376FC_BT_OK;
                    }
                }
            }
        }
        *outVal = 0u;
        return TB376FC_BT_OK;
    }

    static int write32(void *ctx, uint64_t pa, uint32_t val) {
        auto *h = static_cast<MockBtRpmhHw *>(ctx);
        if (gBtDrv2LockDepth != 1) h->sawUnlockedMmio = true;
        h->writeCalls += 1u;
        if (h->failWriteCallIdx != 0u && h->writeCalls == h->failWriteCallIdx) {
            return TB376FC_BT_ERR_MMIO;
        }
        const uint32_t off = static_cast<uint32_t>(pa - TB376FC_BT_RPMH_RSC_BASE);
        if (off == 0x0d00u) { h->irqEn = val; return TB376FC_BT_OK; }
        if (off == 0x0d08u) { h->irqSt &= ~val; return TB376FC_BT_OK; }
        if (off >= 0x0d00u) {
            const uint32_t rel = off - 0x0d00u;
            const uint32_t t = rel / 0x02a0u;
            const uint32_t r = rel % 0x02a0u;
            if (t < 2u) {
                if (r == 0x20u) { h->waitCmpl[t] = val; return TB376FC_BT_OK; }
                if (r == 0x24u) {
                    const uint32_t prev = h->ctrl[t];
                    h->ctrl[t] = val;
                    if ((prev & TB376FC_BT_RPMH_TCS_CTRL_TRIGGER) == 0u &&
                        (val & TB376FC_BT_RPMH_TCS_CTRL_TRIGGER) != 0u) {
                        h->triggerCount += 1u;
                        h->lastTcs = t;
                        h->inFlight = true;
                        h->postTrigDelayUs = 0u;
                        h->pollsAfterTrig = 0u;
                        h->status[t] = 0u;
                        for (uint32_t c = 0u; c < 16u; ++c) {
                            if ((h->cmdEn[t] & (1u << c)) != 0u) {
                                h->cmdStat[t][c] = (1u << 8);
                            }
                        }
                        if (h->injectPeerIrqOnTrigger) {
                            h->irqEn |= (1u << 2);
                        }
                    }
                    return TB376FC_BT_OK;
                }
                if (r == 0x2cu) { h->cmdEn[t] = val; return TB376FC_BT_OK; }
            }
        }
        return TB376FC_BT_OK;
    }

    static void udelay(void *ctx, uint32_t us) {
        auto *h = static_cast<MockBtRpmhHw *>(ctx);
        if (h->inFlight) h->postTrigDelayUs += us;
    }
    static void dsb(void *) {}
};

void test_bt_rpmh_oryon_hardening_and_lock_balance(void) {
    gBtDrv2LockCalls = gBtDrv2UnlockCalls = 0u;
    gBtDrv2LockDepth = 0;
    MockBtRpmhHw hw{};
    hw.irqEn = 0x3u;
    hw.injectPeerIrqOnTrigger = true;
    Tb376fcBtMmioOps ops{};
    ops.ctx = &hw;
    ops.read32 = MockBtRpmhHw::read32;
    ops.write32 = MockBtRpmhHw::write32;
    ops.udelay = MockBtRpmhHw::udelay;
    ops.dsb = MockBtRpmhHw::dsb;

    assert(tb376fcBtVotePowerRails(&ops, true) == TB376FC_BT_OK);
    assert(hw.triggerCount == 4u);
    assert(!hw.sawPollBefore20us);
    assert(!hw.sawUnlockedMmio);
    assert(gBtDrv2LockCalls == 4u && gBtDrv2UnlockCalls == 4u && gBtDrv2LockDepth == 0);
    /* Full teardown + masked RMW preserving peer bit 2 + fire-and-forget slots stayed ISSUED only */
    assert((hw.ctrl[0] & (TB376FC_BT_RPMH_TCS_CTRL_TRIGGER | TB376FC_BT_RPMH_TCS_CTRL_SYNC)) == 0u);
    assert(hw.cmdEn[0] == 0u && hw.waitCmpl[0] == 0u);
    assert(hw.cmdStat[0][0] == (1u << 8)); /* last batch (VRM enable) had wait=false on slot 0 */
    assert(hw.irqEn == 0x7u);
}

void test_bt_rpmh_early_write_error_restores_irq_and_unlocks(void) {
    /* Fail mid-cmd write (call #6: after cmdEn=0, wait=0, irqEn&=~mask, irqClr, msgId, addr) */
    const uint32_t failIndices[2] = { 6u, 15u };
    for (uint32_t fi = 0u; fi < 2u; ++fi) {
        const uint32_t failIdx = failIndices[fi];
        gBtDrv2LockCalls = gBtDrv2UnlockCalls = 0u;
        gBtDrv2LockDepth = 0;
        MockBtRpmhHw hw{};
        hw.irqEn = 0x5u;
        hw.failWriteCallIdx = failIdx;
        Tb376fcBtMmioOps ops{};
        ops.ctx = &hw;
        ops.read32 = MockBtRpmhHw::read32;
        ops.write32 = MockBtRpmhHw::write32;
        ops.udelay = MockBtRpmhHw::udelay;
        ops.dsb = MockBtRpmhHw::dsb;

        assert(tb376fcBtVotePowerRails(&ops, true) == TB376FC_BT_ERR_RPMH);
        assert(hw.irqEn == 0x5u);
        assert(gBtDrv2LockCalls == 1u && gBtDrv2UnlockCalls == 1u && gBtDrv2LockDepth == 0);
    }
}

void test_bt_rpmh_reclaims_stale_bootloader_trigger(void) {
    gBtDrv2LockCalls = gBtDrv2UnlockCalls = 0u;
    gBtDrv2LockDepth = 0;
    MockBtRpmhHw hw{};
    hw.ctrl[0] = TB376FC_BT_RPMH_TCS_CTRL_SYNC | TB376FC_BT_RPMH_TCS_CTRL_TRIGGER;
    hw.ctrl[1] = TB376FC_BT_RPMH_TCS_CTRL_SYNC | TB376FC_BT_RPMH_TCS_CTRL_TRIGGER;
    Tb376fcBtMmioOps ops{};
    ops.ctx = &hw;
    ops.read32 = MockBtRpmhHw::read32;
    ops.write32 = MockBtRpmhHw::write32;
    ops.udelay = MockBtRpmhHw::udelay;
    ops.dsb = MockBtRpmhHw::dsb;

    assert(tb376fcBtVotePowerRails(&ops, false) == TB376FC_BT_OK);
    assert(hw.triggerCount == 2u);
    assert((hw.ctrl[0] & (TB376FC_BT_RPMH_TCS_CTRL_TRIGGER | TB376FC_BT_RPMH_TCS_CTRL_SYNC)) == 0u);
    assert(gBtDrv2LockCalls == 2u && gBtDrv2UnlockCalls == 2u && gBtDrv2LockDepth == 0);
}

void test_async_tx_mid_packet_error_drops_partial_frame(void) {
    MockGeniSe m;
    m.txAsyncMode = true;

    Tb376fcBtController ctrl{};
    ctrl.ops.ctx = &m;
    ctrl.ops.read32 = mockRead32;
    ctrl.ops.write32 = mockWrite32;
    ctrl.ops.udelay = mockUdelay;
    ctrl.ops.dsb = mockDsb;
    ctrl.txFifoDepth = 16u;
    ctrl.rxFifoDepth = 16u;
    ctrl.uartInitialized = true;

    uint8_t h4[128];
    for (size_t i = 0u; i < sizeof(h4); ++i) {
        h4[i] = static_cast<uint8_t>((i + 1u) & 0xFFu);
    }

    /* 1. Start pushes first 64 B, then Step hits MMIO error -> MUST drop partial (pendingLen = 0)! */
    Tb376fcBtUartTxAsync tx{};
    bool done = false, prog = false;
    size_t pendingLen = sizeof(h4);
    assert(tb376fcBtUartTxAsyncStart(&ctrl, &tx, h4, pendingLen, &done) == TB376FC_BT_OK);
    assert(!done && tx.active == 1u && tx.sent == 64u);

    m.txFifoStatus = 0u;
    m.failWriteOff = TB376FC_SE_GENI_TX_FIFOn;
    m.failWriteAfterCount = 16u;
    assert(tb376fcBtUartTxAsyncStep(&ctrl, &tx, &done, &prog) == TB376FC_BT_ERR_MMIO);
    assert(tx.sent == 64u);
    assert(tb376fcBtUartTxAsyncOnError(&tx, &pendingLen) == 1u);
    assert(tx.active == 0u && tx.sent == 0u && pendingLen == 0u);

    /* 2. Start fails BEFORE pushing any bytes (sent == 0) -> MUST preserve pendingLen for retry! */
    m.geniStatus &= ~TB376FC_GENI_STATUS_M_ACTIVE;
    m.failWriteOff = TB376FC_SE_UART_TX_TRANS_LEN;
    m.failWriteAfterCount = 0u;
    pendingLen = sizeof(h4);
    tx.sent = 99u; /* stale sent from earlier txn must be reset on Start */
    assert(tb376fcBtUartTxAsyncStart(&ctrl, &tx, h4, pendingLen, &done) == TB376FC_BT_ERR_MMIO);
    assert(tx.sent == 0u);
    assert(tb376fcBtUartTxAsyncOnError(&tx, &pendingLen) == 0u);
    assert(pendingLen == sizeof(h4));

    /* 3. Start pushes 4 B then hits MMIO write error -> MUST drop partial (pendingLen = 0)! */
    m.txFifoWrites = 0u;
    m.failWriteOff = TB376FC_SE_GENI_TX_FIFOn;
    m.failWriteAfterCount = 1u;
    assert(tb376fcBtUartTxAsyncStart(&ctrl, &tx, h4, pendingLen, &done) == TB376FC_BT_ERR_MMIO);
    assert(tx.sent == 4u);
    assert(tb376fcBtUartTxAsyncOnError(&tx, &pendingLen) == 1u);
    assert(tx.active == 0u && tx.sent == 0u && pendingLen == 0u);
}

void test_coalesced_hci_events_preserved_in_fw_loader(void) {
    /* Pack 7 back-to-back HCI events into ONE contiguous RX FIFO burst across 4-byte word boundaries:
     *   1) EDL_PATCH_VER_RES_EVT (16 B)
     *   2) EDL_CMD_EXE_STATUS_EVT VSE (5 B)  -- coalesced directly with #3!
     *   3) CC(0xFC00 EDL_PATCH_CMD) (7 B)
     *   4) CC(0x0C03 HCI_Reset) (7 B)
     *   5) CC(0xFC14 Set_BDADDR) (7 B)
     *   6) CC(0x1001 Read_Local_Version) (15 B)
     *   7) CC(0x1009 Read_BD_ADDR) (13 B)
     * Total = 70 bytes (>64B stack chunk!). Without 1-byte rxSpill reads in waitForHciEvent(),
     * trailing coalesced events are discarded and tb376fcBtLoadFirmware() times out. */
    uint8_t stream[80];
    size_t slen = 0u;
    auto pushBytes = [&](const uint8_t *src, size_t n) {
        memcpy(stream + slen, src, n);
        slen += n;
    };
    const uint8_t verEvt[16] = {
        0x04, 0xFF, 13u, TB376FC_QCA_EDL_PATCH_VER_RES_EVT,
        0x01, 0x02, 0x03, 0x04, /* socId */
        0x10, 0x02, 0x00, 0x00, /* romVersion */
        0x00, 0x00, 0x00, 0x00
    };
    const uint8_t vseEvt[5]  = { 0x04, 0xFF, 2u, TB376FC_QCA_EDL_CMD_EXE_STATUS_EVT, 0x00 };
    const uint8_t edlCc[7]   = { 0x04, 0x0E, 4u, 1u, 0x00, 0xFC, 0x00 };
    const uint8_t rstCc[7]   = { 0x04, 0x0E, 4u, 1u, 0x03, 0x0C, 0x00 };
    const uint8_t bdaCc[7]   = { 0x04, 0x0E, 4u, 1u, 0x14, 0xFC, 0x00 };
    const uint8_t lvrCc[15]  = { 0x04, 0x0E, 12u, 1u, 0x01, 0x10, 0x00, 0x0E, 0x00, 0x00, 0x0E, 0x1D, 0x00, 0x34, 0x12 };
    const uint8_t rbdCc[13]  = { 0x04, 0x0E, 10u, 1u, 0x09, 0x10, 0x00, 0xC0, 0x6F, 0x37, 0x00, 0x00, 0x02 };
    pushBytes(verEvt, sizeof(verEvt));
    pushBytes(vseEvt, sizeof(vseEvt));
    pushBytes(edlCc, sizeof(edlCc));
    pushBytes(rstCc, sizeof(rstCc));
    pushBytes(bdaCc, sizeof(bdaCc));
    pushBytes(lvrCc, sizeof(lvrCc));
    pushBytes(rbdCc, sizeof(rbdCc));
    assert(slen == 70u);

    MockGeniSe m;
    const uint32_t words = static_cast<uint32_t>((slen + 3u) / 4u);
    for (uint32_t w = 0u; w < words; ++w) {
        uint32_t word = 0u;
        for (uint32_t b = 0u; b < 4u && (w * 4u + b) < slen; ++b) {
            word |= static_cast<uint32_t>(stream[w * 4u + b]) << (8u * b);
        }
        m.rxWords[w] = word;
    }
    m.rxWordCount = words;
    const uint32_t lastValid = static_cast<uint32_t>(slen % 4u);
    m.rxFifoStatus = TB376FC_GENI_RX_LAST_BIT | (lastValid << TB376FC_GENI_RX_LAST_VALID_SHIFT) | words;

    /* Minimal valid Orne TLV (downloadMode = 0 -> waits for BOTH VSE and CC!) + valid SHA-256 */
    uint8_t tlv[4u + TB376FC_BT_ORNE_PATCH_HDR_LEN + 8u + TB376FC_BT_ORNE_SHA256_LEN];
    memset(tlv, 0, sizeof(tlv));
    const uint32_t totalSize = TB376FC_BT_ORNE_PATCH_HDR_LEN + 8u;
    const uint32_t tlvLen = totalSize + TB376FC_BT_ORNE_SHA256_LEN;
    tlv[0] = TB376FC_BT_TLV_TYPE_PATCH;
    tlv[1] = static_cast<uint8_t>(tlvLen & 0xFFu);
    tlv[2] = static_cast<uint8_t>((tlvLen >> 8) & 0xFFu);
    tlv[3] = static_cast<uint8_t>((tlvLen >> 16) & 0xFFu);
    tlv[4] = static_cast<uint8_t>(totalSize & 0xFFu); /* totalSize */
    tlv[8] = 8u;                                      /* dataLength = 4B payload + 4B footer */
    tlv[4 + 10] = TB376FC_BT_DL_MODE_NONE;
    tb376fcBtSha256(tlv + 4u, totalSize, tlv + 4u + totalSize);

    /* Minimal valid NVM TLV with Tag 27 */
    uint8_t nvm[4 + 12 + 4];
    memset(nvm, 0, sizeof(nvm));
    nvm[0] = TB376FC_BT_TLV_TYPE_NVM;
    nvm[1] = 16u;
    nvm[4] = 27u; nvm[6] = 4u;
    nvm[16] = 0x01u; nvm[17] = 0x01u;

    Tb376fcBtController ctrl{};
    ctrl.ops.ctx = &m;
    ctrl.ops.read32 = mockRead32;
    ctrl.ops.write32 = mockWrite32;
    ctrl.ops.udelay = mockUdelay;
    ctrl.ops.dsb = mockDsb;
    ctrl.txFifoDepth = 16u;
    ctrl.rxFifoDepth = 16u;
    ctrl.uartInitialized = true;
    tb376fcBtDefaultConfig(&ctrl.cfg);
    ctrl.cfg.pollLimit = 16u;
    ctrl.currentBaud = ctrl.cfg.operatingBaud; /* skip baud ramp */
    tb376fcBtH4ReassemblerInit(&ctrl.rxReasm);

    Tb376fcBtFirmwareBundle bundle{};
    bundle.tlvData = tlv;
    bundle.tlvLen = sizeof(tlv);
    bundle.nvmData = nvm;
    bundle.nvmLen = sizeof(nvm);

    Tb376fcBtLoadReport rep{};
    const int rc = tb376fcBtLoadFirmware(&ctrl, &bundle, &rep);
    assert(rc == TB376FC_BT_OK);
    assert(rep.tlvVerified && rep.hciResetDone && rep.bdAddrProgrammed);
    assert(rep.romVersion == 0x00000210u && rep.socId == 0x04030201u);
    assert(rep.localHciVersion == 0x0Eu && rep.localManufacturer == 0x001Du && rep.localLmpSubversion == 0x1234u);
    assert(rep.programmedBdAddr[0] == 0xC0u && rep.programmedBdAddr[5] == 0x02u);
}

void test_setbaud_rfr_release_cancel_abort_wait_and_aw88461_mask(void) {
    /* 1. tb376fcBtUartSetBaud MUST release MANUAL_RFR on clock-config & SE clock-write errors */
    {
        MockGeniSe m;
        m.failWriteOff = TB376FC_GENI_SER_M_CLK_CFG;
        Tb376fcBtController ctrl{};
        ctrl.ops.ctx = &m;
        ctrl.ops.read32 = mockRead32;
        ctrl.ops.write32 = mockWrite32;
        ctrl.ops.udelay = mockUdelay;
        ctrl.ops.dsb = mockDsb;
        ctrl.uartInitialized = true;

        assert(tb376fcBtUartSetBaud(&ctrl, TB376FC_BT_BAUD_OPER) == TB376FC_BT_ERR_MMIO);
        assert(m.manualRfrWrites >= 2u);
        assert((m.manualRfrVal & (TB376FC_UART_RFR_HIGH | TB376FC_UART_RFR_READY)) == 0u);
    }
    {
        MockGeniSe m;
        m.failWriteOff = 0xFFFFFFFEu; /* fail GCC RCG write */
        Tb376fcBtController ctrl{};
        ctrl.ops.ctx = &m;
        ctrl.ops.read32 = mockRead32;
        ctrl.ops.write32 = mockWrite32;
        ctrl.ops.udelay = mockUdelay;
        ctrl.ops.dsb = mockDsb;
        ctrl.uartInitialized = true;

        assert(tb376fcBtUartSetBaud(&ctrl, TB376FC_BT_BAUD_OPER) != TB376FC_BT_OK);
        assert(m.manualRfrWrites >= 2u);
        assert((m.manualRfrVal & (TB376FC_UART_RFR_HIGH | TB376FC_UART_RFR_READY)) == 0u);
    }

    /* 2. tb376fcBtUartCancelRxTx MUST poll M_CMD_ABORT_DONE & S_CMD_ABORT_DONE before clearing */
    {
        MockGeniSe m;
        m.geniStatus = TB376FC_GENI_STATUS_M_ACTIVE | TB376FC_GENI_STATUS_S_ACTIVE;
        m.mCancelNeverDone = true;
        m.sCancelNeverDone = true;
        m.mAbortPollsBeforeDone = 3u;
        m.sAbortPollsBeforeDone = 4u;

        Tb376fcBtController ctrl{};
        ctrl.ops.ctx = &m;
        ctrl.ops.read32 = mockRead32;
        ctrl.ops.write32 = mockWrite32;
        ctrl.ops.udelay = mockUdelay;
        ctrl.ops.dsb = mockDsb;
        ctrl.cfg.pollLimit = 10u;
        ctrl.uartInitialized = true;

        assert(tb376fcBtUartCancelRxTx(&ctrl) == TB376FC_BT_OK);
        assert(m.mAbortWrites == 1u && m.sAbortWrites == 1u);
        assert(m.mAbortPollCount == 3u && m.sAbortPollCount == 4u);
        assert(!m.mAbortClearedBeforeDone && !m.sAbortClearedBeforeDone);
    }

    /* 3. Verify AW88461 hardware safe-mute bitmask equals exact 0x8103 (bit 15 ULS_HMUTE) */
    const uint16_t safeMute = static_cast<uint16_t>(
        TB376FC_AW882XX_SYSCTRL_PWDN |
        TB376FC_AW882XX_SYSCTRL_AMPPD |
        TB376FC_AW882XX_SYSCTRL_HMUTE |
        TB376FC_AW882XX_SYSCTRL_ULS_HMUTE);
    assert(safeMute == 0x8103u);
}

}  // namespace

extern "C" void tb376fc_rpmh_drv2_lock(void) {
    gBtDrv2LockCalls += 1u;
    gBtDrv2LockDepth += 1;
}

extern "C" void tb376fc_rpmh_drv2_unlock(void) {
    gBtDrv2UnlockCalls += 1u;
    gBtDrv2LockDepth -= 1;
}

int main(void) {
    test_tx_timeout_never_cancels_rx();
    test_rx_preserves_last_irq_on_partial_drain();
    test_nvm_tag27_ibs_disable_byte0();
    test_nvm_tag27_deepsleep_bootarg_modes();
    test_async_uart_tx_256b_zero_spin();
    test_async_uart_tx_busy_guard();
    test_bt_rpmh_oryon_hardening_and_lock_balance();
    test_bt_rpmh_early_write_error_restores_irq_and_unlocks();
    test_bt_rpmh_reclaims_stale_bootloader_trigger();
    test_async_tx_mid_packet_error_drops_partial_frame();
    test_coalesced_hci_events_preserved_in_fw_loader();
    test_setbaud_rfr_release_cancel_abort_wait_and_aw88461_mask();
    printf("PASS [test_bt_uart_nvm]: ASYNC BT UART/NVM + DRV2 RPMH UNIT TESTS PASSED (12/12)\n");
    return 0;
}
