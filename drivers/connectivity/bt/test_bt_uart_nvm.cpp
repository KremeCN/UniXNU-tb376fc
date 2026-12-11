// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit test for Stage 1B Orne GENI UART TX/RX recovery & NVM Tag 27 IBS disable
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "Tb376fcBt.h"

namespace {

struct MockGeniSe {
    uint32_t geniStatus = TB376FC_GENI_STATUS_S_ACTIVE;
    uint32_t mIrqStatus = 0u;
    uint32_t sIrqStatus = 0u;
    uint32_t txFifoStatus = 0u;
    uint32_t rxFifoStatus = 0u;
    uint32_t rxWords[8] = {0};
    uint32_t rxWordIdx = 0u;
    uint32_t rxWordCount = 0u;
    uint32_t mCancelWrites = 0u;
    uint32_t sCancelWrites = 0u;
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
        *outVal = m->mIrqStatus;
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_S_IRQ_STATUS:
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
    const uint32_t off = static_cast<uint32_t>(physAddr - TB376FC_BT_QUP2_SE6_BASE);
    switch (off) {
    case TB376FC_SE_UART_TX_TRANS_LEN:
        m->txTransLen = val;
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_TX_FIFOn:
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
            m->mIrqStatus |= TB376FC_GENI_M_CMD_CANCEL_DONE;
            m->geniStatus &= ~TB376FC_GENI_STATUS_M_ACTIVE;
        }
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_M_IRQ_CLEAR:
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
        m->sCancelWrites++;
        m->geniStatus &= ~TB376FC_GENI_STATUS_S_ACTIVE;
        return TB376FC_BT_OK;
    case TB376FC_SE_GENI_S_IRQ_CLEAR:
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

}  // namespace

int main(void) {
    test_tx_timeout_never_cancels_rx();
    test_rx_preserves_last_irq_on_partial_drain();
    test_nvm_tag27_ibs_disable_byte0();
    test_nvm_tag27_deepsleep_bootarg_modes();
    test_async_uart_tx_256b_zero_spin();
    test_async_uart_tx_busy_guard();
    printf("PASS [test_bt_uart_nvm]: ASYNC BT UART/NVM UNIT TESTS PASSED\n");
    return 0;
}
