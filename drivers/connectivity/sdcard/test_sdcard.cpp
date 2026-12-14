/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host ASan+UBSan test suite for microSD (`Tb376fcSdcardCore.cpp`). */
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>

#include "Tb376fcSdcard.h"

namespace {

int gAsserts = 0;
int gFails = 0;

#define CHK(cond, msg) do { \
    ++gAsserts; \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); \
        ++gFails; \
    } \
} while (0)

struct MockSdHw {
    std::map<uint64_t, uint32_t> regs;
    uint32_t writeCount = 0;
    uint32_t wr16Count = 0;
    uint32_t wr8Count = 0;
    uint32_t sdhcReadCount = 0;
    uint32_t rpmhWrites = 0;
    uint32_t rpmhBatches = 0;
    uint32_t rpmhInFlightPolls = 0;
    uint32_t rpmhCurInFlight = 0;
    uint32_t rpmhStaleIdleReads = 0;
    uint32_t rpmhCurStaleIdle = 0;
    bool     rpmhAwaitFirstPoll = false;
    uint32_t rpmhDelayBeforeFirstPollUs = 0;
    uint32_t rpmhMinPrePollDelayUs = UINT32_MAX;
    uint32_t totalUdelayUs = 0;
    uint32_t totalMsleepMs = 0;
    uint32_t pwrCtlWriteCount = 0;
    uint32_t clkOffZeroSeen = 0;
    uint32_t cmd12Count = 0;
    uint32_t cmd12AbortSeen = 0;
    uint32_t cmd13Count = 0;
    uint32_t cmd18Count = 0;
    uint32_t cmd24Count = 0;
    uint32_t cmd25Count = 0;
    uint32_t cmd6Count = 0;
    uint32_t cmd6CheckCount = 0;
    uint32_t cmd6SwitchHsCount = 0;
    uint32_t cmd6SwitchDsCount = 0;
    uint32_t fifo32Calls = 0;
    bool     cardSupportsHs = true;
    bool     corruptReadAt50Mhz = false;
    bool     injectDataCrcAt50Mhz = false;
    uint32_t pioDelayPolls = 0;
    uint32_t pioCurDelayPolls = 0;
    uint32_t pwrctlClearCount = 0;
    uint32_t pwrctlCtlLast = 0;
    int32_t  injectTimeoutCmd = -1;       /* >=0: specific cmd, -2: CMD8 + CMD55 both timeout */
    uint32_t injectCmd55FailBudget = 0;   /* Countdown of transient CMD55 timeouts for retry test */
    uint32_t injectAcmd41SilentBudget = 0;/* Countdown of silent ist==0 ACMD41 timeouts (live silicon repro) */
    bool     injectAcmd41SetCmdInhibit = false; /* Simulate PSTATE_CMD_INHIBIT during silent ACMD41 hang */
    uint32_t nonDataXferModeWr16Count = 0;
    uint32_t dataXferModeWr16Count = 0;
    bool     xferModeWrittenBeforeCmd = false;
    uint32_t cmd55LastDoneUdelayUs = 0;
    uint32_t minCmd55ToAcmd41DelayUs = UINT32_MAX;
    uint32_t acmd41SilentWithoutAppCmd = 0;
    bool     requireRootEnForRcgUpdate = true;
    uint32_t rcgUpdateCount = 0;
    uint32_t rcgUpdatesWithRootEn = 0;
    uint32_t rcgFirstCfg = 0, rcgFirstM = 0, rcgFirstN = 0, rcgFirstD = 0;
    uint32_t rcgLastCfg = 0, rcgLastM = 0, rcgLastN = 0, rcgLastD = 0;
    bool     stallResetAllUntilPwrctlAck = false;
    bool     resetAllStalled = false;
    uint32_t resetAllPwrctlAckCount = 0;
    uint8_t  cardBlocks[16][512] = {};
    uint32_t pioBuf[128 * 16] = {};
    uint32_t pioWords = 0;
    uint32_t pioIdx = 0;
    bool     pioWriteActive = false;
    bool     pioLevelOnlyMulti = false;   /* Multi-block blocks 1..N signal PSTATE_BUF_{RD,WR}_EN without INT */
    uint32_t pioWriteLba = 0;
    uint32_t pioWriteBlocks = 0;
    uint32_t acmd41Count = 0;
    uint32_t lastCmd = 0;
    uint32_t lastArg = 0;
    uint32_t pendingApp = 0;
    uint32_t resp[4] = {};
    uint32_t dat0BusyPolls = 0;
    uint32_t postWriteDat0BusyPolls = 0;
    uint32_t cmd13BusyPolls = 0;
    uint32_t cidPsn = 0x11223344U;
    uint32_t rscId = 0x00030000U; /* SM8735P Apps RSC v3.0 */
    bool     simulatePwrctlEvent = true;
    uint32_t pwrctlStickyReads = 0;
    std::vector<std::pair<uint32_t, uint32_t>> rpmhLog;

    MockSdHw() {
        resetRegs();
    }

    void resetRegs() {
        regs.clear();
        regs[TB376FC_SD_GPIO39_CTL_PA] = 0x3U;
        regs[TB376FC_SD_GPIO39_IO_PA]  = 0x0U; /* Low = no card (active-high, running.dts cd-gpios=<&tlmm 39 0>) */
        regs[TB376FC_SD_GCC_BCR_PA] = 0U;
        /* Match live TB376FC RO probe: apps=0x80004000 (bit 14 MEM_CORE_RETAIN set!) */
        regs[TB376FC_SD_GCC_APPS_CBCR_PA] =
            TB376FC_SD_GCC_CBCR_CLK_OFF | TB376FC_SD_GCC_CBCR_MEM_CORE_RETAIN;
        regs[TB376FC_SD_GCC_AHB_CBCR_PA]  = TB376FC_SD_GCC_CBCR_CLK_OFF;
        regs[TB376FC_SD_GCC_APPS_CMD_RCGR_PA] = TB376FC_SD_GCC_RCG_CMD_ROOT_OFF;
        regs[TB376FC_SD_GCC_APPS_CFG_RCGR_PA] = 0U;
        regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_SLOT_HOST_VER] = 0x00020000U;
        regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE] = 0x01ff0000U; /* DAT0..3 HIGH */
        regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CAPABILITIES]  = 0x2568c8b2U;
        regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CAPABILITIES_1] = 0x00000077U;
        regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_MCI_VERSION] = 0x1000004dU;
        regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_DLL_CONFIG] = 0x0007442cU;
        regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_STATUS] = 0U;
        regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC] = 0x00000000U;
        regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC3] =
            TB376FC_SDHCI_MSM_VSPEC3_DM_REQ_STOP_EN | TB376FC_SDHCI_MSM_VSPEC3_PWRSAVE_DLL;
        regs[TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_RSC_ID_OFF] = rscId;
        const bool v3 = (((rscId >> 16U) & 0xffU) > 2U);
        const uint32_t statOff = v3 ? TB376FC_SD_RPMH_V3_STAT_OFF : TB376FC_SD_RPMH_V27_STAT_OFF;
        for (uint32_t t = 0U; t < TB376FC_SD_RPMH_ACTIVE_TCS_COUNT; ++t) {
            const uint64_t tb = TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_TCS_OFFSET +
                                (static_cast<uint64_t>(t) * TB376FC_SD_RPMH_TCS_DISTANCE);
            regs[tb + statOff] = 1U;
        }
    }

    void setupMockCardBlocks() {
        std::memset(cardBlocks, 0, sizeof(cardBlocks));
        /* Sector 0: Protective GPT MBR */
        cardBlocks[0][440] = 0x78; cardBlocks[0][441] = 0x56; cardBlocks[0][442] = 0x34; cardBlocks[0][443] = 0x12;
        cardBlocks[0][446 + 4] = TB376FC_SD_MBR_TYPE_GPT_PROTECTIVE;
        cardBlocks[0][446 + 8] = 1;
        cardBlocks[0][446 + 12] = 0xff; cardBlocks[0][446 + 13] = 0xff;
        cardBlocks[0][510] = 0x55; cardBlocks[0][511] = 0xaa;
        /* Sector 1: Valid UEFI GPT Header */
        std::memcpy(cardBlocks[1], "EFI PART", 8);
        cardBlocks[1][8] = 0x00; cardBlocks[1][9] = 0x00; cardBlocks[1][10] = 0x01; cardBlocks[1][11] = 0x00;
        cardBlocks[1][12] = 92;
        cardBlocks[1][24] = 1;
        cardBlocks[1][40] = 34;
        cardBlocks[1][48] = 0xe8; cardBlocks[1][49] = 0x03;
        cardBlocks[1][72] = 2;
        cardBlocks[1][80] = 128;
        cardBlocks[1][84] = 128;
        uint32_t crc = tb376fc_sd_crc32(cardBlocks[1], 92);
        cardBlocks[1][16] = static_cast<uint8_t>(crc & 0xffU);
        cardBlocks[1][17] = static_cast<uint8_t>((crc >> 8U) & 0xffU);
        cardBlocks[1][18] = static_cast<uint8_t>((crc >> 16U) & 0xffU);
        cardBlocks[1][19] = static_cast<uint8_t>((crc >> 24U) & 0xffU);
        /* Deterministic test pattern in sectors 2..15 */
        for (uint32_t s = 2U; s < 16U; ++s) {
            for (uint32_t i = 0U; i < 512U; ++i) {
                cardBlocks[s][i] = static_cast<uint8_t>((s * 37U + i * 13U) & 0xffU);
            }
        }
    }
};

void mockHandleCmd(MockSdHw *hw, uint32_t cmdWord) {
    const uint32_t cmd = (cmdWord >> 8U) & 0x3fU;
    const uint32_t cmdFlags = cmdWord & 0xffU;
    const uint32_t blkCnt = (hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_BLKSIZE_BLKCNT] >> 16U) & 0xffffU;
    if (hw->xferModeWrittenBeforeCmd) {
        if ((cmdFlags & TB376FC_SDHCI_CMD_DATA) != 0U) {
            hw->dataXferModeWr16Count++;
        } else {
            hw->nonDataXferModeWr16Count++;
        }
        hw->xferModeWrittenBeforeCmd = false;
    }
    hw->lastCmd = cmd;
    std::memset(hw->resp, 0, sizeof(hw->resp));
    if ((hw->injectTimeoutCmd >= 0 && cmd == static_cast<uint32_t>(hw->injectTimeoutCmd)) ||
        (hw->injectTimeoutCmd == -2 &&
         (cmd == TB376FC_SD_CMD8_SEND_IF_COND || cmd == TB376FC_SD_CMD55_APP_CMD))) {
        hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |=
            TB376FC_SDHCI_INT_ERROR | TB376FC_SDHCI_INT_CMD_TIMEOUT;
        return;
    }
    if (cmd == TB376FC_SD_CMD55_APP_CMD && hw->injectCmd55FailBudget > 0U) {
        hw->injectCmd55FailBudget--;
        hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |=
            TB376FC_SDHCI_INT_ERROR | TB376FC_SDHCI_INT_CMD_TIMEOUT;
        return;
    }
    if (cmd == TB376FC_SD_ACMD41_SD_SEND_OP_COND) {
        if (hw->pendingApp == 0U) {
            hw->acmd41SilentWithoutAppCmd++;
        } else {
            const uint32_t gap = hw->totalUdelayUs - hw->cmd55LastDoneUdelayUs;
            if (gap < hw->minCmd55ToAcmd41DelayUs) {
                hw->minCmd55ToAcmd41DelayUs = gap;
            }
        }
        if (hw->injectAcmd41SilentBudget > 0U) {
            hw->injectAcmd41SilentBudget--;
            hw->pendingApp = 0; /* Simulates card exiting APP_CMD; retry MUST re-issue CMD55! */
            if (hw->injectAcmd41SetCmdInhibit) {
                hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE] |= TB376FC_SDHCI_PSTATE_CMD_INHIBIT;
            }
            /* Leave INT_STATUS == 0x0 (exact live-silicon silent poll timeout signature) */
            return;
        }
    }
    hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |= TB376FC_SDHCI_INT_CMD_COMPLETE;

    if (cmd == TB376FC_SD_CMD8_SEND_IF_COND) {
        hw->resp[0] = hw->lastArg;
    } else if (cmd == TB376FC_SD_CMD55_APP_CMD) {
        hw->pendingApp = 1;
        hw->cmd55LastDoneUdelayUs = hw->totalUdelayUs;
        hw->resp[0] = 0x20U;
    } else if (hw->pendingApp && cmd == TB376FC_SD_ACMD41_SD_SEND_OP_COND) {
        hw->pendingApp = 0;
        hw->acmd41Count++;
        hw->resp[0] = (hw->acmd41Count >= 2U)
                          ? (TB376FC_SD_OCR_BUSY | TB376FC_SD_OCR_CCS | TB376FC_SD_OCR_VDD_WINDOW)
                          : TB376FC_SD_OCR_VDD_WINDOW;
    } else if (cmd == TB376FC_SD_CMD2_ALL_SEND_CID) {
        /* MID=0x03 OID="SD" PNM="SC64G" PRV=8.0 PSN=hw->cidPsn MDT=2025-07 */
        hw->resp[3] = 0x00035344U;
        hw->resp[2] = 0x53433634U;
        hw->resp[1] = 0x47800000U | ((hw->cidPsn >> 16U) & 0xffffU);
        hw->resp[0] = ((hw->cidPsn & 0xffffU) << 16U) | 0x0197U;
    } else if (cmd == TB376FC_SD_CMD3_SEND_RELATIVE_ADDR) {
        hw->resp[0] = 0xaaaa0000U;
    } else if (cmd == TB376FC_SD_CMD9_SEND_CSD) {
        /* CSD v2.0, C_SIZE = 122879 -> 61440 MiB (125829120 sectors) */
        hw->resp[3] = 0x00400e00U;
        hw->resp[2] = 0x325b5900U;
        hw->resp[1] = 0x01dfff00U;
        hw->resp[0] = 0x7f800a40U;
    } else if (hw->pendingApp && cmd == TB376FC_SD_ACMD51_SEND_SCR) {
        hw->pendingApp = 0;
        hw->pioBuf[0] = 0x00803502U;
        hw->pioBuf[1] = 0x00000000U;
        hw->pioWords = 2;
        hw->pioIdx = 0;
        hw->pioWriteActive = false;
        hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |= TB376FC_SDHCI_INT_DATA_AVAIL;
    } else if (hw->pendingApp && cmd == TB376FC_SD_ACMD6_SET_BUS_WIDTH) {
        hw->pendingApp = 0;
        hw->resp[0] = 0x920U;
    } else if (!hw->pendingApp && cmd == TB376FC_SD_CMD6_SWITCH_FUNC) {
        hw->cmd6Count++;
        const bool isSwitch = (hw->lastArg & UINT32_C(0x80000000)) != 0U;
        const uint32_t grp1 = hw->lastArg & 0x0fU;
        if (!isSwitch) {
            hw->cmd6CheckCount++;
        } else if (grp1 == 1U) {
            hw->cmd6SwitchHsCount++;
        } else if (grp1 == 0U) {
            hw->cmd6SwitchDsCount++;
        }
        uint8_t st[64];
        std::memset(st, 0, sizeof(st));
        st[0] = 0x00U;
        st[1] = 0x64U; /* 100 mA max current */
        st[13] = hw->cardSupportsHs ? 0x03U : 0x01U; /* bit 0=DS, bit 1=HS */
        if (grp1 == 1U) {
            st[16] = hw->cardSupportsHs ? 0x01U : 0x0fU;
        } else {
            st[16] = 0x00U;
        }
        std::memcpy(hw->pioBuf, st, 64);
        hw->pioWords = 16;
        hw->pioIdx = 0;
        hw->pioWriteActive = false;
        hw->resp[0] = TB376FC_SD_R1_READY_FOR_DATA | TB376FC_SD_R1_STATE_TRAN;
        hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |= TB376FC_SDHCI_INT_DATA_AVAIL;
    } else if (cmd == TB376FC_SD_CMD17_READ_SINGLE_BLOCK) {
        const uint32_t lba = hw->lastArg < 16U ? hw->lastArg : 0U;
        const bool at50 = ((hw->regs[TB376FC_SD_GCC_APPS_CFG_RCGR_PA] & 0x1fU) == 11U);
        if (at50 && hw->injectDataCrcAt50Mhz) {
            hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |=
                TB376FC_SDHCI_INT_ERROR | TB376FC_SDHCI_INT_DATA_CRC;
            return;
        }
        std::memcpy(hw->pioBuf, hw->cardBlocks[lba], 512);
        if (at50 && hw->corruptReadAt50Mhz) {
            hw->pioBuf[7] ^= 0x00010000U; /* Simulate 1-bit CRC-undetected/sampling glitch at 50 MHz */
        }
        hw->pioWords = 128;
        hw->pioIdx = 0;
        hw->pioWriteActive = false;
        hw->pioCurDelayPolls = hw->pioDelayPolls;
        if (hw->pioCurDelayPolls == 0U) {
            hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |= TB376FC_SDHCI_INT_DATA_AVAIL;
        }
    } else if (cmd == TB376FC_SD_CMD18_READ_MULTIPLE_BLOCK) {
        hw->cmd18Count++;
        const uint32_t cnt = (blkCnt > 0U && blkCnt <= 16U) ? blkCnt : 1U;
        for (uint32_t b = 0U; b < cnt; ++b) {
            const uint32_t lba = (hw->lastArg + b) < 16U ? (hw->lastArg + b) : 0U;
            std::memcpy(&hw->pioBuf[b * 128U], hw->cardBlocks[lba], 512);
        }
        hw->pioWords = cnt * 128U;
        hw->pioIdx = 0;
        hw->pioWriteActive = false;
        /* Keep DAT_INHIBIT set until CMD12 arrives (verifies CMD12 skips DAT_INHIBIT pre-wait!) */
        hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE] |= TB376FC_SDHCI_PSTATE_DAT_INHIBIT;
        hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |= TB376FC_SDHCI_INT_DATA_AVAIL;
    } else if (cmd == TB376FC_SD_CMD24_WRITE_BLOCK || cmd == TB376FC_SD_CMD25_WRITE_MULTIPLE_BLOCK) {
        const bool multi = (cmd == TB376FC_SD_CMD25_WRITE_MULTIPLE_BLOCK);
        if (multi) hw->cmd25Count++; else hw->cmd24Count++;
        const uint32_t cnt = multi ? ((blkCnt > 0U && blkCnt <= 16U) ? blkCnt : 1U) : 1U;
        hw->pioWriteActive = true;
        hw->pioWriteLba = hw->lastArg;
        hw->pioWriteBlocks = cnt;
        hw->pioWords = cnt * 128U;
        hw->pioIdx = 0;
        if (multi) {
            hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE] |= TB376FC_SDHCI_PSTATE_DAT_INHIBIT;
        }
        hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |= TB376FC_SDHCI_INT_SPACE_AVAIL;
    } else if (cmd == TB376FC_SD_CMD12_STOP_TRANSMISSION) {
        hw->cmd12Count++;
        if ((cmdFlags & TB376FC_SDHCI_CMD_ABORT) == TB376FC_SDHCI_CMD_ABORT) {
            hw->cmd12AbortSeen++;
        }
        hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE] &= ~TB376FC_SDHCI_PSTATE_DAT_INHIBIT;
        hw->resp[0] = TB376FC_SD_R1_READY_FOR_DATA | TB376FC_SD_R1_STATE_TRAN;
    } else if (cmd == TB376FC_SD_CMD13_SEND_STATUS) {
        hw->cmd13Count++;
        if (hw->cmd13BusyPolls > 0U) {
            hw->cmd13BusyPolls--;
            hw->resp[0] = (7U << 9U); /* PRG state, READY_FOR_DATA=0 */
        } else {
            hw->resp[0] = TB376FC_SD_R1_READY_FOR_DATA | TB376FC_SD_R1_STATE_TRAN;
        }
    }
}

void mockHandlePwrByte(MockSdHw *hw, uint8_t pwrByte) {
    hw->pwrCtlWriteCount++;
    uint32_t hp = hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE];
    hp = (hp & ~UINT32_C(0x0000ff00)) | (static_cast<uint32_t>(pwrByte) << 8U);
    hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE] = hp;
    if (hw->simulatePwrctlEvent) {
        if ((pwrByte & TB376FC_SDHCI_PWR_ON) != 0U) {
            hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_STATUS] =
                TB376FC_SDHCI_MSM_PWRCTL_BUS_ON | TB376FC_SDHCI_MSM_PWRCTL_IO_HIGH;
            hw->pwrctlStickyReads = 1U;
        } else {
            hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_STATUS] =
                TB376FC_SDHCI_MSM_PWRCTL_BUS_OFF;
            hw->pwrctlStickyReads = 0U;
        }
    }
}

int mockRd(void *raw, uint64_t pa, uint32_t *out) {
    auto *hw = static_cast<MockSdHw *>(raw);
    if (pa >= TB376FC_SD_SDHC2_BASE && pa < TB376FC_SD_SDHC2_BASE + TB376FC_SD_SDHC2_SIZE) {
        hw->sdhcReadCount++;
    }
    if (pa >= TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_TCS_OFFSET &&
        pa < TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_RSC_SIZE) {
        const bool v3 = (((hw->rscId >> 16U) & 0xffU) > 2U);
        const uint32_t statOff = v3 ? TB376FC_SD_RPMH_V3_STAT_OFF : TB376FC_SD_RPMH_V27_STAT_OFF;
        const uint32_t cmdStride = v3 ? TB376FC_SD_RPMH_V3_CMD_STRIDE : TB376FC_SD_RPMH_V27_CMD_STRIDE;
        const uint32_t cmdStatOff = v3 ? TB376FC_SD_RPMH_V3_CMD_STAT_OFF : TB376FC_SD_RPMH_V27_CMD_STAT_OFF;
        const uint64_t rel = pa - (TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_TCS_OFFSET);
        const uint64_t t = rel / TB376FC_SD_RPMH_TCS_DISTANCE;
        const uint64_t off = rel % TB376FC_SD_RPMH_TCS_DISTANCE;
        if (off == statOff) {
            if (hw->rpmhAwaitFirstPoll) {
                hw->rpmhAwaitFirstPoll = false;
                if (hw->rpmhDelayBeforeFirstPollUs < hw->rpmhMinPrePollDelayUs) {
                    hw->rpmhMinPrePollDelayUs = hw->rpmhDelayBeforeFirstPollUs;
                }
            }
            if (hw->rpmhCurStaleIdle > 0U) {
                hw->rpmhCurStaleIdle--;
                *out = 1U; /* Stale IDLE while CMD_STATUS is ISSUED && !COMPL! */
                return 0;
            }
            if (hw->rpmhCurInFlight > 0U) {
                hw->rpmhCurInFlight--;
                if (hw->rpmhCurInFlight == 0U) {
                    const uint64_t tb = TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_TCS_OFFSET +
                                        (t * TB376FC_SD_RPMH_TCS_DISTANCE);
                    hw->regs[tb + statOff] = 1U;
                    hw->regs[TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_IRQ_STAT_OFF] |= (UINT32_C(1) << t);
                    for (uint32_t s = 0U; s < 4U; ++s) {
                        hw->regs[tb + (s * cmdStride) + cmdStatOff] =
                            TB376FC_SD_RPMH_CMD_STAT_ISSUED | TB376FC_SD_RPMH_CMD_STAT_COMPL;
                    }
                }
            }
        }
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS && hw->pioCurDelayPolls > 0U) {
        hw->pioCurDelayPolls--;
        if (hw->pioCurDelayPolls == 0U) {
            hw->regs[pa] |= TB376FC_SDHCI_INT_DATA_AVAIL;
        }
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE) {
        uint32_t ps = hw->regs[pa];
        if (hw->dat0BusyPolls > 0U) {
            hw->dat0BusyPolls--;
            ps &= ~TB376FC_SDHCI_PSTATE_DAT0_LVL;
            ps |= TB376FC_SDHCI_PSTATE_DAT_INHIBIT;
        }
        *out = ps;
        return 0;
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_BUFFER) {
        *out = (hw->pioIdx < hw->pioWords) ? hw->pioBuf[hw->pioIdx++] : 0U;
        if (hw->pioIdx < hw->pioWords && (hw->pioIdx % 128U) == 0U) {
            if (hw->pioLevelOnlyMulti) {
                hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE] |= TB376FC_SDHCI_PSTATE_BUF_RD_EN;
            } else {
                hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |= TB376FC_SDHCI_INT_DATA_AVAIL;
            }
        }
        if (hw->pioIdx >= hw->pioWords) {
            hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE] &= ~TB376FC_SDHCI_PSTATE_BUF_RD_EN;
            hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |= TB376FC_SDHCI_INT_XFER_COMPLETE;
        }
        return 0;
    }
    if (pa >= TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_RESP0 &&
        pa <= TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_RESP3) {
        const uint32_t idx = static_cast<uint32_t>((pa - (TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_RESP0)) / 4U);
        *out = hw->resp[idx];
        return 0;
    }
    auto it = hw->regs.find(pa);
    *out = (it != hw->regs.end()) ? it->second : 0U;
    return 0;
}

int mockWr(void *raw, uint64_t pa, uint32_t val) {
    auto *hw = static_cast<MockSdHw *>(raw);
    hw->writeCount++;
    if (pa >= TB376FC_SD_RPMH_RSC_BASE && pa < TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_RSC_SIZE) {
        hw->regs[pa] = val;
        const bool v3 = (((hw->rscId >> 16U) & 0xffU) > 2U);
        const uint32_t cmdStride  = v3 ? TB376FC_SD_RPMH_V3_CMD_STRIDE   : TB376FC_SD_RPMH_V27_CMD_STRIDE;
        const uint32_t ctrlOff    = v3 ? TB376FC_SD_RPMH_V3_CTRL_OFF     : TB376FC_SD_RPMH_V27_CTRL_OFF;
        const uint32_t statOff    = v3 ? TB376FC_SD_RPMH_V3_STAT_OFF     : TB376FC_SD_RPMH_V27_STAT_OFF;
        const uint32_t cmdEnOff   = v3 ? TB376FC_SD_RPMH_V3_CMD_EN_OFF   : TB376FC_SD_RPMH_V27_CMD_EN_OFF;
        const uint32_t addrOff    = v3 ? TB376FC_SD_RPMH_V3_ADDR_OFF     : TB376FC_SD_RPMH_V27_ADDR_OFF;
        const uint32_t dataOff    = v3 ? TB376FC_SD_RPMH_V3_DATA_OFF     : TB376FC_SD_RPMH_V27_DATA_OFF;
        const uint32_t cmdStatOff = v3 ? TB376FC_SD_RPMH_V3_CMD_STAT_OFF : TB376FC_SD_RPMH_V27_CMD_STAT_OFF;
        if (pa == TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_IRQ_CLR_OFF) {
            hw->regs[TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_IRQ_STAT_OFF] &= ~val;
            return 0;
        }
        const uint64_t tcs0 = TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_TCS_OFFSET;
        if (pa >= tcs0) {
            const uint64_t rel = pa - tcs0;
            const uint64_t t = rel / TB376FC_SD_RPMH_TCS_DISTANCE;
            const uint64_t off = rel % TB376FC_SD_RPMH_TCS_DISTANCE;
            if (off == ctrlOff && (val & TB376FC_SD_RPMH_TCS_CTRL_TRIGGER) != 0U) {
                const uint64_t tb = tcs0 + t * TB376FC_SD_RPMH_TCS_DISTANCE;
                const uint32_t enMask = hw->regs[tb + cmdEnOff];
                hw->rpmhBatches++;
                hw->rpmhAwaitFirstPoll = true;
                hw->rpmhDelayBeforeFirstPollUs = 0U;
                for (uint32_t s = 0U; s < 4U; ++s) {
                    if ((enMask & (1U << s)) != 0U) {
                        const uint64_t cb = tb + (s * cmdStride);
                        hw->rpmhWrites++;
                        hw->rpmhLog.push_back({hw->regs[cb + addrOff], hw->regs[cb + dataOff]});
                        if (hw->rpmhInFlightPolls > 0U || hw->rpmhStaleIdleReads > 0U) {
                            hw->regs[cb + cmdStatOff] = TB376FC_SD_RPMH_CMD_STAT_ISSUED;
                        } else {
                            hw->regs[cb + cmdStatOff] =
                                TB376FC_SD_RPMH_CMD_STAT_ISSUED | TB376FC_SD_RPMH_CMD_STAT_COMPL;
                        }
                    }
                }
                hw->rpmhCurInFlight = hw->rpmhInFlightPolls;
                hw->rpmhCurStaleIdle = hw->rpmhStaleIdleReads;
                if (hw->rpmhCurInFlight > 0U && hw->rpmhCurStaleIdle == 0U) {
                    hw->regs[tb + statOff] = 0U;
                } else if (hw->rpmhCurInFlight == 0U && hw->rpmhCurStaleIdle == 0U) {
                    hw->regs[TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_IRQ_STAT_OFF] |= (UINT32_C(1) << t);
                }
            }
        }
        return 0;
    }
    if (pa == TB376FC_SD_GCC_APPS_CBCR_PA || pa == TB376FC_SD_GCC_AHB_CBCR_PA) {
        hw->regs[pa] = (val & 1U) ? (val & ~TB376FC_SD_GCC_CBCR_CLK_OFF)
                                  : (val | TB376FC_SD_GCC_CBCR_CLK_OFF);
        return 0;
    }
    if (pa == TB376FC_SD_GCC_APPS_CMD_RCGR_PA) {
        const bool rootEn = (val & TB376FC_SD_GCC_RCG_CMD_ROOT_EN) != 0U;
        const bool appsOn = (hw->regs[TB376FC_SD_GCC_APPS_CBCR_PA] & TB376FC_SD_GCC_CBCR_CLK_OFF) == 0U;
        uint32_t next = val & ~TB376FC_SD_GCC_RCG_CMD_ROOT_OFF;
        if (!rootEn && !appsOn) {
            next |= TB376FC_SD_GCC_RCG_CMD_ROOT_OFF;
        }
        if ((val & TB376FC_SD_GCC_RCG_CMD_UPDATE) != 0U) {
            hw->rcgUpdateCount++;
            if (rootEn) {
                hw->rcgUpdatesWithRootEn++;
            }
            if (!hw->requireRootEnForRcgUpdate || rootEn || appsOn) {
                next &= ~TB376FC_SD_GCC_RCG_CMD_UPDATE;
                const uint32_t cfg = hw->regs[TB376FC_SD_GCC_APPS_CFG_RCGR_PA];
                const uint32_t m = hw->regs[TB376FC_SD_GCC_APPS_M_PA];
                const uint32_t n = hw->regs[TB376FC_SD_GCC_APPS_N_PA];
                const uint32_t d = hw->regs[TB376FC_SD_GCC_APPS_D_PA];
                if (hw->rcgUpdateCount == 1U) {
                    hw->rcgFirstCfg = cfg; hw->rcgFirstM = m; hw->rcgFirstN = n; hw->rcgFirstD = d;
                }
                hw->rcgLastCfg = cfg; hw->rcgLastM = m; hw->rcgLastN = n; hw->rcgLastD = d;
            }
        }
        hw->regs[pa] = next;
        return 0;
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CLK_TOUT_SWRST) {
        uint32_t v = val & 0x00ffffffU;
        if ((v & 0xffffU) == 0U) {
            hw->clkOffZeroSeen++;
        }
        if ((v & TB376FC_SDHCI_CLK_INT_EN) != 0U) {
            v |= TB376FC_SDHCI_CLK_INT_STABLE;
        }
        hw->regs[pa] = v;
        return 0;
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE) {
        hw->regs[pa] = val;
        mockHandlePwrByte(hw, static_cast<uint8_t>((val >> 8U) & 0xffU));
        return 0;
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_CLEAR) {
        hw->pwrctlClearCount++;
        if (hw->pwrctlStickyReads > 0U) {
            hw->pwrctlStickyReads--;
        } else {
            hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_STATUS] &= ~val;
        }
        return 0;
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_CTL) {
        hw->pwrctlCtlLast = val;
        hw->regs[pa] = val;
        if (hw->resetAllStalled && (val & TB376FC_SDHCI_MSM_PWRCTL_BUS_SUCCESS) != 0U) {
            hw->resetAllStalled = false;
            hw->resetAllPwrctlAckCount++;
            hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CLK_TOUT_SWRST] &= 0x00ffffffU;
        }
        return 0;
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS) {
        hw->regs[pa] &= ~val;
        return 0;
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_ARGUMENT) {
        hw->lastArg = val;
        hw->regs[pa] = val;
        return 0;
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_BUFFER) {
        if (hw->pioWriteActive && hw->pioIdx < hw->pioWords) {
            hw->pioBuf[hw->pioIdx++] = val;
            if (hw->pioIdx < hw->pioWords && (hw->pioIdx % 128U) == 0U) {
                if (hw->pioLevelOnlyMulti) {
                    hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE] |= TB376FC_SDHCI_PSTATE_BUF_WR_EN;
                } else {
                    hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |= TB376FC_SDHCI_INT_SPACE_AVAIL;
                }
            }
            if (hw->pioIdx >= hw->pioWords) {
                for (uint32_t b = 0U; b < hw->pioWriteBlocks; ++b) {
                    const uint32_t lba = hw->pioWriteLba + b;
                    if (lba < 16U) {
                        std::memcpy(hw->cardBlocks[lba], &hw->pioBuf[b * 128U], 512);
                    }
                }
                hw->pioWriteActive = false;
                if (hw->postWriteDat0BusyPolls > 0U) {
                    hw->dat0BusyPolls = hw->postWriteDat0BusyPolls;
                    hw->postWriteDat0BusyPolls = 0U;
                }
                hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE] &= ~TB376FC_SDHCI_PSTATE_BUF_WR_EN;
                hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_INT_STATUS] |= TB376FC_SDHCI_INT_XFER_COMPLETE;
            }
        }
        return 0;
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_XFERMODE_CMD) {
        hw->regs[pa] = val;
        mockHandleCmd(hw, (val >> 16U) & 0xffffU);
        return 0;
    }
    hw->regs[pa] = val;
    return 0;
}

int mockWr16(void *raw, uint64_t pa, uint16_t val) {
    auto *hw = static_cast<MockSdHw *>(raw);
    hw->writeCount++;
    hw->wr16Count++;
    const uint64_t aligned = pa & ~3ULL;
    const uint32_t shift = static_cast<uint32_t>((pa & 2ULL) * 8ULL);
    uint32_t cur = hw->regs[aligned];
    cur = (cur & ~(UINT32_C(0xffff) << shift)) | (static_cast<uint32_t>(val) << shift);
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_CLOCK_CONTROL) {
        if (val == 0U) {
            hw->clkOffZeroSeen++;
        }
        if ((val & TB376FC_SDHCI_CLK_INT_EN) != 0U) {
            cur |= TB376FC_SDHCI_CLK_INT_STABLE;
        }
        hw->regs[aligned] = cur;
        return 0;
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_TRANSFER_MODE) {
        hw->xferModeWrittenBeforeCmd = true;
        hw->regs[aligned] = cur;
        return 0;
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_COMMAND) {
        hw->regs[aligned] = cur;
        mockHandleCmd(hw, val);
        return 0;
    }
    hw->regs[aligned] = cur;
    return 0;
}

int mockWr8(void *raw, uint64_t pa, uint8_t val) {
    auto *hw = static_cast<MockSdHw *>(raw);
    hw->writeCount++;
    hw->wr8Count++;
    const uint64_t aligned = pa & ~3ULL;
    const uint32_t shift = static_cast<uint32_t>((pa & 3ULL) * 8ULL);
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_POWER_CONTROL) {
        mockHandlePwrByte(hw, val);
        return 0;
    }
    if (pa == TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_SOFTWARE_RESET) {
        if ((val & TB376FC_SDHCI_RESET_ALL) != 0U && hw->stallResetAllUntilPwrctlAck) {
            hw->resetAllStalled = true;
            hw->regs[aligned] = (hw->regs[aligned] & 0x00ffffffU) | (static_cast<uint32_t>(val) << 24U);
            hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_PWRCTL_STATUS] =
                TB376FC_SDHCI_MSM_PWRCTL_BUS_OFF;
            return 0;
        }
        if ((val & TB376FC_SDHCI_RESET_CMD) != 0U) {
            hw->regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_PRESENT_STATE] &= ~TB376FC_SDHCI_PSTATE_CMD_INHIBIT;
        }
        /* Self-clearing reset byte in SDHCI */
        hw->regs[aligned] &= 0x00ffffffU;
        return 0;
    }
    uint32_t cur = hw->regs[aligned];
    cur = (cur & ~(UINT32_C(0xff) << shift)) | (static_cast<uint32_t>(val) << shift);
    hw->regs[aligned] = cur;
    return 0;
}

void mockBarrier(void *) {}
void mockUdelay(void *raw, uint32_t us) {
    auto *hw = static_cast<MockSdHw *>(raw);
    if (hw) {
        hw->totalUdelayUs += us;
        if (hw->rpmhAwaitFirstPoll) {
            hw->rpmhDelayBeforeFirstPollUs += us;
        }
    }
}
void mockMsleep(void *raw, uint32_t ms) {
    auto *hw = static_cast<MockSdHw *>(raw);
    if (hw) {
        hw->totalMsleepMs += ms;
    }
}
uint64_t mockNow(void *) { return 1000000ULL; }

int mockReadFifo32(void *raw, uint64_t pa, uint8_t *dst, uint32_t wordCount) {
    auto *hw = static_cast<MockSdHw *>(raw);
    if (!hw || !dst || wordCount == 0U || pa != TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_BUFFER) {
        return TB376FC_SD_ERR_MMIO;
    }
    hw->fifo32Calls++;
    for (uint32_t w = 0U; w < wordCount; ++w) {
        uint32_t word = 0U;
        if (mockRd(raw, pa, &word) != 0) return TB376FC_SD_ERR_MMIO;
        const size_t off = static_cast<size_t>(w) * 4U;
        dst[off + 0U] = static_cast<uint8_t>(word & 0xffU);
        dst[off + 1U] = static_cast<uint8_t>((word >> 8U) & 0xffU);
        dst[off + 2U] = static_cast<uint8_t>((word >> 16U) & 0xffU);
        dst[off + 3U] = static_cast<uint8_t>((word >> 24U) & 0xffU);
    }
    return TB376FC_SD_OK;
}

void testFirewallsAndModes() {
    CHK(tb376fc_sd_parse_boot_mode(0) == TB376FC_SD_MODE_OFF, "mode 0");
    CHK(tb376fc_sd_parse_boot_mode(1) == TB376FC_SD_MODE_RO_PROBE, "mode 1");
    CHK(tb376fc_sd_parse_boot_mode(2) == TB376FC_SD_MODE_ACTIVE_RO, "mode 2 (RO Files)");
    CHK(tb376fc_sd_parse_boot_mode(3) == TB376FC_SD_MODE_ACTIVE_RW, "mode 3 (RW Files)");
    CHK(tb376fc_sd_parse_boot_mode(4) == TB376FC_SD_MODE_OFF, "mode 4 invalid -> off");
    CHK(tb376fc_sd_parse_boot_mode(99) == TB376FC_SD_MODE_OFF, "mode 99 invalid -> off");

    CHK(tb376fc_sd_resolve_effective_ro(TB376FC_SD_MODE_OFF, 0) == true, "mode 0 RO");
    CHK(tb376fc_sd_resolve_effective_ro(TB376FC_SD_MODE_RO_PROBE, 0) == true, "mode 1 RO");
    CHK(tb376fc_sd_resolve_effective_ro(TB376FC_SD_MODE_ACTIVE_RO, 0) == true, "mode 2 RO");
    CHK(tb376fc_sd_resolve_effective_ro(TB376FC_SD_MODE_ACTIVE_RW, 0) == false, "mode 3 RW when -ro=0");
    CHK(tb376fc_sd_resolve_effective_ro(TB376FC_SD_MODE_ACTIVE_RW, 1) == true, "mode 3 RO when -ro=1 override");

    CHK(tb376fc_sd_hotplug_poll_ms(0) == 250U, "hotplug poll 250ms awake");
    CHK(tb376fc_sd_hotplug_poll_ms(1) == 2000U, "hotplug poll 2000ms screen-off");
    CHK(tb376fc_sd_hotplug_worker_wait_ms(0U, 0U, 0U) == 250U, "worker wait 250ms awake");
    CHK(tb376fc_sd_hotplug_worker_wait_ms(0U, 0U, 1U) == 2000U, "worker wait 2000ms screen-off pre-suspend");
    CHK(tb376fc_sd_hotplug_worker_wait_ms(1U, 0U, 0U) == 2000U, "worker wait 2000ms demand-resumed during sleep");
    CHK(tb376fc_sd_hotplug_worker_wait_ms(1U, 0U, 1U) == 2000U, "worker wait 2000ms demand-resumed screen-off");
    CHK(tb376fc_sd_hotplug_worker_wait_ms(1U, 1U, 0U) == TB376FC_SD_HOTPLUG_WAIT_INDEFINITE,
        "worker parks indefinitely (0 Hz) once S2Idle-suspended");
    CHK(tb376fc_sd_hotplug_worker_wait_ms(1U, 1U, 1U) == TB376FC_SD_HOTPLUG_WAIT_INDEFINITE,
        "worker parks indefinitely (0 Hz) once S2Idle-suspended + screen-off");
    CHK(tb376fc_sd_hotplug_worker_wait_ms(0U, 1U, 0U) == 250U, "worker resumes 250ms immediately on wake");

    CHK(tb376fc_sd_is_forbidden_pa(0x0f000000ULL, 4), "forbid TLMM gap start");
    CHK(tb376fc_sd_is_forbidden_pa(0x0f0ffffcULL, 4), "forbid TLMM gap end");
    CHK(!tb376fc_sd_is_forbidden_pa(0x0f127000ULL, 4), "allow GPIO 39");
    CHK(tb376fc_sd_is_forbidden_pa(0x0c500000ULL, 4), "forbid SPMI write");
    CHK(tb376fc_sd_is_forbidden_pa(0x80000000ULL, 4), "forbid TZ0");
    CHK(tb376fc_sd_is_forbidden_pa(0xfc800000ULL, 4), "forbid rdump");
    CHK(tb376fc_sd_is_forbidden_pa(0x9f4110000ULL, 4), "forbid high tail");
    CHK(tb376fc_sd_is_allowed_ro_pa(TB376FC_SD_GPIO39_IO_PA, 4), "allow RO GPIO39");
    CHK(tb376fc_sd_is_allowed_ro_pa(TB376FC_SD_GCC_AHB_CBCR_PA, 4), "allow RO GCC");
    CHK(tb376fc_sd_is_allowed_ro_pa(TB376FC_SD_SDHC2_BASE, 4), "allow RO SDHC2");
    CHK(!tb376fc_sd_is_allowed_ro_pa(TB376FC_SD_RPMH_RSC_BASE, 4), "forbid RO RPMh");

    CHK(tb376fc_sd_is_allowed_gpio(39) && tb376fc_sd_is_allowed_gpio(62) && tb376fc_sd_is_allowed_gpio(120), "allowed gpios");
    CHK(!tb376fc_sd_is_allowed_gpio(14) && !tb376fc_sd_is_allowed_gpio(189), "forbid touch/panel gpios");

    CHK(tb376fc_sd_rpmh_validate_write(TB376FC_SD_VRM_ADDR_LDOB13, 3200) == TB376FC_SD_OK, "allow ldob13 3.2V");
    CHK(tb376fc_sd_rpmh_validate_write(TB376FC_SD_VRM_ADDR_LDOB23, 1800) == TB376FC_SD_OK, "allow ldob23 1.8V");
    CHK(tb376fc_sd_rpmh_validate_write(TB376FC_SD_VRM_ADDR_LDOB13, 1800) != TB376FC_SD_OK, "reject ldob13 1.8V");
    CHK(tb376fc_sd_rpmh_validate_write(TB376FC_SD_VRM_FORBID_LDOB2 + 4, 0) != TB376FC_SD_OK, "forbid ldob2");
    CHK(tb376fc_sd_rpmh_validate_write(TB376FC_SD_VRM_FORBID_LDOB4 + 4, 0) != TB376FC_SD_OK, "forbid ldob4");
    CHK(tb376fc_sd_rpmh_validate_write(TB376FC_SD_ARC_FORBID_MXC, 1) != TB376FC_SD_OK, "forbid mxc");
    CHK(tb376fc_sd_decode_cd_gpio(1) == 1 && tb376fc_sd_decode_cd_gpio(0) == 0, "CD active-high");

    Tb376fcSdRcgParams p;
    CHK(tb376fc_sd_rcg_lookup(TB376FC_SD_CLK_400KHZ, &p) == TB376FC_SD_OK && p.src_cfg == 0 && p.m == 1 && p.n == 4, "rcg 400kHz");
    CHK(tb376fc_sd_rcg_lookup(TB376FC_SD_CLK_50MHZ, &p) == TB376FC_SD_OK && p.src_cfg == 6 && p.hid_div == 11, "rcg 50MHz");
    CHK(tb376fc_sd_rcg_lookup(TB376FC_SD_CLK_202MHZ, &p) == TB376FC_SD_OK && p.src_cfg == 2 && p.hid_div == 7, "rcg 202MHz");
}

void testRoProbeClockGated() {
    MockSdHw hw;
    Tb376fcSdHwOps ops{&hw, mockRd, nullptr, mockBarrier, mockUdelay, mockMsleep, mockNow, nullptr, nullptr, nullptr, 0U};
    Tb376fcSdRoProbeResult ro;
    CHK(tb376fc_sd_run_ro_probe(&ops, &ro) == TB376FC_SD_OK, "RO gated rc=0");
    CHK(ro.card_present == 0 && ro.ahb_clk_on == 0 && ro.sdhc_probed == 0, "RO gated skips SDHC2");
    CHK(hw.sdhcReadCount == 0 && hw.writeCount == 0, "0 SDHC2 reads & 0 writes when AHB OFF");

    hw.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
    hw.regs[TB376FC_SD_GCC_AHB_CBCR_PA] = TB376FC_SD_GCC_CBCR_CLK_ENABLE;
    CHK(tb376fc_sd_run_ro_probe(&ops, &ro) == TB376FC_SD_OK, "RO ungated rc=0");
    CHK(ro.card_present == 1 && ro.ahb_clk_on == 1 && ro.sdhc_probed == 1, "RO ungated probes SDHC2");
    CHK(ro.sdhci_host_ver == 0x00020000U && ro.msm_mci_ver == 0x1000004dU, "RO SDHC2 IDs");
    CHK(hw.writeCount == 0, "RO still 0 writes");
}

void testSiliconAuditInitAndPowerDown() {
    MockSdHw hw;
    hw.setupMockCardBlocks();
    /* Pre-populate upper TLMM bits [31:10] to verify configSdc2Pins uses RMW */
    hw.regs[TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_CLK)]   = 0x00000400U;
    hw.regs[TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_CMD)]   = 0x00000800U;
    hw.regs[TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_DATA0)] = 0x00000c00U;
    Tb376fcSdHwOps ops{&hw, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow, nullptr, nullptr, nullptr, 0U};
    Tb376fcSdActiveResult act;

    /* No card inserted -> fail-closed with ZERO writes */
    CHK(tb376fc_sd_run_active_init(&ops, &act) == TB376FC_SD_ERR_NO_CARD, "active no card fail-closed");
    CHK(hw.writeCount == 0 && act.rails_enabled == 0 && act.fail.valid == 0, "active no card 0 writes");

    /* Card inserted -> SM8735P RSC v3.0 + SDHCI-MSM v5 vendor init + 4-bit + MBR + GPT */
    hw.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
    CHK(tb376fc_sd_run_active_init(&ops, &act) == TB376FC_SD_OK, "active card init rc=0");
    CHK(hw.rpmhBatches == 2U && hw.rpmhWrites == 6U,
        "RSC v3.0 sent 2 atomic TCS batches (6 VRM commands: ldob13+ldob23 volt/mode/en)");
    CHK(hw.rpmhLog.size() == 6U, "rpmhLog has 6 entries");
    CHK(hw.rpmhLog[0].first == TB376FC_SD_VRM_ADDR_LDOB13 && hw.rpmhLog[0].second == 3200U, "ldob13 3200mV");
    CHK(hw.rpmhLog[1].first == TB376FC_SD_VRM_ADDR_LDOB13 + TB376FC_SD_VRM_REG_MODE &&
        hw.rpmhLog[1].second == TB376FC_SD_VRM_MODE_HPM, "ldob13 HPM");
    CHK(hw.rpmhLog[2].first == TB376FC_SD_VRM_ADDR_LDOB13 + TB376FC_SD_VRM_REG_ENABLE &&
        hw.rpmhLog[2].second == 1U, "ldob13 EN=1");
    CHK(hw.rpmhLog[3].first == TB376FC_SD_VRM_ADDR_LDOB23 && hw.rpmhLog[3].second == 3200U, "ldob23 3200mV");
    CHK(hw.rpmhMinPrePollDelayUs >= 20U, "RPMh waits >=20us after TRIGGER before first status poll");
    CHK(hw.totalMsleepMs >= 100U, "rail power-on settles >=100ms per sdhci_msm_handle_pwr_irq");

    /* Verify GCC APPS_CBCR bit 14 cleared (NORETAIN_MEM), RCG ROOT_EN latch, M/N/D, & HW_CLK_CTRL */
    CHK((hw.regs[TB376FC_SD_GCC_APPS_CBCR_PA] & TB376FC_SD_GCC_CBCR_MEM_CORE_RETAIN) == 0U,
        "GCC_SDCC2_APPS_CBCR cleared bit 14 MEM_CORE_RETAIN");
    CHK((hw.regs[TB376FC_SD_GCC_APPS_CFG_RCGR_PA] & TB376FC_SD_GCC_RCG_CFG_HW_CLK_CTRL) != 0U,
        "GCC_SDCC2_APPS_CFG_RCGR set bit 20 HW_CLK_CTRL");
    CHK(hw.rcgUpdateCount == 3U && hw.rcgUpdatesWithRootEn == 3U,
        "setAppsRcg asserted ROOT_EN during UPDATE for 400kHz, 25MHz, and 50MHz HS");
    CHK((hw.regs[TB376FC_SD_GCC_APPS_CMD_RCGR_PA] & TB376FC_SD_GCC_RCG_CMD_ROOT_EN) == 0U,
        "setAppsRcg cleared ROOT_EN after UPDATE so HW_CLK_CTRL resumes");
    CHK(hw.rcgFirstCfg == 0x00102017U && hw.rcgFirstM == 0x01U &&
            hw.rcgFirstN == 0xfcU && hw.rcgFirstD == 0xfbU,
        "400kHz RCG programmed exact dual-edge M=0x01 N=0xfc D=0xfb CFG=0x00102017");
    CHK(hw.rcgLastCfg == 0x0010060bU && hw.rcgLastM == 0U &&
            hw.rcgLastN == 0U && hw.rcgLastD == 0U,
        "50MHz HS RCG cleared M/N/D bypass & programmed GPLL0_EVEN/6 CFG=0x0010060b");
    CHK(act.card.clock_hz == 50000000U && act.card.high_speed == 1U && act.card.hs_fallback == 0U,
        "HS-capable card upgraded to verified 50MHz High-Speed");
    CHK((hw.regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE] &
         (TB376FC_SDHCI_CTRL_4BITBUS | TB376FC_SDHCI_CTRL_HISPD)) ==
            (TB376FC_SDHCI_CTRL_4BITBUS | TB376FC_SDHCI_CTRL_HISPD),
        "SDHCI_HOST_CONTROL set 4BITBUS | HISPD for 50MHz High-Speed");

    /* Verify CORE_VENDOR_SPEC_CAP0 (0x21c) programmed with CAN_VDD_300 | CAN_VDD_180 */
    const uint32_t cap0 = hw.regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC_CAP0];
    CHK((cap0 & (TB376FC_SDHCI_CAP_VDD_300 | TB376FC_SDHCI_CAP_VDD_180)) ==
            (TB376FC_SDHCI_CAP_VDD_300 | TB376FC_SDHCI_CAP_VDD_180),
        "VENDOR_SPEC_CAP0 sets CAN_VDD_300 | CAN_VDD_180");

    /* Verified sdhci-msm.ko + SdccDxe.efi: level-shifted SM8735P keeps VSPEC=0x0a9c (NO 0x8000!) */
    const uint32_t vspec = hw.regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC];
    CHK(vspec == TB376FC_SDHCI_MSM_VSPEC_POR_VAL, "VSPEC is exact 0x0a9c for level-shifted 3.2V DS");
    CHK((vspec & TB376FC_SDHCI_MSM_VSPEC_HC_MCLK_SEL) == TB376FC_SDHCI_MSM_VSPEC_HC_MCLK_SEL_MCLK, "VSPEC HC_MCLK_SEL=0x200");
    CHK((vspec & TB376FC_SDHCI_MSM_VSPEC_IO_PAD_PWR_SW_EN) == 0U, "VSPEC IO_PAD_PWR_SW_EN=0 on level-shifted 3.2V");
    CHK((vspec & TB376FC_SDHCI_MSM_VSPEC_IO_PAD_PWR_SW) == 0U, "VSPEC IO_PAD_PWR_SW=0 for 3.2V");
    CHK((vspec & TB376FC_SDHCI_MSM_VSPEC_SELECT_IN_MASK) == 0U, "VSPEC SELECT_IN cleared");

    /* Verified sdhci-msm.ko & SdccDxe.efi: CM DLL held in DLL_RST | DLL_PDN for <=100MHz */
    const uint32_t dllCfg = hw.regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_DLL_CONFIG];
    CHK(dllCfg == (0x0007442cU | TB376FC_SDHCI_MSM_DLL_RST | TB376FC_SDHCI_MSM_DLL_PDN),
        "CORE_DLL_CONFIG set DLL_RST | DLL_PDN while preserving HSR bits");

    const uint32_t vspec3 = hw.regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_MSM_VENDOR_SPEC3];
    CHK((vspec3 & (TB376FC_SDHCI_MSM_VSPEC3_DM_REQ_STOP_EN | TB376FC_SDHCI_MSM_VSPEC3_PWRSAVE_DLL)) == 0U,
        "VSPEC3 cleared DM_REQ_STOP_EN & PWRSAVE_DLL");
    CHK(hw.pwrctlClearCount >= 2U, "PWRCTL retry-until-cleared executed");
    CHK(hw.pwrctlCtlLast == (TB376FC_SDHCI_MSM_PWRCTL_BUS_SUCCESS | TB376FC_SDHCI_MSM_PWRCTL_IO_SUCCESS),
        "PWRCTL_CTL acked BUS_SUCCESS|IO_SUCCESS");
    CHK(hw.clkOffZeroSeen >= 1U, "sdhciSetCardClk(false) cleared CLOCK_CONTROL to 0");

    CHK(act.card.is_v2_card == 1 && act.card.is_sdhc_sdxc == 1, "SDHC detected");
    CHK(act.card.rca == 0xaaaaU && act.card.bus_width == 4U, "RCA & 4-bit bus");
    CHK(act.card.cid.mid == 0x03U && std::strcmp(act.card.cid.pnm, "SC64G") == 0, "CID parsed");
    CHK(act.card.csd.capacity_mb == 61440U, "CSD 60GiB parsed");
    CHK(act.card.has_scr == 1 && act.card.scr.sd_version_x10 == 30U, "SCR SD 3.0 parsed");
    CHK(act.lba0_read_ok == 1 && act.mbr.valid == 1 && act.mbr.is_protective_gpt == 1, "MBR GPT protective");
    CHK(act.gpt_read_ok == 1 && act.gpt.valid == 1 && act.gpt.num_part_entries == 128U, "GPT header CRC PASS");

    /* Verify power_down matches sdc2_off pulls, preserves upper bits [31:10], & sets EGPIO_ENABLE if EGPIO_PRESENT */
    CHK(tb376fc_sd_power_down(&ops) == TB376FC_SD_OK, "power down PASS");
    CHK(hw.regs[TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_CLK)] == (0x00000400U | TB376FC_SD_TLMM_PULL_NONE),
        "sdc2_off CLK bias-disable + upper bits preserved (EGPIO_PRESENT=0)");
    CHK(hw.regs[TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_CMD)] ==
            (0x00000800U | TB376FC_SD_TLMM_EGPIO_ENABLE | TB376FC_SD_TLMM_PULL_UP),
        "sdc2_off CMD bias-pull-up + EGPIO_ENABLE set when EGPIO_PRESENT=1");
    CHK(hw.regs[TB376FC_SD_GPIO_PAGE_PA(TB376FC_SD_GPIO_DATA0)] ==
            (0x00000c00U | TB376FC_SD_TLMM_EGPIO_ENABLE | TB376FC_SD_TLMM_PULL_UP),
        "sdc2_off DATA0 bias-pull-up + upper bits + EGPIO_ENABLE");

    /* Verify RSC v2.7 fallback also works */
    MockSdHw hw27;
    hw27.rscId = 0x00020007U;
    hw27.resetRegs();
    hw27.setupMockCardBlocks();
    hw27.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
    Tb376fcSdHwOps ops27{&hw27, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow, nullptr, nullptr, nullptr, 0U};
    CHK(tb376fc_sd_run_active_init(&ops27, &act) == TB376FC_SD_OK && hw27.rpmhWrites == 6U && hw27.rpmhBatches == 2U,
        "RSC v2.7 fallback batched PASS");
}

void testCmd18Cmd24Cmd25AndRoGuards() {
    MockSdHw hw;
    hw.setupMockCardBlocks();
    hw.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
    Tb376fcSdHwOps ops{&hw, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow, mockWr16, mockWr8, nullptr, 0U};

    /* 1. Init in RO mode (mode 2 / -ro=1) -> verify CMD18 works and writes are REJECTED with 0 writes */
    Tb376fcSdBlockDev bdev;
    tb376fc_sd_zero_volatile(&bdev, sizeof(bdev));
    CHK(tb376fc_sd_reinit_card(&ops, true, &bdev, nullptr) == TB376FC_SD_OK, "reinit RO card PASS");
    CHK(bdev.initialized == 1U && bdev.read_only == 1U && bdev.rails_on == 1U, "bdev RO flags");

    uint8_t multiRd[4 * 512];
    std::memset(multiRd, 0, sizeof(multiRd));
    CHK(tb376fc_sd_read_blocks(&bdev, 2ULL, 4U, multiRd, sizeof(multiRd)) == TB376FC_SD_OK, "CMD18 4-block read PASS");
    CHK(hw.cmd18Count == 1U && hw.cmd12Count == 1U && hw.cmd12AbortSeen == 1U, "CMD18 + CMD12(ABORT) issued");
    CHK(std::memcmp(multiRd, hw.cardBlocks[2], 4 * 512) == 0, "CMD18 data matches 4 sectors bit-for-bit");

    const uint32_t wrBeforeRo = hw.writeCount;
    uint8_t wrSingle[512];
    std::memset(wrSingle, 0xa5, sizeof(wrSingle));
    CHK(tb376fc_sd_write_blocks(&bdev, 2ULL, 1U, wrSingle, sizeof(wrSingle)) == TB376FC_SD_ERR_READ_ONLY,
        "RO guard rejects CMD24");
    CHK(tb376fc_sd_write_blocks(&bdev, 4ULL, 4U, multiRd, sizeof(multiRd)) == TB376FC_SD_ERR_READ_ONLY,
        "RO guard rejects CMD25");
    CHK(hw.writeCount == wrBeforeRo && hw.cmd24Count == 0U && hw.cmd25Count == 0U, "RO guard issued 0 MMIO writes");

    /* 2. Reinit in RW mode (mode 3, -ro=0) -> test CMD24 + CMD25 + DAT0 busy + CMD13 + bounds */
    CHK(tb376fc_sd_reinit_card(&ops, false, &bdev, nullptr) == TB376FC_SD_OK, "reinit RW card PASS");
    CHK(bdev.initialized == 1U && bdev.read_only == 0U, "bdev RW flags");

    /* Bounds & CSD write-protect guards */
    const uint32_t wrBeforeBounds = hw.writeCount;
    CHK(tb376fc_sd_write_blocks(&bdev, 0ULL, 0U, wrSingle, 512) == TB376FC_SD_ERR_ARG, "reject count=0");
    CHK(tb376fc_sd_write_blocks(&bdev, 0ULL, 129U, wrSingle, 129 * 512) == TB376FC_SD_ERR_ARG, "reject count>128");
    CHK(tb376fc_sd_write_blocks(&bdev, 0ULL, 1U, wrSingle, 511) == TB376FC_SD_ERR_RANGE, "reject short buf");
    CHK(tb376fc_sd_write_blocks(&bdev, bdev.card.csd.sector_count, 1U, wrSingle, 512) == TB376FC_SD_ERR_RANGE,
        "reject OOB lba");
    CHK(hw.writeCount == wrBeforeBounds, "bounds rejections issued 0 MMIO writes");

    bdev.card.csd.tmp_write_protect = 1U;
    CHK(tb376fc_sd_write_blocks(&bdev, 2ULL, 1U, wrSingle, 512) == TB376FC_SD_ERR_READ_ONLY, "CSD tmp WP guard");
    bdev.card.csd.tmp_write_protect = 0U;

    /* CMD24 single-block write with simulated DAT0 busy (3 polls) + CMD13 PRG busy (2 polls) */
    for (uint32_t i = 0U; i < 512U; ++i) wrSingle[i] = static_cast<uint8_t>((i ^ 0x5aU) & 0xffU);
    hw.dat0BusyPolls = 3U;
    hw.cmd13BusyPolls = 2U;
    const uint32_t cmd13Before = hw.cmd13Count;
    CHK(tb376fc_sd_write_blocks(&bdev, 3ULL, 1U, wrSingle, sizeof(wrSingle)) == TB376FC_SD_OK, "CMD24 write PASS");
    CHK(hw.cmd24Count == 1U && hw.dat0BusyPolls == 0U && hw.cmd13BusyPolls == 0U, "CMD24 waited DAT0 + CMD13");
    CHK((hw.cmd13Count - cmd13Before) == 3U, "CMD13 polled 2x busy + 1x TRAN ready");
    uint8_t rdBack[512];
    CHK(tb376fc_sd_read_blocks(&bdev, 3ULL, 1U, rdBack, sizeof(rdBack)) == TB376FC_SD_OK, "CMD17 readback PASS");
    CHK(std::memcmp(rdBack, wrSingle, 512) == 0, "CMD24 write verified bit-for-bit");

    /* CMD25 multi-block write (4 sectors LBA 6..9) + CMD12 + DAT0 busy + CMD13 + CMD18 verify */
    uint8_t wrMulti[4 * 512];
    for (uint32_t i = 0U; i < sizeof(wrMulti); ++i) wrMulti[i] = static_cast<uint8_t>((i * 7U + 0x11U) & 0xffU);
    hw.dat0BusyPolls = 4U;
    hw.cmd13BusyPolls = 1U;
    const uint32_t cmd12Before = hw.cmd12Count;
    CHK(tb376fc_sd_write_blocks(&bdev, 6ULL, 4U, wrMulti, sizeof(wrMulti)) == TB376FC_SD_OK, "CMD25 4-block write PASS");
    CHK(hw.cmd25Count == 1U && (hw.cmd12Count - cmd12Before) == 1U && hw.dat0BusyPolls == 0U && hw.cmd13BusyPolls == 0U,
        "CMD25 + CMD12 + DAT0 + CMD13 PASS");
    std::memset(multiRd, 0, sizeof(multiRd));
    CHK(tb376fc_sd_read_blocks(&bdev, 6ULL, 4U, multiRd, sizeof(multiRd)) == TB376FC_SD_OK, "CMD18 readback PASS");
    CHK(std::memcmp(multiRd, wrMulti, sizeof(wrMulti)) == 0, "CMD25 4-sector write verified bit-for-bit");

    /* 3. Multi-block PIO level-triggered PSTATE_BUF_{RD,WR}_EN fallback (prefetched FIFO without INT re-fire) */
    hw.pioLevelOnlyMulti = true;
    for (uint32_t i = 0U; i < sizeof(wrMulti); ++i) wrMulti[i] = static_cast<uint8_t>((i * 11U + 0x33U) & 0xffU);
    CHK(tb376fc_sd_write_blocks(&bdev, 10ULL, 4U, wrMulti, sizeof(wrMulti)) == TB376FC_SD_OK,
        "CMD25 level-only PSTATE_BUF_WR_EN 4-block write PASS");
    std::memset(multiRd, 0, sizeof(multiRd));
    CHK(tb376fc_sd_read_blocks(&bdev, 10ULL, 4U, multiRd, sizeof(multiRd)) == TB376FC_SD_OK,
        "CMD18 level-only PSTATE_BUF_RD_EN 4-block read PASS");
    CHK(std::memcmp(multiRd, wrMulti, sizeof(wrMulti)) == 0,
        "CMD18/CMD25 level-only PSTATE_BUF_{RD,WR}_EN verified bit-for-bit");
    hw.pioLevelOnlyMulti = false;
}

void testHotplugAndS2IdlePersistence() {
    /* 1. Debounced GPIO 39 hotplug state machine */
    Tb376fcSdHotplugState hp;
    tb376fc_sd_hotplug_init(&hp, 0U);
    CHK(tb376fc_sd_hotplug_step(&hp, 0U) == TB376FC_SD_HP_NONE, "idle absent");
    /* Single-tick bounce glitch ignored */
    CHK(tb376fc_sd_hotplug_step(&hp, 1U) == TB376FC_SD_HP_NONE, "bounce 1st tick ignored");
    CHK(tb376fc_sd_hotplug_step(&hp, 0U) == TB376FC_SD_HP_NONE, "bounce cleared");
    /* Real insert: 2 consecutive ticks */
    CHK(tb376fc_sd_hotplug_step(&hp, 1U) == TB376FC_SD_HP_NONE, "insert tick 1");
    CHK(tb376fc_sd_hotplug_step(&hp, 1U) == TB376FC_SD_HP_INSERTED, "insert tick 2 triggers INSERT");
    /* Software eject suppresses until physical removal + re-insert */
    tb376fc_sd_hotplug_mark_ejected(&hp);
    CHK(tb376fc_sd_hotplug_step(&hp, 1U) == TB376FC_SD_HP_NONE, "soft-eject stays quiet");
    CHK(tb376fc_sd_hotplug_step(&hp, 0U) == TB376FC_SD_HP_NONE, "remove tick 1");
    CHK(tb376fc_sd_hotplug_step(&hp, 0U) == TB376FC_SD_HP_REMOVED, "remove tick 2 triggers REMOVED");
    CHK(tb376fc_sd_hotplug_step(&hp, 1U) == TB376FC_SD_HP_NONE, "reinsert tick 1");
    CHK(tb376fc_sd_hotplug_step(&hp, 1U) == TB376FC_SD_HP_INSERTED, "reinsert tick 2 triggers INSERT");

    /* 2. S2Idle sleep/wake persistence: Case A = same card persists without dropping mount */
    MockSdHw hw;
    hw.setupMockCardBlocks();
    hw.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
    Tb376fcSdHwOps ops{&hw, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow, mockWr16, mockWr8, nullptr, 0U};
    Tb376fcSdBlockDev bdev;
    tb376fc_sd_zero_volatile(&bdev, sizeof(bdev));
    CHK(tb376fc_sd_reinit_card(&ops, false, &bdev, nullptr) == TB376FC_SD_OK, "pre-sleep init PASS");

    CHK(tb376fc_sd_suspend_dev(&bdev) == TB376FC_SD_OK, "S2Idle suspend PASS");
    CHK(bdev.suspended == 1U && bdev.rails_on == 0U && bdev.initialized == 1U, "suspend powers rails down, keeps mount");
    uint8_t sec[512] = {};
    CHK(tb376fc_sd_read_blocks(&bdev, 0ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_ERR_SUSPENDED, "read blocked while asleep");
    CHK(tb376fc_sd_write_blocks(&bdev, 0ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_ERR_SUSPENDED, "write blocked while asleep");

    Tb376fcSdWakeAction wakeAct = TB376FC_SD_WAKE_NOOP;
    CHK(tb376fc_sd_resume_dev(&bdev, false, &wakeAct, nullptr) == TB376FC_SD_OK, "S2Idle wake PASS");
    CHK(wakeAct == TB376FC_SD_WAKE_PERSISTED, "same card -> WAKE_PERSISTED (mount preserved!)");
    CHK(bdev.suspended == 0U && bdev.rails_on == 1U && bdev.initialized == 1U, "post-wake online");
    CHK(tb376fc_sd_read_blocks(&bdev, 0ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_OK, "post-wake read works");

    /* 3. S2Idle Case B = card swapped while asleep -> WAKE_CARD_SWAPPED */
    CHK(tb376fc_sd_suspend_dev(&bdev) == TB376FC_SD_OK, "suspend before swap PASS");
    hw.cidPsn = 0x99887766U;
    CHK(tb376fc_sd_resume_dev(&bdev, false, &wakeAct, nullptr) == TB376FC_SD_OK, "wake after swap PASS");
    CHK(wakeAct == TB376FC_SD_WAKE_CARD_SWAPPED && bdev.card.cid.psn == 0x99887766U, "different CID -> WAKE_CARD_SWAPPED");

    /* 4. S2Idle Case C = card removed while asleep -> WAKE_EJECTED with 0 writes */
    CHK(tb376fc_sd_suspend_dev(&bdev) == TB376FC_SD_OK, "suspend before remove PASS");
    hw.regs[TB376FC_SD_GPIO39_IO_PA] = 0U;
    const uint32_t wrBeforeWake = hw.writeCount;
    CHK(tb376fc_sd_resume_dev(&bdev, false, &wakeAct, nullptr) == TB376FC_SD_ERR_NO_CARD, "wake absent returns NO_CARD");
    CHK(wakeAct == TB376FC_SD_WAKE_EJECTED && bdev.initialized == 0U && hw.writeCount == wrBeforeWake,
        "removed during sleep -> WAKE_EJECTED + 0 writes");

    /* 5. S2Idle Case D = sleep/wake with NO card inserted -> OK + WAKE_NOOP + 0 MMIO writes */
    const uint32_t wrIdleBefore = hw.writeCount;
    CHK(tb376fc_sd_suspend_dev(&bdev) == TB376FC_SD_OK, "no-card S2Idle suspend PASS");
    CHK(tb376fc_sd_resume_dev(&bdev, false, &wakeAct, nullptr) == TB376FC_SD_OK, "no-card S2Idle wake PASS");
    CHK(wakeAct == TB376FC_SD_WAKE_NOOP && bdev.suspended == 0U && hw.writeCount == wrIdleBefore,
        "no-card S2Idle -> WAKE_NOOP + 0 writes");

    /* 5b. S2Idle Case E = 5x consecutive sleep/wake cycles in strict RO mode (tb376fc-sdcard=2):
     * verifies LDOB23/LDOB13 & GCC clocks cut on every sleep, WAKE_PERSISTED + 50 MHz 4-bit HS
     * + ro=1 write firewall (0 MMIO writes) + bit-exact LBA reads on every wake! */
    {
        MockSdHw hwRo;
        hwRo.setupMockCardBlocks();
        hwRo.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
        Tb376fcSdHwOps opsRo{&hwRo, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow,
                             mockWr16, mockWr8, mockReadFifo32, 0U};
        Tb376fcSdBlockDev bdevRo;
        tb376fc_sd_zero_volatile(&bdevRo, sizeof(bdevRo));
        CHK(tb376fc_sd_reinit_card(&opsRo, true /*ro=1*/, &bdevRo, nullptr) == TB376FC_SD_OK,
            "5x S2Idle RO initial bringup PASS");
        for (uint32_t cyc = 0U; cyc < 5U; ++cyc) {
            CHK(tb376fc_sd_suspend_dev(&bdevRo) == TB376FC_SD_OK, "5x S2Idle RO suspend PASS");
            CHK(bdevRo.suspended == 1U && bdevRo.rails_on == 0U && bdevRo.initialized == 1U &&
                (hwRo.regs[TB376FC_SD_GCC_APPS_CBCR_PA] & TB376FC_SD_GCC_CBCR_CLK_OFF) != 0U &&
                (hwRo.regs[TB376FC_SD_GCC_AHB_CBCR_PA] & TB376FC_SD_GCC_CBCR_CLK_OFF) != 0U,
                "5x S2Idle RO sleep cut SDCC2 clocks & rails");
            const uint32_t wrRoSleep = hwRo.writeCount;
            CHK(tb376fc_sd_write_blocks(&bdevRo, 0ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_ERR_READ_ONLY &&
                hwRo.writeCount == wrRoSleep,
                "5x S2Idle RO rejects write while asleep with 0 MMIO writes");
            Tb376fcSdWakeAction roAct = TB376FC_SD_WAKE_NOOP;
            CHK(tb376fc_sd_resume_dev(&bdevRo, true /*ro=1*/, &roAct, nullptr) == TB376FC_SD_OK,
                "5x S2Idle RO wake PASS");
            CHK(roAct == TB376FC_SD_WAKE_PERSISTED && bdevRo.suspended == 0U && bdevRo.rails_on == 1U &&
                bdevRo.read_only == 1U && bdevRo.card.bus_width == 4U && bdevRo.card.clock_hz == 50000000U,
                "5x S2Idle RO wake preserved mount + 50MHz 4-bit HS + ro=1");
            const uint32_t wrRoWake = hwRo.writeCount;
            CHK(tb376fc_sd_write_blocks(&bdevRo, 1ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_ERR_READ_ONLY &&
                hwRo.writeCount == wrRoWake,
                "5x S2Idle RO rejects post-wake write with 0 MMIO writes");
            uint8_t rdBuf[4 * 512] = {};
            CHK(tb376fc_sd_read_blocks(&bdevRo, 2ULL + cyc, 4U, rdBuf, sizeof(rdBuf)) == TB376FC_SD_OK &&
                std::memcmp(rdBuf, hwRo.cardBlocks[2U + cyc], sizeof(rdBuf)) == 0,
                "5x S2Idle RO post-wake 4-sector read bit-exact");
        }
    }

    /* 6. GPT entry parser regression check */
    uint8_t gptEnt[128] = {};
    gptEnt[0] = 0xeb; gptEnt[32] = 34; gptEnt[40] = 0xe7; gptEnt[41] = 0x03;
    gptEnt[56] = 'S'; gptEnt[58] = 'D'; gptEnt[60] = '0';
    Tb376fcSdGptEntry ge;
    CHK(tb376fc_sd_parse_gpt_entry(gptEnt, &ge) == TB376FC_SD_OK && ge.valid == 1 &&
        std::strcmp(ge.name_ascii, "SD0") == 0 && ge.first_lba == 34 && ge.last_lba == 999, "GPT entry parsed");
}

void testSiliconBugfixesAndFailTelemetry() {
    /* 1. RPMh stale-IDLE + in-flight CMD_STATUS (0x100 -> 0x10100) + native 8/16-bit + RESET_ALL PWRCTL ack */
    MockSdHw hw;
    hw.setupMockCardBlocks();
    hw.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
    hw.rpmhStaleIdleReads = 2U; /* Simulate stale TCS_STATUS=1 while CMD_STATUS is ISSUED && !COMPL */
    hw.rpmhInFlightPolls = 3U;  /* Then 3 busy polls before COMPL (0x10100) + TCS_STATUS=1 */
    hw.stallResetAllUntilPwrctlAck = true; /* Simulate SdccDxe.efi:8e0c RESET_ALL stalling on PWRCTL_BUS_OFF */
    Tb376fcSdHwOps ops{&hw, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow, mockWr16, mockWr8, nullptr, 0U};
    Tb376fcSdActiveResult act;
    CHK(tb376fc_sd_run_active_init(&ops, &act) == TB376FC_SD_OK, "native 8/16-bit + RPMh stale-IDLE + RESET_ALL ack init PASS");
    CHK(hw.rpmhCurStaleIdle == 0U && hw.rpmhCurInFlight == 0U,
        "RPMh waited through stale TCS_STATUS=1 & ISSUED&&!COMPL until COMPL latched");
    CHK(hw.rpmhMinPrePollDelayUs >= 20U, "RPMh enforced >=20us post-trigger delay");
    CHK(hw.resetAllPwrctlAckCount == 1U && !hw.resetAllStalled,
        "sdhciResetAll polled & acked PWRCTL_BUS_OFF to unblock RESET_ALL");
    const uint64_t tcs0 = TB376FC_SD_RPMH_RSC_BASE + TB376FC_SD_RPMH_TCS_OFFSET;
    CHK(hw.regs[tcs0 + TB376FC_SD_RPMH_V3_CTRL_OFF] == 0U &&
        hw.regs[tcs0 + TB376FC_SD_RPMH_V3_CMD_EN_OFF] == 0U &&
        hw.regs[tcs0 + TB376FC_SD_RPMH_V3_WAIT_OFF] == 0U,
        "RPMh tcs_tx_done cleared CTRL/CMD_EN/WAIT cleanly");
    CHK(hw.wr16Count > 0U && hw.wr8Count > 0U, "native 16-bit & 8-bit SDHCI MMIO hooks invoked");
    CHK(hw.nonDataXferModeWr16Count == 0U && hw.dataXferModeWr16Count > 0U,
        "16-bit sdhciSendCmd skips TRANSFER_MODE (0x0C) on non-data cmds and writes it on data cmds");
    CHK(hw.minCmd55ToAcmd41DelayUs != UINT32_MAX && hw.minCmd55ToAcmd41DelayUs >= 25U,
        "SD Spec 4.12.1 Nrc >= 25us settle enforced between CMD55 and ACMD41 at 400kHz");
    /* sdhciSetPower3v writes volt then volt|PWR_ON (2 byte writes); 4-bit HOST_CONTROL byte write adds 0! */
    CHK(hw.pwrCtlWriteCount == 2U,
        "sdhciSetPower3v wrote volt->volt|PWR_ON (2x) and 4-bit HOST_CONTROL did NOT rewrite POWER_CONTROL");
    CHK(act.card.bus_width == 4U && act.lba0_read_ok == 1U && act.gpt_read_ok == 1U,
        "native 8/16-bit init reached 4-bit + MBR + GPT");

    /* 2. Live failure telemetry capture BEFORE power_down on CMD8+CMD55 timeout (rc=-12) */
    MockSdHw hwFail;
    hwFail.setupMockCardBlocks();
    hwFail.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
    hwFail.injectTimeoutCmd = -2; /* Both CMD8 and CMD55 time out */
    Tb376fcSdHwOps opsFail{&hwFail, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow, mockWr16, mockWr8, nullptr, 0U};
    Tb376fcSdActiveResult actFail;
    CHK(tb376fc_sd_run_active_init(&opsFail, &actFail) == TB376FC_SD_ERR_CMD_TIMEOUT,
        "injected CMD8+CMD55 timeout returns rc=-12");
    CHK(actFail.stage == TB376FC_SD_STAGE_ACMD41_READY, "fail stage recorded as ACMD41_READY");
    CHK(actFail.fail.valid == 1U && actFail.fail.cmd == 55 &&
            actFail.fail.cmd8_rc == TB376FC_SD_ERR_CMD_TIMEOUT,
        "fail telemetry captured cmd=55 AND cmd8_rc=-12");
    CHK(actFail.fail.ist == (TB376FC_SDHCI_INT_ERROR | TB376FC_SDHCI_INT_CMD_TIMEOUT),
        "fail telemetry preserved latched INT_STATUS before clear/power-down");
    CHK(actFail.fail.pstate == 0x01ff0000U, "fail telemetry captured live PRESENT_STATE");
    CHK((actFail.fail.clk & (TB376FC_SDHCI_CLK_INT_EN | TB376FC_SDHCI_CLK_CARD_EN)) ==
            (TB376FC_SDHCI_CLK_INT_EN | TB376FC_SDHCI_CLK_CARD_EN),
        "fail telemetry captured active CLOCK_CONTROL before power-down");
    CHK(((actFail.fail.pwr >> 8U) & TB376FC_SDHCI_PWR_ON) != 0U,
        "fail telemetry captured active POWER_CONTROL before power-down");
    CHK(actFail.fail.vspec == TB376FC_SDHCI_MSM_VSPEC_POR_VAL,
        "fail telemetry captured VENDOR_SPEC=0x0a9c before power-down");
    CHK(actFail.fail.dll_cfg == (0x0007442cU | TB376FC_SDHCI_MSM_DLL_RST | TB376FC_SDHCI_MSM_DLL_PDN),
        "fail telemetry captured CORE_DLL_CONFIG with DLL_RST|DLL_PDN");
    CHK((actFail.fail.gcc_apps & TB376FC_SD_GCC_CBCR_CLK_ENABLE) != 0U &&
        (actFail.fail.gcc_apps & TB376FC_SD_GCC_CBCR_MEM_CORE_RETAIN) == 0U,
        "fail telemetry captured live GCC_SDCC2_APPS_CBCR before power-down");
    CHK(actFail.fail.gcc_cfg_rcgr == 0x00102017U && actFail.fail.gcc_m == 0x01U &&
            actFail.fail.gcc_n == 0xfcU && actFail.fail.gcc_d == 0xfbU,
        "fail telemetry captured 400kHz RCG CFG/M/N/D registers");
    CHK(((actFail.fail.tlmm_clk >> 2U) & 0xfU) == TB376FC_SD_TLMM_FUNC_SDC2 &&
            ((actFail.fail.tlmm_cmd >> 2U) & 0xfU) == TB376FC_SD_TLMM_FUNC_SDC2,
        "fail telemetry captured active TLMM CLK & CMD mux=1");
    CHK(actFail.fail.rpmh_rc == TB376FC_SD_OK && actFail.fail.rpmh_tcs == 0U &&
            actFail.fail.rpmh_irq_st == 1U &&
            actFail.fail.rpmh_cmd_st == (TB376FC_SD_RPMH_CMD_STAT_ISSUED | TB376FC_SD_RPMH_CMD_STAT_COMPL),
        "fail telemetry captured RPMh tcs=0 irq_st=1 cmd_st=0x10100");
    /* Verify power-down STILL ran after telemetry capture! */
    CHK((hwFail.regs[TB376FC_SD_GCC_APPS_CBCR_PA] & TB376FC_SD_GCC_CBCR_CLK_OFF) != 0U &&
        (hwFail.regs[TB376FC_SD_GCC_AHB_CBCR_PA] & TB376FC_SD_GCC_CBCR_CLK_OFF) != 0U,
        "power_down disabled GCC clocks after capturing failure telemetry");

    /* 3. Verify CMD8 ok + CMD55 timeout records cmd8_rc=0 */
    MockSdHw hwFail55;
    hwFail55.setupMockCardBlocks();
    hwFail55.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
    hwFail55.injectTimeoutCmd = TB376FC_SD_CMD55_APP_CMD;
    Tb376fcSdHwOps opsFail55{&hwFail55, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow, mockWr16, mockWr8, nullptr, 0U};
    Tb376fcSdActiveResult actFail55;
    CHK(tb376fc_sd_run_active_init(&opsFail55, &actFail55) == TB376FC_SD_ERR_CMD_TIMEOUT &&
            actFail55.fail.cmd8_rc == TB376FC_SD_OK && actFail55.fail.cmd == 55,
        "CMD8 ok + CMD55 timeout distinguishes cmd8_rc=0 vs cmd=55");

    /* 4. Cold-boot / hotplug clean 100ms power-cycle retry recovery in tb376fc_sd_reinit_card */
    MockSdHw hwRetry;
    hwRetry.setupMockCardBlocks();
    hwRetry.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
    hwRetry.injectCmd55FailBudget = 3U; /* Exhausts try 1 (1 initial + 2 retries), try 2 succeeds! */
    Tb376fcSdHwOps opsRetry{&hwRetry, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow, mockWr16, mockWr8, nullptr, 0U};
    Tb376fcSdBlockDev bdevRetry;
    tb376fc_sd_zero_volatile(&bdevRetry, sizeof(bdevRetry));
    Tb376fcSdActiveResult actRetry;
    CHK(tb376fc_sd_reinit_card(&opsRetry, true, &bdevRetry, &actRetry) == TB376FC_SD_OK,
        "reinit_card recovers on clean 100ms discharge + retry after transient CMD55 timeout");
    CHK(hwRetry.injectCmd55FailBudget == 0U && hwRetry.totalMsleepMs >= 300U &&
            bdevRetry.initialized == 1U && actRetry.card.bus_width == 4U,
        "retry path discharged 100ms and completed full 4-bit bringup");

    /* 5. Pre-clock RPMh failure telemetry respects clock-gated SDHC2 read guard (0 SDHC2 reads!) */
    MockSdHw hwRpmh;
    hwRpmh.rscId = 0U; /* Force RPMh failure before clocks are enabled */
    hwRpmh.resetRegs();
    hwRpmh.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
    Tb376fcSdHwOps opsRpmh{&hwRpmh, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow, mockWr16, mockWr8, nullptr, 0U};
    Tb376fcSdActiveResult actRpmh;
    CHK(tb376fc_sd_run_active_init(&opsRpmh, &actRpmh) == TB376FC_SD_ERR_RPMH,
        "invalid RSC ID fails at RAILS_ON with ERR_RPMH");
    CHK(actRpmh.stage == TB376FC_SD_STAGE_RAILS_ON && actRpmh.fail.valid == 1U &&
        actRpmh.fail.cmd == -1 && actRpmh.fail.cmd8_rc == TB376FC_SD_CMD8_NOT_RUN &&
        actRpmh.fail.rpmh_rc == TB376FC_SD_ERR_RPMH,
        "RPMh failure telemetry records stage=RAILS_ON cmd=-1 cmd8_rc=NOT_RUN rpmh_rc=-10");
    CHK(hwRpmh.sdhcReadCount == 0U,
        "captureFailDiag performed 0 SDHC2 reads while AHB clock is OFF!");

    /* 6. Transient silent ist==0 ACMD41 timeout recovery (2x CMD55 -> 25us -> ACMD41 retry, NO eject!) */
    {
        MockSdHw hwA41;
        hwA41.setupMockCardBlocks();
        hwA41.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
        hwA41.injectAcmd41SilentBudget = 2U; /* Uses both in-loop retries, recovers without power-cycle */
        Tb376fcSdHwOps opsA41{&hwA41, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow,
                              mockWr16, mockWr8, mockReadFifo32, 0U};
        Tb376fcSdActiveResult actA41;
        CHK(tb376fc_sd_run_active_init(&opsA41, &actA41) == TB376FC_SD_OK,
            "2x transient silent ist==0 ACMD41 timeout recovers in-loop without power-cycle");
        CHK(hwA41.injectAcmd41SilentBudget == 0U && hwA41.acmd41SilentWithoutAppCmd == 0U,
            "ACMD41 retry re-issued CMD55 before every ACMD41 attempt");
        CHK(hwA41.nonDataXferModeWr16Count == 0U && hwA41.dataXferModeWr16Count > 0U,
            "ACMD41 retry path still issued 0 non-data TRANSFER_MODE writes");
        CHK(hwA41.minCmd55ToAcmd41DelayUs != UINT32_MAX && hwA41.minCmd55ToAcmd41DelayUs >= 25U,
            "ACMD41 retry path preserved >=25us Nrc settle gap");
        CHK(actA41.card.bus_width == 4U && actA41.card.clock_hz == 50000000U,
            "ACMD41 retry completed full 50MHz 4-bit HS init");
    }

    /* 7. Exhausted silent ist==0 ACMD41 failure telemetry (ist_en, acmd41_iter, cmd_inh_seen=0 vs 1) */
    for (uint32_t inhMode = 0U; inhMode < 2U; ++inhMode) {
        MockSdHw hwA41Fail;
        hwA41Fail.setupMockCardBlocks();
        hwA41Fail.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
        hwA41Fail.injectAcmd41SilentBudget = 10U;
        hwA41Fail.injectAcmd41SetCmdInhibit = (inhMode != 0U);
        Tb376fcSdHwOps opsA41Fail{&hwA41Fail, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow,
                                  mockWr16, mockWr8, nullptr, 0U};
        Tb376fcSdActiveResult actA41Fail;
        CHK(tb376fc_sd_run_active_init(&opsA41Fail, &actA41Fail) == TB376FC_SD_ERR_CMD_TIMEOUT,
            "persistent silent ist==0 ACMD41 returns ERR_CMD_TIMEOUT (-12)");
        CHK(actA41Fail.stage == TB376FC_SD_STAGE_ACMD41_READY && actA41Fail.fail.cmd == 41 &&
                actA41Fail.fail.cmd8_rc == TB376FC_SD_OK && actA41Fail.fail.ist == 0U,
            "silent ACMD41 failure captures stg=7 cmd=41 c8=0 ist=0");
        CHK(actA41Fail.fail.ist_en == TB376FC_SDHCI_INT_ALL_MASK &&
                actA41Fail.fail.acmd41_iter == 2U &&
                actA41Fail.fail.cmd_inh_seen == inhMode,
            "silent ACMD41 telemetry records ist_en=0x017f003b, acmd41_iter=2, and exact cmd_inh_seen");
        CHK(hwA41Fail.injectAcmd41SilentBudget == 7U,
            "ACMD41 attempted exactly 1 initial + 2 retries (3 total) before failing");
    }

    /* 8. reinit_card full power-cycle recovery after 3x silent ACMD41 timeouts + strict ro=1 preservation */
    {
        MockSdHw hwA41Reinit;
        hwA41Reinit.setupMockCardBlocks();
        hwA41Reinit.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
        hwA41Reinit.injectAcmd41SilentBudget = 3U; /* Exhausts try 1 (1+2 retries); try 2 succeeds */
        Tb376fcSdHwOps opsA41Reinit{&hwA41Reinit, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow,
                                    mockWr16, mockWr8, mockReadFifo32, 0U};
        Tb376fcSdBlockDev bdevA41;
        tb376fc_sd_zero_volatile(&bdevA41, sizeof(bdevA41));
        Tb376fcSdActiveResult actA41Reinit;
        CHK(tb376fc_sd_reinit_card(&opsA41Reinit, true /*ro=1*/, &bdevA41, &actA41Reinit) == TB376FC_SD_OK,
            "reinit_card recovers on Try 2 after Try 1 exhausts 3x silent ACMD41 timeouts");
        CHK(hwA41Reinit.injectAcmd41SilentBudget == 0U && bdevA41.initialized == 1U &&
                bdevA41.read_only == 1U && actA41Reinit.card.clock_hz == 50000000U,
            "reinit_card ACMD41 recovery preserved strict ro=1 and 50MHz HS");
        uint8_t sec[512] = {};
        const uint32_t wrBeforeRo = hwA41Reinit.writeCount;
        CHK(tb376fc_sd_write_blocks(&bdevA41, 0ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_ERR_READ_ONLY &&
                hwA41Reinit.writeCount == wrBeforeRo,
            "ro=1 write firewall intact with 0 MMIO writes after ACMD41 retry recovery");
    }
}

/* ============================================================================
 * Suite 7: Post-Boot 1-Shot Media Re-Announce Policy & Guard Invariants
 * ============================================================================ */
static void testPostBootRemountPolicy() {
    const uint64_t S = 1000000000ULL;
    Tb376fcSdRemountInputs base{};
    base.remount_enabled   = 1U;
    base.already_attempted = 0U;
    base.media_online      = 1U;
    base.sleeping          = 0U;
    base.screen_off        = 0U;
    base.software_ejected  = 0U;
    base.lifs_count        = 1U;
    base.fp_setup_seen     = 1U;
    base.total_reads       = 2091ULL;
    base.first_io_burst_ns = 10ULL * S;
    base.last_io_ns        = 12ULL * S;
    base.fp_setup_ns       = 10ULL * S;
    base.now_ns            = 22ULL * S; /* +10s quiet, +12s since fp_setup -> exact boundary */

    CHK(!tb376fc_sd_should_post_boot_remount(nullptr), "nullptr returns false");
    CHK(tb376fc_sd_should_post_boot_remount(&base), "primary fp_setup trigger fires at exact 10s quiet / 12s settle");

    /* Kill-switch tb376fc-sdcard-remount=0 */
    {
        auto t = base; t.remount_enabled = 0U;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "kill-switch remount_enabled=0 blocks remount");
    }
    /* Strictly 1-shot per boot */
    {
        auto t = base; t.already_attempted = 1U;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "already_attempted=1 enforces 1-shot latch");
    }
    /* Never fire if offline / sleeping / screen-off / software-ejected */
    {
        auto t = base; t.media_online = 0U;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "offline blocks remount");
        t = base; t.sleeping = 1U;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "S2Idle sleeping blocks remount");
        t = base; t.screen_off = 1U;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "screen_off blocks remount");
        t = base; t.software_ejected = 1U;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "software_ejected blocks remount");
    }
    /* lifs_count MUST be exactly 1 (0 = base LiveFiles not up; >=2 = already mounted!) */
    {
        auto t = base; t.lifs_count = 0U;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "lifs_count=0 blocks remount");
        t = base; t.lifs_count = 2U;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "lifs_count=2 (already mounted!) blocks remount");
        t = base; t.lifs_count = 3U;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "lifs_count=3 blocks remount");
    }
    /* Initial probe minimum read guard (<100 reads = UVFSService hasn't probed yet) */
    {
        auto t = base; t.total_reads = 99ULL;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "total_reads=99 blocks remount");
        t.total_reads = 100ULL;
        CHK(tb376fc_sd_should_post_boot_remount(&t), "total_reads=100 allows remount");
    }
    /* IO quiet guard (must be >= 10s quiet after last IO) */
    {
        auto t = base; t.now_ns = 22ULL * S - 1ULL;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "9.999999999s quiet blocks remount");
        t = base; t.last_io_ns = 0ULL;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "last_io_ns=0 blocks remount");
        t = base; t.now_ns = 5ULL * S; /* now < last_io_ns underflow guard */
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "now_ns < last_io_ns safe against underflow");
    }
    /* Primary fp_setup_ns settle guard (<12s since fp_setup_ns) */
    {
        auto t = base;
        t.fp_setup_ns = 11ULL * S; /* only 11s elapsed at now=22s */
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "11s after fp_setup (<12s) blocks remount");
        t.now_ns = 23ULL * S;      /* now 12s elapsed -> fires */
        CHK(tb376fc_sd_should_post_boot_remount(&t), "12s after fp_setup fires remount");
        t = base; t.fp_setup_ns = 25ULL * S; /* now < fp_setup_ns underflow guard */
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "now_ns < fp_setup_ns safe against underflow");
    }
    /* Fallback path when files-fix weak hook is absent (fp_setup_seen == 0): needs 20s post-burst AND 12s quiet */
    {
        auto t = base;
        t.fp_setup_seen = 0U;
        t.fp_setup_ns   = 0ULL;
        t.now_ns        = 29ULL * S; /* 19s post-burst (<20s), 17s quiet -> blocked */
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "fallback 19s post-burst (<20s) blocks remount");
        t.now_ns        = 30ULL * S; /* 20s post-burst, 18s quiet -> fires! */
        CHK(tb376fc_sd_should_post_boot_remount(&t), "fallback 20s post-burst + 18s quiet fires remount");
        t.last_io_ns    = 19ULL * S; /* 20s post-burst, only 11s quiet (<12s) -> blocked */
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "fallback 11s quiet (<12s) blocks remount");
        t.last_io_ns    = 18ULL * S; /* 20s post-burst, 12s quiet -> fires! */
        CHK(tb376fc_sd_should_post_boot_remount(&t), "fallback exact 20s burst + 12s quiet fires remount");
        t.first_io_burst_ns = 0ULL;
        CHK(!tb376fc_sd_should_post_boot_remount(&t), "fallback first_io_burst_ns=0 blocks remount");
    }
}

/* ============================================================================
 * Suite 8: SD-SPEED-01 — 50 MHz High-Speed (CMD6), Auto 25 MHz Fallback,
 * Fast FIFO Drain, Adaptive PIO Poll, & Strict RO Preservation
 * ============================================================================ */
static void testHighSpeed50MhzFallbackAndFastFifo() {
    /* 1. Pure CMD6 status parser edge cases */
    uint8_t sw[64] = {};
    CHK(!tb376fc_sd_parse_cmd6_hs(nullptr, false), "CMD6 parser rejects nullptr");
    CHK(!tb376fc_sd_parse_cmd6_hs(sw, false), "CMD6 parser rejects zero max-current");
    sw[1] = 0x64U;
    sw[13] = 0x01U; /* DS only */
    sw[16] = 0x01U;
    CHK(!tb376fc_sd_parse_cmd6_hs(sw, false), "CMD6 parser rejects card missing Group 1 Func 1 bit 401");
    sw[13] = 0x03U; /* DS + HS */
    sw[16] = 0x0fU; /* Switch failed/unsupported */
    CHK(!tb376fc_sd_parse_cmd6_hs(sw, true), "CMD6 parser rejects Group 1 result 0xF");
    sw[16] = 0x00U;
    CHK(!tb376fc_sd_parse_cmd6_hs(sw, true), "CMD6 parser rejects Group 1 result 0x0");
    sw[16] = 0x01U;
    CHK(tb376fc_sd_parse_cmd6_hs(sw, false), "CMD6 parser accepts valid Check HS status");
    CHK(tb376fc_sd_parse_cmd6_hs(sw, true), "CMD6 parser accepts valid Switch HS status");

    /* 2. Kill-switch disable_hs=1 (tb376fc-sdcard-hs=0) stays strictly at 25 MHz with 0 CMD6 */
    {
        MockSdHw hw;
        hw.setupMockCardBlocks();
        hw.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
        Tb376fcSdHwOps ops{&hw, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow,
                           mockWr16, mockWr8, mockReadFifo32, 1U};
        Tb376fcSdActiveResult act;
        CHK(tb376fc_sd_run_active_init(&ops, &act) == TB376FC_SD_OK, "disable_hs=1 init PASS");
        CHK(hw.cmd6Count == 0U && hw.rcgUpdateCount == 2U && hw.rcgLastCfg == 0x00100617U,
            "disable_hs=1 issued 0 CMD6 and stayed at 25MHz RCG");
        CHK(act.card.clock_hz == 25000000U && act.card.high_speed == 0U && act.card.hs_fallback == 0U,
            "disable_hs=1 card info reports 25MHz DS");
        CHK((hw.regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE] & TB376FC_SDHCI_CTRL_HISPD) == 0U,
            "disable_hs=1 kept HISPD=0");
        CHK(hw.fifo32Calls > 0U && act.lba0_read_ok == 1U && act.gpt_read_ok == 1U,
            "disable_hs=1 used fast FIFO and parsed MBR+GPT");
    }

    /* 3. Non-HS card -> CMD6 Mode 0 detects no HS support, skips Mode 1, stays cleanly at 25 MHz */
    {
        MockSdHw hw;
        hw.setupMockCardBlocks();
        hw.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
        hw.cardSupportsHs = false;
        Tb376fcSdHwOps ops{&hw, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow,
                           mockWr16, mockWr8, mockReadFifo32, 0U};
        Tb376fcSdActiveResult act;
        CHK(tb376fc_sd_run_active_init(&ops, &act) == TB376FC_SD_OK, "non-HS card init PASS");
        CHK(hw.cmd6CheckCount == 1U && hw.cmd6SwitchHsCount == 0U && hw.rcgUpdateCount == 2U,
            "non-HS card ran CMD6 check only and stayed at 25MHz");
        CHK(act.card.clock_hz == 25000000U && act.card.high_speed == 0U && act.card.hs_fallback == 0U,
            "non-HS card stayed cleanly at 25MHz DS");
        CHK((hw.regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE] & TB376FC_SDHCI_CTRL_HISPD) == 0U,
            "non-HS card kept HISPD=0");
        CHK(act.lba0_read_ok == 1U && act.gpt_read_ok == 1U, "non-HS card read MBR+GPT cleanly");
    }

    /* 4. CMD6 timeout -> non-fatal, stays cleanly at 25 MHz */
    {
        MockSdHw hw;
        hw.setupMockCardBlocks();
        hw.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
        hw.injectTimeoutCmd = static_cast<int32_t>(TB376FC_SD_CMD6_SWITCH_FUNC);
        Tb376fcSdHwOps ops{&hw, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow,
                           mockWr16, mockWr8, mockReadFifo32, 0U};
        Tb376fcSdActiveResult act;
        CHK(tb376fc_sd_run_active_init(&ops, &act) == TB376FC_SD_OK, "CMD6 timeout init still PASS");
        CHK(act.card.clock_hz == 25000000U && act.card.high_speed == 0U && act.lba0_read_ok == 1U && act.gpt_read_ok == 1U,
            "CMD6 timeout fell back to 25MHz with intact MBR+GPT");
    }

    /* 5. 50 MHz 1-bit CRC mismatch -> automatic fallback to 25 MHz + HISPD=0 + CMD6 DS switch! */
    {
        MockSdHw hw;
        hw.setupMockCardBlocks();
        hw.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
        hw.corruptReadAt50Mhz = true;
        Tb376fcSdHwOps ops{&hw, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow,
                           mockWr16, mockWr8, mockReadFifo32, 0U};
        Tb376fcSdBlockDev bdev;
        tb376fc_sd_zero_volatile(&bdev, sizeof(bdev));
        Tb376fcSdActiveResult act;
        CHK(tb376fc_sd_reinit_card(&ops, true, &bdev, &act) == TB376FC_SD_OK, "50MHz CRC mismatch auto-fallback PASS");
        CHK(hw.cmd6CheckCount == 1U && hw.cmd6SwitchHsCount == 1U && hw.cmd6SwitchDsCount == 1U,
            "50MHz CRC mismatch ran CMD6 check -> HS switch -> DS revert");
        CHK(hw.rcgUpdateCount == 4U && hw.rcgLastCfg == 0x00100617U,
            "50MHz CRC mismatch restored 25MHz RCG (CFG=0x00100617)");
        CHK(act.card.clock_hz == 25000000U && act.card.high_speed == 0U && act.card.hs_fallback == 1U,
            "50MHz CRC mismatch recorded hs_fallback=1 and clock_hz=25MHz");
        CHK((hw.regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE] & TB376FC_SDHCI_CTRL_HISPD) == 0U,
            "50MHz CRC mismatch cleared HISPD=0");
        CHK((hw.regs[TB376FC_SD_SDHC2_BASE + TB376FC_SDHCI_HOST_PWR_GAP_WAKE] & TB376FC_SDHCI_CTRL_4BITBUS) != 0U,
            "50MHz CRC mismatch preserved 4BITBUS=1");
        uint8_t sec[512] = {};
        CHK(tb376fc_sd_read_blocks(&bdev, 2ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_OK &&
                std::memcmp(sec, hw.cardBlocks[2], 512) == 0,
            "post-fallback 25MHz read matches bit-for-bit");
    }

    /* 6. 50 MHz DATA_CRC error -> automatic fallback to 25 MHz! */
    {
        MockSdHw hw;
        hw.setupMockCardBlocks();
        hw.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
        hw.injectDataCrcAt50Mhz = true;
        Tb376fcSdHwOps ops{&hw, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow,
                           mockWr16, mockWr8, mockReadFifo32, 0U};
        Tb376fcSdBlockDev bdev;
        tb376fc_sd_zero_volatile(&bdev, sizeof(bdev));
        Tb376fcSdActiveResult act;
        CHK(tb376fc_sd_reinit_card(&ops, true, &bdev, &act) == TB376FC_SD_OK, "50MHz DATA_CRC auto-fallback PASS");
        CHK(act.card.clock_hz == 25000000U && act.card.high_speed == 0U && act.card.hs_fallback == 1U &&
                hw.rcgLastCfg == 0x00100617U && hw.cmd6SwitchDsCount == 1U,
            "50MHz DATA_CRC reverted cleanly to 25MHz DS");
        uint8_t sec[512] = {};
        CHK(tb376fc_sd_read_blocks(&bdev, 3ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_OK &&
                std::memcmp(sec, hw.cardBlocks[3], 512) == 0,
            "post-DATA_CRC fallback 25MHz read matches bit-for-bit");
    }

    /* 7. 50 MHz HS + fast FIFO + adaptive PIO poll (1us -> 5us -> 1ms sleep) + strict ro=1 guard! */
    {
        MockSdHw hw;
        hw.setupMockCardBlocks();
        hw.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
        Tb376fcSdHwOps ops{&hw, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow,
                           mockWr16, mockWr8, mockReadFifo32, 0U};
        Tb376fcSdBlockDev bdev;
        tb376fc_sd_zero_volatile(&bdev, sizeof(bdev));
        Tb376fcSdActiveResult act;
        CHK(tb376fc_sd_reinit_card(&ops, true, &bdev, &act) == TB376FC_SD_OK, "50MHz HS RO init PASS");
        CHK(bdev.card.clock_hz == 50000000U && bdev.card.high_speed == 1U && bdev.read_only == 1U,
            "50MHz HS active with strict read_only=1");
        CHK(hw.fifo32Calls >= 4U, "fast FIFO drain callback invoked during HS init & reads");

        /* Slow card seek (>232 polls) exercises adaptive 1us -> 5us -> 1ms msleep yield */
        hw.pioDelayPolls = 235U;
        const uint32_t msleepBefore = hw.totalMsleepMs;
        const uint32_t fifoBefore = hw.fifo32Calls;
        uint8_t sec[512] = {};
        CHK(tb376fc_sd_read_blocks(&bdev, 4ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_OK,
            "adaptive PIO poll slow-seek read PASS");
        CHK(std::memcmp(sec, hw.cardBlocks[4], 512) == 0, "fast FIFO read data matches bit-for-bit");
        CHK(hw.fifo32Calls == fifoBefore + 1U, "fast FIFO invoked exactly once per 512B block");
        CHK(hw.totalMsleepMs > msleepBefore, "adaptive PIO wait yielded via msleep on >1ms flash seek");
        hw.pioDelayPolls = 0U;

        /* Multi-block fast FIFO read (8 blocks) */
        uint8_t multi[8 * 512] = {};
        const uint32_t fifoMultiBefore = hw.fifo32Calls;
        CHK(tb376fc_sd_read_blocks(&bdev, 2ULL, 8U, multi, sizeof(multi)) == TB376FC_SD_OK,
            "50MHz HS fast-FIFO 8-block CMD18 read PASS");
        CHK(hw.fifo32Calls == fifoMultiBefore + 8U, "fast FIFO called once per block across 8-block CMD18");
        CHK(std::memcmp(multi, hw.cardBlocks[2], 8 * 512) == 0, "8-block fast FIFO data bit-for-bit exact");

        /* Strict ro=1 write rejection at 50 MHz (0 MMIO writes!) */
        const uint32_t wrBefore = hw.writeCount;
        CHK(tb376fc_sd_write_blocks(&bdev, 2ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_ERR_READ_ONLY,
            "50MHz HS mode=2 RO strictly rejects writes");
        CHK(hw.writeCount == wrBefore, "50MHz HS RO write rejection performed 0 MMIO writes");
    }
}

/* ============================================================================
 * Suite 9: Card-Swap Isolation & S2Idle Hotplug Insert Rollback
 * ============================================================================ */
static void testCardSwapIsolationAndHotplugSleepRollback() {
    /* 1. Card-swap isolation: Suspend Card 1 -> swap PSN -> resume reports WAKE_CARD_SWAPPED & suspended I/O fails closed */
    MockSdHw hw;
    hw.setupMockCardBlocks();
    hw.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
    Tb376fcSdHwOps ops{&hw, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow,
                       mockWr16, mockWr8, mockReadFifo32, 0U};
    Tb376fcSdBlockDev bdev;
    tb376fc_sd_zero_volatile(&bdev, sizeof(bdev));
    Tb376fcSdActiveResult act;
    CHK(tb376fc_sd_reinit_card(&ops, false, &bdev, &act) == TB376FC_SD_OK, "card1 rw init PASS");
    const uint32_t origPsn = bdev.card.cid.psn;

    CHK(tb376fc_sd_suspend_dev(&bdev) == TB376FC_SD_OK && bdev.suspended == 1U, "card1 suspend PASS");
    uint8_t sec[512] = {};
    const uint32_t wrBefore = hw.writeCount;
    CHK(tb376fc_sd_read_blocks(&bdev, 0ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_ERR_SUSPENDED,
        "suspended read rejected fail-closed");
    CHK(tb376fc_sd_write_blocks(&bdev, 2ULL, 1U, sec, sizeof(sec)) == TB376FC_SD_ERR_SUSPENDED,
        "suspended write rejected fail-closed");
    CHK(hw.writeCount == wrBefore, "suspended I/O performed 0 MMIO writes");

    /* Swap card serial while sleeping -> resume MUST report WAKE_CARD_SWAPPED */
    hw.cidPsn ^= 0x00ff00ffU;
    Tb376fcSdWakeAction wact = TB376FC_SD_WAKE_NOOP;
    CHK(tb376fc_sd_resume_dev(&bdev, false, &wact, &act) == TB376FC_SD_OK, "swapped resume PASS");
    CHK(wact == TB376FC_SD_WAKE_CARD_SWAPPED, "swapped card reported TB376FC_SD_WAKE_CARD_SWAPPED");
    CHK(bdev.card.cid.psn != origPsn, "swapped card CID PSN updated");

    /* 2. S2Idle hotplug rollback: Hotplug insert interrupted by S2Idle during 150ms settle rolls back cleanly */
    Tb376fcSdHotplugState hp;
    tb376fc_sd_hotplug_init(&hp, 0U);
    CHK(tb376fc_sd_hotplug_step(&hp, 1U) == TB376FC_SD_HP_NONE, "insert tick 1 debouncing");
    CHK(tb376fc_sd_hotplug_step(&hp, 1U) == TB376FC_SD_HP_INSERTED, "insert tick 2 fires HP_INSERTED");
    CHK(hp.stable_present == 1U, "stable_present advanced to 1 before 150ms settle");
    /* Simulate S2Idle abort during 150ms bounce sleep: rollback to 0 */
    tb376fc_sd_hotplug_init(&hp, 0U);
    CHK(hp.stable_present == 0U, "S2Idle abort rolled back stable_present to 0");
    /* After wake, card still inserted -> MUST fire HP_INSERTED again cleanly */
    CHK(tb376fc_sd_hotplug_step(&hp, 1U) == TB376FC_SD_HP_NONE, "post-wake tick 1 debouncing");
    CHK(tb376fc_sd_hotplug_step(&hp, 1U) == TB376FC_SD_HP_INSERTED, "post-wake tick 2 re-detects insert");

    /* 3. S2Idle deferred suspend & WAKE_EJECTED 0 Hz re-park + active_io_count remount guard */
    const uint64_t t0 = UINT64_C(50000000000);
    CHK(!tb376fc_sd_should_resuspend_in_sleep(1U, 0U, 1U, 1U, t0 + UINT64_C(5000000000), t0),
        "active_io_count > 0 blocks S2Idle re-suspend");
    CHK(!tb376fc_sd_should_resuspend_in_sleep(1U, 0U, 1U, 0U, t0 + UINT64_C(1500000000), t0),
        "recent write/read (<2s quiet) blocks S2Idle re-suspend");
    CHK(tb376fc_sd_should_resuspend_in_sleep(1U, 0U, 1U, 0U, t0 + UINT64_C(2000000000), t0),
        "quiet >=2s with active_io_count==0 permits S2Idle re-suspend");
    CHK(tb376fc_sd_should_resuspend_in_sleep(1U, 0U, 0U, 0U, t0 + UINT64_C(1000000), t0),
        "WAKE_EJECTED (initialized==0) re-arms suspended=1 immediately to restore 0 Hz park");
    CHK(!tb376fc_sd_should_resuspend_in_sleep(0U, 0U, 0U, 0U, t0, t0),
        "awake (sleeping_flag==0) never re-suspends");
    CHK(!tb376fc_sd_should_resuspend_in_sleep(1U, 1U, 0U, 0U, t0, t0),
        "already suspended skips duplicate re-suspend");

    Tb376fcSdRemountInputs remIn{};
    remIn.remount_enabled   = 1U;
    remIn.media_online      = 1U;
    remIn.lifs_count        = 1U;
    remIn.fp_setup_seen     = 1U;
    remIn.total_reads       = TB376FC_SD_REMOUNT_MIN_READS;
    remIn.last_io_ns        = t0;
    remIn.first_io_burst_ns = t0;
    remIn.fp_setup_ns       = t0;
    remIn.now_ns            = t0 + TB376FC_SD_REMOUNT_FP_SETTLE_NS;
    remIn.active_io_count   = 1U;
    CHK(!tb376fc_sd_should_post_boot_remount(&remIn), "active_io_count > 0 blocks post-boot remount");
    remIn.active_io_count   = 0U;
    CHK(tb376fc_sd_should_post_boot_remount(&remIn), "active_io_count == 0 allows post-boot remount");

    /* 4. Adaptive msleep yield in sdhciWaitCardNotBusy (DAT0 + CMD13) & ACMD41 */
    {
        const uint32_t msleepInitBefore = hw.totalMsleepMs;
        hw.postWriteDat0BusyPolls = 105U;
        hw.cmd13BusyPolls = 15U;
        uint8_t wrBlk[512];
        std::memset(wrBlk, 0xA5, sizeof(wrBlk));
        CHK(tb376fc_sd_write_blocks(&bdev, 5ULL, 1U, wrBlk, sizeof(wrBlk)) == TB376FC_SD_OK,
            "write with >1ms DAT0 + CMD13 busy completes cleanly");
        CHK(hw.dat0BusyPolls == 0U && hw.cmd13BusyPolls == 0U,
            "both post-write DAT0 and CMD13 busy loops drained completely");
        CHK(hw.totalMsleepMs >= msleepInitBefore + 10U,
            "sdhciWaitCardNotBusy yielded via ops->msleep on slow DAT0/CMD13 busy");
    }
    {
        MockSdHw hw2;
        hw2.setupMockCardBlocks();
        hw2.regs[TB376FC_SD_GPIO39_IO_PA] = 1U;
        Tb376fcSdHwOps ops2{&hw2, mockRd, mockWr, mockBarrier, mockUdelay, mockMsleep, mockNow,
                            mockWr16, mockWr8, mockReadFifo32, 0U};
        Tb376fcSdBlockDev bdev2;
        tb376fc_sd_zero_volatile(&bdev2, sizeof(bdev2));
        Tb376fcSdActiveResult act2;
        CHK(tb376fc_sd_reinit_card(&ops2, true, &bdev2, &act2) == TB376FC_SD_OK,
            "ACMD41 msleep init PASS");
        CHK(hw2.totalMsleepMs >= 110U, "ACMD41 poll yielded 10ms via ops->msleep (100ms POR + >=10ms ACMD41)");
    }
}

}  // namespace

int main() {
    testFirewallsAndModes();
    testRoProbeClockGated();
    testSiliconAuditInitAndPowerDown();
    testCmd18Cmd24Cmd25AndRoGuards();
    testHotplugAndS2IdlePersistence();
    testSiliconBugfixesAndFailTelemetry();
    testPostBootRemountPolicy();
    testHighSpeed50MhzFallbackAndFastFifo();
    testCardSwapIsolationAndHotplugSleepRollback();
    if (gFails != 0) {
        std::fprintf(stderr, "FAIL [test_sdcard]: %d/%d assertions failed\n", gFails, gAsserts);
        return 1;
    }
    std::printf("PASS [test_sdcard]: 9/9 suites (%d assertions) PASS\n", gAsserts);
    return 0;
}
