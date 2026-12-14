// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 ASan+UBSan Unit Test Suite for Camera Core
// (`Tb376fcCamera.h` + `Tb376fcCameraCore.cpp`).

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>

#include "Tb376fcCamera.h"

extern "C" uint32_t tb376fc_cam_last_fail_step(void);
extern "C" uint32_t tb376fc_cam_last_fail_reg(void);

namespace {

int gAsserts = 0;
int gFailures = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        ++gAsserts;                                                              \
        if (!(cond)) {                                                           \
            ++gFailures;                                                         \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                        \
    } while (0)

struct RpmhLogEntry {
    uint32_t addr;
    uint32_t data;
};

struct MockCamHw {
    std::map<uint64_t, uint32_t> regs;
    std::vector<RpmhLogEntry> rpmhLog;
    uint64_t nowNs = 100000000ULL; /* start at 100 ms */
    bool sleepReq = false;
    bool advanceTimeOnSleep = true;
    uint64_t extraNsPerPoll = 0ULL;

    /* Sensor simulation */
    bool rearPresent = true;
    uint16_t rearId = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
    bool frontOv08Present = true;
    uint16_t frontOv08Id = TB376FC_CAM_FRONT_OV08F10_ID_EXP;
    bool frontGc08Present = false;
    uint16_t frontGc08Id = TB376FC_CAM_FRONT_GC08A8_ID_EXP;

    /* CCI FIFO tracking (Q1 read + Q0 write) */
    std::vector<uint32_t> cciFifo[2];
    std::vector<uint32_t> cciWriteFifo[2];
    std::vector<std::pair<uint16_t, uint8_t>> gc08I2cLog;
    bool gc08ColorBarOn = false;
    bool gc08Streaming = false;
    bool gc08ArmedBeforeStream = false;
    std::vector<std::pair<uint16_t, uint8_t>> ov13I2cLog;
    bool ov13SwResetSeen = false;
    bool ov13ContClkSeen = false;
    bool ov13ColorBarOn = false;
    bool ov13Streaming = false;
    bool ov13ArmedBeforeStream = false;
    bool ov13ConfigBeforeCsiphyOk = true;
    bool ov13OnlyStreamOnAfterArm = true;
    bool ov13StaleIrqsClearedBeforeStream = false;
    bool injectStickyPhantomBufDone = false;
    bool injectEmptyFrame0Eof = false;
    bool simulateStickyCsidClear = false;
    bool injectVbiSofOnRup = false;
    uint32_t injectVbiSofWma0 = 0U;
    uint32_t injectVbiSofWma3 = 0U;
    uint32_t ov13DelayedFrameMs = 0U;
    uint32_t ov13StreamElapsedMs = 0U;
    uint32_t ov13RupAupCount = 0U;
    bool ov13FrameDelivered = false;

    /* CSIPHY0, CSIPHY3, IFE-Lite0, TPG13, and checkpoint tracking */
    uint32_t csiphy0WriteCount = 0U;
    uint32_t csiphy0TableWrites = 0U;
    uint32_t csiphy0IrqWrites = 0U;
    uint32_t csiphy3WriteCount = 0U;
    uint32_t csiphy3TableWrites = 0U;
    uint32_t csiphy3IrqWrites = 0U;
    uint32_t csiphyResetStatusReads = 0U;
    bool     injectCsiphyResetFail = false;
    bool     forbidCsiphyWrites = false;
    bool     cbarZeroWriteDetected = false;
    bool     injectIfeAhbClkFail = false;
    bool     cciReportBeforeUnlockOk = true;
    uint32_t ifeAccessCount = 0U;
    uint32_t tpgStrobePhase = 0U;
    std::vector<uint32_t> tpgTopClearSeq;
    std::vector<uint32_t> rdi0Cfg0Seq;
    std::vector<std::pair<uint32_t, uint32_t>> csiphy0WriteSeq;
    std::vector<std::pair<uint32_t, uint32_t>> csiphy3WriteSeq;
    std::vector<std::pair<uint32_t, uint32_t>> checkpointLog;

    /* Optional scatter-gather page map (page PA -> host VA pointer) */
    std::map<uint64_t, uint8_t *> sgPageMap;

    /* Thermal simulation (deci-degC) */
    int32_t tsensTempDc = 365; /* 36.5 degC nominal */

    /* Phase 2A SMMU + TPG DMA simulation */
    uint8_t *ptPoolVa = nullptr;
    uint64_t ptPoolPa = 0ULL;
    size_t   ptPoolBytes = 0U;
    uint8_t *dmaBufVa = nullptr;
    uint64_t dmaBufPa = 0ULL;
    size_t   dmaBufBytes = 0U;
    bool     injectSmmuFaultOnDma = false;
    bool     injectDmaTimeout = false;
    bool     forbidTpgWrites = false;
    uint32_t tpgWriteCount = 0U;
    uint32_t smmuNumCb = 84U;
    uint32_t smmuNumS2Cb = 2U;
    uint32_t smmuNumSmrg = 128U;
    uint32_t smmuGlobalPages = 16U;
    uint64_t smmuPageSize = 4096ULL;
    bool     smmuUseExids = true;

    /* Audit counters */
    uint32_t ldob2Or4Writes = 0U;
    uint32_t forbiddenPaAttempts = 0U;
    uint32_t mclk0OffCount = 0U;
    uint32_t mclk1OffCount = 0U;
    std::vector<uint32_t> rpmhBatchSizes;
    uint32_t rpmhLastTcs = 0U;
    bool     injectBusyTcs0 = false;
    uint32_t delayRpmhComplPolls = 0U;
    uint32_t rpmhPendingComplPolls = 0U;
    uint32_t rpmhPendingTcs = 0U;
    uint32_t rpmhPendingCmdEn = 0U;
    uint32_t rpmhEarlyTeardownDetected = 0U;

    /* continuous 4-buffer RDI stream ring simulation (gated by continuousRingMode) */
    bool     continuousRingMode = false;
    bool     ringStreaming = false;
    uint32_t ringSensorSlot = 0U;
    uint32_t ringFramePeriodMs = 2U;
    uint32_t ringFrameElapsedMs = 0U;
    uint32_t ringFramesEmitted = 0U;
    uint32_t ringEmptyFrame0Count = 0U;
    uint64_t ringShadowSlotIova = 0ULL;
    uint64_t ringActiveSlotIova = 0ULL;
    uint32_t ringSofCount = 0U;
    uint32_t ringInjectSmmuFaultAtFrame = 0U;
    uint32_t ringInjectThermalAtFrame = 0U;
    uint32_t ringInjectSleepAtFrame = 0U;
    int32_t  ringInjectThermalTempDc = 960;
    bool     ringFastIntermediateFill = true;

    /* GT9772 VCM & AE NACK fault injection */
    bool     vcmPresent = true;
    uint16_t vcmLastDac = 0U;
    std::vector<std::pair<uint8_t, uint16_t>> vcmI2cLog;
    bool     injectNextGc08WriteNack = false;

    /* CSID+VFE soft-recovery counters */
    uint32_t vfeGlobalResetCount = 0U;
    uint32_t csidRstStrobeCount = 0U;

    /* bounded AXI drain & post-drain BUF_DONE clear simulation */
    uint32_t delayedDrainSteps = 0U;
    uint32_t delayedDrainEndAddr = 0U;
    bool     delayedDrainSetBd = true;
    uint32_t udelayCalls = 0U;
    uint32_t cacheInvalCalls = 0U;
    uint32_t cacheInvalLastWma3 = 0U;
    uint32_t cacheInvalLastBdSt = 0U;

    void initDefaults() {
        regs.clear();
        rpmhLog.clear();
        rpmhBatchSizes.clear();
        rpmhLastTcs = 0U;
        rpmhPendingComplPolls = 0U;
        rpmhPendingTcs = 0U;
        rpmhPendingCmdEn = 0U;
        rpmhEarlyTeardownDetected = 0U;
        cciFifo[0].clear();
        cciFifo[1].clear();
        cciWriteFifo[0].clear();
        cciWriteFifo[1].clear();
        gc08I2cLog.clear();
        gc08ColorBarOn = false;
        gc08Streaming = false;
        gc08ArmedBeforeStream = false;
        ov13I2cLog.clear();
        ov13SwResetSeen = false;
        ov13ContClkSeen = false;
        vcmI2cLog.clear();
        vcmLastDac = 0U;
        injectNextGc08WriteNack = false;
        ov13ColorBarOn = false;
        ov13Streaming = false;
        ov13ArmedBeforeStream = false;
        ov13ConfigBeforeCsiphyOk = true;
        ov13OnlyStreamOnAfterArm = true;
        ov13StaleIrqsClearedBeforeStream = false;
        ov13StreamElapsedMs = 0U;
        ov13RupAupCount = 0U;
        ov13FrameDelivered = false;
        csiphy0WriteCount = 0U;
        csiphy0TableWrites = 0U;
        csiphy0IrqWrites = 0U;
        csiphy3WriteCount = 0U;
        csiphy3TableWrites = 0U;
        csiphy3IrqWrites = 0U;
        csiphyResetStatusReads = 0U;
        cbarZeroWriteDetected = false;
        cciReportBeforeUnlockOk = true;
        ifeAccessCount = 0U;
        tpgStrobePhase = 0U;
        tpgTopClearSeq.clear();
        rdi0Cfg0Seq.clear();
        csiphy0WriteSeq.clear();
        csiphy3WriteSeq.clear();
        checkpointLog.clear();
        ldob2Or4Writes = 0U;
        forbiddenPaAttempts = 0U;
        tpgWriteCount = 0U;
        ringStreaming = false;
        ringSensorSlot = 0U;
        ringFrameElapsedMs = 0U;
        ringFramesEmitted = 0U;
        ringEmptyFrame0Count = 0U;
        ringShadowSlotIova = 0ULL;
        ringActiveSlotIova = 0ULL;
        ringSofCount = 0U;

        /* Apps RSC DRV2 major=3 (SM8735P), Active TCS 0..2 idle (stat bit 0 = 1) */
        regs[TB376FC_CAM_RPMH_RSC_BASE] = 0x00030000U;
        for (uint32_t t = 0U; t < TB376FC_CAM_RPMH_ACTIVE_TCS_COUNT; ++t) {
            const uint64_t tcsBase = TB376FC_CAM_RPMH_RSC_BASE + TB376FC_CAM_RPMH_TCS_OFFSET +
                                     (static_cast<uint64_t>(t) * TB376FC_CAM_RPMH_TCS_DISTANCE);
            regs[tcsBase + 0x28U] = 0x1U; /* idle */
            regs[tcsBase + 0x24U] = (t == 0U && injectBusyTcs0) ? TB376FC_CAM_RPMH_TCS_CTRL_TRIGGER : 0U;
        }

        /* TSENS0 enabled with 2 valid sensors */
        regs[TB376FC_CAM_TSENS0_SROT_BASE + TB376FC_CAM_TSENS_SROT_CTRL_OFF] = TB376FC_CAM_TSENS_SROT_EN_BIT;
        setTsensTemp(tsensTempDc);

        /* TLMM: pre-populate BIT(12) on non-EGPIO pins to verify RMW preservation,
         * and BIT(11) EGPIO_PRESENT (with BIT(12)=0 remote!) on GPIO 3 (CAM_RESET3) to verify qcom,apps claim! */
        static const uint32_t kAllowed[10] = { 3U, 28U, 59U, 64U, 65U, 70U, 71U, 72U, 73U, 74U };
        for (uint32_t g : kAllowed) {
            const uint64_t b = TB376FC_CAM_TLMM_SAFE_BASE + (static_cast<uint64_t>(g) * TB376FC_CAM_TLMM_GPIO_STRIDE);
            regs[b + TB376FC_CAM_TLMM_REG_CFG] = (g == TB376FC_CAM_GPIO_FRONT_RST)
                ? TB376FC_CAM_TLMM_CFG_EGPIO_PRESENT
                : (1U << 12);
            regs[b + TB376FC_CAM_TLMM_REG_IN_OUT] = 0U;
        }

        /* Clocks initially OFF (CLK_OFF bit 31 = 1), Titan Top GDSC initially collapsed */
        regs[TB376FC_CAM_MCLKCC_BASE + TB376FC_CAM_MCLK0_CBCR] = TB376FC_CAM_CBCR_CLK_OFF;
        regs[TB376FC_CAM_MCLKCC_BASE + TB376FC_CAM_MCLK1_CBCR] = TB376FC_CAM_CBCR_CLK_OFF;
        regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_GDSCR] = TB376FC_CAM_GDSCR_SW_COLLAPSE;
        regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_CFG_GDSC] = 0U;

        /* CAM_CRM enabled by bootloader/AOP (common+0x0c = 1); CRM-managed RCGs initially parked on XO (0) */
        regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRM_COMMON_EN_OFF] = 1U;
        regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_CURR_OL_OFF] = 0U;
        regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CPHY_RX_RCGR + 4ULL] = 0U;
        regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CAMNOC_RT_AXI_RCGR + 4ULL] = 0U;

        /* Hardware version registers */
        regs[TB376FC_CAM_CPAS_TOP_BASE + TB376FC_CAM_CPAS_HW_VERSION] = 0x09070500U;
        regs[TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_HW_VERSION]     = 0x01040000U;
        regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_HW_VERSION] = 0x09750000U;
        regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_HW_VERSION]  = 0x09750100U;
        regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_BUS_HW_VERSION] = 0x03000000U;

        /* APPS_SMMU global regs */
        regs[TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_sCR0] = smmuUseExids ? (1U << 3) : 0U;
        regs[TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_IDR0] = (1U << 27) | (1U << 8) | smmuNumSmrg;
        /* globalPages=16 => bits[30:28]=3 (1<<(3+1)=16), pageSize=4K => bit31=0 */
        regs[TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_IDR1] =
            (3U << 28) | (smmuNumS2Cb << 16) | smmuNumCb;
        /* IAS=36(1), OAS=36(1), UBS=36(1) */
        regs[TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_IDR2] = (1U << 8) | (1U << 4) | 1U;
        regs[TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_sGFSR] = 0U;

        /* Slot 0: UFS SID 0x60 on CB0; Slot 1: Touch SID 0xa3 on CB82 */
        regs[TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_SMR_BASE + 0U]  = 0x0060U;
        regs[TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_S2CR_BASE + 0U] = (1U << 10) | 0U;
        regs[TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_SMR_BASE + 4U]  = 0x00a3U;
        regs[TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_S2CR_BASE + 4U] = (1U << 10) | 82U;
        for (uint32_t s = 2U; s < smmuNumSmrg; ++s) {
            regs[TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_S2CR_BASE + (4ULL * s)] = (2U << 16);
        }

        /* Initialize all CBs with Qualcomm FSR_FORMAT bit 10 (0x400) clean; mark CB83 faulted so CB81 is picked */
        const uint64_t gr1 = TB376FC_CAM_APPS_SMMU_BASE + smmuPageSize;
        for (uint32_t b = smmuNumS2Cb; b < smmuNumCb; ++b) {
            const uint64_t cbBase = TB376FC_CAM_APPS_SMMU_BASE +
                                    ((static_cast<uint64_t>(smmuGlobalPages) + b) * smmuPageSize);
            regs[gr1 + TB376FC_CAM_SMMU_GR1_CBAR_BASE + (4ULL * b)]  = TB376FC_CAM_SMMU_CBAR_MEMATTR_NORMAL;
            regs[gr1 + TB376FC_CAM_SMMU_GR1_CBA2R_BASE + (4ULL * b)] = 0U;
            regs[cbBase + TB376FC_CAM_SMMU_CB_SCTLR] = 0U;
            regs[cbBase + TB376FC_CAM_SMMU_CB_FSR]   = 0x400U; /* QSMMU-500 permanent FSR_FORMAT bit */
        }
        /* Mark CB83 with an active fault bit so dynamic discovery skips 83 & 82 and picks CB81! */
        const uint64_t cb83Base = TB376FC_CAM_APPS_SMMU_BASE + ((static_cast<uint64_t>(smmuGlobalPages) + 83ULL) * smmuPageSize);
        regs[cb83Base + TB376FC_CAM_SMMU_CB_FSR] = 0x402U;
    }

    void setTsensTemp(int32_t deciC) {
        tsensTempDc = deciC;
        const uint32_t u12 = static_cast<uint32_t>(deciC) & 0xfffU;
        regs[TB376FC_CAM_TSENS0_TM_BASE + TB376FC_CAM_TSENS_TM_SN_STATUS_OFF + 0U] =
            TB376FC_CAM_TSENS_SN_VALID_BIT | u12;
        regs[TB376FC_CAM_TSENS0_TM_BASE + TB376FC_CAM_TSENS_TM_SN_STATUS_OFF + 4U] =
            TB376FC_CAM_TSENS_SN_VALID_BIT | ((u12 - 20U) & 0xfffU);
    }

    bool translateIova3Level(uint32_t cb, uint32_t iova, uint64_t *outPa) {
        if (!ptPoolVa || !outPa) return false;
        const uint64_t cbBase = TB376FC_CAM_APPS_SMMU_BASE +
                                ((static_cast<uint64_t>(smmuGlobalPages) + cb) * smmuPageSize);
        if ((regs[cbBase + TB376FC_CAM_SMMU_CB_SCTLR] & 1U) == 0U) return false;
        const uint64_t ttbr =
            static_cast<uint64_t>(regs[cbBase + TB376FC_CAM_SMMU_CB_TTBR0_LO]) |
            (static_cast<uint64_t>(regs[cbBase + TB376FC_CAM_SMMU_CB_TTBR0_HI]) << 32);
        if (ttbr < ptPoolPa || ttbr >= ptPoolPa + ptPoolBytes) return false;

        const uint64_t *l1 = reinterpret_cast<const uint64_t *>(ptPoolVa + (ttbr - ptPoolPa));
        const uint64_t d1 = l1[(iova >> 30) & 3U];
        if ((d1 & 3ULL) != 3ULL) return false;
        const uint64_t l2Pa = d1 & UINT64_C(0x0000fffffffff000);
        if (l2Pa < ptPoolPa || l2Pa >= ptPoolPa + ptPoolBytes) return false;

        const uint64_t *l2 = reinterpret_cast<const uint64_t *>(ptPoolVa + (l2Pa - ptPoolPa));
        const uint64_t d2 = l2[(iova >> 21) & 0x1ffU];
        if ((d2 & 3ULL) != 3ULL) return false;
        const uint64_t l3Pa = d2 & UINT64_C(0x0000fffffffff000);
        if (l3Pa < ptPoolPa || l3Pa >= ptPoolPa + ptPoolBytes) return false;

        const uint64_t *l3 = reinterpret_cast<const uint64_t *>(ptPoolVa + (l3Pa - ptPoolPa));
        const uint64_t d3 = l3[(iova >> 12) & 0x1ffU];
        if ((d3 & 3ULL) != 3ULL) return false;
        if ((d3 & (1ULL << 10)) == 0ULL) return false; /* AF=1 required */
        *outPa = (d3 & UINT64_C(0x0000fffffffff000)) | (iova & 0xfffU);
        return true;
    }

    int findBoundSmmuCbForIfe() {
        for (uint32_t s = 0U; s < smmuNumSmrg; ++s) {
            const uint32_t smr = regs[TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_SMR_BASE + (4ULL * s)];
            const uint32_t s2cr = regs[TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_SMMU_GR0_S2CR_BASE + (4ULL * s)];
            const bool valid = smmuUseExids ? ((s2cr & (1U << 10)) != 0U) : ((smr & (1U << 31)) != 0U);
            const uint32_t id = smmuUseExids ? (smr & 0xffffU) : (smr & 0x7fffU);
            if (valid && id == TB376FC_CAM_SMMU_SID_IFE) {
                return static_cast<int>(s2cr & 0xffU);
            }
        }
        return -1;
    }

    void executeCciQueue(uint32_t master) {
        const uint64_t b = TB376FC_CAM_CCI0_BASE;
        const auto &fifo = cciFifo[master];
        uint8_t sid7 = 0U;
        uint16_t regAddr = 0U;
        for (uint32_t w : fifo) {
            const uint32_t op = w & 0xfU;
            if (op == TB376FC_CAM_CCI_CMD_SET_PARAM) {
                sid7 = static_cast<uint8_t>((w >> 4) & 0x7fU);
            } else if (op == TB376FC_CAM_CCI_CMD_WRITE_DISABLE_P) {
                const uint8_t hi = static_cast<uint8_t>((w >> 8) & 0xffU);
                const uint8_t lo = static_cast<uint8_t>((w >> 16) & 0xffU);
                regAddr = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
            }
        }
        cciFifo[master].clear();
        regs[b + TB376FC_CAM_CCI_Q_CUR_WORD_CNT(master, 1U)] = 0U;

        bool ack = false;
        uint16_t val16 = 0U;
        if (master == 0U && rearPresent && sid7 == TB376FC_CAM_REAR_OV13B10_SID7) {
            if (regAddr == TB376FC_CAM_REAR_OV13B10_ID_REG) {
                ack = true;
                val16 = rearId;
            } else if (regAddr == TB376FC_CAM_REAR_OV13B10_REG_STREAM) {
                ack = true;
                val16 = ov13Streaming ? UINT16_C(0x0100) : UINT16_C(0x0000);
            } else if (regAddr == TB376FC_CAM_REAR_OV13B10_REG_MIPI00) {
                ack = true;
                val16 = ov13ContClkSeen ? UINT16_C(0x0400) : UINT16_C(0x6400);
            }
        } else if (master == 1U && frontOv08Present &&
                   sid7 == TB376FC_CAM_FRONT_OV08F10_SID7 && regAddr == TB376FC_CAM_FRONT_OV08F10_ID_REG) {
            ack = true;
            val16 = frontOv08Id;
        } else if (master == 1U && frontGc08Present &&
                   sid7 == TB376FC_CAM_FRONT_GC08A8_SID7 && regAddr == TB376FC_CAM_FRONT_GC08A8_ID_REG) {
            ack = true;
            val16 = frontGc08Id;
        }

        if (ack) {
            /* Verified stock camera.ko cam_cci_read: byte 0 = dummy, byte 1 = MSB, byte 2 = LSB */
            const uint32_t word = ((static_cast<uint32_t>(val16 >> 8) & 0xffU) << 8) |
                                  ((static_cast<uint32_t>(val16 & 0xffU)) << 16);
            regs[b + TB376FC_CAM_CCI_M_READ_BUF_LEVEL(master)] = 1U; /* 1 word = (2>>2)+1 */
            regs[b + TB376FC_CAM_CCI_M_READ_DATA(master)] = word;
            regs[b + TB376FC_CAM_CCI_IRQ_STATUS_0] |=
                (master == 0U) ? TB376FC_CAM_CCI_IRQ0_M0_RD_DONE : TB376FC_CAM_CCI_IRQ0_M1_RD_DONE;
        } else {
            regs[b + TB376FC_CAM_CCI_IRQ_STATUS_1] |=
                (master == 0U) ? TB376FC_CAM_CCI_IRQ1_M0_NACK : TB376FC_CAM_CCI_IRQ1_M1_NACK;
        }
    }

    void executeTpgDma() {
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        const uint64_t t = TB376FC_CAM_TPG13_BASE;
        if (injectDmaTimeout) {
            /* Populate realistic live diagnostic registers for P2A-dbg verification on timeout */
            regs[t + TB376FC_CAM_TPG_TOP_IRQ_STATUS]   = 0x00000002U;
            regs[b + TB376FC_CAM_CSID_RX_IRQ_STATUS]   = 0x00000001U;
            regs[b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = 0x00000008U;
            regs[b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0] = 0x00000002U; /* RUP_DONE BIT(1) */
            regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0] = 0x00100000U;
            regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS2] = 0x00000004U; /* fifo cnt */
            regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3] = 0x00100100U; /* cur addr */
            return;
        }
        /* Silicon-faithful Titan 975 CSID-Lite0 + VFE-Lite0 (vfe_lite98x) + TPG13 (tpg104) + CAM_CRM hardware gate! */
        const bool rdi0SeqOk =
            (rdi0Cfg0Seq.size() >= 2U) &&
            (rdi0Cfg0Seq[rdi0Cfg0Seq.size() - 2U] == UINT32_C(0x002bf240)) &&
            (rdi0Cfg0Seq.back() == UINT32_C(0x802bf240));
        const bool regsOk =
            (regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_RCGR + 4ULL] == UINT32_C(0x00000104)) &&
            (regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_CSID_RCGR + 4ULL] == UINT32_C(0x00000104)) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_SLEEP_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_WAKE_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF] == TB376FC_CAM_CRMB_BW_400M_VOTE) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_SLEEP_OFF] == TB376FC_CAM_CRMB_BW_400M_VOTE) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_WAKE_OFF] == TB376FC_CAM_CRMB_BW_400M_VOTE) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_CURR_OL_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M) &&
            (regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CPHY_RX_RCGR + 4ULL] == UINT32_C(0x00000104)) &&
            (regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CAMNOC_RT_AXI_RCGR + 4ULL] == UINT32_C(0x00000205)) &&
            (regs.find(TB376FC_CAM_CRM_BASE + 0x003cULL) == regs.end()) &&
            (regs.find(TB376FC_CAM_CRM_BASE + 0x008cULL) == regs.end()) &&
            (regs.find(TB376FC_CAM_CRM_BASE + 0x00a0ULL) == regs.end()) &&
            (regs.find(TB376FC_CAM_CRM_BASE + 0x00c8ULL) == regs.end()) &&
            (regs[b + TB376FC_CAM_CSID_CSI2_RX_CFG0] == UINT32_C(0x18032103)) &&
            (regs[b + TB376FC_CAM_CSID_CSI2_RX_CFG1] == UINT32_C(0x00000041)) &&
            rdi0SeqOk &&
            (regs.find(b + TB376FC_CAM_CSID_RDI0_CFG1) == regs.end()) &&
            (regs[b + TB376FC_CAM_CSID_RDI0_TIMESTAMP_CFG] == UINT32_C(0x00000009)) &&
            (regs[b + TB376FC_CAM_CSID_REG_UPDATE_CMD] == UINT32_C(0x00100010)) &&
            ((regs[b + TB376FC_CAM_CSID_BUF_DONE_IRQ_MASK] & TB376FC_CAM_VFE_WM0_BUF_DONE_BIT) != 0U) &&
            (regs[b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0] == UINT32_C(0x01e00032)) &&
            (regs[b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2] == TB376FC_CAM_TPG_STRIDE_BYTES) &&
            (regs[b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PER] == 0U) &&
            (regs[b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PAT] == 1U) &&
            (regs[b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_CFG] == 1U) &&
            (regs[b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_MAX] == 0xffffffffU) &&
            (regs[b + TB376FC_CAM_VFE_WM0_SYS_CACHE_CFG] == TB376FC_CAM_VFE_WM0_SYS_CACHE_VAL) &&
            (regs[b + TB376FC_CAM_VFE_WM0_CFG] == 1U) &&
            (regs[b + TB376FC_CAM_CSID_CTRL] == 0U) &&
            (regs[t + TB376FC_CAM_TPG_COLOR_BAR_CFG0] == UINT32_C(0x05400540)) &&
            (regs[t + TB376FC_CAM_TPG_COLOR_BAR_CFG1] == UINT32_C(0x0a950540)) &&
            (regs[t + TB376FC_CAM_TPG_COLOR_BAR_CFG2] == UINT32_C(0x0a950a95)) &&
            (regs.find(t + TB376FC_CAM_TPG_COLOR_BAR_CFG3) == regs.end()) &&
            (regs[t + TB376FC_CAM_TPG_VC0_COLOR_BARS_CFG] == TB376FC_CAM_TPG_VC0_CBAR_10BIT) &&
            (regs[t + TB376FC_CAM_TPG_VC0_DT0_CFG2] == TB376FC_CAM_TPG_DT0_CFG2_RAW10_CBAR) &&
            (regs[t + TB376FC_CAM_TPG_VC0_CFG0] == 0U) &&
            (regs.find(b + 0x0520U) == regs.end()) &&
            (regs.find(b + 0x1234U) == regs.end()) &&
            (regs.find(b + 0x123cU) == regs.end()) &&
            (regs.find(b + 0x1244U) == regs.end()) &&
            (regs.find(b + 0x125cU) == regs.end()) &&
            (regs.find(b + 0x1720U) == regs.end()) &&
            (regs.find(b + 0x1724U) == regs.end());
        if (!regsOk) {
            return;
        }
        const int cb = findBoundSmmuCbForIfe();
        if (cb < 0 || !dmaBufVa) {
            return;
        }
        const uint64_t cbBase = TB376FC_CAM_APPS_SMMU_BASE +
                                ((static_cast<uint64_t>(smmuGlobalPages) + static_cast<uint64_t>(cb)) * smmuPageSize);
        if (injectSmmuFaultOnDma) {
            regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x402U; /* Translation fault */
            regs[b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] |= TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            return;
        }
        /* Reconstruct expanded_memory 36-bit IOVA & frame increment: (REG << 8) | LSB */
        const uint64_t baseIova64 =
            (static_cast<uint64_t>(regs[b + TB376FC_CAM_VFE_WM0_IMAGE_ADDR]) << TB376FC_CAM_VFE_WM0_ADDR_SHIFT) |
            (static_cast<uint64_t>(regs[b + TB376FC_CAM_VFE_WM0_ADDR_LSB]) & 0xffULL);
        const uint64_t frameIncrBytes =
            static_cast<uint64_t>(regs[b + TB376FC_CAM_VFE_WM0_FRAME_INCR]) << TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        if (baseIova64 >= UINT64_C(0x100000000) || frameIncrBytes != TB376FC_CAM_TPG_FRAME_BYTES) {
            regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x402U;
            return;
        }
        const uint32_t baseIova = static_cast<uint32_t>(baseIova64);
        const uint32_t frameBytes = TB376FC_CAM_TPG_FRAME_BYTES;
        /* Walk 3-level 4K LPAE for EVERY page and synthesize 8 vertical color bars spanning all 8 hist bins */
        const uint32_t barBytes = frameBytes / 8U;
        for (uint32_t off = 0U; off < frameBytes; off += 4096U) {
            uint64_t pa = 0ULL;
            if (!translateIova3Level(static_cast<uint32_t>(cb), baseIova + off, &pa)) {
                regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x402U;
                return;
            }
            if (pa < dmaBufPa || pa >= dmaBufPa + dmaBufBytes) {
                regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x404U;
                return;
            }
            const uint32_t chunk = ((frameBytes - off) < 4096U) ? (frameBytes - off) : 4096U;
            uint8_t *dst = dmaBufVa + (pa - dmaBufPa);
            for (uint32_t k = 0U; k < chunk; ++k) {
                const uint32_t pos = off + k;
                const uint32_t bin = (pos / barBytes) & 7U;
                /* Non-zero byte in bin `bin` ([1..31], [33..63], ..., [225..255]) */
                dst[k] = static_cast<uint8_t>((bin << 5) | 1U + ((pos & 0x1eU)));
            }
        }
        regs[t + TB376FC_CAM_TPG_TOP_IRQ_STATUS]       = 0x00000002U;
        regs[b + TB376FC_CAM_CSID_RX_IRQ_STATUS]       = 0x00000001U;
        regs[b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = 0x00000018U;
        regs[b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0]    |= 0x00000002U; /* LITE_0 RUP_DONE BIT(1) */
        regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0]     = (baseIova + frameBytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS2]     = 0U;
        regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = (baseIova + frameBytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        regs[b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS]|= TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
    }

    uint8_t *resolveHostDmaPtr(uint64_t pa) {
        if (!sgPageMap.empty()) {
            const uint64_t pagePa = pa & ~0xfffULL;
            auto it = sgPageMap.find(pagePa);
            if (it == sgPageMap.end()) {
                return nullptr;
            }
            return it->second + (pa & 0xfffU);
        }
        if (!dmaBufVa || pa < dmaBufPa || pa >= dmaBufPa + dmaBufBytes) {
            return nullptr;
        }
        return dmaBufVa + (pa - dmaBufPa);
    }

    void executePhase2BGc08a8Dma() {
        if (injectDmaTimeout) {
            return;
        }
        const uint64_t camcc = TB376FC_CAM_CAMCC_BASE;
        const uint64_t phy = TB376FC_CAM_CSIPHY0_BASE;
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;

        /* Silicon-faithful Phase 2B hardware gate:
         *   1. CAMCC 400 MHz csi0phytimer + csiphy0 clocks ON
         *   2. CSIPHY0 v2.2.1 4-lane D-PHY (lane_en=0xd5, settle=27, type=64 zeroed, 103+11 writes)
         *   3. CSID-Lite0 phy_sel=1 (0x00132103, TPG=0), RDI0 RAW10, RUP|AUP
         *   4. IFE-Lite0 WM0 3264x2448 (0x099000ff, stride=4080, incr=9987840, cfg=1)
         *   5. ZERO TPG13 writes! */
        const bool clocksOk =
            (regs[camcc + TB376FC_CAM_CAMCC_IFE_LITE_RCGR + 4U] == UINT32_C(0x00000104)) &&
            (regs[camcc + TB376FC_CAM_CAMCC_IFE_LITE_CSID_RCGR + 4U] == UINT32_C(0x00000104)) &&
            (regs[camcc + TB376FC_CAM_CAMCC_CSI0PHYTIMER_RCGR + 4U] == UINT32_C(0x00000105)) &&
            ((regs[camcc + TB376FC_CAM_CAMCC_CSI0PHYTIMER_CBCR] & TB376FC_CAM_CBCR_CLK_ENABLE) != 0U) &&
            ((regs[camcc + TB376FC_CAM_CAMCC_CSIPHY0_CBCR] & TB376FC_CAM_CBCR_CLK_ENABLE) != 0U) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_SLEEP_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_WAKE_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF] == TB376FC_CAM_CRMB_BW_400M_VOTE) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_SLEEP_OFF] == TB376FC_CAM_CRMB_BW_400M_VOTE) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_WAKE_OFF] == TB376FC_CAM_CRMB_BW_400M_VOTE) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_CURR_OL_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M) &&
            (regs[camcc + TB376FC_CAM_CAMCC_CPHY_RX_RCGR + 4U] == UINT32_C(0x00000104)) &&
            (regs[camcc + TB376FC_CAM_CAMCC_CAMNOC_RT_AXI_RCGR + 4U] == UINT32_C(0x00000205)) &&
            (regs.find(TB376FC_CAM_CRM_BASE + 0x003cULL) == regs.end()) &&
            (regs.find(TB376FC_CAM_CRM_BASE + 0x008cULL) == regs.end()) &&
            (regs.find(TB376FC_CAM_CRM_BASE + 0x00a0ULL) == regs.end()) &&
            (regs.find(TB376FC_CAM_CRM_BASE + 0x00c8ULL) == regs.end());
        /* Verify exact stock camera.ko cam_csiphy_core_cfg ordering:
         *   [0] reset_enter 0x1000=0x0001 -> [1] lane_en 0x1014=0x00d5 -> common -> 103 2ph -> 11 IRQ
         *   -> [last] reset_exit 0x1000=0x0002 ONLY (NEVER 0x0000 combo or 0x000e C-PHY!) */
        bool phySeqOk =
            (csiphy0WriteSeq.size() == 121U) &&
            (csiphy0WriteSeq[0].first == TB376FC_CAM_CSIPHY_REG_RESET &&
             csiphy0WriteSeq[0].second == TB376FC_CAM_CSIPHY_RESET_ENTER_VAL) &&
            (csiphy0WriteSeq[1].first == TB376FC_CAM_CSIPHY_REG_LANE_EN &&
             csiphy0WriteSeq[1].second == TB376FC_CAM_CSIPHY_LANE_EN_4L_DPHY) &&
            (csiphy0WriteSeq[2].first == TB376FC_CAM_CSIPHY_REG_COMMON_1084) &&
            (csiphy0WriteSeq.back().first == TB376FC_CAM_CSIPHY_REG_RESET &&
             csiphy0WriteSeq.back().second == TB376FC_CAM_CSIPHY_RESET_EXIT_2PH);
        for (const auto &kv : csiphy0WriteSeq) {
            if (kv.first == TB376FC_CAM_CSIPHY_REG_RESET &&
                (kv.second == 0x0000U || kv.second == 0x000eU)) {
                phySeqOk = false;
            }
        }
        const bool phyOk =
            phySeqOk &&
            (csiphyResetStatusReads >= 1U) &&
            (regs[phy + TB376FC_CAM_CSIPHY_REG_RESET] == TB376FC_CAM_CSIPHY_RESET_EXIT_2PH) &&
            (regs[phy + TB376FC_CAM_CSIPHY_REG_LANE_EN] == TB376FC_CAM_CSIPHY_LANE_EN_4L_DPHY) &&
            (regs[phy + TB376FC_CAM_CSIPHY_REG_COMMON_101C] == 0x7aU) &&
            (regs[phy + TB376FC_CAM_CSIPHY_REG_COMMON_1018] == 0x01U) &&
            (regs[phy + 0x0e08ULL] == TB376FC_CAM_GC08A8_SETTLE_CNT) &&
            (regs[phy + 0x0008ULL] == TB376FC_CAM_GC08A8_SETTLE_CNT) &&
            (regs[phy + 0x0408ULL] == TB376FC_CAM_GC08A8_SETTLE_CNT) &&
            (regs[phy + 0x0808ULL] == TB376FC_CAM_GC08A8_SETTLE_CNT) &&
            (regs[phy + 0x0c08ULL] == TB376FC_CAM_GC08A8_SETTLE_CNT) &&
            (regs[phy + 0x0094ULL] == 0U && regs[phy + 0x005cULL] == 0U &&
             regs[phy + 0x0060ULL] == 0U && regs[phy + 0x0064ULL] == 0U) &&
            (regs[phy + 0x0c94ULL] == 0U && regs[phy + 0x0c64ULL] == 0U) &&
            (csiphy0TableWrites == 103U) &&
            (csiphy0IrqWrites == 11U);
        const bool rdi0SeqOk =
            (rdi0Cfg0Seq.size() >= 2U) &&
            (rdi0Cfg0Seq[rdi0Cfg0Seq.size() - 2U] == UINT32_C(0x002bf240)) &&
            (rdi0Cfg0Seq.back() == UINT32_C(0x802bf240));
        const bool csidVfeOk =
            (regs[b + TB376FC_CAM_CSID_CSI2_RX_CFG0] == TB376FC_CAM_CSID_RX_CFG0_PHY0_4L) &&
            (regs[b + TB376FC_CAM_CSID_CSI2_RX_CFG1] == TB376FC_CAM_CSID_RX_CFG1_ECC_EN) &&
            rdi0SeqOk &&
            (regs.find(b + TB376FC_CAM_CSID_RDI0_CFG1) == regs.end()) &&
            (regs[b + TB376FC_CAM_CSID_RDI0_TIMESTAMP_CFG] == UINT32_C(0x00000009)) &&
            (regs[b + TB376FC_CAM_CSID_REG_UPDATE_CMD] == TB376FC_CAM_CSID_RDI0_RUP_AUP_MASK) &&
            ((regs[b + TB376FC_CAM_CSID_BUF_DONE_IRQ_MASK] & TB376FC_CAM_VFE_WM0_BUF_DONE_BIT) != 0U) &&
            (regs[b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0] == TB376FC_CAM_GC08A8_WM0_IMG_CFG0) &&
            (regs[b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2] == TB376FC_CAM_GC08A8_STRIDE_BYTES) &&
            (regs[b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PER] == 0U) &&
            (regs[b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PAT] == 1U) &&
            (regs[b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_CFG] == 1U) &&
            (regs[b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_MAX] == 0xffffffffU) &&
            (regs[b + TB376FC_CAM_VFE_WM0_SYS_CACHE_CFG] == TB376FC_CAM_VFE_WM0_SYS_CACHE_VAL) &&
            (regs[b + TB376FC_CAM_VFE_WM0_CFG] == 1U) &&
            (regs[b + TB376FC_CAM_CSID_CTRL] == 0U) &&
            (tpgWriteCount == 0U);
        if (!clocksOk || !phyOk || !csidVfeOk) {
            return;
        }
        gc08ArmedBeforeStream = true;

        const int cb = findBoundSmmuCbForIfe();
        if (cb < 0) {
            return;
        }
        const uint64_t cbBase = TB376FC_CAM_APPS_SMMU_BASE +
                                ((static_cast<uint64_t>(smmuGlobalPages) + static_cast<uint64_t>(cb)) * smmuPageSize);
        if (injectSmmuFaultOnDma) {
            regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x402U;
            regs[b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] |= TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            return;
        }

        /* Reconstruct expanded_memory 36-bit IOVA & frame increment: (REG << 8) | LSB */
        const uint64_t baseIova64 =
            (static_cast<uint64_t>(regs[b + TB376FC_CAM_VFE_WM0_IMAGE_ADDR]) << TB376FC_CAM_VFE_WM0_ADDR_SHIFT) |
            (static_cast<uint64_t>(regs[b + TB376FC_CAM_VFE_WM0_ADDR_LSB]) & 0xffULL);
        const uint64_t frameIncrBytes =
            static_cast<uint64_t>(regs[b + TB376FC_CAM_VFE_WM0_FRAME_INCR]) << TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        if (baseIova64 >= UINT64_C(0x100000000) || frameIncrBytes != TB376FC_CAM_GC08A8_FRAME_BYTES) {
            regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x402U;
            return;
        }
        const uint32_t baseIova = static_cast<uint32_t>(baseIova64);
        const uint32_t frameBytes = TB376FC_CAM_GC08A8_FRAME_BYTES;
        const uint32_t stride = TB376FC_CAM_GC08A8_STRIDE_BYTES;

        /* Walk 3-level 4K LPAE for EVERY single page of the 9.53 MiB frame and write deterministic RAW10 pixels */
        for (uint32_t off = 0U; off < frameBytes; off += 4096U) {
            uint64_t pa = 0ULL;
            if (!translateIova3Level(static_cast<uint32_t>(cb), baseIova + off, &pa)) {
                regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x402U;
                return;
            }
            uint8_t *dst = resolveHostDmaPtr(pa);
            if (!dst) {
                regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x404U;
                return;
            }
            const uint32_t chunk = ((frameBytes - off) < 4096U) ? (frameBytes - off) : 4096U;
            for (uint32_t k = 0U; k < chunk; ++k) {
                const uint32_t pos = off + k;
                const uint32_t colByte = pos % stride;
                const uint32_t grpByte = colByte % 5U;
                if (gc08ColorBarOn) {
                    /* 8-bar color-bar pattern spanning RAW10 luma [64..960] */
                    const uint32_t bar = (colByte * 8U) / stride; /* 0..7 */
                    dst[k] = (grpByte < 4U)
                        ? static_cast<uint8_t>(16U + (bar * 32U)) /* 10-bit = 64..960 */
                        : static_cast<uint8_t>(0x00U);
                } else {
                    /* Simulated lens exposure: smooth mid-tone RAW10 luma [128..384] */
                    const uint32_t row = pos / stride;
                    dst[k] = (grpByte < 4U)
                        ? static_cast<uint8_t>(32U + ((row + colByte) & 0x3fU))
                        : static_cast<uint8_t>(0x55U);
                }
            }
        }
        regs[phy + TB376FC_CAM_CSIPHY_REG_STATUS_0]     = 0x0000001fU;
        regs[phy + TB376FC_CAM_CSIPHY_REG_STATUS_1]     = 0x00000001U;
        regs[phy + TB376FC_CAM_CSIPHY_REG_STATUS_2]     = 0x000000d5U;
        regs[b + TB376FC_CAM_CSID_RX_IRQ_STATUS]        = 0x00000001U;
        regs[b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]      = 0x00000018U; /* SOF + EOF */
        regs[b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0]     |= 0x00000002U; /* LITE_0 RUP_DONE BIT(1) */
        regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0]      = (baseIova + frameBytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        regs[b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] |= TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
    }

    void executePhase2BOv13b10Dma() {
        if (injectDmaTimeout) {
            return;
        }
        const uint64_t camcc = TB376FC_CAM_CAMCC_BASE;
        const uint64_t phy = TB376FC_CAM_CSIPHY3_BASE;
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;

        /* Silicon-faithful Phase 2B Rear OV13B10 hardware gate:
         *   1. CAMCC 400 MHz csi3phytimer + csiphy3 + IFE/CSID + CAM_CRM SW DRV0 clocks ON
         *   2. CSIPHY3 v2.2.1 4-lane D-PHY (0x0adaf000, lane_en=0xd5, settle=26, skew zeroed, 103+11 writes)
         *   3. CSID-Lite0 phy_sel=4 (0x00432103, TPG=0), RDI0 RAW10, RUP|AUP
         *   4. IFE-Lite0 WM0 4208x3120 (0x0c300149, stride=5264, incr=16423680, cfg=1)
         *   5. ZERO TPG13 writes and ZERO CSIPHY0 writes! */
        const bool clocksOk =
            (regs[camcc + TB376FC_CAM_CAMCC_IFE_LITE_RCGR + 4U] == UINT32_C(0x00000104)) &&
            (regs[camcc + TB376FC_CAM_CAMCC_IFE_LITE_CSID_RCGR + 4U] == UINT32_C(0x00000104)) &&
            (regs[camcc + TB376FC_CAM_CAMCC_CSI3PHYTIMER_RCGR + 4U] == UINT32_C(0x00000105)) &&
            ((regs[camcc + TB376FC_CAM_CAMCC_CSI3PHYTIMER_CBCR] & TB376FC_CAM_CBCR_CLK_ENABLE) != 0U) &&
            ((regs[camcc + TB376FC_CAM_CAMCC_CSIPHY3_CBCR] & TB376FC_CAM_CBCR_CLK_ENABLE) != 0U) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_SLEEP_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_WAKE_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF] == TB376FC_CAM_CRMB_BW_400M_VOTE) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_SLEEP_OFF] == TB376FC_CAM_CRMB_BW_400M_VOTE) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_WAKE_OFF] == TB376FC_CAM_CRMB_BW_400M_VOTE) &&
            (regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_CURR_OL_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M) &&
            (regs[camcc + TB376FC_CAM_CAMCC_CPHY_RX_RCGR + 4U] == UINT32_C(0x00000104)) &&
            (regs[camcc + TB376FC_CAM_CAMCC_CAMNOC_RT_AXI_RCGR + 4U] == UINT32_C(0x00000205)) &&
            (regs.find(TB376FC_CAM_CRM_BASE + 0x003cULL) == regs.end()) &&
            (regs.find(TB376FC_CAM_CRM_BASE + 0x008cULL) == regs.end()) &&
            (regs.find(TB376FC_CAM_CRM_BASE + 0x00a0ULL) == regs.end()) &&
            (regs.find(TB376FC_CAM_CRM_BASE + 0x00c8ULL) == regs.end());
        bool phySeqOk =
            (csiphy3WriteSeq.size() == 121U) &&
            (csiphy3WriteSeq[0].first == TB376FC_CAM_CSIPHY_REG_RESET &&
             csiphy3WriteSeq[0].second == TB376FC_CAM_CSIPHY_RESET_ENTER_VAL) &&
            (csiphy3WriteSeq[1].first == TB376FC_CAM_CSIPHY_REG_LANE_EN &&
             csiphy3WriteSeq[1].second == TB376FC_CAM_CSIPHY_LANE_EN_4L_DPHY) &&
            (csiphy3WriteSeq[2].first == TB376FC_CAM_CSIPHY_REG_COMMON_1084) &&
            (csiphy3WriteSeq.back().first == TB376FC_CAM_CSIPHY_REG_RESET &&
             csiphy3WriteSeq.back().second == TB376FC_CAM_CSIPHY_RESET_EXIT_2PH);
        for (const auto &kv : csiphy3WriteSeq) {
            if (kv.first == TB376FC_CAM_CSIPHY_REG_RESET &&
                (kv.second == 0x0000U || kv.second == 0x000eU)) {
                phySeqOk = false;
            }
        }
        const bool phyOk =
            phySeqOk &&
            (csiphy0WriteCount == 0U) &&
            (csiphyResetStatusReads >= 1U) &&
            (regs[phy + TB376FC_CAM_CSIPHY_REG_RESET] == TB376FC_CAM_CSIPHY_RESET_EXIT_2PH) &&
            (regs[phy + TB376FC_CAM_CSIPHY_REG_LANE_EN] == TB376FC_CAM_CSIPHY_LANE_EN_4L_DPHY) &&
            (regs[phy + TB376FC_CAM_CSIPHY_REG_COMMON_101C] == 0x7aU) &&
            (regs[phy + TB376FC_CAM_CSIPHY_REG_COMMON_1018] == 0x01U) &&
            (regs[phy + 0x0e08ULL] == TB376FC_CAM_OV13B10_SETTLE_FACTORY) &&
            (regs[phy + 0x0008ULL] == TB376FC_CAM_OV13B10_SETTLE_FACTORY) &&
            (regs[phy + 0x0408ULL] == TB376FC_CAM_OV13B10_SETTLE_FACTORY) &&
            (regs[phy + 0x0808ULL] == TB376FC_CAM_OV13B10_SETTLE_FACTORY) &&
            (regs[phy + 0x0c08ULL] == TB376FC_CAM_OV13B10_SETTLE_FACTORY) &&
            (regs[phy + 0x0094ULL] == 0U && regs[phy + 0x005cULL] == 0U &&
             regs[phy + 0x0060ULL] == 0U && regs[phy + 0x0064ULL] == 0U) &&
            (regs[phy + 0x0c94ULL] == 0U && regs[phy + 0x0c64ULL] == 0U) &&
            (csiphy3TableWrites == 103U) &&
            (csiphy3IrqWrites == 11U);
        const bool rdi0SeqOk =
            (rdi0Cfg0Seq.size() >= 2U) &&
            (rdi0Cfg0Seq[rdi0Cfg0Seq.size() - 2U] == UINT32_C(0x002bf242)) &&
            (rdi0Cfg0Seq.back() == UINT32_C(0x802bf242));
        const bool csidVfeOk =
            (regs[b + TB376FC_CAM_CSID_CSI2_RX_CFG0] == TB376FC_CAM_CSID_RX_CFG0_PHY3_4L) &&
            (regs[b + TB376FC_CAM_CSID_CSI2_RX_CFG1] == TB376FC_CAM_CSID_RX_CFG1_ECC_EN) &&
            rdi0SeqOk &&
            (regs.find(b + TB376FC_CAM_CSID_RDI0_CFG1) == regs.end()) &&
            (regs[b + TB376FC_CAM_CSID_RDI0_TIMESTAMP_CFG] == UINT32_C(0x00000009)) &&
            ((regs[b + TB376FC_CAM_CSID_RDI0_FMT_MEAS_CFG] & TB376FC_CAM_CSID_RDI0_FMT_MEAS_EN) ==
             TB376FC_CAM_CSID_RDI0_FMT_MEAS_EN) &&
            (regs[b + TB376FC_CAM_CSID_REG_UPDATE_CMD] == TB376FC_CAM_CSID_RDI0_RUP_AUP_MASK) &&
            ((regs[b + TB376FC_CAM_CSID_BUF_DONE_IRQ_MASK] & TB376FC_CAM_VFE_WM0_BUF_DONE_BIT) != 0U) &&
            (regs[b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0] == TB376FC_CAM_OV13B10_WM0_IMG_CFG0) &&
            (regs[b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2] == TB376FC_CAM_OV13B10_STRIDE_BYTES) &&
            (regs[b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PER] == 0U) &&
            (regs[b + TB376FC_CAM_VFE_WM0_IRQ_SUBS_PAT] == 1U) &&
            (regs[b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_CFG] == 1U) &&
            (regs[b + TB376FC_CAM_VFE_WM0_MMU_PREFETCH_MAX] == 0xffffffffU) &&
            (regs[b + TB376FC_CAM_VFE_WM0_SYS_CACHE_CFG] == TB376FC_CAM_VFE_WM0_SYS_CACHE_VAL) &&
            (regs[b + TB376FC_CAM_VFE_WM0_CFG] == 1U) &&
            (regs[b + TB376FC_CAM_CSID_CTRL] == 0U) &&
            (tpgWriteCount == 0U);
        if (!clocksOk || !phyOk || !csidVfeOk || !ov13SwResetSeen || !ov13ContClkSeen ||
            !ov13ConfigBeforeCsiphyOk || !ov13OnlyStreamOnAfterArm) {
            return;
        }
        ov13StaleIrqsClearedBeforeStream =
            (injectStickyPhantomBufDone || regs[b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] == 0U) &&
            (regs[b + TB376FC_CAM_CSID_RX_IRQ_STATUS] == 0U) &&
            (regs[b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] == 0U) &&
            (regs[b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0] == 0U);
        ov13ArmedBeforeStream = true;

        const int cb = findBoundSmmuCbForIfe();
        if (cb < 0) {
            return;
        }
        const uint64_t cbBase = TB376FC_CAM_APPS_SMMU_BASE +
                                ((static_cast<uint64_t>(smmuGlobalPages) + static_cast<uint64_t>(cb)) * smmuPageSize);
        if (injectSmmuFaultOnDma) {
            regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x402U;
            regs[b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] |= TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            return;
        }

        const uint64_t baseIova64 =
            (static_cast<uint64_t>(regs[b + TB376FC_CAM_VFE_WM0_IMAGE_ADDR]) << TB376FC_CAM_VFE_WM0_ADDR_SHIFT) |
            (static_cast<uint64_t>(regs[b + TB376FC_CAM_VFE_WM0_ADDR_LSB]) & 0xffULL);
        const uint64_t frameIncrBytes =
            static_cast<uint64_t>(regs[b + TB376FC_CAM_VFE_WM0_FRAME_INCR]) << TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        if (baseIova64 >= UINT64_C(0x100000000) || frameIncrBytes != TB376FC_CAM_OV13B10_FRAME_BYTES) {
            regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x402U;
            return;
        }
        const uint32_t baseIova = static_cast<uint32_t>(baseIova64);
        const uint32_t frameBytes = TB376FC_CAM_OV13B10_FRAME_BYTES;
        const uint32_t stride = TB376FC_CAM_OV13B10_STRIDE_BYTES;
        const uint32_t activeLine = TB376FC_CAM_OV13B10_ACTIVE_LINE_B;

        /* Walk 3-level 4K LPAE for EVERY page of the 15.66 MiB frame (leaving 4B/line stride pad 0!) */
        for (uint32_t off = 0U; off < frameBytes; off += 4096U) {
            uint64_t pa = 0ULL;
            if (!translateIova3Level(static_cast<uint32_t>(cb), baseIova + off, &pa)) {
                regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x402U;
                return;
            }
            uint8_t *dst = resolveHostDmaPtr(pa);
            if (!dst) {
                regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x404U;
                return;
            }
            const uint32_t chunk = ((frameBytes - off) < 4096U) ? (frameBytes - off) : 4096U;
            for (uint32_t k = 0U; k < chunk; ++k) {
                const uint32_t pos = off + k;
                const uint32_t colByte = pos % stride;
                if (colByte >= activeLine) {
                    dst[k] = 0x00U; /* 16-byte stride alignment padding (4 bytes/row) */
                    continue;
                }
                const uint32_t grpByte = colByte % 5U;
                if (ov13ColorBarOn) {
                    const uint32_t bar = (colByte * 8U) / activeLine; /* 0..7 */
                    dst[k] = (grpByte < 4U)
                        ? static_cast<uint8_t>(16U + (bar * 32U)) /* 10-bit = 64..960 */
                        : static_cast<uint8_t>(0x00U);
                } else {
                    const uint32_t row = pos / stride;
                    dst[k] = (grpByte < 4U)
                        ? static_cast<uint8_t>(40U + ((row + colByte) & 0x3fU))
                        : static_cast<uint8_t>(0xaaU);
                }
            }
        }
        regs[phy + TB376FC_CAM_CSIPHY_REG_STATUS_0]     = 0x0000001fU;
        regs[phy + TB376FC_CAM_CSIPHY_REG_STATUS_1]     = 0x00000001U;
        regs[phy + TB376FC_CAM_CSIPHY_REG_STATUS_2]     = 0x000000ddU;
        regs[b + TB376FC_CAM_CSID_RX_IRQ_STATUS]        = 0x000000ffU;
        regs[b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]      = 0x00611dd8U; /* includes CAMIF_EOF (BIT 3) */
        regs[b + TB376FC_CAM_CSID_RDI0_FMT_MEAS1]       =
            (TB376FC_CAM_OV13B10_HEIGHT_PX << 16) | TB376FC_CAM_OV13B10_ACTIVE_LINE_B;
        regs[b + TB376FC_CAM_CSID_RDI0_FMT_MEAS2]       =
            (TB376FC_CAM_OV13B10_HEIGHT_PX << 16) | TB376FC_CAM_OV13B10_ACTIVE_LINE_B;
        regs[b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0]     |= 0x00000002U;
        regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0]      = (baseIova + frameBytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS1]      = baseIova >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]      = (baseIova + frameBytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        regs[b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] |= TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
    }

    uint64_t readArmedWm0Iova() {
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        return (static_cast<uint64_t>(regs[b + TB376FC_CAM_VFE_WM0_IMAGE_ADDR]) << TB376FC_CAM_VFE_WM0_ADDR_SHIFT) |
               (static_cast<uint64_t>(regs[b + TB376FC_CAM_VFE_WM0_ADDR_LSB]) & 0xffULL);
    }

    void executeRingFrameDma() {
        if (injectDmaTimeout || !ringStreaming) {
            return;
        }
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        const int cb = findBoundSmmuCbForIfe();
        if (cb < 0) {
            return;
        }
        const uint64_t cbBase = TB376FC_CAM_APPS_SMMU_BASE +
                                ((static_cast<uint64_t>(smmuGlobalPages) + static_cast<uint64_t>(cb)) * smmuPageSize);

        const uint32_t nextFrameNum = ringFramesEmitted + 1U;
        if (ringInjectThermalAtFrame != 0U && nextFrameNum == ringInjectThermalAtFrame) {
            tsensTempDc = ringInjectThermalTempDc;
            const uint32_t code = (tsensTempDc < 0) ? 0U : static_cast<uint32_t>(tsensTempDc);
            regs[TB376FC_CAM_TSENS0_TM_BASE + TB376FC_CAM_TSENS_TM_SN_STATUS_OFF] =
                TB376FC_CAM_TSENS_SN_VALID_BIT | (code & 0xfffU);
        }
        if (ringInjectSleepAtFrame != 0U && nextFrameNum == ringInjectSleepAtFrame) {
            sleepReq = true;
            return;
        }
        if (injectSmmuFaultOnDma ||
            (ringInjectSmmuFaultAtFrame != 0U && nextFrameNum == ringInjectSmmuFaultAtFrame)) {
            regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x402U;
            regs[b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] |= TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            return;
        }

        const uint64_t frameIncrBytes =
            static_cast<uint64_t>(regs[b + TB376FC_CAM_VFE_WM0_FRAME_INCR]) << TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        const uint32_t stride = regs[b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2];
        if (regs[b + TB376FC_CAM_VFE_WM0_CFG] != 1U ||
            ringActiveSlotIova >= UINT64_C(0x100000000) ||
            frameIncrBytes == 0ULL || stride == 0U) {
            regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x402U;
            return;
        }

        const uint32_t baseIova   = static_cast<uint32_t>(ringActiveSlotIova);
        const uint32_t frameBytes = static_cast<uint32_t>(frameIncrBytes);

        /* Optional empty startup Frame 0 injection on Rear OV13B10 */
        if (ringSensorSlot == TB376FC_CAM_SLOT_REAR &&
            injectEmptyFrame0Eof &&
            ringEmptyFrame0Count == 0U) {
            ringEmptyFrame0Count += 1U;
            regs[b + TB376FC_CAM_CSID_RX_IRQ_STATUS]   = 0x000000ffU;
            regs[b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] |=
                (TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF | TB376FC_CAM_CSID_RDI0_IRQ_INPUT_EOF); /* CAMIF_EOF with 0 DDR bytes (SOF already fired/cleared) */
            regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0] = baseIova >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS1] = 0U;
            regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3] = baseIova >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            return;
        }

        uint32_t activeLine = stride;
        if (ringSensorSlot == TB376FC_CAM_SLOT_REAR) {
            activeLine = TB376FC_CAM_OV13B10_ACTIVE_LINE_B;
        } else if (ringSensorSlot == TB376FC_CAM_SLOT_FRONT) {
            activeLine = TB376FC_CAM_GC08A8_STRIDE_BYTES;
        } else {
            activeLine = TB376FC_CAM_TPG_STRIDE_BYTES;
        }

        ringFramesEmitted = nextFrameNum;
        const bool fullFill =
            (!ringFastIntermediateFill) ||
            (frameBytes <= 262144U) ||
            (ringFramesEmitted <= TB376FC_CAM_IPC_RING_SLOTS) ||
            (ringFramesEmitted == TB376FC_CAM_RING_SELFTEST_FRAMES);

        const uint32_t midOff = (frameBytes / 2U) & ~0xfffU;
        const uint32_t tailOff = (frameBytes > 8192U) ? ((frameBytes - 8192U) & ~0xfffU) : 0U;

        for (uint32_t off = 0U; off < frameBytes; off += 4096U) {
            if (!fullFill &&
                off >= 8192U &&
                (off < midOff || off >= midOff + 8192U) &&
                off < tailOff) {
                continue;
            }
            uint64_t pa = 0ULL;
            if (!translateIova3Level(static_cast<uint32_t>(cb), baseIova + off, &pa)) {
                regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x402U;
                return;
            }
            uint8_t *dst = resolveHostDmaPtr(pa);
            if (!dst) {
                regs[cbBase + TB376FC_CAM_SMMU_CB_FSR] = 0x404U;
                return;
            }
            const uint32_t chunk = ((frameBytes - off) < 4096U) ? (frameBytes - off) : 4096U;
            for (uint32_t k = 0U; k < chunk; ++k) {
                const uint32_t pos = off + k;
                const uint32_t colByte = pos % stride;
                if (colByte >= activeLine) {
                    dst[k] = 0x00U;
                    continue;
                }
                const uint32_t grpByte = colByte % 5U;
                const uint32_t row = pos / stride;
                const uint32_t seqBias = (ringFramesEmitted * 7U) & 0x3fU;
                dst[k] = (grpByte < 4U)
                    ? static_cast<uint8_t>(24U + ((row + colByte + seqBias) & 0x7fU))
                    : static_cast<uint8_t>(0x55U ^ (ringFramesEmitted & 0xffU));
            }
        }

        if (ringSensorSlot == TB376FC_CAM_SLOT_TPG) {
            regs[TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_TOP_IRQ_STATUS] = 0x00000002U;
        }
        regs[b + TB376FC_CAM_CSID_RX_IRQ_STATUS]        = 0x000000ffU;
        regs[b + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     |= TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
        regs[b + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0]     |= 0x00000002U;
        regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS0]      = (baseIova + frameBytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS1]      = baseIova >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        regs[b + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]      = (baseIova + frameBytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        regs[b + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] |= TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
    }

    void executeCciWriteQueue(uint32_t master) {
        const uint64_t b = TB376FC_CAM_CCI0_BASE;
        const auto &fifo = cciWriteFifo[master];
        uint8_t sid7 = 0U;
        bool sawReport = false;
        bool sawUnlock = false;
        bool nack = false;
        for (uint32_t w : fifo) {
            const uint32_t op = w & 0xfU;
            if (op == TB376FC_CAM_CCI_CMD_SET_PARAM) {
                sid7 = static_cast<uint8_t>((w >> 4) & 0x7fU);
            } else if (op == TB376FC_CAM_CCI_CMD_WRITE) {
                const uint32_t len = (w >> 4) & 0xfU;
                const uint8_t regHi = static_cast<uint8_t>((w >> 8) & 0xffU);
                const uint8_t regLo = static_cast<uint8_t>((w >> 16) & 0xffU);
                const uint8_t val8  = static_cast<uint8_t>((w >> 24) & 0xffU);
                const uint16_t reg16 = static_cast<uint16_t>((static_cast<uint16_t>(regHi) << 8) | regLo);
                if (master == 0U && sid7 == TB376FC_CAM_VCM_GT9772_SID7) {
                    if (!vcmPresent || (len != 2U && len != 3U)) {
                        nack = true;
                        break;
                    }
                    if (len == 2U) {
                        vcmI2cLog.push_back({ regHi, static_cast<uint16_t>(regLo) });
                    } else {
                        const uint16_t dac16 = static_cast<uint16_t>((static_cast<uint16_t>(regLo) << 8) | val8);
                        vcmI2cLog.push_back({ regHi, dac16 });
                        if (regHi == TB376FC_CAM_VCM_GT9772_REG_DAC) {
                            vcmLastDac = static_cast<uint16_t>(dac16 & 0x03ffU);
                        }
                    }
                    continue;
                }
                if (len != 3U) {
                    nack = true;
                    break;
                }
                if (master == 1U && frontGc08Present && sid7 == TB376FC_CAM_FRONT_GC08A8_SID7) {
                    if (injectNextGc08WriteNack) {
                        injectNextGc08WriteNack = false;
                        nack = true;
                        break;
                    }
                    gc08I2cLog.push_back({ reg16, val8 });
                    if (reg16 == TB376FC_CAM_FRONT_GC08A8_REG_CBAR) {
                        gc08ColorBarOn = (val8 != 0U);
                    } else if (reg16 == TB376FC_CAM_FRONT_GC08A8_REG_STREAM) {
                        if (val8 == 1U) {
                            gc08Streaming = true;
                            if (continuousRingMode) {
                                ringStreaming = true;
                                ringSensorSlot = TB376FC_CAM_SLOT_FRONT;
                                ringFrameElapsedMs = 0U;
                                ringFramesEmitted = 0U;
                                ringShadowSlotIova = readArmedWm0Iova();
                                ringActiveSlotIova = ringShadowSlotIova;
                            } else {
                                executePhase2BGc08a8Dma();
                            }
                        } else if (val8 == 0U) {
                            gc08Streaming = false;
                            if (continuousRingMode) {
                                ringStreaming = false;
                            }
                        }
                    }
                } else if (master == 0U && rearPresent && sid7 == TB376FC_CAM_REAR_OV13B10_SID7) {
                    ov13I2cLog.push_back({ reg16, val8 });
                    if (reg16 != TB376FC_CAM_REAR_OV13B10_REG_STREAM && !ov13Streaming) {
                        if (csiphy3WriteCount != 0U) {
                            ov13ConfigBeforeCsiphyOk = false;
                            ov13OnlyStreamOnAfterArm = false;
                        }
                    }
                    if (reg16 == TB376FC_CAM_REAR_OV13B10_REG_SW_RST && val8 == 1U) {
                        ov13SwResetSeen = true;
                    } else if (reg16 == TB376FC_CAM_REAR_OV13B10_REG_MIPI00) {
                        ov13ContClkSeen = (val8 == TB376FC_CAM_REAR_OV13B10_MIPI_CONT);
                    } else if (reg16 == TB376FC_CAM_REAR_OV13B10_REG_CBAR) {
                        ov13ColorBarOn = (val8 == TB376FC_CAM_REAR_OV13B10_CBAR_ON);
                    } else if (reg16 == TB376FC_CAM_REAR_OV13B10_REG_STREAM) {
                        if (val8 == 1U) {
                            ov13Streaming = true;
                            ov13StreamElapsedMs = 0U;
                            ov13FrameDelivered = false;
                            if (continuousRingMode) {
                                ringStreaming = true;
                                ringSensorSlot = TB376FC_CAM_SLOT_REAR;
                                ringFrameElapsedMs = 0U;
                                ringFramesEmitted = 0U;
                                ringEmptyFrame0Count = 0U;
                                ringShadowSlotIova = readArmedWm0Iova();
                                ringActiveSlotIova = ringShadowSlotIova;
                            } else if (ov13DelayedFrameMs == 0U) {
                                executePhase2BOv13b10Dma();
                                ov13FrameDelivered = true;
                            } else {
                                const uint64_t ib = TB376FC_CAM_IFELITE0_BASE;
                                const uint32_t baseAddr =
                                    TB376FC_CAM_SMMU_IOVA_BASE >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
                                regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS0] = baseAddr;
                                regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS1] = 0U;
                                regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3] = baseAddr;
                            }
                        } else if (val8 == 0U) {
                            ov13Streaming = false;
                            if (continuousRingMode) {
                                ringStreaming = false;
                            }
                        }
                    }
                } else {
                    nack = true;
                    break;
                }
            } else if (op == TB376FC_CAM_CCI_CMD_REPORT) {
                if ((w & UINT32_C(0x300)) == UINT32_C(0x300)) {
                    sawReport = true;
                    if (sawUnlock) {
                        cciReportBeforeUnlockOk = false;
                    }
                }
            } else if (op == TB376FC_CAM_CCI_CMD_UNLOCK) {
                sawUnlock = true;
                if (!sawReport) {
                    cciReportBeforeUnlockOk = false;
                }
            }
        }
        cciWriteFifo[master].clear();
        regs[b + TB376FC_CAM_CCI_Q_CUR_WORD_CNT(master, 0U)] = 0U;

        if (nack) {
            regs[b + TB376FC_CAM_CCI_IRQ_STATUS_1] |=
                (master == 0U) ? TB376FC_CAM_CCI_IRQ1_M0_NACK : TB376FC_CAM_CCI_IRQ1_M1_NACK;
        } else if (sawReport) {
            regs[b + TB376FC_CAM_CCI_IRQ_STATUS_0] |=
                (master == 0U) ? TB376FC_CAM_CCI_IRQ0_M0_Q0_REP_DONE : TB376FC_CAM_CCI_IRQ0_M1_Q0_REP_DONE;
        }
    }

    int onRead32(uint64_t pa, uint32_t *outVal) {
        if (tb376fc_cam_is_forbidden_pa(pa, 4ULL)) {
            forbiddenPaAttempts += 1U;
            return -1;
        }
        if (pa >= TB376FC_CAM_IFELITE0_BASE && pa < TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_IFELITE0_SIZE) {
            ifeAccessCount += 1U;
        }
        if (pa == TB376FC_CAM_CSIPHY0_BASE + TB376FC_CAM_CSIPHY_REG_RESET_STATUS ||
            pa == TB376FC_CAM_CSIPHY3_BASE + TB376FC_CAM_CSIPHY_REG_RESET_STATUS) {
            csiphyResetStatusReads += 1U;
        }
        if (rpmhPendingComplPolls > 0U) {
            const uint64_t pendBase = TB376FC_CAM_RPMH_RSC_BASE + TB376FC_CAM_RPMH_TCS_OFFSET +
                                      (static_cast<uint64_t>(rpmhPendingTcs) * TB376FC_CAM_RPMH_TCS_DISTANCE);
            if (pa == pendBase + 0x28U) {
                rpmhPendingComplPolls -= 1U;
                if (rpmhPendingComplPolls == 0U) {
                    const uint64_t irqBase = TB376FC_CAM_RPMH_RSC_BASE + TB376FC_CAM_RPMH_TCS_OFFSET;
                    for (uint32_t c = 0U; c < 8U; ++c) {
                        if ((rpmhPendingCmdEn & (1U << c)) != 0U) {
                            regs[pendBase + (c * 0x18U) + TB376FC_CAM_RPMH_V3_CMD_STAT_OFF] =
                                TB376FC_CAM_RPMH_CMD_STAT_ISSUED | TB376FC_CAM_RPMH_CMD_STAT_COMPL;
                        }
                    }
                    regs[irqBase + 0x04ULL] |= (1U << rpmhPendingTcs);
                }
            }
        }
        nowNs += extraNsPerPoll;
        auto it = regs.find(pa);
        *outVal = (it != regs.end()) ? it->second : 0U;
        return 0;
    }

    int onWrite32(uint64_t pa, uint32_t val) {
        if (tb376fc_cam_is_forbidden_pa(pa, 4ULL)) {
            forbiddenPaAttempts += 1U;
            return -1;
        }
        if (pa >= TB376FC_CAM_IFELITE0_BASE && pa < TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_IFELITE0_SIZE) {
            ifeAccessCount += 1U;
        }
        if (pa >= TB376FC_CAM_TPG13_BASE && pa < TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG13_SIZE) {
            tpgWriteCount += 1U;
            if (forbidTpgWrites) {
                return -1;
            }
        }
        if (pa == TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RDI0_CFG0) {
            rdi0Cfg0Seq.push_back(val);
        }
        if (pa >= TB376FC_CAM_CSIPHY0_BASE && pa < TB376FC_CAM_CSIPHY0_BASE + TB376FC_CAM_CSIPHY0_SIZE) {
            csiphy0WriteCount += 1U;
            if (forbidCsiphyWrites) {
                return -1;
            }
            const uint32_t off = static_cast<uint32_t>(pa - TB376FC_CAM_CSIPHY0_BASE);
            csiphy0WriteSeq.push_back({ off, val });
            if (off < 0x1000U) {
                csiphy0TableWrites += 1U;
            } else if (off >= TB376FC_CAM_CSIPHY_REG_IRQ_FIRST && off < TB376FC_CAM_CSIPHY_REG_IRQ_FIRST + 44U && val != 0U) {
                csiphy0IrqWrites += 1U;
            } else if (off == TB376FC_CAM_CSIPHY_REG_RESET && val == TB376FC_CAM_CSIPHY_RESET_ENTER_VAL) {
                /* Live silicon proof: CSIPHY0 + 0x1058 (IRQ status0) stays 0x0, while
                 * status_regs_2_2_1+0x08 (+0x10fc) reads 0xdd (BIT(7)=0x80 set)! */
                regs[TB376FC_CAM_CSIPHY0_BASE + 0x1058ULL] = 0U;
                regs[TB376FC_CAM_CSIPHY0_BASE + TB376FC_CAM_CSIPHY_REG_RESET_STATUS] =
                    injectCsiphyResetFail ? 0x5dU : 0x000000ddU;
            }
        }
        if (pa >= TB376FC_CAM_CSIPHY3_BASE && pa < TB376FC_CAM_CSIPHY3_BASE + TB376FC_CAM_CSIPHY3_SIZE) {
            csiphy3WriteCount += 1U;
            if (forbidCsiphyWrites) {
                return -1;
            }
            const uint32_t off = static_cast<uint32_t>(pa - TB376FC_CAM_CSIPHY3_BASE);
            csiphy3WriteSeq.push_back({ off, val });
            if (off < 0x1000U) {
                csiphy3TableWrites += 1U;
            } else if (off >= TB376FC_CAM_CSIPHY_REG_IRQ_FIRST && off < TB376FC_CAM_CSIPHY_REG_IRQ_FIRST + 44U && val != 0U) {
                csiphy3IrqWrites += 1U;
            } else if (off == TB376FC_CAM_CSIPHY_REG_RESET && val == TB376FC_CAM_CSIPHY_RESET_ENTER_VAL) {
                regs[TB376FC_CAM_CSIPHY3_BASE + 0x1058ULL] = 0U;
                regs[TB376FC_CAM_CSIPHY3_BASE + TB376FC_CAM_CSIPHY_REG_RESET_STATUS] =
                    injectCsiphyResetFail ? 0x5dU : 0x000000ddU;
            }
        }
        /* Detect any illegal Stage-2 CBAR.TYPE=0 write from NS-EL1 */
        {
            const uint64_t gr1 = TB376FC_CAM_APPS_SMMU_BASE + smmuPageSize;
            if (pa >= gr1 + TB376FC_CAM_SMMU_GR1_CBAR_BASE &&
                pa < gr1 + TB376FC_CAM_SMMU_GR1_CBAR_BASE + (4ULL * smmuNumCb)) {
                if ((val & TB376FC_CAM_SMMU_CBAR_TYPE_MASK) == 0U) {
                    cbarZeroWriteDetected = true;
                }
            }
        }
        regs[pa] = val;

        /* Simulate CBCR CLK_OFF mirror (bit 31 = !bit 0) for GCC, MCLKCC, CAMCC */
        if (pa == TB376FC_CAM_MCLKCC_BASE + TB376FC_CAM_MCLK0_CBCR ||
            pa == TB376FC_CAM_MCLKCC_BASE + TB376FC_CAM_MCLK1_CBCR ||
            (pa >= TB376FC_CAM_GCC_CAM_WIN_BASE && pa < TB376FC_CAM_GCC_CAM_WIN_BASE + TB376FC_CAM_GCC_CAM_WIN_SIZE) ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CORE_AHB_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_PROBE_KEEP0_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_PROBE_KEEP1_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TOP_FAST_AHB_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CAM_TOP_AHB_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_PROBE_KEEP2_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_PROBE_KEEP3_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CCI0_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSI0PHYTIMER_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSIPHY0_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSI3PHYTIMER_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSIPHY3_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSID_CSIPHY_RX_CB ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CAMNOC_RT_IFEL_CB ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_CSID_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_CPHY_CBCR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_AHB_CBCR) {
            if ((val & TB376FC_CAM_CBCR_CLK_ENABLE) != 0U) {
                if (injectIfeAhbClkFail &&
                    pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_AHB_CBCR) {
                    regs[pa] = val | TB376FC_CAM_CBCR_CLK_OFF;
                } else {
                    regs[pa] = val & ~TB376FC_CAM_CBCR_CLK_OFF;
                }
            } else {
                regs[pa] = val | TB376FC_CAM_CBCR_CLK_OFF;
                if (pa == TB376FC_CAM_MCLKCC_BASE + TB376FC_CAM_MCLK0_CBCR) mclk0OffCount++;
                if (pa == TB376FC_CAM_MCLKCC_BASE + TB376FC_CAM_MCLK1_CBCR) mclk1OffCount++;
            }
        }

        /* Simulate RCG2 CMD_UPDATE self-clear */
        if (pa == TB376FC_CAM_MCLKCC_BASE + TB376FC_CAM_MCLK0_CMD_RCGR ||
            pa == TB376FC_CAM_MCLKCC_BASE + TB376FC_CAM_MCLK1_CMD_RCGR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_SLOW_AHB_RCGR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_FAST_AHB_RCGR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CCI0_RCGR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSI0PHYTIMER_RCGR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSI3PHYTIMER_RCGR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_RCGR ||
            pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_IFE_LITE_CSID_RCGR) {
            regs[pa] = val & ~TB376FC_CAM_RCG_CMD_UPDATE;
        }

        /* Simulate PLL0 lock detect */
        if (pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_PLL0_MODE ||
            pa == TB376FC_CAM_MCLKCC_BASE + TB376FC_CAM_MCLKCC_PLL0_MODE) {
            if ((val & TB376FC_CAM_PLL_MODE_RESET_N) != 0U) {
                regs[pa] = val | TB376FC_CAM_PLL_MODE_LOCK_DET;
            }
        }

        /* Simulate CAM_CRM SW DRV0 hardware FSM clock switch (VCD 7 cphy_rx & node 0 camnoc_rt_axi) */
        if (pa == TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF) {
            const uint32_t ol = val & 0x7U;
            regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_CURR_OL_OFF] = ol;
            uint32_t cfgRcgr = 0U;
            if (ol == 1U) cfgRcgr = 0x00000108U;      /* 266.7 MHz */
            else if (ol == 2U) cfgRcgr = 0x00000105U; /* 400 MHz */
            else if (ol == 3U) cfgRcgr = 0x00000104U; /* 480 MHz */
            regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CPHY_RX_RCGR + 4ULL] = cfgRcgr;
        } else if (pa == TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF) {
            const uint32_t mhz = val & 0x3fffU;
            const bool trig = (val & UINT32_C(0x80000000)) != 0U && (val & UINT32_C(0x20000000)) != 0U;
            uint32_t cfgRcgr = 0U;
            if (trig && mhz >= 200U) cfgRcgr = 0x00000205U; /* 200 MHz (PLL0_OUT_EVEN 600 / 3) */
            regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CAMNOC_RT_AXI_RCGR + 4ULL] = cfgRcgr;
        }

        /* Simulate Titan Top GDSC PWR_ON */
        if (pa == TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_GDSCR) {
            const bool collapse = (val & TB376FC_CAM_GDSCR_SW_COLLAPSE) != 0U;
            if (collapse) {
                regs[pa] = val & ~TB376FC_CAM_GDSCR_PWR_ON;
                regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_CFG_GDSC] = 0U;
            } else {
                regs[pa] = val | TB376FC_CAM_GDSCR_PWR_ON;
                regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_TITAN_TOP_CFG_GDSC] = TB376FC_CAM_GDSCR_PWR_ON;
            }
        }

        /* Simulate RPMh Active TCS trigger & DRV_IRQ_STATUS/CLEAR */
        const uint64_t rpmhIrqBase = TB376FC_CAM_RPMH_RSC_BASE + TB376FC_CAM_RPMH_TCS_OFFSET;
        if (pa == rpmhIrqBase + 0x08ULL) {
            regs[rpmhIrqBase + 0x04ULL] &= ~val;
        }
        for (uint32_t t = 0U; t < TB376FC_CAM_RPMH_ACTIVE_TCS_COUNT; ++t) {
            const uint64_t tcsBase = rpmhIrqBase + (static_cast<uint64_t>(t) * TB376FC_CAM_RPMH_TCS_DISTANCE);
            if (pa == tcsBase + 0x24U && (val & TB376FC_CAM_RPMH_TCS_CTRL_TRIGGER) == 0U &&
                rpmhPendingComplPolls > 0U && t == rpmhPendingTcs) {
                rpmhEarlyTeardownDetected += 1U;
            }
            if (pa == tcsBase + 0x24U && (val & TB376FC_CAM_RPMH_TCS_CTRL_TRIGGER) != 0U) {
                const uint32_t cmdEn = regs[tcsBase + 0x2cU];
                uint32_t batchCnt = 0U;
                rpmhLastTcs = t;
                for (uint32_t c = 0U; c < 8U; ++c) {
                    if ((cmdEn & (1U << c)) != 0U) {
                        const uint32_t addr = regs[tcsBase + (c * 0x18U) + 0x38U];
                        const uint32_t data = regs[tcsBase + (c * 0x18U) + 0x3cU];
                        rpmhLog.push_back({ addr, data });
                        batchCnt += 1U;
                        regs[tcsBase + (c * 0x18U) + TB376FC_CAM_RPMH_V3_CMD_STAT_OFF] =
                            (delayRpmhComplPolls > 0U)
                                ? 0U
                                : (TB376FC_CAM_RPMH_CMD_STAT_ISSUED | TB376FC_CAM_RPMH_CMD_STAT_COMPL);
                        const uint32_t rbase = addr & ~0xffU;
                        if (rbase == TB376FC_CAM_VRM_ADDR_LDOB2_SHARED ||
                            rbase == TB376FC_CAM_VRM_ADDR_LDOB4_SHARED) {
                            ldob2Or4Writes += 1U;
                        }
                    }
                }
                rpmhBatchSizes.push_back(batchCnt);
                regs[tcsBase + 0x28U] = 0x1U; /* idle (may still have pending delayed VRM compl!) */
                if (delayRpmhComplPolls > 0U) {
                    rpmhPendingComplPolls = delayRpmhComplPolls;
                    rpmhPendingTcs = t;
                    rpmhPendingCmdEn = cmdEn;
                } else {
                    regs[rpmhIrqBase + 0x04ULL] |= (1U << t);
                }
            }
        }

        /* Simulate CCI0 reset, FIFO load, queue start, IRQ clear */
        const uint64_t cci = TB376FC_CAM_CCI0_BASE;
        if (pa == cci + TB376FC_CAM_CCI_RESET_CMD) {
            regs[cci + TB376FC_CAM_CCI_IRQ_STATUS_0] |= TB376FC_CAM_CCI_IRQ0_RST_DONE;
        } else if (pa == cci + TB376FC_CAM_CCI_IRQ_CLEAR_0) {
            regs[cci + TB376FC_CAM_CCI_IRQ_STATUS_0] &= ~val;
        } else if (pa == cci + TB376FC_CAM_CCI_IRQ_CLEAR_1) {
            regs[cci + TB376FC_CAM_CCI_IRQ_STATUS_1] &= ~val;
        } else if (pa == cci + TB376FC_CAM_CCI_Q_LOAD_DATA(0U, 0U)) {
            cciWriteFifo[0].push_back(val);
            regs[cci + TB376FC_CAM_CCI_Q_CUR_WORD_CNT(0U, 0U)] = static_cast<uint32_t>(cciWriteFifo[0].size());
        } else if (pa == cci + TB376FC_CAM_CCI_Q_LOAD_DATA(1U, 0U)) {
            cciWriteFifo[1].push_back(val);
            regs[cci + TB376FC_CAM_CCI_Q_CUR_WORD_CNT(1U, 0U)] = static_cast<uint32_t>(cciWriteFifo[1].size());
        } else if (pa == cci + TB376FC_CAM_CCI_Q_LOAD_DATA(0U, 1U)) {
            cciFifo[0].push_back(val);
            regs[cci + TB376FC_CAM_CCI_Q_CUR_WORD_CNT(0U, 1U)] = static_cast<uint32_t>(cciFifo[0].size());
        } else if (pa == cci + TB376FC_CAM_CCI_Q_LOAD_DATA(1U, 1U)) {
            cciFifo[1].push_back(val);
            regs[cci + TB376FC_CAM_CCI_Q_CUR_WORD_CNT(1U, 1U)] = static_cast<uint32_t>(cciFifo[1].size());
        } else if (pa == cci + TB376FC_CAM_CCI_QUEUE_START) {
            if ((val & (1U << 0)) != 0U) executeCciWriteQueue(0U);
            if ((val & (1U << 1)) != 0U) executeCciQueue(0U);
            if ((val & (1U << 2)) != 0U) executeCciWriteQueue(1U);
            if ((val & (1U << 3)) != 0U) executeCciQueue(1U);
        }

        /* Simulate CSID-Lite0 reset done, VFE-Lite0 global reset, & BUF_DONE / Bus-WR clear */
        if (pa == TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_GLOBAL_RESET_CMD && (val & 1U) != 0U) {
            vfeGlobalResetCount += 1U;
            regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_BUS_VIOL_STATUS] = 0U;
            regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_BUS_IMG_VIOL_STATUS] = 0U;
        } else if (pa == TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RST_STROBES) {
            csidRstStrobeCount += 1U;
            regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_TOP_IRQ_STATUS] |= 0x1U;
        } else if (pa == TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_TOP_IRQ_CLEAR) {
            regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_TOP_IRQ_STATUS] &= ~val;
        } else if (pa == TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR) {
            if (!injectStickyPhantomBufDone) {
                regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] &= ~val;
            }
        } else if (pa == TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_IRQ_CMD) {
            /* Real Titan 975 silicon: CSID_IRQ_CMD=1 applies whatever is latched in sticky *_IRQ_CLEAR! */
            if (simulateStickyCsidClear && (val & 1U) != 0U) {
                const uint64_t ib = TB376FC_CAM_IFELITE0_BASE;
                regs[ib + TB376FC_CAM_CSID_TOP_IRQ_STATUS]  &= ~regs[ib + TB376FC_CAM_CSID_TOP_IRQ_CLEAR];
                regs[ib + TB376FC_CAM_CSID_RX_IRQ_STATUS]   &= ~regs[ib + TB376FC_CAM_CSID_RX_IRQ_CLEAR];
                regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] &= ~regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR];
            }
        } else if (pa == TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_REG_UPDATE_CMD) {
            ov13RupAupCount += 1U;
            if (continuousRingMode) {
                ringShadowSlotIova = readArmedWm0Iova();
            }
            if (injectVbiSofOnRup) {
                injectVbiSofOnRup = false;
                const uint64_t ib = TB376FC_CAM_IFELITE0_BASE;
                regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] |= TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
                regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS0]  = injectVbiSofWma0;
                regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]  = injectVbiSofWma3;
            }
            if (injectStickyPhantomBufDone) {
                const uint32_t baseAddr = TB376FC_CAM_SMMU_IOVA_BASE >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
                regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_ADDR_STATUS0] = baseAddr;
                regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_ADDR_STATUS1] = 0U;
                regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_ADDR_STATUS3] = baseAddr;
                regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] =
                    TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            }
        } else if (pa == TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RX_IRQ_CLEAR) {
            regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RX_IRQ_STATUS] &= ~val;
        } else if (pa == TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RDI0_IRQ_CLEAR) {
            regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] &= ~val;
        } else if (pa == TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0) {
            regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0] &= ~val;
        }

        /* Simulate SMMU CB_FSR W1C (preserving QSMMU-500 bit 10 FSR_FORMAT = 0x400) */
        if (pa >= TB376FC_CAM_APPS_SMMU_BASE + (smmuGlobalPages * smmuPageSize) &&
            pa < TB376FC_CAM_APPS_SMMU_BASE + TB376FC_CAM_APPS_SMMU_SIZE) {
            const uint64_t rel = pa - TB376FC_CAM_APPS_SMMU_BASE;
            if ((rel % smmuPageSize) == TB376FC_CAM_SMMU_CB_FSR) {
                regs[pa] = 0x400U;
            }
        }

        /* Simulate TPG13 (tpg104) reset + exact TWO-STROBE TOP_CLEAR handshake (0x10 -> 0x00 -> IRQ BIT(1) -> clear -> 0x10) */
        if (pa == TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_TOP_IRQ_CLEAR) {
            regs[TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_TOP_IRQ_STATUS] &= ~val;
            if (tpgStrobePhase == 2U && (val & TB376FC_CAM_TPG_IRQ_DONE_BIT) != 0U) {
                tpgStrobePhase = 3U;
            }
        } else if (pa == TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_TOP_CLEAR) {
            tpgTopClearSeq.push_back(val);
            if ((val & 0x1U) != 0U) {
                tpgStrobePhase = 0U;
                regs[TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_TOP_IRQ_STATUS] |= 0x1U;
            } else if ((val & TB376FC_CAM_TPG_TOP_CLEAR_EN_BIT) != 0U) {
                if (tpgStrobePhase == 0U) {
                    tpgStrobePhase = 1U;
                } else if (tpgStrobePhase == 3U) {
                    tpgStrobePhase = 4U;
                    if (continuousRingMode) {
                        ringStreaming = true;
                        ringSensorSlot = TB376FC_CAM_SLOT_TPG;
                        ringFrameElapsedMs = 0U;
                        ringFramesEmitted = 0U;
                        ringShadowSlotIova = readArmedWm0Iova();
                        ringActiveSlotIova = ringShadowSlotIova;
                    } else {
                        executeTpgDma();
                    }
                }
            } else if (val == 0U && tpgStrobePhase == 1U) {
                tpgStrobePhase = 2U;
                regs[TB376FC_CAM_TPG13_BASE + TB376FC_CAM_TPG_TOP_IRQ_STATUS] |= TB376FC_CAM_TPG_IRQ_DONE_BIT;
            } else if (val == 0U && tpgStrobePhase == 4U && continuousRingMode) {
                ringStreaming = false;
            }
        }
        return 0;
    }
};

int mockRead32(void *c, uint64_t pa, uint32_t *out) { return static_cast<MockCamHw *>(c)->onRead32(pa, out); }
int mockWrite32(void *c, uint64_t pa, uint32_t val) { return static_cast<MockCamHw *>(c)->onWrite32(pa, val); }
void mockBarrier(void *) {}
void mockUdelay(void *c, uint32_t us) {
    MockCamHw *hw = static_cast<MockCamHw *>(c);
    hw->udelayCalls += 1U;
    if (hw->advanceTimeOnSleep) hw->nowNs += static_cast<uint64_t>(us) * 1000ULL;
    if (hw->delayedDrainSteps > 0U) {
        hw->delayedDrainSteps -= 1U;
        if (hw->delayedDrainSteps == 0U) {
            const uint64_t ib = TB376FC_CAM_IFELITE0_BASE;
            hw->regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = hw->delayedDrainEndAddr;
            if (hw->delayedDrainSetBd) {
                hw->regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] |= TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            }
            hw->regs[ib + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0]     |= 0x1U;
        }
    }
}
void mockMsleep(void *c, uint32_t ms) {
    MockCamHw *hw = static_cast<MockCamHw *>(c);
    if (hw->advanceTimeOnSleep) hw->nowNs += static_cast<uint64_t>(ms) * 1000000ULL;
    if (hw->continuousRingMode && hw->ringStreaming) {
        if (hw->ringFrameElapsedMs == 0U) {
            hw->ringActiveSlotIova = hw->ringShadowSlotIova;
        }
        hw->ringFrameElapsedMs += ms;
        if (hw->ringFrameElapsedMs >= hw->ringFramePeriodMs) {
            hw->ringFrameElapsedMs = 0U;
            hw->executeRingFrameDma();
        } else if (hw->ringSensorSlot != TB376FC_CAM_SLOT_TPG) {
            hw->regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] |=
                TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
            hw->ringSofCount += 1U;
        }
        return;
    }
    if (hw->ov13Streaming && hw->ov13DelayedFrameMs > 0U && !hw->ov13FrameDelivered) {
        hw->ov13StreamElapsedMs += ms;
        const uint64_t ib = TB376FC_CAM_IFELITE0_BASE;
        if (hw->injectEmptyFrame0Eof && hw->ov13RupAupCount < 2U) {
            if (hw->ov13StreamElapsedMs >= (hw->ov13DelayedFrameMs / 2U)) {
                /* Simulate empty startup Frame 0 firing CAMIF_EOF with 0 pixels in DDR! */
                hw->regs[ib + TB376FC_CAM_CSID_RX_IRQ_STATUS]   = 0x000000ffU;
                hw->regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = 0x00001218U;
            }
        } else if (hw->ov13StreamElapsedMs >= hw->ov13DelayedFrameMs) {
            hw->executePhase2BOv13b10Dma();
            hw->ov13FrameDelivered = true;
        } else if (hw->ov13StreamElapsedMs >= (hw->ov13DelayedFrameMs / 2U)) {
            /* Mid-frame state: CAMIF_SOF active, partial WM0 advance (< end), CAMIF_EOF still 0! */
            hw->regs[ib + TB376FC_CAM_CSID_RX_IRQ_STATUS]   = 0x000000ffU;
            hw->regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = 0x00611dd0U;
            hw->regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3] =
                (TB376FC_CAM_SMMU_IOVA_BASE >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT) + 0x5000U;
        }
    }
}
uint64_t mockNowNs(void *c) { return static_cast<MockCamHw *>(c)->nowNs; }
void mockCache(void *, void *, size_t) {}
void mockCacheInval(void *c, void *, size_t) {
    MockCamHw *hw = static_cast<MockCamHw *>(c);
    const uint64_t ib = TB376FC_CAM_IFELITE0_BASE;
    hw->cacheInvalCalls += 1U;
    hw->cacheInvalLastWma3 = hw->regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3];
    hw->cacheInvalLastBdSt = hw->regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS];
}
bool mockSleepReq(void *c) { return static_cast<MockCamHw *>(c)->sleepReq; }
void mockCheckpoint(void *c, uint32_t step, uint32_t val) {
    static_cast<MockCamHw *>(c)->checkpointLog.push_back({ step, val });
}

Tb376fcCamHwOps makeOps(MockCamHw *hw) {
    Tb376fcCamHwOps ops{};
    ops.ctx             = hw;
    ops.read32          = mockRead32;
    ops.write32         = mockWrite32;
    ops.barrier         = mockBarrier;
    ops.udelay          = mockUdelay;
    ops.msleep          = mockMsleep;
    ops.now_ns          = mockNowNs;
    ops.cache_clean     = mockCache;
    ops.cache_inval     = mockCacheInval;
    ops.sleep_requested = mockSleepReq;
    ops.checkpoint      = mockCheckpoint;
    return ops;
}

void testSuite1FirewallsAndBootArgs() {
    /* Boot-arg staging: 0=OFF (default), 1=PHASE1, 2=PHASE2A, 3=PHASE1_ASYNC, 4=PHASE2B, 5=PHASE2B_REAR, unknown=OFF */
    CHECK(tb376fc_cam_parse_boot_mode(0U) == TB376FC_CAM_MODE_OFF);
    CHECK(tb376fc_cam_parse_boot_mode(1U) == TB376FC_CAM_MODE_PHASE1);
    CHECK(tb376fc_cam_parse_boot_mode(2U) == TB376FC_CAM_MODE_PHASE2A);
    CHECK(tb376fc_cam_parse_boot_mode(3U) == TB376FC_CAM_MODE_PHASE1_ASYNC);
    CHECK(tb376fc_cam_parse_boot_mode(4U) == TB376FC_CAM_MODE_PHASE2B);
    CHECK(tb376fc_cam_parse_boot_mode(5U) == TB376FC_CAM_MODE_PHASE2B_REAR);
    CHECK(tb376fc_cam_parse_boot_mode(6U) == TB376FC_CAM_MODE_RING_SELFTEST);
    CHECK(tb376fc_cam_parse_boot_mode(7U) == TB376FC_CAM_MODE_SERVICE);
    CHECK(tb376fc_cam_parse_boot_mode(8U) == TB376FC_CAM_MODE_OFF);
    CHECK(tb376fc_cam_parse_boot_mode(0xffffffffU) == TB376FC_CAM_MODE_OFF);

    /* Forbidden physical addresses */
    CHECK(tb376fc_cam_is_forbidden_pa(0x0ac7b000ULL, 0ULL));                /* 0 bytes */
    CHECK(tb376fc_cam_is_forbidden_pa(UINT64_MAX - 2ULL, 8ULL));            /* wraparound */
    CHECK(tb376fc_cam_is_forbidden_pa(0x00001000ULL, 4ULL));                /* < PA_MIN */
    CHECK(tb376fc_cam_is_forbidden_pa(0x1000000000ULL, 4096ULL));           /* > 36-bit */
    CHECK(tb376fc_cam_is_forbidden_pa(0x0f000000ULL, 4ULL));                /* TLMM gap */
    CHECK(tb376fc_cam_is_forbidden_pa(0x0f0ffffcULL, 4ULL));                /* TLMM gap end */
    CHECK(tb376fc_cam_is_forbidden_pa(0x0f0ff000ULL, 0x2000ULL));           /* crosses TLMM gap */
    CHECK(tb376fc_cam_is_forbidden_pa(0x0c500000ULL, 4ULL));                /* SPMI write aperture */
    CHECK(tb376fc_cam_is_forbidden_pa(0x94f00000ULL, 0x800000ULL));         /* camera_region */
    CHECK(tb376fc_cam_is_forbidden_pa(0x95700000ULL, 0x800000ULL));         /* camera_2_region */
    CHECK(tb376fc_cam_is_forbidden_pa(0xfc800000ULL, 0x800000ULL));         /* disp_rdump */
    CHECK(tb376fc_cam_is_forbidden_pa(0x9f4110000ULL, 4096ULL));            /* high-DRAM tail */

    /* Allowed camera MMIO & High DRAM */
    CHECK(!tb376fc_cam_is_forbidden_pa(0x00126000ULL, 0x1000ULL));
    CHECK(!tb376fc_cam_is_forbidden_pa(0x01760000ULL, 0x6000ULL));
    CHECK(!tb376fc_cam_is_forbidden_pa(0x0ac7b000ULL, 0x1000ULL));
    CHECK(!tb376fc_cam_is_forbidden_pa(0x0ad6d000ULL, 0x3000ULL));
    CHECK(!tb376fc_cam_is_forbidden_pa(0x0ad8b000ULL, 0x1000ULL));
    CHECK(!tb376fc_cam_is_forbidden_pa(0x0ada9000ULL, 0x2000ULL)); /* CSIPHY0 */
    CHECK(!tb376fc_cam_is_forbidden_pa(0x0adaf000ULL, 0x2000ULL)); /* CSIPHY3 */
    CHECK(!tb376fc_cam_is_forbidden_pa(0x0ade0000ULL, 0x20000ULL));
    CHECK(!tb376fc_cam_is_forbidden_pa(0x0f103000ULL, 8ULL));
    CHECK(!tb376fc_cam_is_forbidden_pa(0x0f14a000ULL, 8ULL));
    CHECK(!tb376fc_cam_is_forbidden_pa(0x15000000ULL, 0x100000ULL));
    CHECK(!tb376fc_cam_is_forbidden_pa(0x880000000ULL, 0x100000ULL));

    /* Reserved & non-camera GPIOs strictly blocked; 10 camera GPIOs allowed */
    static const uint32_t kReserved[7] = { 4U, 5U, 6U, 7U, 54U, 82U, 83U };
    for (uint32_t g : kReserved) {
        CHECK(tb376fc_cam_is_reserved_gpio(g));
        CHECK(!tb376fc_cam_is_allowed_gpio(g));
    }
    CHECK(!tb376fc_cam_is_allowed_gpio(2U));   /* Display BL_EN */
    CHECK(!tb376fc_cam_is_allowed_gpio(10U));  /* Touch VEEN */
    CHECK(!tb376fc_cam_is_allowed_gpio(11U));  /* Touch VDDP */
    CHECK(!tb376fc_cam_is_allowed_gpio(14U));  /* Touch RESET */
    CHECK(!tb376fc_cam_is_allowed_gpio(58U));  /* Touch VDDI */
    CHECK(!tb376fc_cam_is_allowed_gpio(176U)); /* Touch IRQ */

    static const uint32_t kAllowed[10] = { 3U, 28U, 59U, 64U, 65U, 70U, 71U, 72U, 73U, 74U };
    for (uint32_t g : kAllowed) {
        CHECK(!tb376fc_cam_is_reserved_gpio(g));
        CHECK(tb376fc_cam_is_allowed_gpio(g));
    }

    /* TLMM RMW preserves BIT(12) on non-EGPIO pins, claims qcom,apps BIT(12)=1 on GPIO 3 EGPIO, & blocks reserved */
    MockCamHw hw;
    hw.initDefaults();
    Tb376fcCamHwOps ops = makeOps(&hw);
    CHECK(tb376fc_cam_gpio_config(&ops, 54U, 0U, 0U, true, false, 1U) == TB376FC_CAM_ERR_FORBIDDEN_GPIO);
    CHECK(tb376fc_cam_gpio_set(&ops, 4U, 1U) == TB376FC_CAM_ERR_FORBIDDEN_GPIO);
    CHECK(tb376fc_cam_gpio_config(&ops, TB376FC_CAM_GPIO_REAR_VANA, 0U, 0U, true, false, 1U) == TB376FC_CAM_OK);
    const uint64_t g74Cfg = TB376FC_CAM_TLMM_SAFE_BASE + (74ULL * TB376FC_CAM_TLMM_GPIO_STRIDE);
    CHECK((hw.regs[g74Cfg] & (1U << 12)) != 0U); /* bit 12 preserved! */
    const uint64_t g3Cfg = TB376FC_CAM_TLMM_SAFE_BASE + (3ULL * TB376FC_CAM_TLMM_GPIO_STRIDE);
    CHECK((hw.regs[g3Cfg] & TB376FC_CAM_TLMM_CFG_EGPIO_PRESENT) != 0U);
    CHECK((hw.regs[g3Cfg] & TB376FC_CAM_TLMM_CFG_EGPIO_ENABLE) == 0U); /* simulated ADSP remote ownership */
    CHECK(tb376fc_cam_gpio_config(&ops, TB376FC_CAM_GPIO_FRONT_RST, 0U, 0U, true, false, 0U) == TB376FC_CAM_OK);
    CHECK((hw.regs[g3Cfg] & TB376FC_CAM_TLMM_CFG_EGPIO_PRESENT) != 0U);
    CHECK((hw.regs[g3Cfg] & TB376FC_CAM_TLMM_CFG_EGPIO_ENABLE) != 0U); /* qcom,apps claimed! */
    uint32_t outRead = 0U;
    CHECK(tb376fc_cam_gpio_read_out(&ops, TB376FC_CAM_GPIO_REAR_VANA, &outRead) == TB376FC_CAM_OK);
    CHECK(outRead == 1U);
}

void testSuite2RailsFlashThermalWatchdog() {
    MockCamHw hw;
    hw.initDefaults();
    Tb376fcCamHwOps ops = makeOps(&hw);
    Tb376fcCamRailState rails{};

    /* Shared rails ldob2 & ldob4 MUST NEVER be disabled or written via RPMh */
    CHECK(tb376fc_cam_rpmh_validate_write(TB376FC_CAM_VRM_ADDR_LDOB2_SHARED + 4U, 0U) == TB376FC_CAM_ERR_FORBIDDEN_RAIL);
    CHECK(tb376fc_cam_rpmh_validate_write(TB376FC_CAM_VRM_ADDR_LDOB2_SHARED + 4U, 1U) == TB376FC_CAM_ERR_FORBIDDEN_RAIL);
    CHECK(tb376fc_cam_rpmh_validate_write(TB376FC_CAM_VRM_ADDR_LDOB4_SHARED + 4U, 0U) == TB376FC_CAM_ERR_FORBIDDEN_RAIL);
    CHECK(tb376fc_cam_rpmh_validate_write(TB376FC_CAM_VRM_ADDR_LDOB4_SHARED + 4U, 1U) == TB376FC_CAM_ERR_FORBIDDEN_RAIL);
    CHECK(tb376fc_cam_rpmh_validate_write(TB376FC_CAM_ARC_ADDR_MMCX_LVL, 0U) == TB376FC_CAM_ERR_FORBIDDEN_RAIL);
    CHECK(tb376fc_cam_rpmh_validate_write(TB376FC_CAM_ARC_ADDR_MXC_LVL, 0U) == TB376FC_CAM_ERR_FORBIDDEN_RAIL);
    CHECK(tb376fc_cam_rpmh_validate_write(TB376FC_CAM_BCM_ADDR_MM0, 0U) == TB376FC_CAM_ERR_FORBIDDEN_RAIL);
    CHECK(tb376fc_cam_rpmh_validate_write(TB376FC_CAM_VRM_ADDR_LDOG1, 2500U) == TB376FC_CAM_ERR_FORBIDDEN_RAIL);
    CHECK(tb376fc_cam_rpmh_validate_write(TB376FC_CAM_VRM_ADDR_LDOD3, 1800U) == TB376FC_CAM_ERR_FORBIDDEN_RAIL);

    CHECK(tb376fc_cam_rail_set(&ops, &rails, TB376FC_CAM_RAIL_LDOB2, false) == TB376FC_CAM_ERR_FORBIDDEN_RAIL);
    CHECK(tb376fc_cam_rail_set(&ops, &rails, TB376FC_CAM_RAIL_LDOB4, false) == TB376FC_CAM_ERR_FORBIDDEN_RAIL);
    CHECK(rails.shared_rail_rejects == 2U);
    CHECK(tb376fc_cam_rail_set(&ops, &rails, TB376FC_CAM_RAIL_LDOB2, true) == TB376FC_CAM_OK);
    CHECK(tb376fc_cam_rail_set(&ops, &rails, TB376FC_CAM_RAIL_LDOB4, true) == TB376FC_CAM_OK);
    CHECK(hw.rpmhLog.empty()); /* ZERO RPMh writes to shared rails! */

    /* Refcounted dedicated ldog1 (Rear + Front cam_vio): exact 2-phase stock VRM enable ([VOLT,MODE] -> [EN=1]) */
    CHECK(tb376fc_cam_rail_set(&ops, &rails, TB376FC_CAM_RAIL_LDOG1, true) == TB376FC_CAM_OK);
    CHECK(rails.ldog1_refs == 1U);
    const size_t afterFirstOn = hw.rpmhLog.size();
    CHECK(afterFirstOn == 3U);
    CHECK(hw.rpmhBatchSizes.size() == 2U && hw.rpmhBatchSizes[0] == 2U && hw.rpmhBatchSizes[1] == 1U);
    CHECK(hw.rpmhLog[0].addr == TB376FC_CAM_VRM_ADDR_LDOG1 + TB376FC_CAM_VRM_REG_VOLTAGE &&
          hw.rpmhLog[0].data == TB376FC_CAM_VRM_MV_VIO);
    CHECK(hw.rpmhLog[1].addr == TB376FC_CAM_VRM_ADDR_LDOG1 + TB376FC_CAM_VRM_REG_MODE &&
          hw.rpmhLog[1].data == TB376FC_CAM_VRM_MODE_HPM);
    CHECK(hw.rpmhLog[2].addr == TB376FC_CAM_VRM_ADDR_LDOG1 + TB376FC_CAM_VRM_REG_ENABLE &&
          hw.rpmhLog[2].data == 1U);
    CHECK(tb376fc_cam_rail_set(&ops, &rails, TB376FC_CAM_RAIL_LDOG1, true) == TB376FC_CAM_OK);
    CHECK(rails.ldog1_refs == 2U);
    CHECK(hw.rpmhLog.size() == afterFirstOn); /* refcount++ without redundant RPMh */
    CHECK(tb376fc_cam_rail_set(&ops, &rails, TB376FC_CAM_RAIL_LDOG1, false) == TB376FC_CAM_OK);
    CHECK(rails.ldog1_refs == 1U);
    CHECK(hw.rpmhLog.size() == afterFirstOn); /* still held by second consumer */
    CHECK(tb376fc_cam_rail_set(&ops, &rails, TB376FC_CAM_RAIL_LDOG1, false) == TB376FC_CAM_OK);
    CHECK(rails.ldog1_refs == 0U);
    CHECK(hw.rpmhLog.size() == afterFirstOn + 1U);
    CHECK(hw.rpmhLog.back().addr == TB376FC_CAM_VRM_ADDR_LDOG1 + TB376FC_CAM_VRM_REG_ENABLE);
    CHECK(hw.rpmhLog.back().data == 0U);

    /* Cold LDOD1 (qcom,init-voltage=1800mV -> 1210mV) with busy TCS 0 + delayed VRM completion:
     *   - MUST skip busy TCS 0 (TRIGGER=1) and pick TCS 1!
     *   - MUST NOT tear down TCS early while CMD_STAT==0 & DRV_IRQ_STATUS==0!
     *   - MUST send [0x41000=1210, 0x41008=7] FIRST while disabled, then [0x41004=1]! */
    {
        MockCamHw hw2;
        hw2.injectBusyTcs0 = true;
        hw2.delayRpmhComplPolls = 4U;
        hw2.initDefaults();
        Tb376fcCamHwOps ops2 = makeOps(&hw2);
        Tb376fcCamRailState rails2{};
        CHECK(tb376fc_cam_rail_set(&ops2, &rails2, TB376FC_CAM_RAIL_LDOD1, true) == TB376FC_CAM_OK);
        CHECK(rails2.ldod1_on == 1U);
        CHECK(hw2.rpmhLastTcs == 1U);
        CHECK(hw2.rpmhEarlyTeardownDetected == 0U);
        CHECK(hw2.rpmhBatchSizes.size() == 2U && hw2.rpmhBatchSizes[0] == 2U && hw2.rpmhBatchSizes[1] == 1U);
        CHECK(hw2.rpmhLog.size() == 3U &&
              hw2.rpmhLog[0].addr == TB376FC_CAM_VRM_ADDR_LDOD1 + TB376FC_CAM_VRM_REG_VOLTAGE &&
              hw2.rpmhLog[0].data == TB376FC_CAM_VRM_MV_VDIG &&
              hw2.rpmhLog[1].addr == TB376FC_CAM_VRM_ADDR_LDOD1 + TB376FC_CAM_VRM_REG_MODE &&
              hw2.rpmhLog[1].data == TB376FC_CAM_VRM_MODE_HPM &&
              hw2.rpmhLog[2].addr == TB376FC_CAM_VRM_ADDR_LDOD1 + TB376FC_CAM_VRM_REG_ENABLE &&
              hw2.rpmhLog[2].data == 1U);
        const uint32_t rdiag = tb376fc_cam_last_rpmh_diag();
        CHECK(((rdiag >> 28) & 0xfU) == 1U);     /* chose TCS 1 */
        CHECK(((rdiag >> 27) & 0x1U) == 1U);     /* DRV_IRQ_STATUS confirmed! */
        CHECK(((rdiag >> 24) & 0x7U) == 1U);     /* complCnt == 1 on ENABLE batch */
        CHECK((rdiag & 0x00ffffffU) == (TB376FC_CAM_VRM_ADDR_LDOD1 + TB376FC_CAM_VRM_REG_ENABLE));
    }

    /* Flash LED pmxr2230_flash@ee00 permanently locked OFF (0 mA) */
    CHECK(tb376fc_cam_flash_set_current_ma(&rails, 0U) == TB376FC_CAM_OK);
    CHECK(tb376fc_cam_flash_set_current_ma(&rails, 1U) == TB376FC_CAM_ERR_FLASH_LOCKED);
    CHECK(tb376fc_cam_flash_set_current_ma(&rails, 500U) == TB376FC_CAM_ERR_FLASH_LOCKED);
    CHECK(rails.flash_current_ma == 0U);
    CHECK(rails.flash_lockout_rejects == 2U);

    /* 2 s Watchdog boundary */
    CHECK(!tb376fc_cam_watchdog_expired(1000ULL, 1000ULL + TB376FC_CAM_WATCHDOG_NS - 1ULL));
    CHECK(tb376fc_cam_watchdog_expired(1000ULL, 1000ULL + TB376FC_CAM_WATCHDOG_NS));
    CHECK(tb376fc_cam_watchdog_expired(1000ULL, 1000ULL + TB376FC_CAM_WATCHDOG_NS + 500000ULL));
    CHECK(!tb376fc_cam_watchdog_expired(5000ULL, 4000ULL));

    /* TSENS v2 12-bit signed decode & 55.0 degC cutoff */
    int32_t dc = 0;
    CHECK(tb376fc_cam_tsens_decode_sn(TB376FC_CAM_TSENS_SN_VALID_BIT | 350U, &dc) == TB376FC_CAM_OK && dc == 350);
    CHECK(tb376fc_cam_tsens_decode_sn(TB376FC_CAM_TSENS_SN_VALID_BIT | 0xf9cU, &dc) == TB376FC_CAM_OK && dc == -100);
    CHECK(tb376fc_cam_tsens_decode_sn(350U, &dc) != TB376FC_CAM_OK); /* valid bit 21 clear */

    hw.setTsensTemp(770); /* 77.0 degC active SpringBoard die Tj -> allowed */
    CHECK(tb376fc_cam_check_thermal_guard(&ops, &dc) == TB376FC_CAM_OK && dc == 770);
    hw.setTsensTemp(949); /* 94.9 degC -> allowed (warn >= 85.0, hard cutoff >= 95.0) */
    CHECK(tb376fc_cam_check_thermal_guard(&ops, &dc) == TB376FC_CAM_OK && dc == 949);
    hw.setTsensTemp(950); /* 95.0 degC -> cutoff! */
    CHECK(tb376fc_cam_check_thermal_guard(&ops, &dc) == TB376FC_CAM_ERR_THERMAL && dc == 950);
    hw.setTsensTemp(983);
    CHECK(tb376fc_cam_check_thermal_guard(&ops, &dc) == TB376FC_CAM_ERR_THERMAL && dc == 983);
}

void testSuite3Phase1ProbeAndFallback() {
    /* 3A: Primary path — Rear Q-Tech OV13B10 (0x0D42) + Front O-Film OV08F10 (0x0846) */
    {
        MockCamHw hw;
        hw.rearPresent = true;
        hw.rearId = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.simulateStickyCsidClear = true;
        hw.frontOv08Present = true;
        hw.frontGc08Present = false;
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase1Result res{};

        const int rc = tb376fc_cam_run_phase1_probe(&ops, &rails, &res);
        CHECK(rc == TB376FC_CAM_OK);
        CHECK(res.rear_found && res.rear_chip_id == TB376FC_CAM_REAR_OV13B10_ID_QTECH);
        CHECK(res.front_found && res.front_chip_id == TB376FC_CAM_FRONT_OV08F10_ID_EXP);
        CHECK(res.front_source == TB376FC_CAM_FRONT_OV08F10);
        CHECK(!res.front_fallback_used);
        CHECK(!res.thermal_tripped && !res.watchdog_tripped);
        CHECK(res.shutdown.all_off);
        CHECK(res.shutdown.gpio74_low && res.shutdown.gpio59_low &&
              res.shutdown.gpio28_low && res.shutdown.gpio3_low);
        CHECK(res.shutdown.mclk0_off && res.shutdown.mclk1_off && res.shutdown.gdsc_collapsed);
        CHECK(res.shutdown.dedicated_rails_off && res.shutdown.shared_rails_untouched &&
              res.shutdown.flash_locked_off);
        CHECK(hw.ldob2Or4Writes == 0U);
        CHECK(hw.forbiddenPaAttempts == 0U);
    }

    /* 3B: Dual-source fallback — Rear TXD OV13B10 (0x0D43) + Front OV08F10 NACK -> GC08A8 (0x08A8) */
    {
        MockCamHw hw;
        hw.rearPresent = true;
        hw.rearId = TB376FC_CAM_REAR_OV13B10_ID_TXD;
        hw.frontOv08Present = false;
        hw.frontGc08Present = true;
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase1Result res{};

        const int rc = tb376fc_cam_run_phase1_probe(&ops, &rails, &res);
        CHECK(rc == TB376FC_CAM_OK);
        CHECK(res.rear_found && res.rear_chip_id == TB376FC_CAM_REAR_OV13B10_ID_TXD);
        CHECK(res.front_found && res.front_chip_id == TB376FC_CAM_FRONT_GC08A8_ID_EXP);
        CHECK(res.front_source == TB376FC_CAM_FRONT_GC08A8);
        CHECK(res.front_fallback_used);
        CHECK(res.shutdown.all_off);
        CHECK(hw.ldob2Or4Writes == 0U);
        /* Verify MCLK PLL0 TEST_CTL_U == 1 (cambistmclkcc-tuna.ko) & full P1A/cam=3 checkpoint trace! */
        CHECK(hw.regs[TB376FC_CAM_MCLKCC_BASE + TB376FC_CAM_MCLKCC_PLL0_TEST_CTL_U] == 1U);
        static const uint32_t kExpP1ASteps[16] = {
            1U, 2U, 10U, 11U, 12U, 13U, 20U, 21U, 22U, 23U, 30U, 31U, 32U, 33U, 34U, 40U
        };
        CHECK(hw.checkpointLog.size() == 16U);
        for (uint32_t s = 0U; s < 16U && s < hw.checkpointLog.size(); ++s) {
            CHECK(hw.checkpointLog[s].first == kExpP1ASteps[s]);
        }
        /* Checkpoint 22 logs GPIO 3 CFG before LDOD1: verify EGPIO_ENABLE BIT(12)=1 (qcom,apps)! */
        CHECK(hw.checkpointLog.size() >= 9U &&
              (hw.checkpointLog[8].second & TB376FC_CAM_TLMM_CFG_EGPIO_ENABLE) != 0U);
        /* Checkpoint 13 logs Rear chip ID, Checkpoint 33 logs Front GC08A8 chip ID */
        CHECK(hw.checkpointLog.size() >= 14U &&
              hw.checkpointLog[5].second == TB376FC_CAM_REAR_OV13B10_ID_TXD &&
              hw.checkpointLog[13].second == TB376FC_CAM_FRONT_GC08A8_ID_EXP);
    }

    /* 3C: Thermal cutoff (96.0 degC) aborts Phase 1 & still passes full shutdown audit */
    {
        MockCamHw hw;
        hw.tsensTempDc = 960;
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase1Result res{};

        const int rc = tb376fc_cam_run_phase1_probe(&ops, &rails, &res);
        CHECK(rc == TB376FC_CAM_ERR_THERMAL);
        CHECK(res.thermal_tripped && res.peak_temp_dc == 960);
        CHECK(!res.rear_found && !res.front_found);
        CHECK(res.shutdown.all_off);
        CHECK(hw.ldob2Or4Writes == 0U);
    }

    /* 3D: 2 s Watchdog abort & S2Idle sleep abort both force full shutdown audit */
    {
        MockCamHw hw;
        hw.extraNsPerPoll = 100000000ULL; /* fast-forward simulated clock past 2 s */
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase1Result res{};

        const int rc = tb376fc_cam_run_phase1_probe(&ops, &rails, &res);
        CHECK(rc == TB376FC_CAM_ERR_WATCHDOG);
        CHECK(res.watchdog_tripped);
        CHECK(res.shutdown.all_off);
    }
    {
        MockCamHw hw;
        hw.sleepReq = true;
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase1Result res{};

        const int rc = tb376fc_cam_run_phase1_probe(&ops, &rails, &res);
        CHECK(rc == TB376FC_CAM_ERR_SLEEP_ABORT);
        CHECK(res.shutdown.all_off);
    }
}

void testSuite4Phase2ASmmuAndTpgDma() {
    /* 4A: SMMU CB exclusion table strictly blocks {0,2,3,10,11,12,13,82} + out-of-range */
    static const uint32_t kExcluded[8] = { 0U, 2U, 3U, 10U, 11U, 12U, 13U, 82U };
    for (uint32_t cb : kExcluded) {
        CHECK(tb376fc_cam_smmu_is_excluded_cb(cb, 2U, 84U));
    }
    CHECK(tb376fc_cam_smmu_is_excluded_cb(1U, 2U, 84U));  /* < num_s2_cb */
    CHECK(tb376fc_cam_smmu_is_excluded_cb(84U, 2U, 84U)); /* >= num_cb */
    CHECK(!tb376fc_cam_smmu_is_excluded_cb(81U, 2U, 84U));
    CHECK(!tb376fc_cam_smmu_is_excluded_cb(83U, 2U, 84U));

    std::vector<uint8_t> ptPool(TB376FC_CAM_SMMU_PT_POOL_BYTES, 0U);
    std::vector<uint8_t> dmaBuf(TB376FC_CAM_TPG_ALLOC_BYTES, 0U);
    const uint64_t ptPoolPa = 0x880100000ULL;
    const uint64_t dmaBufPa = 0x880200000ULL;

    /* 4B: End-to-end Phase 2A TPG13 -> CSID-Lite0 / IFE-Lite0 RDI DMA via dynamic CB81 */
    {
        MockCamHw hw;
        hw.ptPoolVa    = ptPool.data();
        hw.ptPoolPa    = ptPoolPa;
        hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa    = dmaBuf.data();
        hw.dmaBufPa    = dmaBufPa;
        hw.dmaBufBytes = dmaBuf.size();
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2AResult res{};

        const int rc = tb376fc_cam_run_phase2a_tpg(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, dmaBuf.size(),
            &res);
        CHECK(rc == TB376FC_CAM_OK);
        CHECK(res.smmu.cb_index == 81); /* CB83 faulted, CB82 Touch-excluded -> picks CB81! */
        CHECK(res.smmu.smr_slot == 2);  /* slots 0 & 1 occupied */
        CHECK(!res.smmu.valid);         /* cleanly unbound after capture */
        CHECK(res.smmu_fsr_clean);
        CHECK((res.smmu.cb_fsr & TB376FC_CAM_SMMU_CB_FSR_FAULT_MASK) == 0U);
        CHECK(res.tpg_hw_ver == 0x01040000U);
        CHECK(res.csid_hw_ver == 0x09750000U);
        CHECK(res.vfe_hw_ver == 0x09750100U);
        CHECK(res.wm0_addr_status ==
              ((TB376FC_CAM_SMMU_IOVA_BASE + TB376FC_CAM_TPG_FRAME_BYTES) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT));
        CHECK(res.csid_buf_done_irq == TB376FC_CAM_VFE_WM0_BUF_DONE_BIT);
        CHECK(res.frame.total_bytes == TB376FC_CAM_TPG_FRAME_BYTES);
        CHECK(res.frame.nonzero_bytes == TB376FC_CAM_TPG_FRAME_BYTES);
        CHECK(res.frame.crc32 != 0U);
        for (uint32_t bin = 0U; bin < 8U; ++bin) {
            CHECK(res.frame.hist8[bin] == (TB376FC_CAM_TPG_FRAME_BYTES / 8U));
        }

        /* Verify binary-verified Titan 975 CSID-Lite0 / VFE-Lite0 / TPG13 registers (camera.ko) */
        const uint64_t b = TB376FC_CAM_IFELITE0_BASE;
        const uint64_t t = TB376FC_CAM_TPG13_BASE;
        CHECK(hw.regs[b + TB376FC_CAM_CSID_CSI2_RX_CFG0] == UINT32_C(0x18032103));
        CHECK(hw.regs[b + TB376FC_CAM_CSID_CSI2_RX_CFG1] == TB376FC_CAM_CSID_RX_CFG1_ECC_EN);
        CHECK(hw.rdi0Cfg0Seq.size() == 2U &&
              hw.rdi0Cfg0Seq[0] == UINT32_C(0x002bf240) &&
              hw.rdi0Cfg0Seq[1] == UINT32_C(0x802bf240));
        CHECK(hw.regs.find(b + TB376FC_CAM_CSID_RDI0_CFG1) == hw.regs.end());
        CHECK(hw.regs[b + TB376FC_CAM_CSID_RDI0_TIMESTAMP_CFG] == UINT32_C(0x00000009));
        CHECK(hw.regs[b + TB376FC_CAM_CSID_REG_UPDATE_CMD] == UINT32_C(0x00100010));
        CHECK(hw.regs.find(b + 0x0520U) == hw.regs.end());
        CHECK(hw.regs.find(TB376FC_CAM_CPAS_TOP_BASE + TB376FC_CAM_CPAS_TPG_MUX_SEL) == hw.regs.end());
        CHECK(hw.regs[b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0] == UINT32_C(0x01e00032));
        CHECK(hw.regs[b + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2] == TB376FC_CAM_TPG_STRIDE_BYTES);
        CHECK(hw.regs[t + TB376FC_CAM_TPG_VC0_CFG0] == 0U);
        CHECK(hw.regs[t + TB376FC_CAM_TPG_VC0_COLOR_BARS_CFG] == TB376FC_CAM_TPG_VC0_CBAR_10BIT);
        CHECK(hw.regs[t + TB376FC_CAM_TPG_VC0_DT0_CFG2] == TB376FC_CAM_TPG_DT0_CFG2_RAW10_CBAR);
        CHECK(hw.regs.find(t + TB376FC_CAM_TPG_COLOR_BAR_CFG3) == hw.regs.end());
        /* Verify exact TPG13 two-strobe TOP_CLEAR sequence: reset(1), 0x10, 0x00, 0x10, stop(0) */
        CHECK(hw.tpgTopClearSeq.size() == 5U &&
              hw.tpgTopClearSeq[0] == 1U &&
              hw.tpgTopClearSeq[1] == 0x10U &&
              hw.tpgTopClearSeq[2] == 0U &&
              hw.tpgTopClearSeq[3] == 0x10U &&
              hw.tpgTopClearSeq[4] == 0U);
        /* Verify SM8735P Apps RSC DRV2 Active TCS clean teardown (TRIGGER=0, SYNC=0, CMD_EN=0, WAIT=0) */
        const uint64_t tcs0 = TB376FC_CAM_RPMH_RSC_BASE + TB376FC_CAM_RPMH_TCS_OFFSET;
        CHECK(hw.regs[tcs0 + 0x24U] == 0U && hw.regs[tcs0 + 0x2cU] == 0U && hw.regs[tcs0 + 0x20U] == 0U);

        /* Verify silicon-proven TCR2 (SEP=7<<15 | PASIZE=1) and clean unbind */
        const uint64_t cb81Base = TB376FC_CAM_APPS_SMMU_BASE + ((16ULL + 81ULL) * 4096ULL);
        CHECK(hw.regs[cb81Base + TB376FC_CAM_SMMU_CB_TCR] == TB376FC_CAM_SMMU_TCR_32BIT_4K);
        CHECK(hw.regs[cb81Base + TB376FC_CAM_SMMU_CB_TCR2] == TB376FC_CAM_SMMU_TCR2_36BIT_PA);
        CHECK(hw.regs[cb81Base + TB376FC_CAM_SMMU_CB_MAIR0] == TB376FC_CAM_SMMU_MAIR0_VAL);
        CHECK(hw.regs[cb81Base + TB376FC_CAM_SMMU_CB_SCTLR] == 0U); /* unbound! */
        /* Verify P2A checkpoints 1..9 emitted in order, live CAM_CRM/RCGR readbacks, & SW DRV0 votes released */
        CHECK(hw.checkpointLog.size() == 9U);
        for (uint32_t s = 0U; s < 9U && s < hw.checkpointLog.size(); ++s) {
            CHECK(hw.checkpointLog[s].first == (s + 1U));
        }
        CHECK(res.crm_en_rb == 1U && res.crm_ol_rb == 3U);
        CHECK(res.cphy_rcgr_rb == 0x104U && res.camnoc_rcgr_rb == 0x205U);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF] == TB376FC_CAM_CRMB_BW_ZERO_VOTE);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_SLEEP_OFF] == TB376FC_CAM_CRMB_BW_ZERO_VOTE);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_WAKE_OFF] == TB376FC_CAM_CRMB_BW_ZERO_VOTE);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF] == 0U);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_SLEEP_OFF] == 0U);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_WAKE_OFF] == 0U);
        CHECK(hw.regs.find(TB376FC_CAM_CRM_BASE + 0x008cULL) == hw.regs.end());
        CHECK(hw.regs.find(TB376FC_CAM_CRM_BASE + 0x00a0ULL) == hw.regs.end());
        CHECK(res.shutdown.all_off);
        CHECK(hw.ldob2Or4Writes == 0U);
        CHECK(hw.forbiddenPaAttempts == 0U);
    }

    /* 4C: Forbidden DMA PA rejection (camera_region, camera_2_region, disp_rdump) */
    {
        MockCamHw hw;
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2AResult res{};
        CHECK(tb376fc_cam_run_phase2a_tpg(
                  &ops, &rails, ptPool.data(), ptPoolPa, ptPool.size(),
                  dmaBuf.data(), 0x94f00000ULL, dmaBuf.size(), &res) == TB376FC_CAM_ERR_FORBIDDEN_PA);
        CHECK(tb376fc_cam_run_phase2a_tpg(
                  &ops, &rails, ptPool.data(), ptPoolPa, ptPool.size(),
                  dmaBuf.data(), 0x95700000ULL, dmaBuf.size(), &res) == TB376FC_CAM_ERR_FORBIDDEN_PA);
        CHECK(tb376fc_cam_run_phase2a_tpg(
                  &ops, &rails, ptPool.data(), ptPoolPa, ptPool.size(),
                  dmaBuf.data(), 0xfc800000ULL, dmaBuf.size(), &res) == TB376FC_CAM_ERR_FORBIDDEN_PA);
    }

    /* 4D: SMMU CB_FSR fault injection caught cleanly & full shutdown enforced */
    {
        MockCamHw hw;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.injectSmmuFaultOnDma = true;
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2AResult res{};
        const int rc = tb376fc_cam_run_phase2a_tpg(
            &ops, &rails, ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, dmaBuf.size(), &res);
        CHECK(rc == TB376FC_CAM_ERR_SMMU);
        CHECK(!res.smmu_fsr_clean);
        CHECK((res.smmu.cb_fsr & TB376FC_CAM_SMMU_CB_FSR_FAULT_MASK) != 0U);
        CHECK(res.shutdown.all_off);
    }

    /* 4E: Pre-GDSC thermal trip (95.5 degC) aborts BEFORE touching TPG13 MMIO! */
    {
        MockCamHw hw;
        hw.tsensTempDc = 955;
        hw.forbidTpgWrites = true;
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2AResult res{};
        const int rc = tb376fc_cam_run_phase2a_tpg(
            &ops, &rails, ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, dmaBuf.size(), &res);
        CHECK(rc == TB376FC_CAM_ERR_THERMAL);
        CHECK(res.thermal_tripped);
        CHECK(hw.tpgWriteCount == 0U && hw.ifeAccessCount == 0U); /* ZERO unpowered TPG13/IFE-Lite0 touches! */
        CHECK(hw.regs.find(TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF) == hw.regs.end());
        CHECK(hw.regs.find(TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF) == hw.regs.end());
        CHECK(res.shutdown.all_off);
    }

    /* 4F: Phase 2A DMA timeout populates full P2A-dbg register snapshot & passes shutdown audit */
    {
        MockCamHw hw;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.injectDmaTimeout = true;
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2AResult res{};
        const int rc = tb376fc_cam_run_phase2a_tpg(
            &ops, &rails, ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, dmaBuf.size(), &res);
        CHECK(rc == TB376FC_CAM_ERR_DMA_TIMEOUT);
        CHECK(res.tpg_irq_status == 0x00000002U);
        CHECK(res.csid_rx_irq == 0x00000001U);
        CHECK(res.csid_rdi0_irq == 0x00000008U);
        CHECK(res.vfe_bus_irq0 == 0x00000002U);
        CHECK(res.wm0_cfg_rb == 1U);
        CHECK(res.wm0_addr_rb == (TB376FC_CAM_SMMU_IOVA_BASE >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT));
        CHECK(res.wm0_addr_status == 0x00100000U);
        CHECK(res.wm0_fifo_cnt == 0x00000004U);
        CHECK(res.wm0_cur_addr == 0x00100100U);
        CHECK(!res.smmu.valid);
        CHECK(res.shutdown.all_off);
    }

    /* 4G: IFE-Lite0 AHB clock enable failure AFTER GDSC ON MUST NEVER touch unclocked IFE-Lite0/TPG13 MMIO! */
    {
        MockCamHw hw;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.injectIfeAhbClkFail = true;
        hw.forbidTpgWrites = true;
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2AResult res{};
        const int rc = tb376fc_cam_run_phase2a_tpg(
            &ops, &rails, ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, dmaBuf.size(), &res);
        CHECK(rc == TB376FC_CAM_ERR_CLOCK);
        CHECK(hw.ifeAccessCount == 0U);
        CHECK(hw.tpgWriteCount == 0U);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF] == TB376FC_CAM_CRMB_BW_ZERO_VOTE);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF] == 0U);
        CHECK(res.shutdown.all_off);
    }
}

void testSuite5Phase2BGc08a8LiveCapture() {
    /* 5A: CSIPHY v2.2.1 settle_cnt formula + 16K-aligned SG alloc + async post-USB-DBG delay + RAW10 stats */
    CHECK(TB376FC_CAM_GC08A8_ALLOC_PAGES == 2440U);
    CHECK((TB376FC_CAM_GC08A8_ALLOC_BYTES & 0x3fffU) == 0U); /* exact 16 KiB XNU kernel page multiple */
    CHECK(TB376FC_CAM_ASYNC_DELAY_MS == 16000U);
    CHECK(TB376FC_CAM_CHECKPOINT_FLUSH_MS == 40U);
    CHECK(TB376FC_CAM_P2B_CHECKPOINT_FLUSH_MS == 25U);
    CHECK(TB376FC_CAM_CSIPHY_REG_RESET_STATUS == UINT32_C(0x10fc));
    CHECK(TB376FC_CAM_CSIPHY_REG_RESET_STATUS == TB376FC_CAM_CSIPHY_REG_STATUS_2);
    CHECK(TB376FC_CAM_RPMH_ACTIVE_TCS_COUNT == 3U);
    CHECK(TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF == UINT32_C(0x01fc));
    CHECK(TB376FC_CAM_CRMC_CPHY_RX_SLEEP_OFF == UINT32_C(0x0200));
    CHECK(TB376FC_CAM_CRMC_CPHY_RX_WAKE_OFF == UINT32_C(0x0204));
    CHECK(TB376FC_CAM_CRMC_CPHY_RX_OL_400M == 2U);
    CHECK(TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF == UINT32_C(0x021c));
    CHECK(TB376FC_CAM_CRMB_CAMNOC_RT_SLEEP_OFF == UINT32_C(0x0220));
    CHECK(TB376FC_CAM_CRMB_CAMNOC_RT_WAKE_OFF == UINT32_C(0x0224));
    CHECK(TB376FC_CAM_CRMB_BW_200M_VOTE == UINT32_C(0xe00000c8));
    CHECK(TB376FC_CAM_CRMB_BW_ZERO_VOTE == UINT32_C(0xe0000000));
    CHECK(TB376FC_CAM_CRMC_CPHY_RX_CURR_OL_OFF == UINT32_C(0x34dc));
    CHECK(TB376FC_CAM_CRM_COMMON_EN_OFF == UINT32_C(0x4d0c));
    CHECK(tb376fc_cam_csiphy_calc_settle_cnt(TB376FC_CAM_CSIPHY0_TIMER_HZ, TB376FC_CAM_GC08A8_DATA_RATE_BPS) == 27U);
    CHECK(tb376fc_cam_csiphy_calc_settle_cnt(400000000ULL, 1120000000ULL) == 26U);
    CHECK(tb376fc_cam_csiphy_calc_settle_cnt(0ULL, 672000000ULL) == 0U);
    CHECK(tb376fc_cam_csiphy_calc_settle_cnt(400000000ULL, 0ULL) == 0U);
    {
        /* 4 pixels packed in 5 bytes: p0=100 (0x19<<2 | 0), p1=257 (0x40<<2 | 1), p2=514 (0x80<<2 | 2), p3=1023 (0xff<<2 | 3) */
        const uint8_t raw5[5] = { 0x19U, 0x40U, 0x80U, 0xffU, 0xe4U }; /* b4 = (3<<6)|(2<<4)|(1<<2)|0 = 0xe4 */
        Tb376fcCamRaw10Stats r10{};
        Tb376fcCamFrameStats fs{};
        tb376fc_cam_compute_raw10_stats(raw5, 4U, 1U, 5U, &r10);
        tb376fc_cam_compute_frame_stats(raw5, 5U, &fs);
        CHECK(r10.crc32 == fs.crc32);
        CHECK(r10.total_bytes == 5U && r10.nonzero_bytes == 5U);
        CHECK(r10.total_pixels == 4U && r10.nonzero_pixels == 4U);
        CHECK(r10.min_luma == 100U && r10.max_luma == 1023U);
        CHECK(r10.mean_luma == static_cast<uint16_t>((100U + 257U + 514U + 1023U) / 4U));
    }

    std::vector<uint8_t> ptPool(TB376FC_CAM_SMMU_PT_POOL_BYTES, 0U);
    std::vector<uint8_t> dmaBuf(TB376FC_CAM_GC08A8_ALLOC_BYTES, 0U);
    const uint64_t ptPoolPa = 0x880100000ULL;
    const uint64_t dmaBufPa = 0x881000000ULL;

    /* Construct non-contiguous scatter-gather 2,439 page PAs (reversed / strided 8 KiB) */
    std::vector<uint64_t> sgPagePas(TB376FC_CAM_GC08A8_ALLOC_PAGES, 0ULL);
    for (uint32_t p = 0U; p < TB376FC_CAM_GC08A8_ALLOC_PAGES; ++p) {
        const uint32_t rev = (TB376FC_CAM_GC08A8_ALLOC_PAGES - 1U) - p;
        sgPagePas[p] = 0x890000000ULL + (static_cast<uint64_t>(rev) * 8192ULL);
    }

    uint32_t cbarCrc32 = 0U;
    uint16_t cbarMeanLuma = 0U;

    /* 5B: End-to-end Phase 2B Front GC08A8 (tb376fc-cam=3, tb376fc-cam-cbar=1) with scatter-gather SMMU CB81 */
    {
        MockCamHw hw;
        hw.frontGc08Present = true;
        hw.ptPoolVa = ptPool.data();
        hw.ptPoolPa = ptPoolPa;
        hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data();
        hw.dmaBufPa = dmaBufPa;
        hw.dmaBufBytes = dmaBuf.size();
        for (uint32_t p = 0U; p < TB376FC_CAM_GC08A8_ALLOC_PAGES; ++p) {
            hw.sgPageMap[sgPagePas[p]] = dmaBuf.data() + (static_cast<size_t>(p) * 4096U);
        }
        hw.initDefaults();
        /* Stage-1 CBAR guard test: set CB81 orig_cbar=0 (Stage-2) to prove we program Stage-1 & NEVER write 0 on unbind! */
        const uint64_t gr1 = TB376FC_CAM_APPS_SMMU_BASE + hw.smmuPageSize;
        hw.regs[gr1 + TB376FC_CAM_SMMU_GR1_CBAR_BASE + (4ULL * 81ULL)] = 0U;

        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_gc08a8(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), 0ULL, sgPagePas.data(), dmaBuf.size(),
            true, &res);

        CHECK(rc == TB376FC_CAM_OK);
        CHECK(res.sensor_chip_id == TB376FC_CAM_FRONT_GC08A8_ID_EXP);
        CHECK(res.settle_cnt == TB376FC_CAM_GC08A8_SETTLE_CNT);
        CHECK(res.color_bar_enabled);
        CHECK(res.stream_on_sent && res.stream_off_sent);
        CHECK(hw.gc08ArmedBeforeStream);
        CHECK(!hw.gc08Streaming); /* STREAM_OFF executed cleanly! */
        CHECK(res.smmu.cb_index == 81);
        CHECK(!res.smmu.valid);
        CHECK(res.smmu_fsr_clean);
        CHECK(!hw.cbarZeroWriteDetected); /* Stage-1 CBAR guard NEVER wrote CBAR.TYPE=0! */
        CHECK(hw.regs[gr1 + TB376FC_CAM_SMMU_GR1_CBAR_BASE + (4ULL * 81ULL)] == TB376FC_CAM_SMMU_CBAR_MEMATTR_NORMAL);
        CHECK(hw.csiphy0TableWrites == 103U);
        CHECK(hw.csiphy0IrqWrites == 11U);
        CHECK(hw.tpgWriteCount == 0U); /* ZERO TPG13 writes in Phase 2B! */
        CHECK(hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_CSI2_RX_CFG0] == TB376FC_CAM_CSID_RX_CFG0_PHY0_4L);
        CHECK(hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0] == TB376FC_CAM_GC08A8_WM0_IMG_CFG0);
        CHECK(hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2] == TB376FC_CAM_GC08A8_STRIDE_BYTES);
        CHECK(hw.regs[TB376FC_CAM_CSIPHY0_BASE + TB376FC_CAM_CSIPHY_REG_RESET] == 1U); /* CSIPHY0 reset on teardown */

        /* Verify exact I2C write count & ordering: 265 init + 173 res0 + cbar(0x008c=1) + streamOn(0x0100=1) + streamOff(0x0100=0) = 441 */
        CHECK(res.i2c_writes_sent == 441U);
        CHECK(hw.gc08I2cLog.size() == 441U);
        CHECK(hw.gc08I2cLog[0].first == 0x031cU && hw.gc08I2cLog[0].second == 0x60U);
        CHECK(hw.gc08I2cLog[264].first == 0x047fU && hw.gc08I2cLog[264].second == 0x04U);
        CHECK(hw.gc08I2cLog[265].first == 0x031cU && hw.gc08I2cLog[265].second == 0x60U);
        CHECK(hw.gc08I2cLog[437].first == 0x0102U && hw.gc08I2cLog[437].second == 0x09U);
        CHECK(hw.gc08I2cLog[438].first == 0x008cU && hw.gc08I2cLog[438].second == 0x01U);
        CHECK(hw.gc08I2cLog[439].first == 0x0100U && hw.gc08I2cLog[439].second == 0x01U);
        CHECK(hw.gc08I2cLog[440].first == 0x0100U && hw.gc08I2cLog[440].second == 0x00U);

        /* Verify RAW10 frame stats & diagnostics */
        CHECK(res.frame.total_bytes == TB376FC_CAM_GC08A8_FRAME_BYTES);
        CHECK(res.frame.total_pixels == TB376FC_CAM_GC08A8_TOTAL_PIXELS);
        CHECK(res.frame.nonzero_pixels == TB376FC_CAM_GC08A8_TOTAL_PIXELS);
        CHECK(res.frame.min_luma == 64U && res.frame.max_luma == 960U);
        CHECK(res.frame.mean_luma >= 480U && res.frame.mean_luma <= 544U);
        CHECK(res.frame.crc32 != 0U);
        CHECK(res.wm0_addr_status ==
              ((TB376FC_CAM_SMMU_IOVA_BASE + TB376FC_CAM_GC08A8_FRAME_BYTES) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT));
        CHECK(res.csid_buf_done_irq == TB376FC_CAM_VFE_WM0_BUF_DONE_BIT);
        CHECK(res.csiphy_status[0] == 0x1fU && res.csid_rdi0_irq == 0x18U);
        CHECK(res.shutdown.all_off);
        CHECK(hw.ldob2Or4Writes == 0U);
        CHECK(hw.forbiddenPaAttempts == 0U);
        /* Verify sensor-first P2B (cam=4) checkpoints emitted in order (sensor 4..45 BEFORE IFE/CSIPHY clk step 3!),
         * CCI REPORT_EN<UNLOCK, CSIPHY0 0x10fc (NOT 0x1058) polled, & CRM released */
        static const uint32_t kExpP2BSteps[20] = {
            1U, 2U, 4U, 41U, 42U, 43U, 44U, 45U, 3U, 5U, 6U, 61U, 62U, 63U, 7U, 8U, 9U, 10U, 11U, 12U
        };
        CHECK(hw.checkpointLog.size() == 20U);
        for (uint32_t s = 0U; s < 20U && s < hw.checkpointLog.size(); ++s) {
            CHECK(hw.checkpointLog[s].first == kExpP2BSteps[s]);
        }
        CHECK(hw.checkpointLog[12].first == 62U && hw.checkpointLog[12].second == 0xddU); /* 0x10fc readback */
        CHECK(tb376fc_cam_last_fail_step() == 0U);
        CHECK(hw.cciReportBeforeUnlockOk);
        CHECK(hw.csiphyResetStatusReads >= 1U);
        CHECK(hw.regs.find(TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RDI0_CFG1) == hw.regs.end());
        CHECK(res.crm_en_rb == 1U && res.crm_ol_rb == 3U);
        CHECK(res.cphy_rcgr_rb == 0x104U && res.camnoc_rcgr_rb == 0x205U);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF] == TB376FC_CAM_CRMB_BW_ZERO_VOTE);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_SLEEP_OFF] == TB376FC_CAM_CRMB_BW_ZERO_VOTE);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_WAKE_OFF] == TB376FC_CAM_CRMB_BW_ZERO_VOTE);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF] == 0U);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_SLEEP_OFF] == 0U);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_WAKE_OFF] == 0U);
        CHECK(hw.regs.find(TB376FC_CAM_CRM_BASE + 0x008cULL) == hw.regs.end());
        CHECK(hw.regs.find(TB376FC_CAM_CRM_BASE + 0x00a0ULL) == hw.regs.end());
        CHECK((hw.regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSIPHY0_CBCR] & TB376FC_CAM_CBCR_CLK_ENABLE) == 0U);
        CHECK((hw.regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSI0PHYTIMER_CBCR] & TB376FC_CAM_CBCR_CLK_ENABLE) == 0U);
        cbarCrc32 = res.frame.crc32;
        cbarMeanLuma = res.frame.mean_luma;
    }

    /* 5C: Real lens exposure mode (cbar=0) with contiguous DMA buffer produces distinct frame & clean shutdown */
    {
        MockCamHw hw;
        hw.frontGc08Present = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_gc08a8(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            false, &res);

        CHECK(rc == TB376FC_CAM_OK);
        CHECK(!res.color_bar_enabled);
        CHECK(hw.gc08I2cLog.size() == 441U);
        CHECK(hw.gc08I2cLog[438].first == 0x008cU && hw.gc08I2cLog[438].second == 0x00U);
        CHECK(res.frame.nonzero_pixels == TB376FC_CAM_GC08A8_TOTAL_PIXELS);
        CHECK(res.frame.crc32 != cbarCrc32);
        CHECK(res.frame.mean_luma != cbarMeanLuma);
        CHECK(res.stream_on_sent && res.stream_off_sent);
        CHECK(res.shutdown.all_off);
        CHECK(hw.ldob2Or4Writes == 0U);
    }

    /* 5D: DMA timeout path MUST still send STREAM_OFF, reset CSIPHY0, unbind SMMU, and pass shutdown audit */
    {
        MockCamHw hw;
        hw.frontGc08Present = true;
        hw.injectDmaTimeout = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_gc08a8(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            true, &res);

        CHECK(rc == TB376FC_CAM_ERR_DMA_TIMEOUT);
        CHECK(res.stream_on_sent && res.stream_off_sent);
        CHECK(!hw.gc08Streaming);
        CHECK(!res.smmu.valid);
        CHECK(hw.regs[TB376FC_CAM_CSIPHY0_BASE + TB376FC_CAM_CSIPHY_REG_RESET] == 1U);
        CHECK(res.shutdown.all_off);
        CHECK(hw.ldob2Or4Writes == 0U);
    }

    /* 5E: Forbidden scatter-gather page PA rejected BEFORE any MMIO/GDSC access */
    {
        MockCamHw hw;
        hw.frontGc08Present = true;
        hw.forbidCsiphyWrites = true;
        hw.initDefaults();
        std::vector<uint64_t> badPages = sgPagePas;
        badPages[1000] = 0x94f00000ULL; /* camera_region TZ carveout */
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_gc08a8(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), 0ULL, badPages.data(), dmaBuf.size(),
            true, &res);

        CHECK(rc == TB376FC_CAM_ERR_FORBIDDEN_PA);
        CHECK(hw.csiphy0WriteCount == 0U);
    }

    /* 5F: Thermal cutoff (96.0 degC) & S2Idle sleep abort enforce ZERO unpowered CSIPHY0 writes + full shutdown */
    {
        MockCamHw hw;
        hw.tsensTempDc = 960;
        hw.forbidCsiphyWrites = true;
        hw.forbidTpgWrites = true;
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};
        const int rc = tb376fc_cam_run_phase2b_gc08a8(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            true, &res);
        CHECK(rc == TB376FC_CAM_ERR_THERMAL);
        CHECK(res.thermal_tripped);
        CHECK(hw.csiphy0WriteCount == 0U && hw.tpgWriteCount == 0U && hw.ifeAccessCount == 0U);
        CHECK(hw.regs.find(TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF) == hw.regs.end());
        CHECK(hw.regs.find(TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF) == hw.regs.end());
        CHECK(res.shutdown.all_off);
    }
    {
        MockCamHw hw;
        hw.sleepReq = true;
        hw.forbidCsiphyWrites = true;
        hw.forbidTpgWrites = true;
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};
        const int rc = tb376fc_cam_run_phase2b_gc08a8(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            true, &res);
        CHECK(rc == TB376FC_CAM_ERR_SLEEP_ABORT);
        CHECK(hw.csiphy0WriteCount == 0U && hw.tpgWriteCount == 0U && hw.ifeAccessCount == 0U);
        CHECK(hw.regs.find(TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF) == hw.regs.end());
        CHECK(hw.regs.find(TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF) == hw.regs.end());
        CHECK(res.shutdown.all_off);
    }

    /* 5G: IFE-Lite0 AHB clock enable failure AFTER GDSC ON MUST NEVER touch unclocked IFE-Lite0 / CSIPHY0 MMIO! */
    {
        MockCamHw hw;
        hw.frontGc08Present = true;
        hw.injectIfeAhbClkFail = true;
        hw.forbidCsiphyWrites = true;
        hw.forbidTpgWrites = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};
        const int rc = tb376fc_cam_run_phase2b_gc08a8(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            true, &res);
        CHECK(rc == TB376FC_CAM_ERR_CLOCK);
        CHECK(hw.ifeAccessCount == 0U);
        CHECK(hw.csiphy0WriteCount == 0U && hw.tpgWriteCount == 0U);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF] == TB376FC_CAM_CRMB_BW_ZERO_VOTE);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF] == 0U);
        CHECK(res.shutdown.all_off);
    }

    /* 5H: CSIPHY0 0x10fc BIT(7) reset-done timeout aborts cleanly BEFORE lane_en/table writes & passes audit! */
    {
        MockCamHw hw;
        hw.frontGc08Present = true;
        hw.injectCsiphyResetFail = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};
        const int rc = tb376fc_cam_run_phase2b_gc08a8(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            true, &res);
        CHECK(rc == TB376FC_CAM_ERR_MMIO);
        CHECK(tb376fc_cam_last_fail_step() == 860U); /* fine step 860 NOT overwritten by 86! */
        CHECK(tb376fc_cam_last_fail_reg() == 0x5dU); /* 0x10fc readback without BIT(7) */
        CHECK(res.csiphy_status[2] == 0x5dU);        /* diagnostic snapshot of 0x10fc matches */
        CHECK(hw.csiphyResetStatusReads == 21U);     /* 20 poll reads + 1 diagnostic snapshot of 0x10fc */
        CHECK(hw.csiphy0TableWrites == 0U && hw.csiphy0IrqWrites == 0U);
        CHECK(hw.regs.find(TB376FC_CAM_CSIPHY0_BASE + TB376FC_CAM_CSIPHY_REG_LANE_EN) == hw.regs.end());
        CHECK(!res.smmu.valid);
        CHECK(res.shutdown.all_off);
    }
}

void testSuite6Phase2BRearOv13b10Capture() {
    /* 6A: Rear OV13B10 geometry, 16B-aligned stride (5264 > 5260), CSIPHY3 settle=26, phy_sel=4 */
    CHECK(TB376FC_CAM_OV13B10_WIDTH_PX == 4208U);
    CHECK(TB376FC_CAM_OV13B10_HEIGHT_PX == 3120U);
    CHECK(TB376FC_CAM_OV13B10_ACTIVE_LINE_B == 5260U);
    CHECK(TB376FC_CAM_OV13B10_WM0_WIDTH_WORDS == 329U);
    CHECK(TB376FC_CAM_OV13B10_STRIDE_BYTES == 5264U);
    CHECK((TB376FC_CAM_OV13B10_STRIDE_BYTES & 0xfU) == 0U);
    CHECK(TB376FC_CAM_OV13B10_WM0_IMG_CFG0 == UINT32_C(0x0c300149));
    CHECK(TB376FC_CAM_OV13B10_FRAME_BYTES == UINT32_C(16423680));
    CHECK((TB376FC_CAM_OV13B10_FRAME_BYTES & 0xffU) == 0U);
    CHECK(TB376FC_CAM_OV13B10_ALLOC_PAGES == 4012U);
    CHECK((TB376FC_CAM_OV13B10_ALLOC_BYTES & 0x3fffU) == 0U); /* 16 KiB XNU page aligned */
    CHECK(TB376FC_CAM_OV13B10_TOTAL_PIXELS == UINT32_C(13128960));
    CHECK(TB376FC_CAM_CSIPHY3_BASE == UINT64_C(0x0adaf000));
    CHECK(TB376FC_CAM_CSID_RX_CFG0_PHY3_4L == UINT32_C(0x00432103));
    CHECK(tb376fc_cam_csiphy_calc_settle_cnt(TB376FC_CAM_CSIPHY3_TIMER_HZ, TB376FC_CAM_OV13B10_DATA_RATE_BPS) ==
          TB376FC_CAM_OV13B10_SETTLE_CNT);
    CHECK(TB376FC_CAM_OV13B10_SETTLE_CNT == 26U);
    CHECK(TB376FC_CAM_OV13B10_SETTLE_FACTORY == 27U);
    CHECK(TB376FC_CAM_VFE_TOP_IRQ_STATUS_0 == UINT32_C(0x101c));
    CHECK(TB376FC_CAM_VFE_TOP_IRQ_CLEAR_0 == UINT32_C(0x102c));
    CHECK(TB376FC_CAM_VFE_TOP_IRQ_CMD == UINT32_C(0x1038));
    {
        /* Verify tb376fc_cam_compute_raw10_stats with stride > active_line (e.g. 8B stride for 4px=5B active) */
        const uint8_t row8[8] = { 0x10U, 0x20U, 0x30U, 0x40U, 0x00U, 0x00U, 0x00U, 0x00U };
        Tb376fcCamRaw10Stats st{};
        tb376fc_cam_compute_raw10_stats(row8, 4U, 1U, 8U, &st);
        CHECK(st.total_bytes == 8U && st.nonzero_bytes == 4U);
        CHECK(st.total_pixels == 4U && st.nonzero_pixels == 4U);
        CHECK(st.min_luma == 64U && st.max_luma == 256U && st.mean_luma == 160U);
    }

    std::vector<uint8_t> ptPool(TB376FC_CAM_SMMU_PT_POOL_BYTES, 0U);
    std::vector<uint8_t> dmaBuf(TB376FC_CAM_OV13B10_ALLOC_BYTES, 0U);
    const uint64_t ptPoolPa = 0x880100000ULL;
    const uint64_t dmaBufPa = 0x882000000ULL;

    /* Construct non-contiguous scatter-gather 4,012 page PAs (reversed / strided 8 KiB) */
    std::vector<uint64_t> sgPagePas(TB376FC_CAM_OV13B10_ALLOC_PAGES, 0ULL);
    for (uint32_t p = 0U; p < TB376FC_CAM_OV13B10_ALLOC_PAGES; ++p) {
        const uint32_t rev = (TB376FC_CAM_OV13B10_ALLOC_PAGES - 1U) - p;
        sgPagePas[p] = 0x8a0000000ULL + (static_cast<uint64_t>(rev) * 8192ULL);
    }

    uint32_t cbarCrc32 = 0U;
    uint16_t cbarMeanLuma = 0U;

    /* 6B: Rear Q-Tech OV13B10 (0x0D42, tb376fc-cam=5, tb376fc-cam-cbar=1) via CSIPHY3 + 4,012-page SG SMMU */
    {
        MockCamHw hw;
        hw.rearPresent = true;
        hw.rearId = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.simulateStickyCsidClear = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        for (uint32_t p = 0U; p < TB376FC_CAM_OV13B10_ALLOC_PAGES; ++p) {
            hw.sgPageMap[sgPagePas[p]] = dmaBuf.data() + (static_cast<size_t>(p) * 4096U);
        }
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_ov13b10(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), 0ULL, sgPagePas.data(), dmaBuf.size(),
            true, &res);

        CHECK(rc == TB376FC_CAM_OK);
        CHECK(res.sensor_chip_id == TB376FC_CAM_REAR_OV13B10_ID_QTECH);
        CHECK(res.settle_cnt == TB376FC_CAM_OV13B10_SETTLE_FACTORY);
        CHECK(res.color_bar_enabled);
        CHECK(res.stream_on_sent && res.stream_off_sent);
        CHECK(hw.ov13SwResetSeen && hw.ov13ContClkSeen && hw.ov13ArmedBeforeStream && !hw.ov13Streaming);
        CHECK(hw.ov13ConfigBeforeCsiphyOk && hw.ov13OnlyStreamOnAfterArm && hw.ov13StaleIrqsClearedBeforeStream);
        CHECK(res.smmu.cb_index == 81 && !res.smmu.valid && res.smmu_fsr_clean);
        CHECK(!hw.cbarZeroWriteDetected);
        CHECK(hw.csiphy0WriteCount == 0U && hw.tpgWriteCount == 0U);
        CHECK(hw.csiphy3TableWrites == 103U && hw.csiphy3IrqWrites == 11U);
        CHECK(hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_CSI2_RX_CFG0] == TB376FC_CAM_CSID_RX_CFG0_PHY3_4L);
        CHECK(hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0] == TB376FC_CAM_OV13B10_WM0_IMG_CFG0);
        CHECK(hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2] == TB376FC_CAM_OV13B10_STRIDE_BYTES);
        CHECK(hw.regs[TB376FC_CAM_CSIPHY3_BASE + TB376FC_CAM_CSIPHY_REG_RESET] == 1U); /* CSIPHY3 reset on teardown */

        /* Exact Q-Tech I2C count & order:
         * 1(0x0103) + 128(init) + 44(res0) + 1(0x4800=0x04 cont-clk) + 1(0x5080=0x80) + 1(0x0100=1) + 1(0x0100=0) = 177 */
        CHECK(res.i2c_writes_sent == 177U);
        CHECK(hw.ov13I2cLog.size() == 177U);
        CHECK(hw.ov13I2cLog[0].first == 0x0103U && hw.ov13I2cLog[0].second == 0x01U);
        CHECK(hw.ov13I2cLog[1].first == 0x0303U && hw.ov13I2cLog[1].second == 0x01U);
        CHECK(hw.ov13I2cLog[128].first == 0x5049U && hw.ov13I2cLog[128].second == 0xa4U);
        CHECK(hw.ov13I2cLog[129].first == 0x0305U && hw.ov13I2cLog[129].second == 0x46U);
        CHECK(hw.ov13I2cLog[172].first == 0x5001U && hw.ov13I2cLog[172].second == 0x0fU);
        CHECK(hw.ov13I2cLog[173].first == 0x4800U && hw.ov13I2cLog[173].second == 0x04U);
        CHECK(hw.ov13I2cLog[174].first == 0x5080U && hw.ov13I2cLog[174].second == 0x80U);
        CHECK(hw.ov13I2cLog[175].first == 0x0100U && hw.ov13I2cLog[175].second == 0x01U);
        CHECK(hw.ov13I2cLog[176].first == 0x0100U && hw.ov13I2cLog[176].second == 0x00U);
        CHECK(res.csid_rx_irq == 0x000000ffU);
        CHECK((res.csid_rdi0_irq & TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF) != 0U);
        CHECK(res.sensor_ctrl_rb == 0x0104U);

        /* Verify 13MP RAW10 frame stats & CSIPHY3/CRM teardown */
        CHECK(res.frame.total_bytes == TB376FC_CAM_OV13B10_FRAME_BYTES);
        CHECK(res.frame.total_pixels == TB376FC_CAM_OV13B10_TOTAL_PIXELS);
        CHECK(res.frame.nonzero_pixels == TB376FC_CAM_OV13B10_TOTAL_PIXELS);
        CHECK(res.frame.min_luma == 64U && res.frame.max_luma == 960U);
        CHECK(res.frame.mean_luma >= 480U && res.frame.mean_luma <= 544U);
        CHECK(res.frame.crc32 != 0U);
        CHECK(res.wm0_addr_status ==
              ((TB376FC_CAM_SMMU_IOVA_BASE + TB376FC_CAM_OV13B10_FRAME_BYTES) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT));
        CHECK(res.wm0_addr_status1 == (TB376FC_CAM_SMMU_IOVA_BASE >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT));
        CHECK(res.wm0_cur_addr ==
              ((TB376FC_CAM_SMMU_IOVA_BASE + TB376FC_CAM_OV13B10_FRAME_BYTES) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT));
        CHECK(res.rdi0_fmt_meas1 == ((TB376FC_CAM_OV13B10_HEIGHT_PX << 16) | TB376FC_CAM_OV13B10_ACTIVE_LINE_B));
        CHECK(res.rdi0_fmt_meas2 == ((TB376FC_CAM_OV13B10_HEIGHT_PX << 16) | TB376FC_CAM_OV13B10_ACTIVE_LINE_B));
        CHECK(res.csid_buf_done_irq == TB376FC_CAM_VFE_WM0_BUF_DONE_BIT);
        CHECK(res.crm_en_rb == 1U && res.crm_ol_rb == 3U);
        CHECK(res.cphy_rcgr_rb == 0x104U && res.camnoc_rcgr_rb == 0x205U);
        CHECK((hw.regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSIPHY3_CBCR] & TB376FC_CAM_CBCR_CLK_ENABLE) == 0U);
        CHECK((hw.regs[TB376FC_CAM_CAMCC_BASE + TB376FC_CAM_CAMCC_CSI3PHYTIMER_CBCR] & TB376FC_CAM_CBCR_CLK_ENABLE) == 0U);
        CHECK(res.shutdown.all_off && hw.ldob2Or4Writes == 0U && hw.forbiddenPaAttempts == 0U);
        static const uint32_t kExpP2BRSteps[21] = {
            1U, 2U, 4U, 41U, 42U, 43U, 44U, 45U, 46U, 3U, 5U, 6U, 61U, 62U, 63U, 7U, 8U, 9U, 10U, 11U, 12U
        };
        CHECK(hw.checkpointLog.size() == 21U);
        for (uint32_t s = 0U; s < 21U && s < hw.checkpointLog.size(); ++s) {
            CHECK(hw.checkpointLog[s].first == kExpP2BRSteps[s]);
        }
        cbarCrc32 = res.frame.crc32;
        cbarMeanLuma = res.frame.mean_luma;
    }

    /* 6C: Rear OV13B10 live optical exposure mode (cbar=0 -> 0x5080=0x00) produces distinct frame & clean shutdown */
    {
        MockCamHw hw;
        hw.rearPresent = true;
        hw.rearId = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.simulateStickyCsidClear = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_ov13b10(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            false, &res);

        CHECK(rc == TB376FC_CAM_OK);
        CHECK(!res.color_bar_enabled);
        CHECK(hw.ov13I2cLog.size() == 177U);
        CHECK(hw.ov13I2cLog[173].first == 0x4800U && hw.ov13I2cLog[173].second == 0x04U);
        CHECK(hw.ov13I2cLog[174].first == 0x5080U && hw.ov13I2cLog[174].second == 0x00U);
        CHECK(res.frame.nonzero_pixels == TB376FC_CAM_OV13B10_TOTAL_PIXELS);
        CHECK(res.frame.crc32 != cbarCrc32);
        CHECK(res.frame.mean_luma != cbarMeanLuma);
        CHECK(res.stream_on_sent && res.stream_off_sent && res.shutdown.all_off);
    }

    /* 6D: Second-source Rear TXD OV13B10 (0x0D43) applies 4-reg TXD patch (181 total I2C writes) cleanly */
    {
        MockCamHw hw;
        hw.rearPresent = true;
        hw.rearId = TB376FC_CAM_REAR_OV13B10_ID_TXD;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_ov13b10(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            true, &res);

        CHECK(rc == TB376FC_CAM_OK);
        CHECK(res.sensor_chip_id == TB376FC_CAM_REAR_OV13B10_ID_TXD);
        CHECK(res.i2c_writes_sent == 181U && hw.ov13I2cLog.size() == 181U);
        CHECK(hw.ov13I2cLog[129].first == 0x0327U && hw.ov13I2cLog[129].second == 0x04U);
        CHECK(hw.ov13I2cLog[132].first == 0x3623U && hw.ov13I2cLog[132].second == 0x03U);
        CHECK(res.frame.nonzero_pixels == TB376FC_CAM_OV13B10_TOTAL_PIXELS);
        CHECK(res.shutdown.all_off);
    }

    /* 6E: Rear OV13B10 DMA timeout still sends STREAM_OFF, resets CSIPHY3, unbinds SMMU, and passes shutdown audit */
    {
        MockCamHw hw;
        hw.rearPresent = true;
        hw.rearId = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.simulateStickyCsidClear = true;
        hw.injectDmaTimeout = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.initDefaults();
        /* Inject a stale pre-stream WM0_BUF_DONE & RDI0 IRQ: pre-STREAM_ON clear MUST wipe both! */
        hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
        hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = 0x00000cc0U;
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_ov13b10(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            true, &res);

        CHECK(rc == TB376FC_CAM_ERR_DMA_TIMEOUT);
        CHECK(res.dma_poll_ms == 500U);
        CHECK(res.csid_buf_done_irq == 0U && res.csid_rdi0_irq == 0U);
        CHECK(hw.ov13ConfigBeforeCsiphyOk && hw.ov13OnlyStreamOnAfterArm);
        CHECK(res.stream_on_sent && res.stream_off_sent && !hw.ov13Streaming);
        CHECK(!res.smmu.valid);
        CHECK(hw.regs[TB376FC_CAM_CSIPHY3_BASE + TB376FC_CAM_CSIPHY_REG_RESET] == 1U);
        CHECK(res.shutdown.all_off && hw.ldob2Or4Writes == 0U);
    }

    /* 6G: Sticky phantom CSID_BUF_DONE (+0x008c=0x2, live Run 2 silicon behavior) regression:
     *     (1) With no real frame, MUST NOT exit at t=0ms -> polls full 500 ms -> DMA_TIMEOUT + clean off=1.
     *     (2) With delayed OV13B10 frame (mid-frame @20ms, full EOF @40ms), MUST NOT exit at t=0ms or @20ms,
     *         exits cleanly at ms=40 with full 13MP RAW10 frame + off=1! */
    {
        MockCamHw hw;
        hw.rearPresent = true;
        hw.rearId = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.simulateStickyCsidClear = true;
        hw.injectDmaTimeout = true;
        hw.injectStickyPhantomBufDone = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_ov13b10(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            true, &res);

        CHECK(rc == TB376FC_CAM_ERR_DMA_TIMEOUT);
        CHECK(res.dma_poll_ms == 500U);
        CHECK(res.csid_buf_done_irq == TB376FC_CAM_VFE_WM0_BUF_DONE_BIT);
        CHECK(res.wm0_addr_status1 == 0U);
        CHECK(res.wm0_cur_addr == (TB376FC_CAM_SMMU_IOVA_BASE >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT));
        CHECK(res.stream_on_sent && res.stream_off_sent && !hw.ov13Streaming);
        CHECK(!res.smmu.valid && res.shutdown.all_off && hw.ldob2Or4Writes == 0U);
    }
    {
        MockCamHw hw;
        hw.rearPresent = true;
        hw.rearId = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.simulateStickyCsidClear = true;
        hw.injectStickyPhantomBufDone = true;
        hw.ov13DelayedFrameMs = 40U;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_ov13b10(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            true, &res);

        CHECK(rc == TB376FC_CAM_OK);
        CHECK(res.dma_poll_ms == 40U);
        CHECK(res.csid_rx_irq == 0x000000ffU);
        CHECK((res.csid_rdi0_irq & TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF) != 0U);
        CHECK(res.wm0_addr_status1 == (TB376FC_CAM_SMMU_IOVA_BASE >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT));
        CHECK(res.sensor_ctrl_rb == 0x0104U);
        CHECK(res.frame.nonzero_pixels == TB376FC_CAM_OV13B10_TOTAL_PIXELS);
        CHECK(res.frame.crc32 == cbarCrc32);
        CHECK(res.stream_on_sent && res.stream_off_sent && !hw.ov13Streaming);
        CHECK(!res.smmu.valid && res.smmu_fsr_clean && res.shutdown.all_off);
    }

    /* 6H: Empty startup Frame 0 CAMIF_EOF (0 pixels in DDR) -> re-arms WM0+RUP|AUP -> captures Frame 1 cleanly! */
    {
        MockCamHw hw;
        hw.rearPresent = true;
        hw.rearId = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.simulateStickyCsidClear = true;
        hw.injectStickyPhantomBufDone = true;
        hw.injectEmptyFrame0Eof = true;
        hw.ov13DelayedFrameMs = 60U;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_ov13b10(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            true, &res);

        CHECK(rc == TB376FC_CAM_OK);
        CHECK(hw.ov13RupAupCount >= 2U);
        CHECK(res.dma_poll_ms > 30U && res.dma_poll_ms < 65U);
        CHECK(res.csid_rx_irq == 0x000000ffU);
        CHECK((res.csid_rdi0_irq & TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF) != 0U);
        CHECK(res.rdi0_fmt_meas1 == ((TB376FC_CAM_OV13B10_HEIGHT_PX << 16) | TB376FC_CAM_OV13B10_ACTIVE_LINE_B));
        CHECK(res.sensor_ctrl_rb == 0x0104U);
        CHECK(res.frame.nonzero_pixels == TB376FC_CAM_OV13B10_TOTAL_PIXELS);
        CHECK(res.frame.crc32 == cbarCrc32);
        CHECK(res.stream_on_sent && res.stream_off_sent && !hw.ov13Streaming);
        CHECK(!res.smmu.valid && res.smmu_fsr_clean && res.shutdown.all_off);
    }

    /* 6F: CSIPHY3 0x10fc reset-done fail & thermal cutoff (56.0 degC) abort cleanly with full shutdown */
    {
        MockCamHw hw;
        hw.rearPresent = true;
        hw.injectCsiphyResetFail = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptPool.size();
        hw.dmaBufVa = dmaBuf.data(); hw.dmaBufPa = dmaBufPa; hw.dmaBufBytes = dmaBuf.size();
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_ov13b10(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            true, &res);

        CHECK(rc == TB376FC_CAM_ERR_MMIO);
        CHECK(tb376fc_cam_last_fail_step() == 860U && tb376fc_cam_last_fail_reg() == 0x5dU);
        CHECK(res.csiphy_status[2] == 0x5dU);
        CHECK(hw.csiphy3TableWrites == 0U && hw.csiphy3IrqWrites == 0U);
        CHECK(!res.smmu.valid && res.shutdown.all_off);
    }
    {
        MockCamHw hw;
        hw.tsensTempDc = 960;
        hw.forbidCsiphyWrites = true;
        hw.forbidTpgWrites = true;
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamPhase2BResult res{};

        const int rc = tb376fc_cam_run_phase2b_ov13b10(
            &ops, &rails,
            ptPool.data(), ptPoolPa, ptPool.size(),
            dmaBuf.data(), dmaBufPa, nullptr, dmaBuf.size(),
            true, &res);

        CHECK(rc == TB376FC_CAM_ERR_THERMAL && res.thermal_tripped);
        CHECK(hw.csiphy3WriteCount == 0U && hw.ifeAccessCount == 0U && hw.tpgWriteCount == 0U);
        CHECK(res.shutdown.all_off);
    }
}

void testSuite7IpcAbiAndAeGain() {
    /* Exact ABI wire sizes matching shared $/camera-abi/Tb376fcCameraIpc.h */
    CHECK(sizeof(Tb376fcCamIpcModeDesc)   == 64U);
    CHECK(sizeof(Tb376fcCamIpcOpenReq)    == 32U);
    CHECK(sizeof(Tb376fcCamIpcOpenResp)   == 112U);
    CHECK(sizeof(Tb376fcCamIpcModeReq)    == 32U);
    CHECK(sizeof(Tb376fcCamIpcModeResp)   == 96U);
    CHECK(sizeof(Tb376fcCamIpcE2eLogReq)  == 160U);
    CHECK(TB376FC_CAM_SEL_E2E_LOG         == 6U);
    CHECK(TB376FC_CAM_SEL_SET_FOCUS       == 7U);
    CHECK(TB376FC_CAM_SEL_COUNT           == 8U);
    CHECK(TB376FC_CAM_IPC_E2E_LOG_MAX_TEXT == 151U);
    CHECK(sizeof(Tb376fcCamIpcRingInfo)   == 128U);
    CHECK(sizeof(Tb376fcCamIpcDequeueReq) == 24U);
    CHECK(sizeof(Tb376fcCamIpcFrameMeta)  == 96U);
    CHECK(sizeof(Tb376fcCamIpcAeGainReq)  == 32U);
    CHECK(sizeof(Tb376fcCamIpcAeGainResp) == 48U);
    CHECK(sizeof(Tb376fcCamIpcCloseReq)   == 16U);
    CHECK(sizeof(Tb376fcCamIpcCloseResp)  == 32U);
    CHECK(sizeof(Tb376fcCamIpcFocusReq)   == 16U);
    CHECK(sizeof(Tb376fcCamIpcFocusResp)  == 24U);
    CHECK(sizeof(Tb376fcCamIpcRingHeader) == 736U);
    CHECK(TB376FC_CAM_IPC_RING_HEADER_BYTES == 16384U);

    /* Mode resolution across Front GC08A8, Rear OV13B10 (4:3 + 16:9 crop), and TPG13 */
    {
        Tb376fcCamIpcModeReq req{};
        Tb376fcCamIpcModeResp resp{};
        uint32_t ptBytes = 0U;

        req.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        req.sensor_slot = TB376FC_CAM_SLOT_FRONT;
        req.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        req.fps_num     = 30U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&req, &resp, &ptBytes) == TB376FC_CAM_OK);
        CHECK(resp.status == 0 && resp.sensor_id == TB376FC_CAM_FRONT_GC08A8_ID_EXP);
        CHECK(resp.mode.raw_width == 3264U && resp.mode.raw_height == 2448U && resp.mode.raw_stride == 4080U);
        CHECK(resp.mode.raw_frame_bytes == TB376FC_CAM_GC08A8_FRAME_BYTES);
        CHECK(resp.mode.preferred_out_width == 1632U && resp.mode.preferred_out_height == 1224U);
        CHECK(resp.mode.bayer_order == TB376FC_CAM_BAYER_RGGB && resp.mode.black_level == 64U);
        CHECK(resp.slot_count == 6U && resp.header_bytes == 16384U);
        CHECK((resp.slot_stride_bytes & 0x3fffU) == 0U && resp.slot_stride_bytes >= resp.mode.raw_frame_bytes);
        CHECK(resp.ring_total_bytes == 16384U + (6U * resp.slot_stride_bytes));
        CHECK(ptBytes >= TB376FC_CAM_SMMU_PT_POOL_BYTES && ptBytes <= TB376FC_CAM_RING_PT_POOL_MAX_BYTES);

        /* Front Mode 1 (maps cleanly to 3264x2448 -> 1632x1224) */
        req.mode_id = TB376FC_CAM_MODE_CROP_16X9;
        CHECK(tb376fc_cam_ipc_resolve_mode(&req, &resp, &ptBytes) == TB376FC_CAM_OK);
        CHECK(resp.mode.raw_width == 3264U && resp.mode.raw_height == 2448U);
        CHECK(resp.mode.preferred_out_width == 1632U && resp.mode.preferred_out_height == 1224U);

        /* Rear OV13B10 full 4:3 */
        req.sensor_slot = TB376FC_CAM_SLOT_REAR;
        req.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        req.fps_num     = 30U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&req, &resp, &ptBytes) == TB376FC_CAM_OK);
        CHECK(resp.sensor_id == TB376FC_CAM_REAR_OV13B10_ID_QTECH);
        CHECK(resp.mode.raw_width == 4208U && resp.mode.raw_height == 3120U && resp.mode.raw_stride == 5264U);
        CHECK(resp.mode.raw_frame_bytes == TB376FC_CAM_OV13B10_FRAME_BYTES);
        CHECK(resp.mode.preferred_out_width == 2104U && resp.mode.preferred_out_height == 1560U);
        CHECK(resp.mode.bayer_order == TB376FC_CAM_BAYER_BGGR);
        CHECK(ptBytes >= 139264U && ptBytes <= TB376FC_CAM_RING_PT_POOL_MAX_BYTES);

        /* Rear OV13B10 16:9 crop (4208x2368 -> 1920x1080) */
        req.mode_id = TB376FC_CAM_MODE_CROP_16X9;
        req.fps_num = 15U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&req, &resp, &ptBytes) == TB376FC_CAM_OK);
        CHECK(resp.mode.raw_width == 4208U && resp.mode.raw_height == 2368U && resp.mode.raw_stride == 5264U);
        CHECK(resp.mode.raw_frame_bytes == TB376FC_CAM_OV13B10_16X9_FRAME_BYTES);
        CHECK(resp.mode.preferred_out_width == 1920U && resp.mode.preferred_out_height == 1080U && resp.mode.fps_num == 15U);

        /* TPG13 */
        req.sensor_slot = TB376FC_CAM_SLOT_TPG;
        req.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        req.fps_num     = 0U; /* defaults to 30 */
        CHECK(tb376fc_cam_ipc_resolve_mode(&req, &resp, &ptBytes) == TB376FC_CAM_OK);
        CHECK(resp.mode.raw_width == 640U && resp.mode.raw_height == 480U && resp.mode.fps_num == 30U);
        CHECK(resp.mode.raw_frame_bytes == TB376FC_CAM_TPG_FRAME_BYTES);

        /* Invalid arguments */
        req.abi_version = 0xdeadbeefU;
        CHECK(tb376fc_cam_ipc_resolve_mode(&req, &resp, &ptBytes) == TB376FC_CAM_ERR_ARG);
        req.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        req.sensor_slot = 99U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&req, &resp, &ptBytes) == TB376FC_CAM_ERR_ARG);
        req.sensor_slot = TB376FC_CAM_SLOT_FRONT;
        req.mode_id     = 99U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&req, &resp, &ptBytes) == TB376FC_CAM_ERR_ARG);
        CHECK(tb376fc_cam_ipc_resolve_mode(nullptr, &resp, &ptBytes) == TB376FC_CAM_ERR_ARG);
    }

    /* AE/Gain clamping across Front GC08A8, Rear OV13B10, TPG13 */
    {
        Tb376fcCamIpcAeGainReq req{};
        Tb376fcCamIpcAeGainResp resp{};
        req.abi_version = TB376FC_CAM_IPC_ABI_VERSION;

        /* Front GC08A8: low clamp, high clamp, and 0=keep-current */
        req.exposure_lines = 1U;
        req.gain_x256      = 10U;
        CHECK(tb376fc_cam_ipc_clamp_ae_gain(TB376FC_CAM_SLOT_FRONT, 500U, 512U, 2548U, &req, &resp) == TB376FC_CAM_OK);
        CHECK(resp.applied_exposure_lines == TB376FC_CAM_GC08A8_MIN_EXP);
        CHECK(resp.applied_gain_x256 == TB376FC_CAM_GC08A8_MIN_GAIN_X256);
        CHECK(resp.applied_exposure_us > 0U);

        req.exposure_lines = 99999U;
        req.gain_x256      = 99999U;
        CHECK(tb376fc_cam_ipc_clamp_ae_gain(TB376FC_CAM_SLOT_FRONT, 500U, 512U, 2548U, &req, &resp) == TB376FC_CAM_OK);
        CHECK(resp.applied_exposure_lines == (2548U - 16U));
        CHECK(resp.applied_gain_x256 == TB376FC_CAM_GC08A8_MAX_GAIN_X256);

        req.exposure_lines = 0U;
        req.gain_x256      = 0U;
        CHECK(tb376fc_cam_ipc_clamp_ae_gain(TB376FC_CAM_SLOT_FRONT, 777U, 1024U, 2548U, &req, &resp) == TB376FC_CAM_OK);
        CHECK(resp.applied_exposure_lines == 777U && resp.applied_gain_x256 == 1024U);

        /* Rear OV13B10: max gain 15.5x (3968) */
        req.exposure_lines = 50000U;
        req.gain_x256      = 50000U;
        CHECK(tb376fc_cam_ipc_clamp_ae_gain(TB376FC_CAM_SLOT_REAR, 1000U, 256U, 3196U, &req, &resp) == TB376FC_CAM_OK);
        CHECK(resp.applied_exposure_lines == (3196U - 8U));
        CHECK(resp.applied_gain_x256 == TB376FC_CAM_OV13B10_MAX_GAIN_X256);

        /* Invalid ABI version rejected */
        req.abi_version = 1U;
        CHECK(tb376fc_cam_ipc_clamp_ae_gain(TB376FC_CAM_SLOT_REAR, 1000U, 256U, 3196U, &req, &resp) == TB376FC_CAM_ERR_ARG);

        /* Per-slot pre-open AE defaults (Front GC08A8 vs Rear OV13B10 vs TPG) */
        uint32_t defExp = 0U, defGain = 0U;
        tb376fc_cam_ipc_default_ae_for_slot(TB376FC_CAM_SLOT_FRONT, &defExp, &defGain);
        CHECK(defExp == TB376FC_CAM_GC08A8_DEFAULT_EXP && defGain == TB376FC_CAM_GC08A8_DEFAULT_GAIN);
        tb376fc_cam_ipc_default_ae_for_slot(TB376FC_CAM_SLOT_REAR, &defExp, &defGain);
        CHECK(defExp == TB376FC_CAM_OV13B10_DEFAULT_EXP && defGain == TB376FC_CAM_OV13B10_DEFAULT_GAIN);
        tb376fc_cam_ipc_default_ae_for_slot(TB376FC_CAM_SLOT_TPG, &defExp, &defGain);
        CHECK(defExp == 480U && defGain == 256U);
        tb376fc_cam_ipc_default_ae_for_slot(TB376FC_CAM_SLOT_REAR, nullptr, nullptr);

        /* Partial back-to-back AE coalescing: exposure-only then gain-only retains both fields */
        Tb376fcCamIpcAeGainReq pending{};
        Tb376fcCamIpcAeGainReq r1{};
        r1.abi_version    = TB376FC_CAM_IPC_ABI_VERSION;
        r1.exposure_lines = 900U;
        r1.gain_x256      = 0U;
        Tb376fcCamIpcAeGainResp c1{};
        CHECK(tb376fc_cam_ipc_clamp_ae_gain(
                  TB376FC_CAM_SLOT_REAR, TB376FC_CAM_OV13B10_DEFAULT_EXP,
                  TB376FC_CAM_OV13B10_DEFAULT_GAIN, TB376FC_CAM_OV13B10_VTS_30FPS, &r1, &c1) == TB376FC_CAM_OK);
        tb376fc_cam_ipc_stage_pending_ae(&c1, r1.flags, &pending);
        CHECK(pending.exposure_lines == 900U && pending.gain_x256 == TB376FC_CAM_OV13B10_DEFAULT_GAIN);
        CHECK(pending.exposure_us == 0U && pending.abi_version == TB376FC_CAM_IPC_ABI_VERSION);

        Tb376fcCamIpcAeGainReq r2{};
        r2.abi_version    = TB376FC_CAM_IPC_ABI_VERSION;
        r2.exposure_lines = 0U;
        r2.gain_x256      = 768U;
        Tb376fcCamIpcAeGainResp c2{};
        CHECK(tb376fc_cam_ipc_clamp_ae_gain(
                  TB376FC_CAM_SLOT_REAR, pending.exposure_lines, pending.gain_x256,
                  TB376FC_CAM_OV13B10_VTS_30FPS, &r2, &c2) == TB376FC_CAM_OK);
        tb376fc_cam_ipc_stage_pending_ae(&c2, r2.flags, &pending);
        CHECK(pending.exposure_lines == 900U && pending.gain_x256 == 768U);
        tb376fc_cam_ipc_stage_pending_ae(nullptr, 0U, &pending);
    }
}

/* Helper to allocate a synthetic scatter-gather ring buffer with non-contiguous 4K page PAs */
struct MockSgRing {
    std::vector<uint8_t> backing;
    std::vector<uint64_t> pagePas;

    void init(size_t totalBytes, uint64_t basePa, MockCamHw *hw) {
        backing.assign(totalBytes, 0U);
        const size_t nPages = totalBytes / 4096U;
        pagePas.resize(nPages);
        hw->sgPageMap.clear();
        for (size_t i = 0U; i < nPages; ++i) {
            /* Scatter pages in non-contiguous reversed/interleaved physical order */
            const uint64_t pa = basePa + (static_cast<uint64_t>(nPages - 1U - i) * 8192ULL);
            pagePas[i] = pa;
            hw->sgPageMap[pa] = backing.data() + (i * 4096U);
        }
    }
};

void testSuite8Continuous4BufRingAndSafety() {
    std::vector<uint8_t> ptPool(TB376FC_CAM_RING_PT_POOL_MAX_BYTES, 0U);
    const uint64_t ptPoolPa = 0x890000000ULL;

    /* 8A: TPG13 60-frame continuous 4-buffer ring selftest + SMMU header isolation check */
    {
        Tb376fcCamIpcModeReq mreq{};
        mreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        mreq.sensor_slot = TB376FC_CAM_SLOT_TPG;
        mreq.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        mreq.fps_num     = 30U;
        Tb376fcCamIpcModeResp mresp{};
        uint32_t ptBytes = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptBytes) == TB376FC_CAM_OK);

        MockCamHw hw;
        hw.continuousRingMode = true;
        hw.ringFramePeriodMs  = 2U;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
        MockSgRing ring;
        ring.init(mresp.ring_total_bytes, 0x891000000ULL, &hw);
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};

        /* Subcheck: open stream directly and prove RingHeader pages 0..3 are NOT mapped in APPS_SMMU! */
        Tb376fcCamIpcOpenReq oreq{};
        oreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        oreq.sensor_slot = TB376FC_CAM_SLOT_TPG;
        oreq.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        oreq.fps_num     = 30U;
        Tb376fcCamStreamCtx sctx{};
        CHECK(tb376fc_cam_stream_open(
            &ops, &rails, &oreq,
            ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
            &sctx) == TB376FC_CAM_OK);
        const int cb = hw.findBoundSmmuCbForIfe();
        CHECK(cb >= 0);
        uint64_t mappedPa = 0ULL;
        CHECK(hw.translateIova3Level(static_cast<uint32_t>(cb), TB376FC_CAM_SMMU_IOVA_BASE, &mappedPa));
        CHECK(mappedPa == ring.pagePas[4]); /* Slot 0 starts right AFTER 4 header pages! */
        CHECK(mappedPa != ring.pagePas[0] && mappedPa != ring.pagePas[1] &&
              mappedPa != ring.pagePas[2] && mappedPa != ring.pagePas[3]);
        /* Guard pages immediately before and after payload ring MUST NOT translate */
        CHECK(!hw.translateIova3Level(static_cast<uint32_t>(cb), TB376FC_CAM_SMMU_IOVA_BASE - 4096U, &mappedPa));
        const uint32_t payloadBytes = mresp.ring_total_bytes - TB376FC_CAM_IPC_RING_HEADER_BYTES;
        CHECK(!hw.translateIova3Level(static_cast<uint32_t>(cb), TB376FC_CAM_SMMU_IOVA_BASE + payloadBytes, &mappedPa));
        Tb376fcCamShutdownAudit closeAud{};
        CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &closeAud) == TB376FC_CAM_OK);
        CHECK(closeAud.all_off && !sctx.active && !sctx.smmu.valid);

        /* Full 60-frame TPG13 ring selftest */
        hw.initDefaults();
        Tb376fcCamRingSelftestResult res{};
        const int rc = tb376fc_cam_run_ring_selftest(
            &ops, &rails, &oreq, TB376FC_CAM_RING_SELFTEST_FRAMES,
            ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
            &res);
        CHECK(rc == TB376FC_CAM_OK);
        CHECK(res.frames_captured == 60U && res.frames_dropped == 0U);
        CHECK(res.slots_written_mask == 0x3fU);
        CHECK(res.first_frame_crc32 != 0U && res.last_frame_crc32 != 0U);
        CHECK(res.first_frame_crc32 != res.last_frame_crc32);
        CHECK(res.last_frame_nzpx == (640U * 480U));
        CHECK(res.smmu_fsr_clean && res.shutdown.all_off);
        CHECK(hw.ldob2Or4Writes == 0U);
        /* Verify ZERO sensor rails were enabled (only MMCX corner + OFF votes on dedicated rails) */
        uint32_t sensorRailOnVotes = 0U;
        for (const auto &e : hw.rpmhLog) {
            const uint32_t rbase = e.addr & ~0xffU;
            if ((rbase == TB376FC_CAM_VRM_ADDR_LDOG1 || rbase == TB376FC_CAM_VRM_ADDR_LDOD3 ||
                 rbase == TB376FC_CAM_VRM_ADDR_LDOD1 || rbase == TB376FC_CAM_VRM_ADDR_LDOB14) &&
                (e.addr & 0xffU) == TB376FC_CAM_VRM_REG_ENABLE && e.data != 0U) {
                sensorRailOnVotes += 1U;
            }
        }
        CHECK(sensorRailOnVotes == 0U);
    }

    /* 8B: Front GC08A8 60-frame scatter-gather ring selftest + live GROUP_HOLD SetAeGain */
    {
        Tb376fcCamIpcModeReq mreq{};
        mreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        mreq.sensor_slot = TB376FC_CAM_SLOT_FRONT;
        mreq.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        mreq.fps_num     = 30U;
        Tb376fcCamIpcModeResp mresp{};
        uint32_t ptBytes = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptBytes) == TB376FC_CAM_OK);

        MockCamHw hw;
        hw.continuousRingMode = true;
        hw.frontGc08Present   = true;
        hw.frontOv08Present   = false;
        hw.ringFramePeriodMs  = 2U;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
        MockSgRing ring;
        ring.init(mresp.ring_total_bytes, 0x8a0000000ULL, &hw);
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};

        Tb376fcCamIpcOpenReq oreq{};
        oreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        oreq.sensor_slot = TB376FC_CAM_SLOT_FRONT;
        oreq.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        oreq.fps_num     = 30U;

        Tb376fcCamRingSelftestResult res{};
        const int rc = tb376fc_cam_run_ring_selftest(
            &ops, &rails, &oreq, TB376FC_CAM_RING_SELFTEST_FRAMES,
            ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
            &res);
        CHECK(rc == TB376FC_CAM_OK);
        CHECK(res.sensor_chip_id == TB376FC_CAM_FRONT_GC08A8_ID_EXP);
        CHECK(res.frames_captured == 60U && res.frames_dropped == 0U);
        CHECK(res.slots_written_mask == 0x3fU);
        CHECK(res.first_frame_crc32 != res.last_frame_crc32);
        CHECK(res.last_frame_nzpx == TB376FC_CAM_GC08A8_TOTAL_PIXELS);
        CHECK(hw.ringSofCount >= 60U);
        CHECK(hw.tpgWriteCount == 0U && hw.ldob2Or4Writes == 0U);
        CHECK(res.smmu_fsr_clean && res.shutdown.all_off && !hw.gc08Streaming);

        /* Live streaming + GROUP_HOLD AE/Gain update on GC08A8 */
        hw.initDefaults();
        Tb376fcCamStreamCtx sctx{};
        CHECK(tb376fc_cam_stream_open(
            &ops, &rails, &oreq,
            ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
            &sctx) == TB376FC_CAM_OK);
        const auto *hdr = reinterpret_cast<const Tb376fcCamIpcRingHeader *>(ring.backing.data());
        CHECK(hdr->magic == TB376FC_CAM_IPC_RING_MAGIC);
        CHECK(hdr->active_state == TB376FC_CAM_RING_STATE_STREAMING);
        /* Slot 0 MUST be odd (1 = DMA armed) immediately after open; idle slots 1..3 even (0) */
        CHECK(hdr->slot_gen[0] == 1U && (hdr->slot_gen[0] & 1U) == 1U);
        CHECK(hdr->slot_gen[1] == 0U && hdr->slot_gen[2] == 0U && hdr->slot_gen[3] == 0U &&
              hdr->slot_gen[4] == 0U && hdr->slot_gen[5] == 0U);

        bool aeApplied = false;
        bool sawAeFlag = false;
        bool sawArmedOddNext = false;
        uint64_t prevSeq = 0ULL;
        for (uint32_t step = 0U; step < 160U && sctx.frames_captured < 8U; ++step) {
            bool ready = false;
            Tb376fcCamIpcFrameMeta meta{};
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &ready, &meta) == TB376FC_CAM_OK);
            if (ready) {
                tb376fc_cam_stream_touch_activity(&ops, &sctx);
                CHECK(meta.seq == prevSeq + 1ULL);
                /* Completed slot MUST be even (>=2) and next armed slot MUST already be odd! */
                CHECK((hdr->slot_gen[meta.slot_index] & 1U) == 0U && hdr->slot_gen[meta.slot_index] >= 2U);
                const uint32_t nextIdx = (meta.slot_index + 1U) % TB376FC_CAM_IPC_RING_SLOTS;
                CHECK((hdr->slot_gen[nextIdx] & 1U) == 1U);
                CHECK(hdr->slots[meta.slot_index].seq == meta.seq);
                prevSeq = meta.seq;
                if (meta.seq == 3ULL && !aeApplied) {
                    const size_t logBefore = hw.gc08I2cLog.size();
                    Tb376fcCamIpcAeGainReq aeq{};
                    aeq.abi_version    = TB376FC_CAM_IPC_ABI_VERSION;
                    aeq.exposure_lines = 800U;  /* 0x0320 */
                    aeq.gain_x256      = 1024U; /* 4.0x -> reg 0x1000 */
                    Tb376fcCamIpcAeGainResp aer{};
                    CHECK(tb376fc_cam_stream_apply_ae_gain(&ops, &sctx, &aeq, &aer) == TB376FC_CAM_OK);
                    CHECK(aer.applied_exposure_lines == 800U && aer.applied_gain_x256 == 1024U);
                    CHECK(hw.gc08I2cLog.size() == logBefore + 6U);
                    CHECK(hw.gc08I2cLog[logBefore + 0].first == TB376FC_CAM_GC08A8_REG_GROUP_HOLD &&
                          hw.gc08I2cLog[logBefore + 0].second == 0x01U);
                    CHECK(hw.gc08I2cLog[logBefore + 1].first == TB376FC_CAM_GC08A8_REG_EXP_HI &&
                          hw.gc08I2cLog[logBefore + 1].second == 0x03U);
                    CHECK(hw.gc08I2cLog[logBefore + 2].first == TB376FC_CAM_GC08A8_REG_EXP_LO &&
                          hw.gc08I2cLog[logBefore + 2].second == 0x20U);
                    CHECK(hw.gc08I2cLog[logBefore + 3].first == TB376FC_CAM_GC08A8_REG_GAIN_HI &&
                          hw.gc08I2cLog[logBefore + 3].second == 0x10U);
                    CHECK(hw.gc08I2cLog[logBefore + 4].first == TB376FC_CAM_GC08A8_REG_GAIN_LO &&
                          hw.gc08I2cLog[logBefore + 4].second == 0x00U);
                    CHECK(hw.gc08I2cLog[logBefore + 5].first == TB376FC_CAM_GC08A8_REG_GROUP_HOLD &&
                          hw.gc08I2cLog[logBefore + 5].second == 0x00U);
                    aeApplied = true;
                } else if (meta.seq == 4ULL) {
                    sawAeFlag = ((meta.flags & TB376FC_CAM_IPC_FLAG_AE_UPDATED) != 0U) &&
                                (meta.exposure_lines == 800U) && (meta.gain_x256 == 1024U);
                }
            } else {
                /* Active write slot AND pre-armed shadow slot MUST BOTH be odd (0 us post-SOF
                 * blind window; still leaves 4 full free slots = 133 ms consumer headroom!). */
                CHECK((hdr->slot_gen[sctx.write_slot % TB376FC_CAM_IPC_RING_SLOTS] & 1U) == 1U);
                if (sctx.next_armed_slot != sctx.write_slot &&
                    (hdr->slot_gen[sctx.next_armed_slot % TB376FC_CAM_IPC_RING_SLOTS] & 1U) == 1U) {
                    sawArmedOddNext = true;
                }
                mockMsleep(&hw, 1U);
            }
        }
        CHECK(sctx.frames_captured == 8U && aeApplied && sawAeFlag && sawArmedOddNext);
        /* Slot 0 wrapped on frame 7 (seq=1 -> gen=2, seq=7 -> gen=4) */
        CHECK(hdr->slot_gen[0] == 4U && hdr->slot_gen[1] == 4U);
        Tb376fcCamShutdownAudit aud{};
        CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud) == TB376FC_CAM_OK);
        CHECK(aud.all_off && hdr->active_state == TB376FC_CAM_RING_STATE_CLOSED);
        /* UAF guard: stream_close clears ring_va, so a redundant close after buffer free never touches ring! */
        CHECK(sctx.ring_va == nullptr);
        ring.backing.clear();
        ring.backing.shrink_to_fit();
        Tb376fcCamShutdownAudit aud2{};
        CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud2) == TB376FC_CAM_OK);
        CHECK(aud2.all_off);
    }

    /* 8C: Rear OV13B10 Mode 1 (4208x2368 16:9 crop) + empty Frame-0 recovery + live SetAeGain */
    {
        Tb376fcCamIpcModeReq mreq{};
        mreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        mreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        mreq.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        mreq.fps_num     = 30U;
        Tb376fcCamIpcModeResp mresp{};
        uint32_t ptBytes = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptBytes) == TB376FC_CAM_OK);

        MockCamHw hw;
        hw.continuousRingMode        = true;
        hw.rearPresent               = true;
        hw.rearId                    = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.simulateStickyCsidClear   = true;
        hw.injectStickyPhantomBufDone = true;
        hw.injectEmptyFrame0Eof      = true;
        hw.ringFramePeriodMs         = 2U;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
        MockSgRing ring;
        ring.init(mresp.ring_total_bytes, 0x8b0000000ULL, &hw);
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};

        Tb376fcCamIpcOpenReq oreq{};
        oreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        oreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        oreq.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        oreq.fps_num     = 30U;

        Tb376fcCamStreamCtx sctx{};
        CHECK(tb376fc_cam_stream_open(
            &ops, &rails, &oreq,
            ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
            &sctx) == TB376FC_CAM_OK);
        CHECK(hw.ov13ConfigBeforeCsiphyOk && hw.ov13OnlyStreamOnAfterArm);
        CHECK(hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0] ==
              TB376FC_CAM_OV13B10_16X9_IMG_CFG0);

        /* Verify 16:9 crop delta writes 0x380a=0x09, 0x380b=0x40 (height=2368) */
        bool sawCropHHi = false, sawCropHLo = false;
        for (const auto &kv : hw.ov13I2cLog) {
            if (kv.first == 0x380aU && kv.second == 0x09U) sawCropHHi = true;
            if (kv.first == 0x380bU && kv.second == 0x40U) sawCropHLo = true;
        }
        CHECK(sawCropHHi && sawCropHLo);

        const auto *hdrRear = reinterpret_cast<const Tb376fcCamIpcRingHeader *>(ring.backing.data());
        CHECK(hdrRear->slot_gen[0] == 1U); /* odd while Frame 0 armed */
        bool aeDone = false, sawAeFlag = false, sawEmptyFrame0StillOdd = false;
        for (uint32_t step = 0U; step < 180U && sctx.frames_captured < 7U; ++step) {
            bool ready = false;
            Tb376fcCamIpcFrameMeta meta{};
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &ready, &meta) == TB376FC_CAM_OK);
            if (ready) {
                tb376fc_cam_stream_touch_activity(&ops, &sctx);
                CHECK(meta.raw_height == 2368U && meta.raw_width == 4208U);
                CHECK((hdrRear->slot_gen[meta.slot_index] & 1U) == 0U);
                if (meta.seq == 2ULL && !aeDone) {
                    const size_t logBefore = hw.ov13I2cLog.size();
                    Tb376fcCamIpcAeGainReq aeq{};
                    aeq.abi_version    = TB376FC_CAM_IPC_ABI_VERSION;
                    aeq.exposure_lines = 1200U; /* 0x0004b0 */
                    aeq.gain_x256      = 512U;  /* 2.0x -> 0x0200 */
                    Tb376fcCamIpcAeGainResp aer{};
                    CHECK(tb376fc_cam_stream_apply_ae_gain(&ops, &sctx, &aeq, &aer) == TB376FC_CAM_OK);
                    CHECK(hw.ov13I2cLog.size() == logBefore + 9U);
                    CHECK(hw.ov13I2cLog[logBefore + 0].first == TB376FC_CAM_OV13B10_REG_GROUP_HOLD &&
                          hw.ov13I2cLog[logBefore + 0].second == 0x00U);
                    CHECK(hw.ov13I2cLog[logBefore + 2].first == TB376FC_CAM_OV13B10_REG_EXP_1 &&
                          hw.ov13I2cLog[logBefore + 2].second == 0x04U);
                    CHECK(hw.ov13I2cLog[logBefore + 3].first == TB376FC_CAM_OV13B10_REG_EXP_0 &&
                          hw.ov13I2cLog[logBefore + 3].second == 0xb0U);
                    CHECK(hw.ov13I2cLog[logBefore + 4].first == TB376FC_CAM_OV13B10_REG_GAIN_HI &&
                          hw.ov13I2cLog[logBefore + 4].second == 0x02U);
                    CHECK(hw.ov13I2cLog[logBefore + 5].first == TB376FC_CAM_OV13B10_REG_GAIN_LO &&
                          hw.ov13I2cLog[logBefore + 5].second == 0x00U);
                    /* Factory malbec_ov13b10.so 0x37c9 parity: gain >= 1.5x (512 >= 384) -> 0x60 */
                    CHECK(hw.ov13I2cLog[logBefore + 6].first == TB376FC_CAM_OV13B10_REG_AGAIN_TUNE &&
                          hw.ov13I2cLog[logBefore + 6].second == TB376FC_CAM_OV13B10_AGAIN_TUNE_HI);
                    CHECK(hw.ov13I2cLog[logBefore + 7].second == 0x10U &&
                          hw.ov13I2cLog[logBefore + 8].second == 0xa0U);

                    /* Verify daytime low-gain threshold boundary: 1.0x (256 < 384) -> 0x64, 1.496x (383 < 384) -> 0x64, 1.5x (384) -> 0x60 */
                    const size_t logLo = hw.ov13I2cLog.size();
                    aeq.exposure_lines = 100U;
                    aeq.gain_x256      = 256U; /* 1.0x daytime */
                    CHECK(tb376fc_cam_stream_apply_ae_gain(&ops, &sctx, &aeq, &aer) == TB376FC_CAM_OK);
                    CHECK(hw.ov13I2cLog.size() == logLo + 9U);
                    CHECK(hw.ov13I2cLog[logLo + 6].first == TB376FC_CAM_OV13B10_REG_AGAIN_TUNE &&
                          hw.ov13I2cLog[logLo + 6].second == TB376FC_CAM_OV13B10_AGAIN_TUNE_LO);

                    const size_t logThrLo = hw.ov13I2cLog.size();
                    aeq.gain_x256 = 383U; /* just below 1.5x */
                    CHECK(tb376fc_cam_stream_apply_ae_gain(&ops, &sctx, &aeq, &aer) == TB376FC_CAM_OK);
                    CHECK(hw.ov13I2cLog[logThrLo + 6].first == TB376FC_CAM_OV13B10_REG_AGAIN_TUNE &&
                          hw.ov13I2cLog[logThrLo + 6].second == TB376FC_CAM_OV13B10_AGAIN_TUNE_LO);

                    const size_t logThrHi = hw.ov13I2cLog.size();
                    aeq.exposure_lines = 1200U;
                    aeq.gain_x256      = 384U; /* exact 1.5x */
                    CHECK(tb376fc_cam_stream_apply_ae_gain(&ops, &sctx, &aeq, &aer) == TB376FC_CAM_OK);
                    CHECK(hw.ov13I2cLog[logThrHi + 6].first == TB376FC_CAM_OV13B10_REG_AGAIN_TUNE &&
                          hw.ov13I2cLog[logThrHi + 6].second == TB376FC_CAM_OV13B10_AGAIN_TUNE_HI);
                    aeDone = true;
                } else if (meta.seq == 3ULL) {
                    sawAeFlag = ((meta.flags & TB376FC_CAM_IPC_FLAG_AE_UPDATED) != 0U);
                }
            } else {
                if (sctx.frames_dropped == 1U && sctx.frames_captured == 0U && hdrRear->slot_gen[0] == 1U) {
                    sawEmptyFrame0StillOdd = true;
                }
                mockMsleep(&hw, 1U);
            }
        }
        CHECK(sctx.frames_captured == 7U && sctx.frames_dropped == 1U && sctx.slots_written_mask == 0x3fU);
        CHECK(aeDone && sawAeFlag && sawEmptyFrame0StillOdd);
        /* Subtest 8C-2: Prove simultaneous CAMIF_EOF|CAMIF_SOF self-healing drop & CB_ACTLR=1 */
        {
            const int rearCb = hw.findBoundSmmuCbForIfe();
            CHECK(rearCb >= 0);
            const uint64_t cbBase = TB376FC_CAM_APPS_SMMU_BASE +
                ((static_cast<uint64_t>(sctx.smmu.global_pages) + static_cast<uint64_t>(rearCb)) * sctx.smmu.page_size);
            CHECK((hw.regs[cbBase + TB376FC_CAM_SMMU_CB_ACTLR] & TB376FC_CAM_SMMU_CB_ACTLR_COH_BIT) != 0U);

            /* Force simultaneous EOF+SOF with next_armed_slot == write_slot (missed SOF race) */
            const uint32_t curS = sctx.write_slot % TB376FC_CAM_IPC_RING_SLOTS;
            sctx.next_armed_slot = curS;
            const uint64_t capBefore = sctx.frames_captured;
            const uint64_t drpBefore = sctx.frames_dropped;
            hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] =
                TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF | TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
            bool readyDrop = true;
            Tb376fcCamIpcFrameMeta metaDrop{};
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &readyDrop, &metaDrop) == TB376FC_CAM_OK);
            CHECK(!readyDrop);
            CHECK(sctx.frames_captured == capBefore && sctx.frames_dropped == drpBefore + 1ULL);
            CHECK(sctx.write_slot == curS);
            CHECK(sctx.next_armed_slot == ((curS + 1U) % TB376FC_CAM_IPC_RING_SLOTS));
            CHECK((hdrRear->slot_gen[curS] & 1U) == 1U); /* stayed ODD — never published overwritten slot! */

            /* Now force simultaneous EOF+SOF with next_armed_slot != curS (happy overlap path) */
            hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] =
                TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF | TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
            bool readyOk = false;
            Tb376fcCamIpcFrameMeta metaOk{};
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &readyOk, &metaOk) == TB376FC_CAM_OK);
            CHECK(readyOk && metaOk.slot_index == curS);
            CHECK((hdrRear->slot_gen[curS] & 1U) == 0U);
            const uint32_t expectHwNow = (curS + 1U) % TB376FC_CAM_IPC_RING_SLOTS;
            const uint32_t expectNext2 = (curS + 2U) % TB376FC_CAM_IPC_RING_SLOTS;
            CHECK(sctx.write_slot == expectHwNow && sctx.next_armed_slot == expectNext2);
            CHECK((hdrRear->slot_gen[expectHwNow] & 1U) == 1U);
            CHECK((hdrRear->slot_gen[expectNext2] & 1U) == 1U);
            /* Remaining 4 slots (including just-completed curS) MUST stay EVEN (4 free slots = 133 ms). */
            for (uint32_t k = 1U; k <= 4U; ++k) {
                const uint32_t freeIdx = (expectNext2 + k) % TB376FC_CAM_IPC_RING_SLOTS;
                CHECK((hdrRear->slot_gen[freeIdx] & 1U) == 0U);
            }
        }
        Tb376fcCamShutdownAudit aud{};
        CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud) == TB376FC_CAM_OK);
        CHECK(aud.all_off && !hw.ov13Streaming && hw.ldob2Or4Writes == 0U && hw.tpgWriteCount == 0U);
    }

    /* 8D: Mid-stream hard safety aborts: 2s idle timeout, 55C thermal, S2Idle sleep, SMMU fault, forbidden PA */
    {
        Tb376fcCamIpcModeReq mreq{};
        mreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        mreq.sensor_slot = TB376FC_CAM_SLOT_TPG;
        mreq.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        mreq.fps_num     = 30U;
        Tb376fcCamIpcModeResp mresp{};
        uint32_t ptBytes = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptBytes) == TB376FC_CAM_OK);

        Tb376fcCamIpcOpenReq oreq{};
        oreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        oreq.sensor_slot = TB376FC_CAM_SLOT_TPG;
        oreq.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        oreq.fps_num     = 30U;

        /* (1) Hard 2.0 s idle watchdog when client stops refreshing activity */
        {
            MockCamHw hw;
            hw.continuousRingMode = true;
            hw.ringFramePeriodMs  = 2U;
            hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
            MockSgRing ring;
            ring.init(mresp.ring_total_bytes, 0x8c0000000ULL, &hw);
            hw.initDefaults();
            Tb376fcCamHwOps ops = makeOps(&hw);
            Tb376fcCamRailState rails{};
            Tb376fcCamStreamCtx sctx{};
            CHECK(tb376fc_cam_stream_open(
                &ops, &rails, &oreq, ptPool.data(), ptPoolPa, ptBytes,
                ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
                &sctx) == TB376FC_CAM_OK);
            /* Advance time past 2.0 s idle timeout without touch_activity */
            hw.nowNs += TB376FC_CAM_WATCHDOG_NS + 1000000ULL;
            bool ready = false;
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &ready, nullptr) == TB376FC_CAM_ERR_WATCHDOG);
            CHECK(sctx.watchdog_tripped);
            Tb376fcCamShutdownAudit aud{};
            CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud) == TB376FC_CAM_OK);
            const auto *hdr = reinterpret_cast<const Tb376fcCamIpcRingHeader *>(ring.backing.data());
            CHECK(aud.all_off && hdr->active_state == TB376FC_CAM_RING_STATE_ERROR);
        }

        /* (2) Mid-stream 55.0 degC thermal cutoff -> immediate abort + off=1 */
        {
            MockCamHw hw;
            hw.continuousRingMode       = true;
            hw.ringFramePeriodMs        = 2U;
            hw.ringInjectThermalAtFrame = 3U;
            hw.ringInjectThermalTempDc  = 960;
            hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
            MockSgRing ring;
            ring.init(mresp.ring_total_bytes, 0x8c1000000ULL, &hw);
            hw.initDefaults();
            Tb376fcCamHwOps ops = makeOps(&hw);
            Tb376fcCamRailState rails{};
            Tb376fcCamStreamCtx sctx{};
            CHECK(tb376fc_cam_stream_open(
                &ops, &rails, &oreq, ptPool.data(), ptPoolPa, ptBytes,
                ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
                &sctx) == TB376FC_CAM_OK);
            int gotRc = TB376FC_CAM_OK;
            for (uint32_t i = 0U; i < 40U && gotRc == TB376FC_CAM_OK; ++i) {
                bool ready = false;
                gotRc = tb376fc_cam_stream_poll_step(&ops, &sctx, &ready, nullptr);
                if (ready) {
                    tb376fc_cam_stream_touch_activity(&ops, &sctx);
                    if (sctx.frames_captured == 3U) {
                        hw.nowNs += 260000000ULL; /* trigger 250ms TSENS poll */
                    }
                } else {
                    mockMsleep(&hw, 1U);
                }
            }
            CHECK(gotRc == TB376FC_CAM_ERR_THERMAL && sctx.thermal_tripped);
            Tb376fcCamShutdownAudit aud{};
            CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud) == TB376FC_CAM_OK);
            CHECK(aud.all_off);
        }

        /* (3) Mid-stream S2Idle sleep abort -> immediate abort + off=1 */
        {
            MockCamHw hw;
            hw.continuousRingMode     = true;
            hw.ringFramePeriodMs      = 2U;
            hw.ringInjectSleepAtFrame = 3U;
            hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
            MockSgRing ring;
            ring.init(mresp.ring_total_bytes, 0x8c2000000ULL, &hw);
            hw.initDefaults();
            Tb376fcCamHwOps ops = makeOps(&hw);
            Tb376fcCamRailState rails{};
            Tb376fcCamStreamCtx sctx{};
            CHECK(tb376fc_cam_stream_open(
                &ops, &rails, &oreq, ptPool.data(), ptPoolPa, ptBytes,
                ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
                &sctx) == TB376FC_CAM_OK);
            int gotRc = TB376FC_CAM_OK;
            for (uint32_t i = 0U; i < 40U && gotRc == TB376FC_CAM_OK; ++i) {
                bool ready = false;
                gotRc = tb376fc_cam_stream_poll_step(&ops, &sctx, &ready, nullptr);
                if (ready) {
                    tb376fc_cam_stream_touch_activity(&ops, &sctx);
                } else {
                    mockMsleep(&hw, 1U);
                }
            }
            CHECK(gotRc == TB376FC_CAM_ERR_SLEEP_ABORT);
            Tb376fcCamShutdownAudit aud{};
            CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud) == TB376FC_CAM_OK);
            CHECK(aud.all_off);
        }

        /* (4) Mid-stream SMMU CB_FSR fault -> immediate ERR_SMMU + off=1 */
        {
            MockCamHw hw;
            hw.continuousRingMode         = true;
            hw.ringFramePeriodMs          = 2U;
            hw.ringInjectSmmuFaultAtFrame = 4U;
            hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
            MockSgRing ring;
            ring.init(mresp.ring_total_bytes, 0x8c3000000ULL, &hw);
            hw.initDefaults();
            Tb376fcCamHwOps ops = makeOps(&hw);
            Tb376fcCamRailState rails{};
            Tb376fcCamStreamCtx sctx{};
            CHECK(tb376fc_cam_stream_open(
                &ops, &rails, &oreq, ptPool.data(), ptPoolPa, ptBytes,
                ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
                &sctx) == TB376FC_CAM_OK);
            int gotRc = TB376FC_CAM_OK;
            for (uint32_t i = 0U; i < 50U && gotRc == TB376FC_CAM_OK; ++i) {
                bool ready = false;
                gotRc = tb376fc_cam_stream_poll_step(&ops, &sctx, &ready, nullptr);
                if (ready) {
                    tb376fc_cam_stream_touch_activity(&ops, &sctx);
                } else {
                    mockMsleep(&hw, 1U);
                }
            }
            CHECK(gotRc == TB376FC_CAM_ERR_SMMU);
            Tb376fcCamShutdownAudit aud{};
            CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud) == TB376FC_CAM_OK);
            CHECK(aud.all_off);
        }

        /* (5) Forbidden camera carveout PA in ring_page_pas rejected BEFORE touching HW */
        {
            MockCamHw hw;
            hw.continuousRingMode = true;
            hw.forbidTpgWrites    = true;
            hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
            MockSgRing ring;
            ring.init(mresp.ring_total_bytes, 0x8c4000000ULL, &hw);
            ring.pagePas[4] = 0x94f00000ULL; /* forbidden camera_region carveout! */
            hw.initDefaults();
            Tb376fcCamHwOps ops = makeOps(&hw);
            Tb376fcCamRailState rails{};
            Tb376fcCamStreamCtx sctx{};
            const int rc = tb376fc_cam_stream_open(
                &ops, &rails, &oreq, ptPool.data(), ptPoolPa, ptBytes,
                ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
                &sctx);
            CHECK(rc == TB376FC_CAM_ERR_FORBIDDEN_PA);
            CHECK(hw.ifeAccessCount == 0U && hw.tpgWriteCount == 0U && hw.rpmhLog.empty());
        }

        /* 8E (): Async S2Idle/worker teardown MUST NOT unmap userspace ring mid-read;
         * synchronous clientClose / SEL_CLOSE_POWER_OFF / open rollback MUST unmap cleanly. */
        {
            CHECK(!tb376fc_cam_should_unmap_user_ring(TB376FC_CAM_TEARDOWN_ASYNC_SLEEP));
            CHECK(!tb376fc_cam_should_unmap_user_ring(TB376FC_CAM_TEARDOWN_ASYNC_WORKER));
            CHECK(tb376fc_cam_should_unmap_user_ring(TB376FC_CAM_TEARDOWN_CLIENT_CLOSE));
            CHECK(tb376fc_cam_should_unmap_user_ring(TB376FC_CAM_TEARDOWN_SEL_CLOSE));
            CHECK(tb376fc_cam_should_unmap_user_ring(TB376FC_CAM_TEARDOWN_OPEN_ROLLBACK));

            /* Verify mid-stream S2Idle abort powers HW off (all_off=1) and marks RingHeader ERROR
             * while ring backing remains readable for any in-flight userspace ISP thread. */
            MockCamHw hw;
            hw.continuousRingMode = true;
            hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
            MockSgRing ring;
            ring.init(mresp.ring_total_bytes, 0x8c5000000ULL, &hw);
            hw.initDefaults();
            Tb376fcCamHwOps ops = makeOps(&hw);
            Tb376fcCamRailState rails{};
            Tb376fcCamStreamCtx sctx{};
            CHECK(tb376fc_cam_stream_open(
                &ops, &rails, &oreq, ptPool.data(), ptPoolPa, ptBytes,
                ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
                &sctx) == TB376FC_CAM_OK);
            bool ready = false;
            Tb376fcCamIpcFrameMeta meta{};
            for (uint32_t i = 0U; i < 40U && !ready; ++i) {
                CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &ready, &meta) == TB376FC_CAM_OK);
                if (!ready) {
                    mockMsleep(&hw, 1U);
                }
            }
            CHECK(ready && meta.seq == 1ULL);
            hw.sleepReq = true;
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &ready, nullptr) == TB376FC_CAM_ERR_SLEEP_ABORT);
            Tb376fcCamShutdownAudit aud{};
            CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud) == TB376FC_CAM_OK);
            CHECK(aud.all_off && !sctx.active);
            const auto *hdr = reinterpret_cast<const Tb376fcCamIpcRingHeader *>(ring.backing.data());
            CHECK(hdr->active_state == TB376FC_CAM_RING_STATE_ERROR);
            CHECK(hdr->last_error == TB376FC_CAM_ERR_SLEEP_ABORT);
            CHECK(hdr->latest_seq == 1ULL);
        }
    }
}

void testSuite9VcmHysteresisAndRecovery() {
    std::vector<uint8_t> ptPool(TB376FC_CAM_RING_PT_POOL_MAX_BYTES, 0U);
    const uint64_t ptPoolPa = 0x896000000ULL;

    /* 9A: Rear GT9772 VCM power-up (ldob14), 4-reg init, DAC=243, live SetFocusDac, smooth park & LDOB14 OFF */
    {
        Tb376fcCamIpcModeReq mreq{};
        mreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        mreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        mreq.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        mreq.fps_num     = 30U;
        Tb376fcCamIpcModeResp mresp{};
        uint32_t ptBytes = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptBytes) == TB376FC_CAM_OK);

        MockCamHw hw;
        hw.continuousRingMode = true;
        hw.rearPresent        = true;
        hw.rearId             = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.vcmPresent         = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
        MockSgRing ring;
        ring.init(mresp.ring_total_bytes, 0x8d0000000ULL, &hw);
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamIpcOpenReq oreq{};
        oreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        oreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        oreq.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        oreq.fps_num     = 30U;

        Tb376fcCamStreamCtx sctx{};
        CHECK(tb376fc_cam_stream_open(
            &ops, &rails, &oreq, ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
            &sctx) == TB376FC_CAM_OK);
        CHECK(sctx.vcm_powered && sctx.vcm_ready && sctx.vcm_dac == TB376FC_CAM_VCM_GT9772_DAC_DEFAULT);
        CHECK(rails.ldob14_on == 1U);
        CHECK(hw.vcmI2cLog.size() == 5U);
        CHECK(hw.vcmI2cLog[0].first == 0x0bU && hw.vcmI2cLog[0].second == 0x50U);
        CHECK(hw.vcmI2cLog[1].first == 0x02U && hw.vcmI2cLog[1].second == 0x02U);
        CHECK(hw.vcmI2cLog[2].first == 0x06U && hw.vcmI2cLog[2].second == 0x00U);
        CHECK(hw.vcmI2cLog[3].first == 0x07U && hw.vcmI2cLog[3].second == 0x08U);
        CHECK(hw.vcmI2cLog[4].first == 0x03U && hw.vcmI2cLog[4].second == TB376FC_CAM_VCM_GT9772_DAC_DEFAULT);
        CHECK(hw.vcmLastDac == TB376FC_CAM_VCM_GT9772_DAC_DEFAULT);

        /* Live focus move + >1023 clamp */
        CHECK(tb376fc_cam_stream_set_focus_dac(&ops, &sctx, 354U) == TB376FC_CAM_OK);
        CHECK(sctx.vcm_dac == 354U && hw.vcmLastDac == 354U);
        CHECK(tb376fc_cam_stream_set_focus_dac(&ops, &sctx, 2000U) == TB376FC_CAM_OK);
        CHECK(sctx.vcm_dac == TB376FC_CAM_VCM_GT9772_DAC_MAX && hw.vcmLastDac == TB376FC_CAM_VCM_GT9772_DAC_MAX);

        /* Close MUST soft-park DAC to 0 and power LDOB14 OFF */
        Tb376fcCamShutdownAudit aud{};
        CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud) == TB376FC_CAM_OK);
        CHECK(aud.all_off && aud.dedicated_rails_off && rails.ldob14_on == 0U);
        CHECK(!sctx.vcm_powered && !sctx.vcm_ready && sctx.vcm_dac == 0U);
        CHECK(hw.vcmLastDac == 0U);
        CHECK(hw.vcmI2cLog.size() == 9U);
        CHECK(hw.vcmI2cLog[7].first == 0x03U && hw.vcmI2cLog[7].second == 511U);
        CHECK(hw.vcmI2cLog[8].first == 0x03U && hw.vcmI2cLog[8].second == 0U);

        /* 9B: Non-fatal GT9772 NACK fallback — Rear still streams cleanly & releases LDOB14 immediately */
        hw.initDefaults();
        hw.vcmPresent = false;
        Tb376fcCamStreamCtx sctx2{};
        CHECK(tb376fc_cam_stream_open(
            &ops, &rails, &oreq, ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
            &sctx2) == TB376FC_CAM_OK);
        CHECK(!sctx2.vcm_powered && !sctx2.vcm_ready && rails.ldob14_on == 0U);
        CHECK(tb376fc_cam_stream_set_focus_dac(&ops, &sctx2, 243U) == TB376FC_CAM_ERR_STATE);
        Tb376fcCamShutdownAudit aud2{};
        CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx2, &aud2) == TB376FC_CAM_OK);
        CHECK(aud2.all_off);
    }

    /* 9C: Thermal hysteresis (85.0 set / 80.0 clear / 95.0 cutoff) + instantaneous temp + GROUP_HOLD release on NACK */
    {
        Tb376fcCamIpcModeReq mreq{};
        mreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        mreq.sensor_slot = TB376FC_CAM_SLOT_FRONT;
        mreq.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        mreq.fps_num     = 30U;
        Tb376fcCamIpcModeResp mresp{};
        uint32_t ptBytes = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptBytes) == TB376FC_CAM_OK);

        MockCamHw hw;
        hw.continuousRingMode = true;
        hw.frontGc08Present   = true;
        hw.frontOv08Present   = false;
        hw.ringFramePeriodMs  = 2U;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
        MockSgRing ring;
        ring.init(mresp.ring_total_bytes, 0x8d2000000ULL, &hw);
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamIpcOpenReq oreq{};
        oreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        oreq.sensor_slot = TB376FC_CAM_SLOT_FRONT;
        oreq.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        oreq.fps_num     = 30U;

        Tb376fcCamStreamCtx sctx{};
        CHECK(tb376fc_cam_stream_open(
            &ops, &rails, &oreq, ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
            &sctx) == TB376FC_CAM_OK);
        CHECK(sctx.mode.bayer_order == TB376FC_CAM_BAYER_RGGB);

        auto waitFrame = [&](Tb376fcCamIpcFrameMeta *outM) -> int {
            for (uint32_t i = 0U; i < 40U; ++i) {
                bool rdy = false;
                int rc = tb376fc_cam_stream_poll_step(&ops, &sctx, &rdy, outM);
                if (rc != TB376FC_CAM_OK) return rc;
                if (rdy) {
                    tb376fc_cam_stream_touch_activity(&ops, &sctx);
                    return TB376FC_CAM_OK;
                }
                mockMsleep(&hw, 1U);
            }
            return TB376FC_CAM_ERR_DMA_TIMEOUT;
        };

        Tb376fcCamIpcFrameMeta fm{};
        hw.setTsensTemp(855); /* >= 85.0 degC -> THERMAL_WARN set */
        hw.nowNs += 260000000ULL;
        CHECK(waitFrame(&fm) == TB376FC_CAM_OK);
        CHECK((fm.flags & TB376FC_CAM_IPC_FLAG_THERMAL_WARN) != 0U && fm.temp_deci_c == 855);

        hw.setTsensTemp(815); /* 81.5 degC (> 80.0 clear) -> stays WARN */
        hw.nowNs += 260000000ULL;
        CHECK(waitFrame(&fm) == TB376FC_CAM_OK);
        CHECK((fm.flags & TB376FC_CAM_IPC_FLAG_THERMAL_WARN) != 0U && fm.temp_deci_c == 815);

        hw.setTsensTemp(795); /* <= 80.0 degC -> WARN clears & live temp drops! */
        hw.nowNs += 260000000ULL;
        CHECK(waitFrame(&fm) == TB376FC_CAM_OK);
        CHECK((fm.flags & TB376FC_CAM_IPC_FLAG_THERMAL_WARN) == 0U && fm.temp_deci_c == 795);

        /* AE CCI NACK MUST release GC08A8 GROUP_HOLD (0x05ce = 0x00) */
        const size_t logBefore = hw.gc08I2cLog.size();
        hw.injectNextGc08WriteNack = true;
        Tb376fcCamIpcAeGainReq aeq{};
        aeq.abi_version    = TB376FC_CAM_IPC_ABI_VERSION;
        aeq.exposure_lines = 700U;
        aeq.gain_x256      = 512U;
        Tb376fcCamIpcAeGainResp aer{};
        CHECK(tb376fc_cam_stream_apply_ae_gain(&ops, &sctx, &aeq, &aer) == TB376FC_CAM_ERR_CCI_NACK);
        CHECK(hw.gc08I2cLog.size() == logBefore + 1U);
        CHECK(hw.gc08I2cLog.back().first == TB376FC_CAM_GC08A8_REG_GROUP_HOLD &&
              hw.gc08I2cLog.back().second == 0x00U);

        /* Subtest 9D: Bug 2B regression — wmFrameEnd firing before CAMIF_EOF inside VBI MUST NOT
         * double-trigger on the trailing CAMIF_EOF or publish an unwritten (zero/black) slot! */
        {
            const uint64_t ib = TB376FC_CAM_IFELITE0_BASE;
            const uint64_t seqBefore  = sctx.seq;
            const uint64_t dropBefore = sctx.frames_dropped;
            const uint32_t curSlot    = sctx.write_slot;
            const uint32_t expNext    = (curSlot + 1U) % TB376FC_CAM_IPC_RING_SLOTS;

            /* 1. Frame N SOF arrives -> pre-arms expNext in shadow */
            hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
            hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = 0U;
            bool rdySof = true;
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdySof, nullptr) == TB376FC_CAM_OK);
            CHECK(!rdySof && sctx.write_slot == curSlot && sctx.next_armed_slot == expNext);

            /* 2. Frame N finishes WM0 DMA (wmFrameEnd=true) BEFORE CAMIF_EOF asserts */
            const uint32_t curEndAddr =
                (sctx.slot_iovas[curSlot] + sctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            std::memset(ring.backing.data() + sctx.slot_offsets[curSlot], 0x5AU, sctx.mode.raw_frame_bytes);
            std::memset(ring.backing.data() + sctx.slot_offsets[expNext], 0x00U, sctx.mode.raw_frame_bytes);
            hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = 0U;
            hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = curEndAddr;
            bool rdyWm = false;
            Tb376fcCamIpcFrameMeta wmMeta{};
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyWm, &wmMeta) == TB376FC_CAM_OK);
            CHECK(rdyWm && wmMeta.seq == seqBefore + 1ULL && wmMeta.slot_index == curSlot);
            CHECK(sctx.write_slot == expNext && sctx.vbi_eof_consumed);

            /* 3. Trailing CAMIF_EOF for Frame N arrives microseconds later (still before Frame N+1 SOF!)
             *    MUST be absorbed cleanly: ready=false, write_slot stays expNext, zero black frame published! */
            hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
            hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = 0U;
            hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = curEndAddr;
            bool rdyDup = true;
            Tb376fcCamIpcFrameMeta dupMeta{};
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyDup, &dupMeta) == TB376FC_CAM_OK);
            CHECK(!rdyDup);
            CHECK(sctx.write_slot == expNext);
            CHECK(sctx.seq == seqBefore + 1ULL);
            CHECK(sctx.frames_dropped == dropBefore);
            CHECK(!sctx.vbi_eof_consumed);
            CHECK((hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] & TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF) == 0U);

            /* 4. Frame N+1 arrives cleanly into expNext and publishes in lockstep! */
            hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
            bool rdySof2 = true;
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdySof2, nullptr) == TB376FC_CAM_OK);
            CHECK(!rdySof2 && sctx.write_slot == expNext);

            const uint32_t nextEndAddr =
                (sctx.slot_iovas[expNext] + sctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            std::memset(ring.backing.data() + sctx.slot_offsets[expNext], 0xA5U, sctx.mode.raw_frame_bytes);
            hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
            hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = nextEndAddr;
            bool rdyNext = false;
            Tb376fcCamIpcFrameMeta nextMeta{};
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyNext, &nextMeta) == TB376FC_CAM_OK);
            CHECK(rdyNext && nextMeta.seq == seqBefore + 2ULL && nextMeta.slot_index == expNext);
            CHECK(ring.backing[sctx.slot_offsets[expNext]] == 0xA5U);

            /* 5. VBI+SOF overlap case (GC08A8 ~1.3 ms VBI): Frame N+2 completes via wmFrameEnd
             *    before CAMIF_EOF, then 2 ms later Poll T+1 sees BOTH Frame N+2's trailing CAMIF_EOF
             *    AND Frame N+3's CAMIF_SOF! MUST absorb trailing CAMIF_EOF and pre-arm slot(N+4)
             *    with ZERO false drops & ZERO DROPPED_BEFORE discontinuity! */
            const uint32_t ovSlot  = sctx.write_slot;
            const uint32_t ovNext  = (ovSlot + 1U) % TB376FC_CAM_IPC_RING_SLOTS;
            const uint32_t ovNext2 = (ovNext + 1U) % TB376FC_CAM_IPC_RING_SLOTS;
            hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
            hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = 0U;
            bool rdyOvSof = true;
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyOvSof, nullptr) == TB376FC_CAM_OK);
            CHECK(!rdyOvSof && sctx.write_slot == ovSlot && sctx.next_armed_slot == ovNext);

            const uint32_t ovEndAddr =
                (sctx.slot_iovas[ovSlot] + sctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            std::memset(ring.backing.data() + sctx.slot_offsets[ovSlot], 0x3CU, sctx.mode.raw_frame_bytes);
            hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = 0U;
            hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = ovEndAddr;
            bool rdyOvWm = false;
            Tb376fcCamIpcFrameMeta ovMeta{};
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyOvWm, &ovMeta) == TB376FC_CAM_OK);
            CHECK(rdyOvWm && ovMeta.seq == seqBefore + 3ULL && ovMeta.slot_index == ovSlot);
            CHECK(sctx.write_slot == ovNext && sctx.next_armed_slot == ovNext && sctx.vbi_eof_consumed);

            /* 2 ms later (< 15 ms): trailing CAMIF_EOF(N+2) | CAMIF_SOF(N+3) arrive together! */
            hw.nowNs += 2000000ULL;
            hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] =
                TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF | TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
            hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = 0U;
            hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = ovEndAddr;
            bool rdyOvBoth = true;
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyOvBoth, nullptr) == TB376FC_CAM_OK);
            CHECK(!rdyOvBoth);
            CHECK(sctx.write_slot == ovNext);
            CHECK(sctx.next_armed_slot == ovNext2);
            CHECK(sctx.frames_dropped == dropBefore);
            CHECK(!sctx.dropped_before_next);
            CHECK(!sctx.vbi_eof_consumed);
            CHECK((hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] &
                   (TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF | TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF)) == 0U);

            /* Frame N+3 completes cleanly in ovNext with 0 drops & DROPPED_BEFORE==0 */
            const uint32_t ovNextEndAddr =
                (sctx.slot_iovas[ovNext] + sctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            std::memset(ring.backing.data() + sctx.slot_offsets[ovNext], 0xC3U, sctx.mode.raw_frame_bytes);
            hw.nowNs += 31000000ULL;
            hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
            hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = ovNextEndAddr;
            bool rdyOv3 = false;
            Tb376fcCamIpcFrameMeta ovMeta3{};
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyOv3, &ovMeta3) == TB376FC_CAM_OK);
            CHECK(rdyOv3 && ovMeta3.seq == seqBefore + 4ULL && ovMeta3.slot_index == ovNext);
            CHECK((ovMeta3.flags & TB376FC_CAM_IPC_FLAG_DROPPED_BEFORE) == 0U);
            CHECK(sctx.frames_dropped == dropBefore);
        }

        /* Subtest 9E: stall timeout (1.5 s < 2.2 s userspace) MUST fire even on
         * SOF-only bursts (CAMIF_SOF without CAMIF_EOF/wmFrameEnd) so truncated-frame /
         * RDI0-overflow stalls never bypass the kernel watchdog! */
        {
            CHECK(TB376FC_CAM_RING_STALL_TIMEOUT_NS == UINT64_C(1500000000));
            const uint64_t ib = TB376FC_CAM_IFELITE0_BASE;
            sctx.last_frame_ns = hw.nowNs;
            sctx.last_activity_ns = hw.nowNs;
            hw.nowNs += TB376FC_CAM_RING_STALL_TIMEOUT_NS - UINT64_C(1000000);
            sctx.last_activity_ns = hw.nowNs;
            hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
            hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = 0U;
            bool rdyPre = true;
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyPre, nullptr) == TB376FC_CAM_OK);
            CHECK(!rdyPre);

            hw.nowNs += UINT64_C(2000000); /* crosses 1.5 s stall threshold while SOF keeps firing */
            sctx.last_activity_ns = hw.nowNs;
            hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
            hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = 0U;
            bool rdyStall = true;
            CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyStall, nullptr) == TB376FC_CAM_ERR_DMA_TIMEOUT);
            CHECK(!rdyStall);
            CHECK(sctx.last_error == TB376FC_CAM_ERR_DMA_TIMEOUT);
        }

        Tb376fcCamShutdownAudit aud{};
        CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud) == TB376FC_CAM_OK);
        CHECK(aud.all_off);
    }

    /* Subtest 9F: S2Idle sleep-abort last_error (-20) propagation before wakeup & stream_close */
    {
        Tb376fcCamIpcModeReq mreq{};
        mreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        mreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        mreq.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        mreq.fps_num     = 30U;
        Tb376fcCamIpcModeResp mresp{};
        uint32_t ptBytes = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptBytes) == TB376FC_CAM_OK);

        MockCamHw hw;
        hw.continuousRingMode = true;
        hw.rearPresent        = true;
        hw.rearId             = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.vcmPresent         = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
        MockSgRing ring;
        ring.init(mresp.ring_total_bytes, 0x8d0000000ULL, &hw);
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};

        Tb376fcCamIpcOpenReq oreq{};
        oreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        oreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        oreq.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        oreq.fps_num     = 30U;

        Tb376fcCamStreamCtx sctx{};
        CHECK(tb376fc_cam_stream_open(
                  &ops, &rails, &oreq,
                  ptPool.data(), ptPoolPa, ptBytes,
                  ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
                  &sctx) == TB376FC_CAM_OK);
        auto *hdr = reinterpret_cast<Tb376fcCamIpcRingHeader *>(ring.backing.data());
        CHECK(hdr->active_state == TB376FC_CAM_RING_STATE_STREAMING);
        CHECK(hdr->last_error == TB376FC_CAM_OK);

        /* Non-sleep origins must NOT inject TB376FC_CAM_ERR_SLEEP_ABORT (-20) */
        int streamErr = TB376FC_CAM_OK;
        tb376fc_cam_stream_mark_teardown_origin(&sctx, ring.backing.data(), TB376FC_CAM_TEARDOWN_CLIENT_CLOSE, &streamErr);
        tb376fc_cam_stream_mark_teardown_origin(&sctx, ring.backing.data(), TB376FC_CAM_TEARDOWN_SEL_CLOSE, &streamErr);
        tb376fc_cam_stream_mark_teardown_origin(&sctx, ring.backing.data(), TB376FC_CAM_TEARDOWN_OPEN_ROLLBACK, &streamErr);
        tb376fc_cam_stream_mark_teardown_origin(&sctx, ring.backing.data(), TB376FC_CAM_TEARDOWN_ASYNC_WORKER, &streamErr);
        CHECK(streamErr == TB376FC_CAM_OK);
        CHECK(sctx.last_error == TB376FC_CAM_OK);
        CHECK(hdr->last_error == TB376FC_CAM_OK);

        /* Pre-existing non-zero error must be preserved (never overwritten by -20) */
        int existingErr = TB376FC_CAM_ERR_DMA_TIMEOUT;
        Tb376fcCamStreamCtx preservedCtx{};
        preservedCtx.last_error = TB376FC_CAM_ERR_DMA_TIMEOUT;
        Tb376fcCamIpcRingHeader preservedHdr{};
        preservedHdr.last_error = TB376FC_CAM_ERR_DMA_TIMEOUT;
        tb376fc_cam_stream_mark_teardown_origin(&preservedCtx, &preservedHdr, TB376FC_CAM_TEARDOWN_ASYNC_SLEEP, &existingErr);
        CHECK(existingErr == TB376FC_CAM_ERR_DMA_TIMEOUT);
        CHECK(preservedCtx.last_error == TB376FC_CAM_ERR_DMA_TIMEOUT);
        CHECK(preservedHdr.last_error == TB376FC_CAM_ERR_DMA_TIMEOUT);

        /* S2Idle ASYNC_SLEEP must immediately stamp -20 into streamErr, sctx.last_error, AND hdr->last_error */
        tb376fc_cam_stream_mark_teardown_origin(&sctx, ring.backing.data(), TB376FC_CAM_TEARDOWN_ASYNC_SLEEP, &streamErr);
        CHECK(streamErr == TB376FC_CAM_ERR_SLEEP_ABORT);
        CHECK(sctx.last_error == TB376FC_CAM_ERR_SLEEP_ABORT);
        CHECK(hdr->last_error == TB376FC_CAM_ERR_SLEEP_ABORT);
        CHECK(!tb376fc_cam_should_unmap_user_ring(TB376FC_CAM_TEARDOWN_ASYNC_SLEEP));

        /* stream_close must preserve hdr->last_error == -20 and transition active_state -> ERROR with 0 mW audit */
        Tb376fcCamShutdownAudit aud{};
        CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud) == TB376FC_CAM_OK);
        CHECK(aud.all_off);
        CHECK(hdr->last_error == TB376FC_CAM_ERR_SLEEP_ABORT);
        CHECK(hdr->active_state == TB376FC_CAM_RING_STATE_ERROR);
    }

    /* Subtest 9G: Rear OV13B10 480 MHz OPP/MMCX NOM_L1 invariants, sticky upper RDI0
     * bit hygiene after Frame 0, and bounded in-kernel CSID+WM0 soft re-arm + rate limit + err=-17 fallback */
    {
        /* 1. Pure rate-limit & trigger predicate unit tests */
        CHECK(TB376FC_CAM_CRMC_CPHY_RX_OL_480M == 3U);
        CHECK(TB376FC_CAM_RPMH_ARC_MMCX_NOM_L1 == 6U);
        CHECK(TB376FC_CAM_RPMH_ARC_MXC_NOM_L1 == 8U);
        const uint64_t t0 = UINT64_C(5000000000);
        /* TPG never triggers soft-recovery */
        CHECK(!tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_TPG, false, false, 1U, 0xffU, t0 + 200000000ULL, t0, 0U, 0U, 0ULL, 0ULL));
        /* Active SOF or completed frame never triggers soft-recovery */
        CHECK(!tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, true, false, 1U, 0xffU, t0 + 200000000ULL, t0, 0U, 0U, 0ULL, 0ULL));
        CHECK(!tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, true, 1U, 0xffU, t0 + 200000000ULL, t0, 0U, 0U, 0ULL, 0ULL));
        /* < 150 ms stall MUST NEVER trigger soft-rec (even with imgViol!=0 -> prevents 0 ms reset storm!);
         * >= 150 ms with rx=0 && imgViol=0 -> no trigger */
        CHECK(!tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 0U, 0xffU, t0 + 149000000ULL, t0, 0U, 0U, 0ULL, 0ULL));
        CHECK(!tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 1U, 0xffU, t0, t0, 0U, 0U, 0ULL, 0ULL));
        CHECK(!tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 1U, 0U, t0 + 1000000ULL, t0, 0U, 0U, 0ULL, 0ULL));
        CHECK(!tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 1U, 0xffU, t0 + 149000000ULL, t0, 0U, 0U, 0ULL, 0ULL));
        CHECK(!tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 0U, 0U, t0 + 200000000ULL, t0, 0U, 0U, 0ULL, 0ULL));
        /* >= 150 ms with rx!=0 -> trigger! >= 150 ms with imgViol!=0 -> trigger! */
        CHECK(tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 0U, 0xffU, t0 + 150000000ULL, t0, 0U, 0U, 0ULL, 0ULL));
        CHECK(tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 1U, 0U, t0 + 150000000ULL, t0, 0U, 0U, 0ULL, 0ULL));
        /* Cooldown (< 150 ms after last soft-rec) blocks rapid spam */
        CHECK(!tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 1U, 0xffU, t0 + 299000000ULL, t0, 1U, 1U, t0 + 150000000ULL, t0 + 150000000ULL));
        CHECK(tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 1U, 0xffU, t0 + 300000000ULL, t0, 1U, 1U, t0 + 150000000ULL, t0 + 150000000ULL));
        /* <= 2/sec window blocks 3rd inside 1.0 s, allows after 1.0 s */
        CHECK(!tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 1U, 0xffU, t0 + 900000000ULL, t0, 2U, 2U, t0 + 150000000ULL, t0 + 300000000ULL));
        CHECK(tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 1U, 0xffU, t0 + 1150000000ULL, t0, 2U, 2U, t0 + 150000000ULL, t0 + 300000000ULL));
        /* Hard caps: >= 8 total per stream OR >= 1.5 s stall timeout -> false (escalate to err=-17!) */
        CHECK(!tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 1U, 0xffU, t0 + 500000000ULL, t0,
            TB376FC_CAM_SOFT_REC_MAX_PER_STREAM, 0U, 0ULL, 0ULL));
        CHECK(!tb376fc_cam_soft_rec_should_trigger(
            TB376FC_CAM_SLOT_REAR, false, false, 1U, 0xffU, t0 + TB376FC_CAM_RING_STALL_TIMEOUT_NS, t0, 0U, 0U, 0ULL, 0ULL));

        /* 2. End-to-end Rear OV13B10 stream test: 480 MHz clocks on MMCX NOM_L1, sticky upper RDI0
         *    bits cleared once after Frame 0, IMG_VIOL & 150ms RX-active soft-recovery without
         *    touching OV13B10/VCM/SMMU/CSIPHY/clocks, and persistent fault escalation to err=-17! */
        Tb376fcCamIpcModeReq mreq{};
        mreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        mreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        mreq.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        mreq.fps_num     = 30U;
        Tb376fcCamIpcModeResp mresp{};
        uint32_t ptBytes = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptBytes) == TB376FC_CAM_OK);

        MockCamHw hw;
        hw.continuousRingMode = true;
        hw.rearPresent        = true;
        hw.rearId             = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.vcmPresent         = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
        MockSgRing ring;
        ring.init(mresp.ring_total_bytes, 0x8e0000000ULL, &hw);
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};

        Tb376fcCamIpcOpenReq oreq{};
        oreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        oreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        oreq.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        oreq.fps_num     = 30U;

        Tb376fcCamStreamCtx sctx{};
        CHECK(tb376fc_cam_stream_open(
            &ops, &rails, &oreq,
            ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), 0ULL, ring.pagePas.data(), mresp.ring_total_bytes,
            &sctx) == TB376FC_CAM_OK);

        /* Verify 480 MHz clocks voted ONLY AFTER MMCX NOM_L1 (6) & MXC NOM_L1 (8), and RDI0_CFG1 skipped per camera.ko */
        const uint64_t camcc = TB376FC_CAM_CAMCC_BASE;
        const uint64_t ib    = TB376FC_CAM_IFELITE0_BASE;
        CHECK(rails.mmcx_voted == 1U);
        bool sawMmcxNomL1 = false;
        for (const auto &rv : hw.rpmhLog) {
            if (rv.addr == TB376FC_CAM_ARC_ADDR_MMCX_LVL && rv.data == TB376FC_CAM_RPMH_ARC_MMCX_NOM_L1) {
                sawMmcxNomL1 = true;
            }
        }
        CHECK(sawMmcxNomL1);
        CHECK(hw.regs[camcc + TB376FC_CAM_CAMCC_IFE_LITE_RCGR + 4U] == UINT32_C(0x00000104));
        CHECK(hw.regs[camcc + TB376FC_CAM_CAMCC_IFE_LITE_CSID_RCGR + 4U] == UINT32_C(0x00000104));
        CHECK(hw.regs[camcc + TB376FC_CAM_CAMCC_CSI3PHYTIMER_RCGR + 4U] == UINT32_C(0x00000105));
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF] == TB376FC_CAM_CRMC_CPHY_RX_OL_480M);
        CHECK(hw.regs[camcc + TB376FC_CAM_CAMCC_CPHY_RX_RCGR + 4U] == UINT32_C(0x00000104));
        CHECK(hw.regs.find(ib + TB376FC_CAM_CSID_RDI0_CFG1) == hw.regs.end());

        /* Complete Frame 1 with silicon-style sticky upper RDI0 bits (0x00e91fc0 | CAMIF_EOF);
         * verify clears upper sticky bits once after Frame 1! */
        std::memset(ring.backing.data() + sctx.slot_offsets[0], 0x5AU, sctx.mode.raw_frame_bytes);
        hw.nowNs += 33000000ULL;
        hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = UINT32_C(0x00e91fc0) | TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
        hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
        hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3] =
            (sctx.slot_iovas[0] + sctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        bool rdy1 = false;
        Tb376fcCamIpcFrameMeta meta1{};
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdy1, &meta1) == TB376FC_CAM_OK);
        CHECK(rdy1 && meta1.seq == 1ULL);
        CHECK(sctx.rdi0_sticky_cleared);
        CHECK(hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] == 0U);

        /* Snapshot sensor/VCM/CSIPHY/RPMh counts before soft-recovery to prove ZERO touch! */
        const size_t i2cBefore    = sctx.i2c_writes_sent;
        const size_t vcmBefore    = hw.vcmI2cLog.size();
        const size_t phyBefore    = hw.csiphy3WriteSeq.size();
        const size_t rpmhBefore   = hw.rpmhLog.size();
        const uint32_t vfeRst0    = hw.vfeGlobalResetCount;
        const uint32_t csidRst0   = hw.csidRstStrobeCount;
        const uint64_t savedLastF = sctx.last_frame_ns;

        /* Trigger #1: Transient WM0 IMAGE_SIZE_VIOLATION (viol=0x10000) at 40 ms (< 150 ms) MUST NOT reset;
         * only once actual frame stall reaches >= 150 ms does soft re-arm fire! */
        hw.nowNs += 40000000ULL;
        sctx.last_activity_ns = hw.nowNs;
        hw.regs[ib + TB376FC_CAM_VFE_BUS_IMG_VIOL_STATUS] = 1U;
        hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]    = UINT32_C(0x00010000);
        hw.regs[ib + TB376FC_CAM_CSID_RX_IRQ_STATUS]      = 0xffU;
        hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]    = sctx.slot_iovas[0] >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        bool rdySr0 = true;
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdySr0, nullptr) == TB376FC_CAM_OK);
        CHECK(!rdySr0 && sctx.soft_rec_total == 0U);
        CHECK(hw.vfeGlobalResetCount == vfeRst0 && hw.csidRstStrobeCount == csidRst0);

        /* Advance stall to >= 150 ms with viol=0x10000 -> soft re-arm fires! */
        hw.nowNs = savedLastF + TB376FC_CAM_SOFT_REC_STALL_NS;
        sctx.last_activity_ns = hw.nowNs;
        hw.regs[ib + TB376FC_CAM_CSID_RX_IRQ_STATUS] = 0xffU;
        bool rdySr1 = true;
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdySr1, nullptr) == TB376FC_CAM_OK);
        CHECK(!rdySr1);
        CHECK(sctx.soft_rec_total == 1U);
        CHECK(sctx.soft_rec_last_reason == TB376FC_CAM_SOFT_REC_REASON_IMG_VIOL);
        CHECK(sctx.soft_rec_pending_log == 1U);
        CHECK(sctx.soft_rec_last_viol == UINT32_C(0x00010000));
        CHECK(sctx.last_frame_ns == savedLastF); /* MUST NOT reset 1.5 s watchdog baseline! */
        CHECK(hw.vfeGlobalResetCount == vfeRst0 + 1U);
        CHECK(hw.csidRstStrobeCount == csidRst0 + 1U);
        CHECK(hw.regs[ib + TB376FC_CAM_VFE_BUS_IMG_VIOL_STATUS] == 0U);
        CHECK(sctx.i2c_writes_sent == i2cBefore);
        CHECK(hw.vcmI2cLog.size() == vcmBefore);
        CHECK(hw.csiphy3WriteSeq.size() == phyBefore);
        CHECK(hw.rpmhLog.size() == rpmhBefore);
        CHECK(hw.regs.find(ib + TB376FC_CAM_CSID_RDI0_CFG1) == hw.regs.end());
        CHECK(sctx.next_armed_slot == sctx.write_slot);

        /* Recover cleanly on next frame after soft re-arm -> seq=2 with DROPPED_BEFORE flag! */
        const uint32_t recSlot = sctx.write_slot % TB376FC_CAM_IPC_RING_SLOTS;
        std::memset(ring.backing.data() + sctx.slot_offsets[recSlot], 0x6BU, sctx.mode.raw_frame_bytes);
        hw.nowNs += 33000000ULL;
        sctx.last_activity_ns = hw.nowNs;
        hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
        hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
        hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     =
            (sctx.slot_iovas[recSlot] + sctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        bool rdy2 = false;
        Tb376fcCamIpcFrameMeta meta2{};
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdy2, &meta2) == TB376FC_CAM_OK);
        CHECK(rdy2 && meta2.seq == 2ULL);
        CHECK((meta2.flags & TB376FC_CAM_IPC_FLAG_DROPPED_BEFORE) != 0U);

        /* Trigger #2: RDI0 halt >= 150 ms with viol=0 and rx=0xff -> soft-rec #2;
         * then persistent stall hits 2/sec cap and escalates cleanly to 1.5 s err=-17! */
        const uint64_t stallBase = sctx.last_frame_ns;
        hw.nowNs = stallBase + TB376FC_CAM_SOFT_REC_STALL_NS;
        sctx.last_activity_ns = hw.nowNs;
        hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = 0U;
        hw.regs[ib + TB376FC_CAM_CSID_RX_IRQ_STATUS]   = 0xffU;
        hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = 0U;
        bool rdySr2 = true;
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdySr2, nullptr) == TB376FC_CAM_OK);
        CHECK(!rdySr2 && sctx.soft_rec_total == 2U);
        CHECK(sctx.soft_rec_last_reason == TB376FC_CAM_SOFT_REC_REASON_RX_STALL);

        /* 3rd attempt within 1.0 s window MUST be rate-limited (still 2), and 1.5 s MUST return -17! */
        hw.nowNs = stallBase + 400000000ULL;
        sctx.last_activity_ns = hw.nowNs;
        hw.regs[ib + TB376FC_CAM_CSID_RX_IRQ_STATUS] = 0xffU;
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdySr2, nullptr) == TB376FC_CAM_OK);
        CHECK(sctx.soft_rec_total == 2U);

        hw.nowNs = stallBase + TB376FC_CAM_RING_STALL_TIMEOUT_NS;
        sctx.last_activity_ns = hw.nowNs;
        hw.regs[ib + TB376FC_CAM_CSID_RX_IRQ_STATUS] = 0xffU;
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdySr2, nullptr) == TB376FC_CAM_ERR_DMA_TIMEOUT);
        CHECK(sctx.last_error == TB376FC_CAM_ERR_DMA_TIMEOUT);

        Tb376fcCamShutdownAudit aud{};
        CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud) == TB376FC_CAM_OK);

        /* 3. Verify TB376FC_CAM_IPC_FLAG_COLOR_BAR preserved by resolve_mode for tb376fc-cam-cbar=1
         *    bench visual proof on both Front (slot=0 mode=0) and Rear (slot=1 mode=1 16:9)! */
        for (uint32_t ci = 0U; ci < 2U; ++ci) {
            Tb376fcCamIpcModeReq cmr{};
            cmr.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
            cmr.sensor_slot = (ci == 0U) ? TB376FC_CAM_SLOT_FRONT : TB376FC_CAM_SLOT_REAR;
            cmr.mode_id     = (ci == 0U) ? TB376FC_CAM_MODE_FULL_4X3 : TB376FC_CAM_MODE_CROP_16X9;
            cmr.fps_num     = 30U;
            cmr.flags       = TB376FC_CAM_IPC_FLAG_COLOR_BAR;
            Tb376fcCamIpcModeResp cmResp{};
            uint32_t cmPt = 0U;
            CHECK(tb376fc_cam_ipc_resolve_mode(&cmr, &cmResp, &cmPt) == TB376FC_CAM_OK);
            CHECK((cmResp.mode.flags & TB376FC_CAM_IPC_FLAG_COLOR_BAR) != 0U);
        }
        CHECK(aud.all_off);
        CHECK(rails.mmcx_voted == 0U);
        CHECK(hw.regs[TB376FC_CAM_CRM_BASE + TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF] == 0U);
    }

    /* Subtest 9G (): Bounded WM0 AXI drain on CAMIF_EOF && !wmFrameEnd + post-drain BUF_DONE clear
     * + stale BUF_DONE clear on CAMIF_SOF + immediate odd-marking of pre-armed next_armed_slot! */
    {
        Tb376fcCamIpcModeReq mreq{};
        mreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        mreq.sensor_slot = TB376FC_CAM_SLOT_FRONT;
        mreq.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        mreq.fps_num     = 30U;
        Tb376fcCamIpcModeResp mresp{};
        uint32_t ptBytes = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptBytes) == TB376FC_CAM_OK);

        MockCamHw hw;
        hw.frontGc08Present = true;
        hw.frontOv08Present = false;
        hw.simulateStickyCsidClear = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
        MockSgRing ring;
        ring.init(mresp.ring_total_bytes, 0x8f0000000ULL, &hw);
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};

        Tb376fcCamIpcOpenReq oreq{};
        oreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        oreq.sensor_slot = TB376FC_CAM_SLOT_FRONT;
        oreq.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        oreq.fps_num     = 30U;

        Tb376fcCamStreamCtx sctx{};
        CHECK(tb376fc_cam_stream_open(
            &ops, &rails, &oreq,
            ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
            &sctx) == TB376FC_CAM_OK);

        const uint64_t ib = TB376FC_CAM_IFELITE0_BASE;
        const auto *hdr = reinterpret_cast<const Tb376fcCamIpcRingHeader *>(ring.backing.data());

        /* 9G-1: Inject stale BUF_DONE=0x2 alongside CAMIF_SOF (Frame 0).
         * Poll MUST clear stale BUF_DONE to 0 AND pre-arm slot 1 as ODD immediately! */
        hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
        hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
        bool rdySof = true;
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdySof, nullptr) == TB376FC_CAM_OK);
        CHECK(!rdySof);
        CHECK(sctx.write_slot == 0U && sctx.next_armed_slot == 1U);
        CHECK((hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] & TB376FC_CAM_VFE_WM0_BUF_DONE_BIT) == 0U);
        CHECK((hdr->slot_gen[0] & 1U) == 1U && (hdr->slot_gen[1] & 1U) == 1U);
        CHECK((hdr->slot_gen[2] & 1U) == 0U && (hdr->slot_gen[3] & 1U) == 0U &&
              (hdr->slot_gen[4] & 1U) == 0U && (hdr->slot_gen[5] & 1U) == 0U);

        /* 9G-2: CAMIF_EOF beats WM0_BUF_DONE: wma3 is 0x20 short of slotEndAddr and bdSt == 0.
         * HW finishes AXI burst on the 3rd udelay(100) (300 us).
         * Poll MUST: (a) wait exact 3 x 100 us until wma3 == slotEndAddr && bdSt == 0x2,
         * (b) clear CSID_BUF_DONE_IRQ_STATUS BEFORE cache_inval & return, and
         * (c) run cache_inval strictly AFTER wma3 reached slotEndAddr! */
        const uint32_t end0 =
            (sctx.slot_iovas[0] + sctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        std::memset(ring.backing.data() + sctx.slot_offsets[0], 0x77U, sctx.mode.raw_frame_bytes);
        hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
        hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = 0U;
        hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = end0 - 0x20U;
        hw.delayedDrainSteps   = 3U;
        hw.delayedDrainEndAddr = end0;
        const uint32_t udelayBefore = hw.udelayCalls;
        const uint32_t invalBefore  = hw.cacheInvalCalls;
        bool rdyEof = false;
        Tb376fcCamIpcFrameMeta meta0{};
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyEof, &meta0) == TB376FC_CAM_OK);
        CHECK(rdyEof && meta0.seq == 1ULL && meta0.slot_index == 0U);
        CHECK((hw.udelayCalls - udelayBefore) == 3U);
        CHECK(hw.cacheInvalCalls == invalBefore + 1U);
        CHECK(hw.cacheInvalLastWma3 == end0);
        CHECK((hw.cacheInvalLastBdSt & TB376FC_CAM_VFE_WM0_BUF_DONE_BIT) == 0U);
        CHECK((hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] & TB376FC_CAM_VFE_WM0_BUF_DONE_BIT) == 0U);
        CHECK((hw.regs[ib + TB376FC_CAM_VFE_BUS_IRQ_STATUS_0] & 0x1U) == 0U);
        CHECK((hdr->slot_gen[0] & 1U) == 0U && (hdr->slot_gen[1] & 1U) == 1U);

        /* 9G-3 (): CAMIF_EOF + pre-existing BUF_DONE=0x2 arrive while wma3 is 0x20 short of end1.
         * Deferred bdSt clear + seenBd latch MUST exit in exact 1 udelay(100) (NOT 10/20!) even if
         * HW does not re-assert BUF_DONE, and MUST still clear CSID_BUF_DONE before cache_inval! */
        hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
        bool rdySof1 = true;
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdySof1, nullptr) == TB376FC_CAM_OK);
        CHECK(!rdySof1 && sctx.write_slot == 1U && sctx.next_armed_slot == 2U);

        const uint32_t end1 =
            (sctx.slot_iovas[1] + sctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        std::memset(ring.backing.data() + sctx.slot_offsets[1], 0x55U, sctx.mode.raw_frame_bytes);
        hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
        hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
        hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = end1 - 0x20U;
        hw.delayedDrainSteps   = 1U;
        hw.delayedDrainEndAddr = end1;
        hw.delayedDrainSetBd   = false;
        const uint32_t udelay3 = hw.udelayCalls;
        bool rdyEof1 = false;
        Tb376fcCamIpcFrameMeta meta1{};
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyEof1, &meta1) == TB376FC_CAM_OK);
        CHECK(rdyEof1 && meta1.seq == 2ULL && meta1.slot_index == 1U);
        CHECK((hw.udelayCalls - udelay3) == 1U);
        CHECK(hw.cacheInvalLastWma3 == end1);
        CHECK((hw.cacheInvalLastBdSt & TB376FC_CAM_VFE_WM0_BUF_DONE_BIT) == 0U);
        CHECK((hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] & TB376FC_CAM_VFE_WM0_BUF_DONE_BIT) == 0U);
        hw.delayedDrainSetBd = true;

        /* Bounded CCI drain stall: worst-case never-draining stall caps strictly at 10 x 100 us = 1.0 ms
         * (< GC08A8 1.3 ms VBI) AND drops the unfinished slot WITHOUT running dc ivac or publishing
         * torn bottom rows! */
        hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
        bool rdySof2 = true;
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdySof2, nullptr) == TB376FC_CAM_OK);
        CHECK(!rdySof2 && sctx.write_slot == 2U && sctx.next_armed_slot == 3U);

        const uint32_t end2 =
            (sctx.slot_iovas[2] + sctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        std::memset(ring.backing.data() + sctx.slot_offsets[2], 0x33U, sctx.mode.raw_frame_bytes);
        hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
        hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = 0U;
        hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = end2 - 0x20U;
        hw.delayedDrainSteps = 0U;
        const uint32_t udelay4 = hw.udelayCalls;
        const uint32_t inval4  = hw.cacheInvalCalls;
        const uint64_t drops4  = sctx.frames_dropped;
        bool rdyEof2 = true;
        Tb376fcCamIpcFrameMeta meta2{};
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyEof2, &meta2) == TB376FC_CAM_OK);
        CHECK(!rdyEof2);
        CHECK((hw.udelayCalls - udelay4) == 10U);
        CHECK(hw.cacheInvalCalls == inval4);
        CHECK(sctx.frames_dropped == drops4 + 1ULL);
        CHECK(hdr->frames_dropped == sctx.frames_dropped);
        CHECK(sctx.dropped_before_next);

        /* 9G-5 (): Slot wrap where wma3 < slotStartAddr exits drain loop in 0 udelay and
         * carries TB376FC_CAM_IPC_FLAG_DROPPED_BEFORE from the dropped unfinished slot! */
        hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
        bool rdySof3 = true;
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdySof3, nullptr) == TB376FC_CAM_OK);
        CHECK(!rdySof3 && sctx.write_slot == 3U && sctx.next_armed_slot == 4U);

        const uint32_t start0 = sctx.slot_iovas[0] >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        std::memset(ring.backing.data() + sctx.slot_offsets[3], 0x44U, sctx.mode.raw_frame_bytes);
        hw.regs[ib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
        hw.regs[ib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = 0U;
        hw.regs[ib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = start0 + 0x10U;  /* < slotStartAddr[3] */
        const uint32_t udelay5 = hw.udelayCalls;
        bool rdyEof3 = false;
        Tb376fcCamIpcFrameMeta meta3{};
        CHECK(tb376fc_cam_stream_poll_step(&ops, &sctx, &rdyEof3, &meta3) == TB376FC_CAM_OK);
        CHECK(rdyEof3 && meta3.seq == 3ULL && meta3.slot_index == 3U);
        CHECK((meta3.flags & TB376FC_CAM_IPC_FLAG_DROPPED_BEFORE) != 0U);
        CHECK((hw.udelayCalls - udelay5) == 0U);

        Tb376fcCamShutdownAudit aud9g{};
        CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud9g) == TB376FC_CAM_OK);
        CHECK(aud9g.all_off);

        /* 9G-6 (verifier fix): Rear OV13B10 startup empty-Frame-0 guard MUST NOT be bypassed!
         * When seq==0, Rear, CAMIF_EOF=1, bdSt=0, wma3=0, and zero-filled DMA buffer,
         * drain loop MUST exit in 0 udelay WITHOUT setting wmFrameEnd=true, so startup_empty_eof
         * drops empty Frame 0 (rdy==false, seq==0, startup_empty_eof==1, frames_dropped==1). */
        Tb376fcCamIpcModeReq rmreq{};
        rmreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        rmreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        rmreq.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        rmreq.fps_num     = 30U;
        Tb376fcCamIpcModeResp rmresp{};
        uint32_t rPtBytes = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&rmreq, &rmresp, &rPtBytes) == TB376FC_CAM_OK);

        MockCamHw rhw;
        rhw.rearPresent = true;
        rhw.simulateStickyCsidClear = true;
        rhw.ptPoolVa = ptPool.data(); rhw.ptPoolPa = ptPoolPa; rhw.ptPoolBytes = rPtBytes;
        MockSgRing rring;
        rring.init(rmresp.ring_total_bytes, 0x8f8000000ULL, &rhw);
        rhw.initDefaults();
        Tb376fcCamHwOps rops = makeOps(&rhw);
        Tb376fcCamRailState rrails{};

        Tb376fcCamIpcOpenReq roreq{};
        roreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        roreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        roreq.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        roreq.fps_num     = 30U;

        Tb376fcCamStreamCtx rsctx{};
        CHECK(tb376fc_cam_stream_open(
            &rops, &rrails, &roreq,
            ptPool.data(), ptPoolPa, rPtBytes,
            rring.backing.data(), rring.pagePas[0], rring.pagePas.data(), rring.backing.size(),
            &rsctx) == TB376FC_CAM_OK);

        const uint64_t rib = TB376FC_CAM_IFELITE0_BASE;
        std::memset(rring.backing.data() + rsctx.slot_offsets[0], 0U, rsctx.mode.raw_frame_bytes);
        rhw.regs[rib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
        rhw.regs[rib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = 0U;
        rhw.regs[rib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = 0U;
        const uint32_t rudelay0 = rhw.udelayCalls;
        bool rdyEmpty = true;
        Tb376fcCamIpcFrameMeta rmeta{};
        CHECK(tb376fc_cam_stream_poll_step(&rops, &rsctx, &rdyEmpty, &rmeta) == TB376FC_CAM_OK);
        CHECK(!rdyEmpty);
        CHECK(rsctx.seq == 0ULL);
        CHECK(rsctx.startup_empty_eof == 1U);
        CHECK(rsctx.frames_dropped == 1ULL);
        CHECK((rhw.udelayCalls - rudelay0) == 0U);

        /* 9G-7: Rear VCM focus DAC write emits one-shot TB376FC_CAM_IPC_FLAG_FOCUS_UPDATED
         * on the next completed frame and clears on the following frame. */
        CHECK(tb376fc_cam_stream_set_focus_dac(&rops, &rsctx, 320U) == TB376FC_CAM_OK);
        CHECK(rsctx.vcm_dac == 320U);
        CHECK(rsctx.focus_applied_flag == 1U);
        const uint32_t rSlot1 = rsctx.write_slot;
        const uint32_t rEnd1 =
            (rsctx.slot_iovas[rSlot1] + rsctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        std::memset(rring.backing.data() + rsctx.slot_offsets[rSlot1], 0x66U, rsctx.mode.raw_frame_bytes);
        rhw.regs[rib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
        rhw.regs[rib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
        rhw.regs[rib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = rEnd1;
        bool rdyFoc1 = false;
        Tb376fcCamIpcFrameMeta rmetaFoc1{};
        CHECK(tb376fc_cam_stream_poll_step(&rops, &rsctx, &rdyFoc1, &rmetaFoc1) == TB376FC_CAM_OK);
        CHECK(rdyFoc1);
        CHECK((rmetaFoc1.flags & TB376FC_CAM_IPC_FLAG_FOCUS_UPDATED) != 0U);
        CHECK(rsctx.focus_applied_flag == 0U);

        const uint32_t rSlot2 = rsctx.write_slot;
        const uint32_t rEnd2 =
            (rsctx.slot_iovas[rSlot2] + rsctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
        std::memset(rring.backing.data() + rsctx.slot_offsets[rSlot2], 0x77U, rsctx.mode.raw_frame_bytes);
        rhw.regs[rib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
        rhw.regs[rib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
        rhw.regs[rib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = rEnd2;
        bool rdyFoc2 = false;
        Tb376fcCamIpcFrameMeta rmetaFoc2{};
        CHECK(tb376fc_cam_stream_poll_step(&rops, &rsctx, &rdyFoc2, &rmetaFoc2) == TB376FC_CAM_OK);
        CHECK(rdyFoc2);
        CHECK((rmetaFoc2.flags & TB376FC_CAM_IPC_FLAG_FOCUS_UPDATED) == 0U);

        /* 9G-8: Missed-SOF VBI RUP race regression (both RUP-won & SOF-won outcomes +
         * atomic frames_dropped sync into RingHeader):
         *  - Case A (RUP beat SOF): HW already latched nextSlot into WM0_ADDR_STATUS0 ->
         *    must advance write_slot=nextSlot, immediately pre-arm next2=(nextSlot+1)%6,
         *    and publish nextSlot cleanly on Frame N+1 EOF without stalling RDI0!
         *  - Case B (SOF beat RUP): HW re-latched slot[s] -> must keep write_slot=s with
         *    pending next_armed_slot=nextSlot and recover cleanly on Frame N+1 EOF. */
        {
            const Tb376fcCamIpcRingHeader *rhdr =
                reinterpret_cast<const Tb376fcCamIpcRingHeader *>(rring.backing.data());

            /* Case A: RUP beat SOF (WM0_ADDR_STATUS0 == nextSlot) */
            const uint32_t sA = rsctx.write_slot % TB376FC_CAM_IPC_RING_SLOTS;
            const uint32_t nextA = (sA + 1U) % TB376FC_CAM_IPC_RING_SLOTS;
            const uint32_t next2A = (sA + 2U) % TB376FC_CAM_IPC_RING_SLOTS;
            const uint32_t nextAStart = rsctx.slot_iovas[nextA] >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            const uint32_t next2AStart = rsctx.slot_iovas[next2A] >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            const uint32_t sAEnd =
                (rsctx.slot_iovas[sA] + rsctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            const uint64_t drpA0 = rsctx.frames_dropped;

            rsctx.next_armed_slot = sA; /* simulate missed Frame N SOF */
            rhw.injectVbiSofOnRup = true;
            rhw.injectVbiSofWma0  = nextAStart;
            rhw.injectVbiSofWma3  = nextAStart;
            rhw.regs[rib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
            rhw.regs[rib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            rhw.regs[rib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = sAEnd;
            bool rdyRaceA = true;
            Tb376fcCamIpcFrameMeta metaRaceA{};
            CHECK(tb376fc_cam_stream_poll_step(&rops, &rsctx, &rdyRaceA, &metaRaceA) == TB376FC_CAM_OK);
            CHECK(!rdyRaceA);
            CHECK(rsctx.frames_dropped == drpA0 + 1ULL);
            CHECK(rhdr->frames_dropped == rsctx.frames_dropped);
            CHECK(rsctx.dropped_before_next && !rsctx.vbi_eof_consumed);
            CHECK(rsctx.write_slot == nextA && rsctx.next_armed_slot == next2A);
            CHECK(rhw.regs[rib + TB376FC_CAM_VFE_WM0_IMAGE_ADDR] == next2AStart);
            CHECK((rhdr->slot_gen[nextA] & 1U) == 1U && (rhdr->slot_gen[next2A] & 1U) == 1U);
            CHECK((rhw.regs[rib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] & TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF) == 0U);

            /* Next Frame N+1 EOF completes nextA cleanly with DROPPED_BEFORE flag and advances to next2A */
            const uint32_t nextAEnd =
                (rsctx.slot_iovas[nextA] + rsctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            std::memset(rring.backing.data() + rsctx.slot_offsets[nextA], 0x88U, rsctx.mode.raw_frame_bytes);
            rhw.regs[rib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
            rhw.regs[rib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            rhw.regs[rib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = nextAEnd;
            bool rdyPostA = false;
            Tb376fcCamIpcFrameMeta metaPostA{};
            CHECK(tb376fc_cam_stream_poll_step(&rops, &rsctx, &rdyPostA, &metaPostA) == TB376FC_CAM_OK);
            CHECK(rdyPostA && metaPostA.slot_index == nextA);
            CHECK((metaPostA.flags & TB376FC_CAM_IPC_FLAG_DROPPED_BEFORE) != 0U);
            CHECK(rsctx.write_slot == next2A);

            /* Case B: SOF beat RUP (WM0_ADDR_STATUS0 == sB, HW re-latched sB) */
            const uint32_t sB = rsctx.write_slot % TB376FC_CAM_IPC_RING_SLOTS;
            const uint32_t nextB = (sB + 1U) % TB376FC_CAM_IPC_RING_SLOTS;
            const uint32_t sBStart = rsctx.slot_iovas[sB] >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            const uint32_t nextBStart = rsctx.slot_iovas[nextB] >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            const uint32_t sBEnd =
                (rsctx.slot_iovas[sB] + rsctx.mode.raw_frame_bytes) >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
            const uint64_t drpB0 = rsctx.frames_dropped;

            rsctx.next_armed_slot = sB;
            rhw.injectVbiSofOnRup = true;
            rhw.injectVbiSofWma0  = sBStart;
            rhw.injectVbiSofWma3  = sBStart;
            rhw.regs[rib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
            rhw.regs[rib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            rhw.regs[rib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = sBEnd;
            bool rdyRaceB = true;
            Tb376fcCamIpcFrameMeta metaRaceB{};
            CHECK(tb376fc_cam_stream_poll_step(&rops, &rsctx, &rdyRaceB, &metaRaceB) == TB376FC_CAM_OK);
            CHECK(!rdyRaceB);
            CHECK(rsctx.frames_dropped == drpB0 + 1ULL);
            CHECK(rhdr->frames_dropped == rsctx.frames_dropped);
            CHECK(rsctx.write_slot == sB && rsctx.next_armed_slot == nextB);
            CHECK(rhw.regs[rib + TB376FC_CAM_VFE_WM0_IMAGE_ADDR] == nextBStart);

            /* Next Frame N+1 EOF completes sB cleanly and advances to nextB */
            std::memset(rring.backing.data() + rsctx.slot_offsets[sB], 0x99U, rsctx.mode.raw_frame_bytes);
            rhw.regs[rib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS]     = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
            rhw.regs[rib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] = TB376FC_CAM_VFE_WM0_BUF_DONE_BIT;
            rhw.regs[rib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3]     = sBEnd;
            bool rdyPostB = false;
            Tb376fcCamIpcFrameMeta metaPostB{};
            CHECK(tb376fc_cam_stream_poll_step(&rops, &rsctx, &rdyPostB, &metaPostB) == TB376FC_CAM_OK);
            CHECK(rdyPostB && metaPostB.slot_index == sB);
            CHECK(rsctx.write_slot == nextB);
        }

        /* 9G-9: Real-silicon SM8735P VFE-Lite0 Rear OV13B10 16:9 VBI regression:
         * During Rear's 8.54 ms VBI (long before next CAMIF_SOF), WM0_ADDR_STATUS3
         * holds exact slotStartAddr (slot[s]) rather than incrementing to slotEndAddr.
         * All 6 consecutive frames (both bdSt=0x2 and bdSt=0x0) MUST publish with 0 drops! */
        {
            const uint64_t cap0 = rsctx.frames_captured;
            const uint64_t drp0 = rsctx.frames_dropped;
            for (uint32_t k = 0U; k < TB376FC_CAM_IPC_RING_SLOTS; ++k) {
                const uint32_t curSlot = rsctx.write_slot % TB376FC_CAM_IPC_RING_SLOTS;
                const uint32_t curStart = rsctx.slot_iovas[curSlot] >> TB376FC_CAM_VFE_WM0_ADDR_SHIFT;
                rhw.regs[rib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF;
                rhw.regs[rib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3] = curStart;
                bool rdyS = true;
                CHECK(tb376fc_cam_stream_poll_step(&rops, &rsctx, &rdyS, nullptr) == TB376FC_CAM_OK);
                CHECK(!rdyS);

                std::memset(rring.backing.data() + rsctx.slot_offsets[curSlot],
                            static_cast<int>(0x41U + k), rsctx.mode.raw_frame_bytes);
                rhw.regs[rib + TB376FC_CAM_CSID_RDI0_IRQ_STATUS] = TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF;
                rhw.regs[rib + TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS] =
                    (k < 3U) ? TB376FC_CAM_VFE_WM0_BUF_DONE_BIT : 0U;
                rhw.regs[rib + TB376FC_CAM_VFE_WM0_ADDR_STATUS3] = curStart; /* exact slotStartAddr */
                bool rdyE = false;
                Tb376fcCamIpcFrameMeta metaE{};
                const uint32_t invBefore = rhw.cacheInvalCalls;
                CHECK(tb376fc_cam_stream_poll_step(&rops, &rsctx, &rdyE, &metaE) == TB376FC_CAM_OK);
                CHECK(rdyE && metaE.slot_index == curSlot);
                CHECK(rhw.cacheInvalCalls == invBefore + 1U);
            }
            CHECK(rsctx.frames_captured == cap0 + TB376FC_CAM_IPC_RING_SLOTS);
            CHECK(rsctx.frames_dropped == drp0);
        }

        Tb376fcCamShutdownAudit raud{};
        CHECK(tb376fc_cam_stream_close(&rops, &rrails, &rsctx, &raud) == TB376FC_CAM_OK);
        CHECK(raud.all_off);
    }

    /* UserClient attach IOLog hygiene: emit first attach proof only, curb routine IPC attach spam */
    CHECK(tb376fc_cam_should_log_uc_attach(0U) == 0);
    CHECK(tb376fc_cam_should_log_uc_attach(1U) != 0);
    CHECK(tb376fc_cam_should_log_uc_attach(2U) == 0);
    CHECK(tb376fc_cam_should_log_uc_attach(173U) == 0);
}

void testSuite10HighResBoundsFallbackAndVcmSlew() {
    std::vector<uint8_t> ptPool(TB376FC_CAM_RING_PT_POOL_MAX_BYTES, 0U);
    const uint64_t ptPoolPa = 0x898000000ULL;

    /* 10A: Rear OV13B10 full-sensor 13MP (4208x3120, 16.4 MB/slot) & 16:9 4K feed (4208x2368,
     * 12.47 MB/slot) layout, stride, WM0 bus-word, SMMU PT pool bounds, and ring-capacity fallback. */
    {
        Tb376fcCamIpcModeReq req0{};
        req0.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        req0.sensor_slot = TB376FC_CAM_SLOT_REAR;
        req0.mode_id     = TB376FC_CAM_MODE_FULL_4X3;
        req0.fps_num     = 30U;
        Tb376fcCamIpcModeResp resp0{};
        uint32_t pt0 = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&req0, &resp0, &pt0) == TB376FC_CAM_OK);
        CHECK(resp0.mode.raw_width == 4208U && resp0.mode.raw_height == 3120U);
        CHECK(resp0.mode.raw_stride == 5264U && resp0.mode.raw_frame_bytes == 16423680U);
        CHECK(resp0.slot_stride_bytes == 16433152U && (resp0.slot_stride_bytes & 0x3fffU) == 0U);
        CHECK(pt0 <= TB376FC_CAM_RING_PT_POOL_MAX_BYTES);
        CHECK(tb376fc_cam_validate_mode_layout(&resp0, pt0, resp0.ring_total_bytes, pt0) == TB376FC_CAM_OK);

        /* Reject undersized ring, undersized PT pool, unaligned ring/PT, and corrupted stride/frame/WM0 */
        CHECK(tb376fc_cam_validate_mode_layout(nullptr, pt0, resp0.ring_total_bytes, pt0) == TB376FC_CAM_ERR_ARG);
        CHECK(tb376fc_cam_validate_mode_layout(&resp0, pt0, resp0.ring_total_bytes - 4096U, pt0) == TB376FC_CAM_ERR_ARG);
        CHECK(tb376fc_cam_validate_mode_layout(&resp0, pt0, resp0.ring_total_bytes + 1U, pt0) == TB376FC_CAM_ERR_ARG);
        CHECK(tb376fc_cam_validate_mode_layout(&resp0, pt0, resp0.ring_total_bytes, pt0 - 4096U) == TB376FC_CAM_ERR_ARG);
        CHECK(tb376fc_cam_validate_mode_layout(&resp0, TB376FC_CAM_RING_PT_POOL_MAX_BYTES + 4096U,
                                               resp0.ring_total_bytes, TB376FC_CAM_RING_PT_POOL_MAX_BYTES + 4096U) == TB376FC_CAM_ERR_ARG);

        Tb376fcCamIpcModeResp bad = resp0;
        bad.mode.raw_stride = 5248U; /* < ceil(4208*5/4, 16) = 5264 */
        CHECK(tb376fc_cam_validate_mode_layout(&bad, pt0, resp0.ring_total_bytes, pt0) == TB376FC_CAM_ERR_ARG);
        bad = resp0; bad.mode.raw_stride = 5268U; /* not 16-byte WM0 bus-word aligned */
        CHECK(tb376fc_cam_validate_mode_layout(&bad, pt0, resp0.ring_total_bytes, pt0) == TB376FC_CAM_ERR_ARG);
        bad = resp0; bad.mode.raw_frame_bytes -= 1U; /* frame bytes mismatch */
        CHECK(tb376fc_cam_validate_mode_layout(&bad, pt0, resp0.ring_total_bytes, pt0) == TB376FC_CAM_ERR_ARG);
        bad = resp0; bad.slot_stride_bytes = resp0.mode.raw_frame_bytes; /* not 16 KiB aligned */
        CHECK(tb376fc_cam_validate_mode_layout(&bad, pt0, resp0.ring_total_bytes, pt0) == TB376FC_CAM_ERR_ARG);
        bad = resp0; bad.mode.raw_height = 70000U; /* exceeds 16-bit WM0_IMAGE_CFG_0 height */
        CHECK(tb376fc_cam_validate_mode_layout(&bad, pt0, resp0.ring_total_bytes, pt0) == TB376FC_CAM_ERR_ARG);

        /* Verify Mode 1 (4208x2368, 4K 3840x2160 sensor feed) exact DMA & PT layout */
        Tb376fcCamIpcModeReq req1{};
        req1.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        req1.sensor_slot = TB376FC_CAM_SLOT_REAR;
        req1.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        req1.fps_num     = 30U;
        Tb376fcCamIpcModeResp resp1{};
        uint32_t pt1 = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&req1, &resp1, &pt1) == TB376FC_CAM_OK);
        CHECK(resp1.mode.raw_width == 4208U && resp1.mode.raw_height == 2368U);
        CHECK(resp1.mode.raw_width >= TB376FC_CAM_IPC_REAR_4K_OUT_W);
        CHECK(resp1.mode.raw_height >= TB376FC_CAM_IPC_REAR_4K_OUT_H);
        CHECK(resp1.mode.raw_stride == 5264U && resp1.mode.raw_frame_bytes == 12465152U);
        CHECK(pt1 <= TB376FC_CAM_RING_PT_POOL_MAX_BYTES && pt1 < pt0);
        CHECK(tb376fc_cam_validate_mode_layout(&resp1, pt1, resp1.ring_total_bytes, pt1) == TB376FC_CAM_OK);

        /* Mode selection fallback: 100 MiB ring keeps Mode 0; 76 MiB ring falls back to Mode 1; 32 MiB fails */
        Tb376fcCamIpcModeResp selResp{};
        uint32_t selPt = 0U;
        bool fellBack = true;
        CHECK(tb376fc_cam_ipc_select_mode_for_ring(
            TB376FC_CAM_SLOT_REAR, TB376FC_CAM_MODE_FULL_4X3, 30U, 0U,
            resp0.ring_total_bytes, TB376FC_CAM_RING_PT_POOL_MAX_BYTES,
            &selResp, &selPt, &fellBack) == TB376FC_CAM_OK);
        CHECK(!fellBack && selResp.mode.mode_id == TB376FC_CAM_MODE_FULL_4X3 && selPt == pt0);

        CHECK(tb376fc_cam_ipc_select_mode_for_ring(
            TB376FC_CAM_SLOT_REAR, TB376FC_CAM_MODE_FULL_4X3, 30U, 0U,
            resp1.ring_total_bytes, pt1,
            &selResp, &selPt, &fellBack) == TB376FC_CAM_OK);
        CHECK(fellBack && selResp.mode.mode_id == TB376FC_CAM_MODE_CROP_16X9 && selPt == pt1);

        CHECK(tb376fc_cam_ipc_select_mode_for_ring(
            TB376FC_CAM_SLOT_REAR, TB376FC_CAM_MODE_FULL_4X3, 30U, 0U,
            32U * 1024U * 1024U, TB376FC_CAM_RING_PT_POOL_MAX_BYTES,
            &selResp, &selPt, &fellBack) == TB376FC_CAM_ERR_ARG);
    }

    /* 10B: GT9772 VCM [0, 1023] strict clamping, bounded slew stepping, live smooth multi-step
     * I2C ramping, and verified OV13B10 Mode 1 register write count provenance. */
    {
        CHECK(tb376fc_cam_vcm_clamp_dac(-1000) == 0U);
        CHECK(tb376fc_cam_vcm_clamp_dac(-1) == 0U);
        CHECK(tb376fc_cam_vcm_clamp_dac(0) == 0U);
        CHECK(tb376fc_cam_vcm_clamp_dac(243) == 243U);
        CHECK(tb376fc_cam_vcm_clamp_dac(1023) == 1023U);
        CHECK(tb376fc_cam_vcm_clamp_dac(1024) == 1023U);
        CHECK(tb376fc_cam_vcm_clamp_dac(65535) == 1023U);

        CHECK(tb376fc_cam_vcm_slew_step(180U, 579U, 80U) == 260U);
        CHECK(tb376fc_cam_vcm_slew_step(579U, 180U, 80U) == 499U);
        CHECK(tb376fc_cam_vcm_slew_step(243U, 300U, 80U) == 300U);
        CHECK(tb376fc_cam_vcm_slew_step(950U, 2000U, 100U) == 1023U);
        CHECK(tb376fc_cam_vcm_slew_step(180U, 579U, 0U) == 579U);

        Tb376fcCamIpcModeReq mreq{};
        mreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        mreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        mreq.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        mreq.fps_num     = 30U;
        Tb376fcCamIpcModeResp mresp{};
        uint32_t ptBytes = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptBytes) == TB376FC_CAM_OK);

        MockCamHw hw;
        hw.continuousRingMode = true;
        hw.rearPresent        = true;
        hw.rearId             = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.vcmPresent         = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
        MockSgRing ring;
        ring.init(mresp.ring_total_bytes, 0x8d8000000ULL, &hw);
        hw.initDefaults();
        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamIpcOpenReq oreq{};
        oreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        oreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        oreq.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        oreq.fps_num     = 30U;

        /* Undersized ring MUST fail cleanly at open with 0 rails powered! */
        Tb376fcCamStreamCtx badCtx{};
        CHECK(tb376fc_cam_stream_open(
            &ops, &rails, &oreq, ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), ring.pagePas[0], ring.pagePas.data(),
            mresp.ring_total_bytes - 4096U, &badCtx) == TB376FC_CAM_ERR_ARG);
        CHECK(rails.ldob14_on == 0U && rails.mmcx_voted == 0U);

        /* Valid Rear Mode 1 (4208x2368, 4K sensor feed) open */
        Tb376fcCamStreamCtx sctx{};
        CHECK(tb376fc_cam_stream_open(
            &ops, &rails, &oreq, ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
            &sctx) == TB376FC_CAM_OK);
        /* Exact factory-verified Rear Mode 1 I2C write count:
         * 129 init + 44 res0 + 6 res1 crop + 2 standby/cbar + 5 GT9772 init + 1 stream_on = 187 */
        CHECK(sctx.i2c_writes_sent == 187U);
        CHECK(hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_IMAGE_CFG_0] ==
              TB376FC_CAM_OV13B10_16X9_IMG_CFG0);
        CHECK(hw.regs[TB376FC_CAM_IFELITE0_BASE + TB376FC_CAM_VFE_WM0_IMAGE_CFG_2] ==
              TB376FC_CAM_OV13B10_STRIDE_BYTES);

        /* Small move (243 -> 300, delta 57 <= 80): exact 1 CCI write, 0 inter-step udelay! */
        const size_t log0 = hw.vcmI2cLog.size();
        const uint32_t ud0 = hw.udelayCalls;
        CHECK(tb376fc_cam_stream_set_focus_dac_slew(
            &ops, &sctx, 300U,
            TB376FC_CAM_VCM_GT9772_SLEW_MAX_STEP, TB376FC_CAM_VCM_GT9772_SLEW_DELAY_US) == TB376FC_CAM_OK);
        CHECK(hw.vcmI2cLog.size() == log0 + 1U);
        CHECK(hw.udelayCalls == ud0);
        CHECK(sctx.vcm_dac == 300U && hw.vcmLastDac == 300U);

        /* Large macro jump (300 -> 579, delta 279): 4 bounded <=80-DAC steps + 3 damping delays */
        const size_t log1 = hw.vcmI2cLog.size();
        const uint32_t ud1 = hw.udelayCalls;
        CHECK(tb376fc_cam_stream_set_focus_dac_slew(
            &ops, &sctx, 579U,
            TB376FC_CAM_VCM_GT9772_SLEW_MAX_STEP, TB376FC_CAM_VCM_GT9772_SLEW_DELAY_US) == TB376FC_CAM_OK);
        CHECK(hw.vcmI2cLog.size() == log1 + 4U);
        CHECK(hw.udelayCalls == ud1 + 3U);
        uint16_t prevDac = 300U;
        for (size_t i = log1; i < hw.vcmI2cLog.size(); ++i) {
            CHECK(hw.vcmI2cLog[i].first == TB376FC_CAM_VCM_GT9772_REG_DAC);
            const uint16_t cur = hw.vcmI2cLog[i].second;
            CHECK(cur <= TB376FC_CAM_VCM_GT9772_DAC_MAX);
            CHECK(cur > prevDac && (cur - prevDac) <= TB376FC_CAM_VCM_GT9772_SLEW_MAX_STEP);
            prevDac = cur;
        }
        CHECK(prevDac == 579U && sctx.vcm_dac == 579U);

        /* Large return jump (579 -> 180, delta 399): 5 bounded <=80-DAC downward steps */
        const size_t log2 = hw.vcmI2cLog.size();
        CHECK(tb376fc_cam_stream_set_focus_dac_slew(
            &ops, &sctx, 180U,
            TB376FC_CAM_VCM_GT9772_SLEW_MAX_STEP, TB376FC_CAM_VCM_GT9772_SLEW_DELAY_US) == TB376FC_CAM_OK);
        CHECK(hw.vcmI2cLog.size() == log2 + 5U);
        prevDac = 579U;
        for (size_t i = log2; i < hw.vcmI2cLog.size(); ++i) {
            const uint16_t cur = hw.vcmI2cLog[i].second;
            CHECK(cur < prevDac && (prevDac - cur) <= TB376FC_CAM_VCM_GT9772_SLEW_MAX_STEP);
            prevDac = cur;
        }
        CHECK(prevDac == 180U && sctx.vcm_dac == 180U);

        /* Out-of-range ceiling clamp during slew (180 -> 2500 clamps cleanly to 1023) */
        CHECK(tb376fc_cam_stream_set_focus_dac_slew(&ops, &sctx, 2500U, 300U, 0U) == TB376FC_CAM_OK);
        CHECK(sctx.vcm_dac == TB376FC_CAM_VCM_GT9772_DAC_MAX && hw.vcmLastDac == 1023U);

        Tb376fcCamShutdownAudit aud{};
        CHECK(tb376fc_cam_stream_close(&ops, &rails, &sctx, &aud) == TB376FC_CAM_OK);
        CHECK(aud.all_off && rails.ldob14_on == 0U);
    }
}

void testSuite11SleepAbortOpenMappingAndEpochGuard() {
    /* 11A: Open error IOReturn classification — SLEEP_ABORT (-20) MUST map to ABORTED (kIOReturnAborted) */
    CHECK(tb376fc_cam_open_error_class(TB376FC_CAM_OK) == TB376FC_CAM_OPEN_IO_SUCCESS);
    CHECK(tb376fc_cam_open_error_class(TB376FC_CAM_ERR_NOMEM) == TB376FC_CAM_OPEN_IO_NOMEM);
    CHECK(tb376fc_cam_open_error_class(TB376FC_CAM_ERR_THERMAL) == TB376FC_CAM_OPEN_IO_ABORTED);
    CHECK(tb376fc_cam_open_error_class(TB376FC_CAM_ERR_SLEEP_ABORT) == TB376FC_CAM_OPEN_IO_ABORTED);
    CHECK(tb376fc_cam_open_error_class(TB376FC_CAM_ERR_MMIO) == TB376FC_CAM_OPEN_IO_IOERROR);
    CHECK(tb376fc_cam_open_error_class(TB376FC_CAM_ERR_CCI_NACK) == TB376FC_CAM_OPEN_IO_IOERROR);
    CHECK(tb376fc_cam_open_error_class(TB376FC_CAM_ERR_CCI_TIMEOUT) == TB376FC_CAM_OPEN_IO_IOERROR);
    CHECK(tb376fc_cam_open_error_class(TB376FC_CAM_ERR_TIMEOUT) == TB376FC_CAM_OPEN_IO_IOERROR);
    CHECK(tb376fc_cam_open_error_class(TB376FC_CAM_ERR_DMA_TIMEOUT) == TB376FC_CAM_OPEN_IO_IOERROR);

    /* 11B: Post-stream_open / pre-worker standby + sleep-epoch re-check predicate */
    CHECK(!tb376fc_cam_open_should_abort_for_sleep(false, 7U, 7U, false));
    CHECK(tb376fc_cam_open_should_abort_for_sleep(true, 7U, 7U, false));
    CHECK(tb376fc_cam_open_should_abort_for_sleep(false, 8U, 7U, false));
    CHECK(tb376fc_cam_open_should_abort_for_sleep(false, 0U, UINT32_MAX, false));
    CHECK(tb376fc_cam_open_should_abort_for_sleep(false, 7U, 7U, true));

    /* 11C: Mid-stream_open S2Idle sleep abort on Rear OV13B10 returns ERR_SLEEP_ABORT -> OPEN_IO_ABORTED
     *      and leaves all rails, GDSC, and GT9772 VCM cleanly powered off (0 mW). */
    {
        Tb376fcCamIpcModeReq mreq{};
        mreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        mreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        mreq.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        mreq.fps_num     = 30U;
        Tb376fcCamIpcModeResp mresp{};
        uint32_t ptBytes = 0U;
        CHECK(tb376fc_cam_ipc_resolve_mode(&mreq, &mresp, &ptBytes) == TB376FC_CAM_OK);

        std::vector<uint8_t> ptPool(TB376FC_CAM_RING_PT_POOL_MAX_BYTES, 0U);
        const uint64_t ptPoolPa = 0x8d9000000ULL;
        MockCamHw hw;
        hw.continuousRingMode = true;
        hw.rearPresent        = true;
        hw.rearId             = TB376FC_CAM_REAR_OV13B10_ID_QTECH;
        hw.vcmPresent         = true;
        hw.sleepReq           = true;
        hw.ptPoolVa = ptPool.data(); hw.ptPoolPa = ptPoolPa; hw.ptPoolBytes = ptBytes;
        MockSgRing ring;
        ring.init(mresp.ring_total_bytes, 0x8da000000ULL, &hw);
        hw.initDefaults();

        Tb376fcCamHwOps ops = makeOps(&hw);
        Tb376fcCamRailState rails{};
        Tb376fcCamIpcOpenReq oreq{};
        oreq.abi_version = TB376FC_CAM_IPC_ABI_VERSION;
        oreq.sensor_slot = TB376FC_CAM_SLOT_REAR;
        oreq.mode_id     = TB376FC_CAM_MODE_CROP_16X9;
        oreq.fps_num     = 30U;
        Tb376fcCamStreamCtx sctx{};

        const int rc = tb376fc_cam_stream_open(
            &ops, &rails, &oreq, ptPool.data(), ptPoolPa, ptBytes,
            ring.backing.data(), ring.pagePas[0], ring.pagePas.data(), ring.backing.size(),
            &sctx);
        CHECK(rc == TB376FC_CAM_ERR_SLEEP_ABORT);
        CHECK(tb376fc_cam_open_error_class(rc) == TB376FC_CAM_OPEN_IO_ABORTED);
        CHECK(!sctx.active && rails.ldob14_on == 0U && rails.mmcx_voted == 0U && rails.ldog1_refs == 0U);
    }
}

}  // namespace

int main() {
    testSuite1FirewallsAndBootArgs();
    testSuite2RailsFlashThermalWatchdog();
    testSuite3Phase1ProbeAndFallback();
    testSuite4Phase2ASmmuAndTpgDma();
    testSuite5Phase2BGc08a8LiveCapture();
    testSuite6Phase2BRearOv13b10Capture();
    testSuite7IpcAbiAndAeGain();
    testSuite8Continuous4BufRingAndSafety();
    testSuite9VcmHysteresisAndRecovery();
    testSuite10HighResBoundsFallbackAndVcmSlew();
    testSuite11SleepAbortOpenMappingAndEpochGuard();

    if (gFailures != 0) {
        std::fprintf(stderr, "FAIL [test_camera_kernel]: %d/%d assertions failed\n", gFailures, gAsserts);
        return 1;
    }
    std::printf("PASS [test_camera_kernel]: 11/11 suites (%d assertions) PASS\n", gAsserts);
    return 0;
}
