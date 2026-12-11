// SPDX-License-Identifier: BSD-2-Clause-Patent
// WCD939x Analog Mics (AMIC1+AMIC3), SoundWire TX Master swr2 (0x07630000),
// LPASS TX_MACRO (0x06ae0000) & VA_MACRO (0x07660000) RO Probe & Bring-up.
// CRITICAL SAFETY LAW: Hard-blocks ALL speaker amplifier & quin_tdm PAs (ZERO speaker writes).
// Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, 0 WC-unsafe builtins.
#include "Tb376fcMicTxInternal.h"

namespace {

using namespace tb376fc_mic_detail;

static inline bool rangesOverlap(uint64_t aStart, uint64_t aSize, uint64_t bStart, uint64_t bEnd) {
    if (aSize == 0ull || bStart >= bEnd) return false;
    if (aStart > UINT64_MAX - aSize) return true;
    const uint64_t aEnd = aStart + aSize;
    return (aStart < bEnd) && (bStart < aEnd);
}

static bool isForbiddenSpeakerTlmmGpio(uint32_t gpio) {
    return (gpio == 12u) || (gpio == 13u) || (gpio == 15u) || (gpio == 38u) ||
           (gpio == 128u) || (gpio == 171u) || (gpio == 175u) ||
           (gpio >= 144u && gpio <= 147u);
}

static int safeRd32(const Tb376fcMicHwOps *ops, uint64_t pa, uint32_t *outVal, Tb376fcMicCodecState *optSt) {
    if (!ops || !ops->read32 || !outVal) return TB376FC_MIC_ERR_ARG;
    if (tb376fc_mic_is_forbidden_pa(pa, 4ull)) return TB376FC_MIC_ERR_FORBIDDEN_PA;
    if (tb376fc_mic_is_forbidden_speaker_pa(pa, 4ull)) {
        if (optSt) optSt->blocked_speaker_attempts += 1u;
        return TB376FC_MIC_ERR_SPEAKER_DENY;
    }
    return (ops->read32(ops->ctx, pa, outVal) == 0) ? TB376FC_MIC_OK : TB376FC_MIC_ERR_MMIO;
}

static int safeWr32(
    const Tb376fcMicHwOps *ops,
    uint64_t pa,
    uint32_t val,
    bool allowWrites,
    Tb376fcMicCodecState *optSt) {
    if (!ops || !ops->write32) return TB376FC_MIC_ERR_ARG;
    if (tb376fc_mic_is_forbidden_pa(pa, 4ull)) return TB376FC_MIC_ERR_FORBIDDEN_PA;
    if (tb376fc_mic_is_forbidden_speaker_pa(pa, 4ull)) {
        if (optSt) optSt->blocked_speaker_attempts += 1u;
        return TB376FC_MIC_ERR_SPEAKER_DENY;
    }
    if (!allowWrites) return TB376FC_MIC_ERR_READONLY;
    const int rc = ops->write32(ops->ctx, pa, val);
    if (rc == 0 && ops->dsb) ops->dsb(ops->ctx);
    return (rc == 0) ? TB376FC_MIC_OK : TB376FC_MIC_ERR_MMIO;
}

static void safeDelayUs(const Tb376fcMicHwOps *ops, uint32_t us) {
    if (ops && ops->udelay && us > 0u) ops->udelay(ops->ctx, us);
}

static inline uint64_t tlmmGpioPa(uint32_t gpio, uint64_t regOff) {
    return TB376FC_MIC_TLMM_GPIO_BASE +
           static_cast<uint64_t>(gpio) * TB376FC_MIC_TLMM_GPIO_STRIDE + regOff;
}

static inline uint64_t lpiGpioPa(uint32_t pin, uint64_t regOff) {
    return TB376FC_MIC_LPI_TLMM_BASE +
           static_cast<uint64_t>(pin) * TB376FC_MIC_LPI_TLMM_STRIDE + regOff;
}

static inline uint64_t swr2Pa(uint32_t off) {
    return TB376FC_MIC_SWR2_BASE + static_cast<uint64_t>(off);
}

static inline uint64_t swr2FifoPa(uint32_t baseOff) {
    /* swr_ctrl_dlkm.ko swrm_probe uses qcom,swr-master-ee-val (default=1 -> +0x1000 => 0x5000!),
     * NOT qcom,swr_master_id (3 -> 0x7000)! */
    const uint32_t off = baseOff + (TB376FC_MIC_SWR2_EE_VAL << 12);
    return TB376FC_MIC_SWR2_BASE + static_cast<uint64_t>(off);
}

static inline uint64_t vaMacroPa(uint32_t off) {
    return TB376FC_MIC_VA_MACRO_BASE + static_cast<uint64_t>(off);
}

static inline uint64_t txMacroPa(uint32_t off) {
    return TB376FC_MIC_TX_MACRO_BASE + static_cast<uint64_t>(off);
}

static uint8_t allocSwrCmdId(Tb376fcMicCodecState *st) {
    const uint8_t id = (st && st->next_cmd_id >= 1u && st->next_cmd_id <= 14u) ? st->next_cmd_id : 1u;
    if (st) st->next_cmd_id = (id >= 14u) ? 1u : static_cast<uint8_t>(id + 1u);
    return id;
}

static int scanSwr2ForWcdTxSlave(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicCodecState *optSt,
    bool *outFound,
    uint8_t *outDevNum,
    uint64_t *outDevId48) {
    if (!outFound || !outDevNum || !outDevId48) return TB376FC_MIC_ERR_ARG;
    *outFound = false;
    *outDevNum = 0u;
    *outDevId48 = 0ull;
    for (uint32_t dev = 1u; dev <= TB376FC_MIC_SWR2_MAX_SLAVES; ++dev) {
        uint32_t id1 = 0u, id2 = 0u;
        const uint32_t off1 = TB376FC_MIC_SWRM_ENUM_SLV_ID1_BASE + (dev << 3);
        const uint32_t off2 = TB376FC_MIC_SWRM_ENUM_SLV_ID2_BASE + (dev << 3);
        if (safeRd32(ops, swr2Pa(off1), &id1, optSt) != TB376FC_MIC_OK) continue;
        if (safeRd32(ops, swr2Pa(off2), &id2, optSt) != TB376FC_MIC_OK) continue;
        const uint64_t devId48 = static_cast<uint64_t>(id1) |
                                 (static_cast<uint64_t>(id2 & 0xffffu) << 32);
        if (optSt && optSt->first_slv_dev == 0u && devId48 != 0ull && devId48 != UINT64_C(0x0000ffffffffffff)) {
            optSt->first_slv_dev = static_cast<uint8_t>(dev);
            optSt->first_slv_id1 = id1;
            optSt->first_slv_id2 = id2;
        }
        if (devId48 == TB376FC_MIC_WCD939X_SWR_DEVID48) {
            *outFound = true;
            *outDevNum = static_cast<uint8_t>(dev);
            *outDevId48 = devId48;
            return TB376FC_MIC_OK;
        }
    }
    return TB376FC_MIC_OK;
}

static int configureTxSwrPinctrl(
    const Tb376fcMicHwOps *ops,
    bool allowWrites,
    Tb376fcMicCodecState *st) {
    /* Clear EGPIO_ENABLE (bit 12 -> LPI owns pad) on ALL 4 TX SWR TLMM pins (TLMM = 138 + lpi_gpio):
     *   TLMM 138 (lpi_gpio 0: tx_swr_clk), TLMM 139 (lpi_gpio 1: tx_swr_data0),
     *   TLMM 140 (lpi_gpio 2: tx_swr_data1), TLMM 152 (lpi_gpio 14: tx_swr_data2).
     * All 4 are strictly outside forbidden speaker TLMM pins (12,13,15,38,128,144..147,171,175). */
    const uint32_t tlmmPins[4] = {
        TB376FC_MIC_GPIO_TX_SWR_CLK_EGPIO,
        TB376FC_MIC_GPIO_TX_SWR_EGPIO,
        TB376FC_MIC_GPIO_TX_SWR_D1_EGPIO,
        TB376FC_MIC_GPIO_TX_SWR_D2_EGPIO
    };
    int rc = TB376FC_MIC_OK;
    for (uint32_t i = 0u; i < 4u; ++i) {
        uint32_t cfg = 0u;
        const uint64_t cfgPa = tlmmGpioPa(tlmmPins[i], TB376FC_MIC_TLMM_GPIO_CFG_OFF);
        rc = safeRd32(ops, cfgPa, &cfg, st);
        if (rc != TB376FC_MIC_OK) return rc;
        if ((cfg & TB376FC_MIC_TLMM_EGPIO_PRESENT) != 0u) {
            cfg &= ~TB376FC_MIC_TLMM_EGPIO_ENABLE;
            rc = safeWr32(ops, cfgPa, cfg, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
        }
        if (st && i == 0u) (void)safeRd32(ops, cfgPa, &st->tlmm_138_cfg, st);
        if (st && i == 1u) (void)safeRd32(ops, cfgPa, &st->tlmm_139_cfg, st);
    }
    /* Exact lpass_cdc_va_macro_tx_va_mclk_enable (0x110c): CLEAR chip-wakeup-maskbit (bit 7 of
     * 0x0f18b008) when ACTIVE (bit 7 = 1 is sleep wakeup mode only!). */
    uint32_t wkp = 0u;
    if (safeRd32(ops, tlmmGpioPa(TB376FC_MIC_GPIO_TX_SWR_EGPIO, TB376FC_MIC_TLMM_GPIO_INTR_CFG_OFF),
                 &wkp, st) == TB376FC_MIC_OK) {
        rc = safeWr32(ops, tlmmGpioPa(TB376FC_MIC_GPIO_TX_SWR_EGPIO, TB376FC_MIC_TLMM_GPIO_INTR_CFG_OFF),
                      wkp & ~(UINT32_C(1) << 7), allowWrites, st);
        if (rc != TB376FC_MIC_OK) return rc;
    }
    const uint32_t lpiPins[4] = {
        TB376FC_MIC_LPI_PIN_TX_SWR_CLK,
        TB376FC_MIC_LPI_PIN_TX_SWR_DATA0,
        TB376FC_MIC_LPI_PIN_TX_SWR_DATA1,
        TB376FC_MIC_LPI_PIN_TX_SWR_DATA2
    };
    for (uint32_t i = 0u; i < 4u; ++i) {
        const uint64_t pa = lpiGpioPa(lpiPins[i], 0u);
        uint32_t cur = 0u;
        rc = safeRd32(ops, pa, &cur, st);
        if (rc != TB376FC_MIC_OK) return rc;
        const uint32_t activeLow10 = (i == 0u)
            ? TB376FC_MIC_LPI_SWR_CLK_ACTIVE_CFG
            : TB376FC_MIC_LPI_SWR_DATA_ACTIVE_CFG;
        rc = safeWr32(ops, pa, (cur & ~TB376FC_MIC_LPI_CFG_LOW10_MASK) | activeLow10, allowWrites, st);
        if (rc != TB376FC_MIC_OK) return rc;
    }
    return TB376FC_MIC_OK;
}

static int pulseWcd939xReset(
    const Tb376fcMicHwOps *ops,
    bool allowWrites,
    Tb376fcMicCodecState *st) {
    const uint64_t cfgPa = tlmmGpioPa(TB376FC_MIC_GPIO_WCD_RESET, TB376FC_MIC_TLMM_GPIO_CFG_OFF);
    const uint64_t ioPa  = tlmmGpioPa(TB376FC_MIC_GPIO_WCD_RESET, TB376FC_MIC_TLMM_GPIO_IN_OUT_OFF);
    uint32_t curCfg = 0u;
    int rc = safeRd32(ops, cfgPa, &curCfg, st);
    if (rc != TB376FC_MIC_OK) return rc;
    /* TLMM 150 (lpi_gpio12, wcd_reset_active function="gpio"): when EGPIO_PRESENT (bit 11) is set,
     * pinctrl-msm MUST SET EGPIO_ENABLE (bit 12 = 1 -> APPS TLMM owns pad, 0 = LPI owns pad)! */
    const uint32_t egpioBits = ((curCfg & TB376FC_MIC_TLMM_EGPIO_PRESENT) != 0u)
        ? (TB376FC_MIC_TLMM_EGPIO_PRESENT | TB376FC_MIC_TLMM_EGPIO_ENABLE)
        : 0u;
    const uint32_t gpioCfg = egpioBits | TB376FC_MIC_TLMM_DRV_16MA | TB376FC_MIC_TLMM_OE_BIT;
    rc = safeWr32(ops, cfgPa, gpioCfg, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    if (st) (void)safeRd32(ops, cfgPa, &st->tlmm_150_cfg, st);
    rc = safeWr32(ops, ioPa, 0u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 5000u);
    rc = safeWr32(ops, ioPa, TB376FC_MIC_TLMM_OUT_HIGH, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 15000u);
    return TB376FC_MIC_OK;
}

static int applyVaFsGenEarly(
    const Tb376fcMicHwOps *ops,
    bool allowWrites,
    Tb376fcMicCodecState *st) {
    /* Exact running.dts lpass-cdc qcom,fs-gen-sequence (must run BEFORE swr2@0x07630000 init!):
     * VA_MACRO (0x07660000): 0x0000=0x01, 0x0004=0x03->0x01, 0x0080=0x02
     * TX_MACRO (0x06ae0000): 0x0000=0x01 (MCLK_EN), 0x0004=0x03->0x01 (FS_CNT_EN),
     *                        0x0008=0x01 (SWR_CLK_EN), 0x0088=0x00 (TOP_CFG0: SWR_MIC clears bit 0!) */
    int rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_TOP_CFG0), 0x01u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_DMIC_CFG), 0x03u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_DMIC_CFG), 0x01u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_SWR_CTRL), 0x02u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    /* Exact lpass_cdc_va_macro_tx_va_mclk_enable (0x124c..0x12b0): VA_MACRO+0x0008 (0x3008) 2->3->1
     * resets & enables SWR2_CLK so swr2@0x07630000 registers are writable! */
    rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_SWR_CLK_RST), 0x02u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 100u);
    rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_SWR_CLK_RST), 0x03u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 100u);
    rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_SWR_CLK_RST), 0x01u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 100u);
    rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_CLK_MCLK_CTRL), 0x01u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_CLK_FS_CNT_CTRL), 0x03u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_CLK_FS_CNT_CTRL), 0x01u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_CLK_SWR_CTRL), 0x01u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_TOP_CFG0), 0x00u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 500u);
    return TB376FC_MIC_OK;
}

static int applyMacroDecimators(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicRoute route,
    bool allowWrites,
    Tb376fcMicCodecState *st) {
    int rc = TB376FC_MIC_OK;

    const bool useVa = (route == TB376FC_MIC_ROUTE_VA_TX0_STEREO ||
                        route == TB376FC_MIC_ROUTE_VA_TX0_MONO);
    const bool stereo = (route == TB376FC_MIC_ROUTE_RXTX_TX3_STEREO ||
                         route == TB376FC_MIC_ROUTE_VA_TX0_STEREO);

    /* Shared VA_MACRO SWR_MIC routing required by BOTH TX_MACRO and VA_MACRO paths!
     *   - lpass_cdc_va_macro_init (0x1a24..0x1a58): 0x30d0/d4/d8 mask=0xee val=0xcc
     *   - lpass_cdc_tx_macro_put_dec_enum (0x1e20) & va_macro_put_dec_enum (0x38ec):
     *     0x3094 (VA_MACRO + 0x0094) mask=0x80 val=0x00 (clears DMIC clock gate -> SWR_MIC!)
     *   - lpass_cdc_tx_macro_enable_dec (0x15b0): 0x30dc mask=0x0f val=0x00 */
    uint32_t va94 = 0u;
    (void)safeRd32(ops, vaMacroPa(TB376FC_MIC_VA_DMIC_CLK_CTL), &va94, st);
    rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_DMIC_CLK_CTL), va94 & ~UINT32_C(0x80), allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    (void)safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_SWR_MIC_CTL), 0x00u, allowWrites, st);
    const uint32_t vaCtlRegs[3] = {
        TB376FC_MIC_VA_SWR_MIC_CTL0,
        TB376FC_MIC_VA_SWR_MIC_CTL1,
        TB376FC_MIC_VA_SWR_MIC_CTL2
    };
    for (uint32_t i = 0u; i < 3u; ++i) {
        uint32_t vcur = 0u;
        (void)safeRd32(ops, vaMacroPa(vaCtlRegs[i]), &vcur, st);
        rc = safeWr32(ops, vaMacroPa(vaCtlRegs[i]), (vcur & ~0xeeu) | 0xccu, allowWrites, st);
        if (rc != TB376FC_MIC_OK) return rc;
    }
    if (st) {
        (void)safeRd32(ops, vaMacroPa(TB376FC_MIC_VA_DMIC_CLK_CTL), &st->va_r94_rb, st);
    }

    if (useVa) {
        /* Exact lpass_cdc_va_macro_put_dec_enum (0x38d4) + enable_dec:
         *   0x0100 + d*8 ([3:0]): va_smic_enum = 5 (SWR_MIC4), 6 (SWR_MIC5)
         *   0x0104 + d*8 ([0]):   va_dec_enum  = 1 (SWR_MIC)
         *   0x0404 + d*0x80:      TX_PATH_CFG0 = 0xc0 (bit7=1 SWR_MIC! | [6:5]=2 CF=150Hz) */
        const uint32_t smicList[4] = {
            TB376FC_MIC_TX_SMIC_SWR_MIC4,
            TB376FC_MIC_TX_SMIC_SWR_MIC5,
            TB376FC_MIC_TX_SMIC_SWR_MIC4,
            TB376FC_MIC_TX_SMIC_SWR_MIC5
        };
        const uint32_t count = stereo ? 4u : 2u;
        for (uint32_t d = 0u; d < count; ++d) {
            rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_INP_MUX_CFG0_BASE + d * 8u), smicList[d], allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_INP_MUX_CFG1_BASE + d * 8u),
                          TB376FC_MIC_TX_DEC_MUX_SWR_MIC, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_TX_PATH_CFG0_BASE + d * 0x80u),
                          TB376FC_MIC_TX_PATH_CFG0_SWR_MIC, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_TX_PATH_CTL_BASE + d * 0x80u),
                          TB376FC_MIC_TX_DEC_CTL_MUTE | 0x04u, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_TX_PATH_CTL_BASE + d * 0x80u),
                          TB376FC_MIC_TX_DEC_CTL_48K_MUTED, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_TX_PATH_CFG1_BASE + d * 0x80u), 0x00u, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            safeDelayUs(ops, 1000u);
            /* Hold HPF in cut-freq-change/init state (0x02) until WCD939x HPF1/2_INIT clears! */
            rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_TX_PATH_CFG1_BASE + d * 0x80u), 0x02u, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_TX_PATH_CTL_BASE + d * 0x80u),
                          TB376FC_MIC_TX_DEC_CTL_48K_EN, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_TX_VOL_CTL_BASE + d * 0x80u),
                          TB376FC_MIC_TX_DEC_VOL_DEFAULT, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
        }
        if (st) {
            (void)safeRd32(ops, vaMacroPa(TB376FC_MIC_VA_TX_PATH_CTL_BASE), &st->tx_dec2_ctl_rb, st);
            (void)safeRd32(ops, vaMacroPa(TB376FC_MIC_VA_TX_PATH_CFG0_BASE), &st->tx_dec2_cfg0_rb, st);
        }
    } else {
        /* Exact lpass_cdc_tx_macro_dlkm.ko init (0x0ae4) + put_dec_enum (0x1e08) + enable_dec (0x1658) + unmute (0x11bc):
         *   TX_TOP_CFG0 (0x0088) = 0x00, TX_PATH_SEC2 (0x042c) = [5:0]=0x0a,
         *   TX_PATH_CFG0 (0x0404 + d*0x80) = 0xc0 (bit7=1 SWR_MIC! | [6:5]=2 CF=150Hz),
         *   TX_PATH_MUTE (0x0408 + d*0x80) &= ~0x01 (mute_stream_dec_unmute clears bit 0!) */
        rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_TOP_CFG0), 0x00u, allowWrites, st);
        if (rc != TB376FC_MIC_OK) return rc;
        uint32_t sec2 = 0u;
        (void)safeRd32(ops, txMacroPa(TB376FC_MIC_TX_PATH_SEC2), &sec2, st);
        (void)safeWr32(ops, txMacroPa(TB376FC_MIC_TX_PATH_SEC2), (sec2 & ~0x3fu) | 0x0au, allowWrites, st);
        /* Enable TX_DEC0..3 so RXTX_TX3 chMask=0x06 (DEC1+DEC2) & endfire (DEC2+DEC3) both receive SWR_MIC4/5 */
        const uint32_t smicList[4] = {
            TB376FC_MIC_TX_SMIC_SWR_MIC4,
            TB376FC_MIC_TX_SMIC_SWR_MIC4,
            TB376FC_MIC_TX_SMIC_SWR_MIC5,
            TB376FC_MIC_TX_SMIC_SWR_MIC5
        };
        const uint32_t count = stereo ? 4u : 3u;
        for (uint32_t d = 0u; d < count; ++d) {
            rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_INP_MUX_CFG0_BASE + d * 8u), smicList[d], allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_INP_MUX_CFG1_BASE + d * 8u),
                          TB376FC_MIC_TX_DEC_MUX_SWR_MIC, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_PATH_CFG0_BASE + d * 0x80u),
                          TB376FC_MIC_TX_PATH_CFG0_SWR_MIC, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_PATH_CTL_BASE + d * 0x80u),
                          TB376FC_MIC_TX_DEC_CTL_MUTE | 0x04u, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_PATH_CTL_BASE + d * 0x80u),
                          TB376FC_MIC_TX_DEC_CTL_48K_MUTED, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_PATH_CFG1_BASE + d * 0x80u), 0x00u, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            safeDelayUs(ops, 1000u);
            /* Exact tx_macro_enable_dec (0x1748): hold TX_PATH_CFG1=0x02 until WCD939x HPF1/2_INIT clears! */
            rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_PATH_CFG1_BASE + d * 0x80u), 0x02u, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_PATH_CTL_BASE + d * 0x80u),
                          TB376FC_MIC_TX_DEC_CTL_48K_EN, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            uint32_t m408 = 0u;
            (void)safeRd32(ops, txMacroPa(TB376FC_MIC_TX_PATH_MUTE_CTL_BASE + d * 0x80u), &m408, st);
            rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_PATH_MUTE_CTL_BASE + d * 0x80u),
                          m408 & ~UINT32_C(0x01), allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
            rc = safeWr32(ops, txMacroPa(TB376FC_MIC_TX_VOL_CTL_BASE + d * 0x80u),
                          TB376FC_MIC_TX_DEC_VOL_DEFAULT, allowWrites, st);
            if (rc != TB376FC_MIC_OK) return rc;
        }
        if (st) {
            (void)safeRd32(ops, txMacroPa(TB376FC_MIC_TX_PATH_CTL_BASE + 2u * 0x80u), &st->tx_dec2_ctl_rb, st);
            (void)safeRd32(ops, txMacroPa(TB376FC_MIC_TX_PATH_CFG0_BASE + 2u * 0x80u), &st->tx_dec2_cfg0_rb, st);
        }
    }
    return TB376FC_MIC_OK;
}

static int releaseMacroHpfAfterWcdClear(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicRoute route,
    bool allowWrites,
    Tb376fcMicCodecState *st) {
    /* Exact lpass_cdc_tx_macro_tx_hpf_corner_freq_callback (0xfd8..0x1090):
     *   AFTER WCD939x clears 0x300f[6:5] (HPF1/2_INIT):
     *   1. Re-write TX_PATH_CFG0 (0x404) = 0xc0 (SWR_MIC | CF=150Hz)
     *   2. Hold TX_PATH_CFG1 (0x418) = 0x02 (HPF_CUT_FREQ_CHANGE)
     *   3. Sleep 20 ms while decimator HPF initializes cleanly on live zero-centered PDM
     *   4. Transition TX_PATH_CFG1 (0x418) = 0x01 (DC_BLK_HPF active, removes DC before 16-bit FIFO!) */
    const bool useVa = (route == TB376FC_MIC_ROUTE_VA_TX0_STEREO ||
                        route == TB376FC_MIC_ROUTE_VA_TX0_MONO);
    const bool stereo = (route == TB376FC_MIC_ROUTE_RXTX_TX3_STEREO ||
                         route == TB376FC_MIC_ROUTE_VA_TX0_STEREO);
    const uint32_t count = useVa ? (stereo ? 4u : 2u) : (stereo ? 4u : 3u);
    int rc = TB376FC_MIC_OK;

    for (uint32_t d = 0u; d < count; ++d) {
        const uint64_t cfg0Pa = useVa
            ? vaMacroPa(TB376FC_MIC_VA_TX_PATH_CFG0_BASE + d * 0x80u)
            : txMacroPa(TB376FC_MIC_TX_PATH_CFG0_BASE + d * 0x80u);
        const uint64_t cfg1Pa = useVa
            ? vaMacroPa(TB376FC_MIC_VA_TX_PATH_CFG1_BASE + d * 0x80u)
            : txMacroPa(TB376FC_MIC_TX_PATH_CFG1_BASE + d * 0x80u);
        rc = safeWr32(ops, cfg0Pa, TB376FC_MIC_TX_PATH_CFG0_SWR_MIC, allowWrites, st);
        if (rc != TB376FC_MIC_OK) return rc;
        rc = safeWr32(ops, cfg1Pa, 0x02u, allowWrites, st);
        if (rc != TB376FC_MIC_OK) return rc;
    }
    safeDelayUs(ops, 20000u);
    for (uint32_t d = 0u; d < count; ++d) {
        const uint64_t cfg1Pa = useVa
            ? vaMacroPa(TB376FC_MIC_VA_TX_PATH_CFG1_BASE + d * 0x80u)
            : txMacroPa(TB376FC_MIC_TX_PATH_CFG1_BASE + d * 0x80u);
        rc = safeWr32(ops, cfg1Pa, 0x01u, allowWrites, st);
        if (rc != TB376FC_MIC_OK) return rc;
    }
    return TB376FC_MIC_OK;
}

static int swr2UpdateBits(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicCodecState *st,
    uint8_t devNum,
    uint16_t regAddr,
    uint8_t mask,
    uint8_t val,
    uint8_t fallbackBase) {
    uint8_t cur = fallbackBase;
    if (tb376fc_mic_swr2_read_reg(ops, st, devNum, regAddr, &cur) != TB376FC_MIC_OK) {
        cur = fallbackBase;
    }
    const uint8_t next = static_cast<uint8_t>((cur & static_cast<uint8_t>(~mask)) | (val & mask));
    return tb376fc_mic_swr2_write_reg(ops, st, devNum, regAddr, next);
}

static int swr2BroadcastWrite(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicCodecState *st,
    uint8_t cmdId,
    uint16_t regAddr,
    uint8_t val,
    uint32_t delayUs) {
    const uint32_t word = (static_cast<uint32_t>(val) << 24) |
                          (UINT32_C(0x0f) << 20) |
                          (static_cast<uint32_t>(cmdId & 0x0fu) << 16) |
                          static_cast<uint32_t>(regAddr);
    const int rc = safeWr32(ops, swr2FifoPa(TB376FC_MIC_SWRM_CMD_FIFO_WR_BASE), word, true, st);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, delayUs);
    if (st) st->swr_writes += 1u;
    return TB376FC_MIC_OK;
}

static int enableSwr2Tx2DataPort(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicCodecState *st,
    uint8_t devNum,
    bool allowWrites) {
    /* Exact running.dts qcom,tx_swr_ch_map + qcom,swr-tx-port-params + swr_ctrl_dlkm.ko:
     *   - WCD939x ADC1 (0x1e) + ADC2 (0x1f) are FIXED on Slave Port 0 = DP1 (0x0100, NOT DP3=0x0300!),
     *     with UC0 (9.6 MHz) off1=0, lane=1 (tx_swr_data1 = lpi_gpio2 = TLMM 140), si=1, bp_mode=1!
     *   - swr2 Master Port 3 (0x1300) receives the matching timeslots & routes them to SWR_MIC4/5!
     *   - Frame shape = 50 rows x 16 cols (0x0f, NOT 0x18!), ssp_period-1 = 5 (0x0005000f)! */
    uint32_t bankStat = 0u;
    (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_MCP_BANK_STAT), &bankStat, st);
    const uint32_t curBank = bankStat & 1u;
    const uint32_t nextBank = curBank ^ 1u;
    if (st) st->swr_bank_before = static_cast<uint8_t>(curBank);

    /* 1. Exact swrm_slvdev_datapath_control (0x4410..0x4440): broadcast multi-lane reg (0x00e0 B0 / 0x00f0 B1) = 1 */
    const uint16_t laneEnReg = (nextBank != 0u) ? UINT16_C(0x00f0) : UINT16_C(0x00e0);
    int rc = swr2BroadcastWrite(ops, st, allocSwrCmdId(st), laneEnReg, 0x01u, 200u);
    if (rc != TB376FC_MIC_OK) return rc;

    /* 2. Exact swrm_copy_data_port_config (0x7280..0x771c) for Slave DP1 (1-bit PDM TX, w3==w6):
     *    ONLY writes 0x0102=0x00 and slvBank +0, +2, +3, +4, +5, +6, +7, +8!
     *    NEVER writes PCM-only 0x01d4/0x01cc/0x01c4 or slvBank+1! */
    const uint16_t slvBank = (nextBank != 0u) ? UINT16_C(0x0130) : UINT16_C(0x0120);
    const uint16_t dpRegs[9] = {
        UINT16_C(0x0102),                    /* DP1_BlockCtrl1: word_len-1 = 0 (1-bit PDM) */
        static_cast<uint16_t>(slvBank + 0u), /* DP1_ChannelEn:   0x03 (ADC1 + ADC2)        */
        static_cast<uint16_t>(slvBank + 2u), /* DP1_SampleCtrl1: 0x01 (si=1 -> 9.6MHz DDR) */
        static_cast<uint16_t>(slvBank + 3u), /* DP1_SampleCtrl2: 0x00 (si >> 8 = 0)        */
        static_cast<uint16_t>(slvBank + 4u), /* DP1_OffsetCtrl1: 0x00 (off1=0)             */
        static_cast<uint16_t>(slvBank + 5u), /* DP1_OffsetCtrl2: 0x00 (off2=0)             */
        static_cast<uint16_t>(slvBank + 6u), /* DP1_Hctrl:       0xf0 (HSTOP=15, HSTART=0) */
        static_cast<uint16_t>(slvBank + 7u), /* DP1_BlockCtrl3:  0x01 (bp_mode=1)          */
        static_cast<uint16_t>(slvBank + 8u)  /* DP1_LaneCtrl:    0x01 (Data Lane 1!)       */
    };
    const uint8_t dpVals[9] = {
        0x00u, 0x03u, 0x01u, 0x00u,
        0x00u, 0x00u, 0xf0u, 0x01u,
        TB376FC_MIC_SWR2_ADC12_DATA_LANE
    };
    for (uint32_t i = 0u; i < 9u; ++i) {
        rc = tb376fc_mic_swr2_write_reg(ops, st, devNum, dpRegs[i], dpVals[i]);
        if (rc != TB376FC_MIC_OK) return rc;
    }

    /* 3. Exact swrm_copy_data_port_config (0x6eec..0x6f38, 0x7a14..0x7a70) for Master Port 3 (0x1300 + bank*0x40):
     *    0x1324/64 = (ch_en<<24)|(si&0xff) = 0x03000001
     *    0x1328/68 = SWRM_DP_BLOCK_CTRL3_BK = bp_mode (0x01)
     *    0x133c/7c = SWRM_DP_PORT_CTRL2_BANK = si >> 8 (0x00) */
    const uint32_t pOff = TB376FC_MIC_SWR2_TX2_MASTER_PORT << 8;
    const uint32_t bOff = nextBank << 6;
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_DP_PORT_CTRL_BANK + pOff + bOff),
                  (UINT32_C(0x03) << 24) | UINT32_C(0x01), allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_DP_BLOCK_CTRL3_BK + pOff + bOff),
                  0x01u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_DP_BLOCK_CTRL1 + pOff),
                  0x00u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_DP_BLOCK_CTRL2_BK + pOff + bOff),
                  0x00u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_DP_HCTRL_BANK + pOff + bOff),
                  0xf0u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_DP_LANE_CTRL_BANK + pOff + bOff),
                  static_cast<uint32_t>(TB376FC_MIC_SWR2_ADC12_DATA_LANE), allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_DP_PORT_CTRL2_BANK + pOff + bOff),
                  0x00u, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;
    /* NOTE: 0x1054 + pOff is SWRM_DP_PCM_PORT_CTRL (swrm_pcm_port_config 0x7cfc: skipped for 1-bit PDM!). */

    /* 4. Exact swrm_slvdev_datapath_control (0x45e8..0x4628): Master SWRM_MCP_FRAME_CTRL_BANK
     *    (0x101c=B0, 0x105c=B1): 50 rows x 16 cols (0x0f), ssp_period-1 = (2*9.6M)/(50*16*4000)-1 = 5! */
    const uint32_t frameCtrlOff = (nextBank != 0u)
        ? TB376FC_MIC_SWRM_MCP_FRAME_CTRL_BK1
        : TB376FC_MIC_SWRM_MCP_FRAME_CTRL_BK0;
    uint32_t curFrameCtrl = 0u;
    (void)safeRd32(ops, swr2Pa(frameCtrlOff), &curFrameCtrl, st);
    const uint32_t nextFrameCtrl = (curFrameCtrl & UINT32_C(0xff00f800)) | UINT32_C(0x0005000f);
    rc = safeWr32(ops, swr2Pa(frameCtrlOff), nextFrameCtrl, allowWrites, st);
    if (rc != TB376FC_MIC_OK) return rc;

    /* 5. Exact swrm_update_clk_base_and_scale (0x6da8..0x6e14) + Broadcast Bank Switch (0x463c..0x4658):
     *    devNum 0x004d=0x01, 0x0062/0x0072=0x01, then broadcast dev=0xf cmd=0xf reg=0x0060/0x0070 val=0x0f! */
    rc = tb376fc_mic_swr2_write_reg(ops, st, devNum, UINT16_C(0x004d), 0x01u);
    if (rc != TB376FC_MIC_OK) return rc;
    const uint16_t clkScaleReg = (nextBank != 0u) ? UINT16_C(0x0072) : UINT16_C(0x0062);
    rc = tb376fc_mic_swr2_write_reg(ops, st, devNum, clkScaleReg, 0x01u);
    if (rc != TB376FC_MIC_OK) return rc;

    const uint16_t frameSwitchReg = (nextBank != 0u) ? UINT16_C(0x0070) : UINT16_C(0x0060);
    rc = swr2BroadcastWrite(ops, st, 0x0fu, frameSwitchReg, 0x0fu, 2000u);
    if (rc != TB376FC_MIC_OK) return rc;

    uint32_t bankAfter = 0u;
    (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_MCP_BANK_STAT), &bankAfter, st);
    if (st) {
        const uint32_t actBk = bankAfter & 1u;
        const uint32_t actBOff = actBk << 6;
        const uint16_t actSlvBk = (actBk != 0u) ? UINT16_C(0x0130) : UINT16_C(0x0120);
        st->swr_bank_after = static_cast<uint8_t>(actBk);
        (void)tb376fc_mic_swr2_read_reg(ops, st, devNum, TB376FC_MIC_WCD939X_DP1_INT_STAT, &st->wcd_dp1_stat);
        (void)tb376fc_mic_swr2_read_reg(ops, st, devNum, static_cast<uint16_t>(actSlvBk + 0u), &st->wcd_dp1_chen);
        (void)tb376fc_mic_swr2_read_reg(ops, st, devNum, static_cast<uint16_t>(actSlvBk + 8u), &st->wcd_dp1_lane);
        (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_DP_PORT_CTRL_BANK + pOff + actBOff), &st->swr_m3_ctrl, st);
        (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_DP_BLOCK_CTRL3_BK + pOff + actBOff), &st->swr_m3_b3, st);
        (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_DP_LANE_CTRL_BANK + pOff + actBOff), &st->swr_m3_lane, st);
        (void)safeRd32(ops, swr2FifoPa(TB376FC_MIC_SWRM_INT_STAT_BASE), &st->swr_int_status, st);
    }
    return TB376FC_MIC_OK;
}

}  // namespace

extern "C" bool tb376fc_mic_is_forbidden_pa(uint64_t pa, uint64_t size) {
    if (size == 0ull) return false;
    if (pa > UINT64_MAX - size) return true;
    return rangesOverlap(pa, size, TB376FC_MIC_FORBID_TLMM_LO_START, TB376FC_MIC_FORBID_TLMM_LO_END) ||
           rangesOverlap(pa, size, TB376FC_MIC_FORBID_SPLASH_START, TB376FC_MIC_FORBID_SPLASH_END) ||
           rangesOverlap(pa, size, TB376FC_MIC_FORBID_TZ_HIGH_START, TB376FC_MIC_FORBID_TZ_HIGH_END);
}

extern "C" bool tb376fc_mic_is_forbidden_speaker_pa(uint64_t pa, uint64_t size) {
    if (size == 0ull) return false;
    if (pa > UINT64_MAX - size) return true;
    if (rangesOverlap(pa, size, TB376FC_MIC_FORBID_SPK_I2C_START, TB376FC_MIC_FORBID_SPK_I2C_END) ||
        rangesOverlap(pa, size, TB376FC_MIC_FORBID_SPK_LPI_START, TB376FC_MIC_FORBID_SPK_LPI_END) ||
        rangesOverlap(pa, size, TB376FC_MIC_FORBID_SPK_TLMM_TDM_S, TB376FC_MIC_FORBID_SPK_TLMM_TDM_E)) {
        return true;
    }
    const uint64_t tlmmEnd = TB376FC_MIC_TLMM_GPIO_BASE + TB376FC_MIC_TLMM_GPIO_SIZE;
    if (rangesOverlap(pa, size, TB376FC_MIC_TLMM_GPIO_BASE, tlmmEnd)) {
        const uint64_t startOff = (pa > TB376FC_MIC_TLMM_GPIO_BASE)
            ? (pa - TB376FC_MIC_TLMM_GPIO_BASE) : 0ull;
        const uint64_t endPa = ((pa + size) < tlmmEnd) ? (pa + size) : tlmmEnd;
        const uint64_t lastOff = (endPa > TB376FC_MIC_TLMM_GPIO_BASE)
            ? (endPa - 1ull - TB376FC_MIC_TLMM_GPIO_BASE) : 0ull;
        const uint32_t gFirst = static_cast<uint32_t>(startOff / TB376FC_MIC_TLMM_GPIO_STRIDE);
        const uint32_t gLast = static_cast<uint32_t>(lastOff / TB376FC_MIC_TLMM_GPIO_STRIDE);
        for (uint32_t g = gFirst; g <= gLast && g < 200u; ++g) {
            if (isForbiddenSpeakerTlmmGpio(g)) return true;
        }
    }
    return false;
}

extern "C" void tb376fc_mic_volatile_zero(void *dst, size_t bytes) {
    if (!dst || bytes == 0u) return;
    uintptr_t addr = reinterpret_cast<uintptr_t>(dst);
    size_t rem = bytes;
    while (rem > 0u && (addr & 7u) != 0u) {
        *reinterpret_cast<volatile uint8_t *>(addr) = 0u;
        addr += 1u;
        rem -= 1u;
    }
    while (rem >= 8u) {
        *reinterpret_cast<volatile uint64_t *>(addr) = 0ull;
        addr += 8u;
        rem -= 8u;
    }
    while (rem > 0u) {
        *reinterpret_cast<volatile uint8_t *>(addr) = 0u;
        addr += 1u;
        rem -= 1u;
    }
}

extern "C" Tb376fcMicMode tb376fc_mic_resolve_boot_mode(bool probe_arg, uint32_t active_arg) {
    if (probe_arg) return TB376FC_MIC_MODE_PROBE;
    if (active_arg != 0u) return TB376FC_MIC_MODE_ACTIVE;
    return TB376FC_MIC_MODE_OFF;
}

extern "C" int tb376fc_mic_codec_ro_probe(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicCodecRoProbe *out_probe) {
    if (!ops || !ops->read32 || !out_probe) return TB376FC_MIC_ERR_ARG;
    zeroMem(out_probe, sizeof(*out_probe));
    if (safeRd32(ops, tlmmGpioPa(TB376FC_MIC_GPIO_WCD_RESET, 0u),
                 &out_probe->tlmm_wcd_rst_cfg, nullptr) == TB376FC_MIC_OK) {
        out_probe->tlmm_wcd_rst_ok = true;
    }
    if (safeRd32(ops, tlmmGpioPa(TB376FC_MIC_GPIO_TX_SWR_EGPIO, 0u),
                 &out_probe->tlmm_tx_swr_cfg, nullptr) == TB376FC_MIC_OK) {
        out_probe->tlmm_tx_swr_ok = true;
    }
    if (safeRd32(ops, lpiGpioPa(TB376FC_MIC_LPI_PIN_TX_SWR_CLK, 0u),
                 &out_probe->lpi_swr_clk_cfg, nullptr) == TB376FC_MIC_OK) {
        out_probe->lpi_tx_swr_ok = true;
    }
    if (safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_COMP_HW_VERSION),
                 &out_probe->swr2_hw_version, nullptr) == TB376FC_MIC_OK &&
        out_probe->swr2_hw_version != 0u && out_probe->swr2_hw_version != 0xffffffffu) {
        out_probe->swr2_ok = true;
        (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_COMP_MASTER_ID), &out_probe->swr2_master_id, nullptr);
        (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_ENUMERATOR_CFG), &out_probe->swr2_enum_cfg, nullptr);
        (void)scanSwr2ForWcdTxSlave(ops, nullptr, &out_probe->wcd_tx_slave_found,
                                    &out_probe->wcd_tx_dev_num, &out_probe->wcd_tx_dev_id48);
    }
    if (safeRd32(ops, vaMacroPa(TB376FC_MIC_VA_TOP_CFG0),
                 &out_probe->va_top_cfg0, nullptr) == TB376FC_MIC_OK) {
        out_probe->va_macro_ok = true;
    }
    if (safeRd32(ops, txMacroPa(TB376FC_MIC_TX_TOP_CFG0),
                 &out_probe->tx_top_cfg0, nullptr) == TB376FC_MIC_OK) {
        out_probe->tx_macro_ok = true;
    }
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_swr2_write_reg(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicCodecState *st,
    uint8_t dev_num,
    uint16_t reg_addr,
    uint8_t val) {
    if (!ops || !ops->write32 || dev_num == 0u || dev_num > TB376FC_MIC_SWR2_MAX_SLAVES) {
        return TB376FC_MIC_ERR_ARG;
    }
    const uint8_t cmdId = allocSwrCmdId(st);
    const uint32_t word = (static_cast<uint32_t>(val) << 24) |
                          (static_cast<uint32_t>(dev_num & 0x0fu) << 20) |
                          (static_cast<uint32_t>(cmdId & 0x0fu) << 16) |
                          static_cast<uint32_t>(reg_addr);
    const int rc = safeWr32(ops, swr2FifoPa(TB376FC_MIC_SWRM_CMD_FIFO_WR_BASE), word, true, st);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 150u);
    if (st) st->swr_writes += 1u;
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_swr2_read_reg(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicCodecState *st,
    uint8_t dev_num,
    uint16_t reg_addr,
    uint8_t *out_val) {
    if (!ops || !ops->read32 || !ops->write32 || !out_val ||
        dev_num == 0u || dev_num > TB376FC_MIC_SWR2_MAX_SLAVES) {
        return TB376FC_MIC_ERR_ARG;
    }
    const uint8_t cmdId = allocSwrCmdId(st);
    const uint32_t req = (UINT32_C(1) << 24) |
                         (static_cast<uint32_t>(dev_num & 0x0fu) << 20) |
                         (static_cast<uint32_t>(cmdId & 0x0fu) << 16) |
                         static_cast<uint32_t>(reg_addr);
    int rc = safeWr32(ops, swr2FifoPa(TB376FC_MIC_SWRM_CMD_FIFO_RD_BASE), req, true, st);
    if (rc != TB376FC_MIC_OK) return rc;
    /* Exact swrm_cmd_fifo_rd_cmd (0x6350): wait 250 us before popping CMD_FIFO_DATA to avoid RD underflow! */
    safeDelayUs(ops, 250u);
    for (uint32_t attempt = 0u; attempt < 32u; ++attempt) {
        uint32_t rsp = 0u;
        rc = safeRd32(ops, swr2FifoPa(TB376FC_MIC_SWRM_CMD_FIFO_DATA_BASE), &rsp, st);
        if (rc != TB376FC_MIC_OK) return rc;
        if (((rsp >> 8) & 0x0fu) == static_cast<uint32_t>(cmdId)) {
            *out_val = static_cast<uint8_t>(rsp & 0xffu);
            if (st) st->swr_reads += 1u;
            return TB376FC_MIC_OK;
        }
        safeDelayUs(ops, 250u);
    }
    return TB376FC_MIC_ERR_TIMEOUT;
}

extern "C" int tb376fc_mic_codec_setup(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicRoute route,
    bool allow_writes,
    Tb376fcMicCodecState *out_state) {
    if (!ops || !ops->read32 || !out_state) return TB376FC_MIC_ERR_ARG;
    zeroMem(out_state, sizeof(*out_state));
    out_state->route = route;
    out_state->next_cmd_id = 1u;
    if (!allow_writes) return TB376FC_MIC_ERR_READONLY;
    if (!ops->write32) return TB376FC_MIC_ERR_ARG;

    int rc = configureTxSwrPinctrl(ops, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = applyVaFsGenEarly(ops, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = pulseWcd939xReset(ops, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;

    uint32_t hwVer = 0u;
    rc = safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_COMP_HW_VERSION), &hwVer, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    out_state->swr_hw_version = hwVer;
    if (hwVer == 0u || hwVer == 0xffffffffu) {
        (void)applyMacroDecimators(ops, route, allow_writes, out_state);
        out_state->macros_enabled = true;
        return TB376FC_MIC_ERR_NOT_FOUND;
    }

    /* Exact swr_ctrl_dlkm.ko swrm_runtime_resume (0x5e70..0x5ea8) + swrm_master_init (0x55ac):
     *   Pre-init: 0x0008=1 (twice, SWRM_COMP_SW_RESET), 0x1044=1 (SWRM_MCP_BUS_CTRL = BUS_CLK_START)
     *   Init:     0x101c=0x002f0008, 0x0500=1, 0x1048|=0x3e0000, 0x0314=3, 0x0018=1 (ee_val),
     *             0x0004=2, 0x5008=0xffffffff, 0x5004=0x001dfdfd, 0x0004=3 (COMP_EN!), 0x5060=1 */
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_COMP_SW_RESET), 0x01u, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 100u);
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_COMP_SW_RESET), 0x01u, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 100u);
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_MCP_BUS_CTRL), 0x01u, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 100u);

    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_MCP_CFG_ADDR), 0x002f0008u, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_MCP_FRAME_CTRL_B0), 0x01u, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    uint32_t slvStat = 0u;
    (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_MCP_SLV_STATUS), &slvStat, out_state);
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_MCP_SLV_STATUS), slvStat | 0x003e0000u, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_ENUMERATOR_CFG), 0x03u, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_COMP_MASTER_ID), TB376FC_MIC_SWR2_EE_VAL, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_COMP_CFG_ADDR), 0x02u, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2FifoPa(TB376FC_MIC_SWRM_INT_CLEAR_BASE), 0xffffffffu, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2FifoPa(TB376FC_MIC_SWRM_INT_MASK_BASE), 0x001dfdfdu, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_COMP_CFG_ADDR), 0x03u, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = safeWr32(ops, swr2FifoPa(TB376FC_MIC_SWRM_BUS_CTRL_BASE), 0x01u, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 100u);

    uint32_t busSt = 0u;
    for (uint32_t w = 0u; w < 100u; ++w) {
        (void)safeRd32(ops, swr2FifoPa(TB376FC_MIC_SWRM_BUS_STAT_BASE), &busSt, out_state);
        if ((busSt & 0x01u) != 0u) break;
        safeDelayUs(ops, 500u);
    }
    out_state->swr_bus_status = busSt;
    (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_COMP_CFG_ADDR), &out_state->swr_comp_cfg, out_state);
    (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_MCP_BUS_CTRL), &out_state->swr_mcp_bus_ctrl, out_state);
    (void)safeRd32(ops, swr2FifoPa(TB376FC_MIC_SWRM_INT_STAT_BASE), &out_state->swr_int_status, out_state);

    uint32_t enumCfg = 0u;
    (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_ENUMERATOR_CFG), &enumCfg, out_state);
    rc = safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_ENUMERATOR_CFG), enumCfg | 0x80000000u, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 5000u);

    bool found = false;
    uint8_t devNum = 0u;
    uint64_t devId48 = 0ull;
    for (uint32_t retry = 0u; retry < 30u && !found; ++retry) {
        rc = scanSwr2ForWcdTxSlave(ops, out_state, &found, &devNum, &devId48);
        if (rc != TB376FC_MIC_OK) return rc;
        if (!found) safeDelayUs(ops, 2000u);
    }
    /* If WCD939x missed initial ping or hit BUS_CLASH (0x8)/AUTO_ENUM_FAILED (0x800), run exact
     * swr_mstr_interrupt (0x4dc0) bus reset recovery (0x0500=0 -> wait 0x0504==0 -> 0x0500=1)
     * and re-pulse GPIO 150 while swr2 bus clock is actively running! */
    if (!found) {
        uint32_t postIst = 0u;
        (void)safeRd32(ops, swr2FifoPa(TB376FC_MIC_SWRM_INT_STAT_BASE), &postIst, out_state);
        if ((postIst & 0x0808u) != 0u) {
            (void)safeWr32(ops, swr2FifoPa(TB376FC_MIC_SWRM_INT_CLEAR_BASE), 0xffffffffu, allow_writes, out_state);
            (void)safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_MCP_FRAME_CTRL_B0), 0x00u, allow_writes, out_state);
            for (uint32_t w = 0u; w < 25u; ++w) {
                uint32_t fstat = 0u;
                (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_MCP_FRAME_STAT_B0), &fstat, out_state);
                if (fstat == 0u) break;
                safeDelayUs(ops, 200u);
            }
            (void)safeWr32(ops, swr2Pa(TB376FC_MIC_SWRM_MCP_FRAME_CTRL_B0), 0x01u, allow_writes, out_state);
            safeDelayUs(ops, 1000u);
        }
        (void)pulseWcd939xReset(ops, allow_writes, out_state);
        for (uint32_t retry = 0u; retry < 30u && !found; ++retry) {
            rc = scanSwr2ForWcdTxSlave(ops, out_state, &found, &devNum, &devId48);
            if (rc != TB376FC_MIC_OK) return rc;
            if (!found) safeDelayUs(ops, 2000u);
        }
    }
    (void)safeRd32(ops, swr2FifoPa(TB376FC_MIC_SWRM_INT_STAT_BASE), &out_state->swr_int_status, out_state);
    (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_MCP_SLV_STAT_RD), &out_state->swr_slv_status_1090, out_state);
    (void)safeRd32(ops, swr2Pa(TB376FC_MIC_SWRM_ENUMERATOR_CFG), &out_state->swr_enum_cfg_val, out_state);
    (void)safeRd32(ops, lpiGpioPa(TB376FC_MIC_LPI_PIN_TX_SWR_CLK, 0u), &out_state->lpi_clk_cfg, out_state);
    (void)safeRd32(ops, tlmmGpioPa(TB376FC_MIC_GPIO_WCD_RESET, TB376FC_MIC_TLMM_GPIO_CFG_OFF), &out_state->tlmm_150_cfg, out_state);
    (void)safeRd32(ops, tlmmGpioPa(TB376FC_MIC_GPIO_WCD_RESET, TB376FC_MIC_TLMM_GPIO_IN_OUT_OFF), &out_state->tlmm_rst_io, out_state);

    if (!found || devNum == 0u) {
        /* Enable TX/VA macro decimators even when WCD slave absent so CODEC_DMA_SOURCE keeps clocks */
        (void)applyMacroDecimators(ops, route, allow_writes, out_state);
        out_state->macros_enabled = true;
        return TB376FC_MIC_ERR_NOT_FOUND;
    }
    out_state->swr_enumerated = true;
    out_state->wcd_dev_num = devNum;

    uint8_t chipId0 = 0u;
    rc = tb376fc_mic_swr2_read_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_CHIP_ID0, &chipId0);
    if (rc != TB376FC_MIC_OK) return rc;
    if (chipId0 == 0u || chipId0 == 0xffu) return TB376FC_MIC_ERR_CODEC_ID;
    out_state->wcd_chip_id0 = chipId0;

    /* 1. Exact wcd939x_init_reg (0x7d50..0x7f38): analog bias precharge + static init bits */
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_BIAS, 0x80u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_BIAS, 0xc0u);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 10000u);
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_BIAS, 0x80u);
    if (rc != TB376FC_MIC_OK) return rc;

    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_INIT_3140, 0x3fu, 0x15u, 0xa0u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_INIT_3141, 0x3fu, 0x15u, 0xa0u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_DIG_INIT_345B, 0x02u, 0x02u, 0x04u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_MICB1_CTL, 0xe0u, 0xe0u, 0x00u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_MICB2_CTL, 0xe0u, 0xe0u, 0x00u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_MICB3_CTL, 0xe0u, 0xe0u, 0x00u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_MICB4_CTL, 0xe0u, 0xe0u, 0x00u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_INIT_308F, 0x01u, 0x00u, 0x01u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_INIT_31DF, 0x1fu, 0x08u, 0x00u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_INIT_31E1, 0x0fu, 0x04u, 0x00u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_INIT_30CE, 0x12u, 0x12u, 0x00u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_DIG_INIT_3581, 0x05u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_INIT_3059, 0x80u, 0x80u, 0x00u);
    if (rc != TB376FC_MIC_OK) return rc;

    /* 2. Exact wcd939x_set_micbias_data (wcd939x_dlkm.ko 0x33a8..0x3408) + wcd939x_enable_micbias (0xcb0):
     *    ANA_MICB1 = 0x3022 (AMIC1), ANA_MICB2 = 0x3023 (AMIC2), ANA_MICB2_RAMP = 0x3024 (DO NOT WRITE!),
     *    ANA_MICB3 = 0x3025 (AMIC3 — note 0x3024 is ANA_MICB2_RAMP, leaving AMIC3 unpowered if misused). */
    static constexpr uint16_t kWcd939xAnaMicb3 = UINT16_C(0x3025);
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_MICB1,
                                        TB376FC_MIC_WCD939X_MICB_2800_ON);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_MICB2,
                                        TB376FC_MIC_WCD939X_MICB_2800_ON);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, kWcd939xAnaMicb3,
                                        TB376FC_MIC_WCD939X_MICB_2800_ON);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 2000u);
    out_state->micbias_on = true;

    const uint8_t muxVal = static_cast<uint8_t>(
        TB376FC_MIC_WCD939X_TX_CH1_AMIC1 | (TB376FC_MIC_WCD939X_TX_CH2_AMIC3 << 3));
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_TX_CH12_MUX_SEL, muxVal);
    if (rc != TB376FC_MIC_OK) return rc;

    /* 3. Exact wcd939x_codec_enable_adc (0x44d0: 0x3405=0x00 for 9.6MHz!) + wcd939x_enable_req (0x4848..0x4b88):
     *    0x3408|=0x18, 0x3457=(&~3)|2, 0x300e=0x26 (+9dB), 0x300f=0x66 (HPF1/2_INIT + +9dB),
     *    0x3410=0x33 (ADC1_NORMAL + ADC2_NORMAL ON!), 0x3409|=0xf0 (ADC dig clks). */
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_TX_ANA_MODE_01, 0x00u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_CLK_CTL, 0x18u, 0x18u, 0x00u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_DIG_SWR_TX_CLK, 0x03u, 0x02u, 0x00u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_TX_CH1,
                                        TB376FC_MIC_WCD939X_ANA_TX_CH1_VAL);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_TX_CH2,
                                        TB376FC_MIC_WCD939X_ANA_TX_CH2_HOLD);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_DIG_TX_REQ_12, 0x33u);
    if (rc != TB376FC_MIC_OK) return rc;
    rc = swr2UpdateBits(ops, out_state, devNum, TB376FC_MIC_WCD939X_DIG_CLK_CTL, 0xf0u, 0xf0u, 0x00u);
    if (rc != TB376FC_MIC_OK) return rc;
    safeDelayUs(ops, 1000u);
    out_state->adcs_enabled = true;

    /* 4. Connect Slave DP1 (0x0100, lane 1) -> Master Port 3 (0x1300, lane 1) + 50x16 bank switch (0x0f) */
    rc = enableSwr2Tx2DataPort(ops, out_state, devNum, allow_writes);
    if (rc != TB376FC_MIC_OK) return rc;

    /* 5. Exact lpass_cdc_tx_macro_enable_dec + tx_hpf_corner_freq_callback (0x1734 -> 0xfd4..0x1090):
     *    a) Enable TX/VA macro decimators with TX_PATH_CFG1=0x02 (HPF reset/init hold).
     *    b) Sleep 75 ms (tx_hpf_work delay 0x4b ms) for WCD939x MICBIAS/analog front-end charge-up.
     *    c) Clear WCD939x AMIC HPF1/2_INIT (0x300f: 0x66 -> 0x06) FIRST!
     *    d) Re-pulse TX_PATH_CFG1=0x02 -> sleep 20 ms -> TX_PATH_CFG1=0x01 so hardware DC blocker locks to 0! */
    rc = applyMacroDecimators(ops, route, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;
    out_state->macros_enabled = true;

    safeDelayUs(ops, 75000u);
    rc = tb376fc_mic_swr2_write_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_TX_CH2,
                                        TB376FC_MIC_WCD939X_ANA_TX_CH2_RUN);
    if (rc != TB376FC_MIC_OK) return rc;

    rc = releaseMacroHpfAfterWcdClear(ops, route, allow_writes, out_state);
    if (rc != TB376FC_MIC_OK) return rc;

    (void)tb376fc_mic_swr2_read_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_DIG_TX_REQ_12, &out_state->wcd_r10_rb);
    (void)tb376fc_mic_swr2_read_reg(ops, out_state, devNum, TB376FC_MIC_WCD939X_ANA_MICB1, &out_state->wcd_micb1_rb);
    (void)tb376fc_mic_swr2_read_reg(ops, out_state, devNum, kWcd939xAnaMicb3, &out_state->wcd_micb3_rb);

    out_state->initialized = true;
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_codec_teardown(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicCodecState *st) {
    if (!ops || !st) return TB376FC_MIC_ERR_ARG;
    if (!st->initialized) return TB376FC_MIC_OK;
    if (!ops->write32) return TB376FC_MIC_ERR_READONLY;

    const bool useVa = (st->route == TB376FC_MIC_ROUTE_VA_TX0_STEREO ||
                        st->route == TB376FC_MIC_ROUTE_VA_TX0_MONO);
    if (useVa) {
        (void)safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_TX_PATH_CTL_BASE + 1u * 0x80u), TB376FC_MIC_TX_DEC_CTL_MUTE, true, st);
        (void)safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_TX_PATH_CTL_BASE + 2u * 0x80u), TB376FC_MIC_TX_DEC_CTL_MUTE, true, st);
        (void)safeWr32(ops, vaMacroPa(TB376FC_MIC_VA_TX_PATH_CTL_BASE + 3u * 0x80u), TB376FC_MIC_TX_DEC_CTL_MUTE, true, st);
    } else {
        (void)safeWr32(ops, txMacroPa(TB376FC_MIC_TX_PATH_CTL_BASE + 2u * 0x80u), TB376FC_MIC_TX_DEC_CTL_MUTE, true, st);
        (void)safeWr32(ops, txMacroPa(TB376FC_MIC_TX_PATH_CTL_BASE + 3u * 0x80u), TB376FC_MIC_TX_DEC_CTL_MUTE, true, st);
    }
    const uint32_t dpPortOff = TB376FC_MIC_SWRM_DP_PORT_CTRL_BASE +
                               (TB376FC_MIC_SWR2_TX2_MASTER_PORT << 8);
    (void)safeWr32(ops, swr2Pa(dpPortOff), 0x00u, true, st);
    if (st->swr_enumerated && st->wcd_dev_num != 0u) {
        (void)tb376fc_mic_swr2_write_reg(ops, st, st->wcd_dev_num, TB376FC_MIC_WCD939X_DIG_TX_REQ_12, 0x00u);
        (void)tb376fc_mic_swr2_write_reg(ops, st, st->wcd_dev_num, TB376FC_MIC_WCD939X_ANA_TX_CH2, 0x00u);
        (void)tb376fc_mic_swr2_write_reg(ops, st, st->wcd_dev_num, TB376FC_MIC_WCD939X_ANA_MICB1, TB376FC_MIC_WCD939X_MICB_2800MV);
        (void)tb376fc_mic_swr2_write_reg(ops, st, st->wcd_dev_num, TB376FC_MIC_WCD939X_ANA_MICB2, TB376FC_MIC_WCD939X_MICB_2800MV);
        (void)tb376fc_mic_swr2_write_reg(ops, st, st->wcd_dev_num, UINT16_C(0x3025), TB376FC_MIC_WCD939X_MICB_2800MV);
    }
    st->micbias_on = false;
    st->adcs_enabled = false;
    st->macros_enabled = false;
    st->initialized = false;
    return TB376FC_MIC_OK;
}
