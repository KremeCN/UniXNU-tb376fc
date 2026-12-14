// SPDX-License-Identifier: BSD-2-Clause-Patent
// LPI_TLMM quin_tdm + Quad AW88461 (0x2308) Open-Drain GPIO 12/13 I2C & ACF
#include "Tb376fcAudioInternal.h"

namespace {

using namespace tb376fc_audio_detail;

static inline uint64_t tlmmPa(uint32_t gpio) {
    return TB376FC_AUDIO_TLMM_GPIO_BASE +
           static_cast<uint64_t>(gpio) * TB376FC_AUDIO_TLMM_GPIO_STRIDE;
}

static inline uint64_t lpiPa(uint32_t pin) {
    return TB376FC_AUDIO_LPI_TLMM_BASE +
           static_cast<uint64_t>(pin) * TB376FC_AUDIO_LPI_TLMM_STRIDE;
}

static inline int hwRd32(const Tb376fcAudioHwOps *ops, uint64_t pa, uint32_t *out) {
    if (!ops || !ops->read32 || !out) return TB376FC_AUDIO_ERR_ARG;
    if (tb376fc_audio_is_forbidden_pa(pa, 4ull)) return TB376FC_AUDIO_ERR_FORBIDDEN_PA;
    return (ops->read32(ops->ctx, pa, out) == 0) ? TB376FC_AUDIO_OK : TB376FC_AUDIO_ERR_MMIO;
}

static inline int hwWr32(const Tb376fcAudioHwOps *ops, uint64_t pa, uint32_t val) {
    if (!ops || !ops->write32) return TB376FC_AUDIO_ERR_READONLY;
    if (tb376fc_audio_is_forbidden_pa(pa, 4ull)) return TB376FC_AUDIO_ERR_FORBIDDEN_PA;
    return (ops->write32(ops->ctx, pa, val) == 0) ? TB376FC_AUDIO_OK : TB376FC_AUDIO_ERR_MMIO;
}

static inline void hwDsb(const Tb376fcAudioHwOps *ops) {
    if (ops && ops->dsb) ops->dsb(ops->ctx);
}

static inline void hwUdelay(const Tb376fcAudioHwOps *ops, uint32_t us) {
    if (ops && ops->udelay) ops->udelay(ops->ctx, us);
}

static bool probeSe5Ready(const Tb376fcAudioHwOps *ops) {
    uint32_t ifDis = 0u, fwRev = 0u, dmaEn = 0u;
    if (hwRd32(ops, TB376FC_AUDIO_I2C_SE5_BASE + 0x064u, &ifDis) != TB376FC_AUDIO_OK ||
        hwRd32(ops, TB376FC_AUDIO_I2C_SE5_BASE + 0x068u, &fwRev) != TB376FC_AUDIO_OK ||
        hwRd32(ops, TB376FC_AUDIO_I2C_SE5_BASE + 0x258u, &dmaEn) != TB376FC_AUDIO_OK) {
        return false;
    }
    return (((fwRev >> 8) & 0xffu) == 3u) && ((ifDis & 1u) == 0u) && ((dmaEn & 1u) == 0u);
}

// Silicon-proven Batch 4/5 Open-Drain I2C on TLMM GPIO 12 (SDA) & GPIO 13 (SCL)
struct OdI2cBus {
    const Tb376fcAudioHwOps *ops;
    uint32_t g12Pre, g13Pre;
    uint32_t sdaIn, sclIn, sdaOut, sclOut;
    bool active;
};

static inline void odSdaLo(const OdI2cBus *b) {
    (void)hwWr32(b->ops, tlmmPa(TB376FC_AUDIO_GPIO_SE5_SDA), b->sdaOut);
    hwDsb(b->ops);
}
static inline void odSdaHi(const OdI2cBus *b) {
    (void)hwWr32(b->ops, tlmmPa(TB376FC_AUDIO_GPIO_SE5_SDA), b->sdaIn);
    hwDsb(b->ops);
}
static inline bool odSdaRd(const OdI2cBus *b) {
    uint32_t v = 0u;
    (void)hwRd32(b->ops, tlmmPa(TB376FC_AUDIO_GPIO_SE5_SDA) + 4u, &v);
    return (v & 1u) != 0u;
}
static inline void odSclLo(const OdI2cBus *b) {
    (void)hwWr32(b->ops, tlmmPa(TB376FC_AUDIO_GPIO_SE5_SCL), b->sclOut);
    hwDsb(b->ops);
}
static inline bool odSclHi(const OdI2cBus *b) {
    (void)hwWr32(b->ops, tlmmPa(TB376FC_AUDIO_GPIO_SE5_SCL), b->sclIn);
    hwDsb(b->ops);
    for (uint32_t k = 0u; k < 400u; ++k) {
        uint32_t v = 0u;
        if (hwRd32(b->ops, tlmmPa(TB376FC_AUDIO_GPIO_SE5_SCL) + 4u, &v) == TB376FC_AUDIO_OK &&
            (v & 1u) != 0u) {
            return true;
        }
        hwUdelay(b->ops, 2u);
    }
    return false;
}

static int odBegin(const Tb376fcAudioHwOps *ops, OdI2cBus *b) {
    zeroMem(b, sizeof(*b));
    b->ops = ops;
    if (ops->i2c_read16 || ops->i2c_write16) return TB376FC_AUDIO_OK;
    int rc = hwRd32(ops, tlmmPa(TB376FC_AUDIO_GPIO_SE5_SDA), &b->g12Pre);
    if (rc != TB376FC_AUDIO_OK) return rc;
    rc = hwRd32(ops, tlmmPa(TB376FC_AUDIO_GPIO_SE5_SCL), &b->g13Pre);
    if (rc != TB376FC_AUDIO_OK) return rc;
    b->sdaIn = (b->g12Pre & ~((0xfu << 2) | (1u << 9) | 0x3u)) | 0x3u;
    b->sclIn = (b->g13Pre & ~((0xfu << 2) | (1u << 9) | 0x3u)) | 0x3u;
    b->sdaOut = b->sdaIn | (1u << 9);
    b->sclOut = b->sclIn | (1u << 9);
    b->active = true;
    /* Pre-latch output data = 0 once so open-drain LOW only toggles GPIO_CFG OE bit. */
    (void)hwWr32(ops, tlmmPa(TB376FC_AUDIO_GPIO_SE5_SDA) + 4u, 0u);
    (void)hwWr32(ops, tlmmPa(TB376FC_AUDIO_GPIO_SE5_SCL) + 4u, 0u);
    odSdaHi(b);
    (void)odSclHi(b);
    hwUdelay(ops, 8u);
    return TB376FC_AUDIO_OK;
}

static void odEnd(OdI2cBus *b) {
    if (b && b->active) {
        (void)hwWr32(b->ops, tlmmPa(TB376FC_AUDIO_GPIO_SE5_SDA), b->g12Pre);
        (void)hwWr32(b->ops, tlmmPa(TB376FC_AUDIO_GPIO_SE5_SCL), b->g13Pre);
        hwDsb(b->ops);
        b->active = false;
    }
}

/* Conservative ~166 kHz open-drain bit-bang timing (2.4x margin inside AW88461 400 kHz Fast-Mode spec). */
static void odStart(const OdI2cBus *b) {
    odSdaHi(b); (void)odSclHi(b); hwUdelay(b->ops, 3u);
    odSdaLo(b); hwUdelay(b->ops, 3u); odSclLo(b); hwUdelay(b->ops, 2u);
}

static void odStop(const OdI2cBus *b) {
    odSdaLo(b); hwUdelay(b->ops, 2u); (void)odSclHi(b);
    hwUdelay(b->ops, 3u); odSdaHi(b); hwUdelay(b->ops, 3u);
}

static bool odWrByte(const OdI2cBus *b, uint8_t v) {
    for (int i = 7; i >= 0; --i) {
        if (((v >> i) & 1u) != 0u) odSdaHi(b); else odSdaLo(b);
        hwUdelay(b->ops, 2u);
        if (!odSclHi(b)) return false;
        hwUdelay(b->ops, 2u);
        odSclLo(b);
        hwUdelay(b->ops, 2u);
    }
    odSdaHi(b); hwUdelay(b->ops, 2u);
    if (!odSclHi(b)) return false;
    hwUdelay(b->ops, 2u);
    const bool ack = !odSdaRd(b);
    hwUdelay(b->ops, 1u);
    odSclLo(b); hwUdelay(b->ops, 2u);
    return ack;
}

static uint8_t odRdByte(const OdI2cBus *b, bool sendAck) {
    uint8_t v = 0u;
    odSdaHi(b);
    for (int i = 7; i >= 0; --i) {
        hwUdelay(b->ops, 2u); (void)odSclHi(b); hwUdelay(b->ops, 2u);
        if (odSdaRd(b)) v = static_cast<uint8_t>(v | (1u << i));
        hwUdelay(b->ops, 1u); odSclLo(b); hwUdelay(b->ops, 2u);
    }
    if (sendAck) odSdaLo(b); else odSdaHi(b);
    hwUdelay(b->ops, 2u); (void)odSclHi(b); hwUdelay(b->ops, 2u);
    odSclLo(b); odSdaHi(b); hwUdelay(b->ops, 2u);
    return v;
}

static int awRd16Bus(const OdI2cBus *b, uint8_t addr7, uint8_t reg, uint16_t *outVal) {
    if (!b || !b->ops || !outVal) return TB376FC_AUDIO_ERR_ARG;
    *outVal = 0u;
    if (b->ops->i2c_read16) {
        return (b->ops->i2c_read16(b->ops->ctx, addr7, reg, outVal) == 0)
            ? TB376FC_AUDIO_OK : TB376FC_AUDIO_ERR_I2C_NACK;
    }
    odStart(b);
    if (!odWrByte(b, static_cast<uint8_t>(addr7 << 1)) || !odWrByte(b, reg)) {
        odStop(b);
        return TB376FC_AUDIO_ERR_I2C_NACK;
    }
    odStart(b);
    if (!odWrByte(b, static_cast<uint8_t>((addr7 << 1) | 1u))) {
        odStop(b);
        return TB376FC_AUDIO_ERR_I2C_NACK;
    }
    const uint8_t hi = odRdByte(b, true);
    const uint8_t lo = odRdByte(b, false);
    odStop(b);
    *outVal = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
    return TB376FC_AUDIO_OK;
}

static int awWr16Bus(const OdI2cBus *b, uint8_t addr7, uint8_t reg, uint16_t val) {
    if (!b || !b->ops) return TB376FC_AUDIO_ERR_ARG;
    if (!b->ops->write32 && !b->ops->i2c_write16) return TB376FC_AUDIO_ERR_READONLY;
    if (b->ops->i2c_write16) {
        return (b->ops->i2c_write16(b->ops->ctx, addr7, reg, val) == 0)
            ? TB376FC_AUDIO_OK : TB376FC_AUDIO_ERR_I2C_NACK;
    }
    odStart(b);
    const bool ok = odWrByte(b, static_cast<uint8_t>(addr7 << 1)) &&
                    odWrByte(b, reg) &&
                    odWrByte(b, static_cast<uint8_t>((val >> 8) & 0xffu)) &&
                    odWrByte(b, static_cast<uint8_t>(val & 0xffu));
    odStop(b);
    return ok ? TB376FC_AUDIO_OK : TB376FC_AUDIO_ERR_I2C_NACK;
}

static int awUpd16Bus(const OdI2cBus *b, uint8_t addr7, uint8_t reg, uint16_t clrMask, uint16_t setBits) {
    uint16_t cur = 0u;
    const int rc = awRd16Bus(b, addr7, reg, &cur);
    if (rc != TB376FC_AUDIO_OK) return rc;
    const uint16_t next = static_cast<uint16_t>((cur & static_cast<uint16_t>(~clrMask)) | (setBits & clrMask));
    return awWr16Bus(b, addr7, reg, next);
}

static int driveTlmmResetGpio(const Tb376fcAudioHwOps *ops, uint32_t gpio, bool high, bool *outEgpioSeen) {
    const uint64_t pa = tlmmPa(gpio);
    uint32_t pre = 0u;
    int rc = hwRd32(ops, pa, &pre);
    if (rc != TB376FC_AUDIO_OK) return rc;
    uint32_t outCfg = (pre & 0x3000u) | (1u << 9) | 1u;
    if ((pre & (1u << 11)) != 0u) {
        outCfg |= (1u << 12); // EGPIO_ENABLE mandatory on gpio175 (ch2 R-up 0x35)!
        if (outEgpioSeen) *outEgpioSeen = true;
    }
    rc = hwWr32(ops, pa + 4u, high ? 2u : 0u);
    if (rc != TB376FC_AUDIO_OK) return rc;
    rc = hwWr32(ops, pa, outCfg);
    hwDsb(ops);
    return rc;
}

}  // namespace

extern "C" const Tb376fcAudioAwChannelSpec *tb376fc_audio_aw_channel_spec(uint32_t ch_idx) {
    if (ch_idx >= TB376FC_AUDIO_AW_CHANNELS) return nullptr;
    return &kAwSpecs[ch_idx];
}

extern "C" uint8_t tb376fc_audio_aw_crc8(const uint8_t *data, size_t len) {
    if (!data || len == 0u) return 0u;
    uint8_t crc = 0u;
    for (size_t i = 0u; i < len; ++i) {
        const uint8_t b = data[i];
        for (uint32_t bit = 0u; bit < 8u; ++bit) {
            const uint8_t lsb = static_cast<uint8_t>(((b >> bit) ^ crc) & 1u);
            crc = static_cast<uint8_t>(crc >> 1);
            if (lsb != 0u) crc = static_cast<uint8_t>(crc ^ 0x8cu);
        }
    }
    return crc;
}

extern "C" uint16_t tb376fc_audio_aw_pct_to_vol_raw(uint32_t pct, uint16_t init_vol_raw) {
    const uint16_t minAtt = (init_vol_raw <= TB376FC_AUDIO_AW_VOL_MUTE_RAW)
        ? init_vol_raw : TB376FC_AUDIO_AW_VOL_0DB_INIT;
    if (pct == 0u) return TB376FC_AUDIO_AW_VOL_MUTE_RAW;
    if (pct >= 100u) return minAtt;
    const uint32_t span = static_cast<uint32_t>(TB376FC_AUDIO_AW_VOL_MUTE_RAW - minAtt);
    const uint32_t raw = static_cast<uint32_t>(minAtt) + (((100u - pct) * span + 50u) / 100u);
    return (raw > TB376FC_AUDIO_AW_VOL_MUTE_RAW)
        ? TB376FC_AUDIO_AW_VOL_MUTE_RAW : static_cast<uint16_t>(raw);
}

extern "C" uint32_t tb376fc_audio_aw_vol_raw_to_pct(uint16_t raw_atten, uint16_t init_vol_raw) {
    const uint16_t minAtt = (init_vol_raw <= TB376FC_AUDIO_AW_VOL_MUTE_RAW)
        ? init_vol_raw : TB376FC_AUDIO_AW_VOL_0DB_INIT;
    if (raw_atten >= TB376FC_AUDIO_AW_VOL_MUTE_RAW) return 0u;
    if (raw_atten <= minAtt) return 100u;
    const uint32_t span = static_cast<uint32_t>(TB376FC_AUDIO_AW_VOL_MUTE_RAW - minAtt);
    if (span == 0u) return 100u;
    const uint32_t dist = static_cast<uint32_t>(TB376FC_AUDIO_AW_VOL_MUTE_RAW - raw_atten);
    const uint32_t pct = (dist * 100u + (span / 2u)) / span;
    return (pct > 100u) ? 100u : pct;
}

extern "C" int tb376fc_audio_lpi_configure_quin_tdm(const Tb376fcAudioHwOps *ops, bool active) {
    if (!ops || !ops->read32) return TB376FC_AUDIO_ERR_ARG;
    if (!ops->write32) return TB376FC_AUDIO_ERR_READONLY;
    /* Device-tree quin_tdm_pinctrl qcom,tlmm-pins = <0x90 0x93> (Main TLMM GPIOs 144..147).
     * Clear BIT(12) EGPIO_ENABLE when BIT(11) EGPIO_PRESENT is set so APPS TLMM hands pads to LPI_TLMM! */
    if (active) {
        for (uint32_t i = 0u; i < TB376FC_AUDIO_LPI_TDM_PIN_COUNT; ++i) {
            const uint64_t tPa = tlmmPa(TB376FC_AUDIO_TLMM_QUIN_TDM_FIRST + i);
            uint32_t tPre = 0u;
            int rc = hwRd32(ops, tPa, &tPre);
            if (rc != TB376FC_AUDIO_OK) return rc;
            if ((tPre & TB376FC_AUDIO_TLMM_EGPIO_PRESENT) != 0u &&
                (tPre & TB376FC_AUDIO_TLMM_EGPIO_ENABLE) != 0u) {
                rc = hwWr32(ops, tPa, tPre & ~TB376FC_AUDIO_TLMM_EGPIO_ENABLE);
                if (rc != TB376FC_AUDIO_OK) return rc;
            }
        }
        hwDsb(ops);
    }
    /* RMW LPI_GPIO 6..9 CFG_REG preserving upper bits (BIT(10)=0x400 & slew [12:11] from pre=0x401 -> 0x6c8)! */
    const uint32_t lowCfg = active ? TB376FC_AUDIO_LPI_TDM_ACTIVE_CFG : 0x0001u; /* sleep: pull-down */
    const uint32_t outVal = active ? 0x0002u : 0x0000u;
    for (uint32_t i = 0u; i < TB376FC_AUDIO_LPI_TDM_PIN_COUNT; ++i) {
        const uint64_t pa = lpiPa(TB376FC_AUDIO_LPI_TDM_FIRST_PIN + i);
        uint32_t preCfg = 0u;
        int rc = hwRd32(ops, pa + TB376FC_AUDIO_LPI_GPIO_CFG_REG, &preCfg);
        if (rc != TB376FC_AUDIO_OK) return rc;
        rc = hwWr32(ops, pa + TB376FC_AUDIO_LPI_GPIO_VAL_REG, outVal);
        if (rc != TB376FC_AUDIO_OK) return rc;
        const uint32_t nextCfg = (preCfg & ~TB376FC_AUDIO_LPI_CFG_LOW10_MASK) | lowCfg;
        rc = hwWr32(ops, pa + TB376FC_AUDIO_LPI_GPIO_CFG_REG, nextCfg);
        if (rc != TB376FC_AUDIO_OK) return rc;
    }
    hwDsb(ops);
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_lpi_check_quin_tdm_ro(const Tb376fcAudioHwOps *ops, bool *out_active) {
    if (!ops || !ops->read32 || !out_active) return TB376FC_AUDIO_ERR_ARG;
    *out_active = false;
    for (uint32_t i = 0u; i < TB376FC_AUDIO_LPI_TDM_PIN_COUNT; ++i) {
        uint32_t cfg = 0u;
        const int rc = hwRd32(ops, lpiPa(TB376FC_AUDIO_LPI_TDM_FIRST_PIN + i), &cfg);
        if (rc != TB376FC_AUDIO_OK) return rc;
        if (((cfg & TB376FC_AUDIO_LPI_FUNC_MASK) >> TB376FC_AUDIO_LPI_FUNC_SHIFT) != 2u) {
            return TB376FC_AUDIO_OK;
        }
    }
    *out_active = true;
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_aw_parse_acf(
    const void *buf,
    size_t len,
    uint16_t target_chip_id,
    Tb376fcAudioAcfImage *out_acf) {
    if (!buf || !out_acf) return TB376FC_AUDIO_ERR_ARG;
    zeroMem(out_acf, sizeof(*out_acf));
    if (len < 0x50u) return TB376FC_AUDIO_ERR_ACF_FORMAT;

    const uint8_t *raw = static_cast<const uint8_t *>(buf);
    const uint32_t magic = rdLe32(raw + 0x00u);
    const uint32_t ddtSize = rdLe32(raw + 0x34u);
    const uint32_t ddtNum = rdLe32(raw + 0x38u);
    const uint32_t ddtOff = rdLe32(raw + 0x3cu);
    const uint32_t binVer = rdLe32(raw + 0x40u);

    if (magic != TB376FC_AUDIO_ACF_MAGIC || (binVer != 0x01000000u && binVer != 1u) ||
        ddtNum == 0u || ddtNum > 32u || ddtOff < 0x50u || ddtOff > len ||
        ddtSize > (len - ddtOff) || static_cast<uint64_t>(ddtNum) * 0x60ull > ddtSize) {
        return TB376FC_AUDIO_ERR_ACF_FORMAT;
    }

    out_acf->magic = magic;
    out_acf->ddt_entries = ddtNum;
    copyStrBounded(out_acf->project, sizeof(out_acf->project), raw + 0x04u, 24u);
    copyStrBounded(out_acf->vendor, sizeof(out_acf->vendor), raw + 0x1cu, 16u);

    for (uint32_t i = 0u; i < ddtNum; ++i) {
        const uint8_t *e = raw + static_cast<size_t>(ddtOff) + static_cast<size_t>(i) * 0x60u;
        const uint16_t devIdx = rdLe16(e + 0x14u);
        const uint32_t btype = rdLe32(e + 0x1cu);
        const uint32_t blen = rdLe32(e + 0x20u);
        const uint32_t boff = rdLe32(e + 0x24u);
        const uint8_t expCrc = static_cast<uint8_t>(rdLe32(e + 0x28u) & 0xffu);
        const uint32_t chipId = rdLe32(e + 0x4cu);

        if (boff > len || blen == 0u || blen > (len - boff)) return TB376FC_AUDIO_ERR_ACF_FORMAT;
        const uint8_t *pl = raw + boff;
        if (tb376fc_audio_aw_crc8(pl, blen) != expCrc) return TB376FC_AUDIO_ERR_ACF_CRC;
        if (btype == 10u) { out_acf->monitor_entries += 1u; continue; }
        if (chipId == TB376FC_AUDIO_AW_CHIPID_2418) out_acf->alt_2418_entries += 1u;
        if (btype != 4u || chipId != target_chip_id || devIdx >= TB376FC_AUDIO_AW_CHANNELS) continue;
        if (blen < 0x3cu) return TB376FC_AUDIO_ERR_ACF_FORMAT;

        const uint32_t innerChk = rdLe32(pl + 0x00u);
        const uint32_t innerVer = rdLe32(pl + 0x04u);
        const uint32_t innerLen = rdLe32(pl + 0x10u);
        const uint32_t regBytes = rdLe32(pl + 0x20u);
        const uint32_t datBytes = rdLe32(pl + 0x24u);
        uint32_t sum = 0u;
        for (uint32_t k = 4u; k < blen; ++k) sum += pl[k];
        if (sum != innerChk) return TB376FC_AUDIO_ERR_ACF_CHECKSUM;
        if (innerVer != 0x01000000u || regBytes != 2u || datBytes != 2u ||
            (innerLen & 3u) != 0u || innerLen > (blen - 0x3cu)) {
            return TB376FC_AUDIO_ERR_ACF_FORMAT;
        }
        const uint32_t pairs = innerLen / 4u;
        if (pairs == 0u || pairs > TB376FC_AUDIO_ACF_MAX_REGS) return TB376FC_AUDIO_ERR_ACF_FORMAT;

        Tb376fcAudioAwProfile *ch = &out_acf->ch[devIdx];
        zeroMem(ch, sizeof(*ch));
        ch->valid = true;
        ch->dev_index = devIdx;
        ch->chip_id = static_cast<uint16_t>(chipId);
        ch->ddt_crc8 = expCrc;
        ch->inner_checksum = innerChk;
        ch->reg_count = pairs;
        copyStrBounded(ch->chip_name, sizeof(ch->chip_name), e + 0x04u, 16u);
        copyStrBounded(ch->prof_name, sizeof(ch->prof_name), e + 0x2cu, 32u);

        const uint8_t *rp = pl + 0x3cu;
        for (uint32_t p = 0u; p < pairs; ++p) {
            const uint16_t r = rdLe16(rp + p * 4u);
            const uint16_t v = rdLe16(rp + p * 4u + 2u);
            ch->regs[p].reg = r;
            ch->regs[p].val = v;
            if (r < 0x80u && r != 0x00u && r != 0x01u && r != 0x02u && r != 0x03u &&
                r != 0x20u && r != 0x21u && r != 0x22u && r != 0x23u && r != 0x60u) {
                ch->writable_count += 1u;
            }
            if (r == TB376FC_AUDIO_AW_REG_SYSCTRL) ch->init_sysctrl = v;
            else if (r == TB376FC_AUDIO_AW_REG_SYSCTRL2) {
                ch->init_sysctrl2 = v;
                ch->init_vol_raw = static_cast<uint16_t>(v & TB376FC_AUDIO_AW_VOL_MASK);
            } else if (r == TB376FC_AUDIO_AW_REG_I2SCFG1) ch->i2scfg1 = v;
            else if (r == TB376FC_AUDIO_AW_REG_I2SCFG2) ch->i2scfg2 = v;
            else if (r == TB376FC_AUDIO_AW_REG_I2SCFG3) ch->i2scfg3 = v;
        }
    }

    for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
        if (!out_acf->ch[c].valid) return TB376FC_AUDIO_ERR_ACF_FORMAT;
    }
    out_acf->valid = true;
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_aw_load_acf(
    Tb376fcAudioFwReadFn fw_read,
    void *fw_read_ctx,
    void *scratch_buf,
    size_t scratch_cap,
    Tb376fcAudioAcfImage *out_acf,
    bool *out_used_ufs) {
    if (out_used_ufs) *out_used_ufs = false;
    if (!out_acf) return TB376FC_AUDIO_ERR_ARG;
    if (fw_read && scratch_buf && scratch_cap >= 6020u) {
        size_t got = 0u;
        if (fw_read(fw_read_ctx, "adsp/aw882xx_acf.bin", scratch_buf, scratch_cap, &got) == TB376FC_UFS_FW_OK &&
            got > 0u) {
            if (tb376fc_audio_aw_parse_acf(
                    scratch_buf, got, TB376FC_AUDIO_AW_CHIPID_2308, out_acf) == TB376FC_AUDIO_OK) {
                if (out_used_ufs) *out_used_ufs = true;
                return TB376FC_AUDIO_OK;
            }
        }
    }
    if (tb376fc_audio_acf_bin_len == 0u) {
        return TB376FC_AUDIO_ERR_ACF_FORMAT;
    }
    return tb376fc_audio_aw_parse_acf(
        tb376fc_audio_acf_bin, tb376fc_audio_acf_bin_len,
        TB376FC_AUDIO_AW_CHIPID_2308, out_acf);
}

static int awWriteSysctrlFast(
    const OdI2cBus *bus,
    const Tb376fcAudioAwState *state,
    uint32_t chIdx,
    uint16_t safeBits) {
    const uint8_t addr = kAwSpecs[chIdx].i2c_addr;
    const uint16_t mask = TB376FC_AUDIO_AW_SYSCTRL_SAFE_MUTE;
    const uint16_t bits = static_cast<uint16_t>(safeBits & mask);
    if (state->base_sysctrl[chIdx] != 0u) {
        const uint16_t val = static_cast<uint16_t>((state->base_sysctrl[chIdx] & static_cast<uint16_t>(~mask)) | bits);
        return awWr16Bus(bus, addr, TB376FC_AUDIO_AW_REG_SYSCTRL, val);
    }
    return awUpd16Bus(bus, addr, TB376FC_AUDIO_AW_REG_SYSCTRL, mask, bits);
}

static int awWriteSysctrl2VolFast(
    const OdI2cBus *bus,
    const Tb376fcAudioAwState *state,
    uint32_t chIdx,
    uint16_t rawVol) {
    const uint8_t addr = kAwSpecs[chIdx].i2c_addr;
    const uint16_t mask = TB376FC_AUDIO_AW_VOL_MASK;
    const uint16_t bits = static_cast<uint16_t>(rawVol & mask);
    if (state->base_sysctrl2[chIdx] != 0u) {
        const uint16_t val = static_cast<uint16_t>((state->base_sysctrl2[chIdx] & static_cast<uint16_t>(~mask)) | bits);
        return awWr16Bus(bus, addr, TB376FC_AUDIO_AW_REG_SYSCTRL2, val);
    }
    return awUpd16Bus(bus, addr, TB376FC_AUDIO_AW_REG_SYSCTRL2, mask, bits);
}

extern "C" void tb376fc_audio_aw_set_hw_mute_lock(Tb376fcAudioAwState *state, bool locked) {
    if (!state) return;
    state->hw_mute_locked = locked;
    if (locked) {
        state->muted = true;
    }
}

extern "C" int tb376fc_audio_aw_init_from_acf(
    const Tb376fcAudioHwOps *ops,
    const Tb376fcAudioAcfImage *acf,
    bool pulse_reset,
    Tb376fcAudioAwState *out_state) {
    if (!ops || !ops->read32 || !acf || !acf->valid || !out_state) {
        return TB376FC_AUDIO_ERR_ARG;
    }
    if (!ops->write32 && !ops->i2c_write16) {
        return TB376FC_AUDIO_ERR_READONLY;
    }
    const bool keepHwMuteLock = out_state->hw_mute_locked;
    zeroMem(out_state, sizeof(*out_state));
    out_state->muted = true;
    out_state->hw_mute_locked = keepHwMuteLock;

    bool egpio175 = false;
    if (ops->write32) {
        if (pulse_reset) {
            for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
                const int rc = driveTlmmResetGpio(ops, kAwSpecs[c].reset_gpio, false, &egpio175);
                if (rc != TB376FC_AUDIO_OK) return rc;
            }
            hwUdelay(ops, 5000u);
        }
        for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
            const int rc = driveTlmmResetGpio(ops, kAwSpecs[c].reset_gpio, true, &egpio175);
            if (rc != TB376FC_AUDIO_OK) return rc;
        }
        out_state->egpio_175_enabled = egpio175;
        hwUdelay(ops, 15000u);
    }

    OdI2cBus bus;
    int rc = odBegin(ops, &bus);
    if (rc != TB376FC_AUDIO_OK) return rc;

    for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
        const uint8_t addr = kAwSpecs[c].i2c_addr;
        const Tb376fcAudioAwProfile *prof = &acf->ch[c];
        uint16_t chipId = 0u;
        rc = awRd16Bus(&bus, addr, TB376FC_AUDIO_AW_REG_ID, &chipId);
        if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
        out_state->chip_ids[c] = chipId;
        if (chipId != prof->chip_id) {
            odEnd(&bus);
            return TB376FC_AUDIO_ERR_CHIPID;
        }
        out_state->detected_mask |= static_cast<uint8_t>(1u << c);

        for (uint32_t r = 0u; r < prof->reg_count; ++r) {
            const uint16_t reg = prof->regs[r].reg;
            uint16_t val = prof->regs[r].val;
            if (reg >= 0x80u || reg == 0x00u || reg == 0x01u || reg == 0x02u || reg == 0x03u ||
                reg == 0x20u || reg == 0x21u || reg == 0x22u || reg == 0x23u || reg == 0x60u) {
                continue;
            }
            if (reg == TB376FC_AUDIO_AW_REG_SYSCTRL) {
                out_state->base_sysctrl[c] = val;
                // Mandatory safe-mute (0x8103 = PWDN|AMPPD|HMUTE|ULS_HMUTE); preserves bit 9 & bit 13
                // of factory 0xf250 so init=0xf353 and active unmuted playback writes exact live Android 0x7250!
                val = static_cast<uint16_t>(val | TB376FC_AUDIO_AW_SYSCTRL_SAFE_MUTE);
            } else if (reg == TB376FC_AUDIO_AW_REG_SYSCTRL2) {
                out_state->base_sysctrl2[c] = val;
                val = static_cast<uint16_t>(
                    (val & static_cast<uint16_t>(~TB376FC_AUDIO_AW_VOL_MASK)) |
                    TB376FC_AUDIO_AW_VOL_MUTE_RAW);
            }
            rc = awWr16Bus(&bus, addr, static_cast<uint8_t>(reg), val);
            if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
            out_state->regs_written += 1u;
        }

        uint16_t i2s1 = 0u, i2s2 = 0u, i2s3 = 0u, dummyInt = 0u;
        (void)awRd16Bus(&bus, addr, TB376FC_AUDIO_AW_REG_SYSINT, &dummyInt);
        if (awRd16Bus(&bus, addr, TB376FC_AUDIO_AW_REG_I2SCFG1, &i2s1) == TB376FC_AUDIO_OK &&
            awRd16Bus(&bus, addr, TB376FC_AUDIO_AW_REG_I2SCFG2, &i2s2) == TB376FC_AUDIO_OK &&
            awRd16Bus(&bus, addr, TB376FC_AUDIO_AW_REG_I2SCFG3, &i2s3) == TB376FC_AUDIO_OK &&
            i2s1 == prof->i2scfg1 && i2s2 == prof->i2scfg2 && i2s3 == prof->i2scfg3) {
            out_state->verified_mask |= static_cast<uint8_t>(1u << c);
        }
    }

    odEnd(&bus);
    if (out_state->verified_mask != 0x0fu) {
        return TB376FC_AUDIO_ERR_I2C_PROTO;
    }
    out_state->init_vol_raw = acf->ch[0].init_vol_raw;
    out_state->cur_vol_raw = TB376FC_AUDIO_AW_VOL_MUTE_RAW;
    out_state->volume_pct = 0u;
    out_state->powered_on = false;
    out_state->muted = true;
    out_state->initialized = true;
    tb376fc_audio_aw_mask = out_state->verified_mask;
    return TB376FC_AUDIO_OK;
}

static bool awAllVerifiedSysstMatch(
    const OdI2cBus *bus,
    uint8_t verifiedMask,
    uint16_t reqMask) {
    if (!bus || verifiedMask == 0u) return false;
    bool checkedAny = false;
    for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
        if ((verifiedMask & (1u << c)) == 0u) continue;
        checkedAny = true;
        uint16_t st = 0u;
        if (awRd16Bus(bus, kAwSpecs[c].i2c_addr, TB376FC_AUDIO_AW_REG_SYSST, &st) != TB376FC_AUDIO_OK ||
            (st & reqMask) != reqMask) {
            return false;
        }
    }
    return checkedAny;
}

extern "C" int tb376fc_audio_aw_power_on_step(
    const Tb376fcAudioHwOps *ops,
    Tb376fcAudioAwState *state,
    uint32_t volume_pct,
    uint32_t *io_phase,
    uint32_t *io_poll_tries,
    uint32_t *out_wait_us) {
    if (out_wait_us) *out_wait_us = 0u;
    if (!ops || !state || !io_phase || !io_poll_tries) return TB376FC_AUDIO_ERR_ARG;
    if (!ops->write32 && !ops->i2c_write16) return TB376FC_AUDIO_ERR_READONLY;
    if (!state->initialized || state->verified_mask == 0u) return TB376FC_AUDIO_ERR_NOT_READY;

    /* Silent safety switch (hw-mute=1): strictly 0 unmute I2C writes; keep 0xf353 latched. */
    if (state->hw_mute_locked) {
        state->powered_on = false;
        state->muted = true;
        state->volume_pct = 0u;
        *io_phase = TB376FC_AUDIO_AW_UNMUTE_DONE;
        if (out_wait_us) *out_wait_us = 0u;
        return TB376FC_AUDIO_OK;
    }

    const uint32_t phase = *io_phase;
    if (phase >= TB376FC_AUDIO_AW_UNMUTE_DONE) {
        return TB376FC_AUDIO_OK;
    }

    OdI2cBus bus;
    int rc = odBegin(ops, &bus);
    if (rc != TB376FC_AUDIO_OK) return rc;

    if (phase == TB376FC_AUDIO_AW_UNMUTE_IDLE) {
        /* Phase 1: Keep HMUTE|ULS_HMUTE|AMPPD asserted while clearing PWDN (0xf352, 4 direct writes). */
        const uint16_t bits = static_cast<uint16_t>(
            TB376FC_AUDIO_AW_SYSCTRL_AMPPD | TB376FC_AUDIO_AW_SYSCTRL_MUTE_MASK);
        for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
            if ((state->verified_mask & (1u << c)) == 0u) continue;
            rc = awWriteSysctrlFast(&bus, state, c, bits);
            if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
            state->regs_written += 1u;
            state->powered_on = true;
            state->muted = true;
        }
        state->powered_on = true;
        state->muted = true;
        *io_phase = TB376FC_AUDIO_AW_UNMUTE_PLL_POLL;
        *io_poll_tries = 0u;
        if (out_wait_us) *out_wait_us = 1500u;
    } else if (phase == TB376FC_AUDIO_AW_UNMUTE_PLL_POLL) {
        /* AUD-RAMP-01: Verify PLLS|CLKS across ALL verified amps (0x34..0x37), not just probeCh! */
        const bool locked = awAllVerifiedSysstMatch(
            &bus, state->verified_mask, TB376FC_AUDIO_AW_SYSST_PLL_LOCK_MASK);
        if (!locked && *io_poll_tries < 8u) {
            *io_poll_tries += 1u;
            if (out_wait_us) *out_wait_us = 500u;
        } else {
            /* Phase 2: Clear AMPPD (0xf350) + write SYSCTRL2 volume only if changed (4..8 direct writes). */
            const uint16_t rawVol = tb376fc_audio_aw_pct_to_vol_raw(volume_pct, state->init_vol_raw);
            const bool writeVol = (state->cur_vol_raw != rawVol);
            for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
                if ((state->verified_mask & (1u << c)) == 0u) continue;
                rc = awWriteSysctrlFast(&bus, state, c, TB376FC_AUDIO_AW_SYSCTRL_MUTE_MASK);
                if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
                state->regs_written += 1u;
                if (writeVol) {
                    rc = awWriteSysctrl2VolFast(&bus, state, c, rawVol);
                    if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
                    state->regs_written += 1u;
                }
            }
            if (writeVol) {
                state->cur_vol_raw = rawVol;
            }
            *io_phase = TB376FC_AUDIO_AW_UNMUTE_BOOST_POLL;
            *io_poll_tries = 0u;
            if (out_wait_us) *out_wait_us = 1000u;
        }
    } else if (phase == TB376FC_AUDIO_AW_UNMUTE_BOOST_POLL) {
        /* AUD-RAMP-01: Verify PLLS|CLKS|BSTS across ALL verified amps before clearing HMUTE! */
        const bool active = awAllVerifiedSysstMatch(
            &bus, state->verified_mask, TB376FC_AUDIO_AW_SYSST_ACTIVE_MASK);
        if (!active && *io_poll_tries < 8u) {
            *io_poll_tries += 1u;
            if (out_wait_us) *out_wait_us = 500u;
        } else {
            /* Phase 3: Clear HMUTE|ULS_HMUTE -> exact live 0x7250 (4 direct writes). */
            if (volume_pct > 0u) {
                for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
                    if ((state->verified_mask & (1u << c)) == 0u) continue;
                    rc = awWriteSysctrlFast(&bus, state, c, 0u);
                    if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
                    state->regs_written += 1u;
                }
            }
            state->powered_on = true;
            state->volume_pct = (volume_pct > 100u) ? 100u : volume_pct;
            state->muted = (volume_pct == 0u);
            *io_phase = TB376FC_AUDIO_AW_UNMUTE_DONE;
            if (out_wait_us) *out_wait_us = 0u;
        }
    }

    odEnd(&bus);
    return TB376FC_AUDIO_OK;
}

static uint32_t awNextVerifiedChannel(uint8_t verifiedMask, uint32_t fromCh) {
    for (uint32_t c = fromCh; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
        if ((verifiedMask & (1u << c)) != 0u) {
            return c;
        }
    }
    return TB376FC_AUDIO_AW_CHANNELS;
}

/* Per-chip paced non-blocking AW88461 power-on state machine (1 chip / <= 2 I2C xfers per call):
 * Eliminates the 40..46 ms 4-chip-at-once hwLock/pump stall (bm=4) observed on live v8 hardware
 * while keeping exact Phase 1 -> PLL_POLL -> Phase 2 -> BOOST_POLL -> Phase 3 register order and
 * identical hw-mute=1 zero-write silent safety! */
extern "C" int tb376fc_audio_aw_power_on_step_paced(
    const Tb376fcAudioHwOps *ops,
    Tb376fcAudioAwState *state,
    uint32_t volume_pct,
    uint32_t *io_phase,
    uint32_t *io_poll_tries,
    uint32_t *io_substep,
    uint32_t *out_wait_us) {
    if (out_wait_us) *out_wait_us = 0u;
    if (!ops || !state || !io_phase || !io_poll_tries || !io_substep) return TB376FC_AUDIO_ERR_ARG;
    if (!ops->write32 && !ops->i2c_write16) return TB376FC_AUDIO_ERR_READONLY;
    if (!state->initialized || state->verified_mask == 0u) return TB376FC_AUDIO_ERR_NOT_READY;

    /* Silent safety switch (hw-mute=1): strictly 0 unmute I2C writes; keep 0xf353 latched. */
    if (state->hw_mute_locked) {
        state->powered_on = false;
        state->muted = true;
        state->volume_pct = 0u;
        *io_phase = TB376FC_AUDIO_AW_UNMUTE_DONE;
        *io_substep = 0u;
        if (out_wait_us) *out_wait_us = 0u;
        return TB376FC_AUDIO_OK;
    }

    const uint32_t phase = *io_phase;
    if (phase >= TB376FC_AUDIO_AW_UNMUTE_DONE) {
        *io_substep = 0u;
        return TB376FC_AUDIO_OK;
    }

    OdI2cBus bus;
    int rc = odBegin(ops, &bus);
    if (rc != TB376FC_AUDIO_OK) return rc;

    if (phase == TB376FC_AUDIO_AW_UNMUTE_IDLE) {
        /* Phase 1: Clear PWDN (0xf352) one verified chip per call (keeping HMUTE|ULS_HMUTE|AMPPD). */
        const uint16_t bits = static_cast<uint16_t>(
            TB376FC_AUDIO_AW_SYSCTRL_AMPPD | TB376FC_AUDIO_AW_SYSCTRL_MUTE_MASK);
        uint32_t c = awNextVerifiedChannel(state->verified_mask, *io_substep);
        if (c < TB376FC_AUDIO_AW_CHANNELS) {
            rc = awWriteSysctrlFast(&bus, state, c, bits);
            if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
            state->regs_written += 1u;
            state->powered_on = true;
            state->muted = true;
            c = awNextVerifiedChannel(state->verified_mask, c + 1u);
        }
        if (c < TB376FC_AUDIO_AW_CHANNELS) {
            *io_substep = c;
            if (out_wait_us) *out_wait_us = 0u;
        } else {
            state->powered_on = true;
            state->muted = true;
            *io_phase = TB376FC_AUDIO_AW_UNMUTE_PLL_POLL;
            *io_poll_tries = 0u;
            *io_substep = 0u;
            if (out_wait_us) *out_wait_us = 1500u;
        }
    } else if (phase == TB376FC_AUDIO_AW_UNMUTE_PLL_POLL) {
        if (*io_substep < TB376FC_AUDIO_AW_CHANNELS) {
            const uint32_t c = awNextVerifiedChannel(state->verified_mask, *io_substep);
            if (c < TB376FC_AUDIO_AW_CHANNELS) {
                uint16_t st = 0u;
                const bool locked =
                    (awRd16Bus(&bus, kAwSpecs[c].i2c_addr, TB376FC_AUDIO_AW_REG_SYSST, &st) == TB376FC_AUDIO_OK) &&
                    ((st & TB376FC_AUDIO_AW_SYSST_PLL_LOCK_MASK) == TB376FC_AUDIO_AW_SYSST_PLL_LOCK_MASK);
                if (!locked) {
                    if (*io_poll_tries < 8u) {
                        *io_poll_tries += 1u;
                        *io_substep = 0u;
                        if (out_wait_us) *out_wait_us = 500u;
                    } else {
                        *io_substep = TB376FC_AUDIO_AW_CHANNELS;
                        if (out_wait_us) *out_wait_us = 0u;
                    }
                } else {
                    const uint32_t nextC = awNextVerifiedChannel(state->verified_mask, c + 1u);
                    *io_substep = (nextC < TB376FC_AUDIO_AW_CHANNELS) ? nextC : TB376FC_AUDIO_AW_CHANNELS;
                    if (out_wait_us) *out_wait_us = 0u;
                }
            } else {
                *io_substep = TB376FC_AUDIO_AW_CHANNELS;
                if (out_wait_us) *out_wait_us = 0u;
            }
        } else {
            /* Phase 2: Clear AMPPD (0xf350) + optional SYSCTRL2 volume one chip per call. */
            const uint16_t rawVol = tb376fc_audio_aw_pct_to_vol_raw(volume_pct, state->init_vol_raw);
            const bool writeVol = (state->cur_vol_raw != rawVol);
            uint32_t c = awNextVerifiedChannel(state->verified_mask, *io_substep - TB376FC_AUDIO_AW_CHANNELS);
            if (c < TB376FC_AUDIO_AW_CHANNELS) {
                rc = awWriteSysctrlFast(&bus, state, c, TB376FC_AUDIO_AW_SYSCTRL_MUTE_MASK);
                if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
                state->regs_written += 1u;
                if (writeVol) {
                    rc = awWriteSysctrl2VolFast(&bus, state, c, rawVol);
                    if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
                    state->regs_written += 1u;
                }
                c = awNextVerifiedChannel(state->verified_mask, c + 1u);
            }
            if (c < TB376FC_AUDIO_AW_CHANNELS) {
                *io_substep = TB376FC_AUDIO_AW_CHANNELS + c;
                if (out_wait_us) *out_wait_us = 0u;
            } else {
                if (writeVol) {
                    state->cur_vol_raw = rawVol;
                }
                *io_phase = TB376FC_AUDIO_AW_UNMUTE_BOOST_POLL;
                *io_poll_tries = 0u;
                *io_substep = 0u;
                if (out_wait_us) *out_wait_us = 1000u;
            }
        }
    } else if (phase == TB376FC_AUDIO_AW_UNMUTE_BOOST_POLL) {
        if (*io_substep < TB376FC_AUDIO_AW_CHANNELS) {
            const uint32_t c = awNextVerifiedChannel(state->verified_mask, *io_substep);
            if (c < TB376FC_AUDIO_AW_CHANNELS) {
                uint16_t st = 0u;
                const bool active =
                    (awRd16Bus(&bus, kAwSpecs[c].i2c_addr, TB376FC_AUDIO_AW_REG_SYSST, &st) == TB376FC_AUDIO_OK) &&
                    ((st & TB376FC_AUDIO_AW_SYSST_ACTIVE_MASK) == TB376FC_AUDIO_AW_SYSST_ACTIVE_MASK);
                if (!active) {
                    if (*io_poll_tries < 8u) {
                        *io_poll_tries += 1u;
                        *io_substep = 0u;
                        if (out_wait_us) *out_wait_us = 500u;
                    } else {
                        *io_substep = TB376FC_AUDIO_AW_CHANNELS;
                        if (out_wait_us) *out_wait_us = 0u;
                    }
                } else {
                    const uint32_t nextC = awNextVerifiedChannel(state->verified_mask, c + 1u);
                    *io_substep = (nextC < TB376FC_AUDIO_AW_CHANNELS) ? nextC : TB376FC_AUDIO_AW_CHANNELS;
                    if (out_wait_us) *out_wait_us = 0u;
                }
            } else {
                *io_substep = TB376FC_AUDIO_AW_CHANNELS;
                if (out_wait_us) *out_wait_us = 0u;
            }
        } else if (*io_substep < (2u * TB376FC_AUDIO_AW_CHANNELS)) {
            /* Phase 3a: Stock aw882xx_device_start() order — clear ULS_HMUTE (0x7350) BEFORE HMUTE (0x7250),
             * 1 chip / <= 2 I2C writes per call! */
            if (volume_pct > 0u) {
                uint32_t c = awNextVerifiedChannel(state->verified_mask, *io_substep - TB376FC_AUDIO_AW_CHANNELS);
                if (c < TB376FC_AUDIO_AW_CHANNELS) {
                    rc = awWriteSysctrlFast(&bus, state, c, TB376FC_AUDIO_AW_SYSCTRL_HMUTE);
                    if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
                    state->regs_written += 1u;
                    rc = awWriteSysctrlFast(&bus, state, c, 0u);
                    if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
                    state->regs_written += 1u;
                    c = awNextVerifiedChannel(state->verified_mask, c + 1u);
                }
                if (c < TB376FC_AUDIO_AW_CHANNELS) {
                    *io_substep = TB376FC_AUDIO_AW_CHANNELS + c;
                    if (out_wait_us) *out_wait_us = 0u;
                    odEnd(&bus);
                    return TB376FC_AUDIO_OK;
                }
            }
            /* Advance to Phase 3b: clear latched startup/idle SYSINT (0x02), 1 chip / 1 RO read per call */
            *io_substep = 2u * TB376FC_AUDIO_AW_CHANNELS;
            if (out_wait_us) *out_wait_us = 0u;
        } else {
            /* Phase 3b: Stock aw882xx_dev_clear_int_status() — read-to-clear SYSINT (0x02) 1 chip/call */
            uint32_t c = awNextVerifiedChannel(state->verified_mask, *io_substep - (2u * TB376FC_AUDIO_AW_CHANNELS));
            if (c < TB376FC_AUDIO_AW_CHANNELS) {
                uint16_t dummyInt = 0u;
                (void)awRd16Bus(&bus, kAwSpecs[c].i2c_addr, TB376FC_AUDIO_AW_REG_SYSINT, &dummyInt);
                c = awNextVerifiedChannel(state->verified_mask, c + 1u);
            }
            if (c < TB376FC_AUDIO_AW_CHANNELS) {
                *io_substep = (2u * TB376FC_AUDIO_AW_CHANNELS) + c;
                if (out_wait_us) *out_wait_us = 0u;
                odEnd(&bus);
                return TB376FC_AUDIO_OK;
            }
            state->powered_on = true;
            state->volume_pct = (volume_pct > 100u) ? 100u : volume_pct;
            state->muted = (volume_pct == 0u);
            *io_phase = TB376FC_AUDIO_AW_UNMUTE_DONE;
            *io_substep = 0u;
            if (out_wait_us) *out_wait_us = 0u;
        }
    }

    odEnd(&bus);
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_aw_set_stream_active(
    const Tb376fcAudioHwOps *ops,
    Tb376fcAudioAwState *state,
    bool enable_stream,
    uint32_t volume_pct) {
    if (!ops || !state) return TB376FC_AUDIO_ERR_ARG;
    if (!ops->write32 && !ops->i2c_write16) return TB376FC_AUDIO_ERR_READONLY;
    if (!state->initialized || state->verified_mask == 0u) return TB376FC_AUDIO_ERR_NOT_READY;

    if (enable_stream) {
        if (state->hw_mute_locked) {
            state->powered_on = false;
            state->muted = true;
            state->volume_pct = 0u;
            return TB376FC_AUDIO_OK;
        }
        uint32_t phase = TB376FC_AUDIO_AW_UNMUTE_IDLE;
        uint32_t tries = 0u;
        uint32_t waitUs = 0u;
        for (uint32_t iter = 0u; iter < 32u && phase < TB376FC_AUDIO_AW_UNMUTE_DONE; ++iter) {
            const int rc = tb376fc_audio_aw_power_on_step(ops, state, volume_pct, &phase, &tries, &waitUs);
            if (rc != TB376FC_AUDIO_OK) {
                if (state->powered_on) {
                    (void)tb376fc_audio_aw_set_stream_active(ops, state, false, 0u);
                }
                return rc;
            }
            if (waitUs > 0u) {
                hwUdelay(ops, waitUs);
            }
        }
        return TB376FC_AUDIO_OK;
    }

    if (state->hw_mute_locked && !state->powered_on && state->muted) {
        return TB376FC_AUDIO_OK;
    }

    OdI2cBus bus;
    int rc = odBegin(ops, &bus);
    if (rc != TB376FC_AUDIO_OK) return rc;

    // Pop-free shutdown matching stock aw882xx_device_stop():
    // assert ULS_HMUTE (0xf250) -> assert HMUTE|ULS_HMUTE (0xf350) -> settle -> AMPPD|PWDN (0xf353) -> clear SYSINT!
    // Continue across remaining channels on a single-chip I2C error so healthy amps never stay out of PWDN.
    int firstErr = TB376FC_AUDIO_OK;
    for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
        if ((state->verified_mask & (1u << c)) == 0u) continue;
        rc = awWriteSysctrlFast(&bus, state, c, TB376FC_AUDIO_AW_SYSCTRL_ULS_HMUTE);
        if (rc != TB376FC_AUDIO_OK) {
            if (firstErr == TB376FC_AUDIO_OK) firstErr = rc;
            continue;
        }
        state->regs_written += 1u;
        rc = awWriteSysctrlFast(&bus, state, c, TB376FC_AUDIO_AW_SYSCTRL_MUTE_MASK);
        if (rc != TB376FC_AUDIO_OK) {
            if (firstErr == TB376FC_AUDIO_OK) firstErr = rc;
            continue;
        }
        state->regs_written += 1u;
    }
    hwUdelay(ops, 3000u);
    for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
        if ((state->verified_mask & (1u << c)) == 0u) continue;
        rc = awWriteSysctrlFast(&bus, state, c, TB376FC_AUDIO_AW_SYSCTRL_SAFE_MUTE);
        if (rc != TB376FC_AUDIO_OK) {
            if (firstErr == TB376FC_AUDIO_OK) firstErr = rc;
            continue;
        }
        state->regs_written += 1u;
        if (!state->hw_mute_locked) {
            uint16_t dummyInt = 0u;
            (void)awRd16Bus(&bus, kAwSpecs[c].i2c_addr, TB376FC_AUDIO_AW_REG_SYSINT, &dummyInt);
        }
    }
    state->powered_on = false;
    state->muted = true;

    odEnd(&bus);
    return firstErr;
}

extern "C" int tb376fc_audio_aw_set_mute(
    const Tb376fcAudioHwOps *ops,
    Tb376fcAudioAwState *state,
    bool mute) {
    if (!ops || !state) return TB376FC_AUDIO_ERR_ARG;
    if (!ops->write32 && !ops->i2c_write16) return TB376FC_AUDIO_ERR_READONLY;
    if (!state->initialized || state->verified_mask == 0u) return TB376FC_AUDIO_ERR_NOT_READY;
    if (!mute && state->hw_mute_locked) {
        state->muted = true;
        return TB376FC_AUDIO_OK;
    }
    if (!mute && !state->powered_on) return TB376FC_AUDIO_ERR_NOT_READY;
    if (mute && state->hw_mute_locked && !state->powered_on && state->muted) {
        return TB376FC_AUDIO_OK;
    }

    OdI2cBus bus;
    int rc = odBegin(ops, &bus);
    if (rc != TB376FC_AUDIO_OK) return rc;
    const uint16_t bits = mute ? TB376FC_AUDIO_AW_SYSCTRL_MUTE_MASK : 0u;
    for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
        if ((state->verified_mask & (1u << c)) == 0u) continue;
        rc = awWriteSysctrlFast(&bus, state, c, bits);
        if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
        state->regs_written += 1u;
    }
    odEnd(&bus);
    state->muted = mute;
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_aw_set_volume_pct(
    const Tb376fcAudioHwOps *ops,
    Tb376fcAudioAwState *state,
    uint32_t pct) {
    if (!ops || !state) return TB376FC_AUDIO_ERR_ARG;
    if (!ops->write32 && !ops->i2c_write16) return TB376FC_AUDIO_ERR_READONLY;
    if (!state->initialized || state->verified_mask == 0u) return TB376FC_AUDIO_ERR_NOT_READY;
    if (state->hw_mute_locked) {
        state->volume_pct = 0u;
        return TB376FC_AUDIO_OK;
    }

    const uint32_t clamped = (pct > 100u) ? 100u : pct;
    const uint16_t raw = tb376fc_audio_aw_pct_to_vol_raw(clamped, state->init_vol_raw);
    OdI2cBus bus;
    int rc = odBegin(ops, &bus);
    if (rc != TB376FC_AUDIO_OK) return rc;
    for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
        if ((state->verified_mask & (1u << c)) == 0u) continue;
        rc = awWriteSysctrl2VolFast(&bus, state, c, raw);
        if (rc != TB376FC_AUDIO_OK) { odEnd(&bus); return rc; }
        state->regs_written += 1u;
    }
    odEnd(&bus);
    state->cur_vol_raw = raw;
    state->volume_pct = clamped;
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_aw_read_reg16(
    const Tb376fcAudioHwOps *ops,
    uint32_t ch_idx,
    uint8_t reg,
    uint16_t *out_val) {
    if (!ops || !out_val || ch_idx >= TB376FC_AUDIO_AW_CHANNELS) return TB376FC_AUDIO_ERR_ARG;
    *out_val = 0u;
    OdI2cBus bus;
    int rc = odBegin(ops, &bus);
    if (rc != TB376FC_AUDIO_OK) return rc;
    rc = awRd16Bus(&bus, kAwSpecs[ch_idx].i2c_addr, reg, out_val);
    odEnd(&bus);
    return rc;
}

extern "C" int tb376fc_audio_aw_read_sysst(
    const Tb376fcAudioHwOps *ops,
    uint32_t ch_idx,
    uint16_t *out_sysst) {
    return tb376fc_audio_aw_read_reg16(ops, ch_idx, TB376FC_AUDIO_AW_REG_SYSST, out_sysst);
}

extern "C" int tb376fc_audio_aw_read_diag_ch(
    const Tb376fcAudioHwOps *ops,
    uint32_t ch_idx,
    uint16_t *out_sysst,
    uint16_t *out_sysint) {
    if (!ops || !out_sysst || !out_sysint || ch_idx >= TB376FC_AUDIO_AW_CHANNELS) {
        return TB376FC_AUDIO_ERR_ARG;
    }
    *out_sysst = 0u;
    *out_sysint = 0u;
    OdI2cBus bus;
    int rc = odBegin(ops, &bus);
    if (rc != TB376FC_AUDIO_OK) return rc;
    rc = awRd16Bus(&bus, kAwSpecs[ch_idx].i2c_addr, TB376FC_AUDIO_AW_REG_SYSST, out_sysst);
    if (rc == TB376FC_AUDIO_OK) {
        rc = awRd16Bus(&bus, kAwSpecs[ch_idx].i2c_addr, TB376FC_AUDIO_AW_REG_SYSINT, out_sysint);
    }
    odEnd(&bus);
    return rc;
}

extern "C" int tb376fc_audio_ro_probe_core(
    const Tb376fcAudioHwOps *hw_ops,
    const Tb376fcIpc2MmioOps *ipc_mmio,
    const void *smem_virt,
    size_t smem_bytes,
    Tb376fcAudioRoProbe *out_probe) {
    if (!hw_ops || !hw_ops->read32 || !out_probe) return TB376FC_AUDIO_ERR_ARG;
    Tb376fcAudioHwOps ro = *hw_ops;
    ro.write32 = nullptr;
    ro.i2c_write16 = nullptr;

    zeroMem(out_probe, sizeof(*out_probe));
    out_probe->se5_ready = probeSe5Ready(&ro);

    uint32_t spkCfg = 0u, spkIn = 0u;
    if (hwRd32(&ro, tlmmPa(TB376FC_AUDIO_GPIO_SPEAKER_ID), &spkCfg) != TB376FC_AUDIO_OK ||
        hwRd32(&ro, tlmmPa(TB376FC_AUDIO_GPIO_SPEAKER_ID) + 4u, &spkIn) != TB376FC_AUDIO_OK) {
        out_probe->status = TB376FC_AUDIO_ERR_MMIO;
        return out_probe->status;
    }
    const bool spkHi = ((spkCfg & (1u << 9)) != 0u) ? ((spkIn & 2u) != 0u) : ((spkIn & 1u) != 0u);
    out_probe->speaker_id_hs = !spkHi;

    for (uint32_t c = 0u; c < TB376FC_AUDIO_AW_CHANNELS; ++c) {
        uint32_t gCfg = 0u, gIo = 0u;
        if (hwRd32(&ro, tlmmPa(kAwSpecs[c].reset_gpio), &gCfg) != TB376FC_AUDIO_OK ||
            hwRd32(&ro, tlmmPa(kAwSpecs[c].reset_gpio) + 4u, &gIo) != TB376FC_AUDIO_OK) {
            out_probe->status = TB376FC_AUDIO_ERR_MMIO;
            return out_probe->status;
        }
        const bool hi = ((gCfg & (1u << 9)) != 0u) ? ((gIo & 2u) != 0u) : ((gIo & 1u) != 0u);
        if (hi) out_probe->aw_reset_high_mask |= static_cast<uint8_t>(1u << c);
    }

    uint32_t wCfg = 0u, wIo = 0u;
    if (hwRd32(&ro, tlmmPa(TB376FC_AUDIO_GPIO_WCD_RESET), &wCfg) == TB376FC_AUDIO_OK &&
        hwRd32(&ro, tlmmPa(TB376FC_AUDIO_GPIO_WCD_RESET) + 4u, &wIo) == TB376FC_AUDIO_OK) {
        out_probe->wcd_reset_high = ((wCfg & (1u << 9)) != 0u) ? ((wIo & 2u) != 0u) : ((wIo & 1u) != 0u);
    }

    if (ipc_mmio && smem_virt && smem_bytes >= 16384u) {
        Tb376fcIpc2ProbeReport rep;
        zeroMem(&rep, sizeof(rep));
        if (tb376fc_ipc2_probe_all_ro(ipc_mmio, nullptr, smem_virt, smem_bytes, &rep) == TB376FC_IPC2_OK) {
            out_probe->smem_ok = rep.smem.has_adsp_part;
            out_probe->smmu_cb11_clean = rep.smmu_lpass_b11.fsr_fault_clean;
            out_probe->smmu_cb12_clean = rep.smmu_lpass_b12.fsr_fault_clean;
            out_probe->ipcc_version = rep.ipcc.version;
            out_probe->smem_ptable_entries = rep.smem.ptable_entries;
        }
    }

    out_probe->status = TB376FC_AUDIO_OK;
    return TB376FC_AUDIO_OK;
}
