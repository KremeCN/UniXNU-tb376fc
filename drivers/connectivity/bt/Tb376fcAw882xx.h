// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP):
// Quad Awinic AW882xx (HS_0x2308 / AW88461) Smart-PA I2C Driver on QUPv3_1 SE5 (0x00a94000)
// + WCD939x USB-C SBU I2C Probe on QUPv3_1 SE3 (0x00a8c000) + real aw882xx_acf.bin parser.
//
// Safety contract:
// - Default fail-closed OFF in XNU kernel unless explicitly gated by boot-arg.
// - Strictly Read-Only probe precedence: tb376fc-audio-probe=1 forces write32 = NULL
//   (provably 0 MMIO writes) and overrides any active audio enable boot-arg.
// - Hard refusal of forbidden physical ranges: disp_rdump_region [0xfc800000, 0xfd000000)
//   and High-DRAM reserved top [0x9f4110000, 0xa00000000).
// - Dual-mode C11 / C++17: host ASan+UBSan tests (-DTB376FC_AUDIO_HOST_TEST=1) and arm64e iPadOS 27 XNU.
#ifndef TB376FC_AW882XX_H
#define TB376FC_AW882XX_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// Status / Error Codes
// ============================================================================
typedef enum Tb376fcAudioStatus {
    TB376FC_AUDIO_OK = 0,
    TB376FC_AUDIO_ERR_ARG = -1,
    TB376FC_AUDIO_ERR_MMIO = -2,
    TB376FC_AUDIO_ERR_READONLY = -3,
    TB376FC_AUDIO_ERR_FORBIDDEN_PHYS = -4,
    TB376FC_AUDIO_ERR_BUS_NOT_READY = -5,
    TB376FC_AUDIO_ERR_I2C_NACK = -6,
    TB376FC_AUDIO_ERR_I2C_PROTO = -7,
    TB376FC_AUDIO_ERR_I2C_TIMEOUT = -8,
    TB376FC_AUDIO_ERR_CHIPID_MISMATCH = -9,
    TB376FC_AUDIO_ERR_ACF_FORMAT = -10,
    TB376FC_AUDIO_ERR_ACF_CRC = -11,
    TB376FC_AUDIO_ERR_ACF_CHECKSUM = -12,
    TB376FC_AUDIO_ERR_NOT_INITIALIZED = -13,
    TB376FC_AUDIO_ERR_DISABLED = -14,
    TB376FC_AUDIO_ERR_SMMU_FAULT = -15,
    TB376FC_AUDIO_ERR_IPC = -16,
    TB376FC_AUDIO_ERR_GPR = -17,
    TB376FC_AUDIO_ERR_NO_SPACE = -18,
    TB376FC_AUDIO_ERR_BOUNDS = -19
} Tb376fcAudioStatus;

// ============================================================================
// Hard-Forbidden SM8735 Physical Ranges (Silicon Iron Laws)
// ============================================================================
#define TB376FC_AUDIO_DISP_RDUMP_BEGIN      UINT64_C(0x00000000fc800000)
#define TB376FC_AUDIO_DISP_RDUMP_END        UINT64_C(0x00000000fd000000)
#define TB376FC_AUDIO_HIGH_RESV_BEGIN       UINT64_C(0x00000009f4110000)
#define TB376FC_AUDIO_HIGH_RESV_END         UINT64_C(0x0000000a00000000)

// ============================================================================
// SM8735 QUPv3_1 SE5 (AW882xx) & SE3 (WCD939x) GENI I2C Constants
// ============================================================================
#define TB376FC_AUDIO_I2C_SE5_BASE          UINT64_C(0x0000000000a94000) // qupv3_se5_i2c (4x AW882xx)
#define TB376FC_AUDIO_I2C_SE3_BASE          UINT64_C(0x0000000000a8c000) // qupv3_se3_i2c (WCD939x @ 0x0e)
#define TB376FC_AUDIO_I2C_SE_SIZE           UINT64_C(0x0000000000004000)
#define TB376FC_AUDIO_I2C_SE5_INTID         UINT32_C(390)                // GIC SPI 0x166 (358)
#define TB376FC_AUDIO_I2C_SE3_INTID         UINT32_C(388)                // GIC SPI 0x164 (356)

// GENI I2C register offsets (matches proven SM8735 Tb376fcDpuDisplay pattern)
#define TB376FC_AUDIO_GENI_STATUS           UINT32_C(0x040)
#define TB376FC_AUDIO_GENI_SER_M_CLK_CFG    UINT32_C(0x048)
#define TB376FC_AUDIO_GENI_IF_DISABLE_RO    UINT32_C(0x064)
#define TB376FC_AUDIO_GENI_FW_REVISION_RO   UINT32_C(0x068)
#define TB376FC_AUDIO_GENI_DMA_MODE_EN      UINT32_C(0x258)
#define TB376FC_AUDIO_GENI_I2C_TX_TRANS_LEN UINT32_C(0x26c)
#define TB376FC_AUDIO_GENI_I2C_RX_TRANS_LEN UINT32_C(0x270)
#define TB376FC_AUDIO_GENI_I2C_SCL_COUNTERS UINT32_C(0x278)
#define TB376FC_AUDIO_GENI_M_CMD0           UINT32_C(0x600)
#define TB376FC_AUDIO_GENI_M_CMD_CTRL_REG   UINT32_C(0x604)
#define TB376FC_AUDIO_GENI_M_IRQ_STATUS     UINT32_C(0x610)
#define TB376FC_AUDIO_GENI_M_IRQ_EN         UINT32_C(0x614)
#define TB376FC_AUDIO_GENI_M_IRQ_CLEAR      UINT32_C(0x618)
#define TB376FC_AUDIO_GENI_TX_FIFO0         UINT32_C(0x700)
#define TB376FC_AUDIO_GENI_RX_FIFO0         UINT32_C(0x780)
#define TB376FC_AUDIO_GENI_TX_FIFO_STATUS   UINT32_C(0x800)
#define TB376FC_AUDIO_GENI_RX_FIFO_STATUS   UINT32_C(0x804)
#define TB376FC_AUDIO_GENI_TX_WATERMARK     UINT32_C(0x80c)
#define TB376FC_AUDIO_GENI_RX_WATERMARK     UINT32_C(0x810)
#define TB376FC_AUDIO_GENI_HW_PARAM_0       UINT32_C(0xe24)

#define TB376FC_AUDIO_GENI_PROTO_I2C        UINT32_C(3)
#define TB376FC_AUDIO_GENI_I2C_OP_WRITE     UINT32_C(1)
#define TB376FC_AUDIO_GENI_I2C_OP_READ      UINT32_C(2)
#define TB376FC_AUDIO_GENI_M_OPCODE_SHIFT   UINT32_C(27)
#define TB376FC_AUDIO_GENI_I2C_SLV_SHIFT    UINT32_C(9)
#define TB376FC_AUDIO_GENI_I2C_STOP_STRETCH UINT32_C(1u << 2)
#define TB376FC_AUDIO_GENI_M_CMD_CANCEL     UINT32_C(1u << 2)
#define TB376FC_AUDIO_GENI_M_IRQ_CMD_DONE   UINT32_C(1u << 0)
#define TB376FC_AUDIO_GENI_M_IRQ_CMD_CANCEL UINT32_C(1u << 4)
#define TB376FC_AUDIO_GENI_M_IRQ_I2C_NACK   UINT32_C(1u << 10)
#define TB376FC_AUDIO_GENI_M_IRQ_PROTO_ERR  UINT32_C(1u << 12)
#define TB376FC_AUDIO_GENI_M_IRQ_ARB_LOST   UINT32_C(1u << 13)
#define TB376FC_AUDIO_GENI_M_IRQ_RX_WM      UINT32_C(1u << 26)
#define TB376FC_AUDIO_GENI_M_IRQ_RX_LAST    UINT32_C(1u << 27)
#define TB376FC_AUDIO_GENI_M_IRQ_ERRORS \
    (TB376FC_AUDIO_GENI_M_IRQ_I2C_NACK | TB376FC_AUDIO_GENI_M_IRQ_PROTO_ERR | \
     TB376FC_AUDIO_GENI_M_IRQ_ARB_LOST | UINT32_C(1u << 1) | UINT32_C(1u << 2) | UINT32_C(1u << 3))

// ============================================================================
// SM8735 TLMM & LPI TLMM Audio GPIOs (verified from running.dts & gpio-debug.txt)
// ============================================================================
#define TB376FC_AUDIO_TLMM_GPIO_BASE        UINT64_C(0x000000000f100000) // Per-GPIO region; never touch [0xf000000,0xf100000)
#define TB376FC_AUDIO_TLMM_GPIO_STRIDE      UINT64_C(0x0000000000001000)
#define TB376FC_AUDIO_TLMM_REG_CFG          UINT32_C(0x000)
#define TB376FC_AUDIO_TLMM_REG_IN_OUT       UINT32_C(0x004)
#define TB376FC_AUDIO_TLMM_CFG_FUNC_SHIFT   UINT32_C(2)
#define TB376FC_AUDIO_TLMM_CFG_FUNC_MASK    UINT32_C(0xfu << 2)
#define TB376FC_AUDIO_TLMM_CFG_OE_BIT       UINT32_C(1u << 9)
#define TB376FC_AUDIO_TLMM_IN_BIT           UINT32_C(1u << 0)
#define TB376FC_AUDIO_TLMM_OUT_BIT          UINT32_C(1u << 1)

#define TB376FC_AUDIO_GPIO_SE5_SDA          UINT32_C(12)
#define TB376FC_AUDIO_GPIO_SE5_SCL          UINT32_C(13)
#define TB376FC_AUDIO_GPIO_SE3_SDA          UINT32_C(60)
#define TB376FC_AUDIO_GPIO_SE3_SCL          UINT32_C(61)
#define TB376FC_AUDIO_GPIO_SPEAKER_ID       UINT32_C(171) // LOW=0 => HS (tuna_qrd_2308hs)
#define TB376FC_AUDIO_GPIO_WCD_RESET        UINT32_C(150) // WCD939x active-HIGH reset

// AW882xx non-sequential channel-to-I2C-to-reset-GPIO wiring (verified from running.dts & live golden dump)
#define TB376FC_AW882XX_CHANNEL_COUNT       UINT32_C(4)
#define TB376FC_AW882XX_CH0_I2C_ADDR        UINT8_C(0x34) // left-up-speaker,   sound-channel=0
#define TB376FC_AW882XX_CH1_I2C_ADDR        UINT8_C(0x36) // left-down-speaker, sound-channel=1
#define TB376FC_AW882XX_CH2_I2C_ADDR        UINT8_C(0x35) // right-up-speaker,  sound-channel=2
#define TB376FC_AW882XX_CH3_I2C_ADDR        UINT8_C(0x37) // right-down-speaker,sound-channel=3

#define TB376FC_AW882XX_CH0_RESET_GPIO      UINT32_C(38)  // 0x26
#define TB376FC_AW882XX_CH1_RESET_GPIO      UINT32_C(128) // 0x80
#define TB376FC_AW882XX_CH2_RESET_GPIO      UINT32_C(175) // 0xaf
#define TB376FC_AW882XX_CH3_RESET_GPIO      UINT32_C(15)  // 0x0f

#define TB376FC_WCD939X_I2C_ADDR            UINT8_C(0x0e)
#define TB376FC_WCD939X_REG_CHIP_ID0        UINT8_C(0x00)

// LPI TLMM (lpi_pinctrl@07760000, QUIN TDM pins lpi_gpio6..9 func2)
#define TB376FC_AUDIO_LPI_TLMM_BASE         UINT64_C(0x0000000007760000)
#define TB376FC_AUDIO_LPI_TLMM_STRIDE       UINT64_C(0x0000000000001000)
#define TB376FC_AUDIO_LPI_TDM_GPIO_FIRST    UINT32_C(6)
#define TB376FC_AUDIO_LPI_TDM_GPIO_COUNT    UINT32_C(4)
#define TB376FC_AUDIO_LPI_TDM_FUNC          UINT32_C(2)

// ============================================================================
// AW882xx (HS_0x2308 / AW88461) Silicon Register Definitions
// ============================================================================
#define TB376FC_AW882XX_CHIPID_HS_2308      UINT16_C(0x2308)
#define TB376FC_AW882XX_CHIPID_AW88470      UINT16_C(0x2418)
#define TB376FC_AW882XX_SOFT_RESET_VAL      UINT16_C(0x55aa)
#define TB376FC_AW882XX_REG_COUNT           UINT32_C(128)
#define TB376FC_AW882XX_REG_SENTINEL        UINT16_C(0x00ff)

#define TB376FC_AW882XX_REG_ID              UINT8_C(0x00)
#define TB376FC_AW882XX_REG_SYSST           UINT8_C(0x01)
#define TB376FC_AW882XX_REG_SYSINT          UINT8_C(0x02)
#define TB376FC_AW882XX_REG_SYSINTM         UINT8_C(0x03)
#define TB376FC_AW882XX_REG_SYSCTRL         UINT8_C(0x04)
#define TB376FC_AW882XX_REG_SYSCTRL2        UINT8_C(0x05)
#define TB376FC_AW882XX_REG_I2SCFG1         UINT8_C(0x06)
#define TB376FC_AW882XX_REG_I2SCFG2         UINT8_C(0x07)
#define TB376FC_AW882XX_REG_I2SCFG3         UINT8_C(0x08)
#define TB376FC_AW882XX_REG_DSMZTH          UINT8_C(0x5e)
#define TB376FC_AW882XX_REG_DSPCTRL         UINT8_C(0x61)

#define TB376FC_AW882XX_SYSCTRL_PWDN        UINT16_C(1u << 0)
#define TB376FC_AW882XX_SYSCTRL_AMPPD       UINT16_C(1u << 1)
#define TB376FC_AW882XX_SYSCTRL_BSTPD       UINT16_C(1u << 7)
#define TB376FC_AW882XX_SYSCTRL_HMUTE       UINT16_C(1u << 8)
#define TB376FC_AW882XX_SYSCTRL_RCV_MODE    UINT16_C(1u << 12)
#define TB376FC_AW882XX_SYSCTRL_I2STXEN     UINT16_C(1u << 13)
#define TB376FC_AW882XX_SYSCTRL_ULS_HMUTE   UINT16_C(1u << 15)

#define TB376FC_AW882XX_VOL_MASK            UINT16_C(0x03ff)
#define TB376FC_AW882XX_VOL_MUTE_RAW        UINT16_C(0x03ff)
#define TB376FC_AW882XX_VOL_DEFAULT_INIT    UINT16_C(0x0016)
#define TB376FC_AW882XX_SYSCTRL2_PSM        UINT16_C(1u << 14)
#define TB376FC_AW882XX_SYSCTRL2_MPD        UINT16_C(1u << 15)

#define TB376FC_AW_ACF_MAGIC                UINT32_C(0x0a15f908)
#define TB376FC_AW_ACF_HDR_SIZE             UINT32_C(0x50)
#define TB376FC_AW_ACF_HDR_VER_1_0_0_0      UINT32_C(0x01000000)
#define TB376FC_AW_ACF_DDT_ENTRY_SIZE       UINT32_C(0x60)
#define TB376FC_AW_ACF_BIN_HDR_SIZE         UINT32_C(0x3c)
#define TB376FC_AW_ACF_DATA_TYPE_REG        UINT32_C(4)
#define TB376FC_AW_ACF_DATA_TYPE_FW_88470   UINT32_C(7)
#define TB376FC_AW_ACF_DATA_TYPE_MONITOR    UINT32_C(10)
#define TB376FC_AW_ACF_MAX_REGS_PER_CH      UINT32_C(128)
#define TB376FC_AW_ACF_MAX_DDT_ENTRIES      UINT32_C(32)

// ============================================================================
// Structures
// ============================================================================
typedef struct Tb376fcAw882xxOps {
    void *ctx;
    int (*read32)(void *ctx, uint64_t physAddr, uint32_t *outVal);
    int (*write32)(void *ctx, uint64_t physAddr, uint32_t value);
    void (*dsb)(void *ctx);
    void (*udelay)(void *ctx, uint32_t usec);
    // Optional read-only I2C callbacks for virtual/pre-bound RO probing (0 MMIO writes):
    int (*i2cRead16)(void *ctx, uint64_t seBase, uint8_t slaveAddr7, uint8_t regAddr, uint16_t *outVal);
    int (*i2cRead8)(void *ctx, uint64_t seBase, uint8_t slaveAddr7, uint8_t regAddr, uint8_t *outVal);
} Tb376fcAw882xxOps;

typedef struct Tb376fcAw882xxChannelDesc {
    uint8_t channelIndex;
    uint8_t i2cAddr;
    uint32_t resetGpio;
    uint16_t expectedI2sCfg1;
    uint16_t expectedI2sCfg2;
    uint16_t expectedI2sCfg3;
    const char *positionName;
} Tb376fcAw882xxChannelDesc;

typedef struct Tb376fcAudioGeniBusSnapshot {
    uint64_t physBase;
    uint32_t geniStatus;
    uint32_t serMClkCfg;
    uint32_t ifDisableRo;
    uint32_t fwRevisionRo;
    uint32_t dmaModeEn;
    uint32_t sclCounters;
    uint32_t hwParam0;
    uint32_t protocol;
    bool fifoDisabled;
    bool clockEnabled;
    bool readyForFifoI2c;
} Tb376fcAudioGeniBusSnapshot;

typedef struct Tb376fcAudioGpioSnapshot {
    uint32_t gpio;
    uint32_t cfg;
    uint32_t inOut;
    uint32_t func;
    bool outputEnable;
    bool levelHigh;
} Tb376fcAudioGpioSnapshot;

typedef struct Tb376fcAw882xxI2cProbeResult {
    int status;
    uint16_t chipIds[TB376FC_AW882XX_CHANNEL_COUNT];
    bool channelAcked[TB376FC_AW882XX_CHANNEL_COUNT];
    uint32_t detectedChannelMask;
    bool allHs2308;
    bool wcd939xAcked;
    uint8_t wcd939xId0;
} Tb376fcAw882xxI2cProbeResult;

typedef struct Tb376fcAw882xxProbeResult {
    int status;
    Tb376fcAudioGeniBusSnapshot se5Bus;
    Tb376fcAudioGeniBusSnapshot se3Bus;
    Tb376fcAudioGpioSnapshot speakerIdGpio;
    Tb376fcAudioGpioSnapshot wcdResetGpio;
    Tb376fcAudioGpioSnapshot resetGpios[TB376FC_AW882XX_CHANNEL_COUNT];
    Tb376fcAudioGpioSnapshot i2cPinGpios[4];
    Tb376fcAudioGpioSnapshot lpiTdmGpios[TB376FC_AUDIO_LPI_TDM_GPIO_COUNT];
    bool lpiTdmProbed;
    bool lpiTdmFunc2Ok;
    bool speakerVendorIsHs;
    bool allResetsHigh;
    bool i2cChipsProbed;
    Tb376fcAw882xxI2cProbeResult i2cProbe;
} Tb376fcAw882xxProbeResult;

typedef struct Tb376fcAw882xxRegPair {
    uint16_t reg;
    uint16_t val;
} Tb376fcAw882xxRegPair;

typedef struct Tb376fcAw882xxChannelProfile {
    bool valid;
    uint16_t devIndex;
    uint16_t chipId;
    uint8_t ddtCrc8;
    uint32_t innerChecksum;
    uint32_t regCount;
    uint32_t writableRegCount;
    uint16_t initSysCtrl;
    uint16_t initSysCtrl2;
    uint16_t initVolumeRaw;
    uint16_t i2sCfg1;
    uint16_t i2sCfg2;
    uint16_t i2sCfg3;
    char chipName[16];
    char profileName[32];
    Tb376fcAw882xxRegPair regs[TB376FC_AW_ACF_MAX_REGS_PER_CH];
} Tb376fcAw882xxChannelProfile;

typedef struct Tb376fcAw882xxAcfParsed {
    bool valid;
    uint32_t magic;
    uint32_t headerVer;
    uint32_t ddtNum;
    uint32_t ddtOffset;
    uint32_t ddtSize;
    uint32_t monitorEntryCount;
    uint32_t alt2418EntryCount;
    char project[25];
    char custom[17];
    Tb376fcAw882xxChannelProfile ch[TB376FC_AW882XX_CHANNEL_COUNT];
} Tb376fcAw882xxAcfParsed;

typedef struct Tb376fcAw882xxGoldenCompare {
    uint32_t totalChecked;
    uint32_t exactMatches;
    uint32_t runtimeDynamicDiffs;
    uint32_t skippedSentinels;
    uint32_t unexpectedDiffs;
} Tb376fcAw882xxGoldenCompare;

typedef struct Tb376fcAw882xxState {
    bool initialized;
    bool poweredOn;
    bool muted;
    uint32_t volumePercent;
    uint16_t currentVolumeRaw;
    uint16_t initVolumeRaw;
    uint16_t chipIds[TB376FC_AW882XX_CHANNEL_COUNT];
    uint32_t activeChannelMask;
    uint32_t regWriteCount;
    uint32_t errorCount;
} Tb376fcAw882xxState;

// ============================================================================
// Pure Core Public API (Host Unit Tests + XNU Kernel)
// ============================================================================
bool tb376fcAudioIsForbiddenPhysRange(uint64_t physBase, uint64_t bytes);
const Tb376fcAw882xxChannelDesc *tb376fcAw882xxChannelDesc(uint32_t channelIndex);
uint8_t tb376fcAw882xxCrc8(const uint8_t *data, size_t len);

int tb376fcAw882xxParseAcf(
    const void *acfBuf,
    size_t acfBytes,
    uint16_t targetChipId,
    Tb376fcAw882xxAcfParsed *out);

int tb376fcAw882xxCompareProfileToGolden(
    const Tb376fcAw882xxChannelProfile *profile,
    const uint16_t goldenRegs[TB376FC_AW882XX_REG_COUNT],
    Tb376fcAw882xxGoldenCompare *out);

uint16_t tb376fcAw882xxPercentToVolumeRaw(uint32_t percent, uint16_t initVolumeRaw);
uint32_t tb376fcAw882xxVolumeRawToPercent(uint16_t rawAtten, uint16_t initVolumeRaw);

int tb376fcAw882xxProbeReadOnly(
    const Tb376fcAw882xxOps *ops,
    Tb376fcAw882xxProbeResult *out);

int tb376fcAw882xxProbeI2cChips(
    const Tb376fcAw882xxOps *ops,
    const Tb376fcAw882xxProbeResult *busProbe,
    Tb376fcAw882xxI2cProbeResult *out);

int tb376fcAw882xxReadReg16(
    const Tb376fcAw882xxOps *ops,
    uint8_t slaveAddr7,
    uint8_t regAddr,
    uint16_t *outVal);

int tb376fcAw882xxWriteReg16(
    const Tb376fcAw882xxOps *ops,
    uint8_t slaveAddr7,
    uint8_t regAddr,
    uint16_t val);

int tb376fcAw882xxUpdateBits16(
    const Tb376fcAw882xxOps *ops,
    uint8_t slaveAddr7,
    uint8_t regAddr,
    uint16_t clearMask,
    uint16_t setBits);

int tb376fcWcd939xReadReg8(
    const Tb376fcAw882xxOps *ops,
    uint8_t regAddr,
    uint8_t *outVal);

int tb376fcAw882xxResetAll(
    const Tb376fcAw882xxOps *ops,
    bool pulseResetLow);

int tb376fcAw882xxInitAllFromAcf(
    const Tb376fcAw882xxOps *ops,
    const Tb376fcAw882xxAcfParsed *acf,
    bool pulseResetLow,
    Tb376fcAw882xxState *state);

int tb376fcAw882xxSetPowerState(
    const Tb376fcAw882xxOps *ops,
    Tb376fcAw882xxState *state,
    bool enablePlayback);

int tb376fcAw882xxSetMute(
    const Tb376fcAw882xxOps *ops,
    Tb376fcAw882xxState *state,
    bool mute);

int tb376fcAw882xxSetVolumeRaw(
    const Tb376fcAw882xxOps *ops,
    Tb376fcAw882xxState *state,
    uint16_t rawAtten);

int tb376fcAw882xxSetVolumePercent(
    const Tb376fcAw882xxOps *ops,
    Tb376fcAw882xxState *state,
    uint32_t percent);

// ============================================================================
// XNU Kernel Boot-Arg Gated Entrypoints & Diagnostic Telemetry (0 __mod_init_func)
// ============================================================================
extern volatile int tb376fc_audio_probe_status;
extern volatile int tb376fc_audio_aw882xx_status;
extern volatile uint32_t tb376fc_audio_speaker_id_level;
extern volatile uint32_t tb376fc_audio_detected_amp_mask;
extern volatile uint32_t tb376fc_audio_wcd939x_present;
extern volatile uint32_t tb376fc_audio_volume_percent;
extern volatile uint32_t tb376fc_audio_muted;
extern volatile uint32_t tb376fc_audio_blocked_writes;

int tb376fc_audio_aw882xx_probe(void);
int tb376fc_audio_aw882xx_start(void);
int tb376fc_audio_set_volume(uint32_t percent);
int tb376fc_audio_set_mute(bool mute);

#ifdef __cplusplus
}
#endif

#endif  // TB376FC_AW882XX_H
