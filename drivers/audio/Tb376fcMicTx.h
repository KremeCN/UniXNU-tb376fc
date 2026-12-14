/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e)
 *
 * TB376FC Microphone TX Capture Driver:
 *   Onboard Microphone Recording Subsystem:
 *     - WCD939x Analog Mics AMIC1 (ADC1 -> SWRM_TX2_CH1 -> SWR_MIC4) +
 *       AMIC3 (ADC2 -> SWRM_TX2_CH2 -> SWR_MIC5), MICBIAS1/2 = 2.8V, reset TLMM GPIO 150
 *     - SoundWire TX Master swr2 (va_swr_master @ 0x07630000, GIC SPI 721, master_id=3,
 *       wcd939x-tx-slave <0x0e 0x01170223>) + LPI TX SWR pins (lpi_gpio0/1/2/14, TLMM 139)
 *     - LPASS TX_MACRO (0x06ae0000) & VA_MACRO (0x07660000) capture decimators
 *     - ADSP SPF TX Capture Graph (GPR v0, src_port=0x00002002):
 *       CODEC_DMA_SOURCE (0x07001024, iid 0x43ad) -> PCM_CONVERTER (0x07001003, iid 0x402c)
 *       -> RD_SH_MEM_EP (0x07001001, iid 0x4029) over CODEC_DMA-LPAIF_RXTX-TX-3 or VA-TX-0
 *     - 24A446 IOAudio2Device Capture Subclass (Tb376fcMicAudio2Device, UID="Digital Mic",
 *       terminal='mic ', 48 kHz 4-ch/2-ch/1-ch S32_LE/S16_LE, multi-selector dsrc ['imi1'..'imi4'],
 *       crystal-locked 24 MHz ZeroTimeStamp PLL)
 *
 * CRITICAL SAFETY LAW — ZERO SPEAKER AUDIO:
 *   NEVER touches speaker amplifier I2C (0x00a94000), speaker quin_tdm pins (lpi_gpio6..9,
 *   TLMM 144..147), or RX playback path. All speaker-owned PAs are hard-blocked before MMIO.
 *
 * Dual-mode C11 (-pedantic) / C++17 header. Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva.
 */
#ifndef TB376FC_MIC_H
#define TB376FC_MIC_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 1. Status Codes, Operating Modes, Stages & Silicon Safety Guards           */
/* ========================================================================== */

typedef enum Tb376fcMicStatus {
    TB376FC_MIC_OK               =  0,
    TB376FC_MIC_ERR_ARG          = -1,
    TB376FC_MIC_ERR_MMIO         = -2,
    TB376FC_MIC_ERR_READONLY     = -3,
    TB376FC_MIC_ERR_FORBIDDEN_PA = -4,
    TB376FC_MIC_ERR_SPEAKER_DENY = -5,
    TB376FC_MIC_ERR_BOUNDS       = -6,
    TB376FC_MIC_ERR_NOT_FOUND    = -7,
    TB376FC_MIC_ERR_TIMEOUT      = -8,
    TB376FC_MIC_ERR_SWR_PROTO    = -9,
    TB376FC_MIC_ERR_CODEC_ID     = -10,
    TB376FC_MIC_ERR_GPR          = -11,
    TB376FC_MIC_ERR_SPF_STATE    = -12,
    TB376FC_MIC_ERR_SMMU         = -13,
    TB376FC_MIC_ERR_NO_SPACE     = -14,
    TB376FC_MIC_ERR_NOT_READY    = -15,
    TB376FC_MIC_ERR_DISABLED     = -16,
    TB376FC_MIC_ERR_DMA          = -17
} Tb376fcMicStatus;

typedef enum Tb376fcMicMode {
    TB376FC_MIC_MODE_OFF    = 0,
    TB376FC_MIC_MODE_PROBE  = 1, /* tb376fc-mic-probe=1 (strictly 0 writes) */
    TB376FC_MIC_MODE_ACTIVE = 2  /* tb376fc-mic=1 (full capture / clean RO degrade) */
} Tb376fcMicMode;

typedef enum Tb376fcMicStage {
    TB376FC_MIC_STAGE_IDLE        = 0,
    TB376FC_MIC_STAGE_RO_PROBED   = 1,
    TB376FC_MIC_STAGE_CODEC_READY = 2,
    TB376FC_MIC_STAGE_SPF_OPEN    = 3,
    TB376FC_MIC_STAGE_IOAUDIO2    = 4,
    TB376FC_MIC_STAGE_CAPTURING   = 5,
    TB376FC_MIC_STAGE_DEGRADED_RO = 6,
    TB376FC_MIC_STAGE_STOPPED     = 7,
    TB376FC_MIC_STAGE_FAILED      = 255
} Tb376fcMicStage;

typedef enum Tb376fcMicRoute {
    TB376FC_MIC_ROUTE_RXTX_TX3_STEREO = 0, /* CODEC_DMA-LPAIF_RXTX-TX-3: AMIC1+AMIC3 (2ch) */
    TB376FC_MIC_ROUTE_RXTX_TX3_MONO   = 1, /* CODEC_DMA-LPAIF_RXTX-TX-3: AMIC1 (1ch)       */
    TB376FC_MIC_ROUTE_VA_TX0_STEREO   = 2, /* CODEC_DMA-LPAIF_VA-TX-0:   AMIC1+AMIC3 (2ch) */
    TB376FC_MIC_ROUTE_VA_TX0_MONO     = 3  /* CODEC_DMA-LPAIF_VA-TX-0:   AMIC3 (1ch)       */
} Tb376fcMicRoute;

typedef enum Tb376fcMicPcmFormat {
    TB376FC_MIC_FMT_S32_LE_2CH = 32, /* 2-ch S32_LE Q31 (8 B/frame) */
    TB376FC_MIC_FMT_S16_LE_2CH = 16, /* 2-ch S16_LE packed (4 B/frame) */
    TB376FC_MIC_FMT_S16_LE_1CH = 17, /* 1-ch S16_LE packed (2 B/frame) */
    TB376FC_MIC_FMT_S32_LE_1CH = 33, /* 1-ch S32_LE Q31 (4 B/frame) */
    TB376FC_MIC_FMT_S16_LE_4CH = 18, /* 4-ch S16_LE packed (8 B/frame, J820AP AID2029 default) */
    TB376FC_MIC_FMT_S32_LE_4CH = 34  /* 4-ch S32_LE Q31 (16 B/frame, J820AP AID2029) */
} Tb376fcMicPcmFormat;

/* Strict SM8735P Forbidden Physical Windows */
#define TB376FC_MIC_FORBID_TLMM_LO_START    UINT64_C(0x000000000f000000)
#define TB376FC_MIC_FORBID_TLMM_LO_END      UINT64_C(0x000000000f100000)
#define TB376FC_MIC_FORBID_SPLASH_START     UINT64_C(0x00000000fc800000)
#define TB376FC_MIC_FORBID_SPLASH_END       UINT64_C(0x00000000ff400000)
#define TB376FC_MIC_FORBID_TZ_HIGH_START    UINT64_C(0x00000009f4110000)
#define TB376FC_MIC_FORBID_TZ_HIGH_END      UINT64_C(0x0000000a00000000)

/* ZERO SPEAKER AUDIO Forbidden Hardware Ranges (hard-blocked in codec & runtime MMIO!) */
#define TB376FC_MIC_FORBID_SPK_I2C_START    UINT64_C(0x0000000000a94000)
#define TB376FC_MIC_FORBID_SPK_I2C_END      UINT64_C(0x0000000000a98000)
#define TB376FC_MIC_FORBID_SPK_LPI_START    UINT64_C(0x0000000007766000) /* lpi_gpio6 */
#define TB376FC_MIC_FORBID_SPK_LPI_END      UINT64_C(0x000000000776a000) /* lpi_gpio9 end */
#define TB376FC_MIC_FORBID_SPK_TLMM_TDM_S   UINT64_C(0x000000000f190000) /* TLMM 144 */
#define TB376FC_MIC_FORBID_SPK_TLMM_TDM_E   UINT64_C(0x000000000f194000) /* TLMM 147 end */

/* ========================================================================== */
/* 2. Verified TB376FC Microphone Hardware Map (running.dts + vendor_dlkm_b)  */
/* ========================================================================== */

#define TB376FC_MIC_TLMM_GPIO_BASE          UINT64_C(0x000000000f100000)
#define TB376FC_MIC_TLMM_GPIO_SIZE          UINT64_C(0x00000000000c0000)
#define TB376FC_MIC_TLMM_GPIO_STRIDE        UINT64_C(0x0000000000001000)
#define TB376FC_MIC_TLMM_GPIO_CFG_OFF       UINT64_C(0x00)
#define TB376FC_MIC_TLMM_GPIO_IN_OUT_OFF    UINT64_C(0x04)
#define TB376FC_MIC_TLMM_GPIO_INTR_CFG_OFF  UINT64_C(0x08)

/* Main TLMM GPIOs owned by microphone / WCD939x TX SoundWire (TLMM = 138 + lpi_gpio):
 *   lpi_gpio 0 (tx_swr_clk)   -> TLMM 138 (0x8a, 0x0f18a000)
 *   lpi_gpio 1 (tx_swr_data0) -> TLMM 139 (0x8b, 0x0f18b000, chip-wakeup-reg 0x0f18b008)
 *   lpi_gpio 2 (tx_swr_data1) -> TLMM 140 (0x8c, 0x0f18c000)
 *   lpi_gpio 14(tx_swr_data2) -> TLMM 152 (0x98, 0x0f198000)
 * All strictly outside forbidden speaker GPIOs (12,13,15,38,128,144..147,171,175). */
#define TB376FC_MIC_GPIO_TX_SWR_CLK_EGPIO   UINT32_C(138) /* 0x0f18a000 */
#define TB376FC_MIC_GPIO_TX_SWR_EGPIO       UINT32_C(139) /* 0x0f18b000 (qcom,tlmm-pins=<0x8b>) */
#define TB376FC_MIC_GPIO_TX_SWR_D1_EGPIO    UINT32_C(140) /* 0x0f18c000 */
#define TB376FC_MIC_GPIO_TX_SWR_D2_EGPIO    UINT32_C(152) /* 0x0f198000 */
#define TB376FC_MIC_GPIO_WCD_RESET          UINT32_C(150) /* 0x0f196000 (wcd_reset_active/sleep) */
#define TB376FC_MIC_TLMM_EGPIO_PRESENT      (UINT32_C(1) << 11)
#define TB376FC_MIC_TLMM_EGPIO_ENABLE       (UINT32_C(1) << 12) /* 0 = LPI owns pad */
#define TB376FC_MIC_TLMM_OE_BIT             (UINT32_C(1) << 9)
#define TB376FC_MIC_TLMM_DRV_16MA           (UINT32_C(7) << 6)
#define TB376FC_MIC_TLMM_OUT_HIGH           (UINT32_C(1) << 1)

/* LPI_TLMM (0x07760000): tx_swr_clk_data_pinctrl ONLY = lpi_gpio 0, 1, 2, 14 (NEVER 6..9!) */
#define TB376FC_MIC_LPI_TLMM_BASE           UINT64_C(0x0000000007760000)
#define TB376FC_MIC_LPI_TLMM_SIZE           UINT64_C(0x0000000000020000)
#define TB376FC_MIC_LPI_TLMM_STRIDE         UINT64_C(0x0000000000001000)
#define TB376FC_MIC_LPI_PIN_TX_SWR_CLK      UINT32_C(0)
#define TB376FC_MIC_LPI_PIN_TX_SWR_DATA0    UINT32_C(1)
#define TB376FC_MIC_LPI_PIN_TX_SWR_DATA1    UINT32_C(2)
#define TB376FC_MIC_LPI_PIN_TX_SWR_DATA2    UINT32_C(14)
#define TB376FC_MIC_LPI_CFG_LOW10_MASK      UINT32_C(0x03ff) /* pinctrl_lpi_dlkm.ko: [9:0] ONLY */
#define TB376FC_MIC_LPI_FUNC1_SWR           (UINT32_C(1) << 2)
#define TB376FC_MIC_LPI_DRV_2MA             (UINT32_C(0) << 6)
#define TB376FC_MIC_LPI_PULL_KEEPER         UINT32_C(0x2)
#define TB376FC_MIC_LPI_SWR_CLK_ACTIVE_CFG  (TB376FC_MIC_LPI_FUNC1_SWR | TB376FC_MIC_LPI_DRV_2MA)
#define TB376FC_MIC_LPI_SWR_DATA_ACTIVE_CFG (TB376FC_MIC_LPI_FUNC1_SWR | TB376FC_MIC_LPI_PULL_KEEPER)

/* SoundWire TX Master swr2: va_swr_master @ 0x07630000 (verified from swr_ctrl_dlkm.ko & running.dts) */
#define TB376FC_MIC_SWR2_BASE               UINT64_C(0x0000000007630000)
#define TB376FC_MIC_SWR2_SIZE               UINT64_C(0x0000000000010000)
#define TB376FC_MIC_SWR2_GIC_SPI            UINT32_C(721) /* 0x2d1 */
#define TB376FC_MIC_SWR2_MASTER_ID          UINT32_C(3)   /* qcom,swr_master_id = <3> */
#define TB376FC_MIC_SWR2_EE_VAL             UINT32_C(1)   /* swrm_probe default qcom,swr-master-ee-val = 1 (0x5000 window!) */
#define TB376FC_MIC_SWR2_FIFO_STRIDE        UINT32_C(0x1000)
#define TB376FC_MIC_SWRM_COMP_HW_VERSION    UINT32_C(0x0000)
#define TB376FC_MIC_SWRM_COMP_CFG_ADDR      UINT32_C(0x0004) /* bit0=COMP_EN, bit1=IRQ_LEVEL_OR_PULSE */
#define TB376FC_MIC_SWRM_COMP_SW_RESET      UINT32_C(0x0008) /* swrm_runtime_resume writes 1 twice */
#define TB376FC_MIC_SWRM_COMP_MASTER_ID     UINT32_C(0x0018)
#define TB376FC_MIC_SWRM_ENUMERATOR_CFG     UINT32_C(0x0314)
#define TB376FC_MIC_SWRM_MCP_FRAME_CTRL_B0  UINT32_C(0x0500)
#define TB376FC_MIC_SWRM_MCP_FRAME_STAT_B0  UINT32_C(0x0504)
#define TB376FC_MIC_SWRM_ENUM_SLV_ID1_BASE  UINT32_C(0x0530) /* + (dev_num << 3) */
#define TB376FC_MIC_SWRM_ENUM_SLV_ID2_BASE  UINT32_C(0x0534) /* + (dev_num << 3) */
#define TB376FC_MIC_SWRM_MCP_CFG_ADDR       UINT32_C(0x101c) /* SWRM_MCP_FRAME_CTRL_BANK0 */
#define TB376FC_MIC_SWRM_MCP_FRAME_CTRL_BK0 UINT32_C(0x101c)
#define TB376FC_MIC_SWRM_MCP_FRAME_CTRL_BK1 UINT32_C(0x105c)
#define TB376FC_MIC_SWRM_DP_PORT_CTRL_BANK  UINT32_C(0x1024) /* + (port_id << 8) + (bank << 6): (ch<<24)|(si&0xff) */
#define TB376FC_MIC_SWRM_DP_BLOCK_CTRL3_BK  UINT32_C(0x1028) /* + (port_id << 8) + (bank << 6): bp_mode (swr_ctrl 0x7a3c!) */
#define TB376FC_MIC_SWRM_DP_BLOCK_CTRL1     UINT32_C(0x102c) /* + (port_id << 8): word_len-1 */
#define TB376FC_MIC_SWRM_DP_BLOCK_CTRL2_BK  UINT32_C(0x1030) /* + (port_id << 8) + (bank << 6) */
#define TB376FC_MIC_SWRM_DP_HCTRL_BANK      UINT32_C(0x1034) /* + (port_id << 8) + (bank << 6) */
#define TB376FC_MIC_SWRM_DP_LANE_CTRL_BANK  UINT32_C(0x1038) /* + (port_id << 8) + (bank << 6) */
#define TB376FC_MIC_SWRM_DP_PORT_CTRL2_BANK UINT32_C(0x103c) /* + (port_id << 8) + (bank << 6): si >> 8 (swr_ctrl 0x6f28!) */
#define TB376FC_MIC_SWRM_MCP_BUS_CTRL       UINT32_C(0x1044) /* bit0=BUS_CLK_START (swrm_runtime_resume) */
#define TB376FC_MIC_SWRM_MCP_SLV_STATUS     UINT32_C(0x1048) /* swrm_master_init |= 0x3e0000 */
#define TB376FC_MIC_SWRM_MCP_BANK_STAT      UINT32_C(0x104c) /* bit0=current active bank (0/1) */
#define TB376FC_MIC_SWRM_MCP_SLV_STAT_RD    UINT32_C(0x1090) /* swrm_get_logical_dev_num 0x36a8 */
#define TB376FC_MIC_SWRM_DP_PORT_CTRL_BASE  UINT32_C(0x1054) /* + (port_id << 8) */
#define TB376FC_MIC_SWRM_INT_STAT_BASE      UINT32_C(0x4000) /* + (ee_val << 12) */
#define TB376FC_MIC_SWRM_INT_MASK_BASE      UINT32_C(0x4004) /* + (ee_val << 12) */
#define TB376FC_MIC_SWRM_INT_CLEAR_BASE     UINT32_C(0x4008) /* + (ee_val << 12) */
#define TB376FC_MIC_SWRM_CMD_FIFO_CFG_BASE  UINT32_C(0x4008) /* legacy alias for INT_CLEAR */
#define TB376FC_MIC_SWRM_CMD_FIFO_WR_BASE   UINT32_C(0x4020) /* + (ee_val << 12) */
#define TB376FC_MIC_SWRM_CMD_FIFO_RD_BASE   UINT32_C(0x4024) /* + (ee_val << 12) */
#define TB376FC_MIC_SWRM_CMD_FIFO_STAT_BASE UINT32_C(0x4028) /* + (ee_val << 12) */
#define TB376FC_MIC_SWRM_CMD_FIFO_DATA_BASE UINT32_C(0x4040) /* + (ee_val << 12) */
#define TB376FC_MIC_SWRM_BUS_CTRL_BASE      UINT32_C(0x4060) /* + (ee_val << 12) */
#define TB376FC_MIC_SWRM_BUS_STAT_BASE      UINT32_C(0x4064) /* + (ee_val << 12) */
#define TB376FC_MIC_SWR2_MAX_SLAVES         UINT32_C(11)
#define TB376FC_MIC_SWR2_TX2_MASTER_PORT    UINT32_C(3) /* swr-port-mapping: port 3 -> 0x32(MIC4)/0x33(MIC5) */
#define TB376FC_MIC_SWR2_ADC12_DATA_LANE    UINT8_C(1)  /* qcom,swr-tx-port-params UC0 Port0 (DP1): off1=0, lane=1 */

/* WCD939x TX SoundWire Slave (running.dts reg = <0x0e 0x01170223>) & verified wcd939x_dlkm.ko regs */
#define TB376FC_MIC_WCD939X_SWR_ID_LO       UINT32_C(0x01170223)
#define TB376FC_MIC_WCD939X_SWR_ID_HI       UINT32_C(0x0000000e)
#define TB376FC_MIC_WCD939X_SWR_DEVID48     UINT64_C(0x0000000e01170223)
#define TB376FC_MIC_WCD939X_DP1_INT_STAT    UINT16_C(0x0140) /* Slave DP1 interrupt/status */
#define TB376FC_MIC_WCD939X_ANA_BIAS        UINT16_C(0x3001) /* bit7=EN, bit6=PRECHRG_EN */
#define TB376FC_MIC_WCD939X_ANA_TX_CH1      UINT16_C(0x300e) /* [4:0]=ADC1 gain (0..20, 1.5dB/step, def 0x20) */
#define TB376FC_MIC_WCD939X_ANA_TX_CH2      UINT16_C(0x300f) /* bit6=CH1_HPF_INIT, bit5=CH2_HPF_INIT, [4:0]=ADC2 gain */
#define TB376FC_MIC_WCD939X_ADC_GAIN_DEFAULT UINT8_C(0x0a)   /* +15 dB clean analog PGA (10 * 1.5 dB, native iPad -26 dBFS @ 94 dB SPL) */
#define TB376FC_MIC_WCD939X_ANA_TX_CH1_VAL  UINT8_C(0x2a)    /* 0x20 | 0x0a (+15 dB) */
#define TB376FC_MIC_WCD939X_ANA_TX_CH2_HOLD UINT8_C(0x6a)    /* 0x60 (HPF1/2_INIT) | 0x0a */
#define TB376FC_MIC_WCD939X_ANA_TX_CH2_RUN  UINT8_C(0x0a)    /* HPF1/2_INIT cleared | 0x0a */
#define TB376FC_MIC_WCD939X_ANA_MICB1       UINT16_C(0x3022) /* [7:6]=0x80 EN (0x40=pullup only!), [5:0]=(mV-1000)/50 */
#define TB376FC_MIC_WCD939X_ANA_MICB2       UINT16_C(0x3023)
#define TB376FC_MIC_WCD939X_ANA_MICB3       UINT16_C(0x3025) /* AMIC3 -> MIC BIAS3 (2800 mV; 0x3024 is ANA_MICB2_RAMP) */
#define TB376FC_MIC_WCD939X_ANA_INIT_3059   UINT16_C(0x3059) /* wcd939x_init_reg |= 0x80 */
#define TB376FC_MIC_WCD939X_ANA_MICB1_CTL   UINT16_C(0x306b) /* wcd939x_init_reg |= 0xe0 */
#define TB376FC_MIC_WCD939X_ANA_MICB2_CTL   UINT16_C(0x306e) /* wcd939x_init_reg |= 0xe0 */
#define TB376FC_MIC_WCD939X_ANA_MICB3_CTL   UINT16_C(0x3071) /* wcd939x_init_reg |= 0xe0 */
#define TB376FC_MIC_WCD939X_ANA_MICB4_CTL   UINT16_C(0x3074) /* wcd939x_init_reg |= 0xe0 */
#define TB376FC_MIC_WCD939X_ANA_INIT_308F   UINT16_C(0x308f) /* wcd939x_init_reg &= ~0x01 */
#define TB376FC_MIC_WCD939X_ANA_INIT_30CE   UINT16_C(0x30ce) /* wcd939x_init_reg |= 0x12 */
#define TB376FC_MIC_WCD939X_MICB_2800MV     UINT8_C(0x24) /* (2800 - 1000) / 50 = 36 */
#define TB376FC_MIC_WCD939X_MICB_ENABLE     UINT8_C(0x80) /* wcd939x_enable_micbias (0xcb0): bit7=EN! */
#define TB376FC_MIC_WCD939X_MICB_2800_ON    UINT8_C(0xa4) /* 0x80 | 0x24 */
#define TB376FC_MIC_WCD939X_TX_CH12_MUX_SEL UINT16_C(0x3127) /* [2:0]=ADC1(CH1_AMIC1=1), [5:3]=ADC2(CH2_AMIC3=3) */
#define TB376FC_MIC_WCD939X_TX_CH1_AMIC1    UINT8_C(0x01)
#define TB376FC_MIC_WCD939X_TX_CH2_AMIC3    UINT8_C(0x03) /* adc2_mux_text[3] = CH2_AMIC3 (2 was AMIC2!) */
#define TB376FC_MIC_WCD939X_ANA_INIT_3140   UINT16_C(0x3140) /* wcd939x_init_reg [5:0]=0x15 */
#define TB376FC_MIC_WCD939X_ANA_INIT_3141   UINT16_C(0x3141) /* wcd939x_init_reg [5:0]=0x15 */
#define TB376FC_MIC_WCD939X_ANA_INIT_31DF   UINT16_C(0x31df) /* wcd939x_init_reg [4:0]=0x08 */
#define TB376FC_MIC_WCD939X_ANA_INIT_31E1   UINT16_C(0x31e1) /* wcd939x_init_reg [3:0]=0x04 */
#define TB376FC_MIC_WCD939X_CHIP_ID0        UINT16_C(0x3402)
#define TB376FC_MIC_WCD939X_TX_ANA_MODE_01  UINT16_C(0x3405) /* DIG_SWR_TX_CLK_RATE: 0x00=9.6MHz (wcd939x 0x44d0!) */
#define TB376FC_MIC_WCD939X_ANA_CLK_CTL     UINT16_C(0x3408) /* wcd939x_enable_req: 0x08 | 0x10 = 0x18 */
#define TB376FC_MIC_WCD939X_DIG_CLK_CTL     UINT16_C(0x3409) /* [7:4]=ADC4..1 dig clk EN (0xf0) */
#define TB376FC_MIC_WCD939X_DIG_TX_REQ_12   UINT16_C(0x3410) /* [3:0]=ADC1_LP(3), [7:4]=ADC2_LP(3) -> 0x33! */
#define TB376FC_MIC_WCD939X_DIG_SWR_TX_CLK  UINT16_C(0x3457) /* wcd939x_enable_req: bit1=1, bit0=0 -> 0x02 */
#define TB376FC_MIC_WCD939X_DIG_INIT_345B   UINT16_C(0x345b) /* wcd939x_init_reg |= 0x02 */
#define TB376FC_MIC_WCD939X_DIG_INIT_3581   UINT16_C(0x3581) /* wcd939x_init_reg = 0x05 */
#define TB376FC_MIC_WCD939X_TX_CH1_CTL      TB376FC_MIC_WCD939X_ANA_TX_CH1 /* legacy alias */
#define TB376FC_MIC_WCD939X_TX_CH2_CTL      TB376FC_MIC_WCD939X_ANA_TX_CH2 /* legacy alias */

/* LPASS VA_MACRO (0x07660000) & TX_MACRO (0x06ae0000) verified from lpass_cdc_tx/va_macro_dlkm.ko */
#define TB376FC_MIC_VA_MACRO_BASE           UINT64_C(0x0000000007660000)
#define TB376FC_MIC_VA_MACRO_SIZE           UINT64_C(0x0000000000001000)
#define TB376FC_MIC_TX_MACRO_BASE           UINT64_C(0x0000000006ae0000)
#define TB376FC_MIC_TX_MACRO_SIZE           UINT64_C(0x0000000000001000)

#define TB376FC_MIC_VA_TOP_CFG0             UINT32_C(0x0000) /* DTS fs-gen: 0x01 */
#define TB376FC_MIC_VA_DMIC_CFG             UINT32_C(0x0004) /* DTS fs-gen: 0x03 -> 0x01 */
#define TB376FC_MIC_VA_SWR_CLK_RST          UINT32_C(0x0008) /* CDC_VA_CLK_RST_CTRL_SWR_CONTROL: 2->3->1 */
#define TB376FC_MIC_VA_SWR_CTRL             UINT32_C(0x0080) /* DTS fs-gen: 0x02 */
#define TB376FC_MIC_VA_DMIC_CLK_CTL         UINT32_C(0x0094) /* lpass_cdc 0x3094: clear bit7 (0x80) for SWR_MIC! */
#define TB376FC_MIC_VA_SWR_MIC_CTL0         UINT32_C(0x00d0) /* va_macro_init (0x1a20): mask 0xee = 0xcc */
#define TB376FC_MIC_VA_SWR_MIC_CTL1         UINT32_C(0x00d4) /* va_macro_init (0x1a38): mask 0xee = 0xcc */
#define TB376FC_MIC_VA_SWR_MIC_CTL2         UINT32_C(0x00d8) /* va_macro_init (0x1a50): mask 0xee = 0xcc */
#define TB376FC_MIC_VA_SWR_MIC_CTL          UINT32_C(0x00dc)
#define TB376FC_MIC_VA_INP_MUX_CFG0_BASE    UINT32_C(0x0100) /* + dec * 8 ([3:0]=SMIC, [7:4]=DMIC) */
#define TB376FC_MIC_VA_INP_MUX_CFG1_BASE    UINT32_C(0x0104) /* + dec * 8 ([0]=1 SWR_MIC, 0 DMIC)  */
#define TB376FC_MIC_VA_TX_PATH_CTL_BASE     UINT32_C(0x0400) /* + dec * 0x80 */
#define TB376FC_MIC_VA_TX_PATH_CFG0_BASE    UINT32_C(0x0404) /* + dec * 0x80 (bit7=SWR_MIC, [6:5]=HPF_CF) */
#define TB376FC_MIC_VA_TX_VOL_CTL_BASE      UINT32_C(0x040c) /* + dec * 0x80 (verified va_macro 0x3000) */
#define TB376FC_MIC_VA_TX_PATH_CFG1_BASE    UINT32_C(0x0418) /* + dec * 0x80 (DC_BLK/HPF_EN) */

#define TB376FC_MIC_TX_CLK_MCLK_CTRL        UINT32_C(0x0000) /* CDC_TX_CLK_RST_CTRL_MCLK_CONTROL */
#define TB376FC_MIC_TX_CLK_FS_CNT_CTRL      UINT32_C(0x0004) /* CDC_TX_CLK_RST_CTRL_FS_CNT_CONTROL */
#define TB376FC_MIC_TX_CLK_SWR_CTRL         UINT32_C(0x0008) /* CDC_TX_CLK_RST_CTRL_SWR_CONTROL */
#define TB376FC_MIC_TX_TOP_CFG0             UINT32_C(0x0088)
#define TB376FC_MIC_TX_SWR_MIC_CTL0         UINT32_C(0x00c0)
#define TB376FC_MIC_TX_SWR_MIC_CTL1         UINT32_C(0x00d0)
#define TB376FC_MIC_TX_SWR_MIC_CTL2         UINT32_C(0x00d4)
#define TB376FC_MIC_TX_INP_MUX_CFG0_BASE    UINT32_C(0x0100) /* + dec * 8 ([3:0]=SMIC, [7:4]=DMIC) */
#define TB376FC_MIC_TX_INP_MUX_CFG1_BASE    UINT32_C(0x0104) /* + dec * 8 ([1:0]=1 SWR_MIC!) */
#define TB376FC_MIC_TX_PATH_CTL_BASE        UINT32_C(0x0400) /* + dec * 0x80 */
#define TB376FC_MIC_TX_PATH_CFG0_BASE       UINT32_C(0x0404) /* + dec * 0x80 (bit7=SWR_MIC, [6:5]=HPF_CF!) */
#define TB376FC_MIC_TX_PATH_MUTE_CTL_BASE   UINT32_C(0x0408) /* + dec * 0x80 (mute_stream_dec_unmute: clr bit0!) */
#define TB376FC_MIC_TX_VOL_CTL_BASE         UINT32_C(0x040c) /* + dec * 0x80 (verified tx_macro 0x16cc!) */
#define TB376FC_MIC_TX_PATH_CFG1_BASE       UINT32_C(0x0418) /* + dec * 0x80 (verified tx_macro 0x128c!) */
#define TB376FC_MIC_TX_PATH_SEC2            UINT32_C(0x042c)
/* Exact lpass_cdc_tx_macro_dlkm.ko TX_PATH_CTL bits: [3:0]=PCM_RATE(4=48k), bit4=TX_PGA_MUTE(0x10), bit5=TX_CLK_EN(0x20)! */
#define TB376FC_MIC_TX_PATH_CFG0_SWR_MIC    UINT32_C(0xc0)   /* bit7=1(SWR_MIC, 0=DMIC!) | [6:5]=2(HPF_CF=150Hz) */
#define TB376FC_MIC_TX_DEC_CTL_MUTE         UINT32_C(0x10)
#define TB376FC_MIC_TX_DEC_CTL_CLK_EN       UINT32_C(0x20)
#define TB376FC_MIC_TX_DEC_CTL_48K_MUTED    UINT32_C(0x34)   /* CLK_EN(0x20) | MUTE(0x10) | 48K(0x04) */
#define TB376FC_MIC_TX_DEC_CTL_48K_EN       UINT32_C(0x24)   /* CLK_EN(0x20) | 48K(0x04), UNMUTED!    */
#define TB376FC_MIC_TX_DEC_VOL_DEFAULT      UINT32_C(0x00)   /* Signed 8-bit dB (SOC_SINGLE_S8_TLV -84..+40): 0 dB unity digital (+15 dB PGA total) */
#define TB376FC_MIC_TX_DEC_MUX_SWR_MIC      UINT32_C(0x01)   /* tx_dec0_enum/va_dec0_enum: 1=SWR_MIC */
#define TB376FC_MIC_TX_SMIC_SWR_MIC4        UINT32_C(0x05)   /* tx_smic0_enum [3:0]: 5=SWR_MIC4 (AMIC1) */
#define TB376FC_MIC_TX_SMIC_SWR_MIC5        UINT32_C(0x06)   /* tx_smic0_enum [3:0]: 6=SWR_MIC5 (AMIC3) */

/* ========================================================================== */
/* 3. ADSP SPF TX Capture Graph & GPR v0 Wire Protocol (ACDB + adsp.b39)      */
/* ========================================================================== */

#define TB376FC_MIC_GPR_HDR_BYTES           UINT32_C(24)
#define TB376FC_MIC_GPR_HDR_WORDS           UINT32_C(6)
#define TB376FC_MIC_GPR_MAX_PAYLOAD         UINT32_C(1024)
#define TB376FC_MIC_GPR_MAX_PACKET          UINT32_C(1048)
#define TB376FC_MIC_GPR_DOMAIN_ADSP         UINT8_C(0x02)
#define TB376FC_MIC_GPR_DOMAIN_APPS         UINT8_C(0x03)

/* Dedicated Microphone TX Client GPR Port (demuxed by audio-mux/libTb376fcAudio.a) */
#define TB376FC_MIC_GPR_PORT_APM            UINT32_C(0x00000001)
#define TB376FC_MIC_GPR_PORT_PRM            UINT32_C(0x00000002)
#define TB376FC_MIC_GPR_PORT_MIC_TX_CLIENT  UINT32_C(0x00002002)

/* LPASS_QTB SMMU 32-bit IOVA limit & SID MSW (running.dts msm-audio-ion) */
#define TB376FC_MIC_SMMU_IOVA_32BIT_LIMIT   UINT64_C(0x0000000100000000)
#define TB376FC_MIC_SMMU_PAGE_MASK          UINT64_C(0x0000000000000fff)
#define TB376FC_MIC_SMMU_LPASS_SID_MSW      UINT32_C(1)

/* Built-in Static SPF TX Capture Module IDs & Factory ACDB IDs (QRD_tuna1_acdb_cal.acdb) */
#define TB376FC_MIC_MOD_RD_SH_MEM_EP        UINT32_C(0x07001001)
#define TB376FC_MIC_MOD_PCM_CONVERTER       UINT32_C(0x07001003)
#define TB376FC_MIC_MOD_CODEC_DMA_SOURCE    UINT32_C(0x07001024)

#define TB376FC_MIC_SG_ID_TX_DEV            UINT32_C(0xb0000003) /* ACDB @0x21b096: DIR=1 TX */
#define TB376FC_MIC_SG_ID_TX_STREAM         UINT32_C(0xb000000c) /* ACDB @0x202b2e: RECORD   */
#define TB376FC_MIC_CONT_ID_TX_DEV          UINT32_C(0xe0000003) /* GRAPH_POS=4 GLOBAL_DEV   */
#define TB376FC_MIC_CONT_ID_TX_STREAM       UINT32_C(0xe0000010) /* GRAPH_POS=1 STREAM       */
#define TB376FC_MIC_IID_CODEC_DMA_SRC       UINT32_C(0x000043ad) /* CODEC_DMA_SOURCE (TX-3)  */
#define TB376FC_MIC_IID_PCM_CNV             UINT32_C(0x0000402c) /* PCM_CONVERTER            */
#define TB376FC_MIC_IID_RD_SH_MEM_EP        UINT32_C(0x00004029) /* RD_SH_MEM_EP             */

/* AudioReach APM / PRM / Data Opcodes (silicon-verified on SM8735 adsp.b39) */
#define TB376FC_MIC_APM_CMD_GRAPH_OPEN            UINT32_C(0x01001000)
#define TB376FC_MIC_APM_CMD_GRAPH_PREPARE         UINT32_C(0x01001001)
#define TB376FC_MIC_APM_CMD_GRAPH_START           UINT32_C(0x01001002)
#define TB376FC_MIC_APM_CMD_GRAPH_STOP            UINT32_C(0x01001003)
#define TB376FC_MIC_APM_CMD_GRAPH_CLOSE           UINT32_C(0x01001004)
#define TB376FC_MIC_APM_CMD_GRAPH_FLUSH           UINT32_C(0x01001005)
#define TB376FC_MIC_APM_CMD_SET_CFG               UINT32_C(0x01001006)
#define TB376FC_MIC_APM_CMD_SHMEM_MAP_REGIONS     UINT32_C(0x0100100c)
#define TB376FC_MIC_APM_CMD_SHMEM_UNMAP_REGIONS   UINT32_C(0x0100100d)
#define TB376FC_MIC_SHMEM_PROP_OFFSET_MODE        UINT32_C(4)
#define TB376FC_MIC_PRM_CMD_REQUEST_HW_RSC        UINT32_C(0x0100100f)
#define TB376FC_MIC_PRM_CMD_RELEASE_HW_RSC        UINT32_C(0x01001010)
#define TB376FC_MIC_APM_CMD_GET_SPF_STATE         UINT32_C(0x01001021)

#define TB376FC_MIC_APM_RSP_SHMEM_MAP_REGIONS     UINT32_C(0x02001001)
#define TB376FC_MIC_PRM_RSP_REQUEST_HW_RSC        UINT32_C(0x02001002)
#define TB376FC_MIC_PRM_RSP_RELEASE_HW_RSC        UINT32_C(0x02001003)
#define TB376FC_MIC_GPR_IBASIC_RSP_RESULT         UINT32_C(0x02001005)
#define TB376FC_MIC_APM_RSP_GET_SPF_STATE         UINT32_C(0x02001007)

/* Read Shared Memory Endpoint Data Commands & Responses (TX Capture) */
#define TB376FC_MIC_DATA_CMD_RD_SH_MEM_DATA_V2    UINT32_C(0x0400100b)
#define TB376FC_MIC_DATA_RSP_RD_SH_MEM_DONE_V2    UINT32_C(0x05001005)
#define TB376FC_MIC_DATA_RSP_RD_SH_MEM_DONE_V1    UINT32_C(0x05001001)
#define TB376FC_MIC_DATA_EVT_RD_SH_MEM_MEDIA_FMT  UINT32_C(0x06001000)
#define TB376FC_MIC_DATA_EVT_GENERIC              UINT32_C(0x03001002)

/* AudioReach Parameter IDs */
#define TB376FC_MIC_APM_PARAM_CONTAINER_LIST      UINT32_C(0x08001000)
#define TB376FC_MIC_APM_PARAM_SUB_GRAPH_LIST      UINT32_C(0x08001001)
#define TB376FC_MIC_APM_PARAM_MODULE_LIST         UINT32_C(0x08001002)
#define TB376FC_MIC_APM_PARAM_MODULE_PROP         UINT32_C(0x08001003)
#define TB376FC_MIC_APM_PARAM_MODULE_CONN         UINT32_C(0x08001004)
#define TB376FC_MIC_APM_PARAM_SUB_GRAPH_ID_LIST   UINT32_C(0x08001005)
#define TB376FC_MIC_PARAM_PCM_OUTPUT_FMT_CFG      UINT32_C(0x08001008)
#define TB376FC_MIC_PARAM_RD_EP_CLIENT_CFG        UINT32_C(0x08001007) /* PARAM_ID_RD_SH_MEM_CFG (factory ACDB 0x4029!) */
#define TB376FC_MIC_APM_PROP_PERF_MODE            UINT32_C(0x0800100e)
#define TB376FC_MIC_APM_PROP_DIRECTION            UINT32_C(0x0800100f)
#define TB376FC_MIC_APM_PROP_SCENARIO_ID          UINT32_C(0x08001010)
#define TB376FC_MIC_CONT_PROP_CAPABILITY_ID       UINT32_C(0x08001011)
#define TB376FC_MIC_CONT_PROP_GRAPH_POS           UINT32_C(0x08001012)
#define TB376FC_MIC_CONT_PROP_STACK_SIZE          UINT32_C(0x08001013)
#define TB376FC_MIC_CONT_PROP_PROC_DOMAIN         UINT32_C(0x08001014)
#define TB376FC_MIC_MOD_PROP_PORT_INFO            UINT32_C(0x08001015)
#define TB376FC_MIC_PARAM_HW_EP_MF_CFG            UINT32_C(0x08001017)
#define TB376FC_MIC_PARAM_HW_EP_FRAME_SIZE        UINT32_C(0x08001018)
#define TB376FC_MIC_PARAM_PCM_CNV_CFG             UINT32_C(0x0800101f)
#define TB376FC_MIC_PRM_PARAM_RSC_LPASS_CORE      UINT32_C(0x0800102b)
#define TB376FC_MIC_PRM_PARAM_RSC_AUDIO_HW_CLK    UINT32_C(0x0800102c)
#define TB376FC_MIC_PRM_PARAM_RSC_HW_CORE         UINT32_C(0x08001032)
#define TB376FC_MIC_PRM_PARAM_RSC_HW_CORE_V2      UINT32_C(0x08001a6e) /* Verified PRM LPASS HW core vote */
#define TB376FC_MIC_PRM_HW_CORE_LPASS_CORE        UINT32_C(1) /* wcd9xxx_dlkm.ko 0x9 -> 1 */
#define TB376FC_MIC_PRM_HW_CORE_LPASS_AUDIO       UINT32_C(2) /* wcd9xxx_dlkm.ko 0xb -> 2 */
#define TB376FC_MIC_PARAM_CODEC_DMA_INTF_CFG      UINT32_C(0x08001063)
#define TB376FC_MIC_CONT_PROP_FRAME_SIZE          UINT32_C(0x080010cb)
#define TB376FC_MIC_CONT_PROP_HEAP_ID             UINT32_C(0x08001174)
#define TB376FC_MIC_PARAM_HW_EP_POWER_MODE        UINT32_C(0x08001176)
#define TB376FC_MIC_PARAM_HW_EP_DMA_DATA_ALIGN    UINT32_C(0x08001233)
#define TB376FC_MIC_CONT_PROP_THREAD_PRIO         UINT32_C(0x0800124d)
#define TB376FC_MIC_PARAM_HW_EP_SRC_CH_MAP        UINT32_C(0x080013d5)
#define TB376FC_MIC_PARAM_HW_EP_AUX_1A72          UINT32_C(0x08001a72)
#define TB376FC_MIC_PARAM_HW_EP_AUX_1A78          UINT32_C(0x08001a78)

#define TB376FC_MIC_DATA_FMT_FIXED_POINT          UINT32_C(1)
#define TB376FC_MIC_MEDIA_FMT_ID_PCM              UINT32_C(0x09001000)
#define TB376FC_MIC_CONT_CAP_CD                   UINT32_C(0x0b001001)

/* Verified LPAIF & Clock IDs (exact QRD_tuna1_acdb_cal.acdb 0x43ad & 0x43b0!) */
#define TB376FC_MIC_LPAIF_TYPE_RXTX               UINT32_C(1)
#define TB376FC_MIC_LPAIF_TYPE_VA                 UINT32_C(3)
#define TB376FC_MIC_CODEC_DMA_RXTX_TX3_INTF       UINT32_C(4) /* Factory ACDB 0x43ad: [1, 4, 0x6] */
#define TB376FC_MIC_CODEC_DMA_VA_TX0_INTF         UINT32_C(1) /* Factory ACDB 0x43b0: [3, 1, 0x3] */
#define TB376FC_MIC_CLK_ID_VA_CORE                UINT32_C(0x00000307) /* 19.2 MHz */
#define TB376FC_MIC_CLK_ID_TX_CORE                UINT32_C(0x0000030c) /* 19.2 MHz */
#define TB376FC_MIC_CLK_ID_RX_TX_CORE             UINT32_C(0x00000312) /* 19.2 MHz (running.dts rx_tx_core_clk) */
#define TB376FC_MIC_CORE_CLK_HZ                   UINT32_C(19200000)
#define TB376FC_MIC_CLK_ATTR_COUPLE_NO            UINT32_C(1)

/* ========================================================================== */
/* 4. Capture Stream, 24A446 IOAudio2Device & 24 MHz ZeroTimeStamp Constants  */
/* ========================================================================== */

#define TB376FC_MIC_SAMPLE_RATE_HZ                UINT32_C(48000)
#define TB376FC_MIC_CHANNELS_QUAD                 UINT32_C(4)
#define TB376FC_MIC_CHANNELS_STEREO               UINT32_C(2)
#define TB376FC_MIC_CHANNELS_MONO                 UINT32_C(1)
#define TB376FC_MIC_FRAME_BYTES_S32_4CH           UINT32_C(16)     /* 4 ch * 4 B */
#define TB376FC_MIC_FRAME_BYTES_S16_4CH           UINT32_C(8)      /* 4 ch * 2 B */
#define TB376FC_MIC_FRAME_BYTES_S32_2CH           UINT32_C(8)      /* 2 ch * 4 B */
#define TB376FC_MIC_FRAME_BYTES_S16_2CH           UINT32_C(4)      /* 2 ch * 2 B */
#define TB376FC_MIC_PERIOD_FRAMES                 UINT32_C(480)    /* 10 ms @ 48 kHz */
#define TB376FC_MIC_PERIOD_BYTES_S32_4CH          UINT32_C(7680)   /* 480 * 16 B */
#define TB376FC_MIC_PERIOD_BYTES_S16_4CH          UINT32_C(3840)   /* 480 * 8 B */
#define TB376FC_MIC_PERIOD_BYTES_S32              UINT32_C(3840)   /* 480 * 8 B */
#define TB376FC_MIC_PERIOD_BYTES_S16              UINT32_C(1920)   /* 480 * 4 B */
#define TB376FC_MIC_DMA_SLOTS                     UINT32_C(8)      /* 8 * 10 ms = 80 ms ring */
#define TB376FC_MIC_DMA_RING_BYTES                UINT32_C(65536)  /* 64 KiB page-aligned */
#define TB376FC_MIC_PREPOST_SLOTS                 UINT32_C(4)      /* 4 queued RD buffers */

/* 24A446 IOAudio2Device Capture Geometry (J820AP AID2029 "Digital Mic", 4-ch @ 48 kHz) */
#define TB376FC_MIC_IOAUDIO2_DEV_SIZE             UINT32_C(0xe8)
#define TB376FC_MIC_IOAUDIO2_DEV_SLOTS            UINT32_C(197)
#define TB376FC_MIC_IO_BUFFER_FRAMES              UINT32_C(15360)  /* 32 * 480 = 320 ms */
#define TB376FC_MIC_IO_BUFFER_BYTES               UINT32_C(122880) /* 15360 * 8 B = 30 * 4096 B */
#define TB376FC_MIC_IO_BUFFER_BYTES_4CH           UINT32_C(245760) /* 15360 * 16 B = 60 * 4096 B */
#define TB376FC_MIC_INPUT_SAFETY_OFFSET           UINT32_C(960)    /* 20 ms */
#define TB376FC_MIC_INPUT_LATENCY                 UINT32_C(1440)   /* 30 ms */
#define TB376FC_MIC_TERMINAL_MICROPHONE           UINT32_C(0x6d696320) /* 'mic ' */
#define TB376FC_MIC_TRANSPORT_BUILTIN             UINT32_C(0x626c746e) /* 'bltn' */
#define TB376FC_MIC_SCOPE_INPUT                   UINT32_C(0x696e7074) /* 'inpt' */
#define TB376FC_MIC_DSRC_IMI1                     UINT32_C(0x696d6931) /* 'imi1' */
#define TB376FC_MIC_DSRC_IMI2                     UINT32_C(0x696d6932) /* 'imi2' */
#define TB376FC_MIC_DSRC_IMI3                     UINT32_C(0x696d6933) /* 'imi3' */
#define TB376FC_MIC_DSRC_IMI4                     UINT32_C(0x696d6934) /* 'imi4' */
#define TB376FC_MIC_DSRC_MAX_COUNT                UINT32_C(4)
#define TB376FC_MIC_RATE_48K_Q32_32               (UINT64_C(48000) << 32)
#define TB376FC_MIC_RATE_48K_IEEE_F64             UINT64_C(0x40e7700000000000)
#define TB376FC_MIC_GAIN_MIN_DB_Q32_32            UINT64_C(0xffffffe200000000) /* -30.0 dB Q32.32 */
#define TB376FC_MIC_GAIN_STEP_DB_Q32_32           UINT64_C(0x000000004ccccccd) /* +0.3 dB/step */
#define TB376FC_MIC_DEFAULT_GAIN_PCT              UINT32_C(100)
#define TB376FC_MIC_Q15_UNITY                     UINT32_C(32768)
#define TB376FC_MIC_ENGINE_STATUS_BYTES           UINT32_C(40)
#define TB376FC_MIC_TICKS_PER_FRAME_24M           UINT64_C(500) /* 24,000,000 / 48,000 */
#define TB376FC_MIC_TICKS_PER_FRAME_19M2          UINT64_C(400) /* 19,200,000 / 48,000 */

typedef enum Tb376fcMicSpfState {
    TB376FC_MIC_SPF_IDLE         = 0,
    TB376FC_MIC_SPF_READY        = 1,
    TB376FC_MIC_SPF_CLK_READY    = 2,
    TB376FC_MIC_SPF_SHMEM_MAPPED = 3,
    TB376FC_MIC_SPF_OPENED       = 4,
    TB376FC_MIC_SPF_CONFIGURED   = 5,
    TB376FC_MIC_SPF_PREPARED     = 6,
    TB376FC_MIC_SPF_STARTED      = 7,
    TB376FC_MIC_SPF_STOPPED      = 8
} Tb376fcMicSpfState;

/* ========================================================================== */
/* 5. Data Structures                                                         */
/* ========================================================================== */

typedef struct Tb376fcMicHwOps {
    void *ctx;
    int (*read32)(void *ctx, uint64_t pa, uint32_t *out_val);
    int (*write32)(void *ctx, uint64_t pa, uint32_t val);
    void (*dsb)(void *ctx);
    void (*udelay)(void *ctx, uint32_t usec);
} Tb376fcMicHwOps;

typedef struct Tb376fcMicGprOps {
    void *ctx;
    bool (*is_ready)(void *ctx);
    int (*send)(void *ctx, const void *pkt, uint32_t len);
    int (*recv)(void *ctx, void *out_buf, uint32_t out_cap, uint32_t *out_len);
    void (*udelay)(void *ctx, uint32_t usec);
} Tb376fcMicGprOps;

typedef struct Tb376fcMicCodecRoProbe {
    bool tlmm_wcd_rst_ok;
    bool tlmm_tx_swr_ok;
    bool lpi_tx_swr_ok;
    bool swr2_ok;
    bool va_macro_ok;
    bool tx_macro_ok;
    bool wcd_tx_slave_found;
    uint8_t wcd_tx_dev_num;
    uint32_t tlmm_wcd_rst_cfg;
    uint32_t tlmm_tx_swr_cfg;
    uint32_t lpi_swr_clk_cfg;
    uint32_t swr2_hw_version;
    uint32_t swr2_master_id;
    uint32_t swr2_enum_cfg;
    uint32_t va_top_cfg0;
    uint32_t tx_top_cfg0;
    uint64_t wcd_tx_dev_id48;
} Tb376fcMicCodecRoProbe;

typedef struct Tb376fcMicCodecState {
    bool initialized;
    bool swr_enumerated;
    bool micbias_on;
    bool adcs_enabled;
    bool macros_enabled;
    Tb376fcMicRoute route;
    uint8_t wcd_dev_num;
    uint8_t wcd_chip_id0;
    uint8_t next_cmd_id;
    uint8_t first_slv_dev;
    uint32_t swr_hw_version;
    uint32_t swr_bus_status;
    uint32_t swr_comp_cfg;
    uint32_t swr_mcp_bus_ctrl;
    uint32_t swr_int_status;
    uint32_t swr_slv_status_1090;
    uint32_t swr_enum_cfg_val;
    uint32_t lpi_clk_cfg;
    uint32_t tlmm_rst_io;
    uint32_t tlmm_150_cfg;
    uint32_t tlmm_138_cfg;
    uint32_t tlmm_139_cfg;
    uint32_t tx_dec2_ctl_rb;
    uint32_t first_slv_id1;
    uint32_t first_slv_id2;
    uint32_t swr_writes;
    uint32_t swr_reads;
    uint32_t blocked_speaker_attempts;
    uint8_t swr_bank_before;
    uint8_t swr_bank_after;
    uint8_t wcd_r10_rb;
    uint8_t wcd_micb1_rb;
    uint8_t wcd_dp1_stat;
    uint8_t wcd_dp1_chen;
    uint8_t wcd_dp1_lane;
    uint8_t wcd_micb3_rb;
    uint32_t swr_m3_ctrl;
    uint32_t swr_m3_b3;
    uint32_t swr_m3_lane;
    uint32_t tx_dec2_cfg0_rb;
    uint32_t va_r94_rb;
} Tb376fcMicCodecState;

typedef struct Tb376fcMicGprHdr {
    uint8_t version;
    uint8_t hdr_words;
    uint32_t pkt_bytes;
    uint8_t dst_domain;
    uint8_t src_domain;
    uint32_t src_port;
    uint32_t dst_port;
    uint32_t token;
    uint32_t opcode;
} Tb376fcMicGprHdr;

typedef struct Tb376fcMicRdDoneInfo {
    uint32_t token;
    uint32_t status;
    uint32_t buf_addr_lsw;
    uint32_t buf_addr_msw;
    uint32_t mem_map_handle;
    uint32_t actual_data_size;
    uint32_t offset;
    uint64_t timestamp_us;
    uint32_t flags;
} Tb376fcMicRdDoneInfo;

typedef struct Tb376fcMicSpfSession {
    Tb376fcMicGprOps ops;
    Tb376fcMicSpfState state;
    Tb376fcMicRoute route;
    Tb376fcMicPcmFormat dma_fmt;
    uint32_t apm_port;
    uint32_t prm_port;
    uint32_t client_port;
    uint32_t next_token;
    uint32_t mem_map_handle;
    uint32_t dma_iova32;
    uint32_t dma_bytes;
    uint32_t shm_addr_msw;
    uint32_t posted_buffers;
    uint32_t completed_buffers;
    uint32_t dma_errors;
    uint32_t tx_pkts;
    uint32_t rx_pkts;
    uint32_t last_rx_opcode;
    uint32_t last_rx_status;
    bool va_clk_voted;
    bool tx_clk_voted;
    bool rx_tx_clk_voted;
    bool hw_core_a6e_voted;
    bool lpass_core_voted;
    bool hw_core1_voted;
    bool hw_core2_voted;
    bool graph_dev_opened;
    int (*post_clk_hook)(void *ctx);
    void *post_clk_ctx;
} Tb376fcMicSpfSession;

/* Exact 40-byte 24A446 IOAudio2EngineStatus layout (verified vs IOAudio2Family) */
typedef struct Tb376fcMicIoAudio2EngineStatus {
    uint64_t sample_time;
    uint64_t host_time;
    uint64_t seed;
    uint64_t input_position;
    uint64_t output_position;
} Tb376fcMicIoAudio2EngineStatus;

typedef struct Tb376fcMicPcmRing {
    uint8_t *buf;
    uint32_t capacity_frames;
    uint32_t frame_bytes;
    uint64_t hw_write_cursor;
    uint64_t total_frames_written;
} Tb376fcMicPcmRing;

typedef struct Tb376fcMicGainState {
    uint32_t current_gain_q15;
    uint32_t target_gain_q15;
    uint32_t ramp_step_q15;
    bool muted;
    bool dc_block_enable; /* 1-pole pure-integer DC blocker (fc ~7.5 Hz @ 48 kHz) */
    bool dc_seeded;
    int64_t dc_est_q8[4]; /* Q39.8 per-channel DC estimator (zero-pop seeded on sample 0) */
} Tb376fcMicGainState;

typedef struct Tb376fcMicPcmStats {
    uint32_t frames;
    uint32_t nonzero_frames;
    uint32_t peak_abs;
    uint32_t rms_abs;
    int32_t dc_mean_ch0;
    int32_t dc_mean_ch1;
    uint32_t clipped_samples;
    bool ambient_detected;
} Tb376fcMicPcmStats;

/* ========================================================================== */
/* 6. Weak Audio-Mux Hooks (overridden strongly by Tb376fcAudio)           */
/* ========================================================================== */

bool tb376fc_audio_mux_is_ready(void);
int tb376fc_audio_gpr_tx_send(const void *gpr_pkt, uint32_t pkt_len);
int tb376fc_audio_gpr_tx_recv(void *out_buf, uint32_t out_cap, uint32_t *out_len);
int tb376fc_audio_lpass_smmu_map_dma(uint64_t pa, uint32_t bytes, uint32_t *out_iova);
int tb376fc_audio_lpass_smmu_unmap_dma(uint32_t iova, uint32_t bytes);

/* ========================================================================== */
/* 7. Core Safety, Codec/SWR2, SPF TX, DSP/PLL & Runtime Public APIs          */
/* ========================================================================== */

bool tb376fc_mic_is_forbidden_pa(uint64_t pa, uint64_t size);
bool tb376fc_mic_is_forbidden_speaker_pa(uint64_t pa, uint64_t size);
void tb376fc_mic_volatile_zero(void *dst, size_t bytes);
Tb376fcMicMode tb376fc_mic_resolve_boot_mode(bool probe_arg, uint32_t active_arg);

/* Codec / SWR2 / VA-TX Macro API */
int tb376fc_mic_codec_ro_probe(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicCodecRoProbe *out_probe);
int tb376fc_mic_swr2_write_reg(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicCodecState *st,
    uint8_t dev_num,
    uint16_t reg_addr,
    uint8_t val);
int tb376fc_mic_swr2_read_reg(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicCodecState *st,
    uint8_t dev_num,
    uint16_t reg_addr,
    uint8_t *out_val);
int tb376fc_mic_codec_setup(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicRoute route,
    bool allow_writes,
    Tb376fcMicCodecState *out_state);
int tb376fc_mic_codec_teardown(
    const Tb376fcMicHwOps *ops,
    Tb376fcMicCodecState *st);

/* GPR v0 & ADSP SPF TX Capture Protocol API */
int tb376fc_mic_gpr_encode(
    const Tb376fcMicGprHdr *hdr,
    const void *payload,
    uint32_t payload_len,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_total);
int tb376fc_mic_gpr_decode(
    const void *pkt,
    size_t pkt_len,
    Tb376fcMicGprHdr *out_hdr,
    const uint8_t **out_payload,
    uint32_t *out_payload_len);
int tb376fc_mic_spf_build_get_state(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_mic_spf_parse_state_rsp(
    const void *pkt,
    size_t pkt_len,
    uint32_t *out_state);
int tb376fc_mic_spf_build_prm_lpass_core(
    uint32_t prm_port,
    uint32_t src_port,
    uint32_t token,
    bool enable,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_mic_spf_build_prm_clk_req(
    uint32_t prm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t clk_id,
    uint32_t freq_hz,
    bool enable,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_mic_spf_build_shmem_map(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint64_t iova32,
    uint32_t shm_addr_msw,
    uint32_t size_bytes,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_mic_spf_parse_shmem_map_rsp(
    const void *pkt,
    size_t pkt_len,
    uint32_t *out_handle);
int tb376fc_mic_spf_build_shmem_unmap(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t mem_map_handle,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_mic_spf_build_graph_open_dev(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_mic_spf_build_graph_open_stream(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_mic_spf_build_set_cfg(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    Tb376fcMicRoute route,
    Tb376fcMicPcmFormat out_fmt,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_mic_spf_build_graph_cmd(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t opcode,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_mic_spf_build_rd_shmem_v2(
    uint32_t src_port,
    uint32_t dst_ep_port,
    uint32_t token,
    uint32_t mem_map_handle,
    uint64_t buf_iova32,
    uint32_t buf_addr_msw,
    uint32_t buf_bytes,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);
int tb376fc_mic_spf_parse_rd_done_v2(
    const void *pkt,
    size_t pkt_len,
    uint32_t expected_handle,
    uint32_t max_buf_bytes,
    Tb376fcMicRdDoneInfo *out_info);
int tb376fc_mic_spf_parse_basic_rsp(
    const void *pkt,
    size_t pkt_len,
    uint32_t *out_cmd_opcode,
    uint32_t *out_status);

int tb376fc_mic_spf_session_init(
    Tb376fcMicSpfSession *sess,
    const Tb376fcMicGprOps *ops,
    Tb376fcMicRoute route,
    Tb376fcMicPcmFormat dma_fmt);
int tb376fc_mic_spf_session_open_and_start(
    Tb376fcMicSpfSession *sess,
    uint32_t dma_iova32,
    uint32_t dma_bytes,
    uint32_t poll_iters,
    uint32_t poll_delay_us);
int tb376fc_mic_spf_session_post_rx_buf(
    Tb376fcMicSpfSession *sess,
    uint32_t dma_offset_bytes,
    uint32_t buf_bytes,
    uint32_t *out_token);
int tb376fc_mic_spf_session_poll_rx_done(
    Tb376fcMicSpfSession *sess,
    Tb376fcMicRdDoneInfo *out_done,
    bool *out_got_done);
int tb376fc_mic_spf_session_stop_and_close(
    Tb376fcMicSpfSession *sess,
    uint32_t poll_iters,
    uint32_t poll_delay_us);

/* Capture DSP, PCM Analysis, Input Ring Producer & 24 MHz ZeroTimeStamp PLL */
uint32_t tb376fc_mic_gain_pct_to_q15(uint32_t gain_pct);
void tb376fc_mic_gain_init(Tb376fcMicGainState *gs, uint32_t gain_pct, bool muted);
int tb376fc_mic_convert_pcm(
    Tb376fcMicGainState *gs,
    const void *src_pcm,
    Tb376fcMicPcmFormat src_fmt,
    void *dst_pcm,
    Tb376fcMicPcmFormat dst_fmt,
    uint32_t frames);
int tb376fc_mic_analyze_pcm(
    const void *pcm,
    Tb376fcMicPcmFormat fmt,
    uint32_t frames,
    Tb376fcMicPcmStats *out_stats);
int tb376fc_mic_ring_init(
    Tb376fcMicPcmRing *ring,
    uint8_t *buf,
    uint32_t capacity_frames,
    uint32_t frame_bytes);
int tb376fc_mic_ring_reconfig(
    Tb376fcMicPcmRing *ring,
    uint32_t new_frame_bytes,
    size_t backing_bytes);
uint32_t tb376fc_mic_ioa2_produce_period(
    Tb376fcMicPcmRing *ring,
    volatile Tb376fcMicIoAudio2EngineStatus *opt_status,
    const void *src_pcm,
    uint32_t period_frames,
    uint64_t *io_nonzero_frames);
void tb376fc_mic_zero_ts_reset(
    volatile Tb376fcMicIoAudio2EngineStatus *st,
    uint64_t anchor_host_time,
    uint64_t seed);
bool tb376fc_mic_zero_ts_advance_pll(
    volatile Tb376fcMicIoAudio2EngineStatus *st,
    uint64_t hw_captured_frames,
    uint64_t now_host_time,
    uint64_t io_buf_frames,
    uint64_t seed,
    uint64_t *io_anchor_host_time,
    uint64_t *io_last_host_time,
    uint64_t *io_last_wrap_index,
    uint64_t *io_pending_obs_time,
    uint64_t ticks_per_frame);

/* ========================================================================== */
/* 8. Exported Kernel Entrypoints & Telemetry Globals                         */
/* ========================================================================== */

extern volatile int32_t  tb376fc_mic_status;
extern volatile uint64_t tb376fc_mic_frames_rx;
extern volatile uint64_t tb376fc_mic_nonzero_frames;
extern volatile uint32_t tb376fc_mic_peak_abs;
extern volatile uint32_t tb376fc_mic_swr_enumerated;
extern volatile uint32_t tb376fc_mic_dma_errors;
extern volatile uint32_t tb376fc_mic_speaker_writes_must_be_zero;

int tb376fc_mic_probe(void);
int tb376fc_mic_start(void);
int tb376fc_mic_stop(void);
bool tb376fc_mic_is_active(void);
bool tb376fc_mic_ensure_ioaudio2_registered(void);

static inline bool tb376fc_mic_should_hold_rpmh(
    bool engine_wanted,
    bool live_active,
    uint32_t in_flight_slots) {
    return engine_wanted || live_active || (in_flight_slots > 0u);
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_MIC_H */
