/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e)
 *
 * Section B — microSD (`sdhc_2@0x08804000`, `qcom,sdhci-msm-v5`) Driver,
 * Read-Only Hardware Probe, SD/SDHC/SDXC Protocol Engine, & Partition Parser.
 *
 * Binary-verified SM8735P hardware ground truth:
 *   - `running.dts:8204..8258`: `sdhc_2: sdhci@8804000` (`reg = <0x8804000 0x1000>`,
 *     `compatible = "qcom,sdhci-msm-v5"`, `bus-width = <4>`, `no-sdio`, `no-mmc`,
 *     `cd-gpios = <&tlmm 39 0>` (`GPIO_ACTIVE_HIGH`, `bias-pull-up`), `vdd = ldob13`,
 *     `vdd-io = ldob23`, `clocks = <gcc 0x6f>, <gcc 0x70>`, `resets = <gcc 0x12>`).
 *   - `cmd-db.txt`: `ldob13 = 0x42400`, `ldob23 = 0x42d00`;
 *     FORBIDDEN shared rails: `ldob2 = 0x40500`, `ldob4 = 0x40e00`, `mxc.lvl = 0x300a0`.
 *   - `gcc-tuna.ko` (base `0x00100000`):
 *       `GCC_SDCC2_BCR           = 0x14000` (reset id `0x12`, bit 0)
 *       `GCC_SDCC2_APPS_CBCR     = 0x14004` (clk id `0x70`, en bit 0, CLK_OFF bit 31)
 *       `GCC_SDCC2_AHB_CBCR      = 0x14014` (clk id `0x6f`, en bit 0, CLK_OFF bit 31)
 *       `GCC_SDCC2_APPS_CMD_RCGR = 0x1401c` (`CFG=0x14020`, `M=0x14024`, `N=0x14028`,
 *         `D=0x1402c`, `mnd_width=8`, `hid_width=5`, `parent_map_8`:
 *         `bi_tcxo->cfg 0`, `gpll0_out_even->cfg 6`, `gpll9_out_main->cfg 2`).
 *   - `pinctrl-tuna.ko` (TLMM safe tile `0x0f100000`, NEVER map `0x0f000000..0x0f100000`):
 *       GPIO 39 (`0x0f127000`, CD), GPIO 48 (`0x0f130000`, DATA), GPIO 49 (`0x0f131000`, DATA),
 *       GPIO 51 (`0x0f133000`, CMD), GPIO 62 (`0x0f13e000`, CLK), GPIO 63 (`0x0f13f000`, DATA),
 *       GPIO 120 (`0x0f178000`, DATA); all SDC2 alt functions = mux 1.
 *   - `sdhci-msm.ko`: `sdhci_msm_v5_offset` vendor register table (`0x200..0x388`).
 *
 * Pure freestanding ISO C11 `-pedantic` + C++17 integer header (0 FP/SIMD, 0 libc builtins).
 */
#ifndef TB376FC_SDCARD_H
#define TB376FC_SDCARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Error Codes & Staged Boot-Arg Modes (`tb376fc-sdcard=0|1|2|3`)
 * ============================================================================ */
#define TB376FC_SD_OK                        0
#define TB376FC_SD_ERR_ARG                 (-1)
#define TB376FC_SD_ERR_DISABLED            (-2)
#define TB376FC_SD_ERR_FORBIDDEN_PA        (-3)
#define TB376FC_SD_ERR_FORBIDDEN_RAIL      (-4)
#define TB376FC_SD_ERR_FORBIDDEN_GPIO      (-5)
#define TB376FC_SD_ERR_MMIO                (-6)
#define TB376FC_SD_ERR_NO_CARD             (-7)
#define TB376FC_SD_ERR_CLOCK_OFF           (-8)
#define TB376FC_SD_ERR_CLOCK_TIMEOUT       (-9)
#define TB376FC_SD_ERR_RPMH               (-10)
#define TB376FC_SD_ERR_RESET_TIMEOUT      (-11)
#define TB376FC_SD_ERR_CMD_TIMEOUT        (-12)
#define TB376FC_SD_ERR_CMD_CRC            (-13)
#define TB376FC_SD_ERR_CMD_ERR            (-14)
#define TB376FC_SD_ERR_DATA_TIMEOUT       (-15)
#define TB376FC_SD_ERR_DATA_CRC           (-16)
#define TB376FC_SD_ERR_CARD_UNUSABLE      (-17)
#define TB376FC_SD_ERR_RANGE              (-18)
#define TB376FC_SD_ERR_PARSE              (-19)
#define TB376FC_SD_ERR_NOMEM              (-20)
#define TB376FC_SD_ERR_READ_ONLY          (-21)
#define TB376FC_SD_ERR_BUSY_TIMEOUT       (-22)
#define TB376FC_SD_ERR_SUSPENDED          (-23)

typedef enum Tb376fcSdBootMode {
    TB376FC_SD_MODE_OFF       = 0,  /* Default: 100% INERT (0 MMIO, 0 threads, 0 allocs) */
    TB376FC_SD_MODE_RO_PROBE  = 1,  /* 100% RO probe: GPIO 39 + GCC + clock-gated SDHC2 */
    TB376FC_SD_MODE_ACTIVE_RO = 2,  /* Active init + Read-Only IOBlockStorageDevice (Files safe) */
    TB376FC_SD_MODE_ACTIVE_RW = 3   /* Active init + Full RW IOBlockStorageDevice (honors -ro=1) */
} Tb376fcSdBootMode;
#define TB376FC_SD_MODE_ACTIVE TB376FC_SD_MODE_ACTIVE_RO

typedef enum Tb376fcSdClkFreq {
    TB376FC_SD_CLK_400KHZ    = 0,  /* 400 kHz card identification (bi_tcxo) */
    TB376FC_SD_CLK_25MHZ     = 1,  /* 25 MHz Default Speed (gpll0_out_even) */
    TB376FC_SD_CLK_37_5MHZ   = 2,  /* 37.5 MHz intermediate (gpll0_out_even) */
    TB376FC_SD_CLK_50MHZ     = 3,  /* 50 MHz High Speed (gpll0_out_even) */
    TB376FC_SD_CLK_100MHZ    = 4,  /* 100 MHz SDR50/DDR50 (gpll0_out_even) */
    TB376FC_SD_CLK_202MHZ    = 5   /* 202 MHz SDR104 (gpll9_out_main) */
} Tb376fcSdClkFreq;

typedef enum Tb376fcSdInitStage {
    TB376FC_SD_STAGE_NONE         = 0,
    TB376FC_SD_STAGE_CD_CHECK     = 1,
    TB376FC_SD_STAGE_RAILS_ON     = 2,
    TB376FC_SD_STAGE_PINS_ON      = 3,
    TB376FC_SD_STAGE_CLOCKS_ON    = 4,
    TB376FC_SD_STAGE_HOST_RESET   = 5,
    TB376FC_SD_STAGE_CMD0_CMD8    = 6,
    TB376FC_SD_STAGE_ACMD41_READY = 7,
    TB376FC_SD_STAGE_CID_RCA_CSD  = 8,
    TB376FC_SD_STAGE_SELECTED     = 9,
    TB376FC_SD_STAGE_SCR_BUSWIDTH = 10,
    TB376FC_SD_STAGE_READY        = 11
} Tb376fcSdInitStage;

/* ============================================================================
 * Absolute Hardware Safety Constants & Forbidden Physical Address Ranges
 * ============================================================================ */
#define TB376FC_SD_PA_MIN                    UINT64_C(0x00100000)
#define TB376FC_SD_PA_36BIT_LIMIT            UINT64_C(0x1000000000)

/* Forbidden TLMM gap (NEVER map 0x0f000000..0x0f100000!) */
#define TB376FC_SD_TLMM_FORBID_BASE          UINT64_C(0x0f000000)
#define TB376FC_SD_TLMM_FORBID_END           UINT64_C(0x0f100000)
#define TB376FC_SD_TLMM_SAFE_BASE            UINT64_C(0x0f100000)
#define TB376FC_SD_TLMM_GPIO_STRIDE          UINT64_C(0x00001000)

/* Forbidden SPMI write aperture */
#define TB376FC_SD_SPMI_WR_FORBID_BASE       UINT64_C(0x0c500000)
#define TB376FC_SD_SPMI_WR_FORBID_END        UINT64_C(0x0c900000)

/* Forbidden DRAM carveouts (TZ/QTEE/CamFW/disp_rdump+splash/high-tail) */
#define TB376FC_SD_FORBID_TZ0_BASE           UINT64_C(0x80000000)
#define TB376FC_SD_FORBID_TZ0_END            UINT64_C(0x81300000)
#define TB376FC_SD_FORBID_TZ1_BASE           UINT64_C(0x81c00000)
#define TB376FC_SD_FORBID_TZ1_END            UINT64_C(0x82800000)
#define TB376FC_SD_FORBID_CAMFW_BASE         UINT64_C(0x94e00000)
#define TB376FC_SD_FORBID_CAMFW_END          UINT64_C(0x9cf00000)
#define TB376FC_SD_FORBID_TZ2_BASE           UINT64_C(0xd8000000)
#define TB376FC_SD_FORBID_TZ2_END            UINT64_C(0xd8600000)
#define TB376FC_SD_FORBID_TZ3_BASE           UINT64_C(0xf3800000)
#define TB376FC_SD_FORBID_TZ3_END            UINT64_C(0xfc800000)
#define TB376FC_SD_FORBID_RDUMP_BASE         UINT64_C(0xfc800000)
#define TB376FC_SD_FORBID_RDUMP_END          UINT64_C(0xff400000)
#define TB376FC_SD_FORBID_TZ4_BASE           UINT64_C(0xff800000)
#define TB376FC_SD_FORBID_TZ4_END            UINT64_C(0xffe00000)
#define TB376FC_SD_FORBID_HITAIL_BASE        UINT64_C(0x9f4110000)
#define TB376FC_SD_FORBID_HITAIL_END         UINT64_C(0xa00000000)

/* ============================================================================
 * Verified TB376FC TLMM SDC2 GPIOs (running.dts + pinctrl-tuna.ko)
 * ============================================================================ */
#define TB376FC_SD_GPIO_CD                   UINT32_C(39)   /* 0x27, active-high (in=1 card, in=0 empty), pull-up */
#define TB376FC_SD_GPIO_DATA2                UINT32_C(48)   /* SDC2_DATA, mux=1 */
#define TB376FC_SD_GPIO_DATA3                UINT32_C(49)   /* SDC2_DATA, mux=1 */
#define TB376FC_SD_GPIO_CMD                  UINT32_C(51)   /* SDC2_CMD,  mux=1 */
#define TB376FC_SD_GPIO_CLK                  UINT32_C(62)   /* SDC2_CLK,  mux=1 */
#define TB376FC_SD_GPIO_DATA0                UINT32_C(63)   /* SDC2_DATA, mux=1 */
#define TB376FC_SD_GPIO_DATA1                UINT32_C(120)  /* SDC2_DATA, mux=1 */

#define TB376FC_SD_GPIO_PAGE_PA(gpio) \
    (TB376FC_SD_TLMM_SAFE_BASE + ((uint64_t)(gpio) * TB376FC_SD_TLMM_GPIO_STRIDE))
#define TB376FC_SD_GPIO39_PAGE_PA            UINT64_C(0x0f127000)
#define TB376FC_SD_GPIO39_CTL_PA             UINT64_C(0x0f127000)
#define TB376FC_SD_GPIO39_IO_PA              UINT64_C(0x0f127004)
#define TB376FC_SD_PAGE_SIZE                 UINT64_C(0x00001000)

#define TB376FC_SD_TLMM_REG_CTL              UINT32_C(0x0000)
#define TB376FC_SD_TLMM_REG_IO               UINT32_C(0x0004)
#define TB376FC_SD_TLMM_PULL_NONE            UINT32_C(0)
#define TB376FC_SD_TLMM_PULL_DOWN            UINT32_C(1)
#define TB376FC_SD_TLMM_PULL_UP              UINT32_C(3)
#define TB376FC_SD_TLMM_FUNC_GPIO            UINT32_C(0)
#define TB376FC_SD_TLMM_FUNC_SDC2            UINT32_C(1)
#define TB376FC_SD_TLMM_DRV_2MA              UINT32_C(0)    /* (2/2)-1  */
#define TB376FC_SD_TLMM_DRV_10MA             UINT32_C(4)    /* (10/2)-1 */
#define TB376FC_SD_TLMM_DRV_16MA             UINT32_C(7)    /* (16/2)-1 */
#define TB376FC_SD_TLMM_CTL_OE               (UINT32_C(1) << 9)
#define TB376FC_SD_TLMM_CTL_CFG_MASK         UINT32_C(0x000003ff) /* [9:0]: PULL|MUX|DRV|OE */
#define TB376FC_SD_TLMM_EGPIO_PRESENT        (UINT32_C(1) << 11)  /* pinctrl-msm.ko:1b6c */
#define TB376FC_SD_TLMM_EGPIO_ENABLE         (UINT32_C(1) << 12)  /* pinctrl-msm.ko:1b84: 1=TLMM owns pin */
#define TB376FC_SD_TLMM_IO_IN_BIT            (UINT32_C(1) << 0)

/* ============================================================================
 * Verified SM8735P Apps RSC DRV2 RPMh & Dedicated microSD Rails (cmd-db.txt, qcom_rpmh.ko)
 * ============================================================================ */
#define TB376FC_SD_RPMH_RSC_BASE             UINT64_C(0x17a20000)
#define TB376FC_SD_RPMH_RSC_SIZE             UINT64_C(0x00010000)
#define TB376FC_SD_RPMH_RSC_ID_OFF           UINT32_C(0x00000000)
#define TB376FC_SD_RPMH_TCS_OFFSET           UINT32_C(0x00000d00)
#define TB376FC_SD_RPMH_TCS_DISTANCE         UINT32_C(0x000002a0)
#define TB376FC_SD_RPMH_IRQ_EN_OFF           UINT32_C(0x00000d00)
#define TB376FC_SD_RPMH_IRQ_STAT_OFF         UINT32_C(0x00000d04)
#define TB376FC_SD_RPMH_IRQ_CLR_OFF          UINT32_C(0x00000d08)
/* running.dts:1747 qcom,tcs-config = <0x02 0x03 ...> -> 3 active TCS (0..2) */
#define TB376FC_SD_RPMH_ACTIVE_TCS_COUNT     UINT32_C(3)
/* qcom_rpmh.ko rpmh_rsc_reg_offset_ver_3_0 (SM8735P) vs ver_2_7 */
#define TB376FC_SD_RPMH_V3_CMD_STRIDE        UINT32_C(0x18)
#define TB376FC_SD_RPMH_V3_WAIT_OFF          UINT32_C(0x20)
#define TB376FC_SD_RPMH_V3_CTRL_OFF          UINT32_C(0x24)
#define TB376FC_SD_RPMH_V3_STAT_OFF          UINT32_C(0x28)
#define TB376FC_SD_RPMH_V3_CMD_EN_OFF        UINT32_C(0x2c)
#define TB376FC_SD_RPMH_V3_MSGID_OFF         UINT32_C(0x34)
#define TB376FC_SD_RPMH_V3_ADDR_OFF          UINT32_C(0x38)
#define TB376FC_SD_RPMH_V3_DATA_OFF          UINT32_C(0x3c)
#define TB376FC_SD_RPMH_V3_CMD_STAT_OFF      UINT32_C(0x40)
#define TB376FC_SD_RPMH_V27_CMD_STRIDE       UINT32_C(0x14)
#define TB376FC_SD_RPMH_V27_WAIT_OFF         UINT32_C(0x10)
#define TB376FC_SD_RPMH_V27_CTRL_OFF         UINT32_C(0x14)
#define TB376FC_SD_RPMH_V27_STAT_OFF         UINT32_C(0x18)
#define TB376FC_SD_RPMH_V27_CMD_EN_OFF       UINT32_C(0x1c)
#define TB376FC_SD_RPMH_V27_MSGID_OFF        UINT32_C(0x30)
#define TB376FC_SD_RPMH_V27_ADDR_OFF         UINT32_C(0x34)
#define TB376FC_SD_RPMH_V27_DATA_OFF         UINT32_C(0x38)
#define TB376FC_SD_RPMH_V27_CMD_STAT_OFF     UINT32_C(0x3c)
#define TB376FC_SD_RPMH_MSGID_WRITE_WAIT     UINT32_C(0x00010108)
#define TB376FC_SD_RPMH_MSGID_WRITE_FIRE     UINT32_C(0x00010008)
#define TB376FC_SD_RPMH_TCS_CTRL_SYNC        (UINT32_C(1) << 16)
#define TB376FC_SD_RPMH_TCS_CTRL_TRIGGER     (UINT32_C(1) << 24)
#define TB376FC_SD_RPMH_CMD_STAT_ISSUED      (UINT32_C(1) << 8)
#define TB376FC_SD_RPMH_CMD_STAT_COMPL       (UINT32_C(1) << 16)

#define TB376FC_SD_VRM_REG_VOLTAGE           UINT32_C(0x00)
#define TB376FC_SD_VRM_REG_ENABLE            UINT32_C(0x04)
#define TB376FC_SD_VRM_REG_MODE              UINT32_C(0x08)
#define TB376FC_SD_VRM_MODE_LPM              UINT32_C(0x04)
#define TB376FC_SD_VRM_MODE_HPM              UINT32_C(0x07)

/* Dedicated microSD rails ONLY (running.dts + cmd-db.txt) */
#define TB376FC_SD_VRM_ADDR_LDOB13           UINT32_C(0x00042400) /* vdd-supply: 2.96V..3.20V */
#define TB376FC_SD_VRM_ADDR_LDOB23           UINT32_C(0x00042d00) /* vdd-io-supply: 1.80V..3.20V */
#define TB376FC_SD_LDOB13_MIN_MV             UINT32_C(2960)
#define TB376FC_SD_LDOB13_MAX_MV             UINT32_C(3200)
#define TB376FC_SD_LDOB13_NOM_MV             UINT32_C(3200)
#define TB376FC_SD_LDOB23_MIN_MV             UINT32_C(1800)
#define TB376FC_SD_LDOB23_MAX_MV             UINT32_C(3200)
#define TB376FC_SD_LDOB23_NOM_3V3_MV         UINT32_C(3200)
#define TB376FC_SD_LDOB23_NOM_1V8_MV         UINT32_C(1800)

/* FORBIDDEN shared rails — NEVER touch! */
#define TB376FC_SD_VRM_FORBID_LDOB2          UINT32_C(0x00040500)
#define TB376FC_SD_VRM_FORBID_LDOB4          UINT32_C(0x00040e00)
#define TB376FC_SD_ARC_FORBID_CX             UINT32_C(0x00030000)
#define TB376FC_SD_ARC_FORBID_MX             UINT32_C(0x00030010)
#define TB376FC_SD_ARC_FORBID_MMCX           UINT32_C(0x00030080)
#define TB376FC_SD_ARC_FORBID_MXC            UINT32_C(0x000300a0)
#define TB376FC_SD_ARC_FORBID_GMXC           UINT32_C(0x000300d0)
#define TB376FC_SD_BCM_FORBID_MM0            UINT32_C(0x00050028)

/* ============================================================================
 * Verified SM8735P GCC SDCC2 Clocks & Reset (gcc-tuna.ko, base 0x00100000)
 * ============================================================================ */
#define TB376FC_SD_GCC_BASE                  UINT64_C(0x00100000)
#define TB376FC_SD_GCC_SDCC2_WIN_PA          UINT64_C(0x00114000)
#define TB376FC_SD_GCC_SDCC2_WIN_SIZE        UINT64_C(0x00001000)

#define TB376FC_SD_GCC_BCR_OFF               UINT32_C(0x14000)  /* reset id 0x12, bit 0 */
#define TB376FC_SD_GCC_APPS_CBCR_OFF         UINT32_C(0x14004)  /* clk id 0x70, en=0, off=31 */
#define TB376FC_SD_GCC_AHB_CBCR_OFF          UINT32_C(0x14014)  /* clk id 0x6f, en=0, off=31 */
#define TB376FC_SD_GCC_APPS_CMD_RCGR_OFF     UINT32_C(0x1401c)
#define TB376FC_SD_GCC_APPS_CFG_RCGR_OFF     UINT32_C(0x14020)
#define TB376FC_SD_GCC_APPS_M_OFF            UINT32_C(0x14024)
#define TB376FC_SD_GCC_APPS_N_OFF            UINT32_C(0x14028)
#define TB376FC_SD_GCC_APPS_D_OFF            UINT32_C(0x1402c)

#define TB376FC_SD_GCC_BCR_PA                (TB376FC_SD_GCC_BASE + TB376FC_SD_GCC_BCR_OFF)
#define TB376FC_SD_GCC_APPS_CBCR_PA          (TB376FC_SD_GCC_BASE + TB376FC_SD_GCC_APPS_CBCR_OFF)
#define TB376FC_SD_GCC_AHB_CBCR_PA           (TB376FC_SD_GCC_BASE + TB376FC_SD_GCC_AHB_CBCR_OFF)
#define TB376FC_SD_GCC_APPS_CMD_RCGR_PA      (TB376FC_SD_GCC_BASE + TB376FC_SD_GCC_APPS_CMD_RCGR_OFF)
#define TB376FC_SD_GCC_APPS_CFG_RCGR_PA      (TB376FC_SD_GCC_BASE + TB376FC_SD_GCC_APPS_CFG_RCGR_OFF)
#define TB376FC_SD_GCC_APPS_M_PA             (TB376FC_SD_GCC_BASE + TB376FC_SD_GCC_APPS_M_OFF)
#define TB376FC_SD_GCC_APPS_N_PA             (TB376FC_SD_GCC_BASE + TB376FC_SD_GCC_APPS_N_OFF)
#define TB376FC_SD_GCC_APPS_D_PA             (TB376FC_SD_GCC_BASE + TB376FC_SD_GCC_APPS_D_OFF)

#define TB376FC_SD_GCC_BCR_BLK_ARES          (UINT32_C(1) << 0)
#define TB376FC_SD_GCC_CBCR_CLK_ENABLE       (UINT32_C(1) << 0)
#define TB376FC_SD_GCC_CBCR_MEM_CORE_RETAIN  (UINT32_C(1) << 14) /* qcom_clk_set_flags NORETAIN_MEM clears */
#define TB376FC_SD_GCC_CBCR_CLK_OFF          (UINT32_C(1) << 31)
#define TB376FC_SD_GCC_RCG_CMD_UPDATE        (UINT32_C(1) << 0)
#define TB376FC_SD_GCC_RCG_CMD_ROOT_EN       (UINT32_C(1) << 1)   /* clk-qcom.ko clk_rcg2_set_force_enable */
#define TB376FC_SD_GCC_RCG_CMD_ROOT_OFF      (UINT32_C(1) << 31)
#define TB376FC_SD_GCC_RCG_CFG_SRC_SHIFT     8U
#define TB376FC_SD_GCC_RCG_CFG_DUAL_EDGE     (UINT32_C(2) << 12)
#define TB376FC_SD_GCC_RCG_CFG_HW_CLK_CTRL   (UINT32_C(1) << 20)  /* gcc_sdcc2_apps_clk_src flags=0x2 */
#define TB376FC_SD_GCC_RCG_CFG_CLEAR_MASK    UINT32_C(0x0010371f) /* clk-qcom.ko __clk_rcg2_configure:0xf440 */

/* Verified gcc_parent_map_8 CFG_RCGR[10:8] source selectors */
#define TB376FC_SD_GCC_SRC_CFG_BI_TCXO       UINT32_C(0)  /* 19.2 MHz */
#define TB376FC_SD_GCC_SRC_CFG_GPLL0_EVEN    UINT32_C(6)  /* 300 MHz */
#define TB376FC_SD_GCC_SRC_CFG_GPLL9_MAIN    UINT32_C(2)  /* 808 MHz */

/* ============================================================================
 * Verified SDHC2 (`sdhc_2@0x08804000`, `qcom,sdhci-msm-v5`) Register Map
 * ============================================================================ */
#define TB376FC_SD_SDHC2_BASE                UINT64_C(0x08804000)
#define TB376FC_SD_SDHC2_SIZE                UINT64_C(0x00001000)
#define TB376FC_SD_SDHC2_HC_IRQ_SPI          UINT32_C(0xcf) /* GIC SPI 207 */
#define TB376FC_SD_SDHC2_PWR_IRQ_SPI         UINT32_C(0xdf) /* GIC SPI 223 */

/* Standard SDHCI v3/v4/v5 register offsets (32-bit aligned + native 8/16-bit sub-registers) */
#define TB376FC_SDHCI_DMA_ADDRESS            UINT32_C(0x000)
#define TB376FC_SDHCI_BLKSIZE_BLKCNT         UINT32_C(0x004) /* [15:0]=blksize, [31:16]=blkcnt */
#define TB376FC_SDHCI_ARGUMENT               UINT32_C(0x008)
#define TB376FC_SDHCI_XFERMODE_CMD           UINT32_C(0x00c) /* [15:0]=xfermode, [31:16]=cmd */
#define TB376FC_SDHCI_TRANSFER_MODE          UINT32_C(0x00c) /* 16-bit */
#define TB376FC_SDHCI_COMMAND                UINT32_C(0x00e) /* 16-bit */
#define TB376FC_SDHCI_RESP0                  UINT32_C(0x010)
#define TB376FC_SDHCI_RESP1                  UINT32_C(0x014)
#define TB376FC_SDHCI_RESP2                  UINT32_C(0x018)
#define TB376FC_SDHCI_RESP3                  UINT32_C(0x01c)
#define TB376FC_SDHCI_BUFFER                 UINT32_C(0x020)
#define TB376FC_SDHCI_PRESENT_STATE          UINT32_C(0x024)
#define TB376FC_SDHCI_HOST_PWR_GAP_WAKE      UINT32_C(0x028) /* B0=host, B1=pwr, B2=gap, B3=wake */
#define TB376FC_SDHCI_HOST_CONTROL           UINT32_C(0x028) /* 8-bit */
#define TB376FC_SDHCI_POWER_CONTROL          UINT32_C(0x029) /* 8-bit */
#define TB376FC_SDHCI_CLK_TOUT_SWRST         UINT32_C(0x02c) /* [15:0]=clk, [23:16]=tout, [31:24]=swrst */
#define TB376FC_SDHCI_CLOCK_CONTROL          UINT32_C(0x02c) /* 16-bit */
#define TB376FC_SDHCI_TIMEOUT_CONTROL        UINT32_C(0x02e) /* 8-bit */
#define TB376FC_SDHCI_SOFTWARE_RESET         UINT32_C(0x02f) /* 8-bit */
#define TB376FC_SDHCI_INT_STATUS             UINT32_C(0x030)
#define TB376FC_SDHCI_INT_ENABLE             UINT32_C(0x034)
#define TB376FC_SDHCI_SIGNAL_ENABLE          UINT32_C(0x038)
#define TB376FC_SDHCI_ACMD_HOSTCTRL2         UINT32_C(0x03c)
#define TB376FC_SDHCI_HOST_CONTROL2          UINT32_C(0x03e) /* 16-bit */
#define TB376FC_SDHCI_CAPABILITIES           UINT32_C(0x040)
#define TB376FC_SDHCI_CAPABILITIES_1         UINT32_C(0x044)
#define TB376FC_SDHCI_MAX_CURRENT            UINT32_C(0x048)
#define TB376FC_SDHCI_ADMA_ERROR             UINT32_C(0x054)
#define TB376FC_SDHCI_ADMA_ADDRESS_LO        UINT32_C(0x058)
#define TB376FC_SDHCI_ADMA_ADDRESS_HI        UINT32_C(0x05c)
#define TB376FC_SDHCI_SLOT_HOST_VER          UINT32_C(0x0fc) /* [15:0]=slot_int, [31:16]=host_ver */

/* Binary-verified Qualcomm `sdhci_msm_v5_offset` vendor registers (`sdhci-msm.ko`) */
#define TB376FC_SDHCI_MSM_DLL_CONFIG         UINT32_C(0x200)
#define TB376FC_SDHCI_MSM_DLL_STATUS         UINT32_C(0x208)
#define TB376FC_SDHCI_MSM_VENDOR_SPEC        UINT32_C(0x20c)
#define TB376FC_SDHCI_MSM_VENDOR_SPEC_FUNC2  UINT32_C(0x210)
#define TB376FC_SDHCI_MSM_ADMA_ERR_ADDR0     UINT32_C(0x214)
#define TB376FC_SDHCI_MSM_ADMA_ERR_ADDR1     UINT32_C(0x218)
#define TB376FC_SDHCI_MSM_VENDOR_SPEC_CAP0   UINT32_C(0x21c)
#define TB376FC_SDHCI_MSM_VENDOR_SPEC_CAP1   UINT32_C(0x220)
#define TB376FC_SDHCI_MSM_DDR_200_CFG        UINT32_C(0x224)
#define TB376FC_SDHCI_MSM_PWRCTL_STATUS      UINT32_C(0x240)
#define TB376FC_SDHCI_MSM_PWRCTL_MASK        UINT32_C(0x244)
#define TB376FC_SDHCI_MSM_PWRCTL_CLEAR       UINT32_C(0x248)
#define TB376FC_SDHCI_MSM_PWRCTL_CTL         UINT32_C(0x24c)
#define TB376FC_SDHCI_MSM_VENDOR_SPEC3       UINT32_C(0x250)
#define TB376FC_SDHCI_MSM_DLL_CONFIG_2       UINT32_C(0x254)
#define TB376FC_SDHCI_MSM_DLL_CONFIG_3       UINT32_C(0x258)
#define TB376FC_SDHCI_MSM_DDR_CONFIG         UINT32_C(0x25c)
#define TB376FC_SDHCI_MSM_MCI_FIFO_CNT       UINT32_C(0x308)
#define TB376FC_SDHCI_MSM_MCI_VERSION        UINT32_C(0x318)
#define TB376FC_SDHCI_MSM_GENERICS           UINT32_C(0x320)
#define TB376FC_SDHCI_MSM_MCI_STATUS         UINT32_C(0x324)
#define TB376FC_SDHCI_MSM_TESTBUS_CONFIG     UINT32_C(0x32c)
#define TB376FC_SDHCI_MSM_SDCC_DEBUG_REG     UINT32_C(0x358)
#define TB376FC_SDHCI_MSM_MCI_DATA_CNT       UINT32_C(0x35c)
#define TB376FC_SDHCI_MSM_DLL_USR_CTL        UINT32_C(0x388)

/* SDHCI bitfield constants */
#define TB376FC_SDHCI_PSTATE_CMD_INHIBIT     (UINT32_C(1) << 0)
#define TB376FC_SDHCI_PSTATE_DAT_INHIBIT     (UINT32_C(1) << 1)
#define TB376FC_SDHCI_PSTATE_BUF_WR_EN       (UINT32_C(1) << 10)
#define TB376FC_SDHCI_PSTATE_BUF_RD_EN       (UINT32_C(1) << 11)
#define TB376FC_SDHCI_PSTATE_CARD_INSERTED   (UINT32_C(1) << 16)
#define TB376FC_SDHCI_PSTATE_DAT0_LVL        (UINT32_C(1) << 20)

#define TB376FC_SDHCI_CTRL_4BITBUS           UINT32_C(0x02)
#define TB376FC_SDHCI_CTRL_HISPD             UINT32_C(0x04)
#define TB376FC_SDHCI_PWR_ON                 UINT32_C(0x01)
#define TB376FC_SDHCI_PWR_180                UINT32_C(0x0a)
#define TB376FC_SDHCI_PWR_300                UINT32_C(0x0c)
#define TB376FC_SDHCI_PWR_330                UINT32_C(0x0e)

#define TB376FC_SDHCI_CLK_INT_EN             UINT32_C(0x0001)
#define TB376FC_SDHCI_CLK_INT_STABLE         UINT32_C(0x0002)
#define TB376FC_SDHCI_CLK_CARD_EN            UINT32_C(0x0004)
#define TB376FC_SDHCI_RESET_ALL              UINT32_C(0x01)
#define TB376FC_SDHCI_RESET_CMD              UINT32_C(0x02)
#define TB376FC_SDHCI_RESET_DATA             UINT32_C(0x04)
#define TB376FC_SDHCI_CAP_HISPD              (UINT32_C(1) << 21)
#define TB376FC_SDHCI_CAP_VDD_330            (UINT32_C(1) << 24)
#define TB376FC_SDHCI_CAP_VDD_300            (UINT32_C(1) << 25)
#define TB376FC_SDHCI_CAP_VDD_180            (UINT32_C(1) << 26)
#define TB376FC_SD_CMD_NONE                  UINT32_C(0xffffffff)

#define TB376FC_SDHCI_INT_CMD_COMPLETE       (UINT32_C(1) << 0)
#define TB376FC_SDHCI_INT_XFER_COMPLETE      (UINT32_C(1) << 1)
#define TB376FC_SDHCI_INT_SPACE_AVAIL        (UINT32_C(1) << 4)
#define TB376FC_SDHCI_INT_DATA_AVAIL         (UINT32_C(1) << 5)
#define TB376FC_SDHCI_INT_ERROR              (UINT32_C(1) << 15)
#define TB376FC_SDHCI_INT_CMD_TIMEOUT        (UINT32_C(1) << 16)
#define TB376FC_SDHCI_INT_CMD_CRC            (UINT32_C(1) << 17)
#define TB376FC_SDHCI_INT_CMD_END_BIT        (UINT32_C(1) << 18)
#define TB376FC_SDHCI_INT_CMD_INDEX          (UINT32_C(1) << 19)
#define TB376FC_SDHCI_INT_DATA_TIMEOUT       (UINT32_C(1) << 20)
#define TB376FC_SDHCI_INT_DATA_CRC           (UINT32_C(1) << 21)
#define TB376FC_SDHCI_INT_DATA_END_BIT       (UINT32_C(1) << 22)
#define TB376FC_SDHCI_INT_CMD_ERR_MASK       UINT32_C(0x000f0000)
#define TB376FC_SDHCI_INT_DATA_ERR_MASK      UINT32_C(0x00700000)
#define TB376FC_SDHCI_INT_ALL_MASK           UINT32_C(0x017f003b)

#define TB376FC_SDHCI_TRNS_BLK_CNT_EN        UINT32_C(0x0002)
#define TB376FC_SDHCI_TRNS_READ              UINT32_C(0x0010)
#define TB376FC_SDHCI_TRNS_MULTI             UINT32_C(0x0020)

#define TB376FC_SDHCI_CMD_RESP_NONE          UINT32_C(0x0000)
#define TB376FC_SDHCI_CMD_RESP_LONG          UINT32_C(0x0001) /* R2 (136-bit) */
#define TB376FC_SDHCI_CMD_RESP_SHORT         UINT32_C(0x0002) /* R1/R3/R6/R7 */
#define TB376FC_SDHCI_CMD_RESP_SHORT_BUSY    UINT32_C(0x0003) /* R1b */
#define TB376FC_SDHCI_CMD_CRC                UINT32_C(0x0008)
#define TB376FC_SDHCI_CMD_INDEX              UINT32_C(0x0010)
#define TB376FC_SDHCI_CMD_DATA               UINT32_C(0x0020)
#define TB376FC_SDHCI_CMD_ABORT              UINT32_C(0x00c0) /* CMD_TYPE=3 (CMD12) */
#define TB376FC_SDHCI_MAKE_CMD(c, f)         ((((uint32_t)(c) & 0x3fU) << 8) | ((uint32_t)(f) & 0xffU))

/* Binary-verified Qualcomm PWRCTL & VENDOR_SPEC bits (`sdhci-msm.ko` + `running.dts`) */
#define TB376FC_SDHCI_MSM_PWRCTL_BUS_OFF          (UINT32_C(1) << 0)
#define TB376FC_SDHCI_MSM_PWRCTL_BUS_ON           (UINT32_C(1) << 1)
#define TB376FC_SDHCI_MSM_PWRCTL_IO_LOW           (UINT32_C(1) << 2)
#define TB376FC_SDHCI_MSM_PWRCTL_IO_HIGH          (UINT32_C(1) << 3)
#define TB376FC_SDHCI_MSM_PWRCTL_IRQ_MASK         UINT32_C(0x0000000f)
#define TB376FC_SDHCI_MSM_PWRCTL_BUS_SUCCESS      (UINT32_C(1) << 0)
#define TB376FC_SDHCI_MSM_PWRCTL_IO_SUCCESS       (UINT32_C(1) << 2)
#define TB376FC_SDHCI_MSM_VSPEC_POR_VAL           UINT32_C(0x00000a9c) /* sdhci_msm_probe:0xb334 */
#define TB376FC_SDHCI_MSM_VSPEC_HC_MCLK_SEL       UINT32_C(0x00000300)
#define TB376FC_SDHCI_MSM_VSPEC_HC_MCLK_SEL_MCLK  UINT32_C(0x00000200) /* hc_select_mode:0x9a10 */
#define TB376FC_SDHCI_MSM_VSPEC_IO_PAD_PWR_SW_EN  (UINT32_C(1) << 15)  /* probe:0xb684 */
#define TB376FC_SDHCI_MSM_VSPEC_IO_PAD_PWR_SW     (UINT32_C(1) << 16)  /* 0=3.0/3.2V, 1=1.8V */
#define TB376FC_SDHCI_MSM_VSPEC_SELECT_IN_MASK    UINT32_C(0x003c0000) /* hc_select_mode:0x9a34 */
#define TB376FC_SDHCI_MSM_VSPEC3_PWRSAVE_DLL      (UINT32_C(1) << 3)   /* hc_select_mode:0x99e8 */
#define TB376FC_SDHCI_MSM_VSPEC3_DM_REQ_STOP_EN   (UINT32_C(1) << 10)  /* probe:0xb358 */
#define TB376FC_SDHCI_MSM_DLL_PDN                 (UINT32_C(1) << 29)  /* set_uhs:0xd154 / SdccDxe:0x95d4 */
#define TB376FC_SDHCI_MSM_DLL_RST                 (UINT32_C(1) << 30)  /* set_uhs:0xd130 / SdccDxe:0x95dc */
/* Verified SM8735P DLL HSR values (`running.dts:8217` qcom,dll-hsr-list, used for >100MHz UHS-I) */
#define TB376FC_SDHCI_MSM_DLL_HSR_CFG             UINT32_C(0x0007442c)
#define TB376FC_SDHCI_MSM_DLL_HSR_CFG2            UINT32_C(0x00000000)
#define TB376FC_SDHCI_MSM_DLL_HSR_CFG3            UINT32_C(0x00000010)
#define TB376FC_SDHCI_MSM_DLL_HSR_USR_CTL         UINT32_C(0x090106c0)
#define TB376FC_SDHCI_MSM_DLL_HSR_DDR_CFG         UINT32_C(0x80040868)

/* ============================================================================
 * Standard SD / SDHC / SDXC Protocol Constants
 * ============================================================================ */
#define TB376FC_SD_CMD0_GO_IDLE_STATE        UINT32_C(0)
#define TB376FC_SD_CMD2_ALL_SEND_CID         UINT32_C(2)
#define TB376FC_SD_CMD3_SEND_RELATIVE_ADDR   UINT32_C(3)
#define TB376FC_SD_CMD6_SWITCH_FUNC          UINT32_C(6)
#define TB376FC_SD_CMD7_SELECT_CARD          UINT32_C(7)
#define TB376FC_SD_CMD8_SEND_IF_COND         UINT32_C(8)
#define TB376FC_SD_CMD9_SEND_CSD             UINT32_C(9)
#define TB376FC_SD_CMD12_STOP_TRANSMISSION   UINT32_C(12)
#define TB376FC_SD_CMD13_SEND_STATUS         UINT32_C(13)
#define TB376FC_SD_CMD16_SET_BLOCKLEN        UINT32_C(16)
#define TB376FC_SD_CMD17_READ_SINGLE_BLOCK   UINT32_C(17)
#define TB376FC_SD_CMD18_READ_MULTIPLE_BLOCK UINT32_C(18)
#define TB376FC_SD_CMD24_WRITE_BLOCK         UINT32_C(24)
#define TB376FC_SD_CMD25_WRITE_MULTIPLE_BLOCK UINT32_C(25)
#define TB376FC_SD_CMD55_APP_CMD             UINT32_C(55)
#define TB376FC_SD_ACMD6_SET_BUS_WIDTH       UINT32_C(6)
#define TB376FC_SD_ACMD41_SD_SEND_OP_COND    UINT32_C(41)
#define TB376FC_SD_ACMD51_SEND_SCR           UINT32_C(51)

#define TB376FC_SD_R1_READY_FOR_DATA         (UINT32_C(1) << 8)
#define TB376FC_SD_R1_STATE_MASK             UINT32_C(0x00001e00)
#define TB376FC_SD_R1_STATE_TRAN             (UINT32_C(4) << 9)
#define TB376FC_SD_R1_ERR_MASK               UINT32_C(0xfff98008)

/* SD Physical Layer Spec 4.3.10 CMD6 SWITCH_FUNC (Group 1 Access Mode) */
#define TB376FC_SD_CSD_CCC_SWITCH            (UINT16_C(1) << 10)
#define TB376FC_SD_CMD6_CHECK_HS             UINT32_C(0x00fffff1) /* Mode 0 Check, Group 1 = High-Speed */
#define TB376FC_SD_CMD6_SWITCH_HS            UINT32_C(0x80fffff1) /* Mode 1 Switch, Group 1 = High-Speed */
#define TB376FC_SD_CMD6_SWITCH_DS            UINT32_C(0x80fffff0) /* Mode 1 Switch, Group 1 = Default Speed */
#define TB376FC_SD_CMD6_STATUS_BYTES         UINT32_C(64)
#define TB376FC_SD_CMD6_GRP1_HS_BIT          UINT8_C(0x02)        /* Bit 401 = status[13] bit 1 */

#define TB376FC_SD_HOTPLUG_POLL_AWAKE_MS     UINT32_C(250)
#define TB376FC_SD_HOTPLUG_POLL_SLEEP_MS     UINT32_C(2000)
#define TB376FC_SD_HOTPLUG_WAIT_INDEFINITE   UINT32_C(0xFFFFFFFF)
#define TB376FC_SD_HOTPLUG_DEBOUNCE_TICKS    UINT32_C(2)

/* Post-boot 1-shot media re-announce settle thresholds (nanoseconds) */
#define TB376FC_SD_REMOUNT_IO_QUIET_NS        UINT64_C(10000000000) /* 10s quiet after last IO */
#define TB376FC_SD_REMOUNT_FP_SETTLE_NS       UINT64_C(12000000000) /* 12s after fileproviderd _setup */
#define TB376FC_SD_REMOUNT_FALLBACK_BURST_NS  UINT64_C(20000000000) /* 20s fallback after initial IO burst */
#define TB376FC_SD_REMOUNT_FALLBACK_QUIET_NS  UINT64_C(12000000000) /* 12s quiet for fallback path */
#define TB376FC_SD_REMOUNT_MIN_READS          UINT64_C(100)         /* Proves initial UVFSService probe ran */

#define TB376FC_SD_CMD8_ARG_2V7_3V6          UINT32_C(0x000001aa)
#define TB376FC_SD_OCR_BUSY                  (UINT32_C(1) << 31)
#define TB376FC_SD_OCR_CCS                   (UINT32_C(1) << 30)
#define TB376FC_SD_OCR_XPC                   (UINT32_C(1) << 28)
#define TB376FC_SD_OCR_S18R                  (UINT32_C(1) << 24)
#define TB376FC_SD_OCR_VDD_WINDOW            UINT32_C(0x00ff8000) /* 2.7V..3.6V */
#define TB376FC_SD_SECTOR_BYTES              UINT32_C(512)
#define TB376FC_SD_MAX_MULTI_BLOCKS          UINT32_C(128)

/* MBR / GPT partition constants */
#define TB376FC_SD_MBR_SIG                   UINT16_C(0xaa55)
#define TB376FC_SD_MBR_TYPE_EMPTY            UINT8_C(0x00)
#define TB376FC_SD_MBR_TYPE_EXFAT_NTFS       UINT8_C(0x07)
#define TB376FC_SD_MBR_TYPE_FAT32_CHS        UINT8_C(0x0b)
#define TB376FC_SD_MBR_TYPE_FAT32_LBA        UINT8_C(0x0c)
#define TB376FC_SD_MBR_TYPE_LINUX            UINT8_C(0x83)
#define TB376FC_SD_MBR_TYPE_GPT_PROTECTIVE   UINT8_C(0xee)
#define TB376FC_SD_GPT_SIGNATURE             UINT64_C(0x5452415020494645) /* "EFI PART" LE */

/* ============================================================================
 * Portable Hardware Callback Table & Data Structures
 * ============================================================================ */
typedef int      (*Tb376fcSdRead32Fn)(void *ctx, uint64_t pa, uint32_t *out_val);
typedef int      (*Tb376fcSdWrite32Fn)(void *ctx, uint64_t pa, uint32_t val);
typedef int      (*Tb376fcSdWrite16Fn)(void *ctx, uint64_t pa, uint16_t val);
typedef int      (*Tb376fcSdWrite8Fn)(void *ctx, uint64_t pa, uint8_t val);
typedef int      (*Tb376fcSdReadFifo32Fn)(void *ctx, uint64_t pa, uint8_t *dst, uint32_t word_count);
typedef void     (*Tb376fcSdBarrierFn)(void *ctx);
typedef void     (*Tb376fcSdUdelayFn)(void *ctx, uint32_t us);
typedef void     (*Tb376fcSdMsleepFn)(void *ctx, uint32_t ms);
typedef uint64_t (*Tb376fcSdNowNsFn)(void *ctx);

typedef struct Tb376fcSdHwOps {
    void                  *ctx;
    Tb376fcSdRead32Fn      read32;
    Tb376fcSdWrite32Fn     write32;      /* MUST be NULL in RO probe mode! */
    Tb376fcSdBarrierFn     barrier;
    Tb376fcSdUdelayFn      udelay;
    Tb376fcSdMsleepFn      msleep;
    Tb376fcSdNowNsFn       now_ns;
    Tb376fcSdWrite16Fn     write16;      /* Optional 16-bit SDHCI MMIO write (NULL = 32-bit RMW fallback) */
    Tb376fcSdWrite8Fn      write8;       /* Optional 8-bit SDHCI MMIO write (NULL = 32-bit RMW fallback) */
    Tb376fcSdReadFifo32Fn  read_fifo32;  /* Optional fast 32-bit PIO FIFO drain (NULL = read32 loop) */
    uint32_t               disable_hs;   /* 1 = force 25 MHz Default Speed (tb376fc-sdcard-hs=0) */
} Tb376fcSdHwOps;

typedef struct Tb376fcSdRcgParams {
    uint32_t freq_hz;
    uint32_t src_cfg;   /* CFG_RCGR[10:8] (verified gcc_parent_map_8) */
    uint32_t hid_div;   /* CFG_RCGR[4:0]  (2 * div - 1) */
    uint32_t m;         /* 8-bit MND M (0 = bypass) */
    uint32_t n;         /* 8-bit MND N (0 = bypass) */
} Tb376fcSdRcgParams;

typedef struct Tb376fcSdRoProbeResult {
    int32_t  status;
    uint32_t gpio39_ctl;
    uint32_t gpio39_io;
    uint32_t gpio39_in;
    uint32_t card_present;
    uint32_t gcc_bcr;
    uint32_t gcc_apps_cbcr;
    uint32_t gcc_ahb_cbcr;
    uint32_t gcc_cmd_rcgr;
    uint32_t gcc_cfg_rcgr;
    uint32_t ahb_clk_on;
    uint32_t apps_clk_on;
    uint32_t bcr_in_reset;
    uint32_t sdhc_probed;
    uint32_t sdhci_host_ver;
    uint32_t sdhci_present_state;
    uint32_t sdhci_caps0;
    uint32_t sdhci_caps1;
    uint32_t msm_mci_ver;
    uint32_t msm_pwrctl_status;
    uint32_t msm_vendor_spec;
} Tb376fcSdRoProbeResult;

typedef struct Tb376fcSdCid {
    uint8_t  mid;          /* Manufacturer ID */
    char     oid[3];       /* 2-char OEM/Application ID + NUL */
    char     pnm[6];       /* 5-char Product Name + NUL */
    uint8_t  prv_major;    /* Product Revision major (BCD high nibble) */
    uint8_t  prv_minor;    /* Product Revision minor (BCD low nibble) */
    uint32_t psn;          /* 32-bit Product Serial Number */
    uint16_t mdt_year;     /* Manufacturing year (2000 + y) */
    uint8_t  mdt_month;    /* Manufacturing month (1..12) */
} Tb376fcSdCid;

typedef struct Tb376fcSdCsd {
    uint8_t  csd_structure;      /* 0=v1.0 (SDSC), 1=v2.0 (SDHC/SDXC), 2=v3.0 (SDUC) */
    uint8_t  taac;
    uint8_t  nsac;
    uint8_t  tran_speed;
    uint16_t ccc;                /* Card Command Classes */
    uint8_t  read_bl_len;
    uint32_t c_size;
    uint32_t block_size;         /* Always 512 for block API */
    uint64_t sector_count;       /* Total 512-byte sectors */
    uint64_t capacity_bytes;     /* Total bytes */
    uint32_t capacity_mb;        /* Capacity in MiB */
    uint8_t  perm_write_protect;
    uint8_t  tmp_write_protect;
    uint8_t  is_high_capacity;   /* 1 for CSD v2.0/v3.0 */
} Tb376fcSdCsd;

typedef struct Tb376fcSdScr {
    uint8_t  scr_structure;
    uint8_t  sd_spec;
    uint8_t  data_stat_after_erase;
    uint8_t  sd_security;
    uint8_t  sd_bus_widths;      /* bit 0 = 1-bit, bit 2 = 4-bit */
    uint8_t  sd_spec3;
    uint8_t  sd_spec4;
    uint8_t  sd_specx;
    uint8_t  cmd_support;        /* bit 0=CMD20, bit 1=CMD23, bit 2=CMD48/49, bit 3=CMD58/59 */
    uint8_t  supports_4bit;
    uint16_t sd_version_x10;     /* e.g. 10=1.0, 11=1.1, 20=2.0, 30=3.0, 40=4.0, ... */
} Tb376fcSdScr;

typedef struct Tb376fcSdCardInfo {
    uint8_t       is_v2_card;
    uint8_t       is_sdhc_sdxc;  /* OCR CCS bit (1=block addressed, 0=byte addressed) */
    uint8_t       bus_width;     /* 1 or 4 */
    uint8_t       has_scr;
    uint16_t      rca;           /* Relative Card Address */
    uint8_t       high_speed;    /* 1 = 50 MHz SD High-Speed (CMD6 Group 1 = 1) active */
    uint8_t       hs_fallback;   /* 1 = HS switch or 50 MHz self-verify failed; fell back to 25 MHz */
    uint32_t      ocr;
    uint32_t      clock_hz;
    Tb376fcSdCid  cid;
    Tb376fcSdCsd  csd;
    Tb376fcSdScr  scr;
} Tb376fcSdCardInfo;

typedef struct Tb376fcSdMbrEntry {
    uint8_t  boot_indicator;
    uint8_t  part_type;
    uint32_t lba_start;
    uint32_t sector_count;
} Tb376fcSdMbrEntry;

typedef struct Tb376fcSdMbr {
    uint8_t           valid;
    uint8_t           is_protective_gpt;
    uint8_t           active_count;
    uint32_t          disk_sig;
    Tb376fcSdMbrEntry entries[4];
} Tb376fcSdMbr;

typedef struct Tb376fcSdGptHeader {
    uint8_t  valid;
    uint32_t revision;
    uint32_t header_size;
    uint32_t header_crc32;
    uint64_t my_lba;
    uint64_t alternate_lba;
    uint64_t first_usable_lba;
    uint64_t last_usable_lba;
    uint8_t  disk_guid[16];
    uint64_t part_entry_lba;
    uint32_t num_part_entries;
    uint32_t part_entry_size;
    uint32_t part_array_crc32;
} Tb376fcSdGptHeader;

typedef struct Tb376fcSdGptEntry {
    uint8_t  valid;
    uint8_t  type_guid[16];
    uint8_t  unique_guid[16];
    uint64_t first_lba;
    uint64_t last_lba;
    uint64_t attrs;
    char     name_ascii[37]; /* Up to 36 UTF-16LE code units downcast to ASCII + NUL */
} Tb376fcSdGptEntry;

typedef struct Tb376fcSdBlockDev {
    const Tb376fcSdHwOps *ops;
    Tb376fcSdCardInfo     card;
    uint8_t               initialized;
    uint8_t               read_only;   /* 1 = strict RO guard (rejects ALL writes) */
    uint8_t               suspended;   /* 1 = S2Idle sleep (rails down, mount preserved) */
    uint8_t               rails_on;    /* 1 = ldob13/ldob23 currently powered */
} Tb376fcSdBlockDev;

typedef enum Tb376fcSdHotplugEvent {
    TB376FC_SD_HP_NONE     = 0,
    TB376FC_SD_HP_INSERTED = 1,
    TB376FC_SD_HP_REMOVED  = 2
} Tb376fcSdHotplugEvent;

typedef struct Tb376fcSdHotplugState {
    uint8_t  stable_present;
    uint8_t  pending_present;
    uint8_t  debounce_count;
    uint8_t  software_ejected;
} Tb376fcSdHotplugState;

typedef enum Tb376fcSdWakeAction {
    TB376FC_SD_WAKE_NOOP         = 0, /* No media before/after or already awake */
    TB376FC_SD_WAKE_PERSISTED    = 1, /* Same card re-inited; keep mounted disk! */
    TB376FC_SD_WAKE_EJECTED      = 2, /* Card removed or failed during sleep -> notify offline */
    TB376FC_SD_WAKE_CARD_SWAPPED = 3  /* Different card detected -> notify offline+online */
} Tb376fcSdWakeAction;

#define TB376FC_SD_CMD8_NOT_RUN              1

typedef struct Tb376fcSdFailDiag {
    uint32_t valid;         /* 1 if captured before power-down on active-init error */
    int32_t  cmd;           /* Failing SD cmd index (0..63), or -1 if pre-CMD failure */
    int32_t  cmd8_rc;       /* CMD8 rc (0=v2 ok, neg=err, 1=not-run) */
    uint32_t pstate;        /* SDHCI_PRESENT_STATE (0x024) */
    uint32_t ist;           /* SDHCI_INT_STATUS (0x030) observed at failure */
    uint32_t clk;           /* SDHCI_CLK_TOUT_SWRST (0x02c) */
    uint32_t pwr;           /* SDHCI_HOST_PWR_GAP_WAKE (0x028) */
    uint32_t vspec;         /* CORE_VENDOR_SPEC (0x20c) */
    uint32_t dll_cfg;       /* CORE_DLL_CONFIG (0x200) */
    uint32_t gcc_apps;      /* GCC_SDCC2_APPS_CBCR (0x00114004) */
    uint32_t gcc_cmd_rcgr;  /* GCC_SDCC2_APPS_CMD_RCGR (0x0011401c) */
    uint32_t gcc_cfg_rcgr;  /* GCC_SDCC2_APPS_CFG_RCGR (0x00114020) */
    uint32_t gcc_m;         /* GCC_SDCC2_APPS_M (0x00114024) */
    uint32_t gcc_n;         /* GCC_SDCC2_APPS_N (0x00114028) */
    uint32_t gcc_d;         /* GCC_SDCC2_APPS_D (0x0011402c) */
    uint32_t tlmm_clk;      /* TLMM GPIO 62 (SDC2_CLK) CTL (0x0f13e000) */
    uint32_t tlmm_cmd;      /* TLMM GPIO 51 (SDC2_CMD) CTL (0x0f133000) */
    int32_t  rpmh_rc;       /* Last RPMh VRM rail rc (0 = ok, negative = error) */
    uint32_t rpmh_tcs;      /* Last RPMh TCS index used */
    uint32_t rpmh_irq_st;   /* Last RPMh DRV_IRQ_STATUS snapshot */
    uint32_t rpmh_cmd_st;   /* Last RPMh slot CMD_STATUS snapshot */
    uint32_t pwrctl_st;     /* CORE_PWRCTL_STATUS (0x240) */
    uint32_t caps0;         /* SDHCI_CAPABILITIES (0x040) */
    uint32_t ist_en;        /* SDHCI_INT_ENABLE (0x034) */
    uint32_t acmd41_iter;   /* ACMD41 poll iteration reached (0..99) */
    uint32_t cmd_inh_seen;  /* 1 if PSTATE_CMD_INHIBIT asserted after COMMAND write */
} Tb376fcSdFailDiag;

typedef struct Tb376fcSdActiveResult {
    int32_t               status;
    uint32_t              stage;
    uint32_t              rails_enabled;
    uint32_t              lba0_read_ok;
    uint32_t              lba0_crc32;
    uint32_t              gpt_read_ok;
    Tb376fcSdRoProbeResult ro;
    Tb376fcSdCardInfo     card;
    Tb376fcSdMbr          mbr;
    Tb376fcSdGptHeader    gpt;
    Tb376fcSdFailDiag     fail;
} Tb376fcSdActiveResult;

/* ============================================================================
 * Pure Freestanding Utility, Firewall, Protocol, & Block API
 * ============================================================================ */
void              tb376fc_sd_zero_volatile(void *dst, size_t len);
void              tb376fc_sd_copy_volatile(void *dst, const void *src, size_t len);
uint32_t          tb376fc_sd_crc32(const uint8_t *data, size_t len);
Tb376fcSdBootMode tb376fc_sd_parse_boot_mode(uint32_t raw_arg);
bool              tb376fc_sd_resolve_effective_ro(Tb376fcSdBootMode mode, uint32_t ro_override_arg);
uint32_t          tb376fc_sd_hotplug_poll_ms(uint32_t screen_is_off);
uint32_t          tb376fc_sd_hotplug_worker_wait_ms(
    uint32_t sleeping_flag,
    uint32_t bdev_suspended,
    uint32_t screen_is_off);

bool     tb376fc_sd_is_forbidden_pa(uint64_t phys, uint64_t bytes);
bool     tb376fc_sd_is_allowed_ro_pa(uint64_t phys, uint64_t bytes);
bool     tb376fc_sd_is_allowed_gpio(uint32_t gpio);
int      tb376fc_sd_rpmh_validate_write(uint32_t addr, uint32_t data);
uint32_t tb376fc_sd_decode_cd_gpio(uint32_t gpio39_io);
int      tb376fc_sd_rcg_lookup(Tb376fcSdClkFreq freq, Tb376fcSdRcgParams *out);

int  tb376fc_sd_parse_cid(const uint32_t resp[4], Tb376fcSdCid *out);
int  tb376fc_sd_parse_csd(const uint32_t resp[4], Tb376fcSdCsd *out);
int  tb376fc_sd_parse_scr(const uint8_t raw[8], Tb376fcSdScr *out);
bool tb376fc_sd_parse_cmd6_hs(const uint8_t status[64], bool is_switch_mode);
int  tb376fc_sd_parse_mbr(const uint8_t sector0[512], Tb376fcSdMbr *out);
int tb376fc_sd_parse_gpt_header(const uint8_t sector1[512], Tb376fcSdGptHeader *out);
int tb376fc_sd_parse_gpt_entry(const uint8_t raw[128], Tb376fcSdGptEntry *out);

int tb376fc_sd_check_card_present(const Tb376fcSdHwOps *ops, uint32_t *out_present);
int tb376fc_sd_run_ro_probe(const Tb376fcSdHwOps *ops, Tb376fcSdRoProbeResult *out);
int tb376fc_sd_run_active_init(const Tb376fcSdHwOps *ops, Tb376fcSdActiveResult *out);
int tb376fc_sd_reinit_card(
    const Tb376fcSdHwOps *ops,
    bool read_only,
    Tb376fcSdBlockDev *dev,
    Tb376fcSdActiveResult *out_opt);
int tb376fc_sd_read_blocks(
    const Tb376fcSdBlockDev *dev,
    uint64_t lba,
    uint32_t count,
    uint8_t *buf,
    size_t buf_bytes);
int tb376fc_sd_write_blocks(
    const Tb376fcSdBlockDev *dev,
    uint64_t lba,
    uint32_t count,
    const uint8_t *buf,
    size_t buf_bytes);
int tb376fc_sd_power_down(const Tb376fcSdHwOps *ops);

/* Debounced GPIO 39 hotplug & S2Idle sleep/wake persistence state machines */
void tb376fc_sd_hotplug_init(Tb376fcSdHotplugState *hp, uint32_t initial_present);
Tb376fcSdHotplugEvent tb376fc_sd_hotplug_step(Tb376fcSdHotplugState *hp, uint32_t raw_present);
void tb376fc_sd_hotplug_mark_ejected(Tb376fcSdHotplugState *hp);
bool tb376fc_sd_card_identity_equal(const Tb376fcSdCardInfo *a, const Tb376fcSdCardInfo *b);
int  tb376fc_sd_suspend_dev(Tb376fcSdBlockDev *dev);
int  tb376fc_sd_resume_dev(
    Tb376fcSdBlockDev *dev,
    bool config_read_only,
    Tb376fcSdWakeAction *out_action,
    Tb376fcSdActiveResult *out_opt);

typedef struct Tb376fcSdRemountInputs {
    uint32_t remount_enabled;      /* boot-arg tb376fc-sdcard-remount (default 1, 0 = disabled) */
    uint32_t already_attempted;    /* 1-shot per-boot latch */
    uint32_t media_online;         /* card initialized & online */
    uint32_t sleeping;             /* S2Idle sleep active */
    uint32_t screen_off;           /* screen off / parked */
    uint32_t software_ejected;     /* user/OS explicitly ejected */
    uint32_t lifs_count;           /* mounted 'lifs' count (1 = base only, >=2 = card mounted) */
    uint32_t fp_setup_seen;        /* 1 once fileproviderd _setup observed */
    uint64_t total_reads;          /* cumulative reads (>=100 proves UVFSService probed card) */
    uint64_t now_ns;               /* monotonic mach_absolute_time in ns */
    uint64_t last_io_ns;           /* timestamp of most recent read/write */
    uint64_t first_io_burst_ns;    /* timestamp when total_reads first reached >=100 */
    uint64_t fp_setup_ns;          /* timestamp when fp_setup_seen was first observed */
    uint32_t active_io_count;      /* in-flight multi-chunk I/O count (must be 0 before remount) */
} Tb376fcSdRemountInputs;

/* Strong XNU kernel entrypoints */
bool tb376fc_sd_should_post_boot_remount(const Tb376fcSdRemountInputs *in);
bool tb376fc_sd_should_resuspend_in_sleep(
    uint32_t sleeping_flag,
    uint32_t bdev_suspended,
    uint32_t bdev_initialized,
    uint32_t active_io_count,
    uint64_t now_ns,
    uint64_t last_io_ns);
int tb376fc_sdcard_start(void);
int tb376fc_sdcard_notify_sleep(bool sleeping);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_SDCARD_H */
