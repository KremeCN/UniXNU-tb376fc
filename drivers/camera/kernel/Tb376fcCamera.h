/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP, Titan 975)
 * iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e)
 *
 * (Phase 1 + Phase 2A):
 *   - Boot-arg staged control (`tb376fc-cam=0|1|2`, default 0 = 100% INERT)
 *   - Phase 1 (`tb376fc-cam=1`): Safe CCI0 Sensor Chip-ID Probe (Rear OV13B10 +
 *     Front dual-source OV08F10 / GC08A8 fallback) + immediate full force-OFF
 *     and readback shutdown audit.
 *   - Phase 2A (`tb376fc-cam=2`): Dynamic NS APPS_SMMU CB discovery (SID 0x1c00,
 *     strictly excluding {0,2,3,10,11,12,13,82}) + 3-level 4K LPAE Stage-1 mapping
 *     + Titan 975 cam_csiphy_tpg13 -> CSID-Lite0 / IFE-Lite0 RDI DMA color-bar
 *     capture + CRC-32 / 8-bin pixel histogram + CB_FSR clean proof + full shutdown.
 *
 * Ground-truth verified against TB376FC running.dts, cmd-db.txt, gcc-tuna.ko,
 * cambistmclkcc-tuna.ko, camcc-tuna.ko, pinctrl-tuna.ko, crm-v2.ko, camera.ko.
 *
 * Pure freestanding C11 / C++17 integer header (0 FP/SIMD, 0 libc builtins).
 */
#ifndef TB376FC_CAMERA_H
#define TB376FC_CAMERA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "Tb376fcCameraIpc.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Error Codes & Staged Boot-Arg Modes
 * ============================================================================ */
#define TB376FC_CAM_OK                       0
#define TB376FC_CAM_ERR_ARG                 (-1)
#define TB376FC_CAM_ERR_DISABLED            (-2)
#define TB376FC_CAM_ERR_FORBIDDEN_PA        (-3)
#define TB376FC_CAM_ERR_FORBIDDEN_GPIO      (-4)
#define TB376FC_CAM_ERR_FORBIDDEN_RAIL      (-5)
#define TB376FC_CAM_ERR_FLASH_LOCKED        (-6)
#define TB376FC_CAM_ERR_THERMAL             (-7)
#define TB376FC_CAM_ERR_WATCHDOG            (-8)
#define TB376FC_CAM_ERR_MMIO                (-9)
#define TB376FC_CAM_ERR_RPMH                (-10)
#define TB376FC_CAM_ERR_CLOCK               (-11)
#define TB376FC_CAM_ERR_GDSC                (-12)
#define TB376FC_CAM_ERR_CCI_NACK            (-13)
#define TB376FC_CAM_ERR_CCI_TIMEOUT         (-14)
#define TB376FC_CAM_ERR_ID_MISMATCH         (-15)
#define TB376FC_CAM_ERR_SMMU                (-16)
#define TB376FC_CAM_ERR_DMA_TIMEOUT         (-17)
#define TB376FC_CAM_ERR_SHUTDOWN_AUDIT      (-18)
#define TB376FC_CAM_ERR_NOMEM               (-19)
#define TB376FC_CAM_ERR_SLEEP_ABORT         (-20)
#define TB376FC_CAM_ERR_BUSY                (-21)
#define TB376FC_CAM_ERR_STATE               (-22)
#define TB376FC_CAM_ERR_TIMEOUT             (-23)

typedef enum Tb376fcCamBootMode {
    TB376FC_CAM_MODE_OFF           = 0,  /* Default: 100% INERT (0 MMIO/rails/clocks/allocs)  */
    TB376FC_CAM_MODE_PHASE1        = 1,  /* Phase 1: Sync CCI0 chip-ID probe + force-OFF      */
    TB376FC_CAM_MODE_PHASE2A       = 2,  /* Phase 2A: Async TPG13 -> IFE-Lite0 RDI DMA        */
    TB376FC_CAM_MODE_PHASE1_ASYNC  = 3,  /* Phase 1A: Async post-USB-DBG Rear+Front probe     */
    TB376FC_CAM_MODE_PHASE2B       = 4,  /* Phase 2B: Async Front GC08A8 -> CSIPHY0 -> RDI0   */
    TB376FC_CAM_MODE_PHASE2B_REAR  = 5,  /* Phase 2B Rear: Async Rear OV13B10 -> CSIPHY3      */
    TB376FC_CAM_MODE_RING_SELFTEST = 6,  /* Async 60-frame 4-buf RDI ring self-test   */
    TB376FC_CAM_MODE_SERVICE       = 7   /* Register Tb376fcCameraService (0 mW idle) */
} Tb376fcCamBootMode;

typedef enum Tb376fcCamFrontSource {
    TB376FC_CAM_FRONT_NONE     = 0,
    TB376FC_CAM_FRONT_OV08F10  = 1,  /* O-Film OV08F10 (0x20/0x10, 0x0001==0x0846, 2-lane) */
    TB376FC_CAM_FRONT_GC08A8   = 2   /* Sunwin GC08A8  (0x62/0x31, 0x03F0==0x08A8, 4-lane) */
} Tb376fcCamFrontSource;

/* ============================================================================
 * Absolute Hardware Safety Constants (Watchdog, Thermal, Flash, Forbidden PAs)
 * ============================================================================ */
/* Async post-USB-DBG worker delay for Phase 2A/2B (USB-DBG 05ac:12a8 connects ~9.5s) */
#define TB376FC_CAM_ASYNC_DELAY_MS           UINT32_C(16000)       /* 16.0 s interruptible wait */
#define TB376FC_CAM_ASYNC_SLICE_MS           UINT32_C(100)         /* 100 ms sleep-check slice  */
#define TB376FC_CAM_CHECKPOINT_FLUSH_MS      UINT32_C(40)          /* 40 ms USB-DBG log flush   */
#define TB376FC_CAM_P1A_CHECKPOINT_FLUSH_MS  UINT32_C(30)          /* 30 ms P1A USB-DBG flush   */
#define TB376FC_CAM_P2B_CHECKPOINT_FLUSH_MS  UINT32_C(25)          /* 25 ms P2B USB-DBG flush   */
#define TB376FC_CAM_VRM_PRESET_SETTLE_US     UINT32_C(200)         /* 200 us VRM VSET settle    */
#define TB376FC_CAM_WATCHDOG_NS              UINT64_C(2000000000)  /* 2.0 s hard auto-shutdown */
/* SM8735P SoC-die TSENS0..3 Tj ceiling: SpringBoard/GPU routinely peaks 75-83 degC die Tj
 * under active camera + UI workloads (SM8735P Tj_max 110-115 degC). Use instantaneous temp
 * with hysteresis for 15fps warn (85.0 degC set / 80.0 degC clear) and 95.0 degC hard cutoff. */
#define TB376FC_CAM_THERMAL_WARN_DC          INT32_C(850)          /* 85.0 degC warn set       */
#define TB376FC_CAM_THERMAL_WARN_CLR_DC      INT32_C(800)          /* 80.0 degC warn clear     */
#define TB376FC_CAM_THERMAL_CUTOFF_DC        INT32_C(950)          /* 95.0 degC hard cutoff    */
#define TB376FC_CAM_FLASH_LOCKED_MA          UINT32_C(0)           /* pmxr2230_flash LOCKED 0mA */

/* 36-bit PA ceiling & forbidden regions (_MASTER_PLAN §2.1 + spec_a7_camera §1.4/§4) */
#define TB376FC_CAM_PA_MIN                   UINT64_C(0x00100000)
#define TB376FC_CAM_PA_36BIT_LIMIT           UINT64_C(0x1000000000)
#define TB376FC_CAM_TLMM_FORBID_BASE         UINT64_C(0x0f000000)
#define TB376FC_CAM_TLMM_FORBID_END          UINT64_C(0x0f100000)
#define TB376FC_CAM_TLMM_SAFE_BASE           UINT64_C(0x0f100000)
#define TB376FC_CAM_TLMM_SAFE_END            UINT64_C(0x0f200000)
#define TB376FC_CAM_TLMM_GPIO_STRIDE         UINT64_C(0x00001000)
#define TB376FC_CAM_SPMI_WR_FORBID_BASE      UINT64_C(0x0c500000)
#define TB376FC_CAM_SPMI_WR_FORBID_END       UINT64_C(0x0c900000)

/* Forbidden DRAM carveouts (TZ/QTEE/ICP camera_region/disp_rdump/splash/high-tail) */
#define TB376FC_CAM_FORBID_TZ0_BASE          UINT64_C(0x80000000)
#define TB376FC_CAM_FORBID_TZ0_END           UINT64_C(0x81300000)
#define TB376FC_CAM_FORBID_TZ1_BASE          UINT64_C(0x81c00000)
#define TB376FC_CAM_FORBID_TZ1_END           UINT64_C(0x82800000)
#define TB376FC_CAM_FORBID_CAMFW_BASE        UINT64_C(0x94e00000)  /* covers 0x94f00000 & 0x95700000 */
#define TB376FC_CAM_FORBID_CAMFW_END         UINT64_C(0x9cf00000)
#define TB376FC_CAM_FORBID_TZ2_BASE          UINT64_C(0xd8000000)
#define TB376FC_CAM_FORBID_TZ2_END           UINT64_C(0xd8600000)
#define TB376FC_CAM_FORBID_TZ3_BASE          UINT64_C(0xf3800000)
#define TB376FC_CAM_FORBID_TZ3_END           UINT64_C(0xfc800000)
#define TB376FC_CAM_FORBID_RDUMP_BASE        UINT64_C(0xfc800000)  /* disp_rdump + splash */
#define TB376FC_CAM_FORBID_RDUMP_END         UINT64_C(0xff300000)
#define TB376FC_CAM_FORBID_TZ4_BASE          UINT64_C(0xff800000)
#define TB376FC_CAM_FORBID_TZ4_END           UINT64_C(0xffe00000)
#define TB376FC_CAM_FORBID_HITAIL_BASE       UINT64_C(0x9f4110000)
#define TB376FC_CAM_FORBID_HITAIL_END        UINT64_C(0xa00000000)

/* ============================================================================
 * Verified TB376FC Camera TLMM GPIOs (running.dts + pinctrl-tuna.ko)
 * ============================================================================ */
#define TB376FC_CAM_GPIO_FRONT_RST           UINT32_C(3)   /* CAM_RESET3, func=0 gpio */
#define TB376FC_CAM_GPIO_REAR_RST            UINT32_C(28)  /* CAM_RESET1, func=0 gpio */
#define TB376FC_CAM_GPIO_FRONT_VANA          UINT32_C(59)  /* camera_ldo_front_avdd_en, func=0 */
#define TB376FC_CAM_GPIO_REAR_MCLK           UINT32_C(64)  /* CAMIF_MCLK0, func=1 cam_mclk */
#define TB376FC_CAM_GPIO_FRONT_MCLK          UINT32_C(65)  /* CAMIF_MCLK1, func=1 cam_mclk */
#define TB376FC_CAM_GPIO_CCI0_SDA0           UINT32_C(70)  /* cci_i2c_sda0, func=1 */
#define TB376FC_CAM_GPIO_CCI0_SCL0           UINT32_C(71)  /* cci_i2c_scl0, func=1 */
#define TB376FC_CAM_GPIO_CCI0_SDA1           UINT32_C(72)  /* cci_i2c_sda1, func=1 */
#define TB376FC_CAM_GPIO_CCI0_SCL1           UINT32_C(73)  /* cci_i2c_scl1, func=1 */
#define TB376FC_CAM_GPIO_REAR_VANA           UINT32_C(74)  /* camera_ldo_main_avdd_en, func=0 */

#define TB376FC_CAM_TLMM_REG_CFG             UINT32_C(0x0000)
#define TB376FC_CAM_TLMM_REG_IN_OUT          UINT32_C(0x0004)
#define TB376FC_CAM_TLMM_PULL_NONE           UINT32_C(0)
#define TB376FC_CAM_TLMM_PULL_DOWN           UINT32_C(1)
#define TB376FC_CAM_TLMM_PULL_UP             UINT32_C(3)
#define TB376FC_CAM_TLMM_FUNC_GPIO           UINT32_C(0)
#define TB376FC_CAM_TLMM_FUNC_ALT1           UINT32_C(1)   /* verified cam_mclk & cci_i2c_* in pinctrl-tuna.ko */
#define TB376FC_CAM_TLMM_DRV_2MA             UINT32_C(0)   /* bits [8:6] = 0 -> 2 mA */
#define TB376FC_CAM_TLMM_CFG_OE              (UINT32_C(1) << 9)
#define TB376FC_CAM_TLMM_CFG_EGPIO_PRESENT   (UINT32_C(1) << 11)   /* pinctrl-msm.ko bit 11 */
#define TB376FC_CAM_TLMM_CFG_EGPIO_ENABLE    (UINT32_C(1) << 12)   /* qcom,apps=1 / remote=0 */
#define TB376FC_CAM_TLMM_CFG_I2C_PULL        (UINT32_C(1) << 13)
#define TB376FC_CAM_TLMM_IO_OUT_BIT          (UINT32_C(1) << 1)
#define TB376FC_CAM_TLMM_IO_IN_BIT           (UINT32_C(1) << 0)

/* ============================================================================
 * Verified SM8735P Apps RSC DRV2 RPMh & cmd-db Addresses (cmd-db.txt)
 * ============================================================================ */
#define TB376FC_CAM_RPMH_RSC_BASE            UINT64_C(0x17a20000)
#define TB376FC_CAM_RPMH_RSC_SIZE            UINT64_C(0x00010000)
#define TB376FC_CAM_RPMH_TCS_OFFSET          UINT32_C(0x00000d00)
#define TB376FC_CAM_RPMH_TCS_DISTANCE        UINT32_C(0x000002a0)
#define TB376FC_CAM_RPMH_ACTIVE_TCS_COUNT    UINT32_C(3) /* running.dts qcom,tcs-config = <2 3 ...> */
#define TB376FC_CAM_RPMH_V3_CMD_STAT_OFF     UINT32_C(0x40)
#define TB376FC_CAM_RPMH_V27_CMD_STAT_OFF    UINT32_C(0x3c)
#define TB376FC_CAM_RPMH_CMD_STAT_ISSUED     (UINT32_C(1) << 8)
#define TB376FC_CAM_RPMH_CMD_STAT_COMPL      (UINT32_C(1) << 16)
#define TB376FC_CAM_RPMH_MSGID_WRITE_WAIT    UINT32_C(0x00010108)
#define TB376FC_CAM_RPMH_MSGID_WRITE_FIRE    UINT32_C(0x00010008)
#define TB376FC_CAM_RPMH_TCS_CTRL_SYNC       (UINT32_C(1) << 16)
#define TB376FC_CAM_RPMH_TCS_CTRL_TRIGGER    (UINT32_C(1) << 24)

/* VRM register offsets from resource base */
#define TB376FC_CAM_VRM_REG_VOLTAGE          UINT32_C(0x00)
#define TB376FC_CAM_VRM_REG_ENABLE           UINT32_C(0x04)
#define TB376FC_CAM_VRM_REG_MODE             UINT32_C(0x08)
#define TB376FC_CAM_VRM_MODE_LPM             UINT32_C(0x04)
#define TB376FC_CAM_VRM_MODE_HPM             UINT32_C(0x07)

/* Dedicated camera-only VRM rails (ALLOWED to enable & MUST disable when idle) */
#define TB376FC_CAM_VRM_ADDR_LDOG1           UINT32_C(0x00041e00)  /* pm_v6g_l1: cam_vio 1.80 V */
#define TB376FC_CAM_VRM_ADDR_LDOD3           UINT32_C(0x00041100)  /* pm_v6d_l3: Rear cam_vdig 1.21 V */
#define TB376FC_CAM_VRM_ADDR_LDOD1           UINT32_C(0x00041000)  /* pm_v6d_l1: Front cam_vdig 1.21 V */
#define TB376FC_CAM_VRM_ADDR_LDOB14          UINT32_C(0x00043400)  /* pmxr2230_l14: Rear cam_vaf 2.80 V */

#define TB376FC_CAM_VRM_MV_VIO               UINT32_C(1800)
#define TB376FC_CAM_VRM_MV_VDIG              UINT32_C(1210)
#define TB376FC_CAM_VRM_MV_VAF               UINT32_C(2800)

/* Shared PHY & SoC rails — NEVER DISABLE! (UFS/USB/DSI/DP/VPU/Audio consumers) */
#define TB376FC_CAM_VRM_ADDR_LDOB2_SHARED    UINT32_C(0x00040500)  /* pmxr2230_l2 0.88 V — FORBIDDEN TO DISABLE */
#define TB376FC_CAM_VRM_ADDR_LDOB4_SHARED    UINT32_C(0x00040e00)  /* pmxr2230_l4 1.20 V — FORBIDDEN TO DISABLE */
#define TB376FC_CAM_ARC_ADDR_CX_LVL          UINT32_C(0x00030000)
#define TB376FC_CAM_ARC_ADDR_MX_LVL          UINT32_C(0x00030010)
#define TB376FC_CAM_ARC_ADDR_MMCX_LVL        UINT32_C(0x00030080)  /* hlvl 6 = NOM_L1 (0x140) */
#define TB376FC_CAM_ARC_ADDR_MXC_LVL         UINT32_C(0x000300a0)  /* hlvl 8 = NOM_L1 (0x140) */
#define TB376FC_CAM_BCM_ADDR_MM0             UINT32_C(0x00050028)
#define TB376FC_CAM_RPMH_ARC_MMCX_NOM_L1     UINT32_C(6)
#define TB376FC_CAM_RPMH_ARC_MXC_NOM_L1      UINT32_C(8)
#define TB376FC_CAM_RPMH_BCM_MM0_ACTIVE      UINT32_C(0x60004001)

typedef enum Tb376fcCamRailId {
    TB376FC_CAM_RAIL_LDOG1  = 0,  /* cam_vio (dedicated, refcounted rear+front) */
    TB376FC_CAM_RAIL_LDOD3  = 1,  /* rear cam_vdig (dedicated) */
    TB376FC_CAM_RAIL_LDOD1  = 2,  /* front cam_vdig (dedicated) */
    TB376FC_CAM_RAIL_LDOB14 = 3,  /* rear cam_vaf VCM (dedicated) */
    TB376FC_CAM_RAIL_LDOB2  = 4,  /* SHARED UFS/USB/DSI/CSI 0.9V — NEVER DISABLE! */
    TB376FC_CAM_RAIL_LDOB4  = 5   /* SHARED UFS/USB/DSI/CSI 1.2V — NEVER DISABLE! */
} Tb376fcCamRailId;

/* ============================================================================
 * Verified On-SoC TSENS v2 RO Thermal Sensors (Tb376fcSmartBattery.h)
 * ============================================================================ */
#define TB376FC_CAM_TSENS_COUNT              UINT32_C(4)
#define TB376FC_CAM_TSENS_MAX_SENSORS        UINT32_C(16)
#define TB376FC_CAM_TSENS_MAP_SIZE           UINT64_C(0x00001000)
#define TB376FC_CAM_TSENS0_SROT_BASE         UINT64_C(0x0c222000)
#define TB376FC_CAM_TSENS0_TM_BASE           UINT64_C(0x0c228000)
#define TB376FC_CAM_TSENS_SROT_CTRL_OFF      UINT32_C(0x004)
#define TB376FC_CAM_TSENS_SROT_EN_BIT        UINT32_C(0x00000001)
#define TB376FC_CAM_TSENS_TM_SN_STATUS_OFF   UINT32_C(0x0a0)
#define TB376FC_CAM_TSENS_SN_VALID_BIT       (UINT32_C(1) << 21)
#define TB376FC_CAM_TSENS_SN_TEMP_MASK       UINT32_C(0x00000fff)

/* ============================================================================
 * Verified Camera Clock Controllers (GCC, CAMBISTMCLKCC, CAMCC, CAMCC_CRM)
 * ============================================================================ */
/* GCC Camera Bridge (0x00100000, verified gcc-tuna.ko) */
#define TB376FC_CAM_GCC_BASE                 UINT64_C(0x00100000)
#define TB376FC_CAM_GCC_CAM_WIN_BASE         UINT64_C(0x00126000)
#define TB376FC_CAM_GCC_CAM_WIN_SIZE         UINT64_C(0x00001000)
#define TB376FC_CAM_GCC_CAMERA_AHB_OFF       UINT32_C(0x0004)  /* +0x26004 */
#define TB376FC_CAM_GCC_QMIP_NRT_AHB_OFF     UINT32_C(0x0008)  /* +0x26008 */
#define TB376FC_CAM_GCC_QMIP_RT_AHB_OFF      UINT32_C(0x000c)  /* +0x2600c */
#define TB376FC_CAM_GCC_QMIP_CMD_AHB_OFF     UINT32_C(0x0010)  /* +0x26010 */
#define TB376FC_CAM_GCC_HF_AXI_OFF           UINT32_C(0x0014)  /* +0x26014 */
#define TB376FC_CAM_GCC_SF_AXI_OFF           UINT32_C(0x0024)  /* +0x26024 */
#define TB376FC_CAM_GCC_CAMERA_XO_OFF        UINT32_C(0x0034)  /* +0x26034 */
#define TB376FC_CAM_GCC_MCLK_WIN_BASE        UINT64_C(0x001a0000)
#define TB376FC_CAM_GCC_MCLK_WIN_SIZE        UINT64_C(0x00001000)
#define TB376FC_CAM_GCC_MCLK_AHB_OFF         UINT32_C(0x0004)  /* +0xa0004 (gcc_tuna_probe: cambistmclkcc AHB) */

/* Standard QTI CBCR / RCG2 / GDSC bitfields */
#define TB376FC_CAM_CBCR_CLK_ENABLE          (UINT32_C(1) << 0)
#define TB376FC_CAM_CBCR_CLK_OFF             (UINT32_C(1) << 31)
#define TB376FC_CAM_RCG_CMD_UPDATE           (UINT32_C(1) << 0)
#define TB376FC_CAM_RCG_CMD_ROOT_EN          (UINT32_C(1) << 1)
#define TB376FC_CAM_RCG_CFG_SRC_SHIFT        8U
#define TB376FC_CAM_RCG_CFG_MODE_DUAL_EDGE   (UINT32_C(2) << 12)
#define TB376FC_CAM_GDSCR_SW_COLLAPSE        (UINT32_C(1) << 0)
#define TB376FC_CAM_GDSCR_HW_CONTROL         (UINT32_C(1) << 1)
#define TB376FC_CAM_GDSCR_PWR_ON             (UINT32_C(1) << 31)

/* CAMBISTMCLKCC (0x01760000, verified cambistmclkcc-tuna.ko) */
#define TB376FC_CAM_MCLKCC_BASE              UINT64_C(0x01760000)
#define TB376FC_CAM_MCLKCC_SIZE              UINT64_C(0x00006000)
/* Rivian Evo PLL0 (+0x0000): L=0x32 (960 MHz), reg offsets from clk_alpha_pll_regs[+0x145] */
#define TB376FC_CAM_MCLKCC_PLL0_MODE         UINT32_C(0x0000)
#define TB376FC_CAM_MCLKCC_PLL0_OPMODE       UINT32_C(0x0004)
#define TB376FC_CAM_MCLKCC_PLL0_L_VAL        UINT32_C(0x0010)  /* 0x32 = 50 -> 960 MHz */
#define TB376FC_CAM_MCLKCC_PLL0_USER_CTL     UINT32_C(0x0014)  /* 0x00000000 */
#define TB376FC_CAM_MCLKCC_PLL0_USER_CTL_U   UINT32_C(0x0018)  /* 0x00000000 */
#define TB376FC_CAM_MCLKCC_PLL0_CONFIG_CTL   UINT32_C(0x001c)  /* 0x10000030 */
#define TB376FC_CAM_MCLKCC_PLL0_CONFIG_CTL_U UINT32_C(0x0020)  /* 0x80890263 */
#define TB376FC_CAM_MCLKCC_PLL0_CONFIG_CTL_U1 UINT32_C(0x0024) /* 0x00000217 */
#define TB376FC_CAM_MCLKCC_PLL0_TEST_CTL     UINT32_C(0x0028)  /* 0x00000000 */
#define TB376FC_CAM_MCLKCC_PLL0_TEST_CTL_U   UINT32_C(0x002c)  /* 0x00000001 */
#define TB376FC_CAM_MCLKCC_PLL0_STATUS       UINT32_C(0x000c)
#define TB376FC_CAM_PLL_MODE_OUTCTRL         (UINT32_C(1) << 0)
#define TB376FC_CAM_PLL_MODE_BYPASSNL        (UINT32_C(1) << 1)
#define TB376FC_CAM_PLL_MODE_RESET_N         (UINT32_C(1) << 2)
#define TB376FC_CAM_PLL_MODE_LOCK_DET        (UINT32_C(1) << 31)
#define TB376FC_CAM_PLL_OPMODE_RUN           UINT32_C(0x01)
/* MCLK0 / MCLK1 RCG + CBCR (24.000 MHz: src=1 -> cfg=3, pre_div=19, m=1, n=4) */
#define TB376FC_CAM_MCLK0_CMD_RCGR           UINT32_C(0x4000)
#define TB376FC_CAM_MCLK0_CFG_RCGR           UINT32_C(0x4004)
#define TB376FC_CAM_MCLK0_M                  UINT32_C(0x4008)
#define TB376FC_CAM_MCLK0_N                  UINT32_C(0x400c)
#define TB376FC_CAM_MCLK0_D                  UINT32_C(0x4010)
#define TB376FC_CAM_MCLK0_CBCR               UINT32_C(0x4018)
#define TB376FC_CAM_MCLK1_CMD_RCGR           UINT32_C(0x401c)
#define TB376FC_CAM_MCLK1_CFG_RCGR           UINT32_C(0x4020)
#define TB376FC_CAM_MCLK1_M                  UINT32_C(0x4024)
#define TB376FC_CAM_MCLK1_N                  UINT32_C(0x4028)
#define TB376FC_CAM_MCLK1_D                  UINT32_C(0x402c)
#define TB376FC_CAM_MCLK1_CBCR               UINT32_C(0x4034)
#define TB376FC_CAM_MCLK_24M_CFG_SRC         UINT32_C(3)
#define TB376FC_CAM_MCLK_24M_PRE_DIV         UINT32_C(19)
#define TB376FC_CAM_MCLK_24M_M               UINT32_C(1)
#define TB376FC_CAM_MCLK_24M_N               UINT32_C(4)

/* CAMCC (0x0ade0000, verified camcc-tuna.ko) */
#define TB376FC_CAM_CAMCC_BASE               UINT64_C(0x0ade0000)
#define TB376FC_CAM_CAMCC_SIZE               UINT64_C(0x00020000)
/* Lucid Evo PLL0 (+0x0000): L=0x3e, alpha=0x8000 -> 1200 MHz (even=600 MHz, odd=400 MHz) */
#define TB376FC_CAM_CAMCC_PLL0_MODE          UINT32_C(0x0000)
#define TB376FC_CAM_CAMCC_PLL0_OPMODE        UINT32_C(0x0004)
#define TB376FC_CAM_CAMCC_PLL0_L_VAL         UINT32_C(0x0010)  /* 0x0044003e (cal_l<<16 | L) */
#define TB376FC_CAM_CAMCC_PLL0_ALPHA_VAL     UINT32_C(0x0014)  /* 0x00008000 */
#define TB376FC_CAM_CAMCC_PLL0_USER_CTL      UINT32_C(0x0018)  /* 0x00008400 (even=div2, odd=div3) */
#define TB376FC_CAM_CAMCC_PLL0_USER_CTL_U    UINT32_C(0x001c)  /* 0x00000005 */
#define TB376FC_CAM_CAMCC_PLL0_CONFIG_CTL    UINT32_C(0x0020)  /* 0x20485699 */
#define TB376FC_CAM_CAMCC_PLL0_CONFIG_CTL_U  UINT32_C(0x0024)  /* 0x00182261 */
#define TB376FC_CAM_CAMCC_PLL0_CONFIG_CTL_U1 UINT32_C(0x0028)  /* 0x82aa299c */
/* GDSC & AHB/CCI/IFE-Lite clocks */
#define TB376FC_CAM_CAMCC_TITAN_TOP_GDSCR    UINT32_C(0x1134c)
#define TB376FC_CAM_CAMCC_TITAN_TOP_CFG_GDSC UINT32_C(0x11350) /* POLL_CFG_GDSCR (+4) */
#define TB376FC_CAM_CAMCC_SLOW_AHB_RCGR      UINT32_C(0x10100) /* 80 MHz: cfg_src=2, pre_div=14 */
#define TB376FC_CAM_CAMCC_FAST_AHB_RCGR      UINT32_C(0x100dc) /* 200 MHz: cfg_src=2, pre_div=5 */
#define TB376FC_CAM_CAMCC_CORE_AHB_CBCR      UINT32_C(0x11360)
#define TB376FC_CAM_CAMCC_PROBE_KEEP0_CBCR   UINT32_C(0x1137c)
#define TB376FC_CAM_CAMCC_PROBE_KEEP1_CBCR   UINT32_C(0x11398)
#define TB376FC_CAM_CAMCC_TOP_FAST_AHB_CBCR  UINT32_C(0x1139c)
#define TB376FC_CAM_CAMCC_CAM_TOP_AHB_CBCR   UINT32_C(0x113ac)
#define TB376FC_CAM_CAMCC_PROBE_KEEP2_CBCR   UINT32_C(0x113c0)
#define TB376FC_CAM_CAMCC_PROBE_KEEP3_CBCR   UINT32_C(0x113c4)
#define TB376FC_CAM_CAMCC_CCI0_RCGR          UINT32_C(0x1126c) /* 37.5 MHz: cfg_src=2, pre_div=31 */
#define TB376FC_CAM_CAMCC_CCI0_CBCR          UINT32_C(0x11284)
#define TB376FC_CAM_CAMCC_CSI0PHYTIMER_RCGR  UINT32_C(0x10000) /* 400 MHz: cfg_src=1 (PLL0 1200), hid=5 */
#define TB376FC_CAM_CAMCC_CSI0PHYTIMER_CBCR  UINT32_C(0x10018)
#define TB376FC_CAM_CAMCC_CSIPHY0_CBCR       UINT32_C(0x1001c)
#define TB376FC_CAM_CAMCC_CSID_CSIPHY_RX_CB  UINT32_C(0x10020)
#define TB376FC_CAM_CAMCC_CSI3PHYTIMER_RCGR  UINT32_C(0x10064) /* 400 MHz: cfg_src=1 (PLL0 1200), hid=5 */
#define TB376FC_CAM_CAMCC_CSI3PHYTIMER_CBCR  UINT32_C(0x1007c)
#define TB376FC_CAM_CAMCC_CSIPHY3_CBCR       UINT32_C(0x10080)
#define TB376FC_CAM_CAMCC_CPHY_RX_RCGR       UINT32_C(0x11068) /* CRM-managed (CFG_RCGR at +0x1106c) */
#define TB376FC_CAM_CAMCC_IFE_LITE_RCGR      UINT32_C(0x11150) /* 480 MHz (PLL0 1200/2.5): cfg_src=1, hid=4 (MMCX NOM_L1) */
#define TB376FC_CAM_CAMCC_IFE_LITE_CBCR      UINT32_C(0x11168)
#define TB376FC_CAM_CAMCC_CAMNOC_RT_IFEL_CB  UINT32_C(0x11178)
#define TB376FC_CAM_CAMCC_IFE_LITE_CSID_RCGR UINT32_C(0x1117c) /* 480 MHz (PLL0 1200/2.5): cfg_src=1, hid=4 (MMCX NOM_L1) */
#define TB376FC_CAM_CAMCC_IFE_LITE_CSID_CBCR UINT32_C(0x11194)
#define TB376FC_CAM_CAMCC_IFE_LITE_CPHY_CBCR UINT32_C(0x111a4)
#define TB376FC_CAM_CAMCC_IFE_LITE_AHB_CBCR  UINT32_C(0x111a8)
#define TB376FC_CAM_CAMCC_CAMNOC_RT_AXI_RCGR UINT32_C(0x112e8) /* CRM-managed (CFG_RCGR at +0x112ec) */
#define TB376FC_CAM_CAMCC_CAMNOC_RT_AXI_CBCR UINT32_C(0x11300)

/* CAM_CRM / CAMCC_CRM (0x0adcb000, size 0x5000 covering base/crm_b/crm_c/common;
 * binary-verified running.dts + camcc-tuna.ko + crm-v2.ko cam_crm_desc_v2 + clk-qcom.ko!):
 *   - running.dts: qcom,sw-drv-ids = <0x00> (drv_id=0). HW DRV (+0x000) is NOT SW DRV!
 *   - SW DRV0 perf_ol (cam_crm_desc_v2+0x180): base=0x11c, drv_stride=0x29c, vcd_stride=0x20,
 *     ACTIVE=+0x00, SLEEP=+0x04, WAKE=+0x08. cam_cc_cphy_rx_clk_src (VCD 7):
 *     ACTIVE=0x01fc, SLEEP=0x0200, WAKE=0x0204 (raw OL, NO BIT(31)).
 *     qcom_find_crm_freq_index is 1-indexed: OL=0 XO(19.2M), OL=1 ftbl[0](266.7M), OL=2 ftbl[1](400M).
 *   - SW DRV0 bw_vote (cam_crm_desc_v2+0x1c0): base=0x11c, drv_stride=0x29c, nd_stride=0x10,
 *     ACTIVE=+0x100, SLEEP=+0x104, WAKE=+0x108. cam_cc_camnoc_rt_axi_clk_src (node 0):
 *     ACTIVE=0x021c, SLEEP=0x0220, WAKE=0x0224. clk_rcg2_vote_bw + crm_send_cmd (wait=1 -> BIT(31)):
 *     200 MHz = 0xe00000c8 (0x600000c8 | BIT(31)), release = 0xe0000000 (0x60000000 | BIT(31)).
 *   - Live readbacks (within 0x0adcb000..0x0add0000):
 *     crm_c (0x0adcd600 = +0x2600): curr_perf_ol(VCD 7) = 0x2600 + 7*0x210 + 0x6c = +0x34dc (bits[2:0])
 *     common (0x0adcfd00 = +0x4d00): CRM_ENABLE = +0x4d0c */
#define TB376FC_CAM_CRM_BASE                 UINT64_C(0x0adcb000)
#define TB376FC_CAM_CRM_SIZE                 UINT64_C(0x00005000)
#define TB376FC_CAM_CRMC_OFFSET              UINT32_C(0x0000)      /* CAM_CRM base = 0x0adcb000 */
#define TB376FC_CAM_CRMC_CPHY_RX_PERF_OL_OFF UINT32_C(0x01fc)      /* SW DRV0 perf_ol VCD 7 ACTIVE (0x11c + 7*0x20 + 0x0) */
#define TB376FC_CAM_CRMC_CPHY_RX_SLEEP_OFF   UINT32_C(0x0200)      /* SW DRV0 perf_ol VCD 7 SLEEP  (0x11c + 7*0x20 + 0x4) */
#define TB376FC_CAM_CRMC_CPHY_RX_WAKE_OFF    UINT32_C(0x0204)      /* SW DRV0 perf_ol VCD 7 WAKE   (0x11c + 7*0x20 + 0x8) */
#define TB376FC_CAM_CRMC_CPHY_RX_OL_400M     UINT32_C(2)           /* 1-indexed OL=2 -> ftbl[1] = 400 MHz (lowsvs) */
#define TB376FC_CAM_CRMC_CPHY_RX_OL_480M     UINT32_C(3)           /* 1-indexed OL=3 -> ftbl[2] = 480 MHz (svs/nom, MMCX NOM_L1) */
#define TB376FC_CAM_CRMB_CAMNOC_RT_BW_OFF    UINT32_C(0x021c)      /* SW DRV0 bw_vote node 0 ACTIVE (0x11c + 0x100) */
#define TB376FC_CAM_CRMB_CAMNOC_RT_SLEEP_OFF UINT32_C(0x0220)      /* SW DRV0 bw_vote node 0 SLEEP  (0x11c + 0x104) */
#define TB376FC_CAM_CRMB_CAMNOC_RT_WAKE_OFF  UINT32_C(0x0224)      /* SW DRV0 bw_vote node 0 WAKE   (0x11c + 0x108) */
#define TB376FC_CAM_CRMB_BW_200M_VOTE        UINT32_C(0xe00000c8)  /* 0x600000c8 (200 MHz IB) | BIT(31) trigger */
#define TB376FC_CAM_CRMB_BW_400M_VOTE        UINT32_C(0xe0000190)  /* 0x60000190 (400 MHz IB) | BIT(31) trigger */
#define TB376FC_CAM_CRMB_BW_ZERO_VOTE        UINT32_C(0xe0000000)  /* 0x60000000 (0 MHz) | BIT(31) release trigger */
#define TB376FC_CAM_CRMC_CPHY_RX_CURR_OL_OFF UINT32_C(0x34dc)      /* crm_c + 7*0x210 + 0x6c (0x0adce4dc) bits[2:0] */
#define TB376FC_CAM_CRM_COMMON_EN_OFF        UINT32_C(0x4d0c)      /* common + 0x0c (0x0adcfd0c) CRM_ENABLE */
#define TB376FC_CAM_CAMCC_CAMNOC_XO_CBCR     UINT32_C(0x11324)
#define TB376FC_CAM_CAMCC_TITAN_SLEEP_CBCR   UINT32_C(0x11348)

/* ============================================================================
 * Verified CAM_CCI0 (0x0ac7b000, verified camera.ko cam_cci_*)
 * ============================================================================ */
#define TB376FC_CAM_CCI0_BASE                UINT64_C(0x0ac7b000)
#define TB376FC_CAM_CCI0_SIZE                UINT64_C(0x00001000)
#define TB376FC_CAM_CCI_HW_VERSION           UINT32_C(0x0000)
#define TB376FC_CAM_CCI_RESET_CMD            UINT32_C(0x0004)
#define TB376FC_CAM_CCI_QUEUE_START          UINT32_C(0x0008)
#define TB376FC_CAM_CCI_HALT_REQ             UINT32_C(0x0034)
#define TB376FC_CAM_CCI_RESET_GLOBAL_VAL     UINT32_C(0x0f73f3f7)
#define TB376FC_CAM_CCI_RESET_M0_VAL         UINT32_C(0x000003f1)
#define TB376FC_CAM_CCI_RESET_M1_VAL         UINT32_C(0x0003f001)

/* Master m (0->0x100, 1->0x200) registers */
#define TB376FC_CAM_CCI_M_SCL_CTL(m)         (UINT32_C(0x0100) + ((m) * UINT32_C(0x0100)))
#define TB376FC_CAM_CCI_M_SDA_CTL_0(m)       (UINT32_C(0x0104) + ((m) * UINT32_C(0x0100)))
#define TB376FC_CAM_CCI_M_SDA_CTL_1(m)       (UINT32_C(0x0108) + ((m) * UINT32_C(0x0100)))
#define TB376FC_CAM_CCI_M_SDA_CTL_2(m)       (UINT32_C(0x010c) + ((m) * UINT32_C(0x0100)))
#define TB376FC_CAM_CCI_M_MISC_CTL(m)        (UINT32_C(0x0110) + ((m) * UINT32_C(0x0100)))
#define TB376FC_CAM_CCI_M_READ_DATA(m)       (UINT32_C(0x0118) + ((m) * UINT32_C(0x0100)))
#define TB376FC_CAM_CCI_M_READ_BUF_LEVEL(m)  (UINT32_C(0x011c) + ((m) * UINT32_C(0x0100)))
#define TB376FC_CAM_CCI_M_READ_BUF_THR(m)    (UINT32_C(0x0120) + ((m) * UINT32_C(0x0100)))

/* Master m, Queue q (0=write, 1=read) registers (verified camera.ko cam_cci_read @ 0x15ba28/0x15ba40) */
#define TB376FC_CAM_CCI_Q_BASE(m, q)         (UINT32_C(0x0300) + ((m) * UINT32_C(0x0200)) + ((q) * UINT32_C(0x0100)))
#define TB376FC_CAM_CCI_Q_EXEC_WORD_CNT(m,q) (TB376FC_CAM_CCI_Q_BASE((m), (q)) + UINT32_C(0x00))
#define TB376FC_CAM_CCI_Q_CUR_WORD_CNT(m, q) (TB376FC_CAM_CCI_Q_BASE((m), (q)) + UINT32_C(0x04))
#define TB376FC_CAM_CCI_Q_REPORT_VAL(m, q)   (TB376FC_CAM_CCI_Q_BASE((m), (q)) + UINT32_C(0x08))
#define TB376FC_CAM_CCI_Q_LOAD_DATA(m, q)    (TB376FC_CAM_CCI_Q_BASE((m), (q)) + UINT32_C(0x10))

/* CCI IRQ registers (verified cam_cci_init & cam_cci_irq) */
#define TB376FC_CAM_CCI_IRQ_GLOBAL_CLR       UINT32_C(0x0c00)
#define TB376FC_CAM_CCI_IRQ_MASK_0           UINT32_C(0x0c04)
#define TB376FC_CAM_CCI_IRQ_CLEAR_0          UINT32_C(0x0c08)
#define TB376FC_CAM_CCI_IRQ_STATUS_0         UINT32_C(0x0c0c)
#define TB376FC_CAM_CCI_IRQ_MASK_1           UINT32_C(0x0c10)
#define TB376FC_CAM_CCI_IRQ_CLEAR_1          UINT32_C(0x0c14)
#define TB376FC_CAM_CCI_IRQ_STATUS_1         UINT32_C(0x0c18)
#define TB376FC_CAM_CCI_IRQ_MASK_0_ALL       UINT32_C(0x7fff7ff7)
#define TB376FC_CAM_CCI_IRQ_MASK_1_ALL       UINT32_C(0x00dd0000)
#define TB376FC_CAM_CCI_IRQ0_M0_RD_DONE      (UINT32_C(1) << 0)
#define TB376FC_CAM_CCI_IRQ0_M0_Q0_REP_DONE  (UINT32_C(1) << 4)   /* verified camera.ko cam_cci_irq@0x158308 */
#define TB376FC_CAM_CCI_IRQ0_M0_Q1_REP_DONE  (UINT32_C(1) << 8)   /* verified camera.ko cam_cci_irq@0x15830c */
#define TB376FC_CAM_CCI_IRQ0_M1_RD_DONE      (UINT32_C(1) << 12)
#define TB376FC_CAM_CCI_IRQ0_M1_Q0_REP_DONE  (UINT32_C(1) << 16)  /* verified camera.ko cam_cci_irq@0x1587a0 */
#define TB376FC_CAM_CCI_IRQ0_M1_Q1_REP_DONE  (UINT32_C(1) << 20)  /* verified camera.ko cam_cci_irq@0x1587a4 */
#define TB376FC_CAM_CCI_IRQ0_RST_DONE        (UINT32_C(1) << 24)
#define TB376FC_CAM_CCI_IRQ0_ERR_MASK        UINT32_C(0x7c000000)
#define TB376FC_CAM_CCI_IRQ1_M0_NACK         (UINT32_C(1) << 16)
#define TB376FC_CAM_CCI_IRQ1_M1_NACK         (UINT32_C(1) << 20)
#define TB376FC_CAM_CCI_IRQ1_M0_ERR_MASK     UINT32_C(0x000d0000)
#define TB376FC_CAM_CCI_IRQ1_M1_ERR_MASK     UINT32_C(0x00d00000)

/* CCI FIFO command opcodes (verified camera.ko cam_cci_read/cam_cci_data_queue/cam_cci_load_report_cmd) */
#define TB376FC_CAM_CCI_CMD_SET_PARAM        UINT32_C(0x1)
#define TB376FC_CAM_CCI_CMD_LOCK             UINT32_C(0x6)
#define TB376FC_CAM_CCI_CMD_UNLOCK           UINT32_C(0x7)
#define TB376FC_CAM_CCI_CMD_REPORT           UINT32_C(0x8)
#define TB376FC_CAM_CCI_CMD_REPORT_EN        UINT32_C(0x00000308) /* opcode 8 | BIT(8) IRQ | BIT(9) EN */
#define TB376FC_CAM_CCI_CMD_WRITE            UINT32_C(0x9)        /* normal I2C write with STOP */
#define TB376FC_CAM_CCI_CMD_READ             UINT32_C(0xa)
#define TB376FC_CAM_CCI_CMD_WRITE_DISABLE_P  UINT32_C(0xb)        /* write without STOP (before READ) */

/* CCI frequency modes matching running.dts (cci_0_clk_src = 37.5 MHz) */
typedef enum Tb376fcCamCciFreqMode {
    TB376FC_CAM_CCI_FREQ_100K = 0,
    TB376FC_CAM_CCI_FREQ_400K = 1,
    TB376FC_CAM_CCI_FREQ_1M   = 2
} Tb376fcCamCciFreqMode;

/* ============================================================================
 * Verified TB376FC Sensor Chip-ID Constants (spec_a7_camera.md §1.1)
 * ============================================================================ */
#define TB376FC_CAM_REAR_OV13B10_SID7        UINT8_C(0x36)  /* 8-bit 0x6C */
#define TB376FC_CAM_REAR_OV13B10_ID_REG      UINT16_C(0x300b)
#define TB376FC_CAM_REAR_OV13B10_ID_QTECH    UINT16_C(0x0d42)
#define TB376FC_CAM_REAR_OV13B10_ID_TXD      UINT16_C(0x0d43)
#define TB376FC_CAM_REAR_OV13B10_REG_SW_RST  UINT16_C(0x0103) /* 0x01=SW_RESET (+5 ms delay) */
#define TB376FC_CAM_REAR_OV13B10_REG_STREAM  UINT16_C(0x0100) /* 0x01=STREAM_ON, 0x00=STREAM_OFF */
#define TB376FC_CAM_REAR_OV13B10_REG_CBAR    UINT16_C(0x5080) /* 0x80=Standard 8-Bar Color-Bar (ov13b10.c BIT(7)), 0x00=Lens */
#define TB376FC_CAM_REAR_OV13B10_CBAR_ON     UINT8_C(0x80)
#define TB376FC_CAM_REAR_OV13B10_CBAR_OFF    UINT8_C(0x00)
#define TB376FC_CAM_REAR_OV13B10_REG_MIPI00  UINT16_C(0x4800) /* MIPI_CTRL00: 0x64=gated clk, 0x04=continuous clk + LP-11 standby */
#define TB376FC_CAM_REAR_OV13B10_MIPI_CONT   UINT8_C(0x04)    /* BIT(6:5)=00 free-running clk during active stream, BIT(2)=1 idle LP-11 */

#define TB376FC_CAM_FRONT_OV08F10_SID7       UINT8_C(0x10)  /* 8-bit 0x20 */
#define TB376FC_CAM_FRONT_OV08F10_ID_REG     UINT16_C(0x0001)
#define TB376FC_CAM_FRONT_OV08F10_ID_EXP     UINT16_C(0x0846)

#define TB376FC_CAM_FRONT_GC08A8_SID7        UINT8_C(0x31)  /* 8-bit 0x62 */
#define TB376FC_CAM_FRONT_GC08A8_ID_REG      UINT16_C(0x03f0)
#define TB376FC_CAM_FRONT_GC08A8_ID_EXP      UINT16_C(0x08a8)
#define TB376FC_CAM_FRONT_GC08A8_REG_STREAM  UINT16_C(0x0100) /* 0x01=STREAM_ON, 0x00=STREAM_OFF */
#define TB376FC_CAM_FRONT_GC08A8_REG_CBAR    UINT16_C(0x008c) /* 0x01=Color-Bar ON, 0x00=Lens */
#define TB376FC_CAM_GC08A8_REG_GROUP_HOLD    UINT16_C(0x05ce) /* 0x01=hold, 0x00=release */
#define TB376FC_CAM_GC08A8_REG_VTS_HI        UINT16_C(0x0340)
#define TB376FC_CAM_GC08A8_REG_VTS_LO        UINT16_C(0x0341)
#define TB376FC_CAM_GC08A8_REG_EXP_HI        UINT16_C(0x0202)
#define TB376FC_CAM_GC08A8_REG_EXP_LO        UINT16_C(0x0203)
#define TB376FC_CAM_GC08A8_REG_GAIN_HI       UINT16_C(0x0204)
#define TB376FC_CAM_GC08A8_REG_GAIN_LO       UINT16_C(0x0205)
#define TB376FC_CAM_GC08A8_VTS_30FPS         UINT32_C(2548)   /* 0x09f4 -> 30 fps */
#define TB376FC_CAM_GC08A8_LINE_TIME_NS      UINT32_C(13083)  /* 1e9 / (30 * 2548) */
#define TB376FC_CAM_GC08A8_DEFAULT_EXP       UINT32_C(2308)   /* 0x0904 */
#define TB376FC_CAM_GC08A8_DEFAULT_GAIN      UINT32_C(1024)   /* 4.0x (reg 0x1000) so Frame 0 isn't dark y=17 */
#define TB376FC_CAM_GC08A8_MIN_EXP           UINT32_C(4)
#define TB376FC_CAM_GC08A8_MAX_EXP           UINT32_C(2532)   /* VTS - 16 */
#define TB376FC_CAM_GC08A8_MIN_GAIN_X256     UINT32_C(256)    /* 1.0x -> 0x0400 */
#define TB376FC_CAM_GC08A8_MAX_GAIN_X256     UINT32_C(4096)   /* 16.0x -> 0x4000 */

#define TB376FC_CAM_OV13B10_REG_GROUP_HOLD   UINT16_C(0x3208) /* 0x00=start, 0x10=end, 0xa0=launch */
#define TB376FC_CAM_OV13B10_REG_VTS_HI       UINT16_C(0x380e)
#define TB376FC_CAM_OV13B10_REG_VTS_LO       UINT16_C(0x380f)
#define TB376FC_CAM_OV13B10_REG_EXP_2        UINT16_C(0x3500)
#define TB376FC_CAM_OV13B10_REG_EXP_1        UINT16_C(0x3501)
#define TB376FC_CAM_OV13B10_REG_EXP_0        UINT16_C(0x3502)
#define TB376FC_CAM_OV13B10_REG_GAIN_HI      UINT16_C(0x3508)
#define TB376FC_CAM_OV13B10_REG_GAIN_LO      UINT16_C(0x3509)
#define TB376FC_CAM_OV13B10_REG_AGAIN_TUNE   UINT16_C(0x37c9) /* factory malbec_ov13b10.so: <1.5x -> 0x64, >=1.5x -> 0x60 */
#define TB376FC_CAM_OV13B10_AGAIN_TUNE_THR   UINT32_C(384)    /* 1.5x in Q8 (1.5 * 256) */
#define TB376FC_CAM_OV13B10_AGAIN_TUNE_LO    UINT8_C(0x64)
#define TB376FC_CAM_OV13B10_AGAIN_TUNE_HI    UINT8_C(0x60)
#define TB376FC_CAM_OV13B10_VTS_30FPS        UINT32_C(3184)   /* 0x0c70 -> 30 fps */
#define TB376FC_CAM_OV13B10_LINE_TIME_NS     UINT32_C(10469)  /* 1e9 / (30 * 3184) */
#define TB376FC_CAM_OV13B10_DEFAULT_EXP      UINT32_C(3088)   /* 0x000c10 */
#define TB376FC_CAM_OV13B10_DEFAULT_GAIN     UINT32_C(1984)   /* 0x07c0 (7.75x init default) */
#define TB376FC_CAM_OV13B10_MIN_EXP          UINT32_C(4)
#define TB376FC_CAM_OV13B10_MAX_EXP          UINT32_C(3176)   /* VTS - 8 */
#define TB376FC_CAM_OV13B10_MIN_GAIN_X256    UINT32_C(256)    /* 1.0x -> 0x0100 */
#define TB376FC_CAM_OV13B10_MAX_GAIN_X256    UINT32_C(3968)   /* 15.5x -> 0x0f80 */

/* Rear OV13B10 res1 16:9 crop geometry (4208x2368 RAW10, factory malbec_qtech_ov13b10.bin) */
#define TB376FC_CAM_OV13B10_16X9_HEIGHT_PX   UINT32_C(2368)
#define TB376FC_CAM_OV13B10_16X9_IMG_CFG0    UINT32_C(0x09400149) /* (2368 << 16) | 329 */
#define TB376FC_CAM_OV13B10_16X9_FRAME_BYTES UINT32_C(12465152)   /* 5264 * 2368 = 0xbe3300 (256B aligned) */
#define TB376FC_CAM_OV13B10_16X9_ALLOC_BYTES UINT32_C(12468224)   /* 0xbe4000 (16K aligned) */

/* Continuous 4-Buffer Ring Constants */
#define TB376FC_CAM_RING_SELFTEST_FRAMES     UINT32_C(60)
#define TB376FC_CAM_RING_STALL_TIMEOUT_NS    UINT64_C(1500000000) /* 1.5 s max per-frame stall (< 2.2 s userspace recovery) */
#define TB376FC_CAM_SOFT_REC_STALL_NS        UINT64_C(150000000)  /* 150 ms (~4.5 frames @ 30fps) RDI0 stall soft-rec trigger */
#define TB376FC_CAM_SOFT_REC_COOLDOWN_NS     UINT64_C(150000000)  /* 150 ms minimum gap between consecutive soft-recoveries */
#define TB376FC_CAM_SOFT_REC_WINDOW_NS       UINT64_C(1000000000) /* 1.0 s rate-limit window for soft-recoveries */
#define TB376FC_CAM_SOFT_REC_MAX_PER_SEC     UINT32_C(2)          /* <= 2 soft-recoveries per 1.0 s window */
#define TB376FC_CAM_SOFT_REC_MAX_PER_STREAM  UINT32_C(8)          /* <= 8 soft-recoveries per stream before err=-17 escalation */
#define TB376FC_CAM_SOFT_REC_REASON_IMG_VIOL UINT32_C(1)          /* VFE_BUS_IMG_VIOL_STATUS != 0 */
#define TB376FC_CAM_SOFT_REC_REASON_RX_STALL UINT32_C(2)          /* CAMIF_SOF==0 && CAMIF_EOF==0 >= 150 ms with active MIPI RX */
#define TB376FC_CAM_RING_SELFTEST_CAP_NS     UINT64_C(10000000000) /* 10.0 s hard cap for cam=6 */
#define TB376FC_CAM_RING_PT_POOL_MAX_BYTES   UINT32_C(0x00040000) /* 256 KiB (64 x 4K PT pages) */

/* ============================================================================
 * Verified Phase 2B Block: CSIPHY0 v2.2.1 (Front GC08A8, running.dts + camera.ko)
 * ============================================================================ */
#define TB376FC_CAM_CSIPHY0_BASE             UINT64_C(0x0ada9000)
#define TB376FC_CAM_CSIPHY0_SIZE             UINT64_C(0x00002000)
#define TB376FC_CAM_CSIPHY_REG_RESET         UINT32_C(0x1000)
#define TB376FC_CAM_CSIPHY_RESET_ENTER_VAL   UINT32_C(0x0001) /* csiphy_reset_enter_reg_2_2_1 (delay >= 1 us) */
#define TB376FC_CAM_CSIPHY_RESET_EXIT_2PH    UINT32_C(0x0002) /* csiphy_reset_exit_reg_2_2_1 flags=0x10 (2ph D-PHY ONLY!) */
#define TB376FC_CAM_CSIPHY_REG_RESET_STATUS  UINT32_C(0x10fc) /* cam_csiphy_core_cfg @ 0x174158+0x175414: status_regs_2_2_1+0x8 (0x10fc) BIT(7) */
#define TB376FC_CAM_CSIPHY_RESET_DONE_BIT    (UINT32_C(1) << 7)
#define TB376FC_CAM_CSIPHY_REG_LANE_EN       UINT32_C(0x1014)
#define TB376FC_CAM_CSIPHY_REG_COMMON_1018   UINT32_C(0x1018)
#define TB376FC_CAM_CSIPHY_REG_COMMON_101C   UINT32_C(0x101c)
#define TB376FC_CAM_CSIPHY_REG_COMMON_1084   UINT32_C(0x1084)
#define TB376FC_CAM_CSIPHY_REG_COMMON_108C   UINT32_C(0x108c)
#define TB376FC_CAM_CSIPHY_REG_IRQ_FIRST     UINT32_C(0x102c)
#define TB376FC_CAM_CSIPHY_REG_STATUS_0      UINT32_C(0x0340)
#define TB376FC_CAM_CSIPHY_REG_STATUS_1      UINT32_C(0x00c0)
#define TB376FC_CAM_CSIPHY_REG_STATUS_2      UINT32_C(0x10fc)
#define TB376FC_CAM_CSIPHY_LANE_EN_4L_DPHY   UINT32_C(0x000000d5) /* CLK + D0..D3 (0x81|0x84|0x90|0xc0) */
#define TB376FC_CAM_CSIPHY0_TIMER_HZ         UINT64_C(400000000)  /* cam_cc_csi0phytimer_clk = 400 MHz */
#define TB376FC_CAM_GC08A8_DATA_RATE_BPS     UINT64_C(672000000)  /* 672 Mbps/lane -> settle=27 (0x1b) */
#define TB376FC_CAM_GC08A8_SETTLE_CNT        UINT32_C(27)         /* 0x1b */
#define TB376FC_CAM_CSID_RX_CFG0_PHY0_4L     UINT32_C(0x00132103) /* phy_sel=1 (CSIPHY0), lane 0x3210, 4L, TPG=0 */

/* Phase 2B Front GC08A8 res0 RAW10 Geometry (3264x2448, DT=0x2B, 5 B / 4 px) */
#define TB376FC_CAM_GC08A8_WIDTH_PX          UINT32_C(3264)
#define TB376FC_CAM_GC08A8_HEIGHT_PX         UINT32_C(2448)
#define TB376FC_CAM_GC08A8_STRIDE_BYTES      UINT32_C(4080)       /* 3264 * 5 / 4 = 4080 B (16B aligned) */
#define TB376FC_CAM_GC08A8_WM0_WIDTH_WORDS   UINT32_C(255)        /* 4080 / 16 = 255 (0xff) 128b bus words */
#define TB376FC_CAM_GC08A8_WM0_IMG_CFG0      UINT32_C(0x099000ff) /* (2448 << 16) | 255 */
#define TB376FC_CAM_GC08A8_FRAME_BYTES       UINT32_C(9987840)    /* 4080 * 2448 = 9,987,840 B (9.53 MiB) */
#define TB376FC_CAM_GC08A8_ALLOC_PAGES       UINT32_C(2440)       /* 610 * 16 KiB = 2440 * 4 KiB (16K XNU page aligned) */
#define TB376FC_CAM_GC08A8_ALLOC_BYTES       UINT32_C(9994240)    /* 2440 * 4096 B (0x988000, exact 16K multiple) */
#define TB376FC_CAM_GC08A8_TOTAL_PIXELS      UINT32_C(7990272)    /* 3264 * 2448 */

/* Verified Phase 2B Rear Block: CSIPHY3 v2.2.1 (Rear OV13B10, running.dts + camera.ko) */
#define TB376FC_CAM_CSIPHY3_BASE             UINT64_C(0x0adaf000)
#define TB376FC_CAM_CSIPHY3_SIZE             UINT64_C(0x00002000)
#define TB376FC_CAM_CSIPHY3_TIMER_HZ         UINT64_C(400000000)  /* cam_cc_csi3phytimer_clk = 400 MHz */
#define TB376FC_CAM_OV13B10_DATA_RATE_BPS    UINT64_C(1120000000) /* 1,120 Mbps/lane -> calc=26 (90.0ns), factory=27 (92.5ns > 90.36ns min) */
#define TB376FC_CAM_OV13B10_SETTLE_CNT       UINT32_C(26)         /* 0x1a (formula truncation) */
#define TB376FC_CAM_OV13B10_SETTLE_FACTORY   UINT32_C(27)         /* 0x1b (malbec_qtech_ov13b10.bin factory settle, 92.5 ns) */
#define TB376FC_CAM_CSID_RX_CFG0_PHY3_4L     UINT32_C(0x00432103) /* phy_sel=4 (CSIPHY3), lane 0x3210, 4L, TPG=0 */

/* Phase 2B Rear OV13B10 res0 RAW10 Geometry (4208x3120, DT=0x2B, 5 B / 4 px, 16B-aligned stride) */
#define TB376FC_CAM_OV13B10_WIDTH_PX         UINT32_C(4208)
#define TB376FC_CAM_OV13B10_HEIGHT_PX        UINT32_C(3120)
#define TB376FC_CAM_OV13B10_ACTIVE_LINE_B    UINT32_C(5260)       /* 4208 * 5 / 4 = 5260 B active RAW10 */
#define TB376FC_CAM_OV13B10_WM0_WIDTH_WORDS  UINT32_C(329)        /* (5260 + 15) >> 4 = 329 (0x149) 128b words */
#define TB376FC_CAM_OV13B10_STRIDE_BYTES     UINT32_C(5264)       /* 329 * 16 = 5264 B (16B aligned per camera.ko) */
#define TB376FC_CAM_OV13B10_WM0_IMG_CFG0     UINT32_C(0x0c300149) /* (3120 << 16) | 329 */
#define TB376FC_CAM_OV13B10_FRAME_BYTES      UINT32_C(16423680)   /* 5264 * 3120 = 0xfa9b00 (256B aligned) */
#define TB376FC_CAM_OV13B10_ALLOC_PAGES      UINT32_C(4012)       /* 1003 * 16 KiB = 4012 * 4 KiB (16K aligned) */
#define TB376FC_CAM_OV13B10_ALLOC_BYTES      UINT32_C(16433152)   /* 4012 * 4096 B (0xfac000, 15.67 MiB) */
#define TB376FC_CAM_OV13B10_TOTAL_PIXELS     UINT32_C(13128960)   /* 4208 * 3120 (13.13 MP) */

/* ============================================================================
 * Verified Phase 2A Blocks: CPAS, TPG13 (tpg104), CSID-Lite0 + IFE-Lite0
 * ============================================================================ */
#define TB376FC_CAM_CPAS_TOP_BASE            UINT64_C(0x0ac04000)
#define TB376FC_CAM_CPAS_TOP_SIZE            UINT64_C(0x00001000)
#define TB376FC_CAM_CPAS_HW_VERSION          UINT32_C(0x0000)
#define TB376FC_CAM_CPAS_TPG_MUX_SEL         UINT32_C(0x001c)  /* bit 0 = phy-id 0 (tpg13) */

#define TB376FC_CAM_TPG13_BASE               UINT64_C(0x0ad8b000)
#define TB376FC_CAM_TPG13_SIZE               UINT64_C(0x00001000)
#define TB376FC_CAM_TPG_HW_VERSION           UINT32_C(0x0000)
#define TB376FC_CAM_TPG_CTRL                 UINT32_C(0x0064)
#define TB376FC_CAM_TPG_VC0_CFG0             UINT32_C(0x0068)
#define TB376FC_CAM_TPG_VC0_LFSR_SEED        UINT32_C(0x006c)
#define TB376FC_CAM_TPG_VC0_HBI_CFG          UINT32_C(0x0070)
#define TB376FC_CAM_TPG_VC0_VBI_CFG          UINT32_C(0x0074)
#define TB376FC_CAM_TPG_VC0_COLOR_BARS_CFG   UINT32_C(0x0078)
#define TB376FC_CAM_TPG_VC0_DT0_CFG0         UINT32_C(0x007c) /* (width << 16) | height (verified cam_tpg104_reg) */
#define TB376FC_CAM_TPG_VC0_DT0_CFG1         UINT32_C(0x0080) /* MIPI DT (0x2b = RAW10) */
#define TB376FC_CAM_TPG_VC0_DT0_CFG2         UINT32_C(0x0084) /* (encode_fmt << 28) | payload_mode */
#define TB376FC_CAM_TPG_VC0_THROTTLE         UINT32_C(0x00ac) /* verified tpg_hw_v_1_4_process_cmd (+172) */
#define TB376FC_CAM_TPG_COLOR_BAR_CFG0       UINT32_C(0x00b0) /* 10-bit RAW10 color-bar LUT0 (0x05400540) */
#define TB376FC_CAM_TPG_COLOR_BAR_CFG1       UINT32_C(0x00b4) /* 10-bit RAW10 color-bar LUT1 (0x0a950540) */
#define TB376FC_CAM_TPG_COLOR_BAR_CFG2       UINT32_C(0x00b8) /* 10-bit RAW10 color-bar LUT2 (0x0a950a95) */
#define TB376FC_CAM_TPG_COLOR_BAR_CFG3       UINT32_C(0x00bc) /* 10-bit RAW10 color-bar LUT3 (0x0a950a95) */
#define TB376FC_CAM_TPG_TOP_IRQ_STATUS       UINT32_C(0x01e0) /* verified tpg_hw_v_1_4_handle_irq */
#define TB376FC_CAM_TPG_TOP_IRQ_MASK         UINT32_C(0x01e4)
#define TB376FC_CAM_TPG_TOP_IRQ_CLEAR        UINT32_C(0x01e8)
#define TB376FC_CAM_TPG_TOP_IRQ_SET          UINT32_C(0x01ec)
#define TB376FC_CAM_TPG_TOP_IRQ_CMD          UINT32_C(0x01f0)
#define TB376FC_CAM_TPG_TOP_CLEAR            UINT32_C(0x01f4) /* BIT(0)=clear, BIT(4)=start/enable strobe */
#define TB376FC_CAM_TPG_IRQ_DONE_BIT         (UINT32_C(1) << 1) /* tpg_hw_v_1_4: RUP/TPG done IRQ BIT(1) */
#define TB376FC_CAM_TPG_TOP_CLEAR_EN_BIT     (UINT32_C(1) << 4) /* tpg_hw_v_1_4: two-strobe enable BIT(4) */
#define TB376FC_CAM_TPG_VC0_CBAR_10BIT       UINT32_C(0x55010000) /* (5<<28)|(5<<24)|(1<<16) 10-bit RAW10 color bars */
#define TB376FC_CAM_TPG_DT0_CFG2_RAW10_CBAR  UINT32_C(0x20000008) /* encode_fmt=2 (RAW10) << 28 | payload_mode=8 */

/* CSID-Lite0 + IFE-Lite0 unified 0x0ad6d000 window (size 0x3000) */
#define TB376FC_CAM_IFELITE0_BASE            UINT64_C(0x0ad6d000)
#define TB376FC_CAM_IFELITE0_SIZE            UINT64_C(0x00003000)
/* CSID-Lite0 Common (+0x000..+0x0f8, verified cam_ife_csid_lite_975_reg_info) */
#define TB376FC_CAM_CSID_HW_VERSION          UINT32_C(0x0000)
#define TB376FC_CAM_CSID_CFG0                UINT32_C(0x0004)
#define TB376FC_CAM_CSID_CTRL                UINT32_C(0x0008)
#define TB376FC_CAM_CSID_RST_CFG             UINT32_C(0x000c)
#define TB376FC_CAM_CSID_RST_STROBES         UINT32_C(0x0010)
#define TB376FC_CAM_CSID_IRQ_CMD             UINT32_C(0x0014)
#define TB376FC_CAM_CSID_REG_UPDATE_CMD      UINT32_C(0x0018)
#define TB376FC_CAM_CSID_TOP_IRQ_STATUS      UINT32_C(0x007c)
#define TB376FC_CAM_CSID_TOP_IRQ_MASK        UINT32_C(0x0080)
#define TB376FC_CAM_CSID_TOP_IRQ_CLEAR       UINT32_C(0x0084)
#define TB376FC_CAM_CSID_BUF_DONE_IRQ_STATUS UINT32_C(0x008c) /* VFE-Lite0 WM0 comp_grp BUF_DONE (bus flag bit4=0) */
#define TB376FC_CAM_CSID_BUF_DONE_IRQ_MASK   UINT32_C(0x0090)
#define TB376FC_CAM_CSID_BUF_DONE_IRQ_CLEAR  UINT32_C(0x0094)
#define TB376FC_CAM_CSID_BUF_DONE_IRQ_SET    UINT32_C(0x0098)
#define TB376FC_CAM_CSID_RX_IRQ_STATUS       UINT32_C(0x009c)
#define TB376FC_CAM_CSID_RX_IRQ_MASK         UINT32_C(0x00a0)
#define TB376FC_CAM_CSID_RX_IRQ_CLEAR        UINT32_C(0x00a4)
#define TB376FC_CAM_CSID_RDI0_IRQ_STATUS     UINT32_C(0x00ec)
#define TB376FC_CAM_CSID_RDI0_IRQ_MASK       UINT32_C(0x00f0)
#define TB376FC_CAM_CSID_RDI0_IRQ_CLEAR      UINT32_C(0x00f4)
/* Verified cam_ife_csid_lite_880_path_irq_desc (.rodata+0x808b0) RDI0 IRQ bits */
#define TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_EOF  (UINT32_C(1) << 3)   /* 0x00000008: CAMIF_EOF */
#define TB376FC_CAM_CSID_RDI0_IRQ_CAMIF_SOF  (UINT32_C(1) << 4)   /* 0x00000010: CAMIF_SOF */
#define TB376FC_CAM_CSID_RDI0_IRQ_INPUT_EOF  (UINT32_C(1) << 9)   /* 0x00000200: INFO_INPUT_EOF */
#define TB376FC_CAM_CSID_RDI0_IRQ_INPUT_SOF  (UINT32_C(1) << 12)  /* 0x00001000: INFO_INPUT_SOF */
/* CSID-Lite0 CSI2 RX (+0x200..+0x254, verified cam_ife_csid_lite_975_reg_info) */
#define TB376FC_CAM_CSID_CSI2_RX_CFG0        UINT32_C(0x0200)
#define TB376FC_CAM_CSID_CSI2_RX_CFG1        UINT32_C(0x0204)
#define TB376FC_CAM_CSID_RX_CFG0_TPG0_4L     UINT32_C(0x18032103) /* BIT(27) TPG_MUX_EN | (1<<28) TPG0 | 0x3210<<4 | 3 */
#define TB376FC_CAM_CSID_RX_CFG1_ECC_EN      UINT32_C(0x00000041) /* BIT(6) ecc_corr | BIT(0) pkt_ecc (2-bit VC0) */
/* CSID-Lite0 RDI0 (+0x500..+0x594, verified cam_ife_csid_lite_975_reg_info) */
#define TB376FC_CAM_CSID_RDI0_CFG0           UINT32_C(0x0500) /* BIT(31) PATH_EN | DT<<16 | VC<<22 | dec_fmt<<12 | fmt_meas<<8 | BIT(6) */
#define TB376FC_CAM_CSID_RDI0_CTRL           UINT32_C(0x0504) /* BIT(0) = RESUME_AT_FRAME_BOUNDARY */
#define TB376FC_CAM_CSID_RDI0_CFG1           UINT32_C(0x0510) /* rdi0+0x24: BIT(3)=0x8 (verified camera.ko) */
#define TB376FC_CAM_CSID_RDI0_TIMESTAMP_CFG  UINT32_C(0x0514) /* rdi0+0x34: 0x9 (0x8 | 0x1, verified camera.ko) */
#define TB376FC_CAM_CSID_RDI0_FMT_MEAS_CFG   UINT32_C(0x0580) /* rdi0+0xac: format_measure_cfg (|= 0x0c, camera.ko 0x91b44) */
#define TB376FC_CAM_CSID_RDI0_FMT_MEAS1      UINT32_C(0x0584) /* rdi0+0xb0: (active_H << 16) | active_W */
#define TB376FC_CAM_CSID_RDI0_FMT_MEAS2      UINT32_C(0x0588) /* rdi0+0xb8: (line_H << 16) | line_W */
#define TB376FC_CAM_CSID_RDI0_FMT_MEAS_EN    UINT32_C(0x0000000c) /* cmn+0x2c0: BIT(3)|BIT(2) format measure enable */
#define TB376FC_CAM_CSID_RDI0_CFG0_FMT_MEAS  (UINT32_C(1) << 1)   /* cmn+0x0b8=1: RDI0_CFG0 BIT(1) format_measure_en */
#define TB376FC_CAM_CSID_RDI0_CFG0_PATH_EN   (UINT32_C(1) << 31)
#define TB376FC_CAM_CSID_RDI0_RUP_AUP_MASK   UINT32_C(0x00100010) /* BIT(20) RDI0 RUP | BIT(4) RDI0 AUP at +0x0018 */
/* VFE-Lite0 Top (+0x1000), Bus-WR (+0x1200) & WM0 (+0x1700), verified vfe_lite98x_bus_hw_info (.data+0x70540) */
#define TB376FC_CAM_VFE_HW_VERSION           UINT32_C(0x1000)
#define TB376FC_CAM_VFE_GLOBAL_RESET_CMD     UINT32_C(0x1014)
/* Verified vfe_lite98x_top_irq_reg_info/set (.data+0x70468/+0x70488) */
#define TB376FC_CAM_VFE_TOP_IRQ_STATUS_0     UINT32_C(0x101c)
#define TB376FC_CAM_VFE_TOP_IRQ_STATUS_1     UINT32_C(0x1020)
#define TB376FC_CAM_VFE_TOP_IRQ_MASK_0       UINT32_C(0x1024)
#define TB376FC_CAM_VFE_TOP_IRQ_MASK_1       UINT32_C(0x1028)
#define TB376FC_CAM_VFE_TOP_IRQ_CLEAR_0      UINT32_C(0x102c)
#define TB376FC_CAM_VFE_TOP_IRQ_CLEAR_1      UINT32_C(0x1030)
#define TB376FC_CAM_VFE_TOP_IRQ_CMD          UINT32_C(0x1038)
#define TB376FC_CAM_VFE_BUS_HW_VERSION       UINT32_C(0x1200)
#define TB376FC_CAM_VFE_BUS_CGC_OVERRIDE     UINT32_C(0x1208)
#define TB376FC_CAM_VFE_BUS_IRQ_MASK_0       UINT32_C(0x1218)
#define TB376FC_CAM_VFE_BUS_IRQ_CLEAR_0      UINT32_C(0x1220)
#define TB376FC_CAM_VFE_BUS_IRQ_STATUS_0     UINT32_C(0x1228) /* RUP_DONE (BIT(1) for LITE_0) & BUS_ERR (0xd0000000) */
#define TB376FC_CAM_VFE_BUS_IRQ_CMD          UINT32_C(0x1230)
#define TB376FC_CAM_VFE_BUS_VIOL_STATUS      UINT32_C(0x1264) /* vfe_lite98x_bus_hw_info: violation_status */
#define TB376FC_CAM_VFE_BUS_IMG_VIOL_STATUS  UINT32_C(0x1268) /* vfe_lite98x_bus_hw_info: image_size_violation_status */
#define TB376FC_CAM_VFE_WM0_CFG              UINT32_C(0x1700) /* (mode<<16) | 1: 0x1=frame-based */
#define TB376FC_CAM_VFE_WM0_IMAGE_ADDR       UINT32_C(0x1704) /* expanded_memory: IOVA >> 8 */
#define TB376FC_CAM_VFE_WM0_FRAME_INCR       UINT32_C(0x1708) /* expanded_memory: FRAME_BYTES >> 8 */
#define TB376FC_CAM_VFE_WM0_IMAGE_CFG_0      UINT32_C(0x170c) /* (height << 16) | width_in_128b_words */
#define TB376FC_CAM_VFE_WM0_IMAGE_CFG_1      UINT32_C(0x1710) /* x_init = 0 */
#define TB376FC_CAM_VFE_WM0_IMAGE_CFG_2      UINT32_C(0x1714) /* stride in bytes */
#define TB376FC_CAM_VFE_WM0_PACKER_CFG       UINT32_C(0x1718) /* 0 = MIPI RAW10 */
#define TB376FC_CAM_VFE_WM0_IRQ_SUBS_PER     UINT32_C(0x1730) /* verified vfe_lite98x_bus_hw_info (+0x11c) */
#define TB376FC_CAM_VFE_WM0_IRQ_SUBS_PAT     UINT32_C(0x1734) /* verified vfe_lite98x_bus_hw_info (+0x120) */
#define TB376FC_CAM_VFE_WM0_MMU_PREFETCH_CFG UINT32_C(0x1760) /* verified cam_vfe_bus_ver3_start_wm_util (+60): 1 */
#define TB376FC_CAM_VFE_WM0_MMU_PREFETCH_MAX UINT32_C(0x1764) /* verified cam_vfe_bus_ver3_start_wm_util (+64): 0xffffffff */
#define TB376FC_CAM_VFE_WM0_ADDR_LSB         UINT32_C(0x1770) /* expanded_memory: IOVA & 0xff (+68) */
#define TB376FC_CAM_VFE_WM0_SYS_CACHE_CFG    UINT32_C(0x177c) /* verified cam_vfe_bus_ver3_start_wm (+112): 0x00000b00 */
#define TB376FC_CAM_VFE_WM0_ADDR_STATUS0     UINT32_C(0x1790) /* last consumed addr (cam_vfe_bus_ver3_print_wm_info) */
#define TB376FC_CAM_VFE_WM0_ADDR_STATUS1     UINT32_C(0x1794) /* last frame addr */
#define TB376FC_CAM_VFE_WM0_ADDR_STATUS2     UINT32_C(0x1798) /* fifo cnt */
#define TB376FC_CAM_VFE_WM0_ADDR_STATUS3     UINT32_C(0x179c) /* current client addr */
#define TB376FC_CAM_VFE_WM0_ADDR_SHIFT       8U               /* running.dts cam_smmu expanded_memory */
#define TB376FC_CAM_VFE_WM0_SYS_CACHE_VAL    UINT32_C(0x00000b00)
#define TB376FC_CAM_VFE_WM0_BUF_DONE_BIT     (UINT32_C(1) << 1) /* WM0 (LITE_0) comp_grp[1] in CSID_BUF_DONE_IRQ */
#define TB376FC_CAM_CSID_WM0_BUF_DONE_MASK   UINT32_C(0x00000003) /* BIT(1) comp_grp[1] | BIT(0) comp_grp[0] */

/* Phase 2A TPG Color-Bar Geometry (MIPI RAW10 DT=0x2B, 5 bytes / 4 pixels) */
#define TB376FC_CAM_TPG_WIDTH_PX             UINT32_C(640)
#define TB376FC_CAM_TPG_HEIGHT_PX            UINT32_C(480)
#define TB376FC_CAM_TPG_STRIDE_BYTES         UINT32_C(800)    /* 640 * 5 / 4 = 800 B (16B aligned) */
#define TB376FC_CAM_TPG_WM0_WIDTH_WORDS      ((TB376FC_CAM_TPG_STRIDE_BYTES + UINT32_C(15)) >> 4) /* 50 (0x32) 128-bit bus words */
#define TB376FC_CAM_TPG_FRAME_BYTES          UINT32_C(384000) /* 800 * 480 = 384,000 B             */
#define TB376FC_CAM_TPG_ALLOC_BYTES          UINT32_C(385024) /* 94 * 4096 B                       */
#define TB376FC_CAM_MIPI_DT_RAW10            UINT32_C(0x2b)

/* ============================================================================
 * Verified APPS_SMMU (0x15000000) Dynamic NS CB Discovery & 3-Level 4K LPAE
 * ============================================================================ */
#define TB376FC_CAM_APPS_SMMU_BASE           UINT64_C(0x15000000)
#define TB376FC_CAM_APPS_SMMU_SIZE           UINT64_C(0x00100000)
#define TB376FC_CAM_SMMU_SID_IFE             UINT32_C(0x1c00)
#define TB376FC_CAM_SMMU_SID_MASK            UINT32_C(0x0000)
#define TB376FC_CAM_SMMU_IOVA_BASE           UINT32_C(0x10000000)  /* 32-bit IOVA window */
#define TB376FC_CAM_SMMU_PT_POOL_BYTES       UINT32_C(0x00010000)  /* 64 KiB = 16x 4K tables */

#define TB376FC_CAM_SMMU_GR0_sCR0            UINT32_C(0x000)
#define TB376FC_CAM_SMMU_GR0_IDR0            UINT32_C(0x020)
#define TB376FC_CAM_SMMU_GR0_IDR1            UINT32_C(0x024)
#define TB376FC_CAM_SMMU_GR0_IDR2            UINT32_C(0x028)
#define TB376FC_CAM_SMMU_GR0_sGFSR           UINT32_C(0x048)
#define TB376FC_CAM_SMMU_GR0_SMR_BASE        UINT32_C(0x800)
#define TB376FC_CAM_SMMU_GR0_S2CR_BASE       UINT32_C(0xc00)
#define TB376FC_CAM_SMMU_GR1_CBAR_BASE       UINT32_C(0x000)
#define TB376FC_CAM_SMMU_GR1_CBA2R_BASE      UINT32_C(0x800)

#define TB376FC_CAM_SMMU_CB_SCTLR            UINT32_C(0x000)
#define TB376FC_CAM_SMMU_CB_ACTLR            UINT32_C(0x004) /* qcom,actlr=<0x1c00 0x00 0x01> dma-coherent */
#define TB376FC_CAM_SMMU_CB_ACTLR_COH_BIT    UINT32_C(0x00000001)
#define TB376FC_CAM_SMMU_CB_TTBR0_LO         UINT32_C(0x020)
#define TB376FC_CAM_SMMU_CB_TTBR0_HI         UINT32_C(0x024)
#define TB376FC_CAM_SMMU_CB_TCR              UINT32_C(0x030)
#define TB376FC_CAM_SMMU_CB_TCR2             UINT32_C(0x010)
#define TB376FC_CAM_SMMU_CB_MAIR0            UINT32_C(0x038)
#define TB376FC_CAM_SMMU_CB_MAIR1            UINT32_C(0x03c)
#define TB376FC_CAM_SMMU_CB_FSR              UINT32_C(0x058)
#define TB376FC_CAM_SMMU_CB_FAR_LO           UINT32_C(0x060)
#define TB376FC_CAM_SMMU_CB_FAR_HI           UINT32_C(0x064)
#define TB376FC_CAM_SMMU_CB_TLBIALL          UINT32_C(0x618)
#define TB376FC_CAM_SMMU_CB_TLBSYNC          UINT32_C(0x7f0)
#define TB376FC_CAM_SMMU_CB_TLBSTATUS        UINT32_C(0x7f4)

/* QSMMU-500 Iron Law masks */
#define TB376FC_CAM_SMMU_CB_FSR_FAULT_MASK   UINT32_C(0xc00001fe)
#define TB376FC_CAM_SMMU_CBAR_MEMATTR_NORMAL UINT32_C(0x0001f000)
#define TB376FC_CAM_SMMU_CBAR_TYPE_MASK      UINT32_C(0x00030000)
#define TB376FC_CAM_SMMU_CBAR_TYPE_S1        UINT32_C(0x00010000)
#define TB376FC_CAM_SMMU_CBA2R_VA64          UINT32_C(0x00000001)
#define TB376FC_CAM_SMMU_MAIR0_VAL           UINT32_C(0x000044ff)
/* 3-level 4K LPAE for 32-bit IOVA: T0SZ=32, IRGN0=1(WBWA), ORGN0=1(WBWA), SH0=3(IS), TG0=0(4K), EPD1=1 */
#define TB376FC_CAM_SMMU_TCR_32BIT_4K        UINT32_C(0x00803520)
/* TCR2: SEP=7 (bits [17:15] = 0x38000, prevents bit-31 IOVA fault), PASIZE=1 (36-bit PA) */
#define TB376FC_CAM_SMMU_TCR2_36BIT_PA       UINT32_C(0x00038001)
/* SCTLR: M=1(0) | AFE=1(2) | HUPCF=1(8) — silicon-proven QSMMU-500 Stage-1 enable */
#define TB376FC_CAM_SMMU_SCTLR_ENABLE        UINT32_C(0x00000105)
#define TB376FC_CAM_SMMU_TLBSTATUS_SACTIVE   UINT32_C(0x00000001)

/* Stage-1 4K LPAE descriptors (AP[2:1]=0b01 RW, SH=IS, AF=1, AttrIdx=0 WBWA) */
#define TB376FC_CAM_LPAE_TABLE_DESC          UINT64_C(0x3)
#define TB376FC_CAM_LPAE_PAGE_DESC           (UINT64_C(0x3) | (UINT64_C(1) << 10) | (UINT64_C(3) << 8) | (UINT64_C(1) << 6))

/* Rear OV13B10 GT9772 10-bit VCM Auto-Focus Actuator (CCI0 M0, 7-bit 0x0C, rail ldob14 2.80 V)
 * Binary-verified against stock malbec_qtech_ov13b10.bin / malbec_txd_ov13b10.bin & camera.qcom.so. */
#define TB376FC_CAM_VCM_GT9772_SID7          UINT8_C(0x0c)   /* 8-bit write 0x18 */
#define TB376FC_CAM_VCM_GT9772_REG_CTRL      UINT8_C(0x02)   /* RING=1 (0x02) */
#define TB376FC_CAM_VCM_GT9772_REG_DAC       UINT8_C(0x03)   /* 16-bit BE DAC across 0x03/0x04 */
#define TB376FC_CAM_VCM_GT9772_REG_MODE      UINT8_C(0x06)   /* SAC mode 0 (0x00) */
#define TB376FC_CAM_VCM_GT9772_REG_TSRC      UINT8_C(0x07)   /* resonant period tuning (0x08) */
#define TB376FC_CAM_VCM_GT9772_REG_ADV       UINT8_C(0x0b)   /* advanced mode (0x50, +1 ms wait) */
#define TB376FC_CAM_VCM_GT9772_DAC_INF       UINT16_C(180)   /* Infinity / Far (pos 399) */
#define TB376FC_CAM_VCM_GT9772_DAC_HYPERFOCAL UINT16_C(216)  /* Hyperfocal (pos 363) */
#define TB376FC_CAM_VCM_GT9772_DAC_DEFAULT   UINT16_C(243)   /* Stock default ~1.0 m (pos 336) */
#define TB376FC_CAM_VCM_GT9772_DAC_MACRO     UINT16_C(579)   /* Macro / Near (pos 0) */
#define TB376FC_CAM_VCM_GT9772_DAC_MAX       UINT16_C(1023)  /* 10-bit DAC ceiling */
#define TB376FC_CAM_VCM_GT9772_SLEW_MAX_STEP UINT16_C(80)    /* Bounded DAC slew per damped sub-step */
#define TB376FC_CAM_VCM_GT9772_SLEW_DELAY_US UINT32_C(500)   /* 0.5 ms inter-step mechanical damping */

/* ============================================================================
 * Hardware Ops Abstraction (Shared Between XNU Kernel & Host ASan+UBSan Tests)
 * ============================================================================ */
typedef struct Tb376fcCamHwOps {
    void *ctx;
    int (*read32)(void *ctx, uint64_t pa, uint32_t *out_val);
    int (*write32)(void *ctx, uint64_t pa, uint32_t val);
    void (*barrier)(void *ctx);
    void (*udelay)(void *ctx, uint32_t us);
    void (*msleep)(void *ctx, uint32_t ms);
    uint64_t (*now_ns)(void *ctx);
    void (*cache_clean)(void *ctx, void *va, size_t len);
    void (*cache_inval)(void *ctx, void *va, size_t len);
    bool (*sleep_requested)(void *ctx);
    void (*checkpoint)(void *ctx, uint32_t step, uint32_t val); /* optional pre-stage IOLog hook (NULL-safe) */
} Tb376fcCamHwOps;

typedef struct Tb376fcCamRailState {
    uint32_t ldog1_refs;
    uint32_t ldod3_on;
    uint32_t ldod1_on;
    uint32_t ldob14_on;
    uint32_t mmcx_voted;
    uint32_t shared_rail_rejects;
    uint32_t flash_lockout_rejects;
    uint32_t flash_current_ma;
} Tb376fcCamRailState;

typedef struct Tb376fcCamShutdownAudit {
    bool     all_off;
    bool     gpio74_low;
    bool     gpio59_low;
    bool     gpio28_low;
    bool     gpio3_low;
    bool     mclk0_off;
    bool     mclk1_off;
    bool     gdsc_collapsed;
    bool     dedicated_rails_off;
    bool     shared_rails_untouched;
    bool     flash_locked_off;
    uint32_t mclk0_cbcr_rb;
    uint32_t mclk1_cbcr_rb;
    uint32_t gdscr_rb;
    uint32_t cfg_gdscr_rb;
} Tb376fcCamShutdownAudit;

typedef struct Tb376fcCamPhase1Result {
    int                     status;
    bool                    rear_found;
    uint16_t                rear_chip_id;
    bool                    front_found;
    uint16_t                front_chip_id;
    Tb376fcCamFrontSource   front_source;
    bool                    front_fallback_used;
    int32_t                 peak_temp_dc;
    bool                    thermal_tripped;
    bool                    watchdog_tripped;
    Tb376fcCamShutdownAudit shutdown;
} Tb376fcCamPhase1Result;

typedef struct Tb376fcCamSmmuBinding {
    bool     valid;
    uint32_t num_cb;
    uint32_t num_s2_cb;
    uint32_t num_smrg;
    uint32_t use_exids;
    uint32_t global_pages;
    uint64_t page_size;
    int32_t  smr_slot;
    int32_t  cb_index;
    uint32_t orig_cbar;
    uint32_t cb_fsr;
    uint32_t sgfsr;
} Tb376fcCamSmmuBinding;

typedef struct Tb376fcCamFrameStats {
    uint32_t crc32;
    uint32_t nonzero_bytes;
    uint32_t total_bytes;
    uint32_t hist8[8];
} Tb376fcCamFrameStats;

typedef struct Tb376fcCamPhase2AResult {
    int                     status;
    Tb376fcCamSmmuBinding   smmu;
    Tb376fcCamFrameStats    frame;
    uint32_t                tpg_hw_ver;
    uint32_t                csid_hw_ver;
    uint32_t                vfe_hw_ver;
    uint32_t                wm0_addr_status;    /* WM0 +0x1790 last consumed addr */
    uint32_t                tpg_irq_status;     /* TPG13 +0x1e0 */
    uint32_t                csid_rx_irq;        /* CSID +0x09c */
    uint32_t                csid_rdi0_irq;      /* CSID +0x0ec */
    uint32_t                csid_buf_done_irq;  /* CSID +0x08c (VFE-Lite0 WM0 BUF_DONE) */
    uint32_t                vfe_bus_irq0;       /* VFE_BUS +0x1228 (RUP_DONE / BUS_ERR) */
    uint32_t                wm0_cfg_rb;         /* WM0 +0x1700 readback before stop */
    uint32_t                wm0_addr_rb;        /* WM0 +0x1704 readback before stop */
    uint32_t                wm0_fifo_cnt;       /* WM0 +0x1798 fifo cnt */
    uint32_t                wm0_cur_addr;       /* WM0 +0x179c current client addr */
    uint32_t                crm_en_rb;          /* CAM_CRM common+0x0c (0x0adcfd0c) */
    uint32_t                crm_ol_rb;          /* CAM_CRM crm_c VCD7 curr_ol (0x0adce4dc) */
    uint32_t                cphy_rcgr_rb;       /* CAMCC cphy_rx CFG_RCGR (+0x1106c) */
    uint32_t                camnoc_rcgr_rb;     /* CAMCC camnoc_rt_axi CFG_RCGR (+0x112ec) */
    int32_t                 peak_temp_dc;
    bool                    thermal_tripped;
    bool                    watchdog_tripped;
    bool                    smmu_fsr_clean;
    Tb376fcCamShutdownAudit shutdown;
} Tb376fcCamPhase2AResult;

typedef struct Tb376fcCamReg8Pair {
    uint16_t reg;
    uint8_t  val;
    uint8_t  pad;
} Tb376fcCamReg8Pair;

typedef struct Tb376fcCamRaw10Stats {
    uint32_t crc32;
    uint32_t nonzero_bytes;
    uint32_t total_bytes;
    uint32_t nonzero_pixels;
    uint32_t total_pixels;
    uint16_t min_luma;       /* 10-bit RAW10 [0..1023] */
    uint16_t max_luma;       /* 10-bit RAW10 [0..1023] */
    uint16_t mean_luma;      /* 10-bit integer mean [0..1023] */
    uint16_t pad16;
    uint32_t hist8[8];
} Tb376fcCamRaw10Stats;

typedef struct Tb376fcCamPhase2BResult {
    int                     status;
    uint16_t                sensor_chip_id;
    uint16_t                settle_cnt;
    bool                    color_bar_enabled;
    bool                    stream_on_sent;
    bool                    stream_off_sent;
    bool                    smmu_fsr_clean;
    bool                    thermal_tripped;
    bool                    watchdog_tripped;
    Tb376fcCamSmmuBinding   smmu;
    Tb376fcCamRaw10Stats    frame;
    uint32_t                csid_hw_ver;
    uint32_t                vfe_hw_ver;
    uint32_t                csiphy_status[3]; /* +0x0340, +0x00c0, +0x10fc */
    uint32_t                csid_rx_irq;
    uint32_t                csid_rdi0_irq;
    uint32_t                csid_buf_done_irq;
    uint32_t                vfe_irq0;
    uint32_t                wm0_addr_status;  /* WM0 +0x1790 last consumed addr */
    uint32_t                wm0_addr_status1; /* WM0 +0x1794 last frame addr */
    uint32_t                wm0_cur_addr;     /* WM0 +0x179c current client addr */
    uint32_t                rdi0_fmt_meas1;   /* CSID RDI0 +0x0584 (active_H<<16)|active_W */
    uint32_t                rdi0_fmt_meas2;   /* CSID RDI0 +0x0588 (line_H<<16)|line_W */
    uint32_t                crm_en_rb;        /* CAM_CRM common+0x0c (0x0adcfd0c) */
    uint32_t                crm_ol_rb;        /* CAM_CRM crm_c VCD7 curr_ol (0x0adce4dc) */
    uint32_t                cphy_rcgr_rb;     /* CAMCC cphy_rx CFG_RCGR (+0x1106c) */
    uint32_t                camnoc_rcgr_rb;   /* CAMCC camnoc_rt_axi CFG_RCGR (+0x112ec) */
    uint32_t                i2c_writes_sent;
    uint32_t                dma_poll_ms;      /* elapsed ms in frame-completion poll loop */
    uint32_t                vfe_bus_viol;     /* (img_size_viol<<16) | bus_viol (+0x1268/+0x1264) */
    uint32_t                sensor_ctrl_rb;   /* CCI readback before STREAM_OFF: (reg0100<<8)|reg4800 */
    int32_t                 peak_temp_dc;
    Tb376fcCamShutdownAudit shutdown;
} Tb376fcCamPhase2BResult;

/* ============================================================================
 * Pure Helper & Safety Firewall API (Unit-Tested under ASan+UBSan)
 * ============================================================================ */
void tb376fc_cam_zero_volatile(void *dst, size_t len);
Tb376fcCamBootMode tb376fc_cam_parse_boot_mode(uint32_t raw_arg);

bool tb376fc_cam_is_forbidden_pa(uint64_t pa, uint64_t bytes);
bool tb376fc_cam_is_reserved_gpio(uint32_t gpio);
bool tb376fc_cam_is_allowed_gpio(uint32_t gpio);
bool tb376fc_cam_smmu_is_excluded_cb(uint32_t cb, uint32_t num_s2_cb, uint32_t num_cb);

/* RPMh safety firewall + dedicated rail state machine */
int tb376fc_cam_rpmh_validate_write(uint32_t addr, uint32_t data);
int tb376fc_cam_rail_set(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    Tb376fcCamRailId rail,
    bool enable);
int tb376fc_cam_flash_set_current_ma(Tb376fcCamRailState *rails, uint32_t ma);

/* Watchdog & 55 degC RO TSENS thermal guard */
bool tb376fc_cam_watchdog_expired(uint64_t start_ns, uint64_t now_ns);
int  tb376fc_cam_tsens_decode_sn(uint32_t raw_reg, int32_t *out_deci_c);
int  tb376fc_cam_check_thermal_guard(const Tb376fcCamHwOps *ops, int32_t *out_peak_dc);

/* Safe TLMM GPIO helper (STRICTLY 0x0f100000 + gpio*0x1000; 10-GPIO whitelist) */
int tb376fc_cam_gpio_config(
    const Tb376fcCamHwOps *ops,
    uint32_t gpio,
    uint32_t func,
    uint32_t pull,
    bool output_en,
    bool i2c_pull,
    uint32_t out_val);
int tb376fc_cam_gpio_set(const Tb376fcCamHwOps *ops, uint32_t gpio, uint32_t out_val);
int tb376fc_cam_gpio_read_out(const Tb376fcCamHwOps *ops, uint32_t gpio, uint32_t *out_val);

/* Clock / GDSC / CCI0 / Power Sequence / Shutdown Audit */
int tb376fc_cam_cci_read_reg16(
    const Tb376fcCamHwOps *ops,
    uint32_t master,
    Tb376fcCamCciFreqMode freq_mode,
    uint8_t sid7,
    uint16_t reg_addr,
    uint16_t *out_val,
    uint64_t start_ns);

int tb376fc_cam_force_shutdown_and_audit(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    Tb376fcCamShutdownAudit *out_audit);

/* Phase 1 & Phase 2A End-to-End Orchestrators */
int tb376fc_cam_run_phase1_probe(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    Tb376fcCamPhase1Result *out_res);

int tb376fc_cam_smmu_discover_and_bind(
    const Tb376fcCamHwOps *ops,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint32_t iova_base,
    uint64_t dma_buf_pa,
    size_t dma_buf_bytes,
    Tb376fcCamSmmuBinding *out_bind);

int tb376fc_cam_smmu_unbind(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamSmmuBinding *bind);

void tb376fc_cam_compute_frame_stats(
    const uint8_t *buf,
    size_t len,
    Tb376fcCamFrameStats *out_stats);

int tb376fc_cam_run_phase2a_tpg(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint8_t *dma_buf_va,
    uint64_t dma_buf_pa,
    size_t dma_buf_bytes,
    Tb376fcCamPhase2AResult *out_res);

/* Phase 2B: Front Sunwin GC08A8 -> CSIPHY0 v2.2.1 -> CSID-Lite0 -> IFE-Lite0 RDI0 RAW10 */
uint16_t tb376fc_cam_csiphy_calc_settle_cnt(uint64_t timer_clk_hz, uint64_t data_rate_bps);

int tb376fc_cam_cci_write_reg16_table(
    const Tb376fcCamHwOps *ops,
    uint32_t master,
    Tb376fcCamCciFreqMode freq_mode,
    uint8_t sid7,
    const Tb376fcCamReg8Pair *pairs,
    size_t count,
    uint64_t start_ns,
    uint32_t *out_written);

int tb376fc_cam_smmu_discover_and_bind_pages(
    const Tb376fcCamHwOps *ops,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint32_t iova_base,
    const uint64_t *page_pas,
    size_t num_pages,
    Tb376fcCamSmmuBinding *out_bind);

void tb376fc_cam_compute_raw10_stats(
    const uint8_t *buf,
    uint32_t width_px,
    uint32_t height_px,
    uint32_t stride_bytes,
    Tb376fcCamRaw10Stats *out_stats);

int tb376fc_cam_run_phase2b_gc08a8(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint8_t *dma_buf_va,
    uint64_t dma_buf_pa,
    const uint64_t *dma_page_pas,
    size_t dma_buf_bytes,
    bool enable_color_bar,
    Tb376fcCamPhase2BResult *out_res);

int tb376fc_cam_run_phase2b_ov13b10(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint8_t *dma_buf_va,
    uint64_t dma_buf_pa,
    const uint64_t *dma_page_pas,
    size_t dma_buf_bytes,
    bool enable_color_bar,
    Tb376fcCamPhase2BResult *out_res);

/* ============================================================================
 * 4-Buffer Continuous IFE-Lite0 RDI Stream Ring & Self-Test API
 * ============================================================================ */
typedef struct Tb376fcCamStreamCtx {
    bool                    active;
    bool                    gdsc_enabled;
    bool                    ife_clocks_enabled;
    bool                    csiphy_enabled;
    bool                    sensor_powered;
    bool                    stream_on_sent;
    bool                    tpg_running;
    bool                    thermal_tripped;
    bool                    watchdog_tripped;
    uint16_t                sensor_chip_id;
    uint16_t                settle_cnt;
    Tb376fcCamCciFreqMode   active_cci_freq;
    Tb376fcCamIpcModeDesc   mode;
    uint32_t                slot_stride_bytes;
    uint32_t                ring_total_bytes;
    uint32_t                slot_offsets[TB376FC_CAM_IPC_RING_SLOTS];
    uint32_t                slot_iovas[TB376FC_CAM_IPC_RING_SLOTS];
    uint8_t                *ring_va;
    Tb376fcCamSmmuBinding   smmu;
    uint32_t                write_slot;
    uint32_t                next_armed_slot;
    uint32_t                startup_empty_eof;
    uint64_t                seq;
    uint64_t                frames_captured;
    uint64_t                frames_dropped;
    uint64_t                open_ns;
    uint64_t                last_frame_ns;
    uint64_t                last_activity_ns;
    uint64_t                last_thermal_ns;
    uint32_t                cur_exposure_lines;
    uint32_t                cur_gain_x256;
    uint32_t                vts_lines;
    uint32_t                line_time_ns;
    int32_t                 peak_temp_dc;
    int32_t                 cur_temp_dc;
    bool                    thermal_warn_active;
    bool                    dropped_before_next;
    bool                    vbi_eof_consumed;
    bool                    vcm_powered;
    bool                    vcm_ready;
    uint16_t                vcm_dac;
    uint32_t                i2c_writes_sent;
    uint32_t                csid_hw_ver;
    uint32_t                vfe_hw_ver;
    uint32_t                last_smmu_fsr;
    uint32_t                slots_written_mask;
    uint32_t                ae_applied_flag;
    uint32_t                focus_applied_flag;
    uint64_t                last_sof_ns;
    uint32_t                last_rdi0_st;
    uint32_t                last_rx_st;
    uint32_t                last_bd_st;
    uint32_t                last_bus_st0;
    uint32_t                last_wma3;
    uint32_t                last_bus_viol;
    bool                    rdi0_sticky_cleared;
    uint32_t                last_wma0;
    uint32_t                last_wma2;
    uint32_t                soft_rec_total;
    uint32_t                soft_rec_win_cnt;
    uint64_t                soft_rec_win_start_ns;
    uint64_t                soft_rec_last_ns;
    uint32_t                soft_rec_pending_log;
    uint32_t                soft_rec_last_reason;
    uint32_t                soft_rec_last_rdi0;
    uint32_t                soft_rec_last_viol;
    uint32_t                soft_rec_last_wma3;
    int                     last_error;
} Tb376fcCamStreamCtx;

typedef struct Tb376fcCamRingSelftestResult {
    int                     status;
    uint16_t                sensor_chip_id;
    uint16_t                sensor_slot;
    uint32_t                target_frames;
    uint32_t                frames_captured;
    uint32_t                frames_dropped;
    uint32_t                slots_written_mask;
    int32_t                 smmu_cb;
    uint32_t                smmu_fsr;
    bool                    smmu_fsr_clean;
    bool                    thermal_tripped;
    bool                    watchdog_tripped;
    uint32_t                first_frame_crc32;
    uint32_t                last_frame_crc32;
    uint32_t                last_frame_nzpx;
    uint16_t                last_min_luma;
    uint16_t                last_mean_luma;
    uint16_t                last_max_luma;
    uint16_t                pad16;
    int32_t                 peak_temp_dc;
    uint32_t                elapsed_ms;
    Tb376fcCamShutdownAudit shutdown;
} Tb376fcCamRingSelftestResult;

int tb376fc_cam_ipc_resolve_mode(
    const Tb376fcCamIpcModeReq *req,
    Tb376fcCamIpcModeResp *out_resp,
    uint32_t *out_pt_pool_bytes);

void tb376fc_cam_ipc_default_ae_for_slot(
    uint32_t sensor_slot,
    uint32_t *out_exp_lines,
    uint32_t *out_gain_x256);

void tb376fc_cam_ipc_stage_pending_ae(
    const Tb376fcCamIpcAeGainResp *clamped,
    uint32_t req_flags,
    Tb376fcCamIpcAeGainReq *out_pending);

int tb376fc_cam_ipc_clamp_ae_gain(
    uint32_t sensor_slot,
    uint32_t cur_exp_lines,
    uint32_t cur_gain_x256,
    uint32_t vts_lines,
    const Tb376fcCamIpcAeGainReq *req,
    Tb376fcCamIpcAeGainResp *out_resp);

int tb376fc_cam_stream_open(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    const Tb376fcCamIpcOpenReq *req,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint8_t *ring_va,
    uint64_t ring_pa,
    const uint64_t *ring_page_pas,
    size_t ring_bytes,
    Tb376fcCamStreamCtx *ctx);

int tb376fc_cam_stream_poll_step(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamStreamCtx *ctx,
    bool *out_frame_ready,
    Tb376fcCamIpcFrameMeta *out_meta);

void tb376fc_cam_stream_touch_activity(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamStreamCtx *ctx);

int tb376fc_cam_stream_apply_ae_gain(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamStreamCtx *ctx,
    const Tb376fcCamIpcAeGainReq *req,
    Tb376fcCamIpcAeGainResp *out_resp);

int tb376fc_cam_stream_set_focus_dac(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamStreamCtx *ctx,
    uint16_t dac);

/* Strict [0, 1023] 10-bit GT9772 DAC clamp & bounded per-step slew helper. */
uint16_t tb376fc_cam_vcm_clamp_dac(int32_t raw_dac);
uint16_t tb376fc_cam_vcm_slew_step(uint16_t cur_dac, uint16_t target_dac, uint16_t max_step);

/* Smooth slew-damped GT9772 focus move: single I2C write when |target - cur| <= max_step
 * (or max_step == 0), otherwise ramps in <= max_step increments with bounded inter-step
 * mechanical damping delay so large jumps do not induce lens ringing. */
int tb376fc_cam_stream_set_focus_dac_slew(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamStreamCtx *ctx,
    uint16_t target_dac,
    uint16_t max_step,
    uint32_t step_delay_us);

/* Validate resolved mode DMA geometry, 16-byte VFE WM0 stride alignment, 16 KiB slot
 * stride alignment, SMMU PT pool ceiling (<= 256 KiB), and caller ring/PT capacities. */
int tb376fc_cam_validate_mode_layout(
    const Tb376fcCamIpcModeResp *resp,
    uint32_t req_pt_pool_bytes,
    size_t avail_ring_bytes,
    size_t avail_pt_bytes);

/* Resolve requested mode or fall back cleanly when caller ring/PT capacity fits a lower-
 * footprint verified sensor mode (e.g. Rear 4208x3120 16.4 MB mode=0 -> 4208x2368 mode=1). */
int tb376fc_cam_ipc_select_mode_for_ring(
    uint32_t sensor_slot,
    uint32_t requested_mode_id,
    uint32_t fps_num,
    uint32_t flags,
    size_t avail_ring_bytes,
    size_t avail_pt_bytes,
    Tb376fcCamIpcModeResp *out_resp,
    uint32_t *out_pt_pool_bytes,
    bool *out_fell_back);

/* Stream teardown origin policy for userspace ring mapping safety.
 * Async kernel-initiated aborts (S2Idle will_sleep / worker watchdog/stall/thermal)
 * MUST NOT unmap userspace IOMemoryMap out from under an active ISP reader thread;
 * IOUserClient::free() releases mappings cleanly on IOServiceClose / clientDied. */
typedef enum Tb376fcCamTeardownOrigin {
    TB376FC_CAM_TEARDOWN_CLIENT_CLOSE  = 0,
    TB376FC_CAM_TEARDOWN_SEL_CLOSE     = 1,
    TB376FC_CAM_TEARDOWN_OPEN_ROLLBACK = 2,
    TB376FC_CAM_TEARDOWN_ASYNC_SLEEP   = 3,
    TB376FC_CAM_TEARDOWN_ASYNC_WORKER  = 4
} Tb376fcCamTeardownOrigin;

bool tb376fc_cam_should_unmap_user_ring(Tb376fcCamTeardownOrigin origin);

/* Pure rate-limit & trigger predicate for bounded in-kernel CSID+WM0 soft re-arm. */
bool tb376fc_cam_soft_rec_should_trigger(
    uint32_t sensor_slot,
    bool camif_sof,
    bool frame_done,
    uint32_t img_viol,
    uint32_t rx_st,
    uint64_t now_ns,
    uint64_t last_frame_ns,
    uint32_t soft_rec_total,
    uint32_t soft_rec_win_cnt,
    uint64_t soft_rec_win_start_ns,
    uint64_t soft_rec_last_ns);

/* IOReturn classification for TB376FC_CAM_SEL_OPEN_POWER_ON failures.
 * Both TB376FC_CAM_ERR_THERMAL and TB376FC_CAM_ERR_SLEEP_ABORT MUST map to
 * kIOReturnAborted (-ECANCELED) so userspace sleep-park recognizes mid-open
 * S2Idle aborts even when XNU omits structureOutput copy-out on error. */
typedef enum Tb376fcCamOpenIoClass {
    TB376FC_CAM_OPEN_IO_SUCCESS = 0,
    TB376FC_CAM_OPEN_IO_NOMEM   = 1,
    TB376FC_CAM_OPEN_IO_ABORTED = 2,
    TB376FC_CAM_OPEN_IO_IOERROR = 3
} Tb376fcCamOpenIoClass;

static inline Tb376fcCamOpenIoClass tb376fc_cam_open_error_class(int rc) {
    if (rc == TB376FC_CAM_OK) {
        return TB376FC_CAM_OPEN_IO_SUCCESS;
    }
    if (rc == TB376FC_CAM_ERR_NOMEM) {
        return TB376FC_CAM_OPEN_IO_NOMEM;
    }
    if (rc == TB376FC_CAM_ERR_THERMAL || rc == TB376FC_CAM_ERR_SLEEP_ABORT) {
        return TB376FC_CAM_OPEN_IO_ABORTED;
    }
    return TB376FC_CAM_OPEN_IO_IOERROR;
}

/* Re-check standby / sleep-epoch right after stream_open() returns (before
 * spawning the capture worker) so a sleep request arriving after stream_open's
 * last internal check rolls back cleanly instead of returning stale success. */
static inline bool tb376fc_cam_open_should_abort_for_sleep(
    bool standby_active,
    uint32_t current_sleep_epoch,
    uint32_t open_sleep_epoch,
    bool stop_requested) {
    return standby_active || (current_sleep_epoch != open_sleep_epoch) || stop_requested;
}

/* Propagate TB376FC_CAM_ERR_SLEEP_ABORT (-20) into streamError, ctx->last_error,
 * and shared-ring hdr->last_error before wakeup / stream_close on S2Idle teardown. */
void tb376fc_cam_stream_mark_teardown_origin(
    Tb376fcCamStreamCtx *ctx,
    void *ring_va,
    Tb376fcCamTeardownOrigin origin,
    int *inout_stream_error);

int tb376fc_cam_stream_close(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    Tb376fcCamStreamCtx *ctx,
    Tb376fcCamShutdownAudit *out_audit);

int tb376fc_cam_run_ring_selftest(
    const Tb376fcCamHwOps *ops,
    Tb376fcCamRailState *rails,
    const Tb376fcCamIpcOpenReq *req,
    uint32_t target_frames,
    void *pt_pool_va,
    uint64_t pt_pool_pa,
    size_t pt_pool_bytes,
    uint8_t *ring_va,
    uint64_t ring_pa,
    const uint64_t *ring_page_pas,
    size_t ring_bytes,
    Tb376fcCamRingSelftestResult *out_res);

/* Strong XNU Kernel Entrypoints (Coordinated with @) */
uint32_t tb376fc_cam_last_rpmh_diag(void);
int      tb376fc_camera_start(void);
void     tb376fc_camera_will_sleep(void);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_CAMERA_H */
