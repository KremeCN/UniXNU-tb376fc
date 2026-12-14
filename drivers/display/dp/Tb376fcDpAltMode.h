// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP, soc_id 694 rev 1.1)
// — USB-C DisplayPort Alt-Mode & Secondary DPU11 External Display:
//   - Boot-arg staged: tb376fc-dp=0 (default: 100% INERT, 0 MMIO/I2C/PHY/RPMh/heap)
//       =1 Phase 1: WCD939x SBU switch + L3B/clocks + QMP v420 + DP AUX DPCD & EDID
//       =2 Phase 2: 4nm-v1.1 DP PLL + Link Training + dp_p0 TPG & DPU11 CTL_1 color bars
//       =3 Phase 3: Secondary NativeExternalDisplay : IOMobileFramebufferLegacy (/arm-io/dispext0)
//   - DPU11 mapped strictly from 0x0ae00000 using ONLY CTL_1/DMA_0..1/LM_2..3/PP_2..3/MERGE_3D_1/DSC_2/INTF_0
//   - Disjoint SMMU CB2 IOVA window [0x90000000, 0x98000000) (L2[128..191])
//   - Hardware safety firewall: NEVER assert GCC_USB30_PRIM_BCR / GCC_QUSB2PHY_PRIM_BCR,
//     NEVER clear wcd_usbss [4:3] or tcsr_usb2_clkref_en, NEVER disable shared ldob2/ldob4,
//     NEVER touch internal CTL_0/VIG_0..1/LM_0..1/PP_0..1/DSC_0..1(0x0ae81000)/INTF_1..2!
// Target OS: iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e, J820AP)

#ifndef TB376FC_DP_ALTMODE_H
#define TB376FC_DP_ALTMODE_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "Tb376fcUsbOtg.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// Status / Error Codes
// ============================================================================
enum {
    TB376FC_DP_OK                  = 0,
    TB376FC_DP_ERR_ARG             = -1,
    TB376FC_DP_ERR_INERT           = -2,
    TB376FC_DP_ERR_FORBIDDEN_PA    = -3,
    TB376FC_DP_ERR_FORBIDDEN_RAIL  = -4,
    TB376FC_DP_ERR_MMIO            = -5,
    TB376FC_DP_ERR_I2C             = -6,
    TB376FC_DP_ERR_AUX_NACK        = -7,
    TB376FC_DP_ERR_AUX_DEFER       = -8,
    TB376FC_DP_ERR_AUX_TIMEOUT     = -9,
    TB376FC_DP_ERR_PLL_LOCK        = -10,
    TB376FC_DP_ERR_LINK_TRAIN      = -11,
    TB376FC_DP_ERR_EDID            = -12,
    TB376FC_DP_ERR_MODE            = -13,
    TB376FC_DP_ERR_CB2_BOUNDS      = -14,
    TB376FC_DP_ERR_STATE           = -15,
    TB376FC_DP_ERR_NOT_READY       = -16,
    TB376FC_DP_ERR_NOMEM           = -17,
    TB376FC_DP_ERR_TIMEOUT         = -18
};

// ============================================================================
// Boot-Arg Staged Bring-Up (tb376fc-dp=0 default: 100% INERT)
// ============================================================================
typedef enum {
    TB376FC_DP_STAGE_OFF         = 0, // Default: 100% inert (0 MMIO/I2C/PHY/RPMh/heap)
    TB376FC_DP_STAGE_AUX_EDID    = 1, // Phase 1: WCD939x SBU + QMP v420 + DP AUX DPCD/EDID
    TB376FC_DP_STAGE_TPG_DPU     = 2, // Phase 2: 4nm PLL + Link Training + dp_p0 TPG + CTL_1 DPU bars
    TB376FC_DP_STAGE_EXT_DISPLAY = 3  // Phase 3: Secondary NativeExternalDisplay (IOMobileFramebufferLegacy)
} Tb376fcDpStage;

// ============================================================================
// Binary-Verified SM8735P TB376FC Physical Memory Map (running.dts / msm_drm.ko)
// ============================================================================
// DP Controller (sde_dp@0af54000, qcom,phy-version=0x600 -> dp_catalog_get_v420)
#define TB376FC_DP_AHB_PA                  UINT64_C(0x000000000af54000)
#define TB376FC_DP_AHB_SIZE                UINT64_C(0x0000000000000104)
#define TB376FC_DP_AUX_PA                  UINT64_C(0x000000000af54200)
#define TB376FC_DP_AUX_SIZE                UINT64_C(0x00000000000000c0)
#define TB376FC_DP_LINK_PA                 UINT64_C(0x000000000af55000)
#define TB376FC_DP_LINK_SIZE               UINT64_C(0x0000000000000770)
#define TB376FC_DP_P0_PA                   UINT64_C(0x000000000af56000)
#define TB376FC_DP_P0_SIZE                 UINT64_C(0x000000000000009c)
#define TB376FC_DP_P1_PA                   UINT64_C(0x000000000af57000)
#define TB376FC_DP_P1_SIZE                 UINT64_C(0x000000000000009c)
#define TB376FC_DP_CTRL_SPAN_SIZE          UINT64_C(0x0000000000004000)
#define TB376FC_DP_HDCP_PA                 UINT64_C(0x000000000aee1000) // Keep disabled
#define TB376FC_DP_MAX_PCLK_KHZ            UINT32_C(675000)             // 0xa4cb8
#define TB376FC_DP_MDSS_IRQ_BIT            UINT32_C(12)                 // 0x0ae00010 bit 12
#define TB376FC_DP_MDSS_GIC_SPI            UINT32_C(83)                 // 0x53, INTID 115

// USB-C QMP Combo PHY v420 & 4nm-v1.1 DP PLL (usb_qmp_dp_phy@088e8000)
#define TB376FC_DP_QMP_COM_PA              UINT64_C(0x00000000088e8000)
#define TB376FC_DP_QMP_COM_SIZE            UINT64_C(0x0000000000000020)
#define TB376FC_DP_PLL_PA                  UINT64_C(0x00000000088ea000)
#define TB376FC_DP_PLL_SIZE                UINT64_C(0x0000000000000200)
#define TB376FC_DP_TX0_PA                  UINT64_C(0x00000000088ea200)
#define TB376FC_DP_TX0_SIZE                UINT64_C(0x0000000000000200)
#define TB376FC_DP_TX1_PA                  UINT64_C(0x00000000088ea600)
#define TB376FC_DP_TX1_SIZE                UINT64_C(0x0000000000000200)
#define TB376FC_DP_PHY_PA                  UINT64_C(0x00000000088eaa00)
#define TB376FC_DP_PHY_SIZE                UINT64_C(0x0000000000000200)
#define TB376FC_DP_QMP_WRAPPER_SIZE        UINT64_C(0x0000000000003000)

// Mandatory DP AUX SBU Switch: wcd_usbss (wcd939x_i2c@0e on qupv3_se3_i2c@0x00a8c000)
#define TB376FC_DP_QUPV3_SE3_I2C_PA        UINT64_C(0x0000000000a8c000)
#define TB376FC_DP_QUPV3_SE3_I2C_SIZE      UINT64_C(0x0000000000004000)
#define TB376FC_DP_WCD_USBSS_I2C_ADDR      UINT8_C(0x0e)
#define TB376FC_DP_TLMM_GPIO60_PA          UINT64_C(0x000000000f13c000) // qup1_se3_l0 SDA (func=1)
#define TB376FC_DP_TLMM_GPIO61_PA          UINT64_C(0x000000000f13d000) // qup1_se3_l1 SCL (func=1)
#define TB376FC_DP_TLMM_QUP1_SE3_FUNC      UINT32_C(1)

// WCD939x USBSS Page 0x00 / Page 0x04 Registers (wcd_usbss_i2c.ko:0x1244..0x1334, 0x1dc4, 0x1f9c)
#define TB376FC_DP_WCD_REG_PAGE_SEL        UINT8_C(0x00)
#define TB376FC_DP_WCD_PAGE_CTRL           UINT8_C(0x00)
#define TB376FC_DP_WCD_PAGE_SWITCH         UINT8_C(0x04)
#define TB376FC_DP_WCD_REG_CTRL_80         UINT8_C(0x80) // Page 0x00: 0x080 mask 0xe0 = 0xe0 (DP SBU enable)
#define TB376FC_DP_WCD_REG_CTRL_81         UINT8_C(0x81) // Page 0x00: 0x081 mask 0x07 = 0x01
#define TB376FC_DP_WCD_REG_SW_ENABLE       UINT8_C(0x03) // Page 0x04: 0x403
#define TB376FC_DP_WCD_REG_SW_SELECT0      UINT8_C(0x04) // Page 0x04: 0x404
#define TB376FC_DP_WCD_REG_SW_STATUS1      UINT8_C(0x07) // Page 0x04: 0x407
#define TB376FC_DP_WCD_REG_STANDBY         UINT8_C(0x19) // Page 0x04: 0x419 bit 4 = standby (0 = awake)
#define TB376FC_DP_WCD_STANDBY_BIT         UINT8_C(0x10)
#define TB376FC_DP_WCD_SBU_EN_MASK         UINT8_C(0x60) // bits [6:5] SBU1/SBU2 ONLY!
#define TB376FC_DP_WCD_DNDP_PRESERVE_MASK  UINT8_C(0x18) // bits [4:3] D+/D- MUST NEVER BE CLEARED!
#define TB376FC_DP_WCD_SEL_SBU_MASK        UINT8_C(0xc0) // bits [7:6]
#define TB376FC_DP_WCD_SEL_CC1             UINT8_C(0x40) // SBU1->AUX+, SBU2->AUX-
#define TB376FC_DP_WCD_SEL_CC2             UINT8_C(0x80) // SBU1->AUX-, SBU2->AUX+
#define TB376FC_DP_WCD_SEL_OFF             UINT8_C(0x00)
#define TB376FC_DP_WCD_STATUS_MASK         UINT8_C(0xcc)
#define TB376FC_DP_WCD_STATUS_CC1          UINT8_C(0x48)
#define TB376FC_DP_WCD_STATUS_CC2          UINT8_C(0x84)

// Clocks, GDSCs & TCSRCC (dispcc-tuna.ko / gcc-tuna.ko / tcsrcc-tuna.ko)
#define TB376FC_DP_DISPCC_BASE_PA          UINT64_C(0x000000000af00000)
#define TB376FC_DP_DISPCC_SIZE             UINT64_C(0x0000000000010000)
#define TB376FC_DP_DISPCC_MDSS_GDSC_OFF    UINT32_C(0x9000)
#define TB376FC_DP_DISPCC_AHB_CBCR_OFF     UINT32_C(0x80b0)
#define TB376FC_DP_DISPCC_MDP_CBCR_OFF     UINT32_C(0x8010)
#define TB376FC_DP_DISPCC_AUX_CBCR_OFF     UINT32_C(0x8064)
#define TB376FC_DP_DISPCC_AUX_RCGR_OFF     UINT32_C(0x8234)
#define TB376FC_DP_DISPCC_LINK_CBCR_OFF    UINT32_C(0x804c)
#define TB376FC_DP_DISPCC_LINK_RCGR_OFF    UINT32_C(0x81e8)
#define TB376FC_DP_DISPCC_LINK_DIV_OFF     UINT32_C(0x8200)
#define TB376FC_DP_DISPCC_LINK_INTF_OFF    UINT32_C(0x8054)
#define TB376FC_DP_DISPCC_USB_RTR_INTF_OFF UINT32_C(0x8050)
#define TB376FC_DP_DISPCC_PIXEL0_CBCR_OFF  UINT32_C(0x805c)
#define TB376FC_DP_DISPCC_PIXEL0_RCGR_OFF  UINT32_C(0x8204)
#define TB376FC_DP_DISPCC_NON_GDSC_AHB_OFF UINT32_C(0xc004) // dispcc-tuna.ko disp_cc_mdss_non_gdsc_ahb_clk
#define TB376FC_DP_DISPCC_MDP_CLK_SRC_OFF  UINT32_C(0x8154) // DISP_CC_MDSS_MDP_CLK_SRC CFG_RCGR (RO check on wake)
#define TB376FC_DP_DISPCC_MDP_CLK_SRC_XO   UINT32_C(0x00100001) // Stage 3A-2 sleep XO 19.2 MHz park value

#define TB376FC_DP_GCC_BASE_PA             UINT64_C(0x0000000000100000)
#define TB376FC_DP_GCC_SIZE                UINT64_C(0x0000000000080000)
#define TB376FC_DP_GCC_USB30_GDSC_PA       UINT64_C(0x0000000000139004)
#define TB376FC_DP_GCC_CFG_NOC_USB3_PA     UINT64_C(0x0000000000139090)
#define TB376FC_DP_GCC_USB3_PHY_BCR_PA     UINT64_C(0x0000000000150000) // gcc_tuna_resets[0x17] phy_reset (NOT eUSB2!)
#define TB376FC_DP_GCC_USB3_PHY_GDSC_PA    UINT64_C(0x0000000000150018)
#define TB376FC_DP_GCC_USB3_DP_BCR_PA      UINT64_C(0x0000000000150008) // gcc_tuna_resets[0x15] FORBIDDEN when USB3 concurrent!
#define TB376FC_DP_GCC_USB3_PHY_AUX_PA     UINT64_C(0x0000000000139064)
#define TB376FC_DP_GCC_USB3_PHY_AUX_SRC_PA UINT64_C(0x0000000000139074)
#define TB376FC_DP_GCC_USB3_COM_AUX_PA     UINT64_C(0x0000000000139068)
#define TB376FC_DP_GCC_USB3_PIPE_CBCR_PA   UINT64_C(0x000000000013906c)
#define TB376FC_DP_GCC_USB3_PIPE_MUX_PA    UINT64_C(0x0000000000139070)
#define TB376FC_DP_GCC_APCS_VOTE1_PA       UINT64_C(0x0000000000152008)
#define TB376FC_DP_GCC_GPLL0_ENA_PA        UINT64_C(0x0000000000152020)
#define TB376FC_DP_GCC_VOTE_QUP1_CORE_2X_BIT (UINT32_C(1) << 18)
#define TB376FC_DP_GCC_VOTE_QUP1_CORE_BIT    (UINT32_C(1) << 19)
#define TB376FC_DP_GCC_VOTE_QUP1_M_AHB_BIT   (UINT32_C(1) << 20)
#define TB376FC_DP_GCC_VOTE_QUP1_S_AHB_BIT   (UINT32_C(1) << 21)
#define TB376FC_DP_GCC_VOTE_QUP1_S3_BIT      (UINT32_C(1) << 25)
#define TB376FC_DP_GCC_QUP1_S3_CBCR_PA     UINT64_C(0x0000000000118290)
#define TB376FC_DP_GCC_QUP1_S3_RCGR_PA     UINT64_C(0x00000000001182a0)
#define TB376FC_DP_GCC_QUP1_S3_DFSR_PA     UINT64_C(0x00000000001182b4)
#define TB376FC_DP_GCC_QUP1_M_AHB_CBCR_PA  UINT64_C(0x0000000000123000)
#define TB376FC_DP_GCC_QUP1_S_AHB_CBCR_PA  UINT64_C(0x0000000000123004)
#define TB376FC_DP_GCC_QUP1_CORE_CBCR_PA   UINT64_C(0x0000000000123008)
#define TB376FC_DP_GCC_QUP1_CORE_2X_CBCR_PA UINT64_C(0x000000000012301c)

#define TB376FC_DP_TCSRCC_BASE_PA          UINT64_C(0x0000000001fbf000)
#define TB376FC_DP_TCSR_USB3_CLKREF_PA     UINT64_C(0x0000000001fbf010)

// RPMh apps_rsc-drv-2 (0x17a20000) VRM & BCM addresses (cmd-db.txt)
#define TB376FC_DP_RPMH_DRV2_PA            UINT64_C(0x0000000017a20000)
#define TB376FC_DP_RPMH_DRV2_SIZE          UINT64_C(0x0000000000010000)
#define TB376FC_DP_RPMH_VRM_LDOB3_ADDR     UINT32_C(0x00040600) // pmxr2230_l3 (vdda-0p9, shared eusb2_phy0!)
#define TB376FC_DP_RPMH_VRM_LDOB7_ADDR     UINT32_C(0x00041b00) // pmxr2230_l7 (vdd-usb-cp, enable-only!)
#define TB376FC_DP_RPMH_BCM_QUP1_ADDR      UINT32_C(0x00050044) // QUP1 BCM clock vote
#define TB376FC_DP_RPMH_BCM_CN0_ADDR       UINT32_C(0x00050030) // CN0 interconnect BCM
#define TB376FC_DP_RPMH_BCM_SN0_ADDR       UINT32_C(0x00050010) // SN0 interconnect BCM
#define TB376FC_DP_RPMH_FORBID_LDOB2_ADDR  UINT32_C(0x00040500) // SHARED — NEVER DISABLE!
#define TB376FC_DP_RPMH_FORBID_LDOB4_ADDR  UINT32_C(0x00040e00) // SHARED — NEVER DISABLE!
#define TB376FC_DP_RPMH_VRM_VOLT_OFF       UINT32_C(0x00)
#define TB376FC_DP_RPMH_VRM_ENABLE_OFF     UINT32_C(0x04)
#define TB376FC_DP_RPMH_VRM_MODE_OFF       UINT32_C(0x08)
#define TB376FC_DP_RPMH_VRM_MODE_HPM       UINT32_C(0x07)
#define TB376FC_DP_RPMH_LDOB3_SKIP         UINT32_C(0)   // Default: keep live UEFI 880 mV HPM LDOB3 untouched (0 RPMh writes!)
#define TB376FC_DP_RPMH_LDOB3_EN_ONLY      UINT32_C(1)   // Opt-in tb376fc-dp-ldob3-mv=1: 1-cmd ENABLE=1 only (0 voltage ramp)
#define TB376FC_DP_RPMH_LDOB3_MIN_MV       UINT32_C(912)
#define TB376FC_DP_RPMH_LDOB3_MAX_MV       UINT32_C(950)

// ============================================================================
// DPU11 Secondary Pipeline — MAPPED STRICTLY FROM 0x0ae00000 (NOT 0x0ae01000!)
// ============================================================================
#define TB376FC_DP_DPU_BASE_PA             UINT64_C(0x000000000ae00000)
#define TB376FC_DP_DPU_SPAN_SIZE           UINT64_C(0x0000000000090000)
#define TB376FC_DP_DPU_WRONG_BASE_PA       UINT64_C(0x000000000ae01000) // NativeLegacyDisplay offset trap!
#define TB376FC_DP_MDSS_HW_INTR_STATUS_PA  UINT64_C(0x000000000ae00010)

// ALLOWED External DP DPU11 Blocks (100% disjoint from internal dual-DSI)
#define TB376FC_DP_DPU_CTL1_PA             UINT64_C(0x000000000ae17000)
#define TB376FC_DP_DPU_CTL1_SIZE           UINT64_C(0x0000000000001000)
#define TB376FC_DP_DPU_DMA0_PA             UINT64_C(0x000000000ae25000)
#define TB376FC_DP_DPU_DMA0_SIZE           UINT64_C(0x0000000000002000)
#define TB376FC_DP_DPU_DMA1_PA             UINT64_C(0x000000000ae27000)
#define TB376FC_DP_DPU_DMA1_SIZE           UINT64_C(0x0000000000002000)
#define TB376FC_DP_DPU_INTF0_PA            UINT64_C(0x000000000ae35000)
#define TB376FC_DP_DPU_INTF0_SIZE          UINT64_C(0x0000000000001000)
#define TB376FC_DP_DPU_LM2_PA              UINT64_C(0x000000000ae47000)
#define TB376FC_DP_DPU_LM2_SIZE            UINT64_C(0x0000000000001000)
#define TB376FC_DP_DPU_LM3_PA              UINT64_C(0x000000000ae48000)
#define TB376FC_DP_DPU_LM3_SIZE            UINT64_C(0x0000000000001000)
#define TB376FC_DP_DPU_MERGE3D1_PA         UINT64_C(0x000000000ae50000)
#define TB376FC_DP_DPU_MERGE3D1_SIZE       UINT64_C(0x0000000000001000)
#define TB376FC_DP_DPU_PP2_PA              UINT64_C(0x000000000ae6c000)
#define TB376FC_DP_DPU_PP2_SIZE            UINT64_C(0x0000000000001000)
#define TB376FC_DP_DPU_PP3_PA              UINT64_C(0x000000000ae6d000)
#define TB376FC_DP_DPU_PP3_SIZE            UINT64_C(0x0000000000001000)
#define TB376FC_DP_DPU_DSC2_PA             UINT64_C(0x000000000ae82000)
#define TB376FC_DP_DPU_DSC2_SIZE           UINT64_C(0x0000000000001000)

// FORBIDDEN Internal Dual-DSI DPU11 Blocks (NEVER TOUCH!)
#define TB376FC_DP_FORBID_VIG0_PA          UINT64_C(0x000000000ae05000)
#define TB376FC_DP_FORBID_VIG1_PA          UINT64_C(0x000000000ae07000)
#define TB376FC_DP_FORBID_CTL0_PA          UINT64_C(0x000000000ae16000)
#define TB376FC_DP_FORBID_INTF1_PA         UINT64_C(0x000000000ae36000)
#define TB376FC_DP_FORBID_INTF2_PA         UINT64_C(0x000000000ae37000)
#define TB376FC_DP_FORBID_LM0_PA           UINT64_C(0x000000000ae45000)
#define TB376FC_DP_FORBID_LM1_PA           UINT64_C(0x000000000ae46000)
#define TB376FC_DP_FORBID_MERGE3D0_PA      UINT64_C(0x000000000ae4f000)
#define TB376FC_DP_FORBID_DSPP0_PA         UINT64_C(0x000000000ae55000)
#define TB376FC_DP_FORBID_DSPP1_PA         UINT64_C(0x000000000ae57000)
#define TB376FC_DP_FORBID_PP0_PA           UINT64_C(0x000000000ae6a000)
#define TB376FC_DP_FORBID_PP1_PA           UINT64_C(0x000000000ae6b000)
#define TB376FC_DP_FORBID_DSC01_PA         UINT64_C(0x000000000ae81000)

// FORBIDDEN USB 2.0 Kill BCRs, eUSB2 Refclk, Internal DSI0/1 & Carveouts
#define TB376FC_DP_FORBID_DSI01_PA         UINT64_C(0x000000000ae94000)
#define TB376FC_DP_FORBID_DSI01_END        UINT64_C(0x000000000ae98000)
#define TB376FC_DP_FORBID_USB30_BCR_PA     UINT64_C(0x0000000000139000)
#define TB376FC_DP_FORBID_QUSB2_BCR_PA     UINT64_C(0x0000000000112000)
#define TB376FC_DP_FORBID_USB2_CLKREF_PA   UINT64_C(0x0000000001fbf004)
#define TB376FC_DP_FORBID_GUSB2PHYCFG0_PA  UINT64_C(0x000000000a60c200)
#define TB376FC_DP_FORBID_SPMI_CNFG_PA     UINT64_C(0x000000000c42d000)
#define TB376FC_DP_FORBID_SPMI_CNFG_END    UINT64_C(0x000000000c431000)
#define TB376FC_DP_FORBID_SPMI_INTR_PA     UINT64_C(0x000000000c4c0000)
#define TB376FC_DP_FORBID_SPMI_INTR_END    UINT64_C(0x000000000c4d0000)
#define TB376FC_DP_FORBID_SPMI_CHNLS_PA    UINT64_C(0x000000000c500000)
#define TB376FC_DP_FORBID_SPMI_CHNLS_END   UINT64_C(0x000000000c900000)
#define TB376FC_DP_FORBID_TLMM_XPU_PA      UINT64_C(0x000000000f000000)
#define TB376FC_DP_FORBID_TLMM_XPU_END     UINT64_C(0x000000000f100000)
#define TB376FC_DP_FORBID_TLMM_ALL_END     UINT64_C(0x000000000f200000)
#define TB376FC_DP_FORBID_DISP_RDUMP_PA    UINT64_C(0x00000000fc800000)
#define TB376FC_DP_FORBID_DISP_RDUMP_END   UINT64_C(0x00000000fd000000)
#define TB376FC_DP_FORBID_SPLASH_END       UINT64_C(0x00000000ff400000)
#define TB376FC_DP_FORBID_HIGH_DRAM_PA     UINT64_C(0x00000009f4110000)
#define TB376FC_DP_FORBID_HIGH_DRAM_END    UINT64_C(0x0000000a00000000)
#define TB376FC_DP_PA_36BIT_LIMIT          UINT64_C(0x0000001000000000)

// SMMU CB2 Disjoint External DP IOVA Window: L1[2] L2[128..191] = [0x90000000, 0x98000000)
#define TB376FC_DP_CB2_INT_IOVA_BASE       UINT64_C(0x0000000080000000)
#define TB376FC_DP_CB2_INT_IOVA_END        UINT64_C(0x000000008a000000)
#define TB376FC_DP_CB2_EXT_IOVA_BASE       UINT64_C(0x0000000090000000)
#define TB376FC_DP_CB2_EXT_IOVA_END        UINT64_C(0x0000000098000000)
#define TB376FC_DP_CB2_EXT_SLOTS           UINT32_C(4)
#define TB376FC_DP_CB2_EXT_SLOT_BYTES      UINT64_C(0x0000000002000000) // 32 MiB/slot
#define TB376FC_DP_CB2_EXT_L2_START        UINT32_C(128)
#define TB376FC_DP_CB2_EXT_L2_END          UINT32_C(191)
#define TB376FC_DP_CB2_L1_3_FORBID_BASE    UINT64_C(0x00000000c0000000)

// ============================================================================
// Binary-Verified Register Offsets (Cross-Audited Against Stock msm_drm.ko & running.dts)
// ============================================================================
// dp_ahb (0x0af54000)
#define TB376FC_DP_AHB_SW_RESET            UINT32_C(0x010)
#define TB376FC_DP_AHB_PHY_CTRL            UINT32_C(0x014) // dp_catalog_ctrl_phy_reset (0x5 -> 1ms -> 0x0)
#define TB376FC_DP_AHB_INTR_STATUS         UINT32_C(0x020)
#define TB376FC_DP_AHB_INTR_STATUS2        UINT32_C(0x024)
// Verified msm_drm.ko dp_ctrl_isr@0x2970c: INTR_STATUS2 BIT(3)=IDLE_PATTERN_SENT, BIT(4)=ACK
#define TB376FC_DP_AHB_INTR2_IDLE_SENT     (UINT32_C(1) << 3)
#define TB376FC_DP_AHB_INTR2_IDLE_ACK      (UINT32_C(1) << 4)

// dp_aux (0x0af54200, verified against msm_drm.ko dp_catalog_aux_* + dp_aux_isr)
#define TB376FC_DP_AUX_CTRL                UINT32_C(0x030)
#define TB376FC_DP_AUX_DATA                UINT32_C(0x034)
#define TB376FC_DP_AUX_TRANS_CTRL          UINT32_C(0x038)
#define TB376FC_DP_AUX_TIMEOUT_COUNT       UINT32_C(0x03c)
#define TB376FC_DP_AUX_LIMITS              UINT32_C(0x040)
#define TB376FC_DP_AUX_CTRL_ENABLE         (UINT32_C(1) << 0)
#define TB376FC_DP_AUX_CTRL_RESET          (UINT32_C(1) << 1)
#define TB376FC_DP_AUX_TRANS_CLEAR         UINT32_C(0x00000000) // dp_catalog_aux_clear_trans writes 0
#define TB376FC_DP_AUX_TRANS_I2C           (UINT32_C(1) << 8)   // dp_aux_cmd_fifo_tx: 0x100
#define TB376FC_DP_AUX_TRANS_GO            (UINT32_C(1) << 9)   // dp_aux_cmd_fifo_tx: 0x200
#define TB376FC_DP_AUX_TRANS_NO_SEND_STOP  (UINT32_C(1) << 10)  // dp_aux_cmd_fifo_tx: 0x400 (MOT=1)
#define TB376FC_DP_AUX_TRANS_NO_SEND_ADDR  (UINT32_C(1) << 11)  // dp_aux_cmd_fifo_tx: 0x800
#define TB376FC_DP_AUX_DATA_READ           (UINT32_C(1) << 0)
#define TB376FC_DP_AUX_DATA_INDEX_WRITE    (UINT32_C(1) << 31)
#define TB376FC_DP_AUX_CMD_NATIVE_WRITE    UINT8_C(0x8)
#define TB376FC_DP_AUX_CMD_NATIVE_READ     UINT8_C(0x9)
#define TB376FC_DP_AUX_CMD_I2C_WRITE       UINT8_C(0x0)
#define TB376FC_DP_AUX_CMD_I2C_READ        UINT8_C(0x1)
#define TB376FC_DP_AUX_CMD_I2C_MOT         UINT8_C(0x4)
// Qualcomm DP_INTR_STATUS (0x020) 3-bit stride: bit 3k=STATUS, 3k+1=ACK, 3k+2=MASK (dp_aux_isr)
#define TB376FC_DP_AUX_INTR_DONE           (UINT32_C(1) << 3)
#define TB376FC_DP_AUX_INTR_WRONG_ADDR     (UINT32_C(1) << 6)
#define TB376FC_DP_AUX_INTR_TIMEOUT        (UINT32_C(1) << 9)
#define TB376FC_DP_AUX_INTR_NACK_DEFER     (UINT32_C(1) << 12)
#define TB376FC_DP_AUX_INTR_WRONG_DATA_CNT (UINT32_C(1) << 15)
#define TB376FC_DP_AUX_INTR_I2C_NACK       (UINT32_C(1) << 18)
#define TB376FC_DP_AUX_INTR_I2C_DEFER      (UINT32_C(1) << 21)
#define TB376FC_DP_AUX_INTR_PHY_ERR        (UINT32_C(1) << 27)
#define TB376FC_DP_AUX_INTR_ALL_MASK       UINT32_C(0x08249248) // All 8 AUX status bits (3k)
#define TB376FC_DP_AUX_INTR_ACK_SHIFT      UINT32_C(1)          // Write (status << 1) to ack
#define TB376FC_DP_AUX_INTR_MASK_SHIFT     UINT32_C(2)          // Bit 3k+2 = interrupt enable

// dp_link (0x0af55000, verified against msm_drm.ko dp_catalog_ctrl_* / panel_* / audio_*)
#define TB376FC_DP_LINK_MAINLINK_CTRL      UINT32_C(0x000)
#define TB376FC_DP_LINK_STATE_CTRL         UINT32_C(0x004)
#define TB376FC_DP_LINK_CONFIG_CTRL        UINT32_C(0x008)
#define TB376FC_DP_LINK_SW_MVID            UINT32_C(0x010) // dp_catalog_panel_config_msa_v420
#define TB376FC_DP_LINK_DATA_BUS_TIMING    UINT32_C(0x014)
#define TB376FC_DP_LINK_SW_NVID            UINT32_C(0x018) // dp_catalog_panel_config_msa_v420 (0x8000)
#define TB376FC_DP_LINK_TOTAL_HOR_VER      UINT32_C(0x01c)
#define TB376FC_DP_LINK_START_HOR_VER      UINT32_C(0x020)
#define TB376FC_DP_LINK_HSYNC_VSYNC_POL    UINT32_C(0x024)
#define TB376FC_DP_LINK_ACTIVE_HOR_VER     UINT32_C(0x028)
#define TB376FC_DP_LINK_MISC1_MISC0        UINT32_C(0x02c)
#define TB376FC_DP_LINK_VALID_BOUNDARY     UINT32_C(0x030) // dp_catalog_panel_update_transfer_unit: valid | (delay<<16)
#define TB376FC_DP_LINK_VALID_BOUNDARY_2   UINT32_C(0x034) // dp_catalog_panel_update_transfer_unit: mod_en|lower|cnts
#define TB376FC_DP_LINK_LANE_MAP           UINT32_C(0x038) // dp_catalog_ctrl_lane_mapping (0xe4)
#define TB376FC_DP_LINK_MAINLINK_READY     UINT32_C(0x040) // dp_catalog_ctrl_mainlink_ready
#define TB376FC_DP_LINK_MAINLINK_LEVELS    UINT32_C(0x044) // dp_catalog_ctrl_mainlink_levels (4L=5,2L=8,1L=14)
#define TB376FC_DP_LINK_TU_CFG             UINT32_C(0x04c) // dp_catalog_panel_update_transfer_unit: tu_size_minus1
#define TB376FC_DP_LINK_COMPRESSION_MODE   UINT32_C(0x180) // dp_catalog_panel_dsc_cfg@0x17adc: 0 when uncompressed!
#define TB376FC_DP_LINK_MAINLINK_EN_BIT    (UINT32_C(1) << 0)
#define TB376FC_DP_LINK_MAINLINK_RST_BIT   (UINT32_C(1) << 1)
#define TB376FC_DP_LINK_MAINLINK_MST_MASK  UINT32_C(0x04000100) // dp_catalog_ctrl_mst_config(0)
#define TB376FC_DP_LINK_MAINLINK_FEC_MASK  UINT32_C(0x01801000) // dp_catalog_ctrl_fec_config(0)
#define TB376FC_DP_LINK_MAINLINK_FB_SEL    (UINT32_C(1) << 25) // dp_catalog_ctrl_config_ctrl (0x02000000)
#define TB376FC_DP_LINK_STATE_TP1          UINT32_C(0x01)
#define TB376FC_DP_LINK_STATE_TP2          UINT32_C(0x02)
#define TB376FC_DP_LINK_STATE_TP3          UINT32_C(0x04)
#define TB376FC_DP_LINK_STATE_TP4          UINT32_C(0x08)
#define TB376FC_DP_LINK_STATE_SEND_VIDEO   UINT32_C(0x80)  // BIT(7): dp_ctrl_stream_on@0x29ea0
#define TB376FC_DP_LINK_STATE_PUSH_IDLE    UINT32_C(0x100) // BIT(8): dp_ctrl_stream_pre_off@0x2a4b0
#define TB376FC_DP_LINK_READY_VIDEO_BIT    (UINT32_C(1) << 0) // DP_MAINLINK_READY (+0x40) BIT(0)
#define TB376FC_DP_LINK_READY_TP1_BIT      (UINT32_C(1) << 3) // dp_catalog_ctrl_set_pattern: BIT(0+3)
#define TB376FC_DP_LINK_READY_TP2_BIT      (UINT32_C(1) << 4) // dp_catalog_ctrl_set_pattern: BIT(1+3)
#define TB376FC_DP_LINK_READY_TP3_BIT      (UINT32_C(1) << 5) // dp_catalog_ctrl_set_pattern: BIT(2+3)
#define TB376FC_DP_LINK_READY_TP4_BIT      (UINT32_C(1) << 6) // dp_catalog_ctrl_set_pattern: BIT(3+3)

// DisplayPort 1.4 Audio & SDP Registers inside dp_link (0x0af55000, verified msm_drm.ko dp_catalog_audio_*)
#define TB376FC_DP_LINK_AUDIO_CFG          UINT32_C(0x200)
#define TB376FC_DP_LINK_AUDIO_STATUS       UINT32_C(0x204)
#define TB376FC_DP_LINK_AUDIO_PKT_CTRL     UINT32_C(0x208)
#define TB376FC_DP_LINK_AUDIO_PKT_CTRL2    UINT32_C(0x20c)
#define TB376FC_DP_LINK_AUDIO_ACR_CTRL     UINT32_C(0x210)
#define TB376FC_DP_LINK_AUDIO_TIMING_GEN   UINT32_C(0x214)
#define TB376FC_DP_LINK_AUDIO_TIMING_RGEN  UINT32_C(0x218)
#define TB376FC_DP_LINK_SDP_CFG            UINT32_C(0x228) // dp_catalog_audio_config_sdp (|= 0x00100066)
#define TB376FC_DP_LINK_SDP_CFG2           UINT32_C(0x22c) // dp_catalog_audio_config_sdp (&= ~0x3)
#define TB376FC_DP_LINK_AUDIO_TS_0         UINT32_C(0x230) // dp_catalog_audio_set_header (TS H1)
#define TB376FC_DP_LINK_AUDIO_TS_1         UINT32_C(0x234) // dp_catalog_audio_set_header (TS H2/H3)
#define TB376FC_DP_LINK_AUDIO_STREAM_0     UINT32_C(0x240) // dp_catalog_audio_set_header (STREAM H1)
#define TB376FC_DP_LINK_AUDIO_STREAM_1     UINT32_C(0x244) // dp_catalog_audio_set_header (STREAM H2/H3)
#define TB376FC_DP_LINK_AUDIO_COPY_0       UINT32_C(0x278) // msm_drm.ko sdp_map[3] COPYMANAGEMENT H1 (HB1=0x05, PB1=0xd8)
#define TB376FC_DP_LINK_AUDIO_COPY_1       UINT32_C(0x27c) // msm_drm.ko sdp_map[3] COPYMANAGEMENT H2/H3 (0x00004b0f)
#define TB376FC_DP_LINK_AUDIO_SAFE_EXIT    UINT32_C(0x284) // Legacy alias (DO NOT WRITE: inside COPYMANAGEMENT payload; use MAINLINK_LEVELS +0x044!)
#define TB376FC_DP_LINK_AUDIO_ISRC_0       UINT32_C(0x290) // msm_drm.ko sdp_map[4] ISRC H1 (HB1=0x06, PB1=0x71)
#define TB376FC_DP_LINK_AUDIO_ISRC_1       UINT32_C(0x294) // msm_drm.ko sdp_map[4] ISRC H2/H3 (0x00004b0f)
#define TB376FC_DP_LINK_AUDIO_INFOFRAME_0  UINT32_C(0x2a8) // dp_catalog_audio_set_header (INFOFRAME H1)
#define TB376FC_DP_LINK_AUDIO_INFOFRAME_1  UINT32_C(0x2ac) // dp_catalog_audio_set_header (INFOFRAME H2/H3)
#define TB376FC_DP_LINK_AUDIO_INFOFRAME_2  UINT32_C(0x2b0)

// Verified msm_drm.ko dp_catalog_audio_config_sdp@0x150e4: BIT(1)|BIT(2)|BIT(5)|BIT(6)|BIT(20) = 0x00100066
#define TB376FC_DP_SDP_AUDIO_TS_EN         (UINT32_C(1) << 1)
#define TB376FC_DP_SDP_AUDIO_STREAM_EN     (UINT32_C(1) << 2)
#define TB376FC_DP_SDP_AUDIO_INFOFRAME_EN  (UINT32_C(1) << 5)
#define TB376FC_DP_SDP_AUDIO_COPY_EN       (UINT32_C(1) << 6)
#define TB376FC_DP_SDP_AUDIO_MAINLINK_EN   (UINT32_C(1) << 20)
#define TB376FC_DP_SDP_CFG_AUDIO_MASK      UINT32_C(0x00100066)
#define TB376FC_DP_AUDIO_ACR_CTRL_BASE     UINT32_C(0x80004100) // dp_catalog_audio_config_acr@0x14f94
#define TB376FC_DP_AUDIO_CFG_ENABLE        (UINT32_C(1) << 0)
#define TB376FC_DP_AUDIO_CFG_HBR_EN        (UINT32_C(1) << 1)
#define TB376FC_DP_AUDIO_NAUD_DEFAULT      UINT32_C(32768)

// dp_p0 (0x0af56000) Stream-0 & TPG (verified 1:1 against msm_drm.ko dp_panel_tpg_config@0x1f438 + dp_catalog_panel_tpg_cfg@0x165e4)
#define TB376FC_DP_P0_TIMING_ENGINE_EN     UINT32_C(0x000)
#define TB376FC_DP_P0_STREAM_CTRL          UINT32_C(0x010)
#define TB376FC_DP_P0_INTF_CONFIG          UINT32_C(0x014) // dp_catalog_panel_timing_cfg@0x1551c: BIT(4)=DATABUS_WIDEN
#define TB376FC_DP_P0_INTF_DATABUS_WIDEN   (UINT32_C(1) << 4)
#define TB376FC_DP_P0_TPG_HSYNC_CTL        UINT32_C(0x018)
#define TB376FC_DP_P0_TPG_VSYNC_PERIOD     UINT32_C(0x01c)
#define TB376FC_DP_P0_TPG_VSYNC_PERIOD_2   UINT32_C(0x020)
#define TB376FC_DP_P0_TPG_VSYNC_PULSE      UINT32_C(0x024)
#define TB376FC_DP_P0_TPG_VSYNC_PULSE_2    UINT32_C(0x028)
#define TB376FC_DP_P0_TPG_DISPLAY_V_START  UINT32_C(0x02c) // V_START_F0 (dp_catalog_panel_tpg_cfg@0x167a8)
#define TB376FC_DP_P0_TPG_DISPLAY_V_START2 UINT32_C(0x030) // V_START_F1 (0)
#define TB376FC_DP_P0_TPG_DISPLAY_V_END    UINT32_C(0x034) // V_END_F0   (dp_catalog_panel_tpg_cfg@0x167d8)
#define TB376FC_DP_P0_TPG_DISPLAY_V_END2   UINT32_C(0x038) // V_END_F1   (0)
#define TB376FC_DP_P0_TPG_ACTIVE_V_START   UINT32_C(0x03c) // 0
#define TB376FC_DP_P0_TPG_ACTIVE_V_START2  UINT32_C(0x040) // 0
#define TB376FC_DP_P0_TPG_ACTIVE_V_END     UINT32_C(0x044) // 0
#define TB376FC_DP_P0_TPG_ACTIVE_V_END2    UINT32_C(0x048) // 0
#define TB376FC_DP_P0_TPG_DISPLAY_HCTL     UINT32_C(0x04c) // DISPLAY_HCTL (dp_catalog_panel_tpg_cfg@0x16748)
#define TB376FC_DP_P0_TPG_ACTIVE_HCTL      UINT32_C(0x050) // 0
#define TB376FC_DP_P0_TPG_RGB_MAPPING      UINT32_C(0x058)
#define TB376FC_DP_P0_TPG_MAIN_CTRL        UINT32_C(0x060)
#define TB376FC_DP_P0_TPG_VIDEO_CFG        UINT32_C(0x064)
#define TB376FC_DP_P0_DSC_DTO_CTRL         UINT32_C(0x07c) // dp_catalog_panel_config_dto@0x179c8: BIT(1) clr on on, 0x2 on off
#define TB376FC_DP_P0_DSC_DTO_ACK_BIT      (UINT32_C(1) << 1)
#define TB376FC_DP_P0_DSC_ENC_CFG          UINT32_C(0x084) // dp_catalog_panel_dsc_cfg@0x17adc: 0 when uncompressed
#define TB376FC_DP_P0_DSC_DTO              UINT32_C(0x088)

// QMP Combo COM (0x088e8000), DP PHY (0x088eaa00), DP PLL (0x088ea000), TX0/1 (verified msm_drm.ko)
#define TB376FC_DP_COM_PHY_MODE_CTRL       UINT32_C(0x000)
#define TB376FC_DP_COM_SW_RESET            UINT32_C(0x004)
#define TB376FC_DP_COM_POWER_DOWN_CTRL     UINT32_C(0x008)
#define TB376FC_DP_COM_SWI_CTRL            UINT32_C(0x00c)
#define TB376FC_DP_COM_TYPEC_CTRL          UINT32_C(0x010)
#define TB376FC_DP_COM_RESET_OVRD_CTRL     UINT32_C(0x01c)

#define TB376FC_DP_PHY_CFG                 UINT32_C(0x010) // dp_pll_prepare: 0x01->0x05->0x01->0x09->0x19
#define TB376FC_DP_PHY_CFG_1               UINT32_C(0x014) // 0x0f
#define TB376FC_DP_PHY_PD_CTL              UINT32_C(0x018) // AUX=0x67; 4L=0x7d, 2L-CC2=0x6d, 2L-CC1=0x75; off=0x02
#define TB376FC_DP_PHY_MODE                UINT32_C(0x01c) // CC2=0x4c, CC1=0x5c (dp_config_vco_rate_4nm)
#define TB376FC_DP_PHY_AUX_CFG0            UINT32_C(0x020)
#define TB376FC_DP_PHY_AUX_INTR_MASK       UINT32_C(0x054)
#define TB376FC_DP_PHY_AUX_INTR_CLEAR      UINT32_C(0x058) // dp_catalog_aux_clear_hw_int_v420 (0x1f->0x9f->0x00)
#define TB376FC_DP_PHY_VCO_DIV             UINT32_C(0x070) // bits [1:0]: RBR/HBR=1(/2), HBR2=2(/4), HBR3=0(/6)
#define TB376FC_DP_PHY_TX0_TX1_LANE_CTL    UINT32_C(0x078) // 0x05
#define TB376FC_DP_PHY_TX2_TX3_LANE_CTL    UINT32_C(0x09c) // 0x05
#define TB376FC_DP_PHY_SPARE0              UINT32_C(0x0c8) // (orient<<4) | lanes (dp_catalog_ctrl_phy_lane_cfg_v420)
#define TB376FC_DP_PHY_AUX_INTR_STATUS     UINT32_C(0x0e0) // v6.0 PHY (dp_catalog_aux_clear_hw_int_v420@0x19350)
#define TB376FC_DP_PHY_STATUS              UINT32_C(0x0e4) // bit 0=TSYNC_DONE, bit 1=PHY_READY
#define TB376FC_DP_PHY_READY_MASK          UINT32_C(0x03)  // TSYNC_DONE | PHY_READY

// 4nm-v1.1 QSERDES_COM DP PLL (0x088ea000, verified 1:1 against dp_config_vco_rate_4nm + dp_pll_prepare@4c7b8)
#define TB376FC_DP_PLL_HSCLK_SEL           UINT32_C(0x03c)
#define TB376FC_DP_PLL_BIN_VCOCAL_CMP1     UINT32_C(0x058)
#define TB376FC_DP_PLL_BIN_VCOCAL_CMP2     UINT32_C(0x05c)
#define TB376FC_DP_PLL_SSC_STEP_SIZE1      UINT32_C(0x060)
#define TB376FC_DP_PLL_SSC_STEP_SIZE2      UINT32_C(0x064)
#define TB376FC_DP_PLL_CP_CTRL             UINT32_C(0x070)
#define TB376FC_DP_PLL_PLL_RCTRL           UINT32_C(0x074)
#define TB376FC_DP_PLL_PLL_CCTRL           UINT32_C(0x078)
#define TB376FC_DP_PLL_CORECLK_DIV_MODE0   UINT32_C(0x07c)
#define TB376FC_DP_PLL_LOCK_CMP1           UINT32_C(0x080)
#define TB376FC_DP_PLL_LOCK_CMP2           UINT32_C(0x084)
#define TB376FC_DP_PLL_DEC_START           UINT32_C(0x088)
#define TB376FC_DP_PLL_DIV_FRAC_START1     UINT32_C(0x090)
#define TB376FC_DP_PLL_DIV_FRAC_START2     UINT32_C(0x094)
#define TB376FC_DP_PLL_DIV_FRAC_START3     UINT32_C(0x098)
#define TB376FC_DP_PLL_INTEGLOOP_GAIN0     UINT32_C(0x0a0)
#define TB376FC_DP_PLL_INTEGLOOP_GAIN1     UINT32_C(0x0a4)
#define TB376FC_DP_PLL_BG_TIMER            UINT32_C(0x0bc)
#define TB376FC_DP_PLL_SSC_EN_CENTER       UINT32_C(0x0c0)
#define TB376FC_DP_PLL_SSC_ADJ_PER1        UINT32_C(0x0c4)
#define TB376FC_DP_PLL_SSC_PER1            UINT32_C(0x0cc)
#define TB376FC_DP_PLL_SSC_PER2            UINT32_C(0x0d0)
#define TB376FC_DP_PLL_BIAS_EN_CLKBUFLR    UINT32_C(0x0dc)
#define TB376FC_DP_PLL_CLK_ENABLE1         UINT32_C(0x0e0)
#define TB376FC_DP_PLL_SYS_CLK_CTRL        UINT32_C(0x0e4)
#define TB376FC_DP_PLL_SYSCLK_BUF_ENABLE   UINT32_C(0x0e8)
#define TB376FC_DP_PLL_PLL_IVCO            UINT32_C(0x0f4)
#define TB376FC_DP_PLL_SYSCLK_EN_SEL       UINT32_C(0x110)
#define TB376FC_DP_PLL_RESETSM_CNTRL       UINT32_C(0x118)
#define TB376FC_DP_PLL_LOCK_CMP_EN         UINT32_C(0x120)
#define TB376FC_DP_PLL_VCO_TUNE_CTRL       UINT32_C(0x13c)
#define TB376FC_DP_PLL_VCO_TUNE_MAP        UINT32_C(0x140)
#define TB376FC_DP_PLL_CLK_SELECT          UINT32_C(0x164)
#define TB376FC_DP_PLL_CORE_CLK_EN         UINT32_C(0x170)
#define TB376FC_DP_PLL_CMN_CONFIG          UINT32_C(0x174)
#define TB376FC_DP_PLL_SVS_MODE_CLK_SEL    UINT32_C(0x17c)
#define TB376FC_DP_PLL_C_READY_STATUS      UINT32_C(0x1d0)
#define TB376FC_DP_PLL_C_READY_MASK        UINT32_C(0x03)  // C_READY | C_READY_HIGH
#define TB376FC_DP_PLL_CMN_STATUS          UINT32_C(0x1f8)
#define TB376FC_DP_PLL_CMN_LOCK_BIT        UINT32_C(0x01)  // PLL locked

// 4nm-v1.1 QSERDES_TX0/TX1 (0x088ea200 / 0x088ea600, verified dp_config_vco_rate_4nm + update_vx_px_v420)
#define TB376FC_DP_TX_CLKBUF_ENABLE        UINT32_C(0x008) // 0x0f
#define TB376FC_DP_TX_EMP_POST1_LVL        UINT32_C(0x00c) // init 0x20, then px | 0x20!
#define TB376FC_DP_TX_DRV_LVL              UINT32_C(0x014) // init 0x2a, then vx | 0x20!
#define TB376FC_DP_TX_RESET_TSYNC_EN       UINT32_C(0x01c) // 0x03
#define TB376FC_DP_TX_PRE_STALL_LDO_BOOST  UINT32_C(0x020) // 0x30
#define TB376FC_DP_TX_BAND                 UINT32_C(0x024) // 0x04
#define TB376FC_DP_TX_INTERFACE_SELECT     UINT32_C(0x02c) // 0x3b
#define TB376FC_DP_TX_RES_CODE_LANE_TX     UINT32_C(0x03c) // table_B[20]
#define TB376FC_DP_TX_RES_CODE_LANE_RX     UINT32_C(0x040) // table_B[21]
#define TB376FC_DP_TX_TRANSCEIVER_BIAS_EN  UINT32_C(0x054) // dp_catalog_ctrl_late_phy_init
#define TB376FC_DP_TX_HIGHZ_DRVR_EN        UINT32_C(0x058) // dp_catalog_ctrl_late_phy_init
#define TB376FC_DP_TX_LANE_MODE_1          UINT32_C(0x05c) // dp_catalog_ctrl_late_phy_init (0x0a)
#define TB376FC_DP_TX_PARRATE_REC_DETECT   UINT32_C(0x060) // 0x00
#define TB376FC_DP_TX_TRAN_DRVR_EMP_EN     UINT32_C(0x0c0) // 0x0f
#define TB376FC_DP_TX_INTERFACE_MODE       UINT32_C(0x0c4) // 0x00
#define TB376FC_DP_TX_VMODE_CTRL1          UINT32_C(0x0c8) // 0x40
#define TB376FC_DP_TX_VX_PX_ENABLE_BIT     UINT8_C(0x20)

// DPU 11/12 (SM8735P HW_REV 0xC0030000) CTL_1 (0x0ae17000) Active-CTL v1 Contract (verified msm_drm.ko sde_hw_ctl_*)
#define TB376FC_DP_CTL_LAYER_2             UINT32_C(0x008) // DPU <= 10 fallback; DPU 11/12 uses LM +0x14/+0x44 & CTL +0x130
#define TB376FC_DP_CTL_LAYER_3             UINT32_C(0x00c)
#define TB376FC_DP_CTL_TOP                 UINT32_C(0x014)
#define TB376FC_DP_CTL_TOP_ACTIVE_VID      UINT32_C(0xf0000000) // sde_hw_ctl_intf_cfg_v1 video-mode active CTL
#define TB376FC_DP_CTL_FLUSH               UINT32_C(0x018)
#define TB376FC_DP_CTL_START               UINT32_C(0x01c)
#define TB376FC_DP_CTL_LAYER_2_EXT         UINT32_C(0x048)
#define TB376FC_DP_CTL_LAYER_3_EXT         UINT32_C(0x04c)
#define TB376FC_DP_CTL_LAYER_2_EXT2        UINT32_C(0x078)
#define TB376FC_DP_CTL_LAYER_3_EXT2        UINT32_C(0x07c)
#define TB376FC_DP_CTL_LAYER_2_EXT3        UINT32_C(0x0a8)
#define TB376FC_DP_CTL_LAYER_3_EXT3        UINT32_C(0x0ac)
#define TB376FC_DP_CTL_LAYER_2_EXT4        UINT32_C(0x0c0)
#define TB376FC_DP_CTL_LAYER_3_EXT4        UINT32_C(0x0c4)
#define TB376FC_DP_CTL_MERGE_3D_ACTIVE     UINT32_C(0x0e4)
#define TB376FC_DP_CTL_DSC_ACTIVE          UINT32_C(0x0e8) // sde_hw_ctl_update_intf_cfg (.rodata+0x17b89)
#define TB376FC_DP_CTL_WB_ACTIVE           UINT32_C(0x0ec) // sde_hw_ctl_intf_cfg_v1 (.rodata+0x24046)
#define TB376FC_DP_CTL_CWB_ACTIVE          UINT32_C(0x0f0) // sde_hw_ctl_intf_cfg_v1 (.rodata+0x8998)
#define TB376FC_DP_CTL_INTF_ACTIVE         UINT32_C(0x0f4)
#define TB376FC_DP_CTL_CDM_ACTIVE          UINT32_C(0x0f8) // sde_hw_ctl_intf_cfg_v1 (.rodata+0x4d147)
#define TB376FC_DP_CTL_FETCH_PIPE_ACTIVE   UINT32_C(0x0fc) // DMA0=BIT(0), DMA1=BIT(1) (VIG0/1 are BIT(16..17)!)
#define TB376FC_DP_CTL_MERGE_3D_FLUSH      UINT32_C(0x100)
#define TB376FC_DP_CTL_INTF_FLUSH          UINT32_C(0x110)
#define TB376FC_DP_CTL_PIPE_ACTIVE         UINT32_C(0x12c) // DPU 11/12 sde_hw_ctl_set_active_pipes (.rodata+0x6db44)
#define TB376FC_DP_CTL_LAYER_ACTIVE        UINT32_C(0x130) // DPU 11/12 sde_hw_ctl_set_active_lms (.rodata+0x6db80: LM2=BIT(2), LM3=BIT(3))
#define TB376FC_DP_CTL_INTF_MASTER         UINT32_C(0x134) // sde_hw_ctl_intf_cfg_v1

#define TB376FC_DP_CTL_LAYER_BORDER_OUT    (UINT32_C(1) << 24)  // DPU <= 10 BORDER_OUT bit
#define TB376FC_DP_CTL_LAYER2_DMA0_STAGE0  UINT32_C(0x01080000) // BORDER_OUT | DMA0@STAGE_0 (2 << 18)
#define TB376FC_DP_CTL_LAYER3_DMA1_STAGE0  UINT32_C(0x01400000) // BORDER_OUT | DMA1@STAGE_0 (2 << 21)
#define TB376FC_DP_CTL_FETCH_DMA0_BIT      (UINT32_C(1) << 0)   // .rodata+0x6db44 DMA0=bit 0 (NEVER VIG0 bit 16!)
#define TB376FC_DP_CTL_FETCH_DMA1_BIT      (UINT32_C(1) << 1)   // .rodata+0x6db44 DMA1=bit 1 (NEVER VIG1 bit 17!)
#define TB376FC_DP_CTL_LM2_ACTIVE_BIT      (UINT32_C(1) << 2)   // .rodata+0x6db80 LM_2=bit 2 (NEVER LM_0/1 bits 0..1!)
#define TB376FC_DP_CTL_LM3_ACTIVE_BIT      (UINT32_C(1) << 3)   // .rodata+0x6db80 LM_3=bit 3
#define TB376FC_DP_CTL_FLUSH_SINGLE_LM     UINT32_C(0x80020900) // DMA0(11)|LM2(8)|CTL(17)|INTF(31)
#define TB376FC_DP_CTL_FLUSH_DUAL_LM       UINT32_C(0x80821b00) // +DMA1(12)|LM3(9)|MERGE3D(23)
#define TB376FC_DP_CTL_INTF0_BIT           UINT32_C(0x00000001)
#define TB376FC_DP_CTL_MERGE3D1_BIT        UINT32_C(0x00000002)
#define TB376FC_DP_DPU_LM_MAX_WIDTH        UINT32_C(2560)       // 0xa00
#define TB376FC_DP_DPU_SINGLE_LM_MAX_PCLK_KHZ UINT32_C(450000)  // 75% of 600 MHz NOM_L1 MDP_CLK; >450 MHz uses dual-LM
#define TB376FC_DP_SSC_MARGIN_NUM          UINT64_C(995)        // VESA DP 1.4 -0.5% worst-case SSC downspread margin
#define TB376FC_DP_SSC_MARGIN_DEN          UINT64_C(1000)
#define TB376FC_DP_MAX_HZ_LEGACY_DEFAULT   UINT32_C(0)          // Default: preserve 60 Hz preferred behavior bit-identically
#define TB376FC_DP_MAX_HZ_MIN              UINT32_C(60)
#define TB376FC_DP_MAX_HZ_MAX              UINT32_C(240)

// DPU11 DMA SSPP / LM / MERGE_3D / INTF_0 Register Offsets (verified msm_drm.ko + running.dts)
#define TB376FC_DP_SSPP_SRC_SIZE           UINT32_C(0x000)
#define TB376FC_DP_SSPP_SRC_IMG_SIZE       UINT32_C(0x004)
#define TB376FC_DP_SSPP_SRC_XY             UINT32_C(0x008)
#define TB376FC_DP_SSPP_OUT_SIZE           UINT32_C(0x00c)
#define TB376FC_DP_SSPP_OUT_XY             UINT32_C(0x010)
#define TB376FC_DP_SSPP_SRC0_ADDR          UINT32_C(0x014)
#define TB376FC_DP_SSPP_SRC_YSTRIDE0       UINT32_C(0x024)
#define TB376FC_DP_SSPP_SRC_FORMAT         UINT32_C(0x030)
#define TB376FC_DP_SSPP_SRC_UNPACK_PAT     UINT32_C(0x034)
#define TB376FC_DP_SSPP_SRC_OP_MODE        UINT32_C(0x038)
#define TB376FC_DP_SSPP_SRC_CONSTANT_COLOR UINT32_C(0x03c)
// DPU 9.2/11 SSPP QoS LUTs + CDP (verified Tb376fcDisplayCore.h + msm_drm.ko sde_hw_sspp_setup_qos_*/cdp)
#define TB376FC_DP_SSPP_DANGER_LUT         UINT32_C(0x060)
#define TB376FC_DP_SSPP_SAFE_LUT           UINT32_C(0x064)
#define TB376FC_DP_SSPP_QOS_CTRL           UINT32_C(0x06c)
#define TB376FC_DP_SSPP_CREQ_LUT_0         UINT32_C(0x074)
#define TB376FC_DP_SSPP_CREQ_LUT_1         UINT32_C(0x078)
#define TB376FC_DP_SSPP_CDP_CNTL_REC0      UINT32_C(0x134)
#define TB376FC_DP_SSPP_CDP_CNTL_REC1      UINT32_C(0x13c)
#define TB376FC_DP_SSPP_DANGER_LUT_VAL     UINT32_C(0x0000ffff)
#define TB376FC_DP_SSPP_SAFE_LUT_VAL       UINT32_C(0x0000fff0)
#define TB376FC_DP_SSPP_QOS_CTRL_VAL       UINT32_C(0x00000001)
#define TB376FC_DP_SSPP_CREQ_LUT_0_VAL     UINT32_C(0x44556666)
#define TB376FC_DP_SSPP_CREQ_LUT_1_VAL     UINT32_C(0x00112233)
#define TB376FC_DP_SSPP_CDP_CNTL_VAL       UINT32_C(0x0000000f)

#define TB376FC_DP_LM_OP_MODE              UINT32_C(0x000)
#define TB376FC_DP_LM_OP_MODE_RIGHT_MIXER  UINT32_C(0x80000000) // sde_hw_lm_setup_out@0x106c18 BIT(31)
#define TB376FC_DP_LM_OUT_SIZE             UINT32_C(0x004)
#define TB376FC_DP_LM_BORDER_COLOR_0       UINT32_C(0x008)
#define TB376FC_DP_LM_BORDER_COLOR_1       UINT32_C(0x010)
#define TB376FC_DP_LM_BG_SRC_SEL_V1        UINT32_C(0x014) // DPU 11/12 LM_BG_SRC_SEL_V1 (sde_hw_lm_setup_blendstage@0x106f70)
#define TB376FC_DP_LM_BORDER_COLOR_0_10B   UINT32_C(0x01c) // DPU 11/12 sde_hw_lm_setup_border_color_10_bits@0x1074bc
#define TB376FC_DP_LM_BORDER_COLOR_1_10B   UINT32_C(0x020) // DPU 11/12 sde_hw_lm_setup_border_color_10_bits@0x1074bc
#define TB376FC_DP_LM_BLEND0_OP            UINT32_C(0x040) // running.dts qcom,sde-mixer-blend-op-off[0]=0x40!
#define TB376FC_DP_LM_BLEND0_FG_SRC_SEL_V1 UINT32_C(0x044) // DPU 11/12 LM_BLEND0_FG_SRC_SEL_V1 (+0x40 + 0x4)
#define TB376FC_DP_LM_BLEND0_CONST_ALPHA   UINT32_C(0x048) // sde_hw_lm_setup_blend_config_combined_alpha_10_bits@0x106c8c
#define TB376FC_DP_LM_BLEND_STAGE_STRIDE   UINT32_C(0x030) // running.dts qcom,sde-mixer-blend-op-off stride=0x30 (11 stages)
#define TB376FC_DP_LM_BLEND_STAGE_COUNT    UINT32_C(11)
#define TB376FC_DP_LM_SRC_SEL_NONE         UINT32_C(0x0000c0c0) // NO_PIPE in both pipe-order slots
#define TB376FC_DP_LM_SRC_SEL_DMA0_REC0    UINT32_C(0x0000c000) // DMA_0(9)->0x00 in order 0, NO_PIPE(0xc0) in order 1
#define TB376FC_DP_LM_SRC_SEL_DMA1_REC0    UINT32_C(0x0000c001) // DMA_1(10)->0x01 in order 0, NO_PIPE(0xc0) in order 1
#define TB376FC_DP_LM_CONST_ALPHA_OPAQUE   UINT32_C(0x03ff0000) // 10-bit fg_alpha=0x3ff, bg_alpha=0

#define TB376FC_DP_MERGE3D_MODE            UINT32_C(0x004)
#define TB376FC_DP_MERGE3D_MODE_H_ROW      UINT32_C(0x00000003) // _sde_hw_merge_3d_setup_blend_mode: ENABLE(1)|H_ROW_INTLEAVE(2)

#define TB376FC_DP_INTF_TIMING_EN          UINT32_C(0x000)
#define TB376FC_DP_INTF_CONFIG             UINT32_C(0x004)
#define TB376FC_DP_INTF_HSYNC_CTL          UINT32_C(0x008)
#define TB376FC_DP_INTF_VSYNC_PERIOD_F0    UINT32_C(0x00c)
#define TB376FC_DP_INTF_VSYNC_PULSE_F0     UINT32_C(0x014)
#define TB376FC_DP_INTF_DISPLAY_V_START_F0 UINT32_C(0x01c)
#define TB376FC_DP_INTF_DISPLAY_V_END_F0   UINT32_C(0x024)
#define TB376FC_DP_INTF_ACTIVE_V_START_F0  UINT32_C(0x02c)
#define TB376FC_DP_INTF_ACTIVE_V_END_F0    UINT32_C(0x034) // sde_hw_intf_setup_timing_engine@0x104ad0
#define TB376FC_DP_INTF_DISPLAY_HCTL       UINT32_C(0x03c)
#define TB376FC_DP_INTF_ACTIVE_HCTL        UINT32_C(0x040) // sde_hw_intf_setup_timing_engine@0x104aa0
#define TB376FC_DP_INTF_BORDER_COLOR       UINT32_C(0x044)
#define TB376FC_DP_INTF_UNDERFLOW_COLOR    UINT32_C(0x048)
#define TB376FC_DP_INTF_HSYNC_SKEW         UINT32_C(0x04c)
#define TB376FC_DP_INTF_POLARITY_CTL       UINT32_C(0x050)
#define TB376FC_DP_INTF_CONFIG2            UINT32_C(0x060)
#define TB376FC_DP_INTF_DISPLAY_DATA_HCTL  UINT32_C(0x064) // sde_hw_intf_setup_timing_engine@0x104b90
#define TB376FC_DP_INTF_ACTIVE_DATA_HCTL   UINT32_C(0x068) // sde_hw_intf_setup_timing_engine@0x104ba8
#define TB376FC_DP_INTF_CONFIG2_DATA_HCTL  UINT32_C(0x00000010) // BIT(4) DATA_HCTL_EN (uncompressed RGB888, DSC BIT(23)=0!)
#define TB376FC_DP_INTF_CONFIG2_WIDEBUS    UINT32_C(0x00000011) // BIT(4) DATA_HCTL_EN | BIT(0) DATABUS_WIDEN (sde_hw_intf@0x104818)
#define TB376FC_DP_INTF_CONFIG_ACTIVE_EN   UINT32_C(0x60000000) // sde_hw_intf_setup_timing_engine@0x1049a0
#define TB376FC_DP_INTF_FRAME_LINE_EN      UINT32_C(0x080)
#define TB376FC_DP_INTF_PANEL_FORMAT       UINT32_C(0x090)
#define TB376FC_DP_INTF_FRAME_LINE_CNT_EN  UINT32_C(0x0a8)
#define TB376FC_DP_INTF_FRAME_COUNT        UINT32_C(0x0ac)
#define TB376FC_DP_INTF_LINE_COUNT         UINT32_C(0x0b0)
#define TB376FC_DP_INTF_UNDERFLOW_CNT      UINT32_C(0x0b4)
#define TB376FC_DP_INTF_MUX                UINT32_C(0x25c) // sde_hw_intf_bind_pingpong_blk: PP_2=2, unbind=0xf000f
#define TB376FC_DP_INTF_MUX_PP2            UINT32_C(0x000f0002)
#define TB376FC_DP_INTF_MUX_UNBIND         UINT32_C(0x000f000f)

// DPCD Standard Addresses & Link Rates
#define TB376FC_DPCD_REV                   UINT32_C(0x0000)
#define TB376FC_DPCD_MAX_LINK_RATE         UINT32_C(0x0001)
#define TB376FC_DPCD_MAX_LANE_COUNT        UINT32_C(0x0002)
#define TB376FC_DPCD_MAX_DOWNSPREAD        UINT32_C(0x0003) // bit 0=SSC, bit 7=TPS4_SUPPORTED
#define TB376FC_DPCD_TRAINING_AUX_RD_INT   UINT32_C(0x000e) // bits [6:0]: 0=400us..4=16ms; bit 7=EXT_RECEIVER_CAP_PRESENT
#define TB376FC_DPCD_LINK_BW_SET           UINT32_C(0x0100)
#define TB376FC_DPCD_LANE_COUNT_SET        UINT32_C(0x0101)
#define TB376FC_DPCD_TRAINING_PATTERN_SET  UINT32_C(0x0102)
#define TB376FC_DPCD_TRAINING_LANE0_SET    UINT32_C(0x0103)
#define TB376FC_DPCD_DOWNSPREAD_CTRL       UINT32_C(0x0107) // bit 4 (0x10)=SPREAD_AMP 0.5%
#define TB376FC_DPCD_MAIN_LINK_CODING_SET  UINT32_C(0x0108) // bit 0 (0x01)=SET_ANSI_8B10B
#define TB376FC_DPCD_SINK_COUNT            UINT32_C(0x0200)
#define TB376FC_DPCD_LANE0_1_STATUS        UINT32_C(0x0202)
#define TB376FC_DPCD_LANE2_3_STATUS        UINT32_C(0x0203)
#define TB376FC_DPCD_LANE_ALIGN_STATUS     UINT32_C(0x0204)
#define TB376FC_DPCD_SINK_STATUS           UINT32_C(0x0205)
#define TB376FC_DPCD_ADJUST_REQ_LANE0_1    UINT32_C(0x0206)
#define TB376FC_DPCD_ADJUST_REQ_LANE2_3    UINT32_C(0x0207)
#define TB376FC_DPCD_SET_POWER             UINT32_C(0x0600)
#define TB376FC_DPCD_EXT_CAP_REV           UINT32_C(0x2200) // Extended Receiver Capability Field (when 0x000e[7]==1)

#define TB376FC_DP_RATE_RBR_CODE           UINT8_C(0x06)  // 1.62 Gbps (162000 kHz)
#define TB376FC_DP_RATE_HBR_CODE           UINT8_C(0x0a)  // 2.70 Gbps (270000 kHz)
#define TB376FC_DP_RATE_HBR2_CODE          UINT8_C(0x14)  // 5.40 Gbps (540000 kHz)
#define TB376FC_DP_RATE_HBR3_CODE          UINT8_C(0x1e)  // 8.10 Gbps (810000 kHz)

#define TB376FC_DP_RATE_RBR_KHZ            UINT32_C(162000)
#define TB376FC_DP_RATE_HBR_KHZ            UINT32_C(270000)
#define TB376FC_DP_RATE_HBR2_KHZ           UINT32_C(540000)
#define TB376FC_DP_RATE_HBR3_KHZ           UINT32_C(810000)

#define TB376FC_DP_MAX_EDID_BLOCKS         UINT32_C(4)
#define TB376FC_DP_MAX_EDID_BYTES          UINT32_C(512)
#define TB376FC_DP_MAX_MODES               UINT32_C(16)
#define TB376FC_DP_EXT_COLOR_ID            UINT32_C(100)
#define TB376FC_DP_EXT_TIMING_ID_BASE      UINT32_C(1000)

// ============================================================================
// Data Structures
// ============================================================================
typedef struct {
    void *ctx;
    int (*read32)(void *ctx, uint64_t physAddr, uint32_t *outVal);
    int (*write32)(void *ctx, uint64_t physAddr, uint32_t val);
    void (*dsb)(void *ctx);
    void (*udelay)(void *ctx, uint32_t usec);
} Tb376fcDpMmioOps;

typedef struct {
    void *ctx;
    int (*readReg8)(void *ctx, uint8_t slaveAddr, uint8_t reg, uint8_t *outVal);
    int (*writeReg8)(void *ctx, uint8_t slaveAddr, uint8_t reg, uint8_t val);
} Tb376fcDpI2cOps;

typedef struct {
    void *ctx;
    int (*voteVrm)(void *ctx, uint32_t vrmAddr, uint32_t voltageMv, bool enable, uint32_t mode);
} Tb376fcDpRpmhOps;

typedef struct {
    uint32_t linkRateKhz;    // 162000, 270000, 540000, 810000
    uint8_t linkRateCode;    // 0x06, 0x0a, 0x14, 0x1e
    uint32_t vcoRateKhz;     // 8100000 (RBR/HBR/HBR3) or 10800000 (HBR2) — msm_drm.ko 4nm-v1.1 table_B
    uint32_t hsclkDiv;       // 5 (RBR), 3 (HBR), 2 (HBR2), 1 (HBR3)
    uint8_t hsclkSel;        // 0x05, 0x03, 0x01, 0x00
    uint8_t decStart;        // 0x69 (8.1G) or 0x8c (10.8G)
    uint32_t divFracStart;   // 0x078000 (8.1G) or 0x0a0000 (10.8G)
    uint8_t vcoDivCode;      // dp_phy + 0x70 bits [1:0]: 1=/2 (RBR/HBR), 2=/4 (HBR2), 0=/6 (HBR3)
    uint32_t vcoDivClkKhz;   // 810000 (RBR) or 1350000 (HBR/HBR2/HBR3) — dp_pll_vco_div_clk_recalc_rate
    bool sscEnabled;         // Gate SSC_EN_CENTER on sink DPCD 0x0003[0] MAX_DOWNSPREAD
    uint8_t rawRegs[22];     // Exact 22-entry msm_drm.ko 4nm-v1.1 table_B (.rodata+0x68394) row
} Tb376fcDpPll4nmConfig;

typedef struct {
    uint32_t pixelClkKhz;
    uint32_t srcClkKhz;
    uint32_t halfDiv2x;      // 2*div - 1 encoded for RCGR CFG_RCGR[4:0]
    uint16_t m;
    uint16_t n;
    uint16_t d;
    uint32_t actualClkKhz;
} Tb376fcDpPixelMnd;

typedef struct {
    uint32_t timingId;       // >= 1000
    uint32_t hActive;
    uint32_t hFrontPorch;
    uint32_t hSyncWidth;
    uint32_t hBackPorch;
    uint32_t hTotal;
    uint32_t vActive;
    uint32_t vFrontPorch;
    uint32_t vSyncWidth;
    uint32_t vBackPorch;
    uint32_t vTotal;
    uint32_t pixelClkKhz;
    uint32_t refreshHz;
    bool hSyncPos;
    bool vSyncPos;
    bool preferred;
} Tb376fcDpTimingMode;

typedef struct {
    bool valid;
    uint8_t blockCount;
    uint8_t edidVersion;
    uint8_t edidRevision;
    char manufacturerId[4];  // 3-char PNP ID + NUL
    uint16_t productId;
    uint32_t serialNumber;
    uint8_t widthCm;
    uint8_t heightCm;
    char monitorName[16];
    uint32_t modeCount;
    Tb376fcDpTimingMode modes[TB376FC_DP_MAX_MODES];
    // CTA-861 Audio Extension Capabilities (Tag 1 SAD + Tag 4 Speaker Allocation)
    bool basicAudioSupported;
    bool lpcmSupported;
    bool hbrSupported;
    uint8_t audioMaxChannels;
    uint8_t audioSampleRateMask; // CTA-861 byte 2 bits [6:0]: 32/44.1/48/88.2/96/176.4/192 kHz
    uint8_t audioBitDepthMask;   // CTA-861 byte 3 bits [2:0]: 16/20/24-bit LPCM
    uint8_t speakerAllocMask;
    uint16_t rawByteCount;       // Captured raw EDID bytes (128..512) for IODisplayEDID / Chromaticity
    uint8_t rawBytes[TB376FC_DP_MAX_EDID_BYTES];
} Tb376fcDpEdidInfo;

typedef enum {
    TB376FC_DP_AUDIO_FMT_NONE = 0,
    TB376FC_DP_AUDIO_FMT_LPCM = 1, // Uncompressed LPCM (2..8 ch, 32..192 kHz, 16/20/24-bit)
    TB376FC_DP_AUDIO_FMT_HBR  = 2  // High Bit Rate compressed audio (8-ch packet rate, SDP 0x09)
} Tb376fcDpAudioFormat;

typedef struct {
    Tb376fcDpAudioFormat format;
    uint32_t sampleRateHz;       // 32000, 44100, 48000, 88200, 96000, 176400, 192000
    uint8_t channels;            // 2..8 (HBR requires 8)
    uint8_t bitsPerSample;       // 16, 20, or 24
    uint8_t speakerAlloc;        // CTA-861 CA byte (0x00=FL/FR, 0x0b=5.1, 0x13=7.1)
} Tb376fcDpAudioConfig;

typedef struct {
    uint32_t maud;
    uint32_t naud;
    uint32_t safeToExitLevel;
    uint32_t sdpCfgReg;
    uint32_t audioCfgReg;
    uint32_t pktCtrl2Reg;
    uint32_t acrCtrlReg;         // dp_link + 0x210 (0x80004100 | (sel << 4))
    uint32_t tsWords[2];         // DP 1.4 Audio Timestamp SDP H1/H2+H3 with ECC parity
    uint32_t infoframeWords[3];  // CTA-861 Audio InfoFrame (0x84) packed header+parity
    uint32_t streamWords[2];     // DP 1.4 Audio Stream SDP (0x02 LPCM / 0x09 HBR) packed header+parity
    uint32_t copyWords[2];       // DP 1.4 Audio CopyManagement SDP (0x05) H1/H2+H3 (0xd8050000, 0x00004b0f)
    uint32_t isrcWords[2];       // DP 1.4 Audio ISRC SDP (0x06) H1/H2+H3 (0x71060000, 0x00004b0f)
} Tb376fcDpAudioTiming;

typedef struct {
    uint32_t tuSize;           // 32..64 (written to DP_TU +0x4c as tuSize - 1)
    uint32_t validBoundary;    // 1..tuSize (DP_VALID_BOUNDARY [15:0])
    uint32_t delayStart;       // 1..1023 (DP_VALID_BOUNDARY [31:16])
    bool     boundaryModEn;    // DP_VALID_BOUNDARY_2 BIT(0)
    uint32_t validLower;       // validBoundary - 1 when boundaryModEn (DP_VALID_BOUNDARY_2 [10:1])
    uint32_t upperCnt;         // 1..15 when boundaryModEn (DP_VALID_BOUNDARY_2 [19:16])
    uint32_t lowerCnt;         // 1..15 when boundaryModEn (DP_VALID_BOUNDARY_2 [23:20])
    uint32_t dpTuReg;          // tuSize - 1
    uint32_t validBoundaryReg; // validBoundary | (delayStart << 16)
    uint32_t validBoundary2Reg;// boundaryModEn ? (1 | (validLower<<1) | (upperCnt<<16) | (lowerCnt<<20)) : 0
} Tb376fcDpTuConfig;

typedef struct {
    bool dualLm;
    uint32_t width;
    uint32_t height;
    uint32_t lmWidth;
    uint32_t ctlLayer2;
    uint32_t ctlLayer3;
    uint32_t ctlMerge3dActive;
    uint32_t ctlIntfActive;
    uint32_t ctlFetchPipeActive;
    uint32_t ctlMerge3dFlush;
    uint32_t ctlIntfFlush;
    uint32_t ctlFlushMask;
    uint32_t ctlLayerActive; // DPU 11/12 CTL_LAYER_ACTIVE (+0x130): LM_2=BIT(2) [| LM_3=BIT(3)]
} Tb376fcDpDpuTopology;

typedef struct {
    uint32_t streamClkKhz;  // Widebus 2 px/clk stream clock (ceil(pixelClkKhz / 2))
    uint32_t hActiveDpu;    // hActive >> 1
    uint32_t hBpFoldedDpu;  // (hBackPorch + hFrontPorch) >> 1
    uint32_t hSyncWidthDpu; // hSyncWidth >> 1
    uint32_t hTotalDpu;     // hActiveDpu + hBpFoldedDpu + hSyncWidthDpu
    uint32_t hStart;        // hSyncWidthDpu + hBpFoldedDpu
    uint32_t hEnd;          // hStart + hActiveDpu - 1
    uint32_t vPeriod;       // vTotal * hTotalDpu
    uint32_t vPulse;        // vSyncWidth * hTotalDpu
    uint32_t vStart;        // ((vSyncWidth + vBackPorch + vFrontPorch) * hTotalDpu) + hStart
    uint32_t displayVEnd;   // ((vSyncWidth + vBackPorch + vFrontPorch + vActive) * hTotalDpu) - 1
    uint32_t activeVEnd;    // vStart + (vActive * hTotalDpu) - 1
    bool     aligned;       // True when hActive, hSyncWidth, and (hBackPorch + hFrontPorch) are all even
} Tb376fcDpWidebusTiming;

typedef struct {
    uint32_t srcX;
    uint32_t srcY;
    uint32_t srcW;
    uint32_t srcH;
    uint32_t dstX;
    uint32_t dstY;
    uint32_t dstW;
    uint32_t dstH;
    uint32_t bgColor; // 0xAABBGGRR (0 or 0xff000000 = opaque black)
    uint32_t format;  // FourCC pixel format (0 = default 'BGRA')
} Tb376fcDpDpuRect;

typedef struct {
    bool crLocked;
    bool eqLocked;
    uint8_t trainedLanes;
    uint32_t trainedRateKhz;
    uint8_t trainedRateCode;
    uint8_t swingLevel[4];
    uint8_t preEmphLevel[4];
    uint32_t crAttempts;
    uint32_t eqAttempts;
} Tb376fcDpLinkTrainResult;

typedef struct {
    Tb376fcDpStage stage;
    bool active;
    bool usb3Concurrent;
    bool linkTrained;
    bool tpgActive;
    bool dpuActive;
    bool audioActive;
    bool extDisplayHotplugged;
    Tb376fcOtgCcPolarity polarity;
    uint8_t pinAssignment;
    uint8_t maxHostLanes;
    uint8_t dpcd[16];
    Tb376fcDpEdidInfo edid;
    Tb376fcDpTimingMode activeMode;
    Tb376fcDpAudioConfig activeAudio;
    Tb376fcDpAudioTiming audioTiming;
    Tb376fcDpPll4nmConfig pllCfg;
    Tb376fcDpLinkTrainResult trainRes;
    Tb376fcDpDpuTopology dpuTopo;
    uint64_t activeIova;
    uint8_t extUuid[16];
    uint32_t forbiddenPaRejects;
    uint32_t forbiddenRailRejects;
    uint32_t irqHpdRetrains;
    uint32_t hotplugCount;
    uint32_t ldob3VoteMv;        // 0=skip live 880mV UEFI LDOB3 (default), 1=1-cmd EN=1 only, 912..950=opt-in 3x1-cmd
    uint32_t maxRefreshHz;       // 0=legacy 60 Hz default (tb376fc-dp-max-hz=0); 60..240=gated high-refresh ceiling
    bool     audioOptIn;         // Default true in pure host init; XNU runtime gates on tb376fc-dp-audio>=1 (0=fail-closed)
    bool     audioForceNoEdid;   // True when tb376fc-dp-audio=2 (force DP audio even without CEA-861 SAD)
} Tb376fcDpController;

// ============================================================================
// Pure Core API (Host ASan+UBSan & Arm64e Kernel Shared)
// ============================================================================
Tb376fcDpStage tb376fc_dp_resolve_stage(bool hasArg, uint32_t rawArg);
uint32_t tb376fc_dp_resolve_ldob3_mv(bool hasArg, uint32_t rawArg);
uint32_t tb376fc_dp_resolve_max_refresh_hz(bool hasBootArg, uint32_t bootArgVal);

// Structural Hardware Safety Firewalls
bool tb376fc_dp_is_forbidden_pa(uint64_t physAddr, uint64_t byteLen, bool usb3Concurrent);
bool tb376fc_dp_is_allowed_dpu_pa(uint64_t physAddr, uint64_t byteLen);
bool tb376fc_dp_is_valid_rpmh_vote(uint32_t vrmAddr, uint32_t voltageMv, bool enable);
bool tb376fc_dp_validate_cb2_ext_iova(uint64_t iova, uint64_t byteLen);
int tb376fc_dp_cb2_slot_iova(uint32_t slot, uint64_t *outIova);

// WCD939x wcd_usbss Page 0x04 Switch (Strictly preserves D+/D- bits [4:3]!)
void tb376fc_dp_wcd_usbss_compute_rmw(
    uint8_t curReg03,
    uint8_t curReg04,
    Tb376fcOtgCcPolarity polarity,
    bool enableSbu,
    uint8_t *outReg03Disable,
    uint8_t *outReg04Select,
    uint8_t *outReg03Final);
int tb376fc_dp_wcd_usbss_set_orientation(
    const Tb376fcDpI2cOps *i2c,
    Tb376fcOtgCcPolarity polarity,
    bool enableSbu,
    uint8_t *outStatusReg07);

// Fine-grained DP attach sub-stage IDs logged via TB376FC_OTGR_EVT_DP_STEP (0x0d)
typedef enum {
    TB376FC_DP_STEP_LDOB7        = 1,
    TB376FC_DP_STEP_LDOB3        = 2,
    TB376FC_DP_STEP_AUX_CLKS     = 3,
    TB376FC_DP_STEP_WCD_SBU      = 4,
    TB376FC_DP_STEP_QMP_RST      = 5,
    TB376FC_DP_STEP_QMP_AUX      = 6,
    TB376FC_DP_STEP_AUX_INIT     = 7,
    TB376FC_DP_STEP_DPCD_RD      = 8,
    TB376FC_DP_STEP_EDID_RD      = 9,
    TB376FC_DP_STEP_EDID_PARSE   = 10,
    TB376FC_DP_STEP_LINK_TRAIN   = 11,
    TB376FC_DP_STEP_MODE_SEL     = 12,
    TB376FC_DP_STEP_PIXEL_CLKS   = 13,
    TB376FC_DP_STEP_MSA          = 14,
    TB376FC_DP_STEP_AUDIO        = 15,
    TB376FC_DP_STEP_TPG_DPU      = 16,
    TB376FC_DP_STEP_EXT_DISP     = 17,
    TB376FC_DP_STEP_DISCONN      = 18,
    TB376FC_DP_STEP_PLL          = 19,
    TB376FC_DP_STEP_LINK_CLKS    = 20,
    TB376FC_DP_STEP_LATE_PHY     = 21,
    TB376FC_DP_STEP_SEND_VIDEO   = 22,
    TB376FC_DP_STEP_VRM_CMD      = 23,
    TB376FC_DP_STEP_PM_SUSPEND   = 24,
    TB376FC_DP_STEP_PM_RESUME    = 25
} Tb376fcDpStepId;

// Reboot-proof persistent DP step trace constants & pure-C formatters (/private/var/tb376fc_dp_trace.log)
#define TB376FC_DP_TRACE_MAX_LINES         UINT32_C(96)
#define TB376FC_DP_TRACE_LINE_MAX          UINT32_C(180)

void tb376fc_dp_trace_compute_tail_retain(
    const char *buf,
    size_t totalBytes,
    size_t bootBytesWritten,
    size_t maxRetainBytes,
    size_t *outPrevBytes,
    size_t *outRetainOff,
    size_t *outRetainBytes);

const char *tb376fc_dp_step_name(Tb376fcDpStepId step);
size_t tb376fc_dp_format_step_trace(
    char *outBuf,
    size_t outCap,
    Tb376fcDpStepId step,
    bool exitPhase,
    int rc,
    uint32_t a2,
    uint32_t a3);
size_t tb376fc_dp_format_evt_trace(
    char *outBuf,
    size_t outCap,
    const Tb376fcDpAltModeEvent *evt);
size_t tb376fc_dp_format_0x16_trace(
    char *outBuf,
    size_t outCap,
    uint32_t rxLen,
    uint32_t rxType,
    uint32_t rxOp,
    uint32_t w12,
    uint32_t w20,
    const Tb376fcDpAltModeEvent *evt);
size_t tb376fc_dp_format_ucsi_chg_trace(
    char *outBuf,
    size_t outCap,
    uint32_t seq,
    bool connected,
    uint32_t role,
    uint32_t polarity,
    bool vbusPresent,
    bool partnerAlt,
    bool panAcked,
    uint32_t sdamMode);
void tb376fc_dp_altmode_trace_0x16(
    uint32_t rxLen,
    uint32_t rxType,
    uint32_t rxOp,
    uint32_t w12,
    uint32_t w20,
    const Tb376fcDpAltModeEvent *evt);
void tb376fc_dp_altmode_trace_ucsi_chg(
    uint32_t seq,
    bool connected,
    uint32_t role,
    uint32_t polarity,
    bool vbusPresent,
    bool partnerAlt,
    bool panAcked,
    uint32_t sdamMode);
void tb376fc_dp_altmode_trace_otg_host(
    const char *tag,
    uint32_t a0,
    uint32_t a1,
    uint32_t a2);

// GENI I2C SE3 (qupv3_se3_i2c@0x00a8c000) & XPU-Safe Open-Drain TLMM GPIO 60/61 Bit-Bang I2C
int tb376fc_dp_geni_se3_enable_clocks_gpio(const Tb376fcDpMmioOps *mmio);
int tb376fc_dp_geni_i2c_write_reg8(const Tb376fcDpMmioOps *mmio, uint8_t slaveAddr, uint8_t reg, uint8_t val);
int tb376fc_dp_geni_i2c_read_reg8(const Tb376fcDpMmioOps *mmio, uint8_t slaveAddr, uint8_t reg, uint8_t *outVal);
int tb376fc_dp_gpio_i2c_write_reg8(const Tb376fcDpMmioOps *mmio, uint8_t slaveAddr, uint8_t reg, uint8_t val);
int tb376fc_dp_gpio_i2c_read_reg8(const Tb376fcDpMmioOps *mmio, uint8_t slaveAddr, uint8_t reg, uint8_t *outVal);

// Oryon-Safe Apps RSC DRV2 (0x17a20000) RPMh Active TCS Sender, LDOB3/LDOB7 & Clocks / GDSC / TCSRCC
int tb376fc_dp_rpmh_send_active_batch(
    const Tb376fcDpMmioOps *mmio,
    const uint32_t *addrs,
    const uint32_t *datas,
    uint32_t count);
int tb376fc_dp_rpmh_vote_vrm_mmio(
    const Tb376fcDpMmioOps *mmio,
    uint32_t vrmAddr,
    uint32_t voltageMv,
    bool enable,
    uint32_t mode);
int tb376fc_dp_rpmh_vote_vrm_enable_only_mmio(
    const Tb376fcDpMmioOps *mmio,
    uint32_t vrmAddr);
int tb376fc_dp_rpmh_vote_ldob3(const Tb376fcDpRpmhOps *rpmh, uint32_t voltageMv, bool enable);
int tb376fc_dp_enable_aux_clocks(const Tb376fcDpMmioOps *mmio, bool fourLaneParkPipe);
int tb376fc_dp_disable_aux_clocks(const Tb376fcDpMmioOps *mmio);
int tb376fc_dp_enable_link_clocks(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpPll4nmConfig *pllCfg);
int tb376fc_dp_disable_link_clocks(const Tb376fcDpMmioOps *mmio);
int tb376fc_dp_enable_pixel_clocks(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpPll4nmConfig *pllCfg,
    uint32_t pixelClkKhz,
    Tb376fcDpPixelMnd *outMnd);
int tb376fc_dp_disable_pixel_clocks(const Tb376fcDpMmioOps *mmio);
int tb376fc_dp_configure_link_pixel_clocks(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpPll4nmConfig *pllCfg,
    uint32_t pixelClkKhz,
    Tb376fcDpPixelMnd *outMnd);

// QMP Combo PHY v420 & 4nm-v1.1 DP PLL
int tb376fc_dp_qmp_usb_reset(
    const Tb376fcDpMmioOps *mmio,
    Tb376fcOtgCcPolarity polarity,
    bool multiFunc);
int tb376fc_dp_phy_v420_aux_setup(
    const Tb376fcDpMmioOps *mmio,
    Tb376fcOtgCcPolarity polarity,
    uint8_t laneCount,
    bool multiFunc);
int tb376fc_dp_phy_v420_late_init(
    const Tb376fcDpMmioOps *mmio,
    uint8_t laneCount,
    bool flipped);
int tb376fc_dp_phy_tx_get_swing_pre(
    uint32_t linkRateKhz,
    uint8_t swingLevel,
    uint8_t preEmphLevel,
    uint8_t *outDrvLvl,
    uint8_t *outPreEmp);
int tb376fc_dp_phy_apply_tx_swing_pre(
    const Tb376fcDpMmioOps *mmio,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    const uint8_t swing[4],
    const uint8_t preEmph[4]);

int tb376fc_dp_pll_4nm_calc(uint32_t linkRateKhz, Tb376fcDpPll4nmConfig *outCfg);
uint32_t tb376fc_dp_pll_4nm_recalc_vco_khz(const Tb376fcDpPll4nmConfig *cfg);
int tb376fc_dp_pll_4nm_configure(const Tb376fcDpMmioOps *mmio, const Tb376fcDpPll4nmConfig *cfg);
int tb376fc_dp_pll_4nm_disable(const Tb376fcDpMmioOps *mmio);
int tb376fc_dp_pixel_mnd_calc(uint32_t srcClkKhz, uint32_t targetPixelClkKhz, Tb376fcDpPixelMnd *outMnd);

// DP AUX Engine (dp_aux@0x0af54200)
int tb376fc_dp_aux_init(const Tb376fcDpMmioOps *mmio);
int tb376fc_dp_aux_transfer(
    const Tb376fcDpMmioOps *mmio,
    uint8_t cmd,
    uint32_t addr,
    uint8_t *buf,
    uint8_t len,
    bool isRead,
    uint8_t *outReply);
int tb376fc_dp_aux_read_dpcd(const Tb376fcDpMmioOps *mmio, uint32_t dpcdAddr, uint8_t *outBuf, uint32_t len);
int tb376fc_dp_aux_write_dpcd(const Tb376fcDpMmioOps *mmio, uint32_t dpcdAddr, const uint8_t *buf, uint32_t len);
int tb376fc_dp_aux_read_edid(
    const Tb376fcDpMmioOps *mmio,
    uint8_t *outEdid,
    size_t edidCap,
    size_t *outEdidBytes);

// EDID 1.4 / CEA-861 / DisplayID Parser, Mode Filter & Distinct RFC 4122 v5 UUID
bool tb376fc_dp_edid_verify_checksum(const uint8_t block[128]);
int tb376fc_dp_edid_parse(const uint8_t *edidBytes, size_t edidLen, Tb376fcDpEdidInfo *outInfo);
bool tb376fc_dp_mode_fits_link(const Tb376fcDpTimingMode *mode, uint32_t linkRateKhz, uint8_t laneCount, uint8_t bpc);
bool tb376fc_dp_mode_fits_link_ex(
    const Tb376fcDpTimingMode *mode,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    uint8_t bpc,
    bool sscEnabled);
int tb376fc_dp_select_best_mode(
    const Tb376fcDpEdidInfo *edid,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    uint32_t maxWidthCap,
    Tb376fcDpTimingMode *outMode);
int tb376fc_dp_select_best_mode_ex(
    const Tb376fcDpEdidInfo *edid,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    uint32_t maxWidthCap,
    bool sscEnabled,
    uint32_t maxRefreshHz,
    Tb376fcDpTimingMode *outMode);
void tb376fc_dp_build_ext_uuid(const Tb376fcDpEdidInfo *edid, uint64_t chipSeed, uint8_t outUuid[16]);
uint32_t tb376fc_dp_compute_dpi(const Tb376fcDpEdidInfo *edid, uint32_t widthPx, uint32_t heightPx);

// DP Link Training, MSA, Video Stream Enable & IRQ_HPD
int tb376fc_dp_link_train(
    const Tb376fcDpMmioOps *mmio,
    uint8_t maxSinkRateCode,
    uint8_t maxSinkLanes,
    uint8_t maxHostLanes,
    Tb376fcDpPll4nmConfig *outPllCfg,
    Tb376fcDpLinkTrainResult *outRes);
int tb376fc_dp_link_train_with_dpcd(
    const Tb376fcDpMmioOps *mmio,
    const uint8_t dpcd[16],
    uint8_t maxHostLanes,
    Tb376fcDpPll4nmConfig *outPllCfg,
    Tb376fcDpLinkTrainResult *outRes);
int tb376fc_dp_send_video(const Tb376fcDpMmioOps *mmio);
int tb376fc_dp_calc_tu(
    const Tb376fcDpTimingMode *mode,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    uint8_t bpc,
    Tb376fcDpTuConfig *outTu);
int tb376fc_dp_program_msa(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpTimingMode *mode,
    uint8_t laneCount,
    uint8_t bpc);
int tb376fc_dp_program_msa_rate(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpTimingMode *mode,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    uint8_t bpc,
    bool enhancedFraming);
int tb376fc_dp_handle_irq_hpd(
    const Tb376fcDpMmioOps *mmio,
    Tb376fcDpController *ctrl,
    bool *outRetrained);
int tb376fc_dp_switch_active_mode(
    Tb376fcDpController *ctrl,
    const Tb376fcDpTimingMode *newMode,
    const Tb376fcDpMmioOps *mmio,
    bool keepIdleForDpu);

// DisplayPort 1.4 Audio Engine (LPCM & HBR over dp_link 0x0af55000 SDP — 0 speaker codec impact)
int tb376fc_dp_audio_calc_timing(
    const Tb376fcDpAudioConfig *cfg,
    const Tb376fcDpTimingMode *mode,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    Tb376fcDpAudioTiming *outTiming);
int tb376fc_dp_audio_configure(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpAudioConfig *cfg,
    const Tb376fcDpTimingMode *mode,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    Tb376fcDpAudioTiming *outTiming);
int tb376fc_dp_audio_disable(const Tb376fcDpMmioOps *mmio);

// DP Stream-0 TPG (dp_p0@0x0af56000) & DPU11 Secondary Pipeline (0x0ae00000 base)
int tb376fc_dp_tpg_enable(const Tb376fcDpMmioOps *mmio, const Tb376fcDpTimingMode *mode);
int tb376fc_dp_tpg_disable(const Tb376fcDpMmioOps *mmio);

int tb376fc_dp_dpu_plan_topology(uint32_t width, uint32_t height, Tb376fcDpDpuTopology *outTopo);
int tb376fc_dp_dpu_plan_topology_for_mode(const Tb376fcDpTimingMode *mode, Tb376fcDpDpuTopology *outTopo);
int tb376fc_dp_calc_widebus_timing(const Tb376fcDpTimingMode *mode, Tb376fcDpWidebusTiming *outTiming);
bool tb376fc_dp_dpu_format_regs(uint32_t fourcc, uint32_t *outSrcFormat, uint32_t *outUnpackPat);
bool tb376fc_dp_mode_is_scanout_capable(const Tb376fcDpTimingMode *mode, uint32_t maxWidthCap);
int tb376fc_dp_dpu_configure_pipeline(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpTimingMode *mode,
    uint64_t fbIova,
    uint32_t strideBytes,
    Tb376fcDpDpuTopology *outTopo);
int tb376fc_dp_dpu_configure_pipeline_rect(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpTimingMode *mode,
    uint64_t fbIova,
    uint32_t strideBytes,
    const Tb376fcDpDpuRect *rect,
    Tb376fcDpDpuTopology *outTopo);
int tb376fc_dp_dpu_flip_iova(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpDpuTopology *topo,
    uint64_t fbIova,
    uint32_t strideBytes);
int tb376fc_dp_dpu_flip_rect(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpDpuTopology *topo,
    uint64_t fbIova,
    uint32_t strideBytes,
    const Tb376fcDpDpuRect *rect);
int tb376fc_dp_dpu_blank(
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpDpuTopology *topo,
    uint32_t bgColor);
int tb376fc_dp_dpu_quiesce(const Tb376fcDpMmioOps *mmio, const Tb376fcDpDpuTopology *topo);
void tb376fc_dp_fill_colorbar_bgra8888(volatile uint32_t *dst, uint32_t width, uint32_t height, uint32_t stridePx);

// End-to-End Staged Controller Orchestrator (tb376fc-dp=0 is strictly NO-OP!)
void tb376fc_dp_controller_init(Tb376fcDpController *ctrl, Tb376fcDpStage stage);
int tb376fc_dp_process_altmode_event(
    Tb376fcDpController *ctrl,
    const Tb376fcDpAltModeEvent *evt,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpI2cOps *i2c,
    const Tb376fcDpRpmhOps *rpmh,
    uint64_t phase2FbIova,
    uint32_t phase2StrideBytes);

// ============================================================================
// Phase 3 External Display Core (Tb376fcExternalDisplay : IOMobileFramebufferLegacy)
// ============================================================================
#define TB376FC_DP_EXT_FMT_BGRA8888        UINT32_C(0x42475241) // 'BGRA'
#define TB376FC_DP_EXT_FMT_BGRX8888        UINT32_C(0x26424741) // '&BGA'
#define TB376FC_DP_EXT_FMT_BGRX_LIN        UINT32_C(0x42475258) // 'BGRX'
#define TB376FC_DP_EXT_FMT_RGBA8888        UINT32_C(0x52474241) // 'RGBA'
#define TB376FC_DP_EXT_FMT_RGBA_SHIM       UINT32_C(0x26524741) // '&RGA'
#define TB376FC_DP_EXT_FMT_RGBX8888        UINT32_C(0x52474258) // 'RGBX'
#define TB376FC_DP_EXT_MAX_PAGES_PER_SLOT  UINT32_C(8192)       // 32 MiB / 4 KiB
#define TB376FC_DP_EXT_VALIDATED_SLOTS     UINT32_C(8)
#define TB376FC_DP_EXT_DRAIN_MAX_ITERS     UINT32_C(32)

// Deterministic swap rejection reason codes (logged in bounded diagnostics & unit tests)
#define TB376FC_DP_EXT_REJECT_NONE         UINT32_C(0)
#define TB376FC_DP_EXT_REJECT_STATE        UINT32_C(1)
#define TB376FC_DP_EXT_REJECT_FORMAT       UINT32_C(2)
#define TB376FC_DP_EXT_REJECT_BOUNDS       UINT32_C(3)
#define TB376FC_DP_EXT_REJECT_RECT         UINT32_C(4)
#define TB376FC_DP_EXT_REJECT_SCALE        UINT32_C(5)
#define TB376FC_DP_EXT_REJECT_TRANSFORM    UINT32_C(6)
#define TB376FC_DP_EXT_REJECT_PAGES        UINT32_C(7)
#define TB376FC_DP_EXT_REJECT_DIMS         UINT32_C(8)
#define TB376FC_DP_EXT_REJECT_OPTIONS      UINT32_C(9)
#define TB376FC_DP_EXT_REJECT_MASKS        UINT32_C(10)
#define TB376FC_DP_EXT_REJECT_SURFACE      UINT32_C(11)
#define TB376FC_DP_EXT_REJECT_MEMORY       UINT32_C(12)

typedef struct {
    void *ctx;
    int (*mapSlot)(void *ctx, uint32_t slot, const uint64_t *pages, uint32_t pageCount);
} Tb376fcDpExtCb2Ops;

typedef struct {
    uint64_t surfaceKey;    // Opaque IOSurface* token (0 = unused)
    uint64_t iova;          // Disjoint CB2 slot IOVA in [0x90000000, 0x98000000)
    uint32_t pageCount;
    uint32_t strideBytes;
    uint64_t lastUsedSeq;
} Tb376fcDpExtSlot;

typedef struct {
    uint64_t surfaceKey;
    uint32_t width;
    uint32_t height;
    uint32_t strideBytes;
    uint32_t format;        // 'BGRA' (0x42475241, planes==0) or '&BGA' (0x26424741, planes<=1)
    uint32_t planes;        // 0 for 'BGRA'; 0 or 1 for '&BGA'
    uint64_t allocBytes;
    uint64_t memLength;
    bool     isBlank;
    const uint64_t *pages;  // 4 KiB-aligned physical pages (NULL when isBlank)
    uint32_t pageCount;
    // Optional sub-rect / background / transform fields (all-zero = full-frame default)
    uint32_t srcX;
    uint32_t srcY;
    uint32_t srcW;
    uint32_t srcH;
    uint32_t dstX;
    uint32_t dstY;
    uint32_t dstW;
    uint32_t dstH;
    uint32_t bgColor;       // 0xAABBGGRR (0 or 0xff000000 = opaque black)
    uint32_t transform;     // Must be 0 (identity)
    uint32_t layerIndex;    // Active IOMFB layer index (0..3)
} Tb376fcDpExtSwapReq;

typedef struct {
    bool                 connected;
    bool                 powered;
    bool                 isExternal;       // Always true (isMainDisplay() == false)
    uint32_t             width;
    uint32_t             height;
    uint32_t             refreshHz;
    uint32_t             dpi;
    uint32_t             timingId;
    uint32_t             colorId;
    uint32_t             displayDevice;
    uint32_t             colorRemapMode;
    uint32_t             modeCount;
    Tb376fcDpTimingMode  activeMode;
    Tb376fcDpDpuTopology dpuTopo;
    uint8_t              uuid[16];
    char                 uuidStr[37];
    Tb376fcDpExtSlot     slots[TB376FC_DP_CB2_EXT_SLOTS];
    int32_t              shownSlot;        // -1 when none
    int32_t              prevShownSlot;    // -1 once VSYNC latch confirmed; protects live scanout slot from eviction
    uint64_t             lruClock;
    uint32_t             swapsValidated;
    uint32_t             swapsRejected;
    uint32_t             swapsSubmitted;
    uint32_t             cb2Maps;
    uint32_t             cb2Unmaps;
    uint32_t             hotplugConnects;
    uint32_t             hotplugDisconnects;
    bool                 dpuConfigured;    // True once TPG -> DPU12 handoff completed for active mode
    bool                 blankActive;      // True when currently displaying border-color blank frame
    bool                 simMode;          // Test-only tb376fc-dp-sim=1: skip DPU12/PHY MMIO, keep dpuConfigured=false
    uint32_t             activeSrcX;
    uint32_t             activeSrcY;
    uint32_t             activeSrcW;
    uint32_t             activeSrcH;
    uint32_t             activeDstX;
    uint32_t             activeDstY;
    uint32_t             activeDstW;
    uint32_t             activeDstH;
    uint32_t             activeBgColor;
    uint32_t             activeFormat;     // Currently programmed DPU SSPP pixel format FourCC
    uint32_t             lastRejectReason;
} Tb376fcDpExtDisplayState;

void tb376fc_dp_ext_disp_format_uuid_str(const uint8_t uuid[16], char outStr[37]);
void tb376fc_dp_ext_disp_init(Tb376fcDpExtDisplayState *st);
int tb376fc_dp_ext_disp_connect(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpEdidInfo *edid,
    const Tb376fcDpTimingMode *mode,
    const Tb376fcDpDpuTopology *topo,
    const uint8_t uuid[16]);
bool tb376fc_dp_ext_resolve_active_layer(
    uint32_t m0,
    uint32_t m1,
    uint32_t m2,
    uint32_t surfNonNullMask,
    bool postStart,
    uint32_t *outLayer,
    bool *outIsBlank,
    bool *outWaitReady,
    uint32_t *outBgColor,
    uint32_t *outRejectReason);
bool tb376fc_dp_ext_disp_validate_swap(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpExtSwapReq *req);
int tb376fc_dp_ext_disp_submit_swap(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpExtSwapReq *req,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpExtCb2Ops *cb2,
    uint64_t *outFlipIova);
void tb376fc_dp_ext_disp_mark_latched(Tb376fcDpExtDisplayState *st);
int tb376fc_dp_ext_disp_set_power(Tb376fcDpExtDisplayState *st, bool powered);
int tb376fc_dp_ext_disp_set_digital_out_mode(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpEdidInfo *edid,
    uint32_t colorId,
    uint32_t timingId);
int tb376fc_dp_ext_disp_prepare_mode_switch(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpDpuTopology *prevTopo,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpExtCb2Ops *cb2);
uint32_t tb376fc_dp_ext_mode_score(const Tb376fcDpTimingMode *mode, uint32_t index);
uint32_t tb376fc_dp_ext_mode_score_for_policy(
    const Tb376fcDpTimingMode *mode,
    uint32_t index,
    uint32_t maxRefreshHz);
uint32_t tb376fc_dp_ext_filter_publishable_modes(
    const Tb376fcDpEdidInfo *edid,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    bool filterLink,
    Tb376fcDpTimingMode *outModes,
    uint32_t maxOut,
    uint32_t *outNativeW,
    uint32_t *outNativeH);
uint32_t tb376fc_dp_ext_filter_publishable_modes_ex(
    const Tb376fcDpEdidInfo *edid,
    uint32_t linkRateKhz,
    uint8_t laneCount,
    bool filterLink,
    bool sscEnabled,
    uint32_t maxRefreshHz,
    Tb376fcDpTimingMode *outModes,
    uint32_t maxOut,
    uint32_t *outNativeW,
    uint32_t *outNativeH);
int tb376fc_dp_ext_disp_get_digital_out_block(
    const Tb376fcDpExtDisplayState *st,
    uint32_t blockType,
    void *outBuf,
    uint32_t outSize);
int tb376fc_dp_ext_disp_disconnect(
    Tb376fcDpExtDisplayState *st,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpExtCb2Ops *cb2);

// Lock-free validated swap tracking & full IOMobileFramebufferLegacy queue drain
// (shared by host ASan+UBSan tests and arm64e XNU Tb376fcExternalDisplay).
typedef struct {
    void *ctx;
    const void *(*getCurrentSwap)(void *ctx);
    const void *(*getPendingSwap)(void *ctx);
    bool (*activatePendingSwap)(void *ctx, const void *req);
    void (*retireCurrentSwap)(void *ctx);
} Tb376fcDpExtSwapQueueOps;

typedef struct {
    const void *validated[TB376FC_DP_EXT_VALIDATED_SLOTS];
    uint32_t    nextEvict;
} Tb376fcDpExtValidatedTable;

void tb376fc_dp_ext_validated_add(Tb376fcDpExtValidatedTable *tbl, const void *req);
bool tb376fc_dp_ext_validated_has(const Tb376fcDpExtValidatedTable *tbl, const void *req);
void tb376fc_dp_ext_validated_remove(Tb376fcDpExtValidatedTable *tbl, const void *req);
void tb376fc_dp_ext_validated_clear(Tb376fcDpExtValidatedTable *tbl);
uint32_t tb376fc_dp_ext_drain_swap_queue(
    Tb376fcDpExtValidatedTable *tbl,
    const Tb376fcDpExtSwapQueueOps *ops,
    bool *outQueueEmpty);

// External Display DPU LLCC coherency gate + HW CTL_1/INTF_0 latch verification
typedef struct {
    uint32_t ctlFlushReg;
    uint32_t ctlFlushMask;
    uint32_t preFrameCount;
    uint32_t curFrameCount;
    bool     haveFrameCount;
    uint32_t refreshHz;
    uint64_t elapsedUs;
} Tb376fcDpExtLatchCheck;

bool tb376fc_dp_ext_should_mark_scanout_pa(
    bool preparedHere,
    uint64_t firstPa,
    uint32_t dpuLlccActive);
bool tb376fc_dp_ext_should_mark_scanout_llcc_pa(
    bool preparedHere,
    uint64_t firstPa,
    uint32_t dpuLlccActive);
bool tb376fc_dp_ext_should_sync_disconnect(
    bool extDisplayHotplugged,
    bool hasExtDisp,
    bool preDisconnected);
bool tb376fc_dp_ext_latch_is_complete(const Tb376fcDpExtLatchCheck *chk);

// Mirroring 60 Hz Pacing & Fixed-Rate DP Sync
#define TB376FC_DP_EXT_FENCE_POLL_US      UINT32_C(250)
#define TB376FC_DP_EXT_FENCE_TIMEOUT_NS   UINT64_C(500000000)
#define TB376FC_DP_EXT_CONT_FREQ_SUPPORT  UINT32_C(0)

bool tb376fc_dp_ext_disp_is_active(const Tb376fcDpExtDisplayState *st);
uint32_t tb376fc_dp_ext_is_active(void);

// Test-Only Fail-Closed Diagnostics: tb376fc-rot-diag=1, tb376fc-ext-disp-test=1 & tb376fc-dp-sim=1..3 (NEVER in prod!)
#define TB376FC_DP_ROT_DIAG_OFF         UINT32_C(0)
#define TB376FC_DP_ROT_DIAG_ON          UINT32_C(1)
#define TB376FC_DP_EXT_DISP_TEST_OFF    UINT32_C(0)
#define TB376FC_DP_EXT_DISP_TEST_ON     UINT32_C(1)
// Fine-grained UI/External-Display identity bitmask (`tb376fc-ui-identity=<bitmask>`):
//   Default (omitted): 0x21 (dt-caps | ext-scale-limits; prod-safe).
//   Explicit 0 = instant kill-switch (0x00); explicit 1 = dt-caps only with narrow {1,1} scaling.
//   bit 0 (0x01): publish native 24A446 J820AP /product display/multitasking DT keys before launchd (default ON)
//   bit 1 (0x02): synthesize native 24A446 J820AP /product/product-id for SpringBoard & Preferences (0014; opt-in)
//   bit 2 (0x04): hide com.apple.MobileGestalt.plist for SpringBoard & Preferences (0005; opt-in)
//   bit 3 (0x08): mask kern.hv_vmm_present=0 for SpringBoard & Preferences (0011; opt-in only)
//   bit 4 (0x10): switch backboardd /product/product-id to native J820AP (0014; opt-in)
//   bit 5 (0x20): widen dispext0 IOMFBScalingLimits {1,1} -> {4,4} for CADisplay [0.25,4.0] logicalScale (default ON;
//                 safe on DPU DMA_0/1 via QuartzCore use_assembly_surface -> Adreno Metal blit -> 1:1 scanout)
//   bit 6 (0x40): publish /arm-io/soc-generation="H17" before launchd (opt-in A/B alongside bit 3)
#define TB376FC_DP_UI_IDENTITY_OFF            UINT32_C(0x00)
#define TB376FC_DP_UI_ID_BIT_DT_CAPS          UINT32_C(0x01)
#define TB376FC_DP_UI_ID_BIT_PRODID           UINT32_C(0x02)
#define TB376FC_DP_UI_ID_BIT_MG_HIDE          UINT32_C(0x04)
#define TB376FC_DP_UI_ID_BIT_VMM_MASK         UINT32_C(0x08)
#define TB376FC_DP_UI_ID_BIT_BB_J820_PRODID   UINT32_C(0x10)
#define TB376FC_DP_UI_ID_BIT_EXT_SCALE_LIMITS UINT32_C(0x20)
#define TB376FC_DP_UI_ID_BIT_SOC_GEN          UINT32_C(0x40)
#define TB376FC_DP_UI_ID_VALID_MASK           UINT32_C(0x7f)
#define TB376FC_DP_UI_IDENTITY_DEFAULT \
    (TB376FC_DP_UI_ID_BIT_DT_CAPS | TB376FC_DP_UI_ID_BIT_EXT_SCALE_LIMITS)
// Binary-verified 24A446 QuartzCore IOMFBMaxSrcPixels (0x1845fb9a8 & 0x1845fbd90..0x1845fbdd8):
//   QuartzCore initializes max_src_rect_height[0] to 1200 and only updates it via
//   max_src_rect_height[0] = (uint32_t)MaxSrcRectTotal / MaxSrcRectWidth when MaxSrcRectTotal >= 1
//   (signed 32-bit comparison: cmp w0, #1; b.lt). Leaving MaxSrcRectTotal=0 kept maxH=1200 and
//   clamped CADisplay.maximumLogicalScale to 1200/curH (0.556 at 2160p, 0.833 at 1440p), causing
//   SBDisplayScaleMapping/SBDDisplayScaleMapping to reject all presets (supportedScales=0).
#define TB376FC_DP_EXT_MAX_SRC_DIM        UINT32_C(8192)
#define TB376FC_DP_EXT_MAX_SRC_RECT_TOTAL UINT32_C(67108864)
#define TB376FC_DP_SIM_OFF              UINT32_C(0)
#define TB376FC_DP_SIM_ON           UINT32_C(1)
#define TB376FC_DP_SIM_ROT_AUTO     UINT32_C(2)
#define TB376FC_DP_SIM_EXT_DESKTOP  UINT32_C(3)
#define TB376FC_DP_SIM_DELAY_MS     UINT32_C(25000)
#define TB376FC_DP_SIM_ROT_MIN_FLIPS UINT32_C(120)
#define TB376FC_DP_SAMPLE_GRID_DIM  UINT32_C(8)
#define TB376FC_DP_SAMPLE_GRID_N    UINT32_C(64)

#define TB376FC_DP_EXT_COMP_NONE            UINT32_C(0)
#define TB376FC_DP_EXT_COMP_MIRROR_PILLARBOX UINT32_C(1)
#define TB376FC_DP_EXT_COMP_EXTENDED_FULL   UINT32_C(2)

typedef struct {
    uint32_t crc32;
    uint32_t nonBlack;
    uint32_t firstPixel;
    uint32_t centerPixel;
} Tb376fcDpSampleHash;

typedef struct {
    uint64_t surfaceKey;
    uint32_t width;
    uint32_t height;
    uint32_t strideBytes;
    uint32_t format;
    uint32_t dispW;
    uint32_t dispH;
    uint32_t dstX;
    uint32_t dstY;
    uint32_t dstW;
    uint32_t dstH;
    uint32_t crc32;
    uint32_t nonBlack;
    uint32_t flips;
} Tb376fcDpSurfaceSnapshot;

typedef struct {
    bool     distinctSurface;
    bool     distinctGeometry;
    bool     fullCanvasExt;
    bool     distinctPixels;
    uint32_t modeKind; // TB376FC_DP_EXT_COMP_*
} Tb376fcDpExtCompVerdict;

uint32_t tb376fc_dp_resolve_rot_diag(bool hasBootArg, uint32_t bootArgVal);
uint32_t tb376fc_dp_resolve_ext_disp_test(bool hasBootArg, uint32_t bootArgVal);
uint32_t tb376fc_dp_resolve_ui_identity_mask(bool hasBootArg, uint32_t bootArgVal);
uint32_t tb376fc_dp_ext_legacy_mfg_id(const Tb376fcDpEdidInfo *edid);
void     tb376fc_dp_ext_resolve_scaling_limits(uint32_t uiIdMask, uint32_t *outMinFrac, uint32_t *outMaxScale);
uint32_t tb376fc_dp_resolve_sim_mode(bool hasBootArg, uint32_t bootArgVal, Tb376fcDpStage stage);
void tb376fc_dp_fill_sim_2560x1440_mode(
    Tb376fcDpEdidInfo *outEdid,
    Tb376fcDpTimingMode *outMode,
    Tb376fcDpDpuTopology *outTopo);
void tb376fc_dp_fill_sim_ext_desktop_edid(
    Tb376fcDpEdidInfo *outEdid,
    Tb376fcDpTimingMode *outMode,
    Tb376fcDpDpuTopology *outTopo);
void tb376fc_dp_ext_classify_composition(
    const Tb376fcDpSurfaceSnapshot *extSnap,
    const Tb376fcDpSurfaceSnapshot *fb0Snap,
    Tb376fcDpExtCompVerdict *outVerdict);
uint32_t tb376fc_dp_crc32_update_word(uint32_t crc, uint32_t word);
bool tb376fc_dp_sample_grid_offset(
    uint32_t strideBytes,
    uint32_t width,
    uint32_t height,
    uint32_t idx,
    uint64_t *outOff);
void tb376fc_dp_sample_bgra_hash(
    const uint8_t *base,
    uint64_t byteLen,
    uint32_t strideBytes,
    uint32_t width,
    uint32_t height,
    Tb376fcDpSampleHash *out);

// ============================================================================
// Weak Cross-Track Hooks (Exported by NativeLegacyDisplay)
// ============================================================================
int tb376fc_dpu_cb2_map_ext(uint32_t slot, const uint64_t *pages, uint32_t count);
void tb376fc_disp0_surface_snapshot(uint64_t *outSurfKey, uint32_t outMeta[8]);

// ============================================================================
// XNU Lifecycle & Exported Telemetry Globals (Minimal __DATA footprint)
// ============================================================================
extern volatile int tb376fc_dp_status;
extern volatile uint32_t tb376fc_dp_stage;
extern volatile uint32_t tb376fc_dp_connected;
extern volatile uint32_t tb376fc_dp_link_rate_khz;
extern volatile uint32_t tb376fc_dp_lane_count;
extern volatile uint32_t tb376fc_dp_active_width;
extern volatile uint32_t tb376fc_dp_active_height;
extern volatile uint32_t tb376fc_dp_active_hz;
extern volatile uint32_t tb376fc_dp_ext_flips;
extern volatile uint32_t tb376fc_dp_audio_active;
extern volatile uint32_t tb376fc_dp_irq_hpd_retrains;
extern volatile uint32_t tb376fc_dp_forbidden_rejects;

int tb376fc_dp_altmode_start(void);
void tb376fc_dp_altmode_stop(void);
bool tb376fc_dp_altmode_ensure_registered(void);

// ============================================================================
// External DP S2Idle Sleep/Wake Power-Management State Machine
// ============================================================================
typedef enum {
    TB376FC_DP_PM_DISCONNECTED       = 0,
    TB376FC_DP_PM_ACTIVE             = 1,
    TB376FC_DP_PM_SLEEPING           = 2,
    TB376FC_DP_PM_SUSPENDED_ATTACHED = 3,
    TB376FC_DP_PM_SUSPENDED_UNPLUGGED = 4,
    TB376FC_DP_PM_WAKING             = 5
} Tb376fcDpPmState;

typedef enum {
    TB376FC_DP_PM_ACT_NONE               = 0,
    TB376FC_DP_PM_ACT_SUSPEND            = 1,
    TB376FC_DP_PM_ACT_RESUME             = 2,
    TB376FC_DP_PM_ACT_DISCONNECT_CLEANUP = 3,
    TB376FC_DP_PM_ACT_DEFERRED_CONNECT   = 4
} Tb376fcDpPmAction;

typedef struct {
    Tb376fcDpPmState      state;
    bool                  pmEnabled;
    bool                  extPowerWanted;
    bool                  deferredPlugPending;
    Tb376fcDpAltModeEvent cachedAttachEvt;
    uint32_t              suspendCount;
    uint32_t              resumeCount;
    uint32_t              sleepUnplugCount;
    uint32_t              deferredPlugCount;
    uint32_t              resumeFailCount;
} Tb376fcDpPmContext;

#define TB376FC_DP_PM_WAIT_INDEFINITE UINT32_C(0xFFFFFFFF)

bool tb376fc_dp_pm_resolve_enabled(bool hasArg, uint32_t rawArg, Tb376fcDpStage stage);
void tb376fc_dp_pm_init(Tb376fcDpPmContext *pm, bool enabled);
void tb376fc_dp_pm_note_attach(
    Tb376fcDpPmContext *pm,
    const Tb376fcDpAltModeEvent *evt,
    bool panelPowered);
bool tb376fc_dp_pm_note_disconnect(Tb376fcDpPmContext *pm, bool *outWasSuspended);
void tb376fc_dp_pm_set_ext_power(Tb376fcDpPmContext *pm, bool wantOn);
typedef enum {
    TB376FC_DP_LINK_RECFG_RUN_HW    = 0,
    TB376FC_DP_LINK_RECFG_SIM_OK    = 1,
    TB376FC_DP_LINK_RECFG_NOT_READY = 2
} Tb376fcDpLinkRecfgDecision;

typedef struct {
    bool needExtReconnect;
    bool resumeDpAudio;
    bool disconnectDpAudio;
} Tb376fcDpIrqHpdPostPlan;

bool tb376fc_dp_modes_equal(
    const Tb376fcDpTimingMode *a,
    const Tb376fcDpTimingMode *b);
Tb376fcDpLinkRecfgDecision tb376fc_dp_plan_link_reconfig(
    bool simModeEnabled,
    bool ctrlActive,
    bool evtBusy,
    bool linkTrained,
    bool pmEnabled,
    Tb376fcDpPmState pmState,
    bool hasLinkLock);
void tb376fc_dp_plan_irq_hpd_post(
    int hpdRc,
    bool ctrlActive,
    bool linkTrained,
    bool modeChanged,
    uint32_t dpAudioMode,
    Tb376fcDpIrqHpdPostPlan *outPlan);
bool tb376fc_dp_pm_resume_needs_mode_resync(
    const Tb376fcDpTimingMode *preSleepMode,
    const Tb376fcDpTimingMode *postResumeMode);
bool tb376fc_dp_pm_should_read_mdp_clk(
    bool panelPowered,
    uint32_t s2idleState);
bool tb376fc_dp_pm_is_mdp_clk_awake(const Tb376fcDpMmioOps *mmio);
Tb376fcDpPmAction tb376fc_dp_pm_plan_next(
    const Tb376fcDpPmContext *pm,
    bool panelPowered,
    uint32_t s2idleState,
    bool mdpClkAwake);
uint32_t tb376fc_dp_pm_worker_wait_ms(
    Tb376fcDpPmState state,
    bool panelPowered,
    bool deferredPlugPending);
void tb376fc_dp_pm_notify_display_power(void);
int tb376fc_dp_pm_probe_sink_fast(
    const Tb376fcDpMmioOps *mmio,
    uint8_t *outDpcdRev);
int tb376fc_dp_pm_suspend_hardware(
    Tb376fcDpController *ctrl,
    Tb376fcDpPmContext *pm,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpI2cOps *i2c);
int tb376fc_dp_pm_resume_hardware(
    Tb376fcDpController *ctrl,
    Tb376fcDpPmContext *pm,
    const Tb376fcDpMmioOps *mmio,
    const Tb376fcDpI2cOps *i2c,
    const Tb376fcDpRpmhOps *rpmh,
    uint64_t fbIova,
    uint32_t fbStride,
    bool *outUnpluggedDuringSleep);

extern volatile uint32_t tb376fc_dp_pm_state;
extern volatile uint32_t tb376fc_dp_pm_suspends;
extern volatile uint32_t tb376fc_dp_pm_resumes;
extern volatile uint32_t tb376fc_dp_pm_sleep_unplugs;

// ============================================================================
// DisplayPort Audio ADSP SPF Playback Engine & Isolated IOAudio2Device
//         (100% isolated from built-in AW88461 speaker codec & r04=0xf353 guard!)
// ============================================================================
#define TB376FC_DP_AUD_MODE_OFF                 UINT32_C(0) // Default fail-closed: 0 MMIO/SPF/IOAudio2
#define TB376FC_DP_AUD_MODE_EDID                UINT32_C(1) // Enable when DP active & EDID has audio
#define TB376FC_DP_AUD_MODE_FORCE               UINT32_C(2) // Force-enable even without CEA-861 SAD

// Binary-verified SM8735P ADSP SPF DisplayPort DAI IDs (QRD_tuna1_acdb_cal.acdb, adsp.b39, libar-pal.so)
#define TB376FC_DP_AUD_GPR_HDR_BYTES            UINT32_C(24)
#define TB376FC_DP_AUD_GPR_HDR_WORDS            UINT32_C(6)
#define TB376FC_DP_AUD_GPR_MAX_PAYLOAD          UINT32_C(512)
#define TB376FC_DP_AUD_GPR_DOMAIN_ADSP          UINT8_C(0x02)
#define TB376FC_DP_AUD_GPR_DOMAIN_APPS          UINT8_C(0x03)
#define TB376FC_DP_AUD_GPR_PORT_APM             UINT32_C(0x00000001)
#define TB376FC_DP_AUD_GPR_PORT_PRM             UINT32_C(0x00000002)
#define TB376FC_DP_AUD_GPR_PORT_CLIENT          UINT32_C(0x00002005) // Disjoint from Spk 0x2001 & Mic 0x2002
#define TB376FC_DP_AUD_SMMU_LPASS_SID_MSW       UINT32_C(0x1)
#define TB376FC_DP_AUD_SMMU_LPASS_IOVA_START    UINT32_C(0x80000000)
#define TB376FC_DP_AUD_SMMU_LPASS_IOVA_END      UINT32_C(0xf0000000)

#define TB376FC_DP_AUD_SG_DEV                   UINT32_C(0xb0000093) // Exact ACDB DeviceRX_HDMI_Rx SG
#define TB376FC_DP_AUD_SG_STREAM                UINT32_C(0xb0000193) // Disjoint RX playback stream SG
#define TB376FC_DP_AUD_CONT_DEV                 UINT32_C(0xe00000c2) // Exact ACDB CONT_DEV (POS=4, STACK=0x2000)
#define TB376FC_DP_AUD_CONT_STREAM              UINT32_C(0xe00001c2) // Disjoint Stream GC (POS=1, STACK=0x1000)
#define TB376FC_DP_AUD_MOD_WR_EP                UINT32_C(0x07001000) // MODULE_ID_WR_SHARED_MEM_EP
#define TB376FC_DP_AUD_MOD_PCM_CNV              UINT32_C(0x07001003) // MODULE_ID_PCM_CONVERTER
#define TB376FC_DP_AUD_MOD_DP_SINK              UINT32_C(0x07001069) // MODULE_ID_DISPLAY_PORT_SINK (adsp.b39:0x4f82cc)
#define TB376FC_DP_AUD_IID_WR_EP                UINT32_C(0x00004792)
#define TB376FC_DP_AUD_IID_PCM_CNV              UINT32_C(0x00004795)
#define TB376FC_DP_AUD_IID_DP_SINK              UINT32_C(0x0000434d) // Exact ACDB IID 0x434d

#define TB376FC_DP_AUD_APM_CMD_GRAPH_OPEN       UINT32_C(0x01001000)
#define TB376FC_DP_AUD_APM_CMD_GRAPH_PREPARE    UINT32_C(0x01001001)
#define TB376FC_DP_AUD_APM_CMD_GRAPH_START      UINT32_C(0x01001002)
#define TB376FC_DP_AUD_APM_CMD_GRAPH_STOP       UINT32_C(0x01001003)
#define TB376FC_DP_AUD_APM_CMD_GRAPH_CLOSE      UINT32_C(0x01001004)
#define TB376FC_DP_AUD_APM_CMD_GRAPH_FLUSH      UINT32_C(0x01001005)
#define TB376FC_DP_AUD_APM_CMD_SET_CFG          UINT32_C(0x01001006)
#define TB376FC_DP_AUD_APM_CMD_SHMEM_MAP        UINT32_C(0x0100100c)
#define TB376FC_DP_AUD_APM_CMD_SHMEM_UNMAP      UINT32_C(0x0100100d)
#define TB376FC_DP_AUD_PRM_CMD_REQ_HW_RSC       UINT32_C(0x0100100f)
#define TB376FC_DP_AUD_PRM_CMD_REL_HW_RSC       UINT32_C(0x01001010)
#define TB376FC_DP_AUD_APM_RSP_SHMEM_MAP        UINT32_C(0x02001001)
#define TB376FC_DP_AUD_PRM_RSP_REQ_HW_RSC       UINT32_C(0x02001002)
#define TB376FC_DP_AUD_PRM_RSP_REL_HW_RSC       UINT32_C(0x02001003)
#define TB376FC_DP_AUD_GPR_IBASIC_RSP           UINT32_C(0x02001005)
#define TB376FC_DP_AUD_DATA_CMD_WR_MEDIA_FMT    UINT32_C(0x04001001)
#define TB376FC_DP_AUD_DATA_CMD_WR_BUFFER_V2    UINT32_C(0x0400100a)
#define TB376FC_DP_AUD_DATA_RSP_WR_DONE_V2_A    UINT32_C(0x05001004)
#define TB376FC_DP_AUD_DATA_RSP_WR_DONE_V2_B    UINT32_C(0x05001000)

#define TB376FC_DP_AUD_PARAM_CONT_LIST          UINT32_C(0x08001000)
#define TB376FC_DP_AUD_PARAM_SG_LIST            UINT32_C(0x08001001)
#define TB376FC_DP_AUD_PARAM_MOD_LIST           UINT32_C(0x08001002)
#define TB376FC_DP_AUD_PARAM_MOD_PROP           UINT32_C(0x08001003)
#define TB376FC_DP_AUD_PARAM_MOD_CONN           UINT32_C(0x08001004)
#define TB376FC_DP_AUD_PARAM_SG_ID_LIST         UINT32_C(0x08001005)
#define TB376FC_DP_AUD_PARAM_PCM_OUT_FMT        UINT32_C(0x08001008)
#define TB376FC_DP_AUD_PARAM_HW_EP_MF_CFG       UINT32_C(0x08001017)
#define TB376FC_DP_AUD_PARAM_HW_EP_FRAME_SIZE   UINT32_C(0x08001018)
#define TB376FC_DP_AUD_PARAM_PCM_CNV_CFG        UINT32_C(0x0800101f)
#define TB376FC_DP_AUD_PARAM_DP_INTF_CFG        UINT32_C(0x08001154) // libar-pal.so payloadDpAudioConfig
#define TB376FC_DP_AUD_PRM_RSC_LPASS_CORE       UINT32_C(0x0800102b)
#define TB376FC_DP_AUD_PRM_RSC_HW_CORE          UINT32_C(0x08001032) // PARAM_ID_RSC_HW_CORE fallback (hw_core_id=1)
#define TB376FC_DP_AUD_PRM_RSC_HW_CORE_V2       UINT32_C(0x08001a6e)

// 48 kHz 2-ch stereo S32_LE IOAudio2 ring & 10 ms SPF period constants
// SM8735P XNU free DRAM is 36-bit high RAM (0x8_8000_0000..0x9_f411_0000); LPASS SMMU CB11 maps to 32-bit IOVA!
#define TB376FC_DP_AUD_DMA_PHYS_MASK36          UINT64_C(0x0000000ffffff000)
#define TB376FC_DP_AUD_SAMPLE_RATE_HZ           UINT32_C(48000)
#define TB376FC_DP_AUD_CHANNELS                 UINT32_C(2)
#define TB376FC_DP_AUD_FRAME_BYTES_S32          UINT32_C(8)          // 2 ch * 4 B
#define TB376FC_DP_AUD_PERIOD_FRAMES            UINT32_C(480)        // 10 ms @ 48 kHz
#define TB376FC_DP_AUD_PERIOD_BYTES             UINT32_C(3840)       // 480 * 8 B
#define TB376FC_DP_AUD_DMA_SLOT_STRIDE          UINT32_C(4096)       // 4 KiB-aligned slot
#define TB376FC_DP_AUD_DMA_SLOTS                UINT32_C(16)
#define TB376FC_DP_AUD_DMA_TOTAL_BYTES          UINT32_C(65536)      // 16 * 4096 B
#define TB376FC_DP_AUD_IO_RING_FRAMES           UINT32_C(15360)      // 320 ms ring (exact Speaker parity: 32*480 = 30*512)
#define TB376FC_DP_AUD_IO_RING_BYTES            UINT32_C(122880)     // 15360 * 8 B = exact 30 * 4096 B pages!
#define TB376FC_DP_AUD_OUTPUT_SAFETY_OFFSET     UINT32_C(1440)       // 30 ms safety offset
#define TB376FC_DP_AUD_OUTPUT_LATENCY           UINT32_C(3360)       // 70 ms (60 ms 6-period SPF cushion + 10 ms period)
#define TB376FC_DP_AUD_TARGET_IN_FLIGHT         UINT32_C(6)          // 60 ms cushion

// Persistent OTGR + /private/var/tb376fc_dp_trace.log sub-step IDs for DP Audio diagnostics
// Logged into OTGR DP_STEP (0x0d) with tag = (1<<16) | (0x100 | subStep) -> STEP257..STEP273
#define TB376FC_DP_AUD_TRACE_CONNECT            UINT32_C(1)  // STEP257
#define TB376FC_DP_AUD_TRACE_METACLASS          UINT32_C(2)  // STEP258
#define TB376FC_DP_AUD_TRACE_DEV_START          UINT32_C(3)  // STEP259
#define TB376FC_DP_AUD_TRACE_USER_CLIENT        UINT32_C(4)  // STEP260: a2=(type<<24)|(pid&0xffffff), a3=nameTag
#define TB376FC_DP_AUD_TRACE_START_IO           UINT32_C(5)  // STEP261
#define TB376FC_DP_AUD_TRACE_DMA                UINT32_C(6)  // STEP262
#define TB376FC_DP_AUD_TRACE_SPF_START          UINT32_C(7)  // STEP263
#define TB376FC_DP_AUD_TRACE_STOP_IO            UINT32_C(8)  // STEP264
#define TB376FC_DP_AUD_TRACE_DISCONNECT         UINT32_C(9)  // STEP265
#define TB376FC_DP_AUD_TRACE_MAP_STREAM         UINT32_C(10) // STEP266: _ioa2ClientMemoryForStream_0c914
#define TB376FC_DP_AUD_TRACE_STREAM_ACT         UINT32_C(11) // STEP267: setStreamActive
#define TB376FC_DP_AUD_TRACE_SET_CTRL           UINT32_C(12) // STEP268: setControlValue
#define TB376FC_DP_AUD_TRACE_SET_FMT            UINT32_C(13) // STEP269: _ioa2SetStreamCurrentFormat_0179e
#define TB376FC_DP_AUD_TRACE_SET_RATE           UINT32_C(14) // STEP270: _ioa2SetNominalSampleRate_02615
#define TB376FC_DP_AUD_TRACE_LADDER             UINT32_C(15) // STEP271: one-shot fallback ladder transition
#define TB376FC_DP_AUD_TRACE_RESTART            UINT32_C(16) // STEP272: same-name diff-PID client restart
#define TB376FC_DP_AUD_TRACE_SPK_UC             UINT32_C(17) // STEP273: Speaker newUserClient during DP window

// One-shot runtime property-set fallback ladder (opt-in via tb376fc-dp-aud-ladder=1; fail-closed default 0!)
#define TB376FC_DP_AUD_LADDER_OFF               UINT32_C(0)
#define TB376FC_DP_AUD_LADDER_ON                UINT32_C(1)
// Test-only simulated DP audio connect (opt-in via tb376fc-dp-aud-sim=1; NEVER in prod, fail-closed default 0!)
#define TB376FC_DP_AUD_SIM_OFF                  UINT32_C(0)
#define TB376FC_DP_AUD_SIM_ON                   UINT32_C(1)
#define TB376FC_DP_AUD_SIM_DELAY_MS             UINT32_C(2000)
#define TB376FC_DP_AUD_PROPSET_R2_FULL          UINT32_C(0)  // 'thun'/'hdmi' + IOAV UI/legacy UID -> Device_Thunderbolt_Aspen ('ptbo' + HardwareVolumeControl, default)
#define TB376FC_DP_AUD_PROPSET_SPEAKER_PARITY   UINT32_C(1)  // Instant fallback (tb376fc-dp-aud-propset=1 or ladder): minimal 'hdmi'/'hdmi' -> Device_HDMI_Aspen ('phdm')
#define TB376FC_DP_AUD_CH_LABEL_LEFT            UINT32_C(1)  // kAudioChannelLabel_Left  (24A446 IOAVAudioDriver table[1])
#define TB376FC_DP_AUD_CH_LABEL_RIGHT           UINT32_C(2)  // kAudioChannelLabel_Right (24A446 IOAVAudioDriver table[3])
#define TB376FC_DP_AUD_LADDER_DELAY_MS          UINT32_C(3000)
#define TB376FC_DP_AUD_LADDER_UC_DRAIN_MS       UINT32_C(2000)
#define TB376FC_DP_AUD_LADDER_SETTLE_MS         UINT32_C(500)
#define TB376FC_DP_AUD_LADDER_PHASE_START       UINT32_C(0)
#define TB376FC_DP_AUD_LADDER_PHASE_REPUBLISHED UINT32_C(1)
#define TB376FC_DP_AUD_LADDER_PHASE_SKIPPED     UINT32_C(2)
#define TB376FC_DP_AUD_LADDER_PHASE_FAILED      UINT32_C(3)
#define TB376FC_DP_AUD_TRANSPORT_DPRT           UINT32_C(0x64707274) // 'dprt' -> VirtualAudio Device_HDMI_Aspen ('pdsp', unroutable on J820)
#define TB376FC_DP_AUD_TERMINAL_DPRT            UINT32_C(0x64707274) // 'dprt'
#define TB376FC_DP_AUD_TRANSPORT_HDMI           UINT32_C(0x68646d69) // 'hdmi' -> VirtualAudio Device_HDMI_Aspen ('phdm' / HDMIOutput, NullVolumeControl)
#define TB376FC_DP_AUD_TRANSPORT_THUNDERBOLT    UINT32_C(0x7468756e) // 'thun' -> VirtualAudio Device_Thunderbolt_Aspen ('ptbo' / Thunderbolt Output + HardwareVolumeControl)
#define TB376FC_DP_AUD_TERMINAL_HDMI            UINT32_C(0x68646d69) // 'hdmi' (kAudioStreamTerminalTypeHDMI)
#define TB376FC_DP_AUD_CLOCK_DOMAIN             UINT32_C(2)          // Disjoint from Speaker domain 1
#define TB376FC_DP_AUD_RATE_48K_Q32_32          UINT64_C(0x0000bb8000000000)
#define TB376FC_DP_AUD_RATE_48K_IEEE_F64        UINT64_C(0x40e7700000000000)
#define TB376FC_DP_AUD_VOL_MIN_DB_Q32_32        UINT64_C(0xffffffc400000000) // -60.0 dB Q32.32
#define TB376FC_DP_AUD_VOL_STEP_DB_Q32_32       UINT64_C(0x000000009999999a) // +0.6 dB/step

typedef struct {
    uint8_t  version;
    uint8_t  hdr_words;
    uint8_t  dst_domain;
    uint8_t  src_domain;
    uint32_t pkt_bytes;
    uint32_t src_port;
    uint32_t dst_port;
    uint32_t token;
    uint32_t opcode;
} Tb376fcDpAudGprHdr;

typedef struct {
    void *ctx;
    bool (*isReady)(void *ctx);
    int (*sendGpr)(void *ctx, const void *pkt, uint32_t len);
    int (*recvGpr)(void *ctx, void *outBuf, uint32_t outCap, uint32_t *outLen);
    int (*rpmhHold)(void *ctx, bool hold);
    int (*dpLinkEnable)(void *ctx, bool enable, uint8_t bps);
    void (*udelay)(void *ctx, uint32_t us);
} Tb376fcDpAudSpfOps;

typedef enum {
    TB376FC_DP_AUD_SPF_IDLE    = 0,
    TB376FC_DP_AUD_SPF_MAPPED  = 1,
    TB376FC_DP_AUD_SPF_OPENED  = 2,
    TB376FC_DP_AUD_SPF_STARTED = 3
} Tb376fcDpAudSpfState;

typedef struct {
    Tb376fcDpAudSpfState state;
    Tb376fcDpAudSpfOps   ops;
    uint32_t             dmaIova32;
    uint32_t             dmaBytes;
    uint32_t             memMapHandle;
    uint32_t             nextToken;
    uint8_t              bps;              // 24 (default Tuna QRD) or 16 (CEA-861 fallback)
    uint8_t              lastFailStep;     // 0=none, 1=rpmh, 2=prm, 3=shmem, 4=openDev, 5=openStr, 6=setCfg, 7=prep, 8=link, 9=start
    bool                 prmCoreHeld;
    bool                 prmUsedHwCoreFallback;
    bool                 prmHwCore2Held;
    bool                 rpmhHeld;
    bool                 dpLinkAudOn;
    uint32_t             txPkts;
    uint32_t             rxPkts;
    uint32_t             submittedBuffers;
    uint32_t             completedBuffers;
    uint32_t             lastRxOpcode;
    uint32_t             lastRxStatus;
    uint32_t             lastDoneToken;
    uint32_t             lastDoneStatus;
} Tb376fcDpAudSpfSession;

uint32_t tb376fc_dp_audio_resolve_mode(bool hasArg, uint32_t rawArg);
uint32_t tb376fc_dp_audio_resolve_ladder_mode(bool hasArg, uint32_t rawArg);
uint32_t tb376fc_dp_audio_resolve_sim_mode(bool hasArg, uint32_t rawArg);
uint32_t tb376fc_dp_audio_resolve_propset(bool hasArg, uint32_t rawArg);
void     tb376fc_dp_audio_fill_sim_edid(Tb376fcDpEdidInfo *outEdid);
uint32_t tb376fc_dp_audio_pack_name_tag(const char *procName);
bool     tb376fc_dp_audio_is_client_restart(
    uint32_t firstPid,
    const char *firstName,
    uint32_t curPid,
    const char *curName);
bool     tb376fc_dp_audio_should_ladder_fallback(
    uint32_t ladderMode,
    bool attempted,
    bool restartDetected,
    uint32_t ucSeenCount,
    uint32_t mapStreamCount,
    uint64_t nowTicks,
    uint64_t firstUcTicks,
    uint64_t delayTicks,
    bool ioOrToneBusy);
bool     tb376fc_dp_audio_should_poll_ladder_timer(
    bool suspended,
    uint32_t ladderMode,
    bool attempted,
    bool restartDetected,
    uint32_t ucSeenCount,
    uint32_t mapStreamCount);
typedef struct {
    uint32_t propSet;
    uint32_t transportType;
    uint32_t terminalType;
    uint32_t allowsAutoRoute;
    uint32_t outputChCount;
    uint32_t outputChLabels[2];
    bool     wantsOutputTrap;
    bool     wantsInputTrap;
    bool     publishCustomPropInfo;
    bool     publishParrotProp;
    bool     publishUiSupported;
    bool     publishLegacyUidList;
} Tb376fcDpAudPropPolicy;

void     tb376fc_dp_audio_get_prop_policy(
    uint32_t propSet,
    Tb376fcDpAudPropPolicy *outPolicy);
uint8_t  tb376fc_dp_audio_select_bps(bool hasArg, uint32_t rawArg, uint8_t edidBitDepthMask);
bool     tb376fc_dp_audio_plan_resume_reanchor(
    bool engineWanted,
    uint64_t *ioSeed,
    uint64_t *ioAnchorTicks,
    uint64_t *ioReadCursor,
    uint64_t nowTicks);
uint32_t tb376fc_dp_audio_vol_pct_to_q15(uint32_t volPct, bool muted);
void tb376fc_dp_audio_mix_s32_period(
    const void *srcRing,
    uint32_t ringFrames,
    uint64_t readCursor,
    bool srcIsS16,
    uint32_t volPct,
    bool muted,
    int32_t *outStereoS32,
    uint32_t frames,
    uint32_t *outNonZeroFrames);

int tb376fc_dp_audio_gpr_encode(
    const Tb376fcDpAudGprHdr *hdr,
    const void *payload,
    uint32_t payloadLen,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outTotal);
int tb376fc_dp_audio_gpr_decode(
    const void *pkt,
    size_t pktLen,
    Tb376fcDpAudGprHdr *outHdr,
    const uint8_t **outPayload,
    uint32_t *outPayloadLen);

int tb376fc_dp_audio_build_prm_core(
    uint32_t paramId,
    uint32_t token,
    bool enable,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen);
int tb376fc_dp_audio_build_prm_hw_core(
    uint32_t hwCoreId,
    uint32_t token,
    bool enable,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen);
int tb376fc_dp_audio_build_shmem_map(
    uint32_t token,
    uint32_t iova32,
    uint32_t sizeBytes,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen);
int tb376fc_dp_audio_build_shmem_unmap(
    uint32_t token,
    uint32_t memMapHandle,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen);
int tb376fc_dp_audio_build_graph_open_dev(
    uint32_t token,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen);
int tb376fc_dp_audio_build_graph_open_stream(
    uint32_t token,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen);
int tb376fc_dp_audio_build_set_cfg(
    uint32_t token,
    uint8_t bps,
    uint8_t channelAlloc,
    uint32_t mstIdx,
    uint32_t dptxIdx,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen);
int tb376fc_dp_audio_build_wr_ep_set_cfg(
    uint32_t token,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen);
int tb376fc_dp_audio_build_graph_cmd(
    uint32_t token,
    uint32_t opcode,
    bool bothSubgraphs,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen);
int tb376fc_dp_audio_build_wr_media_fmt(
    uint32_t token,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen);
int tb376fc_dp_audio_build_wr_data_v2(
    uint32_t token,
    uint32_t memMapHandle,
    uint32_t offsetBytes,
    uint32_t sizeBytes,
    uint8_t *outBuf,
    size_t outCap,
    uint32_t *outLen);

void tb376fc_dp_audio_spf_init(
    Tb376fcDpAudSpfSession *sess,
    const Tb376fcDpAudSpfOps *ops,
    uint32_t dmaIova32,
    uint32_t dmaBytes,
    uint8_t bps);
int tb376fc_dp_audio_spf_start(
    Tb376fcDpAudSpfSession *sess,
    uint32_t maxPolls,
    uint32_t pollDelayUs);
int tb376fc_dp_audio_spf_submit_period(
    Tb376fcDpAudSpfSession *sess,
    uint32_t offsetBytes,
    uint32_t sizeBytes,
    uint32_t *outToken);
int tb376fc_dp_audio_spf_prime_silent(
    Tb376fcDpAudSpfSession *sess,
    uint8_t *dmaVa,
    uint32_t dmaSlots,
    uint32_t slotStride,
    uint32_t periodBytes,
    uint32_t targetInFlight,
    uint32_t *ioNextSlot,
    void (*cacheClean)(void *ctx, const void *va, size_t bytes),
    void *cacheCtx,
    uint32_t *outSubmitted);
int tb376fc_dp_audio_spf_poll_done(
    Tb376fcDpAudSpfSession *sess,
    uint32_t *outDoneDelta);
int tb376fc_dp_audio_spf_stop_and_close(
    Tb376fcDpAudSpfSession *sess,
    uint32_t maxPolls,
    uint32_t pollDelayUs);

// XNU Runtime integration hooks (implemented in Tb376fcDpAudio.cpp; no-op when tb376fc-dp-audio=0)
typedef int (*Tb376fcDpLinkAudioCb)(void *ctx, bool enable, uint8_t bps);
void tb376fc_dp_audio_on_dp_connect(
    void *providerService,
    const Tb376fcDpEdidInfo *edid,
    Tb376fcDpLinkAudioCb linkCb,
    void *linkCtx);
void tb376fc_dp_audio_on_dp_suspend(void);
void tb376fc_dp_audio_on_dp_resume(
    Tb376fcDpLinkAudioCb linkCb,
    void *linkCtx);
void tb376fc_dp_audio_on_dp_disconnect(void);
void tb376fc_dp_audio_note_speaker_uc(
    uint32_t type,
    int rc,
    int pid,
    const char *procName);
bool tb376fc_dp_audio_ensure_metaclass(void);
void tb376fc_dp_altmode_trace_dp_audio(
    uint32_t subStep,
    int rc,
    uint32_t a2,
    uint32_t a3,
    bool persistVfs);
bool tb376fc_dp_altmode_resolve_otg_host_trace_opt_in(
    bool hasOtgHost,
    uint32_t otgHostVal,
    bool hasUsbOtgHost,
    uint32_t usbOtgHostVal);

extern volatile uint32_t tb376fc_dp_audio_mode;
extern volatile uint32_t tb376fc_dp_audio_streaming;
extern volatile uint64_t tb376fc_dp_audio_frames_tx;

#ifdef __cplusplus
}
#endif

#endif // TB376FC_DP_ALTMODE_H
