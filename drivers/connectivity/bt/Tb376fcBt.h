// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// Self-contained QUPv3_2 SE6 HSUART (0x00898000, INTID 493, 36-bit SID 0x423)
// + Qualcomm WCN7750 ("Orne") Bluetooth Controller & Firmware Loader
//
// Hardware constants verified against TB376FC silicon captures:
//   - analysis/runtime/root-capture/running.dts (qupv3_2@8c0000, qupv3_se14_4uart@898000, bt_tuna, pm8550vs@6)
//   - board runtime captures: {cmd-db.txt,clk-summary.txt,regulator-summary.txt,gpio-debug.txt,proc-interrupts.txt,wcn7750-and-bt.txt}
//   - backup/device/lun4_vendor_boot_b.img (gcc-tuna.ko, spmi-pmic-arb.ko, msm_geni_serial.ko)
//   - firmware bundle: bluetooth/{ornbtfw10.tlv,ornbtfw10.mbn,ornbtfw10.ver,ornnv10.bin}
//   - drivers/input/keys/Tb376fcSpmiKeys.h (SM8735 SPMI v7.0.2 observer conventions)
#ifndef TB376FC_ORNE_BT_H
#define TB376FC_ORNE_BT_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

// ===========================================================================
// Error / Status Codes
// ===========================================================================
enum {
    TB376FC_BT_OK                      = 0,
    TB376FC_BT_ERR_ARG                 = -1,
    TB376FC_BT_ERR_DISABLED            = -2,
    TB376FC_BT_ERR_READONLY_VIOLATION  = -3,
    TB376FC_BT_ERR_MMIO                = -4,
    TB376FC_BT_ERR_FORBIDDEN_PHYS      = -5,
    TB376FC_BT_ERR_CLOCKS_OFF          = -6,
    TB376FC_BT_ERR_BAD_PROTOCOL        = -7,
    TB376FC_BT_ERR_SMMU_FAULT          = -8,
    TB376FC_BT_ERR_SMMU_PTE            = -9,
    TB376FC_BT_ERR_SPMI_VERSION        = -10,
    TB376FC_BT_ERR_SPMI_APID           = -11,
    TB376FC_BT_ERR_SPMI_IO             = -12,
    TB376FC_BT_ERR_RPMH                = -13,
    TB376FC_BT_ERR_TIMEOUT             = -14,
    TB376FC_BT_ERR_UART_IO             = -15,
    TB376FC_BT_ERR_BAUD_UNSUPPORTED    = -16,
    TB376FC_BT_ERR_FW_FORMAT           = -17,
    TB376FC_BT_ERR_FW_SHA256           = -18,
    TB376FC_BT_ERR_FW_TRUNCATED        = -19,
    TB376FC_BT_ERR_FW_MISMATCH         = -20,
    TB376FC_BT_ERR_HCI_PROTO           = -21,
    TB376FC_BT_ERR_HCI_STATUS          = -22,
    TB376FC_BT_ERR_OVERFLOW            = -23,
    TB376FC_BT_ERR_STATE               = -24,
    TB376FC_BT_ERR_EDL_RESET           = -25,
    TB376FC_BT_ERR_BUSY                = -26
};

// Driver operating modes (fail-closed OFF default; RO probe takes strict precedence)
enum {
    TB376FC_BT_MODE_OFF    = 0U,
    TB376FC_BT_MODE_PROBE  = 1U,
    TB376FC_BT_MODE_ACTIVE = 2U
};

// ===========================================================================
// Hard Silicon Safety Boundaries (SM8735P reserved DRAM & 36-bit DMA limits)
// ===========================================================================
#define TB376FC_BT_DISP_RDUMP_BEGIN          UINT64_C(0xfc800000)
#define TB376FC_BT_DISP_RDUMP_END            UINT64_C(0xfd000000)
#define TB376FC_BT_HIGH_DRAM_RSVD_BEGIN      UINT64_C(0x9f4110000)
#define TB376FC_BT_HIGH_DRAM_RSVD_END        UINT64_C(0xa00000000)
#define TB376FC_BT_M6_HIGH_DRAM_BEGIN        UINT64_C(0x8c0004000)
#define TB376FC_BT_M6_HIGH_DRAM_END          UINT64_C(0x9c0004000)
#define TB376FC_BT_DMA_ADDR_BITS             UINT32_C(36)
#define TB376FC_BT_DMA_PHYS_MASK             UINT64_C(0x0000000fffffffff)

// ===========================================================================
// SM8735 QUPv3_2 Wrapper & SE6 4-Wire HSUART (running.dts)
// ===========================================================================
#define TB376FC_BT_QUP2_WRAPPER_BASE         UINT64_C(0x008c0000)
#define TB376FC_BT_QUP2_WRAPPER_SIZE         UINT64_C(0x00002000)
#define TB376FC_BT_QUP2_SE6_BASE             UINT64_C(0x00898000)
#define TB376FC_BT_QUP2_SE6_SIZE             UINT64_C(0x00004000)
#define TB376FC_BT_QUP2_GIC_SPI              UINT32_C(0x1cd)  // 461
#define TB376FC_BT_QUP2_GIC_INTID            (TB376FC_BT_QUP2_GIC_SPI + 32U)  // 493
#define TB376FC_BT_WAKEUP_BYTE               UINT8_C(0xfd)    // qcom,wakeup-byte (Qualcomm IBS)

// QUPv3 Wrapper register
#define TB376FC_BT_QUPV3_HW_VER_REG          UINT32_C(0x0004)

// GENI SE Common + UART Register Map (offsets from TB376FC_BT_QUP2_SE6_BASE)
#define TB376FC_GENI_FORCE_DEFAULT_REG       UINT32_C(0x0020)
#define TB376FC_GENI_OUTPUT_CTRL             UINT32_C(0x0024)
#define TB376FC_SE_GENI_CGC_CTRL             UINT32_C(0x0028)
#define TB376FC_SE_GENI_STATUS               UINT32_C(0x0040)
#define TB376FC_GENI_SER_M_CLK_CFG           UINT32_C(0x0048)
#define TB376FC_GENI_SER_S_CLK_CFG           UINT32_C(0x004c)
#define TB376FC_GENI_IF_DISABLE_RO           UINT32_C(0x0064)
#define TB376FC_GENI_FW_REVISION_RO          UINT32_C(0x0068)
#define TB376FC_SE_GENI_CLK_SEL              UINT32_C(0x007c)
#define TB376FC_SE_UART_LOOPBACK_CFG         UINT32_C(0x022c)
#define TB376FC_SE_GENI_BYTE_GRAN            UINT32_C(0x0254)
#define TB376FC_SE_GENI_DMA_MODE_EN          UINT32_C(0x0258)
#define TB376FC_SE_UART_TX_TRANS_CFG         UINT32_C(0x025c)
#define TB376FC_SE_GENI_TX_PACKING_CFG0      UINT32_C(0x0260)
#define TB376FC_SE_GENI_TX_PACKING_CFG1      UINT32_C(0x0264)
#define TB376FC_SE_UART_TX_WORD_LEN          UINT32_C(0x0268)
#define TB376FC_SE_UART_TX_STOP_BIT_LEN      UINT32_C(0x026c)
#define TB376FC_SE_UART_TX_TRANS_LEN         UINT32_C(0x0270)
#define TB376FC_SE_UART_RX_TRANS_CFG         UINT32_C(0x0280)
#define TB376FC_SE_GENI_RX_PACKING_CFG0      UINT32_C(0x0284)
#define TB376FC_SE_GENI_RX_PACKING_CFG1      UINT32_C(0x0288)
#define TB376FC_SE_UART_RX_WORD_LEN          UINT32_C(0x028c)
#define TB376FC_SE_UART_RX_STALE_CNT         UINT32_C(0x0294)
#define TB376FC_SE_UART_TX_PARITY_CFG        UINT32_C(0x02a4)
#define TB376FC_SE_UART_RX_PARITY_CFG        UINT32_C(0x02a8)
#define TB376FC_SE_UART_MANUAL_RFR           UINT32_C(0x02ac)
#define TB376FC_SE_GENI_M_CMD0               UINT32_C(0x0600)
#define TB376FC_SE_GENI_M_CMD_CTRL_REG       UINT32_C(0x0604)
#define TB376FC_SE_GENI_M_IRQ_STATUS         UINT32_C(0x0610)
#define TB376FC_SE_GENI_M_IRQ_EN             UINT32_C(0x0614)
#define TB376FC_SE_GENI_M_IRQ_CLEAR          UINT32_C(0x0618)
#define TB376FC_SE_GENI_M_IRQ_EN_SET         UINT32_C(0x061c)
#define TB376FC_SE_GENI_M_IRQ_EN_CLEAR       UINT32_C(0x0620)
#define TB376FC_SE_GENI_S_CMD0               UINT32_C(0x0630)
#define TB376FC_SE_GENI_S_CMD_CTRL_REG       UINT32_C(0x0634)
#define TB376FC_SE_GENI_S_IRQ_STATUS         UINT32_C(0x0640)
#define TB376FC_SE_GENI_S_IRQ_EN             UINT32_C(0x0644)
#define TB376FC_SE_GENI_S_IRQ_CLEAR          UINT32_C(0x0648)
#define TB376FC_SE_GENI_S_IRQ_EN_SET         UINT32_C(0x064c)
#define TB376FC_SE_GENI_S_IRQ_EN_CLEAR       UINT32_C(0x0650)
#define TB376FC_SE_GENI_TX_FIFOn             UINT32_C(0x0700)
#define TB376FC_SE_GENI_RX_FIFOn             UINT32_C(0x0780)
#define TB376FC_SE_GENI_TX_FIFO_STATUS       UINT32_C(0x0800)
#define TB376FC_SE_GENI_RX_FIFO_STATUS       UINT32_C(0x0804)
#define TB376FC_SE_GENI_TX_WATERMARK_REG     UINT32_C(0x080c)
#define TB376FC_SE_GENI_RX_WATERMARK_REG     UINT32_C(0x0810)
#define TB376FC_SE_GENI_RX_RFR_WATERMARK_REG UINT32_C(0x0814)
#define TB376FC_SE_DMA_TX_IRQ_STAT           UINT32_C(0x0c40)
#define TB376FC_SE_DMA_TX_IRQ_CLR            UINT32_C(0x0c44)
#define TB376FC_SE_DMA_RX_IRQ_STAT           UINT32_C(0x0d40)
#define TB376FC_SE_DMA_RX_IRQ_CLR            UINT32_C(0x0d44)
#define TB376FC_SE_GSI_EVENT_EN              UINT32_C(0x0e18)
#define TB376FC_SE_IRQ_EN                    UINT32_C(0x0e1c)
#define TB376FC_SE_HW_PARAM_0                UINT32_C(0x0e24)
#define TB376FC_SE_HW_PARAM_1                UINT32_C(0x0e28)
#define TB376FC_SE_DMA_GENERAL_CFG           UINT32_C(0x0e30)

// GENI protocol & field bits
#define TB376FC_GENI_PROTO_UART              UINT32_C(2)
#define TB376FC_GENI_FW_PROTO_SHIFT          8U
#define TB376FC_GENI_FW_PROTO_MASK           UINT32_C(0xff)
#define TB376FC_GENI_FIFO_IF_DISABLE         (UINT32_C(1) << 0)
#define TB376FC_GENI_FORCE_DEFAULT           (UINT32_C(1) << 0)
#define TB376FC_GENI_DEFAULT_CGC_EN          UINT32_C(0x7f)
#define TB376FC_GENI_DEFAULT_IO_OUTPUT_CTRL  UINT32_C(0x7f)
#define TB376FC_GENI_SER_CLK_EN              (UINT32_C(1) << 0)
#define TB376FC_GENI_CLK_DIV_SHIFT           4U
#define TB376FC_GENI_CLK_DIV_MASK            UINT32_C(0xfff)
#define TB376FC_GENI_DMA_MODE_EN_BIT         (UINT32_C(1) << 0)
#define TB376FC_GENI_STATUS_M_ACTIVE         (UINT32_C(1) << 0)
#define TB376FC_GENI_STATUS_S_ACTIVE         (UINT32_C(1) << 12)
#define TB376FC_GENI_DMA_CGC_DEFAULT         UINT32_C(0x0f)

// UART-specific configuration bits
#define TB376FC_UART_TX_CTS_DISABLE          (UINT32_C(1) << 1)   // 0 = honor CTS (4-wire HW flow control)
#define TB376FC_UART_TX_STOP_BIT_1           UINT32_C(0)
#define TB376FC_UART_WORD_LEN_8              UINT32_C(8)
#define TB376FC_UART_RFR_HIGH                (UINT32_C(1) << 31)   // RFR_N_ASSERT (stop peer TX)
#define TB376FC_UART_RFR_READY               (UINT32_C(1) << 1)   // RFR_N_NOT_READY
#define TB376FC_UART_M_CMD_START_TX          (UINT32_C(1) << 27)
#define TB376FC_UART_S_CMD_START_READ        (UINT32_C(1) << 27)
#define TB376FC_GENI_CMD_CANCEL              (UINT32_C(1) << 2)
#define TB376FC_GENI_CMD_ABORT               (UINT32_C(1) << 1)
#define TB376FC_GENI_M_CMD_DONE              (UINT32_C(1) << 0)
#define TB376FC_GENI_M_CMD_CANCEL_DONE       (UINT32_C(1) << 4)
#define TB376FC_GENI_M_CMD_ABORT_DONE        (UINT32_C(1) << 5)
#define TB376FC_GENI_M_TX_FIFO_WM            (UINT32_C(1) << 30)
#define TB376FC_GENI_S_CMD_CANCEL_DONE       (UINT32_C(1) << 4)
#define TB376FC_GENI_S_CMD_ABORT_DONE        (UINT32_C(1) << 5)
#define TB376FC_GENI_S_RX_FIFO_WM            (UINT32_C(1) << 26)
#define TB376FC_GENI_S_RX_FIFO_LAST          (UINT32_C(1) << 27)
#define TB376FC_GENI_RX_FIFO_WC_MASK         UINT32_C(0x1ffffff)
#define TB376FC_GENI_RX_LAST_BIT             (UINT32_C(1) << 31)
#define TB376FC_GENI_RX_LAST_VALID_SHIFT     28U
#define TB376FC_GENI_RX_LAST_VALID_MASK      UINT32_C(0x7)
#define TB376FC_GENI_UART_OVERSAMPLING       UINT32_C(16)
#define TB376FC_GENI_UART_STALE_TIMEOUT      UINT32_C(0x10)       // 16 bit-times (~1.6 chars)
#define TB376FC_GENI_UART_PACK_4X8_CFG0      UINT32_C(0x0004380e) // 4x 8-bit LSB-first packing vectors (v0=0x00e, v1=0x10e<<10)
#define TB376FC_GENI_UART_PACK_4X8_CFG1      UINT32_C(0x000c3e0e) // 4x 8-bit LSB-first packing vectors (v2=0x20e, v3=0x30f<<10|STOP)

// ===========================================================================
// SM8735 GCC QUPv3_2 SE6 Clock Registers (verified from gcc-tuna.ko)
// ===========================================================================
#define TB376FC_BT_GCC_BASE                  UINT64_C(0x00100000)
#define TB376FC_BT_GCC_SIZE                  UINT64_C(0x00080000)
#define TB376FC_GCC_APCS_CLK_ENA_VOTE_2      UINT32_C(0x52010)
#define TB376FC_GCC_QUP2_VOTE_CORE           (UINT32_C(1) << 0)   // 0x001 -> CBCR 0x23160
#define TB376FC_GCC_QUP2_VOTE_S_AHB          (UINT32_C(1) << 1)   // 0x002 -> CBCR 0x2315c
#define TB376FC_GCC_QUP2_VOTE_M_AHB          (UINT32_C(1) << 2)   // 0x004 -> CBCR 0x23158
#define TB376FC_GCC_QUP2_VOTE_CORE_2X        (UINT32_C(1) << 3)   // 0x008 -> CBCR 0x23174
#define TB376FC_GCC_QUP2_VOTE_SE6            (UINT32_C(1) << 10)  // 0x400 -> CBCR 0x1e76c
#define TB376FC_GCC_QUP2_VOTE_ALL_BT         (TB376FC_GCC_QUP2_VOTE_CORE |    \
                                              TB376FC_GCC_QUP2_VOTE_S_AHB |   \
                                              TB376FC_GCC_QUP2_VOTE_M_AHB |   \
                                              TB376FC_GCC_QUP2_VOTE_CORE_2X | \
                                              TB376FC_GCC_QUP2_VOTE_SE6)

#define TB376FC_GCC_QUP2_M_AHB_CBCR          UINT32_C(0x23158)
#define TB376FC_GCC_QUP2_S_AHB_CBCR          UINT32_C(0x2315c)
#define TB376FC_GCC_QUP2_CORE_CBCR           UINT32_C(0x23160)
#define TB376FC_GCC_QUP2_CORE_2X_CBCR        UINT32_C(0x23174)
#define TB376FC_GCC_QUP2_SE6_CBCR            UINT32_C(0x1e76c)
#define TB376FC_GCC_QUP2_SE6_CMD_RCGR        UINT32_C(0x1e77c)
#define TB376FC_GCC_QUP2_SE6_CFG_RCGR        UINT32_C(0x1e780)
#define TB376FC_GCC_QUP2_SE6_M_REG           UINT32_C(0x1e784)
#define TB376FC_GCC_QUP2_SE6_N_REG           UINT32_C(0x1e788)
#define TB376FC_GCC_QUP2_SE6_D_REG           UINT32_C(0x1e78c)

#define TB376FC_GCC_CBCR_CLK_ENABLE          (UINT32_C(1) << 0)
#define TB376FC_GCC_CBCR_CLK_OFF             (UINT32_C(1) << 31)
#define TB376FC_GCC_RCG_CMD_UPDATE           (UINT32_C(1) << 0)
#define TB376FC_GCC_RCG_CMD_ROOT_OFF         (UINT32_C(1) << 31)
#define TB376FC_GCC_RCG_CFG_MODE_DUAL_EDGE   (UINT32_C(2) << 12)
#define TB376FC_GCC_RCG_CFG_SRC_SHIFT        8U
#define TB376FC_GCC_RCG_SRC_SEL_XO           UINT32_C(0)  // bi_tcxo 19.2 MHz
#define TB376FC_GCC_RCG_SRC_SEL_GPLL0        UINT32_C(1)  // gcc_gpll0 600 MHz
#define TB376FC_GCC_RCG_SRC_SEL_GPLL0_EVEN   UINT32_C(6)  // gcc_gpll0_out_even 300 MHz (gcc-tuna.ko parent_map)

// ===========================================================================
// SM8735 Apps RSC drv@2 RPMh TCS & cmd-db Addresses (cmd-db.txt)
// ===========================================================================
#define TB376FC_BT_RPMH_RSC_BASE             UINT64_C(0x17a20000)
#define TB376FC_BT_RPMH_RSC_SIZE             UINT64_C(0x00010000)
#define TB376FC_BT_RPMH_TCS_OFFSET           UINT32_C(0x00000d00)
#define TB376FC_BT_RPMH_TCS_DISTANCE         UINT32_C(0x000002a0)
#define TB376FC_BT_RPMH_ACTIVE_TCS_COUNT     UINT32_C(2)
#define TB376FC_BT_RPMH_MSGID_WRITE_WAIT     UINT32_C(0x00010108)
#define TB376FC_BT_RPMH_MSGID_WRITE_FIRE     UINT32_C(0x00010008)
#define TB376FC_BT_RPMH_TCS_CTRL_SYNC        (UINT32_C(1) << 16)
#define TB376FC_BT_RPMH_TCS_CTRL_TRIGGER     (UINT32_C(1) << 24)

// Verified SM8735 cmd-db BCM addresses
#define TB376FC_BT_RPMH_BCM_QUP2             UINT32_C(0x00050048)
#define TB376FC_BT_RPMH_BCM_CN0              UINT32_C(0x00050030)
#define TB376FC_BT_RPMH_BCM_SN0              UINT32_C(0x00050010)
#define TB376FC_BT_RPMH_BCM_DATA_QUP2_ACTIVE UINT32_C(0x627d89f6)
#define TB376FC_BT_RPMH_BCM_DATA_CN0_ACTIVE  UINT32_C(0x20000001)
#define TB376FC_BT_RPMH_BCM_DATA_SN0_ACTIVE  UINT32_C(0x62204aaf)

// Verified SM8735 cmd-db WCN/BT VRM base addresses (+0x0 voltage_mv, +0x4 enable, +0x8 mode)
#define TB376FC_BT_VRM_REG_VOLTAGE           UINT32_C(0x00)
#define TB376FC_BT_VRM_REG_ENABLE            UINT32_C(0x04)
#define TB376FC_BT_VRM_REG_MODE              UINT32_C(0x08)
#define TB376FC_BT_VRM_MODE_AUTO             UINT32_C(0x06)  // RPMH_REGULATOR_MODE_AUTO
#define TB376FC_BT_VRM_MODE_HPM              UINT32_C(0x07)  // RPMH_REGULATOR_MODE_HPM

#define TB376FC_BT_VRM_ADDR_SMPB1            UINT32_C(0x00040000)  // pmxr2230_s1 (bt-vdd-rfa1, 1840 mV)
#define TB376FC_BT_VRM_ADDR_SMPB2            UINT32_C(0x00040100)  // pmxr2230_s2 (bt-vdd-rfa2, 1240 mV)
#define TB376FC_BT_VRM_ADDR_SMPB3            UINT32_C(0x00040200)  // pmxr2230_s3 (bt-vdd-rfa-0p8/dig/rfacmn/aon, 900 mV)
#define TB376FC_BT_VRM_ADDR_SMPG1            UINT32_C(0x00043f00)  // pm_v6g_s1   (bt-vdd-ipa-2p2, 2156 mV)
#define TB376FC_BT_VRM_ADDR_LDOG2            UINT32_C(0x00041300)  // pm_v6g_l2   (wcn-vdd-1.2-io, 1200 mV)
#define TB376FC_BT_VRM_ADDR_LDOG3            UINT32_C(0x00041f00)  // pm_v6g_l3   (bt-vdd-io, 1800 mV)
#define TB376FC_BT_VRM_ADDR_RFCLKA1          UINT32_C(0x00045000)  // rf_clk1     (bt_rf_clk1, 76.8 MHz)

#define TB376FC_BT_VRM_MV_SMPB1              UINT32_C(1900)
#define TB376FC_BT_VRM_MV_SMPB2              UINT32_C(1330)
#define TB376FC_BT_VRM_MV_SMPB3              UINT32_C(900)
#define TB376FC_BT_VRM_MV_SMPG1              UINT32_C(2200)
#define TB376FC_BT_VRM_MV_LDOG2              UINT32_C(1200)
#define TB376FC_BT_VRM_MV_LDOG3              UINT32_C(1800)

// ===========================================================================
// SM8735 APPS_SMMU (0x15000000, 36-bit SID 0x423, reserved bank 4)
// ===========================================================================
#define TB376FC_BT_APPS_SMMU_BASE            UINT64_C(0x15000000)
#define TB376FC_BT_APPS_SMMU_SIZE            UINT64_C(0x00100000)
#define TB376FC_BT_SMMU_SID_QUP2             UINT32_C(0x423)
#define TB376FC_BT_SMMU_SID_GPI2             UINT32_C(0x436)
#define TB376FC_BT_SMMU_RESERVED_BANK        UINT32_C(4)
#define TB376FC_BT_SMMU_GR0_sCR0             UINT32_C(0x000)
#define TB376FC_BT_SMMU_GR0_IDR0             UINT32_C(0x020)
#define TB376FC_BT_SMMU_GR0_IDR1             UINT32_C(0x024)
#define TB376FC_BT_SMMU_GR0_IDR2             UINT32_C(0x028)
#define TB376FC_BT_SMMU_GR0_sGFSR            UINT32_C(0x048)
#define TB376FC_BT_SMMU_GR0_SMR_BASE         UINT32_C(0x800)
#define TB376FC_BT_SMMU_GR0_S2CR_BASE        UINT32_C(0xc00)
#define TB376FC_BT_SMMU_GR1_CBAR_BASE        UINT32_C(0x000)
#define TB376FC_BT_SMMU_GR1_CBA2R_BASE       UINT32_C(0x800)
#define TB376FC_BT_SMMU_CB_SCTLR_OFF         UINT32_C(0x000)
#define TB376FC_BT_SMMU_CB_FSR_OFF           UINT32_C(0x058)
#define TB376FC_BT_SMMU_CB_FAR_LO_OFF        UINT32_C(0x060)
#define TB376FC_BT_SMMU_CB_FAR_HI_OFF        UINT32_C(0x064)
// Iron Law §2.1: Every QSMMU-500 CB permanently reports bit 10 (0x400, FSR_FORMAT).
#define TB376FC_BT_SMMU_CB_FSR_FAULT_MASK    UINT32_C(0xC00001FE)
// Iron Law §2.2: Preserve Qualcomm CBAR Normal MEMATTR (0x1f000, type S1=0x10000).
#define TB376FC_BT_SMMU_CBAR_MEMATTR_NORMAL  UINT32_C(0x0001f000)
#define TB376FC_BT_SMMU_CBAR_TYPE_MASK       UINT32_C(0x00030000)
#define TB376FC_BT_SMMU_CBAR_TYPE_S1         UINT32_C(0x00010000)
// Stage-1 LPAE 4K descriptor AP[2:1] permissions (bits [7:6]): MUST be 0b01 (RW) or 0b11 (RO)
#define TB376FC_BT_SMMU_PTE_VALID_PAGE       UINT64_C(0x3)
#define TB376FC_BT_SMMU_PTE_AF               (UINT64_C(1) << 10)
#define TB376FC_BT_SMMU_PTE_SH_INNER         (UINT64_C(3) << 8)
#define TB376FC_BT_SMMU_PTE_AP_SHIFT         6U
#define TB376FC_BT_SMMU_PTE_AP_MASK          UINT64_C(0x3)
#define TB376FC_BT_SMMU_PTE_AP_EL1_EL0_RW    UINT64_C(0x1)  // 0b01 (allowed)
#define TB376FC_BT_SMMU_PTE_AP_EL1_EL0_RO    UINT64_C(0x3)  // 0b11 (allowed)

// ===========================================================================
// SM8735 TLMM Per-GPIO Window (0x0f100000; NEVER access [0x0f000000,0x0f100000))
// ===========================================================================
#define TB376FC_BT_TLMM_GPIO_BASE            UINT64_C(0x0f100000)
#define TB376FC_BT_TLMM_GPIO_STRIDE          UINT64_C(0x00001000)
#define TB376FC_BT_TLMM_GPIO_COUNT           UINT32_C(256)
#define TB376FC_BT_TLMM_GPIO_WINDOW_SIZE     (TB376FC_BT_TLMM_GPIO_COUNT * TB376FC_BT_TLMM_GPIO_STRIDE)
#define TB376FC_BT_TLMM_REG_CFG              UINT32_C(0x0000)
#define TB376FC_BT_TLMM_REG_IN_OUT           UINT32_C(0x0004)
#define TB376FC_BT_TLMM_PULL_NONE            UINT32_C(0)
#define TB376FC_BT_TLMM_PULL_DOWN            UINT32_C(1)
#define TB376FC_BT_TLMM_PULL_UP              UINT32_C(3)
#define TB376FC_BT_TLMM_FUNC_GPIO            UINT32_C(0)
#define TB376FC_BT_TLMM_FUNC_QUP2_SE6        UINT32_C(1)

// Verified TB376FC Bluetooth / WCN TLMM GPIOs (running.dts + gpio-debug.txt)
#define TB376FC_BT_GPIO_UART_CTS             UINT32_C(40)  // qup2_se6_l0, func1, 2mA, no pull
#define TB376FC_BT_GPIO_UART_RTS             UINT32_C(41)  // qup2_se6_l1, func1, 2mA, pull down
#define TB376FC_BT_GPIO_UART_TX              UINT32_C(42)  // qup2_se6_l2, func1, 2mA, pull up
#define TB376FC_BT_GPIO_UART_RX              UINT32_C(43)  // qup2_se6_l3, func1, 2mA, no pull + wake IRQ
#define TB376FC_BT_GPIO_SW_CTRL              UINT32_C(80)  // wcn_sw_ctrl / mpm_wake
#define TB376FC_BT_GPIO_WLAN_EN              UINT32_C(35)  // shared WCN WLAN_EN

// ===========================================================================
// SM8735 SPMI PMIC Arbiter v7.0.2 & pm8550vs@6 gpio4 BT_EN (spmi-pmic-arb.ko)
// ===========================================================================
#define TB376FC_BT_SPMI_CORE_BASE            UINT64_C(0x0c400000)
#define TB376FC_BT_SPMI_CORE_SIZE            UINT64_C(0x00003000)
#define TB376FC_BT_SPMI_OBSRVR_BASE          UINT64_C(0x0c440000)
#define TB376FC_BT_SPMI_OBSRVR_SIZE          UINT64_C(0x00080000)
#define TB376FC_BT_SPMI_CHNLS_BASE           UINT64_C(0x0c500000)
#define TB376FC_BT_SPMI_CHNLS_SIZE           UINT64_C(0x00400000)
#define TB376FC_BT_SPMI_EE                   UINT32_C(0)

#define TB376FC_BT_SPMI_VERSION_OFF          UINT32_C(0x0000)
#define TB376FC_BT_SPMI_V5_MIN               UINT32_C(0x20010000)
#define TB376FC_BT_SPMI_V7_MIN               UINT32_C(0x70000000)
#define TB376FC_BT_SPMI_V7_MAX_EXCL          UINT32_C(0x80000000)
#define TB376FC_BT_SPMI_V5_APID_MAP          UINT32_C(0x0900)
#define TB376FC_BT_SPMI_V5_MAX_APIDS         UINT32_C(512)
#define TB376FC_BT_SPMI_V5_OBS_EE            UINT32_C(0x10000)
#define TB376FC_BT_SPMI_V5_OBS_STRIDE        UINT32_C(0x80)
#define TB376FC_BT_SPMI_V5_CHNL_STRIDE       UINT32_C(0x10000)
#define TB376FC_BT_SPMI_V7_APID_MAP          UINT32_C(0x2000)
#define TB376FC_BT_SPMI_V7_MAX_APIDS         UINT32_C(1024)
#define TB376FC_BT_SPMI_V7_OBS_EE            UINT32_C(0x8000)
#define TB376FC_BT_SPMI_V7_OBS_STRIDE        UINT32_C(0x20)
#define TB376FC_BT_SPMI_V7_CHNL_STRIDE       UINT32_C(0x1000)  // verified pmic_arb_offset_v7

#define TB376FC_BT_SPMI_CMD_OFF              UINT32_C(0x00)
#define TB376FC_BT_SPMI_STATUS_OFF           UINT32_C(0x08)
#define TB376FC_BT_SPMI_WDATA0_OFF           UINT32_C(0x10)
#define TB376FC_BT_SPMI_RDATA0_OFF           UINT32_C(0x18)
#define TB376FC_BT_SPMI_CMD_OP_SHIFT         27U
#define TB376FC_BT_SPMI_CMD_OP_MASK          UINT32_C(0x1f)
#define TB376FC_BT_SPMI_OP_EXT_WRITEL        UINT32_C(0)
#define TB376FC_BT_SPMI_OP_EXT_READL         UINT32_C(1)
#define TB376FC_BT_SPMI_STATUS_DONE          UINT32_C(0x01)
#define TB376FC_BT_SPMI_STATUS_ERR_MASK      UINT32_C(0x0e)

// pm8550vs@6 (SID 6) pinctrl@8800: gpio3=0x8a00 (bt_fmd_clk_en), gpio4=0x8b00 (BT_EN)
#define TB376FC_BT_SPMI_PPID_FMD_CLK_EN      UINT16_C(0x068a)
#define TB376FC_BT_SPMI_PPID_BT_EN           UINT16_C(0x068b)

// PMIC LV/MV GPIO peripheral registers (pinctrl-spmi-gpio.ko)
#define TB376FC_PMIC_GPIO_REG_TYPE           UINT8_C(0x04)
#define TB376FC_PMIC_GPIO_REG_SUBTYPE        UINT8_C(0x05)
#define TB376FC_PMIC_GPIO_REG_STATUS1        UINT8_C(0x08)
#define TB376FC_PMIC_GPIO_REG_INT_RT_STS     UINT8_C(0x10)
#define TB376FC_PMIC_GPIO_REG_MODE_CTL       UINT8_C(0x40)
#define TB376FC_PMIC_GPIO_REG_DIG_VIN_CTL    UINT8_C(0x41)
#define TB376FC_PMIC_GPIO_REG_DIG_PULL_CTL   UINT8_C(0x42)
#define TB376FC_PMIC_GPIO_REG_DIG_OUT_SRC    UINT8_C(0x44)
#define TB376FC_PMIC_GPIO_REG_DIG_OUT_CTL    UINT8_C(0x45)
#define TB376FC_PMIC_GPIO_REG_EN_CTL         UINT8_C(0x46)

#define TB376FC_PMIC_GPIO_MODE_INPUT         UINT8_C(0x00)
#define TB376FC_PMIC_GPIO_MODE_OUTPUT        UINT8_C(0x01)
#define TB376FC_PMIC_GPIO_VIN_2              UINT8_C(0x02)
#define TB376FC_PMIC_GPIO_PULL_NONE          UINT8_C(0x05)
#define TB376FC_PMIC_GPIO_OUT_HIGH           UINT8_C(0x80)
#define TB376FC_PMIC_GPIO_OUT_LOW            UINT8_C(0x00)
#define TB376FC_PMIC_GPIO_OUT_CMOS_LOW_DRV   UINT8_C(0x00)  // push-pull, low drive
#define TB376FC_PMIC_GPIO_PERPH_EN           UINT8_C(0x80)
#define TB376FC_PMIC_GPIO_RT_STS_PIN_LVL     UINT8_C(0x01)

// BT_EN power-sequencing delays (UniXNU bluetooth.md §2)
#define TB376FC_BT_RESET_HOLD_LOW_MS         UINT32_C(100)
#define TB376FC_BT_RESET_SETTLE_HIGH_MS      UINT32_C(60)

// ===========================================================================
// Qualcomm Orne (WCN7750) Firmware & HCI H4 / EDL Protocol Constants
// ===========================================================================
#define TB376FC_BT_TLV_TYPE_PATCH            UINT8_C(0x01)
#define TB376FC_BT_TLV_TYPE_NVM              UINT8_C(0x02)
#define TB376FC_BT_ORNE_PATCH_HDR_LEN        UINT32_C(36)
#define TB376FC_BT_ORNE_SHA256_LEN           UINT32_C(32)
#define TB376FC_BT_ORNE_PRODUCT_ID           UINT16_C(0x0020)
#define TB376FC_BT_ORNE_ROM_BUILD_10         UINT16_C(0x0100)
#define TB376FC_BT_TLV_SEG_MAX               UINT32_C(243)  // MAX_SIZE_PER_TLV_SEGMENT
#define TB376FC_BT_NVM_TAG_HDR_LEN           UINT32_C(12)
#define TB376FC_BT_NVM_TAG_VERSION           UINT16_C(1)
#define TB376FC_BT_NVM_TAG_BDADDR            UINT16_C(2)
#define TB376FC_BT_NVM_TAG_UART_CFG          UINT16_C(17)
#define TB376FC_BT_NVM_TAG_IBS_SLEEP         UINT16_C(27)
#define TB376FC_BT_NVM_TAG_SCO_CFG           UINT16_C(28)

// TLV patch download_mode flags
#define TB376FC_BT_DL_MODE_NONE              UINT8_C(0x00)  // Expect both VSE and CC
#define TB376FC_BT_DL_MODE_SKIP_VSE          UINT8_C(0x01)  // Skip VSE, expect CC
#define TB376FC_BT_DL_MODE_SKIP_CC           UINT8_C(0x02)  // Expect VSE, skip CC
#define TB376FC_BT_DL_MODE_SKIP_VSE_CC       UINT8_C(0x03)  // Skip both VSE and CC (ornbtfw10.tlv)

// ELF32 RISC-V + MBN v6 constants (verified on ornbtfw10.mbn)
#define TB376FC_BT_ELF_CLASS_32              UINT8_C(1)
#define TB376FC_BT_ELF_DATA_LSB              UINT8_C(1)
#define TB376FC_BT_ELF_MACHINE_RISCV         UINT16_C(0x00f3)
#define TB376FC_BT_ELF_PT_LOAD               UINT32_C(1)
#define TB376FC_BT_MBN_VERSION_6             UINT32_C(6)
#define TB376FC_BT_MBN_V6_HDR_LEN            UINT32_C(48)

// HCI H4 packet indicators & Qualcomm IBS sleep/wake bytes
#define TB376FC_HCI_H4_CMD                   UINT8_C(0x01)
#define TB376FC_HCI_H4_ACL                   UINT8_C(0x02)
#define TB376FC_HCI_H4_SCO                   UINT8_C(0x03)
#define TB376FC_HCI_H4_EVT                   UINT8_C(0x04)
#define TB376FC_HCI_H4_ISO                   UINT8_C(0x05)
#define TB376FC_QCA_IBS_WAKE_ACK             UINT8_C(0xfc)
#define TB376FC_QCA_IBS_WAKE_IND             UINT8_C(0xfd)
#define TB376FC_QCA_IBS_SLEEP_IND            UINT8_C(0xfe)

// HCI Standard & Qualcomm EDL Vendor Opcodes
#define TB376FC_HCI_OP_RESET                 UINT16_C(0x0c03)
#define TB376FC_HCI_OP_READ_LOCAL_VERSION    UINT16_C(0x1001)
#define TB376FC_HCI_OP_READ_BD_ADDR          UINT16_C(0x1009)
#define TB376FC_QCA_OP_EDL_PATCH_CMD         UINT16_C(0xfc00)
#define TB376FC_QCA_OP_SET_BDADDR            UINT16_C(0xfc14)
#define TB376FC_QCA_OP_EDL_SET_BAUDRATE      UINT16_C(0xfc48)

// Qualcomm EDL sub-opcodes (payload[0] of 0xFC00)
#define TB376FC_QCA_EDL_RESET_REQ            UINT8_C(0x05)
#define TB376FC_QCA_EDL_PATCH_VER_REQ        UINT8_C(0x19)
#define TB376FC_QCA_EDL_PATCH_TLV_REQ        UINT8_C(0x1e)
#define TB376FC_QCA_EDL_GET_BUILD_INFO       UINT8_C(0x20)

// HCI Events
#define TB376FC_HCI_EVT_CMD_COMPLETE         UINT8_C(0x0e)
#define TB376FC_HCI_EVT_CMD_STATUS           UINT8_C(0x0f)
#define TB376FC_HCI_EVT_VENDOR               UINT8_C(0xff)
#define TB376FC_QCA_EDL_CMD_EXE_STATUS_EVT   UINT8_C(0x00)
#define TB376FC_QCA_EDL_PATCH_VER_RES_EVT    UINT8_C(0x02)
#define TB376FC_QCA_EDL_APP_VER_RES_EVT      UINT8_C(0x03)
#define TB376FC_QCA_EDL_BAUDRATE_ACK_BYTE    UINT8_C(0x01)

// Qualcomm EDL baud-rate codes (0xFC48)
#define TB376FC_QCA_BAUD_115200              UINT8_C(0x00)
#define TB376FC_QCA_BAUD_921600              UINT8_C(0x0a)
#define TB376FC_QCA_BAUD_1000000             UINT8_C(0x0b)
#define TB376FC_QCA_BAUD_2000000             UINT8_C(0x0d)
#define TB376FC_QCA_BAUD_3000000             UINT8_C(0x0e)
#define TB376FC_QCA_BAUD_4000000             UINT8_C(0x0f)
#define TB376FC_QCA_BAUD_3200000             UINT8_C(0x11)

#define TB376FC_BT_BAUD_INIT                 UINT32_C(115200)
#define TB376FC_BT_BAUD_OPER                 UINT32_C(3200000)
#define TB376FC_BT_BAUD_MAX                  UINT32_C(4000000)

// Maximum single HCI H4 packet size handled by reassembler
#define TB376FC_BT_H4_MAX_PACKET             UINT32_C(1040)

// 24A446 AppleOnboardSerial / Bluetooth transport contract strings
#define TB376FC_BT_KCTL_SK_NAME              "com.apple.uart.sk.bluetooth"
#define TB376FC_BT_KCTL_CLASSIC_NAME         "com.apple.uart.bluetooth"

// ===========================================================================
// Hardware I/O Abstraction (write32 MUST be nullptr in RO probe mode)
// ===========================================================================
struct Tb376fcBtMmioOps {
    void *ctx;
    int (*read32)(void *ctx, uint64_t physAddr, uint32_t *outVal);
    int (*write32)(void *ctx, uint64_t physAddr, uint32_t val);
    // Optional strictly OP_EXT_READL-validated SPMI Observer command callback.
    // Remains nullptr during strictly 0-MMIO-write probe.
    int (*spmiObsrvrReadCmd32)(void *ctx, uint64_t physAddr, uint32_t cmdVal);
    void (*udelay)(void *ctx, uint32_t usec);
    void (*msleep)(void *ctx, uint32_t msec);
    void (*dsb)(void *ctx);
};

// ===========================================================================
// Probe & Diagnostic Structures
// ===========================================================================
struct Tb376fcBtGccSnapshot {
    uint32_t voteReg;
    uint32_t mAhbCbcr;
    uint32_t sAhbCbcr;
    uint32_t coreCbcr;
    uint32_t core2xCbcr;
    uint32_t se6Cbcr;
    uint32_t se6CmdRcgr;
    uint32_t se6CfgRcgr;
    uint32_t se6M;
    uint32_t se6N;
    uint32_t se6D;
    bool ahbRunning;
    bool se6Running;
};

struct Tb376fcBtGeniSnapshot {
    uint32_t qupHwVersion;
    uint32_t fwRevision;
    uint32_t protocol;
    uint32_t ifDisable;
    uint32_t geniStatus;
    uint32_t serMClkCfg;
    uint32_t serSClkCfg;
    uint32_t dmaModeEn;
    uint32_t hwParam0;
    uint32_t hwParam1;
    uint32_t txTransCfg;
    uint32_t rxTransCfg;
    uint32_t manualRfr;
    uint32_t txFifoDepth;
    uint32_t rxFifoDepth;
    uint32_t fifoWidthBits;
    bool fifoDisabled;
    bool uartProtocolOk;
    bool mClkEnabled;
    bool sClkEnabled;
};

struct Tb376fcBtSmmuSnapshot {
    uint32_t idr0;
    uint32_t idr1;
    uint32_t idr2;
    uint32_t sgfsr;
    uint32_t numSmr;
    uint32_t numCb;
    uint32_t pageSize;
    uint32_t globalPages;
    int32_t qup2SmrSlot;
    int32_t qup2Bank;
    int32_t gpi2SmrSlot;
    uint32_t qup2S2cr;
    uint32_t qup2Cbar;
    uint32_t qup2CbFsrRaw;
    uint32_t qup2CbFsrMasked;
    bool cbarNormalMemattrOk;
    bool faultFree;
};

struct Tb376fcBtTlmmPinState {
    uint32_t gpio;
    uint32_t cfg;
    uint32_t inOut;
    uint8_t func;
    uint8_t pull;
    uint8_t drive;
    uint8_t oe;
    uint8_t inLevel;
    uint8_t outLevel;
};

struct Tb376fcBtSpmiGpioSnapshot {
    uint32_t spmiHwVersion;
    int32_t btEnApid;
    int32_t fmdClkApid;
    uint32_t passiveObsStatus;
    uint32_t passiveObsRdata0;
    bool observerQueried;
    uint8_t rtSts;
    uint8_t modeCtl;
    uint8_t vinCtl;
    uint8_t pullCtl;
    uint8_t outSrcCtl;
    uint8_t outCtl;
    uint8_t enCtl;
    bool btEnHigh;
    bool btEnEnabled;
};

struct Tb376fcBtProbeResult {
    int status;
    bool zeroMmioWritesEnforced;
    struct Tb376fcBtGccSnapshot gcc;
    struct Tb376fcBtGeniSnapshot geni;
    struct Tb376fcBtSmmuSnapshot smmu;
    struct Tb376fcBtTlmmPinState ctsPin;
    struct Tb376fcBtTlmmPinState rtsPin;
    struct Tb376fcBtTlmmPinState txPin;
    struct Tb376fcBtTlmmPinState rxPin;
    struct Tb376fcBtTlmmPinState swCtrlPin;
    struct Tb376fcBtTlmmPinState wlanEnPin;
    struct Tb376fcBtSpmiGpioSnapshot spmi;
};

// ===========================================================================
// GCC RCG2 Frequency Table Entry (gcc-tuna.ko)
// ===========================================================================
struct Tb376fcBtRcgEntry {
    uint32_t rateHz;
    uint32_t baudRate;
    uint32_t serClkDiv;
    uint8_t cfgSrcSel;   // CFG_RCGR[10:8]
    uint8_t preDiv;      // CFG_RCGR[4:0] (2*div - 1)
    uint16_t m;
    uint16_t n;
    uint8_t qcaBaudCode; // 0xFC48 code
};

// ===========================================================================
// Qualcomm Orne Firmware Parsed Descriptors
// ===========================================================================
struct Tb376fcBtVerInfo {
    char version[64];
    uint32_t length;
    bool isOrne;
};

struct Tb376fcBtTlvPatchInfo {
    uint8_t tlvType;
    uint32_t tlvLen;
    uint32_t totalSize;
    uint32_t dataLength;
    uint8_t formatVersion;
    uint8_t signature;
    uint8_t downloadMode;
    uint8_t reserved1;
    uint16_t productId;
    uint16_t romBuild;
    uint16_t patchVersion;
    uint32_t entryAddr;
    uint32_t payloadOffset;
    uint32_t payloadBytes;     // code bytes (dataLength - 4)
    uint32_t footerWord;       // last 4 bytes of dataLength
    uint8_t expectedSha256[32];
    uint8_t computedSha256[32];
    bool sha256Valid;
    uint32_t hciChunkCount;
};

struct Tb376fcBtMbnPhdrInfo {
    uint32_t type;
    uint32_t offset;
    uint32_t vaddr;
    uint32_t paddr;
    uint32_t filesz;
    uint32_t memsz;
    uint32_t flags;
    uint32_t align;
};

struct Tb376fcBtMbnInfo {
    uint16_t elfMachine;
    uint32_t elfEntry;
    uint16_t phnum;
    struct Tb376fcBtMbnPhdrInfo phdrs[4];
    uint32_t mbnVersion;
    uint32_t hashTableOffset;
    uint32_t hashTableBytes;
    uint32_t sigSize;
    uint32_t certSize;
    uint32_t oemMetaSize;
    bool phdr0HashValid;
    bool phdr2HashValid;
    uint32_t codeOffset;
    uint32_t codeBytes;
};

struct Tb376fcBtNvmInfo {
    uint8_t tlvType;
    uint32_t tlvLen;
    uint32_t tagCount;
    uint32_t maxTagLen;
    uint32_t maxTagId;
    uint32_t largeTagCount;       // tags with tagLen > 239 (require multi-chunk EDL streaming)
    bool hasVersionTag;
    char versionString[64];
    bool hasBdAddrTag;
    uint32_t bdAddrValueOffset;   // byte offset into NVM buffer of Tag 2's 6-byte BD_ADDR
    uint8_t defaultBdAddr[6];     // wire order (LSB-first)
    bool hasUartCfgTag;
    uint32_t uartCfgValueOffset;
    uint8_t uartCfgBytes[6];
    bool hasIbsTag;
    uint32_t ibsValueOffset;
    uint8_t ibsEnableByte;
    bool hasScoCfgTag;
    uint32_t scoCfgValueOffset;
    uint16_t scoCfgLen;
    uint32_t hciChunkCount;
};

// ===========================================================================
// HCI H4 Packetizer & IBS-Aware Streaming Reassembler
// ===========================================================================
struct Tb376fcBtH4Packet {
    uint8_t type;       // TB376FC_HCI_H4_*
    uint16_t length;    // payload length (excluding H4 type byte)
    uint16_t crc16;     // CRC-16/CCITT-FALSE over type + payload
    uint8_t payload[TB376FC_BT_H4_MAX_PACKET];
};

struct Tb376fcBtH4Reassembler {
    uint8_t state;          // 0=idle, 1=hdr, 2=payload
    uint8_t pktType;
    uint16_t hdrTarget;
    uint16_t hdrPos;
    uint16_t payloadTarget;
    uint16_t payloadPos;
    uint8_t buf[TB376FC_BT_H4_MAX_PACKET];
    uint32_t packetsCompleted;
    uint32_t ibsWakeIndCount;
    uint32_t ibsSleepIndCount;
    uint32_t ibsWakeAckCount;
    uint32_t syncErrorCount;
    uint32_t overflowCount;
};

// ===========================================================================
// Active Controller Config & Runtime Context
// ===========================================================================
struct Tb376fcBtConfig {
    uint32_t initialBaud;        // 115200
    uint32_t operatingBaud;      // 3200000
    bool enableFlowControl;      // true (4-wire RTS/CTS)
    bool enableIbsSleep;         // true (Tag 27 + 0xFD wakeup byte)
    bool programBdAddr;          // true
    uint8_t bdAddr[6];           // LSB-first on wire (default TB376FC: c0 6f 37 00 00 02 (LAA fallback))
    uint32_t pollLimit;
    bool skipRpmhVotes;          // false in full hardware init; optional for isolated UART tests
    bool skipSpmiReset;          // false in full hardware init
};

struct Tb376fcBtFirmwareBundle {
    const uint8_t *tlvData;
    size_t tlvLen;
    const uint8_t *mbnData;      // optional cross-check / MBN verifier input
    size_t mbnLen;
    const uint8_t *nvmData;
    size_t nvmLen;
    const uint8_t *verData;      // optional version cross-check
    size_t verLen;
    uint8_t *nvmScratch;         // optional mutable buffer (>= nvmLen) for in-place NVM Tag 2/17/27 patching
    size_t nvmScratchCap;
};

struct Tb376fcBtLoadReport {
    int status;
    uint32_t romVersion;
    uint32_t socId;
    uint32_t activeBaud;
    uint32_t tlvChunksSent;
    uint32_t nvmChunksSent;
    uint32_t edlResetsIssued;
    bool tlvVerified;
    bool mbnVerified;
    bool verMatched;
    bool nvmPatched;
    bool bdAddrProgrammed;
    bool hciResetDone;
    uint8_t programmedBdAddr[6];
    uint16_t localHciVersion;
    uint16_t localManufacturer;
    uint16_t localLmpSubversion;
};

struct Tb376fcBtController {
    struct Tb376fcBtMmioOps ops;
    struct Tb376fcBtConfig cfg;
    struct Tb376fcBtProbeResult lastProbe;
    struct Tb376fcBtH4Reassembler rxReasm;
    uint32_t currentBaud;
    uint32_t currentSeClkHz;
    uint32_t txFifoDepth;
    uint32_t rxFifoDepth;
    int32_t btEnApid;
    uint32_t spmiHwVersion;
    bool rpmhVoted;
    bool clocksEnabled;
    bool uartInitialized;
    bool btEnAsserted;
    bool firmwareLoaded;
    bool faulted;
    uint32_t txBytesTotal;
    uint32_t rxBytesTotal;
    uint32_t smmuFaultCount;
    uint8_t rxSpill[4];
    uint8_t rxSpillHead;
    uint8_t rxSpillTail;
};

// ===========================================================================
// Public C Core API (Host-Testable + arm64e Kernel)
// ===========================================================================
uint32_t tb376fcBtSelectMode(uint32_t probeArg, uint32_t activeArg);
bool tb376fcBtValidatePhysRange(uint64_t physAddr, uint64_t bytes, uint64_t alignment);
uint64_t tb376fcBtMakeSmmuStage1Pte(uint64_t physPage, bool writable, uint8_t attrIdx);
bool tb376fcBtValidateSmmuStage1Pte(uint64_t pte);
int tb376fcBtSpmiValidateObserverReadCmd(uint32_t cmdVal);

// Mode 1: Strictly read-only hardware probe (write32 forced to nullptr -> 0 MMIO writes)
int tb376fcBtProbe(const struct Tb376fcBtMmioOps *ops, struct Tb376fcBtProbeResult *out);

// Active power, clock, TLMM, SPMI, and SMMU helpers
void tb376fcBtDefaultConfig(struct Tb376fcBtConfig *cfg);
int tb376fcBtSelectRcgEntry(uint32_t baudRate, struct Tb376fcBtRcgEntry *outEntry);
int tb376fcBtVotePowerRails(const struct Tb376fcBtMmioOps *ops, bool enable);
int tb376fcBtConfigureSe6Clock(const struct Tb376fcBtMmioOps *ops, uint32_t baudRate, uint32_t *outRateHz);
int tb376fcBtConfigureTlmmPins(const struct Tb376fcBtMmioOps *ops, bool active4Wire);
int tb376fcBtSpmiFindApid(const struct Tb376fcBtMmioOps *ops, uint32_t hwVer, uint16_t ppid, int32_t *outApid);
int tb376fcBtSpmiReadGpioState(
    const struct Tb376fcBtMmioOps *ops,
    uint32_t hwVer,
    uint32_t apid,
    struct Tb376fcBtSpmiGpioSnapshot *out);
int tb376fcBtSequenceBtEn(const struct Tb376fcBtMmioOps *ops, uint32_t hwVer, uint32_t apid, bool powerOn);

// GENI HSUART FIFO/RTS-CTS operations
typedef struct Tb376fcBtUartTxAsync {
    const uint8_t *data;
    size_t         len;
    size_t         sent;
    uint8_t        active;
} Tb376fcBtUartTxAsync;

int tb376fcBtUartInit(struct Tb376fcBtController *ctrl);
int tb376fcBtUartSetManualRfr(struct Tb376fcBtController *ctrl, bool assertStop);
int tb376fcBtUartSetBaud(struct Tb376fcBtController *ctrl, uint32_t baudRate);
int tb376fcBtUartTx(struct Tb376fcBtController *ctrl, const uint8_t *data, size_t len);
int tb376fcBtUartTxAsyncStart(
    struct Tb376fcBtController *ctrl,
    struct Tb376fcBtUartTxAsync *tx,
    const uint8_t *data,
    size_t len,
    bool *outDone);
int tb376fcBtUartTxAsyncStep(
    struct Tb376fcBtController *ctrl,
    struct Tb376fcBtUartTxAsync *tx,
    bool *outDone,
    bool *outProgressed);
/* Async H4 TX error recovery policy:
 * If >=1 byte of the active H4 packet was already pushed into GENI TX_FIFO,
 * drop the partial packet (*ioPendingTxLen = 0) instead of restarting from
 * byte 0 mid-frame (which permanently desynchronizes WCN7750 H4 framing).
 * Returns 1 if a partial packet was dropped, 0 if safe to retry from byte 0. */
static inline uint32_t tb376fcBtUartTxAsyncOnError(
    struct Tb376fcBtUartTxAsync *tx,
    size_t *ioPendingTxLen) {
    const size_t sent = tx ? tx->sent : 0u;
    if (tx) {
        tx->active = 0u;
        tx->sent = 0u;
    }
    if (sent > 0u) {
        if (ioPendingTxLen) {
            *ioPendingTxLen = 0u;
        }
        return 1u;
    }
    return 0u;
}
int tb376fcBtUartRx(struct Tb376fcBtController *ctrl, uint8_t *buf, size_t cap, size_t *outLen, uint32_t maxPolls);
int tb376fcBtUartCancelRxTx(struct Tb376fcBtController *ctrl);
// Cancel ONLY GENI M_CMD (TX) without ever disturbing continuous S_CMD_START_READ (RX) or rxSpill.
int tb376fcBtUartCancelTxOnly(struct Tb376fcBtController *ctrl);
// Verify GENI S_ACTIVE (continuous UART RX) is running; re-arm S_CMD_START_READ if inactive.
// Returns 0 if already active, 1 if re-armed, or negative TB376FC_BT_ERR_* on failure.
int tb376fcBtUartEnsureRxActive(struct Tb376fcBtController *ctrl);

// Crypto & Integrity Helpers (freestanding, -mgeneral-regs-only)
void tb376fcBtSha256(const uint8_t *data, size_t len, uint8_t outDigest[32]);
uint16_t tb376fcBtCrc16Ccitt(const uint8_t *data, size_t len);

// Qualcomm Orne Firmware Parsers (verified against real staged binaries)
int tb376fcBtParseVerFile(const uint8_t *data, size_t len, struct Tb376fcBtVerInfo *out);
int tb376fcBtParseOrneTlv(const uint8_t *data, size_t len, struct Tb376fcBtTlvPatchInfo *out);
int tb376fcBtParseOrneMbn(const uint8_t *data, size_t len, struct Tb376fcBtMbnInfo *out);
int tb376fcBtParseOrneNvm(const uint8_t *data, size_t len, struct Tb376fcBtNvmInfo *out);
int tb376fcBtPatchOrneNvm(
    uint8_t *nvmBuf,
    size_t nvmLen,
    const uint8_t bdAddr[6],
    bool setBdAddr,
    bool enableIbs,
    struct Tb376fcBtNvmInfo *outInfo);

/* Patch Orne NVM Tag #27 (0x1b) sleep/IBS flags:
 *   - data[0] bit0: Controller Deep Sleep / 32 kHz LPO enable (keepDeepSleep=1 matches stock Android UpdateNewNvmFormat @ 0xc1c1c)
 *   - data[1] bit0: UART SIBS enable (always cleared -> no 0xFE/0xFD/0xFC IBS bytes on UART) */
static inline void tb376fcBtPatchNvmTag27(
    uint8_t *tag27Val,
    size_t tag27Len,
    uint32_t keepDeepSleep) {
    if (!tag27Val || tag27Len < 2u) return;
    if (keepDeepSleep == 0u) {
        tag27Val[0] &= (uint8_t)(~0x01u);
    }
    tag27Val[1] &= (uint8_t)(~0x01u);
}

// HCI H4 Packetizer & IBS-Aware Streaming Reassembler
int tb376fcBtH4PackCommand(
    uint16_t opcode,
    const uint8_t *params,
    uint8_t paramLen,
    uint8_t *outBuf,
    size_t outCap,
    size_t *outLen);
int tb376fcBtBuildEdlVerReq(uint8_t *outBuf, size_t outCap, size_t *outLen);
int tb376fcBtBuildEdlBuildInfoReq(uint8_t *outBuf, size_t outCap, size_t *outLen);
int tb376fcBtBuildEdlSetBaudrate(uint32_t baudRate, uint8_t *outBuf, size_t outCap, size_t *outLen);
int tb376fcBtBuildEdlTlvSegment(
    const uint8_t *segData,
    uint8_t segLen,
    uint8_t *outBuf,
    size_t outCap,
    size_t *outLen);
int tb376fcBtBuildEdlResetReq(uint8_t *outBuf, size_t outCap, size_t *outLen);
int tb376fcBtBuildSetBdAddr(const uint8_t bdAddr[6], uint8_t *outBuf, size_t outCap, size_t *outLen);
int tb376fcBtBuildHciReset(uint8_t *outBuf, size_t outCap, size_t *outLen);
int tb376fcBtBuildReadLocalVersion(uint8_t *outBuf, size_t outCap, size_t *outLen);
int tb376fcBtBuildReadBdAddr(uint8_t *outBuf, size_t outCap, size_t *outLen);

void tb376fcBtH4ReassemblerInit(struct Tb376fcBtH4Reassembler *reasm);
// Feeds 1 byte into the H4 reassembler; returns 1 when a complete packet is copied to outPkt,
// 0 while accumulating (including IBS 0xFC/0xFD/0xFE control bytes), or negative error.
int tb376fcBtH4ReassemblerFeedByte(
    struct Tb376fcBtH4Reassembler *reasm,
    uint8_t byte,
    struct Tb376fcBtH4Packet *outPkt);

// Active Controller Bring-up, Firmware Download, EDL Recovery & Shutdown
int tb376fcBtStart(
    struct Tb376fcBtController *ctrl,
    const struct Tb376fcBtMmioOps *ops,
    const struct Tb376fcBtConfig *cfg);
int tb376fcBtLoadFirmware(
    struct Tb376fcBtController *ctrl,
    const struct Tb376fcBtFirmwareBundle *bundle,
    struct Tb376fcBtLoadReport *outReport);
int tb376fcBtShutdown(struct Tb376fcBtController *ctrl);

// ===========================================================================
// XNU 24A446 Kernel Entrypoints & Exported POD Telemetry Globals
// ===========================================================================
extern volatile uint32_t tb376fc_bt_mode;
extern volatile int tb376fc_bt_probe_status;
extern volatile int tb376fc_bt_start_status;
extern volatile uint32_t tb376fc_bt_qup_hw_ver;
extern volatile uint32_t tb376fc_bt_fw_rev;
extern volatile uint32_t tb376fc_bt_protocol;
extern volatile uint32_t tb376fc_bt_dma_mode;
extern volatile uint32_t tb376fc_bt_smmu_bank;
extern volatile uint32_t tb376fc_bt_smmu_fsr_masked;
extern volatile uint32_t tb376fc_bt_smmu_faults;
extern volatile uint32_t tb376fc_bt_spmi_hw_ver;
extern volatile int32_t tb376fc_bt_spmi_apid;
extern volatile uint32_t tb376fc_bt_en_state;
extern volatile uint32_t tb376fc_bt_baud_rate;
extern volatile uint32_t tb376fc_bt_fw_loaded;
extern volatile uint32_t tb376fc_bt_bdaddr_valid;
extern volatile uint32_t tb376fc_bt_kctl_registered;

int tb376fc_orne_bt_probe(void);
int tb376fc_orne_bt_start(void);
void tb376fc_orne_bt_stop(void);
int tb376fc_orne_bt_boot_entry(void);

#ifdef __cplusplus
}
#endif

#endif  // TB376FC_ORNE_BT_H
